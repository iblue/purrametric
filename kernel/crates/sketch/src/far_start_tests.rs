//! Relations and dimensions between a free entity and geometry that is held, from starts far away: whatever a user puts
//! where, a free entity can be moved, turned and scaled to satisfy any single relation, so the solve finds a solution,
//! and what it reports as solved is one. Every relation is measured on the positions alone, without the equations.

use std::sync::Arc;

use pm_geometry::{Circle, CubicEnds, Curve, CurveEval, Frame, NurbsCurve};
use pm_numerics::{SplitMix64, Vec3, acos, cos, sin};

use crate::constraint::{Constraint, GeometricConstraint as G, ValueConstraint as V};
use crate::curve::EntityCurve;
use crate::edit::SketchEdit;
use crate::entity::{EntityGeometry, FixedCurveEntity};
use crate::id::{EntityId, SketchPointId};
use crate::shape::Shape;
use crate::sketch::{Sketch, SketchSpace};
use crate::test_support::{arc, build, circle, condition, constrain, created, entity, ground, line, sketch_name};

/// How far from the origin the parts of a case lie at most, in mm.
const REACH: f64 = 60.0;

/// How far a relation may be off where it is measured, in mm: above what the solver leaves over the extent of a case.
const HELD: f64 = 1e-6;

/// How many starts every relation is solved from.
const STARTS: u64 = 40;

/// The length below which a free entity collapsed instead of satisfying the relation, in mm.
const COLLAPSED: f64 = 1e-3;

/// The share of its size a free entity keeps at least where the relation does not set its size: by the closest solution
/// or, where that would take it to less, by the one that is followed.
const KEPT: f64 = 0.1;

/// A case: a sketch in the plane or in space with random numbers for its parts.
struct Case {
    sketch: Sketch,
    random: SplitMix64,
}

impl Case {
    fn new(space: SketchSpace, seed: u64) -> Case {
        let sketch = match space {
            SketchSpace::Planar => Sketch::new(sketch_name(), ground()),
            SketchSpace::Spatial => Sketch::new_spatial(sketch_name(), ground()),
        };
        Case {
            sketch,
            random: SplitMix64::new(seed),
        }
    }

    /// A number in [lo, hi).
    fn number(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.random.unit()
    }

    /// A place within the reach, in the plane of a planar sketch.
    fn place(&mut self) -> Vec3 {
        let z = match self.sketch.space() {
            SketchSpace::Planar => 0.0,
            SketchSpace::Spatial => self.number(-REACH, REACH),
        };
        Vec3::new(self.number(-REACH, REACH), self.number(-REACH, REACH), z)
    }

    /// A direction, in the plane of a planar sketch.
    fn direction(&mut self) -> Vec3 {
        let angle = self.number(0.0, std::f64::consts::TAU);
        let z = match self.sketch.space() {
            SketchSpace::Planar => 0.0,
            SketchSpace::Spatial => self.number(-1.0, 1.0),
        };
        let r = pm_numerics::sqrt(1.0 - z * z);
        Vec3::new(r * cos(angle), r * sin(angle), z)
    }

    /// A frame about a place for a round curve, in the plane of a planar sketch.
    fn frame(&mut self) -> Frame {
        let origin = self.place();
        let normal = match self.sketch.space() {
            SketchSpace::Planar => Vec3::Z,
            SketchSpace::Spatial => self.direction(),
        };
        Frame::new(origin, normal, normal.any_perpendicular()).expect("a frame")
    }

    fn free_point(&mut self) -> SketchPointId {
        let at = self.place();
        self.sketch.insert_point(at).0
    }

    fn held_point(&mut self) -> SketchPointId {
        let point = self.free_point();
        constrain(&mut self.sketch, Constraint::Geometric(G::Fix { point }));
        point
    }

    fn line(&mut self, held: bool) -> EntityId {
        let [a, b] = [(); 2].map(|()| if held { self.held_point() } else { self.free_point() });
        line(&mut self.sketch, a, b)
    }

    /// An arc over an angle between a quarter and three quarters of a turn.
    fn arc(&mut self, held: bool) -> EntityId {
        let (frame, radius) = (self.frame(), self.number(2.0, 20.0));
        let sweep = self.number(1.5, 4.7);
        let on = |t: f64| frame.global(Vec3::new(radius * cos(t), radius * sin(t), 0.0));
        let places = [frame.origin(), on(0.0), on(sweep / 2.0), on(sweep)];
        let [c, s, m, e] = places.map(|at| {
            let point = self.sketch.insert_point(at).0;
            if held {
                constrain(&mut self.sketch, Constraint::Geometric(G::Fix { point }));
            }
            point
        });
        arc(&mut self.sketch, c, s, m, e)
    }

    /// A circle of the user, which only a planar sketch has.
    fn circle(&mut self, held: bool) -> EntityId {
        let center = if held { self.held_point() } else { self.free_point() };
        let radius = self.number(2.0, 20.0);
        let circle = circle(&mut self.sketch, center, radius);
        if held {
            constrain(&mut self.sketch, Constraint::Value(V::Radius { circle, value: radius }));
        }
        circle
    }

    /// A whole circle or a spline as a curve taken from the model, without its derivation.
    fn fixed_curve(&mut self, round: bool) -> EntityId {
        let (curve, t0, t1) = if round {
            let (frame, radius) = (self.frame(), self.number(2.0, 20.0));
            (Curve::Circle(Circle::new(frame, radius)), 0.0, std::f64::consts::TAU)
        } else {
            let points = [(); 4].map(|()| self.place());
            let ends = CubicEnds::Open([None, None]);
            let spline = NurbsCurve::interpolating(&[0.0, 0.3, 0.7, 1.0], &points, ends).expect("a regular spline");
            (Curve::Nurbs(Arc::new(spline)), 0.0, 1.0)
        };
        let geometry = EntityGeometry::FixedCurve(FixedCurveEntity {
            curve: Arc::new(curve),
            t0,
            t1,
            ends: None,
            on_faces: None,
        });
        entity(&mut self.sketch, geometry)
    }
}

/// Measures on a solved sketch, by positions alone.
struct Measured<'a>(&'a Sketch);

impl Measured<'_> {
    fn at(&self, p: SketchPointId) -> Vec3 {
        self.0.point(p).position
    }

    fn curve(&self, e: EntityId) -> Result<EntityCurve, String> {
        let curve = self.0.entity_curve(e).map_err(|e| format!("{e:?}"))?;
        curve.ok_or("no curve".to_string())
    }

    fn ends(&self, e: EntityId) -> [Vec3; 2] {
        let (a, b) = self.0.entity(e).geometry.ends().expect("a curve with ends");
        [self.at(a), self.at(b)]
    }

    /// The direction of a line, unless it collapsed.
    fn along(&self, e: EntityId) -> Result<Vec3, String> {
        let [a, b] = self.ends(e);
        match (b - a).length() > COLLAPSED {
            true => Ok((b - a) * (1.0 / (b - a).length())),
            false => Err("the line collapsed".to_string()),
        }
    }

    /// The distance of a point from the line, the circle or the curve an entity lies on: a line and a circle run on.
    fn off(&self, p: Vec3, e: EntityId) -> Result<f64, String> {
        let c = self.curve(e)?;
        Ok(match &c.curve {
            Curve::Line(line) => (p - line.origin()).cross(line.direction()).length(),
            Curve::Circle(circle) => {
                let local = circle.frame().local(p);
                let radial = local.xy().length() - circle.radius();
                pm_numerics::sqrt(radial * radial + local.z * local.z)
            }
            curve => {
                // Beyond an end the curve runs on along its tangent there.
                let beyond = [(c.t0, -1.0), (c.t1, 1.0)].map(|(t, outwards)| {
                    let (way, tangent) = (
                        p - curve.eval(t),
                        curve.derivative(t).normalized().expect("a direction"),
                    );
                    match way.dot(tangent) * outwards > 0.0 {
                        true => way.cross(tangent).length(),
                        false => f64::INFINITY,
                    }
                });
                nearest(curve, p, c.t0, c.t1).min(beyond[0]).min(beyond[1])
            }
        })
    }

    /// The centre, the radius and the normal of a round entity, unless it collapsed.
    fn round(&self, e: EntityId) -> Result<(Vec3, f64, Vec3), String> {
        match &self.curve(e)?.curve {
            Curve::Circle(c) if c.radius() > COLLAPSED => Ok((c.frame().origin(), c.radius(), c.frame().z())),
            other => Err(format!("no circle: {other:?}")),
        }
    }
}

/// How finely a curve is sampled for its place nearest to a point, before that is refined.
const SAMPLES: u32 = 4000;

/// The halvings of a step that refine a place on a curve to the last digit.
const HALVINGS: u32 = 60;

/// The distance of `p` from the piece [t0, t1] of a curve: the nearest of its samples, refined.
fn nearest(curve: &Curve, p: Vec3, t0: f64, t1: f64) -> f64 {
    let apart = |t: f64| curve.eval(t).dist(p);
    let mut step = (t1 - t0) / f64::from(SAMPLES);
    let samples = (0..=SAMPLES).map(|i| t0 + step * f64::from(i));
    let nearer = |a: &f64, b: &f64| apart(*a).total_cmp(&apart(*b));
    let mut t = samples.min_by(nearer).expect("samples");
    for _ in 0..HALVINGS {
        let places = [(t - step).max(t0), t, (t + step).min(t1)];
        t = places.into_iter().min_by(nearer).expect("three places");
        step *= 0.5;
    }
    apart(t)
}

fn zero(what: &str, value: f64) -> Result<(), String> {
    match value.abs() < HELD {
        true => Ok(()),
        false => Err(format!("{what} is off by {value}")),
    }
}

/// A relation: it is put on parts it draws itself, and measured on the solved sketch.
type Check = Box<dyn Fn(&Measured<'_>) -> Result<(), String>>;

/// A relation with the spaces it exists in.
struct Relation {
    name: &'static str,
    in_space: bool,
    in_plane: bool,
    put: fn(&mut Case) -> Check,
}

fn geometric(case: &mut Case, g: G<SketchPointId, EntityId>) {
    constrain(&mut case.sketch, Constraint::Geometric(g));
}

fn value(case: &mut Case, v: V<SketchPointId, EntityId>) {
    constrain(&mut case.sketch, Constraint::Value(v));
}

macro_rules! relation {
    ($name:expr, $plane:expr, $space:expr, $put:expr) => {
        Relation {
            name: $name,
            in_plane: $plane,
            in_space: $space,
            put: $put,
        }
    };
}

const RELATIONS: &[Relation] = &[
    relation!("a point on a held line", true, true, |c| {
        let (point, curve) = (c.free_point(), c.line(true));
        geometric(c, G::PointOnCurve { point, curve });
        Box::new(move |m| zero("the point", m.off(m.at(point), curve)?))
    }),
    relation!("a line through a held point", true, true, |c| {
        let (point, curve) = (c.held_point(), c.line(false));
        geometric(c, G::PointOnCurve { point, curve });
        Box::new(move |m| {
            m.along(curve)
                .and_then(|_| zero("the point", m.off(m.at(point), curve)?))
        })
    }),
    relation!("a point on a held arc", true, true, |c| {
        let (point, curve) = (c.free_point(), c.arc(true));
        geometric(c, G::PointOnCurve { point, curve });
        Box::new(move |m| zero("the point", m.off(m.at(point), curve)?))
    }),
    relation!("an arc through a held point", true, true, |c| {
        let (point, curve) = (c.held_point(), c.arc(false));
        geometric(c, G::PointOnCurve { point, curve });
        Box::new(move |m| {
            m.round(curve)
                .and_then(|_| zero("the point", m.off(m.at(point), curve)?))
        })
    }),
    relation!("a circle through a held point", true, false, |c| {
        let (point, curve) = (c.held_point(), c.circle(false));
        geometric(c, G::PointOnCurve { point, curve });
        Box::new(move |m| {
            m.round(curve)
                .and_then(|_| zero("the point", m.off(m.at(point), curve)?))
        })
    }),
    relation!("a point on a circle of the model", true, true, |c| {
        let (point, curve) = (c.free_point(), c.fixed_curve(true));
        geometric(c, G::PointOnCurve { point, curve });
        Box::new(move |m| zero("the point", m.off(m.at(point), curve)?))
    }),
    relation!("a point on a spline of the model", true, true, |c| {
        let (point, curve) = (c.free_point(), c.fixed_curve(false));
        geometric(c, G::PointOnCurve { point, curve });
        Box::new(move |m| zero("the point", m.off(m.at(point), curve)?))
    }),
    relation!("the middle of a line on a held point", true, true, |c| {
        let (point, curve) = (c.held_point(), c.line(false));
        geometric(c, G::Midpoint { point, curve });
        Box::new(move |m| {
            m.along(curve)?;
            let [a, b] = m.ends(curve);
            zero("the middle", (m.at(point) - (a + b) * 0.5).length())
        })
    }),
    relation!("the middle of an arc on a held point", true, true, |c| {
        let (point, curve) = (c.held_point(), c.arc(false));
        geometric(c, G::Midpoint { point, curve });
        Box::new(move |m| {
            m.round(curve)?;
            let c = m.curve(curve)?;
            zero("the middle", (m.at(point) - c.curve.eval((c.t0 + c.t1) / 2.0)).length())
        })
    }),
    relation!("a point at a third of an arc", true, true, |c| {
        let (point, curve) = (c.held_point(), c.arc(false));
        value(
            c,
            V::CurveFraction {
                point,
                curve,
                value: 0.3,
            },
        );
        Box::new(move |m| {
            m.round(curve)?;
            let c = m.curve(curve)?;
            zero(
                "the place",
                (m.at(point) - c.curve.eval(c.t0 + 0.3 * (c.t1 - c.t0))).length(),
            )
        })
    }),
    relation!("a line parallel to a held one", true, true, |c| {
        let (line_a, line_b) = (c.line(false), c.line(true));
        geometric(c, G::Parallel { line_a, line_b });
        Box::new(move |m| zero("the sine", m.along(line_a)?.cross(m.along(line_b)?).length()))
    }),
    relation!("a line perpendicular to a held one", true, true, |c| {
        let (line_a, line_b) = (c.line(false), c.line(true));
        geometric(
            c,
            G::Perpendicular {
                curve_a: line_a,
                curve_b: line_b,
            },
        );
        Box::new(move |m| zero("the cosine", m.along(line_a)?.dot(m.along(line_b)?)))
    }),
    relation!("a line collinear with a held one", true, true, |c| {
        let (line_a, line_b) = (c.line(false), c.line(true));
        geometric(c, G::Collinear { line_a, line_b });
        Box::new(move |m| {
            m.along(line_a)?;
            let [a, b] = m.ends(line_a);
            zero("the start", m.off(a, line_b)?)?;
            zero("the end", m.off(b, line_b)?)
        })
    }),
    relation!("two points symmetric about a held line", true, true, |c| {
        let (a, b, line) = (c.free_point(), c.free_point(), c.line(true));
        geometric(c, G::Symmetric { a, b, line });
        Box::new(move |m| {
            zero("the middle", m.off((m.at(a) + m.at(b)) * 0.5, line)?)?;
            zero("the way across", (m.at(b) - m.at(a)).dot(m.along(line)?))
        })
    }),
    relation!("a line between two held points as their axis", true, true, |c| {
        let (a, b, line) = (c.held_point(), c.held_point(), c.line(false));
        geometric(c, G::Symmetric { a, b, line });
        Box::new(move |m| {
            zero("the middle", m.off((m.at(a) + m.at(b)) * 0.5, line)?)?;
            zero("the way across", (m.at(b) - m.at(a)).dot(m.along(line)?))
        })
    }),
    relation!("a line touching a held circle", true, false, |c| {
        let (curve_a, curve_b) = (c.line(false), c.circle(true));
        geometric(c, G::Tangent { curve_a, curve_b });
        Box::new(move |m| {
            m.along(curve_a)?;
            let (center, radius, _) = m.round(curve_b)?;
            zero("the distance", m.off(center, curve_a)? - radius)
        })
    }),
    relation!("a line perpendicular to a held circle", true, false, |c| {
        let (curve_a, curve_b) = (c.line(false), c.circle(true));
        geometric(c, G::Perpendicular { curve_a, curve_b });
        Box::new(move |m| {
            m.along(curve_a)?;
            zero("the centre", m.off(m.round(curve_b)?.0, curve_a)?)
        })
    }),
    relation!("an arc perpendicular to a held line", true, false, |c| {
        let (curve_a, curve_b) = (c.arc(false), c.line(true));
        geometric(c, G::Perpendicular { curve_a, curve_b });
        Box::new(move |m| zero("the centre", m.off(m.round(curve_a)?.0, curve_b)?))
    }),
    relation!("a circle touching a held line", true, false, |c| {
        let (curve_a, curve_b) = (c.circle(false), c.line(true));
        geometric(c, G::Tangent { curve_a, curve_b });
        Box::new(move |m| {
            let (center, radius, _) = m.round(curve_a)?;
            zero("the distance", m.off(center, curve_b)? - radius)
        })
    }),
    relation!("an arc touching a held line", true, false, |c| {
        let (curve_a, curve_b) = (c.arc(false), c.line(true));
        geometric(c, G::Tangent { curve_a, curve_b });
        Box::new(move |m| {
            let (center, radius, _) = m.round(curve_a)?;
            zero("the distance", m.off(center, curve_b)? - radius)
        })
    }),
    relation!("a circle touching a held circle", true, false, |c| {
        let (curve_a, curve_b) = (c.circle(false), c.circle(true));
        geometric(c, G::Tangent { curve_a, curve_b });
        Box::new(move |m| {
            let ((ca, ra, _), (cb, rb, _)) = (m.round(curve_a)?, m.round(curve_b)?);
            let apart = (ca - cb).length();
            let gap = [apart - (ra + rb), apart - (ra - rb).abs()];
            zero("the gap", if gap[0].abs() < gap[1].abs() { gap[0] } else { gap[1] })
        })
    }),
    relation!("an arc concentric with a held circle", true, false, |c| {
        let (a, b) = (c.arc(false), c.circle(true));
        geometric(c, G::Concentric { a, b });
        Box::new(move |m| zero("the centres", (m.round(a)?.0 - m.round(b)?.0).length()))
    }),
    relation!("an arc concentric with a held arc", false, true, |c| {
        let (a, b) = (c.arc(false), c.arc(true));
        geometric(c, G::Concentric { a, b });
        Box::new(move |m| zero("the centres", (m.round(a)?.0 - m.round(b)?.0).length()))
    }),
    relation!("an arc as large as a held arc", true, true, |c| {
        let (a, b) = (c.arc(false), c.arc(true));
        geometric(c, G::EqualRadius { a, b });
        Box::new(move |m| zero("the radius", m.round(a)?.1 - m.round(b)?.1))
    }),
    relation!("a line as long as a held one", true, true, |c| {
        let (line_a, line_b) = (c.line(false), c.line(true));
        geometric(c, G::EqualLength { line_a, line_b });
        Box::new(move |m| {
            let length = |e| m.ends(e)[0].dist(m.ends(e)[1]);
            zero("the length", length(line_a) - length(line_b))
        })
    }),
    relation!("a distance from a held point", true, true, |c| {
        let (a, b, d) = (c.free_point(), c.held_point(), c.number(1.0, 200.0));
        value(c, V::PointPointDistance { a, b, value: d });
        Box::new(move |m| zero("the distance", m.at(a).dist(m.at(b)) - d))
    }),
    relation!("a distance from a held line", true, true, |c| {
        let (point, line, d) = (c.free_point(), c.line(true), c.number(1.0, 200.0));
        value(c, V::PointLineDistance { point, line, value: d });
        Box::new(move |m| zero("the distance", m.off(m.at(point), line)? - d))
    }),
    relation!("the distance of a line from a held one", true, true, |c| {
        let (line_a, line_b, d) = (c.line(false), c.line(true), c.number(1.0, 200.0));
        value(
            c,
            V::LineLineDistance {
                line_a,
                line_b,
                value: d,
            },
        );
        Box::new(move |m| {
            zero("the sine", m.along(line_a)?.cross(m.along(line_b)?).length())?;
            zero("the distance", m.off(m.ends(line_a)[0], line_b)? - d)
        })
    }),
    relation!("an angle with a held line", true, true, |c| {
        let (line_a, line_b, angle) = (c.line(true), c.line(false), c.number(0.1, 3.0));
        value(
            c,
            V::Angle {
                line_a,
                line_b,
                supplementary: false,
                value: angle,
            },
        );
        Box::new(move |m| {
            let cosine = m.along(line_a)?.dot(m.along(line_b)?);
            zero("the angle", acos(cosine.clamp(-1.0, 1.0)) - angle)
        })
    }),
    relation!("the radius of an arc through a held start", true, true, |c| {
        let (circle, d) = (c.arc(false), c.number(1.0, 200.0));
        let (start, _) = c.sketch.entity(circle).geometry.ends().expect("an arc has ends");
        geometric(c, G::Fix { point: start });
        value(c, V::Radius { circle, value: d });
        Box::new(move |m| zero("the radius", m.round(circle)?.1 - d))
    }),
];

/// The relations that set the size of the free entity.
const SIZED: [&str; 3] = [
    "an arc as large as a held arc",
    "a line as long as a held one",
    "the radius of an arc through a held start",
];

/// Whether every entity of `after` keeps its share of the size it has in `before`: the length of a line, the radius of
/// a circle and of an arc.
fn kept(before: &Sketch, after: &Sketch) -> Result<(), String> {
    let size = |s: &Sketch, geometry: &EntityGeometry<SketchPointId>| {
        let apart = |a: SketchPointId, b: SketchPointId| s.point(a).position.dist(s.point(b).position);
        match geometry {
            EntityGeometry::Line(l) => Some(apart(l.start, l.end)),
            EntityGeometry::Circle(c) => Some(c.radius),
            EntityGeometry::Arc(a) => Some(apart(a.center, a.start)),
            _ => None,
        }
    };
    for (id, e) in before.entities() {
        if let (Some(was), Some(is)) = (size(before, &e.geometry), size(after, &after.entity(id).geometry))
            && is < KEPT * was
        {
            return Err(format!("{} shrinks from {was} to {is}", e.name.to_text()));
        }
    }
    Ok(())
}

/// Runs every relation from many starts; what goes wrong, by relation.
fn explore(space: SketchSpace, starts: u64) -> Vec<String> {
    let mut wrong = Vec::new();
    let in_space = space == SketchSpace::Spatial;
    for relation in RELATIONS {
        if !(if in_space { relation.in_space } else { relation.in_plane }) {
            continue;
        }
        for seed in 0..starts {
            let mut case = Case::new(space, seed);
            let check = (relation.put)(&mut case);
            let found = match case.sketch.edit(&[]) {
                Ok((solved, _)) => check(&Measured(&solved)).and_then(|()| match SIZED.contains(&relation.name) {
                    true => Ok(()),
                    false => kept(&case.sketch, &solved),
                }),
                Err(e) => Err(format!("{e:?}").chars().take(40).collect()),
            };
            if let Err(e) = found {
                wrong.push(format!("{} | start {seed}: {e}", relation.name));
            }
        }
    }
    wrong
}

#[test]
fn a_free_entity_satisfies_every_relation_from_everywhere_in_the_plane() {
    let wrong = explore(SketchSpace::Planar, STARTS);
    assert!(wrong.is_empty(), "{} fail:\n{}", wrong.len(), wrong.join("\n"));
}

#[test]
fn a_free_entity_satisfies_every_relation_from_everywhere_in_space() {
    let wrong = explore(SketchSpace::Spatial, STARTS);
    assert!(wrong.is_empty(), "{} fail:\n{}", wrong.len(), wrong.join("\n"));
}

#[test]
fn a_point_far_below_a_circle_in_space_comes_to_lie_on_it() {
    // The tangent at the foot of the point turns by an eighth of a turn and more on the way: whatever the direction
    // across it, the error along the axis of the circle stays in the equations.
    let center = Vec3::new(15.0, 5.0, 20.0);
    let places = [-60.0, -25.0, -10.0, 3.0, 15.0, 22.0, 40.0];
    for x in places {
        for y in places {
            for z in [-15.0, 0.0, 10.0, 19.0, 25.0] {
                let start = Vec3::new(x, y - 10.5, z);
                let mut s = Sketch::new_spatial(sketch_name(), ground());
                let point = s.insert_point(start).0;
                let frame = Frame::new(center, Vec3::Z, Vec3::X).expect("a frame");
                let curve = entity(
                    &mut s,
                    EntityGeometry::FixedCurve(FixedCurveEntity {
                        curve: Arc::new(Curve::Circle(Circle::new(frame, 8.0))),
                        t0: 0.0,
                        t1: std::f64::consts::TAU,
                        ends: None,
                        on_faces: None,
                    }),
                );
                constrain(&mut s, Constraint::Geometric(G::PointOnCurve { point, curve }));
                let (solved, _) = s.edit(&[]).expect("solves");
                let at = solved.point(point).position;
                let way = (start - center).xy().normalized().expect("a start beside the axis") * 8.0;
                assert!(
                    at.dist(center + way.with_z(0.0)) < 1e-4,
                    "from {start:?} to {at:?}, not the nearest place"
                );
                assert_eq!(solved.analysis().degrees_of_freedom, 1);
            }
        }
    }
}

#[test]
fn the_middle_of_a_free_arc_goes_to_a_held_point_wherever_that_is() {
    for (x, y) in [(30.0, 20.0), (30.0, 0.0), (24.0, -10.0), (0.0, 0.0), (-400.0, 300.0)] {
        let at = |x: f64, y: f64| Vec3::new(x, y, 0.0);
        let (s, names) = build(&[
            SketchEdit::AddPoint {
                position: at(20.0, -8.0),
            },
            SketchEdit::AddPoint {
                position: at(26.0, -10.0),
            },
            SketchEdit::AddShape {
                shape: Shape::ArcThrough {
                    start: created(0, 0),
                    end: created(1, 0),
                    through: at(23.0, -14.0),
                },
                construction: false,
            },
            SketchEdit::AddPoint { position: at(x, y) },
            condition(G::Fix { point: created(3, 0) }),
            condition(G::Midpoint {
                point: created(3, 0),
                curve: created(2, 0),
            }),
        ]);
        let arc = s.entity_id(&names[2][0]).expect("the arc");
        let c = s.entity_curve(arc).expect("a valid arc").expect("an arc");
        let middle = c.curve.eval((c.t0 + c.t1) / 2.0);
        assert!(middle.dist(at(x, y)) < HELD, "at ({x}, {y}): {middle:?}");
        assert_eq!(s.analysis().degrees_of_freedom, 3, "at ({x}, {y})");
    }
}

/// Two lines at a right angle or parallel, 10 and 20 long, that a relation turns by a right angle against each other;
/// the lines, and whether they become parallel.
struct RightAngle {
    /// Whether both lengths are dimensioned.
    sized: bool,
    /// Whether the second line starts where the first one ends.
    joined: bool,
    /// Whether the second line is held.
    held: bool,
    /// Whether the lines stand at a right angle and become parallel, else the other way around.
    parallel: bool,
}

impl RightAngle {
    fn solved(&self) -> Result<[Vec3; 2], String> {
        let mut s = Sketch::new(sketch_name(), ground());
        let mut at = |x: f64, y: f64| s.insert_point(Vec3::new(x, y, 0.0)).0;
        let (a, b) = (at(0.0, 0.0), at(10.0, 0.0));
        let (from, c) = if self.joined {
            ((10.0, 0.0), b)
        } else {
            ((30.0, 5.0), at(30.0, 5.0))
        };
        let d = match self.parallel {
            true => at(from.0, from.1 + 20.0),
            false => at(from.0 + 20.0, from.1),
        };
        let (line_a, line_b) = (line(&mut s, a, b), line(&mut s, c, d));
        if self.sized {
            for (a, b, value) in [(a, b, 10.0), (c, d, 20.0)] {
                constrain(&mut s, Constraint::Value(V::PointPointDistance { a, b, value }));
            }
        }
        if self.held {
            for point in [c, d] {
                constrain(&mut s, Constraint::Geometric(G::Fix { point }));
            }
        }
        let relation = match self.parallel {
            true => G::Parallel { line_a, line_b },
            false => G::Perpendicular {
                curve_a: line_a,
                curve_b: line_b,
            },
        };
        constrain(&mut s, Constraint::Geometric(relation));
        let (solved, _) = s.edit(&[]).map_err(|e| format!("{e:?}"))?;
        let way = |a: SketchPointId, b: SketchPointId| solved.point(b).position - solved.point(a).position;
        Ok([way(a, b), way(c, d)])
    }
}

#[test]
fn lines_turn_by_a_right_angle_instead_of_losing_their_length() {
    // Turning changes neither relation at first order there, only the length of the lines does.
    for bits in 0..16_u8 {
        let case = RightAngle {
            sized: bits & 1 != 0,
            joined: bits & 2 != 0,
            held: bits & 4 != 0,
            parallel: bits & 8 != 0,
        };
        let [a, b] = case.solved().unwrap_or_else(|e| panic!("{bits:04b}: {e}"));
        let off = match case.parallel {
            true => a.cross(b).length(),
            false => a.dot(b).abs(),
        };
        assert!(off < HELD * a.length() * b.length(), "{bits:04b}: {a:?} {b:?}");
        // Held or dimensioned they keep their lengths; free lines may give up some of it, but do not vanish.
        let least = if case.sized || (case.held && !case.joined) {
            1.0 - 1e-7
        } else {
            KEPT
        };
        assert!(
            a.length() > 10.0 * least && b.length() > 20.0 * least,
            "{bits:04b}: {a:?} {b:?}"
        );
    }
}
