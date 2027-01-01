//! The links of a sketch in a plane to an object outside it: every relation, every dimension and every way to draw onto
//! the object, each with a check that measures the solved sketch against the image of the object as the scene or the
//! model has it.

use std::f64::consts::FRAC_PI_2;

use pm_naming::Name;
use pm_numerics::{Vec2, sin};
use pm_protocol::sketch::{
    ConstraintSpec as C, CurvePoint, DerivationKindSpec, EntitySpec, PierceNear, SketchOp, SketchRef as R,
    SplineEndsSpec,
};
use pm_protocol::sketch_pattern::{SketchDirectionSpec, SketchLinearStepSpec, SketchPatternSpec, SketchSpacing};
use pm_sketch::{EntityGeometry, Sketch, SketchObject};

use crate::bench::{Bench, Created, Refused, circle, con, created, derive, geometry, line, position, pt};
use crate::shape::{Image, Kind};
use crate::smooth::{can_be_continued, continued};

/// How far what a link holds may be off where the check measures it, in mm (for a direction the sine of the angle, over
/// the lengths of the scenes): ten times the linear resolution, above what the solver leaves and far below a jump.
const MEASURED: f64 = 1e-6;

/// How far the two halves of a curve may differ in length, in mm: the error of measuring them by chords.
pub const HALVES: f64 = 1e-3;

/// A length no line and no circle of a link shrinks to, in mm: one that does collapsed instead of holding the link.
pub const COLLAPSED: f64 = 1e-3;

/// What a link is made on.
pub struct Target<'a> {
    pub bench: &'a mut Bench,
    /// The sketch that is linked.
    pub sketch: Name,
    /// The object outside it.
    pub source: Name,
    /// The vertex or the point where the curve of the object starts.
    pub end: Option<Name>,
    /// The image of the object.
    pub image: Image,
}

impl Target<'_> {
    /// The object as an operation names it.
    pub fn src(&mut self) -> R {
        self.bench.n(&self.source.clone())
    }

    pub fn edit(&mut self, ops: &[SketchOp]) -> Result<Created, Refused> {
        self.bench.edit(&self.sketch.clone(), ops)
    }
}

/// A solved sketch with the image of the object it is linked to.
pub struct View<'a> {
    pub sketch: &'a Sketch,
    pub image: &'a Image,
}

impl View<'_> {
    pub fn at(&self, point: &Name) -> Vec2 {
        position(self.sketch, point).xy()
    }

    pub fn geometry(&self, entity: &Name) -> EntityGeometry<Name> {
        geometry(self.sketch, entity)
    }

    pub fn ends(&self, entity: &Name) -> [Vec2; 2] {
        let (a, b) = self.geometry(entity).ends().expect("a curve with ends");
        [self.at(&a), self.at(&b)]
    }

    /// The centre and the radius of a circle that has not collapsed.
    fn round(&self, entity: &Name) -> Result<(Vec2, f64), String> {
        match self.geometry(entity) {
            EntityGeometry::Circle(c) if c.radius > COLLAPSED => Ok((self.at(&c.center), c.radius)),
            EntityGeometry::Circle(_) => Err("the circle collapsed".to_string()),
            other => panic!("no circle: {other:?}"),
        }
    }

    /// The place where the curve of the image starts.
    fn start(&self) -> Vec2 {
        self.image.at(self.image.range().0)
    }

    /// The image of the centre of the object.
    pub fn center(&self) -> Vec2 {
        self.image.center().expect("a centre")
    }
}

/// What a check finds: nothing, or what is off.
pub type Found = Result<(), String>;

/// The check of a link on the sketch as it is solved now.
pub type Check = Box<dyn Fn(&View<'_>) -> Found>;

/// A link of a sketch to an object outside it.
#[derive(Clone, Copy)]
pub struct Link {
    pub name: &'static str,
    /// Whether it holds on an object with this image; on another one the sketch has to say that it does not.
    pub fits: fn(&Image) -> bool,
    /// Whether it is drawn onto the vertex or the point where the curve starts, and goes with it.
    pub on_end: bool,
    /// Makes it on an object whose image it fits; none where the object lacks what it is drawn onto.
    pub make: fn(&mut Target<'_>) -> Option<Result<Check, Refused>>,
}

pub fn is_near(what: &str, got: f64, want: f64, within: f64) -> Found {
    match (got - want).abs() <= within {
        true => Ok(()),
        false => Err(format!("{what} is {got}, not {want}")),
    }
}

pub fn near(what: &str, got: f64, want: f64) -> Found {
    is_near(what, got, want, MEASURED)
}

pub fn at_place(what: &str, got: Vec2, want: Vec2) -> Found {
    is_near(&format!("the distance of {what}"), (got - want).length(), 0.0, MEASURED)
}

fn along(ends: [Vec2; 2]) -> Result<Vec2, String> {
    let d = ends[1] - ends[0];
    match d.length() > COLLAPSED {
        true => Ok(d.normalized().expect("a direction")),
        false => Err("the line collapsed".to_string()),
    }
}

/// The mirror image of `p` at the line through `on` along the unit vector `along`.
pub fn reflected(p: Vec2, on: Vec2, along: Vec2) -> Vec2 {
    let foot = on + along * (p - on).dot(along);
    foot * 2.0 - p
}

/// Where a link puts its own points beside the object, in mm: off every symmetry of the scenes.
pub const BESIDE: Vec2 = Vec2 { x: 3.0, y: 2.0 };

/// The value of the distances the links hold, in mm.
pub const DISTANCE: f64 = 7.0;

/// The number of instances of the patterns of the links.
pub const INSTANCES: u32 = 4;

/// The third instance of a pattern in one direction.
const THIRD: (u32, u32) = (3, 1);

/// The angle the links hold, in rad.
pub const ANGLE: f64 = 0.5;

/// Makes a link by `ops`, checked by `check` on the names of the first object of each.
pub fn by(
    t: &mut Target<'_>,
    ops: &[SketchOp],
    check: impl Fn(&View<'_>, &[Name]) -> Found + 'static,
) -> Option<Result<Check, Refused>> {
    // An operation that creates nothing is called by the sketch.
    let nothing = t.sketch.clone();
    Some(t.edit(ops).map(|created| -> Check {
        let first = |names: &Vec<Name>| names.first().unwrap_or(&nothing).clone();
        let names: Vec<Name> = created.iter().map(first).collect();
        Box::new(move |view| check(view, &names))
    }))
}

/// Makes a line beside the object and the relation of it to the object that `relate` gives for the two.
fn by_line(
    t: &mut Target<'_>,
    relate: fn(R, R) -> C<R>,
    check: impl Fn(&View<'_>, [Vec2; 2]) -> Found + 'static,
) -> Option<Result<Check, Refused>> {
    let (src, q) = (t.src(), t.image.point());
    let ops = [
        pt(q + BESIDE),
        pt(q + BESIDE * 4.0),
        line(created(0), created(1)),
        con(relate(created(2), src)),
    ];
    by(t, &ops, move |v, n| check(v, v.ends(&n[2])))
}

pub fn is_point(image: &Image) -> bool {
    image.kind() == Kind::Point
}

/// Whether the image is a line, be it that of a straight curve or of a conic seen edge on.
pub fn is_line(image: &Image) -> bool {
    matches!(image.kind(), Kind::Line | Kind::EdgeOn)
}

/// Whether the object is a plane, to which only a 3D sketch is linked.
fn is_plane(image: &Image) -> bool {
    image.kind() == Kind::Plane
}

pub fn is_round(image: &Image) -> bool {
    matches!(image.kind(), Kind::Circle | Kind::Arc)
}

fn is_curve(image: &Image) -> bool {
    !matches!(image.kind(), Kind::Point | Kind::EndOn | Kind::Plane)
}

/// Whether the image is a curve the solver knows a tangency with where it ends.
fn has_tangent_end(image: &Image) -> bool {
    matches!(image.kind(), Kind::Line | Kind::Arc | Kind::Free) && !image.is_closed()
}

/// The operation that repeats `seeds` along a line, to the right without one, each `distance` from the one before.
pub fn repeat_along(seeds: Vec<R>, along: Option<R>, distance: f64) -> SketchOp {
    SketchOp::AddPattern {
        seeds,
        layout: SketchPatternSpec::Linear {
            first: SketchDirectionSpec {
                step: SketchLinearStepSpec::New {
                    along,
                    reverse: false,
                    distance,
                },
                spacing: SketchSpacing::Step,
                count: INSTANCES,
            },
            second: None,
        },
        expressions: Default::default(),
        skipped: Vec::new(),
    }
}

/// The operation that repeats `seed` in a full turn about `center`.
fn repeat_about(seed: R, center: R) -> SketchOp {
    SketchOp::AddPattern {
        seeds: vec![seed],
        layout: SketchPatternSpec::Circular {
            center,
            count: INSTANCES,
            turn: None,
        },
        expressions: Default::default(),
        skipped: Vec::new(),
    }
}

impl View<'_> {
    /// The first entity the pattern repeats and the one that repeats it in the third instance, which is found by the
    /// name the first one gives it now.
    pub fn seed_and_third(&self) -> [Name; 2] {
        let (_, pattern) = self.sketch.patterns().next().expect("a pattern");
        let seed = self.sketch.entity(pattern.seeds[0]).name.clone();
        let third = Sketch::instance_name(&pattern.name, &seed, THIRD);
        [seed, third]
    }

    /// Checks that the third of the instances of a circle in a full turn lies across from it about `center`.
    fn is_across(&self, center: Vec2) -> Found {
        let [seed, third] = self.seed_and_third();
        let ((from, radius), (to, same)) = (self.round(&seed)?, self.round(&third)?);
        near("the radius", same, radius)?;
        match (from - center).length() > COLLAPSED {
            true => at_place("the centre", to, center * 2.0 - from),
            false => Err("the circle lies on the centre".to_string()),
        }
    }
}

/// Every link of the tests in a plane.
pub const LINKS: &[Link] = &[
    Link {
        name: "coincident",
        fits: is_point,
        on_end: false,
        make: |t| {
            // A line drawn beside the point, then put onto it: what stays of its start is the point.
            let (keep, q) = (t.src(), t.image.point());
            let ops = [
                pt(q + BESIDE),
                pt(q + BESIDE * 3.0),
                line(created(0), created(1)),
                SketchOp::MergePoints {
                    keep,
                    remove: created(0),
                },
            ];
            by(t, &ops, |v, n| at_place("the start", v.ends(&n[2])[0], v.image.point()))
        },
    },
    Link {
        name: "drawn onto",
        fits: is_point,
        on_end: false,
        make: |t| {
            let (src, q) = (t.src(), t.image.point());
            by(t, &[pt(q + BESIDE), line(src, created(0))], |v, n| {
                at_place("the start", v.ends(&n[1])[0], v.image.point())
            })
        },
    },
    Link {
        name: "point entity",
        fits: is_point,
        on_end: false,
        make: |t| {
            let ops = [SketchOp::AddEntity {
                geometry: EntitySpec::Point { point: t.src() },
                construction: true,
            }];
            by(t, &ops, |v, n| match v.geometry(&n[0]) {
                EntityGeometry::Point(p) => at_place("the point", v.at(&p.point), v.image.point()),
                other => Err(format!("no point: {other:?}")),
            })
        },
    },
    Link {
        name: "distance",
        fits: is_point,
        on_end: false,
        make: |t| {
            let (a, b, value) = (t.src(), created(0), DISTANCE);
            let beside = pt(t.image.point() + BESIDE);
            by(t, &[beside, con(C::PointPointDistance { a, b, value })], |v, n| {
                near("the distance", (v.at(&n[0]) - v.image.point()).length(), DISTANCE)
            })
        },
    },
    Link {
        name: "distances along the axes",
        fits: is_point,
        on_end: false,
        make: |t| {
            let (a, b, value) = (t.src(), created(0), DISTANCE);
            let ops = [
                pt(t.image.point() + Vec2::new(BESIDE.x, -BESIDE.y)),
                con(C::HorizontalDistance { a, b, value }),
                con(C::VerticalDistance { a, b, value }),
            ];
            by(t, &ops, |v, n| {
                let d = v.at(&n[0]) - v.image.point();
                near("the distance in x", d.x, DISTANCE)?;
                near("the distance in y", d.y, -DISTANCE)
            })
        },
    },
    Link {
        name: "aligned",
        fits: is_point,
        on_end: false,
        make: |t| {
            let (a, q) = (t.src(), t.image.point());
            let ops = [
                pt(q + BESIDE),
                pt(q + BESIDE * 2.0),
                con(C::HorizontalPoints { a, b: created(0) }),
                con(C::VerticalPoints { a, b: created(1) }),
            ];
            by(t, &ops, |v, n| {
                near("y", v.at(&n[0]).y, v.image.point().y)?;
                near("x", v.at(&n[1]).x, v.image.point().x)
            })
        },
    },
    Link {
        name: "symmetric with",
        fits: is_point,
        on_end: false,
        make: |t| {
            let (a, q) = (t.src(), t.image.point());
            let ops = [
                pt(q + Vec2::new(5.0, -10.0)),
                pt(q + Vec2::new(5.0, 10.0)),
                line(created(0), created(1)),
                con(C::Fix { point: created(0) }),
                con(C::Fix { point: created(1) }),
                pt(q + Vec2::new(9.0, 1.0)),
                con(C::Symmetric {
                    a,
                    b: created(5),
                    line: created(2),
                }),
            ];
            by(t, &ops, |v, n| {
                let (ends, p, q) = (v.ends(&n[2]), v.at(&n[5]), v.image.point());
                let d = along(ends)?;
                near("the middle from the axis", ((p + q) * 0.5 - ends[0]).cross(d), 0.0)?;
                near("the way across the axis", (p - q).dot(d), 0.0)
            })
        },
    },
    Link {
        name: "point on curve",
        // A curve seen end on is a point, and a point on it lies there.
        fits: |i| !is_point(i) && !is_plane(i),
        on_end: false,
        make: |t| {
            let (curve, start) = (t.src(), t.image.point() + BESIDE * 0.3);
            let ops = [
                pt(start),
                con(C::PointOnCurve {
                    point: created(0),
                    curve,
                }),
            ];
            by(t, &ops, |v, n| {
                // As a line does, a curve without a closed form runs on beyond its ends for a point on it.
                let p = v.at(&n[0]);
                match v.image.kind() {
                    Kind::EndOn => at_place("the point", p, v.image.point()),
                    Kind::Free if v.image.is_beyond(p) => Ok(()),
                    _ => near("the point from the curve", v.image.nearest(p).1, 0.0),
                }
            })
        },
    },
    Link {
        name: "midpoint",
        fits: |i| is_line(i) || has_tangent_end(i) || i.kind() == Kind::EndOn,
        on_end: false,
        make: |t| {
            let (curve, start) = (t.src(), t.image.point() + BESIDE);
            let ops = [
                pt(start),
                con(C::Midpoint {
                    point: created(0),
                    curve,
                }),
            ];
            by(t, &ops, |v, n| {
                let p = v.at(&n[0]);
                if is_line(v.image) || v.image.kind() == Kind::EndOn {
                    return at_place("the middle", p, v.image.point());
                }
                let ((a, b), (at, apart)) = (v.image.range(), v.image.nearest(p));
                near("the middle from the curve", apart, 0.0)?;
                let halves = v.image.length(a, at) - v.image.length(at, b);
                is_near("the difference of the halves", halves, 0.0, HALVES)
            })
        },
    },
    Link {
        name: "parallel",
        fits: is_line,
        on_end: false,
        make: |t| {
            by_line(
                t,
                |line_a, line_b| C::Parallel { line_a, line_b },
                |v, ends| near("the sine", along(ends)?.cross(v.image.direction()), 0.0),
            )
        },
    },
    Link {
        name: "perpendicular",
        fits: is_line,
        on_end: false,
        make: |t| {
            by_line(
                t,
                |line_a, line_b| C::Perpendicular {
                    curve_a: line_a,
                    curve_b: line_b,
                },
                |v, ends| near("the cosine", along(ends)?.dot(v.image.direction()), 0.0),
            )
        },
    },
    Link {
        name: "collinear",
        fits: is_line,
        on_end: false,
        make: |t| {
            by_line(
                t,
                |line_a, line_b| C::Collinear { line_a, line_b },
                |v, ends| {
                    along(ends)?;
                    near("the start from the line", v.image.nearest(ends[0]).1, 0.0)?;
                    near("the end from the line", v.image.nearest(ends[1]).1, 0.0)
                },
            )
        },
    },
    Link {
        name: "equal length",
        fits: is_line,
        on_end: false,
        make: |t| {
            by_line(
                t,
                |line_a, line_b| C::EqualLength { line_a, line_b },
                |v, [a, b]| {
                    let [from, to] = v.image.span();
                    near("the length", (b - a).length(), (to - from).length())
                },
            )
        },
    },
    Link {
        name: "symmetric about",
        fits: is_line,
        on_end: false,
        make: |t| {
            let (line, q) = (t.src(), t.image.point());
            let across = t.image.direction().perpendicular();
            let ops = [
                pt(q + across * 4.0),
                pt(q - across * 3.0),
                con(C::Symmetric {
                    a: created(0),
                    b: created(1),
                    line,
                }),
            ];
            by(t, &ops, |v, n| {
                let (a, b) = (v.at(&n[0]), v.at(&n[1]));
                near("the middle from the line", v.image.nearest((a + b) * 0.5).1, 0.0)?;
                near("the way across", along([a, b])?.dot(v.image.direction()), 0.0)
            })
        },
    },
    Link {
        name: "distance from a line",
        fits: is_line,
        on_end: false,
        make: |t| {
            let (line, q) = (t.src(), t.image.point());
            let start = q - t.image.direction().perpendicular() * 4.0;
            let (point, value) = (created(0), DISTANCE);
            by(
                t,
                &[pt(start), con(C::PointLineDistance { point, line, value })],
                |v, n| {
                    near(
                        "the distance",
                        v.image.direction().cross(v.at(&n[0]) - v.start()),
                        -DISTANCE,
                    )
                },
            )
        },
    },
    Link {
        name: "distance of a line",
        fits: is_line,
        on_end: false,
        make: |t| {
            let (line_a, q) = (t.src(), t.image.point());
            let (d, across) = (t.image.direction(), t.image.direction().perpendicular());
            let ops = [
                pt(q + across * 4.0),
                pt(q + across * 4.0 + d * 6.0),
                line(created(0), created(1)),
                con(C::LineLineDistance {
                    line_a,
                    line_b: created(2),
                    value: DISTANCE,
                }),
            ];
            by(t, &ops, |v, n| {
                let (from, d, ends) = (v.start(), v.image.direction(), v.ends(&n[2]));
                along(ends)?;
                near("the distance of the start", d.cross(ends[0] - from), DISTANCE)?;
                near("the distance of the end", d.cross(ends[1] - from), DISTANCE)
            })
        },
    },
    Link {
        name: "angle",
        fits: is_line,
        on_end: false,
        make: |t| {
            let (q, d) = (t.image.point(), t.image.direction());
            let ends = [q + d.perpendicular() * 2.0, q + d.perpendicular() * 6.0 + d * 6.0];
            let made = match t.edit(&[pt(ends[0]), pt(ends[1]), line(created(0), created(1))]) {
                Ok(made) => made,
                Err(e) => return Some(Err(e)),
            };
            t.bench.update().expect("a free line");
            // The dimension the UI offers for the two lines, in the sector it is offered in.
            let (sketch, source, drawn) = (t.sketch.clone(), t.source.clone(), made[2][0].clone());
            let picks = [(t.bench.id(&source), 0), (t.bench.id(&drawn), 0)];
            let offered = t.bench.candidates(&sketch, &picks).expect("both lie in the sketch");
            let angle = offered.into_iter().find_map(|c| match c {
                C::Angle {
                    line_a,
                    line_b,
                    supplementary,
                    value,
                } if value < FRAC_PI_2 => Some(C::Angle {
                    line_a,
                    line_b,
                    supplementary,
                    value: ANGLE,
                }),
                _ => None,
            });
            let angle = angle.expect("two lines at an angle offer it");
            by(t, &[con(angle)], move |v, _| {
                let (d, image) = (along(v.ends(&drawn))?, v.image.direction());
                // From the line to the drawn one, either way along both.
                let sine = image.cross(d) * image.dot(d).signum();
                near("the sine of the angle", sine, sin(ANGLE))
            })
        },
    },
    Link {
        name: "circle touching a line",
        fits: is_line,
        on_end: false,
        make: |t| {
            let (curve_b, q) = (t.src(), t.image.point());
            let across = t.image.direction().perpendicular();
            let ops = [
                pt(q + across * 5.0),
                circle(created(0), q + across * 2.0),
                con(C::Tangent {
                    curve_a: created(1),
                    curve_b,
                }),
            ];
            by(t, &ops, |v, n| {
                let (center, radius) = v.round(&n[1])?;
                near("the centre", v.image.direction().cross(center - v.start()), radius)
            })
        },
    },
    Link {
        name: "line touching a circle",
        // Seen edge on the circle is a line, and a line tangent to a line lies on it.
        fits: |i| is_round(i) || i.kind() == Kind::EdgeOn,
        on_end: false,
        make: |t| {
            if t.image.kind() == Kind::EdgeOn {
                return None;
            }
            let (curve_b, center, r) = (t.src(), t.image.center()?, t.image.radius());
            let ops = [
                pt(center + Vec2::new(r + 1.0, -4.0)),
                pt(center + Vec2::new(r + 2.0, 5.0)),
                line(created(0), created(1)),
                con(C::Tangent {
                    curve_a: created(2),
                    curve_b,
                }),
            ];
            by(t, &ops, |v, n| {
                let (ends, edge_on) = (v.ends(&n[2]), v.image.kind() == Kind::EdgeOn);
                let radius = if edge_on { 0.0 } else { v.image.radius() };
                near("the centre", along(ends)?.cross(v.center() - ends[0]), radius)
            })
        },
    },
    Link {
        name: "line perpendicular to a circle",
        // Seen edge on the circle is a line, which the line then stands on.
        fits: |i| is_round(i) || i.kind() == Kind::EdgeOn,
        on_end: false,
        make: |t| {
            if t.image.kind() == Kind::EdgeOn {
                return None;
            }
            let (curve_b, center, r) = (t.src(), t.image.center()?, t.image.radius());
            let ops = [
                pt(center + Vec2::new(r + 1.0, -4.0)),
                pt(center + Vec2::new(r + 6.0, 3.0)),
                line(created(0), created(1)),
                con(C::Perpendicular {
                    curve_a: created(2),
                    curve_b,
                }),
            ];
            by(t, &ops, |v, n| {
                let ends = v.ends(&n[2]);
                match v.image.kind() {
                    Kind::EdgeOn => near("the cosine", along(ends)?.dot(v.image.direction()), 0.0),
                    _ => near("the centre", along(ends)?.cross(v.center() - ends[0]), 0.0),
                }
            })
        },
    },
    Link {
        name: "circle touching a circle",
        fits: |i| is_round(i) || i.kind() == Kind::EdgeOn,
        on_end: false,
        make: |t| {
            if t.image.kind() == Kind::EdgeOn {
                return None;
            }
            let (curve_b, center, r) = (t.src(), t.image.center()?, t.image.radius());
            let ops = [
                pt(center + Vec2::new(r + 5.0, 1.0)),
                circle(created(0), center + Vec2::new(r + 3.0, 1.0)),
                con(C::Tangent {
                    curve_a: created(1),
                    curve_b,
                }),
            ];
            by(t, &ops, |v, n| {
                let (at, radius) = v.round(&n[1])?;
                match v.image.kind() {
                    Kind::EdgeOn => near("the centre from the line", v.image.nearest(at).1, radius),
                    _ => near("the centres", (at - v.center()).length(), radius + v.image.radius()),
                }
            })
        },
    },
    Link {
        name: "line tangent where the curve starts",
        fits: has_tangent_end,
        on_end: true,
        make: |t| {
            // Drawn onto the vertex where the curve starts, then made tangent to it.
            let (end, curve_b, a) = (t.end.clone()?, t.src(), t.image.range().0);
            let (end, p, d) = (t.bench.n(&end), t.image.at(a), t.image.tangent(a));
            let ops = [
                pt(p - d * 6.0 + d.perpendicular() * 1.5),
                line(end, created(0)),
                con(C::Tangent {
                    curve_a: created(1),
                    curve_b,
                }),
            ];
            by(t, &ops, |v, n| {
                let ends = v.ends(&n[1]);
                at_place("the end", ends[0], v.start())?;
                let tangent = v.image.tangent(v.image.range().0);
                near("the sine at the end", along(ends)?.cross(tangent), 0.0)
            })
        },
    },
    Link {
        name: "line perpendicular where the curve starts",
        fits: has_tangent_end,
        on_end: true,
        make: |t| {
            let (end, curve_b, a) = (t.end.clone()?, t.src(), t.image.range().0);
            let (end, p, d) = (t.bench.n(&end), t.image.at(a), t.image.tangent(a));
            let ops = [
                pt(p - d * 1.5 + d.perpendicular() * 6.0),
                line(end, created(0)),
                con(C::Perpendicular {
                    curve_a: created(1),
                    curve_b,
                }),
            ];
            by(t, &ops, |v, n| {
                let ends = v.ends(&n[1]);
                at_place("the end", ends[0], v.start())?;
                let tangent = v.image.tangent(v.image.range().0);
                near("the cosine at the end", along(ends)?.dot(tangent), 0.0)
            })
        },
    },
    Link {
        name: "spline tangent where the curve starts",
        fits: has_tangent_end,
        on_end: true,
        make: |t| {
            let (end, curve_b, a) = (t.end.clone()?, t.src(), t.image.range().0);
            let (end, p, d) = (t.bench.n(&end), t.image.at(a), t.image.tangent(a));
            let geometry = EntitySpec::InterpolatingSpline {
                points: vec![end, created(0), created(1)],
                ends: SplineEndsSpec::Open { start: None, end: None },
                nodes: None,
            };
            let ops = [
                pt(p - d * 6.0 + d.perpendicular() * 1.5),
                pt(p - d * 12.0 - d.perpendicular() * 1.5),
                SketchOp::AddEntity {
                    geometry,
                    construction: false,
                },
                con(C::Tangent {
                    curve_a: created(2),
                    curve_b,
                }),
            ];
            by(t, &ops, |v, n| {
                let EntityGeometry::InterpolatingSpline(spline) = v.geometry(&n[2]) else {
                    return Err("no spline".to_string());
                };
                let handle = spline.handles()[0].cloned().ok_or("the end has no handle")?;
                let from = v.at(&spline.points[0]);
                at_place("the end", from, v.start())?;
                let tangent = v.image.tangent(v.image.range().0);
                near("the sine at the end", along([from, v.at(&handle)])?.cross(tangent), 0.0)
            })
        },
    },
    Link {
        name: "spline by control points tangent where the curve starts",
        fits: |i| can_be_continued(i.kind(), i),
        on_end: true,
        make: |t| continued(t, 1, true),
    },
    Link {
        name: "spline G2 where the curve starts",
        fits: |i| can_be_continued(i.kind(), i),
        on_end: true,
        make: |t| continued(t, 2, true),
    },
    Link {
        name: "spline G3 where the curve starts",
        fits: |i| can_be_continued(i.kind(), i),
        on_end: true,
        make: |t| continued(t, 3, true),
    },
    Link {
        name: "concentric",
        fits: |i| is_round(i) || i.kind() == Kind::Ellipse,
        on_end: false,
        make: |t| {
            let (b, center) = (t.src(), t.image.center()?);
            let ops = [
                pt(center + BESIDE),
                circle(created(0), center + BESIDE * 2.0),
                con(C::Concentric { a: created(1), b }),
            ];
            by(t, &ops, |v, n| at_place("the centre", v.round(&n[1])?.0, v.center()))
        },
    },
    Link {
        name: "equal radius",
        fits: is_round,
        on_end: false,
        make: |t| {
            let (b, center) = (t.src(), t.image.center()?);
            let ops = [
                pt(center + BESIDE),
                circle(created(0), center + BESIDE * 2.0),
                con(C::EqualRadius { a: created(1), b }),
            ];
            by(t, &ops, |v, n| near("the radius", v.round(&n[1])?.1, v.image.radius()))
        },
    },
    Link {
        name: "drawn onto the centre",
        fits: is_curve,
        on_end: false,
        make: |t| {
            let (center, curve) = (t.image.center()?, t.bench.id(&t.source.clone()));
            let role = CurvePoint::Center;
            by(
                t,
                &[pt(center + BESIDE), line(R::PointOf { curve, role }, created(0))],
                |v, n| at_place("the start", v.ends(&n[1])[0], v.center()),
            )
        },
    },
    Link {
        name: "drawn onto the middle",
        // An arc has a point in its middle, whatever its image is.
        fits: |i| is_curve(i) && i.center().is_some() && !i.is_closed(),
        on_end: false,
        make: |t| {
            let (middle, curve) = (t.image.halfway(), t.bench.id(&t.source.clone()));
            let role = CurvePoint::Mid;
            by(
                t,
                &[pt(middle + BESIDE), line(R::PointOf { curve, role }, created(0))],
                |v, n| at_place("the start", v.ends(&n[1])[0], v.image.halfway()),
            )
        },
    },
    Link {
        name: "pierce",
        fits: |i| !is_point(i) && !is_plane(i) && !i.pierces().is_empty(),
        on_end: false,
        make: |t| {
            let (at, up) = *t.image.pierces().first()?;
            // A line drawn near it, then its start put onto the curve.
            let start = at + BESIDE * 0.1;
            let made = match t.edit(&[pt(start), pt(start + BESIDE * 3.0), line(created(0), created(1))]) {
                Ok(made) => made,
                Err(e) => return Some(Err(e)),
            };
            t.bench.update().expect("a free line");
            let (near_point, drawn) = (made[0][0].clone(), made[2][0].clone());
            let (curve, near) = (t.bench.id(&t.source.clone()), t.bench.id(&near_point));
            let ops = [SketchOp::MergePoints {
                keep: R::Pierce {
                    curve,
                    near: PierceNear::Point { name: near },
                },
                remove: R::Name { name: near },
            }];
            // The crossing in the direction of the one it was put on, or the only place where the curve touches.
            by(t, &ops, move |v, _| {
                let (start, places) = (v.ends(&drawn)[0], v.image.pierces());
                let same = places.iter().find(|(_, u)| *u == up).or(places.first());
                let (place, _) = same.ok_or("the curve pierces the plane nowhere")?;
                at_place("the start", start, *place)
            })
        },
    },
    Link {
        name: "converted",
        fits: |i| !is_plane(i),
        on_end: false,
        make: |t| {
            // Taken as geometry of the sketch, with a line of the user from its first point.
            let (id, sketch) = (t.bench.id(&t.source.clone()), t.sketch.clone());
            let made = match t.edit(&[derive(DerivationKindSpec::Convert, &[id], false)]) {
                Ok(made) => made,
                Err(e) => return Some(Err(e)),
            };
            t.bench.update().expect("converts");
            let solved = t.bench.solved(&sketch);
            let is_a_point = |n: &&Name| matches!(solved.object(n), Ok(SketchObject::Point(_)));
            let first = made[0].iter().find(is_a_point)?.clone();
            let from = position(solved, &first).xy();
            let start = t.bench.n(&first);
            by(t, &[pt(from + BESIDE), line(start, created(0))], |v, n| {
                let start = v.ends(&n[1])[0];
                // The point, an end of the curve, its centre, or an end of the line it is seen as; the image of a curve
                // without a closed form may turn back anywhere on it.
                let places = match v.image.kind() {
                    Kind::Point | Kind::EndOn => vec![v.image.point()],
                    Kind::Free => vec![v.image.at(v.image.nearest(start).0)],
                    Kind::EdgeOn => v.image.span().into_iter().chain([v.center()]).collect(),
                    _ => {
                        let (a, b) = v.image.range();
                        let ends = [v.image.at(a), v.image.at(b)];
                        ends.into_iter().chain(v.image.center()).collect()
                    }
                };
                let apart = places.into_iter().map(|p| (p - start).length());
                near(
                    "the start from a point of the curve",
                    apart.fold(f64::INFINITY, f64::min),
                    0.0,
                )
            })
        },
    },
    Link {
        name: "repeated",
        // A curve without a closed form is not repeated, and a plane is no curve.
        fits: |i| !matches!(i.kind(), Kind::Point | Kind::Free | Kind::Plane),
        on_end: false,
        make: |t| {
            let id = t.bench.id(&t.source.clone());
            let seed = R::Created { op: 0, index: 1 };
            let ops = [
                derive(DerivationKindSpec::Convert, &[id], false),
                repeat_along(vec![seed], None, DISTANCE),
            ];
            by(t, &ops, |v, _| {
                let [_, third] = v.seed_and_third();
                let geometry = v.geometry(&third);
                if let EntityGeometry::Circle(c) = &geometry {
                    near("the radius", c.radius, v.image.radius())?;
                }
                let ends = |a: Vec2, b: Vec2| vec![a, b];
                let image = match v.image.kind() {
                    Kind::EndOn => vec![v.image.point()],
                    Kind::Line | Kind::EdgeOn => v.image.span().to_vec(),
                    _ if v.image.is_closed() => vec![v.center()],
                    _ => {
                        let (a, b) = v.image.range();
                        [ends(v.image.at(a), v.image.at(b)), vec![v.center()]].concat()
                    }
                };
                let points: Vec<Vec2> = geometry.points().iter().map(|p| v.at(p)).collect();
                for place in image {
                    let there = place + Vec2::X * (2.0 * DISTANCE);
                    let apart = points
                        .iter()
                        .map(|p| (*p - there).length())
                        .fold(f64::INFINITY, f64::min);
                    near("a point of the curve in the third instance", apart, 0.0)?;
                }
                Ok(())
            })
        },
    },
    Link {
        name: "repeated along",
        fits: is_line,
        on_end: false,
        make: |t| {
            let (along, q) = (t.src(), t.image.point());
            let ops = [
                pt(q + BESIDE),
                circle(created(0), q + BESIDE * 2.0),
                repeat_along(vec![created(1)], Some(along), DISTANCE),
            ];
            by(t, &ops, |v, _| {
                let [seed, third] = v.seed_and_third();
                let way = v.round(&third)?.0 - v.round(&seed)?.0;
                near("the way", way.length(), 2.0 * DISTANCE)?;
                near("the way across the line", way.cross(v.image.direction()), 0.0)
            })
        },
    },
    Link {
        name: "repeated about",
        fits: is_point,
        on_end: false,
        make: |t| {
            let (center, q) = (t.src(), t.image.point());
            let ops = [
                pt(q + BESIDE),
                circle(created(0), q + BESIDE * 1.2),
                repeat_about(created(1), center),
            ];
            by(t, &ops, |v, _| v.is_across(v.image.point()))
        },
    },
    Link {
        name: "repeated about the centre",
        fits: is_curve,
        on_end: false,
        make: |t| {
            let (center, curve) = (t.image.center()?, t.bench.id(&t.source.clone()));
            let role = CurvePoint::Center;
            let ops = [
                pt(center + BESIDE),
                circle(created(0), center + BESIDE * 1.2),
                repeat_about(created(1), R::PointOf { curve, role }),
            ];
            by(t, &ops, |v, _| v.is_across(v.center()))
        },
    },
];
