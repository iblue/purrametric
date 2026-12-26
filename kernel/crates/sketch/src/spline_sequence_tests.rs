//! Random sequences of edits on splines of both kinds, open and closed, between lines, arcs, circles and conics, in the
//! plane and in space: drawing, relating their ends, showing handles, inserting and deleting points, raising,
//! converting, splitting, trimming, extending, bridging, mirroring, repeating, merging points, changing values,
//! deleting relations and curves, and dragging. The sketch is measured on the curves themselves: that a spline runs
//! through its points and leaves its ends along its legs, that an edit which keeps the curve keeps it, that a tangent
//! is one, and that nothing moves that no relation asks to move. The equations of the solver are not used. A sequence
//! depends on its number only, so that one that fails is found again.

use pm_geometric_algorithms::prelude::GeometricAlgorithmsCurve;
use pm_geometry::{Continuity, CubicEnds, CurveEval};
use pm_naming::Name;
use pm_numerics::{LINEAR_RESOLUTION, SplitMix64, Vec3};

use crate::bridge::{BridgeContact, BridgeEnd};
use crate::constraint::{Constraint, GeometricConstraint as G};
use crate::curve::EntityCurve;
use crate::edit::{SketchEdit, SketchRef, SplitPlace};
use crate::entity::{CircleEntity, ControlPointSplineEntity, EntityGeometry, InterpolatingSplineEntity, LineEntity};
use crate::id::{EntityId, SketchPointId};
use crate::pattern::{PatternAxis, PatternSpec};
use crate::sequence_tests::{Act, Doing, STAYS_AT_A_TOUCH, SketchEdits, chosen};
use crate::shape::Shape;
use crate::sketch::{Sketch, SketchSpace};
use crate::test_support::{created, empty, ground, named, sketch_name};

/// How many sequences run in every build.
const SEQUENCES: u64 = 60;

/// The acts of a sequence.
const ACTS: u32 = 25;

/// The first acts of a sequence draw, so that there is something to edit.
const DRAWN_FIRST: u32 = 3;

/// Half the side of the cube the sketches are drawn in, in mm.
const HALF: f64 = 50.0;

/// How far a place may be off, in mm: five linear resolutions, because a solve ends within one per equation and a
/// place measured here depends on a few.
const OFF: f64 = 5.0 * LINEAR_RESOLUTION;

/// How far a solved sketch may move when it is solved again, in mm: a G3 is known by the third derivative of a curve,
/// which leaves its control points a few hundred times the residual of the solve.
const LOOSE: f64 = 0.002;

/// How many places of a curve are measured.
const PLACES: u32 = 60;

type Geometry = EntityGeometry<SketchPointId>;

/// Draws the acts of one sequence.
struct Hand {
    random: SplitMix64,
    space: SketchSpace,
}

impl Hand {
    fn below(&mut self, n: usize) -> usize {
        self.random.below(n as u64) as usize
    }

    fn once_in(&mut self, n: usize) -> bool {
        self.below(n) == 0
    }

    /// One of the list; none of an empty one.
    fn of<T: Clone>(&mut self, list: &[T]) -> Option<T> {
        (!list.is_empty()).then(|| list[self.below(list.len())].clone())
    }

    /// A place, half of the time on a grid of 10 mm, so that things lie on each other.
    fn place(&mut self) -> Vec3 {
        let on_grid = self.once_in(2);
        let mut next = || {
            let v = self.random.between(-HALF, HALF);
            if on_grid { (v / 10.0).round() * 10.0 } else { v }
        };
        let (x, y, z) = (next(), next(), next());
        Vec3::new(x, y, if self.space == SketchSpace::Spatial { z } else { 0.0 })
    }

    fn entity(&mut self, s: &Sketch, kind: impl Fn(&Geometry) -> bool) -> Option<EntityId> {
        let all: Vec<EntityId> = s
            .entities()
            .filter(|(_, e)| kind(&e.geometry))
            .map(|(id, _)| id)
            .collect();
        self.of(&all)
    }

    fn point(&mut self, s: &Sketch) -> SketchPointId {
        let all: Vec<SketchPointId> = s.points().map(|(id, _)| id).collect();
        self.of(&all).expect("the origin")
    }

    /// A point to draw from: once in four one of the sketch that `drawn`, the points drawn from so far, has not, else a
    /// new one.
    fn end(&mut self, s: &Sketch, edits: &mut SketchEdits, drawn: &mut Vec<SketchPointId>) -> SketchRef {
        let known = self.point(s);
        if self.once_in(4) && !drawn.contains(&known) {
            drawn.push(known);
            return named(&s.point(known).name);
        }
        edits.push(SketchEdit::AddPoint { position: self.place() });
        created(edits.len() - 1, 0)
    }

    /// A spline of one kind or the other, or what it meets: a line, an arc, a circle or a conic.
    fn draw(&mut self, s: &Sketch) -> SketchEdits {
        let (mut edits, mut drawn) = (Vec::new(), Vec::new());
        let geometry = match self.below(8) {
            0..3 => {
                let closed = self.once_in(4);
                let count = if closed { 3 } else { 2 } + self.below(5);
                EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
                    points: (0..count).map(|_| self.end(s, &mut edits, &mut drawn)).collect(),
                    ends: if closed {
                        CubicEnds::Closed
                    } else {
                        CubicEnds::Open([None, None])
                    },
                    nodes: None,
                })
            }
            3 | 4 => {
                let degree = 1 + self.below(5);
                let points = (0..degree + 1 + self.below(4))
                    .map(|_| self.end(s, &mut edits, &mut drawn))
                    .collect();
                let closed = self.once_in(4) && degree > 1;
                EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
                    points,
                    degree,
                    closed,
                    knots: None,
                })
            }
            5 | 6 => EntityGeometry::Line(LineEntity {
                start: self.end(s, &mut edits, &mut drawn),
                end: self.end(s, &mut edits, &mut drawn),
            }),
            _ if self.space == SketchSpace::Planar && self.once_in(2) => EntityGeometry::Circle(CircleEntity {
                center: self.end(s, &mut edits, &mut drawn),
                radius: self.random.between(2.0, 30.0),
            }),
            _ => {
                let start = self.end(s, &mut edits, &mut drawn);
                let end = self.end(s, &mut edits, &mut drawn);
                let shape = if self.space == SketchSpace::Planar && self.once_in(2) {
                    Shape::Conic {
                        start,
                        end,
                        apex: self.end(s, &mut edits, &mut drawn),
                        shoulder: self.place(),
                    }
                } else {
                    let through = self.place();
                    Shape::ArcThrough { start, end, through }
                };
                edits.push(SketchEdit::AddShape {
                    shape,
                    construction: false,
                });
                return edits;
            }
        };
        edits.push(SketchEdit::AddEntity {
            geometry,
            construction: false,
        });
        edits
    }

    /// A relation of direction of a spline with a curve one of its ends lies on, a continuity, or a relation of a line.
    fn relate(&mut self, s: &Sketch) -> Option<SketchEdit> {
        let name = |e: EntityId| named(&s.entity(e).name);
        let is_line = |g: &Geometry| matches!(g, EntityGeometry::Line(_));
        let relation = match self.below(10) {
            0 => G::HorizontalLine {
                line: name(self.entity(s, is_line)?),
            },
            1 => G::Perpendicular {
                line_a: name(self.entity(s, is_line)?),
                line_b: name(self.entity(s, is_line)?),
            },
            2 => G::EqualLength {
                line_a: name(self.entity(s, is_line)?),
                line_b: name(self.entity(s, is_line)?),
            },
            3 => G::PointOnCurve {
                point: named(&s.point(self.point(s)).name),
                curve: name(self.entity(s, |g| !g.is_spline())?),
            },
            _ => {
                let ends = |e: EntityId| s.entity(e).geometry.ends().map(|(a, b)| [a, b]);
                let splines = s
                    .entities()
                    .filter(|(_, e)| e.geometry.is_spline() && e.geometry.ends().is_some());
                let pairs: Vec<(EntityId, EntityId)> = splines
                    .flat_map(|(spline, _)| {
                        let own = ends(spline).expect("an open spline");
                        let meets = move |e: EntityId| own.iter().any(|&p| s.is_on_curve(p, e));
                        let others = s.entities().map(|(e, _)| e).filter(move |&e| e != spline && meets(e));
                        others.map(move |other| (spline, other))
                    })
                    .collect();
                let (a, b) = self.of(&pairs)?;
                let (curve_a, curve_b) = (name(a), name(b));
                match self.below(6) {
                    0..3 => G::Tangent { curve_a, curve_b },
                    3 => G::Perpendicular {
                        line_a: curve_a,
                        line_b: curve_b,
                    },
                    4 => G::CurvatureContinuous { curve_a, curve_b },
                    _ => G::G3 { curve_a, curve_b },
                }
            }
        };
        Some(SketchEdit::AddConstraint {
            constraint: Constraint::Geometric(relation),
        })
    }

    /// A place on one of the splines.
    fn on_spline(&mut self, s: &Sketch, kind: impl Fn(&Geometry) -> bool) -> Option<(SketchRef, Vec3)> {
        let id = self.entity(s, kind)?;
        let curve = s.entity_curve(id).ok()??;
        let at = curve.curve.eval(self.random.between(curve.t0, curve.t1));
        Some((named(&s.entity(id).name), at))
    }

    /// Any act; none if the sketch has not what it needs.
    fn any(&mut self, s: &Sketch) -> Option<Act> {
        let through = |g: &Geometry| matches!(g, EntityGeometry::InterpolatingSpline(_));
        let by_control_points = |g: &Geometry| matches!(g, EntityGeometry::ControlPointSpline(_));
        let edit = match self.below(28) {
            0 | 1 => return Some(Act::Edit(self.draw(s))),
            2..6 => self.relate(s)?,
            6 | 7 => {
                let open = |g: &Geometry| through(g) && g.ends().is_some();
                let id = self.entity(s, open)?;
                let (first, last) = s.entity(id).geometry.ends().expect("an open spline");
                SketchEdit::ShowHandle {
                    entity: named(&s.entity(id).name),
                    end: named(&s.point(if self.once_in(2) { first } else { last }).name),
                }
            }
            8 | 9 => {
                let (entity, near) = self.on_spline(s, EntityGeometry::is_spline)?;
                SketchEdit::InsertSplinePoint { entity, near }
            }
            10 => SketchEdit::RaiseSplineDegree {
                entity: named(&s.entity(self.entity(s, by_control_points)?).name),
            },
            11 => SketchEdit::ConvertSpline {
                entity: named(&s.entity(self.entity(s, EntityGeometry::is_spline)?).name),
            },
            12 => {
                let (entity, pick) = self.on_spline(s, EntityGeometry::is_spline)?;
                SketchEdit::Trim { entity, pick }
            }
            13 => {
                let (entity, place) = self.on_spline(s, EntityGeometry::is_spline)?;
                SketchEdit::Split {
                    entity,
                    at: SplitPlace::Nearest(place),
                }
            }
            14 => {
                let mut end = || {
                    let id = self.entity(s, |g| g.ends().is_some())?;
                    let (first, last) = s.entity(id).geometry.ends().expect("an open curve");
                    let at = if self.once_in(2) { first } else { last };
                    let levels = [Continuity::G0, Continuity::G1, Continuity::G2, Continuity::G3];
                    Some(BridgeEnd {
                        curve: named(&s.entity(id).name),
                        contact: BridgeContact::End(named(&s.point(at).name)),
                        continuity: self.of(&levels)?,
                        tension: 1.0,
                    })
                };
                let ends = [end()?, end()?];
                // From one end of a curve to its other end only of one that bends: a line would be run back.
                if ends[0].curve == ends[1].curve {
                    return None;
                }
                SketchEdit::Bridge { ends }
            }
            15 => {
                let id = self.entity(s, EntityGeometry::is_spline)?;
                let points = s.entity(id).geometry.points();
                SketchEdit::RemovePoint {
                    point: named(&s.point(self.of(&points)?).name),
                }
            }
            20 => {
                let all = s
                    .constraints()
                    .filter_map(|(_, c)| Some((&c.name, c.constraint.value()?)));
                let (name, value) = self.of(&all.collect::<Vec<_>>())?;
                SketchEdit::SetValue {
                    constraint: named(name),
                    value: value * self.random.between(0.5, 2.0),
                }
            }
            21 => {
                let all: Vec<&Name> = s.constraints().map(|(_, c)| &c.name).collect();
                SketchEdit::RemoveConstraint {
                    constraint: named(self.of(&all)?),
                }
            }
            22 => SketchEdit::RemoveEntity {
                entity: named(&s.entity(self.entity(s, |_| true)?).name),
            },
            23 => {
                let id = self.entity(s, EntityGeometry::is_spline)?;
                let points = s.entity(id).geometry.points();
                SketchEdit::MergePoints {
                    keep: named(&s.point(self.point(s)).name),
                    remove: named(&s.point(self.of(&points)?).name),
                }
            }
            24 | 25 => {
                let sources = [
                    self.entity(s, EntityGeometry::is_spline)?,
                    self.entity(s, |g| g.ends().is_some())?,
                ];
                let line = self.entity(s, |g| matches!(g, EntityGeometry::Line(_)))?;
                let mut entities = vec![named(&s.entity(sources[0]).name)];
                if sources[1] != sources[0] && sources[1] != line {
                    entities.push(named(&s.entity(sources[1]).name));
                }
                SketchEdit::Mirror {
                    entities,
                    line: named(&s.entity(line).name),
                }
            }
            26 => SketchEdit::AddPattern {
                seeds: vec![named(&s.entity(self.entity(s, EntityGeometry::is_spline)?).name)],
                layout: PatternSpec::Circular {
                    axis: PatternAxis::Center(named(&s.point(self.point(s)).name)),
                    count: 2 + self.below(3) as u32,
                    turn: None,
                },
                expressions: Default::default(),
                skipped: Vec::new(),
            },
            27 => {
                let id = self.entity(s, |g| g.is_spline() && g.ends().is_some())?;
                let (first, last) = s.entity(id).geometry.ends().expect("an open spline");
                SketchEdit::Extend {
                    entity: named(&s.entity(id).name),
                    end: named(&s.point(if self.once_in(2) { first } else { last }).name),
                    target: named(&s.entity(self.entity(s, |_| true).filter(|&other| other != id)?).name),
                }
            }
            _ => {
                let id = self.entity(s, EntityGeometry::is_spline)?;
                let points = s.entity(id).geometry.points();
                let point = self.of(&points).filter(|&p| p != s.origin())?;
                let reach = [2.0, 20.0, 80.0][self.below(3)];
                let mut by = || self.random.between(-reach, reach);
                let (x, y, z) = (by(), by(), by());
                let z = if self.space == SketchSpace::Spatial { z } else { 0.0 };
                return Some(Act::Drag(s.point(point).name.clone(), Vec3::new(x, y, z)));
            }
        };
        Some(Act::Edit(vec![edit]))
    }
}

fn curve_of(s: &Sketch, e: EntityId, case: &str) -> Option<EntityCurve> {
    s.entity_curve(e)
        .unwrap_or_else(|error| panic!("{case}: no curve: {error:?}"))
}

/// Places along a curve, its ends among them.
fn places(curve: &EntityCurve) -> impl Iterator<Item = Vec3> {
    (0..=PLACES).map(|k| curve.curve.eval(curve.parameter_at(f64::from(k) / f64::from(PLACES))))
}

/// The unit direction in which a curve leaves the end `at`; none of one that does not end there.
fn leaving(curve: &EntityCurve, at: SketchPointId) -> Option<Vec3> {
    let along = match (curve.start == Some(at), curve.end == Some(at)) {
        (true, _) => curve.curve.derivative(curve.t0),
        (false, true) => -curve.curve.derivative(curve.t1),
        (false, false) => return None,
    };
    along.normalized()
}

/// Checks the splines of a sketch as it stands (module doc), and that a file with its content gives the same sketch.
fn assert_sound(s: &Sketch, case: &str) {
    let at = |p: SketchPointId| s.point(p).position;
    for (id, e) in s.entities() {
        let name = e.name.to_text();
        match &e.geometry {
            EntityGeometry::InterpolatingSpline(through) => {
                let curve = curve_of(s, id, case).expect("a spline has a curve");
                let mut from = curve.t0;
                for &p in &through.points {
                    // On from the one before: the points come in their order.
                    let (t, away) = curve.curve.project(at(p), from, curve.t1);
                    let anywhere = curve.curve.project(at(p), curve.t0, curve.t1).1;
                    assert!(anywhere <= OFF, "{case}: {name} passes a point at {anywhere}");
                    if away <= OFF {
                        from = t;
                    }
                }
                for (end, handle) in [curve.start, curve.end].into_iter().zip(through.handles()) {
                    if let (Some(end), Some(&handle)) = (end, handle) {
                        let leg = at(handle) - at(end);
                        let along = leaving(&curve, end).expect("an end");
                        let beside = along.cross(leg).length();
                        assert!(
                            beside <= OFF && along.dot(leg) > 0.0,
                            "{case}: {name} leaves its leg by {beside}"
                        );
                    }
                }
            }
            EntityGeometry::ControlPointSpline(by) => {
                let curve = curve_of(s, id, case).expect("a spline has a curve");
                for k in 0..3 {
                    let all = by.points.iter().map(|&p| at(p)[k]);
                    let (low, high) = all.fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), v| (l.min(v), h.max(v)));
                    let inside = places(&curve).all(|p| low - OFF <= p[k] && p[k] <= high + OFF);
                    assert!(inside, "{case}: {name} leaves the box of its control points");
                }
                if !by.closed {
                    let ends = [curve.curve.eval(curve.t0), curve.curve.eval(curve.t1)];
                    let points = [by.points[0], by.points[by.points.len() - 1]].map(at);
                    assert!(
                        ends[0].dist(points[0]) <= OFF && ends[1].dist(points[1]) <= OFF,
                        "{case}: {name} ends"
                    );
                }
            }
            _ => {}
        }
    }
    for (_, c) in s.constraints() {
        let (name, is_tangent, a, b) = match c.constraint {
            Constraint::Geometric(
                G::Tangent { curve_a, curve_b }
                | G::CurvatureContinuous { curve_a, curve_b }
                | G::G3 { curve_a, curve_b },
            ) => (c.name.to_text(), true, curve_a, curve_b),
            Constraint::Geometric(G::Perpendicular { line_a, line_b }) => (c.name.to_text(), false, line_a, line_b),
            _ => continue,
        };
        let [ca, cb] = [a, b].map(|e| curve_of(s, e, case).expect("a curve"));
        let Some(joint) = s.common_point(a, b) else { continue };
        let (Some(from_a), Some(from_b)) = (leaving(&ca, joint), leaving(&cb, joint)) else {
            continue;
        };
        // Over a millimetre: a leg shorter than that has a direction known the less.
        let size = |e: EntityId| match &s.entity(e).geometry {
            EntityGeometry::Line(l) => at(l.start).dist(at(l.end)),
            EntityGeometry::ControlPointSpline(by) => {
                let next = if by.points[0] == joint { 1 } else { by.points.len() - 2 };
                at(by.points[next]).dist(at(joint))
            }
            _ => f64::INFINITY,
        };
        let size = size(a).min(size(b)).min(1.0);
        let missing = if is_tangent {
            from_a.cross(from_b).length()
        } else {
            from_a.dot(from_b).abs()
        } * size;
        assert!(missing <= OFF, "{case}: {name} {:?} misses by {missing}", c.constraint);
    }
    let content = s.content();
    let read = Sketch::from_content(s.name().clone(), *s.frame(), content.clone());
    let read = read.unwrap_or_else(|e| panic!("{case}: the file does not open: {e:?}"));
    assert_eq!(read.content(), content, "{case}: the file");
}

/// How far the points of a solved sketch move at most when it is solved again, at most [`LOOSE`].
fn loose(s: &Sketch, case: &str) -> f64 {
    let again = s.edit(&[]).expect("a solved sketch solves").0;
    let moved = again.points().map(|(id, p)| p.position.dist(s.point(id).position));
    let most = moved.fold(0.0, f64::max);
    assert!(
        most <= LOOSE,
        "{case}: the sketch before it, solved again, moves by {most}"
    );
    most
}

/// Checks that a bridge goes on smoothly from each curve at the end it was asked for at, where it has G1 or more.
fn assert_bridged(before: &Sketch, ends: &[BridgeEnd<SketchRef, SketchRef>; 2], after: &Sketch, case: &str) {
    let mut new = after.entities().filter(|(_, e)| before.entity_id(&e.name).is_err());
    let bridge = new.find(|(_, e)| matches!(e.geometry, EntityGeometry::ControlPointSpline(_)));
    let bridge = curve_of(after, bridge.expect("the bridge").0, case).expect("a spline has a curve");
    for end in ends.iter().filter(|end| end.continuity != Continuity::G0) {
        let (SketchRef::Name(curve), BridgeContact::End(SketchRef::Name(point))) = (&end.curve, &end.contact) else {
            unreachable!("the bridges of these sequences run from ends that are there")
        };
        let point = after.point_id(point).expect("the end stays");
        let curve = curve_of(after, after.entity_id(curve).expect("the curve stays"), case).expect("a curve");
        let [from_bridge, from_curve] = [&bridge, &curve].map(|c| leaving(c, point).expect("an end of both"));
        let open = (from_bridge + from_curve).length();
        assert!(open <= OFF, "{case}: the bridge is open by {open} at {:?}", end.contact);
    }
}

/// Checks what an edit leaves alone: an edit that keeps the curve of a spline leaves every curve where it was, and one
/// that says how a spline goes on leaves every point where it was but the handles, as a bridge, an image and a pattern
/// leave every point.
fn assert_left_alone(before: &Sketch, act: &Act, after: &Sketch, case: &str) {
    let Act::Edit(edits) = act else { return };
    let [edit] = &edits[..] else { return };
    if let SketchEdit::Bridge { .. } | SketchEdit::Mirror { .. } | SketchEdit::AddPattern { .. } = edit {
        // A mirror holds what lies on its line there: the leg of a curve that touches the line in its end.
        let stays = if matches!(edit, SketchEdit::Mirror { .. }) {
            STAYS_AT_A_TOUCH
        } else {
            OFF
        };
        for (_, p) in before.points() {
            let now = after.point_id(&p.name).expect("what is added takes no point away");
            let moved = after.point(now).position.dist(p.position);
            assert!(
                moved <= stays || moved <= stays + loose(before, case),
                "{case}: {} moves by {moved}",
                p.name.to_text()
            );
        }
        if let SketchEdit::Bridge { ends } = edit {
            assert_bridged(before, ends, after, case);
        }
        return;
    }
    let named_spline = |r: &SketchRef| match r {
        SketchRef::Name(name) => Some(before.entity_id(name).expect("an entity of the sketch")),
        _ => None,
    };
    let kept = match edit {
        SketchEdit::ShowHandle { entity, .. }
        | SketchEdit::InsertSplinePoint { entity, .. }
        | SketchEdit::RaiseSplineDegree { entity }
        | SketchEdit::ConvertSpline { entity }
        | SketchEdit::Split { entity, .. }
        | SketchEdit::Trim { entity, .. } => named_spline(entity),
        _ => None,
    };
    let Some(kept) = kept else { return };
    // A cut takes the handles along: the derivative by the parameter of a piece is less than that of the whole.
    let is_cut = matches!(edit, SketchEdit::Split { .. } | SketchEdit::Trim { .. });
    let handles: Vec<SketchPointId> = match &before.entity(kept).geometry {
        EntityGeometry::InterpolatingSpline(through) if is_cut => {
            through.handles().into_iter().flatten().copied().collect()
        }
        _ => Vec::new(),
    };
    // What a pattern repeats goes where its seed and its centre go, which may be a handle.
    for (id, p) in before.points().filter(|(_, p)| p.instance.is_none()) {
        if let Ok(now) = after.point_id(&p.name)
            && !handles.contains(&id)
        {
            let moved = after.point(now).position.dist(p.position);
            assert!(
                moved <= OFF || moved <= OFF + loose(before, case),
                "{case}: {} moves by {moved}",
                p.name.to_text()
            );
        }
    }
    let was = curve_of(before, kept, case).expect("a spline has a curve");
    let is_new = |name: &Name| before.entity_id(name).is_err();
    let is_trim = matches!(edit, SketchEdit::Trim { .. });
    let mut pieces = Vec::new();
    let drawn = after
        .entities()
        .filter(|(_, e)| e.geometry.is_spline() && e.instance.is_none());
    for (id, e) in drawn {
        if is_new(&e.name) || e.name == before.entity(kept).name {
            let curve = curve_of(after, id, case).expect("a spline has a curve");
            for p in places(&curve) {
                let away = was.curve.project(p, was.t0, was.t1).1;
                assert!(
                    away <= OFF || away <= OFF + loose(before, case),
                    "{case}: {} lies {away} beside the old curve",
                    e.name.to_text()
                );
            }
            pieces.push(curve);
        }
    }
    if !is_trim {
        for p in places(&was) {
            let away = pieces
                .iter()
                .map(|c| c.curve.project(p, c.t0, c.t1).1)
                .fold(f64::INFINITY, f64::min);
            assert!(
                away <= OFF || away <= OFF + loose(before, case),
                "{case}: the old curve is {away} away from what is left of it"
            );
        }
    }
}

/// Whether an entity has lost its size, or two points of a spline lie on each other: nothing is measured on such a
/// sketch.
fn is_collapsed(s: &Sketch) -> bool {
    let at = |p: SketchPointId| s.point(p).position;
    let small = |a: SketchPointId, b: SketchPointId| at(a).dist(at(b)) < 100.0 * LINEAR_RESOLUTION;
    s.entities().any(|(_, e)| match &e.geometry {
        EntityGeometry::Line(l) => small(l.start, l.end),
        EntityGeometry::Arc(a) => small(a.start, a.mid) || small(a.mid, a.end) || small(a.start, a.center),
        EntityGeometry::Circle(c) => c.radius < 100.0 * LINEAR_RESOLUTION,
        EntityGeometry::InterpolatingSpline(through) => {
            let chain: Vec<SketchPointId> = through.chain().copied().collect();
            chain.windows(2).any(|pair| small(pair[0], pair[1]))
        }
        _ => false,
    })
}

/// Whether the act draws something.
fn draws(act: &Act) -> bool {
    match act {
        Act::Edit(edits) => edits
            .iter()
            .any(|edit| matches!(edit, SketchEdit::AddEntity { .. } | SketchEdit::AddShape { .. })),
        _ => false,
    }
}

/// Plays the sequence `sequence` and checks every sketch it comes to. Returns how many of its acts were done and how
/// many refused.
fn play(sequence: u64) -> (u32, u32) {
    let (mut done, mut refused) = (0, 0);
    let space = if sequence.is_multiple_of(2) {
        SketchSpace::Planar
    } else {
        SketchSpace::Spatial
    };
    let mut hand = Hand {
        random: SplitMix64::new(sequence),
        space,
    };
    let mut s = match space {
        SketchSpace::Planar => empty(),
        SketchSpace::Spatial => Sketch::new_spatial(sketch_name(), ground()),
    };
    for number in 0..ACTS {
        let act = if number < DRAWN_FIRST {
            Some(Act::Edit(hand.draw(&s)))
        } else {
            hand.any(&s)
        };
        let Some(act) = act else { continue };
        let case = format!("sequence {sequence}, act {number}, {act:?}");
        let doing = Doing(&case);
        let after = act.apply(&s);
        drop(doing);
        let after = match after {
            Ok(after) => after,
            Err(_) => {
                refused += 1;
                continue;
            }
        };
        done += 1;
        // Where control points come to lie on a line and fold back, a spline has no curve until they are moved again;
        // an edit that would do that to a spline is refused.
        let may_turn_back = matches!(act, Act::Drag(..)) || draws(&act);
        let has_curves = after.entities().all(|(id, _)| after.entity_curve(id).is_ok());
        if is_collapsed(&after) || (may_turn_back && !has_curves) {
            break;
        }
        assert_sound(&after, &case);
        assert_left_alone(&s, &act, &after, &case);
        s = after;
    }
    (done, refused)
}

#[test]
fn whatever_is_done_to_splines_they_stay_the_curves_of_their_points() {
    let played = (0..SEQUENCES).map(play);
    let (done, refused) = played.fold((0, 0), |(done, refused), (d, r)| (done + d, refused + r));
    assert!(done > refused, "{done} acts done and {refused} refused");
}

/// Plays the sequences the variable of the environment names, as [`crate::sequence_tests::many_sequences_are_told`].
#[test]
#[ignore = "a long run after a change of the solver or of a tool, not one of every build"]
fn many_sequences_of_splines_are_told() {
    let mut failed = Vec::new();
    let (mut done, mut refused) = (0, 0);
    for sequence in chosen() {
        match std::panic::catch_unwind(|| play(sequence)) {
            Ok((d, r)) => (done, refused) = (done + d, refused + r),
            Err(_) => failed.push(sequence),
        }
    }
    assert!(failed.is_empty(), "{done} done, {refused} refused, failed: {failed:?}");
    println!("{done} done, {refused} refused");
}
