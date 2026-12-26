//! Tests of the copies of points and entities on other turns of a Surface Sketch.

use std::f64::consts::TAU;
use std::sync::Arc;

use pm_geometric_algorithms::Turns;
use pm_geometry::{CurveEval, Frame, PlaneMetric};
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{CONSTRAINT_RESOLUTION, DRAG_WEIGHT, Motion2, Vec2, Vec3, atan2, sin_cos};

use crate::constraint::{Constraint, GeometricConstraint, ValueConstraint};
use crate::derivation::{DerivationKind, Derived, DerivedKey};
use crate::edit::{SketchEdit, SketchRef, SplitPlace};
use crate::entity::{CircleEntity, Entity, EntityGeometry, LineEntity, TurnCopy};
use crate::error::SketchError;
use crate::id::{EntityId, SketchPointId};
use crate::pattern::{LinearStep, PatternDirection, PatternSpec, Spacing, StepSpec};
use crate::place::{FacesLaidFlat, PointPlace, SurfacePlace};
use crate::sketch::{Sketch, SketchSpace};
use crate::snap_points::{SnapKind, snap_points};
use crate::system::System;
use crate::test_support::{Mantle, Nowhere, sketch_name};

/// The tolerance of the positions the tests compare: the residual a solve may leave.
const NEAR: f64 = CONSTRAINT_RESOLUTION;

/// An empty Surface Sketch on `faces`, without a boundary to derive.
fn on(faces: Arc<dyn FacesLaidFlat>) -> Sketch {
    Sketch::new_on_faces(
        sketch_name(),
        Frame::WORLD,
        faces,
        &Derived::in_space(SketchSpace::Planar),
    )
    .expect("no boundary to solve")
}

fn created(edit: usize) -> SketchRef {
    SketchRef::Created { edit, index: 0 }
}

fn named(name: &Name) -> SketchRef {
    SketchRef::Name(name.clone())
}

fn on_turn(of: SketchRef, turn: i32) -> SketchRef {
    SketchRef::OnTurn { of: Box::new(of), turn }
}

/// The position of a point in the flat.
fn at(sketch: &Sketch, id: SketchPointId) -> Vec2 {
    let p = sketch.point(id).position;
    Vec2::new(p.x, p.y)
}

/// The copies on other turns: the points, then the entities, each with its copy.
fn copies(sketch: &Sketch) -> (Vec<TurnCopy<SketchPointId>>, Vec<TurnCopy<EntityId>>) {
    (
        sketch.points().filter_map(|(_, p)| p.copy).collect(),
        sketch.entities().filter_map(|(_, e)| e.copy).collect(),
    )
}

/// A point at (1, 2) on the mantle of radius 1 and a line from it to its copy one turn on: the sketch, the point and
/// the line.
fn ring() -> (Sketch, SketchPointId, EntityId) {
    let (sketch, names) = on(Mantle::of(1.0))
        .edit(&[
            SketchEdit::AddPoint {
                position: Vec3::new(1.0, 2.0, 0.0),
            },
            SketchEdit::AddEntity {
                geometry: EntityGeometry::Line(LineEntity {
                    start: created(0),
                    end: on_turn(created(0), 1),
                }),
                construction: false,
            },
        ])
        .expect("solves");
    let point = sketch.point_id(&names[0][0]).expect("the point");
    let line = sketch.entity_id(&names[1][0]).expect("the line");
    (sketch, point, line)
}

/// A circle of radius 0.5 at the origin with a fixed radius, a line tangent to its copy one turn on, and the copy of
/// the circle: the sketch, the circle, the line and the radius.
fn tangent_on_the_next_turn() -> (Sketch, EntityId, EntityId, Name) {
    let (sketch, names) = on(Mantle::of(1.0))
        .edit(&[
            SketchEdit::AddPoint { position: Vec3::ZERO },
            SketchEdit::AddEntity {
                geometry: EntityGeometry::Circle(CircleEntity {
                    center: created(0),
                    radius: 0.5,
                }),
                construction: false,
            },
            SketchEdit::AddPoint {
                position: Vec3::new(TAU - 1.0, 0.6, 0.0),
            },
            SketchEdit::AddPoint {
                position: Vec3::new(TAU + 1.0, 0.6, 0.0),
            },
            SketchEdit::AddEntity {
                geometry: EntityGeometry::Line(LineEntity {
                    start: created(2),
                    end: created(3),
                }),
                construction: false,
            },
            SketchEdit::AddConstraint {
                constraint: Constraint::Geometric(GeometricConstraint::Tangent {
                    curve_a: created(4),
                    curve_b: on_turn(created(1), 1),
                }),
            },
            SketchEdit::AddConstraint {
                constraint: Constraint::Value(ValueConstraint::Radius {
                    circle: created(1),
                    value: 0.5,
                }),
            },
        ])
        .expect("solves");
    let circle = sketch.entity_id(&names[1][0]).expect("the circle");
    let line = sketch.entity_id(&names[4][0]).expect("the line");
    (sketch, circle, line, names[6][0].clone())
}

/// The distance of `p` from the straight line through `a` and `b`.
fn distance_to_line(p: Vec2, a: Vec2, b: Vec2) -> f64 {
    let d = (b - a).normalized().expect("a line of length");
    (p - a).cross(d).abs()
}

/// The ends of a line.
fn ends(sketch: &Sketch, line: EntityId) -> (Vec2, Vec2) {
    let EntityGeometry::Line(l) = &sketch.entity(line).geometry else {
        panic!("a line");
    };
    (at(sketch, l.start), at(sketch, l.end))
}

#[test]
fn a_line_from_a_point_to_its_copy_one_turn_on_is_a_ring_around_the_mantle() {
    let (sketch, point, line) = ring();
    let (start, end) = ends(&sketch, line);
    assert!((start - Vec2::new(1.0, 2.0)).length() < NEAR);
    assert!((end - Vec2::new(1.0 + TAU, 2.0)).length() < NEAR, "{end:?}");
    let (points, entities) = copies(&sketch);
    assert_eq!(points, [TurnCopy { of: point, turn: 1 }]);
    assert!(entities.is_empty(), "the line is the user's, on the copy of the point");
    // Dragging the point drags its copy along; dragging the copy drags the point.
    let name = sketch.point(point).name.clone();
    let dragged = sketch.drag(&name, Vec3::new(3.0, -1.0, 0.0)).expect("drags");
    let (start, end) = ends(&dragged, line);
    assert!((end - start - Vec2::new(TAU, 0.0)).length() < NEAR);
    let EntityGeometry::Line(l) = &sketch.entity(line).geometry else {
        panic!("a line");
    };
    let copy = sketch.point(l.end).name.clone();
    let target = Vec2::new(TAU + 0.5, 4.0);
    let dragged = sketch.drag(&copy, target.with_z(0.0)).expect("drags");
    let (start, end) = ends(&dragged, line);
    assert!((end - start - Vec2::new(TAU, 0.0)).length() < NEAR);
    // The least change: the pull on the copy weighed against the original staying, (c₀ − t) / (W + 1) short of the
    // target with c₀ where the copy was.
    let short = (ends(&sketch, line).1 - target) * (1.0 / (DRAG_WEIGHT + 1.0));
    assert!((end - target - short).length() < NEAR, "{end:?}");
}

#[test]
fn a_constraint_on_the_copy_of_a_circle_holds_the_line_on_the_circle_one_turn_on() {
    let (sketch, circle, line, radius) = tangent_on_the_next_turn();
    let (_, entities) = copies(&sketch);
    assert_eq!(entities, [TurnCopy { of: circle, turn: 1 }]);
    let center = |s: &Sketch, circle: EntityId| {
        let EntityGeometry::Circle(c) = &s.entity(circle).geometry else {
            panic!("a circle");
        };
        at(s, c.center)
    };
    let (copy, entity) = sketch.entities().find(|(_, e)| e.copy.is_some()).expect("the copy");
    // The copy lies one turn on from its original, and the line touches it there.
    assert!((center(&sketch, copy) - center(&sketch, circle) - Vec2::new(TAU, 0.0)).length() < NEAR);
    let (a, b) = ends(&sketch, line);
    assert!((distance_to_line(center(&sketch, copy), a, b) - 0.5).abs() < NEAR);
    // The copy is construction that relations name, not geometry of the sketch.
    assert!(entity.construction);
    assert!(sketch.own_entities().all(|(id, _)| id != copy));
    // A new radius of the original is the radius of the copy.
    let wider = sketch.set_value(&radius, 0.8).expect("solves");
    let (a, b) = ends(&wider, line);
    assert!((distance_to_line(center(&wider, copy), a, b) - 0.8).abs() < NEAR);
    let EntityGeometry::Circle(c) = &wider.entity(copy).geometry else {
        panic!("a circle");
    };
    assert!((c.radius - 0.8).abs() < NEAR);
}

#[test]
fn the_copy_of_a_copy_is_the_copy_of_the_original() {
    let (sketch, point, line) = ring();
    let EntityGeometry::Line(l) = &sketch.entity(line).geometry else {
        panic!("a line");
    };
    let copy = sketch.point(l.end).name.clone();
    let (two, names) = sketch
        .edit(&[
            SketchEdit::AddEntity {
                geometry: EntityGeometry::Line(LineEntity {
                    start: named(&copy),
                    end: on_turn(named(&copy), 1),
                }),
                construction: false,
            },
            SketchEdit::AddEntity {
                geometry: EntityGeometry::Line(LineEntity {
                    start: on_turn(named(&copy), -1),
                    end: on_turn(named(&copy), -2),
                }),
                construction: false,
            },
        ])
        .expect("solves");
    let (points, _) = copies(&two);
    assert_eq!(
        points,
        [
            TurnCopy { of: point, turn: 1 },
            TurnCopy { of: point, turn: 2 },
            TurnCopy { of: point, turn: -1 }
        ]
    );
    let back = two.entity_id(&names[1][0]).expect("the line back");
    let EntityGeometry::Line(back) = &two.entity(back).geometry else {
        panic!("a line");
    };
    assert_eq!(back.start, point, "turn 0 of a copy is its original");
    assert!((at(&two, back.end) - Vec2::new(1.0 - TAU, 2.0)).length() < NEAR);
}

#[test]
fn a_copy_that_nothing_uses_goes() {
    let (sketch, _, _, _) = tangent_on_the_next_turn();
    let tangent = sketch
        .constraints()
        .find(|(_, c)| matches!(c.constraint, Constraint::Geometric(GeometricConstraint::Tangent { .. })))
        .map(|(_, c)| c.name.clone())
        .expect("the tangency");
    let points_before = sketch.points().count();
    let without = sketch.remove_constraint(&tangent).expect("solves");
    assert_eq!(copies(&without), (vec![], vec![]));
    assert_eq!(
        without.points().count(),
        points_before - 1,
        "the copy of the centre went with the copy"
    );
    // A copy point goes with the last entity on it.
    let (ring, _, line) = ring();
    let name = ring.entity(line).name.clone();
    let without = ring.remove_entity(&name).expect("solves");
    assert_eq!(copies(&without), (vec![], vec![]));
}

#[test]
fn deleting_the_original_deletes_it_on_every_turn() {
    let (sketch, circle, line, _) = tangent_on_the_next_turn();
    let name = sketch.entity(circle).name.clone();
    let without = sketch.remove_entity(&name).expect("solves");
    assert_eq!(copies(&without), (vec![], vec![]));
    assert!(
        without
            .constraints()
            .all(|(_, c)| !matches!(c.constraint, Constraint::Geometric(GeometricConstraint::Tangent { .. }))),
        "the tangency to the copy went with it"
    );
    assert!(without.has_entity(line));
    // A point goes on every turn, with the entities that need it there.
    let (ring, point, line) = ring();
    let name = ring.point(point).name.clone();
    let without = ring
        .edit(&[SketchEdit::RemovePoint { point: named(&name) }])
        .expect("solves")
        .0;
    assert!(!without.has_point(point) && !without.has_entity(line));
    assert_eq!(copies(&without), (vec![], vec![]));
}

#[test]
fn a_copy_follows_its_original_and_is_changed_only_through_it() {
    let (sketch, circle, _, _) = tangent_on_the_next_turn();
    let (copy, entity) = sketch.entities().find(|(_, e)| e.copy.is_some()).expect("the copy");
    let derived = |result: Result<(Sketch, Vec<Vec<Name>>), SketchError>| {
        assert_eq!(result.map(|_| ()), Err(SketchError::Derived(entity.name.clone())));
    };
    derived(sketch.edit(&[SketchEdit::RemoveEntity {
        entity: named(&entity.name),
    }]));
    derived(sketch.edit(&[SketchEdit::Split {
        entity: named(&entity.name),
        at: SplitPlace::Nearest(Vec3::new(TAU + 0.5, 0.0, 0.0)),
    }]));
    let EntityGeometry::Circle(c) = &sketch.entity(copy).geometry else {
        panic!("a circle");
    };
    let center = sketch.point(c.center).name.clone();
    assert_eq!(
        sketch
            .edit(&[SketchEdit::RemovePoint { point: named(&center) }])
            .map(|_| ()),
        Err(SketchError::Derived(center.clone()))
    );
    // Merging a free point into a copy keeps the copy: the point joins the original's turn there.
    let (merged, names) = sketch
        .edit(&[
            SketchEdit::AddPoint {
                position: Vec3::new(TAU + 3.0, 3.0, 0.0),
            },
            SketchEdit::MergePoints {
                keep: created(0),
                remove: named(&center),
            },
        ])
        .expect("solves");
    assert!(merged.point_id(&names[0][0]).is_err(), "the free point went");
    assert!(merged.point_id(&center).is_ok());
    // A point and its own copy never lie at one place.
    let EntityGeometry::Circle(original) = &sketch.entity(circle).geometry else {
        panic!("a circle");
    };
    let original = sketch.point(original.center).name.clone();
    assert_eq!(
        sketch
            .edit(&[SketchEdit::MergePoints {
                keep: named(&original),
                remove: named(&center),
            }])
            .map(|_| ()),
        Err(SketchError::Degenerate(center))
    );
}

#[test]
fn a_sketch_that_does_not_go_around_has_no_other_turn() {
    let (sketch, names) = Sketch::new(sketch_name(), Frame::WORLD)
        .edit(&[SketchEdit::AddPoint { position: Vec3::ZERO }])
        .expect("solves");
    let point = names[0][0].clone();
    let result = sketch.edit(&[SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: named(&point),
            end: on_turn(named(&point), 1),
        }),
        construction: false,
    }]);
    assert_eq!(result.map(|_| ()), Err(SketchError::NoOtherTurn(point.clone())));
    // Turn 0 is the object itself, in every sketch.
    let (_, names) = sketch
        .edit(&[SketchEdit::AddConstraint {
            constraint: Constraint::Geometric(GeometricConstraint::Fix {
                point: on_turn(named(&point), 0),
            }),
        }])
        .expect("solves");
    assert_eq!(names.len(), 1);
    // A constraint has no other turn.
    let fix = names[0][0].clone();
    assert_eq!(
        sketch
            .edit(&[SketchEdit::AddConstraint {
                constraint: Constraint::Geometric(GeometricConstraint::Fix {
                    point: on_turn(named(&point), 0),
                }),
            }])
            .and_then(|(s, _)| s.edit(&[SketchEdit::RemoveConstraint {
                constraint: on_turn(named(&fix), 1),
            }]))
            .map(|_| ()),
        Err(SketchError::NoOtherTurn(fix))
    );
}

#[test]
fn copies_come_back_from_the_content() {
    let (sketch, _, _, _) = tangent_on_the_next_turn();
    let content = sketch.content();
    assert_eq!(content.entities.iter().filter(|e| e.copy.is_some()).count(), 1);
    assert_eq!(content.points.iter().filter(|p| p.copy.is_some()).count(), 1);
    assert!(content.points.iter().all(|p| p.copy.is_none() || p.place.is_none()));
    let restored = Sketch::from_content(sketch_name(), Frame::WORLD, content.clone()).expect("restores");
    assert_eq!(restored.content(), content);
    // A copy entity whose points are not those of its original on its turn is no copy.
    let mut wrong = content.clone();
    let line = wrong
        .entities
        .iter()
        .find(|e| matches!(e.geometry, EntityGeometry::Line(_)))
        .map(|e| e.name.clone())
        .expect("the line");
    let copy = wrong.entities.iter_mut().find(|e| e.copy.is_some()).expect("the copy");
    copy.copy = Some(TurnCopy { of: line, turn: 1 });
    let name = copy.name.clone();
    assert_eq!(
        Sketch::from_content(sketch_name(), Frame::WORLD, wrong).map(|_| ()),
        Err(SketchError::WrongEntityKind(name))
    );
    // A copy on turn 0 is none.
    let mut zero = content.clone();
    let point = zero
        .points
        .iter_mut()
        .find(|p| p.copy.is_some())
        .expect("the copy point");
    point.copy = point.copy.clone().map(|c| TurnCopy { turn: 0, ..c });
    let name = point.name.clone();
    assert_eq!(
        Sketch::from_content(sketch_name(), Frame::WORLD, zero).map(|_| ()),
        Err(SketchError::WrongEntityKind(name))
    );
}

#[test]
fn a_copy_made_before_its_original_comes_back_from_the_content() {
    // Two lines with a corner, a second time 2 to the right, and a point at a distance from the line of the instance
    // one turn on.
    let line = |start, end| SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity { start, end }),
        construction: false,
    };
    let point = |x: f64, y: f64| SketchEdit::AddPoint {
        position: Vec3::new(x, y, 0.0),
    };
    let row = PatternSpec::Linear {
        first: PatternDirection {
            step: StepSpec::New(LinearStep {
                along: None,
                reverse: false,
                distance: 2.0,
            }),
            spacing: Spacing::Step,
            count: 2,
        },
        second: None,
    };
    let (sketch, _) = on(Mantle::of(1.0))
        .edit(&[
            point(0.5, 1.0),
            point(1.5, 1.0),
            point(1.5, 2.0),
            line(created(0), created(1)),
            line(created(1), created(2)),
            SketchEdit::AddPattern {
                seeds: vec![created(3), created(4)],
                layout: row,
                expressions: Default::default(),
                skipped: Vec::new(),
            },
            point(TAU + 3.0, 0.0),
        ])
        .expect("solves");
    let instance = |p: &(EntityId, &Entity)| p.1.instance.is_some();
    let (_, repeated) = sketch.entities().find(instance).expect("the first line again");
    let corner = sketch.point(repeated.geometry.line().end).name.clone();
    let (free, _) = sketch.points().last().expect("the point");
    let (dimensioned, _) = sketch
        .edit(&[SketchEdit::AddConstraint {
            constraint: Constraint::Value(ValueConstraint::PointLineDistance {
                point: named(&sketch.point(free).name),
                line: on_turn(named(&repeated.name), 1),
                value: 1.25,
            }),
        }])
        .expect("solves");
    // The rounding makes the line of the instance one of the user, which takes over its copy.
    let (rounded, _) = dimensioned
        .edit(&[SketchEdit::Fillet {
            corner: named(&corner),
            radius: 0.25,
        }])
        .expect("rounds");
    let copied = |p: (EntityId, &Entity)| Some((p.0, p.1.copy?));
    let (id, copy) = rounded.entities().find_map(copied).expect("the copy");
    assert!(id < copy.of, "the original was made after its copy");
    let content = rounded.content();
    let restored = Sketch::from_content(sketch_name(), Frame::WORLD, content.clone()).expect("restores");
    assert_eq!(restored.content(), content);
    assert_eq!(restored.analysis(), rounded.analysis());
    // The copy of a copy is refused, whichever comes first.
    let mut twice = content;
    let name = twice.entities.iter().find(|e| e.copy.is_some()).map(|e| e.name.clone());
    let name = name.expect("the copy");
    for e in &mut twice.entities {
        e.copy = e.copy.take().map(|c| TurnCopy { of: name.clone(), ..c });
    }
    assert_eq!(
        Sketch::from_content(sketch_name(), Frame::WORLD, twice).map(|_| ()),
        Err(SketchError::WrongEntityKind(name))
    );
}

#[test]
fn copies_of_what_a_derivation_took_come_back_from_the_content() {
    // The upright edge of a model, a point at a distance from it one turn on and one dimensioned to its end there.
    let model = |number| Name::numbered(None, Token::Import, number);
    let key = |number| DerivedKey::new(Token::Projected, vec![model(number)]);
    let mut derived = Derived::in_space(SketchSpace::Planar);
    let [start, end] = [(2, 0.0), (3, 2.0)].map(|(k, y)| derived.point(key(k), Vec3::new(0.5, y, 0.0)));
    derived.entity(key(1), EntityGeometry::Line(LineEntity { start, end }));
    let (taken, _) = on(Mantle::of(1.0))
        .edit(&[SketchEdit::AddDerivation {
            kind: DerivationKind::Convert,
            sources: vec![Reference::restore(EntityKind::Edge, model(1))],
            construction: true,
            derived,
        }])
        .expect("takes the edge");
    let (_, edge) = taken.entities().next().expect("the edge");
    let EntityGeometry::Line(line) = &edge.geometry else {
        panic!("a line")
    };
    let (sketch, _) = taken
        .edit(&[
            SketchEdit::AddPoint {
                position: Vec3::new(TAU - 1.0, 1.0, 0.0),
            },
            SketchEdit::AddConstraint {
                constraint: Constraint::Value(ValueConstraint::PointLineDistance {
                    point: created(0),
                    line: on_turn(named(&edge.name), 1),
                    value: 1.5,
                }),
            },
            SketchEdit::AddConstraint {
                constraint: Constraint::Value(ValueConstraint::VerticalDistance {
                    a: created(0),
                    b: on_turn(named(&taken.point(line.end).name), 1),
                    value: 1.25,
                }),
            },
        ])
        .expect("solves");
    let (points, entities) = copies(&sketch);
    assert_eq!(
        (points.len(), entities.len()),
        (2, 1),
        "the edge and its ends one turn on"
    );
    let content = sketch.content();
    let restored = Sketch::from_content(sketch_name(), Frame::WORLD, content.clone()).expect("restores");
    assert_eq!(restored.content(), content);
    assert_eq!(
        restored.analysis().degrees_of_freedom,
        sketch.analysis().degrees_of_freedom
    );
}

/// Faces laid flat that do not go around: the flat is the parameter plane of one Face, or, `mirrored`, that plane
/// seen from below.
#[derive(Debug)]
struct Strip {
    mirrored: bool,
}

impl FacesLaidFlat for Strip {
    fn turns(&self) -> Turns {
        Turns::None
    }

    fn place_of(&self, p: Vec2) -> Option<PointPlace> {
        Some(PointPlace {
            place: SurfacePlace {
                face: 0,
                parameters: pm_geometry::CarriedParameters::values(p),
            },
            turn: 0,
        })
    }

    fn point_at(&self, place: &SurfacePlace) -> Option<Vec2> {
        let uv = place.parameters.uv;
        Some(match self.mirrored {
            true => Vec2::new(-uv.x, uv.y),
            false => uv,
        })
    }

    fn metric(&self) -> Option<Arc<dyn PlaneMetric>> {
        None
    }
}

/// The names of the copies on other turns, as [`SketchError::Lost`] lists them.
fn names_of_copies(sketch: &Sketch) -> Vec<Name> {
    let points = sketch.points().filter(|(_, p)| p.copy.is_some());
    let entities = sketch.entities().filter(|(_, e)| e.copy.is_some());
    let mut names: Vec<Name> = points
        .map(|(_, p)| p.name.clone())
        .chain(entities.map(|(_, e)| e.name.clone()))
        .collect();
    names.sort();
    names
}

#[test]
fn copies_are_lost_as_well_where_the_new_faces_turn_a_corner_over() {
    let (sketch, ..) = tangent_on_the_next_turn();
    let mut corner = crate::test_support::line_edits(0, 1.0, 3.0, 3.0, 3.0);
    corner.push(SketchEdit::AddPoint {
        position: Vec3::new(3.0, 4.0, 0.0),
    });
    corner.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(1),
            end: created(3),
        }),
        construction: false,
    });
    corner.push(crate::test_support::condition(GeometricConstraint::Perpendicular {
        line_a: created(2),
        line_b: created(4),
    }));
    let (sketch, _) = sketch.edit(&corner).expect("a corner beside the tangency");
    // Seen from below the corner runs the other way round, so the solve looks for another start.
    let laid = sketch.laid_on(Frame::WORLD, Arc::new(Strip { mirrored: true }));
    let boundary = [Derived::in_space(SketchSpace::Planar)];
    let solved = laid.with_derived_after(&sketch, &boundary, &Nowhere);
    assert_eq!(solved.map(|_| ()), Err(SketchError::Lost(names_of_copies(&laid))));
}

#[test]
fn on_faces_that_no_longer_go_around_the_copies_are_lost() {
    let (sketch, _, _, _) = tangent_on_the_next_turn();
    let laid = sketch.laid_on(Frame::WORLD, Arc::new(Strip { mirrored: false }));
    let lost = names_of_copies(&laid);
    assert_eq!(laid.solve().map(|_| ()), Err(SketchError::Lost(lost.clone())));
    // Cutting an end off that has a relation asks the system what the relation says, which is refused the same way.
    let mut cut = crate::test_support::line_edits(0, 0.0, -5.0, 4.0, -5.0);
    cut.extend(crate::test_support::line_edits(3, 2.0, -6.0, 2.0, -4.0));
    cut.push(crate::test_support::condition(GeometricConstraint::Fix {
        point: created(1),
    }));
    cut.push(SketchEdit::Trim {
        entity: created(2),
        pick: Vec3::new(3.5, -5.0, 0.0),
    });
    assert_eq!(laid.edit(&cut).map(|_| ()), Err(SketchError::Lost(lost)));
    // Without the relation that names the copy, the copies go and the sketch solves.
    let tangent = laid
        .constraints()
        .find(|(_, c)| matches!(c.constraint, Constraint::Geometric(GeometricConstraint::Tangent { .. })))
        .map(|(_, c)| c.name.clone())
        .expect("the tangency");
    let freed = laid.remove_constraint(&tangent).expect("solves");
    assert_eq!(copies(&freed), (vec![], vec![]));
}

#[test]
fn on_a_wider_mantle_the_copies_start_at_their_originals_one_wider_turn_on() {
    let (sketch, _, line) = ring();
    let wider = Mantle::of(2.0);
    let laid = sketch.laid_on(Frame::WORLD, wider.clone());
    let (start, end) = ends(&laid, line);
    assert!(
        (end - start - Vec2::new(wider.width(), 0.0)).length() < NEAR,
        "{start:?} {end:?}"
    );
    let solved = laid.solve().expect("solves");
    let (start, end) = ends(&solved, line);
    assert!((end - start - Vec2::new(wider.width(), 0.0)).length() < NEAR);
}

#[test]
fn splitting_an_entity_carries_the_constraints_on_its_copies_to_the_copies_of_its_pieces() {
    // A line from (0, 0) to (4, 0) and a point on its copy one turn on, at (TAU + 3, 0).
    let (sketch, names) = on(Mantle::of(1.0))
        .edit(&[
            SketchEdit::AddPoint { position: Vec3::ZERO },
            SketchEdit::AddPoint {
                position: Vec3::new(4.0, 0.0, 0.0),
            },
            SketchEdit::AddEntity {
                geometry: EntityGeometry::Line(LineEntity {
                    start: created(0),
                    end: created(1),
                }),
                construction: false,
            },
            SketchEdit::AddPoint {
                position: Vec3::new(TAU + 3.0, 0.5, 0.0),
            },
            SketchEdit::AddConstraint {
                constraint: Constraint::Geometric(GeometricConstraint::PointOnCurve {
                    point: created(3),
                    curve: on_turn(created(2), 1),
                }),
            },
        ])
        .expect("solves");
    let line = names[2][0].clone();
    let (split, pieces) = sketch
        .split(&line, SplitPlace::Nearest(Vec3::new(2.0, 0.0, 0.0)))
        .expect("splits");
    let first = split.entity_id(&pieces[0]).expect("the first piece");
    let on_curve: Vec<EntityId> = split
        .constraints()
        .filter_map(|(_, c)| match c.constraint {
            Constraint::Geometric(GeometricConstraint::PointOnCurve { curve, .. }) => Some(curve),
            _ => None,
        })
        .collect();
    assert_eq!(on_curve.len(), 1, "the point stays on the copy");
    assert_eq!(split.entity(on_curve[0]).copy, Some(TurnCopy { of: first, turn: 1 }));
    assert_eq!(
        split.entities().filter(|(_, e)| e.copy.is_some()).count(),
        1,
        "the copy of the unsplit line and the unused copy of the other piece went"
    );
    let point = split.point_id(&names[3][0]).expect("the point");
    let (a, b) = ends(&split, on_curve[0]);
    assert!((a - ends(&split, first).0 - Vec2::new(TAU, 0.0)).length() < NEAR);
    assert!(
        distance_to_line(at(&split, point), a, b) < NEAR,
        "on the carrier one turn on"
    );
}

/// Faces whose flat goes around by a turn about a point, as that of a cone. They keep no places; only the turns
/// matter to the solve and the cuts.
#[derive(Debug)]
struct Fan {
    /// The centre of R.
    center: Vec2,
    /// The angle of R, unrolled.
    angle: f64,
}

impl Fan {
    /// A narrow cone: R turns by 0.7 about (−1, 0.5).
    fn narrow() -> Fan {
        Fan {
            center: Vec2::new(-1.0, 0.5),
            angle: 0.7,
        }
    }

    fn turn(&self) -> Motion2 {
        Motion2::rotation_about(self.center, self.angle)
    }
}

impl FacesLaidFlat for Fan {
    fn turns(&self) -> Turns {
        Turns::About {
            motion: self.turn(),
            center: self.center,
            angle: self.angle,
            middle: pm_numerics::atan2(-self.center.y, -self.center.x),
        }
    }

    fn place_of(&self, _: Vec2) -> Option<PointPlace> {
        None
    }

    fn point_at(&self, _: &SurfacePlace) -> Option<Vec2> {
        None
    }

    fn metric(&self) -> Option<Arc<dyn PlaneMetric>> {
        None
    }
}

/// On the fan: a circle at p, a line from p to the copy of q one turn on and a line tangent to the copy of the circle
/// one turn back, with the radius of the circle fixed: the sketch and the names of the edits.
fn on_the_fan() -> (Sketch, Vec<Vec<Name>>) {
    on(Arc::new(Fan::narrow()))
        .edit(&[
            SketchEdit::AddPoint {
                position: Vec3::new(2.0, 1.0, 0.0),
            },
            SketchEdit::AddPoint {
                position: Vec3::new(3.0, -1.0, 0.0),
            },
            SketchEdit::AddEntity {
                geometry: EntityGeometry::Circle(CircleEntity {
                    center: created(0),
                    radius: 0.4,
                }),
                construction: false,
            },
            SketchEdit::AddEntity {
                geometry: EntityGeometry::Line(LineEntity {
                    start: created(0),
                    end: on_turn(created(1), 1),
                }),
                construction: false,
            },
            SketchEdit::AddPoint {
                position: Vec3::new(-2.0, 2.0, 0.0),
            },
            SketchEdit::AddPoint {
                position: Vec3::new(2.0, 3.0, 0.0),
            },
            SketchEdit::AddEntity {
                geometry: EntityGeometry::Line(LineEntity {
                    start: created(4),
                    end: created(5),
                }),
                construction: false,
            },
            SketchEdit::AddConstraint {
                constraint: Constraint::Geometric(GeometricConstraint::Tangent {
                    curve_a: created(6),
                    curve_b: on_turn(created(2), -1),
                }),
            },
            SketchEdit::AddConstraint {
                constraint: Constraint::Value(ValueConstraint::Radius {
                    circle: created(2),
                    value: 0.4,
                }),
            },
        ])
        .expect("solves")
}

#[test]
fn on_a_turning_flat_a_copy_lies_at_its_original_turned() {
    let (sketch, names) = on_the_fan();
    let r = Fan::narrow().turn();
    for (id, p) in sketch.points() {
        if let Some(copy) = p.copy {
            let expected = r.power(copy.turn).apply(at(&sketch, copy.of));
            assert!((at(&sketch, id) - expected).length() < NEAR, "{:?}", p.name);
        }
    }
    let (points, entities) = copies(&sketch);
    assert_eq!(points.iter().map(|c| c.turn).collect::<Vec<_>>(), [1, -1]);
    assert_eq!(entities.len(), 1);
    // The tangent line touches the copy of the circle one turn back, with the radius of the circle.
    let line = sketch.entity_id(&names[6][0]).expect("the line");
    let (a, b) = ends(&sketch, line);
    let centre = r
        .inverse()
        .apply(at(&sketch, sketch.point_id(&names[0][0]).expect("the centre")));
    assert!((distance_to_line(centre, a, b) - 0.4).abs() < NEAR);
}

#[test]
fn the_jacobian_of_the_copies_on_a_turning_flat_matches_central_differences() {
    let (sketch, _) = on_the_fan();
    let system = System::new(&sketch);
    let x = system.start();
    let (_, j) = system.evaluate(&x);
    // The step of the central differences and the agreement they reach with it.
    let h = 1e-6;
    let agreement = 1e-6;
    for k in 0..system.unknowns() {
        let shifted = |d: f64| {
            let mut y = x.clone();
            y[k] += d;
            system.evaluate(&y).0
        };
        let (plus, minus) = (shifted(h), shifted(-h));
        for row in 0..system.rows() {
            let numeric = (plus[row] - minus[row]) / (2.0 * h);
            assert!(
                (j[(row, k)] - numeric).abs() <= agreement * (1.0 + numeric.abs()),
                "row {row} ({:?}), unknown {k}: {} against {numeric}",
                system.owner(row),
                j[(row, k)]
            );
        }
    }
}

/// A Surface Sketch on the mantle of radius 1 with `lines`, each from its start to its end: the sketch and the names
/// of the lines.
fn lines_on_mantle(lines: &[(Vec2, Vec2)]) -> (Sketch, Vec<Name>) {
    lines_on(Mantle::of(1.0), lines)
}

/// A Surface Sketch on `faces` with `lines`, each from its start to its end: the sketch and the names of the lines.
fn lines_on(faces: Arc<dyn FacesLaidFlat>, lines: &[(Vec2, Vec2)]) -> (Sketch, Vec<Name>) {
    let mut edits = Vec::new();
    for &(a, b) in lines {
        let first = edits.len();
        edits.push(SketchEdit::AddPoint {
            position: a.with_z(0.0),
        });
        edits.push(SketchEdit::AddPoint {
            position: b.with_z(0.0),
        });
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(first),
                end: created(first + 1),
            }),
            construction: false,
        });
    }
    let (sketch, names) = on(faces).edit(&edits).expect("solves");
    let lines = (0..lines.len()).map(|l| names[3 * l + 2][0].clone()).collect();
    (sketch, lines)
}

/// The number of pieces of the entity named `name`.
fn pieces_of(sketch: &Sketch, name: &Name) -> usize {
    let id = sketch.entity_id(name).expect("the entity");
    sketch
        .pieces()
        .expect("pieces")
        .iter()
        .filter(|p| p.entity == id)
        .count()
}

/// The edits of a line along the circumference of the mantle from (0, 0), as long as `length`: its points are made by
/// the edits 0 and 1, it by edit 2.
fn along(length: f64, construction: bool) -> Vec<SketchEdit> {
    vec![
        SketchEdit::AddPoint { position: Vec3::ZERO },
        SketchEdit::AddPoint {
            position: Vec3::X * length,
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(0),
                end: created(1),
            }),
            construction,
        },
    ]
}

#[test]
fn an_edit_after_which_a_curve_lies_over_itself_on_the_faces_is_refused_and_names_it() {
    let empty = on(Mantle::of(1.0));
    let (short, names) = empty.edit(&along(TAU - 0.5, false)).expect("it ends before its start");
    let line = &names[2][0];
    assert_eq!(pieces_of(&short, line), 0, "uncut, the entity is its only piece");
    let over_itself = Some(SketchError::OverlapsItself(line.clone()));
    assert_eq!(empty.edit(&along(TAU + 0.5, false)).err(), over_itself);
    // Once around it closes a ring, and on a slant it runs beside its copies.
    assert!(empty.edit(&along(TAU, false)).is_ok());
    let (helix, slanted) = lines_on_mantle(&[(Vec2::new(0.0, 0.0), Vec2::new(3.0 * TAU, 1.0))]);
    assert_eq!(pieces_of(&helix, &slanted[0]), 0);
    // A line that is there is not made longer either.
    let as_long_as = |value| {
        [
            Constraint::Geometric(GeometricConstraint::HorizontalLine { line: named(line) }),
            Constraint::Value(ValueConstraint::HorizontalDistance {
                a: named(&names[0][0]),
                b: named(&names[1][0]),
                value,
            }),
        ]
        .map(|constraint| SketchEdit::AddConstraint { constraint })
    };
    assert_eq!(short.edit(&as_long_as(TAU + 1.0)).err(), over_itself);
    assert!(short.edit(&as_long_as(TAU - 1.0)).is_ok());
    // Construction geometry bounds no region.
    assert!(empty.edit(&along(TAU + 0.5, true)).is_ok());
}

#[test]
fn a_circle_about_the_centre_of_the_turns_lies_over_itself_and_one_beside_it_does_not() {
    let circle = |at: Vec2| {
        on(Arc::new(Fan::narrow())).edit(&[
            SketchEdit::AddPoint {
                position: at.with_z(0.0),
            },
            SketchEdit::AddEntity {
                geometry: EntityGeometry::Circle(CircleEntity {
                    center: created(0),
                    radius: 0.25,
                }),
                construction: false,
            },
        ])
    };
    let center = Fan::narrow().center;
    let refused = circle(center).err();
    assert!(matches!(refused, Some(SketchError::OverlapsItself(_))), "{refused:?}");
    assert!(circle(center + Vec2::X * 0.1).is_ok(), "it crosses its copies");
}

#[test]
fn what_lies_over_itself_after_a_drag_is_told_by_the_regions_and_every_edit_of_it_goes_on() {
    let (short, names) = on(Mantle::of(1.0)).edit(&along(TAU - 0.5, false)).expect("a line");
    let (end, line) = (&names[1][0], &names[2][0]);
    // Three times around: each half lies over itself as well.
    let long = short.drag(end, Vec3::X * 3.0 * TAU).expect("the pointer puts it there");
    assert_eq!(
        long.pieces().map(|_| ()),
        Err(SketchError::OverlapsItself(line.clone()))
    );
    let beside = SketchEdit::AddPoint {
        position: Vec3::Y * 5.0,
    };
    assert!(long.edit(&[beside]).is_ok(), "an edit of something else");
    let halves = SketchEdit::Split {
        entity: named(line),
        at: SplitPlace::Nearest(Vec3::X * 1.5 * TAU),
    };
    assert!(long.edit(&[halves]).is_ok(), "the pieces of what lay over itself");
}

#[test]
fn a_line_is_cut_where_the_copy_of_another_crosses_it_on_another_turn() {
    // A short line across the main turn at x = 1, and one on the next turn across its copy at x = 1 + TAU.
    let lines = [
        (Vec2::new(1.0, -1.0), Vec2::new(1.0, 1.0)),
        (Vec2::new(TAU + 0.5, 0.0), Vec2::new(TAU + 1.5, 0.0)),
    ];
    let (sketch, names) = lines_on_mantle(&lines);
    assert_eq!(pieces_of(&sketch, &names[0]), 2);
    assert_eq!(pieces_of(&sketch, &names[1]), 2);
    // Each piece is named after the other line, which cuts it on the Faces.
    let pieces = sketch.pieces().expect("pieces");
    let across = sketch.entity_id(&names[1]).expect("the line on the next turn");
    for piece in pieces.iter().filter(|p| p.entity == across) {
        assert!(
            piece.name.to_text().contains(&names[0].to_text()),
            "{}",
            piece.name.to_text()
        );
    }
    let meets = sketch.curve_intersections(&names[0], &names[1]).expect("intersects");
    assert_eq!(meets.len(), 1);
    assert_eq!(
        meets[0].turn, -1,
        "the copy of the second one turn back meets the first"
    );
    assert!((meets[0].position.xy() - Vec2::new(1.0, 0.0)).length() < NEAR);
    // On Faces that do not go around they do not meet.
    let (strip, names) = lines_on(Arc::new(Strip { mirrored: false }), &lines);
    assert!(
        strip
            .curve_intersections(&names[0], &names[1])
            .expect("intersects")
            .is_empty()
    );
    assert_eq!(pieces_of(&strip, &names[0]), 0);
}

#[test]
fn a_circle_wider_than_the_circumference_is_cut_where_it_meets_its_copy() {
    let (sketch, names) = on(Mantle::of(1.0))
        .edit(&[
            SketchEdit::AddPoint { position: Vec3::ZERO },
            SketchEdit::AddEntity {
                geometry: EntityGeometry::Circle(CircleEntity {
                    center: created(0),
                    radius: 4.0,
                }),
                construction: false,
            },
        ])
        .expect("solves");
    // It meets its copies one turn on and one back at x = ±π, two points each: four cuts, four pieces.
    assert_eq!(pieces_of(&sketch, &names[1][0]), 4);
    let ends: Vec<f64> = sketch
        .pieces()
        .expect("pieces")
        .iter()
        .map(|p| p.curve.eval(p.t0).x.abs())
        .collect();
    for x in ends {
        assert!((x - std::f64::consts::PI).abs() < NEAR, "{x}");
    }
}

#[test]
fn trimming_at_the_copy_of_a_line_keeps_the_end_on_that_copy() {
    let (sketch, names) = lines_on_mantle(&[
        (Vec2::new(1.0, -1.0), Vec2::new(1.0, 1.0)),
        (Vec2::new(TAU + 0.5, 0.0), Vec2::new(TAU + 1.5, 0.0)),
    ]);
    let (trimmed, _) = sketch
        .edit(&[SketchEdit::Trim {
            entity: named(&names[1]),
            pick: Vec3::new(TAU + 1.3, 0.0, 0.0),
        }])
        .expect("trims");
    let kept = trimmed
        .entities()
        .find(|(_, e)| e.copy.is_none() && e.name != names[0] && matches!(e.geometry, EntityGeometry::Line(_)))
        .map(|(id, _)| id)
        .expect("the piece that stays");
    let (start, end) = ends(&trimmed, kept);
    assert!((start - Vec2::new(TAU + 0.5, 0.0)).length() < NEAR);
    assert!((end - Vec2::new(TAU + 1.0, 0.0)).length() < NEAR, "{end:?}");
    // The new end is held on the copy of the first line one turn on.
    let first = trimmed.entity_id(&names[0]).expect("the first line");
    let (copies_of_points, copies_of_entities) = copies(&trimmed);
    assert_eq!(copies_of_entities, [TurnCopy { of: first, turn: 1 }]);
    assert!(copies_of_points.iter().all(|c| c.turn == 1));
}

#[test]
fn a_relation_of_the_copy_of_a_trimmed_end_goes_or_passes_as_one_of_the_end() {
    // A line along the circumference, another across it, and a point beside: its height is that of the copy of the
    // end one turn on, or it is as far from that copy as it is now.
    let lines = [
        (Vec2::new(1.0, 0.0), Vec2::new(2.0, 0.0)),
        (Vec2::new(1.5, -1.0), Vec2::new(1.5, 1.0)),
    ];
    let (sketch, names) = lines_on_mantle(&lines);
    let end_of = |s: &Sketch, line: EntityId| s.entity(line).geometry.line().end;
    let line = sketch.entity_id(&names[0]).expect("the line");
    let end = sketch.point(end_of(&sketch, line)).name.clone();
    let copy = on_turn(named(&end), 1);
    let beside = SketchRef::Created { edit: 0, index: 0 };
    let height = GeometricConstraint::HorizontalPoints {
        a: copy.clone(),
        b: beside.clone(),
    };
    let distance = ValueConstraint::PointPointDistance {
        a: copy,
        b: beside,
        value: TAU - 1.0,
    };
    for (relation, passes) in [
        (Constraint::Geometric(height), true),
        (Constraint::Value(distance), false),
    ] {
        let (related, _) = sketch
            .edit(&[
                SketchEdit::AddPoint {
                    position: Vec3::new(3.0, 0.0, 0.0),
                },
                crate::test_support::condition(GeometricConstraint::HorizontalLine { line: named(&names[0]) }),
                SketchEdit::AddConstraint { constraint: relation },
            ])
            .expect("the relation holds as drawn");
        let trimmed = related.trim(&names[0], Vec3::new(1.9, 0.0, 0.0)).expect("trims");
        assert!(trimmed.point_id(&end).is_err(), "the end is gone");
        let piece = trimmed
            .own_entities()
            .find(|(_, e)| e.name != names[1])
            .map(|(id, _)| id)
            .expect("the piece");
        let of = end_of(&trimmed, piece);
        let expected: &[TurnCopy<SketchPointId>] = if passes { &[TurnCopy { of, turn: 1 }] } else { &[] };
        assert_eq!(copies(&trimmed).0, expected);
    }
}

/// A Surface Sketch on the fan about (0, 5) that turns by 1.4π, wider than half a revolution, with a line b through
/// `q` along `direction` from `before` behind it to `after` ahead, and a short line a across the copy of b one turn on
/// at R(q): the sketch, the names of a and b, and R(q).
fn across_a_copy_on_a_wide_cone(q: Vec2, direction: Vec2, before: f64, after: f64) -> (Sketch, Name, Name, Vec2) {
    let fan = Fan {
        center: Vec2::new(0.0, 5.0),
        angle: 1.4 * std::f64::consts::PI,
    };
    let r = fan.turn();
    let middle = r.apply(q);
    let along = r.apply(q + direction) - middle;
    let side = Vec2::new(-along.y, along.x);
    let lines = [
        (middle - side, middle + side),
        (q - direction * before, q + direction * after),
    ];
    let (sketch, names) = lines_on(Arc::new(fan), &lines);
    (sketch, names[0].clone(), names[1].clone(), middle)
}

#[test]
fn on_a_wide_cone_a_copy_meets_only_within_the_reach() {
    let center = Vec2::new(0.0, 5.0);
    // The reach is ±π about the angle of the origin seen from the centre.
    let reach = atan2(-center.y, -center.x);
    let outward = |theta: f64| {
        let (sin, cos) = sin_cos(theta);
        Vec2::new(cos, sin)
    };
    let at = |theta: f64, radius: f64| center + outward(theta) * radius;
    // Radial, 0.9 ahead of the reach: carried one turn on, 0.9 + 1.4π beyond the cut, over the flat of another turn.
    let (beyond, a, b, _) = across_a_copy_on_a_wide_cone(at(reach + 0.9, 5.0), outward(reach + 0.9), 1.0, 1.0);
    assert!(beyond.curve_intersections(&a, &b).expect("intersects").is_empty());
    assert!(beyond.curve_intersections(&b, &a).expect("intersects").is_empty());
    assert_eq!(pieces_of(&beyond, &a), 0);
    // b across the tangent 1.1 ahead of the reach, so long that its copy one turn on lies over the cut of the reach,
    // and a at 45° through the part of the copy beyond the cut, itself across the cut: the boxes of both span the
    // cut, so the turns of the boxes take this copy, and only the parts of it within the reach count.
    let theta = reach - 1.115;
    let q = at(theta, 5.0);
    let tangent = outward(theta + std::f64::consts::FRAC_PI_2);
    let fan = Fan {
        center,
        angle: 1.4 * std::f64::consts::PI,
    };
    let m = fan.turn().apply(q);
    let radial = (m - center).normalized().expect("off the centre");
    let slant = (radial + Vec2::new(-radial.y, radial.x)) * std::f64::consts::FRAC_1_SQRT_2;
    let (straddling, names) = lines_on(
        Arc::new(fan),
        &[
            (m - slant * 3.0, m + slant * 3.0),
            (q - tangent * 2.1, q + tangent * 2.1),
        ],
    );
    assert!(
        straddling
            .curve_intersections(&names[0], &names[1])
            .expect("intersects")
            .is_empty()
    );
    assert_eq!(pieces_of(&straddling, &names[0]), 0);
    // 2.5 behind the reach: carried one turn on, within it; there a meets the copy of b.
    let (within, a, b, middle) = across_a_copy_on_a_wide_cone(at(reach - 2.5, 5.0), outward(reach - 2.5), 1.0, 1.0);
    let meets = within.curve_intersections(&a, &b).expect("intersects");
    assert_eq!(meets.len(), 1);
    assert_eq!(meets[0].turn, 1);
    assert!((meets[0].position.xy() - middle).length() < NEAR);
    assert_eq!(pieces_of(&within, &a), 2);
    assert_eq!(pieces_of(&within, &b), 2);
}

#[test]
fn a_crossing_with_a_copy_is_a_snap_point_on_both_curves() {
    let (sketch, names) = lines_on_mantle(&[
        (Vec2::new(1.0, -1.0), Vec2::new(1.0, 1.0)),
        (Vec2::new(TAU + 0.5, 0.0), Vec2::new(TAU + 1.5, 0.0)),
    ]);
    let points = snap_points(&sketch.snap_curves(), &[], None, sketch.turns(), 0..=0).expect("intersects");
    let crossings: Vec<(Vec2, Name, Name, i32)> = points
        .iter()
        .filter_map(|p| match &p.kind {
            SnapKind::Intersection { curve_a, curve_b, turn } => {
                Some((p.position.xy(), curve_a.clone(), curve_b.clone(), *turn))
            }
            _ => None,
        })
        .collect();
    assert_eq!(crossings.len(), 2);
    let on = |at: Vec2, a: &Name, b: &Name, turn: i32| {
        crossings
            .iter()
            .any(|(p, x, y, k)| (*p - at).length() < NEAR && x == a && y == b && *k == turn)
    };
    // The copy of b one turn back crosses a, and the copy of a one turn on crosses b.
    assert!(on(Vec2::new(1.0, 0.0), &names[0], &names[1], -1));
    assert!(on(Vec2::new(TAU + 1.0, 0.0), &names[1], &names[0], 1));
    // Without the turns only the flat counts, where they do not cross.
    let flat = snap_points(&sketch.snap_curves(), &[], None, Turns::None, 0..=0).expect("intersects");
    assert!(!flat.iter().any(|p| matches!(p.kind, SnapKind::Intersection { .. })));
}

#[test]
fn an_object_on_another_turn_by_its_name_is_its_copy_there_which_names_its_original() {
    let (mut sketch, point, line) = ring();
    let point_name = sketch.point(point).name.clone();
    let line_name = sketch.entity(line).name.clone();
    // Turn 0 is the object itself, which is no copy.
    assert_eq!(sketch.object_on_turn(&point_name, 0), Ok(point_name.clone()));
    assert_eq!(sketch.original_of(&point_name), None);
    // The copy one turn on exists: the end of the ring.
    let EntityGeometry::Line(l) = &sketch.entity(line).geometry else {
        panic!("a line");
    };
    let end = sketch.point(l.end).name.clone();
    assert_eq!(sketch.object_on_turn(&point_name, 1), Ok(end.clone()));
    assert_eq!(sketch.original_of(&end), Some((point_name.clone(), 1)));
    // Two turns back is made, at the point moved by R⁻², and the copy of a copy is that of the original.
    let entities_before = sketch.entities().count();
    let back = sketch.object_on_turn(&end, -3).expect("a copy");
    assert_eq!(sketch.original_of(&back), Some((point_name.clone(), -2)));
    let back_id = sketch.point_id(&back).expect("a point");
    assert!((at(&sketch, back_id) - Vec2::new(1.0 - 2.0 * TAU, 2.0)).length() < NEAR);
    let line_back = sketch.object_on_turn(&line_name, -1).expect("a copy of the line");
    assert_eq!(sketch.original_of(&line_back), Some((line_name.clone(), -1)));
    assert_eq!(sketch.entities().count(), entities_before + 1);
}

#[test]
fn an_object_on_another_turn_by_its_name_is_refused_where_it_has_none() {
    let (mut sketch, _, _, radius) = tangent_on_the_next_turn();
    assert_eq!(
        sketch.object_on_turn(&radius, 1),
        Err(SketchError::WrongEntityKind(radius.clone()))
    );
    assert_eq!(sketch.original_of(&radius), None);
    let unknown = sketch_name();
    assert_eq!(
        sketch.object_on_turn(&unknown, 1),
        Err(SketchError::Unknown(unknown.clone()))
    );
    assert_eq!(sketch.original_of(&unknown), None);
}

#[test]
fn entities_are_mirrored_at_the_copy_of_a_line_on_another_turn_and_follow_through_it() {
    // A source left of the axis x = 3, and a ring, whose line runs from its point to the copy of it one turn on.
    let line = |start, end| SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity { start, end }),
        construction: false,
    };
    let point = |x: f64, y: f64| SketchEdit::AddPoint {
        position: Vec3::new(x, y, 0.0),
    };
    let (sketch, names) = on(Mantle::of(1.0))
        .edit(&[
            point(3.0, -1.0),
            point(3.0, 4.0),
            line(created(0), created(1)),
            point(1.0, 1.0),
            point(2.0, 1.5),
            line(created(3), created(4)),
            point(0.5, 2.5),
            line(created(6), on_turn(created(6), 1)),
        ])
        .expect("solves");
    let [axis, source, ring] = [2, 5, 7].map(|k: usize| named(&names[k][0]));
    let (after, made) = sketch
        .edit(&[SketchEdit::Mirror {
            entities: vec![source, ring],
            line: on_turn(axis, 1),
        }])
        .expect("both have an image");
    let ends = |s: &Sketch, line: &Name| {
        let EntityGeometry::Line(l) = &s.entity(s.entity_id(line).expect("a line")).geometry else {
            panic!("a line");
        };
        [at(s, l.start), at(s, l.end)]
    };
    let check = |s: &Sketch| {
        for (source, image) in [(&names[5][0], &made[0][0]), (&names[7][0], &made[0][1])] {
            for (p, q) in ends(s, source).into_iter().zip(ends(s, image)) {
                assert!(
                    (q - Vec2::new(2.0 * (3.0 + TAU) - p.x, p.y)).length() < NEAR,
                    "{p:?} against {q:?}"
                );
            }
        }
    };
    check(&after);
    // The points of the axis stay where they are, the source is dragged.
    let held = [0, 1].map(|k: usize| SketchEdit::AddConstraint {
        constraint: Constraint::Geometric(GeometricConstraint::Fix {
            point: named(&names[k][0]),
        }),
    });
    let (held, _) = after.edit(&held).expect("solves");
    let dragged = held.drag(&names[6][0], Vec3::new(0.8, 2.0, 0.0)).expect("drags");
    check(&dragged);
}

#[test]
fn a_copy_stands_for_its_original_in_an_offset_which_follows_it() {
    let (sketch, circle, _, radius) = tangent_on_the_next_turn();
    let copy = sketch.copies_of_entity(circle)[0];
    let offset = SketchEdit::OffsetEntities {
        distance: 0.25,
        entities: vec![named(&sketch.entity(copy).name), named(&sketch.entity(circle).name)],
        construction: false,
    };
    let (sketch, made) = sketch.edit(&[offset]).expect("a circle has an offset");
    assert_eq!(made[0].len(), 3, "the offset, one circle and its centre");
    let (id, derivation) = sketch.derivations().last().expect("the offset");
    assert_eq!(derivation.own.iter().map(|s| s.entity).collect::<Vec<_>>(), [circle]);
    let image = sketch.derived_entities(id)[0];
    let radius_of = |sketch: &Sketch, e: EntityId| match &sketch.entity(e).geometry {
        EntityGeometry::Circle(circle) => circle.radius,
        other => panic!("a circle, not {other:?}"),
    };
    assert!((radius_of(&sketch, image) - 0.75).abs() <= NEAR);
    let wider = sketch.set_value(&radius, 0.6).expect("wider");
    assert!((radius_of(&wider, image) - 0.85).abs() <= NEAR);
}

#[test]
fn the_offset_of_a_line_around_the_faces_goes_as_far_around() {
    let (sketch, point, line) = ring();
    let offset = SketchEdit::OffsetEntities {
        distance: 0.5,
        entities: vec![named(&sketch.entity(line).name)],
        construction: false,
    };
    let (sketch, _) = sketch.edit(&[offset]).expect("a line has an offset");
    let id = sketch.derivations().last().expect("the offset").0;
    let points = sketch.derived_points(id);
    assert_eq!(points.len(), 2);
    let moved = sketch
        .drag(&sketch.point(point).name, Vec3::new(1.5, 3.0, 0.0))
        .expect("free to go");
    let start = at(&moved, point) + Vec2::new(0.0, 0.5);
    for (p, turn) in points.into_iter().zip([0.0, 1.0]) {
        let wanted = start + Vec2::new(turn * TAU, 0.0);
        assert!(
            (at(&moved, p) - wanted).length() <= NEAR,
            "{:?}, not {wanted:?}",
            at(&moved, p)
        );
    }
}
