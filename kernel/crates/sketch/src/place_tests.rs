//! Tests of the places of the points of a Surface Sketch on its Faces and of their carrying to new Faces.

use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::sync::Arc;

use pm_geometric_algorithms::Turns;
use pm_geometry::{CarriedParameters, Circle, Curve, CurveEval, Frame, PlaneMetric};
use pm_naming::{EntityKind, Evidence, Key, Link, LinkKind, Name, Reference, Relation, SplitGroup, Token};
use pm_numerics::{Box3, Motion2, Vec2, Vec3};

use crate::constraint::{GeometricConstraint as G, ValueConstraint as V};
use crate::derivation::{DerivationKind, Derived, DerivedEntity, DerivedKey, DerivedPoint, OffsetSides};
use crate::edit::{FIRST_YIELDED, SketchEdit, SketchRef};
use crate::entity::{EntityGeometry, FixedCurveEntity};
use crate::id::{EntityId, SketchPointId};
use crate::pattern::{LinearStep, PatternDirection, PatternSpec, Spacing, StepSpec};
use crate::place::{FacesLaidFlat, KeptTurns, PointPlace, SurfacePlace};
use crate::shape::Shape;
use crate::sketch::{Sketch, SketchSpace};
use crate::test_support::{
    Mantle, Nowhere, circle_edits, condition, created, dimension, model, position, projected, sketch_name,
};

/// A Surface Sketch on `faces`, without a boundary to derive, with points at `at`: the sketch and the points.
fn on(faces: Arc<dyn FacesLaidFlat>, at: &[Vec2]) -> (Sketch, Vec<SketchPointId>) {
    let empty = Sketch::new_on_faces(
        sketch_name(),
        Frame::WORLD,
        faces,
        &Derived::in_space(SketchSpace::Planar),
    )
    .expect("no boundary to solve");
    let edits: Vec<SketchEdit> = at
        .iter()
        .map(|p| SketchEdit::AddPoint {
            position: p.with_z(0.0),
        })
        .collect();
    let (sketch, names) = empty.edit(&edits).expect("free points");
    let points = names.iter().map(|n| sketch.point_id(&n[0]).expect("a point")).collect();
    (sketch, points)
}

/// The position of a point in the flat.
fn at(sketch: &Sketch, id: SketchPointId) -> Vec2 {
    let p = sketch.point(id).position;
    Vec2::new(p.x, p.y)
}

#[test]
fn a_point_has_its_place_and_its_turn_and_the_origin_none() {
    let mantle = Mantle::of(2.0);
    let (sketch, points) = on(
        mantle.clone(),
        &[Vec2::new(1.0, 3.0), Vec2::new(1.0 + mantle.width(), -1.0)],
    );
    let place = |id| sketch.place_of_point(id).expect("a place");
    let PointPlace { place: first, turn } = place(points[0]);
    assert_eq!((first.face, turn), (0, 0));
    assert!((first.parameters.uv - Vec2::new(0.5, 3.0)).length() < 1e-12);
    let PointPlace { place: second, turn } = place(points[1]);
    assert_eq!(turn, 1, "one turn on");
    assert!((second.parameters.uv - Vec2::new(0.5, -1.0)).length() < 1e-12);
    assert_eq!(
        sketch.place_of_point(sketch.origin()),
        None,
        "the feature keeps the place of the origin"
    );
    assert_eq!(sketch.turn_motion(), mantle.turns().motion());
}

#[test]
fn laid_on_the_same_faces_every_point_stays() {
    let mantle = Mantle::of(2.0);
    let (sketch, points) = on(mantle.clone(), &[Vec2::new(1.0, 3.0), Vec2::new(-20.0, 1.0)]);
    let laid = sketch.laid_on(Frame::WORLD, mantle);
    for &id in &points {
        assert!((at(&laid, id) - at(&sketch, id)).length() < 1e-12);
    }
}

#[test]
fn on_a_wider_mantle_a_point_keeps_its_angle_its_height_and_its_turn() {
    let (sketch, points) = on(
        Mantle::of(2.0),
        &[Vec2::new(1.0, 3.0), Vec2::new(1.0 + TAU * 2.0, -1.0)],
    );
    let wider = Mantle::of(5.0);
    let laid = sketch.laid_on(Frame::WORLD, wider.clone());
    // The angle 0.5 at the radius 5.
    assert!((at(&laid, points[0]) - Vec2::new(2.5, 3.0)).length() < 1e-12);
    // One turn on, on the wider turn.
    assert!((at(&laid, points[1]) - Vec2::new(2.5 + wider.width(), -1.0)).length() < 1e-12);
    assert_eq!(laid.turn_motion(), wider.turns().motion());
}

#[test]
fn a_place_carried_onto_another_turn_comes_back_to_the_turn_where_it_lay() {
    // A point near the end of the main turn, and new Faces that put every carried place a turn on or back, as a seam
    // that moved does: of the copies, the one as many turns from the origin as the point lay is taken.
    let (sketch, points) = on(Mantle::of(1.0), &[Vec2::new(PI - 0.1, 0.0)]);
    for moved in [-1, 1] {
        let faces = Arc::new(Mantle { radius: 1.0, moved });
        let laid = sketch.laid_on(Frame::WORLD, faces);
        assert!(
            (at(&laid, points[0]) - Vec2::new(PI - 0.1, 0.0)).length() < 1e-12,
            "{moved}"
        );
    }
}

#[test]
fn the_content_keeps_the_places_and_carries_them_as_the_faces_did() {
    let (sketch, points) = on(
        Mantle::of(2.0),
        &[Vec2::new(1.0, 3.0), Vec2::new(1.0 + TAU * 2.0, -1.0)],
    );
    let content = sketch.content();
    assert!(content.points.iter().all(|p| p.place.is_some()));
    let read = Sketch::from_content(sketch_name(), Frame::WORLD, content.clone()).expect("the content reads");
    assert_eq!(read.content(), content, "places and R as they were kept");
    assert!(
        read.faces_laid_flat().is_none(),
        "until the feature hands its Faces over"
    );
    let wider = Mantle::of(5.0);
    let (from_read, from_faces) = (
        read.laid_on(Frame::WORLD, wider.clone()),
        sketch.laid_on(Frame::WORLD, wider),
    );
    for &id in &points {
        let read_id = read.point_id(&sketch.point(id).name).expect("the same names");
        assert!((at(&from_read, read_id) - at(&from_faces, id)).length() < 1e-12);
    }
}

#[test]
#[should_panic(expected = "only a Surface Sketch is laid on Faces")]
fn a_sketch_in_a_plane_is_not_laid_on_faces() {
    let _ = Sketch::new(sketch_name(), Frame::WORLD).laid_on(Frame::WORLD, Mantle::of(1.0));
}

#[test]
fn a_planar_sketch_has_no_places() {
    let (sketch, _) = Sketch::new(sketch_name(), Frame::WORLD)
        .edit(&[SketchEdit::AddPoint {
            position: Vec3::new(1.0, 2.0, 0.0),
        }])
        .expect("a point");
    let point = sketch
        .points()
        .map(|(id, _)| id)
        .find(|&id| id != sketch.origin())
        .expect("a point");
    assert_eq!(sketch.place_of_point(point), None);
    assert_eq!(sketch.turn_motion(), None);
    assert!(sketch.content().points.iter().all(|p| p.place.is_none()));
}

#[test]
fn the_sizes_of_the_places_and_the_sketch() {
    // The bytes the costs of the types name (64-bit targets). A tripwire for the costs in the doc comments: the layout
    // of a Rust type depends on the toolchain, and a change here asks for those costs to be read again.
    assert_eq!(
        (
            size_of::<pm_geometry::CarriedParameters>(),
            size_of::<SurfacePlace>(),
            size_of::<PointPlace>(),
            size_of::<Option<crate::place::FacesMemory>>(),
            size_of::<Sketch>()
        ),
        (64, 72, 80, 24, 1008)
    );
}

#[test]
fn a_point_stays_on_its_turn_however_much_wider_or_narrower_a_turn_becomes() {
    for (from, to) in [(10.0, 10.0), (8.0, 14.0), (10.0, 4.0), (14.0, 0.5), (0.5, 60.0)] {
        for angle in [-3.0, -1.5, 0.0, 1.5, 3.0, 3.3, -9.0] {
            let (sketch, points) = on(Mantle::of(from), &[Vec2::new(from * angle, 1.0)]);
            let laid = sketch.laid_on(Frame::WORLD, Mantle::of(to));
            let now = at(&laid, points[0]);
            assert!(
                (now - Vec2::new(to * angle, 1.0)).length() < 1e-9,
                "radius {from} to {to}: {angle} rad came to {} rad",
                now.x / to
            );
        }
    }
}

#[test]
fn turns_kept_the_shorter_way_round_are_counted_the_other_way_where_a_turn_is_wider_than_half_a_revolution() {
    // The flat of a cone about its tip at (0, 9), as its content was kept before the angle was: R directed so that the
    // shorter way round sets out to +x.
    let center = Vec2::new(0.0, 9.0);
    let around = |angle: f64, share: f64| Motion2::rotation_about(center, angle * share).apply(Vec2::ZERO);
    for angle in [2.0, 3.0, 4.0, 5.5] {
        let is_wide = angle > PI;
        let kept = Motion2::rotation_about(center, if is_wide { TAU - angle } else { angle });
        let now = Turns::about(Motion2::rotation_about(center, angle), angle).expect("a rotation");
        let (was, counts_the_other_way) = KeptTurns::Shorter(kept).counted(&now);
        assert_eq!(counts_the_other_way, is_wide, "{angle}");
        for share in [-0.4, 0.0, 0.3] {
            assert!(
                (was.coordinate(around(angle, share)) - share).abs() < 1e-12,
                "{angle}: {share}"
            );
        }
        // The angle kept, nothing is left to find out.
        assert_eq!(KeptTurns::Known(now).counted(&Turns::None), (now, false));
    }
    let beside = Motion2::translation(Vec2::new(7.0, 0.0));
    assert_eq!(
        KeptTurns::Shorter(beside).counted(&Turns::Beside(beside)),
        (Turns::Beside(beside), false)
    );
}

/// How far the point and the circle of [`linked_to_an_edge`] lie from the edge.
const DISTANCE: f64 = 3.0;

/// What Convert yields of the upright edge at 1 rad of a mantle of the radius `radius`.
fn upright(radius: f64) -> Derived {
    projected(&[(1, Vec3::new(radius, -10.0, 0.0), Vec3::new(radius, 20.0, 0.0))])
}

/// Takes `derived` from the edge of the model as construction geometry.
fn taking(derived: Derived) -> SketchEdit {
    SketchEdit::AddDerivation {
        kind: DerivationKind::Convert,
        sources: vec![Reference::restore(EntityKind::Edge, model(1))],
        construction: true,
        derived,
    }
}

/// The upright edge of a mantle of the radius `radius`, to its left a point dimensioned to it and a circle that touches
/// it: the sketch, and the names of the point and of the centre of the circle.
fn linked_to_an_edge(radius: f64) -> (Sketch, [Name; 2]) {
    let (sketch, _) = on(Mantle::of(radius), &[]);
    let x = radius - DISTANCE;
    let mut edits = vec![
        taking(upright(radius)),
        SketchEdit::AddPoint {
            position: Vec3::new(x, 3.0, 0.0),
        },
    ];
    let circle = edits.len();
    edits.extend(circle_edits(circle, x, 9.0, DISTANCE));
    let edge = SketchRef::Created {
        edit: 0,
        index: FIRST_YIELDED,
    };
    edits.push(dimension(V::PointLineDistance {
        point: created(1, 0),
        line: edge.clone(),
        value: DISTANCE,
    }));
    edits.push(condition(G::Tangent {
        curve_a: created(circle + 1, 0),
        curve_b: edge,
    }));
    edits.push(dimension(V::Radius {
        circle: created(circle + 1, 0),
        value: DISTANCE,
    }));
    let (sketch, names) = sketch.edit(&edits).expect("solves");
    let named = [1, circle].map(|k| names[k][0].clone());
    (sketch, named)
}

/// The sketch laid on a mantle of the radius `radius`, solved with its edge where that has it.
fn regenerated(sketch: &Sketch, radius: f64) -> Sketch {
    let yields = [Derived::in_space(SketchSpace::Planar), upright(radius)];
    let laid = sketch.laid_on(Frame::WORLD, Mantle::of(radius));
    laid.with_derived_after(sketch, &yields, &Nowhere).expect("solves")
}

/// How far a named point lies from the edge at 1 rad of a mantle of the radius `radius`, below 0 on its left.
fn beside_the_edge(sketch: &Sketch, name: &Name, radius: f64) -> f64 {
    position(sketch, name).x - radius
}

#[test]
fn what_hangs_on_an_edge_stays_on_its_side_however_much_wider_or_narrower_the_mantle_becomes() {
    let (sketch, names) = linked_to_an_edge(8.0);
    // The same from the content, as a file keeps it.
    let content = sketch.content();
    let read = Sketch::from_content(sketch_name(), Frame::WORLD, content.clone()).expect("the content reads");
    assert_eq!(read.content(), content);
    for (sketch, from) in [(&sketch, "solved"), (&read, "read")] {
        for radius in [8.2, 9.0, 14.0, 30.0, 4.0] {
            let solved = regenerated(sketch, radius);
            for name in &names {
                let beside = beside_the_edge(&solved, name, radius);
                assert!(
                    (beside + DISTANCE).abs() < 1e-6,
                    "{from}, {radius}: {name:?} is {beside}"
                );
            }
        }
    }
}

#[test]
fn a_sketch_whose_derivation_fails_is_stored_as_it_is_laid_and_keeps_its_sides() {
    let (sketch, names) = linked_to_an_edge(8.0);
    // The edge is not there while the mantle is wider: the sketch is opened as it is laid, edited and stored.
    let laid = sketch.laid_on(Frame::WORLD, Mantle::of(14.0));
    let edge = laid.entities().find(|(_, e)| e.is_taken()).expect("the edge").1;
    let ends = edge.geometry.line();
    for (end, y) in [(ends.start, -10.0), (ends.end, 20.0)] {
        assert!(
            (at(&laid, end) - Vec2::new(14.0, y)).length() < 1e-9,
            "the edge lies at 1 rad"
        );
    }
    let stored = laid.with_frame(*laid.frame()).content();
    let read = Sketch::from_content(sketch_name(), Frame::WORLD, stored).expect("the content reads");
    for radius in [14.0, 8.0, 25.0] {
        let solved = regenerated(&read, radius);
        for name in &names {
            let beside = beside_the_edge(&solved, name, radius);
            assert!((beside + DISTANCE).abs() < 1e-6, "{radius}: {name:?} is {beside}");
        }
    }
}

/// A quarter of a circle about the origin as a fixed curve between the points at 0 and at a quarter turn.
fn quarter(radius: f64) -> Derived {
    let circle = Circle::new(Frame::WORLD, radius);
    let ends = [0.0, FRAC_PI_2].map(|t| circle.eval(t));
    let point = |role: Token, position: Vec3| DerivedPoint {
        key: DerivedKey::new(role, vec![model(1)]),
        position,
    };
    let mut derived = Derived::in_space(SketchSpace::Planar);
    derived.points = vec![point(Token::Start, ends[0]), point(Token::End, ends[1])];
    derived.entities = vec![DerivedEntity {
        key: DerivedKey::new(Token::Projected, vec![model(1)]),
        geometry: EntityGeometry::FixedCurve(FixedCurveEntity {
            curve: Arc::new(Curve::Circle(circle)),
            t0: 0.0,
            t1: FRAC_PI_2,
            ends: Some([0, 1]),
            on_faces: None,
        }),
    }];
    derived
}

#[test]
fn a_taken_curve_that_its_points_do_not_define_goes_with_its_ends() {
    let (sketch, _) = on(Mantle::of(2.0), &[]);
    let (sketch, _) = sketch.edit(&[taking(quarter(2.0))]).expect("a fixed curve");
    let laid = sketch.laid_on(Frame::WORLD, Mantle::of(3.0));
    let entity = laid.entities().find(|(_, e)| e.is_taken()).expect("the curve").1;
    let EntityGeometry::FixedCurve(curve) = &entity.geometry else {
        panic!("a fixed curve, got {:?}", entity.geometry)
    };
    let ends = curve.ends.expect("it is open");
    // The start lay at 1 rad on the mantle, the end on the upright line through the origin.
    for (end, t, there) in [
        (ends[0], curve.t0, Vec3::new(3.0, 0.0, 0.0)),
        (ends[1], curve.t1, Vec3::new(0.0, 2.0, 0.0)),
    ] {
        assert!((laid.point(end).position - there).length() < 1e-9);
        assert!((curve.curve.eval(t) - there).length() < 1e-9);
    }
    // On the same mantle nothing changes at all.
    let same = sketch.laid_on(Frame::WORLD, Mantle::of(2.0));
    assert_eq!(same.content(), sketch.content());
}

/// Two walls in a row that lie in one plane as they are laid flat, the first `first` long with the origin and the zero
/// of its parameter at its middle, the second from where the first ends on.
#[derive(Debug)]
struct Walls {
    first: f64,
}

impl Walls {
    /// Where the first wall ends and the second begins.
    fn joint(&self) -> f64 {
        self.first / 2.0
    }
}

impl FacesLaidFlat for Walls {
    fn turns(&self) -> Turns {
        Turns::None
    }

    fn place_of(&self, p: Vec2) -> Option<PointPlace> {
        let (face, u) = match p.x <= self.joint() {
            true => (0, p.x),
            false => (1, p.x - self.joint()),
        };
        Some(PointPlace {
            place: SurfacePlace {
                face,
                parameters: CarriedParameters::values(Vec2::new(u, p.y)),
            },
            turn: 0,
        })
    }

    fn point_at(&self, place: &SurfacePlace) -> Option<Vec2> {
        let uv = place.parameters.uv;
        let from = if place.face == 0 { 0.0 } else { self.joint() };
        Some(Vec2::new(from + uv.x, uv.y))
    }

    fn metric(&self) -> Option<Arc<dyn PlaneMetric>> {
        None
    }
}

#[test]
fn what_lies_beyond_an_edge_stays_beyond_it_where_the_face_before_it_becomes_shorter() {
    // On the second wall a point 3 beyond the joint. As the first wall is measured from its middle, the end it had lies
    // beyond the point once the wall is much shorter.
    let walls = Walls { first: 40.0 };
    let (sketch, _) = on(Arc::new(Walls { first: 40.0 }), &[]);
    let edge = SketchRef::Created {
        edit: 0,
        index: FIRST_YIELDED,
    };
    let edits = [
        taking(upright(walls.joint())),
        SketchEdit::AddPoint {
            position: Vec3::new(walls.joint() + DISTANCE, 3.0, 0.0),
        },
        dimension(V::PointLineDistance {
            point: created(1, 0),
            line: edge,
            value: DISTANCE,
        }),
    ];
    let (sketch, names) = sketch.edit(&edits).expect("solves");
    for first in [100.0, 38.0, 10.0] {
        let now = Walls { first };
        let joint = now.joint();
        let yields = [Derived::in_space(SketchSpace::Planar), upright(joint)];
        let laid = sketch.laid_on(Frame::WORLD, Arc::new(now));
        let solved = laid.with_derived_after(&sketch, &yields, &Nowhere).expect("solves");
        let beyond = position(&solved, &names[1][0]).x - joint;
        assert!((beyond - DISTANCE).abs() < 1e-6, "{first}: {beyond}");
    }
}

#[test]
fn a_conic_stays_as_full_where_its_ends_are_carried_apart() {
    // Its start lies on the first wall and the rest of it on the second, which goes away from it and comes nearer.
    const RHO: f64 = 0.6;
    let walls = Walls { first: 40.0 };
    let corners = [(-10.0, 2.0), (12.0, 4.0), (5.0, 15.0)].map(|(x, y)| Vec2::new(walls.joint() + x, y));
    let (sketch, points) = on(Arc::new(walls), &corners);
    let [start, end, apex] = [0, 1, 2].map(|k| SketchRef::Name(sketch.point(points[k]).name.clone()));
    let middle = (corners[0] + corners[1]) * 0.5;
    let shoulder = middle + (corners[2] - middle) * RHO;
    let shape = Shape::Conic {
        start,
        end,
        apex,
        shoulder: shoulder.with_z(0.0),
    };
    let drawn = SketchEdit::AddShape {
        shape,
        construction: false,
    };
    let (sketch, names) = sketch.edit(&[drawn]).expect("a conic");
    let conic = |s: &Sketch| s.entity_id(&names[0][0]).expect("the conic");
    for first in [60.0, 25.0, 20.0] {
        let laid = sketch.laid_on(Frame::WORLD, Arc::new(Walls { first }));
        let width = |s: &Sketch| at(s, points[1]).x - at(s, points[0]).x;
        assert!(
            (width(&laid) - width(&sketch)).abs() > 1.0,
            "{first}: its ends moved apart"
        );
        let full = laid.fullness(conic(&laid)).expect("a conic");
        assert!((full - RHO).abs() < 1e-12, "{first}: {full}");
    }
    let same = sketch.laid_on(Frame::WORLD, Arc::new(Walls { first: 40.0 }));
    assert_eq!(same.content(), sketch.content(), "nothing moved");
}

/// The fullness of the conics that start at an image of a point, in the tests of their laying.
const FROM_AN_IMAGE: f64 = 0.6;

/// The conic from `start` to the point `end` by the point `apex` of `sketch`, [`FROM_AN_IMAGE`] full while `start` lies
/// at `from`: the sketch with it, and its ID.
fn conic_from(sketch: &Sketch, start: SketchRef, from: Vec2, [end, apex]: [SketchPointId; 2]) -> (Sketch, EntityId) {
    let middle = (from + at(sketch, end)) * 0.5;
    let by_name = |id: SketchPointId| SketchRef::Name(sketch.point(id).name.clone());
    let shape = Shape::Conic {
        start,
        end: by_name(end),
        apex: by_name(apex),
        shoulder: (middle + (at(sketch, apex) - middle) * FROM_AN_IMAGE).with_z(0.0),
    };
    let drawn = SketchEdit::AddShape {
        shape,
        construction: false,
    };
    let (sketch, names) = sketch.edit(&[drawn]).expect("a conic");
    let conic = sketch.entity_id(&names[0][0]).expect("the conic");
    (sketch, conic)
}

#[test]
fn a_conic_from_an_instance_of_a_pattern_stays_as_full_where_the_seed_is_carried() {
    // The seed lies on the second wall, the ends of the conic that no pattern leads on the first one.
    let walls = Walls { first: 40.0 };
    let (sketch, points) = on(
        Arc::new(Walls { first: 40.0 }),
        &[Vec2::new(12.0, 4.0), Vec2::new(5.0, 15.0)],
    );
    let seed = Vec2::new(walls.joint() + 5.0, 3.0);
    let mut edits = circle_edits(0, seed.x, seed.y, 1.0);
    edits.push(SketchEdit::AddPattern {
        seeds: vec![created(1, 0)],
        layout: PatternSpec::Linear {
            first: PatternDirection {
                step: StepSpec::New(LinearStep {
                    along: None,
                    reverse: false,
                    distance: DISTANCE,
                }),
                spacing: Spacing::Step,
                count: 3,
            },
            second: None,
        },
        expressions: Default::default(),
        skipped: Vec::new(),
    });
    let (sketch, _) = sketch.edit(&edits).expect("solves");
    // The centre of the first copy is the end of the step; that of the second one is an image.
    let mut images = sketch.points().filter(|(_, p)| p.instance.is_some());
    let (instance, _) = images.next().expect("the centre of the second copy");
    let start = SketchRef::Name(sketch.point(instance).name.clone());
    let (sketch, conic) = conic_from(&sketch, start, at(&sketch, instance), [points[0], points[1]]);
    for first in [60.0, 25.0] {
        let laid = sketch.laid_on(Frame::WORLD, Arc::new(Walls { first }));
        let went = at(&laid, instance).x - at(&sketch, instance).x;
        assert!((went - (first - 40.0) / 2.0).abs() < 1e-12, "{first}: with its seed");
        let full = laid.fullness(conic).expect("a conic");
        assert!((full - FROM_AN_IMAGE).abs() < 1e-12, "{first}: {full}");
    }
}

#[test]
fn a_conic_from_a_copy_on_another_turn_stays_as_full_where_the_mantle_becomes_wider() {
    let mantle = Mantle::of(2.0);
    let corners = [(1.0, 3.0), (6.0, 2.0), (7.0, 9.0)].map(|(x, y)| Vec2::new(x, y));
    let (sketch, points) = on(mantle.clone(), &corners);
    let start = SketchRef::OnTurn {
        of: Box::new(SketchRef::Name(sketch.point(points[0]).name.clone())),
        turn: 1,
    };
    let from = corners[0] + Vec2::new(mantle.width(), 0.0);
    let (sketch, conic) = conic_from(&sketch, start, from, [points[1], points[2]]);
    for radius in [3.0, 1.5] {
        let laid = sketch.laid_on(Frame::WORLD, Mantle::of(radius));
        let full = laid.fullness(conic).expect("a conic");
        assert!((full - FROM_AN_IMAGE).abs() < 1e-12, "{radius}: {full}");
    }
}

#[test]
fn the_step_of_a_pattern_keeps_its_direction_where_the_face_before_its_end_becomes_shorter() {
    // The step runs from the first wall to the second one.
    let walls = Walls { first: 40.0 };
    let (sketch, _) = on(Arc::new(Walls { first: 40.0 }), &[]);
    let mut edits = circle_edits(0, walls.joint() - DISTANCE, 3.0, 1.0);
    edits.push(SketchEdit::AddPattern {
        seeds: vec![created(1, 0)],
        layout: PatternSpec::Linear {
            first: PatternDirection {
                step: StepSpec::New(LinearStep {
                    along: None,
                    reverse: false,
                    distance: 2.0 * DISTANCE,
                }),
                spacing: Spacing::Step,
                count: 3,
            },
            second: None,
        },
        expressions: Default::default(),
        skipped: Vec::new(),
    });
    let (sketch, names) = sketch.edit(&edits).expect("solves");
    let yields = [Derived::in_space(SketchSpace::Planar)];
    for first in [100.0, 38.0, 10.0] {
        let laid = sketch.laid_on(Frame::WORLD, Arc::new(Walls { first }));
        let solved = laid.with_derived_after(&sketch, &yields, &Nowhere).expect("solves");
        let seed = position(&solved, &names[0][0]);
        let last = solved
            .points()
            .filter(|(_, p)| p.instance.is_some())
            .map(|(_, p)| p.position.x);
        let last = last.fold(f64::NEG_INFINITY, f64::max);
        assert!((last - seed.x - 4.0 * DISTANCE).abs() < 1e-6, "{first}: {last}");
    }
}

/// What a derivation yields of the line named `source` upright at `x`, 10 long.
fn projected_upright(source: &Name, x: f64) -> Derived {
    let mut derived = upright(x);
    derived.entities[0].key = DerivedKey::new(Token::Projected, vec![source.clone()]);
    derived
}

#[test]
fn what_a_sketch_has_taken_lies_on_the_turn_nearest_to_where_the_sketch_has_it() {
    let (edge, other) = (model(7), model(8));
    // The mantle goes around in 80; the line lies just within the end of the main turn.
    let (sketch, _) = on(Mantle::of(40.0 / PI), &[]);
    let (sketch, _) = sketch.edit(&[taking(projected_upright(&edge, 39.0))]).expect("solves");
    let narrower = Turns::Beside(Motion2::translation(Vec2::new(40.0, 0.0)));
    let turned =
        |source: &Name, x: f64| sketch.turned_sources(None, &projected_upright(source, x), &narrower, &Nowhere);
    assert_eq!(turned(&edge, 19.0), vec![], "it lies on the main turn still");
    assert_eq!(turned(&edge, -19.0), vec![(edge.clone(), 1)], "it passed the end");
    assert_eq!(turned(&other, -19.0), vec![], "the sketch has nothing of it");
    assert_eq!(
        sketch.turned_sources(None, &projected_upright(&edge, -19.0), &Turns::None, &Nowhere),
        vec![],
        "nothing goes around"
    );
    // Of a source that lies at two places now none says where it goes on.
    let mut twice = projected_upright(&edge, -19.0);
    twice.entities.push(twice.entities[0].clone());
    assert_eq!(sketch.turned_sources(None, &twice, &narrower, &Nowhere), vec![]);
    // An offset goes on where it is, which may be on another turn than the image, and a first one goes with the image.
    let offset = |x: f64| SketchEdit::AddDerivation {
        kind: DerivationKind::offset(1.0, OffsetSides::AwayFromAreas).expect("an offset"),
        sources: vec![Reference::restore(EntityKind::Edge, model(1))],
        construction: true,
        derived: projected_upright(&edge, x),
    };
    let (both, names) = sketch.edit(&[offset(-39.0)]).expect("solves");
    let (id, _) = both
        .derivations()
        .find(|(_, d)| d.name == names[0][0])
        .expect("the offset");
    let turned = |of| both.turned_sources(of, &projected_upright(&edge, 19.0), &narrower, &Nowhere);
    assert_eq!(turned(Some(id)), vec![(edge.clone(), -1)]);
    assert_eq!(turned(None), vec![]);
}

/// The edges of the model that Extrude 2 left with one name where each number of `boxes` begins a box of size 1 along
/// x, told from each other by their boxes.
fn alike(boxes: &[f64]) -> Vec<Name> {
    let at = |x: f64| Box3::new(Vec3::new(x, 0.0, 0.0), Vec3::new(x + 1.0, 1.0, 1.0));
    let nothing = vec![Evidence::Around(Vec::new()); boxes.len()];
    let group = Arc::new(SplitGroup::ranked(nothing, boxes.iter().map(|&x| at(x)).collect()));
    let cut = Name::numbered(None, Token::Extrude, 2);
    let link = |key: &Key| Link::new(LinkKind::Twin, cut.clone(), key.clone(), Some(group.clone()));
    group
        .keys()
        .iter()
        .map(|key| Name::linked(model(7), link(key)))
        .collect()
}

/// What a derivation yields of two lines upright at places along x, each named after its source.
fn two_upright(sources: [(&Name, f64); 2]) -> Derived {
    let [mut both, second] = sources.map(|(source, x)| projected_upright(source, x));
    let by = both.points.len();
    let ends = second.points.iter().enumerate();
    both.points.extend(ends.map(|(k, p)| DerivedPoint {
        key: DerivedKey::new(p.key.role, vec![model(20 + k as u32)]),
        ..p.clone()
    }));
    both.entities.extend(second.entities.iter().map(|e| DerivedEntity {
        geometry: e.geometry.map(|&p| p + by),
        ..e.clone()
    }));
    both
}

#[test]
fn of_what_was_one_edge_only_that_it_goes_on_in_lies_on_its_turn_and_does_so_when_the_sketch_is_opened_again() {
    let was = alike(&[0.0, 50.0]);
    let (sketch, _) = on(Mantle::of(40.0 / PI), &[]);
    let (sketch, _) = sketch
        .edit(&[taking(projected_upright(&was[0], 39.0))])
        .expect("solves");
    let turns = Turns::Beside(Motion2::translation(Vec2::new(80.0, 0.0)));
    // The first of the two is two now, both beyond the end of the main turn: by its name it goes on in the one, by
    // their names both are what it was.
    let now = alike(&[0.0, 2.0, 50.0]);
    let is_it = |now: &Name| was[0].relate(now, &Nowhere).relation == Relation::Same;
    assert!(is_it(&now[0]) && is_it(&now[1]));
    let laid = |x: f64| two_upright([(&now[0], x), (&now[1], -37.0)]);
    let turned = |sketch: &Sketch| sketch.turned_sources(None, &laid(-39.0), &turns, &Nowhere);
    assert_eq!(turned(&sketch), vec![(now[0].clone(), 1)]);
    let none = Derived::in_space(SketchSpace::Planar);
    let solved = sketch.with_derived(&[none, laid(41.0)], &Nowhere).expect("solves");
    let stored = sketch.refreshed(&solved, |had, now| {
        had.relate(now, &Nowhere).relation == Relation::Same && had.has_links_of(now)
    });
    assert_eq!(turned(&stored.expect("other evidence")), turned(&sketch));
}
