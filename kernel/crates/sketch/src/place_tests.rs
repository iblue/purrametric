//! Tests of the places of the points of a Surface Sketch on its Faces and of their carrying to new Faces.

use std::f64::consts::{PI, TAU};
use std::sync::Arc;

use pm_geometric_algorithms::Turns;
use pm_geometry::Frame;
use pm_numerics::{Motion2, Vec2, Vec3};

use crate::derivation::Derived;
use crate::edit::SketchEdit;
use crate::id::SketchPointId;
use crate::place::{FacesLaidFlat, KeptTurns, PointPlace};
use crate::sketch::{Sketch, SketchSpace};
use crate::test_support::{Mantle, sketch_name};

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
            size_of::<crate::place::SurfacePlace>(),
            size_of::<PointPlace>(),
            size_of::<Option<crate::place::FacesMemory>>(),
            size_of::<Sketch>()
        ),
        (64, 72, 80, 24, 864)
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
