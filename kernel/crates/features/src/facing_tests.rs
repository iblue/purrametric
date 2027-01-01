//! Tests of the curves of a projection that face the source: Faces one behind the other on one side of the source, on
//! both sides of it and beside each other, a source that runs through a Face, closed sources, and orders that no
//! curve leads.

use pm_geometry::{ChainPiece, Curve, CurveChain, Frame, Line, Plane, Surface};
use pm_naming::{Name, Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec3};
use pm_operations::{BoundaryChain, ProjectedEnd, ProjectedPiece, Projection};
use pm_topology::FaceId;

use crate::facing::{ProjectedSource, facing};
use crate::prelude::*;
use crate::project_curve::image;
use crate::project_curve_tests::{curve_of, faces_where, prism, projected, source_spline};
use crate::surface_sketch_tests::cylinder;
use crate::tests::{block, circle, sketch_on};
use crate::{
    BasePlane, CurveFailure, FaceScope, Feature, FeatureError, Part, PlaneChoice, ProjectCurveFeature, ProjectionSense,
};

/// The depth of the middle of a prism ([`prism`]), at which the lines of the tests run along x.
const MIDDLE: f64 = -5.0;

/// The rectangle from x = 0 to 20 between the heights `low` and `high`, as the profile of a prism.
fn plate(low: f64, high: f64) -> [(f64, f64); 4] {
    [(0.0, low), (20.0, low), (20.0, high), (0.0, high)]
}

/// The Faces of `part` that lie across the vertical at one of `heights`, or at any height where none is given.
fn level(part: &Part, heights: &[f64]) -> FaceScope {
    faces_where(part, |surface| match surface {
        Surface::Plane(plane) => {
            let (origin, normal) = (plane.frame().origin(), plane.frame().z());
            normal.z.abs() > 1.0 - 1e-9
                && (heights.is_empty() || heights.iter().any(|height| (origin.z - height).abs() < 1e-9))
        }
        _ => false,
    })
}

/// The projection of the line at the height 0 from x = `from` to `to` through the middle of the prism of `profile`
/// onto its Faces that `faces` gives, along the vertical.
fn onto_prism(
    profile: &[(f64, f64)],
    (from, to): (f64, f64),
    faces: impl Fn(&Part) -> FaceScope,
    sense: ProjectionSense,
) -> Result<Vec<Vec3>, FeatureError> {
    let (mut part, lines) = prism(profile, &[(from, MIDDLE), (to, MIDDLE)]);
    let scope = faces(&part);
    projected(&mut part, lines, scope, sense).map(|at| places(&part, at))
}

/// The places of the points of the curve at `at`, in its direction.
fn places(part: &Part, at: usize) -> Vec<Vec3> {
    curve_of(part, at).2.into_iter().map(|(_, place)| place).collect()
}

/// Asserts that a curve has its points at the pairs (x, z) of `expected`, in the middle of the prism.
fn assert_runs(result: Result<Vec<Vec3>, FeatureError>, expected: &[(f64, f64)]) {
    let points = result.expect("a curve");
    assert_eq!(points.len(), expected.len(), "{points:?}");
    for (point, &(x, z)) in points.iter().zip(expected) {
        assert!(point.dist(Vec3::new(x, MIDDLE, z)) < 1e-9, "{points:?}");
    }
}

/// Asserts that a projection has `count` curves that face the source, the first loose end at `at`.
fn assert_several<T: std::fmt::Debug>(result: Result<T, FeatureError>, expected: usize, place: Vec3) {
    match result {
        Err(FeatureError::Curve(CurveFailure::ProjectionSeveral { faces, count, at })) => {
            assert_eq!((faces.len(), count), (expected, expected));
            assert!(at.dist(place) < 1e-6, "{at:?}");
        }
        other => panic!("{expected} curves, got {other:?}"),
    }
}

#[test]
fn the_near_side_of_a_slanted_body_is_the_curve_though_its_far_side_reaches_beyond() {
    // The far side lies 6 to the right of the near one; the line is longer than both. Ahead of the line and behind it.
    for up in [1.0, -1.0] {
        let profile = [(0.0, 3.0 * up), (20.0, 3.0 * up), (26.0, 9.0 * up), (6.0, 9.0 * up)];
        let run = onto_prism(&profile, (-5.0, 30.0), |part| level(part, &[]), ProjectionSense::Both);
        assert_runs(run, &[(0.0, 3.0 * up), (20.0, 3.0 * up)]);
    }
}

#[test]
fn a_line_between_two_faces_keeps_both_and_a_sense_takes_one() {
    let run = |sense| onto_prism(&plate(-4.0, 3.0), (2.0, 18.0), |_| FaceScope::Every, sense);
    // Both start at the start of the line, the lower one first.
    assert_several(run(ProjectionSense::Both), 2, Vec3::new(2.0, MIDDLE, -4.0));
    assert_runs(run(ProjectionSense::Along), &[(2.0, 3.0), (18.0, 3.0)]);
    assert_runs(run(ProjectionSense::Against), &[(2.0, -4.0), (18.0, -4.0)]);
}

#[test]
fn a_gap_on_the_way_leaves_two_curves_beside_each_other() {
    // A bridge on two feet at the height 3, open between them up to the height 6.
    let bridge = [
        (0.0, 3.0),
        (8.0, 3.0),
        (8.0, 6.0),
        (12.0, 6.0),
        (12.0, 3.0),
        (20.0, 3.0),
        (20.0, 9.0),
        (0.0, 9.0),
    ];
    let start = Vec3::new(2.0, MIDDLE, 3.0);
    let feet = onto_prism(&bridge, (2.0, 18.0), |part| level(part, &[3.0]), ProjectionSense::Both);
    assert_several(feet, 2, start);
    // The top lies behind either foot and falls out whole, also over the gap.
    let with_top = onto_prism(
        &bridge,
        (2.0, 18.0),
        |part| level(part, &[3.0, 9.0]),
        ProjectionSense::Both,
    );
    assert_several(with_top, 2, start);
    // With the Faces in the gap the near side is one curve, up the walls and over the gap.
    let every = onto_prism(&bridge, (2.0, 18.0), |_| FaceScope::Every, ProjectionSense::Both);
    assert_runs(
        every,
        &[
            (2.0, 3.0),
            (8.0, 3.0),
            (8.0, 6.0),
            (12.0, 6.0),
            (12.0, 3.0),
            (18.0, 3.0),
        ],
    );
}

#[test]
fn two_faces_that_only_meet_over_one_place_of_the_line_do_not_hide_each_other() {
    // A step at x = 10: the farther Face starts where the nearer one ends, and the wall between is not chosen.
    let step = [
        (0.0, 3.0),
        (10.0, 3.0),
        (10.0, 6.0),
        (20.0, 6.0),
        (20.0, 9.0),
        (0.0, 9.0),
    ];
    let run = onto_prism(
        &step,
        (2.0, 18.0),
        |part| level(part, &[3.0, 6.0]),
        ProjectionSense::Both,
    );
    assert_several(run, 2, Vec3::new(2.0, MIDDLE, 3.0));
}

#[test]
fn a_line_through_a_face_keeps_the_curves_on_both_sides_of_it() {
    // The lower Face rises through the line at x = 10, the upper one lies above the line.
    let wedge = [(0.0, -4.0), (20.0, 4.0), (20.0, 9.0), (0.0, 9.0)];
    let run = |sense| onto_prism(&wedge, (2.0, 18.0), |_| FaceScope::Every, sense);
    assert_several(run(ProjectionSense::Both), 2, Vec3::new(2.0, MIDDLE, -3.2));
    // Along the normal the lower one starts at the line, and the upper one lies behind it.
    assert_runs(run(ProjectionSense::Along), &[(10.0, 0.0), (18.0, 3.2)]);
}

#[test]
fn a_closed_source_beside_a_plate_is_a_closed_curve_on_its_near_side() {
    let run = |low, high| {
        let (mut part, _) = prism(&plate(low, high), &[(2.0, MIDDLE), (18.0, MIDDLE)]);
        let at = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(10.0, MIDDLE, 2.0));
        let state = part.state_after(at).expect("computed");
        let Feature::Sketch(sketch) = &part.features()[at] else {
            panic!("the sketch of the circle")
        };
        let circle = sketch
            .sketch()
            .entities()
            .map(|(_, entity)| entity.name.clone())
            .next()
            .expect("the circle");
        let source = vec![Reference::new(state, circle).expect("the circle exists")];
        projected(&mut part, source, FaceScope::Every, ProjectionSense::Both).map(|at| curve_of(&part, at))
    };
    let (report, _, points) = run(3.0, 8.0).expect("a curve");
    assert_eq!((report.pieces, report.closed), (1, true));
    assert!(
        points.iter().all(|(_, place)| (place.z - 3.0).abs() < 1e-9),
        "{points:?}"
    );
    // In the middle of the plate it lies between two closed curves; without a loose end the start of the first counts.
    assert_several(run(-2.0, 3.0), 2, Vec3::new(12.0, MIDDLE, -2.0));
}

#[test]
fn a_wave_that_dips_through_a_face_between_its_ends_runs_through_it() {
    let run = |points: &[(f64, f64)]| {
        let (mut part, _) = cylinder();
        let source = source_spline(&mut part, BasePlane::Front, points);
        let scope = level(&part, &[]);
        let name = part.new_feature_name(Token::ProjectCurve);
        let top = Some(PlaneChoice::Base(BasePlane::Top));
        let feature = ProjectCurveFeature::new(name, source, top, scope, ProjectionSense::Both);
        let at = part.insert(Feature::ProjectCurve(feature));
        match part.regenerate(at) {
            Ok(_) => Ok(places(&part, at)),
            Err(failure) => Err(failure.error),
        }
    };
    // Over the top, at the height 4, the bottom lies behind it.
    let above = run(&[(-2.0, 6.0), (-1.0, 5.0), (0.0, 6.0), (1.0, 5.0), (2.0, 6.0)]).expect("a curve");
    assert!(above[0].dist(Vec3::new(-2.0, 0.0, 4.0)) < 1e-6, "{above:?}");
    assert!(above[1].dist(Vec3::new(2.0, 0.0, 4.0)) < 1e-6, "{above:?}");
    // Between the two; the ends and the middle lie above the bottom, and the wave dips below it beside the middle.
    let through = run(&[(-2.0, 1.0), (-1.0, -1.0), (0.0, 1.0), (1.0, 1.0), (2.0, 1.0)]);
    assert_several(through, 2, Vec3::new(-2.0, 0.0, 0.0));
}

/// The closed source of the regular polygon of `sides` sides of length 10 in the plane of Top.
fn polygon(sides: usize) -> BoundaryChain {
    let corner = |k: usize| {
        let (sin, cos) = pm_numerics::sin_cos(std::f64::consts::TAU * (k % sides) as f64 / sides as f64);
        Vec3::new(10.0 * cos, 10.0 * sin, 0.0)
    };
    let pieces: Vec<ChainPiece> = (0..sides)
        .map(|k| {
            let (a, b) = (corner(k), corner(k + 1));
            let direction = (b - a).normalized().expect("a side has a length");
            ChainPiece::new(Curve::Line(Line::new(a, direction)), 0.0, a.dist(b), false)
        })
        .collect();
    BoundaryChain {
        chain: CurveChain::new(pieces, true),
        sources: (1..=sides)
            .map(|k| Name::numbered(None, Token::Line, u32::try_from(k).expect("a few sides")))
            .collect(),
        tolerances: vec![LINEAR_RESOLUTION; sides],
    }
}

/// The open curve over the sides `sides` of `source`, each with the heights over its start and its end.
fn over(source: &BoundaryChain, face: FaceId, sides: &[(usize, f64, f64)]) -> Projection {
    let end = |at: Vec3| ProjectedEnd {
        at,
        tol: LINEAR_RESOLUTION,
        bounds: Vec::new(),
        corner: None,
    };
    let pieces = sides
        .iter()
        .map(|&(k, from, to)| {
            let side = &source.chain.pieces()[k];
            let (a, b) = (side.start() + Vec3::Z * from, side.end() + Vec3::Z * to);
            let direction = (b - a).normalized().expect("a piece has a length");
            ProjectedPiece {
                curve: Curve::Line(Line::new(a, direction)),
                t0: 0.0,
                t1: a.dist(b),
                face,
                pcurve: None,
                source: k,
                ends: [end(a), end(b)],
            }
        })
        .collect();
    Projection { pieces, closed: false }
}

/// The places in `curves` of the curves that face `source` along the vertical.
fn left(source: &BoundaryChain, curves: &[Projection]) -> Vec<usize> {
    let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"));
    let (contour, images) = image(&plane, source).expect("no side runs along the vertical");
    let source = ProjectedSource {
        source,
        contour: &contour,
        images: &images,
        direction: Vec3::Z,
    };
    facing(curves.to_vec(), &source)
        .iter()
        .map(|left| curves.iter().position(|curve| curve == left).expect("one of them"))
        .collect()
}

/// A Face to put on the pieces of a test, which the choice does not look at.
fn any_face() -> FaceId {
    let part = block().part;
    let state = part.state_after(1).expect("computed");
    let (face, _) = state.world().faces().iter().next().expect("the block has Faces");
    face
}

#[test]
fn curves_that_are_nearer_in_turns_about_a_closed_source_do_not_hide_each_other() {
    let (source, face) = (polygon(4), any_face());
    // Over side 0 the first is nearer, over side 2 the second.
    let first = over(&source, face, &[(0, 2.0, 2.0), (1, 2.0, 4.0), (2, 4.0, 4.0)]);
    let second = over(&source, face, &[(2, 2.0, 2.0), (3, 2.0, 4.0), (0, 4.0, 4.0)]);
    assert_eq!(left(&source, &[first.clone(), second]), [0, 1]);
    // Without the common side where it is nearer the second one lies behind the first.
    let shorter = over(&source, face, &[(3, 2.0, 4.0), (0, 4.0, 4.0)]);
    assert_eq!(left(&source, &[first, shorter]), [0]);
}

#[test]
fn a_round_of_curves_each_behind_the_next_keeps_them_all() {
    let (source, face) = (polygon(3), any_face());
    let round: Vec<Projection> = (0..3)
        .map(|k| over(&source, face, &[(k, 6.0, 4.0), ((k + 1) % 3, 4.0, 2.0)]))
        .collect();
    assert_eq!(left(&source, &round), [0, 1, 2]);
    // Two of them alone have a first one.
    assert_eq!(left(&source, &round[..2]), [0]);
}

#[test]
fn one_curve_faces_the_source_wherever_it_lies() {
    let (source, face) = (polygon(4), any_face());
    let through = over(&source, face, &[(0, -3.0, 5.0)]);
    assert_eq!(left(&source, &[through]), [0]);
}
