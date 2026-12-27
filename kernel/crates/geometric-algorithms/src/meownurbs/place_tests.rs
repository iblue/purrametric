//! Tests that a fill does not depend on where its part lies.

use pm_geometry::{CurveEval, SurfaceEval};
use pm_numerics::Transform;

use super::closed_tests::{STEP, rounded};
use super::spanned_tests::segment;
use super::tests::{ring_of_circles, strip_between_planes, tube_rim};
use super::*;

/// Where the parts are moved to.
const AWAY: Vec3 = Vec3::new(1000.0, -500.0, 200.0);

/// The boundary moved by `by`.
fn moved(src: &MeowSource, by: Vec3) -> MeowSource {
    let by = Transform::from_translation(by);
    let mut src = src.clone();
    for edge in &mut src.edges {
        edge.curve = edge.curve.transformed(&by);
        if let MeowEdgeKind::Chosen { beside: Some(beside) } | MeowEdgeKind::Rim { beside: Some(beside) } =
            &mut edge.kind
        {
            beside.surface = beside.surface.transformed(&by);
        }
    }
    src
}

/// Asserts that the fill of the boundary moved away has the net of the fill of the boundary, moved with it. `fill` is
/// told how far the boundary was moved.
fn assert_moves_along(
    name: &str,
    (src, loops): (MeowSource, Vec<Vec<FillEdge>>),
    fill: impl Fn(&MeowSource, &[Vec<FillEdge>], Vec3) -> Result<MeowFill, MeowFailure>,
) {
    let here = fill(&src, &loops, Vec3::ZERO).expect(name).surface;
    let there = fill(&moved(&src, AWAY), &loops, AWAY).expect(name).surface;
    assert_eq!(here.points().len(), there.points().len(), "{name}");
    let off = here
        .points()
        .iter()
        .zip(there.points())
        .map(|(p, q)| (*p + AWAY).dist3(*q))
        .fold(0.0, f64::max);
    assert!(off < LINEAR_RESOLUTION, "{name}: {off:e}");
}

fn one((src, chain): (MeowSource, Vec<FillEdge>)) -> (MeowSource, Vec<Vec<FillEdge>>) {
    (src, vec![chain])
}

#[test]
fn a_fill_moves_along_with_its_boundary() {
    let fill = |src: &MeowSource, loops: &[Vec<FillEdge>], _: Vec3| meow_fill(src, loops, &Guides::NONE);
    assert_moves_along("over a plane", one(rounded(0.0)), fill);
    assert_moves_along("over a plane, with a step", one(rounded(STEP)), fill);
    assert_moves_along("over a plane, held in slope", one(tube_rim(10.0)), fill);
    for held in [Continuity::G0, Continuity::G1, Continuity::G2, Continuity::G3] {
        let strip = strip_between_planes(50.0, held, None);
        assert_moves_along(&format!("over a rectangle, {held:?}"), one(strip), fill);
    }
    assert_moves_along("round a band", ring_of_circles(10.0, 6.0, 25.0), fill);
}

#[test]
fn a_fill_moves_along_with_its_guides() {
    let half = 5.0;
    let guide = segment(Vec3::new(-half, 0.0, 2.0), Vec3::new(half, 0.0, 2.0));
    let corners = [(-half, -half), (half, -half), (half, half), (-half, half)].map(|(x, y)| Vec3::new(x, y, 0.0));
    let square = super::spanned_tests::in_position(
        (0..4)
            .map(|k| (segment(corners[k], corners[(k + 1) % 4]), true))
            .collect(),
    );
    assert_moves_along("drawn toward a guide", one(square), |src, loops, by| {
        let curves = [GuideCurve {
            curve: guide.curve.transformed(&Transform::from_translation(by)),
            t0: guide.t0,
            t1: guide.t1,
        }];
        meow_fill(
            src,
            loops,
            &Guides {
                curves: &curves,
                strength: 0.5,
            },
        )
    });
}

#[test]
fn a_thin_plate_moves_along_with_its_boundary() {
    let fill = |src: &MeowSource, loops: &[Vec<FillEdge>], _: Vec3| thin_plate_fill(src, loops);
    assert_moves_along("over a plane", one(rounded(0.0)), fill);
    assert_moves_along(
        "over a plane, held in slope",
        one(strip_between_planes(50.0, Continuity::G1, None)),
        fill,
    );
    assert_moves_along("a dome", one(tube_rim(10.0)), fill);
    assert_moves_along("round a band", ring_of_circles(10.0, 6.0, 25.0), fill);
}
