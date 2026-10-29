//! Sweeps of a parameter of part tests of the repository: the feature builds a valid body over the whole range of the
//! parameter that the geometry allows, and its result follows the parameter.

use pm_protocol::testing::TestOutcome;
use pm_testing::{PartTest, SweepPoint, TestRunner, Timing, repository_parts};

/// The radii of the sweep of the rounds at the foot of the D-shaped boss on the rounded block: from a quarter of the
/// radius of the bug report up to just below the height of the boss, 10, the largest radius a round of its foot can
/// have without running over its top edge.
const FOOT_RADII: [f64; 13] = [0.4, 0.75, 1.0, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.5];

/// The step of the radii of the sweeps of the rounds on the spindle of two spheres: half a millimetre, fine enough to
/// see a decision that tips between neighbouring radii, as the rounds of the bug reports did between whole ones.
const SPINDLE_STEP: f64 = 0.5;

/// The largest radius of the sweeps of the rounds on the spindle: well beyond that of the bug report, 15, up to the
/// largest radius the reporter swept, 22.
const SPINDLE_LARGEST: f64 = 22.0;

/// The radii `k · step` for k = 1 ..= `steps`.
fn radii(step: f64, steps: u32) -> Vec<f64> {
    (1..=steps).map(|k| f64::from(k) * step).collect()
}

/// The radii of the sweeps of the rounds on the spindle, from one step up to the largest in steps.
fn spindle_radii() -> Vec<f64> {
    radii(SPINDLE_STEP, (SPINDLE_LARGEST / SPINDLE_STEP).round() as u32)
}

/// The test of the repository named `name`.
fn part_test(name: &str) -> PartTest {
    PartTest::discover(&repository_parts())
        .expect("the tests of the repository can be read")
        .into_iter()
        .find(|t| t.name == name)
        .expect("the test exists")
}

/// How the volume of the body follows the radius of a round.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Volume {
    /// A concave round adds material: the volume rises strictly with the radius.
    Rises,
    /// A convex round takes material away: the volume falls strictly with the radius.
    Falls,
}

/// Checks a sweep of a round: every point built one valid body, and its volume follows the radius as `volume` says.
fn assert_builds_following(points: &[SweepPoint], volume: Volume) {
    let mut last: Option<f64> = None;
    for p in points {
        assert_eq!(p.outcome, TestOutcome::Built, "r = {}", p.radius);
        assert!(p.failures.is_empty(), "r = {}: {:?}", p.radius, p.failures);
        assert_eq!(p.bodies.len(), 1, "r = {}", p.radius);
        let now = p.bodies[0].volume;
        if let Some(before) = last {
            let follows = match volume {
                Volume::Rises => now > before,
                Volume::Falls => now < before,
            };
            assert!(
                follows,
                "r = {}: the volume {now} does not follow {before} ({volume:?})",
                p.radius
            );
        }
        last = Some(now);
    }
}

/// Asserts that the fillet `fillet` fails cleanly at every point of `points`: a failure of the feature, not a bug, with
/// the valid body before it.
fn assert_fails_cleanly(points: &[SweepPoint], fillet: &str) {
    for p in points {
        assert!(
            matches!(&p.outcome, TestOutcome::FeatureFailed { name, .. } if name == fillet),
            "r = {}: {:?}",
            p.radius,
            p.outcome
        );
        assert!(p.failures.is_empty(), "r = {}: {:?}", p.radius, p.failures);
        assert_eq!(p.bodies.len(), 1, "r = {}: the body before the fillet", p.radius);
    }
}

/// The test of bug report 2026-10-28-151118.
const FOOT_TEST: &str = "fillet/rounds-of-the-foot-of-a-d-shaped-boss-on-a-rounded-block";

#[test]
fn the_rounds_of_the_foot_of_a_d_shaped_boss_build_up_to_the_height_of_the_boss() {
    let points = TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_fillet(&part_test(FOOT_TEST), "Fillet 4", &FOOT_RADII)
        .expect("the part has the fillet");
    assert_builds_following(&points, Volume::Rises);
}

#[test]
fn a_sweep_reports_a_radius_at_which_the_fillet_fails_with_the_body_before_it() {
    // A round of the foot higher than the boss runs over its top edge, which needs a cliff edge.
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let points = runner
        .sweep_fillet(&part_test(FOOT_TEST), "Fillet 4", &[12.0])
        .expect("the part has the fillet");
    assert_fails_cleanly(&points, "Fillet 4");
}

#[test]
fn a_sweep_of_a_fillet_the_part_does_not_have_is_refused() {
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    assert!(runner.sweep_fillet(&part_test(FOOT_TEST), "Fillet 9", &[1.0]).is_err());
    assert!(
        runner.sweep_fillet(&part_test(FOOT_TEST), "Extrude 1", &[1.0]).is_err(),
        "a feature of another kind"
    );
}

#[test]
fn the_round_of_the_edge_of_an_arc_prism_on_the_smaller_sphere_of_a_spindle_builds_for_every_radius() {
    // Bug report 2026-10-29-225916: it failed or aborted at 9 of the 22 whole radii, at 22 by reaches beyond both ends
    // of its closed curve that ran past each other.
    let points = TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_fillet(
            &part_test("fillet/spindle/round-of-the-edge-of-an-arc-prism-on-the-smaller-sphere"),
            "Fillet 2",
            &spindle_radii(),
        )
        .expect("the part has the fillet");
    assert_builds_following(&points, Volume::Falls);
}

#[test]
fn the_round_of_the_edge_of_an_arc_prism_on_the_larger_sphere_of_a_spindle_builds_for_every_radius() {
    // Bug report 2026-10-29-225916: it failed or aborted at 13 of the 22 whole radii.
    let points = TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_fillet(
            &part_test("fillet/spindle/round-of-the-edge-of-an-arc-prism-on-the-larger-sphere"),
            "Fillet 2",
            &spindle_radii(),
        )
        .expect("the part has the fillet");
    assert_builds_following(&points, Volume::Falls);
}

#[test]
fn the_round_of_the_edge_of_a_revolved_arc_on_the_larger_sphere_of_a_spindle_builds_for_every_radius() {
    // Bug report 2026-10-29-230347: it failed or aborted at 10 of the first 15 whole radii.
    let points = TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_fillet(
            &part_test("fillet/spindle/round-of-the-edge-of-a-revolved-arc-on-the-larger-sphere"),
            "Fillet 6",
            &spindle_radii(),
        )
        .expect("the part has the fillet");
    assert_builds_following(&points, Volume::Falls);
}

#[test]
fn the_round_of_the_circle_where_the_spheres_of_a_spindle_meet_builds_for_every_radius() {
    // Bug report 2026-10-29-222218: the full check aborted at every radius.
    let points = TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_fillet(
            &part_test("fillet/spindle/round-of-the-circle-where-the-spheres-meet"),
            "Fillet 1",
            &spindle_radii(),
        )
        .expect("the part has the fillet");
    assert_builds_following(&points, Volume::Rises);
}

/// The test of bug report 2026-10-29-191415: the base edge and the crossing edge of two crossed revolved circular
/// segments rounded together.
const CROSSED_TEST: &str = "bugs/crossed-revolved-arc-segments-intersected-base-and-crossing-edges-r8";

/// The fillet of [`CROSSED_TEST`].
const CROSSED_FILLET: &str = "Fillet 17";

/// The step of the sweep of the crossed rounds, in mm: the step the reporter asked for, at which the rounds built at
/// some radii and failed at their neighbours.
const CROSSED_STEP: f64 = 0.1;

/// The number of steps of the sweep of the crossed rounds: up to 26.2, the largest radius before the rounds fail
/// beyond the geometry they fit in (see [`CROSSED_BEYOND`]).
const CROSSED_STEPS: u32 = 262;

/// The radius from which the round of the crossing edge has consumed the rest of the arc face between both rounds:
/// one face less.
const CROSSED_CONSUMED: f64 = 23.9;

/// The faces of the body with both rounds while the arc face between them is left, and once they consumed it.
const CROSSED_FACES: (u32, u32) = (7, 6);

/// Radii beyond the sweep, where the rounds no longer fit the body (an intersection that fails from 26.3, no cap from
/// 28, a surface that cannot grow far enough from 28.3): the fillet fails cleanly there, never as a bug.
const CROSSED_BEYOND: [f64; 5] = [26.5, 27.5, 28.0, 29.0, 30.0];

/// The test of bug report 2026-10-29-220400: the same body with the three edges at its corner rounded together.
const CORNER_TEST: &str = "bugs/crossed-revolved-arc-segments-intersected-three-edges-at-a-corner-r16";

/// The fillet of [`CORNER_TEST`].
const CORNER_FILLET: &str = "Fillet 20";

/// The step of the sweep of the three rounds at the corner, in mm: coarser than that of [`CROSSED_STEP`], since a
/// point takes up to 1.7 s in the release build there, and fine enough to show a radius that fails between built ones.
const CORNER_STEP: f64 = 0.5;

/// The number of steps of the sweep of the three rounds at the corner: up to 15, the largest radius at which they
/// build; from 15.5 on the fillet fails (Operation.Blend.NotManifold), which the bug test at r = 16 keeps.
const CORNER_STEPS: u32 = 30;

/// The faces of the body with the three rounds: its five, the three rounds and the corner face where they meet.
const CORNER_FACES: u32 = 8;

/// The radius of bug report 2026-10-29-220400, at which the fillet aborted as a bug.
const CORNER_REPORTED: f64 = 16.0;

/// Asserts that every point of `points` that built a body has `faces(radius)` faces.
fn assert_faces(points: &[SweepPoint], faces: impl Fn(f64) -> u32) {
    for p in points {
        for body in &p.bodies {
            assert_eq!(body.faces, faces(p.radius), "r = {}", p.radius);
        }
    }
}

#[test]
fn the_rounds_of_two_crossed_edges_build_at_every_tenth_of_a_millimetre_up_to_where_they_fit() {
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let test = part_test(CROSSED_TEST);
    let points = runner
        .sweep_fillet(&test, CROSSED_FILLET, &radii(CROSSED_STEP, CROSSED_STEPS))
        .expect("the part has the fillet");
    let (kept, consumed) = CROSSED_FACES;
    assert_builds_following(&points, Volume::Falls);
    // Half a step below the radius, so that the rounding of k · step does not decide.
    assert_faces(&points, |r| {
        if r < CROSSED_CONSUMED - CROSSED_STEP / 2.0 {
            kept
        } else {
            consumed
        }
    });
    let beyond = runner
        .sweep_fillet(&test, CROSSED_FILLET, &CROSSED_BEYOND)
        .expect("the part has the fillet");
    assert_fails_cleanly(&beyond, CROSSED_FILLET);
}

#[test]
fn the_rounds_of_three_edges_at_a_corner_of_the_crossed_segments_build_up_to_fifteen() {
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let test = part_test(CORNER_TEST);
    let points = runner
        .sweep_fillet(&test, CORNER_FILLET, &radii(CORNER_STEP, CORNER_STEPS))
        .expect("the part has the fillet");
    assert_builds_following(&points, Volume::Falls);
    assert_faces(&points, |_| CORNER_FACES);
    // At the radius of the bug report the fillet fails, but no longer as a bug.
    let reported = runner
        .sweep_fillet(&test, CORNER_FILLET, &[CORNER_REPORTED])
        .expect("the part has the fillet");
    assert_fails_cleanly(&reported, CORNER_FILLET);
}
