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

/// The radii of the sweeps of the rounds on the spindle, from one step up to the largest in steps.
fn spindle_radii() -> Vec<f64> {
    let steps = (SPINDLE_LARGEST / SPINDLE_STEP).round() as usize;
    (1..=steps).map(|k| k as f64 * SPINDLE_STEP).collect()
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
    assert!(
        matches!(&points[0].outcome, TestOutcome::FeatureFailed { name, .. } if name == "Fillet 4"),
        "{:?}",
        points[0].outcome
    );
    assert!(points[0].failures.is_empty(), "{:?}", points[0].failures);
    assert_eq!(points[0].bodies.len(), 1, "the body before the fillet");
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
