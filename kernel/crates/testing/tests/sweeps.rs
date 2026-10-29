//! Sweeps of a parameter of part tests of the repository: the feature builds a valid body over the whole range of the
//! parameter that the geometry allows, and its result follows the parameter.

use pm_protocol::testing::TestOutcome;
use pm_testing::{PartTest, TestRunner, Timing, repository_parts};

/// The radii of the sweep of the rounds at the foot of the D-shaped boss on the rounded block: from a quarter of the
/// radius of the bug report up to just below the height of the boss, 10, the largest radius a round of its foot can
/// have without running over its top edge.
const FOOT_RADII: [f64; 13] = [0.4, 0.75, 1.0, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.5];

/// The test of the repository named `name`.
fn part_test(name: &str) -> PartTest {
    PartTest::discover(&repository_parts())
        .expect("the tests of the repository can be read")
        .into_iter()
        .find(|t| t.name == name)
        .expect("the test exists")
}

/// The test of bug report 2026-10-28-151118.
const FOOT_TEST: &str = "fillet/rounds-of-the-foot-of-a-d-shaped-boss-on-a-rounded-block";

#[test]
fn the_rounds_of_the_foot_of_a_d_shaped_boss_build_up_to_the_height_of_the_boss() {
    // Concave rounds add material: the volume rises strictly with the radius.
    let points = TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_fillet(&part_test(FOOT_TEST), "Fillet 4", &FOOT_RADII)
        .expect("the part has the fillet");
    let mut last = 0.0;
    for p in &points {
        assert_eq!(p.outcome, TestOutcome::Built, "r = {}", p.radius);
        assert!(p.failures.is_empty(), "r = {}: {:?}", p.radius, p.failures);
        assert_eq!(p.bodies.len(), 1, "r = {}", p.radius);
        let volume = p.bodies[0].volume;
        assert!(
            volume > last,
            "r = {}: the volume {volume} does not rise from {last}",
            p.radius
        );
        last = volume;
    }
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
