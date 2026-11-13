//! Tests of the check of the data of intersection curves against their surfaces.

use std::f64::consts::TAU;
use std::sync::Arc;

use pm_geometry::{Coefficients, Frame, Line2, Plane, hermite_points};
use pm_numerics::{LINEAR_RESOLUTION, Vec2, Vec3, sin_cos};
use pm_topology::LaneRef;

use super::*;
use crate::{IntersectionTest, PartTest, TestRunner, Timing, repository_parts};

/// The plane z = 0 with u along x and v along y.
fn plane() -> Surface {
    Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame")))
}

/// The data of a straight branch on the plane z = 0 over [0, 3] in three pieces, lifted by `lift` along z: the
/// curve in space and its curve in the parameter plane on one knot vector.
fn straight_data(lift: f64) -> (Surface, NurbsCurve, NurbsCurve2) {
    let at = |t: f64| [Vec3::new(t, 0.5 * t, lift), Vec3::new(1.0, 0.5, 0.0), Vec3::ZERO];
    let flat = |t: f64| [Vec2::new(t, 0.5 * t), Vec2::new(1.0, 0.5), Vec2::ZERO];
    let breaks = [0.0, 1.0, 2.0, 3.0];
    let space: Vec<Coefficients<Vec3>> = breaks
        .windows(2)
        .map(|w| hermite_points(1.0, at(w[0]), at(w[1])))
        .collect();
    let flat: Vec<Coefficients<Vec2>> = breaks
        .windows(2)
        .map(|w| hermite_points(1.0, flat(w[0]), flat(w[1])))
        .collect();
    let curve = NurbsCurve::from_c2_quintics(&breaks, &space, None).expect("regular");
    let pcurve = NurbsCurve2::from_c2_quintics(&breaks, &flat, None)
        .expect("regular")
        .on_knots(curve.knots());
    (plane(), curve, pcurve)
}

/// The radius of the closed branch of [`closed_data`].
const LOOP_RADIUS: f64 = 2.0;

/// The pieces of the closed branch of [`closed_data`].
const LOOP_PIECES: usize = 4;

/// The data of a closed branch on the plane z = 0: the circle of radius [`LOOP_RADIUS`] about the origin by its arc
/// length, in [`LOOP_PIECES`] pieces, periodic over its length; with that period.
fn closed_data() -> (NurbsCurve, NurbsCurve2, f64) {
    let period = TAU * LOOP_RADIUS;
    let r = LOOP_RADIUS;
    let at = |t: f64| {
        let (s, c) = sin_cos(t / r);
        [
            Vec3::new(r * c, r * s, 0.0),
            Vec3::new(-s, c, 0.0),
            Vec3::new(-c / r, -s / r, 0.0),
        ]
    };
    let flat = |t: f64| at(t).map(|p| Vec2::new(p.x, p.y));
    let breaks: Vec<f64> = (0..=LOOP_PIECES)
        .map(|k| period * k as f64 / LOOP_PIECES as f64)
        .collect();
    let h = period / LOOP_PIECES as f64;
    let space: Vec<Coefficients<Vec3>> = breaks
        .windows(2)
        .map(|w| hermite_points(h, at(w[0]), at(w[1])))
        .collect();
    let flat: Vec<Coefficients<Vec2>> = breaks
        .windows(2)
        .map(|w| hermite_points(h, flat(w[0]), flat(w[1])))
        .collect();
    let curve = NurbsCurve::from_c2_quintics(&breaks, &space, Some(Vec3::ZERO)).expect("regular");
    let pcurve = NurbsCurve2::from_c2_quintics(&breaks, &flat, Some(Vec2::ZERO))
        .expect("regular")
        .on_knots(curve.knots());
    (curve, pcurve, period)
}

#[test]
fn data_on_their_surface_are_proven_and_kept_by_their_measurement() {
    let (plane, curve, pcurve) = straight_data(0.0);
    let mut c = Certification::default();
    c.add_curve("line", (&curve, &pcurve), &plane, (0.0, 3.0), LINEAR_RESOLUTION);
    assert_eq!(c.intervals(), 3, "{}", c.text());
    assert_eq!(c.exact, 3, "a plane is its own patch: {}", c.text());
    assert!(c.violations.is_empty() && c.above_tolerance == 0, "{}", c.text());
    assert!(c.largest_excess <= MEASUREMENT_ULPS, "{}", c.text());
    assert_eq!(c.verdict(), CertificationVerdict::Certified);
}

#[test]
fn only_the_intervals_that_meet_the_range_count() {
    let (plane, curve, pcurve) = straight_data(0.0);
    let mut c = Certification::default();
    c.add_curve("line", (&curve, &pcurve), &plane, (1.0, 2.0), LINEAR_RESOLUTION);
    assert_eq!(
        c.intervals(),
        1,
        "the middle interval; its neighbours only touch the range: {}",
        c.text()
    );
    let mut c = Certification::default();
    c.add_curve("line", (&curve, &pcurve), &plane, (0.5, 1.5), LINEAR_RESOLUTION);
    assert_eq!(c.intervals(), 2, "{}", c.text());
}

#[test]
fn a_range_across_the_seam_of_closed_data_counts_the_intervals_of_both_periods() {
    let (curve, pcurve, period) = closed_data();
    // From the middle of the loop once across its seam to a quarter beyond: the last two intervals and the first one
    // a period on.
    let mut c = Certification::default();
    let range = (period / 2.0, 1.25 * period);
    c.add_curve("loop", (&curve, &pcurve), &plane(), range, LINEAR_RESOLUTION);
    assert_eq!(c.intervals(), 3, "{}", c.text());
    // The same part a period earlier.
    let mut earlier = Certification::default();
    let range = (-period / 2.0, 0.25 * period);
    earlier.add_curve("loop", (&curve, &pcurve), &plane(), range, LINEAR_RESOLUTION);
    assert_eq!(earlier.intervals(), 3, "{}", earlier.text());
    assert!(c.violations.is_empty() && earlier.violations.is_empty());
}

#[test]
fn a_proof_above_the_tolerance_is_reported_with_its_share() {
    // Lifted by 10⁻³ mm the deviation is the lift everywhere, a hundred times the linear resolution.
    let (plane, curve, pcurve) = straight_data(1e-3);
    let mut c = Certification::default();
    c.add_curve("lifted line", (&curve, &pcurve), &plane, (0.0, 3.0), LINEAR_RESOLUTION);
    assert_eq!(c.above_tolerance, 3, "{}", c.text());
    assert!((c.largest_share - 100.0).abs() < 1e-6, "{}", c.text());
    assert!(c.violations.is_empty(), "the proof holds the lift: {:?}", c.violations);
}

/// The speed in the parameter plane of the data of [`standing_data`]: three pieces of it stay within the parameter
/// resolution at 0.5, some 1.5·10⁻¹².
const STANDSTILL_SPEED: f64 = 1e-14;

/// Data whose curve in space runs along the straight branch of [`straight_data`] while its curve in the parameter
/// plane of the plane stands all but still at (0.5, 0.5): no data of a branch, the pieces a point in the plane.
fn standing_data() -> (NurbsCurve, NurbsCurve2) {
    let (_, curve, _) = straight_data(0.0);
    let flat = |t: f64| {
        [
            Vec2::new(0.5 + STANDSTILL_SPEED * t, 0.5),
            Vec2::new(STANDSTILL_SPEED, 0.0),
            Vec2::ZERO,
        ]
    };
    let breaks = [0.0, 1.0, 2.0, 3.0];
    let flat: Vec<Coefficients<Vec2>> = breaks
        .windows(2)
        .map(|w| hermite_points(1.0, flat(w[0]), flat(w[1])))
        .collect();
    let pcurve = NurbsCurve2::from_c2_quintics(&breaks, &flat, None)
        .expect("regular")
        .on_knots(curve.knots());
    (curve, pcurve)
}

#[test]
fn a_piece_that_stays_a_point_in_the_parameter_plane_is_counted_without_a_proof() {
    // The precondition of the proof is that the piece moves on its surface; the check establishes it and counts the
    // pieces that do not, instead of asking for their proof.
    let (curve, pcurve) = standing_data();
    let mut c = Certification::default();
    c.add_curve("standing", (&curve, &pcurve), &plane(), (0.0, 3.0), LINEAR_RESOLUTION);
    assert_eq!((c.point, c.intervals(), c.proven()), (3, 3, 0), "{}", c.text());
    assert_eq!(c.verdict(), CertificationVerdict::Unproven);
    assert!(c.text().ends_with("tolerance)") && c.text().contains("3 a point in the parameter plane"));
}

#[test]
fn the_largest_measured_deviation_is_reported_with_its_share_and_merges() {
    // Lifted by 10⁻³ mm the measured deviation is the lift everywhere, a hundred times the linear resolution; on the
    // plane itself it is the rounding.
    let (plane, curve, pcurve) = straight_data(1e-3);
    let mut lifted = Certification::default();
    lifted.add_curve("lifted line", (&curve, &pcurve), &plane, (0.0, 3.0), LINEAR_RESOLUTION);
    assert!((lifted.largest_measured - 1e-3).abs() < 1e-12, "{}", lifted.text());
    assert!(
        (lifted.largest_measured_share - 100.0).abs() < 1e-6,
        "{}",
        lifted.text()
    );
    let (plane, curve, pcurve) = straight_data(0.0);
    let mut on = Certification::default();
    on.add_curve("line", (&curve, &pcurve), &plane, (0.0, 3.0), LINEAR_RESOLUTION);
    assert!(on.largest_measured_share < 1e-6, "{}", on.text());
    on.merge(lifted.clone());
    assert_eq!(
        (on.largest_measured, on.largest_measured_share),
        (lifted.largest_measured, lifted.largest_measured_share)
    );
}

#[test]
fn a_side_without_data_is_counted_with_its_reason_and_counts_merge() {
    let (plane, curve, _) = straight_data(0.0);
    // Other knots: the curve in the parameter plane as one piece over [0, 3].
    let line: Coefficients<Vec2> = std::array::from_fn(|k| Vec2::new(0.6 * k as f64, 0.3 * k as f64));
    let other = NurbsCurve2::from_c2_quintics(&[0.0, 3.0], &[line], None).expect("regular");
    let mut c = Certification::default();
    c.add_curve("other knots", (&curve, &other), &plane, (0.0, 3.0), LINEAR_RESOLUTION);
    assert_eq!(c.intervals(), 0, "{}", c.text());
    assert_eq!(
        c.sides_without_data(),
        1,
        "counted once, not per interval: {}",
        c.text()
    );
    assert_eq!(
        c.without_data.get("the curve in the parameter plane has other knots"),
        Some(&1),
        "{:?}",
        c.without_data
    );
    // A line in the parameter plane, no NURBS.
    let flat = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.5)));
    c.add_side("a line", (&curve, &flat), &plane, (0.0, 3.0), LINEAR_RESOLUTION);
    assert_eq!(
        c.without_data.get("the curve in the parameter plane is a line"),
        Some(&1)
    );
    assert_eq!(c.verdict(), CertificationVerdict::NoData);
    let (plane, curve, pcurve) = straight_data(1e-3);
    let mut lifted = Certification::default();
    lifted.add_side(
        "lifted line",
        (&curve, &PCurve::Nurbs2(Arc::new(pcurve))),
        &plane,
        (0.0, 3.0),
        LINEAR_RESOLUTION,
    );
    c.merge(lifted.clone());
    c.merge(lifted);
    assert_eq!((c.intervals(), c.above_tolerance), (6, 6), "{}", c.text());
    assert_eq!(c.sides_without_data(), 2);
    assert!(c.text().starts_with("6 intervals: 6 exact"), "{}", c.text());
    assert!(c.text().contains("2 sides without data"), "{}", c.text());
}

#[test]
fn every_reason_without_a_proof_has_its_counter() {
    let mut c = Certification::default();
    let reasons = [
        (NoProof::BeyondDomain, 1),
        (NoProof::NoBound, 2),
        (NoProof::Joint, 3),
        (NoProof::Point, 4),
    ];
    for (reason, times) in reasons {
        for _ in 0..times {
            *c.unproven(reason) += 1;
        }
    }
    assert_eq!((c.beyond_domain, c.no_bound, c.joint, c.point), (1, 2, 3, 4));
    assert_eq!((c.intervals(), c.proven()), (10, 0));
    assert_eq!(c.verdict(), CertificationVerdict::Unproven);
}

#[test]
fn a_measurement_above_its_bound_violates_it_only_beyond_the_rounding() {
    // At a size of 10 mm a unit in the last place is 10 · ε.
    let (bound, size) = (1e-6, 10.0);
    let unit = size * f64::EPSILON;
    let (excess, violates) = judged(bound + (MEASUREMENT_ULPS - 2.0) * unit, bound, size);
    assert!(!violates && excess < MEASUREMENT_ULPS, "{excess}");
    let (excess, violates) = judged(bound + (MEASUREMENT_ULPS + 2.0) * unit, bound, size);
    assert!(violates && excess > MEASUREMENT_ULPS, "{excess}");
    let (excess, violates) = judged(0.5 * bound, bound, size);
    assert!(!violates && excess < 0.0, "{excess}");
    // Near the origin the spacing is that of the floor of the sizes, not of the point.
    let floor = MEASUREMENT_SIZE_FLOOR * f64::EPSILON;
    assert!(!judged(bound + (MEASUREMENT_ULPS - 2.0) * floor, bound, 1e-3).1);
    assert!(judged(bound + (MEASUREMENT_ULPS + 2.0) * floor, bound, 1e-3).1);
}

#[test]
fn a_violation_fails_the_test_and_names_the_interval() {
    let mut c = Certification::default();
    c.violations.push("edge on face, interval [0, 1]".to_string());
    c.failed_intersections = 1;
    assert_eq!(
        c.verdict(),
        CertificationVerdict::Failed,
        "a violation goes before everything else"
    );
    assert_eq!(
        Certification::of_failed_intersection().verdict(),
        CertificationVerdict::IntersectionFails
    );
    assert!(
        Certification::of_failed_intersection()
            .text()
            .contains("; 1 intersections fail; without proof 0 a point")
    );
    assert_eq!(Certification::default().verdict(), CertificationVerdict::NoData);
}

#[test]
#[should_panic(expected = "tolerance of a data curve is positive")]
fn a_tolerance_of_zero_is_a_bug() {
    let (plane, curve, pcurve) = straight_data(0.0);
    Certification::default().add_curve("line", (&curve, &pcurve), &plane, (0.0, 3.0), 0.0);
}

/// The part test of the repository named `name`.
fn part_test(name: &str) -> PartTest {
    PartTest::discover(&repository_parts())
        .expect("the tests of the repository can be read")
        .into_iter()
        .find(|t| t.name == name)
        .unwrap_or_else(|| panic!("the repository has the part test {name}"))
}

#[test]
fn the_edges_of_a_part_are_certified_on_both_lanes_also_against_their_direction() {
    let test = part_test("bugs/a-region-of-a-chamfered-cylinder-inside-at-one-seam-and-outside-at-another");
    let part = TestRunner::new(repository_parts(), Timing::Reported)
        .regenerated(&test)
        .expect("the part regenerates");
    let state = part.current();
    let c = Certification::of_state(state);
    assert!(c.proven() > 0 && c.violations.is_empty(), "{}", c.text());
    // Every edge whose curve is data, per lane alone: the lanes of one edge meet the same intervals, also the one that
    // runs against the edge.
    let world = state.world();
    let mut against = 0;
    let mut sum = Certification::default();
    for &b in state.bodies() {
        for edge in world.body(b).edges() {
            let Curve::Nurbs(curve) = edge.curve() else {
                continue;
            };
            if curve.c2_quintic_layout().is_err() {
                continue;
            }
            let per_lane: Vec<(Certification, LaneRef<'_>)> = edge
                .lanes()
                .map(|lane| {
                    let mut one = Certification::default();
                    one.add_lane(edge, lane);
                    (one, lane)
                })
                .collect();
            for (one, lane) in &per_lane {
                assert_eq!(one.intervals(), per_lane[0].0.intervals(), "edge {:?}", edge.id());
                let (t0, t1) = lane.range();
                if t0 > t1 {
                    against += 1;
                }
            }
            for (one, _) in per_lane {
                sum.merge(one);
            }
        }
    }
    assert!(against > 0, "the part has a lane against its edge");
    assert_eq!(sum.intervals(), c.intervals(), "{} against {}", sum.text(), c.text());
}

#[test]
fn the_branches_of_a_test_of_an_intersection_are_certified_on_both_sides() {
    let name = "ssi/branch-along-a-node-rim";
    let test = IntersectionTest::discover(&repository_parts())
        .expect("the tests of intersections can be read")
        .into_iter()
        .find(|t| t.name == name)
        .unwrap_or_else(|| panic!("the repository has the test {name}"));
    let c = crate::intersection::certification(&test).expect("the intersection runs");
    assert!(c.proven() > 0 && c.violations.is_empty(), "{}", c.text());
    assert_eq!(c.intervals() % 2, 0, "each interval once per side: {}", c.text());
    assert_eq!(c.sides_without_data(), 0, "{}", c.text());
}
