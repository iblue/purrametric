//! Sweeps of a parameter of part tests of the repository: the feature builds a valid body over the whole range of the
//! parameter that the geometry allows, and its result follows the parameter.
//!
//! A sweep runs at two steps over the same range with the same checks. The coarse sweep is part of the gate before
//! every commit (`cargo test --workspace`) and keeps it to about a minute and a half. The fine sweep runs at the step
//! the bug reports asked for, at which their rounds built at some radii and failed at their neighbours; together the
//! fine sweeps run about 15 minutes, so they are ignored by default and run before every push:
//! `cargo test -p pm-testing --test sweeps -- --ignored`.

use std::sync::Arc;

use pm_geometric_algorithms::GeometricAlgorithmsCurve;
use pm_geometry::{Curve, CurveEval, Line2, PCurve, Surface, SurfaceCurve};
use pm_numerics::{Box2, LINEAR_RESOLUTION, MODEL_EXTENT, Vec2, sqrt};
use pm_protocol::testing::TestOutcome;
use pm_testing::{MASS_TARGET, PartTest, SweepPoint, TestRunner, Timing, repository_parts};

/// The radii of the sweep of the rounds at the foot of the D-shaped boss on the rounded block: from a quarter of the
/// radius of the bug report up to just below the height of the boss, 10, the largest radius a round of its foot can
/// have without running over its top edge.
const FOOT_RADII: [f64; 13] = [0.4, 0.75, 1.0, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.5];

/// A tenth of a millimetre resolves changes in which cuts of the sheet bound the retained regions on the
/// approach to a full round and where the mitres of the bore run through the wall.
const CUT_STEP: f64 = 0.1;

/// The step of the fine sweeps of the rounds on the spindle of two spheres: half a millimetre, fine enough to see a
/// decision that tips between neighbouring radii, as the rounds of the bug reports did between whole ones.
const SPINDLE_STEP: f64 = 0.5;

/// The step of the coarse sweeps of the rounds on the spindle in the gate: two millimetres, the step at which the four
/// sweeps stay within the time of the gate.
const SPINDLE_GATE_STEP: f64 = 2.0;

/// The largest radius of the sweeps of the rounds on the spindle: well beyond that of the bug report, 15, up to the
/// largest radius the reporter swept, 22.
const SPINDLE_LARGEST: f64 = 22.0;

/// The radii `k · step` for k = 1, 2, … up to `largest` rounded to the nearest multiple of `step`: half a step beyond
/// it, so that the rounding of k · step does not decide whether the largest multiple is in.
fn radii(step: f64, largest: f64) -> Vec<f64> {
    (1..)
        .map(|k| f64::from(k) * step)
        .take_while(|&r| r < largest + step / 2.0)
        .collect()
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

/// Checks a sweep of a round: every point built `bodies` valid bodies, and their volume follows the radius as `volume`
/// says.
fn assert_builds_following(points: &[SweepPoint], bodies: usize, volume: Volume) {
    let mut last: Option<f64> = None;
    for p in points {
        assert_eq!(p.outcome, TestOutcome::Built, "r = {}", p.value);
        assert!(p.failures.is_empty(), "r = {}: {:?}", p.value, p.failures);
        assert_eq!(p.bodies.len(), bodies, "r = {}", p.value);
        let now: f64 = p.bodies.iter().map(|b| b.volume).sum();
        if let Some(before) = last {
            let follows = match volume {
                Volume::Rises => now > before,
                Volume::Falls => now < before,
            };
            assert!(
                follows,
                "r = {}: the volume {now} does not follow {before} ({volume:?})",
                p.value
            );
        }
        last = Some(now);
    }
}

/// Asserts that the fillet `fillet` fails cleanly at every point of `points`: a failure of the feature, not a bug, with
/// the `bodies` valid bodies before it.
fn assert_fails_cleanly(points: &[SweepPoint], bodies: usize, fillet: &str) {
    for p in points {
        assert!(
            matches!(&p.outcome, TestOutcome::FeatureFailed { name, .. } if name == fillet),
            "r = {}: {:?}",
            p.value,
            p.outcome
        );
        assert!(p.failures.is_empty(), "r = {}: {:?}", p.value, p.failures);
        assert_eq!(p.bodies.len(), bodies, "r = {}: the body before the fillet", p.value);
    }
}

/// Asserts that every point of `points` that built a body has `faces(radius)` faces.
fn assert_faces(points: &[SweepPoint], faces: impl Fn(f64) -> u32) {
    for p in points {
        for body in &p.bodies {
            assert_eq!(body.faces, faces(p.value), "r = {}", p.value);
        }
    }
}

/// The test of bug report 2026-10-28-151118.
const FOOT_TEST: &str = "fillet/rounds-of-the-foot-of-a-d-shaped-boss-on-a-rounded-block";

#[test]
fn the_rounds_of_the_foot_of_a_d_shaped_boss_build_up_to_the_height_of_the_boss() {
    let points = TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_fillet(&part_test(FOOT_TEST), "Fillet 4", &FOOT_RADII)
        .expect("the part has the fillet");
    assert_builds_following(&points, 1, Volume::Rises);
}

#[test]
fn the_grip_round_ends_at_the_parting_plane_as_its_contacts_turn_back_beyond_it() {
    // The saved radius, the next two whole millimetres and a larger round whose two contacts
    // intersect again on the far side of the barrel if extended past the plane.
    const RADII: [f64; 4] = [21.0, 22.0, 23.0, 36.0];
    const FACES: u32 = 13; // The eight original Faces and five pieces of the round.
    let test = part_test("bugs/report-200322-grip-round-on-a-hair-dryer-shell");
    let points = TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_fillet(&test, "Fillet 2", &RADII)
        .expect("the part has the grip round");
    assert_builds_following(&points, 1, Volume::Rises);
    assert_faces(&points, |_| FACES);
}

#[test]
fn the_rounds_build_up_to_the_radius_at_which_the_contact_curves_share_a_stretch() {
    // At half the thickness the opposing rounds meet and the flat faces between them disappear.
    const FULL: f64 = 2.5;
    let test = part_test("fillet/library-part-00610229-whose-contact-curves-lie-on-each-other-along-a-part-only");
    let points = TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_fillet(&test, "Fillet 1", &radii(CUT_STEP, FULL))
        .expect("the part has the fillet");
    assert_builds_following(&points, 1, Volume::Falls);
    assert_faces(&points, |r| if r < FULL { 32 } else { 22 });
}

/// A bore with a single outer round on the end to be rounded. The other end is rounded all the way around.
const RING_TEST: &str = "fillet/library-part-00537991-whose-rounds-mitre-through-a-wall-thinner-than-their-radius";

/// Distance between the two parallel sides of the sketch on the narrow side with the outer round.
const RING_WALL: f64 = 5.13185908407478;

/// One nanometre in millimetres. At that distance below half the wall the ball still has two regular contacts.
const BELOW_TANGENCY: f64 = RING_WALL / 2.0 - 0.000001;

#[test]
fn the_mitres_of_the_rounded_bore_keep_the_through_hole_as_they_cross_the_wall() {
    // At half the wall thickness the two offset supports become tangent. The ball can roll only below
    // this limit. Above it the intersection with the older round leaves more material at the transition.
    const LAST: f64 = 14.0;
    // The extensions of adjacent contact Curves cease to meet before the bands stop meeting.
    // Sample both sides of that change and approach tangency in steps of decreasing size.
    const FIRST: f64 = 2.56;
    const NEAR_LIMIT: [f64; 5] = [FIRST, 2.565, 2.5659, BELOW_TANGENCY, 2.566];
    const GAPS: [f64; 3] = [0.001, 0.0001, 0.00001];
    // One micrometre beyond the wall the short contact at the Vertex is shorter than the step along it.
    const SHORT_CONTACT: f64 = RING_WALL + 0.001;
    let mut swept = radii(CUT_STEP, LAST);
    swept.extend(NEAR_LIMIT);
    swept.extend(GAPS.map(|gap| RING_WALL / 2.0 - gap));
    swept.push(SHORT_CONTACT);
    swept.sort_by(f64::total_cmp);
    let points = TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_fillet(&part_test(RING_TEST), "Fillet 2", &swept)
        .expect("the part has the fillet");
    let (rolling, trimmed) = points.split_at(points.partition_point(|p| p.value < RING_WALL / 2.0));
    assert_builds_following(rolling, 1, Volume::Falls);
    assert_builds_following(trimmed, 1, Volume::Falls);
    let before = &rolling.last().expect("radii below half the wall").bodies[0];
    let after = &trimmed[0].bodies[0];
    assert_eq!((before.faces, after.faces), (43, 39));
    for p in rolling.iter().filter(|p| p.value >= FIRST) {
        let body = &p.bodies[0];
        assert_eq!(body.face_names, before.face_names, "r = {}", p.value);
        assert_eq!(
            (body.edges, body.vertices),
            (before.edges, before.vertices),
            "r = {}",
            p.value
        );
    }
    assert!(after.volume > before.volume);
    for p in &points {
        let body = &p.bodies[0];
        assert_eq!(body.genus, 1, "r = {}", p.value);
        assert!(
            body.face_names.windows(2).all(|pair| pair[0] != pair[1]),
            "r = {}",
            p.value
        );
        if p.value > RING_WALL {
            assert_eq!(body.faces, 38, "r = {}", p.value);
        }
    }
}

#[test]
fn attaching_the_bands_of_a_bore_is_independent_of_the_order_of_its_edges() {
    // On the flat, rolling on the older round, just before tangency and trimmed by the older round.
    const RADII: [f64; 4] = [0.1, 1.0, BELOW_TANGENCY, 3.0];
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let test = part_test(RING_TEST);
    let forward = runner
        .sweep_fillet(&test, "Fillet 2", &RADII)
        .expect("the part has the fillet");
    let reversed = runner
        .sweep_file(&test, &RADII, |file, radius| {
            let features = file["features"].as_array_mut().expect("features in order");
            let set = &mut features.last_mut().expect("the last fillet")["sets"][0];
            set["radius"] = radius.into();
            set["targets"].as_array_mut().expect("Edges of the bore").reverse();
        })
        .expect("the reversed selection");
    for (a, b) in forward.into_iter().zip(reversed) {
        let pair = [a, b];
        assert_material_within_resolution(&pair, 1);
        assert_eq!(pair[0].bodies[0].face_names, pair[1].bodies[0].face_names);
    }
}

#[test]
fn tilting_a_rounded_slot_and_rounding_the_tilted_slot_leave_the_same_material() {
    // The short wall disappears before both contacts have passed its ends. The sharp slot stays open
    // down to a little past −20 degrees. Sample both sides of each contact passing an end.
    const ANGLES: [f64; 6] = [-12.0, -15.0, -16.0, -17.0, -18.0, -20.0];
    let test = part_test("bugs/report-130216-a-wall-of-a-rounded-slot-turned-until-its-rounds-no-longer-fit");
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let sweep = |tilt_first: bool| {
        runner
            .sweep_file(&test, &ANGLES, |file, angle| {
                let features = file["features"].as_array_mut().expect("features in order");
                let end = features.len();
                features[end - 1]["motion"]["angle"] = angle.to_radians().into();
                if tilt_first {
                    features.swap(end - 2, end - 1);
                }
            })
            .expect("both features refer to the extrusion")
    };
    for (a, b) in sweep(false).into_iter().zip(sweep(true)) {
        let pair = [a, b];
        assert_material_within_resolution(&pair, 1);
        assert_faces(&pair, |_| 13);
    }
}

#[test]
fn opposing_rounds_on_the_comb_build_when_the_gap_is_below_resolution() {
    // At half the tooth thickness the two contacts coincide. Reducing the radius by d opens a gap of 2d.
    // Sample in tenths of a resolution and include a gap just below one resolution.
    const FULL: f64 = 1.0;
    const REDUCTIONS: [f64; 6] = [0.0, 0.1, 0.2, 0.3, 0.4, 0.49];
    let radii = REDUCTIONS.map(|d| FULL - d * LINEAR_RESOLUTION);
    let test = part_test("fillet/rim-of-a-comb-of-teeth-as-wide-as-its-thickness-rounded-as-full-rounds");
    let points = TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_fillet(&test, "Fillet 1", &radii)
        .expect("the part has the fillet");
    assert_material_within_resolution(&points, 0);
}

#[test]
fn a_round_ending_on_an_earlier_round_keeps_the_same_faces_within_their_combined_tolerance() {
    // The final round closes against the three earlier ones of equal radius. Step across their common
    // tolerance band in tenths of a resolution, including the tolerance of a single Edge.
    const FULL: f64 = 12.7;
    const TENTHS: u32 = 10;
    let radii: Vec<_> = (0..=2 * TENTHS)
        .map(|k| FULL - LINEAR_RESOLUTION * f64::from(k) / f64::from(TENTHS))
        .collect();
    let test = part_test("fillet/library-part-00280426-whose-round-ends-on-the-edge-of-an-earlier-round");
    let points = TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_fillet(&test, "Fillet 4", &radii)
        .expect("the part has the fillet");
    assert_material_within_resolution(&points, 1);
    let full = &points[0].bodies[0];
    for p in &points {
        let body = &p.bodies[0];
        assert_eq!(body.face_names, full.face_names, "r = {}", p.value);
        assert_eq!(
            (body.edges, body.vertices),
            (full.edges, full.vertices),
            "r = {}",
            p.value
        );
    }
}

/// One solid with the given genus. The first point is the full round. Changes smaller than a layer one
/// resolution thick over its surface need not give a strict ordering of the volumes.
fn assert_material_within_resolution(points: &[SweepPoint], genus: u32) {
    for p in points {
        assert_eq!(p.outcome, TestOutcome::Built, "r = {}", p.value);
        assert!(p.failures.is_empty(), "r = {}: {:?}", p.value, p.failures);
        let [body] = p.bodies.as_slice() else {
            panic!("expected one Body at r = {}", p.value);
        };
        assert!(body.solid && body.shells == 1 && body.genus == genus, "r = {}", p.value);
        let full = &points[0].bodies[0];
        assert!(
            (body.volume - full.volume).abs() <= full.area * LINEAR_RESOLUTION,
            "r = {}",
            p.value
        );
    }
}

#[test]
fn a_sweep_reports_a_radius_at_which_the_fillet_fails_with_the_body_before_it() {
    // A round of the foot higher than the boss runs over its top edge, which needs a cliff edge.
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let points = runner
        .sweep_fillet(&part_test(FOOT_TEST), "Fillet 4", &[12.0])
        .expect("the part has the fillet");
    assert_fails_cleanly(&points, 1, "Fillet 4");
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

/// The test of bug report 2026-10-29-225916 with the round on the smaller sphere of the spindle. It failed or aborted at
/// 9 of the 22 whole radii, at 22 by reaches beyond both ends of its closed curve that ran past each other.
const SPINDLE_SMALLER_TEST: &str = "fillet/spindle/round-of-the-edge-of-an-arc-prism-on-the-smaller-sphere";

/// The test of bug report 2026-10-29-225916 with the round on the larger sphere of the spindle. It failed or aborted at
/// 13 of the 22 whole radii.
const SPINDLE_LARGER_TEST: &str = "fillet/spindle/round-of-the-edge-of-an-arc-prism-on-the-larger-sphere";

/// The test of bug report 2026-10-29-230347. It failed or aborted at 10 of the first 15 whole radii.
const SPINDLE_REVOLVED_TEST: &str = "fillet/spindle/round-of-the-edge-of-a-revolved-arc-on-the-larger-sphere";

/// The test of bug report 2026-10-29-222218. The full check aborted at every radius.
const SPINDLE_MEET_TEST: &str = "fillet/spindle/round-of-the-circle-where-the-spheres-meet";

/// Sweeps the fillet `fillet` of the test `test` on the spindle in steps of `step` up to [`SPINDLE_LARGEST`]: it
/// builds at every radius, and its volume follows the radius as `volume` says.
fn sweep_spindle(test: &str, fillet: &str, step: f64, volume: Volume) {
    let points = TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_fillet(&part_test(test), fillet, &radii(step, SPINDLE_LARGEST))
        .expect("the part has the fillet");
    assert_builds_following(&points, 1, volume);
}

#[test]
fn the_round_of_the_edge_of_an_arc_prism_on_the_smaller_sphere_of_a_spindle_builds_every_two_millimetres() {
    sweep_spindle(SPINDLE_SMALLER_TEST, "Fillet 2", SPINDLE_GATE_STEP, Volume::Falls);
}

#[test]
#[ignore = "runs about 15 minutes; cargo test -p pm-testing --test sweeps -- --ignored"]
fn the_round_of_the_edge_of_an_arc_prism_on_the_smaller_sphere_of_a_spindle_builds_every_half_millimetre() {
    sweep_spindle(SPINDLE_SMALLER_TEST, "Fillet 2", SPINDLE_STEP, Volume::Falls);
}

#[test]
fn the_round_of_the_edge_of_an_arc_prism_on_the_larger_sphere_of_a_spindle_builds_every_two_millimetres() {
    sweep_spindle(SPINDLE_LARGER_TEST, "Fillet 2", SPINDLE_GATE_STEP, Volume::Falls);
}

#[test]
#[ignore = "runs about 15 minutes; cargo test -p pm-testing --test sweeps -- --ignored"]
fn the_round_of_the_edge_of_an_arc_prism_on_the_larger_sphere_of_a_spindle_builds_every_half_millimetre() {
    sweep_spindle(SPINDLE_LARGER_TEST, "Fillet 2", SPINDLE_STEP, Volume::Falls);
}

#[test]
fn the_round_of_the_edge_of_a_revolved_arc_on_the_larger_sphere_of_a_spindle_builds_every_two_millimetres() {
    sweep_spindle(SPINDLE_REVOLVED_TEST, "Fillet 6", SPINDLE_GATE_STEP, Volume::Falls);
}

#[test]
#[ignore = "runs about 15 minutes; cargo test -p pm-testing --test sweeps -- --ignored"]
fn the_round_of_the_edge_of_a_revolved_arc_on_the_larger_sphere_of_a_spindle_builds_every_half_millimetre() {
    sweep_spindle(SPINDLE_REVOLVED_TEST, "Fillet 6", SPINDLE_STEP, Volume::Falls);
}

#[test]
fn the_round_of_the_circle_where_the_spheres_of_a_spindle_meet_builds_every_two_millimetres() {
    sweep_spindle(SPINDLE_MEET_TEST, "Fillet 1", SPINDLE_GATE_STEP, Volume::Rises);
}

#[test]
#[ignore = "runs about 15 minutes; cargo test -p pm-testing --test sweeps -- --ignored"]
fn the_round_of_the_circle_where_the_spheres_of_a_spindle_meet_builds_every_half_millimetre() {
    sweep_spindle(SPINDLE_MEET_TEST, "Fillet 1", SPINDLE_STEP, Volume::Rises);
}

/// The test of bug report 2026-10-29-191415: the base edge and the crossing edge of two crossed revolved circular
/// segments rounded together.
const CROSSED_TEST: &str = "bugs/crossed-revolved-arc-segments-intersected-base-and-crossing-edges-r8";

/// The fillet of [`CROSSED_TEST`].
const CROSSED_FILLET: &str = "Fillet 17";

/// The step of the fine sweep of the crossed rounds, in mm: the step the reporter asked for, at which the rounds built
/// at some radii and failed at their neighbours.
const CROSSED_STEP: f64 = 0.1;

/// The step of the coarse sweep of the crossed rounds in the gate, in mm: a whole millimetre, at which the sweep stays
/// within the time of the gate.
const CROSSED_GATE_STEP: f64 = 1.0;

/// The largest radius of the sweeps of the crossed rounds: 31.9, the last step of the fine sweep below the limit of the
/// geometry. The rounds fit up to 31.94: the ball of the round of the base edge touches the arc of the first segment
/// (R = 64.665, centre Z = 15.716 above the base) at the height Z + R (r − Z) / (R − r), and the arc face rises no
/// higher inside the second segment than its top, H = 47.787, which the contact reaches at
/// r = R H / (R + H − Z) = 31.944; the ball of the crossing edge has both contacts on their faces beyond that.
const CROSSED_LARGEST: f64 = 31.9;

/// The radius from which the round of the crossing edge has consumed the rest of the arc face between both rounds:
/// one face less. It is known to the step of the fine sweep. It is the largest circle in the profile of the second
/// segment, (R − h) / 2 = 23.893 for its arc of R = 65.888 whose centre lies h = 18.101 below its chord: from there on
/// every ball of the round of the crossing edge reaches below the base, and the rounds meet on it.
const CROSSED_CONSUMED: f64 = 23.9;

/// The faces of the body with both rounds while the arc face between them is left, and once they consumed it.
const CROSSED_FACES: (u32, u32) = (7, 6);

/// Sweeps the crossed rounds in steps of `step` up to the last multiple at or below [`CROSSED_LARGEST`]: they build at
/// every radius with a falling volume and the faces of [`CROSSED_FACES`].
fn sweep_crossed(step: f64) {
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let test = part_test(CROSSED_TEST);
    // Half a fine step beyond the largest radius, to which it is known, so that the rounding of k · step does not
    // decide; a coarse step that would round up beyond it stops below.
    let swept: Vec<f64> = radii(step, CROSSED_LARGEST)
        .into_iter()
        .filter(|&r| r < CROSSED_LARGEST + CROSSED_STEP / 2.0)
        .collect();
    let points = runner
        .sweep_fillet(&test, CROSSED_FILLET, &swept)
        .expect("the part has the fillet");
    let (kept, consumed) = CROSSED_FACES;
    assert_builds_following(&points, 1, Volume::Falls);
    // Half a fine step below the radius, to which it is known, so that the rounding of k · step does not decide.
    assert_faces(&points, |r| {
        if r < CROSSED_CONSUMED - CROSSED_STEP / 2.0 {
            kept
        } else {
            consumed
        }
    });
}

#[test]
fn the_rounds_of_two_crossed_edges_build_at_every_millimetre_up_to_where_they_fit() {
    sweep_crossed(CROSSED_GATE_STEP);
}

#[test]
#[ignore = "runs about 15 minutes; cargo test -p pm-testing --test sweeps -- --ignored"]
fn the_rounds_of_two_crossed_edges_build_at_every_tenth_of_a_millimetre_up_to_where_they_fit() {
    sweep_crossed(CROSSED_STEP);
}

/// The test of bug report 2026-10-29-220400: the same body with the three edges at its corner rounded together.
const CORNER_TEST: &str = "bugs/crossed-revolved-arc-segments-intersected-three-edges-at-a-corner-r16";

/// The fillet of [`CORNER_TEST`].
const CORNER_FILLET: &str = "Fillet 20";

/// The step of the fine sweep of the three rounds at the corner, in mm: coarser than [`CROSSED_STEP`], since a point
/// takes up to 7 s in the release build there (the one at [`CORNER_MERGING`]), and fine enough to show a radius that
/// fails between built ones.
const CORNER_STEP: f64 = 0.5;

/// The step of the coarse sweep of the three rounds at the corner in the gate, in mm: a whole millimetre, at which the
/// sweep stays within the time of the gate.
const CORNER_GATE_STEP: f64 = 1.0;

/// The largest radius of the sweeps of the three rounds at the corner: 20, a few millimetres beyond
/// [`CORNER_MERGING`], so that the sweeps show the rounds on both sides of it. They build further (checked at points up
/// to 40); a larger range would only lengthen the sweeps.
const CORNER_LARGEST: f64 = 20.0;

/// The faces of the body with the three rounds: its five, the three rounds and the corner face where they meet.
const CORNER_FACES: u32 = 8;

/// The radius between the steps of the sweeps at which the three strips take the whole corner face, the arc face between
/// the rounds: beyond it the rounds meet in one point, a vertex for the triangle, with one face less.
const CORNER_FACE_GONE: f64 = 15.125;

/// The radius of the steps of the sweeps that is hardest for the fillet: 18, within a tenth of a millimetre of the
/// radius at which two touches of two of the rounds merge. Their contact curves on the top face cross at the vertex
/// where both end and again beyond the face, and both rounds touch each other at both crossings; with a growing
/// radius the second crossing runs towards the first, at an angle that closes, 0.55 (as a sine) at r = 16, 0.30 at
/// 17.5, 0.05 at 18, 2.4 mm from the first, and between 18 and 18.2 both vanish together. Between two touches so near
/// the rounds lie within a hair of each other over their cut, and its search takes far more pieces there than
/// elsewhere: 7 s in the release build at 18, against 0.9 s at 17.9 and 0.35 s at 18.1.
///
/// Before the crossing beyond the face was given to the search as a touch, the fillet failed at every radius from 17.5
/// to 18 (the search ran out of pieces about that touch); then it built from 17.5 to 17.9 and at 18.1 and failed
/// cleanly at 18 alone. Since the search may lay out four times as many pieces, it builds at 18 too, with a volume
/// between those at 17.9 and 18.1 (650086.45, 650014.58, 649942.66: 71.9 less per tenth on either side).
const CORNER_MERGING: f64 = 18.0;

/// Sweeps the three rounds at the corner in steps of `step` up to [`CORNER_LARGEST`]: they build at every radius,
/// [`CORNER_MERGING`] among them, with a falling volume and [`CORNER_FACES`] faces up to [`CORNER_FACE_GONE`], one
/// less beyond it.
fn sweep_corner(step: f64) {
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let test = part_test(CORNER_TEST);
    let building = radii(step, CORNER_LARGEST);
    assert!(building.contains(&CORNER_MERGING), "the sweep holds the hardest radius");
    let points = runner
        .sweep_fillet(&test, CORNER_FILLET, &building)
        .expect("the part has the fillet");
    assert_builds_following(&points, 1, Volume::Falls);
    assert_faces(&points, |r| {
        if r < CORNER_FACE_GONE {
            CORNER_FACES
        } else {
            CORNER_FACES - 1
        }
    });
}

#[test]
fn the_rounds_at_a_corner_of_the_crossed_segments_build_at_every_millimetre_up_to_twenty() {
    sweep_corner(CORNER_GATE_STEP);
}

#[test]
#[ignore = "runs about 15 minutes; cargo test -p pm-testing --test sweeps -- --ignored"]
fn the_rounds_at_a_corner_of_the_crossed_segments_build_at_every_half_millimetre_up_to_twenty() {
    sweep_corner(CORNER_STEP);
}

/// The test of bug report 2026-10-30-003301: two edges of two spheres united with a partly revolved arc segment.
const SPHERES_TEST: &str = "bugs/two-spheres-united-with-a-partly-revolved-arc-segment-two-edges-r4";

/// The fillet of [`SPHERES_TEST`].
const SPHERES_FILLET: &str = "Fillet 9";

/// The step of the fine sweep of the rounds on the two spheres, in mm: a quarter of the whole millimetre at which
/// the report saw the fillet build up to 3 and abort from 4 on.
const SPHERES_STEP: f64 = 0.25;

/// The step of the coarse sweep of the rounds on the two spheres in the gate, in mm: the whole millimetre of the
/// report.
const SPHERES_GATE_STEP: f64 = 1.0;

/// The smallest radius of the sweeps of the rounds on the two spheres: 0.5. Both spheres meet the plane of the start of
/// the segment at right angles, their centres in it, so that the contact curve of each round lies at r · R / (R + r)
/// from the plane on its sphere of radius R. Where the two contact curves cross the edge between the spheres, they lie
/// r² · |1 / R₁ − 1 / R₂| = 1.13·10⁻³ · r² apart (R₁ = 71.80, R₂ = 78.13), and the round of the larger sphere borders
/// the smaller one along an edge that long: 2.8·10⁻⁴ at 0.5, above the minimum size of 10⁻⁴. Below 0.30 the edge is
/// shorter than the minimum size and the fillet fails cleanly ([`SPHERES_TOO_SHORT`]); below 0.13 its ends lie within
/// the tolerances of each other and fall into one vertex, and the fillet builds again (at 0.1).
const SPHERES_SMALLEST: f64 = 0.5;

/// A radius at which the edge between the round of the larger sphere and the smaller sphere is shorter than its
/// minimum size: 7.0·10⁻⁵ at 0.25. A detail of the model below the minimum size, a failure of the feature
/// (Check.EdgeTooShort), not a bug.
const SPHERES_TOO_SHORT: f64 = 0.25;

/// The largest radius of the sweeps of the rounds on the two spheres: 12, three times the radius from which the
/// report aborted.
const SPHERES_LARGEST: f64 = 12.0;

/// Sweeps the rounds on the two spheres in steps of `step` from [`SPHERES_SMALLEST`] up to [`SPHERES_LARGEST`]: they
/// build at every radius with a rising volume, as concave rounds add material, and fail cleanly at
/// [`SPHERES_TOO_SHORT`].
fn sweep_spheres(step: f64) {
    // Half a step below the smallest radius, so that the rounding of k · step does not decide whether it is in.
    let swept: Vec<f64> = radii(step, SPHERES_LARGEST)
        .into_iter()
        .filter(|&r| r > SPHERES_SMALLEST - step / 2.0)
        .collect();
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let points = runner
        .sweep_fillet(&part_test(SPHERES_TEST), SPHERES_FILLET, &swept)
        .expect("the part has the fillet");
    assert_builds_following(&points, 1, Volume::Rises);
    let short = runner
        .sweep_fillet(&part_test(SPHERES_TEST), SPHERES_FILLET, &[SPHERES_TOO_SHORT])
        .expect("the part has the fillet");
    assert_fails_cleanly(&short, 1, SPHERES_FILLET);
}

#[test]
fn the_rounds_of_two_edges_of_two_spheres_and_a_revolved_segment_build_at_every_millimetre_up_to_twelve() {
    sweep_spheres(SPHERES_GATE_STEP);
}

#[test]
#[ignore = "runs about 15 minutes; cargo test -p pm-testing --test sweeps -- --ignored"]
fn the_rounds_of_two_edges_of_two_spheres_and_a_revolved_segment_build_at_every_quarter_millimetre_from_a_half_to_twelve()
 {
    sweep_spheres(SPHERES_STEP);
}

/// The test of bug report 2026-10-30-003819 at r = 24: the rim of a cut through the round of the waist of the
/// spindle.
const RIM_TEST: &str = "fillet/spindle/round-of-the-rim-of-a-cut-through-the-waist-round-of-a-spindle-r24";

/// The bodies of [`RIM_TEST`]: the cut parts the spindle in three before the round.
const RIM_BODIES: usize = 3;

/// The fillet of [`RIM_TEST`].
const RIM_FILLET: &str = "Fillet 12";

/// The step of the fine sweep of the round of the rim, in mm: a millimetre, five times finer than the step of the
/// report, which built from 5 to 20 and aborted at 25.
const RIM_STEP: f64 = 1.0;

/// The step of the coarse sweep of the round of the rim in the gate, in mm: four, at which it stays within a few
/// seconds.
const RIM_GATE_STEP: f64 = 4.0;

/// The largest radius of the sweeps of the round of the rim: 24, below the band from 25.0 to 25.2 in which the
/// fillet builds a body whose area does not converge, where two pieces of the sheet meet G1 across a third.
const RIM_LARGEST: f64 = 24.0;

/// Radii beyond the sweep, where the ball no longer fits between the faces of the rim (Operation.Blend.TooBig from
/// 25.4): the fillet fails cleanly there, never as a bug.
const RIM_BEYOND: [f64; 3] = [25.5, 27.0, 30.0];

/// Sweeps the round of the rim in steps of `step` up to [`RIM_LARGEST`]: it builds at every radius with a falling
/// volume, and fails cleanly at the radii of [`RIM_BEYOND`].
fn sweep_rim(step: f64) {
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let test = part_test(RIM_TEST);
    let points = runner
        .sweep_fillet(&test, RIM_FILLET, &radii(step, RIM_LARGEST))
        .expect("the part has the fillet");
    assert_builds_following(&points, RIM_BODIES, Volume::Falls);
    let beyond = runner
        .sweep_fillet(&test, RIM_FILLET, &RIM_BEYOND)
        .expect("the part has the fillet");
    assert_fails_cleanly(&beyond, RIM_BODIES, RIM_FILLET);
}

#[test]
fn the_round_of_the_rim_of_a_cut_through_the_waist_round_of_a_spindle_builds_every_four_millimetres() {
    sweep_rim(RIM_GATE_STEP);
}

#[test]
#[ignore = "runs about 15 minutes; cargo test -p pm-testing --test sweeps -- --ignored"]
fn the_round_of_the_rim_of_a_cut_through_the_waist_round_of_a_spindle_builds_every_millimetre() {
    sweep_rim(RIM_STEP);
}

/// The test of bug report 2026-10-30-002842 at r = 2: the edge where an arc segment, partly revolved and removed from
/// the spindle, meets its sketch plane; it runs towards the pole of the lemon torus of the cut. The report built at
/// 1, 4, 6, 7, 9 and 10 and failed at 2, 3, 5, 8 and 11.
const LEMON_TEST: &str =
    "fillet/spindle/round-of-the-sketch-plane-edge-of-an-arc-cut-partly-revolved-from-a-spindle-r2";

/// The fillet of [`LEMON_TEST`].
const LEMON_FILLET: &str = "Fillet 7";

/// The step of the fine sweep of the round towards the pole of the lemon, in mm: a quarter of the whole millimetre at
/// which the report saw the fillet build and fail between neighbouring radii.
const LEMON_STEP: f64 = 0.25;

/// The step of the coarse sweep of the round towards the pole of the lemon in the gate, in mm: the two millimetres of
/// the other sweeps of a spindle, since the range of the sweep doubled.
const LEMON_GATE_STEP: f64 = 2.0;

/// The largest radius of the sweeps of the round towards the pole of the lemon: 24, the last that builds. From 24.25 on
/// the round fails with Operation.Blend.Unclosed, from 25.5 on with Operation.Blend.TooBig.
const LEMON_LARGEST: f64 = 24.0;

/// Sweeps the round towards the pole of the lemon in steps of `step` up to the last multiple at or below
/// [`LEMON_LARGEST`]: it builds at every radius with a rising volume, as a concave round adds material.
fn sweep_lemon(step: f64) {
    // Half a fine step beyond the largest radius, to which it is known, so that the rounding of k · step does not
    // decide.
    let swept: Vec<f64> = radii(step, LEMON_LARGEST)
        .into_iter()
        .filter(|&r| r < LEMON_LARGEST + LEMON_STEP / 2.0)
        .collect();
    let points = TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_fillet(&part_test(LEMON_TEST), LEMON_FILLET, &swept)
        .expect("the part has the fillet");
    assert_builds_following(&points, 1, Volume::Rises);
}

#[test]
fn the_round_of_an_edge_towards_the_pole_of_a_lemon_cut_builds_every_two_millimetres_up_to_twenty_four() {
    sweep_lemon(LEMON_GATE_STEP);
}

#[test]
#[ignore = "runs about 30 minutes; cargo test -p pm-testing --test sweeps -- --ignored"]
fn the_round_of_an_edge_towards_the_pole_of_a_lemon_cut_builds_at_every_quarter_millimetre_up_to_twenty_four() {
    sweep_lemon(LEMON_STEP);
}

/// The test of bug report 2026-10-30-003424 at r = 96: a straight edge of the cap of an arc segment, partly revolved
/// and added to the spindle, beside its larger sphere. The report failed at 61 and 96; between 94 and 98 it failed at
/// 94.8 and 96, where the intersection with the sphere passes its pole, and at 95.4, where a piece begins on the smooth
/// edge it crossed.
const POLE_TEST: &str = "fillet/spindle/round-of-an-edge-beside-a-sphere-of-a-spindle-with-a-partly-revolved-arc-r96";

/// The fillet of [`POLE_TEST`].
const POLE_FILLET: &str = "Fillet 10";

/// The radii of the sweeps of the round beside the pole: from 94 to 98, around the radius of the test.
const POLE_RANGE: (f64, f64) = (94.0, 98.0);

/// The step of the fine sweep of the round beside the pole, in mm: a tenth, at which it failed at three radii.
const POLE_STEP: f64 = 0.1;

/// The step of the coarse sweep of the round beside the pole in the gate, in mm: half a millimetre.
const POLE_GATE_STEP: f64 = 0.5;

/// Sweeps the round beside the pole in steps of `step` over [`POLE_RANGE`]: it builds at every radius with a falling
/// volume.
fn sweep_pole(step: f64) {
    let (smallest, largest) = POLE_RANGE;
    // Half a step below the smallest radius, so that the rounding of k · step does not decide whether it is in.
    let swept: Vec<f64> = radii(step, largest)
        .into_iter()
        .filter(|&r| r > smallest - step / 2.0)
        .collect();
    let points = TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_fillet(&part_test(POLE_TEST), POLE_FILLET, &swept)
        .expect("the part has the fillet");
    assert_builds_following(&points, 1, Volume::Falls);
}

#[test]
fn the_round_of_an_edge_beside_the_pole_of_a_sphere_builds_every_half_millimetre_from_94_to_98() {
    sweep_pole(POLE_GATE_STEP);
}

#[test]
#[ignore = "runs about 15 minutes; cargo test -p pm-testing --test sweeps -- --ignored"]
fn the_round_of_an_edge_beside_the_pole_of_a_sphere_builds_every_tenth_of_a_millimetre_from_94_to_98() {
    sweep_pole(POLE_STEP);
}

/// The test of bug report 2026-10-30-003424 at r = 60.8: the same edge, whose contact curve on the cap crosses the
/// circle of the smooth edge to the round of its rim from about r = 60.63 on and passes beside it below. Between 59
/// and 63 it failed from 60.38 to 60.62, where the round touches the round of the rim beyond the circle, from 60.64
/// to 60.76, where its contact curve dips across the circle and back within the tolerance of it, and at 60.8 as a bug
/// at the corner where it rolls back.
const SMOOTH_RIM_TEST: &str =
    "fillet/spindle/round-of-an-edge-of-a-cap-rolling-over-the-smooth-rim-round-of-a-partly-revolved-arc-r60-8";

/// The fillet of [`SMOOTH_RIM_TEST`].
const SMOOTH_RIM_FILLET: &str = "Fillet 10";

/// The radii of the sweeps of the round over the rim: from 59 to 63, around the radius from which its contact curve
/// crosses the circle.
const SMOOTH_RIM_RANGE: (f64, f64) = (59.0, 63.0);

/// The step of the fine sweep of the round over the rim, in mm: a tenth, at which it failed at five radii.
const SMOOTH_RIM_STEP: f64 = 0.1;

/// The step of the coarse sweep of the round over the rim in the gate, in mm: half a millimetre.
const SMOOTH_RIM_GATE_STEP: f64 = 0.5;

/// Sweeps the round over the rim in steps of `step` over [`SMOOTH_RIM_RANGE`]: it builds at every radius with a falling
/// volume.
fn sweep_smooth_rim(step: f64) {
    let (smallest, largest) = SMOOTH_RIM_RANGE;
    // Half a step below the smallest radius, so that the rounding of k · step does not decide whether it is in.
    let swept: Vec<f64> = radii(step, largest)
        .into_iter()
        .filter(|&r| r > smallest - step / 2.0)
        .collect();
    let points = TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_fillet(&part_test(SMOOTH_RIM_TEST), SMOOTH_RIM_FILLET, &swept)
        .expect("the part has the fillet");
    assert_builds_following(&points, 1, Volume::Falls);
}

#[test]
fn the_round_of_an_edge_of_a_cap_over_the_smooth_rim_round_builds_every_half_millimetre_from_59_to_63() {
    sweep_smooth_rim(SMOOTH_RIM_GATE_STEP);
}

#[test]
#[ignore = "runs about 15 minutes; cargo test -p pm-testing --test sweeps -- --ignored"]
fn the_round_of_an_edge_of_a_cap_over_the_smooth_rim_round_builds_every_tenth_of_a_millimetre_from_59_to_63() {
    sweep_smooth_rim(SMOOTH_RIM_STEP);
}

/// The test of bug reports 2026-10-30-123308 and 123359: the rounds of the edges of the upper wall of the pocket of a
/// bowl, the convex arc of its mouth first, then the concave edges with the cap edges of the first round. The second
/// round failed with `NoCap` at every whole radius from 1 to 9 where its chain ends at the front.
const BOWL_TEST: &str = "bugs/rounds-of-the-mouth-and-the-pocket-edges-of-a-bowl-r7";

/// The radii of the sweep of the rounds of the bowl: every millimetre up to the wall of 10, the radius at which the
/// contact curve of the round of the mouth on the front runs along its outer edge, and on past the end of the chain up
/// to the continuation of the edge between the front and the flank.
const BOWL_RADII: [f64; 10] = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0];

#[test]
fn the_rounds_of_the_pocket_of_a_bowl_build_at_every_millimetre_up_to_its_wall() {
    // The concave rounds add more than the convex round of the mouth takes away: the volume rises.
    let points = TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_fillet(&part_test(BOWL_TEST), "Fillet 2", &BOWL_RADII)
        .expect("the part has the fillet");
    assert_builds_following(&points, 1, Volume::Rises);
}

/// The wall of the pocket of the bowl, 10, and the radius of its rounds at which the contact curve of the round of the
/// mouth on the front runs along the outer edge of the front: the free rim of that round ends on the plane of the flank
/// where the front meets it.
const BOWL_WALL: f64 = 10.0;

/// The amounts by which the sweeps of [`BOWL_WALL`] move the joint points of the sketch of the pocket, each on both
/// sides and none: from the size of a rounding of their coordinates up to a tenth of the linear resolution, far below
/// anything the model may decide by.
const BOWL_SHIFTS: [f64; 19] = [
    0.0, 1.4e-14, -1.4e-14, 1e-13, -1e-13, 1e-12, -1e-12, 1e-11, -1e-11, 1e-10, -1e-10, 1e-9, -1e-9, 1e-8, -1e-8, 1e-7,
    -1e-7, 1e-6, -1e-6,
];

/// The directions in which the sweep of the points of the sketch of the pocket moves them, one per point in turn: each
/// point by its own amount, so that the joints of neighbouring curves do not move together.
const BOWL_POINT_DIRECTIONS: [[f64; 2]; 8] = [
    [1.0, 0.0],
    [0.0, -1.0],
    [-1.0, 1.0],
    [1.0, 1.0],
    [0.0, 1.0],
    [-1.0, 0.0],
    [1.0, -1.0],
    [-1.0, -1.0],
];

/// Asserts that every point of the sweep `points` of the bowl at [`BOWL_WALL`] built one valid body with the faces,
/// edges and vertices of the first point, and a volume within `per_shift` times the shift of that of the first, beyond
/// the accuracy of the two measurements ([`MASS_TARGET`] times the cube of the diagonal of the box): a result that does
/// not hang on the last bits of the sketch.
fn assert_builds_alike(points: &[SweepPoint], per_shift: f64) {
    let first = &points[0].bodies[0];
    let diagonal = sqrt(
        (0..3)
            .map(|k| {
                let side = first.max[k] - first.min[k];
                side * side
            })
            .sum::<f64>(),
    );
    let measured = 2.0 * MASS_TARGET * diagonal * diagonal * diagonal;
    for p in points {
        assert_eq!(p.outcome, TestOutcome::Built, "shift {}", p.value);
        assert!(p.failures.is_empty(), "shift {}: {:?}", p.value, p.failures);
        assert_eq!(p.bodies.len(), 1, "shift {}", p.value);
        let body = &p.bodies[0];
        assert_eq!(
            (body.faces, body.edges, body.vertices),
            (first.faces, first.edges, first.vertices),
            "shift {}",
            p.value
        );
        assert!(
            (body.volume - first.volume).abs() <= per_shift * p.value.abs() + measured,
            "shift {}: the volume {} against {}",
            p.value,
            body.volume,
            first.volume
        );
    }
}

/// The largest change of the volume of the bowl per unit of the shift of its wall or of the points of the sketch of
/// its pocket, in mm³/mm: the area of the walls of the pocket that the shift moves, less than the 2 · 10⁴ mm² of their
/// largest box.
const BOWL_VOLUME_PER_SHIFT: f64 = 2e4;

#[test]
fn the_round_of_the_mouth_of_a_bowl_at_its_wall_builds_alike_with_the_wall_shifted_by_roundings() {
    // The offset distance of the sketch of the pocket moves all its joint points together.
    let points = TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_file(&part_test(BOWL_TEST), &BOWL_SHIFTS, |file, shift| {
            file["features"][2]["sketch"]["derivations"][0]["kind"]["distance"] = (-(BOWL_WALL + shift)).into();
            file["features"][4]["sets"][0]["radius"] = BOWL_WALL.into();
        })
        .expect("the edited part is read");
    assert_builds_alike(&points, BOWL_VOLUME_PER_SHIFT);
}

#[test]
fn the_round_of_the_mouth_of_a_bowl_at_its_wall_builds_alike_with_the_points_of_its_pocket_moved_by_roundings() {
    // The sketch of the pocket as plain points, each moved by the shift in its own direction.
    let points = TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_file(&part_test(BOWL_TEST), &BOWL_SHIFTS, |file, shift| {
            let sketch = &mut file["features"][2]["sketch"];
            sketch["derivations"] = serde_json::Value::Array(Vec::new());
            let points = sketch["points"].as_array_mut().expect("a sketch has points");
            for (k, point) in points.iter_mut().enumerate() {
                let [dx, dy] = BOWL_POINT_DIRECTIONS[k % BOWL_POINT_DIRECTIONS.len()];
                let at = point["position"].as_array().expect("a point has a position");
                let (x, y) = (at[0].as_f64().expect("a number"), at[1].as_f64().expect("a number"));
                point["position"] = serde_json::json!([x + dx * shift, y + dy * shift]);
                point
                    .as_object_mut()
                    .expect("a point is an object")
                    .remove("derivation");
            }
            for entity in sketch["entities"].as_array_mut().expect("a sketch has entities") {
                entity
                    .as_object_mut()
                    .expect("an entity is an object")
                    .remove("derivation");
            }
            file["features"][4]["sets"][0]["radius"] = BOWL_WALL.into();
        })
        .expect("the edited part is read");
    assert_builds_alike(&points, BOWL_VOLUME_PER_SHIFT);
}

#[test]
fn a_sweep_of_a_part_file_edited_into_one_the_reader_refuses_is_refused() {
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let refused = runner.sweep_file(&part_test(BOWL_TEST), &[1.0], |file, _| {
        file["features"] = serde_json::Value::Bool(true);
    });
    assert!(refused.is_err(), "{refused:?}");
}

#[test]
fn the_rounds_of_the_bowl_cross_the_front_wall_and_meet_halfway_down_the_pocket() {
    // At the wall the mouth reaches the outer Edge. Beyond it the outer Face trims the mouth.
    // The contacts of the mouth and bottom advance by one radius each along the upper wall.
    const DEPTH: f64 = 29.0;
    const RADII: [f64; 6] = [BOWL_WALL, 11.0, 12.0, 13.0, 14.0, DEPTH / 2.0];
    let points = TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_fillet(&part_test(BOWL_TEST), "Fillet 2", &RADII)
        .expect("the part has the fillet");
    assert_builds_following(&points, 1, Volume::Rises);
    assert_faces(&points, |_| 17);
    for p in &points {
        assert_eq!(p.bodies[0].genus, 0, "r = {}", p.value);
    }
    assert!(
        points
            .windows(2)
            .all(|pair| pair[0].bodies[0].area > pair[1].bodies[0].area)
    );
}

/// The test of bug report 2026-10-28-191302: the crossed revolved circular segments, the edge between the base of the
/// first and the start face of the second rounded with r = 64, then the edge between the base and the arc face of the
/// second with r = 2. The report saw the fillet fail at some radii without naming which; both are swept.
const SECOND_BASE_TEST: &str =
    "bugs/crossed-revolved-arc-segments-intersected-second-base-edge-r2-after-a-start-edge-r64";

/// The round of the edge between the base and the arc face of the second segment in [`SECOND_BASE_TEST`], r = 2. Its
/// chain continues by propagation onto the edge between the round of [`START_EDGE_FILLET`] and that arc face.
const SECOND_BASE_FILLET: &str = "Fillet 13";

/// The step of the fine sweep of [`SECOND_BASE_FILLET`], in mm: a tenth, fine enough to show a radius that fails
/// between built ones.
const SECOND_BASE_STEP: f64 = 0.1;

/// The step of the coarse sweep of [`SECOND_BASE_FILLET`] in the gate, in mm: a whole millimetre, at which the sweep
/// stays within a few seconds.
const SECOND_BASE_GATE_STEP: f64 = 1.0;

/// The largest radius of the sweeps of [`SECOND_BASE_FILLET`]: 21.2, the last multiple of the fine step before the
/// fillet fails beyond what fits ([`SECOND_BASE_BEYOND`]). It builds up to 21.28.
const SECOND_BASE_LARGEST: f64 = 21.2;

/// Radii beyond the sweep of [`SECOND_BASE_FILLET`], where it fails from 21.29 on with Operation.Blend.TooBig, at the
/// corner where the base, the round of [`START_EDGE_FILLET`] and the arc face of the second segment meet: the fillet
/// fails cleanly there, never as a bug.
const SECOND_BASE_BEYOND: [f64; 3] = [21.3, 22.0, 25.0];

/// The faces of the body at every radius of the sweeps of [`SECOND_BASE_FILLET`]: the five of the body after
/// [`START_EDGE_FILLET`] and three faces of the round.
const SECOND_BASE_FACES: u32 = 8;

/// Sweeps [`SECOND_BASE_FILLET`] in steps of `step` up to the last multiple at or below [`SECOND_BASE_LARGEST`]: it
/// builds at every radius with a falling volume and [`SECOND_BASE_FACES`] faces, and fails cleanly at the radii of
/// [`SECOND_BASE_BEYOND`].
fn sweep_second_base(step: f64) {
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let test = part_test(SECOND_BASE_TEST);
    // Half a fine step beyond the largest radius, to which it is known, so that the rounding of k · step does not
    // decide.
    let swept: Vec<f64> = radii(step, SECOND_BASE_LARGEST)
        .into_iter()
        .filter(|&r| r < SECOND_BASE_LARGEST + SECOND_BASE_STEP / 2.0)
        .collect();
    let points = runner
        .sweep_fillet(&test, SECOND_BASE_FILLET, &swept)
        .expect("the part has the fillet");
    assert_builds_following(&points, 1, Volume::Falls);
    assert_faces(&points, |_| SECOND_BASE_FACES);
    let beyond = runner
        .sweep_fillet(&test, SECOND_BASE_FILLET, &SECOND_BASE_BEYOND)
        .expect("the part has the fillet");
    assert_fails_cleanly(&beyond, 1, SECOND_BASE_FILLET);
}

#[test]
fn the_round_of_the_second_base_edge_of_the_crossed_segments_builds_at_every_millimetre_up_to_where_it_fits() {
    sweep_second_base(SECOND_BASE_GATE_STEP);
}

#[test]
#[ignore = "runs about 15 minutes; cargo test -p pm-testing --test sweeps -- --ignored"]
fn the_round_of_the_second_base_edge_of_the_crossed_segments_builds_at_every_tenth_of_a_millimetre_up_to_where_it_fits()
{
    sweep_second_base(SECOND_BASE_STEP);
}

/// The round of the edge between the base of the first segment and the start face of the second in
/// [`SECOND_BASE_TEST`], r = 64, before [`SECOND_BASE_FILLET`].
const START_EDGE_FILLET: &str = "Fillet 12";

/// The step of the fine sweep of [`START_EDGE_FILLET`], in mm: a quarter, to which the bounds of the radii at which
/// [`SECOND_BASE_FILLET`] fails after it are known.
const START_EDGE_STEP: f64 = 0.25;

/// The step of the coarse sweep of [`START_EDGE_FILLET`] in the gate, in mm: two, at which the sweep stays within a
/// few seconds.
const START_EDGE_GATE_STEP: f64 = 2.0;

/// The smallest radius of the sweeps of [`START_EDGE_FILLET`]: 2.75. Below it [`SECOND_BASE_FILLET`], of r = 2, fails on
/// a round hardly larger than itself, with Operation.Blend.TooBig up to 2.5. From 2.75 to 3.25 it failed with
/// Operation.Blend.NotManifold while the cross section through a point of a blend surface was sought in the plane of
/// the edge, not in that of its circle.
const START_EDGE_SMALLEST: f64 = 2.75;

/// Radii below [`START_EDGE_SMALLEST`] at which [`SECOND_BASE_FILLET`] fails cleanly, not as a bug.
const START_EDGE_BELOW: [f64; 3] = [1.0, 2.0, 2.5];

/// The radii of [`START_EDGE_FILLET`] between which the strip it leaves of the start face of the second segment is
/// narrower than [`SECOND_BASE_FILLET`]: from 41 to 42.5. Below them a strip of the start face is left along which
/// the chain of [`SECOND_BASE_FILLET`] continues; above them the round has taken the face. Between them the contact
/// curve of [`SECOND_BASE_FILLET`] lies beyond the strip over its whole length, and its ball stands on the face beyond
/// the smooth edge of the strip from the start (see [`START_EDGE_FACES`]).
const START_EDGE_NARROW_STRIP: (f64, f64) = (41.0, 42.5);

/// The largest radius of the sweeps of [`START_EDGE_FILLET`]: 100, well beyond the 64 of the report. Both rounds build
/// up to 142.
const START_EDGE_LARGEST: f64 = 100.0;

/// The faces of the body with both rounds: below [`START_EDGE_NARROW_STRIP`], with the strip of the start face and
/// the pieces of [`SECOND_BASE_FILLET`] along it; within it, where the strip is under the round; and above it, once the
/// start face is gone.
const START_EDGE_FACES: (u32, u32, u32) = (11, 9, 8);

/// Sweeps [`START_EDGE_FILLET`] at [`START_EDGE_SMALLEST`], in steps of `step` above it up to [`START_EDGE_LARGEST`]
/// and at the two ends of [`START_EDGE_NARROW_STRIP`], with [`SECOND_BASE_FILLET`] after it: both build at every radius
/// with a falling volume and the faces of [`START_EDGE_FACES`], and [`SECOND_BASE_FILLET`] fails cleanly at the radii of
/// [`START_EDGE_BELOW`].
fn sweep_start_edge(step: f64) {
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let test = part_test(SECOND_BASE_TEST);
    let (narrow_from, narrow_to) = START_EDGE_NARROW_STRIP;
    // Half a fine step beyond the bounds, to which they are known, so that the rounding of k · step does not decide.
    let half = START_EDGE_STEP / 2.0;
    let apart = |a: f64, b: f64| (a - b).abs() > half;
    let above = radii(step, START_EDGE_LARGEST)
        .into_iter()
        .filter(|&r| r > START_EDGE_SMALLEST + half && apart(r, narrow_from) && apart(r, narrow_to));
    let mut swept: Vec<f64> = [START_EDGE_SMALLEST, narrow_from, narrow_to]
        .into_iter()
        .chain(above)
        .collect();
    swept.sort_by(f64::total_cmp);
    let points = runner
        .sweep_fillet(&test, START_EDGE_FILLET, &swept)
        .expect("the part has the fillet");
    assert_builds_following(&points, 1, Volume::Falls);
    let (below, within, above) = START_EDGE_FACES;
    assert_faces(&points, |r| {
        if r < narrow_from - half {
            below
        } else if r < narrow_to + half {
            within
        } else {
            above
        }
    });
    let failed = runner
        .sweep_fillet(&test, START_EDGE_FILLET, &START_EDGE_BELOW)
        .expect("the part has the fillet");
    assert_fails_cleanly(&failed, 1, SECOND_BASE_FILLET);
}

#[test]
fn the_second_base_edge_rounds_after_a_start_edge_round_of_every_two_millimetres_up_to_a_hundred() {
    sweep_start_edge(START_EDGE_GATE_STEP);
}

#[test]
#[ignore = "runs about 15 minutes; cargo test -p pm-testing --test sweeps -- --ignored"]
fn the_second_base_edge_rounds_after_a_start_edge_round_of_every_quarter_millimetre_up_to_a_hundred() {
    sweep_start_edge(START_EDGE_STEP);
}

/// The round of the rim of a wall lower than the radius, by default: the ball rolls along the foot of the wall.
const WALL_TEST: &str = "fillet/rim-of-a-wall-on-a-plate-rounded-beyond-its-height-r10";

/// The same round keeping every overflowed edge.
const WALL_KEEPING_THE_EDGE_TEST: &str =
    "fillet/rim-of-a-wall-on-a-plate-rounded-beyond-its-height-r10-keeping-the-edge";

/// The step of the sweeps of the round of the rim of the wall, in mm: half a millimetre, fine enough to see a decision
/// that tips between neighbouring radii, and the 28 radii of a sweep stay within a second.
const WALL_STEP: f64 = 0.5;

/// The smallest radius of the sweeps of the round of the rim of the wall: half a step above the height of the wall, 6,
/// up to which the round fits on the wall and overflows nothing.
const WALL_SMALLEST: f64 = 6.5;

/// The largest radius of the sweeps of the round of the rim of the wall: 20, three times the height of the wall and
/// beyond the radius at which the round takes the whole top of the wall ([`WALL_TOP_GONE`]).
const WALL_LARGEST: f64 = 20.0;

/// The radius from which the round of the rim of the wall takes its whole top: its contact line on the top lies at
/// x = √(r² − (r − h)²) from the face of the wall, h = 6 the height, and reaches the far side of the wall, 14, at
/// r = (14² + 6²) / 12 = 19.33. Beyond it the face behind the far rim of the top cuts the round, and the top is gone.
const WALL_TOP_GONE: f64 = 232.0 / 12.0;

/// The faces of the body with the round of the rim of the wall while the top stays, and once the round takes it.
const WALL_FACES: (u32, u32) = (10, 9);

/// The radii of the sweeps of the round of the rim of the wall, from [`WALL_SMALLEST`] to [`WALL_LARGEST`] in steps of
/// [`WALL_STEP`].
fn wall_radii() -> Vec<f64> {
    radii(WALL_STEP, WALL_LARGEST)
        .into_iter()
        .filter(|&r| r > WALL_SMALLEST - WALL_STEP / 2.0)
        .collect()
}

/// Sweeps the round of the rim of the wall of the test `test` over [`wall_radii`]: it builds at every radius with a
/// falling volume and the faces of [`WALL_FACES`].
fn sweep_wall(test: &str) {
    let points = TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_fillet(&part_test(test), "Fillet 1", &wall_radii())
        .expect("the part has the fillet");
    assert_builds_following(&points, 1, Volume::Falls);
    let (kept, gone) = WALL_FACES;
    assert_faces(&points, |r| if r < WALL_TOP_GONE { kept } else { gone });
}

#[test]
fn the_round_of_the_rim_of_a_wall_lower_than_the_radius_rolls_along_its_foot_at_every_radius() {
    sweep_wall(WALL_TEST);
}

#[test]
fn the_round_of_the_rim_of_a_wall_lower_than_the_radius_keeping_the_edges_fails_where_it_takes_the_whole_top() {
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let test = part_test(WALL_KEEPING_THE_EDGE_TEST);
    let (stays, gone): (Vec<f64>, Vec<f64>) = wall_radii().into_iter().partition(|&r| r < WALL_TOP_GONE);
    let points = runner
        .sweep_fillet(&test, "Fillet 1", &stays)
        .expect("the part has the fillet");
    assert_builds_following(&points, 1, Volume::Falls);
    assert_faces(&points, |_| WALL_FACES.0);
    let points = runner
        .sweep_fillet(&test, "Fillet 1", &gone)
        .expect("the part has the fillet");
    assert_fails_cleanly(&points, 1, "Fillet 1");
}

/// The same round keeping the surface: it runs on along the continuation of the face of the wall, cut off by the plate.
const WALL_KEEPING_THE_SURFACE_TEST: &str =
    "fillet/rim-of-a-wall-on-a-plate-rounded-beyond-its-height-r10-keeping-the-surface";

/// The thickness of the wall, the width of its top: keeping the surface, the contact line of the round on the top lies
/// at x = r from the face of the wall, at the far rim for this radius, where the top goes. Beyond it the contact lines
/// on both faces lie beyond them, the ball touches the wall nowhere, and the round fails as too big.
const WALL_THICKNESS: f64 = 14.0;

#[test]
fn the_round_of_the_rim_of_a_wall_lower_than_the_radius_keeping_the_surface_builds_up_to_the_thickness_of_the_wall() {
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let test = part_test(WALL_KEEPING_THE_SURFACE_TEST);
    let (fits, beyond): (Vec<f64>, Vec<f64>) = wall_radii()
        .into_iter()
        .partition(|&r| r < WALL_THICKNESS + WALL_STEP / 2.0);
    let points = runner
        .sweep_fillet(&test, "Fillet 1", &fits)
        .expect("the part has the fillet");
    assert_builds_following(&points, 1, Volume::Falls);
    let (kept, gone) = WALL_FACES;
    assert_faces(&points, |r| {
        if r < WALL_THICKNESS - WALL_STEP / 2.0 {
            kept
        } else {
            gone
        }
    });
    let failed = runner
        .sweep_fillet(&test, "Fillet 1", &beyond)
        .expect("the part has the fillet");
    assert_fails_cleanly(&failed, 1, "Fillet 1");
    assert!(
        failed.iter().all(
            |p| matches!(&p.outcome, TestOutcome::FeatureFailed { error, .. } if error == "Operation.Blend.TooBig")
        ),
        "{:?}",
        failed.iter().map(|p| &p.outcome).collect::<Vec<_>>()
    );
}

/// The round of the foot of a round boss standing near the rim of a block, by default: the ball rolls along the rim
/// where the round runs past it.
const BOSS_TEST: &str = "fillet/foot-of-a-round-boss-near-the-rim-of-a-block-r8";

/// The same round keeping every overflowed edge.
const BOSS_KEEPING_THE_EDGE_TEST: &str = "fillet/foot-of-a-round-boss-near-the-rim-of-a-block-r8-keeping-the-edge";

/// The same round keeping the surface: the side of the block grows up to the round where it runs past the rim.
const BOSS_KEEPING_THE_SURFACE_TEST: &str =
    "fillet/foot-of-a-round-boss-near-the-rim-of-a-block-r8-keeping-the-surface";

/// The step of the sweeps of the round of the foot of the boss, in mm: half a millimetre, as for the wall
/// ([`WALL_STEP`]).
const BOSS_STEP: f64 = 0.5;

/// The distance of the boss from the rim of the block: up to this radius the round keeps within the top of the block,
/// at it its contact curve touches the rim, beyond it the round runs past the rim.
const BOSS_FROM_RIM: f64 = 5.0;

/// The largest radius of the sweeps of the round of the foot of the boss: 14, nearly the radius of the boss, 15, and
/// 9 beyond the rim.
const BOSS_LARGEST: f64 = 14.0;

/// The faces of the body with the round of the foot of the boss: its eight and the torus, and the face of the ball on
/// the rim where it keeps the rim beyond [`BOSS_FROM_RIM`].
const BOSS_FACES: (u32, u32) = (9, 10);

/// The radii of the sweeps of the round of the foot of the boss, from [`BOSS_FROM_RIM`], where the contact curve
/// touches the rim, to [`BOSS_LARGEST`] in steps of [`BOSS_STEP`].
fn boss_radii() -> Vec<f64> {
    radii(BOSS_STEP, BOSS_LARGEST)
        .into_iter()
        .filter(|&r| r > BOSS_FROM_RIM - BOSS_STEP / 2.0)
        .collect()
}

/// Sweeps the round of the foot of the boss of the test `test` over [`boss_radii`]: it builds at every radius with a
/// rising volume, with `faces(radius)` faces.
fn sweep_boss(test: &str, faces: impl Fn(f64) -> u32) {
    let points = TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_fillet(&part_test(test), "Fillet 1", &boss_radii())
        .expect("the part has the fillet");
    assert_builds_following(&points, 1, Volume::Rises);
    assert_faces(&points, faces);
}

/// The faces of the round of the foot of the boss that keeps the rim: those of the torus alone up to where the contact
/// curve touches the rim, half a step beyond it the face of the ball on the rim as well.
fn boss_faces_keeping_the_rim(r: f64) -> u32 {
    let (within, beyond) = BOSS_FACES;
    if r < BOSS_FROM_RIM + BOSS_STEP / 2.0 {
        within
    } else {
        beyond
    }
}

#[test]
fn the_round_of_the_foot_of_a_boss_near_the_rim_of_a_block_rolls_along_the_rim_at_every_radius() {
    sweep_boss(BOSS_TEST, boss_faces_keeping_the_rim);
}

#[test]
fn the_round_of_the_foot_of_a_boss_near_the_rim_of_a_block_keeping_the_edges_rolls_along_the_rim_at_every_radius() {
    sweep_boss(BOSS_KEEPING_THE_EDGE_TEST, boss_faces_keeping_the_rim);
}

#[test]
fn the_round_of_the_foot_of_a_boss_near_the_rim_of_a_block_keeping_the_surface_runs_past_the_rim_at_every_radius() {
    sweep_boss(BOSS_KEEPING_THE_SURFACE_TEST, |_| BOSS_FACES.0);
}

/// The radius of the cylinder of the sweep of a line across it (C3 of the plan of the intersections), in mm.
const LINE_SWEEP_RADIUS: f64 = 10.0;

/// The tolerance of the sweep of a line across a cylinder: the linear resolution, the tolerance of most intersections.
const LINE_SWEEP_TOL: f64 = pm_numerics::LINEAR_RESOLUTION;

/// The steps of the depth of the sweep of a line across a cylinder to each side of zero, each a quarter of the
/// tolerance: from −100 τ to 100 τ.
const LINE_SWEEP_STEPS: i32 = 400;

/// What a line across the cylinder gives at a depth: nothing, one touch or two crossings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Meeting {
    Apart,
    Touch,
    Crossings,
}

/// The line y = r − d along x over x ∈ [−5, 5], z = 0, against the cylinder of radius r about z, in three ways: as a
/// NURBS curve of degree 1 against the cylinder (the band of the curve against a surface with a signed distance), as a
/// line against the quarter of the cylinder from π/4 to 3π/4 as one rational Bézier patch (the general way on patches),
/// and as a line against the cylinder (the closed form); each with what it gives, checked against the closed forms of
/// the places: the touch at (0, r, 0), the crossings at x = ±√(r² − (r − d)²).
fn line_across_a_cylinder(d: f64) -> [(&'static str, Meeting); 3] {
    use std::f64::consts::{FRAC_1_SQRT_2, TAU};
    use std::sync::Arc;

    use pm_geometric_algorithms::Contact;
    use pm_geometric_algorithms::prelude::*;
    use pm_geometry::{Curve, Cylinder, Frame, KnotVector, Line, NurbsCurve, NurbsSurface, Surface};
    use pm_numerics::{Box2, Vec2, Vec3, sqrt};

    let (r, tol) = (LINE_SWEEP_RADIUS, LINE_SWEEP_TOL);
    let y = r - d;
    let (a, b) = (Vec3::new(-5.0, y, 0.0), Vec3::new(5.0, y, 0.0));
    let length = a.dist(b);
    let knots = KnotVector::new(1, vec![0.0, 0.0, length, length], false).expect("knots");
    let nurbs = Curve::Nurbs(Arc::new(
        NurbsCurve::new(Arc::new(knots), vec![a, b], Vec::new()).expect("regular"),
    ));
    let line = Curve::Line(Line::new(a, Vec3::X));
    let axes = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let cylinder = Surface::Cylinder(Cylinder::new(axes, r));
    let quarter = {
        let quadratic = Arc::new(KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("knots"));
        let linear = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("knots"));
        let h = r * FRAC_1_SQRT_2;
        let arc = [
            Vec3::new(h, h, 0.0),
            Vec3::new(0.0, 2.0 * h, 0.0),
            Vec3::new(-h, h, 0.0),
        ];
        let (mut points, mut weights) = (Vec::new(), Vec::new());
        // The points row by row along v, u the outer index.
        for (k, p) in arc.iter().enumerate() {
            for z in [-10.0, 10.0] {
                points.push(*p + Vec3::Z * z);
                weights.push(if k == 1 { FRAC_1_SQRT_2 } else { 1.0 });
            }
        }
        Surface::Nurbs(Arc::new(
            NurbsSurface::new(quadratic, linear, points, weights).expect("a patch"),
        ))
    };
    let turn = Box2::new(Vec2::new(0.0, -20.0), Vec2::new(TAU, 20.0));
    let unit = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
    let ways = [
        ("band", &nurbs, &cylinder, turn),
        ("patches", &line, &quarter, unit),
        ("closed form", &line, &cylinder, turn),
    ];
    ways.map(|(way, curve, surface, uv)| {
        let x = curve
            .intersect_surface(surface, 0.0, length, uv, tol)
            .unwrap_or_else(|e| panic!("{way} at d = {d}: fails with {e:?}"));
        assert!(x.sections.is_empty(), "{way} at d = {d}: {x:?}");
        let meeting = match x.points.as_slice() {
            [] => Meeting::Apart,
            [p] if p.contact == Contact::Tangential => {
                assert!(
                    p.position.dist(Vec3::new(0.0, y, 0.0)) <= tol,
                    "{way} at d = {d}: {x:?}"
                );
                Meeting::Touch
            }
            [p, q] if p.contact == Contact::Transversal && q.contact == Contact::Transversal => {
                let half = sqrt(r * r - y * y);
                for (point, x) in [(p, -half), (q, half)] {
                    assert!(
                        point.position.dist(Vec3::new(x, y, 0.0)) <= tol,
                        "{way} at d = {d}: {x:?}"
                    );
                }
                Meeting::Crossings
            }
            _ => panic!("{way} at d = {d}: {x:?}"),
        };
        (way, meeting)
    })
}

#[test]
fn a_line_near_a_cylinder_patch_is_apart_then_touches_then_crosses_twice() {
    // C3: the depth d of the line into the cylinder from −100 τ to 100 τ in steps of τ / 4: below −τ nothing, within τ
    // (its bounds included) one touch, beyond τ two crossings, in each of the three ways; so each way changes twice.
    let tol = LINE_SWEEP_TOL;
    let mut seen: Vec<[(&str, Meeting); 3]> = Vec::new();
    for k in -LINE_SWEEP_STEPS..=LINE_SWEEP_STEPS {
        let d = f64::from(k) * tol / 4.0;
        let found = line_across_a_cylinder(d);
        let expected = if k < -4 {
            Meeting::Apart
        } else if k <= 4 {
            Meeting::Touch
        } else {
            Meeting::Crossings
        };
        for (way, meeting) in found {
            assert_eq!(meeting, expected, "{way} at d = {d} ({k} steps)");
        }
        seen.push(found);
    }
    for w in 0..3 {
        let changes = seen.windows(2).filter(|s| s[0][w].1 != s[1][w].1).count();
        assert_eq!(changes, 2, "{}", seen[0][w].0);
    }
}

/// The test of bug report 2026-11-09-021225 at r = 49, whose parameter lines of the guided loft run along the plane of
/// the top of the extrusion within the tolerance over long stretches (C4 of the plan of the intersections).
const PARAMETER_LINE_TEST: &str = "bugs/report-021225-fillet-r49-of-the-top-of-an-extrusion-beside-a-guided-loft";

/// The most projections one intersection of a curve on the guided loft with the plane takes in
/// [`PARAMETER_LINE_TEST`]: 32, the budget of the test, about ten percent above the most measured (25), where the
/// isolation by a Lipschitz constant ran to its limit of 65,536 parts on these lines before the general way decided
/// them.
const PARAMETER_LINE_PROJECTIONS: u64 = 32;

#[test]
fn the_parameter_lines_within_the_tolerance_of_a_plane_are_decided_as_a_whole() {
    // C4: in the part of the bug report, the parameter lines at the rims of the faces of the guided loft that run within
    // the tolerance of the plane of a face are one section over their whole range against it, with no point, and are
    // decided without the isolation by a Lipschitz constant (no part of it counted); every call of a curve on the
    // guided loft against a plane takes a few projections. A curve on a surface takes the probes, as the band leaves
    // it to them until the surfaces answer for the curves they carry; with the band, measured on these lines with the
    // bounds of the guided loft by the operator norm of its motion and its regions widened to one side of a line, each
    // is decided in 63 parts and 1.3 to 3.8 ms on a loaded machine (before those, 377 parts and 13 ms).
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let test = part_test(PARAMETER_LINE_TEST);
    let part = runner.regenerated(&test).expect("the part regenerates");
    let mut lines = 0;
    for at in 0..=part.features().len() {
        let Some(state) = part.state_before(at) else {
            continue;
        };
        let world = state.world();
        let faces: Vec<_> = world.faces().iter().map(|(id, _)| world.face(id)).collect();
        let planes: Vec<_> = faces
            .iter()
            .filter(|f| matches!(f.surface(), Surface::Plane(_)))
            .map(|f| f.surface())
            .collect();
        for face in faces.iter().filter(|f| matches!(f.surface(), Surface::GuidedLoft(_))) {
            let Some(uv) = face.lanes().map(|lane| lane.uv_box()).reduce(|a, b| a.union(&b)) else {
                continue;
            };
            for (line, t0, t1) in rim_lines(face.surface(), uv) {
                for &plane in &planes {
                    let implicit = plane.implicit().expect("a plane has a signed distance");
                    let within = (0..=PARAMETER_LINE_SAMPLES).all(|k| {
                        let t = t0 + (t1 - t0) * k as f64 / PARAMETER_LINE_SAMPLES as f64;
                        implicit.signed_distance(line.eval(t)).0.abs() <= LINEAR_RESOLUTION
                    });
                    if !within {
                        continue;
                    }
                    lines += 1;
                    let wide = Box2::new(
                        Vec2::new(-MODEL_EXTENT, -MODEL_EXTENT),
                        Vec2::new(MODEL_EXTENT, MODEL_EXTENT),
                    );
                    let (x, record) = pm_trace::Trace::record(
                        pm_trace::TraceLevel::Spans,
                        "C4".to_string(),
                        pm_trace::monotonic_clock,
                        || line.intersect_surface(plane, t0, t1, wide, LINEAR_RESOLUTION),
                    );
                    let x = x.expect("decided");
                    assert!(x.points.is_empty(), "at feature {at}: {x:?}");
                    assert_eq!(x.sections.len(), 1, "at feature {at}: {x:?}");
                    assert!(
                        x.sections[0].t0 == t0 && x.sections[0].t1 == t1,
                        "at feature {at}: {x:?}"
                    );
                    let isolated = record
                        .expect("recorded")
                        .counters
                        .get(pm_trace::Counter::IsolationParts);
                    assert_eq!(
                        isolated, 0,
                        "at feature {at}: the line is isolated over {isolated} parts"
                    );
                }
            }
        }
    }
    assert!(
        lines > 0,
        "the guided loft has parameter lines within the tolerance of a plane"
    );
    // The lines on the guided loft meet the planes in the Booleans of the part; a Fillet asks curves on its blend
    // surfaces against the planes of its supports (the rims of its pieces), which are of the same kinds and no lines
    // of the loft.
    let calls = runner.calls(&test).expect("the part regenerates");
    let general: Vec<_> = calls
        .iter()
        .filter(|c| c.objects == ["Surface", "Plane"] && c.way.is_some() && !c.feature.starts_with("Fillet"))
        .collect();
    assert!(
        !general.is_empty(),
        "the lines on the guided loft against the plane take the general way"
    );
    for call in general {
        let projections = call.counters.get(pm_trace::Counter::Projections);
        assert!(
            projections <= PARAMETER_LINE_PROJECTIONS,
            "{} in {}: {projections} projections, {:?}",
            call.feature,
            call.test,
            call.counters
        );
    }
}

/// The samples along a parameter line at which [`the_parameter_lines_within_the_tolerance_of_a_plane_are_decided_as_a_whole`]
/// asks whether it lies within the tolerance of a plane: 64, enough to tell a line along the plane from one that
/// leaves it within a face.
const PARAMETER_LINE_SAMPLES: usize = 64;

/// The four parameter lines of `surface` at the rims of the box `uv`, each as a curve on the surface with its range:
/// u = const along v and v = const along u, the parameter that of the line.
fn rim_lines(surface: &Surface, uv: Box2) -> Vec<(Curve, f64, f64)> {
    let line = |origin: Vec2, direction: Vec2| {
        Curve::Surface(Arc::new(SurfaceCurve::new(
            surface.clone(),
            PCurve::Line2(Line2::new(origin, direction)),
        )))
    };
    vec![
        (line(Vec2::new(uv.min.x, 0.0), Vec2::new(0.0, 1.0)), uv.min.y, uv.max.y),
        (line(Vec2::new(uv.max.x, 0.0), Vec2::new(0.0, 1.0)), uv.min.y, uv.max.y),
        (line(Vec2::new(0.0, uv.min.y), Vec2::new(1.0, 0.0)), uv.min.x, uv.max.x),
        (line(Vec2::new(0.0, uv.max.y), Vec2::new(1.0, 0.0)), uv.min.x, uv.max.x),
    ]
}
