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
use pm_numerics::{Box2, LINEAR_RESOLUTION, MODEL_EXTENT, SplitMix64, Vec2, acos, asin, gauss_legendre, sin, sqrt};
use pm_protocol::testing::TestOutcome;
use pm_testing::{MASS_TARGET, PartTest, SweepPoint, TestRunner, Timing, repository_parts};

/// The radii of the sweep of the rounds at the foot of the D-shaped boss on the rounded block: from a quarter of the
/// radius of the bug report up to just below the height of the boss, 10, the largest radius a round of its foot can
/// have without running over its top edge.
const FOOT_RADII: [f64; 13] = [0.4, 0.75, 1.0, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.5];

/// Radii of the same rounds from the height of the boss, 10, up to about the radius of the arc of its outline, 13.3.
const FOOT_RADII_ABOVE_THE_BOSS: [f64; 5] = [10.0, 10.5, 11.0, 12.0, 13.0];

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

/// The absolute accuracy of a volume measured on the first Body of a sweep point.
fn volume_accuracy(point: &SweepPoint) -> f64 {
    let body = &point.bodies[0];
    let diagonal = sqrt(
        (0..3)
            .map(|k| {
                let side = body.max[k] - body.min[k];
                side * side
            })
            .sum::<f64>(),
    );
    MASS_TARGET * diagonal * diagonal * diagonal
}

/// Sample only the trimmed part of the last sheet. Eighty intervals resolve the short
/// return across the narrow opening and include the symmetry line of the larger fill.
fn sampled_fill(name: &str) -> Vec<(pm_numerics::Vec3, f64)> {
    use pm_face_algorithms::{Containment, prelude::*};
    use pm_geometry::SurfaceEval;
    const INTERVALS: usize = 80;
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let part = runner.regenerated(&part_test(name)).expect("the fill builds");
    let model = part.current();
    let sheet = model
        .world()
        .body(*model.bodies().last().expect("the fill adds a sheet"));
    let face = sheet.faces().next().expect("one filled Face");
    let Surface::Nurbs(s) = face.surface() else {
        panic!("a NURBS fill")
    };
    let r = s.knot_range();
    let mut samples = Vec::new();
    for i in 0..=INTERVALS {
        for j in 0..=INTERVALS {
            let u = r.min.x + (r.max.x - r.min.x) * (i as f64 / INTERVALS as f64);
            let v = r.min.y + (r.max.y - r.min.y) * (j as f64 / INTERVALS as f64);
            if face.classify(Vec2::new(u, v)) == Containment::Outside {
                continue;
            }
            let d = face.surface().derivatives(u, v, 2);
            let k = d.fundamental_forms().expect("regular sheet").principal();
            samples.push((d.at(0, 0), k.k1.abs().max(k.k2.abs())));
        }
    }
    assert!(!samples.is_empty());
    samples
}

/// The guide bows outward from the common x of the two ends of the rim.
/// A half-strength pull should leave the middle between the chord and the guide.
#[test]
fn the_reflex_corner_does_not_pull_the_sheet_past_its_arc_guide() {
    use pm_numerics::Vec3;
    const CHORD: f64 = 81.663_874_365_782_09;
    const CROWN: f64 = 84.143_114_645_868_7;
    const HALF_HEIGHT: f64 = 17.5;
    let at_middle = |name| {
        let fill = sampled_fill(name);
        let middle = Vec3::new(CHORD, 0., HALF_HEIGHT);
        let mut nearest = f64::INFINITY;
        let mut x = CHORD;
        for (p, _) in fill {
            assert!(p.x <= CROWN + LINEAR_RESOLUTION, "{p:?}");
            let d = (p - middle).perpendicular_to(Vec3::X).length();
            if d < nearest {
                nearest = d;
                x = p.x;
            }
        }
        assert!(x > CHORD && x < CROWN, "x = {x}");
        x
    };
    let half = at_middle("bugs/fill-a-symmetric-rim-with-a-reentrant-corner-and-an-arc-guide");
    let full = at_middle("meownurbs/a-g0-fill-of-a-nose-leaves-the-apex-of-its-v-rim-outward");
    assert!(full > half, "the middle must approach the guide as its pull increases");
}

/// The return is about 0.017 mm long. Its sharp turn must stay local. Over
/// the patch the RMS curvature should be below that of a half-millimetre bend,
/// the length scale of the next shortest boundary piece.
#[test]
fn the_short_return_does_not_twist_the_whole_fill() {
    const BEND_RADIUS: f64 = 0.5;
    let fill = sampled_fill("bugs/fill-a-narrow-opening-with-a-short-return-at-the-corner");
    let mean_square = fill.iter().map(|(_, k)| k * k).sum::<f64>() / fill.len() as f64;
    assert!(
        sqrt(mean_square) * BEND_RADIUS < 1.,
        "RMS curvature {}",
        sqrt(mean_square)
    );
}

/// The split rim and the gap beside the adjoining Edge describe the same
/// opening. Its boundary heights lie between 60.20 and 64.77 mm. Even when
/// the gap has to be found, the patch must stay within the enclosing whole
/// millimetres of the boundary.
#[test]
fn closing_the_gap_beside_a_split_arc_keeps_the_patch_between_the_rim_heights() {
    const RIM_HEIGHTS: std::ops::RangeInclusive<f64> = 60.0..=65.0;
    for name in [
        "bugs/fill-a-sliver-beside-a-split-arc",
        "bugs/fill-to-an-interior-point-on-an-edge",
    ] {
        for (p, _) in sampled_fill(name) {
            assert!(RIM_HEIGHTS.contains(&p.z), "{name} at {p:?}");
        }
    }
}

/// The half-turn reference selects one winding Edge after the twist changes. A round
/// and a chamfer of this Edge each leave just two closed rims. On a notch the larger
/// round passes the side Edge and consumes one more Face.
#[test]
fn the_two_places_of_a_square_rings_side_edge_stay_distinct_as_the_round_grows() {
    const SIZES: [f64; 5] = [1., 10., 30., 40., 50.];
    const CHAMFER: usize = 3;
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let fillet = part_test("bugs/round-of-the-side-edge-of-a-square-twisted-by-a-quarter-turn");
    let chamfer = part_test("bugs/chamfer-of-the-side-edge-of-a-square-twisted-by-a-quarter-turn");
    let notch = part_test("bugs/round-of-an-edge-of-a-notch-into-a-square-ring-twisted-by-a-quarter-turn");
    let side = runner
        .sweep_fillet(&fillet, "Fillet 3", &SIZES)
        .expect("round on the side");
    let bevel = runner
        .sweep_file(&chamfer, &SIZES, |file, width| {
            file["features"][CHAMFER]["sets"][0]["measure"]["width"] = serde_json::json!(width);
        })
        .expect("chamfer on the side");
    let across = runner
        .sweep_fillet(&notch, "Fillet 3", &SIZES)
        .expect("round across the notch");
    for series in [&side, &bevel, &across] {
        assert_builds_following(series, 1, Volume::Falls);
    }
    let topology = |p: &SweepPoint| {
        let b = &p.bodies[0];
        (b.faces, b.edges, b.vertices, b.genus)
    };
    for (a, b) in side.iter().zip(&bevel) {
        assert_eq!(topology(a), (2, 2, 0, 1), "radius {}", a.value);
        assert_eq!(topology(b), topology(a), "width {}", b.value);
        assert!(a.bodies[0].volume > b.bodies[0].volume);
    }
    for p in &across {
        let expected = if p.value <= 30. { (8, 24, 16, 1) } else { (7, 21, 14, 1) };
        assert_eq!(topology(p), expected, "radius {}", p.value);
    }
}

/// The post touches the two straight sides of the plate. The contact on the plate
/// first crosses the curved rim and then clears it altogether as the radius grows.
#[test]
fn the_rounded_foot_of_a_post_keeps_both_tangent_walls() {
    const RADII: [f64; 7] = [0.25, 0.5, 1., 3., 6., 7., 8.];
    const FOOT: usize = 30;
    let test = part_test("bugs/round-the-foot-of-a-post-tangent-to-a-rounded-plate");
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let sweep = runner
        .sweep_fillet(&test, "Fillet 12", &RADII)
        .expect("round on the post");
    let surface = runner
        .sweep_file(&test, &RADII, |file, radius| {
            let foot = &mut file["features"][FOOT];
            foot["overflow"] = serde_json::json!("KeepSurface");
            foot["sets"][0]["radius"] = serde_json::json!(radius);
        })
        .expect("round on the extended plate");
    for series in [&sweep, &surface] {
        assert_builds_following(series, 1, Volume::Rises);
    }
    for (a, b) in sweep.iter().zip(surface) {
        assert_eq!(a.bodies, b.bodies, "radius {}", a.value);
    }
}

/// The round on the plate runs out where the post touches its side. At the nominal
/// radius its five patches meet the rim in a single Vertex and leave the holes open.
#[test]
fn the_round_on_the_plate_runs_out_below_the_foot_of_the_post() {
    const RADII: [f64; 11] = [0.1, 0.5, 0.69, 0.75, 0.81, 0.99, 1., 1.01, 2., 3., 5.];
    const RIM: usize = 31;
    const NOMINAL_VOLUME: f64 = 632_268.235_167_264;
    let test = part_test("bugs/round-the-foot-of-a-post-tangent-to-a-rounded-plate");
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let sweep = runner
        .sweep_file(&test, &RADII, |file, radius| {
            file["rollback"] = serde_json::json!(RIM + 1);
            file["features"][RIM]["sets"][0]["radius"] = serde_json::json!(radius);
        })
        .expect("round on the rim");
    assert_builds_following(&sweep, 1, Volume::Falls);
    let nominal = sweep.iter().find(|p| p.value == 1.).expect("nominal radius");
    let body = &nominal.bodies[0];
    assert_eq!((body.faces, body.edges, body.vertices, body.genus), (92, 236, 143, 3));
    assert!((body.volume - NOMINAL_VOLUME).abs() <= volume_accuracy(nominal));
}

/// The raised wedge fills a fraction d / h of the span at depth d from the crest.
/// Only the remainder loses the area between the original corner and the circular arc.
#[test]
fn the_ridge_of_a_wedge_reaches_the_opposite_contact_at_a_joint() {
    use pm_numerics::acos;
    const RADII: [f64; 7] = [0.1, 0.5, 1.0, 2.0, 3.0, 5.0, 6.4];
    // Half spans of the base, its thickness, rib height, rib width and outer top coordinate, in mm.
    let (x, y, base) = (88.17264747917488, 51.65014906981514, 10.);
    let (h, width, top) = (70., 11.928164798007234, 57.444916186619295);
    let offset = top - width;
    let original = 2. * y * (2. * x * base + h * (width + (x - top) / 2. + offset / 3.));
    // Unit radius. For a face retreating at slope m, the two contacts are separated
    // in depth by 1 + sin(angle). Integrate the removed width and its first moment.
    let m = offset / h;
    let normal = sqrt(1. + m * m);
    let (sine, cosine) = (m / normal, 1. / normal);
    let (d, a) = (1. + sine, m + normal);
    let segment = (sine * cosine + acos(-sine)) / 2.;
    let area = a * d - m * d * d / 2. - segment;
    let moment = a * d * d / 2. - m * d * d * d / 3. - segment + cosine * cosine * cosine / 3.;

    let test = part_test("bugs/round-a-top-edge-across-the-ridge-of-a-wedge");
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let first = runner.sweep_fillet(&test, "Fillet 3", &RADII).expect("first guide");
    // Select the other member of the split Edge group on the opposite side of the ridge.
    const GUIDE: usize = 83;
    const GROUP: usize = 4;
    let other = runner
        .sweep_file(&test, &RADII, |file, r| {
            file["names"][GUIDE]["link"]["key"] = file["groups"][GROUP]["keys"][1].clone();
            file["features"][6]["sets"][0]["radius"] = serde_json::json!(r);
        })
        .expect("second guide");
    for series in [&first, &other] {
        assert_builds_following(series, 1, Volume::Falls);
        for p in series {
            let r = p.value;
            let expected = original - 2. * y * r * r * (area - r * moment / h);
            let body = &p.bodies[0];
            assert_eq!(body.faces, 14);
            assert!(body.solid && body.shells == 1 && body.genus == 0);
            assert!((body.volume - expected).abs() <= volume_accuracy(p), "r = {r}");
        }
    }
}

/// Two triangular prisms cross at their crests. At depth d the original
/// arms have half widths ud and vd. The perpendicular crest stays sharp,
/// so only the width outside |x| <= ud contributes to the removed volume.
#[test]
fn the_two_halves_of_each_wall_on_a_crossed_roof_grow_as_one() {
    use pm_face_algorithms::{Containment3, prelude::*};
    use pm_numerics::{Vec3, acos};
    let test = part_test("fillet/one-ridge-of-two-crossed-roofs");
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let sweep = runner
        .sweep_fillet(&test, "Fillet 1", &[0.1, 0.5, 1.5, 3., 10.])
        .expect("radii along the ridge");
    assert_builds_following(&sweep, 1, Volume::Falls);
    // Half spans and common height from the two sketches, in mm.
    let (a, b, h) = (25., 37.40204732409815, 77.48537173152648);
    let (u, v) = (a / h, b / h);
    let sine = v / sqrt(1. + v * v);
    let original = 8. * a * b * h / 3.;
    for p in &sweep {
        let r = p.value;
        let centre = r / sine;
        let depth = centre - r * sine;
        let z = v * depth;
        // Area of the circular segment above the spring and its first
        // moment about the centre, on one side of the symmetry plane.
        let area = (r * r * acos(sine) - r * sine * z) / 2.;
        let moment = z * z * z / 3.;
        let cap = (a - u * centre) * area + u * moment;
        let wedge = v * depth * depth * (a / 2. - u * depth / 3.);
        let expected = original - 4. * (wedge - cap);
        let body = &p.bodies[0];
        assert_eq!(body.faces, 13);
        assert!(body.solid && body.shells == 1 && body.genus == 0);
        assert!((body.volume - expected).abs() <= volume_accuracy(p), "r = {r}");
    }
    // Opposite pick. The other half of the same Edge is bounded by the
    // far cap and its two adjacent slopes in the fixture's name table.
    let pair = runner
        .sweep_file(&test, &[0., 1.], |file, reverse| {
            if reverse > 0. {
                file["names"][49]["link"]["key"]["evidence"]["names"] = serde_json::json!([42, 47, 48]);
            }
        })
        .expect("both directions of propagation");
    assert_material_within_resolution(&pair, 0);
    assert_eq!(pair[0].bodies[0].face_names, pair[1].bodies[0].face_names);
    let part = runner.regenerated(&test).expect("crossed roofs");
    let result = part.current();
    let body = result.world().body(result.bodies()[0]);
    // The highest points of the two arcs are at the same height as
    // the crown of the cylinder. At half that depth only the intact
    // perpendicular roof remains.
    let radius = 1.5;
    let rise = radius * (1. / sine - 1.);
    for sign in [-1., 1.] {
        let tip = Vec3::new(sign * u * rise, h - rise, 0.);
        assert!(
            body.edges().any(|e| e.middle().coincides(tip, LINEAR_RESOLUTION)),
            "{tip:?}"
        );
        let d = rise / 2.;
        for (x, expected) in [(u * d / 2., Containment3::Inside), (u * d * 2., Containment3::Outside)] {
            let at = Vec3::new(sign * x, h - d, 0.);
            assert_eq!(body.classify(at, None), expected, "{at:?}");
        }
    }
}

/// The turns between the three straight portions lose their old end
/// planes at 4 mm. At 8 mm each centre path contracts to one point.
#[test]
fn the_two_turns_on_the_pivot_follow_the_shifted_contacts() {
    use pm_numerics::Vec3;
    let test = part_test("fillet/pivot-with-two-turns-between-shifted-straight-runs");
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let sweep = runner
        .sweep_fillet(&test, "Fillet 2", &[3.0, 3.98, 4.0, 4.02, 7.96, 7.99, 8.0, 8.01])
        .expect("five connected rolls");
    let (built, larger) = sweep.split_at(sweep.len() - 1);
    assert_builds_following(built, 1, Volume::Falls);
    assert_fails_cleanly(larger, 1, "Fillet 2");
    let part = runner.regenerated(&test).expect("a pivot with two turns");
    let model = part.current();
    let body = model.world().body(model.bodies()[0]);
    let mut ends = Vec::new();
    for face in body.faces() {
        if let Surface::Blend(fit) = face.surface() {
            let (lo, hi) = fit.range();
            ends.extend([lo, hi].map(|t| fit.circle(t).centre));
        }
    }
    // Centres from the intersections of the plane and the two
    // adjacent wall offsets with the displaced tangency lines.
    assert_eq!(ends.len(), 4);
    for sign in [-1., 1.] {
        for (x, z) in [(26.21287557, 26.17823456), (26.17823456, 26.21287557)] {
            let centre = Vec3::new(-x, 7.96, sign * z);
            assert!(
                ends.iter().any(|p| p.coincides(centre, LINEAR_RESOLUTION)),
                "{centre:?} {ends:?}"
            );
        }
    }
}

/// The tangent-plane section of the original rim stops being an ordered coordinate at the high
/// tip. Across the turn, compare against the outward flux on the cylinder, plane and circular band.
#[test]
fn the_oblique_rim_rolls_through_the_turn_of_the_edge_projection() {
    let test = part_test("fillet/oblique-rim-rounded-through-the-turn-of-the-edge-projection");
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let turning_radius = 20.0 * (1.0 - sqrt(3.0) / 2.0);
    let sweep = runner
        .sweep_fillet(&test, "Fillet 1", &[2.0, turning_radius, 3.0])
        .expect("round on the ellipse");
    assert_builds_following(&sweep, 1, Volume::Falls);
    assert_faces(&sweep, |_| 4);
    for (point, expected) in sweep.iter().zip([250936.99212089, 250630.38775029, 250455.88153176]) {
        let volume = point.bodies[0].volume;
        assert!(
            (volume - expected).abs() <= volume_accuracy(point),
            "r = {}, V = {volume}",
            point.value
        );
    }
}

/// The round of the end of the block removes successive inward offsets of its end profile.
/// Compare the integral on both sides of the first cut of the pocket, including the volume
/// common to the round and the pocket, where the trim runs along the floor.
#[test]
fn the_end_round_removes_each_part_of_the_pocket_only_once() {
    use std::f64::consts::PI;

    // Dimensions of the block, the two lower rounds and the pocket in the top, in mm.
    let (width, length, height) = (55.9, 90.0, 25.0);
    let lower = 20.520815280171313;
    let (pocket_width, pocket_length, depth) = (53.3, 68.6, 3.8);
    let dx = 30.114778009802098 - 28.859491664171223;
    let dy = 45.84418070036918 - 44.65666518211364;
    let corner = 1.0 - PI / 4.0;
    let before = width * (length * height - 2.0 * corner * lower * lower) - pocket_width * pocket_length * depth;
    let limit = dx + dy + sqrt(2.0 * dx * dy);
    let test = part_test("fillet/round-of-the-corner-of-a-block-breaking-into-the-pocket-behind-it");
    let radii = [3.5, 4.16, 4.17, 4.5, 5.0, 6.0];
    let points = TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_fillet(&test, "Fillet 2", &radii)
        .expect("the outer round beside the pocket");
    assert_builds_following(&points, 1, Volume::Falls);
    for p in &points {
        let r = p.value;
        // An inward offset d loses (length + 2 height − 4 corner lower)d − πd²/2.
        // Over the round the integrals of d and d² are (1 − π/4)r² and (5/3 − π/2)r³.
        let removal = (length + 2.0 * height - 4.0 * corner * lower) * corner * r * r
            - PI / 2.0 * (5.0 / 3.0 - PI / 2.0) * r * r * r;
        let overlap = if r > limit {
            let (u, v) = (r - dx, r - dy);
            let area = |x: f64| v * x - (x * sqrt(r * r - x * x) + r * r * asin(x / r)) / 2.0;
            depth * (area(u) - area(sqrt(r * r - v * v)))
        } else {
            0.0
        };
        let expected = before - removal + overlap;
        assert!((p.bodies[0].volume - expected).abs() <= volume_accuracy(p), "r = {r}");
    }
}

/// The end circle reaches the two pairs of sides at 272.827 and 303.971 mm.
/// The surviving torus splits first into two and then into four disconnected
/// regions. Integrate the height 51 + min(145, r − √(r² − (r + b − ρ)²))
/// over the plate, with ρ the distance from the axis and b the radius of
/// the boss. Inside the end circle the height is 196 mm, including where
/// the radical is undefined. The last radius is below the loss of the
/// final four corners at 369.749 mm.
#[test]
fn the_end_of_the_boss_and_the_sides_of_the_plate_grow_to_each_other() {
    // Each entry gives the radius in mm, Face count and volume integral in mm³.
    let cases = [
        (272., 7, 6145634.311575704),
        (273., 8, 6152984.706606811),
        (282., 8, 6212842.345268128),
        (290., 8, 6257047.844873902),
        (303., 8, 6311440.865344197),
        (304., 10, 6314741.698765873),
        (305., 10, 6317920.375681031),
        (345., 10, 6379148.56489787),
        (369., 10, 6382634.532172061),
    ];
    let test = part_test("bugs/report-164534-round-r282-of-the-foot-of-a-boss-whose-two-overflows-meet");
    let sweep = TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_fillet(&test, "Fillet 1", &cases.map(|(radius, _, _)| radius))
        .expect("foot of the boss");
    assert_builds_following(&sweep, 1, Volume::Rises);
    assert_eq!(sweep.len(), cases.len());
    for (p, (radius, faces, v)) in sweep.iter().zip(cases) {
        let body = &p.bodies[0];
        assert_eq!(p.value, radius);
        assert_eq!(body.faces, faces, "r = {radius}");
        assert!((body.volume - v).abs() <= volume_accuracy(p), "r = {}", p.value);
        assert!(body.solid && body.shells == 1 && body.genus == 0);
    }
}

/// A propagated pick and an explicit selection of eight Edges must give
/// the same closed path, including the two ends of each open guide.
#[test]
fn the_ring_over_older_rounds_keeps_the_same_eight_transitions() {
    let test = part_test("fillet/closed-ring-over-eight-changes-of-support");
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let sweep = |edit: fn(&mut Vec<serde_json::Value>)| {
        runner
            .sweep_file(&test, &[0.5, 1.0, 1.5], |file, r| {
                let features = file["features"].as_array_mut().expect("feature list");
                let set = &mut features.last_mut().expect("last round")["sets"][0];
                set["size"] = r.into();
                edit(set["targets"].as_array_mut().expect("the ring"));
            })
            .expect("round on a closed chain")
    };
    let original = sweep(|_| {});
    assert_builds_following(&original, 1, Volume::Falls);
    assert_faces(&original, |_| 30);
    let reversed = sweep(|edges| edges.reverse());
    let propagated = sweep(|edges| edges.truncate(1));
    for ((a, b), c) in original.into_iter().zip(reversed).zip(propagated) {
        let group = [a, b, c];
        assert_material_within_resolution(&group, 0);
        for p in &group[1..] {
            assert_eq!(group[0].bodies[0].face_names, p.bodies[0].face_names);
        }
    }
}

/// The convex ridge of the gable meets two concave valleys at the rim of
/// a triangular wall. The ball stays on that rim as the facing contact
/// changes from the rounded ridge to each of the two roof planes.
#[test]
fn the_ball_keeps_the_rim_across_a_change_of_the_opposite_support() {
    use pm_face_algorithms::{Containment3, prelude::*};
    use pm_geometric_algorithms::GeometricAlgorithmsSurfaceCurve;
    use pm_geometry::{NormalSide, PCurveEval, SurfaceEval};
    use pm_numerics::{ContactBudget, Range, UpperBound, Vec3};
    use pm_oriented_geometry::prelude::*;

    let test = part_test("bugs/report-001104-gable-with-a-ridge-and-two-valleys");
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let sweep = runner
        .sweep_fillet(&test, "Fillet 1", &[4., 7., 10.])
        .expect("the three gables");
    assert_builds_following(&sweep, 1, Volume::Rises);

    let part = runner.regenerated(&test).expect("a gable");
    let result = part.current();
    let body = result.world().body(result.bodies()[0]);
    // The sketches give the ridge height above the base and the two
    // horizontal runs. The roof and wall normals are (0, ±p, q) and (b, 0, a).
    let (x, h, r) = (57.444916186619295, 80., 7.);
    let (rise, roof, wall) = (h - 10., 51.65014906981514, 45.51675138861206);
    let slope = sqrt(rise * rise + roof * roof);
    let (p, q) = (rise / slope, roof / slope);
    let wall_slope = sqrt(rise * rise + wall * wall);
    let (a, b) = (wall / wall_slope, rise / wall_slope);
    let vertex = |point| {
        assert!(
            body.vertices().any(|v| v.point().coincides(point, LINEAR_RESOLUTION)),
            "{point:?}"
        )
    };

    // On the symmetry plane the ball centre lies 2r above the ridge
    // axis and r from the rim. Between the two tangencies it cuts an arc.
    let z = h - r / q;
    let dx = r * sqrt(1. - (2. - 1. / q) * (2. - 1. / q));
    vertex(Vec3::new(x + dx, 0., z + r));
    let middle = Vec3::new(x + dx / 2., 0., z + 2. * r - sqrt(r * r - dx * dx / 4.));
    // One micrometre above and below the arc.
    for (shift, expected) in [(-0.001, Containment3::Inside), (0.001, Containment3::Outside)] {
        assert_eq!(body.classify(middle + Vec3::Z * shift, None), expected);
    }
    for sign in [-1., 1.] {
        // At the end of the ridge the centre is displaced by twice the
        // radius along the roof normal. At the end of the rim it is
        // displaced by one radius along the wall normal.
        let w = 1. / q - 2. * q;
        vertex(Vec3::new(x + r * sqrt(1. - w * w), sign * r * p, z + r * q));
        vertex(Vec3::new(x, sign * 2. * r * p, h));
        let y = sign * r * (1. + q * a) / p;
        vertex(Vec3::new(x + r * b, y - sign * r * p, h - r * (a + q)));
        vertex(Vec3::new(x, y, h));
    }

    // At every join of fitted strips, bound the two tangent travels on
    // the incident knot cells and check the whole section in both Faces.
    let mut joins = 0;
    for edge in body
        .edges()
        .filter(|e| e.faces().all(|f| matches!(f.surface(), Surface::Blend(_))))
    {
        let lanes = edge.lanes().collect::<Vec<_>>();
        assert_eq!(lanes.len(), 2);
        assert!(edge.is_smooth());
        let span = Range::new(edge.t0(), edge.t1());
        let paths = [0, 1].map(|i| SurfaceCurve::new(lanes[i].face().surface().clone(), lanes[i].pcurve().clone()));
        let travel = [0, 1].map(|i| {
            let mut range = lanes[i].face().uv_box();
            let at = paths[i].pcurve().eval(edge.t0()).x;
            let head = (at - range.min.x).abs() < (at - range.max.x).abs();
            if head {
                range.min.x = at;
            } else {
                range.max.x = at;
            }
            let knots = paths[i].surface().spans(range).0;
            let us = if head { &knots[..2] } else { &knots[knots.len() - 2..] };
            let mut cell = paths[i].bounds_region(edge.t0(), edge.t1()).expect("bounded section");
            (cell.min.x, cell.max.x) = (us[0], us[1]);
            let speed = paths[i].surface().derivative_bounds(cell).expect("bounded strip");
            let reach = |a, b| Range::new(a, b).reach_from(a);
            [
                UpperBound::new(speed.x) * reach(cell.min.x, cell.max.x),
                UpperBound::new(speed.y) * reach(cell.min.y, cell.max.y),
            ]
        });
        let lengths = std::array::from_fn(|i| travel[0][i].larger(travel[1][i]));
        let budget = ContactBudget::over(lengths, LINEAR_RESOLUTION)
            .expect("two tangent directions")
            .first_order();
        let side = if lanes[0].face().facing() == lanes[1].face().facing() {
            NormalSide::Positive
        } else {
            NormalSide::Negative
        };
        paths[0]
            .verified_contact(&paths[1], side, span, budget)
            .expect("tangent strips");
        joins += 1;
    }
    // One central split, two changes of roof and two exits from the rim.
    assert_eq!(joins, 5);
}

/// Four equal rolling Fillets meet on two balls joined along the two active
/// offsets. The curved front displaces both triple contacts and the ridge.
#[test]
fn the_rolling_corner_connects_the_feasible_triple_contacts() {
    use pm_face_algorithms::{Containment3, prelude::*};
    use pm_numerics::{Vec3, part_bounds};
    use pm_oriented_geometry::prelude::*;
    use pm_topology::BlendKind;

    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    for (name, radius, ends, middle) in [
        (
            "fillet/closed-pyramid-with-a-roll-between-two-triple-contacts",
            3.,
            [
                Vec3::new(0., 67.715143854, -1.384858489),
                Vec3::new(0., 67.715143854, 1.384858489),
            ],
            Vec3::new(0., 67.715143854, 0.),
        ),
        (
            "fillet/closed-pyramid-with-a-roll-on-a-filled-front",
            10.,
            [
                Vec3::new(-0.097208938, 49.113661483, -0.097208938),
                Vec3::new(0.097208938, 49.113661483, -0.097208938),
            ],
            Vec3::new(0., 49.1136417, -0.0972204),
        ),
    ] {
        let test = part_test(name);
        let part = runner.regenerated(&test).expect("a closed fan of four rounds");
        let result = part.current();
        let body = result.world().body(result.bodies()[0]);
        let corner = body
            .faces()
            .filter(|f| matches!(f.blend(), Some(BlendKind::Corner)))
            .collect::<Vec<_>>();
        assert_eq!(corner.len(), 3);
        for centre in ends {
            let face = corner.iter().find(|f| matches!(f.surface(), Surface::Sphere(s)
                if centre.coincides(s.frame().origin(),LINEAR_RESOLUTION) && (s.radius()-radius).abs()<LINEAR_RESOLUTION))
                .expect("one sphere at each triple contact");
            assert_eq!(face.edges().count(), 3);
        }
        let ridge = corner
            .iter()
            .find(|f| !matches!(f.surface(), Surface::Sphere(_)))
            .expect("a ridge");
        assert_eq!(ridge.edges().count(), 4);
        match ridge.surface() {
            Surface::Cylinder(c) => {
                let frame = c.frame();
                assert!((c.radius() - radius).abs() < LINEAR_RESOLUTION);
                assert!(frame.local(middle).x.abs() < LINEAR_RESOLUTION);
                assert!(frame.local(middle).y.abs() < LINEAR_RESOLUTION);
            }
            Surface::Blend(fit) => {
                let (a, b) = fit.range();
                assert!(fit.circle((a + b) / 2.).centre.coincides(middle, LINEAR_RESOLUTION));
                assert!(
                    (fit.centre_length(a, b).expect("regular centre path") - 0.194417883).abs() < LINEAR_RESOLUTION
                );
            }
            other => panic!("missing circular roll {other:?}"),
        }
        for face in &corner {
            for edge in face.edges() {
                let lanes = edge.lanes().collect::<Vec<_>>();
                assert_eq!(lanes.len(), 2);
                assert_ne!(lanes[0].direction(), lanes[1].direction());
                assert!(edge.is_smooth(), "{name} at {:?}", edge.id());
                // Both spring endpoints and the interiors of the shared arcs.
                for t in part_bounds(edge.t0(), edge.t1(), 8) {
                    let gap = lanes[0].normal(t).dist(lanes[1].normal(t)) * radius;
                    assert!(gap <= LINEAR_RESOLUTION, "{name} at {t}, tangent error {gap}");
                }
            }
        }
        // The upward radius of the mid-section lies between the two contacts.
        // Probe well beyond fitting resolution, inside the two spherical ends in plan.
        let step = 0.001;
        for (shift, expected) in [(-step, Containment3::Inside), (step, Containment3::Outside)] {
            let p = middle + Vec3::Y * (radius + shift);
            assert_eq!(body.classify(p, None), expected, "{name} at {p:?}");
        }
        let pair = runner
            .sweep_file(&test, &[0., 1.], |file, reverse| {
                let features = file["features"].as_array_mut().expect("feature list");
                if reverse > 0. {
                    features.last_mut().expect("final round")["sets"][0]["targets"]
                        .as_array_mut()
                        .expect("four picks")
                        .reverse();
                }
            })
            .expect("both selection orders");
        assert_material_within_resolution(&pair, 0);
        assert_eq!(pair[0].bodies[0].face_names, pair[1].bodies[0].face_names);
    }
}

/// As the half width passes through the square, the pair of limiting planes changes.
/// A ridge too short to carry valid Edges must be refused before sewing.
#[test]
fn the_rolling_corner_contracts_to_one_station_at_the_square() {
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let test = part_test("fillet/closed-pyramid-with-a-roll-between-two-triple-contacts");
    let sweep = |widths: &[f64]| {
        runner
            .sweep_file(&test, widths, |file, width| {
                let points = &mut file["features"][0]["sketch"]["points"];
                points[0]["position"][1] = width.into();
                points[1]["position"][1] = (-width).into();
            })
            .expect("triangular sketch")
    };
    let square = 25.;
    let limits = sweep(&[
        24.,
        24.99,
        square - LINEAR_RESOLUTION,
        square,
        square + LINEAR_RESOLUTION,
        25.01,
        26.,
    ]);
    assert_builds_following(&limits, 1, Volume::Rises);
    assert_faces(&limits, |width| {
        if (width - square).abs() <= LINEAR_RESOLUTION {
            10
        } else {
            12
        }
    });
    let short = pm_numerics::MIN_FEATURE_FACTOR * LINEAR_RESOLUTION;
    let unresolved = sweep(&[square - short, square + short]);
    assert_fails_cleanly(&unresolved, 1, "Fillet 1");
}

/// Between two sloping planar limits a torus can lose a strip, leaving a separate
/// Face. Each exposed intersection of planes then has material in exactly one sector.
#[test]
fn the_two_growing_walls_bound_both_regions_of_the_round() {
    use pm_face_algorithms::{Containment3, prelude::*};
    use pm_numerics::Vec3;
    let test = part_test("bugs/report-100616-round-r36-between-growing-walls");
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let sweep = runner
        .sweep_fillet(&test, "Fillet 3", &[34., 35., 35.5, 36., 37., 38., 39.])
        .expect("last round");
    assert_builds_following(&sweep, 1, Volume::Rises);
    assert_faces(&sweep, |r| if r <= 35.5 { 9 } else { 10 });

    let part = runner
        .regenerated(&test)
        .expect("round with two pairs of crossing cuts");
    let result = part.current();
    let solid = result.world().body(result.bodies()[0]);
    assert_eq!(
        solid
            .faces()
            .filter(|f| matches!(f.surface(), Surface::Torus(_)))
            .count(),
        2
    );
    // Endpoints measured on the two straight Edges of the reference solid.
    let low = Vec3::new(20.482803985, -42.843483758, 59.034392030);
    let high = Vec3::new(18.445602103, -40.806281877, 63.108795794);
    for sign in [1.0, -1.0] {
        let mirror = |p: Vec3| Vec3::new(p.x * sign, p.y, p.z);
        let mut seams = solid.edges().filter(|e| {
            let (Some(a), Some(b)) = (e.start(), e.end()) else {
                return false;
            };
            [a, b].iter().any(|v| v.point().dist(mirror(low)) < LINEAR_RESOLUTION)
                && [a, b].iter().any(|v| v.point().dist(mirror(high)) < LINEAR_RESOLUTION)
        });
        let seam = seams.next().expect("straight seam between continued walls");
        assert!(seams.next().is_none());
        assert!(matches!(seam.curve(), Curve::Line(_)));
        let uses = seam.lanes().collect::<Vec<_>>();
        assert_eq!(uses.len(), 2);
        assert_ne!(uses[0].direction(), uses[1].direction());
        assert!(uses.iter().all(|l| matches!(l.face().surface(), Surface::Plane(_))));
        // The planes have normals (±2,0,1) and (0,-2,1). Move independently
        // across each one, well inside the clearance to the torus at midspan.
        let step = 0.001;
        for dx in [-step, step] {
            for dy in [-step, step] {
                let sample = seam.middle() + mirror(Vec3::new(dx, dy, 0.0));
                let side = solid.classify(sample, None);
                let wanted = if dx < 0. && dy > 0. {
                    Containment3::Inside
                } else {
                    Containment3::Outside
                };
                assert_eq!(side, wanted, "at {sample:?}");
            }
        }
    }
}

/// A cylinder between two supporting planes intersects the cone through its inner Loop.
/// Each section between the two outward normals retains precisely the original material
/// on the inside of the circle. The support planes alone determine its centre line.
#[test]
fn the_round_crossing_the_cone_retains_the_original_material_up_to_the_circle() {
    use pm_face_algorithms::{Containment3, prelude::*};
    use pm_numerics::{Vec3, cos, sin};
    use pm_oriented_geometry::prelude::*;
    use std::f64::consts::PI;

    let test = part_test("bugs/report-112211-cylinder-through-a-chamfered-boss");
    let part = TestRunner::new(repository_parts(), Timing::Reported)
        .regenerated(&test)
        .expect("the original solid and the final round");
    let before = part
        .state_after(part.features().len() - 2)
        .expect("before the last Fillet");
    let after = part.current();
    let original = before.world().body(before.bodies()[0]);
    let result = after.world().body(after.bodies()[0]);
    assert_eq!(result.faces().count(), 16);
    for face in result.faces() {
        for boundary in face.loops() {
            let mut visits = std::collections::BTreeSet::new();
            for vertex in boundary.lanes().filter_map(|l| l.start_vertex()) {
                assert!(visits.insert(vertex.id()), "repeated Vertex on {:?}", face.id());
            }
        }
    }

    let radius = 20.0;
    let a = Vec3::new(0.0, -1.0, 1.0).normalized().expect("diagonal");
    let b = Vec3::new(-sin(PI / 8.0), 0.0, cos(PI / 8.0));
    let offset = (a + b) * (radius / (1.0 + a.dot(b)));
    let constant = |n: Vec3| {
        let face = original
            .faces()
            .find(|f| matches!(f.surface(), Surface::Plane(_)) && f.normal(f.inner_point()).dist(n) < 1e-10)
            .expect("a support plane");
        n.dot(face.edges().next().expect("bounded plane").middle()) - n.dot(offset)
    };
    let (da, db) = (constant(a), constant(b));
    let mut counts = [0; 3];
    // Transverse slices from the top of the block to the far side of the boss.
    for i in 0..=60 {
        let x = -56.0 - f64::from(i) / 2.0;
        let z = (db - b.x * x) / b.z;
        let y = (da - a.z * z) / a.y;
        let centre = Vec3::new(x, y, z);
        for j in 1..16 {
            let f = f64::from(j) / 16.0;
            let radial = (a * f + b * (1.0 - f)).normalized().expect("a convex sector");
            for delta in [-0.1, -0.001, 0.001, 0.1, 1.0] {
                let p = centre + radial * (radius + delta);
                let in_solid = |side| match side {
                    Containment3::Inside => true,
                    Containment3::Outside => false,
                    Containment3::OnFace(..) => panic!("a sample on the boundary at {p:?}"),
                };
                let inside = in_solid(original.classify(p, None));
                let retained = inside && delta < 0.0;
                counts[usize::from(inside) + usize::from(retained)] += 1;
                assert_eq!(in_solid(result.classify(p, None)), retained, "at {p:?}");
            }
        }
    }
    assert!(
        counts.into_iter().all(|n| n != 0),
        "sample the exterior, the removal and the remnant"
    );
}

/// At these radii the cone has two visits separated by a single visit to the cylinder.
/// The larger radii place the top of the boss in the continuation beyond the selected Edge: at 23 the band cannot be
/// continued as far as it needs there, and at 24 a face of the boss closes it around its end, which no cap joins.
#[test]
fn the_cut_through_the_cone_stays_on_the_cylinder_until_the_band_cannot_continue() {
    const RADII: [f64; 8] = [15.0, 18.0, 19.5, 20.0, 21.0, 22.0, 23.0, 24.0];
    let test = part_test("bugs/report-112328-round-through-the-inner-loop-of-a-cone");
    let points = TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_fillet(&test, "Fillet 13", &RADII)
        .expect("the last round across the cone");
    let (built, beyond) = points.split_at(6);
    assert_builds_following(built, 1, Volume::Falls);
    assert_faces(built, |_| 18);
    // The approach to the cone changes support between 19.5 and 20 mm. Within either
    // support sequence the names are independent of the extension needed on the band.
    for run in built.as_chunks::<3>().0 {
        for pair in run.windows(2) {
            assert_eq!(pair[0].bodies[0].face_names, pair[1].bodies[0].face_names);
        }
    }
    assert_fails_cleanly(beyond, 1, "Fillet 13");
    for (p, reason) in beyond
        .iter()
        .zip(["Operation.Blend.CannotExtend", "Operation.Blend.WallBeyondEnd"])
    {
        assert!(
            matches!(&p.outcome, TestOutcome::FeatureFailed { error, .. } if error == reason),
            "r = {}: {:?}",
            p.value,
            p.outcome
        );
    }
    assert_eq!(beyond[0].bodies, beyond[1].bodies);
}

/// The saved radius, the former first refusals and larger radii at which the hit with
/// a cover plane can reach a cap point over a stretch within tolerance.
#[test]
fn the_two_caps_of_a_thin_slice_keep_the_same_contacts_as_the_radius_grows() {
    const RADII: [f64; 6] = [0.2, 0.25, 0.3, 1.0, 3.0, 5.0];
    const SLICES: usize = 4;
    let test = part_test("bugs/report-223819-two-caps-across-an-oblique-slice");
    let points = TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_fillet(&test, "Fillet 6", &RADII)
        .expect("the last round of the slice");
    assert_builds_following(&points, SLICES, Volume::Falls);
    for pair in points.windows(2) {
        let mut changed = 0;
        for (before, after) in pair[0].bodies.iter().zip(&pair[1].bodies) {
            assert_eq!(before.name, after.name);
            assert_eq!(before.face_names, after.face_names);
            if before != after {
                changed += 1;
                assert_eq!(after.faces, 9);
                assert!(after.volume < before.volume);
            }
        }
        assert_eq!(changed, 1, "only the selected slice changes");
    }
}

/// Compare the angle turned on each open section with centre travel measured independently
/// on the rolling solutions. The new Edge runs from the left exit towards the right in its
/// Curve parameter, including on the band whose Loop runs the opposite way.
fn check_open_sections(band: pm_topology::FaceRef<'_>) {
    use pm_geometric_algorithms::GeometricAlgorithmsBlendSurface;
    use pm_geometry::PCurveEval;

    let Surface::Blend(surface) = band.surface() else {
        panic!("the rounded Sweep and loft have moving sections");
    };
    let exposed: Vec<_> = band.lanes().filter(|l| l.partner().is_none()).collect();
    assert_eq!(exposed.len(), 2);
    for rim in exposed {
        let edge = rim.edge();
        let samples: Vec<_> = pm_numerics::part_bounds(edge.t0(), edge.t1(), 128)
            .map(|t| {
                let uv = rim.pcurve().eval(t);
                let section = surface.section_at(uv.x).expect("a regular rolling centre");
                let [left, right] = section.contacts;
                assert!(left.v < right.v);
                let fraction = (uv.y - left.v) / (right.v - left.v);
                (section.ball, fraction, section.x.length() * (right.v - left.v))
            })
            .collect();
        let length: f64 = samples.windows(2).map(|p| p[0].0.dist(p[1].0)).sum();
        assert!(length > LINEAR_RESOLUTION);
        let mut travel = 0.0;
        for (i, &(_, fraction, width)) in samples.iter().enumerate() {
            if i != 0 {
                travel += samples[i - 1].0.dist(samples[i].0);
                assert!(fraction > samples[i - 1].1);
            }
            let deviation = (travel / length - fraction).abs() * width;
            assert!(
                deviation < LINEAR_RESOLUTION,
                "departure from the prescribed rim {deviation} at {i}"
            );
        }
    }
}

#[test]
fn the_two_exits_on_a_trimmed_sweep_follow_the_same_rim_from_opposite_ends() {
    let test = part_test("bugs/report-232653-round-on-a-trimmed-sheet");
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let part = runner.regenerated(&test).expect("the trimmed sheets build");
    let state = part.current();
    let sheets: Vec<_> = state.bodies().iter().map(|&id| state.world().body(id)).collect();
    assert_eq!(sheets.len(), 4);
    let bands: Vec<_> = sheets
        .iter()
        .flat_map(|b| b.faces())
        .filter(|f| f.blend().is_some())
        .collect();
    assert_eq!(bands.len(), 1);
    check_open_sections(bands[0]);
}

#[test]
fn the_rim_of_an_extruded_profile_loses_the_two_tangents_less_the_arc() {
    use pm_numerics::{atan2, tan};
    let test = part_test("bugs/report-195316-open-ends-on-an-extruded-profile");
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    // The profile is a trapezoid. The diagonal is tangent to the new arc at one end,
    // the shorter of the two parallel sides at the other.
    let short = 6.919562253687118 - (-36.50422127677485);
    let long = 21.747195654445225 - (-36.50422127677485);
    let width = 24.46638796263751 - 5.4020525241048745;
    let diagonal = Vec2::new(long - short, width);
    let turn = atan2(diagonal.y, diagonal.x);
    let height = 103.0;
    let original = height * (short + long + width + diagonal.length());
    let points = runner
        .sweep_fillet(&test, "Fillet 1", &[1.0, 3.0, 5.0])
        .expect("the open profile");
    for p in points {
        assert_eq!(p.outcome, TestOutcome::Built);
        assert!(p.failures.is_empty());
        assert_eq!(p.bodies.len(), 2);
        let sheet = &p.bodies[1];
        assert_eq!(sheet.faces, 5);
        let expected = original - p.value * height * (2.0 * tan(turn / 2.0) - turn);
        assert!((sheet.area - expected).abs() < MASS_TARGET * original);
    }
}

/// Follow the original rim through the round and verify its two new ends per band before
/// thickening the sheet. The inward offset is regular for these radii above the thickness.
#[test]
fn the_four_internal_rounds_of_the_loft_keep_their_contacts_and_open_ends_through_thickening() {
    let test = part_test("fillet/four-rounds-on-an-open-loft-followed-by-thicken");
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let part = runner.regenerated(&test).expect("the saved part opens");
    let last = part.features().len() - 1;
    let input = part.state_before(last - 1).expect("the loft");
    let sheet = part.state_before(last).expect("the rounded loft");
    let loft = input.world().body(input.bodies()[0]);
    let rounded = sheet.world().body(sheet.bodies()[0]);
    assert_eq!(rounded.kind(), pm_topology::BodyKind::Sheet);
    let bands: Vec<_> = rounded.faces().filter(|f| f.blend().is_some()).collect();
    assert_eq!(bands.len(), 4);
    for band in bands {
        check_open_sections(band);
        let lanes: Vec<_> = band.lanes().collect();
        assert_eq!(lanes.len(), 4);
        let contacts: Vec<_> = lanes.iter().filter(|l| l.partner().is_some()).collect();
        assert_eq!(contacts.len(), 2);
        for lane in contacts {
            assert!(lane.blend_side().is_some());
            assert!(lane.edge().is_smooth());
            let other = lane.partner().expect("paired contact");
            assert_ne!(other.direction(), lane.direction());
            assert!(other.face().blend().is_none());
        }
    }
    let old_rim: Vec<_> = loft.edges().filter(|e| e.data().lane_count() == 1).collect();
    assert_eq!(old_rim.len(), 12);
    let mut new_ids = 0;
    for before in old_rim {
        let mut descendants = rounded.edges().filter(|e| {
            e.data().lane_count() == 1 && e.curve() == before.curve() && before.t0() <= e.t0() && e.t1() <= before.t1()
        });
        let after = descendants.next().expect("a surviving rim interval");
        assert!(descendants.next().is_none());
        let old_lane = before.lanes().next().expect("original Lane");
        let new_lane = after.lanes().next().expect("inherited Lane");
        assert_eq!(old_lane.direction(), new_lane.direction());
        assert!(before.t0() < after.t0() || after.t1() < before.t1());
        new_ids += usize::from(before.id() != after.id());
    }
    assert_eq!(new_ids, 8);
    let points = runner
        .sweep_fillet(&test, "Fillet 1", &[2.9, 3.0, 3.1, 4.0])
        .expect("the loft round");
    assert_builds_following(&points, 1, Volume::Falls);
    assert_faces(&points, |_| 40);
    for pair in points.windows(2) {
        assert_eq!(pair[0].bodies[0].face_names, pair[1].bodies[0].face_names);
    }
}

/// The three reference radii in mm, both sides of the loss of the top corner and two intermediate
/// radii at which the cut of the continued plane has different subdivisions.
const RETURN_RADII: [f64; 7] = [15.0, 16.0, 17.0, 20.0, 22.0, 23.0, 32.0];

/// The four equal corners of the loft are disjoint over this interval. Between any two radii the four
/// rounds must therefore remove four times the additional volume of one. After the last stretch of the
/// top plane disappears, the old round carries the whole middle interval of each cap.
#[test]
fn returning_to_a_wall_removes_the_same_volume_per_corner_across_the_loss_of_the_top_plane() {
    const CORNERS: f64 = 4.0;
    const FACES_WITHOUT_TOP: u32 = 19;
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let sweep = |name| {
        let points = runner
            .sweep_fillet(&part_test(name), "Fillet 7", &RETURN_RADII)
            .expect("the last round of the loft");
        assert_builds_following(&points, 1, Volume::Falls);
        points
    };
    let one = sweep("bugs/report-213245-round-past-the-top-of-a-loft");
    let four = sweep("bugs/report-213141-four-rounds-returning-to-a-wall");
    let wide = sweep("bugs/report-135056-wide-round-across-a-repeated-wall");
    assert_faces(&wide, |_| FACES_WITHOUT_TOP);
    let removed = |points: &[SweepPoint], i: usize| points[0].bodies[0].volume - points[i].bodies[0].volume;
    let error = |points: &[SweepPoint], i: usize| volume_accuracy(&points[0]) + volume_accuracy(&points[i]);
    for i in 1..RETURN_RADII.len() {
        let difference = CORNERS * removed(&one, i) - removed(&four, i);
        let tolerance = CORNERS * error(&one, i) + error(&four, i);
        assert!(
            difference.abs() <= tolerance,
            "r = {}, difference {difference}",
            one[i].value
        );
    }
    for points in [&one, &four] {
        assert!(points[0].bodies[0].faces > FACES_WITHOUT_TOP);
        assert_eq!(points[points.len() - 1].bodies[0].faces, FACES_WITHOUT_TOP);
        for pair in points.windows(2) {
            assert!(pair[0].bodies[0].faces >= pair[1].bodies[0].faces);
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

/// What rounds of the radius `r` along the whole foot of the D-shaped boss of [`FOOT_TEST`] add. Every slice of them is
/// the outline of the boss moved outwards, with sharp corners where two of them meet in a mitre. Up to the height of
/// the boss the ball touches its walls; a larger one stands on its top edges, with its centre √(r² − (r − 10)²) beside
/// the walls.
fn added_at_the_foot(r: f64) -> f64 {
    // The outline: a side on the left and one on the right, the lower one, and an arc above.
    const SIDES: [f64; 2] = [-10.48490464196894, 10.415463977389866];
    const LOWER: f64 = -24.999394818466197;
    const CENTRE: [f64; 2] = [-0.03472033228953464, -0.40829976579021476];
    const ARC: f64 = 13.31568304314146;
    const HEIGHT: f64 = 10.0;
    // Exact beyond the accuracy of a volume: the slices are smooth in the angle around the ball.
    const NODES: usize = 40;
    let area = |moved: f64| {
        let arc = ARC + moved;
        let under = |x: f64| (x * sqrt(arc * arc - x * x) + arc * arc * asin(x / arc)) / 2.0;
        let [left, right] = [SIDES[0] - moved, SIDES[1] + moved].map(|x| x - CENTRE[0]);
        under(right) - under(left) + (right - left) * (CENTRE[1] - LOWER + moved)
    };
    let below = r - r.min(HEIGHT);
    let (beside, end) = (sqrt(r * r - below * below), acos(below / r));
    let (nodes, weights) = gauss_legendre(NODES);
    let slices = nodes.iter().zip(weights).map(|(x, weight)| {
        let along = r * sin(end * (x + 1.0) / 2.0);
        weight * end / 2.0 * (area(beside - along) - area(0.0)) * along
    });
    slices.sum()
}

#[test]
fn rounds_of_the_foot_of_a_boss_higher_than_the_boss_stand_on_its_top_edges() {
    let points = TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_fillet(&part_test(FOOT_TEST), "Fillet 4", &FOOT_RADII_ABOVE_THE_BOSS)
        .expect("the part has the fillet");
    assert_builds_following(&points, 1, Volume::Rises);
    for p in &points[1..] {
        let grows = p.bodies[0].volume - points[0].bodies[0].volume;
        let expected = added_at_the_foot(p.value) - added_at_the_foot(points[0].value);
        assert!(
            (grows - expected).abs() <= volume_accuracy(&points[0]) + volume_accuracy(p),
            "r = {}: {grows} against {expected}",
            p.value
        );
    }
}

#[test]
fn the_corner_balls_at_a_helical_notch_can_reach_past_the_vertices_of_the_rim() {
    // One tenth of the nominal section, the nominal radius, and two larger sections
    // still leaving a band between the two corner spheres.
    const RADII: [f64; 4] = [0.1, 1.0, 2.0, 3.0];
    let test = part_test("bugs/round-a-rim-across-a-helical-notch");
    let points = TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_fillet(&test, "Fillet 4", &RADII)
        .expect("the rim and the notch share the round");
    // The part retains the helical cutting tool as a second Body.
    assert_builds_following(&points, 2, Volume::Falls);
    let mut tools = points.iter().map(|p| {
        p.bodies
            .iter()
            .find(|body| body.name == "Sweep 2 · Body()")
            .expect("the helical tool remains")
    });
    let tool = tools.next().expect("at least one radius");
    assert!(tools.all(|body| body == tool));
}

#[test]
fn the_end_rounds_still_close_when_the_ball_reaches_the_bend_of_a_sweep() {
    // At whole millimetres in the transfer interval and half a millimetre past either end,
    // a larger section cuts more material from the four convex corners.
    const RADII: [f64; 6] = [33.5, 34.0, 35.0, 36.0, 37.0, 37.5];
    let test = part_test("bugs/round-the-ends-of-a-loft-and-a-returning-sweep");
    let points = TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_fillet(&test, "Fillet 2", &RADII)
        .expect("the four corners share the same radius");
    assert_builds_following(&points, 1, Volume::Falls);
}

#[test]
fn the_contact_of_a_round_follows_the_split_lower_rim_at_the_height_of_the_extrusion() {
    // At the height the outer wall disappears. Sample one millimetre either side and again
    // a hundredth of a millimetre away to distinguish a short wall from a contact on the rim.
    const HEIGHT: f64 = 4.0;
    const NEAR: f64 = 0.01;
    const RADII: [f64; 5] = [HEIGHT - 1.0, HEIGHT - NEAR, HEIGHT, HEIGHT + NEAR, HEIGHT + 1.0];
    let test = part_test("bugs/round-an-extrusion-up-to-a-split-rim");
    let points = TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_fillet(&test, "Fillet 9", &RADII)
        .expect("the part has the round around the extrusion");
    assert_builds_following(&points, 1, Volume::Falls);
}

/// The concave round of the cut into a Sweep with a spherical corner between two bands.
const ROUND_AT_SPHERE: &str =
    "bugs/report-231255-round-r10-whose-ball-rolls-on-a-cliff-edge-up-to-the-end-of-its-chain";

/// Follow the support Surfaces all the way to the end wall, including the spherical corner.
fn round_at_sphere_on_surfaces(radii: &[f64]) -> Vec<SweepPoint> {
    let test = part_test(ROUND_AT_SPHERE);
    TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_file(&test, radii, |file, radius| {
            let last = file["features"]
                .as_array_mut()
                .expect("feature list")
                .last_mut()
                .expect("final round");
            last["sets"][0]["radius"] = radius.into();
            last["overflow"] = "KeepSurface".into();
        })
        .expect("the round at the end wall")
}

#[test]
fn the_end_wall_of_a_round_can_cross_a_smooth_seam_before_either_contact() {
    // At 5 mm both contacts end on the sphere. At 6 mm they reach its neighbours.
    // The wider round has its first contact inside the length of the guide.
    const NOMINAL: f64 = 10.0;
    const RADII: [f64; 7] = [5.0, 6.0, 9.0, NOMINAL - CUT_STEP, NOMINAL, NOMINAL + CUT_STEP, 11.0];
    let test = part_test(ROUND_AT_SPHERE);
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let sweep = runner
        .sweep_fillet(&test, "Fillet 2", &RADII)
        .expect("round on the through cut");
    let surface = round_at_sphere_on_surfaces(&RADII);
    for points in [&sweep, &surface] {
        assert_builds_following(points, 1, Volume::Rises);
    }
    for (a, b) in sweep.iter().zip(surface) {
        assert_eq!(a.bodies, b.bodies, "radius {}", a.value);
    }
}

#[test]
fn the_round_of_an_ankle_closes_over_the_faces_of_the_paw_until_the_ball_spans_the_groove_between_the_toes() {
    // The contact of the round of the exposed rim passes from the Face at the Vertex to the one behind it between
    // 1.25 and 1.4 mm. A ball of 2.43 mm still reaches the bottom of the groove in front of the cylinder, one of
    // 2.45 mm rests on both of its flanks: the round folds there and goes forward around the rest of the ankle.
    const FITS: [f64; 10] = [0.25, 0.75, 1.0, 1.25, 1.4, 1.5, 1.75, 2.0, 2.25, 2.4];
    const SPANS: [f64; 3] = [2.45, 2.5, 3.0];
    let test = part_test("bugs/round-r1-5-of-the-foot-of-a-leaning-cylinder-whose-end-face-leaves-a-subd-paw");
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let sweep = |radii: &[f64]| {
        runner
            .sweep_fillet(&test, "Fillet 1", radii)
            .expect("the round of the ankle")
    };
    assert_builds_following(&sweep(&FITS), 1, Volume::Rises);
    for point in sweep(&SPANS) {
        assert!(
            matches!(
                &point.outcome,
                TestOutcome::FeatureFailed { error, .. } if error == "Operation.Blend.Unsupported.Fold"
            ),
            "r = {}: {:?}",
            point.value,
            point.outcome
        );
        assert!(point.failures.is_empty(), "r = {}: {:?}", point.value, point.failures);
    }
}

#[test]
fn the_rounds_of_a_boss_over_the_rim_of_its_disc_end_at_the_wall_of_the_disc() {
    // The boss hangs 0.1 mm over the rim. At a radius of 0.1 mm the contact of the convex round touches the wall of
    // the disc in one point, below it reaches the bottom of the overhang in the middle.
    const RADII: [f64; 6] = [0.05, 0.1, 0.2, 0.3, 0.4, 0.6];
    let test = part_test("bugs/rounds-of-the-feet-of-bosses-that-hang-over-the-rim-of-their-disc");
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let sweep = runner
        .sweep_fillet(&test, "Fillet 1", &RADII)
        .expect("the rounds of the bosses");
    assert_builds_following(&sweep, 1, Volume::Rises);
}

#[test]
fn the_rounds_at_the_waist_of_a_plate_pass_from_the_older_round_to_the_face_behind_it() {
    // A ball smaller than the older round of 6 mm beside one of the Edges can touch it, one of 5 mm or more is clear
    // of it already and stands on the Face behind.
    const RADII: [f64; 8] = [1.0, 2.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0];
    let test = part_test("bugs/rounds-r8-at-the-waist-of-a-plate-beside-an-older-round-of-6");
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let sweep = runner
        .sweep_fillet(&test, "Fillet 6", &RADII)
        .expect("the rounds at the waist");
    assert_builds_following(&sweep, 1, Volume::Rises);
}

#[test]
fn the_cap_must_cross_the_seams_of_a_spherical_corner_in_order() {
    // At 17 mm the intervening arc on the sphere is short but still runs forward.
    // From 18 mm the extensions meet in reverse order and the wall cannot close.
    const ORDERED: [f64; 2] = [16.0, 17.0];
    const REVERSED: [f64; 3] = [18.0, 20.0, 24.0];
    let ordered = round_at_sphere_on_surfaces(&ORDERED);
    assert_builds_following(&ordered, 1, Volume::Rises);
    let reversed = round_at_sphere_on_surfaces(&REVERSED);
    assert_fails_cleanly(&reversed, 1, "Fillet 2");
    for pair in reversed.windows(2) {
        assert_eq!(pair[0].bodies, pair[1].bodies);
    }
}

#[test]
fn the_inside_round_stops_at_the_near_side_of_the_boss_when_the_far_contact_clears_it() {
    // The guide lies half a millimetre from the axis of the boss. The contact is
    // tangent when the radius equals the remaining distance to its silhouette.
    const BOSS_RADIUS: f64 = 1.125;
    const GUIDE_OFFSET: f64 = 0.5;
    const TANGENT: f64 = BOSS_RADIUS - GUIDE_OFFSET;
    const STEP: f64 = 0.01;
    const LARGE: f64 = 1.0;
    const RADII: [f64; 7] = [
        TANGENT - STEP,
        TANGENT,
        TANGENT + STEP,
        LARGE - STEP,
        LARGE,
        LARGE + STEP,
        BOSS_RADIUS,
    ];
    let test = part_test("bugs/round-an-inside-corner-up-to-a-cylindrical-boss");
    let points = TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_fillet(&test, "Fillet 1", &RADII)
        .expect("the part has the round at the rib");
    assert_builds_following(&points, 1, Volume::Rises);
}

#[test]
fn a_round_crosses_the_inner_wall_of_a_loft_on_the_trimmed_offset_faces() {
    // At the small end the wall is 8 mm thick. As the radius grows, the round
    // reaches the four inner Faces at different stations along the circular guide.
    const WALL: f64 = 8.0;
    const LARGE: f64 = 2.0 * WALL;
    const STEP: f64 = WALL / 8.0;
    const RADII: [f64; 7] = [
        WALL - STEP,
        WALL,
        WALL + STEP,
        1.5 * WALL,
        LARGE - STEP,
        LARGE,
        LARGE + STEP,
    ];
    let test = part_test("bugs/round-the-circular-mouth-of-a-hollow-loft-past-its-wall");
    let points = TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_fillet(&test, "Fillet 1", &RADII)
        .expect("the part has one round at the mouth of the Loft");
    assert_builds_following(&points, 1, Volume::Falls);
}

#[test]
fn the_contact_beside_a_tangent_end_keeps_the_same_faces_as_its_radius_changes() {
    // At a millimetre the contact comes back within tolerance of its guide. Sample both sides of that radius.
    const RADIUS: f64 = 1.0;
    const STEP: f64 = RADIUS / 10.0;
    const RADII: [f64; 3] = [RADIUS - STEP, RADIUS, RADIUS + STEP];
    // The fifteen original Faces and five Faces of the new Fillet.
    const FACES: u32 = 20;
    let test = part_test("bugs/round-a-tangent-seam-on-a-hollow-loft");
    let points = TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_fillet(&test, "Fillet 2", &RADII)
        .expect("the part has a second Fillet along the rounded seams");
    assert_builds_following(&points, 1, Volume::Falls);
    assert_faces(&points, |_| FACES);
}

/// The six inner bands have radius 2 mm minus the thickness. Near zero
/// they lose area while the volume of material keeps growing. At zero
/// each leaves an Edge between the two adjacent walls.
#[test]
fn the_six_inner_rounds_of_a_twisted_wall_vanish_at_their_centres() {
    const RADIUS: f64 = 2.0;
    const THICKNESSES: [f64; 3] = [1.9, 1.99, RADIUS];
    const ROUNDS: u32 = 6;
    const FACES_WITH_ROUNDS: u32 = 48;
    let test = part_test("bugs/thicken-a-twisted-sweep-through-the-centres-of-its-rounds");
    let points = TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_file(&test, &THICKNESSES, |file, d| {
            let last = file["features"]
                .as_array_mut()
                .expect("feature list")
                .last_mut()
                .expect("a Thicken");
            last["thickness"] = d.into();
        })
        .expect("inward thickness up to the radius");
    assert_builds_following(&points, 1, Volume::Rises);
    assert_faces(&points, |d| {
        if d < RADIUS {
            FACES_WITH_ROUNDS
        } else {
            FACES_WITH_ROUNDS - ROUNDS
        }
    });
    for p in &points {
        assert_eq!(p.bodies[0].genus, 1);
    }
    for step in points.windows(2) {
        assert!(step[0].bodies[0].area > step[1].bodies[0].area);
    }
}

/// Rebuild the last Hollow and any features that follow it at each wall thickness and check the volume.
fn growing_wall(case: &str, thicknesses: &[f64]) -> Vec<SweepPoint> {
    let test = part_test(case);
    let points = TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_file(&test, thicknesses, |file, d| {
            let features = file["features"].as_array_mut().expect("feature list");
            let shell = features.iter_mut().rfind(|f| f["type"] == "hollow").expect("a Hollow");
            shell["thickness"] = d.into();
        })
        .expect("a Hollow at each thickness");
    assert_builds_following(&points, 1, Volume::Rises);
    points
}

/// The cap of the slot reaches between 1.76 and 1.77 mm above the floor. When the inner floor
/// passes it, the inner wall loses the cap and the last Fillet still finds the two rims.
#[test]
fn the_inner_floor_can_pass_the_cap_of_a_rounded_slot() {
    const BELOW: f64 = 1.76;
    const ABOVE: f64 = 1.77;
    const WITH_CAP: u32 = 30;
    let points = growing_wall(
        "bugs/a-moving-floor-passes-the-lens-at-the-end-of-a-rounded-slot",
        &[BELOW, ABOVE, 2.0, 2.5],
    );
    assert_faces(&points, |d| {
        if pm_numerics::equal_exact(&d, &BELOW, "the first of the fixed input thicknesses") {
            WITH_CAP
        } else {
            WITH_CAP - 1
        }
    });
    for p in points {
        assert_eq!(p.bodies[0].genus, 1);
    }
}

#[test]
fn the_ends_of_a_rounded_loft_meet_across_one_wall_of_the_cavity() {
    // At 16 mm the two rims are disjoint. The next millimetre splits the inner wall
    // and the two pieces remain separate through the rest of the sweep.
    const DISJOINT: f64 = 16.0;
    const THICKNESSES: [f64; 7] = [DISJOINT, 17.0, 18.0, 19.0, 20.0, 21.0, 22.0];
    // Six outer Faces including the opening plane and five inner Faces before the split.
    const FACES: u32 = 11;
    let points = growing_wall("bugs/hollow-a-loft-until-the-inner-cap-cuts-the-opening", &THICKNESSES);
    assert_faces(&points, |d| {
        if pm_numerics::equal_exact(&d, &DISJOINT, "the first of the fixed input thicknesses") {
            FACES
        } else {
            FACES + 1
        }
    });
}

#[test]
fn the_lens_below_a_round_disappears_when_its_contact_passes_the_opening() {
    // At 2.665 mm the offset contact has a short arc above the opening. The next
    // micrometre moves all of it past the plane. Also check two thicker walls.
    const LAST_LENS: f64 = 2.665;
    const MICROMETRE: f64 = 0.001;
    const THICKNESSES: [f64; 4] = [LAST_LENS, LAST_LENS + MICROMETRE, 3.0, 11.0];
    // Sixteen outer Faces including the opening plane, and fourteen inside after losing the lens.
    const FACES: u32 = 30;
    let points = growing_wall("bugs/hollow-a-rounded-loft-past-a-lens-at-the-opening", &THICKNESSES);
    assert_faces(&points, |d| {
        if pm_numerics::equal_exact(&d, &LAST_LENS, "the first of the fixed input thicknesses") {
            FACES + 1
        } else {
            FACES
        }
    });
}

#[test]
fn the_fillet_of_a_drafted_rib_closes_at_both_earlier_rounds_across_the_nominal_radius() {
    // One millimetre closes beside an earlier round. Vary that radius by a tenth on each side.
    const RADIUS: f64 = 1.0;
    const STEP: f64 = RADIUS / 10.0;
    // A further half radius leaves two distinct closing Edges.
    const RADII: [f64; 4] = [RADIUS - STEP, RADIUS, RADIUS + STEP, RADIUS + RADIUS / 2.0];
    // The 131 original Faces and thirteen Faces of the new Fillet.
    const FACES: u32 = 144;
    let test = part_test("bugs/close-a-rib-fillet-at-the-end-of-two-earlier-rounds");
    let points = TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_fillet(&test, "Fillet 8", &RADII)
        .expect("the eighth Fillet joins the two earlier rounds");
    assert_builds_following(&points, 1, Volume::Falls);
    assert_faces(&points, |_| FACES);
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

/// The older round has radius 5 mm. When the inner round reaches the
/// remaining width, two adjacent mitres lie on a change of support.
const FIRST_JOINT: f64 = RING_WALL - 5.0;

/// At the common Edge the two contacts meet once for all settings.
/// Beyond it the two policies that follow the Surface retain an interval
/// on each older round. A short mitre inside the touch zone has the
/// same incidences as one reaching regular transverse sections.
#[test]
fn an_edge_and_a_change_of_support_share_the_mitre_station() {
    const SHORT: f64 = FIRST_JOINT + 0.0001;
    const LONG: f64 = FIRST_JOINT + 0.001;
    const RADII: [f64; 5] = [
        FIRST_JOINT - LINEAR_RESOLUTION,
        FIRST_JOINT,
        FIRST_JOINT + LINEAR_RESOLUTION,
        SHORT,
        LONG,
    ];
    let test = part_test(RING_TEST);
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let mut cases = Vec::new();
    for policy in ["ByConvexity", "KeepEdge", "KeepSurface", "KeepEdgeOrFallback"] {
        let sweep = runner
            .sweep_file(&test, &RADII, |file, radius| {
                let last = file["features"]
                    .as_array_mut()
                    .expect("features in order")
                    .last_mut()
                    .expect("bore");
                last["sets"][0]["radius"] = radius.into();
                last["overflow"] = policy.into();
            })
            .expect("round on the bore");
        // The three samples within resolution of the split share the
        // material check below. On the new support the volume falls
        // as the two retained intervals grow from zero.
        assert_builds_following(&sweep[1..], 1, Volume::Falls);
        let roll = matches!(policy, "ByConvexity" | "KeepSurface");
        assert_faces(&sweep, |r| if roll && r >= SHORT { 41 } else { 39 });
        cases.extend(sweep);
    }
    let shared = cases.iter().filter(|p| p.value < SHORT).cloned().collect::<Vec<_>>();
    assert_material_within_resolution(&shared, 1);
    for i in RADII.len() - 2..RADII.len() {
        let same = cases.iter().skip(i).step_by(RADII.len()).cloned().collect::<Vec<_>>();
        assert_material_within_resolution(&same, 1);
    }
}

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
    const RADII: [f64; 7] = [
        0.1,
        FIRST_JOINT,
        FIRST_JOINT + 0.0001,
        1.0,
        BELOW_TANGENCY,
        3.0,
        RING_WALL,
    ];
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

/// Compares the material of two variants of the notched solid and checks that their retained cutting tools agree.
fn compare_notched_bodies(pair: &mut [SweepPoint; 2]) {
    let [first, second] = pair;
    let tool = |p: &mut SweepPoint| {
        assert_eq!(p.bodies.len(), 2, "value {}: {:?}", p.value, p.failures);
        let i = p
            .bodies
            .iter()
            .position(|b| b.name == "Sweep 2 · Body()")
            .expect("the retained cutting tool");
        p.bodies.remove(i)
    };
    assert_eq!(tool(first), tool(second));
    assert_material_within_resolution(pair, 2);
}

#[test]
fn the_rim_rounds_after_moving_the_cap_past_one_of_two_revolved_junctions() {
    // Bracket the 3 mm rim and check both a small and a larger round on the same rebuilt solid. At 4 mm the contacts
    // come to the wall at the end of the rim 3.5 mm and 16.9 mm beyond the Vertex: the wall ends the round, but it is
    // not found that far away, and no flat Face may stand in front of it.
    const RADII: [f64; 6] = [0.1, 2.9, 3.0, 3.1, 3.8, 4.0];
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let test = part_test("bugs/round-one-of-two-junctions-after-moving-the-cap-of-a-revolve");
    let rounds = runner
        .sweep_fillet(&test, "Fillet 20", &RADII)
        .expect("the round of the rebuilt rim");
    let (built, beyond) = rounds.split_at(5);
    assert_builds_following(built, 1, Volume::Falls);
    assert_fails_cleanly(beyond, 1, "Fillet 20");
    assert!(
        matches!(&beyond[0].outcome, TestOutcome::FeatureFailed { error, .. }
        if error == "Operation.Blend.WallBeyondEnd"),
        "{:?}",
        beyond[0].outcome
    );
}

#[test]
fn the_two_rounds_meet_on_the_intermediate_wall_at_the_tip_of_the_loft() {
    // At 2 mm the chains still have separate ends. Bracket the 3 mm round where they share a section.
    const RADII: [f64; 8] = [2.0, 2.5, 2.99, 3.0, 3.01, 3.5, 4.0, 5.0];
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let test = part_test("bugs/report-195152-round-r3-whose-contact-curves-lie-on-each-other-from-end-to-end");
    let rounds = runner
        .sweep_fillet(&test, "Fillet 7", &RADII)
        .expect("the last round of the Loft");
    assert_builds_following(&rounds, 1, Volume::Falls);
    assert_faces(&rounds[2..5], |_| 34);
}

#[test]
fn a_round_and_a_chamfer_follow_the_same_intermediate_wall_across_the_vertex() {
    // From separate ends through the common section to twice the requested size.
    const SIZES: [f64; 6] = [0.5, 0.75, 0.99, 1.0, 1.01, 2.0];
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let round = part_test("bugs/round-the-meeting-rims-of-a-hollow-block");
    let chamfer = part_test("bugs/chamfer-the-meeting-rims-of-a-hollow-block");
    let rounds = runner
        .sweep_fillet(&round, "Fillet 3", &SIZES)
        .expect("round on the rim");
    let chamfers = runner
        .sweep_file(&chamfer, &SIZES, |file, size| {
            let last = file["features"]
                .as_array_mut()
                .expect("features in order")
                .last_mut()
                .expect("the chamfer");
            last["sets"][0]["measure"]["width"] = size.into();
        })
        .expect("equal setbacks on the same rim");
    for points in [&rounds, &chamfers] {
        assert_builds_following(points, 1, Volume::Falls);
    }
    for (a, b) in rounds.iter().zip(&chamfers) {
        assert!(
            a.bodies[0].volume > b.bodies[0].volume,
            "the chord cuts deeper at {}",
            a.value
        );
    }
}

/// The helical cut separates the two bands at 1 mm, cuts into their common
/// band at 2 mm, leaves a hole at 3 mm and disappears by 4 mm. Extending
/// the same supports must remove material continuously across these changes.
#[test]
fn keep_surface_continues_the_round_across_a_helical_cut_before_the_ends_cross() {
    const RADII: [f64; 9] = [1., 1.8, 1.9, 2., 2.5, 3., 3.5, 4., 6.];
    const SEPARATE: f64 = 1.8;
    const GONE: f64 = 4.;
    let test = part_test("bugs/round-to-the-section-before-a-late-crossing");
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let sweep = |reverse: bool| {
        runner
            .sweep_file(&test, &RADII, |file, radius| {
                let end = file["rollback"].as_u64().expect("rollback follows the rim Fillet") as usize;
                let fillet = &mut file["features"][end - 1];
                fillet["overflow"] = serde_json::json!("KeepSurface");
                let set = &mut fillet["sets"][0];
                set["size"] = radius.into();
                if reverse {
                    set["targets"].as_array_mut().expect("both arcs").reverse();
                }
            })
            .expect("both arcs on one cylindrical rim")
    };
    let forward = sweep(false);
    assert_builds_following(&forward, 2, Volume::Falls);
    for (a, b) in forward.into_iter().zip(sweep(true)) {
        let mut pair = [a, b];
        compare_notched_bodies(&mut pair);
        assert_faces(&pair, |radius| {
            if radius <= SEPARATE {
                23
            } else if radius < GONE {
                22
            } else {
                21
            }
        });
    }
}

#[test]
fn rounding_both_sides_of_a_helical_notch_leaves_one_band_in_either_order() {
    // At 10 mm the cut trims a hole in the band. At 12 mm the round removes the last of the cut.
    const RADII: [f64; 6] = [9.0, 9.99, 10.0, 10.01, 11.0, 12.0];
    let test = part_test("bugs/round-both-arcs-of-a-notched-rim");
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let sweep = |reverse: bool| {
        runner
            .sweep_file(&test, &RADII, |file, radius| {
                let last = file["features"]
                    .as_array_mut()
                    .expect("features in order")
                    .last_mut()
                    .expect("final Fillet");
                let set = &mut last["sets"][0];
                set["size"] = radius.into();
                if reverse {
                    set["targets"].as_array_mut().expect("the two arcs").reverse();
                }
            })
            .expect("both arcs bound the same pair of Faces")
    };
    let forward = sweep(false);
    assert_builds_following(&forward, 2, Volume::Falls);
    for (a, b) in forward.into_iter().zip(sweep(true)) {
        let mut pair = [a, b];
        compare_notched_bodies(&mut pair);
        assert_faces(&pair, |radius| if radius < 12.0 { 22 } else { 21 });
    }
}

/// Move the last selection along its local normal, optionally before the preceding edge treatment.
fn shift_selection(runner: &TestRunner, test: &PartTest, values: &[f64], move_first: bool) -> Vec<SweepPoint> {
    runner
        .sweep_file(test, values, |file, shift| {
            let features = file["features"].as_array_mut().expect("features in order");
            let end = features.len();
            features[end - 1]["motion"]["shift"][2] = shift.into();
            if move_first {
                features.swap(end - 2, end - 1);
            }
        })
        .expect("the last selection shifts along its normal")
}

/// Equal increments along the pipe restore equal volumes of material. Each slice of
/// the straight part of the slot has the same section, including the two rounds.
#[test]
fn the_end_of_a_slot_slides_along_both_walls_without_a_step() {
    const SHIFTS: [f64; 3] = [1.0, 2.0, 3.0];
    const FACES: u32 = 34;
    let test = part_test("bugs/slide-the-end-of-a-rounded-slot-along-both-tangent-walls");
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let points = shift_selection(&runner, &test, &SHIFTS, false);
    assert_builds_following(&points, 1, Volume::Rises);
    assert_faces(&points, |_| FACES);
    let [a, b, c] = points.as_slice() else {
        panic!("one measurement per shift")
    };
    let added = |first: &SweepPoint, last: &SweepPoint| last.bodies[0].volume - first.bodies[0].volume;
    let accuracy = volume_accuracy(a) + 2.0 * volume_accuracy(b) + volume_accuracy(c);
    assert!((added(a, b) - added(b, c)).abs() <= accuracy);
    for point in points {
        assert_eq!(point.bodies[0].genus, 1);
    }
}

/// Shift a Face before and after the preceding edge treatment. Both selections refer to the sharp solid.
fn shifts_in_both_orders(
    runner: &TestRunner,
    test: &PartTest,
    shifts: &[f64],
) -> impl Iterator<Item = [SweepPoint; 2]> {
    let sweep = |move_first| shift_selection(runner, test, shifts, move_first);
    sweep(false).into_iter().zip(sweep(true)).map(|(a, b)| [a, b])
}

#[test]
fn the_end_planes_touch_the_boss_as_it_rises_past_the_square_sections() {
    use pm_numerics::acos;
    use std::f64::consts::PI;

    // Dimensions in mm of the block, the cylindrical extrusion and the two rim rounds.
    const WIDTH: f64 = 79.79730142129434;
    const HEIGHT: f64 = 69.17229214230099;
    const DEPTH: f64 = 42.0;
    const LENGTH: f64 = 74.0;
    const RADIUS: f64 = 15.51904391043376;
    const ROUND: f64 = 18.0;
    // The local pivot follows the Face. Its position differs between the sharp and rounded blocks.
    // These are the two axis heights after the rotation and before the downward shift, in sweep order.
    const HEIGHTS: [f64; 2] = [15.02201164007824, 15.022119980728183];
    // The cylinder no longer reaches the top contact at 12.55 mm. The square end clears it below the base.
    // At 28 through 30 mm, extending the bands through the boss would pick up the opposite end of the block.
    // The boss still cuts the guide at 30.5 mm and detaches before the shift reaches 31 mm.
    const SHIFTS: [f64; 15] = [
        12.55, 12.99, 13.0, 13.01, 14.0, 14.9, 15.0, 15.02, 15.03, 27.0, 27.99, 28.0, 29.0, 30.0, 30.5,
    ];
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let test = part_test("bugs/shift-a-cylindrical-boss-through-a-rounded-block");
    for pair in shifts_in_both_orders(&runner, &test, &SHIFTS) {
        assert_material_within_resolution(&pair, 0);
        for (result, axis) in pair.into_iter().zip(HEIGHTS) {
            let z = axis - result.value;
            let half = sqrt(RADIUS * RADIUS - z * z);
            let overlap = RADIUS * RADIUS * acos(-z / RADIUS) + z * half;
            let sharp = WIDTH * HEIGHT * DEPTH + PI * RADIUS * RADIUS * LENGTH - overlap * DEPTH;
            // The missing corner has the area of a square less a quadrant. Its first moment about the base is
            // the integral of half the squared height of the arc. Each tangent plane shortens the cut at height h
            // by h times its slope, so the two ends restore twice that moment times the slope.
            let corner = (1.0 - PI / 4.0) * ROUND * ROUND;
            let moment = (5.0 / 6.0 - PI / 4.0) * ROUND * ROUND * ROUND;
            let slope = if z > 0.0 { z / half } else { 0.0 };
            let expected = sharp - (WIDTH - 2.0 * half) * corner + 2.0 * slope * moment;
            let body = &result.bodies[0];
            assert!(
                (body.volume - expected).abs() <= body.area * LINEAR_RESOLUTION,
                "shift {}: expected {expected}, got {}",
                result.value,
                body.volume
            );
        }
    }
}

#[test]
fn the_two_rounds_keep_their_incident_rims_as_the_boss_moves_down_the_block() {
    // At 17 and 22 mm the rim intersections fall just beyond the stations of the guide ends.
    // Moving first at 15.022 mm puts the crossings just short of them.
    const SHIFTS: [f64; 9] = [15.022, 16.0, 16.99, 17.0, 17.01, 20.0, 21.99, 22.0, 22.01];
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let test = part_test("bugs/shift-a-cylindrical-boss-through-a-rounded-block");
    for pair in shifts_in_both_orders(&runner, &test, &SHIFTS) {
        assert_material_within_resolution(&pair, 0);
        assert_faces(&pair, |_| 13);
    }
}

#[test]
fn moving_the_end_wall_before_or_after_chamfering_the_notch_leaves_the_same_material() {
    // The short arc on the far side of the notch stays sharp. Move the opposite
    // wall in both directions and bracket the 6 mm extension.
    const SHIFTS: [f64; 5] = [-6.0, -0.1, 5.9, 6.0, 6.1];
    let test = part_test("bugs/move-the-end-wall-of-a-chamfered-notch");
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    for mut pair in shifts_in_both_orders(&runner, &test, &SHIFTS) {
        compare_notched_bodies(&mut pair);
        assert_faces(&pair, |_| 26);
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
fn the_two_rims_of_a_bore_close_against_each_other_above_a_pocket() {
    // At distance d from the bore axis the two circular sections cut a height
    // h = r − √(r² − max(24+r−d,0)²) from each end of the extrusion. Integrate
    // max(24−2h,0) over the footprint, max(4−h,0) over the pocket instead.
    const RADII: [f64; 3] = [48.0, 49.0, 50.0];
    const VOLUMES: [f64; 3] = [23865.499282157, 23377.281904265, 22879.758189303];
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let test = part_test("bugs/inner-face-of-a-bore-rounded-r49-breaks-through");
    let points = runner.sweep_fillet(&test, "Fillet 1", &RADII).expect("a single Fillet");
    assert_builds_following(&points, 1, Volume::Falls);
    assert_faces(&points, |_| 14);
    for (p, volume) in points.iter().zip(VOLUMES) {
        let body = &p.bodies[0];
        assert_eq!((body.genus, body.shells), (0, 1));
        assert_eq!(body.face_names, points[0].bodies[0].face_names);
        assert!(
            (body.volume - volume).abs() <= body.area * LINEAR_RESOLUTION,
            "r = {}",
            p.value
        );
    }
}

#[test]
fn a_round_trimmed_to_one_tangent_contact_obeys_the_overflow_policy() {
    // The rolling centre is on the offsets of the two supports. The walls cut
    // off the second contact. Vary the radius by a millimetre on either side.
    const RADII: [f64; 3] = [329.0, 330.0, 331.0];
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let test = part_test("bugs/two-rounded-spheres-cut-by-two-prisms-one-edge-r330");
    let points = runner.sweep_fillet(&test, "Fillet 25", &RADII).expect("a single round");
    assert_builds_following(&points, 1, Volume::Falls);
    assert_faces(&points, |_| 5);
    for pair in points.windows(2) {
        assert_eq!(pair[0].bodies[0].face_names, pair[1].bodies[0].face_names);
    }
    let edited = |field: &str, value: serde_json::Value| {
        runner
            .sweep_file(&test, &[RADII[1]], |file, _| {
                let last = file["features"]
                    .as_array_mut()
                    .expect("feature list")
                    .last_mut()
                    .expect("final round");
                last[field] = value.clone();
            })
            .expect("a valid feature option")
    };
    let surface = edited("overflow", "KeepSurface".into());
    assert_builds_following(&surface, 1, Volume::Falls);
    assert_eq!(surface[0].bodies, points[1].bodies);
    let kept = edited("overflow", "KeepEdge".into());
    assert_fails_cleanly(&kept, 1, "Fillet 25");
    assert!(matches!(&kept[0].outcome,TestOutcome::FeatureFailed{error,..} if error=="Operation.Blend.Overflow"));
    let before = edited("suppressed", true.into());
    assert_builds_following(&before, 1, Volume::Falls);
    assert_eq!(kept[0].bodies, before[0].bodies);
}

#[test]
fn a_sweep_reports_a_radius_at_which_the_fillet_fails_with_the_body_before_it() {
    // The ball of this round reaches past the side of the block: it would stand on the edge there and on the top edge
    // of the boss at once.
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let points = runner
        .sweep_fillet(&part_test(FOOT_TEST), "Fillet 4", &[30.0])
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
    let measured = 2.0 * volume_accuracy(&points[0]);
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

/// The smallest radius from which the sweeps of [`START_EDGE_FILLET`] run without a gap: 2.75. Below it
/// [`SECOND_BASE_FILLET`], of r = 2, fails on a round hardly larger than itself, with Operation.Blend.TooBig up to 2.5.
/// From 2.75 to 3.25 it failed with Operation.Blend.NotManifold while the cross section through a point of a blend
/// surface was sought in the plane of the edge, not in that of its circle.
const START_EDGE_SMALLEST: f64 = 2.75;

/// The radius of [`SECOND_BASE_FILLET`], 2: after a [`START_EDGE_FILLET`] of the same radius its ball stands still on that
/// round, whose path is neither a line nor a circle, and a sphere closes the corner. The volume, 658243.3231, is that of
/// both rounds in the other order and of the quartic through those at 2.75, 3, 3.5, 4 and 5.
const START_EDGE_EQUAL: f64 = 2.0;

/// The faces of the body with both rounds of the radius [`START_EDGE_EQUAL`]: the six of the body after
/// [`START_EDGE_FILLET`], the rounds of [`SECOND_BASE_FILLET`] along two edges and the sphere between them.
const START_EDGE_EQUAL_FACES: u32 = 9;

/// Radii below [`START_EDGE_SMALLEST`] at which [`SECOND_BASE_FILLET`] fails cleanly, not as a bug.
const START_EDGE_BELOW: [f64; 2] = [1.0, 2.5];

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

/// Sweeps [`START_EDGE_FILLET`] at [`START_EDGE_EQUAL`] and [`START_EDGE_SMALLEST`], in steps of `step` above it up to
/// [`START_EDGE_LARGEST`] and at the two ends of [`START_EDGE_NARROW_STRIP`], with [`SECOND_BASE_FILLET`] after it: both
/// build at every radius with a falling volume and the faces of [`START_EDGE_FACES`] ([`START_EDGE_EQUAL_FACES`]), and [`SECOND_BASE_FILLET`] fails cleanly at the radii of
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
    let mut swept: Vec<f64> = [START_EDGE_EQUAL, START_EDGE_SMALLEST, narrow_from, narrow_to]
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
        if r < START_EDGE_SMALLEST - half {
            START_EDGE_EQUAL_FACES
        } else if r < narrow_from - half {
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

/// The helical sheet has a 50 mm pitch. At 6 mm the sides meet on successive turns. At 16 mm
/// the two skins themselves meet. At 26 mm the requested skin ends within the trim.
#[test]
fn the_sides_of_a_thickened_helical_round_can_cross_before_its_layers_do() {
    use pm_analysis::AnalysisWorld;
    use pm_face_algorithms::FaceAlgorithmsBodyRef;
    use pm_features::{Feature, FeatureError, OperationError, ThickenFeature};
    use pm_geometry::Surface;
    use pm_operations::{SkinError, ThickenError};
    use pm_oriented_geometry::OrientedShellRef;
    use pm_topology::BodyKind;

    let test = part_test("bugs/unite-the-overlapping-turns-of-a-thickened-helical-round");
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let mut part = runner.regenerated(&test).expect("the saved sheet opens");
    let last = part.features().len() - 1;
    let Feature::Thicken(original) = part.features()[last].clone() else {
        panic!("a final thickening")
    };
    let sheet = part.state_before(last).expect("the input").bodies()[0];
    for thickness in [4.0, 6.0, 16.0, 26.0] {
        let thicken = ThickenFeature::new(
            original.header().name().clone(),
            original.sheets().to_vec(),
            thickness,
            original.side(),
        );
        part.replace(last, Feature::Thicken(thicken));
        let result = part.regenerate(last);
        let state = part.current();
        if thickness == 26.0 {
            let FeatureError::Operation(failure) = result.expect_err("the local skin folds").error else {
                panic!("an operation failure")
            };
            assert_eq!(state.bodies(), &[sheet]);
            let input = state.world().body(sheet);
            assert_eq!(input.kind(), BodyKind::Sheet);
            assert_eq!(input.faces().count(), 1);
            assert_eq!(input.edges().count(), 4);
            let OperationError::Thicken(ThickenError::Skin(SkinError::SurfaceEnds(face))) = failure.error else {
                panic!("the end of the Surface, got {:?}", failure.error)
            };
            assert_eq!(face, input.faces().next().expect("one face").id());
            assert_eq!(failure.objects.len(), 1);
            continue;
        }
        result.expect("one regular solid");
        assert_eq!(state.bodies().len(), 1);
        let id = state.bodies()[0];
        let body = state.world().body(id);
        assert_eq!(body.kind(), BodyKind::Solid);
        assert_eq!(body.shells().count(), 1);
        let shell = body.shells().next().expect("one Shell");
        assert_eq!(shell.genus().unwrap(), usize::from(thickness != 4.0));
        assert_eq!(body.crossing_faces(), None);
        assert!(state.world().deep_check(Some(id)).is_empty());
        assert!(state.world().fold_check(Some(id)).is_empty());
        let mut skins_meet = false;
        let mut side_edges = 0;
        for edge in body.edges() {
            let mut lanes = edge.lanes();
            let a = lanes.next().unwrap().face();
            let b = lanes.next().unwrap().face();
            match (a.surface(), b.surface()) {
                (Surface::Blend(_), Surface::Blend(_)) => skins_meet |= a.facing() != b.facing(),
                (Surface::Loft(_), Surface::Loft(_)) => side_edges += 1,
                _ => {}
            }
        }
        // The four original corner lines join the ends to the longitudinal sides.
        assert_eq!(side_edges > 4, thickness != 4.0);
        assert_eq!(skins_meet, thickness == 16.0);
    }
}

/// The oblique rail turns at the joint of the straight and circular parts of the Sweep.
const CREASE_RAIL: &str = "bugs/chamfer-a-rail-across-two-creases";

/// A narrow cut, the two sides of the nominal width and a cut across most of the narrower Face.
const CREASE_WIDTHS: [f64; 5] = [0.1, 2.9, 3.0, 3.1, 7.0];

#[test]
fn the_chamfer_of_a_rail_with_two_creases_builds_alike_in_both_selection_orders() {
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let sweep = |reverse: bool| {
        runner
            .sweep_file(&part_test(CREASE_RAIL), &CREASE_WIDTHS, |file, width| {
                let chamfer = file["features"].as_array_mut().unwrap().last_mut().unwrap();
                let set = &mut chamfer["sets"][0];
                set["measure"]["width"] = width.into();
                if reverse {
                    set["targets"].as_array_mut().unwrap().reverse();
                }
            })
            .expect("the part has an equal-width chamfer")
    };
    let forward = sweep(false);
    let reverse = sweep(true);
    assert_builds_following(&forward, 1, Volume::Falls);
    assert_builds_following(&reverse, 1, Volume::Falls);
    for (a, b) in forward.iter().zip(&reverse) {
        assert_eq!(a.bodies, b.bodies, "width = {}", a.value);
    }
}

/// The fitted band first folds internally between the two smallest radii.
/// The two new cusps and their shared Edge leave the genus and the contacts unchanged.
#[test]
fn the_rolling_band_of_a_drafted_boss_keeps_both_contacts_when_its_interior_folds() {
    let test = part_test("bugs/trim-the-interior-fold-of-a-round-on-a-drafted-boss");
    let radii = [1.575, 1.6, 1.99, 2.0, 2.01];
    let sweep = TestRunner::new(repository_parts(), Timing::Reported)
        .sweep_fillet(&test, "Fillet 3", &radii)
        .expect("round on the drafted boss");
    assert_eq!(sweep.len(), radii.len());
    assert_builds_following(&sweep, 1, Volume::Rises);
    for (i, p) in sweep.iter().enumerate() {
        let body = &p.bodies[0];
        let (edges, vertices) = if i == 0 { (285, 168) } else { (286, 170) };
        assert!(body.solid && body.shells == 1);
        assert_eq!(
            (body.faces, body.edges, body.vertices, body.genus),
            (121, edges, vertices, 5),
            "r = {}",
            p.value
        );
    }
}

/// At 17 mm the common Face still runs between the two bands. Beyond that neck the
/// two outside portions survive separately and the bands meet along an inward Edge.
#[test]
fn the_two_lobes_of_a_cut_solid_round_to_a_common_ridge_in_either_order() {
    use pm_analysis::AnalysisWorld;
    use pm_face_algorithms::{FaceAlgorithmsBodyRef, FaceAlgorithmsEdgeRef};

    let test = part_test("bugs/round-of-two-spheres-cut-by-a-revolved-arc-r18");
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let radii = [17.0, 17.5, 18.0, 21.0];
    let forward = runner
        .sweep_fillet(&test, "Fillet 6", &radii)
        .expect("two selected rims");
    let reversed = runner
        .sweep_file(&test, &radii, |file, radius| {
            let features = file["features"].as_array_mut().expect("features in order");
            let set = &mut features.last_mut().expect("the last Fillet")["sets"][0];
            set["radius"] = radius.into();
            set["targets"].as_array_mut().expect("the two rims").reverse();
        })
        .expect("the reversed selection");
    assert_builds_following(&forward, 1, Volume::Falls);
    assert_eq!(forward.len(), radii.len());
    assert_eq!(reversed.len(), radii.len());
    for (a, b) in forward.into_iter().zip(reversed) {
        let pair = [a, b];
        assert_material_within_resolution(&pair, 0);
        assert_eq!(pair[0].bodies[0].face_names, pair[1].bodies[0].face_names);
    }
    let part = runner.regenerated(&test).expect("the bands meet");
    let state = part.current();
    let world = state.world();
    let body = world.body(state.bodies()[0]);
    assert!(body.crossing_faces().is_none());
    assert!(world.deep_check(Some(body.id())).is_empty());
    assert!(world.fold_check(Some(body.id())).is_empty());
    let ridges = body
        .edges()
        .filter(|e| e.faces().all(|face| face.blend().is_some()) && e.middle_convexity().is_concave());
    assert_eq!(ridges.count(), 1);
}

/// How far the points of a sketch are moved at most, in mm: from below the rounding of the coordinates of a part to ten
/// times the target of the solver of the sketches, which leaves them anywhere within it. Two steps per decade.
const NOISE: [f64; 11] = [1e-12, 3e-12, 1e-11, 3e-11, 1e-10, 3e-10, 1e-9, 3e-9, 1e-8, 3e-8, 1e-7];

/// The solver leaves the points of a sketch a little beside their exact places, each time elsewhere. Rounds beside a
/// smooth Edge and beside an Edge shorter than their radius, and offsets of a Face that such a round trims, are the
/// same feature wherever in that noise the points lie: the same Faces under the same names, with the volume moved by no
/// more than the points are.
#[test]
fn the_noise_of_a_solved_sketch_changes_no_round_and_no_offset_beside_it() {
    const PARTS: [&str; 5] = [
        "bugs/round-below-a-boss-that-reaches-0-23-beyond-a-wall",
        "bugs/round-that-ends-at-a-smooth-edge-to-a-rounded-corner",
        "bugs/offset-the-end-of-a-round-at-a-rounded-corner",
        "bugs/offset-the-end-of-a-round-at-a-corner-rounded-by-13-367",
        "bugs/offset-beside-a-round-after-a-change-of-depth",
    ];
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let amounts: Vec<f64> = std::iter::once(0.0).chain(NOISE).collect();
    for name in PARTS {
        let points = runner
            .sweep_file(&part_test(name), &amounts, |file, amount| {
                let mut random = SplitMix64::new(amount.to_bits());
                let features = file["features"].as_array_mut().expect("features in order");
                for sketch in features.iter_mut().filter(|f| f["spec"]["type"] == "sketch") {
                    let points = sketch["content"]["sketch"]["points"].as_array_mut();
                    for point in points.expect("the points of a sketch") {
                        for x in point["position"].as_array_mut().expect("two coordinates") {
                            let at = x.as_f64().expect("a coordinate");
                            *x = (at + random.between(-amount, amount)).into();
                        }
                    }
                }
            })
            .expect("the part with moved points");
        let still = &points[0].bodies[0];
        for p in &points {
            assert_eq!(p.outcome, TestOutcome::Built, "{name} moved by {}", p.value);
            assert!(p.failures.is_empty(), "{name} moved by {}: {:?}", p.value, p.failures);
            assert_eq!(p.bodies.len(), 1, "{name} moved by {}", p.value);
            let body = &p.bodies[0];
            assert_eq!(body.face_names, still.face_names, "{name} moved by {}", p.value);
            assert_eq!(
                (body.edges, body.vertices),
                (still.edges, still.vertices),
                "{name} moved by {}",
                p.value
            );
            // A point moves by its amount along both axes, and no Face moves farther than its points.
            let moved = 2.0 * p.value * still.area + volume_accuracy(p);
            assert!(
                (body.volume - still.volume).abs() <= moved,
                "{name} moved by {}: the volume {} for {}",
                p.value,
                body.volume,
                still.volume
            );
        }
    }
}
