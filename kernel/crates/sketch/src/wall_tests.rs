//! Tests of the walls of thin features ([`Sketch::walls`]): areas and loops against closed forms, the union of walls,
//! the regions, the failures and the names; and of the areas beside a contour in which a rib grows
//! ([`crate::SketchContour::beside`]): areas against closed forms and a quadrature, extended chains that meet
//! themselves, the independence of the reach, the failures and the names.

use std::f64::consts::{FRAC_PI_2, PI};

use pm_geometry::{Circle, CubicEnds, CurveEval, Frame};
use pm_naming::{Name, Token};
use pm_numerics::{FIT_ACCURACY, Vec3, acos, atan2, cos, sin, sqrt};

use crate::curve::EntityCurve;
use crate::error::SketchError;
use crate::id::EntityId;
use crate::profiles::SketchProfile;
use crate::sketch::Sketch;
use crate::test_support::{arc, build, circle, empty, entity_id, ground, line, point, sketch_name, spline_edits};
use crate::wall::ContourSide;

/// The number of points the brute-force count of a band ([`band_area_on_grid`]) samples its curve at: chords of
/// about a twentieth of a unit on a curve of about 40, whose sagitta changes the area far below the count's error.
const BAND_SAMPLES: usize = 800;

/// The step of the grid of [`band_area_on_grid`]: each cell the boundary passes adds an error of at most its area,
/// about two thousand cells of either sign along a boundary of about 85, a few hundredths in all.
const GRID_STEP: f64 = 0.05;

/// The radius at the start of the spiral of the test of a band that covers itself.
const SPIRAL_START: f64 = 6.0;

/// How much the radius of that spiral shrinks per radian: 1.2 per turn, less than the thickness of its wall.
const SPIRAL_SHRINK: f64 = 0.6 / PI;

/// The area of a profile: that of its outer contour less those of its holes.
fn area(profile: &SketchProfile) -> f64 {
    profile.loops.iter().map(|l| l.signed_area().expect("converges")).sum()
}

/// The area of all profiles.
fn total(profiles: &[SketchProfile]) -> f64 {
    profiles.iter().map(area).sum()
}

/// The box of the outer contours of all profiles as (min, max) in the plane.
fn extent(profiles: &[SketchProfile]) -> (Vec3, Vec3) {
    let b = profiles
        .iter()
        .flat_map(|p| &p.loops[0].segments)
        .fold(pm_numerics::Box3::empty(), |b, s| b.union(&s.bounding_box()));
    (b.min, b.max)
}

/// Checks the invariant of a profile: the outer contour counterclockwise, the holes clockwise, every loop closed.
fn check(profile: &SketchProfile) {
    assert!(
        profile.loops[0].signed_area().expect("converges") > 0.0,
        "the outer contour runs counterclockwise"
    );
    for (k, lane) in profile.loops.iter().enumerate().skip(1) {
        assert!(
            lane.signed_area().expect("converges") < 0.0,
            "the hole {k} runs clockwise"
        );
    }
    for lane in &profile.loops {
        let n = lane.segments.len();
        for (i, s) in lane.segments.iter().enumerate() {
            let next = &lane.segments[(i + 1) % n];
            let (end, start) = (s.curve.eval(s.end_parameter()), next.curve.eval(next.start_parameter()));
            assert!(end.dist(start) < 1e-5, "the segments {i} and {} meet", (i + 1) % n);
        }
    }
    assert!(!profile.sources.is_empty() && profile.sources.is_sorted());
}

/// The name `Front(E)` or `Back(E)` the sketch gives the moved piece of the entity `e`.
fn moved(s: &Sketch, role: Token, e: EntityId) -> Name {
    Name::created(s.name().clone(), role, vec![s.entity(e).name.clone()])
}

/// The names of the segments of all loops of all profiles, sorted, each once.
fn names(profiles: &[SketchProfile]) -> Vec<Name> {
    let mut all: Vec<Name> = profiles
        .iter()
        .flat_map(|p| p.loops.iter().flat_map(|l| l.segments.iter().map(|s| s.entity.clone())))
        .collect();
    all.sort();
    all.dedup();
    all
}

/// The walls of the entities with the distances, all expected to succeed and to keep the invariant.
fn walls(s: &Sketch, entities: &[EntityId], front: f64, back: f64) -> Vec<SketchProfile> {
    let profiles = s.walls(&[], entities, front, back).expect("walls");
    profiles.iter().for_each(check);
    profiles
}

/// Whether the first contour of the entities runs from left to right at its start (+x).
fn runs_right(s: &Sketch, entities: &[EntityId]) -> bool {
    let contour = &s.contours(&[], entities).expect("a contour")[0];
    contour.corners[1].x > contour.corners[0].x
}

/// The winding number of the closed polygon through `corners` about `p`.
fn polygon_winding(corners: &[Vec3], p: Vec3) -> i32 {
    let n = corners.len();
    let mut winding = 0;
    for i in 0..n {
        let (a, b) = (corners[i], corners[(i + 1) % n]);
        let side = (b.x - a.x) * (p.y - a.y) - (p.x - a.x) * (b.y - a.y);
        if a.y <= p.y && b.y > p.y && side > 0.0 {
            winding += 1;
        } else if a.y > p.y && b.y <= p.y && side < 0.0 {
            winding -= 1;
        }
    }
    winding
}

/// The area where the band about `curve` of half width `half` winds at least once, counted brute force: the band as
/// the polygon of the curve moved by `half` to its right and back along its left (counterclockwise about the band,
/// as a wall loop runs), closed by straight caps, sampled at
/// [`BAND_SAMPLES`] points, and the centres of the cells of a grid of [`GRID_STEP`] over its box counted where the
/// polygon winds about them at least once. Independent of the arrangement the walls are cut with.
fn band_area_on_grid(curve: &EntityCurve, half: f64) -> f64 {
    let at = |k: usize| curve.t0 + (curve.t1 - curve.t0) * k as f64 / BAND_SAMPLES as f64;
    let moved = |k: usize, side: f64| {
        let t = at(k);
        let left = Vec3::Z
            .cross(curve.curve.derivative(t))
            .normalized()
            .expect("a regular curve");
        curve.curve.eval(t) + left * (side * half)
    };
    let polygon: Vec<Vec3> = (0..=BAND_SAMPLES)
        .map(|k| moved(k, -1.0))
        .chain((0..=BAND_SAMPLES).rev().map(|k| moved(k, 1.0)))
        .collect();
    let b = pm_numerics::Box3::from_points(polygon.iter().copied());
    let (columns, rows) = (
        ((b.max.x - b.min.x) / GRID_STEP).ceil() as usize,
        ((b.max.y - b.min.y) / GRID_STEP).ceil() as usize,
    );
    let mut cells = 0usize;
    for i in 0..columns {
        for j in 0..rows {
            let centre = Vec3::new(
                b.min.x + (i as f64 + 0.5) * GRID_STEP,
                b.min.y + (j as f64 + 0.5) * GRID_STEP,
                0.0,
            );
            if polygon_winding(&polygon, centre) >= 1 {
                cells += 1;
            }
        }
    }
    cells as f64 * GRID_STEP * GRID_STEP
}

#[test]
fn a_side_names_its_role_signs_its_distance_and_points_its_normal_to_the_right_or_left() {
    assert_eq!(ContourSide::Front.role(), Token::Front);
    assert_eq!(ContourSide::Back.role(), Token::Back);
    assert_eq!(ContourSide::Front.signed(2.0), -2.0);
    assert_eq!(ContourSide::Back.signed(2.0), 2.0);
    // The signed distance moves to the left for a positive sign: along it lies the normal of the side.
    let travel = Vec3::new(3.0, 4.0, 0.0);
    let left = Vec3::Z.cross(travel).normalized().expect("a direction");
    for side in [ContourSide::Front, ContourSide::Back] {
        assert!(side.normal(travel).dist(left * side.signed(1.0)) < 1e-15, "{side:?}");
    }
}

#[test]
fn the_normals_towards_a_point_follow_the_direction_of_travel_of_every_segment() {
    // A U of three lines; each segment of its contour runs from one corner to the next, whichever way the contour
    // runs, and the point 1 off the middle of a segment lies at the distance 1 from it, its foot the middle.
    let mut s = empty();
    let p = [(0.0, 10.0), (0.0, 0.0), (20.0, 0.0), (20.0, 10.0)].map(|(x, y)| point(&mut s, x, y));
    let u = [
        line(&mut s, p[0], p[1]),
        line(&mut s, p[1], p[2]),
        line(&mut s, p[2], p[3]),
    ];
    let contour = &s.contours(&[], &u).expect("a contour")[0];
    for k in 0..3 {
        let (from, to) = (contour.corners[k], contour.corners[k + 1]);
        let front = ContourSide::Front.normal(to - from);
        let off = (from + to) * 0.5 + front;
        let normals = contour.normals_towards(ContourSide::Front, off);
        assert_eq!(normals.len(), 3);
        assert!((normals[k].distance - 1.0).abs() < 1e-12);
        assert!(normals[k].foot.dist((from + to) * 0.5) < 1e-12);
        assert!(normals[k].normal.dist(front) < 1e-15);
        assert!(contour.normals_towards(ContourSide::Back, off)[k].normal.dist(-front) < 1e-15);
    }
}

#[test]
fn a_v_keeps_its_wall_inside_up_to_the_crossing_of_its_legs_and_mitres_it_outside() {
    // Two legs of 10 from the apex at the origin, along +x and at 30° to it. Inside, the moved legs cross on the
    // bisector, t·cot 15° from the apex along each leg: two trapezoids, t·(2 L − t·cot 15°), nothing beyond the other
    // leg. Outside, the mitre adds the kite t²·tan 75° = t²·cot 15°. cot 15° = 2 + √3.
    let mut s = empty();
    let half_root = sqrt(3.0) / 2.0;
    let p = [(10.0, 0.0), (0.0, 0.0), (10.0 * half_root, 5.0)].map(|(x, y)| point(&mut s, x, y));
    let legs = [line(&mut s, p[0], p[1]), line(&mut s, p[1], p[2])];
    let contour = &s.contours(&[], &legs).expect("a contour")[0];
    // From (10, 0) the contour turns right at the apex, so its front (right) lies inside.
    let front_inside = contour.corners[0].y.abs() < 1e-12;
    let (inside, outside) = if front_inside {
        ((1.0, 0.0), (0.0, 1.0))
    } else {
        ((0.0, 1.0), (1.0, 0.0))
    };
    let cot = 2.0 + sqrt(3.0);
    let inner = walls(&s, &legs, inside.0, inside.1);
    assert_eq!(inner.len(), 1);
    assert!((area(&inner[0]) - (20.0 - cot)).abs() < 1e-9, "{}", area(&inner[0]));
    let (min, max) = extent(&inner);
    assert!(
        min.y.abs() < 1e-9 && (max.y - 5.0).abs() < 1e-9,
        "within the legs: {min:?} {max:?}"
    );
    let outer = walls(&s, &legs, outside.0, outside.1);
    assert!((total(&outer) - (20.0 + cot)).abs() < 1e-9, "{}", total(&outer));
}

#[test]
fn a_c_whose_tips_overlap_is_one_wall_with_a_hole() {
    // A square of 10 open at the lower left corner: from (0, 0) around to (0, 0.5). Centred by 2, its walls form the
    // frame [−1, 11]² less [1, 9]², but for the corner [−1, 0] × [−1, 0.5] that neither cap reaches; the tips overlap
    // in [0, 1] × [0.5, 1].
    let mut s = empty();
    let p = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0), (0.0, 0.5)].map(|(x, y)| point(&mut s, x, y));
    let c: Vec<EntityId> = (0..4).map(|i| line(&mut s, p[i], p[i + 1])).collect();
    let profiles = walls(&s, &c, 1.0, 1.0);
    assert_eq!(profiles.len(), 1);
    assert_eq!(profiles[0].loops.len(), 2, "the inside of the C is a hole");
    assert!(
        (area(&profiles[0]) - (12.0 * 12.0 - 8.0 * 8.0 - 1.5)).abs() < 1e-9,
        "{}",
        area(&profiles[0])
    );
}

#[test]
fn a_spiral_of_one_spline_whose_turns_overlap_counts_its_band_once() {
    // One spline through points of a spiral of a turn and a quarter, its radius 1.2 smaller after a turn: centred by
    // 1.5, the band of its last quarter overlaps that of its first. A spiral, not an Ω: the feet of an Ω point apart.
    let points: Vec<(f64, f64)> = (0..=10)
        .map(|k| {
            let angle = k as f64 * PI / 4.0;
            let radius = SPIRAL_START - SPIRAL_SHRINK * angle;
            (radius * pm_numerics::cos(angle), radius * pm_numerics::sin(angle))
        })
        .collect();
    let (s, names) = build(&spline_edits(0, &points, CubicEnds::Open([None, None])));
    let spline = entity_id(&s, &names[points.len()][0]);
    let curve = s.entity_curve(spline).expect("valid").expect("a curve");
    let band = 1.5 * curve.curve.length(curve.t0, curve.t1).expect("a length");
    let profiles = walls(&s, &[spline], 0.75, 0.75);
    assert_eq!(profiles.len(), 1);
    let counted = band_area_on_grid(&curve, 0.75);
    let overlap = band - counted;
    assert!(overlap > 0.5, "the tips overlap: {overlap}");
    assert!(
        (area(&profiles[0]) - counted).abs() < overlap / 4.0,
        "{} against {counted}, the band {band}",
        area(&profiles[0])
    );
}

#[test]
fn a_t_is_one_wall_whichever_side_of_its_bar_the_wall_lies_on() {
    // A bar from (−10, 0) to (10, 0) and a stem from (0, 0) up to (0, 10), each with a wall of 1 on one side. On the
    // side of the stem the walls overlap in a square of 1; on the other side they touch along the cap of the stem.
    let mut s = empty();
    let p = [(-10.0, 0.0), (10.0, 0.0), (0.0, 0.0), (0.0, 10.0)].map(|(x, y)| point(&mut s, x, y));
    let tee = [line(&mut s, p[0], p[1]), line(&mut s, p[2], p[3])];
    // Running right, the bar has its front (right) below it.
    let below = if runs_right(&s, &tee[..1]) {
        (1.0, 0.0)
    } else {
        (0.0, 1.0)
    };
    let above = (below.1, below.0);
    for ((front, back), expected) in [(above, 20.0 + 10.0 - 1.0), (below, 20.0 + 10.0)] {
        let profiles = walls(&s, &tee, front, back);
        assert_eq!(profiles.len(), 1, "{front}, {back}");
        assert!(
            (area(&profiles[0]) - expected).abs() < 1e-9,
            "{front}, {back}: {}",
            area(&profiles[0])
        );
    }
}

#[test]
fn a_line_gives_a_rectangle_on_its_front_its_back_or_centred() {
    let mut s = empty();
    let a = point(&mut s, 0.0, 0.0);
    let b = point(&mut s, 10.0, 0.0);
    let l = line(&mut s, a, b);
    // The front lies right of the direction of travel: below the line where it runs to +x.
    let below = if runs_right(&s, &[l]) { -1.0 } else { 1.0 };
    for (front, back, low, high) in [
        (2.0, 0.0, 2.0 * below, 0.0),
        (0.0, 2.0, -2.0 * below, 0.0),
        (1.0, 1.0, -1.0, 1.0),
    ] {
        let profiles = walls(&s, &[l], front, back);
        assert_eq!(profiles.len(), 1);
        assert!((area(&profiles[0]) - 20.0).abs() < 1e-9, "{front}, {back}");
        let (min, max) = extent(&profiles);
        let (lo, hi) = if low < high { (low, high) } else { (high, low) };
        assert!(
            (min.y - lo).abs() < 1e-9 && (max.y - hi).abs() < 1e-9,
            "{front}, {back}: {min:?} {max:?}"
        );
        assert_eq!(profiles[0].sources, vec![s.entity(l).name.clone()]);
        // The caps are named after the points at the ends; a side at the distance 0 keeps its name.
        let mut expected = vec![
            moved(&s, Token::Front, l),
            moved(&s, Token::Back, l),
            s.point(a).name.clone(),
            s.point(b).name.clone(),
        ];
        expected.sort();
        assert_eq!(names(&profiles), expected, "{front}, {back}");
    }
}

#[test]
fn an_l_is_mitred_on_its_outer_side_and_cut_back_on_its_inner_side() {
    // Two legs of 10 at a right angle, from (0, 10) down to the origin and on to (10, 0): the chain turns left, so its
    // front (right) is the outer side of the corner.
    let mut s = empty();
    let p = [(0.0, 10.0), (0.0, 0.0), (10.0, 0.0)].map(|(x, y)| point(&mut s, x, y));
    let legs = [line(&mut s, p[0], p[1]), line(&mut s, p[1], p[2])];
    let contour = &s.contours(&[], &legs).expect("a contour")[0];
    let turns_left = contour.corners[0].y > contour.corners[2].y;
    let (outer, inner) = if turns_left { (2.0, 0.0) } else { (0.0, 2.0) };
    assert!(
        (total(&walls(&s, &legs, outer, inner)) - (2.0 * 20.0 + 4.0)).abs() < 1e-9,
        "outer: t·(L₁ + L₂) + t²"
    );
    assert!(
        (total(&walls(&s, &legs, inner, outer)) - (2.0 * 20.0 - 4.0)).abs() < 1e-9,
        "inner: t·(L₁ + L₂) − t²"
    );
    assert!(
        (total(&walls(&s, &legs, 1.0, 1.0)) - 2.0 * 20.0).abs() < 1e-9,
        "centred: t·(L₁ + L₂)"
    );
    // The mitre reaches the corner of the square on the outer side.
    let (min, _) = extent(&walls(&s, &legs, outer, inner));
    assert!(min.dist(Vec3::new(-2.0, -2.0, 0.0)) < 1e-9);
}

#[test]
fn an_arc_gives_an_annular_sector_and_fails_past_its_centre() {
    // The quarter of the circle of radius 5 about the origin from (5, 0) to (0, 5).
    let mut s = empty();
    let c = point(&mut s, 0.0, 0.0);
    let start = point(&mut s, 5.0, 0.0);
    let mid = point(&mut s, 5.0 * sqrt(0.5), 5.0 * sqrt(0.5));
    let end = point(&mut s, 0.0, 5.0);
    let quarter = arc(&mut s, c, start, mid, end);
    let profiles = walls(&s, &[quarter], 1.0, 1.0);
    assert!((total(&profiles) - FRAC_PI_2 * 5.0 * 2.0).abs() < 1e-9, "φ·r·t");
    // The centre lies on one side: there a distance of the radius and more leaves the moved arc without a length.
    let concave = [
        s.walls(&[], &[quarter], 5.0, 0.0).err(),
        s.walls(&[], &[quarter], 0.0, 5.0).err(),
    ];
    let failed: Vec<_> = concave.iter().flatten().collect();
    assert_eq!(
        failed,
        vec![&SketchError::WallTooThick(s.entity(quarter).name.clone())],
        "one side holds the centre"
    );
    let beyond = [s.walls(&[], &[quarter], 6.0, 0.0), s.walls(&[], &[quarter], 0.0, 6.0)];
    assert_eq!(beyond.iter().filter(|r| r.is_err()).count(), 1);
}

#[test]
fn a_circle_gives_an_annulus_and_a_rectangle_a_frame() {
    let mut s = empty();
    let c = point(&mut s, 3.0, 4.0);
    let ring = circle(&mut s, c, 5.0);
    // Closed, counterclockwise: the front outside.
    let profiles = walls(&s, &[ring], 1.0, 2.0);
    assert_eq!((profiles.len(), profiles[0].loops.len()), (1, 2));
    assert!((area(&profiles[0]) - PI * (36.0 - 9.0)).abs() < 1e-9);
    let mut s = empty();
    let p = [(0.0, 0.0), (10.0, 0.0), (10.0, 6.0), (0.0, 6.0)].map(|(x, y)| point(&mut s, x, y));
    let sides: Vec<EntityId> = (0..4).map(|i| line(&mut s, p[i], p[(i + 1) % 4])).collect();
    let frame = walls(&s, &sides, 1.0, 1.0);
    assert_eq!((frame.len(), frame[0].loops.len()), (1, 2));
    assert!(
        (area(&frame[0]) - (12.0 * 8.0 - 8.0 * 4.0)).abs() < 1e-9,
        "sharp corners outside and inside"
    );
}

#[test]
fn a_slot_has_no_corners_besides_the_joints_of_its_curves() {
    // Two lines of 10 joined by half circles of radius 2: a tangent chain.
    let mut s = empty();
    let p = [(0.0, 0.0), (10.0, 0.0), (10.0, 4.0), (0.0, 4.0)].map(|(x, y)| point(&mut s, x, y));
    let right = point(&mut s, 10.0, 2.0);
    let left = point(&mut s, 0.0, 2.0);
    let right_mid = point(&mut s, 12.0, 2.0);
    let left_mid = point(&mut s, -2.0, 2.0);
    let bottom = line(&mut s, p[0], p[1]);
    let round_right = arc(&mut s, right, p[1], right_mid, p[2]);
    let top = line(&mut s, p[2], p[3]);
    let round_left = arc(&mut s, left, p[3], left_mid, p[0]);
    let profiles = walls(&s, &[bottom, round_right, top, round_left], 1.0, 1.0);
    let slot = |r: f64| 10.0 * 2.0 * r + PI * r * r;
    assert!((total(&profiles) - (slot(3.0) - slot(1.0))).abs() < 1e-9);
    assert!(
        profiles[0].loops.iter().all(|l| l.segments.len() == 4),
        "four pieces per loop"
    );
}

#[test]
fn an_open_spline_has_the_area_of_its_band() {
    // Centred, the area of the band about a curve is its thickness times its length.
    let points = [(0.0, 0.0), (4.0, 3.0), (8.0, -1.0), (12.0, 2.0)];
    let (s, names) = build(&spline_edits(0, &points, CubicEnds::Open([None, None])));
    let spline = entity_id(&s, &names[points.len()][0]);
    let curve = s.entity_curve(spline).expect("valid").expect("a curve");
    let length = curve.curve.length(curve.t0, curve.t1).expect("a length");
    let profiles = walls(&s, &[spline], 0.5, 0.5);
    assert!(
        (total(&profiles) - length).abs() < 100.0 * FIT_ACCURACY,
        "{} against {length}",
        total(&profiles)
    );
}

#[test]
fn walls_that_overlap_or_cross_unite_and_walls_that_touch_in_a_point_do_not() {
    // Two parallel lines 1 apart, each with a wall of 2 centred: one wall from y = −1 to y = 2.
    let mut s = empty();
    let p = [(0.0, 0.0), (10.0, 0.0), (0.0, 1.0), (10.0, 1.0)].map(|(x, y)| point(&mut s, x, y));
    let lower = line(&mut s, p[0], p[1]);
    let upper = line(&mut s, p[2], p[3]);
    let profiles = walls(&s, &[lower, upper], 1.0, 1.0);
    assert_eq!(profiles.len(), 1);
    assert!((area(&profiles[0]) - 30.0).abs() < 1e-9);
    let mut both = vec![s.entity(lower).name.clone(), s.entity(upper).name.clone()];
    both.sort();
    assert_eq!(profiles[0].sources, both);
    // Two lines crossing in their middles: a cross.
    let mut s = empty();
    let p = [(-5.0, 0.0), (5.0, 0.0), (0.0, -5.0), (0.0, 5.0)].map(|(x, y)| point(&mut s, x, y));
    let across = [line(&mut s, p[0], p[1]), line(&mut s, p[2], p[3])];
    let cross = walls(&s, &across, 1.0, 1.0);
    assert_eq!(cross.len(), 1);
    assert!((area(&cross[0]) - (2.0 * 20.0 - 4.0)).abs() < 1e-9);
    // A T whose stem ends on the middle of its bar: two contours, one wall.
    let mut s = empty();
    let p = [(-10.0, 0.0), (10.0, 0.0), (0.0, 0.0), (0.0, 10.0)].map(|(x, y)| point(&mut s, x, y));
    let tee = [line(&mut s, p[0], p[1]), line(&mut s, p[2], p[3])];
    let profiles = walls(&s, &tee, 1.0, 1.0);
    assert_eq!(profiles.len(), 1);
    assert!((area(&profiles[0]) - (40.0 + 20.0 - 2.0)).abs() < 1e-9);
    // Two walls that touch only at the point (10, 0): two profiles.
    let mut s = empty();
    let p = [(0.0, 0.0), (10.0, 0.0), (10.0, 1.0), (20.0, 1.0)].map(|(x, y)| point(&mut s, x, y));
    let first = line(&mut s, p[0], p[1]);
    let second = line(&mut s, p[2], p[3]);
    let (front, back) = if runs_right(&s, &[first]) {
        (1.0, 0.0)
    } else {
        (0.0, 1.0)
    };
    assert_eq!(
        runs_right(&s, &[first]),
        runs_right(&s, &[second]),
        "both lines run the same way"
    );
    let apart = walls(&s, &[first, second], front, back);
    assert_eq!(
        apart.len(),
        2,
        "below the first line and above the second, touching at a point"
    );
    assert!((total(&apart) - 20.0).abs() < 1e-9);
}

#[test]
fn the_wall_of_a_region_is_that_of_its_outline_with_the_front_away_from_it() {
    // A square of 10 with a square hole of 4 in its middle.
    let mut s = empty();
    let outer = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)].map(|(x, y)| point(&mut s, x, y));
    let inner = [(3.0, 3.0), (7.0, 3.0), (7.0, 7.0), (3.0, 7.0)].map(|(x, y)| point(&mut s, x, y));
    let sides: Vec<EntityId> = (0..4).map(|i| line(&mut s, outer[i], outer[(i + 1) % 4])).collect();
    let holes: Vec<EntityId> = (0..4).map(|i| line(&mut s, inner[i], inner[(i + 1) % 4])).collect();
    let regions = s.regions().expect("regions");
    let ring = regions
        .iter()
        .find(|r| r.loops.len() == 2)
        .expect("the region with the hole")
        .name
        .clone();
    let profiles = s.walls(std::slice::from_ref(&ring), &[], 1.0, 0.0).expect("walls");
    profiles.iter().for_each(check);
    // Outside the square and into the hole: two walls that do not touch.
    assert_eq!(profiles.len(), 2);
    assert!((total(&profiles) - ((144.0 - 100.0) + (16.0 - 4.0))).abs() < 1e-9);
    assert!(profiles.iter().all(|p| p.sources == vec![ring.clone()]));
    // The outline chosen as a chain of its entities gives the same wall as the region of the square without its hole.
    let chain = walls(&s, &sides, 1.0, 0.0);
    assert!((total(&chain) - 44.0).abs() < 1e-9);
    // The hole as a chain runs counterclockwise: its front lies outside it, in the region.
    let hole = walls(&s, &holes, 1.0, 0.0);
    assert!((total(&hole) - (36.0 - 16.0)).abs() < 1e-9);
}

#[test]
fn two_neighbouring_regions_give_the_wall_of_their_joined_outline() {
    // A rectangle of 10 by 6 halved by a vertical line: both halves chosen, no wall along the line.
    let mut s = empty();
    let p =
        [(0.0, 0.0), (5.0, 0.0), (10.0, 0.0), (10.0, 6.0), (5.0, 6.0), (0.0, 6.0)].map(|(x, y)| point(&mut s, x, y));
    for i in 0..6 {
        line(&mut s, p[i], p[(i + 1) % 6]);
    }
    line(&mut s, p[1], p[4]);
    let halves: Vec<Name> = s
        .regions()
        .expect("two halves")
        .iter()
        .map(|r| r.name.clone())
        .collect();
    assert_eq!(halves.len(), 2);
    let profiles = s.walls(&halves, &[], 1.0, 1.0).expect("walls");
    profiles.iter().for_each(check);
    assert_eq!(profiles.len(), 1);
    assert!((area(&profiles[0]) - (12.0 * 8.0 - 8.0 * 4.0)).abs() < 1e-9);
    assert_eq!(profiles[0].sources, halves);
}

#[test]
fn a_moved_stretch_of_several_entities_is_named_after_each_whichever_sorts_first() {
    // A square of 10 and a line along its bottom from x = 2 to 6, drawn before the square (sorting first) or after it.
    for short_first in [true, false] {
        let mut s = empty();
        let short_points = [(2.0, 0.0), (6.0, 0.0)].map(|(x, y)| point(&mut s, x, y));
        let early = short_first.then(|| line(&mut s, short_points[0], short_points[1]));
        let p = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)].map(|(x, y)| point(&mut s, x, y));
        let sides: Vec<EntityId> = (0..4).map(|i| line(&mut s, p[i], p[(i + 1) % 4])).collect();
        let short = early.unwrap_or_else(|| line(&mut s, short_points[0], short_points[1]));
        let square: Vec<Name> = s.regions().expect("regions").iter().map(|r| r.name.clone()).collect();
        assert_eq!(square.len(), 1, "the line on the bottom divides nothing");
        let profiles = s.walls(&square, &[], 1.0, 0.0).expect("walls");
        profiles.iter().for_each(check);
        assert!(
            (total(&profiles) - (144.0 - 100.0)).abs() < 1e-9,
            "the line changes no area"
        );
        // The wall's segments on the moved bottom (y = −1) and on the bottom itself (y = 0), each with all its names.
        let on = |y: f64| -> Vec<Vec<Name>> {
            profiles
                .iter()
                .flat_map(|p| p.loops.iter().flat_map(|l| &l.segments))
                .filter(|seg| {
                    let middle = seg.curve.eval(0.5 * (seg.t0 + seg.t1));
                    (middle.y - y).abs() < 1e-9 && (middle.x - 4.0).abs() < 2.0
                })
                .map(|seg| {
                    let mut all: Vec<Name> = seg.entities().cloned().collect();
                    all.sort();
                    all
                })
                .collect()
        };
        for (y, role) in [(-1.0, Token::Front), (0.0, Token::Back)] {
            let mut both = vec![moved(&s, role, sides[0]), moved(&s, role, short)];
            both.sort();
            assert_eq!(on(y), vec![both], "short line first: {short_first}, side {role:?}");
        }
    }
}

#[test]
fn walls_that_cannot_be_built_fail_with_the_entities() {
    // The bottom of a U narrower than its walls.
    let mut s = empty();
    let p = [(0.0, 10.0), (0.0, 0.0), (1.0, 0.0), (1.0, 10.0)].map(|(x, y)| point(&mut s, x, y));
    let u = [
        line(&mut s, p[0], p[1]),
        line(&mut s, p[1], p[2]),
        line(&mut s, p[2], p[3]),
    ];
    let results = [s.walls(&[], &u, 2.0, 0.0).err(), s.walls(&[], &u, 0.0, 2.0).err()];
    assert!(results.contains(&Some(SketchError::WallTooThick(s.entity(u[1]).name.clone()))));
    // A hairpin: the chain runs back the way it came.
    let mut s = empty();
    let p = [(0.0, 0.0), (10.0, 0.0), (5.0, 0.0)].map(|(x, y)| point(&mut s, x, y));
    let pin = [line(&mut s, p[0], p[1]), line(&mut s, p[1], p[2])];
    let mut both = vec![s.entity(pin[0]).name.clone(), s.entity(pin[1]).name.clone()];
    both.sort();
    assert_eq!(
        s.walls(&[], &pin, 1.0, 0.0).err(),
        Some(SketchError::WallReverses(both))
    );
    // A line and an arc whose offsets by 6 to the side the arc turns to, continued, miss each other.
    let mut s = empty();
    let root = sqrt(99.0);
    let p = [(-10.0, 0.0), (0.0, 0.0)].map(|(x, y)| point(&mut s, x, y));
    let centre = point(&mut s, -root, 1.0);
    let (a0, a1) = (pm_numerics::atan2(-1.0, root), pm_numerics::atan2(-1.0, root) + 0.5);
    let along = |a: f64| (-root + 10.0 * pm_numerics::cos(a), 1.0 + 10.0 * pm_numerics::sin(a));
    let (mx, my) = along((a0 + a1) / 2.0);
    let (ex, ey) = along(a1);
    let mid = point(&mut s, mx, my);
    let end = point(&mut s, ex, ey);
    let straight = line(&mut s, p[0], p[1]);
    let bend = arc(&mut s, centre, p[1], mid, end);
    let mut pair = vec![s.entity(straight).name.clone(), s.entity(bend).name.clone()];
    pair.sort();
    let results = [
        s.walls(&[], &[straight, bend], 6.0, 0.0).err(),
        s.walls(&[], &[straight, bend], 0.0, 6.0).err(),
    ];
    assert!(
        results.contains(&Some(SketchError::WallCornerOpen(pair))),
        "{results:?}"
    );
    // Three lines at a point are no chain.
    let mut s = empty();
    let p = [(0.0, 0.0), (1.0, 0.0), (0.0, 1.0), (-1.0, 0.0)].map(|(x, y)| point(&mut s, x, y));
    let star = [
        line(&mut s, p[0], p[1]),
        line(&mut s, p[0], p[2]),
        line(&mut s, p[0], p[3]),
    ];
    assert!(matches!(
        s.walls(&[], &star, 1.0, 1.0).err(),
        Some(SketchError::NotAChain(_))
    ));
}

#[test]
fn a_thickness_below_the_minimum_size_names_the_points_of_the_caps() {
    let mut s = empty();
    let a = point(&mut s, 0.0, 0.0);
    let b = point(&mut s, 10.0, 0.0);
    let l = line(&mut s, a, b);
    let mut ends = vec![s.point(a).name.clone(), s.point(b).name.clone()];
    ends.sort();
    assert_eq!(
        s.walls(&[], &[l], 5e-5, 0.0).err(),
        Some(SketchError::BelowMinimumSize(ends))
    );
}

#[test]
fn a_contour_run_backwards_gives_the_same_wall_with_front_and_back_exchanged() {
    let build_l = |reversed: bool| {
        let mut s = empty();
        let p = [(0.0, 10.0), (0.0, 0.0), (10.0, 0.0)].map(|(x, y)| point(&mut s, x, y));
        let legs = if reversed {
            [line(&mut s, p[2], p[1]), line(&mut s, p[1], p[0])]
        } else {
            [line(&mut s, p[0], p[1]), line(&mut s, p[1], p[2])]
        };
        (s, legs)
    };
    let (s, legs) = build_l(false);
    let (r, back_legs) = build_l(true);
    let start = |s: &Sketch, legs: &[EntityId]| s.contours(&[], legs).expect("a contour")[0].corners[0];
    let forward = start(&s, &legs).dist(start(&r, &back_legs)) < 1e-12;
    let (f, b) = (2.0, 0.5);
    let one = walls(&s, &legs, f, b);
    let other = if forward {
        walls(&r, &back_legs, f, b)
    } else {
        walls(&r, &back_legs, b, f)
    };
    assert!((total(&one) - total(&other)).abs() < 1e-9);
    let (e1, e2) = (extent(&one), extent(&other));
    assert!(e1.0.dist(e2.0) < 1e-9 && e1.1.dist(e2.1) < 1e-9);
}

#[test]
fn the_names_do_not_depend_on_the_thickness() {
    let mut s = empty();
    let p = [(0.0, 10.0), (0.0, 0.0), (10.0, 0.0)].map(|(x, y)| point(&mut s, x, y));
    let legs = [line(&mut s, p[0], p[1]), line(&mut s, p[1], p[2])];
    let thin = names(&walls(&s, &legs, 1.0, 0.0));
    assert_eq!(thin, names(&walls(&s, &legs, 3.0, 0.0)));
    assert_eq!(thin, names(&walls(&s, &legs, 0.5, 0.0)));
    for role in [Token::Front, Token::Back] {
        for leg in legs {
            assert!(thin.contains(&moved(&s, role, leg)));
        }
    }
}

/// The disc about (x, y) with `radius` in the plane of the sketch, as the circle that bounds it.
fn reach(x: f64, y: f64, radius: f64) -> Circle {
    Circle::new(
        Frame::new(Vec3::new(x, y, 0.0), Vec3::Z, Vec3::X).expect("not parallel"),
        radius,
    )
}

/// The areas beside the first contour of the entities on `side` within `reach`, all expected to succeed and to keep
/// the invariant of a profile.
fn beside(s: &Sketch, entities: &[EntityId], side: ContourSide, reach: &Circle) -> Vec<SketchProfile> {
    let contour = &s.contours(&[], entities).expect("a contour")[0];
    let profiles = contour.beside(s, side, reach).expect("areas beside the contour");
    profiles.iter().for_each(check);
    profiles
}

/// The name `Boundary(entities)` the sketch gives the circle of the reach of the contour of `entities`.
fn boundary(s: &Sketch, entities: &[EntityId]) -> Name {
    let sources = entities.iter().map(|&e| s.entity(e).name.clone()).collect();
    Name::created(s.name().clone(), Token::Boundary, sources)
}

/// Whether the first contour of the entities starts at (x, y).
fn starts_at(s: &Sketch, entities: &[EntityId], x: f64, y: f64) -> bool {
    let contour = &s.contours(&[], entities).expect("a contour")[0];
    contour.corners[0].dist(Vec3::new(x, y, 0.0)) < 1e-12
}

/// The sides (right, left) of a contour in the direction the test draws it: front and back where the contour starts
/// where the test draws it from, exchanged where it runs the other way.
fn sides(drawn_forward: bool) -> (ContourSide, ContourSide) {
    if drawn_forward {
        (ContourSide::Front, ContourSide::Back)
    } else {
        (ContourSide::Back, ContourSide::Front)
    }
}

/// The area of the part of the disc of radius `r` beyond a chord at the distance `d` from its centre.
fn segment_area(r: f64, d: f64) -> f64 {
    r * r * acos(d / r) - d * sqrt(r * r - d * d)
}

/// The profiles among `profiles` whose boundary does not reach the circle of the reach of `entities`.
fn enclosed<'a>(s: &Sketch, entities: &[EntityId], profiles: &'a [SketchProfile]) -> Vec<&'a SketchProfile> {
    profiles
        .iter()
        .filter(|p| !names(std::slice::from_ref(*p)).contains(&boundary(s, entities)))
        .collect()
}

#[test]
fn a_line_through_the_reach_divides_it_into_two_parts_that_make_up_the_disc() {
    // A line along y = 0 in a disc of radius 6 about (0, 1): the chord lies 1 below its centre.
    let mut s = empty();
    let a = point(&mut s, -2.0, 0.0);
    let b = point(&mut s, 2.0, 0.0);
    let l = line(&mut s, a, b);
    let disc = reach(0.0, 1.0, 6.0);
    // The front lies right of the direction of travel: below the line where it runs to +x.
    let (below, above) = sides(runs_right(&s, &[l]));
    let lower = beside(&s, &[l], below, &disc);
    let upper = beside(&s, &[l], above, &disc);
    assert_eq!((lower.len(), upper.len()), (1, 1));
    assert!(
        (total(&lower) - segment_area(6.0, 1.0)).abs() < 1e-9,
        "{}",
        total(&lower)
    );
    assert!(
        (total(&lower) + total(&upper) - PI * 36.0).abs() < 1e-9,
        "front and back make up the disc"
    );
    let (min, max) = extent(&lower);
    assert!(max.y.abs() < 1e-9 && (min.y + 5.0).abs() < 1e-9, "{min:?} {max:?}");
    assert_eq!(lower[0].sources, vec![s.entity(l).name.clone()]);
}

#[test]
fn a_line_ending_inside_the_reach_is_extended_to_its_circle_under_the_names_of_its_end_points() {
    let mut s = empty();
    let a = point(&mut s, 1.0, 2.0);
    let b = point(&mut s, 4.0, 6.0);
    let l = line(&mut s, a, b);
    let centre = Vec3::new(2.0, 3.0, 0.0);
    let disc = reach(centre.x, centre.y, 10.0);
    let ends = [s.point(a).name.clone(), s.point(b).name.clone()];
    let contour = &s.contours(&[], &[l]).expect("a contour")[0];
    assert_eq!(contour.reach_boundary(&s), boundary(&s, &[l]));
    for side in [ContourSide::Front, ContourSide::Back] {
        let profiles = beside(&s, &[l], side, &disc);
        assert_eq!(profiles.len(), 1);
        let mut expected = vec![
            s.entity(l).name.clone(),
            ends[0].clone(),
            ends[1].clone(),
            boundary(&s, &[l]),
        ];
        expected.sort();
        assert_eq!(names(&profiles), expected, "{side:?}");
        // The extensions run from the end points along the line to the circle.
        let on_circle = |p: Vec3| ((p - centre).length() - 10.0).abs() < 1e-9;
        for segment in profiles[0].loops[0]
            .segments
            .iter()
            .filter(|g| ends.contains(&g.entity))
        {
            let (start, end) = (
                segment.curve.eval(segment.start_parameter()),
                segment.curve.eval(segment.end_parameter()),
            );
            assert!(
                on_circle(start) != on_circle(end),
                "one end of an extension on the circle"
            );
            let along = (end - start).normalized().expect("a length");
            assert!(along.cross(Vec3::new(0.6, 0.8, 0.0)).length() < 1e-12, "along the line");
        }
    }
}

#[test]
fn a_polyline_bounds_its_areas_with_its_corner() {
    // From (0, 5) down to the origin and on to (5, 0), in a disc of radius 10 about the origin: extended, it runs
    // along the positive y and x axes and cuts off the quarter of the disc on its left.
    let mut s = empty();
    let p = [(0.0, 5.0), (0.0, 0.0), (5.0, 0.0)].map(|(x, y)| point(&mut s, x, y));
    let legs = [line(&mut s, p[0], p[1]), line(&mut s, p[1], p[2])];
    let (right, left) = sides(starts_at(&s, &legs, 0.0, 5.0));
    let disc = reach(0.0, 0.0, 10.0);
    let quarter = beside(&s, &legs, left, &disc);
    let rest = beside(&s, &legs, right, &disc);
    assert!((total(&quarter) - 25.0 * PI).abs() < 1e-9, "{}", total(&quarter));
    assert!((total(&rest) - 75.0 * PI).abs() < 1e-9, "{}", total(&rest));
}

#[test]
fn an_arc_bounds_its_areas_with_itself_and_is_extended_along_its_tangents() {
    // The quarter of the circle of radius 5 about the origin from (5, 0) to (0, 5), counterclockwise, in a disc of
    // radius 10 about the origin: extended down from (5, 0) and to the left from (0, 5).
    let mut s = empty();
    let c = point(&mut s, 0.0, 0.0);
    let start = point(&mut s, 5.0, 0.0);
    let mid = point(&mut s, 5.0 * sqrt(0.5), 5.0 * sqrt(0.5));
    let end = point(&mut s, 0.0, 5.0);
    let quarter = arc(&mut s, c, start, mid, end);
    let (outside, inside) = sides(starts_at(&s, &[quarter], 5.0, 0.0));
    let disc = reach(0.0, 0.0, 10.0);
    // Outside: the disc beyond x = 5 and beyond y = 5 (counting their corner once), and the square between the arc
    // and those lines.
    let corner = 25.0 * PI / 3.0 - 5.0 * sqrt(75.0) + 25.0;
    let square = 25.0 - 25.0 * PI / 4.0;
    let outer = 2.0 * segment_area(10.0, 5.0) - corner + square;
    let front = beside(&s, &[quarter], outside, &disc);
    let back = beside(&s, &[quarter], inside, &disc);
    assert!(
        (total(&front) - outer).abs() < 1e-9,
        "{} against {outer}",
        total(&front)
    );
    assert!((total(&back) - (100.0 * PI - outer)).abs() < 1e-9, "{}", total(&back));
}

/// The number of points [`a_spline_bounds_its_areas_with_itself`] samples the spline at: chords of about a fiftieth of
/// a unit on a curve of about 15, whose sagitta changes the area by far less than the tolerance of the test.
const SPLINE_SAMPLES: usize = 800;

/// The number of pieces [`a_spline_bounds_its_areas_with_itself`] divides the arc of the circle into: the polygon of
/// the arc misses about r²·Δφ³/12 per piece of the angle Δφ, about 10⁻⁵ in all for a radius of 20.
const ARC_SAMPLES: usize = 4000;

/// The area by which [`a_spline_bounds_its_areas_with_itself`] lets the polygon differ: well above what the
/// sampling misses, well below what a wrong side or a wrong extension would change.
const SPLINE_AREA_TOLERANCE: f64 = 1e-2;

#[test]
fn a_spline_bounds_its_areas_with_itself() {
    // The area left of the spline extended along its tangents, against the polygon of the extended spline sampled
    // finely and closed counterclockwise along the circle.
    let points = [(0.0, 0.0), (4.0, 3.0), (8.0, -1.0), (12.0, 2.0)];
    let (s, names) = build(&spline_edits(0, &points, CubicEnds::Open([None, None])));
    let spline = entity_id(&s, &names[points.len()][0]);
    let (centre, radius) = (Vec3::new(6.0, 1.0, 0.0), 20.0);
    let disc = reach(centre.x, centre.y, radius);
    let contour = &s.contours(&[], &[spline]).expect("a contour")[0];
    let segment = &contour.segments[0];
    let (t0, t1) = (segment.start_parameter(), segment.end_parameter());
    let at = |k: usize| t0 + (t1 - t0) * k as f64 / SPLINE_SAMPLES as f64;
    let travel = |t: f64| {
        let d = segment.curve.derivative(t);
        if segment.reversed { -d } else { d }
    };
    // Where the ray from p along the unit u leaves the circle: p + s·u with |p + s·u − c| = r, s > 0.
    let exit = |p: Vec3, u: Vec3| {
        let w = p - centre;
        let b = w.dot(u);
        p + u * (-b + sqrt(b * b - (w.dot(w) - radius * radius)))
    };
    let into = exit(segment.curve.eval(t0), -travel(t0).normalized().expect("regular"));
    let out = exit(segment.curve.eval(t1), travel(t1).normalized().expect("regular"));
    let mut polygon = vec![into];
    polygon.extend((0..=SPLINE_SAMPLES).map(|k| segment.curve.eval(at(k))));
    polygon.push(out);
    let angle = |p: Vec3| atan2(p.y - centre.y, p.x - centre.x);
    let (from, mut to) = (angle(out), angle(into));
    if to < from {
        to += 2.0 * PI;
    }
    polygon.extend((1..ARC_SAMPLES).map(|k| {
        let phi = from + (to - from) * k as f64 / ARC_SAMPLES as f64;
        centre + Vec3::new(cos(phi), sin(phi), 0.0) * radius
    }));
    let shoelace: f64 = (0..polygon.len())
        .map(|i| {
            let (p, q) = (polygon[i], polygon[(i + 1) % polygon.len()]);
            p.x * q.y - q.x * p.y
        })
        .sum::<f64>()
        / 2.0;
    let left = total(&beside(&s, &[spline], ContourSide::Back, &disc));
    let right = total(&beside(&s, &[spline], ContourSide::Front, &disc));
    assert!(
        (left - shoelace).abs() < SPLINE_AREA_TOLERANCE,
        "{left} against {shoelace}"
    );
    assert!((left + right - PI * radius * radius).abs() < 1e-9);
}

#[test]
fn a_circle_has_its_inside_behind_it_and_the_rest_of_the_reach_in_front() {
    let mut s = empty();
    let c = point(&mut s, 1.0, 2.0);
    let ring = circle(&mut s, c, 3.0);
    let disc = reach(0.0, 0.0, 10.0);
    let back = beside(&s, &[ring], ContourSide::Back, &disc);
    assert_eq!((back.len(), back[0].loops.len()), (1, 1));
    assert!((total(&back) - 9.0 * PI).abs() < 1e-9);
    let front = beside(&s, &[ring], ContourSide::Front, &disc);
    assert_eq!(
        (front.len(), front[0].loops.len()),
        (1, 2),
        "the disc with the inside as a hole"
    );
    assert!((total(&front) - 91.0 * PI).abs() < 1e-9);
}

#[test]
fn a_hook_whose_extension_crosses_it_has_every_area_on_each_side_once() {
    // From the origin to (10, 0), down to (10, −5), back to (5, −5) and up to (5, −2): the extension at the end
    // crosses the first line at (5, 0) and encloses the square [5, 10] × [−5, 0].
    let mut s = empty();
    let p = [(0.0, 0.0), (10.0, 0.0), (10.0, -5.0), (5.0, -5.0), (5.0, -2.0)].map(|(x, y)| point(&mut s, x, y));
    let hook: Vec<EntityId> = (0..4).map(|i| line(&mut s, p[i], p[i + 1])).collect();
    let (right, left) = sides(starts_at(&s, &hook, 0.0, 0.0));
    let r = 20.0;
    let disc = reach(0.0, 0.0, r);
    // Left of the first line before the crossing: the disc above y = 0 and left of x = 5.
    let upper_left = (PI * r * r - segment_area(r, 5.0)) / 2.0;
    let front = beside(&s, &hook, right, &disc);
    let back = beside(&s, &hook, left, &disc);
    assert_eq!((front.len(), back.len()), (2, 2));
    assert!(
        (total(&front) - (PI * r * r - upper_left)).abs() < 1e-9,
        "the square and the rest"
    );
    assert!(
        (total(&back) - (PI * r * r - 25.0)).abs() < 1e-9,
        "the upper left and the rest"
    );
    let square = enclosed(&s, &hook, &front);
    assert_eq!(square.len(), 1);
    assert!((area(square[0]) - 25.0).abs() < 1e-9);
}

#[test]
fn an_arc_of_three_quarters_whose_extensions_cross_has_its_inside_and_its_outside() {
    // Three quarters of the circle of radius 5 about the origin, counterclockwise from (5, 0) to (0, −5): the
    // extensions down from (5, 0) and to the right from (0, −5) cross at (5, −5). The wedge beyond the crossing
    // borders only the extensions and lies on no side.
    let mut s = empty();
    let c = point(&mut s, 0.0, 0.0);
    let start = point(&mut s, 5.0, 0.0);
    let mid = point(&mut s, -5.0 * sqrt(0.5), 5.0 * sqrt(0.5));
    let end = point(&mut s, 0.0, -5.0);
    let three = arc(&mut s, c, start, mid, end);
    let (outside, inside) = sides(starts_at(&s, &[three], 5.0, 0.0));
    let disc = reach(0.0, 0.0, 10.0);
    let loop_area = 75.0 * PI / 4.0 + 25.0;
    let wedge = 25.0 * PI / 3.0 - 5.0 * sqrt(75.0) + 25.0;
    let back = beside(&s, &[three], inside, &disc);
    let front = beside(&s, &[three], outside, &disc);
    assert_eq!((back.len(), front.len()), (1, 1));
    assert!((total(&back) - loop_area).abs() < 1e-9, "{}", total(&back));
    assert!(
        (total(&front) - (100.0 * PI - loop_area - wedge)).abs() < 1e-9,
        "{}",
        total(&front)
    );
}

#[test]
fn the_areas_along_the_chain_do_not_depend_on_the_reach() {
    // The hook of the test above in two reaches: the square it encloses is the same, and as many areas lie on each
    // side.
    let mut s = empty();
    let p = [(0.0, 0.0), (10.0, 0.0), (10.0, -5.0), (5.0, -5.0), (5.0, -2.0)].map(|(x, y)| point(&mut s, x, y));
    let hook: Vec<EntityId> = (0..4).map(|i| line(&mut s, p[i], p[i + 1])).collect();
    let square = |disc: &Circle| -> Vec<Vec3> {
        let mut profiles = beside(&s, &hook, ContourSide::Front, disc);
        profiles.extend(beside(&s, &hook, ContourSide::Back, disc));
        assert_eq!(profiles.len(), 4);
        let inside = enclosed(&s, &hook, &profiles);
        assert_eq!(inside.len(), 1);
        inside[0].loops[0].corners.clone()
    };
    let (small, large) = (square(&reach(0.0, 0.0, 20.0)), square(&reach(7.0, -3.0, 50.0)));
    assert_eq!(small.len(), large.len());
    assert!(small.iter().zip(&large).all(|(a, b)| a.dist(*b) < 1e-12));
}

#[test]
fn a_diagonal_through_the_centre_of_a_square_ends_on_no_short_piece() {
    // The reach of a square of 10 as a rib finds it, the half diagonal grown by a margin: the extended diagonal meets
    // the circle across it, where a rectangle as the reach would have a corner.
    let mut s = empty();
    let a = point(&mut s, 0.0, 0.0);
    let b = point(&mut s, 10.0, 10.0);
    let l = line(&mut s, a, b);
    let r = sqrt(50.0) + 1e-2;
    let disc = reach(5.0, 5.0, r);
    for side in [ContourSide::Front, ContourSide::Back] {
        assert!(
            (total(&beside(&s, &[l], side, &disc)) - PI * r * r / 2.0).abs() < 1e-9,
            "{side:?}"
        );
    }
}

#[test]
fn areas_beside_a_contour_fail_outside_a_planar_sketch_and_on_a_piece_below_the_minimum_size() {
    let mut spatial = Sketch::new_spatial(sketch_name(), ground());
    let a = point(&mut spatial, 0.0, 0.0);
    let b = point(&mut spatial, 1.0, 0.0);
    let l = line(&mut spatial, a, b);
    let contour = &spatial.contours(&[], &[l]).expect("a contour")[0];
    assert_eq!(
        contour
            .beside(&spatial, ContourSide::Front, &reach(0.0, 0.0, 5.0))
            .err(),
        Some(SketchError::PlanarOnly(Some(spatial.name().clone())))
    );
    // A loop that ends 5·10⁻⁵ below its start, running along it there in the other direction: the two extensions
    // run side by side and end on the circle closer than the minimum size. The area between them, left of the loop,
    // fails, named after the entities of the loop; the area on its right has the rest of the circle.
    let gap = 5e-5;
    let mut s = empty();
    let p = [
        (0.0, gap),
        (-5.0, gap),
        (-5.0, -5.0),
        (-1.0, -5.0),
        (-1.0, 0.0),
        (0.0, 0.0),
    ]
    .map(|(x, y)| point(&mut s, x, y));
    let pieces: Vec<EntityId> = (0..5).map(|i| line(&mut s, p[i], p[i + 1])).collect();
    let (right, left) = sides(starts_at(&s, &pieces, 0.0, gap));
    let contour = &s.contours(&[], &pieces).expect("a contour")[0];
    let disc = reach(0.0, 0.0, 20.0);
    let mut entities: Vec<Name> = pieces.iter().map(|&e| s.entity(e).name.clone()).collect();
    entities.sort();
    assert_eq!(
        contour.beside(&s, left, &disc).err(),
        Some(SketchError::BelowMinimumSize(entities))
    );
    assert!(contour.beside(&s, right, &disc).is_ok());
}
