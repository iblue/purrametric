//! Tests of the matching of the sections of a loft: equal counts by the least shift, rings against points split from
//! the point nearest to the start and matched to the point nearest to it, rings from the point nearest to the start of
//! the ring before, poorer loops against richer ones by the fraction of the arc length in the order of the least sum,
//! the start on any section, ties resolved by the order of the loop, and every failure of the matching.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use pm_geometry::{Circle, Curve, CurveEval, Ellipse, Frame, Plane};
use pm_naming::Token;
use pm_numerics::{Vec3, atan2, cos, sin, sqrt};
use pm_topology::{BodyId, CheckScope, Direction, VertexId, World};

use super::*;
use crate::tests::{entity, name, segment};
use crate::{ProfileLoop, ProfileSegment};

/// The plane z = `z`, its normal up (or down for `down`), its x axis along x.
pub(crate) fn plane_at(z: f64, down: bool) -> Plane {
    let normal = if down { -Vec3::Z } else { Vec3::Z };
    Plane::new(Frame::new(Vec3::new(0.0, 0.0, z), normal, Vec3::X).expect("not parallel"))
}

/// The closed polygon through `corners` (x, y) at the height `z`, in their order.
pub(crate) fn polygon(corners: &[(f64, f64)], z: f64) -> ProfileLoop {
    let corners: Vec<Vec3> = corners.iter().map(|&(x, y)| Vec3::new(x, y, z)).collect();
    let n = corners.len();
    let segments = (0..n)
        .map(|i| segment(corners[i], corners[(i + 1) % n], i as u32 + 1))
        .collect();
    ProfileLoop { segments, corners }
}

/// The corners of the regular polygon of `n` corners on the circle of radius `r` about `(cx, cy)`, counterclockwise from
/// the angle `phase`.
pub(super) fn regular(n: usize, r: f64, phase: f64, (cx, cy): (f64, f64)) -> Vec<(f64, f64)> {
    (0..n)
        .map(|i| {
            let a = phase + TAU * i as f64 / n as f64;
            (cx + r * cos(a), cy + r * sin(a))
        })
        .collect()
}

/// A ring on `curve`, run counterclockwise seen from +z for `Along`.
pub(super) fn ring(curve: Curve, direction: Direction) -> ProfileLoop {
    ProfileLoop {
        segments: vec![ProfileSegment {
            curve,
            t0: 0.0,
            t1: TAU,
            direction,
            name: entity(20),
        }],
        corners: vec![],
    }
}

/// The circle of radius `r` about `centre` in the plane z = `centre.z`.
pub(super) fn circle(centre: Vec3, r: f64, direction: Direction) -> ProfileLoop {
    let frame = Frame::new(centre, Vec3::Z, Vec3::X).expect("not parallel");
    ring(Curve::Circle(Circle::new(frame, r)), direction)
}

/// The sheets `bodies` as sections of a loft.
pub(crate) fn sheets(bodies: &[BodyId]) -> Vec<LoftProfile> {
    bodies.iter().map(|&b| LoftProfile::Sheet(b)).collect()
}

/// A sheet of `loops` on the plane z = `z`.
pub(crate) fn sheet(world: &mut World, loops: &[ProfileLoop], z: f64, down: bool) -> BodyId {
    world
        .planar_sheet(plane_at(z, down), loops, name(Token::Region, 1), name(Token::Body, 1))
        .expect("a valid profile")
}

/// The vertex of `world` at `point`.
pub(super) fn vertex_at(world: &World, point: Vec3) -> VertexId {
    world
        .vertices()
        .iter()
        .map(|(v, _)| v)
        .find(|&v| world.vertex(v).point().dist(point) < 1e-9)
        .expect("a vertex there")
}

/// The points of the side edges of the first chain, per side edge, per section.
fn rail_points(world: &World, m: &Matching) -> Vec<Vec<Vec3>> {
    m.loops[0]
        .rails
        .iter()
        .map(|rail| rail.iter().map(|&v| world.vertex(v).point()).collect())
        .collect()
}

/// Asserts that the sheets are valid after splitting and that every chain has as many pieces in every section, each
/// piece an edge of its section, its range that of its edge in its direction (for a ring not split a period of its
/// curve), and that the pieces of a section follow each other around its loop: piece i ends where piece i + 1 begins.
fn assert_consistent(world: &World, m: &Matching) {
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    for chain in &m.loops {
        for (i, piece) in chain.pieces.iter().enumerate() {
            assert_eq!(piece.len(), m.sections.len());
            for (k, p) in piece.iter().enumerate() {
                let edge = world.edge(p.edge);
                if chain.rails.is_empty() {
                    let period = edge.curve().period().expect("a ring is closed");
                    let (lo, hi) = p.direction.ordered(0.0, period);
                    assert!(
                        (p.range.1 - p.range.0 - (hi - lo)).abs() < 1e-12,
                        "{:?} once around",
                        p.range
                    );
                } else {
                    assert_eq!(p.range, p.direction.ordered(edge.t0(), edge.t1()));
                }
                let next = &chain.pieces[(i + 1) % chain.pieces.len()][k];
                let (end, start) = (
                    edge.curve().eval(p.range.1),
                    world.edge(next.edge).curve().eval(next.range.0),
                );
                assert!(
                    end.dist(start) < 1e-9,
                    "piece {i} of section {k} ends where the next begins"
                );
                if let Some(rail) = chain.rails.get(i) {
                    let begins = world.edge(p.edge).curve().eval(p.range.0);
                    assert!(begins.dist(world.vertex(rail[k]).point()) < 1e-9);
                }
            }
        }
    }
}

/// The angle of the point `p` about the z axis, in [0, 2π).
pub(super) fn angle_of(p: Vec3) -> f64 {
    let a = atan2(p.y, p.x);
    if a < 0.0 { a + TAU } else { a }
}

/// The square of side 2 about the origin at the height `z`, counterclockwise from (−1, −1).
pub(super) fn square(z: f64) -> ProfileLoop {
    polygon(&[(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)], z)
}

#[test]
fn a_square_against_a_turned_square_is_shifted_to_the_nearest_corners() {
    let mut world = World::new();
    let bottom = sheet(&mut world, &[square(0.0)], 0.0, false);
    // Turned by 30°, listed from the corner at 165°, so that the shift is not 0.
    let turned = regular(4, sqrt(2.0), PI / 4.0 + PI / 6.0 + FRAC_PI_2, (0.0, 0.0));
    let top = sheet(&mut world, &[polygon(&turned, 5.0)], 5.0, false);
    let m = match_sections(&mut world, &sheets(&[bottom, top]), LoftEnds::NONE, None, &[], &[]).expect("matches");
    assert_eq!(world.edges().live(), 8, "no split");
    assert_consistent(&world, &m);
    let rails = rail_points(&world, &m);
    assert_eq!(rails.len(), 4);
    assert!(
        rails[0][0].dist(Vec3::new(-1.0, -1.0, 0.0)) < 1e-12,
        "from the start of the reference"
    );
    for rail in &rails {
        let turn = angle_of(rail[1]) - angle_of(rail[0]);
        let turn = if turn < 0.0 { turn + TAU } else { turn };
        assert!(
            (turn - PI / 6.0).abs() < 1e-9,
            "every corner to the one turned by 30°, got {turn}"
        );
    }
}

#[test]
fn a_square_against_one_turned_by_45_degrees_takes_the_first_of_the_tied_shifts() {
    let mut world = World::new();
    let bottom = sheet(&mut world, &[square(0.0)], 0.0, false);
    let turned = regular(4, sqrt(2.0), 0.0, (0.0, 0.0));
    let top = sheet(&mut world, &[polygon(&turned, 5.0)], 5.0, false);
    let m = match_sections(&mut world, &sheets(&[bottom, top]), LoftEnds::NONE, None, &[], &[]).expect("matches");
    // (−1, −1) lies as far from (−√2, 0) as from (0, −√2); the first of the two in the order of the loop is taken.
    let rails = rail_points(&world, &m);
    assert!(rails[0][1].dist(Vec3::new(-sqrt(2.0), 0.0, 5.0)) < 1e-12);
}

#[test]
fn a_section_turned_upside_down_is_read_backwards() {
    let mut world = World::new();
    let bottom = sheet(&mut world, &[square(0.0)], 0.0, false);
    // Counterclockwise seen from below: the same square, its normal down.
    let top = sheet(
        &mut world,
        &[polygon(&[(-1.0, -1.0), (-1.0, 1.0), (1.0, 1.0), (1.0, -1.0)], 5.0)],
        5.0,
        true,
    );
    let mut m = match_sections(&mut world, &sheets(&[bottom, top]), LoftEnds::NONE, None, &[], &[]).expect("matches");
    let courses = courses(&mut m.sections, LoftEnds::NONE).expect("the course of a matched loft");
    assert!(!courses[0].reversed);
    assert!(courses[1].reversed);
    assert_consistent(&world, &m);
    for rail in rail_points(&world, &m) {
        assert!(
            (rail[1] - rail[0]).dist(Vec3::new(0.0, 0.0, 5.0)) < 1e-12,
            "every corner to the one above it"
        );
    }
    // The pieces of the reversed section run against their lanes, and so the same way about the loft.
    let piece = &m.loops[0].pieces[0];
    let directions: Vec<Vec3> = piece
        .iter()
        .map(|p| {
            let curve = world.edge(p.edge).curve();
            curve.eval(p.range.1) - curve.eval(p.range.0)
        })
        .collect();
    assert!((directions[0] - Vec3::new(directions[1].x, directions[1].y, 0.0)).length() < 1e-12);
}

#[test]
fn a_circle_against_a_rectangle_is_split_in_the_direction_of_the_start_corner() {
    let corners = [(-2.0, -1.0), (2.0, -1.0), (2.0, 1.0), (-2.0, 1.0)];
    let mut first_points = Vec::new();
    for &(x, y) in &corners {
        let mut world = World::new();
        let rectangle = sheet(&mut world, &[polygon(&corners, 0.0)], 0.0, false);
        let round = sheet(
            &mut world,
            &[circle(Vec3::new(0.0, 0.0, 5.0), 3.0, Direction::Along)],
            5.0,
            false,
        );
        let start = vertex_at(&world, Vec3::new(x, y, 0.0));
        let m = match_sections(
            &mut world,
            &sheets(&[rectangle, round]),
            LoftEnds::NONE,
            Some(start),
            &[],
            &[],
        )
        .expect("matches");
        assert_consistent(&world, &m);
        let rails = rail_points(&world, &m);
        assert_eq!(rails.len(), 4, "the circle in four arcs");
        assert_eq!(m.loops[0].rails[0][0], start);
        // The first split point in the polar direction of the start corner, the others a quarter turn on each.
        let polar = angle_of(Vec3::new(x, y, 0.0));
        for (i, rail) in rails.iter().enumerate() {
            let expected = polar + FRAC_PI_2 * i as f64;
            let at = Vec3::new(3.0 * cos(expected), 3.0 * sin(expected), 5.0);
            assert!(
                rail[1].dist(at) < 1e-9,
                "split point {i} at {expected}, got {:?}",
                rail[1]
            );
        }
        first_points.push(rails[0][1]);
    }
    // A rectangle that is no square: the corners lie in four different polar directions, which give two shapes.
    assert!(first_points[0].dist(first_points[1]) > 1.0);
}

#[test]
fn radial_splits_turn_with_a_pin_and_keep_the_spacing_of_an_offset_rectangle() {
    const RADIUS: f64 = 3.0;
    const TURN: f64 = 0.3;
    let centre = Vec3::new(1.0, -1.0, 0.0);
    let above = Vec3::new(2.0, 1.0, 5.0);
    let corners = [(-1.0, -2.0), (3.0, -2.0), (3.0, 0.0), (-1.0, 0.0)];
    let mut world = World::new();
    let rectangle = sheet(&mut world, &[polygon(&corners, 0.0)], 0.0, false);
    let round = sheet(&mut world, &[circle(above, RADIUS, Direction::Along)], above.z, false);
    let on_circle = |p: Vec3, turn: f64| {
        let angle = angle_of(p - centre) + turn;
        above + Vec3::new(cos(angle), sin(angle), 0.0) * RADIUS
    };
    for ring in [0, 1] {
        let mut bodies = [round, rectangle];
        bodies.swap(0, ring);
        let point = Vec3::new(corners[0].0, corners[0].1, 0.0);
        let mut at = [on_circle(point, TURN), point];
        at.swap(0, ring);
        let pinned = [connection(&world, &bodies, &at)];
        for (connections, turn) in [(&[][..], 0.0), (&pinned[..], TURN)] {
            let rails = world
                .loft_rails(
                    &sheets(&bodies),
                    LoftEnds::NONE,
                    LoftAlignment::Radial,
                    connections,
                    &[],
                )
                .expect("the circle can be split in either direction");
            assert_eq!(rails.len(), corners.len());
            assert_eq!(
                rails.iter().filter(|r| r.connection.is_some()).count(),
                connections.len()
            );
            for rail in &rails {
                assert_eq!(rail.anchor, Some(1 - ring));
                let position = |p: SectionPoint| world.edge(p.edge).curve().eval(p.t);
                let expected = on_circle(position(rail.points[1 - ring]), turn);
                assert!(expected.dist(position(rail.points[ring])) < 1e-9, "{rail:?}");
            }
        }
    }
}

#[test]
fn two_pins_scale_only_the_angles_between_them() {
    const RADIUS: f64 = 3.0;
    let centre = Vec3::new(0.0, 0.0, 5.0);
    let at = |angle: f64| centre + Vec3::new(cos(angle), sin(angle), 0.0) * RADIUS;
    let mut world = World::new();
    let corners = [(-2.0, -1.0), (2.0, -1.0), (2.0, 1.0), (-2.0, 1.0)];
    let bottom = sheet(&mut world, &[polygon(&corners, 0.0)], 0.0, false);
    let top = sheet(&mut world, &[circle(centre, RADIUS, Direction::Along)], centre.z, false);
    let bodies = [bottom, top];
    let pins = [
        connection(&world, &bodies, &[Vec3::new(-2.0, -1.0, 0.0), at(0.0)]),
        connection(&world, &bodies, &[Vec3::new(2.0, 1.0, 0.0), at(FRAC_PI_2)]),
    ];
    let rails = world
        .loft_rails(&sheets(&bodies), LoftEnds::NONE, LoftAlignment::Radial, &pins, &[])
        .expect("opposite corners pin the ends of the first quadrant");
    let wide_angle = PI - 2.0 * atan2(1.0, 2.0);
    let angles = [0.0, wide_angle / 2.0, FRAC_PI_2, FRAC_PI_2 + wide_angle * 3.0 / 2.0];
    assert_eq!(rails.len(), angles.len());
    for (rail, angle) in rails.iter().zip(angles) {
        let p = rail.points[1];
        assert_eq!(rail.anchor, Some(0));
        assert!(world.edge(p.edge).curve().eval(p.t).dist(at(angle)) < 1e-9, "{rail:?}");
    }
}

#[test]
fn a_radial_split_requires_resolved_rays_in_cyclic_order_and_arcs_above_minimum_size() {
    let mut world = World::new();
    let corners = [(-2.0, -1.0), (2.0, -1.0), (2.0, 1.0), (-2.0, 1.0)];
    let rectangle = sheet(&mut world, &[polygon(&corners, 0.0)], 0.0, false);
    let round = sheet(
        &mut world,
        &[circle(Vec3::new(0.0, 0.0, 5.0), 1.0, Direction::Along)],
        5.0,
        false,
    );
    let pieces = |body| read_loop(&world, &read_section(&world, body).profile.contours[0], false);
    let mut sides = pieces(rectangle);
    let ring = pieces(round);
    let accepts = |pieces: &[Piece], centre, tol| radial_arcs(&world, pieces, centre, &ring, tol).is_some();
    assert!(accepts(&sides, Vec3::ZERO, LINEAR_RESOLUTION));
    assert!(!accepts(&sides, point_of(&world, &sides[0]), LINEAR_RESOLUTION));
    assert!(!accepts(&sides, Vec3::new(-3.0, -1.0, 0.0), LINEAR_RESOLUTION));
    assert!(!accepts(&sides, Vec3::ZERO, 1.0 / MIN_FEATURE_FACTOR));
    sides.swap(1, 2);
    assert!(!accepts(&sides, Vec3::ZERO, LINEAR_RESOLUTION));
}

#[test]
fn a_circle_before_a_square_is_split_at_the_polar_directions_of_its_corners() {
    let mut world = World::new();
    let round = sheet(&mut world, &[circle(Vec3::ZERO, 2.0, Direction::Along)], 0.0, false);
    let top = sheet(&mut world, &[square(4.0)], 4.0, false);
    // Without a start the reference is the first section with vertices, the square, from the start of its loop.
    let m = match_sections(&mut world, &sheets(&[round, top]), LoftEnds::NONE, None, &[], &[]).expect("matches");
    assert_consistent(&world, &m);
    let rails = rail_points(&world, &m);
    assert!(rails[0][1].dist(Vec3::new(-1.0, -1.0, 4.0)) < 1e-12);
    for (i, rail) in rails.iter().enumerate() {
        let a = 5.0 * PI / 4.0 + FRAC_PI_2 * i as f64;
        // The closed form of the projection onto a circle against the polar direction of the corner.
        assert!(rail[0].dist(Vec3::new(2.0 * cos(a), 2.0 * sin(a), 0.0)) < 1e-9);
    }
    assert_eq!(m.loops[0].pieces.len(), 4);
}

#[test]
fn an_ellipse_against_a_square_is_split_in_equal_parameter_arcs_from_the_nearest_point() {
    let mut world = World::new();
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let ellipse = Curve::Ellipse(Ellipse::new(frame, 3.0, 1.5));
    let bottom = sheet(&mut world, &[ring(ellipse.clone(), Direction::Along)], 0.0, false);
    let top = sheet(&mut world, &[square(4.0)], 4.0, false);
    let m = match_sections(&mut world, &sheets(&[bottom, top]), LoftEnds::NONE, None, &[], &[]).expect("matches");
    assert_consistent(&world, &m);
    let (t, _) = ellipse.project(Vec3::new(-1.0, -1.0, 4.0), 0.0, TAU);
    let rails = rail_points(&world, &m);
    // The first split point is the point of the ellipse nearest to the start corner, by the general projection: no
    // sample of the ellipse lies nearer.
    let start = Vec3::new(-1.0, -1.0, 4.0);
    assert!(rails[0][0].dist(ellipse.eval(t)) < 1e-9);
    for i in 0..360 {
        let sample = ellipse.eval(TAU * f64::from(i) / 360.0);
        assert!(sample.dist(start) >= rails[0][0].dist(start) - 1e-9);
    }
    // The arcs have equal parameter lengths, not equal arc lengths.
    let mut lengths = Vec::new();
    for piece in &m.loops[0].pieces {
        let p = &piece[0];
        assert!(((p.range.1 - p.range.0).abs() - FRAC_PI_2).abs() < 1e-12);
        let (lo, hi) = (p.range.0.min(p.range.1), p.range.0.max(p.range.1));
        lengths.push(ellipse.length(lo, hi).expect("converges"));
    }
    assert!((lengths[0] - lengths[1]).abs() > 1e-3);
}

#[test]
fn two_rings_on_one_axis_lie_seam_on_seam() {
    let mut world = World::new();
    let bottom = sheet(&mut world, &[circle(Vec3::ZERO, 2.0, Direction::Along)], 0.0, false);
    let frame = Frame::new(Vec3::new(0.0, 0.0, 5.0), Vec3::Z, Vec3::X).expect("not parallel");
    // The centre of curvature at the end of the major axis, 3 − 2.5²/3 ≈ 0.92 from the centre, lies inside the circle:
    // the point of the ellipse nearest to the seam of the circle (2, 0) is the end of its major axis, its own seam, and
    // the general rule gives seam on seam.
    let ellipse = Curve::Ellipse(Ellipse::new(frame, 3.0, 2.5));
    let top = sheet(&mut world, &[ring(ellipse, Direction::Along)], 5.0, false);
    let m = match_sections(&mut world, &sheets(&[bottom, top]), LoftEnds::NONE, None, &[], &[]).expect("matches");
    assert_consistent(&world, &m);
    assert_eq!(world.vertices().live(), 0, "no split");
    assert_eq!(m.loops[0].pieces.len(), 1);
    assert!(m.loops[0].rails.is_empty());
    for p in &m.loops[0].pieces[0] {
        assert!(
            (p.range.0).abs() < 1e-9 && (p.range.1 - TAU).abs() < 1e-9,
            "{:?}",
            p.range
        );
    }
}

#[test]
fn a_ring_begins_at_its_point_nearest_to_the_start_of_the_ring_before() {
    // Library part 00883094 scaled down: an ellipse above, its centre offset, its major axis pointing the other way.
    // Seam on seam twists the loft by half a turn; the reference begins the upper ellipse at its point nearest to the
    // seam of the lower one, 27.535° from the end of its major axis that faces the same way.
    let mut world = World::new();
    let lower = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let bottom = sheet(
        &mut world,
        &[ring(Curve::Ellipse(Ellipse::new(lower, 5.08, 1.27)), Direction::Along)],
        0.0,
        false,
    );
    let upper = Frame::new(Vec3::new(0.0, -5.08, 12.7), Vec3::Z, -Vec3::X).expect("not parallel");
    let ellipse = Curve::Ellipse(Ellipse::new(upper, 1.5875, 0.635));
    let top = sheet(&mut world, &[ring(ellipse.clone(), Direction::Along)], 12.7, false);
    let m = match_sections(&mut world, &sheets(&[bottom, top]), LoftEnds::NONE, None, &[], &[]).expect("matches");
    assert_consistent(&world, &m);
    assert_eq!(world.vertices().live(), 0, "no split");
    let pieces = &m.loops[0].pieces[0];
    assert_eq!(pieces[0].range, (0.0, TAU), "the first ring from its seam");
    let (t0, t1) = pieces[1].range;
    assert!((t1 - t0 - TAU).abs() < 1e-12, "once around, along the curve");
    // The frame of the upper ellipse is turned by half a turn: its parameter 180° + 27.535° faces +x turned by 27.535°.
    let expected = PI + 27.535_f64.to_radians();
    assert!(
        (t0 - expected).abs() < 1e-4,
        "begins at {t0}, the reference at {expected}"
    );
    let seam = Vec3::new(5.08, 0.0, 0.0);
    for i in 0..3600 {
        let sample = ellipse.eval(TAU * f64::from(i) / 3600.0);
        assert!(sample.dist(seam) >= ellipse.eval(t0).dist(seam) - 1e-9);
    }
}

#[test]
fn a_ring_split_against_points_is_matched_to_the_point_nearest_to_its_first_split() {
    // Library part 00706912 scaled down: a rectangle below, a circle above off its centre. The circle is split from its
    // point in the direction of the start (−5, 0), and that split point lies nearer to the corner (−5, −5) than to the
    // start, as in the reference, which matches it there.
    let mut world = World::new();
    let corners = [(-5.0, -5.0), (5.0, -5.0), (5.0, 0.0), (-5.0, 0.0)];
    let below = sheet(&mut world, &[polygon(&corners, 0.0)], 0.0, false);
    let centre = Vec3::new(0.0, -3.71, 5.0);
    let above = sheet(&mut world, &[circle(centre, 2.0, Direction::Along)], 5.0, false);
    let start = vertex_at(&world, Vec3::new(-5.0, 0.0, 0.0));
    let m = match_sections(
        &mut world,
        &sheets(&[below, above]),
        LoftEnds::NONE,
        Some(start),
        &[],
        &[],
    )
    .expect("matches");
    assert_consistent(&world, &m);
    let rails = rail_points(&world, &m);
    let first = centre + (Vec3::new(-5.0, 0.0, 5.0) - centre).normalized().expect("apart") * 2.0;
    let paired: Vec<&Vec<Vec3>> = rails.iter().filter(|r| r[1].dist(first) < 1e-9).collect();
    assert_eq!(paired.len(), 1, "the circle is split in the direction of the start");
    assert!(
        paired[0][0].dist(Vec3::new(-5.0, -5.0, 0.0)) < 1e-12,
        "{:?}",
        paired[0][0]
    );
    assert!(first.dist(Vec3::new(-5.0, -5.0, 0.0)) < first.dist(Vec3::new(-5.0, 0.0, 0.0)));
}

#[test]
fn a_triangle_against_a_square_is_matched_by_fraction_and_its_long_side_halved() {
    let mut world = World::new();
    let triangle = sheet(
        &mut world,
        &[polygon(&[(-1.0, -1.0), (1.0, -1.0), (-1.0, 1.0)], 0.0)],
        0.0,
        false,
    );
    let top = sheet(&mut world, &[square(5.0)], 5.0, false);
    let m = match_sections(&mut world, &sheets(&[triangle, top]), LoftEnds::NONE, None, &[], &[]).expect("matches");
    assert_consistent(&world, &m);
    // Fractions 0, 0.29, 0.71 against 0, 0.25, 0.5, 0.75: the hypotenuse holds the corner (1, 1), and is halved.
    let rails = rail_points(&world, &m);
    let expected = [
        ((-1.0, -1.0), (-1.0, -1.0)),
        ((1.0, -1.0), (1.0, -1.0)),
        ((0.0, 0.0), (1.0, 1.0)),
        ((-1.0, 1.0), (-1.0, 1.0)),
    ];
    assert_eq!(rails.len(), 4);
    for (rail, ((ax, ay), (bx, by))) in rails.iter().zip(expected) {
        assert!(rail[0].dist(Vec3::new(ax, ay, 0.0)) < 1e-12, "{:?}", rail[0]);
        assert!(rail[1].dist(Vec3::new(bx, by, 5.0)) < 1e-12, "{:?}", rail[1]);
    }
}

#[test]
fn a_square_against_a_hexagon_halves_two_sides_and_resolves_ties_by_the_order_of_the_loop() {
    let mut world = World::new();
    let bottom = sheet(&mut world, &[square(0.0)], 0.0, false);
    // A regular hexagon with a corner at 225°, listed from the corner at 345°.
    let hexagon = regular(6, 1.5, 5.0 * PI / 4.0 + 2.0 * PI / 3.0, (0.0, 0.0));
    let top = sheet(&mut world, &[polygon(&hexagon, 5.0)], 5.0, false);
    let m = match_sections(&mut world, &sheets(&[bottom, top]), LoftEnds::NONE, None, &[], &[]).expect("matches");
    assert_consistent(&world, &m);
    let rails = rail_points(&world, &m);
    assert_eq!(rails.len(), 6);
    // Fractions 0, 1/4, 1/2, 3/4 against k/6: 1/4 and 3/4 lie midway between two corners, the earlier is taken, so the
    // second and the fourth side of the square are halved.
    let bottom_points = [
        (-1.0, -1.0),
        (1.0, -1.0),
        (1.0, 0.0),
        (1.0, 1.0),
        (-1.0, 1.0),
        (-1.0, 0.0),
    ];
    for (i, (rail, (x, y))) in rails.iter().zip(bottom_points).enumerate() {
        assert!(rail[0].dist(Vec3::new(x, y, 0.0)) < 1e-12, "{:?}", rail[0]);
        let a = 5.0 * PI / 4.0 + PI / 3.0 * i as f64;
        assert!(rail[1].dist(Vec3::new(1.5 * cos(a), 1.5 * sin(a), 5.0)) < 1e-9);
    }
}

#[test]
fn a_start_on_the_middle_section_matches_to_both_sides() {
    let mut world = World::new();
    let corners = [(-2.0, -1.0), (2.0, -1.0), (2.0, 1.0), (-2.0, 1.0)];
    let below = sheet(&mut world, &[circle(Vec3::ZERO, 3.0, Direction::Along)], 0.0, false);
    let middle = sheet(&mut world, &[polygon(&corners, 3.0)], 3.0, false);
    let above = sheet(
        &mut world,
        &[circle(Vec3::new(0.0, 0.0, 6.0), 2.0, Direction::Along)],
        6.0,
        false,
    );
    let start = vertex_at(&world, Vec3::new(2.0, 1.0, 3.0));
    let m = match_sections(
        &mut world,
        &sheets(&[below, middle, above]),
        LoftEnds::NONE,
        Some(start),
        &[],
        &[],
    )
    .expect("matches");
    assert_consistent(&world, &m);
    assert_eq!(m.loops[0].rails[0][1], start);
    let rails = rail_points(&world, &m);
    let polar = angle_of(Vec3::new(2.0, 1.0, 0.0));
    for (i, rail) in rails.iter().enumerate() {
        let a = polar + FRAC_PI_2 * i as f64;
        assert!(rail[0].dist(Vec3::new(3.0 * cos(a), 3.0 * sin(a), 0.0)) < 1e-9);
        assert!(rail[2].dist(Vec3::new(2.0 * cos(a), 2.0 * sin(a), 6.0)) < 1e-9);
    }
}

#[test]
fn a_poorer_reference_is_split_together_with_every_section_matched_before() {
    let mut world = World::new();
    let hexagon = regular(6, 1.5, 5.0 * PI / 4.0, (0.0, 0.0));
    let below = sheet(&mut world, &[polygon(&hexagon, 0.0)], 0.0, false);
    let middle = sheet(&mut world, &[square(3.0)], 3.0, false);
    let above = sheet(
        &mut world,
        &[polygon(&[(-1.0, -1.0), (1.0, -1.0), (-1.0, 1.0)], 6.0)],
        6.0,
        false,
    );
    let start = vertex_at(&world, Vec3::new(-1.0, -1.0, 3.0));
    // The triangle above is split to the four pieces of the square first; then the hexagon below splits the square,
    // and the triangle with it.
    let m = match_sections(
        &mut world,
        &sheets(&[below, middle, above]),
        LoftEnds::NONE,
        Some(start),
        &[],
        &[],
    )
    .expect("matches");
    assert_consistent(&world, &m);
    assert_eq!(m.loops[0].pieces.len(), 6);
    let rails = rail_points(&world, &m);
    // The square is split as against the hexagon alone; the triangle along with it, its hypotenuse in three parts and
    // its last side halved.
    assert!(rails[2][1].dist(Vec3::new(1.0, 0.0, 3.0)) < 1e-12);
    assert!(rails[5][1].dist(Vec3::new(-1.0, 0.0, 3.0)) < 1e-12);
    assert!(rails[3][2].dist(Vec3::new(0.0, 0.0, 6.0)) < 1e-12);
    assert!(rails[2][2].dist(Vec3::new(0.5, -0.5, 6.0)) < 1e-12);
    assert!(rails[4][2].dist(Vec3::new(-1.0, 1.0, 6.0)) < 1e-12);
    assert!(rails[5][2].dist(Vec3::new(-1.0, 0.0, 6.0)) < 1e-12);
}

#[test]
fn holes_are_matched_to_the_nearest_hole() {
    let mut world = World::new();
    let outer = |z| polygon(&[(-4.0, -4.0), (4.0, -4.0), (4.0, 4.0), (-4.0, 4.0)], z);
    let hole = |x: f64, z: f64| circle(Vec3::new(x, 0.0, z), 0.5, Direction::Against);
    let bottom = sheet(&mut world, &[outer(0.0), hole(-2.0, 0.0), hole(2.0, 0.0)], 0.0, false);
    // Listed the other way round above.
    let top = sheet(&mut world, &[outer(5.0), hole(2.2, 5.0), hole(-2.2, 5.0)], 5.0, false);
    let m = match_sections(&mut world, &sheets(&[bottom, top]), LoftEnds::NONE, None, &[], &[]).expect("matches");
    assert_consistent(&world, &m);
    assert_eq!(m.loops.len(), 3);
    for chain in &m.loops[1..] {
        let piece = &chain.pieces[0];
        let x: Vec<f64> = piece
            .iter()
            .map(|p| world.edge(p.edge).curve().eval(p.range.0).x)
            .collect();
        assert!(x[0] * x[1] > 0.0, "a hole to the hole on its side, got {x:?}");
    }
}

#[test]
fn failures_of_the_matching() {
    // The second section within the minimum size of the plane of the first.
    let mut world = World::new();
    let a = sheet(&mut world, &[square(0.0)], 0.0, false);
    let b = sheet(&mut world, &[square(1e-4)], 1e-4, false);
    assert_eq!(
        match_sections(&mut world, &sheets(&[a, b]), LoftEnds::NONE, None, &[], &[]).err(),
        Some(LoftError::TooShort(1))
    );

    // A section standing upright on the course of the loft.
    let mut world = World::new();
    let a = sheet(&mut world, &[square(0.0)], 0.0, false);
    let upright = Plane::new(Frame::new(Vec3::new(0.0, 0.0, 5.0), -Vec3::Y, Vec3::X).expect("not parallel"));
    let corners: Vec<Vec3> = [(-1.0, 4.0), (1.0, 4.0), (1.0, 6.0), (-1.0, 6.0)]
        .iter()
        .map(|&(x, z)| Vec3::new(x, 0.0, z))
        .collect();
    let lp = ProfileLoop {
        segments: (0..4)
            .map(|i| segment(corners[i], corners[(i + 1) % 4], i as u32 + 1))
            .collect(),
        corners,
    };
    let b = world
        .planar_sheet(upright, &[lp], name(Token::Region, 2), name(Token::Body, 2))
        .expect("a valid profile");
    assert_eq!(
        match_sections(&mut world, &sheets(&[a, b]), LoftEnds::NONE, None, &[], &[]).err(),
        Some(LoftError::SectionAlongLoft(1))
    );

    // A hole below, none above.
    let mut world = World::new();
    let hole = circle(Vec3::ZERO, 0.5, Direction::Against);
    let a = sheet(&mut world, &[square(0.0), hole], 0.0, false);
    let b = sheet(&mut world, &[square(5.0)], 5.0, false);
    assert_eq!(
        match_sections(&mut world, &sheets(&[a, b]), LoftEnds::NONE, None, &[], &[]).err(),
        Some(LoftError::LoopCountMismatch(1))
    );

    // Two holes on the x axis below, two on the y axis above: each upper one as near to both lower ones.
    let mut world = World::new();
    let big = |z| polygon(&[(-4.0, -4.0), (4.0, -4.0), (4.0, 4.0), (-4.0, 4.0)], z);
    let hole = |x: f64, y: f64, z: f64| circle(Vec3::new(x, y, z), 0.5, Direction::Against);
    let a = sheet(
        &mut world,
        &[big(0.0), hole(-2.0, 0.0, 0.0), hole(2.0, 0.0, 0.0)],
        0.0,
        false,
    );
    let b = sheet(
        &mut world,
        &[big(5.0), hole(0.0, 2.0, 5.0), hole(0.0, -2.0, 5.0)],
        5.0,
        false,
    );
    assert_eq!(
        match_sections(&mut world, &sheets(&[a, b]), LoftEnds::NONE, None, &[], &[]).err(),
        Some(LoftError::HolesAmbiguous(1))
    );

    // A thin rectangle against the same with extra corners: its short side would be halved below the minimum size.
    let mut world = World::new();
    // Halves of 8·10⁻⁵ against the minimum size of 10⁻⁴, ten times the tolerance of the section.
    let h = 1.6e-4;
    let a = sheet(
        &mut world,
        &[polygon(&[(0.0, 0.0), (1.0, 0.0), (1.0, h), (0.0, h)], 0.0)],
        0.0,
        false,
    );
    let richer = [
        (0.0, 0.0),
        (0.5, 0.0),
        (1.0, 0.0),
        (1.0, h / 2.0),
        (1.0, h),
        (0.5, h),
        (0.0, h),
    ];
    let b = sheet(&mut world, &[polygon(&richer, 5.0)], 5.0, false);
    let edges = world.edges().live();
    assert_eq!(
        match_sections(&mut world, &sheets(&[a, b]), LoftEnds::NONE, None, &[], &[]).err(),
        Some(LoftError::PieceTooShort(0))
    );
    assert_eq!(
        world.edges().live(),
        edges,
        "nothing is split before the matching is decided"
    );
}

#[test]
fn two_corners_that_would_fall_to_one_are_matched_by_the_least_sum_of_fractions() {
    // A square with two extra corners close together on its right side against an octagon: by the nearest fraction
    // both corners (2, 1.2) and (2, 1.28) would fall to the corner (1 + √2, 1); the least sum gives the second the
    // next corner instead.
    let mut world = World::new();
    let poorer = polygon(
        &[(0.0, 0.0), (2.0, 0.0), (2.0, 1.2), (2.0, 1.28), (2.0, 2.0), (0.0, 2.0)],
        0.0,
    );
    let a = sheet(&mut world, &[poorer], 0.0, false);
    let octagon = regular(8, sqrt(2.0), 5.0 * PI / 4.0, (1.0, 1.0));
    let b = sheet(&mut world, &[polygon(&octagon, 5.0)], 5.0, false);
    let m = match_sections(&mut world, &sheets(&[a, b]), LoftEnds::NONE, None, &[], &[]).expect("matches");
    assert_consistent(&world, &m);
    let rails = rail_points(&world, &m);
    assert_eq!(rails.len(), 8);
    // Fractions 0.25, 0.40, 0.41, 0.50 and 0.75 to the corners at k/8 for k = 2, 3, 4, 5, 6 of the octagon: the sum
    // 0 + 0.025 + 0.09 + 0.125 + 0 is the least of the orders; the first and the last side are halved.
    let corner = |k: usize| octagon[k];
    let expected = [
        ((0.0, 0.0), corner(0)),
        ((1.0, 0.0), corner(1)),
        ((2.0, 0.0), corner(2)),
        ((2.0, 1.2), corner(3)),
        ((2.0, 1.28), corner(4)),
        ((2.0, 2.0), corner(5)),
        ((0.0, 2.0), corner(6)),
        ((0.0, 1.0), corner(7)),
    ];
    for (rail, ((ax, ay), (bx, by))) in rails.iter().zip(expected) {
        assert!(rail[0].dist(Vec3::new(ax, ay, 0.0)) < 1e-12, "{:?}", rail[0]);
        assert!(rail[1].dist(Vec3::new(bx, by, 5.0)) < 1e-9, "{:?}", rail[1]);
    }
}

/// The point of the sheet `body` at `p`: on the first of its edges that passes through it, at the parameter there.
pub(super) fn point_on(world: &World, body: BodyId, p: Vec3) -> SectionPoint {
    world
        .body(body)
        .edges()
        .find_map(|e| {
            let (t, distance) = e.curve().project(p, e.t0(), e.t1());
            (distance < 1e-9).then_some(SectionPoint { edge: e.id(), t })
        })
        .expect("an edge of the sheet through the point")
}

/// The connection of the sheets `bodies` through the points `at`, one per sheet.
pub(super) fn connection(world: &World, bodies: &[BodyId], at: &[Vec3]) -> SheetConnection {
    SheetConnection {
        points: bodies.iter().zip(at).map(|(&b, &p)| point_on(world, b, p)).collect(),
    }
}

#[test]
fn a_connection_matches_the_corners_it_connects_and_the_others_in_order() {
    let mut world = World::new();
    let bottom = sheet(&mut world, &[square(0.0)], 0.0, false);
    let top = sheet(&mut world, &[square(5.0)], 5.0, false);
    // Without it, every corner runs to the one above it; with it, each to the next one counterclockwise.
    let twist = connection(
        &world,
        &[bottom, top],
        &[Vec3::new(1.0, 1.0, 0.0), Vec3::new(-1.0, 1.0, 5.0)],
    );
    let m = match_sections(&mut world, &sheets(&[bottom, top]), LoftEnds::NONE, None, &[twist], &[]).expect("matches");
    assert_eq!(world.edges().live(), 8, "no split");
    assert_consistent(&world, &m);
    let rails = rail_points(&world, &m);
    assert_eq!(rails.len(), 4);
    assert!(
        rails[0][0].dist(Vec3::new(1.0, 1.0, 0.0)) < 1e-12,
        "from the connection"
    );
    for rail in &rails {
        let turned = Vec3::new(-rail[0].y, rail[0].x, 5.0);
        assert!(
            rail[1].dist(turned) < 1e-12,
            "{:?} to the corner a quarter turn on",
            rail[0]
        );
    }
}

#[test]
fn a_connection_where_the_rules_put_a_side_edge_changes_nothing() {
    let build = |connected: bool| {
        let mut world = World::new();
        let bottom = sheet(&mut world, &[square(0.0)], 0.0, false);
        let turned = regular(4, sqrt(2.0), PI / 4.0 + PI / 6.0 + FRAC_PI_2, (0.0, 0.0));
        let top = sheet(&mut world, &[polygon(&turned, 5.0)], 5.0, false);
        let rails = world
            .loft_rails(&sheets(&[bottom, top]), LoftEnds::NONE, None, &[], &[])
            .expect("matches");
        let connections = if connected {
            vec![SheetConnection {
                points: rails[2].points.clone(),
            }]
        } else {
            vec![]
        };
        let m = match_sections(
            &mut world,
            &sheets(&[bottom, top]),
            LoftEnds::NONE,
            None,
            &connections,
            &[],
        )
        .expect("matches");
        let mut rails = rail_points(&world, &m);
        rails.sort_by(|a, b| angle_of(a[0]).total_cmp(&angle_of(b[0])));
        rails
    };
    assert_eq!(build(true), build(false));
}

#[test]
fn a_connection_inside_edges_splits_them_there_and_matches_the_corners_in_order() {
    let mut world = World::new();
    let bottom = sheet(&mut world, &[square(0.0)], 0.0, false);
    let top = sheet(&mut world, &[square(5.0)], 5.0, false);
    // From the middle of the bottom side below to the middle of the right side above: the corners follow a quarter
    // turn on, and both midpoints become split points.
    let points = [Vec3::new(0.0, -1.0, 0.0), Vec3::new(1.0, 0.0, 5.0)];
    let c = connection(&world, &[bottom, top], &points);
    let m = match_sections(&mut world, &sheets(&[bottom, top]), LoftEnds::NONE, None, &[c], &[]).expect("matches");
    assert_eq!(world.edges().live(), 10, "one split per section");
    assert_consistent(&world, &m);
    let rails = rail_points(&world, &m);
    assert_eq!(rails.len(), 5);
    assert!(rails[0][0].dist(points[0]) < 1e-12 && rails[0][1].dist(points[1]) < 1e-12);
    for rail in &rails[1..] {
        let turned = Vec3::new(-rail[0].y, rail[0].x, 5.0);
        assert!(
            rail[1].dist(turned) < 1e-12,
            "{:?} to the corner a quarter turn on",
            rail[0]
        );
    }
}

#[test]
fn a_connection_of_two_circles_begins_both_there_without_a_split() {
    let mut world = World::new();
    let below = sheet(&mut world, &[circle(Vec3::ZERO, 2.0, Direction::Along)], 0.0, false);
    let above = sheet(
        &mut world,
        &[circle(Vec3::new(0.0, 0.0, 5.0), 2.0, Direction::Along)],
        5.0,
        false,
    );
    let points = [Vec3::new(0.0, 2.0, 0.0), Vec3::new(-2.0, 0.0, 5.0)];
    let c = connection(&world, &[below, above], &points);
    let m = match_sections(&mut world, &sheets(&[below, above]), LoftEnds::NONE, None, &[c], &[]).expect("matches");
    assert_eq!(world.edges().live(), 2, "no split");
    assert_consistent(&world, &m);
    assert!(m.loops[0].rails.is_empty(), "no side edge");
    for (k, p) in m.loops[0].pieces[0].iter().enumerate() {
        let begins = world.edge(p.edge).curve().eval(p.range.0);
        assert!(
            begins.dist(points[k]) < 1e-12,
            "section {k} begins at its point, got {begins:?}"
        );
    }
}

#[test]
fn two_connections_of_two_circles_split_both_into_two_arcs() {
    let mut world = World::new();
    let below = sheet(&mut world, &[circle(Vec3::ZERO, 2.0, Direction::Along)], 0.0, false);
    let above = sheet(
        &mut world,
        &[circle(Vec3::new(0.0, 0.0, 5.0), 2.0, Direction::Along)],
        5.0,
        false,
    );
    let at = |a: f64, z: f64| Vec3::new(2.0 * cos(a), 2.0 * sin(a), z);
    let first = connection(&world, &[below, above], &[at(0.0, 0.0), at(FRAC_PI_2, 5.0)]);
    let second = connection(&world, &[below, above], &[at(PI, 0.0), at(PI, 5.0)]);
    let m = match_sections(
        &mut world,
        &sheets(&[below, above]),
        LoftEnds::NONE,
        None,
        &[first, second],
        &[],
    )
    .expect("matches");
    assert_eq!(world.edges().live(), 4);
    assert_consistent(&world, &m);
    let rails = rail_points(&world, &m);
    assert_eq!(rails.len(), 2);
    assert!(rails[0][0].dist(at(0.0, 0.0)) < 1e-12 && rails[0][1].dist(at(FRAC_PI_2, 5.0)) < 1e-12);
    assert!(rails[1][0].dist(at(PI, 0.0)) < 1e-12 && rails[1][1].dist(at(PI, 5.0)) < 1e-12);
}

#[test]
fn a_circle_against_a_square_through_a_connection_is_split_by_the_fractions_from_it() {
    // The circle below or above the square: the poorer arc matched against the richer one as known or as new.
    for circle_first in [true, false] {
        let mut world = World::new();
        let (zc, zs) = if circle_first { (0.0, 4.0) } else { (4.0, 0.0) };
        let round = sheet(
            &mut world,
            &[circle(Vec3::new(0.0, 0.0, zc), 2.0, Direction::Along)],
            zc,
            false,
        );
        let quad = sheet(&mut world, &[square(zs)], zs, false);
        let bodies = if circle_first { [round, quad] } else { [quad, round] };
        // A point of the circle at 30° to the corner (1, 1): the arcs follow at the fractions of the sides from it.
        let start = 30f64.to_radians();
        let on_circle = Vec3::new(2.0 * cos(start), 2.0 * sin(start), zc);
        let corner = Vec3::new(1.0, 1.0, zs);
        let at = if circle_first {
            [on_circle, corner]
        } else {
            [corner, on_circle]
        };
        let c = connection(&world, &bodies, &at);
        let m = match_sections(&mut world, &sheets(&bodies), LoftEnds::NONE, None, &[c], &[]).expect("matches");
        assert_consistent(&world, &m);
        let rails = rail_points(&world, &m);
        assert_eq!(rails.len(), 4, "the circle in four arcs");
        let (kc, ks) = if circle_first { (0, 1) } else { (1, 0) };
        for (i, rail) in rails.iter().enumerate() {
            let a = start + FRAC_PI_2 * i as f64;
            assert!(
                rail[kc].dist(Vec3::new(2.0 * cos(a), 2.0 * sin(a), zc)) < 1e-9,
                "arc {i}"
            );
            let turned = (0..i).fold(corner, |p, _| Vec3::new(-p.y, p.x, zs));
            assert!(rail[ks].dist(turned) < 1e-12, "corner {i}");
        }
    }
}

/// Checks that `error` is [`LoftError::ConnectionsCross`] at the section `section` and the point `at`.
fn assert_cross(error: Option<LoftError>, section: u32, at: Vec3) {
    let Some(LoftError::ConnectionsCross { section: s, at: p }) = error else {
        panic!("connections that cross, got {error:?}");
    };
    assert_eq!(s, section);
    assert!(p.dist(at) < 1e-12, "at {p:?}, not {at:?}");
}

#[test]
fn connections_that_cross_fail_before_anything_is_split() {
    let corners = |z: f64| [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)].map(|(x, y)| Vec3::new(x, y, z));
    // In another order around the second section than around the first.
    let mut world = World::new();
    let bottom = sheet(&mut world, &[square(0.0)], 0.0, false);
    let top = sheet(&mut world, &[square(5.0)], 5.0, false);
    let (b, t) = (corners(0.0), corners(5.0));
    let first = connection(&world, &[bottom, top], &[b[0], t[0]]);
    let second = connection(&world, &[bottom, top], &[b[1], t[3]]);
    let third = connection(&world, &[bottom, top], &[b[2], t[1]]);
    let edges = world.edges().live();
    // At the third connection, which comes before the second around the second section.
    let error = match_sections(
        &mut world,
        &sheets(&[bottom, top]),
        LoftEnds::NONE,
        None,
        &[first.clone(), second, third],
        &[],
    )
    .err();
    assert_cross(error, 1, t[1]);
    assert_eq!(world.edges().live(), edges, "nothing is split");
    // Two at one point of the first section.
    let other = connection(&world, &[bottom, top], &[b[0], t[2]]);
    assert_cross(
        match_sections(
            &mut world,
            &sheets(&[bottom, top]),
            LoftEnds::NONE,
            None,
            &[first, other],
            &[],
        )
        .err(),
        0,
        b[0],
    );
    // Two within the tolerance of the section, 10⁻⁵, of one corner, apart by more than it: they would begin one piece.
    let (left, right) = (Vec3::new(1.0 - 9e-6, -1.0, 5.0), Vec3::new(1.0, -1.0 + 9e-6, 5.0));
    let near = connection(&world, &[bottom, top], &[b[1], left]);
    let near_too = connection(&world, &[bottom, top], &[b[2], right]);
    // At the later of the two.
    assert_cross(
        match_sections(
            &mut world,
            &sheets(&[bottom, top]),
            LoftEnds::NONE,
            None,
            &[near, near_too],
            &[],
        )
        .err(),
        1,
        right,
    );
}

#[test]
fn the_rails_of_a_loft_are_where_the_matching_puts_its_side_edges() {
    let mut world = World::new();
    let round = sheet(&mut world, &[circle(Vec3::ZERO, 2.0, Direction::Along)], 0.0, false);
    let top = sheet(&mut world, &[square(4.0)], 4.0, false);
    let bodies = [round, top];
    let at = |rails: &[LoftRail], world: &World| -> Vec<Vec<Vec3>> {
        rails
            .iter()
            .map(|rail| {
                rail.points
                    .iter()
                    .map(|p| world.edge(p.edge).curve().eval(p.t))
                    .collect()
            })
            .collect()
    };
    let rails = world
        .loft_rails(&sheets(&bodies), LoftEnds::NONE, None, &[], &[])
        .expect("matches");
    assert!(rails.iter().all(|r| r.connection.is_none()), "no connections");
    let planned = at(&rails, &world);
    assert_eq!(world.edges().live(), 5, "nothing is split");
    let m = match_sections(&mut world, &sheets(&bodies), LoftEnds::NONE, None, &[], &[]).expect("matches");
    let built = rail_points(&world, &m);
    assert_eq!(planned.len(), built.len());
    for (p, b) in planned.iter().zip(&built) {
        assert!(p[0].dist(b[0]) < 1e-12 && p[1].dist(b[1]) < 1e-12);
    }
}

#[test]
fn the_rails_of_rings_are_the_one_piece_where_each_begins() {
    let mut world = World::new();
    let below = sheet(&mut world, &[circle(Vec3::ZERO, 2.0, Direction::Along)], 0.0, false);
    let above = sheet(
        &mut world,
        &[circle(Vec3::new(1.0, 0.0, 5.0), 2.0, Direction::Along)],
        5.0,
        false,
    );
    let rails = world
        .loft_rails(&sheets(&[below, above]), LoftEnds::NONE, None, &[], &[])
        .expect("matches");
    assert_eq!(rails.len(), 1, "one piece");
    let points: Vec<Vec3> = rails[0]
        .points
        .iter()
        .map(|p| world.edge(p.edge).curve().eval(p.t))
        .collect();
    // The seam of the circle below, and the point above nearest to it.
    assert!(points[0].dist(Vec3::new(2.0, 0.0, 0.0)) < 1e-12);
    assert!(points[1].dist(Vec3::new(3.0, 0.0, 5.0)) < 1e-12);
}

#[test]
fn a_rail_tells_the_connection_it_runs_through() {
    let mut world = World::new();
    let bottom = sheet(&mut world, &[square(0.0)], 0.0, false);
    let top = sheet(&mut world, &[square(5.0)], 5.0, false);
    let bodies = [bottom, top];
    // Connections listed against the order around the loops: their indices, not their order, name them.
    let first = connection(&world, &bodies, &[Vec3::new(1.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 5.0)]);
    let second = connection(
        &world,
        &bodies,
        &[Vec3::new(-1.0, -1.0, 0.0), Vec3::new(-1.0, -1.0, 5.0)],
    );
    let rails = world
        .loft_rails(&sheets(&bodies), LoftEnds::NONE, None, &[first, second], &[])
        .expect("matches");
    assert_eq!(rails.len(), 5, "four corners and the middle of a side");
    let point = |r: &LoftRail| world.edge(r.points[0].edge).curve().eval(r.points[0].t);
    for rail in &rails {
        let expected = if point(rail).dist(Vec3::new(1.0, 0.0, 0.0)) < 1e-12 {
            Some(0)
        } else if point(rail).dist(Vec3::new(-1.0, -1.0, 0.0)) < 1e-12 {
            Some(1)
        } else {
            None
        };
        assert_eq!(rail.connection, expected, "{:?}", point(rail));
    }
}
