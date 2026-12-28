//! Tests of the band of profiles: the profiles of a ring held in position only (ruled), in tangency and in curvature
//! against their closed forms, what the vertices of a rim ask, a run's parameter at a place, and the rows of a profile
//! as a point of the fit.

use std::f64::consts::TAU;

use pm_geometry::{Circle, Circle2, Curve, Frame, Frame2, Line, PCurve, Plane, Surface};
use pm_numerics::{LINEAR_RESOLUTION, Vec2};

use super::super::{MeowBeside, MeowEdge, MeowEdgeKind};
use super::*;

/// The circle of `radius` about the z axis at the height `z`, counterclockwise about z from the x axis.
fn circle_curve(radius: f64, z: f64) -> Curve {
    let frame = Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel");
    Curve::Circle(Circle::new(frame, radius))
}

/// The disc a circle of `radius` at the height `z` bounds, facing up (`up`) or down, as the face beside the circle:
/// the plane z = const, its loop along the circle where it faces up.
fn disc(face: usize, radius: f64, z: f64, up: bool) -> MeowBeside {
    let frame = Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel");
    MeowBeside {
        face,
        surface: Surface::Plane(Plane::new(frame)),
        outward: up,
        pcurve: PCurve::Circle2(Circle2::new(Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y), radius)),
        along: up,
        tol: LINEAR_RESOLUTION,
    }
}

/// The ring between a circle of `radius_a` at z = 0 and one of `radius_b` at z = `height`, the lower one with the face
/// beside it facing down where `caps`, the upper one facing up; both held at `continuity`. The lower chain runs along
/// its circle and the upper against it, so that both have the band on their left seen from outside.
fn ring(
    radius_a: f64,
    radius_b: f64,
    height: f64,
    caps: bool,
    continuity: [Continuity; 2],
) -> (MeowSource, Vec<FillEdge>) {
    let edge = |radius: f64, z: f64, beside: Option<MeowBeside>| MeowEdge {
        curve: circle_curve(radius, z),
        t0: 0.0,
        t1: TAU,
        kind: MeowEdgeKind::Chosen { beside },
    };
    let src = MeowSource {
        edges: vec![
            edge(radius_a, 0.0, caps.then(|| disc(0, radius_a, 0.0, false))),
            edge(radius_b, height, caps.then(|| disc(1, radius_b, height, true))),
        ],
    };
    let piece = |edge: usize, forward: bool, continuity: Continuity| FillEdge {
        edge,
        forward,
        continuity,
        joins: true,
        joint_tolerance: LINEAR_RESOLUTION,
    };
    (src, vec![piece(0, true, continuity[0]), piece(1, false, continuity[1])])
}

/// The distance of p from the z axis.
fn radial(p: Vec3) -> f64 {
    Vec2::new(p.x, p.y).length()
}

/// Places round the ring and across, as shares of the band's length and width.
const SHARES: [f64; 5] = [0.0, 0.13, 0.5, 0.77, 0.95];

#[test]
fn a_ring_held_in_position_only_is_ruled() {
    // A frustum: from the circle of 10 at z = 0 to the one of 6 at z = 8; every point of the band on the cone, its
    // radius 10 − z / 2, and the band of degree 1 across.
    let (src, chain) = ring(10.0, 6.0, 8.0, false, [Continuity::G0; 2]);
    let fill = profile_band(&src, &chain, 1).expect("a band");
    assert_eq!(fill.surface.v_knots().degree(), 1);
    assert!(fill.deviation < 2e-6, "off its rims by {}", fill.deviation);
    let range = fill.surface.knot_range();
    for &x in &SHARES {
        for &y in &SHARES {
            let u = range.min.x + x * (range.max.x - range.min.x);
            let v = range.min.y + y * (range.max.y - range.min.y);
            let p = fill.surface.eval(u, v);
            assert!((radial(p) - (10.0 - 0.5 * p.z)).abs() < 1e-5, "at ({x}, {y}): {p:?}");
        }
    }
}

#[test]
fn a_ring_tangent_and_curved_as_its_caps_bulges_as_its_quintic_profiles() {
    // Two circles of 10, 17 apart, held in G2 to their discs: each profile leaves its rim horizontally outward at the
    // speed of a quarter of its chord, H / 4, without curvature (the discs are flat), so its control points lie
    // [0, 1, 2, 2, 1, 0] · H / 20 outside the circle and the profile 10 · H / 128 outside it halfway up.
    let height = 17.0;
    let (src, chain) = ring(10.0, 10.0, height, true, [Continuity::G2; 2]);
    let fill = profile_band(&src, &chain, 1).expect("a band");
    assert_eq!(fill.surface.v_knots().degree(), 5);
    assert!(fill.deviation < 2e-6, "off its rims by {}", fill.deviation);
    let range = fill.surface.knot_range();
    for &x in &SHARES {
        let u = range.min.x + x * (range.max.x - range.min.x);
        let middle = fill.surface.eval(u, 0.5 * (range.min.y + range.max.y));
        assert!((middle.z - 0.5 * height).abs() < 1e-5, "at {x}: {middle:?}");
        assert!(
            (radial(middle) - (10.0 + 10.0 * height / 128.0)).abs() < 1e-5,
            "at {x}: {middle:?}"
        );
        // tangent to the discs: the normal vertical at both rims
        for v in [range.min.y, range.max.y] {
            let d = fill.surface.derivatives(u, v, 1);
            let n = d.at(1, 0).cross(d.at(0, 1)).normalized().expect("regular");
            assert!(n.cross(Vec3::Z).length() < 1e-5, "at ({x}, {v}): {n:?}");
        }
    }
}

#[test]
fn a_ring_tangent_to_one_cap_and_held_in_position_at_the_other_is_cubic() {
    // Held in G1 at the lower circle and in position at the upper one, 10 above: cubic, leaving the lower rim
    // horizontally and arriving along the chord.
    let (src, chain) = ring(10.0, 10.0, 10.0, true, [Continuity::G1, Continuity::G0]);
    let fill = profile_band(&src, &chain, 1).expect("a band");
    assert_eq!(fill.surface.v_knots().degree(), 3);
    let range = fill.surface.knot_range();
    let u = range.min.x + 0.3 * (range.max.x - range.min.x);
    let low = fill.surface.derivatives(u, range.min.y, 1).at(0, 1);
    assert!(low.z.abs() < 1e-6 * low.length(), "{low:?}");
    // (the chord: straight up)
    let high = fill.surface.derivatives(u, range.max.y, 1).at(0, 1);
    assert!(Vec2::new(high.x, high.y).length() < 1e-6 * high.length(), "{high:?}");
}

#[test]
fn rims_on_each_other_bound_no_band() {
    let (src, chain) = ring(10.0, 10.0, 0.0, false, [Continuity::G0; 2]);
    assert_eq!(profile_band(&src, &chain, 1).err(), Some(MeowFailure::NoDomain));
}

/// An edge of the line from a to b, without a face beside, held in position.
fn segment(a: Vec3, b: Vec3) -> MeowEdge {
    let d = b - a;
    MeowEdge {
        curve: Curve::Line(Line::new(a, d.normalized().expect("apart"))),
        t0: 0.0,
        t1: d.length(),
        kind: MeowEdgeKind::Chosen { beside: None },
    }
}

/// The piece of edge `edge` along its curve, held in position.
fn along(edge: usize) -> FillEdge {
    FillEdge {
        edge,
        forward: true,
        continuity: Continuity::G0,
        joins: true,
        joint_tolerance: LINEAR_RESOLUTION,
    }
}

#[test]
fn a_vertex_is_a_joint_where_the_rim_runs_on_and_bends_otherwise_a_meeting() {
    // A line into the quarter circle tangent to it (a joint), the line into a line at a right angle (a meeting), the
    // line into a line that runs straight on (a meeting: the curvature does not jump), and an edge into itself.
    let arc = {
        let frame = Frame::new(Vec3::new(10.0, 5.0, 0.0), Vec3::Z, Vec3::new(0.0, -1.0, 0.0)).expect("not parallel");
        MeowEdge {
            curve: Curve::Circle(Circle::new(frame, 5.0)),
            t0: 0.0,
            t1: 0.25 * TAU,
            kind: MeowEdgeKind::Chosen { beside: None },
        }
    };
    let src = MeowSource {
        edges: vec![
            segment(Vec3::ZERO, Vec3::new(10.0, 0.0, 0.0)),
            arc,
            segment(Vec3::new(10.0, 0.0, 0.0), Vec3::new(10.0, 4.0, 0.0)),
            segment(Vec3::new(10.0, 0.0, 0.0), Vec3::new(14.0, 0.0, 0.0)),
        ],
    };
    assert_eq!(vertex(&src, &along(0), &along(1)), Vertex::Joint);
    assert_eq!(vertex(&src, &along(0), &along(2)), Vertex::Meeting);
    assert_eq!(vertex(&src, &along(0), &along(3)), Vertex::Meeting);
    assert_eq!(vertex(&src, &along(0), &along(0)), Vertex::Through);
}

#[test]
fn the_smoothstep_and_the_rise_from_a_joint_run_from_none_to_all() {
    assert_eq!((smoothstep(0.0), smoothstep(1.0)), (0.0, 1.0));
    assert!((smoothstep(0.5) - 0.5).abs() < 1e-15);
    // (its slope at both ends is zero: a step of 10⁻⁴ moves it by about 10⁻¹¹)
    assert!(smoothstep(1e-4) < 1e-10 && 1.0 - smoothstep(1.0 - 1e-4) < 1e-10);
    assert_eq!((rise(0.0), rise(0.5), rise(0.9)), (0.0, 1.0, 1.0));
    assert!((rise(0.25) - 0.5).abs() < 1e-15);
}

#[test]
fn a_run_finds_the_parameter_of_a_place_linearly_between_its_ends() {
    // The parameter falls from 13 to 10 while the place rises from 1 to 4 (a piece run against its parameter), and
    // stays at its ends beyond them.
    let run = Run {
        piece: 0,
        ends: [(1.0, 13.0), (4.0, 10.0)],
        below: Vertex::Meeting,
        above: Vertex::Meeting,
    };
    assert_eq!((run.u0(), run.u1()), (1.0, 4.0));
    for (u, t) in [
        (1.0, 13.0),
        (1.5, 12.5),
        (2.0, 12.0),
        (3.5, 10.5),
        (4.0, 10.0),
        (0.5, 13.0),
        (4.5, 10.0),
    ] {
        assert!((run.t_at(u) - t).abs() < 1e-12, "at {u}: {}", run.t_at(u));
    }
}

#[test]
fn a_run_of_no_length_is_its_parameter_at_its_place() {
    // A stretch whose ends are one place (a piece of no length round the ring) is the parameter at its lower end.
    let run = Run {
        piece: 0,
        ends: [(2.0, 5.0), (2.0, 7.0)],
        below: Vertex::Meeting,
        above: Vertex::Meeting,
    };
    assert_eq!(run.t_at(2.0), 5.0);
}

#[test]
fn the_rows_of_a_profile_are_a_point_of_the_fit() {
    let a = Rows([Vec3::new(1.0, 2.0, 3.0), Vec3::new(4.0, 5.0, 6.0)]);
    let back = Rows::<2>::from_coordinates(&(0..Rows::<2>::COORDINATES).map(|i| a.coordinate(i)).collect::<Vec<_>>());
    assert_eq!(back, a);
    assert_eq!(a.dot(a), 91.0);
    let b = Rows([Vec3::new(-2.0, 1.0, 0.0), Vec3::ZERO]);
    assert!((a.angle(b) - 0.5 * std::f64::consts::PI).abs() < 1e-15);
    assert!(a.angle(a * 3.0).abs() < 1e-7);
    assert!((a.angle(a * -1.0) - std::f64::consts::PI).abs() < 1e-7);
    assert_eq!((a + b - b) * 2.0, a * 2.0);
}
