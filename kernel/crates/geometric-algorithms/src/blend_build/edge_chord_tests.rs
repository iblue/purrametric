//! The chamfer measured from its edge between supports without a common symmetry: its contact points asked for what the
//! measure promises, on the fitted surface at places between its nodes, and against the chord that folds.

use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::sync::Arc;

use pm_geometry::test_support::blend_fixtures::{
    box_parts, inclined_cylinder, rim_of_a_bore, rim_parts, round_and_hole, section, seeds, support,
};
use pm_geometry::test_support::plane;
use pm_geometry::{
    BlendSection, BlendStart, BlendSupport, BlendSurface, BlendSurfaceError, Blended, Circle, Cone, Curve, CurveEval,
    Cylinder, EdgeChord, Frame, Law, Line, NormalSide, Sphere, SupportSide, Surface, SurfaceEval,
};
use pm_numerics::{Box2, CORRECTOR_TARGET, FIT_ACCURACY, Vec2, Vec3, atan2, cos, sin, sqrt};

use super::*;
use crate::prelude::*;

/// How close the fit comes to the exact cross sections: its accuracy, doubled for the error between the places of
/// measurement.
const FIT_MATCH: f64 = 2.0 * FIT_ACCURACY;

/// How close a solved cross section comes to its measure: the target of Newton, with room for the amplification of its
/// residual that [`Build::conditioned_target`] leaves.
const SECTION_MATCH: f64 = 10.0 * CORRECTOR_TARGET;

fn inside(surface: &Surface) -> BlendSupport {
    support(surface, NormalSide::Negative)
}

/// The blend surface of `chord` between two supports with the centre in the material, without a fold.
fn from_edge(
    (left, right, edge): &(Surface, Surface, Curve),
    chord: EdgeChord,
    (t0, t1): (f64, f64),
) -> Result<BlendSurface, BlendSurfaceError> {
    BlendSurface::new(
        inside(left),
        inside(right),
        Arc::new(BlendSection::EdgeChord(chord)),
        edge.clone(),
        t0,
        t1,
        BlendStart::Edge(seeds(left, right, edge, t0)),
    )
}

fn at_angle(side: SupportSide, length: f64, degrees: f64) -> EdgeChord {
    EdgeChord::LengthAngle {
        side,
        length,
        angle: degrees.to_radians(),
    }
}

/// The distances of the points `contacts` from the point of `edge` at u, their largest distance from the plane across
/// the edge there, and the angles in them of the triangle of the three points.
fn measured(edge: &Curve, u: f64, contacts: [Vec3; 2]) -> ([f64; 2], f64, [f64; 2]) {
    let (at, tangent) = (edge.eval(u), edge.derivative(u).normalized().expect("a direction"));
    let off = contacts.map(|c| (c - at).dot(tangent).abs());
    let angle = |k: usize| {
        let (to_edge, to_other) = (at - contacts[k], contacts[1 - k] - contacts[k]);
        atan2(to_edge.cross(to_other).length(), to_edge.dot(to_other))
    };
    (contacts.map(|c| c.dist(at)), off[0].max(off[1]), [angle(0), angle(1)])
}

/// Asserts at `places` parts of the range of `surface` that its fit keeps `chord`: both contact points in the plane
/// across the edge and on their supports, on the side to which each support runs from the edge, at the given lengths,
/// or at the given length and angle. Returns the smallest and the largest of the two lengths found on each side.
fn assert_keeps(surface: &BlendSurface, chord: EdgeChord, places: usize) -> [(f64, f64); 2] {
    let (t0, t1) = surface.range();
    let mut found = [(f64::INFINITY, 0.0f64); 2];
    for k in 0..=places {
        let u = t0 + (t1 - t0) * k as f64 / places as f64;
        let contacts = [surface.eval(u, -1.0), surface.eval(u, 1.0)];
        let (lengths, off, angles) = measured(surface.edge(), u, contacts);
        assert!(off < FIT_MATCH, "off the plane across the edge by {off} at {u}");
        let tangent = surface.edge().derivative(u).normalized().expect("a direction");
        for (side, contact) in contacts.into_iter().enumerate() {
            let on = surface.support([SupportSide::Left, SupportSide::Right][side]).surface();
            let runs = runs_from_the_edge(surface, side, u, tangent);
            assert!(
                (contact - surface.edge().eval(u)).dot(runs) > 0.0,
                "the contact point {side} lies behind the edge at {u}"
            );
            let uv = on.uv_of(contact, Vec2::ZERO).expect("an analytic support");
            let apart = on.eval(uv.x, uv.y).dist(contact);
            assert!(
                apart < FIT_MATCH,
                "the contact point {side} lies {apart} off its support at {u}"
            );
            found[side] = (found[side].0.min(lengths[side]), found[side].1.max(lengths[side]));
        }
        match chord {
            EdgeChord::Lengths(asked) => {
                for side in 0..2 {
                    let miss = (lengths[side] - asked[side]).abs();
                    assert!(miss < FIT_MATCH, "the length {side} misses by {miss} at {u}");
                }
            }
            EdgeChord::LengthAngle { side, length, angle } => {
                let k = side.index();
                assert!((lengths[k] - length).abs() < FIT_MATCH, "{lengths:?} at {u}");
                // The angle is off by the error of the points over the length of the chord.
                let chord = contacts[0].dist(contacts[1]);
                assert!((angles[k] - angle).abs() * chord < 4.0 * FIT_MATCH, "{angles:?} at {u}");
            }
        }
    }
    found
}

/// The direction in which the support `side` of `surface` runs from the edge at u.
fn runs_from_the_edge(surface: &BlendSurface, side: usize, u: f64, tangent: Vec3) -> Vec3 {
    let side = [SupportSide::Left, SupportSide::Right][side];
    let BlendSupport::Surface(on, to_centre) = surface.support(side) else {
        panic!("a support with a surface, got {:?}", surface.support(side));
    };
    let uv = on
        .uv_of(surface.edge().eval(u), Vec2::ZERO)
        .expect("an analytic support");
    side.quarter_turn(on.normal(uv.x, uv.y) * to_centre.sign(), tangent)
}

/// The turn of the normals of two supports with their centre inside at the place `u` of their edge.
fn opening((left, right, edge): &(Surface, Surface, Curve), u: f64) -> f64 {
    let [a, b] = [left, right].map(|s| {
        let uv = s.uv_of(edge.eval(u), Vec2::ZERO).expect("an analytic support");
        s.normal(uv.x, uv.y)
    });
    atan2(a.cross(b).length(), a.dot(b))
}

#[test]
fn the_derivatives_of_the_system_are_those_of_differences() {
    let parts = inclined_cylinder(5.0, 3.0, 0.6);
    for chord in [
        EdgeChord::Lengths([0.7, 1.3]),
        at_angle(SupportSide::Left, 0.8, 25.0),
        at_angle(SupportSide::Right, 0.8, 25.0),
    ] {
        let surface = from_edge(&parts, chord, (0.0, 1.0)).expect("cross sections");
        let build = Build::of_surface(&surface);
        // A place beside the solution, where no value vanishes.
        let (u, mut x) = (
            0.6,
            build.solve(0.6, start_at(&surface, 0.6)).expect("a cross section").x,
        );
        for (value, by) in x.iter_mut().zip([0.03, -0.05, 0.04, 0.02]) {
            *value += by;
        }
        let at = |u: f64, x: &[f64; 4]| {
            let plane = build.section_plane(u);
            build
                .edge_chord_in(&plane, x, chord, [plane.point; 2], &Orientation::default())
                .expect("a regular place")
        };
        let (here, h) = (at(u, &x), 1e-6);
        for column in 0..4 {
            let moved = |by: f64| {
                let mut y = x;
                y[column] += by;
                at(u, &y).value
            };
            let (after, before) = (moved(h), moved(-h));
            for row in 0..4 {
                let slope = (after[row] - before[row]) / (2.0 * h);
                assert!(
                    (slope - here.jacobian[row][column]).abs() < 1e-7,
                    "{chord:?}: {row}, {column}"
                );
            }
        }
        let (after, before) = (at(u + h, &x).value, at(u - h, &x).value);
        for row in 0..4 {
            let slope = (after[row] - before[row]) / (2.0 * h);
            assert!((slope - here.partial[row]).abs() < 1e-7, "{chord:?}: {row} by u");
        }
    }
}

/// The unknowns of the fit of `surface` at u, a start for a solve there.
fn start_at(surface: &BlendSurface, u: f64) -> [f64; 4] {
    let f = surface.fitted_point(u);
    [f.left.x, f.left.y, f.right.x, f.right.y]
}

#[test]
fn the_rates_of_a_cross_section_are_those_of_differences() {
    let parts = inclined_cylinder(5.0, 3.0, 0.6);
    for chord in [EdgeChord::Lengths([0.7, 1.3]), at_angle(SupportSide::Right, 0.8, 25.0)] {
        let surface = from_edge(&parts, chord, (0.0, 1.0)).expect("cross sections");
        let build = Build::of_surface(&surface);
        let of = |u: f64| build.solve(u, start_at(&surface, u)).expect("a cross section");
        let (u, h) = (0.55, 1e-5);
        let (before, here, after) = (of(u - h), of(u), of(u + h));
        let rate = build.section_rate(&here).expect("a rate");
        let point = |s: &SectionSolution| build.fit_point(s).expect("a cross section");
        let (p, q) = (point(&before), point(&after));
        for (found, a, b) in [
            (rate.centre, p.centre, q.centre),
            (rate.x, p.x, q.x),
            (rate.y, p.y, q.y),
        ] {
            assert!(found.dist((b - a) * (0.5 / h)) < 1e-7, "{chord:?}: {found:?}");
        }
        // Towards the edge, and in the plane across it.
        let y = point(&here).y;
        assert!((parts.2.eval(u) - point(&here).centre).dot(y) > 0.0 && (y.length() - 1.0).abs() < 1e-12);
    }
}

#[test]
fn where_the_edge_opens_ever_differently_the_lengths_stay() {
    // The plane cuts the rod at 0.9 radians: around the rim the normals turn by 38° up to 142°, where offsets of one
    // size give contact points up to eight times as far from the edge at one place as at another.
    let parts = inclined_cylinder(5.0, 3.0, 0.9);
    assert!(opening(&parts, 0.0) < 39.0f64.to_radians() && opening(&parts, PI) > 141.0f64.to_radians());
    for lengths in [[0.1, 0.07], [0.04, 0.1], [1.0, 1.0], [2.0, 0.3]] {
        let chord = EdgeChord::Lengths(lengths);
        let surface = from_edge(&parts, chord, (0.0, TAU)).expect("both supports reach their lengths everywhere");
        assert!(surface.is_closed() && surface.is_chord());
        assert_keeps(&surface, chord, 97);
    }
}

#[test]
fn where_the_edge_opens_ever_differently_the_length_and_the_angle_stay_and_the_other_length_follows() {
    let parts = inclined_cylinder(5.0, 3.0, 0.9);
    for side in [SupportSide::Left, SupportSide::Right] {
        let chord = at_angle(side, 0.2, 20.0);
        let surface = from_edge(&parts, chord, (0.0, TAU)).expect("the edge opens by more than 20° everywhere");
        let found = assert_keeps(&surface, chord, 97);
        // The other length follows the opening, from ℓ · sin α where the chord meets the other support at a right angle
        // to three times that at the end of 38°. On a chord so short it is that between the tangent planes, within a
        // few parts in a hundred.
        let (least, most) = found[side.other().index()];
        assert!(most > 3.0 * least, "{least} to {most}");
        for u in [0.0, 1.0, 2.0, PI] {
            let expected = chord.lengths_at(opening(&parts, u)).expect("above the angle");
            let contacts = [surface.eval(u, -1.0), surface.eval(u, 1.0)];
            let (lengths, _, _) = measured(surface.edge(), u, contacts);
            for (length, expected) in lengths.into_iter().zip(expected) {
                assert!(
                    (length / expected - 1.0).abs() < 0.1,
                    "{length} against {expected} at {u}"
                );
            }
        }
    }
    // At 38° the edge opens too little for a chord at 40°.
    let missed = from_edge(&parts, at_angle(SupportSide::Left, 0.2, 40.0), (0.0, TAU));
    assert!(matches!(missed, Err(BlendSurfaceError::NoSection(_))), "{missed:?}");
}

#[test]
fn a_chord_at_an_angle_provably_misses_where_its_half_line_meets_the_other_support_nowhere() {
    // Around the rim the normals turn by 38° up to 142°. The chord starts at the length 0.2 on the mantle, where the
    // way back to the edge leaves the tangent plane at the edge by half the turn of the mantle over that length, 1.1°
    // at most.
    let parts = inclined_cylinder(5.0, 3.0, 0.9);
    let misses = |(left, right, edge): &(Surface, Surface, Curve), section: &BlendSection, u: f64| {
        let places = seeds(left, right, edge, u);
        BlendSurface::angle_misses(
            inside(left),
            inside(right),
            section,
            edge.clone(),
            (0.0, TAU),
            (u, places),
            Box2::unbounded(),
        )
    };
    let at = |parts, side: SupportSide, degrees: f64, u: f64| {
        misses(parts, &BlendSection::EdgeChord(at_angle(side, 0.2, degrees)), u)
    };
    for u in [0.0, 0.8, 2.0, PI] {
        let turn = opening(&parts, u).to_degrees();
        assert!(
            !at(&parts, SupportSide::Left, turn - 2.0, u),
            "{turn} at {u}: the plane is met"
        );
        assert!(
            at(&parts, SupportSide::Left, turn + 2.0, u),
            "{turn} at {u}: the plane is missed"
        );
        // From the plane towards the mantle: a line that leaves the wall beside the edge meets the one across the rod,
        // so nothing is proven.
        for degrees in [turn - 2.0, turn + 2.0] {
            assert!(
                !at(&parts, SupportSide::Right, degrees, u),
                "{degrees} at {u}: the wall is met"
            );
        }
    }
    // The rim of a cone that widens upwards by 30° above its base: the faces turn by 60° at every place, and the wall is
    // straight across the rim, whatever side the angle is on.
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("perpendicular axes");
    let cone = Surface::Cone(Cone::new(frame, 5.0, 30f64.to_radians()));
    let rim = Curve::Circle(Circle::new(frame, 5.0));
    let rims = (plane(Vec3::ZERO, -Vec3::Z), cone, rim);
    let turn = opening(&rims, 0.0).to_degrees();
    for side in [SupportSide::Left, SupportSide::Right] {
        for u in [0.0, 1.3] {
            assert!(
                !at(&rims, side, turn - 1.0, u) && at(&rims, side, turn + 1.0, u),
                "{turn} at {u}"
            );
        }
    }
    // No other cross section has an angle that could miss.
    for section in [
        BlendSection::EdgeChord(EdgeChord::Lengths([0.2, 0.2])),
        BlendSection::circular(Law::Constant(0.2)),
    ] {
        assert!(!misses(&parts, &section, 0.0));
    }
}

#[test]
fn the_normals_at_the_contact_points_point_to_the_side_of_the_other_contact_point() {
    // The rim of a rod: at u the material lies below the top and within the mantle.
    for folds in [true, false] {
        let chamfer = blended(&rim_parts(), EdgeChord::Lengths([1.0, 2.0]), (0.0, 1.0), folds);
        for u in [0.0, 0.4, 1.0] {
            let [on_mantle, on_top] = chamfer.contact_normals(u).expect("a cross section");
            let radial = Vec3::new(cos(u), sin(u), 0.0);
            assert!(on_mantle.dist(-radial) < 1e-9 && on_top.dist(-Vec3::Z) < 1e-9, "at {u}");
        }
    }
    // The normals of a round point to its centre, in the material of a convex edge and in the air of a concave one.
    let (front, top, edge) = box_parts();
    for side in [NormalSide::Negative, NormalSide::Positive] {
        let start = BlendStart::Edge(seeds(&front, &top, &edge, 0.0));
        let supports = [&front, &top].map(|surface| support(surface, side));
        let round = Surface::blend(&supports[0], &supports[1], &section(1.5), &edge, 0.0, 5.0, true, start)
            .expect("a ball between two planes");
        let normals = round.contact_normals(2.0).expect("a cross section");
        for (side, normal) in [SupportSide::Left, SupportSide::Right].into_iter().zip(normals) {
            let to_centre = round.centre_at(2.0) - round.contact_at(side, 2.0).expect("a contact point");
            assert!(normal.dist(to_centre * (1.0 / 1.5)) < 1e-9, "{side:?}");
        }
    }
}

#[test]
fn a_support_that_runs_along_the_chord_at_its_contact_point_gives_no_side() {
    // The material below z = 6 and outside the cylinder of radius 10 about x: the edge runs through (0, 8, 6), and the
    // vertical through (0, 10, 6) on the top touches the cylinder at (0, 10, 0).
    let bore = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("a frame"),
        10.0,
    ));
    let top = plane(Vec3::new(0.0, 0.0, 6.0), Vec3::Z);
    let edge = Curve::Line(Line::new(Vec3::new(0.0, 8.0, 6.0), Vec3::X));
    let of = |on_top: f64| {
        let lengths = [sqrt(40.0), on_top];
        Surface::blend(
            &support(&bore, NormalSide::Positive),
            &inside(&top),
            &Arc::new(BlendSection::EdgeChord(EdgeChord::Lengths(lengths))),
            &edge,
            0.0,
            5.0,
            true,
            BlendStart::Edge(seeds(&bore, &top, &edge, 0.0)),
        )
        .expect("both supports reach")
    };
    let touching = of(2.0);
    let [below, above] =
        [SupportSide::Left, SupportSide::Right].map(|side| touching.contact_at(side, 1.0).expect("a contact point"));
    assert!(below.dist(Vec3::new(1.0, 10.0, 0.0)) < 1e-9 && above.dist(Vec3::new(1.0, 10.0, 6.0)) < 1e-9);
    assert_eq!(touching.contact_normals(1.0), None);
    // A little farther out on the top the chord leaves the cylinder into the material.
    let [from_bore, from_top] = of(2.5).contact_normals(1.0).expect("the chord leaves both supports");
    assert!(from_bore.dist(Vec3::Y) < 1e-12 && from_top.dist(-Vec3::Z) < 1e-12);
}

#[test]
fn between_two_curved_supports_the_lengths_stay() {
    let (round, hole, edge) = round_and_hole();
    let (t0, t1) = (0.0, 44.0);
    for chord in [EdgeChord::Lengths([1.5, 0.7]), at_angle(SupportSide::Left, 1.0, 30.0)] {
        // The material lies outside the hole, so the side of the centre is that of its normal.
        let built = BlendSurface::new(
            inside(&round),
            support(&hole, NormalSide::Positive),
            Arc::new(BlendSection::EdgeChord(chord)),
            edge.clone(),
            t0,
            t1,
            BlendStart::Edge(seeds(&round, &hole, &edge, t0)),
        )
        .expect("both cylinders reach their lengths");
        assert_keeps(&built, chord, 60);
    }
}

/// The chord on both ways, asked at the places `us`: folded and procedural, with the same contact points, middles and
/// normals.
fn assert_as_folded((left, right, edge): &(Surface, Surface, Curve), chord: EdgeChord, range: (f64, f64), us: &[f64]) {
    let section = Arc::new(BlendSection::EdgeChord(chord));
    let start = BlendStart::Edge(seeds(left, right, edge, range.0));
    let blend = |folds: bool| -> Blended {
        Surface::blend(
            &inside(left),
            &inside(right),
            &section,
            edge,
            range.0,
            range.1,
            folds,
            start,
        )
        .expect("both supports reach")
    };
    let (folded, general) = (blend(true), blend(false));
    assert!(folded.symmetry.is_some() && general.symmetry.is_none());
    let Surface::Blend(procedural) = &general.surface else {
        panic!("a blend surface, got {:?}", general.surface)
    };
    assert!((general.size() - folded.size()).abs() < SECTION_MATCH);
    let (vl, vr) = folded.contact_places();
    for &u in us {
        let c = procedural.section_at(u).expect("a cross section");
        assert!(c.ball.dist(folded.centre_at(u)) < SECTION_MATCH && c.ball.dist(edge.eval(u)) < SECTION_MATCH);
        for (k, side) in [SupportSide::Left, SupportSide::Right].into_iter().enumerate() {
            let want = folded.contact_at(side, u).expect("folded");
            assert!(
                c.contacts[k].position.dist(want) < SECTION_MATCH,
                "{chord:?}: {k} at {u}"
            );
        }
        for (v, w) in [(vl, -1.0), (0.0, 0.0), (vr, 1.0)] {
            let f = folded.on_surface(u, v);
            assert!(folded.surface.eval(f.x, f.y).dist(procedural.eval(u, w)) < FIT_MATCH);
            let sign = if folded.normal_reversed { -1.0 } else { 1.0 };
            assert!((folded.surface.normal(f.x, f.y) * sign).dist(procedural.normal(u, w)) < 1e-5);
        }
    }
}

#[test]
fn the_procedural_chord_is_the_folded_one_where_it_folds() {
    let chords = [
        EdgeChord::Lengths([1.0, 1.0]),
        EdgeChord::Lengths([0.4, 2.0]),
        at_angle(SupportSide::Left, 1.0, 30.0),
        at_angle(SupportSide::Right, 1.0, 60.0),
    ];
    let slope = plane(
        Vec3::new(0.0, 0.0, 10.0),
        Vec3::new(0.0, -1.0, 0.5).normalized().expect("a direction"),
    );
    let (_, top, line) = box_parts();
    // A round along the edge under the top: in the plane across the edge one support is a circle.
    let round = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::new(0.0, 3.0, 6.0), Vec3::X, Vec3::Y).expect("a frame"),
        5.0,
    ));
    let (under_the_slope, under_the_top) = ((slope, top.clone(), line.clone()), (round, top, line));
    for chord in chords {
        assert_as_folded(&box_parts(), chord, (0.0, 5.0), &[0.0, 1.3, 5.0]);
        assert_as_folded(&under_the_slope, chord, (0.0, 5.0), &[0.0, 2.5]);
        assert_as_folded(&rim_parts(), chord, (0.0, TAU), &[0.0, 1.0, 3.0, TAU]);
        // The round opens by 36.9° against the top: a chord at 60° meets it nowhere.
        if chord.lengths_at(opening(&under_the_top, 0.0)).is_some() {
            assert_as_folded(&under_the_top, chord, (0.0, 5.0), &[0.0, 2.5]);
        }
    }
}

#[test]
fn the_contact_points_are_the_first_at_their_lengths_and_not_those_behind_the_edge() {
    // On a rod of radius 1 every length below 2 is reached twice, on both sides of the edge.
    let rod = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("a frame"),
        1.0,
    ));
    let inner = 100.0f64.to_radians();
    let wall = plane(Vec3::Z, -Vec3::new(0.0, sin(inner), cos(inner)));
    let parts = (wall, rod, Curve::Line(Line::new(Vec3::Z, Vec3::X)));
    for on_rod in [0.1, 1.0, 1.9] {
        let chord = EdgeChord::Lengths([0.5, on_rod]);
        let surface = from_edge(&parts, chord, (0.0, 1.0)).expect("the rod reaches as far as its diameter");
        assert_keeps(&surface, chord, 3);
        assert!(surface.eval(0.5, 1.0).y > 0.0, "behind the edge at {on_rod}");
    }
    assert!(from_edge(&parts, EdgeChord::Lengths([0.5, 2.1]), (0.0, 1.0)).is_err());
}

#[test]
fn a_chord_from_the_edge_across_the_pole_of_a_ball_takes_a_frame_of_its_own() {
    // A ball of radius 5 on a plate that cuts it in a circle of radius 4, 53.1° from its top: a pole of its frame, 0.4
    // from the edge along the ball, lies between the edge and a contact point 1 away.
    let plate = plane(Vec3::Z * 3.0, Vec3::Z);
    let (centre, edge_point) = (Vec3::ZERO, Vec3::new(4.0, 0.0, 3.0));
    let towards = Vec3::new(
        sin(53.13f64.to_radians() + 0.08),
        0.0,
        cos(53.13f64.to_radians() + 0.08),
    );
    let ball = Surface::Sphere(Sphere::new(Frame::new(centre, towards, Vec3::Y).expect("a frame"), 5.0));
    let circle = pm_geometry::Circle::new(Frame::new(Vec3::Z * 3.0, Vec3::Z, Vec3::X).expect("a frame"), 4.0);
    let edge = Curve::Circle(circle);
    assert!(edge.eval(0.0).dist(edge_point) < 1e-12);
    for chord in [EdgeChord::Lengths([1.0, 0.6]), at_angle(SupportSide::Right, 0.6, 40.0)] {
        let surface = from_edge(&(ball.clone(), plate.clone(), edge.clone()), chord, (-0.3, 0.3)).expect("a chord");
        assert!(surface.definition().reframes(SupportSide::Left.index()), "{chord:?}");
        assert_keeps(&surface, chord, 30);
    }
}

#[test]
fn a_chord_from_the_edge_lies_on_no_curve_and_runs_out_nowhere() {
    let (front, top, edge) = box_parts();
    let section = Arc::new(BlendSection::EdgeChord(EdgeChord::Lengths([1.0, 1.0])));
    let cliff = BlendSupport::Curve(Arc::new(rim_of_a_bore()));
    let start = BlendStart::Edge(seeds(&front, &top, &edge, 0.0));
    let on_curve = BlendSurface::new(cliff, inside(&top), section, edge, 0.0, 5.0, start);
    assert!(matches!(on_curve, Err(BlendSurfaceError::Unsupported)));
}

#[test]
fn a_round_still_follows_its_ball_and_a_chord_both_its_contact_points() {
    let parts = inclined_cylinder(5.0, 3.0, 0.35);
    let (left, right, edge) = &parts;
    let start = BlendStart::Edge(seeds(left, right, edge, 0.0));
    let round = BlendSurface::new(
        inside(left),
        inside(right),
        section(0.5),
        edge.clone(),
        0.0,
        FRAC_PI_2,
        start,
    )
    .expect("a round");
    let chord = from_edge(&parts, EdgeChord::Lengths([0.5, 0.5]), (0.0, FRAC_PI_2)).expect("a chord");
    let moving = |surface: &BlendSurface| {
        let build = Build::of_surface(surface);
        let s = build.solve(0.4, start_at(surface, 0.4)).expect("a cross section");
        (build.moving_points(&s), s)
    };
    let (points, s) = moving(&round);
    assert!(points.iter().all(|&(at, rate)| at == s.ball && rate == s.ball_rate));
    let (points, s) = moving(&chord);
    assert_eq!(points.map(|(at, _)| at), s.contacts);
    assert_eq!(points.map(|(_, rate)| rate), s.contact_rates);
    assert!(s.ball.dist(edge.eval(0.4)) < 1e-12);
}

/// The blend of `chord` between two supports with the centre in the material, folded where `folds` lets it.
fn blended(
    (left, right, edge): &(Surface, Surface, Curve),
    chord: EdgeChord,
    range: (f64, f64),
    folds: bool,
) -> Blended {
    let section = Arc::new(BlendSection::EdgeChord(chord));
    let start = BlendStart::Edge(seeds(left, right, edge, range.0));
    Surface::blend(
        &inside(left),
        &inside(right),
        &section,
        edge,
        range.0,
        range.1,
        folds,
        start,
    )
    .expect("both supports reach")
}

/// The line from `from` through `to`, by its arc length, and the distance of the two.
fn towards(from: Vec3, to: Vec3) -> (Curve, f64) {
    let length = from.dist(to);
    (Curve::Line(Line::new(from, (to - from) * (1.0 / length))), length)
}

#[test]
fn a_curve_on_a_support_meets_the_contact_curve_at_the_contact_point_it_runs_through() {
    let parts = inclined_cylinder(5.0, 3.0, 0.6);
    for chord in [EdgeChord::Lengths([0.7, 1.3]), at_angle(SupportSide::Left, 0.8, 25.0)] {
        let short = blended(&parts, chord, (0.0, 1.0), false);
        let long = blended(&parts, chord, (0.0, 2.0), false);
        // Inside the range of the blend, and beyond its end, where it has no data yet.
        for (from, u) in [(0.2, 0.3), (0.9, 0.8), (1.0, 1.05)] {
            let contact = long.contact_at(SupportSide::Right, u).expect("a cross section");
            // On the plane that cuts the rod a line from the edge.
            let (line, length) = towards(parts.2.eval(from), contact);
            let found = short
                .first_on_contact(SupportSide::Right, &line, (0.0, 3.0 * length), from, 1e-9)
                .expect("a cross section everywhere")
                .expect("the line runs through a contact point");
            assert!(
                (found.t - length).abs() < SECTION_MATCH,
                "{chord:?}: {found:?} against {length}"
            );
            assert!((found.u - u).abs() < SECTION_MATCH && found.edge_point.dist(parts.2.eval(u)) < SECTION_MATCH);
            let near = |t: f64| {
                short
                    .beyond_contact(SupportSide::Right, line.eval(t), from)
                    .expect("a cross section")
            };
            let misses = [0.5, 1.0, 1.5].map(|part| near(part * length));
            assert!(
                misses[0] < 0.0 && misses[1].abs() < SECTION_MATCH && misses[2] > 0.0,
                "{chord:?} from {from} to {u}: {misses:?}"
            );
            // Walked back from beyond the contact curve it is the same place.
            let back = short
                .first_on_contact(SupportSide::Right, &line, (1.5 * length, 0.0), u, 1e-9)
                .expect("a cross section everywhere")
                .expect("the line runs through a contact point");
            assert!((back.t - length).abs() < SECTION_MATCH);
        }
        // On the mantle a generator, down from the edge.
        let at = parts.2.eval(0.6);
        let generator = Curve::Line(Line::new(at, -Vec3::Z));
        let found = short
            .first_on_contact(SupportSide::Left, &generator, (0.0, 5.0), 0.6, 1e-9)
            .expect("a cross section everywhere")
            .expect("the mantle reaches its length");
        let contact = short.contact_at(SupportSide::Left, found.u).expect("a cross section");
        assert!(contact.dist(generator.eval(found.t)) < SECTION_MATCH);
        // Up from the edge the mantle is not the support: the generator only leaves the contact curve behind.
        let up = Curve::Line(Line::new(at, Vec3::Z));
        let none = short.first_on_contact(SupportSide::Left, &up, (0.0, 5.0), 0.6, 1e-9);
        assert_eq!(none, Ok(None));
        let behind = short
            .beyond_contact(SupportSide::Left, up.eval(1.0), 0.6)
            .expect("a cross section");
        assert!(behind < -1.0, "{behind}");
    }
}

#[test]
fn a_curve_meets_the_contact_curve_of_a_folded_chamfer_where_it_meets_that_of_the_procedural_one() {
    let slanted = towards(Vec3::new(5.0, 0.0, 10.0), Vec3::new(4.6, 1.0, 10.0)).0;
    let (_, _, rim) = rim_parts();
    let chordal = towards(rim.eval(1.0), Vec3::new(0.0, 0.0, 3.0)).0;
    for (parts, line, near) in [(box_parts(), slanted, 5.0), (rim_parts(), chordal, 1.0)] {
        for chord in [EdgeChord::Lengths([0.7, 1.3]), at_angle(SupportSide::Left, 0.8, 25.0)] {
            let [folded, general] = [true, false].map(|folds| {
                let blend = blended(&parts, chord, (0.0, 5.0), folds);
                assert_eq!(blend.symmetry.is_some(), folds);
                let found = blend
                    .first_on_contact(SupportSide::Right, &line, (0.0, 4.0), near, 1e-9)
                    .expect("a cross section everywhere")
                    .expect("it crosses the contact curve");
                let beyond = blend
                    .beyond_contact(SupportSide::Right, line.eval(0.3), near)
                    .expect("near the edge");
                (found, beyond)
            });
            assert!(
                (folded.0.t - general.0.t).abs() < SECTION_MATCH,
                "{folded:?} against {general:?}"
            );
            assert!((folded.0.u - general.0.u).abs() < SECTION_MATCH);
            assert!(folded.0.edge_point.dist(general.0.edge_point) < SECTION_MATCH);
            assert!((folded.1 - general.1).abs() < SECTION_MATCH);
        }
    }
}

#[test]
fn a_place_of_the_walk_has_the_rate_of_the_differences_of_its_neighbours() {
    let bent = inclined_cylinder(5.0, 3.0, 0.6);
    for (parts, folds) in [(&bent, false), (&rim_parts(), true)] {
        for chord in [EdgeChord::Lengths([0.7, 1.3]), at_angle(SupportSide::Left, 0.8, 25.0)] {
            let blend = blended(parts, chord, (0.0, 1.0), folds);
            let on_edge = parts.2.eval(0.4);
            let (line, _) = towards(
                on_edge,
                blend.contact_at(SupportSide::Right, 0.7).expect("a cross section"),
            );
            let at = |t: f64| {
                let d = line.derivatives(t, 1);
                Across::of(&blend, SupportSide::Right, d.at(0), 0.5)
                    .and_then(|across| across.walked(t, d.at(1)))
                    .expect("a cross section")
            };
            let h = 1e-6;
            for t in [0.2, 0.9, 1.6] {
                let (before, here, after) = (at(t - h), at(t), at(t + h));
                let slope = (after.miss - before.miss) / (2.0 * h);
                assert!(
                    (slope - here.rate).abs() < 1e-6,
                    "{chord:?} at {t}: {slope} against {}",
                    here.rate
                );
                assert!(here.rate.abs() <= here.speed + 1e-12);
            }
            // At the edge itself the way across it has no direction, and the miss grows as fast as the line leaves.
            let (here, after) = (at(0.0), at(h));
            assert!(
                ((after.miss - here.miss) / h - here.rate).abs() < 1e-4,
                "{chord:?} at the edge"
            );
        }
    }
}

#[test]
fn small_lengths_along_a_bent_edge_keep_their_contact_points_beside_it() {
    // The edge of a cylinder of radius 5 with a plane inclined by 5°, an ellipse: over the longest step of a march the
    // rates of a contact point miss it by 0.025, more than these lengths.
    let parts = inclined_cylinder(5.0, 3.0, 5.0f64.to_radians());
    for chord in [
        EdgeChord::Lengths([0.025, 0.01]),
        EdgeChord::Lengths([0.01, 0.025]),
        EdgeChord::Lengths([0.001, 0.001]),
        at_angle(SupportSide::Left, 0.01, 30.0),
        at_angle(SupportSide::Right, 0.01, 50.0),
    ] {
        for range in [(3.3, 1.5 * PI), (0.3, 1.5), (0.0, TAU)] {
            let surface = from_edge(&parts, chord, range).expect("cross sections along the whole edge");
            assert_keeps(&surface, chord, 150);
        }
    }
}

#[test]
fn a_solve_finds_a_contact_point_only_where_its_support_leads_from_the_edge() {
    // The half of a cylinder of radius 1 over the plane y = 0, with its edge at x = 1. Across the edge the wall is a
    // circle, and at the distance 1.2 from the edge it has two points, at 73.7° and at −73.7°: the second one lies
    // behind the edge, and also where the wall has turned back towards the edge.
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("perpendicular axes");
    let wall = Surface::Cylinder(Cylinder::new(frame, 1.0));
    let parts = (
        wall,
        plane(Vec3::ZERO, -Vec3::Y),
        Curve::Line(Line::new(Vec3::X, Vec3::Z)),
    );
    let solved = |chord: EdgeChord, angle: f64| {
        let surface = from_edge(&parts, chord, (0.0, 1.0)).expect("cross sections");
        let mut x = start_at(&surface, 0.5);
        x[0] = angle;
        Build::of_surface(&surface).solve(0.5, x).map(|s| s.x[0])
    };
    let lengths = EdgeChord::Lengths([1.2, 0.5]);
    for start in [0.2, 1.0, 2.5] {
        let found = solved(lengths, start).expect("the point the wall reaches first");
        assert!(
            (found - 2.0 * 0.6f64.asin()).abs() < SECTION_MATCH,
            "from {start}: {found}"
        );
    }
    for start in [-0.2, -1.0, 4.5, 5.0] {
        let found = solved(lengths, start);
        assert_eq!(found, Err(SolveError::NotConverged), "from {start}");
    }
    // The chord at 30° from the point 1.2 before the edge meets the wall in the same way once on either side.
    let beside = at_angle(SupportSide::Right, 1.2, 30.0);
    let first = solved(beside, 1.0).expect("the point the chord reaches");
    let (s, c) = pm_numerics::sin_cos(first);
    assert!(
        (atan2(s, c + 0.2) - 30f64.to_radians()).abs() < SECTION_MATCH,
        "at {first}"
    );
    assert_eq!(
        solved(beside, 3.5),
        Err(SolveError::NotConverged),
        "the other end of the line"
    );
}

#[test]
fn the_start_of_a_step_is_off_by_a_small_part_of_the_lengths_however_far_the_edge_runs() {
    // Over a tenth of a radian the rates of the parameters miss a contact point on the plane by 5 · 0.1² / 2, and the
    // way of the contact point from the edge, which turns with it, by 0.1² / 2 of itself.
    let parts = inclined_cylinder(5.0, 3.0, 5.0f64.to_radians());
    let step = 0.1;
    for length in [1.0, 0.01, 1e-4] {
        let chord = EdgeChord::Lengths([length, 0.7 * length]);
        let surface = from_edge(&parts, chord, (0.0, 1.0)).expect("cross sections");
        let build = Build::of_surface(&surface);
        let from = build.solve(0.4, start_at(&surface, 0.4)).expect("a cross section");
        let predicted = std::array::from_fn(|i| from.x[i] + from.rate[i] * step);
        let start = build.carried_with_the_edge(&from, 0.4 + step, predicted);
        let to = build.solve(0.4 + step, start).expect("a cross section");
        let off = |x: &[f64; 4]| {
            [0, 1].map(|side| {
                let on = surface.support([SupportSide::Left, SupportSide::Right][side]).surface();
                on.eval(x[2 * side], x[2 * side + 1]).dist(to.contacts[side])
            })
        };
        let (carried, linear) = (off(&start), off(&predicted));
        assert!(
            carried[0].max(carried[1]) < step * step * length,
            "{length}: {carried:?}"
        );
        assert!(linear[0].max(linear[1]) > 0.02, "{length}: {linear:?}");
    }
}
