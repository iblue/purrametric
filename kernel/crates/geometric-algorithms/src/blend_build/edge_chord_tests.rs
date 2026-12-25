//! The chamfer measured from its edge between supports without a common symmetry: its contact points asked for what the
//! measure promises, on the fitted surface at places between its nodes, and against the chord that folds.

use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::sync::Arc;

use pm_geometry::test_support::blend_fixtures::{
    box_parts, inclined_cylinder, rim_of_a_bore, rim_parts, round_and_hole, section, seeds, support,
};
use pm_geometry::test_support::plane;
use pm_geometry::{
    BlendSection, BlendStart, BlendSupport, BlendSurface, BlendSurfaceError, Blended, Curve, CurveEval, Cylinder,
    EdgeChord, Ellipse, ExtrusionSurface, Frame, KnotVector, Line, NormalSide, NurbsCurve, PCurveEval, Sphere,
    SupportSide, Surface, SurfaceEval,
};
use pm_numerics::{CORRECTOR_TARGET, FIT_ACCURACY, Vec2, Vec3, asin, atan2, cos, sin, sqrt};

use super::super::tests::counted;
use super::*;
use crate::prelude::*;

/// How close the fit comes to the exact cross sections: its accuracy, doubled for the error between the places of
/// measurement.
const FIT_MATCH: f64 = 2.0 * FIT_ACCURACY;

/// How close a solved cross section comes to its measure: the target of Newton, with room for the amplification of its
/// residual that [`Build::conditioned_target`] leaves.
const SECTION_MATCH: f64 = 10.0 * CORRECTOR_TARGET;

/// How close the first place of a way comes to its measure, whose zone it is the nearest place of: the linear resolution.
const WAY_MATCH: f64 = LINEAR_RESOLUTION;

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
                .edge_chord_in(&plane, x, chord, &Orientation::default())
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
        .unwrap_or_else(|why| panic!("{chord:?}, folded {folds}: {why:?}"))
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
        // The round opens by 36.9° against the top and bends towards a chord from there, which meets it at 60° as well.
        assert_as_folded(&under_the_top, chord, (0.0, 5.0), &[0.0, 2.5]);
    }
}

#[test]
fn a_chord_meets_a_support_that_bends_towards_it_however_little_the_edge_opens() {
    // A ball of radius 20 with a flat of radius 10, from which it opens by 30° all around: from the point 2 inside the
    // edge of the flat a chord runs through the ball and leaves it at every angle. Its length s is the positive root of
    // s² + 2 b s − ℓ (2 a − ℓ) = 0 with b = (a − ℓ) cos α − h sin α, a the radius and h the height of the flat.
    let (radius, opens) = (20.0, 30.0f64.to_radians());
    let (a, h, length) = (radius * sin(opens), radius * cos(opens), 2.0);
    let ball = Surface::Sphere(Sphere::new(
        Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("a frame"),
        radius,
    ));
    let flat = Frame::new(Vec3::Z * h, Vec3::Z, Vec3::X).expect("a frame");
    let parts = (
        ball,
        Surface::Plane(pm_geometry::Plane::new(flat)),
        Curve::Circle(pm_geometry::Circle::new(flat, a)),
    );
    for degrees in [1.0, 20.0, 29.9, 30.0, 30.1, 40.0, 60.0, 89.0] {
        let chord = at_angle(SupportSide::Right, length, degrees);
        assert_as_folded(&parts, chord, (0.0, 1.0), &[0.0, 0.6]);
        let (sin, cos) = pm_numerics::sin_cos(degrees.to_radians());
        let b = (a - length) * cos - h * sin;
        let s = sqrt(b * b + length * (2.0 * a - length)) - b;
        let expected = Vec3::new(a - length + s * cos, 0.0, h - s * sin);
        let found = blended(&parts, chord, (0.0, 1.0), false)
            .contact_at(SupportSide::Left, 0.0)
            .expect("the chord leaves the ball");
        assert!(
            found.dist(expected) < SECTION_MATCH,
            "{degrees}: {found:?} against {expected:?}"
        );
    }
}

#[test]
fn along_an_edge_that_opens_by_less_than_the_angle_the_chord_keeps_its_length_and_its_angle() {
    // A rod of radius 20 with a flat that runs at 3° to its axis: over this stretch of its edge both open by 25.2° to
    // 40.1°, and across the edge the rod is nearly a circle.
    let parts = inclined_cylinder(20.0, 400.0, 87.0f64.to_radians());
    let range = (25.0f64.to_radians(), 40.0f64.to_radians());
    let (least, most) = (opening(&parts, range.0), opening(&parts, range.1));
    assert!(
        least < 26.0f64.to_radians() && most > 40.0f64.to_radians(),
        "{least} to {most}"
    );
    for degrees in [20.0, 33.0, 40.0, 70.0] {
        let chord = at_angle(SupportSide::Right, 2.0, degrees);
        let surface = from_edge(&parts, chord, range).expect("the rod bends towards the chord");
        assert_keeps(&surface, chord, 20);
    }
}

/// The ways over both supports of `parts`, left and right, to the contact points of `chord` in the plane across the edge
/// at `u`, with the material on the side `sides` of each support, in a body that reaches as far as `reach` from there.
/// None beside an angle where the chord has no contact point to start at.
fn ways_to_contacts(
    (left, right, edge): &(Surface, Surface, Curve),
    sides: [NormalSide; 2],
    chord: EdgeChord,
    u: f64,
    reach: f64,
) -> [Option<ContactWay>; 2] {
    let place = (edge.eval(u), edge.derivative(u));
    let tangent = place.1.normalized().expect("a direction");
    let starts = seeds(left, right, edge, u);
    let over = |side: SupportSide, sought: SoughtContact| {
        let k = side.index();
        let (on, uv) = ([left, right][k], starts[k]);
        let runs = side.quarter_turn(on.normal(uv.x, uv.y) * sides[k].sign(), tangent);
        sought.way_over(on, uv, runs).expect("a curve through the edge")
    };
    [SupportSide::Left, SupportSide::Right].map(|side| {
        if let Some(length) = chord.given_length(side) {
            return Some(over(side, SoughtContact::at_length(place, length, reach)));
        }
        let EdgeChord::LengthAngle {
            side: given,
            length,
            angle,
        } = chord
        else {
            unreachable!("two lengths give both");
        };
        let from = contact_on(&over(given, SoughtContact::at_length(place, length, reach)))?;
        Some(over(side, SoughtContact::at_angle(place, (given, from), angle, reach)))
    })
}

/// The contact point `way` comes to.
fn contact_on(way: &ContactWay) -> Option<Vec3> {
    match way.contact {
        OnTheWay::At(t) => Some(way.curve.eval(t)),
        OnTheWay::Never | OnTheWay::Unknown => None,
    }
}

/// The contact points the ways of [`ways_to_contacts`] come to.
fn contacts_of(ways: &[Option<ContactWay>; 2]) -> [Option<Vec3>; 2] {
    [0, 1].map(|k| contact_on(ways[k].as_ref()?))
}

#[test]
fn a_chord_that_a_support_leaves_behind_has_no_contact_point_there_whatever_its_far_side_does() {
    // Where the plane cuts the rod lowest both open by 38.4°, and across the edge the mantle is a straight line there. A
    // chord at 40° leaves it behind; 365 away it meets the far side of the rod, which another line of the mantle is.
    let parts = inclined_cylinder(5.0, 3.0, 0.9);
    let both = [NormalSide::Negative; 2];
    for (from, missed) in [(SupportSide::Right, 0), (SupportSide::Left, 1)] {
        let of = |degrees: f64, u: f64| ways_to_contacts(&parts, both, at_angle(from, 0.2, degrees), u, 1000.0);
        let [Some(_), Some(_)] = contacts_of(&of(35.0, 0.0)) else {
            panic!("a chord at 35° from {from:?}");
        };
        let ways = of(40.0, 0.0);
        let of_the_side = |k: usize| ways[k].as_ref().expect("the length has a point").contact;
        assert_eq!(of_the_side(missed), OnTheWay::Never, "{from:?}");
        assert!(matches!(of_the_side(1 - missed), OnTheWay::At(_)), "{from:?}");
        // Where the edge opens by more the same chord meets both.
        let [Some(left), Some(right)] = contacts_of(&of(40.0, 1.0)) else {
            panic!("a chord at 40° from {from:?} beside the lowest place");
        };
        let (lengths, off, angles) = measured(&parts.2, 1.0, [left, right]);
        let k = from.index();
        assert!(
            (lengths[k] - 0.2).abs() < WAY_MATCH && off < WAY_MATCH,
            "{lengths:?}, {off}"
        );
        assert!(
            (angles[k] - 40.0f64.to_radians()).abs() * 0.2 < 4.0 * WAY_MATCH,
            "{angles:?}"
        );
    }
}

#[test]
fn a_support_that_bends_away_from_the_chord_misses_it_from_a_length_on() {
    // The material below z = 6 and outside a bore of radius 10 about x, its edge at y = 8. Both open by 126.9° there, and
    // the bore bulges out to y = 10 on its way down. From a point of the top at y = 10.5 the bore ends at 85.5° to the
    // way back: a chord at 100° passes it, one from near the edge meets it.
    let bore = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("a frame"),
        10.0,
    ));
    let top = plane(Vec3::new(0.0, 0.0, 6.0), Vec3::Z);
    let parts = (bore, top, Curve::Line(Line::new(Vec3::new(0.0, 8.0, 6.0), Vec3::X)));
    let on_the_bore = |length: f64, degrees: f64| {
        let sides = [NormalSide::Positive, NormalSide::Negative];
        let [way, _] = ways_to_contacts(&parts, sides, at_angle(SupportSide::Right, length, degrees), 1.0, 100.0);
        way.expect("the top reaches every length")
    };
    assert!(contact_on(&on_the_bore(0.1, 100.0)).is_some());
    assert!(contact_on(&on_the_bore(2.5, 80.0)).is_some());
    // Around the bore back to the edge.
    assert_eq!(on_the_bore(2.5, 100.0).contact, OnTheWay::Never);
}

#[test]
fn a_length_that_no_point_of_a_surface_reaches_has_no_contact_point_on_the_way_around_it() {
    let rod = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("a frame"),
        1.0,
    ));
    let edge = (Vec3::new(1.0, 0.0, 1.0), Vec3::X);
    let top = rod.uv_of(edge.0, Vec2::ZERO).expect("on the rod");
    let way = |length: f64, start: Vec2, towards: Vec3| {
        SoughtContact::at_length(edge, length, 10.0)
            .way_over(&rod, start, towards)
            .expect("a circle")
    };
    for towards in [Vec3::Y, -Vec3::Y] {
        let reached = way(1.9, top, towards);
        let OnTheWay::At(t) = reached.contact else {
            panic!("a point short of the diameter");
        };
        let contact = reached.curve.eval(t);
        assert!((contact.dist(edge.0) - 1.9).abs() < WAY_MATCH && contact.dot(towards) > 0.0);
        let on_the_rod = reached.pcurve.eval(t);
        assert!(rod.eval(on_the_rod.x, on_the_rod.y).dist(contact) <= reached.tolerance);
        assert_eq!(way(2.1, top, towards).contact, OnTheWay::Never);
        // A way that begins a quarter around the rod, as one that goes on from another face, finds the same point.
        let quarter = rod.uv_of(edge.0 - Vec3::Z + towards, Vec2::ZERO).expect("on the rod");
        let later = contact_on(&way(1.9, quarter, -Vec3::Z)).expect("ahead of the start");
        assert!(later.dist(contact) < WAY_MATCH);
        // Back over the edge it comes to the one on the other side.
        let mirrored = contact_on(&way(1.9, quarter, Vec3::Z)).expect("on the other side");
        assert!((mirrored.dist(edge.0) - 1.9).abs() < WAY_MATCH && mirrored.dot(towards) < 0.0);
    }
}

#[test]
fn a_straight_way_meets_a_chord_however_far_away_and_a_bent_one_that_leaves_the_reach_tells_nothing() {
    // The flat z = 0 of a body that reaches 10 from the edge along x, from which a slope falls off by 30°, or a ball of
    // radius 20.
    const REACH: f64 = 10.0;
    let edge = (Vec3::ZERO, Vec3::X);
    let falls = 30.0f64.to_radians();
    let normal = Vec3::new(0.0, sin(falls), cos(falls));
    let along = Vec3::new(0.0, cos(falls), -sin(falls));
    let on = |support: &Surface, degrees: f64| {
        let from = (SupportSide::Left, -Vec3::Y * 2.0);
        let begin = support.uv_of(edge.0, Vec2::ZERO).expect("on the surface");
        SoughtContact::at_angle(edge, from, degrees.to_radians(), REACH)
            .way_over(support, begin, along)
            .expect("a curve through the edge")
    };
    let slope = plane(Vec3::ZERO, normal);
    for degrees in [10.0, 20.0, 29.9] {
        let contact = contact_on(&on(&slope, degrees)).expect("nearer to the chord with every step");
        let [_, far] = at_angle(SupportSide::Left, 2.0, degrees)
            .lengths_at(falls)
            .expect("a smaller angle than the slope");
        assert!((contact.dist(edge.0) - far).abs() < 1e-9 * far, "{degrees}");
    }
    for degrees in [30.0, 31.0, 60.0] {
        assert_eq!(on(&slope, degrees).contact, OnTheWay::Never, "{degrees}");
    }
    let ball = Surface::Sphere(Sphere::new(
        Frame::new(-normal * 20.0, Vec3::X, Vec3::Z).expect("a frame"),
        20.0,
    ));
    // The ball bends to the chord at every angle: at 31° 6.8 from the edge, at 60° 22.6 from it.
    assert!(contact_on(&on(&ball, 31.0)).is_some_and(|contact| contact.dist(edge.0) < REACH));
    assert_eq!(on(&ball, 60.0).contact, OnTheWay::Unknown);
}

#[test]
fn a_way_that_crosses_the_line_of_a_chord_behind_its_start_meets_no_chord_there_and_goes_on() {
    let edge = (Vec3::ZERO, Vec3::X);
    let on = |support: &Surface, (from, degrees): (Vec3, f64), towards: Vec3| {
        let begin = support.uv_of(edge.0, Vec2::ZERO).expect("on the surface");
        SoughtContact::at_angle(edge, (SupportSide::Left, from), degrees.to_radians(), 20.0)
            .way_over(support, begin, towards)
    };
    let round = |centre: Vec3| {
        let frame = Frame::new(centre, Vec3::X, Vec3::Y).expect("a frame");
        Surface::Cylinder(Cylinder::new(frame, 5.0))
    };
    // A groove that falls off by 30° from the flat z = 0. At 25° the chord meets it. At 31° the whole circle lies on
    // one side of its line, and at the larger angles the line crosses the circle in the air, behind the chord.
    let falls = 30.0f64.to_radians();
    let along = Vec3::new(0.0, cos(falls), -sin(falls));
    let groove = round(Vec3::new(0.0, sin(falls), cos(falls)) * 5.0);
    let way = |degrees: f64| on(&groove, (-Vec3::Y * 0.04, degrees), along).expect("a circle");
    assert!(contact_on(&way(25.0)).is_some());
    for degrees in [31.0, 40.0, 60.0, 89.0] {
        assert_eq!(way(degrees).contact, OnTheWay::Never, "{degrees}");
    }
    // Inside a rod the line crosses the circle behind the chord and ahead. The way that comes to it behind first would
    // meet the chord from the side away from the edge.
    let rod = round(-Vec3::Z * 5.0);
    let from = (Vec3::new(0.0, -1.0, -1.0), 60.0);
    assert!(contact_on(&on(&rod, from, Vec3::Y).expect("a circle")).is_some_and(|contact| contact.y > 4.0));
    assert!(on(&rod, from, -Vec3::Y).is_none());
}

#[test]
fn a_way_begins_in_the_plane_beside_its_start_and_goes_on_beyond_the_knots_of_a_surface() {
    // A band along x over a parabola whose knots end 3 from the edge.
    let knots = KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("one span");
    let points = vec![Vec3::ZERO, Vec3::new(0.0, 1.5, 0.0), Vec3::new(0.0, 3.0, -0.5)];
    let parabola = NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("a parabola");
    let band = Surface::Extrusion(Arc::new(ExtrusionSurface::new(
        Curve::Nurbs(Arc::new(parabola)),
        Vec3::X,
    )));
    let edge = (Vec3::new(1.0, 0.0, 0.0), Vec3::X);
    // The parabola begins at 0, and v runs along x. The start may lie off the plane by the tolerance of the edge.
    for off in [0.0, 1e-4, -1e-4] {
        for length in [2.0, 4.0] {
            let way = SoughtContact::at_length(edge, length, 10.0)
                .way_over(&band, Vec2::new(0.0, edge.0.x + off), Vec3::Y)
                .expect("a parabola");
            let contact = contact_on(&way).expect("on the band");
            assert!((contact.dist(edge.0) - length).abs() < WAY_MATCH && (contact.x - 1.0).abs() < WAY_MATCH);
        }
    }
}

#[test]
fn a_single_cross_section_across_the_pole_of_a_ball_is_that_of_a_ball_with_its_poles_elsewhere() {
    // The ball and the plate of the test above, the contact point beyond a pole of the frame the ball is given in.
    let from_top = 53.13f64.to_radians() + 0.08;
    let circle = pm_geometry::Circle::new(Frame::new(Vec3::Z * 3.0, Vec3::Z, Vec3::X).expect("a frame"), 4.0);
    let (plate, edge) = (plane(Vec3::Z * 3.0, Vec3::Z), Curve::Circle(circle));
    let points = [Vec3::new(sin(from_top), 0.0, cos(from_top)), Vec3::Z].map(|axis| {
        let ball = Surface::Sphere(Sphere::new(
            Frame::new(Vec3::ZERO, axis, Vec3::Y).expect("a frame"),
            5.0,
        ));
        BlendSurface::contact_points(
            inside(&ball),
            inside(&plate),
            Arc::new(BlendSection::EdgeChord(EdgeChord::Lengths([1.0, 0.6]))),
            edge.clone(),
            (-0.3, 0.3),
            0.1,
            seeds(&ball, &plate, &edge, 0.1),
        )
        .expect("a chord")
    });
    for (a, b) in points[0].into_iter().zip(points[1]) {
        assert!(a.dist(b) < SECTION_MATCH, "{a:?} against {b:?}");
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

#[test]
fn a_chord_passes_the_places_where_a_contact_point_stands_still() {
    // The oblique cut of a rod of radius 2 is an ellipse whose radius of curvature falls to 2 cos(0.9) = 1.243 at the
    // ends of its longer axis: at 0 and π. A contact point 1.3 to 1.9 inwards on the cut stands still where the radius
    // passes its distance, on either side of the end, and runs back between the two places.
    let parts = inclined_cylinder(2.0, 3.0, 0.9);
    let Curve::Ellipse(rim) = &parts.2 else {
        panic!("{:?}", parts.2)
    };
    let radius = |u: f64| {
        let (sin, cos) = (sin(u), cos(u));
        let (a, b) = (rim.major(), rim.minor());
        let speed = sqrt(a * a * sin * sin + b * b * cos * cos);
        speed * speed * speed / (a * b)
    };
    for on_cut in [1.3, 1.5, 1.9] {
        let chord = EdgeChord::Lengths([0.5, on_cut]);
        let surface = from_edge(&parts, chord, (-FRAC_PI_2, FRAC_PI_2)).expect("both lengths fit everywhere");
        assert_keeps(&surface, chord, 60);
        // The contact point runs back where the ellipse is curved more tightly than it is far away.
        for u in [-1.2, -0.05, 0.0, 0.05, 1.2] {
            let runs = |u: f64| surface.derivatives(u, 1.0, 1).at(1, 0).dot(parts.2.derivative(u));
            assert_eq!(runs(u) > 0.0, radius(u) > on_cut, "{on_cut} at {u}: {}", runs(u));
        }
    }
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
            let gauge = ContactGauge::of(&blend, SupportSide::Right);
            let at = |t: f64| {
                let d = line.derivatives(t, 1);
                let mut place = gauge.start(0.5).expect("a contact point");
                gauge
                    .measured((d.at(0), d.at(1)), &mut place)
                    .and_then(|measured| measured.walked(t, place))
                    .expect("a contact point")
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
fn a_walk_passes_the_place_where_the_supports_turn_by_the_angle_like_any_other() {
    // A rod of radius 5 cut at 0.6 rad: its mantle and the cut turn by 81.3° at u = 1.3, by 70° at u = 0.92 and by
    // 55.6° at u = 0. The chord at 70° from a contact point on the cut meets the mantle 0.96 below the edge at u = 1.3,
    // about 2.9 at 1.05 and 13 at 0.95; at 0.92 it runs along the mantle, and before that place away from it.
    let (tilt, radius) = (0.6, 5.0);
    let parts = inclined_cylinder(radius, 3.0, tilt);
    let chord = at_angle(SupportSide::Right, 0.2, 70.0);
    let blend = blended(&parts, chord, (1.3, 2.5), false);
    let below_the_edge = |depth: f64| {
        let normal = Vec3::new(sin(tilt), 0.0, cos(tilt));
        let along = Vec3::new(cos(tilt), 0.0, -sin(tilt));
        let frame = Frame::new(Vec3::Z * (3.0 - depth), normal, along).expect("a frame");
        Curve::Ellipse(Ellipse::new(frame, radius / cos(tilt), radius))
    };
    let walk = |depth: f64, range: (f64, f64)| {
        let curve = below_the_edge(depth);
        let (found, counters) = counted(|| {
            blend
                .first_on_contact(SupportSide::Left, &curve, range, range.0, 1e-9)
                .expect("a contact point on the cut everywhere")
        });
        let solves = counters.get(Counter::NewtonSolves);
        assert!(solves < 100, "{solves} solves at the depth {depth} over {range:?}");
        found.map(|found| (found, curve.eval(found.t)))
    };
    // Between the edge and the contact curve all the way, past the place where the contact curve runs off.
    assert_eq!(walk(0.3, (1.3, 0.0)), None);
    // Below the contact curve at the start, which comes down to it before it runs off; and from beyond that place.
    let long = blended(&parts, chord, (1.0, 2.5), false);
    for range in [(1.3, 0.0), (0.3, 1.3)] {
        let (found, at) = walk(3.0, range).expect("the contact curve passes the depth 3");
        let contact = long.contact_at(SupportSide::Left, found.u).expect("a cross section");
        assert!(
            contact.dist(at) < SECTION_MATCH,
            "{range:?}: {found:?} at {at:?} against {contact:?}"
        );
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
        assert!((found - 2.0 * asin(0.6)).abs() < SECTION_MATCH, "from {start}: {found}");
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
