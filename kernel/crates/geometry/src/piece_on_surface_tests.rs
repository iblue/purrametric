//! The certified deviation of a quintic piece on a surface ([`PieceOnSurface::deviation_on`]) per type of surface:
//! the bound holds at dense samples of pieces built as tracing builds them, it falls with the fourth power of the
//! length of the piece, the bound of the surface part of its fourth derivative is held against that derivative per
//! type, it gives no number where the surface has no bound, it carries what the ends add, it holds at the edge of the
//! model space, and it evaluates the surface at the two ends of the piece only.

use std::cell::RefCell;
use std::f64::consts::{FRAC_PI_2, FRAC_PI_6, TAU};
use std::hash::Hasher;
use std::sync::Arc;
use std::time::Instant;

use pm_numerics::{Box2, Box3, Range, StableHasher, Transform, Vec2, Vec3, bernstein_value_and_slope};

use crate::approximation_tests::{
    circle, cubic_profile, loft, rational_quarter, rim_round, tilted_segment, twisted_ring, wave,
};
use crate::pieces::{PIECE_DEGREE, PIECE_POINTS, hermite_points};
use crate::test_support::{check_tight_not_above_cheap, same_value};
use crate::{
    Cone, Curve, CurveEval, Cylinder, Domain, ExtrusionSurface, Frame, KnotVector, MEASUREMENT_SIZE_FLOOR, NoProof,
    NormalCone, NotC2Quintics, NotSpanData, NurbsCurve, NurbsCurve2, PCurve, ParameterAxis, PieceDeviation,
    PieceOnSurface, Plane, ProofWay, RemainderTerms, Singularity, Sphere, Surface, SurfaceCurve, SurfaceDerivatives,
    SurfaceEval, Torus,
};
use pm_numerics::{FIT_ACCURACY, LINEAR_RESOLUTION};

fn region(u0: f64, u1: f64, v0: f64, v1: f64) -> Box2 {
    Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1))
}

/// The turn of the tangent over one piece, in rad, as tracing bounds it: a tenth, the largest realistic piece whose
/// deviation the tests prove.
const STEP_TURN: f64 = 0.1;

/// The seed of the pieces the tests draw: any fixed number, fixed so that every run checks the same pieces.
const PIECE_SEED: u64 = 0x7_2026;

/// The pieces drawn per surface: enough lengths, turns and places that a bound that fails somewhere fails in one.
const PIECES: u64 = 64;

/// The halvings of the turn of the tangent of a piece in space from that of a step of tracing
/// ([`STEP_TURN`]) down to the shortest piece drawn, an eighth of it: the pieces of a step and of three
/// refinements of it.
const PIECE_HALVINGS: u64 = 3;

/// The places per piece at which the deviation is measured, its ends included: a thousand.
const MEASURED_PLACES: usize = 1000;

/// The part of a cell kept free at each side when a piece is placed in it: a twentieth, so that the box of the Bézier
/// points of the curve in the parameter plane, which reaches a little beyond the curve, stays in the cell.
const CELL_MARGIN: f64 = 0.05;

/// The least and the largest turn of a drawn piece in the parameter plane, in rad, about the cell scaled to a unit
/// square: from nearly straight to a turn of more than a step of tracing.
const TURNS: (f64, f64) = (0.2, 1.2);

/// The step of the central difference quotients of the third derivatives with which the fourth ones are measured, in
/// the local parameter of a piece: small against the piece, large against the rounding of the third derivatives.
const FOURTH_STEP: f64 = 1e-3;

/// The places per piece at which the fourth derivatives are measured, between the steps at both ends.
const FOURTH_PLACES: usize = 64;

/// The slack of a measured deviation against its bound, in units of the spacing of the numbers at the size of the
/// point: the two evaluations the measurement compares, of the surface and of the Bézier points of the piece, round
/// each operation along the way of a point (de Boor or a placement, de Casteljau over six points). The bound holds
/// the exact deviation; what this slack absorbs is the rounding of the measurement, which no bound can remove.
const EVALUATION_ULPS: f64 = 64.0;

/// The least measured deviation that enters the ratio of the bound to it, in units of the spacing of the numbers at
/// the size of the point: a thousand, so that the rounding of the measurement ([`EVALUATION_ULPS`]) changes the ratio
/// by less than a tenth. Below it the deviation is the rounding of the data, and the ratio says nothing of the bound.
const MEASURABLE_ULPS: f64 = 1024.0;

/// The corner of the model space the surfaces are moved to: 4·10⁵ mm along every axis, near the edge of the model
/// space, where a unit in the last place of a coordinate is about 6·10⁻¹¹ mm.
const EDGE: f64 = 4.0e5;

/// The least and the largest factor by which the bound falls per halving of a piece by the bounds of lengths: about
/// sixteen, the fourth power of two, as the hodographs of the piece scale with the powers of its length. Less where
/// the ends, which do not fall, carry a part of the bound; more where the bounds of the higher derivatives of a
/// procedural surface shrink with the box of the piece as well. Measured over three halvings of a piece of a step of
/// tracing per type: 16.05 to 21.2.
const FALL: (f64, f64) = (15.0, 24.0);

/// As [`FALL`] where the surface encloses its partial derivatives and the enclosure of E⁗ with signs may decide
/// ([`RemainderTerms::signed_fourth`]): its width falls with the variation of E⁗ over the piece, up to 32, the fifth
/// power of two, and more where it takes over from the bounds of lengths between two halvings. Measured on the sweep:
/// 36.7 at the first halving.
const FALL_SIGNED: (f64, f64) = (15.0, 40.0);

/// The halvings over which the fall of the bound is checked: three, from a piece of a step of tracing to an eighth.
const FALL_HALVINGS: usize = 3;

/// The quality of the bounds of a surface that its pieces are held to: the bound M_S of |(S ∘ a)⁗| against the
/// measured sup |(S ∘ a)⁗| over each piece, at most eight in the median and 64 at most over the drawn pieces. What
/// lies above is the looseness of the bounds of the higher derivatives of that type and the chain rule, not of the
/// method; the ratio of the whole bound to the measured deviation is no measure of the bounds (the bounds of the
/// fourth derivatives of S ∘ a and of C nearly cancel in E⁗, see [`crate::piece_on_surface`]) and is only printed.
const QUALITY_TARGET: (f64, f64) = (8.0, 64.0);

/// The limits held per type where its bounds lie above [`QUALITY_TARGET`], median and largest, the part above it
/// rounded up from the measurement to two significant digits, so that they get no worse unnoticed: the guided loft
/// (70.8 at most, 2.76 in the median). With its enclosures per coordinate ([`SurfaceEval::derivative_enclosures`]) its
/// bounds of the surface lie at the partial derivatives measured over the box of a piece; what remains above is the
/// chain rule, which takes every term of D⁴S by the magnitude of its partial derivatives. The loft (3.20 in the median,
/// 17.1 at most) and the sweep (2.71, 33.9) have their enclosures and lie within the target.
const QUALITY_ABOVE_TARGET: [(&str, f64, f64); 1] = [("guided loft", 8.0, 71.0)];

/// The most halvings [`halvings_to`] takes before it fails: eight, twice the most a piece of a step of tracing needs by
/// the general way (four), and a bound that falls with the fourth power falls by 16⁸ ≈ 4·10⁹ over them. Each halving
/// doubles the pieces, so the limit bounds the work at 2⁸ proofs per piece: a bound that does not fall (a wrong one)
/// fails the test at the limit instead of halving without end.
const MOST_HALVINGS: usize = 8;

/// One surface of every type, all of which have bounds of their higher derivatives, with the range of its parameter
/// plane in which its pieces are drawn: the surfaces of the tests of the Taylor patches, a ring torus, and a plane, a
/// cylinder, a cone and a sphere, placed obliquely, away from the apex and the poles.
fn every_type() -> Vec<(&'static str, Surface, Box2)> {
    let frame = Frame::new(Vec3::new(1.0, -2.0, 0.5), Vec3::new(0.0, 0.6, 0.8), Vec3::X).expect("a frame");
    vec![
        ("plane", Surface::Plane(Plane::new(frame)), region(-5.0, 5.0, -3.0, 4.0)),
        (
            "cylinder",
            Surface::Cylinder(Cylinder::new(frame, 2.5)),
            region(0.0, TAU, -3.0, 3.0),
        ),
        (
            "cone",
            Surface::Cone(Cone::new(frame, 1.5, 0.5)),
            region(0.0, TAU, -1.5, 3.0),
        ),
        (
            "sphere",
            Surface::Sphere(Sphere::new(frame, 4.0)),
            region(0.0, TAU, -1.2, 1.2),
        ),
        (
            "bicubic NURBS",
            Surface::Nurbs(Arc::new(wave())),
            region(0.0, 1.0, 0.0, 1.0),
        ),
        (
            "rational NURBS",
            Surface::Nurbs(Arc::new(rational_quarter())),
            region(0.0, 1.0, 0.0, 1.0),
        ),
        (
            "extrusion of a circle",
            Surface::Extrusion(Arc::new(ExtrusionSurface::new(circle(0.0, 5.0), Vec3::Z))),
            region(0.0, 6.0, -2.0, 3.0),
        ),
        (
            "extrusion of a cubic",
            Surface::Extrusion(Arc::new(ExtrusionSurface::new(
                Curve::Nurbs(Arc::new(cubic_profile())),
                Vec3::new(0.0, 0.6, 0.8),
            ))),
            region(0.0, 1.0, -2.0, 3.0),
        ),
        (
            "blend",
            Surface::Blend(Arc::new(rim_round())),
            region(0.0, 2.0, -1.0, 1.0),
        ),
        (
            "sweep",
            Surface::Sweep(Arc::new(twisted_ring())),
            region(0.0, TAU, 0.0, TAU),
        ),
        ("loft", Surface::Loft(Arc::new(loft())), region(0.0, 1.0, 0.0, 2.0)),
        (
            "guided loft",
            Surface::GuidedLoft(Arc::new(tilted_segment())),
            region(0.0, 1.0, 0.0, 2.0),
        ),
        (
            "torus",
            Surface::Torus(Torus::new(frame, 10.0, 2.0)),
            region(0.0, TAU, 0.0, TAU),
        ),
    ]
}

/// The widest cell of `range` between the singular lines of `s` in it ([`SurfaceEval::singularities`]): per direction
/// the widest interval between two neighbouring lines or the ends of the range, within which no derivative jumps, so
/// that a piece drawn in it lies in one piece of the surface.
fn smooth_cell(s: &Surface, range: Box2) -> Box2 {
    let lines = s.singularities(range);
    let widest = |k: usize| {
        let mut cuts: Vec<f64> = vec![range.min.component(k), range.max.component(k)];
        cuts.extend(lines.iter().filter(|l: &&Singularity| l.across() == k).map(|l| l.at));
        cuts.sort_by(f64::total_cmp);
        cuts.windows(2)
            .map(|w| (w[0], w[1]))
            .max_by(|a, b| (a.1 - a.0).total_cmp(&(b.1 - b.0)))
            .expect("a range has a width")
    };
    let ((u0, u1), (v0, v1)) = (widest(0), widest(1));
    region(u0, u1, v0, v1)
}

/// A circular arc in the parameter plane over t ∈ [0, 1], drawn in a unit square and mapped onto a cell: the curve of
/// a piece in the parameter plane, as smooth as a branch and not a polynomial, so that its quintic is not exact.
#[derive(Clone, Copy, Debug)]
struct Track {
    cell: Box2,
    centre: Vec2,
    radius: f64,
    start: f64,
    turn: f64,
}

impl Track {
    /// The point, the first and the second derivative by t at t.
    fn at(&self, t: f64) -> [Vec2; 3] {
        let size = self.cell.max - self.cell.min;
        let scale = |p: Vec2| Vec2::new(p.x * size.x, p.y * size.y);
        let angle = self.start + self.turn * t;
        let (s, c) = (pm_numerics::sin(angle), pm_numerics::cos(angle));
        let r = self.radius;
        [
            self.cell.min + scale(self.centre + Vec2::new(c, s) * r),
            scale(Vec2::new(-s, c) * (r * self.turn)),
            scale(Vec2::new(c, s) * (-r * self.turn * self.turn)),
        ]
    }

    /// The track of half the length from the same start: the first half, parametrized over [0, 1] again.
    fn halved(&self) -> Track {
        Track {
            radius: self.radius,
            turn: self.turn / 2.0,
            ..*self
        }
    }
}

/// The draw `quantity` of piece `k` from `seed`: a hash of the three ([`StableHasher`]), deterministic.
fn draw(seed: u64, k: u64, quantity: u64) -> u64 {
    let mut h = StableHasher::new();
    for word in [seed, k, quantity] {
        h.write_u64(word);
    }
    h.finish()
}

/// The track `k` drawn from `seed` in `cell` on `s` ([`track_turning`]), whose tangent in space turns by the turn of
/// a step of tracing ([`STEP_TURN`]) halved 0 to [`PIECE_HALVINGS`] times, as a step of tracing and its
/// refinements end.
fn drawn_track(s: &impl SurfaceEval, cell: Box2, seed: u64, k: u64) -> Track {
    let target = STEP_TURN / (1_u64 << (draw(seed, k, 0) % (PIECE_HALVINGS + 1))) as f64;
    track_turning(s, cell, seed, k, target)
}

/// The track `k` drawn from `seed` in `cell` on `s`: an arc of half the side of the cell scaled to a unit square, with
/// a turn there within [`TURNS`], a direction and a place drawn evenly where it fits within the margins; then
/// shortened from its start until the tangent of its image in space turns by at most `target`, in rad.
/// Deterministic: the draws are hashes of the seed, the piece and the quantity ([`draw`]).
fn track_turning(s: &impl SurfaceEval, cell: Box2, seed: u64, k: u64, target: f64) -> Track {
    let draw = |quantity: u64| draw(seed, k, quantity);
    // The 53 high bits of a hash as a fraction in [0, 1), exact in a double.
    let fraction = |bits: u64| (bits >> 11) as f64 / (1_u64 << 53) as f64;
    let turn = (TURNS.0 + (TURNS.1 - TURNS.0) * fraction(draw(1))) * if draw(2) % 2 == 0 { 1.0 } else { -1.0 };
    let start = TAU * fraction(draw(3));
    let unit = Track {
        cell: region(0.0, 1.0, 0.0, 1.0),
        centre: Vec2::ZERO,
        radius: 0.5 / turn.abs(),
        start,
        turn,
    };
    // The box of the arc about the origin, from dense samples, and a place where it fits.
    let points: Vec<Vec2> = (0..=64).map(|i| unit.at(i as f64 / 64.0)[0]).collect();
    let b = Box2::from_points(points);
    let room = 1.0 - 2.0 * CELL_MARGIN;
    let place =
        |k: usize, d: u64| CELL_MARGIN + (room - (b.max - b.min).component(k)) * fraction(draw(d)) - b.min.component(k);
    let mut track = Track {
        cell,
        centre: Vec2::new(place(0, 4), place(1, 5)),
        ..unit
    };
    // The turn in space grows about as the length; a few rounds bring it to the target from above.
    for _ in 0..SHORTENINGS {
        let turned = turn_in_space(s, &track);
        if turned <= target {
            break;
        }
        track.turn *= target / turned;
    }
    track
}

/// The rounds in which [`track_turning`] shortens a track to the turn it aims at: the turn in space is about
/// proportional to the length, so each round comes close, and four leave it within a few percent.
const SHORTENINGS: usize = 4;

/// The places at which the turn of the tangent in space along a track is summed ([`turn_in_space`]).
const TURN_PLACES: usize = 32;

/// The turn of the tangent of the image of `track` on `s` in space, in rad: the sum of the angles between the
/// tangents at [`TURN_PLACES`] + 1 places.
fn turn_in_space(s: &impl SurfaceEval, track: &Track) -> f64 {
    let tangent = |t: f64| {
        let [p, d1, _] = track.at(t);
        let d = s.derivatives(p.x, p.y, 1);
        d.at(1, 0) * d1.x + d.at(0, 1) * d1.y
    };
    (0..TURN_PLACES)
        .map(|i| {
            let (a, b) = (
                tangent(i as f64 / TURN_PLACES as f64),
                tangent((i + 1) as f64 / TURN_PLACES as f64),
            );
            pm_numerics::atan2(a.cross(b).length(), a.dot(b))
        })
        .sum()
}

/// The piece over [0, 1] of `track` on `s` ([`piece_along`]).
fn piece_on(s: &impl SurfaceEval, track: &Track) -> PieceOnSurface {
    piece_along(s, |t| track.at(t))
}

/// The piece over [0, 1] of the curve `curve` in the parameter plane of `s` (its point, first and second derivative
/// at t), built as tracing builds the piece between two nodes: the nodes exactly on the surface, the rates and
/// accelerations of the curve in space from those in the parameter plane by the chain rule (S_u u′ + S_v v′ = C′),
/// both curves the quintics after Hermite from the value and the first two derivatives at both nodes
/// ([`hermite_points`]).
fn piece_along(s: &impl SurfaceEval, curve: impl Fn(f64) -> [Vec2; 3]) -> PieceOnSurface {
    let node = |t: f64| {
        let [p, d1, d2] = curve(t);
        let d = s.derivatives(p.x, p.y, 2);
        let space = [
            d.at(0, 0),
            d.at(1, 0) * d1.x + d.at(0, 1) * d1.y,
            d.at(2, 0) * (d1.x * d1.x)
                + d.at(1, 1) * (2.0 * d1.x * d1.y)
                + d.at(0, 2) * (d1.y * d1.y)
                + d.at(1, 0) * d2.x
                + d.at(0, 1) * d2.y,
        ];
        (space, [p, d1, d2])
    };
    let ((space0, plane0), (space1, plane1)) = (node(0.0), node(1.0));
    PieceOnSurface {
        space: hermite_points(1.0, space0, space1),
        plane: hermite_points(1.0, plane0, plane1),
    }
}

/// The largest deviation |S(a(s)) − C(s)| of `piece` on `s` at [`MEASURED_PLACES`] places, its ends included, and
/// the largest magnitude of a coordinate of a point there.
fn measured(s: &impl SurfaceEval, piece: &PieceOnSurface) -> (f64, f64) {
    let (mut gap, mut size) = (0.0_f64, 0.0_f64);
    for i in 0..MEASURED_PLACES {
        let x = i as f64 / (MEASURED_PLACES - 1) as f64;
        let (a, _) = bernstein_value_and_slope(&piece.plane, x);
        let (c, _) = bernstein_value_and_slope(&piece.space, x);
        let p = s.eval(a.x, a.y);
        gap = gap.max(p.dist(c));
        size = size.max(p.x.abs()).max(p.y.abs()).max(p.z.abs());
    }
    (gap, size)
}

/// The spacing of the numbers at the size `size`, at least [`MEASUREMENT_SIZE_FLOOR`]: a unit in the last place
/// there.
fn spacing(size: f64) -> f64 {
    size.max(MEASUREMENT_SIZE_FLOOR) * f64::EPSILON
}

/// The knots of a quintic over [0, 1] without inner knots: a NURBS with the Bézier points of a piece as its control
/// points is the piece, for its derivatives.
fn quintic_knots() -> Arc<KnotVector> {
    let mut knots = vec![0.0; PIECE_DEGREE + 1];
    knots.extend([1.0; PIECE_DEGREE + 1]);
    Arc::new(KnotVector::new(PIECE_DEGREE, knots, false).expect("a clamped quintic"))
}

/// The bound of the general way of `piece` on `s` ([`PieceOnSurface::remainder_on`]) with its terms.
fn remainder(piece: &PieceOnSurface, s: &impl SurfaceEval) -> (f64, RemainderTerms) {
    let d = piece.remainder_on(s).expect("a piece in a smooth cell");
    match d.way {
        ProofWay::Remainder(terms) => (d.bound.value(), terms),
        ProofWay::Exact => panic!("the general way gives the terms of its remainder"),
    }
}

/// What one drawn piece gives: its bound, that of the general way with its terms, and the measured quantities the
/// bounds are compared with.
#[derive(Clone, Copy, Debug)]
struct Measurement {
    /// The bound of [`PieceOnSurface::deviation_on`], by the way it takes.
    deviation: PieceDeviation,
    /// The bound of the general way and its terms.
    general: f64,
    terms: RemainderTerms,
    /// The largest measured deviation at [`MEASURED_PLACES`] places.
    gap: f64,
    /// The largest magnitude of a coordinate of the piece.
    size: f64,
    /// The largest measured |(S ∘ a)⁗| over the piece, and a value below it by the tolerance of its measurement: what
    /// the bound M_S must reach.
    surface_fourth: f64,
    surface_least: f64,
    /// The largest |C⁗| over the piece in closed form, and the rounding of its computation.
    curve_fourth: f64,
    curve_rounding: f64,
    /// The largest measured |E⁗| = |(S ∘ a)⁗ − C⁗| over the piece.
    deviation_fourth: f64,
}

/// The fourth derivatives of S ∘ a and of E = S ∘ a − C measured over a piece ([`measured_fourth`]): the largest
/// magnitude of each, and the largest value that surely lies below it ([`difference_tolerance`]).
#[derive(Clone, Copy, Debug)]
struct Fourth {
    surface: f64,
    surface_least: f64,
    deviation: f64,
    deviation_least: f64,
}

/// The fourth derivatives of S ∘ a and of E = S ∘ a − C measured at [`FOURTH_PLACES`] places of `piece`, as central
/// difference quotients of the third derivatives by the chain rule of a curve on a surface ([`SurfaceCurve`]), with
/// two steps for their tolerance ([`Fourth`]). The plane, the cylinder, the cone and the sphere give a curve on them no
/// bounds, but its derivatives all the same.
fn measured_fourth(s: &Surface, piece: &PieceOnSurface) -> Fourth {
    let plane = NurbsCurve2::new(quintic_knots(), piece.plane.to_vec(), Vec::new()).expect("a quintic piece");
    let on = SurfaceCurve::new(s.clone(), PCurve::Nurbs2(Arc::new(plane)));
    let space = NurbsCurve::new(quintic_knots(), piece.space.to_vec(), Vec::new()).expect("a quintic piece");
    let third = |x: f64| (on.derivatives(x, 3).at(3), space.derivatives(x, 3).at(3));
    let quotient = |x: f64, h: f64| {
        let ((a_plus, c_plus), (a_minus, c_minus)) = (third(x + h), third(x - h));
        let size = a_plus.length().max(a_minus.length());
        (
            (a_plus - a_minus) * (0.5 / h),
            (a_plus - c_plus - (a_minus - c_minus)) * (0.5 / h),
            size,
        )
    };
    let mut out = Fourth {
        surface: 0.0,
        surface_least: 0.0,
        deviation: 0.0,
        deviation_least: 0.0,
    };
    for j in 0..FOURTH_PLACES {
        let x = FOURTH_STEP + (1.0 - 2.0 * FOURTH_STEP) * j as f64 / (FOURTH_PLACES - 1) as f64;
        let (coarse, coarse_deviation, _) = quotient(x, FOURTH_STEP);
        let (fine, fine_deviation, size) = quotient(x, FOURTH_STEP / 2.0);
        out.surface = out.surface.max(fine.length());
        out.surface_least = out
            .surface_least
            .max(fine.length() - difference_tolerance(coarse, fine, size));
        out.deviation = out.deviation.max(fine_deviation.length());
        out.deviation_least = out
            .deviation_least
            .max(fine_deviation.length() - difference_tolerance(coarse_deviation, fine_deviation, size));
    }
    out
}

/// The tolerance of a central difference quotient `fine` of step h/2 of the third derivative g‴, of size at most
/// `size`, against g⁗, from the quotient `coarse` of step h: the quotient of step h is g⁗ + g⁽⁶⁾ h²/6 + O(h⁴), so the
/// difference of the two is three quarters of the error of the coarse one and three times that of the fine one
/// (Richardson), and it is taken whole, three times the estimate; plus the rounding of the two third derivatives,
/// [`EVALUATION_ULPS`] units each, divided by the step.
fn difference_tolerance(coarse: Vec3, fine: Vec3, size: f64) -> f64 {
    (coarse - fine).length() + 2.0 * EVALUATION_ULPS * f64::EPSILON * size / FOURTH_STEP
}

/// The roundings of a coordinate of the difference of the fourth order of six Bézier points, P₄ − 4P₃ + 6P₂ − 4P₁ +
/// P₀ and the same one place on: four products by small integers (exact) and four sums, each rounding by at most a
/// unit of the largest partial sum, at most 16 times the largest point; eight leave room for the second order.
const DIFFERENCE_ROUNDINGS: f64 = 8.0;

/// The largest |C⁗| over the piece in closed form: C⁗ is linear in s, 5 · 4 · 3 · 2 times a convex combination of the
/// two differences of the fourth order of the Bézier points, so largest at an end; with the rounding of its
/// computation ([`DIFFERENCE_ROUNDINGS`] units of 16 times the largest coordinate, times 120).
fn curve_fourth(piece: &PieceOnSurface) -> (f64, f64) {
    let p = piece.space;
    let fourth = |i: usize| p[i + 4] - p[i + 3] * 4.0 + p[i + 2] * 6.0 - p[i + 1] * 4.0 + p[i];
    let largest = p
        .iter()
        .fold(0.0_f64, |l, q| l.max(q.x.abs()).max(q.y.abs()).max(q.z.abs()));
    let factor = (PIECE_DEGREE * (PIECE_DEGREE - 1) * (PIECE_DEGREE - 2) * (PIECE_DEGREE - 3)) as f64;
    (
        factor * fourth(0).length().max(fourth(1).length()),
        factor * DIFFERENCE_ROUNDINGS * f64::EPSILON * 16.0 * largest * pm_numerics::sqrt(3.0),
    )
}

/// The bounds and measurements of the [`PIECES`] pieces drawn on `s` within the smooth cell of `range`.
fn measure(s: &Surface, range: Box2) -> Vec<Measurement> {
    let cell = smooth_cell(s, range);
    (0..PIECES)
        .map(|k| {
            let track = drawn_track(s, cell, PIECE_SEED, k);
            let piece = piece_on(s, &track);
            let deviation = piece
                .deviation_on(s)
                .unwrap_or_else(|why| panic!("no proof of piece {k} in {cell:?}: {why:?}"));
            let (gap, size) = measured(s, &piece);
            let Fourth {
                surface: surface_fourth,
                surface_least,
                deviation: deviation_fourth,
                ..
            } = measured_fourth(s, &piece);
            let (curve_fourth, curve_rounding) = curve_fourth(&piece);
            let (general, terms) = remainder(&piece, s);
            Measurement {
                deviation,
                general,
                terms,
                gap,
                size,
                surface_fourth,
                surface_least,
                curve_fourth,
                curve_rounding,
                deviation_fourth,
            }
        })
        .collect()
}

/// The median and the largest of `values`; nothing for none.
fn median_and_largest(mut values: Vec<f64>) -> Option<(f64, f64)> {
    values.sort_by(f64::total_cmp);
    Some((*values.get(values.len() / 2)?, *values.last()?))
}

/// The part [a, b] of `track`, over [0, 1] again: its point and its derivatives by the new parameter.
fn part(track: Track, a: f64, b: f64) -> impl Fn(f64) -> [Vec2; 3] {
    move |t| {
        let [p, d1, d2] = track.at(a + (b - a) * t);
        [p, d1 * (b - a), d2 * ((b - a) * (b - a))]
    }
}

/// The bound by which [`halvings_to`] halves a piece.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Way {
    /// The general way, the remainder with bounds of lengths ([`PieceOnSurface::remainder_on`]).
    General,
    /// The way [`PieceOnSurface::deviation_on`] takes.
    Chosen,
    /// The best a signed enclosure of E⁗ could reach: ρ of the general way and the measured sup |E⁗| in place of the
    /// sum of the bounds of |(S ∘ a)⁗| and |C⁗|. An estimate, not a bound: the measurement errs by its tolerance
    /// ([`difference_tolerance`]), and any enclosure lies above the measured supremum.
    Ideal,
}

/// How often the part [a, b] of `track` on `s` is halved until the bound of every piece is at most `target`, each
/// half a piece of its own between exact nodes, as the refinement of the proof halves a piece: 0 where the bound of
/// the piece holds the target already. By the way `way` ([`Way`]). Fails at [`MOST_HALVINGS`].
fn halvings_to(s: &Surface, track: Track, (a, b): (f64, f64), target: f64, way: Way, depth: usize) -> usize {
    let piece = piece_along(s, part(track, a, b));
    let bound = match way {
        Way::General => remainder(&piece, s).0,
        Way::Chosen => piece
            .deviation_on(s)
            .expect("a part of a piece in a smooth cell")
            .bound
            .value(),
        Way::Ideal => remainder(&piece, s).1.ends.value() + measured_fourth(s, &piece).deviation / 384.0,
    };
    if bound <= target {
        return 0;
    }
    assert!(
        depth < MOST_HALVINGS,
        "halved {MOST_HALVINGS} times, and the bound {bound} of [{a}, {b}] is still above {target}"
    );
    let middle = (a + b) / 2.0;
    let half = |range: (f64, f64)| halvings_to(s, track, range, target, way, depth + 1);
    1 + half((a, middle)).max(half((middle, b)))
}

/// N1, N2: over [`PIECES`] pieces drawn per type, built as tracing builds them, the measured deviation at a thousand
/// places of each lies within its bound, up to the rounding of the measurement itself.
#[test]
fn the_bound_holds_at_a_thousand_places_of_every_piece() {
    for (name, s, range) in every_type() {
        for (k, m) in measure(&s, range).iter().enumerate() {
            let slack = EVALUATION_ULPS * spacing(m.size);
            assert!(
                m.gap <= m.deviation.bound.value() + slack,
                "{name}, piece {k}: measured {} beyond the bound {:?}",
                m.gap,
                m.deviation
            );
        }
    }
}

/// Each part of the bound holds by itself at every drawn piece of every type, so that an error in one part cannot hide
/// behind the size of the whole: M_S reaches the measured sup |(S ∘ a)⁗| less the tolerance of its measurement, and
/// M_C the sup |C⁗| in closed form less its rounding. The whole bound lies three to five orders above the measured
/// deviation, which would hide a wrong coefficient of the chain rule.
#[test]
fn every_part_of_the_bound_holds_its_own_derivative() {
    for (name, s, range) in every_type() {
        for (k, m) in measure(&s, range).iter().enumerate() {
            let d = m.terms;
            assert!(
                d.surface_fourth.value() >= m.surface_least,
                "{name}, piece {k}: M_S {:?} below the measured |(S ∘ a)⁗| {} (surely above {})",
                d.surface_fourth,
                m.surface_fourth,
                m.surface_least
            );
            assert!(
                d.curve_fourth.value() >= m.curve_fourth - m.curve_rounding,
                "{name}, piece {k}: M_C {:?} below |C⁗| = {}",
                d.curve_fourth,
                m.curve_fourth
            );
        }
    }
}

/// The places at which [`the_ends_bound_the_interpolation_of_their_deviations`] samples the cubic Hermite
/// interpolation of the measured deviations at the ends.
const HERMITE_PLACES: usize = 1000;

/// The size of the offsets by which [`the_ends_bound_the_interpolation_of_their_deviations`] moves the Bézier points
/// at the ends of a piece off the surface, in mm: far above the rounding of the data, so that ρ is made of them.
const END_OFFSET: f64 = 1e-4;

/// ρ against the measured deviations at the ends, per type at pieces whose two first and two last Bézier points in
/// space are moved by drawn offsets, so that E(0), E(1), E′(0) and E′(1) are none of them 0: ρ holds the cubic
/// Hermite interpolation H of the measured values at a thousand places (the claim it makes), and with it |E(0)| and
/// |E(1)|; the whole bound holds the measured deviation.
#[test]
fn the_ends_bound_the_interpolation_of_their_deviations() {
    let n = PIECE_DEGREE as f64;
    for (name, s, range) in every_type() {
        let cell = smooth_cell(&s, range);
        for k in 0..EDGE_PIECES {
            let mut piece = piece_on(&s, &drawn_track(&s, cell, PIECE_SEED, k));
            let offset = |q: u64| {
                let unit = |c: u64| (draw(PIECE_SEED, k, 16 + 3 * q + c) >> 11) as f64 / (1_u64 << 53) as f64 - 0.5;
                Vec3::new(unit(0), unit(1), unit(2)) * (2.0 * END_OFFSET)
            };
            // Every other piece moves only its second point: E(0) stays 0 and H = E′(0) · s (1 − s)², whose largest
            // magnitude is 4/27 |E′(0)|, the weight of the slopes in ρ, reached exactly.
            let moved: &[usize] = if k % 2 == 0 {
                &[0, 1, PIECE_DEGREE - 1, PIECE_DEGREE]
            } else {
                &[1]
            };
            for (q, &i) in moved.iter().enumerate() {
                piece.space[i] = piece.space[i] + offset(q as u64);
            }
            let d = piece.deviation_on(&s).expect("a piece in a smooth cell");
            // The measured deviation and its slope at an end, from the Bézier points as the proof takes them.
            let at = |e: usize, (i, j): (usize, usize)| {
                let (p, a) = (piece.plane[e], piece.plane[i]);
                let derivatives = s.derivatives(p.x, p.y, 1);
                let rate = (piece.plane[j] - a) * n;
                let slope = derivatives.at(1, 0) * rate.x + derivatives.at(0, 1) * rate.y
                    - (piece.space[j] - piece.space[i]) * n;
                (derivatives.at(0, 0) - piece.space[e], slope)
            };
            let (e0, d0) = at(0, (0, 1));
            let (e1, d1) = at(PIECE_DEGREE, (PIECE_DEGREE - 1, PIECE_DEGREE));
            let size = piece.space[0].length().max(1.0);
            let slack = EVALUATION_ULPS * f64::EPSILON * size;
            let rho = remainder(&piece, &s).1.ends.value();
            assert!(rho >= e0.length().max(e1.length()) - slack, "{name}, piece {k}: {d:?}");
            for i in 0..HERMITE_PLACES {
                let x = i as f64 / (HERMITE_PLACES - 1) as f64;
                let h = e0 * ((1.0 + 2.0 * x) * (1.0 - x) * (1.0 - x))
                    + d0 * (x * (1.0 - x) * (1.0 - x))
                    + e1 * (x * x * (3.0 - 2.0 * x))
                    - d1 * (x * x * (1.0 - x));
                assert!(
                    h.length() <= rho + slack,
                    "{name}, piece {k}: |H({x})| = {} beyond ρ = {rho}",
                    h.length()
                );
            }
            let (gap, size) = measured(&s, &piece);
            assert!(
                gap <= d.bound.value() + EVALUATION_ULPS * spacing(size),
                "{name}, piece {k}"
            );
        }
    }
}

/// The product of two polynomials in the power basis (`a[j]` belongs to sʲ).
fn product(a: &[f64], b: &[f64]) -> Vec<f64> {
    let mut out = vec![0.0; a.len() + b.len() - 1];
    for (i, x) in a.iter().enumerate() {
        for (j, y) in b.iter().enumerate() {
            out[i + j] += x * y;
        }
    }
    out
}

/// The fourth derivative at s = 1 of the polynomial with the coefficients `c` in the power basis.
fn fourth_at_one(c: &[f64]) -> f64 {
    c.iter()
        .enumerate()
        .skip(4)
        .map(|(k, x)| (k * (k - 1) * (k - 2) * (k - 3)) as f64 * x)
        .sum()
}

/// The Bézier patch of the degrees (`p`, `q`) over [0, 1]² with the control points `point(i, j)`, as a NURBS surface.
fn patch(p: usize, q: usize, point: impl Fn(usize, usize) -> Vec3) -> Surface {
    let knots = |d: usize| {
        let mut k = vec![0.0; d + 1];
        k.extend(std::iter::repeat_n(1.0, d + 1));
        Arc::new(KnotVector::new(d, k, false).expect("a clamped Bézier knot vector"))
    };
    let points = (0..=p)
        .flat_map(|i| (0..=q).map(move |j| (i, j)))
        .map(|(i, j)| point(i, j))
        .collect();
    Surface::Nurbs(Arc::new(
        crate::NurbsSurface::new(knots(p), knots(q), points, Vec::new()).expect("a regular patch"),
    ))
}

/// The piece whose curve in the parameter plane is the polynomial (u(s), v(s)) with the coefficients `u` and `v` in
/// the power basis, of degree at most 5, and whose curve in space is its image's Bézier points (any curve in space
/// serves: the test asks only for M_S).
fn polynomial_piece(s: &Surface, u: &[f64], v: &[f64]) -> PieceOnSurface {
    let mut power = [Vec2::ZERO; PIECE_POINTS];
    for (k, slot) in power.iter_mut().enumerate() {
        *slot = Vec2::new(u.get(k).copied().unwrap_or(0.0), v.get(k).copied().unwrap_or(0.0));
    }
    let mut plane = [Vec2::ZERO; PIECE_POINTS];
    pm_numerics::power_to_bernstein(&power, &mut plane);
    PieceOnSurface {
        space: plane.map(|p| s.eval(p.x, p.y)),
        plane,
    }
}

/// The exact |(S ∘ a)⁗| at s = 1 of a case of [`the_chain_rule_meets_the_fourth_derivative_of_polynomials_exactly`],
/// from the coefficients of u(s) and v(s) in the power basis.
type Exact = fn(&[f64], &[f64]) -> f64;

/// The cases of the chain rule: a patch, the coefficients of u(s) and v(s) in the power basis, and the exact
/// |(S ∘ a)⁗| at s = 1. Each addresses its terms of (S ∘ a)⁗ = D⁴S[a′⁴] + 6 D³S[a′, a′, a″] + 3 D²S[a″, a″] +
/// 4 D²S[a′, a‴] + DS[a⁗], in u and in v; the part in x carries the derivatives tested, y and z keep the patch
/// regular.
fn chain_rule_cases() -> Vec<(&'static str, Surface, [Vec<f64>; 2], Exact)> {
    vec![
        (
            "DS[a⁗] along u: S = (2u, 3v, 0), u quartic",
            patch(1, 1, |i, j| Vec3::new(2.0 * i as f64, 3.0 * j as f64, 0.0)),
            [vec![0.1, 0.1, 0.1, 0.1, 0.1], vec![0.5]],
            |u, _| 2.0 * fourth_at_one(u),
        ),
        (
            "DS[a⁗] along v: S = (2u, 3v, 0), v quartic",
            patch(1, 1, |i, j| Vec3::new(2.0 * i as f64, 3.0 * j as f64, 0.0)),
            [vec![0.5], vec![0.1, 0.1, 0.1, 0.1, 0.1]],
            |_, v| 3.0 * fourth_at_one(v),
        ),
        (
            "D⁴S[a′⁴] along u: S = (u⁴, v, u), u linear",
            patch(4, 1, |i, j| {
                Vec3::new(if i == 4 { 1.0 } else { 0.0 }, j as f64, i as f64 / 4.0)
            }),
            [vec![0.1, 0.8], vec![0.5]],
            |u, _| fourth_at_one(&product(&product(u, u), &product(u, u))),
        ),
        (
            "D⁴S[a′⁴] along v: S = (v⁴, u, v), v linear",
            patch(1, 4, |i, j| {
                Vec3::new(if j == 4 { 1.0 } else { 0.0 }, i as f64, j as f64 / 4.0)
            }),
            [vec![0.5], vec![0.1, 0.8]],
            |_, v| fourth_at_one(&product(&product(v, v), &product(v, v))),
        ),
        (
            "6 D³S[a′, a′, a″] + 3 D²S[a″, a″] + 4 D²S[a′, a‴] along u: S = (u³, v, u), u cubic",
            patch(3, 1, |i, j| {
                Vec3::new(if i == 3 { 1.0 } else { 0.0 }, j as f64, i as f64 / 3.0)
            }),
            [vec![0.1, 0.2, 0.15, 0.1], vec![0.5]],
            |u, _| fourth_at_one(&product(&product(u, u), u)),
        ),
        (
            "the same along v: S = (v³, u, v), v cubic",
            patch(1, 3, |i, j| {
                Vec3::new(if j == 3 { 1.0 } else { 0.0 }, i as f64, j as f64 / 3.0)
            }),
            [vec![0.5], vec![0.1, 0.2, 0.15, 0.1]],
            |_, v| fourth_at_one(&product(&product(v, v), v)),
        ),
        (
            "3 D²S[a″, a″] + 4 D²S[a′, a‴] through S_uv: S = (uv, u, v), u and v cubic",
            patch(1, 1, |i, j| Vec3::new((i * j) as f64, i as f64, j as f64)),
            [vec![0.1, 0.2, 0.15, 0.1], vec![0.2, 0.1, 0.2, 0.1]],
            |u, v| fourth_at_one(&product(u, v)),
        ),
    ]
}

/// The chain rule of the fourth order meets |(S ∘ a)⁗| exactly where every factor of every term it bounds is constant
/// over the piece or largest at its end, all with one sign: polynomial patches whose only derivatives of an order are
/// constant, and polynomial curves in the parameter plane with positive coefficients. Each case addresses its terms
/// of (S ∘ a)⁗ = D⁴S[a′⁴] + 6 D³S[a′, a′, a″] + 3 D²S[a″, a″] + 4 D²S[a′, a‴] + DS[a⁗], in u and in v, so that a
/// wrong coefficient or a swapped index of a partial derivative changes M_S away from the exact value, which comes
/// from the composition of the polynomials, not from the rule. The bounds of the lower orders from the ends are exact
/// here too: their derivatives are constant or linear and rise from the start of the piece.
#[test]
fn the_chain_rule_meets_the_fourth_derivative_of_polynomials_exactly() {
    // (u, v) and the coordinates of S: the part in x carries the derivatives tested, y and z keep the patch regular.
    let cases = chain_rule_cases();
    for (name, s, [u, v], exact) in &cases {
        let piece = polynomial_piece(s, u, v);
        let m = remainder(&piece, s).1.surface_fourth.value();
        let expected = exact(u, v);
        assert!(expected > 0.0, "{name}");
        assert!(
            (m - expected).abs() <= 1e-12 * expected,
            "{name}: M_S = {m} against the exact |(S ∘ a)⁗| = {expected}"
        );
    }
}

/// The types whose surface over a piece is one polynomial or rational patch ([`SurfaceEval::exact_piece`]), which the
/// exact way takes.
const EXACT_TYPES: [&str; 3] = ["plane", "bicubic NURBS", "rational NURBS"];

/// How far above the measured deviation, or the rounding of the measurement where the deviation lies below it
/// ([`MEASURABLE_ULPS`] units of the size of the point, about 10⁻¹² here), the exact way may lie: its own floor is the
/// counted rounding of the composition, 2 K u times the magnitudes of its terms with K about a hundred roundings for a
/// bicubic patch, some 10⁻¹¹; the convex hull of the coefficients adds little above it (in the median the bound is
/// 1.1 times the measured deviation). Measured at most 27 over the drawn pieces; 32 holds that.
const EXACT_SLACK: f64 = 32.0;

/// The exact way, a special case of the proof, against the general one, per type that has it, at every drawn piece:
/// it is taken, it is never above the general way at these pieces (on far shorter ones it may be, at its rounding,
/// [`the_exact_way_lies_above_the_general_one_only_at_its_rounding`]), it holds the measured deviation, and it lies within
/// [`EXACT_SLACK`] of it (or of the rounding where the deviation lies below that), so that a composition that
/// overstates the deviation fails as well as one that misses it.
#[test]
fn the_exact_way_holds_the_deviation_closely_and_never_lies_above_the_general_one() {
    for (name, s, range) in every_type() {
        let exact = EXACT_TYPES.contains(&name);
        for (k, m) in measure(&s, range).iter().enumerate() {
            assert_eq!(matches!(m.deviation.way, ProofWay::Exact), exact, "{name}, piece {k}");
            if !exact {
                continue;
            }
            let bound = m.deviation.bound.value();
            assert!(
                bound <= m.general,
                "{name}, piece {k}: {bound} above the general way {}",
                m.general
            );
            let slack = EVALUATION_ULPS * spacing(m.size);
            assert!(m.gap <= bound + slack, "{name}, piece {k}: {} beyond {bound}", m.gap);
            let floor = MEASURABLE_ULPS * spacing(m.size);
            let ratio = bound / m.gap.max(floor);
            assert!(ratio <= EXACT_SLACK, "{name}, piece {k}: {bound} for {}", m.gap);
        }
    }
}

/// How far the exact way may lie above the general one ([`ProofWay::Exact`]): where it does, at its floor, the counted
/// rounding of the composition over the whole patch, measured at most 8.6·10⁻¹² mm on the patches of the tests; a
/// ten-thousandth of [`FIT_ACCURACY`], 10⁻¹⁰ mm, holds that with room and lies four orders below the finest target,
/// so that the choice of the way decides no halving.
const EXACT_ABOVE_GENERAL: f64 = FIT_ACCURACY / 1e4;

/// The halvings of a piece of a step of tracing over which the exact way is compared with the general one down to
/// its floor: sixteen, a piece of 1/65 536 of a step, where the general way lies at the rounding of the evaluation.
const FLOOR_HALVINGS: usize = 16;

/// The exact way lies above the general one only at the level of its own rounding, below [`EXACT_ABOVE_GENERAL`]:
/// pieces of a step of tracing halved [`FLOOR_HALVINGS`] times on every type that has the exact way, until the
/// general way falls below the floor of the exact one. Where it does not, it never lies above.
#[test]
fn the_exact_way_lies_above_the_general_one_only_at_its_rounding() {
    for (name, s, range) in every_type().into_iter().filter(|(n, ..)| EXACT_TYPES.contains(n)) {
        let cell = smooth_cell(&s, range);
        let mut above = 0;
        for k in 0..PIECES / 8 {
            let mut track = drawn_track(&s, cell, PIECE_SEED, k);
            for halving in 0..=FLOOR_HALVINGS {
                let piece = piece_on(&s, &track);
                let exact = piece.deviation_on(&s).expect("a piece in a smooth cell");
                assert!(matches!(exact.way, ProofWay::Exact), "{name}, piece {k}");
                let (exact, general) = (exact.bound.value(), remainder(&piece, &s).0);
                if exact > general {
                    above += 1;
                    assert!(
                        exact <= EXACT_ABOVE_GENERAL,
                        "{name}, piece {k}, halving {halving}: {exact} above the general way {general}"
                    );
                }
                track = track.halved();
            }
        }
        println!("{name}: the exact way above the general one at {above} of the halved pieces");
    }
}

/// The ratio of the largest to the least weight of the rational test surface (a quarter of a circle, weights 1 and
/// 1/√2): the exact way divides the coefficients of W·E by the least coefficient of W, so an offset d of the curve,
/// whose coefficients in W·E are W·d, comes out at most this many times d.
const QUARTER_WEIGHT_RATIO: f64 = std::f64::consts::SQRT_2;

/// The exact way at a piece moved off the surface by a fixed offset: on a plane and on a polynomial NURBS patch the
/// bound is the offset, up to the deviation of the piece itself and the rounding, as the measurement is; on a
/// rational one at most the ratio of its weights more.
#[test]
fn the_exact_way_takes_an_offset_as_it_is() {
    for (name, s, range) in every_type().into_iter().filter(|(n, ..)| EXACT_TYPES.contains(n)) {
        let ratio = if name == "rational NURBS" {
            QUARTER_WEIGHT_RATIO
        } else {
            1.0
        };
        let piece = piece_on(&s, &drawn_track(&s, smooth_cell(&s, range), PIECE_SEED, 5));
        let base = piece.deviation_on(&s).expect("a piece in a smooth cell").bound.value();
        let moved = PieceOnSurface {
            space: piece.space.map(|p| p + OFFSET),
            ..piece
        };
        let bound = moved.deviation_on(&s).expect("a piece in a smooth cell").bound.value();
        let d = OFFSET.length();
        assert!(
            bound >= d && bound <= (d + base) * ratio + 1e-12,
            "{name}: {bound} for an offset of {d}"
        );
    }
}

/// Without enclosures the tight bounds of the higher derivatives are the cheap ones
/// ([`SurfaceEval::tight_higher_derivative_bounds`]): a sweep wrapped as a type without enclosures. With them the
/// tight bounds are never above the cheap ones, entry by entry, and where they narrow depends on the region: on the
/// twisted ring, whose angular velocity takes the derivatives of the spine centred, over a region of a tenth in both
/// directions the enclosures narrow those of ∂v³ S and ∂v⁴ S. (Today over the region of 0.4 × 0.3 the cheap bounds
/// lie below the lengths of the enclosures in every entry, which add the ranges of the columns of the frame
/// coordinate by coordinate, so that the tight ones equal them there; a state, not a contract.)
#[test]
fn the_tight_bounds_are_the_cheap_ones_without_enclosures_and_narrow_them_with_enclosures_over_a_small_region() {
    let s = Surface::Sweep(Arc::new(twisted_ring()));
    let without = Recording {
        surface: s.clone(),
        places: RefCell::new(Vec::new()),
        enclosed: Enclosed::Without,
    };
    let wide = Box2::new(Vec2::new(0.5, 0.3), Vec2::new(0.9, 0.6));
    let small = Box2::new(Vec2::new(0.5, 0.3), Vec2::new(0.6, 0.4));
    for region in [wide, small] {
        assert_eq!(without.derivative_enclosures(region), None);
        assert_eq!(
            without.tight_higher_derivative_bounds(region),
            s.higher_derivative_bounds(region)
        );
        check_tight_not_above_cheap(&s, region);
    }
    let tight = s.tight_higher_derivative_bounds(small).expect("bounds");
    let cheap = s.higher_derivative_bounds(small).expect("bounds");
    // ∂v³ S and ∂v⁴ S: the entries 0 of the third and the fourth order.
    assert!(
        tight.third[0].value() < cheap.third[0].value(),
        "{tight:?} against {cheap:?}"
    );
    assert!(
        tight.fourth[0].value() < cheap.fourth[0].value(),
        "{tight:?} against {cheap:?}"
    );
}

/// The surfaces whose partial derivatives are enclosed per coordinate, for the general way with signs: the sweep of
/// the tests, which encloses them itself, and the bicubic NURBS surface through the fixture [`patch_enclosures`],
/// without its exact pieces.
fn enclosed_types() -> Vec<(&'static str, Recording, Box2)> {
    every_type()
        .into_iter()
        .filter(|(name, ..)| *name == "sweep" || *name == "bicubic NURBS")
        .map(|(name, surface, range)| {
            let enclosed = if name == "bicubic NURBS" {
                Enclosed::FromPatches
            } else {
                Enclosed::AsWrapped
            };
            (
                name,
                Recording {
                    surface,
                    places: RefCell::new(Vec::new()),
                    enclosed,
                },
                range,
            )
        })
        .collect()
}

/// The signed enclosure of E⁗ holds it at every drawn piece of every type that encloses its partial derivatives: its
/// length reaches the measured sup |E⁗| less the tolerance of the measurement; it is taken where it lies below
/// M_S + M_C, and the bound holds the measured deviation.
#[test]
fn the_signed_enclosure_holds_the_fourth_derivative_of_the_deviation() {
    for (name, wrapped, range) in enclosed_types() {
        let s = &wrapped.surface;
        let cell = smooth_cell(s, range);
        let mut below = 0;
        for k in 0..PIECES {
            let piece = piece_on(s, &drawn_track(s, cell, PIECE_SEED, k));
            let d = piece.deviation_on(&wrapped).expect("a piece in a smooth cell");
            let ProofWay::Remainder(terms) = d.way else {
                panic!("{name}: the general way where the surface has enclosures");
            };
            let signed = terms.signed_fourth.expect("enclosures").value();
            let fourth = measured_fourth(s, &piece);
            assert!(
                signed >= fourth.deviation_least,
                "{name}, piece {k}: the signed enclosure {signed} below the measured |E⁗| {} (surely above {})",
                fourth.deviation,
                fourth.deviation_least
            );
            if signed < terms.surface_fourth.value() + terms.curve_fourth.value() {
                below += 1;
            }
            // Never above the bound by the lengths alone, which the enclosure only narrows.
            let lengths =
                terms.ends + (terms.surface_fourth + terms.curve_fourth).over(pm_numerics::LowerBound::new(384.0));
            assert!(
                d.bound.value() <= lengths.value(),
                "{name}, piece {k}: {d:?} above {lengths:?}"
            );
            let (gap, size) = measured(s, &piece);
            assert!(
                gap <= d.bound.value() + EVALUATION_ULPS * spacing(size),
                "{name}, piece {k}"
            );
        }
        assert!(
            below > 0,
            "{name}: the signed enclosure is never below the sum of the bounds"
        );
    }
}

/// With signs the chain rule meets (S ∘ a)⁗ of polynomial patches and curves exactly where every factor of every term
/// is constant over the piece or largest at its end, all with one sign, as the bounds do: the cases of
/// [`the_chain_rule_meets_the_fourth_derivative_of_polynomials_exactly`] through enclosures of the patches, with a
/// curve in space that stands still (C⁗ = 0), so that the length of the enclosure of E⁗ is the largest |(S ∘ a)⁗|,
/// at s = 1. A wrong coefficient, a swapped index or a sign of the signed rule changes it.
#[test]
fn the_signed_chain_rule_meets_the_fourth_derivative_of_polynomials_exactly() {
    for (name, s, [u, v], exact) in chain_rule_cases() {
        let wrapped = Recording {
            surface: s.clone(),
            places: RefCell::new(Vec::new()),
            enclosed: Enclosed::FromPatches,
        };
        let mut piece = polynomial_piece(&s, &u, &v);
        piece.space = [piece.space[0]; PIECE_POINTS];
        let terms = remainder(&piece, &wrapped).1;
        let signed = terms.signed_fourth.expect("enclosures of a patch").value();
        let expected = exact(&u, &v);
        assert!(
            (signed - expected).abs() <= 1e-9 * expected,
            "{name}: the signed enclosure gives {signed} against the exact |(S ∘ a)⁗| = {expected}"
        );
    }
}

/// Where (S ∘ a)⁗ is constant over the piece (the cases of the first and the fourth term of the chain rule: a linear
/// map along a quartic, a quartic map along a line), a curve in space whose fourth derivative is that constant (C =
/// C₀ + K s⁴ / 24 along its direction) cancels it: the signed enclosure of E⁗ is 0 up to the rounding of the
/// enclosures, where the bounds of the lengths add to 2 |K|. A rule that adds C⁗ instead of subtracting it fails here.
#[test]
fn the_signed_enclosure_cancels_what_cancels() {
    // The direction of the constant (S ∘ a)⁗ of the first four cases, all with positive coefficients: S_u u⁗ along x,
    // S_v v⁗ along y, ∂u⁴S u′⁴ and ∂v⁴S v′⁴ along x.
    let directions = [Vec3::X, Vec3::Y, Vec3::X, Vec3::X];
    for ((name, s, [u, v], exact), direction) in chain_rule_cases().into_iter().zip(directions) {
        let wrapped = Recording {
            surface: s.clone(),
            places: RefCell::new(Vec::new()),
            enclosed: Enclosed::FromPatches,
        };
        let mut piece = polynomial_piece(&s, &u, &v);
        let k = exact(&u, &v);
        let mut power = [Vec3::ZERO; PIECE_POINTS];
        power[0] = piece.space[0];
        power[4] = direction * (k / 24.0);
        pm_numerics::power_to_bernstein(&power, &mut piece.space);
        let terms = remainder(&piece, &wrapped).1;
        let signed = terms.signed_fourth.expect("enclosures of a patch").value();
        assert!(
            signed <= 1e-9 * k,
            "{name}: the signed enclosure {signed} where C⁗ cancels (S ∘ a)⁗ = {k}"
        );
        assert!(
            terms.surface_fourth.value() + terms.curve_fourth.value() >= 2.0 * k * (1.0 - 1e-9),
            "{name}"
        );
    }
}

/// N3 (a): per type the bound M_S of |(S ∘ a)⁗| against its measured size, median and largest over the drawn pieces,
/// within [`QUALITY_TARGET`] or, where a type lies above, the limit held for it ([`QUALITY_ABOVE_TARGET`]). Printed
/// with `--nocapture`, as the prediction of the cost of the proof and the report of its quality: the halvings of the
/// pieces of a step of tracing ([`STEP_TURN`]), one in each drawn place and direction, until every part is
/// proven within [`FIT_ACCURACY`] and within the linear resolution, median and largest; the ratio of
/// the bound to the measured deviation over the pieces whose deviation lies above the rounding ([`MEASURABLE_ULPS`]),
/// median and largest; and the factors of that ratio, each as the median: M_C against the measured |C⁗|, the sum of
/// the measured |(S ∘ a)⁗| and |C⁗| against the measured |E⁗| (the cancellation no norm bound sees), and the
/// remainder of the measured |E⁗| against the measured deviation.
#[test]
fn quality() {
    println!(
        "{:<22} {:>8} {:>8} | {:>10} {:>10} {:>10} {:>10} {:>10} {:>10} | {:>4} {:>9} {:>9} {:>9} | {:>6} {:>8} {:>6}",
        "type",
        "M_S med",
        "M_S max",
        "fit",
        "fit'",
        "fit*",
        "lin",
        "lin'",
        "lin*",
        "meas",
        "ratio med",
        "ratio max",
        "ratio' md",
        "M_C",
        "sum/E4",
        "E4/d"
    );
    for (name, s, range) in every_type() {
        let ms = measure(&s, range);
        let (surface_median, surface_largest) = median_and_largest(
            ms.iter()
                .map(|m| m.terms.surface_fourth.value() / m.surface_fourth)
                .collect(),
        )
        .expect("pieces");
        // The halvings of the pieces of a step of tracing, one per drawn place and direction.
        let cell = smooth_cell(&s, range);
        let steps: Vec<Track> = (0..PIECES)
            .map(|k| track_turning(&s, cell, PIECE_SEED, k, STEP_TURN))
            .collect();
        let halvings = |target: f64, way: Way| {
            let counts: Vec<f64> = steps
                .iter()
                .map(|&track| halvings_to(&s, track, (0.0, 1.0), target, way, 0) as f64)
                .collect();
            // The pieces per step after the halvings, 2ʰ, on average: what the budget of the nodes of a branch counts.
            let pieces = counts.iter().map(|&h| pm_numerics::pow(2.0, h)).sum::<f64>() / counts.len() as f64;
            let (median, largest) = median_and_largest(counts).expect("pieces");
            format!("{median:.0}/{largest:.0} {pieces:.2}")
        };
        let measurable: Vec<Measurement> = ms
            .iter()
            .copied()
            .filter(|m| m.gap > MEASURABLE_ULPS * spacing(m.size))
            .collect();
        let of = |f: &dyn Fn(&Measurement) -> f64| {
            median_and_largest(measurable.iter().map(f).collect()).map_or(f64::NAN, |(median, _)| median)
        };
        let (ratio_median, ratio_largest) =
            median_and_largest(measurable.iter().map(|m| m.general / m.gap).collect()).unwrap_or((f64::NAN, f64::NAN));
        let chosen_median = of(&|m| m.deviation.bound.value() / m.gap);
        println!(
            "{name:<22} {surface_median:>8.2} {surface_largest:>8.2} | {:>10} {:>10} {:>10} {:>10} {:>10} {:>10} | {:>4} \
             {ratio_median:>9.2e} {ratio_largest:>9.2e} {chosen_median:>9.2e} | {:>6.3} {:>8.1} {:>6.1}",
            halvings(FIT_ACCURACY, Way::General),
            halvings(FIT_ACCURACY, Way::Chosen),
            halvings(FIT_ACCURACY, Way::Ideal),
            halvings(LINEAR_RESOLUTION, Way::General),
            halvings(LINEAR_RESOLUTION, Way::Chosen),
            halvings(LINEAR_RESOLUTION, Way::Ideal),
            measurable.len(),
            of(&|m| m.terms.curve_fourth.value() / m.curve_fourth),
            of(&|m| (m.surface_fourth + m.curve_fourth) / m.deviation_fourth),
            of(&|m| m.deviation_fourth / 384.0 / m.gap),
        );
        let (held_median, held_largest) = QUALITY_ABOVE_TARGET
            .iter()
            .find(|(n, ..)| *n == name)
            .map_or(QUALITY_TARGET, |&(_, median, largest)| (median, largest));
        assert!(
            surface_median <= held_median && surface_largest <= held_largest,
            "{name}: the bound of (S ∘ a)⁗ is {surface_median} times the measured in the median, {surface_largest} at \
             most, beyond the limits {held_median}, {held_largest}"
        );
    }
}

/// Per type the bound of a piece of a step of tracing falls by about sixteen per halving of the piece ([`FALL`],
/// [`FALL_SIGNED`] where the surface has enclosures), over
/// [`FALL_HALVINGS`] halvings; the measured deviation, printed with `--nocapture`, falls by about 64 while it lies
/// above the rounding.
#[test]
fn the_bound_falls_with_the_fourth_power_of_the_length() {
    for (name, s, range) in every_type() {
        let mut track = track_turning(&s, smooth_cell(&s, range), PIECE_SEED, 0, STEP_TURN);
        let mut before: Option<(f64, f64)> = None;
        for halving in 0..=FALL_HALVINGS {
            let piece = piece_on(&s, &track);
            let (bound, terms) = remainder(&piece, &s);
            let (gap, _) = measured(&s, &piece);
            if let Some((bound_before, gap_before)) = before {
                let fall = bound_before / bound;
                let limits = if terms.signed_fourth.is_some() {
                    FALL_SIGNED
                } else {
                    FALL
                };
                println!(
                    "{name}, halving {halving}: bound {bound:.3e} falls by {fall:.2}, measured {gap:.3e} by {:.1}",
                    gap_before / gap
                );
                assert!(
                    limits.0 <= fall && fall <= limits.1,
                    "{name}: the bound falls by {fall} at halving {halving}"
                );
            }
            before = Some((bound, gap));
            track = track.halved();
        }
    }
}

/// The piece of the straight line from `from` to `to` in the parameter plane of `s`, built as [`piece_along`] builds
/// it.
fn straight(s: &impl SurfaceEval, from: Vec2, to: Vec2) -> PieceOnSurface {
    piece_along(s, |t| [from + (to - from) * t, to - from, Vec2::ZERO])
}

/// A sweep of a cubic profile with the knot u = 0.5, where it is C² and its third derivative jumps, about the circle
/// of radius 5: the profile in the normal plane of the circle at its start, as in [`twisted_ring`].
fn sweep_of_a_joint() -> Surface {
    let points = [(0.0, 0.0), (0.2, 0.4), (0.6, 0.5), (0.8, 0.1), (1.2, 0.2)]
        .map(|(x, z)| Vec3::new(5.0 + x, 0.0, z))
        .to_vec();
    let profile = NurbsCurve::new(crate::approximation_tests::clamped(3, &[0.5]), points, Vec::new()).expect("a cubic");
    Surface::Sweep(Arc::new(crate::SweepSurface::new(
        Curve::Nurbs(Arc::new(profile)),
        circle(0.0, 5.0),
        Vec3::Z,
        0.0,
        crate::Twist::Rate(0.0),
    )))
}

/// Across a joint where a third derivative may jump, the enclosures of the partial derivatives are empty and the proof
/// says `Joint`: the remainder of the fourth order needs a continuous third derivative, and a range of the fourth
/// from both sides of the joint would make it finite where it does not hold. Within one piece of the profile the
/// enclosures are there and narrow the bounds, the general case of which the joint is the exception.
#[test]
fn no_enclosure_and_no_proof_across_a_jump_of_the_third_derivative() {
    let s = sweep_of_a_joint();
    let across = Box2::from_points([Vec2::new(0.4, 0.3), Vec2::new(0.6, 0.5)]);
    let bounds = s.higher_derivative_bounds(across).expect("bounds of a sweep");
    assert!(
        !bounds.fourth.iter().all(|b| b.is_finite()),
        "the fourth order across the joint"
    );
    assert_eq!(s.derivative_enclosures(across), None);
    let piece = straight(&s, Vec2::new(0.4, 0.3), Vec2::new(0.6, 0.5));
    assert_eq!(piece.deviation_on(&s), Err(NoProof::Joint));
    for (from, to) in [(0.1, 0.4), (0.6, 0.9)] {
        let within = Box2::from_points([Vec2::new(from, 0.3), Vec2::new(to, 0.5)]);
        assert!(s.derivative_enclosures(within).is_some(), "within [{from}, {to}]");
        let piece = straight(&s, Vec2::new(from, 0.3), Vec2::new(to, 0.5));
        let ProofWay::Remainder(terms) = piece.deviation_on(&s).expect("a proof within a piece").way else {
            panic!("the general way on a sweep");
        };
        assert!(terms.signed_fourth.is_some(), "within [{from}, {to}]");
    }
}

/// The six Bézier points of a quintic in the parameter plane that starts and ends at u = 1.9, but bulges out to
/// u ≈ 2.01 in between, rising in v from 0 to 0.5: its box reaches beyond u = 2.
const BULGE: [(f64, f64); PIECE_POINTS] = [
    (1.9, 0.0),
    (1.95, 0.1),
    (2.05, 0.2),
    (2.05, 0.3),
    (1.95, 0.4),
    (1.9, 0.5),
];

#[test]
fn no_number_where_the_surface_gives_no_bound() {
    // Across the knot u = 0.5 of a bicubic NURBS surface and across the node v = 1 of a loft a third derivative may
    // jump: the fourth ones are not bounded.
    let w = Surface::Nurbs(Arc::new(wave()));
    let across = straight(&w, Vec2::new(0.4, 0.3), Vec2::new(0.6, 0.7));
    assert_eq!(across.deviation_on(&w), Err(NoProof::Joint));
    let l = Surface::Loft(Arc::new(loft()));
    let across = straight(&l, Vec2::new(0.3, 0.8), Vec2::new(0.4, 1.2));
    assert_eq!(across.deviation_on(&l), Err(NoProof::Joint));
    // Within one knot interval on either side: a proof, the general case of which the knot is the exception.
    assert!(
        straight(&w, Vec2::new(0.1, 0.3), Vec2::new(0.4, 0.7))
            .deviation_on(&w)
            .is_ok()
    );
    assert!(
        straight(&w, Vec2::new(0.6, 0.3), Vec2::new(0.9, 0.7))
            .deviation_on(&w)
            .is_ok()
    );
    // A sweep along a cubic across the join of its pieces has no bounds of its higher derivatives there.
    let spine = Curve::Nurbs(Arc::new(cubic_profile()));
    let frame = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Z, Vec3::X).expect("a frame");
    let profile = Curve::Circle(crate::Circle::new(
        Frame::new(Vec3::ZERO, Vec3::new(1.0, 2.0, 0.0), Vec3::Z).expect("a frame"),
        0.2,
    ));
    let sweep = Surface::Sweep(Arc::new(crate::SweepSurface::new(
        profile,
        spine,
        Vec3::Z,
        0.0,
        crate::Twist::Rate(0.0),
    )));
    let across = straight(&sweep, Vec2::new(0.2, 0.4), Vec2::new(0.4, 0.6));
    assert_eq!(across.deviation_on(&sweep), Err(NoProof::NoBound));
    // A piece whose ends lie on a blend surface but whose Bézier points reach beyond the end of its data, u = 2.
    let b = Surface::Blend(Arc::new(rim_round()));
    let plane = BULGE.map(|(u, v)| Vec2::new(u, v));
    let ends = [plane[0], plane[PIECE_DEGREE]].map(|p| b.eval(p.x, p.y));
    let beyond = PieceOnSurface {
        space: std::array::from_fn(|i| ends[0] + (ends[1] - ends[0]) * (i as f64 / PIECE_DEGREE as f64)),
        plane,
    };
    assert_eq!(beyond.deviation_on(&b), Err(NoProof::BeyondDomain));
    // A piece across the apex of a cone at v = −2: beyond its domain before any bound is asked.
    let cone = Surface::Cone(Cone::new(frame, 1.0, FRAC_PI_6));
    let piece = PieceOnSurface {
        space: [Vec3::ZERO; PIECE_POINTS],
        plane: std::array::from_fn(|i| Vec2::new(0.5, -1.5 - i as f64 / 5.0)),
    };
    assert_eq!(piece.deviation_on(&cone), Err(NoProof::BeyondDomain));
    // A meridian of a sphere across its pole: beyond its domain as well.
    let sphere = Surface::Sphere(Sphere::new(frame, 2.0));
    let piece = PieceOnSurface {
        space: [Vec3::ZERO; PIECE_POINTS],
        plane: std::array::from_fn(|i| Vec2::new(0.5, 1.3 + i as f64 / 10.0)),
    };
    assert_eq!(piece.deviation_on(&sphere), Err(NoProof::BeyondDomain));
}

/// Up to the apex of a cone, the pole of a sphere and the pole of a lemon (a spindle torus) the map of the parameters
/// stays smooth and only the normal fails: a piece that ends there has its proof, and it holds; one across the pole
/// of the lemon has none. The cone has its apex at v = −2.
#[test]
fn a_piece_up_to_an_apex_or_a_pole_has_its_proof() {
    let frame = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::new(0.2, 0.1, 1.0), Vec3::X).expect("a frame");
    let cone = Surface::Cone(Cone::new(frame, 1.0, FRAC_PI_6));
    let sphere = Surface::Sphere(Sphere::new(frame, 2.0));
    let lemon = Torus::new(frame, 1.0, 2.0);
    let pole = lemon.spindle_end();
    let lemon = Surface::Torus(lemon);
    let apex = cone.domain(region(0.0, 1.0, -10.0, 0.0)).range.min.y;
    let across = PieceOnSurface {
        space: [Vec3::ZERO; PIECE_POINTS],
        plane: std::array::from_fn(|i| Vec2::new(0.5, pole - 0.3 + i as f64 / 10.0)),
    };
    assert_eq!(across.deviation_on(&lemon), Err(NoProof::BeyondDomain));
    for (s, from, to) in [
        (&cone, Vec2::new(0.3, -1.5), Vec2::new(0.6, apex)),
        (&sphere, Vec2::new(0.3, 1.2), Vec2::new(0.9, FRAC_PI_2)),
        (&sphere, Vec2::new(4.0, -1.0), Vec2::new(4.2, -FRAC_PI_2)),
        (&lemon, Vec2::new(0.3, pole - 0.3), Vec2::new(0.6, pole)),
        (&lemon, Vec2::new(5.0, 0.2 - pole), Vec2::new(5.4, -pole)),
    ] {
        let piece = piece_along(s, |t| {
            let bend = Vec2::new(0.1, 0.0);
            [
                from + (to - from) * t + bend * (t * (1.0 - t)),
                to - from + bend * (1.0 - 2.0 * t),
                bend * -2.0,
            ]
        });
        let d = piece.deviation_on(s).expect("a proof up to the apex or the pole");
        let (gap, size) = measured(s, &piece);
        assert!(
            gap <= d.bound.value() + EVALUATION_ULPS * spacing(size),
            "{s}: {gap} beyond {d:?}"
        );
    }
}

/// The offset by which [`the_ends_carry_a_deviation_into_the_bound`] moves the curve in space off the surface, in mm.
const OFFSET: Vec3 = Vec3::new(3e-4, -2e-4, 1e-4);

#[test]
fn the_ends_carry_a_deviation_into_the_bound() {
    let (_, s, range) = every_type().pop().expect("the torus");
    let piece = piece_on(&s, &drawn_track(&s, smooth_cell(&s, range), PIECE_SEED, 3));
    let (base_bound, base) = remainder(&piece, &s);
    let d = OFFSET.length();
    // The whole curve moved: E(0) and E(1) are the offset, the slopes stay; ρ is the offset, up to the rounding of the
    // moved points and the ρ of the piece itself, and the inside of the bound stays what it was.
    let moved = PieceOnSurface {
        space: piece.space.map(|p| p + OFFSET),
        ..piece
    };
    let (rigid_bound, rigid) = remainder(&moved, &s);
    let slack = 64.0 * spacing(piece.space[0].length());
    assert!(
        rigid.ends.value() >= d && rigid.ends.value() <= d + base.ends.value() + slack,
        "{rigid:?} for an offset of {d}"
    );
    assert_eq!(rigid.surface_fourth, base.surface_fourth);
    let curve_change = (rigid.curve_fourth.value() - base.curve_fourth.value()).abs();
    assert!(curve_change <= 1e-9 * base.curve_fourth.value() + slack);
    let (gap, size) = measured(&s, &moved);
    assert!(gap >= d - base_bound && gap <= rigid_bound + EVALUATION_ULPS * spacing(size));
    // Only the first point moved: E(0) is the offset and E′(0) five times it, ρ = |d| (1 + 4/27 · 5); the curve bends
    // there, and the fourth derivative of C grows by 120 times the offset of its first point.
    let mut start = piece;
    start.space[0] = start.space[0] + OFFSET;
    let (bent_bound, bent) = remainder(&start, &s);
    let expected = d * (1.0 + 4.0 / 27.0 * 5.0);
    assert!(
        (bent.ends.value() - expected).abs() <= base.ends.value() + slack,
        "{bent:?}, expected the ends {expected}"
    );
    assert!(bent.curve_fourth.value() >= 120.0 * d - base.curve_fourth.value());
    let (gap, size) = measured(&s, &start);
    assert!(gap >= d - base_bound && gap <= bent_bound + EVALUATION_ULPS * spacing(size));
}

/// The pieces per type at the edge of the model space ([`the_bound_holds_at_the_edge_of_the_model_space`]).
const EDGE_PIECES: u64 = 16;

/// N8: every type moved to the edge of the model space ([`EDGE`]): the bound of each piece holds at a thousand places,
/// up to the rounding of the measurement, which grows with the coordinates. Where the deviation is the rounding of the
/// data (most pieces of a step of tracing there), the bound carries that rounding through the ends and the fourth
/// hodograph of the Bézier points in space; printed with `--nocapture`.
#[test]
fn the_bound_holds_at_the_edge_of_the_model_space() {
    let moved = Transform::from_translation(Vec3::new(EDGE, EDGE, EDGE));
    for (name, s, range) in every_type() {
        let far = s.transformed(&moved);
        let cell = smooth_cell(&s, range);
        let (mut largest_near, mut largest_far) = (0.0_f64, 0.0_f64);
        for k in 0..EDGE_PIECES {
            let track = drawn_track(&s, cell, PIECE_SEED, k);
            let near = piece_on(&s, &track).deviation_on(&s).expect("a piece in a smooth cell");
            let piece = piece_on(&far, &track);
            let d = piece.deviation_on(&far).expect("a piece in a smooth cell");
            let (gap, size) = measured(&far, &piece);
            assert!(
                gap <= d.bound.value() + EVALUATION_ULPS * spacing(size),
                "{name}, piece {k} at the edge: measured {gap} beyond the bound {d:?}"
            );
            largest_near = largest_near.max(near.bound.value());
            largest_far = largest_far.max(d.bound.value());
        }
        println!("{name}: largest bound {largest_near:.3e} at the origin, {largest_far:.3e} at the edge");
    }
}

/// The rounding margin of the enclosures of [`patch_enclosures`], relative to the largest control point: the cut of
/// the patch to the region and the differences of its points round each a few times; 2⁻⁴⁰ holds that with room for
/// the patches of the tests (control points up to about 10, differences of order 4).
const PATCH_ENCLOSURE_MARGIN: f64 = 1.0 / (1u64 << 40) as f64;

/// Enclosures per coordinate of the partial derivatives ∂uⁱ ∂vʲ S of a NURBS surface without weights over `region`,
/// from its patch cut to the region: the hulls of the coefficients of the derivative patches, d!/(d − i)! / wⁱ times
/// the differences of the control points of the order i along u (and j along v), on ranges, widened by
/// [`PATCH_ENCLOSURE_MARGIN`]. A fixture of the tests, for the general way with signs on a polynomial; empty where
/// the surface has no such patch over `region`.
fn patch_enclosures(s: &Surface, region: Box2) -> Option<crate::DerivativeEnclosures> {
    let Surface::Nurbs(nurbs) = s else {
        return None;
    };
    let patch = nurbs.exact_patch(region)?;
    if patch.is_rational() {
        return None;
    }
    let (p, q) = patch.degrees();
    let r = patch.region();
    let (wu, wv) = (r.max.x - r.min.x, r.max.y - r.min.y);
    let largest = (0..=p)
        .flat_map(|i| (0..=q).map(move |j| (i, j)))
        .fold(0.0_f64, |l, (i, j)| l.max(patch.point(i, j).length()));
    let margin = PATCH_ENCLOSURE_MARGIN * largest.max(1.0);
    Some(crate::DerivativeEnclosures::from_fn(|du, dv| {
        if du > p || dv > q {
            return [Range::point(0.0); 3];
        }
        // The differences of the order (du, dv) of the control points on ranges.
        let mut net: Vec<Vec<[Range; 3]>> = (0..=p)
            .map(|i| (0..=q).map(|j| Range::coordinates_of(patch.point(i, j))).collect())
            .collect();
        for _ in 0..du {
            net = (0..net.len() - 1)
                .map(|i| {
                    (0..net[i].len())
                        .map(|j| std::array::from_fn(|c| net[i + 1][j][c].minus(net[i][j][c])))
                        .collect()
                })
                .collect();
        }
        for _ in 0..dv {
            net = net
                .iter()
                .map(|row| {
                    (0..row.len() - 1)
                        .map(|j| std::array::from_fn(|c| row[j + 1][c].minus(row[j][c])))
                        .collect()
                })
                .collect();
        }
        let falling = |d: usize, k: usize| (0..k).map(|m| (d - m) as f64).product::<f64>();
        let scale = (0..du).fold(Range::point(falling(p, du) * falling(q, dv)), |f, _| {
            f.over(Range::point(wu))
        });
        let scale = (0..dv).fold(scale, |f, _| f.over(Range::point(wv)));
        // The rounding of the cut points, carried through the differences (2^(du + dv) of them) and the scale.
        let margin = margin * (1u64 << (du + dv)) as f64 * scale.largest_magnitude();
        std::array::from_fn(|c| {
            let hull = net
                .iter()
                .flatten()
                .map(|x| x[c].times(scale))
                .reduce(Range::union)
                .expect("a net has points");
            Range::new(hull.lo() - margin, hull.hi() + margin)
        })
    }))
}

/// Which enclosures of the partial derivatives a [`Recording`] gives.
#[derive(Clone, Copy, PartialEq)]
enum Enclosed {
    /// Those of the surface it wraps.
    AsWrapped,
    /// Those of the patches of a NURBS surface ([`patch_enclosures`]), and no exact pieces, so that the general way
    /// with signs is taken on a polynomial.
    FromPatches,
    /// None: a type without enclosures, whatever the surface wrapped has.
    Without,
}

/// A surface that records where it is evaluated, and answers every question as the surface it wraps, but for its
/// enclosures ([`Enclosed`]).
struct Recording {
    surface: Surface,
    places: RefCell<Vec<Vec2>>,
    enclosed: Enclosed,
}

impl Recording {
    fn record(&self, u: f64, v: f64) {
        self.places.borrow_mut().push(Vec2::new(u, v));
    }
}

impl SurfaceEval for Recording {
    fn eval(&self, u: f64, v: f64) -> Vec3 {
        self.record(u, v);
        self.surface.eval(u, v)
    }

    fn derivatives(&self, u: f64, v: f64, order: usize) -> SurfaceDerivatives {
        self.record(u, v);
        self.surface.derivatives(u, v, order)
    }

    fn normal(&self, u: f64, v: f64) -> Vec3 {
        self.record(u, v);
        self.surface.normal(u, v)
    }

    fn area_density(&self, u: f64, v: f64) -> f64 {
        self.record(u, v);
        self.surface.area_density(u, v)
    }

    fn derivatives_and_area_density(&self, u: f64, v: f64) -> (SurfaceDerivatives, f64) {
        self.record(u, v);
        self.surface.derivatives_and_area_density(u, v)
    }

    fn is_same_place(&self, a: Vec2, b: Vec2, reach: f64) -> bool {
        self.record(a.x, a.y);
        self.surface.is_same_place(a, b, reach)
    }

    fn periods(&self) -> (Option<f64>, Option<f64>) {
        self.surface.periods()
    }

    fn domain(&self, within: Box2) -> Domain {
        self.surface.domain(within)
    }

    fn bounding_box(&self, region: Box2) -> Box3 {
        self.surface.bounding_box(region)
    }

    fn normal_cone(&self, region: Box2) -> NormalCone {
        self.surface.normal_cone(region)
    }

    fn spans(&self, region: Box2) -> (Vec<f64>, Vec<f64>) {
        self.surface.spans(region)
    }

    fn derivative_bounds(&self, region: Box2) -> Option<Vec2> {
        self.surface.derivative_bounds(region)
    }

    fn parameter_line(&self, axis: ParameterAxis, at: f64) -> Option<Curve> {
        self.surface.parameter_line(axis, at)
    }

    fn singularities(&self, region: Box2) -> Vec<Singularity> {
        self.surface.singularities(region)
    }

    fn poles(&self) -> Vec<Singularity> {
        self.surface.poles()
    }

    fn span_widths(&self, u: f64, v: f64) -> Vec2 {
        self.surface.span_widths(u, v)
    }

    fn higher_derivative_bounds(&self, region: Box2) -> Option<crate::HigherDerivativeBounds> {
        self.surface.higher_derivative_bounds(region)
    }

    fn exact_piece(&self, region: Box2) -> Option<(crate::Patch, pm_numerics::UpperBound)> {
        if self.enclosed == Enclosed::FromPatches {
            return None;
        }
        self.surface.exact_piece(region)
    }

    fn derivative_enclosures(&self, region: Box2) -> Option<crate::DerivativeEnclosures> {
        match self.enclosed {
            Enclosed::AsWrapped => self.surface.derivative_enclosures(region),
            Enclosed::FromPatches => patch_enclosures(&self.surface, region),
            Enclosed::Without => None,
        }
    }

    fn parameters_are_lengths(&self) -> [bool; 2] {
        self.surface.parameters_are_lengths()
    }

    fn similar(&self, t: &Transform) -> Option<Surface> {
        self.surface.similar(t)
    }
}

/// Whether two proofs of one piece are the same: the same outcome and way, every bound and term the same value
/// ([`same_value`]).
fn same_deviation(a: &Result<PieceDeviation, NoProof>, b: &Result<PieceDeviation, NoProof>) -> bool {
    let same = |x: pm_numerics::UpperBound, y: pm_numerics::UpperBound| same_value(x.value(), y.value());
    match (a, b) {
        (Ok(a), Ok(b)) => {
            same(a.bound, b.bound)
                && match (a.way, b.way) {
                    (ProofWay::Exact, ProofWay::Exact) => true,
                    (ProofWay::Remainder(x), ProofWay::Remainder(y)) => {
                        same(x.ends, y.ends)
                            && same(x.surface_fourth, y.surface_fourth)
                            && same(x.curve_fourth, y.curve_fourth)
                            && match (x.signed_fourth, y.signed_fourth) {
                                (Some(p), Some(q)) => same(p, q),
                                (None, None) => true,
                                _ => false,
                            }
                    }
                    _ => false,
                }
        }
        (Err(a), Err(b)) => a == b,
        _ => false,
    }
}

/// The surface is evaluated at the first and the last point of the curve in the parameter plane and nowhere else by
/// the general way, and not at all by the exact one, per type; the bound through the recording surface is the same
/// as without it ([`same_deviation`]).
#[test]
fn the_surface_is_evaluated_at_the_two_ends_only() {
    for (name, s, range) in every_type() {
        let piece = piece_on(&s, &drawn_track(&s, smooth_cell(&s, range), PIECE_SEED, 1));
        for general in [true, false] {
            let recording = Recording {
                surface: s.clone(),
                places: RefCell::new(Vec::new()),
                enclosed: Enclosed::AsWrapped,
            };
            let (through, direct) = if general {
                (piece.remainder_on(&recording), piece.remainder_on(&s))
            } else {
                (piece.deviation_on(&recording), piece.deviation_on(&s))
            };
            assert!(
                same_deviation(&through, &direct),
                "{name}: {through:?} against {direct:?}"
            );
            let expected = match direct.expect("a piece in a smooth cell").way {
                ProofWay::Remainder(_) => vec![piece.plane[0], piece.plane[PIECE_DEGREE]],
                ProofWay::Exact => Vec::new(),
            };
            assert_eq!(*recording.places.borrow(), expected, "{name}");
        }
    }
}

/// The runs over all pieces of a type that [`the_cost_of_a_proof_per_piece`] times: enough for a time of some
/// milliseconds per type.
const TIMING_RUNS: usize = 20;

/// The time of a proof per piece and type, against an evaluation of the surface up to the second order and a Taylor
/// patch over the box of the piece in the parameter plane, for the report of its cost; run in release with
/// `--nocapture` to see it. Nothing is asserted about the time, which depends on the machine.
#[test]
fn the_cost_of_a_proof_per_piece() {
    for (name, s, range) in every_type() {
        let cell = smooth_cell(&s, range);
        let pieces: Vec<PieceOnSurface> = (0..PIECES)
            .map(|k| piece_on(&s, &drawn_track(&s, cell, PIECE_SEED, k)))
            .collect();
        let timed = |f: &dyn Fn(&PieceOnSurface)| {
            let start = Instant::now();
            for _ in 0..TIMING_RUNS {
                for p in &pieces {
                    f(p);
                }
            }
            start.elapsed().as_secs_f64() * 1e6 / (TIMING_RUNS * pieces.len()) as f64
        };
        let proof = timed(&|p| {
            std::hint::black_box(p.deviation_on(&s).expect("a piece in a smooth cell"));
        });
        let general = timed(&|p| {
            std::hint::black_box(p.remainder_on(&s).expect("a piece in a smooth cell"));
        });
        let bounds = timed(&|p| {
            let region = s
                .region_about_line(Box2::from_points(p.plane))
                .expect("a piece in the domain");
            std::hint::black_box(s.higher_derivative_bounds(region));
        });
        let evaluation = timed(&|p| {
            std::hint::black_box(s.derivatives(p.plane[0].x, p.plane[0].y, 2));
        });
        let patch = timed(&|p| {
            std::hint::black_box(s.approximate(Box2::from_points(p.plane)));
        });
        println!(
            "{name:<22} proof {proof:>6.2} µs per piece, by the general way {general:>6.2} µs, of which the bounds of \
             the surface {bounds:>6.2} µs; an evaluation to the second order {evaluation:>6.2} µs, a Taylor patch over \
             the box {patch:>6.2} µs"
        );
    }
}

#[test]
fn a_piece_that_stands_still_in_the_parameter_plane_has_no_proof_as_a_point() {
    let s = Surface::Nurbs(Arc::new(wave()));
    let p = s.eval(0.2, 0.3);
    let piece = PieceOnSurface {
        space: [p; PIECE_POINTS],
        plane: [Vec2::new(0.2, 0.3); PIECE_POINTS],
    };
    assert_eq!(piece.deviation_on(&s), Err(NoProof::Point));
}

/// The step between the points in the parameter plane of a piece that moves within the parameter resolution only.
const WITHIN_THE_RESOLUTION: f64 = 1e-14;

#[test]
fn a_piece_that_moves_within_the_parameter_resolution_only_has_no_proof_as_a_point() {
    let s = Surface::Nurbs(Arc::new(wave()));
    let plane: [Vec2; PIECE_POINTS] = std::array::from_fn(|i| Vec2::new(0.2 + WITHIN_THE_RESOLUTION * i as f64, 0.3));
    let piece = PieceOnSurface {
        space: plane.map(|q| s.eval(q.x, q.y)),
        plane,
    };
    assert_eq!(piece.deviation_on(&s), Err(NoProof::Point));
}

#[test]
#[should_panic(expected = "are finite")]
fn a_piece_has_finite_points() {
    let s = Surface::Nurbs(Arc::new(wave()));
    let mut piece = straight(&s, Vec2::new(0.1, 0.2), Vec2::new(0.3, 0.4));
    piece.space[2].y = f64::NAN;
    let _ = piece.deviation_on(&s);
}

/// The rounding the extraction of a knot interval may add to the Bézier points of the data of a branch, as a multiple
/// of the spacing of the numbers at their size: de Boor's scheme over the five levels of a quintic, a few operations
/// per point and level.
const EXTRACTION_ULPS: f64 = 64.0;

/// How far the bound of a piece extracted from the data may lie from that of the piece they were built from,
/// relative. A choice, not derived: the points differ by their rounding, which moves ρ and the hodographs by about
/// as much, and the bound by the rounding of its own sums. Measured on the pieces of [`data_on_a_cylinder`]: at most
/// 3·10⁻¹³, so the share leaves more than three orders of magnitude for other pieces.
const EXTRACTED_BOUND_SHARE: f64 = 1e-9;

/// Two pieces of a curve on a cylinder, built as tracing builds them, as the data of a branch over [0, 2]: the curves
/// in space and in the parameter plane on one knot vector ([`NurbsCurve::from_c2_quintics`]), with the pieces.
fn data_on_a_cylinder() -> (Surface, NurbsCurve, NurbsCurve2, [PieceOnSurface; 2]) {
    let frame = Frame::new(Vec3::new(1.0, -2.0, 0.5), Vec3::new(0.0, 0.6, 0.8), Vec3::X).expect("a frame");
    let s = Surface::Cylinder(Cylinder::new(frame, 2.5));
    // A curve in the parameter plane over [0, 2]: its point, first and second derivative at t.
    let curve = |t: f64| {
        [
            Vec2::new(0.3 + 0.4 * t + 0.05 * t * t, -1.0 + 0.6 * t - 0.1 * t * t),
            Vec2::new(0.4 + 0.1 * t, 0.6 - 0.2 * t),
            Vec2::new(0.1, -0.2),
        ]
    };
    let pieces = [0.0, 1.0].map(|start| piece_along(&s, |t| curve(start + t)));
    let space = NurbsCurve::from_c2_quintics(&[0.0, 1.0, 2.0], &pieces.map(|p| p.space), None).expect("regular");
    let plane = NurbsCurve2::from_c2_quintics(&[0.0, 1.0, 2.0], &pieces.map(|p| p.plane), None)
        .expect("regular")
        .on_knots(space.knots());
    (s, space, plane, pieces)
}

#[test]
fn the_piece_of_a_knot_interval_of_the_data_is_the_piece_they_were_built_from() {
    let (_, space, plane, pieces) = data_on_a_cylinder();
    let intervals: Vec<_> = space.knots().intervals().collect();
    assert_eq!(intervals.len(), 2, "one interval per piece");
    for ((span, _, _), built) in intervals.into_iter().zip(pieces) {
        let piece = PieceOnSurface::of_span(&space, &plane, span).expect("the data of a branch");
        for (got, want) in piece.space.iter().zip(built.space) {
            let size = want.x.abs().max(want.y.abs()).max(want.z.abs());
            assert!(
                got.dist(want) <= EXTRACTION_ULPS * spacing(size),
                "{got:?} against {want:?}"
            );
        }
        for (got, want) in piece.plane.iter().zip(built.plane) {
            let size = want.x.abs().max(want.y.abs());
            assert!(
                (*got - want).length() <= EXTRACTION_ULPS * spacing(size),
                "{got:?} against {want:?}"
            );
        }
    }
}

#[test]
fn the_proof_of_a_knot_interval_of_the_data_is_that_of_the_piece_it_holds() {
    let (s, space, plane, pieces) = data_on_a_cylinder();
    for ((span, _, _), built) in space.knots().intervals().zip(pieces) {
        let extracted = PieceOnSurface::of_span(&space, &plane, span).expect("the data of a branch");
        let (from_data, from_piece) = (
            extracted.deviation_on(&s).expect("a cylinder has bounds").bound.value(),
            built.deviation_on(&s).expect("a cylinder has bounds").bound.value(),
        );
        assert!(
            (from_data - from_piece).abs() <= EXTRACTED_BOUND_SHARE * from_piece.max(FIT_ACCURACY),
            "{from_data:e} from the data against {from_piece:e} from the piece"
        );
        let (gap, _) = measured(&s, &extracted);
        assert!(gap <= from_data, "measured {gap:e} above the bound {from_data:e}");
    }
}

#[test]
fn curves_that_are_no_data_of_a_branch_have_no_piece_and_say_why() {
    let (_, space, plane, _) = data_on_a_cylinder();
    let (span, _, _) = space.knots().intervals().next().expect("an interval");
    assert!(
        PieceOnSurface::of_span(&space, &plane, span).is_ok(),
        "the data themselves"
    );
    // Another degree: a cubic over the same range.
    let cubic_knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 2.0, 2.0, 2.0, 2.0], false).expect("a cubic");
    let corners: Vec<Vec3> = (0..4).map(|k| Vec3::new(k as f64, 0.0, 0.0)).collect();
    let cubic = NurbsCurve::new(Arc::new(cubic_knots), corners, Vec::new()).expect("a cubic");
    let (cubic_span, _, _) = cubic.knots().intervals().next().expect("an interval");
    assert_eq!(
        PieceOnSurface::of_span(&cubic, &plane, cubic_span),
        Err(NotSpanData::Curve(NotC2Quintics::Degree(3)))
    );
    // Other knots: the curve in the parameter plane as one straight piece over [0, 2].
    let (a, b) = (plane.eval(0.0), plane.eval(2.0));
    let line: [Vec2; PIECE_POINTS] = std::array::from_fn(|k| a + (b - a) * (k as f64 / PIECE_DEGREE as f64));
    let single = NurbsCurve2::from_c2_quintics(&[0.0, 2.0], &[line], None).expect("regular");
    assert_eq!(
        PieceOnSurface::of_span(&space, &single, span),
        Err(NotSpanData::OtherKnots)
    );
    // Rational: the same points with weights, in space and in the parameter plane.
    let weights = vec![1.0; space.points().len()];
    let rational = NurbsCurve::new(space.knots().clone(), space.points().to_vec(), weights.clone()).expect("rational");
    assert_eq!(
        PieceOnSurface::of_span(&rational, &plane, span),
        Err(NotSpanData::Curve(NotC2Quintics::Rational))
    );
    let rational_plane = NurbsCurve2::new(plane.knots().clone(), plane.points().to_vec(), weights).expect("rational");
    assert_eq!(
        PieceOnSurface::of_span(&space, &rational_plane, span),
        Err(NotSpanData::PCurve(NotC2Quintics::Rational))
    );
}

#[test]
fn the_pieces_of_periodic_data_are_those_they_were_built_from() {
    // A loop once around the cylinder of the data at a constant height, in four pieces, periodic: the curve in the
    // parameter plane winds by a turn in u.
    let (s, _, _, _) = data_on_a_cylinder();
    let rate = TAU / 4.0;
    let around = |t: f64| [Vec2::new(0.2 + rate * t, 0.7), Vec2::new(rate, 0.0), Vec2::ZERO];
    let pieces: Vec<PieceOnSurface> = (0..4).map(|k| piece_along(&s, |t| around(k as f64 + t))).collect();
    let breaks = [0.0, 1.0, 2.0, 3.0, 4.0];
    let space_pieces: Vec<_> = pieces.iter().map(|p| p.space).collect();
    let plane_pieces: Vec<_> = pieces.iter().map(|p| p.plane).collect();
    let space = NurbsCurve::from_c2_quintics(&breaks, &space_pieces, Some(Vec3::ZERO)).expect("regular");
    let plane = NurbsCurve2::from_c2_quintics(&breaks, &plane_pieces, Some(Vec2::new(TAU, 0.0)))
        .expect("regular")
        .on_knots(space.knots());
    assert!(space.knots().is_periodic());
    for ((span, _, _), built) in space.knots().intervals().zip(&pieces) {
        let piece = PieceOnSurface::of_span(&space, &plane, span).expect("periodic data of a branch");
        let size = built
            .space
            .iter()
            .map(|p| p.x.abs().max(p.y.abs()).max(p.z.abs()))
            .fold(0.0, f64::max);
        for (got, want) in piece.space.iter().zip(built.space) {
            assert!(
                got.dist(want) <= EXTRACTION_ULPS * spacing(size),
                "{got:?} against {want:?}"
            );
        }
        for (got, want) in piece.plane.iter().zip(built.plane) {
            assert!(
                (*got - want).length() <= EXTRACTION_ULPS * spacing(TAU),
                "{got:?} against {want:?}"
            );
        }
    }
}

#[test]
#[should_panic(expected = "positive width")]
fn a_piece_of_a_knot_interval_without_width_is_a_bug() {
    let (_, space, plane, _) = data_on_a_cylinder();
    // The first knots of a clamped curve coincide: the span before the first interval has no width.
    let _ = PieceOnSurface::of_span(&space, &plane, 0);
}
