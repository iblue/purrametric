//! The band of profiles: the fill of a ring by the thin plate, the fairing of the earlier application's fill. Per place
//! round the ring the band is the profile from the point of chain a there to the point of chain b, the Hermite curve
//! that leaves each rim as the continuity asked for there says: along the chord toward the other rim's point where the
//! rim is held in position only (a band held so on both rims is ruled), in the tangent plane of the face beside and
//! away from it where the rim is held in tangency, and bent as that face is where it is held in curvature. The places
//! of the two chains correspond at their vertices as over the band of meowNURBS ([`Band`]: each chain by length, by its
//! anchors or the turn of least twist), and between them linearly in each piece's parameter, so that the profiles are
//! as smooth round the ring as the pieces and the faces beside are.
//!
//! The profile is a Bézier curve across the band: of degree 1 where both rims are held in position only all round, 3
//! where some piece is held in tangency, 5 where some piece is held in curvature (G3 is met as G2). Its control points
//! at every place round the ring are fitted by one periodic cubic spline of the kernel's fit, so the band is one NURBS
//! surface closed round the ring, cubic round it and of the profile's degree across, u round the ring over the band's
//! length and v across over its width.
//!
//! | At a place of a rim | The profile there leaves the rim |
//! |---|---|
//! | the piece is held in position only, or has no face beside | along the chord to the other rim's point, at its length |
//! | the piece is held in tangency | in the face's tangent plane, across the rim away from the face, turned along the rim toward the other rim's point by at most the angle whose tangent is [`LEAN_MAX`]; at the speed of the chord's share along that direction, at least [`SPEED_LEAST`] of the chord |
//! | the piece is held in curvature | as held in tangency, with the second derivative of the face's normal curvature along that direction (its tangential part zero) |
//!
//! | At a vertex of a rim | The profiles beside it |
//! |---|---|
//! | the same edge on both sides (a closed edge's own ends) | nothing changes |
//! | a joint: the rim runs on, its curvature jumps | stand square across the rim at the joint and turn along it from the middle of each piece on ([`rise`]) |
//! | a held piece meets a held one | both come to the mean of their derivatives at the vertex, over [`EASE_HELD`] of each piece |
//! | a piece held in position only meets a held one | it takes the held one's derivative at the vertex, over [`EASE_FREE`] of its piece |
//! | two pieces held in position only | nothing: both leave along their chords, which meet |
//!
//! So the derivatives across are continuous round each rim, and the band is one surface. A held piece is one asked for
//! G1 or more that has a face beside.

use std::cmp::Ordering;
use std::ops::{Add, Mul, Sub};
use std::sync::Arc;

use pm_geometry::{
    Continuity, CurveEval, FIT_TRUE_ACCURACY, FitPoint, JointKind, KnotVector, Nurbs, NurbsSurface, PCurveEval,
    SurfaceEval,
};
use pm_numerics::{
    Comparison, FIT_ACCURACY, InnerProductSpace, SolveError, Vec3, VectorSpace, agrees_to_order_within, atan2,
    clamp_exact, compare_exact, compare_parameters, larger_exact, same_parameter, smaller_exact, sqrt,
};

use super::band::Band;
use super::{FillEdge, MeowFailure, MeowFill, MeowSource, height_jet};

/// The tangent of the largest angle by which a profile leaving a held rim turns along it toward the other rim's
/// point: 45°. Profiles square to a rim that bends toward the band fan in and cross a little way in; turned along the
/// rim toward where they go they do not. The earlier band's value.
const LEAN_MAX: f64 = 1.0;

/// The least speed of a profile leaving a held rim, as a share of its chord: where the chord runs along the rim or
/// back over the face, the speed of its share along the profile's direction would be none. The earlier band's value.
const SPEED_LEAST: f64 = 0.25;

/// The share of a held piece over which its derivatives across come to the mean of theirs and those of a held piece
/// it meets at a vertex. The earlier band's value.
const EASE_HELD: f64 = 0.3;

/// The share of a piece held in position only over which its derivatives across come to those of a held piece it
/// meets at a vertex. The earlier band's value.
const EASE_FREE: f64 = 0.5;

/// The share of the band's width within which the fit meets the inner rows of the profiles: they are tangent and
/// curvature data of the faces beside, which turn the band's tangent plane at a rim by about the profile's degree times
/// their error over the speed (at least a quarter of the width), some 2 · 10⁻⁵ rad at this share, far within the
/// tangency a fill is accepted with. The rows on the rims are met within [`FIT_ACCURACY`]. The earlier band's value.
const INNER_SHARE: f64 = 1e-6;

/// Places per knot interval of the fitted band at which its distance from its rims is measured.
const DEVIATION_PLACES: usize = 4;

/// The control points of a profile at one place round the ring, as one point of the fit round it: N points in space,
/// 3N coordinates. The profile's degree is N − 1.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Rows<const N: usize>([Vec3; N]);

impl<const N: usize> Add for Rows<N> {
    type Output = Rows<N>;

    fn add(self, other: Rows<N>) -> Rows<N> {
        Rows(std::array::from_fn(|k| self.0[k] + other.0[k]))
    }
}

impl<const N: usize> Sub for Rows<N> {
    type Output = Rows<N>;

    fn sub(self, other: Rows<N>) -> Rows<N> {
        Rows(std::array::from_fn(|k| self.0[k] - other.0[k]))
    }
}

impl<const N: usize> Mul<f64> for Rows<N> {
    type Output = Rows<N>;

    fn mul(self, s: f64) -> Rows<N> {
        Rows(std::array::from_fn(|k| self.0[k] * s))
    }
}

impl<const N: usize> VectorSpace for Rows<N> {
    const ZERO: Rows<N> = Rows([Vec3::ZERO; N]);
}

impl<const N: usize> InnerProductSpace for Rows<N> {
    fn dot(self, other: Rows<N>) -> f64 {
        self.0.iter().zip(other.0).map(|(a, b)| a.dot(b)).sum()
    }

    /// The angle of the two as vectors of 3N coordinates, from the sine of Lagrange's identity |a|²|b|² − (a · b)²
    /// and the cosine a · b; 0 where one of them is zero.
    fn angle(self, other: Rows<N>) -> f64 {
        let (aa, bb, ab) = (self.dot(self), other.dot(other), self.dot(other));
        let wedge = larger_exact(
            aa * bb - ab * ab,
            0.0,
            "a square by Lagrange's identity, not negative but by rounding",
        );
        atan2(sqrt(wedge), ab)
    }
}

impl<const N: usize> FitPoint for Rows<N> {
    const COORDINATES: usize = 3 * N;

    fn coordinate(&self, i: usize) -> f64 {
        self.0[i / 3].component(i % 3)
    }

    fn from_coordinates(c: &[f64]) -> Rows<N> {
        Rows(std::array::from_fn(|k| Vec3::new(c[3 * k], c[3 * k + 1], c[3 * k + 2])))
    }
}

/// What a vertex of a rim asks of the profiles beside it (see the module).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Vertex {
    /// The same edge runs on through it: nothing.
    Through,
    /// The rim runs on and its curvature jumps.
    Joint,
    /// Any other meeting of two pieces: a corner, or two edges that run on into each other smoothly.
    Meeting,
}

/// One piece of a rim over its stretch round the ring: the piece's parameter linear in the place between the ends of
/// the stretch, so that the rim's point is as smooth in the place as the piece in its parameter, and only the vertices
/// lie where the band's correspondence puts them.
///
/// Invariant: `ends` holds (u, t) at the stretch's lower and upper end, u not falling. Established by [`Rim::new`].
struct Run {
    /// The piece, its index in the row of all pieces.
    piece: usize,
    /// The piece's place and parameter at the stretch's lower end and at its upper end.
    ends: [(f64, f64); 2],
    /// What the vertex at the stretch's lower end asks, and the one at its upper end.
    below: Vertex,
    above: Vertex,
}

impl Run {
    /// The lower end of the stretch round the ring.
    fn u0(&self) -> f64 {
        self.ends[0].0
    }

    /// The upper end of the stretch.
    fn u1(&self) -> f64 {
        self.ends[1].0
    }

    /// The piece's parameter at the place u of its stretch, linear between its ends, which it does not leave.
    fn t_at(&self, u: f64) -> f64 {
        let [(u0, t0), (u1, t1)] = self.ends;
        match compare_exact(u1, u0, "the ends of a stretch as laid: equal ones are a point") {
            Ordering::Greater => {
                t0 + (t1 - t0) * clamp_exact((u - u0) / (u1 - u0), 0.0, 1.0, "a share of a stretch as laid")
            }
            Ordering::Less | Ordering::Equal => t0,
        }
    }
}

/// A rim of the band: the runs of its pieces in the order of u, one turn from the first run's lower end.
///
/// Invariant: the runs are contiguous, each one's lower end the upper end of the one before it, and together cover one
/// length of the band. Established by [`Rim::new`].
struct Rim {
    runs: Vec<Run>,
    /// The length of the band round the ring.
    l: f64,
}

impl Rim {
    /// The rim of the pieces `pieces` of the row `chain` laid onto `band`.
    ///
    /// # Preconditions
    /// The pieces are those of one chain of the band, in the chain's order.
    fn new(src: &MeowSource, chain: &[FillEdge], band: &Band, pieces: std::ops::Range<usize>) -> Rim {
        let order: Vec<usize> = pieces.clone().collect();
        let n = order.len();
        let on_b = band.of_b(order[0]);
        // the vertex where each piece starts, in the chain's direction
        let starts: Vec<Vertex> = (0..n)
            .map(|k| vertex(src, &chain[order[(k + n - 1) % n]], &chain[order[k]]))
            .collect();
        let mut runs: Vec<Run> = (0..n)
            .map(|k| {
                let table = band.table(order[k]);
                let (start, end) = (table[0], table[table.len() - 1]);
                // (along chain b u falls: the stretch runs the other way round, its ends swapped)
                let (ends, below, above) = if on_b {
                    ([(end.1, end.0), (start.1, start.0)], starts[(k + 1) % n], starts[k])
                } else {
                    ([(start.1, start.0), (end.1, end.0)], starts[k], starts[(k + 1) % n])
                };
                Run {
                    piece: order[k],
                    ends,
                    below,
                    above,
                }
            })
            .collect();
        if on_b {
            runs.reverse();
        }
        Rim { runs, l: band.l }
    }

    /// The run that holds the place u, and u moved by whole lengths of the band into the turn the runs cover.
    fn run_at(&self, u: f64) -> (usize, f64) {
        let start = self.runs[0].u0();
        let u = start + (u - start).rem_euclid(self.l);
        let k = self
            .runs
            .partition_point(|r| {
                compare_exact(r.u0(), u, "the lower ends of the runs, which rise round the ring") != Ordering::Greater
            })
            .saturating_sub(1);
        (k, u)
    }

    /// The rim's point at the place u.
    fn point(&self, src: &MeowSource, chain: &[FillEdge], u: f64) -> Vec3 {
        let (k, u) = self.run_at(u);
        let run = &self.runs[k];
        src.curve(chain[run.piece].edge).eval(run.t_at(u))
    }

    /// The point where the profile at the place u leaves the rim, its derivative across and its second derivative
    /// there, toward the other rim at `other` (its point at a place): the derivatives of the piece there
    /// ([`leave`]), turned along the rim as far as the joints at the run's ends let them ([`rise`]), and brought to
    /// those of the held pieces it meets at its vertices (see the module).
    fn leave_at(
        &self,
        src: &MeowSource,
        chain: &[FillEdge],
        u: f64,
        other: &dyn Fn(f64) -> Vec3,
    ) -> (Vec3, Vec3, Vec3) {
        let (k, u) = self.run_at(u);
        let n = self.runs.len();
        let run = &self.runs[k];
        let (u0, u1) = (run.u0(), run.u1());
        let width = u1 - u0;
        let f = match compare_exact(width, 0.0, "the extent of a stretch as laid: none is a point") {
            Ordering::Greater => clamp_exact((u - u0) / width, 0.0, 1.0, "a share of a stretch as laid"),
            Ordering::Less | Ordering::Equal => 0.0,
        };
        let mut lean = 1.0;
        if run.below == Vertex::Joint {
            lean *= rise(f);
        }
        if run.above == Vertex::Joint {
            lean *= rise(1.0 - f);
        }
        let at = other(u);
        let fe = &chain[run.piece];
        let (p, mut d, mut a) = leave(src, fe, run.t_at(u), at, lean);
        let own = held(src, fe);
        for (vertex, neighbour, place, t_own, t_near) in [
            (run.below, &self.runs[(k + n - 1) % n], u0, run.t_at(u0), {
                let nb = &self.runs[(k + n - 1) % n];
                nb.t_at(nb.u1())
            }),
            (run.above, &self.runs[(k + 1) % n], u1, run.t_at(u1), {
                let nb = &self.runs[(k + 1) % n];
                nb.t_at(nb.u0())
            }),
        ] {
            let near = &chain[neighbour.piece];
            if vertex == Vertex::Through || !held(src, near) {
                continue;
            }
            let reach = width * if own { EASE_HELD } else { EASE_FREE };
            if compare_exact(
                reach,
                0.0,
                "the reach of an easing as laid: none on a stretch of no extent",
            ) != Ordering::Greater
            {
                continue;
            }
            let s = (u - place).abs() / reach;
            if compare_exact(
                s,
                1.0,
                "a share of the reach of an easing: from its end on it changes nothing",
            ) != Ordering::Less
            {
                continue;
            }
            let weight = 1.0 - smooth(s);
            let towards = other(place);
            let lean_there = if vertex == Vertex::Joint { 0.0 } else { 1.0 };
            let (_, d_own, a_own) = leave(src, fe, t_own, towards, lean_there);
            let (_, d_near, a_near) = leave(src, near, t_near, towards, lean_there);
            let (d_to, a_to) = if own {
                ((d_own + d_near) * 0.5, (a_own + a_near) * 0.5)
            } else {
                (d_near, a_near)
            };
            d = d + (d_to - d_own) * weight;
            a = a + (a_to - a_own) * weight;
        }
        (p, d, a)
    }

    /// The places of the rim's vertices round the ring, in [0, l).
    fn vertex_places(&self) -> impl Iterator<Item = f64> + '_ {
        self.runs.iter().map(move |r| r.u0().rem_euclid(self.l))
    }
}

/// Whether the piece is held beyond position: asked for G1 or more, with a face beside.
fn held(src: &MeowSource, fe: &FillEdge) -> bool {
    fe.continuity > Continuity::G0 && src.beside(fe.edge).is_some()
}

/// What the vertex where `after` starts and `before` ends asks of the profiles: [`Vertex::Through`] where both are the
/// same edge, [`Vertex::Joint`] where the chain runs on by the kernel's rule of tangent chains and the two pieces do
/// not agree to the second order over the longer one's chord within the tolerance of the vertex (the kernel's rule of
/// continuity), [`Vertex::Meeting`] otherwise.
fn vertex(src: &MeowSource, before: &FillEdge, after: &FillEdge) -> Vertex {
    if before.edge == after.edge {
        return Vertex::Through;
    }
    match src.joint(before, after) {
        JointKind::Corner | JointKind::Reversal => Vertex::Meeting,
        JointKind::Tangent => {
            let (b, a) = (src.chain_piece(before), src.chain_piece(after));
            let jump = (curvature(&b, b.end_parameter()) - curvature(&a, a.start_parameter())).length();
            let chord = |p: &pm_geometry::ChainPiece| p.start().dist(p.end());
            let lever = larger_exact(
                chord(&b),
                chord(&a),
                "the chords of two pieces, the longer of which is the lever; a tie changes nothing",
            );
            if agrees_to_order_within(2, jump, lever, after.joint_tolerance) {
                Vertex::Meeting
            } else {
                Vertex::Joint
            }
        }
    }
}

/// The curvature vector of a piece at its parameter t: the part of the second derivative square to the tangent over
/// the speed squared, the same whichever way the piece runs; zero where the curve stands still.
fn curvature(piece: &pm_geometry::ChainPiece, t: f64) -> Vec3 {
    let d = piece.curve.derivatives(t, 2);
    let (d1, d2) = (d.at(1), d.at(2));
    let speed2 = d1.dot(d1);
    match d1.normalized() {
        Some(tangent) => (d2 - tangent * d2.dot(tangent)) * (1.0 / speed2),
        None => Vec3::ZERO,
    }
}

/// The quintic smoothstep s³(10 − 15s + 6s²) on [0, 1]: from 0 to 1 with its first and second derivatives zero at both
/// ends, so that what it blends is C2 where the blend begins and ends.
fn smooth(s: f64) -> f64 {
    s * s * s * (10.0 - 15.0 * s + 6.0 * s * s)
}

/// The share of its turn along the rim a profile takes at the share f of a piece from a joint at its end: none at the
/// joint, all of it from the piece's middle on, [`smooth`] between. At a joint the normal of the faces beside turns at
/// another rate either side, and a profile turned along the rim there would turn with it at two rates and crease the
/// band from the joint inward.
fn rise(f: f64) -> f64 {
    smooth(clamp_exact(
        2.0 * f,
        0.0,
        1.0,
        "a share of a piece, twice: all of the turn from the middle on",
    ))
}

/// The point of the piece `fe` at its parameter t, the derivative across with which the profile toward `other` leaves
/// it there and its second derivative (see the module), the turn along the rim taken by the share `lean`.
fn leave(src: &MeowSource, fe: &FillEdge, t: f64, other: Vec3, lean: f64) -> (Vec3, Vec3, Vec3) {
    let p = src.curve(fe.edge).eval(t);
    let chord = other - p;
    if !held(src, fe) {
        return (p, chord, Vec3::ZERO);
    }
    let length = chord.length();
    let least = SPEED_LEAST * length;
    let reason = "a speed against its floor, a policy of the construction; a tie takes either";
    let away = -src.toward_face(fe.edge, t);
    let along = src.tangent(fe.edge, t).normalized().unwrap_or(Vec3::ZERO);
    let s = lean * chord.dot(along) / larger_exact(chord.dot(away), least, reason);
    let turn = s / sqrt(1.0 + (s / LEAN_MAX) * (s / LEAN_MAX));
    let direction = (away + along * turn).normalized().unwrap_or(away);
    let d = direction * larger_exact(chord.dot(direction), least, reason);
    if fe.continuity < Continuity::G2 {
        return (p, d, Vec3::ZERO);
    }
    let beside = src.beside(fe.edge).expect("a held piece has a face beside");
    let uv = beside.pcurve.eval(t);
    let normal = beside.normal(uv);
    let (bend, _) = height_jet(&beside.surface, uv, d, Vec3::ZERO, normal);
    (p, d, normal * bend)
}

/// The degree of the profiles of a band whose pieces ask for `top` at most: 1 where all are held in position only, 3
/// with tangency, 5 with curvature.
fn degree_of(top: Continuity) -> usize {
    match top {
        Continuity::G0 => 1,
        Continuity::G1 => 3,
        Continuity::G2 | Continuity::G3 => 5,
    }
}

/// The band of profiles of the ring whose chains are the first `first` pieces of `chain` (chain a) and the rest
/// (chain b), both running with the fill on their left about its outward side.
///
/// # Preconditions
/// 0 < `first` < the number of pieces.
///
/// # Errors
/// [`MeowFailure::NoDomain`] where the chains lie on each other ([`Band::new`]); [`MeowFailure::Surface`] where the fit
/// of the profiles round the ring does not converge; [`MeowFailure::ContinuityNotMet`] (held beyond position) or
/// [`MeowFailure::Folds`] where the band is not regular: its profiles cross or stand still.
///
/// # Cost
/// The band's correspondence ([`Band::new`]); the fit round the ring, a few rounds of least squares over a few
/// hundred places, each a point of both rims and, per held piece, the derivatives of the face beside up to the third
/// order at the place and at the vertices it eases toward.
pub(super) fn profile_band(src: &MeowSource, chain: &[FillEdge], first: usize) -> Result<MeowFill, MeowFailure> {
    let band = Band::new(src, chain, first)?;
    let a = Rim::new(src, chain, &band, 0..first);
    let b = Rim::new(src, chain, &band, first..chain.len());
    // only a piece with a face beside asks for more than position
    let top = chain
        .iter()
        .filter(|fe| src.beside(fe.edge).is_some())
        .map(|fe| fe.continuity)
        .max()
        .unwrap_or(Continuity::G0);
    let profiles = Profiles {
        src,
        chain,
        a: &a,
        b: &b,
        w: band.w,
        l: band.l,
    };
    match degree_of(top) {
        1 => profiles.surface::<2>(top),
        3 => profiles.surface::<4>(top),
        _ => profiles.surface::<6>(top),
    }
}

/// The two rims of a band and what its profiles are built from.
struct Profiles<'a> {
    src: &'a MeowSource,
    chain: &'a [FillEdge],
    a: &'a Rim,
    b: &'a Rim,
    /// The band's width across and its length round the ring.
    w: f64,
    l: f64,
}

impl Profiles<'_> {
    /// The control points of the profile of N points at the place u: the Bézier curve from rim a to rim b of degree
    /// N − 1 that leaves each rim with its derivatives there ([`Rim::leave_at`]); at rim b it arrives against the
    /// derivative with which it would leave it.
    fn rows<const N: usize>(&self, u: f64) -> Rows<N> {
        let (src, chain) = (self.src, self.chain);
        let at_a = |x: f64| self.a.point(src, chain, x);
        let at_b = |x: f64| self.b.point(src, chain, x);
        let (p0, d0, a0) = self.a.leave_at(src, chain, u, &at_b);
        let (p1, d1, a1) = self.b.leave_at(src, chain, u, &at_a);
        let degree = (N - 1) as f64;
        Rows(std::array::from_fn(|k| match (N, k) {
            (_, 0) => p0,
            (_, k) if k == N - 1 => p1,
            (4, 1) => p0 + d0 * (1.0 / degree),
            (4, _) => p1 + d1 * (1.0 / degree),
            // (the quintic: the Hermite interpolation of the point and the first two derivatives at each end)
            _ => pm_geometry::hermite_points(1.0, [p0, d0, a0], [p1, -d1, a1])[k],
        }))
    }

    /// The band as a NURBS surface of profiles of N points: the profiles' rows fitted round the ring, over [0, l)
    /// round it and [0, w] across.
    ///
    /// # Errors
    /// See [`profile_band`]; `top` decides which failure an irregular band is.
    fn surface<const N: usize>(&self, top: Continuity) -> Result<MeowFill, MeowFailure> {
        let l = self.l;
        // the vertices of both rims, strictly between the ends of the turn, each place once; then the ends
        let mut places: Vec<f64> = self
            .a
            .vertex_places()
            .chain(self.b.vertex_places())
            .filter(|&x| {
                compare_parameters(x, 0.0) == Comparison::Greater && compare_parameters(x, l) == Comparison::Less
            })
            .collect();
        places.sort_by(|x, y| compare_exact(*x, *y, "places round the ring as laid, sorted to be the fit's knots"));
        places.dedup_by(|x, y| same_parameter(*x, *y));
        let breaks: Vec<f64> = std::iter::once(0.0).chain(places).chain(std::iter::once(l)).collect();
        let inner = smaller_exact(
            FIT_ACCURACY / (INNER_SHARE * self.w),
            1.0,
            "the weight of the inner rows in the deviation, at most that of the rims: a policy",
        );
        let deviation = |_: f64, fitted: Rows<N>, exact: Rows<N>| {
            (0..N)
                .map(|k| {
                    let d = fitted.0[k].dist(exact.0[k]);
                    if k == 0 || k == N - 1 { d } else { d * inner }
                })
                .fold(0.0, |m, d| {
                    larger_exact(m, d, "deviations of one place; the largest is its error")
                })
        };
        let exact = |u: f64| Ok::<Rows<N>, SolveError>(self.rows::<N>(u));
        let (spline, _) =
            Nurbs::<Rows<N>>::fit_closed(breaks, Rows::ZERO, exact, deviation).map_err(|_| MeowFailure::Surface)?;
        let across: Vec<f64> = std::iter::repeat_n(0.0, N)
            .chain(std::iter::repeat_n(self.w, N))
            .collect();
        let v_knots = KnotVector::new(N - 1, across, false).map_err(|_| MeowFailure::Surface)?;
        let points: Vec<Vec3> = spline.points().iter().flat_map(|r| r.0).collect();
        let surface =
            NurbsSurface::new(Arc::clone(spline.knots()), Arc::new(v_knots), points, Vec::new()).map_err(|_| {
                if top > Continuity::G0 {
                    MeowFailure::ContinuityNotMet
                } else {
                    MeowFailure::Folds
                }
            })?;
        let deviation = self.deviation(&surface, spline.knots());
        Ok(MeowFill {
            surface,
            deviation,
            tolerance: FIT_TRUE_ACCURACY,
            outward: true,
        })
    }

    /// How far the band lies from its rims at most: rim a against its line v = 0, rim b against v = w, at
    /// [`DEVIATION_PLACES`] places per knot interval round the ring.
    fn deviation(&self, surface: &NurbsSurface, knots: &KnotVector) -> f64 {
        let (src, chain) = (self.src, self.chain);
        let ks: Vec<f64> = knots.knots().to_vec();
        let mut worst: f64 = 0.0;
        for w in ks.windows(2) {
            for j in 0..DEVIATION_PLACES {
                let u = w[0] + (w[1] - w[0]) * j as f64 / DEVIATION_PLACES as f64;
                for (rim, v) in [(self.a, 0.0), (self.b, self.w)] {
                    let d = surface.eval(u, v).dist(rim.point(src, chain, u));
                    worst = larger_exact(
                        worst,
                        d,
                        "distances measured the same way; the largest is the deviation",
                    );
                }
            }
        }
        worst
    }
}

#[cfg(test)]
#[path = "profiles_tests.rs"]
mod tests;
