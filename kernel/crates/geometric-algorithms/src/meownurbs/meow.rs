//! meowNURBS: the fill met order by order, each order's derivatives across
//! an edge laid in full from the fill before.
//!
//! The control points minimise the energy of the third derivatives (the
//! variation of curvature) with a share of the second's (the plate: the
//! third alone leave a tight bend of even curvature free of cost, and the
//! fill gathers its turn in one at an edge held in position only), over the
//! domain in full, a trace of it outside. The energy is that of what the
//! fill adds to the surface its sides span (see `spanned`), so that a
//! shape the boundary asks for costs nothing: a section that two rails carry
//! along is carried along, where the energy of the fill itself would let it
//! sink to the chord between the rails as soon as the ends are far. Over a
//! plane the chain is no line of the grid and spans no such surface; there
//! the energy counts from the plane, whose own is nothing, with the bends of
//! the rim on it that no smooth surface follows (see `bends`). Where the spanned
//! surface folds or crowds, the energy counts from the largest share of it
//! at which the fill does not (`Meow::pass_from`): the fill depends linearly
//! on what the energy counts from, so the share needs no solve of its own,
//! and the fill follows the boundary without a jump. The edges are met in
//! least squares, by penalties at samples along them:
//!
//! 1. Position only: the natural fill. The multipliers' rounds act on the
//!    positions alone, so that the edges are met closely whatever the
//!    derivatives' targets do not agree with them on.
//! 2. Order by order (1 to 3), for the pieces that ask for it: the fill
//!    before's derivative of that order across the edge, its part along the
//!    face beside kept and its part along that face's normal set to what the
//!    continuity asks (none; the face's curvature along the first; the rate
//!    of it, see `height_jet`), is the target of all three coordinates.
//!    Targets in the normal direction alone leave the part along the face
//!    to the energy, which shrinks the derivative onto the edge's own
//!    direction: tangent on paper, folded in fact. The first derivative is
//!    turned into the face's tangent plane, not dropped onto it, and as long
//!    as a circle's arc over the same chord (see `lay`): the fill stays
//!    round where the natural fill leaves an edge steeply off its face, and
//!    is a dome over walls standing round a gap. Over a plane that
//!    derivative is the chord of the fill's section across the edge, and
//!    the arc over it arrives at its far end as it leaves the edge, the
//!    other way about the chord. A chord so far off the face that the arc
//!    would arrive past square to the plane is none of a fill over it (the
//!    fill before, flat across every arm of a junction, dives where the arms
//!    meet and leaves the faces there nearly square to them; what such a
//!    chord leaves in a face's tangent plane runs along the edge, and the
//!    fill laid by it folds): its slope is taken where the arc arrives
//!    square (see `credible`). A piece left apart (tangent either way)
//!    along which the fill before lies over the face beside, back from the
//!    edge, is laid that way (`Policy::lay_over`).
//! 3. Corners: where the face beside a piece does not agree with what the
//!    next edge forces at their vertex (its tangent not in the face's tangent
//!    plane, its curvature not the face's; at a smooth joint: the next
//!    piece's face not this one's across the edge), the continuity cannot
//!    hold up to the vertex. There the target is blended into the fill before's own
//!    derivative over a length (the more the normals differ, see `Policy::relief`),
//!    at least a third of the piece staying in full continuity; the blend a
//!    spline along the piece, as smooth as the fill's own derivatives, so
//!    that the target can be met without ringing. Within a relief the order's
//!    rows weigh little (`Policy::relief_weight`): the blend is a guide there, not a
//!    condition (held in full it is one more course along the edge the fill
//!    cannot follow, and rings: the tangency beside it off by a tenth of a
//!    degree, in waves a span and a half long). A relief is of its order: a
//!    piece gives way at a vertex for the order the piece it meets cannot
//!    hold there, not for a higher one (a curvature that cannot hold takes
//!    nothing from the tangency).
//!
//! 4. Joints: a vertex where the chain runs on straight but its curvature
//!    jumps (a line into an arc: the rim of a sheet bent with a round). No
//!    smooth surface holds such a chain and is tangent to the faces beside
//!    it there: a surface's curvature along a direction cannot jump at a
//!    point, so one through the chain lies in the plane the chain bends in
//!    at the joint (square to the wall whose rim it is), and one tangent to
//!    the wall leaves the chain. The joints are held like the rest of the
//!    chain: a fill is a face of the model, and its edges hold within the
//!    model's tolerance. What gives the fill room to bend about a joint is
//!    the grid: a knot line of the highest multiplicity a NURBS of the
//!    kernel takes with its curvature continuous runs through each joint,
//!    across the chain (see `Setup::joint_lines`), and the fill turns about
//!    it within a fraction of a span instead of over the whole fill. Within
//!    the tolerance that is not a jump, and it meets its edges about the
//!    joints within a tenth of what the uniform grid did.
//!
//! 5. Guides (curves inside the hole): the fill is drawn toward them, not
//!    through them. Samples along a guide pull their nearest points of the
//!    fill (found on the fill before, again before every pass) in least
//!    squares, by a weight per length of guide that is small against the
//!    energy: `Policy::guide_unit` over the guide's length and the fourth power of
//!    the fill's width where it runs, times s / (1 − s) for the strength s.
//!    What the energy charges for a shape
//!    grows with the sixth power of how fine it is, what the guide pays for
//!    being met does not: so the fill takes a guide's long shape (at s = ½
//!    about half of the way to a guide along its middle, at any size) and
//!    lets go of its short ones, and stays as fair as its energy makes it.
//!    Near an edge the edge's own penalties, many orders heavier, decide.
//!    A guide to pass through (a heavy weight) would crease the fill along
//!    it: a load on a line bends a plate in a ridge as narrow as it is heavy.
//!
//! The penalties' weights stay in their natural ratio, about a span squared
//! per order: raised beyond that, or raised where a sample is out of
//! tolerance, the derivatives' rows outrun what the splines can follow
//! along an edge oblique to the grid and the fill goes wild. Edges along the
//! grid's lines (a four-sided chain over its rectangle) carry every order as
//! exactly as a patch's own rows. Where the splines cannot follow one of them
//! (its curvature jumps at a joint) the samples share the miss by the weights
//! of their positions, which fall with the square of the span
//! ([`SHARED_MISS`]); the ratio of a sample's orders is that of the span it
//! lies in, so a narrow span elsewhere takes nothing from the derivatives.
//! The ring between two rims that stands on
//! the plane it could be filled over is filled that way: over a band, both
//! rims lines of its grid and their continuity its rows (see `band`).
//!
//! A side held to a rate of the curvature that the fill does not have by
//! itself bends it within the first interval across that side, and the wider
//! the interval, the farther the curvature swings back beyond it. So that
//! interval is only as wide as keeps the swing unseen
//! (`Meow::wide_beside_rates`). This covers the third order alone: beside a
//! side held to its curvature at most, where the fill turns towards that
//! curvature within less than an interval, nothing narrows the interval, and
//! the curvature may swing there.

#![cfg_attr(
    dylint_lib = "float_comparison",
    allow(
        float_comparison,
        reason = "ported solver, to be brought to the three-valued comparisons"
    )
)]

use pm_numerics::{Extremum, SolveError, acos, atan2, cbrt, equal_exact, sin};

use super::border::Border;
use super::course::carried;
use super::dome::ribbon;
use super::spanned::{UNTURNED, spanned, turns};
use super::spline_ls::{
    Assembler, Layout, Op, Region, Rows, Rule, Square, Squares, Sum, Targets, TensorGrid, alm, penalty_system,
};
use super::support::{Banded, MAX_DERS, MAX_ORDER, ders_basis_funs, find_span, powi, root};
use super::*;

/// Passes of the natural fill with its guides (their samples' nearest points
/// found again after each).
pub(super) const GUIDE_ROUNDS: usize = 3;

/// How far a rate of the curvature asked of a fill at a side carries its curvature back beyond where it began, as a
/// share of the rate times the width of the first interval across the side: measured on a quintic spline of twelve even
/// intervals of the least third derivative, whose end asks for a rate and for nothing else.
const RATE_SWING: f64 = 0.063;

/// The share of the curvature at a side up to which a swing beside it does not show: the smallest step of a map of the
/// curvature that an eye tells apart. Over a map whose colours run from blue over cyan, green and yellow to red, a
/// hundredth of its range is a difference of colour of 1.6 to 3.8 in the CIELAB space, where about 2.3 is just seen.
const HIDDEN_SWING: f64 = 0.01;

/// The power of the span with which the weight of a sample's position falls where the edges are lines of the grid. A
/// miss that the splines cannot take away is shared between two spans side by side by the inverse of their weights. By
/// that estimate, for two spans alone:
///
/// - A wide span leaves (n / w)² of its miss to a narrow one, n and w wide. Over the narrow one a miss m is a curvature
///   of about m / n², so what comes there curves it as m / w² curves the wide one, however narrow it is. With a lower
///   power the curvature of the narrow span grows with every halving of it. (Through a row of spans, each narrower than
///   the one before, it grows with this power too, but slowly.)
/// - Beside a jump of the curvature the miss falls with the square of the span. The narrow span leaves (w / n)² of it
///   to the wide one: the same amount however narrow it is. With a higher power every halving pushes more into the wide
///   span, which then misses and is halved in its turn.
const SHARED_MISS: usize = 2;

/// The relief's profile: 1 at the vertex, 0 from 1 on; a ramp with rounded
/// ends (the least steep that is still smooth: the fill's normal turns by
/// the vertex's mismatch along it, the slower the less it curves).
fn ramp(t: f64) -> f64 {
    if t <= 0.0 {
        return 1.0;
    }
    if t >= 1.0 {
        return 0.0;
    }
    let r = Policy::DEFAULT.ramp_round;
    let f = |x: f64| r * (x * x * x - x * x * x * x / 2.0);
    1.0 - (if t <= r {
        f(t / r)
    } else if t >= 1.0 - r {
        (1.0 - r) - f((1.0 - t) / r)
    } else {
        t - r / 2.0
    }) / (1.0 - r)
}

/// A quintic spline over [0, 1] (clamped, `spans` even spans) whose
/// coefficients are a function at its Greville abscissae: the function
/// without its corners (and no overshoot).
struct Smooth {
    knots: Vec<f64>,
    c: Vec<f64>,
}

impl Smooth {
    /// Share of a derivative released at a corner and whether the row has
    /// the reduced weight. The spline blends values in the unit interval.
    fn relief(&self, t: f64) -> (f64, bool) {
        let share = pm_numerics::clamp_exact(self.at(t), 0.0, 1.0, "restore the convex range of the spline weights");
        let reduced = pm_numerics::compare_exact(
            share,
            Policy::DEFAULT.relief_from,
            "cutoff in the dimensionless row weights",
        ) == std::cmp::Ordering::Greater;
        (share, reduced)
    }

    fn of(spans: usize, f: &dyn Fn(f64) -> f64) -> Smooth {
        let p = 5;
        let mut knots = vec![0.0; p + 1];
        knots.extend((1..spans).map(|i| i as f64 / spans as f64));
        knots.extend(std::iter::repeat_n(1.0, p + 1));
        let c = (0..spans + p)
            .map(|i| f((1..=p).map(|m| knots[i + m]).sum::<f64>() / p as f64))
            .collect();
        Smooth { knots, c }
    }
    fn at(&self, t: f64) -> f64 {
        let p = 5;
        let t = t.clamp(0.0, 1.0);
        let s = find_span(self.c.len() - 1, p, t, &self.knots);
        let mut d = [[0.0; MAX_ORDER]; MAX_DERS + 1];
        ders_basis_funs(s, t, p, 0, &self.knots, &mut d);
        (0..=p).map(|k| d[0][k] * self.c[s - p + k]).sum()
    }
}

impl Setup<'_> {
    /// The fill on one grid. A height fit uses one pass for all held derivatives.
    /// Each pass reuses its factorization for at most `position_rounds`
    /// position corrections. A singular system terminates refinement on this grid.
    pub(super) fn solve(
        &self,
        grid: &Grid,
        spans: &Spans,
        guides: &Guides,
        position_rounds: usize,
        height: bool,
    ) -> Result<Solved, MeowFailure> {
        let (src, chain, next) = (self.src, self.chain.as_slice(), self.next.as_slice());
        let (dm, poly) = (&self.dm, &self.poly);
        let area = poly.area().abs().max(1e-300);
        // the energy: Gauss points per cell, inside the domain in full
        let energy = FairingEnergy::new(height, area);
        let k0 = meow_energy(grid, poly, energy);
        // the samples along the chain; the first of each piece its vertex
        let (samples, ts, hs, shares) = samples_of(src, chain, &self.closed, &|pi, t| self.uv_at(pi, t), spans);
        if height && self.top > Continuity::G0 {
            let axis = dm.e1.cross(dm.e2);
            if samples
                .iter()
                .filter_map(|s| s.nb)
                .any(|(_, _, n)| n.is_perpendicular_within(axis, self.size, self.tol))
            {
                return Err(MeowFailure::ContinuityNotMet);
            }
        }
        let f = Fit {
            src,
            samples: &samples,
            grid,
            dm,
            spans,
            hs: &hs,
            shares: &shares,
            size: self.size,
            tol: self.tol,
            position_rounds,
            aligned: !matches!(self.over, Over::Plane),
        };
        let mut m = Meow::new(f, chain, next, poly, &ts, &self.kinks, k0, energy);
        // the targets per sample and order (relative to the domain's origin)
        let mut tg: Vec<[Vec3; 4]> = samples
            .iter()
            .map(|s| [s.p - dm.o, Vec3::ZERO, Vec3::ZERO, Vec3::ZERO])
            .collect();
        let mut soft = vec![[1.0f64; 4]; samples.len()];
        let mut x = vec![0.0; grid.unknowns()];
        let none = GuideRows {
            rows: Rows::new(grid.p),
            p: Vec::new(),
        };
        let mut relieved = vec![false; samples.len()];
        let misfit = m.misfits();
        let first = if m.gradient {
            for j in 1..=self.top.order() {
                let blend = m.reliefs(j, &misfit);
                m.height_targets(j, &blend, &mut tg, &mut soft, &mut relieved);
            }
            self.top.order()
        } else {
            0
        };
        // (a plane has no energy: counted from its own the fill is the same, and the unknowns are only what it adds)
        if matches!(self.over, Over::Plane) {
            dm.lift_into(grid, &vec![0.0; grid.unknowns() / 3], &mut m.reference);
            if !self.bends.are_none() {
                m.count_from_bends(&self.bends, area, &mut tg)?;
            }
        }
        m.pass(first, &tg, &soft, &none, &mut x)?;
        // the surface the sides span, and the natural fill counted from it; over a plane the chain runs across the grid
        // and no line of it is a side
        let mut spanned = if let Some(border) = Border::new(self) {
            let turns = if matches!(self.over, Over::Band(_)) {
                UNTURNED
            } else {
                turns(grid, &x)
            };
            let sides = carried(grid, &x, &|axis, end, at| border.point(axis, end, at), &turns)
                .map_err(|_: SolveError| MeowFailure::Singular)?;
            Some(Spanned {
                net: spanned(grid, sides.as_ref().unwrap_or(&x)),
                holds: sides.is_none(),
            })
        } else {
            None
        };
        let free = x.clone();
        if let Some(spanned) = &spanned {
            m.pass_from(spanned, first, &tg, &soft, &none, &mut x)?;
        }
        // the guides: from the natural fill, each sample's nearest point of it
        // (first the nearest of a grid of its points), then the fill with their
        // pull, the nearest points found again
        let mut pull = Pull::new(&m, guides, area, &x);
        let mut gr = none;
        if pull.any() {
            if let Some(spanned) = &mut spanned {
                // (the guides look for their nearest points from the natural fill at the share they ask for)
                let share = pull.share_asked(&m, &free, &x);
                spanned.count_by(share);
                x = between(&free, &x, share);
                pull = Pull::new(&m, guides, area, &x);
            }
            for _ in 0..GUIDE_ROUNDS {
                gr = pull.rows(&m, &x);
                match &spanned {
                    Some(spanned) => m.pass_from(spanned, first, &tg, &soft, &gr, &mut x)?,
                    None => m.pass(first, &tg, &soft, &gr, &mut x)?,
                }
            }
        }
        let mut z = vec![(0.0, 0.0); if first < self.top.order() { samples.len() } else { 0 }];
        let mut wide = Vec::new();
        for j in first + 1..=self.top.order() {
            let blend = m.reliefs(j, &misfit);
            let laid = Laid {
                over_plane: matches!(self.over, Over::Plane),
                over: if j == 1 {
                    m.lying_over(&x)
                } else {
                    vec![false; chain.len()]
                },
            };
            m.targets(j, &x, &blend, &laid, &mut tg, &mut soft, &mut z, &mut relieved);
            if j == Continuity::G3.order() {
                wide = m.wide_beside_rates(&x, &z, &soft);
            }
            if pull.any() {
                gr = pull.rows(&m, &x);
            }
            match &spanned {
                Some(spanned) => m.pass_from(spanned, j, &tg, &soft, &gr, &mut x)?,
                None => m.pass(j, &tg, &soft, &gr, &mut x)?,
            }
        }
        // what it reaches is measured where the continuity is asked in full:
        // the samples within a relief count as position only
        let measured: Vec<Sample> = samples
            .iter()
            .enumerate()
            .map(|(si, s)| {
                let free = relieved[si] || m.vertex[si] || m.sliver[s.piece];
                Sample {
                    uv: s.uv,
                    p: s.p,
                    d: s.d,
                    g: if free { Continuity::G0 } else { s.g },
                    nb: if free { None } else { s.nb },
                    sigma: s.sigma,
                    piece: s.piece,
                }
            })
            .collect();
        let mut solved = finish(src, chain, &self.closed, next, dm, grid, x, &measured, &ts, self.tol);
        solved.widest = wide.iter().map(|miss| miss.by).fold(0.0, f64::max);
        solved.missed.extend(wide);
        Ok(solved)
    }
}

/// The surface the sides of a fill span, from which its energy counts.
struct Spanned {
    net: Vec<f64>,
    /// Whether it has the positions of the targets along the sides: not where a jump of theirs was taken off
    /// ([`LoneJumps`]).
    holds: bool,
}

impl Spanned {
    /// Lets the surface count by `share`: the fill then lies this share of the way from the one whose energy counts
    /// from nothing to the one whose energy counts from the whole surface. The whole of it is left as it is.
    fn count_by(&mut self, share: f64) {
        if share < 1.0 {
            self.net.iter_mut().for_each(|v| *v *= share);
            self.holds = false;
        }
    }
}

/// A guide tells whether a fill is the surface its sides span ([`Pull::share_asked`]) where the fill with that surface
/// and the one without it lie farther apart than this part of their mean distance over the fill, a tenth: nearer than
/// that they pass the guide at nearly the same distance, and the surface of the sides keeps its whole share.
const GUIDE_TELLS: f64 = 0.1;

/// A fill counted from the surface its sides span is regular enough from this [`regularity`] on: a quarter of its mean
/// area element at the narrowest place. A fold begins at 0; just above it the surface turns within a fraction of a
/// span, with a curvature many times that of its sides.
const REGULAR: f64 = 0.25;

/// ... and where the best share does not lie above [`REGULAR`] by a quarter, from this part of the best on: the
/// boundary itself makes the parameters crowd (a corner of nearly no angle), and the largest share is wanted that does
/// so little more. Below 1, so that the share does not hang on which of two equally good fills is better by the last
/// digits.
const REGULAR_OF_BEST: f64 = 0.8;

/// Shares of the spanned surface, evenly from 0 to 1, among which the largest regular one is sought first.
const SHARE_STEPS: usize = 8;

/// Halvings of a step between two shares: to a thousandth of it, which moves the fill by about a ten-thousandth of what
/// the whole spanned surface does.
const SHARE_HALVINGS: usize = 10;

/// The net at the share λ of the way from `free` to `whole`.
fn between(free: &[f64], whole: &[f64], share: f64) -> Vec<f64> {
    free.iter().zip(whole).map(|(a, b)| a + (b - a) * share).collect()
}

/// The largest share λ in [0, 1] at which the net on the way from `free` to `whole` is regular: at least [`REGULAR`],
/// or, where even the best share hardly is, at least [`REGULAR_OF_BEST`] of the best ([`regularity`]). 1 where every
/// share folds: the fill is refused then.
///
/// The best and the first regular share from 1 down are found among [`SHARE_STEPS`] steps, the end of the regular
/// shares after it by [`SHARE_HALVINGS`] halvings. λ follows the two nets, and with them the boundary, continuously as
/// long as the regular shares have one end within a step.
///
/// # Cost
/// `SHARE_STEPS` + `SHARE_HALVINGS` + 1 times the regularity of a net.
fn regular_share(grid: &Grid, poly: &Loops2, free: &[f64], whole: &[f64]) -> f64 {
    let at = |share: f64| regularity(grid, &between(free, whole, share), poly);
    let step = |i: usize| i as f64 / SHARE_STEPS as f64;
    let found: Vec<f64> = (0..=SHARE_STEPS).map(|i| at(step(i))).collect();
    let best = found.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    if best <= 0.0 {
        return 1.0;
    }
    let enough = REGULAR.min(REGULAR_OF_BEST * best);
    let last = found
        .iter()
        .rposition(|&r| r >= enough)
        .expect("the best share reaches a part of itself");
    if last == SHARE_STEPS {
        return 1.0;
    }
    let (mut regular, mut beyond) = (step(last), step(last + 1));
    for _ in 0..SHARE_HALVINGS {
        let middle = 0.5 * (regular + beyond);
        if at(middle) >= enough {
            regular = middle;
        } else {
            beyond = middle;
        }
    }
    regular
}

/// The weight of the rim's rows in the height field of its bends ([`Meow::count_from_bends`]), as a share of what the
/// positions of a fill weigh against its own energy: a tenth. The energy of that field leaves the splines freer beside
/// the rim than the third derivatives do: held as strictly they ripple there, and held much more loosely the field
/// takes more knots to come as close. The rounds bring the heights to the rim with any weight.
const BENDS_WEIGHT: f64 = 0.1;

/// A meowNURBS fill in the making: its chain and samples, per sample its
/// rows of the orders 0 to 3 (row 4 si + o; their weights set per pass),
/// the length it stands for (`w`: eased about a joint, light by a kink),
/// whether it is its piece's vertex, and the energy.
struct Meow<'a> {
    f: Fit<'a>,
    chain: &'a [FillEdge],
    next: &'a [usize],
    prev: Vec<usize>,
    poly: &'a Loops2,
    ts: &'a [f64],
    /// Per piece its length and whether it is a sliver; per sample how far
    /// along its piece (0 to 1).
    len: Vec<f64>,
    sliver: Vec<bool>,
    along: Vec<f64>,
    rows: Rows,
    /// A height fit with a held tangent plane has a further row per sample along the rim.
    gradient: bool,
    /// Per sample the length of the rim it stands for, and that eased by a kink.
    stretch: Vec<f64>,
    w: Vec<f64>,
    vertex: Vec<bool>,
    /// Per sample the orders' weights: their ratio by the span where it lies, that of the position by it too, or where
    /// the edges are lines of the grid by the shortest one of all and [`SHARED_MISS`].
    mu: Vec<[f64; 4]>,
    /// Per piece the span at its first and at its last sample, and the shortest of its spans.
    spans: Vec<[f64; 3]>,
    k0: Banded,
    energy: FairingEnergy,
    /// The net the energy counts from: that of the difference of the fill from it. Zero at first.
    reference: Vec<f64>,
    /// The system of the last pass: the next one takes it as it is where its rows have the same weights.
    decomposed: Option<Decomposed>,
}

/// The system of a pass, decomposed, and what it was built from besides the energy and the places of the samples, which
/// are the same for every pass.
///
/// Invariant: `system` is the decomposition of the energy with the boundary's rows at the `weights` and the rows of the
/// `guides`. Established by [`Meow::decompose`].
struct Decomposed {
    weights: Vec<f64>,
    guides: Rows,
    system: Banded,
}

impl<'a> Meow<'a> {
    #[allow(clippy::too_many_arguments)]
    fn new(
        f: Fit<'a>,
        chain: &'a [FillEdge],
        next: &'a [usize],
        poly: &'a Loops2,
        ts: &'a [f64],
        kinks: &[Vec2],
        k0: Banded,
        energy: FairingEnergy,
    ) -> Meow<'a> {
        let (src, samples, hs, shares) = (f.src, f.samples, f.hs, f.shares);
        let spans: Vec<[f64; 3]> = (0..chain.len())
            .map(|pi| {
                let own = || samples.iter().zip(hs).filter(|(s, _)| s.piece == pi).map(|(_, &h)| h);
                [
                    own().next().expect("a piece has samples"),
                    own().next_back().expect("a piece has samples"),
                    own().fold(f64::MAX, f64::min),
                ]
            })
            .collect();
        let len: Vec<f64> = chain
            .iter()
            .map(|fe| {
                let (a, b) = range(src, fe);
                src.length(fe.edge, a, b).max(1e-300)
            })
            .collect();
        // (per piece the samples of the first grid, each divided as often as its interval was halved)
        let count: Vec<f64> = (0..chain.len())
            .map(|pi| {
                samples
                    .iter()
                    .zip(shares)
                    .filter(|(s, _)| s.piece == pi)
                    .map(|(_, &share)| share)
                    .sum()
            })
            .collect();
        let mut prev = vec![0; chain.len()];
        for (i, &n) in next.iter().enumerate() {
            prev[n] = i;
        }
        // slivers: pieces too short for a sample of their own to stand apart
        // (the gaps a chain is closed over, the splinters cuts leave: 4e-5 long
        // between two edges of bug report 174455's fill). Such a piece is of its
        // vertex: it holds its position only, and the pieces either side of it
        // meet each other across it (`met_at`). Taken for the piece met, a
        // sliver hid the corner between its neighbours' faces from both of them:
        // each agreed with the sliver, neither gave way, and the fill, held to
        // two faces 5.7° apart at one point, was chequered about that vertex
        // (0.17 /mm curvature continuous, off its faces' tangency by 1.3° along
        // the edges; 0.001 /mm and 0.02° across the sliver)
        let sliver = len
            .iter()
            .zip(&spans)
            .map(|(&l, h)| l < Policy::DEFAULT.sliver * h[0])
            .collect();
        let along: Vec<f64> = samples
            .iter()
            .zip(ts)
            .map(|(s, &t)| {
                let (a, b) = range(src, &chain[s.piece]);
                ((t - a) / (b - a)).clamp(0.0, 1.0)
            })
            .collect();
        let mut rows = Rows::new(f.grid.p);
        let (mut w, mut vertex) = (Vec::with_capacity(samples.len()), Vec::with_capacity(samples.len()));
        let mut stretch: Vec<f64> = Vec::with_capacity(samples.len());
        for (si, s) in samples.iter().enumerate() {
            let at = f.grid.at(s.uv, 3);
            rows.push(&at, Op::Value, Vec3::ZERO, 0.0);
            for k in 1..=3 {
                rows.push(&at, Op::Along { d: s.d, k, scale: 1.0 }, Vec3::ZERO, 0.0);
            }
            let kink = if kinks
                .iter()
                .any(|&q| f.grid.apart(q, s.uv) < Policy::DEFAULT.kink_spans * hs[si])
            {
                Policy::DEFAULT.kink_weight
            } else {
                1.0
            };
            vertex.push(along[si] == 0.0);
            stretch.push(if along[si] == 0.0 {
                hs[si]
            } else {
                len[s.piece] / count[s.piece] * shares[si]
            });
            w.push(kink * stretch[si]);
        }
        // A height field fixes the projected tangent. The slope along the
        // Edge completes the two derivatives of the neighbouring tangent plane.
        let gradient = energy.height && chain.iter().any(|e| e.continuity > Continuity::G0);
        if gradient {
            for s in samples {
                let along = Op::Along {
                    d: v2(s.d.y, -s.d.x),
                    k: 1,
                    scale: 1.0,
                };
                rows.push(&f.grid.at(s.uv, 1), along, Vec3::ZERO, 0.0);
            }
        }
        let shortest = hs.iter().copied().fold(f64::MAX, f64::min);
        let mu = hs
            .iter()
            .map(|&h| {
                let (stiffest, share) = if f.aligned {
                    (shortest, powi(shortest / h, SHARED_MISS))
                } else {
                    (h, 1.0)
                };
                std::array::from_fn(|o| {
                    // The boundary penalty is set by derivatives on a span of that length.
                    share * energy.stiffness_ratio(1.0 / stiffest) * Policy::DEFAULT.weight / powi(stiffest, 5)
                        * Policy::DEFAULT.order_weight[o]
                        * powi(Policy::DEFAULT.order_span * h, 2 * o)
                })
            })
            .collect();
        let reference = vec![0.0; f.grid.unknowns()];
        Meow {
            f,
            chain,
            next,
            prev,
            poly,
            ts,
            len,
            sliver,
            along,
            rows,
            gradient,
            stretch,
            w,
            vertex,
            mu,
            spans,
            k0,
            energy,
            reference,
            decomposed: None,
        }
    }

    /// The piece a piece meets at its start or end (`end`), across slivers.
    fn met_at(&self, pi: usize, end: bool) -> usize {
        let mut o = if end { self.next[pi] } else { self.prev[pi] };
        for _ in 0..self.chain.len() {
            if !self.sliver[o] || o == pi {
                break;
            }
            o = if end { self.next[o] } else { self.prev[o] };
        }
        o
    }

    /// The order a sample's rows are held to, up to `upto` (its piece's
    /// continuity; position only at a vertex, a sliver or without a face).
    fn order_of(&self, si: usize, upto: usize) -> usize {
        let s = &self.f.samples[si];
        if self.vertex[si] || s.nb.is_none() || self.sliver[s.piece] {
            0
        } else {
            upto.min(self.chain[s.piece].continuity.order())
        }
    }

    /// The face beside piece pi at its start or end, where the piece asks
    /// for continuity: the face, the point's parameters there, its normal.
    fn face_at(&self, pi: usize, end: bool) -> Option<(usize, Vec2, Vec3)> {
        let (src, fe) = (self.f.src, &self.chain[pi]);
        if fe.continuity == Continuity::G0 {
            return None;
        }
        let b = src.beside(fe.edge)?;
        let (t0, t1) = range(src, fe);
        let suv = b.place(if end { t1 } else { t0 }, fe.continuity.order());
        Some((fe.edge, suv, b.normal(suv)))
    }

    /// An edge's derivatives at a piece's end, the chain's way: first to
    /// third, the third from the second a little way in.
    fn edge_jet(&self, pi: usize, end: bool) -> [Vec3; 3] {
        let (a, b) = range(self.f.src, &self.chain[pi]);
        let c = self.f.src.curve(self.chain[pi].edge);
        let t = if end { b } else { a };
        let d = c.derivatives(t, 3);
        let way = if b >= a { 1.0 } else { -1.0 };
        [d.at(1) * way, d.at(2), d.at(3) * way]
    }

    /// The pass whose energy counts from `spanned`, the surface the sides span, or, where that fill is not regular
    /// enough ([`REGULAR`]), from the largest share λ of it at which the fill is.
    ///
    /// With the rows and targets of a pass given, the fill depends linearly on what its energy counts from: from λ ·
    /// `spanned` it is (1 − λ) F(0) + λ F(1), which meets the rows as both do. A spanned surface that holds the
    /// positions of the sides meets them at no energy: without guides it is F(1) itself where only positions are asked
    /// for.
    ///
    /// # Errors
    /// [`MeowFailure::Singular`] as for [`Meow::pass`].
    ///
    /// # Cost
    /// At most one pass; two and the search of [`regular_share`] where the fill from the whole spanned surface is not
    /// regular enough.
    fn pass_from(
        &mut self,
        spanned: &Spanned,
        upto: usize,
        tg: &[[Vec3; 4]],
        soft: &[[f64; 4]],
        gr: &GuideRows,
        x: &mut Vec<f64>,
    ) -> Result<(), MeowFailure> {
        self.reference.copy_from_slice(&spanned.net);
        if spanned.holds && upto == 0 && gr.p.is_empty() {
            x.copy_from_slice(&spanned.net);
        } else {
            self.pass(upto, tg, soft, gr, x)?;
        }
        if regularity(self.f.grid, x, self.poly) >= REGULAR {
            return Ok(());
        }
        let whole = x.clone();
        self.reference.fill(0.0);
        self.pass(upto, tg, soft, gr, x)?;
        let share = regular_share(self.f.grid, self.poly, x, &whole);
        *x = between(x, &whole, share);
        self.reference = spanned.net.iter().map(|v| share * v).collect();
        Ok(())
    }

    /// Count the energy from the plane with the bends of the rim on it, a height field, and leave in the targets `tg` of
    /// the positions what the fill adds to that.
    ///
    /// The height field takes the height of the bends along the rim ([`Bends::height`]) with the least
    /// ∫∫ |∇²h|² + τ |∇h|². At a bend its second derivatives grow without limit, but their energy only as the logarithm
    /// of how close it comes to it. The slope keeps it at the height of the rim: alone it would not leave the heights
    /// it has there at all, but the splines would ripple beside the rim, as a ripple has next to no slope. τ is one over
    /// the square of a span of the first grid, √area / [`SPANS_START`]: bending rules what is shorter, the slope what is
    /// longer.
    ///
    /// What the height field misses of the bends within its rounds stays missed: the fill does not go after it, with the
    /// energy that has no least value there.
    ///
    /// # Preconditions
    /// The fill is one over a plane.
    ///
    /// # Errors
    /// [`MeowFailure::Singular`] where its system is not positive definite within rounding.
    ///
    /// # Cost
    /// The energy of one more grid and one decomposition, as those of a pass.
    fn count_from_bends(&mut self, bends: &Bends, area: f64, tg: &mut [[Vec3; 4]]) -> Result<(), MeowFailure> {
        let (grid, samples) = (self.f.grid, self.f.samples);
        let up = self.f.dm.e1.cross(self.f.dm.e2);
        let tension = (SPANS_START * SPANS_START) as f64 / area;
        let mut rows = Rows::new(grid.p);
        for (si, s) in samples.iter().enumerate() {
            // (the weight of the positions is made for the third derivatives: here by the stiffness of this energy
            // against that one, at the shortest wave the interval there shows, half of it an interval long)
            let h = self.f.hs[si];
            let k2 = powi(std::f64::consts::PI / h, 2);
            let weight = BENDS_WEIGHT * Policy::DEFAULT.weight / powi(h, 5) * (k2 + tension) / (k2 * k2);
            rows.push(&grid.at(s.uv, 0), Op::Value, Vec3::ZERO, weight * self.stretch[si]);
        }
        let heights: Vec<f64> = samples
            .iter()
            .zip(self.ts)
            .map(|(s, &t)| bends.height(self.f.src, self.chain, s.piece, t))
            .collect();
        let layout = Layout::Scalar {
            band: grid.scalar_band(),
        };
        let squares = [
            Square::of(2, 0, 1.0),
            Square::of(1, 1, 2.0),
            Square::of(0, 2, 1.0),
            Square::of(1, 0, tension),
            Square::of(0, 1, tension),
        ];
        let mut system = penalty_system(&energy_of(grid, self.poly, &squares), &[&rows], grid, layout, 1.0, 0.0);
        system.factor().map_err(|_: SolveError| MeowFailure::Singular)?;
        let goal = self.f.tol * POSITION_GOAL;
        let limit = self.f.position_rounds;
        let mut targets = Targets::new(1, vec![heights.clone()]);
        let net = alm(
            &system,
            &[&rows],
            grid,
            layout,
            1.0,
            limit + 1,
            &mut targets,
            &mut |round, y, t| {
                if round == limit {
                    return false;
                }
                let mut worst: f64 = 0.0;
                for si in 0..samples.len() {
                    let missed = t.t[0][si] - rows.value(grid, layout, si, &y[0]);
                    t.mu[0][si] -= missed;
                    worst = worst.max(missed.abs());
                }
                worst > goal
            },
        );
        self.f.dm.lift_into(grid, &net[0], &mut self.reference);
        for (si, t) in tg.iter_mut().enumerate() {
            t[0] = t[0] + up * (rows.value(grid, layout, si, &net[0]) - heights[si]);
        }
        Ok(())
    }

    /// Decompose the system of the boundary's rows at their weights and of the rows of the guides, unless the last pass
    /// left it: what the energy counts from and the targets change its right-hand side only.
    ///
    /// # Errors
    /// [`MeowFailure::Singular`] where it is not positive definite within rounding.
    ///
    /// # Cost
    /// O(N b²) for N control points and the half bandwidth b, O(N) where the system is there.
    fn decompose(&mut self, guides: &Rows) -> Result<(), MeowFailure> {
        let reason = "with the same numbers in its rows a system is the same";
        let is_there = self.decomposed.as_ref().is_some_and(|last| {
            equal_exact(&last.weights, &self.rows.w, reason) && equal_exact(&last.guides, guides, reason)
        });
        if is_there {
            return Ok(());
        }
        // (the last one is dropped first: two of them are the most memory a fill takes)
        self.decomposed = None;
        let layout = Layout::Scalar { band: self.k0.band() };
        let mut system = penalty_system(&self.k0, &[guides, &self.rows], self.f.grid, layout, 1.0, 0.0);
        system.factor().map_err(|_: SolveError| MeowFailure::Singular)?;
        self.decomposed = Some(Decomposed {
            weights: self.rows.w.clone(),
            guides: guides.clone(),
            system,
        });
        Ok(())
    }

    /// One pass: the energy of the fill less the reference, with the rows of the orders up to `upto`
    /// (`soft`: per sample and order the share of its weight its row has:
    /// less within a relief) and the guides' pull, solved for the three
    /// coordinates or for the height alone (into x). Add the position
    /// residuals and any fully held height derivatives' residuals to their targets
    /// until they meet the goal or exhaust this fit's correction budget.
    fn pass(
        &mut self,
        upto: usize,
        tg: &[[Vec3; 4]],
        soft: &[[f64; 4]],
        gr: &GuideRows,
        x: &mut [f64],
    ) -> Result<(), MeowFailure> {
        let (grid, n) = (self.f.grid, self.f.samples.len());
        for si in 0..n {
            let top = self.order_of(si, upto);
            for o in 0..4 {
                self.rows.w[4 * si + o] = if o <= top {
                    self.mu[si][o] * self.w[si] * soft[si][o]
                } else {
                    0.0
                };
            }
        }
        let normal = self.energy.height.then(|| self.f.dm.e1.cross(self.f.dm.e2));
        let gradient = self.gradient;
        if gradient {
            for si in 0..n {
                self.rows.w[4 * n + si] = self.rows.w[4 * si + 1];
            }
        }
        self.decompose(&gr.rows)?;
        let layout = Layout::Scalar { band: self.k0.band() };
        let k = &self.decomposed.as_ref().expect("just decomposed").system;
        let dimensions = if normal.is_some() { 1 } else { 3 };
        let coords = |p: &Vec3| {
            let components = normal.map_or([p.x, p.y, p.z], |n| [n.dot(*p), 0.0, 0.0]);
            components.into_iter().take(dimensions)
        };
        // (the unknowns are what the fill adds to the reference: so are the targets)
        let rows = &self.rows;
        let added = |rows: &Rows, row: usize, p: &Vec3| coords(&(*p - rows.point(grid, row, &self.reference)));
        let mut rim: Vec<f64> = Vec::with_capacity(5 * n * dimensions);
        for (si, t) in tg.iter().enumerate() {
            for (o, p) in t.iter().enumerate() {
                rim.extend(added(rows, 4 * si + o, p));
            }
        }
        let pulled =
            gr.p.iter()
                .enumerate()
                .flat_map(|(i, p)| added(&gr.rows, i, p))
                .collect();
        if gradient && let Some(axis) = normal {
            rim.extend(self.f.samples.iter().enumerate().map(|(si, s)| {
                let slope =
                    s.nb.map_or(0.0, |(_, _, nn)| self.f.dm.slope(v2(s.d.y, -s.d.x), nn, axis.dot(nn)));
                slope - axis.dot(rows.point(grid, 4 * n + si, &self.reference))
            }));
        }
        let mut targets = Targets::new(dimensions, vec![pulled, rim]);
        let goal = tol_of(self.f.size) * POSITION_GOAL;
        let limit = self.f.position_rounds;
        let y = {
            alm(
                k,
                &[&gr.rows, rows],
                grid,
                layout,
                1.0,
                limit + 1,
                &mut targets,
                &mut |round, y, t| {
                    if round == limit {
                        return false;
                    }
                    let mut worst: f64 = 0.0;
                    for si in 0..n {
                        let mut delta = [0.0; 3];
                        for (c, yc) in y.iter().enumerate() {
                            let row = 4 * si * dimensions + c;
                            delta[c] = t.t[1][row] - rows.value(grid, layout, 4 * si, yc);
                            t.mu[1][row] -= delta[c];
                        }
                        if gradient {
                            let held = self.order_of(si, upto);
                            // Only enforce derivatives held in full. Those in
                            // a corner relief remain soft through every round.
                            for (order, index) in [(1, 4 * si + 1), (1, 4 * n + si), (2, 4 * si + 2), (3, 4 * si + 3)] {
                                if order <= held
                                    && equal_exact(&soft[si][order], &1.0, "discrete choice of full or relieved weight")
                                {
                                    let error = t.t[1][index] - rows.value(grid, layout, index, &y[0]);
                                    t.mu[1][index] -= error;
                                }
                            }
                        }
                        worst = worst.max(Vec3::new(delta[0], delta[1], delta[2]).len());
                    }
                    worst > goal
                },
            )
        };
        if let Some(axis) = normal {
            for (i, height) in y[0].iter().enumerate() {
                for (c, up) in [axis.x, axis.y, axis.z].into_iter().enumerate() {
                    x[i * 3 + c] = self.reference[i * 3 + c] + up * height;
                }
            }
            return Ok(());
        }
        for (c, yc) in y.iter().enumerate() {
            for (i, v) in yc.iter().enumerate() {
                x[i * 3 + c] = self.reference[i * 3 + c] + *v;
            }
        }
        Ok(())
    }

    /// The vertices: per piece and end, how far the face beside the piece is
    /// from what the piece it meets there forces on the fill: the angle of
    /// the normals, the curvature's residual and its rate's (the latter two
    /// times the piece's length to their order less one). At a corner the
    /// edge met is a curve of the fill through the vertex: its direction,
    /// curvature and rate of it along its own course, against the face's
    /// along it. At a smooth joint (the chain running on) the edges force
    /// nothing: the face beside the piece met, where that asks for
    /// continuity, against this one's across the edge. (Not from the natural
    /// fill's normal there: at a smooth joint nothing holds that, and at a
    /// corner in one face it is that face's only within the fit.)
    fn misfits(&self) -> Vec<[[f64; 3]; 2]> {
        (0..self.chain.len())
            .map(|pi| {
                [false, true].map(|end| {
                    if self.sliver[pi] {
                        [0.0; 3]
                    } else {
                        self.misfit(pi, end)
                    }
                })
            })
            .collect()
    }

    fn misfit(&self, pi: usize, end: bool) -> [f64; 3] {
        let src = self.f.src;
        let Some((f, suv, nn)) = self.face_at(pi, end) else {
            return [0.0; 3];
        };
        let other = self.met_at(pi, end);
        let (own, met) = (self.edge_jet(pi, end), self.edge_jet(other, !end));
        let (Some(t_own), Some(t_met)) = (own[0].try_normalize(), met[0].try_normalize()) else {
            return [0.0; 3];
        };
        let surf = src.surface_of(f);
        let len = self.len[pi];
        if t_own.angle_to(t_met) > Policy::DEFAULT.joint_turn {
            // (the fill's normal there: square to both edges; about this
            // edge's direction off the face's by the angle the edge met
            // leaves the face's tangent plane at, seen along this edge)
            let w = nn.cross(t_own);
            let angle = atan2(t_met.dot(nn).abs(), t_met.dot(w).abs());
            let (z2, z3) = height_jet(surf, suv, tan(met[0], nn), tan(met[1], nn), nn);
            let l = met[0].len().max(1e-300);
            [
                angle,
                (met[1].dot(nn) - z2).abs() / (l * l) * len,
                (met[2].dot(nn) - z3).abs() / (l * l * l) * len * len,
            ]
        } else {
            let Some((fo, suvo, no)) = self.face_at(other, !end) else {
                return [0.0; 3];
            };
            if src.face_index(fo) == src.face_index(f) {
                return [0.0; 3];
            }
            let w = nn.cross(t_own);
            let (a, b) = (
                height_jet(surf, suv, w, Vec3::ZERO, nn),
                height_jet(src.surface_of(fo), suvo, tan(w, no), Vec3::ZERO, no),
            );
            // (the faces' normals the same way round, as their edges run)
            let same = if nn.dot(no) >= 0.0 { 1.0 } else { -1.0 };
            [
                acos(nn.dot(no).abs().min(1.0)),
                (a.0 - same * b.0).abs() * len,
                (a.1 - same * b.1).abs() * len * len,
            ]
        }
    }

    /// How wide the fill is across a piece whose fill has its edges on lines of the grid.
    fn width_across(&self, pi: usize) -> Option<f64> {
        let sample = self.f.samples.iter().find(|s| s.piece == pi)?;
        let along = axis_of(v2(sample.d.y, -sample.d.x));
        let (start, end) = self.f.grid.rectangle()[1 - along];
        self.f.aligned.then_some(end - start)
    }

    /// The reliefs of order j: per piece held to it a blend along the piece,
    /// 1 at a vertex where the continuity cannot hold up to it, 0 in full
    /// continuity (its two ends' lengths shares of the piece).
    fn reliefs(&self, j: usize, misfit: &[[[f64; 3]; 2]]) -> Vec<Option<Smooth>> {
        let chain = self.chain;
        let needs = |pi: usize, end: bool| -> bool {
            let m = misfit[pi][end as usize];
            m[0] > Policy::DEFAULT.fit_angle
                || (j >= 2 && m[1] > Policy::DEFAULT.fit_order)
                || (j >= 3 && m[2] > Policy::DEFAULT.fit_rate)
        };
        let g_of = |pi: usize| chain[pi].continuity.order();
        (0..chain.len())
            .map(|pi| {
                if g_of(pi) < j || self.face_at(pi, false).is_none() || self.sliver[pi] {
                    return None;
                }
                let len = &self.len;
                let width = self.width_across(pi);
                let mut wid = [0.0; 2];
                for (e, end) in [false, true].into_iter().enumerate() {
                    let other = self.met_at(pi, end);
                    // (the piece met there asking for this order where it cannot
                    // have it up to the vertex: both give way there)
                    let theirs = g_of(other) >= j && self.face_at(other, !end).is_some() && needs(other, !end);
                    let lref = width.map_or_else(
                        || root(len[pi] * len[other]),
                        |width| root(len[pi] * width).min(Policy::DEFAULT.relief_widths * width),
                    );
                    if needs(pi, end) {
                        wid[e] = (Policy::DEFAULT.relief * misfit[pi][e][0] * lref)
                            .max(Policy::DEFAULT.relief_min[j - 1] * lref)
                            / len[pi];
                    } else if theirs {
                        // (only the other piece's: a few spans, for the two to
                        // agree on the vertex's twist)
                        wid[e] = (Policy::DEFAULT.theirs_spans * self.spans[pi][e] / len[pi])
                            .min(Policy::DEFAULT.relief_min[j - 1] * lref / len[pi]);
                    }
                }
                let room = 1.0 - Policy::DEFAULT.relief_keep;
                if wid[0] + wid[1] > room {
                    let f = room / (wid[0] + wid[1]);
                    wid = [wid[0] * f, wid[1] * f];
                }
                let spans = ((len[pi] / self.spans[pi][2] * 1.5).round() as usize).max(8);
                Some(Smooth::of(spans, &|t| {
                    ((if wid[0] > 0.0 { ramp(t / wid[0]) } else { 0.0 })
                        + if wid[1] > 0.0 { ramp((1.0 - t) / wid[1]) } else { 0.0 })
                    .min(1.0)
                }))
            })
            .collect()
    }

    /// The first order: the pieces left apart along which the fill before
    /// lies over the face beside, back from the edge: a sheet's own edges
    /// filled tangent to it, the fill a copy lying on the sheet. Left apart a
    /// fill is tangent either way, and that way there: its derivative across
    /// is no folding back to be laid along the edge.
    fn lying_over(&self, x: &[f64]) -> Vec<bool> {
        let (chain, grid) = (self.chain, self.f.grid);
        let plane_n = self.f.dm.e1.cross(self.f.dm.e2);
        let mut lies = vec![(0.0, 0usize); chain.len()];
        for (si, s) in self.f.samples.iter().enumerate() {
            let (false, Some((_, _, nn))) = (chain[s.piece].joins || self.order_of(si, 1) < 1, s.nb) else {
                continue;
            };
            let Some((r, _)) = ribbon(self.f.src, &chain[s.piece], self.ts[si], plane_n) else {
                continue;
            };
            let s1 = self.rows.point(grid, 4 * si + 1, x);
            lies[s.piece].0 += tan(s1, nn).dot(r) / s1.len().max(1e-300);
            lies[s.piece].1 += 1;
        }
        lies.iter()
            .map(|&(sum, n)| n > 0 && sum < -Policy::DEFAULT.lay_over * n as f64)
            .collect()
    }

    /// Hold the height gradient and the higher normal derivatives in one pass.
    /// The transverse velocity in the tangent plane is fixed by its projection.
    /// Every derivative of higher order points along the height axis. At a
    /// corner the residual of a target blended towards the same unknown is
    /// the unblended residual times the remaining share of the target.
    fn height_targets(
        &self,
        j: usize,
        blend: &[Option<Smooth>],
        tg: &mut [[Vec3; 4]],
        soft: &mut [[f64; 4]],
        relieved: &mut [bool],
    ) {
        let dm = self.f.dm;
        let axis = dm.e1.cross(dm.e2);
        for (i, s) in self.f.samples.iter().enumerate() {
            if self.order_of(i, j) < j {
                continue;
            }
            let (Some((f, uv, n)), Some(bl)) = (s.nb, &blend[s.piece]) else {
                continue;
            };
            let projection = axis.dot(n);
            let slope = dm.slope(s.d, n, projection);
            let h = if j == 1 {
                slope
            } else {
                let velocity = dm.e1 * s.d.x + dm.e2 * s.d.y + axis * slope;
                let (second, third) = height_jet(self.f.src.surface_of(f), uv, velocity, tg[i][2], n);
                if j == 2 {
                    second / projection
                } else {
                    third / projection
                }
            };
            tg[i][j] = axis * h;
            let (b, reduced) = bl.relief(self.along[i]);
            if reduced {
                relieved[i] = true;
                soft[i][j] = Policy::DEFAULT.relief_weight * (1.0 - b) * (1.0 - b);
            }
        }
    }

    /// The targets of order j from the fill before (x): the derivative
    /// across laid (j = 1, `Laid`) or its part along the face's normal the
    /// face's term (2, 3), blended into the fill before's own within the
    /// reliefs (`blend`), where its row weighs `Policy::relief_weight`.
    #[allow(clippy::too_many_arguments)]
    fn targets(
        &self,
        j: usize,
        x: &[f64],
        blend: &[Option<Smooth>],
        laid: &Laid,
        tg: &mut [[Vec3; 4]],
        soft: &mut [[f64; 4]],
        z: &mut [(f64, f64)],
        relieved: &mut [bool],
    ) {
        let (src, grid, chain) = (self.f.src, self.f.grid, self.chain);
        let plane_n = self.f.dm.e1.cross(self.f.dm.e2);
        for (si, s) in self.f.samples.iter().enumerate() {
            if self.order_of(si, j) < j {
                continue;
            }
            let (Some((f, suv, nn)), Some(bl)) = (s.nb, &blend[s.piece]) else {
                continue;
            };
            let (s1, s2, s3) = (
                self.rows.point(grid, 4 * si + 1, x),
                self.rows.point(grid, 4 * si + 2, x),
                self.rows.point(grid, 4 * si + 3, x),
            );
            let (own, target) = match j {
                1 => {
                    let away = ribbon(src, &chain[s.piece], self.ts[si], plane_n)
                        .map(|r| if laid.over[s.piece] { -r.0 } else { r.0 });
                    (
                        s1,
                        lay(credible(laid.over_plane, self.f.dm, s1, nn, away, s.d), nn, away),
                    )
                }
                _ => {
                    let fresh = height_jet(src.surface_of(f), suv, tan(s1, nn), tan(s2, nn), nn);
                    if fresh.0.is_finite() && fresh.1.is_finite() {
                        z[si] = fresh;
                    }
                    if j == 2 {
                        (s2, tan(s2, nn) + nn * z[si].0)
                    } else {
                        (s3, tan(s3, nn) + nn * z[si].1)
                    }
                }
            };
            let (beta, reduced) = bl.relief(self.along[si]);
            if reduced {
                relieved[si] = true;
                soft[si][j] = Policy::DEFAULT.relief_weight;
            }
            tg[si][j] = target * (1.0 - beta) + own * beta;
        }
    }
}

impl Meow<'_> {
    /// The intervals across the sides held to a rate of the curvature that are too wide for it, as misses by how many
    /// times too wide: at each sample held in full (`soft`) the interval of the grid that holds it across its side.
    ///
    /// The fill takes the rate at the side and carries it on over the first interval, where nothing asks for it. What
    /// it lacks of it without being held to it (`x`, solved to the order before), at most the rate asked for, carries
    /// the curvature [`RATE_SWING`] of that times the interval too far, and back. The interval is as wide as keeps this
    /// within [`HIDDEN_SWING`] of the curvature asked for (`asked`: per sample the second and third derivative across),
    /// but no narrower than the length over which the lacking rate moves the surface by the tolerance: over a shorter
    /// one the sides do not say what they ask for.
    fn wide_beside_rates(&self, x: &[f64], asked: &[(f64, f64)], soft: &[[f64; 4]]) -> Vec<Miss> {
        let order = Continuity::G3.order();
        let samples = self.f.samples.iter().enumerate();
        samples
            .filter(|&(si, _)| {
                self.order_of(si, order) == order
                    && equal_exact(&soft[si][order], &1.0, "discrete choice of full or relieved weight")
            })
            .filter_map(|(si, s)| {
                let (_, _, normal) = s.nb?;
                let (curvature, rate) = asked[si];
                let own = self.rows.point(self.f.grid, 4 * si + order, x).dot(normal);
                let lacking = (rate - own).abs().min(rate.abs());
                let speed = self.rows.point(self.f.grid, 4 * si + 1, x).len2();
                let shown =
                    HIDDEN_SWING * curvature.abs().max(CONTINUITY_CURVATURE_FLOOR * speed) / (RATE_SWING * lacking);
                let told = cbrt(6.0 * self.f.tol / lacking);
                let axis = axis_of(s.d);
                let spans = self.f.spans;
                let (from, to) = spans.interval(axis, spans.holding(axis, if axis == 0 { s.uv.x } else { s.uv.y }));
                let by = (to - from) / shown.max(told);
                (by > 1.0).then_some(Miss { at: s.uv, axis, by })
            })
            .collect()
    }
}

/// How the first order's derivatives are laid: over the plane (`credible`),
/// and per piece whether it is laid lying over its face (`lying_over`).
struct Laid {
    over_plane: bool,
    over: Vec<bool>,
}

/// The fill before's derivative across an edge, laid into the face's
/// tangent plane: turned into it, not dropped onto it (its length would
/// fall with the angle between them, to nothing where the fill before
/// leaves the edge square to the face: walls standing round a gap, and the
/// fill folds flat inside them). As long as the arc of a circle over the
/// same chord that leaves it at that angle: the angle over its sine times
/// its own; where it stands square, along the face away from the edge
/// (`ribbon`).
fn lay(s1: Vec3, nn: Vec3, away: Option<Vec3>) -> Vec3 {
    let t1 = tan(s1, nn);
    let l = s1.len();
    if !(l > TINY) {
        return t1;
    }
    // (folding back over the face: its part along the edge only)
    let t1 = match away {
        Some(r) if t1.dot(r) < 0.0 => t1 - r * t1.dot(r),
        _ => t1,
    };
    let theta = acos((t1.len() / l).min(1.0));
    let dir = (t1 + away.unwrap_or(Vec3::ZERO) * (Policy::DEFAULT.lay_away * l * theta))
        .try_normalize()
        .unwrap_or(Vec3::ZERO);
    dir * (l * if theta > Policy::DEFAULT.arc_from {
        theta / sin(theta)
    } else {
        1.0
    })
}

/// The fill before's derivative across an edge as a chord the fill can be
/// an arc over (over a plane; `d` the domain's direction across): in the
/// section across the edge, the plane's direction across there and its
/// normal, the arc over a chord leaves the edge along the face and arrives
/// at its far end the other way about the chord, at twice the chord's
/// angle off the plane less the face's. Past square to the plane there
/// (past the face's own angle, where the face overhangs the fill) the chord
/// is none of a fill over the plane: its slope is taken where the arc
/// arrives square, its run over the plane kept.
fn credible(over_plane: bool, dm: &Domain, s1: Vec3, nn: Vec3, away: Option<Vec3>, d: Vec2) -> Vec3 {
    let (true, Some(r)) = (over_plane, away) else { return s1 };
    let plane_n = dm.e1.cross(dm.e2);
    let (across, along) = (dm.e1 * d.x + dm.e2 * d.y, dm.e1 * d.y - dm.e2 * d.x);
    // (the face's direction in the section, away from the edge)
    let Some(g) = nn.cross(along).try_normalize() else {
        return s1;
    };
    let g = if g.dot(r) < 0.0 { -g } else { g };
    let run = s1.dot(across);
    if !(run > 0.0) {
        return s1;
    }
    let (face, chord) = (atan2(g.dot(plane_n), g.dot(across)), atan2(s1.dot(plane_n), run));
    let square = std::f64::consts::FRAC_PI_2.max(face.abs());
    let far = 2.0 * chord - face;
    if far.abs() <= square {
        return s1;
    }
    across * run + plane_n * (run * pm_numerics::tan(0.5 * (face + far.clamp(-square, square))))
}

/// The guides' rows: per sample of a guide over the fill, the fill's basis
/// at its nearest point, its weight, and the guide's point (relative to the
/// domain's origin).
struct GuideRows {
    rows: Rows,
    p: Vec<Vec3>,
}

/// The guides' pull: samples along them (relative to the domain's origin),
/// each with the length of guide it stands for and its guide, their nearest
/// points of the fill, and per guide its weight per length.
struct Pull {
    /// How strongly the guides draw the fill, from 0 to 1.
    strength: f64,
    pts: Vec<(Vec3, f64, usize)>,
    feet: Vec<Vec2>,
    gmu: Vec<f64>,
}

impl Pull {
    /// The guides' samples, their nearest points of the natural fill x
    /// (first the nearest of a grid of its points) and their weights: by a
    /// guide's own length over the fill and the fourth power of the fill's
    /// width where it runs (twice its furthest from the edges, over the
    /// domain): what it takes to draw the fill a share of the way goes with
    /// that width's fourth power and is the same pull whatever the guide's
    /// length. So the strength means the same for a guide across a narrow
    /// ring and one along the middle of a wide patch.
    fn new(m: &Meow, guides: &Guides<'_>, area: f64, x: &[f64]) -> Pull {
        let (grid, dm, hs, poly) = (m.f.grid, m.f.dm, m.f.spans.shorter_base(), m.poly);
        let pts = guide_samples(guides, dm.o, Policy::DEFAULT.guide_spacing * hs);
        let strength = guides.strength.clamp(0.0, Policy::DEFAULT.guide_max);
        let pull = Policy::DEFAULT.guide_unit * strength / (1.0 - strength);
        let mut out = Pull {
            strength: guides.strength.clamp(0.0, 1.0),
            pts,
            feet: Vec::new(),
            gmu: Vec::new(),
        };
        if out.pts.is_empty() || !(pull > 0.0) {
            out.pts.clear();
            return out;
        }
        let [(u0, u1), (v0, v1)] = grid.rectangle();
        let net: Vec<(Vec2, Vec3)> = Pull::places(m)
            .map(|q| (q, grid.point(x, &grid.at(q, 0), 0, 0)))
            .collect();
        out.feet = out
            .pts
            .iter()
            .map(|&(p, _, _)| {
                net.iter()
                    .min_by(|a, b| a.1.dist2(p).total_cmp(&b.1.dist2(p)))
                    .map_or(v2(0.5 * (u0 + u1), 0.5 * (v0 + v1)), |n| n.0)
            })
            .collect();
        out.gmu = vec![1.0; guides.curves.len()];
        let _ = out.rows(m, x);
        let floor = (Policy::DEFAULT.guide_width_min * root(area)).max(2.0 * hs);
        out.gmu = guide_weights(&out.pts, guides.curves.len(), &out.feet, poly, floor, pull, m.energy);
        out
    }

    fn any(&self) -> bool {
        !self.pts.is_empty()
    }

    /// The places of an even net over the grid that lie in the fill, [`GUIDE_COARSE`] steps along each side.
    fn places(m: &Meow) -> impl Iterator<Item = Vec2> {
        let [(u0, u1), (v0, v1)] = m.f.grid.rectangle();
        let step = |from: f64, to: f64, i: usize| from + (to - from) * i as f64 / GUIDE_COARSE as f64;
        (0..=GUIDE_COARSE)
            .flat_map(move |i| (0..=GUIDE_COARSE).map(move |j| v2(step(u0, u1, i), step(v0, v1, j))))
            .filter(|&q| m.poly.contains(q))
    }

    /// The share, from 0 to 1, of the surface its sides span that the guides ask for: of the way from the fill `free`,
    /// whose energy counts from nothing, to the fill `whole`, whose energy counts from that surface, both without
    /// guides.
    ///
    /// It is the share at which the fill between the two lies nearest to the guides, in least squares over their
    /// length: 1 for a guide on `whole`, 0 for one on `free` or on the far side of it, which says that the fill is
    /// another surface than the one its sides span. The guides decide by their strength; the rest of the decision is
    /// for the whole surface. They decide nothing where the two fills pass them at one distance ([`GUIDE_TELLS`]). So
    /// the share follows the guides, their strength and the boundary without a jump.
    ///
    /// # Cost
    /// Two points of a net per sample of the guides and per place of [`Pull::places`].
    fn share_asked(&self, m: &Meow, free: &[f64], whole: &[f64]) -> f64 {
        let grid = m.f.grid;
        let between = |q: Vec2| {
            let at = grid.at(q, 0);
            let from = grid.point(free, &at, 0, 0);
            (from, grid.point(whole, &at, 0, 0) - from)
        };
        let (mut asked, mut apart, mut length) = (0.0, 0.0, 0.0);
        for (&(p, w, _), &q) in self.pts.iter().zip(&self.feet).filter(|&(_, &q)| m.poly.contains(q)) {
            let (from, way) = between(q);
            asked += w * (p - from).dot(way);
            apart += w * way.dot(way);
            length += w;
        }
        let over: Vec<f64> = Pull::places(m).map(|q| between(q).1).map(|way| way.dot(way)).collect();
        let mean = over.iter().sum::<f64>() / f64::max(over.len() as f64, 1.0);
        let silent = GUIDE_TELLS * GUIDE_TELLS * length * mean;
        if !(apart + silent > 0.0) {
            return 1.0;
        }
        let share = ((asked + silent) / (apart + silent)).clamp(0.0, 1.0);
        1.0 - self.strength * (1.0 - share)
    }

    /// The samples' nearest points of the fill x, from where they were; a
    /// sample whose nearest point is off the fill pulls nothing.
    fn rows(&mut self, m: &Meow, x: &[f64]) -> GuideRows {
        let grid = m.f.grid;
        let mut out = GuideRows {
            rows: Rows::new(grid.p),
            p: Vec::new(),
        };
        for (i, &(p, w, gi)) in self.pts.iter().enumerate() {
            let q = foot(grid, x, Vec3::ZERO, p, self.feet[i]);
            self.feet[i] = q;
            if m.poly.contains(q) {
                out.rows.push(&grid.at(q, 0), Op::Value, Vec3::ZERO, w * self.gmu[gi]);
                out.p.push(p);
            }
        }
        out
    }
}

/// Points of a fill's guide net per side, the guides' samples' first
/// nearest points among them.
const GUIDE_COARSE: usize = 40;

/// Samples along guides, `spacing` apart (8 to 4000 per guide): each
/// (relative to `o`), the length of guide it stands for, and its guide.
pub(super) fn guide_samples(guides: &Guides<'_>, o: Vec3, spacing: f64) -> Vec<(Vec3, f64, usize)> {
    let mut pts = Vec::new();
    if !guides.any() {
        return pts;
    }
    for (gi, g) in guides.curves.iter().enumerate() {
        let (a, b) = (g.t0.min(g.t1), g.t0.max(g.t1));
        let len = g.curve.length(a, b).unwrap_or(0.0);
        if !(len > 0.0) {
            continue;
        }
        let m = ((len / spacing).ceil() as usize).clamp(8, 4000);
        for i in 0..m {
            let t = a + (b - a) * (i as f64 + 0.5) / m as f64;
            let d = g.curve.derivatives(t, 1);
            pts.push((d.at(0) - o, d.at(1).len() * (b - a) / m as f64, gi));
        }
    }
    pts
}

/// The width of the interval, in steps from one sample of a guide to the next, at which the search of the widest place
/// of the fill along the guide ([`widest_along`]) stops: a millionth of a step changes the pull of the guide, which
/// goes with the fourth power of the width, by a few millionths.
const WIDEST_RESOLUTION: f64 = 1e-6;

/// How far the way over the points `feet` gets from the edges of the fill `poly`: the largest distance of its points in
/// the fill from their nearest edge, between the points of `feet` too. So it does not depend on where the points lie on
/// the way, and changes with the way without a jump. 0 where none of them lies in the fill.
///
/// # Cost
/// The distance from the edges per point, and some forty more for each that is further from them than its neighbours.
pub(super) fn widest_along(poly: &Loops2, feet: &[Vec2]) -> f64 {
    let off: Vec<Option<f64>> = feet
        .iter()
        .map(|&q| poly.contains(q).then(|| poly.boundary_dist(q)))
        .collect();
    let mut widest = 0.0_f64;
    for (i, here) in off.iter().enumerate() {
        let Some(here) = *here else { continue };
        let before = i.checked_sub(1).and_then(|k| off[k]);
        let after = off.get(i + 1).copied().flatten();
        widest = widest.max(here);
        if before.is_some_and(|h| h > here) || after.is_some_and(|h| h > here) {
            continue;
        }
        let (from, to) = (
            if before.is_some() { -1.0 } else { 0.0 },
            if after.is_some() { 1.0 } else { 0.0 },
        );
        if from < to {
            let at = |s: f64| {
                feet[i] + (feet[if s < 0.0 { i - 1 } else { (i + 1).min(feet.len() - 1) }] - feet[i]) * s.abs()
            };
            let (_, peak) = Extremum::maximize(|s| poly.boundary_dist(at(s)), from, to, WIDEST_RESOLUTION);
            widest = widest.max(peak);
        }
    }
    widest
}

/// Each guide's weight per length: `pull` over its length over the fill
/// and the fourth power of the fill's width where it runs, scaled by the stiffness of the fill. Both are at least
/// `floor`. The width is twice the furthest the guide gets from the edges of the fill `poly` ([`widest_along`]), with
/// `feet` the nearest points of the fill to the samples `pts`, which come guide by guide.
fn guide_weights(
    pts: &[(Vec3, f64, usize)],
    guides: usize,
    feet: &[Vec2],
    poly: &Loops2,
    floor: f64,
    pull: f64,
    energy: FairingEnergy,
) -> Vec<f64> {
    (0..guides)
        .map(|gi| {
            let own: Vec<(f64, Vec2)> = pts
                .iter()
                .zip(feet)
                .filter(|(p, _)| p.2 == gi)
                .map(|(p, &q)| (p.1, q))
                .collect();
            let len: f64 = own.iter().filter(|(_, q)| poly.contains(*q)).map(|(w, _)| w).sum();
            let feet: Vec<Vec2> = own.iter().map(|&(_, q)| q).collect();
            let width = (2.0 * widest_along(poly, &feet)).max(floor);
            if len > 0.0 {
                pull * energy.stiffness_ratio(std::f64::consts::PI / width) / (len.max(floor) * powi(width, 4))
            } else {
                0.0
            }
        })
        .collect()
}

/// Weights of the squared derivatives of order two and one relative to order three.
/// Only a position fill over a plane with a reflex corner has tension and solves for
/// height alone. The projected coordinates then stay affine under the tension.
#[derive(Clone, Copy)]
struct FairingEnergy {
    plate: f64,
    tension: f64,
    natural: f64,
    height: bool,
}

impl Setup<'_> {
    /// A corner turning away from the interior forces the Surface to leave the rim
    /// on the outer side of the two tangent rays. Check that the fill has a single
    /// plane domain without a projection kink at a held slope.
    pub(super) fn turns_outward(&self) -> bool {
        use pm_numerics::{ANGULAR_RESOLUTION, Comparison, classify, compare_with_tolerance};
        (self.top == Continuity::G0 || self.kinks.is_empty())
            && matches!(self.over, Over::Plane)
            && self.loops.len() == 1
            && self.chain.iter().enumerate().any(|(i, a)| {
                let b = &self.chain[self.next[i]];
                let incoming = a.along(self.src, range(self.src, a).1);
                let outgoing = b.along(self.src, range(self.src, b).0);
                let turn = incoming.angle_to(outgoing);
                let sign = self.dm.direction(incoming).cross(self.dm.direction(outgoing));
                compare_with_tolerance(turn, Policy::DEFAULT.corner_turn, ANGULAR_RESOLUTION) == Comparison::Greater
                    && classify(sign, ANGULAR_RESOLUTION) == Comparison::Less
            })
    }
}

impl FairingEnergy {
    /// Weights for a patch with this projected area. With tension the slope imposed
    /// by a reflex corner decays over a base span.
    fn new(height: bool, area: f64) -> Self {
        let natural = Policy::DEFAULT.plate / area;
        // At the nominal span h = sqrt(area) / SPANS_START, the ratio of bending to
        // variation is the natural ratio at the patch scale. Tension equals bending there.
        let spans = (SPANS_START * SPANS_START) as f64;
        let plate = if height { natural * spans } else { natural };
        let tension = if height { plate * spans / area } else { 0.0 };
        Self {
            plate,
            tension,
            natural,
            height,
        }
    }

    /// Ratio to the natural fill's stiffness at angular wavenumber `k`. Boundary
    /// penalties follow the local inverse span, guide pulls a half wave across
    /// the width available to the guide.
    fn stiffness_ratio(self, k: f64) -> f64 {
        if !self.height {
            return 1.0;
        }
        let k2 = k * k;
        (k2 * (k2 + self.plate) + self.tension) / (k2 * (k2 + self.natural))
    }
}

/// meowNURBS's energy over the grid: the third derivatives, the plate's share of
/// the second and the tension on the first. Gauss points per cell, inside the domain in full, outside at
/// `Policy::outside_meow`.
///
/// It is 0 for an even slope only, which the positions along a closed chain determine: with their rows the system is
/// definite.
fn meow_energy(grid: &Grid, poly: &Loops2, energy: FairingEnergy) -> Banded {
    let plate = energy.plate;
    let squares = [
        Square::of(3, 0, 1.0),
        Square::of(2, 1, 3.0),
        Square::of(1, 2, 3.0),
        Square::of(0, 3, 1.0),
        Square::of(2, 0, plate),
        Square::of(1, 1, 2.0 * plate),
        Square::of(0, 2, plate),
        Square::of(1, 0, energy.tension),
        Square::of(0, 1, energy.tension),
    ];
    energy_of(
        grid,
        poly,
        if energy.height {
            &squares
        } else {
            &squares[..squares.len() - 2]
        },
    )
}

/// The energy of a scalar field on the grid from the squares of its derivatives: Gauss points per cell, inside the domain
/// in full, outside at `Policy::outside_meow`.
fn energy_of(grid: &Grid, poly: &Loops2, squares: &[Square]) -> Banded {
    let tg = TensorGrid::new(grid, Rule::whole(grid.p, 3));
    let asm = Assembler::new(
        grid,
        &tg,
        None,
        &Region {
            inside: &|q| poly.contains(q),
            outside: Policy::DEFAULT.outside_meow,
            cut: None,
            by_centre: false,
        },
    );
    let layout = Layout::Scalar {
        band: grid.scalar_band(),
    };
    asm.energy(&Squares(squares), layout, Sum::PerCell)
}

#[cfg(test)]
#[path = "energy_tests.rs"]
mod energy_tests;
