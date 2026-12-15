//! The thin plate of one chain: the fill of least bending through a closed chain, the default fairing of the earlier
//! application's fill, rebuilt on the solver of meowNURBS (its domain, grid and least squares) with the rules and
//! thresholds of that application. The chain is projected onto its plane, as for meowNURBS (a chain of four corners that
//! its plane holds badly onto the rectangle of its sides), and one of three solvers fills it:
//!
//! | The chain and the faces beside | The fill |
//! |---|---|
//! | over its plane, without a kink, every face beside a piece held beyond position leaning on the plane: its normal at most `Policy::height_cos` off square to it | a height field over the plane: S = O + u e1 + v e2 + h N, the heights h of least thin-plate energy, its rows met in least squares by their tolerances ([`Plate::solve_height`]) |
//! | without a kink, every held piece's wall standing round the gap (`dome_walls`) | a dome: all three coordinates free, the derivative across each held edge prescribed as `Policy::dome_rise` times the wall's direction, the energy of the order of the continuity plus one, its rows met exactly ([`Plate::solve_dome`]) |
//! | otherwise | the full plate: all three coordinates free, the plate's energy, its rows met exactly, each sample moved to its point's foot on the fill ([`Plate::solve_full`]) |
//!
//! The grid is refined as meowNURBS refines its own: from [`SPANS_START`] spans along the longer side, every knot
//! interval where the fill misses its edges by more than the tolerance (a height field or a dome also tangency by more
//! than `Policy::g1_tol`) is halved, with samples as fine as the intervals there, until it misses nowhere or the next
//! grid would take more work than the largest square one of [`SPANS_MAX`] spans ([`Plate::refine`]). The best grid's
//! fill is refused where it lies farther than `Policy::far_dev` of its size from its edges, misses tangency by more
//! than `Policy::g1_fail`, runs far off its edges' box, or, a dome, folds its parameters over the chain's box.
//!
//! Near a corner of the chain whose faces differ the fill is held in position only, near any vertex at most in
//! tangency ([`Plate::samples`]).

#![cfg_attr(
    dylint_lib = "float_comparison",
    allow(
        float_comparison,
        reason = "the earlier application's thin plate rebuilt on the ported solver, to be brought to the three-valued \
                  comparisons with it"
    )
)]

use super::domain::{corners_of, fill_plane, four_sides, kinks_of, polys_of};
use super::dome::{dome_walls, ribbon};
use super::spline_ls::{
    Assembler, Grid, Layout, Op, Region, Rows, Rule, Square, Squares, Sum, Targets, TensorGrid, alm, diag_mean,
    penalty_system,
};
use super::support::{Banded, MAX_DERS, MAX_ORDER, V3, ders_basis_funs, powi, root};
use super::*;

/// Rounds of parameter correction of the full plate at most. The earlier fill's value.
const CORRECTIONS: usize = 6;

/// Rounds of the multipliers at most, and of them per update of the G2 and G3 targets of the full plate.
const ALM_ROUNDS: usize = 32;
const JET_EVERY: usize = 4;

/// Rounds of the G2 and G3 targets of a height field per weight of its rows.
const JET_ROUNDS: usize = 12;

/// Sub-cells per side for a dome's energy in the cells its outline runs through, with at least this many Gauss points
/// per side of each: the cells' own Gauss points and the chain's polygon skew the dome by the grid's directions.
const DOME_SUB: usize = 8;
const DOME_CUT_GAUSS: usize = 4;

/// Points of the domain's outline per side of a sub-cell ([`DOME_SUB`] per span of the first grid), along the chain:
/// every solver's energy is integrated inside the outline, which is then the domain to within a sub-cell's
/// quadrature; a coarser polygon cuts off a rim the rows hold and the energy does not. The earlier fill's dome.
const OUTLINE_PER_SUB_CELL: usize = 2;

/// Solves of a dome over which the targets of G3, taken from its own second derivatives, settle.
const DOME_G3_PASSES: usize = 3;

/// Points along a held piece, ends included less one, at which its face's lean on the plane is looked at.
const LEAN_SAMPLES: usize = 8;

/// Points per side of the net over which a dome's parameters are looked at for folds.
const REGULAR_NET: usize = 60;

/// A height field's rows: per row its kind (0 the position, 10 G1, 20 G2, 30 G3), sample, tolerance (in height over a
/// span to its order) and the face's normal against the plane's.
struct HeightRow {
    kind: usize,
    sample: usize,
    tol: f64,
    nn: f64,
}

/// A dome's row besides its terms: its kind (0 the position, 10 G1, 15 its shape, 20 G2, 30 G3), sample, target,
/// tolerance, whether it is met exactly (beside a joint in least squares), and the wall's direction at its sample.
struct DomeRow {
    kind: usize,
    sample: usize,
    target: f64,
    tol: f64,
    hard: bool,
    wall: Vec3,
}

/// The G2 and G3 targets: per sample the face's normal terms along the fill's derivatives across
/// ([`height_jet`]), whether set, and the derivatives' size when first set (the targets grow with them, and the surface
/// with the targets: they are taken at most twice that size).
struct Jets {
    z: Vec<(f64, f64)>,
    set: Vec<bool>,
    size: Vec<Option<(f64, f64)>>,
}

impl Jets {
    fn new(n: usize) -> Jets {
        Jets {
            z: vec![(0.0, 0.0); n],
            set: vec![false; n],
            size: vec![None; n],
        }
    }

    /// The faces' terms along the fill's current S_d and S_dd (control points x relative to the domain's origin),
    /// damped by `Policy::jet_damp` once set: the targets follow the surface they shape.
    fn update(&mut self, src: &MeowSource, samples: &[Sample], grid: &Grid, x: &[f64], size: f64) {
        for (si, s) in samples.iter().enumerate() {
            let Some((e, suv, nn)) = s.nb else { continue };
            if s.g < Continuity::G2 {
                continue;
            }
            let at = grid.at(s.uv, 3);
            let (sd, sdd) = (grid.along_point(x, &at, s.d, 1), grid.along_point(x, &at, s.d, 2));
            let (w, a) = (tan(sd, nn), tan(sdd, nn));
            let (lw, la) = *self.size[si].get_or_insert((w.len(), a.len()));
            let held = |v: Vec3, l: f64| {
                let n = v.len();
                if n > 2.0 * l && n > 0.0 { v * (2.0 * l / n) } else { v }
            };
            let fresh = height_jet(
                src.surface_of(e),
                suv,
                held(w, lw),
                held(a, la.max(lw * lw / size.max(TINY))),
                nn,
            );
            let z = &mut self.z[si];
            let fresh = if fresh.0.is_finite() && fresh.1.is_finite() {
                fresh
            } else {
                *z
            };
            *z = if self.set[si] {
                (
                    z.0 + (fresh.0 - z.0) * Policy::DEFAULT.jet_damp,
                    z.1 + (fresh.1 - z.1) * Policy::DEFAULT.jet_damp,
                )
            } else {
                fresh
            };
            self.set[si] = true;
        }
    }
}

/// A fill's setup for the thin plate: its chain's pieces in a row (each with its neighbours), points along them, its
/// size and tolerance; the domain (a plane, or the rectangle of a four-sided chain its plane holds badly), the chain's
/// outline over it ([`Plate::outline`] at the first grid's span, the rectangle itself), the grid's rectangle; the corners
/// (whose faces differ), the kinks, the pieces' starts; the degree, and which solver.
///
/// Invariant: `height` and `dome` are not both true; a dome has one chain over a plane without kinks. Established by
/// [`Plate::new`].
struct Plate<'a> {
    src: &'a MeowSource,
    chain: Vec<FillEdge>,
    next: Vec<usize>,
    size: f64,
    tol: f64,
    dm: Domain,
    sides: Option<Sides>,
    poly: Loops2,
    lo: Vec2,
    hi: Vec2,
    p: usize,
    corners: Vec<Vec2>,
    kinks: Vec<Vec2>,
    ends: Vec<Vec2>,
    height: bool,
    dome: bool,
}

/// The thin plate of the one chain of `loops` (see the module).
///
/// # Preconditions
/// One chain of at least one piece, running with the fill on its left about its outward side.
///
/// # Errors
/// [`MeowFailure::NoDomain`] where the chain folds over every plane and has not four corners; [`MeowFailure::Singular`]
/// where a system of the fill is singular; [`MeowFailure::ContinuityNotMet`] where the best grid's fill misses its
/// edges or their tangency or, a dome, folds; [`MeowFailure::Surface`] where its surface cannot be built.
///
/// # Cost
/// Per grid it refines through (up to about ten): a height field one banded factorization of the heights per weight of
/// its rows (up to six) and per round of its curvature targets; a dome one factorization of all three coordinates; the
/// full plate one per round of parameter correction (up to seven).
pub(super) fn plate_fill(src: &MeowSource, loops: &[Vec<FillEdge>]) -> Result<MeowFill, MeowFailure> {
    assert!(loops.len() == 1 && !loops[0].is_empty(), "a thin plate of one chain");
    let plate = Plate::new(src, loops)?;
    plate.refine()
}

impl<'a> Plate<'a> {
    fn new(src: &'a MeowSource, loops: &[Vec<FillEdge>]) -> Result<Plate<'a>, MeowFailure> {
        let (chain, prev, next) = chain_order(loops);
        let pts: Vec<Vec3> = chain
            .iter()
            .flat_map(|fe| {
                let (a, b) = range(src, fe);
                let c = src.curve(fe.edge);
                (0..CHAIN_SAMPLES).map(move |k| c.eval(a + (b - a) * k as f64 / CHAIN_SAMPLES as f64))
            })
            .collect();
        let size = diagonal(&pts).max(LINEAR_RESOLUTION);
        let tol = tol_of(size);
        let mut sides = four_sides(src, &chain, &prev, loops.len());
        let (domain, flat_best) = fill_plane(src, loops, &chain, &prev, &next, &pts, sides.is_some());
        // (a plane that holds the chain well is the better domain even for four sides: parameters near lengths across
        // the whole fill)
        if flat_best >= Policy::DEFAULT.tilt_when {
            sides = None;
        }
        let centre = pts.iter().fold(Vec3::ZERO, |s, &p| s + p) * (1.0 / pts.len() as f64);
        let dm = match (&sides, domain) {
            (_, Some(d)) => d,
            (Some(_), None) => Domain {
                o: centre,
                e1: Vec3::X,
                e2: Vec3::Y,
            },
            (None, None) => return Err(MeowFailure::NoDomain),
        };
        let top = chain.iter().map(|fe| fe.continuity).max().unwrap_or(Continuity::G0);
        // G2 and up need room for their derivatives
        let p = if top >= Continuity::G2 { 5 } else { 3 };
        let poly = match &sides {
            Some(sd) => Loops2::new(vec![vec![v2(0.0, 0.0), v2(sd.w, 0.0), v2(sd.w, sd.h), v2(0.0, sd.h)]]),
            None => polys_of(loops, &pts.iter().map(|&q| dm.at(q)).collect::<Vec<_>>()),
        };
        let mut plate = Plate {
            src,
            chain,
            next,
            size,
            tol,
            dm,
            sides,
            poly,
            lo: Vec2::ZERO,
            hi: Vec2::ZERO,
            p,
            corners: Vec::new(),
            kinks: Vec::new(),
            ends: Vec::new(),
            height: false,
            dome: false,
        };
        plate.place(&prev);
        Ok(plate)
    }

    /// The corners, kinks and pieces' starts over the domain, the solver (height field, dome), the grid's rectangle.
    fn place(&mut self, prev: &[usize]) {
        let (mut lo, mut hi) = (v2(f64::MAX, f64::MAX), v2(f64::MIN, f64::MIN));
        for q in self.poly.loops().iter().flatten() {
            lo = v2(lo.x.min(q.x), lo.y.min(q.y));
            hi = v2(hi.x.max(q.x), hi.y.max(q.y));
        }
        let pad = if self.sides.is_some() {
            v2(0.0, 0.0)
        } else {
            (hi - lo) * Policy::DEFAULT.pad + v2(self.tol, self.tol)
        };
        let (lo, hi) = (lo - pad, hi + pad);
        let src = self.src;
        self.corners = corners_of(src, &self.chain, prev, &|i, t| self.uv_at(i, t));
        let dm = self.dm;
        self.kinks = if self.sides.is_none() {
            kinks_of(src, &self.chain, prev, &|_, t| dm.direction(t), &|_, v| dm.at(v))
        } else {
            Vec::new()
        };
        self.ends = (0..self.chain.len())
            .map(|i| self.uv_at(i, range(src, &self.chain[i]).0))
            .collect();
        let nrm = dm.e1.cross(dm.e2);
        self.height = self.sides.is_none()
            && self.kinks.is_empty()
            && self
                .chain
                .iter()
                .filter(|fe| fe.continuity > Continuity::G0)
                .filter_map(|fe| src.beside(fe.edge).map(|b| (fe, b)))
                .all(|(fe, b)| {
                    let ed = &src.edges[fe.edge];
                    (0..=LEAN_SAMPLES).all(|i| {
                        let t = ed.t0 + (ed.t1 - ed.t0) * i as f64 / LEAN_SAMPLES as f64;
                        b.normal(b.pcurve.eval(t)).dot(nrm).abs() >= Policy::DEFAULT.height_cos
                    })
                });
        // (walls standing round the gap asked for tangency: a dome; it runs on down past its edges, room for it
        // there, the rectangle's clamped ends away from them)
        self.dome = !self.height && self.sides.is_none() && self.kinks.is_empty() && dome_walls(src, &self.chain, nrm);
        (self.lo, self.hi) = if self.dome {
            let reach = (hi - lo) * Policy::DEFAULT.dome_pad;
            (lo - reach, hi + reach)
        } else {
            (lo, hi)
        };
        if self.sides.is_none() {
            self.poly = self.outline(self.base_span());
        }
    }

    /// The domain's outline: per piece of the chain [`OUTLINE_PER_SUB_CELL`] points per side of a sub-cell of the span
    /// `hs` along its length, at least [`CHAIN_SAMPLES`], even in its parameter.
    fn outline(&self, hs: f64) -> Loops2 {
        let src = self.src;
        let per_span = (DOME_SUB * OUTLINE_PER_SUB_CELL) as f64;
        let points: Vec<Vec2> = self
            .chain
            .iter()
            .enumerate()
            .flat_map(|(pi, fe)| {
                let (a, b) = range(src, fe);
                let len = src.length(fe.edge, a, b);
                let m = ((len / hs * per_span).ceil() as usize).max(CHAIN_SAMPLES);
                (0..m).map(move |k| self.uv_at(pi, a + (b - a) * k as f64 / m as f64))
            })
            .collect();
        Loops2::new(vec![points])
    }

    /// The span of the first grid: the longer of its knot intervals, [`SPANS_START`] along the rectangle's longer side.
    fn base_span(&self) -> f64 {
        let (nu, nv) = self.dims(SPANS_START);
        ((self.hi.x - self.lo.x) / nu as f64).max((self.hi.y - self.lo.y) / nv as f64)
    }

    /// Piece pi's point at its parameter t over the domain.
    fn uv_at(&self, pi: usize, t: f64) -> Vec2 {
        match &self.sides {
            Some(sd) => sd.uv(pi, t),
            None => self.dm.at(self.src.curve(self.chain[pi].edge).eval(t)),
        }
    }

    /// The grid for a span count along the longer side.
    fn dims(&self, spans: usize) -> (usize, usize) {
        grid_dims(self.hi.x - self.lo.x, self.hi.y - self.lo.y, spans)
    }

    /// The fill on one grid by its solver, sampled by `spans`.
    fn solve(&self, grid: &Grid, spans: &Spans) -> Result<Solved, MeowFailure> {
        if self.dome {
            self.solve_dome(grid, spans)
        } else if self.height {
            self.solve_height(grid, spans)
        } else {
            // (over a rectangle the samples stay on their sides)
            let corrections = if self.sides.is_some() { 0 } else { CORRECTIONS };
            self.solve_full(grid, spans, corrections)
        }
    }

    /// Refined where the fill misses, as meowNURBS refines: from a grid of [`SPANS_START`] spans along the longer side,
    /// every knot interval that holds a point of an edge farther from the fill than the tolerance, or a sample where
    /// the fill is not tangent as asked, is halved along the axis the edge mainly runs along there, until it misses
    /// nowhere, the next grid would take more work to solve than the largest square grid of [`SPANS_MAX`] spans, or
    /// its system is singular: the best grid's fill, checked and built.
    fn refine(&self) -> Result<MeowFill, MeowFailure> {
        let (nu, nv) = self.dims(SPANS_START);
        let first = || Grid::new(self.p, (self.lo.x, self.hi.x), (self.lo.y, self.hi.y), nu, nv);
        let mut spans = Spans::new(self.base_span(), None);
        let largest = Grid::new(self.p, (0.0, 1.0), (0.0, 1.0), SPANS_MAX, SPANS_MAX).solve_work();
        let mut grid = first();
        let mut best: Option<(f64, Grid, Solved)> = None;
        loop {
            let out = match self.solve(&grid, &spans) {
                Ok(out) => out,
                // a finer grid whose system cannot be solved ends the refinement; the first one is the fill's failure
                Err(MeowFailure::Singular) if best.is_some() => break,
                Err(failure) => return Err(failure),
            };
            // (how far off its edges and their tangency, against the tolerances: the full plate meets tangency exactly)
            let miss = (out.dev / self.tol).max(if self.height || self.dome {
                out.g1 / Policy::DEFAULT.g1_tol
            } else {
                0.0
            });
            let mut marked: [Vec<(f64, f64)>; 2] = [Vec::new(), Vec::new()];
            for &(q, axis) in &out.missed {
                let interval = grid.interval(axis, if axis == 0 { q.x } else { q.y });
                if !marked[axis].contains(&interval) {
                    marked[axis].push(interval);
                }
            }
            if best.as_ref().is_none_or(|b| miss < b.0) {
                best = Some((miss, grid, out));
            }
            if marked.iter().all(Vec::is_empty) {
                break;
            }
            for (axis, intervals) in marked.into_iter().enumerate() {
                for interval in intervals {
                    spans.halve(axis, interval);
                }
            }
            grid = first().with_knots(&spans.knots(0), &spans.knots(1));
            if grid.solve_work() > largest {
                break;
            }
        }
        let (_, grid, out) = best.expect("the first grid is solved");
        self.accept(&grid, &out)
    }

    /// The best grid's fill checked and built: refused where a dome folds its parameters, or where it is far off its
    /// edges or not tangent where asked.
    fn accept(&self, grid: &Grid, out: &Solved) -> Result<MeowFill, MeowFailure> {
        let folded = self.dome && regular(grid, &out.x, &self.poly) < Policy::DEFAULT.dome_regular;
        if folded || out.dev > self.size * Policy::DEFAULT.far_dev || out.g1 > Policy::DEFAULT.g1_fail {
            return Err(MeowFailure::ContinuityNotMet);
        }
        build(self.src, &self.chain, &self.dm, &self.poly, self.tol, grid, out)
    }

    /// The boundary samples along the chain ([`samples_of`]: per span length, finer where the grid's intervals were
    /// halved), each with its edge parameter: held in position only within `Policy::corner_spans` spans of the first
    /// grid of a corner whose faces differ, at most in tangency that near any piece's start (curvature cannot match
    /// both sides of a vertex).
    fn samples(&self, spans: &Spans) -> (Vec<Sample>, Vec<f64>) {
        self.samples_with_ends(spans, &self.ends)
    }

    /// [`Plate::samples`] with `ends` in place of the pieces' starts: a dome holds G2 and up through the vertices where
    /// the chain runs on smoothly.
    fn samples_with_ends(&self, spans: &Spans, ends: &[Vec2]) -> (Vec<Sample>, Vec<f64>) {
        let (mut samples, ts, _) = samples_of(self.src, &self.chain, &|i, t| self.uv_at(i, t), spans);
        let reach = Policy::DEFAULT.corner_spans * spans.base;
        for s in &mut samples {
            let relaxed = self.corners.iter().any(|&q| q.dist(s.uv) < reach);
            let near_end = ends.iter().any(|&q| q.dist(s.uv) < reach);
            if relaxed {
                s.g = Continuity::G0;
                s.nb = None;
            } else if near_end {
                s.g = s.g.min(Continuity::G1);
            }
        }
        (samples, ts)
    }

    /// The edge length each sample stands for: its piece's over the piece's samples.
    fn sample_lengths(&self, samples: &[Sample]) -> Vec<f64> {
        let mut count = vec![0usize; self.chain.len()];
        for s in samples {
            count[s.piece] += 1;
        }
        let len: Vec<f64> = self
            .chain
            .iter()
            .map(|fe| {
                let (a, b) = range(self.src, fe);
                self.src.length(fe.edge, a, b)
            })
            .collect();
        samples
            .iter()
            .map(|s| len[s.piece] / count[s.piece].max(1) as f64)
            .collect()
    }

    /// The solved fill measured against its edges.
    fn finish(&self, grid: &Grid, x: Vec<f64>, samples: &[Sample], ts: &[f64]) -> Solved {
        finish(
            self.src,
            &self.chain,
            &self.next,
            &self.dm,
            grid,
            x,
            samples,
            ts,
            self.tol,
        )
    }

    // ----- the height field -----

    /// The fill as a height field over its plane: the control points stay at their Greville points in the plane and
    /// only their heights along its normal N are unknown, so the fill cannot fold, and the samples sit on the edges'
    /// projections. Every row is linear in the heights: with S_d = d + h_d N, G1 S_d · n = 0 is h_d = −(d · n) / (N · n),
    /// G2 S_dd · n = h_dd (N · n) the face's term, G3 likewise.
    ///
    /// The rows are met in least squares: each weighs the edge length its sample stands for over its tolerance squared
    /// (the position `tol`, the angle `Policy::g1_tol`, the curvature
    /// `Policy::g2_tol`, each wider by the face's slope), and their common weight against the energy grows tenfold
    /// while that brings them within their tolerances and keeps gaining. Data the splines cannot follow exactly (the
    /// tangent planes of faces beside an edge whose curvature jumps) then cost a little deviation there, not dents
    /// across the fill.
    fn solve_height(&self, grid: &Grid, spans: &Spans) -> Result<Solved, MeowFailure> {
        let hs = spans.base;
        let (samples, ts) = self.samples(spans);
        let n = grid.scalar_count();
        let nrm = self.dm.e1.cross(self.dm.e2);
        let ds = self.sample_lengths(&samples);
        let mut rows = Rows::new(grid.p);
        let mut meta: Vec<HeightRow> = Vec::new();
        for (si, s) in samples.iter().enumerate() {
            let at = grid.at(s.uv, 3);
            let w = ds[si];
            let mut push = |op: Op, w: f64, kind: usize, rtol: f64, nn: f64| {
                let ratio = self.tol / rtol;
                rows.push(&at, op, Vec3::X, w * ratio * ratio);
                meta.push(HeightRow {
                    kind,
                    sample: si,
                    tol: rtol,
                    nn,
                });
            };
            push(Op::Value, w, 0, self.tol, 1.0);
            let Some((_, _, fnrm)) = s.nb else { continue };
            let nn = nrm.dot(fnrm);
            // (a slope s's angle changes by ds / (1 + s²); the curvature's likewise)
            let slope = root((1.0 - nn * nn).max(0.0)) / nn.abs().max(1e-9);
            let lean = 1.0 + slope * slope;
            push(
                Op::Along {
                    d: s.d,
                    k: 1,
                    scale: hs,
                },
                w,
                10,
                Policy::DEFAULT.g1_tol * lean * hs,
                nn,
            );
            for k in 2..=s.g.order() {
                let weight = if k == 3 { w * Policy::DEFAULT.g3_weight } else { w };
                push(
                    Op::Along {
                        d: s.d,
                        k,
                        scale: powi(hs, k),
                    },
                    weight,
                    10 * k,
                    Policy::DEFAULT.g2_tol * lean * root(lean) * hs * hs,
                    nn,
                );
            }
        }
        let rows_diag = rows.diag_mean(&|r| rows.w[r], n);
        let target = |r: usize, z: &[(f64, f64)]| -> f64 {
            let m = &meta[r];
            let s = &samples[m.sample];
            match m.kind {
                0 => (s.p - self.dm.o).dot(nrm),
                10 => {
                    let (_, _, fnrm) = s.nb.expect("a face beside");
                    let world = self.dm.e1 * s.d.x + self.dm.e2 * s.d.y;
                    -world.dot(fnrm) / m.nn * hs
                }
                20 => z[m.sample].0 / m.nn * hs * hs,
                _ => z[m.sample].1 / m.nn * hs * hs * hs,
            }
        };
        // the energy: the plate inside the domain, a trace of it outside, and the net held outside the rim
        let k0 = {
            let whole = TensorGrid::new(grid, Rule::whole(grid.p + 1, 2));
            let inside = |q: Vec2| self.poly.contains(q);
            let asm = Assembler::new(
                grid,
                &whole,
                None,
                &Region {
                    inside: &inside,
                    outside: Policy::DEFAULT.outside,
                    cut: None,
                    by_centre: false,
                },
            );
            let mut k = Banded::new(n, (grid.p + 1) * grid.inner());
            asm.energy_into(&Squares(&Square::plate(1.0)), Sum::PerCell, &mut k);
            let over = over_domain_of(grid, &self.poly);
            outside_jumps(
                grid,
                &over,
                Policy::DEFAULT.outside_smooth * powi(hs, 2 * grid.p - 2),
                &mut k,
            );
            k
        };
        let layout = Layout::Scalar { band: k0.band() };
        let energy_diag = diag_mean(&k0);
        let base = energy_diag / rows_diag.max(1e-300);
        let curved = samples.iter().any(|s| s.g >= Continuity::G2);
        let mut jets = Jets::new(samples.len());
        let mut h = vec![0.0; n];
        let (mut last_worst, mut weight) = (f64::MAX, Policy::DEFAULT.weight_start);
        let (k, wgt) = loop {
            let wgt = weight * base;
            let rounds = if curved { JET_ROUNDS } else { 1 };
            let mut k = penalty_system(&k0, &[&rows], grid, layout, wgt, energy_diag * Policy::DEFAULT.tikhonov);
            k.factor().map_err(|_| MeowFailure::Singular)?;
            for round in 0..rounds {
                if curved && round > 0 {
                    jets.update(self.src, &samples, grid, &self.lift(grid, &h), self.size);
                }
                let mut r = vec![0.0; n];
                rows.add_rhs(grid, layout, wgt, &|i| target(i, &jets.z), &mut r);
                k.solve(&mut r);
                h = r;
            }
            // (the rows against their tolerances: all but the worst few, those of G3)
            let mut misses: Vec<f64> = (0..rows.len())
                .filter(|&r| meta[r].kind < 30)
                .map(|r| (rows.value(grid, layout, r, &h) - target(r, &jets.z)).abs() / meta[r].tol)
                .collect();
            misses.sort_by(f64::total_cmp);
            let quantile =
                ((misses.len() as f64 * Policy::DEFAULT.rows_met) as usize).min(misses.len().saturating_sub(1));
            let worst = misses.get(quantile).copied().unwrap_or(0.0);
            // (within the tolerances, or a heavier weight no longer gains)
            if worst <= 1.0 || worst > last_worst * Policy::DEFAULT.weight_gain || weight >= Policy::DEFAULT.weight_max
            {
                break (k, wgt);
            }
            last_worst = worst;
            weight *= 10.0;
        };
        // (the positions met by their multipliers, as by meowNURBS, the targets of the other rows as they settled)
        let goal = self.tol * POSITION_GOAL;
        let mut targets = Targets::new(1, vec![(0..rows.len()).map(|r| target(r, &jets.z)).collect()]);
        let met = alm(
            &k,
            &[&rows],
            grid,
            layout,
            wgt,
            POSITION_ROUNDS + 1,
            &mut targets,
            &mut |round, y, t| {
                if round == POSITION_ROUNDS {
                    return false;
                }
                let mut worst: f64 = 0.0;
                for r in (0..meta.len()).filter(|&r| meta[r].kind == 0) {
                    let d = t.t[0][r] - rows.value(grid, layout, r, &y[0]);
                    t.mu[0][r] -= d;
                    worst = worst.max(d.abs());
                }
                worst > goal
            },
        );
        h.clone_from(&met[0]);
        Ok(self.finish(grid, self.lift(grid, &h), &samples, &ts))
    }

    /// The fill in space from the heights (relative to the plane's origin): the control points at their Greville points
    /// in the plane.
    fn lift(&self, grid: &Grid, h: &[f64]) -> Vec<f64> {
        let nrm = self.dm.e1.cross(self.dm.e2);
        let mut x = vec![0.0; grid.unknowns()];
        for iu in 0..grid.cu {
            for iv in 0..grid.cv {
                let q = self.dm.e1 * greville(&grid.ku, grid.p, iu)
                    + self.dm.e2 * greville(&grid.kv, grid.p, iv)
                    + nrm * h[grid.at_scalar(iu, iv)];
                let i = grid.idx(iu, iv, 0);
                x[i..i + 3].copy_from_slice(&[q.x, q.y, q.z]);
            }
        }
        x
    }

    // ----- the dome -----

    /// The fill as a dome over walls standing round the gap: the derivative across each held edge prescribed, not only
    /// its tangent plane, as in transfinite patches. All coordinates free, with rows at each sample: the position;
    /// G1 S_d · n = 0; its shape S_d · r = m and S_d · (n × r) = 0 (r the wall's direction away from the edge,
    /// m = `Policy::dome_rise`: the fill leaves the edge along the wall, over steep walls its speed over the plane there
    /// all but zero, and the energy closes it over the top); G2 S_dd · n = II(m r, m r); G3 S_ddd · n the wall's
    /// third-order term along the fill's own S_dd, iterated. The rows are met exactly (a smooth ribbon is consistent
    /// data), but beside a joint of the chain, where the fill's second derivative along the rim jumps with the rim's
    /// curvature and they are met in least squares. The energy is of the order the continuity asks for plus one, so
    /// that its minimizer takes as many conditions at the rim (the plate for G1: a disc's dome is then the plate's own
    /// polynomial), integrated over sub-cells along a fine outline of the domain. The plane's parameters fold at the rim:
    /// no parameter correction, the samples stay on the edges' projections.
    fn solve_dome(&self, grid: &Grid, spans: &Spans) -> Result<Solved, MeowFailure> {
        let hs = spans.base;
        let n = grid.unknowns();
        let top = self
            .chain
            .iter()
            .map(|fe| fe.continuity)
            .max()
            .unwrap_or(Continuity::G0);
        let k0 = dome_energy(grid, &self.poly, top.order().max(1) + 1);
        let energy_diag = diag_mean(&k0);
        let joints = self.dome_joints();
        let (samples, ts) = self.samples_with_ends(spans, &joints);
        let (rows, mut meta) = self.dome_rows(grid, hs, &samples, &ts, &joints);
        let base = energy_diag / rows.diag_mean(&|r| rows.w[r], n).max(1e-300);
        let wgt = Policy::DEFAULT.dome_penalty * base;
        let mut k = penalty_system(
            &k0,
            &[&rows],
            grid,
            Layout::Coupled,
            wgt,
            energy_diag * Policy::DEFAULT.tikhonov,
        );
        k.factor().map_err(|_| MeowFailure::Singular)?;
        let mut x = vec![0.0; n];
        for pass in 0..if top >= Continuity::G3 { DOME_G3_PASSES } else { 1 } {
            if pass > 0 {
                self.dome_g3_targets(grid, hs, &samples, &x, &mut meta);
            }
            x = dome_alm(grid, &k, &rows, &meta, wgt);
        }
        Ok(self.finish(grid, x, &samples, &ts))
    }

    /// A dome's rows at its samples (see [`Plate::solve_dome`]): each weighs the edge length its sample stands for over
    /// its tolerance squared, a joint's neighbours less.
    fn dome_rows(&self, grid: &Grid, hs: f64, samples: &[Sample], ts: &[f64], joints: &[Vec2]) -> (Rows, Vec<DomeRow>) {
        let nrm = self.dm.e1.cross(self.dm.e2);
        let (tol, m) = (self.tol, Policy::DEFAULT.dome_rise);
        let tol2 = Policy::DEFAULT.g2_tol.min(Policy::DEFAULT.dome_g2 / self.size);
        let ds = self.sample_lengths(samples);
        let mut rows = Rows::new(grid.p);
        let mut meta = Vec::new();
        for (si, s) in samples.iter().enumerate() {
            let at = grid.at(s.uv, 3);
            // (beside a joint, where the curvature jumps: met in least squares, fading in)
            let near = joints
                .iter()
                .map(|&q| q.dist(s.uv) / (Policy::DEFAULT.dome_joint_spans * hs))
                .fold(f64::MAX, f64::min);
            let hard = near >= 1.0;
            let w = ds[si]
                * if hard {
                    1.0
                } else {
                    Policy::DEFAULT.dome_joint_weight.max(near * near)
                };
            let mut push = |op: Op, dir: Vec3, kind: usize, target: f64, rtol: f64, wall: Vec3| {
                let ratio = tol / rtol;
                rows.push(&at, op, dir, w * ratio * ratio);
                meta.push(DomeRow {
                    kind,
                    sample: si,
                    target,
                    tol: rtol,
                    hard,
                    wall,
                });
            };
            for (c, e) in [Vec3::X, Vec3::Y, Vec3::Z].into_iter().enumerate() {
                push(Op::Value, e, 0, (s.p - self.dm.o)[c], tol, Vec3::ZERO);
            }
            let Some((e, suv, fnrm)) = s.nb else { continue };
            let Some((r, _)) = ribbon(self.src, &self.chain[s.piece], ts[si], nrm) else {
                continue;
            };
            let r = (r - fnrm * r.dot(fnrm)).normalize();
            let d1 = Op::Along {
                d: s.d,
                k: 1,
                scale: hs,
            };
            push(d1, fnrm, 10, 0.0, Policy::DEFAULT.g1_tol * m * hs, r);
            push(d1, r, 15, m * hs, Policy::DEFAULT.dome_shape * m * hs, r);
            push(d1, fnrm.cross(r), 15, 0.0, Policy::DEFAULT.dome_shape * m * hs, r);
            if s.g >= Continuity::G2 {
                let jet = height_jet(self.src.surface_of(e), suv, r * m, Vec3::ZERO, fnrm);
                let z2 = if jet.0.is_finite() { jet.0 } else { 0.0 };
                push(
                    Op::Along {
                        d: s.d,
                        k: 2,
                        scale: hs * hs,
                    },
                    fnrm,
                    20,
                    z2 * hs * hs,
                    tol2 * m * m * hs * hs,
                    r,
                );
            }
            if s.g >= Continuity::G3 {
                let jet = height_jet(self.src.surface_of(e), suv, r * m, Vec3::ZERO, fnrm);
                let z3 = if jet.1.is_finite() { jet.1 } else { 0.0 };
                push(
                    Op::Along {
                        d: s.d,
                        k: 3,
                        scale: hs * hs * hs,
                    },
                    fnrm,
                    30,
                    z3 * hs * hs * hs,
                    tol2 / self.size * m * m * m * hs * hs * hs,
                    r,
                );
            }
        }
        (rows, meta)
    }

    /// A dome's G3 targets from its own S_dd (control points x): the wall's third-order term along the ribbon and that
    /// S_dd's part along the wall.
    fn dome_g3_targets(&self, grid: &Grid, hs: f64, samples: &[Sample], x: &[f64], meta: &mut [DomeRow]) {
        for r in meta.iter_mut().filter(|r| r.kind == 30) {
            let s = &samples[r.sample];
            let Some((e, suv, fnrm)) = s.nb else { continue };
            let sdd = grid.along_point(x, &grid.at(s.uv, 3), s.d, 2);
            let jet = height_jet(
                self.src.surface_of(e),
                suv,
                r.wall * Policy::DEFAULT.dome_rise,
                sdd - fnrm * sdd.dot(fnrm),
                fnrm,
            );
            if jet.1.is_finite() {
                r.target = jet.1 * hs * hs * hs;
            }
        }
    }

    /// A dome's joints: of the pieces' starts, those where the chain turns (by `Policy::corner_angle` or more) or its
    /// curvature jumps by more than `Policy::dome_joint_kappa` of itself and one over the fill's size (where it runs on
    /// smoothly, from face to face or not, G2 and up hold too).
    fn dome_joints(&self) -> Vec<Vec2> {
        let src = self.src;
        let n = self.chain.len();
        (0..n)
            .filter(|&i| {
                let Some(j) = (0..n).find(|&j| self.next[j] == i) else {
                    return true;
                };
                let (before, after) = (src.chain_piece(&self.chain[j]), src.chain_piece(&self.chain[i]));
                let t_in = before.tangent_at(before.end_parameter());
                let t_out = after.tangent_at(after.start_parameter());
                let kappa = |piece: &pm_geometry::ChainPiece, t: f64| bend(piece, t).len();
                let (ka, kb) = (
                    kappa(&before, before.end_parameter()),
                    kappa(&after, after.start_parameter()),
                );
                t_in.angle(t_out) >= Policy::DEFAULT.corner_angle
                    || (ka - kb).abs() > Policy::DEFAULT.dome_joint_kappa * (ka.max(kb) + 1.0 / self.size)
            })
            .map(|i| self.ends[i])
            .collect()
    }

    // ----- the full plate -----

    /// The full plate (all three coordinates of its control points free): the plate's energy, rows at its samples (the
    /// position per coordinate, G1 to G3 across the edge along the face's normal) weighed `Policy::penalty` against it
    /// and met by their multipliers, and parameter correction (each sample at its point's foot on the fill) for up to
    /// `corrections` rounds. Held in position only, no row couples the coordinates: one system of a third of the
    /// unknowns, solved for each of them.
    fn solve_full(&self, grid: &Grid, spans: &Spans, corrections: usize) -> Result<Solved, MeowFailure> {
        let hs = spans.base;
        let n = grid.unknowns();
        let (mut samples, ts) = self.samples(spans);
        let free = samples.iter().all(|s| s.nb.is_none());
        let layout = if free {
            Layout::Scalar {
                band: grid.scalar_band(),
            }
        } else {
            Layout::Coupled
        };
        let k0 = plate_energy(grid, &self.poly, layout);
        let energy_diag = diag_mean(&k0);
        let goal = self.tol * FULL_GOAL;
        let mut jets = Jets::new(samples.len());
        let curved = samples.iter().any(|s| s.g >= Continuity::G2);
        let mut x = vec![0.0; n];
        for round in 0..=corrections {
            // (the G2 and G3 targets from a settled surface only: from the first round's after it settled with flat
            // targets, then once per round)
            if curved && round > 0 {
                jets.update(self.src, &samples, grid, &x, self.size);
            }
            let (rows, kinds) = if free {
                (self.position_rows(grid, hs, &samples), Vec::new())
            } else {
                self.plate_rows(grid, hs, &samples)
            };
            let wgt = Policy::DEFAULT.penalty * energy_diag / rows.diag_mean(&|_| 1.0, k0.n()).max(1e-300);
            let mut k = penalty_system(&k0, &[&rows], grid, layout, wgt, energy_diag * Policy::DEFAULT.tikhonov);
            k.factor().map_err(|_| MeowFailure::Singular)?;
            x = if free {
                self.plate_positions(grid, &k, &rows, wgt, goal, &samples)
            } else {
                self.plate_alm(
                    grid,
                    hs,
                    &k,
                    &rows,
                    &kinds,
                    wgt,
                    round == 0 && curved,
                    goal,
                    &samples,
                    &mut jets,
                )
            };
            if round == corrections {
                break;
            }
            // parameter correction: each sample at its point's foot on the fill; the domain is in lengths, moves below
            // the tolerance no longer matter
            if self.correct(grid, &x, &mut samples, hs) <= goal {
                break;
            }
        }
        Ok(self.finish(grid, x, &samples, &ts))
    }

    /// Whether a sample lies near a kink: within `Policy::kink_spans` spans of one.
    fn near_kink(&self, uv: Vec2, hs: f64) -> bool {
        self.kinks.iter().any(|&q| q.dist(uv) < Policy::DEFAULT.kink_spans * hs)
    }

    /// The full plate's rows at its samples: the position per coordinate; G1, G2, G3 along the face's normal, of the
    /// derivatives across the edge times the span to their order (a kink's neighbours light). Per row its kind (0 to 2
    /// the position's coordinates, 10 G1, 20 G2, 30 G3) and sample.
    fn plate_rows(&self, grid: &Grid, hs: f64, samples: &[Sample]) -> (Rows, Vec<(usize, usize)>) {
        let mut rows = Rows::new(grid.p);
        let mut kinds = Vec::new();
        for (si, s) in samples.iter().enumerate() {
            let at = grid.at(s.uv, 3);
            let w = if self.near_kink(s.uv, hs) {
                Policy::DEFAULT.kink_weight
            } else {
                1.0
            };
            for (c, e) in [Vec3::X, Vec3::Y, Vec3::Z].into_iter().enumerate() {
                rows.push(&at, Op::Value, e, w);
                kinds.push((c, si));
            }
            if let Some((_, _, nn)) = s.nb {
                for k in 1..=s.g.order() {
                    let weight = if k == 3 { w * Policy::DEFAULT.g3_weight } else { w };
                    rows.push(
                        &at,
                        Op::Along {
                            d: s.d,
                            k,
                            scale: powi(hs, k),
                        },
                        nn,
                        weight,
                    );
                    kinds.push((10 * k, si));
                }
            }
        }
        (rows, kinds)
    }

    /// A fill held in position only: a row per sample (a kink's neighbours light), the same for each coordinate.
    fn position_rows(&self, grid: &Grid, hs: f64, samples: &[Sample]) -> Rows {
        let mut rows = Rows::new(grid.p);
        for s in samples {
            let w = if self.near_kink(s.uv, hs) {
                Policy::DEFAULT.kink_weight
            } else {
                1.0
            };
            rows.push(&grid.at(s.uv, 0), Op::Value, Vec3::X, w);
        }
        rows
    }

    /// The full plate's rows met by their multipliers on the factored system k (rows at weight `wgt` times their own):
    /// each round the position and G1 rows' residuals added to their multipliers (the G2 and G3 targets move with the
    /// surface), until the worst of them (but a kink's neighbours) is within `goal` or no longer improves by
    /// `Policy::alm_stall`, after the G2 and G3 targets settled (`first`: the first round, which sets them from the
    /// surface after [`JET_EVERY`] rounds of flat ones).
    fn plate_alm(
        &self,
        grid: &Grid,
        hs: f64,
        k: &Banded,
        rows: &Rows,
        kinds: &[(usize, usize)],
        wgt: f64,
        first: bool,
        goal: f64,
        samples: &[Sample],
        jets: &mut Jets,
    ) -> Vec<f64> {
        let target = |r: usize, z: &[(f64, f64)]| -> f64 {
            let (kind, si) = kinds[r];
            match kind {
                c @ 0..=2 => (samples[si].p - self.dm.o)[c],
                20 => z[si].0 * hs * hs,
                30 => z[si].1 * hs * hs * hs,
                _ => 0.0,
            }
        };
        let mut tg = Targets::new(1, vec![(0..rows.len()).map(|r| target(r, &jets.z)).collect()]);
        let curved = samples.iter().any(|s| s.g >= Continuity::G2);
        let mut last = f64::MAX;
        let mut x = alm(
            k,
            &[rows],
            grid,
            Layout::Coupled,
            wgt,
            ALM_ROUNDS,
            &mut tg,
            &mut |it, x, tg| {
                let mut worst: f64 = 0.0;
                for r in 0..rows.len() {
                    let res = rows.value(grid, Layout::Coupled, r, &x[0]) - tg.t[0][r];
                    // (multipliers for fixed targets only)
                    if kinds[r].0 < 20 {
                        tg.mu[0][r] += res;
                        if rows.w[r] >= 1.0 {
                            worst = worst.max(res.abs());
                        }
                    }
                }
                let settled = !curved || it >= 3 * JET_EVERY;
                if settled && (worst <= goal || worst > last * Policy::DEFAULT.alm_stall) {
                    return false;
                }
                last = worst;
                if curved && first && it + 1 == JET_EVERY {
                    jets.update(self.src, samples, grid, &x[0], self.size);
                    for r in (0..rows.len()).filter(|&r| kinds[r].0 >= 20) {
                        tg.t[0][r] = target(r, &jets.z);
                    }
                }
                true
            },
        );
        x.swap_remove(0)
    }

    /// [`Plate::plate_alm`] of a fill held in position only, on the factored system k of one coordinate: the three
    /// coordinates' right-hand sides each round, the positions' residuals added to their multipliers until the worst
    /// (but a kink's neighbours) is within `goal` or no longer improves. The fill's control points (three coordinates
    /// each).
    fn plate_positions(
        &self,
        grid: &Grid,
        k: &Banded,
        rows: &Rows,
        wgt: f64,
        goal: f64,
        samples: &[Sample],
    ) -> Vec<f64> {
        let layout = Layout::Scalar { band: k.band() };
        let mut tg = Targets::new(
            3,
            vec![
                samples
                    .iter()
                    .flat_map(|s| (0..3).map(move |c| (s.p - self.dm.o)[c]))
                    .collect(),
            ],
        );
        let mut last = f64::MAX;
        let cols = alm(k, &[rows], grid, layout, wgt, ALM_ROUNDS, &mut tg, &mut |_, x, tg| {
            let mut worst: f64 = 0.0;
            for r in 0..rows.len() {
                for (c, xc) in x.iter().enumerate() {
                    let res = rows.value(grid, layout, r, xc) - tg.t[0][3 * r + c];
                    tg.mu[0][3 * r + c] += res;
                    if rows.w[r] >= 1.0 {
                        worst = worst.max(res.abs());
                    }
                }
            }
            if worst <= goal || worst > last * Policy::DEFAULT.alm_stall {
                return false;
            }
            last = worst;
            true
        });
        (0..k.n())
            .flat_map(|i| (0..3).map(move |c| (i, c)))
            .map(|(i, c)| cols[c][i])
            .collect()
    }

    /// Parameter correction: each sample moved to its point's foot on the fill (control points x), `Policy::correct_reach`
    /// of a span at most (far feet come from a fill not yet settled), a kink's neighbours over-relaxed by
    /// `Policy::kink_relax` (they converge slowly); how far the samples moved at most.
    fn correct(&self, grid: &Grid, x: &[f64], samples: &mut [Sample], hs: f64) -> f64 {
        let mut moved: f64 = 0.0;
        for s in samples.iter_mut() {
            let q = foot(grid, x, self.dm.o, s.p, s.uv);
            let reach = Policy::DEFAULT.correct_reach * hs;
            let q = if q.dist(s.uv) > reach {
                s.uv + (q - s.uv) * (reach / q.dist(s.uv))
            } else {
                q
            };
            moved = moved.max(q.dist(s.uv));
            s.uv = if self.near_kink(s.uv, hs) {
                s.uv + (q - s.uv) * Policy::DEFAULT.kink_relax
            } else {
                q
            };
        }
        moved
    }
}

/// The full plate's multipliers are settled where the rows lie within this share of the fill's tolerance. The earlier
/// fill's value.
const FULL_GOAL: f64 = 0.05;

/// The curvature vector of a piece at its parameter t: the part of the second derivative square to the tangent over
/// the speed squared, the same whichever way the piece runs; zero where the curve stands still.
fn bend(piece: &pm_geometry::ChainPiece, t: f64) -> Vec3 {
    let d = piece.curve.derivatives(t, 2);
    let (d1, d2) = (d.at(1), d.at(2));
    let speed2 = d1.dot(d1);
    match d1.normalized() {
        Some(tangent) => (d2 - tangent * d2.dot(tangent)) * (1.0 / speed2),
        None => Vec3::ZERO,
    }
}

/// The Greville point of control point i of a clamped knot vector of degree p: the mean of its p inner knots.
fn greville(knots: &[f64], p: usize, i: usize) -> f64 {
    (1..=p).map(|m| knots[i + m]).sum::<f64>() / p as f64
}

/// The control points of a grid over the domain (their Greville points inside the rim), indexed iu · cv + iv.
fn over_domain_of(grid: &Grid, poly: &Loops2) -> Vec<bool> {
    (0..grid.cu * grid.cv)
        .map(|k| {
            poly.contains(v2(
                greville(&grid.ku, grid.p, k / grid.cv),
                greville(&grid.kv, grid.p, k % grid.cv),
            ))
        })
        .collect()
}

/// The jumps of a height field's p-th derivative across its knot lines, squared and weighted w, added to k for every
/// row of p + 2 control points reaching outside the rim (`over`: the control points over the domain, iu · cv + iv): the
/// net runs on over the rim as the polynomial it is inside. Degree 5 (for G2 and up) is left as it is: its highest
/// derivative is not among the basis's.
fn outside_jumps(grid: &Grid, over: &[bool], w: f64, k: &mut Banded) {
    let p = grid.p;
    if p > MAX_DERS {
        return;
    }
    for along_u in [true, false] {
        let (kn, cn, co) = if along_u {
            (&grid.ku, grid.cu, grid.cv)
        } else {
            (&grid.kv, grid.cv, grid.cu)
        };
        // (the derivative on a span: constant)
        let top = |sp: usize| -> [f64; MAX_ORDER] {
            let mut d = [[0.0; MAX_ORDER]; MAX_DERS + 1];
            ders_basis_funs(sp, 0.5 * (kn[sp] + kn[sp + 1]), p, p, kn, &mut d);
            d[p]
        };
        for sp in p..cn - 1 {
            let (lo, hi) = (top(sp), top(sp + 1));
            // (over the control points sp − p ..= sp + 1)
            let jump: Vec<f64> = (0..p + 2)
                .map(|i| if i > 0 { hi[i - 1] } else { 0.0 } - if i <= p { lo[i] } else { 0.0 })
                .collect();
            for o in 0..co {
                let at = |i: usize| if along_u { (sp - p + i, o) } else { (o, sp - p + i) };
                if (0..p + 2).all(|i| {
                    let (a, b) = at(i);
                    over[a * grid.cv + b]
                }) {
                    continue;
                }
                for x in 0..p + 2 {
                    for y in 0..=x {
                        let ((xa, xb), (ya, yb)) = (at(x), at(y));
                        k.add(grid.at_scalar(xa, xb), grid.at_scalar(ya, yb), w * jump[x] * jump[y]);
                    }
                }
            }
        }
    }
}

/// The plate's energy over the grid, in a layout: Gauss points per cell, inside the domain in full, outside it at
/// `Policy::outside`.
fn plate_energy(grid: &Grid, poly: &Loops2, layout: Layout) -> Banded {
    let tg = TensorGrid::new(grid, Rule::whole(grid.p + 1, 2));
    let inside = |q: Vec2| poly.contains(q);
    let asm = Assembler::new(
        grid,
        &tg,
        None,
        &Region {
            inside: &inside,
            outside: Policy::DEFAULT.outside,
            cut: None,
            by_centre: false,
        },
    );
    asm.energy(&Squares(&Square::plate(1.0)), layout, Sum::PerPoint)
}

/// A dome's energy over the grid: the derivatives of `order` squared, inside `outline` in full, outside at
/// `Policy::outside`; integrated over [`DOME_SUB`] sub-cells per side where the outline runs through a cell, Gauss
/// points exact for the integrand elsewhere; the fourth derivatives as central differences of the third (exact within
/// a span of the quintics G3 uses).
fn dome_energy(grid: &Grid, outline: &Loops2, order: usize) -> Banded {
    let p = grid.p;
    let rule = |points: usize, pieces: usize, cell_ends: bool| Rule {
        points,
        pieces,
        cell_ends,
        ders: order,
        step: Policy::DEFAULT.dome_fourth_step,
    };
    let whole = TensorGrid::new(grid, rule((p + 1).saturating_sub(order).max(1), 1, true));
    let cut = TensorGrid::new(
        grid,
        rule((p + 1).saturating_sub(order).max(DOME_CUT_GAUSS), DOME_SUB, false),
    );
    let cut_test = |a: (f64, f64), b: (f64, f64)| sub_cells(outline, a, b) > 1;
    let inside = |q: Vec2| outline.contains(q);
    let asm = Assembler::new(
        grid,
        &whole,
        Some(&cut),
        &Region {
            inside: &inside,
            outside: Policy::DEFAULT.outside,
            cut: Some(&cut_test),
            by_centre: true,
        },
    );
    asm.energy(&Squares(&Square::order(order, 1.0)), Layout::Coupled, Sum::PerCell)
}

/// Sub-cells per side for a cell's energy: [`DOME_SUB`] where the domain's outline runs through the cell (its corners
/// and sides' middles not all on one side, or a point of the outline inside it), else 1.
fn sub_cells(poly: &Loops2, (a0, a1): (f64, f64), (b0, b1): (f64, f64)) -> usize {
    let probe = [
        v2(a0, b0),
        v2(a1, b0),
        v2(a1, b1),
        v2(a0, b1),
        v2(0.5 * (a0 + a1), b0),
        v2(a1, 0.5 * (b0 + b1)),
        v2(0.5 * (a0 + a1), b1),
        v2(a0, 0.5 * (b0 + b1)),
    ];
    let first = poly.contains(probe[0]);
    let crossed = probe.iter().any(|&q| poly.contains(q) != first)
        || poly
            .loops()
            .iter()
            .flatten()
            .any(|q| q.x > a0 && q.x < a1 && q.y > b0 && q.y < b1);
    if crossed { DOME_SUB } else { 1 }
}

/// A dome's rows met by their multipliers on the factored system k: the hard rows' residuals added to their
/// multipliers each round, until the worst of them is within `Policy::dome_exact` of its tolerance or no longer
/// improves by `Policy::alm_stall`.
fn dome_alm(grid: &Grid, k: &Banded, rows: &Rows, meta: &[DomeRow], wgt: f64) -> Vec<f64> {
    let mut tg = Targets::new(1, vec![meta.iter().map(|m| m.target).collect()]);
    let mut last = f64::MAX;
    let mut x = alm(
        k,
        &[rows],
        grid,
        Layout::Coupled,
        wgt,
        ALM_ROUNDS,
        &mut tg,
        &mut |_, x, tg| {
            let mut worst: f64 = 0.0;
            for (r, m) in meta.iter().enumerate().filter(|(_, m)| m.hard) {
                let res = rows.value(grid, Layout::Coupled, r, &x[0]) - tg.t[0][r];
                tg.mu[0][r] += res;
                worst = worst.max(res.abs() / m.tol);
            }
            if worst <= Policy::DEFAULT.dome_exact || worst > last * Policy::DEFAULT.alm_stall {
                return false;
            }
            last = worst;
            true
        },
    );
    x.swap_remove(0)
}

/// The least share of its mean area in space the fill's parameters keep inside the domain (|S_u × S_v| against its
/// mean, over a net of [`REGULAR_NET`] steps each way: 0 where it folds).
fn regular(grid: &Grid, x: &[f64], poly: &Loops2) -> f64 {
    let [(u0, u1), (v0, v1)] = grid.rectangle();
    let mut areas = Vec::new();
    for i in 0..=REGULAR_NET {
        for j in 0..=REGULAR_NET {
            let q = v2(
                u0 + (u1 - u0) * i as f64 / REGULAR_NET as f64,
                v0 + (v1 - v0) * j as f64 / REGULAR_NET as f64,
            );
            if poly.contains(q) {
                let at = grid.at(q, 1);
                areas.push(grid.point(x, &at, 1, 0).cross(grid.point(x, &at, 0, 1)).len());
            }
        }
    }
    let mean = areas.iter().sum::<f64>() / areas.len().max(1) as f64;
    areas.iter().fold(f64::MAX, |a, &b| a.min(b)) / mean.max(1e-300)
}

#[cfg(test)]
#[path = "plate_tests.rs"]
mod tests;
