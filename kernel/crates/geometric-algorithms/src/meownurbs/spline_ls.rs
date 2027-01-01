//! The fill's spline least squares: the tensor-product B-spline grid over a fill's domain whose control points are the
//! unknowns, its basis cached at the Gauss points of every cell, and one assembler of the energies the fill minimizes
//! into a banded system.
//!
//! An energy is a sum of squares of linear differential operators of the surface, weighed at each Gauss point
//! (`Integrand`): ∫∫ Σ_k w_k (Σ c ∂^a_u ∂^b_v S)² over the grid's rectangle, in full inside the fill's domain and at a
//! share outside it (`Region`). The basis functions' derivatives are evaluated once per grid, per direction
//! (`TensorGrid`), and which Gauss points lie inside the domain once per grid and domain (`Assembler`).

#![cfg_attr(
    dylint_lib = "float_comparison",
    allow(
        float_comparison,
        reason = "ported solver, to be brought to the three-valued comparisons"
    )
)]
use pm_numerics::{Comparison, Vec2, Vec3, compare_with_tolerance, parameter_resolution_at, total_order_key};

use super::domain::greville;
use super::support::{Banded, MAX_DERS, MAX_ORDER, V3, ders_basis_funs, find_span, powi, v2};
use pm_numerics::gauss_legendre;

/// The basis functions' buffers of the cache: degrees below this.
pub const ORDER: usize = 8;
/// Derivative orders cached (0 to 4; the fourth by differences of the third).
const ORDERS: usize = MAX_DERS + 2;
/// Squares of an integrand at a point at most, and terms of one square.
pub const MAX_SQUARES: usize = 10;
pub const MAX_TERMS: usize = 5;
/// Basis functions of a cell at most (degree 7 both ways).
const MAX_LOCAL: usize = ORDER * ORDER;
/// Cells whose energies are computed together on all cores before they are
/// added in order (`Sum::PerCell`).
const CELL_BATCH: usize = 16;

/// The fill's B-spline setup: degree, knots both ways, control points cu × cv, and the order of the unknowns (v inner
/// when there are fewer control points along v, which keeps the band narrow).
///
/// Clamped both ways, or closed round u (a band, `period`): `ku` then holds one period of knots k_0 … k_N continued
/// by the degree beyond each end (k_−j = k_N−j − L, k_N+j = k_j + L for the period L), `cu` = N + p counts the
/// functions over them, and function i is function i mod N of the N distinct ones; v is inner, and the distinct
/// functions of u lie in the folded order 0, N − 1, 1, N − 2, … (`at_scalar`), in which the functions at either side
/// of the seam lie side by side and the system stays banded.
///
/// Invariant: `cu` = `ku.len()` − p − 1 and `cv` = `kv.len()` − p − 1; closed round u, N ≥ p + 1 and `v_inner`.
/// Established by the constructors and kept by `with_lines` and `with_knots`.
pub struct Grid {
    pub p: usize,
    pub ku: Vec<f64>,
    pub kv: Vec<f64>,
    pub cu: usize,
    pub cv: usize,
    /// v inner in the unknowns' order (else u).
    pub v_inner: bool,
    /// The period of u where the grid is closed round u.
    pub period: Option<f64>,
}

/// One period of knots k_0 … k_N continued by `p` knots beyond each end: k_−j = k_N−j − L and k_N+j = k_j + L, L =
/// k_N − k_0.
///
/// # Preconditions
/// N ≥ p.
fn unrolled(base: &[f64], p: usize) -> Vec<f64> {
    let n = base.len() - 1;
    assert!(
        n >= p,
        "a closed knot vector of degree {p} has at least {p} intervals, got {n}"
    );
    let l = base[n] - base[0];
    let mut out = Vec::with_capacity(n + 1 + 2 * p);
    out.extend((1..=p).rev().map(|j| base[n - j] - l));
    out.extend_from_slice(base);
    out.extend((1..=p).map(|j| base[j] + l));
    out
}

/// The place of the i-th of n things in a ring, i taken modulo n, in an order that takes them from both ends of 0 … n −
/// 1 in turn: things k apart round the ring lie at most 2k apart in it.
#[inline]
pub fn folded(i: usize, n: usize) -> usize {
    let i = i % n;
    if 2 * i < n { 2 * i } else { 2 * (n - 1 - i) + 1 }
}

/// Basis values and derivatives at a point: per direction, ders[k][j] for
/// control index span - p + j.
pub struct At {
    pub su: usize,
    pub sv: usize,
    pub du: [[f64; MAX_ORDER]; MAX_DERS + 1],
    pub dv: [[f64; MAX_ORDER]; MAX_DERS + 1],
}

impl Grid {
    /// Uniform clamped knots: nu spans over u0..u1, nv over v0..v1.
    pub fn new(p: usize, (u0, u1): (f64, f64), (v0, v1): (f64, f64), nu: usize, nv: usize) -> Grid {
        let knots = |a: f64, b: f64, n: usize| -> Vec<f64> {
            let mut k = vec![a; p + 1];
            for i in 1..n {
                k.push(a + (b - a) * i as f64 / n as f64);
            }
            k.extend(std::iter::repeat_n(b, p + 1));
            k
        };
        let (cu, cv) = (nu + p, nv + p);
        Grid {
            p,
            ku: knots(u0, u1, nu),
            kv: knots(v0, v1, nv),
            cu,
            cv,
            v_inner: cv <= cu,
            period: None,
        }
    }
    /// Uniform knots closed round u, nu spans over the period u0..u1, and clamped along v, nv spans over v0..v1.
    ///
    /// # Preconditions
    /// nu > p; u0 < u1.
    pub fn closed_u(p: usize, (u0, u1): (f64, f64), (v0, v1): (f64, f64), nu: usize, nv: usize) -> Grid {
        assert!(
            nu > p,
            "a band has more spans round it than its degree, got {nu} at degree {p}"
        );
        let base: Vec<f64> = (0..=nu).map(|i| u0 + (u1 - u0) * i as f64 / nu as f64).collect();
        let ku = unrolled(&base, p);
        let clamped = Grid::new(p, (u0, u1), (v0, v1), nu, nv);
        Grid {
            p,
            cu: ku.len() - p - 1,
            ku,
            kv: clamped.kv,
            cv: clamped.cv,
            v_inner: true,
            period: Some(u1 - u0),
        }
    }
    /// The knots of the axis (0: u, 1: v) over its range: of a clamped axis from the last of the first equal knots to
    /// the first of the last ones, of a closed one the period k_0 … k_N.
    pub fn range_knots(&self, axis: usize) -> &[f64] {
        let (k, c) = if axis == 0 {
            (&self.ku, self.cu)
        } else {
            (&self.kv, self.cv)
        };
        &k[self.p..=c]
    }
    /// The distinct functions along u: N of a closed axis, `cu` of a clamped one.
    pub fn functions_u(&self) -> usize {
        if self.period.is_some() {
            self.cu - self.p
        } else {
            self.cu
        }
    }
    /// u in the period that starts at k_0, where the grid is closed round u; u itself otherwise.
    pub fn wrap_u(&self, u: f64) -> f64 {
        match self.period {
            Some(l) => {
                let u0 = self.ku[self.p];
                u0 + (u - u0).rem_euclid(l)
            }
            None => u,
        }
    }
    /// x moved by whole periods to lie within half a period of `near`, where the grid is closed round u; x itself
    /// otherwise.
    pub fn unwrap_near(&self, x: f64, near: f64) -> f64 {
        match self.period {
            Some(l) => near + (x - near + 0.5 * l).rem_euclid(l) - 0.5 * l,
            None => x,
        }
    }
    /// The distance of the points a and b of the domain, round the period where the grid is closed round u.
    pub fn apart(&self, a: Vec2, b: Vec2) -> f64 {
        (Vec2::new(self.unwrap_near(a.x, b.x), a.y) - b).length()
    }
    /// The grid of `new` with a knot line of multiplicity `mult` at each of `us` (the lines u = x) and `vs` (v = y):
    /// per line the uniform interior knot nearest to it that is left within one span gives way to it, so that the
    /// spans stay about as long as before. Where lines lie closer together than the spans, the ones without such a knot
    /// come in addition: no knot farther away goes, for its span has no line of its own. More freedom about the lines
    /// than elsewhere, at the cost of `mult` − 1 more control points across each, `mult` where no knot gives way.
    ///
    /// # Preconditions
    /// Each line lies inside the range of its axis; the lines of an axis lie apart; `mult` is at most the degree less
    /// two (the curvature stays continuous).
    pub fn with_lines(mut self, us: &[f64], vs: &[f64], mult: usize) -> Grid {
        let p = self.p;
        assert!(
            mult + 2 <= p,
            "a knot line keeps the curvature continuous, got multiplicity {mult} at degree {p}"
        );
        let place = |k: &mut Vec<f64>, lines: &[f64], closed: bool| {
            let count = k.len() - p - 1;
            let (lo, hi) = (k[p], k[count]);
            let mut uniform: Vec<f64> = k[p + 1..count].to_vec();
            let span = (hi - lo) / (uniform.len() + 1) as f64;
            let resolution = parameter_resolution_at(lo.abs().max(hi.abs()));
            let mut inner = Vec::with_capacity(uniform.len() + lines.len() * mult);
            for &x in lines {
                assert!(
                    x > lo && x < hi,
                    "a knot line inside the range, got {x} in [{lo}, {hi}]"
                );
                let nearest = (0..uniform.len())
                    .min_by_key(|&k| total_order_key((uniform[k] - x).abs()))
                    .filter(|&k| {
                        compare_with_tolerance((uniform[k] - x).abs(), span, resolution) != Comparison::Greater
                    });
                if let Some(nearest) = nearest {
                    uniform.remove(nearest);
                }
                inner.extend(std::iter::repeat_n(x, mult));
            }
            inner.extend(uniform);
            inner.sort_by(f64::total_cmp);
            *k = if closed {
                let mut base = vec![lo];
                base.extend(inner);
                base.push(hi);
                unrolled(&base, p)
            } else {
                let mut knots = vec![lo; p + 1];
                knots.extend(inner);
                knots.extend(std::iter::repeat_n(hi, p + 1));
                knots
            };
        };
        let closed = self.period.is_some();
        let us: Vec<f64> = us.iter().map(|&x| self.wrap_u(x)).collect();
        place(&mut self.ku, &us, closed);
        place(&mut self.kv, vs, false);
        self.cu = self.ku.len() - p - 1;
        self.cv = self.kv.len() - p - 1;
        self.v_inner = closed || self.cv <= self.cu;
        self
    }
    /// The grid with one more knot at each of `us` (u = x) and `vs` (v = y): where an interval is halved, its middle.
    ///
    /// # Preconditions
    /// Each knot lies inside the range of its axis and is none of its knots.
    pub fn with_knots(mut self, us: &[f64], vs: &[f64]) -> Grid {
        let p = self.p;
        let closed = self.period.is_some();
        let us: Vec<f64> = us.iter().map(|&x| self.wrap_u(x)).collect();
        let mut base_u = self.range_knots(0).to_vec();
        for &x in &us {
            let at = base_u.partition_point(|&k| k < x);
            assert!(
                at > 0 && at < base_u.len() && base_u[at] != x,
                "a new knot inside the range, got {x}"
            );
            base_u.insert(at, x);
        }
        for &x in vs {
            let at = self.kv.partition_point(|&k| k < x);
            assert!(
                at > p && at < self.kv.len() - p && self.kv[at] != x,
                "a new knot inside the range, got {x}"
            );
            self.kv.insert(at, x);
        }
        self.ku = if closed {
            unrolled(&base_u, p)
        } else {
            let mut ku = vec![base_u[0]; p];
            ku.extend_from_slice(&base_u);
            ku.extend(std::iter::repeat_n(base_u[base_u.len() - 1], p));
            ku
        };
        self.cu = self.ku.len() - p - 1;
        self.cv = self.kv.len() - p - 1;
        self.v_inner = closed || self.cv <= self.cu;
        self
    }
    /// The parameters of `per` equal steps in every knot interval of the axis (0: u, 1: v), each at the middle of its
    /// step.
    pub fn within_intervals(&self, axis: usize, per: usize) -> Vec<f64> {
        self.range_knots(axis)
            .windows(2)
            .filter(|w| w[1] > w[0])
            .flat_map(|w| (0..per).map(move |i| w[0] + (w[1] - w[0]) * (i as f64 + 0.5) / per as f64))
            .collect()
    }
    /// The work to factor a system of this grid, N · b² for its N control points and half bandwidth b.
    pub fn solve_work(&self) -> f64 {
        let band = self.scalar_band() as f64;
        self.scalar_count() as f64 * band * band
    }
    /// Unknowns of the full fill (three coordinates per control point).
    pub fn unknowns(&self) -> usize {
        self.scalar_count() * 3
    }
    /// Unknowns of a scalar field, one per distinct control point.
    pub fn scalar_count(&self) -> usize {
        self.functions_u() * self.cv
    }
    /// The half bandwidth of a scalar field's systems: p rows of the inner direction and p beyond, or closed round u
    /// 2p rows and p beyond, as neighbours round u lie up to twice as far apart in the folded order.
    pub fn scalar_band(&self) -> usize {
        match self.period {
            Some(_) => 2 * self.p * self.cv + self.p,
            None => self.p * self.inner() + self.p,
        }
    }
    /// The half bandwidth of the full fill's systems.
    pub fn band(&self) -> usize {
        self.scalar_band() * 3 + 2
    }
    /// Control points along the inner direction of the unknowns' order.
    pub fn inner(&self) -> usize {
        if self.v_inner { self.cv } else { self.cu }
    }
    /// Spans (cells) along u and along v.
    pub fn cells(&self) -> (usize, usize) {
        (self.ku.len() - 2 * self.p - 1, self.kv.len() - 2 * self.p - 1)
    }
    /// The unknown of coordinate c of control point (iu, iv) of the full fill.
    #[inline]
    pub fn idx(&self, iu: usize, iv: usize, c: usize) -> usize {
        self.at_scalar(iu, iv) * 3 + c
    }
    /// The place of function iu along u in the unknowns' order: closed round u the [`folded`] one, so that functions
    /// with a common cell lie at most 2p apart; iu itself otherwise.
    #[inline]
    pub fn folded(&self, iu: usize) -> usize {
        if self.period.is_some() {
            folded(iu, self.functions_u())
        } else {
            iu
        }
    }
    /// The functions of an axis (0: u, 1: v) at the points of a rule.
    ///
    /// # Cost
    /// O(p²) per point, and as much per cell for the products of its functions.
    pub fn axis(&self, axis: usize, rule: Rule) -> Axis {
        if axis == 0 {
            Axis::new(self.p, &self.ku, self.cu, rule)
        } else {
            Axis::new(self.p, &self.kv, self.cv, rule)
        }
    }
    /// The unknown of control point (iu, iv) of a scalar field (one per distinct control point, the order of `idx`):
    /// closed round u, function iu is that of iu mod N, in the folded order.
    #[inline]
    pub fn at_scalar(&self, iu: usize, iv: usize) -> usize {
        match self.period {
            Some(_) => self.folded(iu) * self.cv + iv,
            None if self.v_inner => iu * self.cv + iv,
            None => iv * self.cu + iu,
        }
    }
    /// The basis at q, closed round u in the period of q.
    pub fn at(&self, q: Vec2, nd: usize) -> At {
        let p = self.p;
        let u = self.wrap_u(q.x);
        let su = find_span(self.cu - 1, p, u, &self.ku);
        let sv = find_span(self.cv - 1, p, q.y, &self.kv);
        let mut du = [[0.0; MAX_ORDER]; MAX_DERS + 1];
        let mut dv = [[0.0; MAX_ORDER]; MAX_DERS + 1];
        ders_basis_funs(su, u, p, nd, &self.ku, &mut du);
        ders_basis_funs(sv, q.y, p, nd, &self.kv, &mut dv);
        At { su, sv, du, dv }
    }
    /// The full fill's ∂^a_u ∂^b_v at a point (control points x).
    pub fn point(&self, x: &[f64], at: &At, a: usize, b: usize) -> Vec3 {
        let p = self.p;
        let mut s = Vec3::ZERO;
        for i in 0..=p {
            for j in 0..=p {
                let k = self.idx(at.su - p + i, at.sv - p + j, 0);
                s = s + Vec3::new(x[k], x[k + 1], x[k + 2]) * (at.du[a][i] * at.dv[b][j]);
            }
        }
        s
    }
    /// The full fill's derivative of order k along d (unit, domain) at a point.
    pub fn along_point(&self, x: &[f64], at: &At, d: Vec2, k: usize) -> Vec3 {
        let p = self.p;
        let binom = [
            [1.0, 0.0, 0.0, 0.0],
            [1.0, 1.0, 0.0, 0.0],
            [1.0, 2.0, 1.0, 0.0],
            [1.0, 3.0, 3.0, 1.0],
        ];
        let mut s = Vec3::ZERO;
        for i in 0..=p {
            for j in 0..=p {
                let mut f = 0.0;
                for m in 0..=k {
                    f += binom[k][m] * powi(d.x, k - m) * powi(d.y, m) * at.du[k - m][i] * at.dv[m][j];
                }
                let c = self.idx(at.su - p + i, at.sv - p + j, 0);
                s = s + Vec3::new(x[c], x[c + 1], x[c + 2]) * f;
            }
        }
        s
    }

    /// The blend of the sides of the net `x`: straight from side to side as far as the sides let it, and `x` along
    /// them. It takes the positions of the sides only.
    ///
    /// Over a grid clamped both ways it is the bilinearly blended patch P + Q − PQ, with P ruled between the sides u =
    /// start and u = end and Q between v = start and v = end. Round a closed u only the sides of v exist, and it is
    /// ruled between them.
    ///
    /// The result is a net of the same grid: a line lies in its spline space, with the mean of the knots inside the
    /// support of a function as its control value. It depends linearly on the control points on the border of `x` and
    /// on no others, it is its own blend, and it is the same whichever side is named first and whichever way the
    /// parameters run.
    ///
    /// # Cost
    /// Eight control points read per control point written at most, and a net of storage.
    pub fn blended(&self, x: &[f64]) -> Vec<f64> {
        let (nu, nv) = (self.functions_u(), self.cv);
        let share = |knots: &[f64], count: usize, i: usize| {
            let (start, end) = (knots[self.p], knots[count]);
            (greville(knots, self.p, i) - start) / (end - start)
        };
        let mut blend = vec![0.0; x.len()];
        for iv in 0..nv {
            let v = share(&self.kv, self.cv, iv);
            for iu in 0..nu {
                for c in 0..3 {
                    let at = |iu: usize, iv: usize| x[self.idx(iu, iv, c)];
                    let across_v = |iu: usize| at(iu, 0) * (1.0 - v) + at(iu, nv - 1) * v;
                    blend[self.idx(iu, iv, c)] = across_v(iu)
                        + if self.period.is_some() {
                            0.0
                        } else {
                            let u = share(&self.ku, self.cu, iu);
                            (at(0, iv) - across_v(0)) * (1.0 - u) + (at(nu - 1, iv) - across_v(nu - 1)) * u
                        };
                }
            }
        }
        blend
    }

    /// The grid's rectangle: its parameters' ranges, closed round u its period.
    pub fn rectangle(&self) -> [(f64, f64); 2] {
        [(self.ku[self.p], self.ku[self.cu]), (self.kv[self.p], self.kv[self.cv])]
    }
}

/// How a direction's cells are integrated: Gauss points per piece, pieces
/// per cell, and where the pieces end.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rule {
    pub points: usize,
    pub pieces: usize,
    /// The pieces' ends: the cell's own at its sides (`true`), or a + (b −
    /// a) i / n throughout (the last then within rounding of b).
    pub cell_ends: bool,
    /// The derivatives cached (up to 4: the fourth as central differences
    /// of the third, `step` of the span apart).
    pub ders: usize,
    pub step: f64,
}

impl Rule {
    /// `points` Gauss points over whole cells, derivatives up to 3.
    pub const fn whole(points: usize, ders: usize) -> Rule {
        Rule {
            points,
            pieces: 1,
            cell_ends: true,
            ders,
            step: 0.0,
        }
    }
}

/// The Gauss points of one direction: cell by cell, piece by piece, point by
/// point, with the basis functions' derivatives there.
pub struct Axis {
    rule: Rule,
    /// The rule's weights on [−1, 1].
    gw: Vec<f64>,
    /// Per piece (cell · pieces + piece) its length.
    len: Vec<f64>,
    /// Per point: its parameter, the first function not zero there (span −
    /// p), and the derivatives 0 ..= rule.ders of the p + 1 functions.
    pub x: Vec<f64>,
    pub first: Vec<usize>,
    pub d: Vec<[[f64; ORDER]; ORDERS]>,
    /// Per cell and derivative order a the integrals over the cell of the
    /// products of its functions' a-th derivatives, ∫ N_i^(a) N_k^(a) (by its
    /// points): a cell's energy where it lies on one side of the rim is
    /// their tensor products (sum factorization).
    mass: Vec<[[[f64; ORDER]; ORDER]; ORDERS]>,
}

impl Axis {
    fn new(p: usize, knots: &[f64], n: usize, rule: Rule) -> Axis {
        assert!(p < ORDER, "a fill's degree below {ORDER}");
        let (xs, ws) = gauss_legendre(rule.points);
        let cells = knots.len() - 2 * p - 1;
        let k = rule.pieces;
        let (mut len, mut at, mut first, mut d) = (Vec::with_capacity(cells * k), Vec::new(), Vec::new(), Vec::new());
        let nd = rule.ders.min(MAX_DERS);
        let ders = |x: f64| -> (usize, [[f64; ORDER]; MAX_DERS + 1]) {
            let s = find_span(n - 1, p, x, knots);
            let mut out = [[0.0; ORDER]; MAX_DERS + 1];
            ders_basis_funs(s, x, p, nd, knots, &mut out);
            (s, out)
        };
        for ci in 0..cells {
            let (a0, a1) = (knots[p + ci], knots[p + ci + 1]);
            for ia in 0..k {
                let end = |i: usize| {
                    if rule.cell_ends && i == 0 {
                        a0
                    } else if rule.cell_ends && i == k {
                        a1
                    } else {
                        a0 + (a1 - a0) * i as f64 / k as f64
                    }
                };
                let (c0, c1) = (end(ia), end(ia + 1));
                len.push(c1 - c0);
                for &xq in &xs {
                    let x = c0 + (c1 - c0) * 0.5 * (xq + 1.0);
                    // (a cell between repeated knots, a knot line's, is empty: its points are its own and weigh
                    // nothing, where the span found for them would be the next one)
                    if a1 == a0 {
                        at.push(x);
                        first.push(ci);
                        d.push([[0.0; ORDER]; ORDERS]);
                        continue;
                    }
                    let (s, low) = ders(x);
                    let mut all = [[0.0; ORDER]; ORDERS];
                    all[..=MAX_DERS].copy_from_slice(&low);
                    if rule.ders > MAX_DERS {
                        let h = (knots[s + 1] - knots[s]) * rule.step;
                        let (up, um) = (ders(x + h).1, ders(x - h).1);
                        all[MAX_DERS + 1] = std::array::from_fn(|j| (up[MAX_DERS][j] - um[MAX_DERS][j]) / (2.0 * h));
                    }
                    at.push(x);
                    first.push(s - p);
                    d.push(all);
                }
            }
        }
        let per_cell = rule.points * k;
        let mass = (0..cells)
            .map(|ci| {
                let mut m = [[[0.0; ORDER]; ORDER]; ORDERS];
                for q in ci * per_cell..(ci + 1) * per_cell {
                    let w = ws[q % rule.points] * 0.5 * len[q / rule.points];
                    for (a, ma) in m.iter_mut().enumerate().take(rule.ders.min(ORDERS - 1) + 1) {
                        for i in 0..=p {
                            for j in 0..=p {
                                ma[i][j] += w * d[q][a][i] * d[q][a][j];
                            }
                        }
                    }
                }
                m
            })
            .collect();
        Axis {
            rule,
            gw: ws.clone(),
            len,
            x: at,
            first,
            d,
            mass,
        }
    }
    /// Points per cell.
    fn per_cell(&self) -> usize {
        self.rule.points * self.rule.pieces
    }
    /// Per point what it weighs in an integral over the direction; 0 in a cell of no length.
    pub fn weights(&self) -> Vec<f64> {
        let points = self.rule.points;
        (0..self.x.len())
            .map(|q| self.gw[q % points] * 0.5 * self.len[q / points])
            .collect()
    }
}

/// The grid's basis at the Gauss points of a rule, both ways (computed once
/// per grid and rule).
pub struct TensorGrid {
    u: Axis,
    v: Axis,
}

impl TensorGrid {
    pub fn new(grid: &Grid, rule: Rule) -> TensorGrid {
        TensorGrid {
            u: grid.axis(0, rule),
            v: grid.axis(1, rule),
        }
    }
}

/// Where an energy weighs in full (inside the fill's domain) and where at
/// `outside` of that, and which cells are integrated in pieces (the rim runs
/// through them: `cut`, by the cell's index and its sides).
pub struct Region<'a> {
    pub inside: &'a dyn Fn(Vec2) -> bool,
    pub outside: f64,
    pub cut: Option<&'a dyn Fn((f64, f64), (f64, f64)) -> bool>,
    /// A whole cell lies on its centre's side (the dome: a cell the rim does
    /// not cut lies on one side of it); else each point on its own.
    pub by_centre: bool,
}

/// A point at which an integrand is weighed: the basis functions not zero
/// there with their derivatives per direction.
pub struct Point<'a> {
    pub p: usize,
    pub du: &'a [[f64; ORDER]; ORDERS],
    pub dv: &'a [[f64; ORDER]; ORDERS],
}

/// One square of an integrand: its weight w and its operator, Σ c ∂^a_u
/// ∂^b_v over its `n` terms (a, b, c).
#[derive(Clone, Copy, Debug)]
pub struct Square {
    pub w: f64,
    pub n: usize,
    pub d: [(usize, usize, f64); MAX_TERMS],
}

impl Square {
    /// w (∂^a_u ∂^b_v)².
    pub const fn of(a: usize, b: usize, w: f64) -> Square {
        Square {
            w,
            n: 1,
            d: [(a, b, 1.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0)],
        }
    }
    /// The thin plate: |S_uu|² + 2|S_uv|² + |S_vv|², times w.
    pub const fn plate(w: f64) -> [Square; 3] {
        [Square::of(2, 0, w), Square::of(1, 1, 2.0 * w), Square::of(0, 2, w)]
    }
    /// The derivatives of order k: Σ_b binom(k, b) (∂^(k−b)_u ∂^b_v)², times w.
    pub fn order(k: usize, w: f64) -> Vec<Square> {
        let mut c = 1.0;
        (0..=k)
            .map(|b| {
                let s = Square::of(k - b, b, w * c);
                c = c * (k - b) as f64 / (b + 1) as f64;
                s
            })
            .collect()
    }
}

/// An energy's integrand: at each Gauss point a sum of squares.
pub trait Integrand: Sync {
    /// Its squares at a point, into `out`; their count.
    fn squares(&self, at: &Point, out: &mut [Square; MAX_SQUARES]) -> usize;
    /// The squares, where they are the same at every point of one side of
    /// the rim (inside, outside) and each of one derivative: then a cell on
    /// one side has its energy as the tensor products of its directions'
    /// integrals.
    fn constant(&self, inside: bool) -> Option<&[Square]> {
        let _ = inside;
        None
    }
}

/// The same squares everywhere, inside and outside the domain alike.
pub struct Squares<'a>(pub &'a [Square]);

impl Integrand for Squares<'_> {
    fn squares(&self, _: &Point, out: &mut [Square; MAX_SQUARES]) -> usize {
        out[..self.0.len()].copy_from_slice(self.0);
        self.0.len()
    }
    fn constant(&self, _: bool) -> Option<&[Square]> {
        self.0.iter().all(|s| s.n == 1).then_some(self.0)
    }
}

/// Where an energy's system puts its unknowns: three coordinates per control
/// point (`Grid::idx`, the band `Grid::band`), or one (`Grid::at_scalar`)
/// in a band of the given width.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Layout {
    Coupled,
    Scalar { band: usize },
}

/// How a point's terms are summed into the system: each point's added to
/// the system's entries in turn (the order of the solvers before, to the
/// bit), or a cell's summed first and then added (fewer scattered adds; a
/// cell on one side of the rim, its integrand there `Integrand::constant`,
/// by tensor products of its directions' integrals; in parallel batches,
/// added in the cells' order).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sum {
    PerPoint,
    PerCell,
}

/// A cell of an assembler: integrated in pieces (`cut`), where its points'
/// sides start in `Assembler::inside`, and its side of the rim where all its
/// points lie on one.
#[derive(Clone, Copy, Debug)]
struct Cell {
    cut: bool,
    at: usize,
    side: Option<bool>,
}

/// The energies of one grid over one domain: the grid's basis at the Gauss
/// points (of whole cells, and of the cut ones' pieces) and which of them lie
/// inside the domain, found once.
pub struct Assembler<'a> {
    pub grid: &'a Grid,
    whole: &'a TensorGrid,
    cut: Option<&'a TensorGrid>,
    outside: f64,
    /// Per cell, ci · (cells along v) + cj.
    cells: Vec<Cell>,
    inside: Vec<bool>,
}

impl<'a> Assembler<'a> {
    /// `cut`: the rule of the cells the region cuts (required when the region
    /// has a cut test).
    pub fn new(grid: &'a Grid, whole: &'a TensorGrid, cut: Option<&'a TensorGrid>, region: &Region) -> Assembler<'a> {
        let (nu, nv) = grid.cells();
        let p = grid.p;
        let mut cells = Vec::with_capacity(nu * nv);
        let mut inside = Vec::new();
        for ci in 0..nu {
            let (a0, a1) = (grid.ku[p + ci], grid.ku[p + ci + 1]);
            for cj in 0..nv {
                let (b0, b1) = (grid.kv[p + cj], grid.kv[p + cj + 1]);
                let is_cut = region.cut.is_some_and(|f| f((a0, a1), (b0, b1)));
                let tg = if is_cut { cut.expect("a cut cells' rule") } else { whole };
                let at = inside.len();
                let (gu, gv) = (tg.u.per_cell(), tg.v.per_cell());
                let centre =
                    (region.by_centre && !is_cut).then(|| (region.inside)(v2(0.5 * (a0 + a1), 0.5 * (b0 + b1))));
                for a in 0..gu {
                    for b in 0..gv {
                        inside.push(
                            centre.unwrap_or_else(|| (region.inside)(v2(tg.u.x[ci * gu + a], tg.v.x[cj * gv + b]))),
                        );
                    }
                }
                let side = inside[at..].iter().all(|&s| s == inside[at]).then_some(inside[at]);
                cells.push(Cell { cut: is_cut, at, side });
            }
        }
        Assembler {
            grid,
            whole,
            cut,
            outside: region.outside,
            cells,
            inside,
        }
    }

    /// The energy of an integrand over the grid, in a layout, its points'
    /// terms summed as `sum` says.
    pub fn energy(&self, f: &dyn Integrand, layout: Layout, sum: Sum) -> Banded {
        let g = self.grid;
        let band = match layout {
            Layout::Coupled => g.scalar_band(),
            Layout::Scalar { band } => band,
        };
        let mut k = Banded::new(g.scalar_count(), band);
        self.energy_into(f, sum, &mut k);
        match layout {
            Layout::Coupled => coupled(g, &k),
            Layout::Scalar { .. } => k,
        }
    }

    /// The energy of an integrand added to a scalar field's system k.
    pub fn energy_into(&self, f: &dyn Integrand, sum: Sum, k: &mut Banded) {
        match sum {
            Sum::PerPoint => {
                let mut scratch = Scratch::new();
                for cell in 0..self.cells.len() {
                    let ix = self.cell_unknowns(cell);
                    self.cell(cell, f, &mut scratch, &mut |x, y, e| k.add(ix[x], ix[y], e));
                }
            }
            Sum::PerCell => self.per_cell(f, k),
        }
    }

    /// `Sum::PerCell`: the cells' sums in parallel batches, added in order.
    fn per_cell(&self, f: &dyn Integrand, k: &mut Banded) {
        let m = (self.grid.p + 1) * (self.grid.p + 1);
        let tri = m * (m + 1) / 2;
        let chunks: Vec<(usize, usize)> = (0..self.cells.len())
            .step_by(CELL_BATCH)
            .map(|c| (c, (c + CELL_BATCH).min(self.cells.len())))
            .collect();
        let sums: Vec<Vec<f64>> = chunks
            .iter()
            .map(|&(c0, c1)| {
                let mut out = vec![0.0; (c1 - c0) * tri];
                let mut scratch = Scratch::new();
                for cell in c0..c1 {
                    let e = &mut out[(cell - c0) * tri..(cell - c0 + 1) * tri];
                    match self.cells[cell].side.and_then(|side| Some((side, f.constant(side)?))) {
                        Some((side, squares)) => self.separable(cell, side, squares, e),
                        None => self.cell_sum(cell, f, &mut scratch, e),
                    }
                }
                out
            })
            .collect();
        for (&(c0, c1), out) in chunks.iter().zip(&sums) {
            for cell in c0..c1 {
                let ix = self.cell_unknowns(cell);
                let e = &out[(cell - c0) * tri..(cell - c0 + 1) * tri];
                for x in 0..m {
                    for y in 0..=x {
                        let v = e[x * (x + 1) / 2 + y];
                        if v != 0.0 {
                            k.add(ix[x], ix[y], v);
                        }
                    }
                }
            }
        }
    }

    /// The scalar unknowns of a cell's basis functions (local x = i (p + 1)
    /// + j).
    fn cell_unknowns(&self, cell: usize) -> [usize; MAX_LOCAL] {
        let g = self.grid;
        let (_, nv) = g.cells();
        let (ci, cj) = (cell / nv, cell % nv);
        let mut ix = [0; MAX_LOCAL];
        for i in 0..=g.p {
            for j in 0..=g.p {
                ix[i * (g.p + 1) + j] = g.at_scalar(ci + i, cj + j);
            }
        }
        ix
    }

    /// One cell's terms, point by point: `add(x, y, e)` for the cell's
    /// functions x ≥ y (local x = i (p + 1) + j), the zero ones left out.
    fn cell(&self, cell: usize, f: &dyn Integrand, s: &mut Scratch, add: &mut dyn FnMut(usize, usize, f64)) {
        self.points(cell, &mut |pt, wq| {
            let ns = f.squares(pt, &mut s.squares);
            s.operators(pt, ns);
            s.pairs(pt.p, ns, wq, add);
        });
    }

    /// One cell's terms summed into its lower triangle `e` (x (x + 1) / 2 +
    /// y): direction by direction where every square at its points is of
    /// one derivative (`by_direction`), point by point else.
    fn cell_sum(&self, cell: usize, f: &dyn Integrand, s: &mut Scratch, e: &mut [f64]) {
        if self.by_direction(cell, f, s, e) {
            return;
        }
        self.points(cell, &mut |pt, wq| {
            let ns = f.squares(pt, &mut s.squares);
            s.operators(pt, ns);
            s.pairs_into(pt.p, ns, wq, e);
        });
    }

    /// A cell's terms where every square at every point of it is of one
    /// derivative, w (c ∂^a_u ∂^b_v)², whatever its weight there (the film's
    /// 1 / W, a cell the rim cuts with its two sides' squares): per pair
    /// (a, b) the points' weights are summed along v with the v functions'
    /// products first, Σ_qb W N_j^(b) N_l^(b) for each point along u, and
    /// those along u with the u functions' (sum factorization: a point costs
    /// a direction's pairs of functions, not the cell's). False, and nothing
    /// added, where a square is a sum of derivatives.
    fn by_direction(&self, cell: usize, f: &dyn Integrand, s: &mut Scratch, e: &mut [f64]) -> bool {
        let (tg, ci, cj) = self.rule_of(cell);
        let (gu, gv) = (tg.u.per_cell(), tg.v.per_cell());
        let m1 = self.grid.p + 1;
        s.slots = [None; ORDERS * ORDERS];
        s.keys.clear();
        s.weights.clear();
        for a in 0..gu {
            for b in 0..gv {
                let (pt, wq) = self.point(cell, a, b);
                let ns = f.squares(&pt, &mut s.squares);
                for sq in &s.squares[..ns] {
                    if sq.n != 1 {
                        return false;
                    }
                    let (da, db, c) = sq.d[0];
                    let k = match s.slots[da * ORDERS + db] {
                        Some(k) => k,
                        None => {
                            s.slots[da * ORDERS + db] = Some(s.keys.len());
                            s.keys.push((da, db));
                            s.weights.resize(s.keys.len() * gu * gv, 0.0);
                            s.keys.len() - 1
                        }
                    };
                    s.weights[(k * gu + a) * gv + b] += wq * sq.w * c * c;
                }
            }
        }
        for (k, &(da, db)) in s.keys.iter().enumerate() {
            for a in 0..gu {
                let w = &s.weights[(k * gu + a) * gv..(k * gu + a + 1) * gv];
                if w.iter().all(|&x| x == 0.0) {
                    continue;
                }
                // along v: t[j][l] = Σ_b w N_j N_l
                let mut t = [[0.0; ORDER]; ORDER];
                for (b, &wb) in w.iter().enumerate() {
                    if wb == 0.0 {
                        continue;
                    }
                    let n = &tg.v.d[cj * gv + b][db];
                    for j in 0..m1 {
                        let x = wb * n[j];
                        for l in 0..=j {
                            t[j][l] += x * n[l];
                        }
                    }
                }
                for j in 0..m1 {
                    for l in 0..j {
                        t[l][j] = t[j][l];
                    }
                }
                // along u: e[(i, j), (k, l)] += N_i N_k t[j][l]
                let n = &tg.u.d[ci * gu + a][da];
                for i in 0..m1 {
                    for kk in 0..=i {
                        let c = n[i] * n[kk];
                        if c == 0.0 {
                            continue;
                        }
                        for j in 0..m1 {
                            let x = i * m1 + j;
                            let row = &mut e[x * (x + 1) / 2 + kk * m1..];
                            let ends = if kk == i { j + 1 } else { m1 };
                            for (r, &tl) in row.iter_mut().zip(&t[j][..ends]) {
                                *r += c * tl;
                            }
                        }
                    }
                }
            }
        }
        true
    }

    /// A cell's rule (the cut cells' in pieces) and its place (ci, cj).
    fn rule_of(&self, cell: usize) -> (&TensorGrid, usize, usize) {
        let (_, nv) = self.grid.cells();
        let tg = if self.cells[cell].cut {
            self.cut.expect("a cut cells' rule")
        } else {
            self.whole
        };
        (tg, cell / nv, cell % nv)
    }

    /// A cell's Gauss point (a, b) of its points along u and along v, with
    /// its weight.
    fn point(&self, cell: usize, a: usize, b: usize) -> (Point<'_>, f64) {
        let (tg, ci, cj) = self.rule_of(cell);
        let (pts, gu, gv) = (tg.u.rule.points, tg.u.per_cell(), tg.v.per_cell());
        let (iu, iv) = (ci * gu + a, cj * gv + b);
        let inside = self.inside[self.cells[cell].at + a * gv + b];
        let wq = tg.u.gw[a % pts]
            * tg.v.gw[b % pts]
            * 0.25
            * tg.u.len[iu / pts]
            * tg.v.len[iv / pts]
            * if inside { 1.0 } else { self.outside };
        debug_assert!(tg.u.first[iu] == ci && tg.v.first[iv] == cj);
        (
            Point {
                p: self.grid.p,
                du: &tg.u.d[iu],
                dv: &tg.v.d[iv],
            },
            wq,
        )
    }

    /// A cell's Gauss points, in the solvers' order (pieces, then points;
    /// u outer), with their weights.
    fn points(&self, cell: usize, each: &mut dyn FnMut(&Point, f64)) {
        let (tg, ..) = self.rule_of(cell);
        let (pts, pieces) = (tg.u.rule.points, tg.u.rule.pieces);
        for ia in 0..pieces {
            for ib in 0..pieces {
                for qa in 0..pts {
                    for qb in 0..pts {
                        let (pt, wq) = self.point(cell, ia * pts + qa, ib * pts + qb);
                        each(&pt, wq);
                    }
                }
            }
        }
    }

    /// A cell on one side of the rim, the same squares of single derivatives
    /// at all its points: Σ w (∂^a_u ∂^b_v)² integrates to Σ w Mu_a ⊗ Mv_b,
    /// Mu_a the integrals of the products of the a-th derivatives along u
    /// over the cell (and likewise along v), into the lower triangle `e`.
    fn separable(&self, cell: usize, inside: bool, squares: &[Square], e: &mut [f64]) {
        let g = self.grid;
        let (_, nv) = g.cells();
        let (ci, cj) = (cell / nv, cell % nv);
        if squares.is_empty() {
            return;
        }
        let tg = if self.cells[cell].cut {
            self.cut.expect("a cut cells' rule")
        } else {
            self.whole
        };
        let (mu, mv) = (&tg.u.mass[ci], &tg.v.mass[cj]);
        let side = if inside { 1.0 } else { self.outside };
        let m1 = g.p + 1;
        for x in 0..m1 * m1 {
            let (i, j) = (x / m1, x % m1);
            for y in 0..=x {
                let (k, l) = (y / m1, y % m1);
                let mut s = 0.0;
                for sq in squares {
                    let (a, b, c) = sq.d[0];
                    s += sq.w * c * c * mu[a][i][k] * mv[b][j][l];
                }
                e[x * (x + 1) / 2 + y] += side * s;
            }
        }
    }
}

/// Buffers of one assembling thread.
struct Scratch {
    squares: [Square; MAX_SQUARES],
    ops: [[f64; MAX_LOCAL]; MAX_SQUARES],
    /// `Assembler::by_direction`: the pairs of derivatives (a, b) of a
    /// cell's squares, each pair's place among them, and per pair the
    /// points' weights (u outer).
    keys: Vec<(usize, usize)>,
    slots: [Option<usize>; ORDERS * ORDERS],
    weights: Vec<f64>,
}

impl Scratch {
    fn new() -> Scratch {
        Scratch {
            squares: [Square::of(0, 0, 0.0); MAX_SQUARES],
            ops: [[0.0; MAX_LOCAL]; MAX_SQUARES],
            keys: Vec::new(),
            slots: [None; ORDERS * ORDERS],
            weights: Vec::new(),
        }
    }

    /// The first `ns` squares' operators applied to the point's functions.
    fn operators(&mut self, pt: &Point, ns: usize) {
        let m1 = pt.p + 1;
        for (sq, l) in self.squares[..ns].iter().zip(self.ops.iter_mut()) {
            let (a, b, c) = sq.d[0];
            for i in 0..m1 {
                for j in 0..m1 {
                    let mut v = pt.du[a][i] * pt.dv[b][j];
                    if sq.n > 1 || c != 1.0 {
                        v *= c;
                        for &(a, b, c) in &sq.d[1..sq.n] {
                            v += c * (pt.du[a][i] * pt.dv[b][j]);
                        }
                    }
                    l[i * m1 + j] = v;
                }
            }
        }
    }

    /// A point's terms: per pair of its functions x ≥ y, wq Σ w l_x l_y over
    /// the squares, to `add` unless zero.
    fn pairs(&self, p: usize, ns: usize, wq: f64, add: &mut dyn FnMut(usize, usize, f64)) {
        let m = (p + 1) * (p + 1);
        for x in 0..m {
            for y in 0..=x {
                let mut e = 0.0;
                for (sq, l) in self.squares[..ns].iter().zip(&self.ops) {
                    e += sq.w * l[x] * l[y];
                }
                let e = wq * e;
                if e != 0.0 {
                    add(x, y, e);
                }
            }
        }
    }

    /// `pairs` summed into a lower triangle e (x (x + 1) / 2 + y).
    fn pairs_into(&self, p: usize, ns: usize, wq: f64, e: &mut [f64]) {
        let m = (p + 1) * (p + 1);
        for x in 0..m {
            let row = &mut e[x * (x + 1) / 2..x * (x + 1) / 2 + x + 1];
            for (sq, l) in self.squares[..ns].iter().zip(&self.ops) {
                let a = wq * sq.w * l[x];
                if a == 0.0 {
                    continue;
                }
                for (r, &ly) in row.iter_mut().zip(&l[..=x]) {
                    *r += a * ly;
                }
            }
        }
    }
}

/// What a row measures of the surface at its point: its position, or its
/// derivative of order k along a direction d of the domain, times `scale`.
#[derive(Clone, Copy, Debug)]
pub enum Op {
    Value,
    Along { d: Vec2, k: usize, scale: f64 },
}

/// Constraint rows at points of the grid: per row the basis functions'
/// values of its operator there (from control point (su, sv) on), the
/// direction in space it measures (the full fill: dir · S), and its weight.
/// A row of a scalar field (`Layout::Scalar`) measures the field itself.
#[derive(Clone, PartialEq)]
pub struct Rows {
    p: usize,
    first: Vec<(usize, usize)>,
    vals: Vec<f64>,
    pub dir: Vec<Vec3>,
    pub w: Vec<f64>,
}

impl Rows {
    pub fn new(p: usize) -> Rows {
        Rows {
            p,
            first: Vec::new(),
            vals: Vec::new(),
            dir: Vec::new(),
            w: Vec::new(),
        }
    }

    pub fn len(&self) -> usize {
        self.w.len()
    }

    /// A row of `op` at the point `at` describes; its index.
    pub fn push(&mut self, at: &At, op: Op, dir: Vec3, w: f64) -> usize {
        let p = self.p;
        let binom = [
            [1.0, 0.0, 0.0, 0.0],
            [1.0, 1.0, 0.0, 0.0],
            [1.0, 2.0, 1.0, 0.0],
            [1.0, 3.0, 3.0, 1.0],
        ];
        for i in 0..=p {
            for j in 0..=p {
                self.vals.push(match op {
                    Op::Value => at.du[0][i] * at.dv[0][j],
                    Op::Along { d, k, scale } => {
                        let mut s = 0.0;
                        for m in 0..=k {
                            s += binom[k][m] * powi(d.x, k - m) * powi(d.y, m) * at.du[k - m][i] * at.dv[m][j];
                        }
                        if scale != 1.0 { s * scale } else { s }
                    }
                });
            }
        }
        self.first.push((at.su - p, at.sv - p));
        self.dir.push(dir);
        self.w.push(w);
        self.w.len() - 1
    }

    /// Row r's terms: control point (iu, iv) and factor.
    pub fn terms(&self, r: usize) -> impl Iterator<Item = (usize, usize, f64)> + '_ {
        let m1 = self.p + 1;
        let (su, sv) = self.first[r];
        self.vals[r * m1 * m1..(r + 1) * m1 * m1]
            .iter()
            .enumerate()
            .map(move |(x, &f)| (su + x / m1, sv + x % m1, f))
    }

    /// The unknowns of row r's terms in a scalar field, in the order of [`Rows::terms`] (the first `(p + 1)²`).
    #[inline]
    fn scalar_unknowns(&self, grid: &Grid, r: usize) -> [usize; MAX_LOCAL] {
        let m1 = self.p + 1;
        let (su, sv) = self.first[r];
        let mut ix = [0; MAX_LOCAL];
        for i in 0..m1 {
            for j in 0..m1 {
                ix[i * m1 + j] = grid.at_scalar(su + i, sv + j);
            }
        }
        ix
    }

    /// Row r's value for the unknowns x of a layout (the full fill's: its
    /// direction's component).
    pub fn value(&self, grid: &Grid, layout: Layout, r: usize, x: &[f64]) -> f64 {
        let n = self.dir[r];
        match layout {
            Layout::Coupled => self
                .terms(r)
                .map(|(iu, iv, f)| {
                    let i = grid.idx(iu, iv, 0);
                    f * (n.x * x[i] + n.y * x[i + 1] + n.z * x[i + 2])
                })
                .sum(),
            Layout::Scalar { .. } => {
                let m = (self.p + 1) * (self.p + 1);
                let ix = self.scalar_unknowns(grid, r);
                self.vals[r * m..(r + 1) * m]
                    .iter()
                    .zip(&ix)
                    .fold(0.0, |s, (&f, &i)| s + f * x[i])
            }
        }
    }

    /// Row r's operator applied to the full fill's points x (all three
    /// coordinates).
    pub fn point(&self, grid: &Grid, r: usize, x: &[f64]) -> Vec3 {
        let mut s = Vec3::ZERO;
        for (iu, iv, w) in self.terms(r) {
            let i = grid.idx(iu, iv, 0);
            s = s + Vec3::new(x[i], x[i + 1], x[i + 2]) * w;
        }
        s
    }

    /// Adds wgt Σ w r rᵀ (rows of weight 0 left out) to a system of a layout.
    pub fn add_normal(&self, grid: &Grid, layout: Layout, wgt: f64, k: &mut Banded) {
        let m = (self.p + 1) * (self.p + 1);
        let mut t = [(0, 0, 0.0); MAX_LOCAL];
        for r in (0..self.len()).filter(|&r| self.w[r] != 0.0) {
            let (wr, n) = (wgt * self.w[r], self.dir[r]);
            for (a, x) in self.terms(r).enumerate() {
                t[a] = x;
            }
            let t = &t[..m];
            match layout {
                Layout::Coupled => {
                    let cs: Vec<usize> = (0..3).filter(|&c| n[c] != 0.0).collect();
                    for x in t {
                        for y in t {
                            for &cx in &cs {
                                for &cy in &cs {
                                    let (i, j) = (grid.idx(x.0, x.1, cx), grid.idx(y.0, y.1, cy));
                                    if i >= j {
                                        k.add(i, j, wr * x.2 * n[cx] * y.2 * n[cy]);
                                    }
                                }
                            }
                        }
                    }
                }
                Layout::Scalar { .. } => {
                    let ix = self.scalar_unknowns(grid, r);
                    for a in 0..m {
                        for b in 0..=a {
                            k.add(ix[a], ix[b], wr * t[a].2 * t[b].2);
                        }
                    }
                }
            }
        }
    }

    /// Adds wgt Σ w c r to a right-hand side of a layout (c per row: its
    /// target, or one coordinate of it); rows of weight 0 or c = 0 left out.
    pub fn add_rhs(&self, grid: &Grid, layout: Layout, wgt: f64, c: &dyn Fn(usize) -> f64, rhs: &mut [f64]) {
        for r in (0..self.len()).filter(|&r| self.w[r] != 0.0) {
            let t = c(r);
            if t == 0.0 {
                continue;
            }
            let (wr, n) = (wgt * self.w[r], self.dir[r]);
            if let Layout::Scalar { .. } = layout {
                let m = (self.p + 1) * (self.p + 1);
                let ix = self.scalar_unknowns(grid, r);
                for (&f, &i) in self.vals[r * m..(r + 1) * m].iter().zip(&ix) {
                    rhs[i] += wr * f * t;
                }
                continue;
            }
            for (iu, iv, f) in self.terms(r) {
                for c in 0..3 {
                    rhs[grid.idx(iu, iv, c)] += wr * f * n[c] * t;
                }
            }
        }
    }

    /// The rows' squares' diagonals summed over the rows, each weighed
    /// `rel(r)`, and over the unknowns: their scale against an energy's.
    pub fn diag_mean(&self, rel: &dyn Fn(usize) -> f64, unknowns: usize) -> f64 {
        let m = (self.p + 1) * (self.p + 1);
        (0..self.len())
            .map(|r| rel(r) * self.vals[r * m..(r + 1) * m].iter().map(|f| f * f).sum::<f64>() * self.dir[r].len2())
            .sum::<f64>()
            / unknowns as f64
    }
}

/// The mean of a system's diagonal.
pub fn diag_mean(k: &Banded) -> f64 {
    (0..k.n()).map(|i| k.get(i, i)).sum::<f64>() / k.n() as f64
}

/// The penalty system: the energy `k0` with the rows added at weight `wgt`
/// times their own, then `diag` on the diagonal (a trace of the energy's
/// scale: keeps unknowns no row or energy reaches determined).
pub fn penalty_system(k0: &Banded, rows: &[&Rows], grid: &Grid, layout: Layout, wgt: f64, diag: f64) -> Banded {
    let mut k = k0.clone();
    for r in rows {
        r.add_normal(grid, layout, wgt, &mut k);
    }
    if diag != 0.0 {
        for i in 0..k.n() {
            k.add(i, i, diag);
        }
    }
    k
}

/// Rows of several sets (`rows`), with per set and row its targets and
/// multipliers, `cols` values each (the columns of the right-hand side: one,
/// or a scalar field's three coordinates).
pub struct Targets {
    pub cols: usize,
    pub t: Vec<Vec<f64>>,
    pub mu: Vec<Vec<f64>>,
}

impl Targets {
    /// Targets t (per set, `cols` per row), multipliers 0.
    pub fn new(cols: usize, t: Vec<Vec<f64>>) -> Targets {
        let mu = t.iter().map(|t| vec![0.0; t.len()]).collect();
        Targets { cols, t, mu }
    }
}

/// The multipliers' rounds (augmented Lagrangian) on a factored penalty
/// system `k`: each round solves for the unknowns against the rows' targets
/// less their multipliers (column by column), then `settle(round, x, targets)`
/// updates the multipliers (and the targets) and says whether to go on.
/// At most `rounds` rounds; the last solution, per column.
#[allow(clippy::too_many_arguments)]
pub fn alm(
    k: &Banded,
    rows: &[&Rows],
    grid: &Grid,
    layout: Layout,
    wgt: f64,
    rounds: usize,
    tg: &mut Targets,
    settle: &mut dyn FnMut(usize, &[Vec<f64>], &mut Targets) -> bool,
) -> Vec<Vec<f64>> {
    let cols = tg.cols;
    let mut x = vec![vec![0.0; k.n()]; cols];
    for round in 0..rounds {
        for (c, xc) in x.iter_mut().enumerate() {
            xc.fill(0.0);
            for (s, r) in rows.iter().enumerate() {
                let (t, mu) = (&tg.t[s], &tg.mu[s]);
                r.add_rhs(grid, layout, wgt, &|i| t[i * cols + c] - mu[i * cols + c], xc);
            }
            k.solve(xc);
        }
        if !settle(round, &x, tg) {
            break;
        }
    }
    x
}

/// The full fill's system of a scalar one: its entries for each of the three
/// coordinates (each coordinate's energy is the scalar field's).
fn coupled(g: &Grid, k: &Banded) -> Banded {
    let n = k.n();
    let mut out = Banded::new(3 * n, g.band());
    for i in 0..n {
        for j in i.saturating_sub(k.band())..=i {
            let v = k.get(i, j);
            if v != 0.0 {
                for c in 0..3 {
                    out.add(3 * i + c, 3 * j + c, v);
                }
            }
        }
    }
    out
}
