//! The tools the meowNURBS solver computes with: the B-spline basis with its derivatives over a raw knot vector, a
//! banded symmetric positive definite system, Gauss-Legendre points, closed polygons in the plane of the domain, and
//! the vector operations under the names the solver uses.
//!
//! Ported with the solver from an earlier implementation; several of these duplicate tools of the lower crates and are
//! to be merged into them when the solver is brought to the rules of this kernel.

#![cfg_attr(
    dylint_lib = "float_comparison",
    allow(
        float_comparison,
        reason = "ported solver, to be brought to the three-valued comparisons"
    )
)]

use std::cmp::Ordering;

use pm_numerics::{SINGULAR_PIVOT, SolveError, Vec2, Vec3, acos, orient, sqrt};

/// The highest degree of the fill plus one: the basis functions not zero at a point.
pub(super) const MAX_ORDER: usize = 8;
/// The derivatives of the basis computed at most.
pub(super) const MAX_DERS: usize = 3;

/// The vector operations of the solver on [`Vec3`].
pub(super) trait V3: Sized + Copy {
    /// The length.
    fn len(self) -> f64;
    /// The squared length.
    fn len2(self) -> f64;
    /// The distance to another point.
    fn dist3(self, other: Self) -> f64;
    /// The squared distance.
    fn dist2(self, other: Self) -> f64;
    /// The unit vector, `None` for a zero or non-finite length.
    fn try_normalize(self) -> Option<Self>;
    /// The unit vector; zero for a zero length.
    fn normalize(self) -> Self;
    /// The angle to another vector, 0 to π.
    fn angle_to(self, other: Self) -> f64;
    /// A vector perpendicular to this one.
    fn any_perp(self) -> Self;
}

impl V3 for Vec3 {
    fn len(self) -> f64 {
        self.length()
    }
    fn len2(self) -> f64 {
        self.dot(self)
    }
    fn dist3(self, other: Vec3) -> f64 {
        (self - other).length()
    }
    fn dist2(self, other: Vec3) -> f64 {
        (self - other).len2()
    }
    fn try_normalize(self) -> Option<Vec3> {
        let l = self.length();
        (l > 0.0 && l.is_finite()).then(|| self * (1.0 / l))
    }
    fn normalize(self) -> Vec3 {
        self.try_normalize().unwrap_or(Vec3::ZERO)
    }
    fn angle_to(self, other: Vec3) -> f64 {
        let d = self.length() * other.length();
        if !(d > 0.0) {
            return 0.0;
        }
        acos((self.dot(other) / d).clamp(-1.0, 1.0))
    }
    fn any_perp(self) -> Vec3 {
        let a = Vec3::new(self.x.abs(), self.y.abs(), self.z.abs());
        let other = if a.x <= a.y && a.x <= a.z {
            Vec3::X
        } else if a.y <= a.z {
            Vec3::Y
        } else {
            Vec3::Z
        };
        self.cross(other)
    }
}

/// The vector operations of the solver on [`Vec2`].
pub(super) trait V2: Sized + Copy {
    /// The length.
    fn len(self) -> f64;
    /// The distance to another point.
    fn dist(self, other: Self) -> f64;
}

impl V2 for Vec2 {
    fn len(self) -> f64 {
        self.length()
    }
    fn dist(self, other: Vec2) -> f64 {
        (self - other).length()
    }
}

/// The point (x, y).
pub(super) fn v2(x: f64, y: f64) -> Vec2 {
    Vec2::new(x, y)
}

/// x to the integer power k (k small), multiplied out.
pub(super) fn powi(x: f64, k: usize) -> f64 {
    (0..k).fold(1.0, |s, _| s * x)
}

/// The knot span of u in a clamped knot vector of n + 1 control points and degree p: the i with knots[i] ≤ u <
/// knots[i + 1], the last span at the end.
pub(super) fn find_span(n: usize, p: usize, u: f64, knots: &[f64]) -> usize {
    if u >= knots[n + 1] {
        let mut i = n;
        while i > p && knots[i] >= knots[n + 1] {
            i -= 1;
        }
        return i;
    }
    if u <= knots[p] {
        let mut i = p;
        while i < n && knots[i + 1] <= knots[p] {
            i += 1;
        }
        return i;
    }
    let (mut lo, mut len) = (p, n + 1 - p);
    while len > 1 {
        let half = len / 2;
        lo = if knots[lo + half] <= u { lo + half } else { lo };
        len -= half;
    }
    lo
}

/// The p + 1 basis functions not zero in span i at u and their derivatives up to nd (at most [`MAX_DERS`]):
/// ders[k][j] for function i − p + j.
pub(super) fn ders_basis_funs<const M: usize>(
    i: usize,
    u: f64,
    p: usize,
    nd: usize,
    knots: &[f64],
    ders: &mut [[f64; M]; MAX_DERS + 1],
) {
    assert!(p < M, "the degree {p} of a basis below {M}");
    let nd = nd.min(MAX_DERS);
    let knots = &knots[i + 1 - p..=i + p];
    let i = p - 1;
    let mut ndu = [[0.0; M]; M];
    let mut left = [0.0; M];
    let mut right = [0.0; M];
    ndu[0][0] = 1.0;
    for j in 1..=p {
        left[j] = u - knots[i + 1 - j];
        right[j] = knots[i + j] - u;
        let mut saved = 0.0;
        for r in 0..j {
            ndu[j][r] = right[r + 1] + left[j - r];
            let temp = ndu[r][j - 1] / ndu[j][r];
            ndu[r][j] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        ndu[j][j] = saved;
    }
    for j in 0..=p {
        ders[0][j] = ndu[j][p];
    }
    for row in ders.iter_mut().take(nd + 1).skip(1) {
        for v in row.iter_mut().take(p + 1) {
            *v = 0.0;
        }
    }
    let mut a = [[0.0; M]; 2];
    for r in 0..=p {
        let (mut s1, mut s2) = (0usize, 1usize);
        a[0][0] = 1.0;
        for k in 1..=nd.min(p) {
            let mut d = 0.0;
            let rk = r as isize - k as isize;
            let pk = p - k;
            if r >= k {
                a[s2][0] = a[s1][0] / ndu[pk + 1][rk as usize];
                d = a[s2][0] * ndu[rk as usize][pk];
            }
            let j1 = if rk >= -1 { 1 } else { (-rk) as usize };
            let j2 = if (r as isize - 1) <= pk as isize { k - 1 } else { p - r };
            for j in j1..=j2 {
                let idx = (rk + j as isize) as usize;
                a[s2][j] = (a[s1][j] - a[s1][j - 1]) / ndu[pk + 1][idx];
                d += a[s2][j] * ndu[idx][pk];
            }
            if r <= pk {
                a[s2][k] = -a[s1][k - 1] / ndu[pk + 1][r];
                d += a[s2][k] * ndu[r][pk];
            }
            ders[k][r] = d;
            std::mem::swap(&mut s1, &mut s2);
        }
    }
    let mut f = p as f64;
    for k in 1..=nd.min(p) {
        for v in ders[k].iter_mut().take(p + 1) {
            *v *= f;
        }
        f *= (p - k) as f64;
    }
}

/// A symmetric positive definite matrix of half bandwidth `b`, its lower triangle within the band, and once
/// [`Banded::factor`] has run its Cholesky factor.
///
/// Row i holds its entries of the columns i − b to i, the diagonal last, in `b + 1` places of one row-major array
/// (the places of columns before the first one stay zero). The factor takes the places of the matrix. A row of the
/// factor and the vector it is applied to are read along stretches of memory, in sums of several parts that the
/// processor runs side by side ([`dot`]), and the substitution backwards runs down a row of the factor as it lies.
///
/// Invariant: every entry added lies within the band; `factored` tells whether `a` holds the factor. Established by
/// [`Banded::add`] and [`Banded::factor`].
///
/// # Cost
/// 8 bytes per place, n · (b + 1) of them. The factor O(n · b²), a solution O(n · b).
#[derive(Clone, Debug)]
pub(super) struct Banded {
    n: usize,
    b: usize,
    a: Vec<f64>,
    factored: bool,
}

impl Banded {
    /// The zero matrix of size n and half bandwidth b.
    pub(super) fn new(n: usize, b: usize) -> Banded {
        Banded {
            n,
            b,
            a: vec![0.0; n * (b + 1)],
            factored: false,
        }
    }

    /// The size.
    pub(super) fn n(&self) -> usize {
        self.n
    }

    /// The half bandwidth.
    pub(super) fn band(&self) -> usize {
        self.b
    }

    /// The place of the entry (i, j), j ≤ i.
    ///
    /// # Preconditions
    /// i − j ≤ the band, i < n.
    #[inline]
    fn place(&self, i: usize, j: usize) -> usize {
        debug_assert!(
            j <= i && i - j <= self.b && i < self.n,
            "({i}, {j}) lies in the band of the matrix"
        );
        i * (self.b + 1) + self.b + j - i
    }

    /// Adds v at (i, j) and (j, i).
    ///
    /// # Preconditions
    /// |i − j| ≤ the band; not factored.
    #[inline]
    pub(super) fn add(&mut self, i: usize, j: usize, v: f64) {
        let (i, j) = if i >= j { (i, j) } else { (j, i) };
        let at = self.place(i, j);
        self.a[at] += v;
    }

    /// The entry at (i, j) (before the factorization); zero beyond the band.
    pub(super) fn get(&self, i: usize, j: usize) -> f64 {
        let (i, j) = if i >= j { (i, j) } else { (j, i) };
        if i - j > self.b { 0.0 } else { self.a[self.place(i, j)] }
    }

    /// Factors the matrix (Cholesky), in place.
    ///
    /// # Errors
    /// [`SolveError::Singular`] where it is not positive definite: a pivot not above [`SINGULAR_PIVOT`] times the
    /// diagonal entry it was made from. That entry bounds the rounding error of the pivot, however large the others
    /// are: beside narrow knot intervals the entries are many orders larger than between wide ones, and both are
    /// determined.
    pub(super) fn factor(&mut self) -> Result<(), SolveError> {
        assert!(!self.factored, "a matrix is factored once");
        let (n, b) = (self.n, self.b);
        let w = b + 1;
        for i in 0..n {
            let first = i.saturating_sub(b);
            // The rows before i, finished, and row i from its first column, in place.
            let (before, tail) = self.a.split_at_mut(i * w);
            let row = &mut tail[..w];
            for j in first..i {
                // Σ L_ik L_jk over the columns of row i before j; row j holds all of them, as j − b ≤ first.
                let at_i = first + b - i;
                let at_j = j * w + first + b - j;
                let len = j - first;
                let s = row[at_i + len] - dot(&row[at_i..at_i + len], &before[at_j..at_j + len]);
                row[at_i + len] = s / before[j * w + b];
            }
            let at_i = first + b - i;
            let used = &row[at_i..b];
            let d = row[b] - dot(used, used);
            if d.is_nan() || d <= SINGULAR_PIVOT * row[b] {
                return Err(SolveError::Singular);
            }
            row[b] = sqrt(d);
        }
        self.factored = true;
        Ok(())
    }

    /// Solves the factored system for the right-hand side y, in place: forward with a row of the factor at a time,
    /// then backwards by taking the column of the unknown just found off the rest.
    ///
    /// # Preconditions
    /// Factored; `y` has the size of the matrix.
    pub(super) fn solve(&self, y: &mut [f64]) {
        assert!(self.factored, "a factored system is solved");
        let (n, b) = (self.n, self.b);
        assert_eq!(y.len(), n, "the right-hand side has the size of the matrix");
        let w = b + 1;
        for i in 0..n {
            let first = i.saturating_sub(b);
            let row = &self.a[i * w..(i + 1) * w];
            let at_i = first + b - i;
            y[i] = (y[i] - dot(&row[at_i..b], &y[first..i])) / row[b];
        }
        for i in (0..n).rev() {
            let first = i.saturating_sub(b);
            let row = &self.a[i * w..(i + 1) * w];
            let at_i = first + b - i;
            let yi = y[i] / row[b];
            y[i] = yi;
            for (yk, l) in y[first..i].iter_mut().zip(&row[at_i..b]) {
                *yk -= l * yi;
            }
        }
    }
}

/// The sum of the products of two slices of equal length: four partial sums over the elements by their place modulo
/// four, which the processor adds side by side, and the sum of these and of the rest. The same on every platform.
///
/// # Preconditions
/// The slices have one length.
#[inline(always)]
fn dot(a: &[f64], b: &[f64]) -> f64 {
    debug_assert_eq!(a.len(), b.len(), "slices of one length");
    let n = a.len();
    let b = &b[..n];
    let whole = n - n % DOT_PARTS;
    let mut parts = [0.0; DOT_PARTS];
    let mut k = 0;
    while k < whole {
        parts[0] += a[k] * b[k];
        parts[1] += a[k + 1] * b[k + 1];
        parts[2] += a[k + 2] * b[k + 2];
        parts[3] += a[k + 3] * b[k + 3];
        k += DOT_PARTS;
    }
    let mut rest = 0.0;
    while k < n {
        rest += a[k] * b[k];
        k += 1;
    }
    (parts[0] + parts[1]) + (parts[2] + parts[3]) + rest
}

/// The partial sums of [`dot`]: the lanes of a vector register of four doubles, about the length of a multiplication's
/// latency in the processor's cycles, so that the products and sums of a long row run side by side.
const DOT_PARTS: usize = 4;

/// Closed polygons in the plane of the domain: the outline of a fill over its parameters, the outer loop
/// counterclockwise and holes clockwise. Each loop closes from its last point back to its first. Or the strip of a
/// band ([`Loops2::band`]): the rectangle [0, l] × [0, w] closed round u, whose sides u = 0 and u = l are one line, the
/// start of the period, which bounds nothing.
///
/// Invariant: `start` holds the index of the first segment of every loop and the total count; a band's strip is its
/// rectangle as one loop, counterclockwise. Established by [`Loops2::new`] and [`Loops2::band`].
#[derive(Clone, Debug)]
pub(super) struct Loops2 {
    pts: Vec<Vec<Vec2>>,
    start: Vec<usize>,
    /// The segments by bands in y: per band the segments whose y-range meets it.
    bands: Vec<Vec<usize>>,
    y0: f64,
    dy: f64,
    /// The length and the width of a band's strip.
    strip: Option<(f64, f64)>,
}

/// Segments per band of the index of a polygon, about.
const SEGMENTS_PER_BAND: usize = 4;

impl Loops2 {
    /// The polygons of `loops`.
    pub(super) fn new(loops: Vec<Vec<Vec2>>) -> Loops2 {
        let mut start = Vec::with_capacity(loops.len() + 1);
        let mut n = 0;
        for l in &loops {
            start.push(n);
            n += l.len();
        }
        start.push(n);
        let (mut y0, mut y1) = (f64::INFINITY, f64::NEG_INFINITY);
        for p in loops.iter().flatten() {
            y0 = y0.min(p.y);
            y1 = y1.max(p.y);
        }
        let count = (n / SEGMENTS_PER_BAND).max(1);
        let dy = if y1 > y0 { (y1 - y0) / count as f64 } else { 1.0 };
        let mut out = Loops2 {
            pts: loops,
            start,
            bands: vec![Vec::new(); count],
            y0,
            dy,
            strip: None,
        };
        for i in 0..n {
            let (a, b) = out.seg(i);
            let (lo, hi) = (out.band_of(a.y.min(b.y)), out.band_of(a.y.max(b.y)));
            for band in lo..=hi {
                out.bands[band].push(i);
            }
        }
        out
    }

    /// The strip of a band of the length l round it and the width w across it.
    ///
    /// # Preconditions
    /// l > 0, w > 0.
    pub(super) fn band(l: f64, w: f64) -> Loops2 {
        let corners = vec![v2(0.0, 0.0), v2(l, 0.0), v2(l, w), v2(0.0, w)];
        Loops2 {
            strip: Some((l, w)),
            ..Loops2::new(vec![corners])
        }
    }

    /// The band of y, clamped to the bands.
    fn band_of(&self, y: f64) -> usize {
        let k = ((y - self.y0) / self.dy).floor();
        if !(k > 0.0) {
            0
        } else {
            (k as usize).min(self.bands.len() - 1)
        }
    }

    /// The loops.
    pub(super) fn loops(&self) -> &[Vec<Vec2>] {
        &self.pts
    }

    /// The segments in all.
    fn len(&self) -> usize {
        self.start[self.pts.len()]
    }

    /// Segment k of loop l.
    fn segment(&self, l: usize, k: usize) -> (Vec2, Vec2) {
        let p = &self.pts[l];
        (p[k], p[(k + 1) % p.len()])
    }

    /// The loop and segment of segment i of all.
    fn locate(&self, i: usize) -> (usize, usize) {
        let l = self.start.partition_point(|&s| s <= i) - 1;
        (l, i - self.start[l])
    }

    /// Segment i of all.
    fn seg(&self, i: usize) -> (Vec2, Vec2) {
        let (l, k) = self.locate(i);
        self.segment(l, k)
    }

    /// The winding number of all loops about q.
    pub(super) fn winding(&self, q: Vec2) -> i32 {
        if self.len() == 0 || q.y < self.y0 {
            return 0;
        }
        self.bands[self.band_of(q.y)]
            .iter()
            .map(|&i| {
                let (a, b) = self.seg(i);
                crossing_sign(a, b, q)
            })
            .sum()
    }

    /// The winding number of loop l about q.
    pub(super) fn loop_winding(&self, l: usize, q: Vec2) -> i32 {
        let p = &self.pts[l];
        (0..p.len())
            .map(|k| {
                let (a, b) = self.segment(l, k);
                crossing_sign(a, b, q)
            })
            .sum()
    }

    /// Whether q lies inside (a winding number other than 0); of a band's strip, at every u as in the middle of the
    /// period.
    pub(super) fn contains(&self, q: Vec2) -> bool {
        match self.strip {
            Some((l, _)) => self.winding(v2(0.5 * l, q.y)) != 0,
            None => self.winding(q) != 0,
        }
    }

    /// The distance of q from the nearest segment; of a band's strip, from the nearer of its lines v = 0 and v = w.
    pub(super) fn boundary_dist(&self, q: Vec2) -> f64 {
        if let Some((_, w)) = self.strip {
            return q.y.abs().min((w - q.y).abs());
        }
        (0..self.len())
            .map(|i| {
                let (a, b) = self.seg(i);
                seg_dist(a, b, q)
            })
            .fold(f64::INFINITY, f64::min)
    }

    /// The signed area of all loops (counterclockwise positive).
    pub(super) fn area(&self) -> f64 {
        (0..self.pts.len()).map(|l| self.loop_area(l)).sum()
    }

    /// The signed area of loop l.
    pub(super) fn loop_area(&self, l: usize) -> f64 {
        let p = &self.pts[l];
        let n = p.len();
        let mut a = 0.0;
        for i in 0..n {
            a += p[i].cross(p[(i + 1) % n]);
        }
        0.5 * a
    }

    /// Whether two segments cross (touching does not count): neighbours in a loop only where they fold onto each
    /// other.
    pub(super) fn crosses_itself(&self) -> bool {
        let n = self.len();
        let boxes: Vec<(f64, f64, f64, f64)> = (0..n)
            .map(|i| {
                let (a, b) = self.seg(i);
                (a.x.min(b.x), a.x.max(b.x), a.y.min(b.y), a.y.max(b.y))
            })
            .collect();
        let mut order: Vec<usize> = (0..n).collect();
        order.sort_by(|&a, &b| boxes[a].0.total_cmp(&boxes[b].0));
        for (k, &i) in order.iter().enumerate() {
            for &j in &order[k + 1..] {
                if boxes[j].0 > boxes[i].1 {
                    break;
                }
                if boxes[j].2 > boxes[i].3 || boxes[i].2 > boxes[j].3 {
                    continue;
                }
                let (i, j) = (i.min(j), i.max(j));
                if self.meet(i, j).is_some_and(|touch| !touch) {
                    return true;
                }
            }
        }
        false
    }

    /// Whether segments i and j meet, and whether only in a touch.
    fn meet(&self, i: usize, j: usize) -> Option<bool> {
        let ((li, ki), (lj, kj)) = (self.locate(i), self.locate(j));
        let (p, q) = (self.seg(i), self.seg(j));
        let n = self.pts[li].len();
        if li == lj && (kj == (ki + 1) % n || ki == (kj + 1) % n) {
            let ((a, m), (_, c)) = if kj == (ki + 1) % n { (p, q) } else { (q, p) };
            let folds =
                orient(a, m, c) == Ordering::Equal && ((c != m && in_box(a, m, c)) || (a != m && in_box(m, c, a)));
            return folds.then_some(true);
        }
        segments_meet(p.0, p.1, q.0, q.1)
    }
}

/// The sign an upward or downward crossing of the ray from q along +x by segment ab adds to the winding number.
fn crossing_sign(a: Vec2, b: Vec2, q: Vec2) -> i32 {
    if a.y <= q.y {
        if b.y > q.y && orient(a, b, q) == Ordering::Greater {
            return 1;
        }
    } else if b.y <= q.y && orient(a, b, q) == Ordering::Less {
        return -1;
    }
    0
}

/// The distance of q from segment ab.
fn seg_dist(a: Vec2, b: Vec2, q: Vec2) -> f64 {
    let ab = b - a;
    let l2 = ab.dot(ab);
    let t = if l2 > 0.0 {
        ((q - a).dot(ab) / l2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (a + ab * t - q).length()
}

/// Whether c lies in the box of a and b.
fn in_box(a: Vec2, b: Vec2, c: Vec2) -> bool {
    c.x >= a.x.min(b.x) && c.x <= a.x.max(b.x) && c.y >= a.y.min(b.y) && c.y <= a.y.max(b.y)
}

/// The sign of the turn of a, b, c as a number.
fn turn(a: Vec2, b: Vec2, c: Vec2) -> i32 {
    match orient(a, b, c) {
        Ordering::Greater => 1,
        Ordering::Less => -1,
        Ordering::Equal => 0,
    }
}

/// Whether segments pq and rs meet, and whether only in a touch (an end on the other).
fn segments_meet(p: Vec2, q: Vec2, r: Vec2, s: Vec2) -> Option<bool> {
    let (d1, d2) = (turn(r, s, p), turn(r, s, q));
    if d1 * d2 > 0 {
        return None;
    }
    let (d3, d4) = (turn(p, q, r), turn(p, q, s));
    if d3 * d4 > 0 {
        return None;
    }
    if d1 != 0 && d2 != 0 && d3 != 0 && d4 != 0 {
        return Some(false);
    }
    [(d1, p, r, s), (d2, q, r, s), (d3, r, p, q), (d4, s, p, q)]
        .into_iter()
        .find(|&(d, c, a, b)| d == 0 && in_box(a, b, c))
        .map(|_| true)
}

/// The square root (re-exported for the solver).
pub(super) fn root(x: f64) -> f64 {
    sqrt(x)
}
