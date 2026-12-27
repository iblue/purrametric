//! A Surface over the unit square, read once on a lattice of places ([`SquareLattice`]), for the fits of many nets to it.
//!
//! A search for the spans of a net fits net after net to the same Surface, each at places of its own, and a point of the
//! Surface can be costly: a loft along guides, seen through the map of four sides, takes some microseconds, and a net of
//! 39 × 4 spans asks for 83 000. The lattice holds as many points as the shape needs, and gives every other one by
//! interpolation.
//!
//! **Construction.** Places per direction divide the square into cells. In a cell the Surface is the polynomial of degree
//! [`DEGREE`] per direction through its points at the places −cos(kπ / [`DEGREE`]) of the cell, the ends included, so
//! two cells share the points between them. The lattice begins with the cells the caller names, whose borders are the
//! lines at which the Surface bends without being smooth, e.g. the joints of the sides. Then, until no cell is rough:
//!
//! | A line of points along a direction through a cell | What happens |
//! |---|---|
//! | the last two coefficients of its Chebyshev series are together at most [`FIT_ACCURACY`] | the cell stays |
//! | they are larger | the cells between the two places of that direction are halved, over the whole square |
//! | the halves would take more than [`MOST_POINTS`] points in all | there is no lattice |
//!
//! The coefficients of a smooth line fall from one to the next, so the two last ones are about what is left out. That
//! is an estimate and no bound: a bump between the places of a cell stays unseen. A net that counts is therefore fitted
//! to the Surface itself in the end.

use std::cmp::Ordering;
use std::f64::consts::PI;

use pm_numerics::{Comparison, FIT_ACCURACY, Vec3, classify, compare_exact, cos, same_parameter};

/// The degree of the polynomial of a cell along each direction: at eight, halving a cell brings a smooth line nearer by
/// 2⁹ ≈ 500, and a curvature that jumps inside a cell costs no more points than at a higher degree.
const DEGREE: usize = 8;

/// The number of places of a cell along a direction.
const NODES: usize = DEGREE + 1;

/// The most points of a lattice: 2¹⁶, fewer than a single fit of 39 × 4 spans of degree 5 asks for, so that a lattice
/// that is given up costs less than the first large net of the search.
const MOST_POINTS: usize = 1 << 16;

/// The places of a lattice along one direction.
///
/// Invariant: `breaks` ascend from 0 to 1; `nodes` are the [`NODES`] places of each interval between them, one interval
/// after the other, those between two intervals once. Established by [`LatticeAxis::new`].
#[derive(Clone, Debug, PartialEq)]
struct LatticeAxis {
    breaks: Vec<f64>,
    nodes: Vec<f64>,
}

impl LatticeAxis {
    /// The places of the intervals between `breaks`.
    fn new(breaks: Vec<f64>) -> LatticeAxis {
        let mut nodes = vec![breaks[0]];
        for pair in breaks.windows(2) {
            let (middle, half) = (0.5 * (pair[0] + pair[1]), 0.5 * (pair[1] - pair[0]));
            nodes.extend((1..DEGREE).map(|k| middle - half * cos(k as f64 * PI / DEGREE as f64)));
            nodes.push(pair[1]);
        }
        LatticeAxis { breaks, nodes }
    }

    /// The places with the intervals `rough` halved.
    fn halved(&self, rough: &[bool]) -> LatticeAxis {
        let mut breaks = vec![self.breaks[0]];
        for (pair, &is_rough) in self.breaks.windows(2).zip(rough) {
            if is_rough {
                breaks.push(0.5 * (pair[0] + pair[1]));
            }
            breaks.push(pair[1]);
        }
        LatticeAxis::new(breaks)
    }

    /// The first place of the interval that holds `x`, and by how much each of its places counts at `x`: the weights of
    /// the polynomial through their points, in the barycentric form.
    fn weights(&self, x: f64) -> (usize, [f64; NODES]) {
        let order =
            |a: f64, b: f64| compare_exact(a, b, "a place against those of the lattice, which it may be one of");
        let interval = self.breaks[1..self.breaks.len() - 1].partition_point(|&b| order(b, x) != Ordering::Greater);
        let first = interval * DEGREE;
        let places = &self.nodes[first..first + NODES];
        let mut weights = [0.0; NODES];
        if let Some(k) = places.iter().position(|&place| order(place, x) == Ordering::Equal) {
            weights[k] = 1.0;
            return (first, weights);
        }
        for (k, (weight, &place)) in weights.iter_mut().zip(places).enumerate() {
            let at_end = if k == 0 || k == DEGREE { 0.5 } else { 1.0 };
            let sign = if k % 2 == 0 { 1.0 } else { -1.0 };
            *weight = sign * at_end / (x - place);
        }
        let sum: f64 = weights.iter().sum();
        (first, weights.map(|weight| weight / sum))
    }

    /// Per place of `next` the index of the same place here, if there is one.
    fn kept_in(&self, next: &LatticeAxis) -> Vec<Option<usize>> {
        let mut own = 0;
        let kept = next.nodes.iter().map(|&place| {
            let is_before = |&k: &usize| {
                self.nodes.get(k).is_some_and(|&at| {
                    compare_exact(at, place, "places computed alike from the same breaks") == Ordering::Less
                })
            };
            while is_before(&own) {
                own += 1;
            }
            let at = self.nodes.get(own)?;
            (compare_exact(*at, place, "places computed alike from the same breaks") == Ordering::Equal).then_some(own)
        });
        kept.collect()
    }
}

/// How far the polynomial through the points of a line at the places of a cell is about from the line, in mm: the sum of
/// the last two coefficients of its Chebyshev series.
fn left_out(points: [Vec3; NODES]) -> f64 {
    let coefficient = |order: usize, scale: f64| {
        let sum = points.iter().enumerate().fold(Vec3::ZERO, |sum, (k, &point)| {
            let at_end = if k == 0 || k == DEGREE { 0.5 } else { 1.0 };
            sum + point * (at_end * cos((order * k) as f64 * PI / DEGREE as f64))
        });
        (sum * (scale / DEGREE as f64)).length()
    };
    coefficient(DEGREE, 1.0) + coefficient(DEGREE - 1, 2.0)
}

/// The points of a Surface over the unit square on a lattice of places that gives its point at every other place (see the
/// module).
///
/// Invariant: `points` has one point per pair of places, those of one s together. Established by [`SquareLattice::new`].
#[derive(Clone, Debug, PartialEq)]
pub struct SquareLattice {
    axes: [LatticeAxis; 2],
    points: Vec<Vec3>,
}

impl SquareLattice {
    /// The lattice of a Surface over the unit square, fine enough that the points between its places are off by about
    /// [`FIT_ACCURACY`]; none where that takes more than [`MOST_POINTS`] points.
    ///
    /// # Parameters
    /// - `grid`: the points of the Surface at a grid of places, those along s and those along t, row by row (the places
    ///   of one s together); the same Surface in every call.
    /// - `bends`: per direction the places in [0, 1] at which the Surface may bend without being smooth, in any order;
    ///   the ends and places named twice count once.
    ///
    /// # Errors
    /// The first error of `grid`.
    ///
    /// # Cost
    /// Every point of the lattice once, and those of the cells that were halved.
    ///
    /// # Examples
    /// ```
    /// use std::cell::Cell;
    /// use std::convert::Infallible;
    ///
    /// use pm_geometric_algorithms::SquareLattice;
    /// use pm_numerics::{Vec3, sin_cos};
    ///
    /// // A quarter of a cylinder of radius 10.
    /// let read = Cell::new(0);
    /// let point = |s: f64, t: f64| {
    ///     let (sin, cos) = sin_cos(s * std::f64::consts::FRAC_PI_2);
    ///     Vec3::new(10.0 * cos, 10.0 * sin, 20.0 * t)
    /// };
    /// let grid = |ss: &[f64], ts: &[f64]| {
    ///     read.set(read.get() + ss.len() * ts.len());
    ///     Ok::<_, Infallible>(ss.iter().flat_map(|&s| ts.iter().map(move |&t| point(s, t))).collect())
    /// };
    /// let Ok(lattice) = SquareLattice::new(grid, [&[], &[]]);
    /// let lattice = lattice.expect("a smooth Surface");
    /// assert!(lattice.point(0.3, 0.7).dist(point(0.3, 0.7)) < 1e-6);
    /// assert!(read.get() < 400);
    /// ```
    pub fn new<E>(
        grid: impl Fn(&[f64], &[f64]) -> Result<Vec<Vec3>, E>,
        bends: [&[f64]; 2],
    ) -> Result<Option<SquareLattice>, E> {
        let axes = bends.map(|places| {
            let mut breaks: Vec<f64> = places.iter().copied().chain([0.0, 1.0]).collect();
            breaks.sort_by(|a, b| compare_exact(*a, *b, "places of the unit square, sorted"));
            breaks.dedup_by(|b, a| same_parameter(*a, *b));
            // Of a place at an end and the end, the end stays.
            let last = breaks.len() - 1;
            (breaks[0], breaks[last]) = (0.0, 1.0);
            LatticeAxis::new(breaks)
        });
        let points = grid(&axes[0].nodes, &axes[1].nodes)?;
        let mut lattice = SquareLattice { axes, points };
        loop {
            let rough = [0, 1].map(|d| lattice.rough(d));
            if !rough.iter().flatten().any(|&is_rough| is_rough) {
                return Ok(Some(lattice));
            }
            let next = [0, 1].map(|d| lattice.axes[d].halved(&rough[d]));
            if next[0].nodes.len() * next[1].nodes.len() > MOST_POINTS {
                return Ok(None);
            }
            lattice = lattice.finer(next, &grid)?;
        }
    }

    /// Per interval of the direction `d` whether a line of points along it is not followed there.
    fn rough(&self, d: usize) -> Vec<bool> {
        let [n, m] = [0, 1].map(|d| self.axes[d].nodes.len());
        let (step, across) = if d == 0 { (m, m) } else { (1, n) };
        let line = |x: usize| if d == 0 { x } else { x * m };
        (0..self.axes[d].breaks.len() - 1)
            .map(|interval| {
                (0..across).any(|x| {
                    let first = line(x) + interval * DEGREE * step;
                    let points = std::array::from_fn(|k| self.points[first + k * step]);
                    classify(left_out(points), FIT_ACCURACY) == Comparison::Greater
                })
            })
            .collect()
    }

    /// The lattice at the places `axes`, with the points it shares with this one taken from it.
    fn finer<E>(
        &self,
        axes: [LatticeAxis; 2],
        grid: &impl Fn(&[f64], &[f64]) -> Result<Vec<Vec3>, E>,
    ) -> Result<SquareLattice, E> {
        let kept = [0, 1].map(|d| self.axes[d].kept_in(&axes[d]));
        let [n, m] = [0, 1].map(|d| axes[d].nodes.len());
        let mut points = vec![Vec3::ZERO; n * m];
        for (a, k) in kept[0].iter().enumerate() {
            for (b, l) in kept[1].iter().enumerate() {
                if let (Some(k), Some(l)) = (k, l) {
                    points[a * m + b] = self.points[k * self.axes[1].nodes.len() + l];
                }
            }
        }
        // The rows of a new s whole, then in the other rows the places of a new t.
        let indices = |d: usize, is_new: bool| -> Vec<usize> {
            let found = kept[d].iter().enumerate().filter(|(_, kept)| kept.is_none() == is_new);
            found.map(|(k, _)| k).collect()
        };
        let mut read = |rows: Vec<usize>, columns: Vec<usize>| {
            if rows.is_empty() || columns.is_empty() {
                return Ok(());
            }
            let at = |d: usize, indices: &[usize]| indices.iter().map(|&k| axes[d].nodes[k]).collect::<Vec<_>>();
            let found = grid(&at(0, &rows), &at(1, &columns))?;
            for (row, found) in rows.iter().zip(found.chunks(columns.len())) {
                for (column, &point) in columns.iter().zip(found) {
                    points[row * m + column] = point;
                }
            }
            Ok(())
        };
        read(indices(0, true), (0..m).collect())?;
        read(indices(0, false), indices(1, true))?;
        Ok(SquareLattice { axes, points })
    }

    /// The points of the Surface at a grid of places, row by row, those of one s together: that of (`ss[a]`, `ts[b]`) at
    /// a · `ts.len()` + b.
    ///
    /// # Preconditions
    /// The places lie in [0, 1].
    ///
    /// # Cost
    /// Nine products per place of the grid and per place of the lattice along s and of `ts`; no point of the Surface.
    ///
    /// # Examples
    /// ```
    /// use std::convert::Infallible;
    ///
    /// use pm_geometric_algorithms::SquareLattice;
    /// use pm_numerics::Vec3;
    ///
    /// let plane = |ss: &[f64], ts: &[f64]| {
    ///     Ok::<_, Infallible>(ss.iter().flat_map(|&s| ts.iter().map(move |&t| Vec3::new(s, t, 0.0))).collect())
    /// };
    /// let Ok(lattice) = SquareLattice::new(plane, [&[], &[]]);
    /// let grid = lattice.expect("a plane").grid(&[0.0, 0.3], &[0.2, 0.4, 1.0]);
    /// assert!(grid[4].dist(Vec3::new(0.3, 0.4, 0.0)) < 1e-14);
    /// ```
    pub fn grid(&self, ss: &[f64], ts: &[f64]) -> Vec<Vec3> {
        let m = self.axes[1].nodes.len();
        let mixed = |points: &mut dyn Iterator<Item = Vec3>, weights: &[f64; NODES]| {
            points
                .zip(weights)
                .fold(Vec3::ZERO, |sum, (point, &weight)| sum + point * weight)
        };
        let across: Vec<_> = ts.iter().map(|&t| self.axes[1].weights(t)).collect();
        let rows: Vec<Vec<Vec3>> = self
            .points
            .chunks(m)
            .map(|row| {
                let at = |(first, weights): &(usize, [f64; NODES])| {
                    mixed(&mut row[*first..first + NODES].iter().copied(), weights)
                };
                across.iter().map(at).collect()
            })
            .collect();
        let mut points = Vec::with_capacity(ss.len() * ts.len());
        for &s in ss {
            let (first, weights) = self.axes[0].weights(s);
            let rows = &rows[first..first + NODES];
            points.extend((0..ts.len()).map(|b| mixed(&mut rows.iter().map(|row| row[b]), &weights)));
        }
        points
    }

    /// The point of the Surface at the place (`s`, `t`), the same as [`SquareLattice::grid`] gives there.
    ///
    /// # Preconditions
    /// The place lies in the unit square.
    ///
    /// # Cost
    /// 90 products; no point of the Surface.
    ///
    /// # Examples
    /// ```
    /// use std::convert::Infallible;
    ///
    /// use pm_geometric_algorithms::SquareLattice;
    /// use pm_numerics::Vec3;
    ///
    /// let bowl = |ss: &[f64], ts: &[f64]| {
    ///     let row = |s: f64| ts.iter().map(move |&t| Vec3::new(s, t, s * s + t * t));
    ///     Ok::<_, Infallible>(ss.iter().flat_map(|&s| row(s)).collect())
    /// };
    /// let Ok(lattice) = SquareLattice::new(bowl, [&[], &[]]);
    /// assert!(lattice.expect("a bowl").point(0.5, 0.25).dist(Vec3::new(0.5, 0.25, 0.3125)) < 1e-14);
    /// ```
    pub fn point(&self, s: f64, t: f64) -> Vec3 {
        let m = self.axes[1].nodes.len();
        let [(row, along), (column, across)] = [self.axes[0].weights(s), self.axes[1].weights(t)];
        along.iter().enumerate().fold(Vec3::ZERO, |sum, (k, &weight)| {
            let first = (row + k) * m + column;
            let points = self.points[first..first + NODES].iter().zip(&across);
            sum + points.fold(Vec3::ZERO, |sum, (&point, &weight)| sum + point * weight) * weight
        })
    }
}

#[cfg(test)]
mod tests {
    use std::cell::Cell;
    use std::convert::Infallible;

    use pm_numerics::sin_cos;

    use super::*;

    /// The points of `point` at a grid of places.
    fn grid_of(point: impl Fn(f64, f64) -> Vec3) -> impl Fn(&[f64], &[f64]) -> Result<Vec<Vec3>, Infallible> {
        move |ss, ts| {
            let place = ss.iter().flat_map(|&s| ts.iter().map(move |&t| (s, t)));
            Ok(place.map(|(s, t)| point(s, t)).collect())
        }
    }

    fn lattice(point: impl Fn(f64, f64) -> Vec3, bends: [&[f64]; 2]) -> Option<SquareLattice> {
        let Ok(found) = SquareLattice::new(grid_of(point), bends);
        found
    }

    /// The largest distance of `lattice` from `point` at 101 × 101 places.
    fn off(lattice: &SquareLattice, point: impl Fn(f64, f64) -> Vec3) -> f64 {
        let places: Vec<f64> = (0..=100).map(|k| f64::from(k) / 100.0).collect();
        let Ok(exact) = grid_of(&point)(&places, &places);
        let found = lattice.grid(&places, &places);
        let gaps = found.iter().zip(&exact).map(|(a, b)| a.dist(*b));
        gaps.fold(0.0, f64::max)
    }

    /// A line of length 60 that runs into an arc of `radius` at the share `joint`, by the share of 100 mm in all.
    fn line_into_arc(radius: f64, joint: f64) -> impl Fn(f64) -> Vec3 {
        move |s| {
            let past = 100.0 * (s - joint);
            if past <= 0.0 {
                return Vec3::new(past, 0.0, 0.0);
            }
            let (sin, cos) = sin_cos(past / radius);
            Vec3::new(radius * sin, radius * (1.0 - cos), 0.0)
        }
    }

    #[test]
    fn a_polynomial_of_the_degree_of_a_cell_takes_one_cell() {
        // Of degree 6 along s and 4 along t.
        let height = |s: f64, t: f64| 5.0 * (s * s * s) * (s * s * s) * (t * t) * (t * t) - s * t;
        let point = |s: f64, t: f64| Vec3::new(30.0 * s, 20.0 * t, height(s, t));
        let found = lattice(point, [&[], &[]]).expect("a polynomial");
        assert_eq!(found.points.len(), NODES * NODES);
        assert!(off(&found, point) < 1e-12);
        assert!(found.point(0.37, 0.81).dist(point(0.37, 0.81)) < 1e-12);
    }

    #[test]
    fn the_places_of_the_lattice_give_its_own_points() {
        let point = |s: f64, t: f64| Vec3::new(s, t, t / (1.2 - s));
        let found = lattice(point, [&[0.4], &[]]).expect("a smooth Surface");
        let [ss, ts] = [0, 1].map(|d| found.axes[d].nodes.clone());
        assert_eq!(found.grid(&ss, &ts), found.points);
        assert_eq!(ss.first(), Some(&0.0));
        assert_eq!(ss.last(), Some(&1.0));
        assert!(ss.windows(2).all(|pair| pair[0] < pair[1]));
    }

    #[test]
    fn a_cell_that_is_rough_is_halved_until_it_is_followed() {
        // A bump a tenth of the square wide, along s only.
        let point = |s: f64, t: f64| Vec3::new(50.0 * s, 20.0 * t, 1.0 / (1.0 + 400.0 * (s - 0.3) * (s - 0.3)));
        let found = lattice(point, [&[], &[]]).expect("a smooth Surface");
        assert!(off(&found, point) < 10.0 * FIT_ACCURACY);
        let [along, across] = [0, 1].map(|d| found.axes[d].breaks.len() - 1);
        assert!(along > 4 && across == 1, "{along} × {across} cells");
        // The cells are narrow at the bump and wide away from it.
        let widths: Vec<f64> = found.axes[0].breaks.windows(2).map(|pair| pair[1] - pair[0]).collect();
        assert!(widths[0] < widths[widths.len() - 1], "{widths:?}");
    }

    #[test]
    fn a_jump_of_the_curvature_at_a_named_place_costs_no_cells() {
        let curve = line_into_arc(24.0, 0.6);
        let point = |s: f64, t: f64| curve(s) + Vec3::Z * (30.0 * t);
        let named = lattice(point, [&[0.6], &[]]).expect("two smooth pieces");
        assert!(off(&named, point) < 10.0 * FIT_ACCURACY);
        assert!(named.axes[0].breaks.len() <= 5, "{:?}", named.axes[0].breaks);
        // Named or not, it is followed.
        let found = lattice(point, [&[], &[]]).expect("found by halving");
        assert!(off(&found, point) < 10.0 * FIT_ACCURACY);
        assert!(found.points.len() > named.points.len());
    }

    #[test]
    fn places_named_twice_and_the_ends_count_once() {
        let point = |s: f64, t: f64| Vec3::new(s, t, 0.0);
        let found = lattice(point, [&[1.0, 0.5, 0.0, 0.5 + 1e-15], &[1.0 - 1e-15]]).expect("a plane");
        assert_eq!(found.axes[0].breaks, [0.0, 0.5, 1.0]);
        assert_eq!(found.axes[1].breaks, [0.0, 1.0]);
    }

    #[test]
    fn a_step_has_no_lattice_and_is_given_up_early() {
        let read = Cell::new(0);
        let point = |s: f64, t: f64| Vec3::new(s, t, if s * 7.0 + t * 3.0 > 4.0 { 1.0 } else { 0.0 });
        let grid = |ss: &[f64], ts: &[f64]| {
            read.set(read.get() + ss.len() * ts.len());
            grid_of(point)(ss, ts)
        };
        let Ok(found) = SquareLattice::new(grid, [&[], &[]]);
        assert_eq!(found, None);
        assert!(read.get() < 2 * MOST_POINTS, "{} points read", read.get());
    }

    #[test]
    fn an_error_of_the_surface_ends_the_reading() {
        let refused = |_: &[f64], _: &[f64]| Err::<Vec<Vec3>, _>("outside");
        assert_eq!(SquareLattice::new(refused, [&[], &[]]), Err("outside"));
    }
}
