//! Polynomial charts for the motion of the spring on a support.

use super::*;
use crate::bernstein::{SEGMENT_CAPACITY, blossom_on, derivative_coefficient_ranges};
use crate::derivatives::slot;

/// The second fundamental form uses partials through order two.
const PARTIALS: usize = 3;

/// The first excluded slot follows all partials through order two.
const NETS: usize = slot(PARTIALS, 0);

/// Convert the independent argument of a polynomial to the unit interval.
pub(super) fn coordinate<const N: usize>(u: Jet<Range, N>, (a, b): (f64, f64)) -> Jet<Range, N> {
    let constant = <Jet<Range, N> as JetScalar>::constant;
    u.minus(constant(a)).over(constant(b).minus(constant(a)))
}

/// Coefficients in powers of the displacement from the centre of
/// the unit interval. The k-th coefficient is the value of the
/// k-th hodograph at one half divided by k factorial.
pub(super) fn centred_coefficients(cs: &mut [[Range; 3]]) {
    let domain = (0.0, 1.0);
    let mut result = [[Range::point(0.0); 3]; SEGMENT_CAPACITY];
    let mut factorial = Range::point(1.0);
    derivative_coefficient_ranges::<3, SEGMENT_CAPACITY>(cs, domain, domain, |k, p| {
        if k >= cs.len() {
            return;
        }
        if k > 0 {
            factorial = factorial.scaled(k as f64);
        }
        let mid = blossom_on(p, std::iter::repeat_n((), p.len() - 1), |a, b, _| {
            std::array::from_fn(|i| a[i].plus(b[i]).scaled(0.5))
        });
        result[k] = mid.map(|c| c.over(factorial));
    });
    cs.copy_from_slice(&result[..cs.len()]);
}

/// Horner evaluation in the centred variable. In a tensor product
/// the coefficients already include the motion in the other coordinate.
pub(super) fn value<const N: usize>(
    count: usize,
    control: impl Fn(usize) -> Jet3<Range, N>,
    t: Jet<Range, N>,
) -> Jet3<Range, N> {
    let h = t.minus(<Jet<Range, N> as JetScalar>::constant(0.5));
    (0..count - 1)
        .rev()
        .fold(control(count - 1), |acc, i| acc.times(h).plus(control(i)))
}

/// Columns of the six tensor polynomials S, Sᵤ, Sᵥ, Sᵤᵤ, Sᵤᵥ and Sᵥᵥ.
/// The chart constructor forms each mixed hodograph before taking
/// any hull of parameters.
pub(super) struct Chart {
    side: NormalSide,
    u: (f64, f64),
    v: (f64, f64),
    nets: [Vec<[Range; 3]>; NETS],
    columns: [usize; NETS],
    levers: [f64; 2],
}

impl Chart {
    /// Use the polynomial itself only where the complete correction
    /// box lies on one patch and the Surface gives it without displacement.
    pub(super) fn over(surface: &Surface, side: NormalSide, region: pm_numerics::Box2) -> Option<Self> {
        let (patch, displacement) = surface.exact_piece(region)?;
        let (m, n) = patch.degrees();
        let exact = pm_numerics::equal_exact(&displacement.value(), &0.0, "a zero bound certifies the same map");
        (exact && !patch.is_rational() && m < SEGMENT_CAPACITY && n < SEGMENT_CAPACITY).then(|| Self::new(&patch, side))
    }

    fn new(p: &Patch, side: NormalSide) -> Self {
        let (m, n) = p.degrees();
        let region = p.region();
        let u = (region.min.x, region.max.x);
        let v = (region.min.y, region.max.y);
        assert!(
            !p.is_rational() && m < SEGMENT_CAPACITY && n < SEGMENT_CAPACITY,
            "a polynomial chart with degrees fitting the Bernstein buffers"
        );
        let zero = [Range::point(0.0); 3];
        let mut nets = std::array::from_fn(|_| Vec::new());
        let mut columns = [0; NETS];
        let mut rows = std::array::from_fn::<_, PARTIALS, _>(|_| Vec::new());
        for i in 0..=m {
            let mut row = [zero; SEGMENT_CAPACITY];
            for (j, c) in row[..=n].iter_mut().enumerate() {
                *c = Range::coordinates_of(p.point(i, j));
            }
            derivative_coefficient_ranges::<3, PARTIALS>(&row[..=n], v, v, |k, cs| rows[k].extend_from_slice(cs));
        }
        // Store columns consecutively. Indices within one total order
        // run from the pure u derivative to the pure v derivative.
        for (j, net) in rows.iter().enumerate() {
            let width = net.len() / (m + 1);
            for k in 0..width {
                let mut column = [zero; SEGMENT_CAPACITY];
                for (i, c) in column[..=m].iter_mut().enumerate() {
                    *c = net[i * width + k];
                }
                derivative_coefficient_ranges::<3, PARTIALS>(&column[..=m], u, u, |i, cs| {
                    let order = i + j;
                    if order < PARTIALS {
                        let index = slot(i, j);
                        nets[index].extend_from_slice(cs);
                        columns[index] = cs.len();
                    }
                });
            }
        }
        let levers = [slot(1, 0), slot(0, 1)].map(|i| {
            nets[i]
                .iter()
                .fold(UpperBound::ZERO, |a, p| a.larger(UpperBound::length_over(*p)))
                .value()
        });
        // The hulls of the Bernstein derivatives give the coordinate
        // levers. Convert both axes only after computing those bounds.
        for (net, h) in nets.iter_mut().zip(columns) {
            for column in net.chunks_exact_mut(h) {
                centred_coefficients(column);
            }
            let width = net.len() / h;
            for j in 0..h {
                let mut row = [zero; SEGMENT_CAPACITY];
                for (i, p) in row[..width].iter_mut().enumerate() {
                    *p = net[i * h + j];
                }
                centred_coefficients(&mut row[..width]);
                for (i, p) in row[..width].iter().enumerate() {
                    net[i * h + j] = *p;
                }
            }
        }
        Self {
            side,
            u,
            v,
            nets,
            columns,
            levers,
        }
    }
}

impl Support for Chart {
    fn levers(&self) -> [f64; 2] {
        self.levers
    }

    fn at<const N: usize>(&self, uv: [Jet<Range, N>; 2]) -> Option<(Jet3<Range, N>, Form<N>)> {
        let [u, v] = [coordinate(uv[0], self.u), coordinate(uv[1], self.v)];
        let [point, a, b, aa, ab, bb] = std::array::from_fn(|i| {
            let cs = &self.nets[i];
            let h = self.columns[i];
            value(cs.len() / h, |k| value(h, |j| Jet3::constant(cs[k * h + j]), u), v)
        });
        Some((point, Form::from_partials([a, b, aa, ab, bb], self.side)?))
    }
}

#[cfg(any(test, feature = "test-support"))]
pub use reference::PolynomialSections;

#[cfg(any(test, feature = "test-support"))]
mod reference {
    //! A fully prescribed polynomial reference, including its guide.
    use super::*;
    use crate::BlendSurface;

    /// A coordinate polynomial or its hodograph on a fixed interval.
    /// Derive before substituting the moving parameter. The control
    /// differences then depend only on the stored data.
    struct Polynomial {
        interval: (f64, f64),
        controls: Vec<[Range; 3]>,
    }

    impl Polynomial {
        fn at<const N: usize>(&self, u: Jet<Range, N>) -> Jet3<Range, N> {
            let t = coordinate(u, self.interval);
            value(self.controls.len(), |i| Jet3::constant(self.controls[i]), t)
        }
    }

    /// The guide and its hodograph over the same interval.
    struct Path([Polynomial; 2]);

    impl Path {
        fn new(curve: &Segment<Vec3>) -> Self {
            let mut polynomials = std::array::from_fn(|_| Polynomial {
                interval: curve.range(),
                controls: Vec::new(),
            });
            curve.polynomial_controls_over::<2>(curve.range(), |k, cs| {
                polynomials[k].controls.extend_from_slice(cs);
            });
            for polynomial in &mut polynomials {
                centred_coefficients(&mut polynomial.controls);
            }
            Self(polynomials)
        }
    }

    impl Course for Path {
        fn point_and_tangent<const N: usize>(&self, u: Jet<Range, N>) -> [Jet3<Range, N>; 2] {
            self.0.each_ref().map(|p| p.at(u))
        }
        fn divisions(&self, a: f64, b: f64) -> Vec<f64> {
            vec![a, b]
        }
    }

    /// Moving curvature sections on one smooth polynomial chart of each
    /// support. Both contacts may move in both parameters and both normal
    /// curvatures may vary. The constructor prepares the mixed hodographs
    /// once for all comparisons on the interval.
    pub struct PolynomialSections<'a>(Motion<'a, FULL, Pair<Chart>, Path>);

    impl<'a> PolynomialSections<'a> {
        /// Prepare the reference on the guide and the two oriented supports.
        ///
        /// # Parameters
        /// - `blend` supplies the oriented supports, guide interval and size law.
        /// - `charts` give the support polynomials in the same UV frames as the stations.
        /// - `path` is the guide polynomial in its original parameter.
        /// - `shape` is the share of the turn in the transitions.
        ///
        /// # Returns
        /// The equations of the rolling ball and the section on these charts.
        ///
        /// # Preconditions
        /// The support polynomials and the guide are regular and have positive
        /// parameter widths. Their degrees fit the segment buffers. The supplied
        /// polynomials define the reference throughout the interval, including
        /// their continuation. The guide spans the entire size law. The ball size
        /// is positive and 0 < shape ≤ 1.
        ///
        /// # Cost
        /// For support degrees m and n and guide degree d the centred
        /// expansions take O(mn(m²+n²) + d³) work and O(mn+d) storage.
        ///
        /// # Examples
        /// ```
        /// # #[cfg(feature = "test-support")]
        /// # fn prepare(blend:&pm_geometry::BlendSurface, charts:[&pm_geometry::Patch;2],
        /// # path:&pm_geometry::Segment<pm_numerics::Vec3>) {
        /// use pm_geometry::test_support::PolynomialSections;
        /// let sections = PolynomialSections::new(blend, charts, path, 0.5);
        /// # }
        /// ```
        pub fn new(blend: &'a BlendSurface, charts: [&Patch; 2], path: &Segment<Vec3>, shape: f64) -> Self {
            let pair = Pair(std::array::from_fn(|i| {
                let BlendSupport::Surface(_, side) = [blend.left(), blend.right()][i] else {
                    panic!("the ball has two Surface supports")
                };
                Chart::new(charts[i], *side)
            }));
            Self(Motion::new(blend.definition(), pair, Path::new(path), shape))
        }

        /// Check the moving section against a complete polynomial biquintic row.
        ///
        /// # Parameters
        /// - `row` covers the springs at ±1 and both continuations.
        /// - `solutions` are the ball stations at the ends and the midpoint, in increasing order.
        ///
        /// # Returns
        /// An upper bound on the displacement over the whole interval and
        /// lower bounds on both continuation lengths in normalized coordinates.
        /// None where the proof cannot resolve the branch, orientation or layout.
        ///
        /// # Preconditions
        /// The row is contiguous, contains the proof interval and has a positive
        /// width in each direction. The stations use the given UV frames.
        ///
        /// # Cost
        /// For support degrees m, n and guide degree d a fixed number of
        /// O(mn+d) chart and layout evaluations followed by one comparison
        /// per fitted patch and overlapping reference piece.
        ///
        /// # Examples
        /// ```
        /// # #[cfg(feature = "test-support")]
        /// # fn check(row:&[pm_geometry::Patch], sections:&pm_geometry::test_support::PolynomialSections<'_>,
        /// # data:[pm_geometry::SectionSolution;3]) {
        /// if let Some(bound) = sections.error(row, data) {
        ///     let _within_fit = bound.position.value() <= pm_numerics::FIT_ACCURACY;
        /// }
        /// # }
        /// ```
        pub fn error(&self, row: &[Patch], solutions: [SectionSolution; 3]) -> Option<CurvatureBounds> {
            self.0.check(row, solutions, None, |_| true)
        }
    }

    #[cfg(test)]
    mod tests {
        use super::*;
        use pm_numerics::binomial;

        #[test]
        fn the_centred_expansion_encloses_each_basis_function_and_its_rate() {
            // At these dyadic arguments the numerators after multiplication
            // by 2ⁿ are bounded by 4ⁿ for the basis, n · 4ⁿ for its derivative.
            // Through degree 21 both are exact in the significand.
            let basis = |n: usize, i: usize, x: f64| {
                if i > n {
                    return 0.0;
                }
                let power = |a: f64, k: usize| (0..k).fold(1.0, |p, _| p * a);
                binomial(n, i) * power(x, i) * power(1.0 - x, n - i)
            };
            for n in 0..SEGMENT_CAPACITY {
                for i in 0..=n {
                    let mut controls = vec![[Range::point(0.0); 3]; n + 1];
                    controls[i] = [Range::point(1.0); 3];
                    centred_coefficients(&mut controls);
                    let p = Polynomial {
                        interval: (0.0, 1.0),
                        controls,
                    };
                    for x in [-0.5, 0.0, 0.5, 1.0, 1.5] {
                        let rate = if n == 0 {
                            0.0
                        } else {
                            let prev = if i == 0 { 0.0 } else { basis(n - 1, i - 1, x) };
                            (n as f64) * (prev - basis(n - 1, i, x))
                        };
                        let at = p.at(Jet::<_, 2>::variable(Range::point(x)));
                        for (order, expected) in [basis(n, i, x), rate].into_iter().enumerate() {
                            for y in at.ranges(order) {
                                assert!(
                                    y.lo() <= expected && expected <= y.hi(),
                                    "{n} {i} {x} {order} {y:?} {expected}"
                                );
                            }
                        }
                    }
                }
            }
        }
    }
}
