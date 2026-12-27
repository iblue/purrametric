//! A fully prescribed polynomial reference for the motion of the spring: supports on single polynomial patches and a
//! guide of one polynomial, to test the proof of a moving section against.

use super::*;
use crate::closed_form::PatchMap;

/// A support on one polynomial patch, its normal oriented towards the ball ([`PatchMap`]).
struct Chart {
    side: NormalSide,
    map: PatchMap,
    levers: [f64; 2],
}

impl Chart {
    fn new(p: &Patch, side: NormalSide) -> Self {
        let levers = p.derivative_bounds();
        Self {
            side,
            map: PatchMap::new(p),
            levers: [levers.x, levers.y],
        }
    }
}

impl Support for Chart {
    fn levers(&self, _: Vec2) -> [f64; 2] {
        self.levers
    }

    fn at<const N: usize>(&self, uv: [Jet<Range, N>; 2]) -> Option<(Jet3<Range, N>, Form<N>)> {
        let (point, partials) = self.map.at(uv);
        Some((point, Form::from_partials(partials, self.side)?))
    }
}

pub use reference::PolynomialSections;

mod reference {
    //! A fully prescribed polynomial reference, including its guide.
    use super::*;
    use crate::BlendSurface;
    use crate::closed_form::{centred_coefficients, coordinate, value};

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
            Self(Motion::new(
                blend.definition(),
                pair,
                Path::new(path),
                shape,
                Arc::default(),
            ))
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
}
