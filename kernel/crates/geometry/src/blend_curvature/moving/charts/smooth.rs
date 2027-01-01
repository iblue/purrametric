//! A local comparison on the original smooth supports and Edge. Supports
//! and guides in closed form or polynomial are taken as they are ([`crate::closed_form`]). For
//! the others the highest partials supply interval coefficients in Taylor's
//! formula: every value in the domain is covered by a polynomial in this family.
//! Each use expands about the middle of its argument, so that the family narrows with the argument: at a place it
//! holds the derivatives there, to rounding.

use super::*;
use crate::closed_form::{CurveMap, SurfaceMap};
use crate::derivatives::NEXT_DERIVATIVE_ORDER;
use crate::{CurveDerivatives, CurveEval};
use pm_numerics::Box2;

/// Point and derivatives through the order of the remainder.
const TERMS: usize = NEXT_DERIVATIVE_ORDER + 1;
type Derivatives = Jet<Range, TERMS>;

/// A rectangle containing the entire prediction and correction.
struct Local<'a> {
    surface: &'a Surface,
    region: Box2,
    map: Map<'a>,
}

/// The polynomial on a known patch or the closed form of the type ([`SurfaceMap`]), or the family enclosing all values
/// and partials over the correction box.
#[allow(
    clippy::large_enum_variant,
    reason = "only two local charts per proof interval, kept on the stack throughout subdivision"
)]
enum Map<'a> {
    Closed(SurfaceMap, NormalSide),
    Enclosed(Taylor<'a>),
}

/// The six required partials of a surface, each use expanded about the middle of its argument: the derivatives of the
/// surface there, and the highest partials over the whole region as the remainder. The argument lies in the region, so
/// the place of the remainder between the middle and any of its values does too.
///
/// Invariant: `remainder` bounds the partials of order `order` over the region of the chart; [`Taylor::new`]
/// establishes it.
struct Taylor<'a> {
    surface: &'a Surface,
    order: usize,
    remainder: [[Range; 3]; TERMS],
    side: NormalSide,
}

impl<'a> Local<'a> {
    /// Propose the two excursions about the middle plus the width of
    /// the correction tube. The complete argument is tested at every use.
    fn new(surface: &'a Surface, side: NormalSide, [a, centre, b]: [Vec2; 3]) -> Option<Self> {
        let derivatives = surface.derivatives(centre.x, centre.y, MAX_DERIVATIVE_ORDER);
        let levers = partial_lengths(&derivatives);
        let extent = |i: usize| {
            let travel = |p: Vec2| Range::point(p.component(i)).reach_from(centre.component(i));
            let correction = Range::point(2.0 * LINEAR_RESOLUTION).over(Range::point(levers[i]));
            let half = travel(a) + travel(b) + UpperBound::new(correction.hi());
            Range::around(centre.component(i), half.value())
        };
        let [x, y] = [0, 1].map(extent);
        let region = Box2::new(Vec2::new(x.lo(), y.lo()), Vec2::new(x.hi(), y.hi()));
        if !region.is_finite() || !surface.domain(region).is_whole(region) {
            return None;
        }
        let map = match SurfaceMap::over(surface, region) {
            Some(map) => Map::Closed(map, side),
            None => Map::Enclosed(Taylor::new(surface, side, region)?),
        };
        Some(Self { surface, region, map })
    }
}

/// The lengths of the two partials, the levers of the parameters there.
fn partial_lengths(derivatives: &SurfaceDerivatives) -> [f64; 2] {
    [derivatives.at(1, 0).length(), derivatives.at(0, 1).length()]
}

impl<'a> Taylor<'a> {
    /// The chart of `surface` over `region`, on the side `side`; none where the highest partials have no bound there.
    fn new(surface: &'a Surface, side: NormalSide, region: Box2) -> Option<Self> {
        // A common remainder order supplies the six partials and
        // their first derivatives in the interval Jacobian. At a C2
        // joint the third derivatives bound the variation of the
        // continuous Hessian even when their two limits differ.
        let separate = surface.higher_derivative_bounds(region)?;
        let signed = surface.derivative_enclosures(region);
        let bounds = signed.as_ref().map_or(separate, |e| e.narrow(separate));
        let highest = bounds.remainder_order()?;
        let order = highest.len() - 1;
        let mut remainder = [[Range::point(0.0); 3]; TERMS];
        for (i, b) in highest.iter().enumerate() {
            let bounds = Range::new(-b.value(), b.value());
            remainder[i] = [bounds; 3];
            if let Some(signed) = &signed {
                for (bound, coordinate) in remainder[i].iter_mut().zip(signed.at(i, order - i)) {
                    *bound = bounds.meet_exact(coordinate)?;
                }
            }
        }
        Some(Self {
            surface,
            order,
            remainder,
            side,
        })
    }
}

/// Divided powers xⁱ/i! for the bivariate Taylor polynomial.
fn powers<const N: usize>(x: Jet<Range, N>) -> [Jet<Range, N>; TERMS] {
    let mut result = [Jet::constant(Range::point(1.0)); TERMS];
    for i in 1..TERMS {
        result[i] = result[i - 1].times(x).over(Jet::constant(Range::point(i as f64)));
    }
    result
}

impl Support for Local<'_> {
    fn levers(&self, uv: Vec2) -> [f64; 2] {
        partial_lengths(&self.surface.derivatives(uv.x, uv.y, 1))
    }

    fn at<const N: usize>(&self, uv: [Jet<Range, N>; 2]) -> Option<(Jet3<Range, N>, Form<N>)> {
        let [u, v] = uv.map(|s| s.value());
        if !self.region.contains(Vec2::new(u.lo(), v.lo())) || !self.region.contains(Vec2::new(u.hi(), v.hi())) {
            return None;
        }
        match &self.map {
            Map::Closed(map, side) => {
                let (point, partials) = map.at(uv);
                Some((point, Form::from_partials(partials, *side)?))
            }
            Map::Enclosed(taylor) => taylor.at(uv),
        }
    }
}

impl Taylor<'_> {
    /// The point and the form of the surface at `uv`, expanded about the middle of `uv`; none where the form is not
    /// regular.
    ///
    /// # Preconditions
    /// `uv` lies in the region of the chart.
    ///
    /// # Cost
    /// One evaluation of the derivatives of the surface through the third order, and the products of the expansion.
    fn at<const N: usize>(&self, uv: [Jet<Range, N>; 2]) -> Option<(Jet3<Range, N>, Form<N>)> {
        let middle = uv.map(|s| s.value().middle());
        let derivatives = self.surface.derivatives(middle[0], middle[1], MAX_DERIVATIVE_ORDER);
        let [x, y] = [0, 1].map(|i| powers(uv[i].minus(Jet::constant(Range::point(middle[i])))));
        // The highest mixed partials take their bounds on the whole
        // rectangle. Different arguments can use different values.
        // Differentiation by one coordinate gives the expansion of
        // the next partial with the same range of remainders.
        let partial = |a, b| {
            let order = self.order - a - b;
            let mut sum = Jet3::constant([Range::point(0.0); 3]);
            for (i, &p) in x.iter().take(order + 1).enumerate() {
                for (j, &q) in y.iter().take(order + 1 - i).enumerate() {
                    let coefficient = if i + j == order {
                        self.remainder[a + i]
                    } else {
                        Range::coordinates_of(derivatives.at(a + i, b + j))
                    };
                    sum = sum.plus(Jet3::constant(coefficient).times(p.times(q)));
                }
            }
            sum
        };
        let form = Form::from_partials(
            [
                partial(1, 0),
                partial(0, 1),
                partial(2, 0),
                partial(1, 1),
                partial(0, 2),
            ],
            self.side,
        )?;
        Some((partial(0, 0), form))
    }
}

/// Data for one interval of the original guide.
struct Guide<'a> {
    curve: &'a Curve,
    interval: Range,
    path: Path,
}

/// The closed form of the guide or the family of polynomials that holds it.
#[allow(
    clippy::large_enum_variant,
    reason = "one guide per proof interval, kept on the stack throughout"
)]
enum Path {
    Closed(CurveMap),
    /// Point, tangent and distance travelled have separate Taylor
    /// remainders over the interval. Point and tangent expand about the middle of each argument, the distance
    /// travelled about the middle of the interval, whose `derivatives` it takes.
    Enclosed {
        derivatives: CurveDerivatives,
        bounds: [[Range; 3]; TERMS],
    },
}

impl<'a> Guide<'a> {
    fn new(curve: &'a Curve, interval: Range) -> Option<Self> {
        let data = curve.domain(interval.lo(), interval.hi()).range?;
        if !pm_numerics::equal_exact(
            &data,
            &interval,
            "the guide must supply every point of the proof interval",
        ) {
            return None;
        }
        let path = match CurveMap::over(curve, interval) {
            Some(map) => Path::Closed(map),
            None => Path::Enclosed {
                derivatives: curve.derivatives(interval.middle(), MAX_DERIVATIVE_ORDER),
                bounds: curve.derivative_enclosures(interval.lo(), interval.hi())?,
            },
        };
        Some(Self { curve, interval, path })
    }

    /// The distance travelled at the midpoint and over the interval. The
    /// length derivatives through third order of an enclosed guide use the
    /// tangent and its first two derivatives at the midpoint, the fourth
    /// all four enclosures over the entire interval.
    fn distances(&self, value: Range) -> [Derivatives; 2] {
        let tangents = match &self.path {
            Path::Closed(map) => [Range::point(self.interval.middle()), self.interval].map(|u| {
                let [_, tangent, _] = map.at(Jet::variable(u));
                tangent
            }),
            Path::Enclosed { derivatives, bounds } => {
                let zero = [Range::point(0.0); 3];
                let [a, b, c] = [1, 2, 3].map(|k| Range::coordinates_of(derivatives.at(k)));
                let [first, second, third, fourth, _] = *bounds;
                [
                    Jet3::of_ranges([a, b, c, zero, zero]),
                    Jet3::of_ranges([first, second, third, fourth, zero]),
                ]
            }
        };
        tangents.map(|tangent| primitive(tangent, value))
    }
}

/// Evaluate the polynomial with the derivative ranges held fixed.
/// Different points may require different coefficients from those ranges.
fn evaluate<const K: usize, const N: usize>(
    at: Jet<Range, K>,
    over: Jet<Range, K>,
    offset: Jet<Range, N>,
) -> Jet<Range, N> {
    let lift = |jet: Jet<Range, K>| Jet::new(jet.derivatives().map(Jet::constant));
    lift(at).taylor_over(offset, lift(over))
}

impl Course for Guide<'_> {
    fn point_and_tangent<const N: usize>(&self, u: Jet<Range, N>) -> [Jet3<Range, N>; 2] {
        let bounds = match &self.path {
            Path::Closed(map) => {
                let [point, tangent, _] = map.at(u);
                return [point, tangent];
            }
            Path::Enclosed { bounds, .. } => bounds,
        };
        let middle = u.value().middle();
        let derivatives = self.curve.derivatives(middle, MAX_DERIVATIVE_ORDER);
        let delta = u.minus(Jet::constant(Range::point(middle)));
        let coordinate = |i: usize| {
            let [p, a, b, c] = [0, 1, 2, 3].map(|k| Range::point(derivatives.at(k).component(i)));
            let fourth = bounds[NEXT_DERIVATIVE_ORDER - 1][i];
            let point = Jet::new([p, a, b, c, fourth]);
            let tangent = Jet::new([a, b, c, fourth]);
            [evaluate(point, point, delta), evaluate(tangent, tangent, delta)]
        };
        let coordinates = [0, 1, 2].map(coordinate);
        [0, 1].map(|k| Jet3::new(coordinates.map(|pair| pair[k])))
    }

    fn divisions(&self, a: f64, b: f64) -> Vec<f64> {
        self.curve.spans(a, b)
    }

    /// The guide of the curve over `piece`, whatever the interval of this one.
    fn travelled_over(&self, piece: Range) -> Option<impl Fn(f64, f64) -> Range> {
        let expansion = Self::new(self.curve, piece)?.distances(Range::point(0.0));
        Some(move |a, b| across(piece, expansion, a, b))
    }

    fn travel(&self, lengths: &Lengths, at: [f64; 3], domain: Range) -> Option<Travel> {
        let middle = self.interval.middle();
        let [mid, whole] = self.distances(lengths.to(self, middle)?);
        let at_offset = |u: Range| evaluate(mid, whole, Scalar::variable(u.minus(Range::point(middle))));
        let samples = at.map(|s| at_offset(Range::point(s)));
        Some(Travel {
            total: lengths.total,
            samples,
            over: at_offset(domain),
        })
    }
}

/// The proofs of the rows of curvature-continuous bands of one definition ([`RowProofs::section_error`]). What does
/// not depend on the row they share: the enclosed distance travelled along the Edge from t0, which a size that varies
/// takes as its fraction of the whole, is built by the first proof that needs it and kept.
///
/// Invariant: the distances, once built, are those of the Edge of `definition` over [t0, t1]. Established by
/// [`RowProofs::section_error`], which builds them from the definition alone.
///
/// # Cost
/// A pointer and a shared cache, which each proof shares by one more reference; once built, the distances hold a
/// parameter and an enclosure per piece of their quadrature, 24 bytes each.
pub struct RowProofs<'a> {
    definition: &'a BlendDefinition,
    lengths: Arc<Cache<Option<Lengths>>>,
}

impl BlendDefinition {
    /// The proofs of rows of curvature-continuous bands of this definition, which share what does not depend on the
    /// row ([`RowProofs`]). One for all the rows of a fit.
    ///
    /// # Cost
    /// O(1); the shared values are built on first use.
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::{Patch, BlendDefinition, SectionSolution};
    /// # fn compare(rows: &[Vec<Patch>], d: &BlendDefinition, data: &[[SectionSolution; 3]]) {
    /// let proofs = d.row_proofs();
    /// for (row, &stations) in rows.iter().zip(data) {
    ///     let _bound = proofs.section_error(row, 0.5, stations, None, |_| true);
    /// }
    /// # }
    /// ```
    pub fn row_proofs(&self) -> RowProofs<'_> {
        RowProofs {
            definition: self,
            lengths: Arc::default(),
        }
    }
}

impl RowProofs<'_> {
    /// Bound a row of a curvature-continuous band against the original
    /// Surface derivatives and the original guide over a smooth interval.
    ///
    /// # Parameters
    /// - `patches` cover one row of the net, including both continuations.
    /// - `shape` is the share of the turn in the spring transitions.
    /// - `solutions` are the two end stations and their midpoint, in increasing order.
    /// - `centres` optionally supplies the fitted centre path. The position
    ///   bound then includes its error against the moving spring ball.
    /// - `within` accepts a position bound. Once it rejects an upper
    ///   bound, every larger one must also fail. Pass `|_| true` to
    ///   measure the complete row independently of a fit budget.
    ///
    /// # Returns
    /// An upper bound for position and lower bounds on both usable
    /// continuations in normalized coordinates. None if an enclosure,
    /// continuation, layout or orientation cannot be established
    /// or if the accumulated position bound fails `within`.
    ///
    /// # Preconditions
    /// The definition supplies the ball, two regular Surface supports and
    /// a regular Edge guide. The station coordinates use the solver frames
    /// of [`BlendDefinition::left`] and [`BlendDefinition::right`]. The two ends and their exact
    /// midpoint lie on the regular guide in increasing order.
    /// The row consists of contiguous polynomial biquintics containing
    /// the interval and covering both springs. The size is positive and
    /// 0 < shape ≤ 1. When supplied, one centre piece covers the interval.
    ///
    /// # Cost
    /// One fourth order enclosure per support and one on the Edge,
    /// plus the fixed size layout solve and the comparisons on each
    /// patch. A varying size takes the length integral over the guide on the first proof of these, and one expansion
    /// of the guide per proof after it.
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::{Patch, BlendDefinition, SectionSolution};
    /// # fn compare(row: &[Patch], d: &BlendDefinition, data: [SectionSolution; 3]) {
    /// use pm_numerics::FIT_ACCURACY;
    ///
    /// if let Some(bound) = d.row_proofs().section_error(row, 0.5, data, None, |_| true) {
    ///     let _accepted = bound.position.value() <= FIT_ACCURACY && bound.reach.iter().all(|r| r.value() > 0.0);
    /// }
    /// # }
    /// ```
    pub fn section_error(
        &self,
        patches: &[Patch],
        shape: f64,
        solutions: [SectionSolution; 3],
        centres: Option<&crate::Pieces<Vec3>>,
        within: impl Fn(f64) -> bool,
    ) -> Option<CurvatureBounds> {
        self.motion(shape, &solutions)?
            .check(patches, solutions, centres, within)
    }

    /// Whether the sections over the interval of `solutions` can be enclosed at all, whatever the row that is to follow
    /// them. The enclosure narrows with the interval, down to what rounding leaves of it: where it fails over a short
    /// one, [`RowProofs::section_error`] gives no bound over any longer interval about it either.
    ///
    /// # Parameters
    /// As for [`RowProofs::section_error`].
    ///
    /// # Preconditions
    /// Those of [`RowProofs::section_error`] on the definition, the solutions and the shape.
    ///
    /// # Cost
    /// That of [`RowProofs::section_error`] without the comparisons on the patches.
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::{BlendDefinition, SectionSolution};
    /// # fn resolved(d: &BlendDefinition, at_the_thin_end: [SectionSolution; 3]) -> bool {
    /// d.row_proofs().encloses(0.5, at_the_thin_end)
    /// # }
    /// ```
    pub fn encloses(&self, shape: f64, solutions: [SectionSolution; 3]) -> bool {
        self.motion(shape, &solutions)
            .is_some_and(|motion| motion.encloses(&solutions))
    }

    /// The moving section over the interval of `solutions`: the charts of both supports about their contacts and the
    /// guide; none where one of them has no enclosure.
    ///
    /// # Preconditions
    /// Those of [`RowProofs::section_error`] on the definition and the solutions.
    fn motion(
        &self,
        shape: f64,
        solutions: &[SectionSolution; 3],
    ) -> Option<Motion<'_, FULL, Pair<Local<'_>>, Guide<'_>>> {
        let definition = self.definition;
        assert!(
            matches!(definition.guide(), crate::BlendGuide::Edge),
            "the section plane uses the Edge tangent"
        );
        let chart = |i: usize| {
            let BlendSupport::Surface(surface, side) = definition.support_at(i) else {
                panic!("the ball has two Surface supports")
            };
            let positions = solutions.each_ref().map(|s| s.on_support(i)[0]);
            Local::new(surface, *side, positions)
        };
        let pair = Pair([chart(0)?, chart(1)?]);
        let guide = Guide::new(definition.edge(), Range::new(solutions[0].u, solutions[2].u))?;
        Some(Motion::new(definition, pair, guide, shape, self.lengths.clone()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{KnotVector, NurbsSurface};
    use std::cmp::Ordering;
    use std::sync::Arc;

    #[test]
    fn the_polynomial_map_and_the_taylor_chart_enclose_the_same_spring_data() {
        // A saddle, including the mixed term in its curvature.
        let knots = Arc::new(KnotVector::new(1, vec![-1.0, -1.0, 1.0, 1.0], false).unwrap());
        let points = [-1.0, 1.0]
            .into_iter()
            .flat_map(|x| [-1.0, 1.0].map(|y| Vec3::new(x, y, x * y)))
            .collect();
        let wall = Surface::Nurbs(NurbsSurface::new(knots.clone(), knots, points, vec![]).unwrap().into());
        let c = Vec2::new(0.25, -0.125);
        let step = Vec2::new(0.03125, 0.015625);
        for side in [NormalSide::Negative, NormalSide::Positive] {
            let chart = Local::new(&wall, side, [c - step, c, c + step]).unwrap();
            assert!(matches!(chart.map, Map::Closed(SurfaceMap::Polynomial(_), _)));
            let general = Taylor::new(&wall, side, chart.region).unwrap();
            for point in [c - step, c, c + step] {
                for variable in 0..2 {
                    let uv = [0, 1].map(|i| {
                        let value = Range::point(point.component(i));
                        if i == variable {
                            Jet::<_, 2>::variable(value)
                        } else {
                            Jet::constant(value)
                        }
                    });
                    let data =
                        |(p, f): (Jet3<Range, 2>, Form<2>)| [p, f.normal, f.columns[0], f.columns[1], f.columns[2]];
                    let direct = data(chart.at(uv).unwrap());
                    let reference = data(general.at(uv).unwrap());
                    for (a, b) in direct.into_iter().zip(reference) {
                        for i in 0..2 {
                            for (x, y) in a.ranges(i).into_iter().zip(b.ranges(i)) {
                                assert!(x.meet_exact(y).is_some(), "{x:?} {y:?}");
                            }
                        }
                    }
                }
            }
            let outside = Jet::<_, 2>::constant(Range::point(1.0));
            assert!(chart.at([outside; 2]).is_none());
        }
    }

    /// The width of the coordinates of an enclosure of points.
    fn widest(points: &[Jet3<Range, 1>]) -> f64 {
        points
            .iter()
            .flat_map(|p| p.ranges(0))
            .map(|r| r.hi() - r.lo())
            .fold(0.0, f64::max)
    }

    #[test]
    fn a_taylor_chart_at_a_place_holds_the_partials_there_wherever_the_place_lies_in_its_region() {
        // A bicubic bump: its partials of the fourth order, the remainder, do not vanish.
        let knots = Arc::new(KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).unwrap());
        let points = (0..4)
            .flat_map(|i| (0..4).map(move |j| (i, j)))
            .map(|(i, j)| Vec3::new(i as f64, j as f64, f64::from(u8::from((i + j) % 3 == 0)) / 4.0))
            .collect();
        let wall = Surface::Nurbs(NurbsSurface::new(knots.clone(), knots, points, vec![]).unwrap().into());
        let region = Box2::new(Vec2::new(0.25, 0.25), Vec2::new(0.75, 0.75));
        let chart = Taylor::new(&wall, NormalSide::Positive, region).unwrap();
        let data = |(p, f): (Jet3<Range, 1>, Form<1>)| [p, f.normal, f.columns[0], f.columns[1], f.columns[2]];
        let at = |q: Vec2| data(chart.at([q.x, q.y].map(|x| Jet::constant(Range::point(x)))).unwrap());
        // The special case, a place, against the general one, the whole region: the place holds the partials there to
        // rounding, at the middle of the region as at its corner, and shares them with the region.
        let whole = data(chart.at([Jet::constant(Range::new(0.25, 0.75)); 2]).unwrap());
        let resolution = 1e-12;
        for q in [Vec2::new(0.5, 0.5), Vec2::new(0.25, 0.75), Vec2::new(0.75, 0.25)] {
            let here = at(q);
            assert!(widest(&here) < resolution, "{q:?}: {}", widest(&here));
            for (a, b) in here.iter().zip(&whole) {
                for (x, y) in a.ranges(0).into_iter().zip(b.ranges(0)) {
                    assert!(x.meet_exact(y).is_some(), "{x:?} {y:?}");
                }
            }
            let exact = wall.derivatives(q.x, q.y, 1);
            let point = here[0].ranges(0);
            for (r, x) in point
                .into_iter()
                .zip([exact.at(0, 0).x, exact.at(0, 0).y, exact.at(0, 0).z])
            {
                assert!(r.lo() <= x + resolution && x - resolution <= r.hi(), "{r:?} {x}");
            }
        }
        assert!(widest(&whole) > resolution);
    }

    #[test]
    fn an_enclosed_guide_at_a_place_holds_its_point_and_tangent_there() {
        // A quarter circle as a rational quadratic has no closed form of a polynomial: the guide is enclosed.
        let curve = quarter_circle();
        let interval = Range::new(0.25, 0.75);
        let guide = Guide::new(&curve, interval).unwrap();
        assert!(matches!(guide.path, Path::Enclosed { .. }));
        let resolution = 1e-12;
        let whole = guide.point_and_tangent(Jet::<_, 1>::constant(interval));
        for u in [0.25, 0.4, 0.75] {
            let here = guide.point_and_tangent(Jet::<_, 1>::constant(Range::point(u)));
            assert!(widest(&here) < resolution, "{u}: {}", widest(&here));
            let exact = curve.derivatives(u, 1);
            for (k, (enclosure, reference)) in here.iter().zip(&whole).enumerate() {
                let value = exact.at(k);
                for ((r, w), x) in enclosure
                    .ranges(0)
                    .into_iter()
                    .zip(reference.ranges(0))
                    .zip([value.x, value.y, value.z])
                {
                    assert!(w.meet_exact(r).is_some(), "{u}: {r:?} {w:?}");
                    assert!(r.lo() <= x + resolution && x - resolution <= r.hi(), "{u}: {r:?} {x}");
                }
            }
        }
    }

    /// The unit quarter circle as a rational quadratic over [0, 1], whose length from 0 is the angle of its point.
    fn quarter_circle() -> Curve {
        let knots = Arc::new(KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).unwrap());
        let points = vec![Vec3::X, Vec3::new(1.0, 1.0, 0.0), Vec3::Y];
        let weights = vec![1.0, std::f64::consts::FRAC_1_SQRT_2, 1.0];
        Curve::Nurbs(Arc::new(crate::nurbs::NurbsCurve::new(knots, points, weights).unwrap()))
    }

    /// A course that counts the expansions it is asked for.
    struct Counting<'a> {
        guide: Guide<'a>,
        expansions: std::cell::Cell<usize>,
    }

    impl Course for Counting<'_> {
        fn point_and_tangent<const N: usize>(&self, u: Jet<Range, N>) -> [Jet3<Range, N>; 2] {
            self.guide.point_and_tangent(u)
        }

        fn divisions(&self, a: f64, b: f64) -> Vec<f64> {
            self.guide.divisions(a, b)
        }

        fn travelled_over(&self, piece: Range) -> Option<impl Fn(f64, f64) -> Range> {
            self.expansions.set(self.expansions.get() + 1);
            self.guide.travelled_over(piece)
        }
    }

    #[test]
    fn the_kept_distances_of_many_places_are_those_of_each_alone_with_one_expansion_per_run_in_a_piece() {
        let curve = quarter_circle();
        let (start, end) = (0.25, 0.75);
        let lengths = Lengths::of(&Guide::new(&curve, Range::new(0.5, 0.625)).unwrap(), start, end).unwrap();
        let last = lengths.pieces.len() - 1;
        assert!(last > 0, "the stretch takes more than one piece of the quadrature");
        let asking = Counting {
            guide: Guide::new(&curve, Range::new(0.125, 0.875)).unwrap(),
            expansions: std::cell::Cell::new(0),
        };
        // Descending, as the nodes of an interval come: two places of the last piece, its start, then two places of
        // the first piece, the second its start.
        let (a, b) = (lengths.pieces[last].0, lengths.pieces[1].0);
        let places = [end, (a + end) / 2.0, a, (start + b) / 2.0, start];
        let each = lengths.to_each(&asking, places).unwrap();
        assert_eq!(
            asking.expansions.get(),
            2,
            "one expansion per run of places in one piece"
        );
        // The special case, places that share an expansion, against the general one, each place alone.
        let alone = |u: f64| lengths.to(&asking, u).unwrap();
        for (distance, u) in each.into_iter().zip(places) {
            let reference = alone(u);
            assert!(
                distance.lo() == reference.lo() && distance.hi() == reference.hi(),
                "{u}: {distance:?} {reference:?}"
            );
        }
        // Places before and beyond the stretch, among places inside it, share the quadrature from its ends to the
        // farthest of them, and each distance meets that of the place alone and the exact one.
        let angle = |u: f64| {
            let p = curve.eval(u);
            pm_numerics::atan2(p.y, p.x)
        };
        let mixed = [0.95, 0.9, 0.6, 0.1, 0.05];
        let count = |ask: &dyn Fn() -> Vec<Range>| {
            let before = asking.expansions.get();
            let distances = ask();
            (distances, asking.expansions.get() - before)
        };
        let (shared, made) = count(&|| lengths.to_each(&asking, mixed).unwrap().to_vec());
        let (one_by_one, made_alone) = count(&|| mixed.map(alone).to_vec());
        let rounding = 1e-12;
        for ((distance, reference), u) in shared.into_iter().zip(one_by_one).zip(mixed) {
            let exact = angle(u) - angle(start);
            assert!(
                distance.meet_exact(reference).is_some(),
                "{u}: {distance:?} {reference:?}"
            );
            assert!(
                distance.lo() <= exact + rounding && exact - rounding <= distance.hi(),
                "{u}: {distance:?} {exact}"
            );
        }
        // One quadrature beyond and one before the stretch, instead of one per place outside it.
        assert!(made < made_alone, "{made} expansions together, {made_alone} one by one");
    }

    #[test]
    fn the_kept_distances_of_a_stretch_meet_the_quadrature_from_its_start_inside_before_and_beyond_it() {
        let curve = quarter_circle();
        let angle = |u: f64| {
            let p = curve.eval(u);
            pm_numerics::atan2(p.y, p.x)
        };
        let (start, end) = (0.25, 0.75);
        // Any guide of the curve keeps the distances for every other one: they depend on the curve alone.
        let kept_by = Guide::new(&curve, Range::new(0.5, 0.625)).unwrap();
        let lengths = Lengths::of(&kept_by, start, end).unwrap();
        assert!(
            lengths.pieces.len() > 1,
            "the stretch takes more than one piece of the quadrature"
        );
        // The exact lengths are angles computed in floats, to rounding.
        let rounding = 1e-12;
        let encloses = |r: Range, x: f64| r.lo() <= x + rounding && x - rounding <= r.hi();
        assert!(
            encloses(lengths.total, angle(end) - angle(start)),
            "{:?}",
            lengths.total
        );
        let asking = Guide::new(&curve, Range::new(0.125, 0.875)).unwrap();
        // The special case, a place inside a piece of the kept stretch, against the general one, the quadrature from
        // the start; places at the start of a piece, before the stretch and beyond it take the quadrature in part.
        let inside = lengths.pieces[1].0;
        // The general case: a quadrature of its own between the start and the place, with the sign of travel.
        let direct = |u: f64| match u.partial_cmp(&start).unwrap() {
            Ordering::Less => Lengths::of(&asking, u, start).unwrap().total.scaled(-1.0),
            Ordering::Equal => Range::point(0.0),
            Ordering::Greater => Lengths::of(&asking, start, u).unwrap().total,
        };
        for u in [start, 0.3, inside, 0.6, end, 0.1, 0.9] {
            let kept = lengths.to(&asking, u).unwrap();
            let direct = direct(u);
            let exact = angle(u) - angle(start);
            assert!(kept.meet_exact(direct).is_some(), "{u}: {kept:?} {direct:?}");
            assert!(
                encloses(kept, exact) && encloses(direct, exact),
                "{u}: {kept:?} {direct:?} {exact}"
            );
            // A quadrature shares its target out among its pieces, and a place in the stretch adds one piece in part;
            // beyond the stretch the quadrature from its end adds its own.
            let quadratures = if (start..=end).contains(&u) { 1.0 } else { 2.0 };
            assert!(
                kept.hi() - kept.lo() < quadratures * pm_numerics::CORRECTOR_TARGET,
                "{u}: {kept:?}"
            );
        }
    }
}
