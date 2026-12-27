//! A posteriori bounds for a moving curvature section. The offset
//! equations supply the spring frame and normal curvatures. Both the
//! layout and the comparison of the moving knots use that same frame.

mod charts;
#[cfg(any(test, feature = "test-support"))]
mod rim;
#[cfg(any(test, feature = "test-support"))]
pub use charts::PolynomialSections;
pub use charts::RowProofs;
#[cfg(any(test, feature = "test-support"))]
pub use rim::rim_section_error;

use super::*;
use crate::bernstein::{Around, BasisAround, Coordinates, Patch, blossoms_around, controls_at, hermite_controls};
use crate::closed_form::radial;
use crate::pieces::{PIECE_DEGREE, PIECE_POINTS};
use crate::{BallSize, BlendDefinition, BlendSupport, NormalSide};
use pm_cache::Cache;
use pm_numerics::{Jet, Jet3, QuinticNodes, dot_of_ranges};

/// Turn, both transition lengths and middle curvature, in that order.
const LAYOUT: usize = 4;

/// The predictor has the same degree as the fit. The derivative after it over the whole interval bounds what the
/// nodes of the interval do not see ([`QuinticNodes`]).
const ORDERS: usize = PIECE_POINTS + 1;

/// The last order of the jets over the interval, the sixth derivative.
const SIXTH: usize = ORDERS - 1;

/// The largest share of the shorter transition by which the tube of a proof displaces the section ([`Sample::radii`]).
/// The map of the Newton certificate loses about twenty times that share of its contraction, as the four unknowns of
/// the layout vary together over the tube: a hundredth leaves four fifths of it to the variation along the interval.
const TUBE_SHARE: f64 = 0.01;

/// The values at the nodes are ranges without derivatives.
type Value = Jet<Range, 1>;
type Scalar = Jet<Range, ORDERS>;
type State<T, const V: usize> = [T; V];

/// An approximation at one station. Only the residual of the
/// interpolant enters the proof, so these data need no error estimate.
#[derive(Clone, Copy)]
struct Sample<const V: usize> {
    u: f64,
    values: State<f64, V>,
    /// Per unknown the displacement of the section per unit of its change, taken from this station alone.
    levers: State<f64, V>,
}

impl<const V: usize> Sample<V> {
    /// The turn moves the second spring by the radius and a length moves its joint by itself. Where the section gets
    /// thinner, the turn and the lengths shrink with its chord, but the curvature does not: a change of the curvature
    /// by one share of itself weighs as much as a change of the chord by the same share.
    fn new(solution: &SectionSolution, station: &CurvatureStation, supports: &impl Supports<V>) -> Self {
        let arc = &station.arc;
        let [start, end] = [0, 3].map(|i: usize| arc.nodes[i].point);
        let curvature = arc.nodes[1].curvature;
        let mut values = [0.0; V];
        values[..LAYOUT].copy_from_slice(&[atan2(end.y, end.x), arc.lengths[0], arc.lengths[2], curvature]);
        values[LAYOUT..].copy_from_slice(&solution.x[..V - LAYOUT]);
        let mut levers = [0.0; V];
        levers[..LAYOUT].copy_from_slice(&[start.x, 1.0, 1.0, (end - start).length() / curvature]);
        supports.contact_levers(&values[LAYOUT..], &mut levers[LAYOUT..]);
        Self {
            u: solution.u,
            values,
            levers,
        }
    }

    /// The change of each unknown that displaces the section by one linear resolution, or by [`TUBE_SHARE`] of its
    /// shorter transition where that is less, so that the tube of a thin section stays thin beside it.
    fn radii(&self) -> State<f64, V> {
        let shorter = smaller_exact(
            self.values[1],
            self.values[2],
            "the lengths of two transitions, of which the shorter one limits the tube",
        );
        let displacement = smaller_exact(
            LINEAR_RESOLUTION,
            TUBE_SHARE * shorter,
            "two limits of the tube, of which the smaller holds both",
        );
        self.levers.map(|lever| displacement / lever)
    }
}

/// A polynomial interpolating the state and its rate at the ends
/// and middle of the interval. Use a centred, scaled parameter.
struct Prediction<const V: usize> {
    centre: f64,
    scale: f64,
    power: State<[f64; PIECE_POINTS], V>,
}

impl<const V: usize> Prediction<V> {
    fn new(domain: Range, [[a, da], [m, dm], [b, db]]: [[State<f64, V>; 2]; 3]) -> Self {
        let h = (domain.hi() - domain.lo()) / 2.0;
        // The middle gives the constant and linear terms. Values and
        // slopes at ±1 determine the even and odd terms separately.
        let power = std::array::from_fn(|i| {
            let value = m[i];
            let rate = dm[i] * h;
            let even = (b[i] + a[i]) / 2.0 - value;
            let odd = (b[i] - a[i]) / 2.0 - rate;
            let de = (db[i] - da[i]) * (h / 2.0);
            let d_odd = (db[i] + da[i]) * (h / 2.0) - rate;
            let fourth = de / 2.0 - even;
            let fifth = (d_odd - 3.0 * odd) / 2.0;
            [value, rate, even - fourth, odd - fifth, fourth, fifth]
        });
        Self {
            centre: domain.middle(),
            scale: h,
            power,
        }
    }

    fn at<const N: usize>(&self, u: Jet<Range, N>) -> State<Jet<Range, N>, V> {
        let constant = <Jet<Range, N> as JetScalar>::constant;
        let x = u.minus(constant(self.centre)).over(constant(self.scale));
        self.power.map(|p| {
            p.into_iter()
                .rev()
                .fold(constant(0.0), |sum, c| sum.times(x).plus(constant(c)))
        })
    }
}

/// Offset data for a candidate state, expressed in world coordinates.
/// The first four equations are supplied by the common layout.
struct Springs<const N: usize, const V: usize> {
    centre: Jet3<Range, N>,
    x: Jet3<Range, N>,
    other: Jet3<Range, N>,
    curvatures: [Jet<Range, N>; 2],
    equations: State<Jet<Range, N>, V>,
}

/// One smooth interval of the guide. The value and the derivative
/// must refer to the same parameter, including for a variable law.
///
/// The divisions and the distances travelled ([`Course::divisions`], [`Course::travelled_over`]) depend on the curve of
/// the course alone, not on the interval it serves: the distances kept for one course ([`Lengths`]) serve every course
/// of the same curve.
trait Course {
    fn point_and_tangent<const N: usize>(&self, u: Jet<Range, N>) -> [Jet3<Range, N>; 2];

    fn divisions(&self, a: f64, b: f64) -> Vec<f64>;

    /// The distance travelled between two places of `piece`, from the first to the second, by one expansion of the
    /// speed over `piece` about its middle ([`across`]); none where the course has no expansion over `piece`. The
    /// expansion is made once and serves every pair of places of the piece. The default expands the expression of the
    /// course with twice as many entries as a proof takes, since the error of the integral is carried through the rest
    /// of the course.
    fn travelled_over(&self, piece: Range) -> Option<impl Fn(f64, f64) -> Range> {
        const TERMS: usize = 2 * ORDERS;
        let at = |u| {
            let [_, t] = self.point_and_tangent::<TERMS>(Jet::variable(u));
            primitive(t, Range::point(0.0))
        };
        let expansion = [at(Range::point(piece.middle())), at(piece)];
        Some(move |a, b| across(piece, expansion, a, b))
    }

    /// Distance from the start of `lengths` to the three stations and over their interval, together with the total
    /// distance of `lengths`. The default uses the expression of the course at the stations.
    fn travel(&self, lengths: &Lengths, at: [f64; 3], domain: Range) -> Option<Travel> {
        let travelled = lengths.to_each(self, at)?;
        let station = |u, l| {
            let [_, t] = self.point_and_tangent::<ORDERS>(Jet::variable(u));
            primitive(t, l)
        };
        let samples = std::array::from_fn(|i| station(Range::point(at[i]), travelled[i]));
        let over = station(domain, travelled[0].union(travelled[2]));
        Some(Travel {
            total: lengths.total,
            samples,
            over,
        })
    }
}

/// Enclosures of distance travelled. The three samples serve the
/// predictor. The midpoint and whole interval also bound its error.
struct Travel {
    total: Range,
    samples: [Scalar; 3],
    over: Scalar,
}

/// The distance travelled along a course from `start`, kept for the places of [start, end]: the pieces of the
/// quadrature that covered the stretch, each with the distance up to its start. A place in the stretch takes the
/// distance before its piece and one expansion over the piece ([`Course::travelled_over`]); a place beyond the stretch the
/// distance to its near end and the quadrature from there, with the sign of travel from `start`.
///
/// Invariant: the starts of `pieces` ascend from `start`, all below `end`; the distance of each encloses that from
/// `start` to its start, `total` that to `end`, along the curve of the course. Established by [`Lengths::of`].
///
/// # Cost
/// 24 bytes per piece of the quadrature, at most `QUADRATURE_MAX_INTERVALS` pieces per span of the course.
struct Lengths {
    start: f64,
    end: f64,
    pieces: Vec<(f64, Range)>,
    total: Range,
}

impl Lengths {
    /// The distances travelled along `course` from `start` over [start, end]; none where the quadrature does not reach
    /// its target ([`integrate`]).
    ///
    /// # Preconditions
    /// start < end, both on the curve of `course`.
    fn of(course: &(impl Course + ?Sized), start: f64, end: f64) -> Option<Lengths> {
        assert!(
            compare_exact(start, end, "the ends of a stretch as given") == Ordering::Less,
            "a stretch of a course runs forward"
        );
        let mut pieces = Vec::new();
        let total = integrate(
            course.divisions(start, end),
            |piece| {
                course
                    .travelled_over(piece)
                    .map(|travelled| travelled(piece.lo(), piece.hi()))
            },
            |at, before| pieces.push((at, before)),
        )?;
        Some(Lengths {
            start,
            end,
            pieces,
            total,
        })
    }

    /// The distance travelled from the start to `u` along `course`, a course of the curve these distances were kept
    /// for; negative before the start.
    fn to(&self, course: &(impl Course + ?Sized), u: f64) -> Option<Range> {
        self.to_each(course, [u]).map(|[distance]| distance)
    }

    /// The distances travelled from the start to each of `places` along `course`, a course of the curve these
    /// distances were kept for; negative before the start. Places beyond the stretch take the distances kept from its
    /// end to the farthest of them ([`Lengths::of`]), places before it those kept from the nearest of them to its
    /// start. Places that follow each other in one piece of a quadrature share the expansion over it
    /// ([`Course::travelled_over`]). None where a quadrature does not reach its target.
    ///
    /// # Cost
    /// At most two quadratures, one beyond and one before the stretch; one expansion of the speed per run of places in
    /// one piece; a search among the pieces per place.
    fn to_each<const M: usize>(&self, course: &(impl Course + ?Sized), places: [f64; M]) -> Option<[Range; M]> {
        let side = |u: f64| {
            if compare_exact(u, self.start, "a place against the start of the kept stretch, as given") == Ordering::Less
            {
                Ordering::Less
            } else if compare_exact(u, self.end, "a place against the end of the kept stretch, as given")
                == Ordering::Greater
            {
                Ordering::Greater
            } else {
                Ordering::Equal
            }
        };
        let outside = |wanted: Ordering, end: f64| {
            places
                .iter()
                .filter(|&&u| side(u) == wanted)
                .fold(None, |reach: Option<f64>, &u| {
                    Some(reach.map_or(u, |r| {
                        if compare_exact(u, r, "two places outside the kept stretch, as given") == wanted {
                            u
                        } else {
                            r
                        }
                    }))
                })
                .map(|reach| match wanted {
                    Ordering::Less => Lengths::of(course, reach, end),
                    _ => Lengths::of(course, end, reach),
                })
        };
        let before = outside(Ordering::Less, self.start).map_or(Some(None), |kept| kept.map(Some))?;
        let beyond = outside(Ordering::Greater, self.end).map_or(Some(None), |kept| kept.map(Some))?;
        let mut distances = [Range::point(0.0); M];
        let mut current = None;
        for (distance, &u) in distances.iter_mut().zip(&places) {
            let (which, kept, offset) = match side(u) {
                Ordering::Less => {
                    let kept = before
                        .as_ref()
                        .expect("a place before the stretch has the distances before it");
                    (Ordering::Less, kept, kept.total.scaled(-1.0))
                }
                Ordering::Equal => (Ordering::Equal, self, Range::point(0.0)),
                Ordering::Greater => {
                    let kept = beyond
                        .as_ref()
                        .expect("a place beyond the stretch has the distances beyond it");
                    (Ordering::Greater, kept, self.total)
                }
            };
            // An expansion holds exactly within its piece, and the quadrature exactly from where it starts: a place is
            // taken where it lies, to the bit.
            let within = kept.pieces.partition_point(|&(at, _)| {
                compare_exact(
                    at,
                    u,
                    "the start of a piece against a place, which its expansion holds within it",
                ) != Ordering::Greater
            });
            let k = within
                .checked_sub(1)
                .expect("the first piece starts at the start of the stretch");
            let (at, before_it) = kept.pieces[k];
            if current.as_ref().is_none_or(|&(w, piece, _)| (w, piece) != (which, k)) {
                let next = kept.pieces.get(k + 1).map_or(kept.end, |&(n, _)| n);
                current = Some((which, k, course.travelled_over(Range::new(at, next))?));
            }
            let (_, _, travelled) = current.as_ref().expect("the expansion of the piece is made above");
            *distance = offset.plus(before_it).plus(travelled(at, u));
        }
        Some(distances)
    }
}

/// The length is an antiderivative of the speed.
fn primitive<const N: usize>(tangent: Jet3<Range, N>, value: Range) -> Jet<Range, N> {
    let mut derivatives = tangent.dot(tangent).root().derivatives();
    derivatives.rotate_right(1);
    derivatives[0] = value;
    Jet::new(derivatives)
}

/// The distance from `a` to `b` by the expansion of the primitive of the speed over `piece` about its middle: `mid`
/// holds its derivatives at the middle, `over` those over `piece` (the remainder).
fn across<const N: usize>(piece: Range, [mid, over]: [Jet<Range, N>; 2], a: f64, b: f64) -> Range {
    let centre = Range::point(piece.middle());
    let at = |u| mid.taylor_over(Range::point(u).minus(centre), over);
    at(b).minus(at(a))
}

/// Enclose the guide length. Share the station correction target
/// among the spans and halve the share at every bisection. The final
/// interval carries the uncertainty of both endpoint remainders and
/// of the sum into the size law. `part` encloses the length of a piece; `piece` receives each accepted piece, in
/// increasing order, as its start and the length before it.
fn integrate(
    divisions: Vec<f64>,
    part: impl Fn(Range) -> Option<Range>,
    mut piece: impl FnMut(f64, Range),
) -> Option<Range> {
    use pm_numerics::{CORRECTOR_TARGET, QUADRATURE_MAX_INTERVALS};
    let mut length = Range::point(0.0);
    let spans = divisions.windows(2);
    let share = CORRECTOR_TARGET / spans.len().max(1) as f64;
    let mut pending = Vec::new();
    for pair in spans {
        pending.push((Range::new(pair[0], pair[1]), share));
        let mut pieces = 1;
        while let Some((whole, target)) = pending.pop() {
            if let Some(part) = part(whole)
                && part.lo().is_finite()
                && LowerBound::new(target).exceeds(part.reach_from(part.lo()))
            {
                piece(whole.lo(), length);
                length = length.plus(part);
                continue;
            }
            if pieces == QUADRATURE_MAX_INTERVALS {
                return None;
            }
            let m = whole.resolved_middle()?;
            pieces += 1;
            pending.push((Range::new(m, whole.hi()), target / 2.0));
            pending.push((Range::new(whole.lo(), m), target / 2.0));
        }
    }
    Some(length)
}

/// The first four unknowns are the turn, the two lengths and the
/// curvature of the middle. The remaining unknowns are the free
/// contact coordinates in the order of the station solve.
trait Supports<const V: usize> {
    /// The lengths of the partials of the supports by the contact coordinates at the place `contacts`.
    fn contact_levers(&self, contacts: &[f64], out: &mut [f64]);

    fn springs<const N: usize>(
        &self,
        state: State<Jet<Range, N>, V>,
        radius: Jet<Range, N>,
        angle: [Jet<Range, N>; 2],
        guide: [Jet3<Range, N>; 2],
    ) -> Option<Springs<N, V>>;
}

/// Residual, contraction and correction for a single moving layout.
/// V includes the contact coordinates chosen by the support equations.
struct Motion<'a, const V: usize, S: Supports<V>, C: Course> {
    model: S,
    course: C,
    supports: [&'a Surface; 2],
    size: &'a BallSize,
    start: f64,
    end: f64,
    shape: f64,
    /// The distances travelled along the guide from `start` over [start, end], built by the first proof of a size
    /// that varies and shared by the proofs of the same definition.
    lengths: Arc<Cache<Option<Lengths>>>,
}

/// Data of the moving reference, evaluated on the predictor or on
/// an enclosure of its correction. No solved quantities are assumed.
struct Layout<const N: usize> {
    centre: Jet3<Range, N>,
    axes: [Jet3<Range, N>; 2],
    points: [[Jet<Range, N>; 2]; 4],
    chords: [[Jet<Range, N>; 2]; 3],
    directions: [[Jet<Range, N>; 2]; 4],
    curvatures: [Jet<Range, N>; 4],
    lengths: [Jet<Range, N>; 3],
}

/// The size of the ball over one proof interval: at the three samples and over the interval as jets, for the predictor
/// and the derivatives over the interval, and at the nodes of the interval ([`QuinticNodes::over`]), in their order.
struct Sizes {
    samples: [Scalar; 3],
    over: Scalar,
    nodes: [Range; QuinticNodes::COUNT],
}

/// The number at the share `t` of the way from `a` to `b`, in the arithmetic of `t`: the interpolation between two
/// samples of a size law ([`Law::value_at`]).
fn between<T: JetScalar>(a: f64, b: f64, t: T) -> T {
    T::constant(a).plus(T::constant(b).minus(T::constant(a)).times(t))
}

impl<const V: usize, S: Supports<V>, C: Course> Motion<'_, V, S, C> {
    /// The size law is evaluated at the fraction of travel along the selected Edge: at the samples and the nodes, each
    /// at the travel to it ([`Lengths::to_each`]), and over the interval at the travel over it. Its length is monotone,
    /// so the two ends enclose the value over the whole interval.
    fn sizes(&self, samples: [Sample<V>; 3], domain: Range) -> Option<Sizes> {
        let law = self.size.law();
        if law.is_constant() {
            let v = Range::point(law.at(0.0));
            return Some(Sizes {
                samples: [Scalar::constant(v); 3],
                over: Scalar::constant(v),
                nodes: [v; QuinticNodes::COUNT],
            });
        }
        let lengths = self
            .lengths
            .get_or_build(|| Lengths::of(&self.course, self.start, self.end))
            .as_ref()?;
        let travel = self.course.travel(lengths, samples.map(|s| s.u), domain)?;
        if !LowerBound::new(travel.total.lo()).exceeds(UpperBound::new(LINEAR_RESOLUTION)) {
            return None;
        }
        let size = |length: Scalar| law.value_at(length.over(Scalar::constant(travel.total)), between);
        let nodes = lengths.to_each(&self.course, QuinticNodes::over(domain))?;
        Some(Sizes {
            samples: travel.samples.map(size),
            over: size(travel.over),
            nodes: nodes.map(|length| law.value_at(length.over(travel.total), between)),
        })
    }

    /// The positive turn has cosine equal to the dot product of
    /// the radii to the two springs. Three equations close the arc.
    fn evaluate<const N: usize>(
        &self,
        u: Jet<Range, N>,
        size: Jet<Range, N>,
        state: State<Jet<Range, N>, V>,
    ) -> Option<(State<Jet<Range, N>, V>, Layout<N>)> {
        let constant = <Jet<Range, N> as JetScalar>::constant;
        let [turn, l0, l1, kappa] = [0, 1, 2, 3].map(|i| state[i]);
        let [cos, sin] = radial(turn);
        let r = match self.size {
            BallSize::Radius(_) => size,
            BallSize::Width(_) => size.over(constant(1.0).minus(cos).scaled(2.0).root()),
        };
        let Springs {
            centre,
            x,
            other,
            curvatures: [k0, k1],
            mut equations,
        } = self
            .model
            .springs(state, r, [cos, sin], self.course.point_and_tangent(u))?;
        let y = other.minus(x.times(cos)).times(sin.reciprocal());
        let zero = constant(0.0);
        let half_pi = Jet::constant(Range::new(FRAC_PI_2, UpperBound::HALF_TURN.value() / 2.0));
        let (start, end) = ([r, zero], [r.times(cos), r.times(sin)]);
        let first = Joint::at((start, half_pi), (k0, kappa), (l0, 1.0), radial, |_, _, _, _| {});
        let second = Joint::at(
            (end, half_pi.plus(turn)),
            (k1, kappa),
            (l1, -1.0),
            radial,
            |_, _, _, _| {},
        );
        let joints = [first, second];
        let dirs = joints.each_ref().map(|j| radial(j.heading));
        let [dx, dy, angle] = Joint::residual(&joints, dirs, kappa, turn.scaled(self.shape));
        // The layout equations identify the middle chord with the
        // circular chord of the remaining turn. This identity at the
        // root avoids subtracting two uncertain joint positions.
        let remaining = turn.times(constant(1.0).minus(constant(self.shape)));
        let middle = remaining.over(kappa);
        let half = remaining.scaled(0.5);
        let length = radial(half)[1].scaled(2.0).over(kappa);
        let chord = radial(joints[0].heading.plus(half)).map(|d| d.times(length));
        equations[..LAYOUT].copy_from_slice(&[cos.minus(x.dot(other)), dx, dy, angle]);
        Some((
            equations,
            Layout {
                centre,
                axes: [x, y],
                chords: [
                    joints[0].integral.map(|d| d.times(l0)),
                    chord,
                    joints[1].integral.map(|d| d.times(l1)),
                ],
                points: [start, joints[0].point, joints[1].point, end],
                directions: [[zero, constant(1.0)], dirs[0], dirs[1], [sin.scaled(-1.0), cos]],
                curvatures: [k0, kappa, kappa, k1],
                lengths: [l0, middle, l1],
            },
        ))
    }

    /// Evaluate the derivative of all equations in each
    /// coordinate using the same operations as for the residual.
    fn jacobian(&self, domain: Range, size: Range, state: State<Range, V>) -> Option<[State<Range, V>; V]> {
        let mut jacobian = [[Range::point(0.0); V]; V];
        for j in 0..V {
            let x = std::array::from_fn(|i| Jet::new([state[i], Range::point(f64::from(i == j))]));
            let values = self.evaluate(Jet::constant(domain), Jet::constant(size), x)?;
            for (row, f) in jacobian.iter_mut().zip(values.0) {
                row[j] = f.derivative(1);
            }
        }
        Some(jacobian)
    }

    /// One Newton step and the implicit slope at the same sample.
    /// Both use the derivatives of the chart over the interval being
    /// checked, including at a knot shared with a different chart.
    /// The resulting predictor is checked by its residual throughout.
    fn refined(&self, sample: Sample<V>, size: Scalar) -> Option<[State<f64, V>; 2]> {
        let at = Range::point(sample.u);
        let x = sample.values.map(Range::point);
        let jacobian = self.jacobian(at, size.value(), x)?.map(|row| row.map(Range::middle));
        let law = Jet::new([size.value(), size.derivative(1)]);
        let (residual, _) = self.evaluate(Jet::variable(at), law, x.map(Jet::constant))?;
        let solve = |order| solve_small(jacobian, residual.map(|f| -f.derivative(order).middle()));
        let step = solve(0)?;
        let values = std::array::from_fn(|i| sample.values[i] + step[i]);
        Some([values, solve(1)?])
    }

    /// The predictor is tested in a tube corresponding to at most one linear
    /// resolution of displacement at each unknown's natural lever
    /// ([`Sample::radii`]), the larger of the two ends. The box of a station
    /// follows from the station alone. Two adjacent certificates identify
    /// the same root at their shared station if both predictor boxes contain
    /// the half box about that station and both roots lie inside the half box.
    ///
    /// At any particular u the correction is a constant in its certified box. The same constant holds at every node
    /// and in the sixth derivative, which is enclosed over the whole tube: no derivative of the unknown correction
    /// enters a bound.
    fn sections(&self, domain: Range, samples: [Sample<V>; 3]) -> Option<Sections> {
        let sizes = self.sizes(samples, domain)?;
        if !sizes
            .samples
            .into_iter()
            .chain([sizes.over])
            .map(|s| s.value())
            .chain(sizes.nodes)
            .all(|s| s.hi().is_finite() && LowerBound::new(s.lo()).exceeds(UpperBound::new(LINEAR_RESOLUTION)))
        {
            return None;
        }
        let over = sizes.over;
        let [a, m, b] = [0, 1, 2].map(|i| self.refined(samples[i], sizes.samples[i]));
        let p = Prediction::new(domain, [a?, m?, b?]);
        let ends = [samples[0], samples[2]];
        let r = smaller_exact(
            ends[0].levers[0],
            ends[1].levers[0],
            "two radii of the ball, of which the smaller gives the smaller lever",
        );
        let boxes = ends.map(|sample| sample.radii());
        if !boxes
            .as_flattened()
            .iter()
            .all(|r| r.is_finite() && LowerBound::new(*r).exceeds(UpperBound::ZERO))
        {
            return None;
        }
        let radii: State<f64, V> = std::array::from_fn(|i| {
            larger_exact(
                boxes[0][i],
                boxes[1][i],
                "the tube contains the box of each end, whichever is the larger",
            )
        });
        let u_over = Scalar::variable(domain);
        let predicted = p.at(u_over);
        let tube: State<Scalar, V> =
            std::array::from_fn(|i| predicted[i].plus(Jet::constant(Range::around(0.0, radii[i]))));
        let resolved = |i: usize, lever| LowerBound::new(tube[i].value().lo()).times(LowerBound::new(lever));
        if !(resolved(0, r).exceeds(UpperBound::new(LINEAR_RESOLUTION))
            && LowerBound::new(std::f64::consts::PI).exceeds(UpperBound::new(tube[0].value().hi()))
            && resolved(1, 1.0).exceeds(UpperBound::new(LINEAR_RESOLUTION))
            && resolved(2, 1.0).exceeds(UpperBound::new(LINEAR_RESOLUTION))
            && resolved(3, r).exceeds(UpperBound::new(PARAMETER_RESOLUTION)))
        {
            return None;
        }
        let places = QuinticNodes::over(domain);
        let nodes: [_; QuinticNodes::COUNT] = std::array::from_fn(|k| {
            let u = Value::constant(Range::point(places[k]));
            (u, Value::constant(sizes.nodes[k]), p.at(u))
        });
        let (whole, over_interval) = self.evaluate(u_over, over, tube)?;
        let mut residuals = [[Range::point(0.0); QuinticNodes::COUNT]; V];
        for (k, &(u, size, state)) in nodes.iter().enumerate() {
            let (equations, _) = self.evaluate(u, size, state)?;
            for (row, f) in residuals.iter_mut().zip(equations) {
                row[k] = f.value();
            }
        }
        let residual =
            std::array::from_fn(|i| QuinticNodes::enclosed(residuals[i], whole[i].derivative(SIXTH), domain));
        let jacobian = self.jacobian(domain, over.value(), tube.map(|x| x.value()))?;
        let error = Newton::certified_error(residual, jacobian, radii)?;
        for (sample, around) in ends.iter().zip(boxes) {
            let here = p.at(Value::constant(Range::point(sample.u)));
            for i in 0..V {
                let separation = here[i].value().reach_from(sample.values[i]) + error[i];
                if !LowerBound::new(around[i] / 2.0).exceeds(separation) {
                    return None;
                }
            }
        }
        let mut at_nodes = Vec::with_capacity(QuinticNodes::COUNT);
        for (u, size, state) in nodes {
            let corrected = std::array::from_fn(|i| state[i].plus(Jet::constant(Range::around(0.0, error[i].value()))));
            at_nodes.push(self.evaluate(u, size, corrected)?.1);
        }
        Some(Sections {
            domain,
            at_nodes,
            over: over_interval,
        })
    }
}

/// The moving section over one proof interval: its layout at the nodes, in their order, and over the interval, whose
/// sixth derivative bounds what the nodes do not see.
struct Sections {
    domain: Range,
    at_nodes: Vec<Layout<1>>,
    over: Layout<ORDERS>,
}

impl Sections {
    /// A quantity of the layout over the interval from its values at the nodes.
    fn enclosed(&self, quantity: impl Fn(&Layout<1>) -> Range, over: Scalar) -> Range {
        QuinticNodes::enclosed(
            std::array::from_fn(|k| quantity(&self.at_nodes[k])),
            over.derivative(SIXTH),
            self.domain,
        )
    }

    /// Compare the centre to the same offset solution as the section. One piece of the fitted path, a quintic, spans
    /// the interval, so the sixth derivative of the difference is that of the centre.
    fn centre_error(&self, path: &crate::Pieces<Vec3>) -> UpperBound {
        let index = path.piece(self.domain.middle());
        let span = Range::new(path.breaks()[index], path.breaks()[index + 1]);
        assert!(
            pm_numerics::equal_exact(
                &span.meet_exact(self.domain),
                &Some(self.domain),
                "containment in a single polynomial"
            ),
            "the centre piece must cover the proof interval"
        );
        let nodes = QuinticNodes::over(self.domain);
        let gaps: [[Range; 3]; QuinticNodes::COUNT] =
            std::array::from_fn(|k| self.at_nodes[k].off_path(path, index, span, nodes[k]));
        UpperBound::length_over(std::array::from_fn::<_, 3, _>(|d| {
            let sixth = self.over.centre.coordinate(d).derivative(SIXTH);
            QuinticNodes::enclosed(gaps.map(|gap| gap[d]), sixth, self.domain)
        }))
    }

    /// The part of the arc over the span `ends` of its nodes against the fitted row over `across` in v; none where
    /// its width may vanish.
    fn piece(&self, ends: [usize; 2], across: Range) -> Option<MovingPiece> {
        let at_nodes: Vec<Piece<1>> = self.at_nodes.iter().map(|l| l.piece(ends)).collect();
        let over = self.over.piece(ends);
        let enclosed = |quantity: &dyn Fn(&Piece<1>) -> Range, over: Scalar| {
            QuinticNodes::enclosed(
                std::array::from_fn(|k| quantity(&at_nodes[k])),
                over.derivative(SIXTH),
                self.domain,
            )
        };
        let start = enclosed(&|p| p.start.value(), over.start);
        let width = enclosed(&|p| p.width.value(), over.width);
        if !LowerBound::new(width.lo()).exceeds(UpperBound::ZERO) {
            return None;
        }
        let limits = Range::new(
            if ends[0] == 0 { f64::NEG_INFINITY } else { 0.0 },
            if ends[1] == 3 { f64::INFINITY } else { 1.0 },
        );
        let directions = std::array::from_fn(|i| {
            let change = over.controls[i + 1].minus(over.controls[i]);
            std::array::from_fn(|d| {
                let at = |p: &Piece<1>| {
                    let [a, b] = [i, i + 1].map(|i| p.controls[i].coordinate(d).value());
                    b.minus(a)
                };
                enclosed(&at, change.coordinate(d))
            })
        });
        let reference = across.minus(start).over(width).meet_exact(limits)?;
        let shared = start.plus(reference.times(width)).meet_exact(across)?;
        let remainder = QuinticNodes::remainder(over.sixth_at_fixed_place(shared), self.domain);
        Some(MovingPiece {
            domain: self.domain,
            around: at_nodes.iter().map(|p| Controls::around(&p.controls)).collect(),
            at_nodes,
            over,
            start,
            width,
            limits,
            directions,
            remainder,
        })
    }
}

/// One Hermite piece in normalized v. Its controls are displacements
/// from the first point, so they scale with the length of the piece.
struct Piece<const N: usize> {
    start: Jet<Range, N>,
    width: Jet<Range, N>,
    origin: Jet3<Range, N>,
    controls: [Jet3<Range, N>; PIECE_POINTS],
}

/// The parts into which the place v is divided for the bound of the sixth derivative of a piece at a fixed place. Its
/// overestimation grows with the range of the place and counts by 1/23,040 only ([`QuinticNodes::remainder`]): a
/// quarter of a piece keeps it small against the fit, finer parts change no bound that decides.
const PLACE_PARTS: usize = 4;

impl Piece<ORDERS> {
    /// A bound of |∂u⁶ S| at every fixed v in `places`: the local coordinate of a fixed place moves with the piece.
    fn sixth_at_fixed_place(&self, places: Range) -> UpperBound {
        let bounds: Vec<f64> = pm_numerics::part_bounds(places.lo(), places.hi(), PLACE_PARTS).collect();
        let rate = self.width.reciprocal();
        bounds.windows(2).fold(UpperBound::ZERO, |largest, part| {
            let t = Scalar::constant(Range::new(part[0], part[1]))
                .minus(self.start)
                .times(rate);
            let along = t.vector_interpolator();
            let mut row = self.controls;
            for n in (1..PIECE_POINTS).rev() {
                for i in 0..n {
                    row[i] = along(row[i], row[i + 1]);
                }
            }
            largest.larger(UpperBound::length_over(self.origin.plus(row[0]).ranges(SIXTH)))
        })
    }
}

impl<const N: usize> Layout<N> {
    /// The centre of the layout at u less the piece `index` of the centre path `path` over `span` there.
    fn off_path(&self, path: &crate::Pieces<Vec3>, index: usize, span: Range, u: f64) -> [Range; 3] {
        let start = Range::point(span.lo());
        let x = Range::point(u).minus(start).over(Range::point(span.hi()).minus(start));
        let centre = self.centre.ranges(0);
        std::array::from_fn(|d| {
            let fit = path.coefficients()[index]
                .iter()
                .rev()
                .fold(Range::point(0.0), |v, p| v.times(x).plus(Range::point(p.component(d))));
            centre[d].minus(fit)
        })
    }

    /// The share of the arc of the layout that the transition at the end `i` (0 at the start, 1 at the end) reaches.
    fn reach_share(&self, i: usize) -> Jet<Range, N> {
        let [a, b, c] = self.lengths;
        [a, c][i].scaled(2.0 * CURVATURE_REACH).over(a.plus(b).plus(c))
    }

    fn piece(&self, [a, b]: [usize; 2]) -> Piece<N> {
        let [left, middle, right] = self.lengths;
        let half = left.plus(middle).plus(right).scaled(0.5);
        let one = <Jet<Range, N> as JetScalar>::constant(1.0);
        let span = [
            one.scaled(-1.0),
            left.over(half).minus(one),
            one.minus(right.over(half)),
        ];
        let [x, y] = self.axes;
        let lift = |[u, v]: [Jet<Range, N>; 2]| x.times(u).plus(y.times(v));
        let zero = Jet3::<Range, N>::constant([Range::point(0.0); 3]);
        let chord = self.chords[a..b].iter().copied().map(lift).fold(zero, Jet3::plus);
        let data = |i: usize, point| {
            let [u, v] = self.directions[i];
            [point, lift([u, v]), lift([v.scaled(-1.0), u]).times(self.curvatures[i])]
        };
        let mut controls = [zero; PIECE_POINTS];
        let length = self.lengths[a..b]
            .iter()
            .copied()
            .reduce(Jet::plus)
            .expect("a piece joins distinct nodes");
        hermite_controls(
            length,
            &data(a, zero),
            &data(b, chord),
            &mut controls,
            zero,
            |p, q, t| p.plus(q.times(t)),
        );
        Piece {
            start: span[a],
            width: length.over(half),
            origin: self.centre.plus(lift(self.points[a])),
            controls,
        }
    }
}

/// The controls of a quintic about computed points: each control lies within `radius` of its point in every coordinate.
/// The comparisons of a row run on the points alone, and one bound per polynomial carries what the radii and the
/// roundings add.
#[derive(Clone, Copy)]
struct Controls {
    points: [[f64; 3]; PIECE_POINTS],
    radius: UpperBound,
}

impl Controls {
    /// About the middles of the ranges of the controls.
    fn around(controls: &[Jet3<Range, 1>; PIECE_POINTS]) -> Self {
        let ranges = controls.each_ref().map(|c| c.ranges(0));
        Self::about(ranges)
    }

    /// About the middles of `ranges`; an infinite radius where a range is not finite.
    fn about(ranges: [[Range; 3]; PIECE_POINTS]) -> Self {
        if !ranges
            .iter()
            .flatten()
            .all(|r| r.lo().is_finite() && r.hi().is_finite())
        {
            return Self {
                points: [[0.0; 3]; PIECE_POINTS],
                radius: UpperBound::new(f64::INFINITY),
            };
        }
        let points = ranges.map(|c| c.map(Range::middle));
        let radius = ranges.iter().zip(&points).fold(UpperBound::ZERO, |radius, (c, p)| {
            (0..3).fold(radius, |radius, d| radius.larger(c[d].reach_from(p[d])))
        });
        Self { points, radius }
    }

    /// The controls over the part from the local coordinate `a` to `b`, which also reach beyond [0, 1]: the blossoms on
    /// the points with the radius carried step by step ([`blossoms_around`]).
    fn restricted(&self, [a, b]: [Range; 2]) -> Self {
        if !(self.radius.is_finite() && [a, b].iter().all(|x| x.lo().is_finite() && x.hi().is_finite())) {
            return Self {
                points: self.points,
                radius: UpperBound::new(f64::INFINITY),
            };
        }
        let argument = |x: Range| {
            let middle = x.middle();
            (middle, x.reach_from(middle))
        };
        let around: [Around; PIECE_POINTS] = self.points.map(|p| (p, self.radius));
        let mut out = around;
        blossoms_around(&around, [argument(a), argument(b)], &mut out);
        Self {
            points: out.map(|(p, _)| p),
            radius: out.iter().fold(UpperBound::ZERO, |radius, (_, r)| radius.larger(*r)),
        }
    }

    /// The controls of this polynomial less those of `other`, which is moved by `origin`, over the same part.
    fn difference(&self, other: &Self, origin: [Range; 3]) -> Self {
        let mut points = [[0.0; 3]; PIECE_POINTS];
        let mut radius = UpperBound::ZERO;
        for (point, (p, q)) in points.iter_mut().zip(self.points.iter().zip(&other.points)) {
            for d in 0..3 {
                let exact = Range::point(p[d]).minus(Range::point(q[d])).minus(origin[d]);
                if !(exact.lo().is_finite() && exact.hi().is_finite()) {
                    return Self {
                        points: self.points,
                        radius: UpperBound::new(f64::INFINITY),
                    };
                }
                point[d] = exact.middle();
                radius = radius.larger(exact.reach_from(point[d]));
            }
        }
        Self {
            points,
            radius: radius + self.radius + other.radius,
        }
    }

    /// A bound of the length of the polynomial less the one of the controls `centre`, by the convex hull.
    fn reach_from(&self, centre: &[[f64; 3]; PIECE_POINTS]) -> UpperBound {
        let largest = self
            .points
            .iter()
            .zip(centre)
            .fold(UpperBound::ZERO, |largest, (p, c)| {
                largest.larger(UpperBound::length_over(std::array::from_fn::<_, 3, _>(|d| {
                    Range::point(p[d]).minus(Range::point(c[d]))
                })))
            });
        largest + UpperBound::length_over([Range::around(0.0, self.radius.value()); 3])
    }
}

/// A bound over the whole interval of the length of a family of polynomials in v over one part of it, from its
/// controls at the nodes, with the `remainder` at a fixed place ([`QuinticNodes::remainder`]).
///
/// For a fixed place v take the family less any one polynomial c(v): that difference rises between the nodes by the
/// share of its own size only, so |c(v)| plus its bound holds the length. With c the middle of the controls over the
/// nodes the bound approaches the size of the family as the interval shrinks; with c = 0 it is the nearer one where the
/// family changes its sign. Both hold, and the smaller one is given.
fn bound_over(at_nodes: &[Controls], remainder: UpperBound) -> UpperBound {
    let none = [[0.0; 3]; PIECE_POINTS];
    let mut middle = none;
    for (i, point) in middle.iter_mut().enumerate() {
        for (d, x) in point.iter_mut().enumerate() {
            let values = at_nodes.iter().map(|c| Range::point(c.points[i][d]));
            *x = values.reduce(Range::union).expect("an interval has nodes").middle();
        }
    }
    let about = |centre| {
        let largest = at_nodes
            .iter()
            .fold(UpperBound::ZERO, |largest, c| largest.larger(c.reach_from(centre)));
        QuinticNodes::bound(largest, remainder)
    };
    let mean = Controls {
        points: middle,
        radius: UpperBound::ZERO,
    };
    about(&none).smaller(mean.reach_from(&none) + about(&middle))
}

/// The Bernstein bases at the nodes of `domain` ([`QuinticNodes::over`]) in the local coordinate of the span `span`
/// in u, which all the patches of a row over that span share ([`FittedPatch::new`]).
fn bases_at_nodes(span: (f64, f64), domain: Range) -> [BasisAround<PIECE_POINTS>; QuinticNodes::COUNT] {
    let start = Range::point(span.0);
    let width = Range::point(span.1).minus(start);
    QuinticNodes::over(domain).map(|u| {
        let x = Range::point(u).minus(start).over(width);
        let middle = x.middle();
        BasisAround::at((middle, x.reach_from(middle)))
    })
}

/// The columns of a patch at one u, given by the basis there: the controls of its parameter line across the band. The
/// weights of the basis are positive and sum to one, so the hull of the controls bounds every sum.
fn line_at(patch: &Patch, basis: &BasisAround<PIECE_POINTS>) -> Controls {
    let columns: [Around; PIECE_POINTS] =
        std::array::from_fn(|j| basis.value(&std::array::from_fn(|i| patch.point(i, j).coordinates())));
    Controls {
        points: columns.map(|(point, _)| point),
        radius: columns
            .iter()
            .fold(UpperBound::ZERO, |radius, (_, r)| radius.larger(*r)),
    }
}

/// A fitted patch with its parameter lines at the nodes of the interval.
struct FittedPatch<'a> {
    patch: &'a Patch,
    lines: Vec<Controls>,
}

impl<'a> FittedPatch<'a> {
    /// The patch with its lines at the nodes of the interval, by the bases there ([`bases_at_nodes`]).
    ///
    /// # Preconditions
    /// `bases` are those at the nodes of the interval over the span in u of `patch`, a biquintic.
    fn new(patch: &'a Patch, bases: &[BasisAround<PIECE_POINTS>; QuinticNodes::COUNT]) -> Self {
        Self {
            patch,
            lines: bases.iter().map(|basis| line_at(patch, basis)).collect(),
        }
    }

    /// Its span across the band.
    fn span(&self) -> Range {
        let r = self.patch.region();
        Range::new(r.min.y, r.max.y)
    }
}

/// A piece of the moving section over one proof interval.
struct MovingPiece {
    domain: Range,
    at_nodes: Vec<Piece<1>>,
    /// The controls at the nodes for the comparison at fixed places.
    around: Vec<Controls>,
    over: Piece<ORDERS>,
    /// Where the piece starts in v and how wide it is, over the interval.
    start: Range,
    width: Range,
    /// The local coordinates compared: those of the piece, and beyond the springs its continuation.
    limits: Range,
    /// The differences of its controls in sequence, over the interval.
    directions: [[Range; 3]; PIECE_DEGREE],
    /// What the nodes do not see of the piece at a fixed place.
    remainder: UpperBound,
}

impl MovingPiece {
    /// Bound the distance to a fitted patch over all the places both may share, and the motion of the patch along the
    /// piece; `Some(None)` where they share none, none where the motion has no bound.
    fn compare(&self, fitted: &FittedPatch<'_>) -> Option<Option<(UpperBound, LowerBound)>> {
        let Some(overlap) = Overlap::between(self.start, self.width, fitted.span(), self.limits) else {
            return Some(None);
        };
        let forward = overlap.forward(&self.directions, fitted.patch)?;
        // Any place of the overlap at any u: where the continuation that the piece needs to span them all is no longer
        // than the piece, compare at fixed places. The fitted patch is a quintic along each, with no sixth derivative.
        let local = overlap.shared.minus(self.start).over(self.width);
        let one = Range::point(1.0);
        let reach = Range::new(overlap.reference.minus(one).lo(), overlap.reference.plus(one).hi());
        let near = pm_numerics::equal_exact(
            &local.meet_exact(reach),
            &Some(local),
            "containment of two enclosures as they stand; either comparison bounds the distance",
        );
        let error = if near {
            self.error_at_fixed_places(overlap.shared, fitted)
        } else {
            self.error_along(&overlap, fitted.patch)
        };
        Some(Some((error, forward)))
    }

    fn error_at_fixed_places(&self, shared: Range, fitted: &FittedPatch<'_>) -> UpperBound {
        let span = fitted.span();
        let ends = [shared.lo(), shared.hi()].map(Range::point);
        let width = Range::point(span.hi()).minus(Range::point(span.lo()));
        let on_patch = ends.map(|v| v.minus(Range::point(span.lo())).over(width));
        let whole = pm_numerics::equal_exact(&shared, &span, "the part is the stored span");
        let differences: Vec<Controls> = self
            .at_nodes
            .iter()
            .zip(&self.around)
            .zip(&fitted.lines)
            .map(|((piece, controls), line)| {
                let on_piece = ends.map(|v| v.minus(piece.start.value()).over(piece.width.value()));
                let fit = if whole { *line } else { line.restricted(on_patch) };
                fit.difference(&controls.restricted(on_piece), piece.origin.ranges(0))
            })
            .collect();
        bound_over(&differences, self.remainder)
    }

    /// The comparison in the common coordinate of both ([`Overlap`]), for a piece that moves by more than its width.
    fn error_along(&self, overlap: &Overlap, patch: &Patch) -> UpperBound {
        let differences: Vec<Controls> = QuinticNodes::over(self.domain)
            .into_iter()
            .zip(&self.at_nodes)
            .map(|(u, piece)| Controls::about(overlap.difference(piece, patch, Range::point(u)).map(|d| d.ranges(0))))
            .collect();
        let sixth = overlap
            .difference(&self.over, patch, self.domain)
            .iter()
            .fold(UpperBound::ZERO, |largest, d| {
                largest.larger(UpperBound::length_over(d.ranges(SIXTH)))
            });
        bound_over(&differences, QuinticNodes::remainder(sixth, self.domain))
    }
}

/// At a common v write t for its local coordinate in the moving
/// reference and s for that in the fixed patch. Use w = t + s to
/// compare them. Solving for t and s divides only by the sum of
/// widths, even on an arbitrarily short middle piece.
struct Overlap {
    reference: Range,
    /// The places v that both may share at some u.
    shared: Range,
    sum: Range,
}

impl Overlap {
    /// Enclose all the shared places, including a possible point
    /// overlap and continuation of the two outer polynomials.
    fn between(start: Range, width: Range, span: Range, limits: Range) -> Option<Self> {
        let reference = span.minus(start).over(width).meet_exact(limits)?;
        let shared = start.plus(reference.times(width)).meet_exact(span)?;
        let fit = shared
            .minus(Range::point(span.lo()))
            .over(Range::point(span.hi()).minus(Range::point(span.lo())));
        Some(Self {
            reference,
            shared,
            sum: reference.plus(fit),
        })
    }

    /// The two local coordinates at each end of the common interval.
    fn ends<const N: usize>(&self, piece: &Piece<N>, span: Range) -> [(Jet<Range, N>, Jet<Range, N>); 2] {
        let constant = <Jet<Range, N> as JetScalar>::constant;
        let a = constant(span.lo());
        let delta = a.minus(piece.start);
        let h = constant(span.hi()).minus(a);
        let scale = h.plus(piece.width).reciprocal();
        let [[t0, s0], [t1, s1]] = [self.sum.lo(), self.sum.hi()].map(|w| {
            [
                h.scaled(w).plus(delta).times(scale),
                piece.width.scaled(w).minus(delta).times(scale),
            ]
        });
        [(t0, t1), (s0, s1)]
    }

    /// Restrict the hodograph of the piece, given by its `directions`, to all
    /// possible overlaps without ever dividing by their widths.
    fn forward(&self, directions: &[[Range; 3]; PIECE_DEGREE], patch: &Patch) -> Option<LowerBound> {
        let mut hull = *directions;
        let (a, b) = self.reference.ends();
        controls_at(directions, (Range::point(a), Range::point(b)), &mut hull, |p, q, t| {
            let other = Range::point(1.0).minus(t);
            std::array::from_fn(|i| p[i].times(other).plus(q[i].times(t)))
        });
        let fitted = patch.partial_ranges(false);
        // The same minimum holds for any convex combination of the
        // controls by the triangle inequality for its length.
        let mut least = None;
        for d in hull {
            let dot = dot_of_ranges(d, fitted).lo();
            if !LowerBound::new(dot).exceeds(UpperBound::ZERO) {
                return None;
            }
            let projected = Range::point(dot).over(Range::point(UpperBound::length_over(d).value()));
            let component = LowerBound::new(projected.lo());
            least = Some(least.map_or(component, |m: LowerBound| m.smaller(component)));
        }
        least
    }

    fn restrict<const N: usize>(
        controls: &[Jet3<Range, N>; PIECE_POINTS],
        part: (Jet<Range, N>, Jet<Range, N>),
    ) -> [Jet3<Range, N>; PIECE_POINTS] {
        let left = part.0.vector_interpolator();
        let right = part.1.vector_interpolator();
        let mut out = *controls;
        controls_at(controls, (&left, &right), &mut out, |p, q, at| at(p, q));
        out
    }

    /// Express both polynomials in displacements from the same
    /// moving point, then compare them coefficient by coefficient.
    fn difference<const N: usize>(
        &self,
        piece: &Piece<N>,
        patch: &Patch,
        along: Range,
    ) -> [Jet3<Range, N>; PIECE_POINTS] {
        let rect = patch.region();
        let [t, s] = self.ends(piece, Range::new(rect.min.y, rect.max.y));
        let columns = std::array::from_fn(|j| {
            let controls = std::array::from_fn::<_, PIECE_POINTS, _>(|i| patch.point(i, j));
            let curve = Segment::polynomial(rect.min.x, rect.max.x, &controls);
            let ranges = curve
                .derivative_boxes_over::<N>(along.ends())
                .map(|b| std::array::from_fn(|k| Range::new(b.min.component(k), b.max.component(k))));
            Jet3::of_ranges(ranges).minus(piece.origin)
        });
        let reference = Self::restrict(&piece.controls, t);
        let fit = Self::restrict(&columns, s);
        std::array::from_fn(|k| fit[k].minus(reference[k]))
    }
}

impl<'a, const V: usize, S: Supports<V>, C: Course> Motion<'a, V, S, C> {
    fn new(blend: &'a BlendDefinition, model: S, course: C, shape: f64, lengths: Arc<Cache<Option<Lengths>>>) -> Self {
        let [BlendSupport::Surface(left, _), BlendSupport::Surface(right, _)] = [blend.left(), blend.right()] else {
            panic!("the ball has two Surface supports")
        };
        let (start, end) = (blend.t0(), blend.t1());
        Self {
            model,
            course,
            supports: [left, right],
            size: blend.section().ball_size().expect("a rolling ball"),
            start,
            end,
            shape,
            lengths,
        }
    }

    /// The sections at the ends and the middle of a proof interval and what the unknowns of the layout are there; none
    /// where one of them has no layout.
    fn sampled(&self, solutions: &[SectionSolution; 3]) -> Option<([CurvatureStation; 3], [Sample<V>; 3])> {
        let [a, m, b] = solutions
            .each_ref()
            .map(|s| CurvatureStation::at(self.supports, s, self.shape).ok());
        let stations = [a?, m?, b?];
        let samples = std::array::from_fn(|i| Sample::new(&solutions[i], &stations[i], &self.model));
        Some((stations, samples))
    }

    /// Whether the sections over the proof interval of `solutions` can be enclosed.
    fn encloses(&self, solutions: &[SectionSolution; 3]) -> bool {
        let domain = Range::new(solutions[0].u, solutions[2].u);
        self.sampled(solutions)
            .is_some_and(|(_, samples)| self.sections(domain, samples).is_some())
    }

    /// The bounds of the fitted row `patches` against the moving section over the proof interval of `solutions`
    /// (its ends and middle), or none where an overlap of a section piece and a patch has no bound or the bound leaves
    /// `within`.
    fn check(
        &self,
        patches: &[Patch],
        solutions: [SectionSolution; 3],
        centres: Option<&crate::Pieces<Vec3>>,
        within: impl Fn(f64) -> bool,
    ) -> Option<CurvatureBounds> {
        let domain = Range::new(solutions[0].u, solutions[2].u);
        let contains_interval = |a, b, part: Range| {
            pm_numerics::equal_exact(
                &Range::new(a, b).meet_exact(part),
                &Some(part),
                "any gap would leave a part of the proof interval outside the polynomial domain",
            )
        };
        assert!(
            domain.resolved_middle().is_some_and(|m| pm_numerics::equal_exact(
                &m,
                &solutions[1].u,
                "the two Taylor expansions use the midpoint of the same proof interval"
            )),
            "expected endpoints and midpoint of the proof interval"
        );
        assert!(
            !patches.is_empty()
                && patches.iter().all(|p| {
                    let r = p.region();
                    !p.rational
                        && p.degrees() == (PIECE_DEGREE, PIECE_DEGREE)
                        && contains_interval(r.min.x, r.max.x, domain)
                }),
            "all patches must be polynomial biquintics containing the interval"
        );
        assert!(
            contains_interval(
                patches[0].region().min.y,
                patches[patches.len() - 1].region().max.y,
                Range::new(-1.0, 1.0)
            ) && patches.windows(2).all(|pair| pm_numerics::equal_exact(
                &pair[0].region().max.y,
                &pair[1].region().min.y,
                "the same knot bounds adjacent patches"
            )),
            "the patches must cover a contiguous row in increasing order"
        );
        let (stations, samples) = self.sampled(&solutions)?;
        let spans = stations[1].arc.spans();
        let mut sections = self.sections(domain, samples)?;
        let [left, middle, right] = sections.over.lengths.map(|l| l.value());
        let total = left.plus(middle).plus(right);
        if stations[1].arc.has_middle() {
            if !LowerBound::new(middle.lo()).exceeds(UpperBound::new(parameter_resolution_at(total.hi()))) {
                return None;
            }
        } else {
            if !LowerBound::new(parameter_resolution_at(total.lo())).exceeds(UpperBound::new(middle.hi())) {
                return None;
            }
            for layout in &mut sections.at_nodes {
                layout.lengths[1] = Jet::constant(Range::point(0.0));
            }
            sections.over.lengths[1] = Jet::constant(Range::point(0.0));
        }
        // The fitted row can extend beyond the reach of a transition
        // between sampled stations. Compare the polynomials on the whole
        // row but certify use only over their common reach.
        let one = Range::point(1.0);
        let across = Range::new(patches[0].region().min.y, patches[patches.len() - 1].region().max.y);
        let ends = [Range::point(-across.lo()), Range::point(across.hi())];
        let reach = [0, 1].map(|i| {
            let share = sections.enclosed(|l| l.reach_share(i).value(), sections.over.reach_share(i));
            LowerBound::new(ends[i].minus(one).union(share).lo())
        });
        let mut bound = centres.map_or(UpperBound::ZERO, |path| sections.centre_error(path));
        if !within(bound.value()) {
            return None;
        }
        // The patches of the row share their span in u, and so the bases at the nodes.
        let span = (patches[0].region().min.x, patches[0].region().max.x);
        assert!(
            patches.iter().all(|p| pm_numerics::equal_exact(
                &(p.region().min.x, p.region().max.x),
                &span,
                "the knots of one row bound all its patches in u"
            )),
            "the patches of a row share their span in u"
        );
        let bases = bases_at_nodes(span, domain);
        let fitted: Vec<FittedPatch<'_>> = patches.iter().map(|p| FittedPatch::new(p, &bases)).collect();
        let mut forward = None;
        for &span in spans {
            let piece = sections.piece(span, across)?;
            for patch in &fitted {
                let Some((error, projection)) = piece.compare(patch)? else {
                    continue;
                };
                forward = Some(forward.map_or(projection, |m: LowerBound| m.smaller(projection)));
                bound = bound.larger(error);
                if !within(bound.value()) {
                    return None;
                }
            }
        }
        Some(CurvatureBounds {
            position: bound,
            reach,
            forward: forward?,
            intervals: 1,
        })
    }
}
