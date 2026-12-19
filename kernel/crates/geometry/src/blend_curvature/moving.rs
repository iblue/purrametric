//! A posteriori bounds for a moving curvature section. The offset
//! equations supply the spring frame and normal curvatures. Both the
//! layout and the comparison of the moving knots use that same frame.

mod charts;
#[cfg(any(test, feature = "test-support"))]
mod rim;
#[cfg(any(test, feature = "test-support"))]
pub use charts::PolynomialSections;
#[cfg(any(test, feature = "test-support"))]
pub use rim::rim_section_error;

use super::*;
use crate::bernstein::{Patch, controls_at, hermite_controls};
use crate::pieces::{PIECE_DEGREE, PIECE_POINTS};
use crate::{BallSize, BlendDefinition, BlendSupport, NormalSide, Wave};
use pm_numerics::{Jet, Jet3, dot_of_ranges};

/// Turn, both transition lengths and middle curvature, in that order.
const LAYOUT: usize = 4;

/// The predictor has the same degree as the fit. Use the next
/// derivative over the whole interval for the Taylor remainder.
const ORDERS: usize = PIECE_POINTS + 1;

/// The orders of the jets at the middle of the interval, one fewer than those over it: the Taylor polynomial about the
/// middle reads the orders below the last, the remainder the last over the interval ([`Jet::taylor_over`]).
const CENTRE_ORDERS: usize = ORDERS - 1;
type Scalar = Jet<Range, ORDERS>;
type State<T, const V: usize> = [T; V];

/// An approximation at one station. Only the residual of the
/// interpolant enters the proof, so these data need no error estimate.
#[derive(Clone, Copy)]
struct Sample<const V: usize> {
    u: f64,
    values: State<f64, V>,
}

impl<const V: usize> Sample<V> {
    fn new(solution: &SectionSolution, station: &CurvatureStation) -> Self {
        let arc = &station.arc;
        let end = arc.nodes[3].point;
        let mut values = [0.0; V];
        values[..LAYOUT].copy_from_slice(&[
            atan2(end.y, end.x),
            arc.lengths[0],
            arc.lengths[2],
            arc.nodes[1].curvature,
        ]);
        values[LAYOUT..].copy_from_slice(&solution.x[..V - LAYOUT]);
        Self { u: solution.u, values }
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
trait Course {
    fn point_and_tangent<const N: usize>(&self, u: Jet<Range, N>) -> [Jet3<Range, N>; 2];

    fn divisions(&self, a: f64, b: f64) -> Vec<f64>;

    /// Integrate in increasing station order and restore the sign
    /// of travel from the original start, also on the continuation.
    fn distance<const N: usize>(
        &self,
        start: f64,
        end: f64,
        expansion: impl Fn(Range) -> Option<[Jet<Range, N>; 2]>,
    ) -> Option<Range> {
        let span = Range::spanning(start, end);
        let forward = pm_numerics::equal_exact(&start, &span.lo(), "the lower limit is one of the supplied stations");
        let length = integrate(self.divisions(span.lo(), span.hi()), expansion)?;
        Some(if forward { length } else { length.scaled(-1.0) })
    }

    /// Distance from a to the three stations and over their interval,
    /// together with the total distance from a to b. The default uses
    /// the guide expression over the entire selected Edge.
    fn travel(&self, a: f64, b: f64, at: [f64; 3], domain: Range) -> Option<Travel> {
        // Use twice as many entries for the integral, whose error is
        // carried through the rest of the course.
        const TERMS: usize = 2 * ORDERS;
        let length = |end| {
            self.distance(a, end, |interval| {
                let at = |u| {
                    let [_, t] = self.point_and_tangent::<TERMS>(Jet::variable(u));
                    primitive(t, Range::point(0.0))
                };
                Some([at(Range::point(interval.middle())), at(interval)])
            })
        };
        let total = length(b)?;
        let [first, middle, last] = at.map(length);
        let lengths = [first?, middle?, last?];
        let station = |u, l| {
            let [_, t] = self.point_and_tangent::<ORDERS>(Jet::variable(u));
            primitive(t, l)
        };
        let samples = std::array::from_fn(|i| station(Range::point(at[i]), lengths[i]));
        let over = station(domain, lengths[0].union(lengths[2]));
        Some(Travel { total, samples, over })
    }
}

/// Enclosures of distance travelled. The three samples serve the
/// predictor. The midpoint and whole interval also bound its error.
struct Travel {
    total: Range,
    samples: [Scalar; 3],
    over: Scalar,
}

/// The length is an antiderivative of the speed.
fn primitive<const N: usize>(tangent: Jet3<Range, N>, value: Range) -> Jet<Range, N> {
    let mut derivatives = tangent.dot(tangent).root().derivatives();
    derivatives.rotate_right(1);
    derivatives[0] = value;
    Jet::new(derivatives)
}

/// Enclose the guide length. Share the station correction target
/// among the spans and halve the share at every bisection. The final
/// interval carries the uncertainty of both endpoint remainders and
/// of the sum into the size law.
fn integrate<const N: usize>(
    divisions: Vec<f64>,
    expansion: impl Fn(Range) -> Option<[Jet<Range, N>; 2]>,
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
            if let Some([mid, over]) = expansion(whole) {
                let centre = Range::point(whole.middle());
                let at = |u| mid.taylor_over(Range::point(u).minus(centre), over);
                let part = at(whole.hi()).minus(at(whole.lo()));
                if part.lo().is_finite() && LowerBound::new(target).exceeds(part.reach_from(part.lo())) {
                    length = length.plus(part);
                    continue;
                }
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
    fn contact_levers(&self, out: &mut [f64]);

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

/// The unit vector of a heading and its derivatives, cosine first.
fn radial<const N: usize>(angle: Jet<Range, N>) -> [Jet<Range, N>; 2] {
    let (a, b) = angle.value().ends();
    let [cos, sin] = Wave::cosine_sine_enclosures(a, b)[0];
    let (s, c) = angle.sin_cos_from((sin, cos));
    [c, s]
}

impl<const V: usize, S: Supports<V>, C: Course> Motion<'_, V, S, C> {
    /// The size law is evaluated at the fraction of travel along the
    /// selected Edge. Its length is monotone, so the two ends enclose
    /// the value over the whole interval.
    fn sizes(&self, samples: [Sample<V>; 3], domain: Range) -> Option<([Scalar; 3], Scalar)> {
        let law = self.size.law();
        if law.is_constant() {
            let v = Range::point(law.at(0.0));
            return Some(([Scalar::constant(v); 3], Scalar::constant(v)));
        }
        let travel = self.course.travel(self.start, self.end, samples.map(|s| s.u), domain)?;
        if !LowerBound::new(travel.total.lo()).exceeds(UpperBound::new(LINEAR_RESOLUTION)) {
            return None;
        }
        let constant = <Scalar as JetScalar>::constant;
        let size = |length: Scalar| {
            let fraction = length.over(Scalar::constant(travel.total));
            law.value_at(fraction, |a, b, t| {
                constant(a).plus(constant(b).minus(constant(a)).times(t))
            })
        };
        Some((travel.samples.map(size), size(travel.over)))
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

    /// The predictor is tested in a tube corresponding to one linear
    /// resolution of displacement at each unknown's natural lever.
    /// Two adjacent certificates identify the same root at their
    /// shared station if both predictor boxes contain the half box
    /// about that station and both roots lie inside the half box.
    fn sections(&self, domain: Range, samples: [Sample<V>; 3]) -> Option<(Layout<CENTRE_ORDERS>, Layout<ORDERS>)> {
        let (values, over) = self.sizes(samples, domain)?;
        let centre_size = values[1].lower::<CENTRE_ORDERS>();
        if !values
            .into_iter()
            .chain([over])
            .map(|s| s.value())
            .all(|s| s.hi().is_finite() && LowerBound::new(s.lo()).exceeds(UpperBound::new(LINEAR_RESOLUTION)))
        {
            return None;
        }
        let [a, m, b] = [0, 1, 2].map(|i| self.refined(samples[i], values[i]));
        let p = Prediction::new(domain, [a?, m?, b?]);
        let (u_centre, u_over) = (
            Jet::<Range, CENTRE_ORDERS>::variable(Range::point(p.centre)),
            Scalar::variable(domain),
        );
        let offset = domain.minus(Range::point(p.centre));
        let (at_centre, predicted) = (p.at(u_centre), p.at(u_over));
        let r = self.size.law().min();
        let mut levers = [0.0; V];
        self.model.contact_levers(&mut levers[LAYOUT..]);
        levers[..LAYOUT].copy_from_slice(&[r, 1.0, 1.0, r * r]);
        let radii = levers.map(|lever| LINEAR_RESOLUTION / lever);
        if !radii
            .iter()
            .all(|r| r.is_finite() && LowerBound::new(*r).exceeds(UpperBound::ZERO))
        {
            return None;
        }
        let box_at = std::array::from_fn::<_, V, _>(|i| predicted[i].value().plus(Range::around(0.0, radii[i])));
        let resolved = |i: usize, lever| LowerBound::new(box_at[i].lo()).times(LowerBound::new(lever));
        if !(resolved(0, r).exceeds(UpperBound::new(LINEAR_RESOLUTION))
            && LowerBound::new(std::f64::consts::PI).exceeds(UpperBound::new(box_at[0].hi()))
            && resolved(1, 1.0).exceeds(UpperBound::new(LINEAR_RESOLUTION))
            && resolved(2, 1.0).exceeds(UpperBound::new(LINEAR_RESOLUTION))
            && resolved(3, r).exceeds(UpperBound::new(PARAMETER_RESOLUTION)))
        {
            return None;
        }
        let (mid, _) = self.evaluate(u_centre, centre_size, at_centre)?;
        let (whole, _) = self.evaluate(u_over, over, predicted)?;
        let residual = std::array::from_fn(|i| mid[i].taylor_over(offset, whole[i]));
        let jacobian = self.jacobian(domain, over.value(), box_at)?;
        let error = Newton::certified_error(residual, jacobian, radii)?;
        for sample in [samples[0], samples[2]] {
            let here = p.at(Scalar::variable(Range::point(sample.u)));
            for i in 0..V {
                let separation = here[i].value().reach_from(sample.values[i]) + error[i];
                if !LowerBound::new(radii[i] / 2.0).exceeds(separation) {
                    return None;
                }
            }
        }
        // At any particular u the correction is a constant in its
        // certified box. Use this same constant through the Taylor
        // expansion about the middle. No derivative of the unknown
        // correction enters a position or transverse tangent bound.
        let correction = |i: usize| Range::around(0.0, error[i].value());
        let (_, at_middle) = self.evaluate(
            u_centre,
            centre_size,
            std::array::from_fn(|i| at_centre[i].plus(Jet::constant(correction(i)))),
        )?;
        let (_, over_interval) = self.evaluate(
            u_over,
            over,
            std::array::from_fn(|i| predicted[i].plus(Jet::constant(correction(i)))),
        )?;
        Some((at_middle, over_interval))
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

/// A section piece at the middle of the interval and over it.
type Pieces<'a> = (&'a Piece<CENTRE_ORDERS>, &'a Piece<ORDERS>);

impl Layout<ORDERS> {
    /// Compare the centre to the same offset solution as the section.
    /// Subtract the stored power polynomial before Taylor expansion so
    /// that common travel cancels in each derivative.
    fn centre_error(
        (at_middle, over): (&Layout<CENTRE_ORDERS>, &Self),
        path: &crate::Pieces<Vec3>,
        domain: Range,
    ) -> UpperBound {
        let middle = Range::point(domain.middle());
        let index = path.piece(domain.middle());
        let span = Range::new(path.breaks()[index], path.breaks()[index + 1]);
        assert!(
            pm_numerics::equal_exact(
                &span.meet_exact(domain),
                &Some(domain),
                "containment in a single polynomial"
            ),
            "the centre piece must cover the proof interval"
        );
        let (mid, over) = (
            at_middle.off_path(path, index, span, middle),
            over.off_path(path, index, span, domain),
        );
        let offset = domain.minus(middle);
        UpperBound::length_over(std::array::from_fn::<_, 3, _>(|i| {
            mid.coordinate(i).taylor_over(offset, over.coordinate(i))
        }))
    }
}

impl<const N: usize> Layout<N> {
    /// The centre of the layout less the piece `index` of the centre path `path` over `span`, both at u in `at`.
    fn off_path(&self, path: &crate::Pieces<Vec3>, index: usize, span: Range, at: Range) -> Jet3<Range, N> {
        let constant = <Jet<Range, N> as JetScalar>::constant;
        let x = Jet::<Range, N>::variable(at)
            .minus(constant(span.lo()))
            .over(constant(span.hi()).minus(constant(span.lo())));
        let point = |p| Jet3::<Range, N>::constant(Range::coordinates_of(p));
        let fit = path.coefficients()[index]
            .iter()
            .rev()
            .fold(point(Vec3::ZERO), |v, &p| v.times(x).plus(point(p)));
        self.centre.minus(fit)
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

/// At a common v write t for its local coordinate in the moving
/// reference and s for that in the fixed patch. Use w = t + s to
/// compare them. Solving for t and s divides only by the sum of
/// widths, even on an arbitrarily short middle piece.
struct Overlap {
    reference: Range,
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

    /// Form differences on the original span. Restrict its hodograph
    /// to all possible overlaps without ever dividing by their widths.
    fn forward(&self, (mid, whole): Pieces<'_>, patch: &Patch, offset: Range) -> Option<LowerBound> {
        let directions = std::array::from_fn::<_, PIECE_DEGREE, _>(|i| {
            let (a, b) = (
                mid.controls[i + 1].minus(mid.controls[i]),
                whole.controls[i + 1].minus(whole.controls[i]),
            );
            std::array::from_fn::<_, 3, _>(|k| a.coordinate(k).taylor_over(offset, b.coordinate(k)))
        });
        let mut hull = directions;
        let (a, b) = self.reference.ends();
        controls_at(&directions, (Range::point(a), Range::point(b)), &mut hull, |p, q, t| {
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

    fn error(&self, pieces: Pieces<'_>, patch: &Patch, domain: Range) -> Option<(UpperBound, LowerBound)> {
        let centre = Range::point(domain.middle());
        let offset = domain.minus(centre);
        let forward = self.forward(pieces, patch, offset)?;
        let mid = self.difference(pieces.0, patch, centre);
        let over = self.difference(pieces.1, patch, domain);
        let mut worst = UpperBound::ZERO;
        for i in 0..PIECE_POINTS {
            let delta =
                std::array::from_fn::<_, 3, _>(|k| mid[i].coordinate(k).taylor_over(offset, over[i].coordinate(k)));
            worst = worst.larger(UpperBound::length_over(delta));
        }
        Some((worst, forward))
    }
}

/// The overlap of a section piece of the reference and a fitted patch that last rejected a proof interval of a row of a
/// moving check ([`crate::BlendDefinition::curvature_section_error`]): the span of the arc of the section (as its pieces
/// number it) and the index of the patch in the row. The halves of a rejected interval mostly fail where it failed, so
/// the check of the next interval of the row compares that overlap first; whether an interval is accepted does not
/// depend on the order in which its overlaps are compared, for one over the bound rejects it wherever it lies.
///
/// Invariant: none; a hint that names no overlap of the next check is passed over. Established by the check.
///
/// # Cost
/// 32 bytes; a hint is not `Sync`.
#[derive(Debug, Default)]
pub struct OverlapHint(std::cell::Cell<Option<([usize; 2], usize)>>);

impl OverlapHint {
    /// No overlap: the check compares in its own order.
    pub fn new() -> OverlapHint {
        OverlapHint::default()
    }

    /// The overlap that last rejected an interval, if it is one of `spans` and of the `patches` patches.
    fn get(&self, spans: &[[usize; 2]], patches: usize) -> Option<([usize; 2], usize)> {
        self.0.get().filter(|(span, j)| spans.contains(span) && *j < patches)
    }
}

impl<'a, const V: usize, S: Supports<V>, C: Course> Motion<'a, V, S, C> {
    fn new(blend: &'a BlendDefinition, model: S, course: C, shape: f64) -> Self {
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
        }
    }

    /// The bounds of the fitted row `patches` against the moving section over the proof interval of `solutions`
    /// (its ends and middle), or none where an overlap of a section piece and a patch has no bound or the bound leaves
    /// `within`. The overlap `hint` names is compared first, and the one that rejects the interval is kept in it.
    fn check(
        &self,
        patches: &[Patch],
        solutions: [SectionSolution; 3],
        centres: Option<&crate::Pieces<Vec3>>,
        within: impl Fn(f64) -> bool,
        hint: &OverlapHint,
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
        let [a, m, b] = solutions
            .each_ref()
            .map(|s| CurvatureStation::at(self.supports, s, self.shape).ok());
        let stations = [a?, m?, b?];
        let spans = stations[1].arc.spans();
        let samples = std::array::from_fn(|i| Sample::new(&solutions[i], &stations[i]));
        let (mut at_middle, mut over) = self.sections(domain, samples)?;
        let [left, middle, right] = over.lengths.map(|l| l.value());
        let total = left.plus(middle).plus(right);
        if stations[1].arc.has_middle() {
            if !LowerBound::new(middle.lo()).exceeds(UpperBound::new(parameter_resolution_at(total.hi()))) {
                return None;
            }
        } else {
            if !LowerBound::new(parameter_resolution_at(total.lo())).exceeds(UpperBound::new(middle.hi())) {
                return None;
            }
            at_middle.lengths[1] = Jet::constant(Range::point(0.0));
            over.lengths[1] = Jet::constant(Range::point(0.0));
        }
        // The fitted row can extend beyond the reach of a transition
        // between sampled stations. Compare the polynomials on the whole
        // row but certify use only over their common reach.
        let one = Range::point(1.0);
        let ends = [
            Range::point(-patches[0].region().min.y),
            Range::point(patches[patches.len() - 1].region().max.y),
        ];
        let offset = domain.minus(Range::point(domain.middle()));
        let reach = [0, 1].map(|i| {
            let share = at_middle.reach_share(i).taylor_over(offset, over.reach_share(i));
            LowerBound::new(ends[i].minus(one).union(share).lo())
        });
        let mut bound = centres.map_or(UpperBound::ZERO, |path| {
            Layout::centre_error((&at_middle, &over), path, domain)
        });
        if !within(bound.value()) {
            return None;
        }
        // The section piece over the span [a, b] of the arc: its parts at the middle and over the interval, and where
        // it starts and how wide it is over the interval; none where its width may vanish.
        let piece = |[a, b]: [usize; 2]| {
            let parts = (at_middle.piece([a, b]), over.piece([a, b]));
            let start = parts.0.start.taylor_over(offset, parts.1.start);
            let width = parts.0.width.taylor_over(offset, parts.1.width);
            LowerBound::new(width.lo())
                .exceeds(UpperBound::ZERO)
                .then_some((parts, start, width))
        };
        let limits = |[a, b]: [usize; 2]| {
            Range::new(
                if a == 0 { f64::NEG_INFINITY } else { 0.0 },
                if b == 3 { f64::INFINITY } else { 1.0 },
            )
        };
        let overlap = |patch: &Patch, start: Range, width: Range, at: [usize; 2]| {
            let r = patch.region();
            Overlap::between(start, width, Range::new(r.min.y, r.max.y), limits(at))
        };
        let first = hint.get(spans, patches.len());
        let mut known = None;
        if let Some((at, j)) = first {
            let (parts, start, width) = piece(at)?;
            if let Some(part) = overlap(&patches[j], start, width, at) {
                let (error, projection) = part.error((&parts.0, &parts.1), &patches[j], domain)?;
                if !within(bound.larger(error).value()) {
                    return None;
                }
                known = Some((error, projection));
            }
        }
        let mut forward = None;
        for &at in spans {
            let (parts, start, width) = piece(at)?;
            for (j, patch) in patches.iter().enumerate() {
                if let Some(part) = overlap(patch, start, width, at) {
                    let (error, projection) = match known {
                        Some(e) if first == Some((at, j)) => e,
                        _ => part.error((&parts.0, &parts.1), patch, domain)?,
                    };
                    forward = Some(forward.map_or(projection, |m: LowerBound| m.smaller(projection)));
                    bound = bound.larger(error);
                    if !within(bound.value()) {
                        hint.0.set(Some((at, j)));
                        return None;
                    }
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
