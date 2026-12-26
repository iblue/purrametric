//! How the cubic spline through points changes with its points and its handles: the derivatives of a point of the
//! curve, and of its derivative by the parameter, by every one of them. E.g. for a solve that holds a point a length
//! along a spline and lets the points of the spline move for it.
//!
//! **What moves.** The nodes follow the points ([`NodeRule`]), so a point that moves changes the values of the spline
//! and the widths h of its intervals. A place of the curve is followed at the same fraction of its interval: the curve
//! as a set of points, its lengths and its tangents do not depend on how the parameter runs over an interval, and at a
//! fixed fraction the change is the same cubic on every interval as the curve is.
//!
//! **The steps.** Over an interval of the width h, at the fraction v and with w = 1 − v, the spline is
//! C = w Q₀ + v Q₁ + h²/6 · ((w³ − w) M₀ + (v³ − v) M₁), with the values Q and the second derivatives M at its nodes, which
//! solve A(h) M = r(Q, h, D) with D the derivatives given at the ends ([`crate::Nurbs::interpolating`]).
//!
//! 1. **By a value or a derivative at an end,** the widths fixed, M is linear with the same numbers in each coordinate:
//!    one solve of the same matrix per point.
//! 2. **By a width,** the values fixed: A · ∂M = ∂r − ∂A · M, one solve per interval.
//! 3. **A width by the points** at its two ends, by the rule of the nodes. All of them together are divided by their sum:
//!    the widths only count against each other.

use std::cmp::Ordering;

use pm_numerics::{Mat3, Vec3, compare_exact};

use crate::interpolation::{CubicEnds, SecondDerivatives};

/// How the interval between two nodes of a spline follows the distance d of its points.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NodeRule {
    /// As √d: the centripetal nodes ([`crate::centripetal_nodes`]).
    Centripetal,
    /// In proportion to d: nodes of its own that go along with the points ([`crate::moved_nodes`]).
    Along,
}

impl NodeRule {
    /// The power of the distance the interval grows with.
    fn power(self) -> f64 {
        match self {
            NodeRule::Centripetal => 0.5,
            NodeRule::Along => 1.0,
        }
    }
}

/// The change of a point of a curve and of its derivative by the parameter with one of the points that give the curve:
/// the rows of each matrix are the derivatives of x, y and z.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PointChange {
    /// That of the point.
    pub place: Mat3,
    /// That of the derivative by the parameter.
    pub rate: Mat3,
}

/// How a spline through points changes with them (see the module).
///
/// Invariant: `nodes` ascend strictly; `seconds`, every entry of `by_point` and of `by_width` have a value per node of
/// the spline, for a closed one per node but the last. Established by [`InterpolationChange::new`].
///
/// # Cost
/// 32 bytes per pair of points and 24 per point.
#[derive(Clone, Debug)]
pub struct InterpolationChange {
    nodes: Vec<f64>,
    closed: bool,
    /// The second derivatives at the nodes.
    seconds: Vec<Vec3>,
    /// Per value, then per given end: the change of the second derivatives with it, the same number in each coordinate.
    by_point: Vec<Vec<f64>>,
    /// Per interval: the change of the second derivatives with its width.
    by_width: Vec<Vec<Vec3>>,
    /// Per interval: its width times the change of the logarithm of the width with the point at its end; that with the
    /// point at its start is the opposite.
    growth: Vec<Vec3>,
}

impl InterpolationChange {
    /// The changes of the spline through `values` at `nodes` with its ends fixed by `ends`, whose nodes follow the
    /// values by `rule`.
    ///
    /// # Parameters
    /// - `nodes`, `values`, `ends`: as for [`crate::Nurbs::interpolating`].
    /// - `rule`: how the nodes go with the values.
    /// - `reach`: the change of the derivative given at an end with its handle; that at the start goes with the way from
    ///   the first value to its handle, that at the end with the way from its handle to the last value, each times this.
    ///
    /// # Preconditions
    /// Those of [`crate::Nurbs::interpolating`]; the nodes ascend strictly and no two values in a row coincide.
    ///
    /// # Cost
    /// O(n²) for n nodes: one tridiagonal system, and a solve per point and per interval.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{CubicEnds, InterpolationChange, NodeRule};
    /// use pm_numerics::Vec3;
    ///
    /// // The spline through two points is the line between them: a quarter along, it goes with the first point by three
    /// // quarters.
    /// let points = [Vec3::ZERO, Vec3::X * 4.0];
    /// let natural = CubicEnds::Open([None, None]);
    /// let change = InterpolationChange::new(&[0.0, 1.0], &points, natural, NodeRule::Centripetal, 3.0);
    /// let at = change.at(0.25);
    /// assert!((at[0].place.row(1).y - 0.75).abs() < 1e-15 && (at[1].place.row(1).y - 0.25).abs() < 1e-15);
    /// ```
    pub fn new(
        nodes: &[f64],
        values: &[Vec3],
        ends: CubicEnds<Vec3>,
        rule: NodeRule,
        reach: f64,
    ) -> InterpolationChange {
        let n = nodes.len() - 1;
        let (closed, given) = match ends {
            CubicEnds::Open(given) => (false, given.map(|d| d.is_some())),
            CubicEnds::Closed => (true, [false, false]),
        };
        let count = values.len();
        let system = SecondDerivatives::new(nodes, closed, given);
        let seconds = system.of(values, ends);
        let after = |i: usize| if closed { (i + 1) % count } else { i + 1 };
        // Step 1, three points at a time: one in each coordinate.
        let given_ends = [0, 1].into_iter().filter(|&end| given[end]);
        let sources: Vec<Source> = (0..count)
            .map(Source::Value)
            .chain(given_ends.map(Source::Handle))
            .collect();
        let mut by_point = Vec::with_capacity(sources.len());
        for three in sources.chunks(AXES.len()) {
            let mut moved = vec![Vec3::ZERO; count];
            let mut slopes = given.map(|is_given| is_given.then_some(Vec3::ZERO));
            for (&source, axis) in three.iter().zip(AXES) {
                let mut add = |end: usize, by: f64| {
                    if let Some(slope) = &mut slopes[end] {
                        *slope = *slope + axis * (reach * by);
                    }
                };
                match source {
                    Source::Value(i) => {
                        moved[i] = axis;
                        if i == 0 {
                            add(0, -1.0);
                        }
                        if i == n {
                            add(1, 1.0);
                        }
                    }
                    Source::Handle(0) => add(0, 1.0),
                    Source::Handle(end) => add(end, -1.0),
                }
            }
            let ends = if closed {
                CubicEnds::Closed
            } else {
                CubicEnds::Open(slopes)
            };
            let solved = system.of(&moved, ends);
            let in_axis = |k: usize| solved.iter().map(|m| m[k]).collect::<Vec<f64>>();
            by_point.extend((0..three.len()).map(in_axis));
        }
        // Step 2.
        let by_width = (0..n)
            .map(|j| {
                let (a, b) = (j, after(j));
                let h = nodes[j + 1] - nodes[j];
                let slope = (values[b] - values[a]) * (6.0 / (h * h));
                let mut sides = vec![Vec3::ZERO; count];
                sides[a] = sides[a] - slope - (seconds[a] * 2.0 + seconds[b]);
                sides[b] = sides[b] + slope - (seconds[a] + seconds[b] * 2.0);
                system.solve(&sides)
            })
            .collect();
        // Step 3.
        let growth = (0..n)
            .map(|j| {
                let way = values[after(j)] - values[j];
                let square = way.dot(way);
                assert!(
                    compare_exact(square, 0.0, "a square, 0 only for two points at the same place")
                        == Ordering::Greater,
                    "two points in a row of a spline differ"
                );
                way * (rule.power() * (nodes[j + 1] - nodes[j]) / square)
            })
            .collect();
        InterpolationChange {
            nodes: nodes.to_vec(),
            closed,
            seconds,
            by_point,
            by_width,
            growth,
        }
    }

    /// How many points the spline follows from: its values and the handles of its ends.
    pub fn count(&self) -> usize {
        self.by_point.len()
    }

    /// The changes of the point at the parameter `t` with every value, in their order, then with the handle at the start
    /// and the one at the end, those there are. At a node, where the rate of the change jumps along the curve, that of
    /// the interval it starts.
    ///
    /// # Preconditions
    /// `t` lies in the range of the nodes.
    ///
    /// # Cost
    /// O(n) for n nodes, one allocation.
    pub fn at(&self, t: f64) -> Vec<PointChange> {
        let n = self.nodes.len() - 1;
        let l = self.nodes[1..n].partition_point(|&node| {
            compare_exact(
                node,
                t,
                "a node against a parameter of its curve; a tie lies in the interval it starts",
            ) != Ordering::Greater
        });
        let (a, b) = (l, if self.closed { (l + 1) % n } else { l + 1 });
        let h = self.nodes[l + 1] - self.nodes[l];
        let v = (t - self.nodes[l]) / h;
        let w = 1.0 - v;
        // How the point and its rate go with the second derivatives at both nodes of the interval.
        let (f0, f1) = ((w * w * w - w) * h * h / 6.0, (v * v * v - v) * h * h / 6.0);
        let (g0, g1) = ((1.0 - 3.0 * w * w) * h / 6.0, (3.0 * v * v - 1.0) * h / 6.0);
        let count = self.seconds.len();
        let mut changes: Vec<PointChange> = self
            .by_point
            .iter()
            .enumerate()
            .map(|(k, second)| {
                let at_node = |i: usize| if i == k { 1.0 } else { 0.0 };
                let place = w * at_node(a) + v * at_node(b) + f0 * second[a] + f1 * second[b];
                let rate = (at_node(b) - at_node(a)) / h + g0 * second[a] + g1 * second[b];
                PointChange {
                    place: Mat3::IDENTITY * place,
                    rate: Mat3::IDENTITY * rate,
                }
            })
            .collect();
        // The change with each width, and with all of them growing alike, which the division by their sum takes away.
        let by_width = |j: usize| {
            let second = &self.by_width[j];
            let mut place = second[a] * f0 + second[b] * f1;
            let mut rate = second[a] * g0 + second[b] * g1;
            if j == l {
                place = place + (self.seconds[a] * f0 + self.seconds[b] * f1) * (2.0 / h);
                rate = rate + (self.seconds[a] * g0 + self.seconds[b] * g1) * (2.0 / h);
            }
            (place, rate)
        };
        let width = |j: usize| self.nodes[j + 1] - self.nodes[j];
        let alike = (0..n).fold((Vec3::ZERO, Vec3::ZERO), |(place, rate), j| {
            let (p, r) = by_width(j);
            (place + p * width(j), rate + r * width(j))
        });
        let range = self.nodes[n] - self.nodes[0];
        for j in 0..n {
            let (place, rate) = by_width(j);
            let grown = |by: Vec3, all: Vec3| Mat3::outer_product(by - all * (1.0 / range), self.growth[j]);
            let (place, rate) = (grown(place, alike.0), grown(rate, alike.1));
            let end = if self.closed { (j + 1) % count } else { j + 1 };
            changes[end].place = changes[end].place + place;
            changes[end].rate = changes[end].rate + rate;
            changes[j].place = changes[j].place - place;
            changes[j].rate = changes[j].rate - rate;
        }
        changes
    }
}

/// The directions of the coordinates, in which as many points are taken through one solve.
const AXES: [Vec3; 3] = [Vec3::X, Vec3::Y, Vec3::Z];

/// What the second derivatives of a spline are linear in.
#[derive(Clone, Copy)]
enum Source {
    /// The value at a node.
    Value(usize),
    /// The handle of an end, 0 the start and 1 the end.
    Handle(usize),
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::eval::CurveEval;
    use crate::interpolation::{centripetal_nodes, moved_nodes};
    use crate::nurbs::NurbsCurve;

    /// What a handle does to the derivative at its end in these tests.
    const REACH: f64 = 3.0;

    /// The step of the central differences: their error is of its square times the third derivatives.
    const H: f64 = 1e-5;

    /// A spline by its points and, where it has some, its handles behind them.
    struct Case {
        closed: bool,
        points: Vec<Vec3>,
        handles: [Option<Vec3>; 2],
        /// The nodes of its own, with the points they belong to.
        own: Option<(Vec<f64>, Vec<Vec3>)>,
    }

    impl Case {
        fn chain(&self) -> Vec<Vec3> {
            let mut chain = self.points.clone();
            if self.closed {
                chain.push(self.points[0]);
            }
            chain
        }

        fn nodes(&self) -> Vec<f64> {
            match &self.own {
                Some((nodes, laid)) => moved_nodes(nodes, laid, &self.chain()),
                None => centripetal_nodes(&self.chain()),
            }
        }

        fn ends(&self) -> CubicEnds<Vec3> {
            if self.closed {
                return CubicEnds::Closed;
            }
            let (first, last) = (self.points[0], self.points[self.points.len() - 1]);
            CubicEnds::Open([
                self.handles[0].map(|h| (h - first) * REACH),
                self.handles[1].map(|h| (last - h) * REACH),
            ])
        }

        /// The point and the derivative by the parameter at the fraction `v` of the interval `l`, the parameter counted
        /// at the width `h` whatever the width is.
        fn at(&self, l: usize, v: f64, h: f64) -> (Vec3, Vec3) {
            let nodes = self.nodes();
            let curve = NurbsCurve::interpolating(&nodes, &self.points, self.ends()).expect("regular");
            let width = nodes[l + 1] - nodes[l];
            let t = nodes[l] + v * width;
            (curve.eval(t), curve.derivative(t) * (width / h))
        }

        /// The same with its point `k`, the handles behind the others, moved by `by`.
        fn moved(&self, k: usize, by: Vec3) -> Case {
            let (mut points, mut handles) = (self.points.clone(), self.handles);
            match points.get_mut(k) {
                Some(p) => *p = *p + by,
                None => {
                    let handle = handles.iter_mut().flatten().nth(k - self.points.len());
                    let handle = handle.expect("a handle");
                    *handle = *handle + by;
                }
            }
            Case {
                closed: self.closed,
                points,
                handles,
                own: self.own.clone(),
            }
        }
    }

    fn cases() -> Vec<Case> {
        let points = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(3.0, 4.0, 1.0),
            Vec3::new(8.0, 3.0, -2.0),
            Vec3::new(9.0, -2.0, 1.5),
            Vec3::new(14.0, 1.0, 0.0),
        ];
        let handles = [Some(Vec3::new(-0.5, 1.5, 0.5)), Some(Vec3::new(13.0, 3.0, 0.5))];
        let own = (vec![0.0, 0.3, 0.45, 0.8, 1.0], points.clone());
        let case = |closed, count: usize, handles, own| Case {
            closed,
            points: points[..count].to_vec(),
            handles,
            own,
        };
        vec![
            case(false, 5, [None, None], None),
            case(false, 5, handles, None),
            case(false, 5, [None, handles[1]], None),
            case(false, 2, [handles[0], None], None),
            case(false, 2, [None, None], None),
            case(true, 5, [None, None], None),
            case(true, 3, [None, None], None),
            case(false, 5, handles, Some(own)),
        ]
    }

    #[test]
    fn the_changes_are_those_of_central_differences() {
        for (number, case) in cases().iter().enumerate() {
            let rule = match case.own {
                Some(_) => NodeRule::Along,
                None => NodeRule::Centripetal,
            };
            let nodes = case.nodes();
            let change = InterpolationChange::new(&nodes, &case.points, case.ends(), rule, REACH);
            assert_eq!(
                change.count(),
                case.points.len() + case.handles.iter().flatten().count()
            );
            for l in 0..nodes.len() - 1 {
                let h = nodes[l + 1] - nodes[l];
                for v in [0.0, 0.2, 0.7] {
                    let changes = change.at(nodes[l] + v * h);
                    for (k, by_k) in changes.iter().enumerate() {
                        for (axis, e) in AXES.into_iter().enumerate() {
                            let (more, less) = (case.moved(k, e * H).at(l, v, h), case.moved(k, e * -H).at(l, v, h));
                            let place = (more.0 - less.0) * (0.5 / H);
                            let rate = (more.1 - less.1) * (0.5 / H);
                            assert!(
                                by_k.place.column(axis).coincides(place, 1e-7)
                                    && by_k.rate.column(axis).coincides(rate, 1e-6),
                                "case {number}, interval {l} at {v}, point {k} along {axis}: {:?} against {place:?}, \
                                 {:?} against {rate:?}",
                                by_k.place.column(axis),
                                by_k.rate.column(axis),
                            );
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn a_spline_moved_as_a_whole_moves_as_a_whole() {
        for case in cases() {
            let nodes = case.nodes();
            let change = InterpolationChange::new(&nodes, &case.points, case.ends(), NodeRule::Centripetal, REACH);
            for t in [0.0, 0.31, 0.5, 1.0] {
                let zero = Mat3 { values: [0.0; 9] };
                let sum = change
                    .at(t)
                    .iter()
                    .fold((zero, zero), |(place, rate), c| (place + c.place, rate + c.rate));
                for (axis, e) in AXES.into_iter().enumerate() {
                    assert!(sum.0.column(axis).coincides(e, 1e-12) && sum.1.column(axis).length() < 1e-11);
                }
            }
        }
    }
}
