//! The parameter lines along which a surface is not regular or not smooth, as the surface names them from its
//! definition ([`crate::SurfaceEval::singularities`]): its poles and apexes, the seams of its periods, and the lines
//! across which one of its derivatives may jump. Whoever needs them (the search of an intersection, which makes the
//! lines of a jump rims of its nodes and treats a pole by a local procedure; the topology, which asks whether a point
//! lies on a pole) asks the surface instead of looking for them by evaluating it.
//!
//! A line is a parameter line of the surface: along `axis`, at the value `at` of the other parameter, as
//! [`crate::SurfaceEval::parameter_line`] names it. It meets a region where `at` lies in the range of the region across
//! it; it runs over every value along it.

use std::cmp::Ordering;

use pm_numerics::{Box2, Comparison, compare_exact, compare_parameters, parameter_resolution_at};

use crate::approximation::TAYLOR_DEGREE;
use crate::domain::ParameterAxis;
use crate::periodic::periods_up_to;

/// The order of the derivatives that may jump at a join of two pieces of a composite type whose pieces join C2: a
/// piece of a fit (the cubic splines of the fit of a blend surface), a node of the quintic pieces of an intersection
/// curve (Hermite in position, first and second derivative), a knot of the weights of a loft, the extension of a NURBS
/// at the end of its knots and at the end of its transition. The fourth bounds of those types are ∞ across such a join
/// ([`crate::HigherDerivativeBounds`]). Follows from the continuity of the constructions.
pub const C2_JOINT_ORDER: usize = 3;

/// The order of the derivatives that may jump where a guide of a guided loft passes a join of the pieces of its chain:
/// the chain joins C1 (tangentially), so its curvature may jump ([`crate::LoftGuide::joints`]), and with it the second
/// derivatives of the surface. Follows from the continuity of a chain.
pub const C1_JOINT_ORDER: usize = 2;

/// What a singular parameter line of a surface is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum SingularityKind {
    /// The line contracts to one point: a pole (of a sphere, of a spindle torus, a side of a NURBS patch that is one
    /// point, the end of a blend surface whose ball runs out) or an apex (of a cone). The derivative along the line
    /// vanishes there, and with it S_u × S_v, so the surface has no normal from its first derivatives.
    Pole,
    /// The seam of a periodic direction, where the representative period of the parameter begins: the surface is as
    /// smooth across it as anywhere, and a curve in the parameter plane runs on across it.
    Seam,
    /// Across the line the derivatives of this order (at least 1) and higher may jump: a knot of a NURBS, the join of
    /// two pieces of a fit, a node of a loft, the join of the pieces of a guide or a spine. Every lower derivative is
    /// continuous across it.
    Joint(usize),
}

/// A parameter line of a surface along which something is to be heeded ([`SingularityKind`]).
///
/// Invariant: `at` is finite; the order of a joint is at least 1. Established by the surfaces that name it.
///
/// # Cost
/// 32 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Singularity {
    /// The direction the line runs along: U for the u line at v = `at`, V for the v line at u = `at`.
    pub axis: ParameterAxis,
    /// The value of the other parameter on the line.
    pub at: f64,
    /// What the line is.
    pub kind: SingularityKind,
}

impl Singularity {
    /// The line along `axis` at `at` of the kind `kind`.
    ///
    /// # Preconditions
    /// `at` is finite; a joint has an order of at least 1.
    pub fn new(axis: ParameterAxis, at: f64, kind: SingularityKind) -> Singularity {
        assert!(at.is_finite(), "a singular line lies at a finite parameter, got {at}");
        assert!(
            !matches!(kind, SingularityKind::Joint(0)),
            "a joint lets a derivative of order 1 or higher jump"
        );
        Singularity { axis, at, kind }
    }

    /// The index in (u, v) of the parameter that is constant on the line: 1 for a u line (v = `at`), 0 for a v line.
    pub fn across(&self) -> usize {
        self.axis.other().index()
    }

    /// True if the line lies strictly inside `region` across it, farther than the parameter resolution from both of its
    /// sides: a line that a node of a search over `region` would cross, not one along its rim.
    ///
    /// # Cost
    /// O(1).
    pub fn is_inside(&self, region: Box2) -> bool {
        let k = self.across();
        compare_parameters(self.at, region.min.component(k)) == Comparison::Greater
            && compare_parameters(self.at, region.max.component(k)) == Comparison::Less
    }

    /// True for a joint across which a derivative up to the third may jump: the cubic Taylor patch of a region across
    /// it has no certificate, and the approximation there is of degree 2 or none ([`crate::Surface::approximate`]). A
    /// region within the pieces on either side has its patch of degree 3, or the exact piece of a NURBS. A joint of a
    /// higher order, a pole and a seam do not limit a patch this way.
    pub fn limits_patches(&self) -> bool {
        matches!(self.kind, SingularityKind::Joint(k) if k <= TAYLOR_DEGREE)
    }

    /// The values of the parameter across the line below and above it, at which the derivatives of either of its sides
    /// are those of the surface: beyond the parameter resolution within which a place lies on the line, and far below
    /// every length over which a derivative changes.
    pub fn sides(&self) -> [f64; 2] {
        let step = SIDE_STEP * parameter_resolution_at(self.at);
        [self.at - step, self.at + step]
    }

    /// The order of the derivatives that may jump across the line; none for a pole or a seam.
    pub fn joint_order(&self) -> Option<usize> {
        match self.kind {
            SingularityKind::Joint(k) => Some(k),
            SingularityKind::Pole | SingularityKind::Seam => None,
        }
    }
}

/// How far beside a line the derivatives of its sides are taken, in parameter resolutions: two, beyond the one within
/// which a place lies on the line.
const SIDE_STEP: f64 = 2.0;

/// The lines of one direction with their values in [lo, hi] (closed, exact), appended to `out`: per value in
/// `values` the line along `axis` at it with its kind. For the types that name their lines from a list of values.
pub(crate) fn lines_in(
    out: &mut Vec<Singularity>,
    axis: ParameterAxis,
    (lo, hi): (f64, f64),
    values: impl IntoIterator<Item = (f64, SingularityKind)>,
) {
    let inside = |x: f64| {
        compare_exact(lo, x, "a line of the definition against the ends of a region as given") != Ordering::Greater
            && compare_exact(x, hi, "a line of the definition against the ends of a region as given")
                != Ordering::Greater
    };
    out.extend(
        values
            .into_iter()
            .filter(|&(x, _)| x.is_finite() && inside(x))
            .map(|(x, kind)| Singularity::new(axis, x, kind)),
    );
}

/// The poles of `poles` ([`crate::SurfaceEval::poles`]) whose values lie in `region` across them, appended to `out`.
pub(crate) fn poles_in(out: &mut Vec<Singularity>, poles: &[Singularity], region: Box2) {
    for pole in poles {
        lines_in(out, pole.axis, across(region, pole.axis), [(pole.at, pole.kind)]);
    }
}

/// The seams of a periodic direction in [lo, hi], appended to `out`: the lines along `axis` at `start + k · period`
/// for every whole k with the value in the range.
///
/// # Preconditions
/// `period` > 0; `lo` and `hi` are finite.
///
/// # Cost
/// O(periods in the range).
pub(crate) fn seams_in(out: &mut Vec<Singularity>, axis: ParameterAxis, (lo, hi): (f64, f64), start: f64, period: f64) {
    assert!(
        lo.is_finite() && hi.is_finite(),
        "the seams of a periodic direction over a finite range, got [{lo}, {hi}]"
    );
    let mut k = periods_up_to(start, lo, period);
    loop {
        let at = start + k * period;
        if compare_exact(at, hi, "a seam against the end of a region as given") == Ordering::Greater {
            break;
        }
        if compare_exact(lo, at, "a seam against the start of a region as given") != Ordering::Greater {
            out.push(Singularity::new(axis, at, SingularityKind::Seam));
        }
        k += 1.0;
    }
}

/// The lines in their canonical order: by the direction they run along (u lines first), then by their value, then by
/// their kind (poles, seams, joints by ascending order); a line named twice once, with the lowest order of its joints
/// where one is a joint of several (the jump of the lower order dominates). The order of the result of every surface,
/// so that it does not depend on how the type collects its lines.
///
/// # Cost
/// O(n log n), in place.
pub(crate) fn canonical(mut lines: Vec<Singularity>) -> Vec<Singularity> {
    let rank = |k: SingularityKind| match k {
        SingularityKind::Pole => (0, 0),
        SingularityKind::Seam => (1, 0),
        SingularityKind::Joint(order) => (2, order),
    };
    lines.sort_by(|a, b| {
        a.axis
            .index()
            .cmp(&b.axis.index())
            .then_with(|| compare_exact(a.at, b.at, "values of lines of the definition, sorted exactly"))
            .then_with(|| rank(a.kind).cmp(&rank(b.kind)))
    });
    lines.dedup_by(|later, earlier| {
        let same_line = later.axis == earlier.axis
            && compare_exact(
                later.at,
                earlier.at,
                "values of lines of the definition, the same line exactly",
            ) == Ordering::Equal;
        // Sorted by kind: a later joint of the same line has a higher order and adds nothing.
        same_line
            && (later.kind == earlier.kind
                || matches!(
                    (earlier.kind, later.kind),
                    (SingularityKind::Joint(_), SingularityKind::Joint(_))
                ))
    });
    lines
}

/// The range of a region across lines along `axis`: (min, max) of the other parameter.
pub(crate) fn across(region: Box2, axis: ParameterAxis) -> (f64, f64) {
    let k = axis.other().index();
    (region.min.component(k), region.max.component(k))
}

/// The lines along `axis` of the boundaries of spans strictly between the ends of `spans` (as
/// [`crate::SurfaceEval::spans`] or [`crate::CurveEval::spans`] give them, with the ends of the range), each a joint of
/// the order `order`, appended to `out`. For the composite types whose spans are the pieces of their parts.
pub(crate) fn joints_of_spans(out: &mut Vec<Singularity>, axis: ParameterAxis, spans: &[f64], order: usize) {
    if spans.len() > 2 {
        out.extend(
            spans[1..spans.len() - 1]
                .iter()
                .map(|&at| Singularity::new(axis, at, SingularityKind::Joint(order))),
        );
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use pm_numerics::Vec2;

    use super::*;

    #[test]
    fn the_seams_of_a_range_are_the_multiples_of_the_period_from_its_start() {
        let mut out = Vec::new();
        seams_in(&mut out, ParameterAxis::V, (-1.0, 2.0 * TAU), 0.0, TAU);
        let at: Vec<f64> = out.iter().map(|s| s.at).collect();
        assert_eq!(at, vec![0.0, TAU, 2.0 * TAU]);
        assert!(
            out.iter()
                .all(|s| s.kind == SingularityKind::Seam && s.axis == ParameterAxis::V)
        );
        let mut none = Vec::new();
        seams_in(&mut none, ParameterAxis::U, (0.5, 1.0), 0.0, TAU);
        assert!(none.is_empty());
    }

    #[test]
    fn canonical_lines_are_sorted_and_named_once_with_their_lowest_order() {
        let lines = vec![
            Singularity::new(ParameterAxis::V, 1.0, SingularityKind::Joint(3)),
            Singularity::new(ParameterAxis::U, 2.0, SingularityKind::Pole),
            Singularity::new(ParameterAxis::V, 1.0, SingularityKind::Joint(2)),
            Singularity::new(ParameterAxis::V, 0.0, SingularityKind::Seam),
            Singularity::new(ParameterAxis::V, 0.0, SingularityKind::Joint(3)),
        ];
        let c = canonical(lines);
        assert_eq!(
            c,
            vec![
                Singularity::new(ParameterAxis::U, 2.0, SingularityKind::Pole),
                Singularity::new(ParameterAxis::V, 0.0, SingularityKind::Seam),
                Singularity::new(ParameterAxis::V, 0.0, SingularityKind::Joint(3)),
                Singularity::new(ParameterAxis::V, 1.0, SingularityKind::Joint(2)),
            ]
        );
    }

    #[test]
    fn a_line_is_inside_a_region_only_beyond_the_resolution_of_its_sides() {
        let region = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 2.0));
        assert!(Singularity::new(ParameterAxis::U, 1.0, SingularityKind::Seam).is_inside(region));
        assert!(!Singularity::new(ParameterAxis::U, 2.0, SingularityKind::Seam).is_inside(region));
        assert!(!Singularity::new(ParameterAxis::V, 1e-15, SingularityKind::Seam).is_inside(region));
        assert!(Singularity::new(ParameterAxis::V, 0.5, SingularityKind::Joint(3)).is_inside(region));
    }

    #[test]
    #[should_panic(expected = "a joint lets a derivative of order 1 or higher jump")]
    fn a_joint_of_order_zero_is_a_bug() {
        Singularity::new(ParameterAxis::U, 0.0, SingularityKind::Joint(0));
    }
}
