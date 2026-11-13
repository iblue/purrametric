//! The check of the data of intersection curves against their surfaces (test case N2 of the intersection of surfaces):
//! for every branch of a test of an intersection and every edge of a part test whose curve is the data of a traced
//! branch (quintic pieces joined C2, [`pm_geometry::Nurbs::c2_quintic_layout`]), each knot interval is proven on the
//! surface of each side ([`PieceOnSurface::of_span`], [`PieceOnSurface::deviation_on`]) and measured at
//! [`CERTIFY_PLACES`] places, |S(a(t)) − C(t)| with C the curve and a its curve in the parameter plane of the
//! surface S.
//!
//! What must hold in every test: measured ≤ proven, up to the rounding of the measurement ([`MEASUREMENT_ULPS`]); a
//! violation is a bug of the proof. What is reported until the proof decides the refinement: proven ≤ the tolerance of
//! the edge (of the branch: the deviation it reports), measured ≤ the tolerance of the edge (the largest measured
//! deviation of every interval of data whose piece moves and lies in the domain, proven or not, and its share of the
//! tolerance), the intervals without a proof
//! with the reason, and the sides of a data curve whose curve in the parameter plane is no data on its knots, where
//! only the other surface is proven.
//! The check judges no snapshot, like the measurement of the calls ([`crate::IntersectionCall`]): it is a command of
//! its own.
//!
//! The pieces in a zone of touch are checked like every other: the bound of a piece must hold wherever it lies, also
//! where its deviation is not yet held to the tolerance.
//!
//! Decision: the knot intervals of the data, not the pieces of the tracing. The check takes what an edge holds, whoever
//! built it, through the one conversion of an interval into a piece; the pieces of tracing are those intervals.
//! Rejected: asking the tracing for its pieces, which only an intersection traced in the same run has.

use std::cmp::Ordering;
use std::collections::BTreeMap;

use pm_features::State;
use pm_geometry::{
    Curve, KnotVector, MEASUREMENT_SIZE_FLOOR, NoProof, NotC2Quintics, NotSpanData, NurbsCurve, NurbsCurve2, PCurve,
    PieceOnSurface, ProofWay, Surface, SurfaceEval, periods_meeting,
};
use pm_numerics::{Comparison, Range, compare_exact, compare_with_tolerance, larger_exact, max_abs};
use pm_topology::{EdgeRef, LaneRef, World};

/// The places at which each knot interval is measured, its ends included: as many as the check of an edge takes per
/// piece (test case N2), enough to see a deviation of the shape of the error of a quintic, s³ (1 − s)³, near its
/// largest value.
pub const CERTIFY_PLACES: usize = 64;

/// The rounding allowed to a measured deviation above its proof, in units of the spacing of the numbers at the size of
/// the measured point ([`MEASUREMENT_SIZE_FLOOR`]). A choice with a margin, not a derived bound: the tests of the proof
/// per type in `pm-geometry` allow their own measurement of a piece 64 such units (a slack chosen there for the
/// evaluation of a quintic and of the surface, the difference and its length), and the measurement here doubles it,
/// for its evaluation of the B-splines of the data by de Boor's scheme instead of the Bézier points the proof takes.
/// Measured over all tests: at most about 71. What it can hide at most: at the edge of the model space
/// ([`pm_numerics::MODEL_EXTENT`], 5·10⁵ mm) 128 · 2.2·10⁻¹⁶ · 5·10⁵ ≈ 1.4·10⁻⁸ mm, 0.14 % of the linear resolution.
pub const MEASUREMENT_ULPS: f64 = 128.0;

/// What the check says of one test, by precedence: a violation before everything else.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum CertificationVerdict {
    /// An interval is measured above its proof beyond the rounding: a bug of the proof.
    Failed,
    /// The intersection of the test fails: it has no data to prove.
    IntersectionFails,
    /// The test has no knot interval of data.
    NoData,
    /// The test has intervals, none of them proven.
    Unproven,
    /// At least one interval is proven, and every measurement keeps its proof.
    Certified,
}

/// The proof of the data of the curves of one test, summed over its knot intervals and surfaces.
///
/// Invariant: every interval of every side counted is counted once, in exactly one of `exact`, `remainder`, `point`,
/// `beyond_domain`, `no_bound`, `joint`; a side of a data curve that is no data on its knots is counted once in
/// `without_data` instead. Established by [`Certification::add_side`] and [`Certification::add_curve`].
#[derive(Clone, Debug, PartialEq)]
pub struct Certification {
    /// Intervals proven by the exact way (the surface a polynomial or rational patch over the piece).
    pub exact: usize,
    /// Intervals proven by the remainder of the cubic Hermite interpolation.
    pub remainder: usize,
    /// Intervals without a proof because the piece does not move on its surface: its points in the parameter plane
    /// are a point there ([`PieceOnSurface::moves_on`], the precondition of the proof).
    pub point: usize,
    /// Intervals without a proof because the box of the curve in the parameter plane leaves the domain.
    pub beyond_domain: usize,
    /// Intervals without a proof because the surface has no bounds of its higher derivatives there.
    pub no_bound: usize,
    /// Intervals without a proof because a third derivative of the surface may jump in their box.
    pub joint: usize,
    /// The sides of data curves (a lane of an edge, a side of a branch) whose curve in the parameter plane is no data
    /// on the knots of the curve, per reason: there only the other surface is proven.
    pub without_data: BTreeMap<String, usize>,
    /// Intersections of the test that fail, so that they have no data to prove.
    pub failed_intersections: usize,
    /// Proven intervals whose bound lies above the tolerance of their edge (reported, no failure yet).
    pub above_tolerance: usize,
    /// The largest bound of a proven interval over the tolerance of its edge; 0 without a proven interval.
    pub largest_share: f64,
    /// The largest excess of a measured deviation over its proven bound, in units of the spacing of the numbers at
    /// the size of the measured point; negative where every measurement lies below its bound by more than that. The
    /// margin the check has to its rounding ([`MEASUREMENT_ULPS`]); `-∞` without a proven interval.
    pub largest_excess: f64,
    /// The intervals whose measured deviation lies above their bound beyond the rounding: what, where, how much.
    pub violations: Vec<String>,
    /// The largest measured deviation of an interval of data, proven or not, in mm: of those whose piece moves on its
    /// surface and lies in its domain; 0 without such an interval.
    pub largest_measured: f64,
    /// The largest measured deviation of such an interval over the tolerance of its edge; 0 without one.
    pub largest_measured_share: f64,
}

impl Default for Certification {
    fn default() -> Certification {
        Certification {
            exact: 0,
            remainder: 0,
            point: 0,
            beyond_domain: 0,
            no_bound: 0,
            joint: 0,
            without_data: BTreeMap::new(),
            failed_intersections: 0,
            above_tolerance: 0,
            largest_share: 0.0,
            largest_excess: f64::NEG_INFINITY,
            violations: Vec::new(),
            largest_measured: 0.0,
            largest_measured_share: 0.0,
        }
    }
}

impl Certification {
    /// The certification of a test whose intersection fails: no data, the failure counted.
    pub fn of_failed_intersection() -> Certification {
        Certification {
            failed_intersections: 1,
            ..Certification::default()
        }
    }

    /// Proves and measures the side of a data curve `curve` whose curve in the parameter plane of `surface` is
    /// `pcurve` ([`Certification::add_curve`]); a curve in the parameter plane that is no NURBS is counted in
    /// [`Certification::without_data`].
    ///
    /// # Preconditions
    /// As for [`Certification::add_curve`].
    ///
    /// # Cost
    /// As for [`Certification::add_curve`].
    pub fn add_side(
        &mut self,
        what: &str,
        (curve, pcurve): (&NurbsCurve, &PCurve),
        surface: &Surface,
        range: (f64, f64),
        tolerance: f64,
    ) {
        let kind = match pcurve {
            PCurve::Nurbs2(pcurve) => return self.add_curve(what, (curve, pcurve), surface, range, tolerance),
            PCurve::Line2(_) => "a line",
            PCurve::Circle2(_) => "a circle",
            PCurve::Ellipse2(_) => "an ellipse",
            PCurve::Sinusoid2(_) => "a sinusoid",
        };
        self.count_without_data(format!("the curve in the parameter plane is {kind}"));
    }

    /// Proves and measures every knot interval of `curve` with its curve `pcurve` in the parameter plane of `surface`
    /// that meets `range` (the part of the data an edge or a branch uses), on a periodic curve in whichever period it
    /// does, against `tolerance`, and adds the result. Two curves that are no data on one knot vector
    /// ([`PieceOnSurface::of_span`]) are counted once in [`Certification::without_data`] with the reason.
    ///
    /// # Preconditions
    /// `pcurve` lies in the domain of `surface` over the knots of `curve`; range.0 ≤ range.1, both finite; `tolerance`
    /// is positive.
    ///
    /// # Cost
    /// Per interval the check that the piece moves ([`PieceOnSurface::moves_on`]), two evaluations of the surface for
    /// the proof and [`CERTIFY_PLACES`] evaluations of both curves and of the surface for the measurement.
    pub fn add_curve(
        &mut self,
        what: &str,
        (curve, pcurve): (&NurbsCurve, &NurbsCurve2),
        surface: &Surface,
        range: (f64, f64),
        tolerance: f64,
    ) {
        assert!(
            compare_exact(tolerance, 0.0, "a tolerance, positive by the precondition") == Ordering::Greater,
            "the tolerance of a data curve is positive, got {tolerance}"
        );
        for (span, a, b) in curve.knots().intervals() {
            if !meets(curve.knots(), (a, b), range) {
                continue;
            }
            let piece = match PieceOnSurface::of_span(curve, pcurve, span) {
                Ok(piece) => piece,
                // A reason of the curves, the same for every interval.
                Err(reason) => return self.count_without_data(without_data_reason(&reason).to_string()),
            };
            // The precondition of the proof: a piece that stays a point in the parameter plane has none.
            if !piece.moves_on(surface) {
                self.point += 1;
                continue;
            }
            let proof = piece.deviation_on(surface);
            // Measured wherever the surface has points under the piece: proven or not, but not beyond its domain.
            let (measured, size) = match proof {
                Err(NoProof::BeyondDomain) => (0.0, 0.0),
                Ok(_) | Err(NoProof::NoBound | NoProof::Joint) => measured(curve, pcurve, surface, (a, b)),
            };
            self.largest_measured = larger_exact(
                self.largest_measured,
                measured,
                "measured deviations, the largest of which is reported",
            );
            self.largest_measured_share = larger_exact(
                self.largest_measured_share,
                measured / tolerance,
                "measured shares, the largest of which is reported",
            );
            let proof = match proof {
                Ok(proof) => proof,
                Err(reason) => {
                    *self.unproven(reason) += 1;
                    continue;
                }
            };
            match proof.way {
                ProofWay::Exact => self.exact += 1,
                ProofWay::Remainder(_) => self.remainder += 1,
            }
            let bound = proof.bound.value();
            let (excess, violates) = judged(measured, bound, size);
            self.largest_excess = larger_exact(
                self.largest_excess,
                excess,
                "excesses, the largest of which is reported",
            );
            if violates {
                self.violations.push(format!(
                    "{what}, interval [{a}, {b}]: measured {measured:e} mm above the proven {bound:e} mm by \
                     {excess:.1} units in the last place at the size {size:e} mm"
                ));
            }
            let share = bound / tolerance;
            self.largest_share = larger_exact(self.largest_share, share, "shares, the largest of which is reported");
            if compare_exact(bound, tolerance, "a proven bound against the tolerance it is to keep")
                == Ordering::Greater
            {
                self.above_tolerance += 1;
            }
        }
    }

    /// The counter of the intervals without a proof for `reason`.
    fn unproven(&mut self, reason: NoProof) -> &mut usize {
        match reason {
            NoProof::BeyondDomain => &mut self.beyond_domain,
            NoProof::NoBound => &mut self.no_bound,
            NoProof::Joint => &mut self.joint,
        }
    }

    /// Counts a side of a data curve without data for `reason`.
    fn count_without_data(&mut self, reason: String) {
        *self.without_data.entry(reason).or_insert(0) += 1;
    }

    /// The certification of every edge of the bodies of `state` whose curve is data of a traced branch: per lane its
    /// curve on the surface of its face over the range of the lane, against the tolerance of the edge.
    ///
    /// # Cost
    /// [`Certification::add_side`] per lane of such an edge.
    pub fn of_state(state: &State) -> Certification {
        let world = state.world();
        let mut out = Certification::default();
        for &b in state.bodies() {
            out.add_world_edges(world, b);
        }
        out
    }

    /// [`Certification::of_state`] for the body `b` of `world`.
    fn add_world_edges(&mut self, world: &World, b: pm_topology::BodyId) {
        for edge in world.body(b).edges() {
            for lane in edge.lanes() {
                self.add_lane(edge, lane);
            }
        }
    }

    /// The lane `lane` of `edge`, if the curve of the edge is data of a traced branch: its curve on the surface of its
    /// face over the range of the lane, against the tolerance of the edge. A lane that runs against its edge has its
    /// range descending; the intervals it meets are the same.
    ///
    /// # Cost
    /// [`Certification::add_side`] where the curve is data; the check of its layout otherwise.
    fn add_lane(&mut self, edge: EdgeRef<'_>, lane: LaneRef<'_>) {
        let Curve::Nurbs(curve) = edge.curve() else {
            return;
        };
        if curve.c2_quintic_layout().is_err() {
            return;
        }
        let (t0, t1) = lane.range();
        let range = match compare_exact(t0, t1, "the ends of the range of a lane") {
            Ordering::Greater => (t1, t0),
            Ordering::Less | Ordering::Equal => (t0, t1),
        };
        let what = format!("edge {:?} on face {:?}", edge.id(), lane.face().id());
        self.add_side(
            &what,
            (curve, lane.pcurve()),
            lane.face().surface(),
            range,
            edge.tolerance(),
        );
    }

    /// The intervals counted, proven or not.
    pub fn intervals(&self) -> usize {
        self.proven() + self.point + self.beyond_domain + self.no_bound + self.joint
    }

    /// The intervals proven.
    pub fn proven(&self) -> usize {
        self.exact + self.remainder
    }

    /// The sides of data curves without data, over all reasons.
    pub fn sides_without_data(&self) -> usize {
        self.without_data.values().sum()
    }

    /// What the check says of the test this certifies ([`CertificationVerdict`]).
    pub fn verdict(&self) -> CertificationVerdict {
        if !self.violations.is_empty() {
            CertificationVerdict::Failed
        } else if self.failed_intersections > 0 {
            CertificationVerdict::IntersectionFails
        } else if self.intervals() == 0 {
            CertificationVerdict::NoData
        } else if self.proven() == 0 {
            CertificationVerdict::Unproven
        } else {
            CertificationVerdict::Certified
        }
    }

    /// Adds `other` to this.
    pub fn merge(&mut self, other: Certification) {
        self.exact += other.exact;
        self.remainder += other.remainder;
        self.point += other.point;
        self.beyond_domain += other.beyond_domain;
        self.no_bound += other.no_bound;
        self.joint += other.joint;
        for (reason, count) in other.without_data {
            *self.without_data.entry(reason).or_insert(0) += count;
        }
        self.failed_intersections += other.failed_intersections;
        self.above_tolerance += other.above_tolerance;
        self.largest_share = larger_exact(
            self.largest_share,
            other.largest_share,
            "shares, the largest is reported",
        );
        self.largest_excess = larger_exact(
            self.largest_excess,
            other.largest_excess,
            "excesses, the largest counts",
        );
        self.violations.extend(other.violations);
        self.largest_measured = larger_exact(
            self.largest_measured,
            other.largest_measured,
            "measured deviations, the largest counts",
        );
        self.largest_measured_share = larger_exact(
            self.largest_measured_share,
            other.largest_measured_share,
            "measured shares, the largest counts",
        );
    }

    /// One line for the developer: the counts, the share and the number of violations, and the sides without data
    /// by reason where there are any; at its end, so that the parts before keep their form, the intervals that are a
    /// point in the parameter plane and the largest measured deviation with its share of the tolerance.
    pub fn text(&self) -> String {
        let mut out = format!(
            "{} intervals: {} exact, {} remainder; without proof {} beyond the domain, {} without bounds, {} across a \
             joint; {} above the tolerance (largest share {:.3e}); largest excess of a measurement {:.1} ulp; {} \
             measured above the proof",
            self.intervals(),
            self.exact,
            self.remainder,
            self.beyond_domain,
            self.no_bound,
            self.joint,
            self.above_tolerance,
            self.largest_share,
            self.largest_excess,
            self.violations.len()
        );
        if !self.without_data.is_empty() {
            let reasons: Vec<String> = self.without_data.iter().map(|(r, n)| format!("{n} {r}")).collect();
            out.push_str(&format!(
                "; {} sides without data ({})",
                self.sides_without_data(),
                reasons.join(", ")
            ));
        }
        if self.failed_intersections > 0 {
            out.push_str(&format!("; {} intersections fail", self.failed_intersections));
        }
        out.push_str(&format!(
            "; without proof {} a point in the parameter plane; largest measured deviation {:.3e} mm ({:.3e} of the \
             tolerance)",
            self.point, self.largest_measured, self.largest_measured_share
        ));
        out
    }
}

/// The reason why two curves are no data on one knot vector, without its data (the degree, the runs of knots), so
/// that the sides without data sum up per kind of reason.
fn without_data_reason(reason: &NotSpanData) -> &'static str {
    match reason {
        NotSpanData::Curve(NotC2Quintics::Degree(_)) => "the curve has another degree",
        NotSpanData::Curve(NotC2Quintics::Rational) => "the curve is rational",
        NotSpanData::Curve(NotC2Quintics::Multiplicities(_)) => "the curve has knots of other multiplicities",
        NotSpanData::PCurve(NotC2Quintics::Degree(_)) => "the curve in the parameter plane has another degree",
        NotSpanData::PCurve(NotC2Quintics::Rational) => "the curve in the parameter plane is rational",
        NotSpanData::PCurve(NotC2Quintics::Multiplicities(_)) => {
            "the curve in the parameter plane has knots of other multiplicities"
        }
        NotSpanData::OtherKnots => "the curve in the parameter plane has other knots",
    }
}

/// True if the knot interval [a, b] of `knots` meets `range` in more than a point, on a periodic knot vector in any
/// period: an interval that only touches the range at an end adds nothing of it.
fn meets(knots: &KnotVector, (a, b): (f64, f64), range: (f64, f64)) -> bool {
    let target = Range::new(range.0, range.1);
    let period = knots.period();
    periods_meeting(Range::new(a, b), target, period).any(|k| {
        let shift = period.map_or(0.0, |p| k as f64 * p);
        // Parameters of one curve, shifted by whole periods.
        compare_exact(
            b + shift,
            range.0,
            "an end of a knot interval against the range of its own curve",
        ) == Ordering::Greater
            && compare_exact(
                a + shift,
                range.1,
                "an end of a knot interval against the range of its own curve",
            ) == Ordering::Less
    })
}

/// The measured deviation `measured` against the proven bound `bound` at a point of the size `size`: the excess of
/// the measurement over the bound in units of the spacing of the numbers there ([`MEASUREMENT_SIZE_FLOOR`]), and
/// whether it lies above the bound beyond the rounding of the measurement ([`MEASUREMENT_ULPS`]): a violation.
fn judged(measured: f64, bound: f64, size: f64) -> (f64, bool) {
    let spacing = f64::EPSILON
        * larger_exact(
            size,
            MEASUREMENT_SIZE_FLOOR,
            "a size and the floor of the sizes that scale the rounding",
        );
    // The measurement against the proof, both of the same data: within the rounding of the measurement the proof
    // holds.
    let violates = match compare_with_tolerance(measured, bound, MEASUREMENT_ULPS * spacing) {
        Comparison::Greater => true,
        Comparison::Less | Comparison::Within => false,
    };
    ((measured - bound) / spacing, violates)
}

/// The largest deviation |S(a(t)) − C(t)| over [a, b] at [`CERTIFY_PLACES`] places, its ends included, and the largest
/// magnitude of a coordinate of a measured point there.
fn measured(curve: &NurbsCurve, pcurve: &NurbsCurve2, surface: &Surface, (a, b): (f64, f64)) -> (f64, f64) {
    let (mut gap, mut size) = (0.0, 0.0);
    for k in 0..CERTIFY_PLACES {
        let t = a + (b - a) * (k as f64 / (CERTIFY_PLACES - 1) as f64);
        let (c, uv) = (curve.eval(t), pcurve.eval(t));
        let p = surface.eval(uv.x, uv.y);
        gap = larger_exact(gap, p.dist(c), "deviations, the largest of which is measured");
        size = larger_exact(
            size,
            max_abs(&[p.x, p.y, p.z]),
            "sizes, the largest of which scales the rounding",
        );
    }
    (gap, size)
}

#[cfg(test)]
#[path = "certify_tests.rs"]
mod tests;
