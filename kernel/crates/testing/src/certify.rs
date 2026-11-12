//! The check of the data of intersection curves against their surfaces (test case N2 of the intersection of surfaces):
//! for every branch of a test of an intersection and every edge of a part test whose curve and lanes are the data of a
//! traced branch, each knot interval is proven on each surface ([`PieceOnSurface::of_span`],
//! [`PieceOnSurface::deviation_on`]) and measured at [`CERTIFY_PLACES`] places, |S(a(t)) − C(t)| with C the curve and
//! a its curve in the parameter plane of the surface S.
//!
//! What must hold in every test: measured ≤ proven, up to the rounding of the measurement ([`MEASUREMENT_ULPS`]); a
//! violation is a bug of the proof. What is reported until the proof decides the refinement: proven ≤ the tolerance of
//! the edge (of the branch: the deviation it reports), and the intervals without a proof with the reason. The check
//! judges no snapshot, like the measurement of the calls ([`crate::IntersectionCall`]): it is a command of its own.
//!
//! Decision: the knot intervals of the data, not the pieces of the tracing. The check takes what an edge holds, whoever
//! built it, through the one conversion of an interval into a piece; the pieces of tracing are those intervals.
//! Rejected: asking the tracing for its pieces, which only an intersection traced in the same run has.

use pm_features::State;
use pm_geometry::{Curve, NoProof, NurbsCurve, NurbsCurve2, PCurve, PieceOnSurface, ProofWay, Surface, SurfaceEval};
use pm_numerics::{Comparison, LINEAR_RESOLUTION, compare_exact, compare_with_tolerance, larger_exact, max_abs};
use pm_topology::World;
use std::cmp::Ordering;

/// The places at which each knot interval is measured, its ends included: as many as the check of an edge takes per
/// piece (test case N2), enough to see a deviation of the shape of the error of a quintic, s³ (1 − s)³, near its
/// largest value.
pub const CERTIFY_PLACES: usize = 64;

/// The rounding of a measured deviation against its proof, in units of the spacing of the numbers at the size of the
/// measured point: twice the margin with which the proof per type in `pm-geometry` measures its own pieces (64, the
/// evaluation of a quintic and of the surface, the difference and its length), once for the measurement here, which
/// evaluates the B-splines of the data by de Boor's scheme instead of the Bézier points, and once for the extraction
/// of the Bézier points that the proof takes instead of the control points, a scheme of the same depth. Measured over
/// all tests on `main` 5d41828d: at most 70.5 (see [`Certification::largest_excess`]).
pub const MEASUREMENT_ULPS: f64 = 128.0;

/// The proof of the data of the curves of one test, summed over its knot intervals and surfaces.
///
/// Invariant: every interval of every curve counted is counted once per surface, in exactly one of `exact`,
/// `remainder`, `beyond_domain`, `no_bound`, `joint`. Established by [`Certification::add_curve`].
#[derive(Clone, Debug, PartialEq)]
pub struct Certification {
    /// Intervals proven by the exact way (the surface a polynomial or rational patch over the piece).
    pub exact: usize,
    /// Intervals proven by the remainder of the cubic Hermite interpolation.
    pub remainder: usize,
    /// Intervals without a proof because the box of the curve in the parameter plane leaves the domain.
    pub beyond_domain: usize,
    /// Intervals without a proof because the surface has no bounds of its higher derivatives there.
    pub no_bound: usize,
    /// Intervals without a proof because a third derivative of the surface may jump in their box.
    pub joint: usize,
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
}

impl Default for Certification {
    fn default() -> Certification {
        Certification {
            exact: 0,
            remainder: 0,
            beyond_domain: 0,
            no_bound: 0,
            joint: 0,
            above_tolerance: 0,
            largest_share: 0.0,
            largest_excess: f64::NEG_INFINITY,
            violations: Vec::new(),
        }
    }
}

impl Certification {
    /// Proves and measures every knot interval of `curve` with its curve `pcurve` in the parameter plane of `surface`
    /// that meets `range` (the part of the data an edge or a branch uses), against `tolerance`, and adds the result.
    /// Curves that are no data of a traced branch ([`PieceOnSurface::of_span`]) add nothing.
    ///
    /// # Preconditions
    /// `pcurve` lies in the domain of `surface` over the knots of `curve`; range.0 ≤ range.1.
    ///
    /// # Cost
    /// Per interval two evaluations of the surface for the proof and [`CERTIFY_PLACES`] evaluations of both curves
    /// and of the surface for the measurement.
    pub fn add_curve(
        &mut self,
        what: &str,
        (curve, pcurve): (&NurbsCurve, &NurbsCurve2),
        surface: &Surface,
        range: (f64, f64),
        tolerance: f64,
    ) {
        for (span, a, b) in curve.knots().intervals() {
            // Parameters of one curve: an interval that ends where the range begins does not meet it.
            let apart = compare_exact(
                b,
                range.0,
                "an end of a knot interval against the range of its own curve",
            ) != Ordering::Greater
                || compare_exact(
                    a,
                    range.1,
                    "an end of a knot interval against the range of its own curve",
                ) != Ordering::Less;
            if apart {
                continue;
            }
            let Some(piece) = PieceOnSurface::of_span(curve, pcurve, span) else {
                return;
            };
            let proof = match piece.deviation_on(surface) {
                Ok(proof) => proof,
                Err(reason) => {
                    *match reason {
                        NoProof::BeyondDomain => &mut self.beyond_domain,
                        NoProof::NoBound => &mut self.no_bound,
                        NoProof::Joint => &mut self.joint,
                    } += 1;
                    continue;
                }
            };
            match proof.way {
                ProofWay::Exact => self.exact += 1,
                ProofWay::Remainder(_) => self.remainder += 1,
            }
            let bound = proof.bound.value();
            let (measured, size) = measured(curve, pcurve, surface, (a, b));
            let spacing = f64::EPSILON * larger_exact(size, 1.0, "a size, at least one unit");
            let rounding = MEASUREMENT_ULPS * spacing;
            self.largest_excess = larger_exact(
                self.largest_excess,
                (measured - bound) / spacing,
                "excesses, the largest of which is reported",
            );
            // The measurement against the proof, both of the same data: within the rounding of the measurement the
            // proof holds.
            match compare_with_tolerance(measured, bound, rounding) {
                Comparison::Greater => self.violations.push(format!(
                    "{what}, interval [{a}, {b}]: measured {measured:e} mm above the proven {bound:e} mm, beyond the \
                     rounding {rounding:e} mm at the size {size:e} mm"
                )),
                Comparison::Less | Comparison::Within => {}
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

    /// The certification of every edge of the bodies of `state` whose curve and lanes are data of a traced branch: per
    /// lane its curve on the surface of its face over the range of the lane, against the tolerance of the edge.
    ///
    /// # Cost
    /// [`Certification::add_curve`] per lane of such an edge.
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
            let Curve::Nurbs(curve) = edge.curve() else {
                continue;
            };
            for lane in edge.lanes() {
                let PCurve::Nurbs2(pcurve) = lane.pcurve() else {
                    continue;
                };
                let (t0, t1) = lane.range();
                let range = if compare_exact(t0, t1, "the ends of the range of a lane") == Ordering::Greater {
                    (t1, t0)
                } else {
                    (t0, t1)
                };
                let what = format!("edge {:?} on face {:?}", edge.id(), lane.face().id());
                self.add_curve(&what, (curve, pcurve), lane.face().surface(), range, edge.tolerance());
            }
        }
    }

    /// The intervals counted, proven or not.
    pub fn intervals(&self) -> usize {
        self.exact + self.remainder + self.beyond_domain + self.no_bound + self.joint
    }

    /// Adds `other` to this.
    pub fn merge(&mut self, other: Certification) {
        self.exact += other.exact;
        self.remainder += other.remainder;
        self.beyond_domain += other.beyond_domain;
        self.no_bound += other.no_bound;
        self.joint += other.joint;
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
    }

    /// One line for the developer: the counts, the share and the number of violations.
    pub fn text(&self) -> String {
        format!(
            "{} intervals: {} exact, {} remainder; without proof {} beyond the domain, {} without bounds, {} across a \
             joint; {} above the tolerance (largest share {:.3e}); largest excess of a measurement {:.1} ulp; {} measured \
             above the proof",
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
        )
    }
}

/// The largest deviation |S(a(t)) − C(t)| over [a, b] at [`CERTIFY_PLACES`] places, its ends included, and the largest
/// magnitude of a coordinate of a measured point there.
fn measured(curve: &NurbsCurve, pcurve: &NurbsCurve2, surface: &Surface, (a, b): (f64, f64)) -> (f64, f64) {
    let (mut gap, mut size) = (0.0, LINEAR_RESOLUTION);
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
mod tests {
    use pm_geometry::{Coefficients, Frame, Plane, hermite_points};
    use pm_numerics::{Vec2, Vec3};

    use super::*;

    /// The data of a straight branch on the plane z = 0 over [0, 3] in three pieces, lifted by `lift` along z: the
    /// curve in space and its curve in the parameter plane on one knot vector.
    fn straight_data(lift: f64) -> (Surface, NurbsCurve, NurbsCurve2) {
        let plane = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame")));
        let at = |t: f64| [Vec3::new(t, 0.5 * t, lift), Vec3::new(1.0, 0.5, 0.0), Vec3::ZERO];
        let flat = |t: f64| [Vec2::new(t, 0.5 * t), Vec2::new(1.0, 0.5), Vec2::ZERO];
        let breaks = [0.0, 1.0, 2.0, 3.0];
        let space: Vec<Coefficients<Vec3>> = breaks
            .windows(2)
            .map(|w| hermite_points(1.0, at(w[0]), at(w[1])))
            .collect();
        let flat: Vec<Coefficients<Vec2>> = breaks
            .windows(2)
            .map(|w| hermite_points(1.0, flat(w[0]), flat(w[1])))
            .collect();
        let curve = NurbsCurve::from_c2_quintics(&breaks, &space, None).expect("regular");
        let pcurve = NurbsCurve2::from_c2_quintics(&breaks, &flat, None)
            .expect("regular")
            .on_knots(curve.knots());
        (plane, curve, pcurve)
    }

    #[test]
    fn data_on_their_surface_are_proven_and_kept_by_their_measurement() {
        let (plane, curve, pcurve) = straight_data(0.0);
        let mut c = Certification::default();
        c.add_curve("line", (&curve, &pcurve), &plane, (0.0, 3.0), LINEAR_RESOLUTION);
        assert_eq!(c.intervals(), 3, "{}", c.text());
        assert_eq!(c.exact, 3, "a plane is its own patch: {}", c.text());
        assert!(c.violations.is_empty() && c.above_tolerance == 0, "{}", c.text());
        assert!(c.largest_excess <= MEASUREMENT_ULPS, "{}", c.text());
    }

    #[test]
    fn only_the_intervals_that_meet_the_range_count() {
        let (plane, curve, pcurve) = straight_data(0.0);
        let mut c = Certification::default();
        c.add_curve("line", (&curve, &pcurve), &plane, (1.0, 2.0), LINEAR_RESOLUTION);
        assert_eq!(
            c.intervals(),
            1,
            "the middle interval; its neighbours only touch the range: {}",
            c.text()
        );
        let mut c = Certification::default();
        c.add_curve("line", (&curve, &pcurve), &plane, (0.5, 1.5), LINEAR_RESOLUTION);
        assert_eq!(c.intervals(), 2, "{}", c.text());
    }

    #[test]
    fn a_proof_above_the_tolerance_is_reported_with_its_share() {
        // Lifted by 10⁻³ mm the deviation is the lift everywhere, a hundred times the linear resolution.
        let (plane, curve, pcurve) = straight_data(1e-3);
        let mut c = Certification::default();
        c.add_curve("lifted line", (&curve, &pcurve), &plane, (0.0, 3.0), LINEAR_RESOLUTION);
        assert_eq!(c.above_tolerance, 3, "{}", c.text());
        assert!((c.largest_share - 100.0).abs() < 1e-6, "{}", c.text());
        assert!(c.violations.is_empty(), "the proof holds the lift: {:?}", c.violations);
    }

    #[test]
    fn curves_that_are_no_data_add_nothing_and_counts_merge() {
        let (plane, curve, _) = straight_data(0.0);
        let line: Coefficients<Vec2> = std::array::from_fn(|k| Vec2::new(0.6 * k as f64, 0.3 * k as f64));
        let other = NurbsCurve2::from_c2_quintics(&[0.0, 3.0], &[line], None).expect("regular");
        let mut c = Certification::default();
        c.add_curve("other knots", (&curve, &other), &plane, (0.0, 3.0), LINEAR_RESOLUTION);
        assert_eq!(c, Certification::default());
        let (plane, curve, pcurve) = straight_data(1e-3);
        let mut lifted = Certification::default();
        lifted.add_curve("lifted line", (&curve, &pcurve), &plane, (0.0, 3.0), LINEAR_RESOLUTION);
        c.merge(lifted.clone());
        c.merge(lifted);
        assert_eq!((c.intervals(), c.above_tolerance), (6, 6), "{}", c.text());
        assert!(c.text().starts_with("6 intervals: 6 exact"), "{}", c.text());
    }
}
