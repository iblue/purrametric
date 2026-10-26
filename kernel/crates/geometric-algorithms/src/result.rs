//! The results and errors of intersections and distances.

use pm_numerics::Vec3;

/// How two objects meet at a point or along a branch.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Contact {
    /// The objects cross.
    Transversal,
    /// The objects only touch.
    Tangential,
}

/// Why an intersection failed. A failure, not a bug: the caller reports the pair.
///
/// Only the variants the existing intersections produce are present; the intersections of surfaces add the objects
/// that lie on each other without a known rim and the surfaces that touch along an unknown curve.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum IntersectionError {
    /// The solver finds no point near `near`.
    NotConverged(Vec3),
}

/// The result of a check of the largest distance.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum DistanceCheck {
    /// The largest distance found is at most the tolerance.
    Within(f64),
    /// At least the point `at` lies farther than the tolerance, at `distance`; the search stops at the first.
    Exceeds(Vec3, f64),
}

/// A point where two curves cross or touch.
///
/// # Cost
/// 48 bytes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurvePoint {
    /// The parameter on the first curve (self).
    pub t: f64,
    /// The parameter on the second curve (other).
    pub s: f64,
    /// The point, on the first curve.
    pub position: Vec3,
    /// Transversal: the curves cross; tangential: they only touch.
    pub contact: Contact,
}

/// A section on which the first curve over [t0, t1] and the second over [s0, s1] lie on each other within the
/// tolerance.
///
/// Invariant: t0 < t1; s0 and s1 are the parameters of the second curve at the start and the end of the section of
/// the first, so s0 > s1 exactly when the curves run in opposite directions.
///
/// # Cost
/// 48 bytes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurveOverlap {
    /// Start of the section on the first curve.
    pub t0: f64,
    /// End of the section on the first curve.
    pub t1: f64,
    /// Parameter of the second curve at the start of the section of the first.
    pub s0: f64,
    /// Parameter of the second curve at the end of the section of the first.
    pub s1: f64,
    /// True if both curves run through the section in the same direction.
    pub same_direction: bool,
    /// Largest distance of the curves in the section, from the check of the largest distance.
    pub deviation: f64,
}

/// The result of the intersection of two curves.
///
/// Invariant: `points` ascend by t, `overlaps` by t0, and they do not overlap each other; no point lies in an
/// overlap (its ends included, which the overlap reports itself), and no two points lie within the tolerance of each
/// other. Established by the intersection.
///
/// # Cost
/// 48 bytes plus 48 bytes per point and per overlap on the heap.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CurveIntersection {
    /// Points where the curves cross or touch, ascending by t.
    pub points: Vec<CurvePoint>,
    /// Sections where the curves lie on each other, ascending by t0.
    pub overlaps: Vec<CurveOverlap>,
}

impl CurveIntersection {
    /// The same intersection with the roles of the curves swapped: t and s exchanged, the sections stated on the other
    /// curve (reversed where the curves run oppositely), sorted again.
    pub fn swapped(&self) -> CurveIntersection {
        let mut points: Vec<CurvePoint> = self
            .points
            .iter()
            .map(|p| CurvePoint { t: p.s, s: p.t, ..*p })
            .collect();
        points.sort_by(|a, b| a.t.total_cmp(&b.t));
        let mut overlaps: Vec<CurveOverlap> = self
            .overlaps
            .iter()
            .map(|o| {
                if o.same_direction {
                    CurveOverlap {
                        t0: o.s0,
                        t1: o.s1,
                        s0: o.t0,
                        s1: o.t1,
                        ..*o
                    }
                } else {
                    CurveOverlap {
                        t0: o.s1,
                        t1: o.s0,
                        s0: o.t1,
                        s1: o.t0,
                        ..*o
                    }
                }
            })
            .collect();
        overlaps.sort_by(|a, b| a.t0.total_cmp(&b.t0));
        CurveIntersection { points, overlaps }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn swapped_restates_overlaps_on_the_other_curve() {
        let x = CurveIntersection {
            points: vec![
                CurvePoint {
                    t: 1.0,
                    s: 5.0,
                    position: Vec3::ZERO,
                    contact: Contact::Transversal,
                },
                CurvePoint {
                    t: 2.0,
                    s: 3.0,
                    position: Vec3::X,
                    contact: Contact::Tangential,
                },
            ],
            overlaps: vec![CurveOverlap {
                t0: 3.0,
                t1: 4.0,
                s0: 2.0,
                s1: 1.0,
                same_direction: false,
                deviation: 0.0,
            }],
        };
        let y = x.swapped();
        assert_eq!(y.points[0].t, 3.0);
        assert_eq!(y.points[1].t, 5.0);
        assert_eq!(y.overlaps[0].t0, 1.0);
        assert_eq!(y.overlaps[0].t1, 2.0);
        assert_eq!(y.overlaps[0].s0, 4.0);
        assert_eq!(y.overlaps[0].s1, 3.0);
        assert_eq!(y.swapped(), x);
    }
}
