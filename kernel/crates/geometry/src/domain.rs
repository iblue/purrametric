//! The range in which a surface or a curve is defined and regular, and why it ends.
//!
//! Every surface and curve is defined on its whole natural range, not only where a face or an edge lies; extending is
//! therefore no operation. Bounds exist only where the geometry itself ends. The rules of `domain`:
//!
//! - **Canonical.** `domain(within)` is the intersection of a fixed range, which depends only on the definition, with
//!   `within`. Two questions with different `within` never contradict each other.
//! - **Conservative.** The range may be smaller than where the geometry is truly regular, never larger.
//! - **Composite types report the bound of their part**, e.g. an extrusion ends where its profile ends.

use pm_numerics::Box2;

/// Why the range of a surface or a curve ends at a side.
///
/// Only the reasons of the types that exist are variants; the reasons of further types (the focal distance of an
/// offset, the end of the cross sections of a blend) join with those types.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum DomainLimit {
    /// The surface contracts to a point: the apex of a cone, the poles of a sphere, the points of a spindle torus on
    /// its axis.
    Pole,
    /// The extension of a NURBS beyond its range of knots is no longer surely regular there: it would fold.
    Folds,
    /// A branch of an intersection curve runs into a point where the surfaces touch or cross, or come so close to it
    /// that tracing cannot go on.
    Singular,
    /// A branch of an intersection curve leaves the model space, in which every body lies; beyond it the branch is
    /// not traced, so that tracing ends on unbounded surfaces too.
    ModelExtent,
    /// An open branch of an intersection curve came back to its seed, or a blend surface on a periodic edge went once
    /// around from the other end of its range: beyond, it would only repeat itself. Its creator builds such a branch
    /// closed; an open one ends there, so that tracing ends on every branch and every blend.
    Loop,
    /// A blend surface has no cross section beyond: the edge is more tightly curved than the radius, the radius changes
    /// faster than the centre moves, or the radius no longer fits between the supports.
    NoSection,
}

/// A direction of the parameter plane of a surface: u or v. Names the parameter lines and the bounds of a range, so
/// that no axis can be other than these two.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ParameterAxis {
    /// The first parameter, u.
    U,
    /// The second parameter, v.
    V,
}

impl ParameterAxis {
    /// Both axes in their order.
    pub const ALL: [ParameterAxis; 2] = [ParameterAxis::U, ParameterAxis::V];

    /// The index of the coordinate in (u, v): 0 for u, 1 for v, e.g. for [`pm_numerics::Vec2::component`].
    pub fn index(self) -> usize {
        match self {
            ParameterAxis::U => 0,
            ParameterAxis::V => 1,
        }
    }

    /// The other axis.
    pub fn other(self) -> ParameterAxis {
        match self {
            ParameterAxis::U => ParameterAxis::V,
            ParameterAxis::V => ParameterAxis::U,
        }
    }
}

/// A side of the parameter range of a surface, in the order of the limits of [`Domain`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum SurfaceSide {
    /// Smallest u.
    UMin,
    /// Largest u.
    UMax,
    /// Smallest v.
    VMin,
    /// Largest v.
    VMax,
}

impl SurfaceSide {
    /// All sides in their order.
    pub const ALL: [SurfaceSide; 4] = [
        SurfaceSide::UMin,
        SurfaceSide::UMax,
        SurfaceSide::VMin,
        SurfaceSide::VMax,
    ];

    /// The index of the side in [`Domain::limits`].
    pub fn index(self) -> usize {
        match self {
            SurfaceSide::UMin => 0,
            SurfaceSide::UMax => 1,
            SurfaceSide::VMin => 2,
            SurfaceSide::VMax => 3,
        }
    }

    /// The axis whose parameter is bounded at the side.
    pub fn axis(self) -> ParameterAxis {
        match self {
            SurfaceSide::UMin | SurfaceSide::UMax => ParameterAxis::U,
            SurfaceSide::VMin | SurfaceSide::VMax => ParameterAxis::V,
        }
    }
}

/// The part of a requested range in which a surface is defined and regular.
///
/// Invariant: `box` lies in the requested range (it may be empty if the request lies wholly outside); a limit is set
/// exactly where `box` ends because the surface ends there. Established by the `domain` of each surface.
///
/// # Cost
/// 40 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Domain {
    /// The range in which the surface is defined and regular, within the request; bounds may be ±∞. Called `range`
    /// rather than `box`, which is a reserved word of the language.
    pub range: Box2,
    /// Per side in the order of [`SurfaceSide`]: why `range` ends there. Empty: the request ends there, or the
    /// direction is periodic.
    pub limits: [Option<DomainLimit>; 4],
}

impl Domain {
    /// The whole request, without limits: a surface defined everywhere.
    pub fn unlimited(within: Box2) -> Domain {
        Domain {
            range: within,
            limits: [None; 4],
        }
    }

    /// Why the range ends at `side`.
    pub fn limit(&self, side: SurfaceSide) -> Option<DomainLimit> {
        self.limits[side.index()]
    }

    /// The request cut to the fixed range [v_min, v_max] in v, with `limit` at each side the fixed range cuts.
    /// Unbounded ends of the fixed range are ±∞.
    pub(crate) fn cut_in_v(within: Box2, v_min: f64, v_max: f64, limit: DomainLimit) -> Domain {
        let lo = within.min.y.max(v_min);
        let hi = within.max.y.min(v_max);
        let mut limits = [None; 4];
        if within.min.y <= v_min {
            limits[SurfaceSide::VMin.index()] = Some(limit);
        }
        if within.max.y >= v_max {
            limits[SurfaceSide::VMax.index()] = Some(limit);
        }
        let range = if lo <= hi {
            Box2::new(
                pm_numerics::Vec2::new(within.min.x, lo),
                pm_numerics::Vec2::new(within.max.x, hi),
            )
        } else {
            Box2::empty()
        };
        Domain { range, limits }
    }
}

/// The part of a requested range [t0, t1] in which a curve is defined and regular.
///
/// Invariant: [`t0`, `t1`] lies in the request; a reason is set exactly where the range ends because the curve ends.
/// Established by the `domain` of each curve.
///
/// # Cost
/// 24 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurveDomain {
    /// Start of the range.
    pub t0: f64,
    /// End of the range.
    pub t1: f64,
    /// Why the range ends at `t0`; empty: the request ends there.
    pub start: Option<DomainLimit>,
    /// Why the range ends at `t1`; empty: the request ends there.
    pub end: Option<DomainLimit>,
}

impl CurveDomain {
    /// The whole request, without limits: a curve defined everywhere.
    pub fn unlimited(t0: f64, t1: f64) -> CurveDomain {
        CurveDomain {
            t0,
            t1,
            start: None,
            end: None,
        }
    }
}

#[cfg(test)]
mod tests {
    use pm_numerics::Vec2;

    use super::*;

    #[test]
    fn the_axes_index_the_coordinates_of_u_and_v() {
        let uv = Vec2::new(3.0, 4.0);
        assert_eq!(uv.component(ParameterAxis::U.index()), uv.x);
        assert_eq!(uv.component(ParameterAxis::V.index()), uv.y);
        assert_eq!(ParameterAxis::U.other(), ParameterAxis::V);
        assert_eq!(ParameterAxis::V.other(), ParameterAxis::U);
        assert_eq!(ParameterAxis::ALL.map(ParameterAxis::index), [0, 1]);
    }

    #[test]
    fn a_side_bounds_the_parameter_of_its_axis() {
        assert_eq!(
            SurfaceSide::ALL.map(SurfaceSide::axis),
            [ParameterAxis::U, ParameterAxis::U, ParameterAxis::V, ParameterAxis::V]
        );
    }

    #[test]
    fn cut_in_v_reports_the_cut_sides_only() {
        let within = Box2::new(Vec2::new(0.0, -2.0), Vec2::new(1.0, 0.5));
        let d = Domain::cut_in_v(within, -1.0, 1.0, DomainLimit::Pole);
        assert_eq!(d.range, Box2::new(Vec2::new(0.0, -1.0), Vec2::new(1.0, 0.5)));
        assert_eq!(d.limit(SurfaceSide::VMin), Some(DomainLimit::Pole));
        assert_eq!(d.limit(SurfaceSide::VMax), None);
        assert_eq!(d.limit(SurfaceSide::UMin), None);
    }

    #[test]
    fn a_request_outside_the_range_is_empty() {
        let within = Box2::new(Vec2::new(0.0, 2.0), Vec2::new(1.0, 3.0));
        let d = Domain::cut_in_v(within, -1.0, 1.0, DomainLimit::Pole);
        assert!(d.range.is_empty());
        assert_eq!(d.limit(SurfaceSide::VMax), Some(DomainLimit::Pole));
    }

    #[test]
    fn sides_index_the_limits_in_order() {
        for (i, side) in SurfaceSide::ALL.into_iter().enumerate() {
            assert_eq!(side.index(), i);
        }
    }
}
