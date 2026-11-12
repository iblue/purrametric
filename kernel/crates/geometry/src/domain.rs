//! The range in which a surface or a curve is defined and regular, and why it ends.
//!
//! Every surface and curve is defined on its whole natural range, not only where a face or an edge lies; extending is
//! therefore no operation. Bounds exist only where the geometry itself ends. The rules of `domain`:
//!
//! - **Canonical.** `domain(within)` is the intersection of a fixed range, which depends only on the definition, with
//!   `within`. Two questions with different `within` never contradict each other.
//! - **Conservative.** The range may be smaller than where the geometry is truly regular, never larger.
//! - **Composite types report the bound of their part**, e.g. an extrusion ends where its profile ends.

use std::cmp::Ordering;

use pm_numerics::{Box2, Comparison, Range, Vec2, classify, compare_exact, compare_parameters};

use crate::eval::SurfaceEval;
use crate::surface::Surface;

/// How many spans of a surface ([`SurfaceEval::span_widths`]) the window about the start of a search near it reaches in
/// each direction, within which the ends of the surface bound the search ([`Surface::search_window`]): half a span, as
/// far as a step of the tracing of an intersection moves the parameters of each surface at most (it crosses a span in
/// two steps at least). The corrector of such a step moves its point by at most a tenth of the step from its start, the
/// predictor, so the solution lies within a tenth of the window; the rest is room for the path of Newton to it. A
/// larger window would see no other end for such a search, but on a blend surface fitted in one span over its edge it
/// would reach two edge lengths beyond the edge. The one source of that step: the tracing of an intersection, in a
/// layer above, takes the fewest steps with which it crosses a span as the inverse of this window, so that its steps
/// stay within it.
pub const SEARCH_WINDOW_SPANS: f64 = 0.5;

/// Why the range of a surface or a curve ends at a side.
///
/// Only the reasons of the types that exist are variants; the reasons of further types (the focal distance of an
/// offset) join with those types.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum DomainLimit {
    /// The surface contracts to a point: the apex of a cone, the poles of a sphere, the points of a spindle torus on
    /// its axis.
    Pole,
    /// The extension of a NURBS beyond its range of knots is no longer surely regular there: it would fold. A branch of
    /// an intersection curve ends likewise at a fold of a surface, where its rate is lost to rounding.
    Folds,
    /// A branch of an intersection curve runs into a point where the surfaces touch or cross, or come so close to it
    /// that tracing cannot go on; or the fit of a blend surface does not converge towards a point beyond which its
    /// ball runs into a fold of the path of its centre or off to infinity, and the range ends a little before.
    Singular,
    /// A branch of an intersection curve, or the centre of the cross sections of a blend surface, leaves the model
    /// space, in which every body lies; beyond it the branch is not traced and the blend not fitted, so that tracing
    /// and fitting end on unbounded surfaces too.
    ModelExtent,
    /// An open branch of an intersection curve came back to its seed, or a blend surface on a periodic edge went once
    /// around from the other end of its range: beyond, it would only repeat itself. Its creator builds such a branch
    /// closed; an open one ends there, so that tracing ends on every branch and every blend.
    Loop,
    /// A blend surface has no cross section beyond: the edge is more tightly curved than the radius, the radius changes
    /// faster than the centre moves, or the radius no longer fits between the supports.
    NoSection,
    /// The data end here: the object goes on beyond, but nobody asked for data there (a blend surface holds the chunks
    /// of its fit up to the window its operation named). Extending is an operation of whoever needs more, which gives a
    /// new value over a larger window with the same bits wherever the old one has data; the object itself never grows.
    EndOfData,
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

    /// The band of the parameter plane over `range` in this parameter, unbounded in the other: e.g. to cut a box at the
    /// ends of a curve whose parameter is this one ([`Surface::held_at_ends`]); intersected with a box, it keeps every
    /// bit of the sides it does not cut.
    ///
    /// # Cost
    /// O(1).
    pub fn band(self, range: Range) -> Box2 {
        let (lo, hi) = range.ends();
        match self {
            ParameterAxis::U => Box2::new(Vec2::new(lo, f64::NEG_INFINITY), Vec2::new(hi, f64::INFINITY)),
            ParameterAxis::V => Box2::new(Vec2::new(f64::NEG_INFINITY, lo), Vec2::new(f64::INFINITY, hi)),
        }
    }

    /// The band of a held range ([`ParameterAxis::band`]): the band over it, and the empty box where no range is held
    /// ([`crate::CurveEval::held_range`]), so that a surface on a curve held nowhere is held nowhere.
    ///
    /// # Cost
    /// O(1).
    pub fn held_band(self, held: Option<Range>) -> Box2 {
        held.map_or(Box2::empty(), |range| self.band(range))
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

    /// True if the range is the whole of `within`, bit for bit: the surface is defined and regular over all of the
    /// request, so that every method that takes a region in the domain may be asked over it (e.g. the bounds of the
    /// higher derivatives). A request that reaches an end of the surface exactly is whole, with the limit of that end.
    ///
    /// # Parameters
    /// - `within`: the request this domain was computed for.
    ///
    /// # Returns
    /// False where the range is empty or ends inside the request at any side.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Domain;
    /// use pm_numerics::{Box2, Vec2};
    ///
    /// let request = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 2.0));
    /// assert!(Domain::unlimited(request).is_whole(request));
    /// // A surface that ends at v = 1 covers only half of it.
    /// let cut = Domain { range: Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0)), limits: [None; 4] };
    /// assert!(!cut.is_whole(request));
    /// ```
    pub fn is_whole(&self, within: Box2) -> bool {
        let same = |a: f64, b: f64| {
            compare_exact(
                a,
                b,
                "a region against its part in the domain, the same bits where it lies wholly inside",
            ) == Ordering::Equal
        };
        let range = self.range;
        !range.is_empty()
            && same(range.min.x, within.min.x)
            && same(range.max.x, within.max.x)
            && same(range.min.y, within.min.y)
            && same(range.max.y, within.max.y)
    }

    /// The bounds the surface puts on a search for a point of it, e.g. a Newton in its parameters: `range` at each side
    /// where the surface ends (a limit), unbounded at a side where only the request ends and the surface goes on.
    ///
    /// # Preconditions
    /// `range` is not empty.
    ///
    /// # Cost
    /// O(1), no allocation.
    pub fn bounds(&self) -> Box2 {
        assert!(
            !self.range.is_empty(),
            "the bounds of a search lie around a range that is not empty"
        );
        let bound = |side: SurfaceSide, at: f64, open: f64| if self.limit(side).is_some() { at } else { open };
        let (min, max) = (self.range.min, self.range.max);
        Box2::new(
            Vec2::new(
                bound(SurfaceSide::UMin, min.x, f64::NEG_INFINITY),
                bound(SurfaceSide::VMin, min.y, f64::NEG_INFINITY),
            ),
            Vec2::new(
                bound(SurfaceSide::UMax, max.x, f64::INFINITY),
                bound(SurfaceSide::VMax, max.y, f64::INFINITY),
            ),
        )
    }

    /// The request cut to the fixed range [v_min, v_max] in v, with `limit` at each side the fixed range cuts.
    /// Unbounded ends of the fixed range are ±∞, and no end of the surface: an unbounded side of the request reaches
    /// nothing there and gets no limit. A side of the request within the parameter resolution of a finite end reaches
    /// it: the end of the range is the end, and the side gets its limit. An empty request has no side to cut and no
    /// range in v to meet the fixed one: it stays empty, without limits.
    pub(crate) fn cut_in_v(within: Box2, v_min: f64, v_max: f64, limit: DomainLimit) -> Domain {
        if within.is_empty() {
            return Domain::unlimited(Box2::empty());
        }
        let mut limits = [None; 4];
        if v_min.is_finite() {
            match compare_parameters(within.min.y, v_min) {
                Comparison::Less | Comparison::Within => limits[SurfaceSide::VMin.index()] = Some(limit),
                Comparison::Greater => {}
            }
        }
        if v_max.is_finite() {
            match compare_parameters(within.max.y, v_max) {
                Comparison::Within | Comparison::Greater => limits[SurfaceSide::VMax.index()] = Some(limit),
                Comparison::Less => {}
            }
        }
        let range = match Range::new(within.min.y, within.max.y).meet_exact(Range::new(v_min, v_max)) {
            Some(v) => Box2::new(
                pm_numerics::Vec2::new(within.min.x, v.lo()),
                pm_numerics::Vec2::new(within.max.x, v.hi()),
            ),
            None => Box2::empty(),
        };
        Domain { range, limits }
    }
}

impl Surface {
    /// Whether this surface and `other` are one: equal, or planes that coincide within `tol` over the lever `lever`. Two
    /// faces of one plane made by different features differ by rounding in their frames.
    ///
    /// # Cost
    /// O(1).
    pub fn coincides_over(&self, other: &Surface, lever: f64, tol: f64) -> bool {
        if self == other {
            return true;
        }
        let (Surface::Plane(p), Surface::Plane(q)) = (self, other) else {
            return false;
        };
        let (n, m) = (p.frame().z(), q.frame().z());
        n.is_parallel_within(m, lever, tol)
            && classify((q.frame().origin() - p.frame().origin()).dot(n), tol) == Comparison::Within
    }

    /// The window about `uv` in which a search that starts there and converges near it may run into an end of the
    /// surface, e.g. the Newton of a foot or of a corrector: [`SEARCH_WINDOW_SPANS`] spans
    /// ([`SurfaceEval::span_widths`]) about `uv` in each direction, unbounded where the spans are.
    ///
    /// # Cost
    /// The span widths at `uv`.
    pub fn search_window(&self, uv: Vec2) -> Box2 {
        self.span_window(uv, SEARCH_WINDOW_SPANS)
    }

    /// The window of `spans` spans ([`SurfaceEval::span_widths`]) about `uv` in each direction, unbounded where the
    /// spans are.
    ///
    /// # Preconditions
    /// `spans` is positive.
    ///
    /// # Cost
    /// The span widths at `uv`.
    pub fn span_window(&self, uv: Vec2, spans: f64) -> Box2 {
        let reach = self.span_widths(uv.x, uv.y) * spans;
        Box2::new(uv - reach, uv + reach)
    }

    /// The domain over `window`, or over the whole plane where the surface ends before the window begins (the window
    /// lies beyond an end): never empty. E.g. over [`Surface::search_window`] for the bounds of a search
    /// ([`Domain::bounds`]).
    ///
    /// Within the window its ends and their reasons are those of the whole domain (see the module: canonical); it
    /// lacks only the ends beyond the window, which bind no search that stays within it.
    ///
    /// Decision: a search asks for the domain over its window, not for the whole domain. The whole domain of a surface
    /// built on demand costs what the window does not need: the guide of an intersection curve up to its last chunk,
    /// and formerly the fit of a blend surface up to the extent of the model (40 fits for the round of a straight edge,
    /// where a search near the edge needed one or none). Rejected: the window itself as the bounds of the search, which
    /// would stop it at a side where the surface goes on (a foot followed on a circle growing about a point) and give
    /// another result than the bounds of the whole domain; the window only finds the ends near the start.
    ///
    /// # Preconditions
    /// `window` is not empty.
    ///
    /// # Cost
    /// The domain over the window, for a blend surface O(1); over the whole plane only for a window beyond an end.
    pub fn domain_around(&self, window: Box2) -> Domain {
        assert!(
            !window.is_empty(),
            "the window of a domain holds a place, got {window:?}"
        );
        let domain = self.domain(window);
        if domain.range.is_empty() {
            return self.domain(Box2::unbounded());
        }
        domain
    }

    /// The bounds of a search that starts at `uv`, e.g. a Newton on the surface: where the surface ends within the
    /// window of the search ([`Surface::search_window`], [`Domain::bounds`]), and at every end beyond which the surface
    /// is not evaluated ([`Surface::held_at_ends`]: a pole of a NURBS surface, an end of the data of a blend surface or
    /// of a curve a surface is built on); unbounded elsewhere.
    ///
    /// Decision: the ends beyond which a surface is not evaluated bind wherever they lie, the poles of a NURBS surface
    /// and the ends of the data of a blend surface, beyond which its evaluation is a violated precondition. An end
    /// beyond the window binds no search that converges near its start, and one that wanders off finds a point its
    /// caller rejects by the way it moved; but it evaluates the surface on that way. A NURBS surface is continued
    /// beyond every side but a pole, so the first long step of a Newton across a pole aborted (a corrector of the
    /// intersection that replaces an edge on import, from a file whose patch was refined near the start, so that the
    /// window was a fraction of the distance to the pole). Knowing the poles takes no fit, unlike the whole domain.
    /// Rejected: a wider window, which only moves the length of the step that aborts; holding the evaluation of a
    /// NURBS surface at a pole, which would hand a Newton a constant point beyond it and hide the same error from
    /// every other caller.
    ///
    /// # Cost
    /// [`Surface::search_window`], the domain over it and O(1).
    pub fn search_bounds(&self, uv: Vec2) -> Box2 {
        self.bounds_within(self.search_window(uv))
    }

    /// The bounds of a search that starts in `window` and converges in it: where the surface ends within the window
    /// ([`Surface::domain_around`], [`Domain::bounds`]) and at the ends beyond which it is not evaluated wherever they
    /// lie ([`Surface::held_at_ends`]); unbounded elsewhere. See [`Surface::search_bounds`] for the decision.
    ///
    /// # Preconditions
    /// `window` is not empty.
    ///
    /// # Cost
    /// The domain over the window and O(1).
    pub fn bounds_within(&self, window: Box2) -> Box2 {
        self.held_at_ends(self.domain_around(window).bounds())
    }
}

/// The part of a requested range [t0, t1] in which a curve is defined and regular: the counterpart of [`Domain`].
///
/// Invariant: `range` lies in the request (it is empty if the request lies wholly outside); a reason is set exactly
/// where the curve ends at or before that end of the request, also with an empty `range`, as with an empty [`Domain`].
/// Established by the `domain` of each curve.
///
/// Deviation: a range that may be empty instead of the two ends t0 and t1. A request wholly beyond the end of a curve
/// has no part, and two ends for it lay past each other in a value that called them a range: a caller read them as one
/// and aborted far from the cause. [`Range`] holds their order, so no caller can break it, and each caller must say
/// what nothing of the request means for it. Rejected: `Option<CurveDomain>` from `domain`, which loses the reason an
/// extrusion reports as the limit of its surface; a sentinel like the empty [`Box2`], which leaves the ends readable
/// without the question whether they are a range; private fields, which would guard nothing more: that the range lies
/// in the request only the `domain` that knows the request can say.
///
/// # Cost
/// 32 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurveDomain {
    /// The range in which the curve is defined and regular, within the request; ends may be ±∞. Empty if nothing of
    /// the request lies there.
    pub range: Option<Range>,
    /// Why the range ends at its start; empty: the request ends there.
    pub start: Option<DomainLimit>,
    /// Why the range ends at its end; empty: the request ends there.
    pub end: Option<DomainLimit>,
}

impl CurveDomain {
    /// The whole request, without limits: a curve defined everywhere.
    ///
    /// # Preconditions
    /// t0 ≤ t1, neither is NaN.
    pub fn unlimited(t0: f64, t1: f64) -> CurveDomain {
        CurveDomain {
            range: Some(Range::new(t0, t1)),
            start: None,
            end: None,
        }
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, PI};
    use std::sync::Arc;

    use pm_numerics::{Vec2, Vec3};

    use super::*;

    #[test]
    fn the_band_of_a_held_range_is_the_band_over_it_and_empty_where_nothing_is_held() {
        let range = pm_numerics::Range::new(1.0, 2.0);
        assert_eq!(ParameterAxis::U.held_band(Some(range)), ParameterAxis::U.band(range));
        assert_eq!(ParameterAxis::V.held_band(Some(range)), ParameterAxis::V.band(range));
        assert!(ParameterAxis::U.held_band(None).is_empty());
        let b = pm_numerics::Box2::new(Vec2::new(0.0, 0.0), Vec2::new(3.0, 3.0));
        assert!(b.intersection(&ParameterAxis::V.held_band(None)).is_empty());
    }

    #[test]
    fn two_planes_coincide_over_a_lever_and_other_surfaces_only_when_equal() {
        let plane = |z: f64, tilt: f64| {
            Surface::Plane(Plane::new(
                Frame::new(Vec3::new(0.0, 0.0, z), Vec3::new(tilt, 0.0, 1.0), Vec3::X).expect("not parallel"),
            ))
        };
        let tol = 1e-6;
        assert!(plane(0.0, 0.0).coincides_over(&plane(0.0, 0.0), 10.0, tol));
        assert!(plane(0.0, 0.0).coincides_over(&plane(1e-7, 1e-8), 10.0, tol));
        assert!(!plane(0.0, 0.0).coincides_over(&plane(1e-3, 0.0), 10.0, tol));
        assert!(!plane(0.0, 0.0).coincides_over(&plane(0.0, 1e-3), 10.0, tol));
    }
    use crate::cone::Cone;
    use crate::curve::Curve;
    use crate::extrusion::ExtrusionSurface;
    use crate::frame::Frame;
    use crate::knots::KnotVector;
    use crate::nurbs::NurbsCurve;
    use crate::periodic::ANGLE_SPAN;
    use crate::plane::Plane;
    use crate::sphere::Sphere;
    use crate::torus::Torus;

    fn axis() -> Frame {
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame")
    }

    #[test]
    fn the_bounds_of_a_search_are_the_ends_of_the_surface_in_the_range() {
        let range = Box2::new(Vec2::new(-1.0, -2.0), Vec2::new(3.0, 4.0));
        let d = Domain {
            range,
            limits: [None, Some(DomainLimit::NoSection), Some(DomainLimit::Pole), None],
        };
        assert_eq!(
            d.bounds(),
            Box2::new(Vec2::new(f64::NEG_INFINITY, -2.0), Vec2::new(3.0, f64::INFINITY))
        );
        assert_eq!(Domain::unlimited(range).bounds(), Box2::unbounded());
    }

    #[test]
    fn a_domain_is_whole_only_where_its_range_is_the_request_at_every_side() {
        // A cone ends at its apex: a request beyond the apex is cut there, one before it is whole, and one that reaches
        // the apex exactly is whole, with the limit of the apex.
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let cone = Surface::Cone(crate::Cone::new(frame, 1.0, std::f64::consts::FRAC_PI_6));
        let request = |v0: f64| Box2::new(Vec2::new(0.0, v0), Vec2::new(1.0, 3.0));
        assert!(cone.domain(request(-1.0)).is_whole(request(-1.0)));
        assert!(!cone.domain(request(-5.0)).is_whole(request(-5.0)));
        let apex = cone.domain(request(-5.0)).range.min.y;
        let reaching = cone.domain(request(apex));
        assert!(reaching.is_whole(request(apex)));
        assert!(reaching.limit(SurfaceSide::VMin).is_some());
        // A request the surface does not reach at all is not whole.
        let beyond = Box2::new(Vec2::new(0.0, -9.0), Vec2::new(1.0, -8.0));
        assert!(!cone.domain(beyond).is_whole(beyond));
    }

    #[test]
    #[should_panic(expected = "the bounds of a search lie around a range that is not empty")]
    fn an_empty_range_has_no_bounds() {
        Domain::unlimited(Box2::empty()).bounds();
    }

    #[test]
    fn the_window_of_a_search_reaches_two_spans_about_the_start() {
        let plane = Surface::Plane(Plane::new(axis()));
        assert_eq!(plane.search_window(Vec2::new(1.0, 2.0)), Box2::unbounded());
        let sphere = Surface::Sphere(Sphere::new(axis(), 2.0));
        let start = Vec2::new(0.5, 1.0);
        let reach = Vec2::new(ANGLE_SPAN, ANGLE_SPAN) * SEARCH_WINDOW_SPANS;
        assert_eq!(sphere.search_window(start), Box2::new(start - reach, start + reach));
    }

    #[test]
    fn the_window_of_some_spans_is_unbounded_where_the_spans_are_and_scales_with_their_number() {
        let plane = Surface::Plane(Plane::new(axis()));
        assert_eq!(plane.span_window(Vec2::new(1.0, 2.0), 3.0), Box2::unbounded());
        let sphere = Surface::Sphere(Sphere::new(axis(), 2.0));
        let start = Vec2::new(0.5, 1.0);
        let reach = Vec2::new(ANGLE_SPAN, ANGLE_SPAN) * 3.0;
        assert_eq!(sphere.span_window(start, 3.0), Box2::new(start - reach, start + reach));
        assert_eq!(
            sphere.span_window(start, SEARCH_WINDOW_SPANS),
            sphere.search_window(start)
        );
    }

    #[test]
    fn the_domain_about_a_window_has_the_ends_of_the_whole_domain_in_it() {
        // The window of a search on a sphere about the equator holds no pole; about a pole it holds that pole, with
        // the bound and the reason of the whole domain.
        let sphere = Surface::Sphere(Sphere::new(axis(), 2.0));
        let whole = sphere.domain(Box2::unbounded());
        let equator = sphere.domain_around(sphere.search_window(Vec2::new(0.3, 0.0)));
        assert_eq!((equator.bounds(), equator.limits), (Box2::unbounded(), [None; 4]));
        for (start, side, bound) in [
            (Vec2::new(-4.0, 1.5), SurfaceSide::VMax, FRAC_PI_2),
            (Vec2::new(9.0, -FRAC_PI_2), SurfaceSide::VMin, -FRAC_PI_2),
        ] {
            let near = sphere.domain_around(sphere.search_window(start));
            assert_eq!(near.limit(side), whole.limit(side), "from {start:?}");
            let bounds = near.bounds();
            assert_eq!(
                [bounds.min.y, bounds.max.y].iter().filter(|&&v| v == bound).count(),
                1,
                "from {start:?}"
            );
        }
        // A cone ends at its apex and is unbounded beyond its other end, which a window along the line sees as well.
        let cone = Surface::Cone(Cone::new(axis(), 1.0, PI / 6.0));
        let near = cone.domain_around(cone.search_window(Vec2::new(0.2, 3.0)));
        assert_eq!(near.bounds(), cone.domain(Box2::unbounded()).bounds());
    }

    #[test]
    fn the_domain_about_a_window_beyond_an_end_is_the_whole_domain() {
        let sphere = Surface::Sphere(Sphere::new(axis(), 2.0));
        let beyond = Box2::new(Vec2::new(0.0, 2.0), Vec2::new(1.0, 3.0));
        assert!(sphere.domain(beyond).range.is_empty());
        assert_eq!(sphere.domain_around(beyond), sphere.domain(Box2::unbounded()));
        let inside = Box2::new(Vec2::new(0.0, 0.5), Vec2::new(1.0, 1.0));
        assert_eq!(sphere.domain_around(inside), sphere.domain(inside));
    }

    #[test]
    #[should_panic(expected = "the window of a domain holds a place")]
    fn the_domain_about_an_empty_window_is_a_bug() {
        Surface::Plane(Plane::new(axis())).domain_around(Box2::empty());
    }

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
    fn an_unbounded_end_of_the_fixed_range_gives_no_limit() {
        let open = Box2::new(Vec2::new(0.0, -2.0), Vec2::new(1.0, f64::INFINITY));
        let d = Domain::cut_in_v(open, -1.0, f64::INFINITY, DomainLimit::Pole);
        assert_eq!(d.limit(SurfaceSide::VMin), Some(DomainLimit::Pole));
        assert_eq!(d.limit(SurfaceSide::VMax), None);
        let d = Domain::cut_in_v(Box2::unbounded(), f64::NEG_INFINITY, 1.0, DomainLimit::Pole);
        assert_eq!(d.limit(SurfaceSide::VMin), None);
        assert_eq!(d.limit(SurfaceSide::VMax), Some(DomainLimit::Pole));
    }

    #[test]
    fn a_request_outside_the_range_is_empty() {
        let within = Box2::new(Vec2::new(0.0, 2.0), Vec2::new(1.0, 3.0));
        let d = Domain::cut_in_v(within, -1.0, 1.0, DomainLimit::Pole);
        assert!(d.range.is_empty());
        assert_eq!(d.limit(SurfaceSide::VMax), Some(DomainLimit::Pole));
    }

    #[test]
    fn a_request_of_nothing_is_empty_on_every_kind_of_domain() {
        let knots = KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("one span");
        let points = vec![Vec3::ZERO, Vec3::X];
        let profile = NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular in its range");
        let surfaces = [
            Surface::Plane(Plane::new(axis())),
            Surface::Sphere(Sphere::new(axis(), 2.0)),
            Surface::Cone(Cone::new(axis(), 1.0, PI / 6.0)),
            Surface::Torus(Torus::new(axis(), 1.0, 2.0)),
            Surface::Extrusion(Arc::new(ExtrusionSurface::new(
                Curve::Nurbs(Arc::new(profile)),
                Vec3::Z,
            ))),
        ];
        // Empty in both directions, and in one direction only: the box of the invariant of `Box2` either way.
        let empty_in_v = Box2 {
            min: Vec2::new(0.0, 1.0),
            max: Vec2::new(1.0, 0.0),
        };
        for s in &surfaces {
            for within in [Box2::empty(), empty_in_v] {
                let d = s.domain(within);
                assert!(d.range.is_empty(), "{s} over {within:?}: {d:?}");
                assert_eq!(d.limits, [None; 4], "{s} over {within:?}");
                assert!(s.bounding_box(within).is_empty(), "{s} over {within:?}");
            }
        }
    }

    #[test]
    fn a_curve_defined_everywhere_has_the_whole_request() {
        let d = CurveDomain::unlimited(-1.0, f64::INFINITY);
        assert_eq!(d.range, Some(Range::new(-1.0, f64::INFINITY)));
        assert_eq!((d.start, d.end), (None, None));
        assert_eq!(CurveDomain::unlimited(2.0, 2.0).range, Some(Range::point(2.0)));
    }

    #[test]
    #[should_panic(expected = "a range runs from its start to its end")]
    fn a_request_with_its_ends_past_each_other_is_a_bug() {
        CurveDomain::unlimited(1.0, 0.0);
    }

    #[test]
    fn sides_index_the_limits_in_order() {
        for (i, side) in SurfaceSide::ALL.into_iter().enumerate() {
            assert_eq!(side.index(), i);
        }
    }
}
