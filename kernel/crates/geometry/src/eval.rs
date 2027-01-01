//! The traits every type of geometry implements: [`SurfaceEval`], [`CurveEval`] and [`PCurveEval`], and
//! [`AnalyticSurface`] for the analytic surfaces with a signed distance in closed form.
//!
//! The traits unify the methods that concern a single object. The box of an object is called `bounding_box`, because
//! `box` is a reserved word of the language.

use std::cmp::Ordering;

use pm_numerics::{
    Box2, Box3, Comparison, LINEAR_RESOLUTION, MODEL_SPACING, OrientedBox, PARAMETER_RESOLUTION, Quadrature,
    QuadratureTarget, Range, SolveError, Transform, UpperBound, Vec2, Vec3, binomial, clamp_exact, classify,
    compare_exact, compare_parameters, equal_exact, is_sliver, larger_exact, parameter_resolution_at, parameter_step,
    part_bounds, same_parameter, smaller_exact,
};

use crate::analytic_box::box3;
use crate::approximation::HigherDerivativeBounds;
use crate::bernstein::Patch;
use crate::chart::Chart;
use crate::curve::Curve;
use crate::derivatives::{
    CurveDerivatives, FIFTH_DERIVATIVES, FOURTH_DERIVATIVES, NEXT_DERIVATIVE_ORDER, PCurveDerivatives,
    SurfaceDerivatives,
};
use crate::domain::{CurveDomain, Domain, ParameterAxis};
use crate::normal_cone::NormalCone;
use crate::pcurve::PCurve;
use crate::periodic::representative_from;
use crate::singularity::{Singularity, SingularityKind};
use crate::surface::Surface;

/// The points per span and direction of the grid over which [`SurfaceEval::parameter_scales`] takes the largest
/// values: the two ends and the middle of every span. A span of an analytic surface is a quarter period of an angle,
/// over which a scale changes monotonically or peaks once (a sphere over its equator), so the ends and the middle
/// catch its largest value; three points over the whole region do not (over a whole turn of the tube of a torus from
/// v = −π/2 they lie where the circles about its axis are not curved at all). The scales only shape triangles, so a
/// finer grid would gain little. Depends on nothing else.
pub const SCALE_SAMPLES: usize = 3;

/// The fraction of the way between two parameters of one point at which [`SurfaceEval::is_same_place`] asks whether
/// the surface stays at that point: the golden ratio less one, (√5 − 1) / 2, the number worst approximated by
/// fractions, so that a surface that winds k turns between two places, coming back at every multiple of 1/k of the
/// way, lies there at least 1/(√5 · k) of a turn from the point (Hurwitz). Depends on nothing else.
pub const SAME_PLACE_FRACTION: f64 = 0.618_033_988_749_894_9;

/// How a surface measures along its parameter lines over a region, the largest values over it: in u and in v the
/// length in space of a unit step (|S_u|, |S_v|) and the normal curvature along the line (|L|/E, |N|/G, 0 on a
/// straight line). E.g. on a cylinder of radius r a unit of u is r long with the curvature 1/r, a unit of v 1 long
/// without curvature.
///
/// Invariant: every value is finite and not negative; the lengths are positive. Established by
/// [`SurfaceEval::parameter_scales`].
///
/// # Cost
/// 32 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ParameterScales {
    /// The lengths of a unit step in u and in v.
    pub lengths: Vec2,
    /// The normal curvatures along the u lines and the v lines.
    pub curvatures: Vec2,
}

/// The enclosures of the first order of a surface over a region, as a search that encloses a piece once asks for all of
/// them together ([`SurfaceEval::first_order_enclosures`]): each the value its own method gives.
///
/// Invariant: each field holds what its method gives over the region: `space` [`SurfaceEval::bounding_box`],
/// `oriented` [`SurfaceEval::oriented_box`], `cone` [`SurfaceEval::normal_cone`], `derivatives`
/// [`SurfaceEval::derivative_bounds`]. Established by [`SurfaceEval::first_order_enclosures`].
///
/// # Cost
/// About 220 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FirstOrderEnclosures {
    /// The axis-aligned box of the image.
    pub space: Box3,
    /// The oriented box of the image.
    pub oriented: OrientedBox,
    /// The cone of the normals.
    pub cone: NormalCone,
    /// Bounds of |S_u| and |S_v|; empty where the type proves none.
    pub derivatives: Option<Vec2>,
}

/// The enclosures of [`SurfaceEval::first_order_enclosures`] of `surface` over `region`, each by its own method: the
/// default of the trait.
///
/// # Cost
/// That of the four methods.
pub(crate) fn each_enclosure<S: SurfaceEval + ?Sized>(surface: &S, region: Box2) -> FirstOrderEnclosures {
    FirstOrderEnclosures {
        space: surface.bounding_box(region),
        oriented: surface.oriented_box(region),
        cone: surface.normal_cone(region),
        derivatives: surface.derivative_bounds(region),
    }
}

/// The oriented box of [`SurfaceEval::oriented_box`] of `surface` over `region` with the extents along its axes from
/// `extents_along` (one pair per axis, in their order), for a type that has them at hand from a box it already built.
///
/// # Preconditions
/// Those of [`SurfaceEval::oriented_box`]; `extents_along` gives what [`SurfaceEval::extents_along`] gives.
///
/// # Cost
/// Four evaluations and `extents_along` once.
pub(crate) fn oriented_box_with<S: SurfaceEval + ?Sized>(
    surface: &S,
    region: Box2,
    extents_along: impl FnOnce(&[Vec3]) -> Vec<(f64, f64)>,
) -> OrientedBox {
    assert!(
        region.is_finite() && !region.is_empty(),
        "an oriented box needs a finite region, got {region:?}"
    );
    let (lo, hi) = (region.min, region.max);
    let corners = [lo, Vec2::new(hi.x, lo.y), Vec2::new(lo.x, hi.y), hi].map(|p| surface.eval(p.x, p.y));
    let axes = OrientedBox::quad_axes(corners).unwrap_or([Vec3::X, Vec3::Y, Vec3::Z]);
    let extents = extents_along(&axes);
    // A piece that reaches to infinity (a ray of the extension of a NURBS) has no bounded extent along some
    // direction: the box makes no statement there.
    let range = |(lo, hi): (f64, f64)| {
        if lo.is_finite() && hi.is_finite() {
            Range::new(lo, hi)
        } else {
            Range::new(f64::NEG_INFINITY, f64::INFINITY)
        }
    };
    OrientedBox::new(axes, [0, 1, 2].map(|k| range(extents[k])))
}

/// The points of the grid of [`SurfaceEval::parameter_scales`] along one direction: [`SCALE_SAMPLES`] per span between
/// the boundaries `bounds` of the spans (ascending, at least two), the boundaries included.
///
/// # Cost
/// One allocation of (spans) · ([`SCALE_SAMPLES`] − 1) + 1 numbers.
pub(crate) fn scale_grid(bounds: &[f64]) -> Vec<f64> {
    let mut at: Vec<f64> = bounds
        .windows(2)
        .flat_map(|w| part_bounds(w[0], w[1], SCALE_SAMPLES - 1).take(SCALE_SAMPLES - 1))
        .collect();
    at.push(bounds[bounds.len() - 1]);
    at
}

/// The box of the vectors whose directions lie in `cone` and whose lengths are at most `bound`: per coordinate the
/// range of the unit directions of the cone ([`NormalCone::coordinate_ranges`]) times [0, bound]. The box of the
/// derivatives of a curve that knows only its tangent cone and its derivative bound ([`CurveEval::derivative_box`]); it
/// holds the origin.
///
/// # Parameters
/// - `cone`: the cone of the directions.
/// - `bound`: the largest length; empty where there is none, which gives the whole space.
///
/// # Returns
/// The box, unbounded where `bound` is ∞ or empty.
///
/// # Preconditions
/// `bound`, if given, is not negative and not NaN.
///
/// # Cost
/// That of [`NormalCone::coordinate_ranges`].
pub(crate) fn derivative_box_from(cone: NormalCone, bound: Option<f64>) -> Box3 {
    let speeds = Range::new(0.0, bound.unwrap_or(f64::INFINITY));
    box3(cone.coordinate_ranges().map(|unit| unit.times(speeds)))
}

/// [`SurfaceEval::derivatives_on_grid`] by one call of [`SurfaceEval::derivatives`] per pair, u outer and v inner.
///
/// # Preconditions
/// As for [`SurfaceEval::derivatives_on_grid`].
///
/// # Cost
/// `us.len()` · `vs.len()` evaluations of the derivatives; no allocation.
pub(crate) fn derivatives_point_by_point<S: SurfaceEval + ?Sized>(
    surface: &S,
    us: &[f64],
    vs: &[f64],
    order: usize,
    mut visit: impl FnMut(usize, usize, SurfaceDerivatives),
) {
    for (i, &u) in us.iter().enumerate() {
        for (j, &v) in vs.iter().enumerate() {
            visit(i, j, surface.derivatives(u, v, order));
        }
    }
}

/// A surface (u, v) → (x, y, z).
///
/// Methods with a region have the precondition that the region lies in `domain` (the caller cuts it beforehand) and
/// is not empty.
pub trait SurfaceEval {
    /// The point at (u, v). Defined for every (u, v) in `domain`; in a periodic direction the surface repeats.
    fn eval(&self, u: f64, v: f64) -> Vec3;

    /// The point and every partial derivative up to `order` in one call.
    ///
    /// # Preconditions
    /// `order` ≤ [`crate::MAX_DERIVATIVE_ORDER`].
    fn derivatives(&self, u: f64, v: f64, order: usize) -> SurfaceDerivatives;

    /// The point and its derivatives up to `order` at every pair of the parameters `us` and `vs`: `visit(i, j, d)` with
    /// `d` what [`SurfaceEval::derivatives`] gives at (`us[i]`, `vs[j]`), to the bit, each pair once, in no order a
    /// caller may rely on. By default one call of [`SurfaceEval::derivatives`] per pair; a type whose points share
    /// work along the lines of a grid shares it ([`NurbsSurface::grid`](crate::NurbsSurface::grid)).
    ///
    /// # Parameters
    /// - `us`: the parameters in u of the grid.
    /// - `vs`: the parameters in v of the grid.
    /// - `order`: the highest order of the derivatives asked.
    /// - `visit`: called with the index in `us`, the index in `vs` and the derivatives at that pair.
    ///
    /// # Preconditions
    /// Every pair lies in `domain`; `order` ≤ [`crate::MAX_DERIVATIVE_ORDER`].
    ///
    /// # Cost
    /// At most `us.len()` · `vs.len()` evaluations of the derivatives; no allocation by default.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{KnotVector, NurbsSurface, SurfaceEval};
    /// use pm_numerics::Vec3;
    ///
    /// // The bilinear patch (u, v, u · v) over [0, 1]²: at (0.5, 0.25) S_u = (1, 0, v) = (1, 0, 0.25).
    /// let knots = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("knots"));
    /// let corner = |u: f64, v: f64| Vec3::new(u, v, u * v);
    /// let points = vec![corner(0.0, 0.0), corner(0.0, 1.0), corner(1.0, 0.0), corner(1.0, 1.0)];
    /// let patch = NurbsSurface::new(Arc::clone(&knots), knots, points, Vec::new()).expect("a patch");
    /// let (us, vs) = ([0.0, 0.5, 1.0], [0.25, 0.75]);
    /// let mut visited = 0;
    /// patch.derivatives_on_grid(&us, &vs, 1, |i, j, at| {
    ///     // Every point is the single evaluation at its pair, to the bit.
    ///     assert_eq!(at, patch.derivatives(us[i], vs[j], 1));
    ///     visited += 1;
    /// });
    /// assert_eq!(visited, 6);
    /// let at = patch.derivatives(0.5, 0.25, 1);
    /// assert!(at.at(1, 0).dist(Vec3::new(1.0, 0.0, 0.25)) < 1e-15);
    /// ```
    fn derivatives_on_grid(
        &self,
        us: &[f64],
        vs: &[f64],
        order: usize,
        visit: impl FnMut(usize, usize, SurfaceDerivatives),
    ) {
        derivatives_point_by_point(self, us, vs, order, visit);
    }

    /// The unit normal in the direction S_u × S_v; at a pole the limit.
    ///
    /// # Preconditions
    /// The surface is regular at (u, v) or has a pole there: it does not fold there ([`crate::Surface::can_fold`]).
    fn normal(&self, u: f64, v: f64) -> Vec3;

    /// [`SurfaceEval::normal`] where the surface has one; empty on a fold ([`crate::Surface::can_fold`]), where S_u ×
    /// S_v vanishes off a pole and turns over. For whoever asks at a place that nobody has shown to be regular, such as
    /// the first guess of a search.
    ///
    /// # Cost
    /// That of [`SurfaceEval::normal`].
    fn normal_off_folds(&self, u: f64, v: f64) -> Option<Vec3> {
        Some(self.normal(u, v))
    }

    /// The area of the surface per area of the parameter plane at (u, v): |S_u × S_v| where the surface is regular. A
    /// type that continues beyond a fold (a [`crate::BlendSurface`]) continues the density smoothly there, negative
    /// behind the fold, where the norm has a kink.
    ///
    /// # Cost
    /// First derivatives of the surface.
    fn area_density(&self, u: f64, v: f64) -> f64 {
        self.derivatives_and_area_density(u, v).1
    }

    /// The first derivatives at (u, v) ([`SurfaceEval::derivatives`] of the order 1) and the area density there
    /// ([`SurfaceEval::area_density`]), the same values as those two give, from one evaluation: for a caller that needs
    /// both (an integral of the area beside one of the area vector). By default |S_u × S_v| of the derivatives; a type
    /// whose density is not that norm everywhere (one that continues beyond a fold) computes its own from what it
    /// evaluated for the derivatives.
    ///
    /// # Cost
    /// First derivatives of the surface and a cross product.
    fn derivatives_and_area_density(&self, u: f64, v: f64) -> (SurfaceDerivatives, f64) {
        let d = self.derivatives(u, v, 1);
        let density = d.at(1, 0).cross(d.at(0, 1)).length();
        (d, density)
    }

    /// The period in u and in v; empty where the direction is not periodic.
    fn periods(&self) -> (Option<f64>, Option<f64>);

    /// True if the surface is periodic in u or in v.
    fn is_periodic(&self) -> bool {
        let (pu, pv) = self.periods();
        pu.is_some() || pv.is_some()
    }

    /// True if the surface is periodic in u and in v, e.g. a ring torus: a face on it may have no boundary at all.
    fn is_doubly_periodic(&self) -> bool {
        let (pu, pv) = self.periods();
        pu.is_some() && pv.is_some()
    }

    /// `uv` with each periodic direction unrolled to the representative nearest to `near` ([`crate::unroll`]); a
    /// direction that is not periodic stays as it is. A straight line between two points of the parameter plane is
    /// the short way between them only after this: on a sphere, u = 5.547 and u = −0.735 lie 0.001 apart across the
    /// seam, not 6.28.
    ///
    /// # Preconditions
    /// `uv` and `near` are finite.
    ///
    /// # Cost
    /// O(1).
    fn unrolled(&self, uv: Vec2, near: Vec2) -> Vec2 {
        let (pu, pv) = self.periods();
        let along = |x: f64, near: f64, period: Option<f64>| period.map_or(x, |p| crate::unroll(x, near, p));
        Vec2::new(along(uv.x, near.x, pu), along(uv.y, near.y, pv))
    }

    /// Whether the region `region` of the parameter plane holds the place `uv` in some turn of the surface: the
    /// representative of `uv` nearest to the middle of the region lies in it ([`SurfaceEval::unrolled`]). In a
    /// direction in which the region covers a period ([`crate::covers_period`]) it holds every place, also one that
    /// lies half a period from its middle, whose representative the rounding of the whole periods may put a little
    /// beyond either end.
    ///
    /// # Preconditions
    /// `region` is not empty, and `uv` and the middle of `region` are finite.
    ///
    /// # Cost
    /// O(1).
    fn region_holds(&self, region: Box2, uv: Vec2) -> bool {
        let (pu, pv) = self.periods();
        let open = Box2::unbounded();
        // The ends of the region along one direction, or no ends where it covers a period that way.
        let ends = |lo: f64, hi: f64, period: Option<f64>, unbounded: (f64, f64)| {
            if period.is_some_and(|p| crate::covers_period(lo, hi, p)) {
                unbounded
            } else {
                (lo, hi)
            }
        };
        let (u0, u1) = ends(region.min.x, region.max.x, pu, (open.min.x, open.max.x));
        let (v0, v1) = ends(region.min.y, region.max.y, pv, (open.min.y, open.max.y));
        Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1)).contains(self.unrolled(uv, region.center()))
    }

    /// `pcurve` moved by whole periods of the surface so that at its parameter `t` it lies at the representative of
    /// that place nearest to `near` ([`SurfaceEval::unrolled`]): the same curve on the surface, laid where another
    /// curve lies there, e.g. a continuation laid where the curve of a lane lies after the alignment of its loop moved
    /// it, or the curve of a lane compared with that of another piece of its edge. The shift is a whole number of
    /// periods exactly, so that a curve moved so by the alignment of a loop is equal to the one moved back. Itself
    /// where no period is crossed.
    ///
    /// # Preconditions
    /// t lies in the domain of `pcurve`; `near` is finite.
    ///
    /// # Cost
    /// One evaluation of the curve; where a period is crossed, a copy of the curve moved.
    fn unrolled_pcurve(&self, pcurve: &PCurve, t: f64, near: Vec2) -> PCurve {
        let at = pcurve.eval(t);
        let (pu, pv) = self.periods();
        let turns =
            |x: f64, near: f64, period: Option<f64>| period.map_or(0.0, |p| p * crate::periods_between(x, near, p));
        let by = Vec2::new(turns(at.x, near.x, pu), turns(at.y, near.y, pv));
        if equal_exact(
            &by,
            &Vec2::ZERO,
            "a shift by whole periods, exactly 0 where none is crossed",
        ) {
            pcurve.clone()
        } else {
            pcurve.shifted(by)
        }
    }

    /// True if the parameters `a` and `b`, whose points coincide, are one place of the surface and not two: the point
    /// at the fraction [`SAME_PLACE_FRACTION`] of the way from `a` to `b` in the parameter plane (`b` unrolled next to
    /// `a`, [`SurfaceEval::unrolled`]) lies within `reach` of the point at `a`. A surface may reach one point from two
    /// places that are no period apart, e.g. the side of a profile twisted around a closed path onto the side of its
    /// neighbour, which meets itself along its rims, or a closed spline that is not periodic, and so does a surface that
    /// runs on beyond a closed curve it does not take for periodic (a blend along a closed curve of an intersection, a
    /// guided loft of half circles, over more than one turn of it). Between two such places it leaves the point by the
    /// width of what lies between them; at a pole, where one point has many parameters, it stays there, and next to a
    /// point the point on the way lies within the distance.
    ///
    /// # Preconditions
    /// `a` and `b` are finite and lie in the domain; their points coincide within `reach`; and the surface does not
    /// come back to that point at the fraction of the way between them, as between two places of the boundary of a
    /// face, whose interior the surface reaches once. Otherwise two places count as one.
    ///
    /// # Cost
    /// Two evaluations.
    fn is_same_place(&self, a: Vec2, b: Vec2, reach: f64) -> bool {
        let on_the_way = a + (self.unrolled(b, a) - a) * SAME_PLACE_FRACTION;
        self.eval(on_the_way.x, on_the_way.y)
            .coincides(self.eval(a.x, a.y), reach)
    }

    /// The part of `within` in which the surface is defined and regular, with the reason at each side where it ends.
    /// For the whole range: `within` unbounded. An empty `within` has an empty range and no limits: nothing was asked,
    /// so no side ends for a reason of the surface.
    fn domain(&self, within: Box2) -> Domain;

    /// A box in space that surely contains the image of `region`: conservative and deterministic. On a [`Surface`]
    /// the box of an empty region is empty; a type is only asked for one that is not.
    fn bounding_box(&self, region: Box2) -> Box3;

    /// As [`SurfaceEval::bounding_box`], for telling whether the image of `region` lies within the linear resolution
    /// of something: the box of a type that grows its box by that resolution is here grown by the rounding of its
    /// coordinates only. A type without such a growth, and one that is built from the boxes of its curves, gives its
    /// bounding box.
    ///
    /// # Cost
    /// That of [`SurfaceEval::bounding_box`].
    fn tight_box(&self, region: Box2) -> Box3 {
        self.bounding_box(region)
    }

    /// A cone that surely contains every normal over `region`: conservative and deterministic. Over a region of no
    /// width in one direction, a line of the parameter plane along which an edge of a face runs, it holds the normals
    /// along that line, as wide as over a region of the smallest width; and where the surface is regular it narrows
    /// with the region, its half angle of the order of the size of the region over the least |S_u × S_v| in it. No
    /// statement ([`NormalCone::all`]) only where no cone holds the normals. A type whose cone did not narrow would
    /// lead every search that halves a region by it (the check for folds, the exclusion of regions in an
    /// intersection) down to its smallest cells.
    fn normal_cone(&self, region: Box2) -> NormalCone;

    /// A range [lo, hi] that surely contains d · S(u, v) for every (u, v) of `region`: conservative and
    /// deterministic. Tighter than the bounding box along a direction that is not an axis, where a type has its hull
    /// (the control points of a NURBS or of the fit of a blend); otherwise that of the bounding box. For the
    /// separating directions of the subdivision of an intersection, along which two surfaces side by side part long
    /// before their boxes do.
    ///
    /// # Preconditions
    /// `region` is not empty.
    ///
    /// # Cost
    /// As [`SurfaceEval::bounding_box`].
    fn extent_along(&self, region: Box2, d: Vec3) -> (f64, f64) {
        self.bounding_box(region).extent_along(d)
    }

    /// [`SurfaceEval::extent_along`] for each of `ds`, in their order, the same values: a type whose extents come from
    /// its hull builds the hull once for all directions. For the separating directions of the subdivision of an
    /// intersection, which tries six of them per pair of pieces.
    ///
    /// # Preconditions
    /// `region` is not empty.
    ///
    /// # Cost
    /// As [`SurfaceEval::extent_along`] per direction; for a type with a hull that of one, plus a scalar product per
    /// point of the hull and direction.
    fn extents_along(&self, region: Box2, ds: &[Vec3]) -> Vec<(f64, f64)> {
        ds.iter().map(|&d| self.extent_along(region, d)).collect()
    }

    /// An oriented box that surely contains the image of `region`, conservative and deterministic: the fast oriented
    /// box of Li et al. (2026). Its axes are the frame of the four corners of the region ([`OrientedBox::quad_axes`]),
    /// the axes of space where the corners give none (the region collapsed along u, e.g. at a pole on both sides), and
    /// its ranges the extents along them ([`SurfaceEval::extents_along`], over the hull where a type has one; the whole
    /// line where an extent is unbounded). Tighter
    /// than the bounding box wherever the piece lies oblique to the axes of space, e.g. two surfaces side by side with
    /// parallel normals part along the normal of the frame long before their boxes do.
    ///
    /// # Preconditions
    /// `region` is finite and not empty.
    ///
    /// # Cost
    /// Four evaluations and [`SurfaceEval::extents_along`] along three directions.
    fn oriented_box(&self, region: Box2) -> OrientedBox {
        oriented_box_with(self, region, |axes| self.extents_along(region, axes))
    }

    /// The box, the oriented box, the normal cone and the bounds of the first derivatives over `region` together, each
    /// the same value as its own method gives ([`FirstOrderEnclosures`]): for a search that encloses each piece of a
    /// surface once with all of them (the nodes of a bounding volume hierarchy), where a type whose enclosures share
    /// their work (a guided loft, whose box, cone and bounds come from the same interval arithmetic of its map) does it
    /// once. By default each method on its own.
    ///
    /// # Preconditions
    /// Those of each method: `region` is finite, not empty and lies in the domain.
    ///
    /// # Cost
    /// At most that of the four methods; a type that shares their work less.
    fn first_order_enclosures(&self, region: Box2) -> FirstOrderEnclosures {
        each_enclosure(self, region)
    }

    /// The boundaries of the spans in u and in v that meet `region`, ascending, with the edges of `region`.
    ///
    /// # Preconditions
    /// `region` is bounded in every direction whose spans are angles.
    fn spans(&self, region: Box2) -> (Vec<f64>, Vec<f64>);

    /// Partition `region` by [`SurfaceEval::spans`] in the order of
    /// [`SurfaceEval::span_boxes`]. A single parameter in either direction
    /// gives one interval of zero width there.
    ///
    /// # Preconditions
    /// Those of [`SurfaceEval::spans`].
    ///
    /// # Cost
    /// Stores the two lists of boundaries. O(1) per rectangle.
    fn span_regions(&self, region: Box2) -> impl ExactSizeIterator<Item = Box2> {
        let (us, vs) = self.spans(region);
        let nu = (us.len() - 1).max(1);
        let nv = (vs.len() - 1).max(1);
        (0..nu * nv).map(move |k| {
            let (i, j) = (k / nv, k % nv);
            Box2::new(
                Vec2::new(us[i], vs[j]),
                Vec2::new(us[(i + 1).min(us.len() - 1)], vs[(j + 1).min(vs.len() - 1)]),
            )
        })
    }

    /// The boxes of the span areas of `region`: per pair of neighbouring boundaries of [`SurfaceEval::spans`] in u, and
    /// within it in v, the box of that area, as [`SurfaceEval::bounding_box`] gives it; for a range of one value in a
    /// direction the one area of no width there. For the general projection, which visits the areas nearest first.
    ///
    /// # Preconditions
    /// Those of [`SurfaceEval::spans`].
    ///
    /// # Cost
    /// A box per area; a type that builds its boxes from patches over its spans builds them once.
    fn span_boxes(&self, region: Box2) -> Vec<Box3> {
        self.span_regions(region)
            .map(|piece| self.bounding_box(piece))
            .collect()
    }

    /// Bounds of |S_u| and of |S_v| over `region`: conservative and deterministic, in closed form for the analytic
    /// types and from the coefficients of the pieces in Bernstein form for the others. For the Lipschitz constant
    /// ([`SurfaceEval::lipschitz`]) with which a search excludes the cells of the parameter plane in which a function
    /// of the surface (e.g. its distance from another) cannot vanish. A bound is ∞ where the derivative grows without
    /// bound over the region (a cone towards v = ∞, a ray of the extension of a NURBS across its direction) and where
    /// pieces without width in a direction carry no derivative across it (see each type). Empty where the type has no
    /// bound it can prove.
    ///
    /// # Preconditions
    /// `region` lies in the domain and is not empty.
    ///
    /// # Cost
    /// O(1) for the analytic types; for the others one pass over the pieces of `region`, as for the bounding box.
    fn derivative_bounds(&self, region: Box2) -> Option<Vec2>;

    /// A Lipschitz constant of S over `region` in the euclidean distance of the parameter plane, √(L_u² + L_v²) of the
    /// bounds of [`SurfaceEval::derivative_bounds`]: |S(p) − S(q)| ≤ L · |p − q| for all p, q of the region, and so the
    /// same for every function of S that changes by at most as much as S, e.g. the distance from a fixed point.
    ///
    /// Proof: the region is a rectangle, so it holds the segment from p to q, and by the mean value theorem in its
    /// integral form S(q) − S(p) = ∫₀¹ (S_u · Δu + S_v · Δv) dτ along it. Hence |S(q) − S(p)| ≤ L_u · |Δu| + L_v ·
    /// |Δv| ≤ √(L_u² + L_v²) · √(Δu² + Δv²) by the inequality of Cauchy and Schwarz.
    ///
    /// # Preconditions
    /// Those of [`SurfaceEval::derivative_bounds`].
    ///
    /// # Cost
    /// That of [`SurfaceEval::derivative_bounds`] and a square root.
    fn lipschitz(&self, region: Box2) -> Option<f64> {
        self.derivative_bounds(region).map(Vec2::length)
    }

    /// The parameter line through `at`: for `axis` U the u line (v = `at`, parameter u), for V the v line (u = `at`,
    /// parameter v), as a curve with the parameter of the surface: the curve at s is the surface there, within the
    /// linear resolution. A type whose line is a curve of a simpler type only within the accuracy of its fit gives that
    /// type, e.g. the cross section of a blend surface as a circle, so that intersections and projections take its
    /// closed forms. Empty where the line contracts to a point within the linear resolution (a pole). For the rims of
    /// pieces of a surface, e.g. where the start points of an intersection are searched.
    ///
    /// # Preconditions
    /// `at` lies in the domain.
    fn parameter_line(&self, axis: ParameterAxis, at: f64) -> Option<Curve>;

    /// The parameter lines along which the surface is not regular or not smooth and whose value lies in `region`
    /// ([`Singularity`]), as its definition names them, in the canonical order (u lines first, then by their value):
    /// its poles and apexes, the seams of its periodic directions, and the lines across which a derivative may jump
    /// (the knots of a NURBS, the joins of the pieces of a fit, of a loft, of a guide or a spine). None for a surface
    /// that is regular and smooth over `region` without a seam in it. The one source of these lines: whoever needs a
    /// pole, a seam or a joint asks here instead of evaluating the surface.
    ///
    /// # Preconditions
    /// `region` is finite and not empty.
    ///
    /// # Cost
    /// O(lines in `region`) after what the type needs to know its pieces there (the knots of a NURBS, the spans of its
    /// parts); one allocation.
    fn singularities(&self, region: Box2) -> Vec<Singularity>;

    /// The region over which bounds of the derivatives of the surface are asked for a curve on it whose box in the
    /// parameter plane is `region`: the box itself where it is wider than the parameter resolution in both directions
    /// ([`same_parameter`] of its ends); for a parameter line, whose box lies within the resolution across, the box
    /// widened across to the width of its length (to the width of the box across where that is larger, so that the
    /// box lies in its region), but to one side only: into the domain of the surface, and not over a line across
    /// which a derivative may jump or that contracts to a point ([`SurfaceEval::singularities`], a seam does not
    /// count), where it stops. Such a line within the parameter
    /// resolution of the line is the line's own and stops neither side; beyond it, it leaves room. The region lies in
    /// the domain: a line within the parameter resolution of the end of the domain lies on that end, and the region
    /// starts there. Of the two sides the one that reaches the whole width, the side of rising parameter where both
    /// do; where neither does, the one that reaches farther as computed (a tie within the rounding takes the rising
    /// side; either holds).
    ///
    /// Why one side holds: the bounds of a surface over a region hold at every point of it, and every region that
    /// holds the line holds its points, so the bounds over the region on either side hold along the line. Widened over
    /// both sides, the region of a line that lies on a joint (the rims of faces lie on knots, on the joins of the
    /// pieces of a fit, on the nodes of a loft or on the guides of a guided loft) reaches across the joint, where the
    /// higher derivatives may jump and their bounds are ∞; on one side they are those of one piece.
    ///
    /// # Returns
    /// The region, or why there is none ([`NoRegion`]).
    ///
    /// # Errors
    /// [`NoRegion::Point`] where the box lies within the parameter resolution in both directions, or where it is a
    /// line whose widening lies within the parameter resolution at its place across (a line that short is a point
    /// there: its region would have no width by the same rule);
    /// [`NoRegion::BeyondDomain`] where the line lies outside the domain beyond the parameter resolution or neither
    /// side has room in the domain.
    ///
    /// # Preconditions
    /// `region` is finite and not empty.
    ///
    /// # Cost
    /// Where the box has no width across: one domain and the singular lines of the surface over the widened box (one
    /// allocation), for the side of falling parameter again where the rising side does not reach the whole width.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Plane, Surface, SurfaceEval};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// let plane = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")));
    /// // The u line at v = 1 from u = 0 to 2: widened by its length to the side of rising v.
    /// let line = Box2::new(Vec2::new(0.0, 1.0), Vec2::new(2.0, 1.0));
    /// assert_eq!(plane.region_about_line(line), Ok(Box2::new(Vec2::new(0.0, 1.0), Vec2::new(2.0, 3.0))));
    /// ```
    fn region_about_line(&self, region: Box2) -> Result<Box2, NoRegion> {
        // A direction in which the box lies within the parameter resolution, the rule of every parameter.
        let flat = |axis: usize| same_parameter(region.min.component(axis), region.max.component(axis));
        let across = match (flat(0), flat(1)) {
            (false, false) => return Ok(region),
            (true, true) => return Err(NoRegion::Point),
            (true, false) => 0,
            (false, true) => 1,
        };
        let width = region.max.component(1 - across) - region.min.component(1 - across);
        let axis = if across == 0 {
            ParameterAxis::V
        } else {
            ParameterAxis::U
        };
        let thickness = region.max.component(across) - region.min.component(across);
        let reach = larger_exact(
            width,
            thickness,
            "the length of the line and the width of its box across, the region holds both",
        );
        // A property of the line, decided once for both sides: a widening within the parameter resolution at its place
        // across (the end of its box farther from 0, where the resolution is coarser) is none, and the line a point.
        let place = larger_exact(
            region.min.component(across).abs(),
            region.max.component(across).abs(),
            "the magnitudes of the ends of the box across, the larger of which sets the resolution",
        );
        match classify(reach, parameter_resolution_at(place)) {
            Comparison::Less | Comparison::Within => return Err(NoRegion::Point),
            Comparison::Greater => {}
        }
        let with_across = |lo: f64, hi: f64| {
            let (mut min, mut max) = (region.min, region.max);
            match across {
                0 => (min.x, max.x) = (lo, hi),
                _ => (min.y, max.y) = (lo, hi),
            }
            Box2::new(min, max)
        };
        // One side, to rising (`up`) or falling parameter: from the end of the box on that side's back, clamped into
        // the domain, to where the region stops (its width, the end of the domain or the first line across which a
        // derivative may jump, whichever comes first), and whether it reaches the whole width; or why it has no room.
        let side = |up: bool| -> Result<(Box2, bool), NoRegion> {
            let at = if up {
                region.min.component(across)
            } else {
                region.max.component(across)
            };
            let far = if up { at + reach } else { at - reach };
            let candidate = if up { with_across(at, far) } else { with_across(far, at) };
            let domain = self.domain(candidate).range;
            if domain.is_empty() {
                return Err(NoRegion::BeyondDomain);
            }
            let (lo, hi) = (domain.min.component(across), domain.max.component(across));
            // The line in the domain within the parameter resolution; within it, on its end.
            let not_beyond = |a: f64, b: f64| match compare_parameters(a, b) {
                Comparison::Less | Comparison::Within => true,
                Comparison::Greater => false,
            };
            if !(not_beyond(lo, at) && not_beyond(at, hi)) {
                return Err(NoRegion::BeyondDomain);
            }
            let start = clamp_exact(
                at,
                lo,
                hi,
                "a line within the parameter resolution of an end of the domain lies on it: the region starts in it",
            );
            let mut end = if up {
                smaller_exact(
                    hi,
                    far,
                    "the end of the domain and of the widening, both bounds of the region",
                )
            } else {
                larger_exact(
                    lo,
                    far,
                    "the end of the domain and of the widening, both bounds of the region",
                )
            };
            // The order of a line beyond this one, and of one before the end, on this side.
            let (outward, inward) = if up {
                (Comparison::Greater, Ordering::Less)
            } else {
                (Comparison::Less, Ordering::Greater)
            };
            for line in self.singularities(candidate) {
                if line.axis != axis || line.kind == SingularityKind::Seam {
                    continue;
                }
                // A line within the parameter resolution of this one is the line's own; beyond it and before the end
                // it stops the region there, which leaves room.
                let beyond = compare_parameters(line.at, at) == outward;
                let before = compare_exact(
                    line.at,
                    end,
                    "a singular line against the end of the region, both bounds",
                ) == inward;
                if beyond && before {
                    end = line.at;
                }
            }
            // Only the end of the domain can leave no room: a joint stops the side beyond the resolution of the line.
            if compare_exact(end, start, "the ends of the region, both bounds") != inward.reverse() {
                return Err(NoRegion::BeyondDomain);
            }
            let whole = equal_exact(
                &end,
                &far,
                "the end of the region against the end of the widening: all or less",
            );
            Ok((
                if up {
                    with_across(start, end)
                } else {
                    with_across(end, start)
                },
                whole,
            ))
        };
        let rising = side(true);
        if let Ok((r, true)) = rising {
            return Ok(r);
        }
        let falling = side(false);
        let extent = |r: &Box2| r.max.component(across) - r.min.component(across);
        match (rising, falling) {
            (_, Ok((f, true))) => Ok(f),
            (Ok((r, _)), Ok((f, _))) => Ok(
                // Both cut short: the farther as computed; a tie takes the rising side.
                match compare_exact(
                    extent(&r),
                    extent(&f),
                    "the reaches of two cut sides as computed, either holds",
                ) {
                    Ordering::Less => f,
                    Ordering::Equal | Ordering::Greater => r,
                },
            ),
            (Ok((r, _)), Err(_)) => Ok(r),
            (Err(_), Ok((f, _))) => Ok(f),
            (Err(reason), Err(_)) => Err(reason),
        }
    }

    /// The poles of the surface over its whole domain, the lines that contract to one point ([`Singularity`] of the
    /// kind [`crate::SingularityKind::Pole`]), in the canonical order: at most one per side of its domain, a fixed
    /// list of its definition. The poles [`SurfaceEval::singularities`] names over a region are those of this list
    /// whose value lies in it; for the questions about poles at single points (the vertices of a face, the corners of
    /// a sheet), which need no region.
    ///
    /// # Cost
    /// O(1); an allocation only where there is a pole.
    fn poles(&self) -> Vec<Singularity>;

    /// The widths in u and in v of the span that contains (u, v), as [`SurfaceEval::spans`] divides the surface; ∞
    /// in a direction with a single span. For bounding the steps of algorithms that must not jump over a span, without
    /// allocating.
    fn span_widths(&self, u: f64, v: f64) -> Vec2;

    /// How the surface measures along its parameter lines over `region`: the largest lengths of a unit step and normal
    /// curvatures at the points of a grid over its spans ([`SurfaceEval::spans`]), [`SCALE_SAMPLES`] per span and
    /// direction, the corners and the middles included. E.g. for a triangulation in the parameter plane whose triangles
    /// shall be well shaped for the surface. Exact where the values are constant (a plane, a cylinder, an extrusion of
    /// a line).
    ///
    /// The largest, not a mean, where the values vary (a cone, a sphere, a torus, a NURBS surface): where the surface
    /// narrows, e.g. towards a pole, a mean would make that direction shorter than it is over most of the region, and a
    /// triangle with a corner on the pole would reach far along it and face against the surface. A point where the
    /// surface has no normal (a pole: a parameter line through it shorter than the linear resolution over the region)
    /// gives no curvature.
    ///
    /// # Preconditions
    /// `region` is bounded and lies in the domain; the surface is regular at one of the points of the grid at least
    /// (so both lengths are positive), as at an inner point of every face.
    ///
    /// # Cost
    /// About ((spans in u) · ([`SCALE_SAMPLES`] − 1) + 1) · ((spans in v) · ([`SCALE_SAMPLES`] − 1) + 1) evaluations
    /// of the second derivatives; two allocations for the spans and two for the grid.
    fn parameter_scales(&self, region: Box2) -> ParameterScales {
        let (us, vs) = self.spans(region);
        let (us, vs) = (scale_grid(&us), scale_grid(&vs));
        let mut lengths = Vec2::ZERO;
        let mut curvatures = Vec2::ZERO;
        let width = region.max - region.min;
        // The largest values over the grid, the same in whichever order its points come.
        self.derivatives_on_grid(&us, &vs, 2, |_, _, d| {
            let (su, sv) = (d.at(1, 0).length(), d.at(0, 1).length());
            lengths = Vec2::new(
                larger_exact(
                    lengths.x,
                    su,
                    "lengths over one grid, the largest of which measures it; a tie changes nothing",
                ),
                larger_exact(
                    lengths.y,
                    sv,
                    "lengths over one grid, the largest of which measures it; a tie changes nothing",
                ),
            );
            // A pole: a parameter line through the point contracts to it within the linear resolution over the
            // region. E or G is zero there only up to rounding, and L / E of a pole whose surface meets the axis at an
            // angle (an apple, a cone) is rounding over rounding, unbounded. A length is not negative, so `Less` does
            // not occur.
            let contracts = |length: f64| match classify(length, LINEAR_RESOLUTION) {
                Comparison::Less | Comparison::Within => true,
                Comparison::Greater => false,
            };
            if contracts(su * width.x) || contracts(sv * width.y) {
                return;
            }
            if let Some(forms) = d.fundamental_forms() {
                curvatures.x = larger_exact(
                    curvatures.x,
                    forms.l.abs() / forms.e,
                    "curvatures over one grid, the largest of which measures it; a tie changes nothing",
                );
                curvatures.y = larger_exact(
                    curvatures.y,
                    forms.n.abs() / forms.g,
                    "curvatures over one grid, the largest of which measures it; a tie changes nothing",
                );
            }
        });
        assert!(
            compare_exact(lengths.x, 0.0, "lengths as computed, checked as the precondition") == Ordering::Greater
                && compare_exact(lengths.y, 0.0, "lengths as computed, checked as the precondition")
                    == Ordering::Greater,
            "the surface is regular somewhere in {region:?}, got the lengths {lengths:?}"
        );
        ParameterScales { lengths, curvatures }
    }

    /// The conformal chart of the surface over `region` (see [`Chart::conformal`]), the lengths of a unit step along
    /// u and v each taken at least as its component of `least`, fitted over a grid of `pieces[0]` pieces along u and
    /// `pieces[1]` along v: e.g. for a triangulation whose triangles shall be shaped as on the surface, with a piece
    /// per triangle across the region. Where the lengths of a unit step depend on one coordinate only
    /// ([`SurfaceEval::lengths_depend_on`]), the chart of the finest grid from the lengths along that coordinate
    /// ([`Chart::conformal_along`]), whatever `pieces`: its grid is one line of values.
    ///
    /// # Preconditions
    /// As for [`Chart::conformal`]; `region` lies in the domain.
    ///
    /// # Cost
    /// (`pieces[0]` + 1) · (`pieces[1]` + 1) evaluations of the first derivatives on grids
    /// ([`SurfaceEval::derivatives_on_grid`]); [`CHART_PIECES`](crate::CHART_PIECES) + 1 where the lengths depend on
    /// one coordinate only.
    fn conformal_chart(&self, region: Box2, least: Vec2, pieces: [usize; 2]) -> Chart {
        let lengths = |d: &SurfaceDerivatives| (d.at(1, 0).length(), d.at(0, 1).length());
        match self.lengths_depend_on() {
            Some(ParameterAxis::U) => Chart::conformal_along(region, least, ParameterAxis::U, |u| {
                lengths(&self.derivatives(u, region.min.y, 1))
            }),
            Some(ParameterAxis::V) => Chart::conformal_along(region, least, ParameterAxis::V, |v| {
                lengths(&self.derivatives(region.min.x, v, 1))
            }),
            None => Chart::conformal(region, least, pieces, |us, vs, out| {
                self.derivatives_on_grid(us, vs, 1, |i, j, d| out[i * vs.len() + j] = lengths(&d));
            }),
        }
    }

    /// The coordinate on which alone the lengths of a unit step |S_u| and |S_v| depend, if there is one: v on a
    /// surface of revolution with u the angle (a cone, a sphere, a torus), u on an extrusion, and either where they are
    /// constant (a plane, a cylinder: v). None where they depend on both or that is not known (the default). A property
    /// of the type of the surface, for [`SurfaceEval::conformal_chart`].
    fn lengths_depend_on(&self) -> Option<ParameterAxis> {
        None
    }

    /// True if the parameter lines over `region` are lines of curvature: S_u and S_v perpendicular (F = 0) and the
    /// mixed second derivative without a normal part (M = 0), so that the normal curvatures along the parameter lines
    /// ([`SurfaceEval::parameter_scales`]) are the principal curvatures and bound the normal curvature in every
    /// direction. A step along u may then follow the curvature of the u lines alone, and one along v that of the v
    /// lines, e.g. a triangle along the axis of a cylinder as long as the face. False where that is not so or not
    /// known (the default).
    ///
    /// # Preconditions
    /// `region` lies in the domain.
    fn has_principal_parameter_lines(&self, _region: Box2) -> bool {
        false
    }

    /// The region in which the whole surface appears once: per periodic direction one period [0, P], in the others
    /// the range of `within`; cut to the domain (e.g. a sphere ends at its poles). For drawing or bounding a surface
    /// without a face, with `within` unbounded or a window.
    ///
    /// # Preconditions
    /// `within` is not empty.
    ///
    /// # Cost
    /// One call of `domain`.
    fn principal_region(&self, within: Box2) -> Box2 {
        let (pu, pv) = self.periods();
        let (u0, u1) = pu.map_or((within.min.x, within.max.x), |p| (0.0, p));
        let (v0, v1) = pv.map_or((within.min.y, within.max.y), |p| (0.0, p));
        self.domain(Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1))).range
    }

    /// The region of the parameter plane that the definition of a surface without an inverse in closed form gives:
    /// what a search for the nearest point covers where it has no start value, and beyond which the surface has no
    /// points of its own. A NURBS surface the range of its knots, a loft its sections and nodes, one along guides as
    /// far as these are defined, a blend the range of its data, an extrusion and a sweep the ranges of their curves
    /// ([`crate::Curve::defined_range`]). Empty (the default) for a surface with an inverse in closed form, which is
    /// searched as a whole without bounds.
    ///
    /// # Cost
    /// O(1) or a call of `domain`.
    fn defined_region(&self) -> Option<Box2> {
        None
    }

    /// The region of a search about the box `about` of the parameter plane, e.g. the box of a curve on the surface:
    /// the same part of the surface, where a face on it would have its range. Per periodic direction the range of
    /// `about` moved by whole periods so that it begins in [0, P), and one period [0, P] where `about` is as wide as
    /// the period or wider (within the parameter resolution) or unbounded; in the others the range of `about`; cut
    /// to the domain. Against [`SurfaceEval::principal_region`] it keeps to the part asked about in a periodic
    /// direction too: a search over a whole period follows every curve it finds around the surface.
    ///
    /// # Parameters
    /// - `about`: the box the search is about, in any representation of the periodic directions; a side may be
    ///   unbounded.
    ///
    /// # Returns
    /// The region, with every bounded periodic range beginning in [0, P).
    ///
    /// # Preconditions
    /// `about` is not empty.
    ///
    /// # Cost
    /// One call of `domain`.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Cylinder, Frame, SurfaceEval};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    /// use std::f64::consts::TAU;
    ///
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let cylinder = Cylinder::new(frame, 2.0);
    /// // A box across the seam, as a curve unrolled from u = −0.2 to 0.3 has it, between the heights 1 and 4.
    /// let region = cylinder.region_about(Box2::new(Vec2::new(-0.2, 1.0), Vec2::new(0.3, 4.0)));
    /// assert!((region.min.x - (TAU - 0.2)).abs() < 1e-12 && (region.max.x - (TAU + 0.3)).abs() < 1e-12);
    /// assert_eq!((region.min.y, region.max.y), (1.0, 4.0));
    /// // A box all the way round is one period.
    /// let round = cylinder.region_about(Box2::new(Vec2::new(-4.0, 1.0), Vec2::new(4.0, 4.0)));
    /// assert_eq!((round.min.x, round.max.x), (0.0, TAU));
    /// ```
    fn region_about(&self, about: Box2) -> Box2 {
        let (pu, pv) = self.periods();
        let along = |lo: f64, hi: f64, period: Option<f64>| match period {
            None => (lo, hi),
            Some(p) => {
                let local = lo.is_finite() && hi.is_finite() && compare_parameters(hi - lo, p) == Comparison::Less;
                if local {
                    let start = representative_from(lo, 0.0, p);
                    (start, start + (hi - lo))
                } else {
                    (0.0, p)
                }
            }
        };
        let (u0, u1) = along(about.min.x, about.max.x, pu);
        let (v0, v1) = along(about.min.y, about.max.y, pv);
        self.domain(Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1))).range
    }

    /// Bounds of the partial derivatives of the third and the fourth order over `region`
    /// ([`HigherDerivativeBounds`]): conservative and deterministic; empty where the type has no bound it can prove
    /// (the default). For the remainders of the Taylor polynomials with which [`Surface::approximate`] certifies a
    /// polynomial patch of the surface.
    ///
    /// # Preconditions
    /// `region` lies in the domain, is bounded and not empty.
    ///
    /// # Cost
    /// Per type one pass over the parts of `region`, as for [`SurfaceEval::derivative_bounds`].
    fn higher_derivative_bounds(&self, _region: Box2) -> Option<HigherDerivativeBounds> {
        None
    }

    /// Bounds of |S_uu|, |S_uv| and |S_vv| of the surface over `region`: per span of the surface in it
    /// ([`SurfaceEval::spans`]) from the values at its middle and the bounds of the third derivatives over it
    /// ([`crate::approximation::second_derivative_bounds`]), the largest over the spans. Within a span the second
    /// derivatives are Lipschitz with the bounds of the third ones; across the line between two spans they may jump
    /// (where the extension of a NURBS beyond its knots is C2, and one order lower on an offset of it), and are bounded
    /// on either side. A line or point is itself covered by the spans in it. Empty where the surface has
    /// no bounds of the third derivatives over a span. `of_region`, where the caller has them, are the bounds of the
    /// higher derivatives of the surface over `region` itself ([`SurfaceEval::higher_derivative_bounds`]): where
    /// `region` is one span of the surface, they are those of that span, taken instead of asking the surface again.
    ///
    /// # Preconditions
    /// `region` is finite and not empty; `of_region`, where given, are the higher-derivative bounds of the surface over
    /// `region`.
    ///
    /// # Cost
    /// Per span in the region the second derivatives at its middle and the bounds of the third ones over it, none for
    /// a region of one span with `of_region`; two allocations for the spans.
    fn second_partial_bounds(
        &self,
        region: Box2,
        of_region: Option<&HigherDerivativeBounds>,
    ) -> Option<[UpperBound; 3]> {
        let mut largest = [UpperBound::ZERO; 3];
        for span in self.span_regions(region) {
            let higher = match of_region {
                Some(bounds) if equal_exact(&span, &region, "a span of the region against the region itself") => {
                    *bounds
                }
                _ => self.higher_derivative_bounds(span)?,
            };
            let middle = span.center();
            let (a, b) = crate::approximation::half_widths(span, middle);
            let at = self.derivatives(middle.x, middle.y, 2);
            let second = crate::approximation::second_derivative_bounds(&at, higher.third, a, b).map(UpperBound::new);
            largest = std::array::from_fn(|k| largest[k].larger(second[k]));
        }
        Some(largest)
    }

    /// Bounds of the partial derivatives of the orders m = 1 to 4 over `region`, entry [m − 1][i] bounding
    /// |∂uⁱ ∂vᵐ⁻ⁱ S| for i ≤ m (the layout of the chain rule for a curve on the surface,
    /// [`crate::approximation::composed_surface_bounds`]): conservative and deterministic. By default from the bounds of
    /// the first derivatives ([`SurfaceEval::derivative_bounds`]), of the third and the fourth
    /// ([`SurfaceEval::higher_derivative_bounds`]) and span by span of the second ([`SurfaceEval::second_partial_bounds`]);
    /// a type that encloses every order in one bound answers all at once. Empty where any of them is.
    ///
    /// # Preconditions
    /// `region` lies in the domain, is bounded and not empty.
    ///
    /// # Cost
    /// Those of the three by default.
    fn partial_bounds_to_fourth(&self, region: Box2) -> Option<[[UpperBound; 5]; 4]> {
        let first = self.derivative_bounds(region)?;
        let higher = self.higher_derivative_bounds(region)?;
        let [uu, uv, vv] = self.second_partial_bounds(region, Some(&higher))?;
        let [t0, t1, t2, t3] = higher.third;
        let zero = UpperBound::ZERO;
        Some([
            [UpperBound::new(first.y), UpperBound::new(first.x), zero, zero, zero],
            [vv, uv, uu, zero, zero],
            [t0, t1, t2, t3, zero],
            higher.fourth,
        ])
    }

    /// The surface over `region` as one polynomial or rational patch in Bernstein form, whole (not cut to `region`, so
    /// that no subdivision rounds its points), whose rectangle holds `region`, with a bound of how far the surface
    /// lies from the patch over it: the rounding of the points where the type computes them; 0 for a piece of a NURBS
    /// surface as extracted from its control points (the rounding of the extraction is not added, as for its exact
    /// approximations). Empty where the type has no such patch over `region` (the default): a region across a knot,
    /// every type that is no polynomial or rational map of its parameters. For the proof of a curve on the surface,
    /// whose deviation from it is then itself a polynomial ([`crate::PieceOnSurface`]).
    ///
    /// # Preconditions
    /// `region` lies in the domain, is bounded and has a width in both directions.
    ///
    /// # Cost
    /// Per type the extraction of one piece, no allocation beyond what the type needs to find its pieces.
    fn exact_piece(&self, _region: Box2) -> Option<(Patch, UpperBound)> {
        None
    }

    /// Enclosures over `region` of every partial derivative of the orders 1 to 4, per coordinate, each operation
    /// rounded outward, a value evaluated at a point taken as exact ([`DerivativeEnclosures`]): signed ranges, not
    /// bounds of lengths, so that a consumer can form the derivatives of a composition as ranges and let terms cancel
    /// that bounds of their lengths add. Empty where the type gives none (the default), and wherever a derivative of
    /// the third order may jump in `region`: there the fourth has no bound (∞ in
    /// [`SurfaceEval::higher_derivative_bounds`]), and a range of its values on either side of the joint would make a
    /// remainder of the fourth order finite that does not hold. A jump of the fourth order alone, the third
    /// continuous, is allowed: the ranges then hold its values from both sides, which is what such a remainder needs.
    ///
    /// # Preconditions
    /// `region` lies in the domain, is bounded and not empty.
    ///
    /// # Cost
    /// Per type. On the twisted ring of the tests, over the boxes of the pieces of a step of tracing, 14.6 µs per region
    /// against 7.6 µs for the whole proof of a piece without them (release, median of six runs of the test of the cost
    /// of a proof per piece, the difference of the proof with and without enclosures).
    fn derivative_enclosures(&self, _region: Box2) -> Option<DerivativeEnclosures> {
        None
    }

    /// Bounds of the partial derivatives of the third and the fourth order over `region` as tight as the type gives
    /// them: per entry the smaller of [`SurfaceEval::higher_derivative_bounds`] and the length of the enclosure
    /// ([`SurfaceEval::derivative_enclosures`]); the bounds of the lengths alone where the type has no enclosure. Empty
    /// where the type has no bounds. Never above [`SurfaceEval::higher_derivative_bounds`].
    ///
    /// # Preconditions
    /// Those of [`SurfaceEval::higher_derivative_bounds`].
    ///
    /// For a consumer that needs the bounds alone: the band of two surfaces, which halves cells for a loose bound of
    /// the second order. The proof of a piece ([`crate::PieceOnSurface`]) does not take it: it needs the enclosures
    /// themselves for the signs and the bounds before narrowing to decide a joint, and forms the same from both
    /// ([`DerivativeEnclosures::narrow`]) without computing them twice.
    ///
    /// # Cost
    /// Those of both; for the consumers of [`SurfaceEval::derivative_enclosures`].
    fn tight_higher_derivative_bounds(&self, region: Box2) -> Option<HigherDerivativeBounds> {
        let cheap = self.higher_derivative_bounds(region)?;
        Some(match self.derivative_enclosures(region) {
            Some(enclosures) => enclosures.narrow(cheap),
            None => cheap,
        })
    }

    /// Whether the surface has partial derivatives of the fourth order in closed form
    /// ([`SurfaceEval::fourth_derivatives`]): a property of its definition, the same at every point. False for a type
    /// that gives none (the default).
    fn has_fourth_derivatives(&self) -> bool {
        false
    }

    /// The partial derivatives of the fourth order at (u, v), place i holding ∂uⁱ ∂v⁴⁻ⁱ S: one order above
    /// [`SurfaceEval::derivatives`], for a surface whose own derivatives contain those of the normal of this one, as
    /// the third derivatives of an offset surface on it do ([`crate::OffsetSurface`]). Empty exactly where the
    /// surface has none ([`SurfaceEval::has_fourth_derivatives`], the default). The counterpart of
    /// [`Curve::fourth_derivative`].
    ///
    /// # Preconditions
    /// (u, v) lies in the domain.
    ///
    /// # Cost
    /// Per type, about that of [`SurfaceEval::derivatives`] to the third order.
    fn fourth_derivatives(&self, _u: f64, _v: f64) -> Option<[Vec3; FOURTH_DERIVATIVES]> {
        None
    }

    /// Whether the surface has partial derivatives of the fifth order in closed form
    /// ([`SurfaceEval::fifth_derivatives`]) with bounds of them ([`SurfaceEval::fifth_derivative_bounds`]): a property
    /// of its definition, the same at every point. False for a type that gives none (the default).
    fn has_fifth_derivatives(&self) -> bool {
        false
    }

    /// The partial derivatives of the fifth order at (u, v), place i holding ∂uⁱ ∂v⁵⁻ⁱ S: two orders above
    /// [`SurfaceEval::derivatives`], for a curve on the surface whose fifth derivative is that of the surface along a
    /// straight line in its parameter plane ([`crate::Curve::fifth_derivative`]). Empty exactly where the surface has
    /// none ([`SurfaceEval::has_fifth_derivatives`], the default).
    ///
    /// # Preconditions
    /// (u, v) lies in the domain.
    ///
    /// # Cost
    /// Per type, about that of [`SurfaceEval::fourth_derivatives`].
    fn fifth_derivatives(&self, _u: f64, _v: f64) -> Option<[Vec3; FIFTH_DERIVATIVES]> {
        None
    }

    /// Bounds of the partial derivatives of the fifth order over `region`, place i bounding |∂uⁱ ∂v⁵⁻ⁱ S|, rounded
    /// up: one order above those of [`SurfaceEval::higher_derivative_bounds`], for the bound of the fifth derivative of a
    /// curve on the surface ([`crate::Curve::fifth_derivative_bound`]). Empty exactly where the surface has no fifth
    /// derivatives ([`SurfaceEval::has_fifth_derivatives`], the default).
    ///
    /// # Preconditions
    /// `region` is finite and lies in the domain.
    ///
    /// # Cost
    /// Per type, about that of [`SurfaceEval::higher_derivative_bounds`].
    fn fifth_derivative_bounds(&self, _region: Box2) -> Option<[UpperBound; FIFTH_DERIVATIVES]> {
        None
    }

    /// Whether u and whether v measure a length: then the image under a similarity multiplies them by its factor
    /// ([`SurfaceEval::parameter_factors`]); an angle or a free parameter stays. A property of the type of the surface
    /// (and, for a surface built from curves, of theirs).
    fn parameters_are_lengths(&self) -> [bool; 2];

    /// The factors (k_u, k_v) by which the image under the similarity `t` ([`SurfaceEval::similar`]) multiplies u and
    /// v: the length factor of `t` ([`Transform::length_factor`]) for a parameter that is a length, 1 otherwise; both 1
    /// for a rigid motion.
    ///
    /// # Cost
    /// O(1) and that of [`SurfaceEval::parameters_are_lengths`].
    fn parameter_factors(&self, t: &Transform) -> Vec2 {
        let [u, v] = self.parameters_are_lengths();
        let factor = |length: bool| if length { t.length_factor() } else { 1.0 };
        Vec2::new(factor(u), factor(v))
    }

    /// The image under the similarity `t`, of the same type, with its parameters multiplied by
    /// [`SurfaceEval::parameter_factors`] (k_u, k_v): `eval(k_u · u, k_v · v)` of the result is
    /// `t.apply_point(eval(u, v))`. Every length of the definition is multiplied by the length factor of `t`, every
    /// direction turned by its orthogonal part. The normal stays S_u × S_v of the image, so a reflection turns it
    /// against the image of the old normal. Empty where no type represents the image: a curve of its definition whose
    /// image a curve in the parameter plane does not represent ([`CurveEval::similar`]).
    ///
    /// # Cost
    /// The image of every part of the definition; a procedural surface rebuilds what it keeps.
    fn similar(&self, t: &Transform) -> Option<Surface>;

    /// The image under the rigid motion `t` with the same parametrization: [`SurfaceEval::similar`] with both factors
    /// 1, which every surface has.
    ///
    /// # Preconditions
    /// `t` is a rigid motion (scale 1 within the parameter resolution), a reflection allowed.
    fn transformed(&self, t: &Transform) -> Surface {
        crate::frame::assert_rigid(t);
        self.similar(t)
            .expect("a rigid motion keeps every parametrization, so every surface has its image")
    }
}

/// Why a curve on a surface whose box in the parameter plane lies within the parameter resolution in one direction has
/// no region about it over which bounds of the surface are asked ([`SurfaceEval::region_about_line`]). A line across
/// which a derivative may jump is no reason: within the resolution of the line it is the line's own, beyond it it
/// leaves room.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NoRegion {
    /// The box lies within the parameter resolution in both directions, or it is a line no longer than the parameter
    /// resolution at its place across: a point.
    ///
    /// Known limit: the rule is one of the parameter, not of space. A line that is real in space but very short, on a
    /// surface whose parameter across is large (a u line on a cylinder of a radius above 10⁴ mm at heights about
    /// 10³ mm, whose length in u lies within the resolution of the height), is a point by it, and its caller gets no
    /// bounds over a region about it.
    Point,
    /// The line lies outside the domain beyond the parameter resolution, or neither side of it has room in the domain.
    BeyondDomain,
}

/// Enclosures of the partial derivatives ∂uⁱ ∂vʲ S of the orders 1 ≤ i + j ≤ 4 of a surface over a region, a range per
/// coordinate ([`SurfaceEval::derivative_enclosures`]).
///
/// Invariant: every range holds its coordinate of the derivative at every point of the region (at a jump of the
/// fourth order its values from both sides; on a line of the rim of the region across which a third derivative
/// jumps, its values from inside the region), each operation of its computation rounded outward; where a range is
/// centred on a value evaluated at a point of the region (the derivatives of a curve the surface is built on, in the
/// centred form, [`Range::centred_coordinates`]), that value is taken as exact: the error of its evaluation, some
/// units in the last place, is not added. No derivative of the third order jumps in the region. Established by the
/// types that compute them.
///
/// # Cost
/// 14 derivatives of three ranges, 672 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DerivativeEnclosures {
    /// Entry (i + j − 1)(i + j) / 2 + i − 1 … : the derivatives order by order, i ascending within one order; see
    /// [`DerivativeEnclosures::index`].
    ranges: [[Range; 3]; DERIVATIVE_ENCLOSURES],
}

/// The number of the partial derivatives of the orders 1 to 4 of a function of two variables: 2 + 3 + 4 + 5.
const DERIVATIVE_ENCLOSURES: usize = 14;

impl DerivativeEnclosures {
    /// The enclosures `enclose(i, j)` of ∂uⁱ ∂vʲ S for every 1 ≤ i + j ≤ 4.
    ///
    /// # Preconditions
    /// Every range holds its derivative over the region, as the invariant says.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::DerivativeEnclosures;
    /// use pm_numerics::Range;
    ///
    /// // The plane S(u, v) = (u, v, 0): S_u = (1, 0, 0), S_v = (0, 1, 0), every higher derivative 0.
    /// let plane = DerivativeEnclosures::from_fn(|i, j| match (i, j) {
    ///     (1, 0) => [Range::point(1.0), Range::point(0.0), Range::point(0.0)],
    ///     (0, 1) => [Range::point(0.0), Range::point(1.0), Range::point(0.0)],
    ///     _ => [Range::point(0.0); 3],
    /// });
    /// assert_eq!(plane.at(0, 1)[1], Range::point(1.0));
    /// assert_eq!(plane.length(2, 1).value(), 0.0);
    /// ```
    pub fn from_fn(enclose: impl Fn(usize, usize) -> [Range; 3]) -> DerivativeEnclosures {
        let mut ranges = [[Range::point(0.0); 3]; DERIVATIVE_ENCLOSURES];
        for n in 1..=4 {
            for i in 0..=n {
                ranges[Self::index(i, n - i)] = enclose(i, n - i);
            }
        }
        DerivativeEnclosures { ranges }
    }

    /// The place of ∂uⁱ ∂vʲ S: those of the lower orders first, then i ascending.
    ///
    /// # Preconditions
    /// 1 ≤ i + j ≤ 4.
    fn index(i: usize, j: usize) -> usize {
        let n = i + j;
        assert!(
            (1..=4).contains(&n),
            "a derivative of the orders 1 to 4 is enclosed, asked ({i}, {j})"
        );
        (n * (n + 1)) / 2 - 1 + i
    }

    /// The ranges of the coordinates of ∂uⁱ ∂vʲ S.
    ///
    /// # Preconditions
    /// 1 ≤ i + j ≤ 4.
    pub fn at(&self, i: usize, j: usize) -> [Range; 3] {
        self.ranges[Self::index(i, j)]
    }

    /// A bound of the length of ∂uⁱ ∂vʲ S over the region, from its ranges, rounded up
    /// ([`UpperBound::length_over`]).
    ///
    /// # Preconditions
    /// 1 ≤ i + j ≤ 4.
    pub fn length(&self, i: usize, j: usize) -> UpperBound {
        UpperBound::length_over(self.at(i, j))
    }

    /// The signed fourth derivative of a Surface along a PCurve.
    /// Use the fourth order chain rule on intervals, grouping the
    /// factors of each mixed partial before multiplying.
    ///
    /// # Preconditions
    /// The four pairs in `rates` enclose the first four derivatives
    /// of the PCurve. Its image lies in the region of these partials.
    ///
    /// The rule is gathered by partial derivative: (S ∘ a)⁗ = Σ ∂uⁱ ∂vʲ S · Fᵢⱼ with Fᵢⱼ the sum of the products of the
    /// rates of a that the terms put on it, a range of numbers; then one product of ranges per partial and coordinate.
    /// The sums of the factors come first, which on ranges is never wider than a product per term (A·p + B·p ⊇
    /// (A + B)·p) and takes fewer products.
    ///
    /// # Cost
    /// Some 25 products for the factors, from the powers of the rates, and 42 products and sums for the 14 partial
    /// derivatives in three coordinates; no allocation.
    pub(crate) fn fourth_along(&self, rates: &[[Range; 2]; NEXT_DERIVATIVE_ORDER]) -> [Range; 3] {
        const ORDERS: usize = NEXT_DERIVATIVE_ORDER + 1;
        let [g1, g2, g3, g4] = *rates;
        // F[i][j], the factor of ∂uⁱ ∂vʲ S.
        let mut factors = [[Range::point(0.0); ORDERS]; ORDERS];
        // A form Dᵐ S on groups of equal vectors, (rates, count), times `weight`: per group the choices counted by k,
        // the number of u in it, with the multiplicity C(count, k) and the powers of the two rates computed once.
        let mut add = |groups: &[([Range; 2], usize)], weight: f64| {
            let powers = |rate: Range, count: usize| {
                let mut p = [Range::point(1.0); ORDERS];
                for k in 1..=count {
                    p[k] = p[k - 1].times(rate);
                }
                p
            };
            let m: usize = groups.iter().map(|(_, count)| count).sum();
            let choices: usize = groups.iter().map(|(_, count)| count + 1).product();
            let mut table = [[[Range::point(1.0); ORDERS]; 2]; 2];
            for (g, (rate, count)) in groups.iter().enumerate() {
                table[g] = [powers(rate[0], *count), powers(rate[1], *count)];
            }
            for choice in 0..choices {
                let (mut factor, mut us, mut rest) = (Range::point(weight), 0, choice);
                for (g, (_, count)) in groups.iter().enumerate() {
                    let k = rest % (count + 1);
                    rest /= count + 1;
                    let product = table[g][0][k].times(table[g][1][count - k]);
                    factor = factor.times(product).scaled(binomial(*count, k));
                    us += k;
                }
                factors[us][m - us] = factors[us][m - us].plus(factor);
            }
        };
        add(&[(g1, 4)], 1.0);
        add(&[(g1, 2), (g2, 1)], 6.0);
        add(&[(g2, 2)], 3.0);
        add(&[(g1, 1), (g3, 1)], 4.0);
        add(&[(g4, 1)], 1.0);
        std::array::from_fn(|c| {
            (1..ORDERS)
                .flat_map(|order| (0..=order).map(move |i| (i, order - i)))
                .fold(Range::point(0.0), |sum, (i, j)| {
                    sum.plus(self.at(i, j)[c].times(factors[i][j]))
                })
        })
    }

    /// `bounds` narrowed by these enclosures: per entry the smaller of the bound and the length of the enclosure
    /// ([`DerivativeEnclosures::length`]), so never above `bounds`. The one place where the two meet, for
    /// [`SurfaceEval::tight_higher_derivative_bounds`] and for consumers that take the enclosures themselves as well.
    ///
    /// # Preconditions
    /// `bounds` and the enclosures hold over the same region.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{DerivativeEnclosures, HigherDerivativeBounds};
    /// use pm_numerics::{Range, UpperBound};
    ///
    /// // An enclosure of every derivative within [−1, 2] per coordinate: length at most √12 ≈ 3.46.
    /// let enclosures = DerivativeEnclosures::from_fn(|_, _| [Range::new(-1.0, 2.0); 3]);
    /// let bounds = HigherDerivativeBounds {
    ///     third: [UpperBound::new(10.0); 4],
    ///     fourth: [UpperBound::new(1.0); 5],
    /// };
    /// let narrowed = enclosures.narrow(bounds);
    /// assert!(narrowed.third[0].value() < 3.5);
    /// assert_eq!(narrowed.fourth[0].value(), 1.0);
    /// ```
    pub fn narrow(&self, bounds: HigherDerivativeBounds) -> HigherDerivativeBounds {
        HigherDerivativeBounds {
            third: std::array::from_fn(|i| bounds.third[i].smaller(self.length(i, 3 - i))),
            fourth: std::array::from_fn(|i| bounds.fourth[i].smaller(self.length(i, 4 - i))),
        }
    }
}

/// The length of a path: the integral of its speed over its smooth spans, each to the parameter resolution times its
/// length, but not finer than [`MODEL_SPACING`], the rounding of the points themselves. A span whose ends are one point
/// has the length of its loop, and one along which the path stands still has none.
///
/// # Preconditions
/// The breaks are ascending and finite; the speed is nowhere negative.
///
/// # Errors
/// [`SolveError::NotConverged`] if the quadrature fails to meet the target on a span.
///
/// # Cost
/// One adaptive quadrature per span.
pub(crate) fn length_over_spans(spans: &[f64], speed: impl Fn(f64) -> f64) -> Result<f64, SolveError> {
    let target = QuadratureTarget::relative_or_absolute(PARAMETER_RESOLUTION, MODEL_SPACING);
    spans
        .windows(2)
        .map(|w| Quadrature::integrate(&speed, w[0], w[1], target))
        .sum()
}

/// A curve t → (x, y, z).
///
/// Methods with a range have the precondition t0 ≤ t1 and that the range lies in `domain`.
pub trait CurveEval {
    /// The point at t; defined for every t in `domain`.
    fn eval(&self, t: f64) -> Vec3;

    /// The point and the derivatives up to `order`.
    ///
    /// # Preconditions
    /// `order` ≤ [`crate::MAX_DERIVATIVE_ORDER`].
    fn derivatives(&self, t: f64, order: usize) -> CurveDerivatives;

    /// The first derivative C′(t): the tangent, scaled by the speed of the parametrization.
    fn derivative(&self, t: f64) -> Vec3 {
        self.derivatives(t, 1).at(1)
    }

    /// The change of the parameter at `t` that covers the length `length`, from the speed there
    /// ([`pm_numerics::parameter_step`]); `length` itself where the curve stands still, because the change is a step
    /// to evaluate and must stay finite; for a closed curve at most half a period, so that a range about `t` does not
    /// wind.
    ///
    /// # Preconditions
    /// `length` ≥ 0.
    ///
    /// # Cost
    /// One evaluation of the first derivative.
    fn parameter_reach(&self, t: f64, length: f64) -> f64 {
        let change = parameter_step(length, self.derivative(t).length()).unwrap_or(length);
        match self.period() {
            Some(p) => smaller_exact(
                change,
                p / 2.0,
                "a change of the parameter and the half period that bounds it; a tie changes nothing",
            ),
            None => change,
        }
    }

    /// The period of a closed curve, otherwise empty.
    fn period(&self) -> Option<f64>;

    /// The parameter length after which the curve repeats its shape, moved by a constant vector: the period of a
    /// closed curve, and of a wound one (the image of a closed curve in a parameter plane carried into space), which
    /// has no period. For bounding the neighbourhood of a point on a curve that runs on without end.
    fn repeat(&self) -> Option<f64> {
        self.period()
    }

    /// A cone that surely contains every direction of C′ over [t0, t1]: conservative and deterministic. For the
    /// normal cones of extrusions, whose normals follow from the tangents of their profile.
    fn tangent_cone(&self, t0: f64, t1: f64) -> NormalCone;

    /// A cone that surely contains every direction of C′ over [t0, t1], from what the curve stores without cutting it
    /// into pieces: the tangent cone where it is a closed form (a line, a circle, an ellipse); for a polynomial NURBS
    /// curve over a range within its knots the cone of the control points of its hodograph whose basis functions reach
    /// into the range ([`crate::NurbsCurve`]); no statement otherwise. As wide as [`CurveEval::tangent_cone`] or wider, for
    /// whoever asks it of many whole curves and decides only where it is narrow.
    ///
    /// # Preconditions
    /// t0 ≤ t1.
    ///
    /// # Cost
    /// O(1) for a closed form; for a NURBS curve O(log knots) and two square roots and a scalar product per control
    /// point in the range; no allocation.
    fn hull_tangent_cone(&self, t0: f64, t1: f64) -> NormalCone;

    /// A parameter in [t0, t1] where the tangent of the curve runs along the unit direction `d`, either way, within the
    /// angular resolution: the range halved, first half first, wherever its tangent cone ([`CurveEval::tangent_cone`],
    /// grown by the angular resolution) holds d or −d, down to a part of the parameter resolution ([`is_sliver`]), whose
    /// start is returned; none where the cones of the parts hold neither. For whoever builds a frame from the tangent
    /// and `d`, which is not defined where they are parallel.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite; `d` is a unit vector.
    ///
    /// # Cost
    /// A tangent cone per part looked at: per place where the tangent comes within its cones of d, about as many as
    /// halvings from the range down to the parameter resolution; a part whose cone is clear of d ends there.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, Curve, CurveEval, Frame};
    /// use pm_numerics::Vec3;
    ///
    /// // The unit circle about z runs along y at t = 0 and along −y at t = π; never along z.
    /// let circle = Curve::Circle(Circle::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"), 1.0));
    /// let t = circle.tangent_along(Vec3::Y, 2.0, 4.0).expect("along −y at π");
    /// assert!((t - std::f64::consts::PI).abs() < 1e-9);
    /// assert_eq!(circle.tangent_along(Vec3::Z, 0.0, 6.0), None);
    /// ```
    fn tangent_along(&self, d: Vec3, t0: f64, t1: f64) -> Option<f64> {
        let mut parts = vec![(t0, t1)];
        while let Some((a, b)) = parts.pop() {
            let cone = self.tangent_cone(a, b);
            if !cone.contains(d) && !cone.contains(-d) {
                continue;
            }
            if is_sliver(a, b) {
                return Some(a);
            }
            let middle = (a + b) / 2.0;
            parts.push((middle, b));
            parts.push((a, middle));
        }
        None
    }

    /// A bound of the speed |C′| over [t0, t1]: conservative and deterministic. For the Lipschitz constant with which
    /// a search excludes the parts of the range in which a function of the curve (e.g. its distance from a surface,
    /// which changes by at most |C′| per unit of t) cannot vanish. ∞ where the speed grows without bound over the
    /// range; empty where the type has no bound it can prove.
    ///
    /// # Preconditions
    /// [t0, t1] lies in the domain.
    ///
    /// # Cost
    /// O(1) for the analytic types; for the others one pass over the pieces of the range, as for the bounding box.
    fn derivative_bound(&self, t0: f64, t1: f64) -> Option<f64>;

    /// Bounds of |C⁽ᵏ⁾| over [t0, t1] for k = 1 … 4 (entry k − 1): conservative after the rounding of their computation
    /// ([`UpperBound`]) and deterministic. Entry 3 (k = 3)
    /// bounds the third derivative wherever it exists, so that it is a Lipschitz constant of C″, which is continuous
    /// on every curve; entry 4 is ∞ where the third derivative jumps within (t0, t1) (at a knot of a NURBS curve), for
    /// the remainder of a Taylor polynomial of degree 3 needs C‴ continuous. In closed form for the analytic types,
    /// from the hodographs of the pieces of a NURBS curve, by the rule of Leibniz on its weights where it is rational;
    /// empty where the type has no bound it can prove (the default). For the bounds of the higher derivatives of the
    /// surfaces built on curves
    /// ([`SurfaceEval::higher_derivative_bounds`]).
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite, in the domain.
    ///
    /// # Cost
    /// O(1) for the analytic types; for a NURBS curve one pass over the pieces of the range.
    fn derivative_bounds_to_fourth(&self, _t0: f64, _t1: f64) -> Option<[UpperBound; 4]> {
        None
    }

    /// A box that surely contains the derivative C′(t) for every t in [t0, t1]: conservative and deterministic. For
    /// boxes and cones of composite surfaces whose derivatives are sums of those of curves, e.g. the normal cone of a
    /// loft, which bounds S_u by interval arithmetic. In closed form where the type has one (the fixed vector of a
    /// line, the derivative of a conic, itself a conic arc about the origin), from the hodographs of the pieces of a
    /// NURBS curve that is not rational, and of a rational one in the centred form from its derivative at the middle of
    /// the range and the bound of the second; otherwise, the default, the box of the directions of the tangent cone
    /// times the speeds up to the derivative bound ([`derivative_box_from`]), which holds the origin.
    ///
    /// # Parameters
    /// - `t0`: the start of the range.
    /// - `t1`: the end of the range.
    ///
    /// # Returns
    /// The box of the derivatives, in model units per unit of the parameter; the whole space where the type has no
    /// bound it can prove.
    ///
    /// # Preconditions
    /// [t0, t1] lies in the domain.
    ///
    /// # Cost
    /// O(1) for the analytic types; one pass over the pieces of the range for a NURBS curve; the tangent cone and the
    /// derivative bound by default.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, CurveEval, Frame};
    /// use pm_numerics::Vec3;
    ///
    /// // On a quarter of the unit circle from x to y the derivative turns from y to −x.
    /// let circle = Circle::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"), 1.0);
    /// let b = circle.derivative_box(0.0, std::f64::consts::FRAC_PI_2);
    /// assert!((b.min.x + 1.0).abs() < 1e-15 && b.max.x.abs() < 1e-15);
    /// assert!(b.min.y.abs() < 1e-15 && (b.max.y - 1.0).abs() < 1e-15);
    /// ```
    fn derivative_box(&self, t0: f64, t1: f64) -> Box3 {
        derivative_box_from(self.tangent_cone(t0, t1), self.derivative_bound(t0, t1))
    }

    /// The part of [t0, t1] in which the curve is defined and regular, with the reason at each end where it ends;
    /// empty, with that reason, where nothing of the request lies there. The request need not lie in the domain.
    ///
    /// # Preconditions
    /// t0 ≤ t1, neither is NaN.
    fn domain(&self, t0: f64, t1: f64) -> CurveDomain;

    /// A box that surely contains the curve over [t0, t1]: conservative and deterministic.
    fn bounding_box(&self, t0: f64, t1: f64) -> Box3;

    /// As [`CurveEval::bounding_box`], for telling whether the curve over [t0, t1] lies within the linear resolution
    /// of something: grown by the rounding of its coordinates only, where the bounding box is grown by that
    /// resolution.
    ///
    /// # Cost
    /// That of [`CurveEval::bounding_box`], without what it keeps.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{CurveEval, NurbsCurve};
    /// use pm_numerics::{LINEAR_RESOLUTION, Vec3};
    ///
    /// // A flat arc: its bounding box is as thick as twice the linear resolution, its tight box has no thickness.
    /// let arc = NurbsCurve::bezier(vec![Vec3::ZERO, Vec3::new(1.0, 1.0, 0.0), Vec3::new(2.0, 0.0, 0.0)]).expect("an arc");
    /// assert!(arc.bounding_box(0.0, 1.0).max.z >= LINEAR_RESOLUTION);
    /// assert!(arc.tight_box(0.0, 1.0).max.z < LINEAR_RESOLUTION / 1e3);
    /// ```
    fn tight_box(&self, t0: f64, t1: f64) -> Box3 {
        self.bounding_box(t0, t1)
    }

    /// A box that surely contains the curve over [t0, t1], a part of one of its spans, for telling that part apart
    /// from another curve: tighter than [`CurveEval::bounding_box`] where a type can box a part of a piece cheaply
    /// (the cut parts of a curve on a surface, see [`crate::SurfaceCurve`]), otherwise that box.
    ///
    /// # Preconditions
    /// t0 ≤ t1, finite.
    ///
    /// # Cost
    /// That of [`CurveEval::bounding_box`], or of the cut of a piece.
    fn part_box(&self, t0: f64, t1: f64) -> Box3 {
        self.bounding_box(t0, t1)
    }

    /// A range [lo, hi] that surely contains d · C(t) for every t in [t0, t1]: conservative and deterministic. Tighter
    /// than the bounding box along a direction that is not an axis, where a type has a closed form (a line, a conic)
    /// or a hull (the control points of a NURBS curve); otherwise that of the bounding box. For the extents of the
    /// surfaces built from curves (an extrusion, a loft), along the separating directions of the subdivision of an
    /// intersection.
    ///
    /// # Parameters
    /// - `t0`: the start of the range.
    /// - `t1`: its end.
    /// - `d`: the direction to measure along; its length scales the range.
    ///
    /// # Returns
    /// The range (lo, hi) of d · C over [t0, t1]; unbounded where the curve reaches to infinity along d.
    ///
    /// # Preconditions
    /// t0 ≤ t1, neither is NaN.
    ///
    /// # Cost
    /// As [`CurveEval::bounding_box`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, CurveEval, Frame};
    /// use pm_numerics::Vec3;
    ///
    /// // The unit circle about z measured along the diagonal (1, 1, 0) / √2 reaches ±1, where its box reaches ±√2.
    /// let circle = Circle::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"), 1.0);
    /// let d = Vec3::new(1.0, 1.0, 0.0).normalized().expect("not zero");
    /// let (lo, hi) = circle.extent_along(0.0, std::f64::consts::TAU, d);
    /// assert!((lo + 1.0).abs() < 1e-15 && (hi - 1.0).abs() < 1e-15);
    /// ```
    fn extent_along(&self, t0: f64, t1: f64, d: Vec3) -> (f64, f64) {
        self.bounding_box(t0, t1).extent_along(d)
    }

    /// The boundaries of the spans in [t0, t1], ascending, with t0 and t1.
    ///
    /// # Preconditions
    /// The range is finite where the spans are angles.
    fn spans(&self, t0: f64, t1: f64) -> Vec<f64>;

    /// The span that contains t, as [`CurveEval::spans`] divides the curve: its bounds, ±∞ for a single span; on the
    /// boundary of two spans the one that begins there.
    fn span_at(&self, t: f64) -> (f64, f64);

    /// The spans of [`CurveEval::spans`] over [t0, t1] and a box per span, in their order: each holds the curve over
    /// its span. The box of a span cut from a span of the curve by an end of the range may hold the curve over more
    /// than the cut piece (over the whole span it is cut from), so that a type can keep the boxes of its spans once for
    /// every range. For the general projection, which visits the spans nearest first, and the intersection of two
    /// curves, which scans only the spans near the other; both need boxes that hold the curve, not tight ones at the
    /// ends. A type that keeps them should still narrow the box of a cut span towards the cut piece where that is cheap
    /// (see [`crate::SurfaceCurve`]): a range that cuts a short piece from a long span otherwise takes a box that comes
    /// near curves the piece never reaches.
    ///
    /// # Preconditions
    /// Those of [`CurveEval::spans`]; the range is finite.
    ///
    /// # Cost
    /// The spans and a box per span ([`CurveEval::bounding_box`]); a type that keeps the boxes of its spans looks them
    /// up. Two allocations.
    fn span_boxes(&self, t0: f64, t1: f64) -> (Vec<f64>, Vec<Box3>) {
        let spans = self.spans(t0, t1);
        let boxes = spans.windows(2).map(|w| self.bounding_box(w[0], w[1])).collect();
        (spans, boxes)
    }

    /// The arc length over [t0, t1]: in closed form where there is one, otherwise with the quadrature of the numerics
    /// per span, with the target parameter resolution times the length of the chord. Deterministic.
    ///
    /// # Preconditions
    /// The range is finite.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if the quadrature does not reach its target.
    fn length(&self, t0: f64, t1: f64) -> Result<f64, SolveError>;

    /// The arc length over [t0, t1] by the quadrature of |C′| per span, each with the target parameter resolution
    /// times its length: [`CurveEval::length`] of the curves without a closed form, and the general case against which a
    /// closed form is tested. The target is at least [`MODEL_SPACING`]: on a span a micrometre long far from the origin
    /// the relative target would fall below the rounding of the points themselves. The spans are cut where the curve
    /// turns round ([`CurveEval::speed_spans`]); one that closes counts in full.
    ///
    /// # Preconditions
    /// The range is finite.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if the quadrature does not reach its target on a span.
    ///
    /// # Cost
    /// One allocation for the spans, the evaluations of the derivative that the quadrature needs per span.
    fn quadrature_length(&self, t0: f64, t1: f64) -> Result<f64, SolveError> {
        let spans = self.speed_spans(t0, t1);
        length_over_spans(&spans, |t| self.derivative(t).length())
    }

    /// The boundaries of the parts of [t0, t1] over which the speed |C′| is integrated, ascending, with t0 and t1: the
    /// spans, and further ones where a type can turn round within a span on a way so short that all samples of a
    /// quadrature may lie beside it (a NURBS curve and one on a surface along such a curve). There the speed falls to
    /// nearly 0 and rises again, a kink; samples on one side of it are those of a straight line that goes on below 0,
    /// and their estimate of the error is 0.
    ///
    /// # Preconditions
    /// The range is finite.
    ///
    /// # Cost
    /// That of [`CurveEval::spans`]; for the types that can turn round the hull of each part besides.
    fn speed_spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        self.spans(t0, t1)
    }

    /// The arc length over [t0, t1] and the first moment of the arc about the origin, ∫ C·|C′| dt: the centroid of the
    /// arc by its length times that length, which sums over the curves of a chain. By one quadrature per span of |C′|
    /// and of (C − C(start of the span))·|C′| over an estimate of the length of the span ([`Quadrature::kronrod`]): a
    /// length like the first, so that one target serves all four, that of [`CurveEval::quadrature_length`].
    ///
    /// # Returns
    /// The length and the moment; both 0 for a range whose spans are points.
    ///
    /// # Preconditions
    /// The range is finite.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if the quadrature does not reach its target on a span.
    ///
    /// # Cost
    /// One allocation for the spans, 15 evaluations of the derivative per span for the estimate, and one of the point and
    /// of the derivative per node of the quadrature.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{CurveEval, Line};
    /// use pm_numerics::Vec3;
    ///
    /// // A segment of length 4 from (1, 0, 0) along x: its centroid is its middle (3, 0, 0).
    /// let line = Line::new(Vec3::new(1.0, 0.0, 0.0), Vec3::X);
    /// let (length, moment) = line.length_moment(0.0, 4.0).expect("converges");
    /// assert!((length - 4.0).abs() < 1e-12);
    /// assert!((moment * (1.0 / length) - Vec3::new(3.0, 0.0, 0.0)).length() < 1e-12);
    /// ```
    fn length_moment(&self, t0: f64, t1: f64) -> Result<(f64, Vec3), SolveError> {
        let target = QuadratureTarget::relative_or_absolute(PARAMETER_RESOLUTION, MODEL_SPACING);
        let (mut length, mut moment) = (0.0, Vec3::ZERO);
        for span in self.speed_spans(t0, t1).windows(2) {
            let estimate = Quadrature::kronrod(|t| self.derivative(t).length(), span[0], span[1]);
            if equal_exact(
                &estimate,
                &0.0,
                "a sum of speeds as computed: only a span along which the curve stands still has none",
            ) {
                continue;
            }
            let from = self.eval(span[0]);
            let weighted = |t: f64| {
                let speed = self.derivative(t).length();
                let offset = (self.eval(t) - from) * (speed / estimate);
                [speed, offset.x, offset.y, offset.z]
            };
            let [arc, x, y, z] = Quadrature::integrate(weighted, span[0], span[1], target)?;
            length += arc;
            moment = moment + from * arc + Vec3::new(x, y, z) * estimate;
        }
        Ok((length, moment))
    }

    /// Whether the parameter measures a length: then the image under a similarity multiplies it by its factor
    /// ([`CurveEval::parameter_factor`]); an angle or a free parameter stays. A property of the type of the curve.
    fn parameter_is_length(&self) -> bool;

    /// The factor k by which the image under the similarity `t` ([`CurveEval::similar`]) multiplies the parameter: the
    /// length factor of `t` ([`Transform::length_factor`]) for a parameter that is a length, 1 otherwise; 1 for a
    /// rigid motion.
    ///
    /// # Cost
    /// O(1).
    fn parameter_factor(&self, t: &Transform) -> f64 {
        if self.parameter_is_length() {
            t.length_factor()
        } else {
            1.0
        }
    }

    /// The image under the similarity `t`, of the same type, with its parameter multiplied by
    /// [`CurveEval::parameter_factor`] k: `eval(k · t)` of the result is `t.apply_point(eval(t))`. Every length of the
    /// definition is multiplied by the length factor of `t`, every direction turned by its orthogonal part. Empty
    /// where no type represents the image: a curve on a surface whose curve in the parameter plane has none
    /// ([`crate::PCurve::mapped`]).
    ///
    /// # Cost
    /// The image of every part of the definition.
    fn similar(&self, t: &Transform) -> Option<Curve>;

    /// The image under the rigid motion `t` with the same parametrization: [`CurveEval::similar`] with the factor 1,
    /// which every curve has.
    ///
    /// # Preconditions
    /// `t` is a rigid motion, a reflection allowed.
    fn transformed(&self, t: &Transform) -> Curve {
        crate::frame::assert_rigid(t);
        self.similar(t)
            .expect("a rigid motion keeps every parametrization, so every curve has its image")
    }

    /// The range in which the whole curve appears once: one period [0, P] of a closed curve, otherwise the domain
    /// within [t0, t1] (unbounded for the whole curve), empty where nothing of [t0, t1] lies in it.
    ///
    /// # Preconditions
    /// t0 ≤ t1.
    ///
    /// # Cost
    /// At most one call of `domain`.
    fn principal_range(&self, t0: f64, t1: f64) -> Option<Range> {
        principal_range(self.period(), || self.domain(t0, t1))
    }

    /// The range beyond which the curve is not evaluated: evaluating it within, up to the parameter resolution at its
    /// ends, is always admissible, beyond it a violated precondition. Unbounded where the curve evaluates everywhere
    /// (a line, a circle, an ellipse, a NURBS curve continued at both ends by its extension); the range of the knots
    /// at an end of a NURBS curve bounded there (the data of an intersection). Conservative where it is proven over
    /// boxes (a curve on a surface, [`crate::SurfaceCurve`]): a part of where the curve is evaluated
    /// ([`CurveEval::evaluated_at`]), and empty where no range is proven, which is the answer and no failure.
    ///
    /// Not the same question as [`CurveEval::domain`]: the reason of an end there says why the range ends, not whether
    /// the curve is evaluated beyond. A NURBS curve continued by its extension ends with [`crate::DomainLimit::Folds`]
    /// and is evaluated beyond, the data of an intersection that end at a fold have the same reason and are not, and
    /// [`crate::DomainLimit::Pole`] means a cone goes on beyond its apex but a NURBS surface does not beyond its pole.
    ///
    /// # Cost
    /// O(1), except on a curve on a surface whose curve in the parameter plane is no line: there the first call proves
    /// the range over boxes of that curve (about a hundred, two bisections) and the part of the surface that is
    /// evaluated, and keeps it with the curve; every later call is O(1).
    fn held_range(&self) -> Option<Range>;

    /// Whether the curve is evaluated at `t`, up to the parameter resolution: the exact answer at a point, of which
    /// [`CurveEval::held_range`] is a part (within the held range always true). Where the held range is exact (a line,
    /// a circle, an ellipse, a NURBS curve), the held range holding `t`; on a curve on a surface, the curve in the
    /// parameter plane is evaluated at `t` and its place there lies in the part of the surface that is evaluated
    /// ([`crate::Surface::held_at_ends`]), which the held range of such a curve, proven over boxes, may leave out near
    /// an end. The question for a precondition at one parameter, e.g. where a continuation starts.
    ///
    /// # Preconditions
    /// `t` is not NaN.
    ///
    /// # Cost
    /// O(1); on a curve on a surface the part of the surface that is evaluated and one evaluation of the curve in the
    /// parameter plane.
    fn evaluated_at(&self, t: f64) -> bool;
}

/// A curve t → (u, v) in the parameter plane of a surface.
///
/// The curve knows neither its surface nor its curve in space; which belong to it follows from the topology. It has
/// the direction and the parameter of the curve of its edge, within the tolerance of the edge.
pub trait PCurveEval {
    /// The point at t.
    fn eval(&self, t: f64) -> Vec2;

    /// The point and the derivatives up to `order`.
    ///
    /// # Preconditions
    /// `order` ≤ [`crate::MAX_DERIVATIVE_ORDER`].
    fn derivatives(&self, t: f64, order: usize) -> PCurveDerivatives;

    /// The first derivative c′(t): the tangent in the parameter plane, scaled by the speed of the parametrization.
    fn derivative(&self, t: f64) -> Vec2 {
        self.derivatives(t, 1).at(1)
    }

    /// The period of a closed curve, otherwise empty.
    fn period(&self) -> Option<f64>;

    /// The parameter length after which the curve repeats its shape, moved by a constant vector: the period of a
    /// closed curve, and of a wound one (the unrolled image of a closed curve on a periodic surface), which has no
    /// period.
    fn repeat(&self) -> Option<f64> {
        self.period()
    }

    /// How far the curve moves in the parameter plane per repeat, c(t + repeat) − c(t), from its definition: zero for
    /// a closed curve, the winding of a wound one; empty for a curve that does not repeat.
    fn repeat_shift(&self) -> Option<Vec2> {
        self.period().map(|_| Vec2::ZERO)
    }

    /// Bounds of |u′| and of |v′| over [t0, t1]: conservative and deterministic. For the chain rule of a curve on a
    /// surface, |C′| ≤ |S_u| · |u′| + |S_v| · |v′|. Empty where the type has no bound it can prove.
    ///
    /// # Preconditions
    /// t0 ≤ t1.
    ///
    /// # Cost
    /// O(1) for the analytic types; for the others one pass over the pieces of the range per coordinate.
    fn derivative_bound(&self, t0: f64, t1: f64) -> Option<Vec2>;

    /// Bounds per coordinate of |c⁽ᵏ⁾| over [t0, t1] for k = 1 … 4 (entry k − 1, x bounding |u⁽ᵏ⁾| and y |v⁽ᵏ⁾|):
    /// conservative and deterministic, as [`CurveEval::derivative_bounds_to_fourth`] in space. Entry 3 bounds the third
    /// derivative wherever it exists; entry 4 is ∞ where the third derivative jumps within (t0, t1). In closed form for
    /// the analytic types, from the hodographs of the pieces of a NURBS curve; empty where the type has no bound it can
    /// prove (the default, a side of an intersection curve). For the bounds of the higher derivatives of a curve on a
    /// surface by the chain rule ([`crate::SurfaceCurve`]), which weighs each coordinate with the derivatives of the
    /// surface in its direction.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite, in the domain.
    ///
    /// # Cost
    /// O(1) for the analytic types; for a NURBS curve two passes over the pieces of the range.
    fn derivative_bounds_to_fourth(&self, _t0: f64, _t1: f64) -> Option<[Vec2; 4]> {
        None
    }

    /// A bound per coordinate of the second derivative |c″| over the whole curve: for an isolation of the places where
    /// a coordinate reaches a level ([`pm_numerics::Lipschitz::isolate_curved`]), which costs little at a touch with
    /// it. Empty where the type has no bound in closed form.
    ///
    /// # Cost
    /// O(1).
    fn second_derivative_bound(&self) -> Option<Vec2> {
        None
    }

    /// The part of [t0, t1] in which the curve is defined.
    fn domain(&self, t0: f64, t1: f64) -> CurveDomain;

    /// A box that surely contains the curve over [t0, t1]: conservative and deterministic.
    fn bounding_box(&self, t0: f64, t1: f64) -> Box2;

    /// The box the curve reaches over [t0, t1]: [`PCurveEval::bounding_box`] without the growth by which a type covers
    /// the rounding of its own computation (the parameter resolution at the largest coordinate of a NURBS curve's
    /// hull). The growth is no extent of the curve: a curve whose ends lie on knots of a surface lies on the spans
    /// between them, not on slivers of the spans beyond, which the grown box reaches. For the region over which a
    /// surface bounds the curve ([`crate::SurfaceCurve::bounds_region`]). The bounding box itself where the type grows
    /// it by nothing (the default).
    ///
    /// # Preconditions
    /// t0 ≤ t1.
    ///
    /// # Cost
    /// That of [`PCurveEval::bounding_box`]; for a NURBS curve one pass over the hulls of the pieces of the range.
    fn reached_box(&self, t0: f64, t1: f64) -> Box2 {
        self.bounding_box(t0, t1)
    }

    /// The boundaries of the spans in [t0, t1], ascending, with t0 and t1.
    fn spans(&self, t0: f64, t1: f64) -> Vec<f64>;

    /// The span that contains t, as [`PCurveEval::spans`] divides the curve: its bounds, ±∞ for a single span; on the
    /// boundary of two spans the one that begins there.
    fn span_at(&self, t: f64) -> (f64, f64);

    /// The spans of [`PCurveEval::spans`] over [t0, t1] and a box per span, in their order: each holds the curve over
    /// its span, as [`CurveEval::span_boxes`] in space; the box of a span cut by an end of the range may hold the curve
    /// over the whole span it is cut from. E.g. to find the spans of a long curve that come near a short one before
    /// intersecting them.
    ///
    /// # Preconditions
    /// Those of [`PCurveEval::spans`]; the range is finite.
    ///
    /// # Cost
    /// The spans and a box per span ([`PCurveEval::bounding_box`]); a type whose pieces carry their boxes reads them in
    /// one walk. Two allocations.
    fn span_boxes(&self, t0: f64, t1: f64) -> (Vec<f64>, Vec<Box2>) {
        let spans = self.spans(t0, t1);
        let boxes = spans.windows(2).map(|w| self.bounding_box(w[0], w[1])).collect();
        (spans, boxes)
    }

    /// The same curve moved by `d`. For aligning on periodic surfaces, where a curve has a representation per multiple
    /// of the period.
    fn shifted(&self, d: Vec2) -> PCurve;

    /// The range in which the whole curve appears once: one period [0, P] of a closed curve, otherwise the domain
    /// within [t0, t1] (unbounded for the whole curve), empty where nothing of [t0, t1] lies in it.
    ///
    /// # Preconditions
    /// t0 ≤ t1.
    ///
    /// # Cost
    /// At most one call of `domain`.
    fn principal_range(&self, t0: f64, t1: f64) -> Option<Range> {
        principal_range(self.period(), || self.domain(t0, t1))
    }

    /// The range beyond which the curve is not evaluated, as [`CurveEval::held_range`] in space: within it, up to the
    /// parameter resolution at its ends, evaluating it is always admissible, beyond it a violated precondition; the
    /// reason of an end of [`PCurveEval::domain`] does not tell it. Exact, and so never empty: every curve in a
    /// parameter plane is evaluated over its range.
    ///
    /// # Cost
    /// O(1).
    fn held_range(&self) -> Range;
}

/// [`CurveEval::principal_range`] and [`PCurveEval::principal_range`] from the period and the domain of the curve.
fn principal_range(period: Option<f64>, domain: impl FnOnce() -> CurveDomain) -> Option<Range> {
    match period {
        Some(p) => Some(Range::new(0.0, p)),
        None => domain().range,
    }
}

/// An analytic surface with a signed distance and an inverse in closed form, for the reduction while tracing and
/// for projections in closed form.
///
/// A cone and a torus whose major radius is not above its minor radius implement the trait too: for them the values,
/// not the type, decide whether the signed distance is valid. [`AnalyticSurface::is_implicit`] tells, and
/// [`AnalyticSurface::signed_distance`] has it as precondition. [`AnalyticSurface::uv_of`] holds for every such
/// surface, being defined as the nearest point.
pub trait AnalyticSurface {
    /// True if the lines u = const are circles in v (sphere, torus), false if they are lines (plane, cylinder, cone).
    const U_LINES_ARE_CIRCLES: bool;

    /// True if the lines v = const are circles in u (every surface of revolution), false for the plane.
    const V_LINES_ARE_CIRCLES: bool;

    /// True if the signed distance is a distance near the whole surface: for plane, cylinder and sphere always, for a
    /// cone near its half (feet beyond the apex lie on the other half, which is not the surface), for a torus only if
    /// the major radius is above the minor (otherwise the distance is also zero on the part of the torus that is not
    /// the surface).
    fn is_implicit(&self) -> bool;

    /// The distance of `p` to the surface with sign (positive on the side of the normal) and its gradient, a unit
    /// vector. Smooth near the surface except where each type names.
    ///
    /// # Preconditions
    /// [`AnalyticSurface::is_implicit`].
    fn signed_distance(&self, p: Vec3) -> (f64, Vec3);

    /// (u, v) of the nearest point of the surface to `p`, periodic directions moved by multiples of the period to lie
    /// nearest to `near` (unrolled). Where the nearest point is not unique (on an axis, in a centre), one of them.
    fn uv_of(&self, p: Vec3, near: Vec2) -> Vec2;

    /// The parameter v of the nearest point to `p` on the whole line u = `u`, in closed form: on a circle its angle
    /// (any representative), on a line the foot. For `u` the u of [`AnalyticSurface::uv_of`] it is the v of `uv_of`
    /// before any clamping, by the same formula.
    fn foot_on_u_line(&self, p: Vec3, u: f64) -> f64;

    /// The parameter u of the nearest point to `p` on the whole line v = `v`, in closed form (any representative on a
    /// circle).
    fn foot_on_v_line(&self, p: Vec3, v: f64) -> f64;

    /// A cone that surely contains the gradient of the signed distance at every point of `bounds`. The gradient at a
    /// point is the normal at its nearest point on the surface, so the cone holds every normal at the points of the
    /// surface in the box, and the normal at the foot of every point of the box off it. No statement (every
    /// direction) where the box may hold a point at which the signed distance is not smooth (the axis of a cylinder or
    /// a cone, the centre of a sphere, the axis and the middle circle of the tube of a torus). Conservative and
    /// deterministic, grown by the angular resolution like [`SurfaceEval::normal_cone`]. For the start points of an
    /// intersection in which this surface enters by its distance: where the cone over the box of a piece of the other
    /// surface is separated from the normal cone of that piece, the distance has no critical point over the piece.
    ///
    /// # Preconditions
    /// [`AnalyticSurface::is_implicit`]; `bounds` is finite and not empty.
    ///
    /// # Cost
    /// O(1).
    fn gradient_cone(&self, bounds: &Box3) -> NormalCone;
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, TAU};
    use std::sync::Arc;

    use pm_numerics::ANGULAR_RESOLUTION;

    use super::*;
    use crate::{
        Circle, Circle2, Cone, Curve, Cylinder, ExtrusionSurface, Frame, Frame2, KnotVector, Line, Line2, NurbsCurve,
        NurbsSurface, PCurve, Plane, Sphere, Surface, SurfaceCurve, Torus, unroll,
    };

    fn frame() -> Frame {
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")
    }

    #[test]
    fn second_derivative_bounds_cover_parameter_lines_and_single_points() {
        let surface = Torus::new(frame(), 5.0, 2.0);
        let point = Vec2::new(0.5, 0.75);
        for reach in [Vec2::ZERO, Vec2::X, Vec2::Y] {
            let region = Box2::new(point - reach, point + reach);
            let d = surface.derivatives(point.x, point.y, 2);
            let second = surface.second_partial_bounds(region, None).expect("smooth torus");
            for (i, bound) in second.into_iter().enumerate() {
                let length = d.at(2 - i, i).length();
                assert!(length > 0.0 && length <= bound.value());
            }
            crate::test_support::check_partial_bounds(&surface, region);
        }
    }

    #[test]
    fn span_regions_cover_the_rectangle_and_its_parameter_lines_in_box_order() {
        let s = Cylinder::new(frame(), 1.0);
        let quarter = Vec2::new(FRAC_PI_2, 0.0);
        let start = -quarter;
        for height in [0.0, 1.0] {
            let rise = Vec2::Y * height;
            let region = Box2::new(start, quarter + rise);
            let areas = s.span_regions(region).collect::<Vec<_>>();
            assert_eq!(areas, [Box2::new(start, rise), Box2::new(Vec2::ZERO, quarter + rise)]);
            assert_eq!(
                s.span_boxes(region),
                areas.iter().map(|r| s.bounding_box(*r)).collect::<Vec<_>>()
            );
            let line = Box2::new(start, start + rise);
            assert_eq!(s.span_regions(line).collect::<Vec<_>>(), [line]);
        }
    }

    #[test]
    fn a_path_that_stands_still_has_no_length_and_one_that_closes_in_a_span_has_that_of_its_loop() {
        assert_eq!(length_over_spans(&[0.0, 1.0, 2.0], |_| 0.0), Ok(0.0));
        let circle = Circle::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"), 3.0);
        let length = length_over_spans(&[0.0, TAU], |t| circle.derivative(t).length()).expect("converges");
        assert!((length - 3.0 * TAU).abs() < 1e-10);
    }

    #[test]
    fn the_tangent_of_a_curve_is_found_where_it_runs_along_a_direction_and_nowhere_else() {
        // A line runs along its direction either way everywhere, the first part of its range then; across it nowhere.
        let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        assert_eq!(line.tangent_along(-Vec3::X, 1.0, 4.0), Some(1.0));
        assert_eq!(line.tangent_along(Vec3::Y, 1.0, 4.0), None);
        // A cubic in space from (0, 0, 0) to (3, 0, 0) whose hodograph is 3 (1, g, g / 2) with g = 1 − 6t + 6t²: its
        // tangent runs along x where g vanishes, at t = (3 ∓ √3) / 6, and nowhere else; the first part of the range is
        // looked at first.
        let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("valid knots");
        let points = vec![
            Vec3::ZERO,
            Vec3::new(1.0, 1.0, 0.5),
            Vec3::new(2.0, -1.0, -0.5),
            Vec3::new(3.0, 0.0, 0.0),
        ];
        let cubic = Curve::Nurbs(Arc::new(
            NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular"),
        ));
        let (first, second) = (
            (3.0 - pm_numerics::sqrt(3.0)) / 6.0,
            (3.0 + pm_numerics::sqrt(3.0)) / 6.0,
        );
        for ((t0, t1), at) in [((0.0, 1.0), first), ((0.5, 1.0), second)] {
            let t = cubic.tangent_along(Vec3::X, t0, t1).expect("along x");
            assert!((t - at).abs() < 1e-9, "{t} against {at}");
            assert!(
                cubic
                    .derivative(t)
                    .normalized()
                    .expect("regular")
                    .cross(Vec3::X)
                    .length()
                    < 1e-9
            );
        }
        assert_eq!(cubic.tangent_along(Vec3::X, 0.3, 0.7), None, "between them");
        assert_eq!(cubic.tangent_along(Vec3::Z, 0.0, 1.0), None);
    }

    #[test]
    fn a_curve_in_the_parameter_plane_is_laid_by_whole_periods_where_another_lies() {
        // A meridian of the cylinder of radius 2 about z, u = 0.3: laid next to u = 0.3 + 2π at its parameter 1 it is
        // the same line moved by exactly one period, equal to the meridian moved so; laid next to a place within the
        // period it stays itself, as on the plane, which has no period.
        let cylinder = Surface::Cylinder(Cylinder::new(frame(), 2.0));
        let meridian = PCurve::Line2(Line2::new(Vec2::new(0.3, 0.0), Vec2::new(0.0, 1.0)));
        let laid = cylinder.unrolled_pcurve(&meridian, 1.0, Vec2::new(0.3 + TAU, 5.0));
        assert_eq!(laid, meridian.shifted(Vec2::new(TAU, 0.0)));
        assert_eq!(cylinder.unrolled_pcurve(&meridian, 1.0, Vec2::new(0.4, -3.0)), meridian);
        let plane = Surface::Plane(Plane::new(frame()));
        assert_eq!(
            plane.unrolled_pcurve(&meridian, 1.0, Vec2::new(0.3 + TAU, 5.0)),
            meridian
        );
    }

    #[test]
    fn the_oriented_box_of_a_piece_holds_it_and_lies_flat_on_an_oblique_plane() {
        let oblique = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::new(1.0, 1.0, 1.0), Vec3::X).expect("not parallel");
        let (x, y) = (oblique.x(), oblique.y());
        let bilinear = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("valid knots"));
        let corners = [Vec3::ZERO, y * 3.0, x * 4.0, x * 4.0 + y * 3.0].map(|p| p + oblique.origin());
        let patch = Surface::Nurbs(Arc::new(
            NurbsSurface::new(Arc::clone(&bilinear), bilinear, corners.to_vec(), Vec::new()).expect("a plane"),
        ));
        let torus = Surface::Torus(Torus::new(oblique, 5.0, 2.0));
        for (s, region) in [
            (&patch, Box2::new(Vec2::new(0.1, 0.2), Vec2::new(0.7, 0.9))),
            (&torus, Box2::new(Vec2::new(0.2, -0.4), Vec2::new(1.1, 0.9))),
        ] {
            let b = s.oriented_box(region);
            for i in 0..=8 {
                for j in 0..=8 {
                    let (lo, hi) = (region.min, region.max);
                    let (u, v) = (
                        lo.x + (hi.x - lo.x) * i as f64 / 8.0,
                        lo.y + (hi.y - lo.y) * j as f64 / 8.0,
                    );
                    let p = s.eval(u, v);
                    for (axis, range) in b.axes().iter().zip(b.ranges()) {
                        let x = axis.dot(p);
                        assert!(x >= range.lo() - 1e-12 && x <= range.hi() + 1e-12, "{s}: {p:?} outside");
                    }
                }
            }
        }
        // On the patch the frame of the corners has the normal of its plane as its third axis, and the hull of its
        // control points makes the box flat; its axis-aligned box is not.
        let region = Box2::new(Vec2::new(0.1, 0.2), Vec2::new(0.7, 0.9));
        let flat = patch.oriented_box(region);
        assert!(flat.axes()[2].cross(oblique.z()).length() < 1e-14);
        let thickness = flat.ranges()[2].hi() - flat.ranges()[2].lo();
        assert!(
            thickness < 2.0 * LINEAR_RESOLUTION + 1e-12,
            "the hull grown by the resolution, {thickness}"
        );
        let aabb = patch.bounding_box(region);
        assert!(aabb.max.z - aabb.min.z > 0.5, "the axis-aligned box is not flat");
    }

    #[test]
    fn the_reach_along_a_curve_is_the_length_over_the_speed() {
        assert_eq!(
            Curve::Line(Line::new(Vec3::ZERO, Vec3::X)).parameter_reach(1.0, 3.0),
            3.0
        );
        assert_eq!(Curve::Circle(Circle::new(frame(), 2.0)).parameter_reach(1.0, 1.0), 0.5);
        assert_eq!(Curve::Circle(Circle::new(frame(), 2.0)).parameter_reach(1.0, 0.0), 0.0);
    }

    #[test]
    fn the_boxes_of_the_spans_of_a_curve_in_the_parameter_plane_hold_it_over_each_span() {
        let circle = PCurve::Circle2(Circle2::new(Frame2::new(Vec2::new(1.0, -2.0), Vec2::X, Vec2::Y), 3.0));
        let line = PCurve::Line2(Line2::new(Vec2::new(0.5, 0.5), Vec2::new(0.6, 0.8)));
        for (curve, t0, t1) in [(circle, 0.3, 5.9), (line, -2.0, 7.0)] {
            let (spans, boxes) = curve.span_boxes(t0, t1);
            assert_eq!(spans, curve.spans(t0, t1));
            assert_eq!(boxes.len() + 1, spans.len());
            for (w, b) in spans.windows(2).zip(&boxes) {
                for i in 0..=16 {
                    let t = w[0] + (w[1] - w[0]) * i as f64 / 16.0;
                    assert!(b.expanded(1e-12).contains(curve.eval(t)), "{t} beyond {b:?}");
                }
            }
        }
    }

    #[test]
    fn the_reach_along_a_closed_curve_is_at_most_half_a_period() {
        assert_eq!(
            Curve::Circle(Circle::new(frame(), 2.0)).parameter_reach(1.0, 100.0),
            TAU / 2.0
        );
    }

    #[test]
    fn the_places_of_one_point_are_one_place_at_a_pole_and_across_a_period_but_two_across_a_closed_spline() {
        let reach = 1e-5;
        // At the pole of a sphere every longitude is the same point and one place.
        let sphere = Surface::Sphere(Sphere::new(frame(), 2.0));
        assert!(sphere.is_same_place(Vec2::new(0.3, FRAC_PI_2), Vec2::new(2.9, FRAC_PI_2), reach));
        // Across the seam of a cylinder, a period apart, and next to a point within the reach.
        let cylinder = Surface::Cylinder(Cylinder::new(frame(), 3.0));
        assert!(cylinder.is_same_place(Vec2::new(1e-7, 0.5), Vec2::new(TAU - 1e-7, 0.5), reach));
        assert!(cylinder.is_same_place(Vec2::new(1.0, 0.5), Vec2::new(1.0 + 1e-6, 0.5), reach));
        // A cubic spline about the unit square that ends where it starts and is not periodic, extruded: u = 0 and u = 2
        // are the same point, but two places, between which lies the whole wall around.
        let corners = [Vec3::ZERO, Vec3::X, Vec3::new(1.0, 1.0, 0.0), Vec3::Y, Vec3::ZERO];
        let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 2.0, 2.0, 2.0], false).expect("two spans");
        let loop_ = NurbsCurve::new(Arc::new(knots), corners.to_vec(), Vec::new()).expect("regular");
        let wall = Surface::Extrusion(Arc::new(ExtrusionSurface::new(Curve::Nurbs(Arc::new(loop_)), Vec3::Z)));
        let (start, end) = (Vec2::new(0.0, 0.5), Vec2::new(2.0, 0.5));
        assert!(wall.eval(start.x, start.y).coincides(wall.eval(end.x, end.y), reach));
        assert!(!wall.is_same_place(start, end, reach));
        assert!(wall.is_same_place(end, Vec2::new(2.0, 0.5 + 1e-6), reach));
        // A cubic spline about the unit square four times around, not periodic, uniform over [2, 12], where it comes
        // back to a point every 4: two turns apart, the middle of the way is the same point again one turn on, but the
        // two places are two.
        let square = [Vec3::ZERO, Vec3::X, Vec3::new(1.0, 1.0, 0.0), Vec3::Y];
        let turns: Vec<Vec3> = (0..17).map(|k| square[k % 4]).collect();
        let mut knots = vec![0.0; 4];
        knots.extend((1..14).map(f64::from));
        knots.extend([14.0; 4]);
        let knots = KnotVector::new(3, knots, false).expect("fourteen spans");
        let around = NurbsCurve::new(Arc::new(knots), turns, Vec::new()).expect("regular");
        let wound = Surface::Extrusion(Arc::new(ExtrusionSurface::new(Curve::Nurbs(Arc::new(around)), Vec3::Z)));
        for (a, b) in [(2.5, 6.5), (2.5, 10.5), (3.0, 11.0), (2.25, 10.25)] {
            let (a, b) = (Vec2::new(a, 0.5), Vec2::new(b, 0.5));
            assert!(wound.eval(a.x, a.y).coincides(wound.eval(b.x, b.y), reach));
            assert!(!wound.is_same_place(a, b, reach), "{a:?} and {b:?}");
        }
        assert!(wound.is_same_place(Vec2::new(8.5, 0.5), Vec2::new(8.5 + 1e-6, 0.5), reach));
    }

    #[test]
    fn the_reach_along_a_curve_that_stands_still_is_the_length_itself() {
        // The line around the apex of a cone: a curve in the parameter plane whose point does not move.
        let cone = Surface::Cone(Cone::new(frame(), 0.0, FRAC_PI_2 / 3.0));
        let around = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X));
        let curve = Curve::Surface(Arc::new(SurfaceCurve::new(cone, around)));
        assert_eq!(curve.derivative(0.3).length(), 0.0);
        assert_eq!(curve.parameter_reach(0.3, 0.25), 0.25);
        assert_eq!(curve.parameter_reach(0.3, 0.0), 0.0);
    }

    #[test]
    fn the_parameter_scales_are_the_lengths_of_a_unit_step_and_the_curvatures() {
        let region = Box2::new(Vec2::new(0.5, -2.0), Vec2::new(2.0, 3.0));
        let plane = Surface::Plane(Plane::new(frame()));
        assert_eq!(
            plane.parameter_scales(region),
            ParameterScales {
                lengths: Vec2::new(1.0, 1.0),
                curvatures: Vec2::ZERO
            }
        );
        // A unit of the angle u is the radius long on a cylinder, curved by its inverse; a unit of v is one long and
        // straight.
        let cylinder = Surface::Cylinder(Cylinder::new(frame(), 50.0));
        let ParameterScales { lengths, curvatures } = cylinder.parameter_scales(region);
        assert!(
            (lengths.x - 50.0).abs() < 1e-12 && (lengths.y - 1.0).abs() < 1e-12,
            "{lengths:?}"
        );
        assert!(
            (curvatures.x - 0.02).abs() < 1e-15 && curvatures.y.abs() < 1e-15,
            "{curvatures:?}"
        );
    }

    #[test]
    fn the_parameter_scales_take_the_largest_values_over_the_grid() {
        // On a sphere of radius 2 a unit of the longitude u is 2·cos v long: over v in [π/6, π/2] the grid takes
        // cos π/6, cos π/3 and cos π/2 (the pole), the largest at π/6; a unit of the latitude v is 2 long everywhere.
        // Every line of a sphere that is a great circle or a latitude circle has the normal curvature 1/2.
        let sphere = Surface::Sphere(Sphere::new(frame(), 2.0));
        let region = Box2::new(Vec2::new(0.0, FRAC_PI_2 / 3.0), Vec2::new(1.0, FRAC_PI_2));
        let ParameterScales { lengths, curvatures } = sphere.parameter_scales(region);
        let largest = 2.0 * pm_numerics::sqrt(0.75);
        assert!(
            (lengths.x - largest).abs() < 1e-12 && (lengths.y - 2.0).abs() < 1e-12,
            "{lengths:?}"
        );
        assert!(
            (curvatures.x - 0.5).abs() < 1e-12 && (curvatures.y - 0.5).abs() < 1e-12,
            "{curvatures:?}"
        );
    }

    #[test]
    fn a_pole_gives_no_curvature_to_the_parameter_scales() {
        // An apple (R < r) over its whole arc v ∈ [−v_a, v_a]: the grid ends on the poles, where the surface meets the
        // axis at an angle and L / E is rounding over rounding. Only the points off the poles count, the ends and the
        // middles of the quarter periods inside the arc, where the circles about the axis have the normal curvature
        // |cos v| / (R + r·cos v) and the circle of the tube 1/r.
        let (major, minor) = (19.0, 131.0);
        let apple = Torus::new(frame(), major, minor);
        let end = apple.spindle_end();
        let region = Box2::new(Vec2::new(0.0, -end), Vec2::new(TAU, end));
        let surface = Surface::Torus(apple);
        let ParameterScales { lengths, curvatures } = surface.parameter_scales(region);
        let (_, spans) = surface.spans(region);
        let expected = spans
            .windows(2)
            .flat_map(|w| [w[0], (w[0] + w[1]) / 2.0])
            .filter(|v| v.abs() < end)
            .map(|v| {
                let c = pm_numerics::cos(v);
                c.abs() / (major + minor * c)
            })
            .fold(0.0, f64::max);
        assert!(
            (lengths.x - (major + minor)).abs() < 1e-12 && (lengths.y - minor).abs() < 1e-12,
            "{lengths:?}"
        );
        assert!(
            (curvatures.x - expected).abs() < 1e-15 && (curvatures.y - 1.0 / minor).abs() < 1e-15,
            "{curvatures:?} against {expected}"
        );
    }

    #[test]
    fn the_parameter_scales_see_a_whole_turn_of_the_tube_of_a_torus() {
        // Over a whole turn of the tube from v = −π/2, as a band of a sweep along an arc lies: the ends and the middle
        // of the range lie on the top and the bottom of the tube, where the circles about the axis are not curved
        // across the surface; the quarter periods reach the outer equator (radius R + r, curvature 1/(R + r)) and the
        // inner one, curved most, by 1/(R − r).
        let (major, minor) = (75.0, 45.0);
        let torus = Surface::Torus(Torus::new(frame(), major, minor));
        let region = Box2::new(Vec2::new(0.0, -FRAC_PI_2), Vec2::new(1.9, 3.0 * FRAC_PI_2));
        let ParameterScales { lengths, curvatures } = torus.parameter_scales(region);
        assert!(
            (lengths.x - (major + minor)).abs() < 1e-12 && (lengths.y - minor).abs() < 1e-12,
            "{lengths:?}"
        );
        assert!(
            (curvatures.x - 1.0 / (major - minor)).abs() < 1e-15 && (curvatures.y - 1.0 / minor).abs() < 1e-15,
            "{curvatures:?}"
        );
    }

    #[test]
    fn the_principal_range_of_a_closed_curve_is_one_period() {
        let circle = Circle::new(frame(), 2.0);
        assert_eq!(
            circle.principal_range(f64::NEG_INFINITY, f64::INFINITY),
            Some(Range::new(0.0, TAU))
        );
        let circle2 = Circle2::new(Frame2::new(Vec2::ZERO, Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0)), 1.0);
        assert_eq!(circle2.principal_range(-1.0, 1.0), Some(Range::new(0.0, TAU)));
    }

    #[test]
    fn the_principal_range_of_an_open_curve_is_its_domain() {
        let line = Line::new(Vec3::ZERO, Vec3::X);
        assert_eq!(line.principal_range(-3.0, 4.0), Some(Range::new(-3.0, 4.0)));
        let line2 = Line2::new(Vec2::ZERO, Vec2::new(0.0, 1.0));
        let d = line2.domain(f64::NEG_INFINITY, f64::INFINITY);
        assert_eq!(line2.principal_range(f64::NEG_INFINITY, f64::INFINITY), d.range);
    }

    /// The region about a box stays with the part asked about: in a periodic direction the range moved into the
    /// first period, across its end where the box lies across the seam; one period where the box is as wide as the
    /// period, wider or unbounded; the range itself in a direction without a period, cut to the domain.
    #[test]
    fn the_region_about_a_box_keeps_its_part_of_a_periodic_direction() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let about = |u0: f64, u1: f64, v0: f64, v1: f64| Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1));
        let close = |a: Box2, b: Box2| (a.min - b.min).length() < 1e-12 && (a.max - b.max).length() < 1e-12;
        let torus = Torus::new(frame, 5.0, 1.0);
        // Within the first period: as given. A period further on in u and across the seam in v: moved back.
        assert!(close(
            torus.region_about(about(1.0, 2.0, 3.0, 4.0)),
            about(1.0, 2.0, 3.0, 4.0)
        ));
        assert!(close(
            torus.region_about(about(1.0 + TAU, 2.0 + TAU, -0.5, 0.25)),
            about(1.0, 2.0, TAU - 0.5, TAU + 0.25)
        ));
        // As wide as the period, wider, or unbounded: one period.
        for wide in [about(0.3, 0.3 + TAU, 1.0, 2.0), about(-9.0, 9.0, 1.0, 2.0)] {
            assert!(close(torus.region_about(wide), about(0.0, TAU, 1.0, 2.0)), "{wide:?}");
        }
        let unbounded = Box2::new(Vec2::new(f64::NEG_INFINITY, 1.0), Vec2::new(f64::INFINITY, 2.0));
        assert!(close(torus.region_about(unbounded), about(0.0, TAU, 1.0, 2.0)));
        // A sphere has a period in u only, and ends at its poles in v.
        let sphere = Sphere::new(frame, 2.0);
        let r = sphere.region_about(about(-0.25, 0.5, -9.0, 9.0));
        assert!(
            (r.min.x - (TAU - 0.25)).abs() < 1e-12 && (r.max.x - (TAU + 0.5)).abs() < 1e-12,
            "{r:?}"
        );
        assert!(
            (r.min.y + FRAC_PI_2).abs() < 1e-12 && (r.max.y - FRAC_PI_2).abs() < 1e-12,
            "{r:?}"
        );
        // A plane has none: the box itself.
        let plane = Plane::new(frame);
        assert_eq!(
            plane.region_about(about(-3.0, 2.0, -1.0, 7.0)),
            about(-3.0, 2.0, -1.0, 7.0)
        );
    }

    #[test]
    fn the_principal_region_takes_a_period_and_the_domain() {
        let cylinder = Cylinder::new(frame(), 1.0);
        let window = Box2::new(Vec2::new(-5.0, -5.0), Vec2::new(5.0, 5.0));
        assert_eq!(
            cylinder.principal_region(window),
            Box2::new(Vec2::new(0.0, -5.0), Vec2::new(TAU, 5.0))
        );
        let sphere = Sphere::new(frame(), 1.0);
        assert_eq!(
            sphere.principal_region(Box2::unbounded()),
            Box2::new(Vec2::new(0.0, -FRAC_PI_2), Vec2::new(TAU, FRAC_PI_2))
        );
    }

    #[test]
    fn the_conformal_chart_along_one_coordinate_is_the_one_over_the_whole_grid() {
        // The special case of the analytic surfaces against the general chart from the lengths at every node.
        let f = Frame::new(
            Vec3::new(0.3, -0.2, 0.1),
            Vec3::new(0.1, 0.2, 1.0).normalized().expect("not zero"),
            Vec3::X,
        )
        .expect("not parallel");
        let profile = Curve::Circle(Circle::new(f, 2.0));
        let cases = [
            (
                Surface::Plane(Plane::new(f)),
                Box2::new(Vec2::new(-2.0, -1.0), Vec2::new(3.0, 4.0)),
            ),
            (
                Surface::Cylinder(Cylinder::new(f, 1.5)),
                Box2::new(Vec2::new(0.2, -1.0), Vec2::new(4.0, 7.0)),
            ),
            (
                Surface::Cone(Cone::new(f, 1.0, 0.4)),
                Box2::new(Vec2::new(0.0, -2.4), Vec2::new(TAU, 3.0)),
            ),
            (
                Surface::Sphere(Sphere::new(f, 2.0)),
                Box2::new(Vec2::new(0.0, -FRAC_PI_2), Vec2::new(TAU, 1.2)),
            ),
            (
                Surface::Torus(Torus::new(f, 3.0, 1.0)),
                Box2::new(Vec2::new(0.5, -3.0), Vec2::new(2.0, 3.0)),
            ),
            (
                Surface::Extrusion(Arc::new(crate::ExtrusionSurface::new(profile, f.z()))),
                Box2::new(Vec2::new(0.4, -1.0), Vec2::new(2.5, 2.0)),
            ),
        ];
        for (surface, region) in &cases {
            assert!(surface.lengths_depend_on().is_some(), "{surface}");
            // Every parameter line across the region at least 0.05 long.
            let width = region.max - region.min;
            let least = Vec2::new(0.05 / width.x, 0.05 / width.y);
            let general = Chart::conformal(*region, least, [crate::CHART_PIECES; 2], |us, vs, out| {
                for (i, &u) in us.iter().enumerate() {
                    for (j, &v) in vs.iter().enumerate() {
                        let d = surface.derivatives(u, v, 1);
                        out[i * vs.len() + j] = (d.at(1, 0).length(), d.at(0, 1).length());
                    }
                }
            });
            // The special case takes the finest grid whatever is asked.
            let special = surface.conformal_chart(*region, least, [2, 2]);
            let size = (general.to_plane(region.max) - general.to_plane(region.min)).length();
            for i in 0..=8 {
                for j in 0..=8 {
                    let w = region.max - region.min;
                    let uv = region.min + Vec2::new(w.x * f64::from(i) / 8.0, w.y * f64::from(j) / 8.0);
                    let off = (general.to_plane(uv) - special.to_plane(uv)).length() / size;
                    assert!(off < 1e-12, "{surface} at {uv:?}: {off}");
                }
            }
        }
    }

    #[test]
    fn the_parameter_lines_of_analytic_surfaces_and_straight_extrusions_are_lines_of_curvature() {
        let f = frame();
        let region = Box2::new(Vec2::new(0.1, -0.5), Vec2::new(2.0, 0.5));
        for s in [
            Surface::Plane(Plane::new(f)),
            Surface::Cylinder(Cylinder::new(f, 1.0)),
            Surface::Cone(Cone::new(f, 1.0, 0.4)),
            Surface::Sphere(Sphere::new(f, 2.0)),
            Surface::Torus(Torus::new(f, 3.0, 1.0)),
        ] {
            assert!(s.has_principal_parameter_lines(region), "{s}");
        }
        let circle = Curve::Circle(Circle::new(f, 2.0));
        let straight = crate::ExtrusionSurface::new(circle.clone(), f.z());
        assert!(straight.has_principal_parameter_lines(region));
        // Along a direction oblique to the plane of the profile, S_u and S_v are not perpendicular.
        let oblique = crate::ExtrusionSurface::new(circle, Vec3::new(0.3, 0.0, 1.0).normalized().expect("not zero"));
        assert!(!oblique.has_principal_parameter_lines(region));
        // A line perpendicular to the direction: one tangent, perpendicular.
        let line = crate::ExtrusionSurface::new(Curve::Line(Line::new(Vec3::ZERO, Vec3::X)), Vec3::Z);
        assert!(line.has_principal_parameter_lines(region));
    }

    /// The width of the interval of `spans` (over a window around x) that holds x; ∞ for a single span.
    fn width_in(spans: &[f64], x: f64) -> f64 {
        if spans.len() <= 2 {
            return f64::INFINITY;
        }
        let w = spans
            .windows(2)
            .find(|w| w[0] <= x && x < w[1])
            .expect("the window holds x");
        w[1] - w[0]
    }

    #[test]
    fn the_span_widths_are_those_of_the_spans() {
        // The special case (the width at a point) against the general one (the spans over a window around it).
        let f = frame();
        let profile = Curve::Circle(Circle::new(f, 2.0));
        let surfaces = [
            Surface::Plane(Plane::new(f)),
            Surface::Cylinder(Cylinder::new(f, 1.0)),
            Surface::Sphere(Sphere::new(f, 2.0)),
            Surface::Torus(Torus::new(f, 3.0, 1.0)),
            Surface::Extrusion(std::sync::Arc::new(crate::ExtrusionSurface::new(profile, Vec3::Z))),
        ];
        let (u, v) = (0.3, 0.2);
        let window = Box2::new(Vec2::new(u - 3.0, v - 3.0), Vec2::new(u + 3.0, v + 3.0));
        for s in &surfaces {
            let (us, vs) = s.spans(window);
            let w = s.span_widths(u, v);
            assert_eq!(w, Vec2::new(width_in(&us, u), width_in(&vs, v)), "{s}");
        }
        let curves = [
            Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
            Curve::Circle(Circle::new(f, 2.0)),
            Curve::Ellipse(crate::Ellipse::new(f, 3.0, 1.0)),
        ];
        for c in &curves {
            let (s0, s1) = c.span_at(u);
            assert_eq!(s1 - s0, width_in(&c.spans(u - 3.0, u + 3.0), u), "{c}");
        }
        let frame2 = Frame2::new(Vec2::ZERO, Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0));
        let pcurves = [
            PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.0))),
            PCurve::Circle2(Circle2::new(frame2, 2.0)),
            PCurve::Ellipse2(crate::Ellipse2::new(frame2, 3.0, 1.0)),
        ];
        for c in &pcurves {
            let (s0, s1) = c.span_at(u);
            assert_eq!(s1 - s0, width_in(&c.spans(u - 3.0, u + 3.0), u), "{c}");
            assert!(s0 <= u && u < s1);
        }
    }

    #[test]
    fn the_parameter_lines_run_on_the_surface_with_its_parameter() {
        let f = Frame::new(Vec3::new(0.5, -1.0, 2.0), Vec3::new(0.2, -0.3, 1.0), Vec3::X).expect("not parallel");
        let profile = Curve::Circle(Circle::new(f, 2.0));
        let surfaces = [
            Surface::Plane(Plane::new(f)),
            Surface::Cylinder(Cylinder::new(f, 1.5)),
            Surface::Cone(Cone::new(f, 1.0, 0.4)),
            Surface::Sphere(Sphere::new(f, 2.0)),
            Surface::Torus(Torus::new(f, 3.0, 1.0)),
            Surface::Extrusion(std::sync::Arc::new(crate::ExtrusionSurface::new(profile, f.y()))),
        ];
        let (u, v) = (0.7, 0.4);
        for s in &surfaces {
            let along_u = s.parameter_line(ParameterAxis::U, v).expect("no pole");
            let along_v = s.parameter_line(ParameterAxis::V, u).expect("no pole");
            for k in [-1.0, 0.0, 0.5] {
                assert!(along_u.eval(u + k).dist(s.eval(u + k, v)) < 1e-12, "{s}: u line");
                assert!(along_v.eval(v + k).dist(s.eval(u, v + k)) < 1e-12, "{s}: v line");
            }
        }
        let sphere = Sphere::new(f, 2.0);
        assert!(sphere.parameter_line(ParameterAxis::U, FRAC_PI_2).is_none(), "a pole");
    }

    /// The feet on the parameter lines through the nearest point are that point: the closed forms agree with
    /// `uv_of` up to rounding.
    fn feet_agree_with_uv_of(s: &impl AnalyticSurface, p: Vec3) {
        let uv = s.uv_of(p, Vec2::ZERO);
        let v = s.foot_on_u_line(p, uv.x);
        let u = s.foot_on_v_line(p, uv.y);
        assert!((v - uv.y).abs() < 1e-12, "v {v} against {}", uv.y);
        assert!((unroll(u, uv.x, TAU) - uv.x).abs() < 1e-12, "u {u} against {}", uv.x);
    }

    #[test]
    fn the_feet_on_the_parameter_lines_agree_with_the_inverse() {
        let f = Frame::new(Vec3::new(0.5, 1.0, -1.0), Vec3::new(-0.2, 0.4, 1.0), Vec3::Y).expect("not parallel");
        let p = Vec3::new(3.0, -1.5, 2.0);
        feet_agree_with_uv_of(&Plane::new(f), p);
        feet_agree_with_uv_of(&Cylinder::new(f, 1.5), p);
        feet_agree_with_uv_of(&Cone::new(f, 1.0, 0.5), p);
        feet_agree_with_uv_of(&Sphere::new(f, 2.0), p);
        feet_agree_with_uv_of(&Torus::new(f, 3.0, 1.0), p);
    }

    /// The points of a grid of `n` per direction over the box, its corners included.
    fn grid(b: &Box3, n: usize) -> Vec<Vec3> {
        let at = |i: usize, lo: f64, hi: f64| lo + (hi - lo) * i as f64 / (n - 1) as f64;
        (0..n * n * n)
            .map(|k| {
                Vec3::new(
                    at(k % n, b.min.x, b.max.x),
                    at(k / n % n, b.min.y, b.max.y),
                    at(k / (n * n), b.min.z, b.max.z),
                )
            })
            .collect()
    }

    /// The gradient cone over `b` holds the gradient of the signed distance at every point of a grid over the box;
    /// returns its half angle and the largest angle of a gradient on the grid from that at the centre of the box.
    fn gradients_in_cone(s: &impl AnalyticSurface, b: Box3) -> (f64, f64) {
        let cone = s.gradient_cone(&b);
        let centre = s.signed_distance(b.center()).1;
        let mut spread: f64 = 0.0;
        for p in grid(&b, 9) {
            let g = s.signed_distance(p).1;
            assert!(cone.contains(g), "{g:?} at {p:?} outside {cone:?}");
            spread = spread.max(centre.angle(g));
        }
        (cone.half_angle(), spread)
    }

    /// The cube of half the side `half` about `centre`.
    fn cube(centre: Vec3, half: f64) -> Box3 {
        Box3::new(
            centre - Vec3::new(half, half, half),
            centre + Vec3::new(half, half, half),
        )
    }

    #[test]
    fn the_gradient_cone_holds_the_gradient_at_every_point_of_the_box() {
        let f = Frame::new(Vec3::new(0.5, 1.0, -1.0), Vec3::new(-0.2, 0.4, 1.0), Vec3::Y).expect("not parallel");
        let plane = Plane::new(f);
        gradients_in_cone(&plane, cube(Vec3::new(3.0, -1.0, 2.0), 1.5));
        // Each surface: a box across the surface, a box beside it, and one that reaches the place where the distance
        // is not smooth, over which nothing is said.
        let cylinder = Cylinder::new(f, 2.5);
        let at = cylinder.eval(0.7, 0.4);
        gradients_in_cone(&cylinder, cube(at, 0.4));
        gradients_in_cone(&cylinder, cube(at + cylinder.normal(0.7, 0.4) * 1.5, 0.6));
        assert!(cylinder.gradient_cone(&cube(f.origin() + f.z() * 3.0, 0.1)).is_all());
        let cone = Cone::new(f, 1.0, 0.5);
        let at = cone.eval(0.7, 0.4);
        gradients_in_cone(&cone, cube(at, 0.3));
        gradients_in_cone(&cone, cube(at - cone.normal(0.7, 0.4) * 0.5, 0.2));
        assert!(cone.gradient_cone(&cube(f.origin(), 0.1)).is_all());
        let sphere = Sphere::new(f, 2.0);
        let at = sphere.eval(0.7, 0.4);
        gradients_in_cone(&sphere, cube(at, 0.5));
        gradients_in_cone(&sphere, cube(at * 0.5 + f.origin() * 0.5, 0.3));
        assert!(sphere.gradient_cone(&cube(f.origin() + Vec3::X * 0.1, 0.2)).is_all());
        let torus = Torus::new(f, 3.0, 1.0);
        for (u, v) in [(0.7, 0.4), (2.0, 2.5), (-1.0, -2.0)] {
            let at = torus.eval(u, v);
            gradients_in_cone(&torus, cube(at, 0.4));
            // Between the tube and the middle circle, and in the hole.
            gradients_in_cone(&torus, cube(at - torus.normal(u, v) * 0.6, 0.2));
        }
        gradients_in_cone(&torus, cube(f.origin() + f.radial(0.3) * 1.2, 0.3));
        assert!(
            torus
                .gradient_cone(&cube(f.origin() + f.radial(0.3) * 3.0, 0.1))
                .is_all()
        );
        assert!(torus.gradient_cone(&cube(f.origin(), 0.1)).is_all());
    }

    #[test]
    fn the_gradient_cone_of_a_small_box_far_from_the_axis_is_narrow() {
        // A cube of 0.2 on a surface about 50 from its axis (and 10 from the middle circle of the torus): the gradients
        // over it turn by about the size of the cube over those distances. The cone may be wider than their spread by
        // the disk about the projection of the cube (up to √2, for a square seen along the axis); on a torus also by
        // the rectangle of the profile, which takes its distances from the axis from that disk, and by the sum of the
        // half widths in u and in v, which the normal cone takes instead of their root of squares (up to √2 each):
        // 1.5 and 2.5 times the spread leave room above the factors measured, 1.15 and 2.04.
        let f = Frame::new(Vec3::new(0.5, 1.0, -1.0), Vec3::new(-0.2, 0.4, 1.0), Vec3::Y).expect("not parallel");
        let (u, v) = (0.7, 0.4);
        let cylinder = Cylinder::new(f, 50.0);
        let cone = Cone::new(f, 50.0, 0.5);
        let sphere = Sphere::new(f, 50.0);
        let torus = Torus::new(f, 40.0, 10.0);
        let cases = [
            (gradients_in_cone(&cylinder, cube(cylinder.eval(u, v), 0.1)), 1.5),
            (gradients_in_cone(&cone, cube(cone.eval(u, v), 0.1)), 1.5),
            (gradients_in_cone(&sphere, cube(sphere.eval(u, v), 0.1)), 1.5),
            (gradients_in_cone(&torus, cube(torus.eval(u, v), 0.1)), 2.5),
        ];
        for ((half, spread), factor) in cases {
            assert!(
                half <= factor * spread + ANGULAR_RESOLUTION,
                "{half} against the spread {spread}"
            );
        }
    }

    #[test]
    fn the_conformal_chart_of_a_cylinder_is_the_affine_one_of_its_lengths() {
        // The general fit for the special case of a surface whose lengths are constant: an unrolled mantle.
        let radius = 2.5;
        let cylinder = Surface::Cylinder(crate::Cylinder::new(
            crate::Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
            radius,
        ));
        let region = Box2::new(Vec2::new(0.0, -3.0), Vec2::new(4.0, 5.0));
        let chart = cylinder.conformal_chart(region, Vec2::new(0.025, 0.0125), [crate::CHART_PIECES; 2]);
        let affine = crate::Chart::affine(Vec2::new(radius, 1.0));
        let origin = region.min;
        for uv in [Vec2::new(1.0, 0.0), Vec2::new(3.5, 4.0), Vec2::new(-1.0, 6.0)] {
            let a = chart.to_plane(uv) - chart.to_plane(origin);
            let b = affine.to_plane(uv) - affine.to_plane(origin);
            assert!((a - b).length() < 1e-9, "{uv:?}: {a:?} against {b:?}");
        }
    }

    #[test]
    fn the_lipschitz_constant_is_the_length_of_the_derivative_bounds() {
        // On a cylinder of radius 3, |S_u| = 3 and |S_v| = 1: L = √10. A step of (Δu, Δv) moves the point by at most
        // √(9 · Δu² + Δv²) ≤ L · |(Δu, Δv)|.
        let cylinder = Surface::Cylinder(Cylinder::new(frame(), 3.0));
        let region = Box2::new(Vec2::new(0.0, -1.0), Vec2::new(1.0, 2.0));
        let l = cylinder.lipschitz(region).expect("a constant");
        assert_eq!(l, pm_numerics::sqrt(10.0));
        for (p, q) in [
            (Vec2::new(0.2, 0.0), Vec2::new(0.9, 1.5)),
            (Vec2::ZERO, Vec2::new(1.0, 0.0)),
        ] {
            let apart = cylinder.eval(p.x, p.y).dist(cylinder.eval(q.x, q.y));
            assert!(apart <= l * (p - q).length(), "{apart} between {p:?} and {q:?}");
        }
    }
}
