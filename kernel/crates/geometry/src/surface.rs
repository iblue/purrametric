//! The enum of all surfaces. Stored, referenced by the topology and passed to higher layers is always this enum;
//! it forwards every method of [`SurfaceEval`] to its variant with one `match`.

use std::cmp::Ordering;
use std::f64::consts::FRAC_PI_2;
use std::fmt;
use std::sync::Arc;

use pm_numerics::{
    Bounded, Box2, Box3, Comparison, FIT_ACCURACY, LINEAR_RESOLUTION, Lipschitz, LowerBound, Mat3, Minimum, Newton,
    Placement, Range, SolveError, Transform, UpperBound, Vec2, Vec3, bernstein_product_of, bernstein_product_over,
    classify, compare_exact, compare_parameters, larger_exact, parameter_resolution_at, parameter_step, part_bound,
    part_bounds, same_parameter, sin_cos, smaller_exact, total_order_key,
};
use pm_trace::{Counter, Trace};

use crate::SubdChart;
use crate::approximation::{
    Approximation, HigherDerivativeBounds, KeptApproximation, exact_approximation, taylor_patch,
};
use crate::bernstein::Patch;
use crate::blend_surface::BlendSurface;
use crate::cone::Cone;
use crate::curve::Curve;
use crate::cylinder::Cylinder;
use crate::derivatives::{FIFTH_DERIVATIVES, FOURTH_DERIVATIVES, SurfaceDerivatives};
use crate::domain::{Domain, ParameterAxis};
use crate::eval::{
    AnalyticSurface, DerivativeEnclosures, FirstOrderEnclosures, PCurveEval, SurfaceEval, each_enclosure,
};
use crate::extrusion::ExtrusionSurface;
use crate::fit::FIT_SAMPLES_PER_SPAN;
use crate::frame::Frame;
use crate::guided_loft_surface::GuidedLoftSurface;
use crate::loft_surface::LoftSurface;
use crate::normal_cone::NormalCone;
use crate::nurbs::Nurbs;
use crate::nurbs_surface::NurbsSurface;
use crate::offset_surface::OffsetSurface;
use crate::pcurve::PCurve;
use crate::periodic::{covers_period, periods_between, representative_from};
use crate::piece_memo::PieceMemo;
use crate::pieces::{PIECE_DEGREE, PIECE_POINTS, SQUARED_DEGREE, SQUARED_POINTS};
use crate::plane::Plane;
use crate::singularity::{Singularity, SingularityKind};
use crate::sphere::Sphere;
use crate::squared_distance::SquaredPatchDistance;
use crate::sweep_surface::SweepSurface;
use crate::torus::Torus;

/// How far in space the breaks beside a kink lie from the crossing ([`Surface::breaks_at_kinks`]): twice the accuracy
/// of a fit. A fit leaves out a break that bounds a piece within its accuracy ([`crate::fit_breaks`]); at twice it
/// each piece stays longer than that by a margin for the speed measured on each side.
const KINK_BREAK_DISTANCE: f64 = 2.0 * FIT_ACCURACY;

/// The places along a pole, besides its start, at which the normals there are compared to decide whether the surface
/// is smooth at it ([`Surface::is_smooth_at_pole`]): the ends, the middle and the quarters of the range. The normals
/// at an apex differ everywhere along it, so a few places suffice. Depends on nothing else.
pub const POLE_NORMAL_PLACES: usize = 4;

/// How far beyond a region its joints are asked for, in parameter resolutions ([`Surface::joints_in`]): eight, so that a
/// line at the rim, within a few resolutions of it by the places the region was made of, lies inside what is asked.
const RIM_WINDOW: f64 = 8.0;

/// A surface: one of the analytic types, copied, or a procedural type, shared behind an [`Arc`]. Only the variants of
/// the types that exist are present; a new type is a new variant, and every `match` without a wildcard reports where
/// it has to be handled.
///
/// Invariant: those of the variant. Cloning is cheap: a fixed number of shared handles.
///
/// # Cost
/// 128 bytes (the largest analytic variant plus the tag).
#[derive(Clone, Debug)]
pub enum Surface {
    /// A plane.
    Plane(Plane),
    /// A circular cylinder.
    Cylinder(Cylinder),
    /// A half of a circular cone.
    Cone(Cone),
    /// A sphere.
    Sphere(Sphere),
    /// A torus, also apple and lemon.
    Torus(Torus),
    /// A NURBS surface, shared.
    Nurbs(Arc<NurbsSurface>),
    /// A profile curve swept along a direction.
    Extrusion(Arc<ExtrusionSurface>),
    /// The surface of a blend that does not fold, shared.
    Blend(Arc<BlendSurface>),
    /// A profile curve moved along a plane spine curve and twisted about it, shared.
    Sweep(Arc<SweepSurface>),
    /// The surface through a stack of curve pieces, one per section, shared.
    Loft(Arc<LoftSurface>),
    /// A loft surface moved at each v onto its guides, shared.
    GuidedLoft(Arc<GuidedLoftSurface>),
    /// The surface a distance from a base surface along its normal, shared.
    Offset(Arc<OffsetSurface>),
    /// A chart of a shared subdivision Surface, addressed in local knot coordinates.
    Subd(SubdChart),
}

/// What one look at a piece of the parameter plane of a surface tells of its regularity there: whether S_u × S_v
/// vanishes nowhere in it, so that the surface does not fold ([`Surface::regularity_in`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Regularity {
    /// Regular at every point of the piece.
    Regular,
    /// Not known to be regular all over the piece, to be asked again of its halves.
    Open {
        /// Whether the surface is known to be none at the middle of the piece: an offset surface whose distance has
        /// reached a centre of curvature of its base there, or leaves less than the least size of a feature to one
        /// ([`crate::Principal::clears`]). False where nothing is known of the middle.
        ends_at_middle: bool,
        /// The direction in which halving the piece narrows the bounds most; none where the bounds tell none.
        halve: Option<ParameterAxis>,
    },
}

/// Equal values. Two handles of one shared definition are equal without a comparison of its data: the surface of a
/// face and the surface a curve of its edge lies on are one definition, and so are the surfaces of the faces of a
/// body that were made from each other.
impl PartialEq for Surface {
    fn eq(&self, other: &Surface) -> bool {
        match (self, other) {
            (Surface::Plane(a), Surface::Plane(b)) => a == b,
            (Surface::Cylinder(a), Surface::Cylinder(b)) => a == b,
            (Surface::Cone(a), Surface::Cone(b)) => a == b,
            (Surface::Sphere(a), Surface::Sphere(b)) => a == b,
            (Surface::Torus(a), Surface::Torus(b)) => a == b,
            (Surface::Nurbs(a), Surface::Nurbs(b)) => Arc::ptr_eq(a, b) || a == b,
            (Surface::Subd(a), Surface::Subd(b)) => Arc::ptr_eq(a.net(), b.net()) || a.net() == b.net(),
            (Surface::Extrusion(a), Surface::Extrusion(b)) => Arc::ptr_eq(a, b) || a == b,
            (Surface::Blend(a), Surface::Blend(b)) => Arc::ptr_eq(a, b) || a == b,
            (Surface::Sweep(a), Surface::Sweep(b)) => Arc::ptr_eq(a, b) || a == b,
            (Surface::Loft(a), Surface::Loft(b)) => Arc::ptr_eq(a, b) || a == b,
            (Surface::GuidedLoft(a), Surface::GuidedLoft(b)) => Arc::ptr_eq(a, b) || a == b,
            (Surface::Offset(a), Surface::Offset(b)) => Arc::ptr_eq(a, b) || a == b,
            _ => false,
        }
    }
}

/// Forwards a method to the variant.
macro_rules! each {
    ($self:expr, $s:ident => $body:expr) => {
        match $self {
            Surface::Plane($s) => $body,
            Surface::Cylinder($s) => $body,
            Surface::Cone($s) => $body,
            Surface::Sphere($s) => $body,
            Surface::Torus($s) => $body,
            Surface::Nurbs($s) => $body,
            Surface::Subd(SubdChart { net: $s, .. }) => $body,
            Surface::Extrusion($s) => $body,
            Surface::Blend($s) => $body,
            Surface::Sweep($s) => $body,
            Surface::Loft($s) => $body,
            Surface::GuidedLoft($s) => $body,
            Surface::Offset($s) => $body,
        }
    };
}

impl SurfaceEval for Surface {
    fn eval(&self, u: f64, v: f64) -> Vec3 {
        Trace::count(Counter::SurfaceEvaluations, 1);
        each!(self, s => s.eval(u, v))
    }

    fn derivatives(&self, u: f64, v: f64, order: usize) -> SurfaceDerivatives {
        Trace::count(Counter::SurfaceEvaluations, 1);
        each!(self, s => s.derivatives(u, v, order))
    }

    /// Counted as the evaluations it gives, one per pair.
    fn derivatives_on_grid(
        &self,
        us: &[f64],
        vs: &[f64],
        order: usize,
        visit: impl FnMut(usize, usize, SurfaceDerivatives),
    ) {
        Trace::count(Counter::SurfaceEvaluations, (us.len() * vs.len()) as u64);
        each!(self, s => s.derivatives_on_grid(us, vs, order, visit))
    }

    fn normal(&self, u: f64, v: f64) -> Vec3 {
        each!(self, s => s.normal(u, v))
    }

    fn normal_off_folds(&self, u: f64, v: f64) -> Option<Vec3> {
        each!(self, s => s.normal_off_folds(u, v))
    }

    fn area_density(&self, u: f64, v: f64) -> f64 {
        each!(self, s => s.area_density(u, v))
    }

    /// Counted as the one evaluation of the derivatives it is.
    fn derivatives_and_area_density(&self, u: f64, v: f64) -> (SurfaceDerivatives, f64) {
        Trace::count(Counter::SurfaceEvaluations, 1);
        each!(self, s => s.derivatives_and_area_density(u, v))
    }

    fn periods(&self) -> (Option<f64>, Option<f64>) {
        each!(self, s => s.periods())
    }

    fn domain(&self, within: Box2) -> Domain {
        each!(self, s => s.domain(within))
    }

    fn defined_region(&self) -> Option<Box2> {
        each!(self, s => s.defined_region())
    }

    /// An empty region has an empty box, for every type at this one place: the box of a type needs ranges.
    fn bounding_box(&self, region: Box2) -> Box3 {
        if region.is_empty() {
            return Box3::empty();
        }
        each!(self, s => s.bounding_box(region))
    }

    fn tight_box(&self, region: Box2) -> Box3 {
        if region.is_empty() {
            return Box3::empty();
        }
        each!(self, s => s.tight_box(region))
    }

    fn normal_cone(&self, region: Box2) -> NormalCone {
        each!(self, s => s.normal_cone(region))
    }

    fn extent_along(&self, region: Box2, d: Vec3) -> (f64, f64) {
        each!(self, s => s.extent_along(region, d))
    }

    fn extents_along(&self, region: Box2, ds: &[Vec3]) -> Vec<(f64, f64)> {
        each!(self, s => s.extents_along(region, ds))
    }

    fn derivative_bounds(&self, region: Box2) -> Option<Vec2> {
        each!(self, s => s.derivative_bounds(region))
    }

    /// The guided loft shares the work of its four enclosures; every other type takes the four methods through the
    /// enum ([`each_enclosure`]), as a caller asking for them one by one does, so that the evaluations of its oriented
    /// box are counted alike.
    ///
    /// The surfaces the searches enclose piece by piece keep the enclosures of the pieces asked for ([`PieceMemo`]).
    fn first_order_enclosures(&self, region: Box2) -> FirstOrderEnclosures {
        let enclosed = || match self {
            Surface::GuidedLoft(s) => {
                // The four corners of the oriented box, evaluated within the type.
                Trace::count(Counter::SurfaceEvaluations, 4);
                s.first_order_enclosures(region)
            }
            Surface::Plane(_)
            | Surface::Cylinder(_)
            | Surface::Cone(_)
            | Surface::Sphere(_)
            | Surface::Torus(_)
            | Surface::Nurbs(_)
            | Surface::Subd(_)
            | Surface::Extrusion(_)
            | Surface::Blend(_)
            | Surface::Sweep(_)
            | Surface::Loft(_)
            | Surface::Offset(_) => each_enclosure(self, region),
        };
        match self.piece_memo() {
            Some(memo) => memo.enclosures(region, enclosed),
            None => enclosed(),
        }
    }

    fn higher_derivative_bounds(&self, region: Box2) -> Option<HigherDerivativeBounds> {
        each!(self, s => s.higher_derivative_bounds(region))
    }

    fn partial_bounds_to_fourth(&self, region: Box2) -> Option<[[UpperBound; 5]; 4]> {
        each!(self, s => s.partial_bounds_to_fourth(region))
    }

    fn exact_piece(&self, region: Box2) -> Option<(Patch, UpperBound)> {
        each!(self, s => s.exact_piece(region))
    }

    fn derivative_enclosures(&self, region: Box2) -> Option<DerivativeEnclosures> {
        each!(self, s => s.derivative_enclosures(region))
    }

    fn has_fourth_derivatives(&self) -> bool {
        each!(self, s => s.has_fourth_derivatives())
    }

    fn fourth_derivatives(&self, u: f64, v: f64) -> Option<[Vec3; FOURTH_DERIVATIVES]> {
        each!(self, s => s.fourth_derivatives(u, v))
    }

    fn has_fifth_derivatives(&self) -> bool {
        each!(self, s => s.has_fifth_derivatives())
    }

    fn fifth_derivatives(&self, u: f64, v: f64) -> Option<[Vec3; FIFTH_DERIVATIVES]> {
        each!(self, s => s.fifth_derivatives(u, v))
    }

    fn fifth_derivative_bounds(&self, region: Box2) -> Option<[UpperBound; FIFTH_DERIVATIVES]> {
        each!(self, s => s.fifth_derivative_bounds(region))
    }

    fn spans(&self, region: Box2) -> (Vec<f64>, Vec<f64>) {
        each!(self, s => s.spans(region))
    }

    /// The surfaces the searches enclose piece by piece keep the boxes per range asked for ([`PieceMemo`]): every
    /// projection onto a face asks for those over its range.
    fn span_boxes(&self, region: Box2) -> Vec<Box3> {
        let boxes = || each!(self, s => s.span_boxes(region));
        match self.piece_memo() {
            Some(memo) => memo.span_boxes(region, boxes),
            None => boxes(),
        }
    }

    fn span_widths(&self, u: f64, v: f64) -> Vec2 {
        each!(self, s => s.span_widths(u, v))
    }

    fn singularities(&self, region: Box2) -> Vec<Singularity> {
        each!(self, s => s.singularities(region))
    }

    fn poles(&self) -> Vec<Singularity> {
        each!(self, s => s.poles())
    }

    fn parameter_line(&self, axis: ParameterAxis, at: f64) -> Option<Curve> {
        each!(self, s => s.parameter_line(axis, at))
    }

    fn lengths_depend_on(&self) -> Option<ParameterAxis> {
        each!(self, s => s.lengths_depend_on())
    }

    fn has_principal_parameter_lines(&self, region: Box2) -> bool {
        each!(self, s => s.has_principal_parameter_lines(region))
    }

    fn parameters_are_lengths(&self) -> [bool; 2] {
        each!(self, s => s.parameters_are_lengths())
    }

    fn similar(&self, t: &Transform) -> Option<Surface> {
        if let Surface::Subd(chart) = self {
            return chart.similar(t);
        }
        each!(self, s => s.similar(t))
    }
}

impl Surface {
    /// The exact spline map in this parameter domain, including the placed polynomial
    /// of a subdivision chart. Returns `None` for other representations.
    ///
    /// # Cost
    /// O(1), no allocation.
    pub fn spline_net(&self) -> Option<&Arc<NurbsSurface>> {
        match self {
            Surface::Nurbs(net) => Some(net),
            Surface::Subd(chart) => Some(chart.net()),
            _ => None,
        }
    }

    /// How often a path in the parameter plane from `start` to `end` winds around the surface per periodic direction:
    /// the difference divided by the period, rounded to the nearest whole number ([`periods_between`]); 0 in a
    /// direction that is not periodic. The winding of a loop or of a curve that closes is that of its run from its
    /// start to its end.
    ///
    /// # Preconditions
    /// Both points are finite.
    ///
    /// # Cost
    /// O(1).
    pub fn turns_between(&self, start: Vec2, end: Vec2) -> (i32, i32) {
        let (pu, pv) = self.periods();
        let turns = |from: f64, to: f64, period: Option<f64>| period.map_or(0, |p| periods_between(from, to, p) as i32);
        (turns(start.x, end.x, pu), turns(start.y, end.y, pv))
    }

    /// True if the whole surface bounds a region of space without any edge: a sphere, a torus of any kind (a spindle
    /// closes at its poles), a surface periodic in both directions, and one that is periodic in one direction and ends
    /// in a pole at both ends of the other, e.g. a curve from an axis to the axis turned around it. Only on such a
    /// surface a face without loops is bounded.
    ///
    /// # Cost
    /// O(1), and the poles of the surface ([`SurfaceEval::poles`]) where it is neither a sphere nor a torus nor
    /// periodic in both directions.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Cylinder, Frame, Sphere, Surface};
    ///
    /// assert!(Surface::Sphere(Sphere::new(Frame::WORLD, 2.0)).closes_by_itself());
    /// // A cylinder goes on without end along its axis.
    /// assert!(!Surface::Cylinder(Cylinder::new(Frame::WORLD, 2.0)).closes_by_itself());
    /// ```
    pub fn closes_by_itself(&self) -> bool {
        /// The poles that close a direction: one at each end.
        const ENDS: usize = 2;

        let (pu, pv) = self.periods();
        let between_poles = |axis: ParameterAxis| self.poles().iter().filter(|pole| pole.axis == axis).count() == ENDS;
        matches!(self, Surface::Sphere(_) | Surface::Torus(_))
            || self.is_doubly_periodic()
            || (pu.is_some() && between_poles(ParameterAxis::U))
            || (pv.is_some() && between_poles(ParameterAxis::V))
    }

    /// True if a pole of the surface ([`SurfaceEval::poles`]) contracts its parameter lines along `axis` to a point (the
    /// u lines at the poles of a sphere, at the apex of a cone). How often a closed curve winds along `axis`
    /// ([`Surface::turns_between`]) then says nothing of where it lies on the surface: a curve that passes over the
    /// pole winds once less or once more. Along a direction that no pole closes (around a cylinder, either way around
    /// a ring torus) a closed curve that moves without leaving the surface keeps its turns.
    ///
    /// # Cost
    /// The poles of the surface: none for a closed form without them, a list for one with them.
    pub fn is_closed_by_pole(&self, axis: ParameterAxis) -> bool {
        self.poles().iter().any(|pole| pole.axis == axis)
    }

    /// The change of u and of v that covers `reach` in space around `points`: `reach` over the smallest length of a
    /// unit step at the points ([`parameter_step`]), at most the width of the surface as it is defined
    /// ([`Surface::defined_widths`]) or, on a surface narrower than `reach`, the change that covers `reach` at the
    /// fastest speed of the surface ([`Surface::defined_speeds`]); so unbounded only in a direction without a width
    /// where the step has length zero (a pole), where every change stays within the reach; 0 for a reach of 0, also at
    /// a pole. Conservative only at the points: the length of a step may be smaller elsewhere. The width bounds the
    /// change at a pole and near it alike, so the change is continuous in the speed, with no jump at zero. A point
    /// beyond an end past which the surface is not evaluated ([`Surface::held_at_ends`]: a corner of a box about places
    /// up to that end) counts at that end.
    ///
    /// # Preconditions
    /// At least one point; `reach` ≥ 0.
    ///
    /// # Cost
    /// One evaluation of the first derivatives per point, and once that of [`Surface::held_at_ends`].
    pub fn parameter_reach(&self, points: impl IntoIterator<Item = Vec2>, reach: f64) -> Vec2 {
        let mut points = points.into_iter().peekable();
        assert!(
            points.peek().is_some(),
            "a reach in the parameters is measured at a point at least"
        );
        let slowest = |least: f64, speed: f64| {
            smaller_exact(
                least,
                speed,
                "speeds of the surface at the points, of which the slowest bounds the change; a tie changes nothing",
            )
        };
        let evaluated = self.held_at_ends(Box2::unbounded());
        let least = points.fold(Vec2::new(f64::INFINITY, f64::INFINITY), |least, p| {
            let p = evaluated.held(p);
            let d = self.derivatives(p.x, p.y, 1);
            Vec2::new(
                slowest(least.x, d.at(1, 0).length()),
                slowest(least.y, d.at(0, 1).length()),
            )
        });
        let (widest, fastest) = (self.defined_widths(), self.defined_speeds());
        let change = |speed: f64, widest: f64, fastest: f64| {
            let bound = larger_exact(
                widest,
                parameter_step(reach, fastest).unwrap_or(f64::INFINITY),
                "the width of the surface and the change that covers the reach at its fastest speed, the larger of \
                 which bounds the change; a tie changes nothing",
            );
            smaller_exact(
                parameter_step(reach, speed).unwrap_or(f64::INFINITY),
                bound,
                "a change against what bounds it; a tie changes nothing",
            )
        };
        Vec2::new(
            change(least.x, widest.x, fastest.x),
            change(least.y, widest.y, fastest.y),
        )
    }

    /// The range `uv` grown on every side by the parameter length that covers `reach` in space there
    /// ([`Surface::parameter_reach`] at the corners of the range), cut to the domain of the surface: e.g. how far a
    /// face that may grow is searched beyond its face. In a periodic direction a grown range that covers the period
    /// ([`covers_period`], also one rounding short of it, and every range unbounded at a pole) is one whole period. A
    /// direction without a period along which the surface comes back to itself (a loft over arcs, continued around
    /// their circles) grows by one turn at most ([`crate::LoftSection::one_turn`]), so that no place is searched twice.
    ///
    /// # Preconditions
    /// `uv` is finite; `reach` ≥ 0.
    ///
    /// # Cost
    /// That of [`Surface::parameter_reach`] at four points, and the domain of the grown range.
    pub fn grown_range(&self, uv: Box2, reach: f64) -> Box2 {
        let corners = [
            uv.min,
            uv.max,
            Vec2::new(uv.min.x, uv.max.y),
            Vec2::new(uv.max.x, uv.min.y),
        ];
        let step = self.parameter_reach(corners, reach);
        let (pu, pv) = self.periods();
        let grow = |lo: f64, hi: f64, d: f64, period: Option<f64>| match period {
            Some(p) if covers_period(lo - d, hi + d, p) => (lo, lo + p),
            _ => (lo - d, hi + d),
        };
        let (u0, u1) = grow(uv.min.x, uv.max.x, step.x, pu);
        let (v0, v1) = grow(uv.min.y, uv.max.y, step.y, pv);
        let own = Range::new(uv.min.x, uv.max.x);
        let turn = match (pu, self.as_loft()) {
            (None, Some(loft)) => loft.one_turn(own),
            _ => Range::ALL,
        };
        let u = Range::new(u0, u1).meet_exact(turn).unwrap_or(own);
        self.domain(Box2::new(Vec2::new(u.lo(), v0), Vec2::new(u.hi(), v1)))
            .range
    }

    /// The loft whose sections run along the u of this surface: a loft, the one a guided loft moves, and that of the
    /// base of an offset surface. Empty for every other surface.
    ///
    /// # Cost
    /// O(1).
    fn as_loft(&self) -> Option<&LoftSurface> {
        match self {
            Surface::Loft(s) => Some(s),
            Surface::GuidedLoft(s) => Some(s.loft()),
            Surface::Offset(s) => s.base().as_loft(),
            Surface::Plane(_)
            | Surface::Cylinder(_)
            | Surface::Cone(_)
            | Surface::Sphere(_)
            | Surface::Torus(_)
            | Surface::Nurbs(_)
            | Surface::Subd(_)
            | Surface::Extrusion(_)
            | Surface::Blend(_)
            | Surface::Sweep(_) => None,
        }
    }

    /// The width in u and in v of the range the definition of the surface gives, without its continuation: that of the
    /// knots of a NURBS surface, ∞ in a periodic direction and for every other type. Those have no pole in a direction
    /// without a period (the analytic types have theirs across the periodic u, an extrusion and a blend have regular
    /// sections) or, as a blend surface, end within the model space by their domain.
    ///
    /// # Cost
    /// O(1).
    pub fn defined_widths(&self) -> Vec2 {
        let unbounded = Vec2::new(f64::INFINITY, f64::INFINITY);
        match self {
            Surface::Nurbs(s) | Surface::Subd(SubdChart { net: s, .. }) => {
                let range = s.knot_range();
                let (pu, pv) = s.periods();
                let width = |lo: f64, hi: f64, period: Option<f64>| period.map_or(hi - lo, |_| f64::INFINITY);
                Vec2::new(width(range.min.x, range.max.x, pu), width(range.min.y, range.max.y, pv))
            }
            // An offset surface is defined where its base is.
            Surface::Offset(s) => s.base().defined_widths(),
            Surface::Plane(_)
            | Surface::Cylinder(_)
            | Surface::Cone(_)
            | Surface::Sphere(_)
            | Surface::Torus(_)
            | Surface::Extrusion(_)
            | Surface::Blend(_)
            | Surface::Sweep(_)
            | Surface::Loft(_)
            | Surface::GuidedLoft(_) => unbounded,
        }
    }

    /// The largest length of a unit step in u and in v at the corners of the range the definition of the surface gives:
    /// over the knots of a NURBS surface, in a direction with a width ([`Surface::defined_widths`]); 0 for every other
    /// type, whose changes no width bounds. At the corners a NURBS surface is its control net, and its speed there
    /// stands for the surface: the side of a patch opposite a pole keeps its length.
    ///
    /// # Cost
    /// One evaluation of the first derivatives per corner of a NURBS surface.
    pub fn defined_speeds(&self) -> Vec2 {
        let range = match self {
            Surface::Nurbs(s) | Surface::Subd(SubdChart { net: s, .. }) => s.knot_range(),
            // An offset surface is defined over the knots of its base; its own speeds there stand for it.
            Surface::Offset(s) => match s.base() {
                Surface::Nurbs(base) | Surface::Subd(SubdChart { net: base, .. }) => base.knot_range(),
                _ => return Vec2::ZERO,
            },
            _ => return Vec2::ZERO,
        };
        let corners = [
            range.min,
            range.max,
            Vec2::new(range.min.x, range.max.y),
            Vec2::new(range.max.x, range.min.y),
        ];
        corners.into_iter().fold(Vec2::ZERO, |fastest, p| {
            let d = self.derivatives(p.x, p.y, 1);
            let faster = |a: f64, b: f64| {
                larger_exact(
                    a,
                    b,
                    "speeds at the corners of the surface, the fastest of which stands for it; a tie changes nothing",
                )
            };
            Vec2::new(
                faster(fastest.x, d.at(1, 0).length()),
                faster(fastest.y, d.at(0, 1).length()),
            )
        })
    }

    /// The curve in the parameter plane of the surface through the parameters `exact(t)` of points on it over the range
    /// of `breaks`: a cubic B-spline refined until it lies within [`pm_numerics::FIT_ACCURACY`] of the exact points,
    /// measured in space on the surface ([`Nurbs::fit`]); with `winding` periodic over that range, moving by the
    /// winding per period ([`Nurbs::fit_closed`]). With the largest deviation measured. E.g. the contact curve of a
    /// blend on its support, where the parameters of its points are known but the curve has no closed form in them.
    ///
    /// Over the range of `breaks` the curve lies in the domain of the surface: its control points are held at the ends
    /// beyond which the surface is not evaluated ([`Surface::held_at_ends`]: the data of a blend surface, the poles of
    /// a NURBS surface, the ends of the data a surface on curves is built on), and the curve lies in their convex
    /// hull; the deviation is measured on the held curve. Where `exact` runs along such an end,
    /// the cubic between exact points could otherwise reach beyond it by its error: the curve of a cliff edge on a
    /// blend whose data end at the end of its edge reached 3.8·10⁻¹⁰ beyond them, and the check of the sheet evaluated
    /// the blend there. Nothing moves on a surface without such ends. Where the curve crosses a line across which the first
    /// derivatives of the surface jump it has breaks, between which it turns.
    ///
    /// # Preconditions
    /// As for [`Nurbs::fit`]; `exact` gives places in the domain of the surface; with `winding`, exact(t + period) is
    /// exact(t) + winding, along a direction in which the domain has no end.
    ///
    /// # Errors
    /// As for [`Nurbs::fit`]: [`SolveError::NotConverged`] where the refinement cannot reach the accuracy, e.g. at a
    /// jump of `exact` or where the curve runs through a pole.
    ///
    /// # Cost
    /// That of the fit, two evaluations of the surface per place of measurement.
    pub fn fit_pcurve(
        &self,
        breaks: Vec<f64>,
        winding: Option<Vec2>,
        exact: impl Fn(f64) -> Result<Vec2, SolveError>,
    ) -> Result<(PCurve, f64), SolveError> {
        self.fit_pcurve_over(breaks, winding, exact, None)
    }

    /// As [`Self::fit_pcurve`], evaluating the new places of each round together. A batch includes both
    /// samples of the fit and the places between them. The initial breaks and individual points needed
    /// to locate joints or merge short spans are separate requests.
    ///
    /// # Preconditions
    /// As for [`Self::fit_pcurve`]. The evaluator returns one exact point per parameter in the same order.
    ///
    /// # Errors
    /// As for [`Self::fit_pcurve`], including any error from a batch.
    ///
    /// # Cost
    /// As for [`Self::fit_pcurve`], with O(n) temporary storage for n places in a round.
    pub fn fit_pcurve_batched(
        &self,
        breaks: Vec<f64>,
        winding: Option<Vec2>,
        batch: impl Fn(&[f64]) -> Result<Vec<Vec2>, SolveError>,
    ) -> Result<(PCurve, f64), SolveError> {
        let exact = |t| {
            let points = batch(&[t])?;
            assert_eq!(points.len(), 1, "one point per requested parameter");
            Ok(points[0])
        };
        self.fit_pcurve_over(breaks, winding, exact, Some(&batch))
    }

    /// Fit with the same held controls, kink breaks and spatial deviation for either sampling schedule.
    fn fit_pcurve_over(
        &self,
        breaks: Vec<f64>,
        winding: Option<Vec2>,
        exact: impl Fn(f64) -> Result<Vec2, SolveError>,
        batch: Option<&crate::fit::Batch<'_, Vec2>>,
    ) -> Result<(PCurve, f64), SolveError> {
        let deviation = |_, f: Vec2, e: Vec2| self.eval(f.x, f.y).dist(self.eval(e.x, e.y));
        let domain = self.held_at_ends(Box2::unbounded());
        let hold = |p: Vec2| domain.held(p);
        let breaks = self.breaks_at_kinks(breaks, &exact)?;
        let (curve, error) = Nurbs::fit_over(breaks, winding, hold, exact, deviation, batch)?;
        Ok((PCurve::Nurbs2(Arc::new(curve)), error))
    }

    /// The joints of the surface in `region` or at its rim across which derivatives of the order `order` or below may jump
    /// ([`SurfaceEval::singularities`], which leaves out a line within the parameter resolution of the rim). Both sides
    /// of each lie in the domain of the surface: where the surface ends on a line, with its data or at a pole, there is
    /// no other side whose derivatives could differ.
    ///
    /// # Parameters
    /// - `region`: where the joints are asked for.
    /// - `order`: the highest order, at least 1.
    ///
    /// # Cost
    /// That of [`SurfaceEval::singularities`]; where it names a line that the definition of the surface does not hold
    /// with both sides, the domain of the surface.
    pub fn joints_in(&self, region: Box2, order: usize) -> Vec<Singularity> {
        self.with_both_sides(self.joint_lines(region, order))
    }

    /// The joints of [`Surface::joints_in`] strictly inside `region`, farther than the parameter resolution from its rim
    /// ([`Singularity::is_inside`]): those that something in the region crosses, e.g. a cell of an integral. A line along
    /// the rim is crossed by nothing in it.
    ///
    /// # Parameters
    /// - `region`: where the joints are asked for.
    /// - `order`: the highest order, at least 1.
    ///
    /// # Returns
    /// The lines in the order of [`Surface::joints_in`].
    ///
    /// # Cost
    /// That of [`Surface::joints_in`] without the lines along the rim. On a NURBS surface whose knots hold the region no
    /// domain is asked.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Plane, Surface};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// let plane = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame")));
    /// assert!(plane.joints_inside(Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0)), 3).is_empty());
    /// ```
    pub fn joints_inside(&self, region: Box2, order: usize) -> Vec<Singularity> {
        let mut lines = self.joint_lines(region, order);
        lines.retain(|line| line.is_inside(region));
        self.with_both_sides(lines)
    }

    /// The joints up to `order` in `region` or within a few resolutions of its rim ([`RIM_WINDOW`]), also where the
    /// surface ends on them.
    fn joint_lines(&self, region: Box2, order: usize) -> Vec<Singularity> {
        let wider = |p: Vec2| Vec2::new(parameter_resolution_at(p.x), parameter_resolution_at(p.y)) * RIM_WINDOW;
        let mut lines = self.singularities(Box2::new(
            region.min - wider(region.min),
            region.max + wider(region.max),
        ));
        lines.retain(|line| line.joint_order().is_some_and(|of| of <= order));
        lines
    }

    /// The `lines` both sides of which lie in the domain of the surface. Where the domain is a proof
    /// ([`Surface::proves_its_domain`]), which holds at least the region of the definition, it is asked only for a line
    /// that this region does not hold.
    fn with_both_sides(&self, mut lines: Vec<Singularity>) -> Vec<Singularity> {
        let holds = |range: &Box2, line: &Singularity| {
            let across = line.across();
            let [below, above] = line.sides();
            compare_exact(
                below,
                range.min.component(across),
                "a side of a line, resolutions from it, against an end of the domain",
            ) != Ordering::Less
                && compare_exact(
                    above,
                    range.max.component(across),
                    "a side of a line, resolutions from it, against an end of the domain",
                ) != Ordering::Greater
        };
        let defined = self.proves_its_domain().then(|| self.defined_region()).flatten();
        let mut domain = None;
        lines.retain(|line| {
            defined.as_ref().is_some_and(|region| holds(region, line))
                || holds(domain.get_or_insert_with(|| self.domain(Box2::unbounded()).range), line)
        });
        lines
    }

    /// The smooth sides incident to `uv` for derivatives through `order`.
    /// For each side yield a place for evaluating the limiting derivatives
    /// and the sign of the step from the joint in each affected parameter.
    /// A direction without a joint has no sign and keeps its coordinate.
    ///
    /// The sides are the Cartesian product of the incident intervals in u
    /// and v, in increasing lexicographic order. Coincident joint lines at
    /// parameter resolution contribute one pair of outside limits.
    ///
    /// # Parameters
    /// - `uv` is the station in the parameter plane.
    /// - `order` is the highest requested derivative order.
    ///
    /// # Returns
    /// Each incident evaluation point and the signs of its displacements in u and v.
    ///
    /// # Preconditions
    /// `uv` is a finite place on the Surface and `order` is positive.
    ///
    /// # Cost
    /// One call to [`Surface::joints_in`], then at most four places.
    /// The iterator holds the two pairs of limits without allocating.
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::{Frame, Plane, Surface};
    /// # use pm_numerics::Vec3;
    /// # let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("perpendicular axes");
    /// let plane = Surface::Plane(Plane::new(frame));
    /// use pm_numerics::Vec2;
    ///
    /// let uv = Vec2::new(1.0, 2.0);
    /// // A plane has a single smooth neighbourhood, so neither coordinate moves.
    /// assert_eq!(plane.smooth_sides(uv, 3).collect::<Vec<_>>(), [(uv, [None, None])]);
    /// ```
    pub fn smooth_sides(
        &self,
        uv: Vec2,
        order: usize,
    ) -> impl ExactSizeIterator<Item = (Vec2, [Option<f64>; 2])> + Clone {
        assert!(order > 0, "a derivative order at a joint is positive");
        let mut sides = [None; 2];
        for line in self.joints_in(Box2::from_point(uv), order) {
            let axis = line.across();
            if same_parameter(line.at, uv.component(axis)) {
                let [lo, hi] = line.sides();
                let limits = sides[axis].get_or_insert([lo, hi]);
                limits[0] = smaller_exact(
                    limits[0],
                    lo,
                    "lower endpoint of the union of incident parameter intervals",
                );
                limits[1] = larger_exact(
                    limits[1],
                    hi,
                    "upper endpoint of the union of incident parameter intervals",
                );
            }
        }
        let count = 1 << sides.iter().flatten().count();
        (0..count).map(move |mut index| {
            let mut place = uv;
            let mut signs = [None; 2];
            for (axis, ends) in sides.iter().enumerate().rev() {
                if let Some(ends) = ends {
                    let side = index % 2;
                    index /= 2;
                    place = place.with_component(axis, ends[side]);
                    signs[axis] = Some([-1.0, 1.0][side]);
                }
            }
            (place, signs)
        })
    }

    /// The measured place `uv` moved onto the lines across which derivatives of the order `order` or below may jump
    /// that pass it within `tol` in space: in each parameter the value of the nearest such line, and its own where none
    /// passes so near. A place known no better than within `tol` lies on such a line as well as beside it, and how the
    /// surface goes on around it beyond that distance only the sides of the line tell ([`Surface::smooth_sides`]). On a
    /// pole the parameter that says nothing about the point ([`Surface::pole_axis`]) stays as it is.
    ///
    /// # Parameters
    /// - `uv`: the place, e.g. the foot of a point.
    /// - `order`: the highest order of the derivatives, at least 1.
    /// - `tol`: how far from the place a line may pass, a length in space.
    ///
    /// # Returns
    /// The place on the lines.
    ///
    /// # Preconditions
    /// `uv` is a finite place on the surface; `tol` is not negative.
    ///
    /// # Cost
    /// Nothing on an analytic surface ([`Surface::is_analytic`]), which has no such line. Otherwise that of
    /// [`Surface::grown_range`] and one call to [`Surface::joints_in`]; where a line passes, the test for a pole.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{C1_JOINT_ORDER, Circle, Curve, Frame, Surface};
    /// use pm_geometry::{LoftBlend, LoftSection, LoftSurface, SectionMap};
    /// use pm_numerics::{Range, Vec2, Vec3};
    ///
    /// // A quarter of a cylinder of radius 2 that runs straight on beyond u = 1, where its curvature jumps.
    /// let quarter = |z: f64| {
    ///     let frame = Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel");
    ///     let map = SectionMap::Affine { t_start: 0.0, t_end: std::f64::consts::FRAC_PI_2 };
    ///     LoftSection::new(Curve::Circle(Circle::new(frame, 2.0)), map)
    /// };
    /// let loft = LoftSurface::new(vec![quarter(0.0), quarter(1.0)], LoftBlend::new(&[0.0, 1.0]));
    /// let wall = Surface::Loft(Arc::new(loft.straight_beyond(Range::new(0.0, 1.0))));
    /// // A foot 3e-9 before the line, measured within 1e-5, lies on it; one 0.03 before it does not.
    /// let on = |u: f64| wall.on_joints_within(Vec2::new(u, 0.4), C1_JOINT_ORDER, 1e-5);
    /// assert_eq!(on(1.0 - 1e-9), Vec2::new(1.0, 0.4));
    /// assert_eq!(on(0.99), Vec2::new(0.99, 0.4));
    /// ```
    pub fn on_joints_within(&self, uv: Vec2, order: usize, tol: f64) -> Vec2 {
        if self.is_analytic() {
            return uv;
        }
        let lines = self.joints_in(self.grown_range(Box2::from_point(uv), tol), order);
        if lines.is_empty() {
            return uv;
        }
        let free = self.pole_axis(uv, tol);
        let bound = ParameterAxis::ALL.into_iter().filter(|&axis| free != Some(axis));
        bound.map(ParameterAxis::index).fold(uv, |place, axis| {
            let nearest = lines
                .iter()
                .filter(|line| line.across() == axis)
                .min_by_key(|line| total_order_key((line.at - uv.component(axis)).abs()));
            nearest.map_or(place, |line| place.with_component(axis, line.at))
        })
    }

    /// The breaks of a fit of the places `exact` gives on the surface ([`Surface::fit_pcurve`]), `breaks` with those at its
    /// kinks: where the places cross a line across which the first derivatives of the surface jump, a curve that is
    /// smooth in space turns or changes its speed in the parameter plane. At the crossing and at a chord of
    /// `KINK_BREAK_DISTANCE` in space before and behind it, each by the speed on its side, so that the fit turns between
    /// the three and keeps them. A side gets no break where the curve stands still on it, or where the break would lie
    /// outside the range of `breaks`; no break at all where the places around the crossing stand still. Only an offset
    /// surface has such lines inside a face ([`OffsetSurface`]: a joint of its base one order lower).
    ///
    /// # Parameters
    /// - `breaks`: the breaks, ascending.
    /// - `exact`: the place at a parameter between the first and the last of them.
    ///
    /// # Returns
    /// The breaks, ascending, with the same first and last.
    ///
    /// # Preconditions
    /// At least two breaks; `exact` gives places in the domain of the surface.
    ///
    /// # Errors
    /// Those of `exact`.
    ///
    /// # Cost
    /// Nothing on any other surface; on an offset surface [`FIT_SAMPLES_PER_SPAN`] places per span, the singular lines
    /// over them, and a bisection and three places per crossing.
    pub fn breaks_at_kinks(
        &self,
        breaks: Vec<f64>,
        exact: &impl Fn(f64) -> Result<Vec2, SolveError>,
    ) -> Result<Vec<f64>, SolveError> {
        if !matches!(self, Surface::Offset(_)) {
            return Ok(breaks);
        }
        let mut places = Vec::with_capacity(breaks.len() * FIT_SAMPLES_PER_SPAN);
        for span in breaks.windows(2) {
            for t in part_bounds(span[0], span[1], FIT_SAMPLES_PER_SPAN).skip(usize::from(!places.is_empty())) {
                places.push((t, exact(t)?));
            }
        }
        let region = places
            .iter()
            .fold(Box2::empty(), |all, &(_, p)| all.union(&Box2::from_point(p)));
        if region.is_empty() {
            return Ok(breaks);
        }
        let kinks = self.joints_in(region, 1);
        let mut crossings: Vec<f64> = Vec::new();
        for line in &kinks {
            let side = |p: Vec2| {
                compare_exact(
                    p.component(line.across()),
                    line.at,
                    "a place against a line, which the bisection approaches",
                )
            };
            // The last place off the line, against which a place on the other side of it shows a crossing.
            let mut last: Option<(f64, Ordering)> = None;
            for &(t, p) in &places {
                let here = side(p);
                if here == Ordering::Equal {
                    continue;
                }
                if let Some((from, there)) = last
                    && there != here
                {
                    let (mut before, mut behind) = (from, t);
                    while !same_parameter(before, behind) {
                        let middle = (before + behind) / 2.0;
                        if side(exact(middle)?) == there {
                            before = middle;
                        } else {
                            behind = middle;
                        }
                    }
                    let speed = self.eval(p.x, p.y).dist({
                        let q = exact(from)?;
                        self.eval(q.x, q.y)
                    }) / (t - from);
                    if let Some(guess) = parameter_step(FIT_ACCURACY, speed) {
                        let at = |s: f64| exact(s).map(|q| self.eval(q.x, q.y));
                        let centre = at(behind)?;
                        crossings.push(behind);
                        for sign in [-1.0, 1.0] {
                            let probe = behind + sign * guess;
                            let within = compare_parameters(breaks[0], probe) == Comparison::Less
                                && compare_parameters(probe, breaks[breaks.len() - 1]) == Comparison::Less;
                            if !within {
                                continue;
                            }
                            let chord = centre.dist(at(probe)?);
                            if let Some(step) = parameter_step(KINK_BREAK_DISTANCE, chord / guess) {
                                crossings.push(behind + sign * step);
                            }
                        }
                    }
                }
                last = Some((t, here));
            }
        }
        // A break within the parameter resolution of one that is there already is that one.
        let (first, end) = (breaks[0], breaks[breaks.len() - 1]);
        let inside = |t: &f64| {
            compare_parameters(first, *t) == Comparison::Less && compare_parameters(*t, end) == Comparison::Less
        };
        let mut all = breaks;
        all.extend(crossings.into_iter().filter(inside));
        all.sort_by_key(|&t| total_order_key(t));
        all.dedup_by(|later, earlier| compare_parameters(*earlier, *later) != Comparison::Less);
        Ok(all)
    }

    /// The approximation of the surface over `region` by one polynomial patch in Bernstein form with the same
    /// parametrization, with certified bounds of its deviation in position, in the first derivatives and in the
    /// direction of the normal at equal parameters ([`Approximation`]): for the intersection by subdivision, which
    /// works on the control points of the patches of its regions and widens what it derives from them by the bounds.
    ///
    /// - A NURBS surface over a region within one of its pieces: that piece, exact ([`NurbsSurface::exact_patch`],
    ///   [`crate::DeviationBounds::EXACT`]); an extrusion of a NURBS curve within one piece of it likewise
    ///   ([`ExtrusionSurface::exact_patch`]).
    /// - Otherwise every type with bounds of its higher derivatives ([`SurfaceEval::higher_derivative_bounds`]): the
    ///   bicubic patch of its Taylor polynomial about the middle of `region`, of degree 3 with finite bounds on
    ///   the fourth derivatives and of degree 2 with third order bounds. The deviation falls with the fourth or the
    ///   third power of the size of the region, that of the derivatives one power less (see [`crate::approximation`]).
    ///
    /// With the patch come bounds of the second derivatives of the exact surface and a lower bound of |S_u × S_v| over
    /// `region`, for the curvature of an intersection curve ([`Approximation`]).
    ///
    /// The construction has no target: one patch per region, whose bounds tell how good it is; whoever needs smaller
    /// bounds asks for smaller regions.
    ///
    /// A torus gets the Taylor patch too, with the cone of its normals in closed form, which holds them at its poles
    /// where that of the patch makes no statement: a spindle torus is the one analytic type without a signed distance
    /// (it overlaps itself), so the intersection of two surfaces searches it by its patches like a procedural surface.
    ///
    /// Empty (the caller works with the exact surface) where `region` is empty, unbounded, without a width in a
    /// direction or not wholly in the domain; where the searches do not take the surface over `region` by patches
    /// ([`Surface::has_taylor_patches`]): the other analytic types, which keep their closed forms and enter an
    /// intersection by their signed distance, and an extrusion or a guided loft on a curve on one of them; and where a
    /// type has no bounds of its higher derivatives over `region`: a rational NURBS surface over several pieces, a
    /// sweep across a join of the pieces of its NURBS spine, a guided loft across a joint of the chain of a guide, a
    /// region that reaches beyond the fit of a blend.
    ///
    /// # Cost
    /// One domain, and the exact piece or one evaluation of the derivatives up to the third order with one call of
    /// [`SurfaceEval::higher_derivative_bounds`] (one pass over the parts of `region`); a patch of about 4.6 KB on the
    /// stack, no allocation beyond the parts.
    pub fn approximate(&self, region: Box2) -> Option<Approximation> {
        self.kept_approximation(region).map(|kept| kept.approximation())
    }

    /// [`Surface::approximate`] as it is kept: shared with the memo of the surface, for a search that holds the
    /// approximations of many pieces.
    ///
    /// # Cost
    /// A lookup where the surface kept it; otherwise that of [`Surface::approximate`] and of [`Approximation::kept`].
    pub fn kept_approximation(&self, region: Box2) -> Option<Arc<KeptApproximation>> {
        let build = || {
            self.approximate_over(region)
                .map(|approximation| Arc::new(approximation.kept()))
        };
        match self.piece_memo() {
            Some(memo) => memo.approximation(region, build),
            None => build(),
        }
    }

    /// The memo of what the searches and projections asked of this surface, piece by piece and range by range, for the
    /// types the searches take by subdivision and that have enclosures costly enough to keep: a NURBS, a sweep, a loft,
    /// a guided loft, an offset surface and a blend.
    ///
    /// # Cost
    /// O(1).
    pub(crate) fn piece_memo(&self) -> Option<&PieceMemo> {
        match self {
            Surface::Nurbs(s) | Surface::Subd(SubdChart { net: s, .. }) => Some(&s.memo),
            Surface::Sweep(s) => Some(&s.memo),
            Surface::Loft(s) => Some(&s.memo),
            Surface::GuidedLoft(s) => Some(&s.memo),
            Surface::Offset(s) => Some(s.memo.as_ref()),
            Surface::Blend(s) => Some(s.piece_memo()),
            Surface::Plane(_)
            | Surface::Cylinder(_)
            | Surface::Cone(_)
            | Surface::Sphere(_)
            | Surface::Torus(_)
            | Surface::Extrusion(_) => None,
        }
    }

    /// [`Surface::approximate`] without the memo.
    fn approximate_over(&self, region: Box2) -> Option<Approximation> {
        let wide = |lo: f64, hi: f64| {
            lo.is_finite()
                && hi.is_finite()
                && compare_exact(lo, hi, "the ends of a region as given: only a width is a region") == Ordering::Less
        };
        if !wide(region.min.x, region.max.x) || !wide(region.min.y, region.max.y) {
            return None;
        }
        if !self.has_taylor_patches(region) || !self.domain(region).is_whole(region) {
            return None;
        }
        let exact = |patch: Option<Patch>| patch.map(|p| exact_approximation(p, self.normal_cone(region)));
        match self {
            // No patches, see `has_taylor_patches`.
            Surface::Plane(_) | Surface::Cylinder(_) | Surface::Cone(_) | Surface::Sphere(_) => None,
            // The spindle torus has no signed distance and is searched by its patches; its own cone knows its poles.
            Surface::Torus(t) => taylor_patch(t, region).map(|a| Approximation {
                normal_cone: t.normal_cone(region),
                ..a
            }),
            Surface::Nurbs(s) | Surface::Subd(SubdChart { net: s, .. }) => {
                exact(s.exact_patch(region)).or_else(|| taylor_patch(s.as_ref(), region))
            }
            Surface::Extrusion(s) => exact(s.exact_patch(region)).or_else(|| taylor_patch(s.as_ref(), region)),
            Surface::Blend(s) => taylor_patch(s.as_ref(), region),
            Surface::Sweep(s) => taylor_patch(s.as_ref(), region),
            Surface::Loft(s) => taylor_patch(s.as_ref(), region),
            Surface::GuidedLoft(s) => taylor_patch(s.as_ref(), region),
            Surface::Offset(s) => s.approximation(region),
        }
    }

    /// The squared distance from the surface over `region` as a polynomial of its parameters
    /// ([`SquaredPatchDistance`]), where it is one polynomial or one rational function there: a NURBS surface over a
    /// part of one knot interval in each direction and the extrusion of a NURBS curve over a part of one. Empty for
    /// every other surface and region.
    ///
    /// # Parameters
    /// - `region`: the part of the parameter plane.
    ///
    /// # Preconditions
    /// `region` lies in the domain, is bounded and has a width in both directions.
    ///
    /// # Cost
    /// The extraction of the patch and O(coefficients²) of it: some thousand operations for a bicubic one; one
    /// allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, ExtrusionSurface, Frame, NurbsCurve, Plane, Surface};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// let line = NurbsCurve::bezier(vec![Vec3::ZERO, Vec3::X]).expect("regular");
    /// let square = Surface::Extrusion(ExtrusionSurface::new(Curve::Nurbs(line.into()), Vec3::Z).into());
    /// let region = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
    /// let from = square.squared_distance_over(region).expect("one piece");
    /// assert!(from.nearer_than(Vec3::new(0.5, 2.0, 0.5), 1.99, None).is_none());
    /// assert!(from.nearer_than(Vec3::new(0.5, 2.0, 0.5), 2.01, None).is_some());
    /// // A plane has its closed form instead.
    /// let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"));
    /// assert!(Surface::Plane(plane).squared_distance_over(region).is_none());
    /// ```
    pub fn squared_distance_over(&self, region: Box2) -> Option<SquaredPatchDistance> {
        let patch = match self {
            Surface::Nurbs(s) | Surface::Subd(SubdChart { net: s, .. }) => s.exact_patch(region),
            Surface::Extrusion(s) => s.exact_patch(region),
            Surface::Plane(_)
            | Surface::Cylinder(_)
            | Surface::Cone(_)
            | Surface::Sphere(_)
            | Surface::Torus(_)
            | Surface::Blend(_)
            | Surface::Sweep(_)
            | Surface::Loft(_)
            | Surface::GuidedLoft(_)
            | Surface::Offset(_) => None,
        };
        patch.map(|patch| SquaredPatchDistance::of(&patch))
    }

    /// True where the searches take the surface over `region` by its Taylor patches ([`Surface::approximate`]) and the
    /// curves on it by Taylor pieces ([`crate::Curve::has_taylor_pieces`]), as the searches stand: every type but the
    /// plane, the cylinder, the cone and the sphere, and a surface built on curves as its curves over the region take
    /// Taylor pieces: an extrusion as its profile over the range of u, a guided loft as each of its guides over the
    /// range of the guide that the range of v runs through ([`crate::CurveChain::has_taylor_pieces`]); an offset
    /// surface as its base over the region. A loft and a sweep take them always: their sections, profile and spine are
    /// no curves on surfaces. The four have bounds of their higher derivatives for the proof of the deviation of a
    /// curve on them ([`crate::PieceOnSurface`]), and the searches take them by their exact surfaces; having bounds
    /// does not make a surface take patches, and the bounds and the enclosures of every surface are there for the
    /// proofs whether it takes patches or not. The set states the way of the searches as it is, not a rule: the ring
    /// torus has a signed distance like the four and takes patches all the same. The way is a property of its own apart
    /// from the bounds, as for curves ([`crate::Curve::has_taylor_pieces`]).
    ///
    /// # Preconditions
    /// `region` is bounded.
    ///
    /// # Cost
    /// O(1) for a type alone; for an extrusion that of its profile, for a guided loft that of its guides, O(pieces of
    /// a chain) and the parts of the range where a chain holds a curve on a surface (one allocation).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Plane, Surface, Torus};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    /// let region = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0));
    /// assert!(!Surface::Plane(Plane::new(frame)).has_taylor_patches(region));
    /// assert!(Surface::Torus(Torus::new(frame, 3.0, 1.0)).has_taylor_patches(region));
    /// ```
    pub fn has_taylor_patches(&self, region: Box2) -> bool {
        self.has_taylor_patches_over(|| Some(region))
    }

    /// [`Surface::has_taylor_patches`] over the region `region` gives, asked only by the types whose answer depends on
    /// it (an extrusion, a guided loft); where it gives none, no patches. For a
    /// caller whose region costs (a curve on the surface, whose region over a line in the parameter plane is a domain
    /// and the singular lines of the surface, [`crate::SurfaceCurve::bounds_region`]): the one definition of the
    /// property, with the region found on demand.
    ///
    /// # Preconditions
    /// The region `region` gives is bounded.
    ///
    /// # Cost
    /// As for [`Surface::has_taylor_patches`], and `region` once for an extrusion or a guided loft.
    pub(crate) fn has_taylor_patches_over(&self, region: impl FnOnce() -> Option<Box2>) -> bool {
        match self {
            Surface::Plane(_) | Surface::Cylinder(_) | Surface::Cone(_) | Surface::Sphere(_) => false,
            Surface::Extrusion(s) => region().is_some_and(|r| s.has_taylor_patches(r)),
            Surface::GuidedLoft(s) => region().is_some_and(|r| s.has_taylor_patches(r)),
            // As its base: the offset computes from the base over the same region.
            Surface::Offset(s) => s.base().has_taylor_patches_over(region),
            Surface::Torus(_)
            | Surface::Nurbs(_)
            | Surface::Subd(_)
            | Surface::Blend(_)
            | Surface::Sweep(_)
            | Surface::Loft(_) => true,
        }
    }

    /// True for the analytic types, plane, cylinder, cone, sphere and torus: their evaluations, enclosures and
    /// intersections with lines and circles have closed forms. False for the types defined by curves (NURBS,
    /// extrusion, blend, sweep, loft, guided loft).
    pub fn is_analytic(&self) -> bool {
        match self {
            Surface::Plane(_) | Surface::Cylinder(_) | Surface::Cone(_) | Surface::Sphere(_) | Surface::Torus(_) => {
                true
            }
            Surface::Nurbs(_)
            | Surface::Subd(_)
            | Surface::Extrusion(_)
            | Surface::Blend(_)
            | Surface::Sweep(_)
            | Surface::Loft(_)
            | Surface::GuidedLoft(_)
            | Surface::Offset(_) => false,
        }
    }

    /// True for the types built by a construction along curves, blend, sweep, loft and guided loft, and for the offset
    /// surface, built on another surface: their evaluations run the construction, their enclosures come from interval
    /// arithmetic, and they have no exact polynomial pieces, only certified Taylor patches
    /// ([`Surface::approximate`]). False for the analytic types, NURBS surfaces and extrusions.
    pub fn is_procedural(&self) -> bool {
        match self {
            Surface::Blend(_) | Surface::Sweep(_) | Surface::Loft(_) | Surface::GuidedLoft(_) | Surface::Offset(_) => {
                true
            }
            Surface::Plane(_)
            | Surface::Cylinder(_)
            | Surface::Cone(_)
            | Surface::Sphere(_)
            | Surface::Torus(_)
            | Surface::Nurbs(_)
            | Surface::Subd(_)
            | Surface::Extrusion(_) => false,
        }
    }

    /// The constant radius of the balls whose envelope defines this Surface. Their centres run along a line for a
    /// cylinder, along the middle circle for a torus, and along the curve of centres for a circular blend. A sphere
    /// has one centre.
    ///
    /// # Returns
    /// The radius in model units if the definition supplies one. A fit without a rolling ball definition has none.
    ///
    /// # Cost
    /// O(1), without evaluating the Surface.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Surface, Torus};
    /// use pm_numerics::Vec3;
    ///
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("perpendicular axes");
    /// let rim = Surface::Torus(Torus::new(frame, 10.0, 2.0));
    /// assert_eq!(rim.tube_radius(), Some(2.0));
    /// ```
    pub fn tube_radius(&self) -> Option<f64> {
        match self {
            Surface::Cylinder(c) => Some(c.radius()),
            Surface::Sphere(s) => Some(s.radius()),
            Surface::Torus(t) => Some(t.minor()),
            Surface::Blend(b) => b.tube_radius(),
            Surface::Plane(_)
            | Surface::Cone(_)
            | Surface::Nurbs(_)
            | Surface::Subd(_)
            | Surface::Extrusion(_)
            | Surface::Sweep(_)
            | Surface::Loft(_)
            | Surface::GuidedLoft(_)
            | Surface::Offset(_) => None,
        }
    }

    /// Whether an offset surface can stand on this surface ([`OffsetSurface::on`]): it has fourth derivatives at a
    /// point ([`SurfaceEval::has_fourth_derivatives`]), from which the third ones of the offset come, it bounds its
    /// derivatives up to the fourth order over the regions of its spans
    /// ([`SurfaceEval::higher_derivative_bounds`]), from which the bounds of the offset and the proof of its
    /// regularity come, and it has no pole, where it has no normal from its first derivatives. False for the plane,
    /// the cylinder, the cone, the sphere and the torus, whose offsets are surfaces of their own types, for an offset
    /// surface, whose offset is that of its base, and for a blend surface with a circular or conic profile. A
    /// chamfer carries an offset over its ruled sections. A NURBS surface bounds its fourth derivatives one piece
    /// at a time. The bounds of its offset hold within a pair of knot intervals. At a knot the offset has a joint
    /// one order below that of the surface.
    ///
    /// # Cost
    /// O(1) for the types that carry none; otherwise what the type needs to name its poles.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{Circle, Curve, Cylinder, ExtrusionSurface, Frame, Surface};
    /// use pm_numerics::Vec3;
    ///
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// // The offset of a cylinder is a cylinder; that of the same points as an extrusion is an offset surface.
    /// assert!(!Surface::Cylinder(Cylinder::new(frame, 2.0)).carries_offset());
    /// let extruded = ExtrusionSurface::new(Curve::Circle(Circle::new(frame, 2.0)), Vec3::Z);
    /// assert!(Surface::Extrusion(Arc::new(extruded)).carries_offset());
    /// ```
    pub fn carries_offset(&self) -> bool {
        match self {
            Surface::Plane(_)
            | Surface::Cylinder(_)
            | Surface::Cone(_)
            | Surface::Sphere(_)
            | Surface::Torus(_)
            | Surface::Offset(_) => false,
            Surface::Blend(_)
            | Surface::Nurbs(_)
            | Surface::Subd(_)
            | Surface::Extrusion(_)
            | Surface::Sweep(_)
            | Surface::Loft(_)
            | Surface::GuidedLoft(_) => self.has_fourth_derivatives() && self.poles().is_empty(),
        }
    }

    /// The shift d of the parameter plane under which `other` is this surface: other(u + d.x, v + d.y) = self(u, v)
    /// for every (u, v), within the resolutions ([`pm_numerics::LINEAR_RESOLUTION`] for lengths,
    /// [`pm_numerics::ANGULAR_RESOLUTION`] for axes). Zero for equal surfaces of any type. For two analytic surfaces
    /// of one type whose frames differ by a turn about their common axis and a move along it that keeps the surface:
    /// a plane moved within itself, a cylinder moved along its axis, a cone moved along its axis with its radius at
    /// v = 0 moved with it, a sphere or a torus turned about its axis ([`Frame::along_axis_of`]). Empty otherwise,
    /// also where the two are one point set under another map of the parameters (an axis reversed, a plane turned
    /// within itself) or of different types (a NURBS surface that is a cylinder).
    ///
    /// A curve known in the parameter plane of this surface is then known on `other`, moved by d
    /// ([`crate::PCurveEval::shifted`]), e.g. the curve of an edge on its face carried onto the coincident face of
    /// another body, where an intersection would fit one.
    ///
    /// # Cost
    /// O(1): a comparison of the surfaces, and for two analytic ones an arc tangent.
    pub fn parameter_shift_onto(&self, other: &Surface) -> Option<Vec2> {
        if self == other {
            return Some(Vec2::ZERO);
        }
        match (self, other) {
            (Surface::Plane(a), Surface::Plane(b)) => a.parameter_shift_onto(b),
            (Surface::Cylinder(a), Surface::Cylinder(b)) => a.parameter_shift_onto(b),
            (Surface::Cone(a), Surface::Cone(b)) => a.parameter_shift_onto(b),
            (Surface::Sphere(a), Surface::Sphere(b)) => a.parameter_shift_onto(b),
            (Surface::Torus(a), Surface::Torus(b)) => a.parameter_shift_onto(b),
            _ => None,
        }
    }

    /// True where every parameter line of the surface is a line or a conic: the analytic types
    /// ([`Surface::is_analytic`]) and an extrusion of a line, a circle or an ellipse. Their enclosures and the
    /// intersections of their parameter lines with the analytic surfaces have closed forms.
    pub fn has_conic_parameter_lines(&self) -> bool {
        match self {
            Surface::Extrusion(e) => match e.profile() {
                Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_) => true,
                Curve::Nurbs(_) | Curve::Surface(_) => false,
            },
            Surface::Plane(_)
            | Surface::Cylinder(_)
            | Surface::Cone(_)
            | Surface::Sphere(_)
            | Surface::Torus(_)
            | Surface::Nurbs(_)
            | Surface::Subd(_)
            | Surface::Blend(_)
            | Surface::Sweep(_)
            | Surface::Loft(_)
            | Surface::GuidedLoft(_)
            | Surface::Offset(_) => self.is_analytic(),
        }
    }

    /// The number of the variant in the order of declaration: an order of the types, e.g. for choosing which of two
    /// surfaces enters an intersection by its distance.
    pub fn variant_index(&self) -> u32 {
        match self {
            Surface::Plane(_) => 0,
            Surface::Cylinder(_) => 1,
            Surface::Cone(_) => 2,
            Surface::Sphere(_) => 3,
            Surface::Torus(_) => 4,
            Surface::Nurbs(_) => 5,
            Surface::Subd(_) => 12,
            Surface::Extrusion(_) => 6,
            Surface::Blend(_) => 7,
            Surface::Sweep(_) => 8,
            Surface::Loft(_) => 9,
            Surface::GuidedLoft(_) => 10,
            Surface::Offset(_) => 11,
        }
    }

    /// The identifier of the variant as in the source (e.g. `"GuidedLoft"`): the kind of the surface for the trace and
    /// the tools of developers, without its data.
    ///
    /// # Cost
    /// O(1), no allocation.
    pub fn variant_name(&self) -> &'static str {
        match self {
            Surface::Plane(_) => "Plane",
            Surface::Cylinder(_) => "Cylinder",
            Surface::Cone(_) => "Cone",
            Surface::Sphere(_) => "Sphere",
            Surface::Torus(_) => "Torus",
            Surface::Nurbs(_) => "Nurbs",
            Surface::Subd(_) => "Subd",
            Surface::Extrusion(_) => "Extrusion",
            Surface::Blend(_) => "Blend",
            Surface::Sweep(_) => "Sweep",
            Surface::Loft(_) => "Loft",
            Surface::GuidedLoft(_) => "GuidedLoft",
            Surface::Offset(_) => "Offset",
        }
    }

    /// The surface that is this one over `region`, what lies on it, and runs on beside it as an operation that grows a
    /// face over it needs it: a loft straight on in u from the ends of its definition and of the region
    /// ([`crate::LoftSurface::straight_beyond`]), an offset surface as its base does, and every other surface as it is
    /// defined: the analytic types and what is made of one curve go on as they are, and a NURBS runs out into rays
    /// itself. A sweep goes on as itself too: the faces beside one along its spine lie on it, and their offsets meet
    /// only where each runs on along the other.
    ///
    /// # Parameters
    /// - `region`: the region of the parameter plane something lies on the surface over.
    ///
    /// # Returns
    /// The surface, with the same parameters.
    ///
    /// # Preconditions
    /// `region` is bounded, not empty and lies in the domain.
    ///
    /// # Cost
    /// Two evaluations of each section of a loft.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Plane, Surface};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// let plane = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")));
    /// let region = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0));
    /// assert_eq!(plane.straight_beyond(region), plane);
    /// ```
    pub fn straight_beyond(&self, region: Box2) -> Surface {
        match self {
            Surface::Loft(loft) => Surface::Loft(Arc::new(
                loft.straight_beyond(pm_numerics::Range::new(region.min.x, region.max.x)),
            )),
            Surface::Offset(offset) => OffsetSurface::on(offset.base().straight_beyond(region), offset.distance())
                .map_or_else(|| self.clone(), |straight| Surface::Offset(Arc::new(straight))),
            Surface::Plane(_)
            | Surface::Cylinder(_)
            | Surface::Cone(_)
            | Surface::Sphere(_)
            | Surface::Torus(_)
            | Surface::Nurbs(_)
            | Surface::Subd(_)
            | Surface::Extrusion(_)
            | Surface::Blend(_)
            | Surface::Sweep(_)
            | Surface::GuidedLoft(_) => self.clone(),
        }
    }

    /// True if the parametrization of the surface may fold over itself somewhere in its domain off its poles, S_u × S_v
    /// vanishing along a curve and turning over, by the definition of its type: a blend surface, whose ball may run
    /// along a path of its centre bent more tightly than its radius, which folds the band of its cross sections facing
    /// the centre of curvature of that path while its contact points move on; a sweep surface, whose profile folds
    /// where 1 − κ·x = 0 (κ the curvature of the spine, x the distance of the profile from it towards the centre of
    /// curvature) or where the twist turns it faster than it advances; a loft surface, guided or not, whose sections
    /// may cross each other between them; an offset surface, which folds where its distance reaches a centre of
    /// curvature. Their regularity where they are
    /// used is a precondition of their creators, not a property of the type. The others are regular by their
    /// definition: the analytic types everywhere but at their poles, a NURBS by the proof of its constructor over its
    /// knots and by its domain beyond them, which ends where the extension could fold, and an extrusion by the
    /// precondition on its profile that its constructor establishes (P′ × d ≠ 0).
    pub fn can_fold(&self) -> bool {
        match self {
            Surface::Blend(_) | Surface::Sweep(_) | Surface::Loft(_) | Surface::GuidedLoft(_) | Surface::Offset(_) => {
                true
            }
            Surface::Plane(_)
            | Surface::Cylinder(_)
            | Surface::Cone(_)
            | Surface::Sphere(_)
            | Surface::Torus(_)
            | Surface::Nurbs(_)
            | Surface::Subd(_)
            | Surface::Extrusion(_) => false,
        }
    }

    /// What one look at `piece` tells of whether the surface is regular there, for whoever halves a region down to the
    /// places at which it folds.
    ///
    /// The cone of the normals ([`SurfaceEval::normal_cone`]) bounds every S_u × S_v over the piece: where it is
    /// narrower than a quarter turn they lie on one side of a plane, and none vanishes. An offset surface has the
    /// normal of its base on both sides of a centre of curvature, while its S_u × S_v turns over there, so that its
    /// cone tells nothing: it is asked for the centres themselves ([`OffsetSurface::regularity_in`]).
    ///
    /// # Returns
    /// [`Regularity::Open`] is no proof that the surface folds in the piece, unless it tells so of the middle.
    ///
    /// # Preconditions
    /// `piece` is bounded and not empty; on an offset surface it lies in the domain and in one smooth span
    /// ([`SurfaceEval::span_regions`]).
    ///
    /// # Cost
    /// The cone, or that of [`OffsetSurface::regularity_in`].
    ///
    /// # Examples
    /// ```
    /// # use std::sync::Arc;
    /// use pm_geometry::{Circle, Curve, ExtrusionSurface, Frame, OffsetSurface, Regularity, Surface, SurfaceEval};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// # let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// # let circle = Curve::Circle(Circle::new(frame, 2.0));
    /// let side = Surface::Extrusion(Arc::new(ExtrusionSurface::new(circle, Vec3::Z)));
    /// let past = Surface::Offset(Arc::new(OffsetSurface::on(side.clone(), -3.0).expect("carried")));
    /// let piece = Box2::new(Vec2::ZERO, Vec2::new(0.1, 1.0));
    /// assert_eq!(side.regularity_in(piece), Regularity::Regular);
    /// // Past the axis the offset is turned over, although its normals are those of the side.
    /// assert_eq!(past.normal_cone(piece), side.normal_cone(piece));
    /// assert!(matches!(past.regularity_in(piece), Regularity::Open { ends_at_middle: true, .. }));
    /// ```
    pub fn regularity_in(&self, piece: Box2) -> Regularity {
        if let Surface::Offset(offset) = self {
            return offset.regularity_in(piece);
        }
        let one_sided = compare_exact(
            self.normal_cone(piece).half_angle(),
            FRAC_PI_2,
            "a bound of the normals against the right angle from which they may point apart: the bound encloses them, \
             and a cone of a right angle may hold opposite normals at its rim",
        ) == Ordering::Less;
        if one_sided {
            Regularity::Regular
        } else {
            Regularity::Open {
                ends_at_middle: false,
                halve: None,
            }
        }
    }

    /// True if the surface is proven defined and regular over the whole of `region`: its domain holds the region
    /// ([`Domain::is_whole`]: no end and no pole within it), and where its type can fold ([`Surface::can_fold`]) the
    /// proof of the type holds: a sweep surface lies on the side of its folds on which its spine lies
    /// ([`SweepSurface::runs_forward_over`]), an offset surface clears the centres of curvature of its base
    /// ([`OffsetSurface::is_regular_over`]). A blend, a loft and a guided loft have no such proof
    /// and are not proven. For whoever takes a surface where a face needs it without a face lying on it there, e.g. the
    /// base of the image of a face under a local operation; the surface of a face is regular where the face lies, by
    /// its creator.
    ///
    /// # Returns
    /// False is no proof that the surface ends or folds within the region.
    ///
    /// # Preconditions
    /// `region` is bounded and not empty.
    ///
    /// # Cost
    /// The domain; for a sweep surface or an offset surface its proof.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Cone, Frame, Surface};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// // A cone of radius 2 at v = 0 and half angle 0.5 has its apex at v = −2 / sin 0.5 ≈ −4.17.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let cone = Surface::Cone(Cone::new(frame, 2.0, 0.5));
    /// let region = |v0: f64| Box2::new(Vec2::new(0.0, v0), Vec2::new(1.0, 1.0));
    /// assert!(cone.is_proven_regular_over(region(-4.0)));
    /// assert!(!cone.is_proven_regular_over(region(-5.0)));
    /// ```
    pub fn is_proven_regular_over(&self, region: Box2) -> bool {
        if !self.domain(region).is_whole(region) {
            return false;
        }
        match self {
            Surface::Sweep(sweep) => sweep.runs_forward_over(region),
            Surface::Offset(offset) => offset.is_regular_over(region),
            Surface::Blend(_) | Surface::Loft(_) | Surface::GuidedLoft(_) => false,
            Surface::Plane(_)
            | Surface::Cylinder(_)
            | Surface::Cone(_)
            | Surface::Sphere(_)
            | Surface::Torus(_)
            | Surface::Nurbs(_)
            | Surface::Subd(_)
            | Surface::Extrusion(_) => true,
        }
    }

    /// The move along a pole by which the boundary of a region in the parameter plane runs from `end`, where one of
    /// its curves ends, to `next`, where the next begins: along the coordinate that contracts at the pole, less than a
    /// period, the way that keeps the region on its left (`left`) or on its right.
    ///
    /// At a pole every value of the coordinate that contracts there is the same point, so two curves of a loop that
    /// meet there may lie apart along it by any amount, and the curves alone do not say which way the loop runs
    /// between them. The region lies on the side of the pole line on which the curve before it lies: below the north
    /// pole of a sphere, so its boundary runs back in u along it (left of +u is +v), forward along the south pole.
    /// Two curves whose gap along the pole is whole periods within the tolerance at the lever of the curve before
    /// (the distance its angle opens there) meet without a move: a gap that small leaves a region thinner than the
    /// tolerance between them.
    ///
    /// # Parameters
    /// - `end`: the end of a curve of the loop, in the parameter plane.
    /// - `next`: the start of the next curve, in any copy of the parameter plane.
    /// - `inside`: a point of the curve that ends at `end` away from its ends, e.g. its middle: the side of the pole
    ///   line it lies on is the side of the region, and the speed of the contracting coordinate there the lever.
    /// - `tol`: the distance within which `end` lies on a pole (the tolerance of the vertex there), and within which
    ///   a gap at the lever counts as none, in model units.
    /// - `left`: the region lies left of the curves in the parameter plane (a face facing outwards).
    ///
    /// # Returns
    /// The contracting coordinate (0 for u, 1 for v) and the move along it, in [0, P) or (−P, 0]; empty where `end`
    /// lies on no pole within `tol` along a periodic coordinate, where the gap counts as none, and where `inside`
    /// lies on the pole line itself (a curve along it, which has no side).
    ///
    /// # Cost
    /// O(1) where the gap is whole periods exactly; otherwise the test for a pole ([`Surface::pole_axis`]), and the
    /// first derivatives at `inside`.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::{FRAC_PI_2, PI};
    ///
    /// use pm_geometry::{Frame, Sphere, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// let sphere = Surface::Sphere(Sphere::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"), 1.0));
    /// // Up the meridian at u = 3π/2 to the north pole, on down the one at u = 5π/2 = π/2: the hemisphere on the left
    /// // lies at u < 3π/2, so the loop runs back half a turn along the pole, not forward.
    /// let (end, next, inside) = (Vec2::new(1.5 * PI, FRAC_PI_2), Vec2::new(2.5 * PI, FRAC_PI_2), Vec2::new(1.5 * PI, 0.0));
    /// let (axis, step) = sphere.pole_move(end, next, inside, 1e-5, true).expect("a jump at a pole");
    /// assert_eq!(axis, 0);
    /// assert!((step + PI).abs() < 1e-12);
    /// ```
    pub fn pole_move(&self, end: Vec2, next: Vec2, inside: Vec2, tol: f64, left: bool) -> Option<(usize, f64)> {
        let gap = next - end;
        // Whole periods within the parameter resolution in every periodic coordinate: a junction off a pole, or one
        // without a move along it, decided without evaluating the surface (the gap at any lever stays far below a
        // tolerance).
        let (pu, pv) = self.periods();
        let whole = |g: f64, p: Option<f64>| p.is_none_or(|p| same_parameter(g, p * periods_between(0.0, g, p)));
        if whole(gap.x, pu) && whole(gap.y, pv) {
            return None;
        }
        let axis = self.pole_axis(end, tol)?;
        let k = axis.index();
        let period = match (k, (pu, pv)) {
            (0, (Some(p), _)) | (1, (_, Some(p))) => p,
            _ => return None,
        };
        let g = gap.component(k);
        let frac = g - period * periods_between(0.0, g, period);
        let d = self.derivatives(inside.x, inside.y, 1);
        let lever = if k == 0 { d.at(1, 0) } else { d.at(0, 1) }.length();
        // The gap opens at the lever of the curve before as an angle does: within the tolerance it is none.
        match classify(frac.abs() * lever, tol) {
            Comparison::Less | Comparison::Within => return None,
            Comparison::Greater => {}
        }
        // The side of the pole line the curve before lies on, the side of the region there; on the line it has none.
        let beyond = axis.beyond_line(end, inside)?;
        // Left of +u is +v, left of +v is −u.
        let forward = (beyond == (k == 0)) == left;
        let step = if forward {
            representative_from(g, 0.0, period)
        } else {
            -representative_from(-g, 0.0, period)
        };
        Some((k, step))
    }

    /// True if the surface is smooth at the pole `pole` as far as a piece over `range` along it reaches: the normals at
    /// the pole ([`SurfaceEval::normal`], the limits along the lines into it) agree over the range within the linear
    /// resolution over `lever` (angle times lever), compared at [`POLE_NORMAL_PLACES`] + 1 places of the range, ends
    /// included. The pole of a sphere, whose normal there is its axis, is smooth; the apex of a cone, where the
    /// normals of its generators differ by twice its half angle, is not.
    ///
    /// # Parameters
    /// - `pole`: a pole of the surface ([`SurfaceEval::poles`]).
    /// - `range`: the range of the coordinate along the pole that a piece reaches, e.g. the box of a Face along it.
    /// - `lever`: the size over which a tangent plane that turns by the angle between two normals matters.
    ///
    /// # Preconditions
    /// `pole` is a pole of the surface; the range is finite.
    ///
    /// # Cost
    /// [`POLE_NORMAL_PLACES`] + 1 normals.
    pub fn is_smooth_at_pole(&self, pole: &Singularity, range: (f64, f64), lever: f64) -> bool {
        assert!(
            pole.kind == SingularityKind::Pole,
            "a pole of the surface, got {pole:?}"
        );
        let normal = |k: usize| {
            let along = part_bound(range.0, range.1, POLE_NORMAL_PLACES, k);
            let uv = Vec2::ZERO
                .with_component(pole.axis.index(), along)
                .with_component(pole.across(), pole.at);
            self.normal(uv.x, uv.y) * lever.abs()
        };
        let first = normal(0);
        (1..=POLE_NORMAL_PLACES).all(|k| normal(k).coincides(first, LINEAR_RESOLUTION))
    }

    /// The direction of S_u at `uv`; where u contracts there to a pole within `tol` ([`Surface::pole_axis`]), where S_u
    /// vanishes, its limit along the line of constant u from the side of `inside`: near the pole S_u ≈ (v − v_pole)
    /// S_uv, so the limit is the direction of S_uv, turned round where `inside` lies below the pole in v
    /// ([`ParameterAxis::beyond_line`]). E.g. the x direction of a sketch whose origin lies at the top of a dome. None
    /// where S_u, or at a pole S_uv, vanishes, and at a pole where `inside` lies on its line.
    ///
    /// # Cost
    /// The first derivatives at `uv`; at a pole the test for one and the second derivatives.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::FRAC_PI_2;
    ///
    /// use pm_geometry::{Frame, Sphere, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// let sphere = Surface::Sphere(Sphere::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"), 1.0));
    /// // At the north pole along u = 0, coming from below: the direction of +y, as S_u is just below the pole.
    /// let x = sphere.u_direction(Vec2::new(0.0, FRAC_PI_2), Vec2::new(0.0, 1.0), 1e-9).expect("the limit");
    /// assert!(x.coincides(Vec3::Y, 1e-12));
    /// ```
    pub fn u_direction(&self, uv: Vec2, inside: Vec2, tol: f64) -> Option<Vec3> {
        if self.pole_axis(uv, tol) != Some(ParameterAxis::U) {
            return self.derivatives(uv.x, uv.y, 1).at(1, 0).normalized();
        }
        let mixed = self.derivatives(uv.x, uv.y, 2).at(1, 1).normalized()?;
        Some(if ParameterAxis::U.beyond_line(uv, inside)? {
            mixed
        } else {
            -mixed
        })
    }

    /// True if `uv` lies on a pole within `tol` ([`Surface::pole_axis`]). There every value of the coordinate along the
    /// contracting line is the same point, and a curve may pass from one to another.
    ///
    /// # Cost
    /// As [`Surface::pole_axis`].
    pub fn is_pole(&self, uv: Vec2, tol: f64) -> bool {
        self.pole_axis(uv, tol).is_some()
    }

    /// Where `uv` lies on a pole within `tol`: the direction whose parameter line contracts there, the coordinate that
    /// says nothing about the point; empty off a pole. The poles are those the surface names ([`SurfaceEval::poles`]:
    /// the apex of a cone, the poles of a sphere and of a spindle torus, a side of a NURBS surface that is one point);
    /// `uv` lies on one if the point of its line at `uv` lies within `tol` of the point at `uv`. Lines along u before
    /// those along v.
    ///
    /// # Cost
    /// None for a surface without poles; otherwise an evaluation at `uv` and one per pole.
    pub fn pole_axis(&self, uv: Vec2, tol: f64) -> Option<ParameterAxis> {
        self.pole_at(uv, tol).map(|(_, axis)| axis)
    }

    /// The pole on which `uv` lies within `tol`, as [`Surface::pole_axis`] decides it: its index in the list of
    /// [`SurfaceEval::poles`] and the direction whose parameter line contracts there; empty off a pole. Two places on
    /// the same pole are one point of the surface, at any values of the coordinate along the line, also a period apart;
    /// places on different poles of one surface (the two poles of a sphere) are not.
    ///
    /// # Cost
    /// As [`Surface::pole_axis`].
    pub fn pole_at(&self, uv: Vec2, tol: f64) -> Option<(usize, ParameterAxis)> {
        let poles = self.poles();
        if poles.is_empty() {
            return None;
        }
        let p = self.eval(uv.x, uv.y);
        poles
            .into_iter()
            .enumerate()
            .find(|(_, s)| {
                let on = uv.with_component(s.across(), s.at);
                self.eval(on.x, on.y).coincides(p, tol)
            })
            .map(|(i, s)| (i, s.axis))
    }

    /// True if the curve `pcurve` of the parameter plane lies in the domain of the surface over [t0, t1]
    /// ([`SurfaceEval::domain`]), up to the change of the parameters that covers `reach` in space at the sides of the
    /// domain ([`Surface::parameter_reach`]): it runs past no pole and beyond no other end of the surface. A curve that
    /// runs on straight beyond a pole of a sphere (a meridian beyond v = π/2) names points of the surface that lie
    /// across the pole, at u + π, by parameters outside the domain: no curve of a lane, which has to change its u at the
    /// pole. A curve that ends on a pole lies in the domain, also where the step across the pole has no length at all
    /// there (a ruling of a cone that ends exactly on its apex), so that the change that covers the reach has no bound
    /// in that direction.
    ///
    /// # Parameters
    /// - `reach`: how far in space the curve may lie beyond an end, e.g. the tolerance of its edge, which covers the
    ///   rounding and the fit of a curve that ends on a pole.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both in the domain of `pcurve`; `reach` ≥ 0.
    ///
    /// # Cost
    /// The box of the curve ([`PCurveEval::bounding_box`]), the domain of the surface over it, and the first
    /// derivatives at two corners of that domain. The box is conservative: where it is loose (the hull of a NURBS
    /// curve), a curve close to an end may count as beyond it.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Line2, PCurve, Sphere, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    /// use std::f64::consts::FRAC_PI_2;
    ///
    /// let sphere = Surface::Sphere(Sphere::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"), 10.0));
    /// // A meridian at u = 0, v = t.
    /// let meridian = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(0.0, 1.0)));
    /// assert!(sphere.holds_pcurve(&meridian, (-FRAC_PI_2, FRAC_PI_2), 1e-5));
    /// assert!(!sphere.holds_pcurve(&meridian, (0.0, FRAC_PI_2 + 0.1), 1e-5));
    /// ```
    pub fn holds_pcurve(&self, pcurve: &PCurve, (t0, t1): (f64, f64), reach: f64) -> bool {
        assert!(
            compare_exact(
                t0,
                t1,
                "the ends of a range as given, whose order the precondition states"
            ) != Ordering::Greater,
            "a curve is held over a range t0 <= t1, got [{t0}, {t1}]"
        );
        let bounds = pcurve.bounding_box(t0, t1);
        let range = self.domain(bounds).range;
        if range.is_empty() {
            return false;
        }
        let slack = self.parameter_reach([range.min, range.max], reach);
        // How far the curve lies beyond a side of the domain, against the change that covers the reach there. That
        // change has no bound across a pole whose step has no length (around the axis at the apex of a cone): every
        // change stays within the reach there, and nothing lies beyond.
        let held = |beyond: f64, slack: f64| {
            !slack.is_finite()
                || match classify(beyond, slack) {
                    Comparison::Less | Comparison::Within => true,
                    Comparison::Greater => false,
                }
        };
        held(range.min.x - bounds.min.x, slack.x)
            && held(bounds.max.x - range.max.x, slack.x)
            && held(range.min.y - bounds.min.y, slack.y)
            && held(bounds.max.y - range.max.y, slack.y)
    }

    /// The box `b` cut at the sides beyond which the surface is not evaluated: evaluating the surface within the
    /// result, up to the parameter resolution at its sides, is always admissible, beyond them a violated precondition.
    /// The sides of a NURBS surface that are poles, which it does not continue; the ends of the data of a blend surface
    /// in u ([`BlendSurface::data_range`]), beyond which it has no points; and where a surface built on curves reaches
    /// an end beyond which such a curve is not evaluated ([`crate::CurveEval::held_range`], e.g. the data of an
    /// intersection): an extrusion in u by its profile, a sweep in u by its profile and in v by its spine and by the
    /// reach of the reference of its frame ([`crate::SweepMotion::reach`]), a loft in u
    /// by its sections and a guided loft besides in v by its guides. The analytic surfaces evaluate beyond every end of
    /// a range, as does every surface on curves that do; for them `b` comes back with every bit.
    ///
    /// An empty box means that the surface is provably evaluated nowhere in `b`. It arises only from a curve on a
    /// surface the surface is built on, whose held range nothing proves ([`crate::CurveEval::held_range`] empty: no
    /// place of its curve in the parameter plane lies in the held box of its own surface where it is asked); whoever
    /// takes the box checks it for that before using it.
    ///
    /// Not the same question as [`SurfaceEval::domain`]: its reasons say why a range ends, not whether the surface is
    /// evaluated beyond ([`crate::DomainLimit::Pole`] ends a cone, which goes on beyond its apex, and a NURBS surface,
    /// which does not go on beyond its pole). The box of a curve in the parameter plane is conservative by the
    /// parameter resolution; a range taken from it stays on the surface.
    ///
    /// # Preconditions
    /// `b` meets the range of the knots of a NURBS surface and the data of a blend surface.
    ///
    /// # Cost
    /// O(1); O(sections) for a loft; for a guided loft up to four inversions of the run per guide, once; for a surface
    /// on a curve on a surface the held range of that curve, found once ([`crate::SurfaceCurve`]).
    pub fn held_at_ends(&self, b: Box2) -> Box2 {
        match self {
            Surface::Nurbs(n) | Surface::Subd(SubdChart { net: n, .. }) => n.held_at_ends(b),
            Surface::Blend(blend) => blend.held_at_ends(b),
            Surface::Extrusion(e) => e.held_at_ends(b),
            Surface::Sweep(s) => s.held_at_ends(b),
            Surface::Loft(l) => l.held_at_ends(b),
            Surface::GuidedLoft(g) => g.held_at_ends(b),
            Surface::Offset(o) => o.held_at_ends(b),
            Surface::Plane(_) | Surface::Cylinder(_) | Surface::Cone(_) | Surface::Sphere(_) | Surface::Torus(_) => b,
        }
    }

    /// Whether the surface is evaluated at `uv`, each coordinate up to the parameter resolution: whether the place lies
    /// in the part of the parameter plane the surface has data for ([`Surface::held_at_ends`]). The question before a
    /// surface is asked at the parameters of another, whose data may reach farther.
    ///
    /// # Parameters
    /// - `uv`: the place in the parameter plane.
    ///
    /// # Returns
    /// True on every analytic surface; false beyond the data of a blend, beyond the knots of a NURBS surface and beyond
    /// the ends of the curves another surface is built on.
    ///
    /// # Preconditions
    /// No coordinate of `uv` is NaN.
    ///
    /// # Cost
    /// That of [`Surface::held_at_ends`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Plane, Surface};
    /// use pm_numerics::Vec2;
    ///
    /// // A plane goes on without end.
    /// let plane = Surface::Plane(Plane::new(Frame::WORLD));
    /// assert!(plane.evaluated_at(Vec2::new(1e6, -1e6)));
    /// ```
    pub fn evaluated_at(&self, uv: Vec2) -> bool {
        let held = self.held_at_ends(Box2::unbounded());
        let within = |lo: f64, hi: f64, x: f64| Range::new(lo, hi).holds(x) == Placement::Within;
        !held.is_empty() && within(held.min.x, held.max.x, uv.x) && within(held.min.y, held.max.y, uv.y)
    }

    /// (u, v) of the foot of `p` in closed form on an analytic surface ([`AnalyticSurface::uv_of`]): periodic
    /// directions unrolled to lie nearest to `near`. Empty for every other surface, which has no closed form.
    pub fn uv_of(&self, p: Vec3, near: Vec2) -> Option<Vec2> {
        Some(match self {
            Surface::Plane(s) => s.uv_of(p, near),
            Surface::Cylinder(s) => s.uv_of(p, near),
            Surface::Cone(s) => s.uv_of(p, near),
            Surface::Sphere(s) => s.uv_of(p, near),
            Surface::Torus(s) => s.uv_of(p, near),
            Surface::Nurbs(_)
            | Surface::Subd(_)
            | Surface::Extrusion(_)
            | Surface::Blend(_)
            | Surface::Sweep(_)
            | Surface::Loft(_)
            | Surface::GuidedLoft(_)
            | Surface::Offset(_) => {
                return None;
            }
        })
    }

    /// (u, v) of a foot of `p` on the surface, within `region`.
    ///
    /// On an analytic surface the foot is in closed form ([`Surface::uv_of`]): the nearest point of the whole surface,
    /// periodic directions unrolled to lie nearest to `start`, where an end of the surface (the apex of a cone, the end
    /// of the arc of a spindle) can be that nearest point. Where it lies outside `region`, and on every other surface,
    /// the foot is sought by Newton on the gradient of ½·|S − p|² from `start` clamped into `region`
    /// ([`SurfaceDerivatives::squared_distance_derivatives`]), until each component of the gradient is below `accuracy`
    /// times the speed of its own direction at the start, |S_u| or |S_v|, so `accuracy` is a distance along the surface
    /// in both directions. Newton finds a foot of the nearest kind, not surely the nearest point: a projection seeks it
    /// from several starts.
    ///
    /// The closed form is the special case of Newton: from a `start` near a foot both agree within `accuracy`; from a
    /// far one Newton may end at a farther stationary point (on another sheet of a torus, at the far side of a
    /// cylinder) or fail, where the closed form gives the nearest point.
    ///
    /// # Parameters
    /// - `p`: the point in space.
    /// - `start`: the (u, v) near which periodic directions are unrolled, and Newton starts; a start far off finds
    ///   another foot or none where Newton runs.
    /// - `region`: the parameter range the foot stays in. A foot beyond it comes back on its rim.
    /// - `accuracy`: the distance along the surface that counts as there for Newton, in model units; the closed form
    ///   is exact.
    ///
    /// # Returns
    /// The (u, v) of the foot.
    ///
    /// # Preconditions
    /// `region` is not empty and lies within the ends beyond which the surface is not evaluated
    /// ([`Surface::held_at_ends`]), where Newton evaluates it on its way; `accuracy` > 0.
    ///
    /// # Errors
    /// Only where Newton runs: [`SolveError::Singular`] where both derivatives vanish at the start (no scale to measure
    /// along) or the Hessian restricted to the unknowns not held on the rim is singular; [`SolveError::Beyond`] where
    /// the nearest point lies beyond `region` and Newton ends on its rim, held there and converged along it
    /// ([`Newton::minimize`]; [`Surface::foot_within`] gives that place); [`SolveError::NotConverged`] if Newton does not
    /// converge.
    ///
    /// # Cost
    /// On an analytic surface one closed form (an arc tangent or two, no evaluation of the surface). Where Newton runs,
    /// one evaluation of the second derivatives per step and one at the start, which also gives the scale. No
    /// allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Plane, Surface};
    /// use pm_numerics::{Box2, LINEAR_RESOLUTION, Vec2, Vec3};
    ///
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let plane = Surface::Plane(Plane::new(frame));
    /// let region = Box2::new(Vec2::new(-10.0, -10.0), Vec2::new(10.0, 10.0));
    ///
    /// let uv = plane
    ///     .foot(Vec3::new(3.0, 4.0, 7.0), Vec2::ZERO, region, LINEAR_RESOLUTION)
    ///     .expect("a plane has a regular Hessian");
    /// assert!((uv.x - 3.0).abs() < 1e-9 && (uv.y - 4.0).abs() < 1e-9);
    /// ```
    pub fn foot(&self, p: Vec3, start: Vec2, region: Box2, accuracy: f64) -> Result<Vec2, SolveError> {
        self.foot_within(p, start, region, accuracy)
            .and_then(Minimum::or_beyond)
    }

    /// [`Surface::foot`] with the place where the nearest point within `region` lies on its rim: where the foot lies
    /// beyond `region`, the place on its rim where Newton ends held, converged along it ([`Newton::minimum_from`]),
    /// the nearest point within `region` to first order. E.g. the place of a point of a curve that runs along a side
    /// the surface does not continue, a rounding beyond it.
    ///
    /// # Parameters
    /// As for [`Surface::foot`].
    ///
    /// # Returns
    /// [`Minimum::Stationary`] with the (u, v) of the foot where [`Surface::foot`] gives it, [`Minimum::OnBounds`] with
    /// the (u, v) on the rim of `region` where it reports [`SolveError::Beyond`].
    ///
    /// # Preconditions
    /// As for [`Surface::foot`].
    ///
    /// # Errors
    /// Those of [`Surface::foot`] but [`SolveError::Beyond`].
    ///
    /// # Cost
    /// As for [`Surface::foot`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Plane, Surface};
    /// use pm_numerics::{Box2, LINEAR_RESOLUTION, Minimum, Vec2, Vec3};
    ///
    /// // A point beside the plane over x ≤ 2: its foot (3, 4) lies beyond, the nearest place within is (2, 4).
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let plane = Surface::Plane(Plane::new(frame));
    /// let region = Box2::new(Vec2::new(-10.0, -10.0), Vec2::new(2.0, 10.0));
    /// let found = plane.foot_within(Vec3::new(3.0, 4.0, 7.0), Vec2::ZERO, region, LINEAR_RESOLUTION);
    /// let Ok(Minimum::OnBounds(uv)) = found else { panic!("on the rim, got {found:?}") };
    /// assert!((uv.x - 2.0).abs() < 1e-9 && (uv.y - 4.0).abs() < 1e-9);
    /// ```
    pub fn foot_within(&self, p: Vec3, start: Vec2, region: Box2, accuracy: f64) -> Result<Minimum<Vec2>, SolveError> {
        assert_foot_is_asked_well(region, accuracy);
        match self.uv_of(p, region.held(start)) {
            Some(uv) if region.contains(uv) => Ok(Minimum::Stationary(uv)),
            Some(_) | None => foot_within(self, p, start, region, accuracy),
        }
    }

    /// The foot of `p` to the rounding of the arithmetic, from the foot `near` found within an accuracy
    /// ([`Surface::foot`]), with the derivatives of the surface up to the second there: one more step of Newton on
    /// the equations of the foot, taken wherever `near` lies.
    ///
    /// A foot found within an accuracy ε stays where it is while the point moves by less than ε along the surface, so
    /// whatever is measured at it as a function of the point (the direction to the point, the derivatives of its
    /// distance) changes in steps of ε times the curvature instead of smoothly; a search for a root of such a
    /// derivative never settles below those steps. From a foot within ε Newton converges quadratically: one step
    /// leaves about ε² over the length on which the curvature changes, for the accuracy of a projection far below the
    /// rounding of the points. Taken always, the step makes the foot follow the point smoothly.
    ///
    /// # Returns
    /// The (u, v) of the foot, held in `region`, and the derivatives there. `near` and its derivatives where the
    /// equations have no step: the Hessian of the squared distance is not positive definite there
    /// ([`SurfaceDerivatives::foot_rate`]), `p` lying at or beyond a centre of curvature, where a foot is no nearest
    /// point.
    ///
    /// # Preconditions
    /// `near` is a foot of `p` within the accuracy of a projection, a small fraction of the least radius of curvature
    /// of the surface, and lies in `region`, which is not empty.
    ///
    /// # Cost
    /// Two evaluations of the second derivatives; one where there is no step. No allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Sphere, Surface, SurfaceEval};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// // A point above a sphere of radius 3, and a foot of it that is off by a millionth of the parameter.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let sphere = Surface::Sphere(Sphere::new(frame, 3.0));
    /// let on = Vec2::new(0.4, 0.2);
    /// let p = sphere.eval(on.x, on.y) * 1.5;
    ///
    /// let (uv, at) = sphere.refined_foot(p, on + Vec2::new(1e-6, -1e-6), Box2::unbounded());
    /// assert!((uv - on).length() < 1e-11);
    /// assert!((at.at(0, 0) - sphere.eval(on.x, on.y)).length() < 1e-10);
    /// ```
    pub fn refined_foot(&self, p: Vec3, near: Vec2, region: Box2) -> (Vec2, SurfaceDerivatives) {
        assert!(
            region.contains(near),
            "a foot is refined within the region it was found in, got {near:?} outside {region:?}"
        );
        let at = self.derivatives(near.x, near.y, 2);
        match at.foot_rate(p, p - at.at(0, 0)) {
            Some(step) => {
                let uv = region.held(near + step);
                (uv, self.derivatives(uv.x, uv.y, 2))
            }
            None => (near, at),
        }
    }

    /// The surface as an analytic one whose signed distance is a distance near the whole surface
    /// ([`AnalyticSurface::is_implicit`]): plane, cylinder, sphere, the half of a cone, a torus with R > r. Empty for
    /// every other surface.
    pub fn implicit(&self) -> Option<Implicit<'_>> {
        let implicit = match self {
            Surface::Plane(s) => Implicit::Plane(s),
            Surface::Cylinder(s) => Implicit::Cylinder(s),
            Surface::Cone(s) => Implicit::Cone(s),
            Surface::Sphere(s) => Implicit::Sphere(s),
            Surface::Torus(s) => Implicit::Torus(s),
            Surface::Nurbs(_)
            | Surface::Subd(_)
            | Surface::Extrusion(_)
            | Surface::Blend(_)
            | Surface::Sweep(_)
            | Surface::Loft(_)
            | Surface::GuidedLoft(_)
            | Surface::Offset(_) => {
                return None;
            }
        };
        implicit.is_implicit().then_some(implicit)
    }
}

/// The smallest speed along one direction, as a part of the larger speed, by which [`foot`] divides the component of
/// the gradient of that direction, the target being per direction: where a direction degenerates (next to a pole) the
/// target stays above the rounding of the gradient, 10⁻¹⁶ of its size, down to accuracies of 10⁻¹⁰ mm.
const FOOT_SPEED_RATIO: f64 = 1e-3;

/// Asserts the preconditions of a foot.
fn assert_foot_is_asked_well(region: Box2, accuracy: f64) {
    assert!(
        compare_exact(accuracy, 0.0, "an accuracy as given, checked as the precondition") == Ordering::Greater,
        "the accuracy of a foot is positive, got {accuracy}"
    );
    assert!(
        !region.is_empty(),
        "a foot is sought in a region that is not empty, got {region:?}"
    );
}

/// The Newton of [`Surface::foot`] on any surface: on the gradient of ½·|S − p|² from `start` clamped into `region`,
/// see there for the parameters, the errors and the cost. Generic, so that a type of surface that seeks its feet
/// itself (the blend surface, [`BlendSurface::nearest`]) refines them by the same Newton.
///
/// # Preconditions
/// `region` is not empty; `accuracy` > 0.
///
/// # Errors
/// As for [`Surface::foot`].
///
/// # Cost
/// As for [`Surface::foot`] where Newton runs.
pub(crate) fn foot<S: SurfaceEval + ?Sized>(
    s: &S,
    p: Vec3,
    start: Vec2,
    region: Box2,
    accuracy: f64,
) -> Result<Vec2, SolveError> {
    foot_within(s, p, start, region, accuracy).and_then(Minimum::or_beyond)
}

/// The Newton of [`Surface::foot_within`] on any surface, as [`foot`] is that of [`Surface::foot`]: the foot, or the
/// place on the rim of `region` where Newton ends held.
///
/// # Preconditions
/// `region` is not empty; `accuracy` > 0.
///
/// # Errors
/// As for [`Surface::foot_within`].
///
/// # Cost
/// As for [`Surface::foot`] where Newton runs.
fn foot_within<S: SurfaceEval + ?Sized>(
    s: &S,
    p: Vec3,
    start: Vec2,
    region: Box2,
    accuracy: f64,
) -> Result<Minimum<Vec2>, SolveError> {
    assert_foot_is_asked_well(region, accuracy);
    let start = region.held(start);
    let first = s.derivatives(start.x, start.y, 2);
    let scale = larger_exact(
        first.at(1, 0).length(),
        first.at(0, 1).length(),
        "speeds along both directions, the larger of which measures along the surface; a tie changes nothing",
    );
    // A speed is a length per unit of parameter: without a scale of the parameters there is no tolerance derived
    // for it. Only a scale of 0 measures nothing; on a small one that it cannot use, Newton fails cleanly.
    if compare_exact(
        scale,
        0.0,
        "a speed has no derived tolerance without a scale of the parameters: only 0 measures nothing, and Newton \
         fails cleanly on a small one",
    ) == Ordering::Equal
    {
        return Err(SolveError::Singular);
    }
    // Each row of the gradient per the speed of its own direction, so that the target is a distance along that
    // direction; held off the larger speed where a direction degenerates.
    let least = scale * FOOT_SPEED_RATIO;
    let weight = |speed: f64| {
        1.0 / larger_exact(
            speed,
            least,
            "a speed and the bound that holds it off zero; a tie changes nothing",
        )
    };
    let weights = [weight(first.at(1, 0).length()), weight(first.at(0, 1).length())];
    let weighted = |(mut f, mut j): ([f64; 2], [[f64; 2]; 2])| {
        for row in 0..2 {
            f[row] *= weights[row];
            j[row] = j[row].map(|x| x * weights[row]);
        }
        (f, j)
    };
    let found = Newton::minimum_from(
        |x: &[f64; 2]| weighted(s.derivatives(x[0], x[1], 2).squared_distance_derivatives(p)),
        weighted(first.squared_distance_derivatives(p)),
        [start.x, start.y],
        [region.min.x, region.min.y],
        [region.max.x, region.max.y],
        accuracy,
    )?;
    Ok(found.map(|[u, v]| Vec2::new(u, v)))
}

/// The number of places of the coefficients of a level along a piece ([`Implicit::level_along`]): those of a quartic of
/// a quintic, degree twenty, the most a level needs (a torus).
pub const LEVEL_POINTS: usize = QUARTIC_POINTS;

/// A Lipschitz constant in space of a signed distance ([`Implicit::signed_distance`] and the distances the geometric
/// algorithms build like it): a distance from a set changes by at most as much as the point moves (the triangle
/// inequality), and the closed form of the cone, which is a distance only near its half, has a unit gradient wherever
/// it is smooth. Mathematics; depends on nothing else.
pub const DISTANCE_LIPSCHITZ: f64 = 1.0;

/// The number of Bernstein coefficients of the level of a torus along a piece of at most the degree of a quintic
/// ([`Implicit::level_along`]): a quartic of a quintic, degree twenty.
const QUARTIC_POINTS: usize = 2 * SQUARED_DEGREE + 1;

/// The number of places of the coefficients of a level over a patch ([`Implicit::level_over`]): those of
/// [`LEVEL_POINTS`] in each direction, the most a level of a patch of the degree of a quintic both ways needs (a
/// torus).
pub const LEVEL_PATCH_POINTS: usize = LEVEL_POINTS * LEVEL_POINTS;

/// The number of coefficients of a patch of the degree of a quintic both ways, the largest [`Implicit::level_over`]
/// takes.
const PATCH_PIECE_POINTS: usize = PIECE_POINTS * PIECE_POINTS;

/// The number of coefficients of the square of such a patch.
const PATCH_SQUARED_POINTS: usize = SQUARED_POINTS * SQUARED_POINTS;

/// An analytic surface with a signed distance, borrowed from a [`Surface`]: what tracing an intersection uses to let
/// a surface enter by its distance instead of its parametrization.
///
/// Invariant: [`AnalyticSurface::is_implicit`] holds for the surface. Established by [`Surface::implicit`].
#[derive(Clone, Copy, Debug)]
pub enum Implicit<'s> {
    /// A plane.
    Plane(&'s Plane),
    /// A cylinder.
    Cylinder(&'s Cylinder),
    /// The half of a cone.
    Cone(&'s Cone),
    /// A sphere.
    Sphere(&'s Sphere),
    /// A torus with R > r.
    Torus(&'s Torus),
}

/// Forwards a method of [`AnalyticSurface`] to the variant.
macro_rules! each_implicit {
    ($self:expr, $s:ident => $body:expr) => {
        match $self {
            Implicit::Plane($s) => $body,
            Implicit::Cylinder($s) => $body,
            Implicit::Cone($s) => $body,
            Implicit::Sphere($s) => $body,
            Implicit::Torus($s) => $body,
        }
    };
}

impl Implicit<'_> {
    /// See [`AnalyticSurface::is_implicit`].
    fn is_implicit(&self) -> bool {
        each_implicit!(self, s => s.is_implicit())
    }

    /// See [`AnalyticSurface::signed_distance`].
    pub fn signed_distance(&self, p: Vec3) -> (f64, Vec3) {
        each_implicit!(self, s => s.signed_distance(p))
    }

    /// See [`AnalyticSurface::uv_of`].
    pub fn uv_of(&self, p: Vec3, near: Vec2) -> Vec2 {
        each_implicit!(self, s => s.uv_of(p, near))
    }

    /// See [`AnalyticSurface::gradient_cone`].
    pub fn gradient_cone(&self, bounds: &Box3) -> NormalCone {
        each_implicit!(self, s => s.gradient_cone(bounds))
    }

    /// The sign s (+1 or −1) for which s · d is a convex function of all space, d the signed distance: the sign of
    /// the orientation of a plane (d is linear, so either sign holds), a cylinder (the distance from the axis less
    /// the radius) or a sphere (the distance from the centre less the radius), whose distances from a line or a point
    /// are norms of affine maps. Empty for a cone and a torus, whose signed distances are neither convex nor concave.
    /// For bounds of d over a convex hull: a convex function lies above its tangent plane and below the largest of
    /// its values at the points of the hull.
    pub fn convex_sign(&self) -> Option<f64> {
        match self {
            Implicit::Plane(s) => Some(s.frame().sigma()),
            Implicit::Cylinder(s) => Some(s.frame().sigma()),
            Implicit::Sphere(s) => Some(s.frame().sigma()),
            Implicit::Cone(_) | Implicit::Torus(_) => None,
        }
    }

    /// The Bernstein coefficients over [0, 1] of a polynomial q(C(t)) along the rational piece C with the Bernstein
    /// points `points` and the positive weights `weights` (all one for a polynomial piece) that has the zeros and the
    /// signs of d − c along it, d the signed distance ([`Implicit::signed_distance`]) and c the `offset`, times a
    /// positive factor: the level of the surface offset by c, whose signed distance is d − c. With L = w · ℓ(C) the
    /// homogeneous coordinates (a, b, h, w) in the frame of the surface (ℓ affine, so the coefficients of w · ℓ(C) are
    /// wᵢ · ℓ(Pᵢ)), of degree n: σ · h − c · w for a plane (d − c times w, degree n). With r′ = r + σ · c the radius of
    /// the offset (of the tube for a torus): σ · (|L|² − r′² · w²) for a sphere and σ · (a² + b² − r′² · w²) for a
    /// cylinder (degree 2n: d − c times w² · (ρ + r′)); for a torus, σ · ((|L|² + (R² − r′²) · w²)² − 4R² ·
    /// w² · (a² + b²)) (degree 4n), which is w⁴ times ((ρ − R)² + h² − r′²) · ((ρ + R)² + h² − r′²), the second factor
    /// positive where the lower bound on |L|² + (R² − r′²) · w² is positive. Where r′ ≤ 0 the offset Surface is
    /// no more than the axis, the centre or the middle circle,
    /// and d − c has the sign σ wherever it does not vanish: the coefficients σ · w² (degree 2n). For a half cone of
    /// the half angle α, d = σ · (cos α · (ρ − R) − sin α · z), the offset is the half cone of the radius R′ = R + σ ·
    /// c / cos α at z = 0, and σ · (cos²α · (a² + b²) − (cos α · R′ · w + sin α · h)²) (degree 2n) is d − c times
    /// σ · w² · cos α · (ρ + R′ + z · tan α); the second factor is positive where the offset half cone has a positive
    /// radius R′ + z · tan α, which holds over the piece where it holds at every point of its hull (the coefficients
    /// cos α · R′ · wᵢ + sin α · hᵢ are positive). Empty for a cone where the piece may reach the other half of its
    /// quadric, and for a torus where the other factor cannot be excluded on the piece.
    ///
    /// For intersecting a parameter line of a fitted surface that is a polynomial or a rational piece per span (the
    /// lines of a blend surface) with the implicit surface as the roots of a polynomial, exactly on the fit, where a
    /// sampled signed distance needs the isolation by a Lipschitz constant; with an offset, for the band of a curve
    /// within a tolerance of the surface, whose sides are the offsets by ±τ.
    ///
    /// Over any arithmetic of [`Bounded`]: over numbers as computed, over ranges ([`Range`]) rounded outward, also the
    /// constants of the cone ([`Bounded::sine_cosine`]), so that each coefficient holds that of the exact level of the
    /// piece as given, a bound of it after the rounding. An offset leaving no Surface is recognized on the numbers.
    /// For a cone or torus the coefficients used to exclude the other branch must be positive at their least
    /// ([`Bounded::least`]).
    ///
    /// # Parameters
    /// - `points`: the Bernstein points of the piece, as points of space (not times their weights) also for a
    ///   rational one.
    /// - `weights`: the weights of the points, all one for a polynomial piece.
    /// - `offset`: c, the value of the signed distance whose level is asked, in mm; 0 for the surface itself.
    /// - `out`: where the coefficients go, the first of them as many as the result says.
    ///
    /// # Returns
    /// The number of the coefficients in `out`, with the sign of d − c along the piece wherever it does not vanish;
    /// empty where the type has no level.
    ///
    /// # Preconditions
    /// `points` and `weights` have the same length, 1 to [`PIECE_POINTS`]; the weights are positive; `offset` is
    /// finite.
    ///
    /// # Cost
    /// n + 1 local coordinates and up to nine products of polynomials of degree up to 2n
    /// ([`bernstein_product_of`]), in the arithmetic of `S`; no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Cylinder, Frame, LEVEL_POINTS, Surface};
    /// use pm_numerics::{Range, Vec3};
    ///
    /// // A segment at x = 2 across the cylinder of radius 2 about z, tangent to it: d ≥ 0 along it, zero at its middle.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let cylinder = Surface::Cylinder(Cylinder::new(frame, 2.0));
    /// let implicit = cylinder.implicit().expect("a cylinder has a signed distance");
    /// let points = [Vec3::new(2.0, -1.0, 0.0), Vec3::new(2.0, 1.0, 0.0)];
    /// // Offset by −0.5, its level is positive throughout: d > −0.5 along the whole segment, also after the rounding.
    /// let mut below = [Range::point(0.0); LEVEL_POINTS];
    /// let n = implicit.level_along(&points, &[1.0, 1.0], -0.5, &mut below).expect("a level");
    /// assert!(below[..n].iter().all(|q| q.lo() > 0.0));
    /// // Offset by 0.1 it is not: the middle of the segment lies nearer than 0.1 to the cylinder.
    /// let mut above = [0.0; LEVEL_POINTS];
    /// let n = implicit.level_along(&points, &[1.0, 1.0], 0.1, &mut above).expect("a level");
    /// assert!(above[..n].iter().any(|&q| q < 0.0));
    /// ```
    pub fn level_along<S: Bounded>(
        &self,
        points: &[Vec3],
        weights: &[f64],
        offset: f64,
        out: &mut [S; LEVEL_POINTS],
    ) -> Option<usize> {
        assert!(
            !points.is_empty() && points.len() == weights.len() && points.len() <= PIECE_POINTS,
            "a level is asked along a piece of 1 to {PIECE_POINTS} points with their weights, got {} and {}",
            points.len(),
            weights.len()
        );
        self.level_along_net(
            points.len(),
            |i| [points[i].x, points[i].y, points[i].z].map(S::constant),
            |i| S::constant(weights[i]),
            offset,
            out,
        )
    }

    /// [`Implicit::level_along`] over a rational Bernstein piece of `count` points, with the control points and the
    /// weights supplied in the arithmetic of the level, as [`Implicit::level_over_net`] takes a patch.
    ///
    /// # Preconditions
    /// 1 ≤ `count` ≤ [`PIECE_POINTS`]; the two accessors supply `count` entries, all weights positive; `offset` is
    /// finite.
    ///
    /// # Cost
    /// As for [`Implicit::level_along`]. Each accessor is called at most once per point.
    pub(crate) fn level_along_net<S: Bounded>(
        &self,
        count: usize,
        point: impl Fn(usize) -> [S; 3],
        weight: impl Fn(usize) -> S,
        offset: f64,
        out: &mut [S; LEVEL_POINTS],
    ) -> Option<usize> {
        assert!(
            (1..=PIECE_POINTS).contains(&count),
            "a level is asked along a piece of 1 to {PIECE_POINTS} points, got {count}"
        );
        let n = count - 1;
        self.level_of::<S, PIECE_POINTS, SQUARED_POINTS, LEVEL_POINTS>(
            point,
            weight,
            offset,
            [n + 1, 2 * n + 1, 4 * n + 1],
            |_, f, g, out| bernstein_product_of(f, g, out),
            out,
        )
        .map(|fold| fold * n + 1)
    }

    /// [`Implicit::level_along`] over a patch: the Bernstein coefficients over the rectangle of `patch`, row by row as
    /// its own, of a polynomial in (u, v) that has the zeros and the signs of d − c over it, d the signed distance
    /// and c the `offset`, times a positive factor. The same formulas on the homogeneous coefficients of the patch,
    /// with the products of polynomials in two variables ([`bernstein_product_over`]): of the degrees of the patch
    /// for a plane, of twice them for a sphere, a cylinder and a cone, of four times them for a torus.
    ///
    /// For the question whether a piece of a NURBS surface lies within a tolerance of an analytic surface, beyond it,
    /// or neither, over a whole span at once: where every coefficient of the level offset by τ is negative and every
    /// one offset by −τ positive, |d| < τ over the patch, whatever its size. A certificate from the derivatives of
    /// the distance holds a piece only as far as its remainder allows, on a cylinder of radius 8 a quarter of a
    /// millimetre.
    ///
    /// # Parameters
    /// - `patch`: the piece of the surface, of degrees up to that of a quintic.
    /// - `offset`: c, the value of the signed distance whose level is asked, in mm; 0 for the surface itself.
    /// - `out`: where the coefficients go, the first of them as many as the result says.
    ///
    /// # Returns
    /// The number of the coefficients in `out`, with the sign of d − c over the patch wherever it does not vanish;
    /// empty where the type has no level there ([`Implicit::level_along`]), and for a patch of a degree above
    /// [`PIECE_DEGREE`], whose level has no room in `out`.
    ///
    /// # Preconditions
    /// `offset` is finite.
    ///
    /// # Cost
    /// With n = (p + 1)(q + 1) coefficients of the patch: n local coordinates; no product for a plane, up to four
    /// products of n by n terms for a sphere, a cylinder and a cone, and two more of (2p + 1)(2q + 1) squared for a
    /// torus, in the arithmetic of `S`. No allocation; about 7 KB on the stack per buffer over ranges.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{Frame, KnotVector, LEVEL_PATCH_POINTS, NurbsSurface, Plane, Surface};
    /// use pm_numerics::{Box2, Range, Vec2, Vec3};
    ///
    /// // A bilinear patch from height 1 to height 2 over the plane z = 0.
    /// let knots = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("valid knots"));
    /// let at = |u: f64, v: f64| Vec3::new(u, v, 1.0 + u);
    /// let points = vec![at(0.0, 0.0), at(0.0, 1.0), at(1.0, 0.0), at(1.0, 1.0)];
    /// let s = NurbsSurface::new(knots.clone(), knots, points, Vec::new()).expect("a bilinear patch");
    /// let patch = s.exact_patch(Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0))).expect("one piece");
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let plane = Surface::Plane(Plane::new(frame));
    /// let implicit = plane.implicit().expect("a plane has a signed distance");
    /// // Offset by 0.5 the level is positive over the whole patch: it lies more than 0.5 above the plane.
    /// let mut level = [Range::point(0.0); LEVEL_PATCH_POINTS];
    /// let n = implicit.level_over(&patch, 0.5, &mut level).expect("a level");
    /// assert!(n == 4 && level[..n].iter().all(|q| q.lo() > 0.0));
    /// // Offset by 1.5 it is not: the patch passes that height.
    /// let n = implicit.level_over(&patch, 1.5, &mut level).expect("a level");
    /// assert!(level[..n].iter().any(|q| q.lo() < 0.0) && level[..n].iter().any(|q| q.hi() > 0.0));
    /// ```
    pub fn level_over<S: Bounded>(
        &self,
        patch: &Patch,
        offset: f64,
        out: &mut [S; LEVEL_PATCH_POINTS],
    ) -> Option<usize> {
        let (p, q) = patch.degrees();
        self.level_over_net(
            (p, q),
            |k| {
                let point = patch.point(k / (q + 1), k % (q + 1));
                [point.x, point.y, point.z].map(S::constant)
            },
            |k| S::constant(patch.weights[k]),
            offset,
            out,
        )
        .map(|(count, _)| count)
    }

    /// The level over a rational Bernstein net, with the control points
    /// and weights supplied in the arithmetic of the level. The points
    /// are projected, with the last index varying fastest. Returns
    /// the number of coefficients and the number in one row.
    ///
    /// # Preconditions
    /// The two accessors supply (p + 1)(q + 1) entries, all weights positive.
    ///
    /// # Cost
    /// As for [`Self::level_over`]. Each accessor is called at most once per point.
    pub(crate) fn level_over_net<S: Bounded>(
        &self,
        (p, q): (usize, usize),
        point: impl Fn(usize) -> [S; 3],
        weight: impl Fn(usize) -> S,
        offset: f64,
        out: &mut [S; LEVEL_PATCH_POINTS],
    ) -> Option<(usize, usize)> {
        if p > PIECE_DEGREE || q > PIECE_DEGREE {
            return None;
        }
        let count = (p + 1) * (q + 1);
        self.level_of::<S, PATCH_PIECE_POINTS, PATCH_SQUARED_POINTS, LEVEL_PATCH_POINTS>(
            point,
            weight,
            offset,
            [count, (2 * p + 1) * (2 * q + 1), (4 * p + 1) * (4 * q + 1)],
            // The factors of a product of the fold k have k · q + 1 coefficients in a row.
            |fold, f, g, out| bernstein_product_over(f, fold * q + 1, g, fold * q + 1, out),
            out,
        )
        .map(|fold| ((fold * p + 1) * (fold * q + 1), fold * q + 1))
    }

    /// The level of [`Implicit::level_along`] and [`Implicit::level_over`], the one place of its formulas: over the
    /// coefficients `points` with their weights, in one variable or row by row in two, with `product(k, f, g, out)`
    /// the product of two polynomials whose degrees are k times those of the piece, and `lengths` the numbers of
    /// coefficients of the piece, of its square and of the square of that.
    /// Returns the degree multiplier of the level written to the buffer.
    ///
    /// # Preconditions
    /// The points and the weights have `lengths[0]` entries, at most `P`; `lengths[1]` ≤ `Q`, `lengths[2]` ≤ `R`.
    fn level_of<S: Bounded, const P: usize, const Q: usize, const R: usize>(
        &self,
        point: impl Fn(usize) -> [S; 3],
        weight: impl Fn(usize) -> S,
        offset: f64,
        [base, squared, quartic]: [usize; 3],
        product: impl Fn(usize, &[S], &[S], &mut [S]),
        out: &mut [S; R],
    ) -> Option<usize> {
        let n = base - 1;
        let zero = S::constant(0.0);
        let number = S::constant;
        // The homogeneous local coordinates w · ((p − o) · e) and the weights as polynomials of degree n, and products
        // of degree 2n, in the arithmetic of S: the same operations as `Frame::local`.
        let w: [S; P] = std::array::from_fn(|k| if k <= n { weight(k) } else { zero });
        let local = |frame: &Frame| {
            let mut out = [[zero; P]; 3];
            for (k, &weight) in w[..base].iter().enumerate() {
                let local = frame.local_of(point(k));
                for (slot, coordinate) in out.iter_mut().zip(local) {
                    slot[k] = coordinate.times(weight);
                }
            }
            out
        };
        let square = |x: &[S]| {
            let mut out = [zero; Q];
            product(1, x, x, &mut out[..squared]);
            out
        };
        // The squares of the first `coordinates` local coordinates in `frame`, each a product once; the others 0.
        let squares = |frame: &Frame, coordinates: usize| {
            let l = local(frame);
            let mut out = [[zero; Q]; 3];
            for (slot, c) in out.iter_mut().zip(&l).take(coordinates) {
                *slot = square(&c[..=n]);
            }
            out
        };
        // −r2 · w² from the square of the weights `w2`, plus the first `coordinates` of the squares of the local
        // coordinates `coordinate_squares`.
        let quadric = |w2: &[S; Q], coordinate_squares: &[[S; Q]; 3], coordinates: usize, r2: S| {
            let mut sum = w2.map(|x| number(0.0).minus(r2).times(x));
            for c2 in coordinate_squares.iter().take(coordinates) {
                for (s, &x) in sum.iter_mut().zip(c2) {
                    *s = s.plus(x);
                }
            }
            sum
        };
        let degree_two = squared;
        let write_quadratic = |out: &mut [S; R], sigma: f64, values: &[S]| {
            for (slot, &v) in out.iter_mut().zip(values) {
                *slot = v.scaled(sigma);
            }
            2
        };
        // The radius of the offset surface (in the arithmetic and as a number for the choice of the formula), and the
        // level of an offset that leaves no surface: the sign σ times w².
        let offset_radius = |frame: &Frame, radius: f64| {
            (
                number(radius).plus(number(frame.sigma() * offset)),
                radius + frame.sigma() * offset,
            )
        };
        let gone = |radius: f64| {
            compare_exact(
                radius,
                0.0,
                "the radius of an offset surface as computed: at or below zero it is no surface",
            ) != Ordering::Greater
        };
        match self {
            Implicit::Plane(plane) => {
                let f = plane.frame();
                let h = local(f)[2];
                for k in 0..=n {
                    out[k] = h[k].scaled(f.sigma()).minus(w[k].scaled(offset));
                }
                Some(1)
            }
            Implicit::Sphere(sphere) => {
                let f = sphere.frame();
                let (r, near) = offset_radius(f, sphere.radius());
                let w2 = square(&w[..=n]);
                if gone(near) {
                    return Some(write_quadratic(out, f.sigma(), &w2[..degree_two]));
                }
                Some(write_quadratic(
                    out,
                    f.sigma(),
                    &quadric(&w2, &squares(f, 3), 3, r.times(r))[..degree_two],
                ))
            }
            Implicit::Cylinder(cylinder) => {
                let f = cylinder.frame();
                let (r, near) = offset_radius(f, cylinder.radius());
                let w2 = square(&w[..=n]);
                if gone(near) {
                    return Some(write_quadratic(out, f.sigma(), &w2[..degree_two]));
                }
                Some(write_quadratic(
                    out,
                    f.sigma(),
                    &quadric(&w2, &squares(f, 2), 2, r.times(r))[..degree_two],
                ))
            }
            Implicit::Torus(torus) => {
                let f = torus.frame();
                let (minor, near) = offset_radius(f, torus.minor());
                let major = torus.major();
                if gone(near) {
                    return Some(write_quadratic(out, f.sigma(), &square(&w[..=n])[..degree_two]));
                }
                let big = number(major).times(number(major));
                let (coordinate_squares, w2) = (squares(f, 3), square(&w[..=n]));
                let difference = minor.times(minor).minus(big);
                let s = quadric(&w2, &coordinate_squares, 3, difference);
                // For an implicit torus R > r > 0, so the second factor
                // times w² is at least S = |L|² + (R² − r′²) w².
                // Bound S from below by its Bernstein hull and by the
                // hull of (R² − r′²) w² alone.
                let least =
                    |a, b| pm_numerics::smaller_exact(a, b, "the least Bernstein coefficient, equal bounds coincide");
                let local = s[..degree_two].iter().map(|x| x.least()).fold(f64::INFINITY, least);
                let radial = w2[..degree_two]
                    .iter()
                    .map(|w| zero.minus(difference).times(*w).least())
                    .fold(f64::INFINITY, least);
                let lower = pm_numerics::larger_exact(local, radial, "the stronger lower bound on S");
                if compare_exact(
                    lower,
                    0.0,
                    "the second factor must be strictly positive over the whole piece",
                ) != Ordering::Greater
                {
                    return None;
                }
                let across = quadric(&w2, &coordinate_squares, 2, zero);
                let (mut ss, mut aw) = ([zero; R], [zero; R]);
                let degree_four = quartic;
                product(2, &s[..degree_two], &s[..degree_two], &mut ss[..degree_four]);
                product(2, &w2[..degree_two], &across[..degree_two], &mut aw[..degree_four]);
                let factor = big.scaled(4.0);
                for k in 0..degree_four {
                    out[k] = ss[k].minus(factor.times(aw[k])).scaled(f.sigma());
                }
                Some(4)
            }
            Implicit::Cone(cone) => {
                let f = cone.frame();
                // The constants of the cone in the arithmetic: over ranges they hold the exact sine and cosine.
                let (sine, cosine) = S::sine_cosine(cone.half_angle());
                let r = number(cone.radius()).plus(number(f.sigma() * offset).over(cosine));
                let l = local(f);
                // cos α · R′ · w + sin α · h: the radius of the offset half cone at the height of each point of the
                // hull, times cos α · w; positive at every point, the hull lies on its own half.
                let mut along = [zero; P];
                for k in 0..=n {
                    along[k] = cosine.times(r).times(w[k]).plus(l[2][k].times(sine));
                    if compare_exact(
                        along[k].least(),
                        0.0,
                        "the least of a coefficient of the radius of the offset half cone, a bound of it, against zero",
                    ) != Ordering::Greater
                    {
                        return None;
                    }
                }
                let radial = quadric(&square(&w[..=n]), &squares(f, 2), 2, zero);
                let squared = square(&along[..=n]);
                for k in 0..degree_two {
                    out[k] = radial[k]
                        .times(cosine.times(cosine))
                        .minus(squared[k])
                        .scaled(f.sigma());
                }
                Some(2)
            }
        }
    }

    /// The signed distance ([`Implicit::signed_distance`]) of a point given in the arithmetic `S`: over ranges, a range
    /// that holds the distance of every point of a box; over jets ([`pm_numerics::Jet`]), the distance along a curve
    /// or a surface with its derivatives, from the jets of the coordinates of its points; over jets of ranges,
    /// enclosures of those derivatives over a piece. The formulas of the types: the local height h for a plane;
    /// σ · (ρ − r) with ρ = √(a² + b²) for a cylinder, with ρ = √(a² + b² + h²) for a sphere; σ · (cos α · (ρ − R) −
    /// sin α · h) for a half cone; σ · (√((ρ − R)² + h²) − r) for a torus with R > r. Where the points may lie on the
    /// axis, in the centre or on the middle circle, the distance is not smooth and its derivatives are unbounded: over
    /// ranges every derivative then is.
    ///
    /// For the distance of a surface from an analytic one along a piece of it as a function with certified
    /// derivatives, e.g. where two surfaces touch.
    ///
    /// # Cost
    /// Nine products with constants and up to five products and two square roots in the arithmetic of `S`.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Cylinder, Frame, Surface};
    /// use pm_numerics::{Jet, Vec3};
    ///
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let cylinder = Surface::Cylinder(Cylinder::new(frame, 2.0));
    /// let implicit = cylinder.implicit().expect("a cylinder has a signed distance");
    /// // Along the line (2, t, 0), tangent to the cylinder at t = 0: d = √(4 + t²) − 2, so d = 0, d′ = 0, d″ = 1/2.
    /// let point = [Jet::new([2.0, 0.0, 0.0]), Jet::new([0.0, 1.0, 0.0]), Jet::new([0.0, 0.0, 0.0])];
    /// assert_eq!(implicit.signed_distance_of(point).derivatives(), [0.0, 0.0, 0.5]);
    /// ```
    pub fn signed_distance_of<S: Bounded>(&self, p: [S; 3]) -> S {
        let number = S::constant;
        let frame = each_implicit!(self, s => s.frame());
        let [a, b, h] = frame.local_of(p);
        let rho = || a.times(a).plus(b.times(b)).root();
        match self {
            Implicit::Plane(_) => h,
            Implicit::Cylinder(s) => rho().minus(number(s.radius())).scaled(frame.sigma()),
            Implicit::Sphere(s) => a
                .times(a)
                .plus(b.times(b))
                .plus(h.times(h))
                .root()
                .minus(number(s.radius()))
                .scaled(frame.sigma()),
            Implicit::Cone(s) => {
                let (sine, cosine) = S::sine_cosine(s.half_angle());
                rho()
                    .minus(number(s.radius()))
                    .times(cosine)
                    .minus(h.times(sine))
                    .scaled(frame.sigma())
            }
            Implicit::Torus(s) => {
                let across = rho().minus(number(s.major()));
                across
                    .times(across)
                    .plus(h.times(h))
                    .root()
                    .minus(number(s.minor()))
                    .scaled(frame.sigma())
            }
        }
    }

    /// The radial part of the signed distance of a cylinder or a sphere at `p`: d = σ · (ρ − r) with ρ = |Π(p − o)|,
    /// Π the projection along the axis for a cylinder and the identity for a sphere; (σ, ρ, the unit direction n of
    /// Π(p − o), the axis of a cylinder). Empty for a plane (d is affine), a cone and a torus.
    fn radial_part(&self, p: Vec3) -> Option<(f64, f64, Vec3, Option<Vec3>)> {
        match self {
            Implicit::Cylinder(s) => {
                let frame = s.frame();
                let (rho, n) = frame.radial_of(frame.local(p));
                Some((frame.sigma(), rho, n, Some(frame.z())))
            }
            Implicit::Sphere(s) => {
                let frame = s.frame();
                let d = p - frame.origin();
                let rho = d.length();
                Some((frame.sigma(), rho, d.normalized().unwrap_or(frame.z()), None))
            }
            Implicit::Plane(_) | Implicit::Cone(_) | Implicit::Torus(_) => None,
        }
    }

    /// The second derivative D²d of the signed distance at `p` ([`Implicit::signed_distance`]) in closed form, for
    /// the second order of a distance along a surface (d ∘ S): zero for a plane, whose distance is affine; σ · (Π − n ·
    /// nᵀ) / ρ for a cylinder and a sphere, d = σ · (ρ − r) with ρ = |Π(p − o)|, Π the projection along the axis (I − a ·
    /// aᵀ) or the identity, n the unit direction of Π(p − o): the Hessian of a norm, |x|″ = (I − n · nᵀ) / |x|, taken
    /// through the orthogonal projection Π. For a half cone, d = σ · (cos α · ρ − sin α · z − cos α · R), the
    /// cylinder's times cos α. For a torus, d = σ · (e − r) with e = |w|, w = (ρ − R, z) the place in the half plane
    /// through the axis relative to the middle circle: σ · ((n · nᵀ + z · zᵀ − g · gᵀ) / e + (ρ − R) / (e · ρ) · φ · φᵀ),
    /// n the radial and φ the azimuthal direction, g the gradient; the first term is the Hessian of |w| in the half
    /// plane, the second the turn of the radial direction about the axis (∂²ρ along φ is 1 / ρ). Empty where `p` lies
    /// on the axis or in the centre (ρ = 0) or on the middle circle of a torus (e = 0), where d is not smooth.
    ///
    /// # Cost
    /// One signed distance and a 3 × 3 matrix, O(1).
    pub fn second_derivative(&self, p: Vec3) -> Option<Mat3> {
        let positive = |x: f64| {
            compare_exact(
                x,
                0.0,
                "a length as computed: only 0 is the axis, the centre or the middle circle",
            ) == Ordering::Greater
        };
        match self {
            Implicit::Plane(_) => return Some(Mat3::ZERO),
            Implicit::Cone(cone) => {
                let frame = cone.frame();
                let (rho, n) = frame.radial_of(frame.local(p));
                if !positive(rho) {
                    return None;
                }
                let (_, c) = sin_cos(cone.half_angle());
                let (axis, sigma) = (frame.z(), frame.sigma());
                let column = |e: Vec3| (e - axis * axis.dot(e) - n * n.dot(e)) * (sigma * c / rho);
                return Some(Mat3::from_columns(column(Vec3::X), column(Vec3::Y), column(Vec3::Z)));
            }
            Implicit::Torus(torus) => {
                let frame = torus.frame();
                let l = frame.local(p);
                let (rho, n) = frame.radial_of(l);
                let (a, h) = (rho - torus.major(), l.z);
                let e = Vec2::new(a, h).length();
                if !positive(rho) || !positive(e) {
                    return None;
                }
                let (axis, sigma) = (frame.z(), frame.sigma());
                let g = (n * a + axis * h) * (1.0 / e);
                let phi = axis.cross(n);
                let column = |x: Vec3| {
                    (n * n.dot(x) + axis * axis.dot(x) - g * g.dot(x)) * (sigma / e)
                        + phi * (phi.dot(x) * sigma * a / (e * rho))
                };
                return Some(Mat3::from_columns(column(Vec3::X), column(Vec3::Y), column(Vec3::Z)));
            }
            Implicit::Cylinder(_) | Implicit::Sphere(_) => {}
        }
        let (sigma, rho, n, axis) = self.radial_part(p)?;
        if compare_exact(rho, 0.0, "a length as computed: only 0 is the axis or the centre") != Ordering::Greater {
            return None;
        }
        let column = |e: Vec3| {
            let along = axis.map_or(Vec3::ZERO, |a| a * a.dot(e));
            (e - along - n * n.dot(e)) * (sigma / rho)
        };
        Some(Mat3::from_columns(column(Vec3::X), column(Vec3::Y), column(Vec3::Z)))
    }

    /// A range that holds the signed distance ([`Implicit::signed_distance`]) at every point of the box `bounds`, every
    /// operation rounded outward: from the ranges of the local coordinates of the box ([`Frame::local_ranges`]), d of
    /// the formula of each type over ranges: the local z for a plane; σ · (ρ − r) with ρ between
    /// the least and the largest length of the radial coordinates for a cylinder and a sphere; σ · (cos α · (ρ − R) −
    /// sin α · z) for a half cone; σ · (e − r) with e = |(ρ − R, z)| for a torus. Wider than the exact range where the
    /// coordinates are correlated (a box not along the frame), never narrower.
    ///
    /// # Preconditions
    /// `bounds` is finite and not empty.
    ///
    /// # Cost
    /// The local ranges of the box and a few operations on ranges, O(1); no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Cylinder, Frame, Surface};
    /// use pm_numerics::{Box3, Vec3};
    ///
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let cylinder = Surface::Cylinder(Cylinder::new(frame, 2.0));
    /// let implicit = cylinder.implicit().expect("a cylinder has a signed distance");
    /// // The box from radius 3 to 4 along x: the distance from 1 to the corner at √(16 + 1) − 2.
    /// let d = implicit.distance_over(&Box3::new(Vec3::new(3.0, -1.0, 0.0), Vec3::new(4.0, 1.0, 1.0)));
    /// assert!(d.lo() <= 1.0 && d.lo() > 0.99 && d.hi() >= 17f64.sqrt() - 2.0);
    /// ```
    pub fn distance_over(&self, bounds: &Box3) -> Range {
        assert!(
            !bounds.is_empty(),
            "a distance over a box is asked over a box that is not empty"
        );
        let length = |coordinates: &[Range]| match coordinates {
            [x, y] => Range::new(
                LowerBound::length_over([*x, *y]).value(),
                UpperBound::length_over([*x, *y]).value(),
            ),
            [x, y, z] => Range::new(
                LowerBound::length_over([*x, *y, *z]).value(),
                UpperBound::length_over([*x, *y, *z]).value(),
            ),
            _ => unreachable!("lengths of two or three coordinates"),
        };
        let radial = |frame: &Frame, coordinates: usize, radius: f64| {
            let local = frame.local_ranges(bounds);
            length(&local[..coordinates])
                .minus(Range::point(radius))
                .scaled(frame.sigma())
        };
        match self {
            Implicit::Plane(plane) => plane.frame().local_ranges(bounds)[2],
            Implicit::Cylinder(cylinder) => radial(cylinder.frame(), 2, cylinder.radius()),
            Implicit::Sphere(sphere) => radial(sphere.frame(), 3, sphere.radius()),
            Implicit::Cone(cone) => {
                let frame = cone.frame();
                let [x, y, z] = frame.local_ranges(bounds);
                let (sine, cosine) = Range::sine_cosine(cone.half_angle());
                let rho = length(&[x, y]).minus(Range::point(cone.radius()));
                rho.times(cosine).minus(z.times(sine)).scaled(frame.sigma())
            }
            Implicit::Torus(torus) => {
                let frame = torus.frame();
                let [x, y, z] = frame.local_ranges(bounds);
                let across = length(&[x, y]).minus(Range::point(torus.major()));
                length(&[across, z])
                    .minus(Range::point(torus.minor()))
                    .scaled(frame.sigma())
            }
        }
    }

    /// Bounds (K₂, K₃) of the norms of the second and third derivatives of the signed distance over `bounds`: |D²d[a,
    /// b]| ≤ K₂ · |a| · |b| and |D³d[a, b, c]| ≤ K₃ · |a| · |b| · |c| at every point of the box. Zero for a plane. For
    /// a cylinder and a sphere, d = σ · (|Π(p − o)| − r) (see [`Implicit::second_derivative`]): the derivatives of the
    /// norm φ = |x| at ρ = |x| are φ″[h, h] = (1 − s²) / ρ and φ‴[h, h, h] = −3s · (1 − s²) / ρ² for a unit h with
    /// s = n · h, at most 1 / ρ and 2 / (√3 · ρ²) (at s = 1 / √3); the norm of a symmetric form is its largest value on
    /// the diagonal, and the orthogonal projection Π does not lengthen h. ρ changes by at most as much as the point
    /// moves, so over the box it is at least ρ at its centre less the reach of the box from the centre, every operation
    /// rounded outward (the local coordinates of the centre as ranges, [`LowerBound::length_over`]). For a half cone
    /// the cylinder's
    /// bounds times cos α. For a torus, d = σ · (|w| − r) with w = (ρ − R, z) (see [`Implicit::second_derivative`]):
    /// |Dw| ≤ 1 (ρ and z change along orthogonal directions), |D²w| ≤ 1 / ρ and |D³w| ≤ 2 / (√3 · ρ²) (those of ρ), and
    /// the derivatives of |·| at e = |w| are at most 1, 1 / e and 2 / (√3 · e²); by the chain rule K₂ = 1 / e + 1 / ρ
    /// and K₃ = 2 / (√3 · e²) + 3 / (e · ρ) + 2 / (√3 · ρ²), with ρ and e at least their values at the centre less
    /// the reach. Empty where the box may reach the axis, the centre or the middle circle of a torus. Every bound rounded up,
    /// so that it holds for the surface as stored, not only in exact arithmetic.
    ///
    /// # Preconditions
    /// `bounds` is finite and not empty.
    ///
    /// # Cost
    /// The local coordinates of the centre as ranges (nine products of ranges) and O(1) bounds.
    pub fn higher_derivative_bounds(&self, bounds: &Box3) -> Option<(UpperBound, UpperBound)> {
        assert!(
            !bounds.is_empty(),
            "bounds of derivatives are asked over a box that is not empty"
        );
        // The centre of the box as computed, the ranges of its local coordinates (a few units wide) and the reach of the
        // box from it, all rounded outward: a distance over the box is at least that at the centre less the reach.
        let centre = bounds.center();
        let local = |frame: &Frame| frame.local_ranges(&Box3::from_point(centre));
        let reach = UpperBound::length_over::<3>(std::array::from_fn(|k| {
            Range::new(bounds.min.component(k), bounds.max.component(k)).minus(Range::point(centre.component(k)))
        }));
        // A lower bound of a distance over the box from one at the centre, empty where it may vanish.
        let positive = |at_centre: LowerBound| {
            let least = at_centre.minus(reach);
            (compare_exact(
                least.value(),
                0.0,
                "a lower bound of the distance from the axis, the centre or the middle circle, against 0: a bound",
            ) == Ordering::Greater)
                .then_some(least)
        };
        // 1 / ρ and 2 / (√3 · ρ²), rounded up.
        let norm = |rho: LowerBound| {
            let k2 = UpperBound::new(1.0).over(rho);
            let k3 = UpperBound::new(2.0).over(LowerBound::new(3.0).root().times(rho.times(rho)));
            (k2, k3)
        };
        match self {
            Implicit::Plane(_) => Some((UpperBound::ZERO, UpperBound::ZERO)),
            Implicit::Cone(cone) => {
                let [x, y, _] = local(cone.frame());
                let rho = positive(LowerBound::length_over([x, y]))?;
                let (_, c) = Range::sine_cosine(cone.half_angle());
                let (k2, k3) = norm(rho);
                let cosine = UpperBound::new(c.largest_magnitude());
                Some((k2 * cosine, k3 * cosine))
            }
            Implicit::Torus(torus) => {
                let [x, y, z] = local(torus.frame());
                let low = LowerBound::length_over([x, y]);
                let rho = positive(low)?;
                let radial = Range::new(low.value(), UpperBound::length_over([x, y]).value());
                let e = positive(LowerBound::length_over([radial.minus(Range::point(torus.major())), z]))?;
                let ((ke2, ke3), (kr2, kr3)) = (norm(e), norm(rho));
                Some((ke2 + kr2, ke3 + UpperBound::new(3.0) * ke2 * kr2 + kr3))
            }
            Implicit::Cylinder(cylinder) => {
                let [x, y, _] = local(cylinder.frame());
                Some(norm(positive(LowerBound::length_over([x, y]))?))
            }
            Implicit::Sphere(sphere) => Some(norm(positive(LowerBound::length_over(local(sphere.frame())))?)),
        }
    }

    /// True if every point of `bounds` lies farther than `accuracy` from the whole surface (its whole domain, not a
    /// face): the signed distance at the centre of the box beyond [`DISTANCE_LIPSCHITZ`] times half its diagonal and
    /// `accuracy` ([`Lipschitz::excludes`]). |d| is nowhere above the distance from the surface: it is that distance
    /// for a plane, a cylinder, a sphere and a torus with R > r, and for a cone the distance from the line of the
    /// generator in the half plane of the point, whose ray holds the nearest point of the half cone (every other
    /// generator lies farther in angle about the axis).
    ///
    /// # Preconditions
    /// `bounds` is finite and not empty; `accuracy` ≥ 0.
    ///
    /// # Cost
    /// One signed distance, O(1).
    pub fn excludes(&self, bounds: &Box3, accuracy: f64) -> bool {
        assert!(
            bounds.is_finite() && !bounds.is_empty(),
            "a box excluded from a surface is finite and not empty, got {bounds:?}"
        );
        Lipschitz::excludes(
            self.signed_distance(bounds.center()).0,
            DISTANCE_LIPSCHITZ,
            bounds.diagonal() / 2.0,
            accuracy,
        )
    }
}

/// A short description for developers (logs, traces, debuggers), e.g. `torus R=20 r=2`. Never shown to the user of
/// the application.
impl fmt::Display for Surface {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Surface::Plane(_) => write!(f, "plane"),
            Surface::Cylinder(c) => write!(f, "cylinder r={}", c.radius()),
            Surface::Cone(c) => write!(f, "cone r={} half angle={}", c.radius(), c.half_angle()),
            Surface::Sphere(s) => write!(f, "sphere r={}", s.radius()),
            Surface::Torus(t) => write!(f, "torus R={} r={}", t.major(), t.minor()),
            Surface::Nurbs(n) => write!(f, "{n}"),
            Surface::Subd(chart) => write!(f, "SubD chart {} of {}", chart.index(), chart.surface().patches.len()),
            Surface::Extrusion(e) => write!(f, "extrusion of {}", e.profile()),
            Surface::Blend(b) => write!(f, "blend along {}", b.edge()),
            Surface::Sweep(s) => write!(f, "{s}"),
            Surface::Loft(s) => write!(f, "{s}"),
            Surface::GuidedLoft(s) => write!(f, "{s}"),
            Surface::Offset(s) => write!(f, "{s}"),
        }
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, PI, TAU};

    use pm_numerics::{JetScalar, LINEAR_RESOLUTION, PARAMETER_RESOLUTION, cos, sin_cos};

    use super::*;
    use crate::eval::NoRegion;
    use crate::frame::Frame;
    use crate::knots::KnotVector;
    use crate::singularity::C1_JOINT_ORDER;
    use crate::test_support::Dd;

    fn axes() -> Frame {
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")
    }

    #[test]
    fn a_path_winds_by_the_whole_periods_it_crosses_and_not_along_a_direction_without_a_period() {
        let cylinder = Surface::Cylinder(Cylinder::new(axes(), 2.0));
        // Once around the axis, the height changing on the way: one turn in u, none along v, which has no period.
        assert_eq!(
            cylinder.turns_between(Vec2::new(0.3, 1.0), Vec2::new(0.3 + TAU, -4.0)),
            (1, 0)
        );
        // Back the other way, and a path short of half a turn, which winds none.
        assert_eq!(
            cylinder.turns_between(Vec2::new(TAU, 0.0), Vec2::new(0.0, 0.0)),
            (-1, 0)
        );
        assert_eq!(
            cylinder.turns_between(Vec2::new(0.0, 0.0), Vec2::new(0.4 * PI, 0.0)),
            (0, 0)
        );
        // A plane has no period: nothing winds.
        let plane = Surface::Plane(Plane::new(axes()));
        assert_eq!(
            plane.turns_between(Vec2::new(0.0, 0.0), Vec2::new(100.0, -100.0)),
            (0, 0)
        );
        // A ring torus winds both ways.
        let torus = Surface::Torus(Torus::new(axes(), 3.0, 1.0));
        assert_eq!(torus.turns_between(Vec2::new(0.0, 0.0), Vec2::new(TAU, -TAU)), (1, -1));
    }

    #[test]
    fn a_pole_closes_the_direction_whose_lines_it_contracts() {
        // The poles of a sphere and the apex of a cone contract the u lines; a cylinder and a ring torus have none.
        let sphere = Surface::Sphere(Sphere::new(axes(), 1.0));
        assert!(sphere.is_closed_by_pole(ParameterAxis::U));
        assert!(!sphere.is_closed_by_pole(ParameterAxis::V));
        let cone = Surface::Cone(Cone::new(axes(), 2.0, 0.5));
        assert!(cone.is_closed_by_pole(ParameterAxis::U));
        for surface in [
            Surface::Cylinder(Cylinder::new(axes(), 2.0)),
            Surface::Torus(Torus::new(axes(), 3.0, 1.0)),
            Surface::Plane(Plane::new(axes())),
        ] {
            assert!(!surface.is_closed_by_pole(ParameterAxis::U));
            assert!(!surface.is_closed_by_pole(ParameterAxis::V));
        }
        // On the sphere a circle of latitude winds once around in u; moved over the pole it is a circle about a
        // point off the pole, which winds none: the same curve on the surface, other turns.
        assert_eq!(sphere.turns_between(Vec2::new(0.0, 1.2), Vec2::new(TAU, 1.2)), (1, 0));
    }

    /// `frame` turned by `angle` about its z axis and moved by `along` along it and by `beside` along its x.
    fn moved(frame: &Frame, angle: f64, along: f64, beside: f64) -> Frame {
        let origin = frame.origin();
        frame.transformed(
            &Transform::from_translation(-origin)
                .then(&Transform::from_rotation(frame.z(), angle))
                .then(&Transform::from_translation(
                    origin + frame.z() * along + frame.x() * beside,
                )),
        )
    }

    /// Asserts that `b` at (u, v) + the shift of `a` onto it is `a` at (u, v).
    fn shifts_onto(a: &Surface, b: &Surface) {
        let d = a
            .parameter_shift_onto(b)
            .expect("the same surface with its parameters moved");
        for (u, v) in [(0.0, 0.0), (1.3, 0.4), (-2.0, 2.5), (4.0, -1.0)] {
            let (p, q) = (a.eval(u, v), b.eval(u + d.x, v + d.y));
            assert!(
                p.dist(q) < 1e-9,
                "{a} onto {b} by {d:?} at ({u}, {v}): {p:?} against {q:?}"
            );
        }
    }

    #[test]
    fn surfaces_are_equal_as_values_and_handles_of_one_definition_without_a_comparison() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let cylinder = Surface::Cylinder(Cylinder::new(frame, 2.0));
        assert_eq!(cylinder, Surface::Cylinder(Cylinder::new(frame, 2.0)));
        assert_ne!(cylinder, Surface::Cylinder(Cylinder::new(frame, 2.5)));
        assert_ne!(cylinder, Surface::Sphere(Sphere::new(frame, 2.0)));
        let profile = Curve::Circle(crate::Circle::new(frame, 2.0));
        let extrusion = Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile.clone(), Vec3::Z)));
        // A handle cloned from it shares the definition; one built from the same values is equal; another is not.
        assert_eq!(extrusion, extrusion.clone());
        assert_eq!(
            extrusion,
            Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile.clone(), Vec3::Z)))
        );
        assert_ne!(
            extrusion,
            Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile, Vec3::X)))
        );
        assert_ne!(extrusion, cylinder);
    }

    #[test]
    fn a_foot_beyond_its_region_is_the_nearest_place_on_its_rim() {
        // A cylinder of radius 2 about z over the heights v ≤ 3. A point beside it at the height 5 has its foot beyond
        // the region: Newton ends held on the rim v = 3, at the foot of the same point moved down to that height, the
        // general case, a foot inside the region. Inside, both kinds of foot are the same.
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let cylinder = Surface::Cylinder(Cylinder::new(frame, 2.0));
        let region = Box2::new(Vec2::new(-PI, -10.0), Vec2::new(PI, 3.0));
        let p = Vec3::new(3.0, 1.0, 5.0);
        let start = Vec2::new(0.1, 2.0);
        let found = cylinder.foot_within(p, start, region, 1e-12);
        let Ok(Minimum::OnBounds(uv)) = found else {
            panic!("on the rim, got {found:?}")
        };
        let general = cylinder
            .foot(Vec3::new(p.x, p.y, 3.0), start, region, 1e-12)
            .expect("a foot inside");
        assert_eq!(uv.y, 3.0);
        assert!((uv.x - general.x).abs() < 1e-12, "{uv:?} against {general:?}");
        assert_eq!(cylinder.foot(p, start, region, 1e-12), Err(SolveError::Beyond));
        let below = Vec3::new(3.0, 1.0, 1.0);
        let inside = cylinder.foot_within(below, start, region, 1e-12);
        assert_eq!(
            inside,
            cylinder.foot(below, start, region, 1e-12).map(Minimum::Stationary)
        );
        assert!(matches!(inside, Ok(Minimum::Stationary(_))), "{inside:?}");
    }

    #[test]
    fn analytic_surfaces_moved_along_their_axes_and_turned_about_them_shift_onto_each_other() {
        let f = Frame::new(Vec3::new(1.0, -2.0, 0.5), Vec3::new(0.2, 1.0, -0.4), Vec3::X).expect("not parallel");
        let planes = |g: Frame| Surface::Plane(Plane::new(g));
        shifts_onto(&planes(moved(&f, 0.0, 0.0, 3.0)), &planes(f));
        let cylinders = |g: Frame| Surface::Cylinder(Cylinder::new(g, 2.5));
        shifts_onto(&cylinders(moved(&f, 0.7, -70.0, 0.0)), &cylinders(f));
        let cone = Cone::new(f, 2.0, 0.3);
        let (s, c) = sin_cos(0.3);
        // The cone moved up its axis by 4 has the radius 2 + 4 · tan α at its new origin.
        let higher = Cone::new(moved(&f, -1.1, 4.0, 0.0), 2.0 + 4.0 / c * s, 0.3);
        shifts_onto(&Surface::Cone(higher), &Surface::Cone(cone));
        let spheres = |g: Frame| Surface::Sphere(Sphere::new(g, 1.5));
        shifts_onto(&spheres(moved(&f, 2.9, 0.0, 0.0)), &spheres(f));
        let tori = |g: Frame| Surface::Torus(Torus::new(g, 3.0, 0.5));
        shifts_onto(&tori(moved(&f, -0.2, 0.0, 0.0)), &tori(f));
        let nurbs = Surface::Nurbs(Arc::new(
            NurbsSurface::new(
                Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("knots")),
                Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("knots")),
                vec![Vec3::ZERO, Vec3::Y, Vec3::X, Vec3::new(1.0, 1.0, 0.3)],
                vec![1.0; 4],
            )
            .expect("regular"),
        ));
        assert_eq!(nurbs.parameter_shift_onto(&nurbs.clone()), Some(Vec2::ZERO), "equal");
    }

    #[test]
    fn surfaces_that_differ_beyond_a_shift_of_their_parameters_have_none() {
        let f = Frame::new(Vec3::new(1.0, -2.0, 0.5), Vec3::new(0.2, 1.0, -0.4), Vec3::X).expect("not parallel");
        let none = |a: Surface, b: Surface| assert_eq!(a.parameter_shift_onto(&b), None, "{a} onto {b}");
        let planes = |g: Frame| Surface::Plane(Plane::new(g));
        none(planes(moved(&f, 0.0, 2.0 * LINEAR_RESOLUTION, 0.0)), planes(f));
        none(planes(moved(&f, 0.3, 0.0, 0.0)), planes(f));
        let cylinders = |g: Frame, r: f64| Surface::Cylinder(Cylinder::new(g, r));
        none(
            cylinders(moved(&f, 0.0, 1.0, 2.0 * LINEAR_RESOLUTION), 2.5),
            cylinders(f, 2.5),
        );
        none(cylinders(f, 2.5 + 2.0 * LINEAR_RESOLUTION), cylinders(f, 2.5));
        let reversed = Frame::from_axes(f.origin(), f.x(), -f.y(), -f.z());
        none(cylinders(reversed, 2.5), cylinders(f, 2.5));
        none(
            Surface::Cone(Cone::new(moved(&f, 0.0, 4.0, 0.0), 2.0, 0.3)),
            Surface::Cone(Cone::new(f, 2.0, 0.3)),
        );
        let spheres = |g: Frame| Surface::Sphere(Sphere::new(g, 1.5));
        none(spheres(moved(&f, 0.0, 1.0, 0.0)), spheres(f));
        let tori = |g: Frame, minor: f64| Surface::Torus(Torus::new(g, 3.0, minor));
        none(tori(f, 0.6), tori(f, 0.5));
        none(cylinders(f, 1.5), Surface::Sphere(Sphere::new(f, 1.5)));
    }

    impl Bounded for Dd {
        fn least(self) -> f64 {
            self.hi
        }

        fn greatest(self) -> f64 {
            self.hi
        }

        /// The Taylor series to well below the last place of a double-double, for |angle| < π / 2.
        fn sine_cosine(angle: f64) -> (Dd, Dd) {
            let x = Dd::constant(angle);
            let x2 = x.times(x);
            let (mut sine, mut cosine) = (x, Dd::constant(1.0));
            let (mut odd, mut even) = (x, Dd::constant(1.0));
            for k in 1..30 {
                let k = f64::from(k);
                odd = odd.times(x2).over(Dd::constant(-(2.0 * k) * (2.0 * k + 1.0)));
                even = even.times(x2).over(Dd::constant(-(2.0 * k - 1.0) * (2.0 * k)));
                sine = sine.plus(odd);
                cosine = cosine.plus(even);
            }
            (sine, cosine)
        }
    }

    #[test]
    fn the_constants_of_a_cone_over_ranges_hold_its_sine_and_cosine_to_more_places() {
        // The sine and the cosine of the half angle as the level over ranges takes them hold the values of the
        // double-double series, where the numbers of `sin_cos` alone, one unit in the last place off, would not.
        for k in 1..1500 {
            let angle = f64::from(k) * 0.001;
            let (sine, cosine) = <Range as Bounded>::sine_cosine(angle);
            let (s, c) = <Dd as Bounded>::sine_cosine(angle);
            for (r, x) in [(sine, s), (cosine, c)] {
                let above = x.minus(Dd::constant(r.lo())).sign();
                let below = Dd::constant(r.hi()).minus(x).sign();
                assert!(above >= 0.0 && below >= 0.0, "{angle}: {x:?} outside {r:?}");
            }
        }
    }

    #[test]
    fn the_level_of_a_cone_over_ranges_holds_the_level_in_a_more_precise_arithmetic() {
        // The constants of the cone (sine and cosine of its half angle, the radius of its offset) enter the level over
        // ranges as ranges: every coefficient holds the one computed in double-double arithmetic, with the sine and
        // the cosine of the half angle as stored to about 106 bits, for cones of several half angles and offsets.
        let tilted = Frame::new(Vec3::new(0.5, -1.0, 0.3), Vec3::new(0.2, 0.3, 1.0), Vec3::X).expect("a frame");
        let points = [
            Vec3::new(5.0, 0.3, 0.4),
            Vec3::new(5.5, 1.0, 0.9),
            Vec3::new(6.0, -0.5, 1.3),
            Vec3::new(6.5, 0.7, 1.6),
            Vec3::new(7.0, 0.1, 2.2),
            Vec3::new(7.4, 0.4, 2.5),
        ];
        let local = points.map(|p| tilted.global(p));
        let mut checked = 0;
        for half_angle in [0.1, 0.3, std::f64::consts::FRAC_PI_4, 1.2] {
            let cone = Surface::Cone(Cone::new(tilted, 2.0, half_angle));
            let implicit = cone.implicit().expect("a half cone");
            for offset in [0.0, 0.3, -0.7] {
                let mut ranges = [Range::point(0.0); LEVEL_POINTS];
                let mut precise = [Dd::constant(0.0); LEVEL_POINTS];
                let n = implicit.level_along(&local, &[1.0; 6], offset, &mut ranges);
                let m = implicit.level_along(&local, &[1.0; 6], offset, &mut precise);
                assert_eq!(n, m, "{half_angle} {offset}");
                let Some(n) = n else {
                    continue;
                };
                for (r, x) in ranges[..n].iter().zip(&precise[..n]) {
                    let above = x.minus(Dd::constant(r.lo())).sign();
                    let below = Dd::constant(r.hi()).minus(*x).sign();
                    assert!(
                        above >= 0.0 && below >= 0.0,
                        "{half_angle} {offset}: {x:?} outside {r:?}"
                    );
                }
                checked += 1;
            }
        }
        assert!(
            checked >= 8,
            "the piece lies on the half of most of the cones, {checked}"
        );
        // Everything but the constants exact: the frame along the axes, points with integer coordinates, no offset. The
        // local coordinates and the weights are exact, so the coefficients differ from the exact ones only by the
        // constants of the cone. This does not tell the constants as ranges from the numbers of `sin_cos` as points:
        // the outward step of every product covers the unit of the constant in all of 17,964 cones searched (three
        // pieces, four radii, half angles every thousandth up to 1.5), so that difference is tested on the constants
        // themselves (`the_constants_of_a_cone_over_ranges_hold_its_sine_and_cosine_to_more_places`).
        let axes = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
        let whole = [
            Vec3::new(5.0, 0.0, 0.0),
            Vec3::new(6.0, 1.0, 1.0),
            Vec3::new(7.0, -1.0, 2.0),
            Vec3::new(8.0, 2.0, 3.0),
        ];
        let mut exact_checked = 0;
        for k in 1..=EXACT_CONE_ANGLES {
            let half_angle = f64::from(k) * EXACT_CONE_ANGLE_STEP;
            let cone = Surface::Cone(Cone::new(axes, EXACT_CONE_RADIUS, half_angle));
            let implicit = cone.implicit().expect("a half cone");
            let mut ranges = [Range::point(0.0); LEVEL_POINTS];
            let mut precise = [Dd::constant(0.0); LEVEL_POINTS];
            let Some(n) = implicit.level_along(&whole, &[1.0; 4], 0.0, &mut ranges) else {
                continue;
            };
            implicit
                .level_along(&whole, &[1.0; 4], 0.0, &mut precise)
                .expect("the same level");
            for (r, x) in ranges[..n].iter().zip(&precise[..n]) {
                let above = x.minus(Dd::constant(r.lo())).sign();
                let below = Dd::constant(r.hi()).minus(*x).sign();
                assert!(above >= 0.0 && below >= 0.0, "{half_angle}: {x:?} outside {r:?}");
            }
            exact_checked += 1;
        }
        assert!(exact_checked > 0, "the piece lies on the half of the cones");
    }

    /// The number of half angles, every [`EXACT_CONE_ANGLE_STEP`], of the cones whose levels the exact case checks:
    /// up to 1.5, short of a right angle.
    const EXACT_CONE_ANGLES: i32 = 150;

    /// The step of the half angles of the cones of the exact case, a hundredth of a radian.
    const EXACT_CONE_ANGLE_STEP: f64 = 0.01;

    /// The radius of the cones of the exact case at their reference plane: of the size of the points of the piece.
    const EXACT_CONE_RADIUS: f64 = 3.0;

    /// The half angle of the cone of the test of the region about a line at its apex.
    const CONE_HALF_ANGLE: f64 = 0.4;

    /// A place far from the origin, whose parameter resolution, about 10⁻⁶, lies far above the lengths of short lines
    /// there.
    const FAR_PLACE: f64 = 1e6;

    /// How wide across a box of the test of the region about a line is, in its lengths: within the resolution across.
    const THICK_ACROSS: f64 = 0.5;

    /// How many parameter resolutions long the shortest line of the test of the region about a line is that is no
    /// point: above one, the length of a point.
    const SHORT_LINE_RESOLUTIONS: f64 = 3.0;

    /// The width across of a box that lies within the parameter resolution across and is no exact line: a tenth of
    /// the resolution at 1.
    const THIN_ACROSS: f64 = 1e-13;

    /// A knot vector of degree 3 over [0, 1] with the simple knots `inner`, across which the third derivatives jump.
    fn cubic_over(inner: &[f64]) -> Arc<KnotVector> {
        let knots = [&[0.0; 4], inner, &[1.0; 4]].concat();
        Arc::new(KnotVector::new(3, knots, false).expect("ascending knots"))
    }

    #[test]
    fn smooth_sides_are_the_incident_cells_of_the_requested_order() {
        let points = (0..5)
            .flat_map(|i| (0..5).map(move |j| Vec3::new(i as f64, j as f64, f64::from(i == 2) + f64::from(j == 2))))
            .collect();
        let surface = Surface::Nurbs(Arc::new(
            NurbsSurface::new(cubic_over(&[0.5]), cubic_over(&[0.5]), points, Vec::new()).unwrap(),
        ));
        let crossing = Vec2::new(0.5, 0.5);
        let sides: Vec<_> = surface.smooth_sides(crossing, 3).collect();
        assert_eq!(sides.len(), 4);
        for ((at, signs), expected) in sides.iter().zip([[-1.0, -1.0], [-1.0, 1.0], [1.0, -1.0], [1.0, 1.0]]) {
            assert_eq!(*signs, expected.map(Some));
            let (dx, dy) = (at.x - crossing.x, at.y - crossing.y);
            assert!(dx * expected[0] > 0.0 && dy * expected[1] > 0.0);
            let d = surface.derivatives(at.x, at.y, 3);
            assert!(d.at(3, 0).z * dx > 0.0 && d.at(0, 3).z * dy > 0.0);
        }
        let line = Vec2::new(0.5, 0.25);
        let one: Vec<_> = surface.smooth_sides(line, 3).collect();
        assert_eq!(one.len(), 2);
        for ((at, signs), k) in one.iter().zip([0, 2]) {
            assert_eq!(*signs, [sides[k].1[0], None]);
            assert_eq!(*at, Vec2::new(sides[k].0.x, line.y));
        }
        for (uv, order) in [(crossing, 2), (Vec2::new(0.25, 0.25), 3)] {
            assert_eq!(
                surface.smooth_sides(uv, order).collect::<Vec<_>>(),
                [(uv, [None, None])]
            );
        }
    }

    #[test]
    fn a_measured_place_lies_on_the_nearest_line_within_its_tolerance() {
        // Third derivatives jump across u = 0.5, u = 0.501 and v = 0.5; the surface moves by 3 to 9 per parameter.
        let points = (0..6)
            .flat_map(|i| (0..5).map(move |j| Vec3::new(i as f64, j as f64, f64::from(i == 2) + f64::from(j == 2))))
            .collect();
        let surface = Surface::Nurbs(Arc::new(
            NurbsSurface::new(cubic_over(&[0.5, 0.501]), cubic_over(&[0.5]), points, Vec::new()).expect("a surface"),
        ));
        let on = |u: f64, v: f64, tol: f64| surface.on_joints_within(Vec2::new(u, v), 3, tol);
        // As far off as a foot is measured, and almost as far as the tolerance: a tenth of it in the parameter.
        for off in [3e-11, -3e-11, 1e-9, LINEAR_RESOLUTION / 10.0, -LINEAR_RESOLUTION / 10.0] {
            assert_eq!(on(0.5 + off, 0.25, LINEAR_RESOLUTION), Vec2::new(0.5, 0.25), "{off}");
            assert_eq!(
                on(0.5 + off, 0.5 - off, LINEAR_RESOLUTION),
                Vec2::new(0.5, 0.5),
                "{off}"
            );
        }
        // Of two lines within the tolerance the nearer one, on either side.
        assert_eq!(on(0.5004, 0.25, 1e-1).x, 0.5);
        assert_eq!(on(0.5006, 0.25, 1e-1).x, 0.501);
        // Farther away than the tolerance, or without a jump of the order asked for, a place stays.
        for off in [-LINEAR_RESOLUTION, LINEAR_RESOLUTION] {
            assert_eq!(on(0.5 + off, 0.4, LINEAR_RESOLUTION), Vec2::new(0.5 + off, 0.4));
        }
        let beside = Vec2::new(0.5 + 1e-9, 0.5 - 1e-9);
        assert_eq!(surface.on_joints_within(beside, 2, LINEAR_RESOLUTION), beside);
    }

    #[test]
    fn a_measured_place_on_a_pole_keeps_the_parameter_that_says_nothing_of_it() {
        // A fan whose side v = 0 is one point; third derivatives jump across u = 0.5, which runs into it, and v = 0.1.
        let fan = |size: f64| {
            let points = (0..5)
                .flat_map(|i| {
                    (0..5).map(move |j| Vec3::new((i * j) as f64, j as f64, f64::from(i == 2) * j as f64) * size)
                })
                .collect();
            Surface::Nurbs(Arc::new(
                NurbsSurface::new(cubic_over(&[0.5]), cubic_over(&[0.1]), points, Vec::new()).expect("a surface"),
            ))
        };
        let on = |size: f64, u: f64, v: f64| fan(size).on_joints_within(Vec2::new(u, v), 3, 1e-5);
        assert_eq!(on(1.0, 0.5 - 1e-9, 1e-9), Vec2::new(0.5 - 1e-9, 1e-9));
        assert_eq!(on(1.0, 0.5 - 1e-9, 0.6), Vec2::new(0.5, 0.6));
        // One smaller than the tolerance: the line across the other parameter passes, too.
        assert_eq!(on(1e-6, 0.4, 0.0), Vec2::new(0.4, 0.1));
        // Beside the pole of a sphere the tolerance reaches around it over and over.
        let sphere = Surface::Sphere(Sphere::new(axes(), 50.0));
        for v in [FRAC_PI_2, FRAC_PI_2 - 1e-14] {
            let uv = Vec2::new(0.3, v);
            assert_eq!(sphere.on_joints_within(uv, C1_JOINT_ORDER, 1e-5), uv);
        }
    }

    #[test]
    fn the_region_about_a_line_stays_on_one_side_of_a_joint_and_in_the_domain() {
        // A bicubic patch over [0, 1]² with a simple knot at u = 1/2, across which the third derivative in u jumps;
        // heights that change the third derivative there.
        let (cubic_with_knot, cubic) = (cubic_over(&[0.5]), cubic_over(&[]));
        let heights = [0.0, 1.0, -1.0, 2.0, 0.5];
        let points = (0..5)
            .flat_map(|i| (0..4).map(move |j| Vec3::new(i as f64, j as f64, heights[i] * (1.0 + 0.1 * j as f64))))
            .collect();
        let patch = Surface::Nurbs(Arc::new(
            NurbsSurface::new(cubic_with_knot, cubic, points, Vec::new()).expect("regular"),
        ));
        let v_line = |u: f64| Box2::new(Vec2::new(u, 0.0), Vec2::new(u, 1.0));
        // On the knot: both sides reach as far, to the end of the domain and of the knot; the rising side is taken,
        // and the bounds of the fourth derivatives over it are finite, where over both sides they are not.
        let on_knot = patch.region_about_line(v_line(0.5)).expect("a region");
        assert_eq!(on_knot, Box2::new(Vec2::new(0.5, 0.0), Vec2::new(1.0, 1.0)));
        let one_side = patch.higher_derivative_bounds(on_knot).expect("bounds");
        assert!(one_side.fourth.iter().all(|b| b.is_finite()), "{one_side:?}");
        let both = v_line(0.5).with_width().expect("a width");
        let across = patch.higher_derivative_bounds(both).expect("bounds");
        assert!(!across.fourth.iter().all(|b| b.is_finite()), "{across:?}");
        // Beside the knot: the side away from it reaches farther.
        assert_eq!(
            patch.region_about_line(v_line(0.4)),
            Ok(Box2::new(Vec2::new(0.0, 0.0), Vec2::new(0.4, 1.0)))
        );
        // At the last knot: in the domain (which the patch extends beyond its knots) and not across the knot at 1/2.
        let at_end = patch.region_about_line(v_line(1.0)).expect("a region");
        assert!(
            at_end.min.x >= 0.5 && at_end.min.x <= 1.0 && at_end.max.x >= 1.0,
            "{at_end:?}"
        );
        assert!(patch.domain(at_end).is_whole(at_end), "{at_end:?}");
        // A box with a width in both directions is its own region; a point has none.
        let wide = Box2::new(Vec2::new(0.1, 0.2), Vec2::new(0.3, 0.6));
        assert_eq!(patch.region_about_line(wide), Ok(wide));
        assert_eq!(
            patch.region_about_line(Box2::from_point(Vec2::new(0.2, 0.2))),
            Err(NoRegion::Point)
        );
        // A piece of a curve along the knot: its proof takes the region on one side and has bounds of the fourth order
        // (widened over both sides it reached across the knot, where they are ∞, and had no proof).
        let plane_points: [Vec2; PIECE_POINTS] = std::array::from_fn(|i| Vec2::new(0.5, 0.2 + 0.1 * i as f64));
        let piece = crate::PieceOnSurface {
            space: plane_points.map(|p| patch.eval(p.x, p.y)),
            plane: plane_points,
        };
        let proof = piece.deviation_on(&patch).expect("a proof on one side of the knot");
        assert!(proof.bound.is_finite(), "{proof:?}");
        // A u line on a plane: the full width to the side of rising v.
        let plane = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame")));
        let u_line = Box2::new(Vec2::new(-1.0, 2.0), Vec2::new(3.0, 2.0));
        assert_eq!(
            plane.region_about_line(u_line),
            Ok(Box2::new(Vec2::new(-1.0, 2.0), Vec2::new(3.0, 6.0)))
        );
        // A box within the resolution across is a line, widened from its end on the side of the widening.
        let thin = Box2::new(Vec2::new(-1.0, 2.0), Vec2::new(3.0, 2.0 + THIN_ACROSS));
        assert_eq!(
            plane.region_about_line(thin),
            Ok(Box2::new(Vec2::new(-1.0, 2.0), Vec2::new(3.0, 6.0)))
        );
    }

    #[test]
    fn a_line_of_the_length_of_the_parameter_resolution_is_a_point_and_a_longer_one_has_a_region() {
        let plane = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame")));
        let u_line = |v: f64, length: f64| Box2::new(Vec2::new(0.0, v), Vec2::new(length, v));
        // The length of the resolution: the two ends are the same parameter, a point.
        assert_eq!(
            plane.region_about_line(u_line(1.0, PARAMETER_RESOLUTION)),
            Err(NoRegion::Point)
        );
        // Longer: widened by its length, at v = 1, where the length lies above the resolution across.
        let length = SHORT_LINE_RESOLUTIONS * PARAMETER_RESOLUTION;
        let near = plane.region_about_line(u_line(1.0, length)).expect("a line");
        assert_eq!(near, Box2::new(Vec2::new(0.0, 1.0), Vec2::new(length, 1.0 + length)));
        // Far out its length lies within the resolution across: a point there, as its region would be.
        assert_eq!(plane.region_about_line(u_line(FAR_PLACE, length)), Err(NoRegion::Point));
        // A box with a width across within the resolution lies in its region.
        let thick = Box2::new(Vec2::new(0.0, 1.0), Vec2::new(length, 1.0 + THICK_ACROSS * length));
        let around = plane.region_about_line(thick).expect("a line");
        assert_eq!(around, Box2::new(thick.min, Vec2::new(length, 1.0 + length)));
        assert!(around.contains(thick.min) && around.contains(thick.max), "{around:?}");
    }

    /// How far beside the resolution at its place the lengths of the lines of the test of the decision of a point lie,
    /// as a share of that resolution: a hundredth, far above the rounding of the ends of the boxes.
    const BESIDE_THE_RESOLUTION: f64 = 0.01;

    #[test]
    fn whether_a_line_is_a_point_is_decided_once_by_the_resolution_at_its_place_across_for_both_sides() {
        // u lines at v = ±FAR_PLACE whose boxes have a width across within the resolution, so that the two sides start
        // from different ends: a point exactly where the widening, the length, lies within the resolution at the end
        // farther from 0, on both sides of the origin.
        let plane = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame")));
        for place in [FAR_PLACE, -FAR_PLACE] {
            let resolution = pm_numerics::parameter_resolution_at(place);
            let across = THICK_ACROSS * resolution;
            let (lo, hi) = if place > 0.0 {
                (place - across, place)
            } else {
                (place, place + across)
            };
            for (share, point) in [
                (1.0 - BESIDE_THE_RESOLUTION, true),
                (1.0 + BESIDE_THE_RESOLUTION, false),
            ] {
                let length = share * resolution;
                let line = Box2::new(Vec2::new(0.0, lo), Vec2::new(length, hi));
                let region = plane.region_about_line(line);
                assert_eq!(region == Err(NoRegion::Point), point, "{place}, {share}: {region:?}");
                if let Ok(r) = region {
                    assert!(r.contains(line.min) && r.contains(line.max), "{r:?}");
                }
            }
        }
    }

    #[test]
    fn a_line_at_the_apex_of_a_cone_has_its_region_on_the_side_of_the_cone_and_none_beyond() {
        // The u line at the apex lies on the line that contracts to a point, which is its own and stops no side, and
        // at the end of the domain: the side beyond has no room for the end of the domain alone, the other the whole
        // width. A line beyond the apex lies outside the domain.
        let cone = Cone::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
            3.0,
            CONE_HALF_ANGLE,
        );
        let apex = cone.apex_v();
        let s = Surface::Cone(cone);
        let u_line = |v: f64| Box2::new(Vec2::new(0.0, v), Vec2::new(TAU, v));
        let at_apex = s.region_about_line(u_line(apex)).expect("the side of the cone");
        assert_eq!(at_apex, Box2::new(Vec2::new(0.0, apex), Vec2::new(TAU, apex + TAU)));
        assert!(s.domain(at_apex).is_whole(at_apex), "{at_apex:?}");
        assert_eq!(s.region_about_line(u_line(apex - 1.0)), Err(NoRegion::BeyondDomain));
    }

    #[test]
    fn the_level_over_a_patch_has_the_sign_of_the_signed_distance_and_along_a_rim_is_the_level_along_it() {
        use crate::knots::KnotVector;
        // A bicubic patch that waves through all five surfaces, and the same with weights.
        let tilted = Frame::new(Vec3::new(0.5, -1.0, 0.3), Vec3::new(0.2, 0.3, 1.0), Vec3::X).expect("a frame");
        let surfaces = [
            Surface::Plane(Plane::new(tilted)),
            Surface::Sphere(Sphere::new(tilted, 2.0)),
            Surface::Cylinder(Cylinder::new(tilted, 1.5)),
            Surface::Torus(Torus::new(tilted, 3.0, 1.0)),
            Surface::Cone(Cone::new(tilted, 3.0, 0.3)),
        ];
        let knots =
            || Arc::new(KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("knots"));
        let points: Vec<Vec3> = (0..16)
            .map(|k| {
                let (i, j) = (f64::from(k / 4), f64::from(k % 4));
                Vec3::new(
                    -4.0 + 2.5 * i,
                    -2.0 + 1.5 * j,
                    0.6 * (i - 1.0) * (j - 2.0) - 0.4 * i + 0.3,
                )
            })
            .collect();
        let weights: Vec<f64> = (0..16).map(|k| 1.0 + 0.1 * f64::from(k % 3)).collect();
        let whole = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
        for rational in [false, true] {
            let weights = if rational { weights.clone() } else { Vec::new() };
            let surface = NurbsSurface::new(knots(), knots(), points.clone(), weights).expect("a patch");
            let patch = surface.exact_patch(whole).expect("one piece");
            for s in &surfaces {
                let implicit = s.implicit().expect("implicit");
                for offset in [0.0, -0.3, 0.2] {
                    let mut level = [0.0; LEVEL_PATCH_POINTS];
                    let Some(count) = implicit.level_over(&patch, offset, &mut level) else {
                        // Only a cone, whose offset may have its apex amid the patch.
                        assert!(matches!(s, Surface::Cone(_)), "{s} offset by {offset}");
                        continue;
                    };
                    // Over ranges the same coefficients, each held by a narrow range.
                    let mut ranges = [Range::point(0.0); LEVEL_PATCH_POINTS];
                    assert_eq!(implicit.level_over(&patch, offset, &mut ranges), Some(count));
                    for (r, &x) in ranges[..count].iter().zip(&level[..count]) {
                        assert!(r.lo() <= x && x <= r.hi(), "{s}: {x} outside {r:?}");
                        assert!(r.hi() - r.lo() <= 1e-8 * (1.0 + x.abs()), "{s}: {r:?} too wide");
                    }
                    // The general case: the signed distance at samples of the patch, less the offset.
                    let per_row = match count {
                        16 => 4,
                        49 => 7,
                        _ => 13,
                    };
                    let mut signs = [false; 2];
                    for i in 0..=20 {
                        for j in 0..=20 {
                            let (u, v) = (f64::from(i) / 20.0, f64::from(j) / 20.0);
                            let rows: Vec<f64> = level[..count]
                                .chunks_exact(per_row)
                                .map(|row| pm_numerics::bernstein_value_and_slope(row, v).0)
                                .collect();
                            let value = pm_numerics::bernstein_value_and_slope(&rows, u).0;
                            let d = implicit.signed_distance(surface.eval(u, v)).0 - offset;
                            if d.abs() > 1e-6 {
                                assert_eq!(
                                    value > 0.0,
                                    d > 0.0,
                                    "{s} offset by {offset} at ({u}, {v}): {value}, {d}"
                                );
                                signs[usize::from(d > 0.0)] = true;
                            }
                        }
                    }
                    assert!(
                        signs[0] && signs[1],
                        "{s}: the patch crosses the surface offset by {offset}"
                    );
                    // The special case: along the rim u = 0 the level is that along the rim as a piece, its first row.
                    let rim: Vec<Vec3> = (0..4).map(|j| patch.point(0, j)).collect();
                    let rim_weights: Vec<f64> = (0..4).map(|j| patch.weight(0, j)).collect();
                    let mut along = [0.0; LEVEL_POINTS];
                    let n = implicit
                        .level_along(&rim, &rim_weights, offset, &mut along)
                        .expect("a level along the rim");
                    assert_eq!(n, per_row, "{s}");
                    for (a, b) in along[..n].iter().zip(&level[..n]) {
                        assert!((a - b).abs() <= 1e-10 * (1.0 + a.abs()), "{s}: {a} against {b}");
                    }
                }
            }
        }
    }

    #[test]
    fn the_level_along_a_net_in_ranges_is_that_over_a_patch_of_one_row() {
        // A quintic in ranges against the surfaces with a level: along it in one variable, the same coefficients as
        // over the patch of degree (5, 0) it is, each held within the rounding of the two ways.
        let tilted = Frame::new(Vec3::new(0.5, -1.0, 0.3), Vec3::new(0.2, 0.3, 1.0), Vec3::X).expect("a frame");
        let points: Vec<[Range; 3]> = (0..PIECE_POINTS)
            .map(|k| {
                let t = k as f64 / PIECE_DEGREE as f64;
                [-4.0 + 8.0 * t, 1.0 - 3.0 * t * t, 0.5 * t].map(|x| Range::new(x - 1e-9, x + 1e-9))
            })
            .collect();
        let weight = |_| Range::point(1.0);
        for s in [
            Surface::Plane(Plane::new(tilted)),
            Surface::Sphere(Sphere::new(tilted, 2.0)),
            Surface::Cylinder(Cylinder::new(tilted, 1.5)),
            Surface::Torus(Torus::new(tilted, 3.0, 1.0)),
        ] {
            let implicit = s.implicit().expect("implicit");
            for offset in [0.0, -0.3, 0.2] {
                let mut along = [Range::point(0.0); LEVEL_POINTS];
                let n = implicit
                    .level_along_net(PIECE_POINTS, |k| points[k], weight, offset, &mut along)
                    .expect("a level along the piece");
                let mut over = [Range::point(0.0); LEVEL_PATCH_POINTS];
                let (count, per_row) = implicit
                    .level_over_net((PIECE_DEGREE, 0), |k| points[k], weight, offset, &mut over)
                    .expect("a level over the patch");
                assert_eq!((n, per_row), (count, 1), "{s}");
                for (a, b) in along[..n].iter().zip(&over[..n]) {
                    let width = 1e-6 * (1.0 + a.hi().abs());
                    assert!(
                        a.lo() <= b.hi() + width && b.lo() <= a.hi() + width,
                        "{s}: {a:?} against {b:?}"
                    );
                }
            }
        }
    }

    #[test]
    fn the_level_along_a_quintic_has_the_sign_and_the_zeros_of_the_signed_distance() {
        // The special case against the general one: the level at samples of the quintic against the signed distance
        // there, less the offset, of the same sign, and zero where it is; for the surface itself, offsets on both
        // sides and an offset that leaves nothing of a sphere, a cylinder or a torus (a radius below zero).
        let tilted = Frame::new(Vec3::new(0.5, -1.0, 0.3), Vec3::new(0.2, 0.3, 1.0), Vec3::X).expect("a frame");
        let surfaces = [
            Surface::Plane(Plane::new(tilted)),
            Surface::Sphere(Sphere::new(tilted, 2.0)),
            Surface::Cylinder(Cylinder::new(tilted, 1.5)),
            Surface::Torus(Torus::new(tilted, 3.0, 1.0)),
            Surface::Cone(Cone::new(tilted, 3.0, 0.3)),
        ];
        let points = [
            Vec3::new(-4.0, 0.0, 0.0),
            Vec3::new(-2.0, 2.0, 1.0),
            Vec3::new(0.0, -1.0, 0.5),
            Vec3::new(1.0, 1.5, -0.5),
            Vec3::new(2.5, -0.5, 0.2),
            Vec3::new(4.0, 0.5, 0.1),
        ];
        for s in &surfaces {
            let implicit = s.implicit().expect("implicit");
            for offset in [0.0, -0.3, 0.2, -2.5] {
                let mut buffer = [0.0; LEVEL_POINTS];
                let Some(count) = implicit.level_along(&points, &[1.0; 6], offset, &mut buffer) else {
                    // Only a cone, whose offset may have its apex amid the piece.
                    assert!(matches!(s, Surface::Cone(_)), "{s} offset by {offset}");
                    continue;
                };
                // Over ranges the same coefficients, each held by a range a few units in the last place wide.
                let mut ranges = [Range::point(0.0); LEVEL_POINTS];
                assert_eq!(
                    implicit.level_along(&points, &[1.0; 6], offset, &mut ranges),
                    Some(count)
                );
                for (r, &x) in ranges[..count].iter().zip(&buffer[..count]) {
                    assert!(r.lo() <= x && x <= r.hi(), "{s}: {x} outside {r:?}");
                    assert!(r.hi() - r.lo() <= 1e-9 * (1.0 + x.abs()), "{s}: {r:?} too wide");
                }
                let mut changes = 0;
                let mut last = 0.0;
                for i in 0..=400 {
                    let t = f64::from(i) / 400.0;
                    let (p, _) = pm_numerics::bernstein_value_and_slope(&points, t);
                    let (value, _) = pm_numerics::bernstein_value_and_slope(&buffer[..count], t);
                    let d = implicit.signed_distance(p).0 - offset;
                    if d.abs() > 1e-6 {
                        assert_eq!(
                            value > 0.0,
                            d > 0.0,
                            "{s} offset by {offset} at {t}: {value} against {d}"
                        );
                        if last != 0.0 && (d > 0.0) != (last > 0.0) {
                            changes += 1;
                        }
                        last = d;
                    }
                }
                if offset == 0.0 {
                    assert!(changes > 0, "{s}: the quintic crosses the surface");
                }
            }
        }
        // A rational piece: a quarter of a circle of radius 3 about the origin of the frame, which crosses the sphere,
        // the cylinder and the torus.
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let arc = [
            Vec3::new(3.0, 0.0, 0.1),
            Vec3::new(3.0, 3.0, 0.1),
            Vec3::new(0.0, 3.0, 0.1),
        ]
        .map(|p| tilted.to_world().apply_point(p));
        let weights = [1.0, w, 1.0];
        for s in &surfaces[1..4] {
            let implicit = s.implicit().expect("implicit");
            let mut buffer = [0.0; LEVEL_POINTS];
            let count = implicit.level_along(&arc, &weights, 0.0, &mut buffer).expect("a level");
            let level = &buffer[..count];
            for i in 0..=100 {
                let t = f64::from(i) / 100.0;
                let homogeneous: Vec<Vec3> = arc.iter().zip(weights).map(|(&p, w)| p * w).collect();
                let (h, _) = pm_numerics::bernstein_value_and_slope(&homogeneous, t);
                let (wt, _) = pm_numerics::bernstein_value_and_slope(&weights, t);
                let (value, _) = pm_numerics::bernstein_value_and_slope(level, t);
                let (d, _) = implicit.signed_distance(h * (1.0 / wt));
                if d.abs() > 1e-6 {
                    assert_eq!(value > 0.0, d > 0.0, "{s} along the arc at {t}: {value} against {d}");
                }
            }
        }
        // A piece of the cone that reaches below its apex has no level: its quadric holds the other half there.
        let cone = Surface::Cone(Cone::new(tilted, 1.0, 0.3));
        let below = [Vec3::new(0.0, 0.0, -10.0), Vec3::new(1.0, 0.0, 2.0)].map(|p| tilted.to_world().apply_point(p));
        assert_eq!(
            cone.implicit()
                .expect("implicit")
                .level_along(&below, &[1.0; 2], 0.0, &mut [0.0; LEVEL_POINTS]),
            None
        );
        // The hull through the axis cannot exclude the other factor of this torus.
        let torus = Surface::Torus(Torus::new(tilted, 3.0, 1.0));
        assert_eq!(
            torus
                .implicit()
                .expect("implicit")
                .level_along(&points, &[1.0; 6], 2.5, &mut [0.0; LEVEL_POINTS]),
            None
        );
    }

    #[test]
    fn the_level_of_an_offset_torus_requires_the_other_factor_to_stay_positive() {
        let surface = Surface::Torus(Torus::new(axes(), 3.0, 1.0));
        let level = surface.implicit().unwrap();
        let weights = [1.0, 2.0];
        let offset = 2.5;
        let mut controls = [Range::point(0.0); LEVEL_POINTS];
        // The extra factor vanishes at rho = 0.5. The required zero
        // is on the other side of the middle circle at rho = 6.5.
        let end = Vec3::X * 8.0;
        // The positivity argument for the second factor requires
        // a positive major radius, guaranteed by the implicit Surface.
        assert!(Surface::Torus(Torus::new(axes(), -1.0, 3.0)).implicit().is_none());
        assert!(
            level
                .level_along(&[Vec3::ZERO, end], &weights, offset, &mut controls)
                .is_none()
        );
        let points = [Vec3::X * 5.0, end];
        let n = level.level_along(&points, &weights, offset, &mut controls).unwrap();
        let mut values = [0.0; LEVEL_POINTS];
        assert_eq!(level.level_along(&points, &weights, offset, &mut values), Some(n));
        for (c, x) in controls[..n].iter().zip(values) {
            assert!(c.lo() <= x && x <= c.hi());
        }
        for t in [0.0, 0.25, 0.75, 1.0] {
            let ratio = 2.0 * t / (1.0 + t);
            let p = points[0] * (1.0 - ratio) + points[1] * ratio;
            let (d, _) = level.signed_distance(p);
            let (v, _) = pm_numerics::bernstein_value_and_slope(&values[..n], t);
            assert_eq!(d > offset, v > 0.0);
        }
    }

    /// The cone with its apex at v = 0: the step in u has the length 0 there, exactly.
    fn pointed_cone() -> Surface {
        Surface::Cone(Cone::new(axes(), 0.0, std::f64::consts::FRAC_PI_6))
    }

    #[test]
    fn a_face_grows_by_the_reach_over_the_slowest_step_at_its_corners() {
        let sphere = Surface::Sphere(Sphere::new(axes(), 2.0));
        let uv = Box2::new(Vec2::new(0.5, 0.0), Vec2::new(1.5, 0.25));
        let got = sphere.grown_range(uv, 0.5);
        assert!(
            (got.min.y + 0.25).abs() < 1e-12 && (got.max.y - 0.5).abs() < 1e-12,
            "{got:?}"
        );
        let slowest = 2.0 * cos(0.25);
        assert!((got.min.x - (0.5 - 0.5 / slowest)).abs() < 1e-12, "{got:?}");
    }

    #[test]
    fn a_face_with_a_corner_on_a_pole_grows_to_a_whole_period_around_it() {
        // Exactly at the apex of a cone, and within the rounding of cos(π/2) at the pole of a sphere.
        let uv = Box2::new(Vec2::new(0.5, 0.0), Vec2::new(1.5, 3.0));
        let got = pointed_cone().grown_range(uv, 0.5);
        assert_eq!((got.min.x, got.max.x), (0.5, 0.5 + TAU));
        assert_eq!((got.min.y, got.max.y), (0.0, 3.5));
        let sphere = Surface::Sphere(Sphere::new(axes(), 2.0));
        let cap = Box2::new(Vec2::new(0.5, 1.0), Vec2::new(1.5, FRAC_PI_2));
        let got = sphere.grown_range(cap, 0.5);
        assert_eq!((got.min.x, got.max.x), (0.5, 0.5 + TAU));
        assert_eq!((got.min.y, got.max.y), (0.75, FRAC_PI_2));
    }

    #[test]
    fn no_reach_leaves_a_face_with_a_corner_on_a_pole_as_it_is() {
        let uv = Box2::new(Vec2::new(0.5, 0.0), Vec2::new(1.5, 3.0));
        assert_eq!(pointed_cone().grown_range(uv, 0.0), uv);
    }

    #[test]
    fn a_pole_in_a_direction_without_a_period_grows_a_face_by_the_width_of_the_surface() {
        // A bilinear patch whose side v = 0 is one point: across it the extension is regular without end.
        let linear = || Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("valid knots"));
        let apex = Vec3::new(0.0, 0.0, 1.0);
        let points = vec![apex, Vec3::X, apex, Vec3::Y];
        let patch = NurbsSurface::new(linear(), linear(), points, Vec::new()).expect("a patch with a pole");
        let surface = Surface::Nurbs(Arc::new(patch));
        assert!(surface.domain(Box2::unbounded()).range.max.x.is_infinite());
        let uv = Box2::new(Vec2::new(0.25, 0.0), Vec2::new(0.75, 0.5));
        let got = surface.grown_range(uv, 0.1);
        assert_eq!((got.min.x, got.max.x), (-0.75, 1.75));
        assert_eq!(got.min.y, 0.0);
        assert!(got.max.y > 0.5 && got.max.y < 1.0, "{got:?}");
        // A corner one rounding beside the pole grows the same way.
        let near = Box2::new(Vec2::new(0.25, 1e-16), Vec2::new(0.75, 0.5));
        let got = surface.grown_range(near, 0.1);
        assert_eq!((got.min.x, got.max.x), (-0.75, 1.75));
    }

    #[test]
    fn the_reach_in_the_parameters_is_the_reach_over_the_slowest_step() {
        let cylinder = Surface::Cylinder(Cylinder::new(axes(), 2.0));
        let got = cylinder.parameter_reach([Vec2::ZERO, Vec2::new(1.0, 3.0)], 0.5);
        assert_eq!(got, Vec2::new(0.25, 0.5));
        // On a torus the outer side is the faster one, the inner one bounds.
        let torus = Surface::Torus(Torus::new(axes(), 5.0, 1.0));
        let points = [Vec2::ZERO, Vec2::new(0.0, std::f64::consts::PI)];
        let got = torus.parameter_reach(points, 0.5);
        assert!((got.x - 0.125).abs() < 1e-14 && (got.y - 0.5).abs() < 1e-14, "{got:?}");
    }

    #[test]
    fn the_reach_in_the_parameters_is_unbounded_at_a_pole() {
        let cone = pointed_cone();
        let got = cone.parameter_reach([Vec2::new(0.3, 0.0), Vec2::new(0.3, 2.0)], 0.5);
        assert_eq!(got.x, f64::INFINITY);
        assert!((got.y - 0.5).abs() < 1e-14, "{got:?}");
    }

    #[test]
    fn no_reach_in_space_is_no_reach_in_the_parameters_also_at_a_pole() {
        let got = pointed_cone().parameter_reach([Vec2::new(0.3, 0.0)], 0.0);
        assert_eq!(got, Vec2::ZERO);
    }

    #[test]
    fn near_a_pole_the_reach_in_the_parameters_grows_towards_the_one_at_the_pole() {
        // The special case against the general one: above the apex the step in u shrinks with the height.
        let cone = pointed_cone();
        let near = cone.parameter_reach([Vec2::new(0.3, 1e-9)], 0.5);
        let nearer = cone.parameter_reach([Vec2::new(0.3, 1e-12)], 0.5);
        assert!(nearer.x > near.x && near.x > 1e8, "{near:?} {nearer:?}");
    }

    /// The bilinear patch with the pole u = 0 at the origin, whose continuation in v is regular without end.
    fn patch_with_a_pole() -> Surface {
        use crate::knots::KnotVector;

        let linear = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("valid knots"));
        let points = vec![
            Vec3::ZERO,
            Vec3::ZERO,
            Vec3::new(1.0, -1.0, 0.0),
            Vec3::new(1.0, 1.0, 0.0),
        ];
        let patch = NurbsSurface::new(linear.clone(), linear, points, Vec::new()).expect("a patch with a pole");
        Surface::Nurbs(Arc::new(patch))
    }

    #[test]
    fn a_surface_without_poles_has_none_where_one_with_poles_has_them() {
        // No point of a grid over a period of a plane or a cylinder is a pole; the poles of a sphere, the apex of a
        // cone and the point side of a patch are.
        let plane = Surface::Plane(Plane::new(axes()));
        let cylinder = Surface::Cylinder(Cylinder::new(axes(), 2.0));
        for surface in [&plane, &cylinder] {
            for i in 0..=8 {
                for j in -4..=4 {
                    let uv = Vec2::new(TAU * i as f64 / 8.0, j as f64);
                    assert_eq!(surface.pole_axis(uv, 1e-5), None, "{surface:?} at {uv:?}");
                }
            }
        }
        let sphere = Surface::Sphere(Sphere::new(axes(), 2.0));
        for (surface, pole) in [
            (&sphere, Vec2::new(1.0, FRAC_PI_2)),
            (&pointed_cone(), Vec2::new(1.0, 0.0)),
            (&patch_with_a_pole(), Vec2::new(0.0, 0.5)),
        ] {
            assert!(surface.is_pole(pole, 1e-5), "{surface:?} at {pole:?}");
        }
    }

    #[test]
    fn the_direction_along_u_at_a_pole_is_its_limit_from_the_side_of_the_point_inside() {
        // The general case beside the pole: S_u itself, whose direction along a line of constant u is the same at
        // every distance from the pole on one side of it, on a sphere and on a cone, and turned round on the other.
        let sphere = Surface::Sphere(Sphere::new(axes(), 2.0));
        let cone = pointed_cone();
        let beside = 1e-3;
        for (surface, pole) in [(&sphere, FRAC_PI_2), (&sphere, -FRAC_PI_2), (&cone, 0.0)] {
            for u in [0.0, 1.0, 4.0] {
                for side in [-1.0, 1.0] {
                    let (at, inside) = (Vec2::new(u, pole), Vec2::new(u, pole + side * 0.5));
                    let limit = surface.u_direction(at, inside, LINEAR_RESOLUTION).expect("a limit");
                    let near = Vec2::new(u, pole + side * beside);
                    let expected = surface
                        .derivatives(near.x, near.y, 1)
                        .at(1, 0)
                        .normalized()
                        .expect("off the pole");
                    assert!(limit.coincides(expected, 1e-12), "{surface:?} at {at:?} from {side}");
                }
            }
            // From a point on the pole line itself the limit has no side.
            let on_line = Vec2::new(2.0, pole);
            assert_eq!(
                surface.u_direction(Vec2::new(1.0, pole), on_line, LINEAR_RESOLUTION),
                None
            );
        }
        // Off a pole, and at a pole along v (a side of a NURBS patch that is one point), S_u as it is.
        for (surface, at) in [
            (&sphere, Vec2::new(1.0, 0.3)),
            (&patch_with_a_pole(), Vec2::new(0.0, 0.25)),
        ] {
            let expected = surface.derivatives(at.x, at.y, 1).at(1, 0).normalized();
            assert_eq!(
                surface.u_direction(at, Vec2::new(0.5, 0.5), LINEAR_RESOLUTION),
                expected
            );
        }
    }

    #[test]
    fn a_loop_runs_along_a_pole_with_its_region_on_its_side() {
        // At the north pole of a sphere the region lies below: on the left the loop runs back in u, on the right
        // forward, by less than a period whatever copy the next curve lies in; at the south pole the other way. Off a
        // pole, and where the gap is whole periods within the tolerance at the lever, there is no move.
        let sphere = Surface::Sphere(Sphere::new(axes(), 2.0));
        let (north, south) = (Vec2::new(1.0, FRAC_PI_2), Vec2::new(1.0, -FRAC_PI_2));
        let below = Vec2::new(1.0, 0.5);
        let step = |end: Vec2, next: Vec2, inside: Vec2, left: bool| {
            sphere.pole_move(end, next, inside, 1e-5, left).map(|(k, m)| {
                assert_eq!(k, 0, "u contracts at a pole of a sphere");
                m
            })
        };
        for shift in [0.0, TAU, -2.0 * TAU] {
            let next = Vec2::new(3.0 + shift, FRAC_PI_2);
            let back = step(north, next, below, true).expect("a jump at the north pole");
            assert!((back - (2.0 - TAU)).abs() < 1e-12, "{back}");
            let on = step(north, next, below, false).expect("a jump at the north pole");
            assert!((on - 2.0).abs() < 1e-12, "{on}");
            let up = Vec2::new(1.0, -0.5);
            let forward = step(south, Vec2::new(3.0 + shift, -FRAC_PI_2), up, true).expect("a jump at the south pole");
            assert!((forward - 2.0).abs() < 1e-12, "{forward}");
        }
        assert_eq!(
            step(Vec2::new(1.0, 0.0), Vec2::new(3.0, 0.0), below, true),
            None,
            "off a pole"
        );
        assert_eq!(
            step(north, Vec2::new(1.0 + 1e-9, FRAC_PI_2), below, true),
            None,
            "within the tolerance"
        );
        assert_eq!(
            step(north, Vec2::new(1.0 + TAU, FRAC_PI_2), below, true),
            None,
            "whole periods"
        );
        let cylinder = Surface::Cylinder(Cylinder::new(axes(), 2.0));
        assert_eq!(
            cylinder.pole_move(north, Vec2::new(3.0, FRAC_PI_2), below, 1e-5, true),
            None
        );
    }

    #[test]
    fn the_defined_width_is_that_of_the_knots_of_a_nurbs_in_a_direction_without_a_period() {
        assert_eq!(patch_with_a_pole().defined_widths(), Vec2::new(1.0, 1.0));
        let unbounded = Vec2::new(f64::INFINITY, f64::INFINITY);
        assert_eq!(pointed_cone().defined_widths(), unbounded);
        let cylinder = Surface::Cylinder(Cylinder::new(axes(), 2.0));
        assert_eq!(cylinder.defined_widths(), unbounded);
    }

    #[test]
    fn a_surface_narrower_than_the_reach_is_left_by_the_whole_reach() {
        // The bilinear patch of 1 × 1 at unit speed: a reach of 3 is three widths in both directions.
        use crate::knots::KnotVector;

        let linear = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("valid knots"));
        let points = vec![Vec3::ZERO, Vec3::Y, Vec3::X, Vec3::X + Vec3::Y];
        let patch = Surface::Nurbs(Arc::new(
            NurbsSurface::new(linear.clone(), linear, points, Vec::new()).expect("regular"),
        ));
        assert_eq!(patch.defined_speeds(), Vec2::new(1.0, 1.0));
        assert_eq!(patch.parameter_reach([Vec2::new(0.5, 0.5)], 3.0), Vec2::new(3.0, 3.0));
    }

    #[test]
    fn across_a_pole_a_reach_beyond_the_surface_stays_that_of_its_fastest_speed() {
        // In v the patch has speed 0 at its pole and 2 along its far side: a reach of 5 at the pole asks for 2.5 widths,
        // whatever the speed there, and a reach within the surface for one.
        let patch = patch_with_a_pole();
        assert_eq!(patch.defined_speeds().y, 2.0);
        assert_eq!(patch.parameter_reach([Vec2::new(0.0, 0.5)], 5.0).y, 2.5);
        assert_eq!(patch.parameter_reach([Vec2::new(0.0, 0.5)], 0.1).y, 1.0);
    }

    #[test]
    fn across_a_pole_without_a_period_the_reach_in_the_parameters_ends_at_the_width_of_the_surface() {
        let patch = patch_with_a_pole();
        assert!(patch.domain(Box2::unbounded()).range.max.y.is_infinite());
        let got = patch.parameter_reach([Vec2::new(0.0, 0.5)], 0.1);
        assert_eq!(got.y, 1.0);
    }

    #[test]
    fn near_a_pole_without_a_period_the_reach_in_the_parameters_is_the_one_at_the_pole() {
        // The special case against the general one: no jump between a pole and a speed one rounding above zero.
        let patch = patch_with_a_pole();
        let at = patch.parameter_reach([Vec2::new(0.0, 0.5)], 0.1);
        for u in [1e-16, 1e-12, 1e-8] {
            assert_eq!(patch.parameter_reach([Vec2::new(u, 0.5)], 0.1).y, at.y);
        }
        // Far from the pole the width does not bind.
        assert!(patch.parameter_reach([Vec2::new(1.0, 0.5)], 0.1).y < 0.1);
    }

    #[test]
    fn a_reach_in_the_parameters_beyond_an_end_of_the_surface_is_the_one_at_that_end() {
        // The patch does not go on beyond its pole at u = 0; a corner of a box about the pole lies there.
        let patch = patch_with_a_pole();
        assert_eq!(patch.held_at_ends(Box2::unbounded()).min.x, 0.0);
        for v in [0.0, 0.5, 1.0] {
            assert_eq!(
                patch.parameter_reach([Vec2::new(-0.25, v)], 0.1),
                patch.parameter_reach([Vec2::new(0.0, v)], 0.1)
            );
        }
    }

    #[test]
    #[should_panic(expected = "at a point at least")]
    fn a_reach_in_the_parameters_at_no_point_is_a_bug() {
        pointed_cone().parameter_reach([], 0.5);
    }

    #[test]
    fn a_curve_fitted_into_the_parameter_plane_lies_on_its_exact_points_in_space() {
        use std::f64::consts::TAU;

        use pm_numerics::sin;

        use crate::eval::PCurveEval;
        use crate::pcurve::PCurve;

        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let s = Surface::Cylinder(Cylinder::new(frame, 2.0));
        // A wave around the cylinder: open over a part of a turn, closed over a whole turn with a winding of one turn.
        let exact = |t: f64| Ok(Vec2::new(t, sin(3.0 * t)));
        for (breaks, winding) in [(vec![0.0, 2.0], None), (vec![0.0, TAU], Some(Vec2::new(TAU, 0.0)))] {
            let (pcurve, error) = s.fit_pcurve(breaks.clone(), winding, exact).expect("fits");
            let grouped = s.fit_pcurve_batched(breaks.clone(), winding, |ts| ts.iter().copied().map(exact).collect());
            assert_eq!(grouped, Ok((pcurve.clone(), error)));
            let failed = s.fit_pcurve_batched(breaks.clone(), winding, |_| Err(SolveError::Singular));
            assert_eq!(failed, Err(SolveError::Singular));
            assert!(matches!(pcurve, PCurve::Nurbs2(_)));
            assert!(error <= pm_numerics::FIT_ACCURACY, "{error}");
            for k in 0..=50 {
                let t = breaks[1] * f64::from(k) / 50.0;
                let (f, e) = (pcurve.eval(t), Vec2::new(t, sin(3.0 * t)));
                assert!(
                    s.eval(f.x, f.y).dist(s.eval(e.x, e.y)) <= crate::FIT_TRUE_ACCURACY,
                    "at {t}"
                );
            }
            if let Some(w) = winding {
                assert!(
                    (pcurve.eval(TAU + 0.5) - pcurve.eval(0.5) - w).length() < 1e-9,
                    "periodic with the winding"
                );
            }
        }
    }

    #[test]
    fn a_tube_has_the_radius_of_its_balls_in_every_representation_that_records_them() {
        use crate::test_support::blend_fixtures::{box_round, growing, rim_round};

        let straight = Surface::Blend(Arc::new(box_round()));
        let rim = Surface::Blend(Arc::new(rim_round()));
        assert_eq!(straight.tube_radius(), Some(2.0));
        assert_eq!(rim.tube_radius(), Some(1.0));
        assert_eq!(
            Surface::Cylinder(Cylinder::new(axes(), 2.0)).tube_radius(),
            straight.tube_radius()
        );
        assert_eq!(
            Surface::Torus(Torus::new(axes(), 3.0, 1.0)).tube_radius(),
            rim.tube_radius()
        );
        assert_eq!(Surface::Sphere(Sphere::new(axes(), 2.0)).tube_radius(), Some(2.0));
        assert_eq!(Surface::Blend(Arc::new(growing())).tube_radius(), None);
        assert_eq!(Surface::Cone(Cone::new(axes(), 2.0, 0.5)).tube_radius(), None);
        assert_eq!(Surface::Plane(Plane::new(axes())).tube_radius(), None);
    }

    #[test]
    fn the_enum_forwards_to_the_variant() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let s = Surface::Cylinder(Cylinder::new(frame, 2.0));
        assert!((s.eval(0.0, 1.0) - Vec3::new(2.0, 0.0, 1.0)).length() < 1e-15);
        assert_eq!(s.normal(0.0, 0.0), Vec3::X);
        assert_eq!(s.periods().0, Some(std::f64::consts::TAU));
        let region = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0));
        assert_eq!(s.domain(region).range, region);
    }

    #[test]
    fn the_apex_of_a_cone_and_the_poles_of_a_sphere_are_poles_a_rim_is_none() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let sphere = Surface::Sphere(Sphere::new(frame, 2.0));
        let tol = 1e-9;
        assert!(sphere.is_pole(Vec2::new(0.3, std::f64::consts::FRAC_PI_2), tol));
        assert!(sphere.is_pole(Vec2::new(4.0, -std::f64::consts::FRAC_PI_2), tol));
        assert!(!sphere.is_pole(Vec2::new(0.3, 1.5), tol));
        let cone = Cone::new(frame, 1.0, 0.5);
        let apex = Vec2::new(1.0, cone.apex_v());
        let cone = Surface::Cone(cone);
        assert!(cone.is_pole(apex, tol));
        assert!(!cone.is_pole(Vec2::new(1.0, 0.0), tol));
        let torus = Surface::Torus(Torus::new(frame, 20.0, 2.0));
        assert!(!torus.is_pole(Vec2::new(1.0, 2.0), tol), "a ring has no pole");
        assert!(
            !Surface::Plane(Plane::new(frame)).is_pole(Vec2::ZERO, tol),
            "a plane has no period"
        );
    }

    #[test]
    fn a_curve_of_the_parameter_plane_is_held_up_to_a_pole_within_the_reach_and_not_past_it() {
        use crate::line2::Line2;

        let radius = 10.0;
        let sphere = Surface::Sphere(Sphere::new(axes(), radius));
        let reach = 1e-5;
        // The change of v that covers the reach at the pole, where v moves the point at the speed of the radius.
        let at_pole = reach / radius;
        let meridian = PCurve::Line2(Line2::new(Vec2::new(0.3, 0.0), Vec2::new(0.0, 1.0)));
        assert!(sphere.holds_pcurve(&meridian, (-FRAC_PI_2, FRAC_PI_2), reach));
        assert!(sphere.holds_pcurve(&meridian, (0.0, FRAC_PI_2 + at_pole / 2.0), reach));
        assert!(!sphere.holds_pcurve(&meridian, (0.0, FRAC_PI_2 + at_pole * 2.0), reach));
        assert!(!sphere.holds_pcurve(&meridian, (-FRAC_PI_2 - 0.1, 0.0), reach));
        // Around the period of u there is no end: a latitude over more than a turn is held.
        let latitude = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.4), Vec2::new(1.0, 0.0)));
        assert!(sphere.holds_pcurve(&latitude, (-1.0, TAU + 1.0), reach));
        // A plane has no end.
        let plane = Surface::Plane(Plane::new(axes()));
        assert!(plane.holds_pcurve(&meridian, (-1e6, 1e6), 0.0));
    }

    #[test]
    fn a_ruling_of_a_cone_is_held_down_to_its_apex_and_not_past_it() {
        use crate::line2::Line2;

        // The cone with its apex at v = 0, where a step in u has no length at all: the change of u that covers a
        // reach there has no bound. A ruling that ends exactly on the apex is held like one that ends just above it,
        // where that change is large and finite; one that runs on past the apex is not.
        let cone = pointed_cone();
        let reach = 1e-5;
        let ruling = PCurve::Line2(Line2::new(Vec2::new(0.3, 0.0), Vec2::new(0.0, 1.0)));
        assert_eq!(cone.parameter_reach([Vec2::new(0.3, 0.0)], reach).x, f64::INFINITY);
        assert!(cone.holds_pcurve(&ruling, (0.0, 2.0), reach));
        assert!(cone.holds_pcurve(&ruling, (1e-9, 2.0), reach));
        assert!(cone.holds_pcurve(&ruling, (-reach / 2.0, 2.0), reach));
        assert!(!cone.holds_pcurve(&ruling, (-0.1, 2.0), reach));
        // A circle around the apex itself, where every u is the same point, is held as well.
        let around = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.0)));
        assert!(cone.holds_pcurve(&around, (0.0, 1.0), reach));
    }

    #[test]
    fn the_line_that_contracts_at_a_pole_runs_in_u_on_the_analytic_surfaces() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let tol = 1e-9;
        let sphere = Surface::Sphere(Sphere::new(frame, 2.0));
        let north = Vec2::new(0.3, std::f64::consts::FRAC_PI_2);
        assert_eq!(sphere.pole_axis(north, tol), Some(ParameterAxis::U));
        assert_eq!(sphere.pole_axis(Vec2::new(0.3, 1.5), tol), None, "beside the pole");
        let cone = Cone::new(frame, 1.0, 0.5);
        let apex = Vec2::new(1.0, cone.apex_v());
        let cone = Surface::Cone(cone);
        assert_eq!(cone.pole_axis(apex, tol), Some(ParameterAxis::U));
        assert_eq!(cone.pole_axis(Vec2::new(1.0, 0.0), tol), None);

        let torus = Torus::new(frame, 1.0, 2.0);
        let spindle = Surface::Torus(torus);
        let on_the_axis = torus.spindle_end();
        assert_eq!(
            spindle.pole_axis(Vec2::new(0.7, on_the_axis), tol),
            Some(ParameterAxis::U)
        );
        assert_eq!(spindle.pole_axis(Vec2::new(0.7, 0.0), tol), None);
        assert_eq!(Surface::Plane(Plane::new(frame)).pole_axis(Vec2::ZERO, tol), None);
    }

    #[test]
    fn the_types_whose_definition_allows_a_fold_can_fold() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let profile = crate::Curve::Circle(crate::Circle::new(frame, 3.0));
        let regular = [
            Surface::Plane(Plane::new(frame)),
            Surface::Cylinder(Cylinder::new(frame, 2.0)),
            Surface::Cone(Cone::new(frame, 1.0, 0.5)),
            Surface::Sphere(Sphere::new(frame, 2.0)),
            Surface::Torus(Torus::new(frame, 1.0, 2.0)),
            Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile, Vec3::Z))),
        ];
        assert!(regular.iter().all(|s| !s.can_fold()), "a spindle torus as well");
        // The round of radius 2 of the edge x in [0, 10] of a box (front y = 0, top z = 10).
        let round = crate::test_support::blend_fixtures::box_round();
        assert!(Surface::Blend(Arc::new(round)).can_fold());
        // A sweep of a line along a circle folds where the line reaches the centre of the circle (1 − κ·x = 0), a loft
        // where its sections cross: both by their definition, whatever an instance does.
        let spine = crate::Curve::Circle(crate::Circle::new(frame, 2.0));
        let line = crate::Curve::Line(crate::Line::new(Vec3::new(2.0, 0.0, 0.0), Vec3::X));
        let sweep = crate::SweepSurface::new(line, spine, Vec3::Z, 0.0, crate::Twist::Rate(0.0));
        assert!(Surface::Sweep(Arc::new(sweep)).can_fold());
        let half = |z: f64| {
            let frame = Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel");
            crate::loft_surface::LoftSection::new(
                crate::Curve::Circle(crate::Circle::new(frame, 3.0)),
                crate::loft_surface::SectionMap::Affine {
                    t_start: 0.0,
                    t_end: PI,
                },
            )
        };
        let loft = Surface::Loft(Arc::new(crate::loft_surface::LoftSurface::new(
            vec![half(0.0), half(2.0)],
            crate::loft_surface::LoftBlend::new(&[0.0, 2.0]),
        )));
        assert!(loft.can_fold());
    }

    #[test]
    fn a_piece_is_regular_where_its_normals_lie_on_one_side_and_an_offset_is_asked_for_its_centres() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let piece = |u: f64| Box2::new(Vec2::ZERO, Vec2::new(u, 0.5));
        // The normals of a sphere over a third of a turn lie on one side of a plane, those over a whole one do not.
        let sphere = Surface::Sphere(Sphere::new(frame, 2.0));
        let unknown = Regularity::Open {
            ends_at_middle: false,
            halve: None,
        };
        assert_eq!(sphere.regularity_in(piece(1.0)), Regularity::Regular);
        assert_eq!(sphere.regularity_in(piece(TAU)), unknown);
        // Past the axis of a circle of radius 3 the normals of the offset still lie on one side.
        let profile = crate::Curve::Circle(crate::Circle::new(frame, 3.0));
        let tube = Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile, Vec3::Z)));
        let offset = |d: f64| Surface::Offset(Arc::new(OffsetSurface::on(tube.clone(), d).expect("an offset")));
        assert_eq!(offset(-1.0).regularity_in(piece(0.2)), Regularity::Regular);
        assert!(offset(-4.0).normal_cone(piece(0.2)).half_angle() < 0.2);
        let past = Regularity::Open {
            ends_at_middle: true,
            halve: Some(ParameterAxis::U),
        };
        assert_eq!(offset(-4.0).regularity_in(piece(0.2)), past);
    }

    #[test]
    fn a_surface_is_proven_regular_within_its_domain_and_by_the_proof_of_a_type_that_can_fold() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let region = |u: (f64, f64), v: (f64, f64)| Box2::new(Vec2::new(u.0, v.0), Vec2::new(u.1, v.1));
        // Every type that cannot fold, within its domain.
        let profile = crate::Curve::Circle(crate::Circle::new(frame, 3.0));
        let regular = [
            Surface::Plane(Plane::new(frame)),
            Surface::Cylinder(Cylinder::new(frame, 2.0)),
            Surface::Sphere(Sphere::new(frame, 2.0)),
            Surface::Torus(Torus::new(frame, 3.0, 1.0)),
            Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile, Vec3::Z))),
        ];
        assert!(
            regular
                .iter()
                .all(|s| s.is_proven_regular_over(region((0.0, 1.0), (0.2, 1.0))))
        );
        // A cone of radius 1 and half angle 0.5 ends at its apex, v = −1 / sin 0.5 ≈ −2.09.
        let cone = Surface::Cone(Cone::new(frame, 1.0, 0.5));
        assert!(cone.is_proven_regular_over(region((0.0, 1.0), (-2.0, 1.0))));
        assert!(!cone.is_proven_regular_over(region((0.0, 1.0), (-2.5, 1.0))));
        // A segment across a circle of radius 2: short of its centre, and through it.
        let spine = crate::Curve::Circle(crate::Circle::new(frame, 2.0));
        let line = crate::Curve::Line(crate::Line::new(Vec3::new(2.0, 0.0, 0.0), -Vec3::X));
        let sweep = Surface::Sweep(Arc::new(crate::SweepSurface::new(
            line,
            spine,
            Vec3::Z,
            0.0,
            crate::Twist::Rate(0.0),
        )));
        assert!(sweep.is_proven_regular_over(region((0.0, 1.5), (-1.0, 1.0))));
        assert!(!sweep.is_proven_regular_over(region((0.0, 3.0), (-1.0, 1.0))));
        // An offset of the extrusion of the circle of radius 3 outwards by 1, and inwards by 4 beyond its axis.
        let tube = &regular[4];
        let offset = |d: f64| Surface::Offset(Arc::new(OffsetSurface::on(tube.clone(), d).expect("an offset")));
        assert!(offset(1.0).is_proven_regular_over(region((0.0, 1.0), (0.0, 1.0))));
        assert!(!offset(-4.0).is_proven_regular_over(region((0.0, 1.0), (0.0, 1.0))));
        // A blend has no proof of its own here.
        let round = crate::test_support::blend_fixtures::box_round();
        assert!(!Surface::Blend(Arc::new(round)).is_proven_regular_over(region((1.0, 2.0), (-0.5, 0.5))));
    }

    #[test]
    fn only_surfaces_periodic_in_both_directions_are_doubly_periodic() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        assert!(Surface::Torus(Torus::new(frame, 20.0, 2.0)).is_doubly_periodic());
        assert!(!Surface::Torus(Torus::new(frame, 1.0, 2.0)).is_doubly_periodic());
        assert!(
            !Surface::Torus(Torus::new(frame, 2.0, 2.0)).is_doubly_periodic(),
            "a horn ends at its pole"
        );
        assert!(!Surface::Cylinder(Cylinder::new(frame, 2.0)).is_doubly_periodic());
        assert!(!Surface::Plane(Plane::new(frame)).is_doubly_periodic());
    }

    #[test]
    fn spheres_tori_of_every_kind_and_what_ends_in_two_poles_close_by_themselves() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        assert!(Surface::Sphere(Sphere::new(frame, 2.0)).closes_by_itself());
        // A ring, a horn and a spindle torus.
        for major in [20.0, 2.0, 1.0] {
            assert!(Surface::Torus(Torus::new(frame, major, 2.0)).closes_by_itself());
        }
        // An arch over the axis turned around it ends in a pole on either side, one that ends beside it in one alone,
        // and a half turn of the first has two rims.
        let turned = |end: Vec3, angle: f64| {
            let arch = crate::NurbsCurve::conic(Vec3::ZERO, Vec3::new(5.0, 0.0, 1.0), end, 1.0).expect("regular");
            let turned = crate::NurbsSurface::revolution(&arch, &frame, angle, LINEAR_RESOLUTION, LINEAR_RESOLUTION);
            Surface::Nurbs(Arc::new(turned.expect("regular")))
        };
        assert!(turned(Vec3::new(0.0, 0.0, 4.0), TAU).closes_by_itself());
        for open in [
            Surface::Plane(Plane::new(frame)),
            Surface::Cylinder(Cylinder::new(frame, 2.0)),
            turned(Vec3::new(1.0, 0.0, 4.0), TAU),
            turned(Vec3::new(0.0, 0.0, 4.0), PI),
        ] {
            assert!(!open.closes_by_itself());
        }
    }

    #[test]
    fn a_parameter_unrolled_across_the_seam_names_the_same_point_next_to_its_reference() {
        use std::f64::consts::TAU;

        // Equal up to the rounding of adding whole periods.
        let close = |a: Vec2, b: Vec2| (a - b).length() < 1e-12;
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let sphere = Surface::Sphere(Sphere::new(frame, 70.0));
        // The contact point a period below the point of the edge beside it: unrolled across the seam in u, v stays.
        let (uv, near) = (Vec2::new(-0.735, 0.3), Vec2::new(5.547, -0.2));
        let unrolled = sphere.unrolled(uv, near);
        assert!(close(unrolled, Vec2::new(-0.735 + TAU, 0.3)), "{unrolled:?}");
        assert!(sphere.eval(unrolled.x, unrolled.y).dist(sphere.eval(uv.x, uv.y)) < 1e-12);
        // Several periods away, and already next to the reference.
        assert!(close(
            sphere.unrolled(Vec2::new(-0.735 - 2.0 * TAU, 0.3), near),
            unrolled
        ));
        assert_eq!(sphere.unrolled(unrolled, near), unrolled);
        // Periodic in both directions on a ring torus; in none on a plane.
        let torus = Surface::Torus(Torus::new(frame, 20.0, 2.0));
        let shifted = Vec2::new(0.1 - TAU, 0.2 + 2.0 * TAU);
        assert!(close(torus.unrolled(shifted, Vec2::ZERO), Vec2::new(0.1, 0.2)));
        let plane = Surface::Plane(Plane::new(frame));
        assert_eq!(plane.unrolled(shifted, Vec2::ZERO), shifted);
    }

    #[test]
    fn a_region_holds_a_place_in_some_turn_and_every_place_along_a_period_it_covers() {
        use std::f64::consts::TAU;

        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let cylinder = Surface::Cylinder(Cylinder::new(frame, 2.0));
        // A region over most of a turn: a place beside it in u, in any turn, is not held, one in it is in every turn.
        let most = Box2::new(Vec2::new(0.5, 0.0), Vec2::new(5.5, 10.0));
        assert!(cylinder.region_holds(most, Vec2::new(3.0 + TAU, 5.0)));
        assert!(!cylinder.region_holds(most, Vec2::new(0.1, 5.0)));
        assert!(!cylinder.region_holds(most, Vec2::new(0.1 + TAU, 5.0)));
        assert!(
            !cylinder.region_holds(most, Vec2::new(3.0, 11.0)),
            "beyond it along the axis"
        );
        // One period about its middle, as a region that covers a period is laid: the places half a period from the
        // middle are held at both ends, as the general case holds the places just inside them.
        let (lo, hi) = (-0.154_648_871_487_210_74, 6.128_536_435_692_375);
        let period = Box2::new(Vec2::new(lo, -10.0), Vec2::new(hi, 0.0));
        for u in [lo, hi, lo + 1e-9, hi - 1e-9, lo - TAU, hi + TAU, 3.0] {
            assert!(cylinder.region_holds(period, Vec2::new(u, -5.0)), "u = {u}");
        }
        assert!(
            !cylinder.region_holds(period, Vec2::new(hi, 1.0)),
            "beyond it along the axis"
        );
        // A plane has no period: the region holds what it contains.
        let plane = Surface::Plane(Plane::new(frame));
        assert!(plane.region_holds(period, Vec2::new(hi, -5.0)));
        assert!(!plane.region_holds(period, Vec2::new(hi + TAU, -5.0)));
    }

    #[test]
    fn only_analytic_surfaces_with_a_distance_are_implicit() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let cylinder = Surface::Cylinder(Cylinder::new(frame, 2.0));
        let implicit = cylinder.implicit().expect("a cylinder has a distance");
        let p = Vec3::new(3.0, 0.0, 1.0);
        assert_eq!(implicit.signed_distance(p), (1.0, Vec3::X));
        assert_eq!(implicit.uv_of(p, Vec2::ZERO), Vec2::new(0.0, 1.0));
        assert!(Surface::Torus(Torus::new(frame, 1.0, 2.0)).implicit().is_none());
        let profile = crate::Curve::Circle(crate::Circle::new(frame, 3.0));
        assert!(
            Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile, Vec3::Z)))
                .implicit()
                .is_none()
        );
    }

    #[test]
    fn a_sphere_is_smooth_at_its_poles_and_a_cone_not_at_its_apex() {
        let frame = Frame::new(Vec3::new(1.0, -2.0, 0.5), Vec3::new(0.3, 0.2, 1.0), Vec3::X).expect("a frame");
        let sphere = Surface::Sphere(crate::Sphere::new(frame, 3.0));
        let poles = sphere.poles();
        assert_eq!(poles.len(), 2);
        for pole in &poles {
            assert!(sphere.is_smooth_at_pole(pole, (0.0, TAU), 100.0));
            assert!(sphere.is_smooth_at_pole(pole, (0.5, 1.0), 100.0));
        }
        let cone = Surface::Cone(crate::Cone::new(frame, 1.0, 0.4));
        let apex = cone.poles()[0];
        assert!(!cone.is_smooth_at_pole(&apex, (0.0, TAU), 1.0));
        // Even a sliver of the cone at its apex turns its normal by more than the resolution over the lever.
        assert!(!cone.is_smooth_at_pole(&apex, (0.0, 1e-3), 1.0));
        // Over no lever any two normals agree.
        assert!(cone.is_smooth_at_pole(&apex, (0.0, TAU), 0.0));
    }

    /// How closely the NURBS of revolution of the test of their poles follow the circles of their turn: far below the
    /// angle a normal may turn by over the lever of that test.
    const REVOLUTION_ACCURACY: f64 = 1e-9;

    #[test]
    fn a_nurbs_of_revolution_is_smooth_where_its_meridian_meets_the_axis_at_a_right_angle_and_not_at_a_tip() {
        // Turned about z from the axis outwards: a quarter of a circle of radius 2 from its top, tangent to x there,
        // which closes the dome smoothly; and a segment down at 45°, which leaves a tip as the apex of a cone.
        let revolved = |points: &[Vec3], tangents: [Vec3; 2]| {
            let profile = crate::NurbsCurve::interpolating(
                &[0.0, 1.0, 2.0][..points.len()],
                points,
                crate::CubicEnds::Open([Some(tangents[0]), Some(tangents[1])]),
            )
            .expect("a regular profile");
            Surface::Nurbs(std::sync::Arc::new(
                crate::NurbsSurface::revolution(&profile, &axes(), TAU, REVOLUTION_ACCURACY, LINEAR_RESOLUTION)
                    .expect("regular"),
            ))
        };
        let (s, c) = sin_cos(FRAC_PI_2 / 2.0);
        let dome = revolved(
            &[
                Vec3::new(0.0, 0.0, 2.0),
                Vec3::new(2.0 * s, 0.0, 2.0 * c),
                Vec3::new(2.0, 0.0, 0.0),
            ],
            [Vec3::X * (PI / 2.0), Vec3::Z * (-PI / 2.0)],
        );
        let tip = revolved(
            &[Vec3::new(0.0, 0.0, 2.0), Vec3::new(2.0, 0.0, 0.0)],
            [Vec3::new(2.0, 0.0, -2.0), Vec3::new(2.0, 0.0, -2.0)],
        );
        for (surface, smooth) in [(dome, true), (tip, false)] {
            let poles = surface.poles();
            assert_eq!(poles.len(), 1, "the start of the profile, on the axis");
            assert_eq!(surface.is_smooth_at_pole(&poles[0], (0.0, TAU), 10.0), smooth);
        }
    }

    #[test]
    fn analytic_surfaces_invert_in_closed_form() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let sphere = Surface::Sphere(crate::Sphere::new(frame, 2.0));
        let uv = sphere
            .uv_of(sphere.eval(7.0, 0.5), Vec2::new(6.5, 0.0))
            .expect("analytic");
        assert!((uv - Vec2::new(7.0, 0.5)).length() < 1e-14, "unrolled near 6.5: {uv:?}");
        let profile = crate::Curve::Circle(crate::Circle::new(frame, 3.0));
        let extrusion = Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile, Vec3::Z)));
        assert_eq!(extrusion.uv_of(Vec3::ZERO, Vec2::ZERO), None);
    }

    #[test]
    fn newton_ends_at_the_nearest_point_from_near_it() {
        let frame = Frame::new(Vec3::new(0.5, -1.0, 2.0), Vec3::new(0.2, -0.3, 1.0), Vec3::X).expect("not parallel");
        let torus = Surface::Torus(Torus::new(frame, 3.0, 1.0));
        let p = Vec3::new(3.5, 1.0, 2.5);
        let near = torus.uv_of(p, Vec2::new(0.5, 0.0)).expect("analytic");
        let region = Box2::new(near - Vec2::new(1.0, 1.0), near + Vec2::new(1.0, 1.0));
        let uv = foot(&torus, p, near + Vec2::new(0.2, -0.1), region, 1e-12).expect("Newton converges");
        assert!((uv - near).length() < 1e-9, "{uv:?} against {near:?}");
        // A start outside the region is clamped into it.
        let clamped = foot(&torus, p, near + Vec2::new(0.3, 7.0), region, 1e-12).expect("Newton converges");
        assert!((clamped - near).length() < 1e-9, "{clamped:?} against {near:?}");
    }

    /// One surface of each analytic type, in a general position.
    fn analytic_surfaces() -> [Surface; 5] {
        let frame = Frame::new(Vec3::new(1.0, -2.0, 0.5), Vec3::new(0.2, 0.3, 1.0), Vec3::X).expect("not parallel");
        [
            Surface::Plane(Plane::new(frame)),
            Surface::Cylinder(Cylinder::new(frame, 3.0)),
            Surface::Cone(Cone::new(frame, 2.0, 0.5)),
            Surface::Sphere(Sphere::new(frame, 4.0)),
            Surface::Torus(Torus::new(frame, 6.0, 1.5)),
        ]
    }

    /// The special case against the general one: a box the signed distance excludes holds no point within the
    /// accuracy of the surface, measured at its nearest point ([`AnalyticSurface::uv_of`]) over a grid of the box; a
    /// box across the surface is not excluded, one far off is. About the cone also beyond its apex, where the nearest
    /// point is the apex.
    #[test]
    fn a_box_excluded_by_the_signed_distance_lies_beyond_the_accuracy_of_the_whole_surface() {
        const ACCURACY: f64 = 1e-3;
        const GRID: usize = 4;
        let half = Vec3::new(0.3, 0.2, 0.25);
        for surface in analytic_surfaces() {
            let implicit = surface.implicit().expect("an analytic surface with a distance");
            let mut excluded = 0;
            for (u, v) in [(0.4, 0.3), (2.0, -1.5), (4.5, 1.2), (0.4, -6.0)] {
                for height in [-3.0, -0.6, -0.2, 0.0, 0.1, 0.5, 2.0] {
                    let p = surface.eval(u, v) + SurfaceEval::normal(&surface, u, v) * height;
                    let bounds = Box3::new(p - half, p + half);
                    if !implicit.excludes(&bounds, ACCURACY) {
                        continue;
                    }
                    excluded += 1;
                    for i in 0..=GRID {
                        for j in 0..=GRID {
                            for k in 0..=GRID {
                                let f = |n: usize| 2.0 * n as f64 / GRID as f64 - 1.0;
                                let q = p + Vec3::new(half.x * f(i), half.y * f(j), half.z * f(k));
                                let uv = surface.uv_of(q, Vec2::ZERO).expect("analytic");
                                let apart = q.dist(surface.eval(uv.x, uv.y));
                                assert!(apart > ACCURACY, "{q:?} lies {apart} from {surface}");
                            }
                        }
                    }
                }
            }
            assert!(excluded > 0, "some box far off {surface} is excluded");
            let on = surface.eval(0.4, 0.3);
            assert!(
                !implicit.excludes(&Box3::new(on - half, on + half), ACCURACY),
                "a box about a point of {surface}"
            );
        }
    }

    #[test]
    fn the_analytic_types_are_those_with_closed_forms() {
        for surface in analytic_surfaces() {
            assert!(surface.is_analytic(), "{surface}");
        }
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let profile = crate::Curve::Circle(crate::Circle::new(frame, 3.0));
        let extrusion = Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile, Vec3::Z)));
        assert!(!extrusion.is_analytic());
        assert!(extrusion.has_conic_parameter_lines());
        assert!(!extrusion.is_procedural());
        assert!(analytic_surfaces().iter().all(|s| !s.is_procedural()));
        // A loft between two half circles: evaluated along its sections, procedural.
        let half = |z: f64| {
            let frame = Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel");
            crate::loft_surface::LoftSection::new(
                crate::Curve::Circle(crate::Circle::new(frame, 3.0)),
                crate::loft_surface::SectionMap::Affine {
                    t_start: 0.0,
                    t_end: PI,
                },
            )
        };
        let loft = Surface::Loft(Arc::new(crate::loft_surface::LoftSurface::new(
            vec![half(0.0), half(2.0)],
            crate::loft_surface::LoftBlend::new(&[0.0, 2.0]),
        )));
        assert!(loft.is_procedural() && !loft.is_analytic());
        for surface in analytic_surfaces() {
            assert!(surface.has_conic_parameter_lines(), "{surface}");
        }
    }

    #[test]
    fn the_signed_distance_is_convex_times_its_sign_where_it_has_one() {
        let frame = Frame::new(Vec3::new(1.0, -2.0, 0.5), Vec3::new(0.2, 0.3, 1.0), Vec3::X).expect("not parallel");
        let flipped = Frame::new(Vec3::new(1.0, -2.0, 0.5), -Vec3::new(0.2, 0.3, 1.0), Vec3::X).expect("a frame");
        let mut surfaces = analytic_surfaces().to_vec();
        surfaces.extend([
            Surface::Cylinder(Cylinder::new(flipped, 3.0)),
            Surface::Sphere(Sphere::new(flipped, 4.0)),
        ]);
        let points = [
            Vec3::new(4.0, 1.0, -2.0),
            Vec3::new(-3.0, 0.5, 6.0),
            Vec3::new(1.2, -1.9, 0.4),
            Vec3::new(7.0, -5.0, 1.0),
        ];
        for surface in surfaces {
            let implicit = surface.implicit().expect("an analytic surface with a distance");
            let Some(sign) = implicit.convex_sign() else {
                assert!(matches!(surface, Surface::Cone(_) | Surface::Torus(_)), "{surface}");
                continue;
            };
            let d = |p: Vec3| sign * implicit.signed_distance(p).0;
            for &a in &points {
                for &b in &points {
                    for k in 1..4 {
                        let s = f64::from(k) / 4.0;
                        let between = d(a * (1.0 - s) + b * s);
                        assert!(
                            between <= d(a) * (1.0 - s) + d(b) * s + 1e-12,
                            "{surface} between {a:?} and {b:?}"
                        );
                    }
                }
            }
        }
        let torus = Surface::Torus(Torus::new(frame, 6.0, 1.5));
        assert_eq!(torus.implicit().expect("R > r").convex_sign(), None);
    }

    #[test]
    fn the_distance_over_a_box_holds_the_distance_at_its_points_and_is_tight_for_a_small_box() {
        let flipped = Frame::new(Vec3::new(1.0, -2.0, 0.5), -Vec3::new(0.2, 0.3, 1.0), Vec3::X).expect("a frame");
        let mut surfaces = analytic_surfaces().to_vec();
        surfaces.extend([
            Surface::Cylinder(Cylinder::new(flipped, 3.0)),
            Surface::Sphere(Sphere::new(flipped, 4.0)),
        ]);
        let centres = [
            Vec3::new(4.0, 1.0, -2.0),
            Vec3::new(-3.0, 0.5, 6.0),
            Vec3::new(0.1, 0.2, 0.3),
        ];
        for surface in &surfaces {
            let Some(implicit) = surface.implicit() else {
                continue;
            };
            for &c in &centres {
                for half in [1e-6, 0.3, 2.0] {
                    let boxed = Box3::from_point(c).expanded(half);
                    let range = implicit.distance_over(&boxed);
                    for k in 0..27 {
                        let at = |i: usize| [-half, 0.0, half][(k / i) % 3];
                        let p = c + Vec3::new(at(1), at(3), at(9));
                        let (d, _) = implicit.signed_distance(p);
                        assert!(
                            range.lo() <= d + 1e-12 && d - 1e-12 <= range.hi(),
                            "{surface} at {p:?}: {d} {range:?}"
                        );
                    }
                    // About as wide as the box: d is 1-Lipschitz, the enclosure over ranges a few times that.
                    if half < 1e-3 {
                        assert!(range.hi() - range.lo() <= 10.0 * half, "{surface} {range:?}");
                    }
                }
            }
        }
    }

    #[test]
    fn the_second_derivative_of_the_distance_is_that_of_its_gradient_and_its_bounds_hold_over_a_box() {
        let flipped = Frame::new(Vec3::new(1.0, -2.0, 0.5), -Vec3::new(0.2, 0.3, 1.0), Vec3::X).expect("a frame");
        let mut surfaces = analytic_surfaces().to_vec();
        surfaces.extend([
            Surface::Cylinder(Cylinder::new(flipped, 3.0)),
            Surface::Sphere(Sphere::new(flipped, 4.0)),
        ]);
        let points = [
            Vec3::new(4.0, 1.0, -2.0),
            Vec3::new(-3.0, 0.5, 6.0),
            Vec3::new(7.0, -5.0, 1.0),
        ];
        let directions = [Vec3::X, Vec3::Y, Vec3::Z, Vec3::new(0.6, -0.48, 0.64)];
        const STEP: f64 = 1e-5;
        for surface in surfaces {
            let implicit = surface.implicit().expect("an analytic surface with a distance");
            for &p in &points {
                let hessian = implicit
                    .second_derivative(p)
                    .expect("off the axis and the middle circle");
                // H · h is the change of the gradient along h, by central differences.
                for &h in &directions {
                    let change = (implicit.signed_distance(p + h * STEP).1 - implicit.signed_distance(p - h * STEP).1)
                        * (1.0 / (2.0 * STEP));
                    assert!((hessian * h).dist(change) < 1e-6, "{surface} at {p:?} along {h:?}");
                }
                // The bounds over a box about p hold at its points: |H h| for the second derivative, and the change
                // of H h · h along h for the third.
                let boxed = Box3::from_point(p).expanded(0.5);
                let (k2, k3) = implicit
                    .higher_derivative_bounds(&boxed)
                    .expect("the box is off the axis");
                let (k2, k3) = (k2.value(), k3.value());
                for &q in &[p, p + Vec3::new(0.4, -0.3, 0.2), p - Vec3::new(0.1, 0.45, -0.3)] {
                    let at = implicit.second_derivative(q).expect("off the axis");
                    for &h in &directions {
                        let h = h.normalized().expect("a direction");
                        assert!((at * h).length() <= k2 * (1.0 + 1e-12), "{surface} |H h| at {q:?}");
                        let third = |q: Vec3| implicit.second_derivative(q).expect("off the axis") * h;
                        let change = (third(q + h * STEP) - third(q - h * STEP)).dot(h) / (2.0 * STEP);
                        assert!(
                            change.abs() <= k3 * (1.0 + 1e-6),
                            "{surface} D³d at {q:?}: {change} > {k3}"
                        );
                    }
                }
            }
        }
        // No bound over a box that reaches the axis or the centre; zero for a plane.
        let axis = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
        let cylinder = Surface::Cylinder(Cylinder::new(axis, 2.0));
        let across = Box3::new(Vec3::new(-0.5, -0.5, 0.0), Vec3::new(0.5, 0.5, 1.0));
        let implicit = cylinder.implicit().expect("a cylinder");
        assert_eq!(implicit.higher_derivative_bounds(&across), None);
        assert_eq!(implicit.second_derivative(Vec3::new(0.0, 0.0, 3.0)), None);
        let plane = Surface::Plane(Plane::new(axis));
        assert_eq!(
            plane.implicit().expect("a plane").higher_derivative_bounds(&across),
            Some((UpperBound::ZERO, UpperBound::ZERO))
        );
        // A torus: none over a box about a point of its middle circle, nor about its axis; a bound beside both.
        let torus = Surface::Torus(Torus::new(axis, 3.0, 1.0));
        let implicit = torus.implicit().expect("a torus");
        let about = |p: Vec3| implicit.higher_derivative_bounds(&Box3::from_point(p).expanded(0.1));
        assert_eq!(about(Vec3::new(3.0, 0.0, 0.0)), None);
        assert_eq!(about(Vec3::new(0.0, 0.0, 0.5)), None);
        assert!(about(Vec3::new(3.5, 0.0, 0.0)).is_some());
    }

    #[test]
    fn the_closed_foot_is_the_foot_of_newton_from_a_near_start() {
        const ACCURACY: f64 = 1e-10;
        for surface in analytic_surfaces() {
            for (i, height) in [-0.3, 0.0, 0.2, 0.8].into_iter().enumerate() {
                // Points around the surface, off it along the normal; periodic directions in several turns.
                let u = 0.4 + 1.1 * i as f64 + TAU * (i as f64 - 1.0);
                let on = Vec2::new(u, 0.3 + 0.1 * i as f64);
                let p = surface.eval(on.x, on.y) + SurfaceEval::normal(&surface, on.x, on.y) * height;
                let start = on + Vec2::new(0.05, -0.04);
                let region = Box2::new(on - Vec2::new(1.0, 1.0), on + Vec2::new(1.0, 1.0));
                let closed = surface.foot(p, start, region, ACCURACY).expect("the closed form");
                let newton = foot(&surface, p, start, region, ACCURACY).expect("Newton converges");
                assert!(
                    (closed - on).length() < 1e-9,
                    "{closed:?} against {on:?} on {surface:?}"
                );
                assert!(
                    (closed - newton).length() < 1e-7,
                    "{closed:?} against {newton:?} on {surface:?}"
                );
            }
        }
    }

    #[test]
    fn the_closed_foot_lies_in_the_turn_of_the_start() {
        for surface in analytic_surfaces() {
            if !matches!(surface, Surface::Plane(_)) {
                let on = Vec2::new(0.7, 0.2);
                let p = surface.eval(on.x, on.y);
                let start = on + Vec2::new(2.0 * TAU, 0.0);
                let uv = surface
                    .foot(p, start, Box2::unbounded(), 1e-10)
                    .expect("the closed form");
                assert!((uv - start).length() < 1e-9, "{uv:?} near {start:?} on {surface:?}");
            }
        }
    }

    #[test]
    fn a_closed_foot_outside_the_region_is_left_to_newton() {
        const ACCURACY: f64 = 1e-10;
        for surface in analytic_surfaces() {
            let on = Vec2::new(0.7, 0.2);
            let p = surface.eval(on.x, on.y);
            // The foot lies beyond the region in both directions, so that it comes back at a corner of the rim.
            let region = Box2::new(on + Vec2::new(0.2, 0.2), on + Vec2::new(0.5, 0.5));
            let start = on + Vec2::new(0.3, 0.3);
            let rim = surface.foot(p, start, region, ACCURACY);
            assert_eq!(rim, foot(&surface, p, start, region, ACCURACY), "on {surface:?}");
            if let Ok(uv) = rim {
                assert!(region.contains(uv), "{uv:?} in {region:?} on {surface:?}");
            }
        }
    }

    #[test]
    fn the_closed_foot_is_nearer_than_newton_from_the_far_side() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let cylinder = Surface::Cylinder(Cylinder::new(frame, 3.0));
        let p = Vec3::new(2.5, 0.0, 1.0);
        // From the opposite side Newton on the gradient stays at the stationary point there, the farthest one.
        let start = Vec2::new(PI, 1.0);
        let newton = foot(&cylinder, p, start, Box2::unbounded(), 1e-10).expect("the start is stationary");
        let closed = cylinder
            .foot(p, start, Box2::unbounded(), 1e-10)
            .expect("the closed form");
        assert!((cylinder.eval(newton.x, newton.y).dist(p) - 5.5).abs() < 1e-9);
        assert!((cylinder.eval(closed.x, closed.y).dist(p) - 0.5).abs() < 1e-9);
    }

    #[test]
    fn the_closed_foot_stops_at_the_ends_of_a_surface() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let cone = Cone::new(frame, 2.0, 0.5);
        let below = Vec3::new(0.0, 0.0, cone.apex_v() * cos(0.5) - 5.0);
        let uv = Surface::Cone(cone)
            .foot(below, Vec2::ZERO, Box2::unbounded(), 1e-10)
            .expect("the closed form");
        assert_eq!(uv.y, cone.apex_v());
    }

    #[test]
    fn a_surface_without_a_closed_form_keeps_newton() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let profile = crate::Curve::Circle(crate::Circle::new(frame, 3.0));
        let extrusion = Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile, Vec3::Z)));
        let p = Vec3::new(3.5, 0.5, 2.0);
        let region = Box2::new(Vec2::new(-1.0, 0.0), Vec2::new(1.0, 4.0));
        let start = Vec2::new(0.2, 1.5);
        assert_eq!(
            extrusion.foot(p, start, region, 1e-10),
            foot(&extrusion, p, start, region, 1e-10)
        );
    }

    /// A surface without a closed form of its feet: a circle of radius 3 about the z axis, extruded along it.
    fn extruded_circle() -> Surface {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let profile = crate::Curve::Circle(crate::Circle::new(frame, 3.0));
        Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile, Vec3::Z)))
    }

    #[test]
    fn a_refined_foot_is_the_foot_that_newton_finds_to_a_far_tighter_accuracy() {
        let surface = extruded_circle();
        let region = Box2::new(Vec2::new(-1.0, 0.0), Vec2::new(1.0, 4.0));
        let p = Vec3::new(3.5, 0.5, 2.0);
        let start = Vec2::new(0.2, 1.5);
        // Found within a thousandth of a millimetre, the foot is off by up to that; refined, by its square.
        let coarse = surface.foot(p, start, region, 1e-3).expect("a foot within the region");
        let tight = surface.foot(p, start, region, 1e-13).expect("a foot within the region");
        let (refined, at) = surface.refined_foot(p, coarse, region);
        assert!(
            (coarse - tight).length() > 1e-9,
            "the coarse foot is not the foot yet: {coarse:?}"
        );
        assert!((refined - tight).length() < 1e-9, "{refined:?} against {tight:?}");
        assert_eq!(at, surface.derivatives(refined.x, refined.y, 2));
        // From the tight foot the step is the rounding.
        let (again, _) = surface.refined_foot(p, tight, region);
        assert!((again - tight).length() < 1e-13, "{again:?} against {tight:?}");
    }

    /// What the refinement is for: a point moved by less than the accuracy keeps the foot Newton found for it before,
    /// while its refined foot moves with it at the rate of the feet.
    #[test]
    fn a_refined_foot_follows_a_point_that_moves_by_less_than_the_accuracy_of_its_foot() {
        const ACCURACY: f64 = 1e-8;
        let surface = extruded_circle();
        let region = Box2::new(Vec2::new(-1.0, 0.0), Vec2::new(1.0, 4.0));
        let on = Vec2::new(0.3, 2.0);
        let at = surface.derivatives(on.x, on.y, 2);
        let normal = at.normal().expect("a regular point");
        let p = at.at(0, 0) + normal * 0.5;
        let found = surface.foot(p, on, region, ACCURACY).expect("the start is the foot");
        // A tenth of the accuracy along the circle, whose points at the distance 3.5 move 3.5 / 3 as far as their feet.
        let moved = p + at.at(1, 0).normalized().expect("a regular point") * (ACCURACY / 10.0);
        let held = surface
            .foot(moved, found, region, ACCURACY)
            .expect("within the accuracy of the start");
        assert_eq!(held, found, "Newton accepts the foot of the point before");
        let (refined, _) = surface.refined_foot(moved, held, region);
        let expected = (ACCURACY / 10.0) * 3.0 / 3.5 / at.at(1, 0).length();
        assert!(
            ((refined.x - on.x) - expected).abs() < 1e-3 * expected && (refined.y - on.y).abs() < 1e-15,
            "{refined:?} from {on:?}, expected a move of {expected:e} along u"
        );
    }

    /// The special case against the general one: where the foot is in closed form it is exact, and its refinement
    /// leaves it where it is, to the rounding.
    #[test]
    fn a_refined_closed_foot_stays_where_it_is() {
        for surface in analytic_surfaces() {
            let on = Vec2::new(0.7, 0.2);
            let at = surface.derivatives(on.x, on.y, 1);
            let p = at.at(0, 0) + at.normal().expect("a regular point") * 0.25;
            let foot = surface.foot(p, on, Box2::unbounded(), 1e-10).expect("the closed form");
            let (refined, _) = surface.refined_foot(p, foot, Box2::unbounded());
            assert!(
                (refined - foot).length() < 1e-12,
                "{refined:?} against {foot:?} on {surface:?}"
            );
        }
    }

    /// Beyond the centre of curvature a stationary point of the distance is no nearest point, and the equations of the
    /// foot have no step there: the point given comes back.
    #[test]
    fn a_foot_beyond_the_centre_of_curvature_is_not_refined() {
        let surface = extruded_circle();
        let on = Vec2::new(0.3, 2.0);
        let at = surface.derivatives(on.x, on.y, 2);
        // The far side of the axis of the circle, seen from its point at `on`.
        let (sine, cosine) = sin_cos(on.x);
        let p = at.at(0, 0) - Vec3::new(cosine, sine, 0.0) * 4.0;
        let (refined, back) = surface.refined_foot(p, on, Box2::unbounded());
        assert_eq!((refined, back), (on, at));
    }

    #[test]
    #[should_panic(expected = "a foot is refined within the region it was found in")]
    fn a_foot_outside_its_region_is_not_refined() {
        let region = Box2::new(Vec2::new(-1.0, 0.0), Vec2::new(1.0, 4.0));
        extruded_circle().refined_foot(Vec3::new(3.5, 0.5, 2.0), Vec2::new(2.0, 1.0), region);
    }

    #[test]
    #[should_panic(expected = "the accuracy of a foot is positive")]
    fn the_accuracy_of_a_closed_foot_is_checked_as_that_of_newton() {
        analytic_surfaces()[0]
            .foot(Vec3::ZERO, Vec2::ZERO, Box2::unbounded(), 0.0)
            .expect("no result");
    }

    #[test]
    fn the_foot_on_a_plane_is_the_orthogonal_projection() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let plane = Surface::Plane(Plane::new(frame));
        let region = Box2::new(Vec2::new(-1.0, -1.0), Vec2::new(1.0, 1.0));
        let uv = plane
            .foot(Vec3::new(0.3, -0.2, 5.0), Vec2::ZERO, region, 1e-12)
            .expect("a plane is linear");
        assert!((uv - Vec2::new(0.3, -0.2)).length() < 1e-15);
    }

    #[test]
    #[should_panic(expected = "rigid motions only")]
    fn a_surface_is_not_scaled() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let profile = crate::Curve::Line(crate::Line::new(Vec3::ZERO, Vec3::X));
        let extrusion = Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile, frame.z())));
        extrusion.transformed(&Transform::from_scale(2.0));
    }

    #[test]
    fn the_variants_are_numbered_in_their_order() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        assert_eq!(Surface::Plane(Plane::new(frame)).variant_index(), 0);
        assert_eq!(Surface::Torus(Torus::new(frame, 3.0, 1.0)).variant_index(), 4);
    }

    #[test]
    fn the_name_of_the_variant_is_its_identifier() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let plane = Surface::Plane(Plane::new(frame));
        let torus = Surface::Torus(Torus::new(frame, 3.0, 1.0));
        let profile = crate::Curve::Line(crate::Line::new(Vec3::ZERO, Vec3::X));
        let extrusion = Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile, frame.z())));
        assert_eq!(plane.variant_name(), "Plane");
        assert_eq!(torus.variant_name(), "Torus");
        assert_eq!(extrusion.variant_name(), "Extrusion");
        for surface in [&plane, &torus, &extrusion] {
            assert!(format!("{surface:?}").starts_with(surface.variant_name()));
        }
    }

    #[test]
    fn the_enum_stays_small() {
        assert!(std::mem::size_of::<Surface>() <= 128);
    }

    #[test]
    fn the_description_names_the_type_and_its_sizes() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        assert_eq!(
            Surface::Torus(Torus::new(frame, 20.0, 2.0)).to_string(),
            "torus R=20 r=2"
        );
        let profile = crate::Curve::Circle(crate::Circle::new(frame, 3.0));
        let extrusion = Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile, Vec3::Z)));
        assert_eq!(extrusion.to_string(), "extrusion of circle r=3");
    }
    /// How far beyond a held side the tests of [`Surface::held_at_ends`] evaluate: far beyond the parameter resolution
    /// at the sides, which lie within a few units of the origin.
    const BEYOND_A_HELD_SIDE: f64 = 1e-6;

    /// The places along each axis at which the tests of [`Surface::held_at_ends`] evaluate the held box, its sides
    /// included.
    const HELD_PLACES: usize = 8;

    /// The window the tests of [`Surface::held_at_ends`] hold: wider than every curve of their surfaces.
    fn held_window() -> Box2 {
        Box2::new(Vec2::new(-20.0, -20.0), Vec2::new(20.0, 20.0))
    }

    /// The straight quintic from `origin` along the unit `direction` over [0, `length`], bounded at both ends where its
    /// data end, as the data of an intersection.
    fn bounded_line(origin: Vec3, direction: Vec3, length: f64) -> Curve {
        let points: [Vec3; 6] = std::array::from_fn(|k| origin + direction * (length * k as f64 / 5.0));
        let curve = crate::NurbsCurve::from_c2_quintics(&[0.0, length], &[points], None)
            .expect("regular")
            .bounded([crate::DomainLimit::EndOfData; 2]);
        Curve::Nurbs(std::sync::Arc::new(curve))
    }

    /// The vertical line through the origin swept along a spine in the plane x = 0: its points at height u above the
    /// spine at v.
    fn sweep_along(profile: Curve, spine: Curve) -> Surface {
        Surface::Sweep(std::sync::Arc::new(crate::SweepSurface::new(
            profile,
            spine,
            Vec3::X,
            0.0,
            crate::Twist::Rate(0.0),
        )))
    }

    /// The segment from (0, 0, z) along x of length 2, u in [0, 1] along it, as data bounded at both ends where `data`.
    fn section(z: f64, data: bool) -> crate::LoftSection {
        let origin = Vec3::new(0.0, 0.0, z);
        let curve = if data {
            bounded_line(origin, Vec3::X, 2.0)
        } else {
            Curve::Line(crate::Line::new(origin, Vec3::X))
        };
        crate::LoftSection::new(
            curve,
            crate::SectionMap::Affine {
                t_start: 0.0,
                t_end: 2.0,
            },
        )
    }

    /// The loft of the segments at z = 0 and z = 2 (v in [0, 2] between them), data bounded at their ends where
    /// `data`.
    fn loft_of_sections(data: bool) -> crate::LoftSurface {
        crate::LoftSurface::new(
            vec![section(0.0, data), section(2.0, data)],
            crate::LoftBlend::new(&[0.0, 2.0]),
        )
    }

    /// The loft of [`loft_of_sections`] of lines, its start guided along the data of a vertical line from (0, 0, 0) to
    /// (0, 0, 2) bounded at both ends, its end kept.
    fn guided_by_data() -> Surface {
        let data = bounded_line(Vec3::ZERO, Vec3::Z, 2.0);
        let guide = crate::LoftGuide {
            chain: crate::CurveChain::single(data, 0.0, 2.0),
            parameters: vec![0.0, 2.0],
            alone: None,
        };
        let kept = crate::LoftAnchor::Kept(vec![Vec3::new(2.0, 0.0, 0.0), Vec3::new(2.0, 0.0, 2.0)]);
        Surface::GuidedLoft(std::sync::Arc::new(crate::GuidedLoftSurface::new(
            loft_of_sections(false),
            crate::LoftGuidance::Span {
                anchors: vec![crate::LoftAnchor::Guide(guide), kept],
                normals: vec![Vec3::Z; 2],
                between: [0, 1],
                fractions: [0.0, 1.0],
                map: crate::StretchMap::Affine,
            },
        )))
    }

    /// The surfaces on curves that hold at an end of such a curve, each with the box `held_at_ends` gives for
    /// [`held_window`]: an extrusion of data over [0, 3], a sweep along a spine of data over [0, 10] and one of a
    /// profile of data over [0, 3], a loft of sections of data over u in [0, 1] and a loft guided along data over v in
    /// [0, 2].
    fn held_on_data() -> Vec<(&'static str, Surface, Box2)> {
        let window = held_window();
        let in_u = |lo: f64, hi: f64| Box2::new(Vec2::new(lo, window.min.y), Vec2::new(hi, window.max.y));
        let in_v = |lo: f64, hi: f64| Box2::new(Vec2::new(window.min.x, lo), Vec2::new(window.max.x, hi));
        let vertical = Curve::Line(crate::Line::new(Vec3::ZERO, Vec3::Z));
        vec![
            (
                "extrusion",
                Surface::Extrusion(std::sync::Arc::new(ExtrusionSurface::new(
                    bounded_line(Vec3::ZERO, Vec3::X, 3.0),
                    Vec3::Z,
                ))),
                in_u(0.0, 3.0),
            ),
            (
                "sweep along a spine of data",
                sweep_along(vertical, bounded_line(Vec3::ZERO, Vec3::Y, 10.0)),
                in_v(0.0, 10.0),
            ),
            (
                "sweep of a profile of data",
                sweep_along(
                    bounded_line(Vec3::ZERO, Vec3::Z, 3.0),
                    Curve::Line(crate::Line::new(Vec3::ZERO, Vec3::Y)),
                ),
                in_u(0.0, 3.0),
            ),
            (
                "loft",
                Surface::Loft(std::sync::Arc::new(loft_of_sections(true))),
                in_u(0.0, 1.0),
            ),
            ("guided loft", guided_by_data(), in_v(0.0, 2.0)),
        ]
    }

    #[test]
    fn a_surface_on_curves_is_held_where_a_curve_is_and_evaluates_everywhere_in_the_held_box() {
        // The general case: every place of the held box, its sides included, evaluates with its derivatives.
        let window = held_window();
        for (name, surface, expected) in held_on_data() {
            let held = surface.held_at_ends(window);
            // The end of a guide comes to v by inverting its run, within the parameter resolution.
            let sides = [
                (held.min.x, expected.min.x),
                (held.max.x, expected.max.x),
                (held.min.y, expected.min.y),
                (held.max.y, expected.max.y),
            ];
            assert!(
                sides.iter().all(|&(a, b)| pm_numerics::same_parameter(a, b)),
                "{name}: {held:?}, not {expected:?}"
            );
            for i in 0..=HELD_PLACES {
                for j in 0..=HELD_PLACES {
                    let u = pm_numerics::part_bound(held.min.x, held.max.x, HELD_PLACES, i);
                    let v = pm_numerics::part_bound(held.min.y, held.max.y, HELD_PLACES, j);
                    let _ = surface.derivatives(u, v, 2);
                }
            }
        }
        // On curves that go on (lines, a circle as the spine) nothing is held: the box comes back with every bit, as
        // on the analytic surfaces.
        let vertical = Curve::Line(crate::Line::new(Vec3::ZERO, Vec3::Z));
        let circle = Curve::Circle(crate::Circle::new(
            Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("not parallel"),
            5.0,
        ));
        let going_on = [
            sweep_along(vertical.clone(), circle),
            Surface::Extrusion(std::sync::Arc::new(ExtrusionSurface::new(
                Curve::Line(crate::Line::new(Vec3::ZERO, Vec3::X)),
                Vec3::Z,
            ))),
            Surface::Loft(std::sync::Arc::new(loft_of_sections(false))),
        ];
        for surface in &going_on {
            assert_eq!(surface.held_at_ends(window), window, "{surface}");
            assert_eq!(surface.held_at_ends(Box2::unbounded()), Box2::unbounded(), "{surface}");
        }
    }

    #[test]
    fn a_surface_on_curves_and_a_curve_on_it_end_where_the_data_of_its_curves_do() {
        use crate::CurveEval;
        // The general case: the domain is the box the surface is held in, with the reason of the curve at each side it
        // ends at and none at the others, so that whoever follows a curve on it stops there or asks what continues it.
        let window = held_window();
        for (name, surface, held) in held_on_data() {
            let domain = surface.domain(window);
            let sides = |b: Box2| [b.min.x, b.max.x, b.min.y, b.max.y];
            for (side, (at, ends)) in crate::SurfaceSide::ALL
                .into_iter()
                .zip(sides(domain.range).into_iter().zip(sides(held)))
            {
                assert!(
                    pm_numerics::same_parameter(at, ends),
                    "{name}, {side:?}: {at}, not {ends}"
                );
                let ended = sides(window)[side.index()] != ends;
                let reason = ended.then_some(crate::DomainLimit::EndOfData);
                assert_eq!(domain.limit(side), reason, "{name}, {side:?}");
            }
            // A diagonal of the box, continued beyond both its corners.
            let along = (held.max - held.min).normalized().expect("a box with a width");
            let length = (held.max - held.min).length();
            let line = crate::PCurve::Line2(crate::Line2::new(held.min, along));
            let curve = Curve::Surface(std::sync::Arc::new(crate::SurfaceCurve::new(surface, line)));
            let ends = curve.domain(-1.0, length + 1.0);
            let on = ends.range.expect("the diagonal lies in the box");
            assert_eq!(
                (ends.start, ends.end),
                (Some(crate::DomainLimit::EndOfData), Some(crate::DomainLimit::EndOfData)),
                "{name}"
            );
            assert!(on.lo().abs() < BEYOND_A_HELD_SIDE && (on.hi() - length).abs() < BEYOND_A_HELD_SIDE);
            let _ = (curve.derivatives(on.lo(), 2), curve.derivatives(on.hi(), 2));
        }
        let going_on = Surface::Loft(std::sync::Arc::new(loft_of_sections(false)));
        assert_eq!(going_on.domain(window), crate::Domain::unlimited(window));
    }

    #[test]
    fn a_surface_on_curves_is_evaluated_up_to_the_parameter_resolution_beyond_the_end_of_their_data() {
        // The parameter of the surface comes to that of a curve by a map, which may be steeper than the resolutions of
        // the two differ: wherever `evaluated_at` says so, the surface is evaluated.
        for (name, surface, _) in held_on_data()
            .into_iter()
            .chain([("steep loft", steep_loft(), held_window())])
        {
            let held = surface.held_at_ends(held_window());
            let middle = (held.min + held.max) * 0.5;
            let beyond = |at: f64, sign: f64| at + sign * 0.9 * pm_numerics::parameter_resolution_at(at);
            for uv in [
                Vec2::new(beyond(held.min.x, -1.0), middle.y),
                Vec2::new(beyond(held.max.x, 1.0), middle.y),
                Vec2::new(middle.x, beyond(held.min.y, -1.0)),
                Vec2::new(middle.x, beyond(held.max.y, 1.0)),
            ] {
                assert!(surface.evaluated_at(uv), "{name} at {uv:?}");
                let _ = (surface.eval(uv.x, uv.y), surface.derivatives(uv.x, uv.y, 2));
            }
        }
    }

    /// The loft of two segments of length 40 as data bounded at both ends, u in [0, 1] along them: forty parameters of
    /// the curves to one of u.
    fn steep_loft() -> Surface {
        let section = |z: f64| {
            let map = crate::SectionMap::Affine {
                t_start: 0.0,
                t_end: 40.0,
            };
            crate::LoftSection::new(bounded_line(Vec3::Z * z, Vec3::X, 40.0), map)
        };
        Surface::Loft(std::sync::Arc::new(crate::LoftSurface::new(
            vec![section(0.0), section(2.0)],
            crate::LoftBlend::new(&[0.0, 2.0]),
        )))
    }

    #[test]
    fn a_place_on_the_end_of_the_data_of_a_surface_is_not_led_beyond_it() {
        // The line on which a guide ends is one across which the derivatives of a loft jump. A way across it leads to
        // the other side of such a line, and there is none.
        let surface = guided_by_data();
        for (v, way) in [(0.0, -Vec3::Z), (2.0, Vec3::Z)] {
            let uv = Vec2::new(0.5, v);
            let place = surface.side_towards(uv, way, 1e-5, crate::C1_JOINT_ORDER);
            assert!(surface.evaluated_at(place), "{place:?}");
            let _ = surface.derivatives(place.x, place.y, 2);
        }
    }

    #[test]
    fn the_region_a_surface_on_curves_gives_ends_with_its_data() {
        // The region a search for the nearest point covers: evaluated everywhere, also where a guide runs along one
        // piece of a chain whose data end before the loft does.
        for (name, surface, _) in held_on_data() {
            let held = surface.held_at_ends(Box2::unbounded());
            let region = surface.defined_region().expect("no inverse in closed form");
            assert!(
                held.expanded(BEYOND_A_HELD_SIDE).contains_box(&region),
                "{name}: {region:?}"
            );
        }
        let line = |z: f64| Curve::Line(crate::Line::new(Vec3::Z * z, Vec3::Z));
        let along = |curve: Curve| crate::ChainPiece::new(curve, 0.0, 1.0, false);
        let chain = crate::CurveChain::new(
            vec![along(bounded_line(Vec3::ZERO, Vec3::Z, 1.0)), along(line(1.0))],
            false,
        );
        let guide = crate::LoftGuide {
            alone: Some(0),
            chain,
            parameters: vec![0.0, 2.0],
        };
        let kept = crate::LoftAnchor::Kept(vec![Vec3::new(2.0, 0.0, 0.0), Vec3::new(2.0, 0.0, 2.0)]);
        let surface = Surface::GuidedLoft(std::sync::Arc::new(crate::GuidedLoftSurface::new(
            loft_of_sections(false),
            crate::LoftGuidance::Span {
                anchors: vec![crate::LoftAnchor::Guide(guide), kept],
                normals: vec![Vec3::Z; 2],
                between: [0, 1],
                fractions: [0.0, 1.0],
                map: crate::StretchMap::Affine,
            },
        )));
        let region = surface.defined_region().expect("no inverse in closed form");
        assert!((region.max.y - 1.0).abs() < BEYOND_A_HELD_SIDE, "{region:?}");
        let _ = surface.bounding_box(region);
        let _ = surface.derivatives(0.5, region.max.y, 2);
    }

    /// Evaluates the surface `index` of [`held_on_data`] just beyond the side `side` of the box it is held in, in the
    /// middle of the other direction: the precondition of the evaluation, which the held box keeps to. The sides of the
    /// box `held_at_ends` gives are checked against these per type in
    /// [`a_surface_on_curves_is_held_where_a_curve_is_and_evaluates_everywhere_in_the_held_box`].
    fn beyond_the_held_side(index: usize, side: crate::SurfaceSide) {
        let (_, surface, held) = held_on_data().swap_remove(index);
        let middle = (held.min + held.max) * 0.5;
        let uv = match side {
            crate::SurfaceSide::UMin => Vec2::new(held.min.x - BEYOND_A_HELD_SIDE, middle.y),
            crate::SurfaceSide::UMax => Vec2::new(held.max.x + BEYOND_A_HELD_SIDE, middle.y),
            crate::SurfaceSide::VMin => Vec2::new(middle.x, held.min.y - BEYOND_A_HELD_SIDE),
            crate::SurfaceSide::VMax => Vec2::new(middle.x, held.max.y + BEYOND_A_HELD_SIDE),
        };
        let _ = surface.eval(uv.x, uv.y);
    }

    #[test]
    #[should_panic(expected = "beyond an end it is not continued at")]
    fn evaluating_an_extrusion_beyond_the_end_of_the_data_of_its_profile_is_a_violated_precondition() {
        beyond_the_held_side(0, crate::SurfaceSide::UMax);
    }

    #[test]
    #[should_panic(expected = "beyond an end it is not continued at")]
    fn evaluating_a_sweep_beyond_the_end_of_the_data_of_its_spine_is_a_violated_precondition() {
        beyond_the_held_side(1, crate::SurfaceSide::VMin);
    }

    #[test]
    #[should_panic(expected = "beyond an end it is not continued at")]
    fn evaluating_a_sweep_beyond_the_end_of_the_data_of_its_profile_is_a_violated_precondition() {
        beyond_the_held_side(2, crate::SurfaceSide::UMax);
    }

    #[test]
    #[should_panic(expected = "beyond an end it is not continued at")]
    fn evaluating_a_loft_beyond_the_end_of_the_data_of_its_sections_is_a_violated_precondition() {
        beyond_the_held_side(3, crate::SurfaceSide::UMin);
    }

    #[test]
    #[should_panic(expected = "beyond an end it is not continued at")]
    fn evaluating_a_guided_loft_beyond_the_end_of_the_data_of_its_guide_is_a_violated_precondition() {
        beyond_the_held_side(4, crate::SurfaceSide::VMax);
    }
    /// The radius of the circle in the parameter plane of the test of [`Surface::fit_pcurve`] along a held end.
    const TOUCHING_RADIUS: f64 = 1.0;

    #[test]
    fn a_curve_fitted_along_the_held_end_of_an_extrusion_of_data_keeps_its_control_points_within_it() {
        // The extrusion of data over u in [0, 3]: a circle of radius 1 in its parameter plane that touches u = 3 from
        // within, from its bottom over that side to its top. Convex, its cubic has control points beyond the curve,
        // beyond u = 3 near the touch, where the profile is not evaluated; held at the end, they lie within it, and the
        // fit measures the curve it returns.
        let (_, extrusion, held) = held_on_data().swap_remove(0);
        let end = held.max.x;
        let exact = |angle: f64| {
            let (s, c) = sin_cos(angle);
            Ok(Vec2::new(
                end - TOUCHING_RADIUS + TOUCHING_RADIUS * c,
                TOUCHING_RADIUS * s,
            ))
        };
        let (fitted, _) = extrusion
            .fit_pcurve(vec![-FRAC_PI_2, FRAC_PI_2], None, exact)
            .expect("a smooth curve");
        let PCurve::Nurbs2(curve) = &fitted else {
            panic!("a fit, got {fitted:?}");
        };
        assert!(curve.points().iter().all(|p| p.x <= end), "{:?}", curve.points());
    }
    /// One surface of each type with a signed distance, in a frame that is not that of the world, one of them
    /// mirrored.
    fn implicit_surfaces() -> Vec<Surface> {
        let frame = Frame::new(Vec3::new(1.0, -2.0, 0.5), Vec3::new(1.0, 2.0, 2.0), Vec3::X).expect("not parallel");
        vec![
            Surface::Plane(Plane::new(frame)),
            Surface::Cylinder(Cylinder::new(frame, 2.0)).transformed(&crate::test_support::reflection()),
            Surface::Cone(Cone::new(frame, 1.5, 0.4)),
            Surface::Sphere(Sphere::new(frame, 3.0)),
            Surface::Torus(Torus::new(frame, 4.0, 1.0)),
        ]
    }

    #[test]
    fn the_signed_distance_in_an_arithmetic_is_that_of_the_numbers_with_its_derivatives_and_its_range() {
        use pm_numerics::{Jet, Range};
        // A curve through space, away from every axis and middle circle: p(t) = a + b t + c t² / 2.
        let (a, b, c) = (
            Vec3::new(4.0, 1.0, 2.5),
            Vec3::new(-0.3, 0.8, 0.2),
            Vec3::new(0.1, -0.4, 0.6),
        );
        let at = |t: f64| a + b * t + c * (t * t / 2.0);
        for surface in implicit_surfaces() {
            let implicit = surface.implicit().expect("a signed distance");
            // Over numbers, the distance itself.
            let p = at(0.3);
            let direct = implicit.signed_distance(p).0;
            assert!(
                (implicit.signed_distance_of([p.x, p.y, p.z]) - direct).abs() < 1e-13,
                "{surface}"
            );
            // Over jets, its derivatives along the curve, against differences of the distance.
            let jets = |t: f64| -> [Jet<f64, 3>; 3] {
                let (p, v) = (at(t), b + c * t);
                [
                    Jet::new([p.x, v.x, c.x]),
                    Jet::new([p.y, v.y, c.y]),
                    Jet::new([p.z, v.z, c.z]),
                ]
            };
            let d = |t: f64| implicit.signed_distance(at(t)).0;
            let jet = implicit.signed_distance_of(jets(0.3)).derivatives();
            let h = 1e-4;
            let first = (d(0.3 + h) - d(0.3 - h)) / (2.0 * h);
            let second = (d(0.3 + h) - 2.0 * d(0.3) + d(0.3 - h)) / (h * h);
            assert!((jet[0] - d(0.3)).abs() < 1e-13, "{surface}");
            assert!((jet[1] - first).abs() < 1e-7, "{surface}: {} against {first}", jet[1]);
            assert!((jet[2] - second).abs() < 1e-6, "{surface}: {} against {second}", jet[2]);
            // Over ranges, a range that holds the distance of every point of a box.
            let corner = at(0.3);
            let boxed = [corner.x, corner.y, corner.z].map(|x| Range::new(x - 0.05, x + 0.05));
            let range = implicit.signed_distance_of(boxed);
            for k in 0..27 {
                let offset = |digit: usize| [-0.05, 0.0, 0.05][k / 3_usize.pow(digit as u32) % 3];
                let q = corner + Vec3::new(offset(0), offset(1), offset(2));
                let value = implicit.signed_distance(q).0;
                assert!(
                    range.lo() <= value && value <= range.hi(),
                    "{surface}: {value} in {range:?}"
                );
            }
        }
    }
}
