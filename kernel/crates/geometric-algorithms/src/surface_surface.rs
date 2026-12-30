//! The intersection of two surfaces within a search region: points, branches and the regions where they lie on each
//! other, decided with a tolerance.
//!
//! Pairs with a closed form give lines, circles and ellipses (or, for the parabola and the hyperbola of a plane and a
//! cone, an intersection curve seeded at its vertex); every other pair is traced (see the intersection without a
//! closed form). The closed forms come in two families and some special cases, tried in this order:
//!
//! - **Common axis** (surfaces of revolution about the same axis: their profiles in a half plane through it), see
//!   [`crate::surface_axial`].
//! - **Parallel direction** (straight surfaces along the same direction: their sections across it), see
//!   [`crate::surface_straight`].
//! - **Common motion** (sweep surfaces moved by the same motion: their cross sections at a common place along the
//!   spine), see [`crate::surface_sweep`].
//! - **Special cases**: two planes; a plane oblique to a cylinder (an ellipse) or to a cone (a conic, or generators
//!   through its apex); a plane through the axis of a torus (two circles of its tube); two cones with a common apex
//!   (common generators); two cylinders of equal radius whose axes cross (two ellipses that cross where the cylinders
//!   touch), see [`crate::surface_special`].
//!
//! A pair that none of them gives, because none covers it or the one that covers it leaves it to the tracing, and
//! whose definitions show it to be one map over the parameter ranges of the region
//! ([`pm_geometry::Surface::equals_within_over`]: equal values of any kind, two NURBS surfaces of one map, two
//! continuations of one definition, two offsets of one base) is not traced either: it lies on each other where the
//! ranges overlap and touches along the rim or in the corner where they touch, as the closed forms decide it for the
//! analytic kinds, where the search would settle it only if a candidate of its subdivision showed it before the limit
//! of pairs.
//!
//! Every position is decided by the rules of the tolerance model: directions parallel or perpendicular if their angle
//! (or its difference to 90°) times the diagonal of the space of the region is at most the tolerance, points on each
//! other within the tolerance.
//!
//! The branches of the closed forms or of tracing are then assembled with the hints: a branch that runs along a known
//! branch is replaced by it over that piece; every branch is split at every point of `through` it passes within the
//! tolerance, and ends at a hint point near its end, at a point it shares with other branches (a junction of the
//! closed form), or else at a point `Boundary` where it leaves the search region. Pieces not longer than the
//! tolerance fall away. Every hint point is in the result: `Junction` where branches meet, `Touching` where none runs;
//! a point of the closed form or of tracing within the tolerance of a hint point is that point, not a second one.

use std::cmp::Ordering;
use std::sync::Arc;

use pm_geometry::{
    Curve, CurveEval, DomainLimit, Line, Line2, PCurve, PCurveEval, ParameterAxis, Plane, Surface, SurfaceEval,
    covers_period, periods_meeting, representative_from,
};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Box3, Comparison, Meeting, Range, Vec2, Vec3, classify, compare_exact,
    compare_parameters, equal_exact, first_order_reach, floored_tolerance, larger_exact, zone_side,
};

use crate::branch_through::{continued_through, with_nodes_at};
use crate::curve_distance::{is_longer_than, project, samples};
use crate::march::{Condition, GuidePoint, SurfacePair, TracedBranch, implicit_side};
use crate::surface_axial::{axial, common_axis, is_of_revolution, lying_about};
use crate::surface_distance;
use crate::surface_relation::{related, released};
use crate::surface_special::special;
use crate::surface_straight::{line_range, parallel};
use crate::surface_sweep::common_motion;
use crate::surface_traced::{traced, traced_through};
use crate::{
    BranchEnds, BranchGuess, BranchNear, CoincidentRegion, Contact, Hints, IntersectionBranch, IntersectionError,
    IntersectionPoint, Orientation, PointKind, SearchRegion, SurfaceIntersection, UncertainRegion,
};

/// What an intersection of two surfaces is asked for.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Scope {
    /// All the region holds ([`crate::GeometricAlgorithmsSurface::intersect`]).
    Region,
    /// What runs through the points of the hints ([`crate::GeometricAlgorithmsSurface::intersect_through`]).
    Through,
    /// What runs through this point of both surfaces ([`crate::GeometricAlgorithmsSurface::branch_near`]).
    From(GuidePoint),
}

impl Scope {
    /// The search of a pair without a closed form, with the roles of the surfaces as given.
    ///
    /// # Errors
    /// Those of [`traced`].
    fn search(
        self,
        a: &Surface,
        b: &Surface,
        region: &SearchRegion,
        hints: &Hints,
        tol: f64,
    ) -> Result<Geometry, IntersectionError> {
        match self {
            Scope::Region => traced(a, b, region, hints, tol),
            Scope::Through => traced_through(a, b, region, hints, tol, &[]),
            Scope::From(point) => traced_through(a, b, region, hints, tol, &[point]),
        }
    }

    /// The scope with the roles of a and b swapped.
    fn swapped(self) -> Scope {
        match self {
            Scope::Region | Scope::Through => self,
            Scope::From(p) => Scope::From(GuidePoint {
                position: p.position,
                uv_a: p.uv_b,
                uv_b: p.uv_a,
            }),
        }
    }
}

/// See [`crate::GeometricAlgorithmsSurface::intersect`]. Every unordered pair once, the earlier variant first.
pub(crate) fn intersect(
    a: &Surface,
    b: &Surface,
    region: &SearchRegion,
    hints: &Hints,
    tol: f64,
) -> Result<SurfaceIntersection, IntersectionError> {
    intersect_as(a, b, region, hints, tol, Scope::Region)
}

/// See [`crate::GeometricAlgorithmsSurface::intersect_through`].
pub(crate) fn intersect_through(
    a: &Surface,
    b: &Surface,
    region: &SearchRegion,
    hints: &Hints,
    tol: f64,
) -> Result<SurfaceIntersection, IntersectionError> {
    intersect_as(a, b, region, hints, tol, Scope::Through)
}

/// See [`crate::GeometricAlgorithmsSurface::branch_near`].
pub(crate) fn branch_near(
    a: &Surface,
    b: &Surface,
    region: &SearchRegion,
    guess: &BranchGuess,
    through: &[Vec3],
    tol: f64,
) -> Result<Option<BranchNear>, IntersectionError> {
    // Moved by whole periods into the ranges; a range without a bound in a direction holds the parameter as it is.
    let held = |surface: &Surface, uv: Vec2, range: Box2| {
        let middle = range.center();
        let along = |middle: f64, own: f64| if middle.is_finite() { middle } else { own };
        surface.unrolled(uv, Vec2::new(along(middle.x, uv.x), along(middle.y, uv.y)))
    };
    let start = GuidePoint {
        position: guess.point,
        uv_a: held(a, guess.uv_a, region.uv_a),
        uv_b: held(b, guess.uv_b, region.uv_b),
    };
    if !region.uv_a.contains(start.uv_a) || !region.uv_b.contains(start.uv_b) {
        return Ok(None);
    }
    let plane = Condition::Plane {
        point: guess.point,
        normal: guess.along,
    };
    let pair = SurfacePair::new(a.clone(), b.clone(), implicit_side(a, b));
    let Ok(point) = pair.correct_with_within(start, plane, [region.uv_a, region.uv_b]) else {
        return Ok(None);
    };
    let hints = Hints {
        through: through.to_vec(),
        // The surfaces are tangent at these points: a crossing whose zone holds one lies at it.
        touching: (0..through.len()).collect(),
        ..Hints::default()
    };
    let intersection = intersect_as(a, b, region, &hints, tol, Scope::From(point))?;
    // The branches through the point, a known point of the intersection: within the tolerance and that of the branch.
    let mut holding = intersection.branches.iter().filter_map(|branch| {
        let (t, distance) = project(&branch.curve, point.position, branch.t0, branch.t1);
        let on = classify(distance, tol + branch.tolerance()) == Comparison::Within;
        (on && branch.contact == Contact::Transversal).then_some((branch, t))
    });
    let (Some((found, at)), None) = (holding.next(), holding.next()) else {
        return Ok(None);
    };
    let Some(branch) = continued_through([a, b], &intersection, found.clone(), through.len(), tol)? else {
        return Ok(None);
    };
    Ok(Some(BranchNear {
        branch,
        points: intersection.points,
        at,
    }))
}

/// The intersection of a and b within `region` as `scope` asks for it, after the preconditions both share.
fn intersect_as(
    a: &Surface,
    b: &Surface,
    region: &SearchRegion,
    hints: &Hints,
    tol: f64,
    scope: Scope,
) -> Result<SurfaceIntersection, IntersectionError> {
    assert!(
        compare_exact(tol, 0.0, "a tolerance as given, checked as the precondition") == Ordering::Greater,
        "a tolerance is positive, got {tol}"
    );
    assert!(
        !region.uv_a.is_empty() && !region.uv_b.is_empty() && region.space.is_finite() && !region.space.is_empty(),
        "a search region has parameter ranges and a finite range in space, got {region:?}"
    );
    pm_trace::Trace::count(pm_trace::Counter::SurfaceIntersections, 1);
    pm_trace::Trace::span(
        pm_trace::Span::SurfaceIntersection(a.variant_name(), b.variant_name()),
        pm_trace::Module::GeometricAlgorithms,
        || intersect_within(a, b, region, hints, tol, scope),
    )
}

/// [`intersect_as`] after its preconditions, inside the span of the call. What the surfaces know of each other and
/// the closed forms give all the region holds at no cost of a search, whatever `scope` asks; only the search of a
/// traced pair is spared where it asks for what runs through the points of the hints.
fn intersect_within(
    a: &Surface,
    b: &Surface,
    region: &SearchRegion,
    hints: &Hints,
    tol: f64,
    scope: Scope,
) -> Result<SurfaceIntersection, IntersectionError> {
    // What the surfaces know of each other: all the region holds where a rule proves it, otherwise known branches for
    // the closed forms and the search.
    let related = related(a, b, region, hints, tol);
    if related.complete {
        pm_trace::Trace::step(pm_trace::Module::GeometricAlgorithms, "ssi.related", || {
            (
                format!(
                    "{a} x {b}: {} branches of their construction, all the region holds",
                    related.branches.len()
                ),
                Vec::new(),
            )
        });
        let geometry = Geometry {
            branches: related.branches,
            ..Geometry::default()
        };
        return Ok(assembled(a, b, region, hints, tol, geometry));
    }
    let extended;
    let hints_used = if related.branches.is_empty() {
        hints
    } else {
        extended = related.as_hints((a, b), hints, tol);
        &extended
    };
    let geometry = match closed_form(a, b, region, hints_used, tol) {
        Ok(geometry) => {
            pm_trace::Trace::step(pm_trace::Module::GeometricAlgorithms, "ssi.closed-form", || {
                (
                    format!(
                        "{a} x {b}: a closed form applies, {} branches, {} regions",
                        geometry.branches.len(),
                        geometry.regions.len()
                    ),
                    Vec::new(),
                )
            });
            geometry
        }
        Err(Unclosed::Traced) => {
            pm_trace::Trace::step(pm_trace::Module::GeometricAlgorithms, "ssi.no-closed-form", || {
                (
                    format!("{a} x {b}: no closed form applies to this position"),
                    Vec::new(),
                )
            });
            if related.blend_first() {
                // The search samples the strips about the known branches on its first surface and projects onto
                // the second: onto a blend, by the plane of the cross section through the point, far cheaper than onto
                // a support without a signed distance (see `Related::blend_first`).
                scope
                    .swapped()
                    .search(b, a, &region.swapped(), &hints_used.swapped(), tol)
                    .inspect_err(step_failed)?
                    .swapped()
            } else {
                scope.search(a, b, region, hints_used, tol).inspect_err(step_failed)?
            }
        }
        Err(Unclosed::Failed(e)) => {
            step_failed(&e);
            return Err(e);
        }
    };
    let result = assembled(a, b, region, hints_used, tol, geometry);
    Ok(if related.branches.is_empty() {
        result
    } else {
        released(result, hints.through.len())
    })
}

/// [`assemble`] with the step of the trace that shows its result.
fn assembled(
    a: &Surface,
    b: &Surface,
    region: &SearchRegion,
    hints: &Hints,
    tol: f64,
    geometry: Geometry,
) -> SurfaceIntersection {
    let result = assemble(a, b, region, hints, tol, geometry);
    pm_trace::Trace::step(pm_trace::Module::GeometricAlgorithms, "ssi.assemble", || {
        use pm_trace::{Tagged, TraceValue};
        let mut values: Vec<std::sync::Arc<dyn TraceValue>> = result
            .branches
            .iter()
            .map(|b| Tagged::value("result", crate::traced::TracedCurve::new(b.curve.clone(), b.t0, b.t1)))
            .collect();
        values.push(Tagged::value(
            "result.point",
            pm_numerics::TracedPoints::new(result.points.iter().map(|p| p.position).collect()),
        ));
        let kinds: Vec<String> = result.points.iter().map(|p| format!("{:?}", p.kind)).collect();
        (
            format!("{} branches, points [{}]", result.branches.len(), kinds.join(", ")),
            values,
        )
    });
    result
}

/// The step of a failed intersection, at the place it names.
fn step_failed(e: &IntersectionError) {
    pm_trace::Trace::step(pm_trace::Module::GeometricAlgorithms, "ssi.failed", || {
        (
            format!("{e:?}"),
            vec![pm_trace::Tagged::value(
                "failed.point",
                pm_numerics::TracedPoints::new(vec![e.near()]),
            )],
        )
    });
}

/// See [`crate::GeometricAlgorithmsSurface::lies_on`]: the closed form of two planes, or of a common axis, of which
/// only the regions count. Whether two planes are parallel and whether a pair has a common axis read only `space`;
/// `ranges` is asked once a common axis is found, for the profiles about it.
pub(crate) fn lies_on(
    a: &Surface,
    b: &Surface,
    space: Box3,
    ranges: impl FnOnce() -> [Box2; 2],
    tol: f64,
) -> Result<Option<Orientation>, IntersectionError> {
    assert!(
        compare_exact(tol, 0.0, "a tolerance as given, checked as the precondition") == Ordering::Greater,
        "a tolerance is positive, got {tol}"
    );
    if let (Surface::Plane(x), Surface::Plane(y)) = (a, b) {
        return Ok(match planes(x, y, &space, tol) {
            Planes::On(orientation) => Some(orientation),
            Planes::Apart | Planes::Crossing => None,
        });
    }
    if !has_closed_form_with(a, b) {
        return Ok(None);
    }
    let Some(axis) = common_axis(a, b, &space, tol) else {
        return Ok(None);
    };
    let [uv_a, uv_b] = ranges();
    match lying_about(a, b, &axis, &SearchRegion { uv_a, uv_b, space }, tol) {
        Ok(orientation) => Ok(orientation),
        Err(Unclosed::Traced) => Ok(None),
        Err(Unclosed::Failed(e)) => Err(e),
    }
}

/// See [`crate::GeometricAlgorithmsSurface::has_closed_form_with`]: both are planes or surfaces of revolution, the only
/// surfaces with a closed form of [`lies_on`].
pub(crate) fn has_closed_form_with(a: &Surface, b: &Surface) -> bool {
    is_of_revolution(a) && is_of_revolution(b)
}

/// Why a closed form gives no result.
#[derive(Debug)]
pub(crate) enum Unclosed {
    /// No closed form applies to the position of the surfaces: the pair is traced.
    Traced,
    /// The closed form failed.
    Failed(IntersectionError),
}

impl From<IntersectionError> for Unclosed {
    fn from(e: IntersectionError) -> Unclosed {
        Unclosed::Failed(e)
    }
}

/// A branch before the hints: the curve with both curves in the parameter planes over its range, `closed` if it runs
/// over a whole period without ends; at each end the reason of a surface whose range ends there or the undecided region
/// it runs into, and the largest deviation of the curves from each other.
#[derive(Clone, Debug)]
pub(crate) struct Raw {
    pub(crate) curve: Curve,
    pub(crate) pcurve_a: PCurve,
    pub(crate) pcurve_b: PCurve,
    pub(crate) t0: f64,
    pub(crate) t1: f64,
    pub(crate) closed: bool,
    pub(crate) contact: Contact,
    pub(crate) limits: [Option<DomainLimit>; 2],
    /// Per end: the index of the point of the geometry it ends in, where branches of a closed form meet (a junction);
    /// empty where the end becomes a point of its own.
    pub(crate) ends: [Option<usize>; 2],
    /// Per end: the index of the undecided region of the geometry it runs into (see [`Geometry::uncertain`]), where
    /// tracing gave up; empty elsewhere. An end with a point of `ends` ends there instead.
    pub(crate) uncertain: [Option<usize>; 2],
    pub(crate) deviation: f64,
    /// The branch as tracing found it, where it was traced: the search that traced it reads its guide and its zones
    /// of touch again (where two branches cross, a branch is traced again with its end fixed there). Empty for a
    /// closed form, and after the roles of the surfaces were swapped, since the tracing works in its own order and
    /// nothing after the search reads it. The data are `curve` and the curves in the parameter planes.
    pub(crate) traced: Option<Arc<TracedBranch>>,
}

impl Raw {
    /// The deviation of the part [t0, t1] of the branch: where the branch was traced and carries the deviation of its
    /// pieces, that of the pieces of the part ([`TracedBranch::deviation_over`], at least the linear resolution, as
    /// for the branch); otherwise that of the branch, which bounds every part of it. A branch split at a point so
    /// keeps on each side what that side deviates by, not the largest deviation of the whole.
    ///
    /// # Preconditions
    /// [t0, t1] lies in the range of an open branch.
    ///
    /// # Cost
    /// The pieces of the range and of the part, one pass each.
    pub(crate) fn deviation_of_part(&self, t0: f64, t1: f64) -> f64 {
        let Some(curve) = self.traced.as_ref().filter(|_| !self.closed) else {
            return self.deviation;
        };
        let whole = floored_tolerance(curve.deviation_over(self.t0, self.t1));
        let of_its_pieces = equal_exact(
            &whole,
            &self.deviation,
            "the stored deviation against that of the pieces it was taken from: equal where nothing else raised it",
        );
        if of_its_pieces {
            floored_tolerance(curve.deviation_over(t0, t1))
        } else {
            self.deviation
        }
    }

    /// A branch of a closed form: exact, so its deviation is 0, as measured, and its ends lie where the region ends.
    pub(crate) fn exact(
        curve: Curve,
        pcurve_a: PCurve,
        pcurve_b: PCurve,
        (t0, t1): (f64, f64),
        closed: bool,
        contact: Contact,
    ) -> Raw {
        Raw {
            curve,
            pcurve_a,
            pcurve_b,
            t0,
            t1,
            closed,
            contact,
            limits: [None, None],
            ends: [None, None],
            uncertain: [None, None],
            deviation: 0.0,
            traced: None,
        }
    }
}

/// The result of a closed form or of tracing: its branches, the regions where the surfaces lie on each other, the
/// isolated points where they touch and the ends of branches, and the regions in which nothing was decided (not yet
/// merged; a point [`PointKind::Uncertain`] names one of them by its index here).
#[derive(Clone, Debug, Default)]
pub(crate) struct Geometry {
    pub(crate) branches: Vec<Raw>,
    pub(crate) regions: Vec<CoincidentRegion>,
    pub(crate) points: Vec<IntersectionPoint>,
    pub(crate) uncertain: Vec<UncertainRegion>,
    /// The feet (on a, on b) of the points of the hints `through` over the ranges of the region, where the search
    /// that made this geometry projected them already; empty where it did not, and the feet are projected anew
    /// ([`assemble`]).
    pub(crate) feet: Vec<[Vec2; 2]>,
}

impl Geometry {
    /// The same with the roles of a and b swapped.
    pub(crate) fn swapped(self) -> Geometry {
        Geometry {
            branches: self
                .branches
                .into_iter()
                .map(|r| Raw {
                    pcurve_a: r.pcurve_b,
                    pcurve_b: r.pcurve_a,
                    traced: None,
                    ..r
                })
                .collect(),
            regions: self.regions,
            points: self
                .points
                .into_iter()
                .map(|p| IntersectionPoint {
                    uv_a: p.uv_b,
                    uv_b: p.uv_a,
                    ..p
                })
                .collect(),
            uncertain: self.uncertain.iter().map(UncertainRegion::swapped).collect(),
            feet: self.feet.into_iter().map(|[a, b]| [b, a]).collect(),
        }
    }
}

/// Two surfaces that are one map over the parameter ranges of the region within the tolerance
/// ([`pm_geometry::Surface::equals_within_over`]: equal values, two NURBS surfaces of one map, continuations of one
/// definition over ranges they do not continue it beyond, offsets of one base by distances within the tolerance): as
/// pieces of one map they share what their ranges share, since points at different parameters are different points of
/// a map that does not meet itself. Per direction the ranges overlap, touch within the parameter resolution or lie
/// apart, in a periodic direction at every multiple of the period by which one of them is moved ([`meetings_along`]),
/// and the pieces share:
/// - where they overlap in both directions: a region where they lie on each other with the normals the same way, the
///   whole result;
/// - where they touch in one direction and overlap in the other: the rim of both, a touch along the parameter line of
///   a at the place of the touch over what the ranges share along it (`Tangential`), off b by nothing where the
///   definitions are one map exactly (within the tolerance 0) and otherwise by at most the tolerance, its deviation;
/// - where they touch in both: the corner of both, a point `Touching`;
/// - where they lie apart in either direction: nothing on an injective map. On bounded pieces of a procedural
///   Surface whose boxes can meet, leave the search for intersections at distinct parameters to tracing.
///
/// Empty where the surfaces are no such pair, and where a rim runs along a direction in which a range covers a whole
/// period, contracts to a pole or runs over an unbounded range: those are traced. A range that covers a whole period
/// holds some of its points at two places or more, so what the ranges share along it has no one place on it.
///
/// The search tells such a pair only from a candidate at which the surfaces lie on each other across the region: every
/// piece of one surface lies on a piece of the other and no pair of them parts, so where no candidate ends the search
/// first, the subdivision ends at its limit of pairs with the region undecided. A pair that no closed form gives is
/// therefore asked this before it is traced ([`closed_form`]).
///
/// # Cost
/// That of the comparison of the definitions, twice where the ranges touch; per periodic direction the periods at which
/// the ranges meet; per rim the parameter line of a, per corner an evaluation of it. Two Surface boxes for
/// bounded procedural pieces with disjoint windows.
fn same_map(a: &Surface, b: &Surface, region: &SearchRegion, tol: f64) -> Option<Geometry> {
    let ranges = [region.uv_a, region.uv_b];
    if !a.equals_within_over(b, ranges, tol) {
        return None;
    }
    let (pu, pv) = a.periods();
    let along = |k: usize, period: Option<f64>| {
        let range = |r: Box2| Range::new(r.min.component(k), r.max.component(k));
        meetings_along(range(region.uv_a), range(region.uv_b), period)
    };
    let (u, v) = (along(0, pu), along(1, pv));
    // Distinct parameter windows on a folded Surface may cut across one another in space.
    if (u.is_empty() || v.is_empty())
        && !a.is_analytic()
        && !b.is_analytic()
        && region.uv_a.is_finite()
        && region.uv_b.is_finite()
        && a.bounding_box(region.uv_a)
            .expanded(tol)
            .intersects(&b.bounding_box(region.uv_b))
    {
        return None;
    }
    let overlaps = |meetings: &[Along]| meetings.iter().any(|m| matches!(m, Along::Overlap { .. }));
    if overlaps(&u) && overlaps(&v) {
        return Some(Geometry {
            regions: vec![CoincidentRegion {
                orientation: Orientation::Same,
            }],
            ..Geometry::default()
        });
    }
    let mut geometry = Geometry::default();
    if u.is_empty() || v.is_empty() {
        return Some(geometry);
    }
    let deviation = if a.equals_within_over(b, ranges, 0.0) { 0.0 } else { tol };
    for mu in &u {
        for mv in &v {
            match (*mu, *mv) {
                (Along::Touch { at: cu, shift: su }, Along::Touch { at: cv, shift: sv }) => {
                    let corner = Vec2::new(cu, cv);
                    geometry.points.push(IntersectionPoint {
                        position: a.eval(cu, cv),
                        uv_a: corner,
                        uv_b: corner - Vec2::new(su, sv),
                        kind: PointKind::Touching,
                        hint: None,
                    });
                }
                (
                    Along::Touch { at, shift: su },
                    Along::Overlap {
                        common: Some(common),
                        shift: sv,
                    },
                ) => geometry
                    .branches
                    .push(rim(a, ParameterAxis::V, at, common, Vec2::new(su, sv), deviation)?),
                (
                    Along::Overlap {
                        common: Some(common),
                        shift: su,
                    },
                    Along::Touch { at, shift: sv },
                ) => geometry
                    .branches
                    .push(rim(a, ParameterAxis::U, at, common, Vec2::new(su, sv), deviation)?),
                // A rim around a whole period, or two overlaps, which are a region and returned above.
                (Along::Touch { .. }, Along::Overlap { .. })
                | (Along::Overlap { .. }, Along::Touch { .. })
                | (Along::Overlap { .. }, Along::Overlap { .. }) => return None,
            }
        }
    }
    Some(geometry)
}

/// The rim along which two pieces of one map touch ([`same_map`]): the parameter line of `a` along `axis` at the value
/// `at` of the other parameter, over `common` of its own, where the places of b are those of a less `shift`; a
/// touch that lies off b by at most `deviation`. Empty where the line contracts to a pole, and where `common` is
/// unbounded: a branch has ends.
///
/// # Cost
/// The parameter line of `a`.
fn rim(a: &Surface, axis: ParameterAxis, at: f64, common: Range, shift: Vec2, deviation: f64) -> Option<Raw> {
    if !(common.lo().is_finite() && common.hi().is_finite()) {
        return None;
    }
    let curve = a.parameter_line(axis, at)?;
    let along = Vec2::ZERO.with_component(axis.index(), 1.0);
    let place = Vec2::ZERO.with_component(axis.other().index(), at);
    Some(Raw {
        deviation,
        ..Raw::exact(
            curve,
            PCurve::Line2(Line2::new(place, along)),
            PCurve::Line2(Line2::new(place - shift, along)),
            (common.lo(), common.hi()),
            false,
            Contact::Tangential,
        )
    })
}

/// How the range of b along one parameter, moved by a multiple of the period, meets the range of a
/// ([`meetings_along`]); the places of b moved by `shift` are those of a.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Along {
    /// Within the parameter resolution of each other ([`Range::meet`], `Touch`), at the place `at` of the parameter of
    /// a: the middle of what they share or of the gap between them, a range of no width within the resolution.
    Touch { at: f64, shift: f64 },
    /// Over more than the parameter resolution ([`Range::meet`], `Overlap`): over `common` of the range of a. Empty
    /// where either range covers a whole period and so holds all the other holds.
    Overlap { common: Option<Range>, shift: f64 },
}

/// The ways in which the range `b` of a parameter meets the range `a`, in a direction with `period` or none: without
/// a period as they lie ([`Range::meet`]); with one at every multiple of it by which `b` moved meets `a` within the
/// parameter resolution, and as one overlap where either covers a whole period. Empty where they lie apart. A meeting
/// within the resolution lies at most one period beyond the multiples at which the ranges meet exactly
/// ([`pm_geometry::periods_meeting`]): a range less than a period wide moved by one more lies a period less its width
/// farther off.
///
/// # Preconditions
/// The ranges are not empty and, with a period, finite; `period`, if given, is positive.
///
/// # Cost
/// O(1) per multiple of the period at which the ranges meet.
fn meetings_along(a: Range, b: Range, period: Option<f64>) -> Vec<Along> {
    let moved_by = |shift: f64| {
        let moved = Range::new(b.lo() + shift, b.hi() + shift);
        match a.meet(moved) {
            Meeting::Overlap(common) => Some(Along::Overlap {
                common: Some(common),
                shift,
            }),
            Meeting::Touch(touch) => Some(Along::Touch {
                at: touch.middle(),
                shift,
            }),
            Meeting::Apart => None,
        }
    };
    let Some(p) = period else {
        return moved_by(0.0).into_iter().collect();
    };
    if covers_period(a.lo(), a.hi(), p) || covers_period(b.lo(), b.hi(), p) {
        return vec![Along::Overlap {
            common: None,
            shift: 0.0,
        }];
    }
    let exact = periods_meeting(b, a, Some(p));
    (exact.start - 1..exact.end + 1)
        .filter_map(|k| moved_by(k as f64 * p))
        .collect()
}

/// The closed form of the pair, see the module: the families and the special cases in their order, none of which
/// covers a NURBS surface; a pair that none gives, because none covers it or the family that covers it traces it, is
/// one map ([`same_map`]) or traced.
fn closed_form(a: &Surface, b: &Surface, region: &SearchRegion, hints: &Hints, tol: f64) -> Result<Geometry, Unclosed> {
    match families(a, b, region, hints, tol) {
        Err(Unclosed::Traced) => same_map(a, b, region, tol).ok_or(Unclosed::Traced),
        given => given,
    }
}

/// The families and the special cases of the closed forms in their order (see the module): the geometry of the first
/// that covers the pair, its failure, or [`Unclosed::Traced`] where none covers it or the one that does traces it.
fn families(a: &Surface, b: &Surface, region: &SearchRegion, hints: &Hints, tol: f64) -> Result<Geometry, Unclosed> {
    if matches!(a, Surface::Nurbs(_) | Surface::Subd(_)) || matches!(b, Surface::Nurbs(_) | Surface::Subd(_)) {
        return Err(Unclosed::Traced);
    }
    if let (Surface::Plane(x), Surface::Plane(y)) = (a, b) {
        return Ok(plane_plane(x, y, region, tol));
    }
    if let Some(g) = axial(a, b, region, tol)? {
        return Ok(g);
    }
    if let Some(g) = common_motion(a, b, region, tol)? {
        return Ok(g);
    }
    if let Some(g) = parallel(a, b, region, tol)? {
        return Ok(g);
    }
    if let Some(g) = special(a, b, region, hints, tol)? {
        return Ok(g);
    }
    Err(Unclosed::Traced)
}

/// How the normals of a and b lie at the point x of both: the normals at its feet within the search region.
pub(crate) fn orientation(a: &Surface, b: &Surface, x: Vec3, region: &SearchRegion) -> Orientation {
    let (ua, _) = surface_distance::project(a, x, region.uv_a);
    let (ub, _) = surface_distance::project(b, x, region.uv_b);
    if compare_exact(
        a.normal(ua.x, ua.y).dot(b.normal(ub.x, ub.y)),
        0.0,
        "unit normals of surfaces that lie on each other: their dot product is near ±1, its sign far from the rounding",
    ) == Ordering::Greater
    {
        Orientation::Same
    } else {
        Orientation::Opposite
    }
}

/// How two planes lie by the rule for directions over the space of a search region: crossing, or parallel and then
/// on each other within the tolerance (with the orientation of their normals) or apart.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Planes {
    Crossing,
    On(Orientation),
    Apart,
}

/// How the planes `a` and `b` lie over `space`, see [`Planes`].
fn planes(a: &Plane, b: &Plane, space: &Box3, tol: f64) -> Planes {
    let (na, nb) = (a.frame().z(), b.frame().z());
    if !na.is_parallel_within(nb, space.diagonal(), tol) {
        return Planes::Crossing;
    }
    // The distance of the origin of b from a against the tolerance: within it the planes lie on each other.
    match classify((b.frame().origin() - a.frame().origin()).dot(na), tol) {
        Comparison::Less | Comparison::Greater => return Planes::Apart,
        Comparison::Within => {}
    }
    Planes::On(
        match compare_exact(
            na.dot(nb),
            0.0,
            "parallel unit normals: their dot product is near ±1, its sign far from the rounding",
        ) {
            Ordering::Greater => Orientation::Same,
            Ordering::Less | Ordering::Equal => Orientation::Opposite,
        },
    )
}

/// Two planes: a line along n_a × n_b through the point of both nearest to the middle of the search space, over the
/// range in which it lies in the region; parallel by the rule for directions, then a region if their distance is
/// within the tolerance, otherwise nothing ([`planes`]).
fn plane_plane(a: &Plane, b: &Plane, region: &SearchRegion, tol: f64) -> Geometry {
    match planes(a, b, &region.space, tol) {
        Planes::Crossing => {}
        Planes::On(orientation) => {
            return Geometry {
                regions: vec![CoincidentRegion { orientation }],
                ..Geometry::default()
            };
        }
        Planes::Apart => return Geometry::default(),
    }
    let (na, nb) = (a.frame().z(), b.frame().z());
    let c = na.cross(nb);
    let d = c.normalized().expect("the planes are not parallel");
    let (ha, hb) = (na.dot(a.frame().origin()), nb.dot(b.frame().origin()));
    let on_both = (nb.cross(c) * ha + c.cross(na) * hb) * (1.0 / c.dot(c));
    let x = on_both + d * (region.space.center() - on_both).dot(d);
    let line = Line::new(x, d);
    let (pa, pb) = (a.line_on_plane(&line), b.line_on_plane(&line));
    let Some((t0, t1)) = line_range(x, d, &pa, &pb, region) else {
        return Geometry::default();
    };
    Geometry {
        branches: vec![Raw::exact(
            Curve::Line(line),
            pa,
            pb,
            (t0, t1),
            false,
            Contact::Transversal,
        )],
        ..Geometry::default()
    }
}

/// The branches and points of the result from the closed form or from tracing and the hints, see the module.
fn assemble(
    a: &Surface,
    b: &Surface,
    region: &SearchRegion,
    hints: &Hints,
    tol: f64,
    mut geometry: Geometry,
) -> SurfaceIntersection {
    // The feet of the points of the hints: those the search found over the same ranges, otherwise projected here.
    let known = std::mem::take(&mut geometry.feet);
    let feet = |i: usize, position: Vec3| match known.get(i) {
        Some(&[uv_a, uv_b]) if known.len() == hints.through.len() => [uv_a, uv_b],
        _ => [
            surface_distance::project(a, position, region.uv_a).0,
            surface_distance::project(b, position, region.uv_b).0,
        ],
    };
    let mut points: Vec<IntersectionPoint> = hints
        .through
        .iter()
        .enumerate()
        .map(|(i, &position)| {
            let [uv_a, uv_b] = feet(i, position);
            IntersectionPoint {
                position,
                uv_a,
                uv_b,
                kind: PointKind::Touching,
                hint: Some(i),
            }
        })
        .collect();
    let mut branches: Vec<IntersectionBranch> = Vec::new();
    for known in &hints.known {
        if let BranchEnds::Open(start, end) = known.ends {
            points[start].kind = PointKind::Junction;
            points[end].kind = PointKind::Junction;
        }
        branches.push(known.clone());
    }
    // A point of the geometry within the tolerance of a point of the hints is that point: the hint is the exact
    // event, which the closed form or the search found once more (a junction of two ellipses through it, a touch
    // resolved from its ball).
    let hinted = points.len();
    let (uncertain, owner) = UncertainRegion::merged(&geometry.uncertain);
    pm_trace::Trace::count(pm_trace::Counter::UncertainRegions, uncertain.len() as u64);
    let index: Vec<usize> = geometry
        .points
        .into_iter()
        .map(|p| IntersectionPoint {
            kind: match p.kind {
                PointKind::Uncertain(i) => PointKind::Uncertain(owner[i]),
                kind @ (PointKind::Touching | PointKind::Junction | PointKind::Boundary(_)) => kind,
            },
            ..p
        })
        .map(|p| {
            match points[..hinted]
                .iter()
                .position(|h| h.position.coincides(p.position, tol))
            {
                Some(i) => i,
                None => {
                    points.push(p);
                    points.len() - 1
                }
            }
        })
        .collect();
    for raw in geometry.branches {
        let period = raw.curve.period().filter(|_| raw.closed);
        for (t0, t1, closed) in uncovered((a, b), &raw, &hints.known, period, tol) {
            // The reasons and the shared points at the ends hold only where the piece ends where the branch does.
            // `uncovered` keeps the ends of the branch exactly where nothing covers them.
            let (at_start, at_end) = (
                compare_exact(
                    t0,
                    raw.t0,
                    "the start of a piece, that of the branch exactly where it starts there",
                ) == Ordering::Equal,
                compare_exact(
                    t1,
                    raw.t1,
                    "the end of a piece, that of the branch exactly where it ends there",
                ) == Ordering::Equal,
            );
            let limits = [raw.limits[0].filter(|_| at_start), raw.limits[1].filter(|_| at_end)];
            let regions = [
                raw.uncertain[0].filter(|_| at_start).map(|r| owner[r]),
                raw.uncertain[1].filter(|_| at_end).map(|r| owner[r]),
            ];
            let ends = [
                raw.ends[0].filter(|_| at_start).map(|i| index[i]),
                raw.ends[1].filter(|_| at_end).map(|i| index[i]),
            ];
            let piece = Raw {
                t0,
                t1,
                closed,
                limits,
                ends,
                uncertain: regions,
                ..raw.clone()
            };
            let extent = region.space.diagonal();
            split(
                (a, b),
                &piece,
                &hints.through,
                &mut points,
                &mut branches,
                (tol, extent),
            );
        }
    }
    SurfaceIntersection {
        points,
        branches,
        regions: geometry.regions,
        uncertain,
    }
}

/// The pieces of a branch not covered by a known branch. A point lies on the other curve where its distance lies
/// within the zone of the crossing of the surfaces at both places the distance is measured between, where both branches
/// cross, and within the tolerance where either is a touch ([`crossing_reach`]). On a closed branch a
/// known branch covers the range between the feet of its ends on the branch if its ends and its middle lie on it, and
/// where both cross, the place where the surfaces cut across it ([`crossing_along`]), at which its zone is that of
/// the crossing; a closed known branch, which has no ends, then covers the whole of it. On an open branch it covers
/// the range the two share: from the foot of each of its ends that lies on the branch, or else from the end of the
/// branch that lies on it, if the middle of that range lies on it as well. A closed branch stays closed if nothing
/// covers it; otherwise its uncovered arcs are open.
///
/// On a closed branch the feet are parameters modulo the period, and a foot on the seam may come back at either end
/// of the range: a known branch covers the arc from one end through the foot of its middle to the other, which may
/// run across the seam.
pub(crate) fn uncovered(
    (a, b): (&Surface, &Surface),
    raw: &Raw,
    known: &[IntersectionBranch],
    period: Option<f64>,
    tol: f64,
) -> Vec<(f64, f64, bool)> {
    let mut covered: Vec<(f64, f64)> = Vec::new();
    for k in known {
        let zone = |on_k: f64, on_raw: f64| crossing_reach((a, b), (k, on_k), (raw, on_raw), tol + k.tolerance());
        let on_raw = |t: f64| project(&raw.curve, k.curve.eval(t), raw.t0, raw.t1);
        // Distances against the zone at the two places they are measured between: within it a point of the known
        // branch lies on the branch.
        let lies_on_raw = |t: f64| {
            let (foot, distance) = on_raw(t);
            zone_side(distance, zone(t, foot)) == Comparison::Within
        };
        let Some(p) = period else {
            if let Some(range) = shared_range(raw, k, zone) {
                covered.push(range);
            }
            continue;
        };
        // Its ends and its middle, and the place where the surfaces cut across it, at which the zone is that of the
        // crossing: where both branches pass a touch the zone has no bound, and the ends and the middle may all be such
        // places (a ring on which two mirror images of a surface meet where it crosses the mirror at a right angle).
        let places = [k.t0, (k.t0 + k.t1) / 2.0, k.t1];
        let crossing = match (k.contact, raw.contact) {
            (Contact::Transversal, Contact::Transversal) => {
                crossing_along((a, b), &k.curve, [&k.pcurve_a, &k.pcurve_b], k.t0, k.t1)
            }
            (Contact::Tangential, _) | (_, Contact::Tangential) => None,
        };
        if !places.into_iter().chain(crossing).all(lies_on_raw) {
            continue;
        }
        if let BranchEnds::Closed = k.ends {
            return Vec::new();
        }
        let feet = places.map(on_raw);
        // The feet of the start, the middle and the end of a known branch, an edge longer than the tolerance: they lie
        // far apart, and their order around the period is exact.
        let (s, m, e) = (feet[0].0, feet[1].0, feet[2].0);
        let (from, to) = match compare_exact(
            representative_from(m, s, p),
            representative_from(e, s, p),
            "the feet of the middle and the end of a known branch from its start, far apart around the period",
        ) {
            Ordering::Less | Ordering::Equal => (s, e),
            Ordering::Greater => (e, s),
        };
        let start = representative_from(from, raw.t0, p);
        let mut end = representative_from(to, start, p);
        if compare_exact(
            end,
            representative_from(m, start, p),
            "the feet of an end and the middle of a known branch, far apart around the period",
        ) == Ordering::Less
        {
            end += p;
        }
        covered.push((start, end));
    }
    if covered.is_empty() {
        return vec![(raw.t0, raw.t1, period.is_some())];
    }
    covered.sort_by(|x, y| {
        compare_exact(
            x.0,
            y.0,
            "starts of covered ranges, sorted exactly; a tie keeps their order",
        )
    });
    // Where a covered range starts after the reach so far, the gap is a piece. A gap of no length or a sliver is
    // handed on too: only pieces longer than the tolerance are kept, and that decides.
    let after = |x: f64, reach: f64| {
        compare_exact(
            x,
            reach,
            "a start or an end against the reach so far: a piece is kept only if longer than the tolerance, which \
             decides",
        ) == Ordering::Greater
    };
    let farther = |reach: f64, end: f64| {
        larger_exact(
            reach,
            end,
            "ends of covered ranges, the farthest of which is the reach; a tie changes nothing",
        )
    };
    let mut pieces = Vec::new();
    match period {
        Some(p) => {
            // The uncovered arcs run from the farthest end reached so far to the start of the next covered arc, the
            // last one across the seam to the start of the first.
            let first = covered[0].0;
            let mut reach = first;
            for &(start, end) in &covered {
                if after(start, reach) {
                    pieces.push((reach, start, false));
                }
                reach = farther(reach, end);
            }
            if after(first + p, reach) {
                pieces.push((reach, first + p, false));
            }
        }
        None => {
            let mut at = raw.t0;
            for &(s, e) in &covered {
                if after(s, at) {
                    pieces.push((at, s, false));
                }
                at = farther(at, e);
            }
            if after(raw.t1, at) {
                pieces.push((at, raw.t1, false));
            }
        }
    }
    pieces.retain(|&(t0, t1, _)| is_longer_than(&raw.curve, t0, t1, tol));
    pieces
}

/// See [`crate::GeometricAlgorithmsSurface::crossing_along`]: the middle of [t0, t1], then the samples of the curve
/// ([`samples`]), the first at which the normals of `a` and `b` are not parallel within the angular resolution.
pub(crate) fn crossing_along(
    (a, b): (&Surface, &Surface),
    curve: &Curve,
    [on_a, on_b]: [&PCurve; 2],
    t0: f64,
    t1: f64,
) -> Option<f64> {
    let crosses = |t: f64| {
        let (ua, ub) = (on_a.eval(t), on_b.eval(t));
        // The sine of the angle between the unit normals against the angular resolution: within it they are
        // parallel; a length is not negative.
        classify(
            a.normal(ua.x, ua.y).cross(b.normal(ub.x, ub.y)).length(),
            ANGULAR_RESOLUTION,
        ) == Comparison::Greater
    };
    std::iter::once((t0 + t1) / 2.0)
        .chain(samples(curve, t0, t1))
        .find(|&t| crosses(t))
}

/// How far apart the place `on_k` of the known branch `k` of the surfaces `a` and `b` and the place `on_raw` of the
/// branch `raw` may lie on one curve, with the tolerance `tol` of both: where both cross, the zone of the angle α of
/// the surfaces, tol / sin α ([`first_order_reach`]), within which the surfaces stay within the tolerance of each
/// other; where either is a touch, the tolerance. The known branch is an edge of one face lying on the other surface
/// within the tolerance, and where the surfaces cross at a small angle their traced line runs anywhere in that zone
/// (the slanted side of a prism crossing a wall at a small angle next to its apex edge). Within the zone the line of
/// the surfaces and the edge are one curve. The angle is that of the places asked about: it changes along `k`, and
/// where the surfaces touch at a place of it, as two images of a surface in a mirror do where it meets the mirror at a
/// right angle, the zone of that place is no zone of the others.
///
/// α is the larger of the angles at the two places. Where the surfaces touch at a point of `k` with their second order,
/// a second branch crosses `k` there, and the nearest place of `k` to many of its points is that touch: at the touch
/// the angle is zero and bounds nothing, while on the second branch it grows with the distance d as |Δκ| · d, so that
/// the zone holds the points up to d = √(tol / |Δκ|), the reach of the second order about the touch, and no farther
/// (the two ellipses of two cylinders of equal radius, of which one is an edge).
///
/// A touch is no traced line of a crossing: it lies on `k` within the tolerance or not at all, also about a place where
/// `k` touches, from which the touch along the crest of the gap leads off `k` (two lofts from one circle that touch on
/// it at two places). Where the surfaces touch at both places without either branch being a touch, they do not part
/// across the curve by their first order: the width is infinite, and the places of the curve where they cross decide.
///
/// # Cost
/// Four evaluations of curves in (u, v) and four normals where both branches cross.
fn crossing_reach(
    (a, b): (&Surface, &Surface),
    (k, on_k): (&IntersectionBranch, f64),
    (raw, on_raw): (&Raw, f64),
    tol: f64,
) -> f64 {
    match (k.contact, raw.contact) {
        (Contact::Tangential, _) | (_, Contact::Tangential) => tol,
        (Contact::Transversal, Contact::Transversal) => {
            let sine = |ua: Vec2, ub: Vec2| a.normal(ua.x, ua.y).cross(b.normal(ub.x, ub.y)).length();
            let larger = larger_exact(
                sine(k.pcurve_a.eval(on_k), k.pcurve_b.eval(on_k)),
                sine(raw.pcurve_a.eval(on_raw), raw.pcurve_b.eval(on_raw)),
                "the sines of the angles at two places, the larger of which bounds the zone; a tie changes nothing",
            );
            first_order_reach(larger, tol)
        }
    }
}

/// The range of the open branch `raw` that the known branch `k` lies on within the zone `zone` of a place of `k` and
/// the one of `raw` it is compared with (a function of the parameters of both): between the feet of the ends of `k`
/// that lie on `raw` and the ends of `raw` that lie on `k`, if there are two of them and the middle of the range lies
/// on `k`. A closed `k` lies on `raw` entirely or not at all. Empty if the two only meet, or not at all.
///
/// # Cost
/// Up to five projections, a zone per projection.
fn shared_range(raw: &Raw, k: &IntersectionBranch, zone: impl Fn(f64, f64) -> f64) -> Option<(f64, f64)> {
    // Whether the place `t` of `raw` lies on `k`: its distance against the zone between it and its foot.
    let on_known = |t: f64| {
        let (foot, distance) = project(&k.curve, raw.curve.eval(t), k.t0, k.t1);
        zone_side(distance, zone(foot, t)) == Comparison::Within
    };
    let mut ends: Vec<f64> = Vec::with_capacity(4);
    if !matches!(k.ends, BranchEnds::Closed) {
        for t in [k.t0, k.t1] {
            let (foot, distance) = project(&raw.curve, k.curve.eval(t), raw.t0, raw.t1);
            if zone_side(distance, zone(t, foot)) == Comparison::Within {
                ends.push(foot);
            }
        }
    }
    for t in [raw.t0, raw.t1] {
        if on_known(t) {
            ends.push(t);
        }
    }
    let (s, e) = Range::hull(ends.iter().copied())?.ends();
    // Ends within the parameter resolution of each other are one place: the two only meet there.
    let apart = ends.len() >= 2 && compare_parameters(s, e) == Comparison::Less;
    (apart && on_known((s + e) / 2.0)).then_some((s, e))
}

/// Splits a piece of a branch at the hint points on it and adds its branches: a hint point within the tolerance of
/// an end becomes that end, one inside splits it; an open end without a hint point ends at the point it shares with
/// other branches of a closed form, or else at a new point `Boundary`. A closed piece without hint points stays one
/// closed branch. Pieces not longer than the tolerance fall away, and leave no point behind. The data of a traced
/// branch of the surfaces `surfaces` (a, b) get a node of the branch at every hint point it is split at, but for one in
/// a zone of touch ([`with_nodes_at`] with the tolerance `tol` and the diagonal `extent` of the space of the search).
fn split(
    surfaces: (&Surface, &Surface),
    piece: &Raw,
    through: &[Vec3],
    points: &mut Vec<IntersectionPoint>,
    branches: &mut Vec<IntersectionBranch>,
    (tol, extent): (f64, f64),
) {
    let curve = &piece.curve;
    let period = curve.period().filter(|_| piece.closed);
    let near = |p: Vec3, t: f64| curve.eval(t).coincides(p, tol);
    let mut start_hint = None;
    let mut end_hint = None;
    let mut inner: Vec<(f64, usize)> = Vec::new();
    for (i, &p) in through.iter().enumerate() {
        let (t, distance) = project(curve, p, piece.t0, piece.t1);
        // A distance against the tolerance: within it the hint point lies on the piece.
        if classify(distance, tol) != Comparison::Within {
            continue;
        }
        if period.is_none() && near(p, piece.t0) {
            start_hint = start_hint.or(Some(i));
        } else if period.is_none() && near(p, piece.t1) {
            end_hint = end_hint.or(Some(i));
        } else {
            let t = period.map_or(t, |p| representative_from(t, piece.t0, p));
            inner.push((t, i));
        }
    }
    inner.sort_by(|x, y| {
        compare_exact(
            x.0,
            y.0,
            "parameters of hint points, sorted exactly so that the pieces follow the curve; a tie keeps their order",
        )
    });
    // A traced branch gets a node at every point of the hints it is split at: an end of two of its pieces.
    let at_hints: Vec<f64> = start_hint
        .map(|_| piece.t0)
        .into_iter()
        .chain(inner.iter().map(|&(t, _)| t))
        .chain(end_hint.map(|_| piece.t1))
        .collect();
    let exact = with_nodes_at([surfaces.0, surfaces.1], piece, &at_hints, (tol, extent));
    let piece = exact.as_ref().unwrap_or(piece);
    let curve = &piece.curve;
    // The stops with their points; an open end without a point gets one only if a piece ends there.
    let mut stops: Vec<(f64, Option<usize>)> = Vec::new();
    let hinted = |&(t, i): &(f64, usize)| (t, Some(i));
    match period {
        Some(p) => {
            if inner.is_empty() {
                branches.push(branch(piece, piece.t0, piece.t1, BranchEnds::Closed));
                return;
            }
            stops.extend(inner.iter().map(hinted));
            stops.push((inner[0].0 + p, Some(inner[0].1)));
        }
        None => {
            stops.push((piece.t0, start_hint.or(piece.ends[0])));
            stops.extend(inner.iter().map(hinted));
            stops.push((piece.t1, end_hint.or(piece.ends[1])));
        }
    }
    for w in stops.windows(2) {
        let ((t0, s), (t1, e)) = (w[0], w[1]);
        // Stops in order: one at the parameter of the one before gives no piece, and only one longer than the
        // tolerance is kept, which decides.
        let forward = compare_exact(
            t1,
            t0,
            "stops in order, of which only a piece longer than the tolerance is kept",
        ) == Ordering::Greater;
        if !forward || !is_longer_than(curve, t0, t1, tol) {
            continue;
        }
        let s = s.unwrap_or_else(|| boundary(piece, t0, points));
        let e = e.unwrap_or_else(|| boundary(piece, t1, points));
        for &i in &[s, e] {
            if points[i].hint.is_some() {
                points[i].kind = PointKind::Junction;
            }
        }
        branches.push(branch(piece, t0, t1, BranchEnds::Open(s, e)));
    }
}

/// A new point at t of the piece: `Uncertain` where the piece ends there in an undecided region, otherwise `Boundary`
/// with the reason of a surface where its range ends there; its index.
fn boundary(piece: &Raw, t: f64, points: &mut Vec<IntersectionPoint>) -> usize {
    // The ends of the piece are given exactly; a point inside has no reason of a surface and no region.
    let at =
        |end: f64| compare_exact(t, end, "a parameter given as an end of the piece is that end") == Ordering::Equal;
    let end = if at(piece.t0) {
        Some(0)
    } else if at(piece.t1) {
        Some(1)
    } else {
        None
    };
    let kind = match end.and_then(|e| piece.uncertain[e]) {
        Some(region) => PointKind::Uncertain(region),
        None => PointKind::Boundary(end.and_then(|e| piece.limits[e])),
    };
    points.push(IntersectionPoint {
        position: piece.curve.eval(t),
        uv_a: piece.pcurve_a.eval(t),
        uv_b: piece.pcurve_b.eval(t),
        kind,
        hint: None,
    });
    points.len() - 1
}

/// The branch of the piece over [t0, t1] with `ends`, with the deviation of that part of the piece
/// ([`Raw::deviation_of_part`]).
fn branch(piece: &Raw, t0: f64, t1: f64, ends: BranchEnds) -> IntersectionBranch {
    IntersectionBranch {
        curve: piece.curve.clone(),
        pcurve_a: piece.pcurve_a.clone(),
        pcurve_b: piece.pcurve_b.clone(),
        t0,
        t1,
        ends,
        contact: piece.contact,
        deviation: piece.deviation_of_part(t0, t1),
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, TAU};
    use std::sync::Arc;

    use pm_geometry::{Carrier, Cylinder, Ellipse, ExtrusionSurface, Frame, Line2, Sphere};
    use pm_numerics::Box3;
    use pm_numerics::FIT_ACCURACY;
    use pm_numerics::{LINEAR_RESOLUTION, atan2, same_parameter, sin_cos, sqrt};

    use super::*;
    use crate::surface_test_support::{frame, growing_blend, plane};
    use crate::{GeometricAlgorithmsBlendSurface, GeometricAlgorithmsCurve, GeometricAlgorithmsSurface};

    const TOL: f64 = LINEAR_RESOLUTION;

    /// Two cylinders about x and z through the origin with the radii `r` and `s`, and a region about the side x > 0.
    fn crossing_cylinders(r: f64, s: f64) -> (Surface, Surface, SearchRegion) {
        let at = |z: Vec3, x: Vec3| Frame::new(Vec3::ZERO, z, x).expect("not parallel");
        let a = Surface::Cylinder(Cylinder::new(at(Vec3::X, Vec3::Y), r));
        let b = Surface::Cylinder(Cylinder::new(at(Vec3::Z, Vec3::X), s));
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(0.0, -5.0), Vec2::new(TAU, 5.0)),
            uv_b: Box2::new(Vec2::new(-1.7, -3.0), Vec2::new(1.7, 3.0)),
            space: Box3::new(Vec3::new(-5.0, -3.0, -3.0), Vec3::new(5.0, 3.0, 3.0)),
        };
        (a, b, region)
    }

    /// The branch near a guess is a branch of the intersection found by the search, whole: for each, its ends are the
    /// same and its points lie on the other.
    #[test]
    fn the_branch_near_a_guess_is_the_one_the_search_finds_there() {
        let (a, b, region) = crossing_cylinders(1.0, 2.0);
        let found = a
            .intersect(&b, &region, &Hints::default(), TOL)
            .expect("a transversal cut");
        assert_eq!(found.branches.len(), 1, "the other one lies beyond the range of b");
        // Guesses beside the branch by up to a tenth of its size, all around it.
        for k in 0..12 {
            let u = TAU * f64::from(k) / 12.0 + 0.1;
            let (sine, cosine) = sin_cos(u);
            let on = Vec3::new(sqrt(4.0 - cosine * cosine), cosine, sine);
            let (na, nb) = (Vec3::new(0.0, on.y, on.z), Vec3::new(on.x, on.y, 0.0));
            let guess = BranchGuess {
                point: on + Vec3::new(0.1, -0.05, 0.08),
                along: na.cross(nb).normalized().expect("they cross"),
                uv_a: Vec2::new(u, on.x),
                uv_b: Vec2::new(atan2(on.y, on.x), on.z),
            };
            let near = a
                .branch_near(&b, &region, &guess, &[], TOL)
                .expect("a transversal cut")
                .expect("a branch near the guess");
            let (branch, general) = (&near.branch, &found.branches[0]);
            assert_eq!(branch.ends, BranchEnds::Closed);
            let distance_along = guess.along.dot(branch.curve.eval(near.at) - guess.point);
            assert!(distance_along.abs() < TOL, "in the plane of the guess");
            for i in 0..=40 {
                let t = branch.t0 + (branch.t1 - branch.t0) * f64::from(i) / 40.0;
                let (_, off) = project(&general.curve, branch.curve.eval(t), general.t0, general.t1);
                assert!(off < TOL, "{off} off the branch of the search at {t}");
            }
            // The roles swapped, the same branch.
            let region = region.swapped();
            let swapped = b
                .branch_near(&a, &region, &guess.swapped(), &[], TOL)
                .expect("a transversal cut")
                .expect("a branch near the guess");
            assert!(swapped.branch.curve.eval(swapped.at).dist(branch.curve.eval(near.at)) < TOL);
        }
    }

    /// On a pair with a closed form the branch near a guess is that of the closed form, cut to the region.
    #[test]
    fn the_branch_near_a_guess_of_two_planes_is_their_line() {
        let (a, b) = (plane(Vec3::ZERO, Vec3::Z), plane(Vec3::ZERO, Vec3::X));
        let half = Vec2::new(4.0, 4.0);
        let region = SearchRegion {
            uv_a: Box2::new(-half, half),
            uv_b: Box2::new(-half, half),
            space: Box3::new(Vec3::new(-4.0, -4.0, -4.0), Vec3::new(4.0, 4.0, 4.0)),
        };
        let on = Vec3::new(0.0, 1.0, 0.0);
        let uv = |s: &Surface| s.implicit().expect("a plane").uv_of(on, Vec2::ZERO);
        let guess = BranchGuess {
            point: on + Vec3::new(0.2, 0.0, -0.1),
            along: Vec3::Y,
            uv_a: uv(&a),
            uv_b: uv(&b),
        };
        let near = a
            .branch_near(&b, &region, &guess, &[], TOL)
            .expect("a line")
            .expect("a branch near the guess");
        assert!(matches!(near.branch.curve, Curve::Line(_)));
        assert!(near.branch.curve.eval(near.at).dist(on) < TOL);
    }

    /// There is no branch near a guess whose parameters lie beyond the ranges, whose point Newton does not find within
    /// them, where the surfaces only touch, or where two branches cross.
    #[test]
    fn without_one_branch_through_its_point_a_guess_gives_none() {
        let (a, b, region) = crossing_cylinders(1.0, 2.0);
        let none = |a: &Surface, b: &Surface, region: &SearchRegion, guess: BranchGuess| {
            assert_eq!(a.branch_near(b, region, &guess, &[], TOL), Ok(None), "{guess:?}");
        };
        let guess = BranchGuess {
            point: Vec3::new(2.0, 0.0, 1.0),
            along: Vec3::Y,
            uv_a: Vec2::new(FRAC_PI_2, 2.0),
            uv_b: Vec2::new(0.0, 1.0),
        };
        none(
            &a,
            &b,
            &region,
            BranchGuess {
                uv_b: Vec2::new(0.0, 9.0),
                ..guess
            },
        );
        // In the plane y = 1.5 the cylinder of radius 1 has no point.
        none(
            &a,
            &b,
            &region,
            BranchGuess {
                point: Vec3::new(2.0, 1.5, 1.0),
                ..guess
            },
        );
        // The plane z = 1 touches the cylinder of radius 1 along its highest line.
        let lid = plane(Vec3::new(0.0, 0.0, 1.0), Vec3::Z);
        let on = Vec3::new(0.5, 0.0, 1.0);
        let touch = BranchGuess {
            point: on,
            along: Vec3::X,
            uv_a: Vec2::new(FRAC_PI_2, 0.5),
            uv_b: lid.implicit().expect("a plane").uv_of(on, Vec2::ZERO),
        };
        let flat = SearchRegion {
            uv_b: Box2::new(Vec2::new(-5.0, -5.0), Vec2::new(5.0, 5.0)),
            ..region
        };
        none(&a, &lid, &flat, touch);
        // Two equal cylinders cross in two ellipses through (0, 1, 0).
        let (a, b, _) = crossing_cylinders(1.0, 1.0);
        let around = SearchRegion {
            uv_a: Box2::new(Vec2::new(-1.0, -2.0), Vec2::new(1.0, 2.0)),
            uv_b: Box2::new(Vec2::new(0.5, -2.0), Vec2::new(2.6, 2.0)),
            space: Box3::new(Vec3::new(-2.0, -2.0, -2.0), Vec3::new(2.0, 2.0, 2.0)),
        };
        let crossing = BranchGuess {
            point: Vec3::new(0.0, 1.0, 0.0),
            along: Vec3::new(1.0, 0.0, 1.0).normalized().expect("not zero"),
            uv_a: Vec2::ZERO,
            uv_b: Vec2::new(FRAC_PI_2, 0.0),
        };
        none(&a, &b, &around, crossing);
    }

    /// Asserts that `x` is the touch of the pieces of one map `a` and `b` along a rim alone: one branch, `Tangential`,
    /// that runs from `from` to `to` on a and on b at those less `shift`, whose curve lies on a at its curve on a and
    /// within `deviation`, its deviation, of b at its curve on b.
    fn touch_along(
        (a, b): (&Surface, &Surface),
        x: &SurfaceIntersection,
        (from, to): (Vec2, Vec2),
        shift: Vec2,
        deviation: f64,
    ) {
        let [branch] = &x.branches[..] else {
            panic!("one touch along the rim: {x:?}");
        };
        assert!(x.regions.is_empty() && x.uncertain.is_empty(), "{x:?}");
        assert_eq!(branch.contact, Contact::Tangential);
        let ends = |p: &PCurve| [p.eval(branch.t0), p.eval(branch.t1)];
        let near = |p: Vec2, q: Vec2| (p - q).length() <= 1e-12;
        let [a0, a1] = ends(&branch.pcurve_a);
        let [b0, b1] = ends(&branch.pcurve_b);
        assert!(
            near(a0, from) && near(a1, to) || near(a0, to) && near(a1, from),
            "{a0:?} to {a1:?} on a"
        );
        assert!(near(a0 - shift, b0) && near(a1 - shift, b1), "{b0:?} to {b1:?} on b");
        let middle = 0.5 * (branch.t0 + branch.t1);
        let (on_a, on_b) = (branch.pcurve_a.eval(middle), branch.pcurve_b.eval(middle));
        let point = branch.curve.eval(middle);
        assert!(point.coincides(a.eval(on_a.x, on_a.y), TOL));
        assert_eq!(branch.deviation, deviation);
        assert!(point.coincides(b.eval(on_b.x, on_b.y), floored_tolerance(deviation)));
    }

    #[test]
    fn disjoint_windows_of_a_folded_surface_can_cross_at_different_parameters() {
        // The cubic section crosses itself at u = ±1. The sheets meet along (1, v, 0).
        let (patch, _) = pm_geometry::NurbsSurface::fit(vec![-2.0, 0.0, 2.0], vec![-1.0, 1.0], [false; 2], |u, v| {
            Ok(Vec3::new(u * u, v, u * (u * u - 1.0)))
        })
        .expect("regular cubic sheet");
        let s = Surface::Nurbs(Arc::new(patch));
        let strip = |u: f64| Box2::new(Vec2::new(u - 0.5, -1.0), Vec2::new(u + 0.5, 1.0));
        let region = SearchRegion {
            uv_a: strip(-1.0),
            uv_b: strip(1.0),
            space: s.bounding_box(strip(-1.0)).union(&s.bounding_box(strip(1.0))),
        };
        // A Curve carried by the first sheet pierces the second one at that line.
        let edge = Curve::Surface(Arc::new(pm_geometry::SurfaceCurve::new(
            s.clone(),
            PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X)),
        )));
        let hits = edge
            .intersect_surface(&s, region.uv_a.min.x, region.uv_a.max.x, region.uv_b, TOL)
            .expect("one crossing of the other sheet");
        assert!(hits.sections.is_empty());
        let [hit] = &hits.points[..] else {
            panic!("one piercing: {hits:?}")
        };
        assert_eq!(hit.contact, Contact::Transversal);
        assert!(hit.position.coincides(Vec3::X, TOL));
        assert!((hit.t + 1.0).abs() <= TOL && (hit.uv - Vec2::X).length() <= TOL);
        let x = s
            .intersect(&s, &region, &Hints::default(), TOL)
            .expect("one regular crossing");
        assert!(x.regions.is_empty() && x.uncertain.is_empty());
        let [branch] = &x.branches[..] else {
            panic!("one branch along the common line: {x:?}")
        };
        assert_eq!(branch.contact, Contact::Transversal);
        for t in [branch.t0, (branch.t0 + branch.t1) / 2.0, branch.t1] {
            let a = branch.pcurve_a.eval(t);
            let b = branch.pcurve_b.eval(t);
            assert!((a.x + 1.0).abs() <= TOL && (b.x - 1.0).abs() <= TOL);
            assert!((a.y - b.y).abs() <= TOL);
            assert!(branch.curve.eval(t).coincides(Vec3::new(1.0, a.y, 0.0), TOL));
        }
    }

    /// Two NURBS surfaces that are one map on different knots lie on each other where their ranges overlap in a
    /// rectangle, have nothing in common where the ranges are apart, touch along the rim where they touch in one
    /// direction and in the corner where they touch in both, and are left to the tracing where the maps differ by more
    /// than the tolerance.
    #[test]
    fn nurbs_surfaces_that_are_one_map_lie_on_each_other_where_their_ranges_overlap() {
        let cubic = |x: f64, y: f64| 0.004 * (x * x * x - 3.0 * x * y * y) + 0.008 * y * y;
        let graph = |lift: f64, breaks: Vec<f64>| {
            let (s, _) = pm_geometry::NurbsSurface::fit(breaks.clone(), breaks, [false; 2], |x, y| {
                Ok(Vec3::new(x, y, cubic(x, y) + lift))
            })
            .expect("a smooth graph");
            Surface::Nurbs(Arc::new(s))
        };
        let coarse = graph(0.0, vec![-5.0, 0.0, 5.0]);
        let fine = graph(0.5 * TOL, vec![-5.0, -2.5, 0.0, 2.5, 5.0]);
        let over = |u: (f64, f64)| Box2::new(Vec2::new(u.0, -5.0), Vec2::new(u.1, 5.0));
        let space = Box3::new(Vec3::new(-10.0, -10.0, -10.0), Vec3::new(10.0, 10.0, 10.0));
        let within = |uv_a: Box2, uv_b: Box2| SearchRegion { uv_a, uv_b, space };
        // Overlapping from x = 0 to 1: a region with the normals the same way, and nothing else.
        let region = within(over((-5.0, 1.0)), over((0.0, 5.0)));
        let g = same_map(&coarse, &fine, &region, TOL).expect("one map");
        assert_eq!(
            g.regions,
            vec![CoincidentRegion {
                orientation: Orientation::Same
            }]
        );
        assert!(g.branches.is_empty() && g.points.is_empty() && g.uncertain.is_empty());
        let x = coarse
            .intersect(&fine, &region, &Hints::default(), TOL)
            .expect("the closed form of one map");
        assert_eq!(x.regions.len(), 1);
        assert!(x.branches.is_empty() && x.points.is_empty() && x.uncertain.is_empty());
        // Apart in the parameters: nothing.
        let g = same_map(&coarse, &fine, &within(over((-5.0, -1.0)), over((1.0, 5.0))), TOL).expect("one map");
        assert!(g.regions.is_empty() && g.branches.is_empty() && g.points.is_empty() && g.uncertain.is_empty());
        // Touching along the line x = 0: the rim, without a search.
        let touching = within(over((-5.0, 0.0)), over((0.0, 5.0)));
        let x = coarse
            .intersect(&fine, &touching, &Hints::default(), TOL)
            .expect("the closed form of one map");
        let rim = (Vec2::new(0.0, -5.0), Vec2::new(0.0, 5.0));
        touch_along((&coarse, &fine), &x, rim, Vec2::ZERO, TOL);
        // Touching in the corner (0, 0): a point.
        let quarter = |lo: f64, hi: f64| Box2::new(Vec2::new(lo, lo), Vec2::new(hi, hi));
        let x = coarse
            .intersect(
                &fine,
                &within(quarter(-5.0, 0.0), quarter(0.0, 5.0)),
                &Hints::default(),
                TOL,
            )
            .expect("the closed form of one map");
        assert!(
            x.branches.is_empty() && x.regions.is_empty() && x.uncertain.is_empty(),
            "{x:?}"
        );
        let [corner] = &x.points[..] else {
            panic!("the corner: {x:?}");
        };
        assert_eq!(corner.kind, PointKind::Touching);
        assert_eq!((corner.uv_a, corner.uv_b), (Vec2::ZERO, Vec2::ZERO));
        assert!(corner.position.coincides(coarse.eval(0.0, 0.0), TOL));
        // A map farther off than the tolerance is not one map.
        let lifted = graph(1.5 * TOL, vec![-5.0, -2.5, 0.0, 2.5, 5.0]);
        assert!(same_map(&coarse, &lifted, &region, TOL).is_none());
        // Another kind of surface is no such pair.
        assert!(same_map(&coarse, &plane(Vec3::ZERO, Vec3::Z), &region, TOL).is_none());
    }

    /// Two offsets of one patch by distances within the tolerance are one map, which no closed form covers: they lie
    /// on each other where their ranges overlap in a rectangle, have nothing in common where the ranges are apart,
    /// touch along the rim where the ranges touch, also where one range is a sliver inside the other, off b by the
    /// tolerance where the distances differ and by nothing where they are the same, and are left to the tracing where
    /// the distances differ by more than the tolerance.
    #[test]
    fn offsets_of_one_map_lie_on_each_other_where_their_ranges_overlap() {
        let (patch, _) =
            pm_geometry::NurbsSurface::fit(vec![-5.0, 0.0, 5.0], vec![-5.0, 0.0, 5.0], [false; 2], |x, y| {
                Ok(Vec3::new(x, y, 0.004 * (x * x * x - 3.0 * x * y * y) + 0.008 * y * y))
            })
            .expect("a smooth graph");
        let patch = Surface::Nurbs(Arc::new(patch));
        let offset = |distance: f64| {
            Surface::Offset(Arc::new(
                pm_geometry::OffsetSurface::on(patch.clone(), distance).expect("a patch carries an offset"),
            ))
        };
        let (a, b) = (offset(1.2), offset(1.2 + 0.5 * TOL));
        let over = |u: (f64, f64)| Box2::new(Vec2::new(u.0, -5.0), Vec2::new(u.1, 5.0));
        let space = Box3::new(Vec3::new(-10.0, -10.0, -10.0), Vec3::new(10.0, 10.0, 10.0));
        let within = |uv_a: Box2, uv_b: Box2| SearchRegion { uv_a, uv_b, space };
        let intersect = |region: &SearchRegion| {
            a.intersect(&b, region, &Hints::default(), TOL)
                .expect("the closed form of one map")
        };
        let region = within(over((-5.0, 1.0)), over((0.0, 5.0)));
        let x = intersect(&region);
        assert_eq!(
            x.regions,
            vec![CoincidentRegion {
                orientation: Orientation::Same
            }]
        );
        assert!(x.branches.is_empty() && x.points.is_empty() && x.uncertain.is_empty());
        let x = intersect(&within(over((-5.0, -1.0)), over((1.0, 5.0))));
        assert!(x.regions.is_empty() && x.branches.is_empty() && x.points.is_empty() && x.uncertain.is_empty());
        // Touching within the parameter resolution, apart or overlapping: along the rim.
        let rim = |u: f64| (Vec2::new(u, -5.0), Vec2::new(u, 5.0));
        for gap in [0.0, 1e-13, -1e-13] {
            let x = intersect(&within(over((-5.0, 0.0)), over((gap, 5.0))));
            touch_along((&a, &b), &x, rim(0.0), Vec2::ZERO, TOL);
        }
        // A sliver inside the other range, of either: the rim at the sliver.
        let (whole, sliver) = (over((-5.0, 5.0)), over((1.0, 1.0 + 1e-13)));
        touch_along((&a, &b), &intersect(&within(whole, sliver)), rim(1.0), Vec2::ZERO, TOL);
        touch_along((&a, &b), &intersect(&within(sliver, whole)), rim(1.0), Vec2::ZERO, TOL);
        // Offsets by the same distance are one map exactly, and those farther apart within the tolerance are one map
        // within it.
        let touching = within(over((-5.0, 0.0)), over((0.0, 5.0)));
        for (other, deviation) in [(offset(1.2), 0.0), (offset(1.2 + 0.9 * TOL), TOL)] {
            let x = a
                .intersect(&other, &touching, &Hints::default(), TOL)
                .expect("the closed form of one map");
            touch_along((&a, &other), &x, rim(0.0), Vec2::ZERO, deviation);
        }
        assert!(same_map(&a, &offset(1.2 + 2.0 * TOL), &region, TOL).is_none());
    }

    /// In a periodic direction two ranges of one map overlap or touch where one of them, moved by whole periods,
    /// overlaps or touches the other, within the parameter resolution as without a period and where one is a sliver
    /// inside the other, and overlap where one covers a whole period.
    #[test]
    fn ranges_of_one_map_overlap_across_a_period() {
        let circle = Curve::Circle(pm_geometry::Circle::new(frame(Vec3::ZERO, Vec3::Z), 2.0));
        let tube = || Surface::Extrusion(Arc::new(ExtrusionSurface::new(circle.clone(), Vec3::Z)));
        let (a, b) = (tube(), tube());
        let over = |u: (f64, f64)| Box2::new(Vec2::new(u.0, 0.0), Vec2::new(u.1, 1.0));
        let space = Box3::new(Vec3::new(-3.0, -3.0, -1.0), Vec3::new(3.0, 3.0, 2.0));
        let between = |uv_a: Box2, uv_b: Box2| SearchRegion { uv_a, uv_b, space };
        let within = |uv_b: Box2| between(over((0.5, 1.5)), uv_b);
        let lying = |uv_b: Box2| same_map(&a, &b, &within(uv_b), TOL).map(|g| g.regions.len());
        assert_eq!(lying(over((TAU + 1.0, TAU + 2.0))), Some(1));
        assert_eq!(lying(over((1.0 - TAU, 2.0 - TAU))), Some(1));
        assert_eq!(lying(over((-1.0, TAU))), Some(1));
        assert_eq!(lying(over((3.0, 4.0))), Some(0));
        let rim = |u: f64| (Vec2::new(u, 0.0), Vec2::new(u, 1.0));
        let shift = |k: f64| Vec2::new(k * TAU, 0.0);
        let touch_between = |uv_a: Box2, uv_b: Box2| {
            let region = between(uv_a, uv_b);
            same_map(&a, &b, &region, TOL)
                .map(|g| assemble(&a, &b, &region, &Hints::default(), TOL, g))
                .expect("one map")
        };
        let touch = |uv_b: Box2| touch_between(over((0.5, 1.5)), uv_b);
        let pair = (&a, &b);
        // Touching a period on, and apart or overlapping within the parameter resolution with and across a period.
        touch_along(pair, &touch(over((TAU + 1.5, TAU + 2.5))), rim(1.5), shift(-1.0), 0.0);
        touch_along(pair, &touch(over((1.5 + 1e-13, 2.5))), rim(1.5), shift(0.0), 0.0);
        touch_along(
            pair,
            &touch(over((TAU - 0.5, TAU + 0.5 - 1e-13))),
            rim(0.5),
            shift(-1.0),
            0.0,
        );
        touch_along(
            pair,
            &touch(over((-TAU - 0.5, -TAU + 0.5 + 1e-13))),
            rim(0.5),
            shift(1.0),
            0.0,
        );
        // A sliver a period on inside the other range, of either: the rim at the sliver.
        let sliver = |u: f64| over((u, u + 1e-13));
        touch_along(pair, &touch(sliver(TAU + 1.0)), rim(1.0), shift(-1.0), 0.0);
        let x = touch_between(sliver(1.0), over((0.5 - TAU, 1.5 - TAU)));
        touch_along(pair, &x, rim(1.0), shift(1.0), 0.0);
        // Touching at both ends, one at each of two multiples of the period.
        let both = touch(over((1.5, TAU + 0.5)));
        assert!(both.regions.is_empty() && both.uncertain.is_empty(), "{both:?}");
        assert!(both.points.iter().all(|p| p.kind != PointKind::Touching), "{both:?}");
        let mut at: Vec<f64> = both.branches.iter().map(|x| x.pcurve_a.eval(x.t0).x).collect();
        at.sort_by(f64::total_cmp);
        assert_eq!(at.len(), 2, "{at:?}");
        assert!(same_parameter(at[0], 0.5) && same_parameter(at[1], 1.5), "{at:?}");
    }

    /// Two pieces of one map that touch in one direction and overlap over an unbounded range in the other have no rim
    /// with ends: they are left to the tracing, as against the same pieces over a bounded range, which touch along
    /// their rim, and over unbounded ranges that overlap in both directions, which lie on each other.
    #[test]
    fn a_rim_over_an_unbounded_range_is_left_to_the_tracing() {
        let circle = Curve::Circle(pm_geometry::Circle::new(frame(Vec3::ZERO, Vec3::Z), 2.0));
        let tube = || Surface::Extrusion(Arc::new(ExtrusionSurface::new(circle.clone(), Vec3::Z)));
        let (a, b) = (tube(), tube());
        let over = |u: (f64, f64), v: (f64, f64)| Box2::new(Vec2::new(u.0, v.0), Vec2::new(u.1, v.1));
        let space = Box3::new(Vec3::new(-3.0, -3.0, -1.0), Vec3::new(3.0, 3.0, 2.0));
        let between = |uv_a: Box2, uv_b: Box2| SearchRegion { uv_a, uv_b, space };
        let unbounded = (f64::NEG_INFINITY, f64::INFINITY);
        let touching = between(over((0.5, 1.5), unbounded), over((1.5, 2.5), unbounded));
        assert!(same_map(&a, &b, &touching, TOL).is_none());
        let bounded = between(over((0.5, 1.5), (0.0, 1.0)), over((1.5, 2.5), (0.0, 1.0)));
        let rim = same_map(&a, &b, &bounded, TOL).expect("one map");
        assert_eq!((rim.branches.len(), rim.regions.len()), (1, 0));
        let overlapping = between(over((0.5, 1.5), unbounded), over((1.0, 2.0), unbounded));
        let lying = same_map(&a, &b, &overlapping, TOL).expect("one map");
        assert_eq!((lying.branches.len(), lying.regions.len()), (0, 1));
    }

    /// Two equal extrusions of a profile that does not lie across the direction, which the closed form of the
    /// extrusions leaves to the tracing: one map, so they lie on each other where their ranges overlap, without a
    /// search.
    #[test]
    fn surfaces_whose_family_traces_them_are_asked_whether_they_are_one_map() {
        let knots = pm_geometry::KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid knots");
        let points = vec![Vec3::ZERO, Vec3::new(0.5, 1.0, 0.0), Vec3::new(1.0, 0.0, 0.0)];
        let parabola = Curve::Nurbs(Arc::new(
            pm_geometry::NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular"),
        ));
        let along = Vec3::new(0.0, 0.6, 0.8);
        let wall = || Surface::Extrusion(Arc::new(ExtrusionSurface::new(parabola.clone(), along)));
        let (a, b) = (wall(), wall());
        let over = |u: (f64, f64)| Box2::new(Vec2::new(u.0, 0.0), Vec2::new(u.1, 1.0));
        let region = SearchRegion {
            uv_a: over((0.0, 0.7)),
            uv_b: over((0.3, 1.0)),
            space: Box3::new(Vec3::new(-1.0, -1.0, -1.0), Vec3::new(2.0, 2.0, 2.0)),
        };
        assert!(
            matches!(families(&a, &b, &region, &Hints::default(), TOL), Err(Unclosed::Traced)),
            "the family of extrusions traces the pair"
        );
        let x = a
            .intersect(&b, &region, &Hints::default(), TOL)
            .expect("the closed form of one map");
        assert_eq!(
            x.regions,
            vec![CoincidentRegion {
                orientation: Orientation::Same
            }]
        );
        assert!(x.branches.is_empty() && x.points.is_empty() && x.uncertain.is_empty());
    }

    fn cylinder(origin: Vec3, radius: f64) -> Surface {
        Surface::Cylinder(Cylinder::new(frame(origin, Vec3::Z), radius))
    }

    /// A region of ±`r` in space around the origin with parameter ranges of ±`r`, for planes.
    fn region(r: f64) -> SearchRegion {
        SearchRegion {
            uv_a: Box2::new(Vec2::new(-r, -r), Vec2::new(r, r)),
            uv_b: Box2::new(Vec2::new(-r, -r), Vec2::new(r, r)),
            space: Box3::new(Vec3::new(-r, -r, -r), Vec3::new(r, r, r)),
        }
    }

    /// The region with the parameter range of a periodic surface: one period in u.
    fn around(mut region: SearchRegion, a: bool, b: bool) -> SearchRegion {
        let r = region.space.max.x;
        let turn = Box2::new(Vec2::new(0.0, -r), Vec2::new(TAU, r));
        if a {
            region.uv_a = turn;
        }
        if b {
            region.uv_b = turn;
        }
        region
    }

    #[test]
    fn a_piece_too_short_leaves_no_point_behind() {
        let (a, b) = (plane(Vec3::ZERO, Vec3::Z), plane(Vec3::ZERO, Vec3::Y));
        let x = intersect(&a, &b, &region(1.0), &Hints::default());
        let [branch] = &x.branches[..] else {
            panic!("the line of two planes: {x:?}");
        };
        let short = Raw::exact(
            branch.curve.clone(),
            branch.pcurve_a.clone(),
            branch.pcurve_b.clone(),
            (0.0, 0.5 * TOL),
            false,
            Contact::Transversal,
        );
        let (mut points, mut branches) = (Vec::new(), Vec::new());
        let extent = region(1.0).space.diagonal();
        split((&a, &b), &short, &[], &mut points, &mut branches, (TOL, extent));
        assert!(branches.is_empty() && points.is_empty(), "{branches:?}, {points:?}");
    }

    #[test]
    fn a_branch_of_a_closed_form_lies_on_both_surfaces_with_a_deviation_of_zero_as_measured() {
        let (a, b) = (plane(Vec3::ZERO, Vec3::Z), plane(Vec3::ZERO, Vec3::Y));
        let x = intersect(&a, &b, &region(1.0), &Hints::default());
        assert_eq!(x.branches[0].deviation, 0.0);
        assert_eq!(x.branches[0].tolerance(), LINEAR_RESOLUTION);
    }

    fn intersect(a: &Surface, b: &Surface, region: &SearchRegion, hints: &Hints) -> SurfaceIntersection {
        a.intersect(b, region, hints, TOL).expect("a closed form")
    }

    /// Every branch: its curves in the parameter planes describe its curve on both surfaces; its ends are its points.
    fn consistent(a: &Surface, b: &Surface, x: &SurfaceIntersection) {
        for br in &x.branches {
            // A closed form is exact up to rounding, a traced curve or a fitted curve in a parameter plane up to its
            // fit.
            let fitted = [&br.pcurve_a, &br.pcurve_b]
                .iter()
                .any(|p| matches!(p, PCurve::Nurbs2(_)));
            let limit = if fitted || matches!(br.curve, Curve::Nurbs(_)) {
                2.0 * FIT_ACCURACY
            } else {
                1e-9
            };
            for k in 0..=4 {
                let t = br.t0 + (br.t1 - br.t0) * (k as f64 / 4.0);
                let p = br.curve.eval(t);
                let (ua, ub) = (br.pcurve_a.eval(t), br.pcurve_b.eval(t));
                assert!(a.eval(ua.x, ua.y).dist(p) <= limit, "on a at {t}: {br:?}");
                assert!(b.eval(ub.x, ub.y).dist(p) <= limit, "on b at {t}: {br:?}");
            }
            if let BranchEnds::Open(s, e) = br.ends {
                assert!(x.points[s].position.dist(br.curve.eval(br.t0)) <= TOL);
                assert!(x.points[e].position.dist(br.curve.eval(br.t1)) <= TOL);
            }
        }
    }

    #[test]
    fn two_planes_meet_in_a_line_split_at_the_hints() {
        let (a, b) = (plane(Vec3::ZERO, Vec3::Z), plane(Vec3::new(1.0, 0.0, 0.0), Vec3::X));
        let x = intersect(&a, &b, &region(5.0), &Hints::default());
        consistent(&a, &b, &x);
        assert_eq!(x.branches.len(), 1);
        assert_eq!(x.points.len(), 2);
        assert!(x.points.iter().all(|p| p.kind == PointKind::Boundary(None)));
        let hints = Hints {
            through: vec![
                Vec3::new(1.0, 2.0, 0.0),
                Vec3::new(1.0, 5.0, 0.0),
                Vec3::new(3.0, 0.0, 0.0),
            ],
            known: Vec::new(),
            touching: Vec::new(),
            ..Hints::default()
        };
        let x = intersect(&a, &b, &region(5.0), &hints);
        consistent(&a, &b, &x);
        assert_eq!(
            x.branches.len(),
            2,
            "split at the inner hint; the hint at the end is the end"
        );
        assert_eq!(x.points[0].kind, PointKind::Junction);
        assert_eq!(x.points[1].kind, PointKind::Junction);
        assert_eq!(x.points[2].kind, PointKind::Touching, "a hint on no branch");
        assert_eq!(x.points.len(), 4, "one point Boundary at the other end");
    }

    #[test]
    fn parallel_planes_lie_on_each_other_or_miss() {
        let a = plane(Vec3::ZERO, Vec3::Z);
        let same = intersect(
            &a,
            &plane(Vec3::new(1.0, 1.0, 0.5 * TOL), Vec3::Z),
            &region(5.0),
            &Hints::default(),
        );
        assert!(same.branches.is_empty());
        assert_eq!(
            same.regions,
            vec![CoincidentRegion {
                orientation: Orientation::Same
            }]
        );
        let opposite = intersect(&a, &plane(Vec3::ZERO, -Vec3::Z), &region(5.0), &Hints::default());
        assert_eq!(
            opposite.regions,
            vec![CoincidentRegion {
                orientation: Orientation::Opposite
            }]
        );
        let apart = intersect(&a, &plane(Vec3::Z, Vec3::Z), &region(5.0), &Hints::default());
        assert_eq!(apart, SurfaceIntersection::default());
    }

    #[test]
    fn surfaces_lie_on_each_other_as_the_intersection_finds_them() {
        // The question alone against the regions of the whole intersection, which answers it with the curves.
        let turned = |z: Vec3, r: f64| Surface::Cylinder(Cylinder::new(frame(Vec3::new(0.0, 0.0, 3.0), z), r));
        let sphere = |c: Vec3, r: f64| Surface::Sphere(Sphere::new(frame(c, Vec3::Z), r));
        let base = plane(Vec3::ZERO, Vec3::Z);
        let pairs = [
            (
                base.clone(),
                plane(Vec3::new(1.0, 1.0, 0.5 * TOL), Vec3::Z),
                Some(Orientation::Same),
            ),
            (base.clone(), plane(Vec3::ZERO, -Vec3::Z), Some(Orientation::Opposite)),
            (base.clone(), plane(Vec3::Z, Vec3::Z), None),
            (cylinder(Vec3::ZERO, 2.0), turned(Vec3::Z, 2.0), Some(Orientation::Same)),
            (
                cylinder(Vec3::ZERO, 2.0),
                turned(-Vec3::Z, 2.0),
                Some(Orientation::Same),
            ),
            (cylinder(Vec3::ZERO, 2.0), turned(Vec3::Z, 2.5), None),
            (
                sphere(Vec3::ZERO, 2.0),
                sphere(Vec3::ZERO, 2.0),
                Some(Orientation::Same),
            ),
            (sphere(Vec3::ZERO, 2.0), sphere(Vec3::X, 2.0), None),
        ];
        for (a, b, expected) in pairs {
            let r = crate::surface_test_support::region(&a, &b);
            assert_eq!(
                a.lies_on(&b, r.space, || [r.uv_a, r.uv_b], TOL),
                Ok(expected),
                "{a:?} on {b:?}"
            );
            let whole = intersect(&a, &b, &r, &Hints::default());
            assert_eq!(whole.regions.first().map(|x| x.orientation), expected, "{a:?} on {b:?}");
        }
    }

    #[test]
    fn the_coincidence_of_two_definitions_answers_as_lying_on_each_other_over_the_region() {
        // The special case without a region against the general one: every pair of analytic kinds that the
        // definitions decide lies on each other over the region exactly where the definitions are one set of points.
        use pm_geometry::{Coincidence, Cone, Torus};
        let z = |o: Vec3, axis: Vec3| frame(o, axis);
        let cone = |o: Vec3, axis: Vec3, r: f64, a: f64| Surface::Cone(Cone::new(z(o, axis), r, a));
        let torus = |axis: Vec3, big: f64, small: f64| Surface::Torus(Torus::new(z(Vec3::ZERO, axis), big, small));
        let sphere = |c: Vec3, r: f64| Surface::Sphere(Sphere::new(z(c, Vec3::Y), r));
        let tube = |o: Vec3, axis: Vec3, r: f64| Surface::Cylinder(Cylinder::new(z(o, axis), r));
        let alpha = 0.4;
        // The same cone from a frame moved up its axis by cot α, where its radius is 1 larger.
        let (sin, cos) = pm_numerics::sin_cos(alpha);
        let up = Vec3::Z * (cos / sin);
        let surfaces = [
            plane(Vec3::ZERO, Vec3::Z),
            plane(Vec3::new(2.0, 3.0, 0.5 * TOL), -Vec3::Z),
            plane(Vec3::new(0.0, 0.0, 1.0), Vec3::Z),
            plane(Vec3::ZERO, Vec3::X),
            tube(Vec3::ZERO, Vec3::Z, 2.0),
            tube(Vec3::new(0.0, 0.0, 4.0), -Vec3::Z, 2.0),
            tube(Vec3::ZERO, Vec3::Z, 2.5),
            tube(Vec3::new(1.0, 0.0, 0.0), Vec3::Z, 2.0),
            cone(Vec3::ZERO, Vec3::Z, 1.0, alpha),
            cone(up, Vec3::Z, 2.0, alpha),
            cone(Vec3::ZERO, Vec3::Z, 1.0, alpha + 0.1),
            sphere(Vec3::ZERO, 3.0),
            sphere(Vec3::new(0.0, 0.0, 0.5), 3.0),
            torus(Vec3::Z, 5.0, 1.0),
            torus(-Vec3::Z, 5.0, 1.0),
            torus(Vec3::Z, 5.0, 1.5),
            torus(Vec3::Z, 0.5 * TOL, 3.0),
        ];
        for a in &surfaces {
            for b in &surfaces {
                let r = crate::surface_test_support::region(a, b);
                let lying = a
                    .lies_on(b, r.space, || [r.uv_a, r.uv_b], TOL)
                    .expect("analytic pairs are decided in closed form");
                match a.coincidence(b, TOL, || r.space.diagonal()) {
                    Coincidence::Same => {
                        assert!(lying.is_some(), "{a:?} and {b:?} are one, but do not lie on each other")
                    }
                    Coincidence::Apart => assert!(lying.is_none(), "{a:?} and {b:?} are apart, but lie on each other"),
                    Coincidence::Undecided => panic!("{a:?} and {b:?}: every pair of these kinds is decided"),
                }
            }
        }
    }

    #[test]
    fn surfaces_without_a_closed_form_for_lying_on_each_other_are_not_traced() {
        // Two cylinders of different radii whose axes cross: only tracing would intersect them.
        let a = cylinder(Vec3::ZERO, 2.0);
        let b = Surface::Cylinder(Cylinder::new(frame(Vec3::new(0.0, 0.0, 3.0), Vec3::X), 1.0));
        let r = crate::surface_test_support::region(&a, &b);
        assert_eq!(a.lies_on(&b, r.space, || [r.uv_a, r.uv_b], TOL), Ok(None));
    }

    #[test]
    fn a_pair_without_a_closed_form_answers_empty_whatever_the_space() {
        let blend = crate::surface_test_support::growing_blend();
        let round = cylinder(Vec3::ZERO, 2.0);
        for (a, b, closed) in [
            (&round, &round, true),
            (&round, &plane(Vec3::ZERO, Vec3::Z), true),
            (&round, &blend, false),
            (&blend, &round, false),
            (&blend, &blend, false),
        ] {
            assert_eq!(a.has_closed_form_with(b), closed, "{a:?} with {b:?}");
            if !closed {
                let r = crate::surface_test_support::region(a, b);
                assert_eq!(a.lies_on(b, r.space, || [r.uv_a, r.uv_b], TOL), Ok(None));
            }
        }
    }

    #[test]
    fn only_a_pair_with_a_common_axis_asks_for_the_ranges() {
        let asked = std::cell::Cell::new(0);
        let lies_on = |a: &Surface, b: &Surface| {
            let r = crate::surface_test_support::region(a, b);
            let ranges = || {
                asked.set(asked.get() + 1);
                [r.uv_a, r.uv_b]
            };
            a.lies_on(b, r.space, ranges, TOL)
        };
        let base = plane(Vec3::ZERO, Vec3::Z);
        let crossing = Surface::Cylinder(Cylinder::new(frame(Vec3::new(0.0, 0.0, 3.0), Vec3::X), 1.0));
        assert_eq!(lies_on(&base, &base), Ok(Some(Orientation::Same)));
        assert_eq!(lies_on(&base, &plane(Vec3::ZERO, Vec3::X)), Ok(None));
        assert_eq!(lies_on(&cylinder(Vec3::ZERO, 2.0), &crossing), Ok(None));
        assert_eq!(lies_on(&base, &crossing), Ok(None));
        assert_eq!(asked.get(), 0, "planes and pairs without an axis are decided in space");
        let coaxial = Surface::Cylinder(Cylinder::new(frame(Vec3::new(0.0, 0.0, 3.0), Vec3::Z), 2.0));
        assert_eq!(
            lies_on(&cylinder(Vec3::ZERO, 2.0), &coaxial),
            Ok(Some(Orientation::Same))
        );
        assert_eq!(asked.get(), 1, "a common axis bounds its profiles by the ranges");
    }

    #[test]
    fn a_plane_along_a_cylinder_cuts_two_lines_or_touches_it() {
        let c = cylinder(Vec3::ZERO, 2.0);
        let r = around(region(5.0), false, true);
        let cut = plane(Vec3::new(0.0, 1.0, 0.0), Vec3::Y);
        let x = intersect(&cut, &c, &r, &Hints::default());
        consistent(&cut, &c, &x);
        assert_eq!(x.branches.len(), 2);
        assert!(x.branches.iter().all(|br| br.contact == Contact::Transversal));
        let touch = plane(Vec3::new(0.0, 2.0 + 0.5 * TOL, 0.0), Vec3::Y);
        let x = intersect(&touch, &c, &r, &Hints::default());
        assert_eq!(x.branches.len(), 1);
        assert_eq!(x.branches[0].contact, Contact::Tangential);
        let swapped = intersect(&c, &cut, &r.swapped(), &Hints::default());
        assert_eq!(swapped, intersect(&cut, &c, &r, &Hints::default()).swapped());
    }

    #[test]
    fn a_strip_of_a_plane_oblique_to_a_cylinder_along_it_cuts_its_lines_where_they_cross_the_strip() {
        // The cylinder of radius 2 about the x axis and the plane z = 1, its range in the parameter plane the strip
        // v in [3, 4] across the axes (u along (1, 1, 0) / √2, v along (−1, 1, 0) / √2). The plane through the middle
        // of the space perpendicular to the axis (x = 0) meets the strip only for y in [3√2, 4√2], beyond the
        // cylinder, but the lines y = ±√3 along the axis cross the strip at x in [y − 4√2, y − 3√2].
        let axis = Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("not parallel");
        let c = Surface::Cylinder(Cylinder::new(axis, 2.0));
        let diagonal = Vec3::new(1.0, 1.0, 0.0).normalized().expect("not zero");
        let strip = Surface::Plane(Plane::new(
            Frame::new(Vec3::new(0.0, 0.0, 1.0), Vec3::Z, diagonal).expect("not parallel"),
        ));
        let mut r = around(region(10.0), false, true);
        r.uv_a = Box2::new(Vec2::new(-20.0, 3.0), Vec2::new(20.0, 4.0));
        let x = intersect(&strip, &c, &r, &Hints::default());
        consistent(&strip, &c, &x);
        assert_eq!(x.branches.len(), 2, "{x:?}");
        let root2 = pm_numerics::sqrt(2.0);
        for br in &x.branches {
            let (p, q) = (br.curve.eval(br.t0), br.curve.eval(br.t1));
            let y = p.y;
            assert!(
                (y.abs() - pm_numerics::sqrt(3.0)).abs() < 1e-9 && (p.z - 1.0).abs() < 1e-9,
                "{p:?}"
            );
            let (lo, hi) = (p.x.min(q.x), p.x.max(q.x));
            assert!(
                (lo - (y - 4.0 * root2)).abs() < 1e-9 && (hi - (y - 3.0 * root2)).abs() < 1e-9,
                "{p:?} {q:?}"
            );
        }
    }

    #[test]
    fn a_plane_across_a_cylinder_cuts_a_circle_split_at_a_hint() {
        let c = cylinder(Vec3::ZERO, 2.0);
        let r = around(region(5.0), false, true);
        let cap = plane(Vec3::new(0.0, 0.0, 1.0), -Vec3::Z);
        let x = intersect(&cap, &c, &r, &Hints::default());
        consistent(&cap, &c, &x);
        assert_eq!(x.branches.len(), 1);
        assert_eq!(x.branches[0].ends, BranchEnds::Closed);
        let hints = Hints {
            through: vec![Vec3::new(0.0, 2.0, 1.0)],
            known: Vec::new(),
            touching: Vec::new(),
            ..Hints::default()
        };
        let x = intersect(&cap, &c, &r, &hints);
        consistent(&cap, &c, &x);
        assert_eq!(x.branches.len(), 1);
        assert_eq!(x.branches[0].ends, BranchEnds::Open(0, 0));
        assert!((x.branches[0].t1 - x.branches[0].t0 - TAU).abs() < 1e-12);
    }

    #[test]
    fn a_plane_oblique_to_a_cylinder_cuts_an_ellipse() {
        // The ellipse with the half axes 2 and 2√2, exact; its curve on the cylinder, a wave in (u, v), exact too.
        let c = cylinder(Vec3::ZERO, 2.0);
        let r = around(region(5.0), false, true);
        let oblique = plane(Vec3::ZERO, Vec3::new(0.0, 1.0, 1.0));
        let x = intersect(&oblique, &c, &r, &Hints::default());
        consistent(&oblique, &c, &x);
        assert_eq!(x.branches.len(), 1);
        assert_eq!(x.branches[0].ends, BranchEnds::Closed);
        let Curve::Ellipse(e) = &x.branches[0].curve else {
            panic!("an ellipse");
        };
        assert!((e.major() - 2.0 * std::f64::consts::SQRT_2).abs() < 1e-12 && (e.minor() - 2.0).abs() < 1e-12);
        assert!(matches!(x.branches[0].pcurve_b, PCurve::Sinusoid2(_)));
        let br = &x.branches[0];
        for k in 0..8 {
            let p = br.curve.eval(br.t0 + (br.t1 - br.t0) * k as f64 / 8.0);
            assert!((p.y + p.z).abs() < 1e-12 && (p.x * p.x + p.y * p.y - 4.0).abs() < 1e-12);
        }
        // The same intersection the other way round.
        let y = intersect(&c, &oblique, &r.swapped(), &Hints::default());
        consistent(&c, &oblique, &y);
        assert_eq!(y.branches.len(), 1);
    }

    #[test]
    fn parallel_cylinders_cross_in_lines_or_lie_on_each_other() {
        let r = around(region(5.0), true, true);
        let (a, b) = (cylinder(Vec3::ZERO, 2.0), cylinder(Vec3::new(3.0, 0.0, 0.0), 2.0));
        let x = intersect(&a, &b, &r, &Hints::default());
        consistent(&a, &b, &x);
        assert_eq!(x.branches.len(), 2);
        let same = intersect(&a, &cylinder(Vec3::new(0.0, 0.0, 1.0), 2.0), &r, &Hints::default());
        assert!(same.branches.is_empty());
        assert_eq!(same.regions.len(), 1);
    }

    #[test]
    fn a_plane_along_a_cylinder_within_the_tolerance_cuts_it_in_the_region_wherever_its_origin_lies() {
        // The plane x = 1 leaned by an angle that over the region of ±5 stays far below the tolerance, and over the way
        // to its origin exceeds it tenfold.
        let (angle, far) = (1e-7, 1000.0);
        let (sin, cos) = sin_cos(angle);
        let along = Vec3::new(-sin, 0.0, cos);
        let leaned = plane(Vec3::new(1.0, 0.0, 0.0) + along * far, Vec3::new(cos, 0.0, sin));
        let c = cylinder(Vec3::ZERO, 2.0);
        let mut r = around(region(5.0), false, true);
        r.uv_a = Box2::new(Vec2::new(-2.0 * far, -2.0 * far), Vec2::new(2.0 * far, 2.0 * far));
        let x = intersect(&leaned, &c, &r, &Hints::default());
        assert_eq!(x.branches.len(), 2);
        for branch in &x.branches {
            // Each line leaves the plane by the angle over at most half the diagonal of the region, and says so.
            let most = angle * r.space.diagonal() / 2.0;
            assert!(
                branch.deviation > 0.0 && branch.deviation < most,
                "{}",
                branch.deviation
            );
            for t in [branch.t0, (branch.t0 + branch.t1) / 2.0, branch.t1] {
                let point = branch.curve.eval(t);
                for (surface, pcurve) in [(&leaned, &branch.pcurve_a), (&c, &branch.pcurve_b)] {
                    let uv = pcurve.eval(t);
                    // The rounding of points a thousand from the origin of the plane.
                    let gap = surface.eval(uv.x, uv.y).dist(point);
                    assert!(gap <= branch.deviation + 1e-12, "{gap} at {t}");
                }
            }
        }
    }

    #[test]
    fn an_extrusion_against_planes_and_a_cylinder() {
        let profile = Curve::Ellipse(Ellipse::new(frame(Vec3::ZERO, Vec3::Z), 3.0, 1.5));
        let e = Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile, Vec3::Z)));
        let r = around(region(5.0), false, true);
        let cap = plane(Vec3::new(0.0, 0.0, 2.0), Vec3::Z);
        let x = intersect(&cap, &e, &r, &Hints::default());
        consistent(&cap, &e, &x);
        assert_eq!(x.branches.len(), 1);
        assert_eq!(x.branches[0].ends, BranchEnds::Closed);
        let side = plane(Vec3::new(1.0, 0.0, 0.0), Vec3::X);
        let x = intersect(&side, &e, &r, &Hints::default());
        consistent(&side, &e, &x);
        assert_eq!(x.branches.len(), 2);
        let c = cylinder(Vec3::new(3.0, 0.0, 0.0), 1.0);
        let both = around(region(5.0), true, true);
        let x = intersect(&e, &c, &both, &Hints::default());
        consistent(&e, &c, &x);
        assert_eq!(x.branches.len(), 2);
        assert_eq!(c.intersect(&e, &both, &Hints::default(), TOL), Ok(x.swapped()));
    }

    #[test]
    fn a_plane_across_the_extrusion_of_a_spline_beyond_its_knots_cuts_it_the_general_way() {
        // A cubic spline in z = 0 over the knots [0, 1], extruded along z, and the plane z = 2 across it, asked over a
        // range of u beyond the knots (as a fillet grows a range beyond its face): the moved profile lies in the plane
        // provably only within its knots, so the closed form declines and tracing cuts it; within the knots the
        // closed form. Both give the profile at z = 2 within the tolerance where they overlap.
        let knots =
            pm_geometry::KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("valid knots");
        let points = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 2.0, 0.0),
            Vec3::new(3.0, -1.0, 0.0),
            Vec3::new(4.0, 1.0, 0.0),
        ];
        let spline = pm_geometry::NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular");
        let profile = Curve::Nurbs(Arc::new(spline));
        let e = Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile.clone(), Vec3::Z)));
        let cap = plane(Vec3::new(0.0, 0.0, 2.0), Vec3::Z);
        let space = Box3::new(Vec3::new(-10.0, -10.0, -1.0), Vec3::new(10.0, 10.0, 5.0));
        let over = |u0: f64, u1: f64| SearchRegion {
            uv_a: Box2::new(Vec2::new(-20.0, -20.0), Vec2::new(20.0, 20.0)),
            uv_b: Box2::new(Vec2::new(u0, -1.0), Vec2::new(u1, 5.0)),
            space,
        };
        let within = intersect(&cap, &e, &over(0.0, 1.0), &Hints::default());
        let beyond = intersect(&cap, &e, &over(-0.2, 1.2), &Hints::default());
        consistent(&cap, &e, &within);
        consistent(&cap, &e, &beyond);
        assert_eq!(within.branches.len(), 1, "{within:?}");
        assert!(!beyond.branches.is_empty(), "{beyond:?}");
        // Every point of the branch within the knots lies on a branch beyond them within the tolerance, and on the
        // profile moved to z = 2.
        let branch = &within.branches[0];
        for k in 0..=32 {
            let t = branch.t0 + (branch.t1 - branch.t0) * k as f64 / 32.0;
            let p = branch.curve.eval(t);
            let near = beyond
                .branches
                .iter()
                .map(|b| b.curve.project(p, b.t0, b.t1).1)
                .fold(f64::INFINITY, f64::min);
            assert!(near <= TOL, "{p:?}: {near} from the branches beyond the knots");
            assert!((p.z - 2.0).abs() <= TOL, "{p:?}");
        }
        // Beyond the knots too, on both sides: every point of the branches lies at the height of the plane and on the
        // continuation of the profile as the extrusion evaluates it, at its u.
        let (mut below, mut above) = (false, false);
        for b in &beyond.branches {
            for k in 0..=64 {
                let t = b.t0 + (b.t1 - b.t0) * k as f64 / 64.0;
                let (p, u) = (b.curve.eval(t), b.pcurve_b.eval(t).x);
                (below, above) = (below || u < -0.05, above || u > 1.05);
                let on_profile = profile.eval(u) + Vec3::new(0.0, 0.0, 2.0);
                assert!(
                    (p.z - 2.0).abs() <= TOL && p.dist(on_profile) <= TOL,
                    "{p:?} at u = {u}: {on_profile:?}"
                );
            }
        }
        assert!(
            below && above,
            "the branches reach beyond both ends of the knots: {beyond:?}"
        );
    }

    #[test]
    fn a_plane_cuts_a_slowly_twisted_face_along_a_branch_that_runs_off_beyond_it() {
        // A side of a square twisted by 0.1 per unit along the y axis and the plane z = 0.5: within the face (u the
        // profile from z = -1 to 1, v from 0 to 10) the branch runs from the start of the face to its side u = 2,
        // beyond which it runs off to infinity, where its guide cannot be followed.
        use pm_geometry::{SweepSurface, Twist};
        let profile = Curve::Line(Line::new(Vec3::new(1.0, 0.0, -1.0), Vec3::Z));
        let spine = Curve::Line(Line::new(Vec3::ZERO, Vec3::Y));
        let side = Surface::Sweep(Arc::new(SweepSurface::new(
            profile,
            spine,
            Vec3::Z,
            0.0,
            Twist::Rate(0.1),
        )));
        let top = plane(Vec3::new(0.0, 0.0, 0.5), Vec3::Z);
        let face = SearchRegion {
            uv_a: Box2::new(Vec2::new(0.0, 0.0), Vec2::new(2.0, 10.0)),
            uv_b: Box2::new(Vec2::new(-5.0, -5.0), Vec2::new(5.0, 15.0)),
            space: Box3::new(Vec3::new(-2.0, -1.0, -2.0), Vec3::new(2.0, 11.0, 2.0)),
        };
        let x = intersect(&side, &top, &face, &Hints::default());
        consistent(&side, &top, &x);
        assert_eq!(x.branches.len(), 1, "{x:?}");
        let br = &x.branches[0];
        let ends = [br.curve.eval(br.t0), br.curve.eval(br.t1)];
        assert!(ends.iter().any(|p| p.dist(Vec3::new(1.0, 0.0, 0.5)) < 1e-6), "{ends:?}");
        // The other end where the corner (1, 0, 1) of the square comes down to z = 0.5, at x² + z² = 2.
        assert!(
            ends.iter().any(|p| (p.x * p.x + p.z * p.z - 2.0).abs() < 1e-6),
            "{ends:?}"
        );
    }

    #[test]
    fn a_plane_through_the_end_line_of_a_ruled_loft_meets_it_within_the_faces() {
        // A twisted ruled loft between the line along x at y = 0 and a steep line at y = -20, and the plane of the
        // neighbouring face that holds the steep line within rounding: the face of the plane ends along the whole
        // line, whose rim the search fits on the loft from u = -2 on, its continuation. Along the line the curvature
        // of a branch vanishes, its guide takes one step of the model extent, and the corrector gives out within
        // it: the branch ends where its exact points end. Every end lies at the faces.
        use pm_geometry::{LoftBlend, LoftSection, LoftSurface, Plane, SectionMap};
        let bottom = LoftSection::new(
            Curve::Line(Line::new(
                Vec3::new(-0.9827637857816027, 0.0, 9.95159159840054),
                Vec3::X,
            )),
            SectionMap::Affine {
                t_start: 0.002617563617770501,
                t_end: 1.9629100079454487,
            },
        );
        let top = LoftSection::new(
            Curve::Line(Line::new(
                Vec3::new(-2.8303881473518437, -20.0, 34.88536803497034),
                Vec3::new(0.09801714032956049, 0.0, -0.9951847266721969),
            )),
            SectionMap::Affine {
                t_start: 16.670518459545793,
                t_end: 25.00577768931869,
            },
        );
        let loft = Surface::Loft(Arc::new(LoftSurface::new(
            vec![bottom, top],
            LoftBlend::new(&[0.0, 20.02077990351976]),
        )));
        let side = Surface::Plane(Plane::new(Frame::from_axes(
            Vec3::new(-3.4279571905395847, 0.0, 34.831210006388964),
            Vec3::new(0.09801714032956066, 5.326783336083913e-19, -0.9951847266721968),
            Vec3::new(0.02984211586818011, -0.9995503035223668, 0.0029391918710041606),
            Vec3::new(-0.9947371956060181, -0.029986509105670574, -0.09797306236680679),
        )));
        let faces = SearchRegion {
            uv_a: Box2::new(
                Vec2::new(0.0, -1.0841799294339027e-17),
                Vec2::new(24.999487110149612, 20.00899797591074),
            ),
            uv_b: Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 20.02077990351976)),
            space: Box3::new(
                Vec3::new(-2.1765578222998543, -20.00002, 9.952082259729615),
                Vec3::new(-0.38044811829369785, 2e-5, 18.295142678323447),
            ),
        };
        let x = intersect(&side, &loft, &faces, &Hints::default());
        consistent(&side, &loft, &x);
        for br in &x.branches {
            for t in [br.t0, br.t1] {
                let p = br.curve.eval(t);
                assert!(faces.space.expanded(1e-3).contains(p), "{p:?} of {x:?}");
            }
        }
    }

    #[test]
    fn two_sweeps_of_one_motion_meet_along_the_paths_of_their_common_points() {
        use pm_geometry::{Circle, Line, ParameterAxis, SweepSurface, Twist};
        let spine = Curve::Line(Line::new(Vec3::ZERO, Vec3::Z));
        let ring = |centre: Vec3| Curve::Circle(Circle::new(frame(centre, Vec3::Z), 1.0));
        let sweep = |profile: Curve, at: f64| {
            Surface::Sweep(Arc::new(SweepSurface::new(
                profile,
                spine.clone(),
                Vec3::X,
                at,
                Twist::Rate(0.5),
            )))
        };
        let a = sweep(ring(Vec3::ZERO), 0.0);
        let b = sweep(ring(Vec3::new(1.0, 0.0, 0.0)), 0.0);
        let r = around(region(3.0), true, true);
        let x = intersect(&a, &b, &r, &Hints::default());
        consistent(&a, &b, &x);
        assert_eq!(x.branches.len(), 2, "{x:?}");
        assert!(x.regions.is_empty());
        // The same surface, its profile given where it lies one unit on: it lies on itself.
        let Surface::Sweep(s) = &a else { unreachable!("a sweep") };
        let moved = s.parameter_line(ParameterAxis::U, 1.0).expect("the moved profile");
        let same = sweep(moved, 1.0);
        let x = intersect(&a, &same, &r, &Hints::default());
        assert!(x.branches.is_empty(), "{x:?}");
        assert_eq!(x.regions.len(), 1);
    }

    #[test]
    fn a_known_branch_replaces_the_piece_it_covers() {
        let (a, b) = (plane(Vec3::ZERO, Vec3::Z), plane(Vec3::new(1.0, 0.0, 0.0), Vec3::X));
        let line = Curve::Line(Line::new(Vec3::new(1.0, 0.0, 0.0), Vec3::Y));
        let known = IntersectionBranch {
            pcurve_a: PCurve::Line2(Line2::new(Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0))),
            pcurve_b: PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(0.0, 1.0))),
            curve: line,
            t0: 0.0,
            t1: 2.0,
            ends: BranchEnds::Open(0, 1),
            contact: Contact::Tangential,
            deviation: LINEAR_RESOLUTION,
        };
        let hints = Hints {
            through: vec![Vec3::new(1.0, 0.0, 0.0), Vec3::new(1.0, 2.0, 0.0)],
            known: vec![known.clone()],
            touching: Vec::new(),
            ..Hints::default()
        };
        let x = intersect(&a, &b, &region(5.0), &hints);
        assert_eq!(x.branches[0], known);
        assert_eq!(
            x.branches.len(),
            3,
            "the known one and the two uncovered pieces beyond its ends"
        );
        assert!(x.branches[1..].iter().all(|br| br.contact == Contact::Transversal));
    }

    #[test]
    fn a_known_branch_reaching_beyond_the_region_covers_the_piece_they_share() {
        // The line x = 1 of the planes z = 0 and x = 1, known from y = 0 to y = 2, in a region that ends at y = 1: the
        // known branch covers the line from y = 0 to the end of the region, and only the piece below y = 0 is new.
        let (a, b) = (plane(Vec3::ZERO, Vec3::Z), plane(Vec3::new(1.0, 0.0, 0.0), Vec3::X));
        let known = IntersectionBranch {
            pcurve_a: PCurve::Line2(Line2::new(Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0))),
            pcurve_b: PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(0.0, 1.0))),
            curve: Curve::Line(Line::new(Vec3::new(1.0, 0.0, 0.0), Vec3::Y)),
            t0: 0.0,
            t1: 2.0,
            ends: BranchEnds::Open(0, 1),
            contact: Contact::Tangential,
            deviation: LINEAR_RESOLUTION,
        };
        let hints = Hints {
            through: vec![Vec3::new(1.0, 0.0, 0.0), Vec3::new(1.0, 2.0, 0.0)],
            known: vec![known.clone()],
            touching: Vec::new(),
            ..Hints::default()
        };
        let mut r = region(5.0);
        r.space.max.y = 1.0;
        let x = intersect(&a, &b, &r, &hints);
        assert_eq!(x.branches[0], known);
        assert_eq!(
            x.branches.len(),
            2,
            "the known one and the piece below it: {:?}",
            x.branches
        );
        let below = &x.branches[1];
        let (p, q) = (below.curve.eval(below.t0), below.curve.eval(below.t1));
        assert!(p.y.max(q.y) < TOL && p.y.min(q.y) < -4.0, "{p:?} to {q:?}");
    }

    #[test]
    fn known_arcs_ending_on_the_seam_cover_their_own_part_of_a_closed_branch() {
        // A plane across a cylinder cuts a circle; the known arcs are its quarters, the last one ending on the seam,
        // where the foot of its end may come back at the start of the range of the circle.
        let (p, c) = (plane(Vec3::ZERO, Vec3::Z), cylinder(Vec3::new(0.0, 0.0, -1.0), 2.0));
        let r = around(region(5.0), false, true);
        let circle = intersect(&p, &c, &r, &Hints::default()).branches[0].clone();
        assert_eq!(circle.ends, BranchEnds::Closed);
        let quarter = |i: usize| {
            let (t0, t1) = (circle.t0 + i as f64 * FRAC_PI_2, circle.t0 + (i + 1) as f64 * FRAC_PI_2);
            IntersectionBranch {
                t0,
                t1,
                ends: BranchEnds::Open(i, (i + 1) % 4),
                ..circle.clone()
            }
        };
        let through: Vec<Vec3> = (0..4).map(|i| circle.curve.eval(quarter(i).t0)).collect();
        let all = Hints {
            through: through.clone(),
            known: (0..4).map(quarter).collect(),
            touching: Vec::new(),
            ..Hints::default()
        };
        let x = intersect(&p, &c, &r, &all);
        assert_eq!(
            x.branches.len(),
            4,
            "the quarters cover the whole circle: {:?}",
            x.branches
        );
        // Alone, with only its ends as points through which the intersection runs, so that nothing splits the rest.
        let last = Hints {
            through: vec![through[3], through[0]],
            known: vec![IntersectionBranch {
                ends: BranchEnds::Open(0, 1),
                ..quarter(3)
            }],
            ..Hints::default()
        };
        let x = intersect(&p, &c, &r, &last);
        assert_eq!(x.branches.len(), 2, "the last quarter and the three others in one arc");
        let rest = &x.branches[1];
        assert!(
            ((rest.t1 - rest.t0) - 3.0 * FRAC_PI_2).abs() < 1e-9,
            "the uncovered arc is three quarters: {rest:?}"
        );
    }

    #[test]
    fn pairs_without_a_closed_form_are_traced() {
        // A cylinder through a sphere off its centre: no common axis, no closed form.
        let sphere = Surface::Sphere(Sphere::new(frame(Vec3::ZERO, Vec3::Z), 2.0));
        let mut r = around(region(5.0), true, false);
        r.uv_b = Box2::new(Vec2::new(0.0, -FRAC_PI_2), Vec2::new(TAU, FRAC_PI_2));
        let off = Surface::Cylinder(Cylinder::new(
            frame(Vec3::new(0.5, 0.0, 0.0), Vec3::new(0.0, 0.3, 1.0)),
            1.0,
        ));
        let x = intersect(&off, &sphere, &r, &Hints::default());
        consistent(&off, &sphere, &x);
        assert_eq!(x.branches.len(), 2, "the cylinder pierces the sphere twice");
        assert!(x.branches.iter().all(|b| matches!(b.curve, Curve::Nurbs(_))));
    }

    #[test]
    fn crossed_cylinders_meet_in_branches_cut_at_the_parameter_ranges() {
        // The cup and the tool of a part that did not build: radius 50 about z, radius 36 about x, 24.61 off in y;
        // the tool reaches over x in [0, 10], so the loop of their intersection is cut at both ends of that range.
        let cup = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), 50.0));
        let tool = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::new(0.0, -24.61, 0.0), Vec3::X, Vec3::Y).expect("not parallel"),
            36.0,
        ));
        let r = SearchRegion {
            uv_a: Box2::new(Vec2::new(0.0, -50.0), Vec2::new(TAU, 50.0)),
            uv_b: Box2::new(Vec2::new(0.0, 0.0), Vec2::new(TAU, 10.0)),
            space: Box3::new(Vec3::new(-60.0, -61.0, -40.0), Vec3::new(60.0, 60.0, 40.0)),
        };
        let x = intersect(&cup, &tool, &r, &Hints::default());
        consistent(&cup, &tool, &x);
        assert_eq!(
            x.branches.len(),
            2,
            "one piece of the loop above and one below the axis of the tool"
        );
        for br in &x.branches {
            let BranchEnds::Open(s, e) = br.ends else {
                panic!("the branches end where the tool ends");
            };
            for i in [s, e] {
                assert_eq!(x.points[i].kind, PointKind::Boundary(None));
                let v = x.points[i].uv_b.y;
                assert!(
                    v.abs() < FIT_ACCURACY || (v - 10.0).abs() < FIT_ACCURACY,
                    "at an end of the tool, got {v}"
                );
            }
            assert!(br.deviation <= LINEAR_RESOLUTION);
        }
        // The same the other way round, with the roles swapped.
        let y = intersect(&tool, &cup, &r.swapped(), &Hints::default());
        consistent(&tool, &cup, &y);
        assert_eq!(y.branches.len(), 2);
    }

    #[test]
    fn cylinders_of_equal_radius_with_crossing_axes_meet_in_two_crossing_ellipses() {
        // Two ellipses in the planes x = ±y... here the axes z and x: the planes z = ±x, crossing at (0, ±1, 0).
        let crossing = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::X), 1.0));
        let r = around(region(5.0), true, true);
        let upright = cylinder(Vec3::ZERO, 1.0);
        let x = upright
            .intersect(&crossing, &r, &Hints::default(), TOL)
            .expect("a closed form");
        consistent(&upright, &crossing, &x);
        assert_eq!(x.branches.len(), 4, "each ellipse split at both crossings");
        let junctions: Vec<usize> = (0..x.points.len())
            .filter(|&i| x.points[i].kind == PointKind::Junction)
            .collect();
        assert_eq!(junctions.len(), 2);
        for &j in &junctions {
            assert!((x.points[j].position.y.abs() - 1.0).abs() < 1e-12);
            let meeting = x
                .branches
                .iter()
                .filter(|b| matches!(b.ends, BranchEnds::Open(s, e) if s == j || e == j));
            assert_eq!(meeting.count(), 4, "four half branches meet at a crossing");
        }
        assert!(x.branches.iter().all(|b| matches!(b.curve, Curve::Ellipse(_))));
    }

    #[test]
    fn a_point_of_the_geometry_at_a_point_of_the_hints_is_that_point() {
        // The crossing of the two ellipses at (0, 1, 0) as a point of the hints: the closed form gives it as well, and
        // the result has it once, with the hint, where the four half branches meet; the other crossing stays its own.
        let crossing = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::X), 1.0));
        let r = around(region(5.0), true, true);
        let upright = cylinder(Vec3::ZERO, 1.0);
        let hints = Hints {
            through: vec![Vec3::Y],
            known: Vec::new(),
            touching: Vec::new(),
            ..Hints::default()
        };
        let x = intersect(&upright, &crossing, &r, &hints);
        consistent(&upright, &crossing, &x);
        let at = |p: Vec3| {
            (0..x.points.len())
                .filter(|&i| x.points[i].position.dist(p) <= TOL)
                .collect::<Vec<_>>()
        };
        assert_eq!(at(Vec3::Y), vec![0]);
        assert_eq!((x.points[0].kind, x.points[0].hint), (PointKind::Junction, Some(0)));
        assert_eq!(at(-Vec3::Y).len(), 1);
        let meeting = x
            .branches
            .iter()
            .filter(|b| matches!(b.ends, BranchEnds::Open(s, e) if s == 0 || e == 0));
        assert_eq!(meeting.count(), 4, "four half branches meet at the point of the hints");
        // The general case: without the hint, the crossing is a point of its own.
        let without = intersect(&upright, &crossing, &r, &Hints::default());
        assert_eq!(x.points.len(), without.points.len());
    }

    /// The chord of the polylines the UI draws edges with, in mm: half a pixel of a part of about 20 mm shown 1000
    /// pixels wide. The display quality of the session, which lies above this layer.
    const DRAWN_CHORD: f64 = 0.01;

    /// The angle between the tangents at the ends of a chord the UI draws, in rad (about 11°). The display quality of
    /// the session, which lies above this layer.
    const DRAWN_ANGLE: f64 = 0.2;

    /// How many more samples a traced curve may take than the exact curve it approximates. Sampling halves every span
    /// of a curve until its pieces are fine, so the many short pieces of a traced curve cost some samples more than
    /// the few spans of an ellipse (1.2 times as many for the crossed cylinders below); twice as many marks pieces that
    /// wiggle or are far shorter than the curvature asks for (as the least-squares fit of the guide had, with 1.9).
    const TRACED_SAMPLES_FACTOR: f64 = 1.5;

    #[test]
    fn cylinders_of_nearly_equal_radius_are_traced_in_about_as_many_samples_as_their_ellipses() {
        // A part reported as slow: radius 50 about z and 49.995 about x, both 200 long. The closed form of equal radii
        // does not apply; the traced intersection nearly is its two ellipses, and drawing it must not cost much more.
        let r = around(region(100.0), true, true);
        let upright = cylinder(Vec3::ZERO, 50.0);
        let samples = |x: &SurfaceIntersection| -> usize {
            x.branches
                .iter()
                .map(|b| b.curve.sample(b.t0, b.t1, DRAWN_CHORD, Some(DRAWN_ANGLE)).len())
                .sum()
        };
        let equal = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::X), 50.0));
        let exact = intersect(&upright, &equal, &r, &Hints::default());
        assert!(exact.branches.iter().all(|b| matches!(b.curve, Curve::Ellipse(_))));
        let nearly = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::X), 49.995));
        let traced = intersect(&upright, &nearly, &r, &Hints::default());
        consistent(&upright, &nearly, &traced);
        assert_eq!(traced.branches.len(), 2, "the two ellipses part into two closed loops");
        assert!(traced.branches.iter().all(|b| matches!(b.curve, Curve::Nurbs(_))));
        let (exact, traced) = (samples(&exact), samples(&traced));
        assert!(
            traced as f64 <= TRACED_SAMPLES_FACTOR * exact as f64,
            "the traced loops take {traced} samples, the ellipses {exact}"
        );
    }

    #[test]
    fn a_plane_through_the_middle_line_of_a_lofted_tube_meets_it_along_both_rails_whole() {
        // A tube lofted between two whole ellipses about the y axis in z = 0, from y = −40 to y = 50, the first read
        // against its parameter: the plane z = 0 meets it along the rails at the ends of the major axes, u = 0 and
        // u = 0.5, where both sections lie on a boundary of their quarters. With the rail ends as the events of a
        // boolean, each rail is one branch over its whole length; the span of the section read backwards ended at
        // u = 0.5 there, the step width was zero, and tracing stopped half way, misread as a coincidence.
        use pm_geometry::{LoftBlend, LoftSection, LoftSurface, SectionMap};
        let frame = |y: f64, x: Vec3, z: Vec3| Frame::from_axes(Vec3::new(0.0, y, 0.0), x, -Vec3::Z, z);
        let first = Curve::Ellipse(Ellipse::new(frame(-40.0, -Vec3::X, -Vec3::Y), 30.0, 25.0));
        let second = Curve::Ellipse(Ellipse::new(frame(50.0, Vec3::X, Vec3::Y), 26.0, 19.0));
        let tube = Surface::Loft(Arc::new(LoftSurface::new(
            vec![
                LoftSection::new(
                    first,
                    SectionMap::Affine {
                        t_start: TAU,
                        t_end: 0.0,
                    },
                ),
                LoftSection::new(
                    second,
                    SectionMap::Affine {
                        t_start: std::f64::consts::PI,
                        t_end: 3.0 * std::f64::consts::PI,
                    },
                ),
            ],
            LoftBlend::new(&[0.0, 90.0]),
        )));
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(-40.0, -45.0), Vec2::new(40.0, 55.0)),
            uv_b: Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 90.0)),
            space: Box3::new(Vec3::new(-40.0, -45.0, -30.0), Vec3::new(40.0, 55.0, 30.0)),
        };
        let ends = [
            Vec3::new(30.0, -40.0, 0.0),
            Vec3::new(26.0, 50.0, 0.0),
            Vec3::new(-30.0, -40.0, 0.0),
            Vec3::new(-26.0, 50.0, 0.0),
        ];
        let hints = Hints {
            through: ends.to_vec(),
            ..Hints::default()
        };
        let x = plane(Vec3::ZERO, Vec3::Z)
            .intersect(&tube, &region, &hints, TOL)
            .expect("two rails");
        assert_eq!(x.branches.len(), 2, "{x:?}");
        for b in &x.branches {
            let (p, q) = (b.curve.eval(b.t0), b.curve.eval(b.t1));
            let whole = [(0, 1), (2, 3)].iter().any(|&(i, j)| {
                (p.dist(ends[i]) < 1e-6 && q.dist(ends[j]) < 1e-6) || (p.dist(ends[j]) < 1e-6 && q.dist(ends[i]) < 1e-6)
            });
            assert!(whole, "a rail from {p:?} to {q:?}");
        }
    }

    /// The steps of the parameter at which [`a_larger_region_extends_the_same_branch`] compares two branches: dense
    /// enough to see a piece of another curve between them.
    const BRANCH_SAMPLES: usize = 64;

    /// A traced pair of the tests below: the blend of growing radius between a front and a top plane, cut by an oblique
    /// plane (the pair of the comparison of the ways in the tests of tracing), with the region over which they are
    /// asked: u of the blend over the first half of its edge, which cuts the branch off at x = 5 on its way down the
    /// band from x = 4 to 5.8, v over its band; and a larger region about it, which does not.
    fn traced_pair() -> (Surface, Surface, SearchRegion, SearchRegion) {
        let normal = Vec3::new(1.0, 0.4, 0.3).normalized().expect("not zero");
        let (blend, cut) = (growing_blend(), plane(Vec3::new(5.0, 1.0, 9.0), normal));
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(0.0, -2.0), Vec2::new(5.0, 2.0)),
            uv_b: Box2::new(Vec2::new(-10.0, -10.0), Vec2::new(10.0, 10.0)),
            space: Box3::new(Vec3::new(-10.0, -10.0, 0.0), Vec3::new(20.0, 10.0, 20.0)),
        };
        let larger = SearchRegion {
            uv_a: Box2::new(Vec2::new(-4.0, -2.0), Vec2::new(14.0, 2.0)),
            uv_b: Box2::new(Vec2::new(-20.0, -20.0), Vec2::new(20.0, 20.0)),
            space: Box3::new(Vec3::new(-20.0, -20.0, -10.0), Vec3::new(30.0, 20.0, 30.0)),
        };
        (blend, cut, region, larger)
    }

    /// Whether two ways of computing one intersection give the same: as many points, branches, regions and uncertain
    /// regions, of the same kinds, ends and reasons; every point within the linear resolution and its parameters the
    /// same parameters; every branch over the same range, its curve within the linear resolution and its curves in
    /// the parameter planes at the same parameters at [`BRANCH_SAMPLES`] places, its deviation within the linear
    /// resolution; every uncertain region over the same boxes within the linear resolution.
    fn same_intersection(x: &SurfaceIntersection, y: &SurfaceIntersection) -> bool {
        let same_uv = |a: Vec2, b: Vec2| same_parameter(a.x, b.x) && same_parameter(a.y, b.y);
        let near = |a: Vec3, b: Vec3| a.dist(b) <= LINEAR_RESOLUTION;
        let points = x.points.iter().zip(&y.points).all(|(p, q)| {
            (p.kind, p.hint) == (q.kind, q.hint)
                && near(p.position, q.position)
                && same_uv(p.uv_a, q.uv_a)
                && same_uv(p.uv_b, q.uv_b)
        });
        let branches = x.branches.iter().zip(&y.branches).all(|(a, b)| {
            (a.ends, a.contact) == (b.ends, b.contact)
                && same_parameter(a.t0, b.t0)
                && same_parameter(a.t1, b.t1)
                && (a.deviation - b.deviation).abs() <= LINEAR_RESOLUTION
                && (0..=BRANCH_SAMPLES).all(|k| {
                    let t = pm_numerics::part_bound(a.t0, a.t1, BRANCH_SAMPLES, k);
                    near(a.curve.eval(t), b.curve.eval(t))
                        && same_uv(a.pcurve_a.eval(t), b.pcurve_a.eval(t))
                        && same_uv(a.pcurve_b.eval(t), b.pcurve_b.eval(t))
                })
        });
        let same_box2 = |a: Box2, b: Box2| same_uv(a.min, b.min) && same_uv(a.max, b.max);
        let uncertain = x.uncertain.iter().zip(&y.uncertain).all(|(a, b)| {
            a.reason == b.reason
                && same_box2(a.uv_a, b.uv_a)
                && same_box2(a.uv_b, b.uv_b)
                && near(a.space.min, b.space.min)
                && near(a.space.max, b.space.max)
        });
        (x.points.len(), x.branches.len(), x.uncertain.len()) == (y.points.len(), y.branches.len(), y.uncertain.len())
            && x.regions == y.regions
            && points
            && branches
            && uncertain
    }

    #[test]
    fn the_result_does_not_depend_on_earlier_questions() {
        // The same intersection of surfaces built anew, and of surfaces of the same values asked before: evaluated
        // elsewhere, intersected over a larger region, intersected the other way round. The same intersection
        // ([`same_intersection`]).
        let (blend, cut, region, larger) = traced_pair();
        let fresh = intersect(&blend, &cut, &region, &Hints::default());
        let (blend, cut, _, _) = traced_pair();
        for (u, v) in [(-3.0, 1.5), (12.0, -1.0), (5.0, 0.0)] {
            let _ = (blend.eval(u, v), blend.normal(u, v), cut.eval(u, v));
        }
        let _ = intersect(&blend, &cut, &larger, &Hints::default());
        let _ = intersect(&cut, &blend, &larger.swapped(), &Hints::default());
        let again = intersect(&blend, &cut, &region, &Hints::default());
        assert!(same_intersection(&again, &fresh), "{again:?} against {fresh:?}");
    }

    #[test]
    fn a_larger_region_extends_the_same_branch() {
        // The intersection over a region and over a larger one around it: as many branches, and within the region the
        // branch of the larger one runs on that of the smaller within the tolerance and its deviation, the same curve,
        // only longer.
        let (blend, cut, region, larger) = traced_pair();
        let (x, y) = (
            intersect(&blend, &cut, &region, &Hints::default()),
            intersect(&blend, &cut, &larger, &Hints::default()),
        );
        assert_eq!(x.branches.len(), 1, "{x:?}");
        assert_eq!(y.branches.len(), 1, "{y:?}");
        let (small, large) = (&x.branches[0], &y.branches[0]);
        assert!(
            large.t1 - large.t0 > small.t1 - small.t0,
            "longer over the larger region"
        );
        let reach = small.tolerance() + large.tolerance();
        for k in 0..=BRANCH_SAMPLES {
            let t = small.t0 + (small.t1 - small.t0) * k as f64 / BRANCH_SAMPLES as f64;
            let p = small.curve.eval(t);
            let (_, d) = large.curve.project(p, large.t0, large.t1);
            assert!(d <= reach, "{p:?} lies {d} from the branch over the larger region");
        }
        assert_eq!(x.points.len(), y.points.len(), "both end where they leave their region");
    }

    /// The bicubic-by-quadratic Bézier patch z = y² + x³ over x, y ∈ [−1, 1] (x = 2u − 1, y = 2v − 1): the plane z = 0
    /// cuts it in the cusp y² = −x³, two branches y = ±(−x)^{3/2} for x ≤ 0 that meet at the origin, where the patch
    /// touches the plane; for x > 0 the surfaces do not meet.
    fn cusp_patch() -> Surface {
        let knots = |degree: usize| {
            let mut k = vec![0.0; degree + 1];
            k.extend(std::iter::repeat_n(1.0, degree + 1));
            Arc::new(pm_geometry::KnotVector::new(degree, k, false).expect("valid knots"))
        };
        // The Bézier coefficients of x(u) and x(u)³ of degree 3, of y(v) and y(v)² of degree 2.
        let (x, cube) = ([-1.0, -1.0 / 3.0, 1.0 / 3.0, 1.0], [-1.0, 1.0, -1.0, 1.0]);
        let (y, square) = ([-1.0, 0.0, 1.0], [1.0, -1.0, 1.0]);
        let mut points = Vec::new();
        for i in 0..4 {
            for j in 0..3 {
                points.push(Vec3::new(x[i], y[j], cube[i] + square[j]));
            }
        }
        let weights = vec![1.0; points.len()];
        let nurbs = pm_geometry::NurbsSurface::new(knots(3), knots(2), points, weights).expect("a regular surface");
        Surface::Nurbs(Arc::new(nurbs))
    }

    /// How far beyond the end of the data at x = −0.2 the first continuation in
    /// [`a_continuation_where_the_surfaces_part`] reaches along the branch: short of the cusp, about 0.22 away.
    const SHORT_OF_THE_CUSP: f64 = 0.1;

    /// How far beyond the same end the second continuation reaches: well beyond the cusp.
    const BEYOND_THE_CUSP: f64 = 1.0;

    #[test]
    fn a_continuation_where_the_surfaces_part() {
        // F4: the branches of the cusp traced over x ∈ [−0.8, −0.2], each continued beyond its end at x = −0.2 towards
        // the cusp. Short of it the continuation is data of its own on both surfaces (the general case); beyond it the
        // surfaces touch and then part, and the continuation fails with the reason the branch ends there, a singular
        // point, as the blend reports it (`CannotExtend`): no shorter continuation, no failure to converge. Asked with
        // the carriers in either order, the continuation follows the tangent of the data: the same curve, its curves in
        // the parameter planes swapped.
        let (patch, plane) = (cusp_patch(), plane(Vec3::ZERO, Vec3::Z));
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(0.1, 0.0), Vec2::new(0.4, 1.0)),
            uv_b: Box2::new(Vec2::new(-2.0, -2.0), Vec2::new(2.0, 2.0)),
            space: Box3::new(Vec3::new(-1.0, -1.0, -1.0), Vec3::new(1.0, 1.0, 2.0)),
        };
        let x = intersect(&patch, &plane, &region, &Hints::default());
        assert_eq!(x.branches.len(), 2, "{x:?}");
        for branch in &x.branches {
            let carriers = [
                Carrier {
                    surface: &patch,
                    pcurve: branch.pcurve_a.clone(),
                },
                Carrier {
                    surface: &plane,
                    pcurve: branch.pcurve_b.clone(),
                },
            ];
            // The end towards the cusp, and the direction of the parameter there.
            let (from, ahead) = if branch.curve.eval(branch.t1).x > branch.curve.eval(branch.t0).x {
                (branch.t1, 1.0)
            } else {
                (branch.t0, -1.0)
            };
            let short = branch
                .curve
                .continued_on([&carriers[0], &carriers[1]], from, from + ahead * SHORT_OF_THE_CUSP)
                .expect("the branch goes on short of the cusp");
            let end = short.curve.eval(from + ahead * SHORT_OF_THE_CUSP);
            for (k, carrier) in carriers.iter().enumerate() {
                let uv = short.pcurves[k].eval(from + ahead * SHORT_OF_THE_CUSP);
                assert!(carrier.surface.eval(uv.x, uv.y).coincides(end, FIT_ACCURACY));
            }
            assert!(end.x < 0.0, "short of the cusp: {end:?}");
            // The carriers the other way round, against the order in which the branch was traced: the same
            // continuation, its curves in the parameter planes swapped.
            let swapped = branch
                .curve
                .continued_on([&carriers[1], &carriers[0]], from, from + ahead * SHORT_OF_THE_CUSP)
                .expect("the same continuation");
            assert_eq!(swapped.curve, short.curve);
            assert_eq!(swapped.pcurves, [short.pcurves[1].clone(), short.pcurves[0].clone()]);
            let beyond = branch
                .curve
                .continued_on([&carriers[0], &carriers[1]], from, from + ahead * BEYOND_THE_CUSP);
            assert_eq!(beyond.err(), Some(DomainLimit::Singular));
        }
    }

    /// A straight quintic over [0, `length`] along `direction` from `origin`, bounded at both ends where its data end:
    /// a curve that ends, as the data of an edge or a guide without continuation.
    fn bounded_line(origin: Vec3, direction: Vec3, length: f64) -> Curve {
        let points: [Vec3; 6] = std::array::from_fn(|k| origin + direction * (length * k as f64 / 5.0));
        let curve = pm_geometry::NurbsCurve::from_c2_quintics(&[0.0, length], &[points], None)
            .expect("regular")
            .bounded([DomainLimit::EndOfData; 2]);
        Curve::Nurbs(Arc::new(curve))
    }

    /// The branch of `a` and `b` over `region` (one), continued from its end at the larger x, y or z of `ahead` by
    /// `beyond` in its parameter towards that side; with the marching steps the continuation took.
    fn continued_beyond(
        a: &Surface,
        b: &Surface,
        region: &SearchRegion,
        ahead: Vec3,
        beyond: f64,
    ) -> (Result<pm_geometry::CurveContinuation, DomainLimit>, u64) {
        let x = intersect(a, b, region, &Hints::default());
        let [branch] = x.branches.as_slice() else {
            panic!("one branch, got {x:?}")
        };
        let carriers = [
            Carrier {
                surface: a,
                pcurve: branch.pcurve_a.clone(),
            },
            Carrier {
                surface: b,
                pcurve: branch.pcurve_b.clone(),
            },
        ];
        let (from, sign) = if (branch.curve.eval(branch.t1) - branch.curve.eval(branch.t0)).dot(ahead) > 0.0 {
            (branch.t1, 1.0)
        } else {
            (branch.t0, -1.0)
        };
        let (result, record) = pm_trace::Trace::record(
            pm_trace::TraceLevel::Spans,
            "Test".to_string(),
            pm_trace::monotonic_clock,
            || {
                branch
                    .curve
                    .continued_on([&carriers[0], &carriers[1]], from, from + sign * beyond)
            },
        );
        let steps = record.expect("recorded").counters.get(pm_trace::Counter::MarchingSteps);
        (result, steps)
    }

    /// The marching steps a continuation of a few millimetres up to the end of a surface may take: the steps of the
    /// march grow over a straight branch, and a handful reach the end; far below what 5 ms of tracing costs (a step
    /// takes some microseconds). The budget of the time of F3 as a counter.
    const CONTINUATION_TO_THE_END_STEPS: u64 = 64;

    /// The round of radius 2 of the box edge along x (front y = 0, top z = 10), its edge data of a straight line over
    /// [0, 10] that end there without continuation, so that the course of the edge and the data of the surface end at
    /// u = 10; with the plane y = 1.5, which cuts it lengthwise, and the region of their branch over u in [0, 8].
    fn round_ending_at_ten_and_its_cut() -> (Surface, Surface, SearchRegion) {
        let front = plane(Vec3::ZERO, -Vec3::Y);
        let top = crate::surface_test_support::box_top();
        let edge = bounded_line(Vec3::new(0.0, 0.0, 10.0), Vec3::X, 10.0);
        let at = |s: &Surface, p: Vec3| s.uv_of(p, Vec2::ZERO).expect("an analytic support");
        let start = edge.eval(0.0);
        let round = Surface::Blend(Arc::new(
            pm_geometry::BlendSurface::new(
                pm_geometry::BlendSupport::Surface(front.clone(), pm_geometry::NormalSide::Negative),
                pm_geometry::BlendSupport::Surface(top.clone(), pm_geometry::NormalSide::Negative),
                Arc::new(pm_geometry::BlendSection::circular(pm_geometry::Law::Constant(2.0))),
                edge,
                0.0,
                10.0,
                pm_geometry::BlendStart::Edge([at(&front, start), at(&top, start)]),
            )
            .expect("a cross section everywhere"),
        ));
        let cut = plane(Vec3::new(0.0, 1.5, 0.0), Vec3::Y);
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(0.0, -1.0), Vec2::new(8.0, 1.0)),
            uv_b: Box2::new(Vec2::new(-20.0, -20.0), Vec2::new(20.0, 20.0)),
            space: Box3::new(Vec3::new(-20.0, -20.0, -20.0), Vec3::new(20.0, 20.0, 20.0)),
        };
        (round, cut, region)
    }

    #[test]
    fn a_continuation_beyond_the_end_of_the_data_of_a_blend_surface_ends_there() {
        // F3, the blend: the branch of the round that ends at u = 10 and its cut over u in [0, 8], continued by 4
        // beyond its end, reaches the end of the surface and fails with its reason: no point beyond, no failure to
        // converge.
        let (round, cut, region) = round_ending_at_ten_and_its_cut();
        // Short of the end the continuation is data of its own: the end that stops it is that of the surface.
        let (short, _) = continued_beyond(&round, &cut, &region, Vec3::X, 1.0);
        assert!(short.is_ok(), "{short:?}");
        let (continued, steps) = continued_beyond(&round, &cut, &region, Vec3::X, 4.0);
        assert_eq!(continued.err(), Some(DomainLimit::EndOfData));
        assert!(
            steps > 0 && steps <= CONTINUATION_TO_THE_END_STEPS,
            "{steps} marching steps"
        );
    }

    #[test]
    fn a_blend_along_an_edge_whose_continuation_runs_into_the_end_of_a_surface_ends_there_with_its_reason() {
        // F3 for what an operation builds along such an edge: the branch of the round that ends at u = 10 and its cut
        // over u in [0, 8] is an edge whose data end there, continued by the intersection as the operation holds it
        // for every blend along the edge. The round of radius 0.3 of that edge (inside the rounded box, on the side of
        // the cut towards the front) over the edge without 1 at each end, asked for a window 6 beyond the end of the
        // data at x = 8, takes the continuation over its first chunk, 1.5 beyond, up to x = 8.5; its second chunk
        // would reach x = 11.5, past the end of the round, where the continuation fails. The data of the blend end at
        // the first chunk with the reason of the round (EndOfData), which the blend reports as CannotExtend with that
        // limit: not NoSection, not the window, not the end of the data of the edge.
        use pm_geometry::{
            BLEND_FIRST_CHUNK_DIVISOR, BlendSection, BlendStart, BlendSupport, BlendSurface, Continuation, Law,
            NormalSide, SurfaceSide,
        };
        let (round, cut, region) = round_ending_at_ten_and_its_cut();
        let x = intersect(&round, &cut, &region, &Hints::default());
        let [branch] = x.branches.as_slice() else {
            panic!("one branch, got {x:?}")
        };
        // The end of the data towards the end of the round, at growing x, and the side of the parameter there.
        let ahead = (branch.curve.eval(branch.t1) - branch.curve.eval(branch.t0)).x > 0.0;
        let (end, side, sign) = if ahead {
            (1, SurfaceSide::UMax, 1.0)
        } else {
            (0, SurfaceSide::UMin, -1.0)
        };
        let from = if ahead { branch.t1 } else { branch.t0 };
        let continuation = || {
            crate::IntersectionContinuation::new(
                branch.curve.clone(),
                [
                    (round.clone(), branch.pcurve_a.clone()),
                    (cut.clone(), branch.pcurve_b.clone()),
                ],
            )
        };
        // The continuation itself: short of the end of the round data of its own, past it the reason of the round.
        assert!(continuation().beyond(None, end, from + sign).is_ok());
        assert_eq!(
            continuation().beyond(None, end, from + sign * 4.0).err(),
            Some(DomainLimit::EndOfData)
        );
        let (t0, t1) = (branch.t0 + 1.0, branch.t1 - 1.0);
        let window = if ahead { (t0, from + 6.0) } else { (from - 6.0, t1) };
        let blend_up_to_window = |continued: bool| {
            let blend = BlendSurface::new_continued(
                BlendSupport::Surface(cut.clone(), NormalSide::Negative),
                BlendSupport::Surface(round.clone(), NormalSide::Negative),
                Arc::new(BlendSection::circular(Law::Constant(0.3))),
                branch.curve.clone(),
                (t0, t1),
                BlendStart::Edge([branch.pcurve_b.eval(t0), branch.pcurve_a.eval(t0)]),
                continued.then(|| Arc::new(continuation()) as Arc<dyn Continuation>),
            )
            .expect("a ball of radius 0.3 fits between the cut and the round along the edge");
            let d = blend
                .extended(window.0, window.1)
                .domain(Box2::new(Vec2::new(window.0, -1.0), Vec2::new(window.1, 1.0)));
            let reached = if ahead { d.range.max.x } else { d.range.min.x };
            (reached, d.limit(side))
        };
        let first_chunk = if ahead { t1 } else { t0 } + sign * (t1 - t0) / BLEND_FIRST_CHUNK_DIVISOR;
        let (reached, limit) = blend_up_to_window(true);
        assert_eq!(limit, Some(DomainLimit::EndOfData));
        assert!(
            pm_numerics::same_parameter(reached, first_chunk),
            "{reached} against {first_chunk}"
        );
        // Without the continuation the data of the blend end where those of the edge end, for the same reason: the
        // continuation is what carries the blend beyond them.
        let (bare, limit) = blend_up_to_window(false);
        assert_eq!(limit, Some(DomainLimit::EndOfData));
        assert!(pm_numerics::same_parameter(bare, from), "{bare} against {from}");
    }

    #[test]
    fn a_continuation_beyond_the_end_of_the_spine_of_a_sweep_ends_there() {
        // F3, the guide: the vertical line through the origin swept along a spine of data along y over [0, 10] that
        // ends there, the plane x = 0 over v in [0, 10]. The plane z = 1 + y/10 cuts it in a line along v; the branch
        // over v in [0, 8], continued by 4 beyond its end, reaches the end of the spine and fails with its reason.
        let spine = bounded_line(Vec3::ZERO, Vec3::Y, 10.0);
        let profile = Curve::Line(pm_geometry::Line::new(Vec3::ZERO, Vec3::Z));
        let sweep = Surface::Sweep(Arc::new(pm_geometry::SweepSurface::new(
            profile,
            spine,
            Vec3::X,
            0.0,
            pm_geometry::Twist::Rate(0.0),
        )));
        let cut = plane(
            Vec3::new(0.0, 0.0, 1.0),
            Vec3::new(0.0, -0.1, 1.0).normalized().expect("not zero"),
        );
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(-5.0, 0.0), Vec2::new(5.0, 8.0)),
            uv_b: Box2::new(Vec2::new(-20.0, -20.0), Vec2::new(20.0, 20.0)),
            space: Box3::new(Vec3::new(-20.0, -20.0, -20.0), Vec3::new(20.0, 20.0, 20.0)),
        };
        // Short of the end the continuation is data of its own: the end that stops it is that of the surface.
        let (short, _) = continued_beyond(&sweep, &cut, &region, Vec3::Y, 1.0);
        assert!(short.is_ok(), "{short:?}");
        let (continued, steps) = continued_beyond(&sweep, &cut, &region, Vec3::Y, 4.0);
        assert_eq!(continued.err(), Some(DomainLimit::EndOfData));
        assert!(
            steps > 0 && steps <= CONTINUATION_TO_THE_END_STEPS,
            "{steps} marching steps"
        );
    }

    #[test]
    fn the_data_of_a_branch_on_a_plane_lie_in_it_and_have_their_exact_image() {
        // The intersection curve was a type of its own, which no plane held; its data are a NURBS curve whose control
        // points lie on the plane where the branch does, so the curve has its image in the plane exactly, as any
        // NURBS curve in a plane. The general case: the image lies on the curve of the branch in the plane of the
        // intersection within the accuracy of the data.
        let (blend, cut, region, _) = traced_pair();
        let x = intersect(&blend, &cut, &region, &Hints::default());
        let Surface::Plane(plane) = &cut else {
            unreachable!("the cut of the pair is a plane")
        };
        for branch in &x.branches {
            assert!(matches!(branch.curve, Curve::Nurbs(_)), "data");
            let (image, shift) = branch
                .curve
                .in_plane(plane, branch.t0, branch.t1)
                .expect("the data lie in the plane");
            assert!(matches!(image, PCurve::Nurbs2(_)), "the exact image of a NURBS curve");
            assert!(shift <= LINEAR_RESOLUTION, "the points move onto the plane by {shift}");
            for k in 0..=BRANCH_SAMPLES {
                let t = branch.t0 + (branch.t1 - branch.t0) * k as f64 / BRANCH_SAMPLES as f64;
                let (exact, traced) = (image.eval(t), branch.pcurve_b.eval(t));
                assert!(
                    plane
                        .eval(exact.x, exact.y)
                        .coincides(branch.curve.eval(t), LINEAR_RESOLUTION)
                );
                assert!(
                    (exact - traced).length() <= FIT_ACCURACY,
                    "{t}: {exact:?} against {traced:?}"
                );
            }
        }
    }

    /// A round wire of radius 1 swept along the helix of radius 4 about z from (4, 0, 0), rising 6 per turn over two
    /// turns, its circle in the plane y = 0 through the axis starting at its point farthest from the axis, and the image
    /// of the sweep in that plane: both sweep surfaces, and the ring where both start as a closed branch of them with
    /// the contact `contact`. The sides stand at a right angle on the plane where the tangent of the ring runs along
    /// the axis, at its start and its middle: there the surfaces touch, everywhere else on the ring they cross.
    fn wire_and_image(contact: Contact) -> (Surface, Surface, IntersectionBranch) {
        let axis = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
        let spine = Curve::Surface(Arc::new(pm_geometry::SurfaceCurve::helix(
            &axis, 4.0, 12.0, 2.0, false, 0.0,
        )));
        let centre = Vec3::new(4.0, 0.0, 0.0);
        let ring = Curve::Circle(pm_geometry::Circle::new(
            Frame::new(centre, Vec3::Y, Vec3::X).expect("a frame"),
            1.0,
        ));
        let sweep = Surface::Sweep(Arc::new(pm_geometry::SweepSurface::new(
            ring.clone(),
            spine,
            Vec3::Z,
            0.0,
            pm_geometry::Twist::Rate(0.0),
        )));
        let image = sweep
            .similar(&pm_numerics::Transform::from_reflection(Vec3::ZERO, Vec3::Y))
            .expect("a mirror image");
        // The image runs along the ring as the sweep does, or against it where the mirror turned its profile.
        let along = image.eval(1.0, 0.0).coincides(ring.eval(1.0), LINEAR_RESOLUTION);
        let on_image = if along { Vec2::X } else { -Vec2::X };
        let branch = IntersectionBranch {
            curve: ring,
            pcurve_a: PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X)),
            pcurve_b: PCurve::Line2(Line2::new(Vec2::ZERO, on_image)),
            t0: 0.0,
            t1: TAU,
            ends: BranchEnds::Closed,
            contact,
            deviation: 0.0,
        };
        (sweep, image, branch)
    }

    #[test]
    fn surfaces_cross_along_a_curve_where_they_cut_across_at_one_of_its_samples_even_if_not_at_its_ends_or_middle() {
        let (sweep, image, ring) = wire_and_image(Contact::Transversal);
        let pcurves = [&ring.pcurve_a, &ring.pcurve_b];
        let sine = |t: f64| {
            let (ua, ub) = (ring.pcurve_a.eval(t), ring.pcurve_b.eval(t));
            sweep.normal(ua.x, ua.y).cross(image.normal(ub.x, ub.y)).length()
        };
        // The start, the middle and the end of the ring are the places where the surfaces touch.
        for touch in [0.0, TAU / 2.0, TAU] {
            assert!(sine(touch) < 1e-9, "the surfaces touch at {touch}: {}", sine(touch));
        }
        let at = sweep
            .crossing_along(&image, &ring.curve, pcurves, ring.t0, ring.t1)
            .expect("the surfaces cross along the ring");
        assert!(sine(at) > ANGULAR_RESOLUTION, "they cut across at {at}: {}", sine(at));
    }

    #[test]
    fn a_known_arc_from_touch_to_touch_covers_no_part_of_the_branch_that_crosses_it_there() {
        // The cylinders of radius 1 about z and x meet in the ellipses in the planes z = ±x, which cross at (0, ±1, 0),
        // where the surfaces touch. A half of the first one from one such point to the other is known. One of these
        // points is the nearest place of the half to many points beyond it, also to the middles of the other half and
        // of the halves of the other ellipse, and the angle of the surfaces there bounds nothing: these are branches of
        // their own nevertheless.
        let upright = cylinder(Vec3::ZERO, 1.0);
        let crossing = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::X), 1.0));
        let r = around(region(5.0), true, true);
        let all = intersect(&upright, &crossing, &r, &Hints::default());
        let in_plane = |br: &IntersectionBranch, sign: f64| {
            let p = br.curve.eval((br.t0 + br.t1) / 2.0);
            (p.z - sign * p.x).abs() < TOL
        };
        let half = all
            .branches
            .iter()
            .find(|br| in_plane(br, 1.0))
            .expect("the first ellipse");
        let known = IntersectionBranch {
            ends: BranchEnds::Open(0, 1),
            ..half.clone()
        };
        let hints = Hints {
            through: vec![known.curve.eval(known.t0), known.curve.eval(known.t1)],
            known: vec![known.clone()],
            ..Hints::default()
        };
        let x = intersect(&upright, &crossing, &r, &hints);
        let turned = |sign: f64| {
            let of = x.branches.iter().filter(|br| in_plane(br, sign));
            of.map(|br| br.t1 - br.t0).sum::<f64>()
        };
        for (sign, ellipse) in [(1.0, "the first ellipse once"), (-1.0, "the other ellipse whole")] {
            assert!((turned(sign) - TAU).abs() < TOL, "{ellipse}: {}", turned(sign));
        }
        assert!(x.branches.contains(&known));
    }

    #[test]
    fn a_closed_known_branch_covers_no_branch_beside_it_where_the_surfaces_touch_at_its_middle() {
        // The ring crosses at most places, so the zone of the crossing is that of a few tolerances there, though at its
        // middle, where the surfaces touch, it has no bound. A branch beside the ring is no piece of it.
        let (sweep, image, ring) = wire_and_image(Contact::Transversal);
        let apart = Raw::exact(
            Curve::Line(Line::new(Vec3::new(-3.0, 0.0, 6.0), Vec3::X)),
            PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X)),
            PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X)),
            (0.0, 6.0),
            false,
            Contact::Transversal,
        );
        assert_eq!(
            uncovered((&sweep, &image), &apart, std::slice::from_ref(&ring), None, TOL),
            vec![(0.0, 6.0, false)]
        );
        let loop_apart = Raw::exact(
            Curve::Circle(pm_geometry::Circle::new(
                Frame::new(Vec3::new(-4.0, 0.0, 3.0), Vec3::Y, Vec3::X).expect("a frame"),
                1.0,
            )),
            PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X)),
            PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X)),
            (0.0, TAU),
            true,
            Contact::Transversal,
        );
        assert_eq!(
            uncovered(
                (&sweep, &image),
                &loop_apart,
                std::slice::from_ref(&ring),
                Some(TAU),
                TOL
            ),
            vec![(0.0, TAU, true)]
        );
        // The ring found again is the ring.
        let again = Raw::exact(
            ring.curve.clone(),
            ring.pcurve_a.clone(),
            ring.pcurve_b.clone(),
            (0.0, TAU),
            true,
            Contact::Transversal,
        );
        assert_eq!(
            uncovered((&sweep, &image), &again, std::slice::from_ref(&ring), Some(TAU), TOL),
            vec![]
        );
    }

    #[test]
    fn a_touch_lies_on_a_known_crossing_within_the_tolerance_also_where_the_crossing_touches() {
        // At the start of the ring the surfaces touch, and the zone of the crossing there has no bound: a touch that
        // leads off the ring from there (as the touch along the crest of the gap does) is no piece of it, a touch along
        // the ring is.
        let (sweep, image, ring) = wire_and_image(Contact::Transversal);
        let off = Raw::exact(
            Curve::Line(Line::new(ring.curve.eval(0.0), Vec3::X)),
            PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X)),
            PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X)),
            (0.0, 0.1),
            false,
            Contact::Tangential,
        );
        assert_eq!(
            uncovered((&sweep, &image), &off, std::slice::from_ref(&ring), None, TOL),
            vec![(0.0, 0.1, false)]
        );
        let along = Raw::exact(
            ring.curve.clone(),
            ring.pcurve_a.clone(),
            ring.pcurve_b.clone(),
            (0.0, 0.02),
            false,
            Contact::Tangential,
        );
        assert_eq!(
            uncovered((&sweep, &image), &along, std::slice::from_ref(&ring), None, TOL),
            vec![]
        );
    }
}
