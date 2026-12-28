//! The new geometry of an edge of a skin ([`edge_plan`]) and the part of it between its new vertices ([`new_range`]).

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{BisectorCurve, BranchEnds, BranchGuess, LiftedCurve, PROJECTION_TARGET, PointKind};
use pm_geometry::{
    Carrier, Circle, Curve, CurveEval, Line, PCurve, PCurveEval, ParameterAxis, Surface, SurfaceCurve, SurfaceEval,
};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Comparison, FIT_ACCURACY, LINEAR_RESOLUTION, Minimum, Range, SolveError, Transform, Vec2,
    Vec3, clamp_exact, classify, compare_exact, compare_parameters, crossing_zone, exceeds_local_tolerance,
    floored_tolerance, larger_exact, larger_tolerance, part_bound, same_parameter,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{Direction, EdgeRef, FaceId, LaneId, LaneRef, VertexId, VertexRef};
use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::sync::Arc;

use super::beside::{Beside, Reaching};
use super::drawn::drawn_region;
use super::gap::Gaps;
use super::kind::{EdgeKind, open_sine, parted_by};
use super::needed::search_region;
use super::plan::{EdgePlan, FacePlan, Image, VertexPlan};
use super::{EDGE_PLACES, SkinError};

/// The image of the curve `curve` of an edge over [t0, t1] on the image `plan` of one of its faces, whose surface is
/// `base`: the curve with the parameter of the old one whose point at t is the image of the point of the old curve,
/// with how far it lies from that. The general case is the curve on the offset with the carried curve `on_offset` in
/// its parameter plane ([`FacePlan::carried`]), which closes with the period of the old curve where that has one and
/// `on_offset` repeats with it. Special cases, each measured against it at [`EDGE_PLACES`] parts and taken only where
/// it lies within the linear resolution of it:
///
/// | Old curve | Image |
/// |---|---|
/// | any, on a plane offset with its own parameters | the curve moved with the plane |
/// | a line | the line through the image of a point with the same direction: a ruling of a cylinder or a cone |
/// | a circle | the circle about the same axis through the image of a point: a circle around a surface of revolution |
///
/// Where the image is the identity nothing moves, and the image is the curve itself.
///
/// # Cost
/// One evaluation of the curve and of the offset per place; O(1) on a plane offset with its own parameters and for
/// the identity.
pub(super) fn image(
    curve: &Curve,
    (t0, t1): (f64, f64),
    base: &Surface,
    plan: &FacePlan,
    on_offset: &PCurve,
) -> (Curve, f64) {
    if plan.identity {
        return (curve.clone(), 0.0);
    }
    if let (Surface::Plane(plane), true) = (base, plan.on_own) {
        let by = Transform::from_translation(plane.normal(0.0, 0.0) * plan.signed);
        return (curve.transformed(&by), 0.0);
    }
    let exact = |t: f64| {
        let uv = on_offset.eval(t);
        plan.surface.eval(uv.x, uv.y)
    };
    let candidate = match curve {
        Curve::Line(line) => {
            let moved = exact(t0) - line.eval(t0);
            Some(Curve::Line(Line::new(line.origin() + moved, line.direction())))
        }
        Curve::Circle(circle) => {
            // The image of a point of the circle, in the frame of the circle: along the axis the centre moves, away
            // from the axis the radius grows.
            let frame = circle.frame();
            let from_centre = exact(t0) - frame.origin();
            let along = from_centre.dot(frame.z());
            let radius = (from_centre - frame.z() * along).length();
            let centre = Transform::from_translation(frame.z() * along);
            (compare_exact(
                radius,
                LINEAR_RESOLUTION,
                "a radius against the smallest length: a circle below it is none",
            ) == Ordering::Greater)
                .then(|| Curve::Circle(Circle::new(frame.transformed(&centre), radius)))
        }
        Curve::Ellipse(_) | Curve::Nurbs(_) | Curve::Surface(_) => None,
    };
    let general = || {
        // The image has the parameter of the old curve and closes where that does: with the period of the old curve,
        // after which its curve in the parameter plane repeats. The winding of that curve is a whole number of periods
        // of the surface only up to its rounding, which tells no closure.
        let closes = curve
            .period()
            .filter(|&period| on_offset.repeat().is_some_and(|repeat| same_parameter(repeat, period)));
        let on = match closes {
            Some(period) => SurfaceCurve::closing(plan.surface.clone(), on_offset.clone(), period),
            None => SurfaceCurve::new(plan.surface.clone(), on_offset.clone()),
        };
        (Curve::Surface(Arc::new(on)), 0.0)
    };
    let Some(candidate) = candidate else {
        return general();
    };
    let mut deviation = 0.0;
    for k in 0..=EDGE_PLACES {
        let t = part_bound(t0, t1, EDGE_PLACES, k);
        deviation = larger_exact(
            deviation,
            candidate.eval(t).dist(exact(t)),
            "distances of a candidate from the curve on the offset, the largest of which is its deviation",
        );
    }
    match compare_exact(
        deviation,
        LINEAR_RESOLUTION,
        "the deviation of a special case against the resolution it has to meet: at it, it has met it",
    ) {
        Ordering::Less | Ordering::Equal => (candidate, deviation),
        Ordering::Greater => general(),
    }
}

/// The curve in the parameter plane of the offset of `plan` through the feet of the points of `curve` over `range`,
/// each sought from the place of `near` at the same parameter, which also unrolls a periodic direction as `near` does:
/// a curve of the face beside the image of the curve. With the largest distance of the curve from it in space, which
/// holds the distance of the curve from the offset and the error of the fit. A point that lies beyond the region of
/// the plan by no more than the accuracy of a fit ([`FIT_ACCURACY`]) has its place on the rim of the region: the end of
/// a curve beside the end of a band, where the offset ends and the curve goes on by the rounding of a solve. The bend
/// of the feet where they come to the rim is then one the fit does not see. The special case of a curve on the offset
/// is `near` itself, which the caller keeps where it holds the curve within the linear resolution ([`held_on`]). On a
/// ring edge (`ring`) it repeats after the range, moving on by as much as `near` does over it.
///
/// # Preconditions
/// On a ring edge `range` is a period of the curve, and `near` repeats after it.
///
/// # Returns
/// None where a foot is not found, lies farther beyond the region, or the fit does not reach its accuracy.
///
/// # Cost
/// That of the fit ([`Surface::fit_pcurve`]) with a foot per place, and the measurement of the curve against it.
pub(super) fn feet_of(
    curve: &Curve,
    range: (f64, f64),
    ring: bool,
    plan: &FacePlan,
    near: &PCurve,
) -> Option<(PCurve, f64)> {
    let pcurve = feet_along(|t| Some(curve.eval(t)), range, ring, plan, near)?;
    let off = curve.deviation_on_surface(&plan.surface, &pcurve, range.0, range.1);
    Some((pcurve, off))
}

/// The curve of [`feet_of`] through the feet of the points `point` gives over `range`, without its distance from them.
///
/// # Returns
/// None where there is no point or no foot, or the fit does not reach its accuracy.
///
/// # Cost
/// That of the fit with a point and a foot per place.
fn feet_along(
    point: impl Fn(f64) -> Option<Vec3>,
    range: (f64, f64),
    ring: bool,
    plan: &FacePlan,
    near: &PCurve,
) -> Option<PCurve> {
    let surface = &plan.surface;
    let winding = ring.then(|| {
        near.repeat_shift()
            .unwrap_or_else(|| near.eval(range.1) - near.eval(range.0))
    });
    // Beyond the end of its data the curve near gives the place at that end.
    let given = near.domain(f64::NEG_INFINITY, f64::INFINITY).range?;
    let held = |t: f64| {
        clamp_exact(
            t,
            given.lo(),
            given.hi(),
            "a parameter against the ends of a curve, at which a foot is sought from the end",
        )
    };
    let exact = |t: f64| {
        let point = point(t).ok_or(SolveError::Unheld)?;
        let found = surface.foot_within(point, near.eval(held(t)), plan.region, PROJECTION_TARGET)?;
        let uv = found.point();
        match found {
            Minimum::Stationary(_) => Ok(uv),
            Minimum::OnBounds(_) => {
                let beyond = (point - surface.eval(uv.x, uv.y)).perpendicular_to(surface.normal(uv.x, uv.y));
                match classify(beyond.length(), FIT_ACCURACY) {
                    Comparison::Less | Comparison::Within => Ok(uv),
                    Comparison::Greater => Err(SolveError::Beyond),
                }
            }
        }
    };
    let (pcurve, _) = surface.fit_pcurve(vec![range.0, range.1], winding, exact).ok()?;
    Some(pcurve)
}

/// The new geometry of the edge of `along` where it is the curve between its two images ([`EdgeKind::Bisector`]): the
/// curve on the offset of the first face through the feet of the points between the images, with the parameters of the
/// old edge, and on that of the second face the curve of its feet. It runs over the edge and on to `ends`, the points
/// it may end at beside it. Its tolerance holds how far it lies from both offsets.
///
/// # Preconditions
/// `lanes` are the two lanes of the edge in the faces `faces` (`index` by their IDs), each offset on its own surface by
/// one distance.
///
/// # Errors
/// [`SkinError::EdgeLost`] where a point between the images has no foot on an offset, or a fit does not reach its
/// accuracy.
///
/// # Cost
/// Two fits, a foot per place, one foot on the curve between the images per point of `ends`, and the measurement of the
/// curve against the second offset.
fn bisector_plan(
    along: Reaching<'_, '_>,
    lanes: &[LaneRef<'_>],
    index: &BTreeMap<FaceId, usize>,
    faces: &[(FaceId, FacePlan)],
    ends: &[Vec3],
) -> Result<EdgePlan, SkinError> {
    let edge = along.edge;
    let lost = SkinError::EdgeLost(edge.id());
    let &[first, second] = lanes else {
        unreachable!("an edge between two images has a lane on each of its two faces");
    };
    let plans = [first, second].map(|lane| &faces[index[&lane.face().id()]].1);
    let near = [(first, plans[0]), (second, plans[1])].map(|(lane, plan)| plan.carried(along.pcurve(lane)));
    let lifted = |lane: LaneRef<'_>, plan: &FacePlan| (along.pcurve(lane).clone(), plan.signed);
    let sides = [lifted(first, plans[0]), lifted(second, plans[1])];
    let [on_first, on_second] = [first, second].map(|lane| lane.face().surface());
    let [(pcurve_a, lift_a), (pcurve_b, lift_b)] = sides;
    let between = BisectorCurve::between([
        LiftedCurve {
            carrier: Carrier {
                surface: on_first,
                pcurve: pcurve_a,
            },
            lift: lift_a,
        },
        LiftedCurve {
            carrier: Carrier {
                surface: on_second,
                pcurve: pcurve_b,
            },
            lift: lift_b,
        },
    ]);
    let old = (edge.t0(), edge.t1());
    let ring = edge.is_ring();
    let mut range = Range::new(old.0, old.1);
    if !ring {
        for &point in ends {
            let from = if compare_exact(
                edge.curve().eval(old.0).dist(point),
                edge.curve().eval(old.1).dist(point),
                "distances of a point from the two ends of an edge, the nearer of which it is sought from; a tie is either",
            ) == Ordering::Less
            {
                old.0
            } else {
                old.1
            };
            let (t, _) = between.foot_of(point, from).map_err(|_| lost)?;
            range = Range::hull([range.lo(), range.hi(), t]).ok_or(lost)?;
        }
    }
    let over = (range.lo(), range.hi());
    let open = open_sine(parted_by(edge));
    let point = |t: f64| between.crossing(t, open).map(|(point, _)| point);
    let on_a = feet_along(point, over, ring, plans[0], &near[0]).ok_or(lost)?;
    let surface = plans[0].surface.clone();
    let curve = Curve::Surface(Arc::new(if ring {
        SurfaceCurve::closing(surface, on_a.clone(), old.1 - old.0)
    } else {
        SurfaceCurve::new(surface, on_a.clone())
    }));
    let (on_b, off) = feet_of(&curve, over, ring, plans[1], &near[1]).ok_or(lost)?;
    let deviation = larger_tolerance(off, larger_tolerance(plans[0].deviation, plans[1].deviation));
    Ok(EdgePlan {
        curve,
        at: [old.0, old.1],
        lanes: vec![(first.id(), on_a), (second.id(), on_b)],
        reversed: false,
        span: Some(over),
        around: None,
        verify_trim: false,
        tol: floored_tolerance(larger_tolerance(edge.tolerance(), deviation)),
    })
}

/// The curve in the parameter plane of the offset of `plan` that holds `curve`, a curve on that offset within the
/// tolerances, over `range`, with the largest distance of `curve` from it in space: `beside`, a curve beside it with
/// its parameter, where that holds it within the linear resolution, the special case, and otherwise the curve of its
/// feet ([`feet_of`], with `ring` as there).
///
/// # Preconditions
/// Those of [`feet_of`], with `beside` for `near`.
///
/// # Returns
/// None where the feet give no curve.
///
/// # Cost
/// The measurement of the curve against `beside`, and that of [`feet_of`] where it holds it not.
pub(super) fn held_on(
    curve: &Curve,
    range: (f64, f64),
    ring: bool,
    plan: &FacePlan,
    beside: PCurve,
) -> Option<(PCurve, f64)> {
    let off = curve.deviation_on_surface(&plan.surface, &beside, range.0, range.1);
    match classify(off, LINEAR_RESOLUTION) {
        Comparison::Less | Comparison::Within => Some((beside, off)),
        Comparison::Greater => feet_of(curve, range, ring, plan, &beside),
    }
}

/// The longer of two distances, as a lever: how far the image of either face moves a point.
pub(super) fn lever(da: f64, db: f64) -> f64 {
    larger_exact(
        da.abs(),
        db.abs(),
        "lengths, the longer of which is how far a point moves; a tie is either",
    )
}

/// The direction of a sharp edge at a point of its new curve: along the crossing of the images of its two faces
/// there, the product of their normals `images`, in the sense in which the old tangent `old` of the edge runs along
/// the product of the normals `before` of the two faces at a place of the edge (all normals in the order of its
/// lanes, each on the side its face faces). An edge keeps the side of each of its faces it runs on and stays as
/// convex as it was, so that sense is the same before and after, whatever the angle by which an image turns the edge
/// against where it was (the walls of a slot turned in its plate by half a turn: the new edge runs against the old).
/// For images that are offsets of the faces it is the old direction.
///
/// None where the normals of the faces at the place, or those of the images, tell no crossing (they agree within the
/// angular resolution), or the old tangent has no direction or runs across the product of the normals of its faces.
///
/// # Cost
/// Two cross products.
fn kept_direction(old: Vec3, before: [Vec3; 2], images: [Vec3; 2]) -> Option<Vec3> {
    if before[0].is_parallel_within(before[1], 1.0, ANGULAR_RESOLUTION)
        || images[0].is_parallel_within(images[1], 1.0, ANGULAR_RESOLUTION)
    {
        return None;
    }
    let was = before[0].cross(before[1]).normalized()?;
    let now = images[0].cross(images[1]).normalized()?;
    match old.normalized()?.side_within(was, 1.0, ANGULAR_RESOLUTION) {
        Comparison::Greater => Some(now),
        Comparison::Less => Some(-now),
        Comparison::Within => None,
    }
}

/// The points of the new curve of an edge that are known before it; empty where the kind of the edge has none.
#[derive(Clone, Copy, Default)]
pub(super) struct KnownPoints<'a> {
    /// Beside the places of a sharp edge or on the curve between two images ([`beside`](super::beside::beside),
    /// [`on_bisector`](super::beside::on_bisector)).
    pub(super) places: &'a [Option<Beside>],
    /// Beside the places of the edge a face of two edges draws into a sharp one
    /// ([`drawn_beside`](super::drawn::drawn_beside)).
    pub(super) drawn: &'a [Option<Beside>],
    /// The points the ends of the curve between two images may end at.
    pub(super) ends: &'a [Vec3],
}

/// The new edges [`edge_plan`] gives, and whether the search for them ended too early.
pub(super) struct PlannedEdge {
    /// The new edges by their images.
    pub(super) edges: Vec<(Image, EdgePlan)>,
    /// Per lane whether the followed curve left the region of the offset of its face ([`FacePlan::region`]) short of an
    /// end of the edge, where the surface goes on and the offsets meet beside every place of the edge: the region was
    /// too small. Never where the surface ends.
    pub(super) leaves: [bool; 2],
}

impl PlannedEdge {
    /// The edges `edges`, followed as far as they go.
    fn of(edges: Vec<(Image, EdgePlan)>) -> PlannedEdge {
        PlannedEdge {
            edges,
            leaves: [false; 2],
        }
    }
}

/// Whether `uv` lies on the border of `region` or beyond it, within the resolution of the parameters.
fn on_border(uv: Vec2, region: Box2) -> bool {
    let axis = |t: f64, lo: f64, hi: f64| {
        compare_parameters(t, lo) != Comparison::Greater || compare_parameters(t, hi) != Comparison::Less
    };
    axis(uv.x, region.min.x, region.max.x) || axis(uv.y, region.min.y, region.max.y)
}

/// The ends (0 for `t0`, 1 for `t1`) at which an open branch over `(t0, t1)`, followed from its parameter `from`, stops
/// short of an end of its edge. `feet` are the feet of the two ends of the edge on the branch, in the direction of the
/// branch, each with whether the end lies on the branch.
///
/// # Preconditions
/// The offsets of the faces meet beside every place of the edge.
///
/// | The feet | Stops short |
/// |---|---|
/// | an end beside the branch, its foot at an end of the branch | at that end |
/// | both on the branch, the second before the first, and `from` after both | at `t1`: the branch nearly closes and reaches the second end the other way around |
/// | likewise, `from` before both | at `t0`: so it reaches the first end |
/// | anything else, also both on the branch in their order beside `from` (the new edge no longer runs through that place) | nowhere |
fn left_at((t0, t1): (f64, f64), from: f64, feet: [(f64, bool); 2]) -> Vec<usize> {
    if let [(first, true), (second, true)] = feet {
        return match (
            compare_parameters(second, first),
            compare_parameters(from, first),
            compare_parameters(from, second),
        ) {
            (Comparison::Less, Comparison::Greater, _) => vec![1],
            (Comparison::Less, _, Comparison::Less) => vec![0],
            (Comparison::Less | Comparison::Within | Comparison::Greater, _, _) => Vec::new(),
        };
    }
    let beside = |t: f64| feet.iter().any(|&(foot, on)| !on && same_parameter(foot, t));
    [t0, t1]
        .into_iter()
        .enumerate()
        .filter(|&(_, t)| beside(t))
        .map(|(last, _)| last)
        .collect()
}

/// The new geometry of the edge of `along` ([`EdgePlan`]) by what it is (`kind`): its image, of the curves `along`
/// gives, for an edge of one face of the skin or
/// between two faces whose images of it agree; for a step its image on the offset of each of its faces; for a sharp
/// one the branch of the intersection of the offsets of its two faces through the points of it that are known,
/// `places` ([`beside`](super::beside::beside), [`drawn_beside`](super::drawn::drawn_beside)): beside the edge, and for
/// the edge a face of two edges draws its edges into also beside the edge drawn into it (empty otherwise). It is
/// followed from the place nearest to the middle of its edge, of the edge that stays where two are equally near
/// ([`GeometricAlgorithmsSurface::branch_near`]), runs through that place within the zone of the crossing of the
/// offsets there ([`crossing_zone`]: where they cross at a small angle, the tolerances of the offsets move their
/// crossing far along the plane across), and runs straight through a place at an end where the offsets are tangent.
/// `lanes` are its lanes in the faces of the skin ([`lanes_around`](super::lanes::lanes_around)): for the edge a face
/// of two edges that vanishes draws its edges into, the lane of the face across it and then that of the face across the
/// edge drawn into it.
///
/// An edge whose vertices are gone (`ring`, [`Gaps::rings_anew`]: two vertices that met, [`Gaps::with_met`], or the
/// node of an annulus that is a band, [`Gaps::banded`]) is a ring on the closed branch of the intersection of the
/// offsets of its two faces, which runs wherever the branch goes, as the edge drawn over a face of two edges does
/// ([`drawn_region`]); the old edge was an arc of it, which has no winding of its own to keep.
/// Where the offsets meet at no place beside the old edge, or have no branch from there, the ring is empty: none.
///
/// # Preconditions
/// `lanes` are those of the edge in the faces `faces` (`index` by their IDs), two for a sharp edge; a ring is sharp.
///
/// # Errors
/// [`SkinError::EdgeLost`] where a sharp edge has no place between its ends at which the offsets of its faces meet,
/// or their intersection there fails or does not run through that place within the zone of their crossing; where the
/// branch of a ring does not close.
pub(super) fn edge_plan(
    along: Reaching<'_, '_>,
    lanes: &[LaneRef<'_>],
    kind: EdgeKind,
    index: &BTreeMap<FaceId, usize>,
    faces: &[(FaceId, FacePlan)],
    KnownPoints { places, drawn, ends }: KnownPoints<'_>,
    ring: bool,
) -> Result<PlannedEdge, SkinError> {
    assert!(
        !ring || kind == EdgeKind::Sharp,
        "the ring of a met pair lies where the images of its faces cut"
    );
    let edge = along.edge;
    let plan_of = |face: FaceId| &faces[index[&face]].1;
    let range = (edge.t0(), edge.t1());
    let moved = |lane: &LaneRef<'_>| plan_of(lane.face().id()).carried(along.pcurve(*lane));
    match kind {
        // A step: the offsets lie apart along the edge, each with an image of it.
        EdgeKind::Step => {
            return Ok(PlannedEdge::of(
                lanes
                    .iter()
                    .map(|lane| {
                        let plan = plan_of(lane.face().id());
                        let on_offset = moved(lane);
                        let (curve, deviation) = image(along.curve(), range, lane.face().surface(), plan, &on_offset);
                        let deviation = larger_tolerance(deviation, plan.deviation);
                        let image = EdgePlan {
                            curve,
                            at: [range.0, range.1],
                            lanes: vec![(lane.id(), on_offset)],
                            reversed: false,
                            span: None,
                            around: None,
                            verify_trim: false,
                            tol: floored_tolerance(larger_tolerance(edge.tolerance(), deviation)),
                        };
                        (Image::Step(edge.id(), lane.face().id()), image)
                    })
                    .collect(),
            ));
        }
        EdgeKind::Image | EdgeKind::Slide(_) => {
            // The image on the offset of the face of one lane; on the offset of a second face tangent along the edge it
            // is the same curve within what the edge holds, and so is it on that of a second face across a crease:
            // there its curve is that of the feet of the image, where the image of the edge under the second face lies
            // beside it by the distance times the angle of the crease. The surface of the second face can end at the
            // edge and have no such feet: then it is the image under that face, with its feet on the first.
            let under = match kind {
                EdgeKind::Slide(id) => {
                    let moving = lanes.iter().position(|lane| lane.id() == id);
                    let moving = moving.expect("a sliding Edge keeps its moving Lane");
                    &lanes[moving..=moving]
                }
                _ => lanes,
            };
            let image_under = |first: &LaneRef<'_>| {
                let on_offset = moved(first);
                let base = first.face().surface();
                let (curve, mut deviation) = image(along.curve(), range, base, plan_of(first.face().id()), &on_offset);
                let mut on = Vec::with_capacity(lanes.len());
                for lane in lanes {
                    let there = plan_of(lane.face().id());
                    let mut pcurve = moved(lane);
                    // A stationary Face keeps its PCurve unless the contact has slid along it.
                    if !there.identity || matches!(kind, EdgeKind::Slide(_)) {
                        let off;
                        (pcurve, off) = held_on(&curve, range, edge.is_ring(), there, pcurve)?;
                        deviation = larger_tolerance(deviation, larger_tolerance(off, there.deviation));
                    }
                    on.push((lane.id(), pcurve));
                }
                Some(EdgePlan {
                    curve,
                    at: [range.0, range.1],
                    lanes: on,
                    reversed: false,
                    span: None,
                    around: None,
                    verify_trim: false,
                    tol: floored_tolerance(larger_tolerance(edge.tolerance(), deviation)),
                })
            };
            let plan = under.iter().find_map(image_under);
            return Ok(PlannedEdge::of(vec![(
                Image::Of(edge.id()),
                plan.ok_or(SkinError::EdgeLost(edge.id()))?,
            )]));
        }
        EdgeKind::Bisector => {
            return Ok(PlannedEdge::of(vec![(
                Image::Of(edge.id()),
                bisector_plan(along, lanes, index, faces, ends)?,
            )]));
        }
        EdgeKind::Sharp => {}
    }
    let lost = SkinError::EdgeLost(edge.id());
    let (first, second) = (lanes[0], lanes[1]);
    let (a, b) = (plan_of(first.face().id()), plan_of(second.face().id()));
    let region = if drawn.is_empty() && !ring {
        search_region(a, b)
    } else {
        drawn_region(a, b)
    }
    .ok_or(lost)?;
    let tol = floored_tolerance(larger_tolerance(
        edge.tolerance(),
        larger_tolerance(a.deviation, b.deviation),
    ));
    // A plane through an entire end section of a rolling band can meet its offset
    // along both that section and a returning branch. Only the exposed parts bound
    // the opening. The middle of the original section can lie inside the swept balls.
    if !ring
        && drawn.is_empty()
        && let (Some(Some(start)), Some(Some(end))) = (places.first(), places.last())
    {
        for (i, (plane, band)) in [(a, b), (b, a)].into_iter().enumerate() {
            let (Surface::Plane(p), Surface::Blend(s)) = (&plane.surface, &band.surface) else {
                continue;
            };
            let k = 1 - i;
            let [x, y] = [start, end].map(|point| point.uv[k] + band.shift);
            if !same_parameter(x.x, y.x)
                || !places
                    .iter()
                    .flatten()
                    .all(|q| same_parameter(q.uv[k].x + band.shift.x, x.x))
            {
                continue;
            }
            let (lo, hi) = s.range();
            let other = match compare_parameters(x.x, (lo + hi) / 2.0) {
                Comparison::Less => hi,
                Comparison::Greater => lo,
                Comparison::Within => continue,
            };
            let Some(section) = s.exposed_section(p, Range::spanning(x.y, y.y), x.x, other) else {
                continue;
            };
            let (lower, upper) = pm_geometric_algorithms::ExposedSection::RANGE;
            let reversed = compare_parameters(x.y, y.y) == Comparison::Greater;
            let at = if reversed { [upper, lower] } else { [lower, upper] };
            if !section.curve.eval(at[0]).coincides(start.position, tol)
                || !section.curve.eval(at[1]).coincides(end.position, tol)
            {
                return Err(lost);
            }
            return Ok(PlannedEdge::of(vec![(
                Image::Of(edge.id()),
                EdgePlan {
                    curve: section.curve,
                    at,
                    lanes: vec![(lanes[i].id(), section.on_plane), (lanes[k].id(), section.on_band)],
                    reversed,
                    span: Some((lower, upper)),
                    around: None,
                    verify_trim: false,
                    tol,
                },
            )]));
        }
    }
    // The new edge continues the old one: its curve is the branch through its known point nearest to the middle of
    // its edge, between the ends, where the offsets cut across each other. For the edge a face of two edges draws its
    // edges into, the points beside both edges are known; of two places equally near the middle of their edges, the
    // one of the edge that stays. The edge drawn runs along the edge that stays where the lanes of the faces across
    // them run against each other: the face of two edges runs from the one to the other around its loop.
    let middle = EDGE_PLACES / 2;
    let nearest = [places, drawn]
        .into_iter()
        .enumerate()
        .flat_map(|(side, known)| {
            (1..EDGE_PLACES).filter_map(move |k| known.get(k).copied().flatten().map(|place| ((k, side), place)))
        })
        .filter(|(_, place)| !place.tangent)
        .min_by_key(|&((k, side), _)| (k.abs_diff(middle), side));
    let ((k, of_drawn), from) = match (nearest, ring) {
        (Some(nearest), _) => nearest,
        (None, true) => return Ok(PlannedEdge::of(Vec::new())),
        (None, false) => return Err(lost),
    };
    let along = if of_drawn == 0 {
        let t = part_bound(range.0, range.1, EDGE_PLACES, k);
        let old = edge.curve().derivatives(t, 1).at(1);
        // Both faces meet along the edge itself, unless a face of two edges draws another edge into it: then the
        // second lane lies on that other edge, and the edge runs on as its old tangent says. So it does where the
        // faces or their images tell no crossing.
        let both_here = first.edge().id() == edge.id() && second.edge().id() == edge.id();
        both_here
            .then(|| {
                let before = [first, second].map(|lane| OrientedLaneRef::normal(lane, t));
                let images = [a.normal(from.uv[0] + a.shift), b.normal(from.uv[1] + b.shift)];
                kept_direction(old, before, images)
            })
            .flatten()
            .unwrap_or(old)
    } else {
        let other = lanes[1].edge();
        let sense = if lanes[0].direction() == lanes[1].direction() {
            -1.0
        } else {
            1.0
        };
        other
            .curve()
            .derivatives(part_bound(other.t0(), other.t1(), EDGE_PLACES, k), 1)
            .at(1)
            * sense
    };
    let guess = BranchGuess {
        point: from.position,
        along: along.normalized().ok_or(lost)?,
        uv_a: from.uv[0] + a.shift,
        uv_b: from.uv[1] + b.shift,
    };
    // An edge that closes on itself (a ring, or one that starts and ends at one vertex) goes once around.
    let closes = ring
        || match (edge.start(), edge.end()) {
            (Some(start), Some(end)) => start.id() == end.id(),
            _ => true,
        };
    // Where the offsets are tangent at an end of the edge they cross in two branches: the new edge runs straight
    // through the image of that end.
    let at_end = |end: usize| places.get(end * EDGE_PLACES).copied().flatten();
    let mut through: Vec<Vec3> = if closes {
        Vec::new()
    } else {
        [0, 1]
            .into_iter()
            .filter_map(at_end)
            .filter(|place| place.tangent)
            .map(|place| place.position)
            .collect()
    };
    let trace = |hints: &[Vec3]| a.surface.branch_near(&b.surface, &region, &guess, hints, tol);
    let mut found = match trace(&through).map_err(|_| lost)? {
        Some(found) => found,
        None if ring => return Ok(PlannedEdge::of(Vec::new())),
        None if !closes && drawn.is_empty() => {
            // At a shallow crossing the search can split the branch at the seed itself. Trace from
            // the best conditioned interior section and require the complete set of known Points.
            let crossing = |p: &Beside| {
                let [u, v] = p.uv;
                a.normal(u + a.shift).cross(b.normal(v + b.shift))
            };
            let interior = || places.iter().take(EDGE_PLACES).skip(1).flatten().filter(|p| !p.tangent);
            let best = interior().map(|p| crossing(p).length()).fold(0.0, |best, sine| {
                larger_exact(
                    best,
                    sine,
                    "the largest sine is only the reference for comparing the candidates",
                )
            });
            let mut candidates = interior().filter(|p| {
                pm_numerics::compare_with_tolerance(crossing(p).length(), best, ANGULAR_RESOLUTION)
                    == Comparison::Within
            });
            let (Some(next), None) = (candidates.next(), candidates.next()) else {
                return Err(lost);
            };
            if next.position.coincides(from.position, tol) {
                return Err(lost);
            }
            let seed = BranchGuess {
                point: next.position,
                along: crossing(next).normalized().ok_or(lost)?,
                uv_a: next.uv[0] + a.shift,
                uv_b: next.uv[1] + b.shift,
            };
            let mut other = a
                .surface
                .branch_near(&b.surface, &region, &seed, &through, tol)
                .map_err(|_| lost)?
                .ok_or(lost)?;
            let branch = &other.branch;
            for place in places.iter().flatten() {
                let (_, off) = branch.curve.project(place.position, branch.t0, branch.t1);
                if classify(off, tol + branch.tolerance()) == Comparison::Greater {
                    return Err(lost);
                }
            }
            other.at = branch.curve.project(from.position, branch.t0, branch.t1).0;
            other
        }
        None => return Err(lost),
    };
    // A transverse branch can end at an interior crossing of the two offsets. Ask for the opposite half only where an
    // expected end is missed at that crossing: its projection onto the branch stops there, or it lies in the crossing.
    let unmarked_crossing = |end: usize| {
        let p = &found.points[end];
        p.hint.is_none() && p.kind == PointKind::Junction
    };
    if !closes
        && let BranchEnds::Open(start, stop) = found.branch.ends
        && (unmarked_crossing(start) || unmarked_crossing(stop))
    {
        // From the crossing at `at` to the place the offsets lie on each other within the tolerance: the plane across
        // the old end does not tell where they cross there, and the place lies on whichever of the branches it meets.
        let in_crossing = |place: &Beside, at: Vec3| {
            let [u, v] = place.uv;
            let normals = [a.normal(u + a.shift), b.normal(v + b.shift)];
            normals[0].is_parallel_within(normals[1], place.position.dist(at), tol)
        };
        let branch = &found.branch;
        let expected = [places, drawn]
            .into_iter()
            .flat_map(|known| [0, EDGE_PLACES].map(|k| known.get(k).copied().flatten()))
            .flatten()
            .filter(|place| !place.tangent);
        let mut missed: Vec<(Beside, Vec3)> = Vec::new();
        for place in expected {
            let (t, off) = branch.curve.project(place.position, branch.t0, branch.t1);
            if classify(off, tol + branch.tolerance()) != Comparison::Greater {
                continue;
            }
            let crossing = [(branch.t0, start), (branch.t1, stop)]
                .into_iter()
                .find_map(|(at, end)| {
                    let point = found.points[end].position;
                    (unmarked_crossing(end) && (same_parameter(t, at) || in_crossing(&place, point))).then_some(point)
                });
            missed.extend(crossing.map(|point| (place, point)));
        }
        for (_, point) in &missed {
            if !through.contains(point) {
                through.push(*point);
            }
        }
        if !missed.is_empty()
            && let Ok(Some(mut longer)) = trace(&through)
        {
            let next = &longer.branch;
            if missed.iter().all(|(place, crossing)| {
                let (_, off) = next.curve.project(place.position, next.t0, next.t1);
                classify(off, tol + next.tolerance()) == Comparison::Within || in_crossing(place, *crossing)
            }) {
                longer.at = next.curve.project(from.position, next.t0, next.t1).0;
                found = longer;
            }
        }
    }
    let (branch, at_start) = (&found.branch, found.at);
    // The branch runs through the place it was followed from, within the zone of the crossing of the offsets there:
    // the place lies at the distances of the faces and the branch on the offsets, each offset within the tolerance of
    // where those distances put it.
    let sine = a.normal(guess.uv_a).cross(b.normal(guess.uv_b)).length();
    let bend = a.bend_at(guess.uv_a) + b.bend_at(guess.uv_b);
    let beside = branch.curve.eval(at_start).dist(from.position);
    match crossing_zone(beside, sine, bend, tol + branch.tolerance()) {
        Comparison::Less | Comparison::Within => {}
        Comparison::Greater => return Err(lost),
    }
    let reversed = compare_exact(
        branch.curve.derivatives(at_start, 1).at(1).dot(along),
        0.0,
        "the tangents of an edge and of the intersection of the offsets of its faces, which run along each other: \
         the sign of their product tells whether in one direction",
    ) == Ordering::Less;
    // The branch of an edge that closes goes once around, from its start to its end in the direction of the edge.
    let ends = if reversed {
        [branch.t1, branch.t0]
    } else {
        [branch.t0, branch.t1]
    };
    if closes && !matches!(branch.ends, BranchEnds::Closed) {
        return Err(lost);
    }
    // The curves of the intersection, laid where the moved curves of the lanes lie on periodic surfaces.
    let laid = |plan: &FacePlan, pcurve: &PCurve, near: Vec2| plan.surface.unrolled_pcurve(pcurve, at_start, near);
    // Once around as the old edge went: on each face the curve of the branch winds around the image as the carried
    // curve of the old lane does, along every direction that no pole of the image closes (along one that a pole
    // closes, a ring that passes over the pole winds otherwise and is still the same ring). A branch that closes
    // another way is not the continuation of the edge.
    if closes && !ring {
        let sides = [
            (first, a, &branch.pcurve_a, guess.uv_a),
            (second, b, &branch.pcurve_b, guess.uv_b),
        ];
        for (lane, plan, pcurve, near) in sides {
            let old = plan.carry.pcurve(lane.pcurve());
            let new = laid(plan, pcurve, near);
            let was = plan.surface.turns_between(old.eval(edge.t0()), old.eval(edge.t1()));
            let now = plan.surface.turns_between(new.eval(ends[0]), new.eval(ends[1]));
            let kept = |axis: ParameterAxis, was: i32, now: i32| plan.surface.is_closed_by_pole(axis) || was == now;
            if !(kept(ParameterAxis::U, was.0, now.0) && kept(ParameterAxis::V, was.1, now.1)) {
                return Err(lost);
            }
        }
    }
    let verify_trim = exceeds_local_tolerance(branch.tolerance());
    let mut plan = EdgePlan {
        curve: branch.curve.clone(),
        at: ends,
        lanes: vec![
            (first.id(), laid(a, &branch.pcurve_a, guess.uv_a)),
            (second.id(), laid(b, &branch.pcurve_b, guess.uv_b)),
        ],
        reversed,
        span: Some((branch.t0, branch.t1)),
        around: (!closes && matches!(branch.ends, BranchEnds::Closed)).then_some(at_start),
        verify_trim,
        tol: if verify_trim {
            tol
        } else {
            larger_tolerance(tol, branch.tolerance())
        },
    };
    let mut leaves = [false; 2];
    if !closes {
        // Beside its old ends; where the offsets do not meet beside an end, the end of the branch.
        let feet = [0, 1].map(|end| {
            at_end(end).map(|place| {
                let (t, off) = branch.curve.project(place.position, branch.t0, branch.t1);
                (t, classify(off, tol + branch.tolerance()) != Comparison::Greater)
            })
        });
        for (end, foot) in feet.iter().enumerate() {
            if let Some((t, _)) = foot {
                plan.at[end] = plan.in_turn(end, *t);
            }
        }
        // Where a place of the edge has no point the offsets do not meet beside it: the branch ends or runs away
        // there, however large the region is.
        if let BranchEnds::Open(start, stop) = branch.ends
            && let [Some(first), Some(second)] = if reversed { [feet[1], feet[0]] } else { feet }
            && places.iter().all(Option::is_some)
        {
            for last in left_at((branch.t0, branch.t1), at_start, [first, second]) {
                let point = &found.points[[start, stop][last]];
                if point.kind == PointKind::Boundary(None) {
                    leaves[0] |= on_border(point.uv_a, region.uv_a);
                    leaves[1] |= on_border(point.uv_b, region.uv_b);
                }
            }
        }
    }
    Ok(PlannedEdge {
        edges: vec![(Image::Of(edge.id()), plan)],
        leaves,
    })
}

/// The direction of `lane` on the new edge `edge`, the image `image`: its direction on its old edge, turned where the
/// new curve runs against the old one. A lane of a ring drawn into the edge of `image` ([`Gaps::kept_of`]) runs against
/// the lane of that edge, as the two lanes of an edge between two faces do.
///
/// # Preconditions
/// The lane is one of `edge`; a lane of a ring drawn into it lies there beside a lane of the edge of `image`.
pub(super) fn new_direction(lane: LaneRef<'_>, image: Image, edge: &EdgePlan) -> Direction {
    let own = |lane: LaneRef<'_>| {
        if edge.reversed {
            lane.direction().reversed()
        } else {
            lane.direction()
        }
    };
    if lane.edge().id() == image.edge() {
        return own(lane);
    }
    let beside = lane
        .edge()
        .world()
        .edge(image.edge())
        .lanes()
        .find(|other| edge.lanes.iter().any(|(id, _)| *id == other.id()))
        .expect("a ring drawn into an edge lies beside the lane of the face across that edge");
    own(beside).reversed()
}

/// The range of the new edge `image` of `edge` between its new vertices, in the direction of its new curve: the
/// parameters of its old start and of its old end on the new curve, in the order the new curve runs through them, one
/// turn apart for an edge that closes, also where a gap draws its two vertices to one point.
/// Over it the new curve and the curve of every lane are defined, and the curve of every lane lies in the domain of
/// the offset of its face (`faces`, `index` by their IDs) within the tolerance of the edge
/// ([`Surface::holds_pcurve`]): an edge that runs on beyond its old end along its curve in the parameter plane runs
/// past no pole of its faces, where that curve leaves the surface.
///
/// # Errors
/// [`SkinError::Collapses`] where they pass each other or fall together; [`SkinError::EdgeLost`] where a curve is not
/// defined over the range, or the curve of a lane leaves the domain of its surface.
pub(super) fn new_range(
    edge: EdgeRef<'_>,
    image: Image,
    plan: &EdgePlan,
    vertices: &BTreeMap<VertexId, &VertexPlan>,
    gaps: &Gaps,
    (faces, index): (&[(FaceId, FacePlan)], &BTreeMap<FaceId, usize>),
) -> Result<(f64, f64), SkinError> {
    let on = |end: usize, vertex: Option<VertexRef<'_>>| {
        vertex.map_or(plan.at[end], |v| vertices[&gaps.node_of(v.id())].on[&(image, end)].1)
    };
    // The vertices around the gaps: none for those of a met pair, whose edge is a ring.
    let [start, end] = gaps.ends(edge);
    let mut ends = (on(0, start), on(1, end));
    // An edge that starts and ends at one vertex goes once around from there.
    let closed = match (start, end) {
        (Some(a), Some(b)) => a.id() == b.id(),
        _ => false,
    };
    if closed {
        ends.1 = ends.0 + (plan.at[1] - plan.at[0]);
    }
    // So does an edge on a closed branch whose two vertices a gap draws to one point: it runs from there through the
    // point it was followed from back to there.
    let drawn_to_one = match (start, end) {
        (Some(a), Some(b)) if a.id() != b.id() && gaps.node_of(a.id()) == gaps.node_of(b.id()) => {
            let on = &vertices[&gaps.node_of(a.id())].on;
            on[&(image, 0)].0 == on[&(image, 1)].0
        }
        _ => false,
    };
    let first = if plan.reversed { ends.1 } else { ends.0 };
    let once_around = plan.once_around(first).filter(|_| drawn_to_one);
    let (lo, hi) = once_around
        .or_else(|| plan.ordered_range(ends))
        .ok_or(SkinError::Collapses(edge.id()))?;
    let defined = |range: Option<Range>| {
        range.is_some_and(|r| {
            compare_parameters(r.lo(), lo) != Comparison::Greater && compare_parameters(r.hi(), hi) != Comparison::Less
        })
    };
    let surface_of = |lane: LaneId| &faces[index[&edge.world().lane(lane).face().id()]].1.surface;
    let whole = defined(plan.curve.domain(lo, hi).range)
        && plan.lanes.iter().all(|(lane, pcurve)| {
            defined(pcurve.domain(lo, hi).range) && surface_of(*lane).holds_pcurve(pcurve, (lo, hi), plan.tol)
        });
    if !whole {
        return Err(SkinError::EdgeLost(edge.id()));
    }
    // An edge no longer than its tolerance has no length left.
    let length = plan.curve.length(lo, hi).map_err(|_| SkinError::EdgeLost(edge.id()))?;
    match classify(length, plan.tol) {
        Comparison::Greater => Ok((lo, hi)),
        Comparison::Less | Comparison::Within => Err(SkinError::Collapses(edge.id())),
    }
}

/// The tolerance of the new edge `plan`, the image of the edge `along`, over its new range `range`: its own, raised
/// where the range reaches beyond the old ends of the edge (`at`) to how far curves part there that lie on each other
/// over the edge:
///
/// - the curve of each lane, on the surface `surface_of` gives for the lane, and the new curve;
/// - the curve of each lane of the edge, on its own face, and the curve of the edge, as far as both have points. The
///   image stands on the curve in the parameter plane, and one fitted over the edge says nothing about the edge beyond
///   its ends. Beyond the data of the curve of the edge (a branch of an intersection bounded where its data end) there
///   is no edge to lie beside: the curves of the lanes alone continue it, and the first measure holds them together.
///
/// Whether the world can store it is decided with every tolerance of the plan.
///
/// # Preconditions
/// `plan` is an image, no branch: `at` is the old range of the edge, in the direction of the new curve.
///
/// # Cost
/// Nothing where the range stays within the old one; else per lane and end it reaches beyond two measures of the
/// deviation ([`GeometricAlgorithmsCurve::deviation_on_surface`]).
pub(super) fn run_on_tolerance<'a>(
    along: &Reaching<'_, '_>,
    plan: &EdgePlan,
    (lo, hi): (f64, f64),
    surface_of: impl Fn(LaneId) -> &'a Surface,
) -> f64 {
    let [t0, t1] = plan.at;
    let beyond = [(lo, t0), (t1, hi)]
        .into_iter()
        .filter(|&(a, b)| compare_parameters(a, b) == Comparison::Less);
    let mut tol = plan.tol;
    for (a, b) in beyond {
        for (id, pcurve) in &plan.lanes {
            tol = larger_tolerance(tol, plan.curve.deviation_on_surface(surface_of(*id), pcurve, a, b));
        }
        for lane in along
            .edge
            .lanes()
            .filter(|lane| plan.lanes.iter().any(|(id, _)| *id == lane.id()))
        {
            let (curve, pcurve) = (along.curve(), along.pcurve(lane));
            let shared = [curve.domain(a, b).range, pcurve.domain(a, b).range];
            let [Some(on_curve), Some(on_pcurve)] = shared else {
                continue;
            };
            if let Some(both) = on_curve.meet_exact(on_pcurve) {
                let own = curve.deviation_on_surface(lane.face().surface(), pcurve, both.lo(), both.hi());
                tol = larger_tolerance(tol, own);
            }
        }
    }
    tol
}

#[cfg(test)]
mod tests {
    // OUTER BEGIN
    use pm_face_algorithms::prelude::*;
    // OUTER END
    use pm_topology::World;

    use super::*;

    #[test]
    fn an_image_that_runs_on_takes_how_far_a_curve_fitted_over_its_edge_leaves_that_edge() {
        // An edge of the top of a block. Its curve on the top holds over the edge and bends away beyond its end, by 1
        // at 5 from there, as one fitted over the edge may.
        let mut world = World::new();
        let body = crate::boolean_tests::block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 10.0, 10.0));
        let (id, top, [t0, t1], line, beside) = {
            let lane = world
                .body(body)
                .faces()
                .find(|f| f.normal(f.inner_point()).coincides(Vec3::Z, 1e-9))
                .and_then(|f| f.lanes().next())
                .expect("a lane of the top");
            let edge = lane.edge();
            let surface = lane.face().surface().clone();
            let d = surface.derivatives(0.0, 0.0, 1);
            let beside = d
                .parameters_of(lane.inward(edge.t1()))
                .expect("a direction of the plane");
            (
                lane.id(),
                surface,
                [edge.t0(), edge.t1()],
                lane.pcurve().clone(),
                beside,
            )
        };
        let far = t1 + 5.0;
        // A cubic runs along a line where its control points lie on it at the means of three knots each.
        let knots = [vec![t0; 4], vec![t1], vec![far; 4]].concat();
        let knots = pm_geometry::KnotVector::new(3, knots, false).expect("two spans");
        let points = vec![
            line.eval(t0),
            line.eval((t0 + t0 + t1) / 3.0),
            line.eval((t0 + t1 + far) / 3.0),
            line.eval((t1 + far + far) / 3.0),
            line.eval(far) + beside,
        ];
        let bent = pm_geometry::NurbsCurve2::new(Arc::new(knots), points, Vec::new()).expect("a cubic");
        let bent = PCurve::Nurbs2(Arc::new(bent));
        world.lane_mut(id).set_pcurve(bent.clone());
        // The top moved up, with its parameters: its image runs along the same curve.
        let raised = top.transformed(&Transform::from_translation(Vec3::Z));
        let plan = EdgePlan {
            curve: Curve::Surface(Arc::new(SurfaceCurve::new(raised.clone(), bent.clone()))),
            at: [t0, t1],
            lanes: vec![(id, bent)],
            reversed: false,
            span: None,
            around: None,
            verify_trim: false,
            tol: LINEAR_RESOLUTION,
        };
        let along = Reaching {
            edge: world.lane(id).edge(),
            grown: None,
        };
        let tol = |range| run_on_tolerance(&along, &plan, range, |_| &raised);
        assert_eq!(tol((t0, t1)), LINEAR_RESOLUTION, "over the edge the curve holds");
        assert!(
            (tol((t0, far)) - 1.0).abs() < 1e-9,
            "beyond, it lies 1 beside the edge at the far end"
        );
        assert!(exceeds_local_tolerance(tol((t0, far))));
    }

    #[test]
    fn an_image_runs_on_beyond_the_data_of_the_curve_of_its_edge_by_its_lanes_alone() {
        // The edge of the top of a block as a branch of an intersection has it: its curve ends with its data at both
        // ends of the edge, the line in the parameter plane goes on. The image runs on by 5 at either end.
        let mut world = World::new();
        let body = crate::boolean_tests::block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 10.0, 10.0));
        let top = world.face(crate::skin_tests::face_facing(&world, body, Vec3::Z));
        let lane = top.lanes().next().expect("a lane of the top");
        let (id, edge, line, surface) = (
            lane.id(),
            lane.edge().id(),
            lane.pcurve().clone(),
            top.surface().clone(),
        );
        let [t0, t1] = [lane.edge().t0(), lane.edge().t1()];
        // Six control points in equal steps run along the line with its parameter.
        let [start, end] = [t0, t1].map(|t| lane.edge().curve().eval(t));
        let points: [Vec3; 6] = std::array::from_fn(|k| start + (end - start) * (k as f64 / 5.0));
        let data = pm_geometry::NurbsCurve::from_c2_quintics(&[t0, t1], &[points], None)
            .expect("a straight curve")
            .bounded([pm_geometry::DomainLimit::EndOfData; 2]);
        world.edge_mut(edge).set_curve(Curve::Nurbs(Arc::new(data)));
        let raised = surface.transformed(&Transform::from_translation(Vec3::Z));
        let plan = EdgePlan {
            curve: Curve::Surface(Arc::new(SurfaceCurve::new(raised.clone(), line.clone()))),
            at: [t0, t1],
            lanes: vec![(id, line)],
            reversed: false,
            span: None,
            around: None,
            verify_trim: false,
            tol: LINEAR_RESOLUTION,
        };
        let along = Reaching {
            edge: world.edge(edge),
            grown: None,
        };
        let tol = run_on_tolerance(&along, &plan, (t0 - 5.0, t1 + 5.0), |_| &raised);
        assert_eq!(tol, LINEAR_RESOLUTION, "the edge has no point there to lie beside");
    }

    /// The top of a block of 20 × 10 × 10 raised by 1, with the region its new edges may use, and a line on it from the
    /// middle of the region to `beyond` past the end of its first parameter, with its length: in space over [0,
    /// length], and beside itself by `beside` along the second parameter in the parameter plane.
    fn line_on_a_raised_top(beyond: f64, beside: f64) -> (FacePlan, (Curve, f64), PCurve) {
        use crate::skin::image::FaceImage;
        use crate::skin::moving::Moving;
        use crate::skin::needed::{Needed, face_plan};
        use pm_geometry::Line2;
        let mut world = World::new();
        let body = crate::boolean_tests::block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 10.0, 10.0));
        let top = world.face(crate::skin_tests::face_facing(&world, body, Vec3::Z));
        let moving = Moving::of(top, &FaceImage::offset(1.0));
        let needed = Needed {
            room: 1.0,
            ..Needed::of(&moving)
        };
        let plan = face_plan(top.id(), &moving, &needed).expect("a plane has every offset");
        let from = (plan.region.min + plan.region.max) * 0.5;
        let to = Vec2::new(plan.region.max.x + beyond, from.y);
        let [a, b] = [from, to].map(|uv| plan.surface.eval(uv.x, uv.y));
        let (line, length) = Line::from_to(a, b).expect("two places");
        let near = Line2::over(from + Vec2::new(0.0, beside), to - from, (0.0, length)).expect("two places");
        (plan, (Curve::Line(line), length), PCurve::Line2(near))
    }

    #[test]
    fn a_curve_that_ends_beyond_the_region_of_a_plan_has_its_foot_there_on_the_rim() {
        // As the edge beside a band does whose end the offset does not reach by the rounding of a solve.
        let beyond = 0.5 * FIT_ACCURACY;
        let (plan, (line, length), near) = line_on_a_raised_top(beyond, 0.0);
        let (feet, off) = feet_of(&line, (0.0, length), false, &plan, &near).expect("the feet");
        let past_rim = feet.eval(length).x - plan.region.max.x;
        assert!(past_rim.abs() < 0.1 * beyond, "on the rim, not {past_rim:e} past it");
        assert!((off - beyond).abs() < 0.1 * beyond, "{off} against {beyond}");
        let moved = (feet.eval(0.0) - near.eval(0.0)).length();
        assert!(moved < 0.1 * beyond, "{moved:e} off its place at the far end");
        // A curve that runs beyond the region by more than that accuracy leaves the offset there.
        for (part, holds) in [(0.9, true), (1.1, false)] {
            let (plan, (line, length), near) = line_on_a_raised_top(part * FIT_ACCURACY, 0.0);
            let feet = feet_of(&line, (0.0, length), false, &plan, &near);
            assert_eq!(
                feet.is_some(),
                holds,
                "{part} of the accuracy of a fit beyond the region"
            );
        }
        // A curve that ends on the rim has its feet on itself.
        let (plan, (line, length), near) = line_on_a_raised_top(0.0, 0.0);
        let (feet, off) = feet_of(&line, (0.0, length), false, &plan, &near).expect("the feet");
        assert!(
            feet.eval(length).coincides(near.eval(length), 1e-9) && off < 1e-9,
            "{off}"
        );
    }

    #[test]
    fn a_curve_beside_the_edge_is_kept_only_where_it_holds_the_edge_within_the_linear_resolution() {
        let (_, (_, length), on_it) = line_on_a_raised_top(-1.0, 0.0);
        let places = [0.0, 0.3, 1.0].map(|part| part * length);
        let held = |by: f64| {
            let (plan, (line, _), beside) = line_on_a_raised_top(-1.0, by);
            held_on(&line, (0.0, length), false, &plan, beside).expect("the feet")
        };
        let by = 0.5 * LINEAR_RESOLUTION;
        let (kept, off) = held(by);
        for t in places {
            let itself = on_it.eval(t) + Vec2::new(0.0, by);
            assert!(kept.eval(t).coincides(itself, 1e-12), "the curve itself at {t}");
        }
        assert!((off - by).abs() < 1e-9, "{off}");
        let (feet, off) = held(0.1);
        for t in places {
            assert!(feet.eval(t).coincides(on_it.eval(t), 1e-9), "the foot at {t}");
        }
        assert!(off < 1e-9, "{off}");
    }

    /// A branch over [-10, 10] followed from 0, or from beside its ends, with the feet of the ends of its edge.
    #[test]
    fn a_branch_stops_short_of_an_end_it_misses_or_reaches_the_other_way_around() {
        let on = |t: f64| (t, true);
        let beside = |t: f64| (t, false);
        let left = |from: f64, feet| left_at((-10.0, 10.0), from, feet);
        // Both ends on the branch around the place it was followed from.
        assert!(left(0.0, [on(-4.0), on(6.0)]).is_empty());
        // An end beyond an end of the branch, on either side, and both beyond the same one.
        assert_eq!(left(0.0, [beside(-10.0), on(6.0)]), [0]);
        assert_eq!(left(0.0, [on(-4.0), beside(10.0)]), [1]);
        assert_eq!(left(0.0, [beside(-10.0), beside(-10.0)]), [0]);
        assert_eq!(left(0.0, [beside(-10.0), beside(10.0)]), [0, 1]);
        // An end beside the middle of the branch lies on no longer one either.
        assert!(left(0.0, [beside(-4.0), on(6.0)]).is_empty());
        // Nearly closed: one end is reached the other way around.
        assert_eq!(left(8.0, [on(-4.0), on(-6.0)]), [1]);
        assert_eq!(left(-8.0, [on(6.0), on(4.0)]), [0]);
        // In their order beside the place, turned around it, and at one point: a longer branch changes nothing.
        assert!(left(-8.0, [on(4.0), on(6.0)]).is_empty());
        assert!(left(0.0, [on(6.0), on(-4.0)]).is_empty());
        assert!(left(8.0, [on(4.0), on(4.0)]).is_empty());
    }

    #[test]
    fn an_edge_keeps_its_direction_along_the_crossing_of_its_faces() {
        // An edge along x between a face up (z) and a face to the front (−y): z × (−y) = x, the edge runs along the
        // product of its normals. Images with the same normals (offsets) keep the direction.
        let before = [Vec3::Z, -Vec3::Y];
        let along = |old: Vec3, images: [Vec3; 2]| kept_direction(old, before, images);
        assert_eq!(along(Vec3::X, before), Some(Vec3::X));
        assert_eq!(along(-Vec3::X, before), Some(-Vec3::X));
        // The front turned by a quarter turn about z faces x: the edge runs along z × x = y. By half a turn it
        // faces y, and the edge runs against where it ran.
        assert_eq!(along(Vec3::X, [Vec3::Z, Vec3::X]), Some(Vec3::Y));
        assert_eq!(along(-Vec3::X, [Vec3::Z, Vec3::X]), Some(-Vec3::Y));
        assert_eq!(along(Vec3::X, [Vec3::Z, Vec3::Y]), Some(-Vec3::X));
        // The general case: the turn of the front by any angle about z, carried by the turn itself.
        for angle in [0.3, 1.2, 2.0, 3.0, 4.5, 6.0] {
            let turn = Transform::from_rotation_about(Vec3::ZERO, Vec3::Z, angle);
            let turned = along(Vec3::X, [Vec3::Z, turn.apply_direction(-Vec3::Y)]).expect("the faces cross");
            assert!(
                turned.coincides(turn.apply_direction(Vec3::X), 1e-12),
                "{angle}: {turned:?}"
            );
        }
        // No crossing tells a direction: faces that touched along the edge, images that touch, or a tangent that
        // has no direction or runs across the product of the normals.
        assert_eq!(kept_direction(Vec3::X, [Vec3::Z, Vec3::Z], [Vec3::Z, Vec3::X]), None);
        assert_eq!(along(Vec3::X, [Vec3::Z, Vec3::Z]), None);
        assert_eq!(along(Vec3::ZERO, before), None);
        assert_eq!(along(Vec3::Y, before), None);
    }
}
