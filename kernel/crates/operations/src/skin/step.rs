//! The steps of a skin: smooth edges between two faces that move by different distances.
//!
//! On each of the two faces the edge has an image, and between the images stands the **step face**: on the surface that
//! the common normal of the two faces sweeps along the edge ([`crate::ruled`]), bounded by the two images and, at each
//! end of the edge, by a new edge that the step shares with a face beside it or with the next step.
//!
//! What a step needs at a vertex is planned with the vertex ([`step_vertex_plan`]), the step face from the plans of its
//! two vertices ([`step_plan`]).

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{BranchEnds, BranchGuess, SearchRegion};
use pm_geometry::{Curve, CurveEval, Line, PCurve, Surface, SurfaceEval};
use pm_numerics::{
    Box2, Box3, Comparison, LINEAR_RESOLUTION, Vec2, Vec3, classify, compare_exact, compare_parameters,
    compare_with_tolerance, floored_tolerance, larger_tolerance, part_bounds,
};
use pm_topology::{Direction, EdgeId, EdgeRef, FaceId, Facing, LaneId, LaneRef, VertexId};

use super::gap::{Gaps, Node};
use super::lanes::{lane_end, lanes_in};
use super::needed::{Needed, whole_domain};
use super::plan::{CornerPlan, EdgePlan, FacePlan, Hang, Image, VertexPlan, at_point, passes};
use super::vertex::{VertexPoints, place};
use super::{EDGE_PLACES, SkinError};
use crate::ruled::{SideClosing, SideImage, SideSurface, on_side_from, ruled_side, side_surface};

/// A new edge of a step face, by what it is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum StepEdge {
    /// An image of the step edge.
    Image(Image),
    /// The corner at this place of the corners of a vertex.
    Corner(VertexId, usize),
}

/// A face of a skin over none of the faces given: the step face at a step edge, between its two images on the surface
/// its normals sweep, or the mitre beyond the end of one.
pub(super) struct StepPlan {
    /// The step edge; for a mitre the edge between two faces that part over which it stands.
    pub(super) edge: EdgeId,
    pub(super) surface: Surface,
    pub(super) facing: Facing,
    /// Its loops, one, or two for a ring: the edges with their directions and their curves on the surface.
    pub(super) loops: Vec<Vec<(StepEdge, Direction, PCurve)>>,
    /// How far its edges may lie from the surface.
    pub(super) deviation: f64,
}

/// The surface of the step face at the step edge `edge` ([`side_surface`]), from its two images in `edges` (`index` the
/// faces of the skin by their IDs) over the parameters of the edge, which the images keep, and the region of it in
/// which what ends the step at a vertex is sought, where the two images end at the parameters `ends` of their curves,
/// the distance `apart` from each other: an analytic surface wherever it has points ([`whole_domain`]), any other
/// beside these two places, as far as they lie apart and the surface runs on. None where the step has no surface.
///
/// # Preconditions
/// `edge` is a step edge between two faces of the skin, `edges` holds both its images, and `ends` names both.
///
/// # Cost
/// That of [`side_surface`].
fn step_side(
    edge: EdgeRef<'_>,
    index: &BTreeMap<FaceId, usize>,
    edges: &BTreeMap<Image, &EdgePlan>,
    ends: [(Image, f64); 2],
    apart: f64,
) -> Option<(Surface, Box2)> {
    let lanes = lanes_in(edge, index);
    let [a, b] = lanes[..] else {
        panic!(
            "a step edge lies between two faces of the skin, got {} lanes",
            lanes.len()
        );
    };
    let keys = [a, b].map(|lane| Image::Step(edge.id(), lane.face().id()));
    let plans = keys.map(|key| *edges.get(&key).expect("a step edge has an image on each of its faces"));
    let range = (edge.t0(), edge.t1());
    let images = plans.map(|plan| SideImage::keeping(&plan.curve, range));
    let tol = floored_tolerance(larger_tolerance(plans[0].tol, plans[1].tol));
    let side = side_surface(a, range, &images, &[], tol).ok()?;
    let at = keys.map(|key| {
        let end = ends.iter().find(|(image, _)| *image == key);
        end.expect("a step ends at a vertex with both its images").1
    });
    let region = side_region(&side, at, apart);
    Some((side.surface, region))
}

/// The region of `side` in which a section of it beside a vertex is sought: around the places of its two images at the
/// parameters `at` of their curves, with `room` beside them; all of an analytic surface.
///
/// # Cost
/// O(1).
pub(super) fn side_region(side: &SideSurface, at: [f64; 2], room: f64) -> Box2 {
    if side.surface.is_analytic() {
        return whole_domain(&side.surface);
    }
    let beside = Needed::over(Box2::from_points(side.feet(at))).widened(&side.surface, room);
    side.surface.domain(beside).range
}

/// A surface on which a new edge between two points of a vertex is sought ([`section_between`]).
#[derive(Clone, Copy)]
pub(super) struct OnSurface<'s> {
    pub(super) surface: &'s Surface,
    /// The part of it the edge lies in.
    pub(super) region: Box2,
    /// The parameters of a place of it beside the points.
    pub(super) near: Vec2,
}

impl<'s> OnSurface<'s> {
    /// The offset `plan` of a face, on which the vertex has the parameters `near` ([`Corner::place`]).
    pub(super) fn offset(plan: &'s FacePlan, near: Vec2) -> OnSurface<'s> {
        OnSurface {
            surface: &plan.surface,
            region: plan.region,
            near,
        }
    }
}

/// A corner of a step face at a vertex on a face beside it ([`step_corner`]): the curve, its range, whether it runs
/// from the second point to the first, and its tolerance.
struct StepCorner {
    curve: Curve,
    range: (f64, f64),
    reversed: bool,
    tol: f64,
}

/// The corner of a step face on its surface `side` between the points `from` and `to`, on the surface `on`
/// beside it, as a rule the offset of a face: the piece between them of the branch of the intersection of the two
/// surfaces that crosses the plane halfway between them perpendicular to the chord, through that crossing. It is sought
/// within the box of the two points widened by the chord in space, in the region `on_side` of the side, and in the
/// region of `on`. None where the surfaces have no such branch or it misses a point by more than `tol` and its own
/// tolerance.
///
/// # Preconditions
/// `from` and `to` lie apart on both surfaces; `on` holds the parameters of a place beside them.
///
/// # Cost
/// A projection of one point onto the side and its foot on the other surface,
/// [`GeometricAlgorithmsSurface::branch_near`] (closed form or traced), two projections onto the branch.
fn step_corner(
    side: &Surface,
    on_side: Box2,
    on: OnSurface<'_>,
    [from, to]: [Vec3; 2],
    tol: f64,
) -> Option<StepCorner> {
    let chord = to - from;
    let along = chord.normalized()?;
    let middle = from + chord * 0.5;
    let region = SearchRegion {
        uv_a: on_side,
        uv_b: on.region,
        space: Box3::from_points([from, to]).expanded(chord.length()),
    };
    // The nearest point of the surface to the middle of the chord lies no farther from it than an end of the chord.
    let foot = on.surface.foot(middle, on.near, on.region, LINEAR_RESOLUTION).ok();
    let is_nearest = |uv: &Vec2| {
        let off = on.surface.eval(uv.x, uv.y).dist(middle);
        compare_with_tolerance(off, from.dist(middle), tol) != Comparison::Greater
    };
    let guess = BranchGuess {
        point: middle,
        along,
        uv_a: side.project(middle, on_side).0,
        uv_b: foot
            .filter(is_nearest)
            .unwrap_or_else(|| on.surface.project(middle, on.region).0),
    };
    let found = side.branch_near(on.surface, &region, &guess, &[], tol).ok()??;
    let branch = &found.branch;
    let tol = floored_tolerance(larger_tolerance(tol, branch.tolerance()));
    let on_branch = |point: Vec3| {
        let (t, off) = branch.curve.project(point, branch.t0, branch.t1);
        match classify(off, tol) {
            Comparison::Less | Comparison::Within => Some(t),
            Comparison::Greater => None,
        }
    };
    let (t_from, t_to) = (on_branch(from)?, on_branch(to)?);
    let reversed = compare_parameters(t_to, t_from) == Comparison::Less;
    let range = if reversed { (t_to, t_from) } else { (t_from, t_to) };
    // The piece through the crossing: on a branch that closes, the other piece is the rest of its period. A crossing
    // at a point is no piece between them.
    let through = match (
        compare_parameters(range.0, found.at),
        compare_parameters(found.at, range.1),
    ) {
        (Comparison::Less, Comparison::Less) => true,
        (Comparison::Within, _) | (_, Comparison::Within) => return None,
        (Comparison::Less | Comparison::Greater, Comparison::Less | Comparison::Greater) => false,
    };
    let range = match (through, branch.ends, branch.curve.period()) {
        (true, _, _) => range,
        (false, BranchEnds::Closed, Some(period)) => (range.1, range.0 + period),
        (false, _, _) => return None,
    };
    let reversed = reversed != !through;
    Some(StepCorner {
        curve: branch.curve.clone(),
        range,
        reversed,
        tol,
    })
}

/// A new edge between two points of a vertex in the offset of a face ([`section_between`]).
pub(super) struct Section {
    pub(super) curve: Curve,
    pub(super) range: (f64, f64),
    /// Whether the curve runs from the second point to the first.
    pub(super) reversed: bool,
    /// The curve on the first surface.
    pub(super) pcurve: PCurve,
    pub(super) tol: f64,
}

/// The new edge from `from` to `to`, two points of a vertex, on the surface `on`, as a rule the offset of a face, and
/// on the surface `side` beside it, sought in its region `region`: the
/// line between them where both hold it within `tol`, else the section of the two surfaces between them
/// ([`step_corner`]). None where the points coincide, or the two surfaces have no section between them.
///
/// # Preconditions
/// Both points lie on both surfaces, on the side in `region`, within `tol`.
///
/// # Cost
/// The line on the first surface and the feet of [`EDGE_PLACES`] + 1 of its points on the side; where they do not hold
/// it, [`step_corner`]. The offset is searched as a whole only where Newton does not lead from the vertex to a point.
pub(super) fn section_between(
    on: OnSurface<'_>,
    side: &Surface,
    region: Box2,
    [from, to]: [Vec3; 2],
    tol: f64,
) -> Option<Section> {
    let holds = |off: f64| classify(off, tol) != Comparison::Greater;
    let on_offset = |curve: &Curve, range: (f64, f64), tol: f64| {
        let (pcurve, off) = on_side_from(on.surface, curve, range, on.near)?;
        (classify(off, tol) != Comparison::Greater).then_some(pcurve)
    };
    let tol = floored_tolerance(tol);
    let (line, length) = Line::from_to(from, to)?;
    let line = Curve::Line(line);
    let on_side = || part_bounds(0.0, length, EDGE_PLACES).all(|t| holds(side.project(line.eval(t), region).1));
    if let Some(pcurve) = on_offset(&line, (0.0, length), tol)
        && on_side()
    {
        return Some(Section {
            curve: line,
            range: (0.0, length),
            reversed: false,
            pcurve,
            tol,
        });
    }
    let found = step_corner(side, region, on, [from, to], tol)?;
    let tol = floored_tolerance(larger_tolerance(tol, found.tol));
    Some(Section {
        pcurve: on_offset(&found.curve, found.range, tol)?,
        curve: found.curve,
        range: found.range,
        reversed: found.reversed,
        tol,
    })
}

/// The new points of `vertex` where a step edge ends at it ([`VertexPlan`]), by the rule of steps: a vertex of the
/// result is where the images of its faces meet. Every corner of a face ends at its point
/// ([`corner_point`](super::corner::corner_point), `at`): at a step, where the image of the step on the face meets the
/// other edge of the corner; elsewhere where the images of the faces of its two edges meet. An edge lies where both its
/// faces are, so a new edge whose two corners end at different points ends at the one it reaches first along its new
/// curve towards the vertex; where they end at one point, the edge ends there. A corner without a point and without a
/// step leaves its edges to the corners of their other faces. Where the two edges of a corner of a face end at
/// different points, the corner between them is an edge of that face and of a step face; corners with the same ends are
/// one edge, which every step face at the vertex closes and which has exactly two faces. It lies on both: on the
/// section of the surface of the step face ([`step_side`]) with the offset of the face, between its two points
/// ([`section_between`]); of two step faces it is the ruling that ends both. At a vertex on the rim of the skin a step
/// face ends at the rim, in its ruling there, a free edge.
///
/// | Corners of the faces of an edge | Its end |
/// |---|---|
/// | both end at one point | that point |
/// | they end at different points | the one it reaches first, the line to the other an edge of the face whose corner ends there |
/// | one has no point | the point of the other |
///
/// # Errors
/// [`SkinError::VertexSplits`] where a corner with a step has no point, a new edge does not run through the point of
/// a corner of its face, two points of an edge have one parameter on its new curve, or an end of a new edge has no
/// point; [`SkinError::Steps`] with the step whose face does not close: its images end at one point, or its end at the
/// vertex is neither an edge of exactly two faces nor one at the rim, or such an edge has no curve on the offset of its
/// face.
///
/// # Cost
/// Per corner of a face at the vertex the parameters of its point on its two new edges, per new edge at most its curve
/// on a face; per corner of a step with a face the surface of the step and its section with the offset of the face.
pub(super) fn step_vertex_plan(
    vertex: &Node<'_>,
    at: &VertexPoints<'_>,
    index: &BTreeMap<FaceId, usize>,
    faces: &[(FaceId, FacePlan)],
    edges: &BTreeMap<Image, &EdgePlan>,
    steps: &BTreeSet<EdgeId>,
    gaps: &Gaps,
) -> Result<VertexPlan, SkinError> {
    let splits = SkinError::VertexSplits(vertex.id());
    // A gap at a step is not covered.
    if vertex.is_drawn() {
        return Err(splits);
    }
    let corners = &at.corners;
    /// A point an end of a new edge reaches: where it lies, its parameter on the new curve and its tolerance.
    #[derive(Clone, Copy)]
    struct Reach {
        point: Vec3,
        at: f64,
        tol: f64,
    }
    // Per end of a new edge at the vertex, the points the corners of its faces end at, in the order of the corners.
    let mut reached: BTreeMap<(Image, usize), Vec<Reach>> = BTreeMap::new();
    for (corner, found) in corners.iter().zip(&at.points) {
        let keys = corner.ends(steps, gaps);
        let at_step = steps.contains(&corner.into.edge().id()) || steps.contains(&corner.out.edge().id());
        let Some(found) = found else {
            if at_step {
                return Err(splits);
            }
            continue;
        };
        for (k, key) in keys.into_iter().enumerate() {
            let plan = edges[&key.0];
            let (t, off) = at_point(plan, key.1, found.position, found.at[k]).ok_or(splits)?;
            if !passes(plan, off, vertex.tolerance()) {
                return Err(splits);
            }
            let tol = larger_tolerance(vertex.tolerance(), off);
            reached.entry(key).or_default().push(Reach {
                point: found.position,
                at: t,
                tol,
            });
        }
    }
    // Per end of a new edge: where it ends, its parameter there and the tolerance of that point. Points that coincide
    // within their tolerances are one, the first found; of points apart, the edge ends at the one it reaches first
    // towards the vertex, which its parameter there rises to where the end is its end and the curve runs with the old
    // one, or against it from its start.
    let mut ends: BTreeMap<(Image, usize), Reach> = BTreeMap::new();
    for (key, found) in reached {
        let rising = (key.1 == 1) != edges[&key.0].reversed;
        let mut first = found[0];
        for &other in &found[1..] {
            if other.point.coincides(first.point, first.tol + other.tol) {
                continue;
            }
            match (compare_parameters(other.at, first.at), rising) {
                (Comparison::Within, _) => return Err(splits),
                (Comparison::Less, true) | (Comparison::Greater, false) => first = other,
                (Comparison::Less, false) | (Comparison::Greater, true) => {}
            }
        }
        ends.insert(key, first);
    }
    // Every end of a new edge has its point: an edge none of whose corners has one would have to meet its neighbours
    // somewhere else.
    for corner in corners {
        for key in corner.ends(steps, gaps) {
            if !ends.contains_key(&key) {
                return Err(splits);
            }
        }
    }
    // The points: the ends that coincide within their tolerances are one.
    let mut points: Vec<(Vec3, f64)> = Vec::new();
    let mut on = BTreeMap::new();
    for (&key, end) in &ends {
        let k = place(&mut points, end.point, end.tol);
        on.insert(key, (k, end.at));
    }
    let point_of = |key: (Image, usize)| on[&key].0;
    // The lines between points: the split corners of faces without a step there, and the ends of the step faces.
    // Per line its ends, the faces whose corner it splits (with the lane after which it runs) and the steps it closes.
    struct Joined {
        ends: [usize; 2],
        faces: Vec<(FaceId, LaneId)>,
        steps: Vec<EdgeId>,
    }
    let mut lines: Vec<Joined> = Vec::new();
    let mut add = |ends: [usize; 2], face: Option<(FaceId, LaneId)>, step: Option<EdgeId>| {
        let same = |e: &[usize; 2]| (e[0] == ends[0] && e[1] == ends[1]) || (e[0] == ends[1] && e[1] == ends[0]);
        let at = match lines.iter().position(|line| same(&line.ends)) {
            Some(at) => at,
            None => {
                lines.push(Joined {
                    ends,
                    faces: Vec::new(),
                    steps: Vec::new(),
                });
                lines.len() - 1
            }
        };
        lines[at].faces.extend(face);
        lines[at].steps.extend(step);
    };
    for corner in corners {
        let [a, b] = corner.ends(steps, gaps);
        let (pa, pb) = (point_of(a), point_of(b));
        if pa != pb {
            add([pa, pb], Some((corner.face, corner.into.id())), None);
        }
    }
    // Per step at the vertex the ends of its two images there, one on each face.
    let mut images: BTreeMap<EdgeId, Vec<(Image, usize)>> = BTreeMap::new();
    for corner in corners {
        for (lane, entering) in [(corner.into, true), (corner.out, false)] {
            if steps.contains(&lane.edge().id()) {
                let key = lane_end(lane, entering, steps, gaps);
                let list = images.entry(lane.edge().id()).or_default();
                if !list.contains(&key) {
                    list.push(key);
                }
            }
        }
    }
    // Per step the parameters at which its two images end at the vertex.
    let mut step_ends: BTreeMap<EdgeId, [(Image, f64); 2]> = BTreeMap::new();
    for (step, ends) in images {
        let failed = SkinError::Steps(step);
        let [first, second] = ends[..] else {
            return Err(failed);
        };
        step_ends.insert(step, [first, second].map(|key| (key.0, on[&key].1)));
        let (p, q) = (point_of(first), point_of(second));
        if p == q {
            return Err(failed);
        }
        add([p, q], None, Some(step));
    }
    let is_at_rim = corners
        .iter()
        .flat_map(|corner| [corner.into, corner.out])
        .any(|lane| lanes_in(lane.edge(), index).len() == 1);
    let mut planned = Vec::with_capacity(lines.len());
    for Joined {
        ends,
        faces: on_faces,
        steps: on_steps,
    } in lines
    {
        // A corner of a face split where no step face closes it would leave a hole.
        let failed = on_steps.first().map_or(splits, |&step| SkinError::Steps(step));
        let is_rim = is_at_rim && on_faces.is_empty() && on_steps.len() == 1;
        if on_steps.is_empty() || on_faces.len() + on_steps.len() != 2 && !is_rim {
            return Err(failed);
        }
        let (from, to) = (points[ends[0]].0, points[ends[1]].0);
        let tol = floored_tolerance(larger_tolerance(points[ends[0]].1, points[ends[1]].1));
        let corner = match on_faces.first() {
            // Between a face and a step.
            Some(&(face, lane)) => {
                let edge = corners
                    .iter()
                    .flat_map(|corner| [corner.into, corner.out])
                    .map(|lane| lane.edge())
                    .find(|edge| edge.id() == on_steps[0])
                    .expect("a step closed at the vertex is an edge of a corner there");
                let image_ends = step_ends[&on_steps[0]];
                let (side, region) = step_side(edge, index, edges, image_ends, from.dist(to)).ok_or(failed)?;
                let corner = corners.iter().find(|corner| corner.into.id() == lane);
                let near = corner.expect("the lane a new edge hangs after ends a corner").place();
                let offset = &faces[index[&face]].1;
                let section =
                    section_between(OnSurface::offset(offset, near), &side, region, [from, to], tol).ok_or(failed)?;
                CornerPlan {
                    ends: if section.reversed { [ends[1], ends[0]] } else { ends },
                    curve: section.curve,
                    range: section.range,
                    faces: vec![(face, Hang::After(lane), section.pcurve)],
                    steps: on_steps,
                    tol: section.tol,
                }
            }
            // Between two steps, which end in one ruling, or at the rim.
            None => {
                let (line, length) = Line::from_to(from, to).ok_or(failed)?;
                CornerPlan {
                    ends,
                    curve: Curve::Line(line),
                    range: (0.0, length),
                    faces: Vec::new(),
                    steps: on_steps,
                    tol,
                }
            }
        };
        planned.push(corner);
    }
    Ok(VertexPlan {
        points,
        on,
        corners: planned,
        mitres: Vec::new(),
        free_end: None,
    })
}

/// The step face at the step edge `edge` ([`StepPlan`]) with the images `images` (each with its plan and its range):
/// the ruled side between the images of the edge on the images of its two faces ([`ruled_side`]), bounded by the two
/// images and by the corners that close it at the vertices of the edge ([`step_vertex_plan`]). Each image runs in it
/// against the lane of the image in its face, and the face lies left of its lanes, which tells its facing.
///
/// # Errors
/// [`SkinError::Steps`] where no side holds the images and the corners.
///
/// # Cost
/// That of [`ruled_side`].
pub(super) fn step_plan(
    edge: EdgeRef<'_>,
    index: &BTreeMap<FaceId, usize>,
    images: &[(Image, &EdgePlan, (f64, f64))],
    vertices: &BTreeMap<VertexId, &VertexPlan>,
) -> Result<StepPlan, SkinError> {
    let failed = SkinError::Steps(edge.id());
    let lanes = lanes_in(edge, index);
    let (&[a, b], &[image_a, image_b]) = (lanes.as_slice(), images) else {
        return Err(failed);
    };
    let image_on = |lane: LaneRef<'_>| -> Result<(Image, &EdgePlan, (f64, f64)), SkinError> {
        [image_a, image_b]
            .into_iter()
            .find(|(image, _, _)| *image == Image::Step(edge.id(), lane.face().id()))
            .ok_or(failed)
    };
    let (on_a, on_b) = (image_on(a)?, image_on(b)?);
    // The images run in the step against their lanes in the faces: the image on a from the vertex it ends at in a.
    let (dir_a, dir_b) = (a.direction().reversed(), b.direction().reversed());
    // The end of the edge at which the image on a ends, as it runs in the step.
    let end_a = match dir_a {
        Direction::Along => 1,
        Direction::Against => 0,
    };
    let vertex_at = |end: usize| if end == 1 { edge.end() } else { edge.start() };
    // The corner that closes the step at the end `end` of the edge: the vertex, its place there, and its direction in
    // the step, which leaves the end of the image that arrives there.
    let corner_at =
        |end: usize, arriving: (Image, &EdgePlan, (f64, f64))| -> Result<(VertexId, usize, Direction), SkinError> {
            let vertex = vertex_at(end).ok_or(failed)?;
            let plan = vertices[&vertex.id()];
            let k = plan
                .corners
                .iter()
                .position(|c| c.steps.contains(&edge.id()))
                .ok_or(failed)?;
            let from = plan.on[&(arriving.0, end)].0;
            let direction = if plan.corners[k].ends[0] == from {
                Direction::Along
            } else {
                Direction::Against
            };
            Ok((vertex.id(), k, direction))
        };
    let ring = edge.is_ring();
    let corners = if ring {
        Vec::new()
    } else {
        // At the end of the image on a, then at the other end, where the image on b arrives.
        vec![corner_at(end_a, on_a)?, corner_at(1 - end_a, on_b)?]
    };
    let tol = floored_tolerance(larger_tolerance(on_a.1.tol, on_b.1.tol));
    let closing: Vec<SideClosing<'_>> = corners
        .iter()
        .map(|&(vertex, k, _)| {
            let corner = &vertices[&vertex].corners[k];
            (&corner.curve, corner.range, tol)
        })
        .collect();
    let (curve_a, range_a) = (&on_a.1.curve, on_a.2);
    // The images keep the parameter of the edge.
    let along = (edge.t0(), edge.t1());
    // At the middle of what the step spans: the way from the image on a to that on b.
    let middle = (along.0 + along.1) / 2.0;
    let towards = on_b.1.curve.eval(middle) - on_a.1.curve.eval(middle);
    // The face lies left of its lanes: from the image on a towards that on b.
    let facing = |surface: &Surface, uv: Vec2| {
        let middle = (range_a.0 + range_a.1) / 2.0;
        let tangent = curve_a.derivatives(middle, 1).at(1);
        let tangent = match dir_a {
            Direction::Along => tangent,
            Direction::Against => -tangent,
        };
        match compare_exact(
            surface.normal(uv.x, uv.y).cross(tangent).dot(towards),
            0.0,
            "the direction into a step face from one image against the other image, which lies to one side of it",
        ) {
            Ordering::Greater => Some(Facing::Outward),
            Ordering::Less => Some(Facing::Inward),
            Ordering::Equal => None,
        }
    };
    let images = [
        SideImage::keeping(curve_a, range_a),
        SideImage::keeping(&on_b.1.curve, on_b.2),
    ];
    let side = ruled_side(a, along, &images, &closing, tol, facing).map_err(|_| failed)?;
    let [pcurve_a, pcurve_b] = side.images;
    let loops = if ring {
        vec![
            vec![(StepEdge::Image(on_a.0), dir_a, pcurve_a)],
            vec![(StepEdge::Image(on_b.0), dir_b, pcurve_b)],
        ]
    } else {
        let mut across = side.closing.into_iter();
        let (first, second) = (corners[0], corners[1]);
        vec![vec![
            (StepEdge::Image(on_a.0), dir_a, pcurve_a),
            (
                StepEdge::Corner(first.0, first.1),
                first.2,
                across.next().ok_or(failed)?,
            ),
            (StepEdge::Image(on_b.0), dir_b, pcurve_b),
            (
                StepEdge::Corner(second.0, second.1),
                second.2,
                across.next().ok_or(failed)?,
            ),
        ]]
    };
    Ok(StepPlan {
        edge: edge.id(),
        surface: side.surface,
        facing: side.facing,
        loops,
        deviation: side.deviation,
    })
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_2;

    use pm_geometry::{Cylinder, Frame, PCurveEval, Plane};
    use pm_numerics::{ANGULAR_RESOLUTION, LINEAR_RESOLUTION, cos, sin};

    use super::super::image::Carry;
    use super::*;

    /// The plan of a face that keeps its place on `surface`, over `region`.
    fn staying(surface: Surface, region: Box2) -> FacePlan {
        FacePlan {
            surface,
            carry: Carry::IDENTITY,
            shift: Vec2::ZERO,
            region,
            signed: 0.0,
            facing: Facing::Outward,
            identity: true,
            on_own: true,
            deviation: 0.0,
        }
    }

    /// The plane through `origin` with the normal `normal`, its u along `along`.
    fn plane(origin: Vec3, normal: Vec3, along: Vec3) -> Surface {
        Surface::Plane(Plane::new(Frame::new(origin, normal, along).expect("not parallel")))
    }

    #[test]
    fn two_points_in_two_planes_are_joined_by_the_line_between_them() {
        let ground = staying(
            plane(Vec3::ZERO, Vec3::Z, Vec3::X),
            Box2::new(Vec2::new(-50.0, -50.0), Vec2::new(50.0, 50.0)),
        );
        let side = plane(Vec3::new(3.0, 0.0, 0.0), Vec3::X, Vec3::Y);
        let (from, to) = (Vec3::new(3.0, 1.0, 0.0), Vec3::new(3.0, 5.0, 0.0));
        let between = |from, to| {
            let region = whole_domain(&side);
            section_between(
                OnSurface::offset(&ground, Vec2::ZERO),
                &side,
                region,
                [from, to],
                LINEAR_RESOLUTION,
            )
        };
        for (from, to) in [(from, to), (to, from)] {
            let found = between(from, to).expect("the line in which the planes meet");
            assert!(matches!(found.curve, Curve::Line(_)) && !found.reversed);
            assert!(found.range.0 == 0.0 && (found.range.1 - 4.0).abs() < 1e-12);
            for t in [0.0, 1.5, 4.0] {
                let point = found.curve.eval(t);
                assert!(point.dist(from + (to - from) * (t / 4.0)) < 1e-12);
                let uv = found.pcurve.eval(t);
                assert!(ground.surface.eval(uv.x, uv.y).dist(point) < 1e-12);
            }
        }
        assert!(between(from, from).is_none(), "one point");
    }

    #[test]
    fn two_points_on_a_curved_face_are_joined_by_its_section_with_the_side() {
        // A cylinder of radius 5 about z, and the plane z = 2 across it: between two points of the section a quarter
        // turn apart runs the arc between them, not the rest of the circle, in either order.
        let about = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let around = staying(
            Surface::Cylinder(Cylinder::new(about, 5.0)),
            Box2::new(Vec2::new(-1.0, -10.0), Vec2::new(3.0, 10.0)),
        );
        let side = plane(Vec3::new(0.0, 0.0, 2.0), Vec3::Z, Vec3::X);
        let at = |angle: f64| Vec3::new(5.0 * cos(angle), 5.0 * sin(angle), 2.0);
        let (from, to) = (at(0.0), at(FRAC_PI_2));
        let start = Vec2::new(0.0, 2.0);
        for ends in [[from, to], [to, from]] {
            let found = section_between(
                OnSurface::offset(&around, start),
                &side,
                whole_domain(&side),
                ends,
                LINEAR_RESOLUTION,
            )
            .expect("the arc in which they meet");
            let [from, to] = ends;
            let ends = [found.range.0, found.range.1].map(|t| found.curve.eval(t));
            let ends = if found.reversed { [ends[1], ends[0]] } else { ends };
            assert!(ends[0].dist(from) < 1e-9 && ends[1].dist(to) < 1e-9);
            let middle = found.curve.eval((found.range.0 + found.range.1) / 2.0);
            assert!(
                middle.dist(at(FRAC_PI_2 / 2.0)) < 5.0 * ANGULAR_RESOLUTION,
                "{middle:?}"
            );
        }
        // Two points that no section joins: the plane x = 9 passes beside the cylinder.
        let beside = plane(Vec3::new(9.0, 0.0, 0.0), Vec3::X, Vec3::Y);
        let region = whole_domain(&beside);
        assert!(
            section_between(
                OnSurface::offset(&around, start),
                &beside,
                region,
                [from, to],
                LINEAR_RESOLUTION
            )
            .is_none()
        );
    }
}
