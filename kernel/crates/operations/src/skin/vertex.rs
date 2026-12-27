//! The new points of a vertex of a skin: first those its corners end at, from the old geometry alone
//! ([`vertex_points`]), then its place on the new edges ([`vertex_plan`]).

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{CurveEval, Surface, SurfaceEval};
use pm_numerics::{
    Box2, Comparison, LINEAR_RESOLUTION, MAX_LOCAL_TOL, Range, Vec2, Vec3, classify, compare_exact,
    exceeds_local_tolerance, larger_tolerance,
};
use pm_topology::{EdgeId, FaceId, LaneRef, VertexId, VertexRef, World};
use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};

use super::beside::KnownEdges;
use super::corner::{CornerPoint, corner_point};
use super::drawn::reach_around;
use super::edge::lever;
use super::gap::{Gaps, Node};
use super::kind::{EdgeKind, FACES_OF_A_JOIN, free_crease_end};
use super::lanes::{Corner, corners_at, lanes_in, place_of};
use super::mitre::{FanEnds, end_in_one_point, mitred_plan, rim_ends, step_ends};
use super::moving::Moving;
use super::plan::{EdgePlan, FacePlan, Image, VertexPlan, at_point, passes};
use super::split::split_vertex_plan;
use super::step::step_vertex_plan;
use super::{SkinError, split};

/// The place of `point` among `points` (each with its tolerance): that of one it coincides with within both
/// tolerances, which takes the larger of them, or a new one.
pub(super) fn place(points: &mut Vec<(Vec3, f64)>, point: Vec3, tol: f64) -> usize {
    match points.iter().position(|&(p, own)| p.coincides(point, own + tol)) {
        Some(k) => {
            points[k].1 = larger_tolerance(points[k].1, tol);
            k
        }
        None => {
            points.push((point, tol));
            points.len() - 1
        }
    }
}

/// The points a vertex has so far, with the ends of the new edges at them ([`VertexPlan::points`], [`VertexPlan::on`]).
#[derive(Default)]
pub(super) struct PlacedEnds {
    pub(super) points: Vec<(Vec3, f64)>,
    pub(super) on: BTreeMap<(Image, usize), (usize, f64)>,
}

impl PlacedEnds {
    /// Lets the end `key` of a new edge, whose new curve is `plan`, end at `point`, a point of the vertex known to
    /// `tol`: at the parameter [`at_point`] gives (`known` that of an image).
    ///
    /// # Errors
    /// [`SkinError::EdgeLost`] with the edge where its new curve does not run through the point.
    ///
    /// # Cost
    /// That of [`at_point`].
    pub(super) fn end(
        &mut self,
        plan: &EdgePlan,
        key: (Image, usize),
        (point, tol): (Vec3, f64),
        known: Option<f64>,
    ) -> Result<(), SkinError> {
        let lost = SkinError::EdgeLost(key.0.edge());
        let (t, off) = at_point(plan, key.1, point, known).ok_or(lost)?;
        if !passes(plan, off, tol) {
            return Err(lost);
        }
        let k = place(&mut self.points, point, larger_tolerance(tol, off));
        self.on.insert(key, (k, t));
        Ok(())
    }
}

/// An image shared by all Edges at a Vertex. A sliding end follows the moving Face
/// and can trim the Edges on the stationary Faces. Established by [`vertex_points`].
#[derive(Clone, Copy)]
struct VertexImage {
    point: Vec3,
    tolerance: f64,
    slides: bool,
}

/// What ends the offsets of the faces around a vertex, found before any new edge by [`vertex_points`].
pub(super) enum Ends<'w> {
    /// The rule of [`super::mitre`], at a vertex of the boundary or at the end of a step.
    Mitred(FanEnds<'w>),
    /// At a vertex of the boundary beside an edge whose faces cut into each other: the one point in which the images of
    /// the two boundary edges meet the new edge ([`end_in_one_point`]).
    OnePoint,
    /// At such a vertex: nothing this skin covers ([`SkinError::OverlapsAtRim`]).
    Overlapping,
    /// The points its corners end at, or its common image.
    Corners,
}

/// The corners of the faces of a skin at a vertex with the points they end at, found before any new edge.
pub(super) struct VertexPoints<'w> {
    /// The common image of the Vertex and its tolerance, where every new Edge runs
    /// through it and no corner needs a Point of its own.
    image: Option<VertexImage>,
    /// The corners, in the order of [`corners_at`].
    pub(super) corners: Vec<Corner<'w>>,
    /// The faces around the vertex as its split reads them: a fan or an annulus; none where they are neither.
    pub(super) around: Option<split::Around<'w>>,
    /// What ends the offsets of the faces.
    ends: Ends<'w>,
    /// Per corner the point it ends at ([`corner_point`]); none where it has none, and at [`Ends::Mitred`].
    pub(super) points: Vec<Option<CornerPoint>>,
    /// Where the corners end at different points around a closed fan, or one of them has no point, and around an
    /// annulus: the points three of its faces meet in ([`split::triples`]).
    pub(super) triples: split::Triples,
    /// The pairs of faces at the vertex that are one face of the image ([`Moving::is_one_with`]), the lower ID first.
    pub(super) ones: BTreeSet<(FaceId, FaceId)>,
}

impl VertexPoints<'_> {
    /// At a failed open fan, a free rim can already have passed its far end. One corner
    /// fixes the near parameter on the rim image and the common image at the other Vertex
    /// keeps the original parameter. A missing meeting at another corner does not affect
    /// that interval. Report the lowest Edge ID among such collapses.
    ///
    /// # Cost
    /// A pass over the incident Lanes with map lookups and one Curve evaluation per candidate.
    pub(super) fn collapsed_rim(
        &self,
        world: &World,
        tol: f64,
        gaps: &Gaps,
        steps: &BTreeSet<EdgeId>,
        edges: &BTreeMap<Image, &EdgePlan>,
        nodes: &BTreeMap<VertexId, &VertexPoints<'_>>,
    ) -> Option<EdgeId> {
        if !matches!(self.around, Some(split::Around::Fan(_, false))) {
            return None;
        }
        let mut collapsed = None;
        for (corner, point) in self.corners.iter().zip(&self.points) {
            let Some(point) = point else { continue };
            for (i, (image, end)) in corner.ends(steps, gaps).into_iter().enumerate() {
                let plan = edges[&image];
                if plan.lanes.len() != 1 || plan.span.is_some() || steps.contains(&image.edge()) {
                    continue;
                }
                let Some(far) = gaps.ends(world.edge(image.edge()))[1 - end] else {
                    continue;
                };
                if nodes[&gaps.node_of(far.id())].image.is_none() {
                    continue;
                }
                let Some((t, off)) = at_point(plan, end, point.position, point.at[i]) else {
                    continue;
                };
                let mut ends = plan.at;
                ends[end] = t;
                if passes(plan, off, tol) && plan.ordered_range((ends[0], ends[1])).is_none() {
                    collapsed = Some(collapsed.map_or(image.edge(), |id: EdgeId| id.min(image.edge())));
                }
            }
        }
        collapsed
    }
}

/// Per corner of `corners` the image of the vertex its lane that arrives ends at under the image of its face (`moving`,
/// by `index`), and how far that image moves the vertex.
///
/// # Preconditions
/// Every corner lies at a node: its lane that arrives ends at a vertex.
///
/// # Cost
/// Per corner an evaluation of its curve in the parameter plane and the displacement of its face there.
pub(super) fn corner_images(
    corners: &[Corner<'_>],
    index: &BTreeMap<FaceId, usize>,
    moving: &[Moving],
) -> Vec<(Vec3, f64)> {
    corners
        .iter()
        .map(|corner| {
            let at = corner
                .into
                .end_vertex()
                .expect("a corner at a node has a lane that ends at a vertex of the node")
                .point();
            let uv = corner.place();
            let face = &moving[index[&corner.face]];
            (at + face.displacement(uv), face.moves(uv))
        })
        .collect()
}

/// The common image of a group of corners where no gap draws several vertices together and the images under the
/// faces of the group ([`corner_images`]) agree within the linear resolution. The result is the
/// image under the first. None otherwise.
///
/// # Preconditions
/// `images` gives the images of a nonempty group.
///
/// # Cost
/// O(corners).
pub(super) fn one_image(node: &Node<'_>, mut images: impl Iterator<Item = Vec3>) -> Option<Vec3> {
    let first = images.next().expect("a group of corners has at least one image");
    (!node.is_drawn() && images.all(|image| image.coincides(first, LINEAR_RESOLUTION))).then_some(first)
}

/// The points of the new vertex of `node` ([`VertexPoints`]), from the old geometry alone: the image of a vertex where
/// the images under its Faces agree within the linear resolution or share a free crease end
/// ([`one_image`], [`free_crease_end`]); otherwise,
/// and at a node of several vertices, per corner of a face the point it ends at ([`corner_point`], with the points of
/// what is known of the edges, `known`). Where the corners end at different points around a closed fan without
/// a step, or one of them has no point, also the points every three faces of the fan meet in; around an annulus
/// without a step the points where the edge at each corner of a cycle meets each face of the other cycle
/// ([`split::triples`]). At a node of several vertices a point sought around the node counts only within the reach of
/// each of its faces: the image of the box of the face in the parameter plane of its base surface with the feet of the
/// vertices of the node on it, and the room of the longest distance around the node beside it. A point of an annulus
/// is where an edge grows to from its end along its curve, the nearest place it meets the face, and needs no reach.
///
/// # Cost
/// Per corner the image of the vertex; where they differ one point problem per corner, and for a closed fan that may
/// split one per triple of its faces.
pub(super) fn vertex_points<'w>(
    node: &Node<'w>,
    gaps: &Gaps,
    index: &BTreeMap<FaceId, usize>,
    moving: &[Moving],
    known: KnownEdges<'_>,
) -> VertexPoints<'w> {
    let KnownEdges { kinds, places, .. } = known;
    let corners = corners_at(node, index, gaps);
    let images = corner_images(&corners, index, moving);
    let reach = images.iter().fold(0.0, |most, (_, moves)| lever(most, *moves));
    let common = one_image(node, images.iter().map(|&(point, _)| point)).map(|p| (p, node.tolerance()));
    let free = || {
        let (id, point) = free_crease_end(node, &corners, &images, index, moving)?;
        (kinds.get(&id) == Some(&EdgeKind::Image)).then_some(point)
    };
    // At a sliding contact all moving Faces must take the Vertex to one place.
    // The stationary Edges there must still pass through it within tolerance.
    let sliding = || {
        let at_slide = corners.iter().any(|c| {
            [c.into, c.out]
                .iter()
                .any(|l| matches!(kinds.get(&l.edge().id()),Some(EdgeKind::Slide(id)) if l.id()==*id))
        });
        if !at_slide {
            return None;
        }
        let moved = corners
            .iter()
            .zip(&images)
            .filter_map(|(c, &(p, _))| (!moving[index[&c.face]].identity).then_some(p));
        one_image(node, moved).map(|point| VertexImage {
            point,
            tolerance: node.tolerance(),
            slides: true,
        })
    };
    if let Some(image) = common
        .or_else(free)
        .map(|(point, tolerance)| VertexImage {
            point,
            tolerance,
            slides: false,
        })
        .or_else(sliding)
    {
        return VertexPoints {
            image: Some(image),
            ends: Ends::Corners,
            points: corners.iter().map(|_| None).collect(),
            corners,
            around: None,
            triples: split::Triples::new(),
            ones: BTreeSet::new(),
        };
    }
    let around = split::around(node, index, gaps);
    let mut ends = match &around {
        Some(split::Around::Fan(fan, false)) if !node.is_drawn() => rim_ends(node, fan, gaps, index, moving, known),
        Some(split::Around::Fan(fan, true)) if !node.is_drawn() => {
            step_ends(node, fan, gaps, index, moving, known).map_or(Ends::Corners, Ends::Mitred)
        }
        _ => Ends::Corners,
    };
    if let Ends::Mitred(_) = ends {
        return VertexPoints {
            image: None,
            ends,
            points: corners.iter().map(|_| None).collect(),
            corners,
            around,
            triples: split::Triples::new(),
            ones: BTreeSet::new(),
        };
    }
    // Around a gap a face reaches over itself and the gap beside it, and no further: its box in its parameter plane
    // with the feet of the vertices of the node, and the room of the longest distance around it. The surfaces of
    // faces at the two ends of a long gap may meet far from both; such a point is none of the node.
    let reaches: Vec<(FaceId, &Surface, Box2)> = if node.is_drawn() {
        corners
            .iter()
            .map(|corner| {
                let face = &moving[index[&corner.face]];
                // The two ends of the corner on the face: where its lane that arrives ends and where the one that
                // leaves starts, at the two sides of the gap.
                let ends = [corner.place(), place_of(corner.out, false)].map(|uv| face.carry.point(uv));
                // The foot of a vertex of the gap is sought from the end of the corner nearer to it.
                let feet = node.vertices().iter().map(|vertex| {
                    let off = |uv: Vec2| face.surface.eval(uv.x, uv.y).dist(vertex.point());
                    let near = match compare_exact(
                        off(ends[1]),
                        off(ends[0]),
                        "distances of the two ends of a corner from a vertex, the nearer of which is taken; a tie \
                         keeps the first",
                    ) {
                        Ordering::Less => ends[1],
                        Ordering::Equal | Ordering::Greater => ends[0],
                    };
                    (vertex.point(), near)
                });
                (corner.face, &face.surface, reach_around(face, feet, reach))
            })
            .collect()
    } else {
        Vec::new()
    };
    let reached = |feet: &[(FaceId, Vec2)]| {
        feet.iter().all(|&(face, uv)| {
            reaches
                .iter()
                .filter(|(of, ..)| *of == face)
                .all(|&(_, surface, held)| surface.region_holds(held, uv))
        })
    };
    let points: Vec<Option<CornerPoint>> = corners
        .iter()
        .map(|corner| corner_point(node, gaps, corner, index, moving, known).filter(|found| reached(&found.feet)))
        .collect();
    let at_step = corners.iter().any(|corner| {
        [corner.into, corner.out]
            .iter()
            .any(|lane| kinds[&gaps.kept_of(lane.edge().id())] == EdgeKind::Step)
    });
    if let (Ends::Overlapping, Some(split::Around::Fan(fan, _))) = (&ends, &around)
        && let [first, second] = &fan[..]
    {
        // Where the images of the two boundary edges reach the new edge.
        let found = |corner: &Corner<'_>, side: usize| {
            let k = corners.iter().position(|c| c.into.id() == corner.into.id())?;
            points[k].as_ref()?.at[side]
        };
        if let (Some(from), Some(to)) = (found(first, 0), found(second, 1))
            && end_in_one_point(node, [first, second], index, moving, [from, to])
        {
            ends = Ends::OnePoint;
        }
    }
    let mut apart = Vec::new();
    for found in points.iter().flatten() {
        place(&mut apart, found.position, node.tolerance());
    }
    let undecided = points.iter().any(Option::is_none);
    let annulus = matches!(around, Some(split::Around::Annulus(_)));
    let mut triples = match (&around, (apart.len() > 1 || undecided || annulus) && !at_step) {
        (Some(around), true) => {
            let at = split::Known {
                kinds,
                places,
                corners: &corners,
                points: &points,
            };
            split::triples(node, gaps, index, moving, around, &at)
        }
        _ => split::Triples::new(),
    };
    triples.retain(|key, triple| matches!(key, split::Triangle::AtSide(..)) || reached(triple.feet()));
    if let Some(around) = &around {
        split::placed_on_images(&mut triples, node, gaps, index, moving, kinds, around);
    }
    let faces: BTreeSet<FaceId> = corners.iter().map(|corner| corner.face).collect();
    let ones = faces
        .iter()
        .flat_map(|&a| faces.range(a..).skip(1).map(move |&b| (a, b)))
        .filter(|&(a, b)| moving[index[&a]].is_one_with(&moving[index[&b]]))
        .collect();
    VertexPoints {
        image: None,
        ends,
        corners,
        around,
        points,
        triples,
        ones,
    }
}

/// The faces, and the edges, at each vertex of a pair that meets ([`met_with`]): three, a closed fan of three faces,
/// each a loop of two sides between the two vertices (the wedge of three lenses where the rim of a column crosses a
/// ball).
const FACES_OF_A_MET_PAIR: usize = 3;

/// The lanes of the loop of each face at a met pair: two, the two sides of a lens between the two vertices.
const SIDES_OF_A_LENS: usize = 2;

/// The rings of a band, each the loop of one face around it: two.
pub(super) const SIDES_OF_A_BAND: usize = 2;

/// The vertex that met `vertex` and is gone with it, by the rule of [`super::gap`]: the images of the faces at each
/// have no point near it (`points`, by node: no image, no corner that ends at a point, no point of three faces,
/// [`VertexPoints`]); the two are vertices of no gap and different; every edge at either runs between the two,
/// [`FACES_OF_A_MET_PAIR`] of them, each between two faces of the skin (`index` by their IDs), no step (`kinds`) and no
/// edge of the gaps; the two have the same [`FACES_OF_A_MET_PAIR`] faces, each with a loop of exactly two lanes between
/// them. None otherwise.
///
/// # Cost
/// O(edges and faces at the two vertices · lanes of those faces).
pub(super) fn met_with(
    vertex: VertexRef<'_>,
    points: &BTreeMap<VertexId, &VertexPoints<'_>>,
    index: &BTreeMap<FaceId, usize>,
    gaps: &Gaps,
    kinds: &BTreeMap<EdgeId, EdgeKind>,
) -> Option<VertexId> {
    let world = vertex.world();
    let no_point = |id: VertexId| {
        !gaps.is_met(id)
            && !gaps.node(world, id).is_drawn()
            && points.get(&id).is_some_and(|at| {
                at.image.is_none()
                    && matches!(at.ends, Ends::Corners)
                    && at.points.iter().all(Option::is_none)
                    && at.triples.is_empty()
            })
    };
    if !no_point(vertex.id()) {
        return None;
    }
    let edges: BTreeSet<EdgeId> = vertex.edges().map(|edge| edge.id()).collect();
    let mut other = None;
    for &id in &edges {
        let edge = world.edge(id);
        let (Some(start), Some(end)) = (edge.start(), edge.end()) else {
            return None;
        };
        let far = if start.id() == vertex.id() {
            end.id()
        } else {
            start.id()
        };
        let held = gaps.holds_edge(id) || gaps.kept_of(id) != id || gaps.drawn_into(id).is_some();
        if far == vertex.id()
            || other.is_some_and(|other| other != far)
            || held
            || lanes_in(edge, index).len() != FACES_OF_A_JOIN
            || kinds.get(&id).is_none_or(|&kind| kind == EdgeKind::Step)
        {
            return None;
        }
        other = Some(far);
    }
    let other = world.vertex(other?);
    let faces_of = |at: VertexRef<'_>| at.faces().map(|face| face.id()).collect::<BTreeSet<FaceId>>();
    let faces = faces_of(vertex);
    let between = |face: FaceId| {
        world.face(face).loops().any(|lane_loop| {
            let lanes: Vec<LaneRef<'_>> = lane_loop.lanes().collect();
            lanes.len() == SIDES_OF_A_LENS && lanes.iter().all(|lane| edges.contains(&lane.edge().id()))
        })
    };
    let pair = edges.len() == FACES_OF_A_MET_PAIR
        && other.edges().map(|edge| edge.id()).collect::<BTreeSet<EdgeId>>() == edges
        && faces.len() == FACES_OF_A_MET_PAIR
        && faces_of(other) == faces
        && faces.iter().all(|face| index.contains_key(face) && between(*face))
        && no_point(other.id());
    pair.then(|| other.id())
}

/// The new place of `vertex` ([`VertexPlan`]) from the points its corners end at (`at`, [`vertex_points`]) and its new
/// edges. Where every face of the skin at it moves by one distance and their images of it agree, its image, through
/// which every new edge runs: an image with the parameter of the old end, a branch at the foot of the image. At the
/// boundary of a sheet and at the end of a step the rule of [`super::mitre`] ([`mitred_plan`]), where it gives an end.
/// Where a step edge ends at it otherwise, the rule of steps ([`step_vertex_plan`]). Where every corner that has a
/// point ends at one point, that point, through which every new edge of the vertex runs within its tolerance
/// ([`one_point`]), unless the faces around it are an annulus, whose new edges run between its points. Otherwise the
/// vertex splits ([`split_vertex_plan`]).
///
/// # Errors
/// [`SkinError::VertexSplits`] where the vertex has no point and splits by no rule, or where its new edges end farther
/// from its point than the largest local tolerance; [`SkinError::OverlapsAtRim`] at a
/// vertex of the boundary where the offsets of two faces that cut into each other end apart; [`SkinError::EdgeLost`]
/// where the branch of a new edge does not run through the image of the vertex (it ends before it); those of
/// [`step_vertex_plan`].
///
/// # Cost
/// One projection per branch end. An open fan whose ends disagree can also need
/// a Curve intersection at each free end ([`CornerPoint::on_curves`]).
pub(super) fn vertex_plan(
    vertex: &Node<'_>,
    gaps: &Gaps,
    at: &VertexPoints<'_>,
    index: &BTreeMap<FaceId, usize>,
    faces: &[(FaceId, FacePlan)],
    edges: &BTreeMap<Image, &EdgePlan>,
    steps: &BTreeSet<EdgeId>,
) -> Result<VertexPlan, SkinError> {
    match &at.ends {
        Ends::Mitred(ends) => return mitred_plan(vertex, ends, gaps, index, faces, edges, steps),
        Ends::Overlapping => return Err(SkinError::OverlapsAtRim(vertex.id())),
        Ends::OnePoint | Ends::Corners => {}
    }
    if at.corners.iter().any(|corner| {
        [corner.into, corner.out]
            .iter()
            .any(|lane| steps.contains(&lane.edge().id()))
    }) {
        return step_vertex_plan(vertex, at, index, faces, edges, steps, gaps);
    }
    if let Some(VertexImage {
        point: image,
        tolerance: tol,
        slides,
    }) = at.image
    {
        // Every curve at the vertex is an image, with the parameter of the old one, or a branch, which has to run
        // through the image: there the foot of the image, within the tolerances of both. The tolerance of the image
        // covers the ends of all of them, up to the largest local one: normals that differ within the tolerance of the
        // vertex move the ends of the edges apart by a little more than they were.
        let mut on = BTreeMap::new();
        let mut covers = tol;
        for corner in &at.corners {
            for key in corner.ends(steps, gaps) {
                if on.contains_key(&key) {
                    continue;
                }
                let plan = edges[&key.0];
                let own = plan.at[key.1];
                let gap = |t: f64| plan.curve.eval(t).dist(image);
                let (t, off) = match plan.span {
                    None if slides && classify(gap(own), tol + plan.tol) == Comparison::Greater => {
                        let (t, off) = plan.curve.project(image, plan.at[0], plan.at[1]);
                        if !passes(plan, off, tol) {
                            return Err(SkinError::EdgeLost(key.0.edge()));
                        }
                        (t, off)
                    }
                    None => (own, gap(own)),
                    Some(_) => {
                        let lost = SkinError::EdgeLost(key.0.edge());
                        let (t, off) = at_point(plan, key.1, image, None).ok_or(lost)?;
                        if !passes(plan, off, vertex.tolerance()) {
                            return Err(lost);
                        }
                        (t, off)
                    }
                };
                covers = larger_tolerance(covers, off);
                if exceeds_local_tolerance(covers) {
                    return Err(SkinError::VertexSplits(vertex.id()));
                }
                on.insert(key, (0, t));
            }
        }
        return Ok(VertexPlan {
            points: vec![(image, covers)],
            on,
            corners: Vec::new(),
            mitres: Vec::new(),
        });
    }
    // Around an annulus the new edges run between the points of its two cycles.
    if !matches!(at.around, Some(split::Around::Annulus(_))) {
        // At the free ends of a fan the surfaces may pass within tolerance well before the
        // images of the rim reach the actual branch. Intersect the curves themselves there.
        let refines = match at.around {
            Some(split::Around::Fan(_, false)) => &[false, true][..],
            _ => &[false],
        };
        let tol = vertex.tolerance();
        let one = |reach| {
            let mut ways = refines.iter();
            ways.find_map(|&refine| one_point(at, edges, steps, gaps, tol, reach, refine))
        };
        let crossing = || match at.around {
            Some(split::Around::Fan(_, true)) => steepest_crossing(at, edges, steps, gaps, tol),
            _ => None,
        };
        // Points as near to each other as the old vertex is known are one before any that need a larger tolerance, and
        // so is the place where two new edges cross.
        if let Some(plan) = one(tol).or_else(crossing).or_else(|| one(MAX_LOCAL_TOL)) {
            return Ok(plan);
        }
    }
    if let Ends::OnePoint = at.ends {
        return Err(SkinError::OverlapsAtRim(vertex.id()));
    }
    split_vertex_plan(vertex, gaps, at, index, faces, edges)
}

impl CornerPoint {
    /// The meeting on the new curves at a free rim that reaches a sharp join. The search
    /// spans the rim and the extension up to the point found on the other surface. Among
    /// meetings take the one nearest to that point on the rim and its foot on the branch.
    /// No meeting if the curves stay apart. Other corners keep their position.
    ///
    /// # Cost
    /// One projection per free end and a Curve intersection only if the
    /// branch misses that end.
    fn on_curves(&self, pair: [&EdgePlan; 2]) -> Option<(Vec3, [Option<f64>; 2])> {
        let kept = match self.at {
            [Some(_), None] => 0,
            [None, Some(_)] => 1,
            _ => return Some((self.position, self.at)),
        };
        let rim = pair[kept];
        if rim.lanes.len() != 1 {
            return Some((self.position, self.at));
        }
        let join = pair[1 - kept];
        let (lo, hi) = join.span?;
        let (foot, off) = join.curve.project(self.position, lo, hi);
        if passes(join, off, rim.tol) {
            return Some((self.position, self.at));
        }
        let t = self.at[kept]?;
        rim.curve.domain(t, t).range?;
        let range = Range::hull([rim.at[0], rim.at[1], t])?;
        let range = rim.curve.domain(range.lo(), range.hi()).range?;
        let (at, _, _) = rim
            .curve
            .meeting_near(
                (range.lo(), range.hi()),
                &join.curve,
                (lo, hi),
                rim.tol + join.tol,
                (t, foot),
            )
            .ok()??;
        let mut places = self.at;
        places[kept] = Some(at);
        Some((rim.curve.eval(at), places))
    }
}

/// The one point for `places`: the first where all coincide with it within the linear resolution, otherwise the centre
/// of the smallest ball around them ([`Vec3::smallest_ball`]), from which the farthest place is as near as it can be.
/// With it the radius, how far the places lie from it at most. None without a place.
///
/// # Cost
/// That of [`Vec3::smallest_ball`].
pub(super) fn middle_of(places: &[Vec3]) -> Option<(Vec3, f64)> {
    let first = *places.first()?;
    if places.iter().all(|place| place.coincides(first, LINEAR_RESOLUTION)) {
        return Some((first, LINEAR_RESOLUTION));
    }
    Vec3::smallest_ball(places)
}

/// The plan where the corners end at points within `reach` of one point ([`middle_of`]) and every new edge runs through
/// it: past it no farther than a corner lies from it, besides `tol`, the tolerance of the old vertex, and its own. With
/// `refine`, locate free ends on the actual intersection curves. Each image retains its parameter from the corner that
/// found it. Each branch uses the foot of the common point. The new vertex takes the tolerance that holds the ends of
/// all its edges, at least `tol`; none where it exceeds the largest local tolerance ([`exceeds_local_tolerance`]).
///
/// # Cost
/// The common point, a projection per branch end, plus [`CornerPoint::on_curves`] when refining.
fn one_point(
    at: &VertexPoints<'_>,
    edges: &BTreeMap<Image, &EdgePlan>,
    steps: &BTreeSet<EdgeId>,
    gaps: &Gaps,
    tol: f64,
    reach: f64,
    refine: bool,
) -> Option<VertexPlan> {
    let mut known: BTreeMap<(Image, usize), f64> = BTreeMap::new();
    // When the two Faces of a vanished lens already meet beyond a corner,
    // the corner divides two intervals of the same intersection. The Face of least
    // ID supplies the station. Both Curves must contain it, as checked below.
    let seam = match &at.corners[..] {
        [a, b]
            if at
                .points
                .iter()
                .all(|p| p.as_ref().is_some_and(|p| p.at.iter().all(Option::is_none)))
                && a.ends(steps, gaps)
                    .iter()
                    .any(|(i, _)| gaps.drawn_into(i.edge()).is_some())
                && a.ends(steps, gaps)
                    .iter()
                    .all(|key| b.ends(steps, gaps).contains(key) && edges[&key.0].span.is_some()) =>
        {
            Some(a.face.min(b.face))
        }
        _ => None,
    };
    let mut places = Vec::with_capacity(at.corners.len());
    for (corner, found) in at.corners.iter().zip(&at.points) {
        if seam.is_some_and(|face| face != corner.face) {
            continue;
        }
        let Some(found) = found else { continue };
        let ends = corner.ends(steps, gaps);
        let (position, parameters) = if refine {
            found.on_curves(ends.map(|key| edges[&key.0]))?
        } else {
            (found.position, found.at)
        };
        places.push(position);
        for (key, parameter) in ends.into_iter().zip(parameters) {
            if let Some(t) = parameter {
                known.entry(key).or_insert(t);
            }
        }
    }
    let (point, apart) = middle_of(&places)?;
    if classify(apart, larger_tolerance(tol, reach)) == Comparison::Greater {
        return None;
    }
    through_point(
        at,
        edges,
        steps,
        gaps,
        (point, tol, larger_tolerance(tol, apart)),
        &known,
    )
}

/// The plan of a closed fan where every new edge runs through the point in which two of them cross, though the point
/// its faces were found to meet in lies beside them ([`one_point`]).
///
/// Beside a touch of two of the faces the images of both lie on each other within the tolerances, and every point there
/// at the distance of a third face is a point of the three. The new edge between the two is one curve through that
/// zone, which crosses the third face at one place. Of the corners at which two new edges meet that are branches, the
/// one whose edges cross at the largest angle gives the point; at the corner between the two faces that touch the
/// edges run along each other and tell none.
///
/// # Cost
/// Two projections per corner, the meeting of two curves over their whole length, and one projection per end.
fn steepest_crossing(
    at: &VertexPoints<'_>,
    edges: &BTreeMap<Image, &EdgePlan>,
    steps: &BTreeSet<EdgeId>,
    gaps: &Gaps,
    tol: f64,
) -> Option<VertexPlan> {
    let mut steepest: Option<(f64, [&EdgePlan; 2], [f64; 2])> = None;
    for (corner, found) in at.corners.iter().zip(&at.points) {
        let Some(found) = found else { continue };
        let pair = corner.ends(steps, gaps).map(|key| edges[&key.0]);
        let [Some(first), Some(second)] = pair.map(|plan| plan.span) else {
            continue;
        };
        let feet = [
            pair[0].curve.project(found.position, first.0, first.1).0,
            pair[1].curve.project(found.position, second.0, second.1).0,
        ];
        let [Some(a), Some(b)] = [0, 1].map(|k| pair[k].curve.derivatives(feet[k], 1).at(1).normalized()) else {
            continue;
        };
        let sine = a.cross(b).length();
        if steepest.is_none_or(|(most, ..)| {
            compare_exact(
                sine,
                most,
                "sines between the two new edges of a corner, the largest of which is taken; a tie keeps the first",
            ) == Ordering::Greater
        }) {
            steepest = Some((sine, pair, feet));
        }
    }
    let (_, [first, second], [t, s]) = steepest?;
    let (within, first_span, second_span) = (first.tol + second.tol, first.span?, second.span?);
    let (at_first, _, _) = first
        .curve
        .meeting_near(first_span, &second.curve, second_span, within, (t, s))
        .ok()??;
    through_point(
        at,
        edges,
        steps,
        gaps,
        (first.curve.eval(at_first), tol, tol),
        &BTreeMap::new(),
    )
}

/// The plan of a vertex whose one point is `point`: every new edge at it ends there, an image at its parameter in
/// `known`, a branch at the foot of the point. None where an edge runs past the point by more than `held` besides its
/// own tolerance. The new vertex takes the tolerance that holds the ends of all its edges, at least `tol`; none where
/// it exceeds the largest local tolerance ([`exceeds_local_tolerance`]).
///
/// # Cost
/// One projection per branch end.
fn through_point(
    at: &VertexPoints<'_>,
    edges: &BTreeMap<Image, &EdgePlan>,
    steps: &BTreeSet<EdgeId>,
    gaps: &Gaps,
    (point, tol, held): (Vec3, f64, f64),
    known: &BTreeMap<(Image, usize), f64>,
) -> Option<VertexPlan> {
    let mut tol = tol;
    let mut on = BTreeMap::new();
    for corner in &at.corners {
        for key in corner.ends(steps, gaps) {
            if on.contains_key(&key) {
                continue;
            }
            let plan = edges[&key.0];
            let (t, off) = at_point(plan, key.1, point, known.get(&key).copied())?;
            if !passes(plan, off, held) {
                return None;
            }
            tol = larger_tolerance(tol, off);
            on.insert(key, (0, t));
        }
    }
    if exceeds_local_tolerance(tol) {
        return None;
    }
    Some(VertexPlan {
        points: vec![(point, tol)],
        on,
        corners: Vec::new(),
        mitres: Vec::new(),
    })
}
