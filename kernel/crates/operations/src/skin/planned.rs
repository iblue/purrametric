//! The order in which the plan of a skin is made ([`planned`]), with the gaps found on the way: a face that keeps no
//! region is left out, and the plan is made again around it. The same way around faces deleted from a body is their
//! patch ([`patched`]).

use pm_geometry::CurveContinuation;
use pm_numerics::{Vec3, equal_exact, exceeds_local_tolerance, floored_tolerance, larger_tolerance};
use pm_topology::{EdgeId, FaceId, LaneId, VertexId, World};
use pm_trace::{Module, Span, Trace};
use std::collections::{BTreeMap, BTreeSet};

use super::beside::{Beside, KnownEdges, Reaching, beside, on_bisector, reaches_farther};
use super::corner::corner_ends;
use super::drawn::{drawn_beside, images_meet};
use super::edge::{KnownPoints, edge_plan, new_range, run_on_tolerance};
use super::gap::{Gaps, keeps_no_region};
use super::image::FaceImage;
use super::kind::{EdgeKind, edge_kinds, hold_parted_image, is_crease_in};
use super::lanes::{lanes_around, lanes_in};
use super::loops::{LoopSides, loop_sides};
use super::mitre::{Closed, mitre_face};
use super::moving::{Moving, largest_distance};
use super::needed::{Needed, face_plan};
use super::plan::{EdgePlan, FacePlan, Image, Plan, VertexPlan};
use super::reach::used_up;
use super::step::step_plan;
use super::swept::swept_faces;
use super::vertex::{Met, SIDES_OF_A_BAND, VertexPoints, met_with, vertex_plan, vertex_points};
use super::{SkinError, split};

/// The plan of the skin of `faces`, each under its image in `images` (same index, [`FaceImage`]), read from the world
/// without changing it ([`crate::OperationsWorld::offset_faces`] and [`crate::OperationsWorld::offset_solid`] name the
/// rule and the failures). Each edge is decided by the images of its places ([`edge_kinds`]), each vertex by its images
/// ([`vertex_points`]). In the order of the dimension, each step from what the one before it found:
///
/// 1. **Points.** Per sharp edge the points of its new curve beside its places ([`beside`]; for the edge a face of two
///    edges that vanishes draws its edges into, beside the places of each edge, [`drawn_beside`]), per vertex the
///    points its corners end at ([`vertex_points`]): each a point at given distances from the base surfaces of the
///    faces, found from the old point, with no offset as a surface.
/// 2. **Faces.** The offset of the base surface of every face over the image of the box of the face and those points
///    ([`Needed`], [`face_plan`]).
/// 3. **Edges.** Images, and per sharp edge the branch of the two offsets through its points ([`edge_plan`]).
/// 4. **Vertices.** The points with the parameters of the new edges at them, and the edges between the points of a
///    vertex that splits ([`vertex_plan`]); then the range of every edge between its vertices ([`new_range`]) and the
///    step faces ([`step_plan`]).
///
/// Before the first step the faces of whose image nothing is left ([`used_up`]) are taken out as gaps ([`super::gap`]),
/// and the faces at rest that a moved plane sweeps over ([`swept_faces`]); where an edge collapses in step 4, the faces
/// of it that keep no region are, or the edge alone where each keeps one ([`Gaps::with_collapsed`]), and once the plan
/// is made, the faces whose loops have passed each other ([`loop_sides`]). A band between two rings whose faces across
/// do not meet where it was ([`images_meet`]) is parted: each ring closes on its face ([`Gaps::parted`]). The plan is
/// then made again around the gaps, until it holds or fails. A plan that fails at the node of a gap, or at the edge a
/// face of two edges draws its edges into, fails with what showed the gap. Where every face vanishes, the plan holds no
/// face ([`Plan::nothing_left`]).
///
/// # Preconditions
/// At least one face, each named once; as many images as faces. Where all are the identity, the plan is a copy of the
/// faces.
///
/// # Cost
/// Per place of a sharp edge and per corner at a vertex one point problem, per face one offset of its surface, per
/// sharp edge the tracing of one branch of two offsets, per end of an edge a projection onto its new curve, per band
/// between two rings one intersection of the images of its faces across; all of it once more per round in which a
/// face is found to vanish or a band to part.
pub(crate) fn planned(world: &World, faces: &[FaceId], images: &[FaceImage]) -> Result<Plan, SkinError> {
    planned_in_rounds(world, faces, images).map_err(|error| match error {
        SkinError::VertexSplits(id) => {
            let index: BTreeMap<FaceId, usize> = faces.iter().enumerate().map(|(k, &face)| (face, k)).collect();
            let moving: Vec<Moving> = faces
                .iter()
                .zip(images)
                .map(|(&face, image)| Moving::of(world.face(face), image))
                .collect();
            corner_ends(world.vertex(id), &index, &moving).map_or(error, |at| SkinError::VertexEnds { vertex: id, at })
        }
        _ => error,
    })
}

/// The plan of [`planned`], with [`SkinError::VertexSplits`] for every vertex that has no point: whether it ends on the
/// way is not told.
fn planned_in_rounds(world: &World, faces: &[FaceId], images: &[FaceImage]) -> Result<Plan, SkinError> {
    Trace::span(Span::SkinPlan, Module::Operations, || {
        assert!(!faces.is_empty(), "a skin is the image of at least one face");
        assert!(
            faces.iter().enumerate().all(|(k, face)| !faces[..k].contains(face)),
            "the faces of a skin are named once each"
        );
        assert!(
            images.len() == faces.len(),
            "a skin has an image per face, got {} for {} faces",
            images.len(),
            faces.len()
        );
        let all: BTreeMap<FaceId, usize> = faces.iter().enumerate().map(|(k, &f)| (f, k)).collect();
        let mut gaps = Gaps::default();
        let moving: Vec<Moving> = faces
            .iter()
            .zip(images)
            .map(|(&face, image)| Moving::of(world.face(face), image))
            .collect();
        let inverted = used_up(world, faces, &all, &moving);
        for &face in &inverted {
            if let Some(with) = gaps.with(world, &all, face, SkinError::SurfaceEnds(face), &inverted) {
                gaps = with;
            }
        }
        let swept = swept_faces(world, faces, &moving, &all);
        let together: Vec<FaceId> = swept.iter().map(|&(face, _)| face).collect();
        for &(face, edge) in &swept {
            if let Some(with) = gaps.with(world, &all, face, SkinError::Collapses(edge), &together) {
                gaps = with;
            }
        }
        loop {
            let (kept, at): (Vec<FaceId>, Vec<FaceImage>) = faces
                .iter()
                .zip(images)
                .filter(|(face, _)| !gaps.holds_face(**face))
                .map(|(&face, image)| (face, image.clone()))
                .unzip();
            if kept.is_empty() {
                return Ok(Plan::nothing(gaps));
            }
            // A face that keeps no region is told by its own loops only where it is the whole face of its image: not
            // where a piece of the same image stays.
            let image_of = |face: FaceId| &images[all[&face]];
            if let Some((_, _, why)) = gaps
                .pieces(world, &kept)
                .find(|&(gone, stays, _)| image_of(gone).is_same_as(image_of(stays)))
            {
                return Err(why);
            }
            match planned_around(world, &kept, &at, &gaps.closed_together(world)?) {
                Ok(plan) => return Ok(plan),
                Err(Stop::Fails(error)) => return Err(error),
                Err(Stop::Parted(band)) => {
                    let why = gaps.why(band).expect("a band that parts is a gap");
                    gaps = gaps.parted(world, &all, band).ok_or(why)?;
                }
                Err(Stop::Drawn(edge, why)) => match gaps.with_drawn(world, edge) {
                    Some(with) => gaps = with,
                    None => return Err(why),
                },
                Err(Stop::Collapsed(edge, why)) => match gaps.with_collapsed(world, edge, why) {
                    Some(with) => gaps = with,
                    None => return Err(why),
                },
                Err(Stop::Met(vertex, other)) => gaps = gaps.with_met(vertex, other),
                Err(Stop::Banded(node)) => {
                    let why = gaps.cause(world, node).expect("an annulus is a gap");
                    gaps = gaps.banded(world, &all, node).ok_or(why)?;
                }
                Err(Stop::Cut(edges)) => gaps = gaps.with_cut(&edges),
                Err(Stop::Gone(gone, dropped, why)) => {
                    let mut grown = !dropped.is_empty();
                    gaps = gaps.with_dropped(world, &dropped);
                    for &face in &gone {
                        if let Some(with) = gaps.with(world, &all, face, why, &gone) {
                            gaps = with;
                            grown = true;
                        }
                    }
                    if !grown {
                        return Err(why);
                    }
                }
            }
        }
    })
}

/// Why the faces of a body have no patch at distance 0 around faces deleted from it ([`patched`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Unpatched {
    /// The deleted face cannot be a gap ([`Gaps`]): it is neither a disk, of one loop whose edges have two vertices
    /// and a second face in the body each, nor a face of two edges with a different face across each (a band between
    /// two rings, a lens).
    NoGap(FaceId),
    /// The plan fails: at the node of a gap with [`SkinError::Unclosed`] of a face of it, elsewhere with the failure.
    Fails(SkinError),
}

/// The plan of the faces `faces` of a body at distance 0 around the faces `gone`, deleted from it: every face stays
/// on its surface, every edge on its curve, and the faces around each gap that the deleted faces leave grow on their
/// surfaces and their edges at it along their curves until they meet, in one point or in the points every three of
/// them meet in with new edges between them ([`split`]). The patch of a body by the rule of its gaps ([`super::gap`]);
/// the cause of every gap is [`SkinError::Unclosed`] of its face.
///
/// # Preconditions
/// `faces` and `gone` are disjoint, each face named once, and together all faces of one body; `gone` is not empty.
///
/// # Errors
/// [`Unpatched::NoGap`] where a face of `gone` cannot be a gap; [`Unpatched::Fails`] where the plan fails.
///
/// # Cost
/// That of [`planned`] at distance 0, where every edge and vertex away from the gaps is its own image: per face and
/// edge O(1) besides the corners at the nodes, their points of three faces and the branches between them.
pub(crate) fn patched(world: &World, faces: &[FaceId], gone: &[FaceId]) -> Result<Plan, Unpatched> {
    assert!(!gone.is_empty(), "a patch closes the gap of at least one deleted face");
    let all: BTreeMap<FaceId, usize> = faces.iter().chain(gone).enumerate().map(|(k, &f)| (f, k)).collect();
    assert!(
        all.len() == faces.len() + gone.len(),
        "the faces of a patch and those it closes are named once each"
    );
    let mut gaps = Gaps::default();
    for &face in gone {
        gaps = gaps
            .with(world, &all, face, SkinError::Unclosed(face), &[])
            .ok_or(Unpatched::NoGap(face))?;
    }
    loop {
        // A face whose ring closed on it may have vanished in turn.
        let kept: Vec<FaceId> = faces.iter().copied().filter(|&face| !gaps.holds_face(face)).collect();
        if kept.is_empty() {
            return Err(Unpatched::Fails(SkinError::Unclosed(gone[0])));
        }
        let together = gaps.closed_together(world).map_err(Unpatched::Fails)?;
        match planned_around(world, &kept, &vec![FaceImage::identity(); kept.len()], &together) {
            Ok(plan) => return Ok(plan),
            Err(Stop::Parted(band)) => {
                let why = gaps.why(band).expect("a band that parts is a gap");
                gaps = gaps.parted(world, &all, band).ok_or(Unpatched::Fails(why))?;
            }
            Err(Stop::Fails(error) | Stop::Gone(_, _, error) | Stop::Drawn(_, error) | Stop::Collapsed(_, error)) => {
                return Err(Unpatched::Fails(error));
            }
            // At distance 0 every vertex is its own image, a point near it: no two meet.
            Err(Stop::Met(vertex, _)) => return Err(Unpatched::Fails(SkinError::VertexSplits(vertex))),
            Err(Stop::Banded(node)) => {
                let why = gaps.cause(world, node).expect("an annulus is a gap");
                gaps = gaps.banded(world, &all, node).ok_or(Unpatched::Fails(why))?;
            }
            Err(Stop::Cut(edges)) => gaps = gaps.with_cut(&edges),
        }
    }
}

/// Why a plan around gaps stops ([`planned_around`]).
pub(super) enum Stop {
    /// It fails, with this failure.
    Fails(SkinError),
    /// An edge collapses, or the loops of a face pass each other (the failure), and these faces keep no region: they
    /// are gaps of the next plan. With them the rings of met pairs that bound no face of the plan, which leave it
    /// ([`Gaps::with_dropped`]).
    Gone(Vec<FaceId>, Vec<EdgeId>, SkinError),
    /// These two vertices have met and are gone ([`met_with`]): the edges between them close to rings in the next plan
    /// ([`Gaps::with_met`]).
    Met(VertexId, VertexId),
    /// The faces across the rings of this band, a gap, do not meet where it was ([`images_meet`]): its rings
    /// close on them in the next plan ([`Gaps::parted`]).
    Parted(FaceId),
    /// This edge collapses (the failure) at a vertex that carries no shape: it is drawn to a point in the next plan
    /// ([`Gaps::with_drawn`]).
    Drawn(EdgeId, SkinError),
    /// This edge collapses between two corners (the failure; at the node of a gap, what showed the gap), and each of
    /// its faces keeps a region: it is drawn to a
    /// point in the next plan, where the faces around its two vertices are one fan ([`Gaps::with_collapsed`]).
    Collapsed(EdgeId, SkinError),
    /// The gap at this node is an annulus no face around which has a corner, two faces each with a loop wholly on it:
    /// the band between two rings, drawn together to one ring edge in the next plan ([`Gaps::banded`]).
    Banded(VertexId),
    /// The plans of the images of these creases do not hold them ([`crease_kind`](super::kind::crease_kind)): their
    /// offsets are intersected in the next plan ([`Gaps::with_cut`]).
    Cut(BTreeSet<EdgeId>),
}

/// The plan of the skin of `faces` under `images` around `gaps` ([`planned`]): the faces that vanish are none of
/// `faces`; the edges of a disk are left out of the loops of the faces around it, and the vertices it draws together
/// are one node each; the two edges of a face of two edges are one sharp edge between the faces across them, the edge
/// of the lower ID.
///
/// # Preconditions
/// At least one face, none of them one of the gaps, and the gaps are those of faces beside them.
///
/// # Errors
/// [`Stop::Fails`] with the failure of the plan: at the node of a gap, at the edge of a face of two edges, and where a
/// gap is no disk, the failure that showed the gap; where the loops of a face cross, [`SkinError::LoopsPass`].
/// [`Stop::Gone`] where an edge collapses and a face of it keeps no region, or the loops of a face have passed each
/// other: those faces are gaps of the next plan, before a face whose loops cross fails, since every face is judged
/// again on it; with them the rings of met pairs that bound neither of their faces ([`loop_sides`]).
/// [`Stop::Drawn`] where an edge collapses at a vertex that carries no shape, and [`Stop::Collapsed`] where one
/// collapses between two corners and each of its faces keeps a region. [`Stop::Parted`]
/// where the faces across the rings of a band do not meet where it was ([`images_meet`]); where that is not known,
/// [`Stop::Fails`] with what showed the band. Where two vertices have met ([`met_with`]), before any new edge,
/// [`Stop::Met`] if every edge at them runs between the two, else [`Stop::Collapsed`] with the one edge between them
/// that is gone, or [`Stop::Gone`] with the face between two that are. Where a ring of a met pair is dropped by one
/// face and kept by the other, [`Stop::Fails`] with what showed the pair. [`Stop::Banded`] where the faces around a
/// node have no corner and two of them each a loop wholly on the gap; where a face has such a loop at a node where no
/// face has a corner otherwise, [`Stop::Fails`] with what showed the first gap. [`Stop::Cut`] with every crease whose
/// image is not planned within what a plan may hold ([`exceeds_local_tolerance`]), or whose curve on a face is not
/// found, where no other edge fails.
pub(super) fn planned_around(world: &World, faces: &[FaceId], images: &[FaceImage], gaps: &Gaps) -> Result<Plan, Stop> {
    // A failure at the node `node` of a gap is the failure that showed the gap.
    let at_node = |node: VertexId, error: SkinError| gaps.cause(world, node).unwrap_or(error);
    {
        let index: BTreeMap<FaceId, usize> = faces.iter().enumerate().map(|(k, &f)| (f, k)).collect();
        // The edges and the nodes in the order they first occur in the loops of the faces.
        let mut edge_ids: Vec<EdgeId> = Vec::new();
        let mut vertex_ids: Vec<VertexId> = Vec::new();
        // The edges outside the gaps that join two vertices of one node, and the edges that are the one edge of a loop
        // outside the gaps.
        let mut closing: Vec<(EdgeId, VertexId)> = Vec::new();
        let mut alone: BTreeSet<EdgeId> = BTreeSet::new();
        // The loops all of whose lanes lie on edges of the gaps, each by its face and its node.
        let mut inner: Vec<(FaceId, Option<VertexId>)> = Vec::new();
        for &face in faces {
            for lane_loop in gaps.loops_of(world.face(face)) {
                // A loop of a ring that closes on the face is gone: the face covers the side beyond it.
                if lane_loop.iter().all(|lane| gaps.closes(lane.edge().id())) {
                    continue;
                }
                let mut kept: Vec<EdgeId> = Vec::new();
                for &lane in &lane_loop {
                    if gaps.holds_edge(lane.edge().id()) {
                        continue;
                    }
                    // The other edge of a face of two edges that vanishes is drawn into the one of the lower ID.
                    let edge = world.edge(gaps.kept_of(lane.edge().id()));
                    kept.push(edge.id());
                    if !edge_ids.contains(&edge.id()) {
                        edge_ids.push(edge.id());
                        let nodes: Vec<VertexId> = gaps
                            .ends(edge)
                            .into_iter()
                            .flatten()
                            .map(|vertex| gaps.node_of(vertex.id()))
                            .collect();
                        if let (Some(start), Some(end), [a, b]) = (edge.start(), edge.end(), nodes.as_slice())
                            && a == b
                            && start.id() != end.id()
                        {
                            closing.push((edge.id(), *a));
                        }
                        for node in nodes {
                            if !vertex_ids.contains(&node) {
                                vertex_ids.push(node);
                            }
                        }
                    }
                }
                if let [edge] = kept[..] {
                    alone.insert(edge);
                }
                // A loop of a face that loses every edge to the gaps beside it, the face not vanishing itself, is the
                // inner loop of an annulus at a node, which the new edges of the node replace. A face without loops (a
                // whole sphere) has no edge to lose: its image is the whole of its image surface.
                if kept.is_empty() {
                    inner.push((face, gaps.node_of_loop(&lane_loop)));
                }
            }
        }
        // An inner loop at a node where no edge of the faces ends: two of them are the band between two rings, else
        // the gap is no annulus.
        if let Some(&(face, node)) = inner
            .iter()
            .find(|(_, node)| node.is_none_or(|node| !vertex_ids.contains(&node)))
        {
            return Err(match node {
                Some(node) if inner.iter().filter(|(_, of)| *of == Some(node)).count() == SIDES_OF_A_BAND => {
                    Stop::Banded(node)
                }
                _ => Stop::Fails(gaps.first_cause().unwrap_or(SkinError::LoopsPass(face))),
            });
        }
        // An edge outside a gap that joins two of its vertices closes on the node. Where it is the one edge of a loop
        // of a face outside the gaps, the corner of that face runs from one of its ends to the other through the gap,
        // and the edge runs on into itself there (alone at the node it is that of the two faces around the gap);
        // otherwise the gap is no disk, and the edge joins two corners of one cycle of an annulus, or the gap is not
        // closed.
        for (edge, node) in closing {
            let annulus = || {
                matches!(
                    split::around(&gaps.node(world, node), &index, gaps),
                    Some(split::Around::Annulus(_))
                )
            };
            if !alone.contains(&edge) && !annulus() {
                return Err(Stop::Fails(at_node(node, SkinError::Collapses(edge))));
            }
        }
        let moving: Vec<Moving> = faces
            .iter()
            .zip(images)
            .map(|(&face, image)| Moving::of(world.face(face), image))
            .collect();
        // The faces across the rings of a band meet where it was, or each ring closes on its face.
        for &id in &edge_ids {
            let Some(band) = gaps.band_of(world, id) else {
                continue;
            };
            let lanes = lanes_around(world, world.edge(id), &index, gaps);
            let (a, b) = (index[&lanes[0].face().id()], index[&lanes[1].face().id()]);
            match images_meet([lanes[0], lanes[1]], [&moving[a], &moving[b]]) {
                Some(true) => {}
                Some(false) => return Err(Stop::Parted(band)),
                None => return Err(Stop::Fails(gaps.why(band).expect("a band is a gap"))),
            }
        }
        let (kinds, steps) = edge_kinds(world, &edge_ids, &index, &moving, gaps);
        // 1. The points: beside the places of the sharp edges, and where the corners at the vertices end.
        let (mut needed, places, drawn_places, grown, vertex_points_of) =
            Trace::span(Span::SkinPoints, Module::Operations, || {
                let mut needed: Vec<Needed> = moving.iter().map(Needed::of).collect();
                let mut places: BTreeMap<EdgeId, Vec<Option<Beside>>> = BTreeMap::new();
                // For the edge a face of two edges draws its edges into, the points beside the places of the edge
                // drawn into it.
                let mut drawn_places: BTreeMap<EdgeId, Vec<Option<Beside>>> = BTreeMap::new();
                for &id in &edge_ids {
                    if kinds[&id] == EdgeKind::Image {
                        hold_parted_image(world.edge(id), &index, &moving, &mut needed);
                    }
                    if !kinds[&id].is_beside_images() {
                        continue;
                    }
                    let edge = world.edge(id);
                    let lanes = lanes_around(world, edge, &index, gaps);
                    let (first, second) = (lanes[0], lanes[1]);
                    let (a, b) = (index[&first.face().id()], index[&second.face().id()]);
                    // Beside the places of the edge; for the edge of a face of two edges, beside the places of each of
                    // its edges.
                    let (found, across, room) = match gaps.drawn_into(id) {
                        _ if kinds[&id] == EdgeKind::Bisector => {
                            let (found, room) = on_bisector(edge, [first, second], [&moving[a], &moving[b]]);
                            (found, None, room)
                        }
                        Some(_) => {
                            let ([found, across], room) = drawn_beside([first, second], [&moving[a], &moving[b]]);
                            (found, Some(across), room)
                        }
                        None => {
                            let (found, room) = beside(edge, [first, second], [&moving[a], &moving[b]]);
                            (found, None, room)
                        }
                    };
                    // Each face holds the points beside the places of the edge its lane lies on, and for the edge of
                    // a face of two edges every point beside the other edge as well: the new edge lies on both faces.
                    let held = [&found, across.as_ref().unwrap_or(&found)];
                    for (k, (lane, face)) in [(first, a), (second, b)].into_iter().enumerate() {
                        let range = (lane.edge().t0(), lane.edge().t1());
                        let carried = moving[face].carry.pcurve(lane.pcurve());
                        needed[face].hold_beside(&carried, range, |place| held[k][place].map(|at| at.uv[k]), room);
                        if across.is_some() {
                            for at in held[1 - k].iter().flatten() {
                                needed[face].hold(at.uv[k]);
                            }
                        }
                    }
                    places.insert(id, found);
                    if let Some(across) = across {
                        drawn_places.insert(id, across);
                    }
                }
                let mut vertex_points_of = Vec::with_capacity(vertex_ids.len());
                let mut grown: BTreeMap<EdgeId, CurveContinuation> = BTreeMap::new();
                for &id in &vertex_ids {
                    let known = KnownEdges {
                        kinds: &kinds,
                        places: &places,
                        grown: &grown,
                    };
                    let mut at = vertex_points(&gaps.node(world, id), gaps, &index, &moving, known);
                    // The curves an edge grew at this vertex are those it has from here on: at its other end they grow
                    // further, or hold what is asked there. Two corners that grew it at one end took the same curves
                    // to a different reach; the farther holds the points of both.
                    for (edge, curves) in at.points.iter_mut().flatten().flat_map(|found| found.grown.drain(..)) {
                        if grown.get(&edge).is_none_or(|held| reaches_farther(&curves, held)) {
                            grown.insert(edge, curves);
                        }
                    }
                    for &(face, uv) in at.points.iter().flatten().flat_map(|found| &found.feet) {
                        needed[index[&face]].hold(uv);
                    }
                    for &(face, uv) in at.triples.values().flat_map(|triple| &triple.feet) {
                        needed[index[&face]].hold(uv);
                    }
                    if let Some(around) = &at.around {
                        for (face, uv) in split::held_across(&gaps.node(world, id), gaps, around, &index, &moving) {
                            needed[index[&face]].hold(uv);
                        }
                    }
                    vertex_points_of.push((id, at));
                }
                (needed, places, drawn_places, grown, vertex_points_of)
            });
        // Two vertices whose images have no point near them have met: what they leave is a gap of the next plan.
        let by_node: BTreeMap<VertexId, &VertexPoints<'_>> =
            vertex_points_of.iter().map(|(id, at)| (*id, at)).collect();
        for &id in by_node.keys() {
            let known = KnownEdges {
                kinds: &kinds,
                places: &places,
                grown: &grown,
            };
            // The lower of the two IDs: the vertices are asked in their order.
            let splits = SkinError::VertexSplits(id);
            match met_with(world.vertex(id), &by_node, &index, &moving, gaps, known) {
                Some(Met::Rings(other)) => return Err(Stop::Met(id, other)),
                Some(Met::Edge(edge)) => return Err(Stop::Collapsed(edge, splits)),
                Some(Met::Face(face)) => return Err(Stop::Gone(vec![face], Vec::new(), splits)),
                None => {}
            }
        }
        // 2. The offsets of the faces, over what their new edges and vertices need.
        let plan_over = |k: usize, needed: &Needed| {
            let id = faces[k];
            match moving[k].capped_cone(world.face(id), needed, &index, &moving, gaps)? {
                Some(plan) => Ok(plan),
                None => face_plan(id, &moving[k], needed).map_err(Stop::Fails),
            }
        };
        let mut face_plans = Trace::span(Span::SkinFaces, Module::Operations, || {
            faces
                .iter()
                .enumerate()
                .map(|(k, &id)| Ok((id, plan_over(k, &needed[k])?)))
                .collect::<Result<Vec<(FaceId, FacePlan)>, Stop>>()
        })?;
        // Faces made one over the band their open rings bound together are one face of the image as well: on one image
        // surface, facing one side. Where their images differ, the gap is not closed.
        for &(id, ref plan) in &face_plans {
            if let Some(face) = moving[index[&id]].passed_opening(world.face(id), plan, &index, &moving) {
                return Err(Stop::Gone(vec![face], vec![], SkinError::LoopsPass(face)));
            }
            if let Some(keeper) = gaps.merged_into(id) {
                let kept = &face_plans[index[&keeper]].1;
                if !(plan.surface == kept.surface && plan.facing == kept.facing) {
                    return Err(Stop::Fails(
                        gaps.ring_cause(id).expect("a ring closed on a face made one"),
                    ));
                }
            }
        }
        // 3. The new edges, through their known points; the empty rings of met pairs have none.
        let mut empty: BTreeSet<EdgeId> = BTreeSet::new();
        // A crease planned as its image whose plan does not hold it is cut ([`crease_kind`]).
        let is_image_crease = |id: EdgeId| match kinds.get(&id) {
            Some(EdgeKind::Image) => is_crease_in(world.edge(id), &index, &moving),
            Some(EdgeKind::Bisector) => true,
            _ => false,
        };
        // The points the ends of a curve between two images end at, which it is made to reach.
        let mut ends_of: BTreeMap<EdgeId, Vec<Vec3>> = BTreeMap::new();
        for (_, at) in &vertex_points_of {
            for (edge, point) in at.ends_beside(&kinds, &steps, gaps) {
                ends_of.entry(edge).or_default().push(point);
            }
        }
        let mut edge_plans = Trace::span(Span::SkinEdges, Module::Operations, || {
            let mut plans: Vec<Option<Vec<(Image, EdgePlan)>>> = edge_ids.iter().map(|_| None).collect();
            let mut cut = BTreeSet::new();
            let mut at = 0;
            while at < edge_ids.len() {
                let id = edge_ids[at];
                if plans[at].is_some() {
                    at += 1;
                    continue;
                }
                let edge = world.edge(id);
                let known = KnownPoints {
                    places: places.get(&id).map_or(&[][..], Vec::as_slice),
                    drawn: drawn_places.get(&id).map_or(&[][..], Vec::as_slice),
                    ends: ends_of.get(&id).map_or(&[][..], Vec::as_slice),
                };
                let lanes = lanes_around(world, edge, &index, gaps);
                // The edge of a face of two edges that vanishes fails as that face: its faces across do not close the
                // gap. A ring of a met pair fails as the pair, and is empty where the images of its faces do not meet
                // beside it.
                let ring = gaps.rings_anew(edge);
                let along = Reaching {
                    edge,
                    grown: grown.get(&id),
                };
                let planned = match edge_plan(along, &lanes, kinds[&id], &index, &face_plans, known, ring) {
                    Ok(planned) => planned,
                    Err(_) if is_image_crease(id) => {
                        cut.insert(id);
                        plans[at] = Some(Vec::new());
                        continue;
                    }
                    Err(error) => {
                        return Err(Stop::Fails(
                            gaps.drawn_cause(id).or(gaps.met_cause(edge)).unwrap_or(error),
                        ));
                    }
                };
                // Where the curve left the region of a face short of a known point, the region of that face alone grows
                // and the curve is followed anew. It stays as it is at the bound of its room, where the offset exists
                // no farther, and where a face made one with another would leave the surface they share.
                let mut widened = false;
                for (lane, _) in lanes.iter().zip(planned.leaves).filter(|(_, leaves)| *leaves) {
                    let face = lane.face().id();
                    let k = index[&face];
                    if !needed[k].widen(largest_distance(&moving)) {
                        continue;
                    }
                    let Ok(plan) = plan_over(k, &needed[k]) else {
                        continue;
                    };
                    let old = &face_plans[k].1;
                    let same = plan.surface == old.surface
                        && equal_exact(
                            &plan.shift,
                            &old.shift,
                            "shifts of one offset, made the same way: another one only with other parameters of the surface",
                        );
                    let stays = equal_exact(
                        &plan.region,
                        &old.region,
                        "regions of one offset, made the same way: the room changes the region or nothing",
                    );
                    if (same && stays) || (!same && gaps.merged_into(face).is_some()) {
                        continue;
                    }
                    face_plans[k].1 = plan;
                    widened = true;
                    // Another surface: every edge followed on it is followed anew.
                    if !same {
                        for (i, &other) in edge_ids.iter().enumerate() {
                            if lanes_around(world, world.edge(other), &index, gaps)
                                .iter()
                                .any(|lane| lane.face().id() == face)
                            {
                                plans[i] = None;
                                cut.remove(&other);
                            }
                        }
                    }
                }
                if widened {
                    at = 0;
                    continue;
                }
                let planned = planned.edges;
                if planned.is_empty() {
                    // Only the ring of a met pair may be empty: the faces across a band meet, as told before.
                    if !gaps.is_met_ring(edge) {
                        return Err(Stop::Fails(gaps.drawn_cause(id).unwrap_or(SkinError::EdgeLost(id))));
                    }
                    empty.insert(id);
                }
                plans[at] = Some(planned);
            }
            if !cut.is_empty() {
                return Err(Stop::Cut(cut));
            }
            let edge_plans: Vec<(Image, EdgePlan)> = plans.into_iter().flatten().flatten().collect();
            Ok(edge_plans)
        })?;
        // 4. The new vertices on those edges, and the ranges of the edges between them.
        Trace::span(Span::SkinVertices, Module::Operations, || {
            let by_edge: BTreeMap<Image, &EdgePlan> = edge_plans.iter().map(|(image, plan)| (*image, plan)).collect();
            let mut vertex_plans = Vec::with_capacity(vertex_ids.len());
            for (id, at) in &vertex_points_of {
                let node = gaps.node(world, *id);
                let plan = vertex_plan(&node, gaps, at, &index, &face_plans, &by_edge, &steps).map_err(|error| {
                    let cause = match error {
                        SkinError::VertexSplits(_) | SkinError::OverlapsAtRim(_) => at
                            .collapsed_rim(world, node.tolerance(), gaps, &steps, &by_edge, &by_node)
                            .map_or(error, SkinError::Collapses),
                        _ => error,
                    };
                    Stop::Fails(at_node(*id, cause))
                })?;
                vertex_plans.push((*id, plan));
            }
            let by_vertex: BTreeMap<VertexId, &VertexPlan> = vertex_plans.iter().map(|(id, v)| (*id, v)).collect();
            let mut ranges = Vec::with_capacity(edge_plans.len());
            for (image, edge) in &edge_plans {
                let old = world.edge(image.edge());
                match new_range(old, *image, edge, &by_vertex, gaps, (&face_plans, &index)) {
                    Ok(range) => ranges.push(range),
                    // An edge that collapses at a vertex that carries no shape takes that vertex with it: it is no
                    // corner of a face, and the edge beyond it runs on from the other end.
                    Err(collapses @ SkinError::Collapses(_))
                        if old.vertices().any(|vertex| vertex.carries_no_shape()) =>
                    {
                        return Err(Stop::Drawn(old.id(), collapses));
                    }
                    // Where an edge between two corners collapses, a face of it may keep no region: its edges have
                    // moved past its corners. Where each keeps one, the edge alone is the gap.
                    Err(collapses @ SkinError::Collapses(_)) => {
                        let gone: Vec<FaceId> = lanes_in(old, &index)
                            .into_iter()
                            .map(|lane| lane.face())
                            .filter(|face| {
                                let offset = &face_plans[index[&face.id()]].1;
                                keeps_no_region(*face, offset, gaps, &steps, &by_edge, &by_vertex)
                            })
                            .map(|face| face.id())
                            .collect();
                        return Err(if gone.is_empty() {
                            // At the node of a gap the edge collapses because of the gap.
                            let why = old
                                .vertices()
                                .find_map(|vertex| gaps.cause(world, gaps.node_of(vertex.id())))
                                .unwrap_or(collapses);
                            Stop::Collapsed(old.id(), why)
                        } else {
                            Stop::Gone(gone, Vec::new(), collapses)
                        });
                    }
                    Err(other) => return Err(Stop::Fails(other)),
                }
            }
            let mut step_plans = Vec::with_capacity(steps.len());
            for &step in &steps {
                let images: Vec<(Image, &EdgePlan, (f64, f64))> = edge_plans
                    .iter()
                    .zip(&ranges)
                    .filter(|((image, _), _)| image.edge() == step)
                    .map(|((image, plan), range)| (*image, plan, *range))
                    .collect();
                step_plans.push(step_plan(world.edge(step), &index, &images, &by_vertex).map_err(Stop::Fails)?);
            }
            // The final range is known only after placing the Vertices. Measure the extensions of an
            // image and the trimmed portions of fitted intersections on the Surfaces the Lanes will use.
            for ((image, plan), &range) in edge_plans.iter_mut().zip(&ranges) {
                let surface_of = |lane: LaneId| &face_plans[index[&world.lane(lane).face().id()]].1.surface;
                plan.tol = if plan.span.is_none() {
                    let along = Reaching {
                        edge: world.edge(image.edge()),
                        grown: grown.get(&image.edge()),
                    };
                    run_on_tolerance(&along, plan, range, surface_of)
                } else {
                    plan.trimmed_tolerance(range, surface_of)
                        .ok_or_else(|| Stop::Fails(SkinError::EdgeLost(image.edge())))?
                };
            }
            // The images of a step and the corners of its face lie on it within its deviation.
            for step in &step_plans {
                for (image, plan) in &mut edge_plans {
                    if image.edge() == step.edge {
                        plan.tol = larger_tolerance(plan.tol, step.deviation);
                    }
                }
            }
            for (_, vertex) in &mut vertex_plans {
                for corner in &mut vertex.corners {
                    let deviation = step_plans
                        .iter()
                        .filter(|s| corner.steps.contains(&s.edge))
                        .fold(0.0, |most, s| larger_tolerance(most, s.deviation));
                    corner.tol = floored_tolerance(larger_tolerance(corner.tol, deviation));
                }
            }
            let unheld: BTreeSet<EdgeId> = edge_plans
                .iter()
                .filter(|(_, plan)| exceeds_local_tolerance(plan.tol))
                .map(|(image, _)| image.edge())
                .collect();
            if let Some(&lost) = unheld.iter().find(|&&id| !is_image_crease(id)) {
                return Err(Stop::Fails(SkinError::EdgeLost(lost)));
            }
            if !unheld.is_empty() {
                return Err(Stop::Cut(unheld));
            }
            if let Some((id, _)) = vertex_plans.iter().find(|(_, vertex)| {
                vertex.points.iter().any(|&(_, tol)| exceeds_local_tolerance(tol))
                    || vertex.corners.iter().any(|corner| exceeds_local_tolerance(corner.tol))
            }) {
                return Err(Stop::Fails(at_node(*id, SkinError::VertexSplits(*id))));
            }
            // The mitres beyond the ends of the steps, on edges that lie in their planes within their own tolerances.
            for (id, vertex) in &vertex_plans {
                for mitre in &vertex.mitres {
                    if let Closed::ByRuling(ruling) = mitre.closed {
                        step_plans.push(mitre_face(*id, vertex, mitre, ruling).map_err(Stop::Fails)?);
                    }
                }
            }
            let plan = Plan {
                faces: face_plans,
                edges: edge_plans,
                vertices: vertex_plans,
                ranges,
                steps: step_plans,
                gaps: gaps.clone(),
            };
            // A face whose loops have passed each other keeps no region: it is a gap of the next plan, on which every
            // face is judged again. A face whose loops cross keeps one they do not bound. A ring of a met pair that
            // bounds nothing of a face drops out of it.
            let mut gone = Vec::new();
            let mut dropped: Vec<(FaceId, EdgeId)> = Vec::new();
            let mut crossing = None;
            let mut unclosed = None;
            for &face in faces {
                match loop_sides(world.face(face), &plan, &index, &empty) {
                    LoopSides::Kept => {}
                    LoopSides::Passed => gone.push(face),
                    LoopSides::Cross => crossing = crossing.or(Some(face)),
                    LoopSides::Drops(rings) => dropped.extend(rings.into_iter().map(|ring| (face, ring))),
                    LoopSides::Unclosed(why) => unclosed = unclosed.or(Some(why)),
                }
            }
            if !(gone.is_empty() && dropped.is_empty()) {
                // A ring goes where each of its faces drops it or keeps no region; kept by one, it is not closed.
                let mut rings: Vec<EdgeId> = Vec::new();
                for &(face, ring) in &dropped {
                    let edge = world.edge(ring);
                    let held = lanes_in(edge, &index).into_iter().all(|lane| {
                        let of = lane.face().id();
                        gone.contains(&of) || dropped.contains(&(of, ring))
                    });
                    if !held {
                        return Err(Stop::Fails(gaps.met_cause(edge).unwrap_or(SkinError::LoopsPass(face))));
                    }
                    if !rings.contains(&ring) {
                        rings.push(ring);
                    }
                }
                let first = *gone
                    .first()
                    .or(dropped.first().map(|(face, _)| face))
                    .expect("a face keeps no region or drops a ring");
                return Err(Stop::Gone(gone, rings, SkinError::LoopsPass(first)));
            }
            match (crossing, unclosed) {
                (Some(face), _) => Err(Stop::Fails(SkinError::LoopsPass(face))),
                (None, Some(why)) => Err(Stop::Fails(why)),
                // Every ring of a met pair is read at once: an empty one bounds nothing and is dropped above.
                (None, None) => {
                    assert!(empty.is_empty(), "an empty ring of a met pair bounds no face");
                    Ok(plan)
                }
            }
        })
    }
}
