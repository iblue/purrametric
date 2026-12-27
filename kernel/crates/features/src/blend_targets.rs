//! What the fillet and the chamfer share on their way to the blend: the edges their sets name with the measure of each,
//! one blend per body in an order that does not depend on IDs, the names of the new faces, the failure of a blend as
//! the error of the feature, and the line across an edge on which a size is measured.

use std::collections::BTreeMap;

use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{ANGULAR_RESOLUTION, Vec3};
use pm_operations::{BlendCell, BlendError, BlendFailure, BlendUnsupported, ExtendTarget, SewPartner};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, EdgeId, FaceId, World};

use crate::copies::Creator;
use crate::error::{FeatureError, OperationError, OperationFailure, OperationKind, ParameterError};
use crate::parameter::ParameterGeometry;
use crate::reference::{Located, Need, ReferenceError};
use crate::regeneration::Regeneration;

/// How an edge was chosen: the measure of its set, whether explicitly, the first set it came from, and the place of
/// its first appearance among the targets of all sets.
///
/// Invariant: `order` is unique among the edges of one [`collect`], and grows with the sets and their targets.
/// Established by [`collect`].
#[derive(Clone, Copy, Debug)]
pub(crate) struct Chosen<M> {
    /// The measure of the set: a radius, the measure of a chamfer.
    pub measure: M,
    /// The edge is named, not only an edge of a named face.
    pub explicit: bool,
    /// The index of the first set it came from.
    pub set: usize,
    /// The place of its first appearance among the targets of all sets.
    pub order: usize,
}

/// An edge to blend in the body of [`blend_each_body`]: its name, its ID and how it was chosen.
pub(crate) type TargetEdge<M> = (Name, EdgeId, Chosen<M>);

/// Every edge the `sets` (targets and measure) name, with how it was chosen, ascending by ID: the hits of a reference
/// to an edge are chosen edges (explicit), the edges of all loops of the faces of a reference to a face are taken along.
/// An edge in two sets counts once if `same` holds for their measures, and is an error otherwise.
///
/// # Parameters
/// - `ctx`: the regeneration that resolves the references, which are numbered in the order of `sets`.
/// - `sets`: the targets and the measure of every set.
/// - `same`: whether two measures of one edge are the same measure.
///
/// # Returns
/// The edges by ID.
///
/// # Errors
/// [`FeatureError::Reference`]; [`ParameterError::EdgeInTwoSets`].
///
/// # Cost
/// O(lanes of the faces hit + edges hit · log edges).
pub(crate) fn collect<'s, M: Copy>(
    ctx: &mut Regeneration<'_>,
    sets: impl Iterator<Item = (&'s [Reference], M)>,
    same: impl Fn(M, M) -> bool,
) -> Result<BTreeMap<EdgeId, Chosen<M>>, FeatureError> {
    let mut edges: BTreeMap<EdgeId, Chosen<M>> = BTreeMap::new();
    let mut index = 0;
    for (set, (targets, measure)) in sets.enumerate() {
        for target in targets {
            let hits = resolve_target(ctx, index, target)?;
            index += 1;
            let world = ctx.input().world();
            let mut found: Vec<(EdgeId, bool)> = Vec::new();
            for hit in hits {
                match hit {
                    Located::Edge(edge) => found.push((edge, true)),
                    Located::Face(face) => found.extend(world.face(face).lanes().map(|l| (l.edge().id(), false))),
                    other => panic!("a reference to an edge or a face hit {other:?}"),
                }
            }
            for (edge, explicit) in found {
                let order = edges.len();
                match edges.get_mut(&edge) {
                    None => {
                        edges.insert(
                            edge,
                            Chosen {
                                measure,
                                explicit,
                                set,
                                order,
                            },
                        );
                    }
                    Some(before) if same(before.measure, measure) => before.explicit |= explicit,
                    Some(before) => {
                        return Err(FeatureError::Parameter(ParameterError::EdgeInTwoSets {
                            edge: ctx.input().name_of(Located::Edge(edge)),
                            sets: vec![before.set, set],
                        }));
                    }
                }
            }
        }
    }
    Ok(edges)
}

/// Calls `blend` once per body the `edges` lie in, the bodies by the order of their names and the edges in each by the
/// order of theirs, so that the order of the chains does not depend on IDs; merges the new faces with their neighbours
/// on one surface ([`Regeneration::merge_blended`]), e.g. the two halves of a full round.
///
/// # Parameters
/// - `ctx`: the regeneration.
/// - `edges`: the edges of [`collect`]; the body of every edge is found through one of its faces.
/// - `blend`: builds the blend of one body and returns the new faces.
///
/// # Errors
/// The first error of `blend`; [`ParameterError::NothingToBlend`] if no blend made a face.
///
/// # Cost
/// A walk of four handles per edge to its body, a sort of the edges by name; the blends.
pub(crate) fn blend_each_body<M>(
    ctx: &mut Regeneration<'_>,
    edges: BTreeMap<EdgeId, Chosen<M>>,
    mut blend: impl FnMut(&mut Regeneration<'_>, BodyId, Vec<TargetEdge<M>>) -> Result<Vec<FaceId>, FeatureError>,
) -> Result<(), FeatureError> {
    let mut faces = 0;
    for (body, edges) in by_body(ctx, edges) {
        let new = blend(ctx, body, edges)?;
        faces += new.len();
        ctx.merge_blended(&new);
    }
    if faces == 0 {
        return Err(FeatureError::Parameter(ParameterError::NothingToBlend));
    }
    Ok(())
}

/// The `edges` of [`collect`] by the body each lies in, found through one of its faces: the bodies by the order of
/// their names and the edges in each by the order of theirs, so that the order of the chains does not depend on IDs.
///
/// # Cost
/// A walk of four handles per edge to its body, a sort of the edges by name.
pub(crate) fn by_body<M>(
    ctx: &Regeneration<'_>,
    edges: BTreeMap<EdgeId, Chosen<M>>,
) -> Vec<(BodyId, Vec<TargetEdge<M>>)> {
    let world = ctx.input().world();
    let mut by_body: BTreeMap<BodyId, Vec<TargetEdge<M>>> = BTreeMap::new();
    for (edge, chosen) in edges {
        let body = world
            .edge(edge)
            .lanes()
            .next()
            .expect("an edge of a body has a lane")
            .face()
            .body()
            .id();
        let name = ctx.input().name_of(Located::Edge(edge));
        by_body.entry(body).or_default().push((name, edge, chosen));
    }
    let mut bodies: Vec<(Name, BodyId)> = by_body.keys().map(|&b| (world.body(b).name().clone(), b)).collect();
    bodies.sort();
    bodies
        .into_iter()
        .map(|(_, body)| {
            let mut edges = by_body.remove(&body).expect("every body of the list has edges");
            edges.sort_by(|a, b| a.0.cmp(&b.0));
            (body, edges)
        })
        .collect()
}

/// The name of a new face of the blend of `feature`, with the names in the world before the blend: a face of a blend
/// is named `Blend` after its edge, a corner `Corner` after its vertex, an end `End` after its edge and its vertex;
/// none if such a name is missing.
///
/// # Cost
/// O(1) lookups, a clone of the names.
pub(crate) fn cell_name(creator: &Creator, world: &World, cell: BlendCell) -> Option<Name> {
    match cell {
        BlendCell::Blend(e) => world
            .edge(e)
            .name()
            .map(|n| creator.created(Token::Blend, vec![n.clone()])),
        BlendCell::Corner(v) => world
            .vertex(v)
            .name()
            .map(|n| creator.created(Token::Corner, vec![n.clone()])),
        BlendCell::End(e, v) => match (world.edge(e).name(), world.vertex(v).name()) {
            (Some(edge), Some(vertex)) => Some(creator.created(Token::End, vec![edge.clone(), vertex.clone()])),
            _ => None,
        },
    }
}

/// The hits of `target`, reference number `index` of the feature, resolved with [`Need::Many`].
///
/// # Errors
/// [`FeatureError::Reference`] with [`ReferenceError::WrongKind`] for a target that is neither an edge nor a face,
/// otherwise with the error of resolving it.
pub(crate) fn resolve_target(
    ctx: &mut Regeneration<'_>,
    index: usize,
    target: &Reference,
) -> Result<Vec<Located>, FeatureError> {
    let kind = target.kind();
    if kind != EntityKind::Edge && kind != EntityKind::Face {
        return Err(FeatureError::Reference(index, ReferenceError::WrongKind));
    }
    Ok(ctx.resolve(index, kind, Need::Many)?.hits)
}

/// The line of a size at the hit of a target of a blend: from the middle of the edge (the first hit; for a face the edge
/// of its first lane) along the sum of the normals of its faces there, normalized: between the faces, away from the
/// material, where the blend lies seen from the edge, on a convex edge as on a concave one. Where the normals of the
/// faces are opposite at the middle (within the angular resolution), the edge is the blade of a wedge of material
/// without angle and the sum gives no direction; the line then leaves the blade against the directions into its faces,
/// the limit of the sum of the normals as the wedge closes. The size grows as the point moves away from the edge. Empty
/// where both sums cancel, which no valid body has.
///
/// # Cost
/// One evaluation per lane of the edge.
pub(crate) fn between_faces(world: &World, hit: Located) -> Option<ParameterGeometry> {
    let (edge, t) = middle_of_hit(world, hit)?;
    between_faces_at(world, edge, t)
}

/// The edge of the hit of a target of a blend, the edge itself or for a face the edge of its first lane, with the
/// parameter of its middle; empty for a face without lanes.
///
/// # Preconditions
/// The hit is an edge or a face.
///
/// # Cost
/// O(1).
pub(crate) fn middle_of_hit(world: &World, hit: Located) -> Option<(EdgeId, f64)> {
    let edge = match hit {
        Located::Edge(edge) => world.edge(edge),
        Located::Face(face) => world.face(face).lanes().next()?.edge(),
        other => panic!("a reference to an edge or a face hit {other:?}"),
    };
    Some((edge.id(), (edge.t0() + edge.t1()) / 2.0))
}

/// The line of a size at the parameter `t` of the edge `edge`, as [`between_faces`] gives it at the middle of an edge.
///
/// # Cost
/// One evaluation per lane of the edge.
pub(crate) fn between_faces_at(world: &World, edge: EdgeId, t: f64) -> Option<ParameterGeometry> {
    let edge = world.edge(edge);
    let normals = edge.lanes().fold(Vec3::ZERO, |sum, lane| sum + lane.normal(t));
    // The normals of the faces cancel where they meet back to back: the faces fold onto each other at the blade of a
    // wedge without angle. As the wedge closes, the sum of the normals turns towards the tip of the wedge, out of the
    // material along the faces, which is against the directions into both faces.
    let direction = if normals.coincides(Vec3::ZERO, ANGULAR_RESOLUTION) {
        -edge.lanes().fold(Vec3::ZERO, |sum, lane| sum + lane.inward(t))
    } else {
        normals
    };
    // Both sums cancel only where faces with opposite normals continue each other across the edge, which no valid
    // body has: then there is no side to measure the radius on.
    if direction.coincides(Vec3::ZERO, ANGULAR_RESOLUTION) {
        return None;
    }
    Some(ParameterGeometry::linear(edge.point(t), direction.normalized()?, 1.0))
}

/// The failure of a blend as the error of the feature: the IDs it names become the names of the objects in `world`,
/// the world before the blend, where the IDs of the body are those of the error; a parameter on an edge becomes its
/// point. An edge without a cross section at a place is followed by the given edge from which propagation took it up
/// ([`BlendFailure::taken_up_from`]), and stands alone where it is a given one.
///
/// # Cost
/// O(1) lookups per object the error names.
pub(crate) fn blend_failure(world: &World, failure: BlendFailure) -> FeatureError {
    let BlendFailure {
        error, taken_up_from, ..
    } = failure;
    let cell = |c| match c {
        BlendCell::Blend(e) => world.edge_name(e),
        BlendCell::Corner(v) | BlendCell::End(_, v) => world.vertex_name(v),
    };
    let participant = |partner| match partner {
        SewPartner::Face(f) => world.face_name(f),
        SewPartner::Edge(e) => world.edge_name(e),
        SewPartner::Sheet(other) => cell(other),
    };
    let (objects, position): (Vec<Option<Name>>, Option<Vec3>) = match &error {
        BlendError::LaminarEdge(e)
        | BlendError::SlitEdge(e)
        | BlendError::SmoothEdge(e)
        | BlendError::TooSmall(e)
        | BlendError::Consumed(e)
        | BlendError::ConsumesBody(e)
        | BlendError::SplitsBody(e)
        | BlendError::CourseWithoutLength(e) => (vec![world.edge_name(*e)], None),
        // The feature names a control by its place.
        BlendError::ControlOffRun(_) | BlendError::ControlsCoincide(..) => (Vec::new(), None),
        BlendError::ChainConflict(v) | BlendError::NoCap(v) | BlendError::CornerFailed(v) => {
            (vec![world.vertex_name(*v)], None)
        }
        BlendError::SheetOpen(v, e) => (
            vec![world.vertex_name(*v), world.edge_name(*e)],
            Some(world.vertex(*v).point()),
        ),
        BlendError::WallBeyondEnd(v, f, contacts) => {
            (vec![world.vertex_name(*v), world.face_name(*f)], Some(contacts[0]))
        }
        BlendError::NoSection(e, _) | BlendError::CannotRunOut(e, _) | BlendError::AngleMisses(e, _) => {
            let edge = world.edge_name(*e);
            let from = edge.as_ref().and(taken_up_from).and_then(|x| world.edge_name(x));
            (vec![edge, from], error.place_on_edge(world))
        }
        BlendError::IntersectionFailed(c, partner, why) => (vec![cell(*c), participant(*partner)], Some(why.near())),
        BlendError::WrongMaterial(edge, face, p, _) => (vec![world.edge_name(*edge), world.face_name(*face)], Some(*p)),
        BlendError::UnverifiedBoundary(partner, interval) => (vec![participant(*partner)], Some(interval.point)),
        BlendError::Overflow(e, x) | BlendError::TakesAnotherEdge(e, x) => {
            (vec![world.edge_name(*e), world.edge_name(*x)], None)
        }
        BlendError::CannotExtend(what, _) => (
            vec![match *what {
                ExtendTarget::Face(f) => world.face_name(f),
                ExtendTarget::Edge(e) => world.edge_name(e),
            }],
            None,
        ),
        BlendError::ToleranceExceeded(p, _) => (Vec::new(), Some(*p)),
        BlendError::BelowMinimumSize(a, b) => (vec![world.vertex_name(*a), world.vertex_name(*b)], None),
        BlendError::Unclosed(f, gap) => (vec![world.face_name(*f)], gap.as_ref().map(|ends| ends[0])),
        BlendError::Breakthrough(f) => (vec![world.face_name(*f)], None),
        BlendError::NotManifold(at) => (Vec::new(), at.first().copied()),
        BlendError::Unsupported(reason) => match *reason {
            BlendUnsupported::RunOut(e)
            | BlendUnsupported::Surface(e)
            | BlendUnsupported::Ring(e)
            | BlendUnsupported::Fold(e) => (vec![world.edge_name(e)], None),
            BlendUnsupported::Overflow(e, x) | BlendUnsupported::Support(e, x) => {
                (vec![world.edge_name(e), world.edge_name(x)], None)
            }
            BlendUnsupported::Vertex(v) | BlendUnsupported::Crease(v) => (vec![world.vertex_name(v)], None),
            BlendUnsupported::Strip(f) => (vec![world.face_name(f)], None),
        },
    };
    FeatureError::Operation(OperationFailure {
        operation: OperationKind::Blend,
        error: OperationError::Blend(Box::new(error)),
        objects: objects.into_iter().flatten().collect(),
        position,
    })
}
