//! The blend: rounds edges of a body with a rolling ball, all chains of one call together. A blend is a sheet sewn
//! into the body: first the sheet, the body untouched; then everything the sheet touches is cut against it; faces grow
//! or shrink up to the sheet; and which pieces stay follows from every edge having two lanes.
//!
//! | Phase | What | Module |
//! |---|---|---|
//! | A Definition | edges checked, their opening, chains along tangential edges | `definition` |
//! | B Geometry | per edge the blend surface and its contact curves, per vertex the ends of the sheet, the sheet | `sheet` |
//! | C Sewing | the rim of the sheet as edges, supports imprinted, strips removed, crossing faces rerouted, pieces added | `sew` |
//! | D Check | `check_topology` | here |
//!
//! The body keeps its ID and name. Every failure is found in A and B, before anything is written, or is a bug, with
//! one exception: something inside a strip (a hole, a boss, an edge of another feature) shows only when the sewing
//! imprints the supports, and the operation then fails with [`BlendUnsupported::Strip`] on a half-sewn body. The
//! operation runs on the working copy of its feature, which the failed feature discards. Rejected: classifying the
//! loops of every support against the strips in B, which would repeat the imprint.
//!
//! # Deviations
//!
//! The documentation describes the general procedure; implemented is the part the parts of the kernel need most, and
//! every case beyond it fails with [`BlendError::Unsupported`] naming what is missing, never with a wrong body:
//!
//! - **Folded blends only.** Phase B builds the blend surface with `Surface::blend`, which folds the rolling ball of a
//!   constant radius to a cylinder, torus or sphere where the edge is a line or a circle and both supports keep their
//!   shape along it (planes, cylinders, cones, spheres and tori of extrusions, revolutions and their booleans). Every
//!   other edge needs the procedural blend surface ([`BlendUnsupported::Surface`]), as does an edge whose opening
//!   becomes smooth somewhere (a runout, [`BlendUnsupported::RunOut`]).
//! - **Ends of the sheet at the vertex, in closed form.** Instead of extending every sheet beyond the ends of its
//!   chain and finding its cuts with every candidate face (the table of sewing, the groups of its points and the
//!   combinatorial choice of the pieces in C6), phase B computes where the sheet ends at each vertex from the
//!   configuration there: a cap (one chain ends at a vertex of three edges, the third face cuts the blend, shrinking
//!   or growing up to it), a mitre (two chains of the same convexity and radius end at a vertex of three edges and
//!   cut each other), a sphere (three chains of the same convexity and radius meet at a vertex of three edges) and a
//!   joint between tangential edges of one chain. These are the vertices of extruded, revolved and swept parts; a
//!   vertex with more edges, chains of different convexity or radius meeting at a vertex (the two rounds), a change
//!   of support at an end and the corner patch fail with [`BlendUnsupported::Vertex`]. Rejected: a boolean with the
//!   wedge between strip and sheet as a solid, which the documentation rejects as well (it fills a hole under a
//!   concave blend and needs the cuts at the ends all the same).
//! - **Strips without anything in them.** A contact curve that leaves its support before its end (a notch or a cliff
//!   edge) fails with [`BlendUnsupported::Overflow`], a strip with anything but the blended edges and the pieces at
//!   their vertices in it (a hole, a boss, another edge) with [`BlendUnsupported::Strip`]. The exact cases that
//!   designers choose on purpose are resolved as the documentation decides them in B2: a contact curve that reaches
//!   an edge of a cap in its far vertex ends there, one that lies on an edge of its support over its whole range is
//!   that edge (the face vanishes), and the contact curves of two blends that lie on each other between the same
//!   corners are one curve (a full round: the face between vanishes, the blends meet tangentially).
//! - **Options:** only the propagation along tangential edges; corners, the order of rounds, overflows, setbacks and
//!   cliff edges keep the defaults of the documentation, as far as they are implemented.

mod definition;
mod sew;
mod sheet;

use std::sync::Arc;

use pm_errors::{Bug, BugKind};
use pm_geometric_algorithms::IntersectionError;
use pm_geometry::BlendSection;
use pm_naming::Name;
use pm_topology::{BodyId, CheckScope, EdgeId, FaceId, VertexId, World};
use pm_trace::{Module, Span, Trace};

/// How far the search for the end of a sheet reaches beyond the end of its chain and beyond the vertex of an edge that
/// grows to it, as a multiple of the width of the strip.
///
/// Everything a sheet meets lies within one width of the strip from it; two cover every perpendicular and moderately
/// oblique cap: a cap whose plane deviates by 60° from the plane of the cross section needs tan 60° ≈ 1.7 widths, and a
/// more oblique one stands almost parallel to the sheet, where its cut is ill-conditioned and the next edge belongs
/// into the chain.
pub const BLEND_EXTENSION_LIMIT: f64 = 2.0;

/// Points of a contact curve, its ends excluded, at which it is tested whether it runs inside the strip of another
/// blend on the same support.
///
/// The strips of two folded blends are bounded by lines and circles; where one contact curve enters the strip of the
/// other without crossing its contact curve, it stays inside over a part of its length: two rounds side by side on a
/// face too narrow for both, or a round along the rim of the strip of another. Three points at the quarters find
/// every such part longer than a quarter of the curve; a shorter one crosses the contact curve of the other blend,
/// which the intersection of the two finds.
pub const STRIP_SAMPLES: usize = 3;

/// Samples per edge for its opening, the ends included.
///
/// The opening between G1 faces is smooth along the edge; two zeros between neighbouring samples would mean that the
/// faces become tangent twice within an eighth of the edge, and a blend between them would lie below the minimum size.
pub const CONVEXITY_SAMPLES: usize = 8;

/// A chain of edges of the body that the blend treats as one: the given edges and, with propagation, the edges that
/// continue them tangentially.
#[derive(Clone, Debug, PartialEq)]
pub struct BlendChainSpec {
    /// Edges of the body, open or closed as a chain, or each on its own: chains that continue each other tangentially
    /// are united.
    pub edges: Vec<EdgeId>,
    /// The cross section along the whole chain.
    pub section: Arc<BlendSection>,
    /// Edges that phase A rejects as laminar, slit or smooth are passed over silently instead of failing, e.g. the
    /// edges of a chosen face that are not chosen themselves.
    pub skip_unblendable: bool,
}

/// The options of a blend.
///
/// Deviation: only the propagation; the style of corners, the order of rounds, the resolution of overflows, setbacks
/// and cliff edges join with the corner patches, the rounds and the overflows they choose between.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BlendOptions {
    /// Continue chains along tangentially adjoining edges.
    pub propagate: bool,
}

impl Default for BlendOptions {
    /// Propagation on, as in the documentation.
    fn default() -> BlendOptions {
        BlendOptions { propagate: true }
    }
}

/// What a new face of a blend arises from, for its name and for errors. The IDs are objects of the body before the
/// operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum BlendCell {
    /// The blend surface of an edge.
    Blend(EdgeId),
    /// The corner face at a vertex.
    Corner(VertexId),
}

/// What a blend created.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BlendResult {
    /// All new faces, in a fixed order: per chain the pieces of its edges, then the corners. Empty if every edge was
    /// passed over with `skip_unblendable`; the body is unchanged then.
    pub faces: Vec<FaceId>,
}

/// With what a piece of a sheet was cut, for the message.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SewPartner {
    /// A face of the body.
    Face(FaceId),
    /// An edge of the body.
    Edge(EdgeId),
    /// A piece of another sheet or of another edge.
    Sheet(BlendCell),
}

/// What the blend does not resolve yet; the operation fails visibly instead of building something else.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BlendUnsupported {
    /// The opening of the edge becomes smooth along it (a runout), which needs the procedural blend surface.
    RunOut(EdgeId),
    /// The blend along the edge does not fold to a cylinder, torus or sphere: the edge is no line or circle, or a
    /// support does not keep its shape along it.
    Surface(EdgeId),
    /// The contact curve of the blend along the edge leaves its support over the other edge before the chain ends, or
    /// lies on it: a notch or a cliff edge.
    Overflow(EdgeId, EdgeId),
    /// A configuration at the vertex the sewing does not resolve: more than three edges, chains of different
    /// convexity or radius, a change of support at an end, or a corner of different radii.
    Vertex(VertexId),
    /// Something lies in the strip the blend removes from the face: a hole, a boss, an edge of another feature, or
    /// the strip of another blend, which meets or overlaps this one and would consume the face.
    Strip(FaceId),
}

/// Why a blend failed. All are failures, not bugs: they depend on the model.
///
/// Only the variants the implemented phases can produce are present; those of the rounds, the overflows, the
/// extension of faces, the corner patches and the combinatorial choice join with them.
#[derive(Clone, Debug, PartialEq)]
pub enum BlendError {
    /// The edge has one lane: it lies on the rim of a sheet.
    LaminarEdge(EdgeId),
    /// Both lanes of the edge lie in the same face.
    SlitEdge(EdgeId),
    /// The faces are tangent along the whole edge; there is nothing to round.
    SmoothEdge(EdgeId),
    /// The radius lies below the minimum size of the edge.
    TooSmall(EdgeId),
    /// Two chains continue each other tangentially at the vertex with different cross sections.
    ChainConflict(VertexId),
    /// No ball of the radius fits at t: the edge is more tightly curved than the radius, or the radius does not fit
    /// between the faces.
    TooBig(EdgeId, f64),
    /// The contact curve does not reach the rim of its support near the vertex, where the face that caps the blend
    /// would cut it.
    NoCap(VertexId),
    /// An intersection of a piece of the sheet failed.
    IntersectionFailed(BlendCell, SewPartner, IntersectionError),
    /// What the blend does not resolve yet.
    Unsupported(BlendUnsupported),
}

/// See [`crate::OperationsWorld::blend`].
pub(crate) fn blend(
    world: &mut World,
    body: BodyId,
    chains: &[BlendChainSpec],
    options: BlendOptions,
    mut name: impl FnMut(&World, BlendCell) -> Option<Name>,
) -> Result<BlendResult, BlendError> {
    Trace::span(Span::Blend, Module::Operations, || {
        let chains = Trace::span(Span::BlendDefinition, Module::Operations, || {
            definition::chains(world, body, chains, options)
        })?;
        if chains.is_empty() {
            return Ok(BlendResult { faces: Vec::new() });
        }
        let sheet = Trace::span(Span::BlendGeometry, Module::Operations, || sheet::build(world, &chains))?;
        let names: Vec<Name> = sheet
            .pieces
            .iter()
            .map(|piece| name(world, piece.cell).unwrap_or_else(|| crate::unnamed(piece.cell)))
            .collect();
        let faces = Trace::span(Span::BlendSew, Module::Operations, || sew::sew(world, &sheet, names))?;
        Trace::span(Span::BlendCheck, Module::Operations, || {
            let errors = world.check_topology(CheckScope::Operation);
            if !errors.is_empty() {
                Bug::raise(
                    BugKind::Check,
                    Module::Operations,
                    vec![world.body(body).name().clone()],
                    format!("the result of a blend violates the topology: {errors:?}"),
                );
            }
        });
        Ok(BlendResult { faces })
    })
}
