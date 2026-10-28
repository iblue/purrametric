//! The blend: rounds edges of a body with a rolling ball, all chains of one call together. A blend is a sheet sewn
//! into the body: first the sheet, the body untouched; then everything the sheet touches is cut against it; faces grow
//! or shrink up to the sheet; and which pieces stay follows from every edge having two lanes.
//!
//! | Phase | What | Module |
//! |---|---|---|
//! | A Definition | edges checked, their opening, chains along tangential edges | `definition` |
//! | B Geometry | per edge the blend surface and its contact curves traced against the supports, the sheet | `trace` |
//! | C Sewing | the rim of the sheet as edges, cuts, groups, supports imprinted, faces rerouted, pieces chosen | `sew` |
//! | D Check | `check_topology` | here |
//!
//! **Closed form as a shortcut.** Where every blend folds to an analytic type and every vertex where a chain ends is
//! one of the configurations of extruded and revolved parts (a cap at a vertex of three edges, a mitre of two chains
//! of the same radius, a sphere where three meet, a joint of tangential edges), the module `sheet` computes where the
//! sheet ends at each vertex in closed form, and `sew` (its first half) sews it with the cuts known. That is an
//! optimization: it gives the same body within the tolerance as the general path (tested against it), which needs
//! the extension of the sheet beyond its ends, the table of cuts and the combinatorial choice of its pieces. Where the
//! shortcut does not apply, or fails, the general path decides: the shortcut runs on a copy of the world (O(1), the
//! world is persistent), and only its success is kept.
//!
//! The body keeps its ID and name. A failure leaves the world as it was, or (in the general path) is found after
//! parts of the body were written, on the working copy of the feature, which the failed feature discards.
//!
//! # Deviations
//!
//! What the general path does not resolve yet fails with [`BlendError::Unsupported`] naming what is missing, never
//! with a wrong body:
//!
//! - **Corner faces** only in closed form: a sphere where three blends of the same convexity and radius meet at a
//!   vertex of three edges. A corner the closed form does not take needs the setback patch
//!   ([`BlendUnsupported::Vertex`]), unless the options ask for mitres there.
//! - **Rounds:** chains of different convexity at a vertex need two rounds ([`BlendUnsupported::Vertex`]), and the
//!   options therefore have no order of rounds.
//! - **Support:** a contact curve that crosses a smooth edge changes its support there, on the edge or in the
//!   extension beyond the end of the chain: the piece goes on on the face beyond. Through a vertex of the support it
//!   does not ([`BlendUnsupported::Support`]); a cliff edge needs the support by a curve
//!   ([`BlendUnsupported::Overflow`]). At a joint of tangential edges the support may change across the smooth edge
//!   through the vertex (the lines and arcs of a rounded rim): the contact curves meet on that edge.
//! - **Continuation of an edge** (the anchor `Beyond`): built where a contact curve stays on its support beyond the
//!   end of its chain and the continuation of the edge of the support at the vertex ends it (the cap that grows at
//!   the inner corner of an L, B4). An edge whose vertex lies in the strip is not extended up to the sheet: the wall
//!   of a boss in the strip fails with [`BlendError::Unclosed`].
//! - **Ends no face caps** (B4 fails them with `NoCap`): where a contact curve stays inside a planar support beyond
//!   the end of its chain and nothing ends it there (the arc of a D-shaped boss whose lines meet it at a corner), the
//!   blend ends at its cross section, closed by a planar end face ([`BlendCell::End`], `BlendKind::End`), or by the
//!   face that lies flush with the cross section there, which grows over it.
//! - **Ring edges** whose closed contact curve crosses the boundary of its support or another contact curve: the
//!   closed curve would need splitting at corners around its period ([`BlendUnsupported::Ring`]). A ring edge whose
//!   contact curves stay inside or outside their supports becomes an annulus.
//! - **Runouts** ([`BlendUnsupported::RunOut`]): the closed form of the cross section where the supports become
//!   tangent.
//! - **Options:** propagation, the style of corners, the policy of overflows and the cliff edges; setbacks join with
//!   the setback patch.

mod definition;
mod sew;
mod sheet;
mod stitch;
mod trace;

use std::sync::Arc;

use pm_errors::{Bug, BugKind};
use pm_geometric_algorithms::IntersectionError;
use pm_geometry::{BlendSection, DomainLimit};
use pm_naming::Name;
use pm_numerics::Vec3;
use pm_topology::{BodyId, CheckScope, EdgeId, FaceId, VertexId, World};
use pm_trace::{Module, Span, Trace};

/// How far the search for the end of a sheet reaches beyond the end of its chain and beyond the vertex of an edge that
/// grows to it, as a multiple of the width of the strip; at a vertex where several chains end (a mitre), of the widest
/// strip of their blends, which is what the sheet of each meets beyond the vertex.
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
/// Deviation: without the order of rounds and the setbacks, which join with the rounds and the setback patch.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BlendOptions {
    /// Continue chains along tangentially adjoining edges.
    pub propagate: bool,
    /// The treatment of a corner where all edges are blended; empty: a smooth corner for a circular cross section.
    pub corner: Option<CornerStyle>,
    /// The allowed resolutions of an overflow over a sharp edge.
    pub overflow: OverflowPolicy,
    /// Edges that stay as cliff edges when a blend overflows them, whatever the policy.
    pub cliff_edges: Vec<EdgeId>,
}

impl Default for BlendOptions {
    /// Propagation on, smooth corners, cliff edges and notches allowed, no cliff edge named: the defaults of the
    /// documentation.
    fn default() -> BlendOptions {
        BlendOptions {
            propagate: true,
            corner: None,
            overflow: OverflowPolicy::default(),
            cliff_edges: Vec::new(),
        }
    }
}

/// The treatment of a corner at which all edges are blended.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CornerStyle {
    /// A corner face, G1 to all neighbours: a sphere where one fits.
    Smooth,
    /// The blends cut each other pairwise, the corner stays sharp.
    Mitre,
}

/// The allowed resolutions of an overflow of a contact curve over a sharp edge of its support.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct OverflowPolicy {
    /// Cliff edge allowed: the ball rolls along the overflowed edge, which stays.
    pub cliff: bool,
    /// Notch allowed: the blend runs on along the continuation of its support, and the face behind the edge grows or
    /// shrinks up to it.
    pub notch: bool,
}

impl Default for OverflowPolicy {
    /// Both allowed, as in the documentation.
    fn default() -> OverflowPolicy {
        OverflowPolicy {
            cliff: true,
            notch: true,
        }
    }
}

/// What must grow beyond the end of its range for a blend.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ExtendTarget {
    /// The surface of the face.
    Face(FaceId),
    /// The curve of the edge, or the blend surface along it.
    Edge(EdgeId),
}

/// What a new face of a blend arises from, for its name and for errors. The IDs are objects of the body before the
/// operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum BlendCell {
    /// The blend surface of an edge.
    Blend(EdgeId),
    /// The corner face at a vertex.
    Corner(VertexId),
    /// The end face that closes the blend of the edge across its cross section at the vertex where its chain ends.
    End(EdgeId, VertexId),
}

/// What a blend created.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BlendResult {
    /// All new faces, in a fixed order: per chain the pieces of its edges, then the corners and the end faces. Empty if
    /// every edge was passed over with `skip_unblendable`; the body is unchanged then.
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
    /// lies on it in a way the sheet does not resolve: a cliff edge, which needs the support by a curve.
    Overflow(EdgeId, EdgeId),
    /// The contact curve of the blend along the edge crosses the other edge, which is smooth or joins the supports of
    /// two pieces of a chain: a change of support, which needs a new piece on the face beyond.
    Support(EdgeId, EdgeId),
    /// The blend of a ring edge whose closed contact curve crosses the boundary of its support or the contact curve
    /// of another blend.
    Ring(EdgeId),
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
    /// The contact curve of the blend along the edge overflows the other edge, and the options allow no resolution.
    Overflow(EdgeId, EdgeId),
    /// A surface or curve would have to grow beyond the end of its range: what, and why the range ends there.
    CannotExtend(ExtendTarget, DomainLimit),
    /// A group of points of the sewing would need this tolerance, above the largest local tolerance.
    ToleranceExceeded(Vec3, f64),
    /// Two vertices of the body fall into one group of the sewing: the body has a detail below the minimum size.
    BelowMinimumSize(VertexId, VertexId),
    /// For a gap in the rim of a crossing face there is no single path along its cuts with the sheet, or the face
    /// would be lost and rerouted at once.
    Unclosed(FaceId),
    /// After the choice of the pieces, edges would have one or three lanes; the middles of those edges.
    NotManifold(Vec<Vec3>),
    /// An intersection of a piece of the sheet failed.
    IntersectionFailed(BlendCell, SewPartner, IntersectionError),
    /// What the blend does not resolve yet.
    Unsupported(BlendUnsupported),
}

/// Which way phase B and C go: the closed form where it applies with the general path where it does not (the
/// operation), or one of them alone (the tests, which compare the two).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Path {
    /// The closed form, on a copy of the world; where it does not apply or fails, the general path.
    Any,
    /// The closed form alone.
    Closed,
    /// The general path alone.
    General,
}

/// See [`crate::OperationsWorld::blend`].
pub(crate) fn blend(
    world: &mut World,
    body: BodyId,
    chains: &[BlendChainSpec],
    options: BlendOptions,
    name: impl FnMut(&World, BlendCell) -> Option<Name>,
) -> Result<BlendResult, BlendError> {
    blend_by(world, body, chains, options, name, Path::Any)
}

/// The blend along `path`, see [`Path`]. The closed form writes into a copy of the world (O(1), the world is
/// persistent), which replaces the world only when it succeeds: its failure is not that of the operation, which
/// the general path decides.
pub(crate) fn blend_by(
    world: &mut World,
    body: BodyId,
    chains: &[BlendChainSpec],
    options: BlendOptions,
    mut name: impl FnMut(&World, BlendCell) -> Option<Name>,
    path: Path,
) -> Result<BlendResult, BlendError> {
    Trace::span(Span::Blend, Module::Operations, || {
        let chains = Trace::span(Span::BlendDefinition, Module::Operations, || {
            definition::chains(world, body, chains, &options)
        })?;
        if chains.is_empty() {
            return Ok(BlendResult { faces: Vec::new() });
        }
        let mut names = |world: &World, cells: Vec<BlendCell>| -> Vec<Name> {
            cells
                .into_iter()
                .map(|cell| name(world, cell).unwrap_or_else(|| crate::unnamed(cell)))
                .collect()
        };
        if path != Path::General {
            let mut copy = world.clone();
            let closed = Trace::span(Span::BlendGeometry, Module::Operations, || sheet::build(&copy, &chains))
                .and_then(|sheet| {
                    let cells = sheet.pieces.iter().map(|p| p.cell).collect();
                    let names = names(&copy, cells);
                    Trace::span(Span::BlendSew, Module::Operations, || {
                        sew::sew(&mut copy, &sheet, names)
                    })
                });
            match closed {
                Ok(faces) => {
                    *world = copy;
                    check(world, body);
                    return Ok(BlendResult { faces });
                }
                Err(error) if path == Path::Closed => return Err(error),
                Err(_) => {}
            }
        }
        let traced = Trace::span(Span::BlendGeometry, Module::Operations, || {
            trace::trace(world, &chains, &options)
        })?;
        let cells = traced.sheet.pieces.iter().map(|p| p.cell).collect();
        let names = names(world, cells);
        let faces = Trace::span(Span::BlendSew, Module::Operations, || {
            stitch::sew(world, &traced, names)
        })?;
        check(world, body);
        Ok(BlendResult { faces })
    })
}

/// Phase D: the local invariants of the topology after the blend; a violation is a bug of the operation.
fn check(world: &World, body: BodyId) {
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
}
