//! The boolean: union, difference and intersection of solids in one world. Because both operands lie in the same world
//! nothing is copied; faces of the tool move into the result.
//!
//! | Phase | What | Module |
//! |---|---|---|
//! | 1 Candidates | pairs of vertices, edges and faces of both operands whose boxes meet | `table` |
//! | 2 Events | vertex–vertex to edge–face: points and sections of edges lying on the other operand | `table` |
//! | 3 Cut curves | face–face: pieces that end at events; faces lying on each other | `table` |
//! | 4 Groups | all points once into groups, with position and tolerance | `table` |
//! | 5 Imprinting | each operand on its own: vertices, split edges, cut edges, split faces | `stamp` |
//! | 6 Classifying | every region inside, outside or on, locally at the cut edges | `regions` |
//! | 7 Assembling | the pieces chosen by the operation, joined along the cut edges into shells, bodies | `assemble` |
//! | 8 Checking | `check_topology` | here |
//!
//! Four decisions shape the phases. **Low dimensions first**: an edge is cut once against the face of the other
//! operand, and both faces at the edge take that result, so their cut curves cannot contradict each other at the
//! edge. **Collect first, then decide once**: all geometric answers go into one table; decided is afterwards, for all
//! of them. **Failing instead of compressing**: a detail of an operand below its tolerance (two of its vertices in one
//! group) fails the boolean instead of changing the operand. **Existing geometry stays where it is**: a group with a
//! vertex keeps its point, and its tolerance grows.
//!
//! All results of phases 1 to 4 lie in one table. The phases that the documentation runs in parallel per pair run one
//! after the other here, in the fixed order of the pairs; the result is the same, and the parallel form joins when a
//! measurement asks for it.
//!
//! **Sheets.** Decision (the documentation leaves it open): a sheet has no inside; in its place stands the side behind
//! it, from which its normals point away, locally at the seams and, for a region without one, at the nearest point of
//! the sheet. With that the phases and the table of the selection stay as they are:
//!
//! | target | tool | `Subtract` | `Intersect` |
//! |---|---|---|---|
//! | solid | sheet | the part in front of the sheet, closed by the pieces of the sheet in it | the part behind, alike |
//! | sheet | solid | the pieces of the sheet outside the solid: with a hole or trimmed | the pieces inside |
//!
//! A sheet tool has to divide the target: where its rim lies in the target, the target has no side there
//! ([`BooleanError::NotDividing`]). A union with a sheet and two sheets are no boolean of the kernel
//! ([`BooleanError::SheetOperands`]): the union of a solid and a sheet is no solid, and joining sheets is stitching.

mod assemble;
mod regions;
mod stamp;
mod table;

use std::collections::{BTreeMap, BTreeSet};

use pm_errors::{Bug, BugKind};
use pm_face_algorithms::prelude::*;
use pm_face_algorithms::{Containment3, FaceIndex};
use pm_geometric_algorithms::IntersectionError;
use pm_geometry::CurveEval;
use pm_naming::Name;
use pm_numerics::Vec3;
use pm_topology::{BodyId, BodyKind, CheckScope, Closedness, EdgeId, FaceId, VertexId, World};
use pm_trace::Module;

/// The operation of a boolean.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum BoolOp {
    /// Target ∪ tools.
    Unite,
    /// Target ∖ tools.
    Subtract,
    /// Target ∩ tools.
    Intersect,
}

/// What remains of a boolean.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BooleanResult {
    /// The bodies that remain: one, several (a subtraction can cut a part into pieces, a union can leave bodies that
    /// only touch) or none.
    pub bodies: Vec<BodyId>,
    /// Per tool, same index as the tools: whether it shares volume with the bodies it was processed against.
    pub overlaps: Vec<bool>,
    /// The edges of the result the boolean created or changed, ascending: the cut edges and the edges joined along
    /// them, and every edge at a vertex where it split edges or cut edges end. Across them faces of the result may lie
    /// side by side on one surface, and at their vertices edges may continue each other on one curve, for
    /// [`crate::OperationsWorld::merge_faces_along`].
    ///
    /// Addition: the boolean does not merge (see the module), so it tells the feature where to look.
    pub edges: Vec<EdgeId>,
}

/// A pair of objects of both operands whose boxes, each grown by its tolerance, meet. Ordered by kind in the order of
/// the dimensions and then by IDs.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum CandidatePair {
    /// A vertex of the target and one of the tool.
    VertexVertex(VertexId, VertexId),
    /// A vertex of one operand and an edge of the other.
    VertexEdge(VertexId, EdgeId),
    /// An edge of the target and one of the tool.
    EdgeEdge(EdgeId, EdgeId),
    /// A vertex of one operand and a face of the other.
    VertexFace(VertexId, FaceId),
    /// An edge of one operand and a face of the other.
    EdgeFace(EdgeId, FaceId),
    /// A face of the target and one of the tool.
    FaceFace(FaceId, FaceId),
}

/// Why a boolean failed. All are failures, not bugs: they depend on the model.
#[derive(Clone, Debug, PartialEq)]
pub enum BooleanError {
    /// An operand is a solid with an open shell.
    OpenOperand(BodyId),
    /// A group of points at this position would need this tolerance, above `MAX_LOCAL_TOL`.
    ToleranceExceeded(Vec3, f64),
    /// Two vertices of the same operand fall into one group: a detail below the minimum size.
    BelowMinimumSize(VertexId, VertexId),
    /// The result would have edges with more than two lanes in one body.
    NotManifold(Vec<EdgeId>),
    /// Two faces of one body of the result touch without a common edge.
    Touching(FaceId, FaceId),
    /// An intersection of a pair failed: it does not converge, two surfaces lie on each other without edges at the
    /// rim, they touch along an unknown curve, or the pair needs a curve the geometry does not have yet.
    IntersectionFailed(CandidatePair, IntersectionError),
    /// A sheet in a combination the boolean does not join: in a union, or against another sheet.
    SheetOperands(BodyId),
    /// The sheet tool does not divide the target: its rim lies in the target, so the target has no side there.
    NotDividing(BodyId),
}

/// The operands of one step: the bodies of the target (the target itself, or what earlier tools left of it) and one
/// tool, with their objects.
///
/// Invariant: `faces`, `edges` and `vertices` are sorted per side (0 the target, 1 the tool); `origin` names for every
/// face the index of its body in `bodies` (the bodies of the target, then the tool). Established by
/// [`Operands::new`].
#[derive(Clone, Debug)]
pub(crate) struct Operands {
    pub(crate) bodies: Vec<BodyId>,
    /// Per side whether its bodies are sheets.
    pub(crate) sheets: [bool; 2],
    pub(crate) faces: [Vec<FaceId>; 2],
    pub(crate) edges: [Vec<EdgeId>; 2],
    pub(crate) vertices: [Vec<VertexId>; 2],
    pub(crate) origin: BTreeMap<FaceId, usize>,
}

impl Operands {
    /// The operands `target` (one or more bodies) and `tool`.
    fn new(world: &World, target: &[BodyId], tool: BodyId) -> Operands {
        let bodies: Vec<BodyId> = target.iter().copied().chain([tool]).collect();
        let mut origin = BTreeMap::new();
        let mut faces: [Vec<FaceId>; 2] = [Vec::new(), Vec::new()];
        for (i, &b) in bodies.iter().enumerate() {
            let side = usize::from(i + 1 == bodies.len());
            for f in world.body(b).faces() {
                origin.insert(f.id(), i);
                faces[side].push(f.id());
            }
        }
        let mut edges: [Vec<EdgeId>; 2] = [Vec::new(), Vec::new()];
        let mut vertices: [Vec<VertexId>; 2] = [Vec::new(), Vec::new()];
        for side in 0..2 {
            faces[side].sort_unstable();
            let (mut e, mut v) = world.edges_and_vertices(&faces[side]);
            e.sort_unstable();
            v.sort_unstable();
            edges[side] = e;
            vertices[side] = v;
        }
        let sheet = |b: BodyId| world.body(b).kind() == BodyKind::Sheet;
        Operands {
            sheets: [sheet(bodies[0]), sheet(bodies[bodies.len() - 1])],
            bodies,
            faces,
            edges,
            vertices,
            origin,
        }
    }

    /// The side (0 the target, 1 the tool) of a face of the operands, empty for another face.
    pub(crate) fn side_of_face(&self, face: FaceId) -> Option<usize> {
        (0..2).find(|&s| self.faces[s].binary_search(&face).is_ok())
    }

    /// The side of an edge of the operands.
    pub(crate) fn side_of_edge(&self, edge: EdgeId) -> Option<usize> {
        (0..2).find(|&s| self.edges[s].binary_search(&edge).is_ok())
    }

    /// The side of a vertex of the operands.
    pub(crate) fn side_of_vertex(&self, vertex: VertexId) -> Option<usize> {
        (0..2).find(|&s| self.vertices[s].binary_search(&vertex).is_ok())
    }
}

/// See [`crate::OperationsWorld::boolean`].
pub(crate) fn boolean(
    world: &mut World,
    target: BodyId,
    tools: &[BodyId],
    op: BoolOp,
) -> Result<BooleanResult, BooleanError> {
    let mut operands: Vec<BodyId> = [target].iter().chain(tools).copied().collect();
    operands.sort_unstable();
    assert!(
        operands.windows(2).all(|w| w[0] != w[1]),
        "the target and the tools of a boolean are distinct bodies, got {target:?} and {tools:?}"
    );
    let sheets: BTreeMap<BodyId, bool> = [target]
        .iter()
        .chain(tools)
        .map(|&b| (b, world.body(b).kind() == BodyKind::Sheet))
        .collect();
    let sheet = |b: BodyId| sheets[&b];
    for &body in [target].iter().chain(tools) {
        if !sheet(body) && world.body(body).shells().any(|s| s.closedness() == Closedness::Open) {
            return Err(BooleanError::OpenOperand(body));
        }
    }
    for &tool in tools {
        if (sheet(tool) || sheet(target)) && (op == BoolOp::Unite || sheet(tool) == sheet(target)) {
            return Err(BooleanError::SheetOperands(if sheet(tool) { tool } else { target }));
        }
    }
    let mut bodies = vec![target];
    let mut overlaps = Vec::with_capacity(tools.len());
    let mut edges = BTreeSet::new();
    for &tool in tools {
        if sheet(tool) && rim_inside(world, &bodies, tool) {
            return Err(BooleanError::NotDividing(tool));
        }
        let operands = Operands::new(world, &bodies, tool);
        let table = table::Table::build(world, &operands)?;
        let stamped = stamp::stamp(world, &operands, &table)?;
        let classes = regions::classify(world, &operands, &table, &stamped)?;
        overlaps.push(classes.overlap);
        bodies = assemble::assemble(world, &operands, &table, &stamped, &classes, op)?;
        edges.extend(stamped.touched(world));
    }
    let errors = world.check_topology(CheckScope::Operation);
    if !errors.is_empty() {
        Bug::raise(
            BugKind::Check,
            Module::Operations,
            bodies.iter().map(|&b| world.body(b).name().clone()).collect(),
            format!("the result of a boolean violates the topology: {errors:?}"),
        );
    }
    let edges = edges
        .into_iter()
        .filter(|&e| world.edges().try_get(e).is_some())
        .collect();
    Ok(BooleanResult {
        bodies,
        overlaps,
        edges,
    })
}

/// True if an edge of the rim of the sheet `tool` (an edge with one lane) lies inside one of the solids `target`, at
/// its middle: the sheet then ends within the target and cannot divide it. Where the rim crosses the boundary of the
/// target instead, imprinting finds the chain that ends in a face.
fn rim_inside(world: &World, target: &[BodyId], tool: BodyId) -> bool {
    let indices: Vec<(BodyId, FaceIndex)> = target.iter().map(|&b| (b, FaceIndex::new(world.body(b)))).collect();
    world.body(tool).edges().filter(|e| e.lanes().count() == 1).any(|e| {
        let p = e.curve().eval((e.t0() + e.t1()) / 2.0);
        indices
            .iter()
            .any(|(b, index)| world.body(*b).classify(p, Some(index)) == Containment3::Inside)
    })
}

/// Raises [`BugKind::Inconsistent`] from the boolean: two of its answers about the `objects` contradict each other.
#[cold]
#[track_caller]
pub(crate) fn inconsistent(objects: Vec<Name>, detail: String) -> ! {
    Bug::raise(BugKind::Inconsistent, Module::Operations, objects, detail)
}

/// The names of `faces`, e.g. the objects of a bug; faces always have one.
pub(crate) fn face_names(world: &World, faces: impl IntoIterator<Item = FaceId>) -> Vec<Name> {
    faces.into_iter().map(|f| world.face(f).name().clone()).collect()
}

/// The names of the faces at `edge`, e.g. the objects of a bug about an edge, which may have no name yet.
pub(crate) fn names_at(world: &World, edge: EdgeId) -> Vec<Name> {
    face_names(world, world.edge(edge).lanes().map(|l| l.face().id()))
}
