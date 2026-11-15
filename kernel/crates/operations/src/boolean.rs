//! The boolean: union, difference and intersection of solids in one world. Because both operands lie in the same world
//! nothing is copied; faces of the tool move into the result.
//!
//! | Phase | What | Module |
//! |---|---|---|
//! | 1 Candidates | pairs of vertices, edges and faces of both operands whose boxes meet | `arrangement::table` |
//! | 2 Events | vertex–vertex to edge–face: points and sections of edges on the other operand | `arrangement::table` |
//! | 3 Cut curves | face–face: pieces that end at events; faces lying on each other | `arrangement::table` |
//! | 4 Groups | all points once into groups, with position and tolerance | `arrangement::table` |
//! | 5 Imprinting | each operand on its own: vertices, split edges, cut edges, split faces | `arrangement::stamp` |
//! | 6 Classifying | every region inside, outside or on, locally at the cut edges | `regions` |
//! | 7 Assembling | the chosen pieces joined along the cut edges, shells, bodies | `assemble`, `arrangement::join` |
//! | 8 Checking | `check_topology` | here |
//!
//! Four decisions shape the phases. **Low dimensions first**: an edge is cut once against the face of the other
//! operand, and both faces at the edge take that result, so their cut curves cannot contradict each other at the
//! edge. **Collect first, then decide once**: all geometric answers go into one table; decided is afterwards, for all
//! of them. **Failing instead of compressing**: a detail of an operand below its tolerance (two of its vertices in one
//! group) fails the boolean instead of changing the operand. **Existing geometry stays where it is**: a group with a
//! vertex keeps its point, and its tolerance grows.
//!
//! Phases 1 to 5 are the arrangement of the operands (module `arrangement`), which knows no operation: the faces of
//! the target are its participant [`TARGET`], those of the tools its participant [`TOOL`], and its errors become those
//! of the boolean with the same codes. Between the two halves of phase 5 the boolean checks that a sheet tool divides
//! the target ([`loose_end`]). The selection (phases 6 and 7 but the joining) is the boolean's.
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

use regions::Classes;

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};
use std::ops::Range;

use pm_analysis::prelude::*;
use pm_errors::{Bug, BugKind};
use pm_face_algorithms::prelude::*;
use pm_face_algorithms::{Containment3, FaceIndex};
use pm_geometric_algorithms::IntersectionError;
use pm_geometry::{Curve, CurveEval};
use pm_numerics::{Box3, BoxTree, LINEAR_RESOLUTION, MAX_LOCAL_TOL, Vec3, compare_exact, exceeds_local_tolerance};
use pm_oriented_geometry::faces_space_box;
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, CheckError, CheckScope, Closedness, EdgeId, FaceId, VertexId, World};
use pm_trace::Module;

use crate::arrangement::stamp::{Stamped, Stamping};
use crate::arrangement::table::Table;
use crate::arrangement::{
    ArrangementError, CandidatePair, Imprint, ParticipantId, ParticipantSpec, Participants, inconsistent,
};
use crate::imprint::ImprintEdge;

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
    /// A ring edge of an operand that the other operand cuts has a curve that does not repeat over its range
    /// ([`pm_topology::EdgeRef::repeats_over_range`]): a seam at the start of its range, across which its pieces
    /// cannot run. A topology without seams needs a ring edge on a curve that runs on; the creator of the edge broke
    /// that. Addition to the documentation, which assumes it.
    SeamedRing(EdgeId),
    /// The cuts do not decide the piece of this face: they end inside it without closing a ring, a region of it lies
    /// inside the other operand at one seam and outside at another, or the result leaves the shell open there. Addition
    /// to the documentation: what the intersections give for operands that touch within their tolerances need not be
    /// consistent.
    Unresolved(FaceId),
}

impl From<ArrangementError> for BooleanError {
    /// The error of the boolean for a failure of its arrangement, each with the code it names.
    fn from(error: ArrangementError) -> BooleanError {
        match error {
            ArrangementError::IntersectionFailed(pair, e) => BooleanError::IntersectionFailed(pair, e),
            ArrangementError::ToleranceExceeded(p, tol) => BooleanError::ToleranceExceeded(p, tol),
            ArrangementError::BelowMinimumSize(a, b) => BooleanError::BelowMinimumSize(a, b),
            ArrangementError::SeamedRing(edge) => BooleanError::SeamedRing(edge),
            ArrangementError::NoRing(face) => BooleanError::Unresolved(face),
            ArrangementError::NotManifold(edges) => BooleanError::NotManifold(edges),
            ArrangementError::PinchedLoop(face) => unreachable!("the boolean reroutes no face, {face:?}"),
        }
    }
}

/// The participant of the arrangement of a step that holds the faces of the bodies of the target.
pub(crate) const TARGET: ParticipantId = ParticipantId(0);

/// The participant of the arrangement of a step that holds the faces of the tools.
pub(crate) const TOOL: ParticipantId = ParticipantId(1);

/// The operands of one step: the bodies of the target (the target itself, or what earlier tools left of it) and the
/// tools of a batch ([`batches`]), and the participants of the arrangement made of their faces, [`TARGET`] and
/// [`TOOL`]. The tools of a batch form one side, the tool side; a batch of several tools has no sheet.
///
/// Invariant: `bodies` holds the `targets` bodies of the target, then the tools; `origin` names for every face the
/// index of its body in `bodies`; `participants` holds exactly the faces of the target and of the tools, in this
/// order, all imprinted but the faces of a solid tool of a sheet target, which the boolean drops whatever they are.
/// Established by [`Operands::new`].
#[derive(Clone, Debug)]
pub(crate) struct Operands {
    pub(crate) bodies: Vec<BodyId>,
    /// The number of bodies of the target at the front of `bodies`.
    pub(crate) targets: usize,
    /// Per side (0 the target, 1 the tools) whether its bodies are sheets.
    pub(crate) sheets: [bool; 2],
    pub(crate) participants: Participants,
    pub(crate) origin: BTreeMap<FaceId, usize>,
}

impl Operands {
    /// The operands `target` (one or more bodies) and `tools`.
    ///
    /// # Preconditions
    /// `tools` is not empty; several tools are solids.
    fn new(world: &World, target: &[BodyId], tools: &[BodyId]) -> Operands {
        let bodies: Vec<BodyId> = target.iter().chain(tools).copied().collect();
        let mut origin = BTreeMap::new();
        let mut faces: [Vec<FaceId>; 2] = [Vec::new(), Vec::new()];
        for (i, of_body) in world.faces_of_bodies(&bodies).into_iter().enumerate() {
            let side = usize::from(i >= target.len());
            for f in of_body {
                origin.insert(f, i);
                faces[side].push(f);
            }
        }
        let sheet = |b: BodyId| world.body(b).kind() == BodyKind::Sheet;
        assert!(
            tools.len() == 1 || !tools.iter().any(|&t| sheet(t)),
            "a batch of several tools has no sheet, got {tools:?}"
        );
        let sheets = [sheet(bodies[0]), sheet(tools[0])];
        let [of_target, of_tools] = faces;
        let specs = vec![
            // Valid bodies, whose faces meet only along their edges.
            ParticipantSpec {
                faces: of_target,
                imprint: Imprint::Faces,
                embedded: true,
                continued: Vec::new(),
            },
            ParticipantSpec {
                faces: of_tools,
                imprint: if sheets[0] { Imprint::EdgesOnly } else { Imprint::Faces },
                embedded: true,
                continued: Vec::new(),
            },
        ];
        Operands {
            sheets,
            targets: target.len(),
            bodies,
            participants: Participants::new(world, specs),
            origin,
        }
    }

    /// The bodies of the target.
    pub(crate) fn targets(&self) -> &[BodyId] {
        &self.bodies[..self.targets]
    }

    /// The tools.
    pub(crate) fn tools(&self) -> &[BodyId] {
        &self.bodies[self.targets..]
    }

    /// The side (0 the target, 1 the tool) of a face of the operands, empty for another face.
    pub(crate) fn side_of_face(&self, face: FaceId) -> Option<usize> {
        self.participants.of_face(face).map(|p| p.0)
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
    // The faces of all operands in one pass over the world, not one per body: a pattern has thousands of tools.
    let operand_faces = world.faces_of_bodies(&[target].iter().chain(tools).copied().collect::<Vec<BodyId>>());
    let faces_of = |i: usize| operand_faces[i].iter().map(|&f| world.face(f));
    for (i, &body) in [target].iter().chain(tools).enumerate() {
        if !sheet(body) && Closedness::of_faces(faces_of(i)) == Closedness::Open {
            return Err(BooleanError::OpenOperand(body));
        }
    }
    for &tool in tools {
        if (sheet(tool) || sheet(target)) && (op == BoolOp::Unite || sheet(tool) == sheet(target)) {
            return Err(BooleanError::SheetOperands(if sheet(tool) { tool } else { target }));
        }
    }
    let mut bodies = vec![target];
    let mut overlaps = vec![false; tools.len()];
    let mut edges = BTreeSet::new();
    let batched = op != BoolOp::Intersect && !sheet(target) && !tools.iter().any(|&t| sheet(t));
    let (batches, boxes) = if batched {
        let boxes: Vec<Box3> = (0..tools.len())
            .map(|i| faces_space_box(faces_of(i + 1)).expanded(BATCH_GAP))
            .collect();
        (batches(&boxes), boxes)
    } else {
        ((0..tools.len()).map(|i| i..i + 1).collect(), Vec::new())
    };
    let mut progress = Progress {
        overlaps: &mut overlaps,
        edges: &mut edges,
        target,
        set_aside: Vec::new(),
    };
    for batch in batches {
        let round = Round {
            tools: &tools[batch.clone()],
            boxes: boxes.get(batch.clone()).unwrap_or_default(),
            at: Some(batch.start),
        };
        step(world, &mut bodies, &round, op, &mut progress)?;
    }
    // Bodies set aside join when what they touched has grown, one at a time; a full turn without a union ends it.
    let mut stalled = 0;
    while !progress.set_aside.is_empty() && stalled <= bodies.len() + progress.set_aside.len() {
        let count = bodies.len() + progress.set_aside.len();
        let tool = progress.set_aside.remove(0);
        let round = Round {
            tools: &[tool],
            boxes: &[],
            at: tools.iter().position(|&t| t == tool),
        };
        step(world, &mut bodies, &round, op, &mut progress)?;
        stalled = if bodies.len() + progress.set_aside.len() < count {
            0
        } else {
            stalled + 1
        };
    }
    bodies.append(&mut progress.set_aside);
    let errors = world.check_topology(CheckScope::Operation);
    // A shell left open: the pieces on both sides of a cut were decided differently from what they share, a seam the
    // classification of the regions read the other way than its neighbours. The cuts did not decide the piece.
    if let Some(CheckError::OpenShell { faces, .. }) = errors.iter().find(|e| matches!(e, CheckError::OpenShell { .. }))
        && let Some(&face) = faces.first()
    {
        return Err(BooleanError::Unresolved(face));
    }
    if !errors.is_empty() {
        Bug::raise(
            BugKind::Check,
            Module::Operations,
            bodies.iter().map(|&b| world.body(b).name().clone()).collect(),
            format!("the result of a boolean violates the topology: {errors:?}"),
        );
    }
    let edges: Vec<EdgeId> = edges
        .into_iter()
        .filter(|&e| world.edges().try_get(e).is_some())
        .collect();
    seal_tolerances(world, &edges)?;
    Ok(BooleanResult {
        bodies,
        overlaps,
        edges,
    })
}

/// The tools of one step of a boolean.
struct Round<'a> {
    /// The tools.
    tools: &'a [BodyId],
    /// The box per tool, apart from each other; may be empty for a single tool.
    boxes: &'a [Box3],
    /// The index of the first of them among the tools of the boolean; empty for a body that is none of them.
    at: Option<usize>,
}

/// What the steps of a boolean collect.
struct Progress<'a> {
    /// Per tool of the boolean whether it shares volume with what it was processed against.
    overlaps: &'a mut [bool],
    /// The edges of the result.
    edges: &'a mut BTreeSet<EdgeId>,
    /// The bodies of the target set aside, see [`step`].
    target: BodyId,
    /// Bodies a union set aside for later, none of them the target.
    set_aside: Vec<BodyId>,
}

/// One step of a boolean: `bodies`, the target so far, with the tools of `round`; `bodies` becomes what remains.
///
/// A union can leave several bodies that only touch, and those then share a point where the next tool meets them: two
/// vertices of the target side in one group, of different bodies, are no detail below the minimum size. Decision: such
/// a body is set aside until the others have been united, and is then united like a tool, so that the target side has
/// one vertex at every point, the premise of the groups. Rejected: an owner per body in the groups, which leaves a
/// group with several vertices per side in every phase after them; and uniting all bodies in turn from the start,
/// which runs every union of touching tools twice. For a subtraction the error stands: a body set aside would still
/// have to meet the tool, which is used up by then.
///
/// # Errors
/// Those of the phases.
///
/// # Cost
/// The phases, and per body set aside another building of the table.
fn step(
    world: &mut World,
    bodies: &mut Vec<BodyId>,
    round: &Round<'_>,
    op: BoolOp,
    progress: &mut Progress<'_>,
) -> Result<(), BooleanError> {
    let tool = round.tools[0];
    if world.body(tool).kind() == BodyKind::Sheet && rim_inside(world, bodies, tool) {
        return Err(BooleanError::NotDividing(tool));
    }
    let (operands, table) = loop {
        let operands = Operands::new(world, bodies, round.tools);
        match Table::build(world, &operands.participants) {
            Ok(table) => break (operands, table),
            Err(ArrangementError::BelowMinimumSize(a, b)) if op == BoolOp::Unite => {
                let (of_a, of_b) = (assemble::body_of_vertex(world, a), assemble::body_of_vertex(world, b));
                // The target keeps its body and its name, so the other of the two goes.
                let other = if of_b == Some(progress.target) { of_a } else { of_b };
                match other.filter(|&body| of_a != of_b && body != progress.target && bodies.contains(&body)) {
                    Some(body) => {
                        bodies.retain(|&x| x != body);
                        progress.set_aside.push(body);
                    }
                    None => return Err(BooleanError::BelowMinimumSize(a, b)),
                }
            }
            Err(e) => return Err(e.into()),
        }
    };
    let stamping = Stamping::plan(world, &operands.participants, &table)?;
    // A chain of cut edges that ends in a face of the target, against a sheet tool: the rim of the sheet crosses the
    // target, so the sheet does not divide it. Against a solid the chains close, and a loose end is a bug of the
    // imprinting.
    if operands.sheets[TOOL.0]
        && stamping
            .imprints_of(TARGET)
            .iter()
            .any(|(&face, edges)| loose_end(world, face, edges))
    {
        return Err(BooleanError::NotDividing(operands.tools()[0]));
    }
    let stamped = stamping.imprint(world)?;
    let classes = regions::classify(world, &operands, &table, &stamped)?;
    let shared = tool_overlaps(world, &operands, &stamped, &classes, round.boxes);
    if let Some(at) = round.at {
        for (slot, overlap) in progress.overlaps[at..].iter_mut().zip(shared) {
            *slot |= overlap;
        }
    }
    let assembled = assemble::assemble(world, &operands, &table, &stamped, &classes, op)?;
    *bodies = assembled.bodies;
    progress.edges.extend(assembled.edges);
    progress.edges.extend(stamped.touched(world));
    Ok(())
}

/// Grows the tolerances of the edges `edges` the boolean touched and of their vertices to what the finished topology
/// deviates. The groups of points and the sections know the places they joined; the ends of the curves on their faces
/// are known only once the pieces stand, with a period chosen, and may lie farther: three cylinders that meet in one
/// point, or rounding beyond the measured deviation of a section.
///
/// Only edges with a local tolerance are measured along: it was set to a measured value and has no margin against a
/// rounding, while an edge at the floor of the tolerances has it. The vertices of curves that are not analytic are
/// measured at the ends of the curves there.
///
/// Decision: measuring here, the same measure as the full check, so a result the check would refuse by a rounding or by
/// the end of a curve carries its real tolerance. Rejected: a margin on each tolerance of a group or a section, which
/// widens every tolerance and still does not bound the ends of the curves; measuring every edge, which costs a
/// boolean a third more evaluations of surfaces.
///
/// # Errors
/// [`BooleanError::ToleranceExceeded`] where a deviation lies above [`MAX_LOCAL_TOL`].
///
/// # Cost
/// A few evaluations per lane of an edge with a local tolerance, and one per lane at each vertex of another curve.
fn seal_tolerances(world: &mut World, edges: &[EdgeId]) -> Result<(), BooleanError> {
    let mut vertices = BTreeSet::new();
    for &e in edges {
        let edge = world.edge(e);
        // The ends of an analytic curve are the vertices it was split at; those of another curve are found by
        // iterating.
        if !matches!(edge.curve(), Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_)) {
            vertices.extend(edge.vertices().map(|v| v.id()));
        }
        if compare_exact(
            edge.tolerance(),
            LINEAR_RESOLUTION,
            "a stored tolerance against the floor of the tolerances, which is a stored value too",
        ) != Ordering::Greater
        {
            continue;
        }
        let deviation = edge.deviation();
        let position = edge.curve().eval(edge.t0());
        if exceeds_local_tolerance(deviation) {
            return Err(BooleanError::ToleranceExceeded(position, deviation));
        }
        let off = compare_exact(
            deviation,
            edge.tolerance(),
            "a deviation against the stored tolerance, which the full check compares the same way",
        ) == Ordering::Greater;
        if off {
            world.edge_mut(e).set_tol(deviation);
        }
    }
    for v in vertices {
        let vertex = world.vertex(v);
        let deviation = vertex.deviation();
        if exceeds_local_tolerance(deviation) {
            return Err(BooleanError::ToleranceExceeded(vertex.point(), deviation));
        }
        world.vertex_mut(v).raise_tol(deviation);
    }
    Ok(())
}

/// How far apart, at least, the boxes of the tools of a batch lie: each box is grown by it. The largest local
/// tolerance on each side, so that no group of points (phase 4), whose tolerance grows up to [`MAX_LOCAL_TOL`], can
/// reach two tools, and no object of one tool comes within its tolerance of another.
const BATCH_GAP: f64 = MAX_LOCAL_TOL;

/// The tools in batches processed together, as consecutive ranges of the tools, from the boxes of the tools (each
/// grown by [`BATCH_GAP`]): a batch ends before the first tool whose box meets the box of a tool in it.
///
/// Addition to the documentation, which processes the tools one by one and leaves a common table for all tools to a
/// measurement: every step of the boolean passes over all objects of the target (its boxes, the index of its faces, the
/// regrouping of its shells), so a pattern of n holes cost O(n²); 2,000 holes in a plate took 14 s. Tools whose boxes
/// lie apart do not meet each other, so the groups of phase 4 never span two of them, and for `Unite` and `Subtract`
/// taking them together gives what taking them one after the other gives: each changes the target only within its box,
/// where no other tool of the batch reaches. Not for `Intersect` (the intersection with two disjoint tools in turn is
/// empty, with both at once their union) and not for sheets, whose sides the steps decide one by one; the caller passes
/// those tools singly.
///
/// # Cost
/// O(n log n) for the box tree of n tools and a query per tool.
fn batches(boxes: &[Box3]) -> Vec<Range<usize>> {
    let tree = BoxTree::new(boxes.to_vec());
    let mut batches = Vec::new();
    let mut start = 0;
    for (i, b) in boxes.iter().enumerate() {
        if tree.query(b).into_iter().any(|j| start <= j && j < i) {
            batches.push(start..i);
            start = i;
        }
    }
    if !boxes.is_empty() {
        batches.push(start..boxes.len());
    }
    batches
}

/// Per tool of the operands whether it shares volume with the target ([`regions::Class::shares_volume`]): a piece of
/// the tool inside the target or lying on it with the same orientation, or such a piece of the target in the tool. A
/// piece of the target belongs to the tool whose box (of `boxes`, one per tool, apart from each other) contains a
/// point of its boundary, because it lies in the material of the tool or on its boundary; with a single tool `boxes`
/// may be empty.
///
/// # Cost
/// O(faces of the operands · log); per piece of the target that shares volume one point and a pass over the boxes.
fn tool_overlaps(world: &World, ops: &Operands, stamped: &Stamped, classes: &Classes, boxes: &[Box3]) -> Vec<bool> {
    let tools = ops.tools().len();
    let mut overlaps = vec![false; tools];
    for (&face, &(side, class)) in &classes.of_face {
        if !class.shares_volume() {
            continue;
        }
        let tool = if tools == 1 {
            0
        } else if side == 1 {
            ops.origin[&stamped.root[&face]] - ops.targets
        } else {
            let f = world.face(face);
            let point = match f.lanes().next() {
                Some(lane) => lane.edge().middle(),
                None => f.point(f.inner_point()),
            };
            boxes.iter().position(|b| b.contains(point)).unwrap_or_else(|| {
                inconsistent(
                    vec![f.name().clone()],
                    "a piece of the target shares volume with no tool of its batch".to_string(),
                )
            })
        };
        overlaps[tool] = true;
    }
    overlaps
}

/// True if a chain of the cut edges `edges` planned for `face` ends in its interior: at a vertex with one of them
/// that lies on no loop of the face.
///
/// # Cost
/// O(lanes of the face + edges · log), allocating the vertices of the loops and a count per vertex.
fn loose_end(world: &World, face: FaceId, edges: &[ImprintEdge]) -> bool {
    let on_loop: BTreeSet<VertexId> = world
        .face(face)
        .lanes()
        .flat_map(|l| l.edge().vertices().map(|v| v.id()).collect::<Vec<_>>())
        .collect();
    let mut count: BTreeMap<VertexId, usize> = BTreeMap::new();
    for e in edges {
        let edge = world.edge(e.edge);
        for v in [edge.start(), edge.end()].into_iter().flatten() {
            *count.entry(v.id()).or_default() += 1;
        }
    }
    count.iter().any(|(v, &n)| n == 1 && !on_loop.contains(v))
}

/// True if an edge of the rim of the sheet `tool` (an edge with one lane) lies inside one of the solids `target`, at
/// its middle: the sheet then ends within the target and cannot divide it. Where the rim crosses the boundary of the
/// target instead, imprinting finds the chain that ends in a face.
fn rim_inside(world: &World, target: &[BodyId], tool: BodyId) -> bool {
    let indices: Vec<(BodyId, FaceIndex)> = target.iter().map(|&b| (b, FaceIndex::new(world.body(b)))).collect();
    world.body(tool).edges().filter(|e| e.lanes().count() == 1).any(|e| {
        let p = e.middle();
        indices
            .iter()
            .any(|(b, index)| world.body(*b).classify(p, Some(index)) == Containment3::Inside)
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cube(x: f64) -> Box3 {
        Box3::from_points([Vec3::new(x, 0.0, 0.0), Vec3::new(x + 1.0, 1.0, 1.0)])
    }

    #[test]
    fn a_batch_ends_before_the_first_tool_that_meets_one_of_it() {
        // 0, 1 and 2 apart; 3 meets 1; 4 meets none of 3; 5 meets 4.
        let boxes = [cube(0.0), cube(2.0), cube(4.0), cube(2.5), cube(6.0), cube(6.5)];
        assert_eq!(batches(&boxes), [0..3, 3..5, 5..6]);
        assert_eq!(batches(&boxes[..1]), vec![Range { start: 0, end: 1 }]);
        assert!(batches(&[]).is_empty());
    }
}
