//! The boolean: union, difference and intersection of solids in one world. The frame is the classic one:
//! intersect, imprint, classify, assemble. Because both operands lie in the same world nothing is copied; faces of the tool move into the result.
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
//! a solid target ([`loose_end`]). The selection (phases 6 and 7 but the joining) is the boolean's.
//!
//! All results of phases 1 to 4 lie in one table. The phases run one after the other, in the fixed order of the pairs;
//! the result is the same as that of the phases run in parallel per pair.
//!
//! **Classification without assembling.** Phases 1 to 6 alone are an entry point of their own
//! ([`crate::OperationsWorld::shared_region`], module `shared`): the region two solids share and where they only
//! touch, read from the classification instead of assembled into a body. Interference detection decides by it
//! ([`crate::interference`]), so that a pair whose intersection would not be a manifold body is still decided.
//!
//! **Sheets.** A sheet has no inside; in its place stands the side behind it, from which its normals point away,
//! locally at the seams and, for a region without one, at the nearest point of the sheet. With that the phases and
//! the table of the selection stay as they are:
//!
//! | target | tool | `Subtract` | `Intersect` |
//! |---|---|---|---|
//! | solid | sheet | the part in front of the sheet, closed by the pieces of the sheet in it | the part behind, alike |
//! | sheet | solid | the pieces of the sheet outside the solid: with a hole or trimmed | the pieces inside |
//! | sheet | sheet | the pieces of the target in front of the tool: trimmed | the pieces behind it |
//!
//! A sheet target keeps no face of its tool, solid or sheet: it has no volume a face of the tool could close. A piece
//! of it that lies on a sheet tool counts as behind the tool where both face the same way and as in front of it where
//! they face each other, as the table of the selection has it for every operand.
//!
//! A sheet tool has to divide the target: where its rim lies in the target, the target has no side there
//! ([`BooleanError::NotDividing`]). In a solid that is a rim inside the material or a chain of cut edges that ends in
//! a face, and also a sheet that lies on faces of the solid up to an edge beyond which the solid goes on to the other
//! side of it, e.g. a copy of the floor of a pocket: no piece of it runs into the material there, so nothing closes
//! the part on either side. A sheet has no material: a chain of cut edges that ends inside one of its faces separates nothing there. It
//! is imprinted as a slit, the classification reads no side at it, and assembling removes it; only a region of the
//! sheet that holds such a slit and no seam that decides it has no side. A union with a sheet is no boolean of the
//! kernel ([`BooleanError::SheetOperands`]): the union of a solid and a sheet is no solid, and joining sheets is
//! stitching. This kernel keeps solids and sheets apart.

mod assemble;
mod regions;
pub(crate) mod shared;

pub(crate) use assemble::carries;
use regions::Classes;

use std::collections::{BTreeMap, BTreeSet};
use std::ops::Range;

use pm_errors::{Bug, BugKind};
use pm_face_algorithms::prelude::*;
use pm_face_algorithms::{Containment3, FaceIndex};
use pm_geometric_algorithms::IntersectionError;
use pm_naming::Name;
use pm_numerics::{Box3, BoxTree, MAX_LOCAL_TOL, Vec3};
use pm_oriented_geometry::faces_space_box;
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, CheckError, CheckScope, Closedness, EdgeId, FaceId, VertexId, World};
use pm_trace::{Module, Span, Trace};

use crate::arrangement::join::seal_tolerances;
use crate::arrangement::stamp::{Stamped, Stamping};
use crate::arrangement::table::{Neighbours, Table};
use crate::arrangement::{
    ArrangementError, CandidatePair, Imprint, NearFaces, ParticipantId, ParticipantSpec, Participants, inconsistent,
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
    /// The boolean does not merge (see the module), so it tells the feature where to look.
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
    /// A sheet in a union, which the boolean does not join.
    SheetOperands(BodyId),
    /// The sheet tool does not divide the target: its rim lies in the target, so the target has no side there (for a
    /// sheet target: a region of it that only chains of cut edges ending inside its faces reach), or it lies on faces
    /// of a solid target that go on to its other side beyond its rim, where no piece of it closes the solid.
    NotDividing(BodyId),
    /// A ring edge of an operand that the other operand cuts has a curve that does not repeat over its range
    /// ([`pm_topology::EdgeRef::repeats_over_range`]): a seam at the start of its range, across which its pieces
    /// cannot run. A topology without seams needs a ring edge on a curve that runs on; the creator of the edge broke
    /// that.
    SeamedRing(EdgeId),
    /// The cuts do not decide the piece of this face: they bound a piece of it without area, a region of it lies
    /// inside the other operand at one seam and outside at another (also at the two sides of a cut that ends inside
    /// the face, which is a contact only if both sides say the same) or runs within the tolerance of its boundary all
    /// over, or the result leaves the shell open there, encloses nothing there or touches itself in a point of the face.
    /// What the intersections give for operands that touch within their tolerances
    /// need not be consistent.
    Unresolved(FaceId),
}

impl BooleanError {
    /// What the error names in `world`, the world the boolean ran in: the names of its objects, in the order the
    /// variant gives them, those without a name left out (objects new in the boolean, such as its cut edges, have
    /// none), and the place it names, if any (where a group of points needs a tolerance too large, or near which an
    /// intersection failed).
    ///
    /// # Parameters
    /// - `world`: the world the boolean ran in, as it failed.
    ///
    /// # Returns
    /// The names, and the place in the coordinates of `world`.
    ///
    /// # Cost
    /// A lookup per object.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_operations::BooleanError;
    /// use pm_topology::World;
    ///
    /// // A tolerance too large names no object, only its place.
    /// let error = BooleanError::ToleranceExceeded(Vec3::new(1.0, 2.0, 3.0), 0.01);
    /// assert_eq!(error.objects(&World::new()), (vec![], Some(Vec3::new(1.0, 2.0, 3.0))));
    /// ```
    pub fn objects(&self, world: &World) -> (Vec<Name>, Option<Vec3>) {
        let (objects, position): (Vec<Option<Name>>, Option<Vec3>) = match self {
            BooleanError::OpenOperand(b) | BooleanError::SheetOperands(b) | BooleanError::NotDividing(b) => {
                (vec![world.body_name(*b)], None)
            }
            BooleanError::ToleranceExceeded(p, _) => (Vec::new(), Some(*p)),
            BooleanError::BelowMinimumSize(a, b) => (vec![world.vertex_name(*a), world.vertex_name(*b)], None),
            BooleanError::NotManifold(edges) => (edges.iter().map(|&e| world.edge_name(e)).collect(), None),
            BooleanError::SeamedRing(e) => (vec![world.edge_name(*e)], None),
            BooleanError::Unresolved(f) => (vec![world.face_name(*f)], None),
            BooleanError::Touching(a, b) => (vec![world.face_name(*a), world.face_name(*b)], None),
            BooleanError::IntersectionFailed(pair, why) => (pair.names(world), Some(why.near())),
        };
        (objects.into_iter().flatten().collect(), position)
    }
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
/// order. A sheet result needs only the Edges of the tool. A solid result imprints both participants.
/// Established by [`Operands::new`].
#[derive(Clone, Debug)]
pub(crate) struct Operands {
    pub(crate) bodies: Vec<BodyId>,
    /// The number of bodies of the target at the front of `bodies`.
    pub(crate) targets: usize,
    /// Per side (0 the target, 1 the tools) whether its bodies are sheets.
    pub(crate) sheets: [bool; 2],
    /// Whether the result consists only of trimmed pieces of the target sheet.
    sheet_result: bool,
    pub(crate) participants: Participants,
    pub(crate) origin: BTreeMap<FaceId, usize>,
}

impl Operands {
    /// The operands `target` (one or more bodies) and `tools`.
    ///
    /// # Preconditions
    /// `tools` is not empty; several tools are solids.
    fn new(world: &World, target: &[BodyId], tools: &[BodyId], enclose: bool) -> Operands {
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
        let sheet_result = sheets[0] && !enclose;
        let [of_target, of_tools] = faces;
        let specs = vec![
            // Valid bodies, whose faces meet only along their edges.
            ParticipantSpec {
                faces: of_target,
                imprint: Imprint::Faces,
                embedded: true,
            },
            ParticipantSpec {
                faces: of_tools,
                imprint: if sheet_result {
                    Imprint::EdgesOnly
                } else {
                    Imprint::Faces
                },
                embedded: true,
            },
        ];
        Operands {
            sheets,
            sheet_result,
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

/// Fails for the first solid of `bodies` whose faces do not close: a solid without an inside cannot take part in a
/// boolean. Sheets are passed over; they have no inside to close.
///
/// # Parameters
/// - `faces`: the faces of each body, in the order of `bodies`.
///
/// # Errors
/// [`BooleanError::OpenOperand`] with that solid.
///
/// # Cost
/// O(f + e) for the faces and edges of the solids.
fn solids_closed(world: &World, bodies: &[BodyId], faces: &[Vec<FaceId>]) -> Result<(), BooleanError> {
    for (&body, faces) in bodies.iter().zip(faces) {
        let solid = world.body(body).kind() == BodyKind::Solid;
        if solid && Closedness::of_faces(faces.iter().map(|&f| world.face(f))) == Closedness::Open {
            return Err(BooleanError::OpenOperand(body));
        }
    }
    Ok(())
}

/// See [`crate::OperationsWorld::boolean`].
pub(crate) fn boolean(
    world: &mut World,
    target: BodyId,
    tools: &[BodyId],
    op: BoolOp,
) -> Result<BooleanResult, BooleanError> {
    Trace::span(Span::Boolean, Module::Operations, || {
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
        let given: Vec<BodyId> = [target].iter().chain(tools).copied().collect();
        let operand_faces = world.faces_of_bodies(&given);
        let faces_of = |i: usize| operand_faces[i].iter().map(|&f| world.face(f));
        solids_closed(world, &given, &operand_faces)?;
        for &tool in tools {
            if (sheet(tool) || sheet(target)) && op == BoolOp::Unite {
                return Err(BooleanError::SheetOperands(if sheet(tool) { tool } else { target }));
            }
        }
        let batched = op != BoolOp::Intersect && !sheet(target) && !tools.iter().any(|&t| sheet(t));
        let boxes: Vec<Box3> = if batched {
            (0..tools.len())
                .map(|i| faces_space_box(faces_of(i + 1)).expanded(BATCH_GAP))
                .collect()
        } else {
            Vec::new()
        };
        let mut overlaps = vec![false; tools.len()];
        let mut edges = BTreeSet::new();
        let bodies = steps(world, target, tools, &boxes, op, &mut overlaps, &mut edges)?;
        let errors = Trace::span(Span::BooleanCheck, Module::Operations, || {
            world.check_topology(CheckScope::Operation)
        });
        // A shell left open: the pieces on both sides of a cut were decided differently from what they share, a seam
        // the classification of the regions read the other way than its neighbours. The cuts did not decide the piece.
        if let Some(CheckError::OpenShell { faces, .. }) =
            errors.iter().find(|e| matches!(e, CheckError::OpenShell { .. }))
            && let Some(&face) = faces.first()
        {
            return Err(BooleanError::Unresolved(face));
        }
        // A shell pinched at a vertex: two parts of the result touch there in a point, e.g. the wall of a bore that
        // touches a side of the block, and the material has no thickness between them.
        if let Some(face) = errors.iter().find_map(|e| match e {
            CheckError::EulerPoincare { shell, .. } => world
                .shell(*shell)
                .faces()
                .find(|f| f.lanes().flat_map(|l| l.edge().vertices()).any(|v| v.fans() > 1))
                .map(|f| f.id()),
            _ => None,
        }) {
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
        seal_tolerances(world, &edges).map_err(ArrangementError::from)?;
        Ok(BooleanResult {
            bodies,
            overlaps,
            edges,
        })
    })
}

/// The steps of a boolean of `target` with `tools` ([`step`]): the tools in batches ([`batches`]) where `boxes` (one
/// per tool, grown by [`BATCH_GAP`]) is given, one by one where it is empty; then the bodies a union set aside.
/// Returns the bodies that remain; `overlaps` (one per tool) and `edges` collect what the steps report.
///
/// A body set aside is united again, like a tool, once the bodies have grown since it was set aside: by a tool that
/// joined them or stayed beside them; without that it would only touch them again. The bodies still set aside after
/// that only touch the bodies, but may share faces or volume with each other: they are united among themselves by the
/// steps of a union of their own, and what it leaves joins the bodies. So a union leaves the same bodies whatever the
/// order in which its tools touch the target.
///
/// # Errors
/// Those of the steps.
///
/// # Cost
/// The steps; for two or more bodies left set aside, the steps of a union of these.
fn steps(
    world: &mut World,
    target: BodyId,
    tools: &[BodyId],
    boxes: &[Box3],
    op: BoolOp,
    overlaps: &mut [bool],
    edges: &mut BTreeSet<EdgeId>,
) -> Result<Vec<BodyId>, BooleanError> {
    let batches: Vec<Range<usize>> = if boxes.is_empty() {
        (0..tools.len()).map(|i| i..i + 1).collect()
    } else {
        batches(boxes)
    };
    let mut bodies = vec![target];
    let mut progress = Progress {
        overlaps,
        edges,
        target,
        set_aside: Vec::new(),
        grown: 0,
    };
    for batch in batches {
        let round = Round {
            tools: &tools[batch.clone()],
            boxes: boxes.get(batch.clone()).unwrap_or_default(),
            at: Some(batch.start),
        };
        step(world, &mut bodies, &round, op, &mut progress)?;
    }
    while let Some(at) = progress.set_aside.iter().position(|&(_, since)| since < progress.grown) {
        let (tool, _) = progress.set_aside.remove(at);
        let round = Round {
            tools: &[tool],
            boxes: &[],
            at: tools.iter().position(|&t| t == tool),
        };
        step(world, &mut bodies, &round, op, &mut progress)?;
    }
    let aside: Vec<BodyId> = progress.set_aside.drain(..).map(|(body, _)| body).collect();
    match aside.split_first() {
        Some((&first, rest)) if !rest.is_empty() => {
            let mut shared = vec![false; rest.len()];
            bodies.extend(steps(world, first, rest, &[], op, &mut shared, progress.edges)?);
            for (body, overlap) in rest.iter().zip(shared) {
                if let Some(at) = tools.iter().position(|t| t == body) {
                    progress.overlaps[at] |= overlap;
                }
            }
        }
        _ => bodies.extend(aside),
    }
    Ok(bodies)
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
    /// The target of the boolean, which keeps its body and its name: never set aside, see [`step`].
    target: BodyId,
    /// Bodies a union set aside for later, none of them the target, each with [`Progress::grown`] at that time.
    set_aside: Vec<(BodyId, usize)>,
    /// The number of steps so far that left a tool of theirs with the bodies, united with one of them or beside them:
    /// how often the bodies have grown.
    grown: usize,
}

/// One step of a boolean: `bodies`, the target so far, with the tools of `round`; `bodies` becomes what remains.
///
/// The bodies of the target side form one participant that is embedded: its faces meet only along edges they share.
/// A union can leave several bodies that only touch ([`assemble::Assembled::touching`]): along an edge each of them
/// has, in a vertex each has, or where two faces touch without an edge. Together on the target side they would not be
/// embedded: the next tool that meets them there would find two edges along one curve, or two vertices in one point.
/// So of two bodies a union leaves touching, the one that is not the target (of two others the later one) is set
/// aside, and is united like a tool once the bodies have grown ([`Progress::grown`]). For a subtraction nothing is
/// set aside: a body set aside would still have to meet the tool, which is used up by then.
///
/// # Errors
/// Those of the phases.
///
/// # Cost
/// The phases.
fn step(
    world: &mut World,
    bodies: &mut Vec<BodyId>,
    round: &Round<'_>,
    op: BoolOp,
    progress: &mut Progress<'_>,
) -> Result<(), BooleanError> {
    let tool = round.tools[0];
    // A sheet target has no material a rim could lie in: there the chain that ends in a face tells (below).
    let solid_target = !bodies.iter().any(|&b| world.body(b).kind() == BodyKind::Sheet);
    if world.body(tool).kind() == BodyKind::Sheet && solid_target && rim_inside(world, bodies, tool) {
        return Err(BooleanError::NotDividing(tool));
    }
    let Classified {
        operands,
        table,
        stamped,
        classes,
    } = classified(world, bodies, round.tools, false, None)?;
    let shared = tool_overlaps(world, &operands, &stamped, &classes, round.boxes);
    if let Some(at) = round.at {
        for (slot, overlap) in progress.overlaps[at..].iter_mut().zip(shared) {
            *slot |= overlap;
        }
    }
    let assembled = assemble::assemble(world, &operands, &table, &stamped, &classes, op)?;
    *bodies = assembled.bodies;
    let mut aside: Vec<BodyId> = Vec::new();
    if op == BoolOp::Unite {
        for [a, b] in assembled.touching {
            let place = |body: BodyId| bodies.iter().position(|&x| x == body);
            let (Some(at_a), Some(at_b)) = (place(a), place(b)) else {
                continue;
            };
            // The target keeps its body and its name; of two other bodies the later one goes.
            let goes = if a == progress.target {
                b
            } else if b == progress.target || at_a > at_b {
                a
            } else {
                b
            };
            bodies.retain(|&x| x != goes);
            aside.push(goes);
        }
    }
    if round.tools.iter().any(|tool| !aside.contains(tool)) {
        progress.grown += 1;
    }
    progress
        .set_aside
        .extend(aside.into_iter().map(|body| (body, progress.grown)));
    progress.edges.extend(assembled.edges);
    progress.edges.extend(stamped.touched(world));
    Ok(())
}

/// What phases 1 to 6 of a step leave: the operands, the table of their arrangement, both imprinted, and every piece
/// of their faces classified against the other operand. What the boolean assembles from (phase 7), and what the
/// region two solids share is read from ([`shared::shared_region`]).
pub(crate) struct Classified {
    pub(crate) operands: Operands,
    pub(crate) table: Table,
    pub(crate) stamped: Stamped,
    pub(crate) classes: Classes,
}

/// Phases 1 to 6 of a step of the bodies `bodies` of the target with the tools `tools`: the table of their
/// arrangement, both imprinted into `world`, and every region of their faces inside, outside or on the other
/// operand. Between the halves of the imprinting a sheet tool whose cut edges end inside a face of the target is
/// refused: its rim crosses the target, solid or sheet, so it does not divide it; against a solid tool the chains
/// close, and a loose end is a bug of the imprinting. Where the caller knows the pairs of faces that may meet, `near`,
/// nothing is asked of the others ([`Participants::meeting_only_in`]).
///
/// # Preconditions
/// As for [`Operands::new`]; every face of the target and every face of the tools that come within their tolerances of
/// each other are a pair of `near`.
///
/// # Errors
/// Those of the phases; [`BooleanError::NotDividing`] for a sheet tool whose rim crosses the target.
///
/// # Cost
/// The phases 1 to 6 (see the module).
fn classified(
    world: &mut World,
    bodies: &[BodyId],
    tools: &[BodyId],
    enclose: bool,
    near: Option<NearFaces>,
) -> Result<Classified, BooleanError> {
    let mut operands = Operands::new(world, bodies, tools, enclose);
    operands.participants = operands.participants.meeting_only_in(near);
    let table = Table::build(world, &operands.participants, Neighbours::Intersected)?;
    let stamping = Stamping::plan(world, &operands.participants, &table)?;
    // A slit in a sheet result carries no side. A solid needs a closed cut on both participants.
    let open = |side| {
        stamping
            .imprints_of(side)
            .iter()
            .any(|(&face, edges)| loose_end(world, face, edges))
    };
    if !operands.sheet_result && operands.sheets[TOOL.0] && (open(TARGET) || (enclose && open(TOOL))) {
        return Err(BooleanError::NotDividing(operands.tools()[0]));
    }
    let stamped = stamping.imprint(world)?;
    let classes = regions::classify(world, &operands, &table, &stamped)?;
    Ok(Classified {
        operands,
        table,
        stamped,
        classes,
    })
}

/// How far apart, at least, the boxes of the tools of a batch lie: each box is grown by it. The largest local
/// tolerance on each side, so that no group of points (phase 4), whose tolerance grows up to [`MAX_LOCAL_TOL`], can
/// reach two tools, and no object of one tool comes within its tolerance of another.
const BATCH_GAP: f64 = MAX_LOCAL_TOL;

/// Close two overlapping oriented sheets along their mutual cuts. Both sheets are imprinted and each
/// keeps the regions behind the other. The cuts must close and consume both free boundaries.
///
/// # Preconditions
/// The sheets have their material behind them and are in a working copy, discarded on failure.
///
/// # Cost
/// One intersection and classification of both sheets as in a solid boolean.
pub(crate) fn enclose(world: &mut World, a: BodyId, b: BodyId) -> Option<BodyId> {
    let Classified {
        operands,
        table,
        stamped,
        classes,
    } = classified(world, &[a], &[b], true, None).ok()?;
    world.body_mut(a).set_kind(BodyKind::Solid);
    let mut result = assemble::assemble(world, &operands, &table, &stamped, &classes, BoolOp::Intersect).ok()?;
    let [body] = result.bodies[..] else { return None };
    if !world.check_topology(CheckScope::Operation).is_empty() {
        return None;
    }
    result.edges.extend(stamped.touched(world));
    result.edges.retain(|&e| world.edges().try_get(e).is_some());
    seal_tolerances(world, &result.edges).ok()?;
    Some(body)
}

/// The tools in batches processed together, as consecutive ranges of the tools, from the boxes of the tools (each
/// grown by [`BATCH_GAP`]): a batch ends before the first tool whose box meets the box of a tool in it.
///
/// Every step of the boolean passes over all objects of the target (its boxes, the index of its faces, the regrouping
/// of its shells), so one step per tool would cost O(n²) for a pattern of n holes. Tools whose
/// boxes lie apart do not meet each other, so the groups of phase 4 never span two of them, and for `Unite` and
/// `Subtract` taking them together gives what taking them one after the other gives: each changes the target only
/// within its box, where no other tool of the batch reaches. Not for `Intersect` (the intersection with two disjoint
/// tools in turn is empty, with both at once their union) and not for sheets, whose sides the steps decide one by
/// one; the caller passes those tools singly.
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
