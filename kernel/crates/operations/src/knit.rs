//! Knitting ([`crate::OperationsWorld::knit`]): sheets joined along the boundary edges they share into one sheet,
//! which becomes a solid where it is closed and a solid is asked for.
//!
//! **The rule.** Knit joins what lies on each other. No face is lost and none is created: two boundary edges on one
//! curve become one edge with two faces. The result is one body: every sheet hangs together with the others.
//!
//! | Step | What |
//! |---|---|
//! | 1 Meeting | where the sheets meet: the table of the arrangement, one participant per sheet |
//! | 2 Crossing | nothing may meet in the interior of a face ([`crossings`]) |
//! | 3 Together | every sheet shares an edge with the others, directly or through others ([`together`]) |
//! | 4 Splitting | edges split at the vertices of the others, and the pairs of counterparts (stamping) |
//! | 5 Turning | no curve carries more than two edges ([`crowded`]); sheets turned so that the lanes of every pair run against each other ([`to_reverse`]) |
//! | 6 Joining | the pairs joined; a pair that would get more than two lanes fails |
//! | 7 One body | all faces in the body of the first sheet, the others removed |
//! | 8 Smooth edges | a joined edge along which its faces join tangentially is stored as smooth |
//! | 9 A solid | where asked: no boundary edge is left, and the normals point outward |
//!
//! Steps 1, 4 and 6 are the arrangement (module `arrangement`), which the boolean runs with its selection of pieces
//! between stamping and joining. Knitting selects nothing: every face stays.
//!
//! **What is asked at step 2.** Two boundary edges that are the same edge (a copy: the same curve over the same range,
//! the ends coinciding) are joined by identity, nothing intersected along them. Two faces that joins of boundary edges
//! make neighbours are not intersected with each other: the faces of the two edges, where they leave the join on
//! different sides, and the faces that joins link around a place where they end, e.g. those across a corner where four
//! sheets meet. Near the join, or the corner, they lie within the tolerance of each other over a band as wide as they
//! are close to tangent there, where an intersection decides nothing. They are asked by their boundaries, each edge and
//! vertex of one against the other face; a curve along which they cross elsewhere leaves through an edge of one of them.
//! **Limit:** a ring along which two neighbours cross inside both is not seen. Every other pair of faces is
//! intersected, also faces that leave a join on the same side, folded back onto each other.
//!
//! **A tolerance of its own** (the gap control, module `knit_gap`): before step 1 the boundary edges no longer than it
//! collapse and every other boundary edge and vertex on one takes at least half of it, so that what lies within it
//! meets; after step 7 every object so raised carries what it had or what its geometry needs.
//!
//! Without a tolerance of its own the world is unchanged where steps 1 to 3 fail; from step 4 on, and with a tolerance
//! of its own from the start, it is changed, and a failure leaves it to whoever asked to give it up.

use std::collections::{BTreeMap, BTreeSet};

use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::IntersectionError;
use pm_numerics::{DisjointSets, Vec3};
use pm_topology::{BodyId, BodyKind, Direction, EdgeId, FaceId, ShellId, VertexId, World};

use crate::arrangement::join::{Joined, join, seal_tolerances, separate_fans};
use crate::arrangement::stamp::{Stamped, Stamping};
use crate::arrangement::table::{Carrier, Neighbours, SectionPartner, Table};
use crate::arrangement::{ArrangementError, CandidatePair, Imprint, ParticipantSpec, Participants};
use crate::blend::flag_smooth_among;
use crate::knit_gap::{loosened, tightened};

/// Why sheets cannot be knit. All are failures, not bugs: they depend on the model.
#[derive(Clone, Debug, PartialEq)]
pub enum KnitError {
    /// This sheet shares no boundary edge with the others, neither directly nor through others.
    Apart(BodyId),
    /// These two faces of different sheets meet in the interior of one of them: they cross, touch or lie on each
    /// other, or a boundary of one ends inside the other. That is trimming, not knitting.
    Crosses(FaceId, FaceId),
    /// These edges lie on one curve and would become an edge with more than two faces, or the sheets are pinched at
    /// their vertices.
    NonManifold(Vec<EdgeId>),
    /// The sheets cannot be turned so that the faces at every joined edge face the same way, e.g. a Möbius band: at
    /// this edge two of them contradict each other.
    NotOrientable(EdgeId),
    /// A solid was asked for, and these boundary edges are left: the shell is open.
    NotClosed(Vec<EdgeId>),
    /// An intersection of a pair of objects of two sheets failed.
    IntersectionFailed(CandidatePair, IntersectionError),
    /// A group of points at this position would need this tolerance, above the largest a vertex holds.
    ToleranceExceeded(Vec3, f64),
    /// Two vertices of the same sheet fall into one group: a detail below the minimum size.
    BelowMinimumSize(VertexId, VertexId),
    /// A ring edge that another sheet splits has a curve that does not repeat over its range.
    SeamedRing(EdgeId),
    /// More than two faces, these, meet in one edge, and two of them touch there, so that which lies beside which is
    /// within the tolerances. Only where regions are looked for between sheets.
    Tangent(Vec<FaceId>),
    /// A region between sheets touches itself in an edge or a corner where these faces meet: its solid would have no
    /// thickness there. Only where regions are looked for between sheets.
    Pinched(Vec<FaceId>),
    /// The cuts bound a piece of this face without area: what the intersections give for sheets that touch within their
    /// tolerances need not be consistent. Only where the sheets are cut, not where they are knit as they are.
    Unresolved(FaceId),
}

impl From<ArrangementError> for KnitError {
    /// The error of knitting for a failure of its arrangement, each with the code it names.
    fn from(error: ArrangementError) -> KnitError {
        match error {
            ArrangementError::IntersectionFailed(pair, e) => KnitError::IntersectionFailed(pair, e),
            ArrangementError::ToleranceExceeded(p, tol) => KnitError::ToleranceExceeded(p, tol),
            ArrangementError::BelowMinimumSize(a, b) => KnitError::BelowMinimumSize(a, b),
            ArrangementError::SeamedRing(edge) => KnitError::SeamedRing(edge),
            ArrangementError::NotManifold(edges) => KnitError::NonManifold(edges),
            ArrangementError::NoRing(face) => KnitError::Unresolved(face),
        }
    }
}

/// What knitting leaves.
///
/// Invariant: `body` holds every face of the sheets that were knit; `joined` are the edges that got a second face,
/// alive. Established by [`knit`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Knitted {
    /// The body of the result: that of the first sheet.
    pub body: BodyId,
    /// The edges along which sheets were joined.
    pub joined: Vec<EdgeId>,
}

/// The pairs of faces of different sheets that meet in the interior of one of them, by the table of the arrangement,
/// in its order: a cut curve through both, a boundary edge of one lying in the other, faces lying on each other, faces
/// that only touch, a point of one in the interior of the other. A pair may come more than once.
///
/// # Cost
/// O(1) per pair taken; all of them O(pieces + sections + coincident + touches + events).
fn crossings<'a>(world: &'a World, table: &'a Table) -> impl Iterator<Item = (FaceId, FaceId)> + 'a {
    let cut = table
        .pieces
        .iter()
        .filter(|piece| piece.of[0] != piece.of[1])
        .map(|piece| (piece.faces[0], piece.faces[1]));
    let in_face = table.sections.iter().filter_map(move |section| match &section.partner {
        SectionPartner::OnFace { face, .. } => {
            let own = world
                .edge(section.edge)
                .faces()
                .next()
                .expect("an edge of a sheet has a face");
            Some((own.id(), *face))
        }
        _ => None,
    });
    let on_each_other = table.coincident.iter().map(|pair| (pair.faces[0], pair.faces[1]));
    let touching = table.touches.iter().map(|touch| (touch.faces[0], touch.faces[1]));
    let face_of = move |carrier: Carrier| match carrier {
        Carrier::OnFace(face, _) => Some(face),
        Carrier::OnEdge(edge, _) => world.edge(edge).faces().next().map(|f| f.id()),
        Carrier::OnVertex(vertex) => world.vertex(vertex).faces().next().map(|f| f.id()),
        Carrier::OnCut(..) => None,
    };
    let inside = |carrier: Carrier| matches!(carrier, Carrier::OnFace(..));
    let points = table.events.iter().filter_map(move |event| {
        if !inside(event.on[0]) && !inside(event.on[1]) {
            return None;
        }
        Some((face_of(event.on[0])?, face_of(event.on[1])?))
    });
    cut.chain(in_face).chain(on_each_other).chain(touching).chain(points)
}

/// The sets of the sheets that hang together through the edges they share, directly or through others, by the
/// sections of edges that lie on edges of another sheet: member k is the sheet at position k of the participants.
///
/// # Cost
/// O(sheets + sections · α(sheets)).
fn together(participants: &Participants, table: &Table, sheets: usize) -> DisjointSets {
    let mut sets = DisjointSets::new(sheets);
    for section in &table.sections {
        let SectionPartner::OnEdge { edge, .. } = &section.partner else {
            continue;
        };
        if let (Some(a), Some(b)) = (participants.of_edge(section.edge), participants.of_edge(*edge)) {
            sets.union(a.0, b.0);
        }
    }
    sets
}

/// The participants of knitting `sheets`, one per sheet with all its faces, embedded, imprinting faces.
///
/// # Preconditions
/// At least two sheets.
fn participants(world: &World, sheets: &[BodyId]) -> Participants {
    let specs = sheets
        .iter()
        .map(|&sheet| ParticipantSpec {
            faces: world.body(sheet).faces().map(|f| f.id()).collect(),
            imprint: Imprint::Faces,
            embedded: true,
        })
        .collect();
    Participants::new(world, specs)
}

/// Asserts that `sheets` are sheets of `world`, at least one, each named once.
fn assert_sheets(world: &World, sheets: &[BodyId]) {
    assert!(!sheets.is_empty(), "at least one sheet is knit");
    for (k, &sheet) in sheets.iter().enumerate() {
        assert!(
            world.body(sheet).kind() == BodyKind::Sheet && !sheets[..k].contains(&sheet),
            "the bodies to knit are sheets, each named once"
        );
    }
}

/// What knitting a set of sheets would meet in its first steps, [`crate::OperationsWorld::knit_survey`].
///
/// Invariant: `groups` partition the sheets surveyed, each in their order, the groups by their first sheet. Established
/// by [`knit_survey`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct KnitSurvey {
    /// The groups of the sheets that hang together through the boundary edges they share (step 3).
    pub groups: Vec<Vec<BodyId>>,
    /// The pairs of faces of different sheets that meet in the interior of one of them (step 2), each once, in the
    /// order the knit finds them: the first is the one it refuses.
    pub crossings: Vec<(FaceId, FaceId)>,
}

/// See [`crate::OperationsWorld::knit_survey`].
pub(crate) fn knit_survey(world: &World, sheets: &[BodyId], tolerance: Option<f64>) -> Result<KnitSurvey, KnitError> {
    assert_sheets(world, sheets);
    if sheets.len() == 1 {
        return Ok(KnitSurvey {
            groups: vec![sheets.to_vec()],
            crossings: Vec::new(),
        });
    }
    // With a tolerance, the sheets take part as knitting loosens them, in a copy of the world.
    let mut loose = world.clone();
    let world = match tolerance {
        Some(tolerance) => {
            loosened(&mut loose, sheets, tolerance)?;
            &loose
        }
        None => world,
    };
    let participants = participants(world, sheets);
    let table = Table::build(world, &participants, Neighbours::ByBoundaries)?;
    Ok(KnitSurvey {
        groups: together(&participants, &table, sheets.len()).groups_of(sheets),
        crossings: {
            let mut seen = BTreeSet::new();
            crossings(world, &table)
                .filter(|&(a, b)| seen.insert((a.min(b), a.max(b))))
                .collect()
        },
    })
}

/// The edges of the first curve along which more than two faces would meet if every pair of counterparts were joined:
/// a T of three sheets, or the interior of one sheet and the rim of another. Edges that are gone have no face.
///
/// # Cost
/// O(lanes of the faces + pairs) · log ([`Stamped::curves`]).
fn crowded(world: &World, stamped: &Stamped) -> Option<Vec<EdgeId>> {
    let faces: Vec<FaceId> = stamped.root.keys().copied().collect();
    let alive: Vec<FaceId> = faces
        .into_iter()
        .filter(|&face| world.faces().try_get(face).is_some())
        .collect();
    stamped.curves(world, &alive).into_iter().find_map(|lanes| {
        let mut edges: Vec<EdgeId> = lanes.iter().map(|(lane, _)| lane.edge().id()).collect();
        edges.dedup();
        (edges.len() > 1 && lanes.len() > 2).then_some(edges)
    })
}

/// The shells of `bodies` to reverse so that at every pair of counterparts the lanes of the two shells run against
/// each other, as the two lanes of one edge do: of the shells that hang together through pairs the first in the order
/// of `bodies` stays, and each other one follows from a shell it is joined to. Only pairs of two boundary edges count;
/// what else lies on each other, joining refuses.
///
/// # Errors
/// [`KnitError::NotOrientable`] with the first edge of a pair whose shells are turned otherwise by other pairs.
///
/// # Cost
/// O(shells · pairs · log shells).
fn to_reverse(world: &World, bodies: &[BodyId], stamped: &Stamped) -> Result<Vec<ShellId>, KnitError> {
    let shells: Vec<ShellId> = bodies
        .iter()
        .flat_map(|&body| world.body(body).shells().map(|s| s.id()))
        .collect();
    let place: BTreeMap<ShellId, usize> = shells.iter().enumerate().map(|(k, &shell)| (shell, k)).collect();
    // Per pair the two shells and whether their lanes run the same way along the common curve as they are.
    let mut links: Vec<(usize, usize, bool, EdgeId)> = Vec::new();
    for pair in &stamped.pairs {
        let lane_of = |edge: EdgeId| {
            world.edges().try_get(edge)?;
            let mut lanes = world.edge(edge).lanes();
            match (lanes.next(), lanes.next()) {
                (Some(lane), None) => Some(lane),
                _ => None,
            }
        };
        let (Some(first), Some(second)) = (lane_of(pair.edges[0]), lane_of(pair.edges[1])) else {
            continue;
        };
        let [a, b] = [first, second].map(|lane| place[&lane.face().shell().id()]);
        let along = |direction: Direction| direction == Direction::Along;
        // The second lane seen along the first edge: reversed where the edges run against each other.
        let same = along(first.direction()) == (along(second.direction()) != pair.opposite);
        links.push((a, b, same, pair.edges[0]));
    }
    let mut flips: Vec<Option<bool>> = vec![None; shells.len()];
    for first in 0..shells.len() {
        if flips[first].is_some() {
            continue;
        }
        flips[first] = Some(false);
        let mut grew = true;
        while grew {
            grew = false;
            for &(a, b, same, edge) in &links {
                match (flips[a], flips[b]) {
                    (Some(x), Some(y)) if (x != y) != same => return Err(KnitError::NotOrientable(edge)),
                    (Some(x), None) => {
                        flips[b] = Some(x != same);
                        grew = true;
                    }
                    (None, Some(y)) => {
                        flips[a] = Some(y != same);
                        grew = true;
                    }
                    (Some(_), Some(_)) | (None, None) => {}
                }
            }
        }
    }
    Ok(shells
        .into_iter()
        .zip(flips)
        .filter_map(|(shell, flip)| (flip == Some(true)).then_some(shell))
        .collect())
}

/// Steps 5 and 6 of the module: the shells of the sheets `bodies`, imprinted as `stamped` tells and without the faces
/// the operation dropped, turned to face the same way across every pair of counterparts, the pairs joined, and every
/// fan of faces at their ends given a vertex of its own. The faces stay in their bodies, which share the joined edges
/// until the caller gathers them.
///
/// # Preconditions
/// Every shell of `bodies` hangs together through its edges; nothing but the removal of faces and the regrouping of
/// shells changed them since they were stamped.
///
/// # Errors
/// [`KnitError::NonManifold`] for a curve along which more than two faces would meet, and for faces pinched at a
/// vertex; [`KnitError::NotOrientable`].
///
/// # Cost
/// O(shells · pairs) to turn them, and that of [`join`].
pub(crate) fn turn_and_join(world: &mut World, bodies: &[BodyId], stamped: &Stamped) -> Result<Joined, KnitError> {
    if let Some(edges) = crowded(world, stamped) {
        return Err(KnitError::NonManifold(edges));
    }
    for shell in to_reverse(world, bodies, stamped)? {
        world.reverse_shell(shell);
    }
    let met = join(world, stamped);
    if let Some(pair) = met.apart.first() {
        return Err(KnitError::NonManifold(pair.to_vec()));
    }
    separate_fans(world, &met.at)?;
    Ok(met)
}

/// The edges of `stamped` along which two faces hang together now, the kept ones of the joined pairs, ascending.
///
/// # Cost
/// O(pairs · log pairs).
pub(crate) fn joined_edges(world: &World, stamped: &Stamped) -> Vec<EdgeId> {
    let mut joined: Vec<EdgeId> = stamped
        .pairs
        .iter()
        .map(|pair| pair.edges[0])
        .filter(|&edge| world.edges().try_get(edge).is_some() && world.edge(edge).lanes().count() == 2)
        .collect();
    joined.sort_unstable();
    joined.dedup();
    joined
}

/// See [`crate::OperationsWorld::knit`].
pub(crate) fn knit(
    world: &mut World,
    sheets: &[BodyId],
    solid: bool,
    tolerance: Option<f64>,
) -> Result<Knitted, KnitError> {
    assembled(world, sheets, solid, tolerance, Neighbours::ByBoundaries)
}

/// Join the sheets along matching parts of their rims. The caller must
/// verify the joins and reject crossings in the assembled Body.
///
/// # Preconditions
/// A nonempty list of distinct sheets. The caller discards the trial World on failure.
///
/// # Errors
/// A failed intersection, stamping or join, disconnected sheets or a non-manifold boundary.
///
/// # Cost
/// Like Knit with no Curve against Surface or Surface against Surface intersections.
pub(crate) fn assemble_rims(world: &mut World, sheets: &[BodyId]) -> Result<Knitted, KnitError> {
    assembled(world, sheets, false, None, Neighbours::Rims)
}

/// Assemble sheets with the requested intersection checks.
fn assembled(
    world: &mut World,
    sheets: &[BodyId],
    solid: bool,
    tolerance: Option<f64>,
    neighbours: Neighbours,
) -> Result<Knitted, KnitError> {
    assert_sheets(world, sheets);
    let loose = tolerance.map(|t| loosened(world, sheets, t)).transpose()?;
    let body = sheets[0];
    let mut joined: Vec<EdgeId> = Vec::new();
    if sheets.len() > 1 {
        let participants = participants(world, sheets);
        let table = Table::build(world, &participants, neighbours)?;
        if let Some((a, b)) = crossings(world, &table).next() {
            return Err(KnitError::Crosses(a, b));
        }
        // The first sheet that hangs together with the first one neither directly nor through others.
        let mut sets = together(&participants, &table, sheets.len());
        if let Some(k) = (1..sheets.len()).find(|&k| sets.find(k) != 0) {
            return Err(KnitError::Apart(sheets[k]));
        }
        let stamped = Stamping::plan(world, &participants, &table)?.imprint(world)?;
        turn_and_join(world, sheets, &stamped)?;
        world.gather_shells(sheets);
        for &other in &sheets[1..] {
            world.remove_body(other);
        }
        joined = joined_edges(world, &stamped);
        seal_tolerances(world, &joined).map_err(ArrangementError::from)?;
    }
    if let Some(loose) = &loose {
        tightened(world, body, loose)?;
    }
    // Joining knows two boundary edges on one curve, not how the faces beside them meet.
    flag_smooth_among(world, &joined);
    if solid {
        let open: Vec<EdgeId> = world
            .body(body)
            .edges()
            .filter(|edge| edge.lanes().count() == 1)
            .map(|edge| edge.id())
            .collect();
        if !open.is_empty() {
            return Err(KnitError::NotClosed(open));
        }
        world.body_mut(body).set_kind(BodyKind::Solid);
        let shells: Vec<ShellId> = world.body(body).shells().map(|s| s.id()).collect();
        for shell in shells {
            if !world.shell(shell).points_outward(None) {
                world.reverse_shell(shell);
            }
        }
    }
    Ok(Knitted { body, joined })
}
