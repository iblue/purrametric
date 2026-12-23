//! Pipe cut ([`crate::OperationsWorld::pipe_cut`]): removes from the Faces of the Bodies of a set E of Edges every
//! point nearer to E than a radius r, and keeps what lies at r or farther, as sheets.
//!
//! The boundary of the zone {p : d(p, E) < r} is made of cells: a tube about every Edge (the circle of radius r in the
//! normal plane carried along the Edge) and a spherical polygon about every Vertex of E, the directions u with
//! u · tᵢ ≤ 0 for the tangents tᵢ of the Edges leaving it. The cells are not trimmed against each other: where the zone
//! of one part of E reaches into that of another, a cell runs on inside the zone. They are built as one sheet
//! (`zone`), whose Faces may cross, and imprinted into the Faces of each Body by the arrangement, as a participant
//! whose own pairs are asked (not embedded) and whose Faces stay as they are (edges only). Then every piece of a Face
//! is judged by the distance of one inner point from E against r: nearer is removed, at r or farther kept, because the
//! Face is cut along every cell, so that the sign of d − r does not change within a piece.
//!
//! 1. **The plan of the zone:** per Edge its tube (refused where it folds), per Vertex its joint; nothing is changed
//!    before every Edge has passed.
//! 2. **Per Body of E:** the sheet of the zone built anew, the arrangement of the Faces of the Body (imprinted) with
//!    the zone (edges only), the slits removed, the pieces judged, the rims named, the zone removed, the removed
//!    pieces deleted, the kept pieces of one Face joined again across the cuts that separate nothing, and the
//!    tolerances of what the arrangement touched sealed.
//!
//! | Cut edge between | Result |
//! |---|---|
//! | a kept and a removed piece | a rim: a boundary Edge of the result, named by the callback from its kept Face and the source of the cell it lies on |
//! | two removed pieces | removed with them |
//! | two kept pieces | given to [`crate::OperationsWorld::merge_faces_along`]: one Face again where they share their Surface |

mod zone;

use std::cmp::Ordering;
use std::collections::BTreeSet;

use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::IntersectionError;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::Curve;
use pm_naming::{FIRST_NUMBER, Name, Token};
use pm_numerics::{Box3, Comparison, Vec3, compare_exact, compare_with_tolerance, floored_tolerance};
use pm_oriented_geometry::OrientedFaceRef;
use pm_topology::{BodyId, EdgeId, FaceId, VertexId, World};

use crate::arrangement::join::{remove_slits, seal_tolerances};
use crate::arrangement::stamp::{Against, Stamping};
use crate::arrangement::table::{Neighbours, Table};
use crate::arrangement::{ArrangementError, CandidatePair, Imprint, ParticipantId, ParticipantSpec, Participants};
use crate::delete::delete_faces;
use crate::merge::merge_faces_along;
use zone::ZonePlan;

/// The participant of the arrangement that holds the Faces of the Body being cut.
const BODY: ParticipantId = ParticipantId(0);

/// Why a pipe cut fails. All are failures, not bugs: they depend on the model.
#[derive(Clone, Debug, PartialEq)]
pub enum PipeCutError {
    /// The tube about this Edge folds at the radius, or is not proven not to: the radius reaches a centre of
    /// curvature. With the smallest radius of curvature of the Edge in mm, a bound that is never above the true one,
    /// so every radius below it passes; 0 where the curvature of the Edge has no bound.
    Folds(EdgeId, f64),
    /// The Curve of this Edge is no spine the sweep can carry: its fit does not reach its accuracy, or its tangent
    /// turns too often to be carried piece by piece.
    UnsupportedEdge(EdgeId),
    /// Two Edges of E leave this Vertex in the same direction, or one continues two others tangentially: one normal
    /// circle would bound more than two cells.
    Cusp(VertexId),
    /// An intersection of a pair of objects of a Body and the zone failed.
    IntersectionFailed(CandidatePair, IntersectionError),
    /// A group of points at this position would need this tolerance, above the largest a Vertex holds.
    ToleranceExceeded(Vec3, f64),
    /// Two Vertices of the same Body fall into one group: a detail below the minimum size.
    BelowMinimumSize(VertexId, VertexId),
    /// A ring Edge that the zone splits has a Curve that does not repeat over its range.
    SeamedRing(EdgeId),
    /// The cuts stamped into this Face bound nothing that can be inserted: the piece has no area.
    NoRing(FaceId),
}

impl From<ArrangementError> for PipeCutError {
    /// The error of the pipe cut for a failure of its arrangement, each with the code it names.
    fn from(error: ArrangementError) -> PipeCutError {
        match error {
            ArrangementError::IntersectionFailed(pair, e) => PipeCutError::IntersectionFailed(pair, e),
            ArrangementError::ToleranceExceeded(p, tol) => PipeCutError::ToleranceExceeded(p, tol),
            ArrangementError::BelowMinimumSize(a, b) => PipeCutError::BelowMinimumSize(a, b),
            ArrangementError::SeamedRing(edge) => PipeCutError::SeamedRing(edge),
            ArrangementError::NoRing(face) => PipeCutError::NoRing(face),
            ArrangementError::NotManifold(edges) => {
                unreachable!("a pipe cut joins nothing, so no fans are separated, {edges:?}")
            }
        }
    }
}

/// The part of E a cell of the zone is about: an Edge for a tube, a Vertex for a sphere cell.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum PipeCutSource {
    /// The tube about this Edge of E.
    Edge(EdgeId),
    /// The sphere cell about this Vertex of E.
    Vertex(VertexId),
}

/// What the naming callback of a pipe cut is given for a new rim Edge: the kept Face it bounds and the source of the
/// cell it lies on. The IDs are those of the World as it is when the callback is asked, after the arrangement and
/// before the removal: `face` is alive, `source` names an Edge or Vertex of E as it was given, which the arrangement
/// may have split since (its name is kept by the pieces).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PipeCutRim {
    /// The kept piece of a Face the rim bounds.
    pub face: FaceId,
    /// The Edge or Vertex of E whose cell the rim lies on.
    pub source: PipeCutSource,
}

/// An Edge of E as it was before the arrangement, which may split it: its Curve over its range, its tolerance and its
/// box grown by the radius, for the distance of a point from it.
struct Reach {
    curve: Curve,
    t0: f64,
    t1: f64,
    tol: f64,
    grown: Box3,
}

/// See [`crate::OperationsWorld::pipe_cut`].
pub(crate) fn pipe_cut(
    world: &mut World,
    edges: &[EdgeId],
    radius: f64,
    mut name: impl FnMut(&World, PipeCutRim) -> Name,
) -> Result<Vec<(BodyId, Vec<BodyId>)>, PipeCutError> {
    assert!(!edges.is_empty(), "a pipe cut is about at least one Edge");
    assert!(
        edges.windows(2).all(|w| w[0] < w[1]),
        "the Edges of a pipe cut are sorted, each once"
    );
    assert!(
        radius.is_finite() && compare_exact(radius, 0.0, "a radius as given, checked as given") == Ordering::Greater,
        "the radius of a pipe cut is finite and above 0, got {radius}"
    );
    let plan = ZonePlan::new(world, edges, radius)?;
    let reach: Vec<Reach> = edges
        .iter()
        .map(|&e| {
            let edge = world.edge(e);
            Reach {
                curve: edge.curve().clone(),
                t0: edge.t0(),
                t1: edge.t1(),
                tol: floored_tolerance(edge.tolerance()),
                grown: edge.space_box().expanded(radius + edge.tolerance()),
            }
        })
        .collect();
    let mut bodies: Vec<BodyId> = edges
        .iter()
        .flat_map(|&e| world.edge(e).faces().map(|f| f.body().id()).collect::<Vec<_>>())
        .collect();
    bodies.sort_unstable();
    bodies.dedup();
    let mut result = Vec::with_capacity(bodies.len());
    for body in bodies {
        let sheets = cut_body(world, &plan, &reach, body, radius, &mut name)?;
        result.push((body, sheets));
    }
    Ok(result)
}

/// The cut of one Body by the zone of `plan`: its sheets, the Body first, empty if nothing of it remains.
///
/// # Errors
/// Those of the arrangement and of sealing the tolerances.
///
/// # Cost
/// The arrangement of the Faces of the Body with the zone; per piece one inner point and the projections onto the
/// Edges of E within reach.
fn cut_body(
    world: &mut World,
    plan: &ZonePlan,
    reach: &[Reach],
    body: BodyId,
    radius: f64,
    name: &mut impl FnMut(&World, PipeCutRim) -> Name,
) -> Result<Vec<BodyId>, PipeCutError> {
    let zone = plan.build(world, Name::numbered(None, Token::Body, FIRST_NUMBER));
    let faces: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
    let participants = Participants::new(
        world,
        vec![
            ParticipantSpec {
                faces,
                imprint: Imprint::Faces,
                embedded: true,
            },
            ParticipantSpec {
                faces: zone.sources.keys().copied().collect(),
                imprint: Imprint::EdgesOnly,
                embedded: false,
            },
        ],
    );
    let table = Table::build(world, &participants, Neighbours::Intersected)?;
    let stamped = Stamping::plan(world, &participants, &table)?.imprint(world)?;
    remove_slits(world, &stamped);
    let pieces: Vec<FaceId> = stamped
        .root
        .iter()
        .filter(|&(&f, &root)| participants.of_face(root) == Some(BODY) && world.faces().try_get(f).is_some())
        .map(|(&f, _)| f)
        .collect();
    let mut removed: BTreeSet<FaceId> = BTreeSet::new();
    for &f in &pieces {
        let face = world.face(f);
        // A piece narrower than the minimum size has no point in its interior that tells its side.
        let uv = face
            .inner_points()
            .next()
            .ok_or_else(|| PipeCutError::NoRing(stamped.root[&f]))?;
        if inside(reach, face.point(uv), radius) {
            removed.insert(f);
        }
    }
    // Each edge imprinted into a Face that is still there, with its two lanes in pieces of that Face: a rim between
    // a kept and a removed piece is named, one between two kept pieces may separate nothing. A piece of an Edge of the
    // Body lying on the zone has its lanes in two Faces, or one, and keeps its name.
    let mut between_kept: Vec<EdgeId> = Vec::new();
    let mut rims: Vec<(EdgeId, PipeCutRim)> = Vec::new();
    for (&edge, against) in &stamped.lonely {
        if world.edges().try_get(edge).is_none() {
            continue;
        }
        let sides: Vec<FaceId> = world.edge(edge).faces().map(|f| f.id()).collect();
        let [a, b] = sides[..] else {
            continue;
        };
        if stamped.root.get(&a) != stamped.root.get(&b) {
            continue;
        }
        match (removed.contains(&a), removed.contains(&b)) {
            (false, false) => between_kept.push(edge),
            (true, true) => {}
            (false, true) | (true, false) => rims.push((
                edge,
                PipeCutRim {
                    face: if removed.contains(&a) { b } else { a },
                    source: source_of(world, &zone, against),
                },
            )),
        }
    }
    for (edge, rim) in rims {
        let rim_name = name(world, rim);
        world.edge_mut(edge).set_name(rim_name);
    }
    let touched = stamped.touched(world);
    world.remove_body(zone.body);
    let removed: Vec<FaceId> = removed.into_iter().collect();
    let sheets = if removed.is_empty() {
        vec![body]
    } else {
        delete_faces(world, &removed)
    };
    merge_faces_along(world, &between_kept);
    let alive: Vec<EdgeId> = touched
        .into_iter()
        .filter(|&e| world.edges().try_get(e).is_some())
        .collect();
    seal_tolerances(world, &alive).map_err(ArrangementError::from)?;
    Ok(sheets)
}

/// True if the point `p` lies nearer to the Edges `reach` than `radius`: its distance from the nearest of them whose
/// grown box holds it, against the radius within the tolerance of that Edge; a point at the radius within it is not
/// nearer.
fn inside(reach: &[Reach], p: Vec3, radius: f64) -> bool {
    reach.iter().filter(|r| r.grown.contains(p)).any(|r| {
        let (_, d) = r.curve.project(p, r.t0, r.t1);
        match compare_with_tolerance(d, radius, r.tol) {
            Comparison::Less => true,
            Comparison::Within | Comparison::Greater => false,
        }
    })
}

/// The source of the cell a cut edge lies on, from what the arrangement says it lies on: the source of a Face of the
/// zone, or of the Faces of an Edge of the zone, the smallest of them (a tube before a sphere cell, then by ID).
fn source_of(world: &World, zone: &zone::Zone, against: &Against) -> PipeCutSource {
    let of_face = |face: FaceId| {
        *zone
            .sources
            .get(&face)
            .expect("a cut edge stamped from an edges-only participant lies on a Face of the zone")
    };
    match against {
        Against::Face { face, .. } => of_face(*face),
        Against::Edge(edge) => world
            .edge(*edge)
            .faces()
            .map(|f| of_face(f.id()))
            .min()
            .expect("an Edge of the zone bounds a cell"),
    }
}

/// The zone sheet of `edges` and `radius` built into `world`, with the sources of its cells, for the tests.
#[cfg(test)]
pub(crate) fn zone_cells(
    world: &mut World,
    edges: &[EdgeId],
    radius: f64,
) -> Result<(BodyId, std::collections::BTreeMap<FaceId, PipeCutSource>), PipeCutError> {
    let plan = ZonePlan::new(world, edges, radius)?;
    let zone = plan.build(world, Name::numbered(None, Token::Body, FIRST_NUMBER));
    Ok((zone.body, zone.sources))
}
