//! Phase C of the blend, sewing the sheet into the body: its corners and curves become vertices and edges (C1), every
//! support is imprinted with its contact curves (C4) and loses its strips, every face that caps a blend is rerouted
//! up to the cut with it (C5), and the pieces of the sheet become faces (C7), whose loops phase B built already.
//!
//! Order: the strips go before the caps are rerouted and before the pieces are added. Then no edge has a third lane in
//! between: the edges of a cap at its vertex lose their lanes in the strips first, the continuation of an edge that
//! grows to the sheet has a lane in the rest of its support before the cap gets one, and every contact curve has a
//! lane in the rest of its support before the piece gets one.

use std::collections::{BTreeMap, BTreeSet};

use pm_geometric_algorithms::IntersectionError;
use pm_geometric_algorithms::prelude::*;
use pm_naming::Name;
use pm_topology::{Direction, EdgeId, FaceId, LaneId, LaneSpec, LoopSpec, VertexId, World};

use super::sheet::{Cap, CornerOn, Sheet, SheetCurveKind, SheetUse};
use super::{BlendError, BlendUnsupported, SewPartner};
use crate::imprint::{EdgePieces, EdgeSplit, ImprintEdge, imprint_face, split_edges};

/// Sews the sheet into the body and returns the new faces, in the order of the pieces, each with its name.
///
/// # Preconditions
/// `sheet` comes from phase B on this world, unchanged since; `names` has one name per piece.
///
/// # Errors
/// [`BlendUnsupported::Strip`] if a strip holds something besides the blended edges and the pieces of the edges at
/// their vertices, e.g. a hole.
///
/// # Cost
/// O(corners + curves) for the rim; per support an imprint of its contact curves; per strip, cap and piece O(lanes).
pub(super) fn sew(world: &mut World, sheet: &Sheet, names: Vec<Name>) -> Result<Vec<FaceId>, BlendError> {
    // C1: corners (a vertex of the body takes the tolerance of the curves that end there), splits of the edges of
    // the body, curves.
    let vertices: Vec<VertexId> = sheet
        .corners
        .iter()
        .map(|c| match c.on {
            CornerOn::Vertex(v) => {
                if c.tol > world.vertex(v).tolerance() {
                    world.vertex_mut(v).set_tol(c.tol);
                }
                v
            }
            CornerOn::Nothing | CornerOn::Edge(..) => world.add_vertex(c.position, Some(c.tol), None),
        })
        .collect();
    let splits: Vec<EdgeSplit> = sheet
        .corners
        .iter()
        .zip(&vertices)
        .filter_map(|(c, &vertex)| match c.on {
            CornerOn::Edge(edge, t) => Some(EdgeSplit { edge, t, vertex }),
            CornerOn::Nothing | CornerOn::Vertex(_) => None,
        })
        .collect();
    let splits = split_edges(world, &splits);
    let edges: Vec<EdgeId> = sheet
        .curves
        .iter()
        .map(|c| match c.kind {
            SheetCurveKind::OnEdge(edge) => edge,
            SheetCurveKind::Contact(..)
            | SheetCurveKind::Cross
            | SheetCurveKind::Cut(..)
            | SheetCurveKind::Mitre
            | SheetCurveKind::Free
            | SheetCurveKind::Off(..)
            | SheetCurveKind::Section
            | SheetCurveKind::EndOn(..)
            | SheetCurveKind::Extension(..) => world.add_edge(
                c.curve.clone(),
                c.t0,
                c.t1,
                c.start.map(|i| vertices[i]),
                c.end.map(|i| vertices[i]),
                Some(c.tol),
                None,
            ),
        })
        .collect();
    // The piece at the vertex of every edge consumed by the strips.
    let mut consumed: BTreeSet<EdgeId> = sheet.blended.iter().copied().collect();
    for &(edge, v) in &sheet.consumed {
        let candidates = splits
            .iter()
            .find(|p| p.edge == edge)
            .map_or(vec![edge], |p| p.pieces.clone());
        consumed.extend(
            candidates
                .into_iter()
                .filter(|&e| world.edge(e).vertices().any(|x| x.id() == v)),
        );
    }
    // C4: every support imprinted with the curves on it. A support with a contact curve that two pieces share (a
    // full round) lies whole in the strips of both: it is not imprinted, which would remove the shared curve with the
    // two strips on its sides, and goes whole.
    let mut uses = vec![0usize; sheet.curves.len()];
    for u in sheet.pieces.iter().flat_map(|p| p.loops.iter().flatten()) {
        uses[u.curve] += 1;
    }
    let mut whole: BTreeSet<FaceId> = BTreeSet::new();
    let mut imprints: BTreeMap<FaceId, Vec<ImprintEdge>> = BTreeMap::new();
    for (i, curve) in sheet.curves.iter().enumerate() {
        match &curve.kind {
            SheetCurveKind::Contact(face, _) if uses[i] > 1 => {
                whole.insert(*face);
            }
            SheetCurveKind::Contact(face, pcurve) => imprints.entry(*face).or_default().push(ImprintEdge {
                edge: edges[i],
                pcurve: pcurve.clone(),
            }),
            SheetCurveKind::Extension(x) => {
                for lane in world.edge(*x).lanes() {
                    let face = lane.face().id();
                    if sheet.supports.binary_search(&face).is_ok() {
                        let pcurve = curve
                            .continued_lane(&sheet.corners, lane.face().surface(), lane.pcurve())
                            .map_err(|why| failed_continuation(sheet, i, *x, why))?;
                        imprints
                            .entry(face)
                            .or_default()
                            .push(ImprintEdge { edge: edges[i], pcurve });
                    }
                }
            }
            SheetCurveKind::Cross
            | SheetCurveKind::Cut(..)
            | SheetCurveKind::Mitre
            | SheetCurveKind::OnEdge(_)
            | SheetCurveKind::Free
            | SheetCurveKind::Off(..)
            | SheetCurveKind::Section
            | SheetCurveKind::EndOn(..) => {}
        }
    }
    // A support without a curve to imprint lies whole in its strips: its contact curves lie on its edges or are
    // shared.
    let mut pieces_of: BTreeMap<FaceId, Vec<FaceId>> = BTreeMap::new();
    for &face in &sheet.supports {
        let pieces = match imprints.get(&face) {
            Some(_) if whole.contains(&face) => return Err(BlendError::Unsupported(BlendUnsupported::Strip(face))),
            Some(list) => imprint_face(world, face, list),
            None => vec![face],
        };
        pieces_of.insert(face, pieces);
    }
    let sheet_edges: BTreeSet<EdgeId> = edges.iter().copied().collect();
    let strips = strips(world, &pieces_of, &sheet.blended, &consumed, &sheet_edges)?;
    for &strip in &strips {
        world.remove_face(strip);
    }
    // C5: the caps rerouted up to their cuts.
    for cap in &sheet.caps {
        reroute(world, sheet, cap, &vertices, &edges, &splits, &pieces_of)?;
    }
    // C7: the pieces as faces, the continuations merged into their edges, the tangential edges marked.
    let mut faces = Vec::with_capacity(sheet.pieces.len());
    for (piece, name) in sheet.pieces.iter().zip(names) {
        let loops: Vec<LoopSpec> = piece
            .loops
            .iter()
            .map(|uses| LoopSpec {
                lanes: uses.iter().map(|u| lane(u, &edges)).collect(),
            })
            .collect();
        let shell = loops
            .iter()
            .flat_map(|l| &l.lanes)
            .find_map(|l| world.edge(l.edge).lanes().next().map(|x| x.face().shell().id()))
            .expect("a piece of a sheet borders a face of the body or a piece added before it");
        faces.push(world.add_face(
            shell,
            piece.surface.clone(),
            piece.facing,
            name,
            Some(piece.blend.clone()),
            loops,
        ));
    }
    for (i, curve) in sheet.curves.iter().enumerate() {
        match curve.kind {
            SheetCurveKind::Extension(x) => merge_extension(world, x, &splits, edges[i], curve.t0, curve.t1)
                .map_err(|why| failed_continuation(sheet, i, x, why))?,
            SheetCurveKind::Contact(..) | SheetCurveKind::Cross => world.edge_mut(edges[i]).set_smooth(true),
            SheetCurveKind::Cut(..)
            | SheetCurveKind::Mitre
            | SheetCurveKind::OnEdge(_)
            | SheetCurveKind::Free
            | SheetCurveKind::Off(..)
            | SheetCurveKind::Section
            | SheetCurveKind::EndOn(..) => {}
        }
    }
    Ok(faces)
}

/// The lane of a use of a curve of the sheet.
fn lane(u: &SheetUse, edges: &[EdgeId]) -> LaneSpec {
    LaneSpec {
        edge: edges[u.curve],
        direction: u.direction,
        pcurve: u.pcurve.clone(),
    }
}

/// The strips: the pieces of the supports with a lane on a blended edge. Every lane of a strip lies on a blended edge,
/// a curve of the sheet or a consumed piece of an edge at a vertex (all in `consumed`).
///
/// # Errors
/// [`BlendUnsupported::Strip`] for a strip with another edge, with its support: something lies in the strip that the
/// blend would remove with it (a hole, a boss, an edge of another feature).
fn strips(
    world: &World,
    pieces_of: &BTreeMap<FaceId, Vec<FaceId>>,
    blended: &[EdgeId],
    consumed: &BTreeSet<EdgeId>,
    sheet_edges: &BTreeSet<EdgeId>,
) -> Result<Vec<FaceId>, BlendError> {
    let mut strips = Vec::new();
    for (&support, pieces) in pieces_of {
        for &piece in pieces {
            let face = world.face(piece);
            if !face.lanes().any(|l| blended.contains(&l.edge().id())) {
                continue;
            }
            if face
                .lanes()
                .any(|l| !consumed.contains(&l.edge().id()) && !sheet_edges.contains(&l.edge().id()))
            {
                return Err(BlendError::Unsupported(BlendUnsupported::Strip(support)));
            }
            strips.push(piece);
        }
    }
    strips.sort_unstable();
    strips.dedup();
    Ok(strips)
}

/// True if `piece` is `edge` or one of the edges C1 split it into.
fn is_piece_of(splits: &[EdgePieces], edge: EdgeId, piece: EdgeId) -> bool {
    piece == edge || splits.iter().any(|p| p.edge == edge && p.pieces.contains(&piece))
}

/// Reroutes the face that caps a blend at its vertex `v`. Its loop passes `v` from the lane entering it on the edge
/// of one side of the cap to the lane leaving it on the other. On a side whose corner lies inside its edge, the piece
/// of the edge from the corner to `v` is replaced; on a side whose corner lies on the continuation of its edge, the
/// edge stays and the path runs along the continuation from `v` to the corner. In between lies the cut. So the run
/// replaced is: from the entering lane, or from the leaving one if the entering side grows; to the leaving lane, or to
/// the entering one if the leaving side grows (at most one side grows).
///
/// The face is found as the piece of the cap after C4 (it may be a support of another blend) with a lane at `v`.
///
/// # Errors
/// [`BlendUnsupported::Vertex`] if the face does not pass `v` exactly once between the two edges of the cap.
fn reroute(
    world: &mut World,
    sheet: &Sheet,
    cap: &Cap,
    vertices: &[VertexId],
    edges: &[EdgeId],
    splits: &[EdgePieces],
    pieces_of: &BTreeMap<FaceId, Vec<FaceId>>,
) -> Result<(), BlendError> {
    let v = cap.vertex;
    let unsupported = || BlendError::Unsupported(BlendUnsupported::Vertex(v));
    let entering = |world: &World, face: FaceId| -> Vec<LaneId> {
        world
            .face(face)
            .lanes()
            .filter(|l| l.end_vertex().map(|x| x.id()) == Some(v))
            .map(|l| l.id())
            .collect()
    };
    let candidates = pieces_of.get(&cap.face).map_or_else(|| vec![cap.face], Vec::clone);
    let mut found = candidates
        .into_iter()
        .filter(|&f| world.faces().try_get(f).is_some())
        .map(|f| (f, entering(world, f)))
        .filter(|(_, lanes)| !lanes.is_empty());
    let (face, lanes) = found.next().ok_or_else(unsupported)?;
    let (&[entering], None) = (&lanes[..], found.next()) else {
        return Err(unsupported());
    };
    let leaving = world.lane(entering).next().id();
    let side_of = |lane: LaneId| {
        let edge = world.lane(lane).edge().id();
        (0..2).find(|&s| is_piece_of(splits, cap.sides[s].edge, edge))
    };
    let (Some(s_in), Some(s_out)) = (side_of(entering), side_of(leaving)) else {
        return Err(unsupported());
    };
    if s_in == s_out {
        return Err(unsupported());
    }
    let grows = |s: usize| cap.sides[s].extension.is_some();
    let from = if grows(s_in) { leaving } else { entering };
    let to = if grows(s_out) { entering } else { leaving };
    let corner = |s: usize| vertices[cap.sides[s].corner];
    let starting_at = |world: &World, edge: EdgeId, start: VertexId| {
        if world.edge(edge).start().map(|x| x.id()) == Some(start) {
            Direction::Along
        } else {
            Direction::Against
        }
    };
    let mut path = Vec::with_capacity(2);
    if let Some(extension) = cap.sides[s_in].extension {
        let direction = starting_at(world, edges[extension], v);
        path.push(extension_lane(
            world,
            (sheet, extension),
            cap.sides[s_in].edge,
            edges[extension],
            face,
            splits,
            direction,
        )?);
    }
    let SheetCurveKind::Cut(on_cap) = &sheet.curves[cap.cut].kind else {
        unreachable!("the cut of a cap is a curve of kind Cut");
    };
    path.push(LaneSpec {
        edge: edges[cap.cut],
        direction: starting_at(world, edges[cap.cut], corner(s_in)),
        pcurve: on_cap.clone(),
    });
    if let Some(extension) = cap.sides[s_out].extension {
        let direction = starting_at(world, edges[extension], corner(s_out));
        path.push(extension_lane(
            world,
            (sheet, extension),
            cap.sides[s_out].edge,
            edges[extension],
            face,
            splits,
            direction,
        )?);
    }
    world.reroute_loop(face, from, to, path);
    Ok(())
}

/// The lane of the continuation `extension` of the edge `x` in the face of a cap, the curve `curve` of the sheet:
/// with the curve of the lane of `x` (or of its piece) in that face, continued over the continuation
/// ([`super::sheet::SheetCurve::continued_lane`]).
///
/// # Errors
/// [`BlendError::IntersectionFailed`] if the curve of the lane has to be fitted over the continuation and cannot.
fn extension_lane(
    world: &World,
    (sheet, curve): (&Sheet, usize),
    x: EdgeId,
    extension: EdgeId,
    face: FaceId,
    splits: &[EdgePieces],
    direction: Direction,
) -> Result<LaneSpec, BlendError> {
    let face = world.face(face);
    let lane = face
        .lanes()
        .find(|l| is_piece_of(splits, x, l.edge().id()))
        .expect("the edge that grows lies in the face of the cap");
    let pcurve = sheet.curves[curve]
        .continued_lane(&sheet.corners, face.surface(), lane.pcurve())
        .map_err(|why| failed_continuation(sheet, curve, x, why))?;
    Ok(LaneSpec {
        edge: extension,
        direction,
        pcurve,
    })
}

/// The failure of the curve of a lane of the edge `x` continued over its continuation, the curve `curve` of the sheet,
/// with the piece of the sheet that the continuation bounds.
fn failed_continuation(sheet: &Sheet, curve: usize, x: EdgeId, why: IntersectionError) -> BlendError {
    let cell = sheet
        .pieces
        .iter()
        .find(|p| p.loops.iter().flatten().any(|u| u.curve == curve))
        .expect("every curve of the sheet bounds a piece")
        .cell;
    BlendError::IntersectionFailed(cell, SewPartner::Edge(x), why)
}

/// Merges the continuation of the edge `x` back into the piece of it (after the splits of C1, the edge may be split at
/// a corner of another blend and that piece may have gone with a strip) that shares a vertex with the continuation,
/// where nothing else meets them at that vertex. The curves of the lanes of the piece are continued over the grown
/// range ([`GeometricAlgorithmsCurve::continued_pcurve`]): a fitted one holds only over the piece.
///
/// # Errors
/// [`IntersectionError::NotConverged`] if the curve of a lane has to be fitted over the grown range and cannot.
fn merge_extension(
    world: &mut World,
    x: EdgeId,
    splits: &[EdgePieces],
    extension: EdgeId,
    t0: f64,
    t1: f64,
) -> Result<(), IntersectionError> {
    let found = world.edge(extension).vertices().find_map(|v| {
        v.edges()
            .map(|e| e.id())
            .find(|&e| e != extension && is_piece_of(splits, x, e))
            .map(|e| (v.id(), e))
    });
    let Some((v, piece)) = found else {
        return Ok(());
    };
    if world.vertex(v).edges().count() != 2 {
        return Ok(());
    }
    let edge = world.edge(piece);
    let at_start = edge.start().map(|s| s.id()) == Some(v);
    let (far, grown, held) = if at_start {
        (t0, (t0, edge.t1()), edge.t1())
    } else {
        (t1, (edge.t0(), t1), edge.t0())
    };
    let mut tol = edge.tolerance().max(world.edge(extension).tolerance());
    let mut pcurves = Vec::with_capacity(edge.lanes().count());
    for lane in edge.lanes() {
        let (pcurve, deviation) =
            edge.curve()
                .continued_pcurve(lane.face().surface(), lane.pcurve(), grown, held, tol)?;
        tol = tol.max(deviation);
        pcurves.push(pcurve);
    }
    world.merge_edges_at(v, piece, far, pcurves, tol);
    Ok(())
}
