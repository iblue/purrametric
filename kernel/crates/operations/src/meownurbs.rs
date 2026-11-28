//! The meowNURBS fill as an operation of the world ([`crate::OperationsWorld::meow_fill`]): a sheet body of one face
//! on the fairest NURBS surface through a closed boundary of edges and curves, meeting the faces beside its edges
//! with the continuity asked for per piece. The surface is solved by [`pm_geometric_algorithms::meow_fill`]; this
//! module orders the boundary into chains, finds the faces beside, and builds the sheet.
//!
//! | Step | What |
//! |---|---|
//! | 1 Pieces | every edge with its curve, range, ends and its lane where it bounds one face; every curve with its ends |
//! | 2 Slivers | gaps between the chosen edges along the boundary of their body, too short to pick, are taken in |
//! | 3 Chains | the pieces joined at their ends (a common vertex, or points within their tolerances) |
//! | 4 Closing | one open chain is closed by a line between its ends; one or two closed chains are filled |
//! | 5 Direction | every chain runs against the lane of its first edge that bounds one face (the fill continues it) |
//! | 6 Plane | a planar chain whose faces beside the plane keeps the continuity of, without guides, is a planar face |
//! | 7 The fill | the surface by meowNURBS, then per piece its curve on the surface, and the sheet |
//!
//! The world is changed only at step 6 or 7, and a fill that is no valid face is removed again.
//!
//! This module is a port of an earlier implementation, to be brought to the rules of this kernel.

#![cfg_attr(
    dylint_lib = "float_comparison",
    allow(
        float_comparison,
        reason = "ported fill, to be brought to the three-valued comparisons"
    )
)]

use std::cmp::Ordering;

use pm_analysis::ContinuityLevel;
use pm_analysis::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{
    FillEdge, GuideCurve, Guides, MeowBeside, MeowContinuity, MeowEdge, MeowFailure, MeowSource as SolverSource,
};
use pm_geometry::{Curve, CurveEval, Line, PCurve, PCurveEval, Surface, SurfaceEval};
use pm_naming::Name;
use pm_numerics::{LINEAR_RESOLUTION, Vec3, compare_exact};
use pm_topology::{BodyId, BodyKind, Direction, EdgeId, FaceId, Facing, LaneSpec, LoopSpec, VertexId, World};

use crate::planar::{AgainstCurve, BoundaryCurve, PlanarCell, PlanarError, PlanarSide, planar_faces};

/// The strength of the guides where none is given: about half of the way to a guide that runs along the middle of
/// the fill.
pub const MEOW_STRENGTH_DEFAULT: f64 = 0.5;

/// A piece of the boundary of a meowNURBS fill and the continuity asked for along it.
#[derive(Clone, Debug, PartialEq)]
pub struct MeowPiece {
    /// What the piece is.
    pub source: MeowSource,
    /// The continuity with the face beside the piece. Above G0 only where the piece is a boundary edge of a sheet
    /// (an edge with one face); elsewhere it is met in position only.
    pub continuity: ContinuityLevel,
}

/// What a piece of the boundary of a meowNURBS fill is.
#[derive(Clone, Debug, PartialEq)]
pub enum MeowSource {
    /// An edge of a body, with the name of what it is taken from.
    Edge {
        /// The edge.
        edge: EdgeId,
        /// The name the new edge is made of and an error names.
        source: Name,
    },
    /// A curve, e.g. of a sketch.
    Curve(BoundaryCurve),
}

/// A guide of a meowNURBS fill: a range of a curve the fill is drawn toward.
///
/// Invariant: t0 < t1, both finite. Established by the caller.
#[derive(Clone, Debug, PartialEq)]
pub struct MeowGuide {
    /// The curve.
    pub curve: Curve,
    /// Start of the range.
    pub t0: f64,
    /// End of the range.
    pub t1: f64,
}

/// What [`crate::OperationsWorld::meow_fill`] asks a name for.
#[derive(Clone, Copy, Debug)]
pub enum MeowCell<'a> {
    /// The sheet.
    Body,
    /// The face, by the sources of its boundary, sorted, each once.
    Face(&'a [Name]),
    /// The edge made of a source.
    Edge(&'a Name),
}

/// Why a meowNURBS fill is not built.
#[derive(Clone, Debug, PartialEq)]
pub enum MeowError {
    /// An end of the piece of this source joins no other piece: the boundary does not close.
    NotClosed(Name),
    /// More than two pieces end at one point: their sources, sorted.
    NotAChain(Vec<Name>),
    /// The pieces form more than two closed chains.
    TooManyChains,
    /// The surface could not be built.
    Fill(MeowFailure),
}

/// Boundary edges between two of a fill's edges belong to its chain when together they are shorter than this share
/// of its edges' length: too short to see or pick with the chain in view (a cut running out tangent to a rim ends a
/// little short of the rim's vertex there, and leaves such an edge between the two).
const SLIVER_REL: f64 = 1e-3;
/// A boundary counts as planar within this share of its size.
const PLANAR_REL: f64 = 1e-7;
/// The faces beside a planar boundary keep the plane's tangency where their normals lie within this angle (rad) of
/// its normal.
const SAME_ANGLE: f64 = 2e-3;
/// Points per piece at which a boundary is checked against its plane and at which a face's normal is compared.
const PLANE_SAMPLES: usize = 16;
const NORMAL_SAMPLES: usize = 4;
/// A tolerant edge or vertex of the fill lies this many times the measured gap from the fill: room for what the
/// measurement between its samples misses.
const GAP_MARGIN: f64 = 1.5;

/// An end of a piece: its point, its vertex where it is an edge's, and how far it may lie from where it is.
#[derive(Clone, Copy, Debug)]
struct End {
    point: Vec3,
    vertex: Option<VertexId>,
    tol: f64,
}

impl End {
    /// Whether two ends are the same: one vertex, or points within the sum of their tolerances.
    fn joins(&self, other: &End) -> bool {
        match (self.vertex, other.vertex) {
            (Some(a), Some(b)) => a == b,
            _ => self.point.dist(other.point) <= self.tol + other.tol,
        }
    }
}

/// A piece of the boundary as the fill takes it.
#[derive(Clone, Debug)]
struct Part {
    curve: Curve,
    t0: f64,
    t1: f64,
    tol: f64,
    source: Name,
    continuity: MeowContinuity,
    /// The start and the end along the curve.
    ends: [End; 2],
    /// The edge, where the piece is one, and its lane where it bounds exactly one face.
    edge: Option<EdgeId>,
    lane: Option<(FaceId, Direction, PCurve)>,
}

/// A chain: its parts in order, each with whether it runs along its curve.
type Chain = Vec<(usize, bool)>;

/// See [`crate::OperationsWorld::meow_fill`].
pub(crate) fn meow_fill(
    world: &mut World,
    pieces: &[MeowPiece],
    guides: &[MeowGuide],
    strength: f64,
    mut name: impl FnMut(MeowCell<'_>) -> Name,
) -> Result<BodyId, MeowError> {
    assert!(!pieces.is_empty(), "a meowNURBS fill is bounded by at least one piece");
    let mut parts: Vec<Part> = pieces.iter().map(|piece| part_of(world, piece)).collect();
    with_slivers(world, &mut parts);
    let chains = chains_of(&mut parts)?;
    let chains = match chains.len() {
        1 | 2 => chains,
        _ => return Err(MeowError::TooManyChains),
    };
    let chains: Vec<Chain> = chains.into_iter().map(|chain| directed(&parts, chain)).collect();
    let chains = oriented(&parts, chains);
    let guides: Vec<GuideCurve> = guides
        .iter()
        .map(|g| GuideCurve {
            curve: g.curve.clone(),
            t0: g.t0,
            t1: g.t1,
        })
        .collect();
    let guided = Guides {
        curves: &guides,
        strength,
    };
    if chains.len() == 1
        && !guided.any()
        && let Some(sheet) = planar(world, &parts, &chains[0], &mut name)?
    {
        return Ok(sheet);
    }
    // The solver's source: one edge per part, with its face beside.
    let mut faces: Vec<FaceId> = Vec::new();
    let src = SolverSource {
        edges: parts
            .iter()
            .map(|part| MeowEdge {
                curve: part.curve.clone(),
                t0: part.t0,
                t1: part.t1,
                beside: part.lane.as_ref().map(|(face, direction, pcurve)| {
                    let index = faces.iter().position(|f| f == face).unwrap_or_else(|| {
                        faces.push(*face);
                        faces.len() - 1
                    });
                    let f = world.face(*face);
                    MeowBeside {
                        face: index,
                        surface: f.surface().clone(),
                        outward: f.facing() == Facing::Outward,
                        pcurve: pcurve.clone(),
                        along: *direction == Direction::Along,
                    }
                }),
            })
            .collect(),
    };
    let loops: Vec<Vec<FillEdge>> = chains
        .iter()
        .map(|chain| {
            chain
                .iter()
                .map(|&(part, forward)| FillEdge {
                    edge: part,
                    forward,
                    continuity: if parts[part].lane.is_some() {
                        parts[part].continuity
                    } else {
                        MeowContinuity::G0
                    },
                    joins: true,
                })
                .collect()
        })
        .collect();
    let fill = pm_geometric_algorithms::meow_fill(&src, &loops, &guided).map_err(MeowError::Fill)?;
    built(world, &parts, &chains, fill, &mut name)
}

/// The part of a piece.
fn part_of(world: &World, piece: &MeowPiece) -> Part {
    let continuity = match piece.continuity {
        ContinuityLevel::G0 => MeowContinuity::G0,
        ContinuityLevel::G1 => MeowContinuity::G1,
        ContinuityLevel::G2 => MeowContinuity::G2,
        ContinuityLevel::G3 => MeowContinuity::G3,
    };
    match &piece.source {
        MeowSource::Edge { edge, source } => edge_part(world, *edge, source.clone(), continuity),
        MeowSource::Curve(c) => {
            let end = |t: f64| End {
                point: c.curve.eval(t),
                vertex: None,
                tol: c.tol,
            };
            Part {
                curve: c.curve.clone(),
                t0: c.t0,
                t1: c.t1,
                tol: c.tol,
                source: c.source.clone(),
                continuity,
                ends: [end(c.t0), end(c.t1)],
                edge: None,
                lane: None,
            }
        }
    }
}

/// The part of an edge of the world.
fn edge_part(world: &World, edge: EdgeId, source: Name, continuity: MeowContinuity) -> Part {
    let e = world.edge(edge);
    let end = |vertex: Option<pm_topology::VertexRef<'_>>, t: f64| match vertex {
        Some(v) => End {
            point: v.point(),
            vertex: Some(v.id()),
            tol: v.tolerance(),
        },
        None => End {
            point: e.curve().eval(t),
            vertex: None,
            tol: e.tolerance(),
        },
    };
    let mut lanes = e.lanes();
    let lane = match (lanes.next(), lanes.next()) {
        (Some(lane), None) => Some((lane.face().id(), lane.direction(), lane.pcurve().clone())),
        _ => None,
    };
    Part {
        curve: e.curve().clone(),
        t0: e.t0(),
        t1: e.t1(),
        tol: e.tolerance(),
        source,
        continuity,
        ends: [end(e.start(), e.t0()), end(e.end(), e.t1())],
        edge: Some(edge),
        lane,
    }
}

/// Takes in the gaps between the chosen edges that are too short to pick, closed along the boundary of their body:
/// from each loose end (a vertex one of the parts ends at alone) the shortest way over boundary edges not among them
/// to another loose end, within [`SLIVER_REL`] of the parts' length. An edge taken in asks for the lesser continuity
/// of the two parts whose ends its way joins.
fn with_slivers(world: &World, parts: &mut Vec<Part>) {
    let count_at = |parts: &[Part], v: VertexId| -> (usize, Option<usize>) {
        parts.iter().enumerate().fold((0, None), |(n, at), (i, p)| {
            let k = p.ends.iter().filter(|e| e.vertex == Some(v)).count();
            (n + k, if k > 0 { Some(i) } else { at })
        })
    };
    let loose: Vec<VertexId> = parts
        .iter()
        .flat_map(|p| p.ends.iter().filter_map(|e| e.vertex))
        .filter(|&v| count_at(parts, v).0 == 1)
        .collect();
    if loose.is_empty() {
        return;
    }
    let length = |p: &Part| p.curve.length(p.t0, p.t1).unwrap_or(0.0);
    let reach = SLIVER_REL * parts.iter().map(length).sum::<f64>();
    let chosen: Vec<EdgeId> = parts.iter().filter_map(|p| p.edge).collect();
    let mut bodies: Vec<BodyId> = chosen
        .iter()
        .filter_map(|&e| world.edge(e).lanes().next().map(|lane| lane.face().body().id()))
        .collect();
    bodies.sort_unstable();
    bodies.dedup();
    let mut free: Vec<(EdgeId, f64)> = Vec::new();
    for &b in &bodies {
        for e in world.body(b).edges() {
            let id = e.id();
            if e.lanes().count() == 1 && !chosen.contains(&id) && !free.iter().any(|f| f.0 == id) {
                let l = e.curve().length(e.t0(), e.t1()).unwrap_or(f64::INFINITY);
                if l <= reach {
                    free.push((id, l));
                }
            }
        }
    }
    for v in loose {
        let (1, Some(from)) = count_at(parts, v) else { continue };
        // the ways from v, the shortest grown first
        let mut ways: Vec<(f64, VertexId, Vec<EdgeId>)> = vec![(0.0, v, Vec::new())];
        while let Some(i) = (0..ways.len()).min_by(|&a, &b| ways[a].0.total_cmp(&ways[b].0)) {
            let (len, at, way) = ways.swap_remove(i);
            if at != v {
                match count_at(parts, at) {
                    (0, _) => {}
                    (1, Some(to)) => {
                        let continuity = parts[from].continuity.min(parts[to].continuity);
                        for &e in &way {
                            let source = world
                                .edge(e)
                                .name()
                                .cloned()
                                .unwrap_or_else(|| parts[from].source.clone());
                            parts.push(edge_part(world, e, source, continuity));
                        }
                        break;
                    }
                    // (the chain passes there: no way on)
                    _ => continue,
                }
            }
            for &(e, l) in &free {
                let edge = world.edge(e);
                let (s, t) = (edge.start().map(|x| x.id()), edge.end().map(|x| x.id()));
                let taken = parts.iter().any(|p| p.edge == Some(e));
                if (s == Some(at) || t == Some(at)) && len + l <= reach && !way.contains(&e) && !taken {
                    let other = if s == Some(at) { t } else { s };
                    if let Some(other) = other {
                        ways.push((len + l, other, way.iter().copied().chain([e]).collect()));
                    }
                }
            }
        }
    }
}

/// The parts joined into chains at their ends; an open chain is closed by a line between its ends (a part of its
/// own, in position only).
///
/// # Errors
/// [`MeowError::NotAChain`] where more than two ends meet; [`MeowError::NotClosed`] where a chain stays open (two
/// chains of which one is open, or ends that meet without a vertex in common).
fn chains_of(parts: &mut Vec<Part>) -> Result<Vec<Chain>, MeowError> {
    let n = parts.len();
    // per end (2 i + side) the other ends it joins
    let joined = |parts: &[Part], k: usize| -> Vec<usize> {
        (0..2 * parts.len())
            .filter(|&o| o / 2 != k / 2 || (o != k && parts[k / 2].ends.len() == 2 && o / 2 == k / 2))
            .filter(|&o| o != k && parts[k / 2].ends[k % 2].joins(&parts[o / 2].ends[o % 2]))
            .collect()
    };
    for k in 0..2 * n {
        let others = joined(parts, k);
        if others.len() > 1 {
            let mut names: Vec<Name> = std::iter::once(k / 2)
                .chain(others.iter().map(|o| o / 2))
                .map(|i| parts[i].source.clone())
                .collect();
            names.sort();
            names.dedup();
            return Err(MeowError::NotAChain(names));
        }
    }
    let mut used = vec![false; n];
    let mut chains: Vec<(Chain, bool)> = Vec::new();
    for first in 0..n {
        if used[first] {
            continue;
        }
        used[first] = true;
        // grown at its end, then at its start
        let mut chain: std::collections::VecDeque<(usize, bool)> = std::collections::VecDeque::from([(first, true)]);
        let mut closed = false;
        loop {
            let &(last, forward) = chain.back().expect("a chain has its first part");
            let tail = 2 * last + usize::from(forward);
            match joined(parts, tail).first() {
                Some(&o) if o / 2 == chain[0].0 && o % 2 == usize::from(!chain[0].1) => {
                    closed = true;
                    break;
                }
                Some(&o) if !used[o / 2] => {
                    used[o / 2] = true;
                    chain.push_back((o / 2, o % 2 == 0));
                }
                _ => break,
            }
        }
        if !closed {
            loop {
                let (head, forward) = chain[0];
                let start = 2 * head + usize::from(!forward);
                match joined(parts, start).first() {
                    Some(&o) if !used[o / 2] => {
                        used[o / 2] = true;
                        chain.push_front((o / 2, o % 2 == 1));
                    }
                    _ => break,
                }
            }
        }
        chains.push((chain.into_iter().collect(), closed));
    }
    let open: Vec<usize> = (0..chains.len()).filter(|&c| !chains[c].1).collect();
    match (chains.len(), open.as_slice()) {
        (_, []) => Ok(chains.into_iter().map(|c| c.0).collect()),
        (1, [_]) => {
            let chain = &chains[0].0;
            let (&(a, fa), &(b, fb)) = (chain.last().expect("a part"), chain.first().expect("a part"));
            let (p, q) = (parts[a].ends[usize::from(fa)], parts[b].ends[usize::from(!fb)]);
            let len = p.point.dist(q.point);
            if len <= LINEAR_RESOLUTION || len.is_nan() {
                return Err(MeowError::NotClosed(parts[a].source.clone()));
            }
            let source = parts[a].source.clone();
            parts.push(Part {
                curve: Curve::Line(Line::new(p.point, (q.point - p.point) * (1.0 / len))),
                t0: 0.0,
                t1: len,
                tol: LINEAR_RESOLUTION,
                source,
                continuity: MeowContinuity::G0,
                ends: [p, q],
                edge: None,
                lane: None,
            });
            let mut chain = chains.swap_remove(0).0;
            chain.push((parts.len() - 1, true));
            Ok(vec![chain])
        }
        (_, &[c, ..]) => {
            let (part, forward) = chains[c].0[0];
            let _ = forward;
            Err(MeowError::NotClosed(parts[part].source.clone()))
        }
    }
}

/// The chain run against the lane of its first part that bounds one face: the fill continues that face across it.
fn directed(parts: &[Part], chain: Chain) -> Chain {
    let first = chain
        .iter()
        .find_map(|&(part, forward)| parts[part].lane.as_ref().map(|lane| (lane.1, forward)));
    match first {
        Some((direction, forward)) if (direction == Direction::Along) == forward => {
            chain.iter().rev().map(|&(part, forward)| (part, !forward)).collect()
        }
        _ => chain,
    }
}

/// Two chains without lanes turned so that the larger runs counterclockwise and the smaller clockwise about the
/// normal of their points' best plane; a chain with a lane keeps its direction, and the other is turned against it.
fn oriented(parts: &[Part], mut chains: Vec<Chain>) -> Vec<Chain> {
    if chains.len() != 2 {
        return chains;
    }
    let pts: Vec<Vec<Vec3>> = chains.iter().map(|chain| chain_points(parts, chain)).collect();
    let all: Vec<Vec3> = pts.iter().flatten().copied().collect();
    let centre = all.iter().fold(Vec3::ZERO, |s, &p| s + p) * (1.0 / all.len() as f64);
    let area = |pts: &[Vec3]| -> Vec3 {
        (0..pts.len()).fold(Vec3::ZERO, |s, i| {
            s + (pts[i] - centre).cross(pts[(i + 1) % pts.len()] - centre)
        })
    };
    let (a, b) = (area(&pts[0]), area(&pts[1]));
    let fixed = |chain: &Chain| chain.iter().any(|&(part, _)| parts[part].lane.is_some());
    let reverse = |chain: &Chain| -> Chain { chain.iter().rev().map(|&(part, forward)| (part, !forward)).collect() };
    let (outer, inner) = if a.length() >= b.length() { (0, 1) } else { (1, 0) };
    let normal = if fixed(&chains[outer]) || !fixed(&chains[inner]) {
        [a, b][outer]
    } else {
        -[a, b][inner]
    };
    for (k, sign) in [(outer, 1.0), (inner, -1.0)] {
        if !fixed(&chains[k]) && [a, b][k].dot(normal) * sign < 0.0 {
            chains[k] = reverse(&chains[k]);
        }
    }
    chains
}

/// Points along a chain, [`PLANE_SAMPLES`] per part, in its direction.
fn chain_points(parts: &[Part], chain: &Chain) -> Vec<Vec3> {
    chain
        .iter()
        .flat_map(|&(part, forward)| {
            let p = &parts[part];
            (0..PLANE_SAMPLES).map(move |i| {
                let s = i as f64 / PLANE_SAMPLES as f64;
                p.curve.eval(if forward {
                    p.t0 + (p.t1 - p.t0) * s
                } else {
                    p.t1 - (p.t1 - p.t0) * s
                })
            })
        })
        .collect()
}

/// The planar face of a planar chain whose faces beside the plane keeps the continuity asked for (their normals
/// along the plane's, and planes beside from G2 on); `None` where the chain is not such a chain.
fn planar(
    world: &mut World,
    parts: &[Part],
    chain: &Chain,
    name: &mut impl FnMut(MeowCell<'_>) -> Name,
) -> Result<Option<BodyId>, MeowError> {
    let pts = chain_points(parts, chain);
    let centre = pts.iter().fold(Vec3::ZERO, |s, &p| s + p) * (1.0 / pts.len() as f64);
    let normal = (0..pts.len())
        .fold(Vec3::ZERO, |s, i| {
            s + (pts[i] - centre).cross(pts[(i + 1) % pts.len()] - centre)
        })
        .normalized();
    let Some(normal) = normal else { return Ok(None) };
    let size = pts.iter().fold(0.0f64, |m, p| m.max(p.dist(centre)));
    if pts
        .iter()
        .any(|p| (*p - centre).dot(normal).abs() > PLANAR_REL * size.max(1.0))
    {
        return Ok(None);
    }
    let keeps = chain.iter().all(|&(part, _)| {
        let p = &parts[part];
        let Some((face, _, pcurve)) = &p.lane else { return true };
        if p.continuity == MeowContinuity::G0 {
            return true;
        }
        let f = world.face(*face);
        if p.continuity >= MeowContinuity::G2 && !matches!(f.surface(), Surface::Plane(_)) {
            return false;
        }
        (0..=NORMAL_SAMPLES).all(|i| {
            let t = p.t0 + (p.t1 - p.t0) * i as f64 / NORMAL_SAMPLES as f64;
            let uv = pcurve.eval(t);
            let d = f.surface().derivatives(uv.x, uv.y, 1);
            d.at(1, 0)
                .cross(d.at(0, 1))
                .normalized()
                .is_some_and(|n| n.cross(normal).length() <= SAME_ANGLE)
        })
    });
    if !keeps {
        return Ok(None);
    }
    let curves: Vec<BoundaryCurve> = chain
        .iter()
        .map(|&(part, _)| {
            let p = &parts[part];
            BoundaryCurve {
                curve: p.curve.clone(),
                t0: p.t0,
                t1: p.t1,
                tol: p.tol,
                source: p.source.clone(),
            }
        })
        .collect();
    let against = chain.iter().enumerate().find_map(|(k, &(part, _))| {
        parts[part].lane.as_ref().map(|lane| AgainstCurve {
            curve: k,
            direction: lane.1,
        })
    });
    let side = PlanarSide {
        planes: Vec::new(),
        against,
    };
    let sheets = planar_faces(world, side, &[], &curves, |cell| match cell {
        PlanarCell::Body => name(MeowCell::Body),
        PlanarCell::Face(sources) => name(MeowCell::Face(sources)),
        PlanarCell::Edge(source) => name(MeowCell::Edge(source)),
    })
    .map_err(|error| match error {
        PlanarError::NotClosed(source) => MeowError::NotClosed(source),
        PlanarError::NotAChain(sources) => MeowError::NotAChain(sources),
        PlanarError::Crosses(..) | PlanarError::NoArea(_) | PlanarError::NotPlanar(_) => {
            MeowError::Fill(MeowFailure::NoDomain)
        }
    })?;
    Ok(sheets.first().copied())
}

/// The sheet of the fill: a vertex per joint of a chain, an edge per part with its curve on the fill, the lanes in the
/// direction of the chains, and one face facing so that its outer loop runs counterclockwise about its normal (outward
/// where the loop runs counterclockwise in the parameters); removed again where it is no valid face.
fn built(
    world: &mut World,
    parts: &[Part],
    chains: &[Chain],
    fill: pm_geometric_algorithms::MeowFill,
    name: &mut impl FnMut(MeowCell<'_>) -> Name,
) -> Result<BodyId, MeowError> {
    let surface = Surface::Nurbs(std::sync::Arc::new(fill.surface));
    let gap = GAP_MARGIN * fill.deviation;
    // the curves on the fill, per part
    let mut pcurves: Vec<Option<(PCurve, f64)>> = vec![None; parts.len()];
    for chain in chains {
        for &(part, _) in chain {
            let p = &parts[part];
            let closed = chain.len() == 1;
            let laid = p
                .curve
                .pcurve_on(&surface, p.t0, p.t1, closed)
                .map_err(|_| MeowError::Fill(MeowFailure::Surface))?;
            pcurves[part] = Some(laid);
        }
    }
    // (the tolerant edges and vertices the fill needs, within the bound of the world)
    let widest = pcurves
        .iter()
        .flatten()
        .fold(gap, |m, (_, deviation)| m.max(GAP_MARGIN * deviation));
    let bound = world.tolerance_bound();
    if compare_exact(
        widest,
        bound,
        "a tolerance the fill needs against the bound of the model: the bound is the contract",
    ) == Ordering::Greater
    {
        return Err(MeowError::Fill(MeowFailure::OffEdges));
    }
    // the facing: the outer loop counterclockwise in (u, v)
    let outline: Vec<pm_numerics::Vec2> = chains[0]
        .iter()
        .flat_map(|&(part, forward)| {
            let (p, pc) = (&parts[part], &pcurves[part].as_ref().expect("laid").0);
            (0..PLANE_SAMPLES).map(move |i| {
                let s = i as f64 / PLANE_SAMPLES as f64;
                pc.eval(if forward {
                    p.t0 + (p.t1 - p.t0) * s
                } else {
                    p.t1 - (p.t1 - p.t0) * s
                })
            })
        })
        .collect();
    let uv_area: f64 = (0..outline.len())
        .map(|i| outline[i].cross(outline[(i + 1) % outline.len()]))
        .sum();
    let facing = if uv_area >= 0.0 {
        Facing::Outward
    } else {
        Facing::Inward
    };
    let mut sources: Vec<Name> = parts.iter().map(|p| p.source.clone()).collect();
    sources.sort();
    sources.dedup();
    let body = world.add_body(BodyKind::Sheet, name(MeowCell::Body));
    let shell = world.add_shell(body);
    let mut specs = Vec::with_capacity(chains.len());
    for chain in chains {
        let n = chain.len();
        // the vertex at the start of each part of the chain, none for one part that closes on itself without one
        let vertices: Vec<Option<VertexId>> = (0..n)
            .map(|k| {
                let (part, forward) = chain[k];
                let end = parts[part].ends[usize::from(!forward)];
                if n == 1 && end.vertex.is_none() {
                    return None;
                }
                Some(world.add_vertex(end.point, Some(end.tol.max(gap).max(LINEAR_RESOLUTION)), None))
            })
            .collect();
        let mut lanes = Vec::with_capacity(n);
        for k in 0..n {
            let (part, forward) = chain[k];
            let p = &parts[part];
            let (pcurve, deviation) = pcurves[part].clone().expect("laid");
            let (from, to) = (vertices[k], vertices[(k + 1) % n]);
            let (start, end) = if forward { (from, to) } else { (to, from) };
            let tol = p.tol.max(GAP_MARGIN * deviation).max(gap).max(LINEAR_RESOLUTION);
            let edge = world.add_edge(
                p.curve.clone(),
                p.t0,
                p.t1,
                start,
                end,
                Some(tol),
                Some(name(MeowCell::Edge(&p.source))),
            );
            lanes.push(LaneSpec {
                edge,
                direction: if forward { Direction::Along } else { Direction::Against },
                pcurve,
            });
        }
        specs.push(LoopSpec { lanes });
    }
    let face = world.add_face(shell, surface, facing, name(MeowCell::Face(&sources)), None, specs);
    if !world.check_faces(&[face]).is_empty() {
        world.remove_body(body);
        return Err(MeowError::Fill(MeowFailure::Invalid));
    }
    Ok(body)
}
