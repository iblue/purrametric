//! The band of faces along a chain of their edges ([`crate::OperationsWorld::split_band`]): the faces are split along
//! the curve at a distance from the chain, measured across their surface along the geodesics that leave the chain
//! perpendicularly, and the pieces between the chain and that curve are the band. A Lip or a Groove moves the band
//! along its normal; splitting faces along a curve at a distance from some of their edges is not particular to them.
//!
//! 1. **Regions.** The faces given are grouped into regions: faces joined across an edge between two of them whose
//!    surfaces are one surface (equal values, so one parameter plane in which the distance is measured). The boundary
//!    of a region is its loops without the edges between two of its faces; an edge between two faces given on
//!    different surfaces is part of the boundary of both regions, which the band does not cross.
//! 2. **Chains.** Every chosen edge bounds exactly one of the faces. With propagation it continues along the boundary
//!    of its region, at each end, through every vertex where the next boundary edge joins it tangentially
//!    ([`FaceAlgorithmsVertexRef::joint`]) and bounds one of the faces as well. A chain is a maximal run of such edges
//!    along a boundary; a run around a whole loop is closed.
//! 3. **New vertices**, by the table of new vertices of a moved edge that Extend Surface has
//!    ([`crate::extend::moved_end`]), into the face by the width:
//!
//! | What joins the chain at a vertex | The boundary of the band there | The new vertex |
//! |---|---|---|
//! | a chain edge that continues it smoothly | the offsets of both join | the end of the geodesic that leaves the vertex perpendicularly |
//! | a chain edge at an angle | the offsets of both meet: a mitre | the point at the distance from both |
//! | an edge not chosen, at an angle | the curve of that edge: the edge itself at a convex corner of the region, its continuation beyond the vertex at a reflex one | the point of that curve at the distance from the chain |
//! | an edge not chosen, at a convex corner, that ends nearer to the chain than the distance | that edge and the boundary of the region beyond it, up to the first edge that reaches the distance | the point of the boundary at the distance from the chain |
//! | an edge not chosen that continues it smoothly | the perpendicular geodesic from the vertex: a square end | its end |
//! | nothing: a ring edge | the offset closes | none |
//!
//! 4. **New curves**: per chain edge its offset between the new vertices at its ends ([`Offsets::curve`], exact for a
//!    line or a circle of the parameter plane), per end the piece of the continuation of the edge not chosen or the
//!    geodesic.
//! 5. **Checks**, in the parameter plane of the region, each new curve against the boundary of its region, the edges
//!    between its faces and the other new curves, three-valued within the sum of the tolerances:
//!
//! | Relation | Result |
//! |---|---|
//! | apart, but at its ends where they were built to lie on an edge or at a vertex | it is imprinted |
//! | it lies on whole edges of the faces, and those cover it | those edges bound the band, nothing is imprinted there |
//! | it crosses an edge between two faces of its region | the edge is split there, the curve passes into the face beyond |
//! | it crosses or touches the boundary, or lies on a part of an edge, or the boundary beyond an end of the chain comes to a chosen edge before it reaches the distance | [`BandError::TooWide`] with the chain edge and the edge it meets |
//! | it reaches an edge between two faces on different surfaces | [`BandError::LeavesSurface`] with that edge |
//! | two new curves of different chains cross | both are cut there, at a new point; the bands are united (6.) |
//! | an end inside the faces of a new curve lies on a new curve of another chain away from its ends | that curve is cut there |
//! | two new curves of one chain meet away from a point both end at, or two new curves touch or overlap | [`BandError::TooWide`] with both chain edges |
//!
//! 6. **Imprinting.** The new vertices split the edges they lie on, the new edges are imprinted into their faces
//!    ([`crate::OperationsWorld::imprint_face`]). The band of a chain is every piece reached from the faces at the
//!    chain across edges between two faces of a region that bound no band of that chain, and **the band is the union
//!    of the bands of the chains**: the part of the faces within the distance of any chain. A new edge with the band
//!    on both sides lies inside the band of another chain and bounds nothing: the faces across it are merged again
//!    ([`crate::OperationsWorld::merge_faces_along`]), and with them the edges its vertices split.
//!
//! The world is changed only after every check has passed.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};

use pm_face_algorithms::Containment;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{Contact, CurveIntersection, Foot, OffsetError};
use pm_geometry::{Curve, CurveEval, JointKind, PCurve, PCurveEval, Surface};
use pm_numerics::{
    Box2, Comparison, LINEAR_RESOLUTION, Vec3, compare_exact, compare_parameters, compare_with_tolerance,
    floored_tolerance, larger_tolerance, largest_tolerance, smaller_exact,
};
use pm_topology::{Direction, EdgeId, EdgeRef, FaceId, LaneId, LaneRef, VertexId, World};

use crate::extend::{
    Chosen, Corner, ExtendError, Growths, Lateral, Run, at_vertex, edge_curve, foot_past, leaves_with_distance,
    meets_neighbour, moved_end, ordered,
};
use crate::imprint::{EdgeSplit, ImprintEdge};
use crate::prelude::*;

/// Why a band could not be split off faces. All are failures of the model, not bugs; the world is unchanged by them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BandError {
    /// The chosen edge bounds none of the faces, or two of them.
    EdgeNotOnFaces(EdgeId),
    /// The band of the chain edge (first) reaches the rest of the boundary of its faces otherwise than along whole
    /// edges, at the edge given second, or touches or overlaps a curve of the band of another chain or meets one of
    /// its own chain away from a vertex they share, at the chain edge given second; or, without a
    /// second edge, the distance reaches a centre of curvature of the chain edge on the side of the band or an end of
    /// the surface, or the curve at the distance lies outside the faces. Also where the boundary beyond an end of the
    /// chain does not reach the distance: with the edge at which it turns to the other side of the chain, the edge of
    /// another chain it comes to, or the edge that joins the chain where it comes back to that.
    TooWide(EdgeId, Option<EdgeId>),
    /// The band would cross or reach this edge between two of the faces that lie on different surfaces: the distance
    /// across them is not measured.
    LeavesSurface(EdgeId),
    /// The curve of this edge not chosen, which joins a chain at a reflex corner, ends before the band reaches the
    /// distance on its continuation: a curve whose data end and that has no definition beyond them.
    EndNotFound(EdgeId),
    /// The curve at the distance from this chain edge does not reach the accuracy of its fit, or it could not be
    /// intersected with the edges of its faces.
    OffsetFailed(EdgeId),
}

/// What an edge of the boundary of a band comes from ([`Band::sources`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BandEdge {
    /// The curve at the distance from this chain edge, or an edge of the faces that curve lies on.
    Offset(EdgeId),
    /// An end of the band at this edge not chosen, inside the faces: on the continuation of its curve beyond the
    /// vertex of the chain, or the perpendicular geodesic where it continues the chain smoothly.
    End(EdgeId),
}

/// A band split off faces ([`crate::OperationsWorld::split_band`]).
///
/// Invariant: `faces` are faces of the world, ascending; `chain` are their edges at the chain, ascending; `sources`
/// holds, ascending by edge, every edge of the boundary of the band inside the faces given or on their boundary that
/// is neither a chain edge nor a piece of an edge not chosen at an end. Established by
/// [`crate::OperationsWorld::split_band`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Band {
    /// The faces of the band: the pieces of the faces given between the chains and their offsets.
    pub faces: Vec<FaceId>,
    /// The edges of the chains, chosen and propagated.
    pub chain: Vec<EdgeId>,
    /// Per edge of the boundary of the band that is no chain edge and no piece of an edge not chosen, what it comes
    /// from.
    pub sources: Vec<(EdgeId, BandEdge)>,
}

/// The regions of the faces given: per face the number of its region and the surface of the region.
struct Regions<'w> {
    of: BTreeMap<FaceId, usize>,
    surfaces: Vec<&'w Surface>,
}

impl<'w> Regions<'w> {
    /// The faces `faces` grouped into regions (see the module): faces across an edge between two of them with equal
    /// surfaces are one region.
    ///
    /// # Cost
    /// O(lanes of the faces) with a comparison of surfaces per edge between two of them.
    fn new(world: &'w World, faces: &[FaceId]) -> Regions<'w> {
        let index: BTreeMap<FaceId, usize> = faces.iter().enumerate().map(|(k, &f)| (f, k)).collect();
        let mut parent: Vec<usize> = (0..faces.len()).collect();
        fn root(parent: &mut [usize], mut k: usize) -> usize {
            while parent[k] != k {
                parent[k] = parent[parent[k]];
                k = parent[k];
            }
            k
        }
        for &face in faces {
            for lane in world.face(face).lanes() {
                let Some(other) = lane.partner().map(|p| p.face()) else {
                    continue;
                };
                let Some(&k) = index.get(&other.id()) else {
                    continue;
                };
                if world.face(face).surface() == other.surface() {
                    let (a, b) = (root(&mut parent, index[&face]), root(&mut parent, k));
                    parent[a] = b;
                }
            }
        }
        let mut number: BTreeMap<usize, usize> = BTreeMap::new();
        let mut of = BTreeMap::new();
        let mut surfaces = Vec::new();
        for (k, &face) in faces.iter().enumerate() {
            let r = root(&mut parent, k);
            let next = number.len();
            let region = *number.entry(r).or_insert(next);
            if region == surfaces.len() {
                surfaces.push(world.face(face).surface());
            }
            of.insert(face, region);
        }
        Regions { of, surfaces }
    }

    /// Whether `edge` lies between two faces of one region (or twice in one face): no boundary of it.
    fn internal(&self, edge: EdgeRef<'_>) -> bool {
        let mut regions = edge.lanes().map(|lane| self.of.get(&lane.face().id()));
        match (regions.next(), regions.next(), regions.next()) {
            (Some(Some(a)), Some(Some(b)), None) => a == b,
            _ => false,
        }
    }

    /// Whether `edge` lies between two faces given in different regions.
    fn parting(&self, edge: EdgeRef<'_>) -> bool {
        let mut regions = edge.lanes().map(|lane| self.of.get(&lane.face().id()));
        match (regions.next(), regions.next(), regions.next()) {
            (Some(Some(a)), Some(Some(b)), None) => a != b,
            _ => false,
        }
    }

    /// The lanes of `edge` in the faces given.
    fn lanes_of<'e>(&self, edge: EdgeRef<'e>) -> Vec<LaneRef<'e>> {
        edge.lanes()
            .filter(|lane| self.of.contains_key(&lane.face().id()))
            .collect()
    }

    /// The boundary lane of the region of `lane`, a boundary lane, that follows it: around the vertex at its end
    /// through the faces of the region, across every edge between two of them.
    fn next<'e>(&self, lane: LaneRef<'e>) -> LaneRef<'e> {
        let mut next = lane.next();
        let around = lane.end_vertex().map_or(1, |v| v.edges().count());
        for _ in 0..=around {
            if !self.internal(next.edge()) {
                return next;
            }
            next = next.partner().expect("an edge between two faces has two lanes").next();
        }
        panic!("a vertex on the boundary of a region has a boundary lane that leaves it");
    }

    /// The boundary lane of the region of `lane`, a boundary lane, that comes before it ([`Regions::next`]).
    fn previous<'e>(&self, lane: LaneRef<'e>) -> LaneRef<'e> {
        let mut previous = lane.previous();
        let around = lane.start_vertex().map_or(1, |v| v.edges().count());
        for _ in 0..=around {
            if !self.internal(previous.edge()) {
                return previous;
            }
            previous = previous
                .partner()
                .expect("an edge between two faces has two lanes")
                .previous();
        }
        panic!("a vertex on the boundary of a region has a boundary lane that arrives at it");
    }
}

/// Whether the run through `arriving` goes on tangentially through `leaving`, which starts where it ends.
fn tangent(arriving: LaneRef<'_>, leaving: LaneRef<'_>) -> bool {
    arriving.end_vertex().is_some_and(|vertex| {
        vertex.joint(
            (arriving.edge(), arriving.direction()),
            (leaving.edge(), leaving.direction()),
        ) == JointKind::Tangent
    })
}

/// A chain: its lanes in the order of the boundary, and whether it runs around a whole loop.
struct Chain<'w> {
    lanes: Vec<LaneRef<'w>>,
    closed: bool,
}

/// The chains of `edges` on the faces of `regions` (see the module), each from its first lane along the boundary, in
/// the order of the lanes of their first lanes.
///
/// # Errors
/// [`BandError::EdgeNotOnFaces`] for a chosen edge that bounds none of the faces or two.
///
/// # Cost
/// Per chosen edge a walk along the boundary with a joint per vertex while it propagates.
fn chains<'w>(
    world: &'w World,
    regions: &Regions<'_>,
    edges: &[EdgeId],
    propagate: bool,
) -> Result<Vec<Chain<'w>>, BandError> {
    let single = |edge: EdgeRef<'w>| match regions.lanes_of(edge)[..] {
        [lane] => Some(lane),
        _ => None,
    };
    let mut on: BTreeSet<LaneId> = BTreeSet::new();
    let mut chosen: Vec<LaneRef<'w>> = Vec::with_capacity(edges.len());
    for &edge in edges {
        let lane = single(world.edge(edge)).ok_or(BandError::EdgeNotOnFaces(edge))?;
        if on.insert(lane.id()) {
            chosen.push(lane);
        }
    }
    if propagate {
        for &start in &chosen {
            let mut at = start;
            loop {
                let next = regions.next(at);
                if on.contains(&next.id()) || single(next.edge()).is_none() || !tangent(at, next) {
                    break;
                }
                on.insert(next.id());
                at = next;
            }
            let mut at = start;
            loop {
                let previous = regions.previous(at);
                if on.contains(&previous.id()) || single(previous.edge()).is_none() || !tangent(previous, at) {
                    break;
                }
                on.insert(previous.id());
                at = previous;
            }
        }
    }
    let mut lanes: Vec<LaneRef<'w>> = on.iter().map(|&l| world.lane(l)).collect();
    lanes.sort_by_key(|lane| lane.id());
    let mut taken: BTreeSet<LaneId> = BTreeSet::new();
    let mut found = Vec::new();
    for lane in lanes {
        if taken.contains(&lane.id()) {
            continue;
        }
        // Back to the first lane of its run, or once around a closed one.
        let mut first = lane;
        let mut closed = false;
        loop {
            let previous = regions.previous(first);
            if !on.contains(&previous.id()) {
                break;
            }
            if previous.id() == lane.id() {
                closed = true;
                break;
            }
            first = previous;
        }
        let mut run = vec![first];
        taken.insert(first.id());
        loop {
            let next = regions.next(run[run.len() - 1]);
            if !on.contains(&next.id()) || taken.contains(&next.id()) {
                break;
            }
            taken.insert(next.id());
            run.push(next);
        }
        found.push(Chain { lanes: run, closed });
    }
    Ok(found)
}

/// A point of the boundary of a band before it exists.
#[derive(Clone, Copy, Debug)]
enum PlannedPoint {
    /// A vertex of the world.
    Kept(VertexId),
    /// A new vertex at a point, splitting the edge it lies on at its parameter there, if any.
    At { point: Vec3, on: Option<(EdgeId, f64)> },
}

impl PlannedPoint {
    /// Whether it is a new point inside the faces, on no edge.
    fn inside(&self) -> bool {
        matches!(self, PlannedPoint::At { on: None, .. })
    }
}

/// A curve of the boundary of a band before its edges exist.
struct PlannedCurve {
    /// The chain edge whose band it bounds, for its failures.
    chain: EdgeId,
    /// The number of the chain whose band it bounds, in the order of the chains of the plan.
    of: usize,
    source: BandEdge,
    region: usize,
    curve: Curve,
    range: (f64, f64),
    /// Its curve in the parameter plane of the region, in the parameter of `curve`.
    pcurve: PCurve,
    tol: f64,
    /// The planned points at the start and the end of the range; none for a ring.
    ends: Option<[usize; 2]>,
    /// The edges of the faces it lies on, in its order, where it lies on whole edges.
    on_edges: Vec<EdgeId>,
    /// The places where it crosses edges between two faces of its region: its parameter and the planned point.
    cuts: Vec<(f64, usize)>,
}

impl PlannedCurve {
    /// The box of the curve in the parameter plane.
    fn uv_box(&self) -> Box2 {
        self.pcurve.bounding_box(self.range.0, self.range.1)
    }
}

/// Everything the band changes, read from the world before it is changed.
struct Plan {
    points: Vec<PlannedPoint>,
    curves: Vec<PlannedCurve>,
    /// Per curve its pieces between its ends and cuts ([`pieces_of`]).
    pieces: Vec<Vec<Piece>>,
    /// Per chain its edges in their order: its band starts from the faces at them.
    chains: Vec<Vec<EdgeId>>,
    /// Per face given its region.
    regions: BTreeMap<FaceId, usize>,
}

/// The failure of a band at the chain edge `chain` for the failure `error` of the table of new vertices or of a
/// point at a distance from it.
fn band_failure(chain: EdgeId, error: ExtendError) -> BandError {
    match error {
        ExtendError::EdgeEnds(edge) => BandError::EndNotFound(edge),
        ExtendError::NotConverged(_) => BandError::OffsetFailed(chain),
        ExtendError::SidesDoNotMeet(edge) if edge != chain => BandError::TooWide(chain, Some(edge)),
        ExtendError::SidesDoNotMeet(_)
        | ExtendError::SurfaceEnds(..)
        | ExtendError::CrossesItself(_)
        | ExtendError::NotBoundary(_) => BandError::TooWide(chain, None),
        ExtendError::TargetNotReached(_) | ExtendError::CornerNotBuilt(_) => {
            unreachable!("a band moves edges across their faces, and adds no face beside them")
        }
    }
}

/// The distance in the parameter plane of `surface` at `curve`, a curve on it over `range`, that moves no point by
/// more than `tol` in space: the smaller of the changes of u and of v that cover it at the middle of the curve.
fn parameter_tolerance(surface: &Surface, pcurve: &PCurve, range: (f64, f64), tol: f64) -> f64 {
    let reach = surface.parameter_reach([pcurve.eval((range.0 + range.1) / 2.0)], tol);
    smaller_exact(
        reach.x,
        reach.y,
        "two changes of parameters, the smaller of which holds in both directions",
    )
}

/// See [`crate::OperationsWorld::split_band`].
pub(crate) fn split_band(
    world: &mut World,
    faces: &[FaceId],
    edges: &[EdgeId],
    propagate: bool,
    width: f64,
) -> Result<Band, BandError> {
    assert!(
        width.is_finite()
            && compare_exact(width, 0.0, "a width as given, checked as the precondition") == Ordering::Greater,
        "a band has a positive width, got {width}"
    );
    assert!(!edges.is_empty(), "a band runs along at least one edge");
    assert!(
        faces
            .windows(2)
            .all(|pair| world.face(pair[0]).body().id() == world.face(pair[1]).body().id()),
        "the faces of a band are faces of one body"
    );
    let plan = planned(world, faces, edges, propagate, width)?;
    // The bands of several chains are told apart only once the faces are split: with an error the world is what it
    // was.
    let before = world.clone();
    let done = applied(world, plan);
    if done.is_err() {
        *world = before;
    }
    done
}

/// The plan of the band: its chains, points, curves and the pieces of the curves in the faces (see the module).
fn planned(world: &World, faces: &[FaceId], edges: &[EdgeId], propagate: bool, width: f64) -> Result<Plan, BandError> {
    let regions = Regions::new(world, faces);
    let chains = chains(world, &regions, edges, propagate)?;
    let mut points: Vec<PlannedPoint> = Vec::new();
    let mut kept: BTreeMap<VertexId, usize> = BTreeMap::new();
    let mut keep = |points: &mut Vec<PlannedPoint>, vertex: VertexId| {
        *kept.entry(vertex).or_insert_with(|| {
            points.push(PlannedPoint::Kept(vertex));
            points.len() - 1
        })
    };
    let mut curves: Vec<PlannedCurve> = Vec::new();
    let mut growths = Growths::default();
    let grows = |_: EdgeRef<'_>| false;
    let taken: BTreeMap<LaneId, usize> = chains
        .iter()
        .enumerate()
        .flat_map(|(k, chain)| chain.lanes.iter().map(move |lane| (lane.id(), k)))
        .collect();
    for (of, chain) in chains.iter().enumerate() {
        let n = chain.lanes.len();
        let region = regions.of[&chain.lanes[0].face().id()];
        let runs: Vec<Run<'_>> = chain.lanes.iter().map(|&lane| Run::of(lane)).collect();
        let chosen: Vec<Chosen<'_>> = runs
            .iter()
            .map(|&run| Chosen::new(run, -width).map_err(|error| band_failure(run.lane.edge().id(), error)))
            .collect::<Result<_, _>>()?;
        // The corners before every lane of the chain and after its last: per corner what becomes of it, the lanes
        // beside it and the planned point there.
        let count = if chain.closed { n } else { n + 1 };
        let mut corners: Vec<(Corner, Option<usize>)> = Vec::with_capacity(count);
        for k in 0..count {
            let (before, after) = match (k, chain.closed) {
                (0, false) => (Run::of(regions.previous(chain.lanes[0])), runs[0]),
                (k, false) if k == n => (runs[n - 1], Run::of(regions.next(chain.lanes[n - 1]))),
                (k, _) => (runs[(k + n - 1) % n], runs[k % n]),
            };
            let picked = [
                (k > 0 || chain.closed).then(|| &chosen[(k + n - 1) % n]),
                (k < n || chain.closed).then(|| &chosen[k % n]),
            ];
            let at_chain = picked[0]
                .or(picked[1])
                .expect("a corner of a chain has a chain lane")
                .run;
            let chain_edge = at_chain.lane.edge().id();
            let vertex = before.lane.end_vertex().map(|v| v.id());
            let moved = moved_end([&before, &after], picked, -width, &grows, &mut growths);
            let end = match picked {
                [Some(chosen), None] => Some((chosen, 1)),
                [None, Some(chosen)] => Some((chosen, 0)),
                [Some(_), Some(_)] | [None, None] => None,
            };
            let (corner, on) = match end {
                Some(end) => open_end(&regions, end, moved, (of, region), &taken)?,
                None => (moved.map_err(|error| band_failure(chain_edge, error))?, None),
            };
            let point = match (&corner, on) {
                (Corner::Kept, _) => None,
                (Corner::Moved { point, .. }, None) => {
                    points.push(PlannedPoint::At {
                        point: *point,
                        on: None,
                    });
                    Some(points.len() - 1)
                }
                (Corner::Moved { .. }, Some(EndOn::Vertex(v))) => Some(keep(&mut points, v)),
                (Corner::Moved { point, .. }, Some(EndOn::Edge(edge, s))) => {
                    points.push(PlannedPoint::At {
                        point: *point,
                        on: Some((edge, s)),
                    });
                    Some(points.len() - 1)
                }
                (Corner::Moved { point, .. }, Some(EndOn::Beyond(curve, from_vertex))) => {
                    points.push(PlannedPoint::At {
                        point: *point,
                        on: None,
                    });
                    let index = points.len() - 1;
                    let from = keep(&mut points, vertex.expect("a corner that moves has a vertex"));
                    curves.push(PlannedCurve {
                        ends: Some(if from_vertex { [from, index] } else { [index, from] }),
                        ..*curve
                    });
                    Some(index)
                }
                (Corner::Joined { point, by, .. }, _) => {
                    let Lateral::Path { path, range, deviation } = by else {
                        unreachable!("no edge grows along itself at a band");
                    };
                    let beside = if picked[0].is_some() { after } else { before };
                    let surface = at_chain.surface();
                    let (curve, t0, t1, along, pcurve) = edge_curve(surface, path.clone(), *range);
                    points.push(PlannedPoint::At {
                        point: *point,
                        on: None,
                    });
                    let index = points.len() - 1;
                    let from = keep(&mut points, vertex.expect("a square end starts at a vertex"));
                    curves.push(PlannedCurve {
                        chain: chain_edge,
                        of,
                        source: BandEdge::End(beside.lane.edge().id()),
                        region,
                        curve,
                        range: (t0, t1),
                        pcurve,
                        tol: floored_tolerance(*deviation),
                        ends: Some(match along {
                            Direction::Along => [from, index],
                            Direction::Against => [index, from],
                        }),
                        on_edges: Vec::new(),
                        cuts: Vec::new(),
                    });
                    Some(index)
                }
            };
            corners.push((corner, point));
        }
        // Per chain lane its offset between the corners at its ends.
        for (k, chosen) in chosen.iter().enumerate() {
            let (entering, leaving) = (&corners[k], &corners[(k + 1) % count]);
            let run = &chosen.run;
            let foot = |corner: &Corner, end: usize| match corner {
                Corner::Kept => Foot {
                    t: run.at(end),
                    distance: chosen.signed,
                },
                Corner::Moved { exit, entry, .. } => Foot {
                    t: if end == 0 { *entry } else { *exit },
                    distance: chosen.signed,
                },
                Corner::Joined { at, .. } => *at,
            };
            let feet = [foot(&entering.0, 0), foot(&leaving.0, 1)];
            let ring = matches!(entering.0, Corner::Kept) && matches!(leaving.0, Corner::Kept);
            let (from, to, ends) = match run.lane.direction() {
                Direction::Along => (feet[0], feet[1], [entering.1, leaving.1]),
                Direction::Against => (feet[1], feet[0], [leaving.1, entering.1]),
            };
            let chain_edge = run.lane.edge().id();
            if compare_parameters(from.t, to.t) != Comparison::Less {
                return Err(BandError::TooWide(chain_edge, None));
            }
            let (moved, deviation) = chosen
                .offsets
                .curve(from, to, ring)
                .map_err(|error| offset_failure(chain_edge, error))?;
            let (curve, t0, t1, along, pcurve) = edge_curve(run.surface(), moved, (from.t, to.t));
            let ends = match (ring, ends) {
                (true, _) => None,
                (false, [Some(a), Some(b)]) => Some(match along {
                    Direction::Along => [a, b],
                    Direction::Against => [b, a],
                }),
                (false, _) => unreachable!("an open offset has a planned point at each end"),
            };
            curves.push(PlannedCurve {
                chain: chain_edge,
                of,
                source: BandEdge::Offset(chain_edge),
                region,
                curve,
                range: (t0, t1),
                pcurve,
                tol: floored_tolerance(larger_tolerance(run.lane.edge().tolerance(), deviation)),
                ends,
                on_edges: Vec::new(),
                cuts: Vec::new(),
            });
        }
    }
    checked(world, &regions, &mut points, &mut curves)?;
    let pieces = curves
        .iter()
        .map(|curve| pieces_of(world, &regions, curve))
        .collect::<Result<Vec<_>, _>>()?;
    Ok(Plan {
        points,
        curves,
        pieces,
        chains: chains
            .iter()
            .map(|c| c.lanes.iter().map(|lane| lane.edge().id()).collect())
            .collect(),
        regions: regions.of,
    })
}

/// The failure of a band at the chain edge `chain` for the failure `error` of its offset.
fn offset_failure(chain: EdgeId, error: OffsetError) -> BandError {
    match error {
        OffsetError::NotConverged => BandError::OffsetFailed(chain),
        OffsetError::SurfaceEnds(_) | OffsetError::NotRegular => BandError::TooWide(chain, None),
    }
}

/// Where the end of a band lies on the boundary of its region at an open end of its chain ([`open_end`]).
///
/// # Cost
/// The planned curve of an end beyond the vertex is boxed: one allocation per such end, the other ends a few words.
enum EndOn {
    /// At a vertex of the boundary.
    Vertex(VertexId),
    /// On this edge of the boundary, at this parameter.
    Edge(EdgeId, f64),
    /// On the continuation of the curve of the edge that joins the chain beyond the vertex of the chain, a reflex
    /// corner: the planned curve from the vertex of the chain to the end (its ends not yet set), and whether it runs
    /// from that vertex.
    Beyond(Box<PlannedCurve>, bool),
}

/// Where a parameter of the curve of a boundary lane lies against the lane, followed from its near end, at the chain,
/// to its far one ([`place_on`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Place {
    /// On the continuation of the curve beyond the near end.
    Before,
    /// At the near end.
    Near,
    /// Between the ends.
    On,
    /// At the far end.
    Far,
    /// On the continuation of the curve beyond the far end.
    Past,
}

/// The place of the parameter `s` of the curve of `lane` against the lane, whose end `near` (0 its start, 1 its end, in
/// the direction of travel) is the near one; an end within the resolution of parameters.
fn place_on(lane: &Run<'_>, near: usize, s: f64) -> Place {
    let (here, far) = (lane.at(near), lane.at(1 - near));
    let rising = compare_exact(here, far, "the two ends of an edge as stored, apart") == Ordering::Less;
    // Whether a parameter that is not within the resolution of another lies on the side of the far end of the edge.
    let towards_far = |c: Comparison| matches!((c, rising), (Comparison::Greater, true) | (Comparison::Less, false));
    match (compare_parameters(s, here), compare_parameters(s, far)) {
        (Comparison::Within, _) => Place::Near,
        (_, Comparison::Within) => Place::Far,
        (from_here, _) if !towards_far(from_here) => Place::Before,
        (_, from_far) if towards_far(from_far) => Place::Past,
        _ => Place::On,
    }
}

/// The vertex at the end `end` (0 the start, 1 the end, in the direction of travel) of a lane that follows another one
/// on the boundary of a region or comes before one: such a lane has a vertex at both ends.
fn vertex_of(lane: &Run<'_>, end: usize) -> VertexId {
    let vertex = if end == 0 {
        lane.lane.start_vertex()
    } else {
        lane.lane.end_vertex()
    };
    vertex
        .expect("an edge with a vertex at one end has one at the other")
        .id()
}

/// The corner at an open end of a chain, the end `end` of its last lane `chosen`, and for one that moves where its
/// point lies on the boundary of the region ([`EndOn`]). `moved` is the corner that the table of new vertices gives
/// for the edge that joins the chain there ([`moved_end`]), `of` the number of the chain in `region`, `taken` the lanes
/// of every chain with its number.
///
/// # Algorithm
/// 1. A corner on the edge that joins the chain, or on its continuation beyond the vertex of the chain (a reflex
///    corner), is the end, and so is a square end.
/// 2. Where that edge leaves the chain with the distance and ends nearer than it, the boundary of the region is
///    followed from there, edge by edge, with the foot of the vertex reached on the chosen lane or its continuation
///    ([`foot_past`]): the end is the point at the distance on the first edge that has one between its ends
///    ([`meets_neighbour`]). Every edge followed starts nearer to the chain than the distance.
/// 3. The band has the edges followed on its boundary. That the curve at the distance passes the boundary between its
///    ends is checked with every other curve ([`checked`]): a point of a later edge, behind a place where the boundary
///    is at the distance already, fails there.
///
/// # Errors
/// [`BandError::TooWide`] with the edge where the end lies at the vertex of the chain, where the boundary turns to the
/// other side of the chain, or where it comes to a chosen edge of another chain, and with the edge that joins the chain
/// where the boundary comes back to the chain itself; [`BandError::EndNotFound`] where the curve of the edge
/// that joins the chain at a reflex corner has no curve in the parameter plane beyond the vertex;
/// [`BandError::OffsetFailed`] where an edge followed reaches the distance and the point is not found;
/// the failures of `moved`.
///
/// # Cost
/// O(1) for a point on the edge that joins the chain; beyond it the curve of the continuation in the parameter plane;
/// per edge followed two point problems of a few geodesics per step of Newton.
fn open_end<'w>(
    regions: &Regions<'_>,
    (chosen, end): (&Chosen<'w>, usize),
    moved: Result<Corner, ExtendError>,
    (of, region): (usize, usize),
    taken: &BTreeMap<LaneId, usize>,
) -> Result<(Corner, Option<EndOn>), BandError> {
    let chain_edge = chosen.run.lane.edge().id();
    let too_wide = |lane: &Run<'_>| BandError::TooWide(chain_edge, Some(lane.lane.edge().id()));
    let beside = |lane: LaneRef<'w>| {
        Run::of(if end == 1 {
            regions.next(lane)
        } else {
            regions.previous(lane)
        })
    };
    // The boundary leaves the chain at its end `end`, and every lane on the way at the same end.
    let near = 1 - end;
    let corner = |place: f64, s: f64, point: Vec3| match end {
        1 => Corner::Moved {
            exit: place,
            entry: s,
            point,
        },
        _ => Corner::Moved {
            exit: s,
            entry: place,
            point,
        },
    };
    let mut lane = beside(chosen.run.lane);
    let joins = lane.lane.edge().id();
    match moved {
        Ok(Corner::Moved { exit, entry, point }) => {
            let s = if end == 1 { entry } else { exit };
            let on = match place_on(&lane, near, s) {
                Place::Near => return Err(too_wide(&lane)),
                Place::On => Some(EndOn::Edge(joins, s)),
                Place::Far => Some(EndOn::Vertex(vertex_of(&lane, end))),
                Place::Before => Some(continued(regions, &lane, near, s, (chain_edge, of), region)?),
                Place::Past => None,
            };
            if on.is_some() {
                return Ok((Corner::Moved { exit, entry, point }, on));
            }
        }
        Ok(other) => return Ok((other, None)),
        // The curve of the edge does not reach the distance, or its data end before.
        Err(ExtendError::SidesDoNotMeet(edge) | ExtendError::EdgeEnds(edge))
            if edge == joins && leaves_with_distance(chosen, end, &lane, near) => {}
        Err(error) => return Err(band_failure(chain_edge, error)),
    }
    let mut foot = at_vertex(chosen, end);
    loop {
        foot = foot_past(chosen, foot, &lane, near).map_err(|_| too_wide(&lane))?;
        match compare_with_tolerance(foot.distance.abs(), chosen.signed.abs(), LINEAR_RESOLUTION) {
            Comparison::Less => {}
            Comparison::Within => {
                let vertex = vertex_of(&lane, end);
                let point = lane.lane.edge().curve().eval(lane.at(end));
                return Ok((corner(foot.t, lane.at(end), point), Some(EndOn::Vertex(vertex))));
            }
            Comparison::Greater => return Err(BandError::OffsetFailed(chain_edge)),
        }
        lane = beside(lane.lane);
        match taken.get(&lane.lane.id()) {
            None => {}
            Some(&back) if back == of => return Err(BandError::TooWide(chain_edge, Some(joins))),
            Some(_) => return Err(too_wide(&lane)),
        }
        let (place, s, point) = match meets_neighbour(chosen, foot, &lane, near) {
            Ok(found) => found,
            // Neither the edge nor its curve beyond it reaches the distance.
            Err(ExtendError::SidesDoNotMeet(_) | ExtendError::EdgeEnds(_)) => continue,
            Err(error) => return Err(band_failure(chain_edge, error)),
        };
        let on = match place_on(&lane, near, s) {
            Place::Near => EndOn::Vertex(vertex_of(&lane, near)),
            Place::On => EndOn::Edge(lane.lane.edge().id(), s),
            Place::Far => EndOn::Vertex(vertex_of(&lane, end)),
            // The boundary comes back to the chain along the edge, or goes on nearer than the distance.
            Place::Before | Place::Past => continue,
        };
        return Ok((corner(place, s, point), Some(on)));
    }
}

/// The end of the band of the chain edge `chain` (the edge and the number of its chain) in `region` on the continuation
/// of the curve of `other`, the boundary lane that joins the chain with its end `near`, at the parameter `s` beyond that
/// end ([`EndOn::Beyond`]).
///
/// # Errors
/// [`BandError::EndNotFound`] where the curve of the edge has no curve in the parameter plane beyond the vertex.
///
/// # Cost
/// The curve of the continuation in the parameter plane.
fn continued(
    regions: &Regions<'_>,
    other: &Run<'_>,
    near: usize,
    s: f64,
    chain: (EdgeId, usize),
    region: usize,
) -> Result<EndOn, BandError> {
    let edge = other.lane.edge();
    let here = other.at(near);
    let (lo, hi) = ordered(here, s);
    let (pcurve, deviation) = edge
        .curve()
        .continued_pcurve(
            regions.surfaces[region],
            other.lane.pcurve(),
            (lo, hi),
            here,
            edge.tolerance(),
        )
        .map_err(|_| BandError::EndNotFound(edge.id()))?;
    let from_vertex = compare_exact(here, s, "the vertex of the chain and the end, apart") == Ordering::Less;
    Ok(EndOn::Beyond(
        Box::new(PlannedCurve {
            chain: chain.0,
            of: chain.1,
            source: BandEdge::End(edge.id()),
            region,
            curve: edge.curve().clone(),
            range: (lo, hi),
            pcurve,
            tol: floored_tolerance(larger_tolerance(edge.tolerance(), deviation)),
            ends: None,
            on_edges: Vec::new(),
            cuts: Vec::new(),
        }),
        from_vertex,
    ))
}

/// The end of a curve that its point at the parameter `t` lies at: 0 its start, 1 its end, where that point lies
/// within `tol_uv` of the point of the end in the parameter plane of the region; none elsewhere and for a ring. `t` is
/// the parameter of a meeting found within `tol_uv` ([`GeometricAlgorithmsPCurve::intersect_pcurve`]), which places
/// the meeting no closer than that: a curve built to end on an edge meets it at its end within that tolerance, not
/// within the parameter resolution. The start is asked first, for a curve not longer than the tolerance.
///
/// # Cost
/// Three evaluations of the curve.
fn end_at(curve: &PlannedCurve, t: f64, tol_uv: f64) -> Option<usize> {
    curve.ends?;
    let at = curve.pcurve.eval(t);
    [curve.range.0, curve.range.1]
        .into_iter()
        .position(|end| at.coincides(curve.pcurve.eval(end), tol_uv))
}

/// Whether the planned point `point` may lie on `edge`, as it was built: a vertex on every edge at it, a new vertex
/// on the edge it splits.
fn may_touch(world: &World, point: &PlannedPoint, edge: EdgeId) -> bool {
    match point {
        PlannedPoint::Kept(vertex) => world.vertex(*vertex).edges().any(|e| e.id() == edge),
        PlannedPoint::At { on: Some((on, _)), .. } => *on == edge,
        PlannedPoint::At { on: None, .. } => false,
    }
}

/// Whether the overlap `[s0, s1]` of a curve with the edge `edge` covers the edge from end to end.
fn covers_edge(edge: EdgeRef<'_>, s0: f64, s1: f64) -> bool {
    let at = |s: f64, t: f64| compare_parameters(s, t) == Comparison::Within;
    (at(s0, edge.t0()) && at(s1, edge.t1())) || (at(s0, edge.t1()) && at(s1, edge.t0()))
}

/// The vertex of `edge` at its parameter `s`, one of its ends.
fn vertex_at(edge: EdgeRef<'_>, s: f64) -> Option<VertexId> {
    let end = match compare_parameters(s, edge.t0()) {
        Comparison::Within => edge.start(),
        Comparison::Less | Comparison::Greater => edge.end(),
    };
    end.map(|v| v.id())
}

/// The checks of the module on the planned curves `curves` with their points `points`: the curves on whole edges get
/// those edges ([`PlannedCurve::on_edges`]) and the vertices at their ends, the crossings of edges between two faces
/// of a region and of the curves of other chains their cuts ([`PlannedCurve::cuts`]) with new points.
///
/// # Errors
/// [`BandError::TooWide`], [`BandError::LeavesSurface`] by the table of the module; [`BandError::OffsetFailed`] where
/// an intersection fails.
///
/// # Cost
/// Per curve the boxes of the lanes of its region, and an intersection in the parameter plane per lane whose box
/// meets its box; per pair of curves of a region whose boxes meet one intersection.
fn checked(
    world: &World,
    regions: &Regions<'_>,
    points: &mut Vec<PlannedPoint>,
    curves: &mut [PlannedCurve],
) -> Result<(), BandError> {
    // Per region its boundary lanes and one lane of every edge between two of its faces.
    let count = regions.surfaces.len();
    let mut lanes: Vec<Vec<LaneRef<'_>>> = vec![Vec::new(); count];
    let mut seen: BTreeSet<EdgeId> = BTreeSet::new();
    for (&face, &region) in &regions.of {
        for lane in world.face(face).lanes() {
            if regions.internal(lane.edge()) && !seen.insert(lane.edge().id()) {
                continue;
            }
            lanes[region].push(lane);
        }
    }
    // Each curve against the edges of its region, with the tolerance in the parameter plane of each meeting.
    let mut met: Vec<Vec<(LaneRef<'_>, CurveIntersection, f64)>> = Vec::with_capacity(curves.len());
    for curve in curves.iter() {
        let surface = regions.surfaces[curve.region];
        let own = curve.uv_box();
        let mut found = Vec::new();
        for &lane in &lanes[curve.region] {
            let edge = lane.edge();
            let tol = larger_tolerance(curve.tol + edge.tolerance(), LINEAR_RESOLUTION);
            let tol_uv = parameter_tolerance(surface, &curve.pcurve, curve.range, tol);
            if !own.expanded(tol_uv).intersects(&lane.uv_box()) {
                continue;
            }
            let crossing = curve
                .pcurve
                .intersect_pcurve(
                    lane.pcurve(),
                    curve.range.0,
                    curve.range.1,
                    edge.t0(),
                    edge.t1(),
                    tol_uv,
                )
                .map_err(|_| BandError::OffsetFailed(curve.chain))?;
            if !crossing.points.is_empty() || !crossing.overlaps.is_empty() {
                found.push((lane, crossing, tol_uv));
            }
        }
        met.push(found);
    }
    // A curve that lies on edges lies on whole edges that cover it; its ends are their vertices.
    for (curve, found) in curves.iter_mut().zip(&met) {
        let mut overlaps: Vec<(f64, f64, f64, f64, EdgeRef<'_>)> = Vec::new();
        for (lane, crossing, _) in found {
            let edge = lane.edge();
            for overlap in &crossing.overlaps {
                if regions.parting(edge) {
                    return Err(BandError::LeavesSurface(edge.id()));
                }
                if !covers_edge(edge, overlap.s0, overlap.s1) {
                    return Err(BandError::TooWide(curve.chain, Some(edge.id())));
                }
                overlaps.push((overlap.t0, overlap.t1, overlap.s0, overlap.s1, edge));
            }
        }
        if overlaps.is_empty() {
            continue;
        }
        overlaps.sort_by(|a, b| compare_exact(a.0, b.0, "the starts of sections apart on one curve"));
        let first = overlaps[0];
        let last = overlaps[overlaps.len() - 1];
        let gap = overlaps
            .windows(2)
            .find(|pair| compare_parameters(pair[0].1, pair[1].0) != Comparison::Within);
        let whole = compare_parameters(first.0, curve.range.0) == Comparison::Within
            && compare_parameters(last.1, curve.range.1) == Comparison::Within;
        if let Some(pair) = gap {
            return Err(BandError::TooWide(curve.chain, Some(pair[1].4.id())));
        }
        if !whole {
            return Err(BandError::TooWide(curve.chain, Some(first.4.id())));
        }
        if let Some(ends) = curve.ends {
            for (end, (edge, s)) in [(first.4, first.2), (last.4, last.3)].into_iter().enumerate() {
                let vertex = vertex_at(edge, s).ok_or(BandError::TooWide(curve.chain, Some(edge.id())))?;
                match points[ends[end]] {
                    PlannedPoint::Kept(other) if other != vertex => {
                        return Err(BandError::TooWide(curve.chain, Some(edge.id())));
                    }
                    PlannedPoint::Kept(_) | PlannedPoint::At { .. } => points[ends[end]] = PlannedPoint::Kept(vertex),
                }
            }
        }
        curve.on_edges = overlaps.iter().map(|o| o.4.id()).collect();
    }
    // Every other contact with an edge is at an end where the curve was built to lie on it, or a crossing of an edge
    // between two faces of the region.
    for (curve, found) in curves.iter_mut().zip(&met) {
        if !curve.on_edges.is_empty() {
            continue;
        }
        for &(lane, ref crossing, tol_uv) in found {
            let edge = lane.edge();
            let too_wide = BandError::TooWide(curve.chain, Some(edge.id()));
            // A point of the band inside the faces that lies on an edge between two faces of the region splits it
            // there, or is its vertex at an end of it.
            let on_edge =
                |s: f64, point: Vec3| match (compare_parameters(s, edge.t0()), compare_parameters(s, edge.t1())) {
                    (Comparison::Within, _) | (_, Comparison::Within) => vertex_at(edge, s).map(PlannedPoint::Kept),
                    _ => Some(PlannedPoint::At {
                        point,
                        on: Some((edge.id(), s)),
                    }),
                };
            for point in &crossing.points {
                let planned = end_at(curve, point.t, tol_uv)
                    .zip(curve.ends)
                    .map(|(end, ends)| ends[end]);
                match planned {
                    Some(p) if may_touch(world, &points[p], edge.id()) => continue,
                    Some(p) if regions.internal(edge) && points[p].inside() => {
                        let PlannedPoint::At { point: at, .. } = points[p] else {
                            unreachable!("matched as a new point");
                        };
                        points[p] = on_edge(point.s, at).ok_or(too_wide)?;
                        continue;
                    }
                    None if regions.internal(edge) && point.contact == Contact::Transversal => {
                        points.push(on_edge(point.s, edge.curve().eval(point.s)).ok_or(too_wide)?);
                        curve.cuts.push((point.t, points.len() - 1));
                        continue;
                    }
                    Some(_) | None => {}
                }
                return Err(match regions.parting(edge) {
                    true => BandError::LeavesSurface(edge.id()),
                    false => too_wide,
                });
            }
        }
        curve
            .cuts
            .sort_by(|a, b| compare_exact(a.0, b.0, "parameters of crossings apart on one curve"));
    }
    // Two curves meet at a point both end at; curves of different chains are cut where they cross, or where one ends
    // on the other.
    let mut cuts: Vec<(usize, f64, usize)> = Vec::new();
    for i in 0..curves.len() {
        for j in i + 1..curves.len() {
            let (a, b) = (&curves[i], &curves[j]);
            if a.region != b.region || !a.on_edges.is_empty() || !b.on_edges.is_empty() {
                continue;
            }
            let surface = regions.surfaces[a.region];
            let tol = larger_tolerance(a.tol + b.tol, LINEAR_RESOLUTION);
            let tol_uv = parameter_tolerance(surface, &a.pcurve, a.range, tol);
            if !a.uv_box().expanded(tol_uv).intersects(&b.uv_box()) {
                continue;
            }
            let meeting = a
                .pcurve
                .intersect_pcurve(&b.pcurve, a.range.0, a.range.1, b.range.0, b.range.1, tol_uv)
                .map_err(|_| BandError::OffsetFailed(a.chain))?;
            let meets = BandError::TooWide(a.chain, Some(b.chain));
            if !meeting.overlaps.is_empty() {
                return Err(meets);
            }
            let other_chain = a.of != b.of;
            let point_at = |curve: &PlannedCurve, t: f64| end_at(curve, t, tol_uv).zip(curve.ends).map(|(e, p)| p[e]);
            for point in &meeting.points {
                match (point_at(a, point.t), point_at(b, point.s)) {
                    (Some(pa), Some(pb)) if pa == pb => {}
                    (Some(pa), None) if other_chain && points[pa].inside() => cuts.push((j, point.s, pa)),
                    (None, Some(pb)) if other_chain && points[pb].inside() => cuts.push((i, point.t, pb)),
                    (None, None) if other_chain && point.contact == Contact::Transversal => {
                        points.push(PlannedPoint::At {
                            point: a.curve.eval(point.t),
                            on: None,
                        });
                        cuts.push((i, point.t, points.len() - 1));
                        cuts.push((j, point.s, points.len() - 1));
                    }
                    (Some(_) | None, Some(_) | None) => return Err(meets),
                }
            }
        }
    }
    for (curve, t, point) in cuts {
        curves[curve].cuts.push((t, point));
    }
    // A point where a curve of another chain is met at the end of two of its own curves is found once per curve.
    for curve in curves.iter_mut() {
        curve
            .cuts
            .sort_by(|a, b| compare_exact(a.0, b.0, "parameters of crossings apart on one curve"));
        curve.cuts.dedup_by_key(|cut| cut.1);
    }
    Ok(())
}

/// A piece of a planned curve between its ends and cuts: its range, the planned points at its ends (none for a ring
/// without cuts) and the face of its region it lies in.
struct Piece {
    range: (f64, f64),
    ends: Option<[usize; 2]>,
    face: FaceId,
}

/// The pieces of `curve` between its ends and its cuts, each in the face of its region that holds its middle; none
/// for a curve on edges. A ring with cuts runs from its first cut once around.
///
/// # Errors
/// [`BandError::TooWide`] with the chain edge where the middle of a piece lies in no face of the region.
///
/// # Cost
/// Per piece the classification of a point against the faces of the region.
fn pieces_of(world: &World, regions: &Regions<'_>, curve: &PlannedCurve) -> Result<Vec<Piece>, BandError> {
    if !curve.on_edges.is_empty() {
        return Ok(Vec::new());
    }
    let (lo, hi) = curve.range;
    let mut places: Vec<(f64, Option<usize>)> = Vec::with_capacity(curve.cuts.len() + 2);
    match curve.ends {
        Some([start, end]) => {
            places.push((lo, Some(start)));
            places.extend(curve.cuts.iter().map(|&(t, p)| (t, Some(p))));
            places.push((hi, Some(end)));
        }
        None if curve.cuts.is_empty() => places.extend([(lo, None), (hi, None)]),
        None => {
            places.extend(curve.cuts.iter().map(|&(t, p)| (t, Some(p))));
            let (t, p) = curve.cuts[0];
            places.push((t + (hi - lo), Some(p)));
        }
    }
    let faces: Vec<FaceId> = regions
        .of
        .iter()
        .filter(|&(_, &region)| region == curve.region)
        .map(|(&face, _)| face)
        .collect();
    places
        .windows(2)
        .map(|pair| {
            let middle = curve.pcurve.eval((pair[0].0 + pair[1].0) / 2.0);
            let face = faces
                .iter()
                .copied()
                .find(|&face| matches!(world.face(face).classify(middle), Containment::Inside))
                .ok_or(BandError::TooWide(curve.chain, None))?;
            Ok(Piece {
                range: (pair[0].0, pair[1].0),
                ends: pair[0].1.zip(pair[1].1).map(|(a, b)| [a, b]),
                face,
            })
        })
        .collect()
}

/// Applies the plan of a band: the new vertices, the splits of the edges they lie on, the new edges imprinted into
/// their faces, and the faces of the band, the union of the bands of the chains; the faces across a new edge with the
/// band on both sides merged again ([`crate::OperationsWorld::merge_faces_along`]).
///
/// # Errors
/// [`BandError::TooWide`] with the chain edge of a new edge that does not bound the band of its chain (a band of
/// another chain cut it off from its chain), and a chain edge of that other band if there is one; the world is then
/// left as it happens to be.
///
/// # Cost
/// The splits of the edges; per face with new edges [`crate::OperationsWorld::imprint_face`]; per chain a walk over
/// the pieces of its band; the merges of the faces across the new edges inside the band.
fn applied(world: &mut World, plan: Plan) -> Result<Band, BandError> {
    // The tolerance of every new vertex: of the curves that end at it and of the edge it lies on.
    let mut tols: Vec<f64> = vec![LINEAR_RESOLUTION; plan.points.len()];
    let position = |point: &PlannedPoint, world: &World| match point {
        PlannedPoint::Kept(vertex) => world.vertex(*vertex).point(),
        PlannedPoint::At { point, .. } => *point,
    };
    for (curve, pieces) in plan.curves.iter().zip(&plan.pieces) {
        for piece in pieces {
            let Some(ends) = piece.ends else { continue };
            for (k, t) in [piece.range.0, piece.range.1].into_iter().enumerate() {
                let miss = curve.curve.eval(t).dist(position(&plan.points[ends[k]], world));
                tols[ends[k]] = larger_tolerance(tols[ends[k]], miss + curve.tol);
            }
        }
    }
    let mut splits: Vec<EdgeSplit> = Vec::new();
    let mut vertices: Vec<VertexId> = Vec::with_capacity(plan.points.len());
    for (k, point) in plan.points.iter().enumerate() {
        match *point {
            PlannedPoint::Kept(vertex) => vertices.push(vertex),
            PlannedPoint::At { point, on } => {
                let tol = match on {
                    Some((edge, s)) => {
                        let edge = world.edge(edge);
                        largest_tolerance([tols[k], edge.tolerance() + edge.curve().eval(s).dist(point)])
                    }
                    None => tols[k],
                };
                let vertex = world.add_vertex(point, Some(floored_tolerance(tol)), None);
                if let Some((edge, t)) = on {
                    splits.push(EdgeSplit { edge, t, vertex });
                }
                vertices.push(vertex);
            }
        }
    }
    world.split_edges(&splits);
    let mut sources: Vec<(EdgeId, BandEdge)> = Vec::new();
    // The new edges, each with the chain edge and the number of the chain whose band it bounds.
    let mut made: Vec<(EdgeId, EdgeId, usize)> = Vec::new();
    let mut on_face: BTreeMap<FaceId, Vec<ImprintEdge>> = BTreeMap::new();
    for (curve, pieces) in plan.curves.iter().zip(&plan.pieces) {
        sources.extend(curve.on_edges.iter().map(|&edge| (edge, curve.source)));
        for piece in pieces {
            let [start, end] = piece
                .ends
                .map_or([None, None], |[a, b]| [Some(vertices[a]), Some(vertices[b])]);
            let edge = world.add_edge(
                curve.curve.clone(),
                piece.range.0,
                piece.range.1,
                start,
                end,
                Some(curve.tol),
                None,
            );
            sources.push((edge, curve.source));
            made.push((edge, curve.chain, curve.of));
            on_face.entry(piece.face).or_default().push(ImprintEdge {
                edge,
                pcurve: curve.pcurve.clone(),
            });
        }
    }
    // The pieces of the faces of the regions, each with its region.
    let mut region_of: BTreeMap<FaceId, usize> = plan.regions.clone();
    for (face, edges) in on_face {
        let region = plan.regions[&face];
        for piece in world.imprint_face(face, &edges) {
            region_of.insert(piece, region);
        }
    }
    // Per chain the edges that bound its band: its new edges and the edges its curves lie on.
    let mut bounding: Vec<BTreeSet<EdgeId>> = vec![BTreeSet::new(); plan.chains.len()];
    for &(edge, _, of) in &made {
        bounding[of].insert(edge);
    }
    for curve in &plan.curves {
        bounding[curve.of].extend(curve.on_edges.iter().copied());
    }
    // Per chain its band: the pieces at its edges, and every piece reached from them across an edge between two
    // pieces of one region that bounds no band of that chain. The bands of two chains may share pieces.
    let mut bands: Vec<BTreeSet<FaceId>> = vec![BTreeSet::new(); plan.chains.len()];
    for (k, chain) in plan.chains.iter().enumerate() {
        let mut stack: Vec<FaceId> = chain
            .iter()
            .flat_map(|&edge| world.edge(edge).faces().map(|f| f.id()).collect::<Vec<_>>())
            .filter(|face| region_of.contains_key(face))
            .collect();
        while let Some(face) = stack.pop() {
            if !bands[k].insert(face) {
                continue;
            }
            let region = region_of[&face];
            for lane in world.face(face).lanes() {
                if bounding[k].contains(&lane.edge().id()) {
                    continue;
                }
                if let Some(beyond) = lane.partner().map(|p| p.face().id())
                    && region_of.get(&beyond) == Some(&region)
                {
                    stack.push(beyond);
                }
            }
        }
    }
    // Every new edge bounds the band of its chain: one that does not was cut off from its chain by another band.
    for &(edge, chain_edge, k) in &made {
        let faces: Vec<FaceId> = world.edge(edge).faces().map(|f| f.id()).collect();
        if !faces.iter().any(|face| bands[k].contains(face)) {
            let other = faces
                .iter()
                .find_map(|face| bands.iter().position(|band| band.contains(face)))
                .map(|o| plan.chains[o][0]);
            return Err(BandError::TooWide(chain_edge, other));
        }
    }
    // The band is the union of the bands of the chains; a new edge with it on both sides bounds nothing.
    let band: BTreeSet<FaceId> = bands.into_iter().flatten().collect();
    let inside = |world: &World, edge: EdgeId| {
        let faces: Vec<FaceId> = world.edge(edge).faces().map(|f| f.id()).collect();
        matches!(faces[..], [a, b] if band.contains(&a) && band.contains(&b))
    };
    let inner: Vec<EdgeId> = made
        .iter()
        .map(|&(edge, _, _)| edge)
        .filter(|&edge| inside(world, edge))
        .collect();
    world.merge_faces_along(&inner);
    sources.retain(|&(edge, _)| world.edges().try_get(edge).is_some() && !inside(world, edge));
    sources.sort_by_key(|&(edge, _)| edge);
    let mut chain: Vec<EdgeId> = plan.chains.into_iter().flatten().collect();
    chain.sort_unstable();
    Ok(Band {
        faces: band
            .into_iter()
            .filter(|&face| world.faces().try_get(face).is_some())
            .collect(),
        chain,
        sources,
    })
}

#[cfg(test)]
mod tests {
    use pm_geometry::{Line, Line2};
    use pm_numerics::{Vec2, parameter_resolution_at};

    use super::*;
    use crate::tests::{rectangle, sheet};

    /// The planned curve along the line of the parameter plane from (0, 0) to (10, 0), in arc length, with ends unless
    /// it is a ring.
    fn straight(world: &mut World, ring: bool) -> PlannedCurve {
        let body = sheet(world, &[rectangle(10.0, 10.0)]);
        let chain = world.body(body).edges().next().expect("an edge").id();
        PlannedCurve {
            chain,
            of: 0,
            source: BandEdge::Offset(chain),
            region: 0,
            curve: Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
            range: (0.0, 10.0),
            pcurve: PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.0))),
            tol: LINEAR_RESOLUTION,
            ends: (!ring).then_some([0, 1]),
            on_edges: Vec::new(),
            cuts: Vec::new(),
        }
    }

    #[test]
    fn a_meeting_lies_at_an_end_of_a_curve_within_its_tolerance() {
        let mut world = World::new();
        let curve = straight(&mut world, false);
        let tol_uv = LINEAR_RESOLUTION;
        // The general case: a meeting at the parameters of the ends, and one between them.
        assert_eq!(end_at(&curve, 0.0, tol_uv), Some(0));
        assert_eq!(end_at(&curve, 10.0, tol_uv), Some(1));
        assert_eq!(end_at(&curve, 5.0, tol_uv), None);
        // A meeting found within the tolerance, farther from the end than the parameter resolution, lies at it.
        let off = tol_uv / 2.0;
        assert!(
            off > 1e3 * parameter_resolution_at(10.0),
            "beyond the parameter resolution"
        );
        assert_eq!(end_at(&curve, 10.0 - off, tol_uv), Some(1));
        assert_eq!(end_at(&curve, off, tol_uv), Some(0));
        // Beyond the tolerance it does not.
        assert_eq!(end_at(&curve, 10.0 - 2.0 * tol_uv, tol_uv), None);
        // A ring has no ends.
        let ring = straight(&mut world, true);
        assert_eq!(end_at(&ring, 0.0, tol_uv), None);
    }
}
