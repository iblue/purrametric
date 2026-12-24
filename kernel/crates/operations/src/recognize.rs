//! The recognition of the blends of a body that no blend of the kernel built, e.g. one read from a file: every face
//! that the kernel's own blend rebuilds between two of its neighbours is recorded as that blend, as the blend records
//! the faces it builds (`BlendKind::Section` with the sides of its contact lanes, the contact edges of a round
//! smooth), so that the operations that read blends from the body take it out and build it again.
//!
//! **The rule.** A face F is recorded as the blend of the cross section S between the faces A and B if and only if the
//! surfaces of A and B cross in a curve E beside F (the sharp edge that taking F out brings back) and the blend of S
//! along E ([`Surface::blend`]) lies on the surface of F within the tolerance of F's edges, with its contact curves
//! on the lanes of F across A and across B. The candidates come from F:
//!
//! 1. **The band.** The lanes of F fall into runs, each a maximal row of lanes across one face. A candidate is what
//!    reads back as a band: two runs of the one loop of F, with an end between them on both sides, each across a face
//!    that lies across F in that run alone; or the two loops of a ring, each one run.
//! 2. **The section from F.** P_A is the middle of the middle edge of the run across A, P_B the point of the run
//!    across B at which the normal of B meets the normal of A at P_A: the two contact points of one cross section
//!    (where the section through the middle of A ends beyond an end of the run across B, the one through that end). The
//!    centre C is where the normals meet; it lies behind both supports (a convex blend) or in front of both (a concave
//!    one). Its distances from P_A and P_B are the offsets of a chord, their mean the radius of a round. The tangent
//!    planes of A and B at the contact points meet beyond both contact lanes, away from the faces of A and B: the
//!    wedge the section sits in, whose apex X is the point of that line nearest to C. Normals that are parallel or
//!    meet at no point of the run, and tangent planes that meet on a contact lane (a face that lies in the tangent
//!    plane of a neighbour crosses only the other), give no candidate.
//! 3. **Round or chord.** A round is asked where the two distances are one radius, a chord of every section; each only
//!    where the middle of its cross section lies on F. A chord crosses both supports along its contact edges: a
//!    candidate with a contact edge that is smooth, as the body stores it or as a round that passes proves it of its
//!    own contact edges, is no chord.
//! 4. **The section along the band.** The cross section through an end of a contact edge has its centre at that end
//!    moved along the normal of its support by the distance of the centre. It is the measured section there: the
//!    centre lies at the measured distance from the other support, on its normal through the foot of the centre on
//!    its surface. The tangent planes at the two contact points of each such section meet in the apex of its wedge.
//! 5. **The sharp edge.** E is the branch in which the surfaces of A and B cross through their point next to X,
//!    followed over the region that holds F and the apexes of rule 4 with as much room as the farthest apex lies
//!    beyond its contact points, no farther than taking the blend out searches for its sharp edge
//!    (`SHARP_EDGE_REACH` times the larger size). Surfaces that only touch there have no such branch. E is an edge of
//!    the body without F: each support grows beyond its contact lane, away from its face, up to E, and E opens convex
//!    where C lies behind both supports and concave where it lies in front of both. Left and right are those the
//!    blend of that edge takes, the side of C on each support that of its convexity. The part of E beside F is told
//!    by the centres of the cross sections through the points of F: the ball of a blend at a place of its edge has
//!    its centre in the plane normal to the edge there, so each cross section lies where that plane holds its centre,
//!    next to the point of F it goes through.
//! 6. **The rebuild.** The blend of S along that part of E has the two points P_A and P_B on its contact curves, and
//!    lies on F where the surfaces coincide, or, where their definitions do not tell, where every vertex of F and the
//!    middle of every edge of F lie on it and the middle of its cross section through the middle of every edge of F
//!    lies on the surface of F.
//! 7. **One reading, no rings.** A face that passes as a round is a round, since it touches both supports; a chord
//!    counts only where no round passes (a cylinder between two walls is also the chord between the two coaxial cones
//!    that cap it). Two readings of one kind that pass leave the face recorded as none. A chamfer is one reading
//!    over its chain: a chord whose band ends at one edge, beyond which the face passes as the same chord gone on
//!    (that edge an end of its band too, the same offsets on the sides that meet there), is one chamfer with it, and
//!    where a face of that chain passes as a round, none of its faces is a chord (a land between two slopes that
//!    runs around a rounded corner is a wall with a rounded corner, not the chamfer of a nose with its corner piece).
//!    Two readings stand on each other where each is a support of the other (a wall between two rounds built on it
//!    reads as the round between them): of two as wide as each other (the width: the distance of P_A and P_B)
//!    neither is recorded; the others are taken from the narrowest, each recorded unless it stands on a recorded one
//!    that stands on it. A ring of more readings that stand on each other that remains is not recorded; a blend that
//!    stands on a narrower one is (a wide chamfer over a small round).
//!
//! The direction in which a recorded section reads is that of the run across B: A is on its left, B on its right
//! ([`BlendSide`]), and a chamfer records the offset from A first. The rebuild of a round proves that the face
//! touches both supports along its contact curves within its tolerance: their edges are stored as smooth, as the
//! blend stores those of a round it builds.
//!
//! The record is a reading of the face: no blend was built for an edge, so it holds no record of the faces of one
//! (`BlendEdge`). It binds no operation: one that cannot take the blend out reads the face as the ordinary face it
//! is instead of refusing ([`crate::OperationsWorld::local_operation`]).
//!
//! | Face | Recorded |
//! |---|---|
//! | on the blend of the ball between two faces whose surfaces cross | a round |
//! | crossing two faces whose surfaces cross, on the chord of the blend between them | a chamfer |
//! | between two faces whose surfaces do not cross (parallel walls, the end of a slot) | nothing |
//! | in the tangent plane of one neighbour and crossing the other | nothing |
//! | a flat between two rounds that touch it | nothing |
//! | a round and a chord that both rebuild | a round |
//! | a chord that goes on, over an end of its band, into a face that is a round and that chord gone on | nothing |
//! | two rounds, or two chords and no round, that rebuild | nothing |
//! | standing on a reading as wide that stands on it (the sides of a regular polygon) | nothing |
//! | standing on a narrower recorded reading that stands on it (a wall between two rounds built on it) | nothing |
//! | on a ring of more candidates that stand on each other | nothing |
//! | with a loop beside those of a band (a hole through it), or a support in two runs | nothing |
//! | a variable, conic or curvature-continuous section, a corner face, an end face, a band that runs out | nothing |

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{BranchEnds, BranchGuess, IntersectionBranch, SearchRegion};
use pm_geometry::{
    BlendSection, BlendStart, BlendSupport, Blended, Coincidence, CurveEval, Law, PCurveEval, SupportSide, Surface,
    SurfaceEval, unroll,
};
use pm_numerics::{
    Box2, Box3, CORRECTOR_TARGET, Comparison, DisjointSets, Roots, Vec2, Vec3, classify, compare_exact,
    compare_parameters, compare_with_tolerance, floored_tolerance, larger_exact, largest_exact, same_parameter,
    smaller_exact,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BlendKind, BlendSide, BodyId, Direction, EdgeId, FaceId, FaceRef, LaneId, LaneRef, VertexId, World};

use crate::blend::{SHARP_EDGE_REACH, centre_side};

/// How far the ranges of the two supports reach beyond the contact points of the cross sections for the sharp edge
/// under a candidate, as a multiple of the room of the search: the edge lies up to that room beyond the contact
/// points, and as much again keeps it inside the ranges, off their rims, where a point of it would be found or lost
/// by rounding.
const EDGE_ROOM: f64 = 2.0;

/// A run of a face: a maximal row of its lanes, in the order of their loop, across one face.
#[derive(Clone, Debug)]
struct Run {
    /// The face across every lane of the run.
    across: FaceId,
    /// The lanes, in the order of the loop.
    lanes: Vec<LaneId>,
    /// Whether the run is its whole loop.
    whole: bool,
    /// The vertices at which the run starts and ends; none on a ring edge.
    ends: [Option<VertexId>; 2],
}

/// A place of a run of a face: a point of one of its edges with what the face across the run has there.
#[derive(Clone, Copy, Debug)]
struct Place {
    /// The point.
    point: Vec3,
    /// The outward normal of the face across the run there.
    normal: Vec3,
    /// The parameters of the point on the surface of the face across.
    uv: Vec2,
    /// The direction in which the lane of the face across runs there.
    running: Vec3,
}

/// The cross section of a face measured between two of its runs.
///
/// Invariant: the normals of the faces across the two runs at `places` meet in `centre` within the tolerance of the
/// face, at the signed `distances` along them, both below zero (`convex`) or both above; `apex` lies in the tangent
/// planes of both faces at `places`, beyond the lane of each there by more than that tolerance. Established by
/// [`measured`].
#[derive(Clone, Copy, Debug)]
struct Measured {
    /// The contact points, on the first run and on the second.
    places: [Place; 2],
    /// Where the normals of the two supports at the contact points meet.
    centre: Vec3,
    /// How far the centre lies from each contact point along the outward normal of its support.
    distances: [f64; 2],
    /// Whether the centre lies behind both supports, in the material.
    convex: bool,
    /// Where the tangent planes of the two supports at the contact points meet nearest to the centre: the apex of
    /// the wedge the cross section sits in, the sharp edge to the first order.
    apex: Vec3,
}

/// The cross section of a candidate through an end of one of its contact edges (rule 4 of the module).
///
/// Invariant: `centre` lies at the measured distances from both supports within the tolerance of the candidate, the
/// feet at `uvs`; `apex` lies in the tangent planes of both supports there, `reach` from the farther foot.
/// Established by [`Candidate::sections`].
#[derive(Clone, Copy, Debug)]
struct Section {
    /// The end of the contact edge the section goes through.
    through: Vec3,
    /// Its centre.
    centre: Vec3,
    /// The parameters of its contact points on the surfaces of the first support and of the second.
    uvs: [Vec2; 2],
    /// The apex of its wedge.
    apex: Vec3,
    /// How far the apex lies from the farther of its contact points.
    reach: f64,
}

/// A candidate: a face with two of its runs and the cross section measured between them.
struct Candidate<'a> {
    world: &'a World,
    /// The face.
    face: FaceRef<'a>,
    /// The run across the first support and the one across the second.
    runs: [Run; 2],
    /// The cross section between them.
    measured: Measured,
    /// Whether the band has no end: every lane of the face beside the two runs lies across the face itself, a seam.
    ring: bool,
    /// The tolerance the candidate is measured with: that of the edges of the face.
    tol: f64,
    /// The extent of the face, over which its directions count.
    size: f64,
}

/// The sharp edge under a candidate: the branch in which the surfaces of its two supports cross beside the face.
///
/// Invariant: `at` and `range` are parameters of the curve of `branch`, `at` within `range`; the surface of the first
/// support is a of the branch. Established by [`Candidate::sharp_edge`].
#[derive(Clone, Debug)]
struct Sharp {
    /// The branch, with its curves on the surfaces of the first support (a) and the second (b).
    branch: IntersectionBranch,
    /// The parameter of its point in the plane of the cross section measured.
    at: f64,
    /// The part of it beside the face.
    range: (f64, f64),
    /// Whether the first support is the right one of the blend of the edge.
    first_on_right: bool,
}

/// A reading of a face as a blend that its rebuild confirmed.
#[derive(Clone, Debug)]
struct Reading {
    /// The face.
    face: FaceId,
    /// The support on the left and the one on the right of the direction in which the section reads.
    supports: [FaceId; 2],
    /// The lanes across the left support and those across the right one.
    lanes: [Vec<LaneId>; 2],
    /// The cross section, read with `supports[0]` on its left.
    section: Arc<BlendSection>,
    /// The distance between the two contact points the section was measured from.
    width: f64,
    /// The tolerance it was confirmed with: that of the edges of the face.
    tol: f64,
}

/// Records every face of `body` that the kernel's blend rebuilds as that blend (see the module): its cross section
/// ([`BlendKind::Section`], without the record of the faces of its edge), the side of the support across each of its
/// contact lanes ([`BlendSide`]), and the contact edges of a round as smooth. A face that already records a blend is
/// left as it is.
///
/// # Preconditions
/// `body` is a body of `world`.
///
/// # Cost
/// Per face with one loop the pairs of its runs (quadratic in the faces around it, a handful for a band), with two
/// loops one pair; per pair a projection onto the edges of one run and a root along one of them; per pair with a
/// cross section and kind a projection onto the face; per section that lies on the face at its place a projection
/// onto a support per end of a contact edge, the branch of the two support surfaces through one point (closed form
/// for analytic pairs about a common line or axis, traced otherwise), one blend surface (closed form where it folds)
/// and the comparison of the surfaces (O(1) for analytic ones, three projections per edge of the face otherwise).
/// Per chord whose band ends at a face that passes as a round, the candidates of that face and one rebuild more
/// (the chain of a chamfer). Then O(readings · depth of their supports) for the rings. The candidates of the faces
/// without a round are held until every round is known, about 400 bytes each and the lanes of their runs.
pub(crate) fn recognize_blends(world: &mut World, body: BodyId) {
    for reading in readings_in(world, body) {
        let touches = reading.section.contacts_tangential();
        world
            .face_mut(reading.face)
            .set_blend(Some(BlendKind::Section(reading.section, None)));
        for (lanes, side) in reading.lanes.iter().zip([BlendSide::Left, BlendSide::Right]) {
            for &lane in lanes {
                world.lane_mut(lane).set_blend_side(Some(side));
                if touches {
                    let edge = world.lane(lane).edge().id();
                    world.edge_mut(edge).set_smooth(true);
                }
            }
        }
    }
}

/// The readings of the faces of `body` without a blend that are recorded (rules 3 and 7 of the module): of every face
/// its one round, or, where no round passes, its one chord, less the chords of a chamfer that holds a round and the
/// readings that stand on each other.
///
/// # Cost
/// See [`recognize_blends`].
fn readings_in(world: &World, body: BodyId) -> Vec<Reading> {
    let mut readings: BTreeMap<FaceId, Reading> = BTreeMap::new();
    // The rounds first: a round that passes touches its supports along its contact edges, which no chord crosses.
    let mut touched: BTreeSet<EdgeId> = BTreeSet::new();
    let mut round: BTreeSet<FaceId> = BTreeSet::new();
    let mut without_round: Vec<Vec<Candidate<'_>>> = Vec::new();
    for face in world.body(body).faces().filter(|f| f.blend().is_none()) {
        let candidates = candidates_of(world, face.id());
        let mut rounds: Vec<Reading> = candidates
            .iter()
            .filter_map(|candidate| candidate.reading(candidate.measured.round(candidate.tol)?))
            .collect();
        touched.extend(
            rounds
                .iter()
                .flat_map(|round| round.lanes.iter().flatten())
                .map(|&lane| world.lane(lane).edge().id()),
        );
        // One reading or none: two readings of one kind that both rebuild leave the face undecided.
        match (rounds.pop(), rounds.is_empty()) {
            (None, _) => without_round.push(candidates),
            (Some(reading), true) => {
                round.insert(face.id());
                readings.insert(face.id(), reading);
            }
            (Some(_), false) => {
                round.insert(face.id());
            }
        }
    }
    let mut chords: Vec<(Reading, Candidate<'_>)> = Vec::new();
    for candidates in without_round {
        let mut read: Vec<(Reading, Candidate<'_>)> = candidates
            .into_iter()
            .filter(|candidate| candidate.crosses_its_supports(&touched))
            .filter_map(|candidate| Some((candidate.reading(candidate.measured.chord())?, candidate)))
            .collect();
        if let (Some(chord), true) = (read.pop(), read.is_empty()) {
            chords.push(chord);
        }
    }
    for chord in chords_of_chains_without_a_round(world, &round, &touched, chords) {
        readings.insert(chord.face, chord);
    }
    // Two readings stand on each other where each is a support of the other. Of two as wide as each other neither is
    // recorded; the others are taken from the narrowest, each recorded unless it stands on a recorded one that stands
    // on it.
    let stand_on_each_other =
        |r: &Reading, other: &Reading| r.supports.contains(&other.face) && other.supports.contains(&r.face);
    let mut by_width: Vec<&Reading> = readings.values().collect();
    by_width.sort_by(|a, b| {
        compare_exact(
            a.width,
            b.width,
            "widths of readings: the order they are taken in; those as wide as each other are told by the tolerance",
        )
        .then(a.face.cmp(&b.face))
    });
    let mut kept: BTreeMap<FaceId, &Reading> = BTreeMap::new();
    for r in by_width {
        let partners = || {
            r.supports
                .iter()
                .filter_map(|s| readings.get(s))
                .filter(|other| stand_on_each_other(r, other))
        };
        let as_wide = partners()
            .any(|other| compare_with_tolerance(r.width, other.width, r.tol + other.tol) == Comparison::Within);
        if !as_wide && !partners().any(|other| kept.contains_key(&other.face)) {
            kept.insert(r.face, r);
        }
    }
    // A ring of more of them that remains: none of its blends is recorded.
    let on_a_ring = |start: FaceId| {
        let mut seen: BTreeSet<FaceId> = BTreeSet::new();
        let mut open: Vec<FaceId> = kept.get(&start).map(|r| r.supports.to_vec()).unwrap_or_default();
        while let Some(f) = open.pop() {
            if f == start {
                return true;
            }
            if let Some(r) = kept.get(&f)
                && seen.insert(f)
            {
                open.extend(r.supports);
            }
        }
        false
    };
    kept.values()
        .filter(|r| !on_a_ring(r.face))
        .map(|&r| r.clone())
        .collect()
}

/// The chords of `chords`, each the one chord of its face with its candidate, that are recorded by the rule of the
/// chain (rule 7 of the module). A chord whose band ends at one edge, beyond which the face is a chord of `chords`
/// that is the same chord gone on ([`Candidate::goes_on_into`]), is one chamfer with it. Where a chord goes on so into
/// a face of `round`, the faces that pass as a round, which also passes as that chord gone on, the chamfer holds a
/// round, and none of its chords is recorded. `touched` are the contact edges of the rounds that pass.
///
/// # Cost
/// Per chord and end of its band of one lane a comparison of offsets; where the face beyond is a round, its
/// candidates and for the one that is the chord gone on its rebuild, as in [`recognize_blends`].
fn chords_of_chains_without_a_round<'a>(
    world: &'a World,
    round: &BTreeSet<FaceId>,
    touched: &BTreeSet<EdgeId>,
    chords: Vec<(Reading, Candidate<'a>)>,
) -> Vec<Reading> {
    let index: BTreeMap<FaceId, usize> = chords
        .iter()
        .enumerate()
        .map(|(i, (reading, _))| (reading.face, i))
        .collect();
    let mut chains = DisjointSets::new(chords.len());
    let mut into_a_round: Vec<usize> = Vec::new();
    for (i, (_, candidate)) in chords.iter().enumerate() {
        for (lane, sides) in candidate.single_ends() {
            let Some(beyond) = lane.partner().map(|across| across.face().id()) else {
                continue;
            };
            if let Some(&j) = index.get(&beyond) {
                if candidate.goes_on_into(&chords[j].1, lane, sides) {
                    chains.union(i, j);
                }
            } else if round.contains(&beyond) {
                let goes_on = candidates_of(world, beyond).iter().any(|other| {
                    candidate.goes_on_into(other, lane, sides)
                        && other.crosses_its_supports(touched)
                        && other.reads_as(&Arc::new(other.measured.chord()))
                });
                if goes_on {
                    into_a_round.push(i);
                }
            }
        }
    }
    let with_a_round: BTreeSet<usize> = into_a_round.into_iter().map(|i| chains.find(i)).collect();
    chords
        .into_iter()
        .enumerate()
        .filter(|&(i, _)| !with_a_round.contains(&chains.find(i)))
        .map(|(_, (reading, _))| reading)
        .collect()
}

/// The runs of `face`, loop by loop. A lane without a face across (the boundary of a sheet) and a lane across the
/// face itself (a seam) are runs of their own that no candidate takes; such runs are left out.
///
/// # Cost
/// O(lanes of the face).
fn runs_of(world: &World, face: FaceId) -> Vec<Vec<Run>> {
    world
        .face(face)
        .loops()
        .map(|l| {
            let lanes: Vec<_> = l.lanes().collect();
            let across = |i: usize| lanes[i].partner().map(|p| p.face().id());
            let n = lanes.len();
            // The first lane of a run: one whose predecessor lies across another face. A loop across one face alone is
            // one run from its first lane.
            let begin = (0..n).find(|&i| across(i) != across((i + n - 1) % n)).unwrap_or(0);
            let mut runs: Vec<(Option<FaceId>, Vec<LaneId>)> = Vec::new();
            for k in 0..n {
                let i = (begin + k) % n;
                match runs.last_mut() {
                    Some(run) if run.0 == across(i) => run.1.push(lanes[i].id()),
                    _ => runs.push((across(i), vec![lanes[i].id()])),
                }
            }
            let whole = runs.len() == 1;
            let vertex = |lane: LaneId, at_end: bool| {
                let lane = world.lane(lane);
                let vertex = if at_end { lane.end_vertex() } else { lane.start_vertex() };
                vertex.map(|v| v.id())
            };
            runs.into_iter()
                .filter_map(|(across, lanes)| {
                    Some(Run {
                        across: across.filter(|&a| a != face)?,
                        whole,
                        ends: [vertex(lanes[0], false), vertex(lanes[lanes.len() - 1], true)],
                        lanes,
                    })
                })
                .collect()
        })
        .collect()
}

/// The candidates of `face`: its pairs of runs that read back as a band (rule 1 of the module), each with the cross
/// section measured between them (rule 2).
///
/// # Cost
/// O(lanes of the face) for its runs; per pair of runs that of [`measured`].
fn candidates_of(world: &World, face: FaceId) -> Vec<Candidate<'_>> {
    let f = world.face(face);
    let tol = floored_tolerance(f.largest_edge_tolerance());
    let size = f.space_box().diagonal();
    let loops = runs_of(world, face);
    // What reads back as a band: the two runs lie in the one loop of the face, with an end between them on both
    // sides, or they are the two loops of a ring. A face that lies across F in more than one run is no support of it:
    // its lanes would not be one run. Two runs that meet in a vertex are a band that runs out there.
    let pairs: Vec<[&Run; 2]> = match &loops[..] {
        [runs] => {
            let mut times: BTreeMap<FaceId, usize> = BTreeMap::new();
            for run in runs {
                *times.entry(run.across).or_default() += 1;
            }
            let once = |run: &Run| times[&run.across] == 1;
            let meet = |a: &Run, b: &Run| {
                let joined = |end: Option<VertexId>, start: Option<VertexId>| end.is_some() && end == start;
                joined(a.ends[1], b.ends[0]) || joined(b.ends[1], a.ends[0])
            };
            runs.iter()
                .enumerate()
                .flat_map(|(i, a)| runs[i + 1..].iter().map(move |b| [a, b]))
                .filter(|[a, b]| once(a) && once(b) && !meet(a, b))
                .collect()
        }
        [first, second] => match (&first[..], &second[..]) {
            ([a], [b]) if a.whole && b.whole && a.across != b.across => vec![[a, b]],
            _ => Vec::new(),
        },
        _ => Vec::new(),
    };
    pairs
        .into_iter()
        .filter_map(|runs| {
            let m = measured(world, runs, size, tol);
            Some(Candidate {
                world,
                face: f,
                measured: m?,
                // A ring has no end: every lane of the face beside the two runs lies across the face itself, a seam.
                ring: f.lanes().all(|l| {
                    runs.iter().any(|run| run.lanes.contains(&l.id()))
                        || l.partner().is_some_and(|p| p.face().id() == face)
                }),
                runs: runs.map(Run::clone),
                tol,
                size,
            })
        })
        .collect()
}

/// The place on the lane `lane` of a run at the parameter `t` of its edge. None where the lane has no face across or
/// its edge no direction there.
///
/// # Cost
/// One evaluation of the curve and its derivative, the curve of the lane across, one normal.
fn place_at(lane: LaneRef<'_>, t: f64) -> Option<Place> {
    let edge = lane.edge();
    let across = lane.partner()?;
    let uv = across.pcurve().eval(t);
    let tangent = edge.curve().derivative(t).normalized()?;
    let running = match across.direction() {
        Direction::Along => tangent,
        Direction::Against => -tangent,
    };
    Some(Place {
        point: edge.curve().eval(t),
        normal: across.face().normal(uv),
        uv,
        running,
    })
}

/// The place at the middle of the middle edge of `run`.
///
/// # Cost
/// That of [`place_at`].
fn middle_of(world: &World, run: &Run) -> Option<Place> {
    let lane = world.lane(run.lanes[run.lanes.len() / 2]);
    let edge = lane.edge();
    place_at(lane, (edge.t0() + edge.t1()) / 2.0)
}

/// The place of `run` at which the normal of the face across it meets the normal of `from`, the contact point of
/// another run: the other contact point of the cross section through `from`. It is sought on the edge of the run
/// nearest to `from`, within the distance of that nearest point along the edge to both sides of it, where the two
/// normals pass each other on opposite sides at the two ends: a cross section leans against the edge by less than a
/// right angle.
///
/// # Errors
/// Where the normals meet at no such place or are parallel on the way: with the end of the run where the point of the
/// run nearest to `from` is that end, beyond which the cross section through `from` ends (a band whose ends lie
/// askew); with nothing otherwise.
///
/// # Cost
/// A projection onto the curve of every edge of the run; then a root along one edge, per step a [`place_at`].
fn partner_on(world: &World, run: &Run, from: &Place) -> Result<Place, Option<Place>> {
    let mut nearest: Option<(LaneId, f64, f64)> = None;
    for &l in &run.lanes {
        let edge = world.lane(l).edge();
        let (t, distance) = edge.curve().project(from.point, edge.t0(), edge.t1());
        let nearer = nearest.is_none_or(|(_, _, known)| {
            compare_exact(
                distance,
                known,
                "distances of a point from the edges of a run: the nearest; a tie keeps the first",
            ) == Ordering::Less
        });
        if nearer {
            nearest = Some((l, t, distance));
        }
    }
    let (l, near, distance) = nearest.ok_or(None)?;
    let lane = world.lane(l);
    let edge = lane.edge();
    // The end of the run at the nearest point, where that point is one: an end of its edge at a vertex the run ends
    // at. A run that is its whole loop has none.
    let end_of_run = || {
        let vertex = if same_parameter(near, edge.t0()) {
            edge.start()
        } else if same_parameter(near, edge.t1()) {
            edge.end()
        } else {
            None
        }?;
        (!run.whole && run.ends.contains(&Some(vertex.id())))
            .then(|| place_at(lane, near))
            .flatten()
    };
    // How far the normal at the parameter q of the edge passes the normal of `from`, signed along the direction
    // across both, and its rate along the edge with the normals held, which proposes the steps of the search.
    let miss = |q: f64| -> Option<(f64, f64)> {
        let place = place_at(lane, q)?;
        let across = from.normal.cross(place.normal).normalized()?;
        Some((
            (place.point - from.point).dot(across),
            edge.curve().derivative(q).dot(across),
        ))
    };
    let meets = |value: f64| classify(value, CORRECTOR_TARGET) == Comparison::Within;
    let reach = edge.curve().parameter_reach(near, distance);
    let lo = larger_exact(
        edge.t0(),
        near - reach,
        "the start of an edge and of a window on it: the later of the two",
    );
    let hi = smaller_exact(
        edge.t1(),
        near + reach,
        "the end of an edge and of a window on it: the earlier of the two",
    );
    // The nearest point first: where the contact curves run along each other it is the place.
    for q in [near, lo, hi] {
        if meets(miss(q).ok_or_else(end_of_run)?.0) {
            return place_at(lane, q).ok_or(None);
        }
    }
    let (at_lo, at_hi) = (miss(lo).ok_or(None)?, miss(hi).ok_or(None)?);
    if !Roots::brackets(at_lo.0, at_hi.0) {
        return Err(end_of_run());
    }
    let q = Roots::find_in_from(
        |q| miss(q).unwrap_or((f64::NAN, f64::NAN)),
        (lo, at_lo),
        (hi, at_hi),
        CORRECTOR_TARGET,
    )
    .map_err(|_| None)?;
    place_at(lane, q).ok_or(None)
}

/// The cross section of a face between its runs `runs` (rule 2 of the module), through the middle of the middle edge
/// of the first run or, where that one ends beyond an end of the second run, through that end, measured with the
/// tolerance `tol` of its edges over its extent `size`. None where the runs have no cross section: no place where the
/// normals of the two faces across meet, normals parallel there, a centre behind one support and in front of the
/// other, or tangent planes that meet on a contact lane or on the side of a support, which leave no wedge.
///
/// # Cost
/// That of [`partner_on`], twice where the section through the middle of the first run ends beyond the second.
fn measured(world: &World, runs: [&Run; 2], size: f64, tol: f64) -> Option<Measured> {
    // The cross section through the middle of the first run, or, where that one ends beyond an end of the second run
    // (a band whose ends lie askew), the one through that end of the second.
    let first = middle_of(world, runs[0])?;
    let (first, second) = match partner_on(world, runs[1], &first) {
        Ok(second) => (first, second),
        Err(end) => {
            let end = end?;
            (partner_on(world, runs[0], &end).ok()?, end)
        }
    };
    if first.normal.is_parallel_within(second.normal, size, tol) {
        return None;
    }
    let (s, t) = Vec3::nearest_on_lines(first.point, first.normal, second.point, second.normal);
    let (on_first, on_second) = (first.point + first.normal * s, second.point + second.normal * t);
    if !on_first.coincides(on_second, tol) {
        return None;
    }
    // Convex where the centre lies behind both supports, in the material; concave where it lies in front of both.
    let convex = match (classify(s, tol), classify(t, tol)) {
        (Comparison::Less, Comparison::Less) => true,
        (Comparison::Greater, Comparison::Greater) => false,
        (Comparison::Within, _)
        | (_, Comparison::Within)
        | (Comparison::Less, Comparison::Greater)
        | (Comparison::Greater, Comparison::Less) => return None,
    };
    let centre = (on_first + on_second) * 0.5;
    let apex = apex_of(centre, [first.normal, second.normal], [s, t]);
    let places = [first, second];
    if !beyond_the_lanes(&places, apex, tol)? {
        return None;
    }
    Some(Measured {
        places,
        centre,
        distances: [s, t],
        convex,
        apex,
    })
}

/// The apex of the wedge of a cross section: the point nearest to its `centre` in which the tangent planes of the two
/// supports at its contact points meet, given the outward `normals` of the supports there and the signed `distances`
/// of the centre along them. Each plane is that of the points x with (x − centre) · n = −distance.
///
/// # Preconditions
/// The normals are unit vectors and not parallel.
///
/// # Cost
/// O(1).
fn apex_of(centre: Vec3, normals: [Vec3; 2], distances: [f64; 2]) -> Vec3 {
    let [s, t] = distances;
    let k = normals[0].dot(normals[1]);
    let (alpha, beta) = ((t * k - s) / (1.0 - k * k), (s * k - t) / (1.0 - k * k));
    centre + normals[0] * alpha + normals[1] * beta
}

/// Whether `point` lies beyond the lane of each of the two supports at `places`, away from the face of the support,
/// by more than `tol`: a face lies on the left of its lanes, seen from outside, towards n × the direction of the
/// lane. None where a lane runs along the normal of its face, which no lane does.
///
/// # Cost
/// O(1).
fn beyond_the_lanes(places: &[Place; 2], point: Vec3, tol: f64) -> Option<bool> {
    for place in places {
        let inward = place.normal.cross(place.running).normalized()?;
        if classify((point - place.point).dot(inward), tol) != Comparison::Less {
            return Some(false);
        }
    }
    Some(true)
}

impl Measured {
    /// The distance between the two contact points.
    fn width(&self) -> f64 {
        self.places[0].point.dist(self.places[1].point)
    }

    /// The distances of the centre from the two supports.
    fn offsets(&self) -> [f64; 2] {
        self.distances.map(f64::abs)
    }

    /// The round of this cross section, read with the first support on its left: the ball of the mean of the two
    /// distances of the centre. None where they are no one radius: they differ by more than the tolerance of both
    /// contact points, `tol` each.
    fn round(&self, tol: f64) -> Option<BlendSection> {
        let [left, right] = self.offsets();
        match compare_with_tolerance(left, right, tol + tol) {
            Comparison::Within => Some(BlendSection::circular(Law::Constant((left + right) / 2.0))),
            Comparison::Less | Comparison::Greater => None,
        }
    }

    /// The chord of this cross section, read with the first support on its left: the chamfer of the two distances of
    /// the centre.
    fn chord(&self) -> BlendSection {
        let [left, right] = self.offsets();
        BlendSection::Chamfer(Law::Constant(left), Law::Constant(right))
    }

    /// The middle of the cross section `section` between the two contact points: of a chord the middle of the two, of
    /// a ball the point of its arc between them on the bisector. None where the contact points of a ball lie opposite
    /// each other about the centre.
    fn middle(&self, section: &BlendSection) -> Option<Vec3> {
        let [first, second] = self.places.map(|place| place.point);
        match section {
            BlendSection::Chamfer(..) | BlendSection::EdgeChord(_) => Some((first + second) * 0.5),
            BlendSection::Ball { .. } => {
                let [left, right] = self.offsets();
                let towards = ((first - self.centre) + (second - self.centre)).normalized()?;
                Some(self.centre + towards * ((left + right) / 2.0))
            }
        }
    }
}

impl<'a> Candidate<'a> {
    /// The edges of the two runs: the contact edges of the candidate.
    fn contact_edges(&self) -> impl Iterator<Item = EdgeId> + '_ {
        self.runs
            .iter()
            .flat_map(|run| &run.lanes)
            .map(|&lane| self.world.lane(lane).edge().id())
    }

    /// Whether the candidate may be a chord (rule 3 of the module): a chord crosses both supports along its contact
    /// edges, so none of them is smooth, as the body stores it or as a round that passes proves it of its own
    /// contact edges, those of `touched`.
    ///
    /// # Cost
    /// O(contact edges · log touched).
    fn crosses_its_supports(&self, touched: &BTreeSet<EdgeId>) -> bool {
        !self
            .contact_edges()
            .any(|edge| touched.contains(&edge) || self.world.edge(edge).is_smooth())
    }

    /// The ends of the band that are one lane: each lane of the face between its two runs that both runs reach, with
    /// the side of the band (the index of its run) at the start of the lane and at its end.
    ///
    /// # Cost
    /// O(lanes of the face · lanes of the runs).
    fn single_ends(&self) -> Vec<(LaneRef<'a>, [usize; 2])> {
        let side = |lane: LaneRef<'_>| self.runs.iter().position(|run| run.lanes.contains(&lane.id()));
        self.face
            .lanes()
            .filter(|&lane| side(lane).is_none())
            .filter_map(|lane| Some((lane, [side(lane.previous())?, side(lane.next())?])))
            .collect()
    }

    /// Whether the chord of `other`, a candidate of the face beyond the lane `lane` of this face, is the chord of
    /// this candidate gone on (rule 7 of the module): `lane` is an end of the band of this candidate, with its
    /// sides `sides` at the start and the end of the lane ([`Candidate::single_ends`]), the lane across it is an end
    /// of the band of `other`, and at each of its two vertices the sides of the two bands that meet there have the
    /// same offset within the tolerances of both.
    ///
    /// # Cost
    /// That of [`Candidate::single_ends`] of `other`.
    fn goes_on_into(&self, other: &Candidate<'_>, lane: LaneRef<'_>, sides: [usize; 2]) -> bool {
        let Some(across) = lane.partner() else {
            return false;
        };
        let Some((_, beyond)) = other.single_ends().into_iter().find(|(end, _)| end.id() == across.id()) else {
            return false;
        };
        let (own, others) = (self.measured.offsets(), other.measured.offsets());
        // The lane across runs against this one: its end is the start of this one.
        [(sides[0], beyond[1]), (sides[1], beyond[0])]
            .into_iter()
            .all(|(here, there)| {
                compare_with_tolerance(own[here], others[there], self.tol + other.tol) == Comparison::Within
            })
    }

    /// The reading of the face as the blend of `section`, read with the first support on its left, where the kernel's
    /// blend of that section rebuilds the face between its two runs (rules 3 to 6 of the module).
    ///
    /// # Cost
    /// See [`recognize_blends`], per pair and kind.
    fn reading(&self, section: BlendSection) -> Option<Reading> {
        let section = Arc::new(section);
        self.reads_as(&section).then(|| Reading {
            face: self.face.id(),
            supports: [self.runs[0].across, self.runs[1].across],
            lanes: [self.runs[0].lanes.clone(), self.runs[1].lanes.clone()],
            section,
            width: self.measured.width(),
            tol: self.tol,
        })
    }

    /// Whether the kernel's blend of `section`, read with the first support on its left, rebuilds the face between its
    /// two runs.
    ///
    /// # Cost
    /// See [`recognize_blends`], per pair and kind.
    fn reads_as(&self, section: &Arc<BlendSection>) -> bool {
        let f = self.face;
        // The section lies on the face at its place before the edge under it is looked for.
        let Some(middle) = self.measured.middle(section) else {
            return false;
        };
        let off = f.surface().project(middle, f.uv_box()).1;
        if classify(off, self.tol) != Comparison::Within {
            return false;
        }
        let Some(sections) = self.sections() else {
            return false;
        };
        let Some(sharp) = self.sharp_edge(&sections, section) else {
            return false;
        };
        self.rebuilds(&sharp, section)
    }

    /// The cross sections of the candidate through the ends of its contact edges (rule 4 of the module). None where
    /// one of them is not the measured section: its centre, the end moved along the normal of its support by the
    /// distance of the centre, does not lie at the measured distance from the other support within the tolerances of
    /// both, or the supports touch there and leave no wedge.
    ///
    /// # Cost
    /// Per end of a contact edge a place and a projection onto the surface of the other support, over its range grown
    /// by the extent of the face.
    fn sections(&self) -> Option<Vec<Section>> {
        let faces = self.runs.each_ref().map(|run| self.world.face(run.across));
        let mut sections = Vec::new();
        for (own, run) in self.runs.iter().enumerate() {
            let other = 1 - own;
            let across = faces[other];
            // The foot lies beyond the face of the other support where an end of the band lies askew.
            let region = across.surface().grown_range(across.uv_box(), self.size);
            for &l in &run.lanes {
                let lane = self.world.lane(l);
                let edge = lane.edge();
                for at in [edge.t0(), edge.t1()] {
                    let place = place_at(lane, at)?;
                    let centre = place.point + place.normal * self.measured.distances[own];
                    // On a closed surface next to the face of the support, as the places of its own lanes lie.
                    let uv = across
                        .surface()
                        .unrolled(across.surface().project(centre, region).0, across.uv_box().center());
                    let (foot, normal) = (across.surface().eval(uv.x, uv.y), across.normal(uv));
                    if !(foot + normal * self.measured.distances[other]).coincides(centre, self.tol + self.tol) {
                        return None;
                    }
                    let (normals, uvs) = if own == 0 {
                        ([place.normal, normal], [place.uv, uv])
                    } else {
                        ([normal, place.normal], [uv, place.uv])
                    };
                    if normals[0].is_parallel_within(normals[1], self.size, self.tol) {
                        return None;
                    }
                    let apex = apex_of(centre, normals, self.measured.distances);
                    sections.push(Section {
                        through: place.point,
                        centre,
                        uvs,
                        apex,
                        reach: larger_exact(
                            apex.dist(place.point),
                            apex.dist(foot),
                            "two distances, the larger bounds the region",
                        ),
                    });
                }
            }
        }
        Some(sections)
    }

    /// The centres of the cross sections of `section` through the points of the face that tell where it ends along
    /// its edge, each with the point it goes through. A ball: each end and the middle of every edge of the face,
    /// moved along the normal of the face there by the radius, towards the centre. A chord: the centres of
    /// `sections`, through the ends of the contact edges; the points of the chord between its contact curves have
    /// no centre of their own.
    ///
    /// # Cost
    /// Per edge of the face three evaluations of its curve and normals of the face, or nothing more for a chord.
    fn centres(&self, sections: &[Section], section: &BlendSection) -> Vec<[Vec3; 2]> {
        let [s, t] = self.measured.distances;
        match section {
            BlendSection::Ball { .. } => self
                .face
                .lanes()
                .flat_map(|l| {
                    let edge = l.edge();
                    [edge.t0(), (edge.t0() + edge.t1()) / 2.0, edge.t1()].map(|at| {
                        let through = edge.curve().eval(at);
                        [
                            through,
                            through + self.face.normal(l.pcurve().eval(at)) * ((s + t) / 2.0),
                        ]
                    })
                })
                .collect(),
            BlendSection::Chamfer(..) | BlendSection::EdgeChord(_) => {
                sections.iter().map(|at| [at.through, at.centre]).collect()
            }
        }
    }

    /// The sharp edge under the candidate (rule 5 of the module), with the part of it beside the face for the cross
    /// section `section`. None where the two supports have no such edge: their surfaces do not cross there, an apex
    /// of `sections` lies farther than the search of a blend taken out reaches, a support does not grow up to the
    /// edge, or it does not open as the centre says.
    ///
    /// # Cost
    /// The branch of the two support surfaces through one point (closed form for analytic pairs about a common line
    /// or axis, traced otherwise), and two feet on it per centre of [`Candidate::centres`].
    fn sharp_edge(&self, sections: &[Section], section: &BlendSection) -> Option<Sharp> {
        let m = &self.measured;
        let [a, b] = self.runs.each_ref().map(|run| self.world.face(run.across));
        let [first, second] = m.places;
        let offsets = m.offsets();
        // How far the sharp edge lies beyond the contact points along the band. Farther than taking a blend out
        // searches for it, it is no edge an operation can bring back.
        let room = largest_exact(
            sections.iter().map(|at| at.reach),
            larger_exact(
                m.apex.dist(first.point),
                m.apex.dist(second.point),
                "two distances, the larger bounds the region",
            ),
            "distances of apexes from their contact points, the largest bounds the region",
        );
        let farthest =
            SHARP_EDGE_REACH * larger_exact(offsets[0], offsets[1], "two offsets, the larger bounds the search");
        if compare_with_tolerance(room, farthest, self.tol) == Comparison::Greater {
            return None;
        }
        let range_of = |face: FaceRef<'_>, side: usize, measured: Vec2| {
            let contacts = Box2::from_points(sections.iter().map(|at| at.uvs[side]).chain([measured]));
            face.surface()
                .grown_range(face.uv_box().union(&contacts), EDGE_ROOM * room)
        };
        let region = SearchRegion {
            uv_a: range_of(a, 0, first.uv),
            uv_b: range_of(b, 1, second.uv),
            space: self
                .face
                .space_box()
                .union(&Box3::from_points(sections.iter().map(|at| at.apex).chain([m.apex])))
                .expanded(room),
        };
        let guess = BranchGuess {
            point: m.apex,
            along: first.normal.cross(second.normal).normalized()?,
            uv_a: first.uv,
            uv_b: second.uv,
        };
        let found = a
            .surface()
            .branch_near(b.surface(), &region, &guess, &[], self.tol)
            .ok()??;
        let (branch, at) = (found.branch, found.at);
        // The sharp edge is an edge of the body without F: each support grows beyond its contact lane, away from its
        // face, up to E, as it does up to the apex of the wedge.
        if !beyond_the_lanes(&m.places, branch.curve.eval(at), self.tol)? {
            return None;
        }
        // Left and right as the blend of the sharp edge takes them: the support whose lane runs along the edge is the
        // right one of a convex blend and the left one of a concave blend. The lane of A along E runs the way it runs
        // along its contact, and E opens as the centre says, convex where the face of A turns away from the normal of
        // B.
        let direction = branch.curve.derivative(at).normalized()?;
        let first_along = match first.running.side_within(direction, self.size, self.tol) {
            Comparison::Greater => true,
            Comparison::Less => false,
            Comparison::Within => return None,
        };
        let inward_first = a
            .normal(branch.pcurve_a.eval(at))
            .cross(if first_along { direction } else { -direction })
            .normalized()?;
        let opens_convex = match inward_first.side_within(b.normal(branch.pcurve_b.eval(at)), self.size, self.tol) {
            Comparison::Less => true,
            Comparison::Greater => false,
            Comparison::Within => return None,
        };
        if opens_convex != m.convex {
            return None;
        }
        // The part of the edge beside the face. The ball of a blend at the parameter u of its edge has its centre in
        // the plane normal to the edge there: a cross section lies at the foot of its centre on the edge next to the
        // point of the face it goes through, on a closed edge next to the section measured; one beyond an end of the
        // branch lies at that end, and whether the blend up to there is the face is the question of the rebuild.
        // Under a ring the part is the whole edge.
        let range = if self.ring {
            match branch.ends {
                BranchEnds::Closed => (branch.t0, branch.t1),
                BranchEnds::Open(..) => return None,
            }
        } else {
            let period = match branch.ends {
                BranchEnds::Closed => branch.curve.period(),
                BranchEnds::Open(..) => None,
            };
            let mut range = (at, at);
            for [through, centre] in self.centres(sections, section) {
                let near = branch.curve.project(through, branch.t0, branch.t1).0;
                let (near, window) = match period {
                    Some(period) => {
                        let near = unroll(near, at, period);
                        (near, (near - period / 2.0, near + period / 2.0))
                    }
                    None => (near, (branch.t0, branch.t1)),
                };
                let foot = branch.curve.foot_near(centre, window.0, window.1, near);
                range = (
                    smaller_exact(range.0, foot.t, "parameters of points on the edge: the lowest"),
                    larger_exact(range.1, foot.t, "parameters of points on the edge: the highest"),
                );
            }
            range
        };
        match compare_parameters(range.0, range.1) {
            Comparison::Less => Some(Sharp {
                branch,
                at,
                range,
                first_on_right: first_along == m.convex,
            }),
            Comparison::Within | Comparison::Greater => None,
        }
    }

    /// Whether the blend of the cross section `section` (read with the first support on its left) along the sharp
    /// edge `sharp` is the face of the candidate (rule 6 of the module).
    ///
    /// # Cost
    /// One blend surface (closed form where it folds), two projections onto it and two contact points of it, and the
    /// comparison of the surfaces: O(1) for analytic ones, otherwise that of [`Candidate::lies_on`].
    fn rebuilds(&self, sharp: &Sharp, section: &Arc<BlendSection>) -> bool {
        let m = &self.measured;
        let [a, b] = self.runs.each_ref().map(|run| self.world.face(run.across));
        let branch = &sharp.branch;
        let (t0, t1) = sharp.range;
        let support =
            |face: FaceRef<'_>| BlendSupport::Surface(face.surface().clone(), centre_side(face.facing(), m.convex));
        let seeds = [branch.pcurve_a.eval(t0), branch.pcurve_b.eval(t0)];
        let (left, right, along_edge, start, sides) = if sharp.first_on_right {
            (
                support(b),
                support(a),
                BlendSection::swapped(section),
                [seeds[1], seeds[0]],
                [SupportSide::Right, SupportSide::Left],
            )
        } else {
            (
                support(a),
                support(b),
                section.clone(),
                seeds,
                [SupportSide::Left, SupportSide::Right],
            )
        };
        let Ok(blended) = Surface::blend(
            &left,
            &right,
            &along_edge,
            &branch.curve,
            t0,
            t1,
            true,
            BlendStart::Edge(start),
        ) else {
            return false;
        };
        // The two points the section was measured at lie on its contact curves, each on that of its support: at the
        // cross section of the blend through the point, the contact point of that side.
        let region = blended.surface_region(sharp.range, blended.section_range());
        let touches_at_its_places = m.places.iter().zip(sides).all(|(place, side)| {
            let (uv, distance) = blended.surface.project(place.point, region);
            classify(distance, self.tol) == Comparison::Within
                && blended
                    .contact_at(side, blended.place_of(uv, sharp.at).x)
                    .is_ok_and(|contact| contact.coincides(place.point, self.tol))
        });
        if !touches_at_its_places {
            return false;
        }
        match self
            .face
            .surface()
            .coincidence(&blended.surface, self.tol, || self.size)
        {
            Coincidence::Same => true,
            Coincidence::Apart => false,
            Coincidence::Undecided => self.lies_on(&blended, sharp),
        }
    }

    /// Whether the face and the blend `blended` over the part `sharp.range` of its edge lie on each other, as far as
    /// points tell: every vertex of the face and the middle of every edge of it lie on the surface of the blend
    /// within the tolerance, and the middle of the cross section of the blend through the middle of every edge of
    /// the face lies on the surface of the face within the tolerance. The contact curves of a round and of the chord
    /// between them lie on both, so a point between them tells the two apart.
    ///
    /// # Cost
    /// Per edge of the face two projections onto the surface of the blend and one onto that of the face.
    fn lies_on(&self, blended: &Blended, sharp: &Sharp) -> bool {
        let f = self.face;
        let region = blended.surface_region(sharp.range, blended.section_range());
        let on_blend = |p: Vec3| {
            let (uv, distance) = blended.surface.project(p, region);
            (classify(distance, self.tol) == Comparison::Within).then_some(uv)
        };
        f.lanes().all(|l| {
            let edge = l.edge();
            let Some(uv) = on_blend(edge.curve().eval((edge.t0() + edge.t1()) / 2.0)) else {
                return false;
            };
            if l.start_vertex().is_some_and(|v| on_blend(v.point()).is_none()) {
                return false;
            }
            let u = blended.place_of(uv, sharp.at).x;
            let (v_left, v_right) = blended.contact_places_at(u);
            let between = blended.on_surface(u, (v_left + v_right) / 2.0);
            let on_face = f
                .surface()
                .project(blended.surface.eval(between.x, between.y), f.uv_box())
                .1;
            classify(on_face, self.tol) == Comparison::Within
        })
    }
}
