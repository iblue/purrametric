//! Phase A of the blend, the definition: every edge checked (two lanes in different faces, an opening of one sign
//! along it, a radius above the minimum size), the chains continued along tangential edges with propagation, and
//! united where they continue each other; then the rounds: where chains of different convexity end at a vertex,
//! the chains of one convexity are blended first and those of the other on the result.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use pm_face_algorithms::Convexity;
use pm_face_algorithms::prelude::*;
use pm_geometry::{BlendSection, CurveEval};
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, MIN_FEATURE_FACTOR, classify, compare_with_tolerance, cos, larger_exact,
    part_bounds,
};
use pm_topology::{BodyId, EdgeId, EdgeRef, FaceId, VertexId, World};

use super::trace::edge_blend;
use super::{BlendChainSpec, BlendError, BlendUnsupported, CONVEXITY_SAMPLES, MixedOrder};

/// A chain of edges the blend treats as one: tangential at every vertex inside, of one convexity and one cross
/// section.
///
/// Invariant: consecutive edges share a vertex at which they continue each other, listed in `joints`; with `closed`
/// the last continues into the first (a ring edge alone has no joint). Established by [`chains`].
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Chain {
    /// The edges in the order of the chain.
    pub edges: Vec<EdgeId>,
    /// The vertices inside the chain with the two ends of edges that meet there.
    pub joints: Vec<Joint>,
    /// The last edge continues into the first.
    pub closed: bool,
    /// The cross section along the chain.
    pub section: Arc<BlendSection>,
    /// The largest radius of the cross section along the chain, its radius where it is constant: the lever of the rule
    /// of tangency and the measure of the strip.
    pub radius: f64,
    /// The faces bend outwards at the edges: the ball lies in the material.
    pub convex: bool,
    /// Per edge of the chain, whether it runs in the direction of the chain ([`chain`]).
    pub runs_along: BTreeMap<EdgeId, bool>,
    /// Per end of an edge of the chain where the chain ends although an edge continues it there, which propagation
    /// admitted but whose own check failed: that failure, the reason why the chain does not go on ([`grow`]).
    pub refused: BTreeMap<End, BlendError>,
    /// Per edge of the chain, whether the supports become tangent at its start and at its end ([`check`]). Ends listed
    /// here are no ends of the chain to continue; they close in a point.
    pub run_outs: BTreeMap<EdgeId, [bool; 2]>,
}

impl Chain {
    /// The cross section of the chain as the blend of `edge` takes it, its offsets in the order of the supports of that
    /// edge. The chain gives `left` for the support on the left of its direction, seen from outside the material: for a
    /// convex edge with the side of the centre inwards, so that for an edge along the chain v grows towards that left;
    /// for a concave edge with the centre in the air, where v grows towards the right. An edge against the chain turns
    /// both around. So the offsets change places where the convexity and the running along the chain agree. This is the
    /// one place of that rule; a circle does not care.
    ///
    /// Decision: the side of the chain, not of the edge: the direction of an edge is an accident of its construction
    /// and changes along one chain, while the cross section holds over all of it. Rejected: the side of the given edge
    /// alone, which turns an asymmetric chamfer around at a joint.
    ///
    /// # Preconditions
    /// `edge` belongs to the chain.
    ///
    /// # Cost
    /// O(log edges) and a clone of the courses of an exchanged chamfer.
    pub fn section_along(&self, edge: EdgeId) -> Arc<BlendSection> {
        if self.convex == self.runs_along[&edge] {
            BlendSection::swapped(&self.section)
        } else {
            self.section.clone()
        }
    }

    /// The vertices where the chain ends, one per end: the ends of its edges that continue into no other edge of the
    /// chain at a joint. None for a closed chain; a chain whose ends meet at one vertex without continuing each other
    /// lists that vertex twice.
    ///
    /// # Cost
    /// O(edges · joints) of the chain.
    pub fn end_vertices(&self, world: &World) -> Vec<VertexId> {
        let mut out = Vec::new();
        for &e in &self.edges {
            let edge = world.edge(e);
            for (at_end, vertex) in [(false, edge.start()), (true, edge.end())] {
                let joined = self.joints.iter().any(|j| j.ends.contains(&(e, at_end)));
                if let Some(v) = vertex
                    && !joined
                {
                    out.push(v.id());
                }
            }
        }
        out
    }

    /// The part of the cross section of the chain over `edge`: every course restricted to the fraction of the arc
    /// length of the chain that the edge covers ([`BlendSection::restricted`]); a constant one stays itself.
    ///
    /// # Preconditions
    /// `edge` belongs to the chain.
    ///
    /// # Cost
    /// For a course that is not constant the arc length of every edge of the chain.
    pub fn section_of(&self, world: &World, edge: EdgeId) -> Arc<BlendSection> {
        if self.section.constant_offsets().is_some() {
            return self.section.clone();
        }
        let lengths: Vec<f64> = self
            .edges
            .iter()
            .map(|&e| {
                let x = world.edge(e);
                x.curve().length(x.t0(), x.t1()).unwrap_or(x.t1() - x.t0())
            })
            .collect();
        let total: f64 = lengths.iter().sum();
        let at = self
            .edges
            .iter()
            .position(|&e| e == edge)
            .expect("the edge belongs to the chain");
        let before: f64 = lengths[..at].iter().sum();
        self.section.restricted(before / total, (before + lengths[at]) / total)
    }
}

/// A vertex inside a chain, where two of its edges continue each other.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Joint {
    /// The vertex.
    pub vertex: VertexId,
    /// The ends of the edges that meet there, in the order of the chain: the edge and whether it meets the vertex
    /// with its end (t1) rather than its start (t0).
    pub ends: [End; 2],
}

/// What phase A found out about an edge: the sign of its opening and the largest angle of it at its vertices, for the
/// rule of tangency.
#[derive(Clone, Copy, Debug)]
struct Opening {
    /// Whether the supports become tangent at the start and at the end of the edge.
    run_outs: [bool; 2],
    convex: bool,
}

/// An edge to blend with its cross section and whether it was named explicitly.
#[derive(Clone, Debug)]
struct Chosen {
    section: Arc<BlendSection>,
    radius: f64,
    opening: Opening,
    /// The rank among the edges the caller gave, in the order given; empty for an edge that propagation added.
    given: Option<usize>,
}

/// The chains of the blend, from the given ones: every edge checked, continued along the tangential edges that
/// `propagate` admits, and united where chains continue each other.
///
/// # Preconditions
/// Every edge belongs to `body`, and an edge given in two chains has the same cross section in both.
///
/// # Errors
/// [`BlendError::LaminarEdge`], [`BlendError::SlitEdge`] and [`BlendError::SmoothEdge`] for an edge of a chain
/// without `skip_unblendable`; [`BlendError::TooSmall`]; [`BlendError::ChainConflict`] where chains of different
/// cross sections continue each other; [`BlendUnsupported::RunOut`] for an edge whose opening becomes smooth or changes
/// its sign inside it, where it would have to be split at that point.
///
/// # Cost
/// Per edge [`CONVEXITY_SAMPLES`] + 1 openings; per vertex of a chain the openings and tangents of its edges.
pub(super) fn chains(
    world: &World,
    body: BodyId,
    specs: &[BlendChainSpec],
    propagate: impl Fn(EdgeId) -> bool,
) -> Result<Vec<Chain>, BlendError> {
    let mut edges: BTreeMap<EdgeId, Chosen> = BTreeMap::new();
    let mut rank = 0;
    for spec in specs {
        let radius = spec.section.max_size();
        let smallest = spec.section.min_size();
        for &edge in &spec.edges {
            assert!(
                world.edge(edge).lanes().all(|l| l.face().body().id() == body),
                "the edges of a blend belong to its body"
            );
            let opening = match check_for(&spec.section, world, edge, radius, smallest) {
                Ok(opening) => opening,
                Err(BlendError::LaminarEdge(_) | BlendError::SlitEdge(_) | BlendError::SmoothEdge(_))
                    if spec.skip_unblendable =>
                {
                    continue;
                }
                Err(error) => return Err(error),
            };
            if let Some(known) = edges.get(&edge) {
                assert!(
                    known.section == spec.section,
                    "an edge given in two chains has the same cross section in both"
                );
            }
            let given = edges.get(&edge).and_then(|known| known.given).unwrap_or(rank);
            rank += 1;
            edges.insert(
                edge,
                Chosen {
                    section: spec.section.clone(),
                    radius,
                    opening,
                    given: Some(given),
                },
            );
        }
    }
    let refused = grow(world, &mut edges, propagate);
    for (&edge, chosen) in &edges {
        for v in world.edge(edge).vertices() {
            if chosen.section.rolls_a_ball() && ends_in_a_crease(world, edge, v.id()) {
                return Err(BlendError::Unsupported(BlendUnsupported::Crease(v.id())));
            }
            if meets_itself_at(world, &edges, edge, v.id()) {
                return Err(BlendError::Unsupported(BlendUnsupported::Vertex(v.id())));
            }
        }
    }
    let links = links(world, &edges)?;
    let mut chains = order(world, &edges, &links);
    for chain in &mut chains {
        chain.refused = refused
            .iter()
            .filter(|((e, _), _)| chain.edges.contains(e))
            .map(|(&end, error)| (end, error.clone()))
            .collect();
    }
    Ok(chains)
}

/// [`check`] for the cross section `section`: where the supports become tangent along the edge, a section without a
/// ball fails with [`BlendError::CannotRunOut`], at the end that runs out or else at the middle of the edge. The
/// straight line keeps the distance of its contact points and would lie on the supports there.
fn check_for(
    section: &BlendSection,
    world: &World,
    edge: EdgeId,
    radius: f64,
    smallest: f64,
) -> Result<Opening, BlendError> {
    let result = check(world, edge, radius, smallest);
    if section.rolls_a_ball() {
        return result;
    }
    let e = world.edge(edge);
    match result {
        Ok(Opening {
            run_outs: [true, _], ..
        }) => Err(BlendError::CannotRunOut(edge, e.t0())),
        Ok(Opening {
            run_outs: [_, true], ..
        }) => Err(BlendError::CannotRunOut(edge, e.t1())),
        Err(BlendError::Unsupported(BlendUnsupported::RunOut(_))) => {
            Err(BlendError::CannotRunOut(edge, (e.t0() + e.t1()) / 2.0))
        }
        other => other,
    }
}

/// The checks of one edge: two lanes in different loops (in different faces, or on two rims of one face, as a side
/// edge of a twisted sweep on both rims of its side face), the radius above its minimum size, and an opening of one
/// sign along it.
///
/// The opening counts as zero where its angle times the radius is at most the tolerance of the edge: there the
/// contact points lie closer than the tolerance, and the blend has no width.
fn check(world: &World, edge: EdgeId, radius: f64, smallest: f64) -> Result<Opening, BlendError> {
    let e = world.edge(edge);
    if e.lanes().count() != 2 {
        return Err(BlendError::LaminarEdge(edge));
    }
    if e.is_slit() {
        return Err(BlendError::SlitEdge(edge));
    }
    if e.is_smooth() {
        return Err(BlendError::SmoothEdge(edge));
    }
    let largest = e.largest_tolerance();
    // A measured length: within the tolerance (of the edge and its vertices) of the minimum size it does not surely
    // reach it, and fails as below it.
    match compare_with_tolerance(smallest, MIN_FEATURE_FACTOR * largest, largest) {
        Comparison::Less | Comparison::Within => return Err(BlendError::TooSmall(edge)),
        Comparison::Greater => {}
    }
    let (t0, t1) = (e.t0(), e.t1());
    let mut convex = 0usize;
    let mut concave = 0usize;
    let mut zero = 0usize;
    let mut inner_zero = false;
    let mut ends_open = [None, None];
    for (i, t) in part_bounds(t0, t1, CONVEXITY_SAMPLES - 1).enumerate() {
        let opening = opening_at(e, t, radius);
        if i == 0 {
            ends_open[0] = opening;
        } else if i == CONVEXITY_SAMPLES - 1 {
            ends_open[1] = opening;
        }
        match opening {
            Some(true) => convex += 1,
            Some(false) => concave += 1,
            None => {
                zero += 1;
                // A ring has no ends: its first and last sample are one point inside it.
                inner_zero |= e.is_ring() || (i != 0 && i != CONVEXITY_SAMPLES - 1);
            }
        }
    }
    if zero == CONVEXITY_SAMPLES {
        return Err(BlendError::SmoothEdge(edge));
    }
    if inner_zero || (convex > 0 && concave > 0) {
        return Err(BlendError::Unsupported(BlendUnsupported::RunOut(edge)));
    }
    Ok(Opening {
        convex: convex > 0,
        run_outs: [ends_open[0].is_none(), ends_open[1].is_none()],
    })
}

/// The side the edge opens to at t, convex or not; empty where it does not open: within the tolerance of the edge the
/// angle of the opening times the radius is zero, the contact points lie closer than it.
fn opening_at(e: EdgeRef<'_>, t: f64, radius: f64) -> Option<bool> {
    let opens = |angle: f64| classify(angle * radius, e.tolerance()) == Comparison::Greater;
    match e.convexity(t) {
        Convexity::Convex(angle) if opens(angle) => Some(true),
        Convexity::Concave(angle) if opens(angle) => Some(false),
        _ => None,
    }
}

/// The faces of an edge with two lanes.
fn faces(edge: EdgeRef<'_>) -> Vec<FaceId> {
    edge.faces().map(|f| f.id()).collect()
}

/// Whether `f` continues the blend along `e` at their common vertex `v`: `f` is an edge with two lanes in different
/// faces that is not smooth and opens to the same side at `v`; its tangent continues that of `e` (the angle between
/// them times the lever L = r / cos(φ/2) at most the tolerance of `v`, at least the angular resolution, with φ the
/// opening there: by that lever the cross sections of both blends move apart); each of its faces is a face of `e` or
/// joins one across smooth edges at `v`, and every other edge at `v` is smooth, a change of support and not an end; or
/// both faces of `f` lie on the supports of `e`, whatever else ends at `v`.
/// A stored smooth flag proves the join; without it the geometric opening at `v` decides it. A conservative flag
/// left by an earlier operation must not change which chain is propagated or linked from explicit selections.
fn continues(world: &World, e: EdgeId, f: EdgeId, v: VertexId, radius: f64) -> bool {
    continues_within(world, e, f, v, radius, None)
}

/// [`continues`], and where the tangents of `e` and `f` really kink at `v` by no more than `kink`, that kink taken as
/// tangent, also at every other edge at `v` that would have to be smooth. A tangent join with a side edge that is not
/// smooth stays no join: the kink is what this admits, not a worse smoothness of the supports.
fn continues_within(world: &World, e: EdgeId, f: EdgeId, v: VertexId, radius: f64, kink: Option<f64>) -> bool {
    let (ea, fa) = (world.edge(e), world.edge(f));
    if e == f || fa.lanes().count() != 2 || fa.is_smooth() || fa.is_slit() {
        return false;
    }
    let (te, de) = ea.leaving(v);
    let (tf, df) = fa.leaving(v);
    let (oe, of) = (ea.convexity(te), fa.convexity(tf));
    let phi = match (oe, of) {
        (Convexity::Convex(a), Convexity::Convex(_)) | (Convexity::Concave(a), Convexity::Concave(_)) => a,
        _ => return false,
    };
    let lever = radius / cos(phi / 2.0);
    let allowed = larger_exact(
        world.vertex(v).tolerance() / lever,
        ANGULAR_RESOLUTION,
        "an angle of the tolerance and the angular resolution that bounds it from below; a tie changes nothing",
    );
    let angle = de.angle(-df);
    let within = match classify(angle, allowed) {
        // Within the angle the tolerance allows, the tangents continue each other. An angle is not negative.
        Comparison::Less | Comparison::Within => None,
        // At exactly the angle the kink is admitted.
        Comparison::Greater => match kink {
            Some(k) if compare_with_tolerance(angle, k, ANGULAR_RESOLUTION) != Comparison::Greater => kink,
            _ => return false,
        },
    };
    let (fe, ff) = (faces(ea), faces(fa));
    // Boolean assembly may conservatively leave the smooth flag unset. At a chain joint the geometric opening
    // at this vertex decides whether the supports join tangentially, as it does for the other incident edges.
    let smooth_at_joint = |edge: EdgeRef<'_>| {
        edge.is_smooth() || {
            let (t, _) = edge.leaving(v);
            edge.lanes().count() == 2
                && !edge.is_slit()
                && match edge.convexity(t) {
                    Convexity::Smooth => true,
                    // At exactly the angle the kink is admitted, as it is for the tangents of the chain above.
                    Convexity::Convex(a) | Convexity::Concave(a) => within.is_some_and(|within| {
                        compare_with_tolerance(a, within, ANGULAR_RESOLUTION) != Comparison::Greater
                    }),
                }
        }
    };
    // Across smooth edges at `v` from the faces of `e`: through more than one where an earlier round ends there, whose
    // pieces lie around the vertex between the support they left and the support they run on.
    let smooth_neighbours = |face: FaceId| {
        let mut reached = fe.clone();
        let mut next = 0;
        while let Some(&g) = reached.get(next) {
            next += 1;
            for x in world.vertex(v).edges() {
                if x.id() != e && x.id() != f && x.faces().any(|h| h.id() == g) && smooth_at_joint(x) {
                    for h in x.faces().map(|h| h.id()) {
                        if !reached.contains(&h) {
                            reached.push(h);
                        }
                    }
                }
            }
        }
        reached.contains(&face)
    };
    // Both faces of `f` on the supports of `e`: the blend goes on along them, and what else ends at `v` parts the
    // supports there at most, as a hole does that crosses a contact curve (the rim of a hole touching the chain, a slot
    // across the rim of a plate, each cutting the edge in two). Rejected: asking for edges along the chain only, which
    // leaves out a slot, whose walls meet the rim across it, in the same blend.
    let tol = world.vertex(v).tolerance();
    let on_a_support = |face: FaceId| {
        fe.iter().any(|&g| {
            g == face
                || world
                    .face(g)
                    .surface()
                    .coincides_over(world.face(face).surface(), radius, tol)
        })
    };
    if ff.iter().all(|&g| on_a_support(g)) {
        return true;
    }
    if !ff.iter().all(|&g| fe.contains(&g) || smooth_neighbours(g)) {
        return false;
    }
    world
        .vertex(v)
        .edges()
        .all(|x| x.id() == e || x.id() == f || smooth_at_joint(x))
}

/// True if a face of `e` meets itself at `v`: an edge there that is not blended has both lanes in that face at two
/// places of it ([`pm_topology::EdgeRef::lies_at_two_places`]), as a piece of the side edge of a ring whose side face
/// has both rims on it does after a notch into a corner of the ring. The face is then a support of the blend at one
/// place and the face beyond the vertex at the other, which caps the sheet, and the sewing tells the support from the
/// cap by the face ([`BlendUnsupported::Vertex`]).
///
/// Decision: refused before the search for the sheet, as a configuration at the vertex the sewing does not resolve.
/// The sewing took the cap for the support and left the sheet open, or rerouted the face across both of its places and
/// lost a lane it had removed. Rejected: telling support and cap apart by their places in the face, which every step
/// of the sewing would have to carry where it carries a face now.
///
/// # Cost
/// The lanes of the edges at `v`; per edge with both lanes in a face of `e` its places.
fn meets_itself_at(world: &World, edges: &BTreeMap<EdgeId, Chosen>, e: EdgeId, v: VertexId) -> bool {
    let faces: Vec<FaceId> = world.edge(e).faces().map(|f| f.id()).collect();
    world.vertex(v).edges().any(|x| {
        let mut lanes = x.lanes();
        !edges.contains_key(&x.id())
            && matches!((lanes.next(), lanes.next()), (Some(a), Some(b))
                if a.face().id() == b.face().id() && faces.contains(&a.face().id()))
            && x.lies_at_two_places()
    })
}

/// True if `e` goes on at `v` almost along itself in an edge with none of its faces, and the only other edges at `v` run
/// across it between their faces in slight creases, at least one of them not smooth ([`BlendUnsupported::Crease`]).
///
/// Only for a section that rolls a ball: a chord has no ball that reaches over the crease, and its plane ends on the
/// faces of the crease like on any others (library part 00103513: a corner edge below two chamfers of 10 by 4 mm).
///
/// Decision: decided before the search for the sheet, which would fail in any case and spend up to a second per pair
/// of faces on it: the blends cross each other and the faces beyond at a shallow angle, where the subdivision for the
/// start points gives up. Rejected: taking the end as a cap, which leaves the gap at a ridge open; and ending at the
/// cross section, whose plane the contact curves do not reach on their supports, since it leans against the crease.
///
/// # Cost
/// The tangents and openings of the edges at the vertex.
fn ends_in_a_crease(world: &World, e: EdgeId, v: VertexId) -> bool {
    let edge = world.edge(e);
    let own = faces(edge);
    let slight = |angle: f64| compare_with_tolerance(angle, CREASE_ANGLE, ANGULAR_RESOLUTION) != Comparison::Greater;
    let vertex = world.vertex(v);
    // Whether a face goes on first, which takes no evaluation: at most vertices of a chain one does.
    let goes_on = |f: EdgeRef<'_>| {
        f.id() != e
            && f.lanes().count() == 2
            && !f.is_smooth()
            && !f.is_slit()
            && !faces(f).iter().any(|x| own.contains(x))
            && {
                let (_, leaving) = edge.leaving(v);
                let (_, tangent) = f.leaving(v);
                slight(leaving.angle(-tangent))
            }
    };
    let Some(next) = vertex.edges().find(|&f| goes_on(f)) else {
        return false;
    };
    let across: Vec<EdgeRef<'_>> = vertex.edges().filter(|x| x.id() != e && x.id() != next.id()).collect();
    let creased = |x: &EdgeRef<'_>| {
        let (t, _) = x.leaving(v);
        match x.convexity(t) {
            Convexity::Convex(a) | Convexity::Concave(a) => slight(a),
            Convexity::Smooth => false,
        }
    };
    !across.is_empty()
        && across
            .iter()
            .all(|x| x.lanes().count() == 2 && (x.is_smooth() || creased(x)))
        && across.iter().any(|x| !x.is_smooth() && creased(x))
}

/// The largest angle at which an edge goes on and a crease lies across a chain for [`ends_in_a_crease`], in radians: 30
/// degrees. A rectangle swept along a line and an arc tangent to it creases by up to 17 degrees at a twist of 90 degrees
/// (measured on a part of 59 by 24 mm with a radius of 62 mm), and the balls of the blends reach over the crease from
/// both sides up to this angle. A round value above it, far from the sharp edges that cap a blend.
const CREASE_ANGLE: f64 = std::f64::consts::PI / 6.0;

/// The largest kink at a vertex over which a blend with propagation goes on along the next edge, in radians: 5 degrees,
/// between the tangents of both edges and across the edge between their side faces.
///
/// Decision: propagation asks a wider question than whether two edges form one chain. The rounds of edges that meet at
/// such a kink stay two rounds that meet in a mitre ([`links`] and [`continues`] stay exact), but the second edge is
/// rounded although it was not named, as the library shows. Library parts 00735595 (2.2 degrees) and 00480438 (3.0 and
/// 3.6 degrees) were built with these edges rounded, their volumes and areas then agreeing with the reference to the
/// tolerance of its figures, and in library part 00595981 the kinks at both ends of the arc left out are 2.6 and 3.3
/// degrees; library part 00326008 (16.2 degrees) was built with the next edge sharp. So the true
/// limit lies between 3.6 and 16.2 degrees and no part tells where: this is a round value just above the lower bound,
/// which rounds no more than the evidence asks for. Rejected: naming the unnamed edges in the translation of the
/// programs, which would hide a rule of the operation from every other caller; raising the exact tolerance of a
/// tangent, which would fuse the rounds at the kink into one chain, and the mitre the reference shows would be lost.
const PROPAGATION_ANGLE: f64 = std::f64::consts::PI / 36.0;

/// Adds every edge that `admit` admits and that continues a chain at a vertex where it is the only edge that does,
/// until none is added. An edge whose own check fails ends the chain there; per end of an edge where that happens,
/// the failure of the check is returned (see [`Chain::refused`]).
///
/// Decision: the failure is kept, not raised. The end of the chain there is decided in phase B like every other end,
/// and only where no face caps it and no end face closes it does the blend fail, with this failure: the reason why the
/// chain does not go on, not the symptom at its end. The round of r = 1 of an edge between a plane and a torus after
/// rounds of r = 29 and 11 (bug report 2026-10-30-130238) ends at a vertex where the edge between the round of r = 11
/// and the torus continues it tangentially, its opening falling from 1.5708 at its start to 2.48e-7 at its far end, a
/// run-out phase A does not support; the edge caps nothing, no face caps the blend, and it failed with `NoCap` at the
/// vertex, which names no reason. Rejected: raising the failure here at once, which would fail chains whose end a face
/// caps; and leaving the failure out, which leaves the user with the symptom.
fn grow(
    world: &World,
    edges: &mut BTreeMap<EdgeId, Chosen>,
    admit: impl Fn(EdgeId) -> bool,
) -> BTreeMap<End, BlendError> {
    let mut refused = BTreeMap::new();
    let mut queue: Vec<EdgeId> = edges.keys().copied().collect();
    while let Some(e) = queue.pop() {
        let blended = edges[&e].clone();
        let vertices: Vec<VertexId> = world.edge(e).vertices().map(|v| v.id()).collect();
        for v in vertices {
            let candidates: Vec<EdgeId> = world
                .vertex(v)
                .edges()
                .map(|f| f.id())
                .filter(|&f| {
                    f != e
                        && !edges.contains_key(&f)
                        && continues_within(world, e, f, v, blended.radius, Some(PROPAGATION_ANGLE))
                })
                .collect();
            let [f] = candidates[..] else {
                continue;
            };
            if !admit(f) {
                continue;
            }
            match check_for(&blended.section, world, f, blended.radius, blended.section.min_size()) {
                // A continuation that runs out goes into the chain only where its ball fits (a mitre of two rounds of
                // the radius of the blend runs out, but the offsets of its supports are their axes) and its band does
                // not fold: otherwise the chain ends before it, as for any failed check.
                Ok(opening)
                    if opening.run_outs != [false, false]
                        && edge_blend(world, f, &blended.section, blended.opening.convex, opening.run_outs)
                            .map_or(true, |b| b.band_folds(world.edge(f).t0(), world.edge(f).t1()).is_some()) =>
                {
                    let at_end = world.edge(e).end().is_some_and(|x| x.id() == v);
                    refused.insert((e, at_end), BlendError::Unsupported(BlendUnsupported::RunOut(f)));
                }
                Ok(opening) if opening.convex == blended.opening.convex => {
                    edges.insert(
                        f,
                        Chosen {
                            opening,
                            given: None,
                            ..blended.clone()
                        },
                    );
                    queue.push(f);
                }
                Ok(_) => {}
                Err(error) => {
                    let at_end = world.edge(e).end().is_some_and(|x| x.id() == v);
                    refused.insert((e, at_end), error);
                }
            }
        }
        queue.sort_unstable_by(|a, b| b.cmp(a));
        queue.dedup();
    }
    refused
}

/// An end of an edge: the edge and whether it is its end (t1) rather than its start (t0).
pub(super) type End = (EdgeId, bool);

/// The links between edges to blend that continue each other at a vertex: per end of an edge the end of the other
/// edge it continues into. An end with more than one candidate is an end of a chain.
///
/// # Errors
/// [`BlendError::ChainConflict`] for linked edges with different cross sections; a chord swapped along an edge that runs
/// against the other is the same cross section.
fn links(world: &World, edges: &BTreeMap<EdgeId, Chosen>) -> Result<BTreeMap<End, End>, BlendError> {
    let mut vertices: BTreeSet<VertexId> = BTreeSet::new();
    for &e in edges.keys() {
        vertices.extend(world.edge(e).vertices().map(|v| v.id()));
    }
    let mut links = BTreeMap::new();
    for v in vertices {
        let ends: Vec<End> = edges
            .keys()
            .flat_map(|&e| {
                let edge = world.edge(e);
                let mut at = Vec::new();
                if edge.start().map(|s| s.id()) == Some(v) {
                    at.push((e, false));
                }
                if edge.end().map(|s| s.id()) == Some(v) {
                    at.push((e, true));
                }
                at
            })
            .collect();
        for &a in &ends {
            let partners: Vec<End> = ends
                .iter()
                .copied()
                .filter(|&b| b != a && continues(world, a.0, b.0, v, edges[&a.0].radius))
                .collect();
            if let [b] = partners[..] {
                // Two ends of the same kind: the edges run against each other through the vertex, and the side that is
                // left of one is right of the other. Their sections then describe one chord swapped.
                let (first, second) = (&edges[&a.0].section, &edges[&b.0].section);
                let opposed = a.1 == b.1;
                if first != second && !(opposed && *first == BlendSection::swapped(second)) {
                    return Err(BlendError::ChainConflict(v));
                }
                links.insert(a, b);
            }
        }
    }
    let both: BTreeMap<End, End> = links
        .iter()
        .filter(|&(a, b)| links.get(b) == Some(a))
        .map(|(&a, &b)| (a, b))
        .collect();
    Ok(both)
}

/// The chains as paths through the links: from every end without a link, then the cycles, each from its smallest
/// edge in the direction of that edge.
fn order(world: &World, edges: &BTreeMap<EdgeId, Chosen>, links: &BTreeMap<End, End>) -> Vec<Chain> {
    let mut done: BTreeSet<EdgeId> = BTreeSet::new();
    let mut chains = Vec::new();
    let vertex_of = |(e, at_end): End| {
        let edge = world.edge(e);
        if at_end { edge.end() } else { edge.start() }
            .expect("an edge with a link has vertices")
            .id()
    };
    let walk = |first: EdgeId, forward: bool, done: &mut BTreeSet<EdgeId>| {
        let mut list = vec![first];
        let mut along = BTreeMap::from([(first, forward)]);
        let mut joints = Vec::new();
        done.insert(first);
        let mut at: End = (first, forward);
        let mut closed = false;
        while let Some(&next) = links.get(&at) {
            joints.push(Joint {
                vertex: vertex_of(at),
                ends: [at, next],
            });
            if next.0 == first {
                closed = true;
                break;
            }
            if !done.insert(next.0) {
                break;
            }
            list.push(next.0);
            // Entered at its start, an edge runs along the walk.
            along.insert(next.0, !next.1);
            at = (next.0, !next.1);
        }
        let ring = world.edge(first).is_ring();
        (list, along, joints, closed || ring)
    };
    let starts: Vec<End> = edges
        .keys()
        .flat_map(|&e| [(e, false), (e, true)])
        .filter(|end| !links.contains_key(end))
        .collect();
    for (e, at_end) in starts {
        if done.contains(&e) || world.edge(e).is_ring() {
            continue;
        }
        let (list, along, joints, closed) = walk(e, !at_end, &mut done);
        chains.push(chain(edges, list, along, joints, closed));
    }
    for &e in edges.keys() {
        if !done.contains(&e) {
            let (list, along, joints, closed) = walk(e, true, &mut done);
            chains.push(chain(edges, list, along, joints, closed));
        }
    }
    chains
}

/// The chain of `list` with the cross section and the opening of its first edge, shared by all by the links. Its
/// direction is that of the edge among them the caller gave first, along its own parameter, so that it does not depend
/// on the order in which the walk found its edges (`along`, each edge along the walk); on a closed chain too.
fn chain(
    edges: &BTreeMap<EdgeId, Chosen>,
    list: Vec<EdgeId>,
    along: BTreeMap<EdgeId, bool>,
    joints: Vec<Joint>,
    closed: bool,
) -> Chain {
    let first = &edges[&list[0]];
    let reference = list.iter().filter_map(|e| edges[e].given.map(|rank| (rank, *e))).min();
    let turned = reference.is_some_and(|(_, e)| !along[&e]);
    // The section is read in the direction of the reference, whose own it is; edges against it may name it swapped.
    let section = reference.map_or_else(|| first.section.clone(), |(_, e)| edges[&e].section.clone());
    Chain {
        runs_along: along.into_iter().map(|(e, a)| (e, a != turned)).collect(),
        section,
        radius: first.radius,
        convex: first.opening.convex,
        run_outs: list.iter().map(|e| (*e, edges[e].opening.run_outs)).collect(),
        edges: list,
        joints,
        closed,
        refused: BTreeMap::new(),
    }
}

/// The number of chain ends at a mixed vertex at which `MixedOrder::MinorityFirst` takes the chain of the other
/// convexity first: three, the corner of a box or the foot of a web with one convex and two concave edges, where one
/// convexity stands alone. With more ends a corner has no single deviating chain, and the rule falls back to convex
/// first.
pub const MINORITY_ENDS: usize = 3;

/// The rounds of the blend: one with all chains where no chains of different convexity end at a common vertex;
/// otherwise two, all chains of one convexity in each, the first by `order`. Since every chain of a round has one
/// convexity, a vertex of a round is then an end, a mitre or a corner.
///
/// A vertex is mixed where chains of both convexities end. `MinorityFirst` takes at every mixed vertex with
/// [`MINORITY_ENDS`] chain ends the convexity of the one chain that deviates there first; where the vertices disagree
/// or none has a minority, the convex chains go first, as with `ConvexFirst`.
///
/// Overlapping strips of different convexity, which only phase B finds, split the chains with [`split_rounds`].
///
/// # Cost
/// O(edges · joints) per chain for its ends, O(ends · log ends) to count them.
pub(super) fn rounds(world: &World, chains: Vec<Chain>, order: MixedOrder) -> Vec<Vec<Chain>> {
    // Per vertex the number of chain ends there, concave and convex.
    let mut ends: BTreeMap<VertexId, [usize; 2]> = BTreeMap::new();
    for chain in &chains {
        for v in chain.end_vertices(world) {
            ends.entry(v).or_default()[usize::from(chain.convex)] += 1;
        }
    }
    let mixed: Vec<[usize; 2]> = ends
        .into_values()
        .filter(|&[concave, convex]| concave > 0 && convex > 0)
        .collect();
    if mixed.is_empty() {
        return vec![chains];
    }
    let convex_first = match order {
        MixedOrder::ConvexFirst => true,
        MixedOrder::ConcaveFirst => false,
        MixedOrder::MinorityFirst => {
            let votes: BTreeSet<bool> = mixed
                .iter()
                .filter(|&&[concave, convex]| concave + convex == MINORITY_ENDS)
                .map(|&[concave, convex]| convex < concave)
                .collect();
            match votes.into_iter().collect::<Vec<bool>>()[..] {
                [convex] => convex,
                _ => order.convex_first(),
            }
        }
    };
    split_rounds(chains, convex_first)
}

/// The two rounds of `chains` by their convexity, the convex ones first if `convex_first`, each in the order of
/// `chains`.
///
/// # Preconditions
/// `chains` has chains of both convexities.
pub(super) fn split_rounds(chains: Vec<Chain>, convex_first: bool) -> Vec<Vec<Chain>> {
    let (first, second): (Vec<Chain>, Vec<Chain>) = chains.into_iter().partition(|c| c.convex == convex_first);
    assert!(
        !first.is_empty() && !second.is_empty(),
        "chains split into rounds have both convexities"
    );
    vec![first, second]
}
