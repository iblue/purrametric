//! The re-blend: a new round whose ball does not fit an older, smaller round in its way rebuilds that round around
//! itself. The older round is taken out of the body, the sharp edges under it come back ([`unblend`]), the new round
//! is built on them, and the older round is built again on the result, where it rolls around the new round as its rim
//! over any smooth edge. The result is the body that the two rounds in the opposite order give.
//!
//! A ball of radius r cannot roll onto a convex round of a smaller radius: its contact curve ends at the smooth edge of
//! that round. So no sheet of the new round closes on the body as it is; yet the shape is well defined. The vertical
//! edge of a plate whose rim is rounded with 6.35 gets a round of 12.7: the new cylinder runs up to the height of the
//! rim round, and the rim round goes on around it as a torus of major radius 12.7 − 6.35 and tube 6.35, in place of the
//! mitre it had at the old corner.
//!
//! A chamfer measured from its edge has its contact points at given distances from it. The older round built again may
//! cut its face off before a contact point, but where it takes the whole support beside the chamfer, the face goes on
//! beyond that point until it meets the round. Such a result is none (`chord::keep_to_their_chords`).
//!
//! The phases of the blend do the work of both rounds; this module only adds the step before them. A blend stays a
//! sheet sewn into the body: the older round is one more round of the same operation, after the new one.
//!
//! The re-blend is asked only after the plain blend failed with an error that may come from an older round
//! (`BlendError::may_reach_an_older_round`) and [`older_rounds`] finds one in the way of a chain, and by the fillet
//! feature only after every overflow failed, so that a body the plain blend closes keeps exactly that result.
//!
//! Blends are taken out in two ways that give the same solid where both have a result. [`unblend`] grows the two
//! supports of each band to one sharp vertex per end and rewrites the body in place, so that its faces, edges and
//! vertices away from the blends keep their IDs; it needs the faces around every end to meet in one point.
//! [`unblend_beside`] lets every face around the blends grow on its surface until it meets the others, as the patch
//! of deleted faces does ([`crate::patch`]), and builds a new body beside the old one; it takes out a band whose end
//! ran over a corner of its support and a band another face stands on, within what the patch closes. Both read the
//! bands the same way ([`read_bands`]) and return them the same way ([`Unblended`]).

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use pm_face_algorithms::settle_uncertain;
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{AtDistance, BranchEnds, Hints, MeetingPoint, PROJECTION_TARGET, SearchRegion};
use pm_geometry::{BlendSection, Carrier, CurveEval, PCurve, PCurveEval, RunCourse, Surface, SurfaceEval};
use pm_naming::Name;
use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, Vec3, classify, compare_exact, compare_parameters, compare_with_tolerance,
    equal_exact, floored_tolerance, larger_exact, larger_tolerance, largest_exact, same_parameter, smaller_exact,
    smallest_exact,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{
    BlendCall, BlendKind, BlendSide, Direction, EdgeId, FaceId, Facing, LaneId, LaneSpec, LoopReroute, VertexId, World,
};

use super::course::{Control, ControlPlace, SectionCourses};
use super::definition::Chain;
use super::sheet::AcrossTheData;
use super::stitch::{align, merge_extension};
use super::trace::{Continuations, beyond_vertex};
use crate::patch::{self, PatchError, Patched};
use crate::skin::SkinError;

/// How far the search for a sharp edge goes beyond the blend on top of it, as a multiple of the largest size of its
/// cross section (the radius of a round, the larger offset of a chamfer): the sharp vertex lies r · tan(θ/2) beyond the
/// end of the contact curve, with θ the turning angle of the faces, and 64 covers a turn of 178 degrees, the sharpest
/// spike a round of a model is seen on. A sharper one fails as not found. A ball that stands still on a round lies that
/// far from the vertex of the edge beside it as well.
pub(crate) const SHARP_EDGE_REACH: f64 = 64.0;

/// The points at which a cross curve of a round is sampled: an arc is known by three points on one sphere.
const CROSS_SAMPLES: usize = 3;

/// The part of a band that one of its faces covered ([`Spine::parts`]): its lower share and its higher one, the face
/// and its name.
pub(crate) type Part = ([f64; 2], FaceId, Option<Name>);

/// A blend taken out of a body, to be built again: the sharp edges it stands on, its cross section, its supports, its
/// name and the courses of its run.
///
/// Invariant: `edges` is not empty; the edges are sharp edges of one body between `supports[0]` and `supports[1]`; with
/// courses of an open run the edges are one open path in the order of the run, along which the lane of `supports[0]`
/// runs on each, with courses of a closed run one closed edge whose vertex is the place where the run closes
/// ([`Spine::in_run_order`]). Established by [`unblend`], which makes one edge per blend and puts that vertex on the
/// edge of a closed run, and by the local operation, which finds the edges between the supports in its result and puts
/// them in that order.
#[derive(Clone, Debug)]
pub(crate) struct Spine {
    /// The face of the blend in the body it was taken out of, the first of `faces`.
    pub round: FaceId,
    /// The faces of the band there, in the order of its run.
    pub faces: Vec<FaceId>,
    /// The sharp edges under the blend.
    pub edges: Vec<EdgeId>,
    /// The cross section of the blend as its face recorded it: read in a direction that has `supports[0]` on its left,
    /// seen from outside the material ([`pm_topology::BlendSide`]).
    pub section: Arc<BlendSection>,
    /// The faces the blend stands on, on its left and on its right.
    pub supports: [FaceId; 2],
    /// The call that built the blend, as its face records it ([`BlendKind::call`]).
    pub call: BlendCall,
    /// The name of the blend, which its new faces keep.
    pub name: Option<Name>,
    /// The courses of the run of the blend as its faces recorded them ([`pm_geometry::Law::Stretch`]): that of the size
    /// and that of the rho of a conic, each read in the direction that has `supports[0]` on its left, from the share 0
    /// at the start of the run; `section` holds the largest value of each ([`BlendSection::with_runs_held`]). Empty for
    /// a blend without a course.
    pub courses: [Option<Arc<RunCourse>>; 2],
    /// The faces of the band as they were: per face the part of the band it covered, its lower share and its higher
    /// one, the face and its name. A new face of the band takes the name of the old face whose part holds the middle of
    /// its own. For a run of a course the parts are the shares of the run its faces record, read like `courses`
    /// ([`name_parts`]); for a band of several faces without a course they are measured as shares of the length of its
    /// sharp edge from its start ([`Spine::share_at`], [`Spine::name_of_piece`]). Empty for a band of one face without a
    /// course, and for a ring without a course, which has no place to measure from.
    pub parts: Vec<Part>,
}

impl Spine {
    /// The cross section as the chain of the blend takes it, whose direction is that of the first of its edges
    /// ([`super::BlendChainSpec::section`]): as recorded where the lane of the left support on that edge runs along
    /// it, which puts that support on the left of the edge, with its sides exchanged otherwise
    /// ([`BlendSection::swapped`]).
    ///
    /// # Cost
    /// O(1); a clone of the courses of an exchanged chamfer.
    pub(crate) fn section_along_edges(&self, world: &World) -> Arc<BlendSection> {
        let lane = world
            .edge(self.edges[0])
            .lane_in(self.supports[0])
            .expect("the edges of a spine lie between its supports");
        match lane.direction() {
            Direction::Along => self.section.clone(),
            Direction::Against => BlendSection::swapped(&self.section),
        }
    }

    /// Whether the blend has a course along its run.
    ///
    /// # Cost
    /// O(1).
    pub(crate) fn has_courses(&self) -> bool {
        self.courses.iter().any(Option::is_some)
    }

    /// The edges of the spine in the order of its run: the path the lanes of `supports[0]` take along them, which run
    /// in the direction of the run, as that support lies on its left, the path of a chain of this one band
    /// ([`path_of`]) through all of its edges. A closed edge alone, from its vertex round to it again, is its own order:
    /// the run of a closed course goes around it from its vertex ([`unblend`]). None where they are no one open path
    /// and no such edge: a ring, which has no place where its run closes, a closed path of several edges, a gap or a
    /// branch.
    ///
    /// # Cost
    /// O(edges²), no geometry.
    pub(crate) fn in_run_order(&self, world: &World) -> Option<Vec<EdgeId>> {
        if let [e] = self.edges[..]
            && world.edge(e).is_closed()
        {
            return world.edge(e).lane_in(self.supports[0]).map(|_| vec![e]);
        }
        let lanes = left_lanes(world, &self.edges, |f| f == self.supports[0])?;
        if lanes.iter().any(|l| l.1.is_none()) {
            return None;
        }
        let [order] = <[Vec<EdgeId>; 1]>::try_from(path_of(&[lanes], false)?).ok()?;
        (order.len() == self.edges.len()).then_some(order)
    }

    /// The share of the length of the edges of the spine at their point nearest `point`, measured from the start of
    /// the path the lanes of `supports[0]` take along them, and that length.
    ///
    /// # Preconditions
    /// The edges are in the order of that path ([`path_of`]), each with a lane on `supports[0]`.
    ///
    /// # Errors
    /// None where a length does not converge.
    ///
    /// # Cost
    /// Per edge a length and a projection; the length up to the nearest point.
    pub(crate) fn share_at(&self, world: &World, point: Vec3) -> Option<(f64, f64)> {
        let mut lengths = Vec::with_capacity(self.edges.len());
        for &e in &self.edges {
            let edge = world.edge(e);
            lengths.push(edge.curve().length(edge.t0(), edge.t1()).ok()?);
        }
        let total: f64 = lengths.iter().sum();
        let nearest = self
            .edges
            .iter()
            .enumerate()
            .map(|(i, &e)| {
                let edge = world.edge(e);
                let (t, distance) = edge.curve().project(point, edge.t0(), edge.t1());
                (i, t, distance)
            })
            .min_by(|a, b| {
                compare_exact(
                    a.2,
                    b.2,
                    "the distances of a point to the edges of a path: the nearest of a list is any exact order",
                )
            })?;
        let (i, t, _) = nearest;
        let edge = world.edge(self.edges[i]);
        let from_t0 = edge.curve().length(edge.t0(), t).ok()?;
        let along = match edge.lane_in(self.supports[0])?.direction() {
            Direction::Along => from_t0,
            Direction::Against => lengths[i] - from_t0,
        };
        let before: f64 = lengths[..i].iter().sum();
        Some(((before + along) / total, total))
    }

    /// The part of the face `face` on the spine, as a face of its band covers it: the smallest and the largest share
    /// of the length of the edges of the spine at the vertices of the face ([`Spine::share_at`]).
    ///
    /// # Cost
    /// Per vertex of the face that of [`Spine::share_at`].
    fn part_of(&self, world: &World, face: FaceId) -> Option<[f64; 2]> {
        let shares: Vec<f64> = face_vertices(world, face)
            .into_iter()
            .map(|v| self.share_at(world, world.vertex(v).point()).map(|(share, _)| share))
            .collect::<Option<_>>()?;
        Some([
            smallest_exact(
                shares.iter().copied(),
                1.0,
                "shares of one path measured at the vertices of a face, the least of a list in any exact order",
            ),
            largest_exact(
                shares,
                0.0,
                "shares of one path measured at the vertices of a face, the largest of a list in any exact order",
            ),
        ])
    }

    /// The name a face of the blend of the spine takes where the blend builds it on the edge `piece` of `built`, a
    /// piece of the edges of the spine in `input`: the name of the face of the band as it was whose part holds the
    /// share of the spine at the middle of the piece ([`Spine::parts`] of a band without a course, measured on its sharp
    /// edge). None for a spine without such parts, or where no part holds the share within the linear resolution.
    ///
    /// # Cost
    /// An evaluation of the piece and [`Spine::share_at`] in `input`.
    pub(crate) fn name_of_piece(&self, built: &World, input: &World, piece: EdgeId) -> Option<Name> {
        if self.has_courses() || self.parts.is_empty() {
            return None;
        }
        let e = built.edges().try_get(piece).map(|_| built.edge(piece))?;
        let middle = e.curve().eval((e.t0() + e.t1()) / 2.0);
        let (share, length) = self.share_at(input, middle)?;
        // The linear resolution as a share of the length of the spine.
        let tol = LINEAR_RESOLUTION / length;
        let below = |a: f64, b: f64| match compare_with_tolerance(a, b, tol) {
            Comparison::Less => true,
            Comparison::Within | Comparison::Greater => false,
        };
        self.parts
            .iter()
            .find(|([lo, hi], _, _)| below(*lo, share) && below(share, *hi))
            .and_then(|(_, _, name)| name.clone())
    }

    /// Makes the closed edge of the spine of a closed run a ring again where the merge allows it
    /// ([`crate::merge::merge_edges_at`]: the edge alone at its vertex, over one period of its curve): its vertex marks
    /// where the run closes and carries no shape, and the blend of a ring is one band without a cross curve there. The
    /// ring keeps the range of the edge, which starts at that vertex, and the course is read from the start of the range
    /// ([`Spine::section_courses`]). Nothing for any other spine.
    ///
    /// # Cost
    /// A merge at one vertex: O(1) and the loops of the lanes of the edge.
    pub(crate) fn close_into_ring(&self, world: &mut World) {
        let closed = self.courses.iter().flatten().any(|c| c.is_closed());
        if let ([e], true) = (&self.edges[..], closed)
            && world.edge(*e).is_closed()
        {
            let vertex = world.edge(*e).start().expect("a closed edge has its vertex").id();
            crate::merge::merge_edges_at(world, vertex);
        }
    }

    /// The courses of the blend as a chain along its edges takes them: every control place of the courses of its run
    /// at the same share of the length of the edges, from the start of the run, with its value; the shares 0 and 1 at
    /// the vertices where the run starts and ends. A closed run starts and ends at the vertex of its closed edge, or at
    /// the start of the range of the ring that edge became ([`Spine::close_into_ring`]), and goes around in the
    /// direction of the lane of `supports[0]`: where that lane runs against the edge, the place at the share s of the
    /// run lies at the share 1 − s of the edge from its start, and the share 0 at its start either way. Empty courses
    /// for a blend without a course.
    ///
    /// # Preconditions
    /// With courses the edges are in the order of the run ([`Spine::in_run_order`]), or the ring the closed edge of a
    /// closed run became.
    ///
    /// # Cost
    /// O(control places · edges): the path is cloned per control place inside it.
    pub(crate) fn section_courses(&self, world: &World) -> SectionCourses {
        let Some(transition) = self.courses.iter().flatten().next().map(|c| c.transition()) else {
            return SectionCourses::default();
        };
        let lane = |e: EdgeId| {
            world
                .edge(e)
                .lane_in(self.supports[0])
                .expect("the edges of a spine lie between its supports")
        };
        let first = lane(self.edges[0]);
        // None on a ring, which is measured from the start of its range.
        let start = first.start_vertex().map(|v| v.id());
        let end = lane(self.edges[self.edges.len() - 1]).end_vertex().map(|v| v.id());
        // A path is measured from `start` on, whichever way it runs; a closed edge and a ring from their start along
        // them.
        let along = start != end || first.direction() == Direction::Along;
        let at_end = |vertex: Option<VertexId>, fraction: f64| match vertex {
            Some(vertex) => ControlPlace::Vertex(vertex),
            None => ControlPlace::Along {
                path: self.edges.clone(),
                from: None,
                fraction,
            },
        };
        let place = |share: f64| {
            let at = |end: f64| {
                compare_exact(
                    share,
                    end,
                    "a share of a control place as recorded, exactly 0 or 1 at an end of its run",
                ) == Ordering::Equal
            };
            if at(0.0) {
                at_end(start, 0.0)
            } else if at(1.0) {
                at_end(end, 1.0)
            } else {
                ControlPlace::Along {
                    path: self.edges.clone(),
                    from: start,
                    fraction: if along { share } else { 1.0 - share },
                }
            }
        };
        let controls = |course: &Option<Arc<RunCourse>>| -> Vec<Control> {
            course
                .iter()
                .flat_map(|c| c.samples())
                .map(|s| Control {
                    place: place(s.at),
                    value: s.value,
                })
                .collect()
        };
        SectionCourses {
            size: controls(&self.courses[0]),
            rho: controls(&self.courses[1]),
            transition,
        }
    }
}

/// The calls that built the blends `spines`, in the order in which they are built again: the blends that record one
/// call together ([`BlendCall`]), and those whose call is not known as one call per cross section. A call follows every
/// call it stands on. Of several that could come next it is the one of the lowest number, before them those not known
/// in the order of `spines`.
///
/// # Parameters
/// - `spines`: the blends, those not known the largest first where nothing else orders them: a ball rolls on over a
///   larger round where it cannot over a smaller one.
/// - `stands_on`: per blend the faces among those taken out that are supports of it.
///
/// # Cost
/// O(spines²) comparisons to group them, O(calls² · spines) lookups to order them.
pub(crate) fn calls<'s>(spines: &[&'s Spine], stands_on: impl Fn(&Spine) -> Vec<FaceId>) -> Vec<Vec<&'s Spine>> {
    let mut waiting: Vec<Vec<&Spine>> = Vec::new();
    for &spine in spines {
        let of_one_call = |other: &Spine| {
            other.call == spine.call && (spine.call != BlendCall::UNKNOWN || other.section == spine.section)
        };
        match waiting.iter_mut().find(|call| of_one_call(call[0])) {
            Some(call) => call.push(spine),
            None => waiting.push(vec![spine]),
        }
    }
    waiting.sort_by_key(|call| call[0].call);
    let mut ordered = Vec::with_capacity(waiting.len());
    while !waiting.is_empty() {
        let stands_on_a_waiting_call = |k: usize| {
            waiting[k].iter().flat_map(|spine| stands_on(spine)).any(|face| {
                let others = waiting.iter().enumerate().filter(|&(other, _)| other != k);
                others
                    .flat_map(|(_, call)| call)
                    .any(|other| other.faces.contains(&face))
            })
        };
        // Calls that stand on each other have no order; the lowest number goes first then.
        let next = (0..waiting.len()).find(|&k| !stands_on_a_waiting_call(k)).unwrap_or(0);
        ordered.push(waiting.remove(next));
    }
    ordered
}

/// What [`unblend`] did to the body.
#[derive(Clone, Debug, Default)]
pub(crate) struct Unblended {
    /// The sharp edges, one per blend, the largest size first; the order in which they are built again is that of
    /// their calls ([`calls`]).
    pub spines: Vec<Spine>,
    /// Per sharp vertex the vertex at the end of the contact curve that it stands for.
    pub vertices: BTreeMap<VertexId, VertexId>,
    /// The corner faces and end faces taken out with the blends they join.
    pub joints: Vec<Joint>,
    /// The chains of the blends, each with its bands in its order ([`BandChain`]); every spine is a band of one chain.
    pub chains: Vec<BandChain>,
}

impl Unblended {
    /// What was taken out with every face of the body the blends were taken out of named as `given` names it: the
    /// faces of the spines, of their parts, of the corner faces and end faces and of the chains. For blends taken out
    /// of a body whose faces stand for those of another (a working copy rebuilt under new IDs), in the IDs of that
    /// one. The sharp edges, the supports and the sharp vertices stay those of the body without the blends.
    ///
    /// # Cost
    /// O(faces taken out) calls of `given`.
    pub(crate) fn with_faces_as(mut self, given: impl Fn(FaceId) -> FaceId) -> Unblended {
        for spine in &mut self.spines {
            spine.round = given(spine.round);
            for face in &mut spine.faces {
                *face = given(*face);
            }
            for part in &mut spine.parts {
                part.1 = given(part.1);
            }
        }
        for joint in &mut self.joints {
            joint.face = given(joint.face);
            for end in &mut joint.ends {
                end.0 = given(end.0);
            }
        }
        for chain in &mut self.chains {
            for round in &mut chain.rounds {
                *round = given(*round);
            }
        }
        self
    }

    /// The names of the corner faces and end faces taken out, at their sharp vertices in the body they were taken out
    /// of ([`JointNames`]), for blends built again on that body.
    ///
    /// # Cost
    /// O(joints · log joints).
    pub(crate) fn joint_names(&self) -> JointNames {
        let mut names = JointNames::default();
        for joint in &self.joints {
            let Some(name) = &joint.name else { continue };
            match joint.corner {
                true => {
                    names.corners.insert(joint.vertex, name.clone());
                }
                false => {
                    for &(round, _) in &joint.ends {
                        names.ends.insert((joint.vertex, round), name.clone());
                    }
                }
            }
        }
        names
    }
}

/// A corner face or an end face taken out with the blends it joins ([`unblend`]): it has no sharp edge of its own, and
/// the ends of its blends stand on one sharp vertex.
///
/// Invariant: `ends` is not empty; each names a blend taken out by its face ([`Spine::round`]) and its end there, 0
/// at the start of its run and 1 at its end, as the lanes of the support on its left run ([`Spine::in_run_order`]).
/// Established by [`unblend`].
#[derive(Clone, Debug)]
pub(crate) struct Joint {
    /// A corner face where blends meet ([`BlendKind::Corner`]); an end face that closes one otherwise
    /// ([`BlendKind::End`]).
    pub corner: bool,
    /// The face, in the body it was taken out of.
    pub face: FaceId,
    /// Its name.
    pub name: Option<Name>,
    /// The sharp vertex its blends end at, in the body they were taken out of.
    pub vertex: VertexId,
    /// The blends across its lanes, each with its end there.
    pub ends: Vec<(FaceId, usize)>,
}

/// The names of the corner faces and end faces a blend builds again in the places of those taken out ([`Joint`]), by
/// the vertices of the body it builds on.
///
/// # Cost
/// Per entry a name and two IDs.
#[derive(Clone, Debug, Default)]
pub(crate) struct JointNames {
    /// Per vertex where blends meet, the name of the corner face there.
    pub corners: BTreeMap<VertexId, Name>,
    /// Per vertex at an end of a blend and the face of that blend taken out ([`Spine::round`]), the name of the end
    /// face there.
    pub ends: BTreeMap<(VertexId, FaceId), Name>,
}

/// Whether the blend face `f` joins blends rather than standing on supports: a corner face where blends meet
/// ([`BlendKind::Corner`]), or an end face that closes one ([`BlendKind::End`]).
fn is_joint(world: &World, f: FaceId) -> bool {
    matches!(world.face(f).blend(), Some(BlendKind::Corner | BlendKind::End))
}

/// The constant radius of the round `f`, if it is a round of a constant circular section.
fn radius_of(world: &World, f: FaceId) -> Option<f64> {
    match world.face(f).blend()? {
        BlendKind::Section(section, _) => section.constant_size(),
        BlendKind::Corner | BlendKind::End => None,
    }
}

/// Whether the round `f` is convex: its surface bends away from its outward normal, seen across it from a point of one
/// contact curve to the nearest point of the other, its cross section there. None if it has no two contact curves or
/// is flat within the resolution; none also for a face that is no blend.
///
/// # Cost
/// O(lanes) to find two contact curves, a projection onto a curve and two evaluations.
pub(super) fn round_is_convex(world: &World, f: FaceId) -> Option<bool> {
    let face = world.face(f);
    face.blend()?;
    let surface = face.surface();
    let mut contacts = face.lanes().filter(|l| l.edge().is_smooth());
    let first = contacts.next()?;
    let across = first.partner()?.face().id();
    let second = contacts.find(|l| l.partner().is_some_and(|p| p.face().id() != across))?;
    let (a, b) = (first.edge(), second.edge());
    let uv = first.pcurve().eval((a.t0() + a.t1()) / 2.0);
    let here = surface.eval(uv.x, uv.y);
    let (t, _) = b.curve().project(here, b.t0(), b.t1());
    let outward = match face.facing() {
        Facing::Outward => surface.normal(uv.x, uv.y),
        Facing::Inward => -surface.normal(uv.x, uv.y),
    };
    match classify((b.curve().eval(t) - here).dot(outward), LINEAR_RESOLUTION) {
        Comparison::Less => Some(true),
        Comparison::Greater => Some(false),
        Comparison::Within => None,
    }
}

/// Whether `edge` of the round `f` is one of its cross curves, where it joins the next round of its chain: the centres
/// of the ball through its points, against the normals of `f`, are one point. Along a contact curve they move with
/// the ball.
///
/// # Cost
/// [`CROSS_SAMPLES`] evaluations of the curve of the lane and the normal of the surface.
fn is_cross_curve(world: &World, f: FaceId, edge: EdgeId, radius: f64) -> bool {
    let e = world.edge(edge);
    let Some(lane) = e.lane_in(f) else { return false };
    let surface = world.face(f).surface();
    let tol = floored_tolerance(e.tolerance());
    let share = |k: usize| (k + 1) as f64 / (CROSS_SAMPLES + 1) as f64;
    let at = |k: usize, side: f64| {
        let t = e.t0() + (e.t1() - e.t0()) * share(k);
        let uv = lane.pcurve().eval(t);
        surface.eval(uv.x, uv.y) + surface.normal(uv.x, uv.y) * (side * radius)
    };
    [1.0, -1.0]
        .iter()
        .any(|&side| (1..CROSS_SAMPLES).all(|k| at(0, side).coincides(at(k, side), 2.0 * tol)))
}

/// The older rounds in the way of a new round of `chains`: at a vertex of a chain the faces of a constant circular
/// section whose radius is at most that of the chain, which its ball cannot roll onto, or, where they meet in a mitre
/// at that vertex, whose convexity is the opposite, as the chain ends on that mitre (a vertical concave edge below the
/// mitre of two rim rounds, where the rim rolls around the new round); and
/// the rounds that end on those at a mitre or continue them at a cross curve, since each stands only with the other.
/// Sorted by ID.
///
/// # Cost
/// O(edges of the chains) to find the seeds; per round of the result its lanes.
pub(super) fn older_rounds(world: &World, chains: &[Chain]) -> Vec<FaceId> {
    let mut rounds: BTreeSet<FaceId> = BTreeSet::new();
    for chain in chains {
        for &e in &chain.edges {
            for v in world.edge(e).vertices() {
                let on_a_mitre = v
                    .edges()
                    .any(|x| !x.is_smooth() && x.lanes().count() == 2 && x.faces().all(|f| f.blend().is_some()));
                for at in v.edges() {
                    for g in at.faces() {
                        let in_the_way = radius_of(world, g.id()).is_some_and(|rho| {
                            compare_with_tolerance(rho, chain.radius, LINEAR_RESOLUTION) != Comparison::Greater
                                || (on_a_mitre && round_is_convex(world, g.id()) == Some(!chain.convex))
                        });
                        if in_the_way {
                            rounds.insert(g.id());
                        }
                    }
                }
            }
        }
    }
    let mut stack: Vec<FaceId> = rounds.iter().copied().collect();
    while let Some(f) = stack.pop() {
        let Some(radius) = radius_of(world, f) else { continue };
        for e in world.face(f).edges() {
            for g in e.faces().map(|g| g.id()).filter(|&g| g != f) {
                if world.face(g).blend().is_none() || rounds.contains(&g) {
                    continue;
                }
                if !e.is_smooth() || is_cross_curve(world, f, e.id(), radius) {
                    rounds.insert(g);
                    stack.push(g);
                }
            }
        }
    }
    rounds.into_iter().collect()
}

/// One blend as read from its face, or the band of the faces of one run ([`bands`]).
///
/// Invariant: `faces` are the faces of the band in the order of its run, `face` the first, each with the part of the
/// run it covers, its lower share and its higher one; one face for a blend of no run, with the whole of it. `supports`
/// are two different faces outside the blends taken out, on the left and on the right of the blend ([`BlendSide`]),
/// for a band of a run of its run. `ends` holds the start of the band and its end, each with its contact curve's vertex
/// on each support, in the order of `supports`; empty for a ring between two closed contact curves, which a band of a
/// closed run is as well, its lower shares then in [0, 1) and its higher ones up to a run further. `size` is the
/// largest size of the sections of its faces, `call` the call the first of them records. `run` is what the faces record
/// of the course of their run; for a band of a run its shares are 0 and 1.
#[derive(Clone, Debug)]
struct Round {
    face: FaceId,
    faces: Vec<(FaceId, [f64; 2])>,
    section: Arc<BlendSection>,
    size: f64,
    supports: [FaceId; 2],
    ends: Option<[[VertexId; 2]; 2]>,
    run: Option<RunPart>,
    call: BlendCall,
}

/// What the face of a blend records of the course of its run ([`pm_geometry::Law::Stretch`]).
///
/// Invariant: at least one course; `shares` differ. Established by [`run_part`].
#[derive(Clone, Debug)]
struct RunPart {
    /// The course of the size and that of the rho of a conic, where the section has them.
    courses: [Option<Arc<RunCourse>>; 2],
    /// The shares of the run at the start and at the end of the face, in the direction its section reads.
    shares: [f64; 2],
}

/// What the cross section `section` of a face records of the course of its run: none for a section without a course
/// of a run; the courses and the shares of the run at the start and the end of its edge otherwise ([`RunPart`]). None,
/// as no band to take out, where a course is not a part of the course of a run (a law given with the section) or two
/// courses are parts at different shares.
///
/// # Cost
/// O(1).
fn run_part(section: &BlendSection) -> Option<Option<RunPart>> {
    let mut courses = [None, None];
    let mut shares: Option<[f64; 2]> = None;
    for (k, law) in section.laws().into_iter().enumerate() {
        let Some(law) = law else { continue };
        match law.of_run() {
            Some((course, f0, f1)) => {
                if shares.is_some_and(|known| {
                    !equal_exact(
                        &known,
                        &[f0, f1],
                        "the shares of one edge on its run, recorded from one arc length",
                    )
                }) {
                    return None;
                }
                shares = Some([f0, f1]);
                courses[k] = Some(course.clone());
            }
            None if law.is_constant() => {}
            None => return None,
        }
    }
    Some(shares.map(|shares| RunPart { courses, shares }))
}

/// The index of a side in the supports of a [`Round`]: the left one first.
fn slot(side: BlendSide) -> usize {
    match side {
        BlendSide::Left => 0,
        BlendSide::Right => 1,
    }
}

/// The blend `f` of the blends `out`, read from what its face records: its cross section ([`BlendKind::Section`]) and,
/// on every lane along a contact curve, the side of the support across it ([`BlendSide`]); every other lane is an end.
/// None if its face is no band between two supports: it has no cross section; a side has no lane, or lanes across two
/// faces, or across a blend taken out with it; both sides lie on one face; or the lanes of each side are not one run of
/// its one loop (a band that ends at vertices) or one whole loop of its two (a ring).
///
/// # Cost
/// O(lanes of the face).
fn read_round(world: &World, out: &BTreeSet<FaceId>, f: FaceId) -> Option<Round> {
    let face = world.face(f);
    let Some(blend @ BlendKind::Section(section, _)) = face.blend() else {
        return None;
    };
    let mut across: [Option<FaceId>; 2] = [None, None];
    for lane in face.lanes() {
        let Some(side) = lane.blend_side() else { continue };
        let other = lane.partner()?.face().id();
        if out.contains(&other) || other == f {
            return None;
        }
        match across[slot(side)] {
            Some(known) if known != other => return None,
            _ => across[slot(side)] = Some(other),
        }
    }
    let supports = [across[0]?, across[1]?];
    if supports[0] == supports[1] {
        return None;
    }
    let loops: Vec<_> = face.loops().collect();
    let ends = match loops[..] {
        [a, b] => {
            let whole = |l: pm_topology::LoopRef<'_>| -> Option<BlendSide> {
                let mut sides = l.lanes().map(|x| x.blend_side());
                let first = sides.next()??;
                sides.all(|s| s == Some(first)).then_some(first)
            };
            if whole(a)? == whole(b)? {
                return None;
            }
            None
        }
        [l] => {
            let lanes: Vec<_> = l.lanes().collect();
            let sides: Vec<Option<BlendSide>> = lanes.iter().map(|x| x.blend_side()).collect();
            let n = lanes.len();
            let begin = (0..n).find(|&i| sides[i].is_some() && sides[(i + n - 1) % n] != sides[i])?;
            let mut runs: Vec<(BlendSide, VertexId, VertexId)> = Vec::new();
            for k in 0..n {
                let i = (begin + k) % n;
                let Some(side) = sides[i] else { continue };
                let (start, end) = (lanes[i].start_vertex()?.id(), lanes[i].end_vertex()?.id());
                match runs.last_mut() {
                    Some(run) if run.0 == side && run.2 == start => run.2 = end,
                    _ => runs.push((side, start, end)),
                }
            }
            let [a, b] = runs[..] else { return None };
            // The lanes on the right run in the direction in which the section reads, those on the left against it: the
            // start of the band is where the run on the right begins and the one on the left ends.
            let (left, right) = match (a.0, b.0) {
                (BlendSide::Left, BlendSide::Right) => (a, b),
                (BlendSide::Right, BlendSide::Left) => (b, a),
                (BlendSide::Left, BlendSide::Left) | (BlendSide::Right, BlendSide::Right) => return None,
            };
            Some([[left.2, right.1], [left.1, right.2]])
        }
        _ => return None,
    };
    Some(Round {
        face: f,
        faces: vec![(f, [0.0, 1.0])],
        section: section.clone(),
        size: section.max_size(),
        supports,
        ends,
        run: run_part(section)?,
        call: blend.call()?,
    })
}

/// Whether the ends `a` and `b` of two blends are one: the same two vertices.
fn same_end(a: [VertexId; 2], b: [VertexId; 2]) -> bool {
    a == b || a == [b[1], b[0]]
}

/// Whether two shares of a run of the course `course` are one place: equal, recorded from one arc length, or on a
/// closed run one run apart, as the end of a part over the place where the run closes lies a run further along the run
/// or a run before against it ([`RunCourse::part`]) and the start and the end of the run are one place. The share a
/// run away is the other share with one run added or taken, as the part records it.
fn same_share(course: &RunCourse, a: f64, b: f64) -> bool {
    let one = |x: f64, y: f64| {
        equal_exact(
            &x,
            &y,
            "shares of one run recorded from one arc length, the one a run away with one run added or taken",
        )
    };
    one(a, b) || (course.is_closed() && (one(a, b + 1.0) || one(a, b - 1.0) || one(a + 1.0, b) || one(a - 1.0, b)))
}

/// Whether the blends `a` and `b` are faces of one run that follow each other on it: they record parts of one course
/// and meet at an end of each, at the same share of the run, which lies inside an open run.
///
/// # Cost
/// O(control places) to compare the courses.
fn follow_on_one_run(a: &Round, b: &Round) -> bool {
    let (Some(p), Some(q), Some(ea), Some(eb)) = (&a.run, &b.run, a.ends, b.ends) else {
        return false;
    };
    let Some(course) = p.courses.iter().flatten().next() else {
        return false;
    };
    if p.courses != q.courses {
        return false;
    }
    let inside = |share: f64| {
        course.is_closed()
            || (!equal_exact(&share, &0.0, "a share recorded at the start of its run is 0 exactly")
                && !equal_exact(&share, &1.0, "a share recorded at the end of its run is 1 exactly"))
    };
    (0..2).any(|i| {
        (0..2).any(|j| same_end(ea[i], eb[j]) && same_share(course, p.shares[i], q.shares[j]) && inside(p.shares[i]))
    })
}

/// The bands of the blends `rounds`: every blend of no run as it is, and the faces of one run that follow each other
/// on it ([`follow_on_one_run`]) as one band, read in the direction of the run: its supports those of each face in
/// that direction. On an open run the band goes from the share 0 of the run to the share 1, its ends the start of the
/// first face and the end of the last; on a closed run its faces follow each other all around it, the last on into the
/// first, and the band has no ends: a ring between its supports, like a ring of no run. The round split the edges of
/// its run at the control places, and those splits belong to it, not to the solid.
///
/// # Errors
/// The first face of a run whose faces are no such band: faces that do not follow each other from end to end of an
/// open run or all around a closed one, a face without ends on an open run or among several, or supports that change
/// along the run.
///
/// # Cost
/// O(rounds²) comparisons of their ends.
fn bands(rounds: Vec<Round>) -> Result<Vec<Round>, FaceId> {
    let n = rounds.len();
    let mut group: Vec<usize> = (0..n).collect();
    for i in 0..n {
        for j in 0..i {
            if group[i] != group[j] && follow_on_one_run(&rounds[i], &rounds[j]) {
                let (from, to) = (group[i], group[j]);
                for g in &mut group {
                    if *g == from {
                        *g = to;
                    }
                }
            }
        }
    }
    let mut members: BTreeMap<usize, Vec<Round>> = BTreeMap::new();
    for (round, g) in rounds.into_iter().zip(group) {
        members.entry(g).or_default().push(round);
    }
    members.into_values().map(band).collect()
}

/// The band of `members`, faces of one run or one blend of no run ([`bands`]).
///
/// # Errors
/// As for [`bands`].
fn band(mut members: Vec<Round>) -> Result<Round, FaceId> {
    let first = members.iter().map(|r| r.face).min().expect("a band has a face");
    let Some(run) = members[0].run.clone() else {
        return members.pop().ok_or(first);
    };
    let course = run
        .courses
        .iter()
        .flatten()
        .next()
        .expect("a part of a run records at least one course")
        .clone();
    let closed = course.is_closed();
    let several = members.len() > 1;
    // Every face read in the direction of the run: its lower share first, as recorded.
    let mut pieces: Vec<(f64, f64, Round)> = Vec::with_capacity(members.len());
    for mut round in members {
        let [f0, f1] = round.run.as_ref().ok_or(first)?.shares;
        // A face of a band has its two ends; only the one face around a closed run, a ring, has none.
        if round.ends.is_none() && (several || !closed) {
            return Err(first);
        }
        let along = compare_exact(f0, f1, "the shares of one edge on its run, recorded apart") == Ordering::Less;
        if !along {
            let [s0, s1] = round.supports;
            round.supports = [s1, s0];
            round.ends = round
                .ends
                .map(|ends| [[ends[1][1], ends[1][0]], [ends[0][1], ends[0][0]]]);
        }
        let (lo, hi) = if along { (f0, f1) } else { (f1, f0) };
        pieces.push((lo, hi, round));
    }
    // A part of a closed run over the place where it closes is recorded a run before or a run further
    // ([`RunCourse::part`]): taken by whole runs to a lower share in [0, 1), it is the same arc of the run. An open run
    // is in [0, 1] already.
    let in_first_run = |(lo, hi): (f64, f64)| -> (f64, f64) {
        let below = compare_exact(
            lo,
            0.0,
            "a share of a run as recorded, a run before where its part crosses the place where the run closes",
        );
        let beyond = compare_exact(
            lo,
            1.0,
            "a share of a run as recorded, a run further where its part crosses the place where the run closes",
        );
        match (closed, below, beyond) {
            (true, Ordering::Less, _) => (lo + 1.0, hi + 1.0),
            (true, _, Ordering::Equal | Ordering::Greater) => (lo - 1.0, hi - 1.0),
            _ => (lo, hi),
        }
    };
    pieces.sort_by(|a, b| {
        compare_exact(
            in_first_run((a.0, a.1)).0,
            in_first_run((b.0, b.1)).0,
            "shares of one run recorded from arc lengths apart",
        )
    });
    let at = |x: f64, end: f64| equal_exact(&x, &end, "a share recorded at an end of its run is that end exactly");
    let (head, tail) = (&pieces[0], &pieces[pieces.len() - 1]);
    // An open run from its start to its end; a closed one around, its last face on into its first.
    let whole = match closed {
        true => {
            same_share(&course, tail.1, head.0)
                && match (tail.2.ends, head.2.ends) {
                    (Some(t), Some(h)) => t[1] == h[0],
                    (None, None) => true,
                    _ => false,
                }
        }
        false => at(head.0, 0.0) && at(tail.1, 1.0),
    };
    let (supports, call) = (pieces[0].2.supports, pieces[0].2.call);
    let follow = pieces.windows(2).all(|w| {
        let (before, after) = (&w[0].2, &w[1].2);
        same_share(&course, w[0].1, w[1].0) && before.ends.zip(after.ends).is_some_and(|(b, a)| b[1] == a[0])
    });
    if !whole || !follow || pieces.iter().any(|(_, _, r)| r.supports != supports) {
        return Err(first);
    }
    let ends = match closed {
        true => None,
        false => Some([head.2.ends.ok_or(first)?[0], tail.2.ends.ok_or(first)?[1]]),
    };
    let size = largest_exact(
        pieces.iter().map(|(_, _, r)| r.size),
        0.0,
        "the largest sizes of the faces of one band as recorded, the largest of which; a tie is one",
    );
    let section = pieces[0].2.section.clone();
    Ok(Round {
        face: pieces[0].2.face,
        faces: pieces
            .iter()
            .map(|&(lo, hi, ref r)| {
                let (lo, hi) = in_first_run((lo, hi));
                (r.face, [lo, hi])
            })
            .collect(),
        section,
        size,
        supports,
        ends,
        run: Some(RunPart {
            courses: run.courses,
            shares: [0.0, 1.0],
        }),
        call,
    })
}

/// The bands of one chain of a blend taken out ([`unblend`]), in the order of the chain, as their faces ([`Spine::round`])
/// name them: each band reads in the direction of the chain, its left support ([`Spine::supports`]) on the left of it.
///
/// Invariant: `rounds` is not empty; the sharp edge of each band ends where that of the next begins, and that of the
/// last where that of the first begins where `closed`. Established by [`unblend`].
#[derive(Clone, Debug)]
pub(crate) struct BandChain {
    /// The faces of the spines of the bands, in the order of the chain.
    pub rounds: Vec<FaceId>,
    /// Whether the chain closes: its last band goes on into its first, or it is one ring.
    pub closed: bool,
}

/// Whether the end `end` of a band is a cross curve, which it can share with the next band of its chain: an edge
/// between two vertices. An end in one vertex is a point at which the band runs out.
fn is_cross_curve_end(end: [VertexId; 2]) -> bool {
    end[0] != end[1]
}

/// The band `round` read the other way: its supports, its ends and the sides of its section exchanged
/// ([`BlendSection::swapped`]).
///
/// # Preconditions
/// `round` has no course of a run, which reads in the direction its shares give.
fn read_backwards(mut round: Round) -> Round {
    assert!(
        round.run.is_none(),
        "a band of a run reads in the direction of its shares"
    );
    round.supports = [round.supports[1], round.supports[0]];
    round.ends = round
        .ends
        .map(|ends| [[ends[1][1], ends[1][0]], [ends[0][1], ends[0][0]]]);
    round.section = BlendSection::swapped(&round.section);
    round
}

/// The chains of the bands `rounds` ([`bands`]): bands follow each other on one chain where they share an end that is
/// a cross curve ([`same_end`], [`is_cross_curve_end`]); a chain is read from one of its ends, and every band of it in
/// that direction ([`read_backwards`] where its own reads the other way), so that its left support is on the left of
/// the chain. The direction of a band is recorded per blended edge, not per chain: the bands of one chain may read
/// either way, and their order along the chain tells which way. A chain is read from the end of the band with the
/// lowest face, at its start before its end, where it has no course; a band of a run reads in the direction its shares
/// give, and the chain with it. Bands of one chain that follow each other on the same two supports with one cross
/// section and no course are one band, as the faces of one run are: the cross curve between them carries no shape, and
/// its faces keep their names by their parts of its sharp edge ([`Spine::parts`]). A chain of bands that closes on one
/// pair of supports is a ring.
///
/// # Returns
/// The bands, each read in the direction of its chain, and the chains in the order of their bands.
///
/// # Errors
/// The first face of a band whose end is shared by more than one other band, or of a chain whose bands of a run read
/// against each other.
///
/// # Cost
/// O(bands²) comparisons of their ends.
fn chained(rounds: Vec<Round>) -> Result<(Vec<Round>, Vec<BandChain>), FaceId> {
    let n = rounds.len();
    // Per band and end, the band and end it shares that end with.
    let mut link: Vec<[Option<(usize, usize)>; 2]> = vec![[None, None]; n];
    for i in 0..n {
        for j in i + 1..n {
            let (Some(a), Some(b)) = (rounds[i].ends, rounds[j].ends) else {
                continue;
            };
            for (x, y) in [(0, 0), (0, 1), (1, 0), (1, 1)] {
                if is_cross_curve_end(a[x]) && same_end(a[x], b[y]) {
                    if link[i][x].is_some() || link[j][y].is_some() {
                        return Err(rounds[i].face);
                    }
                    link[i][x] = Some((j, y));
                    link[j][y] = Some((i, x));
                }
            }
        }
    }
    // The order of a chain entered at the band `first` by its end `at`: per band whether it reads along the chain, and
    // whether the chain closes.
    let walk = |first: usize, at: usize| -> (Vec<(usize, bool)>, bool) {
        let mut order = vec![(first, at == 0)];
        let (mut band, mut end) = (first, 1 - at);
        while let Some((next, entered)) = link[band][end] {
            if next == first {
                return (order, true);
            }
            order.push((next, entered == 0));
            (band, end) = (next, 1 - entered);
        }
        (order, false)
    };
    let reads_as_its_run = |order: &[(usize, bool)]| order.iter().all(|&(i, along)| along || rounds[i].run.is_none());
    let mut by_face: Vec<usize> = (0..n).collect();
    by_face.sort_by_key(|&i| rounds[i].face);
    let mut seen = vec![false; n];
    let mut orders: Vec<(Vec<(usize, bool)>, bool)> = Vec::new();
    for &i in &by_face {
        if seen[i] {
            continue;
        }
        // The ways in: the free ends of the chain, by the lowest face, at its start before its end; a chain without a
        // free end at this band, either way.
        let (order, closed) = walk(i, 0);
        // An open chain lies on both sides of this band.
        let mut members: Vec<usize> = order.iter().map(|&(k, _)| k).collect();
        if !closed {
            members.extend(walk(i, 1).0.iter().map(|&(k, _)| k));
        }
        let mut entries: Vec<(usize, usize)> = match closed {
            true => vec![(i, 0), (i, 1)],
            false => {
                let mut free: Vec<(usize, usize)> = members
                    .iter()
                    .flat_map(|&k| [(k, 0), (k, 1)])
                    .filter(|&(k, e)| link[k][e].is_none())
                    .collect();
                free.sort_by_key(|&(k, e)| (rounds[k].face, e));
                free
            }
        };
        entries.dedup();
        let chosen = entries
            .into_iter()
            .map(|(k, e)| walk(k, e))
            .find(|(order, _)| reads_as_its_run(order))
            .ok_or(rounds[i].face)?;
        for &(k, _) in &chosen.0 {
            seen[k] = true;
        }
        orders.push(chosen);
    }
    let mut slots: Vec<Option<Round>> = rounds.into_iter().map(Some).collect();
    let mut bands = Vec::with_capacity(n);
    let mut chains = Vec::with_capacity(orders.len());
    for (order, closed) in orders {
        let mut chain: Vec<Round> = Vec::with_capacity(order.len());
        for (k, along) in order {
            let round = slots[k].take().expect("a band is on one chain");
            let round = if along { round } else { read_backwards(round) };
            match chain.last_mut() {
                Some(last) if one_band(last, &round) => merge_into(last, round),
                _ => chain.push(round),
            }
        }
        let mut closed = closed;
        if closed && chain.len() > 1 && one_band(&chain[chain.len() - 1], &chain[0]) {
            let first = chain.remove(0);
            let last = chain.last_mut().expect("a chain of more than one band");
            merge_into(last, first);
            // The band that took the start of the chain in is its first again.
            chain.rotate_right(1);
        }
        if closed && chain.len() == 1 && chain[0].ends.is_some() {
            // A chain that closes on one pair of supports is a ring between them.
            chain[0].ends = None;
        }
        closed = closed || chain.iter().all(|r| r.ends.is_none());
        chains.push(BandChain {
            rounds: chain.iter().map(|r| r.face).collect(),
            closed,
        });
        bands.extend(chain);
    }
    Ok((bands, chains))
}

/// Whether the band `after` goes on from the band `before` as one band, both read in the direction of their chain: the
/// same two supports on the same sides, one cross section, and no course (the faces of a run are one band already).
fn one_band(before: &Round, after: &Round) -> bool {
    before.run.is_none() && after.run.is_none() && before.supports == after.supports && before.section == after.section
}

/// Appends the band `after` to the band `before`, which it goes on from ([`one_band`]): its faces after those of
/// `before`, its end the end of both.
fn merge_into(before: &mut Round, after: Round) {
    before.faces.extend(after.faces);
    before.ends = before.ends.zip(after.ends).map(|(b, a)| [b[0], a[1]]);
}

/// The lane of a left support along an edge, as a walk through a chain reads it: the edge, and the vertices at which
/// the lane starts and ends (none on a ring).
pub(crate) type LeftLane = (EdgeId, Option<VertexId>, Option<VertexId>);

/// The lanes of the left support on `edges` ([`LeftLane`]): on each edge the lane in a face `left` accepts. None where
/// an edge has no such lane.
///
/// # Cost
/// O(lanes of the edges).
pub(crate) fn left_lanes(world: &World, edges: &[EdgeId], left: impl Fn(FaceId) -> bool) -> Option<Vec<LeftLane>> {
    edges
        .iter()
        .map(|&e| {
            let lane = world.edge(e).lanes().find(|l| left(l.face().id()))?;
            Some((
                e,
                lane.start_vertex().map(|v| v.id()),
                lane.end_vertex().map(|v| v.id()),
            ))
        })
        .collect()
}

/// The paths of a chain through a body, band after band: `pairs` holds per band of the chain, in its order, the lanes
/// of its left support on the edges between its two supports ([`left_lanes`]). The path of a band is the run of those
/// lanes that starts where the path of the band before ended, each starting where the one before ended, as the left
/// support of the chain lies on the left of the chain; the path of the first band starts at the start of one of its
/// lanes that no lane of its own ends at. The edges between two supports that a band does not take, as the same pair
/// of supports further along the chain, or another edge they share elsewhere, are not its own. A chain that closes ends
/// where it started: of one band, a ring or a closed edge from its vertex round to it is such a path by itself, beside
/// the other edges of its supports, and a ring of several edges of one band starts at its lowest edge.
///
/// # Returns
/// Every path that goes through every band, per band its edges in the order of the chain, ascending and each once:
/// none (a band without an edge, a branch, an end the chain does not close at), one, or several (two pieces of a
/// support that share an edge with the other support each, both open or both rings).
///
/// # Cost
/// Per start O(lanes²) of the chain; starts at most the lanes of the first band.
pub(crate) fn paths_of(pairs: &[Vec<LeftLane>], closed: bool) -> Vec<Vec<Vec<EdgeId>>> {
    let Some(first) = pairs.first() else {
        return Vec::new();
    };
    let rings = first
        .iter()
        .filter(|l| closed && pairs.len() == 1 && l.1 == l.2)
        .map(|l| vec![vec![l.0]]);
    let mut starts: Vec<VertexId> = first
        .iter()
        .filter_map(|l| l.1)
        .filter(|&v| first.iter().all(|l| l.2 != Some(v)))
        .collect();
    if starts.is_empty() && closed && pairs.len() == 1 {
        starts.extend(first.iter().min_by_key(|l| l.0).and_then(|l| l.1));
    }
    starts.sort_unstable();
    starts.dedup();
    let walk = |start: VertexId| -> Option<Vec<Vec<EdgeId>>> {
        let mut at = start;
        let mut path = Vec::with_capacity(pairs.len());
        for lanes in pairs {
            let mut own: Vec<EdgeId> = Vec::new();
            loop {
                let next: Vec<&LeftLane> = lanes
                    .iter()
                    .filter(|l| l.1 == Some(at) && !own.contains(&l.0))
                    .collect();
                match next[..] {
                    [] => break,
                    [&(e, _, end)] => {
                        own.push(e);
                        at = end?;
                    }
                    _ => return None,
                }
            }
            if own.is_empty() {
                return None;
            }
            path.push(own);
        }
        (!closed || at == start).then_some(path)
    };
    // A closed edge from its vertex round to it is found as a ring and by the walk from its vertex: one path.
    let mut found: Vec<Vec<Vec<EdgeId>>> = rings.chain(starts.into_iter().filter_map(walk)).collect();
    found.sort_unstable();
    found.dedup();
    found
}

/// The path of a chain through a body where it has one ([`paths_of`]). This is how the edges of a run of a course are
/// read in order ([`Spine::in_run_order`]); a local operation finds the edges of a chain in its result by its paths
/// and, among several, by the faces at its ends.
///
/// # Returns
/// Per band its edges in the order of the chain; none where no path or more than one path goes through every band.
///
/// # Cost
/// That of [`paths_of`].
pub(crate) fn path_of(pairs: &[Vec<LeftLane>], closed: bool) -> Option<Vec<Vec<EdgeId>>> {
    let [path] = <[Vec<Vec<EdgeId>>; 1]>::try_from(paths_of(pairs, closed)).ok()?;
    Some(path)
}

/// An edge that grows from one of its vertices to a sharp vertex.
#[derive(Clone, Debug)]
struct Growth {
    /// The extension over the curve of the edge.
    edge: EdgeId,
    /// Its range.
    range: (f64, f64),
    /// Its curve on each face of the edge.
    pcurves: BTreeMap<FaceId, PCurve>,
    /// Where it extends the edge across the end of the data of its curve: that extension.
    beyond_data: Option<AcrossTheData>,
}

/// The working state of [`unblend`].
struct Work {
    /// The sharp vertices made so far.
    sharp: Vec<VertexId>,
    /// Per edge and vertex of it its growth; an edge whose vertex is the sharp vertex already has none.
    growths: BTreeMap<(EdgeId, VertexId), Growth>,
    /// Per piece of an edge that goes with a blend, with the vertex of the end of the blend it reaches, the sharp
    /// vertex it was cut off at: the edge the blend made longer runs from there to the end of the blend.
    cuts: BTreeMap<(EdgeId, VertexId), VertexId>,
    /// Per sharp vertex the vertex it stands for.
    stands_for: BTreeMap<VertexId, VertexId>,
}

impl Work {
    /// Whether `edge` is a piece cut off an edge that goes with a blend ([`Work::cuts`]).
    ///
    /// # Cost
    /// O(cuts).
    fn is_cut(&self, edge: EdgeId) -> bool {
        self.cuts.keys().any(|&(e, _)| e == edge)
    }
}

/// The sharp vertex at the vertex `p` of a contact curve on support `on` of a blend whose largest size is `size`: where
/// the curve of the one edge outside the blends that ends at `p` on `on` meets the surface of the other support,
/// `beyond`, on either side of `p` within the reach. Both contacts use the same reference Point
/// `middle` to select the nearest intersection. Beyond `p` the Edge grows there
/// ([`Growth`]): the blend cut it back. Inside the edge it is cut back there ([`Work::cuts`]), split at the sharp
/// vertex ([`World::split_edge`]), and the piece from there to `p` goes with the blend: the blend made it longer, as a
/// face that caps a concave blend takes the end of the blend into it. `Some(None)` where no such edge ends at `p`, as
/// the contact curve goes on along the rim of its support. None if the blend has no such vertex: more than one edge
/// ends there, one lies on `beyond` already, its curve misses the surface on both sides, the curve of the edge on a
/// face does not continue, or the edge would be cut back to its other vertex.
///
/// # Cost
/// Two intersections of a curve and a surface, beyond `p` and inside the edge; where the data of the edge end within
/// the reach, the continuation of the edge up to it and the joins; otherwise per lane the continued curve, a fit where
/// it is not exact.
fn sharp_vertex(
    world: &mut World,
    work: &mut Work,
    out: &BTreeSet<FaceId>,
    p: VertexId,
    (on, beyond): (FaceId, FaceId),
    size: f64,
    middle: Vec3,
) -> Option<Option<VertexId>> {
    let arrivals: Vec<EdgeId> = world
        .vertex(p)
        .edges()
        .filter(|e| e.faces().all(|g| !out.contains(&g.id())) && e.faces().any(|g| g.id() == on))
        .map(|e| e.id())
        .collect();
    let edge = match arrivals[..] {
        [] => return Some(None),
        [edge] => edge,
        _ => return None,
    };
    if world.edge(edge).faces().any(|g| g.id() == beyond) {
        return None;
    }
    if let Some(growth) = work.growths.get(&(edge, p)) {
        let e = world.edge(growth.edge);
        return Some(Some(e.vertices().find(|v| v.id() != p)?.id()));
    }
    if let Some(&vertex) = work.cuts.get(&(edge, p)) {
        return Some(Some(vertex));
    }
    let e = world.edge(edge);
    let at_start = e.start().map(|v| v.id()) == Some(p);
    let (t_p, _) = e.leaving(p);
    // The edge grows beyond p along its curve, or along its continuation where its data end before the reach, as the
    // sheet of a blend grows along an edge ([`beyond_vertex`]). The world changes between the questions of an unblend,
    // so the continuation is that of this question alone.
    let along = beyond_vertex(e, t_p, SHARP_EDGE_REACH * size, at_start, &Continuations::new())?;
    let range = along.range;
    let other = world.face(beyond);
    let mut tol = floored_tolerance(e.tolerance());
    let region = other.surface().grown_range(other.uv_box(), SHARP_EDGE_REACH * size);
    // The faces of the edge carry an extension across its data with the curves that come with it; a curve of a lane
    // beyond an edge that goes on as it is holds only where it is exact, and is not offered.
    let carriers: Vec<Carrier<'_>> = along.across.as_ref().map_or_else(Vec::new, |across| {
        e.lanes()
            .zip(&across.extended.joined.pcurves)
            .map(|(lane, pcurve)| Carrier {
                surface: lane.face().surface(),
                pcurve: pcurve.clone(),
            })
            .collect()
    });
    let hits = along
        .curve
        .intersect_surface_knowing(other.surface(), range, region, tol, &carriers, &|| None)
        .ok()?;
    // The edge itself over the reach from p: where the blend made it longer, its curve meets the surface inside it.
    let reach = e.curve().parameter_reach(t_p, SHARP_EDGE_REACH * size);
    let own = if at_start {
        let end = smaller_exact(
            t_p + reach,
            e.t1(),
            "the reach and the end of the edge; a tie is either",
        );
        (t_p, end)
    } else {
        let start = larger_exact(
            t_p - reach,
            e.t0(),
            "the reach and the start of the edge; a tie is either",
        );
        (start, t_p)
    };
    let inside = e
        .curve()
        .intersect_surface_knowing(other.surface(), own, region, tol, &[], &|| None)
        .ok()?;
    // At a band end, distance to the midpoint orders the sum of the squared
    // displacements from both contacts. The parameter scales of the Edges need not agree.
    let candidates = hits
        .points
        .iter()
        .map(|h| (h, false))
        .chain(inside.points.iter().map(|h| (h, true)));
    let (hit, cut) = candidates.clone().min_by(|(a, _), (b, _)| {
        compare_exact(
            middle.dist(a.position),
            middle.dist(b.position),
            "the least stored distance before checking all ties within the contact tolerance",
        )
    })?;
    let distance = middle.dist(hit.position);
    let mut nearest = (hit, cut);
    for (other, inside) in candidates {
        if !other.position.coincides(hit.position, 2.0 * tol) {
            if compare_with_tolerance(middle.dist(other.position), distance, 2.0 * tol) == Comparison::Within {
                return None;
            }
            continue;
        }
        // A closed curve reaches one place inside the edge and once more around itself: the edge ends at the one
        // nearest to p along it.
        let nearer = compare_exact(
            (other.t - t_p).abs(),
            (nearest.0.t - t_p).abs(),
            "the ways along one curve to one place, which lie whole turns of it or less apart; a tie is one hit",
        ) == Ordering::Less;
        if nearer {
            nearest = (other, inside);
        }
    }
    let (hit, cut) = nearest;
    let (position, t) = (hit.position, hit.t);
    let at_p = world.vertex(p).point().coincides(position, 2.0 * tol);
    if at_p {
        work.stands_for.entry(p).or_insert(p);
        return Some(Some(p));
    }
    let vertex = match work
        .sharp
        .iter()
        .copied()
        .find(|&v| world.vertex(v).point().coincides(position, 2.0 * tol))
    {
        Some(v) => v,
        None => {
            let v = world.add_vertex(position, Some(tol), None);
            work.sharp.push(v);
            v
        }
    };
    work.stands_for.entry(vertex).or_insert(p);
    let e = world.edge(edge);
    if cut {
        // Split inside, beyond the parameter resolution of both of its ends; the piece at p goes.
        let far = if at_start { e.t1() } else { e.t0() };
        if compare_parameters(t, far) == Comparison::Within || compare_parameters(t, t_p) == Comparison::Within {
            return None;
        }
        let piece = world
            .split_edge(edge, t, vertex)
            .expect("an edge that ends at the vertex p is no ring and splits in two");
        work.cuts.insert((if at_start { edge } else { piece }, p), vertex);
        return Some(Some(vertex));
    }
    // The curves of the lanes over the grown edge: those of the extension across the data where the edge is extended
    // so; otherwise the curves of the lanes continued over the grown range, a fitted one fitted again (it holds only
    // over its edge), with their deviation in the tolerance.
    let pcurves: BTreeMap<FaceId, PCurve> = match &along.across {
        Some(across) => e
            .lanes()
            .zip(&across.extended.joined.pcurves)
            .map(|(lane, pcurve)| (lane.face().id(), pcurve.clone()))
            .collect(),
        None => {
            let grown = if at_start { (t, e.t1()) } else { (e.t0(), t) };
            let held = if at_start { e.t1() } else { e.t0() };
            let mut continued = BTreeMap::new();
            for lane in e.lanes() {
                let face = lane.face();
                let (pcurve, deviation) = e
                    .curve()
                    .continued_pcurve(face.surface(), lane.pcurve(), grown, held, tol)
                    .ok()?;
                tol = larger_tolerance(tol, deviation);
                continued.insert(face.id(), pcurve);
            }
            continued
        }
    };
    let (curve, name, smooth) = (along.curve.clone(), e.name().cloned(), e.is_smooth());
    let range = if at_start { (t, t_p) } else { (t_p, t) };
    let (start, end) = if at_start { (vertex, p) } else { (p, vertex) };
    let grown_edge = world.add_edge(curve, range.0, range.1, Some(start), Some(end), Some(tol), name);
    world.edge_mut(grown_edge).set_smooth(smooth);
    work.growths.insert(
        (edge, p),
        Growth {
            edge: grown_edge,
            range,
            pcurves,
            beyond_data: along.across,
        },
    );
    Some(Some(vertex))
}

/// The sharp vertices at the start and the end of each round, by its face ([`Round::face`]).
type EndVertices = BTreeMap<FaceId, [VertexId; 2]>;

/// The sharp vertices at the ends of `rounds`, per round with ends, and the faces `joints` (corner faces and end
/// faces taken out with them) with the sharp vertex their rounds end at and those ends ([`Joint`]). The ends of rounds
/// that share a vertex of their contact curves, directly or through a face of `joints`, are one end and stand on one
/// sharp vertex: a mitre of two rounds on one support pinches there, a round that ends on a neighbour of that kind may
/// have no edge of its own that reaches its end, only the one of the round beside it (a round capped by a face that is
/// the support of the round it mitres with), and the rounds of a corner face end at the one vertex of their supports.
/// That vertex is the point where the surfaces of the faces around the end meet. Where an edge from outside the blends
/// arrives at a vertex of the end, it is found on that edge ([`sharp_vertex`]); a vertex of a face of `joints` that
/// keeps an edge outside the blends stays in the body and is that point where it lies there (the vertex at which the
/// chain of an end face ended); where no edge arrives, it is the point common to the supports of the rounds of the
/// end ([`meeting_vertex`]).
///
/// # Errors
/// The round at an end of a group that finds no sharp vertex or two, or whose two ends fall on one; a face of `joints`
/// at an end that finds two, or that joins no end of a round.
///
/// # Cost
/// Per vertex of an end the work of [`sharp_vertex`]; per end without an edge that arrives one [`meeting_vertex`];
/// O(ends²) to group them.
fn sharp_ends(
    world: &mut World,
    work: &mut Work,
    out: &BTreeSet<FaceId>,
    rounds: &BTreeMap<FaceId, Round>,
    joints: &[FaceId],
) -> Result<(EndVertices, Vec<Joint>), FaceId> {
    // The ends as a list, then the vertices of each face of `joints`, grouped by the vertices they share.
    let mut ends: Vec<(FaceId, usize, [VertexId; 2])> = Vec::new();
    for round in rounds.values() {
        if let Some(both) = round.ends {
            ends.extend(both.iter().enumerate().map(|(k, &vertices)| (round.face, k, vertices)));
        }
    }
    let joint_vertices: Vec<Vec<VertexId>> = joints.iter().map(|&f| face_vertices(world, f)).collect();
    let items: Vec<&[VertexId]> = ends
        .iter()
        .map(|end| &end.2[..])
        .chain(joint_vertices.iter().map(Vec::as_slice))
        .collect();
    let mut group: Vec<usize> = (0..items.len()).collect();
    for i in 0..items.len() {
        for j in 0..i {
            if items[i].iter().any(|v| items[j].contains(v)) {
                let (from, to) = (group[i], group[j]);
                for g in &mut group {
                    if *g == from {
                        *g = to;
                    }
                }
            }
        }
    }
    // A vertex of a face of `joints` that keeps an edge outside the blends stays in the body: a sharp vertex that lies
    // at it is that vertex.
    for &v in joint_vertices.iter().flatten() {
        let stays = world
            .vertex(v)
            .edges()
            .any(|e| e.faces().all(|g| !out.contains(&g.id())));
        if stays && !work.sharp.contains(&v) {
            work.sharp.push(v);
            work.stands_for.entry(v).or_insert(v);
        }
    }
    let mut at: BTreeMap<usize, VertexId> = BTreeMap::new();
    let mut found = |i: usize, vertex: VertexId, face: FaceId| match at.get(&group[i]) {
        Some(&known) if known != vertex => Err(face),
        _ => {
            at.insert(group[i], vertex);
            Ok(())
        }
    };
    for (i, &(face, _, vertices)) in ends.iter().enumerate() {
        let round = &rounds[&face];
        let [s0, s1] = round.supports;
        let [a, b] = vertices.map(|v| world.vertex(v).point());
        let middle = (a + b) * 0.5;
        for (p, sides) in [(vertices[0], (s0, s1)), (vertices[1], (s1, s0))] {
            if let Some(vertex) = sharp_vertex(world, work, out, p, sides, round.size, middle).ok_or(face)? {
                found(i, vertex, face)?;
            }
        }
    }
    // A vertex of a face of `joints` that no end has, on a support of a round of its end: the vertex at which the
    // chain of an end face ended, with the edges of the face beyond that arrive there.
    let of_ends: BTreeSet<VertexId> = ends.iter().flat_map(|end| end.2).collect();
    for (j, (&f, vertices)) in joints.iter().zip(&joint_vertices).enumerate() {
        let i = ends.len() + j;
        let rounds_here: Vec<&Round> = (0..ends.len())
            .filter(|&k| group[k] == group[i])
            .map(|k| &rounds[&ends[k].0])
            .collect();
        for &p in vertices.iter().filter(|p| !of_ends.contains(p)) {
            for round in &rounds_here {
                let [s0, s1] = round.supports;
                for (on, beyond) in [(s0, s1), (s1, s0)] {
                    if !lies_on(world, p, on) {
                        continue;
                    }
                    if let Some(vertex) =
                        sharp_vertex(world, work, out, p, (on, beyond), round.size, world.vertex(p).point()).ok_or(f)?
                    {
                        found(i, vertex, f)?;
                    }
                }
            }
        }
    }
    // Where no edge arrives, the point common to the supports of the rounds of the end.
    for i in 0..ends.len() {
        if at.contains_key(&group[i]) {
            continue;
        }
        let members: Vec<usize> = (0..items.len()).filter(|&k| group[k] == group[i]).collect();
        let mut supports: Vec<FaceId> = members
            .iter()
            .filter(|&&k| k < ends.len())
            .flat_map(|&k| rounds[&ends[k].0].supports)
            .collect();
        supports.sort_unstable();
        supports.dedup();
        let mut vertices: Vec<VertexId> = members.iter().flat_map(|&k| items[k].iter().copied()).collect();
        vertices.sort_unstable();
        vertices.dedup();
        let size = largest_exact(
            members
                .iter()
                .filter(|&&k| k < ends.len())
                .map(|&k| rounds[&ends[k].0].size),
            0.0,
            "the largest sizes of the rounds of one end as recorded, the largest of which; a tie is one",
        );
        let vertex = meeting_vertex(world, work, &supports, &vertices, size).ok_or(ends[i].0)?;
        at.insert(group[i], vertex);
    }
    let mut result: BTreeMap<FaceId, [Option<VertexId>; 2]> = BTreeMap::new();
    for (i, &(face, k, _)) in ends.iter().enumerate() {
        result.entry(face).or_default()[k] = Some(*at.get(&group[i]).ok_or(face)?);
    }
    let result = result
        .into_iter()
        .map(|(face, [a, b])| match (a, b) {
            (Some(a), Some(b)) if a != b => Ok((face, [a, b])),
            _ => Err(face),
        })
        .collect::<Result<BTreeMap<_, _>, _>>()?;
    // Each face of `joints` with the ends of the rounds across its lanes.
    let mut joined = Vec::with_capacity(joints.len());
    for (j, &f) in joints.iter().enumerate() {
        let i = ends.len() + j;
        let across: BTreeSet<FaceId> = world
            .face(f)
            .lanes()
            .filter_map(|l| l.partner())
            .map(|p| p.face().id())
            .collect();
        let joins: Vec<(FaceId, usize)> = (0..ends.len())
            .filter(|&k| group[k] == group[i])
            .filter(|&k| rounds[&ends[k].0].faces.iter().any(|(g, _)| across.contains(g)))
            .map(|k| (ends[k].0, ends[k].1))
            .collect();
        let vertex = *at.get(&group[i]).ok_or(f)?;
        if joins.is_empty() {
            return Err(f);
        }
        joined.push(Joint {
            corner: matches!(world.face(f).blend(), Some(BlendKind::Corner)),
            face: f,
            name: world.face_name(f),
            vertex,
            ends: joins,
        });
    }
    Ok((result, joined))
}

/// The vertices of the loops of the face `f`, each once, ascending.
///
/// # Cost
/// O(lanes of the face), and a sort.
fn face_vertices(world: &World, f: FaceId) -> Vec<VertexId> {
    let mut vertices: Vec<VertexId> = world
        .face(f)
        .lanes()
        .filter_map(|l| l.start_vertex())
        .map(|v| v.id())
        .collect();
    vertices.sort_unstable();
    vertices.dedup();
    vertices
}

/// Whether the vertex `p` lies on the face `f`: an edge at it has a lane in that face.
///
/// # Cost
/// O(edges at the vertex · their lanes).
fn lies_on(world: &World, p: VertexId, f: FaceId) -> bool {
    world.vertex(p).edges().any(|e| e.faces().any(|g| g.id() == f))
}

/// The sharp vertex of an end of rounds at which no edge from outside the blends arrives (the end of the rounds of a
/// corner face): the point common to the surfaces of `supports`, the supports of the rounds of the end, at least
/// three. Newton finds it on the first three at the distance 0 ([`MeetingPoint::at_distances`]), from the middle of
/// `at`, the vertices of the end, with the foot on each support sought from a vertex of the end on it. Every further
/// support holds it within the tolerance, the largest of the edges of the supports, and it lies within the reach of the
/// largest size `size` of the rounds from that middle. Where a sharp vertex made before lies there, it is that one; a
/// new one stands for the first vertex of `at`.
///
/// # Returns
/// The sharp vertex; none where there are fewer than three supports, a support has no vertex of the end, the three
/// meet in no point near the end (two of them tangent there, Newton not converged), it lies out of reach, or a further
/// support misses it.
///
/// # Cost
/// One Newton of three unknowns ([`MeetingPoint::at_distances`]); a foot per further support; O(lanes of the supports)
/// to find their vertices of the end.
fn meeting_vertex(
    world: &mut World,
    work: &mut Work,
    supports: &[FaceId],
    at: &[VertexId],
    size: f64,
) -> Option<VertexId> {
    let [a, b, c, further @ ..] = supports else {
        return None;
    };
    let middle = Vec3::centroid(at.iter().map(|&v| world.vertex(v).point()));
    let near = |s: FaceId| {
        world
            .face(s)
            .lanes()
            .find(|l| l.start_vertex().is_some_and(|v| at.contains(&v.id())))
            .map(|l| l.start_uv())
    };
    let tol = floored_tolerance(largest_exact(
        supports.iter().map(|&s| world.face(s).largest_edge_tolerance()),
        0.0,
        "stored tolerances of the edges of the supports, the largest of which; a tie is one",
    ));
    let side = |s: FaceId| -> Option<AtDistance<'_>> {
        Some(AtDistance {
            surface: world.face(s).surface(),
            distance: 0.0,
            near: near(s)?,
        })
    };
    let point = MeetingPoint::at_distances([side(*a)?, side(*b)?, side(*c)?], middle)
        .ok()?
        .position;
    // The reach bounds the search: a point at it is within it.
    match compare_with_tolerance(point.dist(middle), SHARP_EDGE_REACH * size, tol) {
        Comparison::Less | Comparison::Within => {}
        Comparison::Greater => return None,
    }
    for &s in further {
        let surface = world.face(s).surface();
        let domain = surface.domain(pm_numerics::Box2::unbounded()).range;
        let foot = surface.foot(point, near(s)?, domain, PROJECTION_TARGET).ok()?;
        if !surface.eval(foot.x, foot.y).coincides(point, tol) {
            return None;
        }
    }
    let vertex = match work
        .sharp
        .iter()
        .copied()
        .find(|&v| world.vertex(v).point().coincides(point, 2.0 * tol))
    {
        Some(v) => v,
        None => {
            let v = world.add_vertex(point, Some(tol), None);
            work.sharp.push(v);
            v
        }
    };
    work.stands_for.entry(vertex).or_insert(at[0]);
    Some(vertex)
}

/// A sharp edge with its curves on its two faces.
#[derive(Clone, Debug)]
struct SharpEdge {
    edge: EdgeId,
    on: [PCurve; 2],
}

/// The sharp edges under one band, in a row.
///
/// Invariant: not empty. For a band with ends the edges follow each other from its first sharp vertex to its second,
/// each with the direction in which it runs that way, and each ends in the vertex the next starts in; for a ring one
/// ring edge. Established by [`sharp_run`].
#[derive(Clone, Debug)]
struct SharpRun {
    edges: Vec<(SharpEdge, Direction)>,
}

impl SharpRun {
    /// The edges of the run, in its order.
    fn edge_ids(&self) -> Vec<EdgeId> {
        self.edges.iter().map(|(e, _)| e.edge).collect()
    }

    /// The vertices the run starts and ends in; none for a ring.
    fn ends(&self, world: &World) -> Option<[VertexId; 2]> {
        let at = |(edge, direction): &(SharpEdge, Direction), first: bool| {
            let e = world.edge(edge.edge);
            let (from, to) = direction.ordered(e.start()?, e.end()?);
            Some(if first { from.id() } else { to.id() })
        };
        Some([at(self.edges.first()?, true)?, at(self.edges.last()?, false)?])
    }

    /// The edge of the run nearest `point`, with its direction along the run.
    ///
    /// # Cost
    /// Per edge a projection.
    fn nearest(&self, world: &World, point: Vec3) -> &(SharpEdge, Direction) {
        let distance = |(edge, _): &(SharpEdge, Direction)| {
            let e = world.edge(edge.edge);
            e.curve().project(point, e.t0(), e.t1()).1
        };
        self.edges
            .iter()
            .min_by(|p, q| {
                compare_exact(
                    distance(p),
                    distance(q),
                    "the distances of a point from the edges of a run: the nearest of a list is any exact order",
                )
            })
            .expect("a run has an edge")
    }
}

/// Scope of a sharp reconstruction. Only the complete search may supply geometry to an edit.
/// The check through both ends is a sufficient condition for a band to remain readable.
#[derive(Clone, Copy, PartialEq, Eq)]
enum SharpSearch {
    Complete,
    ThroughEnds,
}

impl SharpSearch {
    /// The full reach covers sharp wedges. A diameter suffices for a local check
    /// when the ends and the path fit inside it.
    fn reach(self, round: &Round) -> f64 {
        match self {
            Self::Complete => SHARP_EDGE_REACH * round.size,
            Self::ThroughEnds => 2.0 * round.size,
        }
    }
}

/// The sharp edges under the blend `round` between its sharp vertices `ends`, none for a ring: the path of branches of
/// the intersection of the surfaces of its supports from the first of those vertices to the second that runs the way
/// the band does, one closed branch for a ring. The intersection comes in branches that end where a curve on one of the
/// surfaces cannot go on (a pole or the seam of a support), so the sharp edge of one band may be several, each branch
/// an edge and each point between two of them a vertex, as the solid had them before the blend.
///
/// A path runs the way the band does where it leaves each of the two sharp vertices in the direction in which the
/// contact curve of the band leaves that end of the band ([`band_direction`]): a ball that rolls along the sharp edge
/// draws its contact curves beside it, in its direction. Two paths join the two vertices wherever the supports meet in
/// a closed curve (the two arcs of the circle of a plane and a sphere), and they leave each vertex in opposite
/// directions. Of the paths that run the way of the band (several where the supports meet in more than one curve
/// through both vertices), and of the closed branches for a ring, the one nearest the middle of a contact curve of
/// the face in the middle of the band.
///
/// None where the supports do not meet in such a path, the band has no direction at an end, or a region of the
/// intersection beside the path is not decided.
///
/// # Cost
/// One intersection of the two surfaces within the reach of the blend; the paths between the two vertices through
/// its branches, per path two derivatives and per branch one projection of a point onto it.
fn sharp_run(world: &mut World, round: &Round, ends: Option<[VertexId; 2]>, scope: SharpSearch) -> Option<SharpRun> {
    if scope == SharpSearch::ThroughEnds && ends.is_none() {
        return None;
    }
    let local = SharpSearch::ThroughEnds.reach(round);
    match scope {
        SharpSearch::ThroughEnds => sharp_run_in(world, round, ends, local, scope),
        SharpSearch::Complete => sharp_run_in(world, round, ends, scope.reach(round), scope)
            .or_else(|| sharp_run_in(world, round, ends, local, scope)),
    }
}

/// Search the supports up to `reach` past their bounds. A failed search leaves the World unchanged.
/// The local reach spans a diameter of the largest section, excluding distant continuations
/// of the supports. The recovered path still has to meet both ends and run with the band.
fn sharp_run_in(
    world: &mut World,
    round: &Round,
    ends: Option<[VertexId; 2]>,
    reach: f64,
    scope: SharpSearch,
) -> Option<SharpRun> {
    let [a, b] = round.supports.map(|s| world.face(s));
    let tol = larger_tolerance(a.largest_edge_tolerance(), b.largest_edge_tolerance());
    let search = SearchRegion {
        uv_a: a.surface().grown_range(a.uv_box(), reach),
        uv_b: b.surface().grown_range(b.uv_box(), reach),
        space: a.space_box().union(&b.space_box()).expanded(reach),
    };
    let through: Vec<Vec3> = ends.iter().flatten().map(|&v| world.vertex(v).point()).collect();
    let hints = Hints {
        through,
        known: Vec::new(),
        touching: Vec::new(),
        ..Hints::default()
    };
    let x = match scope {
        SharpSearch::Complete => a.surface().intersect(b.surface(), &search, &hints, tol),
        SharpSearch::ThroughEnds => a.surface().intersect_through(b.surface(), &search, &hints, tol),
    }
    .ok()?;
    let (within, _) = round.faces[round.faces.len() / 2];
    let contact = world
        .face(within)
        .lanes()
        .find(|l| l.blend_side().is_some())?
        .edge()
        .middle();
    // The points of the intersection as places: two branches that end in one place (at a pole each with its own
    // parameters) meet there. Two points are one place within the sum of their tolerances.
    let place: Vec<usize> = (0..x.points.len())
        .map(|i| {
            (0..i)
                .find(|&j| x.points[j].position.coincides(x.points[i].position, tol + tol))
                .unwrap_or(i)
        })
        .collect();
    let hinted = |hint: usize| {
        (0..x.points.len())
            .find(|&i| x.points[i].hint == Some(hint))
            .map(|i| place[i])
    };
    // The candidates: each a row of branches with the direction in which the path runs over each.
    let candidates: Vec<Vec<(usize, Direction)>> = match ends {
        None => (0..x.branches.len())
            .filter(|&k| x.branches[k].ends == BranchEnds::Closed)
            .map(|k| vec![(k, Direction::Along)])
            .collect(),
        Some(_) => {
            let (from, to) = (hinted(0)?, hinted(1)?);
            let mut found = Vec::new();
            paths_between(&x.branches, &place, from, to, &mut Vec::new(), &mut found);
            found
        }
    };
    let distance = |path: &[(usize, Direction)]| {
        smallest_exact(
            path.iter().map(|&(k, _)| {
                let branch = &x.branches[k];
                branch.curve.project(contact, branch.t0, branch.t1).1
            }),
            f64::INFINITY,
            "the distances of a point from the branches of a path: the least of a list in any exact order",
        )
    };
    // The direction of a path at one of its ends, pointing from that end into the path.
    let into_path = |path: &[(usize, Direction)], end: usize| -> Option<Vec3> {
        let &(k, direction) = if end == 0 { path.first()? } else { path.last()? };
        let branch = &x.branches[k];
        match (end == 0) == (direction == Direction::Along) {
            true => branch.curve.derivative(branch.t0).normalized(),
            false => (-branch.curve.derivative(branch.t1)).normalized(),
        }
    };
    let runs_with_the_band = |path: &[(usize, Direction)]| -> Option<bool> {
        if ends.is_none() {
            return Some(true);
        }
        for end in [0, 1] {
            let (of_path, of_band) = (into_path(path, end)?, band_direction(world, round, end)?);
            match of_path.side_within(of_band, round.size, tol) {
                Comparison::Greater => {}
                Comparison::Within | Comparison::Less => return Some(false),
            }
        }
        Some(true)
    };
    let mut measured: Vec<(f64, usize)> = Vec::with_capacity(candidates.len());
    for (i, path) in candidates.iter().enumerate() {
        if runs_with_the_band(path)? {
            measured.push((distance(path), i));
        }
    }
    measured.sort_by(|p, q| {
        compare_exact(
            p.0,
            q.0,
            "the distances of the paths from the contact curve: the nearest first is any exact order",
        )
    });
    let &(_, chosen) = measured.first()?;
    let path = &candidates[chosen];
    // Both supports are searched beyond their faces: a region left undecided beside one of them, at which the sharp
    // edge does not end, concerns neither.
    settle_uncertain(&x, [Some(a), Some(b)], tol, |i| path.iter().any(|&(k, _)| k == i)).ok()?;
    // The vertex of each place the path passes: the sharp vertices at its ends, a new one between two branches.
    let mut vertices: BTreeMap<usize, VertexId> = BTreeMap::new();
    if let Some([v0, v1]) = ends {
        vertices.insert(hinted(0)?, v0);
        vertices.insert(hinted(1)?, v1);
    }
    let mut edges = Vec::with_capacity(path.len());
    for &(k, direction) in path {
        let branch = &x.branches[k];
        let mut vertex_at = |world: &mut World, point: usize| {
            *vertices
                .entry(place[point])
                .or_insert_with(|| world.add_vertex(x.points[point].position, Some(branch.tolerance()), None))
        };
        let (start, end) = match branch.ends {
            BranchEnds::Closed => (None, None),
            BranchEnds::Open(s, e) => (Some(vertex_at(world, s)), Some(vertex_at(world, e))),
        };
        let edge = world.add_edge(
            branch.curve.clone(),
            branch.t0,
            branch.t1,
            start,
            end,
            Some(branch.tolerance()),
            None,
        );
        edges.push((
            SharpEdge {
                edge,
                on: [branch.pcurve_a.clone(), branch.pcurve_b.clone()],
            },
            direction,
        ));
    }
    Some(SharpRun { edges })
}

/// The direction in which the band `round` leaves its end `end` (0 its start, 1 its end) into itself: the tangent of
/// its contact curve on its first support at the vertex of that end ([`Round::ends`]), pointing along the curve away
/// from the vertex. None for a ring, which has no ends, where no contact curve of the band ends in that vertex, or
/// where it has no tangent there.
///
/// # Cost
/// O(lanes of the faces of the band), one derivative.
fn band_direction(world: &World, round: &Round, end: usize) -> Option<Vec3> {
    let at = round.ends?[end][0];
    round.faces.iter().find_map(|&(face, _)| {
        world
            .face(face)
            .lanes()
            .filter(|l| l.blend_side().is_some())
            .find_map(|l| {
                let e = l.edge();
                let (start, finish) = (e.start()?.id(), e.end()?.id());
                if start == finish {
                    None
                } else if start == at {
                    e.tangent(e.t0()).normalized()
                } else if finish == at {
                    (-e.tangent(e.t1())).normalized()
                } else {
                    None
                }
            })
    })
}

/// Collects into `found` every path through the open branches `branches` from the place `at` to the place `to` that
/// passes no place twice, each as its branches in a row with the direction in which it runs over each; `place` gives
/// the place of each point of the intersection, `path` the branches taken so far.
///
/// # Cost
/// Per path O(branches²); the paths of the intersection of two surfaces between two points are few (two on a closed
/// curve).
fn paths_between(
    branches: &[pm_geometric_algorithms::IntersectionBranch],
    place: &[usize],
    at: usize,
    to: usize,
    path: &mut Vec<(usize, Direction)>,
    found: &mut Vec<Vec<(usize, Direction)>>,
) {
    if at == to && !path.is_empty() {
        found.push(path.clone());
        return;
    }
    // The places the path has left: where it started and where each of its branches began.
    let left = |path: &[(usize, Direction)], candidate: usize| {
        path.iter().any(|&(k, direction)| match branches[k].ends {
            BranchEnds::Open(s, e) => place[direction.ordered(s, e).0] == candidate,
            BranchEnds::Closed => false,
        })
    };
    for (k, branch) in branches.iter().enumerate() {
        let BranchEnds::Open(s, e) = branch.ends else { continue };
        if path.iter().any(|&(taken, _)| taken == k) {
            continue;
        }
        for direction in [Direction::Along, Direction::Against] {
            let (from, next) = direction.ordered(place[s], place[e]);
            if from != at || left(path, next) {
                continue;
            }
            path.push((k, direction));
            paths_between(branches, place, next, to, path, found);
            path.pop();
        }
    }
}

/// Puts a vertex on the ring `sharp`, the sharp edge under the band `round` of a closed run with a course, at the place
/// of the share 0 of its run, where the run closes: the ring has no place of its own there, and the vertex carries it
/// through an operation that maps the solid, so that the course is built again at the same shares from it
/// ([`Spine::section_courses`]). The run was the sharp edge, so the place is a point of it: from a place of the run of
/// known share ([`run_anchor`]) the share 0 lies that share back along the run, by the arc length of the sharp edge,
/// and the run goes along the sharp edge where the lane of `supports[0]` on it does. A course of one value is the same
/// from every place: without a place of known share its vertex lies at the start of the range of the sharp edge.
///
/// # Preconditions
/// `sharp` is a ring edge with a lane on `supports[0]` of `round`, a band of a closed run of a course.
///
/// # Errors
/// None where no face of the band gives a place of known share while the course varies, or where an arc length of the
/// sharp edge does not converge.
///
/// # Cost
/// The courses of the faces read up to the first on the procedural blend, a projection onto the sharp edge, the share
/// of an arc length and the inverse of one.
fn mark_share_zero(world: &mut World, round: &Round, sharp: EdgeId) -> Option<()> {
    let course = round
        .run
        .as_ref()
        .and_then(|run| run.courses.iter().flatten().next())
        .expect("a band of a closed run records its course");
    let e = world.edge(sharp);
    assert!(e.is_ring(), "the sharp edge of a band of a closed run is a ring");
    let (t0, t1) = (e.t0(), e.t1());
    let curve = e.curve().clone();
    let along = e
        .lane_in(round.supports[0])
        .expect("the loop of a support of a band is rerouted onto its sharp edge")
        .direction()
        == Direction::Along;
    let share = match run_anchor(world, round) {
        Some((point, known)) => {
            let (t, _) = curve.project(point, t0, t1);
            let from_start = curve.length_share(t0, t1, t).ok()?;
            let back = if along { from_start - known } else { from_start + known };
            back.rem_euclid(1.0)
        }
        None => {
            let values = course.samples();
            let one = values.iter().all(|s| {
                equal_exact(
                    &s.value,
                    &values[0].value,
                    "the values of the control places as given: the same value everywhere is a course of one value",
                )
            });
            if !one {
                return None;
            }
            0.0
        }
    };
    let t = curve.at_length_share(t0, t1, share).ok()?;
    // The range of a ring is half open: a place at its end is its start.
    let t = if same_parameter(t, t1) { t0 } else { t };
    let vertex = world.add_vertex(curve.eval(t), None, None);
    world.split_edge(sharp, t, vertex);
    Some(())
}

/// A place of known share on the run of the band `round`: the point of the blended edge of the first face of the band
/// that lies on the procedural surface of a blend ([`pm_geometry::Surface::Blend`]), the surface of a part whose value
/// varies, at the start of the range of that surface, and the share of the run the face records there, at the start
/// of its part ([`pm_geometry::Law::Stretch`]). None where no face of the band lies on such a surface.
///
/// # Cost
/// Per face up to the one found a look at its surface and its section; an evaluation of the blended edge.
fn run_anchor(world: &World, round: &Round) -> Option<(Vec3, f64)> {
    round.faces.iter().find_map(|&(f, _)| {
        let face = world.face(f);
        let Surface::Blend(surface) = face.surface() else {
            return None;
        };
        let Some(BlendKind::Section(section, _)) = face.blend() else {
            return None;
        };
        let (_, start, _) = section.laws().into_iter().flatten().find_map(|law| law.of_run())?;
        let point = surface.placement().apply_point(surface.edge().eval(surface.range().0));
        Some((point, start))
    })
}

/// The lane on `edge` in the direction from the vertex `from` with the vertex it ends at; none if it has no end there.
fn lane_from(
    world: &World,
    edge: EdgeId,
    from: Option<VertexId>,
    pcurve: PCurve,
) -> Option<(LaneSpec, Option<VertexId>)> {
    let e = world.edge(edge);
    let (start, end) = (e.start().map(|v| v.id()), e.end().map(|v| v.id()));
    let direction = if start == from {
        Direction::Along
    } else if end == from {
        Direction::Against
    } else {
        return None;
    };
    let next = if direction == Direction::Along { end } else { start };
    Some((
        LaneSpec {
            edge,
            direction,
            pcurve,
        },
        next,
    ))
}

/// The direction in which a loop that ran along `lane`, a lane along a blend taken out, goes along the sharp edge
/// `sharp` under that blend: the one in which the tangent of the sharp edge points the way of the lane, at the place
/// of the sharp edge nearest the middle of the lane. `size`, the largest size of the blend, is the lever of the angle
/// between the tangents. None where they are perpendicular within the tolerances of the two edges.
///
/// # Cost
/// A projection onto the curve of the sharp edge and two derivatives.
fn sense(world: &World, lane: pm_topology::LaneRef<'_>, sharp: EdgeId, size: f64) -> Option<Direction> {
    let (e, s) = (lane.edge(), world.edge(sharp));
    let middle = (e.t0() + e.t1()) / 2.0;
    let (t, _) = s.curve().project(e.curve().eval(middle), s.t0(), s.t1());
    let way = lane.tangent(middle).normalized()?;
    let along = s.tangent(t).normalized()?;
    match way.side_within(along, size, larger_tolerance(e.tolerance(), s.tolerance())) {
        Comparison::Greater => Some(Direction::Along),
        Comparison::Less => Some(Direction::Against),
        Comparison::Within => None,
    }
}

/// The runs of lanes of `face` on the blends `out` and on the pieces of edges cut off with them ([`Work::cuts`]) as the
/// path that replaces them: the growth of the edge before the run up to its sharp vertex, the sharp edge of each blend
/// the face supports, the growth of the edge after the run; a lane on a corner face or an end face adds nothing. A
/// whole loop on blends goes around their sharp edges in the sense of the old loop ([`sense`] of its first lane on a
/// band), from the end of the first sharp edge it starts at; a ring, which has no ends, is the new loop where every
/// lane of the loop lies on its band, one or, on the band of a closed run, one per face. None where the path does not
/// close.
///
/// # Cost
/// O(lanes of `face`), one alignment per run.
fn plan_reroutes(
    world: &World,
    out: &BTreeSet<FaceId>,
    (rounds, band_of): (&BTreeMap<FaceId, Round>, &BTreeMap<FaceId, FaceId>),
    sharp: &BTreeMap<FaceId, SharpRun>,
    work: &Work,
    face: FaceId,
) -> Option<Vec<LoopReroute>> {
    let growths = &work.growths;
    let mut plans = Vec::new();
    for l in world.face(face).loops() {
        let lanes: Vec<_> = l.lanes().collect();
        let n = lanes.len();
        let on_round: Vec<bool> = lanes
            .iter()
            .map(|x| x.partner().is_some_and(|p| out.contains(&p.face().id())) || work.is_cut(x.edge().id()))
            .collect();
        if !on_round.iter().any(|&x| x) {
            continue;
        }
        let whole = on_round.iter().all(|&x| x);
        let begins: Vec<usize> = if whole {
            vec![0]
        } else {
            (0..n).filter(|&i| on_round[i] && !on_round[(i + n - 1) % n]).collect()
        };
        for begin in begins {
            let mut last = begin;
            while on_round[(last + 1) % n] && (last + 1) % n != begin {
                last = (last + 1) % n;
            }
            let first = lanes[begin];
            let mut at = first.start_vertex().map(|v| v.id());
            let mut path: Vec<LaneSpec> = Vec::new();
            if whole {
                let on_a_band =
                    |x: &&pm_topology::LaneRef<'_>| x.partner().is_some_and(|p| band_of.contains_key(&p.face().id()));
                let on_blend = *lanes.iter().find(|x| !work.is_cut(x.edge().id()) && on_a_band(x))?;
                let round = *band_of.get(&on_blend.partner()?.face().id())?;
                let (r, run) = (rounds.get(&round)?, sharp.get(&round)?);
                // The sense of the loop along the run, read at the edge of the run nearest the lane.
                let lane_middle = on_blend.edge().middle();
                let (edge, along_run) = run.nearest(world, lane_middle);
                let direction = sense(world, on_blend, edge.edge, r.size)?;
                let e = world.edge(edge.edge);
                if e.is_ring() {
                    let side = r.supports.iter().position(|&s| s == face)?;
                    let on_it = |x: &pm_topology::LaneRef<'_>| {
                        !work.is_cut(x.edge().id())
                            && x.partner().and_then(|p| band_of.get(&p.face().id())) == Some(&round)
                    };
                    if !lanes.iter().all(on_it) {
                        return None;
                    }
                    path.push(LaneSpec {
                        edge: edge.edge,
                        direction,
                        pcurve: edge.on[side].clone(),
                    });
                    plans.push(rerouted(world, face, (first, lanes[n - 1]), &path));
                    continue;
                }
                let [first_end, second_end] = run.ends(world)?;
                let (from, _) = match direction == *along_run {
                    true => (first_end, second_end),
                    false => (second_end, first_end),
                };
                at = Some(from);
            }
            let start = at;
            let mut step = |path: &mut Vec<LaneSpec>, edge: EdgeId, pcurve: PCurve| -> Option<()> {
                let (lane, next) = lane_from(world, edge, at, pcurve)?;
                at = next;
                path.push(lane);
                Some(())
            };
            if !whole {
                let before = lanes[(begin + n - 1) % n].edge().id();
                if let Some(g) = growths.get(&(before, first.start_vertex()?.id())) {
                    step(&mut path, g.edge, g.pcurves.get(&face)?.clone())?;
                }
            }
            let mut seen = BTreeSet::new();
            let mut i = begin;
            loop {
                // A piece cut off adds nothing, nor does a corner face or an end face, which has no sharp edge.
                let round = match work.is_cut(lanes[i].edge().id()) {
                    true => None,
                    false => band_of.get(&lanes[i].partner()?.face().id()).copied(),
                };
                if let Some(round) = round.filter(|&round| seen.insert(round)) {
                    let r = rounds.get(&round)?;
                    if let Some(side) = r.supports.iter().position(|&s| s == face) {
                        // The run from the end the path has reached: in its order, or the other way round.
                        let run = sharp.get(&round)?;
                        let [(first, _), ..] = &run.edges[..] else { return None };
                        let mut forwards = step(&mut path, first.edge, first.on[side].clone()).is_some();
                        if run.edges.len() == 1 && !forwards {
                            return None;
                        }
                        let rest: Vec<&(SharpEdge, Direction)> = match forwards {
                            true => run.edges[1..].iter().collect(),
                            false => run.edges.iter().rev().collect(),
                        };
                        forwards = true;
                        for (edge, _) in rest {
                            forwards &= step(&mut path, edge.edge, edge.on[side].clone()).is_some();
                        }
                        if !forwards {
                            return None;
                        }
                    }
                }
                if i == last {
                    break;
                }
                i = (i + 1) % n;
            }
            if !whole {
                let after = lanes[(last + 1) % n].edge().id();
                let p = lanes[last].end_vertex()?.id();
                if let Some(g) = growths.get(&(after, p)) {
                    step(&mut path, g.edge, g.pcurves.get(&face)?.clone())?;
                }
            }
            let end = lanes[last].end_vertex().map(|v| v.id());
            if path.is_empty() || (at != end && !whole) || (whole && at != start) {
                return None;
            }
            plans.push(rerouted(world, face, (first, lanes[last]), &path));
        }
    }
    Some(plans)
}

/// The rerouting of the lanes of `face` from `run.0` to `run.1` along `path`, its curves aligned on the surface of the
/// face with the start of the first lane of the run.
///
/// # Cost
/// One alignment of the path.
fn rerouted(
    world: &World,
    face: FaceId,
    (first, last): (pm_topology::LaneRef<'_>, pm_topology::LaneRef<'_>),
    path: &[LaneSpec],
) -> LoopReroute {
    let surface = world.face(face).surface().clone();
    let anchor = first.pcurve().eval(match first.direction() {
        Direction::Along => first.edge().t0(),
        Direction::Against => first.edge().t1(),
    });
    LoopReroute {
        face,
        from: first.id(),
        to: last.id(),
        path: align(&surface, path, world, Some(anchor), world.face(face).facing()),
    }
}

/// Gives every face of `faces`, new faces of the blends of `spines` that carry the name of a spine of a run, the name
/// of the face of that run as it was whose part of the run holds the middle of its own part ([`Spine::parts`]): the
/// faces of a run keep their names where its control places split it as before. The new face is read like a face
/// taken out (its supports and its part of the run); the run it records reads the other way where the support on its
/// left carries the name of the support on the right of the spine in `input`, the world the spines are faces of (the
/// blend gives a support it cuts back a new face with the same name). A face that cannot be read so, or whose middle
/// lies in no part, keeps the name of the spine.
///
/// # Cost
/// Per face its lanes and a comparison of names per spine.
pub(crate) fn name_parts(world: &mut World, input: &World, faces: &[FaceId], spines: &[Spine]) {
    let new: BTreeSet<FaceId> = faces.iter().copied().collect();
    for &f in faces {
        let name = world.face_name(f);
        let Some(spine) = spines.iter().find(|s| s.has_courses() && s.name == name) else {
            continue;
        };
        let Some(round) = read_round(world, &new, f) else {
            continue;
        };
        let Some(RunPart {
            courses,
            shares: [f0, f1],
        }) = round.run
        else {
            continue;
        };
        let closed = courses.iter().flatten().any(|c| c.is_closed());
        let along = compare_exact(f0, f1, "the shares of one edge on its run, recorded apart") == Ordering::Less;
        let left_of_run = world.face_name(if along { round.supports[0] } else { round.supports[1] });
        let middle = (f0 + f1) / 2.0;
        let middle = if left_of_run == input.face_name(spine.supports[0]) {
            middle
        } else if left_of_run == input.face_name(spine.supports[1]) {
            1.0 - middle
        } else {
            continue;
        };
        // On a closed run a share and the same share a run further are one place: the middle is taken into the first
        // run, where every part starts, and a part over the place where the run closes holds it a run further too.
        let middle = if closed { middle.rem_euclid(1.0) } else { middle };
        // The middle of a part between two control places lies half a part away from the share of every control place.
        let holds = |[lo, hi]: [f64; 2], middle: f64| {
            compare_exact(
                lo,
                middle,
                "the share of a control place and the middle of a part, half a part apart",
            ) == Ordering::Less
                && compare_exact(
                    middle,
                    hi,
                    "the middle of a part and the share of a control place, half a part apart",
                ) == Ordering::Less
        };
        let holding = spine
            .parts
            .iter()
            .find(|(part, _, _)| holds(*part, middle) || (closed && holds(*part, middle + 1.0)));
        if let Some((_, _, Some(name))) = holding {
            world.face_mut(f).set_name(name.clone());
        }
    }
}

/// The blends among faces to take out, read from what their faces record.
struct ReadBlends {
    /// The corner faces and end faces: each joins blends and has no sharp edge of its own.
    joints: Vec<FaceId>,
    /// The bands, each by its face ([`Round::face`]): every other face read ([`read_round`]), the faces of one run
    /// one band ([`bands`]), the bands of one chain read in its direction and those on one pair of supports one band
    /// ([`chained`]).
    rounds: BTreeMap<FaceId, Round>,
    /// The chains of the bands.
    chains: Vec<BandChain>,
}

/// The blends `faces` as bands, chains and the faces that join them ([`ReadBlends`]).
///
/// # Errors
/// The face that is no band between two supports as its face records it, or whose run or chain is none.
///
/// # Cost
/// O(lanes of the faces), and O(bands²) to chain them.
fn read_bands(world: &World, faces: &[FaceId]) -> Result<ReadBlends, FaceId> {
    let out: BTreeSet<FaceId> = faces.iter().copied().collect();
    let joints: Vec<FaceId> = faces.iter().copied().filter(|&f| is_joint(world, f)).collect();
    let mut read = Vec::with_capacity(faces.len());
    for &f in faces.iter().filter(|f| !joints.contains(f)) {
        read.push(read_round(world, &out, f).ok_or(f)?);
    }
    let (bands, chains) = chained(bands(read)?)?;
    Ok(ReadBlends {
        joints,
        rounds: bands.into_iter().map(|r| (r.face, r)).collect(),
        chains,
    })
}

/// The spines of the bands `rounds` once their sharp edges are back: `sharp` gives per band its sharp edges and its
/// two supports in the body without the blends, the left one first. The edges of each are put in the order of its run
/// ([`Spine::in_run_order`]); the faces of a band without a course keep their names by their parts of its sharp edge
/// ([`Spine::part_of`]); the spines come the largest size first, of the same size by their edges.
///
/// # Preconditions
/// The faces of the bands are still faces of `world`, as are the sharp edges with the lanes of the supports along
/// them.
///
/// # Errors
/// The band whose sharp edges are several and no one open path.
///
/// # Cost
/// Per band O(edges²) to order them; per face of a band of several faces without a course a projection and a length
/// per vertex.
fn spines(
    world: &World,
    rounds: &BTreeMap<FaceId, Round>,
    sharp: impl Fn(&Round) -> (Vec<EdgeId>, [FaceId; 2]),
) -> Result<Vec<Spine>, FaceId> {
    let mut spines: Vec<Spine> = rounds
        .values()
        .map(|r| {
            let (edges, supports) = sharp(r);
            Spine {
                round: r.face,
                faces: r.faces.iter().map(|&(f, _)| f).collect(),
                edges,
                section: match &r.run {
                    Some(_) => Arc::new(r.section.with_runs_held()),
                    None => r.section.clone(),
                },
                supports,
                call: r.call,
                name: world.face_name(r.face),
                courses: r.run.as_ref().map(|p| p.courses.clone()).unwrap_or_default(),
                parts: match r.run {
                    Some(_) => r.faces.iter().map(|&(f, part)| (part, f, world.face_name(f))).collect(),
                    None => Vec::new(),
                },
            }
        })
        .collect();
    // The sharp edges of a band in the order the lanes of its left support take along them, as its run reads.
    for spine in &mut spines {
        if spine.edges.len() > 1 {
            spine.edges = spine.in_run_order(world).ok_or(spine.round)?;
        }
    }
    // The faces of a band without a course keep their names by their parts of its sharp edge, measured while they and
    // the lanes of the supports along it are there.
    for spine in &mut spines {
        let round = &rounds[&spine.round];
        if round.run.is_none() && round.faces.len() > 1 && round.ends.is_some() {
            let parts: Option<Vec<Part>> = round
                .faces
                .iter()
                .map(|&(f, _)| Some((spine.part_of(world, f)?, f, world.face_name(f))))
                .collect();
            spine.parts = parts.unwrap_or_default();
        }
    }
    spines.sort_by(|a, b| {
        match compare_exact(
            b.section.max_size(),
            a.section.max_size(),
            "the given sizes of two sections: an order of the rounds, the same one on every run",
        ) {
            Ordering::Equal => a.edges.cmp(&b.edges),
            other => other,
        }
    });
    Ok(spines)
}

/// The blends `faces` taken out of their body as the faces around them close the gap they leave: the body without
/// them is built beside it by the patch of deleted faces ([`patch::patched_beside`]), each face around the blends grown
/// on its surface until it meets the others, and the blends are read as [`unblend`] reads them. The sharp edges of a
/// band are the edges of the patched body between its two supports where its faces were: the edges between two
/// points of the node its vertices are drawn into, and the edge its two rings are drawn into. What [`unblend`] brings
/// back by growing the two supports of each band to one sharp vertex per end, this finds for any end the faces around
/// it close: an end that ran over a corner of its support, where they meet in two points with an edge between them, a
/// face standing on the band.
///
/// # Parameters
/// - `world`: the world of the body, which stays in it as it is.
/// - `faces`: the blends to take out, faces of one body, with the corner faces and end faces among them.
///
/// # Returns
/// What was taken out, as [`unblend`] returns it: the faces of the blends are those of the body given, the sharp
/// edges, the supports and the sharp vertices those of the patched body; and that body with where its objects come
/// from.
///
/// # Preconditions
/// `faces` are faces of one body of `world`, at least one.
///
/// # Errors
/// The blend that cannot be taken out so: it is no band between two supports as its face records it; the faces around
/// the blends do not close the gap; a band has no edge between its supports where it was, or shares one with another
/// band; a closed run of a course, whose place where it closes the patch does not keep; a corner face or an end face
/// whose bands do not end at one vertex. The world is unchanged then.
///
/// # Cost
/// The patch of the body: its skin at the distance 0, per face and edge O(1) besides the nodes of the blends, their
/// points of three faces and the branches between them, and the check for faces that cut each other.
pub(crate) fn unblend_beside(world: &mut World, faces: &[FaceId]) -> Result<(Unblended, Patched), FaceId> {
    let ReadBlends { joints, rounds, chains } = read_bands(world, faces)?;
    let closed = |round: &Round| {
        round
            .run
            .iter()
            .flat_map(|run| run.courses.iter().flatten())
            .any(|c| c.is_closed())
    };
    if let Some(round) = rounds.values().find(|round| closed(round)) {
        return Err(round.face);
    }
    let patched = patch::patched_beside(world, faces).map_err(|error| match error {
        PatchError::DoesNotClose(f) | PatchError::OpenWound(f) | PatchError::NotCovered(f) if faces.contains(&f) => f,
        PatchError::Skin(SkinError::Unclosed(f)) if faces.contains(&f) => f,
        _ => faces[0],
    })?;
    match read_beside(world, &patched, &joints, &rounds) {
        Ok((spines, vertices, joints)) => Ok((
            Unblended {
                spines,
                vertices,
                joints,
                chains,
            },
            patched,
        )),
        Err(face) => {
            world.remove_body(patched.body);
            Err(face)
        }
    }
}

impl Round {
    /// The connected run of restored Edges belonging to this band. An intervening notch can split
    /// one new Edge into disjoint paths on the same pair of supports. Both ends of the band must
    /// identify the same path by proximity to the midpoints of the two contacts, with no tie.
    ///
    /// # Preconditions
    /// Each candidate has a Lane on `left`. The two contacts of an end are ordered as the section.
    ///
    /// # Returns
    /// All candidates for a single path. None for separated paths without two unambiguous ends.
    ///
    /// # Cost
    /// For several candidates the cost of [`paths_of`], then two distance comparisons per path.
    fn restored_run(&self, world: &World, left: FaceId, edges: Vec<EdgeId>) -> Option<Vec<EdgeId>> {
        if edges.len() <= 1 {
            return Some(edges);
        }
        let lanes = left_lanes(world, &edges, |f| f == left)?;
        let paths = paths_of(&[lanes], false);
        if paths.len() <= 1 {
            return Some(edges);
        }
        let ends = self.ends?;
        let mut chosen = None;
        for (end, contacts) in ends.into_iter().enumerate() {
            let [a, b] = contacts.map(|v| world.vertex(v));
            let middle = (a.point() + b.point()) * 0.5;
            let mut distances = Vec::with_capacity(paths.len());
            for path in &paths {
                let run = path.first()?;
                let at = if end == 0 { run.first()? } else { run.last()? };
                let lane = world.edge(*at).lane_in(left)?;
                let corner = if end == 0 {
                    lane.start_vertex()?
                } else {
                    lane.end_vertex()?
                };
                distances.push((corner.point().dist(middle), corner.tolerance()));
            }
            let (best, &(nearest, tol)) = distances.iter().enumerate().min_by(|(_, a), (_, b)| {
                compare_exact(
                    a.0,
                    b.0,
                    "the smallest stored distance before testing ties within the Vertex tolerances",
                )
            })?;
            if distances.iter().enumerate().any(|(i, &(d, t))| {
                i != best
                    && compare_with_tolerance(d, nearest, t + tol + a.tolerance() + b.tolerance())
                        != Comparison::Greater
            }) || chosen.is_some_and(|i| i != best)
            {
                return None;
            }
            chosen = Some(best);
        }
        paths.into_iter().nth(chosen?)?.into_iter().next()
    }
}

/// What [`unblend_beside`] reads off the patched body `patched` for the bands `rounds` and the corner faces and end
/// faces `joints` of the body given: the spines, per sharp vertex at an end of a band the vertex of that end of its
/// contact curve on its left support, and the faces of `joints` with the sharp vertex their bands end at.
///
/// # Errors
/// The band without an edge between its supports where it was or with one that another band has as well; the band
/// whose sharp edges are no one path; the face of `joints` that joins no band, or whose bands end at different
/// vertices.
///
/// # Cost
/// O(edges of the supports) per band, and that of [`spines`].
#[allow(
    clippy::type_complexity,
    reason = "the three parts of what was taken out, each named in the description"
)]
fn read_beside(
    world: &World,
    patched: &Patched,
    joints: &[FaceId],
    rounds: &BTreeMap<FaceId, Round>,
) -> Result<(Vec<Spine>, BTreeMap<VertexId, VertexId>, Vec<Joint>), FaceId> {
    let now: BTreeMap<FaceId, FaceId> = patched.faces.iter().map(|(&new, &old)| (old, new)).collect();
    let mut sharp: BTreeMap<FaceId, (Vec<EdgeId>, [FaceId; 2])> = BTreeMap::new();
    let mut taken: BTreeSet<EdgeId> = BTreeSet::new();
    for round in rounds.values() {
        let [left, right] = round.supports;
        let (Some(&left), Some(&right)) = (now.get(&left), now.get(&right)) else {
            return Err(round.face);
        };
        // Where the band was: the nodes its vertices are drawn into, and the edges of its faces.
        let (mut nodes, mut own): (BTreeSet<VertexId>, BTreeSet<EdgeId>) = (BTreeSet::new(), BTreeSet::new());
        for &(f, _) in &round.faces {
            for edge in world.face(f).edges() {
                own.insert(edge.id());
                nodes.extend(edge.vertices().filter_map(|v| patched.nodes.get(&v.id()).copied()));
            }
        }
        let edges: Vec<EdgeId> = world
            .face(left)
            .edges()
            .filter(|edge| edge.faces().any(|g| g.id() == right))
            .map(|edge| edge.id())
            .filter(|edge| {
                patched.anew.get(edge).is_some_and(|node| nodes.contains(node))
                    || patched.edges.get(edge).is_some_and(|source| own.contains(source))
            })
            .collect();
        let edges = round.restored_run(world, left, edges).ok_or(round.face)?;
        if edges.is_empty() || edges.iter().any(|&edge| !taken.insert(edge)) {
            return Err(round.face);
        }
        sharp.insert(round.face, (edges, [left, right]));
    }
    let spines = spines(world, rounds, |round| sharp[&round.face].clone())?;
    // The sharp vertex at each end of a band with ends: where the path of its sharp edges starts and where it ends,
    // as the lanes of its left support run.
    let mut ends: BTreeMap<FaceId, [VertexId; 2]> = BTreeMap::new();
    let mut vertices: BTreeMap<VertexId, VertexId> = BTreeMap::new();
    for spine in &spines {
        let Some(contact) = rounds[&spine.round].ends else {
            continue;
        };
        let lane = |edge: EdgeId| world.edge(edge).lane_in(spine.supports[0]);
        let first = lane(spine.edges[0]).and_then(|l| l.start_vertex());
        let last = lane(spine.edges[spine.edges.len() - 1]).and_then(|l| l.end_vertex());
        let (Some(first), Some(last)) = (first, last) else {
            return Err(spine.round);
        };
        ends.insert(spine.round, [first.id(), last.id()]);
        vertices.entry(first.id()).or_insert(contact[0][0]);
        vertices.entry(last.id()).or_insert(contact[1][0]);
    }
    let mut joined = Vec::with_capacity(joints.len());
    for &f in joints {
        let corners = face_vertices(world, f);
        let joins: Vec<(FaceId, usize)> = rounds
            .values()
            .filter_map(|round| Some((round.face, round.ends?)))
            .flat_map(|(face, both)| {
                both.into_iter()
                    .enumerate()
                    .filter(|(_, end)| end.iter().any(|v| corners.contains(v)))
                    .map(move |(k, _)| (face, k))
                    .collect::<Vec<_>>()
            })
            .collect();
        let mut at: Vec<VertexId> = joins
            .iter()
            .filter_map(|&(face, k)| Some(ends.get(&face)?[k]))
            .collect();
        at.sort_unstable();
        at.dedup();
        let ([vertex], false) = (&at[..], joins.is_empty()) else {
            return Err(f);
        };
        joined.push(Joint {
            corner: matches!(world.face(f).blend(), Some(BlendKind::Corner)),
            face: f,
            name: world.face_name(f),
            vertex: *vertex,
            ends: joins,
        });
    }
    Ok((spines, vertices, joined))
}

/// Takes the blends `faces` out of the body and brings back the sharp edges under them: each support grows to its
/// sharp edge with the other support, and each edge that ended on a contact curve or at an end of a blend goes to the
/// sharp vertex at the end of that sharp edge ([`sharp_vertex`]). An edge the blend cut back grows there and keeps its
/// ID, name and flags, and its lanes the side of a blend they record ([`BlendSide`]): the contact curve of a blend that
/// stays (one the blends taken out stand on) is one contact curve again. An edge the blend made longer (a face that caps a concave blend took the end of the blend into
/// it) is cut back there: split at the sharp vertex, the piece up to the end of the blend goes with it, and what stays
/// is the edge with its ID where the edge ends at the end of the blend, the new edge of the split with its name and
/// flags where it starts there ([`World::split_edge`]). The rest of the body is not touched. A blend is read from what
/// its face records ([`BlendKind::Section`] and the sides of its contact curves, [`pm_topology::BlendSide`]): its
/// supports, its contact edges and its ends, for every cross section; a band that is a ring (no ends) comes out as a
/// closed sharp edge; the faces of one run are one band with one sharp edge ([`bands`]); the bands of one chain are read
/// in its direction, those on one pair of supports one band ([`chained`]). A corner face or an end face
/// among `faces` ([`Joint`]) has no sharp edge and goes with the bands it joins, which end at one sharp vertex
/// ([`sharp_ends`]).
///
/// # Parameters
/// - `world`: the world of the body, changed in place.
/// - `faces`: the rounds to take out, faces of one body, with the corner faces and end faces among them.
///
/// # Returns
/// The spines, one sharp edge per blend, the sharp vertices with the vertices they stand for, and the corner faces and
/// end faces taken out, and the chains of the bands.
///
/// # Preconditions
/// `faces` are faces of `world`.
///
/// # Errors
/// The blend that cannot be taken out: it is no band between two supports as its face records it (a band whose sides
/// are not recorded), its sharp edge or a sharp vertex at its ends cannot be found (an end of bands with fewer than
/// three supports and no edge that arrives), a corner face or an end face joins no band taken out, or a support or an
/// edge that grows at its end cannot be rebuilt around it. The world is a working copy then and its state is
/// meaningless.
///
/// # Cost
/// Per round its lanes, two intersections of an edge with a surface and one of two surfaces; per support its lanes.
pub(crate) fn unblend(world: &mut World, faces: &[FaceId]) -> Result<Unblended, FaceId> {
    unblend_with(world, faces, SharpSearch::Complete)
}

/// Whether all layers can be taken out using just the branches through their sharp ends.
/// A false result leaves the question open for a complete search.
///
/// # Preconditions
/// Each layer contains blend Faces of one Body ordered from supporting layers to supported ones.
///
/// # Errors
/// None. The original World is unchanged, including on an inconclusive search.
///
/// # Cost
/// One temporary copy of the World and one removal per layer until a layer fails.
/// Endpoints use the full search. The path between them is traced within one section diameter.
pub(crate) fn readable_at_ends(world: &World, layers: &[Vec<FaceId>]) -> bool {
    let mut copy = world.clone();
    layers
        .iter()
        .rev()
        .all(|layer| unblend_with(&mut copy, layer, SharpSearch::ThroughEnds).is_ok())
}

/// Remove the bands in one layer on the caller's working copy with the given search scope.
fn unblend_with(world: &mut World, faces: &[FaceId], scope: SharpSearch) -> Result<Unblended, FaceId> {
    let out: BTreeSet<FaceId> = faces.iter().copied().collect();
    let ReadBlends { joints, rounds, chains } = read_bands(world, faces)?;
    let band_of: BTreeMap<FaceId, FaceId> = rounds
        .values()
        .flat_map(|r| r.faces.iter().map(move |&(f, _)| (f, r.face)))
        .collect();
    let mut work = Work {
        sharp: Vec::new(),
        growths: BTreeMap::new(),
        cuts: BTreeMap::new(),
        stands_for: BTreeMap::new(),
    };
    let (sharp_ends, joints) = sharp_ends(world, &mut work, &out, &rounds, &joints)?;
    let mut sharp = BTreeMap::new();
    for round in rounds.values() {
        let ends = sharp_ends.get(&round.face).copied();
        sharp.insert(round.face, sharp_run(world, round, ends, scope).ok_or(round.face)?);
    }
    // The round at a support or a vertex, for a failure there: the first of `faces` it borders.
    let bordering = |world: &World, face: FaceId| -> FaceId {
        faces
            .iter()
            .copied()
            .find(|&f| world.face(f).edges().any(|e| e.faces().any(|g| g.id() == face)))
            .unwrap_or(faces[0])
    };
    let at_vertex = |world: &World, vertex: VertexId| -> FaceId {
        faces
            .iter()
            .copied()
            .find(|&f| world.face(f).edges().any(|e| e.vertices().any(|v| v.id() == vertex)))
            .unwrap_or(faces[0])
    };
    let neighbours: BTreeSet<FaceId> = faces
        .iter()
        .flat_map(|&f| {
            world
                .face(f)
                .edges()
                .flat_map(|e| e.faces().map(|g| g.id()).collect::<Vec<_>>())
        })
        .filter(|g| !out.contains(g))
        .collect();
    let mut plans = Vec::new();
    for &n in &neighbours {
        plans.extend(
            plan_reroutes(world, &out, (&rounds, &band_of), &sharp, &work, n).ok_or_else(|| bordering(world, n))?,
        );
    }
    let growing_at: BTreeMap<(EdgeId, VertexId), FaceId> = work
        .growths
        .keys()
        .map(|&(edge, p)| ((edge, p), at_vertex(world, p)))
        .collect();
    crate::align::reroute(world, plans, &BTreeSet::new()).map_err(|why| bordering(world, why.face))?;
    // An edge that grows keeps its flags: each lane of its growth records the side of a blend that the lane of the edge
    // in the same face records, so that a contact curve of a blend that stays, grown back where a blend taken out cut
    // it, is one contact curve again once the growth is merged into it.
    for (&(edge, _), growth) in &work.growths {
        let sides: Vec<(LaneId, Option<BlendSide>)> = world
            .edge(growth.edge)
            .lanes()
            .map(|l| {
                let kept = world.edge(edge).lane_in(l.face().id()).and_then(|k| k.blend_side());
                (l.id(), kept)
            })
            .collect();
        for (lane, side) in sides {
            world.lane_mut(lane).set_blend_side(side);
        }
    }
    for round in rounds.values() {
        let closed = round
            .run
            .iter()
            .flat_map(|run| run.courses.iter().flatten())
            .any(|c| c.is_closed());
        if closed {
            // The band of a closed run is a ring: one ring edge under it.
            let [(ring, _)] = &sharp[&round.face].edges[..] else {
                return Err(round.face);
            };
            mark_share_zero(world, round, ring.edge).ok_or(round.face)?;
        }
    }
    let spines = spines(world, &rounds, |r| (sharp[&r.face].edge_ids(), r.supports))?;
    for &f in faces {
        world.remove_face(f);
    }
    for ((edge, p), growth) in &work.growths {
        if merge_extension(
            world,
            *edge,
            &[],
            growth.edge,
            growth.range,
            growth.beyond_data.as_ref(),
        )
        .is_err()
        {
            return Err(growing_at[&(*edge, *p)]);
        }
    }
    Ok(Unblended {
        spines,
        vertices: work.stands_for,
        joints,
        chains,
    })
}

#[cfg(test)]
mod tests {
    use crate::SectionCourses;
    use pm_analysis::prelude::*;
    use pm_geometry::Law;
    use pm_topology::BodyId;

    use super::*;
    use crate::blend::NARROW_KINK;
    use crate::blend::{BlendCell, BlendChainSpec, BlendOptions, blend, definition};
    use crate::boolean_tests::{block, column, name_all};
    use pm_naming::Name;
    use pm_topology::BlendSide;
    use std::f64::consts::PI;

    /// The relative target of the volumes.
    const VOLUME_TARGET: f64 = 1e-9;

    #[test]
    fn shares_one_run_apart_are_one_place_on_a_closed_run_only() {
        let samples = || {
            vec![
                pm_geometry::Sample { at: 0.25, value: 1.0 },
                pm_geometry::Sample { at: 0.75, value: 2.0 },
            ]
        };
        let closed = RunCourse::new(samples(), pm_geometry::Transition::Straight, true);
        let open = RunCourse::new(samples(), pm_geometry::Transition::Straight, false);
        // The place at the arc length 6 of a run of 20, as a part ending there over the place where the run closes
        // records it along the run (a run further) and against it (a run before); the start and the end of the run.
        let place = 6.0 / 20.0;
        for (a, b) in [(place, place + 1.0), (place - 1.0, place), (0.0, 1.0), (1.0, 0.0)] {
            assert!(same_share(&closed, a, b) && same_share(&closed, b, a), "{a} and {b}");
            assert!(!same_share(&open, a, b), "{a} and {b} on an open run");
        }
        assert!(same_share(&open, place, place) && same_share(&closed, place, place));
        assert!(!same_share(&closed, place, place + 0.5));
    }

    /// The block from the origin to (40, 20, 10).
    fn plate(world: &mut World) -> BodyId {
        let body = block(world, 1, Vec3::ZERO, Vec3::new(40.0, 20.0, 10.0));
        name_all(world);
        body
    }

    /// The edge of `body` between two points, by its vertices.
    fn edge(world: &World, body: BodyId, a: Vec3, b: Vec3) -> EdgeId {
        let at = |v: Option<pm_topology::VertexRef<'_>>, q: Vec3| v.is_some_and(|v| v.point().coincides(q, 1e-9));
        world
            .body(body)
            .edges()
            .find(|e| (at(e.start(), a) && at(e.end(), b)) || (at(e.start(), b) && at(e.end(), a)))
            .map(|e| e.id())
            .expect("an edge between the two points")
    }

    /// Rounds `edges` of `body` with the radius `r`, as one call.
    fn round(world: &mut World, body: BodyId, edges: &[EdgeId], r: f64) {
        blended(world, body, edges, BlendSection::circular(Law::Constant(r)));
    }

    /// Blends `edges` of `body` with `section`, one chain per edge, as one call.
    fn blended(world: &mut World, body: BodyId, edges: &[EdgeId], section: BlendSection) {
        let section = Arc::new(section);
        let specs: Vec<BlendChainSpec> = edges
            .iter()
            .map(|&e| BlendChainSpec {
                edges: vec![e],
                section: section.clone(),
                skip_unblendable: false,
                courses: SectionCourses::default(),
            })
            .collect();
        let name = |w: &World, cell: BlendCell| match cell {
            BlendCell::Blend(e) => w.edge_name(e),
            BlendCell::Corner(v) | BlendCell::End(_, v) => w.vertex_name(v),
        };
        blend(world, body, &specs, BlendOptions::default(), name).expect("the blend");
    }

    /// The blend faces of `body`.
    fn blends(world: &World, body: BodyId) -> Vec<FaceId> {
        world
            .body(body)
            .faces()
            .filter(|f| f.blend().is_some())
            .map(|f| f.id())
            .collect()
    }

    /// The areas of the faces of `body` with their names.
    fn areas(world: &World, body: BodyId) -> Vec<(Name, f64)> {
        world
            .body(body)
            .faces()
            .map(|f| (f.name().clone(), f.area().expect("converges")))
            .collect()
    }

    /// Builds the blends of `unblended` again on `body`, each with its section along its edges and its courses, the
    /// closed edge of a closed run a ring again first, as the blend builds them again.
    fn blended_again(world: &mut World, body: BodyId, unblended: &Unblended) {
        for spine in &unblended.spines {
            spine.close_into_ring(world);
        }
        let specs: Vec<BlendChainSpec> = unblended
            .spines
            .iter()
            .map(|spine| BlendChainSpec {
                edges: spine.edges.clone(),
                section: spine.section_along_edges(world),
                skip_unblendable: false,
                courses: spine.section_courses(world),
            })
            .collect();
        let name = |w: &World, cell: BlendCell| match cell {
            BlendCell::Blend(e) => w.edge_name(e),
            BlendCell::Corner(v) | BlendCell::End(_, v) => w.vertex_name(v),
        };
        blend(world, body, &specs, BlendOptions::default(), name).expect("the blend again");
    }

    /// The four edges of the top of the plate.
    fn top_rim(world: &World, body: BodyId) -> [EdgeId; 4] {
        let corner = |x: f64, y: f64| Vec3::new(x, y, 10.0);
        [
            edge(world, body, corner(0.0, 0.0), corner(40.0, 0.0)),
            edge(world, body, corner(40.0, 0.0), corner(40.0, 20.0)),
            edge(world, body, corner(40.0, 20.0), corner(0.0, 20.0)),
            edge(world, body, corner(0.0, 20.0), corner(0.0, 0.0)),
        ]
    }

    fn volume(world: &World, body: BodyId) -> f64 {
        world
            .body(body)
            .mass_properties(8000.0 * VOLUME_TARGET)
            .expect("the volume converges")
            .volume
    }

    #[test]
    fn taking_out_one_round_brings_back_the_sharp_edge() {
        let mut world = World::new();
        let body = plate(&mut world);
        let e = top_rim(&world, body)[0];
        round(&mut world, body, &[e], 2.0);
        let rounds: Vec<FaceId> = world
            .body(body)
            .faces()
            .filter(|f| f.blend().is_some())
            .map(|f| f.id())
            .collect();
        assert!(readable_at_ends(&world, std::slice::from_ref(&rounds)));
        let mut local = world.clone();
        let checked = unblend_with(&mut local, &rounds, SharpSearch::ThroughEnds).expect("both ends are known");
        let unblended = unblend(&mut world, &rounds).expect("a band between two supports");
        assert_eq!(checked.spines.len(), unblended.spines.len());
        assert_eq!(local.body(body).edges().count(), world.body(body).edges().count());
        assert_eq!(local.body(body).faces().count(), world.body(body).faces().count());
        assert!(local.check_topology(pm_topology::CheckScope::Operation).is_empty());
        assert!((volume(&local, body) - volume(&world, body)).abs() < VOLUME_TARGET);
        assert_eq!(unblended.spines.len(), 1);
        assert!(world.check_topology(pm_topology::CheckScope::Operation).is_empty());
        assert_eq!(world.body(body).faces().count(), 6);
        assert_eq!(world.body(body).edges().count(), 12);
        assert_eq!(world.body(body).vertices().count(), 8);
        assert!((volume(&world, body) - 8000.0).abs() < 1e-6);
    }

    #[test]
    fn taking_out_the_rounds_of_a_corner_face_brings_back_the_point_of_their_three_supports() {
        // The three edges at the corner (40, 20, 10) of the plate rounded by 2: three rounds and the corner face of
        // the ball where they meet. Taken out together, the plate is whole again; the corner face has no sharp edge,
        // and its rounds end at the point of the top and the two sides, the vertex the corner face stands for.
        let mut world = World::new();
        let body = plate(&mut world);
        let at = Vec3::new(40.0, 20.0, 10.0);
        let edges = [
            Vec3::new(0.0, 20.0, 10.0),
            Vec3::new(40.0, 0.0, 10.0),
            Vec3::new(40.0, 20.0, 0.0),
        ]
        .map(|other| edge(&world, body, at, other));
        round(&mut world, body, &edges, 2.0);
        let taken = blends(&world, body);
        let corner = *taken
            .iter()
            .find(|&&f| world.face(f).blend() == Some(&BlendKind::Corner))
            .expect("the corner face");
        let name = world.face_name(corner);
        let unblended = unblend(&mut world, &taken).expect("the rounds and their corner");
        assert_eq!(unblended.spines.len(), 3);
        name_all(&mut world);
        assert!(world.deep_check(None).is_empty());
        assert_eq!(
            (world.body(body).faces().count(), world.body(body).edges().count()),
            (6, 12)
        );
        assert!((volume(&world, body) - 8000.0).abs() < 1e-6);
        let [joint] = &unblended.joints[..] else {
            panic!("one joint: {:?}", unblended.joints);
        };
        assert!(joint.corner && joint.name == name);
        assert!(world.vertex(joint.vertex).point().coincides(at, 1e-9));
        let mut joined: Vec<FaceId> = joint.ends.iter().map(|&(round, _)| round).collect();
        joined.sort_unstable();
        let mut rounds: Vec<FaceId> = unblended.spines.iter().map(|s| s.round).collect();
        rounds.sort_unstable();
        assert_eq!(joined, rounds, "the corner joins its three rounds");
        assert!(
            unblended
                .spines
                .iter()
                .all(|s| world.edge(s.edges[0]).vertices().any(|v| v.id() == joint.vertex))
        );
    }

    #[test]
    fn the_point_of_three_supports_is_the_vertex_an_edge_that_arrives_finds() {
        // The four rounds of the top of the plate mitre at its corners, where the vertical edges arrive: taken out,
        // each corner is the end of a vertical edge grown up to the top. The point common to the top and the two sides
        // at a corner, sought from the vertices of the end without an edge, is that point; with two supports there is
        // none.
        let mut world = World::new();
        let body = plate(&mut world);
        let rim = top_rim(&world, body);
        round(&mut world, body, &rim, 2.0);
        let corner = Vec3::new(40.0, 20.0, 10.0);
        let near: Vec<VertexId> = world
            .body(body)
            .vertices()
            .filter(|v| v.point().dist(corner) < 4.0)
            .map(|v| v.id())
            .collect();
        let supports = [Vec3::Z, Vec3::X, Vec3::Y].map(|normal| {
            world
                .body(body)
                .faces()
                .find(|f| {
                    use pm_face_algorithms::prelude::*;
                    f.blend().is_none() && f.normal(f.inner_point()).coincides(normal, 1e-9)
                })
                .expect("a support")
                .id()
        });
        let mut ordered = supports.to_vec();
        ordered.sort_unstable();
        let mut work = Work {
            sharp: Vec::new(),
            growths: BTreeMap::new(),
            cuts: BTreeMap::new(),
            stands_for: BTreeMap::new(),
        };
        let mut copy = world.clone();
        let found = meeting_vertex(&mut copy, &mut work, &ordered, &near, 2.0).expect("three planes");
        assert!(
            copy.vertex(found).point().coincides(corner, 1e-9),
            "{:?}",
            copy.vertex(found).point()
        );
        assert_eq!(
            meeting_vertex(&mut copy, &mut work, &ordered, &near, 2.0),
            Some(found),
            "a sharp vertex made before is the one there"
        );
        assert_eq!(meeting_vertex(&mut copy, &mut work, &ordered[..2], &near, 2.0), None);
        let taken = blends(&world, body);
        unblend(&mut world, &taken).expect("bands between two supports");
        let arrived = world
            .body(body)
            .vertices()
            .find(|v| v.point().coincides(corner, 1e-9))
            .expect("the corner, where the vertical edge grew to");
        assert!(arrived.point().coincides(copy.vertex(found).point(), 1e-9));
    }

    #[test]
    fn taking_out_a_round_with_its_end_faces_ends_its_sharp_edge_at_the_vertices_where_its_chain_ended() {
        // The top edge of the arc of the D-shaped prism rounded by 1 ends at its cross sections through the vertical
        // edges at the corners, closed by end faces. Taken out with them, the prism is whole again: the vertices at
        // the corners, which keep the edges of the top along the lines, are the ends of the sharp edge, and the
        // vertical edges grow up to them again.
        let mut world = World::new();
        let body = crate::blend_tests::d_prism(&mut world);
        let corners: Vec<(VertexId, Vec3)> = world
            .body(body)
            .vertices()
            .filter(|v| (v.point().z - 10.0).abs() < 1e-9 && v.point().x > 0.0)
            .map(|v| (v.id(), v.point()))
            .collect();
        assert_eq!(corners.len(), 2);
        let arc = world
            .body(body)
            .edges()
            .find(|e| matches!(e.curve(), pm_geometry::Curve::Circle(_)) && e.vertices().all(|v| v.point().z > 9.0))
            .map(|e| e.id())
            .expect("the top edge of the arc");
        let before = volume(&world, body);
        round(&mut world, body, &[arc], 1.0);
        let taken = blends(&world, body);
        assert_eq!(taken.len(), 3, "the round and its two end faces");
        let unblended = unblend(&mut world, &taken).expect("the round and its end faces");
        name_all(&mut world);
        assert!(world.deep_check(None).is_empty());
        assert_eq!(world.body(body).faces().count(), 6);
        assert!((volume(&world, body) - before).abs() < 1e-6);
        assert_eq!(unblended.joints.len(), 2);
        let round = unblended.spines[0].round;
        let mut ends: Vec<usize> = Vec::new();
        for joint in &unblended.joints {
            assert!(!joint.corner);
            let [(of, end)] = joint.ends[..] else {
                panic!("an end face closes one round: {:?}", joint.ends);
            };
            assert_eq!(of, round);
            ends.push(end);
            assert!(
                corners.iter().any(|&(v, _)| v == joint.vertex),
                "the vertex at the corner stays"
            );
        }
        ends.sort_unstable();
        assert_eq!(ends, vec![0, 1], "one at each end of the round");
    }

    #[test]
    fn taking_out_a_rim_with_mitres_brings_back_all_its_corners() {
        let mut world = World::new();
        let body = plate(&mut world);
        let rim = top_rim(&world, body);
        round(&mut world, body, &rim, 2.0);
        let rounds: Vec<FaceId> = world
            .body(body)
            .faces()
            .filter(|f| f.blend().is_some())
            .map(|f| f.id())
            .collect();
        assert_eq!(rounds.len(), 4);
        let unblended = unblend(&mut world, &rounds).expect("bands between two supports");
        assert_eq!(unblended.spines.len(), 4);
        name_all(&mut world);
        assert!(world.deep_check(None).is_empty());
        assert_eq!(world.body(body).faces().count(), 6);
        assert_eq!(world.body(body).edges().count(), 12);
        assert!((volume(&world, body) - 8000.0).abs() < 1e-6);
        // The edges under the rim keep their identity: the vertical edges grew, as the chains of a new round ask.
        edge(&world, body, Vec3::ZERO, Vec3::new(0.0, 0.0, 10.0));
    }

    #[test]
    fn taking_out_a_chamfer_brings_back_the_sharp_edge_with_each_support_on_its_side() {
        // The chamfer of offsets 1 and 2 on the top edge y = 0 of the plate: taken out, the plate is whole again, the
        // spine stands on the top and the front with the support of the left offset first, as the face recorded it,
        // and the chamfer built again from the spine is the same chamfer: every face keeps its area.
        let mut world = World::new();
        let body = plate(&mut world);
        let e = top_rim(&world, body)[0];
        blended(
            &mut world,
            body,
            &[e],
            BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(2.0)),
        );
        let before = areas(&world, body);
        let chamfer = blends(&world, body);
        let left = world
            .face(chamfer[0])
            .lanes()
            .find(|l| l.blend_side() == Some(BlendSide::Left))
            .and_then(|l| l.partner())
            .expect("a support on the left")
            .face()
            .id();
        let unblended = unblend(&mut world, &chamfer).expect("a band between two supports");
        assert!(world.check_topology(pm_topology::CheckScope::Operation).is_empty());
        assert_eq!(world.body(body).faces().count(), 6);
        assert!((volume(&world, body) - 8000.0).abs() < 1e-6);
        let [spine] = &unblended.spines[..] else {
            panic!("one spine");
        };
        assert_eq!(spine.supports[0], left);
        assert!(matches!(spine.section.constant_offsets(), Some(offsets) if offsets == [1.0, 2.0]));
        name_all(&mut world);
        blended_again(&mut world, body, &unblended);
        let after = areas(&world, body);
        assert_eq!(after.len(), before.len());
        for (name, area) in &before {
            let again = after
                .iter()
                .find(|(n, _)| n == name)
                .map(|&(_, a)| a)
                .expect("the face, by its name");
            assert!((again - area).abs() < 1e-9, "{name:?}: {again} against {area}");
        }
    }

    #[test]
    fn taking_out_a_ring_round_brings_back_the_closed_edge_between_its_supports() {
        // The rim of the top of the cylinder of radius 10 and height 20 rounded by 2: a ring between the top and the
        // mantle. Taken out, the cylinder is whole again with the closed rim between them, and the ring built again on
        // it has the volume it had.
        let mut world = World::new();
        let body = column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 20.0);
        name_all(&mut world);
        let rim = world
            .body(body)
            .edges()
            .find(|e| e.is_ring() && e.curve().eval(0.0).z > 10.0)
            .map(|e| e.id())
            .expect("the top rim");
        round(&mut world, body, &[rim], 2.0);
        let rounded = volume(&world, body);
        let ring = blends(&world, body);
        assert_eq!(world.face(ring[0]).loops().count(), 2, "a ring band");
        assert!(
            !readable_at_ends(&world, std::slice::from_ref(&ring)),
            "a ring has no ends"
        );
        let unblended = unblend(&mut world, &ring).expect("a ring between two supports");
        name_all(&mut world);
        assert!(world.deep_check(None).is_empty());
        assert_eq!(world.body(body).faces().count(), 3);
        assert!((volume(&world, body) - PI * 100.0 * 20.0).abs() < 1e-6);
        let [spine] = &unblended.spines[..] else {
            panic!("one spine");
        };
        let [edge] = spine.edges[..] else {
            panic!("one closed edge");
        };
        assert!(world.edge(edge).is_ring());
        let mut faces: Vec<FaceId> = world.edge(edge).lanes().map(|l| l.face().id()).collect();
        let mut supports = spine.supports.to_vec();
        faces.sort();
        supports.sort();
        assert_eq!(faces, supports);
        blended_again(&mut world, body, &unblended);
        assert!((volume(&world, body) - rounded).abs() < 1e-6);
    }

    #[test]
    fn taking_out_a_concave_round_cuts_back_the_edge_its_cap_took_up_to_it() {
        // A wall from x = 0 to 10, y = −20 to 20, z = 0 to 30, and a plate from x = 0 to 40, y = −20 to 0, z = 0 to 10
        // against it: the concave edge between the top of the plate and the side x = 10 of the wall runs from y = −20
        // to the end y = 0 of the plate, beyond which the side of the wall goes on. Rounded by 2, the end of the plate
        // caps the round and takes its end into it, so the edge between the side of the wall and that end runs up to
        // the round at z = 12. Taken out, that edge is cut back to the sharp vertex (10, 0, 10) and the solid is the
        // sharp one again, 12000 + 6000; built again, the round adds (4 − π) · 20 as before.
        let mut world = World::new();
        let wall = block(&mut world, 1, Vec3::new(0.0, -20.0, 0.0), Vec3::new(10.0, 20.0, 30.0));
        let plate = block(&mut world, 2, Vec3::new(0.0, -20.0, 0.0), Vec3::new(40.0, 0.0, 10.0));
        crate::OperationsWorld::boolean(&mut world, wall, &[plate], crate::BoolOp::Unite).expect("the union");
        name_all(&mut world);
        let sharp = 18000.0;
        assert!((volume(&world, wall) - sharp).abs() < 1e-6);
        let foot = edge(&world, wall, Vec3::new(10.0, -20.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
        round(&mut world, wall, &[foot], 2.0);
        let rounded = volume(&world, wall);
        assert!((rounded - sharp - (4.0 - PI) * 20.0).abs() < 1e-6, "{rounded}");
        edge(&world, wall, Vec3::new(10.0, 0.0, 0.0), Vec3::new(10.0, 0.0, 12.0));
        let taken = blends(&world, wall);
        let unblended = unblend(&mut world, &taken).expect("a band between two supports");
        name_all(&mut world);
        assert!(world.deep_check(None).is_empty());
        assert!((volume(&world, wall) - sharp).abs() < 1e-6);
        edge(&world, wall, Vec3::new(10.0, 0.0, 0.0), Vec3::new(10.0, 0.0, 10.0));
        edge(&world, wall, Vec3::new(10.0, -20.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
        blended_again(&mut world, wall, &unblended);
        assert!((volume(&world, wall) - rounded).abs() < 1e-6);
    }

    /// `vertices` vertices and `edges` edges of a world, for their IDs.
    fn ids(vertices: usize, edges: usize) -> (Vec<VertexId>, Vec<EdgeId>) {
        let mut world = World::new();
        let v = (0..vertices)
            .map(|i| world.add_vertex(Vec3::new(i as f64, 0.0, 0.0), None, None))
            .collect();
        let line = pm_geometry::Curve::Line(pm_geometry::Line::new(Vec3::ZERO, Vec3::X));
        let e = (0..edges)
            .map(|_| world.add_edge(line.clone(), 0.0, 1.0, None, None, None, None))
            .collect();
        (v, e)
    }

    #[test]
    fn the_path_of_a_chain_that_reads_the_same_from_both_ends_starts_where_it_goes_on() {
        // Bands on the pairs P, Q, P: P shares two edges, m1 from 0 to 1 and m2 from 3 to 4, and Q one, q from 1 to 3.
        // From 0 the path goes on over q into m2; from 3, where m2 starts as well, nothing of Q starts at 4. One path.
        let (v, e) = ids(5, 3);
        let (m1, q, m2) = (e[0], e[1], e[2]);
        let p = vec![(m1, Some(v[0]), Some(v[1])), (m2, Some(v[3]), Some(v[4]))];
        let pairs = [p.clone(), vec![(q, Some(v[1]), Some(v[3]))], p];
        assert_eq!(path_of(&pairs, false), Some(vec![vec![m1], vec![q], vec![m2]]));
        // Read the other way, the mirror image: Q runs from 4 to 0 over m2 and m1 backwards; only 4 starts it then.
        let back = vec![(m2, Some(v[4]), Some(v[3])), (m1, Some(v[1]), Some(v[0]))];
        let pairs = [back.clone(), vec![(q, Some(v[3]), Some(v[1]))], back];
        assert_eq!(path_of(&pairs, false), Some(vec![vec![m2], vec![q], vec![m1]]));
    }

    #[test]
    fn the_path_of_a_band_takes_its_pieces_in_order_and_a_ring_alone_is_its_own() {
        let (v, e) = ids(3, 2);
        // Two pieces of one band, given out of order.
        let pieces = vec![(e[1], Some(v[1]), Some(v[2])), (e[0], Some(v[0]), Some(v[1]))];
        assert_eq!(path_of(&[pieces], false), Some(vec![vec![e[0], e[1]]]));
        // A ring, and a closed edge from its vertex round to it.
        assert_eq!(path_of(&[vec![(e[0], None, None)]], true), Some(vec![vec![e[0]]]));
        assert_eq!(
            path_of(&[vec![(e[0], Some(v[0]), Some(v[0]))]], true),
            Some(vec![vec![e[0]]])
        );
        // A chain of two bands that closes: from 0 to 1 and back.
        let pairs = [
            vec![(e[0], Some(v[0]), Some(v[1]))],
            vec![(e[1], Some(v[1]), Some(v[0]))],
        ];
        assert_eq!(path_of(&pairs, true), Some(vec![vec![e[0]], vec![e[1]]]));
    }

    #[test]
    fn a_ring_is_the_path_of_a_band_that_closes_beside_an_open_edge_of_its_supports() {
        // A column through a ball: its side in two pieces of one name, one meets the ball in a ring, the other in an
        // arc from 0 to 1. Of a band that closes only the ring closes; of one that does not, only the arc ends.
        let (v, e) = ids(2, 2);
        let (arc, ring) = ((e[0], Some(v[0]), Some(v[1])), (e[1], None, None));
        assert_eq!(path_of(&[vec![arc, ring]], true), Some(vec![vec![e[1]]]));
        assert_eq!(path_of(&[vec![arc, ring]], false), Some(vec![vec![e[0]]]));
        // A closed edge from its vertex round to it beside the arc: the same.
        let closed_edge = (e[1], Some(v[1]), Some(v[1]));
        assert_eq!(path_of(&[vec![arc, closed_edge]], true), Some(vec![vec![e[1]]]));
        // Two rings of one band that closes: two paths, none.
        let (_, two) = ids(0, 2);
        assert_eq!(path_of(&[vec![(two[0], None, None), (two[1], None, None)]], true), None);
        // A ring alone is the path of its band, the general case of the ring beside the arc.
        assert_eq!(path_of(&[vec![ring]], true), Some(vec![vec![e[1]]]));
    }

    #[test]
    fn a_chain_without_one_path_has_none() {
        let (v, e) = ids(4, 2);
        // Two edges between the supports of one band, apart: two paths, as two pieces of a support of one name each
        // share an edge with the other support.
        let apart = vec![(e[0], Some(v[0]), Some(v[1])), (e[1], Some(v[2]), Some(v[3]))];
        assert_eq!(path_of(std::slice::from_ref(&apart), false), None);
        // They are two paths, which the names of the supports do not tell apart.
        let mut both = vec![vec![vec![e[0]]], vec![vec![e[1]]]];
        both.sort_unstable();
        assert_eq!(paths_of(&[apart], false), both);
        assert_eq!(paths_of(&[], false), Vec::<Vec<Vec<EdgeId>>>::new());
        // A band of the chain without an edge that goes on from the one before.
        let pairs = [
            vec![(e[0], Some(v[0]), Some(v[1]))],
            vec![(e[1], Some(v[2]), Some(v[3]))],
        ];
        assert_eq!(path_of(&pairs, false), None);
        // A chain that should close and ends elsewhere.
        let pairs = [
            vec![(e[0], Some(v[0]), Some(v[1]))],
            vec![(e[1], Some(v[1]), Some(v[2]))],
        ];
        assert_eq!(path_of(&pairs, true), None);
        assert!(path_of(&pairs, false).is_some(), "the same chain, open");
    }

    #[test]
    fn a_round_that_stays_keeps_its_contact_curves_where_they_grow_back() {
        // The round of 2 on the round of 5 at the corner (40, 40) of the block cut the contact curves of the round of 5
        // on the two sides back below the top. Taken out alone, those edges grow back up to the top, and each lane of
        // the round of 5 along them records the side of its support over the whole edge again: the round of 5 is still
        // read as a band between the two sides, and taken out next it leaves the sharp block.
        let mut world = World::new();
        let (body, lower, upper) = crate::local::tests::rounded_twice(&mut world, 40.0);
        let height = |world: &World, e: EdgeId| {
            let ends: Vec<f64> = world.edge(e).vertices().map(|v| v.point().z).collect();
            (ends[1] - ends[0]).abs()
        };
        let contacts = |world: &World| -> Vec<(EdgeId, Option<BlendSide>)> {
            world
                .face(lower)
                .lanes()
                .filter(|l| l.edge().is_smooth() && l.partner().is_some_and(|p| p.face().blend().is_none()))
                .map(|l| (l.edge().id(), l.blend_side()))
                .collect()
        };
        let cut = contacts(&world);
        assert!(
            cut.iter()
                .all(|&(e, side)| side.is_some() && height(&world, e) < 20.0 - 1.0)
        );
        unblend(&mut world, &upper).expect("the round of 2");
        name_all(&mut world);
        assert!(world.deep_check(None).is_empty());
        let grown = contacts(&world);
        assert_eq!(grown.len(), 2, "one contact edge on each side");
        for (e, side) in grown {
            assert!((height(&world, e) - 20.0).abs() < 1e-9, "grown up to the top");
            assert!(side.is_some(), "the side of its support recorded over the whole edge");
        }
        unblend(&mut world, &[lower]).expect("the round of 5");
        name_all(&mut world);
        assert!(world.deep_check(None).is_empty());
        assert!((volume(&world, body) - 32000.0).abs() < 1e-6);
    }

    #[test]
    fn the_faces_of_a_run_are_one_band_with_one_sharp_edge() {
        // The top edge y = 0 of the plate rounded from 1 at x = 0 to 3 at a quarter of its length and 2 at x = 40,
        // which splits the round in two faces at x = 10. Taken out together, they are one band: one spine with one
        // sharp edge from end to end, the course of the run with its control places and values, read with the support
        // on the left of the spine on its left, and each face with its part of the run. Built again from the spine,
        // the round is the same. One of the two faces alone is no band.
        let mut world = World::new();
        let body = plate(&mut world);
        let e = top_rim(&world, body)[0];
        let at = |world: &World, x: f64| {
            world
                .edge(e)
                .vertices()
                .find(|v| v.point().coincides(Vec3::new(x, 0.0, 10.0), 1e-9))
                .expect("an end of the edge")
                .id()
        };
        let control = |place, value| crate::Control { place, value };
        let quarter = crate::ControlPlace::Along {
            path: vec![e],
            from: Some(at(&world, 0.0)),
            fraction: 0.25,
        };
        let courses = SectionCourses {
            size: vec![
                control(crate::ControlPlace::Vertex(at(&world, 0.0)), 1.0),
                control(quarter, 3.0),
                control(crate::ControlPlace::Vertex(at(&world, 40.0)), 2.0),
            ],
            rho: Vec::new(),
            transition: crate::Transition::Smooth,
        };
        let spec = BlendChainSpec {
            edges: vec![e],
            section: Arc::new(BlendSection::circular(Law::Constant(3.0))),
            skip_unblendable: false,
            courses,
        };
        let name = |w: &World, cell: BlendCell| match cell {
            BlendCell::Blend(e) => w.edge_name(e),
            BlendCell::Corner(v) | BlendCell::End(_, v) => w.vertex_name(v),
        };
        blend(&mut world, body, &[spec], BlendOptions::default(), name).expect("the blend");
        let rounded = volume(&world, body);
        let faces = blends(&world, body);
        assert_eq!(
            faces.len(),
            2,
            "the round is split at the control place inside the edge"
        );
        assert!(
            unblend(&mut world.clone(), &faces[..1]).is_err(),
            "a part of a run alone is no band"
        );

        let unblended = unblend(&mut world, &faces).expect("one band");
        assert!(world.check_topology(pm_topology::CheckScope::Operation).is_empty());
        assert!((volume(&world, body) - 8000.0).abs() < 1e-6);
        let [spine] = &unblended.spines[..] else {
            panic!("one spine");
        };
        assert_eq!(spine.edges.len(), 1, "one sharp edge under the band");
        assert_eq!(spine.section.max_size(), 3.0);
        let [Some(course), None] = &spine.courses else {
            panic!("a course of the size");
        };
        let samples: Vec<(f64, f64)> = course.samples().iter().map(|s| (s.at, s.value)).collect();
        let forward = [(0.0, 1.0), (0.25, 3.0), (1.0, 2.0)];
        let backward = [(0.0, 2.0), (0.75, 3.0), (1.0, 1.0)];
        let parts: Vec<[f64; 2]> = spine.parts.iter().map(|&(part, _, _)| part).collect();
        if samples == forward {
            assert_eq!(parts, vec![[0.0, 0.25], [0.25, 1.0]]);
        } else {
            assert_eq!(samples, backward);
            assert_eq!(parts, vec![[0.0, 0.75], [0.75, 1.0]]);
        }
        // The run reads with supports[0] on its left: along the lane of that support on the sharp edge.
        let lane = world
            .edge(spine.edges[0])
            .lane_in(spine.supports[0])
            .expect("a support of the edge");
        let start = lane.start_vertex().expect("an open edge").point();
        let first = if samples == forward { 0.0 } else { 40.0 };
        assert!(start.coincides(Vec3::new(first, 0.0, 10.0), 1e-9), "{start:?}");

        name_all(&mut world);
        blended_again(&mut world, body, &unblended);
        assert!((volume(&world, body) - rounded).abs() < 1e-6);
    }

    #[test]
    fn a_round_is_convex_where_its_surface_bends_away_from_its_outward_normal() {
        let mut world = World::new();
        let body = plate(&mut world);
        let e = top_rim(&world, body)[0];
        round(&mut world, body, &[e], 2.0);
        let f = world
            .body(body)
            .faces()
            .find(|f| f.blend().is_some())
            .expect("the round")
            .id();
        assert_eq!(round_is_convex(&world, f), Some(true));
    }

    #[test]
    fn the_rounds_in_the_way_are_those_at_the_chain_and_their_mitres() {
        let mut world = World::new();
        let body = plate(&mut world);
        let rim = top_rim(&world, body);
        round(&mut world, body, &rim, 1.0);
        let vertical = edge(&world, body, Vec3::ZERO, Vec3::new(0.0, 0.0, 9.0));
        let spec = |r: f64| {
            vec![BlendChainSpec {
                edges: vec![vertical],
                section: Arc::new(BlendSection::circular(Law::Constant(r))),
                skip_unblendable: false,
                courses: SectionCourses::default(),
            }]
        };
        let chains =
            definition::chains_of_whole_edges(&world, body, &spec(3.0), (|_| false, NARROW_KINK)).expect("the chain");
        assert_eq!(
            older_rounds(&world, &chains).len(),
            4,
            "the rim goes as a whole, around its mitres"
        );
        let chains =
            definition::chains_of_whole_edges(&world, body, &spec(0.5), (|_| false, NARROW_KINK)).expect("the chain");
        assert!(
            older_rounds(&world, &chains).is_empty(),
            "a smaller ball rolls onto the rim"
        );
    }

    /// The fit of a band of a size up to 3 around the rim of radius 10: its area, 2π · 10 around by a quarter circle
    /// of 3 across, times the linear resolution.
    const RING_BAND_VOLUME: f64 = 2.0 * PI * 10.0 * PI / 2.0 * 3.0 * LINEAR_RESOLUTION;

    /// The top rim of the column of radius 10 and height 20, a ring, with the start of its range.
    fn top_ring(world: &World, body: BodyId) -> (EdgeId, Vec3) {
        let rim = world
            .body(body)
            .edges()
            .find(|e| e.is_ring() && e.curve().eval(e.t0()).z > 10.0)
            .expect("the top rim");
        (rim.id(), rim.curve().eval(rim.t0()))
    }

    /// The courses of the sizes `controls` around the ring `rim` (per control the share of the ring from the start of
    /// its range and the size there), straight.
    fn around_the_ring(rim: EdgeId, controls: &[(f64, f64)]) -> SectionCourses {
        SectionCourses {
            size: controls
                .iter()
                .map(|&(fraction, value)| Control {
                    place: ControlPlace::Along {
                        path: vec![rim],
                        from: None,
                        fraction,
                    },
                    value,
                })
                .collect(),
            rho: Vec::new(),
            transition: pm_geometry::Transition::Straight,
        }
    }

    #[test]
    fn taking_out_the_band_of_a_course_around_a_ring_brings_back_the_closed_edge_with_a_vertex_where_its_run_closes() {
        // The top rim of the column, rounded from 1 at a quarter of its range to 3 at three quarters and back,
        // straight: two faces, the second over the start of the range of the ring, where its run closes. Taken out,
        // they are one band: the column is whole again with one closed edge between the top and the mantle, whose
        // vertex lies where the run closed, and the loop of each support is one lane along it. The parts of the band
        // are taken into the first run. Built again from the vertex at the same shares, the band is what it was.
        let mut world = World::new();
        let body = column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 20.0);
        name_all(&mut world);
        let (rim, start) = top_ring(&world, body);
        let courses = around_the_ring(rim, &[(0.25, 1.0), (0.75, 3.0)]);
        let section = BlendSection::circular(Law::Constant(3.0));
        crate::local::tests::blended_with(&mut world, body, &[rim], section, &courses);
        let rounded = volume(&world, body);
        let band = blends(&world, body);
        assert_eq!(band.len(), 2, "split at the two control places");
        let unblended = unblend(&mut world, &band).expect("one band around the rim");
        name_all(&mut world);
        assert_eq!(world.deep_check(None), vec![]);
        assert!((volume(&world, body) - PI * 100.0 * 20.0).abs() < 1e-6);
        let [spine] = &unblended.spines[..] else {
            panic!("one spine");
        };
        let [edge] = spine.edges[..] else {
            panic!("one closed edge");
        };
        let e = world.edge(edge);
        assert!(e.is_closed());
        let vertex = e.start().expect("closed at a vertex").point();
        assert!(vertex.coincides(start, 1e-9), "{vertex:?} against {start:?}");
        assert!(spine.courses[0].as_ref().is_some_and(|c| c.is_closed()));
        assert_eq!(spine.in_run_order(&world), Some(vec![edge]));
        let mut parts: Vec<[f64; 2]> = spine.parts.iter().map(|(part, _, _)| *part).collect();
        parts.sort_by(|a, b| a[0].total_cmp(&b[0]));
        assert_eq!(parts.len(), 2);
        for (part, expected) in parts.iter().zip([[0.25, 0.75], [0.75, 1.25]]) {
            assert!(
                (part[0] - expected[0]).abs() < 1e-12 && (part[1] - expected[1]).abs() < 1e-12,
                "{part:?}"
            );
        }
        for support in spine.supports {
            let along: Vec<usize> = world
                .face(support)
                .loops()
                .filter(|l| l.lanes().any(|x| x.edge().id() == edge))
                .map(|l| l.lanes().count())
                .collect();
            assert_eq!(along, vec![1], "one lane of {support:?} along the closed edge");
        }
        blended_again(&mut world, body, &unblended);
        assert_eq!(
            blends(&world, body).len(),
            2,
            "split at the two control places only, as on the ring again"
        );
        let again = volume(&world, body);
        assert!((again - rounded).abs() < RING_BAND_VOLUME, "{again} against {rounded}");
    }

    #[test]
    fn taking_out_a_course_of_one_value_around_a_ring_gives_it_back_from_the_vertex_on_the_closed_edge() {
        // One control place on the ring: the size 2 all around, one face around the rim. Taken out, its sharp edge is
        // a closed edge with a vertex, and the band built again from it is the round it was.
        let mut world = World::new();
        let body = column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 20.0);
        name_all(&mut world);
        let (rim, _) = top_ring(&world, body);
        let courses = around_the_ring(rim, &[(0.4, 2.0)]);
        let section = BlendSection::circular(Law::Constant(2.0));
        crate::local::tests::blended_with(&mut world, body, &[rim], section, &courses);
        let rounded = volume(&world, body);
        let band = blends(&world, body);
        assert_eq!(band.len(), 1, "one face around");
        let unblended = unblend(&mut world, &band).expect("one band around the rim");
        name_all(&mut world);
        assert_eq!(world.deep_check(None), vec![]);
        let [spine] = &unblended.spines[..] else {
            panic!("one spine");
        };
        assert!(world.edge(spine.edges[0]).is_closed());
        blended_again(&mut world, body, &unblended);
        assert_eq!(blends(&world, body).len(), 1, "one face around");
        let again = volume(&world, body);
        assert!((again - rounded).abs() < RING_BAND_VOLUME, "{again} against {rounded}");
    }

    /// The column with its top rim rounded by `courses`, the rim split at the start of its range into a closed edge
    /// first where `closed`; its volume. The rim and the vertex have the IDs of the same steps in any world.
    fn rim_rounded(courses: &SectionCourses, closed: bool) -> f64 {
        let mut world = World::new();
        let body = column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 20.0);
        name_all(&mut world);
        let (rim, start) = top_ring(&world, body);
        if closed {
            let vertex = world.add_vertex(start, None, None);
            world.split_edge(rim, world.edge(rim).t0(), vertex);
        }
        let section = BlendSection::circular(Law::Constant(3.0));
        crate::local::tests::blended_with(&mut world, body, &[rim], section, courses);
        volume(&world, body)
    }

    #[test]
    fn the_calls_of_blends_come_back_together_and_after_those_they_stand_on() {
        // Blends by the face of each: two of call 2 in different sizes, one of call 1, and four whose call is not
        // known, two of one size. The faces are those of two blocks, by their place.
        let mut world = World::new();
        let blocks = [1, 2].map(|n| block(&mut world, n, Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0)));
        let faces: Vec<FaceId> = blocks
            .iter()
            .flat_map(|&b| world.body(b).faces().map(|f| f.id()).collect::<Vec<_>>())
            .collect();
        let blend = |face: usize, number: u32, size: f64| Spine {
            round: faces[face],
            faces: vec![faces[face]],
            edges: Vec::new(),
            section: Arc::new(BlendSection::circular(Law::Constant(size))),
            supports: [faces[10], faces[11]],
            call: BlendCall {
                number,
                ..BlendCall::UNKNOWN
            },
            name: None,
            courses: [None, None],
            parts: Vec::new(),
        };
        let blends = [
            blend(1, 2, 5.0),
            blend(2, 0, 4.0),
            blend(3, 1, 3.0),
            blend(4, 0, 2.0),
            blend(5, 0, 4.0),
            blend(6, 2, 1.0),
        ];
        let spines: Vec<&Spine> = blends.iter().collect();
        let order = |stands_on: &[(usize, usize)]| -> Vec<Vec<usize>> {
            let of = |spine: &Spine| -> Vec<FaceId> {
                let own = stands_on.iter().filter(|(on, _)| faces[*on] == spine.round);
                own.map(|&(_, below)| faces[below]).collect()
            };
            let place = |spine: &&Spine| faces.iter().position(|&f| f == spine.round).expect("a face of a block");
            calls(&spines, of)
                .iter()
                .map(|call| call.iter().map(place).collect())
                .collect()
        };
        // Those not known first, by their sizes; the others by their numbers, the sizes of one call together.
        assert_eq!(order(&[]), [vec![2, 5], vec![4], vec![3], vec![1, 6]]);
        // A blend not known that stands on a later one waits for it, and one on a blend of its own call waits for none.
        assert_eq!(order(&[(4, 3), (6, 1)]), [vec![2, 5], vec![3], vec![4], vec![1, 6]]);
        // Calls that stand on each other are built all the same, the lowest number first.
        assert_eq!(order(&[(3, 1), (1, 3)]), [vec![2, 5], vec![4], vec![3], vec![1, 6]]);
    }

    #[test]
    fn the_places_of_a_course_around_a_closed_edge_are_mirrored_where_the_left_support_runs_against_it() {
        // The top rim of the column split at the start of its range into a closed edge. A course of 2 at the share 0,
        // 1 at 0.25 and 3 at 0.5, straight, read with the face whose lane runs along the edge on its left, has its
        // places at those shares of the edge from its vertex, the first at the vertex; the same course read with the
        // other face on its left runs the other way, its places at 0, 0.5 and 0.75 of that run, and they are the same
        // places on the edge. The edge made a ring again from its vertex has them at the same shares of its range, the
        // first at its start. Each rounds the rim as the course given by those places on the ring does. A ring has no
        // place where its run closes and no order of a run.
        let mut world = World::new();
        let body = column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 20.0);
        name_all(&mut world);
        let (rim, start) = top_ring(&world, body);
        let lane_face = |world: &World, way: Direction| {
            world
                .edge(rim)
                .lanes()
                .find(|l| l.direction() == way)
                .expect("a lane each way")
                .face()
                .id()
        };
        let (left, right) = (
            lane_face(&world, Direction::Along),
            lane_face(&world, Direction::Against),
        );
        let spine = |supports: [FaceId; 2], samples: &[(f64, f64)]| Spine {
            round: left,
            faces: vec![left],
            call: BlendCall::UNKNOWN,
            edges: vec![rim],
            section: Arc::new(BlendSection::circular(Law::Constant(3.0))),
            supports,
            name: None,
            courses: [
                Some(Arc::new(RunCourse::new(
                    samples
                        .iter()
                        .map(|&(at, value)| pm_geometry::Sample { at, value })
                        .collect(),
                    pm_geometry::Transition::Straight,
                    true,
                ))),
                None,
            ],
            parts: Vec::new(),
        };
        let given = [(0.0, 2.0), (0.25, 1.0), (0.5, 3.0)];
        let along = spine([left, right], &given);
        let against = spine([right, left], &[(0.0, 2.0), (0.5, 3.0), (0.75, 1.0)]);
        assert_eq!(along.in_run_order(&world), None, "a ring");
        let vertex = world.add_vertex(start, None, None);
        world.split_edge(rim, world.edge(rim).t0(), vertex);
        assert_eq!(along.in_run_order(&world), Some(vec![rim]));
        let places = |courses: &SectionCourses| -> Vec<(ControlPlace, f64)> {
            courses.size.iter().map(|c| (c.place.clone(), c.value)).collect()
        };
        let on_edge = |from: Option<VertexId>, fraction: f64| ControlPlace::Along {
            path: vec![rim],
            from,
            fraction,
        };
        let closed = [along.section_courses(&world), against.section_courses(&world)];
        let at_vertex = ControlPlace::Vertex(vertex);
        let expected = [
            vec![
                (at_vertex.clone(), 2.0),
                (on_edge(Some(vertex), 0.25), 1.0),
                (on_edge(Some(vertex), 0.5), 3.0),
            ],
            vec![
                (at_vertex, 2.0),
                (on_edge(Some(vertex), 0.5), 3.0),
                (on_edge(Some(vertex), 0.25), 1.0),
            ],
        ];
        for (courses, expected) in closed.iter().zip(&expected) {
            assert_eq!(&places(courses), expected);
        }
        along.close_into_ring(&mut world);
        assert!(world.edge(rim).is_ring(), "alone at its vertex over one turn");
        assert_eq!(world.edge(rim).curve().eval(world.edge(rim).t0()), start);
        let ring = [along.section_courses(&world), against.section_courses(&world)];
        let expected = [
            vec![
                (on_edge(None, 0.0), 2.0),
                (on_edge(None, 0.25), 1.0),
                (on_edge(None, 0.5), 3.0),
            ],
            vec![
                (on_edge(None, 0.0), 2.0),
                (on_edge(None, 0.5), 3.0),
                (on_edge(None, 0.25), 1.0),
            ],
        ];
        for (courses, expected) in ring.iter().zip(&expected) {
            assert_eq!(&places(courses), expected);
        }
        let general = rim_rounded(&around_the_ring(rim, &given), false);
        let built = closed.iter().map(|c| (c, true)).chain(ring.iter().map(|c| (c, false)));
        for (courses, on_closed_edge) in built {
            let mirrored = rim_rounded(courses, on_closed_edge);
            assert!(
                (mirrored - general).abs() < RING_BAND_VOLUME,
                "{mirrored} against {general}"
            );
        }
    }
}
