//! Whether Faces of the Body end a band around the Vertex at which its chain ends, so that a flat end Face would stand
//! in front of them or behind them.
//!
//! A flat end Face lies in the section through that Vertex. It closes a band that is open there: no Face of the Body
//! reaches from the one contact to the other. Faces that do reach end the band by themselves, and a flat end Face beside
//! them is wrong, however well it is sewn. [`Builder::wall_beyond`] names one of them and the places at which both
//! contacts come to them, and no finished Body holds such an end Face ([`EndFace::wall_beyond`]).
//!
//! The question is asked of the ball and the Body, not of the sheet: from the end of the last Edge on the ball goes on
//! ([`SectionWalk`]), with the size it has there, on the Surfaces of both supports, over smooth Edges onto the next Face
//! as anywhere along the chain. So a wall is seen as well where the search for a cap finds no way to build it: for want
//! of a rim that goes on far enough, of a contact inside a Face, or of a cut.
//!
//! - **The chain goes on.** Where the next Edge between the supports leaves the Vertex along the chain, up to
//!   [`WIDE_KINK`], the largest kink over which a chain goes on along the next Edge by any choice of the propagation,
//!   the band ends there by the choice of its Edges, and no Face ends it ([`ChainEnd::goes_on`]).
//! - **One wall.** A Face at the Vertex that has a rim there on the supports of both sides, or on what continues them,
//!   ends the band where both contacts come to it or to the Faces it goes on into over smooth Edges
//!   ([`ChainEnd::effect_of_wall`]). A contact comes to such a Face itself, across its rim, no farther inwards than the
//!   middle of the chain. Where the Face looks back at the chain ([`Stance::Rises`]), it grows over the end: before the
//!   Vertex its Surface counts beyond its rim as well, for the one contact, once the other has come to the Face itself.
//!   It may come to that contact anywhere on the chain, and beyond the Vertex at which the chain starts as far as the
//!   sheet holds that contact, up to a mitre or a cap. One that looks on does not grow: beside a contact that passes
//!   its rim by, the band goes on, e.g. before a side of a body lower than the radius of a round. A Face that both
//!   contacts pass by ends nothing, e.g. that of a block around the Edge smaller than the blend.
//! - **Faces that follow each other.** Where the wall around the end has sharp Edges, no Face of it may reach from the
//!   one contact to the other, and all of them together do. The search for a cap walks along them ([`Way`]). They end
//!   the band where each contact comes to one of them across its rim ([`ChainEnd::effect_of_way`]).
//! - **All Faces of the Body.** Where both contacts have left their supports for good and nothing of a section lies in
//!   the material any more, or outside of it for a concave blend, the Faces around it end the band together
//!   ([`ChainEnd::effect_of_faces`]). They count as they are, without what continues them: a band that runs on in the
//!   material below two of them is open. So is a band with a contact that stands in the material itself once it has
//!   left its supports, e.g. below a rib that rises beside the ridge. The boundary of the supports has to lead from the
//!   Vertex to both places without coming to an Edge between them: beyond such an Edge these Faces end another stretch
//!   of the blended line.
//! - **The band ends by itself.** Where a contact never leaves its supports, or no section stands beyond some place
//!   before both have left them, the ball comes to no wall that both contacts reach.
//!
//! **A Surface beyond its Face proves a wall only where it cuts every section.** Where Surfaces count beyond the rims of
//! their Faces, the two places at which the contacts meet them say nothing about what lies between: a contact may only
//! touch a rim, or the wall may let the band through. There the whole way of both contacts from the one place to the
//! other is asked, the one behind the wall and the other one before it ([`ChainEnd::is_cut`]). What that does not decide
//! proves no wall, and the flat end Face stands.
//!
//! **What runs along the band does not end it.** From the first place on where a contact comes to a wall, what is left
//! of the sections tells how the wall crosses the band ([`ChainEnd::follow`]). One wall may come to the other contact
//! as slowly as it likes, e.g. a bore a little beside a pin, and turn away from it for a while: it ends the band as
//! long as it crosses every section on the way there. Where several walls end the band together, each of them has to
//! cross it: a Face that takes less from it than a wall at [`WIDE_KINK`], over more than a width of the band in all,
//! leaves a narrower ridge beside itself, e.g. where a rib grows out of a support or where only one support goes on
//! beyond a ledge, and what ends that ridge ends another Edge.
//!
//! Not asked here: the flat Face of a corner ([`FlatEnd`]), which stands where the ball rests between the Faces of the
//! corner and is decided by them; the section that two blends share ([`FreeClosure`]), at which no Face is made; and an
//! end closed by a wall in whose Surface the section lies ([`CapSection`]) or that grows over the end (`grows` of a
//! [`SectionEnd`]), for which the search has found the wall itself.

use std::cell::OnceCell;
use std::collections::VecDeque;

use super::super::WIDE_KINK;
use super::super::definition::works_at;
use super::super::wall;
use super::*;
use pm_geometric_algorithms::{CurveSurfacePoint, SectionCurve, SectionStep, SectionWalk, WalkDirection};
use pm_numerics::{SolveError, tan};

/// At how many places over a length of its width a band is asked how much of it is left. A choice, not a tolerance:
/// every place costs the cuts of one section with the Faces near it, and an opening between those Faces that is shorter
/// than the way from one place to the next can be missed.
const PLACES_PER_WIDTH: f64 = 8.0;

/// How a Face at the Vertex where a chain ends stands to the way on of the chain ([`stance`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Stance {
    /// It looks back at the blend and stands in its way, so that it can grow over the end.
    Rises,
    /// Its plane holds the way on: no blend can end on it there.
    RunsAlong,
    /// It looks on: the blend runs out through it.
    FallsOff,
}

/// How the Face of `lane` stands at the Vertex where a chain ends to the way on of the chain, the unit vector `out`: by
/// the sine at which `out` meets its tangent plane there. A blend that takes material away (`convex`) ends at a Face
/// whose normal points back, one that fills a concave Edge at a Face whose normal points on. Up to [`MIN_CUT_SINE`] the
/// Face runs along: no Vertex could hold the place where a contact meets it.
///
/// # Preconditions
/// `t` is the parameter of the Edge of `lane` at that Vertex.
///
/// # Cost
/// One normal of the Face.
fn stance(lane: LaneRef<'_>, t: f64, (out, convex): (Vec3, bool)) -> Stance {
    let sine = lane.normal(t).dot(out);
    match classify(if convex { sine } else { -sine }, MIN_CUT_SINE) {
        Comparison::Less => Stance::Rises,
        Comparison::Within => Stance::RunsAlong,
        Comparison::Greater => Stance::FallsOff,
    }
}

/// Faces of the Body that close a band around the end of its chain.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(in crate::blend) struct WallBeyond {
    /// The Vertex at which the chain ends.
    pub vertex: VertexId,
    /// One of these Faces.
    pub face: FaceId,
    /// Per side of the band where its contact comes to them.
    pub contacts: [Vec3; 2],
}

impl WallBeyond {
    /// The failure of a blend that these Faces end, where no construction leads it up to them.
    ///
    /// # Cost
    /// O(1).
    pub fn refusal(self) -> BlendError {
        BlendError::WallBeyondEnd(self.vertex, self.face, self.contacts)
    }
}

/// The question stays open: a cut with the Body failed, no cross section stands at the end of the chain, a contact is not
/// known as far as there, or the middle of the chain is not found. That proves no wall, so the end Face stands.
struct Untold;

impl From<IntersectionError> for Untold {
    fn from(_: IntersectionError) -> Self {
        Untold
    }
}

impl From<SolveError> for Untold {
    fn from(_: SolveError) -> Self {
        Untold
    }
}

/// Where a contact has left its supports for good.
#[derive(Clone, Debug, PartialEq)]
struct Exit {
    station: f64,
    /// The Edges across which it left: one, or those that meet in the Vertex it passed. Empty where it left them where
    /// one piece of the band meets the next, or farther inwards than the middle of the chain.
    over: Vec<EdgeId>,
}

/// How a contact stands to the boundary of its Face where a part of its way begins.
#[derive(Clone, Debug, PartialEq)]
enum AtStart {
    Inside,
    /// It may stand on the boundary or just beyond it, with the Lanes of the Face that the part before has met there;
    /// without any where none is known.
    AtBoundary(Vec<LaneSpan>),
}

/// Where a contact stands at the end of a chain.
enum AtEnd {
    /// On this Face or its boundary, and how the way beyond begins there: its support on the last Edge, or the Face onto
    /// which it has gone on from there since, over an Edge that is smooth for the ball.
    On(FaceId, AtStart),
    /// Beside its supports, which it has left there.
    Beside(Exit),
}

/// What may end a band.
enum Barrier {
    Wall(Wall),
    Way(Way),
    /// The Faces of the Body as they are, together.
    Faces,
}

/// A Face at the Vertex that may end a band alone.
struct Wall {
    face: FaceId,
    /// Whether it grows over the end of the chain, so that its Surface counts beyond its rims before the Vertex: where
    /// it rises there ([`Stance::Rises`]).
    grows: bool,
    /// Its Surface beyond its rims as far as the band reaches before the Vertex.
    region: Box2,
    /// The Face with those it goes on into over smooth Edges, one after the other.
    faces: Vec<FaceId>,
}

/// Faces that follow each other, not over smooth Edges alone, from one that borders the support on the left around the
/// end of the chain to one that borders that on the right, and may end a band together.
struct Way {
    /// In their order.
    faces: Vec<FaceId>,
    /// The Edges between them, each with the Vertex at which the way turns from one Face to the next.
    joints: Vec<(EdgeId, VertexId)>,
}

impl Way {
    /// The Faces on which the search for a cap has found the places of both contacts. None where they go on into each
    /// other over smooth Edges alone, as one Face that its joints part.
    ///
    /// # Cost
    /// O(joints).
    fn of(world: &World, cap: &CapEnd) -> Option<Way> {
        let mut joints = cap.joints.iter();
        joints.any(|joint| !world.edge(joint.edge).is_smooth()).then(|| Way {
            faces: cap.faces.clone(),
            joints: cap.joints.iter().map(|joint| (joint.edge, joint.vertex)).collect(),
        })
    }
}

/// A piece of the band on an Edge of the chain, as its end sees it.
///
/// A place on the way of the ball is a station: on the last Edge the parameter of its curve, beyond the end what the
/// walk makes of it ([`SectionWalk`]), and on every Edge before the parameter of its own curve, turned and shifted so
/// that the stations run on from joint to joint.
struct Stretch<'a> {
    edge: EdgeRef<'a>,
    piece: &'a TracedPiece,
    /// The part of its Edge that it covers, in the parameter of that Edge, and beyond the Vertex at which the chain
    /// starts what the sheet holds of the band there.
    range: Range,
    /// Per side of the end the part of `range` over which its contact bounds the band: the whole chain, and beyond its
    /// start as far as the mitre or the cap there. None where that contact has ended before.
    held: [Option<Range>; 2],
    /// The way of the ball in that parameter.
    direction: WalkDirection,
    /// Its side for each side of the end: the other one where its Edge runs against the last.
    sides: [usize; 2],
    /// Whether its parameter runs against the stations.
    turned: bool,
    /// The station of the parameter 0.
    shift: f64,
}

/// What a barrier does to the band, as far as the ball has rolled.
enum Effect {
    /// It ends the band. Per side the station at which its contact comes to it.
    Ends([f64; 2]),
    /// It does not end it.
    Passes,
    /// The ball has to roll on to tell.
    Open,
}

/// The ways of both contacts over a part of the band.
struct ContactWays<'a> {
    /// Per side the curve of the contact, none where it stands still, and a point of its way.
    contacts: [(Option<&'a Curve>, Vec3); 2],
    /// The range of the part on the curves.
    range: Range,
    /// The way of the ball in their parameter.
    direction: WalkDirection,
    tolerance: f64,
}

impl ContactWays<'_> {
    /// The greatest distance of `p` from the box around these ways.
    ///
    /// # Cost
    /// The box of two curves.
    fn farthest_from(&self, p: Vec3) -> f64 {
        largest_exact(
            self.contacts.iter().map(|(curve, point)| match curve {
                Some(curve) => curve.bounding_box(self.range.lo(), self.range.hi()).farthest_from(p),
                None => point.dist(p),
            }),
            0.0,
            "distances to corners of boxes, the largest of which bounds a way; a tie changes nothing",
        )
    }
}

/// The part of a step of the ball over which its supports hold.
struct Rolled {
    step: SectionStep,
    range: Range,
    supports: [FaceId; 2],
}

/// A part of the band on the way of the ball.
enum Part<'a> {
    OnChain(&'a Stretch<'a>),
    /// Beyond the end of the chain.
    Beyond(&'a Rolled),
}

impl<'a> Part<'a> {
    /// The stations at which the ball, on its way in `direction`, comes to it and leaves it.
    fn stations(&self, direction: WalkDirection) -> [f64; 2] {
        match self {
            Part::OnChain(stretch) => stretch.ends().map(|t| stretch.station(t)),
            Part::Beyond(rolled) => direction.ordered([rolled.range.lo(), rolled.range.hi()]),
        }
    }

    /// The ways of both contacts between two of its `stations`, from the first to the second, with the ball on its way in
    /// `direction`.
    ///
    /// # Cost
    /// An evaluation of each contact.
    fn ways(&self, stations: (f64, f64), direction: WalkDirection) -> ContactWays<'a> {
        match self {
            Part::OnChain(stretch) => {
                let piece = stretch.piece;
                let range = stretch.part(stations);
                ContactWays {
                    contacts: stretch.sides.map(|side| {
                        let curve = piece.contacts[side].as_ref().map(|contact| &contact.curve);
                        (curve, piece.contact_point(side, range.lo()))
                    }),
                    range,
                    direction: stretch.direction,
                    tolerance: largest_tolerance([0, 1].map(|side| piece.contact_tolerance(side))),
                }
            }
            Part::Beyond(Rolled { step, .. }) => ContactWays {
                contacts: [0, 1].map(|side| {
                    let curve = step.contact(side).map(|path| &path.curve);
                    (curve, step.contact_point(side, stations.0))
                }),
                range: Range::spanning(stations.0, stations.1),
                direction,
                tolerance: step.tolerance(),
            },
        }
    }
}

/// A section of the band between its contacts.
struct BandSection {
    /// Where it stands on the way of the ball.
    station: f64,
    curve: SectionCurve,
    /// The parameters of the contacts on the curve, left and right.
    places: [f64; 2],
    supports: [FaceId; 2],
    tolerance: f64,
    /// Its length along the curve.
    length: f64,
    /// The box around it in space.
    space: Box3,
}

/// The ball on its way beyond the end of a chain.
struct Rolling {
    walk: SectionWalk,
    supports: [FaceId; 2],
    /// Where it stands, in the parameter of the walk.
    station: f64,
    /// Per side how its contact stands there to the boundary of its support.
    starts: [AtStart; 2],
    /// Per side the Faces its contact has come from over the place where it stands.
    came_from: [Vec<FaceId>; 2],
    /// The steps found ahead of it, the first of which holds the station.
    ahead: VecDeque<SectionStep>,
}

/// The end of a chain: what stands around its Vertex, and what the band does there.
///
/// Invariant: `strips` hold the supports of the pieces on the last Edge and of every part in `rolled`; `pieces` follow
/// each other from the station `at` inwards, `rolled` from there outwards without a gap; `far` is the greatest distance
/// of the Vertex from a corner of the box of an Edge of the strips. Established by [`ChainEnd::of`], and kept by
/// [`ChainEnd::roll`].
struct ChainEnd<'a> {
    edge: EdgeRef<'a>,
    v: VertexId,
    convex: bool,
    /// The largest radius of the cross sections along the chain.
    radius: f64,
    /// The width of the strips.
    width: f64,
    /// From the last Edge to beyond its end.
    direction: WalkDirection,
    /// The parameter of the end on the last Edge.
    at: f64,
    /// The Lanes of the last Edge on both sides of the blend.
    lanes: [LaneRef<'a>; 2],
    /// Per side the Face on which its contact stands at the end, or stood last before it.
    stands: [FaceId; 2],
    /// Per side the Faces the strip lies on, along the last Edge and beyond its end.
    strips: [Vec<FaceId>; 2],
    far: f64,
    /// Per side where its contact has left them.
    exits: [Option<Exit>; 2],
    /// The pieces of the band on the chain, from the end inwards, the first of them up to the end of the last Edge.
    pieces: Vec<Stretch<'a>>,
    /// How many of them lie on the near half of the chain, the last of which ends in its middle.
    near: usize,
    /// The way of the ball beyond the end, from there outwards.
    rolled: Vec<Rolled>,
    /// The Faces of the Body with their boxes, once a section is cut with them.
    faces: OnceCell<Vec<(FaceId, Box3)>>,
}

/// How a contact that leaves its Face in this direction crosses the boundary along its parameter.
fn leaving(direction: WalkDirection) -> Transition {
    match direction {
        WalkDirection::Up => Transition::Leaving,
        WalkDirection::Down => Transition::Entering,
    }
}

/// The Edges of `face` met at `crossing`.
fn edges_crossed(face: FaceRef<'_>, crossing: &Crossing) -> Vec<EdgeId> {
    let mut over: Vec<EdgeId> = crossing
        .lanes
        .iter()
        .map(|span| face.lane_at(span.lane).edge().id())
        .collect();
    over.dedup();
    over
}

/// The greatest distance of `p` from a corner of the box of an Edge of `face`.
///
/// # Cost
/// O(Edges of the Face).
fn far_corner(face: FaceRef<'_>, p: Vec3) -> f64 {
    largest_exact(
        face.edges().map(|e| e.space_box().farthest_from(p)),
        0.0,
        "distances to corners of boxes, the largest of which bounds a way; a tie changes nothing",
    )
}

/// The first place on the way of a contact in `direction` from `from` to `to` where it leaves `face`, with how the way
/// beyond `to` starts. A crossing at `to` is left to that way, which sees the other side of it.
///
/// A way that starts at the boundary and runs on outside of the Face leaves it at `from`, over the Lanes that the way
/// before has met there. It can start beside them by more than the tolerance of the Edge, since that way can be known
/// less closely. Where no Lane has been met, it leaves over the one on which it starts, if any.
///
/// # Errors
/// Those of [`FaceAlgorithmsFaceRef::crossings`].
///
/// # Cost
/// The crossings of the contact with the boundary of its Face; up to two classifications where the way starts at the
/// boundary and no crossing is found there.
fn leaves(
    face: FaceRef<'_>,
    (curve, on_support, tol): (&Curve, &PCurve, f64),
    (direction, from, to): (WalkDirection, f64, f64),
    start: &AtStart,
) -> Result<(Option<Crossing>, AtStart), IntersectionError> {
    let way = Range::spanning(from, to);
    let mut hits = face.crossings(curve, on_support, way.lo(), way.hi(), tol)?;
    if direction == WalkDirection::Down {
        hits.reverse();
    }
    let bounds = |hit: &Crossing| direction.ordered([hit.t0, hit.t1]);
    let one_place = |a: f64, b: f64| curve.eval(a).coincides(curve.eval(b), tol);
    let starts = hits.first().is_some_and(|hit| one_place(from, bounds(hit)[0]));
    if let (AtStart::AtBoundary(met), false) = (start, starts) {
        let first = hits.first().map_or(to, |hit| bounds(hit)[0]);
        if face.classify(on_support.eval((from + first) / 2.0)) == Containment::Outside {
            let mut lanes: Vec<LaneSpan> = met
                .iter()
                .map(|&span| LaneSpan {
                    t0: from,
                    t1: from,
                    ..span
                })
                .collect();
            if lanes.is_empty()
                && let Containment::Boundary(lane, t) = face.classify(on_support.eval(from))
            {
                lanes.push(LaneSpan {
                    lane,
                    t0: from,
                    t1: from,
                    lane_t0: t,
                    lane_t1: t,
                });
            }
            let crossing = Crossing {
                t0: from,
                t1: from,
                lanes,
                kind: leaving(direction),
            };
            return Ok((Some(crossing), AtStart::Inside));
        }
    }
    let ends = hits.last().filter(|hit| one_place(bounds(hit)[1], to));
    let met = ends.map(|hit| hit.lanes.clone());
    let decided = hits.len() - usize::from(met.is_some());
    let first = hits
        .into_iter()
        .take(decided)
        .find(|hit| hit.kind == leaving(direction));
    Ok((first, met.map_or(AtStart::Inside, AtStart::AtBoundary)))
}

/// The Faces on which the strip of the blend lies along `edge` on the side `side`, over all pieces of it in `traced`:
/// those the contact rolls on, and those between them and the Edge that the ball passes without standing on them
/// ([`TracedPiece::passed`]).
///
/// # Cost
/// O(pieces of the Edge and Faces of the strip).
fn strip_of(traced: &[TracedPiece], edge: EdgeId, side: usize) -> Vec<FaceId> {
    let mut faces = Vec::new();
    for piece in traced.iter().filter(|p| p.edge == edge) {
        for &face in piece.passed[side].iter().chain([&piece.supports[side]]) {
            if !faces.contains(&face) {
                faces.push(face);
            }
        }
    }
    faces
}

/// The shorter of two ways along one curve, or the one that is known.
fn shorter(a: Option<f64>, b: Option<f64>) -> Option<f64> {
    match (a, b) {
        (Some(a), Some(b)) => Some(smaller_exact(
            a,
            b,
            "ways along one curve, the shorter of which bounds what is left of it; a tie changes nothing",
        )),
        (known, found) => known.or(found),
    }
}

impl<'a> Stretch<'a> {
    /// The pieces in `traced` of the band on `chain`, which ends at the end `k` (0 at the start of its Edge, 1 at the
    /// end) of the piece `i`, from there inwards, with how many of them lie on its near half: as far as the middle of
    /// the chain by the length of its Edges, where a piece that goes on beyond it is divided. The piece `i` counts up
    /// to the end of its Edge, also where a flat end that leans back has cut it. Beyond the Vertex at which the chain
    /// starts the band goes on as far as the finished sheet holds one of its contacts, by `held`.
    ///
    /// # Preconditions
    /// The contacts of the piece `i` are known at that end.
    ///
    /// # Errors
    /// [`Untold`] where the place of the middle on its Edge is not found.
    ///
    /// # Cost
    /// The length of every Edge of the chain, and per Edge O(joints + pieces).
    fn of_chain(
        world: &'a World,
        traced: &'a [TracedPiece],
        (chain, held): (&Chain, Option<&HeldContacts>),
        (i, k): (usize, usize),
    ) -> Result<(Vec<Self>, usize), Untold> {
        let last = &traced[i];
        let onwards = [WalkDirection::Down, WalkDirection::Up][k];
        // What is left of the way to the middle of the chain; none beyond it.
        let mut left = Some(chain.edges.iter().map(|&x| world.edge(x).length()).sum::<f64>() / 2.0);
        // The end at which the ball leaves the Edge that is asked, and its station.
        let mut outer = (last.edge, onwards == WalkDirection::Up);
        let mut station = [world.edge(last.edge).t0(), world.edge(last.edge).t1()][k];
        let mut pieces: Vec<Self> = Vec::new();
        let mut near = None;
        loop {
            let (id, at_end) = outer;
            let edge = world.edge(id);
            let (direction, from, far) = if at_end {
                (WalkDirection::Up, edge.t1(), edge.t0())
            } else {
                (WalkDirection::Down, edge.t0(), edge.t1())
            };
            let turned = direction != onwards;
            let shift = if turned { station + from } else { station - from };
            let sides = if chain.side_along(id, 0) == chain.side_along(last.edge, 0) {
                [0, 1]
            } else {
                [1, 0]
            };
            let length = edge.length();
            let middle = match left.map(|left| left / length) {
                Some(share)
                    if compare_exact(
                        share,
                        1.0,
                        "what is left of half a chain against its next Edge; a tie puts the middle on their joint",
                    ) != Ordering::Greater =>
                {
                    let share = if at_end { 1.0 - share } else { share };
                    Some(edge.curve().at_length_share(edge.t0(), edge.t1(), share)?)
                }
                _ => None,
            };
            let range_of = |n: usize, piece: &TracedPiece| {
                let [first, end] = direction.ordered([piece.range.0, piece.range.1]);
                Range::spanning(first, if n == i { from } else { end })
            };
            let on_edge = || {
                let all = traced.iter().enumerate();
                all.filter(|(_, p)| p.edge == id && p.chain == last.chain)
            };
            // Of two places on this Edge the one farther from the end.
            let inner = |a: f64, b: f64| {
                let both = Range::spanning(a, b);
                direction.ordered([both.lo(), both.hi()])[0]
            };
            let next = chain.joined_to((id, !at_end)).filter(|next| next.0 != last.edge);
            // Per side where its contact begins to bound the band on this Edge.
            let starts = sides.map(|side| {
                let held = held.filter(|_| next.is_none());
                on_edge()
                    .filter_map(|(n, _)| held?.get(&(n, side)))
                    .map(|part| inner(part.lo(), part.hi()))
                    .fold(far, inner)
            });
            let start = inner(starts[0], starts[1]);
            let within = |part: Range| {
                let mut on_part: Vec<Self> = on_edge()
                    .filter_map(|(n, piece)| {
                        let range = range_of(n, piece).meet_exact(part)?;
                        Some(Stretch {
                            edge,
                            piece,
                            range,
                            held: starts.map(|start| range.meet_exact(Range::spanning(start, from))),
                            direction,
                            sides,
                            turned,
                            shift,
                        })
                    })
                    .filter(|s| !same_parameter(s.range.lo(), s.range.hi()))
                    .collect();
                on_part.sort_by(|a, b| {
                    let order = compare_exact(a.range.lo(), b.range.lo(), "the starts of the pieces of one Edge");
                    match direction {
                        WalkDirection::Up => order.reverse(),
                        WalkDirection::Down => order,
                    }
                });
                on_part
            };
            if let Some(middle) = middle {
                pieces.extend(within(Range::spanning(middle, from)));
                near = Some(pieces.len());
                pieces.extend(within(Range::spanning(start, middle)));
                left = None;
            } else {
                pieces.extend(within(Range::spanning(start, from)));
                left = left.map(|left| left - length);
            }
            let Some(next) = next else {
                let near = near.unwrap_or(pieces.len());
                return Ok((pieces, near));
            };
            station = if turned { shift - far } else { shift + far };
            outer = next;
        }
    }

    /// The station of the parameter `t` of its Edge.
    fn station(&self, t: f64) -> f64 {
        if self.turned { self.shift - t } else { self.shift + t }
    }

    /// The parameter of its Edge at `station`.
    fn parameter(&self, station: f64) -> f64 {
        if self.turned {
            self.shift - station
        } else {
            station - self.shift
        }
    }

    /// The part of its range between the stations `from` and `to`.
    fn part(&self, (from, to): (f64, f64)) -> Range {
        let [from, to] = [from, to].map(|station| {
            clamp_exact(
                self.parameter(station),
                self.range.lo(),
                self.range.hi(),
                "a place taken to the range that is asked, its ends included",
            )
        });
        Range::spanning(from, to)
    }

    /// Its ends in the parameter of its Edge, the inner one first.
    fn ends(&self) -> [f64; 2] {
        self.direction.ordered([self.range.lo(), self.range.hi()])
    }

    /// The stations it covers.
    fn stations(&self) -> Range {
        Range::spanning(self.station(self.range.lo()), self.station(self.range.hi()))
    }

    /// The station at which the ball leaves its Edge.
    fn end_of_edge(&self) -> f64 {
        self.station(self.direction.ordered([self.edge.t0(), self.edge.t1()])[1])
    }
}

impl BandSection {
    /// The middle of the section, on its curve.
    fn middle(&self) -> Vec3 {
        self.curve.curve.eval(self.curve.range.middle())
    }

    /// The sides of its contacts in their order along its curve.
    fn sides(&self) -> [usize; 2] {
        match compare_exact(
            self.places[0],
            self.places[1],
            "the ends of one section in the parameter of its curve",
        ) {
            Ordering::Greater => [1, 0],
            Ordering::Less | Ordering::Equal => [0, 1],
        }
    }

    /// The length along the section of a way in the parameter of its curve.
    fn length_of(&self, way: f64) -> f64 {
        self.length * way / (self.curve.range.hi() - self.curve.range.lo())
    }

    /// The length along the section from its contact of `side` to the nearest place where the Surface of `face` crosses
    /// it over `region`, or where it begins to lie in that Surface, of those that `count` by their place on the Surface
    /// and in space. None without such a place.
    ///
    /// # Errors
    /// Those of the intersection.
    ///
    /// # Cost
    /// The cut of the curve of the section with the Surface, and `count` per place.
    fn length_up_to(
        &self,
        (face, region): (FaceRef<'_>, Box2),
        side: usize,
        count: impl Fn(Vec2, Vec3) -> bool,
    ) -> Result<Option<f64>, IntersectionError> {
        let range = self.curve.range;
        let curve = &self.curve.curve;
        let cut = curve.intersect_surface(face.surface(), range.lo(), range.hi(), region, self.tolerance)?;
        let crossed = cut
            .points
            .iter()
            .filter(|p| p.contact == Contact::Transversal && count(p.uv, p.position))
            .map(|p| p.t);
        let ends = cut.sections.iter().flat_map(|s| {
            let ends = [s.t0, s.t1].into_iter();
            ends.filter(|&t| count(s.pcurve.eval(t), curve.eval(t)))
        });
        let nearest = smallest_exact(
            crossed.chain(ends).map(|t| (t - self.places[side]).abs()),
            f64::INFINITY,
            "ways along one curve, the shortest of which bounds what is left of it; a tie changes nothing",
        );
        Ok(nearest.is_finite().then(|| self.length_of(nearest)))
    }
}

impl Exit {
    /// Whether the way along the boundary of `strip`, its Faces taken together, from the Vertex `v` at the end of the
    /// blended `lane` to an Edge of the exit passes no Edge between them and `others`, the Faces of the strip on the
    /// side of the other contact, that of the exit included: at such an Edge the blended line goes on after an
    /// interruption, and what ends a contact beyond it ends another stretch of that line. False as well where the way
    /// never comes to the exit: the contact left across the rim of an opening inside its support, or across a rim that
    /// does not hang together with the Vertex.
    ///
    /// # Preconditions
    /// `lane` is the Lane of the blended Edge on the side of the contact, and ends or starts at `v`.
    ///
    /// # Cost
    /// O(Lanes of the Faces of the strip).
    fn is_reached_from(&self, (lane, v): (LaneRef<'_>, VertexId), strip: &[FaceId], others: &[FaceId]) -> bool {
        let forwards = lane.end_vertex().is_some_and(|x| x.id() == v);
        let next = |l: LaneRef<'_>| if forwards { l.next().id() } else { l.previous().id() };
        let world = lane.world();
        let lanes = |f: FaceId| world.face(f).lanes().count();
        let steps = lanes(lane.face().id()) + strip.iter().map(|&f| lanes(f)).sum::<usize>();
        let mut at = next(lane);
        for _ in 0..steps {
            let passed = world.lane(at);
            let beyond = passed.partner().map(|partner| partner.face().id());
            if beyond.is_some_and(|face| others.contains(&face)) {
                return false;
            }
            if self.over.contains(&passed.edge().id()) {
                return true;
            }
            let (Some(partner), Some(beyond)) = (passed.partner(), beyond) else {
                return false;
            };
            at = next(if strip.contains(&beyond) { partner } else { passed });
        }
        false
    }
}

impl<'a> ChainEnd<'a> {
    /// The end `k` (0 at the start of its Edge, 1 at the end) of the chain of the piece `i`, at the Vertex `v`, before
    /// the ball rolls. `held` is what the finished sheet holds of the contacts; without it the band is asked only on
    /// its chain ([`Stretch::of_chain`]).
    ///
    /// # Preconditions
    /// The piece `i` holds the end of its Edge at `v`, or did so before a flat end that leans back cut it.
    ///
    /// # Errors
    /// [`Untold`] where a contact of the piece `i` ends before `v` ([`TracedPiece::has_contact_at`]); those of
    /// [`Stretch::of_chain`].
    ///
    /// # Cost
    /// That of [`Stretch::of_chain`], and O(Edges of the supports of the last Edge).
    fn of(
        world: &'a World,
        traced: &'a [TracedPiece],
        (chain, held): (&Chain, Option<&HeldContacts>),
        (i, k): (usize, usize),
        v: VertexId,
    ) -> Result<Self, Untold> {
        let piece = &traced[i];
        let edge = world.edge(piece.edge);
        let (direction, at) = [(WalkDirection::Down, edge.t0()), (WalkDirection::Up, edge.t1())][k];
        if !(0..2).all(|side| piece.has_contact_at(side, at)) {
            return Err(Untold);
        }
        let (pieces, near) = Stretch::of_chain(world, traced, (chain, held), (i, k))?;
        let mut end = ChainEnd {
            edge,
            v,
            convex: piece.convex,
            radius: chain.radius,
            width: piece.width,
            direction,
            at,
            lanes: support_lanes(edge, piece.convex),
            stands: piece.supports,
            strips: [Vec::new(), Vec::new()],
            far: 0.0,
            exits: [None, None],
            pieces,
            near,
            rolled: Vec::new(),
            faces: OnceCell::new(),
        };
        for side in 0..2 {
            for face in strip_of(traced, piece.edge, side) {
                end.goes_onto(side, face);
            }
        }
        Ok(end)
    }

    /// Enter `face` in the strip of `side`.
    ///
    /// # Cost
    /// O(Edges of the Face), the first time.
    fn goes_onto(&mut self, side: usize, face: FaceId) {
        if self.strips[side].contains(&face) {
            return;
        }
        self.strips[side].push(face);
        let world = self.edge.world();
        self.far = larger_exact(
            self.far,
            far_corner(world.face(face), world.vertex(self.v).point()),
            "distances to corners of boxes, the largest of which bounds a way; a tie changes nothing",
        );
    }

    /// `faces` with those they go on into at the Vertex, from one to the next over the Edges there that `passes`.
    ///
    /// # Cost
    /// `passes` once per Edge at the Vertex.
    fn fan(
        &self,
        faces: impl IntoIterator<Item = FaceId>,
        passes: impl Fn(EdgeRef<'_>, f64) -> bool,
    ) -> BTreeSet<FaceId> {
        let edges = self.edge.world().vertex(self.v).edges();
        let passed: Vec<EdgeRef<'_>> = edges
            .filter(|x| x.id() != self.edge.id() && passes(*x, x.leaving(self.v).0))
            .collect();
        let mut fan: BTreeSet<FaceId> = faces.into_iter().collect();
        loop {
            let known = fan.len();
            for x in &passed {
                if x.faces().any(|f| fan.contains(&f.id())) {
                    fan.extend(x.faces().map(|f| f.id()));
                }
            }
            if fan.len() == known {
                return fan;
            }
        }
    }

    /// Whether the chain goes on at its Vertex: an Edge leaves it along the chain between two Faces of the strips, or
    /// of those they go on into there, with no kink and over no crease that opens by more than [`WIDE_KINK`].
    ///
    /// # Cost
    /// The directions and openings of the Edges at the Vertex.
    fn goes_on(&self) -> bool {
        let Some(into) = self.edge.direction_at(self.v).1 else {
            return false;
        };
        let slight = |x: EdgeRef<'_>, t: f64| x.joins_smoothly_at(t, self.radius) || opens_within(x, t, WIDE_KINK);
        let near = self.fan(self.strips.iter().flatten().copied(), slight);
        let vertex = self.edge.world().vertex(self.v);
        vertex
            .edges()
            .filter(|x| x.id() != self.edge.id() && x.lanes().count() == 2)
            .filter(|x| !slight(*x, x.leaving(self.v).0) && x.faces().all(|f| near.contains(&f.id())))
            .filter_map(|x| x.direction_at(self.v).1)
            .any(|out| compare_with_tolerance(out.angle(-into), WIDE_KINK, ANGULAR_RESOLUTION) != Comparison::Greater)
    }

    /// Whether `to` lies farther on the way of the ball than `from`.
    fn is_ahead(&self, from: f64, to: f64) -> bool {
        compare_exact(
            self.direction.way(from, to),
            0.0,
            "the way between two places of one band, at the end of which nothing is left to go",
        ) == Ordering::Greater
    }

    /// The place on the way of the ball as far as the band has been followed.
    fn rolled_to(&self) -> f64 {
        self.rolled.last().map_or(self.at, |part| {
            self.direction.ordered([part.range.lo(), part.range.hi()])[1]
        })
    }

    /// The next of the [`PLACES_PER_WIDTH`] on the way of the ball after `place`: on an Edge of the chain by its length
    /// there, and at most at its end.
    ///
    /// # Cost
    /// O(pieces), and a derivative of the curve of the Edge.
    fn next_place(&self, place: f64) -> f64 {
        let step = self.width / PLACES_PER_WIDTH;
        let mut from_inside = self.pieces.iter().rev();
        let Some(stretch) = from_inside.find(|stretch| self.is_ahead(place, stretch.end_of_edge())) else {
            return self.direction.on(place, step);
        };
        let end = stretch.end_of_edge();
        let speed = stretch.edge.curve().derivative(stretch.parameter(place)).length();
        parameter_step(step, speed)
            .map(|step| self.direction.on(place, step))
            .filter(|&next| self.is_ahead(next, end))
            .unwrap_or(end)
    }

    /// The part of the way of the ball beyond the end that holds `u`.
    fn rolled_at(&self, u: f64) -> Option<&Rolled> {
        self.rolled.iter().find(|part| part.range.holds(u) == Placement::Within)
    }

    /// The piece of the band that holds the station `u` on the chain.
    fn stretch_at(&self, u: f64) -> Option<&Stretch<'a>> {
        self.pieces
            .iter()
            .find(|stretch| stretch.stations().holds(u) == Placement::Within)
    }

    /// The contact point of `side` at the station `u`.
    ///
    /// # Preconditions
    /// `u` lies on the chain or beyond its end, and the band has been followed as far.
    ///
    /// # Cost
    /// O(parts) and an evaluation.
    fn contact_at(&self, side: usize, u: f64) -> Vec3 {
        if let Some(part) = self.rolled_at(u) {
            return part.step.contact_point(side, u);
        }
        let stretch = self
            .stretch_at(u)
            .expect("a place on the band lies on one of its parts");
        stretch.piece.contact_point(stretch.sides[side], stretch.parameter(u))
    }

    /// The section at `u`; none where both contacts are one point there.
    ///
    /// # Preconditions
    /// The band has been followed as far as `u`.
    ///
    /// # Cost
    /// O(parts) and a few evaluations.
    fn section(&self, u: f64) -> Option<BandSection> {
        let (curve, places, supports, tolerance) = if let Some(stretch) = self.stretch_at(u) {
            let (piece, t) = (stretch.piece, stretch.parameter(u));
            let tol = [0, 1].map(|side| piece.contact_tolerance(side));
            let places = stretch.sides.map(|side| piece.rim_place(side, t));
            let curve = SectionCurve {
                curve: piece.blended.cross_curve(t),
                range: Range::spanning(places[0], places[1]),
                contacts: stretch.sides.map(|side| piece.contact_point(side, t)),
            };
            let supports = stretch.sides.map(|side| piece.supports[side]);
            (curve, places, supports, larger_tolerance(tol[0], tol[1]))
        } else {
            let part = self.rolled_at(u)?;
            let curve = part.step.section(u)?;
            let (left, right) = curve.range.ends();
            (curve, [left, right], part.supports, part.step.tolerance())
        };
        let range = curve.range;
        Some(BandSection {
            station: u,
            places,
            supports,
            tolerance,
            // An arc of a ball and a chord have one speed all along.
            length: curve.curve.derivative(range.middle()).length() * (range.hi() - range.lo()),
            space: curve.curve.bounding_box(range.lo(), range.hi()),
            curve,
        })
    }

    /// Where the contact of `side` stands at the end of the chain. Beside its supports: since the last place on the
    /// near half of the chain where it left them, or since the inner end of that half where it lies beside them all
    /// along.
    ///
    /// # Errors
    /// Those of [`FaceAlgorithmsFaceRef::crossings`].
    ///
    /// # Cost
    /// The crossings of the contact with the boundary of its supports over the near half of the chain at most.
    fn at_end(&self, side: usize) -> Result<AtEnd, IntersectionError> {
        let world = self.edge.world();
        // Seen from the end inwards, with the inner end of the pieces beside whose support it lies.
        let mut beside: Option<Exit> = None;
        let stands = |beside: Option<Exit>, met: Vec<LaneSpan>| {
            beside.map_or(AtEnd::On(self.stands[side], AtStart::AtBoundary(met)), AtEnd::Beside)
        };
        for stretch in &self.pieces[..self.near] {
            let piece = stretch.piece;
            let own = stretch.sides[side];
            let [inner, outer] = stretch.ends();
            if let Some(cliff) = piece.rolls_on[own] {
                beside = Some(Exit {
                    station: stretch.station(inner),
                    over: vec![cliff],
                });
                continue;
            }
            // A pole: the contact stands still on its support.
            let Some(contact) = &piece.contacts[own] else {
                return Ok(stands(beside, Vec::new()));
            };
            let face = world.face(piece.supports[own]);
            let mut hits = face.crossings(
                &contact.curve,
                &contact.on_support,
                stretch.range.lo(),
                stretch.range.hi(),
                contact.tolerance(),
            )?;
            if stretch.direction == WalkDirection::Up {
                hits.reverse();
            }
            let bounds = |hit: &Crossing| stretch.direction.ordered([hit.t0, hit.t1]);
            let end = contact.curve.eval(outer);
            let mut from = outer;
            let mut met = Vec::new();
            hits.retain(|hit| {
                let [far, near] = bounds(hit);
                let at_the_end = contact.curve.eval(near).coincides(end, contact.tolerance());
                if at_the_end {
                    from = far;
                    met.extend(hit.lanes.iter().copied());
                }
                !at_the_end
            });
            if same_parameter(from, inner) {
                return Ok(stands(beside, met));
            }
            let next = hits.first().map_or(inner, |hit| bounds(hit)[1]);
            if face.classify(contact.on_support.eval((from + next) / 2.0)) != Containment::Outside {
                return Ok(stands(beside, met));
            }
            if let Some(hit) = hits.iter().find(|hit| hit.kind == leaving(stretch.direction)) {
                let onto = self.next_support(piece.contact_on(own), piece.supports[1 - own], hit);
                return Ok(match onto {
                    Some((face, _)) if beside.is_none() => AtEnd::On(face, AtStart::AtBoundary(Vec::new())),
                    Some(_) | None => AtEnd::Beside(Exit {
                        station: stretch.station(bounds(hit)[1]),
                        over: edges_crossed(face, hit),
                    }),
                });
            }
            beside = Some(Exit {
                station: stretch.station(inner),
                over: Vec::new(),
            });
        }
        // It left farther inwards.
        let station = |exit: Exit| Exit {
            over: Vec::new(),
            ..exit
        };
        Ok(stands(beside.map(station), Vec::new()))
    }

    /// How far a contact can go on the Faces of the strips: once around the largest circle that reaches from the Vertex
    /// to the farthest corner of the boxes of their Edges.
    fn reach(&self) -> f64 {
        std::f64::consts::PI * (self.far + self.width)
    }

    /// The ball at the end of the chain, ready to roll on beyond it, where the ways of its contacts start as `starts`
    /// tells per side.
    ///
    /// # Errors
    /// [`Untold`] where no cross section stands there on the Surfaces of the Faces on which both contacts stand.
    ///
    /// # Cost
    /// The first cross section of a [`SectionWalk`].
    fn ball(&self, chain: &Chain, starts: [AtStart; 2]) -> Result<Rolling, Untold> {
        let world = self.edge.world();
        let piece = self.pieces.first().expect("the chain has a piece at its end").piece;
        let mut places = piece.blended.start_places(self.at).ok_or(Untold)?;
        for (side, place) in places.iter_mut().enumerate() {
            let at = piece.contact_point(side, self.at);
            if let Some(cliff) = piece.rolls_on[side] {
                // A ball that rolls along an Edge of its support stands on the Surface of that support beside it.
                let cliff = world.edge(cliff);
                let (t, _) = cliff.curve().project(at, cliff.t0(), cliff.t1());
                *place = cliff.lane_in(piece.supports[side]).ok_or(Untold)?.pcurve().eval(t);
            } else if self.stands[side] != piece.supports[side] {
                let face = world.face(self.stands[side]);
                (*place, _) = face.surface().project(at, face.uv_box());
            }
        }
        let on_edge = (self.edge.curve(), Range::new(self.edge.t0(), self.edge.t1()));
        let section = chain.section_along(self.edge.id());
        let supports = self.stands.map(|face| self.support(face));
        let walk = SectionWalk::new(supports, &section, on_edge, self.direction, places).map_err(|_| Untold)?;
        Ok(Rolling {
            walk,
            supports: self.stands,
            station: self.at,
            starts,
            came_from: [Vec::new(), Vec::new()],
            ahead: VecDeque::new(),
        })
    }

    /// `face` as a support of the ball.
    fn support(&self, face: FaceId) -> BlendSupport {
        let face = self.edge.world().face(face);
        BlendSupport::Surface(face.surface().clone(), centre_side(face.facing(), self.convex))
    }

    /// Rolls the `ball` on by one go of its walk, or to the next place where a contact that is still on its supports
    /// leaves them for good, which is entered as the exit of that side. False where the band ends before: it has come
    /// the whole way round the supports ([`Self::reach`]), no cross section stands any more, or the ball does not fit
    /// into a round of a support, so that its contact would go back there to the Face it comes from.
    ///
    /// # Errors
    /// Those of [`FaceAlgorithmsFaceRef::crossings`].
    ///
    /// # Cost
    /// The steps of the walk up to there, with the crossings of the contacts that are still on their supports with the
    /// boundary of these per step.
    fn roll(&mut self, ball: &mut Rolling) -> Result<bool, IntersectionError> {
        let world = self.edge.world();
        if ball.ahead.is_empty() {
            let limit = self.direction.on(self.at, self.reach());
            if !self.is_ahead(ball.station, limit) || same_parameter(ball.station, limit) {
                return Ok(false);
            }
            let Ok(steps) = ball.walk.advance(limit) else {
                return Ok(false);
            };
            ball.ahead = steps.into();
        }
        while let Some(step) = ball.ahead.pop_front() {
            let from = ball.station;
            let [_, to] = self.direction.ordered([step.range().lo(), step.range().hi()]);
            let mut first: Option<(usize, Crossing)> = None;
            let mut starts = ball.starts.clone();
            for (side, beyond) in starts.iter_mut().enumerate() {
                // A contact without a way stands still at a pole of its support.
                let (None, Some(contact)) = (&self.exits[side], step.contact(side)) else {
                    continue;
                };
                let (hit, start) = leaves(
                    world.face(ball.supports[side]),
                    (&contact.curve, &contact.on_support, step.tolerance()),
                    (self.direction, from, to),
                    &ball.starts[side],
                )?;
                *beyond = start;
                let Some(hit) = hit else { continue };
                let nearer = first.as_ref().is_none_or(|(_, known)| {
                    compare_exact(
                        self.direction.way(known.t0, hit.t0),
                        0.0,
                        "places of both contacts on one step, the first of which is gone to",
                    ) == Ordering::Less
                });
                if nearer {
                    first = Some((side, hit));
                }
            }
            let station = first
                .as_ref()
                .map_or(to, |(_, hit)| self.direction.ordered([hit.t0, hit.t1])[1]);
            if !same_parameter(from, station) {
                self.rolled.push(Rolled {
                    range: Range::spanning(from, station),
                    step: step.clone(),
                    supports: ball.supports,
                });
                ball.station = station;
                ball.came_from = [Vec::new(), Vec::new()];
            }
            let Some((side, hit)) = first else {
                ball.starts = starts;
                continue;
            };
            ball.starts = [const { AtStart::AtBoundary(Vec::new()) }; 2];
            let support = ball.supports[side];
            let contact = step.contact(side).expect("a contact that crosses a boundary has a way");
            let contact = ContactOn {
                support,
                curve: &contact.curve,
                range: (step.range().lo(), step.range().hi()),
                width: self.width,
            };
            match self.next_support(contact, ball.supports[1 - side], &hit) {
                Some((face, _)) if ball.came_from[side].contains(&face) => return Ok(false),
                Some((face, place)) => {
                    if ball
                        .walk
                        .onto((&step, station), side, (self.support(face), place))
                        .is_err()
                    {
                        return Ok(false);
                    }
                    ball.came_from[side].push(support);
                    ball.supports[side] = face;
                    ball.ahead.clear();
                    self.goes_onto(side, face);
                }
                None => {
                    self.exits[side] = Some(Exit {
                        station,
                        over: edges_crossed(world.face(support), &hit),
                    });
                    if !same_parameter(station, to) {
                        ball.ahead.push_front(step);
                    }
                    return Ok(true);
                }
            }
        }
        Ok(true)
    }

    /// The Face onto which the `contact` of `side` goes on across `hit`, where it leaves its support, with the place
    /// there: across Edges that are smooth for the ball ([`FaceAlgorithmsEdgeRef::joins_smoothly_at`]). None where that
    /// is the support `other` of the other side.
    ///
    /// # Cost
    /// That of [`ContactOn::goes_on_to`].
    fn next_support(&self, contact: ContactOn<'_>, other: FaceId, hit: &Crossing) -> Option<(FaceId, Vec2)> {
        let smooth = |edge: EdgeRef<'_>, t: f64| edge.joins_smoothly_at(t, self.radius);
        contact
            .goes_on_to(self.edge.world(), hit, hit.lanes.first()?.lane_t0, smooth)
            .filter(|&(face, _)| face != other)
    }

    /// Where the contact of `side` crosses the Surface of `wall` over `region`, on the chain or beyond its start as far
    /// as the sheet holds that contact: the nearest such place to the end, before the contact leaves its supports for
    /// good. Where the ball rolls along an Edge of a support in between, that Edge is the contact. A contact that only
    /// touches that Surface, or runs along it, does not cross it: such a Face begins at the Vertex without a width,
    /// along the support.
    ///
    /// # Errors
    /// Those of the intersection.
    ///
    /// # Cost
    /// A cut of the contact curve with a Surface per piece of the band.
    fn crosses_before_end(
        &self,
        side: usize,
        (wall, region): (FaceRef<'_>, Box2),
    ) -> Result<Option<f64>, IntersectionError> {
        let left = self.exits[side].as_ref().map(|exit| exit.station);
        for stretch in &self.pieces {
            let (Some(contact), Some(held)) = (&stretch.piece.contacts[stretch.sides[side]], stretch.held[side]) else {
                continue;
            };
            let [inner, end] = stretch
                .direction
                .ordered([held.lo(), held.hi()])
                .map(|t| stretch.station(t));
            let outer = left.filter(|&left| self.is_ahead(left, end)).unwrap_or(end);
            if !self.is_ahead(inner, outer) || same_parameter(inner, outer) {
                continue;
            }
            let way = stretch.part((inner, outer));
            let cut =
                contact
                    .curve
                    .intersect_surface(wall.surface(), way.lo(), way.hi(), region, contact.tolerance())?;
            let crosses = |p: &&CurveSurfacePoint| {
                let along = contact.curve.derivative(p.t).normalized();
                let across = wall.surface().normal(p.uv.x, p.uv.y);
                p.contact == Contact::Transversal
                    && along.is_some_and(|along| match classify(along.dot(across), MIN_CUT_SINE) {
                        Comparison::Less | Comparison::Greater => true,
                        Comparison::Within => false,
                    })
            };
            let mut places = cut.points.iter().filter(crosses).map(|p| p.t);
            let nearest = match stretch.direction {
                WalkDirection::Up => places.next_back(),
                WalkDirection::Down => places.next(),
            };
            if let Some(t) = nearest {
                return Ok(Some(stretch.station(t)));
            }
        }
        Ok(None)
    }

    /// What may end the band: each Face at the Vertex that has a rim there on the strips of both sides, or on what
    /// continues them there over smooth Edges, those of the `way` around the end if there is one, and the Faces of the
    /// Body together.
    ///
    /// # Cost
    /// O(Faces · Edges at the Vertex), and per such Face that of [`Self::wall_of`].
    fn barriers(&self, way: Option<Way>) -> Vec<Barrier> {
        let vertex = self.edge.world().vertex(self.v);
        let smooth = |x: EdgeRef<'_>, t: f64| x.joins_smoothly_at(t, self.radius);
        let fans = [0, 1].map(|side| self.fan(self.strips[side].iter().copied(), smooth));
        let is_wall = |id: &FaceId| {
            let has_rim_on = |fan: &BTreeSet<FaceId>| {
                let mut edges = vertex.edges();
                edges.any(|x| x.faces().any(|f| f.id() == *id) && x.faces().any(|f| fan.contains(&f.id())))
            };
            !fans.iter().any(|fan| fan.contains(id)) && fans.iter().all(has_rim_on)
        };
        let faces: BTreeSet<FaceId> = vertex.faces().map(|f| f.id()).collect();
        let walls = faces.into_iter().filter(is_wall);
        let walls = walls.map(|face| Barrier::Wall(self.wall_of(face, &fans)));
        walls.chain(way.map(Barrier::Way)).chain([Barrier::Faces]).collect()
    }

    /// The Face `id` at the Vertex as a wall, without the Faces of the `fans` of both supports there.
    ///
    /// # Cost
    /// O(Edges of the Faces it goes on into over smooth Edges), and one normal of the Face.
    fn wall_of(&self, id: FaceId, fans: &[BTreeSet<FaceId>; 2]) -> Wall {
        let world = self.edge.world();
        let face = world.face(id);
        let rim = world.vertex(self.v).edges().find_map(|x| {
            let lane = x.lanes().find(|lane| lane.face().id() == id)?;
            Some((lane, x.leaving(self.v).0))
        });
        let stands = rim
            .zip(self.edge.direction_at(self.v).1)
            .map(|((lane, t), into)| stance(lane, t, (-into, self.convex)));
        let at = world.vertex(self.v).point();
        let ends = self
            .pieces
            .iter()
            .flat_map(|s| s.ends().map(|t| s.piece.contact_point(s.sides[0], t)));
        let reach = largest_exact(
            ends.map(|p| p.dist(at)),
            0.0,
            "distances to the ends of the pieces, the largest of which bounds them; a tie changes nothing",
        );
        let mut faces = vec![id];
        let mut known: BTreeSet<FaceId> = fans.iter().flatten().copied().collect();
        known.insert(id);
        let mut next = 0;
        while let Some(&from) = faces.get(next) {
            next += 1;
            for x in world.face(from).edges().filter(|x| x.is_smooth()) {
                faces.extend(x.faces().map(|f| f.id()).filter(|&f| known.insert(f)));
            }
        }
        Wall {
            face: id,
            grows: stands == Some(Stance::Rises),
            region: face.surface().grown_range(face.uv_box(), reach + self.radius),
            faces,
        }
    }

    /// The solid behind `faces` with the `joints` between them, their Surfaces carried on beyond their rims as far as
    /// `ways` can tell: a place on a way lies no farther from its foot on a Surface than from the Vertex or a joint, at
    /// which that Surface stands.
    ///
    /// # Cost
    /// That of [`wall::Wall::new`], and the boxes of the ways.
    fn solid_behind(
        &self,
        (faces, joints): (&[FaceId], &[(EdgeId, VertexId)]),
        ways: &[ContactWays<'_>],
    ) -> wall::Wall {
        let world = self.edge.world();
        let at = world.vertex(self.v).point();
        let turns = joints.iter().map(|&(_, turn)| world.vertex(turn).point().dist(at));
        let reach = largest_exact(
            ways.iter().map(|way| way.farthest_from(at)).chain(turns),
            self.width,
            "distances from one Vertex, the largest of which bounds a way; a tie changes nothing",
        );
        wall::Wall::new(world, faces, joints.iter().copied(), 2.0 * reach)
    }

    /// Whether the solid behind `wall` cuts every section of the band along `ways`, at the start of which the contact of
    /// the side `gone` comes to it and at the end of which the other one may: all along the first stands behind the wall
    /// and the other one before it, and between two points on different sides every curve crosses the boundary of the
    /// solid. Asked of the whole way of both contacts ([`wall::Wall::sides_along`]), not of places on it.
    ///
    /// False as well where that is not decided: a contact runs along the wall, or a Surface of the wall ends as near as
    /// the band.
    ///
    /// # Errors
    /// Those of the intersections.
    ///
    /// # Cost
    /// That of [`wall::Wall::sides_along`] per contact and part of the band.
    fn is_cut(&self, wall: &wall::Wall, ways: &[ContactWays<'_>], gone: usize) -> Result<bool, IntersectionError> {
        let world = self.edge.world();
        if !wall.goes_on(world) {
            return Ok(false);
        }
        // A blend that takes material away ends in the material behind the wall, one that fills in what is open there.
        let [behind, before] = if self.convex {
            [Comparison::Less, Comparison::Greater]
        } else {
            [Comparison::Greater, Comparison::Less]
        };
        for side in 0..2 {
            let mut passed = Vec::new();
            for way in ways {
                match way.contacts[side] {
                    (Some(curve), _) => {
                        let mut parts = wall.sides_along(world, (curve, way.range), way.tolerance)?;
                        if way.direction == WalkDirection::Down {
                            parts.reverse();
                        }
                        passed.extend(parts);
                    }
                    (None, point) => passed.push(wall.holds(&wall.sides(world, point, way.tolerance))),
                }
            }
            passed.dedup();
            // Where it comes to the wall a contact stands on it, for as long as the tolerance does not tell them apart.
            let (is_there, stands) = if side == gone {
                (passed.strip_prefix(&[Comparison::Within]), behind)
            } else {
                (passed.strip_suffix(&[Comparison::Within]), before)
            };
            if is_there.unwrap_or(&passed).iter().any(|&side| side != stands) {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// The ways of both contacts from the station `from` to `to`, part after part, without one where these are the same
    /// place; none where the band has a gap there.
    ///
    /// # Preconditions
    /// The band has been followed as far as `to`, which does not lie before `from`.
    ///
    /// # Cost
    /// O(parts of the band), and an evaluation of each contact per part between.
    fn contact_ways(&self, (from, to): (f64, f64)) -> Option<Vec<ContactWays<'_>>> {
        let is_left = |from: f64, to: f64| self.is_ahead(from, to) && !same_parameter(from, to);
        let on_chain = self.pieces.iter().rev().map(Part::OnChain);
        let mut ways = Vec::new();
        let mut reached = from;
        for part in on_chain.chain(self.rolled.iter().map(Part::Beyond)) {
            let [inner, outer] = part.stations(self.direction);
            if !is_left(reached, to) || !is_left(reached, outer) {
                continue;
            }
            if is_left(reached, inner) {
                return None;
            }
            let end = if self.is_ahead(to, outer) { to } else { outer };
            ways.push(part.ways((reached, end), self.direction));
            reached = end;
        }
        (!is_left(reached, to)).then_some(ways)
    }

    /// How the band goes on from the place `from`, where the first contact comes to a barrier and the whole section
    /// stands, as far as `to`: true where nothing of it is left somewhere on the way, false where the barrier does not
    /// end it, none where that is still open at `to`. `rest` tells how much of a section is left, as a length along it;
    /// where it finds no place at which the barrier crosses a section, the band is open there.
    ///
    /// With `least` the barrier has to take more and more from the band, by more than `least` on its way along it, a
    /// length over a length. Where it takes no more than that over more than one width of the band in all, it does not
    /// end it. Without, it may run along the band as far as it likes.
    ///
    /// # Errors
    /// Those of `rest`.
    ///
    /// # Cost
    /// `rest` at [`PLACES_PER_WIDTH`] places per width of the band, as far as `to`; with `least` over at most
    /// 1 + 1 / `least` widths.
    fn follow(
        &self,
        (from, to): (f64, f64),
        least: Option<f64>,
        rest: impl Fn(&BandSection) -> Result<Option<f64>, IntersectionError>,
    ) -> Result<Option<bool>, IntersectionError> {
        let Some(first) = self.section(from) else {
            return Ok(Some(false));
        };
        let mut last = (first.middle(), first.length);
        let mut along = 0.0;
        let mut place = self.next_place(from);
        while self.is_ahead(place, to) {
            let Some(section) = self.section(place) else {
                return Ok(Some(false));
            };
            let Some(left) = rest(&section)? else {
                return Ok(Some(false));
            };
            if classify(left, section.tolerance) != Comparison::Greater {
                return Ok(Some(true));
            }
            let middle = section.middle();
            let way = middle.dist(last.0);
            match least.map(|least| compare_with_tolerance(last.1 - left, least * way, section.tolerance)) {
                None | Some(Comparison::Greater) => {}
                Some(Comparison::Less | Comparison::Within) => along += way,
            }
            let runs_along = compare_exact(
                along,
                self.width,
                "a choice of what counts as a ridge of its own, far from the tolerance of either length",
            );
            if runs_along == Ordering::Greater {
                return Ok(Some(false));
            }
            last = (middle, left);
            place = self.next_place(place);
        }
        Ok(None)
    }

    /// Per side the station at which its contact comes to one of `faces` across a rim of it; none where it is still on
    /// its supports, or has left them over another Edge.
    ///
    /// # Cost
    /// O(Edges of the exits · Faces).
    fn arrivals(&self, faces: &[FaceId]) -> [Option<f64>; 2] {
        let world = self.edge.world();
        let is_rim = |x: &EdgeId| world.edge(*x).faces().any(|f| faces.contains(&f.id()));
        [0, 1].map(|side| {
            let exit = self.exits[side].as_ref()?;
            exit.over.iter().any(is_rim).then_some(exit.station)
        })
    }

    /// Whether `wall` ends the band alone: both contacts come to it and it crosses the band between ([`Self::follow`]),
    /// or it grows, one contact comes to it and the other to its Surface before the end ([`Self::crosses_before_end`]),
    /// and it cuts every section between ([`Self::is_cut`]). The ball has to roll on to tell where one contact has come
    /// to the wall, which still crosses the band where the ball stands, and the other is still on its supports.
    ///
    /// # Errors
    /// Those of the intersections.
    ///
    /// # Cost
    /// For a wall that grows, to which one contact comes, the cuts of the other on the chain with its Surface and that
    /// of [`Self::is_cut`]; a cut of the last section with every Face of the wall near it while the other is on its
    /// supports; and once both have come to it that of [`Self::follow`] with such cuts per section.
    fn effect_of_wall(&self, wall: &Wall) -> Result<Effect, IntersectionError> {
        let world = self.edge.world();
        let face = world.face(wall.face);
        let grown = (face, wall.region);
        let places = self.arrivals(&wall.faces);
        if places.iter().all(Option::is_none) {
            // Both contacts may still come to it, or the last of them, where the other crosses it before the end.
            return Ok(match [0, 1].map(|side| self.exits[side].is_none()) {
                [true, true] => Effect::Open,
                [false, false] => Effect::Passes,
                [still_on, _] => {
                    let gone = usize::from(still_on);
                    if wall.grows && self.crosses_before_end(gone, grown)?.is_some() {
                        Effect::Open
                    } else {
                        Effect::Passes
                    }
                }
            });
        }
        if let Some(free) = places.iter().position(Option::is_none).filter(|_| wall.grows)
            && let (Some(crossed), Some(rim)) = (self.crosses_before_end(free, grown)?, places[1 - free])
        {
            let (gone, between) = if self.is_ahead(crossed, rim) {
                (free, (crossed, rim))
            } else {
                (1 - free, (rim, crossed))
            };
            if let Some(ways) = self.contact_ways(between)
                && self.is_cut(&self.solid_behind((&[wall.face], &[]), &ways), &ways, gone)?
            {
                return Ok(Effect::Ends(if free == 0 { [crossed, rim] } else { [rim, crossed] }));
            }
        }
        let rest = |section: &BandSection, stays: usize| {
            let mut nearest = section.length_up_to(grown, stays, |_, _| true)?;
            for &(id, space) in self.faces() {
                if id == wall.face || !wall.faces.contains(&id) || !space.intersects(&section.space) {
                    continue;
                }
                let next = world.face(id);
                let holds = |uv: Vec2, _: Vec3| next.classify(uv) != Containment::Outside;
                nearest = shorter(nearest, section.length_up_to((next, next.uv_box()), stays, holds)?);
            }
            Ok(nearest)
        };
        // Where the ball stands behind `from`: a wall that misses a section there ends nothing beyond it.
        let is_crossed = |from: f64, stays: usize| {
            let place = self.rolled_to();
            if !self.is_ahead(from, place) {
                return Ok(true);
            }
            let section = self.section(place);
            section.map_or(Ok(false), |section| Ok(rest(&section, stays)?.is_some()))
        };
        let mut is_open = false;
        for (gone, stays) in [(0, 1), (1, 0)] {
            let Some(from) = places[gone] else { continue };
            if let Some(to) = places[stays].filter(|&to| !self.is_ahead(to, from))
                && self.follow((from, to), None, |section| rest(section, stays))? != Some(false)
            {
                return Ok(Effect::Ends(if gone == 0 { [from, to] } else { [to, from] }));
            }
            is_open |= self.exits[stays].is_none() && is_crossed(from, stays)?;
        }
        Ok(if is_open { Effect::Open } else { Effect::Passes })
    }

    /// Whether the Faces of `way` end the band together: each contact comes to one of them across its rim, they cut every
    /// section between both places ([`Self::is_cut`]), and they cross the band there ([`Self::follow`]). Where both come
    /// to them in one section nothing lies between that they cut, and what ends the band is told by all Faces of the
    /// Body ([`Self::effect_of_faces`]).
    ///
    /// # Errors
    /// Those of the intersections.
    ///
    /// # Cost
    /// Once a contact has come to them, that of [`Self::is_cut`] as far as the other one has come, and that of
    /// [`Self::follow`] with a cut per section and Face of the way.
    fn effect_of_way(&self, way: &Way) -> Result<Effect, IntersectionError> {
        let world = self.edge.world();
        let places = self.arrivals(&way.faces);
        let (gone, from) = match places {
            [None, None] if self.exits.iter().all(Option::is_none) => return Ok(Effect::Open),
            [None, None] => return Ok(Effect::Passes),
            [Some(left), Some(right)] if self.is_ahead(right, left) => (1, right),
            [Some(left), _] => (0, left),
            [None, Some(right)] => (1, right),
        };
        let stays = 1 - gone;
        let to = match (places[stays], &self.exits[stays]) {
            (Some(to), _) => to,
            (None, None) => self.rolled_to(),
            (None, Some(_)) => return Ok(Effect::Passes),
        };
        let Some(ways) = self.contact_ways((from, to)) else {
            return Ok(Effect::Passes);
        };
        let solid = self.solid_behind((&way.faces, &way.joints), &ways);
        if !self.is_cut(&solid, &ways, gone)? {
            return Ok(Effect::Passes);
        }
        let crosses = self.follow((from, to), Some(tan(WIDE_KINK)), |section| {
            let mut nearest = None;
            for (f, &id) in solid.faces().iter().enumerate() {
                let ends = |_: Vec2, at: Vec3| {
                    let sides = solid.sides(world, at, section.tolerance);
                    solid.ends_at(&sides, f) == Some(true)
                };
                let surface = (world.face(id), solid.region(f));
                nearest = shorter(nearest, section.length_up_to(surface, stays, ends)?);
            }
            Ok(nearest)
        })?;
        Ok(match (crosses, places) {
            (Some(false), _) => Effect::Passes,
            (Some(true) | None, [Some(_), Some(_)]) if ways.is_empty() => Effect::Passes,
            (Some(true) | None, [Some(left), Some(right)]) => Effect::Ends([left, right]),
            (Some(true) | None, _) => Effect::Open,
        })
    }

    /// Whether the Faces of the Body end the band together: both contacts leave their supports where the boundary of
    /// these leads from the Vertex ([`Exit::is_reached_from`]), and behind the first of both places the band runs out
    /// ([`Self::follow`]).
    ///
    /// # Errors
    /// Those of the intersections.
    ///
    /// # Cost
    /// The walks along the boundaries of the strips, and that of [`Self::follow`] with the cuts of a section with the
    /// Faces near it.
    fn effect_of_faces(&self) -> Result<Effect, IntersectionError> {
        let mut first: Option<f64> = None;
        for (side, exit) in self.exits.iter().enumerate() {
            let Some(exit) = exit else { continue };
            if !exit.is_reached_from((self.lanes[side], self.v), &self.strips[side], &self.strips[1 - side]) {
                return Ok(Effect::Passes);
            }
            first = first
                .filter(|&known| self.is_ahead(known, exit.station))
                .or(Some(exit.station));
        }
        let Some(first) = first else {
            return Ok(Effect::Open);
        };
        let ends = self.follow((first, self.rolled_to()), Some(tan(WIDE_KINK)), |section| {
            self.left_in_body(section)
        })?;
        Ok(match (ends, &self.exits) {
            (Some(true), [Some(left), Some(right)]) => Effect::Ends([left.station, right.station]),
            (Some(false), _) => Effect::Passes,
            // The band runs out where the second contact leaves its supports, and the ball has not come to that place yet.
            (Some(true) | None, _) => Effect::Open,
        })
    }

    /// The Faces of the Body with their boxes.
    ///
    /// # Cost
    /// The first time a box per Face.
    fn faces(&self) -> &[(FaceId, Box3)] {
        self.faces.get_or_init(|| {
            let body = self.lanes[0].face().body();
            body.faces().map(|f| (f.id(), f.space_box())).collect()
        })
    }

    /// The length along `section` over which the blend still works: in the material for a convex blend, outside of it
    /// for a concave one. None where a contact beyond the place at which it left its supports stands in there itself,
    /// e.g. behind a Face that rises from its support: no Face bounds the band on that side.
    ///
    /// # Preconditions
    /// `section` stands where a contact has left its supports or beyond.
    ///
    /// # Errors
    /// Those of the intersections.
    ///
    /// # Cost
    /// The cuts of the section with the Faces whose boxes meet its own, and a classification of its middle in the Body
    /// where both contacts have left their supports and no Face cuts it.
    fn left_in_body(&self, section: &BandSection) -> Result<Option<f64>, IntersectionError> {
        let world = self.edge.world();
        let range = section.curve.range;
        // Where a Face crosses the section, and whether the blend works before that place on it and not beyond.
        let mut cuts: Vec<(f64, bool)> = Vec::new();
        // Per side whether a Face passes through the contact.
        let mut is_bounded = [false; 2];
        for (id, space) in self.faces() {
            if section.supports.contains(id) || !space.intersects(&section.space) {
                continue;
            }
            let face = world.face(*id);
            let curve = &section.curve.curve;
            let cut =
                curve.intersect_surface(face.surface(), range.lo(), range.hi(), face.uv_box(), section.tolerance)?;
            for p in cut
                .points
                .iter()
                .filter(|p| face.classify(p.uv) != Containment::Outside)
            {
                let is_contact = |c: &Vec3| c.coincides(p.position, section.tolerance);
                if let Some(side) = section.curve.contacts.iter().position(is_contact) {
                    is_bounded[side] = true;
                    continue;
                }
                if p.contact != Contact::Transversal {
                    continue;
                }
                let leaves_material = compare_exact(
                    curve.derivative(p.t).dot(face.normal(p.uv)),
                    0.0,
                    "the side on which a curve leaves a Surface that it crosses, which the intersection has decided",
                ) == Ordering::Greater;
                cuts.push((p.t, leaves_material == self.convex));
            }
        }
        cuts.sort_by(|a, b| compare_exact(a.0, b.0, "places along one curve in their order, not told apart"));
        let has_left = [0, 1].map(|side| {
            let exit = self.exits[side].as_ref();
            exit.is_some_and(|exit| !self.is_ahead(section.station, exit.station))
        });
        // Whether the blend works at both ends of the section, and how much of it lies behind the last cut.
        let (works, mut left) = match (cuts.first(), cuts.last()) {
            (Some(&(_, ends_first)), Some(&(last, ends))) => {
                let behind = if ends { 0.0 } else { range.hi() - last };
                ([ends_first, !ends], behind)
            }
            _ => {
                let body = self.lanes[0].face().body();
                let works = has_left.contains(&false) || works_at(body, section.middle(), self.convex);
                let whole = if works { range.hi() - range.lo() } else { 0.0 };
                ([works; 2], whole)
            }
        };
        // At its exit itself a contact stands on the boundary of its support, in front of the Faces that begin there.
        let is_beyond = |side: usize| {
            let exit = self.exits[side].as_ref();
            exit.is_some_and(|exit| self.is_ahead(exit.station, section.station))
        };
        let is_open = |(side, works): (usize, bool)| works && is_beyond(side) && !is_bounded[side];
        if section.sides().into_iter().zip(works).any(is_open) {
            return Ok(None);
        }
        let mut from = range.lo();
        for (at, ends) in cuts {
            if ends {
                left += at - from;
            }
            from = at;
        }
        Ok(Some(section.length_of(left)))
    }

    /// The Face that stands for `barrier`: of several Faces the one beyond the Edge across which a contact left.
    fn face_of(&self, barrier: &Barrier) -> FaceId {
        let world = self.edge.world();
        match barrier {
            Barrier::Wall(wall) => wall.face,
            Barrier::Way(_) | Barrier::Faces => {
                let exits = self.exits.iter().enumerate();
                let beyond = exits
                    .filter_map(|(side, exit)| Some((side, exit.as_ref()?)))
                    .find_map(|(side, exit)| {
                        let mut faces = exit.over.iter().flat_map(|&x| world.edge(x).faces());
                        faces.find(|f| !self.strips[side].contains(&f.id()))
                    });
                beyond.map_or(self.lanes[0].face().id(), |f| f.id())
            }
        }
    }

    /// What ends the band around the end of the chain, if anything does (see the module). `way` holds the Faces that the
    /// search for a cap has found there, where these are several.
    ///
    /// # Errors
    /// [`Untold`] where a cut with the Body fails or no cross section stands at the end of the chain.
    ///
    /// # Cost
    /// The way of the ball ([`Self::roll`]) until a contact has left its supports, and beyond that place as long as
    /// something may still end the band ([`Self::follow`]).
    fn wall(mut self, chain: &Chain, way: Option<Way>) -> Result<Option<WallBeyond>, Untold> {
        if self.goes_on() {
            return Ok(None);
        }
        let mut starts = [const { AtStart::Inside }; 2];
        for (side, start) in starts.iter_mut().enumerate() {
            match self.at_end(side)? {
                AtEnd::On(face, beyond) => {
                    self.goes_onto(side, face);
                    self.stands[side] = face;
                    *start = beyond;
                }
                AtEnd::Beside(exit) => self.exits[side] = Some(exit),
            }
        }
        let mut barriers = self.barriers(way);
        let mut ball: Option<Rolling> = None;
        loop {
            let mut open = Vec::new();
            for barrier in barriers {
                let effect = match &barrier {
                    Barrier::Wall(wall) => self.effect_of_wall(wall)?,
                    Barrier::Way(way) => self.effect_of_way(way)?,
                    Barrier::Faces => self.effect_of_faces()?,
                };
                match effect {
                    Effect::Ends([left, right]) => {
                        return Ok(Some(WallBeyond {
                            vertex: self.v,
                            face: self.face_of(&barrier),
                            contacts: [self.contact_at(0, left), self.contact_at(1, right)],
                        }));
                    }
                    Effect::Passes => {}
                    Effect::Open => open.push(barrier),
                }
            }
            if open.is_empty() {
                return Ok(None);
            }
            barriers = open;
            let ball = match &mut ball {
                Some(ball) => ball,
                None => ball.insert(self.ball(chain, starts.clone())?),
            };
            if !self.roll(ball)? {
                return Ok(None);
            }
        }
    }
}

impl Builder<'_> {
    /// What closes the band around the Vertex `v`, at the end `k` (0 at the start of its Edge, 1 at the end) of the
    /// chain of the piece `i`, so that a flat end Face in the section through `v` would stand in front of it or behind it
    /// (see the module). `found` is what the search for a cap has found at that end. None where nothing closes the band
    /// there, and where that cannot be told: a cut with the Body fails, a contact ends before `v`, or no cross section
    /// stands at `v`.
    ///
    /// # Preconditions
    /// The piece `i` holds the end of its Edge at `v`, or did so before a flat end that leans back cut it.
    ///
    /// # Cost
    /// The way of the ball beyond `v` until a contact has left its supports, with the crossings of both contacts with
    /// the boundary of their supports per step, and from there on as long as Faces take more and more from the band,
    /// with the cuts of its sections with the Faces near them.
    pub(super) fn wall_beyond(
        &self,
        traced: &[TracedPiece],
        (i, k): (usize, usize),
        v: VertexId,
        found: Option<&CapEnd>,
    ) -> Option<WallBeyond> {
        let chain = &self.chains[traced[i].chain];
        let way = found.and_then(|cap| Way::of(self.world, cap));
        let end = ChainEnd::of(self.world, traced, (chain, self.held.as_ref()), (i, k), v);
        // What cannot be told names no wall.
        end.and_then(|end| end.wall(chain, way)).unwrap_or_default()
    }
}

#[cfg(test)]
#[path = "wall_ahead_tests.rs"]
mod tests;
