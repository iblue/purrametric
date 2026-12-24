//! Whether Faces of the Body end a band around the Vertex at which its chain ends, so that a flat end Face would stand in
//! front of them.
//!
//! A flat end Face lies in the section through that Vertex. It closes a band that is open there: no Face of the Body
//! reaches from the one contact to the other. Faces that do reach end the band by themselves, and a flat end Face in
//! front of them is wrong, however well it is sewn. [`Builder::check_flat_end`] refuses it.
//!
//! The question is asked of the ball and the Body alone, not of the sheet: from the end of the last Edge on the ball
//! goes on ([`SectionWalk`]) on the Surfaces of both supports, over smooth Edges onto the next Face as anywhere along
//! the chain. So a wall is seen as well where the search for a cap finds no way to build it: for want of a rim that goes
//! on far enough, of a contact inside a Face, or of a cut.
//!
//! - **The chain goes on.** Where the next Edge between the supports leaves the Vertex along the chain, up to a kink of
//!   [`GOES_ON`], the band ends there by the choice of its Edges, and no Face ends it ([`ChainEnd::goes_on`]).
//! - **One wall.** A Face at the Vertex that has a rim on both supports closes the band where both contacts come to its
//!   Surface and it cuts every section between both places ([`ChainEnd::wall_with_both_rims`]). Beyond the Vertex a
//!   contact comes to the Face itself, across that rim. Before the Vertex the Face counts beyond its rim as well, as far
//!   as the middle of the last Edge: the blend works between its contacts up to the section through the Vertex, and
//!   before that section only as far as the walls and what continues them allow.
//! - **Several walls.** Where each contact has left its supports for good, the Faces there close the band if the boundary
//!   of the supports leads from the Vertex to both places without coming to an Edge between them, and if the Body cuts
//!   every section between both places. Where they leave in one section, the Faces beyond close it if both contacts go
//!   through them ([`ChainEnd::walls_between_exits`]).
//! - **The band ends by itself.** Where a contact never leaves its supports, or no section stands beyond some place before
//!   both have left them, the ball comes to no wall that both contacts reach.
//!
//! Not asked here: the flat Face of a corner ([`FlatEnd`]), which stands where the ball rests between the Faces of the
//! corner and is decided by them; the section that two blends share ([`FreeClosure`]), at which no Face is made; and an
//! end closed by a wall in whose Surface the section lies ([`CapSection`]) or that grows over the end (`grows` of a
//! [`SectionEnd`]), for which the search has found the wall itself.

use std::collections::VecDeque;

use super::*;
use pm_geometric_algorithms::{CurveSurfacePoint, SectionCurve, SectionStep, SectionWalk, WalkDirection};

/// Into how many equal parts the way between the two places where the contacts end is divided, to ask at every division
/// whether the band is cut there. A choice, not a tolerance: every division costs the cuts of one section with the
/// Faces near it, and an opening between those Faces that is shorter than a part can be missed.
const PARTS_BETWEEN: usize = 32;

/// The largest kink at which a chain goes on at its end, in radians: two degrees, between the chain and the next Edge as
/// well as across an Edge between a support and the Face that goes on from it. A Face that turns by more is a wall
/// across the chain, whose Surface comes to the other contact within thirty widths. A choice between both that nothing in
/// the shape makes.
const GOES_ON: f64 = std::f64::consts::PI / 90.0;

/// The question stays open: a cut with the Body failed, or no cross section stands at the end of the chain.
struct Untold;

impl From<IntersectionError> for Untold {
    fn from(_: IntersectionError) -> Self {
        Untold
    }
}

/// Where a contact has left its supports for good.
#[derive(Clone, Debug, PartialEq)]
struct Exit {
    station: f64,
    /// The Edges across which it left: one, or those that meet in the Vertex it passed. Empty where it left them where
    /// one piece of the band meets the next, or farther inwards than the middle of the last Edge.
    over: Vec<EdgeId>,
}

/// The part of a step of the ball over which its supports hold.
struct Rolled {
    step: SectionStep,
    range: Range,
    supports: [FaceId; 2],
}

/// A section of the band between its contacts.
struct BandSection {
    curve: SectionCurve,
    supports: [FaceId; 2],
    tolerance: f64,
    /// The box around it in space.
    space: Box3,
}

/// The ball on its way beyond the end of a chain.
struct Rolling {
    walk: SectionWalk,
    supports: [FaceId; 2],
    /// Where it stands, in the parameter of the walk.
    station: f64,
    /// Per side whether its contact may stand on the boundary of its support there.
    at_boundary: [bool; 2],
    /// Per side the Faces its contact has come from over the place where it stands.
    came_from: [Vec<FaceId>; 2],
    /// The steps found ahead of it, the first of which holds the station.
    ahead: VecDeque<SectionStep>,
}

/// The end of a chain: what stands around its Vertex, and what the band does there.
///
/// Invariant: `strips` hold the supports of every piece in `pieces` and of every part in `rolled`, which follow each other
/// without a gap from the station `at` inwards and outwards; `far` is the greatest distance of the Vertex from a corner of
/// the box of an Edge of the strips. Established by [`ChainEnd::of`], and kept by [`ChainEnd::next_exit`].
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
    /// Per side the Faces the strip lies on, along the last Edge and beyond its end.
    strips: [Vec<FaceId>; 2],
    far: f64,
    /// Per side where its contact has left them.
    exits: [Option<Exit>; 2],
    /// The pieces of the band on the near half of the last Edge with their ranges there, from the end inwards.
    pieces: Vec<(&'a TracedPiece, Range)>,
    /// The way of the ball beyond the end, from there outwards.
    rolled: Vec<Rolled>,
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

/// The first place on the way of a contact in `direction` from `from` to `to` where it leaves `face`, with whether it
/// stands on the boundary of that Face at `to`. A crossing at `to` is left to the way beyond, which sees the other side
/// of it: with `at_boundary` the way may begin on such a crossing.
///
/// # Errors
/// Those of [`FaceAlgorithmsFaceRef::crossings`].
///
/// # Cost
/// The crossings of the contact with the boundary of its Face; at the start of the way a classification where
/// `at_boundary` and no crossing is found there.
fn leaves(
    face: FaceRef<'_>,
    (curve, on_support, tol): (&Curve, &PCurve, f64),
    (direction, from, to): (WalkDirection, f64, f64),
    at_boundary: bool,
) -> Result<(Option<Crossing>, bool), IntersectionError> {
    let way = Range::spanning(from, to);
    let mut hits = face.crossings(curve, on_support, way.lo(), way.hi(), tol)?;
    if direction == WalkDirection::Down {
        hits.reverse();
    }
    let bounds = |hit: &Crossing| direction.ordered([hit.t0, hit.t1]);
    let one_place = |a: f64, b: f64| curve.eval(a).coincides(curve.eval(b), tol);
    let starts = hits.first().is_some_and(|hit| one_place(from, bounds(hit)[0]));
    if at_boundary && !starts {
        let first = hits.first().map_or(to, |hit| bounds(hit)[0]);
        if face.classify(on_support.eval((from + first) / 2.0)) == Containment::Outside {
            let lanes = match face.classify(on_support.eval(from)) {
                Containment::Boundary(lane, t) => vec![LaneSpan {
                    lane,
                    t0: from,
                    t1: from,
                    lane_t0: t,
                    lane_t1: t,
                }],
                Containment::Inside | Containment::Outside => Vec::new(),
            };
            let crossing = Crossing {
                t0: from,
                t1: from,
                lanes,
                kind: leaving(direction),
            };
            return Ok((Some(crossing), false));
        }
    }
    let ends = hits.last().is_some_and(|hit| one_place(bounds(hit)[1], to));
    let decided = hits.len() - usize::from(ends);
    let first = hits
        .into_iter()
        .take(decided)
        .find(|hit| hit.kind == leaving(direction));
    Ok((first, ends))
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

impl BandSection {
    /// Whether the Surface of `face`, over `region`, cuts the section between its contacts, or holds the middle of it with
    /// what lies around. A Surface that only touches the section, or that holds a contact and nothing else of it, does
    /// not. `within`: only where the Face itself holds the place.
    ///
    /// # Errors
    /// Those of the intersection.
    ///
    /// # Cost
    /// The cut of the curve of the section with the Surface, and `within` a classification per place.
    fn is_cut_by(&self, face: FaceRef<'_>, region: Box2, within: bool) -> Result<bool, IntersectionError> {
        let range = self.curve.range;
        let cut = self
            .curve
            .curve
            .intersect_surface(face.surface(), range.lo(), range.hi(), region, self.tolerance)?;
        let holds = |uv: Vec2| !within || face.classify(uv) != Containment::Outside;
        let at_contact = |p: Vec3| {
            let contacts = &self.curve.contacts;
            contacts.iter().any(|contact| contact.coincides(p, self.tolerance))
        };
        let crossed = cut
            .points
            .iter()
            .any(|p| p.contact == Contact::Transversal && !at_contact(p.position) && holds(p.uv));
        let middle = range.middle();
        let lies_in = cut
            .sections
            .iter()
            .any(|s| Range::new(s.t0, s.t1).holds(middle) == Placement::Within && holds(s.pcurve.eval(middle)));
        Ok(crossed || lies_in)
    }
}

impl Exit {
    /// Whether the way along the boundary of `strip`, its Faces taken together, from the Vertex `v` at the end of the
    /// blended `lane` to an Edge of the exit passes no Edge between them and `others`, the Faces of the strip on the side
    /// of the other contact, that of the exit included: at such an Edge the blended line goes on after an interruption,
    /// and what ends a contact beyond it ends another stretch of that line. False as well where the way never comes to
    /// the exit: the contact left across the rim of an opening inside its support, or across a rim that does not hang
    /// together with the Vertex.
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
    /// the ball rolls.
    ///
    /// # Preconditions
    /// The piece `i` holds the end of its Edge at `v`.
    ///
    /// # Cost
    /// O(pieces of the Edge and Edges of their supports).
    fn of(world: &'a World, traced: &'a [TracedPiece], chain: &Chain, (i, k): (usize, usize), v: VertexId) -> Self {
        let piece = &traced[i];
        let edge = world.edge(piece.edge);
        let (direction, at) = [(WalkDirection::Down, edge.t0()), (WalkDirection::Up, edge.t1())][k];
        let half = Range::spanning((edge.t0() + edge.t1()) / 2.0, at);
        let mut pieces: Vec<(&TracedPiece, Range)> = traced
            .iter()
            .filter(|p| p.edge == piece.edge && p.chain == piece.chain)
            .filter_map(|p| Some((p, Range::new(p.range.0, p.range.1).meet_exact(half)?)))
            .filter(|(_, range)| !same_parameter(range.lo(), range.hi()))
            .collect();
        pieces.sort_by(|(_, a), (_, b)| {
            let order = compare_exact(a.lo(), b.lo(), "the starts of the pieces of one Edge");
            match direction {
                WalkDirection::Up => order.reverse(),
                WalkDirection::Down => order,
            }
        });
        let mut end = ChainEnd {
            edge,
            v,
            convex: piece.convex,
            radius: chain.radius,
            width: piece.width,
            direction,
            at,
            lanes: support_lanes(edge, piece.convex),
            strips: [Vec::new(), Vec::new()],
            far: 0.0,
            exits: [None, None],
            pieces,
            rolled: Vec::new(),
        };
        for side in 0..2 {
            for face in strip_of(traced, piece.edge, side) {
                end.goes_onto(side, face);
            }
        }
        end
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

    /// Whether the chain goes on at its Vertex: an Edge leaves it along the chain between two Faces of the strips, or of
    /// those they go on into there, that open by more than a slight crease ([`GOES_ON`]).
    ///
    /// # Cost
    /// The directions of the Edges at the Vertex.
    fn goes_on(&self) -> bool {
        let vertex = self.edge.world().vertex(self.v);
        let Some(into) = self.edge.direction_at(self.v).1 else {
            return false;
        };
        let slight = |x: EdgeRef<'_>| {
            let at = x.leaving(self.v).0;
            smooth_for_ball(x, at, self.radius) || opens_within(x, at, GOES_ON)
        };
        let mut near: BTreeSet<FaceId> = self.strips.iter().flatten().copied().collect();
        loop {
            let known = near.len();
            for x in vertex.edges().filter(|x| slight(*x)) {
                if x.faces().any(|f| near.contains(&f.id())) {
                    near.extend(x.faces().map(|f| f.id()));
                }
            }
            if near.len() == known {
                break;
            }
        }
        vertex
            .edges()
            .filter(|x| x.id() != self.edge.id() && x.lanes().count() == 2 && !slight(*x))
            .filter(|x| x.faces().all(|f| near.contains(&f.id())))
            .filter_map(|x| x.direction_at(self.v).1)
            .any(|out| {
                compare_exact(
                    out.angle(-into),
                    GOES_ON,
                    "a choice of which Edge counts as the next one, far from any tolerance of a direction",
                ) == Ordering::Less
            })
    }

    /// The part of the way of the ball beyond the end that holds `u`.
    fn rolled_at(&self, u: f64) -> Option<&Rolled> {
        self.rolled.iter().find(|part| part.range.holds(u) == Placement::Within)
    }

    /// The piece of the band that holds `u` on the near half of the last Edge.
    fn piece_at(&self, u: f64) -> Option<&'a TracedPiece> {
        let holds = |(_, range): &&(&TracedPiece, Range)| range.holds(u) == Placement::Within;
        self.pieces.iter().find(holds).map(|(piece, _)| *piece)
    }

    /// The section at `u`; none where both contacts are one point there.
    ///
    /// # Preconditions
    /// The band has been followed as far as `u`.
    ///
    /// # Cost
    /// O(parts) and a few evaluations.
    fn section(&self, u: f64) -> Option<BandSection> {
        let (curve, supports, tolerance) = if let Some(piece) = self.piece_at(u) {
            let tol = [0, 1].map(|side| piece.contact_tolerance(side));
            let curve = SectionCurve {
                curve: piece.blended.cross_curve(u),
                range: Range::spanning(piece.rim_place(0, u), piece.rim_place(1, u)),
                contacts: [0, 1].map(|side| piece.contact_point(side, u)),
            };
            (curve, piece.supports, larger_tolerance(tol[0], tol[1]))
        } else {
            let part = self.rolled_at(u)?;
            (part.step.section(u)?, part.supports, part.step.tolerance())
        };
        let space = curve.curve.bounding_box(curve.range.lo(), curve.range.hi());
        Some(BandSection {
            curve,
            supports,
            tolerance,
            space,
        })
    }

    /// The sections strictly between `a` and `b`, at the divisions of [`PARTS_BETWEEN`] equal parts; none where one of
    /// them does not stand.
    ///
    /// # Cost
    /// That of [`Self::section`] per division.
    fn sections_between(&self, a: f64, b: f64) -> Option<Vec<BandSection>> {
        let way = Range::spanning(a, b);
        part_bounds(way.lo(), way.hi(), PARTS_BETWEEN)
            .skip(1)
            .take(PARTS_BETWEEN - 1)
            .map(|u| self.section(u))
            .collect()
    }

    /// Whether the sections at `a` and `b` count as one: the ways of the contacts between them are no longer than as many
    /// tolerances as [`PARTS_BETWEEN`] has parts, so that a Face that comes to a contact at the one of them lies within the
    /// tolerance of that contact at the next division still, where a cut would not be told from the contact.
    ///
    /// # Cost
    /// That of [`Self::section`] twice.
    fn are_one_section(&self, a: f64, b: f64) -> bool {
        if same_parameter(a, b) {
            return true;
        }
        let (Some(at_a), Some(at_b)) = (self.section(a), self.section(b)) else {
            return false;
        };
        let near = PARTS_BETWEEN as f64 * (at_a.tolerance + at_b.tolerance);
        (0..2).all(|side| at_a.curve.contacts[side].coincides(at_b.curve.contacts[side], near))
    }

    /// Where the contact of `side` has left its support before the end of the chain, if it does not lie on it there: the
    /// last such place on the near half of the last Edge, or the inner end of that half where it lies beside it all along.
    ///
    /// # Errors
    /// Those of [`FaceAlgorithmsFaceRef::crossings`].
    ///
    /// # Cost
    /// The crossings of the contact with the boundary of its supports over the near half of the Edge at most.
    fn left_before_end(&self, side: usize) -> Result<Option<Exit>, IntersectionError> {
        // Seen from the end inwards.
        let mut left: Option<Exit> = None;
        for (piece, range) in &self.pieces {
            let [inner, outer] = self.direction.ordered([range.lo(), range.hi()]);
            if let Some(cliff) = piece.rolls_on[side] {
                left = Some(Exit {
                    station: inner,
                    over: vec![cliff],
                });
                continue;
            }
            // A pole: the contact stands still on its support.
            let Some(contact) = &piece.contacts[side] else {
                return Ok(left);
            };
            let face = self.edge.world().face(piece.supports[side]);
            let mut hits = face.crossings(
                &contact.curve,
                &contact.on_support,
                range.lo(),
                range.hi(),
                contact.tolerance(),
            )?;
            if self.direction == WalkDirection::Up {
                hits.reverse();
            }
            let bounds = |hit: &Crossing| self.direction.ordered([hit.t0, hit.t1]);
            let end = contact.curve.eval(outer);
            let mut from = outer;
            hits.retain(|hit| {
                let [far, near] = bounds(hit);
                let at_the_end = contact.curve.eval(near).coincides(end, contact.tolerance());
                if at_the_end {
                    from = far;
                }
                !at_the_end
            });
            if same_parameter(from, inner) {
                return Ok(left);
            }
            let next = hits.first().map_or(inner, |hit| bounds(hit)[1]);
            if face.classify(contact.on_support.eval((from + next) / 2.0)) != Containment::Outside {
                return Ok(left);
            }
            if let Some(hit) = hits.iter().find(|hit| hit.kind == leaving(self.direction)) {
                return Ok(Some(Exit {
                    station: bounds(hit)[1],
                    over: edges_crossed(face, hit),
                }));
            }
            left = Some(Exit {
                station: inner,
                over: Vec::new(),
            });
        }
        // It left farther inwards.
        Ok(left.map(|exit| Exit {
            over: Vec::new(),
            ..exit
        }))
    }

    /// How far a contact can go on the Faces of the strips: once around the largest circle that reaches from the Vertex
    /// to the farthest corner of the boxes of their Edges.
    fn reach(&self) -> f64 {
        std::f64::consts::PI * (self.far + self.width)
    }

    /// The ball at the end of the chain, ready to roll on beyond it.
    ///
    /// # Errors
    /// [`Untold`] where no cross section stands there on the Surfaces of both supports.
    ///
    /// # Cost
    /// The first cross section of a [`SectionWalk`].
    fn ball(&self, chain: &Chain) -> Result<Rolling, Untold> {
        let world = self.edge.world();
        let (piece, _) = self.pieces.first().expect("the chain has a piece at its end");
        let mut places = piece.blended.start_places(self.at).ok_or(Untold)?;
        for (side, place) in places.iter_mut().enumerate() {
            // A ball that rolls along an Edge of its support stands on the Surface of that support beside it.
            if let Some(cliff) = piece.rolls_on[side] {
                let cliff = world.edge(cliff);
                let at = piece.contact_point(side, self.at);
                let (t, _) = cliff.curve().project(at, cliff.t0(), cliff.t1());
                *place = cliff.lane_in(piece.supports[side]).ok_or(Untold)?.pcurve().eval(t);
            }
        }
        let on_edge = (self.edge.curve(), Range::new(self.edge.t0(), self.edge.t1()));
        let section = chain.section_along(self.edge.id());
        let supports = piece.supports.map(|face| self.support(face));
        let walk = SectionWalk::new(supports, &section, on_edge, self.direction, places).map_err(|_| Untold)?;
        Ok(Rolling {
            walk,
            supports: piece.supports,
            station: self.at,
            at_boundary: [true; 2],
            came_from: [Vec::new(), Vec::new()],
            ahead: VecDeque::new(),
        })
    }

    /// `face` as a support of the ball.
    fn support(&self, face: FaceId) -> BlendSupport {
        let face = self.edge.world().face(face);
        BlendSupport::Surface(face.surface().clone(), centre_side(face.facing(), self.convex))
    }

    /// Rolls the `ball` on to the next place where a contact that is still on its supports leaves them for good, and
    /// enters it as the exit of that side; false where the band ends before: it comes to no such place on the whole way
    /// round the supports ([`Self::reach`]), no cross section stands any more, or the ball does not fit into a round of a
    /// support, so that its contact would go back there to the Face it comes from.
    ///
    /// # Errors
    /// Those of [`FaceAlgorithmsFaceRef::crossings`].
    ///
    /// # Cost
    /// The steps of the walk up to there, with the crossings of both contacts with the boundary of their supports per
    /// step.
    fn next_exit(&mut self, ball: &mut Rolling) -> Result<bool, IntersectionError> {
        let world = self.edge.world();
        loop {
            let Some(step) = ball.ahead.pop_front() else {
                let limit = self.direction.on(self.at, self.reach());
                let rest = compare_exact(
                    self.direction.way(ball.station, limit),
                    0.0,
                    "the way left up to the limit of the walk",
                );
                if rest != Ordering::Greater || same_parameter(ball.station, limit) {
                    return Ok(false);
                }
                let Ok(steps) = ball.walk.advance(limit) else {
                    return Ok(false);
                };
                ball.ahead = steps.into();
                continue;
            };
            let from = ball.station;
            let [_, to] = self.direction.ordered([step.range().lo(), step.range().hi()]);
            let mut first: Option<(usize, Crossing)> = None;
            let mut at_boundary = ball.at_boundary;
            for (side, stays) in at_boundary.iter_mut().enumerate() {
                // A contact without a way stands still at a pole of its support.
                let (None, Some(contact)) = (&self.exits[side], step.contact(side)) else {
                    continue;
                };
                let (hit, ends) = leaves(
                    world.face(ball.supports[side]),
                    (&contact.curve, &contact.on_support, step.tolerance()),
                    (self.direction, from, to),
                    ball.at_boundary[side],
                )?;
                *stays = ends;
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
                ball.at_boundary = at_boundary;
                continue;
            };
            ball.at_boundary = [true; 2];
            let support = ball.supports[side];
            match self.next_support(&step, (side, support), &hit) {
                Some((face, _)) if ball.came_from[side].contains(&face) => return Ok(false),
                Some((face, place)) if face != ball.supports[1 - side] => {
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
                _ => {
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
    }

    /// The Face onto which the contact of `side` goes on across `hit`, where it leaves `support` on `step`, with the
    /// place there: across Edges that are smooth for the ball ([`smooth_for_ball`]).
    ///
    /// # Cost
    /// That of [`ContactOn::goes_on_to`].
    fn next_support(
        &self,
        step: &SectionStep,
        (side, support): (usize, FaceId),
        hit: &Crossing,
    ) -> Option<(FaceId, Vec2)> {
        let contact = ContactOn {
            support,
            curve: &step.contact(side)?.curve,
            range: (step.range().lo(), step.range().hi()),
            width: self.width,
        };
        contact.goes_on_to(self.edge.world(), hit, hit.lanes.first()?.lane_t0, |edge, t| {
            smooth_for_ball(edge, t, self.radius)
        })
    }

    /// Where the contact of `side` crosses the Surface of `wall` over `region` on the near half of the last Edge, the
    /// nearest such place to the end of the chain, while it lies on its supports. A contact that only touches that
    /// Surface, or runs along it, does not cross it: such a Face begins at the Vertex without a width, along the support.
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
        let ahead = |from: f64, to: f64| {
            compare_exact(
                self.direction.way(from, to),
                0.0,
                "the way between two places on one Edge, where a contact left its support and where a piece ends",
            ) == Ordering::Greater
        };
        for (piece, range) in &self.pieces {
            let (Some(contact), None) = (&piece.contacts[side], piece.rolls_on[side]) else {
                continue;
            };
            let [inner, end] = self.direction.ordered([range.lo(), range.hi()]);
            let outer = left.filter(|&left| ahead(left, end)).unwrap_or(end);
            if !ahead(inner, outer) || same_parameter(inner, outer) {
                continue;
            }
            let way = Range::spanning(inner, outer);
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
            let nearest = match self.direction {
                WalkDirection::Up => places.next_back(),
                WalkDirection::Down => places.next(),
            };
            if nearest.is_some() {
                return Ok(nearest);
            }
        }
        Ok(None)
    }

    /// The Face at the Vertex that closes the band alone, as far as the ball has rolled: it has a rim there on the strips
    /// of both sides, both contacts come to it, and its Surface cuts the band everywhere between.
    ///
    /// # Errors
    /// Those of the intersections.
    ///
    /// # Cost
    /// Per such Face the cuts of both contacts with its Surface, and of the sections between.
    fn wall_with_both_rims(&self) -> Result<Option<FaceId>, IntersectionError> {
        let world = self.edge.world();
        let vertex = world.vertex(self.v);
        let (piece, range) = self.pieces.last().expect("the chain has a piece at its end");
        let [inner, _] = self.direction.ordered([range.lo(), range.hi()]);
        let reach = vertex.point().dist(piece.contact_point(0, inner)) + self.radius;
        let faces: BTreeSet<FaceId> = vertex.faces().map(|f| f.id()).collect();
        'walls: for id in faces {
            let bounds = |x: EdgeRef<'_>| x.faces().any(|f| f.id() == id);
            let has_rim_on = |strip: &Vec<FaceId>| {
                let mut edges = vertex.edges();
                edges.any(|x| bounds(x) && x.faces().any(|f| strip.contains(&f.id())))
            };
            if self.strips.iter().any(|strip| strip.contains(&id)) || !self.strips.iter().all(has_rim_on) {
                continue;
            }
            let wall = world.face(id);
            let region = wall.surface().grown_range(wall.uv_box(), reach);
            let mut places = [self.at; 2];
            for (side, place) in places.iter_mut().enumerate() {
                let over_its_rim = |exit: &&Exit| exit.over.iter().any(|&x| bounds(world.edge(x)));
                let found = match self.exits[side].as_ref().filter(over_its_rim) {
                    Some(exit) => Some(exit.station),
                    None => self.crosses_before_end(side, (wall, region))?,
                };
                let Some(found) = found else {
                    continue 'walls;
                };
                *place = found;
            }
            if self.are_one_section(places[0], places[1]) {
                return Ok(Some(id));
            }
            let Some(sections) = self.sections_between(places[0], places[1]) else {
                continue;
            };
            let mut closed = true;
            for section in &sections {
                closed = closed && section.is_cut_by(wall, region, false)?;
            }
            if closed {
                return Ok(Some(id));
            }
        }
        Ok(None)
    }

    /// The Face beyond an Edge of `exit` through which the contact of `side` goes there from the side of the band to the
    /// other: out of the material along a convex Edge, into it along a concave one. None where it passes below or above
    /// the Face instead, which then leaves the band uncut beyond that place.
    ///
    /// # Cost
    /// O(Edges of the exit) projections.
    fn goes_through(&self, side: usize, exit: &Exit) -> Option<FaceId> {
        let world = self.edge.world();
        let u = exit.station;
        let curve = match self.piece_at(u) {
            Some(piece) => &piece.contacts[side].as_ref()?.curve,
            None => &self.rolled_at(u)?.step.contact(side)?.curve,
        };
        let along = curve.derivative(u).normalized()?;
        let [to_other_side, back] = self.direction.ordered([Comparison::Greater, Comparison::Less]);
        let through = if self.convex { to_other_side } else { back };
        let at = curve.eval(u);
        exit.over.iter().find_map(|&x| {
            let x = world.edge(x);
            let (t, _) = x.curve().project(at, x.t0(), x.t1());
            x.lanes()
                .filter(|lane| !self.strips[side].contains(&lane.face().id()))
                .find(|lane| classify(along.dot(lane.normal(t)), MIN_CUT_SINE) == through)
                .map(|lane| lane.face().id())
        })
    }

    /// A Face of those that close the band together where both contacts have left their supports (see the module). Where
    /// they leave them in one section, these are a Face across whose rims both of them leave, the Faces through which they
    /// go there, or those that hold or cut that section.
    ///
    /// # Errors
    /// Those of the intersections.
    ///
    /// # Cost
    /// The walks along the boundaries of the strips, and per section between both places the cuts with the Faces near it.
    fn walls_between_exits(&self) -> Result<Option<FaceId>, IntersectionError> {
        let world = self.edge.world();
        let [Some(a), Some(b)] = &self.exits else {
            return Ok(None);
        };
        let reached = [a, b].into_iter().enumerate().all(|(side, exit)| {
            exit.is_reached_from((self.lanes[side], self.v), &self.strips[side], &self.strips[1 - side])
        });
        if !reached {
            return Ok(None);
        }
        let sections = if self.are_one_section(a.station, b.station) {
            let beyond = |exit: &Exit| -> BTreeSet<FaceId> {
                let faces = exit.over.iter().flat_map(|&x| world.edge(x).faces());
                faces
                    .map(|f| f.id())
                    .filter(|f| !self.strips.iter().any(|strip| strip.contains(f)))
                    .collect()
            };
            if let Some(&wall) = beyond(a).intersection(&beyond(b)).next() {
                return Ok(Some(wall));
            }
            if let (Some(wall), Some(_)) = (self.goes_through(0, a), self.goes_through(1, b)) {
                return Ok(Some(wall));
            }
            self.section(a.station).map(|section| vec![section])
        } else {
            self.sections_between(a.station, b.station)
        };
        let body = self.lanes[0].face().body();
        let mut wall = None;
        for section in sections.iter().flatten() {
            let near = body
                .faces()
                .filter(|f| f.space_box().intersects(&section.space) && !section.supports.contains(&f.id()));
            let mut cut = None;
            for face in near {
                if section.is_cut_by(face, face.uv_box(), true)? {
                    cut = Some(face.id());
                    break;
                }
            }
            if cut.is_none() {
                return Ok(None);
            }
            wall = wall.or(cut);
        }
        Ok(wall)
    }

    /// A Face of those that close the band around the end of the chain, if any do (see the module).
    ///
    /// # Errors
    /// [`Untold`] where a cut with the Body fails or no cross section stands at the end of the chain.
    ///
    /// # Cost
    /// The way of the ball until both contacts have left their supports ([`Self::next_exit`]), and up to
    /// [`PARTS_BETWEEN`] cuts of a section with the Faces near it.
    fn wall(mut self, chain: &Chain) -> Result<Option<FaceId>, Untold> {
        if self.goes_on() {
            return Ok(None);
        }
        self.exits = [self.left_before_end(0)?, self.left_before_end(1)?];
        if let Some(wall) = self.wall_with_both_rims()? {
            return Ok(Some(wall));
        }
        if self.exits.contains(&None) {
            let mut ball = self.ball(chain)?;
            while self.exits.contains(&None) {
                if !self.next_exit(&mut ball)? {
                    return Ok(None);
                }
                if let Some(wall) = self.wall_with_both_rims()? {
                    return Ok(Some(wall));
                }
            }
        }
        Ok(self.walls_between_exits()?)
    }
}

impl Builder<'_> {
    /// Refuses the flat end Face in the section through the Vertex `v`, at the end `k` (0 at the start of its Edge, 1 at
    /// the end) of the chain of the piece `i`, where Faces of the Body close the band around that end (see the module).
    ///
    /// # Preconditions
    /// The piece `i` holds the end of its Edge at `v`.
    ///
    /// # Errors
    /// [`BlendError::WallBeyondEnd`] with a Face of those that close it; [`BlendError::UntoldEnd`] where that cannot be
    /// told: a cut with the Body fails, or no cross section stands at `v`.
    ///
    /// # Cost
    /// The way of the ball beyond `v` until both contacts have left their supports, with the crossings of both contacts
    /// with the boundary of their supports per step, and up to [`PARTS_BETWEEN`] cuts of a section with the Faces near it.
    pub(super) fn check_flat_end(
        &self,
        traced: &[TracedPiece],
        (i, k): (usize, usize),
        v: VertexId,
    ) -> Result<(), BlendError> {
        let chain = &self.chains[traced[i].chain];
        match ChainEnd::of(self.world, traced, chain, (i, k), v).wall(chain) {
            Ok(None) => Ok(()),
            Ok(Some(wall)) => Err(BlendError::WallBeyondEnd(v, wall)),
            Err(Untold) => Err(BlendError::UntoldEnd(v)),
        }
    }
}

#[cfg(test)]
#[path = "wall_ahead_tests.rs"]
mod tests;
