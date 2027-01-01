//! Phase A of the blend, the definition: every edge checked (two lanes in different faces, a radius above the minimum
//! size, an opening of one sign along it), split where the blend runs out inside it, the chains continued along
//! tangential edges with propagation, and united where they continue each other; then the rounds: where chains of
//! different convexity end at a vertex, the chains of one convexity are blended first and those of the other on the
//! result.
//!
//! A piece of a blend reaches along its edge as far as the ball touches both supports each on its side of the edge, and
//! it runs out where one of its contact curves meets the edge: where the supports become tangent, both contact curves
//! meet it and the band closes in a point; where an edge that lies on its faces within its tolerance leaves their
//! intersection, one contact curve crosses it while the supports still open, and the cross section there closes the
//! band, in a point within the minimum size, otherwise as an edge on the other support. Where that happens inside an
//! edge, the edge is split there; each piece that opens to one side is blended and runs out at the place, and a piece
//! beyond a place where one contact curve alone crosses the edge stays as it is. A run-out is no joint: pieces that
//! meet at it end there each for itself, and a chain does not go on through it.

use std::cell::{Cell, OnceCell};
use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use pm_face_algorithms::prelude::*;
use pm_face_algorithms::{Containment3, Convexity};
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::run_out_opening;
use pm_geometry::{
    BallCurve, BallSize, BlendSection, BlendSurfaceError, Coincidence, Continuation, Curve, CurveEval, EdgeChord, Law,
    Surface,
};
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, FIT_ACCURACY, LINEAR_RESOLUTION, MAX_LOCAL_TOL, MIN_FEATURE_FACTOR, Roots,
    SolveError, Vec3, classify, compare_exact, compare_with_tolerance, cos, equal_exact, larger_exact,
    larger_tolerance, largest_exact, part_bounds, same_parameter, second_order_reach, smaller_exact,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, BodyRef, EdgeId, EdgeRef, FaceId, TangentEnds, VertexId, VertexRef, World};

use super::chord::refusal;
use super::course::{Placed, Run, RunPlace, places_on};
use super::trace::{
    BandRequest, Continuations, EdgeBand, contact_offsets_at, contact_points_at, edge_blend, edge_support,
    support_lanes,
};
use super::{
    BlendChainSpec, BlendError, BlendUnsupported, CONVEXITY_SAMPLES, ControlRef, CourseKind, CourseMarker, Lineage,
    MixedOrder, SectionCourses,
};
use crate::imprint::{EdgePieces, EdgeSplit, split_edges};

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
    /// The cross section of the spec of the chain, its values where no course varies them.
    pub section: Arc<BlendSection>,
    /// Per edge of the chain, its own cross section as the blend builds it: that of the chain with every course over
    /// the edge as the polynomial of its stretch ([`BlendSection::polynomial`] of [`Chain::recorded`]), the same as
    /// `section` where the courses are constant, and a constant width solved to the ball of its places
    /// ([`own_section`]).
    pub sections: BTreeMap<EdgeId, Arc<BlendSection>>,
    /// Per edge of the chain, its own cross section as given: a course as the part of the course of its run over the
    /// edge ([`Run::section_of`], [`pm_geometry::Law::Stretch`]), a width before it is solved. What the face of the
    /// blend of the edge records ([`pm_topology::BlendKind::Section`]), so that it is built again with its size and
    /// the courses of its run as given, and what a later round takes for the pieces of the edge
    /// ([`Chain::section_of_piece`]).
    pub recorded: BTreeMap<EdgeId, Arc<BlendSection>>,
    /// Per edge of the chain, the range of its curve when the chain was defined, over which its own section runs.
    pub ranges: BTreeMap<EdgeId, (f64, f64)>,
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
    /// Per edge of the chain, how the blend runs out at its start and at its end ([`check`]), none at an end where it
    /// does not. Ends where it runs out are no ends of the chain to continue; the cross section there closes the band.
    pub run_outs: BTreeMap<EdgeId, [Option<RunOut>; 2]>,
    /// The bands of the edges for which phase A had to ask whether the blend fits where it runs out ([`with_band`]):
    /// phase B takes them where it asks for the same.
    pub bands: BTreeMap<EdgeId, Arc<EdgeBand>>,
}

impl Chain {
    /// Opposite end at the joint of `end`, if the chain continues there.
    /// The chain has at most one joint at any end. Linear in the joints.
    pub(super) fn joined_to(&self, end: End) -> Option<End> {
        self.joints.iter().find_map(|j| {
            let [a, b] = j.ends;
            [(a, b), (b, a)]
                .into_iter()
                .find(|&(mine, _)| mine == end)
                .map(|(_, other)| other)
        })
    }

    /// The cross section of the chain as the blend of `edge` takes it, its sides in the order of the supports of that
    /// edge ([`in_order_of_supports`]). The side is that of the chain, not of the edge, whose direction may change
    /// along one chain while the cross section holds over all of it.
    ///
    /// # Preconditions
    /// `edge` belongs to the chain.
    ///
    /// The section is the own section of the edge ([`Chain::sections`]), whose courses run over the fraction of its arc
    /// length from its start.
    ///
    /// # Cost
    /// O(log edges) and that of [`in_order_of_supports`].
    pub fn section_along(&self, edge: EdgeId) -> Arc<BlendSection> {
        in_order_of_supports(&self.sections[&edge], self.convex, self.runs_along[&edge])
    }

    /// The cross section of the chain where it is one constant section over every edge: none where a course varies it
    /// along the chain. What a construction of one ball for the whole chain asks, e.g. a ball that stands still on
    /// earlier rounds.
    ///
    /// # Cost
    /// O(edges) comparisons of sections, O(1) per edge that shares the section of the first.
    pub fn constant_section(&self) -> Option<&Arc<BlendSection>> {
        let mut own = self.sections.values();
        let first = own.next()?;
        (first.is_constant() && own.all(|s| Arc::ptr_eq(s, first) || s == first)).then_some(first)
    }

    /// The support of `edge` on one side of the chain: on the left of the direction of the chain (`side` 0) or on its
    /// right (1), whichever way the edge runs along it.
    ///
    /// # Preconditions
    /// `edge` belongs to the chain.
    ///
    /// # Cost
    /// O(log edges).
    fn support_on(&self, world: &World, edge: EdgeId, side: usize) -> FaceId {
        support_lanes(world.edge(edge), self.convex)[self.side_along(edge, side)]
            .face()
            .id()
    }

    /// The side of `edge`, 0 for its left and 1 for its right one, that is the given side of the chain, and the side of
    /// the chain that is the given side of `edge`: the same where the edge runs along the chain, the other one where it
    /// runs against it.
    ///
    /// # Preconditions
    /// `edge` belongs to the chain.
    ///
    /// # Cost
    /// O(log edges).
    pub fn side_along(&self, edge: EdgeId, side: usize) -> usize {
        if self.runs_along[&edge] { side } else { 1 - side }
    }

    /// Whether two faces carry the blend on the same side of the chain: both are supports of its edges, on the left of
    /// its direction or on its right. Beyond a joint the blend stands on the next of these faces with the same cross
    /// section.
    ///
    /// # Cost
    /// O(edges) of the chain.
    pub fn on_one_side(&self, world: &World, faces: [FaceId; 2]) -> bool {
        let carries = |side: usize, face: FaceId| self.edges.iter().any(|&e| self.support_on(world, e, side) == face);
        (0..2).any(|side| faces.iter().all(|&face| carries(side, face)))
    }

    /// Whether the edge `x` leaves a joint of the chain between the supports of the two edges that continue each other
    /// there, on one side of the chain.
    ///
    /// The contact of a chord measured from the edge ([`BlendSection::EdgeChord`]) passes over such an edge from one
    /// support to the other, however far they open along it: it is the point of the side of the chain at its place in
    /// the plane across the edge, and where it lies on `x` both supports hold that same point, so that the sections on
    /// both share their chord there. Two balls touch both faces at different points of them.
    ///
    /// # Cost
    /// O(joints) of the chain, and the lanes of `x` per joint at one of its vertices.
    pub fn passes_between_supports(&self, world: &World, x: EdgeRef<'_>) -> bool {
        self.joints
            .iter()
            .filter(|joint| x.vertices().any(|v| v.id() == joint.vertex))
            .any(|joint| {
                (0..2).any(|side| {
                    let [a, b] = joint.ends.map(|(e, _)| self.support_on(world, e, side));
                    a != b && x.lane_in(a).is_some() && x.lane_in(b).is_some()
                })
            })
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
                let joined = self.joined_to((e, at_end)).is_some();
                if let Some(v) = vertex
                    && !joined
                {
                    out.push(v.id());
                }
            }
        }
        out
    }

    /// The cross section of the chain as a blend of `edge` over the part `range` of its curve takes it: that of
    /// [`Chain::section_along`] with every course restricted to the shares of the arc length of the edge at the ends of
    /// the part ([`part_of`]), so that a blend over a part of the edge, or beyond it, runs the course of its places.
    /// `continuation` continues the curve of the edge beyond the ends of its data, where the blend goes on along it.
    ///
    /// # Preconditions
    /// `edge` belongs to the chain and has the range it had when the chain was defined; `range` ascends.
    ///
    /// # Errors
    /// [`BlendError::CourseWithoutLength`] where the edge ends before the part, with its continuation, or an arc length
    /// does not converge.
    ///
    /// # Cost
    /// That of [`Chain::section_along`]; for a course that varies two arc lengths per end of the part inside the edge.
    pub fn section_over(
        &self,
        world: &World,
        edge: EdgeId,
        range: (f64, f64),
        continuation: Option<&dyn Continuation>,
    ) -> Result<Arc<BlendSection>, BlendError> {
        part_of(
            (world.edge(edge).curve(), continuation),
            &self.section_along(edge),
            edge,
            self.ranges[&edge],
            range,
        )
    }

    /// The own section of `piece`, a piece of the edge `edge` of the chain split off after the chain was defined, on
    /// the curve of the edge: the own section of the edge as given ([`Chain::recorded`]) restricted to the part of its
    /// range the piece covers ([`part_of`]). A width is solved again on the piece.
    ///
    /// # Preconditions
    /// `edge` belongs to the chain; `piece` lies on its curve within its range when the chain was defined.
    ///
    /// # Errors
    /// [`BlendError::CourseWithoutLength`] where an arc length of the curve does not converge.
    ///
    /// # Cost
    /// O(log edges); for a course that varies two arc lengths per end of the piece inside the range.
    pub fn section_of_piece(
        &self,
        world: &World,
        edge: EdgeId,
        piece: EdgeId,
    ) -> Result<Arc<BlendSection>, BlendError> {
        let x = world.edge(piece);
        part_of(
            (x.curve(), None),
            &self.recorded[&edge],
            edge,
            self.ranges[&edge],
            (x.t0(), x.t1()),
        )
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

/// How the band of the blend of an edge closes at an end of the edge where the blend runs out: there a contact curve
/// meets the edge, and the cross section there closes the band.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum RunOut {
    /// The supports become tangent there, within the tolerance of the edge times the radius: both contact curves meet
    /// the edge in the vertex, and the cross section closes in a point, where the system of the cross section is
    /// singular.
    Tangent,
    /// One contact curve meets the edge there while the supports still open, and the cross section is not surely longer
    /// than the minimum size: it closes in a point at the vertex.
    Point,
    /// One contact curve meets the edge there while the supports still open, and the cross section is surely longer
    /// than the minimum size: it is an edge of the blend on this face, the support of the other contact curve, from
    /// the vertex up to that contact point.
    Section(FaceId),
}

/// What phase A found out about an edge that opens to one side: that side, and how the blend runs out at its ends.
#[derive(Clone, Debug)]
struct Opening {
    /// Per end of the edge, the start and the end, how the band closes there where the blend runs out.
    run_outs: [Option<RunOut>; 2],
    convex: bool,
    /// The band, where it was built to know whether it fits ([`with_band`]).
    band: Option<Arc<EdgeBand>>,
}

/// The outcome of [`check`] for a range of an edge that passes it.
///
/// Invariant: the places of `RunsOutAt` are not empty and lie inside the range in the order of the curve, the first
/// surely farther than the minimum size from the start of the range, the last from its end, and each from the place
/// before it, the minimum size of the tolerances there ([`check`]); `open` has one entry more than the places, at
/// least one of them true. Established by [`check`].
#[derive(Clone, Debug)]
enum Checked {
    /// The edge opens to one side over the range.
    Opens(Opening),
    /// The blend runs out at these places inside the range, in the order of the curve; between two of them, and
    /// between an end of the range and the place next to it, the edge opens to one side where `open` says so for that
    /// stretch, in the same order: beyond a place where only one contact curve meets the edge, the ball touches the
    /// supports on their sides nowhere up to the end or the next place, and the blend leaves that stretch of the edge
    /// as it is.
    RunsOutAt { places: Vec<Place>, open: Vec<bool> },
}

/// A place inside an edge where the blend runs out: where a contact curve of the blend meets the edge, at a zero of the
/// opening of the edge, where its supports are tangent and both contact curves meet it, or where one contact curve
/// crosses it while the supports still open.
#[derive(Clone, Copy, Debug)]
struct Place {
    /// The parameter of the place on the curve of the edge.
    t: f64,
    /// The point of the curve there.
    point: Vec3,
    /// The tolerance needed to hold a collapsed section at this place. Zero where both contact curves
    /// meet the Edge there or where the band closes in an end Edge.
    held: f64,
}

impl Place {
    /// The place at t on the curve of the edge `e`, with allowance `held` for the section at its Vertex ([`Place::held`]).
    ///
    /// # Cost
    /// An evaluation of the curve.
    fn on(e: EdgeRef<'_>, t: f64, held: f64) -> Place {
        Place {
            t,
            point: e.curve().eval(t),
            held,
        }
    }

    /// The place at t on the edge `e` where a contact curve alone meets the edge, with the cross section `width` wide
    /// there. Where the section closes in one Vertex ([`is_point`]), the sheet bounds its far contact
    /// by the distance from that Vertex plus the tolerance of the contact Curve. Allow for at least the
    /// linear resolution of that Curve in addition to the span when deciding whether to split.
    ///
    /// # Cost
    /// An evaluation of the curve.
    fn where_one_meets(e: EdgeRef<'_>, t: f64, width: f64) -> Place {
        Place::on(
            e,
            t,
            if is_point(e, width) {
                width + LINEAR_RESOLUTION
            } else {
                0.0
            },
        )
    }

    /// Whether this place and `other` lie surely farther apart than the minimum size of the largest tolerance there,
    /// [`MIN_FEATURE_FACTOR`] times it: `largest`, that of the edge and its vertices, or that of a vertex a place
    /// becomes, which encloses the cross section it holds ([`Place::held`]). An end of a range is a place that holds
    /// nothing. Within the tolerance of that distance two places are not surely apart: they are one.
    ///
    /// # Cost
    /// O(1).
    fn apart_from(&self, other: &Place, largest: f64) -> bool {
        let tol = larger_tolerance(largest, larger_tolerance(self.held, other.held));
        compare_with_tolerance(self.point.dist(other.point), MIN_FEATURE_FACTOR * tol, tol) == Comparison::Greater
    }
}

/// The cross section `own`, read in a direction along an edge, with its sides in the order of the supports of that edge
/// ([`support_lanes`]); `convex` is the convexity of the edge, `along` whether its curve runs in that direction.
///
/// The section gives `left` for the support on the left of the direction, seen from outside the material: for a convex
/// edge with the side of the centre inwards, so that where the edge runs along v grows towards that left; for a concave
/// edge with the centre in the air, where v grows towards the right. An edge against the direction turns both around.
/// So the sides change places where the convexity and the running along agree. This is the one place of that rule; a
/// circle does not care.
///
/// # Cost
/// O(1); a clone of the courses of an exchanged chamfer.
fn in_order_of_supports(own: &Arc<BlendSection>, convex: bool, along: bool) -> Arc<BlendSection> {
    if convex == along {
        BlendSection::swapped(own)
    } else {
        own.clone()
    }
}

/// An edge to blend with its cross section and whether it was named explicitly.
///
/// Invariant: `own` is `section` where `courses` are constant and no own section was known before; `placed` holds where
/// `own` is the section of the place of the edge (courses constant, known before, or placed on the run); `radius` is the
/// largest size of the spec and of the own sections known before ([`SectionCourses::largest_size`]). Established by
/// [`chains_with`]; `along` by [`grow`].
#[derive(Clone, Debug)]
struct Chosen {
    /// The cross section of the spec, its values where no course varies them.
    section: Arc<BlendSection>,
    /// The courses of the spec; with `section`, what two edges of one chain share.
    courses: Arc<SectionCourses>,
    /// The index of the spec that named the edge or that of the edge it was propagated from.
    spec: usize,
    /// The own section of the edge, every course over it ([`Run::section_of`]); before the courses are placed, that of
    /// the spec.
    own: Arc<BlendSection>,
    /// Whether `own` is the section of the place of the edge.
    placed: bool,
    /// The lever of the decisions about the run, the largest size of the spec.
    radius: f64,
    opening: Opening,
    /// The rank among the edges the caller gave, in the order given; empty for an edge that propagation added.
    given: Option<usize>,
    /// Whether the direction in which `section` and `own` are read is that of the curve of the edge. An edge the caller
    /// gave is read along itself, unless one given before it shares its chain; an edge that propagation added in the
    /// direction in which the chain goes on to it from the edge it was taken up from.
    along: bool,
}

impl Chosen {
    /// The ball of the check of the edge `e` over its range: the own section at the place of the sample with its
    /// largest size as the lever where it is placed ([`Ball::of`]); before, the largest size of the spec everywhere. For
    /// a constant spec both are its size.
    fn ball<'a>(&'a self, world: &'a World, e: EdgeId) -> Ball<'a> {
        let x = world.edge(e);
        if !self.placed {
            return Ball::constant(self.radius).sized_as(&self.section, x);
        }
        Ball::of(&self.own, x)
    }

    /// The check of the edge `e` over `range` for its own section and its ball ([`check_for`]).
    ///
    /// # Errors
    /// Those of [`check_for`].
    ///
    /// # Cost
    /// That of [`check_for`].
    fn checked(
        &self,
        world: &World,
        e: EdgeId,
        range: (f64, f64),
        rule: TangentRule<'_>,
    ) -> Result<Checked, BlendError> {
        let ball = self.ball(world, e);
        check_for(&self.own, world, e, range, &ball, self.smallest(), rule)
    }

    /// The size below which the own section fails as too small where it is placed; none before, when the size of no
    /// place is known ([`check`]).
    fn smallest(&self) -> Option<f64> {
        self.placed.then(|| self.own.min_size())
    }

    /// The size of the ball at the start of the edge, or at its end where `at_end`: that of the own section there where
    /// it is placed ([`BlendSection::at`]), the lever before.
    fn radius_at(&self, at_end: bool) -> f64 {
        match self.placed {
            true => self.own.at(if at_end { 1.0 } else { 0.0 }).max_size(),
            false => self.radius,
        }
    }

    /// The extent of the blend at an end of the edge with the size `size`: a ball of that radius, or the chord of a
    /// chamfer measured from the edge, which keeps its own lengths, its sides in the order of the supports of the edge.
    ///
    /// # Preconditions
    /// The opening of the edge is known.
    fn extent(&self, size: f64) -> Extent {
        in_order_of_supports(&self.own, self.opening.convex, self.along)
            .edge_chord()
            .map_or(Extent::Ball(size), Extent::Chord)
    }

    /// The place of the edge `e` at which its faces turn least ([`FaceAlgorithmsEdgeRef::least_turn`]), if they turn
    /// there by no more than the angle of the cross section, that of a chamfer given by a length and an angle. The chord
    /// then runs along the other face from the edge on or away from it, however short the length is
    /// ([`EdgeChord::lengths_at`]), and meets it only where the face bends back to it. Empty for every other cross
    /// section.
    ///
    /// # Cost
    /// O(1) for every other cross section, otherwise the search of the least turn.
    fn turns_too_little(&self, world: &World, e: EdgeId) -> Option<f64> {
        let chord = self.own.edge_chord()?;
        if !matches!(chord, EdgeChord::LengthAngle { .. }) {
            return None;
        }
        let (t, turn) = world.edge(e).least_turn(CONVEXITY_SAMPLES);
        chord.lengths_at(turn).is_none().then_some(t)
    }

    /// The failure of a chamfer given by a length and an angle whose chord misses a face of the edge `e` ([`refusal`]),
    /// asked first where the faces turn least, then at the other samples of the edge where they turn by no more than the
    /// angle ([`Self::turns_too_little`]).
    ///
    /// # Returns
    /// Empty for every other cross section, where the faces turn by more than the angle at every place, and where the
    /// chord is not proven to miss a face, as beside a ball, which bends to it at every angle.
    ///
    /// # Preconditions
    /// The opening of the edge is known.
    ///
    /// # Cost
    /// That of [`Self::turns_too_little`]; where the faces turn by no more than the angle somewhere, the refusal at up
    /// to [`CONVEXITY_SAMPLES`] + 2 places.
    fn refused_by_its_angle(&self, world: &World, e: EdgeId) -> Option<BlendError> {
        let least = self.turns_too_little(world, e)?;
        let (chord, x) = (self.own.edge_chord()?, world.edge(e));
        let samples =
            part_bounds(x.t0(), x.t1(), CONVEXITY_SAMPLES).filter(|&t| chord.lengths_at(x.opening(t).abs()).is_none());
        let section = in_order_of_supports(&self.own, self.opening.convex, self.along);
        refusal(
            world,
            (e, self.opening.convex),
            &section,
            std::iter::once(least).chain(samples),
        )
    }

    /// Whether a chamfer given by a length and an angle stands beside the edge at the end `end` of it, with both contact
    /// points as near as its length, and moves away from it farther along: the faces turn at that end by more than the
    /// angle, and somewhere by no more ([`Self::turns_too_little`]). There the chord meets the other face only where
    /// that bends back, at a distance that has nothing to do with the length.
    ///
    /// # Cost
    /// That of [`Self::turns_too_little`].
    fn moves_away_from(&self, world: &World, (e, at_end): End) -> bool {
        let x = world.edge(e);
        let beside_it = |chord: EdgeChord| {
            let at = if at_end { x.t1() } else { x.t0() };
            chord.lengths_at(x.opening(at).abs()).is_some()
        };
        self.turns_too_little(world, e).is_some() && self.own.edge_chord().is_some_and(beside_it)
    }

    /// Whether the blends along the edge of the end `a`, this one, and along that of the end `b` at the same vertex `v`
    /// go on into each other and share the cross section there ([`continues`], [`meet_at_the_cross_section`]).
    ///
    /// # Preconditions
    /// Those of [`continues`]; the opening of the edge is known.
    ///
    /// # Cost
    /// That of [`meet_at_the_cross_section`].
    fn goes_on_into(&self, world: &World, a: End, b: End, v: VertexId) -> bool {
        continues(world, a, b, v, self.extent(self.radius))
            && meet_at_the_cross_section(world, a, b.0, v, self.extent(self.radius_at(a.1)))
    }

    /// Whether the edge of the end `b`, chosen as `other`, reads its section along itself where this one goes on into
    /// it at its end `a` and both have the same cross section over all of their chain: in the direction of this one;
    /// where the edges run against each other and the sections are the same with their sides exchanged, the other way.
    /// Empty where the cross sections differ, which no chain holds ([`links`]).
    ///
    /// # Cost
    /// The comparison of two sections.
    fn direction_of(&self, other: &Chosen, a: End, b: End) -> Option<bool> {
        // Two ends of the same kind: the edges run against each other through the vertex, and the side that is left of
        // one is right of the other. Their sections then describe one cross section swapped.
        let opposed = a.1 == b.1;
        let on = self.along != opposed;
        if self.courses != other.courses {
            None
        } else if self.section == other.section {
            Some(on)
        } else if opposed && *self.section == *BlendSection::swapped(&other.section) {
            Some(!on)
        } else {
            None
        }
    }

    /// The rho of a conic own section at the start of the edge, or at its end where `at_end`; none for every other
    /// section. Before the courses are placed the own section is that of the spec, whose courses are constant there.
    fn rho_at(&self, at_end: bool) -> Option<f64> {
        match self.own.ball_curve()? {
            BallCurve::Conic { rho } => Some(rho.at(if at_end { 1.0 } else { 0.0 })),
            BallCurve::Arc | BallCurve::Curvature { .. } => None,
        }
    }
}

/// How far a blend reaches from its edge at one place of it.
#[derive(Clone, Copy, Debug)]
enum Extent {
    /// The ball of this radius; a chamfer of offsets has the reach of the ball of its larger offset.
    Ball(f64),
    /// The chord of a chamfer measured from the edge.
    Chord(EdgeChord),
}

impl From<f64> for Extent {
    /// The ball of the radius `radius`.
    fn from(radius: f64) -> Extent {
        Extent::Ball(radius)
    }
}

impl Extent {
    /// The size of the cross section where only its order counts: the radius, or the lever of the chord.
    fn size(self) -> f64 {
        match self {
            Extent::Ball(radius) => radius,
            Extent::Chord(chord) => chord.lever(),
        }
    }

    /// How far from the edge lies what turns with the plane of the cross section where the supports open by the angle
    /// `opening`: the centre of the ball r / cos(opening / 2) from it, or the farther contact point of the chord, which
    /// between planes lies at the longer of its lengths. Infinite for a chord at an angle that the planes do not open
    /// by: they do not bound how far the support runs before it bends back to the chord.
    fn distance_from_edge(self, opening: f64) -> f64 {
        match self {
            Extent::Ball(radius) => radius / cos(opening / 2.0),
            Extent::Chord(chord) => chord
                .lengths_at(opening)
                .map_or(f64::INFINITY, |lengths| EdgeChord::Lengths(lengths).lever()),
        }
    }

    /// The cross section of this extent.
    fn section(self) -> Arc<BlendSection> {
        Arc::new(match self {
            Extent::Ball(radius) => BlendSection::circular(Law::Constant(radius)),
            Extent::Chord(chord) => BlendSection::EdgeChord(chord),
        })
    }
}

/// How a blend closes at the ends where its faces become tangent, with a note of whether it met such an end that they
/// do not tell. Only a cross section that closes in a point there ([`Ball::closes_where_tangent`]) can be closed at the
/// end itself where the faces are tangent within the tolerance of the edge only.
#[derive(Clone, Copy, Debug)]
pub(super) struct TangentRule<'m> {
    ends: TangentEnds,
    untold: &'m Cell<bool>,
}

impl<'m> TangentRule<'m> {
    /// The rule `ends`. `untold` becomes true where the blend closes as the faces tell ([`TangentEnds::Told`]) and
    /// meets an end that they do not tell, so that the blend closed there would run otherwise.
    pub(super) fn new(ends: TangentEnds, untold: &'m Cell<bool>) -> TangentRule<'m> {
        TangentRule { ends, untold }
    }

    /// Whether the blend closes at such an end itself ([`TangentEnds::Closed`]).
    fn closes(self) -> bool {
        match self.ends {
            TangentEnds::Told => false,
            TangentEnds::Closed => true,
        }
    }

    /// Notes that the blend met an end that its faces do not tell.
    ///
    /// # Preconditions
    /// It closes as the faces tell.
    fn note_untold(self) {
        assert!(
            !self.closes(),
            "a blend that closes at every end asks for no end that its faces tell"
        );
        self.untold.set(true);
    }
}

/// The ball of the check of a range of an edge ([`check`]): its radius at a place of the range, and the lever of the
/// decisions that must not depend on a place, the largest size. A chamfer measured from its edge has a chord in place
/// of the ball.
///
/// Invariant: `course` is a size that varies, over the range of the curve it runs over, the share of the arc length
/// from its start; `width_on` is the edge of the range where the size is a width ([`BallSize::Width`]); `closes` holds
/// for a cross section that closes in a point where the faces become tangent ([`Ball::closes_where_tangent`]);
/// `failed` holds where an arc length did not converge. Established by [`Ball::of`] and [`Ball::sized_as`].
struct Ball<'a> {
    lever: f64,
    course: Option<(&'a Law, &'a Curve, (f64, f64))>,
    width_on: Option<EdgeRef<'a>>,
    chord: Option<EdgeChord>,
    closes: bool,
    failed: Cell<bool>,
}

impl<'a> Ball<'a> {
    /// The ball of one radius `radius` at every place, with its arc as the cross section.
    fn constant(radius: f64) -> Ball<'static> {
        Ball {
            lever: radius,
            course: None,
            width_on: None,
            chord: None,
            closes: true,
            failed: Cell::new(false),
        }
    }

    /// The same ball with the cross section of `section` along `edge`: a radius as it is, a width as the size whose
    /// radius the opening of the edge gives at each place.
    fn sized_as(self, section: &BlendSection, edge: EdgeRef<'a>) -> Ball<'a> {
        Ball {
            width_on: matches!(section.ball_size(), Some(BallSize::Width(_))).then_some(edge),
            closes: Self::closes_where_tangent(section),
            ..self
        }
    }

    /// The ball of the section `own` over the range of `edge`: its size at a place the course of the size of the ball
    /// at the share of the arc length there, the lever its largest size; a constant section is the ball of that size.
    /// A width gives the radius at a place by the opening of the edge there ([`BallSize::radius_of_width`]).
    fn of(own: &'a BlendSection, edge: EdgeRef<'a>) -> Ball<'a> {
        let size = own.ball_size();
        Ball {
            lever: own.max_size(),
            course: size
                .map(BallSize::law)
                .filter(|law| !law.is_constant())
                .map(|law| (law, edge.curve(), (edge.t0(), edge.t1()))),
            width_on: matches!(size, Some(BallSize::Width(_))).then_some(edge),
            chord: own.edge_chord(),
            closes: Self::closes_where_tangent(own),
            failed: Cell::new(false),
        }
    }

    /// Whether both contact points of the cross section `section` come together where the faces become tangent, also
    /// where these lack a small angle there: the arc of a ball of a given radius. Any other cross section takes its
    /// shape from the directions or the curvatures of both faces. A curvature-continuous one closes at such an end as
    /// well ([`BlendSection::closes_in_a_point`]), but with both contacts on the faces as they are, so that it closes
    /// only where they become tangent themselves.
    ///
    /// # Cost
    /// O(1).
    fn closes_where_tangent(section: &BlendSection) -> bool {
        section.is_ball_arc() && section.shrinks_where_tangent()
    }

    /// The side the cross section opens to at the parameter t of `e`, whose opening there is `opening` ([`side_at`]). A
    /// chord measured from the edge opens to the side of the edge wherever that opens: its contact points lie at their
    /// lengths from the edge, each on its support, however little the supports turn there.
    ///
    /// # Cost
    /// That of [`side_at`]; O(1) for a chord measured from the edge.
    fn side(&self, e: EdgeRef<'_>, t: f64, opening: (bool, f64)) -> Option<Side> {
        let Some(chord) = self.chord else {
            return side_at(e, t, self.at(t), opening);
        };
        let (convex, angle) = opening;
        Some(Side {
            convex,
            width: chord.width_at(angle).unwrap_or(f64::INFINITY),
        })
    }

    /// The radius of the ball at the parameter t of the edge: the size there, or for a width the radius of the ball
    /// whose contact points lie that far apart on the planes of the faces at the edge there, infinite where the edge is
    /// smooth. Where the arc length there does not converge, the lever as the size, and the ball has failed
    /// ([`Ball::failed`]).
    ///
    /// # Cost
    /// O(1) for a constant ball; one arc length otherwise; for a width the opening of the edge.
    fn at(&self, t: f64) -> f64 {
        let size = self.size_at(t);
        match self.width_on {
            None => size,
            Some(edge) => {
                let angle = edge.opening(t).abs();
                match classify(angle, ANGULAR_RESOLUTION) {
                    Comparison::Greater => BallSize::radius_of_width(size, angle),
                    Comparison::Less | Comparison::Within => f64::INFINITY,
                }
            }
        }
    }

    /// The size of the ball at the parameter t of the edge as the section gives it, a radius or a width: its course at
    /// the share of the arc length there, the lever for a constant ball. Where the arc length there does not converge,
    /// the lever, and the ball has failed ([`Ball::failed`]).
    ///
    /// # Cost
    /// O(1) for a constant ball; one arc length otherwise.
    fn size_at(&self, t: f64) -> f64 {
        match self.course {
            None => self.lever,
            Some((law, curve, (t0, t1))) => match curve.length_share(t0, t1, t) {
                Ok(share) => law.at(share),
                Err(_) => {
                    self.failed.set(true);
                    self.lever
                }
            },
        }
    }

    /// The arc of the cross section of the ball at the parameter t of `e`, between its contact points on the planes
    /// of the faces there, by which the faces open for it: the turn of the faces times the radius ([`Ball::at`]), 0
    /// where they are tangent. For a width, whose radius grows without bound where the faces become tangent, the arc
    /// of the ball whose contact points lie that far apart ([`BallSize::arc_of_width`]), which tends to the width
    /// there: such a ball keeps its band and does not close.
    ///
    /// # Preconditions
    /// `e` is the edge of the ball where its size is a width.
    ///
    /// # Cost
    /// That of [`Ball::at`].
    fn arc(&self, e: EdgeRef<'_>, t: f64) -> f64 {
        let turn = e.opening(t).abs();
        match self.width_on {
            None => turn * self.at(t),
            Some(edge) => {
                assert!(
                    edge.id() == e.id(),
                    "the arc of the ball of a width is asked along its edge"
                );
                BallSize::arc_of_width(self.size_at(t), turn)
            }
        }
    }
}

/// The chains of the blend, from the given ones: every edge checked, split at the places where the blend runs out
/// inside it, continued along the tangential edges that `propagate` admits, closed as `rule` says where its faces are
/// tangent within the tolerance of the edge only, and united where chains continue each other ([`chains_with`] without
/// own sections known before).
///
/// # Errors
/// As for [`chains_with`].
pub(super) fn chains(
    world: &mut World,
    body: BodyId,
    specs: &[BlendChainSpec],
    propagate: (impl Fn(EdgeId) -> bool, f64),
    rule: TangentRule<'_>,
    splits: &mut Vec<EdgePieces>,
) -> Result<Vec<Chain>, BlendError> {
    chains_with(world, body, specs, &BTreeMap::new(), propagate, rule, splits)
}

/// The chains of the blend, from the given ones: every edge checked, split at the places where the blend runs out
/// inside it, continued along the tangential edges that `propagate` admits, and united where chains continue each
/// other.
///
/// A given edge is split at every place where the blend runs out inside it, and each piece is blended as given. An
/// edge that propagation admits is split there too: the chain runs along it up to the place nearest to the vertex
/// where it continues the chain and runs out; the pieces beyond are rounded where a blend can be built on them, and
/// the propagation goes on from the far end of the edge.
///
/// Where a spec has courses ([`SectionCourses`]), the edges are first checked, grown and linked with the largest size
/// of the spec as the lever of every decision and without the test of the minimum size, which needs the value of a
/// place. The edges of the body that the links of its edges join, through the pieces of one edge as well, are its runs
/// ([`Run`]); its controls are placed on them, every edge is split at a control place inside it, and each edge takes the
/// courses over it as its own section ([`Run::section_of`]). Then every edge is checked again with its own section:
/// the minimum size against its smallest value, the opening against its largest, and the side of the ball at a place
/// with the ball of that place; places where the blend runs out are split as before.
///
/// # Parameters
/// - `world`: the world of the body; the edges of the blend are split in it.
/// - `body`: the body whose edges are blended.
/// - `specs`: the chains as the caller gives them: their edges, cross sections, courses and whether unblendable edges
///   are passed over.
/// - `known`: the own sections of edges an earlier round defined, which the edges keep instead of those of their spec;
///   an edge propagation reaches from such an edge is not admitted.
/// - `propagate`: whether a chain continues along the given tangential edge, and the largest kink at a vertex over
///   which an edge is tangential, in radians ([`crate::blend::Propagation::kink`]).
/// - `splits`: receives the splits of edges in the order they happened, also where phase A fails afterwards; the
///   errors and the chains name the pieces.
///
/// # Preconditions
/// Every edge belongs to `body`, and an edge given in two chains has the same cross section and courses in both.
///
/// # Errors
/// [`BlendError::LaminarEdge`], [`BlendError::SlitEdge`] and [`BlendError::SmoothEdge`] for an edge of a chain
/// without `skip_unblendable`; [`BlendError::TooSmall`]; [`BlendError::ChainConflict`] where chains of different
/// cross sections or courses continue each other; [`BlendUnsupported::RunOut`] for an edge whose opening becomes smooth
/// inside it without changing its sign, or over more than the sample at an end ([`check`]), and for a control value of
/// zero; [`BlendError::CannotRunOut`] for a cross section that does not shrink where the blend runs out;
/// that of a chamfer whose chord at its angle misses a face somewhere along a given edge
/// ([`Chosen::refused_by_its_angle`]);
/// [`BlendError::ControlOffRun`], [`BlendError::ControlsCoincide`] and [`BlendError::CourseWithoutLength`] for the
/// controls of a course.
///
/// # Cost
/// Per edge [`CONVEXITY_SAMPLES`] + 1 openings, per place where the blend runs out inside it a root search on the
/// opening, one split and the openings of the pieces; per vertex of a chain the openings and tangents of its edges.
/// With courses, per edge of a run an arc length, per control the search of its place and a split, and the check of
/// every edge again, with an arc length per place of its ball.
pub(super) fn chains_with(
    world: &mut World,
    body: BodyId,
    specs: &[BlendChainSpec],
    known: &BTreeMap<EdgeId, Arc<BlendSection>>,
    propagate: (impl Fn(EdgeId) -> bool, f64),
    rule: TangentRule<'_>,
    splits: &mut Vec<EdgePieces>,
) -> Result<Vec<Chain>, BlendError> {
    let Defined { edges, refused, .. } = defined(world, body, specs, known, propagate, rule, splits)?;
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

/// The edges of the blend as phase A chooses them, before [`links`] joins them into chains.
///
/// Invariant: every edge is an edge of the world [`defined`] split; every vertex of `controls` is a vertex of a chosen
/// edge with courses. Established by [`defined`].
struct Defined {
    /// The chosen edges, each with its own section.
    edges: BTreeMap<EdgeId, Chosen>,
    /// The ends of chosen edges where propagation was refused, with the reason.
    refused: BTreeMap<End, BlendError>,
    /// The vertices at control places with the controls placed there.
    controls: BTreeMap<VertexId, Vec<ControlRef>>,
}

/// The chosen edges of [`chains_with`], from the same arguments, without the links between them.
///
/// # Errors
/// Those of [`chains_with`] but [`BlendError::ChainConflict`] between chains that are not one group of courses.
///
/// # Cost
/// That of [`chains_with`] without its links and its order.
fn defined(
    world: &mut World,
    body: BodyId,
    specs: &[BlendChainSpec],
    known: &BTreeMap<EdgeId, Arc<BlendSection>>,
    propagate: (impl Fn(EdgeId) -> bool, f64),
    rule: TangentRule<'_>,
    splits: &mut Vec<EdgePieces>,
) -> Result<Defined, BlendError> {
    let input = world.clone();
    let mut edges: BTreeMap<EdgeId, Chosen> = BTreeMap::new();
    let mut rank = 0;
    for (k, spec) in specs.iter().enumerate() {
        let courses = Arc::new(spec.courses.clone());
        let radius = spec.edges.iter().filter_map(|e| known.get(e)).fold(
            spec.courses.largest_size(&spec.section),
            |most, own| {
                larger_exact(
                    most,
                    own.max_size(),
                    "sizes as given, the largest of which; a tie changes nothing",
                )
            },
        );
        for &edge in &spec.edges {
            assert!(
                world.edge(edge).lanes().all(|l| l.face().body().id() == body),
                "the edges of a blend belong to its body"
            );
            let given = edges.get(&edge).and_then(|known| known.given).unwrap_or(rank);
            rank += 1;
            let own = known.get(&edge);
            let chosen = Chosen {
                section: spec.section.clone(),
                courses: courses.clone(),
                spec: k,
                own: own.cloned().unwrap_or_else(|| spec.section.clone()),
                placed: spec.courses.is_constant() || own.is_some(),
                radius,
                opening: Opening {
                    run_outs: [None, None],
                    convex: false,
                    band: None,
                },
                given: Some(given),
                along: true,
            };
            if let Some(known) = edges.get(&edge) {
                assert!(
                    known.section == spec.section && known.courses == courses,
                    "an edge given in two chains has the same cross section and courses in both"
                );
            }
            // The edge, or the pieces it splits into where the blend runs out inside it; a piece is checked again,
            // since its own samples may find a place that those of the edge passed.
            let found = checked_pieces(world, edge, chosen, rule, splits, |error| {
                matches!(
                    error,
                    BlendError::LaminarEdge(_) | BlendError::SlitEdge(_) | BlendError::SmoothEdge(_)
                ) && spec.skip_unblendable
            })?;
            for (piece, chosen) in &found {
                if let Some(refusal) = chosen.refused_by_its_angle(world, *piece) {
                    return Err(refusal);
                }
            }
            edges.extend(found);
        }
    }
    let refused = grow(world, &mut edges, propagate, rule, splits);
    let mut controls = BTreeMap::new();
    if specs.iter().any(|s| !s.courses.is_constant()) {
        controls = place_courses(&input, world, specs, &mut edges, splits)?;
        check_placed_courses(world, &mut edges, rule, splits)?;
    }
    Ok(Defined {
        edges,
        refused,
        controls,
    })
}

/// The places of the courses of `specs` on the edges of `body` that a blend of them would round
/// ([`crate::OperationsWorld::course_markers`]): phase A on a copy of `world`, then every vertex of an edge with courses
/// once, with the size of its section there and the controls placed there.
///
/// # Errors
/// Those of [`chains_with`] but [`BlendError::ChainConflict`] between chains that are not one group of courses.
///
/// # Cost
/// That of phase A on a copy of the world, which is O(1) until written; per vertex of an edge with courses one value
/// of its law.
pub(super) fn course_markers(
    world: &World,
    body: BodyId,
    specs: &[BlendChainSpec],
    propagate: (impl Fn(EdgeId) -> bool, f64),
    rule: TangentRule<'_>,
) -> Result<Vec<CourseMarker>, BlendError> {
    let input = world;
    let mut world = world.clone();
    let Defined { edges, controls, .. } = defined(
        &mut world,
        body,
        specs,
        &BTreeMap::new(),
        propagate,
        rule,
        &mut Vec::new(),
    )?;
    let mut markers: BTreeMap<VertexId, CourseMarker> = BTreeMap::new();
    for (&e, chosen) in edges.iter().filter(|(_, c)| !c.courses.is_constant()) {
        let edge = world.edge(e);
        for (vertex, at_end) in [(edge.start(), false), (edge.end(), true)] {
            let Some(vertex) = vertex else { continue };
            markers.entry(vertex.id()).or_insert_with(|| CourseMarker {
                spec: chosen.spec,
                point: vertex.point(),
                vertex: input.vertices().try_get(vertex.id()).map(|_| vertex.id()),
                size: chosen.radius_at(at_end),
                rho: chosen.rho_at(at_end),
                controls: controls.get(&vertex.id()).cloned().unwrap_or_default(),
            });
        }
    }
    Ok(markers.into_values().collect())
}

/// The edge `edge` checked with `chosen` ([`check_for`]), or the pieces it splits into where the blend runs out inside
/// it, each checked again and taking the part of the own section over it: the pieces that open, with their openings.
/// An error for which `pass` holds drops the edge.
///
/// # Errors
/// That of the check of the edge or a piece, unless `pass` holds for it; [`BlendError::CourseWithoutLength`] for the
/// part of a course over a piece; [`BlendUnsupported::RunOut`] for a piece whose placed course varies and whose
/// supports become tangent at an end ([`RunOut::Tangent`]), where the plane of the cross section is the limit of the
/// planes beside it, which the blend surface does not build.
///
/// # Cost
/// That of [`check`] per piece, one split per place where the blend runs out, four arc lengths per piece of a course
/// that varies.
fn checked_pieces(
    world: &mut World,
    edge: EdgeId,
    chosen: Chosen,
    rule: TangentRule<'_>,
    splits: &mut Vec<EdgePieces>,
    pass: impl Fn(&BlendError) -> bool,
) -> Result<Vec<(EdgeId, Chosen)>, BlendError> {
    let mut found = Vec::new();
    let mut pending = vec![(edge, chosen)];
    while let Some((e, chosen)) = pending.pop() {
        let x = world.edge(e);
        let range = (x.t0(), x.t1());
        let checked = chosen.checked(world, e, range, rule);
        match checked {
            Ok(Checked::Opens(opening)) => {
                let varies = chosen.placed && !chosen.own.is_constant();
                if varies && opening.run_outs.contains(&Some(RunOut::Tangent)) {
                    return Err(BlendError::Unsupported(BlendUnsupported::RunOut(e)));
                }
                found.push((e, Chosen { opening, ..chosen }));
            }
            Ok(Checked::RunsOutAt { places, open }) => {
                let pieces = split_at(world, e, &places);
                let mut parts = Vec::new();
                for (&piece, &opens) in pieces.pieces.iter().zip(&open) {
                    if !opens {
                        continue;
                    }
                    let p = world.edge(piece);
                    let own = part_of((p.curve(), None), &chosen.own, piece, range, (p.t0(), p.t1()))?;
                    parts.push((piece, Chosen { own, ..chosen.clone() }));
                }
                pending.extend(parts.into_iter().rev());
                splits.push(pieces);
            }
            Err(error) if pass(&error) => {}
            Err(error) => return Err(error),
        }
    }
    Ok(found)
}

/// The part of the section `own` over the range `whole` of the curve `curve` of the edge `edge` that a blend over the
/// range `part` takes: every course restricted to the shares of the arc length over `whole` at the ends of `part`
/// ([`Curve::length_share_continued`], [`BlendSection::restricted`]), which lie below 0 and above 1 where the part
/// reaches beyond the edge, along `continuation` where the data of the curve end there; `own` itself where it is
/// constant or the part is the whole.
///
/// # Errors
/// [`BlendError::CourseWithoutLength`] for `edge` where the curve ends before an end of the part or an arc length does
/// not converge.
///
/// # Cost
/// O(1) for a constant section and for the whole; otherwise two arc lengths per end of the part inside the range, and
/// per end beyond the data of the curve a piece of its continuation.
fn part_of(
    (curve, continuation): (&Curve, Option<&dyn Continuation>),
    own: &Arc<BlendSection>,
    edge: EdgeId,
    whole: (f64, f64),
    part: (f64, f64),
) -> Result<Arc<BlendSection>, BlendError> {
    if own.is_constant() || equal_exact(&part, &whole, "parameters of one curve, as split or as given") {
        return Ok(own.clone());
    }
    let share = |t: f64| {
        curve
            .length_share_continued(continuation, whole, t)
            .ok_or(BlendError::CourseWithoutLength(edge))
    };
    Ok(BlendSection::restricted(own, share(part.0)?, share(part.1)?))
}

/// A run of a group of specs with the places of its courses on it: those of the size, then those of the rho.
type PlacedRun = (Run, [Vec<Placed>; 2]);

/// The courses of the specs placed on their runs (see [`chains_with`]): the specs of one cross section and one course
/// are one group, as a caller that gives the edges of one set in specs of their own gives them; the runs of each group
/// from the links of its edges, through the pieces of one edge of `input` as well; its controls placed on them, the
/// places of the size first and those of the rho at them where they are one; every chosen piece split at the control
/// places inside it; and every chosen edge of a run given the section of the courses over it, `placed`.
///
/// # Errors
/// [`BlendError::ChainConflict`] from the links; [`BlendError::ControlOffRun`] for a control on no run of its group,
/// named by the first spec of the group;
/// [`BlendError::ControlsCoincide`], [`BlendError::CourseWithoutLength`] and [`BlendUnsupported::RunOut`] for a
/// control value of zero ([`course::places_on`]).
///
/// # Cost
/// The links of the edges and two lineages of the splits; per run an arc length per edge, per control the search of
/// its place, per edge with control places inside it one split, and per piece two arc lengths.
fn place_courses(
    input: &World,
    world: &mut World,
    specs: &[BlendChainSpec],
    edges: &mut BTreeMap<EdgeId, Chosen>,
    splits: &mut Vec<EdgePieces>,
) -> Result<BTreeMap<VertexId, Vec<ControlRef>>, BlendError> {
    let links = links(world, edges)?;
    let lineage = Lineage::new(input, world, splits);
    let root = |e: EdgeId| lineage.edge(e).unwrap_or(e);
    // The groups of specs with courses, each by its first spec.
    let mut groups: BTreeMap<usize, BTreeSet<usize>> = BTreeMap::new();
    for (k, spec) in specs.iter().enumerate().filter(|(_, s)| !s.courses.is_constant()) {
        let first = groups
            .keys()
            .copied()
            .find(|&g| specs[g].section == spec.section && specs[g].courses == spec.courses)
            .unwrap_or(k);
        groups.entry(first).or_default().insert(k);
    }
    // Per group, its runs, each with the places of both courses.
    let mut courses: Vec<(usize, Vec<PlacedRun>)> = Vec::new();
    for (&k, group) in &groups {
        let spec = &specs[k];
        let mine: BTreeSet<EdgeId> = edges
            .iter()
            .filter(|(_, c)| group.contains(&c.spec))
            .map(|(&e, _)| e)
            .collect();
        let mut found = [BTreeSet::new(), BTreeSet::new()];
        let mut runs = Vec::new();
        for run in runs_of(input, world, &mine, &links, &root)? {
            // The vertices of the run, and those where phase A split its edges, are anchors of the control places.
            let mut anchors = run.vertices(input);
            for &(e, _) in run.edges() {
                anchors.extend(split_vertices(input, world, &lineage, &run, e)?);
            }
            let refs = |course| move |index| ControlRef { spec: k, course, index };
            let size = places_on(
                input,
                &run,
                &spec.courses.size,
                (refs(CourseKind::Size), &anchors),
                &mut found[0],
            )?;
            anchors.extend(size.iter().map(|p| p.place));
            let rho = places_on(
                input,
                &run,
                &spec.courses.rho,
                (refs(CourseKind::Rho), &anchors),
                &mut found[1],
            )?;
            runs.push((run, [size, rho]));
        }
        for (course, controls, found) in [
            (CourseKind::Size, &spec.courses.size, &found[0]),
            (CourseKind::Rho, &spec.courses.rho, &found[1]),
        ] {
            if let Some(index) = (0..controls.len()).find(|i| !found.contains(i)) {
                return Err(BlendError::ControlOffRun(ControlRef { spec: k, course, index }));
            }
        }
        courses.push((k, runs));
    }
    // Every chosen piece split at the control places inside it; the vertices there at the arc length of their place.
    let mut at_control: BTreeMap<VertexId, f64> = BTreeMap::new();
    for (_, runs) in &courses {
        let mut inside: BTreeMap<EdgeId, Vec<(f64, f64)>> = BTreeMap::new();
        for p in runs.iter().flat_map(|(_, placed)| placed.iter().flatten()) {
            if let Some(t) = p.place.inside {
                inside.entry(p.place.edge).or_default().push((t, p.place.s));
            }
        }
        for (e, mut places) in inside {
            places.sort_by(|a, b| compare_exact(a.0, b.0, "parameters of places of one curve, apart or one"));
            places.dedup_by(|a, b| equal_exact(&a.1, &b.1, "the arc length of an anchor a place took"));
            for piece in lineage.pieces(world, e) {
                if edges.contains_key(&piece) {
                    split_at_controls(world, edges, splits, (piece, &places), &mut at_control);
                }
            }
        }
    }
    let lineage = Lineage::new(input, world, splits);
    // The controls at their vertices: a place at a vertex at that vertex, one inside an edge at the vertex its split
    // made, which carries the arc length of the place.
    let mut controls: BTreeMap<VertexId, Vec<ControlRef>> = BTreeMap::new();
    for (k, runs) in &courses {
        for (_, placed) in runs {
            for (course, places) in [CourseKind::Size, CourseKind::Rho].into_iter().zip(placed) {
                for p in places {
                    let at = p.place.vertex.or_else(|| {
                        at_control
                            .iter()
                            .find(|(_, s)| equal_exact(*s, &p.place.s, "the arc length a split took from its place"))
                            .map(|(&v, _)| v)
                    });
                    if let Some(v) = at {
                        controls.entry(v).or_default().push(ControlRef {
                            spec: *k,
                            course,
                            index: p.index,
                        });
                    }
                }
            }
        }
    }
    for (k, runs) in &courses {
        let spec = &specs[*k];
        let group = &groups[k];
        for (run, [size, rho]) in runs {
            let values = |p: &Vec<Placed>| p.iter().map(|c| (c.place.s, c.value)).collect::<Vec<(f64, f64)>>();
            let transition = spec.courses.transition;
            let (size, rho) = (
                run.course(&values(size), transition),
                run.course(&values(rho), transition),
            );
            for &(e, along) in run.edges() {
                let edge = input.edge(e);
                for piece in lineage.pieces(world, e) {
                    let Some(chosen) = edges.get(&piece).filter(|c| group.contains(&c.spec)) else {
                        continue;
                    };
                    let x = world.edge(piece);
                    let s = |vertex: Option<VertexRef<'_>>, t: f64| -> Result<f64, BlendError> {
                        if let Some(&s) = vertex.and_then(|v| at_control.get(&v.id())) {
                            return Ok(s);
                        }
                        let share = edge
                            .curve()
                            .length_share(edge.t0(), edge.t1(), t)
                            .map_err(|_| BlendError::CourseWithoutLength(e))?;
                        Ok(run.arc_length_at(e, share))
                    };
                    let ends = (s(x.start(), x.t0())?, s(x.end(), x.t1())?);
                    let own = run.section_of(&chosen.section, (size.as_ref(), rho.as_ref()), ends, along);
                    edges.insert(
                        piece,
                        Chosen {
                            own,
                            placed: true,
                            ..chosen.clone()
                        },
                    );
                }
            }
        }
    }
    Ok(controls)
}

/// The vertices where phase A split the edge `e` of `input`, an edge of `run`, as places on the run: the ends of its
/// pieces in `world` inside it.
///
/// # Errors
/// [`BlendError::CourseWithoutLength`] where the arc length of the edge does not converge.
///
/// # Cost
/// Per piece two arc lengths.
fn split_vertices(
    input: &World,
    world: &World,
    lineage: &Lineage,
    run: &Run,
    e: EdgeId,
) -> Result<Vec<RunPlace>, BlendError> {
    let edge = input.edge(e);
    let pieces = lineage.pieces(world, e);
    let mut places = Vec::new();
    for &piece in pieces.iter().skip(1) {
        let x = world.edge(piece);
        let Some(vertex) = x.start() else { continue };
        let share = edge
            .curve()
            .length_share(edge.t0(), edge.t1(), x.t0())
            .map_err(|_| BlendError::CourseWithoutLength(e))?;
        places.push(RunPlace {
            s: run.arc_length_at(e, share),
            edge: e,
            inside: None,
            vertex: Some(vertex.id()),
            tol: x.largest_tolerance(),
        });
    }
    Ok(places)
}

/// The runs of the edges `mine` of one spec: the edges of `input` they are or are pieces of (`root`), joined where the
/// links join two of their pieces at a vertex of `input`, each in order with its direction along the run; a run closes
/// where its links lead around, also a closed edge whose links lead from its end into its start at its vertex, and a
/// ring edge alone is closed. The links do not pass a place where the blend runs out and an edge that is not blended:
/// a run ends there, and the pieces of one edge split where the blend runs out inside it stay on one run.
///
/// # Errors
/// [`BlendError::CourseWithoutLength`] for an edge without an arc length ([`Run::new`]).
///
/// # Cost
/// O(edges · log edges) and an arc length per edge.
fn runs_of(
    input: &World,
    world: &World,
    mine: &BTreeSet<EdgeId>,
    links: &BTreeMap<End, End>,
    root: &impl Fn(EdgeId) -> EdgeId,
) -> Result<Vec<Run>, BlendError> {
    // Per end of an edge of the input, the end of the edge of the input it goes on into; a closed edge that goes on
    // into itself at its vertex, from its end into its start.
    let mut next: BTreeMap<End, End> = BTreeMap::new();
    // The end of a piece at the same end of its edge of the input, where the piece reaches it: the pieces run in the
    // direction of their edge, so the end of a piece is the end of its edge and its start the start of its edge.
    let end_of = |piece: EdgeId, at_end: bool| -> Option<End> {
        let r = root(piece);
        let (x, e) = (world.edge(piece), input.edge(r));
        let (v, w) = match at_end {
            true => (x.end(), e.end()),
            false => (x.start(), e.start()),
        };
        (v?.id() == w?.id()).then_some((r, at_end))
    };
    for (&a, &b) in links {
        if !mine.contains(&a.0) || !mine.contains(&b.0) {
            continue;
        }
        if let (Some(from), Some(to)) = (end_of(a.0, a.1), end_of(b.0, b.1)) {
            next.insert(from, to);
        }
    }
    let roots: BTreeSet<EdgeId> = mine.iter().map(|&e| root(e)).collect();
    let mut done: BTreeSet<EdgeId> = BTreeSet::new();
    let mut runs = Vec::new();
    for &first in &roots {
        if done.contains(&first) {
            continue;
        }
        // Back to the free end of the run, or around it once.
        let mut start: End = (first, false);
        let mut closed = false;
        while let Some(&(e, at_end)) = next.get(&start) {
            if e == first {
                closed = true;
                break;
            }
            start = (e, !at_end);
        }
        // From the free end on: an edge whose free end is its start runs along the run, and leaves it at its end.
        let mut at: End = if closed { (first, true) } else { (start.0, !start.1) };
        let mut list = vec![at];
        done.insert(at.0);
        while let Some(&(e, at_end)) = next.get(&at) {
            if !done.insert(e) {
                break;
            }
            // Entered at its start, an edge runs along the run and leaves it at its end.
            at = (e, !at_end);
            list.push(at);
        }
        let ring = input.edge(first).is_ring();
        runs.push(Run::new(input, list, closed || ring)?);
    }
    Ok(runs)
}

/// The chosen piece `piece` split at the control places `places` inside it, each a parameter of its curve with its arc
/// length along the run, ascending: the pieces chosen as it was, the first with the run-out of its start and the last
/// with that of its end; the vertex at each place into `at_control` with its arc length. A ring becomes closed at its
/// first place. Places that are not inside the piece, or not apart from its ends ([`Place::apart_from`]), are passed
/// over.
///
/// # Cost
/// One vertex and one split per place.
fn split_at_controls(
    world: &mut World,
    edges: &mut BTreeMap<EdgeId, Chosen>,
    splits: &mut Vec<EdgePieces>,
    (piece, places): (EdgeId, &[(f64, f64)]),
    at_control: &mut BTreeMap<VertexId, f64>,
) {
    let x = world.edge(piece);
    let ring = x.is_ring();
    let largest = x.largest_tolerance();
    let ends = [Place::on(x, x.t0(), 0.0), Place::on(x, x.t1(), 0.0)];
    let inside: Vec<(Place, f64)> = places
        .iter()
        .filter(|&&(t, _)| {
            ring || (compare_exact(x.t0(), t, "parameters of one curve, as split and as found") == Ordering::Less
                && compare_exact(t, x.t1(), "parameters of one curve, as split and as found") == Ordering::Less)
        })
        .map(|&(t, s)| (Place::on(x, t, 0.0), s))
        .filter(|(place, _)| ring || ends.iter().all(|end| end.apart_from(place, largest)))
        .collect();
    if inside.is_empty() {
        return;
    }
    let chosen = edges.remove(&piece).expect("the piece is chosen");
    let at: Vec<Place> = inside.iter().map(|&(place, _)| place).collect();
    let pieces = split_at(world, piece, &at);
    let n = pieces.pieces.len();
    for (i, &p) in pieces.pieces.iter().enumerate() {
        // An open edge: the place i at the end of the piece i; a ring closed at its first place: at its start.
        let vertex = if ring {
            world.edge(p).start()
        } else {
            world.edge(p).end()
        };
        if let (Some(vertex), Some(&(_, s))) = (vertex, inside.get(i)) {
            at_control.insert(vertex.id(), s);
        }
        let [start, end] = chosen.opening.run_outs;
        let run_outs = match ring {
            true => [None, None],
            false => [if i == 0 { start } else { None }, if i + 1 == n { end } else { None }],
        };
        edges.insert(
            p,
            Chosen {
                opening: Opening {
                    run_outs,
                    convex: chosen.opening.convex,
                    band: None,
                },
                ..chosen.clone()
            },
        );
    }
    splits.push(pieces);
}

/// Every edge of a spec with courses checked again with its placed section (see [`chains_with`]): the minimum size
/// against its smallest value, the side at a sample with the ball of its place; split where the blend runs out inside
/// it.
///
/// # Errors
/// That of the check of an edge ([`checked_pieces`]).
///
/// # Cost
/// That of [`checked_pieces`] per edge.
fn check_placed_courses(
    world: &mut World,
    edges: &mut BTreeMap<EdgeId, Chosen>,
    rule: TangentRule<'_>,
    splits: &mut Vec<EdgePieces>,
) -> Result<(), BlendError> {
    let again: Vec<EdgeId> = edges
        .iter()
        .filter(|(_, c)| !c.courses.is_constant())
        .map(|(&e, _)| e)
        .collect();
    for e in again {
        let chosen = edges.remove(&e).expect("an edge of the map");
        let found = checked_pieces(world, e, chosen, rule, splits, |_| false)?;
        edges.extend(found);
    }
    Ok(())
}

/// [`chains`] on a copy of `world`, for tests whose blends run out inside no edge, so that the chains hold for `world`
/// itself.
///
/// # Preconditions
/// Phase A splits no edge.
#[cfg(test)]
pub(super) fn chains_of_whole_edges(
    world: &World,
    body: BodyId,
    specs: &[BlendChainSpec],
    propagate: (impl Fn(EdgeId) -> bool, f64),
) -> Result<Vec<Chain>, BlendError> {
    let mut splits = Vec::new();
    let chains = chains_as_told(&mut world.clone(), body, specs, propagate, &mut splits);
    assert!(splits.is_empty(), "the blend runs out inside no edge");
    chains
}

/// [`chains`] for a blend that closes as its faces tell ([`TangentEnds::Told`]).
#[cfg(test)]
pub(super) fn chains_as_told(
    world: &mut World,
    body: BodyId,
    specs: &[BlendChainSpec],
    propagate: (impl Fn(EdgeId) -> bool, f64),
    splits: &mut Vec<EdgePieces>,
) -> Result<Vec<Chain>, BlendError> {
    let untold = Cell::new(false);
    chains(
        world,
        body,
        specs,
        propagate,
        TangentRule::new(TangentEnds::Told, &untold),
        splits,
    )
}

/// [`check`] for the cross section `section`: where the supports become tangent along the edge, a section that does
/// not shrink there ([`BlendSection::shrinks_where_tangent`]) fails with [`BlendError::CannotRunOut`], at the end that
/// runs out, at the first place inside the range where the blend would run out, or else at the middle of the range. It
/// keeps the distance of its contact points and would lie on the supports there.
///
/// A section that shrinks runs out where one contact curve meets the edge. In a point where the supports are tangent
/// ([`RunOut::Tangent`]) it does so where its band closes in that point ([`BlendSection::closes_in_a_point`]). A
/// curvature-continuous band closes only where the supports open linearly or with the square of the way; one along
/// supports that open more slowly passes here and is refused with the same code when it is built. That of a conic is
/// made of sections solved from both supports, and is refused in a blend that closes at ends which they do not tell
/// ([`TangentEnds::Closed`]).
///
/// # Errors
/// Those of [`check`]; [`BlendUnsupported::RunOut`] for a tangent end of a section whose band closes in no point;
/// [`BlendError::CourseWithoutLength`] where the ball did not find its radius at a place ([`Ball::at`]).
fn check_for(
    section: &BlendSection,
    world: &World,
    edge: EdgeId,
    range: (f64, f64),
    ball: &Ball<'_>,
    smallest: Option<f64>,
    rule: TangentRule<'_>,
) -> Result<Checked, BlendError> {
    let result = check(world, edge, range, ball, smallest, rule);
    if ball.failed.get() {
        return Err(BlendError::CourseWithoutLength(edge));
    }
    if section.shrinks_where_tangent() {
        let untold_conic = rule.closes() && matches!(section.ball_curve(), Some(BallCurve::Conic { .. }));
        return match result {
            Ok(Checked::Opens(Opening { run_outs, .. }))
                if run_outs.contains(&Some(RunOut::Tangent)) && (!section.closes_in_a_point() || untold_conic) =>
            {
                Err(BlendError::Unsupported(BlendUnsupported::RunOut(edge)))
            }
            other => other,
        };
    }
    match result {
        Ok(Checked::Opens(Opening {
            run_outs: [Some(_), _], ..
        })) => Err(BlendError::CannotRunOut(edge, range.0)),
        Ok(Checked::Opens(Opening {
            run_outs: [_, Some(_)], ..
        })) => Err(BlendError::CannotRunOut(edge, range.1)),
        Ok(Checked::RunsOutAt { places, .. }) => Err(BlendError::CannotRunOut(edge, places[0].t)),
        Err(BlendError::Unsupported(BlendUnsupported::RunOut(_))) => {
            Err(BlendError::CannotRunOut(edge, (range.0 + range.1) / 2.0))
        }
        other => other,
    }
}

/// The checks of one edge over `range` of its parameter (the whole edge, or the part of it up to a place where the
/// blend runs out): two lanes that form no slit (in different faces, or in one face at two places of it, as the side
/// edge of a twisted sweep on both rims of its side face), the radius above its minimum size, and the opening along
/// it.
///
/// A piece of the blend reaches along its edge as far as the ball touches both supports each surely on its side of the
/// edge ([`side_at`]), sampled at [`CONVEXITY_SAMPLES`] places over the range. It ends where one of its contact curves
/// meets the edge:
///
/// - Where two open samples next to each other open to different sides, the faces are tangent between them, and both
///   contact curves meet the edge there: a root search on the opening ([`FaceAlgorithmsEdgeRef::opening`])
///   finds the place, where it changes its sign. Samples that do not open are admitted between two such samples.
/// - Where the sample at an end of the range does not open and the one next to it does, a contact curve meets the edge
///   between them, or at that end ([`meeting_near_end`]): inside the range at the place where it crosses the edge,
///   beyond which the stretch up to the end does not open; where the faces open to the other side at the end, at the
///   place between them where the opening changes its sign, as between two open samples; at the end where the faces
///   are tangent there and both contact points lie on their sides as far towards it as the cross section tells, or a
///   contact point lies on the edge within its tolerance there.
///
/// A place is no object of its own where it does not lie surely farther than the minimum size from an end of the
/// range or from the place before it: [`MIN_FEATURE_FACTOR`] times the largest tolerance there, of the edge and its
/// vertices and of the vertices the places become, whose tolerance encloses the cross section that closes there in a
/// point ([`Place::held`]). A place that near an end is that end, where the blend then runs out in a point, and the
/// part of the range beyond it does not count for the side: a place of both contact curves, or of one where the faces
/// are tangent at that end. A place that near the one before is that one. A ring opens to one side at every sample.
///
/// A place where one contact curve meets the edge has a cross section: one that no vertex holds as a point
/// ([`is_point`]) and that is too short for an edge of the model ([`is_end_edge`]) closes no band, and the blend has no
/// end there.
///
/// # Errors
/// [`BlendError::LaminarEdge`], [`BlendError::SlitEdge`]; [`BlendError::SmoothEdge`] for an edge stored as smooth or
/// without opening at every sample; [`BlendError::TooSmall`] for a radius not surely above the minimum size;
/// [`BlendUnsupported::RunOut`] where the ball leaves its sides inside the range without the opening changing its sign
/// (the faces touch and part again, or a contact curve crosses the edge and back) or over more than the sample at an
/// end, where a ring does not open to one side at every sample, where no sample opens beyond the places near the ends,
/// where a contact curve alone meets the edge not surely farther than the minimum size from an end where the faces
/// open, or with a cross section that is neither a point nor long enough for an edge, and where the ball beside the end
/// is not found.
///
/// # Cost
/// [`CONVEXITY_SAMPLES`] openings and the curvatures of both supports across the edge there, and a cross section of the
/// ball at each sample where the band is narrow enough for a contact curve to meet the edge ([`side_at`]); per place a
/// root search by bisection down to the parameter resolution, about 50 openings, or about 50 cross sections where one
/// contact curve crosses the edge.
fn check(
    world: &World,
    edge: EdgeId,
    range: (f64, f64),
    ball: &Ball<'_>,
    smallest: Option<f64>,
    rule: TangentRule<'_>,
) -> Result<Checked, BlendError> {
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
    if let Some(smallest) = smallest {
        match compare_with_tolerance(smallest, MIN_FEATURE_FACTOR * largest, largest) {
            Comparison::Less | Comparison::Within => return Err(BlendError::TooSmall(edge)),
            Comparison::Greater => {}
        }
    }
    let unsupported = || BlendError::Unsupported(BlendUnsupported::RunOut(edge));
    let mut openings: Vec<(f64, Option<(bool, f64)>)> = part_bounds(range.0, range.1, CONVEXITY_SAMPLES - 1)
        .map(|t| (t, opening(e, t, ball.lever)))
        .collect();
    if openings.iter().all(|&(_, opens)| opens.is_none()) {
        return Err(BlendError::SmoothEdge(edge));
    }
    let n = openings.len();
    if !e.is_ring() {
        for (end, next) in [(0, 1), (n - 1, n - 2)] {
            openings[end].1 = opening_at_end(e, openings[end], openings[next].1, ball, rule);
        }
    }
    let sides: Vec<Option<Side>> = openings
        .iter()
        .map(|&(t, opens)| opens.and_then(|o| ball.side(e, t, o)))
        .collect();
    let samples: Vec<(f64, Option<bool>)> = openings
        .iter()
        .zip(&sides)
        .map(|(&(t, _), side)| (t, side.map(|s| s.convex)))
        .collect();
    // A ring has no ends: a place on it would open it into an edge that runs out at both ends, which is not built.
    if e.is_ring() {
        let side = samples[0].1;
        return match side {
            Some(convex) if samples.iter().all(|&(_, s)| s == side) => Ok(Checked::Opens(Opening {
                convex,
                run_outs: [None, None],
                band: None,
            })),
            _ => Err(unsupported()),
        };
    }
    let open: Vec<usize> = (0..n).filter(|&i| samples[i].1.is_some()).collect();
    // Not open over more than the sample at an end: the band has no width beyond that end.
    if open.is_empty() || open[0] > 1 || open[open.len() - 1] + 2 < n {
        return Err(unsupported());
    }
    // The pairs of open samples next to each other, with only samples that do not open between them.
    let mut crossings = Vec::new();
    for pair in open.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        if samples[a].1 != samples[b].1 {
            crossings.push((a, b));
        } else if b > a + 1 {
            // Between two samples opening to one side the ball leaves its sides: the faces touch and part again, or a
            // contact curve crosses the edge and back.
            return Err(unsupported());
        }
    }
    let signed = |t: f64| (e.opening(t), 0.0);
    let apart = |p: &Place, q: &Place| p.apart_from(q, largest);
    let ends = [Place::on(e, range.0, 0.0), Place::on(e, range.1, 0.0)];
    let mut runs_out: [Option<RunOut>; 2] = [None, None];
    // Per end, the place inside the range where a contact curve alone crosses the edge, beyond which the stretch up
    // to that end does not open.
    let mut alone: [Option<Place>; 2] = [None, None];
    for (k, (end, next)) in [(0, 1), (n - 1, n - 2)].into_iter().enumerate() {
        // An end that opens, with a cross section not surely longer than the minimum size: that cross section is a
        // point, the band closes in the vertex.
        if let Some(side) = sides[end] {
            if is_point(e, side.width) {
                runs_out[k] = Some(RunOut::Point);
            }
            continue;
        }
        let Some(convex) = samples[next].1 else {
            continue;
        };
        match meeting_near_end(e, openings[end], (samples[next].0, convex), ball, rule)? {
            Meeting::AtEnd(how) => runs_out[k] = Some(how),
            Meeting::Inside { t, width, tangent } => {
                let place = Place::where_one_meets(e, t, width);
                if apart(&ends[k], &place) {
                    // The cross section that closes the band there has to be a point or an edge of the model.
                    if !is_point(e, width) && !is_end_edge(e, width) {
                        return Err(unsupported());
                    }
                    alone[k] = Some(place);
                } else if tangent {
                    // Within the minimum size of the end the place is that end: where the faces are tangent there,
                    // both contact curves meet the edge there and the band closes in the point.
                    runs_out[k] = Some(RunOut::Tangent);
                } else {
                    // Where they open there, the cross section at the end does not hold the contact point on its side.
                    return Err(unsupported());
                }
            }
            Meeting::Turns(t) => {
                // Both contact curves meet the edge where the faces are tangent; the stretch beyond up to the end does
                // not open. Within the minimum size of the end that place is the end, where the blend runs out in a
                // point.
                let place = Place::on(e, t, 0.0);
                if apart(&ends[k], &place) {
                    alone[k] = Some(place);
                } else {
                    runs_out[k] = Some(RunOut::Tangent);
                }
            }
        }
    }
    // The places of both contact curves in the order of the curve, each with the open samples on both sides of it.
    let mut kept: Vec<(Place, usize, usize)> = Vec::with_capacity(crossings.len());
    // The samples that count for the side where no place stays: those between the places that are the ends.
    let (mut from, mut to) = (0, n - 1);
    for (a, b) in crossings {
        // The derivative is not known: the search bisects, and the place is the change of the sign of the opening.
        let place = Place::on(
            e,
            Roots::find_in(signed, samples[a].0, samples[b].0, 0.0).expect("the opening between two faces is finite"),
            0.0,
        );
        let before = kept.last().map(|last| last.0).or(alone[0]);
        match before {
            Some(last) if !apart(&last, &place) => {}
            Some(_) => kept.push((place, a, b)),
            None if !apart(&ends[0], &place) => {
                from = b;
                runs_out[0] = Some(RunOut::Tangent);
            }
            None => kept.push((place, a, b)),
        }
    }
    while let Some(&(last, a, _)) = kept.last()
        && !apart(&last, &alone[1].unwrap_or(ends[1]))
    {
        to = a;
        if alone[1].is_none() {
            runs_out[1] = Some(RunOut::Tangent);
        }
        kept.pop();
    }
    if !kept.is_empty() || alone.iter().any(Option::is_some) {
        let mut places: Vec<Place> = alone[0].into_iter().collect();
        places.extend(kept.into_iter().map(|(place, ..)| place));
        places.extend(alone[1]);
        let mut open = vec![true; places.len() + 1];
        open[0] = alone[0].is_none();
        open[places.len()] = alone[1].is_none();
        return Ok(Checked::RunsOutAt { places, open });
    }
    let Some(convex) = (from..=to).find_map(|i| samples[i].1) else {
        return Err(unsupported());
    };
    Ok(Checked::Opens(Opening {
        convex,
        run_outs: runs_out,
        band: None,
    }))
}

/// Where a contact curve of the ball meets the edge near an end of a range that does not open there
/// ([`meeting_near_end`]).
#[derive(Clone, Copy, Debug)]
enum Meeting {
    /// At the end itself, closing the band so.
    AtEnd(RunOut),
    /// Inside the range at the parameter `t`, where a contact curve alone crosses the edge and the cross section is
    /// `width` wide; `tangent` where the faces are tangent at the end, so that a place within the minimum size of the
    /// end is the end where the band closes.
    Inside { t: f64, width: f64, tangent: bool },
    /// Inside the range at this parameter, where the faces are tangent and the opening changes its sign: both contact
    /// curves meet the edge there.
    Turns(f64),
}

/// The opening of the edge `e` at an end of a range as the blend takes it: `end` is the sample there, the parameter and
/// the opening the ball finds ([`opening`]), and `beside` the opening at the sample next to it. Empty where the faces
/// are tangent there.
///
/// | The faces at the end open | The blend takes them as |
/// |---|---|
/// | nowhere beyond the tolerance of the edge | tangent |
/// | to the side of the sample next to it, or no other sample tells a side | open |
/// | to the other side, by a band that no vertex holds as a point ([`is_point`]) | open: they turn before the end |
/// | to the other side, by a band that is a point, in a blend that closes at tangent ends ([`TangentEnds::Closed`]) | tangent |
/// | the same in one that closes as the faces tell ([`TangentEnds::Told`]) | open, and `rule` notes the end |
///
/// The faces of an edge hold it within its tolerance, and at a corner of a face made to be tangent to its neighbour the
/// angle that is left between the two is of either sign. Where the band it opens is a point in the vertex, that sign
/// says nothing of the side on which the ball rolls: from there to the place where the faces turn no band is wider
/// than the vertex. Only a cross section that closes in a point where the faces are tangent can end so
/// ([`Ball::closes_where_tangent`]); for any other the end is as it is found.
///
/// # Cost
/// O(1); the opening at the end once more where the sides differ.
fn opening_at_end(
    e: EdgeRef<'_>,
    end: (f64, Option<(bool, f64)>),
    beside: Option<(bool, f64)>,
    ball: &Ball<'_>,
    rule: TangentRule<'_>,
) -> Option<(bool, f64)> {
    let (t, Some((convex, angle))) = end else {
        return None;
    };
    let turns = beside.is_some_and(|(side, _)| side != convex);
    if !turns || !ball.closes || !is_point(e, ball.arc(e, t)) {
        return Some((convex, angle));
    }
    if rule.closes() {
        return None;
    }
    rule.note_untold();
    Some((convex, angle))
}

/// Where a contact curve of the ball `ball` meets the edge `e` between an end of a range where the ball does not touch
/// both supports on their sides ([`side_at`]), and `next`, the parameter of the sample next to it, where it does and
/// opens to `convex`. `end` is the parameter of the sample at the end and the opening there as the blend takes it
/// ([`opening_at_end`]):
///
/// | The faces at the end | The place |
/// |---|---|
/// | open to the other side | where the opening ([`FaceAlgorithmsEdgeRef::opening`]) changes its sign ([`Meeting::Turns`]) |
/// | tangent, no contact point beyond the edge where the ball is asked, or a chord measured from the edge, whose contact points lie nowhere beyond it | the end, where both contact curves meet ([`RunOut::Tangent`]) |
/// | open to `convex`, no contact point beyond the edge there | the end, closed as [`closing`] says |
/// | tangent or open to `convex`, a contact point beyond the edge where the ball is asked | where that contact curve crosses the edge ([`Meeting::Inside`]) |
///
/// Where the ball is asked:
///
/// | The faces at the end | The ball is asked |
/// |---|---|
/// | open | at the end |
/// | tangent within the accuracy of a fit, a cross section that closes in a point there ([`Ball::closes_where_tangent`]) | at the last place before the end at which its cross section tells where its contact points lie ([`run_out_opening`]) |
/// | tangent within the tolerance of the edge only, such a cross section of a blend that closes at such ends ([`TangentEnds::Closed`]) | the same |
/// | the same of a blend that closes as the faces tell ([`TangentEnds::Told`]) | where its band closes to the tolerance of the edge ([`Ball::arc`]) |
/// | tangent, any other cross section | the same |
///
/// The edge lies on both faces within its tolerance. Where they open by an angle θ, it may lie beside their
/// intersection by that tolerance over θ, and what a face leaves its shape by moves a contact point as much. So nearer
/// to the end than the place of the second row a contact point beyond the edge, or a ball that is not found, may come
/// from there alone. The third row does not ask there either: from that place on the blend models its cross sections up
/// to the end, where both contact points come together also if the faces lack an angle there that leaves the band no
/// wider than the tolerance of the edge. At that place itself both faces tell the contact points. One that lies beyond
/// the edge there has passed it farther from the end, where they open wider, and there the blend ends whatever it does
/// at the end.
///
/// The last two rows take the faces at their word: the blend can end before, where one contact point meets the edge,
/// and it looks for that place as near to the end as the band is wider than the tolerance of the edge. A cross section
/// that has no limit where the faces become tangent can end only there, however little they lack at the end. Where the
/// ball does not tell the end itself so, `rule` notes it for a cross section that could be closed there. Whether the
/// faces are tangent within the accuracy of a fit is measured by what the angle they lack moves over the way from the
/// place of the second row to the end ([`FIT_ACCURACY`]).
///
/// A section stays on its supports while both signed contact clearances are positive. Where one contact has
/// passed the Edge at the place asked, bisect the smaller clearance between it and the open sample. Either contact
/// can limit the band along that interval, including one that crosses back before the end. Bisection retains a
/// sampled exit nearest the open side. An excursion between samples can still escape detection.
///
/// # Errors
/// [`BlendUnsupported::RunOut`] where no ball is found at the place asked, or the bisection meets a place without one;
/// where the faces are tangent at the end and the band of the ball does not close there, as that of a width, which
/// keeps its band ([`Ball::arc`]).
///
/// # Cost
/// Where the faces open to the other side at the end, or are tangent there, a bisection on the opening, about 50
/// openings. A cross section at the place asked, and where a contact point lies beyond the edge there a bisection down
/// to the parameter resolution on both contacts together, about 50 sections.
fn meeting_near_end(
    e: EdgeRef<'_>,
    (end, opens): (f64, Option<(bool, f64)>),
    (next, convex): (f64, bool),
    ball: &Ball<'_>,
    rule: TangentRule<'_>,
) -> Result<Meeting, BlendError> {
    let angle = |t: f64| e.opening(t);
    let finite = "the opening between two faces is finite";
    match opens {
        None if ball.chord.is_some() => Ok(Meeting::AtEnd(RunOut::Tangent)),
        None => {
            let closes = ball.closes && rule.closes();
            if !closes && classify(ball.arc(e, end), e.tolerance()) == Comparison::Greater {
                return Err(BlendError::Unsupported(BlendUnsupported::RunOut(e.id())));
            }
            let told = |t: f64| angle(t).abs() - run_out_opening();
            let (at_end, at_next) = (told(end), told(next));
            if !(Roots::sign(at_end) == Ordering::Less && Roots::sign(at_next) == Ordering::Greater) {
                // The faces are nowhere so nearly tangent, or everywhere: the open sample tells the sides.
                return Ok(Meeting::AtEnd(RunOut::Tangent));
            }
            let place = zero_towards(&told, (end, at_end), (next, at_next)).expect(finite);
            let missed = angle(end).abs() * e.curve().eval(end).dist(e.curve().eval(place));
            let fits = match classify(missed, FIT_ACCURACY) {
                Comparison::Less | Comparison::Within => true,
                Comparison::Greater => false,
            };
            if closes || (ball.closes && fits) {
                return meeting_from(e, (place, next), ball, convex, Faces::Tangent);
            }
            let open = |t: f64| ball.arc(e, t) - e.tolerance();
            let place = zero_towards(&open, (end, open(end)), (next, open(next))).expect(finite);
            let met = meeting_from(e, (place, next), ball, convex, Faces::Tangent);
            if ball.closes && !matches!(met, Ok(Meeting::AtEnd(_))) {
                rule.note_untold();
            }
            met
        }
        Some((side, _)) if side != convex => {
            let turns = zero_towards(&angle, (end, angle(end)), (next, angle(next))).expect(finite);
            Ok(Meeting::Turns(turns))
        }
        Some(_) => meeting_from(e, (end, next), ball, convex, Faces::Open),
    }
}

/// The zero of `f`, a function of the place on an edge, between a place at or beside an end of a range and the sample
/// next to that end, each with the value of `f` there.
///
/// # Errors
/// Those of [`Roots::find_in_from`].
///
/// # Cost
/// A bisection down to the parameter resolution, about 50 values of `f`.
fn zero_towards(
    f: &dyn Fn(f64) -> f64,
    (from, at_from): (f64, f64),
    (next, at_next): (f64, f64),
) -> Result<f64, SolveError> {
    let f = |t: f64| (f(t), 0.0);
    let (a, b) = ((from, (at_from, 0.0)), (next, (at_next, 0.0)));
    match compare_exact(
        from,
        next,
        "a sample of a range and a place between it and the sample at its end, constructed in its order",
    ) {
        Ordering::Less => Roots::find_in_from(f, a, b, 0.0),
        Ordering::Greater | Ordering::Equal => Roots::find_in_from(f, b, a, 0.0),
    }
}

/// The faces of an edge at an end of a range whose ball is asked where its contact curves meet the edge
/// ([`meeting_from`]).
#[derive(Clone, Copy, PartialEq, Eq)]
enum Faces {
    /// They open.
    Open,
    /// They are tangent, and the ball beside it tells on which side of the edge its contact points lie.
    Tangent,
}

/// [`meeting_near_end`] from the answer of the ball at the place `asked` of the edge on, whose faces are `at_end` at
/// the end.
///
/// # Errors
/// [`BlendUnsupported::RunOut`] where no ball is found at `asked`, or the bisection meets a place without one.
///
/// # Cost
/// A cross section at `asked`; where a contact point lies beyond the edge there about 50 more.
fn meeting_from(
    e: EdgeRef<'_>,
    (asked, next): (f64, f64),
    ball: &Ball<'_>,
    convex: bool,
    at_end: Faces,
) -> Result<Meeting, BlendError> {
    let unsupported = || BlendError::Unsupported(BlendUnsupported::RunOut(e.id()));
    let tol = e.tolerance();
    let least = |[left, right]: [f64; 2]| {
        smaller_exact(
            left,
            right,
            "the lower envelope of two signed distances, independent of which contact attains it",
        )
    };
    let at_asked = clearances(e, asked, ball.at(asked), convex).map_err(|_| unsupported())?;
    if classify(least(at_asked), tol) != Comparison::Less {
        return Ok(Meeting::AtEnd(match at_end {
            Faces::Tangent => RunOut::Tangent,
            Faces::Open => closing(e, at_asked, convex),
        }));
    }
    let at_next = clearances(e, next, ball.at(next), convex).map_err(|_| unsupported())?;
    if classify(least(at_next), tol) != Comparison::Greater {
        return Err(unsupported());
    }
    let clearance = |t: f64| clearances(e, t, ball.at(t), convex).map_or(f64::NAN, least);
    let t = zero_towards(&clearance, (asked, least(at_asked)), (next, least(at_next))).map_err(|_| unsupported())?;
    let [left, right] = clearances(e, t, ball.at(t), convex).map_err(|_| unsupported())?;
    if classify(least([left, right]), tol) != Comparison::Within {
        return Err(unsupported());
    }
    Ok(Meeting::Inside {
        t,
        width: left + right,
        tangent: at_end == Faces::Tangent,
    })
}

/// How the cross section with the clearances `clearance` of its contact points ([`clearances`]) closes the band at an
/// end where a contact curve meets the edge `e` while its faces open to `convex`: in a point where its width, the
/// length of its arc between the contact points, is one ([`is_point`]); otherwise as an edge on the support of the
/// other contact point, the one surely farther than the tolerance of the edge from it, and where both lie on the edge
/// within its tolerance (a cross section that a vertex cannot hold on an edge of a tolerance near the largest local
/// one), on the right support.
///
/// # Preconditions
/// A contact point lies on the edge within its tolerance, and none beyond it.
///
/// # Cost
/// O(1).
fn closing(e: EdgeRef<'_>, clearance: [f64; 2], convex: bool) -> RunOut {
    let tol = e.tolerance();
    let on_the_edge = clearance.map(|c| classify(c, tol) == Comparison::Within);
    assert!(
        on_the_edge.contains(&true) && clearance.iter().all(|&c| classify(c, tol) != Comparison::Less),
        "a contact point where the blend runs out lies on the edge, none beyond it, got {clearance:?}"
    );
    if is_point(e, clearance[0] + clearance[1]) {
        return RunOut::Point;
    }
    RunOut::Section(support_lanes(e, convex)[usize::from(on_the_edge[0])].face().id())
}

/// Whether a cross section of the width `width` on the edge `e` is a point: not surely longer than the minimum size
/// ([`MIN_FEATURE_FACTOR`] times the largest tolerance of the edge and its vertices), it is no object of its own, and a
/// vertex holds it, whose tolerance encloses the width and the tolerance of the edge: the width surely below
/// [`MAX_LOCAL_TOL`] by the largest tolerance. A cross section that no vertex can hold closes as an end edge, where it
/// is long enough for one ([`is_end_edge`]).
///
/// # Cost
/// O(1).
pub(super) fn is_point(e: EdgeRef<'_>, width: f64) -> bool {
    let largest = e.largest_tolerance();
    let small = match compare_with_tolerance(width, MIN_FEATURE_FACTOR * largest, largest) {
        Comparison::Less | Comparison::Within => true,
        Comparison::Greater => false,
    };
    // At the bound within the tolerance, the tolerance of the curves that end at the vertex could carry it beyond;
    // the end edge holds the cross section either way.
    let held = match compare_with_tolerance(width, MAX_LOCAL_TOL, largest) {
        Comparison::Less => true,
        Comparison::Within | Comparison::Greater => false,
    };
    small && held
}

/// Whether a cross section of the width `width` that closes a band on the edge `e` is long enough for an edge of its
/// own: not surely shorter than the minimum size of an edge ([`MIN_FEATURE_FACTOR`] times the largest tolerance of it
/// and its vertices, below which the model holds none). One of its vertices lies on `e` and holds the end of a piece of
/// `e` with the tolerance of `e`, the least that its own can be.
///
/// # Cost
/// O(1).
fn is_end_edge(e: EdgeRef<'_>, width: f64) -> bool {
    match compare_with_tolerance(width, MIN_FEATURE_FACTOR * e.tolerance(), FIT_ACCURACY) {
        Comparison::Greater | Comparison::Within => true,
        Comparison::Less => false,
    }
}

/// How far each contact point of the ball of radius `radius` at t lies from the edge `e`, whose faces open to `convex`,
/// on its side of the edge, left and right: positive where it lies on its side, negative beyond the edge. The offsets
/// of [`contact_offsets_at`], the left one negated.
///
/// # Errors
/// [`BlendSurfaceError::NoSection`] where no ball touches both supports at t.
fn clearances(e: EdgeRef<'_>, t: f64, radius: f64, convex: bool) -> Result<[f64; 2], BlendSurfaceError> {
    let [left, right] = contact_offsets_at(e, t, radius, convex)?;
    Ok([-left, right])
}

/// See [`crate::OperationsWorld::ball_contacts`].
pub(super) fn ball_contacts(world: &World, edge: EdgeId, t: f64, radius: f64) -> Option<[Vec3; 2]> {
    let e = world.edge(edge);
    if e.lanes().count() != 2 || e.is_slit() {
        return None;
    }
    let (convex, _) = opening(e, t, radius)?;
    contact_points_at(e, t, Extent::Ball(radius).section(), convex).ok()
}

/// The side the edge opens to at t, convex or not, with the angle of the opening. Empty where it does not open for
/// the ball of radius `radius`: within the tolerance of the edge its band, the angle times the radius, how far apart
/// its contact points lie, is zero, the contact points lie closer than it.
///
/// It is asked of the edge the blend is made on, and asks where its band runs out, not whether the edge has a side
/// ([`FaceAlgorithmsEdgeRef::convexity`]). So it takes the tolerance of the edge itself and not the largest an edge may
/// have: up to there the band has two contact curves that lie apart, and its end moves with the bound.
fn opening(e: EdgeRef<'_>, t: f64, radius: f64) -> Option<(bool, f64)> {
    let opening = e.opening(t);
    match classify(opening * radius, e.tolerance()) {
        Comparison::Greater => Some((true, opening)),
        Comparison::Less => Some((false, -opening)),
        Comparison::Within => None,
    }
}

/// The side the ball of radius `radius` opens to at t, convex or not, where it touches both supports each surely on
/// its side of the edge; empty where it does not. `opening` is the opening of the edge there ([`opening`]), its side
/// and angle; its band is the angle times the radius. Where its band is wider than the band within which a contact curve can meet the edge ([`search_bound`]), the opening tells
/// the side; within it the cross section of the ball does: each contact point farther than the tolerance of the edge on
/// its side ([`clearances`]). Empty also where no ball touches both supports there, unless a support follows the ball
/// ([`follows_the_ball`]): the ball that touches such a support lies in it along an arc and reaches the other one
/// nowhere else, so no contact curve ends at the edge, and the opening tells the side. With the side, the width of the
/// cross section ([`Side`]).
///
/// # Cost
/// The bound, the second derivatives of both supports; within it a cross section, about a dozen Newton solves.
fn side_at(e: EdgeRef<'_>, t: f64, radius: f64, (convex, angle): (bool, f64)) -> Option<Side> {
    let tol = e.tolerance();
    let band = angle * radius;
    // The band against its bound for the search, a bound and no decision: within the tolerance the cross section
    // decides as below it.
    match compare_with_tolerance(band, search_bound(e, t, radius, convex), tol) {
        Comparison::Greater => return Some(Side { convex, width: band }),
        Comparison::Less | Comparison::Within => {}
    }
    let Ok(clearance) = clearances(e, t, radius, convex) else {
        return follows_the_ball(e, t, radius, convex).then_some(Side { convex, width: band });
    };
    clearance
        .iter()
        .all(|&c| classify(c, tol) == Comparison::Greater)
        .then_some(Side {
            convex,
            width: clearance[0] + clearance[1],
        })
}

/// The side the ball opens to at a sample of an edge ([`side_at`]), with the width of its cross section there: the sum
/// of the distances of both contact points from the edge where the cross section was asked, else the band of the
/// opening, which tells it as it tells the side.
#[derive(Clone, Copy, Debug)]
struct Side {
    convex: bool,
    width: f64,
}

/// Whether a support of the edge `e`, whose faces open to `convex`, bends across the edge at t as the ball of radius
/// `radius` does, e.g. an earlier round of that radius: over a width of the radius the two depart from each other by at
/// most the tolerance of the edge.
///
/// # Cost
/// The second derivatives of both supports.
fn follows_the_ball(e: EdgeRef<'_>, t: f64, radius: f64, convex: bool) -> bool {
    let tol = e.tolerance();
    e.lanes().any(|lane| {
        lane.normal_curvature_across(t).is_some_and(|support| {
            let reach = second_order_reach(support - ball_curvature(radius, convex), tol);
            match compare_with_tolerance(radius, reach, tol) {
                Comparison::Less | Comparison::Within => true,
                Comparison::Greater => false,
            }
        })
    })
}

/// The curvature of the ball of radius `radius` against the normal of a face it touches: it bends away from the normal
/// out of the material where it lies in the material (`convex`), towards it where it lies in the air.
fn ball_curvature(radius: f64, convex: bool) -> f64 {
    if convex { -1.0 / radius } else { 1.0 / radius }
}

/// The widest band of the ball of radius `radius` at t at which one of its contact curves can meet the edge `e`,
/// whose faces open to `convex`: there the contact point lies on the edge, the edge within its tolerance on the other
/// support, and the arc of the cross section between both contact points leaves that support by at most that
/// tolerance. That arc touches the support at its other contact point and leaves it by the second order of their
/// curvatures across the edge, so the band is at most [`second_order_reach`] of their difference and the tolerance of
/// the edge: the larger of both supports, infinite where a support has no curvature there (at a pole), or bends as the
/// ball does. A bound of a search, no decision.
///
/// # Cost
/// The second derivatives of both supports.
fn search_bound(e: EdgeRef<'_>, t: f64, radius: f64, convex: bool) -> f64 {
    let ball = ball_curvature(radius, convex);
    let reaches = e.lanes().map(|lane| {
        lane.normal_curvature_across(t).map_or(f64::INFINITY, |support| {
            second_order_reach(support - ball, e.tolerance())
        })
    });
    largest_exact(
        reaches,
        0.0,
        "bounds of a search, the larger of which bounds it; a tie changes nothing",
    )
}

/// The faces of an edge with two lanes.
fn faces(edge: EdgeRef<'_>) -> Vec<FaceId> {
    edge.faces().map(|f| f.id()).collect()
}

/// Whether the two guides continue one another at the Vertex within the tolerance of a shared section.
/// Both must open to the same side. The angle of their outgoing Curve tangents against continuation moves
/// what turns with the plane of the cross section over its distance from the edge ([`Extent::distance_from_edge`]). The
/// supports themselves must join where the contacts pass between them ([`meet_at_the_cross_section`]).
///
/// # Preconditions
/// The ends are distinct and meet at `v`.
fn continues(world: &World, a: End, b: End, v: VertexId, extent: impl Into<Extent>) -> bool {
    continues_within(world, a, b, v, extent.into(), None)
}

/// For propagation, test the opening across the chain at the Vertex and admit the propagation angle
/// for both the guide and the incident supports. For a joint of selected Edges the opening is measured
/// under the band by [`meet_at_the_cross_section`]. An opening at the Vertex need not persist that far.
///
/// # Preconditions
/// Those of [`continues`].
fn continues_within(world: &World, a: End, b: End, v: VertexId, extent: impl Into<Extent>, kink: Option<f64>) -> bool {
    let extent = extent.into();
    assert!(a != b, "an end goes on into another end, got {a:?} twice");
    let ((e, e_end), (f, f_end)) = (a, b);
    let (ea, fa) = (world.edge(e), world.edge(f));
    if fa.lanes().count() != 2 || fa.is_smooth() || fa.is_slit() {
        return false;
    }
    let (te, de) = ea.leaving_end(e_end);
    let (tf, df) = fa.leaving_end(f_end);
    let phi = match (ea.convexity(te, extent.size()), fa.convexity(tf, extent.size())) {
        (Convexity::Convex(a), Convexity::Convex(_)) | (Convexity::Concave(a), Convexity::Concave(_)) => a,
        _ => return false,
    };
    let (Some(de), Some(df)) = (de.normalized(), df.normalized()) else {
        return false;
    };
    let allowed = larger_tolerance(MAX_LOCAL_TOL / extent.distance_from_edge(phi), ANGULAR_RESOLUTION);
    let admitted = |angle| {
        classify(angle, allowed) != Comparison::Greater
            || kink.is_some_and(|k| compare_with_tolerance(angle, k, ANGULAR_RESOLUTION) != Comparison::Greater)
    };
    if !admitted(de.angle(-df)) {
        return false;
    }
    if kink.is_none() {
        return true;
    }
    let (fe, ff) = (faces(ea), faces(fa));
    let smooth_at_joint = |edge: EdgeRef<'_>| joins_across(edge, edge.leaving(v).0, admitted);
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
    // across the rim of a plate, each cutting the edge in two).
    if ff.iter().all(|&g| {
        fe.iter()
            .any(|&support| one_support(world, support, g, v, extent.size()))
    }) {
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

/// Whether the faces `a` and `b` at the vertex `v` are one support of a ball of radius `radius` there: the same face, or
/// two faces on the same surface within the tolerance of `v`, which something that ends at `v` parts (the rim of a
/// hole touching an edge, a slot across the rim of a plate).
///
/// # Cost
/// O(1) for the same face; otherwise the comparison of two surfaces.
fn one_support(world: &World, a: FaceId, b: FaceId, v: VertexId, radius: f64) -> bool {
    a == b
        || world
            .face(a)
            .surface()
            .coincidence(world.face(b).surface(), world.vertex(v).tolerance(), || radius)
            == Coincidence::Same
}

/// Whether the blends along the edge `e` of the end `a` and the edge `f`, which continue each other at their common
/// vertex `v` ([`continues`]), meet at the cross section through `v` and share it as a joint: on each side the sections
/// of both stand there on the same support, or on supports that join where the contact passes from one to the other.
/// Where they do not, the two blends are two bands that end at `v` and meet in a mitre.
///
/// Per side of `e`: a face of `f` that is one support with that of `e` ([`one_support`]) carries both sections, whatever
/// else ends at `v` between them. Otherwise the edges at `v` between the support of `e` and the face of `f` lie under
/// the band, where the contacts pass:
///
/// - One that carries the smooth flag joins its faces along its whole length, and the support changes across it.
/// - The contact of a chord measured from the edge passes over one between both supports, however far it opens
///   ([`Chain::passes_between_supports`]).
/// - For any other one, which may open away from `v`, estimate the crossing by projecting the contact Point along the
///   tangent of `e` onto the tangent of the crossing Edge. Use the speed at the Vertex to step along that Edge, at most
///   to its far end. The two balls touch its faces there, and their contact points lie apart by its opening times the
///   radius: they meet where that stays within the largest local tolerance, which is what a cross curve shared by both
///   blends may carry. The lever of a chord stands in for the radius.
///
/// # Preconditions
/// `a` lies at `v`, and an end of `f` there continues it ([`continues`]).
///
/// # Cost
/// The edges at `v`; where one without the smooth flag lies between different supports, the cross section of `e` at
/// `v`, about a dozen Newton solves, and the opening of each such edge at one place.
fn meet_at_the_cross_section(world: &World, a: End, f: EdgeId, v: VertexId, extent: impl Into<Extent>) -> bool {
    let extent = extent.into();
    let (e, at_end) = a;
    let (ea, fa) = (world.edge(e), world.edge(f));
    let (te, along) = ea.direction_at_end(at_end);
    let convex = match ea.convexity(te, extent.size()) {
        Convexity::Convex(_) => true,
        Convexity::Concave(_) => false,
        Convexity::Smooth => return true,
    };
    let Some(along) = along else {
        return true;
    };
    let supports = support_lanes(ea, convex).map(|lane| lane.face().id());
    let other = faces(fa);
    // The edges at `v` on one side of the chain: between the faces reached from the support of `e` there around `v`,
    // without crossing `e` or `f`.
    let between = |support: FaceId| {
        let mut reached = vec![support];
        let mut edges: Vec<EdgeRef<'_>> = Vec::new();
        let mut next = 0;
        while let Some(&g) = reached.get(next) {
            next += 1;
            for x in world.vertex(v).edges() {
                if x.id() == e || x.id() == f || !x.faces().any(|h| h.id() == g) {
                    continue;
                }
                if !edges.iter().any(|y| y.id() == x.id()) {
                    edges.push(x);
                }
                for h in x.faces().map(|h| h.id()) {
                    if !reached.contains(&h) {
                        reached.push(h);
                    }
                }
            }
        }
        edges
    };
    let mut contacts: Option<[Vec3; 2]> = None;
    for (side, &support) in supports.iter().enumerate() {
        if other.iter().any(|&g| one_support(world, support, g, v, extent.size())) {
            continue;
        }
        for x in between(support) {
            if x.is_smooth() || x.lanes().count() != 2 || x.is_slit() {
                continue;
            }
            let holds = |f: FaceId| x.lane_in(f).is_some();
            if matches!(extent, Extent::Chord(_)) && holds(support) && other.iter().any(|&g| holds(g)) {
                continue;
            }
            let contact = match contacts {
                Some(found) => found,
                // Without contact points at the vertex the blend runs out there, and no cross section is shared.
                None => match contact_points_at(ea, te, extent.section(), convex) {
                    Ok(found) => *contacts.insert(found),
                    Err(_) => return true,
                },
            }[side];
            let (tx, Some(across)) = x.direction_at(v) else {
                continue;
            };
            // Project the contact onto the crossing Edge along the chain tangent.
            // A direction along the chain or a contact behind the Vertex gives no crossing.
            let transverse = across.perpendicular_to(along);
            let projected = (contact - x.curve().eval(tx)).dot(transverse);
            let length = match classify(projected, ea.tolerance() + x.tolerance()) {
                Comparison::Greater => projected / transverse.dot(transverse),
                Comparison::Less | Comparison::Within => continue,
            };
            let step = x.curve().parameter_reach(tx, length);
            let far = if same_parameter(tx, x.t0()) { x.t1() } else { x.t0() };
            let at = match compare_exact(far, tx, "the ends of the range of an edge, which differ") {
                Ordering::Greater => smaller_exact(tx + step, far, "a place on an edge, kept within its range"),
                Ordering::Less | Ordering::Equal => {
                    larger_exact(tx - step, far, "a place on an edge, kept within its range")
                }
            };
            if !x.joins_smoothly_at(at, extent.size()) {
                return false;
            }
        }
    }
    true
}

/// How an edge that runs across a chain at a vertex joins its two faces there, for a ball of a given radius
/// ([`ends_in_a_crease`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Across {
    /// Smoothly: by its flag, or its opening moves the contact points of a ball by no more than the largest local
    /// tolerance, which is none at the joint of a chain either ([`meet_at_the_cross_section`]).
    Smooth,
    /// In a slight crease, an opening up to [`CREASE_ANGLE`].
    Creased,
    /// In a sharp edge, which ends a blend as any face does.
    Sharp,
}

/// True if `e` goes on at `v` almost along itself in an edge with none of its faces, and the only other edges at `v` run
/// across it between their faces smoothly or in slight creases, at least one of them in a crease
/// ([`BlendUnsupported::Crease`]). An opening across the chain that moves the contact points of the ball of the
/// radius `radius` by no more than the largest local tolerance is no crease: the supports join there as smoothly as
/// at any joint of a chain.
///
/// Only for a section whose contact points are the feet of a ball (a circle, a conic): a chord has no ball that reaches
/// over the crease, and its plane ends on the faces of the crease like on any others (e.g. a corner edge below two
/// chamfers of 10 by 4 mm).
///
/// Asked of an end of a piece that neither a cap nor a mitre closes, which would end in a face at its cross section
/// there ([`super::trace`]).
///
/// # Cost
/// The tangents and openings of the edges at the vertex.
pub(super) fn ends_in_a_crease(world: &World, e: EdgeId, v: VertexId, radius: f64) -> bool {
    let edge = world.edge(e);
    let own = faces(edge);
    let slight = |angle: f64| compare_with_tolerance(angle, CREASE_ANGLE, ANGULAR_RESOLUTION) != Comparison::Greater;
    let vertex = world.vertex(v);
    // Whether a face goes on first, which takes no evaluation: at most vertices of a chain one does. The direction of
    // `e` is read once, for the first edge asked. Without a direction at `v` nothing goes on.
    let direction = OnceCell::new();
    let goes_on = |f: EdgeRef<'_>| {
        f.id() != e
            && f.lanes().count() == 2
            && !f.is_smooth()
            && !f.is_slit()
            && !faces(f).iter().any(|x| own.contains(x))
            && direction
                .get_or_init(|| edge.direction_at(v).1)
                .zip(f.direction_at(v).1)
                .is_some_and(|(leaving, tangent)| slight(leaving.angle(-tangent)))
    };
    let Some(next) = vertex.edges().find(|&f| goes_on(f)) else {
        return false;
    };
    let across: Vec<Across> = vertex
        .edges()
        .filter(|x| x.id() != e && x.id() != next.id())
        .map(|x| {
            if x.lanes().count() != 2 {
                return Across::Sharp;
            }
            let (t, _) = x.leaving(v);
            if x.joins_smoothly_at(t, radius) {
                Across::Smooth
            } else if opens_within(x, t, CREASE_ANGLE) {
                Across::Creased
            } else {
                Across::Sharp
            }
        })
        .collect();
    !across.is_empty() && !across.contains(&Across::Sharp) && across.contains(&Across::Creased)
}

/// Whether the two faces of `edge` go on into each other at t but for a crease by an angle that is `admitted`, in
/// radians: by its stored flag, or by the angle of its opening there. False for an edge with one lane and for a slit,
/// which join no two sides.
///
/// # Cost
/// The flag, and without it the opening of the edge at t.
fn joins_across(edge: EdgeRef<'_>, t: f64, admitted: impl FnOnce(f64) -> bool) -> bool {
    edge.is_smooth() || (edge.lanes().count() == 2 && !edge.is_slit() && admitted(edge.opening(t).abs()))
}

/// Whether the two faces of `edge` go on into each other at t but for a crease of at most `angle`, in radians
/// ([`joins_across`]).
///
/// # Cost
/// That of [`joins_across`].
pub(super) fn opens_within(edge: EdgeRef<'_>, t: f64, angle: f64) -> bool {
    joins_across(edge, t, |opening| {
        compare_with_tolerance(opening, angle, ANGULAR_RESOLUTION) != Comparison::Greater
    })
}

/// Whether a blend works at `p`: in the material of `body` where it is `convex` and takes some away, in the air where it is
/// concave and fills it. False on the boundary, where nothing is taken away or filled, and where a sheet does not tell its
/// sides.
///
/// # Cost
/// A classification against the body, which builds an index of its faces.
pub(super) fn works_at(body: BodyRef<'_>, p: Vec3, convex: bool) -> bool {
    let lies = match body.kind() {
        BodyKind::Solid => Some(body.classify(p, None)),
        BodyKind::Sheet => body.side(p, None),
    };
    match lies {
        Some(Containment3::Inside) => convex,
        Some(Containment3::Outside) => !convex,
        Some(Containment3::OnFace(..)) | None => false,
    }
}

/// The largest angle at which an edge goes on and a crease lies across a chain for [`ends_in_a_crease`], in radians: 30
/// degrees. A rectangle swept along a line and an arc tangent to it creases by up to 17 degrees at a twist of 90 degrees
/// (measured on a part of 59 by 24 mm with a radius of 62 mm), and the balls of the blends reach over the crease from
/// both sides up to this angle. A round value above it, far from the sharp edges that cap a blend.
const CREASE_ANGLE: f64 = std::f64::consts::PI / 6.0;

/// Adds every edge that `admit` admits and that continues a chain at a vertex where it is the only edge that does,
/// until none is added. An edge continues a chain also over a kink of the tangents at the vertex up to `kink`, in
/// radians, and across an edge between the side faces that opens by as much ([`continues_within`]): the rounds of edges
/// that meet at a kink beyond what a shared cross curve carries ([`continues`]) stay two rounds that meet in a mitre
/// ([`links`]), but the second edge is rounded although it was not named. An edge whose own check fails ends the chain
/// there; per end of an edge where that happens, the failure of the check is returned (see [`Chain::refused`]). The
/// failure is kept, not raised: the end of the chain there is decided in phase B like every other end, and only where
/// no face caps it and no end face closes it does the blend fail, with this failure.
///
/// The chain of the edge given first is walked first, from there that of the next given edge it did not reach. So every
/// edge knows in which direction its cross section is read ([`Chosen::along`]) before the edges beyond it are checked:
/// an edge that is added goes on in the direction of the chain, also beyond a kink, and a given edge that shares the
/// cross section of the chain at their common vertex is read in its direction as well.
///
/// A run-out is no joint: the pieces on its two sides share no cross section, and from a vertex where the blend runs
/// out no edge is taken up. Where the blend runs out inside an edge the propagation takes up, the chain runs along it
/// up to the place nearest to the vertex, and the edge is split there (into `splits`) once that part is admitted. The
/// rest of the edge is rounded wherever a blend can be built on it ([`open_pieces`]), as chains of its own, and the
/// propagation goes on from its far end: it follows the edges that continue each other, not the round.
fn grow(
    world: &mut World,
    edges: &mut BTreeMap<EdgeId, Chosen>,
    (admit, kink): (impl Fn(EdgeId) -> bool, f64),
    rule: TangentRule<'_>,
    splits: &mut Vec<EdgePieces>,
) -> BTreeMap<End, BlendError> {
    let mut refused = BTreeMap::new();
    let mut given: Vec<(usize, EdgeId)> = edges
        .iter()
        .filter_map(|(&e, chosen)| chosen.given.map(|rank| (rank, e)))
        .collect();
    given.sort_unstable();
    // The given edges whose direction is known: a walk has reached them or started from them.
    let mut reached: BTreeSet<EdgeId> = BTreeSet::new();
    for (_, first) in given {
        let mut queue = if reached.insert(first) { vec![first] } else { Vec::new() };
        while let Some(e) = queue.pop() {
            let blended = edges[&e].clone();
            let edge = world.edge(e);
            let vertices: Vec<(VertexId, bool)> = [(edge.start(), false), (edge.end(), true)]
                .into_iter()
                .filter(|&(_, at_end)| blended.opening.run_outs[usize::from(at_end)].is_none())
                .filter_map(|(v, at_end)| v.map(|v| (v.id(), at_end)))
                .collect();
            for (v, at_end) in vertices {
                let ends = ends_at(world, v);
                if let Some((next, along)) = given_beyond(world, edges, (e, at_end), v, &ends)
                    && reached.insert(next)
                {
                    edges.get_mut(&next).expect("a chosen edge").along = along;
                    queue.push(next);
                }
                // A course that varies over the edge says nothing about the edges beyond it.
                if !blended.own.is_constant() {
                    continue;
                }
                // The ends at `v` of the other edges there that are not chosen; of a closed edge both ends.
                let candidates: Vec<End> = ends
                    .into_iter()
                    .filter(|b| b.0 != e && !edges.contains_key(&b.0))
                    .filter(|&b| {
                        let extent = blended.extent(blended.radius);
                        continues_within(world, (e, at_end), b, v, extent, Some(kink))
                    })
                    .collect();
                let [(f, f_end)] = candidates[..] else {
                    continue;
                };
                if !admit(f) {
                    continue;
                }
                let next = Chosen {
                    given: None,
                    along: blended.along == (at_end != f_end),
                    ..blended.clone()
                };
                match continuation(world, (f, f_end), &next, rule) {
                    Ok(Some((opening, place))) => {
                        let (piece, rest) = match place {
                            None => (f, None),
                            Some(place) => {
                                // The first piece keeps the start of the edge, the second its end.
                                let from_start = !f_end;
                                let pieces = split_at(world, f, &[place]);
                                let (piece, rest) = if from_start {
                                    (pieces.pieces[0], pieces.pieces[1])
                                } else {
                                    (pieces.pieces[1], pieces.pieces[0])
                                };
                                splits.push(pieces);
                                (piece, Some(rest))
                            }
                        };
                        edges.insert(
                            piece,
                            Chosen {
                                opening,
                                ..next.clone()
                            },
                        );
                        queue.push(piece);
                        // Beyond the place where the blend runs out the edge goes on, and with it the chain of edges:
                        // the rest is rounded wherever it opens, and the chain goes on from its far end.
                        for (piece, opening) in
                            rest.map_or_else(Vec::new, |rest| open_pieces(world, rest, &next, rule, splits))
                        {
                            edges.insert(
                                piece,
                                Chosen {
                                    opening,
                                    ..next.clone()
                                },
                            );
                            queue.push(piece);
                        }
                    }
                    Ok(None) => {}
                    Err(error) => {
                        refused.insert((e, at_end), error);
                    }
                }
            }
            queue.sort_unstable_by(|a, b| b.cmp(a));
            queue.dedup();
        }
    }
    refused
}

/// The ends at the vertex `v` of the edges there, of a closed edge both.
///
/// # Cost
/// O(edges at `v`).
fn ends_at(world: &World, v: VertexId) -> Vec<End> {
    world
        .vertex(v)
        .edges()
        .flat_map(|f| [((f.id(), false), f.start()), ((f.id(), true), f.end())])
        .filter(|(_, x)| x.is_some_and(|x| x.id() == v))
        .map(|(end, _)| end)
        .collect()
}

/// The given edge among `edges` that shares the cross section of the chain at the end `a` of a chosen edge, at the
/// vertex `v` with the ends `ends`, and whether it is read along itself in the direction of the chain
/// ([`Chosen::direction_of`]). Empty where no given edge or more than one goes on there, and where its cross section is
/// another one.
///
/// # Cost
/// That of [`Chosen::goes_on_into`] per end of a given edge at `v`.
fn given_beyond(
    world: &World,
    edges: &BTreeMap<EdgeId, Chosen>,
    a: End,
    v: VertexId,
    ends: &[End],
) -> Option<(EdgeId, bool)> {
    let chosen = &edges[&a.0];
    let beyond: Vec<End> = ends
        .iter()
        .copied()
        .filter(|b| b.0 != a.0 && edges.get(&b.0).is_some_and(|other| other.given.is_some()))
        .filter(|&b| chosen.goes_on_into(world, a, b, v))
        .collect();
    let [b] = beyond[..] else {
        return None;
    };
    Some((b.0, chosen.direction_of(&edges[&b.0], a, b)?))
}

/// The part of the edge `f` by which a chain of `blended` goes on from its end `at_end`, where `f` continues it: its
/// opening, and the place inside `f` where the part ends and the blend runs out, none where it is all of `f`. Its
/// check ([`check_for`]) runs over the range from that end up to the place nearest to it while it finds places, so
/// that the part opens to one side. None where the part opens to the other side than the chain, which then ends at the
/// vertex there without a failure.
///
/// # Parameters
/// - `blended`: what `f` is chosen as, with the opening of the chain and the direction in which it goes on along `f`.
///
/// # Errors
/// That of the check of the part; [`BlendUnsupported::RunOut`] for a part that runs out where its ball does not fit (a
/// mitre of two rounds of the radius of the blend runs out, but the offsets of its supports are their axes) or its
/// band folds; that of a chamfer whose chord at its angle misses a face of `f` ([`Chosen::refused_by_its_angle`]);
/// [`BlendError::NoCap`] at the vertex of the end for one that meets both faces but moves away from `f`
/// ([`Chosen::moves_away_from`]): it exists, but what it cuts off there is no longer the edge that was asked for.
///
/// # Cost
/// That of [`check`] per range, and the surface of the blend over the part where it runs out.
fn continuation(
    world: &World,
    (f, at_end): End,
    blended: &Chosen,
    rule: TangentRule<'_>,
) -> Result<Option<(Opening, Option<Place>)>, BlendError> {
    let edge = world.edge(f);
    let from_start = !at_end;
    let mut range = (edge.t0(), edge.t1());
    let mut cut = None;
    let opening = loop {
        match blended.checked(world, f, range, rule)? {
            Checked::Opens(opening) => break opening,
            Checked::RunsOutAt { places, open } => {
                let (near, opens) = if from_start {
                    (places[0], open[0])
                } else {
                    (places[places.len() - 1], open[open.len() - 1])
                };
                if !opens {
                    // The ball does not touch the supports on their sides from that end on: the chain ends there.
                    return Ok(None);
                }
                range = if from_start {
                    (range.0, near.t)
                } else {
                    (near.t, range.1)
                };
                cut = Some(near);
            }
        }
    };
    let opening = with_band(world, (f, range), blended, opening, rule)
        .ok_or(BlendError::Unsupported(BlendUnsupported::RunOut(f)))?;
    if opening.convex != blended.opening.convex {
        return Ok(None);
    }
    if let Some(refusal) = blended.refused_by_its_angle(world, f) {
        return Err(refusal);
    }
    match if at_end { edge.end() } else { edge.start() } {
        Some(v) if blended.moves_away_from(world, (f, at_end)) => Err(BlendError::NoCap(v.id())),
        _ => Ok(Some((opening, cut))),
    }
}

/// `opening`, that of the edge `f` over `range`, with the band of the blend where it runs out at an end; none where the
/// blend has no ball there or its band folds. Whether it does, only the band itself tells, and phase B builds the same
/// one: it stays with the opening. Where the blend runs out at no end nothing is asked and there is no band.
///
/// # Parameters
/// - `blended`: what `f` is chosen as, with the direction in which its cross section is read along it.
/// - `rule`: how the blend closes where the faces are tangent at such an end.
///
/// # Cost
/// The surface of the blend over the range where it runs out; nothing otherwise.
fn with_band(
    world: &World,
    (f, range): (EdgeId, (f64, f64)),
    blended: &Chosen,
    opening: Opening,
    rule: TangentRule<'_>,
) -> Option<Opening> {
    if opening.run_outs.iter().all(Option::is_none) {
        return Some(opening);
    }
    let section = in_order_of_supports(&blended.own, opening.convex, blended.along);
    let along = Continuations::closing(rule.ends);
    let request = BandRequest::new(world.edge(f), range, section, opening.convex, opening.run_outs, &along);
    let band = edge_blend(world, f, request, &along);
    if along.met_untold_end() {
        rule.note_untold();
    }
    let band = band.ok()?;
    let fits = band.ends == opening.run_outs && band.blended.band_folds(range.0, range.1).is_none();
    fits.then(|| Opening {
        band: Some(Arc::new(band)),
        ..opening
    })
}

/// The pieces of `edge` on which a blend of `blended` can be built, each with its opening: `edge` split at every place
/// where the blend runs out inside it (the splits go into `splits`), each piece that opens checked again, as a given
/// edge is ([`chains`]), and kept where its check passes and it runs out with its ball and without a fold
/// ([`with_band`]). For the rest of an edge that the propagation took up beyond the place where the blend ran
/// out: nobody named it, so a piece that cannot be rounded is left as it is.
///
/// # Cost
/// That of [`check`] per piece, one split per place, and the surface of the blend over a piece that runs out.
fn open_pieces(
    world: &mut World,
    edge: EdgeId,
    blended: &Chosen,
    rule: TangentRule<'_>,
    splits: &mut Vec<EdgePieces>,
) -> Vec<(EdgeId, Opening)> {
    let mut found = Vec::new();
    let mut pending = vec![edge];
    while let Some(e) = pending.pop() {
        let x = world.edge(e);
        let range = (x.t0(), x.t1());
        match blended.checked(world, e, range, rule) {
            Ok(Checked::Opens(opening)) => {
                found.extend(with_band(world, (e, range), blended, opening, rule).map(|opening| (e, opening)));
            }
            Ok(Checked::RunsOutAt { places, open }) => {
                let pieces = split_at(world, e, &places);
                pending.extend(
                    pieces
                        .pieces
                        .iter()
                        .zip(&open)
                        .rev()
                        .filter(|&(_, &opens)| opens)
                        .map(|(&piece, _)| piece),
                );
                splits.push(pieces);
            }
            Err(_) => {}
        }
    }
    found
}

/// Splits `edge` at `places`, each at a new vertex on its curve with the tolerance of the edge: the pieces in the
/// direction of its curve, the first keeping the ID of the edge and every piece its name and tolerance.
///
/// # Preconditions
/// `places` lie inside the edge, apart from its ends and from each other ([`check`]).
///
/// # Cost
/// One vertex and one split per place.
fn split_at(world: &mut World, edge: EdgeId, places: &[Place]) -> EdgePieces {
    let tol = world.edge(edge).tol();
    let splits: Vec<EdgeSplit> = places
        .iter()
        .map(|p| EdgeSplit {
            edge,
            t: p.t,
            vertex: world.add_vertex(p.point, tol, None),
        })
        .collect();
    split_edges(world, &splits)
        .into_iter()
        .next()
        .expect("an edge with places inside it splits")
}

/// An end of an edge: the edge and whether it is its end (t1) rather than its start (t0).
pub(super) type End = (EdgeId, bool);

/// The links between edges to blend that continue each other at a vertex and whose balls meet at the cross section
/// through it ([`continues`], [`meet_at_the_cross_section`]): per end of an edge the end of the other edge it
/// continues into. An end with more than one candidate is an end of a chain, and so is an end where the blend runs
/// out: there the band has no cross section that two edges could share. Two edges that continue each other without a
/// common cross section are two chains that end at the vertex.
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
            .iter()
            .flat_map(|(&e, chosen)| {
                let edge = world.edge(e);
                let mut at = Vec::new();
                if edge.start().map(|s| s.id()) == Some(v) {
                    at.push((e, false));
                }
                if edge.end().map(|s| s.id()) == Some(v) {
                    at.push((e, true));
                }
                at.retain(|&(_, at_end)| chosen.opening.run_outs[usize::from(at_end)].is_none());
                at
            })
            .collect();
        for &a in &ends {
            let partners: Vec<End> = ends
                .iter()
                .copied()
                .filter(|&b| b != a && edges[&a.0].goes_on_into(world, a, b, v))
                .collect();
            if let [b] = partners[..] {
                if edges[&a.0].direction_of(&edges[&b.0], a, b).is_none() {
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
        chains.push(chain(world, edges, list, along, joints, closed));
    }
    for &e in edges.keys() {
        if !done.contains(&e) {
            let (list, along, joints, closed) = walk(e, true, &mut done);
            chains.push(chain(world, edges, list, along, joints, closed));
        }
    }
    chains
}

/// The chain of `list` with the cross section and the opening of its first edge, shared by all by the links, and the
/// own section of every edge over its range in `world`, read in the direction of the chain as its section is: an edge
/// whose spec names the section swapped (the links admit that only for a chord against the other edge) has its own
/// section swapped back, and one whose own section is that of its spec shares the section of the chain. Its direction is that of the edge among them the caller gave
/// first, along its own parameter, so that it does not depend on the order in which the walk found its edges (`along`,
/// each edge along the walk); on a closed chain too. A chain of edges that propagation added, beyond a kink or a place
/// where the blend runs out, has the direction in which it was reached ([`Chosen::along`]), so that a chord keeps its
/// sides there.
fn chain(
    world: &World,
    edges: &BTreeMap<EdgeId, Chosen>,
    list: Vec<EdgeId>,
    along: BTreeMap<EdgeId, bool>,
    joints: Vec<Joint>,
    closed: bool,
) -> Chain {
    let first = &edges[&list[0]];
    let reference = list.iter().filter_map(|e| edges[e].given.map(|rank| (rank, *e))).min();
    let turned = match reference {
        Some((_, e)) => !along[&e],
        None => along[&list[0]] != first.along,
    };
    // The section is read in the direction of the reference, whose own it is; edges against it may name it swapped.
    let section = reference.map_or_else(|| first.section.clone(), |(_, e)| edges[&e].section.clone());
    let convex = first.opening.convex;
    let recorded: BTreeMap<EdgeId, Arc<BlendSection>> = list
        .iter()
        .map(|e| {
            let chosen = &edges[e];
            let own = if Arc::ptr_eq(&chosen.own, &chosen.section) {
                section.clone()
            } else if chosen.section == section {
                chosen.own.clone()
            } else {
                BlendSection::swapped(&chosen.own)
            };
            (*e, own)
        })
        .collect();
    let sections: BTreeMap<EdgeId, Arc<BlendSection>> = recorded
        .iter()
        .map(|(&e, own)| (e, own_section(world, e, BlendSection::polynomial(own), convex)))
        .collect();
    let radius = largest_exact(
        sections.values().map(|own| own.max_size()),
        first.radius,
        "sizes as given or solved, the largest of which is the lever; a tie changes nothing",
    );
    Chain {
        runs_along: along.into_iter().map(|(e, a)| (e, a != turned)).collect(),
        section,
        sections,
        recorded,
        ranges: list
            .iter()
            .map(|&e| {
                let x = world.edge(e);
                (e, (x.t0(), x.t1()))
            })
            .collect(),
        radius,
        convex,
        run_outs: list.iter().map(|e| (*e, edges[e].opening.run_outs)).collect(),
        bands: list
            .iter()
            .filter_map(|e| Some((*e, edges[e].opening.band.clone()?)))
            .collect(),
        edges: list,
        joints,
        closed,
        refused: BTreeMap::new(),
    }
}

/// The own section of the edge `e` of a chain of the convexity `convex`, from `own`, its section before: a constant
/// width ([`BallSize::Width`]) is the ball of its places, whose radius is solved where the blend along the edge folds
/// and is the same along the whole edge there ([`Surface::folded_ball_of_width`]), with the supports and the opening
/// the surface of the blend takes ([`edge_blend`]). Every other section stays as it is, and so does a width whose blend
/// does not fold, whose radius varies along the edge, or whose ball is not found: its surface decides about it.
///
/// # Cost
/// O(1) for a section that is no width; the solve of the width otherwise.
fn own_section(world: &World, e: EdgeId, own: Arc<BlendSection>, convex: bool) -> Arc<BlendSection> {
    let Some(BallSize::Width(width)) = own.ball_size() else {
        return own;
    };
    if !width.is_constant() {
        return own;
    }
    let x = world.edge(e);
    let [left, right] = support_lanes(x, convex);
    let t0 = x.t0();
    match Surface::folded_ball_of_width(
        &edge_support(left, convex),
        &edge_support(right, convex),
        x.curve(),
        t0,
        width.at(0.0),
        Some(left.inward(t0) + right.inward(t0)),
    ) {
        Some(Ok(radius)) => Arc::new(own.with_ball_radius(radius)),
        Some(Err(_)) | None => own,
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

/// The two distinct Chamfer chains ending at `vertex`, if they are the only ends there. The lowest Edge
/// ID of each disjoint chain orders the attempts independently of the order and direction of selection.
///
/// # Cost
/// O(Edges · joints) per chain to find its ends, and a scan of the two chains for their least Edge IDs.
pub(super) fn chamfer_pair(world: &World, chains: &[Chain], vertex: VertexId) -> Option<[usize; 2]> {
    let mut ends = chains.iter().enumerate().flat_map(|(i, chain)| {
        chain
            .end_vertices(world)
            .into_iter()
            .filter(move |&v| v == vertex)
            .map(move |_| i)
    });
    let mut pair = [ends.next()?, ends.next()?];
    if ends.next().is_some() || pair[0] == pair[1] || !pair.iter().all(|&i| chains[i].section.is_chord()) {
        return None;
    }
    pair.sort_by_key(|&i| chains[i].edges.iter().min());
    Some(pair)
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

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use pm_geometry::{BlendSection, Law, SupportSide, SurfaceEval};
    use pm_numerics::{LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, Transform, Vec3, sqrt};
    use pm_topology::{BodyId, EdgeId, World};

    use super::*;
    use crate::OperationsWorld;
    use crate::blend::trace::blend_of_edge;
    use crate::blend::{NARROW_KINK, WIDE_KINK};
    use crate::blend_tests::pentagon_loft;

    #[test]
    fn a_convex_blend_works_in_the_material_and_a_concave_one_beside_it() {
        let mut world = World::new();
        let body = crate::boolean_tests::block(&mut world, 1, Vec3::ZERO, Vec3::new(4.0, 4.0, 4.0));
        let body = world.body(body);
        for (p, convex, concave) in [
            (Vec3::new(2.0, 2.0, 2.0), true, false),
            (Vec3::new(2.0, 2.0, 5.0), false, true),
            (Vec3::new(2.0, 2.0, 4.0), false, false),
        ] {
            assert_eq!(
                [works_at(body, p, true), works_at(body, p, false)],
                [convex, concave],
                "{p:?}"
            );
        }
    }

    /// Phase A of the round of radius `r` of `edge` of `body`, and the splits it made.
    fn defined(
        world: &mut World,
        body: BodyId,
        edge: EdgeId,
        r: f64,
    ) -> (Result<Vec<Chain>, BlendError>, Vec<EdgePieces>) {
        defined_with(world, body, edge, BlendSection::circular(Law::Constant(r)))
    }

    /// Phase A of the blend of `edge` of `body` with the cross section `section`, and the splits it made.
    fn defined_with(
        world: &mut World,
        body: BodyId,
        edge: EdgeId,
        section: BlendSection,
    ) -> (Result<Vec<Chain>, BlendError>, Vec<EdgePieces>) {
        let specs = [BlendChainSpec {
            edges: vec![edge],
            section: Arc::new(section),
            skip_unblendable: false,
            courses: SectionCourses::default(),
        }];
        let mut splits = Vec::new();
        let chains = chains_as_told(world, body, &specs, (|_| false, NARROW_KINK), &mut splits);
        (chains, splits)
    }

    /// The loft of two pentagons whose fifth corner lies on the side x = 10 at the bottom and at x = 12 at the top,
    /// with the two halves of its bottom edge at x = 10 and the vertex between them: the halves are collinear, and
    /// the side edge from that vertex is smooth there and opens with the height, by 0.08 rad per unit near the bottom
    /// (each of its faces turns by the rise of the corner, 0.2 per unit, over half the side, 5).
    fn loft_whose_side_edge_is_smooth_at_the_bottom(world: &mut World) -> (BodyId, [EdgeId; 2], VertexId) {
        loft_with_the_corner_at(world, 10.0, 12.0)
    }

    /// The loft of two pentagons, the square of 10 with a fifth corner at x = `below` in the middle of its side
    /// x = 10 at the bottom and at x = `above` at the top, with the two halves of that side at the bottom and the
    /// vertex between them, from which the edge between their side faces rises.
    fn loft_with_the_corner_at(world: &mut World, below: f64, above: f64) -> (BodyId, [EdgeId; 2], VertexId) {
        let body = crate::blend_tests::pentagons_lofted(world, below, above, 0.0);
        crate::boolean_tests::name_all(world);
        let (halves, vertex) = halves_at(world, body, Vec3::new(below, 5.0, 0.0));
        (body, halves, vertex)
    }

    /// The edges of the side x = 10 of the lower pentagon of a loft of two to its fifth corner `corner`, and the vertex
    /// there.
    fn halves_at(world: &World, body: BodyId, corner: Vec3) -> ([EdgeId; 2], VertexId) {
        let halves = [Vec3::new(10.0, 0.0, 0.0), Vec3::new(10.0, 10.0, 0.0)]
            .map(|end| crate::blend_tests::edge_between(world, body, end, corner));
        let vertex = world
            .edge(halves[0])
            .vertices()
            .find(|v| v.point().dist(corner) < 1e-9)
            .expect("the halves meet in a vertex")
            .id();
        (halves, vertex)
    }

    /// The end of `edge` at `vertex`, of an edge whose ends lie at two vertices.
    fn end_at(world: &World, edge: EdgeId, vertex: VertexId) -> End {
        (edge, world.edge(edge).end().is_some_and(|v| v.id() == vertex))
    }

    /// The chains of the round of radius `r` of `edges` of `body`, named together.
    fn chains_of(world: &mut World, body: BodyId, edges: &[EdgeId], r: f64) -> Vec<Chain> {
        chains_with_section(world, body, edges, BlendSection::circular(Law::Constant(r)))
    }

    /// The chains of the blend with the cross section `section` of `edges` of `body`, named together.
    fn chains_with_section(world: &mut World, body: BodyId, edges: &[EdgeId], section: BlendSection) -> Vec<Chain> {
        let specs = [BlendChainSpec {
            edges: edges.to_vec(),
            section: Arc::new(section),
            skip_unblendable: false,
            courses: SectionCourses::default(),
        }];
        chains_as_told(world, body, &specs, (|_| false, NARROW_KINK), &mut Vec::new()).expect("the edges open")
    }

    #[test]
    fn a_side_of_a_chain_is_the_same_side_of_an_edge_along_it_and_the_other_one_of_an_edge_against_it() {
        // The rim of a rounded block whose edges have both directions: the top lies on one side of the whole chain.
        let mut world = World::new();
        let body = crate::blend_tests::rounded_block_of_mixed_edges(&mut world);
        let (from, to) = (Vec3::new(3.0, 0.0, 10.0), Vec3::new(17.0, 0.0, 10.0));
        let edge = crate::blend_tests::edge_between(&world, body, from, to);
        let specs = [BlendChainSpec {
            edges: vec![edge],
            section: Arc::new(BlendSection::circular(Law::Constant(1.0))),
            skip_unblendable: false,
            courses: SectionCourses::default(),
        }];
        let made =
            chains_as_told(&mut world, body, &specs, (|_| true, NARROW_KINK), &mut Vec::new()).expect("the edges open");
        let chain = &made[0];
        let directions: BTreeSet<bool> = chain.runs_along.values().copied().collect();
        assert_eq!(directions.len(), 2, "edges along the chain and against it");
        let is_top = |lane: &pm_topology::LaneRef<'_>| {
            let mut corners = lane.face().lanes().filter_map(|l| l.start_vertex());
            corners.all(|v| (v.point().z - 10.0).abs() < 1e-9)
        };
        let of_top = chain.edges.iter().map(|&e| {
            let lanes = support_lanes(world.edge(e), chain.convex);
            let side = lanes
                .iter()
                .position(is_top)
                .expect("the top carries every edge of its rim");
            let of_chain = chain.side_along(e, side);
            assert_eq!(chain.side_along(e, of_chain), side, "and back");
            of_chain
        });
        assert_eq!(of_top.collect::<BTreeSet<_>>().len(), 1);
    }

    #[test]
    fn two_faces_carry_a_chain_on_one_side_where_both_are_supports_on_its_left_or_both_on_its_right() {
        // The rim of the rounded block, a closed chain of four lines and four arcs: the top on one side, the eight
        // faces around on the other.
        let mut world = World::new();
        let body = crate::blend_tests::rounded_block(&mut world);
        let (from, to) = (Vec3::new(3.0, 0.0, 10.0), Vec3::new(17.0, 0.0, 10.0));
        let edge = crate::blend_tests::edge_between(&world, body, from, to);
        let specs = [BlendChainSpec {
            edges: vec![edge],
            section: Arc::new(BlendSection::circular(Law::Constant(1.0))),
            skip_unblendable: false,
            courses: SectionCourses::default(),
        }];
        let made =
            chains_as_told(&mut world, body, &specs, (|_| true, NARROW_KINK), &mut Vec::new()).expect("the edges open");
        let [chain] = &made[..] else {
            panic!("one chain around the rim, got {}", made.len());
        };
        assert_eq!(chain.edges.len(), 8);
        let at_height = |z: f64| {
            let of_the_plane = |f: &pm_topology::FaceRef<'_>| {
                f.lanes()
                    .all(|l| l.start_vertex().is_some_and(|v| (v.point().z - z).abs() < 1e-9))
            };
            world.body(body).faces().find(of_the_plane).expect("a plane face").id()
        };
        let (top, bottom) = (at_height(10.0), at_height(0.0));
        let around: Vec<FaceId> = world
            .body(body)
            .faces()
            .map(|f| f.id())
            .filter(|f| ![top, bottom].contains(f))
            .collect();
        assert_eq!(around.len(), 8);
        for &a in &around {
            for &b in &around {
                assert!(chain.on_one_side(&world, [a, b]), "{a:?} and {b:?} of the sides");
            }
            assert!(!chain.on_one_side(&world, [a, top]) && !chain.on_one_side(&world, [top, a]));
            assert!(!chain.on_one_side(&world, [a, bottom]), "the bottom carries nothing");
        }
        assert!(chain.on_one_side(&world, [top, top]));
        assert!(!chain.on_one_side(&world, [bottom, bottom]));
    }

    #[test]
    fn edges_whose_side_edge_opens_under_the_band_do_not_meet_at_their_cross_section_and_stay_two_chains() {
        // At r = 1 the contact curve crosses the side edge about 1 above the bottom, where it opens by 0.08 rad: the
        // contact points of the two balls lie 0.08 apart, far beyond the largest local tolerance.
        let mut world = World::new();
        let (body, halves, vertex) = loft_whose_side_edge_is_smooth_at_the_bottom(&mut world);
        assert!(
            continues(
                &world,
                end_at(&world, halves[0], vertex),
                end_at(&world, halves[1], vertex),
                vertex,
                1.0
            ),
            "tangent at the vertex"
        );
        assert!(!meet_at_the_cross_section(
            &world,
            end_at(&world, halves[0], vertex),
            halves[1],
            vertex,
            1.0
        ));
        assert!(!meet_at_the_cross_section(
            &world,
            end_at(&world, halves[1], vertex),
            halves[0],
            vertex,
            1.0
        ));
        let chains = chains_of(&mut world, body, &halves, 1.0);
        assert_eq!(chains.len(), 2, "two rounds that meet in a mitre");
        assert!(chains.iter().all(|c| c.edges.len() == 1));
    }

    #[test]
    fn edges_whose_side_edge_opens_within_the_tolerance_under_the_band_share_their_cross_section() {
        // At r = 0.05 the side edge opens by 0.004 rad where the contact curve crosses it: the contact points lie
        // 0.0002 apart, within the largest local tolerance, and the edges are one chain as across a smooth edge.
        let mut world = World::new();
        let (body, halves, vertex) = loft_whose_side_edge_is_smooth_at_the_bottom(&mut world);
        assert!(meet_at_the_cross_section(
            &world,
            end_at(&world, halves[0], vertex),
            halves[1],
            vertex,
            0.05
        ));
        let chains = chains_of(&mut world, body, &halves, 0.05);
        assert_eq!(chains.len(), 1, "one round over the joint");
        assert_eq!(chains[0].edges.len(), 2);
    }

    #[test]
    fn two_chords_measured_from_the_edge_share_their_cross_section_however_far_the_edge_between_their_supports_opens() {
        // The side edge opens by 0.08 rad per unit of height. Of the first loft it rises in the plane across both
        // halves, of the others it leaves that plane by 0.4 per unit, so that the contact points of the two halves at
        // their vertex would lie 0.032 apart if each stayed on the face of its own half. Two balls of r = 1 part there.
        for corner in [(12.0, 5.0), (12.0, 9.0), (8.0, 5.0), (8.0, 9.0)] {
            let mut world = World::new();
            let body = crate::blend_tests::pentagons_lofted_with_corners(&mut world, (10.0, 5.0), corner, 0.0);
            crate::boolean_tests::name_all(&mut world);
            let (halves, vertex) = halves_at(&world, body, Vec3::new(10.0, 5.0, 0.0));
            let at_angle = |side| EdgeChord::LengthAngle {
                side,
                length: 1.0,
                angle: 0.6,
            };
            for chord in [
                EdgeChord::Lengths([1.0, 0.7]),
                EdgeChord::Lengths([0.7, 1.0]),
                at_angle(SupportSide::Left),
                at_angle(SupportSide::Right),
            ] {
                let chains = chains_with_section(&mut world.clone(), body, &halves, BlendSection::EdgeChord(chord));
                assert_eq!(chains.len(), 1, "{chord:?} to {corner:?}");
                let side = world.edge(side_edge(&world, halves, vertex));
                assert!(
                    chains[0].passes_between_supports(&world, side),
                    "{chord:?} to {corner:?}"
                );
            }
            assert_eq!(
                chains_of(&mut world, body, &halves, 1.0).len(),
                2,
                "two balls to {corner:?}"
            );
        }
    }

    #[test]
    fn a_contact_passes_between_supports_over_the_edges_at_the_joints_of_its_chain_and_not_at_its_ends() {
        // The rim of the drop is one chain from its sharp corner around the arc and back to it. The first and the last
        // of its supports carry the chain on one side and share the edge at the corner, where the chain ends.
        let mut world = World::new();
        let (body, rim) = crate::blend_tests::drop_prism(&mut world);
        let upright = crate::blend_tests::drop_corners()
            .map(|foot| crate::blend_tests::edge_between(&world, body, foot, foot + Vec3::Z * 10.0));
        let section = BlendSection::EdgeChord(EdgeChord::Lengths([1.0, 0.7]));
        let chains = chains_with_section(&mut world, body, &rim, section);
        let [chain] = &chains[..] else {
            panic!("one chain around the rim, got {}", chains.len());
        };
        assert_eq!((chain.edges.len(), chain.joints.len()), (3, 2));
        for (edge, passes) in upright.into_iter().zip([false, true, true]) {
            let edge = world.edge(edge);
            let [a, b] = faces(edge)[..] else {
                panic!("an edge between two walls");
            };
            assert!(chain.on_one_side(&world, [a, b]), "both walls are supports on one side");
            assert_eq!(chain.passes_between_supports(&world, edge), passes);
        }
        for edge in rim {
            assert!(
                !chain.passes_between_supports(&world, world.edge(edge)),
                "an edge of the chain"
            );
        }
    }

    /// The edge at `vertex` that is none of `halves`: the edge between their side faces.
    fn side_edge(world: &World, halves: [EdgeId; 2], vertex: VertexId) -> EdgeId {
        world
            .vertex(vertex)
            .edges()
            .map(|x| x.id())
            .find(|x| !halves.contains(x))
            .expect("a third edge at the vertex")
    }

    #[test]
    fn a_side_edge_that_opens_within_the_tolerance_of_the_joint_over_the_lever_of_the_blend_is_smooth_there() {
        // The fifth corner stands 1e-6 beside the side x = 10 at both pentagons: the halves kink by 4e-7 rad, and the
        // edge between their side faces opens by as much along its whole length. Without the smooth flag, as a
        // boolean or an import leaves such an edge, its opening decides: over the lever of a round of r = 1 it moves
        // the contact points by 6e-7, within the tolerance of the vertex.
        let mut world = World::new();
        let (body, halves, vertex) = loft_with_the_corner_at(&mut world, 10.0 + 1e-6, 10.0 + 1e-6);
        let side = side_edge(&world, halves, vertex);
        world.edge_mut(side).set_smooth(false);
        let side = world.edge(side);
        let opening = side.opening(side.leaving(vertex).0);
        assert!(
            opening > 1e-7 && opening < 1e-6,
            "an opening far above the angular resolution, got {opening:?}"
        );
        assert!(continues(
            &world,
            end_at(&world, halves[0], vertex),
            end_at(&world, halves[1], vertex),
            vertex,
            1.0
        ));
        assert!(meet_at_the_cross_section(
            &world,
            end_at(&world, halves[0], vertex),
            halves[1],
            vertex,
            1.0
        ));
        let chains = chains_of(&mut world, body, &halves, 1.0);
        assert_eq!(chains.len(), 1, "one round over the joint");
    }

    #[test]
    fn a_kink_beyond_the_tolerance_of_the_vertex_that_moves_the_balls_within_the_largest_local_tolerance_is_a_joint() {
        // The corner stands 0.001 beside the side: the halves kink by 4e-4 rad, and so opens the side edge. Over the
        // lever of r = 1, √2, that moves the cross sections of both rounds apart by 5.7e-4, far beyond the tolerance
        // of the vertex and within the largest local tolerance, which the cross curve both share carries: one chain,
        // as across the opening of a side edge away from the vertex.
        let mut world = World::new();
        let (body, halves, vertex) = loft_with_the_corner_at(&mut world, 10.001, 10.001);
        assert!(!world.edge(side_edge(&world, halves, vertex)).is_smooth());
        assert!(
            world.vertex(vertex).tolerance() < 1e-4,
            "a vertex far tighter than the kink over the lever"
        );
        assert!(continues(
            &world,
            end_at(&world, halves[0], vertex),
            end_at(&world, halves[1], vertex),
            vertex,
            1.0
        ));
        let chains = chains_of(&mut world, body, &halves, 1.0);
        assert_eq!(chains.len(), 1, "one round over the joint");
        assert_eq!(chains[0].joints.len(), 1);
    }

    #[test]
    fn a_kink_that_moves_the_balls_beyond_the_largest_local_tolerance_is_a_joint_only_within_the_kink() {
        // The corner stands 0.004 beside the side: the halves kink by 1.6e-3 rad, and so opens the side edge. Over the
        // lever of r = 1 that moves the cross sections apart by 2.3e-3, beyond the largest local tolerance: no joint
        // of explicit selections. The propagation admits a kink of the tangents up to its angle, and with it the same
        // opening of the side edge.
        let mut world = World::new();
        let (_, halves, vertex) = loft_with_the_corner_at(&mut world, 10.004, 10.004);
        assert!(!world.edge(side_edge(&world, halves, vertex)).is_smooth());
        assert!(!continues(
            &world,
            end_at(&world, halves[0], vertex),
            end_at(&world, halves[1], vertex),
            vertex,
            1.0
        ));
        assert!(continues_within(
            &world,
            end_at(&world, halves[0], vertex),
            end_at(&world, halves[1], vertex),
            vertex,
            1.0,
            Some(WIDE_KINK)
        ));
    }

    #[test]
    fn a_chain_ends_in_a_crease_where_the_faces_across_it_open_beyond_the_tolerance_of_its_ball() {
        // A square bar bent at a mitre, obliquely to its sides: each long edge goes on almost along itself, and all four
        // sides crease across it, by the bend over the root of 2. At a bend of 3° a ball of r = 0.5 is moved by 0.016
        // where it passes the crease; at a bend of 0.001 rad by 0.00035, less than the largest local tolerance, and
        // the sides join there as at any joint of a chain. A ball of r = 20 is moved beyond it there too.
        for (bend, radius, creased) in [
            (3.0_f64.to_radians(), 0.5, true),
            (1e-3, 0.5, false),
            (1e-3, 20.0, true),
        ] {
            let mut world = World::new();
            let (_, edge, vertex) = crate::blend_tests::bent_bar(&mut world, bend);
            assert_eq!(
                ends_in_a_crease(&world, edge, vertex, radius),
                creased,
                "a bend of {bend} and r = {radius}"
            );
        }
        // An edge that ends at a corner of a block goes on in no edge.
        let mut world = World::new();
        let body = crate::boolean_tests::block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        let (from, to) = (Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
        let edge = crate::blend_tests::edge_between(&world, body, from, to);
        let corner = world.edge(edge).start().expect("a vertex").id();
        assert!(!ends_in_a_crease(&world, edge, corner, 1.0));
    }

    #[test]
    fn edges_on_the_same_supports_share_their_cross_section_whatever_ends_between_them() {
        // The halves of an edge of a box split by a vertex stand on the same two faces: one ball.
        let mut world = World::new();
        let edge = box_edge(&mut world);
        let place = {
            let e = world.edge(edge);
            Place::on(e, (e.t0() + e.t1()) / 2.0, 0.0)
        };
        let pieces = split_at(&mut world, edge, &[place]).pieces;
        let vertex = world.edge(pieces[0]).end().expect("a piece has vertices").id();
        assert!(continues(
            &world,
            end_at(&world, pieces[0], vertex),
            end_at(&world, pieces[1], vertex),
            vertex,
            1.0
        ));
        assert!(meet_at_the_cross_section(
            &world,
            end_at(&world, pieces[0], vertex),
            pieces[1],
            vertex,
            1.0
        ));
    }

    #[test]
    fn a_closed_edge_that_goes_on_into_itself_at_its_vertex_is_a_closed_chain_of_one_edge() {
        // The top rim of a column split at one place: its end continues its start at the vertex, as the ends of the
        // two halves of a rim split twice do, and the chain of the round goes around it once, closed as the ring.
        let mut world = World::new();
        let body = crate::boolean_tests::column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 20.0);
        crate::boolean_tests::name_all(&mut world);
        let rim = world
            .body(body)
            .edges()
            .find(|e| e.is_ring() && e.middle().z > 10.0)
            .map(|e| e.id())
            .expect("the top rim");
        let ring = chains_of(&mut world.clone(), body, &[rim], 1.0);
        let t = world.edge(rim).t0() + 1.0;
        let point = world.edge(rim).curve().eval(t);
        let vertex = world.add_vertex(point, None, None);
        world.split_edge(rim, t, vertex);
        assert!(continues(&world, (rim, true), (rim, false), vertex, 1.0));
        assert!(continues(&world, (rim, false), (rim, true), vertex, 1.0));
        assert!(meet_at_the_cross_section(&world, (rim, true), rim, vertex, 1.0));
        let closed = chains_of(&mut world, body, &[rim], 1.0);
        assert_eq!((ring.len(), closed.len()), (1, 1));
        assert!(ring[0].closed && ring[0].joints.is_empty());
        assert!(closed[0].closed && closed[0].edges == vec![rim]);
        assert_eq!(closed[0].joints.len(), 1);
        assert_eq!(closed[0].joints[0].vertex, vertex);
        assert!(closed[0].end_vertices(&world).is_empty());
        assert_eq!(closed[0].joined_to((rim, false)), Some((rim, true)));
        assert_eq!(closed[0].joined_to((rim, true)), Some((rim, false)));
        assert_eq!(ring[0].joined_to((rim, true)), None);
    }

    /// Per end of the only edge of `chain` (start, end), whether it lies at `point`.
    fn ends_at(world: &World, chain: &Chain, point: Vec3) -> [bool; 2] {
        assert_eq!(chain.edges.len(), 1, "a chain of one edge");
        let e = world.edge(chain.edges[0]);
        [e.start(), e.end()].map(|v| v.expect("a piece has vertices").point().dist(point) < 1e-6)
    }

    #[test]
    fn an_edge_whose_faces_cross_each_other_splits_where_they_are_tangent_into_pieces_that_run_out_there() {
        // The faces of the side edge are tangent at z = 5, convex below and concave above.
        let mut world = World::new();
        let (body, edge) = pentagon_loft(&mut world, 8.0);
        let (chains, splits) = defined(&mut world, body, edge, 1.0);
        let chains = chains.expect("both pieces open to one side");
        assert_eq!(splits.len(), 1);
        assert_eq!(splits[0].edge, edge);
        assert_eq!(splits[0].pieces.len(), 2);
        let place = Vec3::new(10.0, 5.0, 5.0);
        let between = world.edge(splits[0].pieces[0]).end().expect("a piece has vertices");
        assert!(between.point().dist(place) < 1e-6, "the place at {:?}", between.point());
        // A run-out is no joint: each piece is a chain of its own, of its own convexity, and runs out at the place only.
        assert_eq!(chains.len(), 2);
        for chain in &chains {
            let below = Vec3::new(12.0, 5.0, 0.0);
            let lower = ends_at(&world, chain, below).contains(&true);
            assert_eq!(chain.convex, lower, "convex below the place, concave above");
            assert_eq!(
                chain.run_outs[&chain.edges[0]].map(|r| r.is_some()),
                ends_at(&world, chain, place)
            );
        }
    }

    #[test]
    fn a_place_within_the_minimum_size_of_a_vertex_is_that_vertex() {
        // The faces are tangent half the minimum size below the top, and open concave above by more than the
        // tolerance for the radius: the place is the top vertex, where the convex blend runs out.
        let delta = MIN_FEATURE_FACTOR * LINEAR_RESOLUTION / 2.0;
        let mut world = World::new();
        let (body, edge) = pentagon_loft(&mut world, 12.0 - 20.0 / (10.0 - delta));
        let r = 5.0;
        let e = world.edge(edge);
        assert_eq!(e.largest_tolerance(), LINEAR_RESOLUTION, "the minimum size of the test");
        let top = Vec3::new(12.0 - 20.0 / (10.0 - delta), 5.0, 10.0);
        let at_top = if e.end().expect("vertices").point().dist(top) < 1e-6 {
            e.t1()
        } else {
            e.t0()
        };
        assert_eq!(
            opening(e, at_top, r).map(|(convex, _)| convex),
            Some(false),
            "concave at the top"
        );
        let (chains, splits) = defined(&mut world, body, edge, r);
        let chains = chains.expect("the edge opens convex up to the top");
        assert!(splits.is_empty(), "no piece below the minimum size");
        assert_eq!(chains.len(), 1);
        assert!(chains[0].convex);
        assert_eq!(
            chains[0].run_outs[&edge].map(|r| r.is_some()),
            ends_at(&world, &chains[0], top)
        );
    }

    #[test]
    fn an_edge_the_propagation_takes_up_is_rounded_on_both_sides_of_the_place_where_the_blend_runs_out() {
        // Two lofts one on the other, the corner at x = 12, 10.5 and 9 at z = 0, 10 and 20: the side edge is two edges
        // that continue each other at z = 10, and the faces of the upper one are tangent at z = 40/3, convex below and
        // concave above.
        let mut world = World::new();
        let body = crate::blend_tests::pentagons_lofted(&mut world, 12.0, 10.5, 0.0);
        let tool = crate::blend_tests::pentagons_lofted(&mut world, 10.5, 9.0, 10.0);
        world
            .boolean(body, &[tool], crate::BoolOp::Unite)
            .expect("two lofts one on the other");
        crate::boolean_tests::name_all(&mut world);
        let joint = Vec3::new(10.5, 5.0, 10.0);
        let lower = crate::blend_tests::edge_between(&world, body, Vec3::new(12.0, 5.0, 0.0), joint);
        let upper = crate::blend_tests::edge_between(&world, body, joint, Vec3::new(9.0, 5.0, 20.0));
        let specs = [BlendChainSpec {
            edges: vec![lower],
            section: Arc::new(BlendSection::circular(Law::Constant(1.0))),
            skip_unblendable: false,
            courses: SectionCourses::default(),
        }];
        let mut splits = Vec::new();
        let chains = chains_as_told(&mut world, body, &specs, (|_| true, NARROW_KINK), &mut splits)
            .expect("the lower edge and two pieces");
        assert_eq!(splits.len(), 1, "the upper edge splits once");
        assert_eq!(splits[0].edge, upper);
        let place = Vec3::new(10.0, 5.0, 40.0 / 3.0);
        let at = |e: EdgeId, p: Vec3| world.edge(e).vertices().any(|v| v.point().dist(p) < 1e-6);
        let [piece, rest] = splits[0].pieces[..] else {
            panic!("two pieces, got {:?}", splits[0].pieces);
        };
        let (piece, rest) = if at(piece, joint) { (piece, rest) } else { (rest, piece) };
        assert!(at(piece, place) && at(rest, place), "the pieces meet at the place");
        // The chain runs along the lower edge and the piece up to the place, where it runs out. The rest of the upper
        // edge, which opens the other way, is rounded as well, a chain of its own that runs out at the same place: the
        // propagation follows the edge, not the round.
        assert_eq!(chains.len(), 2);
        let runs_out_at_the_place = |chain: &Chain, e: EdgeId| {
            let x = world.edge(e);
            let ends = [x.start(), x.end()].map(|v| v.expect("a piece has vertices").point().dist(place) < 1e-6);
            chain.run_outs[&e].map(|r| r.is_some()) == ends
        };
        let convex = chains.iter().find(|c| c.convex).expect("the chain of the edge given");
        assert_eq!(convex.edges.len(), 2);
        assert!(convex.edges.contains(&lower) && convex.edges.contains(&piece));
        assert!(runs_out_at_the_place(convex, piece));
        let concave = chains.iter().find(|c| !c.convex).expect("the rest of the upper edge");
        assert_eq!(concave.edges, vec![rest]);
        assert!(runs_out_at_the_place(concave, rest));
        // Phase A built the bands of the two pieces to know whether they fit, not that of the edge given, and phase B
        // takes them: the band kept is the one built anew, and asked with another cross section it is no answer.
        for (chain, e) in [(convex, piece), (concave, rest)] {
            assert_eq!(chain.bands.keys().copied().collect::<Vec<_>>(), [e]);
            let blend = |chain: &Chain| blend_of_edge(&world, e, chain, &Continuations::new()).expect("a ball fits");
            let asked_anew = Chain {
                bands: BTreeMap::new(),
                ..chain.clone()
            };
            let (kept, anew) = (blend(chain), blend(&asked_anew));
            assert_eq!(kept.blended, anew.blended);
            assert_eq!(kept.run_outs, anew.run_outs);
            let smaller = Arc::new(BlendSection::circular(Law::Constant(0.5)));
            let of_another_size = |chain: &Chain| Chain {
                sections: chain.edges.iter().map(|&e| (e, smaller.clone())).collect(),
                ..chain.clone()
            };
            let resized = blend(&of_another_size(chain));
            assert_eq!(resized.blended, blend(&of_another_size(&asked_anew)).blended);
            assert_ne!(resized.blended, kept.blended);
        }
    }

    #[test]
    fn a_place_beyond_the_minimum_size_of_a_vertex_splits_the_edge() {
        // The faces are tangent 1 below the top.
        let mut world = World::new();
        let top = 12.0 - 20.0 / 9.0;
        let (body, edge) = pentagon_loft(&mut world, top);
        let (chains, splits) = defined(&mut world, body, edge, 1.0);
        assert_eq!(chains.expect("both pieces open to one side").len(), 2);
        assert_eq!(splits.len(), 1);
        let between = world.edge(splits[0].pieces[0]).end().expect("a piece has vertices");
        assert!(
            between.point().dist(Vec3::new(10.0, 5.0, 9.0)) < 1e-6,
            "the place at {:?}",
            between.point()
        );
    }

    #[test]
    fn where_the_faces_open_to_the_other_side_at_the_end_both_contact_curves_meet_the_edge_where_they_are_tangent() {
        // The faces are tangent 1 below the top, convex below and concave above. Asked for the convex ball between the
        // top and a sample below the place, the meeting is where the opening changes its sign, as the split of the
        // edge has it.
        let mut world = World::new();
        let top = 12.0 - 20.0 / 9.0;
        let (_, edge) = pentagon_loft(&mut world, top);
        let e = world.edge(edge);
        let at = |p: Vec3| e.curve().project(p, e.t0(), e.t1()).0;
        let (end, next) = (at(Vec3::new(top, 5.0, 10.0)), at(Vec3::new(10.4, 5.0, 8.0)));
        assert_eq!(
            opening(e, end, 1.0).map(|(convex, _)| convex),
            Some(false),
            "concave at the top"
        );
        assert_eq!(
            opening(e, next, 1.0).map(|(convex, _)| convex),
            Some(true),
            "convex below"
        );
        let (Ok(Meeting::Turns(t)), false) = meets(e, (end, next), &Ball::constant(1.0), true, TangentEnds::Told)
        else {
            panic!("the faces turn between the samples");
        };
        let place = e.curve().eval(t);
        assert!(place.dist(Vec3::new(10.0, 5.0, 9.0)) < 1e-6, "the place at {place:?}");
    }

    /// The side edge of the loft of two pentagons whose fifth corner stands 0.5 beside the side at the bottom and 5 at
    /// the top, 5 along it from either end: across the edge, which leans outwards by 24.2°, its faces turn by
    /// 2 atan(0.1 cos 24.2°) = 10.4° at the bottom and by 2 atan(cos 24.2°) = 84.7° at the top. With the parameter of
    /// its lower end.
    fn edge_that_opens_with_the_height(world: &mut World) -> (BodyId, EdgeId, f64) {
        let (body, halves, vertex) = loft_with_the_corner_at(world, 10.5, 15.0);
        let edge = side_edge(world, halves, vertex);
        let e = world.edge(edge);
        let low = if end_at(world, edge, vertex).1 { e.t1() } else { e.t0() };
        (body, edge, low)
    }

    fn at_an_angle(side: SupportSide, length: f64, degrees: f64) -> EdgeChord {
        EdgeChord::LengthAngle {
            side,
            length,
            angle: degrees.to_radians(),
        }
    }

    #[test]
    fn a_chain_goes_on_over_an_edge_a_chamfer_stays_beside_or_was_never_beside() {
        // The faces turn by 84.7° at the top of the edge and by 10.4° at the bottom. At 40° a chamfer that comes to it at
        // the top would move away from it on its way down; one that comes to it at the bottom has its other contact
        // point far away from the start. At 9° both stay beside the edge.
        let mut world = World::new();
        let (_, edge, low) = edge_that_opens_with_the_height(&mut world);
        let e = world.edge(edge);
        let bottom = same_parameter(low, e.t1());
        let vertex_at = |at_end: bool| if at_end { e.end() } else { e.start() };
        let top = vertex_at(!bottom).expect("an edge between two vertices").id();
        for side in [SupportSide::Left, SupportSide::Right] {
            let chosen = |section: BlendSection| Chosen {
                section: Arc::new(section.clone()),
                courses: Arc::new(SectionCourses::default()),
                spec: 0,
                own: Arc::new(section),
                placed: true,
                radius: 0.4,
                opening: Opening {
                    run_outs: [None, None],
                    convex: true,
                    band: None,
                },
                given: None,
                along: true,
            };
            let untold = Cell::new(false);
            let rule = TangentRule::new(TangentEnds::Told, &untold);
            let goes_on = |chosen: &Chosen, at_end: bool| continuation(&world, (edge, at_end), chosen, rule);
            let steep = chosen(BlendSection::EdgeChord(at_an_angle(side, 0.4, 40.0)));
            assert!(steep.moves_away_from(&world, (edge, !bottom)) && !steep.moves_away_from(&world, (edge, bottom)));
            assert_eq!(
                goes_on(&steep, !bottom).expect_err("moves away"),
                BlendError::NoCap(top)
            );
            assert!(goes_on(&steep, bottom).expect("a chord at every place").is_some());
            let flat = chosen(BlendSection::EdgeChord(at_an_angle(side, 0.4, 9.0)));
            let lengths = chosen(BlendSection::EdgeChord(EdgeChord::Lengths([0.4, 0.2])));
            for beside in [&flat, &lengths] {
                for at_end in [false, true] {
                    assert!(!beside.moves_away_from(&world, (edge, at_end)));
                    assert!(goes_on(beside, at_end).expect("a chord at every place").is_some());
                }
            }
        }
    }

    #[test]
    fn a_chord_at_an_angle_is_defined_where_a_twisted_wall_goes_on_to_it_however_little_the_faces_turn() {
        // The walls of the loft are twisted: across the edge the second one leaves its tangent plane towards the inside,
        // and goes on beyond its end until it runs in that direction. So it meets the chord at every angle, at 40° at the
        // bottom, where the faces turn by 10.4°, 31.6 from the edge. The next wall trims the chamfer there, as beside a
        // plane face narrower than the second length.
        let mut world = World::new();
        let (body, edge, low) = edge_that_opens_with_the_height(&mut world);
        let turned_at_the_bottom = opening(world.edge(edge), low, 0.4)
            .expect("the edge opens at the bottom")
            .1;
        assert!(
            (turned_at_the_bottom.to_degrees() - 10.42).abs() < 0.01,
            "{turned_at_the_bottom}"
        );
        let mut chords = vec![EdgeChord::Lengths([0.4, 0.2])];
        for side in [SupportSide::Left, SupportSide::Right] {
            chords.extend([9.0, 40.0].map(|degrees| at_an_angle(side, 0.4, degrees)));
        }
        for chord in chords {
            let (made, splits) = defined_with(&mut world, body, edge, BlendSection::EdgeChord(chord));
            assert_eq!(made.expect("a chord at every place").len(), 1, "{chord:?}");
            assert!(splits.is_empty());
        }
    }

    #[test]
    fn a_chord_at_an_angle_that_meets_only_the_far_side_of_a_rod_misses_whichever_face_has_the_length() {
        // A rod of radius 5 cut obliquely: around its rim the faces turn by 38.4° up to 141.6°, least between two of
        // the places a check asks, all of which turn by more than 40°. From the plane a chord at 40° leaves the wall
        // beside the edge there and meets the one across the rod, which is no contact of this edge. At 30° each face
        // carries the length once; an edge that is convex and read along itself has the left side of its section on
        // its right support.
        let mut world = World::new();
        let (body, rim) = crate::blend_tests::oblique_rod(&mut world, 5.0, 0.9);
        let mut on_the_plane = Vec::new();
        for side in [SupportSide::Left, SupportSide::Right] {
            let (made, _) = defined_with(
                &mut world,
                body,
                rim,
                BlendSection::EdgeChord(at_an_angle(side, 0.2, 40.0)),
            );
            let Err(BlendError::AngleMisses(x, t)) = made else {
                panic!("the faces turn by no more than 40° at a place, got {made:?}");
            };
            assert_eq!(x, rim);
            let turn = opening(world.edge(rim), t, 0.2).expect("the rim opens").1.to_degrees();
            assert!((turn - 38.43).abs() < 0.01, "the least turn is named, not {turn}");
            let (made, _) = defined_with(
                &mut world,
                body,
                rim,
                BlendSection::EdgeChord(at_an_angle(side, 0.2, 30.0)),
            );
            let chains = made.expect("the faces turn by more than 30° everywhere");
            let Some(EdgeChord::LengthAngle { side: carries, .. }) = chains[0].section_along(rim).edge_chord() else {
                panic!("a chord at an angle");
            };
            assert_eq!(carries, side.other(), "the sides change places");
            let lanes = support_lanes(world.edge(rim), true);
            on_the_plane.push(matches!(lanes[carries.index()].face().surface(), Surface::Plane(_)));
        }
        on_the_plane.sort_unstable();
        assert_eq!(on_the_plane, [false, true], "each side carries the length once");
    }

    #[test]
    fn every_edge_knows_the_direction_of_its_chain_before_the_chain_is_made() {
        // The rim of the rounded block whose straight sides run to and fro: from one edge given, and from two that run
        // against each other, of which the first decides, in either order.
        let up = Vec3::new(0.0, 0.0, 10.0);
        let along = [Vec3::new(3.0, 0.0, 0.0) + up, Vec3::new(17.0, 0.0, 0.0) + up];
        let against = [Vec3::new(20.0, 3.0, 0.0) + up, Vec3::new(20.0, 7.0, 0.0) + up];
        for given in [vec![along], vec![against], vec![along, against], vec![against, along]] {
            let mut world = World::new();
            let body = crate::blend_tests::rounded_block_of_mixed_edges(&mut world);
            let edges: Vec<EdgeId> = given
                .iter()
                .map(|&[a, b]| crate::blend_tests::edge_between(&world, body, a, b))
                .collect();
            let specs = [BlendChainSpec {
                edges: edges.clone(),
                section: Arc::new(BlendSection::EdgeChord(EdgeChord::Lengths([1.0, 2.0]))),
                skip_unblendable: false,
                courses: SectionCourses::default(),
            }];
            let propagate = (|_: EdgeId| true, NARROW_KINK);
            let (known, untold) = (BTreeMap::new(), Cell::new(false));
            let rule = TangentRule::new(TangentEnds::Told, &untold);
            let found = super::defined(&mut world, body, &specs, &known, propagate, rule, &mut Vec::new())
                .expect("the rim opens")
                .edges;
            let links = links(&world, &found).expect("one section");
            let [chain] = &order(&world, &found, &links)[..] else {
                panic!("one chain around the rim");
            };
            assert_eq!(chain.edges.len(), 8);
            assert!(chain.runs_along[&edges[0]], "the first edge given leads");
            for (e, chosen) in &found {
                assert_eq!(chosen.along, chain.runs_along[e], "{e:?} of {given:?}");
            }
            assert!(found.values().any(|c| c.along) && found.values().any(|c| !c.along));
        }
    }

    #[test]
    fn a_chord_measured_from_the_edge_cannot_run_out_where_the_faces_become_tangent() {
        // A round runs out there, its ball between two faces that become one plane.
        let mut world = World::new();
        let (body, halves, vertex) = loft_whose_side_edge_is_smooth_at_the_bottom(&mut world);
        let edge = side_edge(&world, halves, vertex);
        let (round, _) = defined(&mut world, body, edge, 0.4);
        let round = round.expect("a round runs out");
        assert!(round[0].run_outs[&edge].contains(&Some(RunOut::Tangent)));
        for chord in [EdgeChord::Lengths([0.4, 0.2]), at_an_angle(SupportSide::Left, 0.4, 5.0)] {
            let (chamfer, _) = defined_with(&mut world, body, edge, BlendSection::EdgeChord(chord));
            let Err(BlendError::CannotRunOut(x, t)) = chamfer else {
                panic!("the chamfer has no depth there, got {chamfer:?}");
            };
            let place = world.edge(x).curve().eval(t);
            assert!(x == edge && place.dist(Vec3::new(10.0, 5.0, 0.0)) < 1e-9, "{place:?}");
        }
    }

    #[test]
    fn a_chord_measured_from_the_edge_opens_to_the_side_of_the_edge_however_little_that_opens() {
        let mut world = World::new();
        let edge = box_edge(&mut world);
        let e = world.edge(edge);
        let own = BlendSection::EdgeChord(EdgeChord::Lengths([0.3, 0.4]));
        let chord = Ball::of(&own, e);
        for convex in [true, false] {
            for angle in [1e-4, 0.3, 3.0] {
                let side = chord.side(e, 5.0, (convex, angle)).expect("two contact points");
                let expected = EdgeChord::Lengths([0.3, 0.4]).width_at(angle).expect("two lengths");
                assert!(side.convex == convex && (side.width - expected).abs() < 1e-12);
            }
        }
        // Where the chord at an angle meets no plane of the other face the width is not known: no place is ruled out.
        let own = BlendSection::EdgeChord(at_an_angle(SupportSide::Left, 0.4, 30.0));
        let side = Ball::of(&own, e).side(e, 5.0, (true, 0.3)).expect("the edge opens");
        assert_eq!(side.width, f64::INFINITY);
    }

    #[test]
    fn a_blend_reaches_as_far_from_its_edge_as_the_centre_of_its_ball_or_the_farther_contact_point_of_its_chord() {
        use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, SQRT_2};
        let ball = Extent::from(2.0);
        assert_eq!(ball.size(), 2.0);
        assert!((ball.distance_from_edge(FRAC_PI_2) - 2.0 * SQRT_2).abs() < 1e-12);
        assert_eq!(*ball.section(), BlendSection::circular(Law::Constant(2.0)));
        let lengths = Extent::Chord(EdgeChord::Lengths([0.5, 2.0]));
        for angle in [0.1, FRAC_PI_2, 3.0] {
            assert_eq!((lengths.size(), lengths.distance_from_edge(angle)), (2.0, 2.0));
        }
        assert_eq!(
            *lengths.section(),
            BlendSection::EdgeChord(EdgeChord::Lengths([0.5, 2.0]))
        );
        // At 60° between two planes at a right angle the other contact point lies √3 times as far as the given one;
        // where the chord misses the plane nothing bounds it.
        let angle = Extent::Chord(at_an_angle(SupportSide::Left, 1.0, 60.0));
        assert_eq!(angle.size(), 1.0);
        assert!((angle.distance_from_edge(FRAC_PI_2) - pm_numerics::sqrt(3.0)).abs() < 1e-12);
        assert_eq!(angle.distance_from_edge(FRAC_PI_4), f64::INFINITY);
    }

    /// The top edge of a box of 10 along x, between its front (y = 0) and its top (z = 10): convex, a right angle.
    fn box_edge(world: &mut World) -> EdgeId {
        let body = crate::boolean_tests::block(world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        crate::blend_tests::edge_between(world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0))
    }

    #[test]
    fn the_contact_curves_of_a_ball_in_a_right_angle_meet_the_edge_nowhere() {
        // Each contact point an eighth of a turn about the centre from the shoulder, on its side.
        let mut world = World::new();
        let edge = box_edge(&mut world);
        let e = world.edge(edge);
        let r = 2.0;
        let clearance = clearances(e, 5.0, r, true).expect("a ball in the corner");
        for c in clearance {
            assert!((c - std::f64::consts::FRAC_PI_4 * r).abs() < 1e-9, "{clearance:?}");
        }
        // Each contact is a full radius from the Edge in the plane of its support.
        let at = e.curve().eval(5.0);
        let tangent = e.curve().derivative(5.0).normalized().expect("straight Edge");
        for point in contact_points_at(e, 5.0, Extent::Ball(r).section(), true).expect("a ball in the corner") {
            assert!(((point - at).perpendicular_to(tangent).length() - r).abs() <= LINEAR_RESOLUTION);
        }
        // The band of a right angle is far wider than the zone where a contact curve could meet the edge: the opening
        // tells the side without a cross section, as the cross section does.
        let opening = opening(e, 5.0, r).expect("a right angle opens");
        assert!(opening.0, "convex");
        assert_eq!(side_at(e, 5.0, r, opening).map(|s| s.convex), Some(true));
    }

    #[test]
    fn a_contact_curve_can_meet_the_edge_only_within_the_second_order_of_the_ball_against_its_supports() {
        // On planes the ball alone bends, by 1/r: the zone is √(2 · tol · r) wide.
        let mut world = World::new();
        let edge = box_edge(&mut world);
        let e = world.edge(edge);
        let r = 2.0;
        let bound = search_bound(e, 5.0, r, true);
        let expected = pm_numerics::sqrt(2.0 * e.tolerance() * r);
        assert!((bound - expected).abs() < 1e-12, "{bound} against {expected}");
        assert_eq!(
            bound,
            search_bound(e, 5.0, r, false),
            "the same zone for a ball in the air"
        );
    }

    #[test]
    fn the_cross_section_where_a_blend_runs_out_closes_in_a_point_within_the_minimum_size_and_else_on_the_far_support()
    {
        let mut world = World::new();
        let edge = box_edge(&mut world);
        let e = world.edge(edge);
        let minimum = MIN_FEATURE_FACTOR * e.largest_tolerance();
        let [left, right] = support_lanes(e, true).map(|l| l.face().id());
        assert_eq!(closing(e, [0.0, 0.5], true), RunOut::Section(right));
        assert_eq!(closing(e, [0.5, 0.0], true), RunOut::Section(left));
        assert_eq!(closing(e, [0.0, minimum / 2.0], true), RunOut::Point);
        // At the minimum size within the tolerance the cross section is not surely longer: a point.
        assert_eq!(closing(e, [0.0, minimum], true), RunOut::Point);
        assert_eq!(closing(e, [0.0, 0.0], true), RunOut::Point);
    }

    #[test]
    #[should_panic(expected = "a contact point where the blend runs out lies on the edge")]
    fn a_cross_section_with_no_contact_point_on_the_edge_closes_no_run_out() {
        let mut world = World::new();
        let edge = box_edge(&mut world);
        let _ = closing(world.edge(edge), [0.5, 0.5], true);
    }

    #[test]
    fn a_cross_section_no_vertex_can_hold_closes_as_an_end_edge_also_within_the_minimum_size() {
        // An edge whose tolerance puts its minimum size above the largest local tolerance, which no vertex exceeds.
        let tol = 2e-4;
        let mut world = World::new();
        let edge = box_edge(&mut world);
        world.edge_mut(edge).set_tol(tol);
        let e = world.edge(edge);
        let minimum = MIN_FEATURE_FACTOR * e.largest_tolerance();
        assert!(minimum > MAX_LOCAL_TOL, "the minimum size of the test, {minimum}");
        let right = support_lanes(e, true)[1].face().id();
        // Surely below the bound with the tolerance of the edge: a vertex holds it, a point.
        assert_eq!(closing(e, [0.0, MAX_LOCAL_TOL - 2.0 * tol], true), RunOut::Point);
        // At the bound within the tolerance, and above it up to the minimum size: no vertex holds it, an end edge.
        assert_eq!(closing(e, [0.0, MAX_LOCAL_TOL], true), RunOut::Section(right));
        assert_eq!(
            closing(e, [0.0, (MAX_LOCAL_TOL + minimum) / 2.0], true),
            RunOut::Section(right)
        );
        // Surely longer than the minimum size: an end edge, as on every edge.
        assert_eq!(closing(e, [0.0, 2.0 * minimum], true), RunOut::Section(right));
    }

    #[test]
    fn a_place_whose_vertex_holds_a_point_is_apart_only_beyond_the_minimum_size_of_that_vertex() {
        let largest = LINEAR_RESOLUTION;
        let minimum = MIN_FEATURE_FACTOR * largest;
        let at = |x: f64, held: f64| Place {
            t: x,
            point: Vec3::new(x, 0.0, 0.0),
            held,
        };
        let end = at(0.0, 0.0);
        // A place that holds nothing beyond the tolerance of the edge: the minimum size of the edge decides.
        assert!(end.apart_from(&at(2.0 * minimum, 0.0), largest));
        assert!(
            !end.apart_from(&at(minimum, 0.0), largest),
            "at the minimum size: one place"
        );
        // A place whose vertex holds a point five times the tolerance wide is apart only beyond ten times that point.
        let held = 5.0 * largest;
        assert!(!end.apart_from(&at(2.0 * minimum, held), largest));
        assert!(end.apart_from(&at(12.0 * held, held), largest));
        assert!(at(12.0 * held, held).apart_from(&end, largest), "the same both ways");
        // A point narrower than the tolerance of the edge changes nothing against a place that holds none.
        for x in [minimum, 2.0 * minimum] {
            assert_eq!(
                end.apart_from(&at(x, largest / 2.0), largest),
                end.apart_from(&at(x, 0.0), largest)
            );
        }
    }

    /// The tolerance of the edge of [`crossed_cylinders`], ten times the linear resolution.
    const CROSSED_TOL: f64 = 1e-4;

    /// The radius of the round of the edge of [`crossed_cylinders`], a twentieth of that of the cylinders: the faces
    /// open by about 0.7 per unit of length near the tangent point, and a place where a contact curve leaves the edge
    /// lies about 4.5 · tol / r from it, apart from the vertex beyond the minimum size of the point it closes in,
    /// 10 · √10 · tol, for r below 0.14.
    const CROSSED_ROUND: f64 = 0.05;

    /// The gap between the faces of the tolerant edge of [`crossed_cylinders`]: their intersection lies gap / θ beside
    /// the edge where they open by θ, at the place where the band of the opening reaches the tolerance, θ = tol / r,
    /// five tolerances beside it. A ball grown from the edge reaches it there.
    const CROSSED_GAP: f64 = 5.0 * CROSSED_TOL * CROSSED_TOL / CROSSED_ROUND;

    /// What `op` makes of the cylinder of radius 1 about the z axis and the one of radius `r` about the line through
    /// (0, 1 − `r`, 0) along x, each 6 long: both are tangent at (0, 1, 0), the normal of both y, where intersection
    /// edges end. The body, one of these edges, and its parameters at (0, 1, 0) and a seventh of its range from there.
    fn touching_cylinders(world: &mut World, r: f64, op: crate::BoolOp) -> (BodyId, EdgeId, f64, f64) {
        let along = |origin: Vec3, axis: Vec3, x: Vec3| pm_geometry::Frame::new(origin, axis, x).expect("not parallel");
        let (up, across) = (Vec3::new(0.0, 0.0, -3.0), Vec3::new(-3.0, 1.0 - r, 0.0));
        let a = crate::boolean_tests::column_on(world, 1, along(up, Vec3::Z, Vec3::X), 1.0, 6.0);
        let b = crate::boolean_tests::column_on(world, 2, along(across, Vec3::X, Vec3::Y), r, 6.0);
        world.boolean(a, &[b], op).expect("two crossed cylinders");
        crate::boolean_tests::name_all(world);
        let top = Vec3::new(0.0, 1.0, 0.0);
        let edge = world
            .edges()
            .iter()
            .map(|(id, _)| id)
            .find(|&id| world.edge(id).vertices().any(|v| v.point().dist(top) < 1e-9))
            .expect("an intersection edge ends at the tangent point");
        let e = world.edge(edge);
        let (end, other) = if e.end().expect("vertices").point().dist(top) < 1e-9 {
            (e.t1(), e.t0())
        } else {
            (e.t0(), e.t1())
        };
        (a, edge, end, end + (other - end) / 7.0)
    }

    /// The union of the cylinders of radius 1 about the z and the x axis ([`touching_cylinders`]): their four
    /// intersection edges, concave, run from (0, −1, 0) to (0, 1, 0), where the cylinders are tangent. The surface of
    /// the first face of the edge returned is moved by `gap` along y, and that edge gets the tolerance
    /// [`CROSSED_TOL`]: it lies within it on both faces, but off their intersection, which then bypasses (0, 1, 0) at
    /// the distance √(2·`gap`), gap / θ beside the edge where the faces open by θ. What [`touching_cylinders`] returns.
    fn crossed_cylinders(world: &mut World, gap: f64) -> (BodyId, EdgeId, f64, f64) {
        let (body, edge, end, next) = touching_cylinders(world, 1.0, crate::BoolOp::Unite);
        let face = world
            .edge(edge)
            .lanes()
            .next()
            .expect("an edge of two faces")
            .face()
            .id();
        let moved = world
            .face(face)
            .surface()
            .transformed(&Transform::from_translation(Vec3::new(0.0, gap, 0.0)));
        world.face_mut(face).set_surface(moved);
        world.edge_mut(edge).set_tol(CROSSED_TOL);
        (body, edge, end, next)
    }

    /// Both ways in which a blend may close where its faces are tangent within the tolerance of the edge only.
    const BOTH_WAYS: [TangentEnds; 2] = [TangentEnds::Told, TangentEnds::Closed];

    /// [`meeting_near_end`] for a blend that closes as `ends` says, and whether it noted an end that the faces do not
    /// tell.
    fn meets(
        e: EdgeRef<'_>,
        at: (f64, f64),
        ball: &Ball<'_>,
        convex: bool,
        ends: TangentEnds,
    ) -> (Result<Meeting, BlendError>, bool) {
        let untold = Cell::new(false);
        let rule = TangentRule::new(ends, &untold);
        let [(end, opens), (next, beside)] = [at.0, at.1].map(|t| (t, opening(e, t, ball.lever)));
        let opens = opening_at_end(e, (end, opens), beside, ball, rule);
        let met = meeting_near_end(e, (end, opens), (next, convex), ball, rule);
        (met, untold.get())
    }

    /// The parameter of the edge of [`crossed_cylinders`] that lies `distance` before its end `top`, from which `next`
    /// lies towards its middle.
    fn before_the_top(e: EdgeRef<'_>, (top, next): (f64, f64), distance: f64) -> f64 {
        top + (next - top) * distance / e.curve().eval(top).dist(e.curve().eval(next))
    }

    #[test]
    fn a_tangent_end_of_an_edge_on_the_intersection_of_its_faces_is_where_both_contact_curves_meet_it() {
        let mut world = World::new();
        let (_, edge, top, next) = crossed_cylinders(&mut world, 0.0);
        let e = world.edge(edge);
        assert!(opening(e, top, CROSSED_ROUND).is_none(), "tangent at the top");
        assert_eq!(
            opening(e, next, CROSSED_ROUND).map(|(convex, _)| convex),
            Some(false),
            "concave below"
        );
        for ends in BOTH_WAYS {
            assert!(matches!(
                meets(e, (top, next), &Ball::constant(CROSSED_ROUND), false, ends),
                (Ok(Meeting::AtEnd(RunOut::Tangent)), false)
            ));
        }
    }

    /// How far before the point where the cylinders of [`crossed_cylinders`] are tangent a range ends that ends where
    /// they are tangent within the tolerance of the edge only: there they open by about 7·10⁻⁴, less than tol / r =
    /// 2·10⁻³, and the band is 3.5·10⁻⁵ wide.
    const SHORT_OF_TANGENT: f64 = 1e-3;

    #[test]
    fn a_round_closes_where_the_faces_lack_an_angle_to_be_tangent_that_the_tolerance_of_the_edge_holds() {
        // The faces cross beside the edge, by 1.1·10⁻⁴ where they open by the angle of `run_out_opening`, 3·10⁻³, and
        // by more the less they open: 5·10⁻⁴ where the range ends short of the tangent point, five times the tolerance
        // of the edge. By 3.5·10⁻⁷ alone they leave each other there, and which side of the edge a contact point lies
        // on says nothing. The ball is asked where it does: there both lie on the edge within its tolerance, and the
        // band closes at the end of the range as it does at the tangent point. Up to it the band lies on both faces.
        let gap = 0.35 * CROSSED_GAP;
        let mut world = World::new();
        let (_, edge, top, next) = crossed_cylinders(&mut world, gap);
        let e = world.edge(edge);
        let ball = Ball::constant(CROSSED_ROUND);
        let along = |distance: f64| before_the_top(e, (top, next), distance);
        for (distance, lacking) in [(0.0, 0.0..1e-9), (SHORT_OF_TANGENT, 3e-4..run_out_opening())] {
            let end = along(distance);
            assert!(opening(e, end, CROSSED_ROUND).is_none(), "tangent within the tolerance");
            let lacks = e.opening(end).abs();
            assert!(lacking.contains(&lacks), "{distance} before the tangent point: {lacks}");
            let met = meets(e, (end, next), &ball, false, TangentEnds::Closed);
            assert!(
                matches!(met, (Ok(Meeting::AtEnd(RunOut::Tangent)), false)),
                "{distance} before the tangent point: {met:?}"
            );
            let (range, run_outs) = if end < next {
                ((end, next), [Some(RunOut::Tangent), None])
            } else {
                ((next, end), [None, Some(RunOut::Tangent)])
            };
            let section = Extent::Ball(CROSSED_ROUND).section();
            let along_edges = Continuations::closing(TangentEnds::Closed);
            let request = BandRequest::new(e, range, section, false, run_outs, &along_edges);
            let band = edge_blend(&world, edge, request, &along_edges).expect("the band up to the end");
            assert_eq!(band.ends, run_outs);
            for (side, lane) in [SupportSide::Left, SupportSide::Right]
                .into_iter()
                .zip(support_lanes(e, false))
            {
                let contact = band
                    .blended
                    .contact(side, range.0, range.1)
                    .expect("a contact curve up to the end");
                let support = lane.face().surface();
                for before in [0.0, 1e-3, 2e-3, 3e-3, 4e-3, 6e-3, 1e-2, 0.1] {
                    let point = contact.curve.eval(along(distance + before));
                    let near = support.uv_of(point, pm_numerics::Vec2::ZERO).expect("a cylinder");
                    let off = point.dist(support.eval(near.x, near.y));
                    assert!(
                        off <= gap + FIT_ACCURACY,
                        "{before} before an end {distance} short of the tangent point: {off:e} off a face"
                    );
                }
            }
        }
    }

    #[test]
    fn as_the_faces_tell_a_ball_is_asked_closer_to_an_end_where_they_are_tangent_within_the_tolerance_of_the_edge_only()
    {
        // Where the faces open by the angle of `run_out_opening`, 3·10⁻³, both contact points lie on the edge within
        // its tolerance; where the band closes, at 2·10⁻³, one lies beyond it. Up to the tangent point the ball is
        // asked at the first place. Up to an end before it the faces lack more than the accuracy of a fit to be
        // tangent, and as they tell a round ends where that contact point meets the edge.
        let mut world = World::new();
        let (_, edge, top, next) = crossed_cylinders(&mut world, 0.35 * CROSSED_GAP);
        let e = world.edge(edge);
        let round = Ball::constant(CROSSED_ROUND);
        let before = before_the_top(e, (top, next), SHORT_OF_TANGENT);
        let met = meets(e, (top, next), &round, false, TangentEnds::Told);
        assert!(matches!(met, (Ok(Meeting::AtEnd(RunOut::Tangent)), false)), "{met:?}");
        let met = meets(e, (before, next), &round, false, TangentEnds::Told);
        assert!(
            matches!(met, (Ok(Meeting::Inside { tangent: true, .. }), true)),
            "{met:?}"
        );
    }

    #[test]
    fn a_conic_ends_where_a_contact_point_meets_the_edge_before_an_end_where_the_faces_are_tangent() {
        // It has no limit where the faces become tangent. So it is asked where its band closes to the tolerance of the
        // edge, also up to the tangent point itself and whichever way a blend may close there, and one of its contact
        // points lies beyond the edge there. No way to close is left out by that.
        let mut world = World::new();
        let (_, edge, top, next) = crossed_cylinders(&mut world, 0.35 * CROSSED_GAP);
        let e = world.edge(edge);
        let conic = BlendSection::conic(Law::Constant(CROSSED_ROUND), Law::Constant(0.5));
        let before = before_the_top(e, (top, next), SHORT_OF_TANGENT);
        for ball in [Ball::of(&conic, e), Ball::constant(CROSSED_ROUND).sized_as(&conic, e)] {
            for end in [top, before] {
                for ends in BOTH_WAYS {
                    let met = meets(e, (end, next), &ball, false, ends);
                    assert!(
                        matches!(met, (Ok(Meeting::Inside { tangent: true, .. }), false)),
                        "{met:?}"
                    );
                }
            }
        }
    }

    #[test]
    fn a_blend_has_no_end_where_its_cross_section_is_neither_a_point_nor_long_enough_for_an_edge() {
        // A contact curve meets the edge 2.3·10⁻³ before the point where the faces are tangent, where they open by
        // about 3·10⁻³ and the cross section is about 9·10⁻⁴ wide: more than a vertex holds, less than ten times the
        // tolerance of the edge. The faces tell no other end, and the round closes at the end of the range, where its
        // band is as wide as that tolerance.
        let (radius, tol) = (0.3, 2.0 * CROSSED_TOL);
        let opens = 3e-3;
        let mut world = World::new();
        let (_, edge, top, next) = crossed_cylinders(&mut world, radius * opens * opens / 2.0);
        world.edge_mut(edge).set_tol(tol);
        let e = world.edge(edge);
        let (end, ball) = (before_the_top(e, (top, next), 4.5e-4), Ball::constant(radius));
        assert!(
            opening(e, end, radius).is_none(),
            "tangent within the tolerance of the edge"
        );
        let met = meets(e, (end, next), &ball, false, TangentEnds::Told);
        let (Ok(Meeting::Inside { width, .. }), true) = met else {
            panic!("a contact curve meets the edge before the end, got {met:?}");
        };
        assert!((width - radius * opens).abs() < 0.1 * radius * opens, "{width}");
        assert!(!is_point(e, width) && !is_end_edge(e, width));
        assert!(is_end_edge(e, MIN_FEATURE_FACTOR * tol) && is_end_edge(e, 1.01 * MIN_FEATURE_FACTOR * tol));
        assert!(!is_end_edge(e, 0.99 * MIN_FEATURE_FACTOR * tol));
        let middle = (e.t0() + e.t1()) / 2.0;
        let range = (end.min(middle), end.max(middle));
        let checked = |ends: TangentEnds| {
            let untold = Cell::new(false);
            let rule = TangentRule::new(ends, &untold);
            let section = BlendSection::circular(Law::Constant(radius));
            let checked = check_for(&section, &world, edge, range, &ball, Some(radius), rule);
            (checked, untold.get())
        };
        let (told, untold) = checked(TangentEnds::Told);
        let refused = matches!(told, Err(BlendError::Unsupported(BlendUnsupported::RunOut(id))) if id == edge);
        assert!(refused && untold, "{told:?}");
        let (Ok(Checked::Opens(opening)), false) = checked(TangentEnds::Closed) else {
            panic!("the round closes at the end");
        };
        assert!(opening.run_outs.contains(&Some(RunOut::Tangent)), "{opening:?}");
    }

    /// The face beside the edge of [`edge_beside_a_patch`].
    #[derive(Clone, Copy)]
    struct Patch {
        /// The angle it lacks to be tangent to the top at x = 0.
        lacks: f64,
        /// How much it is bent across the edge at x = 0.
        bent: f64,
        /// How far it lies above the edge.
        lifted: f64,
    }

    /// The angle a patch lacks to be tangent to the top at which the band of a ball of radius 1 is half as wide as the
    /// tolerance of the edge, [`CROSSED_TOL`].
    const PATCH_LACKING: f64 = 0.5 * CROSSED_TOL;

    /// The opening of the faces of the edge of [`edge_beside_a_patch`] by x², beyond what the patch lacks at x = 0: at
    /// x = 1 they open by about the angle of [`run_out_opening`], 3·10⁻³.
    const PATCH_OPENS: f64 = 3.1e-3;

    /// Up to which x the patch of [`edge_beside_a_patch`] is bent.
    const PATCH_BENT: f64 = 0.5;

    /// The edge of [`box_edge`], along x from 0 to 10, with the tolerance [`CROSSED_TOL`] and `patch` in place of the
    /// front: at the distance w beyond the edge it lies θ·w + c·w² below the plane of the top, less what it is lifted,
    /// where the faces open by θ = [`Patch::lacks`] + [`PATCH_OPENS`] · x² and the patch is bent by c = [`Patch::bent`]
    /// · (1 − x / [`PATCH_BENT`])³ up to x = [`PATCH_BENT`] and by 0 beyond. A ball of radius r in the box touches the
    /// top and the patch beside the edge only where 2·c·r < 1: elsewhere the patch is bent more than the ball there.
    fn edge_beside_a_patch(world: &mut World, patch: Patch) -> EdgeId {
        use pm_geometry::{KnotVector, Line2, NurbsSurface, PCurve};
        use pm_numerics::Vec2;
        use pm_topology::Facing;
        const LENGTH: f64 = 10.0;
        let edge = box_edge(world);
        let e = world.edge(edge);
        let front = e
            .faces()
            .find(|f| f.lanes().all(|l| l.start_vertex().expect("a vertex").point().y < 1.0))
            .expect("the front");
        // Its normal u × v is that of the top for v against the way beyond the edge, as for a face that faces outwards.
        let along_v = match front.facing() {
            Facing::Outward => -1.0,
            Facing::Inward => 1.0,
        };
        let (lane, front) = (e.lane_in(front.id()).expect("a lane of the edge").id(), front.id());
        // The control values over x of θ and c, of degree 3 with a knot at PATCH_BENT, and of x itself: each the polar
        // form at three knots in a row, the mean of these knots for x and that of their products for x².
        let (across_knots, square) = (PATCH_BENT * LENGTH, LENGTH * LENGTH);
        let x = [
            0.0,
            PATCH_BENT,
            PATCH_BENT + LENGTH,
            PATCH_BENT + 2.0 * LENGTH,
            3.0 * LENGTH,
        ]
        .map(|sum| sum / 3.0);
        let opens = [0.0, 0.0, across_knots, 2.0 * across_knots + square, 3.0 * square]
            .map(|sum| patch.lacks + PATCH_OPENS * sum / 3.0);
        let bend = [patch.bent, 0.0, 0.0, 0.0, 0.0];
        let edge_height = LENGTH + patch.lifted;
        // Those over w from −10 to 10 of 1, w and w², of degree 2 without a knot.
        let across = [
            (-LENGTH, LENGTH * LENGTH),
            (0.0, -LENGTH * LENGTH),
            (LENGTH, LENGTH * LENGTH),
        ];
        let points = (0..x.len())
            .flat_map(|i| {
                let across = if along_v > 0.0 {
                    across
                } else {
                    [across[2], across[1], across[0]]
                };
                across.map(|(w, squared)| Vec3::new(x[i], -w, edge_height - opens[i] * w - bend[i] * squared))
            })
            .collect();
        let knots =
            |degree, values: &[f64]| Arc::new(KnotVector::new(degree, values.to_vec(), false).expect("clamped"));
        let patch = NurbsSurface::new(
            knots(3, &[0.0, 0.0, 0.0, 0.0, PATCH_BENT, LENGTH, LENGTH, LENGTH, LENGTH]),
            knots(2, &[-LENGTH, -LENGTH, -LENGTH, LENGTH, LENGTH, LENGTH]),
            points,
            Vec::new(),
        )
        .expect("regular");
        let on_patch = |t: f64| Vec2::new(world.edge(edge).curve().eval(t).x, 0.0);
        let pcurve = PCurve::Line2(Line2::new(on_patch(0.0), on_patch(1.0) - on_patch(0.0)));
        world.face_mut(front).set_surface(Surface::Nurbs(Arc::new(patch)));
        world.lane_mut(lane).set_pcurve(pcurve);
        world.edge_mut(edge).set_tol(CROSSED_TOL);
        edge
    }

    #[test]
    fn a_tangent_end_beside_which_no_ball_fits_is_told_by_the_ball_where_the_faces_open() {
        // Tangent at x = 0 within the tolerance of the edge. Where the band closes to that tolerance, at x = 0.13, the
        // patch is bent more than the ball beside the edge, and the solve finds none. With the bend gone at x = 1,
        // where the faces open by the angle of `run_out_opening`, the ball there tells that no contact curve meets the
        // edge.
        let mut world = World::new();
        let patch = Patch {
            lacks: PATCH_LACKING,
            bent: 2.0,
            lifted: 0.0,
        };
        let edge = edge_beside_a_patch(&mut world, patch);
        let e = world.edge(edge);
        let at = |x: f64| e.curve().project(Vec3::new(x, 0.0, 10.0), e.t0(), e.t1()).0;
        let ball = Ball::constant(1.0);
        assert!(opening(e, at(0.0), 1.0).is_none(), "tangent within the tolerance");
        let closed = sqrt((CROSSED_TOL - PATCH_LACKING) / PATCH_OPENS);
        assert!((ball.arc(e, at(closed)) - CROSSED_TOL).abs() < 1e-9);
        assert!(
            clearances(e, at(closed), 1.0, true).is_err(),
            "no ball where the band closes"
        );
        let met = meets(e, (at(0.0), at(2.0)), &ball, true, TangentEnds::Closed);
        assert!(matches!(met, (Ok(Meeting::AtEnd(RunOut::Tangent)), false)), "{met:?}");
        // The faces themselves tell no end: the ball that would is not found.
        let met = meets(e, (at(0.0), at(2.0)), &ball, true, TangentEnds::Told);
        assert!(
            matches!(met, (Err(BlendError::Unsupported(BlendUnsupported::RunOut(_))), true)),
            "{met:?}"
        );
    }

    #[test]
    fn a_blend_ends_where_a_contact_point_passes_the_edge_as_both_faces_tell_whichever_way_it_closes() {
        // A patch lifted by g meets the top g / θ beside the edge where the faces open by θ. The contact points of a
        // ball of radius 1 lie θ / 2 on either side of that place, so the one on the top passes the edge where
        // θ² / 2 = g, and lies beyond it from there to the end. The last place at which the faces tell it is where
        // they open by 3.2·10⁻³. A patch lifted by 2·10⁻⁶ has it pass nearer to the end: at the end the faces are
        // tangent, and the blend closes there; only where they lack an angle there, and the blend closes as they tell,
        // the ball is asked nearer to the end, and the blend ends before. A patch lifted by up to the tolerance of
        // the edge has it pass farther from the end, and the blend ends there in either way.
        for (part, lacks, ends_before) in [
            (0.02, PATCH_LACKING, [true, false]),
            (0.02, 0.0, [false, false]),
            (0.5, PATCH_LACKING, [true, true]),
            (0.5, 0.0, [true, true]),
            (1.0, PATCH_LACKING, [true, true]),
            (1.0, 0.0, [true, true]),
        ] {
            let lifted = part * CROSSED_TOL;
            let mut world = World::new();
            let patch = Patch {
                lacks,
                bent: 0.0,
                lifted,
            };
            let edge = edge_beside_a_patch(&mut world, patch);
            let e = world.edge(edge);
            let at = |x: f64| e.curve().project(Vec3::new(x, 0.0, 10.0), e.t0(), e.t1()).0;
            let opens = sqrt(2.0 * lifted);
            let passes = sqrt((opens - lacks) / PATCH_OPENS);
            for (ends, before) in BOTH_WAYS.into_iter().zip(ends_before) {
                let (met, untold) = meets(e, (at(0.0), at(5.0)), &Ball::constant(1.0), true, ends);
                match met {
                    Ok(Meeting::Inside {
                        t,
                        width,
                        tangent: true,
                    }) if before => {
                        let x = e.curve().eval(t).x;
                        assert!((x - passes).abs() < 1e-3 * passes, "{part}: {x} for {passes}");
                        assert!((width - opens).abs() < 1e-3 * opens, "{part}: {width} for {opens}");
                    }
                    Ok(Meeting::AtEnd(RunOut::Tangent)) if !before => {}
                    met => panic!("{part}, {lacks}, {ends:?}: {met:?}"),
                }
                let asked_nearer = ends == TangentEnds::Told && lacks > 0.0;
                assert_eq!(untold, asked_nearer, "{part}, {lacks}, {ends:?}");
            }
        }
    }

    #[test]
    fn an_end_at_which_the_faces_open_to_the_other_side_by_a_point_is_tangent_for_a_blend_that_closes_there() {
        // At the end the faces open to the other side by the angle a, the band of a ball of radius 1 is a wide there,
        // and they turn at x = √(a / 3.1·10⁻³). A band of twice the tolerance of the edge is a point.
        for (turned, is_a_point) in [(2.0 * CROSSED_TOL, true), (20.0 * CROSSED_TOL, false)] {
            let mut world = World::new();
            let patch = Patch {
                lacks: -turned,
                bent: 0.0,
                lifted: 0.0,
            };
            let edge = edge_beside_a_patch(&mut world, patch);
            let e = world.edge(edge);
            assert_eq!(is_point(e, turned), is_a_point);
            let at = |x: f64| e.curve().project(Vec3::new(x, 0.0, 10.0), e.t0(), e.t1()).0;
            assert_eq!(opening(e, at(0.0), 1.0).map(|(convex, _)| convex), Some(false));
            let turns = sqrt(turned / PATCH_OPENS);
            for ends in BOTH_WAYS {
                let (met, untold) = meets(e, (at(0.0), at(5.0)), &Ball::constant(1.0), true, ends);
                let closes = is_a_point && ends == TangentEnds::Closed;
                match met {
                    Ok(Meeting::AtEnd(RunOut::Tangent)) if closes => {}
                    Ok(Meeting::Turns(t)) if !closes => {
                        let x = e.curve().eval(t).x;
                        assert!((x - turns).abs() < 1e-3 * turns, "{x} for {turns}");
                    }
                    met => panic!("{turned}, {ends:?}: {met:?}"),
                }
                assert_eq!(untold, is_a_point && !closes, "{turned}, {ends:?}");
            }
            // A conic does not close where the faces are tangent: it is taken as it is found in either way.
            let conic = BlendSection::conic(Law::Constant(1.0), Law::Constant(0.5));
            for ends in BOTH_WAYS {
                let met = meets(e, (at(0.0), at(5.0)), &Ball::of(&conic, e), true, ends);
                assert!(matches!(met, (Ok(Meeting::Turns(_)), false)), "{ends:?}: {met:?}");
            }
        }
    }

    #[test]
    fn a_tangent_end_beside_which_no_ball_fits_where_the_faces_open_has_no_run_out() {
        // The common part of cylinders of the radii 1 and 0.5 that are tangent at one point: a ball between both sizes
        // touches the wide one from inside anywhere, but the narrow one, which it does not fit into, at that point
        // alone.
        let mut world = World::new();
        let (_, edge, top, next) = touching_cylinders(&mut world, 0.5, crate::BoolOp::Intersect);
        let e = world.edge(edge);
        assert_eq!(
            opening(e, next, 0.7).map(|(convex, _)| convex),
            Some(true),
            "convex below"
        );
        assert!(opening(e, top, 0.7).is_none(), "tangent at the top");
        for ends in BOTH_WAYS {
            let (met, untold) = meets(e, (top, next), &Ball::constant(0.7), true, ends);
            assert!(
                matches!(met, Err(BlendError::Unsupported(BlendUnsupported::RunOut(id))) if id == edge),
                "{met:?}"
            );
            assert!(!untold, "the other way asks the ball at the same place");
        }
    }

    #[test]
    fn a_contact_curve_leaves_an_edge_beside_the_intersection_of_its_faces_before_their_tangent_end() {
        let mut world = World::new();
        let (body, edge, top, next) = crossed_cylinders(&mut world, CROSSED_GAP);
        let e = world.edge(edge);
        assert!(opening(e, top, CROSSED_ROUND).is_none(), "tangent at the top");
        let ball = Ball::constant(CROSSED_ROUND);
        // The faces are tangent within the accuracy of a fit: both ways ask the ball at the same place.
        let [met, closing] = BOTH_WAYS.map(|ends| {
            let (met, untold) = meets(e, (top, next), &ball, false, ends);
            let Ok(Meeting::Inside {
                t,
                width,
                tangent: true,
            }) = met
            else {
                panic!("a contact curve crosses the edge before the top, got {met:?}");
            };
            assert!(!untold, "{ends:?}");
            (t, width)
        });
        assert_eq!(met, closing);
        let (t, width) = met;
        // There the contact curve meets the edge: one contact point on it within its tolerance, none beyond it, and
        // the cross section as wide as both clearances.
        let tol = e.tolerance();
        let at = clearances(e, t, CROSSED_ROUND, false).expect("a ball at the place");
        assert!(at.iter().any(|&c| classify(c, tol) == Comparison::Within), "{at:?}");
        assert!(at.iter().all(|&c| classify(c, tol) != Comparison::Less), "{at:?}");
        assert!((at[0] + at[1] - width).abs() < 1e-12);
        // The place lies inside, surely farther from the top than the minimum size: phase A splits the edge there.
        let (place, end) = (Place::where_one_meets(e, t, width), Place::on(e, top, 0.0));
        assert!(place.apart_from(&end, e.largest_tolerance()));
        let (chains, splits) = defined(&mut world, body, edge, CROSSED_ROUND);
        assert!(chains.is_ok(), "{chains:?}");
        assert_eq!(splits.len(), 1);
        let pieces = &splits[0].pieces;
        assert!(
            pieces
                .iter()
                .any(|&piece| world.edge(piece).vertices().any(|v| v.point().dist(place.point) < 1e-9)),
            "a piece ends at the place"
        );
    }

    #[test]
    fn a_tangent_end_within_the_tolerance_only_refuses_neither_a_round_nor_a_curvature_section() {
        // Both contact points come together at the end within the tolerance of the edge, and a little before it one of
        // them crosses the edge. A round ends at the crossing or closes at the end, as it is asked to. The conic and
        // the curvature-continuous section would close in a pole at the end: they stop at the crossing either way.
        let mut world = World::new();
        let (_, edge, top, next) = crossed_cylinders(&mut world, 0.35 * CROSSED_GAP);
        let e = world.edge(edge);
        let point = |t: f64| e.curve().eval(t);
        let before = top + (next - top) * SHORT_OF_TANGENT / point(top).dist(point(next));
        let middle = (e.t0() + e.t1()) / 2.0;
        let range = (before.min(middle), before.max(middle));
        let curves = [
            BallCurve::Arc,
            BallCurve::Conic {
                rho: Law::Constant(0.5),
            },
            BallCurve::Curvature { shape: 0.5, g3: false },
        ];
        for (curve, ends) in curves
            .into_iter()
            .flat_map(|curve| BOTH_WAYS.map(|ends| (curve.clone(), ends)))
        {
            let section = BlendSection::Ball {
                size: BallSize::Radius(Law::Constant(CROSSED_ROUND)),
                curve,
            };
            let (ball, untold) = (Ball::of(&section, e), Cell::new(false));
            let rule = TangentRule::new(ends, &untold);
            match check_for(&section, &world, edge, range, &ball, Some(CROSSED_ROUND), rule) {
                Ok(Checked::RunsOutAt { places, .. }) if !(section.is_ball_arc() && rule.closes()) => {
                    assert_eq!(places.len(), 1, "{section:?}: {places:?}");
                    let clearance = clearances(e, places[0].t, CROSSED_ROUND, false).expect("a ball at the place");
                    let on_the_edge = |&c: &f64| classify(c, e.tolerance()) == Comparison::Within;
                    assert!(clearance.iter().any(on_the_edge), "{section:?}: {clearance:?}");
                    assert_eq!(untold.get(), section.is_ball_arc(), "{section:?}");
                }
                Ok(Checked::Opens(opens)) if section.is_ball_arc() && rule.closes() => {
                    assert!(opens.run_outs.contains(&Some(RunOut::Tangent)), "{opens:?}");
                    assert!(!untold.get());
                }
                other => panic!("{section:?} closed as {ends:?}: {other:?}"),
            }
        }
    }
}
