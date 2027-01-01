//! The blend: rounds edges of a body with a rolling ball, all chains of one call together. A blend is a sheet sewn
//! into the body: first the sheet, the body untouched; then everything the sheet touches is cut against it; faces grow
//! or shrink up to the sheet; and which pieces stay follows from every edge having two lanes.
//!
//! | Phase | What | Module |
//! |---|---|---|
//! | A Definition | edges checked, their opening, chains along tangential edges, the rounds | `definition` |
//! | B Geometry | per edge the blend surface, its contact curves traced, the corner spheres, the sheet | `trace` |
//! | C Sewing | the rim of the sheet as edges, cuts, groups, supports imprinted, faces rerouted, pieces chosen | `stitch` |
//! | D Check | `check_topology` | here |
//!
//! One pipeline for every blend: a folded blend surface (a cylinder, torus or sphere where the edge and its supports
//! keep their shape along it, and the sphere of a ball that stands still on a closed edge) differs from a procedural
//! one only in its geometry, which makes its intersections cheaper; the topology does not know the difference.
//!
//! Where chains of different convexity end at a vertex, or their strips overlap, the operation runs in two rounds:
//! first the chains of one convexity through B, C and D, then those of the other on the result, which sees the blend
//! faces of the first as ordinary faces with smooth edges. The first round splits edges of the second and removes
//! their parts in its strips; the second round builds its chains anew from the surviving pieces, which [`Lineage`]
//! maps back to the edges of the call, and propagates them over the tangential edges the first round created (the
//! arc in which the floor caps a convex round at the foot of a web) and, where the options ask for the body as the
//! rounds leave it ([`Propagation`]), over every edge that continues them tangentially now. A single round whose sewing finds no closed faces
//! may be run again in rounds of its own: chains of different convexity, or a chain on a surface it shares with another
//! ([`arranged`]). Where it still fails on an older round in the way of its ball, that round is taken out and built
//! again after the new one, as one more round ([`reblend`]).
//!
//! The faces of a blend record the call that built them ([`BlendCall`]): its number among those of the body, how its
//! corners were to be, what was to happen at an overflow, and which convexity went first. A blend taken out of a body
//! is built again by the same procedure as that same call ([`blend_again`]), so that it decides what it decided.
//!
//! The Body keeps its ID and name. The operation retains the input World until the final round succeeds.
//! Every failed attempt leaves the caller with that same version, including after partial writes in sewing.
//!
//! # Limits
//!
//! What the operation does not resolve yet fails with [`BlendError::Unsupported`] naming what is missing, never with
//! a wrong body:
//!
//! - **Corner faces** only where a sphere fits: three or more blends of the same convexity and one constant radius at a
//!   vertex whose sharp edges are all blended, the point at the radius from all its faces. The final edge can complete
//!   two earlier cylindrical rounds of the same circular section: their axes determine the sphere, and its contact
//!   arcs replace their mitre through the same imprint and strip selection. Where none fits the corner
//!   needs the setback patch ([`BlendUnsupported::Vertex`]), unless the options ask for mitres there.
//! - **Support:** a contact curve that crosses a smooth edge changes its support there, on the edge or in the
//!   extension beyond the end of the chain: the piece goes on on the face beyond; through a vertex of the support on
//!   the face its continuation enters there, if every edge it crosses on the way is smooth. Over a sharp edge the table
//!   of overflows may give a cliff edge: the ball rolls along that edge. At a joint of tangential edges the support may change across the smooth edge
//!   through the vertex (the lines and arcs of a rounded rim): the contact curves meet on that edge.
//! - **Continuation of an edge** (the anchor `Beyond`): built where a contact curve stays on its support beyond the
//!   end of its chain and the continuation of the edge of the support at the vertex ends it (the cap that grows at
//!   the inner corner of an L, B4). The continuation is the cut of the face beyond that edge with the support; where
//!   the support goes on past the vertex with no edge of its own there but along the chain (a saddle: the edge goes
//!   on straight with the other convexity), the face beyond the edge of the other support at the vertex grows along
//!   its cut with the support from the vertex instead. An edge whose vertex lies in the strip is not extended up to
//!   the sheet: the wall of a boss in the strip fails with [`BlendError::Unclosed`].
//! - **Ends no face caps**, the fallback after the search for a cap (B4): where no face at the vertex crosses the
//!   band of the sheet within its reach and a contact curve stays on its support (the arc of a D-shaped boss whose
//!   lines meet it at a kink, an edge that runs onto the rim of a hole narrower than the radius), the blend ends at
//!   its cross section at the vertex, closed by a planar end face ([`BlendCell::End`], `BlendKind::End`), or by the
//!   face that lies flush with the cross section there, which grows over it.
//! - **A second rim** between the supports of a chain that nobody chose, where the ball does not fit between it and the
//!   chain: the blend fails with [`BlendError::TakesAnotherEdge`]. At an open end it could also end before that rim.
//! - **Full rounds** only for folded blends: two contact curves that lie on each other share one curve where their
//!   parameters are related affinely, also along a part of one of them that ends at corners of the other; elsewhere
//!   [`BlendUnsupported::Strip`].
//! - **Ring edges** whose closed contact curve crosses the boundary of its support or another contact curve are split
//!   at corners around its period; a contact point at a pole outside its support, or a ball that rolls along a cliff
//!   edge while another contact curve meets it, stays [`BlendUnsupported::Ring`]. A ring edge whose contact curves stay
//!   inside or outside their supports or lie on a ring edge of them becomes an annulus.
//! - **Runouts** where a contact curve meets the edge (`PieceEnd::RunOut`): where the supports become tangent at an end
//!   of an edge, both contact curves meet in the vertex, and the band closes there: that of an arc in the limit of its
//!   cross section, that of a conic or a curvature-continuous section in a pole. Where the
//!   opening changes its sign inside an edge, phase A splits the edge at the zero, and the pieces run out there, each
//!   for itself: a run-out is no joint. Where an edge leaves the intersection of its faces within its tolerance, one
//!   contact curve crosses it while the supports still open: phase A splits the edge there, the stretch beyond stays
//!   sharp, and the piece ends at the cross section through the new vertex, closed in a point within the minimum size,
//!   otherwise by its cross curve as an edge on the other support. An opening that vanishes inside an edge without
//!   changing its sign, or over more than an end, a contact curve that crosses the edge and back, and one that meets it
//!   alone within the minimum size of a vertex stay [`BlendUnsupported::RunOut`].
//! - **Folds:** a band that folds over itself is trimmed only where it folds beyond the axis of a folded blend, a
//!   lemon torus, a sphere or a cone between two joints of its chain (an arc more tightly curved than the blend is
//!   wide): the band ends at its apex on the axis and the blends beside it meet each other beyond it
//!   (`trace::trimmed_folds`). Where those blends do not meet, fold themselves or change their support on the side of
//!   the fold, where the arc ends the chain, and where any other band folds, [`BlendUnsupported::Fold`]. Only where the
//!   blend goes forward nowhere on its chain, as around a circle smaller than it is wide, a fold is
//!   [`BlendError::NoSection`].
//! - **Creases across a chain:** where an edge goes on almost along itself at a vertex and both of its faces end there
//!   in a slight crease (a twisted sweep at a jump of the curvature of its path), the contact curves of both sides
//!   cross the edges of the crease at different places. At a valley the blends and the faces cut each other in curves
//!   that close; at a ridge the ball rolls over the crease, and a gap stays that needs a patch of its own. The plane of
//!   a cross section does not close it either: it leans against the edges of the crease by the twist, so that the
//!   contact curves leave their supports before they reach it. [`BlendUnsupported::Crease`].
//! - **Conic cross sections** fold only, to the extrusion or the sweep of their arc along a line or about the axis of a
//!   circle: where the blend needs the procedural surface (an edge or a support without the symmetry, a change of
//!   support) it fails with [`BlendUnsupported::Surface`], and where three or more meet at a corner whose sharp edges
//!   they all are, with [`BlendUnsupported::Vertex`]; no sphere and no flat corner fits them.
//! - **Options:** propagation, the style of corners, the order of rounds, the policy of overflows and the cliff
//!   edges; setbacks join with the setback patch.
//! - **Errors of the second round** name the edges and vertices of the call where the second round works on their
//!   pieces or on vertices that stand for them; an edge or face the first round created is named as it is, and the
//!   feature finds no name for it.

mod cap;
mod chamfer_corner;
mod chord;
mod course;
mod definition;
mod interrupted;
mod reblend;
mod rims;
mod second_rim;
mod sheet;
mod sheet_body;
mod stitch;
mod trace;
mod wall;

use std::cell::Cell;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use pm_errors::{Bug, BugKind};
use pm_face_algorithms::pair_tolerance;
use pm_face_algorithms::{FaceAlgorithmsBodyRef, FaceAlgorithmsEdgeRef};
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{IntersectionError, RowsBeyond};
use pm_geometry::{BlendSection, Coincidence, DomainLimit, Surface, SurfaceEval};
use pm_geometry::{CurveEval, SectionStop, WIDE_KINK};
use pm_naming::Name;
use pm_numerics::{Box2, Comparison, LINEAR_RESOLUTION, Vec2, Vec3, classify, equal_exact};
use pm_oriented_geometry::OrientedFaceRef;
use pm_topology::{BlendCall, BodyId, CheckScope, EdgeId, EdgeRef, FaceId, LaneRef, VertexId, World};
pub use pm_topology::{CornerStyle, MixedOrder, OverflowPolicy, TangentEnds};

use crate::EdgePieces;
use crate::arrangement::join::seal_tolerances;
pub use course::{Control, ControlPlace, ControlRef, CourseKind, CourseMarker, SectionCourses, Transition};
use definition::{Chain, TangentRule};
use pm_trace::{Counter, Module, Span, Trace};
pub(crate) use reblend::{
    BandChain, Joint, JointNames, LeftLane, SHARP_EDGE_REACH, Spine, Unblended, calls, left_lanes, paths_of,
    readable_at_ends, unblend, unblend_beside,
};
pub(crate) use sheet::centre_side;
use stitch::Sewn;
#[cfg(test)]
pub(super) use stitch::unverified;
use trace::{Traced, Tracing};

/// The least reach of a sheet beyond the end of its chain and the reach of the search beyond the vertex of an edge
/// that grows to it, as a multiple of the width of the strip; at a vertex where several chains end (a mitre), of the
/// widest strip of their blends, which is what the sheet of each meets beyond the vertex. The reach of a sheet beyond
/// the end of its chain follows from the geometry at the vertex (`trace::cap_reach`); this is its lower bound.
///
/// Everything a sheet meets lies within one width of the strip from it; a cap across the edge at the end of the chain
/// crosses the contact curves there, and one more width beyond keeps its cut inside the sheet, off its rim.
pub const BLEND_EXTENSION_LIMIT: f64 = 2.0;

/// Samples per edge for its opening, the ends included.
///
/// The opening between G1 faces is smooth along the edge; two zeros between neighbouring samples would mean that the
/// faces become tangent twice within an eighth of the edge, and a blend between them would lie below the minimum size.
pub const CONVEXITY_SAMPLES: usize = 8;

/// A chain of edges of the body that the blend treats as one: the given edges and, with propagation, the edges that
/// continue them tangentially.
#[derive(Clone, Debug, PartialEq)]
pub struct BlendChainSpec {
    /// Edges of the body, open or closed as a chain, or each on its own: chains that continue each other tangentially
    /// are united.
    pub edges: Vec<EdgeId>,
    /// The cross section along the whole chain. The sides of a chamfer are those of the direction of the chain, seen
    /// from outside the material, on a convex and on a concave edge alike: its `left` is the distance of its centre
    /// from the support on the left, and so at a right angle the distance of the contact point on the right support
    /// from the edge. The chain takes its direction from the edge of it given first in `edges`, along the parameter of
    /// that edge ([`definition::Chain::section_along`]).
    pub section: Arc<BlendSection>,
    /// Edges that phase A rejects as laminar, slit or smooth are passed over silently instead of failing, e.g. the
    /// edges of a chosen face that are not chosen themselves.
    pub skip_unblendable: bool,
    /// The courses of the values of `section` along the runs of the chain: empty for the constant section. An edge
    /// given in two specs has the same courses in both.
    pub courses: SectionCourses,
}

/// Along which tangentially adjoining edges the chains of a blend go on. A round is built on the body as it is when
/// the round is built; the choice says which body the tangential edges are read from, and what a tangential edge is
/// where a chain kinks ([`Propagation::kink`]).
///
/// The two that propagate differ in two respects. Where chains of different convexity run in two rounds, an edge of
/// the body that continues a chain of the second round tangentially only over the rim of a round of the first (the
/// line between a cap and a plate behind the rounded rim of the cap) is no tangential edge of the body as given, and
/// one of the body as the first round leaves it. And the body as given is read with the wide kink, the body as rounded
/// with the narrow one.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Propagation {
    /// Along none: the edges given, and in a second round the edges the first round created, which the caller could
    /// not name.
    None,
    /// Along the tangential edges of the body as it is given, over kinks up to [`WIDE_KINK`], between the tangents of
    /// both edges and across the edge between their side faces. The rounds of edges that meet at such a kink stay two
    /// rounds that meet in a mitre, but the second edge is rounded although it was not named. A second round goes on
    /// over the edges the first round created and no farther.
    BodyAsGiven,
    /// Along the tangential edges of the body as the rounds of the blend leave it, over kinks up to [`NARROW_KINK`]: a
    /// second round goes on along every edge that continues its chains tangentially on the result of the first.
    #[default]
    BodyAsRounded,
}

/// The largest kink of a chain at a vertex over which every other blend goes on along the next edge, in radians: a
/// tenth of a degree, whatever the radius. Beyond it the round ends at the vertex, capped by the faces there that reach
/// both of its contacts. Up to [`WIDE_KINK`] no face does: those beyond the vertex go on almost as its supports do, and a
/// flat face in the cross section ends the round.
pub const NARROW_KINK: f64 = std::f64::consts::PI / 1800.0;

impl Propagation {
    /// Whether a chain goes on along the tangential edges of the body it is defined on.
    pub fn follows_tangents(self) -> bool {
        match self {
            Propagation::None => false,
            Propagation::BodyAsGiven | Propagation::BodyAsRounded => true,
        }
    }

    /// Whether a chain of a second round goes on along a tangential edge that the first round did not create.
    pub fn follows_tangents_of_the_result(self) -> bool {
        match self {
            Propagation::None | Propagation::BodyAsGiven => false,
            Propagation::BodyAsRounded => true,
        }
    }

    /// The largest kink of a chain at a vertex over which it goes on along the next edge, in radians: what the choice
    /// takes for tangential. Without propagation it holds for the edges the first round created, which a second round
    /// goes on over.
    pub fn kink(self) -> f64 {
        match self {
            Propagation::BodyAsGiven => WIDE_KINK,
            Propagation::None | Propagation::BodyAsRounded => NARROW_KINK,
        }
    }
}

/// The options of a blend. Not covered: setbacks.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BlendOptions {
    /// Along which tangentially adjoining edges the chains go on.
    pub propagation: Propagation,
    /// The treatment of a corner where all edges are blended; empty: a smooth corner for a circular cross section.
    pub corner: Option<CornerStyle>,
    /// Which convexity goes first where chains of different convexity meet at a vertex or overlap.
    pub order: MixedOrder,
    /// The allowed resolutions of an overflow over a sharp edge.
    pub overflow: OverflowPolicy,
    /// Edges that stay as cliff edges when a blend overflows them, whatever the policy.
    pub cliff_edges: Vec<EdgeId>,
    /// Edges along which no ball rolls although the table of overflows asks for it, so that the blend notches over them
    /// where a notch is allowed: empty on the way in, filled by phase B where it finds such an edge and runs again.
    pub no_roll_edges: Vec<EdgeId>,
    /// Whether the blend notches over the edge of a support narrower than the reach of the ball along the whole piece,
    /// after a kept cliff failed or a transfer over a smooth Edge did not sew. False for the first run.
    pub notch_beyond: bool,
    /// What the rows of the bands beyond their Edges rest on while the blend is traced and sewn. They owe their proof
    /// in the first run: those that a Face came to lie on are proven at the end. Where one finds no proof the blend
    /// runs again with every row proven with its fit.
    pub rows_beyond: RowsBeyond,
    /// What happens to older rounds in the way of the ball ([`reblend`]).
    pub older_rounds: OlderRounds,
    /// How the blends close where their faces become tangent; empty: as the faces tell ([`TangentEnds::Told`]), and
    /// closed at that end ([`TangentEnds::Closed`]) where the blend fails so and met an end they do not tell
    /// ([`BlendFailure::met_untold_end`]). A caller that tries other arrangements of the same blend first names the way
    /// ([`BlendOptions::closing_where_told_fails`]).
    pub tangent_ends: Option<TangentEnds>,
    /// The number the faces of the blend record as that of their call ([`BlendCall::number`]): 0 for a new call, which
    /// gets the number after the highest in the body; for a call made again the number it had, which it keeps.
    pub call: u32,
    /// Whether the blends stood on the body before and are built again. Where a contact of a new chamfer with two sizes
    /// lies beyond the two faces of its edge, it keeps the chord it has on them; one built again keeps its sizes on the
    /// faces that its contacts have moved to.
    pub rebuilds: bool,
}

impl BlendOptions {
    /// What the faces of a blend with these options record of its call.
    fn recorded(&self) -> BlendCall {
        BlendCall {
            number: self.call,
            corner: self.corner,
            overflow: self.overflow,
            order: self.order,
            tangent_ends: self.tangent_ends(),
        }
    }

    /// How the blends of one run with these options close where their faces become tangent: as they say, or as the
    /// faces tell.
    fn tangent_ends(&self) -> TangentEnds {
        self.tangent_ends.unwrap_or_default()
    }

    /// `run`, one or more tries of a blend with the options it is given, for each way in which that blend may close at
    /// the ends where its faces become tangent: the one these options name; where they name none, first as the faces
    /// tell ([`TangentEnds::Told`]), and where that fails and met an end they do not tell
    /// ([`BlendFailure::met_untold_end`]), closed at such ends ([`TangentEnds::Closed`]) on the World as it was.
    ///
    /// So a blend that can be built as its faces tell is, and which way built one follows from its input alone.
    ///
    /// One way holds for every chain of the call, also for those that could close as their faces tell while another
    /// cannot. Chains of one call can meet: in a corner, in a mitre, at a cross section they share or along a rim that
    /// one leaves to the other. What one of them is cut to is then a blend of the other, so they are traced and sewn
    /// together, and a way per chain would have to be found for chains that decide each other's ends.
    ///
    /// # Errors
    /// Those of `run`; where both ways fail that of [`BlendFailure::of_both_ways`].
    ///
    /// # Cost
    /// That of `run`; a clone of the World, O(1), and a second time that of `run` only after such a failure, counted as
    /// [`Counter::BlendReruns`].
    pub fn closing_where_told_fails<T>(
        self,
        world: &mut World,
        mut run: impl FnMut(&mut World, BlendOptions) -> Result<T, BlendFailure>,
    ) -> Result<T, BlendFailure> {
        if self.tangent_ends.is_some() {
            return run(world, self);
        }
        let closing = |ends: TangentEnds| BlendOptions {
            tangent_ends: Some(ends),
            ..self.clone()
        };
        let before = world.clone();
        let told = match run(world, closing(TangentEnds::Told)) {
            Err(failure) if failure.met_untold_end => failure,
            result => return result,
        };
        *world = before;
        Trace::count(Counter::BlendReruns, 1);
        run(world, closing(TangentEnds::Closed)).map_err(|closed| BlendFailure::of_both_ways(told, closed))
    }

    /// The options that build the blends of `call` again on their edges ([`BlendOptions::rebuilds`]): its own, along
    /// the edges given and those the blends built with them create. Blends closed at ends that their faces do not tell
    /// close there again; those that closed as the faces told do as a new call does.
    fn again(call: BlendCall) -> BlendOptions {
        BlendOptions {
            propagation: Propagation::None,
            corner: call.corner,
            order: call.order,
            overflow: call.overflow,
            tangent_ends: match call.tangent_ends {
                TangentEnds::Told => None,
                TangentEnds::Closed => Some(TangentEnds::Closed),
            },
            call: call.number,
            rebuilds: true,
            ..BlendOptions::default()
        }
    }
}

/// What a blend does with an older round in the way of its ball.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum OlderRounds {
    /// Where the blend fails on the body as it is with an error that may come from an older round
    /// ([`BlendError::may_reach_an_older_round`]) and such a round is in the way of a chain, take it out and build it
    /// again after the new one; the failure of the plain blend stands where that fails too.
    #[default]
    RebuildOnFailure,
    /// The blend works on the body as it is: for a caller with other arrangements of the same blend to try first,
    /// which the failure tells whether the rebuild can change the outcome
    /// ([`BlendFailure::may_come_from_an_older_round`]).
    Keep,
    /// Only the rebuild, for that caller after its other arrangements failed. Without an older round in the way the
    /// blend fails after phase A, without tracing anything, with [`BlendUnsupported::Strip`] of a face of the first
    /// edge, and the body is unchanged; at once where the body has no round at all.
    Rebuild,
}

impl Default for BlendOptions {
    /// Propagation along the body as the rounds leave it, smooth corners, the minority first, cliff edges and notches
    /// allowed, no cliff edge named, older rounds rebuilt where they are in the way, ends as the faces tell and closed
    /// where the blend fails so: the defaults of the documentation.
    fn default() -> BlendOptions {
        BlendOptions {
            propagation: Propagation::BodyAsRounded,
            corner: None,
            order: MixedOrder::MinorityFirst,
            overflow: OverflowPolicy::default(),
            cliff_edges: Vec::new(),
            no_roll_edges: Vec::new(),
            notch_beyond: false,
            rows_beyond: RowsBeyond::Owed,
            older_rounds: OlderRounds::RebuildOnFailure,
            tangent_ends: None,
            call: BlendCall::UNKNOWN.number,
            rebuilds: false,
        }
    }
}

/// What must grow beyond the end of its range for a blend.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ExtendTarget {
    /// The surface of the face.
    Face(FaceId),
    /// The curve of the edge, or the blend surface along it.
    Edge(EdgeId),
}

/// What a new face of a blend arises from, for its name and for errors. The IDs are objects of the body before the
/// operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum BlendCell {
    /// The blend surface of an edge.
    Blend(EdgeId),
    /// The corner face at a vertex.
    Corner(VertexId),
    /// The end face that closes the blend of the edge across its cross section at the vertex where its chain ends.
    End(EdgeId, VertexId),
}

/// What a blend created.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BlendResult {
    /// All new faces, in a fixed order: per round, per chain the pieces of its edges, then the corners and the end
    /// faces; of the first round what the second kept, a face it split as its pieces. Empty if every edge was passed
    /// over with `skip_unblendable`; the body is unchanged then.
    pub faces: Vec<FaceId>,
}

/// A blend that failed: its error, whether the edge it names was given, and which other arrangement of the same blend on
/// the same body can still change the outcome, as far as the failed blend learned it on its way. For a caller that tries
/// arrangements of its own ([`OlderRounds::Keep`]): an arrangement these facts rule out runs into the same failure, and
/// asking them saves its run.
///
/// Invariant: the facts about the arrangement describe the run that failed, over all its rounds and the arrangements it
/// tried inside. Established by [`crate::OperationsWorld::blend`].
#[derive(Clone, Debug, PartialEq)]
pub struct BlendFailure {
    /// Why the blend failed, as reported.
    pub error: BlendError,
    /// Where the overflow policy also tried a notch, the original rejection before that change of
    /// arrangement. Both errors refer to the same input World. Numerical retries keep their first error.
    pub before_notch: Option<Box<BlendError>>,
    /// Whether the failure may come from an older round in the way of a chain: the error may
    /// ([`BlendError::may_reach_an_older_round`]) and the body has such a round ([`reblend`]). Only then is the
    /// rebuild of [`OlderRounds::Rebuild`] worth a run; without such a round it fails at once. Under
    /// [`OlderRounds::RebuildOnFailure`] the blend has tried it already. False where the blend failed before its
    /// chains were known.
    pub may_come_from_an_older_round: bool,
    /// Whether phase B met a smooth edge of a support to an older round of the opposite convexity while edges were
    /// kept, the only place where [`OverflowPolicy::keep_before_rounds`] is read. False: the same blend with that
    /// option flipped runs exactly as this one did and fails the same way.
    pub met_opposite_round: bool,
    /// Whether the blend, asked to close as the faces tell ([`TangentEnds::Told`]), met an end that they do not tell:
    /// one at which it found no end, or up to which its cross sections do not run. False: closed at its tangent ends
    /// ([`TangentEnds::Closed`]) it would meet the same reason to fail.
    pub met_untold_end: bool,
    /// The given edge from which propagation took up the edge on which the error names a place without a cross section
    /// ([`BlendError::sectionless_place`]). Such a failure says that the blend cannot run along the whole chain, not that
    /// the edges given have none. Empty where the error names a given edge, and for every other error.
    pub taken_up_from: Option<EdgeId>,
}

impl BlendFailure {
    /// The failure `error` of a blend whose chains are not known, or of a question about one that is not built
    /// ([`crate::OperationsWorld::course_markers`]): no other arrangement explains it, and nothing is known of its edge.
    pub fn unexplained(error: BlendError) -> BlendFailure {
        BlendFailure {
            error,
            before_notch: None,
            may_come_from_an_older_round: false,
            met_opposite_round: false,
            met_untold_end: false,
            taken_up_from: None,
        }
    }

    /// The failure of a blend that fails both ways of closing at the ends where its faces become tangent: `told`, that
    /// of the blend that closes as they tell ([`TangentEnds::Told`]), unless it is such an end that they do not tell;
    /// `closed`, that of the blend closed there ([`TangentEnds::Closed`]), then says what else is in the way.
    ///
    /// # Cost
    /// O(1).
    pub fn of_both_ways(told: BlendFailure, closed: BlendFailure) -> BlendFailure {
        match told.error {
            BlendError::Unsupported(BlendUnsupported::RunOut(_)) => closed,
            _ => told,
        }
    }
}

/// What the phases A and B of a blend met, over all its runs, rounds and arrangements: the facts that tell whether a
/// run with other options can end differently. Each becomes true in the pass that meets it ([`phase_b`]) and stays.
#[derive(Debug, Default)]
struct Met {
    /// A smooth edge of a support to an older round of the opposite convexity while edges were kept
    /// ([`trace::Continuations::met_opposite_round`]): only then is [`OverflowPolicy::keep_before_rounds`] read.
    opposite_round: Cell<bool>,
    /// A ball along the edge of a support it never stood on, kept where the blend can be built with it
    /// ([`trace::Continuations::kept_beyond`]).
    kept_beyond: Cell<bool>,
    /// A ball transferred over a smooth Edge from the start, where a notch may also close the sheet.
    rolled_beyond: Cell<bool>,
    /// A row of a band beyond its Edge that found no proof although a Face lies on it ([`Sewn::unproven`]). Taken back
    /// by [`proving_every_row_where_one_fails`], which runs the rounds again.
    unproven_row: Cell<bool>,
    /// An end that the faces do not tell, while the blend was to close as they tell ([`TangentRule`]).
    untold_end: Cell<bool>,
}

impl Met {
    /// How a blend with `options` closes at the ends where its faces become tangent, noting here where it met one that
    /// they do not tell.
    fn rule(&self, options: &BlendOptions) -> TangentRule<'_> {
        TangentRule::new(options.tangent_ends(), &self.untold_end)
    }

    /// The failure `error` of a blend that met what is noted here, without a reason in another arrangement of its older
    /// rounds.
    fn failure(&self, error: BlendError) -> BlendFailure {
        BlendFailure {
            met_opposite_round: self.opposite_round.get(),
            met_untold_end: self.untold_end.get(),
            ..BlendFailure::unexplained(error)
        }
    }
}

/// Runs `run`, a run of a blend with `options` whose passes of phase B note in `met` what they met, and where it fails
/// after keeping a cliff ([`Met::kept_beyond`]) or cannot sew after rolling across a smooth rim from the start
/// ([`Met::rolled_beyond`]), runs once more on the input World with a notch there ([`BlendOptions::notch_beyond`]).
/// Preserve both failures if neither arrangement succeeds.
/// On failure restore the caller's World, including smooth flags and any partial writes in sewing.
///
/// # Errors
/// Those of `run`.
///
/// # Cost
/// A clone of the world, O(1); a second run only after such a failure, counted as [`Counter::BlendReruns`].
fn notching_beyond_where_kept_fails<T>(
    world: &mut World,
    mut options: BlendOptions,
    met: &Met,
    mut run: impl FnMut(&mut World, BlendOptions) -> Result<T, BlendFailure>,
) -> Result<T, BlendFailure> {
    let before = world.clone();
    let first = run(world, options.clone());
    let result = match first {
        Err(original)
            if !options.notch_beyond
                && (met.kept_beyond.get() || met.rolled_beyond.get() && original.error.is_unsewn()) =>
        {
            *world = before.clone();
            options.notch_beyond = true;
            Trace::count(Counter::BlendReruns, 1);
            run(world, options).map_err(|failure| BlendFailure {
                before_notch: Some(Box::new(original.error)),
                ..failure
            })
        }
        result => result,
    };
    result.inspect_err(|_| *world = before)
}

/// Runs `run`, the rounds of a blend, whose bands owe the proof of their rows beyond the Edges until the Faces are
/// known ([`RowsBeyond::Owed`]): the rows under a Face are proven then ([`stitch::Boundary::sew`]). Where one of them
/// finds no proof ([`Met::unproven_row`]), runs once more on the input World with every row proven with its fit
/// ([`RowsBeyond::Proven`]), which `run` is told by true. That run alone counts then, also where the first one went on
/// without the Face and got through.
///
/// # Errors
/// Those of `run`, of the second one where there is one.
///
/// # Cost
/// A clone of the World, O(1); a second run only after such a row, counted as [`Counter::BlendProofReruns`].
fn proving_every_row_where_one_fails<T>(
    world: &mut World,
    met: &Met,
    mut run: impl FnMut(&mut World, bool) -> Result<T, BlendError>,
) -> Result<T, BlendError> {
    let before = world.clone();
    let first = run(world, false);
    if !met.unproven_row.take() {
        return first;
    }
    if let Err(error) = &first {
        step_failed(world, "blend.unproven-row", error);
    }
    Trace::count(Counter::BlendProofReruns, 1);
    *world = before;
    run(world, true)
}

/// The participant carrying a boundary or meeting a piece of the sheet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SewPartner {
    /// A face of the body.
    Face(FaceId),
    /// An edge of the body.
    Edge(EdgeId),
    /// A piece of another sheet or of another edge.
    Sheet(BlendCell),
}

/// What the blend does not resolve yet; the operation fails visibly instead of building something else.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BlendUnsupported {
    /// The opening of the edge vanishes inside it without changing its sign (its faces touch and part again), or over
    /// more than an end of it, so that the band of the blend has no width over a part of the edge; or the surface of
    /// the blend finds no cross section towards an end where it runs out; or its supports are tangent at an end, where
    /// the band of its cross section closes in no point ([`BlendSection::closes_in_a_point`]), or that of a conic is to
    /// close although the faces do not tell its sections there ([`TangentEnds::Closed`]).
    RunOut(EdgeId),
    /// The blend along the edge does not fold to a cylinder, torus or sphere: the edge is no line or circle, or a
    /// support does not keep its shape along it.
    Surface(EdgeId),
    /// The contact curve of the blend along the edge leaves its support over the other edge before the chain ends, or
    /// lies on it in a way the sheet does not resolve: a cliff edge asked for at the end of a piece, or along a whole
    /// edge, where the ball rolls along no stretch that begins on the support; or its curve has no supported
    /// unbounded continuation for the rolling contact.
    Overflow(EdgeId, EdgeId),
    /// The contact curve of the blend along the edge crosses the other edge, which is smooth or joins the supports of
    /// two pieces of a chain: a change of support, which needs a new piece on the face beyond.
    Support(EdgeId, EdgeId),
    /// The blend of a ring edge whose closed contact curve crosses the boundary of its support along a stretch or over
    /// a smooth edge, whose contact point at a pole lies outside its support, or whose ball rolls along a cliff edge
    /// where the contact curve of another blend meets it.
    Ring(EdgeId),
    /// A configuration at the vertex the sewing does not resolve: more than three edges, chains of different radius,
    /// a change of support at an end, a corner of different radii, or a corner of the second round at a vertex that
    /// stands for no vertex of the call.
    Vertex(VertexId),
    /// Something lies in the strip the blend removes from the face: a hole, a boss, an edge of another feature, or
    /// the strip of another blend, which meets or overlaps this one and would consume the face.
    Strip(FaceId),
    /// The band of the blend along the edge, more tightly curved somewhere than the blend is wide, folds in a way the
    /// sheet does not trim, while the blend goes forward at other places of its chain: the blend of the edge is not
    /// turned about an axis it crosses once; the edge ends its chain; the blends beside it in its chain are one blend or
    /// fold themselves, touch another support on the side of the fold, or their contact curves on that support do not
    /// cross; the contact point beyond the axis lies there by no more than the minimum size; or the contact curve of the
    /// trimmed band changes its support. Where none of this holds, the band is trimmed at its apex and the blends beside
    /// it meet each other.
    Fold(EdgeId),
    /// The edge goes on at the vertex almost along itself, but no face goes on with it: both of its faces end at the
    /// vertex in edges across the chain with a slight crease, as where a twisted sweep passes a jump of the curvature
    /// of its path, and neither a cap nor a mitre closes the end there. Where the next edge is rounded too and the
    /// contact curves of both rounds meet on each crease, the two meet in a mitre; where they reach the creases at
    /// different places, a round between them meets each in a mitre. A single round can end in a plane
    /// through both rims and the Vertex. This failure marks a missing closure, including a missing
    /// mitre or an ambiguous crossing of a crease by a contact Curve.
    Crease(VertexId),
}

/// Why a blend failed. All are failures, not bugs: they depend on the model.
///
/// Only the variants the implemented phases can produce are present; those of the runouts (`CannotRunOut`) and of
/// the check for a touch after the choice (`Touching`) join with them.
#[derive(Clone, Debug, PartialEq)]
pub enum BlendError {
    /// The edge has one lane: it lies on the rim of a sheet.
    LaminarEdge(EdgeId),
    /// Both lanes of the edge lie in the same loop: a slit ([`pm_topology::EdgeRef::is_slit`]), which bounds nothing.
    SlitEdge(EdgeId),
    /// The faces are tangent along the whole edge; there is nothing to round.
    SmoothEdge(EdgeId),
    /// The radius lies below the minimum size of the edge.
    TooSmall(EdgeId),
    /// The supports of a cross section that does not shrink where they become tangent (a chamfer, a chord width)
    /// become tangent along the edge at t: it keeps its width there and would lie on them.
    CannotRunOut(EdgeId, f64),
    /// A chamfer given by a length and an angle whose chord never meets the second face at t: a proof that there is no
    /// such chamfer. The faces of the edge turn there by no more than the angle, so that the chord runs along the second
    /// face from the start or away from it, and neither that face, with its surface beyond a sharp rim, nor one that
    /// goes on smoothly from it bends back to the chord.
    AngleMisses(EdgeId, f64),
    /// Two chains continue each other tangentially at the vertex with different cross sections.
    ChainConflict(VertexId),
    /// The second round: the edge is gone completely in the first with all others of its chain, its blend asks for an
    /// edge that no longer exists.
    Consumed(EdgeId),
    /// The requested cross sections could not be built along the Edge. The stop
    /// distinguishes a geometric size limit from an unresolved calculation.
    NoSection(EdgeId, SectionStop),
    /// The contact curve does not reach the rim of its support near the vertex, where the face that caps the blend
    /// would cut it.
    NoCap(VertexId),
    /// The chain ends at the vertex, which lies on the open boundary of a sheet, this free edge on it, and a contact
    /// curve does not leave the sheet over that boundary: it goes on beside it. The band could end only in a step
    /// that it leaves in the opening.
    SheetOpen(VertexId, EdgeId),
    /// The blend would end in a flat face at the vertex, but faces of the body close it around that end, this one among
    /// them: both contact curves come to them, at these two points, and they cut the band everywhere between. A flat face
    /// there would stand in front of them or behind them, and no construction leads the blend exactly as far as they are.
    WallBeyondEnd(VertexId, FaceId, [Vec3; 2]),
    /// The corner face at the vertex cannot be built: a blend there would end beyond the far end of its edge.
    CornerFailed(VertexId),
    /// The contact curve of the blend along the edge overflows the other edge, and the options allow no resolution.
    Overflow(EdgeId, EdgeId),
    /// The blend along the first edge would take away the second one, which nobody chose: both lie between the same two
    /// supports, and the ball does not fit between them, so that it rolls around both. The second edge may also bound a
    /// chamfer or a round that stands there. A smaller size keeps to the first edge, or both are blended together.
    TakesAnotherEdge(EdgeId, EdgeId),
    /// A surface or curve would have to grow beyond the end of its range: what, and why the range ends there.
    CannotExtend(ExtendTarget, DomainLimit),
    /// A corner of the sheet, a group of points or an edge of the sewing would need this tolerance, above the largest
    /// local tolerance.
    ToleranceExceeded(Vec3, f64),
    /// Agreement between a boundary Curve and its PCurve on the participant could not be established.
    UnverifiedBoundary(SewPartner, Box<pm_geometric_algorithms::UnverifiedInterval>),
    /// Two vertices of the body fall into one group of the sewing: the body has a detail below the minimum size.
    BelowMinimumSize(VertexId, VertexId),
    /// The boundary of this Face has no unique continuation with the required material
    /// and partner. Names the Face in the original Body. For an unresolved interval,
    /// the two points delimit the opening on the wall or the cut that lost its partner.
    Unclosed(FaceId, Option<Box<[Vec3; 2]>>),
    /// The sheet passes through the face inside it, where both stay: the faces of the result would pass through each
    /// other. The blend breaks into a feature that does not border its strip: a bore just below the edge and parallel
    /// to it, or a cavity of the body.
    Breakthrough(FaceId),
    /// The retained profile lies on the wrong side of the original solid
    /// at an interior point. The Edge, its support, the point and the range
    /// of signed clearances there, positive towards the ball centre.
    WrongMaterial(EdgeId, FaceId, Vec3, pm_numerics::Range),
    /// Every face of the body is lost to the blend along the edge: its strips, the faces it consumes and what hangs on
    /// them only. No face of the body is left to bound the result; the radius does not fit the body.
    ///
    /// Decided in C5 once the lost faces are known, the second defence after the phases before it, so that an empty
    /// body never passes for a result. It does not cover a round whose contact curve touches a support nowhere while
    /// faces of the body remain (the top edge of the cube of edge 10 with r = 20): that is decided where the contact
    /// curves are traced.
    ///
    /// The tracing fails a round whose contact curves touch their supports nowhere as `TooBig`. Where a contact curve
    /// lies on its support, the rest of the support beyond it bounds material the round keeps. What remains is a ball
    /// that touches every support in a pole: the rim of a lens rounded with its inscribed ball, whose two faces lie
    /// whole in the strips and whose piece has no rim. It is also the second defence for a wrong decision of C5 that
    /// loses the rest of a support with the faces it hangs on, so that an empty body never passes for a result; the
    /// check that every lost face lies beyond a sheet of the round names such a decision first where it can. Where the
    /// regions of the sheet close by themselves along contact curves that lie on each other (a ring as thick as wide, a
    /// cylinder as high as wide), they are the result and nothing fails.
    ConsumesBody(EdgeId),
    /// The round along the edge takes all the material that joins two parts of the body: the result falls apart into
    /// pieces that share no edge, more shells than the body had. A body is one connected piece, so the radius does not
    /// fit the thickness of the body there.
    ///
    /// Decided in C7 once the shells are regrouped from the faces of the result, a property of the result. Unlike
    /// [`BlendError::ConsumesBody`], faces of the body remain, on both sides of the split. The edge is that of the
    /// first piece of the round, as there.
    SplitsBody(EdgeId),
    /// The result would be no manifold: edges with one or three lanes after the choice of the pieces, with the middles
    /// of those edges, or vertices at which the faces touch in a point only, with their points.
    NotManifold(Vec<Vec3>),
    /// An intersection of a piece of the sheet failed.
    IntersectionFailed(BlendCell, SewPartner, IntersectionError),
    /// A control of a course lies on no run of its spec: on an edge the spec neither names nor propagates to, or on
    /// one phase A did not keep.
    ControlOffRun(ControlRef),
    /// Two controls of a course lie within the minimum size of each other along their run, or of the same vertex, with
    /// different values.
    ControlsCoincide(ControlRef, ControlRef),
    /// The arc length of the edge of a run with a course does not converge: the course has no place along it.
    CourseWithoutLength(EdgeId),
    /// What the blend does not resolve yet.
    Unsupported(BlendUnsupported),
}

impl BlendError {
    /// Whether the sewing of the sheet found no closed faces: a statement about the arrangement of the blends and the
    /// edges they keep, which another arrangement of the same blend may resolve, where any other failure is an answer
    /// of its own (a blend that consumes the body) or says nothing about the shape (an intersection that did not
    /// converge).
    pub fn is_unsewn(&self) -> bool {
        matches!(self, BlendError::Unclosed(..) | BlendError::NotManifold(_))
    }

    /// Whether changing the bands that delimit a mixed corner can supply the missing closure or section.
    /// A vanished Edge or a section with a geometric limit gives a definite result for the chosen order.
    fn missing_join(&self) -> bool {
        self.is_unsewn()
            || matches!(
                self,
                Self::NoCap(_)
                    | Self::SheetOpen(..)
                    | Self::WallBeyondEnd(..)
                    | Self::NoSection(_, SectionStop { rejection: Some(_), .. })
            )
    }

    /// The blended edge a failure names and the parameter of its curve where a cross section does not fit
    /// ([`BlendError::NoSection`], [`BlendError::CannotRunOut`], [`BlendError::AngleMisses`]). Empty for other failures.
    pub fn sectionless_place(&self) -> Option<(EdgeId, f64)> {
        match *self {
            BlendError::NoSection(edge, SectionStop { at, .. })
            | BlendError::CannotRunOut(edge, at)
            | BlendError::AngleMisses(edge, at) => Some((edge, at)),
            _ => None,
        }
    }

    /// The point of the [place without a cross section](BlendError::sectionless_place), where the curve of the edge is
    /// defined there: a blend along the data of an intersection can fail on their continuation beyond them, which the
    /// edge does not hold. Empty for other failures and for an edge no longer in `world`.
    ///
    /// # Cost
    /// The domain of the curve at the place and one evaluation.
    pub fn place_on_edge(&self, world: &World) -> Option<Vec3> {
        let (edge, at) = self.sectionless_place()?;
        world.edges().try_get(edge)?;
        let curve = world.edge(edge).curve();
        curve.domain(at, at).range.map(|_| curve.eval(at))
    }

    /// Whether the failure may come from a ball that does not fit an older round in its way: it found no closed faces,
    /// broke through what it should have rolled over, found no ball or cap where the older round lies, reached
    /// something the sheet does not resolve there, or is a cross section that keeps its width along an edge at which the
    /// older round lies tangent to the other face, or a chord that misses the older round. Not an answer about the body
    /// as a whole, a radius below the minimum size, or an intersection that did not converge, which says nothing about
    /// the shape.
    pub fn may_reach_an_older_round(&self) -> bool {
        self.is_unsewn()
            || matches!(
                self,
                BlendError::Breakthrough(_)
                    | BlendError::NoSection(..)
                    | BlendError::NoCap(_)
                    | BlendError::SheetOpen(..)
                    | BlendError::WallBeyondEnd(..)
                    | BlendError::CornerFailed(_)
                    | BlendError::Overflow(..)
                    | BlendError::CannotExtend(..)
                    | BlendError::CannotRunOut(..)
                    | BlendError::AngleMisses(..)
                    | BlendError::Unsupported(_)
            )
    }
}

/// The step of a failed blend: the world as it stands, and the objects and places the error names.
fn step_failed(world: &World, step: &'static str, e: &BlendError) {
    use pm_geometric_algorithms::TracedCurve;
    use pm_numerics::TracedPoints;
    use pm_trace::{Tagged, TraceValue};
    Trace::step(Module::Operations, step, || {
        let (mut edges, mut vertices, mut faces, mut points) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
        match e {
            BlendError::LaminarEdge(x)
            | BlendError::SlitEdge(x)
            | BlendError::SmoothEdge(x)
            | BlendError::TooSmall(x)
            | BlendError::Consumed(x)
            | BlendError::ConsumesBody(x)
            | BlendError::SplitsBody(x)
            | BlendError::CourseWithoutLength(x) => edges.push(*x),
            BlendError::ControlOffRun(_) | BlendError::ControlsCoincide(..) => {}
            BlendError::NoSection(x, _) | BlendError::CannotRunOut(x, _) | BlendError::AngleMisses(x, _) => {
                edges.push(*x);
                points.extend(e.place_on_edge(world));
            }
            BlendError::ChainConflict(v) | BlendError::NoCap(v) | BlendError::CornerFailed(v) => vertices.push(*v),
            BlendError::SheetOpen(v, x) => {
                vertices.push(*v);
                edges.push(*x);
            }
            BlendError::WallBeyondEnd(v, f, contacts) => {
                vertices.push(*v);
                faces.push(*f);
                points.extend(contacts);
            }
            BlendError::Overflow(a, b) | BlendError::TakesAnotherEdge(a, b) => edges.extend([*a, *b]),
            BlendError::CannotExtend(what, _) => match what {
                ExtendTarget::Edge(x) => edges.push(*x),
                ExtendTarget::Face(f) => faces.push(*f),
            },
            BlendError::ToleranceExceeded(p, _) => points.push(*p),
            BlendError::UnverifiedBoundary(_, interval) => points.push(interval.point),
            BlendError::BelowMinimumSize(a, b) => vertices.extend([*a, *b]),
            BlendError::Unclosed(f, gap) => {
                faces.push(*f);
                if let Some(ends) = gap {
                    points.extend(ends.iter().copied());
                }
            }
            BlendError::Breakthrough(f) => faces.push(*f),
            BlendError::WrongMaterial(x, f, p, _) => {
                edges.push(*x);
                faces.push(*f);
                points.push(*p);
            }
            BlendError::NotManifold(at) => points.extend(at.iter().copied()),
            BlendError::IntersectionFailed(_, _, why) => points.push(why.near()),
            BlendError::Unsupported(u) => match u {
                BlendUnsupported::RunOut(x)
                | BlendUnsupported::Surface(x)
                | BlendUnsupported::Ring(x)
                | BlendUnsupported::Fold(x) => edges.push(*x),
                BlendUnsupported::Overflow(a, b) | BlendUnsupported::Support(a, b) => edges.extend([*a, *b]),
                BlendUnsupported::Vertex(v) | BlendUnsupported::Crease(v) => vertices.push(*v),
                BlendUnsupported::Strip(f) => faces.push(*f),
            },
        }
        let mut values: Vec<Arc<dyn TraceValue>> =
            vec![Tagged::value("world", pm_analysis::TracedWorld::new(world.clone()))];
        for x in edges {
            if let Some(edge) = world.edges().try_get(x) {
                values.push(Tagged::value(
                    "failed.edge",
                    TracedCurve::new(edge.curve().clone(), edge.t0(), edge.t1()),
                ));
            }
        }
        for v in vertices {
            if world.vertices().try_get(v).is_some() {
                points.push(world.vertex(v).point());
            }
        }
        if !points.is_empty() {
            values.push(Tagged::value("failed.point", TracedPoints::new(points)));
        }
        let live: Vec<FaceId> = faces
            .into_iter()
            .filter(|&f| world.faces().try_get(f).is_some())
            .collect();
        if !live.is_empty() {
            values.push(Tagged::value(
                "failed.face",
                pm_analysis::TracedWorld::faces(world.clone(), live),
            ));
        }
        (format!("{e:?}"), values)
    });
}

/// See [`crate::OperationsWorld::course_markers`].
pub(crate) fn course_markers(
    world: &World,
    body: BodyId,
    specs: &[BlendChainSpec],
    options: &BlendOptions,
) -> Result<Vec<CourseMarker>, BlendError> {
    let mut world = world.clone();
    flag_smooth_edges(&mut world, body);
    let follows = |_| options.propagation.follows_tangents();
    options
        .clone()
        .closing_where_told_fails(&mut world, |world, options| {
            let met = Met::default();
            let propagate = (follows, options.propagation.kink());
            definition::course_markers(world, body, specs, propagate, met.rule(&options))
                .map_err(|error| met.failure(error))
        })
        .map_err(|failure| failure.error)
}

/// See [`crate::OperationsWorld::ball_contacts`].
pub(crate) fn ball_contacts(world: &World, edge: EdgeId, t: f64, radius: f64) -> Option<[Vec3; 2]> {
    definition::ball_contacts(world, edge, t, radius)
}

/// See [`crate::OperationsWorld::blend`].
pub(crate) fn blend(
    world: &mut World,
    body: BodyId,
    specs: &[BlendChainSpec],
    options: BlendOptions,
    mut name: impl FnMut(&World, BlendCell) -> Option<Name>,
) -> Result<BlendResult, BlendFailure> {
    let rebuilding = options.older_rounds == OlderRounds::Rebuild;
    // The caller names every cell; inside the blend a rebuilt round may have none for an end face ([`named`]).
    let mut name = |world: &World, cell| Some(name(world, cell).unwrap_or_else(|| crate::unnamed(cell)));
    let result = options.closing_where_told_fails(world, |world, options| {
        let met = Met::default();
        notching_beyond_where_kept_fails(world, options, &met, |world, options| {
            blend_rounds(world, body, specs, options, &mut name, &met)
        })
    });
    // The rebuild is a last attempt after failures already told: its own failure tells nothing new.
    if !rebuilding && let Err(failure) = &result {
        if let Some(first) = &failure.before_notch {
            step_failed(world, "blend.before-notch", first);
        }
        step_failed(world, "blend.failed", &failure.error);
    }
    result
}

/// Stores as smooth every edge of `body` that no operation flagged and whose faces join tangentially along the whole
/// edge ([`flag_smooth_among`]). The phases of the blend read the flag alone; an edge that is smooth without it (between
/// fitted surfaces, or cut in pieces by an operation that did not carry the flag over) would stand as a sharp edge in
/// every question they ask.
///
/// # Cost
/// That of [`flag_smooth_among`] over the edges of the body, once: an edge that joins smoothly carries the flag
/// afterwards.
pub(crate) fn flag_smooth_edges(world: &mut World, body: BodyId) {
    let edges: Vec<EdgeId> = world.body(body).edges().map(|e| e.id()).collect();
    flag_smooth_among(world, &edges);
}

/// Stores as smooth those of `edges` whose faces join tangentially along the whole edge by measurement
/// ([`FaceAlgorithmsEdgeRef::joins_smoothly_along`] at [`CONVEXITY_SAMPLES`] places). One that carries the flag keeps
/// it.
///
/// # Preconditions
/// The edges have their final tolerances: within that of an edge its faces may turn against each other.
///
/// # Cost
/// Two normals per edge without the flag, and fourteen more for one that joins smoothly.
pub(crate) fn flag_smooth_among(world: &mut World, edges: &[EdgeId]) {
    let smooth: Vec<EdgeId> = edges
        .iter()
        .copied()
        .filter(|&id| {
            let edge = world.edge(id);
            !edge.is_smooth() && edge.joins_smoothly_along(CONVEXITY_SAMPLES)
        })
        .collect();
    for edge in smooth {
        world.edge_mut(edge).set_smooth(true);
    }
}

/// One run of the blend with `options`, whose passes of phase B note in `met` what they met.
///
/// # Errors
/// Those of [`blend`].
fn blend_rounds(
    world: &mut World,
    body: BodyId,
    specs: &[BlendChainSpec],
    options: BlendOptions,
    mut name: impl FnMut(&World, BlendCell) -> Option<Name>,
    met: &Met,
) -> Result<BlendResult, BlendFailure> {
    Trace::span(Span::Blend, Module::Operations, || {
        flag_smooth_edges(world, body);
        // The body before the operation: the callback names every cell there, and the second round maps its pieces
        // back to it. A clone of a world is O(1).
        let input = world.clone();
        if options.older_rounds == OlderRounds::Rebuild && !world.body(body).faces().any(|f| f.blend().is_some()) {
            return Err(BlendFailure::unexplained(no_older_round(world, specs)));
        }
        let options = BlendOptions {
            call: if options.call == BlendCall::UNKNOWN.number {
                next_call(world, body)
            } else {
                options.call
            },
            ..options
        };
        // Phase A splits the edges where the blend runs out inside them: from here on the body is that of `defined`,
        // whose pieces keep the names of their edges, and a failure names the edges of the input again.
        let mut splits = Vec::new();
        let chains = Trace::span(Span::BlendDefinition, Module::Operations, || {
            let follows = |_| options.propagation.follows_tangents();
            let propagate = (follows, options.propagation.kink());
            definition::chains(world, body, specs, propagate, met.rule(&options), &mut splits)
        });
        let lineage = Lineage::new(&input, world, &splits);
        let chains = chains.map_err(|error| {
            *world = input.clone();
            let error = lineage.error(error, &[]);
            BlendFailure {
                taken_up_from: taken_up_from(specs, &lineage, &[], &error),
                ..met.failure(error)
            }
        })?;
        if chains.is_empty() {
            return Ok(BlendResult { faces: Vec::new() });
        }
        let defined = world.clone();
        let pieces = as_pieces(specs, &splits);
        let failure = |error: BlendError, rounds: &[FaceId]| {
            let error = lineage.error(error, &chains);
            BlendFailure {
                taken_up_from: taken_up_from(specs, &lineage, &chains, &error),
                may_come_from_an_older_round: !rounds.is_empty(),
                ..met.failure(error)
            }
        };
        // The rebuild takes the older rounds out of the input and defines the blend there anew.
        type Naming<'n> = &'n mut dyn FnMut(&World, BlendCell) -> Option<Name>;
        let rebuild = |world: &mut World, rounds: &[FaceId], mut name: Naming<'_>| {
            *world = input.clone();
            let given = (&defined, chains.as_slice());
            re_blend(world, body, specs, &options, rounds, &input, given, &mut name, met)
        };
        if options.older_rounds == OlderRounds::Rebuild {
            let rounds = reblend::older_rounds(world, &chains);
            let rebuilt = if rounds.is_empty() {
                None
            } else {
                rebuild(world, &rounds, &mut name)
            };
            // The failure without a rebuild, which may come from an older round where there is one.
            return rebuilt.ok_or_else(|| {
                *world = input.clone();
                failure(no_older_round(world, specs), &rounds)
            });
        }
        Trace::step(Module::Operations, "blend.A", || {
            let mut values = vec![pm_trace::Tagged::value(
                "world",
                pm_analysis::TracedWorld::new(world.clone()),
            )];
            let mut lines = Vec::new();
            for chain in &chains {
                lines.push(format!(
                    "chain of {} edges, {}, cross section {:?}",
                    chain.edges.len(),
                    if chain.convex { "convex" } else { "concave" },
                    chain.section.constant_size()
                ));
                for &e in &chain.edges {
                    let edge = world.edge(e);
                    values.push(pm_trace::Tagged::value(
                        "blended-edge",
                        pm_geometric_algorithms::TracedCurve::new(edge.curve().clone(), edge.t0(), edge.t1()),
                    ));
                }
            }
            (lines.join("; "), values)
        });
        // Chains of different convexity that neither share a vertex nor overlap in their strips go in one round; their
        // sheets may still meet where the wedge of one holds an edge of the other. Where the sewing of that round finds
        // no closed faces (`BlendError::is_unsewn`), the two rounds decide as they do for a corner of mixed convexity,
        // the given order first ([`arranged`]).
        let error = match arranged(world, body, &pieces, &options, (&chains, &[]), &defined, &mut name, met) {
            Ok(result) => return Ok(result),
            Err(error) => error,
        };
        let rounds = rounds_to_rebuild(&defined, &chains, &error);
        if options.older_rounds == OlderRounds::RebuildOnFailure && !rounds.is_empty() {
            if let Some(result) = rebuild(world, &rounds, &mut name) {
                return Ok(result);
            }
            *world = input.clone();
        }
        Err(failure(error, &rounds))
    })
}

/// The given edge from which propagation took up the edge on which `error` names a place without a cross section
/// ([`BlendFailure::taken_up_from`]): the first given one of the chain that runs along that edge or was refused to go on
/// along it ([`Chain::refused`]).
///
/// # Parameters
/// - `specs`: the edges given, of the input.
/// - `lineage`: takes the edges of the chains back to the input.
/// - `chains`: the chains of the first round; empty where they are not known.
/// - `error`: the failure, its edge one of the input where it has a lineage ([`Lineage::error`]).
///
/// # Returns
/// Empty where the edge is a given one, and for an error without such a place. The first edge given where no chain holds
/// a given edge and the named one: the named one lies in the rest of a split edge, which is a chain of its own, or only a
/// later round took it up.
///
/// # Cost
/// O(edges of the chains · edges given) comparisons.
fn taken_up_from(specs: &[BlendChainSpec], lineage: &Lineage, chains: &[Chain], error: &BlendError) -> Option<EdgeId> {
    let (named, _) = error.sectionless_place()?;
    let given = |e: EdgeId| specs.iter().any(|spec| spec.edges.contains(&e));
    if given(named) {
        return None;
    }
    let is_named = |e: EdgeId| lineage.edge(e) == Some(named);
    let knows_it = |chain: &&Chain| {
        chain.edges.iter().any(|&e| is_named(e))
            || chain
                .refused
                .values()
                .any(|why| why.sectionless_place().is_some_and(|(e, _)| is_named(e)))
    };
    chains
        .iter()
        .filter(knows_it)
        .find_map(|chain| chain.edges.iter().filter_map(|&e| lineage.edge(e)).find(|&e| given(e)))
        .or_else(|| specs.iter().find_map(|spec| spec.edges.first().copied()))
}

/// The number of a new call on `body` ([`BlendCall::number`]): the one after the highest its blends record, so that a
/// blend has a number at least as high as those it stands on.
///
/// # Cost
/// O(faces of the body).
fn next_call(world: &World, body: BodyId) -> u32 {
    let highest = world
        .body(body)
        .faces()
        .filter_map(|f| f.blend()?.call())
        .map(|call| call.number)
        .max();
    highest.unwrap_or(BlendCall::UNKNOWN.number) + 1
}

/// The chains of `specs` with every edge replaced by the pieces that `splits` split it into, in the direction of its
/// curve: the given edges of a blend after phase A split them where the blend runs out inside them.
///
/// # Cost
/// O(edges · splits).
fn as_pieces(specs: &[BlendChainSpec], splits: &[EdgePieces]) -> Vec<BlendChainSpec> {
    specs
        .iter()
        .map(|spec| BlendChainSpec {
            edges: spec.edges.iter().flat_map(|&e| stitch::pieces_of(splits, e)).collect(),
            ..spec.clone()
        })
        .collect()
}

/// The older rounds that a rebuild ([`re_blend`]) takes out after the blend of `chains` on `input` failed with
/// `error`: those in the way of a chain ([`reblend::older_rounds`]) where the error may come from one of them
/// ([`BlendError::may_reach_an_older_round`]); none otherwise, and then no rebuild can explain the failure. The one
/// place that decides whether a rebuild runs, for [`OlderRounds::RebuildOnFailure`] here and for the caller of
/// [`OlderRounds::Rebuild`] through [`BlendFailure::may_come_from_an_older_round`].
///
/// # Cost
/// That of [`reblend::older_rounds`] where the error may come from an older round, nothing otherwise.
fn rounds_to_rebuild(input: &World, chains: &[Chain], error: &BlendError) -> Vec<FaceId> {
    if error.may_reach_an_older_round() {
        reblend::older_rounds(input, chains)
    } else {
        Vec::new()
    }
}

/// The failure of [`OlderRounds::Rebuild`] without an older round in the way.
fn no_older_round(world: &World, specs: &[BlendChainSpec]) -> BlendError {
    let face = specs
        .iter()
        .flat_map(|s| s.edges.iter())
        .find_map(|&e| world.edge(e).faces().next().map(|f| f.id()));
    BlendError::Unsupported(BlendUnsupported::Strip(
        face.expect("a blend that asks for a rebuild names an edge of a face"),
    ))
}

/// Builds the blends of a call, the only place that decides which of its chains are built together and in which order:
/// for a new blend, for the blends of a call built again on another solid ([`blend_again`]), and with older rounds
/// built again after the call ([`re_blend`]).
///
/// The first arrangement is the one the chains ask for ([`definition::rounds`]). Where it fails, the arrangements of
/// the same chains that may close it follow, each from the same sharp edges: the other order of the convexities, chains
/// of both convexities apart, chains on a common surface apart, one of two chamfers at a crease before the other. The
/// first failure stands where none closes.
///
/// # Parameters
/// - `specs`: the edges the call must keep, on `input` ([`second_round`]).
/// - `chains`: the chains of the call on `input`, and the rounds built after them in every arrangement.
/// - `input`: `world` as it is on the way in, whose cells `name` is asked for.
/// - `met`: notes what the passes of phase B met ([`phase_b`]).
///
/// # Errors
/// Those of [`blend`]. The world is a working copy then, in no meaningful state.
///
/// # Cost
/// One run of the rounds and one per further arrangement after a failure. At a common inward Edge,
/// two complete rims may also require the construction and union of the two lobes.
#[allow(
    clippy::too_many_arguments,
    reason = "the inputs of the blend, and what its passes met"
)]
fn arranged<N: FnMut(&World, BlendCell) -> Option<Name>>(
    world: &mut World,
    body: BodyId,
    specs: &[BlendChainSpec],
    options: &BlendOptions,
    (chains, after): (&[Chain], &[Round]),
    input: &World,
    name: &mut N,
    met: &Met,
) -> Result<BlendResult, BlendError> {
    // A rim restored beside a cut takes the place of the whole call, with nothing built after it.
    let rims = match after {
        [] => rims::Rims::find(input, body, chains, options),
        [_, ..] => None,
    };
    let interrupted = rims
        .as_ref()
        .and_then(|pair| interrupted::Interrupted::find(input, pair));
    // With only surface continuation requested, use the common band as soon
    // as it spans the cut. Where the cut still separates the two rounds,
    // each has its own end on the cutting Face.
    let continue_surface = options.overflow.notch && !options.overflow.cliff && !options.overflow.keep;
    if continue_surface
        && let Some(rim) = &interrupted
        && let Some((trial, result)) = rim.rounded(input, body, options, name)
    {
        *world = trial;
        return Ok(result);
    }
    let mixed = chains.iter().any(|c| c.convex) && chains.iter().any(|c| !c.convex);
    let own = definition::rounds(world, chains.to_vec(), options.order);
    let single = own.len() == 1;
    let reverse = (!single && options.order == MixedOrder::MinorityFirst).then(|| !own[0][0].convex);
    let mut on_common_surface = None;
    let build = |world: &mut World, own: Vec<Vec<Chain>>, name: &mut N, common: &mut Option<BTreeSet<usize>>| {
        let rounds: Vec<Round> = Round::of_call(own, options)
            .into_iter()
            .chain(after.iter().cloned())
            .collect();
        proving_every_row_where_one_fails(world, met, |world, every_row| {
            let mut rounds = rounds.clone();
            if every_row {
                for round in &mut rounds {
                    round.options.rows_beyond = RowsBeyond::Proven;
                }
            }
            *common = None;
            run_rounds(world, body, specs, rounds, input, name, common, met)
        })
    };
    let first = build(world, own, name, &mut on_common_surface);
    let error = match first {
        Ok(result) => {
            let Some(crossing) = interrupted.as_ref().and_then(|rim| rim.crossed(input, world, body)) else {
                return Ok(result);
            };
            BlendError::Unclosed(crossing, None)
        }
        Err(error) => error,
    };
    if !continue_surface
        && error.is_unsewn()
        && let Some(rim) = interrupted
        && let Some((trial, result)) = rim.rounded(input, body, options, name)
    {
        *world = trial;
        return Ok(result);
    }
    let mut arrangements: Vec<Vec<Vec<Chain>>> = Vec::new();
    if (reverse.is_some() && error.missing_join()) || (mixed && single && error.is_unsewn()) {
        // A joint missed in one order can lie on the band cut by the other. Only a single simultaneous
        // round leaves both orders untried.
        let preferred = options.order.convex_first();
        let orders = match reverse {
            Some(convex_first) => vec![convex_first],
            None => vec![preferred, !preferred],
        };
        arrangements.extend(
            orders
                .into_iter()
                .map(|convex_first| definition::split_rounds(chains.to_vec(), convex_first)),
        );
    } else if single {
        // Separate overlapping components on a common Surface, or let each side of a missing
        // Chamfer mitre in turn supply the end Face for the other side.
        let alone: Vec<BTreeSet<usize>> = match error {
            BlendError::Unsupported(BlendUnsupported::Crease(v)) => definition::chamfer_pair(input, chains, v)
                .into_iter()
                .flatten()
                .map(|chain| BTreeSet::from([chain]))
                .collect(),
            _ if error.is_unsewn() => on_common_surface.into_iter().collect(),
            _ => Vec::new(),
        };
        arrangements.extend(alone.into_iter().map(|alone| {
            let (first, rest): (Vec<_>, Vec<_>) = chains.iter().enumerate().partition(|(i, _)| alone.contains(i));
            [first, rest]
                .into_iter()
                .map(|round| round.into_iter().map(|(_, chain)| chain.clone()).collect())
                .collect()
        }));
    }
    for arrangement in arrangements {
        *world = input.clone();
        if let Ok(result) = build(world, arrangement, name, &mut None) {
            return Ok(result);
        }
    }
    if error.missing_join()
        && options.overflow.notch
        && let Some(rims) = rims
        && let Some((trial, result)) = rims.rounded_lobes(input, body, options, name)
    {
        *world = trial;
        return Ok(result);
    }
    *world = input.clone();
    Err(error)
}

/// The blend where it fails on the older rounds `rounds` in the way of its ball: those rounds taken out of the body
/// ([`reblend::unblend`]), the blend on the sharp edges under them, then each of those rounds built again on the result
/// as one more round of this operation, with the name of its old face (a face of the band of a run that of the old face
/// at its place, [`reblend::name_parts`]). It ends in an end face only where it did before. See the module [`reblend`].
///
/// # Parameters
/// - `given`: the input with its edges split where the blend runs out inside them, and the chains of the blend there.
///
/// # Returns
/// None if the older rounds cannot be taken out or a round fails: they do not explain the failure of the plain blend
/// then, which the caller keeps. None also where an older round built again makes a chamfer measured from its edge
/// longer than it was asked for ([`chord::keep_to_their_chords`]).
///
/// # Preconditions
/// `world` is `input`, and `rounds` are the older rounds of [`reblend::older_rounds`] for the chains of the blend
/// there, not empty.
///
/// # Cost
/// The cost of the plain blend and of one blend per cross section among those rounds, and that of
/// [`chord::keep_to_their_chords`].
#[allow(
    clippy::too_many_arguments,
    reason = "the inputs of the blend, and what its passes met"
)]
fn re_blend(
    world: &mut World,
    body: BodyId,
    specs: &[BlendChainSpec],
    options: &BlendOptions,
    rounds: &[FaceId],
    input: &World,
    given: (&World, &[Chain]),
    name: &mut impl FnMut(&World, BlendCell) -> Option<Name>,
    met: &Met,
) -> Option<BlendResult> {
    assert!(!rounds.is_empty(), "a rebuild takes out at least one older round");
    let unblended = reblend::unblend(world, rounds).ok()?;
    // The sharp edges of the spines as they come back, on which the parts of the faces of a band were measured.
    let sharp = world.clone();
    // An edge asked for by name that went with its older round ends the rebuild; an edge only propagation or a query
    // brought along may go.
    let gone = |e: &EdgeId| world.edges().try_get(*e).is_none();
    if specs.iter().any(|s| !s.skip_unblendable && s.edges.iter().any(gone)) {
        return None;
    }
    let alive: Vec<BlendChainSpec> = specs
        .iter()
        .map(|spec| BlendChainSpec {
            edges: spec
                .edges
                .iter()
                .copied()
                .filter(|&e| world.edges().try_get(e).is_some())
                .collect(),
            ..spec.clone()
        })
        .collect();
    let mut splits = Vec::new();
    let follows = |_| options.propagation.follows_tangents();
    let propagate = (follows, options.propagation.kink());
    let new = definition::chains(world, body, &alive, propagate, met.rule(options), &mut splits).ok()?;
    if new.is_empty() {
        return None;
    }
    let alive = as_pieces(&alive, &splits);
    // The older calls follow the new one, in their order, and their numbers with them.
    let mut after = Vec::new();
    let mut spine_of = BTreeMap::new();
    let spines: Vec<&reblend::Spine> = unblended.spines.iter().collect();
    // Rounds taken out at once stand on none of each other.
    for (number, call) in (options.call + 1..).zip(reblend::calls(&spines, |_| Vec::new())) {
        let again = BlendOptions {
            notch_beyond: options.notch_beyond,
            rows_beyond: options.rows_beyond,
            call: number,
            ..BlendOptions::again(call[0].call)
        };
        let along = (&BTreeSet::new(), again.propagation.kink());
        // Another way of closing the new blend changes nothing in how the older ones close.
        let of_older = Met::default();
        let rule = of_older.rule(&again);
        let chains = spine_chains(world, body, &call, along, rule, &mut splits, &mut spine_of).ok()?;
        after.extend(Round::of_call(definition::rounds(world, chains, again.order), &again));
    }
    let bare = world.clone();
    // A corner face or an end face in the place of one taken out keeps its name.
    let joints = unblended.joint_names();
    let mut named = |at: &World, cell: BlendCell| match cell {
        BlendCell::Blend(e) => match spine_of.get(&e) {
            Some(&spine) => spine.name_of_piece(&bare, &sharp, e).or_else(|| spine.name.clone()),
            None => name(at, cell),
        },
        BlendCell::Corner(v) => match (joints.corners.get(&v), unblended.vertices.get(&v)) {
            (Some(kept), _) => Some(kept.clone()),
            (None, Some(&p)) => name(input, BlendCell::Corner(p)),
            (None, None) => name(at, cell),
        },
        // An older round ends in an end face only where it did: elsewhere it would stop in a step, where the rounds in
        // the opposite order run on.
        BlendCell::End(e, v) => match spine_of.get(&e) {
            Some(spine) => joints.ends.get(&(v, spine.round)).cloned(),
            None => match end_in_input(input, &unblended.vertices, e, v) {
                Some(end) => name(input, end),
                None => name(at, cell),
            },
        },
    };
    let result = arranged(world, body, &alive, options, (&new, &after), &bare, &mut named, met).ok()?;
    if !chord::keep_to_their_chords((world, &result.faces), given, (&bare, &new), options.call) {
        return None;
    }
    reblend::name_parts(world, input, &result.faces, &unblended.spines);
    merge_passed_vertices(world, body, input);
    Some(result)
}

/// The chains of the blends `call`, spines of one call ([`reblend::calls`]), on their edges: every spine a chain of its
/// own along its edges and, beyond them, along the edges of `created` that continue it tangentially (over kinks up to
/// `kink`, which also holds for the joints of its own edges), with its section as that chain takes it
/// ([`reblend::Spine::section_along_edges`]). The closed edge of a closed run becomes a ring again first where it can
/// ([`reblend::Spine::close_into_ring`]). Phase A splits an edge where a blend runs out inside it, and closes the ends
/// where its faces become tangent as `rule` says; the splits are appended to `splits`.
///
/// `spine_of` receives per edge of the chains (the edges of the spines, or their pieces after the splits, and the
/// edges of `created` a chain goes on along) its spine: what names a face of the blend of that edge. An edge of
/// `created` has the spine of the edge of its chain nearest before it in the order of the chain, or else after it.
///
/// # Errors
/// Those of phase A ([`definition::chains`]), e.g. [`BlendError::SmoothEdge`] for an edge of a spine along which its
/// supports meet smoothly.
///
/// # Cost
/// Phase A for the edges of the spines.
fn spine_chains<'s>(
    world: &mut World,
    body: BodyId,
    call: &[&'s reblend::Spine],
    (created, kink): (&BTreeSet<EdgeId>, f64),
    rule: TangentRule<'_>,
    splits: &mut Vec<EdgePieces>,
    spine_of: &mut BTreeMap<EdgeId, &'s reblend::Spine>,
) -> Result<Vec<Chain>, BlendError> {
    for spine in call {
        spine.close_into_ring(world);
    }
    let mut specs = Vec::with_capacity(call.len());
    for &spine in call {
        spine_of.extend(spine.edges.iter().map(|&e| (e, spine)));
        specs.push(BlendChainSpec {
            edges: spine.edges.clone(),
            section: spine.section_along_edges(world),
            skip_unblendable: false,
            courses: spine.section_courses(world),
        });
    }
    let before = splits.len();
    let propagate = (|e: EdgeId| created.contains(&e), kink);
    let chains = definition::chains(world, body, &specs, propagate, rule, splits)?;
    for split in &splits[before..] {
        if let Some(&spine) = spine_of.get(&split.edge) {
            spine_of.extend(split.pieces.iter().map(|&piece| (piece, spine)));
        }
    }
    for chain in &chains {
        let known = |e: &EdgeId| spine_of.get(e).copied();
        let continued: Vec<(EdgeId, &reblend::Spine)> = chain
            .edges
            .iter()
            .enumerate()
            .filter(|(_, e)| !spine_of.contains_key(e))
            .filter_map(|(at, &e)| {
                let before = chain.edges[..at].iter().rev().find_map(known);
                Some((e, before.or_else(|| chain.edges[at..].iter().find_map(known))?))
            })
            .collect();
        spine_of.extend(continued);
    }
    Ok(chains)
}

/// Merges the edges at every vertex of `body` that `input` does not have and that lies between two pieces of one
/// edge: rounds built one after the other leave such points where a sheet of an earlier one passed and a later one took
/// it away again. Such a vertex is no object of the shape, and a later chain that runs along the edge would stop at it.
///
/// # Cost
/// O(vertices of the body), and a merge per vertex of that kind.
fn merge_passed_vertices(world: &mut World, body: BodyId, input: &World) {
    let vertices: Vec<VertexId> = world.body(body).vertices().map(|v| v.id()).collect();
    for v in vertices {
        if input.vertices().try_get(v).is_none() && world.vertices().try_get(v).is_some() {
            crate::merge::merge_edges_at(world, v);
        }
    }
}

/// Builds the blends `spines` of one call again on `body`, which no longer has them: blends a local operation took out
/// ([`reblend::unblend`]), on the sharp edges between their supports in its result. They are built as the call that
/// built them was ([`arranged`]), with what they record of it ([`BlendCall`]): the same corners, the same policy of
/// overflows, the same order at the corners of both convexities and the same way of closing where the faces become
/// tangent, each blend along its own edges and, like a later round of one blend, on along the tangential edges that the
/// calls before it created (`created`). Where the recorded order fails on this body, the call is arranged anew, as a
/// new blend of its edges, and where it closed as its faces told and they no longer do, it is closed at such an end.
/// Every face of the blend of a spine carries the name of the spine: the face along its edges, and a corner face or an
/// end face where none was taken out; a face of the run of a course the name of the face of the old run at its place
/// ([`reblend::name_parts`]); a corner face or an end face in the place of one taken out its name (`joints`). The namer
/// at the end of the feature tells apart faces of one name.
///
/// # Parameters
/// - `world`: the world of `body`, changed in place.
/// - `body`: the solid.
/// - `spines`: the blends to build, each on its edges of `body`.
/// - `joints`: the names of the corner faces and end faces taken out, at the vertices of `body` where they were.
/// - `created`: the edges of the faces that earlier calls built on `body` for the same blends taken out: the edges
///   those calls created, which no spine could name.
///
/// # Returns
/// The new faces of the blend ([`BlendResult`]).
///
/// # Preconditions
/// `spines` is not empty and its spines record one call ([`reblend::calls`]); their edges are edges of `body`; no edge
/// is in two spines; every spine has a name.
///
/// # Errors
/// Those of [`crate::OperationsWorld::blend`]. The world is a working copy then, in no meaningful state.
///
/// # Cost
/// That of a blend of the edges of the spines; twice where the recorded order fails, and as much again where the faces
/// no longer tell an end.
pub(crate) fn blend_again(
    world: &mut World,
    body: BodyId,
    spines: &[reblend::Spine],
    joints: &JointNames,
    created: &BTreeSet<EdgeId>,
) -> Result<BlendResult, BlendError> {
    let options = BlendOptions::again(spines[0].call);
    Trace::span(Span::Blend, Module::Operations, || {
        flag_smooth_edges(world, body);
        options
            .closing_where_told_fails(world, |world, options| {
                built_again(world, body, spines, joints, created, options)
            })
            .map_err(|failure| failure.error)
    })
}

/// One run of [`blend_again`] with `options`, on `body` with its smooth edges flagged.
///
/// # Errors
/// Those of [`blend_again`], with what the run met.
fn built_again(
    world: &mut World,
    body: BodyId,
    spines: &[reblend::Spine],
    joints: &JointNames,
    created: &BTreeSet<EdgeId>,
    options: BlendOptions,
) -> Result<BlendResult, BlendFailure> {
    let met = Met::default();
    let input = world.clone();
    let mut splits = Vec::new();
    let mut spine_of = BTreeMap::new();
    let call: Vec<&reblend::Spine> = spines.iter().collect();
    let along = (created, options.propagation.kink());
    let chains = spine_chains(
        world,
        body,
        &call,
        along,
        met.rule(&options),
        &mut splits,
        &mut spine_of,
    )
    .map_err(|error| met.failure(error))?;
    // The edges of the spines, which every arrangement must blend.
    let all = BlendChainSpec {
        edges: spines.iter().flat_map(|s| s.edges.iter().copied()).collect(),
        section: spines[0].section.clone(),
        skip_unblendable: false,
        courses: SectionCourses::default(),
    };
    let all = as_pieces(&[all], &splits);
    let bare = world.clone();
    // A corner lies among blended edges only, each of a spine or a piece of one.
    let mut named = |at: &World, cell: BlendCell| match cell {
        BlendCell::Blend(e) => {
            let spine = spine_of.get(&e)?;
            spine.name_of_piece(&bare, &input, e).or_else(|| spine.name.clone())
        }
        BlendCell::End(e, v) => {
            let spine = spine_of.get(&e)?;
            joints.ends.get(&(v, spine.round)).or(spine.name.as_ref()).cloned()
        }
        BlendCell::Corner(v) => match joints.corners.get(&v) {
            Some(name) => Some(name.clone()),
            None => {
                at.vertices().try_get(v)?;
                let spine = at.vertex(v).edges().find_map(|e| spine_of.get(&e.id()))?;
                spine.name.clone()
            }
        },
    };
    let result = notching_beyond_where_kept_fails(world, options, &met, |world, options| {
        let mut build = |world: &mut World, options: &BlendOptions| {
            arranged(world, body, &all, options, (&chains, &[]), &bare, &mut named, &met)
        };
        let anew = BlendOptions {
            order: MixedOrder::default(),
            ..options.clone()
        };
        build(world, &options)
            .or_else(|failure| {
                if anew.order == options.order {
                    return Err(failure);
                }
                *world = bare.clone();
                build(world, &anew).map_err(|_| failure)
            })
            .map_err(|error| met.failure(error))
    })?;
    reblend::name_parts(world, &input, &result.faces, spines);
    merge_passed_vertices(world, body, &input);
    Ok(result)
}

/// The end cell at the edge `e` and the vertex `v` of a later world as a cell of `input`, if `vertices` takes `v` back
/// to a vertex of it and it has `e`; none otherwise. The end of a rebuilt round lies on its spine, which `input` does
/// not have, and is asked of the world that has it.
pub(crate) fn end_in_input(
    input: &World,
    vertices: &BTreeMap<VertexId, VertexId>,
    e: EdgeId,
    v: VertexId,
) -> Option<BlendCell> {
    let &old = vertices.get(&v)?;
    input.edges().try_get(e).is_some().then_some(BlendCell::End(e, old))
}

impl Traced {
    /// A connected component of the sheet with a band on the Surface of
    /// another component. The pieces of a chain and both uses of each Curve
    /// must stay together when the chains are applied in separate rounds.
    ///
    /// # Cost
    /// O(P²) comparisons of Surfaces and O(P + R) space for P pieces and R rims,
    /// only after a failed round.
    fn separable_chains(&self) -> Option<BTreeSet<usize>> {
        let mut sets = pm_numerics::DisjointSets::new(self.sheet.pieces.len());
        let mut chains = BTreeMap::new();
        for (i, piece) in self.pieces.iter().enumerate() {
            if let Some(other) = chains.insert(piece.chain, i) {
                sets.union(i, other);
            }
        }
        for rim in &self.rims {
            if let [Some((a, _)), Some((b, _))] = rim.uses {
                sets.union(a, b);
            }
        }
        let components = sets.labels();
        let component = (0..self.pieces.len()).find(|&i| {
            (i + 1..self.pieces.len())
                .any(|j| components[i] != components[j] && on_one_surface(&self.pieces[i], &self.pieces[j]))
        })?;
        Some(
            chains
                .into_iter()
                .filter_map(|(chain, i)| (components[i] == components[component]).then_some(chain))
                .collect(),
        )
    }
}

/// Whether the bands of two pieces lie on one surface: the corners and the middle of the band of `a`, each within the
/// linear resolution of the surface of `b`, as far as that surface has data. Two surfaces that share five points of a
/// band of one cross section and are blends of one radius along parallel edges are one.
///
/// # Cost
/// Five projections.
fn on_one_surface(a: &trace::TracedPiece, b: &trace::TracedPiece) -> bool {
    let (band, other) = (a.band(), b.band());
    let (lo, hi) = (band.min, band.max);
    // Beyond the band of `b` by the size of that of `a`: bands on one surface may lie side by side.
    let reach = Box2::from_points([other.min - (hi - lo), other.max + (hi - lo)]);
    let reach = b.blended.surface.held_at_ends(reach);
    let middle = (lo + hi) * 0.5;
    [lo, hi, Vec2::new(lo.x, hi.y), Vec2::new(hi.x, lo.y), middle]
        .iter()
        .all(|uv| {
            let point = a.blended.surface.eval(uv.x, uv.y);
            classify(b.blended.surface.project(point, reach).1, LINEAR_RESOLUTION) != Comparison::Greater
        })
}

/// One round of a blend: the chains built in one pass of the phases B to D, with the options of the call they belong
/// to.
///
/// Invariant: at least one chain. Established by whoever arranges the rounds.
#[derive(Clone, Debug)]
struct Round {
    /// The chains.
    chains: Vec<Chain>,
    /// The options of their call, with the order in which its rounds were arranged ([`BlendCall::order`]).
    options: BlendOptions,
}

impl Round {
    /// The rounds `rounds` of the call with `options`. Where two of them divide the chains by their convexity, the
    /// options of each name that order, which the faces record.
    ///
    /// # Cost
    /// O(chains).
    fn of_call(rounds: Vec<Vec<Chain>>, options: &BlendOptions) -> Vec<Round> {
        let order = match &rounds[..] {
            [first, second]
                if first.iter().all(|c| c.convex == first[0].convex)
                    && second.iter().all(|c| c.convex != first[0].convex) =>
            {
                match first[0].convex {
                    true => MixedOrder::ConvexFirst,
                    false => MixedOrder::ConcaveFirst,
                }
            }
            _ => options.order,
        };
        rounds
            .into_iter()
            .map(|chains| Round {
                chains,
                options: BlendOptions {
                    order,
                    ..options.clone()
                },
            })
            .collect()
    }
}

/// What the rounds of a blend have made of the Body so far.
///
/// Invariant: every Face in it is one of the World as the last step left it. Established by [`Built::add`] and
/// [`Built::add_corners`].
#[derive(Default)]
struct Built {
    /// The Faces of the blend that are left, in the order of the rounds and of the pieces in each.
    faces: Vec<FaceId>,
    /// The flat end Faces among them that stand in front of a wall, each with the failure that names it
    /// ([`Sewn::wrong_ends`]).
    wrong_ends: Vec<(FaceId, BlendError)>,
    /// Every split of an Edge of the input, in the order in which they happened.
    splits: Vec<EdgePieces>,
    /// Per round, the pieces its imprint split the Faces of the Body into, by which a closed corner finds its Faces.
    support_pieces: Vec<BTreeMap<FaceId, Vec<FaceId>>>,
}

impl Built {
    /// Adds what the next round has sewn, which has left `world`. A Face of the rounds before stays with the pieces of
    /// it that this round has left.
    ///
    /// # Cost
    /// O(Faces of the blend · log of the supports of the round).
    fn add(&mut self, world: &World, sewn: Sewn) {
        let left = |face: FaceId| {
            let pieces = sewn.supports.get(&face).cloned().unwrap_or_else(|| vec![face]);
            pieces.into_iter().filter(|&f| world.faces().try_get(f).is_some())
        };
        self.faces = self.faces.iter().copied().flat_map(left).chain(sewn.faces).collect();
        self.wrong_ends = std::mem::take(&mut self.wrong_ends)
            .into_iter()
            .flat_map(|(face, refusal)| left(face).map(move |piece| (piece, refusal.clone())))
            .chain(sewn.wrong_ends)
            .collect();
        self.splits.extend(sewn.splits);
        self.support_pieces.push(sewn.supports);
    }

    /// Adds the `corner_faces`, which cut the Faces of the rounds and have left `world`.
    ///
    /// # Cost
    /// O(Faces of the blend).
    fn add_corners(&mut self, world: &World, corner_faces: Vec<FaceId>) {
        let is_left = |face: FaceId| world.faces().try_get(face).is_some();
        self.faces.extend(corner_faces);
        self.faces.retain(|&face| is_left(face));
        self.wrong_ends.retain(|&(face, _)| is_left(face));
    }
}

/// Phases B to D of the rounds of a blend, in their order. Where the sewing of the first round fails,
/// `on_common_surface` receives [`Traced::separable_chains`] of its sheet; `met` notes what the passes of phase B
/// met ([`phase_b`]).
///
/// # Errors
/// Those of [`blend`]. [`BlendError::WallBeyondEnd`] where a flat end Face in front of a wall is left in the finished
/// Body, or was left when a later step failed: what comes after a wrong Face says less than that Face.
#[allow(
    clippy::too_many_arguments,
    reason = "the inputs of the blend, its rounds, and what a failure tells them"
)]
fn run_rounds(
    world: &mut World,
    body: BodyId,
    specs: &[BlendChainSpec],
    mut rounds: Vec<Round>,
    input: &World,
    name: &mut impl FnMut(&World, BlendCell) -> Option<Name>,
    on_common_surface: &mut Option<BTreeSet<usize>>,
    met: &Met,
) -> Result<BlendResult, BlendError> {
    // The closed corners of chamfers, of every round and of either convexity, are closed once every round is built.
    let chamfer_corners = chamfer_corner::chamfer_corners(world, &rounds)?;
    let first_round = |world: &World, rounds: &[Round]| {
        let (round, later) = (&rounds[0], later_edges(&rounds[1..]));
        phase_b(world, &round.chains, &later, &round.options, met)
    };
    let traced = match first_round(world, &rounds)? {
        trace::Tracing::Traced(traced) => *traced,
        trace::Tracing::Overlap(..) => {
            assert!(
                rounds[0].chains.iter().any(|c| c.convex) && rounds[0].chains.iter().any(|c| !c.convex),
                "the chains of a round of one convexity: their strips cannot overlap with another"
            );
            let Round { chains, options } = rounds.remove(0);
            let split = definition::split_rounds(chains, options.order.convex_first());
            rounds.splice(0..0, Round::of_call(split, &options));
            let tracing = first_round(world, &rounds)?;
            single_convexity(world, tracing)?
        }
    };
    let pieces = traced.sheet.pieces.iter();
    let names: Vec<Name> = pieces.map(|p| named(name, input, p.cell)).collect::<Result<_, _>>()?;
    let first = phase_c(world, &rounds[0].chains, &traced, names, met).inspect_err(|_| {
        *on_common_surface = traced.separable_chains();
    })?;
    let mut built = Built::default();
    built.add(world, first);
    let finished = finish_rounds(
        world,
        body,
        specs,
        (&rounds, &chamfer_corners),
        input,
        name,
        met,
        &mut built,
    );
    match built.wrong_ends.into_iter().next() {
        Some((_, refusal)) => Err(refusal),
        None => finished.map(|()| BlendResult { faces: built.faces }),
    }
}

/// The later ones of `rounds` on what the first has `built`, the closed corners of the chamfers, and the checks of the
/// whole result. `built` holds what the last step has left that succeeded.
///
/// # Errors
/// Those of [`blend`].
#[allow(
    clippy::too_many_arguments,
    reason = "the inputs of the blend, its rounds, and what they have built"
)]
fn finish_rounds(
    world: &mut World,
    body: BodyId,
    specs: &[BlendChainSpec],
    (rounds, chamfer_corners): (&[Round], &[chamfer_corner::ChamferCorner]),
    input: &World,
    name: &mut impl FnMut(&World, BlendCell) -> Option<Name>,
    met: &Met,
    built: &mut Built,
) -> Result<(), BlendError> {
    check(input, world, body)?;
    for (i, round) in rounds.iter().enumerate().skip(1) {
        let lineage = Lineage::new(input, world, &built.splits);
        let later: Vec<EdgeId> = later_edges(&rounds[i + 1..])
            .into_iter()
            .flat_map(|e| lineage.pieces(world, e))
            .collect();
        let sewn = second_round(world, body, specs, (round, &later), &lineage, name, met)?;
        built.add(world, sewn);
        check(input, world, body)?;
    }
    let pieces = (&built.support_pieces[..], &built.faces[..]);
    let corner_faces = chamfer_corner::cut_corners(world, body, chamfer_corners, pieces, &mut |_: &World, cell| {
        name(input, cell).unwrap_or_else(|| crate::unnamed(cell))
    })?;
    if !corner_faces.is_empty() {
        built.add_corners(world, corner_faces);
        check(input, world, body)?;
    }
    // A face of the blend whose sharp rims cross bounds no region: two faces of the body reach each other in its band
    // without an edge between them. A property of the result once every round is sewn: a round may leave a rim
    // that the next one takes away.
    let first = rounds[0].chains[0].edges[0];
    match crossed_rims(world, &built.faces) {
        Ok(None) => {}
        Ok(Some(crossing)) => return Err(BlendError::Unclosed(crossing, None)),
        Err((beyond, why)) => {
            return Err(BlendError::IntersectionFailed(
                BlendCell::Blend(first),
                SewPartner::Face(beyond),
                why,
            ));
        }
    }
    passes_through_nothing(world, body, input)
}

/// The name `name` gives the piece of a blend that is `cell` of `world`.
///
/// # Errors
/// [`BlendError::NoCap`] for an end face without a name: the round may not end in one at that vertex.
fn named(
    name: &mut impl FnMut(&World, BlendCell) -> Option<Name>,
    world: &World,
    cell: BlendCell,
) -> Result<Name, BlendError> {
    match (name(world, cell), cell) {
        (Some(name), _) => Ok(name),
        (None, BlendCell::End(_, v)) => Err(BlendError::NoCap(v)),
        (None, BlendCell::Blend(_) | BlendCell::Corner(_)) => crate::unnamed(cell),
    }
}

/// Checks that no Face the blend created or changed passes through another Face of the body. The sewing cuts the sheet
/// only with what one of its curves or an Edge of the body leads to; a sheet that enters a Face inside the boundary of
/// both, e.g. that of a cavity behind a wall thinner than the round, leaves both whole.
///
/// # Parameters
/// - `input`: the World before the blend, an earlier version of `world`, whose body does not pass through itself.
///
/// # Errors
/// [`BlendError::Breakthrough`] with the Face of `input` the sheet passes through; [`BlendError::NotManifold`] with a
/// point of one of the two where the blend created both.
///
/// # Cost
/// The changed Faces, and [`FaceAlgorithmsBodyRef::crossing_faces_of`] for them.
fn passes_through_nothing(world: &World, body: BodyId, input: &World) -> Result<(), BlendError> {
    let changed: Vec<FaceId> = world.changed_faces(input).into_iter().collect();
    let Some((a, b)) = world.body(body).crossing_faces_of(&changed) else {
        return Ok(());
    };
    match [a, b].into_iter().find(|&f| input.faces().try_get(f).is_some()) {
        Some(face) => Err(BlendError::Breakthrough(face)),
        None => {
            let face = world.face(a);
            let at = face.lanes().next().map(|lane| lane.edge().middle());
            Err(BlendError::NotManifold(at.into_iter().collect()))
        }
    }
}

/// A face of the body beyond a sharp edge of the rim of one of `faces`, the faces of a blend in its result, where that
/// edge crosses another sharp edge of the same rim away from the vertices of both: the rims of that face of the blend
/// cross, and it bounds no region. The contact curves and the cross curves of a blend are laid out side by side and
/// are smooth edges; the sharp edges of a face of the blend are its cuts with the faces that cap it or grow up to it.
/// Two of those faces meet in an edge of the body between them, and where that edge pierces the blend the rim has a
/// vertex. Faces without such an edge, which grew behind the overflows of both sides of a blend until they reached
/// each other in its band, would need a new edge between them there, which the sewing does not build.
///
/// # Errors
/// The face beyond the first of two edges whose intersection fails, with that failure.
///
/// # Cost
/// Per pair of sharp edges of the rim of one face without a common vertex whose boxes meet, one intersection of two
/// curves; for a face capped at both ends, the comparison of two boxes.
fn crossed_rims(world: &World, faces: &[FaceId]) -> Result<Option<FaceId>, (FaceId, IntersectionError)> {
    let share_a_vertex = |a: EdgeRef<'_>, b: EdgeRef<'_>| a.vertices().any(|v| b.vertices().any(|w| w.id() == v.id()));
    let at_a_vertex =
        |e: EdgeRef<'_>, x: Vec3, tol: f64| e.vertices().any(|v| x.coincides(v.point(), v.tolerance() + tol));
    for &f in faces {
        let mut sharp: Vec<EdgeRef<'_>> = Vec::new();
        for edge in world.face(f).edges() {
            if !edge.is_smooth() && !sharp.iter().any(|x| x.id() == edge.id()) {
                sharp.push(edge);
            }
        }
        for (k, &a) in sharp.iter().enumerate() {
            let box_a = a.curve().bounding_box(a.t0(), a.t1());
            for &b in &sharp[k + 1..] {
                if share_a_vertex(a, b) || !b.curve().bounding_box(b.t0(), b.t1()).intersects(&box_a) {
                    continue;
                }
                let beyond = a.faces().map(|g| g.id()).find(|&g| g != f).unwrap_or(f);
                let tol = a.tolerance() + b.tolerance();
                let x = a
                    .curve()
                    .intersect_curve(b.curve(), a.t0(), a.t1(), b.t0(), b.t1(), tol)
                    .map_err(|why| (beyond, why))?;
                let crosses = x.points.iter().any(|p| {
                    let position = a.curve().eval(p.t);
                    !at_a_vertex(a, position, tol) && !at_a_vertex(b, position, tol)
                });
                if crosses {
                    return Ok(Some(beyond));
                }
            }
        }
    }
    Ok(None)
}

/// The edges of the chains of `rounds`, in their order: what the call rounds after the round before them.
///
/// # Cost
/// O(edges of the rounds), one allocation.
fn later_edges(rounds: &[Round]) -> Vec<EdgeId> {
    rounds
        .iter()
        .flat_map(|r| &r.chains)
        .flat_map(|c| c.edges.iter().copied())
        .collect()
}

/// Phase B of a round; `later` are the edges of the rounds after it on the body as it is ([`later_edges`]). Each fact
/// of `met` becomes true where the trace met it, and stays as it was otherwise: over all passes of a blend they say
/// whether [`OverflowPolicy::keep_before_rounds`] and [`BlendOptions::notch_beyond`] were read, and whether the way of
/// closing at an end that the faces do not tell was.
fn phase_b(
    world: &World,
    chains: &[Chain],
    later: &[EdgeId],
    options: &BlendOptions,
    met: &Met,
) -> Result<Tracing, BlendError> {
    Trace::span(Span::BlendGeometry, Module::Operations, || {
        let along = trace::Continuations::closing(options.tangent_ends()).with_rows_beyond(options.rows_beyond);
        let tracing = trace::trace(world, chains, later, options, &along);
        if along.met_opposite_round() {
            met.opposite_round.set(true);
        }
        if along.kept_beyond() {
            met.kept_beyond.set(true);
        }
        if along.rolled_beyond() {
            met.rolled_beyond.set(true);
        }
        if along.met_untold_end() {
            met.untold_end.set(true);
        }
        if let Ok(Tracing::Traced(traced)) = &tracing {
            trace::step_sheet(traced);
        }
        tracing
    })
}

/// Phase C of a round. A sheet with an end Face in front of a wall fails with that wall, and one traced only after a
/// retry with what made the retry necessary, whatever its sewing says ([`Traced::known_failure`]); the retries by
/// arrangement (`BlendError::is_unsewn`) then do not run.
///
/// # Errors
/// Those of the sewing; [`BlendError::CannotExtend`] of an Edge whose band was sewn with a Face on a row that finds no
/// proof, noted in `met`.
fn phase_c(
    world: &mut World,
    chains: &[Chain],
    traced: &Traced,
    names: Vec<Name>,
    met: &Met,
) -> Result<Sewn, BlendError> {
    Trace::span(Span::BlendSew, Module::Operations, || {
        let sewn = stitch::boundary(world, chains, traced, names)
            .and_then(stitch::Boundary::sew)
            .map_err(|failure| traced.known_failure().unwrap_or(failure))?;
        match sewn.unproven {
            None => Ok(sewn),
            Some(edge) => {
                met.unproven_row.set(true);
                Err(BlendError::CannotExtend(
                    ExtendTarget::Edge(edge),
                    DomainLimit::NoSection,
                ))
            }
        }
    })
}

/// The traced sheet of a round of chains meant to have one convexity.
///
/// # Errors
/// [`BlendUnsupported::Strip`] of a face of the first edge where the strips overlap with different convexities all the
/// same: the pieces of a chain that survive an earlier round are classified anew, and an earlier round can turn the
/// faces at one of them so that its convexity changes.
fn single_convexity(world: &World, tracing: Tracing) -> Result<Traced, BlendError> {
    match tracing {
        Tracing::Traced(traced) => Ok(*traced),
        Tracing::Overlap(a) => {
            let face = world
                .edge(a)
                .faces()
                .next()
                .expect("a blended edge bounds a face of the body")
                .id();
            Err(BlendError::Unsupported(BlendUnsupported::Strip(face)))
        }
    }
}

/// Whether `face` lies on the surface of one of `supports`, the supports of a blend: it is one of them, or another
/// face on the same surface, such as a support cut in two by a hole, or the piece of the mantle of a cylinder that a
/// hollow torus around it cuts off its support. The blend surface touches the surface of each of its supports along
/// its contact curve, tangentially for a round; it meets every face elsewhere as it meets any face, and a face on that
/// surface too where the surface comes back to the sheet away from the contact curve (the wall of a ring on the far
/// side of a narrow top a round notches, the side of a twisted ring at its other place across its side edge). So the
/// sewing cuts such a face only where an event of the two lies away from the contact curve on that surface, with the
/// contact curves handed over as known branches (C2), and phase B takes the face beyond an edge of a support for no
/// cap where it lies on the surface of a support at the place where the sheet touches it
/// ([`beyond_on_a_support`]).
///
/// The surfaces are compared as sets of points, from their definitions ([`Surface::coincidence`]), with the directions
/// over the box of both faces and the positions within the tolerance with which the face algorithms intersect them
/// ([`FaceAlgorithmsFaceRef::intersection_tolerance`]); where the definitions do not tell, the face lies on another
/// surface. A face also lies on the surface of a support where both are pieces of one tube of an earlier blend, joined
/// across smooth edges: a support whose surface is a blend surface of constant radius, and the faces reached from it
/// across smooth edges whose blend surfaces roll the same ball between the same supports
/// ([`pm_geometry::BlendSurface::rolls_same_ball`]).
///
/// # Preconditions
/// `face` and every face of `supports` are faces of `world`.
///
/// # Cost
/// Per support a comparison of the surfaces: O(1) for analytic surfaces and for sweeps with analytic profiles, O(data)
/// for a fitted one of the same kind; for surfaces that are not equal values the tolerances of the edges of both faces,
/// O(lanes of both), and where their positions agree and a direction decides, the boxes of both faces in space. For a
/// face on a blend surface of constant radius, per face of its tube joined to it per smooth edge one comparison of the
/// definitions of two blend surfaces; a face of any other surface, or with no such neighbour, ends there.
pub(super) fn is_on_a_support(world: &World, supports: &[FaceId], face: FaceId) -> bool {
    is_on_a_support_by(world, supports, face, &mut BTreeMap::new())
}

/// [`is_on_a_support`] with the largest tolerance of the edges of each face asked about kept in `tolerances`, for a
/// caller that asks it of many pairs of supports and faces (the tolerance of a pair, [`pair_tolerance`], is the larger
/// of two of them): each walks the lanes of its face once and not once per pair.
///
/// # Preconditions
/// `tolerances` holds only the largest tolerances of the edges of faces of `world`, as it is.
///
/// # Cost
/// As for [`is_on_a_support`], with the tolerance of a pair from the two kept, O(1), instead of the walk of the lanes of
/// both faces.
pub(super) fn is_on_a_support_by(
    world: &World,
    supports: &[FaceId],
    face: FaceId,
    tolerances: &mut BTreeMap<FaceId, f64>,
) -> bool {
    let mut on_support = |f: FaceId| {
        let face = world.face(f);
        supports.iter().any(|&s| {
            let support = world.face(s);
            let size = || support.space_box().union(&face.space_box()).diagonal();
            s == f
                || support.surface() == face.surface()
                || support.surface().coincidence(
                    face.surface(),
                    pair_tolerance(
                        *tolerances.entry(s).or_insert_with(|| support.largest_edge_tolerance()),
                        *tolerances.entry(f).or_insert_with(|| face.largest_edge_tolerance()),
                    ),
                    size,
                ) == Coincidence::Same
        })
    };
    if on_support(face) {
        return true;
    }
    let Surface::Blend(blend) = world.face(face).surface() else {
        return false;
    };
    // The faces of the tube of `face` joined to it across smooth edges, found breadth first.
    let mut tube = vec![face];
    let mut next = 0;
    while let Some(&f) = tube.get(next) {
        next += 1;
        for edge in world.face(f).edges().filter(|e| e.is_smooth()) {
            for g in edge.faces().map(|g| g.id()) {
                let same_ball = matches!(world.face(g).surface(), Surface::Blend(b) if blend.rolls_same_ball(b));
                if !same_ball || tube.contains(&g) {
                    continue;
                }
                if on_support(g) {
                    return true;
                }
                tube.push(g);
            }
        }
    }
    false
}

/// Whether the face beyond `lane`, a lane of a support of a blend, lies on the surface of one of `supports` at the
/// place where the sheet touches it ([`is_on_a_support`]), so that it caps nothing there. The sheet touches the surface
/// of a support only along its contact curve, which reaches the edge of the lane at the place of the lane on its
/// surface; the face beyond meets the edge at the place of its own lane. Where the two places are one, the sheet meets
/// the face beyond at the edge only along the contact curve, which runs on over it. Where they are two places of one
/// surface ([`pm_topology::EdgeRef::lies_at_two_places`]: the surface meets itself along the edge, as the side face of
/// a twisted sweep with both rims on one side edge does, at the angle of the profile), the event at the edge lies away
/// from the contact curve on the surface of the face beyond, and that face caps the blend like any face, though it is
/// the support itself. False where the lane has no partner.
///
/// # Cost
/// That of [`is_on_a_support`]; for a face on the surface of a support the places of the edge.
pub(super) fn beyond_on_a_support(world: &World, supports: &[FaceId], lane: LaneRef<'_>) -> bool {
    lane.partner()
        .is_some_and(|o| is_on_a_support(world, supports, o.face().id()) && !lane.edge().lies_at_two_places())
}

/// The second round on the result of the first: its chains built anew from the surviving pieces of their edges and
/// propagated over the tangential edges the first round created, which the caller could not name, and where its options
/// ask for it over every tangential edge of the body as the first round left it ([`Propagation::BodyAsRounded`]; never
/// for blends built again, [`BlendOptions::again`]); then B, C and D, with `later` the pieces of the edges of the
/// rounds after it ([`phase_b`]). Its errors name the objects of the call where the lineage knows them.
///
/// A piece of an edge of a chain whose courses vary keeps the part of the own section of the edge over it
/// ([`Chain::section_of_piece`]); the propagation does not go on from a piece whose section varies, and an edge it adds
/// beyond a piece of a constant one takes that ([`definition::chains_with`]).
///
/// # Errors
/// [`BlendError::Consumed`] for the first edge given without `skip_unblendable` in a chain of which no piece of any
/// edge survived the first round. An edge gone from a chain that goes on beside it goes without a word, as a part of a
/// longer one would: where vertices divide a run into edges is no part of its shape. So does a chain of edges that may
/// be passed over;
/// [`BlendError::CourseWithoutLength`] where the part of a course over a piece has no arc length. The errors of the
/// phases.
#[allow(
    clippy::too_many_arguments,
    reason = "the inputs of the blend, and what its passes met"
)]
fn second_round(
    world: &mut World,
    body: BodyId,
    specs: &[BlendChainSpec],
    (Round { chains, options }, later): (&Round, &[EdgeId]),
    lineage: &Lineage,
    name: &mut impl FnMut(&World, BlendCell) -> Option<Name>,
    met: &Met,
) -> Result<Sewn, BlendError> {
    let mut explicit: Vec<EdgeId> = specs
        .iter()
        .filter(|s| !s.skip_unblendable)
        .flat_map(|s| s.edges.iter().copied())
        .collect();
    explicit.sort_unstable();
    let mut pieces = Vec::with_capacity(2 * chains.len());
    // The own sections of the pieces of the edges of chains whose courses vary: each keeps the part of its course.
    let mut known: BTreeMap<EdgeId, Arc<BlendSection>> = BTreeMap::new();
    for chain in chains {
        let mut named = Vec::new();
        let mut others = Vec::new();
        let courses = chain.recorded.values().any(|s| !Arc::ptr_eq(s, &chain.section));
        let left: Vec<(EdgeId, Vec<EdgeId>)> = chain.edges.iter().map(|&e| (e, lineage.pieces(world, e))).collect();
        let is_given = |e: EdgeId| explicit.binary_search(&e).is_ok();
        if left.iter().all(|(_, alive)| alive.is_empty())
            && let Some(&e) = chain.edges.iter().find(|&&e| is_given(e))
        {
            return Err(BlendError::Consumed(e));
        }
        for (e, alive) in left {
            if courses {
                for &piece in &alive {
                    known.insert(piece, chain.section_of_piece(world, e, piece)?);
                }
            }
            if is_given(e) { &mut named } else { &mut others }.extend(alive);
        }
        for (edges, skip_unblendable) in [(named, false), (others, true)] {
            pieces.push(BlendChainSpec {
                edges,
                section: chain.section.clone(),
                skip_unblendable,
                courses: SectionCourses::default(),
            });
        }
    }
    let mut defined = Vec::new();
    let chains = Trace::span(Span::BlendDefinition, Module::Operations, || {
        let follows = |e| options.propagation.follows_tangents_of_the_result() || lineage.is_new(e);
        definition::chains_with(
            world,
            body,
            &pieces,
            &known,
            (follows, options.propagation.kink()),
            met.rule(options),
            &mut defined,
        )
    });
    // Phase A splits the edges where the blend runs out inside them: their pieces stand for the edges of the input too.
    let lineage = &lineage.extended(world, &defined);
    let chains = chains.map_err(|error| lineage.error(error, &[]))?;
    if chains.is_empty() {
        return Ok(Sewn {
            faces: Vec::new(),
            wrong_ends: Vec::new(),
            unproven: None,
            splits: defined,
            supports: BTreeMap::new(),
        });
    }
    let tracing = phase_b(world, &chains, later, options, met).map_err(|error| lineage.error(error, &chains))?;
    let traced = single_convexity(world, tracing).map_err(|error| lineage.error(error, &chains))?;
    let mut names = Vec::with_capacity(traced.sheet.pieces.len());
    for p in &traced.sheet.pieces {
        let cell = lineage.cell(p.cell, &chains).ok_or_else(|| match p.cell {
            BlendCell::Corner(v) => BlendError::Unsupported(BlendUnsupported::Vertex(v)),
            BlendCell::End(_, v) => BlendError::NoCap(v),
            BlendCell::Blend(_) => {
                unreachable!("a blend of the second round lies along a chain with a piece of an edge of the call")
            }
        })?;
        names.push(named(name, &lineage.input, cell).map_err(|error| lineage.error(error, &chains))?);
    }
    let mut sewn = phase_c(world, &chains, &traced, names, met).map_err(|error| lineage.error(error, &chains))?;
    sewn.splits.splice(0..0, defined);
    for (_, refusal) in &mut sewn.wrong_ends {
        *refusal = lineage.error(refusal.clone(), &chains);
    }
    Ok(sewn)
}

/// The lineage of the rounds: from the edges and vertices of the body after the splits of a phase A or a first round
/// back to the objects of the body before them that they are pieces of or stand for.
///
/// Invariant: every value is an object of the input, every key an object the splits split off or the round created;
/// an object of the input not listed maps to itself. Built by [`Lineage::new`] from the splits, which it keeps.
struct Lineage {
    /// The world before the splits.
    input: World,
    /// The splits of edges it follows, in the order they happened.
    splits: Vec<EdgePieces>,
    /// Per piece of an edge of the input that was split, that edge.
    edges: BTreeMap<EdgeId, EdgeId>,
    /// Per edge of the input that was split, all its pieces in the direction of its curve, kept or not.
    pieces: BTreeMap<EdgeId, Vec<EdgeId>>,
    /// Per vertex at the outer end of the first or last surviving piece of an edge of the input whose part beyond it
    /// is gone, the vertex that ended the edge there: the vertex of the input it stands for.
    vertices: BTreeMap<VertexId, VertexId>,
}

impl Lineage {
    /// The lineage on `world` from `input`, the world before the splits of edges `splits`, in the order they happened.
    ///
    /// # Cost
    /// O(splits · pieces) to follow the splits, O(log n) per piece.
    fn new(input: &World, world: &World, splits: &[EdgePieces]) -> Lineage {
        let mut edges: BTreeMap<EdgeId, EdgeId> = BTreeMap::new();
        for split in splits {
            let root = edges.get(&split.edge).copied().unwrap_or(split.edge);
            for &p in &split.pieces {
                edges.insert(p, root);
            }
        }
        edges.retain(|_, root| input.edges().try_get(*root).is_some());
        let mut roots: Vec<EdgeId> = edges.values().copied().collect();
        roots.sort_unstable();
        roots.dedup();
        let mut pieces = BTreeMap::new();
        let mut vertices = BTreeMap::new();
        for root in roots {
            let all = stitch::pieces_of(splits, root);
            let alive: Vec<EdgeId> = all
                .iter()
                .copied()
                .filter(|&p| world.edges().try_get(p).is_some())
                .collect();
            let edge = input.edge(root);
            if let (Some(&first), Some(start)) = (alive.first(), edge.start())
                && first != all[0]
                && let Some(at) = world.edge(first).start()
            {
                vertices.insert(at.id(), start.id());
            }
            if let (Some(&last), Some(end)) = (alive.last(), edge.end())
                && Some(&last) != all.last()
                && let Some(at) = world.edge(last).end()
            {
                vertices.insert(at.id(), end.id());
            }
            pieces.insert(root, all);
        }
        Lineage {
            input: input.clone(),
            splits: splits.to_vec(),
            edges,
            pieces,
            vertices,
        }
    }

    /// The lineage on `world` after the further splits `more`, which followed those of this lineage.
    ///
    /// # Cost
    /// That of [`Lineage::new`] over all splits.
    fn extended(&self, world: &World, more: &[EdgePieces]) -> Lineage {
        let splits: Vec<EdgePieces> = self.splits.iter().chain(more).cloned().collect();
        Lineage::new(&self.input, world, &splits)
    }

    /// The surviving pieces of the edge `e` of the input in `world`, in the direction of its curve: the edge itself
    /// where the first round left it whole, none where it is gone.
    fn pieces(&self, world: &World, e: EdgeId) -> Vec<EdgeId> {
        let alive = |p: &EdgeId| world.edges().try_get(*p).is_some();
        match self.pieces.get(&e) {
            Some(all) => all.iter().copied().filter(alive).collect(),
            None => Some(e).into_iter().filter(alive).collect(),
        }
    }

    /// Whether the first round created the edge: it is no edge of the input and no piece of one.
    fn is_new(&self, e: EdgeId) -> bool {
        self.edge(e).is_none()
    }

    /// The edge of the input that `e` is or is a piece of.
    fn edge(&self, e: EdgeId) -> Option<EdgeId> {
        self.edges
            .get(&e)
            .copied()
            .or_else(|| self.input.edges().try_get(e).is_some().then_some(e))
    }

    /// The vertex of the input that `v` is or stands for.
    fn vertex(&self, v: VertexId) -> Option<VertexId> {
        self.vertices
            .get(&v)
            .copied()
            .or_else(|| self.input.vertices().try_get(v).is_some().then_some(v))
    }

    /// The cell of the input for a cell of the second round with the chains `chains`: the blend of a piece is that
    /// of its edge; that of an edge the first round created is that of the edge of the input it follows in its
    /// chain, at the start of the chain that of the next one; a corner is that of the vertex it stands for, an end face
    /// that of its edge and vertex. None for a corner or an end face at a vertex that stands for none.
    fn cell(&self, cell: BlendCell, chains: &[Chain]) -> Option<BlendCell> {
        match cell {
            BlendCell::Blend(e) => self
                .edge(e)
                .or_else(|| {
                    let chain = chains.iter().find(|c| c.edges.contains(&e))?;
                    let at = chain.edges.iter().position(|&x| x == e)?;
                    let before = chain.edges[..at].iter().rev().find_map(|&x| self.edge(x));
                    before.or_else(|| chain.edges[at + 1..].iter().find_map(|&x| self.edge(x)))
                })
                .map(BlendCell::Blend),
            BlendCell::Corner(v) => self.vertex(v).map(BlendCell::Corner),
            BlendCell::End(e, v) => match (self.cell(BlendCell::Blend(e), chains)?, self.vertex(v)?) {
                (BlendCell::Blend(e), v) => Some(BlendCell::End(e, v)),
                (BlendCell::Corner(_) | BlendCell::End(..), _) => {
                    unreachable!("the cell of a blend is a blend")
                }
            },
        }
    }

    /// `error` of the second round with the chains `chains`, its edges, vertices and cells mapped back to the input
    /// where they have a lineage, the rest as they are.
    fn error(&self, error: BlendError, chains: &[Chain]) -> BlendError {
        let e = |x: EdgeId| self.edge(x).unwrap_or(x);
        let v = |x: VertexId| self.vertex(x).unwrap_or(x);
        let cell = |c: BlendCell| self.cell(c, chains).unwrap_or(c);
        let participant = |partner| match partner {
            SewPartner::Edge(x) => SewPartner::Edge(e(x)),
            SewPartner::Sheet(other) => SewPartner::Sheet(cell(other)),
            SewPartner::Face(f) => SewPartner::Face(f),
        };
        match error {
            BlendError::LaminarEdge(x) => BlendError::LaminarEdge(e(x)),
            BlendError::SlitEdge(x) => BlendError::SlitEdge(e(x)),
            BlendError::SmoothEdge(x) => BlendError::SmoothEdge(e(x)),
            BlendError::TooSmall(x) => BlendError::TooSmall(e(x)),
            BlendError::ChainConflict(x) => BlendError::ChainConflict(v(x)),
            BlendError::Consumed(x) => BlendError::Consumed(e(x)),
            BlendError::ConsumesBody(x) => BlendError::ConsumesBody(e(x)),
            BlendError::SplitsBody(x) => BlendError::SplitsBody(e(x)),
            BlendError::NoSection(x, t) => BlendError::NoSection(e(x), t),
            BlendError::WrongMaterial(x, f, p, bounds) => BlendError::WrongMaterial(e(x), f, p, bounds),
            BlendError::CannotRunOut(x, t) => BlendError::CannotRunOut(e(x), t),
            BlendError::AngleMisses(x, t) => BlendError::AngleMisses(e(x), t),
            BlendError::NoCap(x) => BlendError::NoCap(v(x)),
            BlendError::SheetOpen(x, free) => BlendError::SheetOpen(v(x), e(free)),
            BlendError::WallBeyondEnd(x, f, contacts) => BlendError::WallBeyondEnd(v(x), f, contacts),
            BlendError::CornerFailed(x) => BlendError::CornerFailed(v(x)),
            BlendError::Overflow(x, y) => BlendError::Overflow(e(x), e(y)),
            BlendError::TakesAnotherEdge(x, y) => BlendError::TakesAnotherEdge(e(x), e(y)),
            BlendError::CannotExtend(ExtendTarget::Edge(x), why) => {
                BlendError::CannotExtend(ExtendTarget::Edge(e(x)), why)
            }
            BlendError::BelowMinimumSize(a, b) => BlendError::BelowMinimumSize(v(a), v(b)),
            BlendError::IntersectionFailed(c, partner, why) => {
                BlendError::IntersectionFailed(cell(c), participant(partner), why)
            }
            BlendError::UnverifiedBoundary(partner, interval) => {
                BlendError::UnverifiedBoundary(participant(partner), interval)
            }
            BlendError::Unsupported(reason) => BlendError::Unsupported(match reason {
                BlendUnsupported::RunOut(x) => BlendUnsupported::RunOut(e(x)),
                BlendUnsupported::Surface(x) => BlendUnsupported::Surface(e(x)),
                BlendUnsupported::Ring(x) => BlendUnsupported::Ring(e(x)),
                BlendUnsupported::Fold(x) => BlendUnsupported::Fold(e(x)),
                BlendUnsupported::Overflow(x, y) => BlendUnsupported::Overflow(e(x), e(y)),
                BlendUnsupported::Support(x, y) => BlendUnsupported::Support(e(x), e(y)),
                BlendUnsupported::Vertex(x) => BlendUnsupported::Vertex(v(x)),
                BlendUnsupported::Crease(x) => BlendUnsupported::Crease(v(x)),
                BlendUnsupported::Strip(f) => BlendUnsupported::Strip(f),
            }),
            BlendError::CourseWithoutLength(x) => BlendError::CourseWithoutLength(e(x)),
            BlendError::CannotExtend(ExtendTarget::Face(_), _)
            | BlendError::ControlOffRun(_)
            | BlendError::ControlsCoincide(..)
            | BlendError::ToleranceExceeded(..)
            | BlendError::Unclosed(..)
            | BlendError::Breakthrough(_)
            | BlendError::NotManifold(_) => error,
        }
    }
}

/// Phase D: the tolerances of the edges the blend made or cut and of their vertices grown to what they deviate
/// ([`seal_tolerances`]), then the local invariants of the topology; a violation of these is a bug of the operation.
///
/// # Errors
/// [`BlendError::ToleranceExceeded`] where a curve ends farther from its vertex than a tolerance may hold: a cut that
/// meets the rim of a blend at a flat angle and was traced only up to the zone of that place.
/// [`BlendError::NotManifold`] with the vertices around which the faces of `body` form more than one fan
/// ([`pm_topology::VertexRef::fans`]) and did not in `input`: the blends touch there in a point, and the material has
/// no thickness between them. The Euler characteristic shows one such vertex, two of them hide it.
///
/// # Cost
/// The check of the topology, a count of the fans at every vertex of the body, and a few evaluations per lane of every
/// edge that `input` does not have as it is.
fn check(input: &World, world: &mut World, body: BodyId) -> Result<(), BlendError> {
    Trace::span(Span::BlendCheck, Module::Operations, || {
        let same_range = |a: (f64, f64), b: (f64, f64)| {
            equal_exact(
                &a,
                &b,
                "the range of an edge before and after, a copy unless the edge was cut or grown",
            )
        };
        let changed: Vec<EdgeId> = world
            .body(body)
            .edges()
            .filter(|e| {
                input
                    .edges()
                    .try_get(e.id())
                    .is_none_or(|_| !same_range((e.t0(), e.t1()), (input.edge(e.id()).t0(), input.edge(e.id()).t1())))
            })
            .map(|e| e.id())
            .collect();
        seal_tolerances(world, &changed).map_err(|at| BlendError::ToleranceExceeded(at.position, at.deviation))?;
        let pinched: Vec<Vec3> = world
            .body(body)
            .vertices()
            .filter(|v| v.fans() > 1)
            .filter(|v| input.vertices().try_get(v.id()).is_none() || input.vertex(v.id()).fans() < v.fans())
            .map(|v| v.point())
            .collect();
        if !pinched.is_empty() {
            return Err(BlendError::NotManifold(pinched));
        }
        let errors = world.check_topology(CheckScope::Operation);
        if !errors.is_empty() {
            Bug::raise(
                BugKind::Check,
                Module::Operations,
                vec![world.body(body).name().clone()],
                format!("the result of a blend violates the topology: {errors:?}"),
            );
        }
        Trace::step(Module::Operations, "blend.D", || {
            (
                format!("check_topology: {} errors", errors.len()),
                vec![pm_trace::Tagged::value(
                    "world",
                    pm_analysis::TracedWorld::new(world.clone()),
                )],
            )
        });
        Ok(())
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A block with its Faces, and a Face that its World does not hold.
    fn block_and_a_face_that_is_gone() -> (World, BodyId, Vec<FaceId>, FaceId) {
        let mut world = World::new();
        let size = Vec3::new(10.0, 10.0, 10.0);
        let body = crate::boolean_tests::block(&mut world, 1, Vec3::ZERO, size);
        let faces = world.body(body).faces().map(|f| f.id()).collect();
        let mut larger = world.clone();
        let other = crate::boolean_tests::block(&mut larger, 2, size, size * 2.0);
        let gone = larger.body(other).faces().next().expect("a block has Faces").id();
        (world, body, faces, gone)
    }

    #[test]
    fn a_wrong_end_counts_as_long_as_a_piece_of_it_is_left() {
        let (world, body, f, gone) = block_and_a_face_that_is_gone();
        let v = world.body(body).vertices().next().expect("a block has corners").id();
        let refusal = |wall: FaceId| BlendError::WallBeyondEnd(v, wall, [Vec3::ZERO, Vec3::X]);
        let sewn = |faces: &[FaceId], wrong: &[FaceId], supports: BTreeMap<FaceId, Vec<FaceId>>| Sewn {
            faces: faces.to_vec(),
            wrong_ends: wrong.iter().map(|&end| (end, refusal(end))).collect(),
            unproven: None,
            splits: Vec::new(),
            supports,
        };
        let mut built = Built::default();
        built.add(&world, sewn(&f[..3], &f[1..3], BTreeMap::new()));
        assert_eq!(built.faces, f[..3]);
        assert_eq!(built.wrong_ends, [(f[1], refusal(f[1])), (f[2], refusal(f[2]))]);
        // The next round cuts the first of both ends in two, and takes the second one away.
        let pieces = BTreeMap::from([(f[1], vec![f[1], f[4]]), (f[2], vec![gone])]);
        built.add(&world, sewn(&f[3..4], &[], pieces));
        assert_eq!(built.faces, [f[0], f[1], f[4], f[3]]);
        assert_eq!(built.wrong_ends, [(f[1], refusal(f[1])), (f[4], refusal(f[1]))]);
        assert_eq!(built.support_pieces.len(), 2);
        // The Face of a corner that takes nothing away leaves both, and one that takes everything leaves none.
        built.add_corners(&world, vec![f[5]]);
        assert_eq!(built.faces, [f[0], f[1], f[4], f[3], f[5]]);
        assert_eq!(built.wrong_ends.len(), 2);
        built.add_corners(&World::new(), Vec::new());
        assert!(built.faces.is_empty() && built.wrong_ends.is_empty());
    }

    #[test]
    fn strips_of_different_convexity_in_a_round_of_one_fail_instead_of_being_a_bug() {
        let mut world = World::new();
        let body = crate::boolean_tests::block(&mut world, 1, Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0));
        let edge = world.body(body).edges().next().expect("a block has edges");
        let (id, face) = (edge.id(), edge.faces().next().expect("an edge has a face").id());
        assert!(matches!(
            single_convexity(&world, Tracing::Overlap(id)),
            Err(BlendError::Unsupported(BlendUnsupported::Strip(f))) if f == face
        ));
    }

    #[test]
    fn a_failure_on_an_edge_that_propagation_took_up_names_the_given_edge_of_its_chain() {
        // The rounded block has a chain of eight edges around each rim, and one edge of each is given.
        let mut world = World::new();
        let body = crate::blend_tests::rounded_block_of_mixed_edges(&mut world);
        let at = |z: f64| {
            let [a, b] = [Vec3::new(3.0, 0.0, z), Vec3::new(17.0, 0.0, z)];
            crate::blend_tests::edge_between(&world, body, a, b)
        };
        let (bottom, top) = (at(0.0), at(10.0));
        let specs = [bottom, top].map(|edge| BlendChainSpec {
            edges: vec![edge],
            section: Arc::new(BlendSection::circular(pm_geometry::Law::Constant(1.0))),
            skip_unblendable: false,
            courses: SectionCourses::default(),
        });
        let input = world.clone();
        let mut splits = Vec::new();
        let propagate = (|_: EdgeId| true, NARROW_KINK);
        let mut chains =
            definition::chains_as_told(&mut world, body, &specs, propagate, &mut splits).expect("both rims open");
        assert_eq!(chains.iter().map(|c| c.edges.len()).collect::<Vec<_>>(), [8, 8]);
        let lineage = Lineage::new(&input, &world, &splits);
        let limit = |edge: EdgeId| BlendError::NoSection(edge, SectionStop::limit(0.0));
        for (given, chain) in [bottom, top].into_iter().flat_map(|given| {
            chains
                .iter()
                .filter(move |c| c.edges.contains(&given))
                .map(move |c| (given, c))
        }) {
            for &edge in &chain.edges {
                let expected = (edge != given).then_some(given);
                for error in [
                    limit(edge),
                    BlendError::CannotRunOut(edge, 0.0),
                    BlendError::AngleMisses(edge, 0.0),
                ] {
                    assert_eq!(taken_up_from(&specs, &lineage, &chains, &error), expected, "{error:?}");
                }
                assert_eq!(
                    taken_up_from(&specs, &lineage, &chains, &BlendError::Consumed(edge)),
                    None
                );
            }
        }
        // An edge that a chain was refused to go on along belongs to that chain; one no chain knows to the first given.
        let upright = world
            .body(body)
            .edges()
            .map(|e| e.id())
            .find(|e| chains.iter().all(|c| !c.edges.contains(e)))
            .expect("the block has edges between its rims");
        assert_eq!(taken_up_from(&specs, &lineage, &chains, &limit(upright)), Some(bottom));
        assert_eq!(taken_up_from(&specs, &lineage, &[], &limit(upright)), Some(bottom));
        let around_the_top = chains
            .iter_mut()
            .find(|c| c.edges.contains(&top))
            .expect("one chain per rim");
        around_the_top
            .refused
            .insert((top, true), BlendError::AngleMisses(upright, 0.0));
        assert_eq!(taken_up_from(&specs, &lineage, &chains, &limit(upright)), Some(top));
    }

    #[test]
    fn only_a_sewing_failure_retries_a_transfer_over_a_smooth_rim() {
        let mut world = World::new();
        let body = crate::boolean_tests::cube(&mut world);
        let edge = world.body(body).edges().next().expect("a cube has Edges").id();
        let face = world.body(body).faces().next().expect("a cube has Faces").id();
        let before = world.clone();
        let limit = BlendError::NoSection(edge, SectionStop::limit(world.edge(edge).t0()));
        for (error, closes) in [(limit, false), (BlendError::Unclosed(face, None), true)] {
            let met = Met::default();
            let result = notching_beyond_where_kept_fails(&mut world, BlendOptions::default(), &met, |w, options| {
                assert!(w.same_version(&before));
                if options.notch_beyond {
                    return Ok(());
                }
                met.rolled_beyond.set(true);
                w.edge_mut(edge).set_smooth(true);
                Err(BlendFailure::unexplained(error.clone()))
            });
            assert_eq!(result.is_ok(), closes);
            assert!(world.same_version(&before));
        }
    }

    #[test]
    fn both_attempts_start_from_the_input_and_leave_their_own_rejections() {
        let mut world = World::new();
        let body = crate::boolean_tests::cube(&mut world);
        let edge = world.body(body).edges().next().expect("a cube has Edges").id();
        let before = world.clone();
        let initial = BlendError::NoSection(edge, SectionStop::limit(world.edge(edge).t0()));
        let next = BlendError::Unsupported(BlendUnsupported::Surface(edge));
        for keep in [false, true] {
            let met = Met::default();
            let failure = notching_beyond_where_kept_fails(&mut world, BlendOptions::default(), &met, |w, options| {
                assert!(w.same_version(&before));
                w.edge_mut(edge).set_smooth(true);
                if keep {
                    met.kept_beyond.set(true);
                }
                let error = if options.notch_beyond { &next } else { &initial };
                Err::<(), _>(BlendFailure::unexplained(error.clone()))
            })
            .expect_err("neither attempt closes");
            assert!(world.same_version(&before));
            assert_eq!(failure.before_notch.as_deref(), keep.then_some(&initial));
            assert_eq!(&failure.error, if keep { &next } else { &initial });
        }
    }

    #[test]
    fn a_row_without_a_proof_under_a_face_lets_the_rounds_run_once_more_with_every_row_proven() {
        let mut world = World::new();
        let body = crate::boolean_tests::cube(&mut world);
        let edge = world.body(body).edges().next().expect("a cube has Edges").id();
        let before = world.clone();
        let refusal = BlendError::CannotExtend(ExtendTarget::Edge(edge), DomainLimit::NoSection);
        for (unproven, first_closes, second_closes) in [
            (false, false, true),
            (false, true, false),
            (true, false, true),
            (true, false, false),
            (true, true, false),
        ] {
            let met = Met::default();
            let mut runs = Vec::new();
            let result = proving_every_row_where_one_fails(&mut world, &met, |w, every_row| {
                assert!(w.same_version(&before));
                runs.push(every_row);
                w.edge_mut(edge).set_smooth(true);
                met.unproven_row.set(unproven && !every_row);
                let closes = if every_row { second_closes } else { first_closes };
                if closes { Ok(every_row) } else { Err(refusal.clone()) }
            });
            let counts = if unproven { second_closes } else { first_closes };
            assert_eq!(runs, if unproven { vec![false, true] } else { vec![false] });
            assert_eq!(result, if counts { Ok(unproven) } else { Err(refusal.clone()) });
            assert!(!met.unproven_row.get(), "the note is taken back");
            world = before.clone();
        }
    }

    #[test]
    fn a_face_on_a_row_without_a_proof_is_refused_with_its_edge() {
        // The band of a round that grows along its Edge goes on beyond the Edge up to a wall that leans outwards. With
        // the path of its centre moved on the rows there nothing proves them any more.
        let mut world = World::new();
        let (body, edge) = crate::blend_tests::block_with_a_leaning_end(&mut world);
        let spec = BlendChainSpec {
            edges: vec![edge],
            section: crate::blend_tests::growing_curvature_round(),
            skip_unblendable: false,
            courses: SectionCourses::default(),
        };
        let along_none = (|_| false, Propagation::default().kink());
        let chains = definition::chains_of_whole_edges(&world, body, &[spec], along_none).expect("a blendable Edge");
        for moved in [false, true] {
            let mut world = world.clone();
            let met = Met::default();
            let tracing = phase_b(&world, &chains, &[], &BlendOptions::default(), &met);
            let Ok(Tracing::Traced(mut traced)) = tracing else {
                panic!("the sheet of one round")
            };
            let [piece] = &mut traced.pieces[..] else {
                panic!("one piece along the Edge")
            };
            let (definition, strip, reference) = piece.blended.curvature().expect("a fitted band");
            let end = world.edge(edge).t1();
            assert_eq!(strip.proven.expect("the rows of the Edge").rows.hi(), end);
            let breaks = strip.centres.breaks().to_vec();
            let centres = std::iter::zip(&breaks, strip.centres.coefficients()).map(|(&from, piece)| {
                let mut piece = *piece;
                if moved && from >= end {
                    piece[0] = piece[0] + Vec3::Z * LINEAR_RESOLUTION;
                }
                piece
            });
            let strip = pm_geometry::CurvatureStrip {
                centres: Arc::new(pm_geometry::Pieces::from_power(breaks.clone(), centres.collect())),
                ..strip.clone()
            };
            let band = pm_geometry::Blended::with_curvature(definition.clone(), strip, *reference);
            piece.blended = band.expect("the frame of the band");
            let names = std::iter::zip(1.., &traced.sheet.pieces)
                .map(|(n, _)| Name::numbered(None, pm_naming::Token::Circle, n))
                .collect();
            let sewn = phase_c(&mut world, &chains, &traced, names, &met).map(|sewn| sewn.faces.len());
            let refusal = BlendError::CannotExtend(ExtendTarget::Edge(edge), DomainLimit::NoSection);
            assert_eq!(sewn, if moved { Err(refusal) } else { Ok(1) });
            assert_eq!(met.unproven_row.get(), moved);
        }
    }

    #[test]
    fn a_blend_is_closed_at_its_tangent_ends_only_where_it_fails_as_its_faces_tell() {
        use TangentEnds::{Closed, Told};
        let mut input = World::new();
        let body = crate::boolean_tests::cube(&mut input);
        let edge = input.body(body).edges().next().expect("a cube has Edges").id();
        let face = input.body(body).faces().next().expect("a cube has Faces").id();
        let run_out = BlendError::Unsupported(BlendUnsupported::RunOut(edge));
        let (open, loose) = (
            BlendError::Unclosed(face, None),
            BlendError::ToleranceExceeded(Vec3::ZERO, 0.0),
        );
        // Runs the ways the options leave with the answers of both, a failure with whether it met an untold end: the
        // ways run and the answer.
        let ways = |given: Option<TangentEnds>, told: Option<(&BlendError, bool)>, closed: Option<&BlendError>| {
            let options = BlendOptions {
                tangent_ends: given,
                ..BlendOptions::default()
            };
            let (mut world, mut run) = (input.clone(), Vec::new());
            let answer = options.closing_where_told_fails(&mut world, |world, options| {
                assert!(world.same_version(&input), "each way starts from the input");
                world.edge_mut(edge).set_smooth(true);
                let way = options.tangent_ends.expect("each run has one way");
                run.push(way);
                let error = match way {
                    Told => told,
                    Closed => closed.map(|error| (error, false)),
                };
                error.map_or(Ok(way), |(error, met_untold_end)| {
                    Err(BlendFailure {
                        met_untold_end,
                        ..BlendFailure::unexplained(error.clone())
                    })
                })
            });
            (run, answer.map_err(|failure| failure.error))
        };
        // What the faces tell stands, and a failure without such an end is told as it is.
        assert_eq!(ways(None, None, None), (vec![Told], Ok(Told)));
        assert_eq!(ways(None, Some((&open, false)), None), (vec![Told], Err(open.clone())));
        // After a failure that met one the blend is closed there.
        assert_eq!(ways(None, Some((&open, true)), None), (vec![Told, Closed], Ok(Closed)));
        // Where both ways fail the first says why, unless it is such an end itself.
        assert_eq!(
            ways(None, Some((&open, true)), Some(&loose)),
            (vec![Told, Closed], Err(open.clone()))
        );
        assert_eq!(
            ways(None, Some((&run_out, true)), Some(&loose)),
            (vec![Told, Closed], Err(loose.clone()))
        );
        // Options that name a way have no other.
        assert_eq!(
            ways(Some(Told), Some((&run_out, true)), None),
            (vec![Told], Err(run_out.clone()))
        );
        assert_eq!(ways(Some(Closed), None, None), (vec![Closed], Ok(Closed)));
    }

    #[test]
    fn a_blend_made_again_closes_where_its_call_closed_it_and_otherwise_as_a_new_one() {
        for (given, recorded, again) in [
            (None, TangentEnds::Told, None),
            (Some(TangentEnds::Told), TangentEnds::Told, None),
            (
                Some(TangentEnds::Closed),
                TangentEnds::Closed,
                Some(TangentEnds::Closed),
            ),
        ] {
            let options = BlendOptions {
                tangent_ends: given,
                ..BlendOptions::default()
            };
            let call = options.recorded();
            assert_eq!(call.tangent_ends, recorded);
            assert_eq!(BlendOptions::again(call).tangent_ends, again);
        }
    }

    #[test]
    fn the_sewing_failures_are_the_ones_another_arrangement_may_resolve() {
        assert!(BlendError::NotManifold(Vec::new()).is_unsewn());
        assert!(!BlendError::ToleranceExceeded(Vec3::ZERO, 0.0).is_unsewn());
    }

    /// The chains of phase A for `edges` of `body`, each with radius `r`, going on along every tangential edge as the
    /// default of the options reads them.
    fn chains_of(world: &World, body: BodyId, edges: &[EdgeId], r: f64) -> Vec<Chain> {
        let specs: Vec<BlendChainSpec> = edges
            .iter()
            .map(|&e| BlendChainSpec {
                edges: vec![e],
                section: Arc::new(BlendSection::circular(pm_geometry::Law::Constant(r))),
                skip_unblendable: false,
                courses: SectionCourses::default(),
            })
            .collect();
        let along_all = (|_| true, Propagation::default().kink());
        definition::chains_of_whole_edges(world, body, &specs, along_all).expect("blendable edges")
    }

    #[test]
    fn the_rounds_to_rebuild_are_the_older_rounds_in_the_way_where_the_error_may_come_from_them() {
        let mut world = World::new();
        let (body, ends) = crate::blend_tests::rimmed_plate(&mut world);
        let chains = chains_of(&world, body, &ends, 5.0);
        let face = world.edge(ends[0]).faces().next().expect("an edge of a face").id();
        let older = reblend::older_rounds(&world, &chains);
        assert!(!older.is_empty(), "the rim is in the way");
        assert_eq!(
            rounds_to_rebuild(&world, &chains, &BlendError::Unclosed(face, None)),
            older
        );
        // An error that says nothing about the shape rebuilds nothing, older rounds or not.
        let error = BlendError::ToleranceExceeded(Vec3::ZERO, 0.0);
        assert!(!error.may_reach_an_older_round());
        assert!(rounds_to_rebuild(&world, &chains, &error).is_empty());
        // No older round: nothing to rebuild for any error.
        let mut plain = World::new();
        let body = crate::blend_tests::re_blend_plate(&mut plain);
        let edge = plain
            .body(body)
            .edges()
            .find(|e| e.vertices().all(|v| v.point().y == 0.0 && v.point().x == 0.0))
            .expect("the vertical edge at the origin")
            .id();
        let chains = chains_of(&plain, body, &[edge], 5.0);
        let face = plain.edge(edge).faces().next().expect("an edge of a face").id();
        assert!(rounds_to_rebuild(&plain, &chains, &BlendError::Unclosed(face, None)).is_empty());
    }

    #[test]
    fn phase_b_notes_an_older_round_of_the_opposite_convexity_it_meets() {
        // The concave round beside a narrow flat rolls on onto the convex round beyond it: met, with the rim of that
        // round kept or not.
        let mut world = World::new();
        let (body, foot) = crate::blend_tests::narrow_flange(&mut world);
        let chains = chains_of(&world, body, &[foot], 9.0);
        for keep_before_rounds in [false, true] {
            let met = Met::default();
            let options = crate::blend_tests::keeping(keep_before_rounds);
            assert!(matches!(
                phase_b(&world, &chains, &[], &options, &met),
                Ok(Tracing::Traced(_))
            ));
            assert!(met.opposite_round.get(), "keep_before_rounds = {keep_before_rounds}");
        }
        // Without keeping the edges the question is not asked.
        let met = Met::default();
        assert!(phase_b(&world, &chains, &[], &BlendOptions::default(), &met).is_ok());
        assert!(!met.opposite_round.get());
        // A round of a block meets no older round, and what an earlier pass met stays noted.
        let mut block = World::new();
        let body = crate::boolean_tests::block(&mut block, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        let edge = block.body(body).edges().next().expect("a block has edges").id();
        let chains = chains_of(&block, body, &[edge], 2.0);
        let options = crate::blend_tests::keeping(false);
        let met = Met::default();
        assert!(phase_b(&block, &chains, &[], &options, &met).is_ok());
        assert!(!met.opposite_round.get());
        met.opposite_round.set(true);
        assert!(phase_b(&block, &chains, &[], &options, &met).is_ok());
        assert!(met.opposite_round.get());
    }
}
