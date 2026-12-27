//! The objects of the topology and their enums. Attributes are read everywhere through getters and written only
//! inside this crate, by the methods of the world that keep both directions of every relation.

use std::sync::Arc;

use pm_geometry::{BlendSection, Curve, PCurve, Surface};
use pm_naming::Name;
use pm_numerics::Vec3;

use crate::ids::{BodyId, EdgeId, FaceId, LaneId, LoopId, ShellId, VertexId};
use crate::{BODY_SHELLS_INLINE, FACE_LOOPS_INLINE, LOOP_LANES_INLINE, VERTEX_EDGES_INLINE};
use pm_arena::SmallList;

/// Whether a body bounds material.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum BodyKind {
    /// The shells bound material; all are closed, every edge has exactly two lanes.
    Solid,
    /// No material; the one shell is open or closed (e.g. the sheet of a sphere that thickening turns into a hollow
    /// sphere).
    Sheet,
}

/// Whether every edge of a shell has two lanes. Computed on demand, never stored, so that no change of the topology
/// has to maintain it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Closedness {
    /// Every edge of the shell has exactly two lanes.
    Closed,
    /// At least one edge has only one lane (the boundary of a sheet).
    Open,
}

/// In which direction the normal of the surface points relative to the material. The normal of a face always points
/// out of the material (on a sheet: to its front side); `facing` connects it to the normal of the surface.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Facing {
    /// The normal of the surface points out of the material.
    Outward,
    /// The normal of the surface points into the material.
    Inward,
}

impl Facing {
    /// The other facing.
    pub fn reversed(self) -> Facing {
        match self {
            Facing::Outward => Facing::Inward,
            Facing::Inward => Facing::Outward,
        }
    }
}

/// Whether a lane runs along its edge (rising parameter of the curve) or against it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Direction {
    /// The lane runs in the direction of the edge.
    Along,
    /// The lane runs against the direction of the edge.
    Against,
}

impl Direction {
    /// The other direction.
    pub fn reversed(self) -> Direction {
        match self {
            Direction::Along => Direction::Against,
            Direction::Against => Direction::Along,
        }
    }

    /// The pair (`start`, `end`) of an edge in the direction of travel: unchanged `Along`, swapped `Against`, e.g. the
    /// vertices or the parameters of an edge in the order a lane runs over them.
    pub fn ordered<T>(self, start: T, end: T) -> (T, T) {
        match self {
            Direction::Along => (start, end),
            Direction::Against => (end, start),
        }
    }
}

/// That a face is a blend, set by the operation that builds it, so that direct editing can remove and rebuild blends
/// without recognizing them geometrically.
#[derive(Clone, Debug, PartialEq)]
pub enum BlendKind {
    /// A round or chamfer along an edge, with its cross section and its courses, shared, and the edge it was built for
    /// with the call that built it ([`BlendEdge`]) where the operation that built it recorded them: none on a face
    /// built without them, whose supports are read from its lanes alone.
    Section(Arc<BlendSection>, Option<Arc<BlendEdge>>),
    /// A corner face where three or more blends meet.
    Corner,
    /// A planar face that closes a blend across its cross section at the end of its chain, where no face of the body
    /// caps it.
    End,
}

impl BlendKind {
    /// The call that built the blend, [`BlendCall::UNKNOWN`] where a section records none; none for a corner face and
    /// an end face, which go with the blends they join.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{BlendSection, Law};
    /// use pm_topology::{BlendCall, BlendKind};
    ///
    /// let round = Arc::new(BlendSection::circular(Law::Constant(1.0)));
    /// assert_eq!(BlendKind::Section(round, None).call(), Some(BlendCall::UNKNOWN));
    /// assert_eq!(BlendKind::Corner.call(), None);
    /// ```
    pub fn call(&self) -> Option<BlendCall> {
        match self {
            BlendKind::Section(_, edge) => Some(edge.as_ref().map_or(BlendCall::UNKNOWN, |edge| edge.call())),
            BlendKind::Corner | BlendKind::End => None,
        }
    }

    /// The same blend read the other way along its edge: what a reversal of the orientation of its face makes of it.
    /// A section exchanges its sides ([`BlendSection::swapped`]) and so does the record of the faces of its edge
    /// ([`BlendEdge::swapped`]); a corner and an end have no sides and stay.
    ///
    /// # Cost
    /// O(control places of the courses of the section).
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{BlendSection, Law};
    /// use pm_naming::{Name, Token};
    /// use pm_topology::{BlendCall, BlendEdge, BlendKind, BlendSide};
    ///
    /// let named = |n| Name::numbered(None, Token::Side, n);
    /// let chamfer = Arc::new(BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(2.0)));
    /// let edge = BlendEdge::new(named(1), named(2), BlendCall::UNKNOWN);
    /// let blend = BlendKind::Section(chamfer, Some(Arc::new(edge)));
    /// let Some(BlendKind::Section(section, Some(edge))) = Some(blend.swapped()) else { panic!("a section") };
    /// assert_eq!(section.constant_offsets(), Some([2.0, 1.0]));
    /// assert_eq!(edge.face(BlendSide::Left), &named(2));
    /// assert_eq!(blend.swapped().swapped(), blend);
    /// assert_eq!(BlendKind::Corner.swapped(), BlendKind::Corner);
    /// ```
    pub fn swapped(&self) -> BlendKind {
        match self {
            BlendKind::Section(section, edge) => BlendKind::Section(
                BlendSection::swapped(section),
                edge.as_ref().map(|e| Arc::new(e.swapped())),
            ),
            BlendKind::Corner => BlendKind::Corner,
            BlendKind::End => BlendKind::End,
        }
    }
}

/// The treatment of a corner at which all edges are blended.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum CornerStyle {
    /// A corner face, G1 to all neighbours: a sphere where one fits.
    Smooth,
    /// The blends cut each other pairwise, the corner stays sharp.
    Mitre,
}

/// The order of the two rounds where chains of different convexity meet at a vertex or their strips overlap: a corner
/// of mixed convexity has no unique result, and the order decides it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub enum MixedOrder {
    /// At a vertex with three blended edges first the one of the deviating convexity (the single concave edge at the
    /// corner of a box, the single convex edge at the foot of a web); where vertices disagree or none has a
    /// minority, as [`MixedOrder::ConvexFirst`]. A missing closure or an unresolved section at a
    /// mixed corner allows the other order on the same sharp Edges. A proven size limit stands.
    #[default]
    MinorityFirst,
    /// The convex chains first.
    ConvexFirst,
    /// The concave chains first.
    ConcaveFirst,
}

impl MixedOrder {
    /// Whether the convex chains go first where no vertex has a minority: for every order but
    /// [`MixedOrder::ConcaveFirst`].
    pub fn convex_first(self) -> bool {
        self != MixedOrder::ConcaveFirst
    }
}

/// The allowed resolutions of an overflow of a contact curve over an edge of its support.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct OverflowPolicy {
    /// Cliff edge allowed: the ball rolls along the overflowed edge, which stays.
    pub cliff: bool,
    /// Notch allowed: the blend runs on along the continuation of its support, and the face behind the edge grows or
    /// shrinks up to it.
    pub notch: bool,
    /// Every overflowed edge stays, whatever its convexity: the cliff edge comes before the notch. Where none can be
    /// built the blend notches if `notch` allows it, and fails otherwise. The end of a
    /// chain is no overflowed edge: the faces there end the blend, as without this option.
    pub keep: bool,
    /// Also a smooth edge to an older round of the opposite convexity stays, onto which the ball could roll on. For the
    /// caller whose blend does not close with the ball on that round.
    pub keep_before_rounds: bool,
}

impl OverflowPolicy {
    /// Cliff edges and notches allowed, no edge kept.
    pub const BOTH: OverflowPolicy = OverflowPolicy {
        cliff: true,
        notch: true,
        keep: false,
        keep_before_rounds: false,
    };
}

impl Default for OverflowPolicy {
    /// [`OverflowPolicy::BOTH`].
    fn default() -> OverflowPolicy {
        OverflowPolicy::BOTH
    }
}

/// How a blend closes at an end of its edge where its two faces become tangent. They do so within a tolerance: they may
/// lack an angle there that the tolerance of the edge holds, or lie a little beside each other. Tangent faces part so
/// slowly that either moves the place where the ball leaves its band, and the cross sections beside the end, by far
/// more than that tolerance.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub enum TangentEnds {
    /// As the faces tell: where a contact curve of the ball meets the edge, as near to its end as the ball between them
    /// can be told, and every cross section up to there is one between both. Where they do not tell as much, the blend
    /// has no end there.
    #[default]
    Told,
    /// At the end itself, in a point, as between faces that are tangent there: the cross sections run into it from the
    /// last place at which the faces tell them.
    Closed,
}

/// The call of the blend that built a blend face: which blends were built together, when, and how they were to end
/// where they meet each other and the edges of their supports. With the cross section and the edge it is what the blend
/// was asked for, so that blends taken out of a body are built again as they were: the blends of one call together, the
/// calls in their order.
///
/// Invariant: a blend that stands on another blend has a number at least as high as that one; equal numbers there are
/// two rounds of one call. The blend gives a call the number after the highest in its body. Bodies united later may
/// hold different calls of one number, which their other fields tell apart where they differ.
///
/// # Cost
/// 12 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct BlendCall {
    /// The place of the call among the calls that built the blends of its body, in the order they built them, from 1;
    /// 0 for a blend whose call is not known ([`BlendCall::UNKNOWN`]).
    pub number: u32,
    /// The treatment of a corner where all edges are blended, as given; empty for the default of the cross section.
    pub corner: Option<CornerStyle>,
    /// The allowed resolutions of an overflow over a sharp edge, as given.
    pub overflow: OverflowPolicy,
    /// The order of the chains of different convexity: the one in which the call built them in two rounds, as given
    /// where one round built them all.
    pub order: MixedOrder,
    /// How its blends close where their faces become tangent: the way in which the call built them.
    pub tangent_ends: TangentEnds,
}

impl BlendCall {
    /// The call of a blend that records none: a reading of a face, or a record a renaming dropped. Blends of it are
    /// not known to be of one call.
    pub const UNKNOWN: BlendCall = BlendCall {
        number: 0,
        corner: None,
        overflow: OverflowPolicy::BOTH,
        order: MixedOrder::MinorityFirst,
        tangent_ends: TangentEnds::Told,
    };
}

/// The edge a blend was built for and the call that built it. The edge by the names of its two faces, on the sides of
/// the blend on which they lie ([`BlendSide`]): what a band is the blend of, whatever faces its ball touched on the way
/// (it may run over a smooth edge onto a face its edge never reaches, roll along a cliff edge, or be cut along its
/// length by a third face). Set by the operation that builds the blend; a renaming of the faces of a body renames the
/// record with them ([`BlendEdge::renamed`]).
///
/// Invariant: two names, one per side. Established by [`BlendEdge::new`].
///
/// # Cost
/// Two names, shared by the faces of one record, and a [`BlendCall`].
#[derive(Clone, Debug, PartialEq)]
pub struct BlendEdge {
    /// The face on the left and the one on the right of the direction in which the section of the blend reads.
    faces: [Name; 2],
    /// The call that built the blend.
    call: BlendCall,
}

impl BlendEdge {
    /// The record of the faces `left` and `right` of the edge of a blend, on its left and its right side, built by
    /// `call`.
    ///
    /// # Examples
    /// ```
    /// use pm_naming::{Name, Token};
    /// use pm_topology::{BlendCall, BlendEdge, BlendSide, CornerStyle, MixedOrder, OverflowPolicy, TangentEnds};
    ///
    /// let (top, side) = (Name::numbered(None, Token::Side, 1), Name::numbered(None, Token::Side, 2));
    /// let call = BlendCall {
    ///     number: 1,
    ///     corner: Some(CornerStyle::Mitre),
    ///     overflow: OverflowPolicy::default(),
    ///     order: MixedOrder::MinorityFirst,
    ///     tangent_ends: TangentEnds::Told,
    /// };
    /// let edge = BlendEdge::new(top.clone(), side.clone(), call);
    /// assert_eq!((edge.face(BlendSide::Left), edge.face(BlendSide::Right)), (&top, &side));
    /// assert_eq!(edge.call(), call);
    /// ```
    pub fn new(left: Name, right: Name, call: BlendCall) -> BlendEdge {
        BlendEdge {
            faces: [left, right],
            call,
        }
    }

    /// The call that built the blend.
    pub fn call(&self) -> BlendCall {
        self.call
    }

    /// The name of the face of the edge on `side`.
    ///
    /// # Cost
    /// O(1).
    pub fn face(&self, side: BlendSide) -> &Name {
        match side {
            BlendSide::Left => &self.faces[0],
            BlendSide::Right => &self.faces[1],
        }
    }

    /// Whether the edge of the record lies between two faces of the names `faces`, on whichever sides.
    ///
    /// # Cost
    /// Up to four comparisons of names.
    ///
    /// # Examples
    /// ```
    /// use pm_naming::{Name, Token};
    /// use pm_topology::{BlendCall, BlendEdge};
    ///
    /// let [top, side, bottom] = [1, 2, 3].map(|n| Name::numbered(None, Token::Side, n));
    /// let edge = BlendEdge::new(top.clone(), side.clone(), BlendCall::UNKNOWN);
    /// assert!(edge.is_between([&top, &side]) && edge.is_between([&side, &top]));
    /// assert!(!edge.is_between([&top, &bottom]) && !edge.is_between([&top, &top]));
    /// ```
    pub fn is_between(&self, [a, b]: [&Name; 2]) -> bool {
        let [left, right] = &self.faces;
        (left == a && right == b) || (left == b && right == a)
    }

    /// The same record with its sides exchanged: what a reversal of the orientation of the blend face makes of it, as
    /// it exchanges left and right ([`BlendSide::other`]).
    ///
    /// # Cost
    /// O(1), two names shared.
    pub fn swapped(&self) -> BlendEdge {
        let [left, right] = self.faces.clone();
        BlendEdge::new(right, left, self.call)
    }

    /// The record with each face renamed by `rename`, the new name of the face of each name; empty where `rename` has
    /// no one new name for a face of the record (a name that became two, or a face that has none): the record cannot
    /// follow, and the band is read from its lanes alone.
    ///
    /// # Cost
    /// Two calls of `rename`.
    pub fn renamed(&self, rename: impl Fn(&Name) -> Option<Name>) -> Option<BlendEdge> {
        Some(BlendEdge::new(
            rename(&self.faces[0])?,
            rename(&self.faces[1])?,
            self.call,
        ))
    }

    /// The renaming that `renamed` gives per face, (old name, new name), as a function of the old name: the new name
    /// of every face of that name where they all have one, none where faces of one name got different names or no
    /// face of it was renamed. For an operation that names each face of its result on its own
    /// ([`BlendEdge::renamed`]).
    ///
    /// # Cost
    /// O(`renamed`) per call.
    ///
    /// # Examples
    /// ```
    /// use pm_naming::{Name, Token};
    /// use pm_topology::BlendEdge;
    ///
    /// let named = |n| Name::numbered(None, Token::Side, n);
    /// let pairs = [(named(1), named(11)), (named(2), named(12)), (named(2), named(13))];
    /// let rename = BlendEdge::renaming(&pairs);
    /// assert_eq!(rename(&named(1)), Some(named(11)));
    /// // Two pieces of one name got two names; a name no face had has none.
    /// assert_eq!((rename(&named(2)), rename(&named(3))), (None, None));
    /// ```
    pub fn renaming(renamed: &[(Name, Name)]) -> impl Fn(&Name) -> Option<Name> + '_ {
        move |old: &Name| {
            let mut new = renamed.iter().filter(|(o, _)| o == old).map(|(_, n)| n);
            let first = new.next()?;
            new.all(|n| n == first).then(|| first.clone())
        }
    }
}

/// The side of a blend on which the support across one of its contact curves lies, as the lane of the blend face
/// ([`BlendKind::Section`]) along that curve records it ([`Lane::blend_side`]): so that the supports of a blend, its
/// contact edges and its ends are read from the body, not recognized from its geometry.
///
/// The side is that of the direction in which the cross section of the blend reads, seen from outside the material:
/// the direction of its chain for the offsets of a chamfer (whose `left` is the distance from the support on the left),
/// that of the blended edge for a course (which runs over the fraction of the length of the edge from its start). A
/// section never needs both: a chamfer has no course, and a circle and a conic are the same on both sides. The lane of
/// the blend face along a contact curve on its left runs against that direction, the one on its right along it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum BlendSide {
    /// The support on the left of the direction in which the section reads.
    Left,
    /// The support on the right.
    Right,
}

impl BlendSide {
    /// The other side: what a reversal of the orientation makes of a side, as it exchanges left and right.
    pub fn other(self) -> BlendSide {
        match self {
            BlendSide::Left => BlendSide::Right,
            BlendSide::Right => BlendSide::Left,
        }
    }
}

/// The object a user works with: one connected piece, solid or sheet.
///
/// Invariants: `shells` holds the outer shell first and the cavities after it; a sheet has exactly one shell; every
/// shell in `shells` has `body` = this body. Established by `World::add_body`, `add_shell`, `move_shell` and
/// `set_outer_shell`.
///
/// # Cost
/// About 48 bytes: kind, name, two shells inline.
#[derive(Clone, Debug, PartialEq)]
pub struct Body {
    pub(crate) kind: BodyKind,
    pub(crate) name: Name,
    pub(crate) shells: SmallList<ShellId, BODY_SHELLS_INLINE>,
}

impl Body {
    /// Solid or sheet.
    pub fn kind(&self) -> BodyKind {
        self.kind
    }

    /// The name of the body.
    pub fn name(&self) -> &Name {
        &self.name
    }

    /// The shells, the outer first.
    pub fn shells(&self) -> &[ShellId] {
        self.shells.as_slice()
    }
}

/// A connected set of faces. It stores no list of its faces: membership stands at each face (`Face::shell`), and
/// the faces of a shell are a query over all faces. That is the one relation stored in one direction only, because
/// it would be the only list that grows with the body (20,000 entries at 20,000 faces, copied by the first change in
/// every version).
///
/// Invariant: `body` lists this shell in its shells. Established by `World::add_shell` and `move_shell`.
///
/// # Cost
/// 4 bytes.
#[derive(Clone, Debug, PartialEq)]
pub struct Shell {
    pub(crate) body: BodyId,
}

impl Shell {
    /// The body the shell belongs to.
    pub fn body(&self) -> BodyId {
        self.body
    }
}

/// A bounded piece of a surface: the part left of every loop, seen from the side the normal of the face points to.
///
/// Invariants: every loop in `loops` has `face` = this face; `shell` is alive. `loops` has no order: periodic
/// surfaces have no outer loop (the mantle of a cylinder has two equal loops, a sphere none). Established by
/// `World::add_face` and kept by every method.
///
/// # Cost
/// About 192 bytes: the surface 128, the name 8, two loops inline 24, shell, facing and the blend, which carries the
/// shared cross section of a blend along an edge and the shared record of the faces of its edge.
#[derive(Clone, Debug, PartialEq)]
pub struct Face {
    pub(crate) shell: ShellId,
    pub(crate) loops: SmallList<LoopId, FACE_LOOPS_INLINE>,
    pub(crate) surface: Surface,
    pub(crate) facing: Facing,
    pub(crate) name: Name,
    pub(crate) blend: Option<BlendKind>,
}

impl Face {
    /// The shell of the face.
    pub fn shell(&self) -> ShellId {
        self.shell
    }

    /// The loops, without order.
    pub fn loops(&self) -> &[LoopId] {
        self.loops.as_slice()
    }

    /// The surface the face bounds.
    pub fn surface(&self) -> &Surface {
        &self.surface
    }

    /// Whether the normal of the surface points out of the material.
    pub fn facing(&self) -> Facing {
        self.facing
    }

    /// The name of the face.
    pub fn name(&self) -> &Name {
        &self.name
    }

    /// The kind of blend, empty if the face is no blend.
    pub fn blend(&self) -> Option<&BlendKind> {
        self.blend.as_ref()
    }
}

/// A closed boundary of a face, a sequence of lanes in the direction of travel: the face lies left of every lane,
/// seen from the side of the normal of the face.
///
/// Invariants: at least one lane; every lane has `loop` = this loop; each lane ends at the vertex at which the next
/// begins, the last at the start of the first; a loop of one lane has a ring edge or a closed edge. Established by
/// `World::add_face` and kept by every method.
///
/// # Cost
/// About 48 bytes: the face and eight lanes inline.
#[derive(Clone, Debug, PartialEq)]
pub struct Loop {
    pub(crate) face: FaceId,
    pub(crate) lanes: SmallList<LaneId, LOOP_LANES_INLINE>,
}

impl Loop {
    /// The face of the loop.
    pub fn face(&self) -> FaceId {
        self.face
    }

    /// The lanes in the direction of travel; the last connects to the first.
    pub fn lanes(&self) -> &[LaneId] {
        self.lanes.as_slice()
    }
}

/// An edge as one loop runs through it, with direction, and the edge in the parameter plane of the surface of the
/// face. Named after the two lanes of a road: the face lies left of the lane, as with driving on the left.
///
/// Invariants: `loop` lists the lane, `edge` lists the lane. Established by `World::add_face`. `blend_side` is set only
/// on a lane of a blend face along one of its contact curves with the support across it, by the blend that sews the
/// face; the lane carries it where its edge is split or its body copied, a reversal of the orientation exchanges it,
/// and it goes where the face across the lane goes or changes (the face removed, the lane across rerouted, the edge
/// merged with another one or the lane detached).
///
/// # Cost
/// About 88 bytes: the curve in the parameter plane 72, loop, edge, direction and `blend_side`.
#[derive(Clone, Debug, PartialEq)]
pub struct Lane {
    pub(crate) r#loop: LoopId,
    pub(crate) edge: EdgeId,
    pub(crate) direction: Direction,
    pub(crate) pcurve: PCurve,
    pub(crate) blend_side: Option<BlendSide>,
}

impl Lane {
    /// The loop of the lane.
    pub fn r#loop(&self) -> LoopId {
        self.r#loop
    }

    /// The edge the lane runs through.
    pub fn edge(&self) -> EdgeId {
        self.edge
    }

    /// Whether the lane runs along its edge or against it.
    pub fn direction(&self) -> Direction {
        self.direction
    }

    /// The edge in the parameter plane of the surface of the face, in the direction of the edge and with the
    /// parameter of its curve.
    pub fn pcurve(&self) -> &PCurve {
        &self.pcurve
    }

    /// Where the lane is one of a blend face along a contact curve: the side of the blend on which the support across
    /// it lies ([`BlendSide`]); empty for every other lane.
    pub fn blend_side(&self) -> Option<BlendSide> {
        self.blend_side
    }
}

/// An edge: a piece of a curve used by one lane (the boundary of a sheet) or two.
///
/// Invariants: at most two lanes, the first slot filled before the second; `start` and `end` both set or both empty
/// (a ring edge); every vertex lists the edge; t0 < t1; `tol` is empty or above the linear resolution and at most
/// the bound of its world (`World::tolerance_bound`). Established by `World::add_edge` and kept by every method.
///
/// # Cost
/// About 192 bytes: the curve 128, two lanes 8, two vertices 8, t0 and t1 16, the tolerance 16, the name 8 and
/// `smooth` in the padding (the compiler orders the fields).
#[derive(Clone, Debug, PartialEq)]
pub struct Edge {
    pub(crate) lanes: [Option<LaneId>; 2],
    pub(crate) start: Option<VertexId>,
    pub(crate) end: Option<VertexId>,
    pub(crate) curve: Curve,
    pub(crate) t0: f64,
    pub(crate) t1: f64,
    pub(crate) tol: Option<f64>,
    pub(crate) smooth: bool,
    pub(crate) name: Option<Name>,
}

impl Edge {
    /// The lanes of the edge, zero to two.
    pub fn lanes(&self) -> impl Iterator<Item = LaneId> + '_ {
        self.lanes.iter().flatten().copied()
    }

    /// The number of lanes.
    pub fn lane_count(&self) -> usize {
        self.lanes.iter().flatten().count()
    }

    /// The vertex at t0, empty for a ring edge.
    pub fn start(&self) -> Option<VertexId> {
        self.start
    }

    /// The vertex at t1, empty for a ring edge.
    pub fn end(&self) -> Option<VertexId> {
        self.end
    }

    /// The vertices at the start and the end, the same vertex twice for a closed curve between them, none for a ring.
    /// The iterator holds copies of the IDs, not a borrow of the edge, so the world may change while it runs.
    pub fn vertices(&self) -> impl Iterator<Item = VertexId> + use<> {
        [self.start, self.end].into_iter().flatten()
    }

    /// The start and the end vertex in the direction of travel of a lane (see [`Direction::ordered`]).
    pub fn vertices_along(&self, direction: Direction) -> (Option<VertexId>, Option<VertexId>) {
        direction.ordered(self.start, self.end)
    }

    /// True for an edge without vertices: a closed curve, e.g. the circle of a cylinder.
    pub fn is_ring(&self) -> bool {
        self.start.is_none()
    }

    /// The curve of the edge.
    pub fn curve(&self) -> &Curve {
        &self.curve
    }

    /// The parameter of the curve at the start.
    pub fn t0(&self) -> f64 {
        self.t0
    }

    /// The parameter of the curve at the end.
    pub fn t1(&self) -> f64 {
        self.t1
    }

    /// The local tolerance; empty means the linear resolution.
    pub fn tol(&self) -> Option<f64> {
        self.tol
    }

    /// True if the two faces join tangentially along the whole edge, set by the operation that built the join.
    pub fn is_smooth(&self) -> bool {
        self.smooth
    }

    /// The name; empty only inside the feature that creates the edge.
    pub fn name(&self) -> Option<&Name> {
        self.name.as_ref()
    }
}

/// An end point of edges.
///
/// Invariants: every edge in `edges` begins or ends here, each listed once (a closed edge, beginning and ending
/// here, too); `tol` as at the edge. Established by `World::add_vertex` and `add_edge`.
///
/// # Cost
/// About 72 bytes: the point 24, four edges inline 24, the tolerance 16, the name 8.
#[derive(Clone, Debug, PartialEq)]
pub struct Vertex {
    pub(crate) edges: SmallList<EdgeId, VERTEX_EDGES_INLINE>,
    pub(crate) point: Vec3,
    pub(crate) tol: Option<f64>,
    pub(crate) name: Option<Name>,
}

impl Vertex {
    /// The edges that begin or end here, without order.
    pub fn edges(&self) -> &[EdgeId] {
        self.edges.as_slice()
    }

    /// The point.
    pub fn point(&self) -> Vec3 {
        self.point
    }

    /// The local tolerance; empty means the linear resolution.
    pub fn tol(&self) -> Option<f64> {
        self.tol
    }

    /// The name; empty only inside the feature that creates the vertex.
    pub fn name(&self) -> Option<&Name> {
        self.name.as_ref()
    }
}
