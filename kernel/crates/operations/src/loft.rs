//! The loft through sections: a solid from a stack of planar sheets, one per section, with two caps and one side face
//! per matched piece through all sections ([`crate::OperationsWorld::loft`]), or the side faces alone as sheets through
//! sheets and profiles of curves, closed or open ([`crate::OperationsWorld::loft_surface`]). This module holds the
//! matching
//! of the sections, steps 1 to 7 below: which piece of each section runs into which piece of the next, and where a
//! section is split so that every section has as many pieces as the richest one. The surfaces, their checks and the
//! cells of the result, steps 8 to 10, are built from it in [`build`].
//!
//! 1. **Profiles:** per sheet its profile ([`face_profile`]), the centroid of the area of every loop and of the face.
//! 2. **Course:** per section the direction of the loft there, from the centroid of the section before to that of the
//!    section after it (at the ends to the only neighbour). A section whose plane contains it fails; a section whose
//!    normal points against it is read backwards, so that all loops run the same way about the loft. A section that
//!    does not lie surely beyond the minimum size from the plane of the section before fails.
//! 3. **Loops:** outer to outer, a hole to the hole of the section before with the nearest centroid across the
//!    course, relative to the centroids of the sections.
//! 4. **Reference:** the section of the start vertex, or the first section with vertices from the start of its loop;
//!    without vertices section 0 from the start of its curve. From there section by section to both sides. With
//!    connections or guides, the outer loops are cut at their points instead and matched between them (step 6); a
//!    guide meets the outer loop of every section once ([`guide_runs`]) and counts as a connection through those
//!    points.
//! 5. **Equal counts:** in order, with the shift of the least sum of distances relative to the centroids of the loops
//!    across the course.
//! 6. **Split points:** with radial alignment a circle against the corners of a second section by their directions
//!    about its centroid, in the plane of the circle ([`radial_arcs`]). Otherwise a ring against points in as many arcs of equal parameter length, from the point of the ring
//!    nearest to the start of its neighbour, which is matched to the point of the neighbour nearest to it; a ring
//!    against a ring from its point nearest to the start of the ring before; a poorer loop against a richer one by the
//!    fractions of the arc length from the pair of starts, in the order of the loops with the least sum of differences,
//!    every piece of the poorer one split into equal parameter parts. Through connections: every outer loop cut at
//!    the points of the connections, and the arcs between two connections matched from section 0 on as open chains,
//!    in order or by the fractions of their arc length, as a poorer loop against a richer one. Each piece remembers the
//!    connection it begins at, so that the side face of a piece beside a guide follows it ([`build`]).
//! 7. **Splitting:** the sheets split at the split points ([`OperationsWorld::split_edges`]).
//!
//! **Points at the ends** ([`LoftEnds`]): the first or the last section may be a point, a section whose curve has
//! shrunk to one point. It takes part in the course (step 2: the direction at the sheet beside it runs to or from the
//! point, and the point must lie surely beyond the minimum size from the plane of that sheet) and in the nodes of the
//! surfaces, as the centroid of a section does; it has one loop without area, so the sheets beside it have no holes,
//! and every piece runs into it: nothing of it is matched or split (steps 3 to 7 act on the sheets alone).
//!
//! **The plane of a section:** every section is read over a plane: a sheet over the plane of its face, a profile of
//! curves over the plane given with it (of its sketch) or, for curves of bodies ([`ProfilePlane::OfCurves`]), over the
//! plane they lie in or fit best ([`Scatter`] of their points by length). Everything the matching takes of a section
//! that needs a plane it takes over that plane: the normal (step 2), the distance from the section before, the area and
//! the centroid of a closed contour (of its projection where it lies in no plane). The side faces run through the
//! curves themselves. The plane of a closed contour faces so that the contour runs counterclockwise about it, as the
//! outer loop of a sheet; a fitted plane of an open contour faces along the course; straight curves span no plane, and theirs
//! is the plane through their line whose normal is the course without its part along the line (step 2).
//!
//! **Open contours** ([`LoftProfile::Curves`]): a section of curves is one open chain, an arc between two connections it
//! has of its own, its ends. Its centroid is that of its curves by their length (step 1); its course is found as for
//! a sheet, from the normal of its plane (step 2); which of its ends is its start follows from the ends of the section
//! before and from the connections ([`match_open_chain`]), not from its normal; and the arcs between its ends and the
//! points of the connections are matched as those of a loop between two connections are (step 6). A chain of m pieces
//! has m + 1 side edges, the first and the last through its ends.
//!
//! The vertices of a loop are matched relative to the centroid of the area of their own loop, so that a hole that
//! moves within its section is matched as an outer loop that moves is; the course and the holes relative to
//! the centroids of the sections. A section is the area centroid of its face, defined for every section, also for
//! planes that are not parallel and for rings.
//!
//! **Cost:** per pair of neighbouring sections O(m²) for equal counts (m shifts of m distances each) and O(a · b) for
//! unequal ones of a and b points (the order-preserving assignment of the fractions of the poorer loop to those of the
//! richer one); per loop an area integral for its centroid; a `split_edge` per split point.

use std::cmp::Ordering;
use std::collections::BTreeMap;

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{PlanarLoop, PlanarPiece};
use pm_geometry::{
    Curve, CurveChain, CurveEval, CurvePart, CurvesPlane, Frame, Plane, SurfaceEval, representative_from,
};
use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, MODEL_EXTENT, TARGET_DIVISOR, Vec3, compare_exact,
    compare_with_tolerance, first_of_least, larger_exact, least_ordered_assignment, part_bounds, smaller_exact,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, Direction, EdgeId, FaceId, VertexId, World};

use crate::prelude::*;
use crate::product::{Profile, Step, contours_profile, face_profile, tolerance};
use crate::{CurveFit, CurveProfile, EdgeSplit, ProfilePlane, SweepEnd};

/// The accuracy of the integrals of the area of a loop for its centroid, relative to the square of the diagonal of
/// the box of the loop: the linear resolution over the extent of the model space, [`TARGET_DIVISOR`] below it, as
/// fine as a coordinate in the model space supports. The centroid only orders and directs (the course of the loft,
/// the nearest hole, the distances of matched vertices), so it needs no more than to lie well within the linear
/// resolution. Depends on the linear resolution and the model space.
const CENTROID_TARGET: f64 = LINEAR_RESOLUTION / MODEL_EXTENT / TARGET_DIVISOR;

/// Why a loft fails. Sheets that are no planar sheets, a start that lies on none of them and a face the callback
/// leaves unnamed are violated preconditions, bugs of the caller, not failures. The numbers are indices of the sheets
/// or curves of the sections in their order, without the points at the ends ([`LoftEnds`]), or of matched pieces.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LoftError {
    /// The plane of this section contains the direction of the loft there, or the loft has no direction there (its
    /// neighbours have one centroid).
    SectionAlongLoft(u32),
    /// This section has another number of loops than the one before.
    LoopCountMismatch(u32),
    /// Two holes of this section lie as near to a hole of the section before, within the tolerance, or two of its
    /// holes are nearest to the same hole there.
    HolesAmbiguous(u32),
    /// The centroid of this section lies within the minimum size of the plane of the section before.
    TooShort(u32),
    /// Splitting this section gives a piece shorter than the minimum size.
    PieceTooShort(u32),
    /// The side faces of a solid leave the section at this end to both sides of its plane, or run in it, so that no
    /// flat cap closes the solid there.
    Reverses {
        /// The end.
        end: SweepEnd,
        /// Where on the section: the place from which on a side face leaves to the other side than those before it, or
        /// one at which it runs in the plane of the section.
        at: Vec3,
    },
    /// The side face of this matched piece is not regular: it folds over itself, or shrinks to a line or a point.
    Folds {
        /// The piece. The pieces are numbered through the chains of loops, the outer loop first, each from the piece at
        /// its start.
        piece: u32,
        /// Where the side face is not regular.
        at: Vec3,
    },
    /// The curve of a section in the parameter plane of the side face of this matched piece does not converge: the fit
    /// that a cubic map needs, where every section is smooth at an end of the piece. Numbered as for `Folds`.
    NotConverged(u32),
    /// Two faces of the result cut each other.
    CrossesItself,
    /// The open chain of this section runs either way as well: the sum of the distances of its ends from those of the
    /// section before is the same for both, within the tolerance, and no connection or guide says which end is which.
    EndsAmbiguous(u32),
    /// The points of the connections lie on the outer loop of this section in another order than on that of the first
    /// section, or two of them at one point: their side edges would cross. On an open chain also a point at an end of
    /// it whose connection lies elsewhere on the chain of the first section, or the other way round. A guide counts as
    /// a connection through the points where it meets the sections.
    ConnectionsCross {
        /// The index of the section.
        section: u32,
        /// Where: the point that two connections share, or the point of the first connection out of order, on the
        /// sheet of the section.
        at: Vec3,
    },
    /// This guide does not meet the outer loop of this section, or where it meets it cannot be computed.
    GuideMissesSection {
        /// The index of the guide.
        guide: u32,
        /// The index of the section.
        section: u32,
    },
    /// This guide meets the outer loop of this section at more than one point, or runs along it.
    GuideMeetsSectionTwice {
        /// The index of the guide.
        guide: u32,
        /// The index of the section.
        section: u32,
    },
    /// The points where this guide meets the sections do not follow each other along it in the order of the sections.
    GuideReverses {
        /// The index of the guide.
        guide: u32,
        /// The index of the first section it meets out of the order.
        section: u32,
        /// Where it meets it.
        at: Vec3,
    },
    /// The loft would run back along this guide between the sections: it meets some of them so much further apart than
    /// others that no even run through all of them goes one way.
    GuideTurnsBack {
        /// The index of the guide.
        guide: u32,
        /// Where on the guide the loft turns back.
        at: Vec3,
    },
    /// The pieces of this guide do not join tangentially at this joint, the start of its piece of that index: the side
    /// faces could follow its corner only with an edge of their own.
    GuideCorner {
        /// The index of the guide.
        guide: u32,
        /// The index of the joint ([`pm_geometry::CurveChain::corner`]).
        joint: u32,
    },
    /// The point at this end lies within the minimum size of the plane of the section beside it.
    PointTooNear(SweepEnd),
    /// The sections have holes, which cannot close in the point at this end: a point is a section of one loop.
    HolesToPoint(SweepEnd),
    /// The closed contour of this section of curves encloses no area over its plane: seen from its normal it folds
    /// back onto itself, and it has no side to run around the loft by.
    SectionFolds(u32),
}

/// A section of a loft that is a point: where the side of the loft closes, at its start or its end, its apex.
///
/// Invariant: `point` is finite. Established by the caller.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LoftPoint {
    /// The point.
    pub point: Vec3,
    /// Its tolerance, as of a vertex: empty for the linear resolution (a point of a sketch).
    pub tol: Option<f64>,
}

impl LoftPoint {
    /// The tolerance of the point: its own, or the linear resolution where it has none.
    pub fn tolerance(&self) -> f64 {
        self.tol.unwrap_or(LINEAR_RESOLUTION)
    }
}

/// What a loft has at its ends beyond its sheets: a point before the first sheet, after the last, both or neither
/// ([`LoftPoint`]).
///
/// Invariant: none beyond its fields.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LoftEnds {
    /// The point the loft begins in, before its first sheet.
    pub start: Option<LoftPoint>,
    /// The point the loft ends in, after its last sheet.
    pub end: Option<LoftPoint>,
}

impl LoftEnds {
    /// No point at either end.
    pub const NONE: LoftEnds = LoftEnds { start: None, end: None };

    /// The point at the end `end`.
    pub fn at(&self, end: SweepEnd) -> Option<LoftPoint> {
        match end {
            SweepEnd::Start => self.start,
            SweepEnd::End => self.end,
        }
    }

    /// True if the loft begins or ends in a point.
    pub fn has_point(&self) -> bool {
        self.start.is_some() || self.end.is_some()
    }

    /// The number of points, 0 to 2: the place of the first sheet among all sections is that of the start alone.
    pub(crate) fn before(&self) -> usize {
        usize::from(self.start.is_some())
    }
}

/// A point on the outer loop of a section of a loft: on the edge `edge` of its sheet at the parameter `t` of the curve
/// of the edge. A point at an end of the edge is the vertex there.
///
/// Invariant: `t` lies in the range of the edge, for a ring edge anywhere in a period of its curve. Established by the
/// caller (a precondition of the loft).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SectionPoint {
    /// The edge of the sheet.
    pub edge: EdgeId,
    /// The parameter on the curve of the edge.
    pub t: f64,
}

/// A connection of the sections of a loft: per section a point on its outer loop, through all of which the loft runs a
/// side edge, whatever the rules of the matching would match them to. A user sets it to take a twist out of a loft or
/// to put one in, e.g. where two circles with centres apart would be matched from their nearest points.
///
/// Invariant: one point per section, in the order of the loft. Established by the caller (a precondition of the
/// loft).
#[derive(Clone, Debug, PartialEq)]
pub struct SheetConnection {
    /// Per section its point.
    pub points: Vec<SectionPoint>,
}

/// A guide of a loft: a chain of curves that the side of the loft follows, e.g. an entity of a sketch, lines and arcs of
/// a sketch drawn tangent to each other, or edges of a body. It meets the outer loop of every section once, in the order
/// of the sections; the matching runs a side edge through those points as through the points of a connection, and the
/// side faces beside it follow the chain between the sections ([`pm_geometry::GuidedLoftSurface`]), by its parameter,
/// which is C1 where its pieces join tangentially ([`CurveChain`]). The pieces must join tangentially
/// ([`LoftError::GuideCorner`]).
///
/// Invariant: the pieces of the chain meet within `tol`, each within the domain of its curve. Established by the caller
/// (a precondition of the loft).
#[derive(Clone, Debug, PartialEq)]
pub struct SheetGuide {
    /// The chain of the guide.
    pub chain: CurveChain,
    /// The tolerance of the chain: its pieces meet within it, and join tangentially where the angle between their
    /// tangents times the shorter of the two lies within it, e.g. the linear resolution for entities of a sketch, the
    /// largest tolerance of the edges for edges of a body.
    pub tol: f64,
}

/// How far the move of a guide of a loft reaches across the outer loop or the open contour, and how the side between
/// the guides follows them ([`pm_geometry::LoftGuidance::Span`]). A guide moves the point of the side edge it runs
/// along onto itself; what lies between two guides moves by what this says.
///
/// Invariant: none.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum GuideInfluence {
    /// To the next sharp side edge: the outer loop is cut at its sharp side edges into stretches, and each stretch
    /// follows its guides as a whole, by the affine map that carries its guides and the sharp side edges at its ends
    /// that no guide runs along, which stay, and the rest of that map blended between them
    /// ([`pm_geometry::StretchMap::Affine`]); a closed loop without sharp side edges and with one guide that makes a
    /// surface of revolution is scaled and turned onto it. As CADFS moves a loft onto its guides.
    #[default]
    ToNextSharp,
    /// To the next guide: sharp side edges do not stop the move of a guide; every point of the side between two guides
    /// moves by the blend of their moves, in proportion to the fraction of the length of the outer loop between them,
    /// the lengths of the pieces averaged over the sections ([`pm_geometry::StretchMap::Identity`]). The ends of an open
    /// contour, where no guide runs, stay. One guide on a closed loop moves the whole loop along with it.
    ToNextGuide,
}

/// Matching of the loops of a Loft. A chosen start belongs to the outer loop of a section.
/// The caller establishes this when resolving the profile. Guides determine their own matching.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LoftAlignment {
    /// Divide a ring into equal parameter intervals, starting toward the chosen or first corner.
    Uniform(Option<VertexId>),
    /// On two sections, place splits of a circle in the projected directions of the opposite corners.
    /// Keep the uniform rule where the directions are unresolved or do not run once around in order.
    Radial,
}

impl From<Option<VertexId>> for LoftAlignment {
    fn from(start: Option<VertexId>) -> Self {
        Self::Uniform(start)
    }
}

/// A side edge of a loft as planned, before anything is built ([`crate::OperationsWorld::loft_rails`]).
///
/// Invariant: one point per section, in the order of the loft; at most one of `connection` and `guide`, the one whose
/// points the side edge runs through. Established by [`rails`].
#[derive(Clone, Debug, PartialEq)]
pub struct LoftRail {
    /// Per section the point it runs through, on the sheet or the curves as they are.
    pub points: Vec<SectionPoint>,
    /// The side edge runs through the ends of open sections, where no connection can move it.
    pub fixed: bool,
    /// The section whose corner anchors a radial connector. Only the circular end slides.
    pub anchor: Option<usize>,
    /// The index of the connection it runs through among the connections of the loft; empty where the matching or a
    /// guide put it.
    pub connection: Option<usize>,
    /// The index of the guide it runs along among the guides of the loft; empty where the matching or a connection put
    /// it.
    pub guide: Option<usize>,
}

/// What an object of a loft arises from. The IDs are those of the sections, sheets or curves, which lie in the same
/// world; the sections are in the order of the loft, and their edges and vertices are those after splitting.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum LoftCell<'a> {
    /// A side face: per section, in order, the edge of the piece it runs through, and where the joints of its guides
    /// cut the piece into parts, per guide its index among the guides of the loft and the piece of its chain the part
    /// follows (empty for a piece no joint cuts).
    Side(&'a [EdgeId], &'a [(u32, u32)]),
    /// A cap: the face of the first or the last section.
    Cap(FaceId, SweepEnd),
    /// An edge of a side edge: per section the vertex or the split point it runs through, the place of the edge
    /// along it from 0 at the first section, where the joints of the pieces beside it cut it, and the pieces of the
    /// guides the part of the piece beside it follows there, as for its side face ([`LoftCell::Side`]): of the piece
    /// that begins at the side edge, or at the end of an open chain of its last piece.
    Rail(&'a [VertexId], u32, &'a [(u32, u32)]),
    /// The vertex where a joint cuts a side edge: per section the vertex or the split point the side edge runs
    /// through, and the cut from 1 at the first section on.
    JointVertex(&'a [VertexId], u32),
    /// The edge across a piece at a joint of its guides: per section, in order, the edge of the piece, and the joint
    /// from 1 at the first section on.
    Joint(&'a [EdgeId], u32),
    /// The copy of an edge of the first or the last section.
    EdgeCopy(EdgeId, SweepEnd),
    /// The copy of a vertex of the first or the last section.
    VertexCopy(VertexId, SweepEnd),
    /// The vertex of the point the loft begins or ends in, where its side edges meet ([`LoftEnds`]).
    Apex(SweepEnd),
}

/// A section of a loft through sheets and curves ([`crate::OperationsWorld::loft_surface`]).
#[derive(Clone, Debug, PartialEq)]
pub enum LoftProfile {
    /// A planar sheet of one face: its loops, about the area of the face.
    Sheet(BodyId),
    /// A profile of curves of one contour, closed or open.
    Curves(CurveProfile),
}

impl LoftProfile {
    /// Whether the section is a sheet, or curves of a closed contour.
    fn closed(&self) -> bool {
        match self {
            LoftProfile::Sheet(_) => true,
            LoftProfile::Curves(curves) => curves.contours.iter().all(|c| c.closed),
        }
    }
}

/// Where the plane a section is read over comes from ([`Section::plane`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum SectionPlane {
    /// The plane as read: of a sheet, given with its curves, or fitted to a closed contour of curves, which runs
    /// counterclockwise about its normal.
    Read,
    /// The plane fitted to an open contour of curves, facing along the course (step 2).
    AlongCourse,
    /// None yet: the curves are straight along this unit direction; the plane through their line whose normal is the
    /// course without its part along the line (step 2).
    Straight(Vec3),
}

/// A section of a loft as the matching reads it.
///
/// Invariant: `loop_centroids` has one entry per contour of the profile, in its order; `outer` is the place of the
/// outer loop there, 0 for the one contour of a section of curves; the normal of the profile is that of the plane the
/// section is read over, once [`courses`] resolved it (`plane`). Established by [`read_section`] and [`read_curves`].
pub(crate) struct Section {
    /// Its profile; read again after splitting, over the same plane.
    pub(crate) profile: Profile,
    /// Where the plane it is read over comes from.
    pub(crate) plane: SectionPlane,
    /// The tolerance of the decisions about it ([`tolerance`]).
    pub(crate) tol: f64,
    /// The centroid of the area of its face, or of the length of its curves.
    pub(crate) centroid: Vec3,
    /// Per contour the centroid of the area it encloses, or of its length where it is open.
    pub(crate) loop_centroids: Vec<Vec3>,
    /// The place of the outer loop among the contours.
    pub(crate) outer: usize,
}

/// How the loft runs through a section.
///
/// Invariant: `direction` has length 1. Established by [`courses`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Course {
    /// The direction of the loft at the section: from the centroid of the section before to that of the section
    /// after, at the ends to the only neighbour.
    pub(crate) direction: Vec3,
    /// The normal of the section points against `direction`: its loops are read backwards, so that all loops of all
    /// sections run counterclockwise about the direction of the loft.
    pub(crate) reversed: bool,
}

/// Where a piece of a loop being matched begins.
///
/// Invariant: a `Vertex` is the vertex of the edge of its piece at the start of the piece; `Seam` begins only the one
/// piece of a ring that is not split. Established by [`read_loop`], [`split_piece`], [`ring_from`] and [`split_ring`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Place {
    /// At a vertex of the sheet.
    Vertex(VertexId),
    /// Where a ring edge that is not split begins, which has no vertex: the start of its curve as read, or the point
    /// nearest to the start of the ring matched before it ([`ring_from`]).
    Seam,
    /// Inside an edge, where the sheet is split.
    Split,
}

/// A piece of a loop being matched: a range of an edge, run in the direction in which the loop is read.
///
/// Invariant: `from` and `to` lie in the range of the edge (for a ring edge up to a period beyond it), `from` < `to`
/// for `Along` and `from` > `to` for `Against`. Established by [`read_loop`] and kept by every split.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Piece {
    /// The edge of the sheet.
    edge: EdgeId,
    /// `Along`: the loop is read along the curve of the edge.
    direction: Direction,
    /// The parameter where the piece begins.
    from: f64,
    /// The parameter where it ends.
    to: f64,
    /// What lies where it begins.
    start: Place,
    /// The connection whose point it begins at, among the connections of the matching (those of the loft, then those of
    /// its guides); empty for a piece that begins elsewhere.
    connection: Option<usize>,
}

/// The pieces of one chain of contours matched across all sections before splitting.
///
/// Invariant: every section has the same number of pieces, piece i of every section running into piece i of the
/// next; a closed chain has no connection at its end, which is its start. Established by [`match_chain`] and
/// [`match_open_chain`].
struct ChainPlan {
    /// Per section its pieces in the order of the matching.
    sections: Vec<Vec<Piece>>,
    /// The contours return to their start: loops. Open chains run from one end to the other.
    closed: bool,
    /// The connection through the ends of an open chain where its last pieces end, among the connections of the
    /// matching; empty where none runs there.
    end_connection: Option<usize>,
    /// The section whose corners anchor the splits of the other section.
    anchor: Option<usize>,
}

impl ChainPlan {
    /// Closed loops matched at the same number of pieces. Only a radial matching anchors a section.
    fn closed(sections: Vec<Vec<Piece>>, anchor: Option<usize>) -> Self {
        Self {
            sections,
            closed: true,
            end_connection: None,
            anchor,
        }
    }
}

/// A matched piece of one section after splitting: an edge of the sheet, whole, and how the loft runs through it.
///
/// Invariant: `range` is the range of the edge, ordered by `direction`; for a ring that is not split, one period of its
/// curve ordered by `direction` from where the ring is matched to begin, which may lie inside the range of the edge.
/// Established by [`split`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct MatchedPiece {
    /// The edge of the sheet after splitting.
    pub(crate) edge: EdgeId,
    /// `Along`: the loft runs through the edge along its curve, from the start of the piece to its end about the
    /// direction of the loft.
    pub(crate) direction: Direction,
    /// The parameters of the curve at the start and the end of the piece in that direction: those of the ends of the
    /// edge, or for a ring that is not split a period from where it begins.
    pub(crate) range: (f64, f64),
}

/// The pieces of one chain of contours matched across all sections.
///
/// Invariant: every entry of `pieces` and of `rails` has one entry per section; rail i runs through the vertices at
/// the start of piece i, and the last rail of an open chain through the vertices at the end of its last piece. So
/// `rails` is empty for a chain of rings, has one entry per piece for another closed chain and one more for an open
/// one; `connections` has one entry per piece, and one more for the end of an open chain. Established by [`split`].
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct MatchedLoop {
    /// Per matched piece, per section in the order of the loft, the piece of that section.
    pub(crate) pieces: Vec<Vec<MatchedPiece>>,
    /// Per side edge, per section, the vertex it runs through.
    pub(crate) rails: Vec<Vec<VertexId>>,
    /// Per matched piece the connection it begins at, and for an open chain the connection its last piece ends at:
    /// among those of the matching (the connections of the loft, then those of its guides).
    pub(crate) connections: Vec<Option<usize>>,
    /// The contours return to their start; an open chain runs from one end to the other.
    pub(crate) closed: bool,
}

impl MatchedLoop {
    /// The side edge at the end of piece `piece`: that of the next piece, around a closed chain.
    pub(crate) fn rail_after(&self, piece: usize) -> usize {
        if self.closed {
            (piece + 1) % self.pieces.len()
        } else {
            piece + 1
        }
    }

    /// The piece that begins at the side edge `rail`; none at the end of an open chain.
    pub(crate) fn piece_after(&self, rail: usize) -> Option<usize> {
        (rail < self.pieces.len()).then_some(rail)
    }

    /// The piece that ends at the side edge `rail`, around a closed chain; none at the start of an open one.
    pub(crate) fn piece_before(&self, rail: usize) -> Option<usize> {
        if self.closed {
            let m = self.pieces.len();
            Some((rail + m - 1) % m)
        } else {
            rail.checked_sub(1)
        }
    }

    /// The pieces beside the side edge `rail`: the one that begins there and the one that ends there, where there is
    /// one.
    pub(crate) fn pieces_beside(&self, rail: usize) -> impl Iterator<Item = usize> {
        [self.piece_after(rail), self.piece_before(rail)].into_iter().flatten()
    }

    /// The steps of the contour of section `k`, in the order and the direction of the matching.
    pub(crate) fn steps(&self, k: usize) -> Vec<Step> {
        self.pieces
            .iter()
            .map(|piece| Step {
                edge: piece[k].edge,
                direction: piece[k].direction,
            })
            .collect()
    }
}

/// The sections of a loft matched and split.
///
/// Invariant: `sections` and `courses` have one entry per section; `loops` holds the outer chain first, then the
/// chains of the holes in the order of the holes of section 0; `guides` one entry per guide of the loft, whose
/// connection among those of the matching follows the connections of the loft. Established by [`match_sections`].
pub(crate) struct Matching {
    /// The sections, their profiles read after splitting.
    pub(crate) sections: Vec<Section>,
    /// How the loft runs through each section.
    pub(crate) courses: Vec<Course>,
    /// The matched chains of loops.
    pub(crate) loops: Vec<MatchedLoop>,
    /// Where each guide meets the sections.
    pub(crate) guides: Vec<GuideRun>,
    /// The number of the connections of the loft, before those of the guides.
    pub(crate) connections: usize,
    /// The points at its ends.
    pub(crate) ends: LoftEnds,
}

/// Where a guide of a loft meets its sections ([`guide_runs`]).
///
/// Invariant: one entry per section in `points` and `parameters`, the parameters strictly monotone. Established by
/// [`guide_runs`].
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct GuideRun {
    /// Per section the point of its outer loop where the guide meets it, on the sheet as it is.
    pub(crate) points: Vec<SectionPoint>,
    /// Per section the parameter of the chain of the guide there.
    pub(crate) parameters: Vec<f64>,
}

/// The index of a section or a piece in an error.
///
/// # Parameters
/// - `k`: the index as a place in a list.
fn index(k: usize) -> u32 {
    u32::try_from(k).expect("a loft has fewer than 2³² sections and pieces")
}

/// Matches the sections `sections` of a loft and splits their edges, so that each matched chain of contours has the
/// same number of pieces in every section, in the same order (see the module).
///
/// `start` begins the outer chain only; every chain of holes begins at the first section with vertices on its loop,
/// at the start of that loop. Connections and guides act on the outer chain only. The profiles of the sections in the
/// result are read after splitting; a caller that holds profiles of curves takes their contours from the matched
/// chain ([`MatchedLoop::steps`]).
///
/// # Parameters
/// - `world`: the world of the sections, whose edges are split.
/// - `sections`: the sections in the order of the loft.
/// - `ends`: the points the loft begins or ends in, beyond `sections` ([`LoftEnds`]).
/// - `start`: a vertex on the outer loop of one section, where matching begins; empty for the start of the loop of the
///   first section with vertices. Without effect where there are connections or guides, and on open sections, which
///   begin at their ends.
/// - `connections`: points of the outer loops matched to each other ([`SheetConnection`]); empty for none.
/// - `guides`: curves that meet every outer loop once ([`SheetGuide`]); empty for none.
///
/// # Returns
/// The sections and the matched chains of loops; the course of the loft lives on in the direction of each piece.
///
/// # Preconditions
/// At least two sections with the points of `ends`, each a sheet of one face on a plane or a profile of curves of one
/// contour, all closed (sheets and closed contours) or all open; points only with sheets and without guides; `start` lies on the outer loop of one of them;
/// every connection has a point per sheet or profile, on its outer loop or its contour.
///
/// # Errors
/// [`LoftError::TooShort`], [`LoftError::PointTooNear`] and [`LoftError::SectionAlongLoft`] from the courses
/// ([`courses`]); [`LoftError::HolesToPoint`] for sections with holes beside a point;
/// [`LoftError::LoopCountMismatch`] and [`LoftError::HolesAmbiguous`] from matching the loops ([`match_loops`]);
/// [`LoftError::EndsAmbiguous`] from the ends of open sections ([`match_open_chain`]);
/// [`LoftError::GuideCorner`], [`LoftError::GuideMissesSection`], [`LoftError::GuideMeetsSectionTwice`] and
/// [`LoftError::GuideReverses`] from the guides ([`guide_runs`]); [`LoftError::ConnectionsCross`] and [`LoftError::PieceTooShort`] from matching the pieces
/// ([`match_chain`]). Nothing is split before all of them are decided.
///
/// # Cost
/// See the module; per guide an intersection with each edge of each outer loop; per split point a vertex and a
/// `split_edge`.
pub(crate) fn match_sections(
    world: &mut World,
    sections: &[LoftProfile],
    ends: LoftEnds,
    start: impl Into<LoftAlignment>,
    connections: &[SheetConnection],
    guides: &[SheetGuide],
) -> Result<Matching, LoftError> {
    let plan = plan_sections(world, sections, ends, start.into(), connections, guides)?;
    let loops = split(world, &plan.chains);
    let read = plan
        .sections
        .into_iter()
        .enumerate()
        .map(|(k, s)| Section {
            profile: match &sections[k] {
                LoftProfile::Sheet(body) => {
                    face_profile(world, *body).expect("a sheet split at points of its edges stays a planar sheet")
                }
                // Over the plane it was read over: the steps of its one contour as split and directed.
                LoftProfile::Curves(_) => {
                    let plane = plane_of(s.profile.origin, s.profile.normal);
                    contours_profile(world, &plane, vec![loops[0].steps(k)])
                }
            },
            ..s
        })
        .collect();
    Ok(Matching {
        sections: read,
        courses: plan.courses,
        loops,
        guides: plan.guides,
        connections: connections.len(),
        ends,
    })
}

/// The sections of a loft read and their chains matched, before anything is split ([`plan_sections`]).
struct Plan {
    /// The sections.
    sections: Vec<Section>,
    /// How the loft runs through each.
    courses: Vec<Course>,
    /// Per chain, per section, its pieces on the sheets as they are.
    chains: Vec<ChainPlan>,
    /// Where each guide meets the sections.
    guides: Vec<GuideRun>,
}

/// The sections of a loft read and their chains of loops matched, without splitting anything: the sections, their
/// courses, per chain, per section, its pieces on the sheets as they are, and where the guides meet the sections
/// (steps 1 to 6 of the module; [`match_sections`] splits). The guides join the connections of the outer chain after
/// those of the loft.
///
/// # Parameters
/// - `world`: the world of the sections.
/// - `sources`: the sections in the order of the loft.
/// - `ends`: the points the loft begins or ends in, beyond `sources` ([`LoftEnds`]).
/// - `start`: a vertex on the outer loop of one section, where matching begins; empty for the start of the loop of the
///   first section with vertices. Without effect where there are connections or guides, and on open sections, which
///   begin at their ends.
/// - `connections`: points of the outer loops matched to each other ([`SheetConnection`]); empty for none.
/// - `guides`: curves that meet every outer loop once ([`SheetGuide`]); empty for none.
///
/// # Preconditions
/// As [`match_sections`].
///
/// # Errors
/// As [`match_sections`].
///
/// # Cost
/// See the module, without the splits.
fn plan_sections(
    world: &World,
    sources: &[LoftProfile],
    ends: LoftEnds,
    start: LoftAlignment,
    connections: &[SheetConnection],
    guides: &[SheetGuide],
) -> Result<Plan, LoftError> {
    let points = usize::from(ends.start.is_some()) + usize::from(ends.end.is_some());
    assert!(
        !sources.is_empty() && sources.len() + points >= 2,
        "a loft has at least two sections, one of them a sheet or curves, got {} and {points} points",
        sources.len()
    );
    assert!(
        !ends.has_point() || (sources.iter().all(|s| matches!(s, LoftProfile::Sheet(_))) && guides.is_empty()),
        "a loft begins or ends in a point only through sheets and without guides"
    );
    let closed = sources[0].closed();
    assert!(
        sources.iter().all(|s| s.closed() == closed),
        "the sections of a loft are all closed or all open"
    );
    for connection in connections {
        assert_eq!(
            connection.points.len(),
            sources.len(),
            "a connection of a loft has a point on every section"
        );
    }
    let mut sections: Vec<Section> = sources
        .iter()
        .enumerate()
        .map(|(k, source)| match source {
            LoftProfile::Sheet(body) => Ok(read_section(world, *body)),
            LoftProfile::Curves(curves) => read_curves(world, curves).ok_or(LoftError::SectionFolds(index(k))),
        })
        .collect::<Result<_, _>>()?;
    let courses = courses(&mut sections, ends)?;
    if let Some(end) = [SweepEnd::Start, SweepEnd::End]
        .into_iter()
        .find(|&end| ends.at(end).is_some())
        && sections.iter().any(|s| s.loop_centroids.len() > 1)
    {
        return Err(LoftError::HolesToPoint(end));
    }
    let chains = match_loops(&sections, &courses)?;
    let runs = guide_runs(world, &sections, guides)?;
    let through: Vec<SheetConnection> = connections
        .iter()
        .cloned()
        .chain(runs.iter().map(|run| SheetConnection {
            points: run.points.clone(),
        }))
        .collect();
    let plans = match closed {
        true => chains
            .iter()
            .enumerate()
            .map(|(c, chain)| {
                let start = match start {
                    LoftAlignment::Radial if guides.is_empty() => LoftAlignment::Radial,
                    LoftAlignment::Uniform(vertex) if c == 0 => LoftAlignment::Uniform(vertex),
                    _ => LoftAlignment::Uniform(None),
                };
                let through = if c == 0 { &through[..] } else { &[][..] };
                match_chain(world, &sections, &courses, chain, start, through)
            })
            .collect::<Result<Vec<_>, _>>()?,
        false => vec![match_open_chain(world, &sections, &courses, &through)?],
    };
    Ok(Plan {
        sections,
        courses,
        chains: plans,
        guides: runs,
    })
}

/// Where each guide meets the outer loops of the sections: per guide and section the one point where a piece of its
/// chain over its range meets an edge of the outer loop ([`GeometricAlgorithmsCurve::intersect_curve`] within the
/// tolerance of the section), points of two edges at their common vertex and of two pieces at their joint counted once;
/// and the parameters of the chain there, which must run one way from the first section to the last, and do so over
/// the weights of the loft through more than two sections ([`pm_geometry::LoftGuide::turns_back`] is asked where the
/// loft is built). A guide whose pieces meet at a corner ([`CurveChain::corner`] within its tolerance) fails first.
///
/// # Parameters
/// - `world`: the world of the sheets.
/// - `sections`: the sections in the order of the loft.
/// - `guides`: the guides.
///
/// # Errors
/// [`LoftError::GuideCorner`] where the pieces of a guide do not join tangentially;
/// [`LoftError::GuideMissesSection`] where a guide meets no edge of a section, or the intersection fails;
/// [`LoftError::GuideMeetsSectionTwice`] where it meets the loop at two points or runs along an edge;
/// [`LoftError::GuideReverses`] where its parameters at the sections do not run one way.
///
/// # Cost
/// Per guide the check of its joints; per guide and section an intersection of two curves per piece of the guide and
/// edge of the outer loop.
fn guide_runs(world: &World, sections: &[Section], guides: &[SheetGuide]) -> Result<Vec<GuideRun>, LoftError> {
    let mut runs = Vec::with_capacity(guides.len());
    for (g, guide) in guides.iter().enumerate() {
        if let Some(joint) = guide.chain.corner(guide.tol) {
            return Err(LoftError::GuideCorner {
                guide: index(g),
                joint: index(joint),
            });
        }
        let mut points = Vec::with_capacity(sections.len());
        let mut places = Vec::with_capacity(sections.len());
        let mut parameters = Vec::with_capacity(sections.len());
        for (k, section) in sections.iter().enumerate() {
            let misses = LoftError::GuideMissesSection {
                guide: index(g),
                section: index(k),
            };
            let twice = LoftError::GuideMeetsSectionTwice {
                guide: index(g),
                section: index(k),
            };
            let mut hits: Vec<(f64, SectionPoint, Vec3)> = Vec::new();
            for step in &section.profile.contours[section.outer] {
                let edge = world.edge(step.edge);
                for (i, piece) in guide.chain.pieces().iter().enumerate() {
                    let found = piece
                        .curve
                        .intersect_curve(edge.curve(), piece.t0, piece.t1, edge.t0(), edge.t1(), section.tol)
                        .map_err(|_| misses)?;
                    if !found.overlaps.is_empty() {
                        return Err(twice);
                    }
                    for p in found.points {
                        if !hits.iter().any(|(_, _, at)| at.coincides(p.position, section.tol)) {
                            hits.push((
                                guide.chain.chain_parameter(i, p.t),
                                SectionPoint {
                                    edge: edge.id(),
                                    t: p.s,
                                },
                                p.position,
                            ));
                        }
                    }
                }
            }
            match hits[..] {
                [] => return Err(misses),
                [(t, point, at)] => {
                    points.push(point);
                    places.push(at);
                    parameters.push(t);
                }
                _ => return Err(twice),
            }
        }
        // The sections lie apart by more than the minimum size, so the points of one guide on them lie apart along it.
        let rises = |w: &[f64]| {
            compare_exact(
                w[1],
                w[0],
                "parameters of one guide at sections apart by more than the minimum size",
            ) == std::cmp::Ordering::Greater
        };
        let first = rises(&parameters[..2]);
        if let Some(before) = parameters.windows(2).position(|w| rises(w) != first) {
            return Err(LoftError::GuideReverses {
                guide: index(g),
                section: index(before + 1),
                at: places[before + 1],
            });
        }
        runs.push(GuideRun { points, parameters });
    }
    Ok(runs)
}

/// Where the side edges of the outer chain of a loft through `sections` run, without building or splitting anything:
/// per matched piece of the outer chain, per section in the order of the loft, the point where the piece begins, on the
/// section as it is, with the connection or the guide it runs through; for open sections also the side edge through
/// the ends of their last pieces, the first and the last one fixed ([`LoftRail::fixed`]). A chain of rings that are not
/// split has one piece, which begins where each ring is matched to begin and has no side edge. What an application
/// shows as the connectors of a loft, to let the user move them.
///
/// # Parameters
/// - `world`: the world of the sections.
/// - `sections`: the sections in the order of the loft.
/// - `ends`: the points the loft begins or ends in, beyond `sections` ([`LoftEnds`]).
/// - `start`: a vertex on the outer loop of one section, where matching begins; empty for the start of the loop of the
///   first section with vertices. Without effect where there are connections or guides, and on open sections, which
///   begin at their ends.
/// - `connections`: points of the outer loops matched to each other ([`SheetConnection`]); empty for none.
/// - `guides`: curves that meet every outer loop once ([`SheetGuide`]); empty for none.
///
/// # Preconditions
/// As [`match_sections`].
///
/// # Errors
/// As [`match_sections`].
///
/// # Cost
/// The matching (see the module), without the splits; O(pieces × sections) for the result.
pub(crate) fn rails(
    world: &World,
    sections: &[LoftProfile],
    ends: LoftEnds,
    start: impl Into<LoftAlignment>,
    connections: &[SheetConnection],
    guides: &[SheetGuide],
) -> Result<Vec<LoftRail>, LoftError> {
    let plan = plan_sections(world, sections, ends, start.into(), connections, guides)?;
    let outer = &plan.chains[0];
    let count = connections.len();
    let rail = |points: Vec<SectionPoint>, at: Option<usize>, fixed: bool| LoftRail {
        points,
        fixed,
        anchor: outer.anchor,
        connection: at.filter(|&c| c < count),
        guide: at.and_then(|c| c.checked_sub(count)),
    };
    let pieces = outer.sections[0].len();
    let mut rails: Vec<LoftRail> = (0..pieces)
        .map(|i| {
            let points = outer.sections.iter().map(|pieces| SectionPoint {
                edge: pieces[i].edge,
                t: pieces[i].from,
            });
            rail(
                points.collect(),
                outer.sections[0][i].connection,
                !outer.closed && i == 0,
            )
        })
        .collect();
    if !outer.closed {
        let points = outer.sections.iter().map(|pieces| {
            let last = &pieces[pieces.len() - 1];
            SectionPoint {
                edge: last.edge,
                t: last.to,
            }
        });
        rails.push(rail(points.collect(), outer.end_connection, true));
    }
    Ok(rails)
}

/// The section of the sheet `body`: its profile, tolerance and the centroids of its loops and its face.
///
/// # Parameters
/// - `world`: the world of the sheet.
/// - `body`: the sheet.
///
/// # Preconditions
/// `body` is a sheet of one face on a plane.
///
/// # Cost
/// The profile ([`face_profile`]); per loop the integrals of its area ([`OrientedLoopRef::uv_area_centroid`]).
fn read_section(world: &World, body: BodyId) -> Section {
    let Some(p) = face_profile(world, body) else {
        panic!("the section {body:?} of a loft is a sheet of one face on a plane");
    };
    let face = world.face(p.face().face);
    let outer = face
        .outer_loop()
        .expect("a planar sheet lies inside its outer loop, which a plane always has");
    let mut area = 0.0;
    let mut moment = Vec3::ZERO;
    let mut loop_centroids = Vec::with_capacity(p.contours.len());
    for lp in face.loops() {
        let (a, uv) = lp
            .uv_area_centroid(CENTROID_TARGET)
            .expect("the area of a loop of lines, arcs and curves of a sketch converges");
        let centroid = p.face().plane.eval(uv.x, uv.y);
        area += a;
        moment = moment + centroid * a;
        loop_centroids.push(centroid);
    }
    let tol = tolerance(world, &p);
    Section {
        tol,
        plane: SectionPlane::Read,
        centroid: moment * (1.0 / area),
        loop_centroids,
        outer,
        profile: p,
    }
}

/// The section of the curves `curves`: its profile over its plane, tolerance and centroid.
///
/// - **Plane:** the plane given with the curves; for curves of bodies ([`ProfilePlane::OfCurves`]) the plane they lie
///   in ([`Plane::of_curves`]), where they lie in none or that is not decided at their tolerance the plane they fit
///   best ([`CurveFit`]). Curves whose samples lie on one line are straight: their plane is decided by the course
///   ([`courses`]).
/// - **Centroid:** of an open contour, that of its curves by their length, the mean of its points weighted by arc length
///   ([`CurveEval::length_moment`]), which takes the place of the centroid of an area where a contour encloses none;
///   of a closed one, that of the area it encloses over its plane ([`PlanarLoop::area_centroid`]), of its projection
///   where it lies in none. The plane of a closed contour, given or fitted, faces so that the area is positive: the
///   contour runs counterclockwise about it, as the outer loop of a sheet.
///
/// # Parameters
/// - `world`: the world of the curves.
/// - `curves`: the profile of the section.
///
/// # Returns
/// The section; empty where a closed contour encloses no area over its plane, a straight closed one included, or the
/// curves lie within their tolerance of one point ([`LoftError::SectionFolds`]).
///
/// # Preconditions
/// `curves` has one contour and is not read over a plane ([`ProfilePlane::ReadOver`]), which only an extrusion is.
///
/// # Cost
/// The profile ([`curves_profile`]); per edge the quadrature of its length and moment; the plane of the curves
/// ([`Plane::of_curves`]), for a fitted plane the points of [`CurveFit::of`]; for a closed contour the quadrature of
/// its area.
fn read_curves(world: &World, curves: &CurveProfile) -> Option<Section> {
    let [contour] = &curves.contours[..] else {
        panic!(
            "a section of curves of a loft is one contour, got {}",
            curves.contours.len()
        );
    };
    let steps = vec![contour.steps.clone()];
    let (mut p, tol, plane) = match &curves.plane {
        ProfilePlane::Given(given) => {
            let p = contours_profile(world, given, steps);
            let tol = tolerance(world, &p);
            (p, tol, SectionPlane::Read)
        }
        ProfilePlane::ReadOver(_) => panic!("a section of a loft lies in its plane or has it read from its curves"),
        ProfilePlane::OfCurves => {
            let edges: Vec<_> = contour.steps.iter().map(|step| world.edge(step.edge)).collect();
            // The tolerance of the section is that of the curves, which no plane changes.
            let any = contours_profile(world, &plane_of(Vec3::ZERO, Vec3::Z), steps.clone());
            let tol = tolerance(world, &any);
            let parts: Vec<CurvePart<'_>> = edges
                .iter()
                .map(|e| CurvePart {
                    curve: e.curve(),
                    t0: e.t0(),
                    t1: e.t1(),
                    tol: e.tolerance(),
                })
                .collect();
            let (over, plane) = match Plane::of_curves(&parts, &[]) {
                CurvesPlane::Known(_) => unreachable!("no plane is known"),
                CurvesPlane::In(found) => (plane_of(found.frame().origin(), found.frame().z()), None),
                CurvesPlane::Straight { point, line } => match (line, contour.closed) {
                    (Some(line), false) => (
                        plane_of(point, line.direction().any_perpendicular()),
                        Some(SectionPlane::Straight(line.direction())),
                    ),
                    // A straight closed chain, and curves at one point, enclose no area over any plane.
                    (Some(_), true) | (None, _) => return None,
                },
                // Curves in no plane, and curves whose lying in the plane through them is not decided at their
                // tolerance, are read over the plane of the least spread, which for curves in a plane is that plane
                // within their tolerance.
                CurvesPlane::Off(_) | CurvesPlane::AtTolerance(_) => {
                    let fit = CurveFit::of(edges.iter().map(|e| (e.curve(), e.t0(), e.t1())));
                    (plane_of(fit.scatter.centre, fit.scatter.axes[0]), None)
                }
            };
            let p = contours_profile(world, &over, steps);
            let plane = plane.unwrap_or(if contour.closed {
                SectionPlane::Read
            } else {
                SectionPlane::AlongCourse
            });
            (p, tol, plane)
        }
    };
    let centroid = if contour.closed {
        let pieces: Vec<(Curve, f64, f64, bool)> = contour
            .steps
            .iter()
            .map(|step| {
                let e = world.edge(step.edge);
                (e.curve().clone(), e.t0(), e.t1(), step.direction == Direction::Against)
            })
            .collect();
        let pieces: Vec<PlanarPiece<'_>> = pieces
            .iter()
            .map(|(curve, t0, t1, reversed)| PlanarPiece {
                curve,
                t0: *t0,
                t1: *t1,
                reversed: *reversed,
            })
            .collect();
        let ring = PlanarLoop {
            pieces: &pieces,
            corners: &[],
        };
        let axes = {
            let x = p.normal.any_perpendicular();
            [x, p.normal.cross(x)]
        };
        let target = CENTROID_TARGET * p.size * p.size;
        let (area, centroid) = ring
            .area_centroid(p.origin, axes, p.size, target)
            .expect("the area of a loop of lines, arcs and curves converges")?;
        // The plane faces so that the contour runs counterclockwise about it, as the outer loop of a sheet: the side
        // faces of a closed contour face away from its area whichever way its plane was given.
        if compare_exact(area, 0.0, "the sign of an area surely other than 0 at its accuracy") == Ordering::Less {
            p.normal = -p.normal;
        }
        centroid
    } else {
        let (mut length, mut moment) = (0.0, Vec3::ZERO);
        for step in &contour.steps {
            let edge = world.edge(step.edge);
            let (arc, of_arc) = edge
                .curve()
                .length_moment(edge.t0(), edge.t1())
                .expect("the length of a line, an arc or a curve converges");
            length += arc;
            moment = moment + of_arc;
        }
        moment * (1.0 / length)
    };
    Some(Section {
        tol,
        plane,
        centroid,
        loop_centroids: vec![centroid],
        outer: 0,
        profile: p,
    })
}

/// The plane through `origin` with the unit normal `normal`, its x axis any perpendicular to it: a plane a section is
/// read over, of which only the origin and the normal count.
fn plane_of(origin: Vec3, normal: Vec3) -> Plane {
    Plane::new(Frame::new(origin, normal, normal.any_perpendicular()).expect("a perpendicular is not parallel"))
}

/// The course of the loft through every section (see [`Course`]), and the planes of the sections that the course
/// decides ([`SectionPlane`]).
///
/// 1. The direction at a section is from the centroid of the section before to that of the section after it, a point
///    at an end standing for a section there, at the ends to the only neighbour. Two that are one point within the sum
///    of their tolerances give no direction.
/// 2. A section whose plane faces along the course ([`SectionPlane::AlongCourse`]) turns its normal to the side of the
///    direction; a straight one ([`SectionPlane::Straight`]) takes the direction without its part along its line as
///    its normal, the plane through the line that the course leaves most steeply. A straight section whose line runs
///    along the direction, within its tolerance over its size, has no such plane.
/// 3. Every section from the second on must lie surely beyond the minimum size from the plane of the section before:
///    the distance of its centroid from that plane against [`MIN_FEATURE_FACTOR`] times the sum of the tolerances of
///    both, with that sum as the tolerance; within it the distance fails as below it. So must a point at an end from
///    the plane of the section beside it.
/// 4. The side of the direction against the normal of the section by [`Vec3::side_within`] over the size of the
///    section with its tolerance: `Within` fails, `Less` reads the section backwards (never for a plane that faces
///    along the course).
///
/// # Parameters
/// - `sections`: the sheets or curves of the sections in the order of the loft, at least one; the normals of their
///   profiles are set where the course decides them.
/// - `ends`: the points at the ends of the loft, at least two sections with `sections`.
///
/// # Errors
/// [`LoftError::SectionAlongLoft`] for the first straight section along the direction; then [`LoftError::TooShort`]
/// for the first section too near the plane of the one before; [`LoftError::PointTooNear`] for a point too near the
/// plane of the section beside it, the start first; [`LoftError::SectionAlongLoft`] for the first section whose plane
/// contains the direction, or whose neighbours have the same centroid.
///
/// # Cost
/// O(sections).
fn courses(sections: &mut [Section], ends: LoftEnds) -> Result<Vec<Course>, LoftError> {
    let n = sections.len();
    // The centroids along the loft with their tolerances, the points at its ends standing for sections there.
    let of = |k: usize| (sections[k].centroid, sections[k].tol);
    let before = |k: usize| match (k, ends.start) {
        (0, Some(point)) => (point.point, point.tolerance()),
        (0, None) => of(0),
        _ => of(k - 1),
    };
    let after = |k: usize| match (k + 1 == n, ends.end) {
        (true, Some(point)) => (point.point, point.tolerance()),
        (true, None) => of(n - 1),
        (false, _) => of(k + 1),
    };
    let directions: Vec<Option<Vec3>> = (0..n)
        .map(|k| {
            let ((from, tol_from), (to, tol_to)) = (before(k), after(k));
            let is_apart = !from.coincides(to, tol_from + tol_to);
            is_apart.then(|| (to - from).normalized()).flatten()
        })
        .collect();
    for (k, s) in sections.iter_mut().enumerate() {
        let Some(direction) = directions[k] else {
            continue;
        };
        match s.plane {
            SectionPlane::Read => {}
            SectionPlane::AlongCourse => {
                if s.profile.normal.side_within(direction, s.profile.size, s.tol) == Comparison::Less {
                    s.profile.normal = -s.profile.normal;
                }
            }
            SectionPlane::Straight(line) => {
                let Some(normal) = CurveFit::across_line(line, direction, s.profile.size, s.tol) else {
                    return Err(LoftError::SectionAlongLoft(index(k)));
                };
                s.profile.normal = normal;
                s.plane = SectionPlane::AlongCourse;
            }
        }
    }
    let too_near = |s: &Section, at: Vec3, tol: f64| {
        let height = (at - s.profile.origin).dot(s.profile.normal).abs();
        match compare_with_tolerance(height, MIN_FEATURE_FACTOR * tol, tol) {
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        }
    };
    for k in 1..n {
        let (before, this) = (&sections[k - 1], &sections[k]);
        if too_near(before, this.centroid, before.tol + this.tol) {
            return Err(LoftError::TooShort(index(k)));
        }
    }
    for (end, beside) in [(SweepEnd::Start, &sections[0]), (SweepEnd::End, &sections[n - 1])] {
        if let Some(point) = ends.at(end)
            && too_near(beside, point.point, beside.tol + point.tolerance())
        {
            return Err(LoftError::PointTooNear(end));
        }
    }
    (0..n)
        .map(|k| {
            let s = &sections[k];
            let Some(direction) = directions[k] else {
                return Err(LoftError::SectionAlongLoft(index(k)));
            };
            let reversed = match s.profile.normal.side_within(direction, s.profile.size, s.tol) {
                Comparison::Within => return Err(LoftError::SectionAlongLoft(index(k))),
                Comparison::Less => true,
                Comparison::Greater => false,
            };
            Ok(Course { direction, reversed })
        })
        .collect()
}

/// The position of `x` relative to `centre` across the unit direction `d`.
///
/// # Parameters
/// - `x`: the point.
/// - `centre`: the point it is measured from.
/// - `d`: the direction across which it is measured, of length 1.
fn across(x: Vec3, centre: Vec3, d: Vec3) -> Vec3 {
    (x - centre).perpendicular_to(d)
}

/// The chains of loops matched across the sections: per chain, per section, the place of its loop in the profile. The
/// outer loops form the first chain; every hole of section 0 starts a chain, in the order of the holes, and continues
/// in each next section k with the hole whose centroid is nearest across the course of k, both relative to the
/// centroids of their sections.
///
/// # Parameters
/// - `sections`: the sections in the order of the loft.
/// - `courses`: the course of the loft through each section ([`courses`]).
///
/// # Errors
/// [`LoftError::LoopCountMismatch`] for the first section with another number of loops than the one before;
/// [`LoftError::HolesAmbiguous`] where the second nearest hole lies within the sum of the tolerances of both sections
/// as near as the nearest, or two holes are nearest to the same one.
///
/// # Cost
/// O(holes²) per pair of neighbouring sections.
fn match_loops(sections: &[Section], courses: &[Course]) -> Result<Vec<Vec<usize>>, LoftError> {
    let holes = |s: &Section| {
        (0..s.loop_centroids.len())
            .filter(|&l| l != s.outer)
            .collect::<Vec<usize>>()
    };
    let first = &sections[0];
    let mut chains: Vec<Vec<usize>> = std::iter::once(first.outer)
        .chain(holes(first))
        .map(|l| vec![l])
        .collect();
    for k in 1..sections.len() {
        let (before, this) = (&sections[k - 1], &sections[k]);
        if this.loop_centroids.len() != before.loop_centroids.len() {
            return Err(LoftError::LoopCountMismatch(index(k)));
        }
        let (d, tol) = (courses[k].direction, before.tol + this.tol);
        let earlier = holes(before);
        let mut successor: BTreeMap<usize, usize> = BTreeMap::new();
        for h in holes(this) {
            let at = across(this.loop_centroids[h], this.centroid, d);
            let distances: Vec<f64> = earlier
                .iter()
                .map(|&g| at.dist(across(before.loop_centroids[g], before.centroid, d)))
                .collect();
            let nearest = first_of_least(&distances, tol);
            // Another hole within the tolerance of the nearest distance is as near: the measurement does not decide.
            let rival = distances.iter().enumerate().any(|(i, &distance)| {
                i != nearest
                    && match compare_with_tolerance(distance, distances[nearest], tol) {
                        Comparison::Less | Comparison::Within => true,
                        Comparison::Greater => false,
                    }
            });
            if rival || successor.insert(earlier[nearest], h).is_some() {
                return Err(LoftError::HolesAmbiguous(index(k)));
            }
        }
        for chain in &mut chains {
            let last = *chain.last().expect("a chain starts with a loop of section 0");
            chain.push(if last == before.outer {
                this.outer
            } else {
                successor[&last]
            });
        }
    }
    Ok(chains)
}

/// The pieces of the loop of `steps` in the order in which the loop is read: from the start of its first step along
/// the steps, or for `reversed` backwards from the same point. A ring edge is one piece from the start of its curve
/// around, run with the loop.
///
/// # Parameters
/// - `world`: the world of the sheet.
/// - `steps`: the steps of the loop in its order.
/// - `reversed`: the loop is read backwards ([`Course::reversed`]).
///
/// # Cost
/// O(steps), one allocation.
fn read_loop(world: &World, steps: &[Step], reversed: bool) -> Vec<Piece> {
    let piece = |step: Step| {
        let edge = world.edge(step.edge);
        let (start, end) = step.range(world);
        let direction = if reversed {
            step.direction.reversed()
        } else {
            step.direction
        };
        let (first, last) = step.vertices(world);
        let vertex = if reversed { last } else { first };
        let (from, to) = if edge.is_ring() {
            direction.ordered(edge.t0(), edge.t1())
        } else if reversed {
            (end, start)
        } else {
            (start, end)
        };
        Piece {
            edge: step.edge,
            direction,
            from,
            to,
            start: vertex.map_or(Place::Seam, Place::Vertex),
            connection: None,
        }
    };
    if reversed {
        steps.iter().rev().map(|&step| piece(step)).collect()
    } else {
        steps.iter().map(|&step| piece(step)).collect()
    }
}

/// The number of points of a loop being matched: its pieces, or 0 for a ring not split yet.
///
/// # Parameters
/// - `pieces`: the pieces of the loop.
fn points(pieces: &[Piece]) -> usize {
    match pieces {
        [single] if single.start == Place::Seam => 0,
        _ => pieces.len(),
    }
}

/// The point where `p` begins: its vertex, or the point of its curve.
///
/// # Parameters
/// - `world`: the world of the sheet.
/// - `p`: the piece.
fn point_of(world: &World, p: &Piece) -> Vec3 {
    match p.start {
        Place::Vertex(v) => world.vertex(v).point(),
        Place::Seam | Place::Split => world.edge(p.edge).curve().eval(p.from),
    }
}

/// The length of the piece `p`.
///
/// # Parameters
/// - `world`: the world of the sheet.
/// - `p`: the piece.
fn length_of(world: &World, p: &Piece) -> f64 {
    let lo = smaller_exact(p.from, p.to, "the ends of a piece, ordered; a tie changes nothing");
    let hi = larger_exact(p.from, p.to, "the ends of a piece, ordered; a tie changes nothing");
    world
        .edge(p.edge)
        .curve()
        .length(lo, hi)
        .expect("the length of a piece of a curve of a section converges: it is smooth within its spans")
}

/// The reference of a chain and its pieces from its start: the section whose loop holds `start`, beginning there;
/// without `start` the first section with vertices, beginning at the start of its loop; a chain of rings begins at
/// section 0, at the start of its curve.
///
/// # Parameters
/// - `read`: per section the pieces of its loop in the chain as read ([`read_loop`]).
/// - `start`: the start vertex of the loft, for the outer chain.
///
/// # Preconditions
/// `start`, if given, is a vertex of the loop of one of the sections in `read`.
fn reference(read: &[Vec<Piece>], start: Option<VertexId>) -> (usize, Vec<Piece>) {
    if let Some(v) = start {
        for (k, pieces) in read.iter().enumerate() {
            if let Some(i) = pieces.iter().position(|p| p.start == Place::Vertex(v)) {
                let mut from_start = pieces.clone();
                from_start.rotate_left(i);
                return (k, from_start);
            }
        }
        panic!("the start {v:?} of a loft is a vertex on the outer loop of one of its sections");
    }
    let k = read.iter().position(|pieces| points(pieces) > 0).unwrap_or(0);
    (k, read[k].clone())
}

/// The pieces of the chain `chain` matched across all sections: per section, the same number of pieces, piece i of
/// every section running into piece i of the next. Without connections from the reference ([`from_reference`]),
/// through the connections otherwise ([`through_connections`]).
///
/// # Parameters
/// - `world`: the world of the sheets.
/// - `sections`: the sections in the order of the loft.
/// - `courses`: the course of the loft through each section.
/// - `chain`: per section the place of the loop of the chain in its profile ([`match_loops`]).
/// - `start`: the start vertex of the loft for the outer chain, empty for the chains of holes.
/// - `connections`: the connections of the loft for the outer chain, empty for the chains of holes.
///
/// # Errors
/// [`LoftError::ConnectionsCross`] from the connections; [`LoftError::PieceTooShort`] for the first section with a
/// piece from a split that is not surely longer than [`MIN_FEATURE_FACTOR`] times its tolerance.
///
/// # Cost
/// O(sections · m²) for m pieces, a length per piece.
fn match_chain(
    world: &World,
    sections: &[Section],
    courses: &[Course],
    chain: &[usize],
    start: LoftAlignment,
    connections: &[SheetConnection],
) -> Result<ChainPlan, LoftError> {
    let n = sections.len();
    let read: Vec<Vec<Piece>> = (0..n)
        .map(|k| read_loop(world, &sections[k].profile.contours[chain[k]], courses[k].reversed))
        .collect();
    let radial = match (&read[..], start) {
        ([a, b], LoftAlignment::Radial) if points(a) == 0 && points(b) > 1 => Some(0),
        ([a, b], LoftAlignment::Radial) if points(b) == 0 && points(a) > 1 => Some(1),
        _ => None,
    }
    .map(|ring| RadialPair {
        ring,
        centre: sections[1 - ring].loop_centroids[chain[1 - ring]],
        tol: sections[0].tol + sections[1].tol,
    });
    let plan = if connections.is_empty() {
        let vertex = match start {
            LoftAlignment::Uniform(vertex) => vertex,
            LoftAlignment::Radial => None,
        };
        radial
            .and_then(|ring| ring.match_loops(world, [&read[0], &read[1]]))
            .unwrap_or_else(|| ChainPlan::closed(from_reference(world, sections, courses, chain, &read, vertex), None))
    } else {
        through_connections(world, sections, &read, connections, radial)?
    };
    long_enough(world, sections, &plan)?;
    Ok(plan)
}

/// Checks that every piece of `plan` that begins or ends at a split point is surely longer than the minimum size,
/// [`MIN_FEATURE_FACTOR`] times the tolerance of its section; a piece within the tolerance of it fails as one below
/// it.
///
/// # Errors
/// [`LoftError::PieceTooShort`] for the first section with such a piece.
///
/// # Cost
/// A length per piece at a split point.
fn long_enough(world: &World, sections: &[Section], plan: &ChainPlan) -> Result<(), LoftError> {
    for (k, pieces) in plan.sections.iter().enumerate() {
        let tol = sections[k].tol;
        for (i, p) in pieces.iter().enumerate() {
            // The piece after it, around a closed chain; the last piece of an open chain ends at its end, no split.
            let next = if plan.closed {
                Some(&pieces[(i + 1) % pieces.len()])
            } else {
                pieces.get(i + 1)
            };
            if p.start != Place::Split && next.is_none_or(|next| next.start != Place::Split) {
                continue;
            }
            match compare_with_tolerance(length_of(world, p), MIN_FEATURE_FACTOR * tol, tol) {
                Comparison::Less | Comparison::Within => return Err(LoftError::PieceTooShort(index(k))),
                Comparison::Greater => {}
            }
        }
    }
    Ok(())
}

/// The point where `p` ends, for a piece that is a whole edge as read: the vertex of its edge there.
///
/// # Parameters
/// - `world`: the world of the section.
/// - `p`: the piece.
///
/// # Preconditions
/// The edge of `p` is no ring: it ends at a vertex.
fn end_of(world: &World, p: &Piece) -> Vec3 {
    let (_, end) = world.edge(p.edge).data().vertices_along(p.direction);
    world
        .vertex(end.expect("an edge of an open chain ends at a vertex"))
        .point()
}

/// The open chain of a section cut at the points of the connections, read in one of its two directions.
///
/// Invariant: `places` has one entry per connection, the place of the piece that begins at its point, or the number
/// of the pieces for a point at the end of the chain; no two are equal. Established by [`cut_chain`].
struct OpenCut {
    /// The pieces from the start of the chain as read.
    pieces: Vec<Piece>,
    /// Per connection where its point lies.
    places: Vec<usize>,
}

impl OpenCut {
    /// The connections in the order of their points along the chain, each with whether its point lies at the start
    /// of the chain and whether at its end: what two sections must agree in for their connections not to cross.
    fn order(&self) -> Vec<(usize, bool, bool)> {
        let mut connections: Vec<usize> = (0..self.places.len()).collect();
        connections.sort_by_key(|&c| self.places[c]);
        connections
            .into_iter()
            .map(|c| (c, self.places[c] == 0, self.places[c] == self.pieces.len()))
            .collect()
    }

    /// The places where the arcs of the chain begin and end: its start, the points of the connections inside it in
    /// their order, its end.
    fn bounds(&self) -> Vec<usize> {
        let mut bounds = vec![0, self.pieces.len()];
        bounds.extend(self.places.iter().copied());
        bounds.sort_unstable();
        bounds.dedup();
        bounds
    }

    /// The points at the start and at the end of the chain.
    fn ends(&self, world: &World) -> [Vec3; 2] {
        let last = &self.pieces[self.pieces.len() - 1];
        [point_of(world, &self.pieces[0]), end_of(world, last)]
    }
}

/// The open chain of `steps` read forwards or, for `reversed`, from its other end, and cut at the points `cuts`
/// ([`cut_pieces`]): a piece begins at every point, except at one at the end of the chain.
///
/// # Returns
/// The point of the later of two points that lie at one point, within `tol`, or begin one piece, as the error.
///
/// # Preconditions
/// Every point lies on an edge of the chain, in the range of the edge.
///
/// # Cost
/// O(points²) for the coincidences, O(points · pieces) for the cuts.
fn cut_chain(world: &World, steps: &[Step], reversed: bool, cuts: &[SectionPoint], tol: f64) -> Result<OpenCut, Vec3> {
    let read = read_loop(world, steps, reversed);
    let at = apart(world, cuts, tol)?;
    let (mut pieces, places) = cut_pieces(world, &read, cuts, &at, tol, false);
    for (c, &place) in places.iter().enumerate() {
        if places[..c].contains(&place) {
            return Err(at[c]);
        }
        if let Some(piece) = pieces.get_mut(place) {
            piece.connection = Some(c);
        }
    }
    Ok(OpenCut { pieces, places })
}

/// The points `cuts` in space, checked to lie apart.
///
/// # Returns
/// The later of two points that lie at one point, within `tol`, as the error.
///
/// # Cost
/// O(points²).
fn apart(world: &World, cuts: &[SectionPoint], tol: f64) -> Result<Vec<Vec3>, Vec3> {
    let at: Vec<Vec3> = cuts.iter().map(|p| world.edge(p.edge).curve().eval(p.t)).collect();
    for (i, a) in at.iter().enumerate() {
        if at[..i].iter().any(|b| b.coincides(*a, tol)) {
            return Err(*a);
        }
    }
    Ok(at)
}

/// The pieces of the one chain of open sections matched across all sections. An open chain is an arc between two
/// connections every section has of its own, its ends:
///
/// 1. **Direction:** section 0 runs as its contour runs. Every further section runs in the admissible direction of
///    the least cost. A direction is admissible if the points of the connections lie along the chain in the order
///    they have in section 0, a point at the start of the chain there at its start and one at its end at its end
///    ([`OpenCut::order`]). The cost is the sum of the distances of its two ends from the matching ends of the section
///    before, each relative to the centroid of its section, across the course of the loft.
/// 2. **Arcs:** every chain is cut at the points of the connections ([`cut_chain`]), and the arcs between its ends and
///    those points are matched from section 0 on as the arcs of a loop between two connections are
///    ([`match_arcs`]).
///
/// # Parameters
/// - `world`: the world of the sections.
/// - `sections`: the sections in the order of the loft, each of one open contour.
/// - `courses`: the course of the loft through each section.
/// - `connections`: the connections of the loft and of its guides, each with a point per section on its contour.
///
/// # Errors
/// [`LoftError::ConnectionsCross`] for the first section in which two points of connections lie at one point, or in
/// which neither direction is admissible, at the point of the first connection that differs from section 0 as the
/// contour runs; [`LoftError::EndsAmbiguous`] for the first section whose two directions are admissible at the same
/// cost, within the sum of the tolerances of the section and the one before per end;
/// [`LoftError::PieceTooShort`] as for a closed chain ([`long_enough`]).
///
/// # Cost
/// Per section two cuts of its chain; per arc O(a · b) for a and b pieces of neighbouring sections.
fn match_open_chain(
    world: &World,
    sections: &[Section],
    courses: &[Course],
    connections: &[SheetConnection],
) -> Result<ChainPlan, LoftError> {
    let cross = |k: usize, at: Vec3| LoftError::ConnectionsCross { section: index(k), at };
    let cut = |k: usize, reversed: bool| {
        let points: Vec<SectionPoint> = connections.iter().map(|c| c.points[k]).collect();
        let steps = &sections[k].profile.contours[sections[k].outer];
        cut_chain(world, steps, reversed, &points, sections[k].tol).map_err(|at| cross(k, at))
    };
    let mut cuts = vec![cut(0, false)?];
    let order = cuts[0].order();
    for k in 1..sections.len() {
        let (forwards, backwards) = (cut(k, false)?, cut(k, true)?);
        let before = &cuts[k - 1];
        // The ends of a chain relative to the centroid of its section, across the course of this section.
        let d = courses[k].direction;
        let relative = |cut: &OpenCut, section: &Section| cut.ends(world).map(|end| across(end, section.centroid, d));
        let known = relative(before, &sections[k - 1]);
        let cost = |cut: &OpenCut| -> f64 {
            let ends = relative(cut, &sections[k]);
            ends.iter().zip(&known).map(|(a, b)| a.dist(*b)).sum()
        };
        let tol = known.len() as f64 * (sections[k - 1].tol + sections[k].tol);
        let chosen = match (forwards.order() == order, backwards.order() == order) {
            (true, false) => forwards,
            (false, true) => backwards,
            (true, true) => match compare_with_tolerance(cost(&forwards), cost(&backwards), tol) {
                Comparison::Less => forwards,
                Comparison::Greater => backwards,
                Comparison::Within => return Err(LoftError::EndsAmbiguous(index(k))),
            },
            (false, false) => {
                let here = forwards.order();
                let differs = (0..here.len())
                    .find(|&j| here[j] != order[j])
                    .expect("an order that is not that of section 0 differs from it somewhere");
                let p = connections[here[differs].0].points[k];
                return Err(cross(k, world.edge(p.edge).curve().eval(p.t)));
            }
        };
        cuts.push(chosen);
    }
    // Every chain has the bounds of section 0, by its order: as many arcs, none of them empty.
    let bounds: Vec<Vec<usize>> = cuts.iter().map(OpenCut::bounds).collect();
    let arcs = bounds[0].len() - 1;
    let matched = match_arcs(world, sections, arcs, |j, k| {
        cuts[k].pieces[bounds[k][j]..bounds[k][j + 1]].to_vec()
    });
    let end = cuts[0].pieces.len();
    let plan = ChainPlan {
        sections: matched,
        closed: false,
        anchor: None,
        end_connection: cuts[0].places.iter().position(|&place| place == end),
    };
    long_enough(world, sections, &plan)?;
    Ok(plan)
}

/// `arcs` arcs of the chains of all sections matched one by one: the arc `arc(j, k)` of section k against that of the
/// section before, from section 0 on, as open chains from their starts ([`in_order`]): in order where two have as
/// many pieces, else by the fractions of their arc length, as a poorer loop is matched against a richer one.
///
/// # Parameters
/// - `world`: the world of the sections.
/// - `sections`: the sections in the order of the loft.
/// - `arcs`: the number of the arcs of every section.
/// - `arc`: the pieces of arc j of section k, at least one.
///
/// # Returns
/// Per section the pieces of all its arcs in their order.
///
/// # Cost
/// Per arc O(a · b) for a and b pieces of neighbouring sections.
fn match_arcs(
    world: &World,
    sections: &[Section],
    arcs: usize,
    arc: impl Fn(usize, usize) -> Vec<Piece>,
) -> Vec<Vec<Piece>> {
    let n = sections.len();
    let mut matched: Vec<Vec<Piece>> = vec![Vec::new(); n];
    for j in 0..arcs {
        let mut of_arc: Vec<Option<Vec<Piece>>> = vec![None; n];
        of_arc[0] = Some(arc(j, 0));
        for k in 1..n {
            let ours = of_arc[k - 1].clone().expect("the arc of the section before is matched");
            let tol = sections[k - 1].tol + sections[k].tol;
            of_arc[k] = Some(in_order(world, &mut of_arc, &ours, arc(j, k), tol));
        }
        for (k, a) in of_arc.into_iter().enumerate() {
            matched[k].extend(a.expect("the arc of every section is matched"));
        }
    }
    matched
}

/// The pieces of the chain read as `read` matched from the reference ([`reference`]): the sections after it one by
/// one against the one before, then the sections before it one by one against the one after ([`match_neighbour`]).
///
/// # Parameters
/// - `world`: the world of the sheets.
/// - `sections`: the sections in the order of the loft.
/// - `courses`: the course of the loft through each section.
/// - `chain`: per section the place of the loop of the chain in its profile ([`match_loops`]).
/// - `read`: per section the pieces of the loop of the chain as read ([`read_loop`]).
/// - `start`: the start vertex of the loft for the outer chain, empty for the chains of holes.
///
/// # Cost
/// O(sections · m²) for m pieces.
fn from_reference(
    world: &World,
    sections: &[Section],
    courses: &[Course],
    chain: &[usize],
    read: &[Vec<Piece>],
    start: Option<VertexId>,
) -> Vec<Vec<Piece>> {
    let n = sections.len();
    let (reference, first) = reference(read, start);
    let mut matched: Vec<Option<Vec<Piece>>> = vec![None; n];
    matched[reference] = Some(first);
    let at = |k: usize| Neighbour {
        section: k,
        centroid: sections[k].loop_centroids[chain[k]],
        tol: sections[k].tol,
    };
    for k in reference + 1..n {
        match_neighbour(world, &mut matched, at(k - 1), at(k), &read[k], courses[k].direction);
    }
    for k in (0..reference).rev() {
        match_neighbour(world, &mut matched, at(k + 1), at(k), &read[k], courses[k].direction);
    }
    matched
        .into_iter()
        .map(|m| m.expect("every section is matched from the reference"))
        .collect()
}

/// The outer chain read as `read` matched through the connections `connections`: every loop cut at the
/// points of the connections, from the point of the first one ([`cut_at`]); then the arcs between the points of two
/// connections that follow each other around the loops, of all sections from section 0 on, matched as open chains
/// from their starts ([`match_arcs`]) or by radial direction ([`RadialPair`]). Connections take the place of the start and
/// of the rules that place it, so a connection changes the loft only on the arcs on both sides of it.
///
/// # Parameters
/// - `world`: the world of the sheets.
/// - `sections`: the sections in the order of the loft.
/// - `read`: per section the pieces of its outer loop as read ([`read_loop`]).
/// - `connections`: at least one connection, each with a point per section on its outer loop.
/// - `radial`: the circle and opposite corners to match between pins, when requested.
///
/// # Errors
/// [`LoftError::ConnectionsCross`] for the first section in which two points of connections lie at one point, within
/// its tolerance, or whose points lie in another order around its loop than in section 0; at the point they share, or
/// at that of the first connection out of order in the order of the section.
///
/// # Cost
/// O(points · pieces) per section for the cuts; per arc O(a · b) for a and b pieces of neighbouring sections.
fn through_connections(
    world: &World,
    sections: &[Section],
    read: &[Vec<Piece>],
    connections: &[SheetConnection],
    radial: Option<RadialPair>,
) -> Result<ChainPlan, LoftError> {
    let n = read.len();
    let rings = read.iter().all(|r| points(r) == 0);
    let mut cuts = Vec::with_capacity(n);
    let cross = |k: usize, at: Vec3| LoftError::ConnectionsCross { section: index(k), at };
    for k in 0..n {
        let points: Vec<SectionPoint> = connections.iter().map(|c| c.points[k]).collect();
        let cut = cut_at(world, &read[k], &points, sections[k].tol, rings).map_err(|at| cross(k, at))?;
        cuts.push(cut);
    }
    let order = |places: &[usize]| {
        let mut connections: Vec<usize> = (0..places.len()).collect();
        connections.sort_by_key(|&c| places[c]);
        connections
    };
    let around = order(&cuts[0].1);
    for (k, cut) in cuts.iter().enumerate().skip(1) {
        let here = order(&cut.1);
        if let Some(j) = (0..here.len()).find(|&j| here[j] != around[j]) {
            let p = connections[here[j]].points[k];
            return Err(cross(k, world.edge(p.edge).curve().eval(p.t)));
        }
    }
    if let Some(ring) = radial
        && let Some(matched) = ring.match_loops(world, [&cuts[0].0, &cuts[1].0])
    {
        return Ok(matched);
    }
    let pieces = match_arcs(world, sections, around.len(), |j, k| {
        let (pieces, places) = &cuts[k];
        let end = around.get(j + 1).map_or(pieces.len(), |&d| places[d]);
        pieces[places[around[j]]..end].to_vec()
    });
    Ok(ChainPlan::closed(pieces, None))
}

/// The loop read as `read` cut at the points `cuts`: its pieces with one beginning at every point, at the vertex
/// where a point lies on one within `tol`, at a split point inside the piece the point lies on otherwise; turned so
/// that the first piece begins at the first point. A ring that is not split is cut into as many arcs as there are
/// points ([`cut_ring`]). Returned with the place of the piece each point begins, in the order of `cuts`.
///
/// # Parameters
/// - `world`: the world of the sheet.
/// - `read`: the pieces of the loop as read ([`read_loop`]).
/// - `cuts`: at least one point, each on an edge of the loop.
/// - `tol`: the tolerance of the section.
/// - `rings`: every section of the chain is a ring that is not split.
///
/// # Returns
/// The point of the later of two points that lie at one point, within `tol`, or begin one piece, as two points within
/// `tol` of one vertex, as the error.
///
/// # Preconditions
/// Every point lies on an edge of the loop, in the range of the edge.
///
/// # Cost
/// O(points²) for the coincidences, O(points · pieces) for the cuts, one allocation per piece.
fn cut_at(
    world: &World,
    read: &[Piece],
    cuts: &[SectionPoint],
    tol: f64,
    rings: bool,
) -> Result<(Vec<Piece>, Vec<usize>), Vec3> {
    let at = apart(world, cuts, tol)?;
    let (mut pieces, mut places) = if points(read) == 0 {
        cut_ring(&read[0], cuts, rings)
    } else {
        cut_pieces(world, read, cuts, &at, tol, true)
    };
    for (i, place) in places.iter().enumerate() {
        if places[..i].contains(place) {
            return Err(at[i]);
        }
    }
    for (c, &place) in places.iter().enumerate() {
        pieces[place].connection = Some(c);
    }
    let first = places[0];
    pieces.rotate_left(first);
    let m = pieces.len();
    for place in &mut places {
        *place = (*place + m - first) % m;
    }
    Ok((pieces, places))
}

/// The ring `ring`, a piece that is not split, cut at the points `points` into as many arcs, each beginning at a split
/// point, in the direction the ring is read from where it begins; with the place of the arc each point begins. Where
/// every section is a ring and there is one point, the ring stays whole and begins there without a split, as rings are
/// matched without connections ([`ring_from`]): the side face stays closed around, without a side edge.
///
/// # Parameters
/// - `ring`: the one piece of a ring not split yet.
/// - `points`: at least one point on the edge of the ring, no two at one point.
/// - `rings`: every section of the chain is a ring that is not split.
///
/// # Cost
/// O(points · log points).
fn cut_ring(ring: &Piece, points: &[SectionPoint], rings: bool) -> (Vec<Piece>, Vec<usize>) {
    let start = if rings && points.len() == 1 {
        Place::Seam
    } else {
        Place::Split
    };
    let period = (ring.to - ring.from).abs();
    let sign = match ring.direction {
        Direction::Along => 1.0,
        Direction::Against => -1.0,
    };
    // How far each point lies from where the ring begins, in the direction it is read, in [0, period).
    let offsets: Vec<f64> = points
        .iter()
        .map(|p| {
            assert_eq!(
                p.edge, ring.edge,
                "a point of a connection lies on the edge of the ring"
            );
            representative_from(sign * (p.t - ring.from), 0.0, period)
        })
        .collect();
    let mut order: Vec<usize> = (0..points.len()).collect();
    order.sort_by(|&a, &b| {
        compare_exact(
            offsets[a],
            offsets[b],
            "offsets of distinct points of one ring along it, where it is read",
        )
    });
    let mut places = vec![0; points.len()];
    let arcs = order
        .iter()
        .enumerate()
        .map(|(i, &c)| {
            places[c] = i;
            let next = order.get(i + 1).map_or(offsets[order[0]] + period, |&d| offsets[d]);
            Piece {
                from: ring.from + sign * offsets[c],
                to: ring.from + sign * next,
                start,
                ..*ring
            }
        })
        .collect();
    (arcs, places)
}

/// The pieces of a chain with vertices read as `read`, cut at the points `points` (at `at` in space): a point within
/// `tol` of the vertex at the start or the end of the piece of its edge begins the piece there, any other one begins a
/// piece at a split point inside it; with the place of the piece each point begins. Around a loop (`closed`) the end
/// of the last piece is the start of the first; a point at the end of an open chain begins no piece, and its place is
/// the number of the pieces.
///
/// # Parameters
/// - `world`: the world of the section.
/// - `read`: the pieces of the chain as read, at least one with a vertex.
/// - `points`: the points, each on an edge of the chain, no two at one point.
/// - `at`: the points in space, in the order of `points`.
/// - `tol`: the tolerance of the section.
/// - `closed`: the chain is a loop.
///
/// # Cost
/// O(points · pieces).
fn cut_pieces(
    world: &World,
    read: &[Piece],
    points: &[SectionPoint],
    at: &[Vec3],
    tol: f64,
    closed: bool,
) -> (Vec<Piece>, Vec<usize>) {
    let m = read.len();
    // Per piece of the chain: whether a point lies at the vertex where it begins, and the points inside it. The
    // place after the last piece is the first one around a loop, and the end of an open chain.
    let mut at_start: Vec<Vec<usize>> = vec![Vec::new(); m + 1];
    let mut inside: Vec<Vec<usize>> = vec![Vec::new(); m];
    for (c, p) in points.iter().enumerate() {
        let i = read
            .iter()
            .position(|piece| piece.edge == p.edge)
            .expect("a point of a connection lies on an edge of the contour of its section");
        let (next, end) = match read.get(i + 1) {
            Some(next) => (i + 1, point_of(world, next)),
            None if closed => (0, point_of(world, &read[0])),
            None => (m, end_of(world, &read[i])),
        };
        if at[c].coincides(point_of(world, &read[i]), tol) {
            at_start[i].push(c);
        } else if at[c].coincides(end, tol) {
            at_start[next].push(c);
        } else {
            inside[i].push(c);
        }
    }
    let mut pieces = Vec::with_capacity(m + points.len());
    let mut places = vec![0; points.len()];
    for (i, piece) in read.iter().enumerate() {
        for &c in &at_start[i] {
            places[c] = pieces.len();
        }
        let sign = match piece.direction {
            Direction::Along => 1.0,
            Direction::Against => -1.0,
        };
        let mut cuts = inside[i].clone();
        cuts.sort_by(|&a, &b| {
            compare_exact(
                sign * points[a].t,
                sign * points[b].t,
                "parameters of distinct points of one edge, in the direction the loop runs along it",
            )
        });
        let mut from = (piece.from, piece.start);
        for &c in &cuts {
            pieces.push(Piece {
                from: from.0,
                to: points[c].t,
                start: from.1,
                ..*piece
            });
            places[c] = pieces.len();
            from = (points[c].t, Place::Split);
        }
        pieces.push(Piece {
            from: from.0,
            start: from.1,
            ..*piece
        });
    }
    for &c in &at_start[m] {
        places[c] = pieces.len();
    }
    (pieces, places)
}

/// A section of a chain as one side of a pair being matched.
///
/// Invariant: `centroid` is the centroid of the loop of the chain in the section `section`, `tol` its tolerance.
/// Established by [`match_chain`].
#[derive(Clone, Copy)]
struct Neighbour {
    /// The index of the section.
    section: usize,
    /// The centroid of its loop in the chain.
    centroid: Vec3,
    /// Its tolerance.
    tol: f64,
}

/// Matches the loop of the section `new`, read as `read`, against the matched section `known`, with `d` the course of
/// `new`:
/// - **Rings:** `known` a ring not split yet (all sections so far are rings): the ring of `new` from its point nearest
///   to the start of `known` ([`ring_from`]), the whole ring, affine in its parameter.
/// - **Ring against points:** `new` a ring, `known` with m points: m arcs of equal parameter length from the point of
///   the ring nearest to the start of `known` ([`split_ring`]); that point is matched to the point of `known` nearest
///   to it ([`nearest_in_space`]), the others in order.
/// - **Equal counts:** the read loop turned by the shift of the least sum of distances ([`least_shift`]).
/// - **Unequal counts:** the start of `known` paired with the nearest point of `new` ([`nearest_point`]), then by the
///   fractions of the arc length ([`by_fraction`]): every piece of the poorer loop split into as many equal parameter
///   parts as the richer one has pieces between the points matched to its ends. Where the poorer one is `known`, every
///   matched section is split alike, so that all keep the same pieces.
///
/// Two rings are not matched seam on seam: the second begins at its point nearest to the start of the first, so that
/// circles in planes that are not parallel and ellipses whose major axes point opposite ways do not twist. Where the
/// rings share an axis and their seams lie in one direction both agree. Against points, the split point nearest to the
/// start is matched to the point of `known` nearest to it, by distances in space, not always to the start.
///
/// # Parameters
/// - `world`: the world of the sheets.
/// - `matched`: per section its matched pieces, empty for a section not matched yet.
/// - `known`: the matched neighbour.
/// - `new`: the section to match.
/// - `read`: the pieces of the loop of `new` as read ([`read_loop`]).
/// - `d`: the course of the loft through `new`.
///
/// # Cost
/// O(m²) for equal counts, O(a · b) for a and b points otherwise, per matched section for a split of `known`.
fn match_neighbour(
    world: &World,
    matched: &mut [Option<Vec<Piece>>],
    known: Neighbour,
    new: Neighbour,
    read: &[Piece],
    d: Vec3,
) {
    let ours = matched[known.section]
        .clone()
        .expect("a section is matched against one matched before");
    let tol = known.tol + new.tol;
    let pieces = match (points(&ours), points(read)) {
        (0, 0) => vec![ring_from(world, &read[0], point_of(world, &ours[0]))],
        (0, _) => unreachable!("a chain with vertices is matched from a section with vertices"),
        (m, 0) => {
            let mut arcs = split_ring(world, &read[0], point_of(world, &ours[0]), m);
            let first = nearest_in_space(world, point_of(world, &arcs[0]), &ours, tol);
            arcs.rotate_right(first);
            arcs
        }
        (a, b) if a == b => {
            let mut turned = read.to_vec();
            turned.rotate_left(least_shift(
                world,
                (&ours, known.centroid),
                (read, new.centroid),
                d,
                tol,
            ));
            turned
        }
        _ => {
            let start = across(point_of(world, &ours[0]), known.centroid, d);
            let mut turned = read.to_vec();
            turned.rotate_left(nearest_point(world, start, (read, new.centroid), d, tol));
            in_order(world, matched, &ours, turned, tol)
        }
    };
    matched[new.section] = Some(pieces);
}

/// The pieces `new` matched to the matched pieces `ours`, both from a pair of starts matched to each other, in the
/// order of both: as they are where both have as many pieces; else by the fractions of the arc length from the starts
/// ([`by_fraction`]), every piece of the poorer one split into as many equal parameter parts as the richer one has
/// pieces between the points matched to its ends. Where `ours` is the poorer one, every section matched so far in
/// `matched` is split alike, so that all keep the same pieces. For whole loops and for the arcs between connections
/// alike: an arc ends where the next begins, at the fraction 1.
///
/// # Parameters
/// - `world`: the world of the sheets.
/// - `matched`: per section its matched pieces, empty for a section not matched yet; `ours` among them.
/// - `ours`: the matched pieces of the neighbour.
/// - `new`: the pieces to match, from the point matched to the start of `ours`.
/// - `tol`: the sum of the tolerances of both sections, a length.
///
/// # Preconditions
/// Both have at least one piece.
///
/// # Cost
/// O(a · b) for a and b pieces, per matched section a split of its pieces where `ours` is the poorer one.
fn in_order(
    world: &World,
    matched: &mut [Option<Vec<Piece>>],
    ours: &[Piece],
    new: Vec<Piece>,
    tol: f64,
) -> Vec<Piece> {
    match ours.len().cmp(&new.len()) {
        std::cmp::Ordering::Equal => new,
        std::cmp::Ordering::Less => {
            let counts = by_fraction(world, ours, &new, tol);
            for m in matched.iter_mut().flatten() {
                *m = refined(m, &counts);
            }
            new
        }
        std::cmp::Ordering::Greater => {
            let counts = by_fraction(world, &new, ours, tol);
            refined(&new, &counts)
        }
    }
}

/// The shift s for which point (s + i) of the loop `read` is matched to point i of the loop `ours`: the least sum of
/// the distances of matched points across `d`, each relative to the centroid of its loop. Sums within m times `tol` of
/// the least one are a tie (a symmetric profile), resolved by the order of the loop: the first such shift.
///
/// # Parameters
/// - `world`: the world of the sheets.
/// - `ours`: the pieces of the matched loop from its start, and the centroid of the loop.
/// - `read`: the pieces of the loop to match as read, and the centroid of the loop.
/// - `d`: the course of the loft, across which the distances are measured.
/// - `tol`: the sum of the tolerances of both sections.
///
/// # Preconditions
/// Both loops have the same number m ≥ 1 of points.
///
/// # Cost
/// O(m²) distances.
fn least_shift(world: &World, ours: (&[Piece], Vec3), read: (&[Piece], Vec3), d: Vec3, tol: f64) -> usize {
    let m = ours.0.len();
    let relative = |(pieces, centroid): (&[Piece], Vec3)| -> Vec<Vec3> {
        pieces.iter().map(|p| across(point_of(world, p), centroid, d)).collect()
    };
    let (a, b) = (relative(ours), relative(read));
    let sums: Vec<f64> = (0..m)
        .map(|s| (0..m).map(|i| b[(s + i) % m].dist(a[i])).sum())
        .collect();
    first_of_least(&sums, m as f64 * tol)
}

/// The place of the point of the loop `read` nearest to `target` across `d`, relative to the centroid of the loop;
/// within `tol` of the nearest the first in the order of the loop.
///
/// # Parameters
/// - `world`: the world of the sheets.
/// - `target`: the point to come nearest to, relative to the centroid of its own loop, across `d`.
/// - `read`: the pieces of the loop as read.
/// - `centroid`: the centroid of the loop.
/// - `d`: the course of the loft, across which the distances are measured.
/// - `tol`: the sum of the tolerances of both sections.
///
/// # Cost
/// O(points).
fn nearest_point(world: &World, target: Vec3, (read, centroid): (&[Piece], Vec3), d: Vec3, tol: f64) -> usize {
    let distances: Vec<f64> = read
        .iter()
        .map(|p| across(point_of(world, p), centroid, d).dist(target))
        .collect();
    first_of_least(&distances, tol)
}

/// The place of the point of the loop of `pieces` nearest to `target` in space; within `tol` of the nearest the first
/// in the order of the loop.
///
/// # Parameters
/// - `world`: the world of the sheets.
/// - `target`: the point to come nearest to.
/// - `pieces`: the pieces of the loop from its start.
/// - `tol`: the sum of the tolerances of both sections.
///
/// # Cost
/// O(points), one allocation.
fn nearest_in_space(world: &World, target: Vec3, pieces: &[Piece], tol: f64) -> usize {
    let distances: Vec<f64> = pieces.iter().map(|p| point_of(world, p).dist(target)).collect();
    first_of_least(&distances, tol)
}

/// The fractions of the arc length of the loop of `pieces` at the start of each piece, from the start of the first,
/// and the length of the loop.
///
/// # Parameters
/// - `world`: the world of the sheet.
/// - `pieces`: the pieces of the loop from its start.
fn fractions(world: &World, pieces: &[Piece]) -> (Vec<f64>, f64) {
    let lengths: Vec<f64> = pieces.iter().map(|p| length_of(world, p)).collect();
    let total: f64 = lengths.iter().sum();
    let mut at = 0.0;
    let fractions = lengths
        .iter()
        .map(|&l| {
            let f = at / total;
            at += l;
            f
        })
        .collect();
    (fractions, total)
}

/// Per piece of the poorer loop, the number of pieces of the richer loop that its ends enclose, with the starts of
/// both loops matched: every other point of the poorer one is matched to a point of the richer one, in the order of
/// both loops, two of them never to the same one nor to the start, so that the sum of the differences of their
/// fractions of the arc length from the start is least ([`least_ordered_assignment`]). Where every point of the poorer
/// loop has a nearest fraction of its own in that order, this is that nearest point; where two would fall to the same
/// point, the least sum decides between them. The least sum gives the nearest fraction wherever that decides, because
/// each of its terms is then least on its own.
///
/// # Parameters
/// - `world`: the world of the sheets.
/// - `poorer`: the pieces of the poorer loop from its start.
/// - `richer`: the pieces of the richer loop from the point matched to that start.
/// - `tol`: the sum of the tolerances of both sections, a length.
///
/// # Preconditions
/// The poorer loop has fewer points than the richer one, at least one.
///
/// # Cost
/// O(a · b) time and memory for a and b points, a length per piece.
fn by_fraction(world: &World, poorer: &[Piece], richer: &[Piece], tol: f64) -> Vec<usize> {
    let (f, _) = fractions(world, poorer);
    let (g, total) = fractions(world, richer);
    let b = g.len();
    let mut matched = vec![0];
    matched.extend(
        least_ordered_assignment(&f[1..], &g[1..], tol / total)
            .into_iter()
            .map(|j| j + 1),
    );
    matched.push(b);
    matched.windows(2).map(|w| w[1] - w[0]).collect()
}

/// The pieces with piece i split into `counts[i]` parts of equal parameter length.
///
/// # Parameters
/// - `pieces`: the pieces of a loop.
/// - `counts`: per piece the number of its parts, at least 1.
fn refined(pieces: &[Piece], counts: &[usize]) -> Vec<Piece> {
    pieces
        .iter()
        .zip(counts)
        .flat_map(|(p, &c)| split_piece(p, c))
        .collect()
}

/// The piece `p` in `parts` parts of equal parameter length, the first beginning where it begins, the others at split
/// points.
///
/// # Parameters
/// - `p`: the piece.
/// - `parts`: the number of parts, at least 1.
fn split_piece(p: &Piece, parts: usize) -> Vec<Piece> {
    let bounds: Vec<f64> = part_bounds(p.from, p.to, parts).collect();
    bounds
        .windows(2)
        .enumerate()
        .map(|(i, w)| Piece {
            from: w[0],
            to: w[1],
            start: if i == 0 { p.start } else { Place::Split },
            connection: if i == 0 { p.connection } else { None },
            ..*p
        })
        .collect()
}

/// A ring and an opposite loop with corners. The chain matching establishes the index of the ring
/// (0 or 1), the centroid of the opposite loop and the sum of the two section tolerances.
struct RadialPair {
    ring: usize,
    centre: Vec3,
    tol: f64,
}

impl RadialPair {
    /// Both loops run in reading order from their first connection if present. A connection in the
    /// interior of an Edge of the opposite loop requests a new split and uses the general matching.
    fn match_loops(&self, world: &World, loops: [&[Piece]; 2]) -> Option<ChainPlan> {
        let corners = loops[1 - self.ring];
        if corners.iter().any(|piece| piece.start == Place::Split) {
            return None;
        }
        let arcs = radial_arcs(world, corners, self.centre, loops[self.ring], self.tol)?;
        let mut matched = vec![arcs, corners.to_vec()];
        matched.swap(0, self.ring);
        Some(ChainPlan::closed(matched, Some(1 - self.ring)))
    }
}

/// Arcs of a circular ring in the directions of the corners about their centroid, projected into the circle
/// plane. Between consecutive connections scale the intervening angles to fit the pinned arc. A single
/// connection rotates the matching as a whole.
///
/// # Preconditions
/// The corners run around the opposite loop in reading order. Both loops start at the same connection if
/// there are any, with one arc in `ring` per connection in that order. Without connections the ring is whole.
///
/// # Returns
/// None for a noncircular ring, an unresolved direction, angles out of order or a split below minimum size.
///
/// # Cost
/// O(corners) time and storage, including the returned pieces.
fn radial_arcs(world: &World, corners: &[Piece], centre: Vec3, ring: &[Piece], tol: f64) -> Option<Vec<Piece>> {
    let Curve::Circle(circle) = world.edge(ring[0].edge).curve() else {
        return None;
    };
    let frame = circle.frame();
    let sign = match ring[0].direction {
        Direction::Along => 1.0,
        Direction::Against => -1.0,
    };
    let period = std::f64::consts::TAU;
    let first = point_of(world, &corners[0]) - centre;
    let origin = frame.local_vector(first).azimuth();
    let mut offsets = Vec::with_capacity(corners.len() + 1);
    let mut anchors = Vec::with_capacity(ring.len() + 1);
    for (i, p) in corners.iter().enumerate() {
        let local = frame.local_vector(point_of(world, p) - centre).xy();
        let lever = local.length();
        match compare_with_tolerance(lever, 0.0, tol) {
            Comparison::Greater => {}
            Comparison::Within | Comparison::Less => return None,
        }
        let angle = representative_from(sign * (local.azimuth() - origin), 0.0, period);
        offsets.push((
            angle,
            pm_numerics::larger_tolerance(pm_numerics::ANGULAR_RESOLUTION, tol / lever),
        ));
        if i == 0 || p.connection.is_some() {
            anchors.push(i);
        }
    }
    offsets.push((period, offsets[0].1));
    anchors.push(corners.len());
    for adjacent in offsets.windows(2) {
        let [(a, ta), (b, tb)] = [adjacent[0], adjacent[1]];
        match compare_with_tolerance(b, a, ta + tb) {
            Comparison::Greater => {}
            Comparison::Within | Comparison::Less => return None,
        }
    }
    assert_eq!(
        anchors.len(),
        ring.len() + 1,
        "the ring has one arc per interval between connections"
    );
    let mut pieces = Vec::with_capacity(corners.len());
    for (arc, bounds) in ring.iter().zip(anchors.windows(2)) {
        let mut piece = *arc;
        if arc.start == Place::Seam {
            piece = ring_from(world, arc, frame.origin() + first);
            piece.start = Place::Split;
        }
        let (lo, hi) = (bounds[0], bounds[1]);
        let span = offsets[hi].0 - offsets[lo].0;
        let mut from = piece.from;
        for i in lo..hi {
            let to = if i + 1 == hi {
                piece.to
            } else {
                let fraction = (offsets[i + 1].0 - offsets[lo].0) / span;
                piece.from + (piece.to - piece.from) * fraction
            };
            let length = sign * (to - from) * circle.radius();
            match compare_with_tolerance(length, MIN_FEATURE_FACTOR * tol, tol) {
                Comparison::Greater => {}
                Comparison::Less | Comparison::Within => return None,
            }
            pieces.push(Piece {
                from,
                to,
                connection: corners[i].connection,
                ..piece
            });
            from = to;
        }
    }
    Some(pieces)
}

/// The ring `ring` as one piece from its point nearest to `toward` ([`GeometricAlgorithmsCurve::project`]; on a circle
/// in the direction of `toward` about its centre) once around, in the direction the ring is read, beginning at no
/// vertex.
///
/// # Parameters
/// - `world`: the world of the sheet.
/// - `ring`: the one piece of a ring not split yet.
/// - `toward`: the start of the matched neighbour.
fn ring_from(world: &World, ring: &Piece, toward: Vec3) -> Piece {
    let edge = world.edge(ring.edge);
    let (t, _) = edge.curve().project(toward, edge.t0(), edge.t1());
    Piece {
        from: t,
        to: t + (ring.to - ring.from),
        start: Place::Seam,
        ..*ring
    }
}

/// The ring `ring` in `m` arcs of equal parameter length, the first beginning at the point of the ring nearest to
/// `toward` ([`ring_from`]), all at split points, in the direction the ring is read.
///
/// # Parameters
/// - `world`: the world of the sheet.
/// - `ring`: the one piece of a ring not split yet.
/// - `toward`: the start of the matched neighbour.
/// - `m`: the number of arcs, the points of the neighbour.
fn split_ring(world: &World, ring: &Piece, toward: Vec3, m: usize) -> Vec<Piece> {
    split_piece(&ring_from(world, ring, toward), m)
        .into_iter()
        .map(|p| Piece {
            start: Place::Split,
            ..p
        })
        .collect()
}

/// Splits the edges of the sections at the split points of `plans` (per chain, per section, its pieces) and returns
/// the matched chains: a vertex at every split point, on the curve of its edge with the tolerance of the edge, the
/// edges split there ([`OperationsWorld::split_edges`]); then per piece the edge of the section that begins at the
/// vertex of its start in its direction, and for an open chain the side edge through the ends of its last pieces.
///
/// # Parameters
/// - `world`: the world of the sheets.
/// - `plans`: per chain, per section, its matched pieces ([`match_chain`]).
///
/// # Cost
/// A vertex and a `split_edge` per split point; O(pieces · pieces of an edge) for finding the edges.
fn split(world: &mut World, plans: &[ChainPlan]) -> Vec<MatchedLoop> {
    let mut splits = Vec::new();
    let mut starts: Vec<Vec<Vec<Option<VertexId>>>> = Vec::with_capacity(plans.len());
    for plan in plans {
        let mut of_plan = Vec::with_capacity(plan.sections.len());
        for pieces in &plan.sections {
            let mut of_section = Vec::with_capacity(pieces.len());
            for p in pieces {
                let vertex = match p.start {
                    Place::Vertex(v) => Some(v),
                    Place::Seam => None,
                    Place::Split => {
                        let edge = world.edge(p.edge);
                        let (point, tol) = (edge.curve().eval(p.from), edge.tol());
                        let v = world.add_vertex(point, tol, None);
                        splits.push(EdgeSplit {
                            edge: p.edge,
                            t: p.from,
                            vertex: v,
                        });
                        Some(v)
                    }
                };
                of_section.push(vertex);
            }
            of_plan.push(of_section);
        }
        starts.push(of_plan);
    }
    let split_into: BTreeMap<EdgeId, Vec<EdgeId>> = world
        .split_edges(&splits)
        .into_iter()
        .map(|s| (s.edge, s.pieces))
        .collect();
    plans
        .iter()
        .zip(&starts)
        .map(|(plan, starts)| {
            let n = plan.sections.len();
            let m = plan.sections[0].len();
            let pieces: Vec<Vec<MatchedPiece>> = (0..m)
                .map(|i| {
                    (0..n)
                        .map(|k| {
                            let p = &plan.sections[k][i];
                            let edge = match starts[k][i] {
                                None => p.edge,
                                Some(v) => split_into
                                    .get(&p.edge)
                                    .map_or(&[p.edge][..], |pieces| &pieces[..])
                                    .iter()
                                    .copied()
                                    .find(|&e| world.edge(e).data().vertices_along(p.direction).0 == Some(v))
                                    .expect("a piece begins at the vertex of its start, which the split put there"),
                            };
                            let e = world.edge(edge);
                            // A ring not split keeps the period from where it is matched to begin.
                            let range = match p.start {
                                Place::Seam => (p.from, p.to),
                                Place::Vertex(_) | Place::Split => p.direction.ordered(e.t0(), e.t1()),
                            };
                            MatchedPiece {
                                edge,
                                direction: p.direction,
                                range,
                            }
                        })
                        .collect()
                })
                .collect();
            let mut rails: Vec<Vec<VertexId>> = if starts.iter().all(|s| s.iter().all(Option::is_some)) {
                (0..m)
                    .map(|i| {
                        (0..n)
                            .map(|k| starts[k][i].expect("every piece of a chain with vertices begins at one"))
                            .collect()
                    })
                    .collect()
            } else {
                Vec::new()
            };
            let mut connections: Vec<Option<usize>> = plan.sections[0].iter().map(|p| p.connection).collect();
            if !plan.closed {
                // The side edge through the ends of the last pieces, and what runs through them.
                let ends = pieces[m - 1].iter().map(|last| {
                    let (_, end) = world.edge(last.edge).data().vertices_along(last.direction);
                    end.expect("the last piece of an open chain ends at a vertex")
                });
                rails.push(ends.collect());
                connections.push(plan.end_connection);
            }
            MatchedLoop {
                pieces,
                rails,
                connections,
                closed: plan.closed,
            }
        })
        .collect()
}

mod build;

pub(crate) use build::{loft, loft_surface};

#[cfg(test)]
mod curve_tests;
#[cfg(test)]
mod edge_tests;
#[cfg(test)]
pub(crate) mod operation_tests;
#[cfg(test)]
pub(crate) mod tests;
