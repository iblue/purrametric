//! Phase C of the blend in general: the sheet of phase B sewn into the body.
//!
//! The sheet becomes a body of its own, of kind sheet ([`SheetBody`]): its regions are faces with their own vertices
//! and edges, paired with the edges of the same curves on the side of the body, and joined to the body after the
//! choice along the retained Lanes ([`CopyJoin`]). The side of the body keeps an edge
//! for every curve of the sheet among its own edges, on which the sewing finds its points and imprints the supports.
//!
//! - **C1 Rim:** the corners and curves of the sheet become vertices and edges among those of the body; edges of the
//!   body are split at the corners on them. The sheet body gets a copy of each edge of a curve that bounds a piece,
//!   between twins of its vertices, and a face per piece on them: a valid sheet before anything is asked of it.
//! - **C2 Cuts:** first the events, every question once: the edges of the body and the curves of the sheet against
//!   the pieces. Then every piece against every face of the body near it but the faces it passes and the supports of
//!   its neighbours at its joints, and against every other piece near it but the other piece of its mitre
//!   (`super::cap`), whose cut is the mitre: a cut runs through an event of the two (a corner of the sheet on the face,
//!   an edge of the face that pierces the piece, a rim of the piece that meets the surface of the face, a curve of the
//!   sheet on that surface that meets the piece; for two pieces the rims of each on the other)
//!   and is traced from there inside the piece ([`super::trace::TracedPiece::traced_band`]), beyond the face only
//!   where it may grow up to the sheet, which a trial imprint of the supports tells before the cuts. A pair without
//!   an event has no cut, but for two with a known cause: a face that stands in the strip is cut where a line on it
//!   from its foot meets the piece ([`strip_starts`]), and two pieces whose strips lie over each other where a cross
//!   section of one meets the other ([`overlap_starts`]). Nothing is searched. Of each branch the parts inside the
//!   piece (and inside the other piece) stay. At every event of a curve on a piece, the side of the curve in the wedge
//!   of that piece is no rim. The sheet touches the surface of each support along its contact curve and meets every
//!   face elsewhere as any face: an event of a face on the surface of a support ([`super::is_on_a_support`]), the
//!   support itself too, is no event where it lies at that contact curve, at its place on the surface; where one lies
//!   away from it, the face is cut with the contact curves on its surface handed over as known branches. A cap edge
//!   of phase B is the cut of its piece with the face that caps it, known:
//!   a corner at its end is no event of that pair, and the cap edge itself is a rim of the piece, asked against the
//!   other faces as any rim.
//! - **C3 Groups:** all points of the table and the vertices of the body near them grouped once; the twins of the
//!   vertices of a group merged as the vertices are.
//! - **C4 Imprint:** edges split at the groups on them, on both sides alike, every support imprinted with its contact
//!   curves and the cap edges on it (at a mitre, the cut of the larger blend with the other support of the smaller),
//!   the strips reached from the blended Edges and the Lanes replaced along the rim. The strips on the two sides of a
//!   chain must not meet in a rim nobody chose (`super::second_rim`).
//! - **C5 Wall sections:** the openings in all affected Loops are fixed against the same split Body. A retained
//!   section follows the oriented cuts and continuations over their common Vertices. The resulting Lanes replace the
//!   openings together. The lost Faces are the strips, the consumed Faces and what hangs only on them.
//! - **C6 Attachment:** split the Faces of the sheet at their cuts before C5, then attach the resulting regions
//!   where each Edge and its counterparts together carry a Lane in each direction. Regions with free rims go.
//!   Remove lost Faces, bind the remaining Lane pairs and assign the end Faces to their walls.
//! - **C7 Assembly:** join exactly the pairs of the [`Boundary`] and move the sheet into the Body.
//!   Neighbouring regions of one piece become one Face. Retire bare Edges and mark tangential Edges smooth.
//!   Close empty Faces and check the remaining cuts on the surviving regions.
//!
//! The chords of a piece divide its Face before the closed cuts are imprinted.
//! Continued walls exchange at common Vertices beyond their original rims.
//! A cut on an Edge of the Body can have several coincident copies. Only a
//! net whose intersections are Vertices is a valid imprint. For open cuts,
//! find the components incident to distinct Vertices of a rim before
//! constructing a chord. The partition still depends on the cut order.
//!
//! A piece before C6 is the band of its blend between its contact and cross curves; whether a point lies in it or on
//! its rim follows from its place on the blend ([`super::trace::TracedPiece::locate`]). Splitting a piece in C6 takes
//! paths of cuts from its rim to its rim and rings of cuts inside it; a cut that ends inside a piece without reaching
//! its rim (a touching point) splits nothing. The continuations of edges at the ends of chains (from phase B) are
//! imprinted with the contact curves and join the paths of the faces beyond them. The continuations of the edges of a
//! face that grows behind an overflowed edge of the opposite convexity, beyond its vertices in the strip (from phase B
//! as well, ending inside a piece, [`Traced::inner`]), join the paths of both faces of their edges. Other edges of the
//! body that end in a strip are not extended up to the sheet (the edges between the walls of a boss in the strip): such
//! a face finds no anchor and fails with [`BlendError::Unclosed`]. The end faces of the sheet (after the blends, where
//! a blend ends at its cross section) are not cut: every rim of theirs is a curve of the sheet or an edge of the body.
//! Their rims on the supports end the strips of the blends they close, and an end face that a face of the body grows
//! over is merged into that face in C7.

mod continued;
mod trim;
mod wall;

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::PI;
use std::sync::Arc;

#[cfg(any(test, feature = "verify-special-cases"))]
use pm_errors::{Bug, BugKind};
use pm_face_algorithms::prelude::*;
use pm_face_algorithms::{Containment, Containment3, FaceExtent, settle_uncertain};
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{
    BranchEnds, BranchGuess, Contact, CurveSurfaceIntersection, CurveSurfacePoint, CurveSurfaceSection, DistanceCheck,
    Hints, IntersectionBranch, IntersectionError, Origin, PointKind, SearchRegion, SurfaceIntersection,
};
use pm_geometry::{
    Carrier, Curve, CurveContinuation, CurveEval, Line2, PCurve, PCurveEval, Surface, SurfaceCurve, SurfaceEval, unroll,
};
use pm_naming::Name;
use pm_numerics::{
    Box2, Box3, Comparison, LINEAR_RESOLUTION, MAX_LOCAL_TOL, MIN_FEATURE_FACTOR, Placement, Range, Vec2, Vec3,
    classify, compare_exact, compare_parameters, compare_with_tolerance, consecutive_stops, exceeds_local_tolerance,
    floored_tolerance, larger_exact, larger_tolerance, largest_tolerance, same_parameter, smaller_exact,
};
use pm_oriented_geometry::PlannedFace;
use pm_oriented_geometry::prelude::*;
use pm_topology::{
    BlendKind, BlendSide, BodyId, BodyKind, Direction, EdgeId, EdgeRef, FaceId, FaceRef, Facing, LaneId, LaneSpec,
    LoopReroute, LoopSpec, VertexId, World,
};
use pm_trace::{Module, map_slots_until};

use super::definition::{Chain, works_at};
use super::sheet::{AcrossTheData, CornerOn, RimUses, Sheet, SheetCurve, SheetCurveKind, inside};
use super::sheet_body::{Collapses, SheetBody};
use super::trace::{
    EndAttachment, PieceEnd, PiecePlace, PieceRim, Traced, TracedPiece, ball_crosses, growing_band, in_strip,
    mitre_ends,
};
use super::{BlendCell, BlendError, BlendUnsupported, SewPartner, is_on_a_support_by, second_rim};
use crate::OperationsWorld;
use crate::arrangement::join::CopyJoin;
use crate::imprint::{
    EdgePieces, EdgeSplit, FreeNet, GroupError, GroupMember, ImprintEdge, NoRing, PointGroups, split_edges,
    try_imprint_face,
};

/// A point of the table of sewing: a corner of the sheet or a point found in C2.
#[derive(Clone, Copy, Debug)]
struct SewPoint {
    position: Vec3,
    tol: f64,
    /// The vertex of the point: of a corner from C1, of the others from C3.
    vertex: Option<VertexId>,
    /// The edge (of the body or a curve of the sheet) in whose interior the point lies, with its parameter there.
    on_edge: Option<(EdgeId, f64)>,
    /// Whether the point is a hint of the cuts through it. Not a hit on the rim of a piece
    /// ([`PiecePlace::OnRim`]): its place is that of the curve of the rim there, whose corner or event is a hint of
    /// the same cuts already; the point stays in the table, and C3 groups it with that corner or event.
    hint: bool,
}

/// The faces of the body on the surfaces of the supports of a piece ([`super::is_on_a_support`]), each with the sides
/// of the piece on whose supports' surfaces it lies: the sheet touches such a face along the contact curve of such a
/// side and meets it elsewhere as any face ([`at_its_contact`]).
type OnSupports = BTreeMap<FaceId, [bool; 2]>;

/// The fixed bounds and rim of a traced piece throughout the searches of C2. Established in sheet order by
/// [`Traced::sewing_bands`]. The space box covers the parameter region including its margin.
struct SewingBand {
    region: Box2,
    space: Box3,
    curves: BTreeSet<usize>,
    crosses: BTreeSet<usize>,
}

impl Traced {
    /// The bands of the blend pieces, indexed like [`Traced::pieces`]. The cross curves are the subset of the
    /// curves of the rim at which a piece joins another in its chain.
    ///
    /// # Cost
    /// One band and one surface box per piece, two sets per rim. Space linear in pieces and rim uses.
    fn sewing_bands(&self) -> Vec<SewingBand> {
        self.pieces
            .iter()
            .enumerate()
            .map(|(i, piece)| {
                let region = piece.band();
                SewingBand {
                    region,
                    space: piece.blended.surface.bounding_box(region),
                    curves: self.sheet.pieces[i].loops.iter().flatten().map(|u| u.curve).collect(),
                    crosses: self.sheet.cross_curves(i),
                }
            })
            .collect()
    }
}

/// With what a piece is cut.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum SewOther {
    /// A face of the body: one on the surface of no support of the piece, or one on such a surface (the support
    /// itself too) that the sheet meets away from its contact curve.
    Face(FaceId),
    /// Another piece.
    Piece(usize),
}

/// A cut of a piece of the sheet.
#[derive(Clone, Debug)]
struct SewCut {
    piece: usize,
    other: SewOther,
    curve: Curve,
    on_piece: PCurve,
    on_other: PCurve,
    /// The surfaces of the piece and of the other, on which `on_piece` and `on_other` lie.
    surfaces: [Surface; 2],
    t0: f64,
    t1: f64,
    /// The points at its ends, empty for a closed cut.
    ends: Option<[usize; 2]>,
    deviation: f64,
    /// Its edge on the side of the other (on the face, or on the other piece), once it is one: every cut with a face
    /// (C5 paths along it), a cut between pieces where it splits a piece.
    edge: Option<EdgeId>,
    /// Its edge on its piece, where it splits it; the edge of the sheet paired with `edge`.
    own: Option<EdgeId>,
}

/// The section covering the whole Curve on a blend Surface within tolerance. A section known
/// by construction or on an analytic Surface needs no special handling in the sewing.
///
/// # Cost
/// O(sections).
fn whole_section_within<'a>(
    x: &'a CurveSurfaceIntersection,
    (t0, t1): (f64, f64),
    surface: &Surface,
) -> Option<&'a CurveSurfaceSection> {
    if !matches!(surface, Surface::Blend(_)) {
        return None;
    }
    x.sections
        .iter()
        .find(|s| matches!(s.origin, Origin::Within(_)) && same_parameter(s.t0, t0) && same_parameter(s.t1, t1))
}

/// Verify both incident PCurves over one complete boundary interval. The bound carried
/// by the new Edge includes the branch deviation and both measured deviations.
/// Reject deviations above the local limit and intervals without a proven bound.
fn verified_tolerance(
    curve: &Curve,
    range: (f64, f64),
    deviation: f64,
    lanes: [(SewPartner, &Surface, &PCurve); 2],
) -> Result<f64, BlendError> {
    let mut tolerance = floored_tolerance(deviation);
    if exceeds_local_tolerance(tolerance) {
        return Err(BlendError::ToleranceExceeded(
            curve.eval((range.0 + range.1) / 2.0),
            tolerance,
        ));
    }
    for (partner, surface, pcurve) in lanes {
        tolerance = partner.verify(curve, surface, pcurve, range, Range::new(tolerance, MAX_LOCAL_TOL))?;
    }
    Ok(tolerance)
}

impl SewCut {
    /// This interval could not be attached to a wall. The missing end comes first.
    fn unclosed(&self, face: FaceId, end: usize) -> BlendError {
        let parameters = [self.t0, self.t1];
        let ends = [end, 1 - end].map(|i| self.curve.eval(parameters[i]));
        BlendError::Unclosed(face, Some(Box::new(ends)))
    }

    /// The tolerance of the cut as an Edge. Include the branch deviation and the measured
    /// deviations of both PCurves, then check the whole interval at that tolerance.
    ///
    /// # Preconditions
    /// The cut is between participants of this sheet and body.
    ///
    /// # Errors
    /// [`BlendError::ToleranceExceeded`] if the measured tolerance exceeds the local limit.
    /// [`BlendError::UnverifiedBoundary`] if either PCurve fails the interval check.
    ///
    /// # Cost
    /// One interval verification per side.
    fn tolerance(&self, sheet: &Sheet) -> Result<f64, BlendError> {
        let piece = |i: usize| SewPartner::Sheet(sheet.pieces[i].cell);
        let other = match self.other {
            SewOther::Piece(j) => piece(j),
            SewOther::Face(f) => SewPartner::Face(f),
        };
        verified_tolerance(
            &self.curve,
            (self.t0, self.t1),
            self.deviation,
            [
                (piece(self.piece), &self.surfaces[0], &self.on_piece),
                (other, &self.surfaces[1], &self.on_other),
            ],
        )
    }

    /// True if the intersection `x` of the cut with `surface` measured the cut lying on it over its whole range
    /// ([`whole_section_within`]).
    ///
    /// # Cost
    /// O(sections).
    fn lies_wholly_within(&self, x: &CurveSurfaceIntersection, surface: &Surface) -> bool {
        whole_section_within(x, (self.t0, self.t1), surface).is_some()
    }

    /// The surfaces the cut lies on by its construction, the piece and the other, with its curves in their parameter
    /// planes: what a question of the cut against one of them knows of it
    /// ([`GeometricAlgorithmsCurve::intersect_surface_knowing`]).
    ///
    /// # Cost
    /// Two clones of a curve in the parameter plane.
    fn carriers(&self) -> [Carrier<'_>; 2] {
        [
            Carrier {
                surface: &self.surfaces[0],
                pcurve: self.on_piece.clone(),
            },
            Carrier {
                surface: &self.surfaces[1],
                pcurve: self.on_other.clone(),
            },
        ]
    }

    /// The point at the end of this cut that the hit `hit` of it on `surface` (over the range `uv`) is one touch with,
    /// if any: the hit only touches, and from it to that end the cut stays within its tolerance of the surface. Such a
    /// hit has no place of its own: the end is the place the construction knows.
    ///
    /// # Cost
    /// Up to four projections onto `surface`, only for a tangential hit.
    fn end_of_touch(&self, hit: &CurveSurfacePoint, surface: &Surface, uv: Box2) -> Option<usize> {
        if hit.contact != Contact::Tangential {
            return None;
        }
        self.end_within_tolerance_from(hit.t, surface, uv)
    }

    /// The point at the end of this cut up to which, from its parameter `t`, the cut stays within its tolerance of
    /// `surface` (over the range `uv`), if any: at that end and halfway to it. The measure of [`SewCut::end_of_touch`],
    /// whatever the hit at `t` is called.
    ///
    /// # Cost
    /// Up to four projections onto `surface`.
    fn end_within_tolerance_from(&self, t: f64, surface: &Surface, uv: Box2) -> Option<usize> {
        let [start, end] = self.ends?;
        let on_surface =
            |at: f64| classify(surface.project(self.curve.eval(at), uv).1, self.deviation) == Comparison::Within;
        [(self.t0, start), (self.t1, end)]
            .into_iter()
            .find(|&(at, _)| on_surface(at) && on_surface((at + t) / 2.0))
            .map(|(_, point)| point)
    }

    /// The point at the end of this cut from which the cut runs along `curve` (over the range `range`) up to its
    /// parameter `t`, if any: over that whole stretch it stays within `tol` of the curve. Where the two leave their
    /// common end along each other, they are told apart only beyond this stretch: a crossing found on it can lie
    /// anywhere on it, and is one place with that end.
    ///
    /// # Cost
    /// Per end one measurement of the largest distance over the stretch
    /// ([`GeometricAlgorithmsCurve::max_distance_to_piece`]), which stops at the first point off the curve.
    fn end_along(&self, t: f64, curve: &Curve, range: (f64, f64), tol: f64) -> Option<usize> {
        let [start, end] = self.ends?;
        [(start, self.t0, t), (end, t, self.t1)]
            .into_iter()
            .find(|&(_, from, to)| {
                let farthest = self.curve.max_distance_to_piece(curve, from, to, range.0, range.1, tol);
                matches!(farthest, DistanceCheck::Within(_))
            })
            .map(|(point, ..)| point)
    }
}

/// What the rerouting of the crossing faces (C5) reads.
#[derive(Clone, Copy)]
struct RerouteTables<'a> {
    /// What phase B traced.
    traced: &'a Traced,
    /// Body Lanes replaced by an end Face along a rim on an existing Edge, after splitting.
    replaced: &'a BTreeSet<LaneId>,
    /// The edges of the strips, before any of them goes.
    strip_edges: &'a BTreeSet<EdgeId>,
    /// The vertices of the points of the table.
    sheet_vertices: &'a BTreeSet<VertexId>,
    /// The edges of the curves of the sheet.
    sheet_edges: &'a BTreeSet<EdgeId>,
    /// Regions with an unpaired temporary rim. None of their Lanes can bound a wall.
    excluded: &'a BTreeSet<FaceId>,
    /// The edges that exist before C5 and join the paths of the faces they lie on.
    links: &'a [Link],
    /// The face of the body before C4 that every piece of an imprinted support comes from.
    origin: &'a BTreeMap<FaceId, FaceId>,
    /// The ranges of the blended edges of the pieces before anything is split.
    edge_ranges: &'a [(f64, f64)],
    /// The edges that stay as links ([`rim_links`]).
    rim_links: &'a BTreeSet<EdgeId>,
    /// The edges that a link replaces ([`edges_under_links`]): both their faces take a path instead.
    under_links: &'a BTreeSet<EdgeId>,
    /// Per face that grows along such an edge the vertices where it begins.
    rim_anchors: &'a BTreeMap<FaceId, BTreeSet<VertexId>>,
}

/// An edge that exists before C5 and is a link of the path of a face that grows along it: the continuation of an edge
/// of the body beyond its vertex up to the sheet, on the face beyond the edge (the anchor `Beyond`), or a piece of a
/// contact curve beyond its support (`Off`), on that support.
#[derive(Clone, Debug)]
struct Link {
    /// The face whose path it joins, as it was before C4.
    face: FaceId,
    /// The edge.
    edge: EdgeId,
    /// Its curve on that face, defined beyond the face.
    pcurve: PCurve,
    /// The piece whose cap edge it is, the cut of that piece with the face known from phase B; empty for the other
    /// links.
    piece: Option<usize>,
    /// The required wall use opposite the one on the traced band. A wall seam has no band.
    direction: Option<Direction>,
    /// Where the link continues an edge of the face (an edge that grows along it), the side of a blend that the lane
    /// of that edge in the face records ([`pm_topology::BlendSide`]): the lane of the face along the link is the growth
    /// of that lane, and a contact curve of a blend face grown along its continuation is one contact curve still.
    /// Empty for the other links.
    side: Option<BlendSide>,
}

impl Link {
    /// One use of a wall seam. Its opposite use belongs to the other wall.
    fn seam(face: FaceId, edge: EdgeId, pcurve: PCurve, direction: Option<Direction>) -> Self {
        Self {
            face,
            edge,
            pcurve,
            piece: None,
            direction,
            side: None,
        }
    }
}

/// A region after splitting the piece. Its Face in the sheet carries the complete
/// oriented boundary from the split until attachment. Wall edits affect only the Body.
#[derive(Clone, Copy, Debug)]
struct Region {
    piece: usize,
    face: FaceId,
}

/// What sewing a sheet into the body did, for the rounds that follow: the new faces and how the edges and faces of
/// the body before the sewing were split.
pub(super) struct Sewn {
    /// The new faces, in the order of the pieces.
    pub faces: Vec<FaceId>,
    /// The flat end Faces among them that stand in front of a wall, each with the failure that names it
    /// ([`super::trace::EndFace::refusal`]).
    pub wrong_ends: Vec<(FaceId, BlendError)>,
    /// The Edge of a band with a row beyond it that lies under one of the new Faces and finds no proof, if there is one
    /// ([`keep_proven_rows`]).
    pub unproven: Option<EdgeId>,
    /// Every split of an edge, in the order the splits happened ([`pieces_of`] follows them); an edge none of whose
    /// pieces is left was lost with a strip or in the wedge.
    pub splits: Vec<EdgePieces>,
    /// Per support the pieces its imprint split it into, the first with its ID; the strips among them are gone.
    pub supports: BTreeMap<FaceId, Vec<FaceId>>,
}

/// The complete attachment on the provisional split topology. Established
/// by [`boundary`]. Each region has its final owner, each internal copy its
/// ordered Lanes and each exposed rim its one directed Lane. The exclusive
/// borrow keeps their Vertices, Curves, PCurves and tolerances alive and
/// unchanged until [`Boundary::sew`] consumes them.
pub(super) struct Boundary<'a> {
    /// The original solid only for support checks that need the surviving trims.
    material: Option<Material>,
    world: &'a mut World,
    traced: &'a Traced,
    body: BodyId,
    shells: usize,
    sheet_body: SheetBody,
    joins: BTreeMap<EdgeId, CopyJoin>,
    faces: Vec<(usize, FaceId)>,
    grown: Vec<(FaceId, FaceId)>,
    created: Vec<EdgeId>,
    sheet_vertices: BTreeSet<VertexId>,
    curve_edges: CurveEdges,
    split_pieces: Vec<EdgePieces>,
    origin: BTreeMap<FaceId, FaceId>,
    support_pieces: BTreeMap<FaceId, Vec<FaceId>>,
    cuts: Vec<SewCut>,
    on_paths: BTreeSet<EdgeId>,
}

/// Construct the oriented boundary on the split Body and sheet. No Edge of
/// either participant is joined to its counterpart during construction.
///
/// The first step of C6, every cut an edge and every piece split at its cuts into regions (the faces of the sheet
/// body), runs before C5, and C6 chooses among the regions after it. C5 changes the world: a strip beside a path goes
/// at once, and the replaced lanes are removed, each edge left without lanes with them. After C5 the topology is read
/// once: a region whose edge has lost its counterpart in C5 borders nothing, like a free curve, and goes in C6. Which
/// cuts bound the lost faces (`spread_lost`) is whether a cut lies on a path of C5.
///
/// # Preconditions
/// `traced` comes from phase B for `chains` on this world, unchanged since; `names` has one name per piece.
///
/// # Errors
/// [`BlendError::ToleranceExceeded`] (C1, C3); [`BlendError::IntersectionFailed`] (C2);
/// [`BlendError::BelowMinimumSize`] (C3); [`BlendError::TakesAnotherEdge`] (C4);
/// [`BlendError::Unclosed`], [`BlendError::ConsumesBody`] (C5) or [`BlendError::NotManifold`] (C6).
/// The caller restores the original World on failure.
///
/// # Cost
/// C2 an imprint per support on a copy of the world for the faces that may grow, then one intersection of surfaces
/// per piece and face near it with an event (two where a cut of a face that does not grow leaves the narrow search;
/// for a support or a face on the surface of one, with its contact curves as known branches, only where an event lies
/// away from them) and per pair of pieces near each other, the rims against the faces, the supports included, and the
/// edges and curves of the sheet against the pieces; C3 O(n log n) in the points; C4 an imprint per support; C5
/// O(lanes) per crossing face and a search over its cuts. C6 indexes and pairs Lanes ([`choose`]),
/// keeping the J joins in O(J) space. No geometry is copied at the handoff.
pub(super) fn boundary<'a>(
    world: &'a mut World,
    chains: &[Chain],
    traced: &'a Traced,
    names: Vec<Name>,
) -> Result<Boundary<'a>, BlendError> {
    let sheet = &traced.sheet;
    let body = world.face(sheet.supports[0]).body().id();
    let material = Material::pending(world, body, traced);
    for united in traced.united_walls(world)? {
        world.unite_faces_at(united.keep, united.with, united.at);
    }
    let shells = world.body(body).shells().count();
    // The rim of a sheet body before anything is split: its edges with one lane, which keep their one lane where no
    // blend reaches them.
    let sheet_rim: BTreeMap<_, _> = world
        .body(body)
        .edges()
        .filter(|e| e.data().lane_count() == 1)
        .map(|e| (e.id(), e.lanes().next().expect("a rim Edge has one Lane").direction()))
        .collect();
    let body_faces: Vec<FaceId> = {
        let mut faces: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
        faces.sort_unstable();
        faces
    };
    // The edges and vertices of every face of the body before anything is split, for the hints of the cuts.
    let mut face_edges: BTreeMap<FaceId, BTreeSet<EdgeId>> = BTreeMap::new();
    let mut face_vertices: BTreeMap<FaceId, BTreeSet<VertexId>> = BTreeMap::new();
    for &f in &body_faces {
        let face = world.face(f);
        face_edges.insert(f, face.edges().map(|e| e.id()).collect());
        face_vertices.insert(
            f,
            face.lanes().filter_map(|l| l.start_vertex().map(|v| v.id())).collect(),
        );
    }
    // The places of the corners of the sheet on the faces of the body before anything is split: per corner on an edge
    // the face of each lane with the place of the corner there, per corner at a vertex the face of each lane at the
    // vertex with the place of the vertex there. Where a surface meets itself along an edge, one point lies at two
    // places of it, and the sheet may touch the surface at one and meet it at the other ([`at_its_contact`]).
    let corner_places: Vec<Vec<(FaceId, Vec2)>> = sheet
        .corners
        .iter()
        .map(|c| match c.on {
            CornerOn::Edge(e, t) => world
                .edge(e)
                .lanes()
                .map(|l| (l.face().id(), l.pcurve().eval(t)))
                .collect(),
            CornerOn::Vertex(v) => world
                .vertex(v)
                .edges()
                .flat_map(|e| {
                    let (t, _) = e.leaving(v);
                    e.lanes().map(move |l| (l.face().id(), l.pcurve().eval(t)))
                })
                .collect(),
            CornerOn::Nothing => Vec::new(),
        })
        .collect();

    // The ranges of the blended edges before anything is split.
    let edge_ranges: Vec<(f64, f64)> = traced
        .pieces
        .iter()
        .map(|p| {
            let e = world.edge(p.edge);
            (e.t0(), e.t1())
        })
        .collect();

    // The ends of the blended edges before anything is split.
    let edge_vertices: Vec<Vec<VertexId>> = traced
        .pieces
        .iter()
        .map(|p| world.edge(p.edge).vertices().map(|v| v.id()).collect())
        .collect();

    // C1: corners, splits, curves, planned loops.
    let mut points: Vec<SewPoint> = Vec::with_capacity(sheet.corners.len());
    for c in &sheet.corners {
        // A corner of the sheet that lies off the vertex it ends on by more than the model allows (a block rounded with
        // its height, whose contact curve on its side runs into the far rim): the world takes such a vertex as a bug,
        // and the operation fails instead of aborting.
        if exceeds_local_tolerance(c.tol) {
            return Err(BlendError::ToleranceExceeded(c.position, c.tol));
        }
        let vertex = match c.on {
            CornerOn::Vertex(v) => {
                world.vertex_mut(v).raise_tol(c.tol);
                v
            }
            CornerOn::Nothing | CornerOn::Edge(..) => world.add_vertex(c.position, Some(c.tol), None),
        };
        points.push(SewPoint {
            position: c.position,
            tol: c.tol,
            vertex: Some(vertex),
            on_edge: None,
            hint: true,
        });
    }
    let corner_vertex = |i: usize, points: &[SewPoint]| points[i].vertex.expect("every corner has a vertex");
    let splits: Vec<EdgeSplit> = sheet
        .corners
        .iter()
        .enumerate()
        .filter_map(|(i, c)| match c.on {
            CornerOn::Edge(edge, t) => Some(EdgeSplit {
                edge,
                t,
                vertex: corner_vertex(i, &points),
            }),
            CornerOn::Nothing | CornerOn::Vertex(_) => None,
        })
        .collect();
    let mut split_pieces: Vec<EdgePieces> = split_edges(world, &splits);
    let mut curve_edges: Vec<EdgeId> = Vec::with_capacity(sheet.curves.len());
    for c in &sheet.curves {
        let (start, end) = (
            c.start.map(|i| corner_vertex(i, &points)),
            c.end.map(|i| corner_vertex(i, &points)),
        );
        let edge = match c.kind {
            SheetCurveKind::OnEdge(edge) => {
                let middle = c.curve.eval((c.t0 + c.t1) / 2.0);
                let piece = piece_between(world, &split_pieces, edge, (start, end), middle)
                    .ok_or(BlendError::Unsupported(BlendUnsupported::Overflow(edge, edge)))?;
                // Within the tolerances of edge and contact curve the edge may lie farther from the blend than its
                // own tolerance.
                if compare_exact(
                    c.tol,
                    MAX_LOCAL_TOL,
                    "a tolerance against the bound of the model: the bound is the contract, a tolerance at it is kept",
                ) == Ordering::Greater
                {
                    return Err(BlendError::ToleranceExceeded(world.edge(piece).middle(), c.tol));
                }
                let tol = larger_tolerance(world.edge(piece).tolerance(), c.tol);
                world.edge_mut(piece).set_tol(tol);
                piece
            }
            _ => world.add_edge(c.curve.clone(), c.t0, c.t1, start, end, Some(c.tol), None),
        };
        curve_edges.push(edge);
    }
    let mut curve_edges = CurveEdges {
        edges: curve_edges,
        splits: Vec::new(),
    };
    // The sheet as a body of its own, beside the curves among the edges of the body, a face per piece.
    let mut sheet_body = SheetBody::new(world, body, sheet, &curve_edges.edges, &names);

    pm_trace::Trace::step(pm_trace::Module::Operations, "blend.C1", || {
        (
            format!(
                "{} corners became vertices, {} edges of the body split at them, {} curves became edges",
                sheet.corners.len(),
                splits.len(),
                sheet.curves.len()
            ),
            vec![
                pm_trace::Tagged::value(
                    "corner",
                    pm_numerics::TracedPoints::new(sheet.corners.iter().map(|c| c.position).collect()),
                ),
                pm_trace::Tagged::value("world", pm_analysis::TracedWorld::new(world.clone())),
            ],
        )
    });
    // C2: cuts.
    // The points Beyond: the ends of the continuations of edges, on the faces of those edges.
    let mut beyond: BTreeMap<FaceId, BTreeSet<usize>> = BTreeMap::new();
    for c in &sheet.curves {
        if let SheetCurveKind::Extension(e) = c.kind {
            for l in world.edge(e).lanes() {
                beyond
                    .entry(l.face().id())
                    .or_default()
                    .extend([c.start, c.end].into_iter().flatten());
            }
        }
        if let SheetCurveKind::ExtensionAcross(_, on) | SheetCurveKind::Seam(on) = &c.kind {
            for (f, _) in on {
                beyond
                    .entry(*f)
                    .or_default()
                    .extend([c.start, c.end].into_iter().flatten());
            }
        }
    }
    // Per piece the faces of the body on the surface of the support of a side ([`super::is_on_a_support`]), each with
    // those sides: the sheet touches that surface along the contact curve of the side, and meets each such face
    // elsewhere as it meets any face. An event of the piece with such a face, or with an edge or a curve of the sheet
    // on it, at that contact curve is the touch and no event ([`at_its_contact`]). The pieces of a chain share their
    // supports: the question is asked once per support and face.
    let mut on_surface: BTreeMap<(FaceId, FaceId), bool> = BTreeMap::new();
    let mut tolerances: BTreeMap<FaceId, f64> = BTreeMap::new();
    let on_supports: Vec<OnSupports> = traced
        .pieces
        .iter()
        .map(|piece| {
            body_faces
                .iter()
                .copied()
                .filter(|&f| world.faces().try_get(f).is_some())
                .filter_map(|f| {
                    let sides = piece.supports.map(|s| {
                        *on_surface
                            .entry((s, f))
                            .or_insert_with(|| is_on_a_support_by(world, &[s], f, &mut tolerances))
                    });
                    sides.contains(&true).then_some((f, sides))
                })
                .collect()
        })
        .collect();
    // Per piece the faces it passes, ascending ([`TracedPiece::passed`]): they lie wholly in its strip and go with it,
    // and neither they nor their edges nor the curves of the sheet on them are asked against the piece.
    let passed: Vec<Vec<FaceId>> = traced
        .pieces
        .iter()
        .map(|piece| {
            let faces: BTreeSet<FaceId> = piece.passed.iter().flatten().copied().collect();
            faces.into_iter().collect()
        })
        .collect();
    let bands = traced.sewing_bands();
    let events = rim_events(
        world,
        traced,
        &bands,
        (&on_supports, &passed),
        &curve_edges.edges,
        &mut points,
    )?;
    // The faces whose cuts are searched beyond them, within the reach of the piece: those that may grow up to the
    // sheet ([`growing_faces`]), as far as that is known before the cuts. The strips that decide it are those of C4,
    // found on a copy of the world imprinted with the curves of the sheet as C1 left them: the splits of C4 at the
    // points of C2 and C3 split edges, no region of a support, so the strips are the same faces, unless the groups of
    // C3 join the end of a contact curve to its support (below). The copy is a clone of the world, O(1); its imprint
    // takes later IDs of the family of the world, which enter no name or result. Where the trial closes no ring on a
    // support, every face beside a support may grow.
    let strip_barriers_now = strip_barriers(sheet, &curve_edges, &events);
    let may_grow: BTreeMap<FaceId, [bool; 2]> = {
        let mut trial = world.clone();
        match imprint_supports(&mut trial, traced, &curve_edges, &split_pieces) {
            Ok(imprinted) => growing_faces(&trial, body, &imprinted, &strip_barriers_now, traced.largest_radius()),
            Err(_) => world
                .body(body)
                .faces()
                .filter(|f| {
                    f.lanes().any(|l| {
                        l.edge()
                            .lanes()
                            .any(|o| o.face().id() != f.id() && sheet.supports.contains(&o.face().id()))
                    })
                })
                .map(|f| (f.id(), [true; 2]))
                .collect(),
        }
    };
    let mut cuts: Vec<SewCut> = Vec::new();
    // The boxes of the faces and edges in space, each taken when first asked and once for all pieces: the cuts of the
    // pieces only read the world.
    let mut face_boxes: BTreeMap<FaceId, Box3> = BTreeMap::new();
    let mut edge_boxes: BTreeMap<EdgeId, Box3> = BTreeMap::new();
    for (i, piece) in traced.pieces.iter().enumerate() {
        // The band of the piece (with its margin), as the architecture asks and as for the cuts between pieces:
        // beyond its contact curves the tube of the ball is no part of the sheet, and its cuts there go anyway, after
        // costing the subdivision pairs that a cut inside the band may need.
        let region = bands[i].region;
        let traced_in = piece.traced_band();
        let reach = piece.reach;
        let own = bands[i].space;
        let space = own.expanded(reach);
        let rims: Vec<usize> = sheet.pieces[i]
            .loops
            .iter()
            .flatten()
            .map(|u| u.curve)
            .filter(|&c| {
                matches!(
                    sheet.curves[c].kind,
                    SheetCurveKind::Free
                        | SheetCurveKind::Off(..)
                        | SheetCurveKind::Cross
                        | SheetCurveKind::Section
                        | SheetCurveKind::Rim(_)
                        | SheetCurveKind::Cap(..)
                )
            })
            .collect();
        // The corners of the piece, on its rim and inside it: the only corners that lie on its surface, hints of its
        // cuts.
        let own_corners: BTreeSet<usize> = sheet.pieces[i]
            .loops
            .iter()
            .flatten()
            .flat_map(|u| [sheet.curves[u.curve].start, sheet.curves[u.curve].end])
            .flatten()
            .chain(traced.inner.iter().filter(|&&(p, _)| p == i).map(|&(_, k)| k))
            .collect();
        // The corners at the ends of the cap edges of the piece, per face that caps it: the cut of the piece with that
        // face through such a corner is the cap edge, a curve of its rim, and no hint of a cut.
        let cap_corners: BTreeSet<(FaceId, usize)> = sheet.pieces[i]
            .loops
            .iter()
            .flatten()
            .filter_map(|u| match &sheet.curves[u.curve].kind {
                SheetCurveKind::Cap(face, _) => Some((*face, &sheet.curves[u.curve])),
                _ => None,
            })
            .flat_map(|(face, c)| [c.start, c.end].into_iter().flatten().map(move |k| (face, k)))
            .collect();
        let points_of_band = pointed_corners(traced, i, &own_corners);
        // The faces that touch the piece tangentially where it joins its neighbours in the chain: their supports,
        // which continue its own across the smooth edge at the joint. Not cut, like its own supports.
        let touching: BTreeSet<FaceId> = joined_supports(world, traced, i);
        // Edges of the body that pierce the piece: of faces it does not pass, away from the blended edges and from
        // the curves of its rim on edges of the body, each point inside the edge and inside the piece (the wall of a
        // pocket deeper than the blend). Not a point where a contact curve of the piece crosses the edge at the place
        // of a lane in a face on the surface of its support: the blend touches that surface there, and the corner of
        // the sheet where the curve crosses the edge is the event ([`at_its_contact`]).
        let mut pierced: Vec<(EdgeId, Vec3, usize)> = Vec::new();
        let on_rim: BTreeSet<EdgeId> = sheet.pieces[i]
            .loops
            .iter()
            .flatten()
            .filter(|u| matches!(sheet.curves[u.curve].kind, SheetCurveKind::OnEdge(_)))
            .map(|u| curve_edges.edges[u.curve])
            .collect();
        let mut seen: BTreeSet<EdgeId> = BTreeSet::new();
        for &f in &body_faces {
            if passed[i].binary_search(&f).is_ok() || world.faces().try_get(f).is_none() {
                continue;
            }
            for l in world.face(f).lanes() {
                let e = l.edge();
                if sheet.blended.binary_search(&e.id()).is_ok()
                    || on_rim.contains(&e.id())
                    || !seen.insert(e.id())
                    || e.lanes().any(|o| passed[i].binary_search(&o.face().id()).is_ok())
                    || !edge_boxes
                        .entry(e.id())
                        .or_insert_with(|| e.space_box())
                        .intersects(&own)
                {
                    continue;
                }
                let tol = floored_tolerance(e.tolerance());
                let x = e
                    .intersect_surface(&piece.blended.surface, e.t0(), e.t1(), region, tol)
                    .map_err(|why| failed(piece.edge, SewPartner::Edge(e.id()), why))?;
                for q in x.points {
                    let place = piece.locate(q.uv, q.position, tol);
                    let touch = e.lanes().any(|o| {
                        let g = o.face().id();
                        on_supports[i].get(&g).is_some_and(|&sides| {
                            at_its_contact(world, piece, (g, sides), (q.position, &[o.pcurve().eval(q.t)]), tol)
                        })
                    });
                    if place != PiecePlace::Outside && !touch {
                        points.push(SewPoint {
                            position: q.position,
                            tol,
                            vertex: None,
                            on_edge: Some((e.id(), q.t)),
                            hint: place == PiecePlace::Inside,
                        });
                        pierced.push((e.id(), q.position, points.len() - 1));
                    }
                }
            }
        }
        // Every face of the body but those the piece passes and those it touches at its joints is cut with it where
        // they have an event. A face on the surface of a support among them, the support itself too, is cut where an
        // event lies away from the contact curve on that surface ([`at_its_contact`]), with the contact curves on it
        // handed over as known branches ([`known_contacts`]); without such an event the sheet only touches it.
        for &f in &body_faces {
            if passed[i].binary_search(&f).is_ok() || touching.contains(&f) || world.faces().try_get(f).is_none() {
                continue;
            }
            let face = world.face(f);
            let sides = on_supports[i].get(&f).copied();
            // A face is searched beyond itself only beside the piece: across an edge from a support of the piece (the
            // wall beyond the end of a chain, the rib a round rolls onto), or on the surface of a support. Such a face
            // that may grow up to the sheet (`may_grow`) is searched within the reach of the piece. Every other face is
            // cut where it is, within the tolerances of both (each at most `MAX_LOCAL_TOL`), and not at all where its
            // box misses the box of the band. A cut that meets a face beside the piece is kept whole, also where it
            // runs on beyond the face ([`lies_beyond_its_face`]): where a branch of the narrow search of such a face
            // meets it and leaves the range of the search ([`leaves_its_range`]), the face is searched again within
            // the reach. The cut of a face beside the piece is searched whole, not cut off at the rim of the narrow
            // search.
            let beside = sides.is_some()
                || face
                    .lanes()
                    .any(|l| l.edge().lanes().any(|o| piece.supports.contains(&o.face().id())));
            // The offset is regular on its Face. Beyond a focal point it may cover the
            // wall again on another branch. Stop at the original bounds when only the
            // opposite sector can expose the continuation across the strip.
            let exposure = may_grow.get(&f);
            let shrinks = matches!(face.surface(), Surface::Offset(_))
                && exposure
                    .is_some_and(|sectors| sectors[usize::from(!piece.convex)] && !sectors[usize::from(piece.convex)]);
            let grows = beside && !shrinks && exposure.is_some();
            let near = if grows {
                space
            } else {
                own.expanded(2.0 * MAX_LOCAL_TOL)
            };
            let face_box = *face_boxes.entry(f).or_insert_with(|| face.space_box());
            if !face_box.intersects(&near) {
                continue;
            }
            let tol = face.largest_edge_tolerance();
            // Whether an event at `x`, at the places `at` of the surface of the face (none where it has one place there
            // that is not known), with the tolerance `of` its own, lies away from the contact curves on that surface:
            // an event of the pair. Every event of a face on the surface of no support is.
            let away = |x: Vec3, at: &[Vec2], of: f64| {
                sides.is_none_or(|sides| !at_its_contact(world, piece, (f, sides), (x, at), of + tol))
            };
            let touches: Vec<Vec3> = touches_beyond(world, piece, f, tol)
                .map_err(|why| failed(piece.edge, SewPartner::Face(f), why))?
                .into_iter()
                .filter(|&x| away(x, &[], 0.0))
                .collect();
            let first_point = points.len();
            let mut within_reach = grows;
            let (x, through) = loop {
                // The points the rims of the piece gave in a narrow search searched again: those of the search within
                // the reach replace them.
                points.truncate(first_point);
                let face_region = if within_reach {
                    face.surface().grown_range(face.uv_box(), reach)
                } else {
                    face.surface().grown_range(face.uv_box(), 2.0 * MAX_LOCAL_TOL)
                };
                let mut through: Vec<(Vec3, usize)> = Vec::new();
                for (k, c) in sheet.corners.iter().enumerate() {
                    let on_face = match c.on {
                        // On an edge of a support that leaves the face at a vertex and runs on along its surface, the
                        // face grows along it up to the sheet ([`rim_links`]).
                        CornerOn::Edge(e, _) => {
                            face_edges[&f].contains(&e)
                                || (own_corners.contains(&k)
                                    && world.vertex(corner_vertex(k, &points)).edges().any(|x| {
                                        x.vertices().any(|v| face_vertices[&f].contains(&v.id()))
                                            && x.faces().any(|o| {
                                                on_supports[i].contains_key(&o.id())
                                                    || passed[i].binary_search(&o.id()).is_ok()
                                            })
                                    })
                                    && classify(
                                        face.surface().project(c.position, face_region).1,
                                        c.tol + LINEAR_RESOLUTION,
                                    ) != Comparison::Greater)
                        }
                        CornerOn::Vertex(v) => face_vertices[&f].contains(&v),
                        CornerOn::Nothing => beyond.get(&f).is_some_and(|b| b.contains(&k)),
                    };
                    if on_face && own_corners.contains(&k) && !cap_corners.contains(&(f, k)) {
                        let at: Vec<Vec2> = corner_places[k]
                            .iter()
                            .filter(|&&(g, _)| g == f)
                            .map(|&(_, uv)| uv)
                            .collect();
                        if away(c.position, &at, c.tol) {
                            through.push((c.position, k));
                        }
                    }
                }
                for &(e, position, k) in &pierced {
                    if face_edges[&f].contains(&e) && points[k].hint {
                        through.push((position, k));
                    }
                }
                // The curves of the other pieces on the surface of the face become its edges in C4 or bound it where
                // it grows (the contact curves and the rims of end faces on it, and the contact curves beyond it):
                // where the piece meets one, its cut with the face ends (two cuts of a mitre of different radii meet
                // there).
                for (&(_, k), found) in events.range((i, 0)..(i + 1, 0)) {
                    if sheet.curves[k].kind.surface_of() == Some(f) {
                        through.extend(
                            found
                                .iter()
                                .filter(|&&q| points[q].hint)
                                .map(|&q| (points[q].position, q)),
                        );
                    }
                }
                for &rim in &rims {
                    let c = &sheet.curves[rim];
                    // A cap edge on the surface of the face lies on it, and so does a piece of a contact curve on it
                    // (beyond its support, or beyond a mitre): a known branch, no hint.
                    if matches!(&c.kind, SheetCurveKind::Cap(g, _) if world.face(*g).surface() == face.surface())
                        || !away(c.curve.eval((c.t0 + c.t1) / 2.0), &[], c.tol)
                    {
                        continue;
                    }
                    let fail = |why| failed(piece.edge, SewPartner::Face(f), why);
                    let x = c
                        .curve
                        .intersect_surface(face.surface(), c.t0, c.t1, face_region, c.tol)
                        .map_err(fail)?;
                    if let Some(section) = whole_section_within(&x, (c.t0, c.t1), face.surface()) {
                        // A cap on a neighbouring Face can lie entirely on the continuation of an
                        // earlier blend. A disjoint cap supplies no hint on this Face. Check it in
                        // the period of the trimmed Face, including meetings with its boundary.
                        let middle = (c.t0 + c.t1) / 2.0;
                        let separate_cap =
                            if matches!(c.kind, SheetCurveKind::Cap(g, _) if g != f) && x.sections.len() == 1 {
                                let pc =
                                    face.surface()
                                        .unrolled_pcurve(&section.pcurve, middle, face.uv_box().center());
                                let tolerance = larger_tolerance(c.tol, section.tolerance());
                                !face.meets(&c.curve, &pc, c.t0, c.t1, tolerance).map_err(fail)?
                            } else {
                                false
                            };
                        if !separate_cap {
                            return Err(fail(IntersectionError::Unsupported(c.curve.eval(middle))));
                        }
                    }
                    for p in x.points.into_iter().filter(|p| away(p.position, &[p.uv], c.tol)) {
                        // A hit at a corner of the curve that is a hint of this cut already (within the tolerances of
                        // both) is no hint of its own: the corner is the place, and C3 groups the two.
                        let at_corner = [c.start, c.end].into_iter().flatten().any(|k| {
                            through.iter().any(|&(_, q)| q == k)
                                && sheet.corners[k]
                                    .position
                                    .coincides(p.position, sheet.corners[k].tol + c.tol)
                        });
                        points.push(SewPoint {
                            position: p.position,
                            tol: c.tol,
                            vertex: None,
                            on_edge: Some((curve_edges.edges[rim], p.t)),
                            hint: !at_corner,
                        });
                        if !at_corner {
                            through.push((p.position, points.len() - 1));
                        }
                    }
                }
                // A cut is traced inside the piece only ([`TracedPiece::traced_band`]).
                let search = SearchRegion {
                    uv_a: traced_in,
                    uv_b: face_region,
                    space: space.union(&face_box.expanded(reach)),
                };
                // A cut runs through an event of the piece and the face, and is traced from there: a pair without an
                // event has no cut. A corner in which the band comes to a point is none, nor is a touch at it.
                let at_a_point = |x: Vec3| {
                    points_of_band.iter().any(|&k| {
                        let corner = &sheet.corners[k];
                        x.coincides(corner.position, corner.tol + tol)
                    })
                };
                let events = through.iter().filter(|&(_, q)| !points_of_band.contains(q)).count()
                    + touches.iter().filter(|&&x| !at_a_point(x)).count();
                // The face continues no support across a joint, the faces the piece touches by its construction; it
                // touches the piece only beside a smooth edge of a support that the contact curve passes without
                // crossing it, at the points after those of `through`, and along the contact curves of the piece on
                // its surface, the known branches.
                let known = match sides {
                    Some(sides) if events > 0 => {
                        known_contacts(world, traced, i, (face.surface(), sides), &mut through)
                    }
                    Some(_) | None => Vec::new(),
                };
                let hints = Hints {
                    through: through.iter().map(|&(p, _)| p).chain(touches.iter().copied()).collect(),
                    known,
                    touching: (through.len()..through.len() + touches.len()).collect(),
                    ..Hints::default()
                };
                let mut x = if events == 0 {
                    SurfaceIntersection::default()
                } else {
                    piece
                        .blended
                        .surface
                        .intersect_through(face.surface(), &search, &hints, tol)
                        .map_err(|why| failed(piece.edge, SewPartner::Face(f), why))?
                };
                // A face that stands in the strip is cut above its foot, in a branch no event announces where the
                // foot lies inside the strip: traced from where a line on the face from its foot meets the piece.
                if beside {
                    let starts = strip_starts(world, sheet, piece, face, (traced_in, face_region), tol)
                        .map_err(|why| failed(piece.edge, SewPartner::Face(f), why))?;
                    for start in starts {
                        let on_a_branch = x.branches.iter().any(|b| {
                            let (_, distance) = b.curve.project(start.point, b.t0, b.t1);
                            classify(distance, b.tolerance() + tol) == Comparison::Within
                        });
                        if on_a_branch {
                            continue;
                        }
                        let found = piece
                            .blended
                            .surface
                            .branch_near(face.surface(), &search, &start, &[], tol)
                            .map_err(|why| failed(piece.edge, SewPartner::Face(f), why))?;
                        if let Some(near) = found {
                            let first = x.points.len();
                            x.points.extend(near.points);
                            x.branches.push(IntersectionBranch {
                                ends: match near.branch.ends {
                                    BranchEnds::Open(a, b) => BranchEnds::Open(first + a, first + b),
                                    BranchEnds::Closed => BranchEnds::Closed,
                                },
                                ..near.branch
                            });
                        }
                    }
                }
                if within_reach
                    || shrinks
                    || !beside
                    || !leaves_its_range(piece, face, &x).map_err(|why| failed(piece.edge, SewPartner::Face(f), why))?
                {
                    break (x, through);
                }
                within_reach = true;
            };
            // Per branch, whether it becomes a cut that needs an end in an undecided region: what the rule for the
            // regions asks of the branches. A cut is kept where it lies on the face (`lies_beyond_its_face`), so an end
            // of it beside the face is no end of an edge; one on the face would be.
            let mut used = vec![false; x.branches.len()];
            let needs_end_in_region = |branch: &IntersectionBranch| match branch.ends {
                BranchEnds::Open(s, e) => [s, e].iter().any(|&k| {
                    let p = &x.points[k];
                    matches!(p.kind, PointKind::Uncertain(_)) && face.classify(p.uv_b) != Containment::Outside
                }),
                BranchEnds::Closed => false,
            };
            let caps: Vec<&SheetCurve> = rims
                .iter()
                .map(|&rim| &sheet.curves[rim])
                .filter(|c| matches!(&c.kind, SheetCurveKind::Cap(g, _) if *g == f))
                .collect();
            for (index, branch) in x.branches.iter().cloned().enumerate() {
                // A branch whose middle lies on the rim of the piece runs along that curve of the sheet within the
                // tolerances: it is that curve, no cut.
                let Some((m, middle)) = cut_inside(&branch, piece) else {
                    continue;
                };
                let tol = branch.tolerance();
                // So is a branch that meets a cap edge of this face and lies beside the face wherever it is not that
                // cap edge: the surface of the face continued past the turn of the cap.
                let on_wall = piece.caps.iter().flatten().any(|cap| cap.wall.contains(&f));
                if is_its_cap_edges(&branch, face, &caps, on_wall)
                    .map_err(|why| failed(piece.edge, SewPartner::Face(f), why))?
                {
                    continue;
                }
                let beyond = compare_exact(
                    tol,
                    MAX_LOCAL_TOL,
                    "a tolerance against the bound of the model: the bound is the contract, a tolerance at it is kept",
                ) == Ordering::Greater;
                // A branch beside the face runs on the continuation of its surface and bounds nothing of it: what it
                // costs in accuracy, where the blend and that continuation meet at a small angle near a smooth edge
                // of the face, asks nothing of the model.
                if beyond && face.classify(branch.pcurve_b.eval(m)) == Containment::Outside {
                    continue;
                }
                if beyond {
                    return Err(failed(
                        piece.edge,
                        SewPartner::Face(f),
                        IntersectionError::NotConverged(middle),
                    ));
                }
                let ends = match branch.ends {
                    BranchEnds::Closed => None,
                    BranchEnds::Open(a, b) => Some([a, b].map(|k| {
                        let p = &x.points[k];
                        match p.hint {
                            Some(h) if h < through.len() => through[h].1,
                            // An end at a point of no hint, or at a touch beside a smooth edge, which has no sewing
                            // point of its own: a point of its own here.
                            Some(_) | None => {
                                points.push(SewPoint {
                                    position: p.position,
                                    tol,
                                    vertex: None,
                                    on_edge: None,
                                    hint: true,
                                });
                                points.len() - 1
                            }
                        }
                    })),
                };
                used[index] = needs_end_in_region(&branch);
                cuts.push(SewCut {
                    piece: i,
                    other: SewOther::Face(f),
                    curve: branch.curve,
                    on_piece: branch.pcurve_a,
                    on_other: branch.pcurve_b,
                    surfaces: [piece.blended.surface.clone(), face.surface().clone()],
                    t0: branch.t0,
                    t1: branch.t1,
                    ends,
                    deviation: tol,
                    edge: None,
                    own: None,
                });
            }
            // The search reaches beyond the face (its box, grown up to the sheet): a region the intersection left
            // undecided beside the face, at which no cut ends on the face, concerns nothing of it.
            if let Err(why) = settle_uncertain(&x, [None, Some(face)], tol, |k| used[k])
                && (grows
                    || !x.branches.is_empty()
                    || x.points.iter().any(|p| !matches!(p.kind, PointKind::Touching))
                    || !x.uncertain.iter().all(|r| piece.leaves_face(face, r.uv_a, tol)))
            {
                return Err(failed(piece.edge, SewPartner::Face(f), why));
            }
        }
    }
    let mut places = contact_crossings_of_cuts(traced, &cuts, &curve_edges.edges, &mut points)?;
    let leaving: BTreeSet<usize> = places.iter().map(|p| p.cut).collect();
    places.extend(cut_pieces(
        world,
        traced,
        &bands,
        &events,
        &on_supports,
        &mut points,
        &mut cuts,
    )?);
    let meetings = continued::Meetings::collect(world, traced, &may_grow, &cuts, &mut points)?;

    pm_trace::Trace::step(pm_trace::Module::Operations, "blend.C2", || {
        let mut values: Vec<std::sync::Arc<dyn pm_trace::TraceValue>> = cuts
            .iter()
            .map(|c| {
                pm_trace::Tagged::value(
                    "cut",
                    pm_geometric_algorithms::TracedCurve::new(c.curve.clone(), c.t0, c.t1),
                )
            })
            .collect();
        values.push(pm_trace::Tagged::value(
            "event",
            pm_numerics::TracedPoints::new(points.iter().map(|p| p.position).collect()),
        ));
        let partners: Vec<String> = cuts
            .iter()
            .map(|c| format!("piece {} x {:?}", c.piece, c.other))
            .collect();
        (
            format!("{} cuts: {}; {} points", cuts.len(), partners.join(", "), points.len()),
            values,
        )
    });
    // C3: groups of all points with the vertices of the body near them.
    let mut members: Vec<GroupMember> = points
        .iter()
        .map(|p| GroupMember {
            position: p.position,
            tol: floored_tolerance(p.tol),
            vertex: p.vertex,
            owner: None,
        })
        .collect();
    let corner_count = sheet.corners.len();
    for v in near_vertices(world, &body_faces, &points[corner_count..]) {
        if points.iter().any(|p| p.vertex == Some(v)) {
            continue;
        }
        let vertex = world.vertex(v);
        members.push(GroupMember {
            position: vertex.point(),
            tol: vertex.tolerance(),
            vertex: Some(v),
            owner: Some(0),
        });
    }
    let groups = PointGroups::new(&members, &[]).map_err(|e| match e {
        GroupError::ToleranceExceeded(p, needed) => BlendError::ToleranceExceeded(p, needed),
        GroupError::BelowMinimumSize(a, b) => BlendError::BelowMinimumSize(a, b),
    })?;
    let mut group_vertex: Vec<VertexId> = Vec::with_capacity(groups.groups.len());
    for g in &groups.groups {
        let vertices: Vec<VertexId> = g.members.iter().filter_map(|&m| members[m].vertex).collect();
        let keep = match g.vertex {
            Some(v) => v,
            None => world.add_vertex(g.position, Some(g.tol), None),
        };
        for &v in &vertices {
            if v != keep && world.vertices().try_get(v).is_some() {
                world.merge_vertices(keep, v, g.tol);
            }
        }
        world.vertex_mut(keep).raise_tol(g.tol);
        sheet_body
            .merge_twins(world, keep, &vertices)
            .map_err(|Collapses(a, b)| BlendError::BelowMinimumSize(a, b))?;
        group_vertex.push(keep);
    }
    for (i, p) in points.iter_mut().enumerate() {
        p.vertex = Some(group_vertex[groups.group_of[i]]);
    }
    pm_trace::Trace::step(pm_trace::Module::Operations, "blend.C3", || {
        (
            format!("{} points in {} groups", members.len(), groups.groups.len()),
            vec![pm_trace::Tagged::value(
                "group",
                pm_numerics::TracedPoints::new(groups.groups.iter().map(|g| g.position).collect()),
            )],
        )
    });
    // C4: edges split at the groups on them, supports imprinted, strips.
    let mut late_splits: Vec<EdgeSplit> = points
        .iter()
        .filter_map(|p| {
            p.on_edge.map(|(edge, t)| EdgeSplit {
                edge,
                t,
                vertex: p.vertex.expect("grouped"),
            })
        })
        .filter(|s| world.edges().try_get(s.edge).is_some())
        .collect();
    late_splits.sort_by(|a, b| {
        a.edge.cmp(&b.edge).then(compare_exact(
            a.t,
            b.t,
            "parameters on one edge, sorted exactly: a tolerance is not transitive",
        ))
    });
    let late = split_edges(world, &late_splits);
    sheet_body.split(world, sheet, &curve_edges.edges, &late_splits, &late);
    split_pieces.extend(late.iter().cloned());
    curve_edges.splits = late;

    let wedged = wedged(world, traced, &events, &points, &curve_edges, &edge_ranges);
    let imprinted = imprint_supports(world, traced, &curve_edges, &split_pieces)?;
    second_rim::check(world, (chains, traced), &imprinted, &split_pieces)?;
    // The faces that grow, for the judgment of the cuts: where the trial before the cuts closed, the same as there.
    let growing = growing_faces(
        world,
        body,
        &imprinted,
        &strip_barriers(sheet, &curve_edges, &events),
        traced.largest_radius(),
    );
    let Imprinted {
        mut support_pieces,
        mut origin,
        links,
        strips,
        ..
    } = imprinted;
    // The pieces of the curves of the sheet in the wedge of another piece are no links: the face is rerouted across
    // them as across its strip.
    let mut links: Vec<Link> = links.into_iter().filter(|l| !wedged.contains(&l.edge)).collect();
    let exposure = meetings.exposure(traced, &growing, &cuts, &points, &mut places)?;
    let mut cuts = split_cuts(cuts, &places, &groups, |k, piece| {
        exposure.retains(k, piece) && (!leaving.contains(&k) || !outside_its_piece(traced, piece))
    });
    exposure.seams(world, traced, &cuts, &points, &mut links)?;
    let trims = trim::WallTrims::trace(world, traced, &mut cuts, &points, &curve_edges.edges, &links)?;
    pm_trace::Trace::step(pm_trace::Module::Operations, "blend.C4", || {
        (
            format!("{} strips: {strips:?}", strips.len()),
            vec![
                pm_trace::Tagged::value("world", pm_analysis::TracedWorld::new(world.clone())),
                pm_trace::Tagged::value("strip", pm_analysis::TracedWorld::faces(world.clone(), strips.to_vec())),
            ],
        )
    });

    // The pieces on the body after the last split, including those in a wedge. Only the others are rims.
    let created: Vec<EdgeId> = (0..sheet.curves.len()).flat_map(|i| curve_edges.parts(i)).collect();
    let sheet_edges: BTreeSet<EdgeId> = created.iter().copied().filter(|e| !wedged.contains(e)).collect();
    let mut lost: BTreeSet<FaceId> = strips.iter().copied().collect();
    let under_links = edges_under_links(
        world,
        &UnderLinkTables {
            sheet_edges: &sheet_edges,
            cuts: &cuts,
            points: &points,
            origin: &origin,
        },
        &links,
    );
    // A cap crossing the end of its wall assigns the old Lane to the new end Face. A split of the
    // sheet Curve splits that use on the same side of each descendant.
    let mut replaced = BTreeSet::new();
    for end in &traced.end_faces {
        if let EndAttachment::Wall { face, rim } = end.attachment {
            for e in curve_edges.parts(rim) {
                let lane = world
                    .edge(e)
                    .lanes()
                    .find(|l| {
                        let f = l.face().id();
                        origin.get(&f).copied().unwrap_or(f) == face
                    })
                    .ok_or(BlendError::Unclosed(face, None))?;
                replaced.insert(lane.id());
            }
        }
    }
    let crossing: Vec<FaceId> = world
        .body(body)
        .faces()
        .map(|f| f.id())
        .filter(|f| !lost.contains(f))
        .filter(|&f| {
            world.face(f).lanes().any(|l| {
                replaced.contains(&l.id())
                    || !sheet_edges.contains(&l.edge().id())
                        && (under_links.contains(&l.edge().id())
                            || l.edge()
                                .lanes()
                                .any(|o| o.face().id() != f && strips.contains(&o.face().id())))
            })
        })
        .collect();
    let mut beyond_faces: Vec<bool> = Vec::with_capacity(cuts.len());
    for cut in &cuts {
        beyond_faces.push(lies_beyond_its_face(world, traced, cut, &growing, &support_pieces)?);
    }
    for k in handed_over(world, &cuts, &crossing, &support_pieces, &beyond_faces) {
        beyond_faces[k] = true;
    }
    for k in on_another_face_of_its_surface(world, &cuts, &strips, &support_pieces) {
        beyond_faces[k] = true;
    }
    let beyond_contacts: Vec<bool> = cuts
        .iter()
        .map(|c| beyond_its_contacts(traced, c, &edge_ranges))
        .collect();

    // C6, step 1, before C5 changes the world: the cuts that split a piece, every cut an edge on each side where a
    // piece takes it or a face of the body (whose path in C5 may run along it).
    let mitres_beyond = mitres_beyond_contacts(world, body, traced, (&cuts, &beyond_contacts), &edge_vertices);
    let splits_piece: Vec<bool> = cuts
        .iter()
        .enumerate()
        .map(|(k, c)| match c.other {
            SewOther::Face(f) => trims.partitions(k, f).unwrap_or(!beyond_faces[k]),
            SewOther::Piece(_) => !beyond_contacts[k] || mitres_beyond[k],
        })
        .collect();
    for (k, cut) in cuts.iter_mut().enumerate() {
        let ends = cut
            .ends
            .map_or([None, None], |[a, b]| [points[a].vertex, points[b].vertex]);
        let curve = cut.curve.clone();
        let geometry = (&curve, cut.t0, cut.t1);
        match cut.other {
            SewOther::Face(_) => {
                let tol = cut.tolerance(sheet)?;
                let edge = cut.edge.unwrap_or_else(|| {
                    world.add_edge(curve.clone(), cut.t0, cut.t1, ends[0], ends[1], Some(tol), None)
                });
                cut.edge = Some(edge);
                if splits_piece[k] {
                    cut.own = Some(sheet_body.add_cut(world, geometry, ends, tol, Some(edge)));
                }
            }
            SewOther::Piece(_) if splits_piece[k] => {
                let tol = cut.tolerance(sheet)?;
                let edge = sheet_body.add_cut(world, geometry, ends, tol, None);
                cut.edge = Some(edge);
                cut.own = Some(sheet_body.add_cut(world, geometry, ends, tol, Some(edge)));
            }
            SewOther::Piece(_) => {}
        }
    }
    let all_regions = split_at_cuts(
        world,
        traced,
        &mut sheet_body,
        (&mut cuts, &splits_piece),
        &mitres_beyond,
        (&support_pieces, &points),
        &names,
    )?;
    // A region incident on a temporary end has no opposite use there. Its other Lanes
    // are already unavailable to the wall, even when they lie on the same Surface as a contact.
    let free_edges: BTreeSet<EdgeId> = sheet
        .curves
        .iter()
        .enumerate()
        .filter(|(_, c)| matches!(c.kind, SheetCurveKind::Free))
        .flat_map(|(i, _)| curve_edges.parts(i))
        .collect();
    let mut excluded = BTreeSet::new();
    let exclude_at = |world: &World, excluded: &mut BTreeSet<FaceId>, free: &BTreeSet<EdgeId>| {
        if !free.is_empty() {
            excluded.extend(
                all_regions
                    .iter()
                    .filter(|r| {
                        world
                            .face(r.face)
                            .lanes()
                            .any(|l| free.contains(&sheet_body.key(l.edge().id())))
                    })
                    .map(|r| r.face),
            );
        }
    };
    exclude_at(world, &mut excluded, &free_edges);
    // C5: crossing faces rerouted along their cuts.
    let sheet_vertices: BTreeSet<VertexId> = points.iter().filter_map(|p| p.vertex).collect();
    let mut rerouted: BTreeSet<FaceId> = BTreeSet::new();
    let strip_edges: BTreeSet<EdgeId> = strips
        .iter()
        .flat_map(|&f| world.face(f).edges().map(|e| e.id()))
        .collect();
    let rim = RimTables {
        crossing: &crossing,
        strip_edges: &strip_edges,
        sheet_edges: &sheet_edges,
        sheet_vertices: &sheet_vertices,
        strips: &strips,
        cuts: &cuts,
        points: &points,
        origin: &origin,
        beyond_faces: &beyond_faces,
    };
    let (rim_edges, rim_anchors) = rim_links(world, &rim);
    let mut on_paths: BTreeSet<EdgeId> = BTreeSet::new();
    let mut rim_edge_ids: BTreeSet<EdgeId> = BTreeSet::new();
    for link in rim_edges {
        rim_edge_ids.insert(link.edge);
        on_paths.insert(link.edge);
        links.push(Link {
            direction: None,
            face: origin.get(&link.face).copied().unwrap_or(link.face),
            edge: link.edge,
            pcurve: link.pcurve,
            side: None,
            piece: None,
        });
    }
    trims.imprint(
        world,
        &cuts,
        (&mut support_pieces, &mut origin),
        &mut on_paths,
        &mut lost,
        &mut rerouted,
    )?;
    let tables = RerouteTables {
        traced,
        excluded: &excluded,
        replaced: &replaced,
        strip_edges: &strip_edges,
        sheet_vertices: &sheet_vertices,
        sheet_edges: &sheet_edges,
        links: &links,
        origin: &origin,
        edge_ranges: &edge_ranges,
        rim_links: &rim_edge_ids,
        under_links: &under_links,
        rim_anchors: &rim_anchors,
    };
    // A face of C5 that does not close is named as the body has it: a piece of a support split off in C4 exists only in
    // the world of the sewing, which the caller of the blend does not see, so the failure names the support.
    let of_the_body = |error: BlendError| match error {
        BlendError::Unclosed(f, gap) => BlendError::Unclosed(origin.get(&f).copied().unwrap_or(f), gap),
        other => other,
    };
    let walls = wall::Intervals::index(world, &cuts, &links, &points);
    let gaps = tables.openings(world, body, &crossing, &cuts, &lost, &rerouted);
    let mut replacements = Vec::new();
    for (face, runs) in gaps {
        let source = origin.get(&face).copied().unwrap_or(face);
        let empty = wall::Intervals::default();
        let candidates = walls.get(&source).unwrap_or(&empty);
        let start = replacements.len();
        for gap in runs {
            match trace_section(world, face, gap, &tables, &cuts, candidates).map_err(of_the_body)? {
                Some(section) => replacements.push(section),
                None => {
                    // The absence of a section leaves a candidate for removal. Its material
                    // must lie beyond a band on the still unchanged Face.
                    if traced.outside_removal(world, world.face(face)).is_some() {
                        return Err(BlendError::Unclosed(source, None));
                    }
                    replacements.truncate(start);
                    lost.insert(face);
                    break;
                }
            }
        }
        if !lost.contains(&face) {
            rerouted.insert(face);
        }
    }
    Replacement::apply_all(world, replacements, &strips, &mut on_paths).map_err(of_the_body)?;
    let mut lost = spread_lost(world, lost, &strip_edges, &sheet_edges, &on_paths, &rerouted).map_err(of_the_body)?;
    lost.extend(cavities_in_spandrels(world, traced, body, &cuts));
    // A blend that loses every face of the body fails once the lost faces are known, with the edge of its first piece,
    // unless the regions close by themselves: where the contact curves lie on each other on every support, the regions
    // sewn to each other along them are the whole result (a tube or a ball).
    let consumed = world.body(body).faces().all(|f| lost.contains(&f.id()));
    // No region with a rim to sew: a ball that touches every support in a pole has nothing to bound (the rim of a lens
    // rounded with its inscribed ball).
    if consumed && all_regions.iter().all(|r| world.face(r.face).loops().next().is_none()) {
        let first = traced.pieces.first().expect("a blend with strips has pieces");
        return Err(BlendError::ConsumesBody(first.edge));
    }

    pm_trace::Trace::step(pm_trace::Module::Operations, "blend.C5", || {
        let lost_now: Vec<FaceId> = lost
            .iter()
            .copied()
            .filter(|&f| world.faces().try_get(f).is_some())
            .collect();
        let rerouted_now: Vec<FaceId> = rerouted
            .iter()
            .copied()
            .filter(|&f| world.faces().try_get(f).is_some())
            .collect();
        // The body as C5 left it, without the regions of the sheet beside it: those that go may reach far beyond the
        // body (the free ends of the sheets), and drawing them shows nothing the choice has kept.
        let of_body: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
        (
            format!("rerouted {rerouted:?}, lost {lost:?}"),
            vec![
                pm_trace::Tagged::value("world", pm_analysis::TracedWorld::faces(world.clone(), of_body)),
                pm_trace::Tagged::value("lost", pm_analysis::TracedWorld::faces(world.clone(), lost_now)),
                pm_trace::Tagged::value("rerouted", pm_analysis::TracedWorld::faces(world.clone(), rerouted_now)),
            ],
        )
    });
    // C6, step 2. C5 has determined the rest of the free rim. No wall grew to these
    // cap Edges or continued contacts, or the Edge itself disappeared in the rerouting.
    let mut abandoned: BTreeSet<EdgeId> = all_regions
        .iter()
        .flat_map(|r| world.face(r.face).lanes().map(|l| sheet_body.key(l.edge().id())))
        .filter(|&e| world.edges().try_get(e).is_none())
        .collect();
    for (i, c) in sheet.curves.iter().enumerate() {
        if matches!(c.kind, SheetCurveKind::Off(..) | SheetCurveKind::Cap(..)) {
            abandoned.extend(curve_edges.parts(i).into_iter().filter(|&e| {
                world.edges().try_get(e).is_none() || !world.edge(e).lanes().any(|l| !lost.contains(&l.face().id()))
            }));
        }
    }

    // A surviving descendant inherits the direction of the original rim. The new interval takes
    // the direction of the removed Lanes between its exits, also through any intermediate splits.
    let mut rim = BTreeMap::new();
    for (edge, direction) in sheet_rim {
        for e in pieces_of(&split_pieces, edge) {
            if world.edges().try_get(e).is_some() && world.edge(e).lanes().any(|l| !lost.contains(&l.face().id())) {
                rim.insert(e, direction);
            }
        }
    }
    for (i, c) in sheet.curves.iter().enumerate() {
        if let SheetCurveKind::Rim(direction) = c.kind {
            for e in curve_edges.parts(i) {
                rim.insert(e, direction);
            }
        }
    }
    exclude_at(world, &mut excluded, &abandoned);
    let chosen = choose(world, body, &all_regions, &lost, consumed, &excluded, &rim, |e| {
        sheet_body.key(e)
    });
    let chosen = if consumed {
        let first = traced.pieces.first().expect("a blend with strips has pieces");
        match chosen {
            Ok(c) if c.iter().any(|&stays| stays) => Ok(c),
            _ => return Err(BlendError::ConsumesBody(first.edge)),
        }
    } else {
        chosen
    };
    let chosen = chosen?;
    check_lost(world, traced, &lost, &strips).map_err(of_the_body)?;
    pm_trace::Trace::step(pm_trace::Module::Operations, "blend.C6", || {
        let mut values: Vec<std::sync::Arc<dyn pm_trace::TraceValue>> = Vec::new();
        for (k, r) in all_regions.iter().enumerate() {
            for l in world.face(r.face).lanes() {
                let e = l.edge();
                values.push(pm_trace::Tagged::value(
                    if chosen[k] { "region.kept" } else { "region.dropped" },
                    pm_geometric_algorithms::TracedCurve::new(e.curve().clone(), e.t0(), e.t1()),
                ));
            }
        }
        let kept = chosen.iter().filter(|&&c| c).count();
        (format!("{} regions, {kept} kept", all_regions.len()), values)
    });

    // Remove the unused Lanes before recording the partners on each retained copy.
    for (r, _) in all_regions.iter().zip(&chosen).filter(|&(_, &stays)| !stays) {
        world.remove_face(r.face);
    }
    for &f in &lost {
        if world.faces().try_get(f).is_some() {
            world.remove_face(f);
        }
    }
    let joins = sheet_body.attachments(world);
    let mut faces = Vec::new();
    let mut grown = Vec::new();
    for (r, _) in all_regions.iter().zip(&chosen).filter(|&(_, &stays)| stays) {
        let owner = traced.end_face(r.piece).and_then(|end| {
            let EndAttachment::Section(grows) = end.attachment else {
                return None;
            };
            grows.into_iter().flatten().find(|&g| {
                world.face(r.face).lanes().any(|lane| {
                    joins.get(&lane.edge().id()).is_some_and(|pair| {
                        let opposite = pair.lanes[lane.direction().ordered(1, 0).0];
                        world.lane(opposite).face().id() == g
                    })
                })
            })
        });
        match owner {
            Some(g) => grown.push((g, r.face)),
            None => faces.push((r.piece, r.face)),
        }
    }
    Ok(Boundary {
        material,
        world,
        traced,
        body,
        shells,
        sheet_body,
        joins,
        faces,
        grown,
        created,
        sheet_vertices,
        curve_edges,
        split_pieces,
        origin,
        support_pieces,
        cuts,
        on_paths,
    })
}

impl Boundary<'_> {
    /// Assemble the assigned Faces and return new Faces in piece order,
    /// together with the history of splits on their supports.
    ///
    /// # Preconditions
    /// The caller owns the transaction on the provisional World.
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`] for an unverified extension,
    /// [`BlendError::SplitsBody`] for separated shells and [`BlendError::Breakthrough`]
    /// for a retained crossing, [`BlendError::WrongMaterial`] where the
    /// profile crosses a support onto the wrong side of the original solid.
    /// The caller rolls back on failure.
    ///
    /// # Cost
    /// One merge per assigned pair, one pass over the created Edges and
    /// Vertices for retirement, plus shell regrouping, the crossing checks
    /// and [`Material::check`].
    pub(super) fn sew(self) -> Result<Sewn, BlendError> {
        let Self {
            material,
            world,
            traced,
            body,
            shells,
            sheet_body,
            joins,
            mut faces,
            grown,
            mut created,
            sheet_vertices,
            curve_edges,
            split_pieces,
            origin,
            support_pieces,
            cuts,
            on_paths,
        } = self;
        let sheet = &traced.sheet;
        let rims = &traced.rims;
        CopyJoin::apply(world, joins.into_values());
        let shell = world
            .body(body)
            .shells()
            .next()
            .expect("a body keeps its shells while its faces go")
            .id();
        // A cut is made after the splits. The edge on the other side is the key used to count lanes, but each
        // edge at that key has its own lifetime, even where the face using its counterpart has gone.
        created.extend(cuts.iter().filter_map(|c| c.edge));
        created.extend(sheet_body.dissolve(world, shell));
        // The sheet lies in one Shell of the Body so far. Where the Body has more, a cavity, each piece goes to the
        // Shell it is sewn to: a Face and its growth merge within one.
        if world.body(body).shells().nth(1).is_some() {
            world.regroup_shells(body);
        }
        // Collect all the rims before merging. Two end Faces can share an Edge.
        let mut flush_rims = Vec::new();
        for &(g, face) in &grown {
            let name = world.face(g).name().clone();
            world.face_mut(face).set_name(name);
            flush_rims.extend(world.face(face).edges().map(|e| e.id()));
        }
        for (g, face) in grown {
            world.merge_faces(g, face, Vec::new());
        }
        merge_regions_of_one_piece(world, &mut faces);
        for &e in &created {
            if world.edges().try_get(e).is_some_and(|edge| edge.lane_count() == 0) {
                world.remove_edge(e);
            }
        }
        // A closed cut on the band of a chord starts somewhere on its ellipse, also beyond the band: its point is a vertex
        // that no edge kept.
        for v in sheet_vertices {
            if world.vertices().try_get(v).is_some() && world.vertex(v).edges().count() == 0 {
                world.remove_bare_vertex(v);
            }
        }
        for (i, c) in sheet.curves.iter().enumerate() {
            let smooth = match c.kind {
                // A section that crosses its supports leaves sharp edges there, and a cross curve is smooth only where the
                // faces on both sides are tangent: inside a tangential chain, not at a corner or a kink.
                SheetCurveKind::Contact(..) | SheetCurveKind::Off(..) if rims[i].bounds_chord(traced) => Some(false),
                SheetCurveKind::Cross => {
                    for e in curve_edges.parts(i) {
                        if world.edges().try_get(e).is_some() {
                            // The measurement takes a flag for its answer: it is asked of the edge without one.
                            world.edge_mut(e).set_smooth(false);
                            let smooth = joins_across_the_section(world.edge(e));
                            world.edge_mut(e).set_smooth(smooth);
                        }
                    }
                    None
                }
                SheetCurveKind::Extension(_) | SheetCurveKind::ExtensionAcross(..) => {
                    // The faces that grow along the continuation of an edge meet there as their surfaces do: a smooth
                    // edge between two faces of a wall stays smooth where the wall grows, also merged with its
                    // continuation, which is smooth only if both parts are.
                    for e in curve_edges.parts(i) {
                        if let Some(edge) = world.edges().try_get(e).map(|_| world.edge(e)) {
                            let smooth = edge.joins_smoothly_along(super::CONVEXITY_SAMPLES);
                            world.edge_mut(e).set_smooth(smooth);
                        }
                    }
                    None
                }
                SheetCurveKind::Contact(..) | SheetCurveKind::Off(..) | SheetCurveKind::RunOut(..) => Some(true),
                SheetCurveKind::Cap(..) => Some(false),
                SheetCurveKind::OnEdge(_) => {
                    // The flag of an edge of the body describes the two faces it had. With a face of the sheet beside
                    // it (the band on a cliff edge, which fixes the contact point and not the tangent plane, or an end
                    // face on the tangent edge where the chain stops) it is another joint, measured like every new one.
                    for e in curve_edges.parts(i) {
                        let Some(edge) = world.edges().try_get(e).map(|_| world.edge(e)) else {
                            continue;
                        };
                        if edge.faces().any(|f| faces.iter().any(|&(_, new)| new == f.id())) {
                            world.edge_mut(e).set_smooth(false);
                            let smooth = world.edge(e).joins_smoothly_along(super::CONVEXITY_SAMPLES);
                            world.edge_mut(e).set_smooth(smooth);
                        }
                    }
                    None
                }
                _ => None,
            };
            if let Some(smooth) = smooth {
                for e in curve_edges.parts(i) {
                    if world.edges().try_get(e).is_some() {
                        world.edge_mut(e).set_smooth(smooth);
                    }
                }
            }
        }
        record_contact_sides(world, traced, &curve_edges, &faces, &origin);
        // The continuations of edges merged back into the pieces of their edges.
        for (i, c) in sheet.curves.iter().enumerate() {
            let SheetCurveKind::Extension(x) = c.kind else {
                continue;
            };
            if let [extension] = curve_edges.parts(i)[..]
                && world.edges().try_get(extension).is_some()
            {
                let cell = rims[i].extension_cell(sheet);
                merge_extension(world, x, &split_pieces, extension, (c.t0, c.t1), c.beyond_data.as_ref())
                    .map_err(|why| BlendError::IntersectionFailed(cell, SewPartner::Edge(x), why))?;
            }
        }
        // An edge the sewing created with one face on both sides in one loop is a slit, which separates nothing and which
        // no result keeps, as after a boolean: the cross curve of a piece joined to itself, where a closed chain of one
        // edge goes on into itself at its vertex. It goes, and the edges left alone or two at its vertices are merged:
        // the contact edges it joined, closed there, are rings where they close over one period of their curve.
        for v in crate::arrangement::join::remove_slits_among(world, created) {
            crate::merge::merge_edges_at(world, v);
        }
        flush_rims.retain(|&e| world.edges().try_get(e).is_some());
        world.merge_faces_along(&flush_rims);
        if world.body(body).shells().count() > 0 {
            world.regroup_shells(body);
        }
        // A result that falls apart into more shells than the body had fails: the round takes all the material that joins
        // two parts of the body ([`BlendError::SplitsBody`]).
        if world.body(body).shells().count() > shells {
            let first = traced.pieces.first().expect("a blend with strips has pieces");
            return Err(BlendError::SplitsBody(first.edge));
        }
        // The opposite Lanes now share their Edges. Close zero-area Faces before
        // asking which wall and band interiors remain on either side of a cut.
        let incident: Vec<_> = faces
            .iter()
            .flat_map(|&(_, f)| world.face(f).edges().map(|e| e.id()))
            .collect();
        world.close_empty_faces(&incident);
        faces.retain(|&(_, f)| world.faces().try_get(f).is_some());
        faces.sort_by_key(|&(piece, f)| (piece, f));
        check_crossings(world, &faces, &on_paths, &support_pieces, &cuts)?;
        if let Some(material) = material {
            material.check(world, body, traced, &faces)?;
        }
        pm_trace::Trace::step(pm_trace::Module::Operations, "blend.C7", || {
            (
                format!("{} new faces", faces.len()),
                vec![pm_trace::Tagged::value(
                    "world",
                    pm_analysis::TracedWorld::new(world.clone()),
                )],
            )
        });
        let refusal = |&(piece, face): &(usize, FaceId)| Some((face, traced.end_face(piece)?.refusal()?));
        Ok(Sewn {
            wrong_ends: faces.iter().filter_map(refusal).collect(),
            unproven: keep_proven_rows(world, traced, &faces).err(),
            faces: faces.into_iter().map(|(_, f)| f).collect(),
            splits: split_pieces,
            supports: support_pieces,
        })
    }
}

/// Gives the new `faces` on a fitted curvature strip the part of it that is proven
/// ([`GeometricAlgorithmsBlended::proven_over`]). Its rows beyond the Edge owe their proof while the sheet is traced
/// and sewn ([`pm_geometric_algorithms::RowsBeyond::Owed`]): the sheet reaches far beyond the Edge there, and only now
/// it is known how little of that its Faces keep. The Faces of one piece keep the same Surface, so that they can merge
/// later: the rows under all of them, and one width of the strip beyond them where it can be proven, the room in which
/// whatever meets the Faces lies.
///
/// # Parameters
/// - `faces` are the new Faces with their pieces of the sheet, those of one piece one after the other.
///
/// # Errors
/// The Edge of the first piece with a row under its Faces that finds no proof.
///
/// # Cost
/// The proofs of the rows under the Faces beyond the Edge and of the room, few beside those of the whole strip.
/// O(Faces) where no band is a curvature strip.
fn keep_proven_rows(world: &mut World, traced: &Traced, faces: &[(usize, FaceId)]) -> Result<(), EdgeId> {
    for of_piece in faces.chunk_by(|(a, _), (b, _)| a == b) {
        let Some(piece) = traced.pieces.get(of_piece[0].0) else {
            continue;
        };
        let Some((definition, _, _)) = piece.blended.curvature() else {
            continue;
        };
        let needed = of_piece
            .iter()
            .map(|&(_, face)| {
                let uv = world.face(face).uv_box();
                Range::new(uv.min.x, uv.max.x)
            })
            .reduce(Range::union)
            .expect("the Faces of a piece are at least one");
        let reach = |t: f64| definition.edge().parameter_reach(t, piece.width);
        let room = Range::new(
            needed.lo() - reach(definition.t0()),
            needed.hi() + reach(definition.t1()),
        );
        let kept = piece.blended.proven_over(needed, room).map_err(|_| piece.edge)?;
        for &(_, face) in of_piece {
            world.face_mut(face).set_surface(kept.surface.clone());
        }
    }
    Ok(())
}

/// Records on every lane of a blend face along one of its contact curves the side of the blend on which the support of
/// that curve lies ([`SheetPiece::contacts`], [`pm_topology::BlendSide`]), where the face across the lane comes from
/// that support (`origin`, the support of every piece of a support): along the curve where it lies on the support, and
/// along its piece off the support where the support grew over it at a mitre. Where another face lies across (another
/// blend whose contact curve coincides with it, the face between them gone, or a face beyond an edge the curve runs
/// on), the lane borders no support and records nothing. `faces` are the faces of the sheet with their pieces,
/// `curve_edges` the edges of the curves of the sheet.
///
/// # Cost
/// Per contact curve of a kept face the pieces of its edge, O(log faces) each.
fn record_contact_sides(
    world: &mut World,
    traced: &Traced,
    curve_edges: &CurveEdges,
    faces: &[(usize, FaceId)],
    origin: &BTreeMap<FaceId, FaceId>,
) {
    let sheet = &traced.sheet;
    for &(p, face) in faces {
        for &(c, side) in &sheet.pieces[p].contacts {
            let (SheetCurveKind::Contact(support, _) | SheetCurveKind::Off(support, _)) = sheet.curves[c].kind else {
                continue;
            };
            for e in curve_edges.parts(c) {
                let Some(lane) = world.edges().try_get(e).and_then(|_| world.edge(e).lane_in(face)) else {
                    continue;
                };
                let across = lane.partner().map(|l| l.face().id());
                if across.is_some_and(|f| origin.get(&f).copied().unwrap_or(f) == support) {
                    let lane = lane.id();
                    world.lane_mut(lane).set_blend_side(Some(side));
                }
            }
        }
    }
}

/// What C4 makes of the supports: their pieces after the imprint and the strips among them.
pub(super) struct Imprinted {
    /// Per support the pieces its imprint split it into, the first with its ID.
    support_pieces: BTreeMap<FaceId, Vec<FaceId>>,
    /// The support every piece of a support comes from.
    pub(super) origin: BTreeMap<FaceId, FaceId>,
    /// The links of the paths of C5 that the continuations of edges and the contact curves beyond their supports give,
    /// every piece of their edges, also those in the wedge of another piece.
    links: Vec<Link>,
    /// The strips, ascending.
    strips: Vec<FaceId>,
    /// How the strips hang together.
    pub(super) regions: Regions,
    /// The Edges that bound the strips but for the blended ones.
    pub(super) bounds: BTreeMap<EdgeId, StripBoundary>,
}

/// C4 after the splits: every support imprinted with its contact curves and the continuations of edges that bound its
/// strip, the links of the paths of C5 those curves give, and the strips reached from both boundaries
/// ([`strips`]). `curve_edges` are the edges of the curves of the sheet, `split_pieces` every split of an edge so far.
///
/// # Errors
/// [`BlendError::Unsupported`] for a contact curve along an edge of its support that ends beside it;
/// [`BlendError::Unclosed`] if the imprint of a support closes no ring.
///
/// # Cost
/// An imprint per support, a curve on a face per lane of a continued edge, and the search for the strips.
fn imprint_supports(
    world: &mut World,
    traced: &Traced,
    curve_edges: &CurveEdges,
    split_pieces: &[EdgePieces],
) -> Result<Imprinted, BlendError> {
    let sheet = &traced.sheet;
    let rims = &traced.rims;
    let mut imprints: BTreeMap<FaceId, Vec<ImprintEdge>> = BTreeMap::new();
    // Each imprint bounds removal. A sheet Lane also determines which Lane on the support it replaces.
    let mut contact_edges = BTreeMap::new();
    // Register the boundary and the PCurve together for every piece. A continuation uses the same
    // pieces to link the Face beyond the support.
    let mut imprint = |i: usize, face: FaceId, pcurve: &PCurve, boundary: StripBoundary| {
        let edges = curve_edges.parts(i);
        for &edge in &edges {
            contact_edges.insert(edge, boundary);
            imprints.entry(face).or_default().push(ImprintEdge {
                edge,
                pcurve: pcurve.clone(),
            });
        }
        edges
    };
    let mut whole: BTreeSet<FaceId> = BTreeSet::new();
    for (i, c) in sheet.curves.iter().enumerate() {
        if let SheetCurveKind::Contact(face, pcurve)
        | SheetCurveKind::EndOn(face, pcurve)
        | SheetCurveKind::RunOut(face, pcurve) = &c.kind
        {
            // A full round joins the bands directly along their shared Curve.
            if rims[i].shared() {
                whole.insert(*face);
                continue;
            }
            imprint(i, *face, pcurve, rims[i].boundary(traced));
        }
    }
    // The continuations of edges: on the support (imprinted with the curve of the edge there, bounding the strip with
    // the contact curve they end) and on the face beyond the edge (a link of its path in C5). Each with all its pieces,
    // as the contact curves: an event of another piece splits it in C4 like any curve of the sheet, and the strip and
    // the path need every piece (the caller drops the pieces in the wedge of another piece, which are no links). A
    // continuation that ends inside a piece ([`Traced::inner`], an edge that leaves a vertex in the strip of a notch),
    // on no contact curve, lies on no support: it is a link of the paths of both faces of its edge, which grow along
    // it.
    let mut links: Vec<Link> = Vec::new();
    for (i, c) in sheet.curves.iter().enumerate() {
        let SheetCurveKind::Extension(e) = c.kind else {
            continue;
        };
        // A continuation that passes a pole has a part on either side: the contact curve ends the last one.
        let ends = sheet.ends_of_continuation(i);
        let ends_at = |d: &super::sheet::SheetCurve| ends.iter().any(|k| [d.start, d.end].contains(&Some(*k)));
        let x = world.edge(e);
        if traced.inner.iter().any(|(_, k)| ends.contains(k)) {
            for (k, l) in x.lanes().enumerate() {
                let pcurve = &rims[i].continued[k];
                for piece in curve_edges.parts(i) {
                    links.push(Link {
                        direction: None,
                        face: l.face().id(),
                        edge: piece,
                        pcurve: pcurve.clone(),
                        piece: None,
                        side: l.blend_side(),
                    });
                }
            }
            continue;
        }
        let Some((support, contact)) = sheet.curves.iter().enumerate().find_map(|(j, d)| match &d.kind {
            SheetCurveKind::Contact(face, _) if ends_at(d) => Some((*face, j)),
            // A contact curve that lies on an edge of its support: the support is the one of the faces of the edge
            // continued that the sheet touches.
            SheetCurveKind::OnEdge(_) if ends_at(d) => world
                .edge(e)
                .faces()
                .map(|f| f.id())
                .find(|f| sheet.supports.contains(f))
                .map(|f| (f, j)),
            // The continuation goes on across a smooth edge of its face: that face is the support of the strip it
            // bounds, the other face of the edge grows along both, and the contact curve is the one the continuation
            // across ends.
            SheetCurveKind::ExtensionAcross(across, [_, (grows, _)]) if *across == Some(e) && ends_at(d) => {
                let support = x.faces().map(|f| f.id()).find(|f| f != grows)?;
                let contact = across_contact(sheet, d)?;
                Some((support, contact))
            }
            _ => None,
        }) else {
            continue;
        };
        let owner = rims[contact].owner(traced);
        let lane_on = |f| {
            x.lanes()
                .position(|l| l.face().id() == f)
                .map(|k| &rims[i].continued[k])
        };
        let Some(on_support) = lane_on(support) else {
            continue;
        };
        let Some(beyond) = x.faces().map(|f| f.id()).find(|&f| f != support) else {
            continue;
        };
        let on_beyond = lane_on(beyond).expect("the face of a lane of the edge");
        let side = x.lane_in(beyond).and_then(|l| l.blend_side());
        let boundary = StripBoundary {
            owner,
            replacement: None,
        };
        for piece in imprint(i, support, on_support, boundary) {
            links.push(Link {
                direction: None,
                face: beyond,
                edge: piece,
                pcurve: on_beyond.clone(),
                piece: None,
                side,
            });
        }
    }
    // The continuations of edges across a smooth edge of their face: on the face beyond the smooth edge, the support
    // of the contact curve they end (imprinted with their curve there, bounding the strip), and on the face that
    // grows along them (a link of its path in C5), as the continuations on the curve of their edge.
    for (i, c) in sheet.curves.iter().enumerate() {
        let SheetCurveKind::ExtensionAcross(across, [(onto, on_onto), (grows, on_grows)]) = &c.kind else {
            continue;
        };
        let side = across
            .and_then(|e| world.edge(e).lane_in(*grows))
            .and_then(|l| l.blend_side());
        let Some(contact) = across_contact(sheet, c) else {
            continue;
        };
        let owner = rims[contact].owner(traced);
        let boundary = StripBoundary {
            owner,
            replacement: None,
        };
        for piece in imprint(i, *onto, on_onto, boundary) {
            links.push(Link {
                direction: None,
                face: *grows,
                edge: piece,
                pcurve: on_grows.clone(),
                piece: None,
                side,
            });
        }
    }
    // The seams of two Faces of a wall: links of the paths of both, which grow along them up to the cap.
    for (i, c) in sheet.curves.iter().enumerate() {
        let SheetCurveKind::Seam(on) = &c.kind else {
            continue;
        };
        for (face, pcurve) in on {
            for edge in curve_edges.parts(i) {
                links.push(Link::seam(*face, edge, pcurve.clone(), None));
            }
        }
    }
    // The pieces of the contact curves beyond their supports and the cap edges: links of the paths of their supports
    // and of the faces that cap the blends in C5. A cap edge on a support of another blend of the round (at a mitre,
    // where the contact curve of that blend ends at the cap edge) bounds the strip of that blend with its contact
    // curves, and is imprinted with them.
    for (i, c) in sheet.curves.iter().enumerate() {
        if let SheetCurveKind::Cap(face, pcurve) = &c.kind
            && sheet.supports.contains(face)
        {
            imprint(i, *face, pcurve, rims[i].boundary(traced));
            continue;
        }
        if let SheetCurveKind::Off(face, pcurve) | SheetCurveKind::Cap(face, pcurve) = &c.kind {
            let piece = matches!(c.kind, SheetCurveKind::Cap(..)).then(|| rims[i].owner(traced));
            for edge in curve_edges.parts(i) {
                links.push(Link {
                    direction: rims[i].uses[0].map(|(_, direction)| direction.reversed()),
                    face: *face,
                    edge,
                    pcurve: pcurve.clone(),
                    piece,
                    side: None,
                });
            }
        }
    }
    let mut support_pieces: BTreeMap<FaceId, Vec<FaceId>> = BTreeMap::new();
    for &face in &sheet.supports {
        let pieces = match imprints.get(&face) {
            // Beside a shared contact curve, the others split the support where they bound a part of it the strips do
            // not cover: the side of a comb, whose teeth are full rounds below the contact curves of the rounds between
            // them, keeps its part above those curves, and the rim of a bore in an eye whose wall is twice the radius,
            // shared along a part only, closes around what stays of the support. Where they lie in the strip of another
            // blend, nothing of them bounds it and it goes whole (a lid as wide as twice the radius, whose short rounds
            // end on the full round of the long ones). In the strip of their own blend they end that strip (the bottom
            // of a star whose arms are full rounds keeps the hub, around which the continuations of the rim of the hub
            // close across the mouths of the arms).
            Some(list)
                if whole.contains(&face)
                    && list.iter().all(|i| {
                        let p = world.edge(i.edge).middle();
                        let own = contact_edges[&i.edge].owner;
                        traced
                            .pieces
                            .iter()
                            .enumerate()
                            .any(|(j, piece)| j != own && in_strip(world, piece, face, p))
                    }) =>
            {
                vec![face]
            }
            // Contact curves that end apart from each other on the support bound nothing there: a chain of rounds whose
            // curves give up over the short stretches between them, as a radius larger than a concave corner does.
            // A contact curve along an edge of the support that ends beside it leaves a sliver of no width between them:
            // the round ends where the support does (a round as deep as the wall of a step), which the sewing does not
            // join.
            Some(list) if list.iter().any(|e| beside_a_lane(world, face, e.edge)) => {
                return Err(BlendError::Unsupported(BlendUnsupported::Strip(face)));
            }
            Some(list) => try_imprint_face(world, face, list, FreeNet::Refused)
                .map_err(|NoRing(piece)| BlendError::Unclosed(piece, None))?,
            None => vec![face],
        };
        support_pieces.insert(face, pieces);
    }
    // The support every piece of a support comes from.
    let origin: BTreeMap<FaceId, FaceId> = support_pieces
        .iter()
        .flat_map(|(&s, pieces)| pieces.iter().map(move |&f| (f, s)))
        .collect();
    // A contact following an original Edge already separates two Faces.
    // The Edge bounds the strip just as an imprint does, but it created no
    // new region on this support. Its incident Lane is already in the Loop.
    for (i, c) in sheet.curves.iter().enumerate() {
        if matches!(c.kind, SheetCurveKind::OnEdge(_)) && !rims[i].shared() {
            let boundary = StripBoundary {
                owner: rims[i].owner(traced),
                replacement: None,
            };
            for edge in curve_edges.parts(i) {
                contact_edges.insert(edge, boundary);
            }
        }
    }
    let regions = strips(world, traced, &origin, &contact_edges, split_pieces);
    Ok(Imprinted {
        support_pieces,
        origin,
        links,
        strips: regions.of_strip.keys().copied().collect(),
        regions,
        bounds: contact_edges,
    })
}

/// The edges across which a strip bounds no face that grows ([`growing_faces`]): every piece of the edges of the curves
/// of the sheet (`curve_edges`), but those of a curve on an edge of the body that meets another piece (an event of
/// `events`, [`rim_events`]).
///
/// A curve of the sheet imprinted on a support has pieces of that support on both sides, and a face rerouted across
/// it (a piece of it in the wedge of another piece, see [`wedged`]) grows over a strip of its own support, within
/// that face as the cuts know it. A curve on an edge of the body has the face beyond that edge on its other side,
/// which grows beyond itself where a piece of the curve lies in a wedge. Which pieces do follows from the groups of
/// C3; that a curve has an event on another piece is known before the cuts, and only such a curve has a piece in a
/// wedge.
///
/// # Cost
/// O(curves · splits) for the pieces and O(events) for the curves met.
fn strip_barriers(
    sheet: &Sheet,
    curve_edges: &CurveEdges,
    events: &BTreeMap<(usize, usize), Vec<usize>>,
) -> BTreeSet<EdgeId> {
    let met: BTreeSet<usize> = events.keys().map(|&(_, k)| k).collect();
    sheet
        .curves
        .iter()
        .enumerate()
        .filter(|(k, c)| !(matches!(c.kind, SheetCurveKind::OnEdge(_)) && met.contains(k)))
        .flat_map(|(k, _)| curve_edges.parts(k))
        .collect()
}

/// The faces of the body that grow up to the sheet: those a piece of which, no strip itself, borders a strip across
/// an edge that is no barrier (`barriers`, [`strip_barriers`]). The strip goes in C5, and the face grows over its
/// place along its cuts with the sheet, also beyond its own boundary, on the continuation of its surface. Each face as
/// it was before C4: a support by the support its pieces come from (`imprinted`, [`imprint_supports`]).
///
/// The crossing faces of C5 are these but for two kinds, which grow nowhere beyond themselves: a face that borders a
/// strip only across a piece of a curve imprinted on its own support that lies in the wedge of another piece (see
/// [`strip_barriers`]), and a face at an edge of the body that a link of its path replaces ([`edges_under_links`]),
/// which exchanges that edge for the link along it. Besides them these hold the faces beyond a curve on an edge of
/// the body that meets another piece, which grow where a piece of that curve lies in its wedge, known only after C3.
///
/// One notion for the search of the cuts (which reaches beyond these faces) and their judgment (which keeps a cut
/// beside the face only for these, [`lies_beyond_its_face`]), found from the strips alone, which do not depend on the
/// cuts, so that the search knows it before them.
///
/// # Cost
/// Per face of the body its lanes and the lanes of their edges, a binary search in the strips each.
fn growing_faces(
    world: &World,
    body: BodyId,
    imprinted: &Imprinted,
    barriers: &BTreeSet<EdgeId>,
    size: f64,
) -> BTreeMap<FaceId, [bool; 2]> {
    let is_strip = |f: FaceId| imprinted.strips.binary_search(&f).is_ok();
    let mut growth = BTreeMap::new();
    for f in world.body(body).faces().filter(|f| !is_strip(f.id())) {
        let original = imprinted.origin.get(&f.id()).copied().unwrap_or(f.id());
        for lane in f.lanes() {
            let edge = lane.edge();
            if barriers.contains(&edge.id())
                || !edge.lanes().any(|o| o.face().id() != f.id() && is_strip(o.face().id()))
            {
                continue;
            }
            let sectors = growth.entry(original).or_insert([false; 2]);
            wall::add_sector(sectors, edge, size);
        }
    }
    growth
}

/// Merges the regions of a piece that stayed on both sides of a cut: a cut between two regions of one piece bounds no
/// face. It is what a face grown from the search leaves on the continuation of its surface beyond its rim, wherever
/// that continuation runs on over the band: a plane cuts a cylinder in a whole ellipse, whose part beyond the round it
/// ends on runs across the band of a chamfer, and a plane along the axis of a round (the end of a column the round
/// passes) cuts it along its length up to an end of the band, beyond the part where the face that grew borders it. The
/// round borders that part of the cut nowhere. The regions are merged as faces side by side on one surface after a
/// boolean ([`OperationsWorld::merge_faces_along`]): their loops aligned where the surface is periodic (a round on a
/// torus), and the vertices the cut left on the rim of the band gone with it. Runs after the choice of the regions,
/// which keeps both sides of such a cut; `faces` keeps the regions that remain.
///
/// # Cost
/// O(lanes of the regions · log) to find the cuts; where there is one, the merge along them.
fn merge_regions_of_one_piece(world: &mut World, faces: &mut Vec<(usize, FaceId)>) {
    let piece_of: BTreeMap<FaceId, usize> = faces.iter().map(|&(piece, face)| (face, piece)).collect();
    let mut cuts: Vec<EdgeId> = faces
        .iter()
        .flat_map(|&(piece, face)| {
            let piece_of = &piece_of;
            world.face(face).lanes().filter_map(move |lane| {
                let other = lane.partner()?.face().id();
                (other != face && piece_of.get(&other) == Some(&piece)).then(|| lane.edge().id())
            })
        })
        .collect();
    if cuts.is_empty() {
        return;
    }
    cuts.sort_unstable();
    cuts.dedup();
    world.merge_faces_along(&cuts);
    faces.retain(|&(_, face)| world.faces().try_get(face).is_some());
}

/// Merges the continuation `extension` of the edge `x` over [t0, t1] back into the piece of `x` (after the splits, `x`
/// may be split at a corner of another blend and that piece may have gone with a strip) that shares a vertex with it,
/// where nothing else meets them at that vertex: the edge of a face that grew up to the sheet is one edge again. Where
/// the continuation extends `x` across the end of its data (`beyond_data`), the piece takes its curve with the curves
/// of its lanes joined with the continuation there (its curves in the parameter planes moved by whole periods to
/// where the lanes of the piece lie now, which the sewing may have moved), whatever it took at its other end before
/// (an edge continued at both ends); otherwise its curve goes on as it is, and the curves of its lanes are continued
/// over the grown range ([`GeometricAlgorithmsCurve::continued_pcurve`]): a fitted one holds only over the piece.
/// The two Edges stay apart unless the join is regular and its PCurves are verified over the entire grown range. They
/// stay apart at a pole of the Surface of one of the Faces ([`pm_topology::VertexRef::lies_on_a_pole`]), which no PCurve
/// passes: the Vertex there splits the run of Edges.
///
/// # Preconditions
/// `beyond_data` is the extension of `x` the curve of `extension` comes from, if any.
///
/// # Errors
/// [`IntersectionError::NotConverged`] if the curve of a lane has to be fitted over the grown range and cannot.
///
/// # Cost
/// The joins or continuations and an interval check per resulting Lane.
pub(super) fn merge_extension(
    world: &mut World,
    x: EdgeId,
    splits: &[EdgePieces],
    extension: EdgeId,
    (t0, t1): (f64, f64),
    beyond_data: Option<&AcrossTheData>,
) -> Result<(), IntersectionError> {
    let pieces = pieces_of(splits, x);
    let found = world.edge(extension).vertices().find_map(|v| {
        v.edges()
            .map(|e| e.id())
            .find(|&e| e != extension && pieces.contains(&e))
            .map(|e| (v.id(), e))
    });
    let Some((v, piece)) = found else {
        return Ok(());
    };
    if world.vertex(v).edges().count() != 2 || world.vertex(v).lies_on_a_pole() {
        return Ok(());
    }
    let edge = world.edge(piece);
    let at_start = edge.start().map(|s| s.id()) == Some(v);
    let (far, grown, held) = if at_start {
        (t0, (t0, edge.t1()), edge.t1())
    } else {
        (t1, (edge.t0(), t1), edge.t0())
    };
    let mut tol = larger_tolerance(edge.tolerance(), world.edge(extension).tolerance());
    let (curve, pcurves) = if let Some(across) = beyond_data {
        let end = usize::from(!at_start);
        assert!(
            across.extended.end == end,
            "the extension of edge {x:?} across its data lies at its end {}, the piece grows at {end}",
            across.extended.end
        );
        // The curves of the piece as they are now, in the order of its lanes, that of the lanes of the edge: at the
        // other end the piece may have grown across its data already, and keeps that.
        let lanes: Vec<PCurve> = edge.lanes().map(|l| l.pcurve().clone()).collect();
        assert!(
            lanes.len() == 2,
            "a piece of an edge extended across its data has two lanes, got {}",
            lanes.len()
        );
        let current = CurveContinuation {
            curve: edge.curve().clone(),
            pcurves: [lanes[0].clone(), lanes[1].clone()],
        };
        // Extended where the lanes of the piece lie now, up to whole periods of their surfaces: the sewing aligns
        // the loops, which moves the curves of single lanes by periods.
        let Ok(joined) = across.continuation.extended(&current, end, across.extended.reach) else {
            return Ok(());
        };
        (joined.curve, joined.pcurves.to_vec())
    } else {
        let curve = edge.curve().clone();
        let mut pcurves = Vec::with_capacity(edge.lanes().count());
        for lane in edge.lanes() {
            let (pcurve, deviation) = curve.continued_pcurve(lane.face().surface(), lane.pcurve(), grown, held, tol)?;
            tol = larger_tolerance(tol, deviation);
            pcurves.push(pcurve);
        }
        (curve, pcurves)
    };
    // A single replacement must cover both original intervals at its declared tolerance.
    let verified = !exceeds_local_tolerance(tol)
        && edge.lanes().zip(&pcurves).all(|(lane, on)| {
            curve
                .verified_on_surface(lane.face().surface(), on, grown.0, grown.1, Range::point(tol))
                .is_ok()
        });
    if verified {
        world.merge_edges_at_along(v, piece, far, curve, pcurves, tol);
    }
    Ok(())
}

/// Whether an event of `piece` with the face `f` at the point `x` lies where the blend touches the surface of the face
/// along a contact curve: the face lies on the surface of the support of each side `sides` holds
/// ([`super::is_on_a_support`]), and at every place `places` of the point on that surface (one per lane of an edge of
/// the face the point lies on; none where the point has one place there that is not known) the point lies where the
/// blend touches that surface along the contact curve of such a side ([`TracedPiece::touches_along_contact`]), within
/// the tolerance `tol` of the event. Such an event is the touch the construction of the blend knows, and no event of the
/// pair; at another place of a surface that meets itself the same point is one. A place is compared only where the
/// face lies on the surface of the support as that value: on a surface that is only the same set of points, its
/// parameter plane is another one.
///
/// # Preconditions
/// `x` lies on the surface of `f` within `tol`, at each of `places`; `tol` > 0.
///
/// # Cost
/// Per place and side a projection onto the contact curve, and two evaluations of the surface for a place compared.
fn at_its_contact(
    world: &World,
    piece: &TracedPiece,
    (f, sides): (FaceId, [bool; 2]),
    (x, places): (Vec3, &[Vec2]),
    tol: f64,
) -> bool {
    let surface = world.face(f).surface();
    let touches = |place: Option<Vec2>| {
        (0..2).any(|side| {
            let support = world.face(piece.supports[side]).surface();
            let place = place.filter(|_| support == surface);
            sides[side] && piece.touches_along_contact(side, support, (x, place), tol)
        })
    };
    if places.is_empty() {
        touches(None)
    } else {
        places.iter().all(|&uv| touches(Some(uv)))
    }
}

/// The contact curves of the piece `i` on `surface`, the surface of a face on the surface of the support of each side
/// `sides` holds, which the piece is cut with where an event lies away from them ([`at_its_contact`]): per such side
/// whose support has `surface` as its value its contact curve over the range of the piece, as a known branch of the
/// cut, with its curves on the blend and on the surface. The sheet meets the surface along it by its construction,
/// tangentially for a round and across it for a chamfer, on the support, beyond it and beyond the end of the chain
/// alike; the intersection takes it over instead of tracing it, and finds what it meets of the surface elsewhere. The
/// corners of the piece at the ends of the curve join `through` (positions with the indices of their points) where
/// they are not there yet: the ends of an open known branch are hints. The contact curve is taken over the range of
/// the piece, not the curves of its rim on the face: beyond the end of the chain the sheet still touches the surface
/// along it. None for a side whose support lies on the same set of points as another value: its curve on the support
/// lies in another parameter plane.
///
/// # Cost
/// O(uses of the piece), and per side on the surface a pass over `through`.
fn known_contacts(
    world: &World,
    traced: &Traced,
    i: usize,
    (surface, sides): (&Surface, [bool; 2]),
    through: &mut Vec<(Vec3, usize)>,
) -> Vec<IntersectionBranch> {
    let sheet = &traced.sheet;
    let piece = &traced.pieces[i];
    let contact = if piece.blended.contacts_tangential() {
        Contact::Tangential
    } else {
        Contact::Transversal
    };
    // The corners of the piece: the ends of the curves of its rim.
    let corners: BTreeSet<usize> = sheet.pieces[i]
        .loops
        .iter()
        .flatten()
        .flat_map(|u| [sheet.curves[u.curve].start, sheet.curves[u.curve].end])
        .flatten()
        .collect();
    let mut known = Vec::new();
    for (side, _) in sides.iter().enumerate().filter(|&(_, &on)| on) {
        let (Some(curve), Some(support)) = (&piece.contacts[side], world.faces().try_get(piece.supports[side])) else {
            continue;
        };
        if support.surface() != surface {
            continue;
        }
        let (t0, t1) = piece.range;
        // The corner of the piece at an end of the curve, within the tolerances of both.
        let at = |t: f64| {
            let p = curve.curve.eval(t);
            corners.iter().copied().find(|&k| {
                sheet.corners[k]
                    .position
                    .coincides(p, sheet.corners[k].tol + curve.tolerance())
            })
        };
        let ends = match (piece.is_ring(), at(t0), at(t1)) {
            (true, _, _) => BranchEnds::Closed,
            (false, Some(a), Some(b)) => {
                let mut hint = |k: usize| match through.iter().position(|&(_, q)| q == k) {
                    Some(h) => h,
                    None => {
                        through.push((sheet.corners[k].position, k));
                        through.len() - 1
                    }
                };
                BranchEnds::Open(hint(a), hint(b))
            }
            (false, _, _) => continue,
        };
        known.push(IntersectionBranch {
            curve: curve.curve.clone(),
            pcurve_a: curve.on_blend.clone(),
            pcurve_b: curve.on_support.clone(),
            t0,
            t1,
            ends,
            contact,
            deviation: curve.deviation,
        });
    }
    known
}

/// Where the cuts of `piece` with `face`, a face that stands in its strip, start: per edge of the face on a support of
/// the piece whose middle lies inside the strip ([`in_strip`]), the points at which the line across that edge through
/// its middle, in the parameter plane of the face, meets the surface of the piece inside the piece. The foot of such
/// a face goes with the strip, and the piece cuts the surface of the face on one side of the foot: on the face, between
/// its foot and what stays of it (the wall of a boss whose foot lies inside the strip), or on its continuation beyond
/// the foot, up to which the face grows (the wall of a bore under a round that adds material). Such a cut is a ring
/// that no corner of the sheet and no edge that pierces the piece announces. Each start with the direction of the cut
/// there and its parameters on both surfaces ([`GeometricAlgorithmsSurface::branch_near`]). None for a face whose
/// every such line misses the piece: it lies in the wedge of the piece as a whole.
///
/// # Parameters
/// - `world`: the world of the body and the sheet.
/// - `sheet`: the sheet the piece belongs to.
/// - `piece`: the piece whose cuts with the face are sought.
/// - `face`: the face that stands in the strip of the piece.
/// - `band`: the range of the piece on its surface.
/// - `range`: that of the surface of the face the cuts are sought in.
/// - `tol`: the tolerance of the cuts with the face.
///
/// # Errors
/// Those of the intersection of a curve with the surface of the piece.
///
/// # Cost
/// Per edge of the face on a support of the piece a cross section of the piece; per edge inside the strip one
/// intersection of a curve with the surface of the piece.
fn strip_starts(
    world: &World,
    sheet: &Sheet,
    piece: &TracedPiece,
    face: FaceRef<'_>,
    (band, range): (Box2, Box2),
    tol: f64,
) -> Result<Vec<BranchGuess>, IntersectionError> {
    let surface = face.surface();
    let mut starts = Vec::new();
    for lane in face.lanes() {
        let edge = lane.edge();
        if sheet.blended.binary_search(&edge.id()).is_ok() {
            continue;
        }
        let Some(support) = edge
            .lanes()
            .map(|l| l.face().id())
            .find(|g| *g != face.id() && piece.supports.contains(g))
        else {
            continue;
        };
        let middle = (edge.t0() + edge.t1()) / 2.0;
        if !in_strip(world, piece, support, edge.curve().eval(middle)) {
            continue;
        }
        // The line across the edge through its middle, over the range of the face, in the turn of that range.
        let at = lane.pcurve().eval(middle);
        let centre = range.center();
        let (period_u, period_v) = surface.periods();
        let origin = Vec2::new(
            period_u.map_or(at.x, |p| unroll(at.x, centre.x, p)),
            period_v.map_or(at.y, |p| unroll(at.y, centre.y, p)),
        );
        let along = lane.pcurve().derivative(middle);
        let Some(across) = Vec2::new(-along.y, along.x).normalized() else {
            continue;
        };
        let Some(over) = range
            .clip_line(origin, across)
            .filter(|r| r.lo().is_finite() && r.hi().is_finite())
        else {
            continue;
        };
        let (t0, t1) = (over.lo(), over.hi());
        let line = Curve::Surface(Arc::new(SurfaceCurve::new(
            surface.clone(),
            PCurve::Line2(Line2::new(origin, across)),
        )));
        let hits = line.intersect_surface(&piece.blended.surface, t0, t1, band, tol)?;
        for hit in hits.points {
            let on_face = origin + across * hit.t;
            if piece.locate(hit.uv, hit.position, tol) != PiecePlace::Inside {
                continue;
            }
            let of_piece = piece.blended.surface.normal(hit.uv.x, hit.uv.y);
            let of_face = surface.normal(on_face.x, on_face.y);
            let Some(direction) = of_piece.cross(of_face).normalized() else {
                continue;
            };
            starts.push(BranchGuess {
                point: hit.position,
                along: direction,
                uv_a: hit.uv,
                uv_b: on_face,
            });
        }
    }
    Ok(starts)
}

/// The points where the blend of `piece` touches the face `f` beyond a smooth edge of one of its supports without its
/// contact curve crossing that edge: per such edge the point of the edge where the contact curve on that support comes
/// closest to it, within the reach of a touch (see below), if it lies on the blend within `tol`. Such a point lies on
/// both surfaces within the tolerance of their intersection, and they are tangent there: a point of the hints that
/// touches ([`Hints::touching`]).
///
/// The touch of the face beyond a smooth edge. The faces of a smooth edge meet G1, and a contact curve that
/// passes the edge on its support at a distance δ leaves the blend δ²/(2r) off the edge, r its radius, and so off the
/// face beyond, which leaves the support tangentially there: second order. Where that is within the tolerance, the
/// blend touches the face, and their intersection needs the point to pass the tangency. The point is a touch, no cut.
/// Whether the contact curve crosses the edge is first order: crossing, it leaves the face of its support by the depth
/// of the crossing, and the support changes there (phase B), whatever the surfaces deviate.
///
/// The reach of a touch: the blend lies δ²/(2r) above the support at the edge, so it touches the face within the
/// tolerance only where δ is within the reach of the second order ([`TracedPiece::touch_reach`]). Only an edge whose
/// boxes of its spans meet the box of the contact curve grown by the reach is asked at all.
///
/// # Errors
/// [`IntersectionError`] if a closest approach fails (only for values that are not numbers).
///
/// # Cost
/// Per smooth edge between a support and `f` a test of the boxes of its spans; for one that comes within the reach a
/// closest approach of the contact curve to its curve, and where it finds one a projection onto the blend.
fn touches_beyond(world: &World, piece: &TracedPiece, f: FaceId, tol: f64) -> Result<Vec<Vec3>, IntersectionError> {
    // A section that crosses its supports has no second order against them: it cuts the face beyond, or misses it.
    let Some(reach) = piece.touch_reach(tol) else {
        return Ok(Vec::new());
    };
    let mut touches = Vec::new();
    for side in 0..2 {
        let support = piece.supports[side];
        // A ring piece whose contact point is a pole on this side passes no edge there.
        let Some(contact) = &piece.contacts[side] else {
            continue;
        };
        let near = contact.curve.bounding_box(piece.range.0, piece.range.1).expanded(reach);
        for lane in world.face(support).lanes() {
            let edge = lane.edge();
            if !edge.is_smooth() || edge.lane_in(f).is_none() {
                continue;
            }
            let (_, spans) = edge.curve().span_boxes(edge.t0(), edge.t1());
            if !spans.iter().any(|b| b.intersects(&near)) {
                continue;
            }
            let closest = contact
                .curve
                .closest_approach(piece.range, edge.curve(), (edge.t0(), edge.t1()), reach)?;
            let Some((_, s, _)) = closest else {
                continue;
            };
            let on_edge = edge.curve().eval(s);
            match classify(piece.blended.surface.project(on_edge, piece.band()).1, tol) {
                // On the blend within the tolerance: a touch. A distance is not negative.
                Comparison::Less | Comparison::Within => touches.push(on_edge),
                Comparison::Greater => {}
            }
        }
    }
    Ok(touches)
}

/// The corners among `own`, those of the piece `i`, in which its band comes to a point: at the vertex of an end where
/// both contact curves meet the edge ([`PieceEnd::RunOut`] without a side), from which both run on their supports.
/// Beside the point the band lies between them, over its supports alone, and no other face of the body lies there: such
/// a corner is a place where the band meets the faces at the vertex, but no cut of it begins there. A face tangent to
/// the supports at the vertex (the wall two rounds run out on) touches the band in the point, and the intersection of
/// their surfaces about it is made of the tolerances of both.
///
/// # Cost
/// O(uses of the piece) per end that runs out so.
fn pointed_corners(traced: &Traced, i: usize, own: &BTreeSet<usize>) -> BTreeSet<usize> {
    let sheet = &traced.sheet;
    let on_supports = |k: usize| {
        let mut meeting = sheet.pieces[i]
            .loops
            .iter()
            .flatten()
            .map(|u| &sheet.curves[u.curve])
            .filter(|c| [c.start, c.end].contains(&Some(k)));
        meeting.all(|c| matches!(c.kind, SheetCurveKind::Contact(..)))
    };
    let vertices = traced.ends[i].iter().filter_map(|end| match end {
        PieceEnd::RunOut(v, None) => Some(*v),
        _ => None,
    });
    vertices
        .flat_map(|v| {
            own.iter()
                .copied()
                .filter(move |&k| sheet.corners[k].on == CornerOn::Vertex(v))
        })
        .filter(|&k| on_supports(k))
        .collect()
}

/// The supports of the pieces joined to piece `i` at a cross curve, without its own; and where a cross curve of the
/// piece ends at a vertex of the body whose edges are all smooth (the support changes through it, B2), every face at
/// that vertex: they continue the supports tangentially there and touch the piece only in that corner.
fn joined_supports(world: &World, traced: &Traced, i: usize) -> BTreeSet<FaceId> {
    let sheet = &traced.sheet;
    let crosses: BTreeSet<usize> = sheet.pieces[i]
        .loops
        .iter()
        .flatten()
        .map(|u| u.curve)
        .filter(|&c| matches!(sheet.curves[c].kind, SheetCurveKind::Cross))
        .collect();
    let mut out = BTreeSet::new();
    let own = &traced.pieces[i].supports;
    for &c in &crosses {
        for k in [sheet.curves[c].start, sheet.curves[c].end].into_iter().flatten() {
            let CornerOn::Vertex(v) = sheet.corners[k].on else {
                continue;
            };
            // The edges of the body at the vertex; the curves of the sheet there have no lanes yet.
            let vertex = world.vertex(v);
            if vertex.edges().all(|e| e.is_smooth() || e.lanes().next().is_none()) {
                out.extend(vertex.faces().map(|f| f.id()).filter(|f| !own.contains(f)));
            }
        }
    }
    for (j, piece) in traced.pieces.iter().enumerate() {
        let joined = j != i
            && sheet.pieces[j]
                .loops
                .iter()
                .flatten()
                .any(|u| crosses.contains(&u.curve));
        if joined {
            out.extend(
                piece
                    .supports
                    .iter()
                    .copied()
                    .filter(|f| !traced.pieces[i].supports.contains(f)),
            );
        }
    }
    out
}

impl RimUses {
    /// The indices of the sheet pieces, once per use.
    fn pieces(&self) -> impl Iterator<Item = usize> + '_ {
        self.uses.iter().flatten().map(|&(p, _)| p)
    }

    /// The bands the Curve bounds, including the band closed by an end Face.
    fn blends<'a>(&'a self, traced: &'a Traced) -> impl Iterator<Item = usize> + 'a {
        self.pieces().filter_map(|p| traced.blend_of(p))
    }

    /// The sheet piece responsible for the imprint. End Faces close
    /// a band. A corner's own contacts belong to that corner piece.
    fn owner(&self, traced: &Traced) -> usize {
        self.blends(traced)
            .next()
            .or_else(|| self.pieces().next())
            .expect("a Curve bounding a strip has a use")
    }

    /// Whether both sides of the Curve are used by the sheet.
    fn shared(&self) -> bool {
        self.uses[1].is_some()
    }

    /// The blend and the direction of the sheet Lane replacing the support along this imprint.
    fn boundary(&self, traced: &Traced) -> StripBoundary {
        StripBoundary {
            owner: self.owner(traced),
            replacement: self.uses[0].map(|(_, d)| d),
        }
    }

    /// A chord meets its supports transversely. Its contact Edges stay sharp.
    fn bounds_chord(&self, traced: &Traced) -> bool {
        self.pieces().any(|p| {
            traced
                .pieces
                .get(p)
                .is_some_and(|piece| !piece.blended.contacts_tangential())
        })
    }
}

/// Whether the two bands that share the cross section along `edge` are tangent to each other along it, what its flag
/// records.
///
/// By construction where every band at it is the arc of a ball of one radius along its whole piece
/// ([`pm_geometry::BlendSection::constant_size`]): both are there the envelope of balls of that radius, whose normal
/// is the radius of the arc they share, and so is the corner face of such bands, whose ball is theirs. They share the
/// arc within the tolerance of their joint, so that their normals may differ by more than a measurement admits. Not
/// for a constant width, whose ball changes its radius with the opening of the supports, nor for a conic or another
/// curve of the section, whose normal is not its radius. Otherwise by measurement
/// ([`FaceAlgorithmsEdgeRef::joins_smoothly_along`]): where the radius changes at a rate that jumps at the section, or
/// at one rate where the path of the balls changes its curvature, the bands are tangent at both contact points and
/// open between them; two chords are tangent where their planes agree.
///
/// # Cost
/// O(1) between constant bands, that of the measurement otherwise.
fn joins_across_the_section(edge: EdgeRef<'_>) -> bool {
    let rolled = edge.faces().all(|face| match face.blend() {
        Some(BlendKind::Section(section, _)) => section.constant_size().is_some(),
        Some(BlendKind::Corner) => true,
        Some(BlendKind::End) | None => false,
    });
    rolled || edge.joins_smoothly_along(super::CONVEXITY_SAMPLES)
}

/// The contact curve that the continuation across a smooth edge `c` ([`SheetCurveKind::ExtensionAcross`]) ends: the
/// one on the face beyond the smooth edge that ends at a corner of `c`. None for any other curve.
///
/// # Cost
/// O(curves of the sheet).
fn across_contact(sheet: &super::sheet::Sheet, c: &super::sheet::SheetCurve) -> Option<usize> {
    let SheetCurveKind::ExtensionAcross(_, [(onto, _), _]) = &c.kind else {
        return None;
    };
    let ends = [c.start, c.end];
    sheet.curves.iter().position(|d| {
        matches!(&d.kind, SheetCurveKind::Contact(face, _) if face == onto)
            && [d.start, d.end].iter().any(|k| k.is_some() && ends.contains(k))
    })
}

/// The failure of an intersection of the piece of `edge` with `partner`.
fn failed(edge: EdgeId, partner: SewPartner, why: IntersectionError) -> BlendError {
    BlendError::IntersectionFailed(BlendCell::Blend(edge), partner, why)
}

/// The range of a piece in the parameters of its blend surface: its range of u and the whole range of its cross
/// section.
fn piece_region(piece: &super::trace::TracedPiece) -> Box2 {
    piece.blended.surface_region(piece.range, piece.blended.section_range())
}

/// The piece of the (split) edge `edge` between the vertices `start` and `end`, in either direction, that the point
/// `on` of its curve lies on: of a ring split at these two vertices, one of its two pieces. Empty where the edge is
/// split once more between them: a corner of another blend lies on the stretch.
///
/// # Cost
/// O(pieces); a projection per piece between the vertices.
fn piece_between(
    world: &World,
    splits: &[EdgePieces],
    edge: EdgeId,
    (start, end): (Option<VertexId>, Option<VertexId>),
    on: Vec3,
) -> Option<EdgeId> {
    pieces_of(splits, edge).into_iter().find(|&e| {
        let x = world.edge(e);
        let (s, t) = (x.start().map(|v| v.id()), x.end().map(|v| v.id()));
        let is_between = (s == start && t == end) || (s == end && t == start);
        is_between && classify(x.project(on).1, x.tolerance()) != Comparison::Greater
    })
}

/// The edge itself or the pieces it was split into, in the direction of its curve: the splits in the order they
/// happened, each replacing its edge (which keeps its ID for the first piece) by its pieces.
pub(super) fn pieces_of(splits: &[EdgePieces], edge: EdgeId) -> Vec<EdgeId> {
    let mut out = vec![edge];
    for split in splits {
        if let Some(at) = out.iter().position(|&e| e == split.edge) {
            out.splice(at..=at, split.pieces.iter().copied());
        }
    }
    out
}

/// The edges that the curves of a sheet became in the world, with the splits of these edges since.
///
/// A curve along an edge of the body has a part of that edge, which was split at the corners of the sheet before
/// ([`piece_between`]), and the first part of a split edge keeps its ID ([`EdgePieces`]). So only the splits since then
/// tell the parts of a curve: with those before as well, a first part would stand for the whole edge.
///
/// Invariant: `splits` holds no split from before the curves had their edges. Established by [`boundary`], which takes
/// the edges after the splits at the corners of the sheet and notes the later ones.
struct CurveEdges {
    /// Per curve of the sheet its edge.
    edges: Vec<EdgeId>,
    /// The splits since the curves have these edges, in the order they happened.
    splits: Vec<EdgePieces>,
}

impl CurveEdges {
    /// The edge of the curve `curve` of the sheet or the parts it was split into, in its direction.
    ///
    /// # Cost
    /// O(splits).
    fn parts(&self, curve: usize) -> Vec<EdgeId> {
        pieces_of(&self.splits, self.edges[curve])
    }
}

/// The edge before the splits that `piece` is or is a part of: the counterpart of [`pieces_of`].
pub(super) fn whole_of(splits: &[EdgePieces], piece: EdgeId) -> EdgeId {
    splits
        .iter()
        .rev()
        .fold(piece, |e, split| if split.pieces.contains(&e) { split.edge } else { e })
}

/// The vertices of the faces of the body whose boxes, grown by their tolerance, meet the boxes of the points.
fn near_vertices(world: &World, faces: &[FaceId], points: &[SewPoint]) -> Vec<VertexId> {
    // The points with their tolerances, and the box that holds them: a vertex farther from it than the largest of the
    // tolerances and its own is near none of the points.
    if points.is_empty() {
        return Vec::new();
    }
    let reaches: Vec<(Vec3, f64)> = points.iter().map(|p| (p.position, floored_tolerance(p.tol))).collect();
    let widest = reaches.iter().fold(0.0, |most, &(_, tol)| {
        larger_exact(
            most,
            tol,
            "tolerances of points, the largest of which bounds the reach of all; a tie changes nothing",
        )
    });
    let around = Box3::from_points(reaches.iter().map(|&(p, _)| p));
    let mut out = BTreeSet::new();
    for &f in faces {
        if !world.faces().try_get(f).is_some() {
            continue;
        }
        for l in world.face(f).lanes() {
            let Some(v) = l.start_vertex() else {
                continue;
            };
            if out.contains(&v.id()) {
                continue;
            }
            let (at, tolerance) = (v.point(), v.tolerance());
            let may_be_near =
                match compare_with_tolerance(around.distance_to(at), widest + tolerance, LINEAR_RESOLUTION) {
                    Comparison::Greater => false,
                    Comparison::Less | Comparison::Within => true,
                };
            if may_be_near && reaches.iter().any(|&(p, tol)| p.coincides(at, tol + tolerance)) {
                out.insert(v.id());
            }
        }
    }
    out.into_iter().collect()
}

/// C2, the events of the rims of the sheet on its pieces: every curve of the sheet against every piece of a blend
/// whose box it meets, except the curves of the piece itself, of the pieces joined to it at a cross curve (they meet
/// it there), those that lie on the faces `passed[i]` the piece passes ([`SheetCurveKind::lies_on_any`]) and those that
/// bound no piece (the extension of an edge no piece ends on). Every
/// point inside the curve and inside the piece becomes a point of the table on the edge of the curve, but where the
/// curve lies on a face on the surface of a support of the piece (`on_supports[i]`, with the sides whose supports'
/// surfaces it lies on) and the point lies where the blend touches that surface along a contact curve, at the place of
/// the curve there ([`at_its_contact`]): a contact curve on a support of the piece meets the piece where it crosses the
/// contact curve of the piece there, a corner from B6; an edge of a support, or its continuation beyond its vertex,
/// meets it where it crosses that contact curve, a corner from B2 or the end of the continuation. The points per
/// (piece, curve), each question asked once: the hints of the cuts of the piece with the faces on whose surfaces the
/// curves lie (stage 1) and with the pieces of the curves (stage 3). The pairs are asked side by side, up to the first
/// that fails in their order, and taken in that order, so that the table and the failure are those of the serial order.
///
/// # Errors
/// [`BlendError::IntersectionFailed`].
///
/// # Cost
/// One intersection of a curve and a surface per piece and curve whose boxes meet, on the threads of the pool; per point
/// of a curve on the surface of a support a projection onto each contact curve of the piece on it.
fn rim_events(
    world: &World,
    traced: &Traced,
    bands: &[SewingBand],
    (on_supports, passed): (&[OnSupports], &[Vec<FaceId>]),
    curve_edges: &[EdgeId],
    points: &mut Vec<SewPoint>,
) -> Result<BTreeMap<(usize, usize), Vec<usize>>, BlendError> {
    let sheet = &traced.sheet;
    let rims = &traced.rims;
    let boxes: Vec<Box3> = sheet
        .curves
        .iter()
        .map(|c| c.curve.bounding_box(c.t0, c.t1).expanded(c.tol))
        .collect();
    let pairs: Vec<(usize, usize)> = (0..traced.pieces.len())
        .flat_map(|i| (0..sheet.curves.len()).map(move |k| (i, k)))
        .filter(|&(i, k)| {
            boxes[k].intersects(&bands[i].space)
                && rims[k].pieces().next().is_some()
                && !rims[k]
                    .blends(traced)
                    .any(|j| j == i || !bands[j].crosses.is_disjoint(&bands[i].crosses))
                && !sheet.curves[k].kind.lies_on_any(world, &passed[i])
        })
        .collect();
    // Whether the point `x` of the curve `k` at `t` lies where the piece `i` touches the surface of a face the curve
    // lies on along a contact curve, at the place of the curve there.
    let touch = |(i, k): (usize, usize), t: f64, x: Vec3| {
        let c = &sheet.curves[k];
        c.kind.faces_on(world).any(|(g, on)| {
            on_supports[i].get(&g).is_some_and(|&sides| {
                let at = on.map(|pcurve| pcurve.eval(t));
                at_its_contact(world, &traced.pieces[i], (g, sides), (x, at.as_slice()), c.tol)
            })
        })
    };
    // The intersection of the curve `k` with the piece `i`. A curve of the sheet lying on the piece over its whole
    // range lies along a contact curve of the piece where it lies on the surface of that support, the touch, and has
    // no event (none, the contact curve of a neighbour at a mitre on their common support). Any other fails as it
    // failed when the intersection gave no section on a blend surface: the sewing has no events for it yet.
    let asked = map_slots_until(
        Module::Operations,
        &pairs,
        |&(i, k)| {
            let (surface, c) = (&traced.pieces[i].blended.surface, &sheet.curves[k]);
            let x = c.curve.intersect_surface(surface, c.t0, c.t1, bands[i].region, c.tol)?;
            if whole_section_within(&x, (c.t0, c.t1), surface).is_none() {
                return Ok(Some(x));
            }
            let middle = c.curve.eval((c.t0 + c.t1) / 2.0);
            if touch((i, k), (c.t0 + c.t1) / 2.0, middle) {
                Ok(None)
            } else {
                Err(IntersectionError::Unsupported(middle))
            }
        },
        Result::is_err,
    );
    let mut asked = asked.into_iter();
    let mut events: BTreeMap<(usize, usize), Vec<usize>> = BTreeMap::new();
    for &(i, k) in &pairs {
        let (piece, c) = (&traced.pieces[i], &sheet.curves[k]);
        let fail = |why| {
            let j = rims[k].pieces().min().expect("a rim on another band bounds a piece");
            failed(piece.edge, SewPartner::Sheet(sheet.pieces[j].cell), why)
        };
        let Some(x) = asked
            .next()
            .expect("every pair up to the first that fails is asked")
            .map_err(fail)?
        else {
            continue;
        };
        for p in x.points {
            let place = piece.locate(p.uv, p.position, c.tol);
            if place != PiecePlace::Outside && !touch((i, k), p.t, p.position) {
                points.push(SewPoint {
                    position: p.position,
                    tol: c.tol,
                    vertex: None,
                    on_edge: Some((curve_edges[k], p.t)),
                    hint: place == PiecePlace::Inside,
                });
                events.entry((i, k)).or_default().push(points.len() - 1);
            }
        }
    }
    Ok(events)
}

/// The pieces of the curves of the sheet in the wedge of another piece: at every event of a curve on a piece (see
/// [`rim_events`]) that is no corner at an end of the curve (by its group, after C3), the piece of the curve on the
/// side of the event that lies inside the wedge of that piece. Such a
/// piece is no rim: the face it bounds is rerouted across it in C5 like across its strip, and no piece of the sheet
/// stays beside it in C6.
///
/// Which side that is: between pieces whose chains end at the same vertex (a mitre), the side towards the end of the
/// range of the piece of the curve beyond that vertex, for a contact curve (inside or beyond its support), whose
/// parameter is that of its blend. That part of the sheet lies beyond the mitre and goes in C6 by its free rims.
/// Elsewhere the local rule of C2, stage 2, for two cuts on a face: the side to which the curve runs towards the edge
/// of the other piece.
///
/// # Cost
/// O(pieces of the curve) per event, one tangent and one normal.
fn wedged(
    world: &World,
    traced: &Traced,
    events: &BTreeMap<(usize, usize), Vec<usize>>,
    points: &[SewPoint],
    curve_edges: &CurveEdges,
    edge_ranges: &[(f64, f64)],
) -> BTreeSet<EdgeId> {
    let sheet = &traced.sheet;
    let rims = &traced.rims;
    let mut out = BTreeSet::new();
    for (&(i, k), found) in events {
        let c = &sheet.curves[k];
        // The ends of the range of the piece of the curve at vertices where the chain of piece i ends too, with the
        // parameter there.
        let mitre_ends: Vec<(usize, f64)> = if matches!(c.kind, SheetCurveKind::Contact(..) | SheetCurveKind::Off(..)) {
            rims[k]
                .pieces()
                .filter(|&j| j != i && j < traced.pieces.len())
                .flat_map(|j| {
                    let (a, b) = traced.pieces[j].range;
                    mitre_ends(&traced.ends[j], &traced.ends[i]).map(move |(e, _)| (e, if e == 0 { a } else { b }))
                })
                .collect()
        } else {
            Vec::new()
        };
        // The vertices of the corners at the ends of the curve, after C3.
        let ends = [c.start, c.end].map(|k| k.and_then(|k| points[k].vertex));
        for &q in found {
            let point = &points[q];
            let (_, t) = point.on_edge.expect("an event lies on the edge of its curve");
            let v = point.vertex.expect("every point has its vertex after C3");
            // An event in the group of a corner at an end of the curve is that corner: the curve meets the piece only
            // where it ends, and enters no wedge there.
            if ends.contains(&Some(v)) {
                continue;
            }
            // Beyond the contact curves of piece i its wedge ends.
            let (a, b) = traced.pieces[i].range;
            let u = traced.pieces[i].blended.section_through(point.position, (a + b) / 2.0);
            if u.is_ok_and(|u| beyond_contacts_at(traced, i, u, edge_ranges[i])) {
                continue;
            }
            // At a mitre the end nearest to the event: two edges that close a loop meet in a mitre at either end.
            let nearest = mitre_ends.iter().min_by(|p, q| {
                compare_exact(
                    (p.1 - t).abs(),
                    (q.1 - t).abs(),
                    "distances in parameter from one event, the nearer end of which wins; a tie keeps the first",
                )
            });
            let forward = match nearest {
                Some(&(e, _)) => e == 1,
                None => {
                    let side = side_of_edge(traced, i, point.position);
                    match toward_wedge(&traced.pieces[i], c.curve.derivative(t), side) {
                        Comparison::Greater => true,
                        Comparison::Less => false,
                        // The curve leaves the event along the rim of the wedge: on neither side within the
                        // tolerance, it enters the wedge with neither of its pieces there.
                        Comparison::Within => continue,
                    }
                }
            };
            let next = curve_edges.parts(k).into_iter().find(|&e| {
                let x = world.edge(e);
                let at = if forward { x.start() } else { x.end() };
                at.is_some_and(|w| w.id() == v)
            });
            out.extend(next);
        }
    }
    out
}

/// C2, stage 3: every pair of pieces of different edges whose boxes meet and that share no cross curve nor mitre, cut
/// along the branches through the places where the rims of each meet the other (`events`, see [`rim_events`]), the
/// corners and the crossings of their contact curves beyond the faces ([`contact_crossings`]) at which both touch one
/// face as points that touch, and the circles in which both end ([`common_cross_sections`]) as known branches; the
/// parts inside both stay. Returns the places of stage 2, where a cut of one piece with a face meets the other piece,
/// at which [`split_cuts`] splits the cuts once C3 has grouped the points. `on_supports` are per piece the faces on
/// the surfaces of its supports ([`at_its_contact`]).
///
/// # Errors
/// [`BlendError::IntersectionFailed`].
fn cut_pieces(
    world: &World,
    traced: &Traced,
    bands: &[SewingBand],
    events: &BTreeMap<(usize, usize), Vec<usize>>,
    on_supports: &[OnSupports],
    points: &mut Vec<SewPoint>,
    cuts: &mut Vec<SewCut>,
) -> Result<Vec<CutPlace>, BlendError> {
    let mut places: Vec<CutPlace> = Vec::new();
    let face_cuts = cuts.len();
    let n = traced.pieces.len();
    let pairs: Vec<((usize, usize), PairCut)> = (0..n)
        .flat_map(|i| (i + 1..n).map(move |j| (i, j)))
        .map(|(i, j)| ((i, j), PairCut::of(world, traced, bands, (i, j))))
        .collect();
    // The crossings of stage 2 of the pairs that are cut, all asked at once and taken in the order of the pairs; none
    // behind the first that fails, where the loop below stops.
    let to_cut: Vec<(usize, usize)> = pairs
        .iter()
        .filter(|(_, how)| *how == PairCut::Cut)
        .map(|&(pair, _)| pair)
        .collect();
    let with_faces = &cuts[..face_cuts];
    let regions = |(i, j): (usize, usize)| [(bands[i].region, bands[i].space), (bands[j].region, bands[j].space)];
    let asked = map_slots_until(
        Module::Operations,
        &to_cut,
        |&pair| crossings_of_face_cuts(world, traced, on_supports, with_faces, pair, regions(pair)),
        Result::is_err,
    );
    let mut crossings = asked.into_iter();
    for ((i, j), how) in pairs {
        match how {
            PairCut::Apart => continue,
            PairCut::Joined => {
                #[cfg(any(test, feature = "verify-special-cases"))]
                if verifies_special_cases() {
                    joined_pieces_share_no_cut(world, traced, events, points, (i, j), bands);
                    let with = (traced, on_supports);
                    joined_pieces_cross_no_face_cut(world, with, &cuts[..face_cuts], points, (i, j), regions((i, j)));
                }
                continue;
            }
            PairCut::Cut => {}
        }
        let (a, b) = (&traced.pieces[i], &traced.pieces[j]);
        let mut through = shared_points(&traced.sheet, events, points, (i, j), bands);
        // The crossings of stage 2: where a cut of one piece with a face of the body meets the other piece, the
        // cut of both pieces meets that face; both cuts are split there. Every crossing on the other piece or on
        // its rim is a point of the table and a place of the cut, also one at an end of the cut: C3 groups it with
        // that end where they lie within their tolerances (3·10⁻⁷ mm at the round of three edges at r = 7, where
        // the cut ends at an edge of the face that the other piece meets too), and a place in the group of an end
        // splits nothing ([`split_cuts`]).
        let found = crossings
            .next()
            .expect("every pair cut up to the first whose crossings fail has its crossings")?;
        for crossing in found {
            match crossing {
                Crossing::AtEnd(end) => {
                    if !through.iter().any(|&(_, q)| q == end) {
                        through.push((points[end].position, end));
                    }
                }
                Crossing::At {
                    cut,
                    t,
                    position,
                    tol,
                    inside,
                } => {
                    points.push(SewPoint {
                        position,
                        tol,
                        vertex: None,
                        on_edge: None,
                        hint: inside,
                    });
                    if inside {
                        through.push((position, points.len() - 1));
                    }
                    places.push(CutPlace {
                        cut,
                        t,
                        point: points.len() - 1,
                    });
                }
            }
        }
        let Some(x) = cut_of_two_pieces(world, traced, (i, j), bands, &through, points)? else {
            continue;
        };
        for branch in x.branches {
            if !lies_inside_both(&branch, a, b) {
                continue;
            }
            let tol = branch.tolerance();
            let ends = match branch.ends {
                BranchEnds::Closed => None,
                BranchEnds::Open(p, q) => Some([p, q].map(|k| {
                    let point = &x.points[k];
                    match point.hint {
                        Some(h) if h < through.len() => through[h].1,
                        // An end at a point of no hint, or at a crossing of the contact curves beyond the faces,
                        // which has no sewing point yet: a point of its own here.
                        Some(_) | None => {
                            points.push(SewPoint {
                                position: point.position,
                                tol,
                                vertex: None,
                                on_edge: None,
                                hint: true,
                            });
                            points.len() - 1
                        }
                    }
                })),
            };
            cuts.push(SewCut {
                piece: i,
                other: SewOther::Piece(j),
                curve: branch.curve,
                on_piece: branch.pcurve_a,
                on_other: branch.pcurve_b,
                surfaces: [a.blended.surface.clone(), b.blended.surface.clone()],
                t0: branch.t0,
                t1: branch.t1,
                ends,
                deviation: tol,
                edge: None,
                own: None,
            });
        }
    }
    triple_points(traced, bands, &cuts[face_cuts..], face_cuts, points, &mut places)?;
    Ok(places)
}

/// What C2, stage 3 does with a pair of pieces ([`cut_pieces`]).
#[derive(Clone, Copy, Debug, PartialEq)]
enum PairCut {
    /// Their boxes miss each other, or they end at their mitre, which they share as a curve of the sheet: that is
    /// their cut.
    Apart,
    /// They are joined closely ([`joined_closely`]): they share no cut.
    Joined,
    /// They are cut against each other.
    Cut,
}

impl PairCut {
    /// What stage 3 does with the pieces `i` and `j` of `traced`, with their `bands`.
    ///
    /// # Cost
    /// A test of two boxes, an intersection of the sets of curves of both bands and, where they share no mitre, the
    /// test whether they are joined closely.
    fn of(world: &World, traced: &Traced, bands: &[SewingBand], (i, j): (usize, usize)) -> Self {
        if !bands[i].space.intersects(&bands[j].space)
            || bands[i]
                .curves
                .intersection(&bands[j].curves)
                .any(|&c| matches!(traced.sheet.curves[c].kind, SheetCurveKind::Mitre))
        {
            Self::Apart
        } else if joined_closely(world, traced, bands, i, j) {
            Self::Joined
        } else {
            Self::Cut
        }
    }
}

/// What a cut of a piece with a face of the body does at the other piece of a pair ([`crossings_of_face_cuts`]).
#[derive(Clone, Copy, Debug, PartialEq)]
enum Crossing {
    /// The cut meets the other piece at an end of it, a point of the table already, its index: both ends of a cut
    /// that lies within the tolerance of the other piece over its whole range, and the end a tangential hit belongs
    /// to ([`SewCut::end_of_touch`]).
    AtEnd(usize),
    /// The cut meets the other piece, inside it or on its rim: a point of the table of its own, and a place of the
    /// cut.
    At {
        /// The index of the cut among the cuts with the faces.
        cut: usize,
        /// The parameter of the cut there.
        t: f64,
        /// The point.
        position: Vec3,
        /// The tolerance of the point, the deviation of the cut.
        tol: f64,
        /// Whether it lies inside the other piece, not on its rim.
        inside: bool,
    },
}

/// The crossings of stage 2 for the pieces `i` and `j`: where a cut of one of them with a face of the body
/// (`face_cuts`) meets the other, in the order of the cuts and of the hits along each. `regions` are, for `i` and for
/// `j`, the band of the piece and its box in space. A cut whose box misses the box of the other piece has none. A cut
/// lies on the surface of its face: where that face lies on the surface of a support of the other piece
/// (`on_supports`), a hit at the contact curve on that surface is the touch the construction of the blend knows
/// ([`at_its_contact`]), as for an edge of the body that meets a piece there. The touch lies on the rim of the other
/// piece, never inside it: a hit found inside, within the zone of the touch but off the rim by more than the
/// tolerance of the cut, is no crossing of its own: it is the end of the cut that a tangential hit belongs to
/// ([`SewCut::end_of_touch`]), or else the place where the contact curve crosses the cut, an event of that rim already.
/// A hit found on the rim is a point of the rim as any.
///
/// # Errors
/// [`BlendError::IntersectionFailed`] where the intersection of a cut with the surface of the other piece fails.
///
/// # Cost
/// Per cut of one of the two pieces with a face one intersection of a curve and a surface; per hit on a face on the
/// surface of a support of the other piece a projection onto its contact curve.
fn crossings_of_face_cuts(
    world: &World,
    traced: &Traced,
    on_supports: &[OnSupports],
    face_cuts: &[SewCut],
    (i, j): (usize, usize),
    regions: [(Box2, Box3); 2],
) -> Result<Vec<Crossing>, BlendError> {
    let (a, b) = (&traced.pieces[i], &traced.pieces[j]);
    let [(ri, si), (rj, sj)] = regions;
    let mut crossings = Vec::new();
    for (k, cut) in face_cuts.iter().enumerate() {
        let (other, other_index, other_region, other_box) = match cut.piece {
            p if p == i => (b, j, rj, &sj),
            p if p == j => (a, i, ri, &si),
            _ => continue,
        };
        // The face of the cut, with the sides of the other piece on whose supports' surfaces it lies.
        let on_support = match cut.other {
            SewOther::Face(f) => on_supports[other_index].get(&f).map(|&sides| (f, sides)),
            SewOther::Piece(_) => None,
        };
        if !cut.curve.bounding_box(cut.t0, cut.t1).intersects(other_box) {
            continue;
        }
        let x = match cut.curve.intersect_surface_knowing(
            &other.blended.surface,
            (cut.t0, cut.t1),
            other_region,
            cut.deviation,
            &cut.carriers(),
            &|| None,
        ) {
            // The cut lies within the tolerance of the other piece over its whole range: a stretch of it shorter than
            // the band in which that piece touches the face of the cut along its contact curve (4.4·10⁻³ mm at the
            // vertex of the round of two edges at r = 13.2, in a band of 1.6·10⁻²). It meets the other piece at its
            // ends as anywhere: they are the places, and nothing splits it.
            Ok(x) if cut.lies_wholly_within(&x, &other.blended.surface) => {
                crossings.extend(cut.ends.into_iter().flatten().map(Crossing::AtEnd));
                continue;
            }
            Ok(x) => x,
            Err(why) => return Err(failed(a.edge, SewPartner::Sheet(BlendCell::Blend(b.edge)), why)),
        };
        for p in x.points {
            let place = other.locate(p.uv, p.position, cut.deviation);
            if place == PiecePlace::Outside {
                continue;
            }
            if place == PiecePlace::Inside
                && let Some(end) = cut.end_of_touch(&p, &other.blended.surface, other_region)
            {
                crossings.push(Crossing::AtEnd(end));
                continue;
            }
            // A hit inside the piece at the touch along its contact curve lies on its rim, where the contact curve
            // crosses the cut: that rim event stands for it. A hit on the rim is a point of the rim as any.
            let touch = place == PiecePlace::Inside
                && on_support.is_some_and(|support| {
                    let at = cut.on_other.eval(p.t);
                    let tol = floored_tolerance(cut.deviation);
                    at_its_contact(world, other, support, (p.position, &[at]), tol)
                });
            if touch {
                continue;
            }
            crossings.push(Crossing::At {
                cut: k,
                t: p.t,
                position: p.position,
                tol: cut.deviation,
                inside: place == PiecePlace::Inside,
            });
        }
    }
    Ok(crossings)
}

/// The points the pieces `i` and `j` are known to share before they are cut against each other, each with its index
/// in the table: the ends of the curves of the sheet that bound both (the curves of each in `bands`), the corners
/// both share ([`shared_corners`]), and the places where a rim of one meets the other inside it (`events`, see
/// [`rim_events`]; of `points` those that are hints).
///
/// # Cost
/// O(curves of both · their events).
fn shared_points(
    sheet: &Sheet,
    events: &BTreeMap<(usize, usize), Vec<usize>>,
    points: &[SewPoint],
    (i, j): (usize, usize),
    bands: &[SewingBand],
) -> Vec<(Vec3, usize)> {
    let (ci, cj) = (&bands[i].curves, &bands[j].curves);
    let mut through: Vec<(Vec3, usize)> = Vec::new();
    for &c in ci.intersection(cj) {
        for k in [sheet.curves[c].start, sheet.curves[c].end].into_iter().flatten() {
            through.push((sheet.corners[k].position, k));
        }
    }
    for k in shared_corners(sheet, ci, cj) {
        if !through.iter().any(|&(_, x)| x == k) {
            through.push((sheet.corners[k].position, k));
        }
    }
    for (rims, other) in [(ci, j), (cj, i)] {
        for &rim in rims {
            for &q in events.get(&(other, rim)).into_iter().flatten() {
                if points[q].hint {
                    through.push((points[q].position, q));
                }
            }
        }
    }
    through
}

/// Where the cut of the pieces `i` and `j` starts whose strips on a common support lie over each other: where the
/// contact curve of one on that support lies, at the middle of its range, inside the strip of the other
/// ([`in_strip`]), the bands cross above it, and the cross section of the other through that point meets the surface
/// of the first there. The points of that cross section on the surface of the first inside both pieces, each with
/// the direction of the cut there and its parameters on the surfaces of `i` and `j`
/// ([`GeometricAlgorithmsSurface::branch_near`]). Two rounds whose contact curves cross on the support share that
/// crossing as a corner, and their cut runs through it; two whose contact curves run side by side in the wrong order
/// (both rims of a disc rounded beyond its half height) share no point any curve of the sheet names.
///
/// # Errors
/// Those of the intersection of a curve with a surface.
///
/// # Cost
/// Per common support and piece a cross section through a point; per overlap one intersection of a curve with a
/// surface.
fn overlap_starts(
    world: &World,
    traced: &Traced,
    (i, j): (usize, usize),
) -> Result<Vec<BranchGuess>, IntersectionError> {
    let mut starts = Vec::new();
    for (over, under, swapped) in [(i, j, false), (j, i, true)] {
        let (p, q) = (&traced.pieces[over], &traced.pieces[under]);
        let [Some(left), Some(right)] = &p.contacts else {
            continue;
        };
        for (side, support) in q.supports.iter().enumerate() {
            if !p.supports.contains(support) {
                continue;
            }
            let Some(contact) = &q.contacts[side] else {
                continue;
            };
            let at = contact.curve.eval((q.range.0 + q.range.1) / 2.0);
            if !in_strip(world, p, *support, at) {
                continue;
            }
            let Ok(u) = p.blended.section_through(at, (p.range.0 + p.range.1) / 2.0) else {
                continue;
            };
            // The cross section of the piece over the other at u, between its contact curves on its surface.
            let (from, to) = (left.on_blend.eval(u), right.on_blend.eval(u));
            let Some(across) = (to - from).normalized() else {
                continue;
            };
            let section = Curve::Surface(Arc::new(SurfaceCurve::new(
                p.blended.surface.clone(),
                PCurve::Line2(Line2::new(from, across)),
            )));
            let length = (to - from).length();
            // A cross section that lies on the other piece starts no cut: the pieces lie on each other there, which
            // their intersection says as a region.
            let hits =
                match section.intersect_surface(&q.blended.surface, 0.0, length, q.tight_band(), LINEAR_RESOLUTION) {
                    Ok(hits) => hits,
                    Err(IntersectionError::Coincident(_)) => continue,
                    Err(why) => return Err(why),
                };
            for hit in hits.points {
                let on_over = from + across * hit.t;
                if p.locate(on_over, hit.position, LINEAR_RESOLUTION) != PiecePlace::Inside
                    || q.locate(hit.uv, hit.position, LINEAR_RESOLUTION) != PiecePlace::Inside
                {
                    continue;
                }
                let normals = [
                    p.blended.surface.normal(on_over.x, on_over.y),
                    q.blended.surface.normal(hit.uv.x, hit.uv.y),
                ];
                let Some(along) = normals[0].cross(normals[1]).normalized() else {
                    continue;
                };
                let (uv_a, uv_b) = if swapped { (hit.uv, on_over) } else { (on_over, hit.uv) };
                starts.push(BranchGuess {
                    point: hit.position,
                    along,
                    uv_a,
                    uv_b,
                });
            }
        }
    }
    Ok(starts)
}

/// The cut of the pieces `i` and `j` of different edges: the branches of the intersection of their surfaces over
/// their tight bands that run through a point both are known to share, traced from there, as they come, whether
/// inside the pieces or not ([`lies_inside_both`]). The points both are known to share (`through`, each with its
/// index in the table `points`) are its first hints, at which the branches are split; after them come the crossings
/// of their contact curves beyond the faces ([`contact_crossings`]), which have no point of the table. The corners
/// and those crossings at which both touch one face are points that touch, the circles in which both end known
/// branches ([`common_cross_sections`]), and their bands in parts along their edges what is asked about. Two pieces
/// whose strips lie over each other on a common support are cut from where a cross section of one meets the other
/// as well ([`overlap_starts`]). Empty where the boxes of the tight bands miss each other by more than twice the
/// largest local tolerance, and for two pieces that share no such point and whose strips do not lie over each other:
/// nothing is searched. Two pieces that lie on each other at a point they share have no branch through it; for them
/// the intersection over both bands answers, with the region in which they lie on each other.
///
/// # Errors
/// [`BlendError::IntersectionFailed`] where the intersection fails or leaves a region undecided.
///
/// # Cost
/// One intersection of two blend surfaces, and the crossings of their contact curves.
fn cut_of_two_pieces(
    world: &World,
    traced: &Traced,
    (i, j): (usize, usize),
    bands: &[SewingBand],
    through: &[(Vec3, usize)],
    points: &[SewPoint],
) -> Result<Option<SurfaceIntersection>, BlendError> {
    let (ci, cj) = (&bands[i].curves, &bands[j].curves);
    let sheet = &traced.sheet;
    let (a, b) = (&traced.pieces[i], &traced.pieces[j]);
    // Both tight bands must contain the retained interval. Reject
    // disjoint boxes before finding its common boundary stations.
    // The search can extend beyond them to resolve the intersection.
    // Only the parts between stations inside both pieces remain.
    let (ti, tj) = (a.tight_band(), b.tight_band());
    let (bi, bj) = (a.blended.surface.bounding_box(ti), b.blended.surface.bounding_box(tj));
    if !bi.expanded(2.0 * MAX_LOCAL_TOL).intersects(&bj) {
        return Ok(None);
    }
    // The corners at which both pieces touch the surface of one face, where contact curves of both end (the
    // meeting of two contact curves on a common support, B6, and the corner of a mitre on it): the pieces touch
    // each other there, and that corner is the singular point of their cut. The zone about such a corner, where the gap
    // of the fits leaves both surfaces within the tolerance of each other, governs only the tracer: the corner is the
    // point there, the vertex keeps the tolerance of the corner, and the curves that end there carry their measured
    // deviation.
    let touched_at = |set: &BTreeSet<usize>, k: usize| -> BTreeSet<FaceId> {
        set.iter()
            .filter(|&&c| sheet.curves[c].start == Some(k) || sheet.curves[c].end == Some(k))
            .filter_map(|&c| sheet.curves[c].kind.touched())
            .collect()
    };
    let mut touching: Vec<usize> = through
        .iter()
        .enumerate()
        .filter(|&(_, &(_, k))| k < sheet.corners.len() && !touched_at(ci, k).is_disjoint(&touched_at(cj, k)))
        .map(|(h, _)| h)
        .collect();
    // The crossings of their contact curves that are no hint yet, beyond the faces of their common supports,
    // where both touch the surface of such a face at one point: the pieces touch each other there as at a
    // corner of both. After the points of `through`; a branch that ends at one gets a point of its own.
    let beyond: Vec<Vec3> = contact_crossings(traced, i, j, ci, cj)?
        .into_iter()
        .filter(|&(p, tol)| {
            !through
                .iter()
                .any(|&(q, k)| q.coincides(p, floored_tolerance(points[k].tol) + tol))
        })
        .map(|(p, _)| p)
        .collect();
    touching.extend(through.len()..through.len() + beyond.len());
    let hints = Hints {
        through: through.iter().map(|&(p, _)| p).chain(beyond.iter().copied()).collect(),
        known: common_cross_sections(traced, bands, i, j),
        touching,
        // The bands in parts along each piece: the search region is the box of each tight band, which holds
        // stretches of the blend beside the band where the band swings across it, and only a cut inside both
        // pieces stays (below).
        asked: [a.tight_band_parts(), b.tight_band_parts()],
    };
    // A touch and another boundary station within the combined
    // contact zones can bound a cut without a regular interior seed.
    // The search includes those zones, while the two stations still
    // bound the retained interval.
    let mut search = SearchRegion {
        uv_a: ti,
        uv_b: tj,
        space: bi.union(&bj),
    };
    let reach = a.touch_reach(LINEAR_RESOLUTION).unwrap_or(LINEAR_RESOLUTION)
        + b.touch_reach(LINEAR_RESOLUTION).unwrap_or(LINEAR_RESOLUTION);
    for &i in &hints.touching {
        let p = hints.through[i];
        if through
            .iter()
            .enumerate()
            .any(|(j, &(q, _))| j != i && p.coincides(q, reach))
        {
            for (piece, tight, uv) in [(a, ti, &mut search.uv_a), (b, tj, &mut search.uv_b)] {
                let surface = &piece.blended.surface;
                let near = surface.project(p, tight).0;
                let zone = surface.grown_range(Box2::from_point(near), reach);
                *uv = uv.union(&surface.held_at_ends(zone));
            }
            search.space = search.space.union(&pm_numerics::Box3::from_point(p).expanded(reach));
        }
    }
    // With the linear resolution: a face counts with it, and two fitted blends lie within a fifth of it of their exact
    // surfaces.
    let fail = |why| failed(a.edge, SewPartner::Sheet(BlendCell::Blend(b.edge)), why);
    // A cut runs through a point both pieces are known to share, and is traced from there: two pieces without one
    // have no cut, unless their strips lie over each other.
    let mut x = if hints.through.is_empty() && hints.known.is_empty() {
        SurfaceIntersection::default()
    } else {
        let traced = a
            .blended
            .surface
            .intersect_through(&b.blended.surface, &search, &hints, LINEAR_RESOLUTION);
        match traced {
            // The pieces lie on each other at a point they share: no branch runs through it, and what they have in
            // common is the region in which they lie on each other, which their intersection over the bands gives.
            Ok(x) if !x.regions.is_empty() => a
                .blended
                .surface
                .intersect(&b.blended.surface, &search, &hints, LINEAR_RESOLUTION)
                .map_err(fail)?,
            traced => traced.map_err(fail)?,
        }
    };
    // A point lies on a branch known so far within the tolerance of that branch and `tol`.
    let on_a_branch = |branches: &[IntersectionBranch], p: Vec3, tol: f64| {
        branches.iter().any(|branch| {
            let (_, distance) = branch.curve.project(p, branch.t0, branch.t1);
            classify(distance, branch.tolerance() + tol) != Comparison::Greater
        })
    };
    for start in overlap_starts(world, traced, (i, j)).map_err(fail)? {
        // A start on a known branch leads to that branch: no trace.
        if on_a_branch(&x.branches, start.point, LINEAR_RESOLUTION) {
            continue;
        }
        let found = a
            .blended
            .surface
            .branch_near(&b.blended.surface, &search, &start, &[], LINEAR_RESOLUTION)
            .map_err(fail)?;
        // A start beside a known branch, past its end, may lead back onto it: the branch it leads to is known where its
        // middle lies on one. An intersection has no two branches on each other.
        let new = found.filter(|near| {
            let middle = near.branch.curve.eval((near.branch.t0 + near.branch.t1) / 2.0);
            !on_a_branch(&x.branches, middle, near.branch.tolerance())
        });
        if let Some(near) = new {
            let first = x.points.len();
            x.points.extend(near.points);
            x.branches.push(IntersectionBranch {
                ends: match near.branch.ends {
                    BranchEnds::Open(s, e) => BranchEnds::Open(first + s, first + e),
                    BranchEnds::Closed => BranchEnds::Closed,
                },
                ..near.branch
            });
        }
    }
    if x.branches.is_empty() && x.points.is_empty() && x.uncertain.is_empty() {
        return Ok(None);
    }
    // Two pieces of blends, no face: every undecided region fails the cut.
    settle_uncertain(&x, [None, None], LINEAR_RESOLUTION, |_| true)
        .map_err(|why| failed(a.edge, SewPartner::Sheet(BlendCell::Blend(b.edge)), why))?;
    Ok(Some(x))
}

/// The middle of a branch, in its parameter and in space, if it cuts the interior of the
/// piece on the first Surface. A branch along its rim within tolerance shares the rim Curve.
fn cut_inside(branch: &IntersectionBranch, piece: &TracedPiece) -> Option<(f64, Vec3)> {
    let m = (branch.t0 + branch.t1) / 2.0;
    let middle = branch.curve.eval(m);
    (piece.locate(branch.pcurve_a.eval(m), middle, branch.tolerance()) == PiecePlace::Inside).then_some((m, middle))
}

/// Whether the branch `branch` of a cut of the pieces `a` and `b` ([`cut_of_two_pieces`], a on the first surface)
/// lies inside both: its middle, within its tolerance ([`TracedPiece::locate`]).
///
/// # Cost
/// One evaluation of the branch and of its curves on both surfaces; two places on a piece.
fn lies_inside_both(branch: &IntersectionBranch, a: &TracedPiece, b: &TracedPiece) -> bool {
    cut_inside(branch, a)
        .is_some_and(|(m, middle)| b.locate(branch.pcurve_b.eval(m), middle, branch.tolerance()) == PiecePlace::Inside)
}

#[cfg(test)]
thread_local! {
    /// Whether the test on this thread leaves the special cases of the sewing unchecked ([`unverified`]).
    static UNVERIFIED: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// Runs `body`, the blend of a test, without the checks of the special cases of the sewing against their general
/// cases ([`joined_pieces_share_no_cut`]), which every other test of the crate makes: for a part at a known limit of
/// the general case, where the check takes its time and finds no answer. The checks are back afterwards, also if
/// `body` unwinds.
///
/// # Preconditions
/// Not inside another call of itself.
#[cfg(test)]
pub(crate) fn unverified<T>(body: impl FnOnce() -> T) -> T {
    struct Back;
    impl Drop for Back {
        fn drop(&mut self) {
            UNVERIFIED.set(false);
        }
    }
    assert!(
        !UNVERIFIED.replace(true),
        "the checks are left out once, not inside one another"
    );
    let _back = Back;
    body()
}

/// Whether the special cases of the sewing are checked against their general cases here: in a build with the feature
/// always, in the tests of the crate unless the test leaves them out ([`unverified`]).
#[cfg(any(test, feature = "verify-special-cases"))]
fn verifies_special_cases() -> bool {
    #[cfg(test)]
    let checked = !UNVERIFIED.get();
    #[cfg(not(test))]
    let checked = true;
    checked
}

/// The special case of [`joined_closely`] against the general case: the cut of the closely joined pieces `i` and `j`
/// computed all the same ([`cut_of_two_pieces`], with the points both share as its hints), which holds no branch
/// inside both. Unrecorded ([`pm_trace::Trace::unrecorded`]): the check is no work of the feature, whose record and
/// counters stay those of the special case, but for what the check leaves in a cache that the feature reads
/// afterwards, which can lower its count of marching steps and solves.
///
/// Raises [`BugKind::Inconsistent`], with the edges of both pieces, where the cut holds a branch inside both pieces or
/// fails: the two ways to answer contradict each other.
///
/// # Cost
/// That of the cut of two pieces, for every closely joined pair; the most where the joints are not proven alone (see
/// [`joined_closely`]).
#[cfg(any(test, feature = "verify-special-cases"))]
fn joined_pieces_share_no_cut(
    world: &World,
    traced: &Traced,
    events: &BTreeMap<(usize, usize), Vec<usize>>,
    points: &[SewPoint],
    (i, j): (usize, usize),
    bands: &[SewingBand],
) {
    let (a, b) = (&traced.pieces[i], &traced.pieces[j]);
    let through = shared_points(&traced.sheet, events, points, (i, j), bands);
    // Per cut how many of its branches lie inside both pieces, and how many it has; all of it unrecorded.
    let cut = pm_trace::Trace::unrecorded(|| {
        cut_of_two_pieces(world, traced, (i, j), bands, &through, points).map(|cut| {
            cut.map(|x| {
                let inside = x
                    .branches
                    .iter()
                    .filter(|branch| lies_inside_both(branch, a, b))
                    .count();
                (inside, x.branches.len())
            })
        })
    });
    let contradiction = match cut {
        Ok(None | Some((0, _))) => return,
        Ok(Some((inside, all))) => format!("holds {inside} of its {all} branches inside both"),
        Err(why) => format!("fails: {why:?}"),
    };
    Bug::raise(
        BugKind::Inconsistent,
        Module::Operations,
        [a.edge, b.edge]
            .into_iter()
            .filter_map(|e| world.edge(e).name().cloned())
            .collect(),
        format!(
            "the pieces {i} and {j} of a sheet are joined closely and not cut against each other, but their cut \
             {contradiction}"
        ),
    );
}

/// The second half of the special case of [`joined_closely`] against the general case: the crossings of the cuts of
/// the closely joined pieces `i` and `j` with the faces against the other piece, computed all the same
/// ([`crossings_of_face_cuts`]). Each belongs to an end of its cut, which ends at the joint, on the rim of the
/// neighbour: it lies within the tolerances of the crossing and of the end, where a place in the group of an end
/// splits nothing, or the cut stays within its tolerance of the other piece from the crossing to that end
/// ([`SewCut::end_within_tolerance_from`]). The two pieces are tangent to each other along the joint, so a cut of one
/// that runs into the joint runs into the other at an angle of the second order, and where along it the hit is found
/// says nothing (0.9·10⁻³ before its end at the foot of a slot boss on a rounded ring, as a crossing, not a touch).
/// Unrecorded, like [`joined_pieces_share_no_cut`].
///
/// Raises [`BugKind::Inconsistent`], with the edges of both pieces, where a crossing belongs to no end of its cut,
/// or the crossings fail.
///
/// # Cost
/// That of the crossings, for every closely joined pair.
#[cfg(any(test, feature = "verify-special-cases"))]
fn joined_pieces_cross_no_face_cut(
    world: &World,
    (traced, on_supports): (&Traced, &[OnSupports]),
    face_cuts: &[SewCut],
    points: &[SewPoint],
    (i, j): (usize, usize),
    regions: [(Box2, Box3); 2],
) {
    let crossings =
        pm_trace::Trace::unrecorded(|| crossings_of_face_cuts(world, traced, on_supports, face_cuts, (i, j), regions));
    let contradiction = match crossings {
        Ok(crossings) => crossings.into_iter().find_map(|crossing| match crossing {
            Crossing::AtEnd(_) => None,
            Crossing::At {
                cut, t, position, tol, ..
            } => {
                let crossed = &face_cuts[cut];
                let (other, region) = if crossed.piece == i {
                    (&traced.pieces[j], regions[1].0)
                } else {
                    (&traced.pieces[i], regions[0].0)
                };
                let at_an_end = crossed.ends.into_iter().flatten().any(|end| {
                    points[end]
                        .position
                        .coincides(position, floored_tolerance(points[end].tol) + floored_tolerance(tol))
                }) || crossed
                    .end_within_tolerance_from(t, &other.blended.surface, region)
                    .is_some();
                (!at_an_end).then(|| {
                    format!("the cut {cut} with a face meets the other piece at its parameter {t}, {position:?}")
                })
            }
        }),
        Err(why) => Some(format!("the crossings of their cuts with the faces fail: {why:?}")),
    };
    let Some(contradiction) = contradiction else {
        return;
    };
    let (a, b) = (&traced.pieces[i], &traced.pieces[j]);
    Bug::raise(
        BugKind::Inconsistent,
        Module::Operations,
        [a.edge, b.edge]
            .into_iter()
            .filter_map(|e| world.edge(e).name().cloned())
            .collect(),
        format!(
            "the pieces {i} and {j} of a sheet are joined closely and their cuts with the faces are not asked against \
             each other, but {contradiction}, away from its ends"
        ),
    );
}

/// The places where a cut of two pieces meets a third piece, inside it: where three blends meet above a face that
/// their strips consume, the three cuts of their pairs meet in one point, a vertex of the result, and each goes on
/// beyond it into the wedge of the third. `sheet_cuts` are the cuts of two pieces, the first of them at the index
/// `first` of all cuts. C3 groups the three points of such a place, and [`split_cuts`] splits the cuts there.
///
/// # Errors
/// [`BlendError::IntersectionFailed`].
///
/// # Cost
/// Per cut and piece whose boxes meet one intersection of a curve with a surface.
fn triple_points(
    traced: &Traced,
    bands: &[SewingBand],
    sheet_cuts: &[SewCut],
    first: usize,
    points: &mut Vec<SewPoint>,
    places: &mut Vec<CutPlace>,
) -> Result<(), BlendError> {
    // Per cut of two pieces, its index and the other piece, each third piece whose box its box meets.
    let asked: Vec<(usize, usize, usize)> = sheet_cuts
        .iter()
        .enumerate()
        .filter_map(|(k, cut)| match cut.other {
            SewOther::Piece(j) => Some((k, cut, j)),
            SewOther::Face(_) => None,
        })
        .flat_map(|(k, cut, j)| {
            let along = cut.curve.bounding_box(cut.t0, cut.t1);
            (0..traced.pieces.len())
                .filter(move |&m| m != cut.piece && m != j && along.intersects(&bands[m].space))
                .map(move |m| (k, j, m))
        })
        .collect();
    // The hits inside the third pieces, all asked at once and taken in the order of the cuts and pieces; none behind
    // the first that fails.
    let hits = map_slots_until(
        Module::Operations,
        &asked,
        |&(k, _, m)| hits_inside_a_third_piece(traced, bands, &sheet_cuts[k], m),
        Result::is_err,
    );
    // Per triple point the three pieces, its point in the table and the deviation of the cut that found it.
    let mut found: Vec<([usize; 3], usize, f64)> = Vec::new();
    for (&(k, j, m), hits) in asked.iter().zip(hits) {
        let cut = &sheet_cuts[k];
        for (t, position) in hits? {
            points.push(SewPoint {
                position,
                tol: cut.deviation,
                vertex: None,
                on_edge: None,
                hint: true,
            });
            places.push(CutPlace {
                cut: first + k,
                t,
                point: points.len() - 1,
            });
            found.push(([cut.piece, j, m], points.len() - 1, cut.deviation));
        }
    }
    // Each of the three cuts of a triple point meets the third piece there, but one may only graze it: a ridge just
    // under the lid, whose hips cross it, touches the round of the end at the contact curve of that round, a hair
    // beside the place, and its two hits fall together on the rim (a lid of width 10 at r = 5.01). What the other two
    // cuts found holds for it: it passes the place.
    for &(pieces, point, tol) in &found {
        let position = points[point].position;
        for (k, cut) in sheet_cuts.iter().enumerate() {
            let SewOther::Piece(j) = cut.other else {
                continue;
            };
            if !pieces.contains(&cut.piece) || !pieces.contains(&j) {
                continue;
            }
            let (t, distance) = cut.curve.project(position, cut.t0, cut.t1);
            if classify(distance, tol + cut.deviation) == Comparison::Within {
                places.push(CutPlace {
                    cut: first + k,
                    t,
                    point,
                });
            }
        }
    }
    Ok(())
}

/// Where the cut of two pieces `cut` meets the piece `m` of `traced`, a third one, inside it ([`triple_points`]): per
/// hit its parameter on the cut and its point, in the order of the hits along the cut. None where the cut lies on the
/// third piece within its tolerance over its whole range.
///
/// # Errors
/// [`BlendError::IntersectionFailed`] where the intersection of the cut with the surface of the third piece fails.
///
/// # Cost
/// One intersection of a curve with a surface, and per hit a test of its place on the piece.
fn hits_inside_a_third_piece(
    traced: &Traced,
    bands: &[SewingBand],
    cut: &SewCut,
    m: usize,
) -> Result<Vec<(f64, Vec3)>, BlendError> {
    let third = &traced.pieces[m];
    let x = match cut.curve.intersect_surface_knowing(
        &third.blended.surface,
        (cut.t0, cut.t1),
        bands[m].region,
        cut.deviation,
        &cut.carriers(),
        &|| None,
    ) {
        Ok(x) if cut.lies_wholly_within(&x, &third.blended.surface) => return Ok(Vec::new()),
        Ok(x) => x,
        Err(why) => {
            return Err(failed(
                traced.pieces[cut.piece].edge,
                SewPartner::Sheet(BlendCell::Blend(third.edge)),
                why,
            ));
        }
    };
    Ok(x.points
        .into_iter()
        .filter(|p| third.locate(p.uv, p.position, cut.deviation) == PiecePlace::Inside)
        .map(|p| (p.t, p.position))
        .collect())
}

/// The places where a cut of a piece with a face (`cuts`, every one of them so far) that leaves an end on a contact
/// curve of its piece outwards ([`leaves_its_piece_at_an_end`]) crosses a contact curve of its piece on a support
/// inside its range, away from its ends: there the cut crosses the rim of its piece, and [`split_cuts`] splits it
/// once C3 has grouped the points and drops what lies outside the piece. Each crossing is a point of the table on the
/// edge of the contact curve (of `curve_edges`), its tolerance the sum of those of the two curves. A crossing up to
/// which the cut runs along the contact curve from one of its ends is that end ([`SewCut::end_along`]): the cut of two
/// bands that touch one support can leave the place where their contact curves cross along one of them.
///
/// Not covered: a cut that leaves the piece and enters it again between two ends inside it.
///
/// # Errors
/// [`BlendError::IntersectionFailed`] if an intersection of a contact curve with a cut fails.
///
/// # Cost
/// Per cut with a face the places of its ends on the piece and, at an end on a contact curve, the direction across
/// it; for a cut that leaves an end outwards one intersection of two curves per contact curve of its piece whose box
/// meets the cut, and per crossing away from its ends [`SewCut::end_along`].
fn contact_crossings_of_cuts(
    traced: &Traced,
    cuts: &[SewCut],
    curve_edges: &[EdgeId],
    points: &mut Vec<SewPoint>,
) -> Result<Vec<CutPlace>, BlendError> {
    let sheet = &traced.sheet;
    let mut places = Vec::new();
    for (k, cut) in cuts.iter().enumerate() {
        let SewOther::Face(f) = cut.other else {
            continue;
        };
        let Some(ends) = cut.ends else {
            continue;
        };
        if !leaves_its_piece_at_an_end(traced, cut, points) {
            continue;
        }
        let along = cut.curve.bounding_box(cut.t0, cut.t1).expanded(cut.deviation);
        let contacts: BTreeSet<usize> = sheet.pieces[cut.piece]
            .loops
            .iter()
            .flatten()
            .map(|u| u.curve)
            .filter(|&c| matches!(sheet.curves[c].kind, SheetCurveKind::Contact(..)))
            .collect();
        for c in contacts {
            let contact = &sheet.curves[c];
            if !contact
                .curve
                .bounding_box(contact.t0, contact.t1)
                .expanded(contact.tol)
                .intersects(&along)
            {
                continue;
            }
            let tol = contact.tol + cut.deviation;
            let x = contact
                .curve
                .intersect_curve(&cut.curve, contact.t0, contact.t1, cut.t0, cut.t1, tol)
                .map_err(|why| failed(traced.pieces[cut.piece].edge, SewPartner::Face(f), why))?;
            for p in x.points {
                match p.contact {
                    Contact::Transversal => {}
                    // A cut that touches the contact curve stays on its side of it.
                    Contact::Tangential => continue,
                }
                let at_end = ends
                    .iter()
                    .any(|&e| points[e].position.coincides(p.position, points[e].tol + tol))
                    || cut
                        .end_along(p.s, &contact.curve, (contact.t0, contact.t1), tol)
                        .is_some();
                if at_end {
                    continue;
                }
                points.push(SewPoint {
                    position: p.position,
                    tol,
                    vertex: None,
                    on_edge: Some((curve_edges[c], p.t)),
                    hint: false,
                });
                places.push(CutPlace {
                    cut: k,
                    t: p.s,
                    point: points.len() - 1,
                });
            }
        }
    }
    Ok(places)
}

/// Whether the open cut `cut` leaves one of its ends (points of `points`) that lies on a contact curve of its piece
/// away from the piece, or along the curve: its tangent there, into the cut, points out of the band or along its rim
/// ([`TracedPiece::across_into_band`]), within the deviation of the cut over the width of the strip.
///
/// # Preconditions
/// The cut is open.
///
/// # Cost
/// Per end the place on the piece and, on a contact curve, the tangent of the cut and the direction across the curve.
fn leaves_its_piece_at_an_end(traced: &Traced, cut: &SewCut, points: &[SewPoint]) -> bool {
    let piece = &traced.pieces[cut.piece];
    let ends = cut.ends.expect("an open cut has ends");
    [(cut.t0, ends[0], 1.0), (cut.t1, ends[1], -1.0)]
        .into_iter()
        .any(|(t, point, inwards)| {
            let uv = cut.on_piece.eval(t);
            let PiecePlace::OnRim(PieceRim::Contact(side)) = piece.locate(uv, points[point].position, cut.deviation)
            else {
                return false;
            };
            let Some(into) = (cut.curve.derivative(t) * inwards).normalized() else {
                return true;
            };
            match piece.across_into_band(side, uv, cut.curve.eval(t)) {
                Some(across) => match into.side_within(across, piece.width, cut.deviation) {
                    Comparison::Greater => false,
                    Comparison::Less | Comparison::Within => true,
                },
                None => true,
            }
        })
}

/// A place at which a cut is split: where a cut of one piece with a face meets another piece (C2, stage 2) or leaves
/// its piece across a contact curve ([`contact_crossings_of_cuts`]), at the parameter `t` of the cut, the point
/// `point` of the table.
#[derive(Clone, Copy, Debug, PartialEq)]
struct CutPlace {
    cut: usize,
    t: f64,
    point: usize,
}

/// C3 for the cuts: every cut split at its places, by the groups of their points (`groups`, over the points of the
/// table), and every cut that is a loop at one group and shorter than the minimum size of that group dropped. The
/// pieces replace their cut, in the order of the cuts.
///
/// - An open cut is split at its places whose group is neither the group of its start nor that of its end, in the
///   order of their parameters, once per group: consecutive places of the same group are one place. A closed cut is
///   split at its places the same way, around its period.
/// - A cut whose two ends are one group is a loop at that group's vertex: it stays if it is at least
///   `MIN_FEATURE_FACTOR` times the tolerance of the group long, and is dropped otherwise, a stretch within the place.
/// - Of every cut, split or whole, the intervals for which `stays(k, piece)` (k the index of the cut) is false go: the
///   intervals hidden by another wall or outside the piece after crossing a contact ([`contact_crossings_of_cuts`]). The
///   pieces of a cut split where it meets another piece stay: such a cut goes on beyond the place into the wedge of
///   that piece, and C5 and C6 decide about that part.
///
/// The cuts are split after the grouping, by the IDs of the groups, not by their parameters: a place within the
/// tolerances of an end of the cut is that end once C3 has grouped the two.
///
/// # Cost
/// O(places log places + cuts); the length of a cut whose ends are one group by its curve; per piece of a split cut
/// what `stays` costs.
fn split_cuts(
    cuts: Vec<SewCut>,
    places: &[CutPlace],
    groups: &PointGroups,
    stays: impl Fn(usize, &SewCut) -> bool,
) -> Vec<SewCut> {
    let group = |point: usize| groups.group_of[point];
    let mut sorted = places.to_vec();
    sorted.sort_by(|p, q| {
        p.cut.cmp(&q.cut).then(compare_exact(
            p.t,
            q.t,
            "parameters on one cut, sorted exactly: a tolerance is not transitive",
        ))
    });
    let has_length = |c: &SewCut| match c.ends {
        Some([a, b]) if group(a) == group(b) => {
            let tol = groups.groups[group(a)].tol;
            let least = MIN_FEATURE_FACTOR * tol;
            // A length the curve cannot give is no stretch within the place. A measured length: within the
            // tolerance (of the group) of the minimum size it does not surely reach it, and counts as below it.
            !c.curve
                .length(c.t0, c.t1)
                .is_ok_and(|length| match compare_with_tolerance(length, least, tol) {
                    Comparison::Less | Comparison::Within => true,
                    Comparison::Greater => false,
                })
        }
        _ => true,
    };
    let mut out = Vec::with_capacity(cuts.len() + sorted.len());
    let mut sorted = sorted.into_iter().peekable();
    let mut inner: Vec<(f64, usize)> = Vec::new();
    for (k, cut) in cuts.into_iter().enumerate() {
        let ends = cut.ends.map(|e| e.map(group));
        inner.clear();
        while let Some(p) = sorted.next_if(|p| p.cut == k) {
            let g = group(p.point);
            let at_end = ends.is_some_and(|e| e.contains(&g));
            if !at_end && inner.last().is_none_or(|&(_, q)| group(q) != g) {
                inner.push((p.t, p.point));
            }
        }
        if ends.is_none() && inner.len() > 1 && group(inner[0].1) == group(inner[inner.len() - 1].1) {
            inner.pop();
        }
        if inner.is_empty() {
            if stays(k, &cut) && has_length(&cut) {
                out.push(cut);
            }
            continue;
        }
        let period = cut.ends.is_none().then(|| {
            cut.curve
                .period()
                .expect("a closed branch of an intersection runs over one period of its curve")
        });
        if let Some([start, end]) = cut.ends {
            inner.insert(0, (cut.t0, start));
            inner.push((cut.t1, end));
        }
        for [(t0, a), (t1, b)] in consecutive_stops(&inner, period) {
            let piece = SewCut {
                t0,
                t1,
                ends: Some([a, b]),
                ..cut.clone()
            };
            if stays(k, &piece) && has_length(&piece) {
                out.push(piece);
            }
        }
    }
    out
}

/// Whether the middle of `cut` lies outside its piece by more than the deviation of the cut
/// ([`TracedPiece::locate`]).
///
/// # Cost
/// One evaluation of the cut and of its curve on the piece; one place on the piece.
fn outside_its_piece(traced: &Traced, cut: &SewCut) -> bool {
    let middle = (cut.t0 + cut.t1) / 2.0;
    traced.pieces[cut.piece].locate(cut.on_piece.eval(middle), cut.curve.eval(middle), cut.deviation)
        == PiecePlace::Outside
}

/// Whether the blends `i` and `j` are joined closely in their chain: they share a cross curve, or they are joined
/// through cross curves by pieces each shorter than its strip width. Such pieces continue each other tangentially and
/// meet along their cross curves; they are not cut against each other.
///
/// Not where both also end at one vertex ([`PieceEnd::Open`]): a chain that closes over a vertex, the foot of a boss
/// that crosses an edge of the body that is not rounded, ends there from both sides, and its two ends meet at that
/// vertex as two blends that end at one vertex do, each band the wall of the other, beyond every joint between them.
///
/// Not through a piece trimmed at its apex, however short: the chain does not turn the bands beside it into each other
/// but folds back, and they cut each other below the apex in a sharp edge ([`super::trace::TracedPiece::apex`]).
///
/// The exclusion is an optimisation of the cut of two pieces, whose answer it does not replace: the intersection of
/// two closely joined pieces finds the cross circle of their joint, at which both end, and nothing inside both. The
/// joint is proven alone from the plane of its cross section, over the bands of both pieces in parts along their edges
/// ([`super::trace::TracedPiece::tight_band_parts`]), without a search.
///
/// The limit: where the exclusion does not reach (pieces joined through one longer than its strip width), the cut of
/// two pieces of one chain can be slow. Where a contact curve passes close to the axis of a hole, a fold of the blend
/// runs just outside the face along that curve, beyond which the cross sections run back across the plane of a joint.
/// The band is asked about in boxes, which the contact curve crosses at a slant, so that every box at that rim holds a
/// rest of the folded surface on the wrong side of the plane; the rest falls only in proportion to the number of parts.
/// The proof then fails, the pair goes to the search, and the search halves its way along the touch at the joint, for
/// which it has no measure but boxes. The band between its two contact curves themselves, its height over the plane
/// measured along the curves and across the arcs between them, would carry the proof there.
///
/// The exclusion also leaves out, before that cut, the crossings of the cuts of one piece and the faces with the
/// other piece ([`crossings_of_face_cuts`]). Computed for closely joined pieces, such a cut meets the neighbour at the
/// joint where it ends, and the crossing becomes a second point there that is grouped with its end, which changes
/// only the bits of a vertex.
///
/// Both halves are checked against what they leave out in the tests of this crate and in a build with the feature
/// `verify-special-cases` ([`joined_pieces_share_no_cut`], [`joined_pieces_cross_no_face_cut`]).
///
/// # Cost
/// A search over the pieces joined at cross curves, a handful; per short piece the length of its edge over its range.
fn joined_closely(world: &World, traced: &Traced, bands: &[SewingBand], i: usize, j: usize) -> bool {
    let open = |p: usize| {
        traced.ends[p].iter().filter_map(|end| match end {
            PieceEnd::Open(v) => Some(*v),
            _ => None,
        })
    };
    if open(i).any(|v| open(j).any(|w| w == v)) {
        return false;
    }
    let crosses = |p: usize| &bands[p].crosses;
    let short = |p: usize| {
        let piece = &traced.pieces[p];
        let (a, b) = piece.range;
        // A measured length: within the linear resolution of the width of the strip it does not surely reach it, and
        // counts as below it (short, joined through, not cut).
        piece
            .blended
            .edge_length(world.edge(piece.edge).curve(), a, b)
            .is_ok_and(
                |length| match compare_with_tolerance(length, piece.width, LINEAR_RESOLUTION) {
                    Comparison::Less | Comparison::Within => true,
                    Comparison::Greater => false,
                },
            )
    };
    let target = crosses(j);
    let mut seen: BTreeSet<usize> = BTreeSet::from([i]);
    let mut stack = vec![i];
    while let Some(p) = stack.pop() {
        let own = crosses(p);
        if !own.is_disjoint(target) {
            return true;
        }
        for q in 0..traced.pieces.len() {
            if q != j
                && !seen.contains(&q)
                && !own.is_disjoint(crosses(q))
                && traced.pieces[q].apex.is_none()
                && short(q)
            {
                seen.insert(q);
                stack.push(q);
            }
        }
    }
    false
}

/// The cross sections in which the blends `i` and `j` touch: where both end at a joint of their chains, on one circle.
/// The rounds of the upper and the lower rim of a wall of twice their radius end there where the wall turns from a
/// plane into a cylinder, a cylinder and a torus of one tube, and the surfaces touch along the whole of that circle, of
/// which the ranges of both hold an arc: the subdivision would halve its way along it to no end. Each piece lies on its
/// side of the circle and ends on it, so the branch is known, and no branch of the sheet.
///
/// The circle as a closed branch from the side of the first blend opposite its band, so that its parameters on both
/// surfaces run on through the ranges of their bands: the cross circle of each
/// ([`pm_geometry::Blended::cross_circle`]), exact for a folded blend and the circle of the fitted cross section of a
/// blend surface, which lies on its line u = const within the accuracy of the fit (a tenth of the linear resolution),
/// so that a procedural blend gives the circle as well. The parameter v of both is the angle from the shoulder, and the
/// circle of one maps onto that of the other affinely (a turn, perhaps reversed) wherever both lie on each other within
/// the tolerance of the joint, the deviation of the branch: the largest tolerance of the cross curves both pieces
/// share in the sheet, the linear resolution where they share none.
///
/// Which pieces share a ball, by their ends ([`PieceEnd`]), and why only joints give a circle: two blends of one radius
/// touch along a whole circle only where they share a ball and their cross sections through its centre lie in one
/// plane, so that both are the same great circle of its sphere; otherwise those two great circles cross in two
/// antipodal points of the sphere, and the blends touch there only.
/// - `Joint` at both: where the cross sections at both joints lie in one plane about one centre, as at the wall above;
///   the map of the parameters checks that, it is not assumed.
/// - `Open` at a common vertex: the ball at the radius from the faces there lies on the paths of the centres of both,
///   but their cross sections through it lie in the planes normal to their edges, which meet at an angle (34° for two
///   rounds of the top face of crossed revolved arc segments at r = 16). They touch where the ball touches their common
///   support, the crossing of their contact curves at the vertex, a corner of the sheet and a point that touches
///   already, and wherever else those contact curves cross ([`contact_crossings`]).
/// - `Corner`: both end at great circles of the sphere of the corner face, which cross where it touches their common
///   faces, their only touch there: a corner of both, which the cut of the two takes as a point where they touch.
/// - `Section`: the end face; no other blend there.
/// - A piece through the `Joint` of another: a ring, or a piece that runs on past that joint, has no joint of its own
///   there, but where its contact curve lies on that of a piece up to the joint of that piece (the rim of a bore in an
///   eye whose wall is twice the radius, whose round is the round of the arc of the eye seen from the bore), it holds
///   the ball of that joint and its cross section. The piece beyond the joint touches it along the circle as it touches
///   its neighbour; the map of the parameters checks that here too, at the place of the centre of the ball.
///
/// # Cost
/// Per pair of joints the map of the parameters of two circles: one projection and five evaluations; a blend surface
/// one evaluation of its fit per joint. Per joint and the other piece the place of its ball along that piece
/// ([`pm_geometry::Blended::ball_through`]).
fn common_cross_sections(traced: &Traced, bands: &[SewingBand], i: usize, j: usize) -> Vec<IntersectionBranch> {
    let (a, b) = (&traced.pieces[i], &traced.pieces[j]);
    // The ends of a piece at a joint with the range of the circle there, half a turn on each side of its band.
    let around_band = |piece: &TracedPiece, u: f64| {
        let (v0, v1) = piece.blended.contact_places_at(u);
        let middle = (v0 + v1) / 2.0;
        (middle - PI, middle + PI)
    };
    let sections = |p: usize, piece: &TracedPiece| -> Vec<(f64, (f64, f64))> {
        let ends = [piece.range.0, piece.range.1];
        traced.ends[p]
            .iter()
            .zip(ends)
            .filter(|(end, _)| matches!(end, PieceEnd::Joint(..)))
            .map(|(_, u)| (u, around_band(piece, u)))
            .collect()
    };
    // The cross sections of a piece at the balls of the joints of the other, where it holds them.
    let through = |piece: &TracedPiece, other: &[(f64, (f64, f64))], beside: &TracedPiece| -> Vec<(f64, (f64, f64))> {
        let (r0, r1) = piece.range;
        other
            .iter()
            .filter_map(|&(u, _)| {
                let centre = beside.blended.centre_at(u);
                let at = piece.blended.ball_through(centre, (r0 + r1) / 2.0).ok()?;
                let holds = (piece.is_ring() || inside(r0, r1, at))
                    && piece.blended.centre_at(at).coincides(centre, LINEAR_RESOLUTION);
                holds.then(|| (at, around_band(piece, at)))
            })
            .collect()
    };
    let (own_a, own_b) = (sections(i, a), sections(j, b));
    let of_a: Vec<_> = own_a.iter().copied().chain(through(a, &own_b, b)).collect();
    let of_b: Vec<_> = own_b.iter().copied().chain(through(b, &own_a, a)).collect();
    // How far apart the cross circles of both may lie at a joint: the tolerance of the cross curves both share.
    let sheet = &traced.sheet;
    let within = largest_tolerance(
        bands[i]
            .crosses
            .intersection(&bands[j].crosses)
            .map(|&c| sheet.curves[c].tol),
    );
    let mut known = Vec::new();
    for (ua, (t0, t1)) in of_a {
        let Some(circle) = a.blended.cross_circle(ua).map(Curve::Circle) else {
            continue;
        };
        for &(ub, (s0, s1)) in &of_b {
            let Some((alpha, beta)) = b
                .blended
                .cross_circle(ub)
                .and_then(|other| Curve::Circle(other).parameter_map(s0, s1, &circle, t0, t1, within))
            else {
                continue;
            };
            let start = b.blended.on_surface(ub, beta);
            let direction = b.blended.on_surface(ub, alpha + beta) - start;
            known.push(IntersectionBranch {
                curve: circle.clone(),
                pcurve_a: a.blended.cross(ua),
                pcurve_b: PCurve::Line2(Line2::new(start, direction)),
                t0,
                t1,
                ends: BranchEnds::Closed,
                contact: Contact::Tangential,
                deviation: within,
            });
        }
    }
    known
}

/// The crossings of the contact curves of the blends `i` and `j` (the curves of their rims `ci` and `cj`) beyond the
/// faces they both touch: of every curve of `ci` with every curve of `cj` that runs on the surface of the same face
/// outside it (`Off`), as far as the pieces reach beyond the ends of their chains, each crossing with the larger
/// tolerance of the two curves. At such a crossing both blends touch the surface of that face in one point, tangent to
/// it there, so they touch each other in that point: a singular point of their cut. Inside the face a crossing is a
/// corner of both pieces already (B6), and so is one where both leave it. Not on a face along whose edge the ball of
/// either rolls (a cliff edge), which it meets at an angle of its own; nor on a face along which the contact curves of
/// both lie on each other (a full round, whose pieces share their contact curve there), whose extensions beyond it
/// continue one line and cross nowhere.
///
/// The touches of two pieces beyond the faces, which the cut asks of the intersection as points that touch.
/// The rounds of the three edges of the top face of crossed revolved arc segments end open at its vertices, two at
/// each. The contact curves of two of them on the top face cross at the vertex where both end, a corner, and again 28
/// mm away beyond the face, below the base, where their extensions reach. There both share a ball again, and their
/// surfaces touch; unknown to the search, the subdivision of the cut of both would halve the pairs about that point
/// down to the minimum size, up to its limit of pairs. Given as a point that touches, the search verifies a ball about
/// it and drops the pairs in it.
///
/// # Errors
/// [`BlendError::IntersectionFailed`] if an intersection of two of the curves fails.
///
/// # Cost
/// One intersection of two curves per pair of curves beyond a face both touch, a handful at most; nothing for a pair
/// without such curves.
fn contact_crossings(
    traced: &Traced,
    i: usize,
    j: usize,
    ci: &BTreeSet<usize>,
    cj: &BTreeSet<usize>,
) -> Result<Vec<(Vec3, f64)>, BlendError> {
    let (sheet, a, b) = (&traced.sheet, &traced.pieces[i], &traced.pieces[j]);
    let rolled = |piece: &TracedPiece, f: FaceId| (0..2).any(|s| piece.supports[s] == f && piece.rolls_on[s].is_some());
    let shared: BTreeSet<FaceId> = ci
        .intersection(cj)
        .filter_map(|&c| sheet.curves[c].kind.touched())
        .collect();
    let off = |set: &BTreeSet<usize>| -> Vec<(usize, FaceId)> {
        set.iter()
            .filter_map(|&c| match sheet.curves[c].kind {
                SheetCurveKind::Off(f, _) => Some((c, f)),
                _ => None,
            })
            .filter(|&(_, f)| !shared.contains(&f) && !rolled(a, f) && !rolled(b, f))
            .collect()
    };
    let theirs = off(cj);
    let mut out = Vec::new();
    for (c, f) in off(ci) {
        for &(d, _) in theirs.iter().filter(|&&(_, g)| g == f) {
            let (p, q) = (&sheet.curves[c], &sheet.curves[d]);
            let tol = larger_tolerance(p.tol, q.tol);
            let x = p
                .curve
                .intersect_curve(&q.curve, p.t0, p.t1, q.t0, q.t1, tol)
                .map_err(|why| failed(a.edge, SewPartner::Sheet(BlendCell::Blend(b.edge)), why))?;
            out.extend(x.points.into_iter().map(|x| (x.position, tol)));
        }
    }
    Ok(out)
}

/// The corners where curves of both sets end: the crossings of contact curves of two pieces (B6) and the corners of
/// a mitre at a common vertex.
fn shared_corners(sheet: &super::sheet::Sheet, ci: &BTreeSet<usize>, cj: &BTreeSet<usize>) -> Vec<usize> {
    let ends = |set: &BTreeSet<usize>| -> BTreeSet<usize> {
        set.iter()
            .flat_map(|&c| [sheet.curves[c].start, sheet.curves[c].end])
            .flatten()
            .collect()
    };
    ends(ci).intersection(&ends(cj)).copied().collect()
}

/// One Edge imprinted on a support. The imprint records which blend it belongs to and, where a sheet
/// Lane replaces a Lane of the support, the direction of that Lane. A continuation has no replacement.
#[derive(Clone, Copy)]
pub(super) struct StripBoundary {
    pub(super) owner: usize,
    pub(super) replacement: Option<Direction>,
}

/// The strips of the supports, as regions of Faces that hang together ([`strips`]).
#[derive(Default)]
pub(super) struct Regions {
    /// Per strip the number of its region, from 0.
    pub(super) of_strip: BTreeMap<FaceId, usize>,
    /// The Edges inside the regions: across them their strips hang together.
    pub(super) inner: BTreeSet<EdgeId>,
}

/// The regions of the supports bounded by the old and new rims. The old rim loses both Lanes of every blended Edge. At
/// the new rim the sheet replaces the Lane with its direction. A region with either kind of Lane goes in full, including
/// a region between overlapping bands.
///
/// A continuation separates regions without a sheet Lane there. Between imprints the region continues
/// across smooth joins, across the Edges inside an inherited corner and within one support at one place.
///
/// # Preconditions
/// `support_of` names every piece of every imprinted support. The Edges of `boundary` and the pieces of
/// the blended Edges have the direction of their Curves before splitting.
///
/// # Cost
/// One walk of the reached Faces. For L visited Lanes, B boundary and crossed Edges after expanding the
/// splits and S entries in `support_of`, O((L + B) log(L + B + S)) time and O(L + B) additional storage.
fn strips(
    world: &World,
    traced: &Traced,
    support_of: &BTreeMap<FaceId, FaceId>,
    boundary: &BTreeMap<EdgeId, StripBoundary>,
    split_pieces: &[EdgePieces],
) -> Regions {
    let mut starts = Vec::new();
    for &edge in &traced.sheet.blended {
        for piece in pieces_of(split_pieces, edge) {
            starts.extend(world.edge(piece).faces().map(|f| f.id()));
        }
    }
    for (&edge, rim) in boundary {
        starts.extend(
            world
                .edge(edge)
                .lanes()
                .filter(|l| Some(l.direction()) == rim.replacement)
                .map(|l| l.face().id()),
        );
    }
    let crossed: BTreeSet<EdgeId> = traced
        .corners
        .iter()
        .filter_map(|c| c.inherited.as_ref())
        .flat_map(|i| i.crossed())
        .flat_map(|e| pieces_of(split_pieces, e))
        .collect();
    let mut regions = Regions::default();
    let mut count = 0;
    let mut stack = Vec::new();
    for start in starts {
        let before = regions.of_strip.len();
        stack.push(start);
        while let Some(f) = stack.pop() {
            let Some(support) = support_of.get(&f) else { continue };
            if regions.of_strip.contains_key(&f) {
                continue;
            }
            regions.of_strip.insert(f, count);
            for lane in world.face(f).lanes() {
                let edge = lane.edge();
                if boundary.contains_key(&edge.id()) {
                    continue;
                }
                let Some(beyond) = lane.partner().map(|other| other.face().id()) else {
                    continue;
                };
                let Some(its_support) = support_of.get(&beyond) else {
                    continue;
                };
                let same_support = its_support == support && !edge.lies_at_two_places();
                if same_support || edge.is_smooth() || crossed.contains(&edge.id()) {
                    regions.inner.insert(edge.id());
                    stack.push(beyond);
                }
            }
        }
        if regions.of_strip.len() > before {
            count += 1;
        }
    }
    regions
}

/// Per cut whether it belongs to a mitre of two blends beyond the contact curves of one of them (`beyond_contacts`,
/// [`beyond_its_contacts`]). The surfaces of two blends cut each other in one curve, which the points where it crosses
/// the body divide into several cuts. Where one of these lies on the side on which both blends work ([`is_mitred_at`]),
/// the whole curve is their mitre: its other cuts, on the boundary of the body and past it, go on splitting both pieces
/// where nothing of either stays.
///
/// | Where the contact curves end before the mitre | The mitre |
/// |---|---|
/// | A wall thinner than the radius of the round of its rim has no contact curve on its far side | Crosses the wall from each corner of the rim, along the boundary at first, and leaves it on the far side |
/// | Two edges opposite each other at a vertex of four, whose rounds roll on two bands of a chamfer | Leads from one band to the other over the mitre of the chamfer |
/// | Two chamfers of different widths meet over a face that widens beside the shared vertex | Goes on in the material from the contact curve of one to that of the other |
///
/// # Preconditions
/// No face of the body has been replaced yet, and `beyond_contacts` has an entry per cut.
///
/// # Cost
/// Per cut beyond the contacts that of [`is_mitred_at`], and a lookup among the pairs of pieces with such a mitre.
fn mitres_beyond_contacts(
    world: &World,
    body: BodyId,
    traced: &Traced,
    (cuts, beyond_contacts): (&[SewCut], &[bool]),
    edge_vertices: &[Vec<VertexId>],
) -> Vec<bool> {
    let pair = |cut: &SewCut| match cut.other {
        SewOther::Piece(other) => Some([cut.piece.min(other), cut.piece.max(other)]),
        SewOther::Face(_) => None,
    };
    let mitred: BTreeSet<[usize; 2]> = cuts
        .iter()
        .zip(beyond_contacts)
        .filter(|&(_, &beyond)| beyond)
        .filter_map(|(cut, _)| {
            pair(cut).filter(|&pieces| is_mitred_at(world, body, traced, (cut, pieces), edge_vertices))
        })
        .collect();
    cuts.iter()
        .zip(beyond_contacts)
        .map(|(cut, &beyond)| beyond && pair(cut).is_some_and(|pieces| mitred.contains(&pieces)))
        .collect()
}

/// Whether the blends of the two `pieces` of `cut` both work where it lies: their edges share a vertex of `body`, and
/// the middle of the cut lies in the material of the body where they are convex, in the air where they are concave. Two
/// convex blends both take material away there, and what they leave is bounded by the surfaces of both; two concave ones
/// fill it. On the other side of the boundary of the body nothing is taken away or filled, and on the boundary itself
/// the blends end.
///
/// The extension of a blend beyond its mitre can cut a third blend whose edge has no vertex in common with it. That cut
/// is no mitre, wherever it lies.
///
/// # Preconditions
/// No face of the body has been replaced yet.
///
/// # Cost
/// A comparison of the two or fewer ends of two edges, and where they share one a classification against the body.
fn is_mitred_at(
    world: &World,
    body: BodyId,
    traced: &Traced,
    (cut, [a, b]): (&SewCut, [usize; 2]),
    edge_vertices: &[Vec<VertexId>],
) -> bool {
    if !edge_vertices[a].iter().any(|v| edge_vertices[b].contains(v)) {
        return false;
    }
    let [a, b] = [a, b].map(|i| traced.pieces[i].convex);
    a == b && works_at(world.body(body), cut.curve.eval((cut.t0 + cut.t1) / 2.0), a)
}

/// Whether `cut` lies, at its middle, beyond the end of the edge of its piece or of the other piece of the cut (their
/// ranges before the splits in `edge_ranges`) where neither contact curve of that piece lies on a support or on an
/// edge. No ball of the blend touches anything there, and nothing of the piece there stays. Two pieces on one surface,
/// the rounds of the ends of two arms on one line, each reach beyond the other: of their two cuts with a wall of one
/// arm, which lie on each other, only that of the blend of this arm bounds it. And the extension of a blend beyond its
/// mitre cuts a third blend that it never meets: that cut splits nothing.
///
/// # Cost
/// One lookup of the place on the blend and a walk over the rim of the piece.
fn beyond_its_contacts(traced: &Traced, cut: &SewCut, edge_ranges: &[(f64, f64)]) -> bool {
    let middle = (cut.t0 + cut.t1) / 2.0;
    let dead = |i: usize, uv: Vec2| {
        let piece = &traced.pieces[i];
        let (a, b) = piece.range;
        beyond_contacts_at(traced, i, piece.blended.place_of(uv, (a + b) / 2.0).x, edge_ranges[i])
    };
    dead(cut.piece, cut.on_piece.eval(middle))
        || matches!(cut.other, SewOther::Piece(j) if dead(j, cut.on_other.eval(middle)))
}

/// Whether the cross section at `u` of the piece `i` lies beyond the end of its edge (over `edge_range` before the
/// splits) where neither contact curve of the piece lies on a support or on an edge.
///
/// # Cost
/// A walk over the rim of the piece.
fn beyond_contacts_at(traced: &Traced, i: usize, u: f64, edge_range: (f64, f64)) -> bool {
    if Range::new(edge_range.0, edge_range.1).holds(u) == Placement::Within {
        return false;
    }
    let piece = &traced.pieces[i];
    !traced.sheet.pieces[i].loops.iter().flatten().any(|l| {
        let c = &traced.sheet.curves[l.curve];
        match c.kind {
            SheetCurveKind::Contact(..) => Range::new(c.t0, c.t1).holds(u) == Placement::Within,
            // In the parameter of the edge, which a contact curve lying on it may run at another rate: its contact
            // point at u lies on the stretch or beyond it, where another round on the same circle takes over.
            SheetCurveKind::OnEdge(_) => piece.contacts.iter().flatten().any(|contact| {
                if !contact.curve.evaluated_at(u) {
                    return false;
                }
                let at = contact.curve.eval(u);
                let (s, _) = c.curve.project(at, c.t0, c.t1);
                classify(at.dist(c.curve.eval(s)), c.tol + contact.tolerance()) != Comparison::Greater
            }),
            SheetCurveKind::EndOn(..)
            | SheetCurveKind::Section
            | SheetCurveKind::Rim(_)
            | SheetCurveKind::RunOut(..)
            | SheetCurveKind::Cap(..)
            | SheetCurveKind::Mitre => true,
            SheetCurveKind::Cross
            | SheetCurveKind::Extension(_)
            | SheetCurveKind::ExtensionAcross(..)
            | SheetCurveKind::Seam(_)
            | SheetCurveKind::Free
            | SheetCurveKind::Off(..) => false,
        }
    })
}

/// Whether `branch`, a branch of the cut of a piece with `face`, is nothing but cap edges of that face on the piece
/// (`caps`) and the surface of the face continued beside it: the branch meets a cap edge (it runs along it, or
/// begins or ends at one of its ends), and every stretch of it that no cap edge covers lies outside the face.
/// On a traced wall, the cap Edges already give the parts of the cut that bound its growth. A branch
/// disjoint from them is a separate cut only where it actually meets the Face. This applies to every
/// subdivision of a branch, including a visit that supplied no cap Edge.
///
/// A cap edge is the cut of the piece with the face that caps it, from one turn of the cap to the next, and a curve of
/// the rim of the piece. Past a turn another face caps the piece, and the surface of this one bounds nothing there,
/// also where its continuation runs through the piece: at a turn on a concave edge of the body the surfaces of both
/// faces go on inside the material, below the cap edge of the other. The search hands the continuation over as a
/// part of the branch of the cap edge or as a branch of its own that begins at the turn.
///
/// # Preconditions
/// The curves of `caps` are cap edges on `face`; the second curve of `branch` lies on the surface of `face`.
/// `on_wall` means the piece has a traced cap whose wall includes `face`.
///
/// # Errors
/// Returns the intersection failure if the branch cannot be checked against the Face boundary.
///
/// # Cost
/// Three projections per cap Edge, sorting the covered intervals and one classification per uncovered stretch.
/// Without a cap Edge on the branch, a wall may require crossings with the boundary of the Face.
fn is_its_cap_edges(
    branch: &IntersectionBranch,
    face: FaceRef<'_>,
    caps: &[&SheetCurve],
    on_wall: bool,
) -> Result<bool, IntersectionError> {
    let place = |p: Vec3| branch.curve.project(p, branch.t0, branch.t1).0;
    let mut covered: Vec<(f64, f64)> = Vec::new();
    let mut meets = false;
    for cap in caps {
        let tol = branch.tolerance() + cap.tol;
        let [start, middle, end] = [cap.t0, (cap.t0 + cap.t1) / 2.0, cap.t1].map(|t| {
            let p = cap.curve.eval(t);
            let at = place(p);
            (at, p.coincides(branch.curve.eval(at), tol))
        });
        if middle.1 {
            covered.push((
                smaller_exact(
                    start.0,
                    end.0,
                    "the places of the two ends of a cap edge on one branch, in either order",
                ),
                larger_exact(
                    start.0,
                    end.0,
                    "the places of the two ends of a cap edge on one branch, in either order",
                ),
            ));
        }
        meets |= start.1 || middle.1 || end.1;
    }
    if !meets {
        return Ok(on_wall
            && !face.meets(
                &branch.curve,
                &branch.pcurve_b,
                branch.t0,
                branch.t1,
                floored_tolerance(branch.tolerance()),
            )?);
    }
    covered.sort_by(|p, q| {
        compare_exact(
            p.0,
            q.0,
            "the starts of stretches of one branch, equal ones in any order",
        )
    });
    // A stretch of the branch from `from` to `to` that no cap edge covers: empty, or beside the face.
    let beside = |from: f64, to: f64| match compare_parameters(from, to) {
        Comparison::Less => face.classify(branch.pcurve_b.eval((from + to) / 2.0)) == Containment::Outside,
        Comparison::Within | Comparison::Greater => true,
    };
    let mut from = branch.t0;
    for &(start, end) in &covered {
        if !beside(from, start) {
            return Ok(false);
        }
        from = larger_exact(
            from,
            end,
            "the end of what the cap edges cover so far, places on one branch",
        );
    }
    Ok(beside(from, branch.t1))
}

/// The pieces of a Face after imprinting that are still present in the World. The
/// original ID may stay on either side of a cut. Each piece uses the original Surface.
///
/// # Cost
/// One table lookup and one arena lookup per piece visited, without allocation.
fn imprinted_faces<'w>(
    world: &'w World,
    imprints: &'w BTreeMap<FaceId, Vec<FaceId>>,
    original: &'w FaceId,
) -> impl Iterator<Item = FaceRef<'w>> {
    imprints
        .get(original)
        .map_or(std::slice::from_ref(original), Vec::as_slice)
        .iter()
        .filter_map(|&f| world.faces().try_get(f).map(|_| world.face(f)))
}

/// Whether `cut` lies wholly on the continuation of the surface of a face beyond that face, which stays as it is: a
/// face that does not grow up to the sheet (not in `growing`, [`growing_faces`]), whose boundary the cut does not
/// meet. Such a cut bounds nothing. It comes from the search for cuts, which reaches beyond every face that may grow
/// and follows every branch that meets a face as far as it runs. The pieces are not split at such a cut; its edge goes
/// with the other edges no lane uses in C7.
///
/// # Errors
/// [`BlendError::IntersectionFailed`] if the crossings with the boundary of the face fail; [`BlendError::Unclosed`]
/// with a piece of a support whose imprint left it loops that bound no region.
///
/// # Cost
/// For a cut with a face that does not grow one classification and the crossings of the cut with its lanes.
fn lies_beyond_its_face(
    world: &World,
    traced: &Traced,
    cut: &SewCut,
    growing: &BTreeMap<FaceId, [bool; 2]>,
    support_pieces: &BTreeMap<FaceId, Vec<FaceId>>,
) -> Result<bool, BlendError> {
    let SewOther::Face(f) = cut.other else {
        return Ok(false);
    };
    if growing.contains_key(&f) {
        return Ok(false);
    }
    // A support of another blend is split by its imprint, into the pieces its cuts are asked of.
    let middle = cut.on_other.eval((cut.t0 + cut.t1) / 2.0);
    for face in imprinted_faces(world, support_pieces, &f) {
        match face.try_classify(middle) {
            Some(Containment::Outside) => {}
            Some(_) => return Ok(false),
            None => return Err(BlendError::Unclosed(face.id(), None)),
        }
        let crossings = face
            .crossings(
                &cut.curve,
                &cut.on_other,
                cut.t0,
                cut.t1,
                floored_tolerance(cut.deviation),
            )
            .map_err(|why| failed(traced.pieces[cut.piece].edge, SewPartner::Face(face.id()), why))?;
        if !crossings.is_empty() {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Whether a branch of `x`, the intersection of a piece with `face` within the range of the face grown by twice the
/// largest local tolerance (the narrow search of C2), meets the face ([`FaceAlgorithmsFaceRef::meets`]) and ends at
/// the rim of that range: at a point where only the search region ends (a `Boundary` without a reason), off the range
/// of the face grown by one such tolerance. Its cut with the face runs on beyond the rim, and the judgment keeps it
/// whole ([`lies_beyond_its_face`]). A touch that lies outside the piece or on its rim supplies
/// no cut to extend. A transverse branch can enter the piece farther along the extension.
///
/// # Errors
/// [`IntersectionError::NotConverged`] if the crossings of a branch with the boundary of the face fail.
///
/// # Cost
/// Per branch with such an end a classification and, off the face, its crossings with the boundary of the face.
fn leaves_its_range(
    piece: &TracedPiece,
    face: FaceRef<'_>,
    x: &SurfaceIntersection,
) -> Result<bool, IntersectionError> {
    let face_range = face.surface().grown_range(face.uv_box(), MAX_LOCAL_TOL);
    for branch in &x.branches {
        let BranchEnds::Open(start, end) = branch.ends else {
            continue;
        };
        let at_rim = [start, end].iter().any(|&k| {
            let p = &x.points[k];
            matches!(p.kind, PointKind::Boundary(None)) && !face_range.contains(p.uv_b)
        });
        let tol = floored_tolerance(branch.tolerance());
        if !at_rim || (branch.contact == Contact::Tangential && cut_inside(branch, piece).is_none()) {
            continue;
        }
        if face.meets(&branch.curve, &branch.pcurve_b, branch.t0, branch.t1, tol)? {
            return Ok(true);
        }
    }
    Ok(false)
}

/// The cuts of crossing faces that leave a common end with the cut of a face that does not grow, which bounds the
/// sheet there, to the outside of that face, out of the material, and lie off the face they cut, on the continuation of
/// its surface: there the sheet leaves the first face across its boundary for the other one, and the continuation of
/// the first face runs through the air beyond the other. Two narrow faces of an earlier blend that meet at a corner,
/// crossed by a wide blend that runs on through both up to the face beyond them: the cut of each on the plane of the
/// other runs off into the air over the face beyond, and as a crossing face neither would be held back by
/// [`lies_beyond_its_face`]; the piece of the sheet up to those continuations kept a rim off its supports and went.
///
/// The hand-over at a common end decides by the side of the other face, whatever the width of the faces, and only
/// towards a face that does not grow: the side the cut leaves the end to, against the normal of the other face there.
///
/// # Cost
/// A pass over the ends of the cuts; for a cut of a crossing face that shares an end with the cut of a face that does
/// not grow two derivatives and a normal per such pair, and one classification for a cut that leaves to the outside.
fn handed_over(
    world: &World,
    cuts: &[SewCut],
    crossing: &[FaceId],
    support_pieces: &BTreeMap<FaceId, Vec<FaceId>>,
    beyond_faces: &[bool],
) -> Vec<usize> {
    // The cuts with faces at each point, with the parameter of the cut there.
    let mut at_end: BTreeMap<usize, Vec<(usize, f64)>> = BTreeMap::new();
    for (k, cut) in cuts.iter().enumerate() {
        if let (SewOther::Face(_), Some([start, end])) = (cut.other, cut.ends) {
            at_end.entry(start).or_default().push((k, cut.t0));
            at_end.entry(end).or_default().push((k, cut.t1));
        }
    }
    let face_of = |k: usize| match cuts[k].other {
        SewOther::Face(f) => f,
        SewOther::Piece(_) => unreachable!("only cuts with faces are listed at the ends"),
    };
    let mut handed = Vec::new();
    for (k, cut) in cuts.iter().enumerate() {
        let (SewOther::Face(f), Some(ends)) = (cut.other, cut.ends) else {
            continue;
        };
        if !crossing.contains(&f) {
            continue;
        }
        // The cut leaves each end into its parameter range: at its start forwards, at its end backwards.
        let leaves_out = [(ends[0], cut.t0, 1.0), (ends[1], cut.t1, -1.0)]
            .into_iter()
            .any(|(p, t, inwards)| {
                let mut bounding = at_end.get(&p).into_iter().flatten().filter(|&&(j, _)| {
                    let g = face_of(j);
                    g != f && !crossing.contains(&g) && !beyond_faces[j]
                });
                let Some(&first) = bounding.next() else {
                    return false;
                };
                let Some(into) = (cut.curve.derivative(t) * inwards).normalized() else {
                    return false;
                };
                let lever = cut.curve.eval(cut.t0).dist(cut.curve.eval(cut.t1));
                std::iter::once(&first).chain(bounding).any(|&(j, s)| {
                    let out = world.face(face_of(j)).normal(cuts[j].on_other.eval(s));
                    let tol = floored_tolerance(cut.deviation) + floored_tolerance(cuts[j].deviation);
                    match into.side_within(out, lever, tol) {
                        Comparison::Greater => true,
                        Comparison::Less | Comparison::Within => false,
                    }
                })
            });
        if leaves_out && off_its_face(world, cut, support_pieces) {
            handed.push(k);
        }
    }
    handed
}

/// The cuts of faces that lie off the face they cut ([`off_its_face`]), at a place inside another face of the body on
/// its surface ([`FaceAlgorithmsFaceRef::shares_surface`]) that is no strip: on one surface each place is one face's,
/// and that face cuts the sheet along the same curve there, which bounds it. The cut of the first bounds nothing. Two
/// coplanar walls side by side at the end of a round whose ball stands beyond a smooth edge of the top: the cut of
/// each runs on over the other, and the two would split the sheet twice along one curve. The faces asked are those
/// with cuts, each as the pieces its imprint split it into.
///
/// # Cost
/// Per pair of faces with cuts [`FaceAlgorithmsFaceRef::shares_surface_with`], with what the extent of a face
/// computes kept for its further pairs. Per cut that lies off its face a projection and a classification per piece of
/// every other face on its surface.
fn on_another_face_of_its_surface(
    world: &World,
    cuts: &[SewCut],
    strips: &[FaceId],
    support_pieces: &BTreeMap<FaceId, Vec<FaceId>>,
) -> Vec<usize> {
    let faces: BTreeSet<FaceId> = cuts
        .iter()
        .filter_map(|cut| match cut.other {
            SewOther::Face(f) => Some(f),
            SewOther::Piece(_) => None,
        })
        .filter(|f| strips.binary_search(f).is_err())
        .collect();
    // Whether two faces lie on one surface: each pair compared once, with one extent per face.
    let mut extents: BTreeMap<FaceId, FaceExtent<'_>> = BTreeMap::new();
    let mut shared: BTreeMap<(FaceId, FaceId), bool> = BTreeMap::new();
    let mut on_one_surface = |a: FaceId, b: FaceId| {
        *shared.entry((a.min(b), a.max(b))).or_insert_with(|| {
            let (fa, fb) = (world.face(a), world.face(b));
            extents.entry(a).or_insert_with(|| FaceExtent::new(fa));
            extents.entry(b).or_insert_with(|| FaceExtent::new(fb));
            matches!(fa.shares_surface_with(fb, [&extents[&a], &extents[&b]]), Ok(true))
        })
    };
    let mut handed = Vec::new();
    for (k, cut) in cuts.iter().enumerate() {
        let SewOther::Face(f) = cut.other else {
            continue;
        };
        let Some(own) = imprinted_faces(world, support_pieces, &f).next() else {
            continue;
        };
        if !off_its_face(world, cut, support_pieces) {
            continue;
        }
        let middle = cut.curve.eval((cut.t0 + cut.t1) / 2.0);
        let inside = |g: FaceId| {
            let face = world.face(g);
            let (uv, _) = face.surface().project(middle, face.uv_box());
            face.classify(uv) == Containment::Inside
        };
        if faces
            .iter()
            .filter(|&&g| g != f)
            .flat_map(|g| imprinted_faces(world, support_pieces, g))
            .any(|g| on_one_surface(own.id(), g.id()) && inside(g.id()))
        {
            handed.push(k);
        }
    }
    handed
}

/// Whether the middle of `cut` lies outside the face it cuts, on the continuation of its surface: outside every piece
/// of the face, which its imprint splits. False for a cut between two pieces.
///
/// # Cost
/// A classification per piece of the face.
fn off_its_face(world: &World, cut: &SewCut, support_pieces: &BTreeMap<FaceId, Vec<FaceId>>) -> bool {
    let SewOther::Face(f) = cut.other else {
        return false;
    };
    let middle = cut.on_other.eval((cut.t0 + cut.t1) / 2.0);
    imprinted_faces(world, support_pieces, &f).all(|face| face.classify(middle) == Containment::Outside)
}

/// A cut of a piece off its Face ([`off_its_face`]) that bounds only what the cuts on their Faces leave of the piece.
struct LaterCut<'c> {
    cut: &'c SewCut,
    /// The cuts on their Faces it crosses between the ends of both: where one of them bounds the piece, it does not.
    crossed: Vec<&'c SewCut>,
}

/// The cuts of one piece in the order in which they bound it: those that do whatever the others do, and those that come
/// after them. A cut off its Face, on the continuation of its Surface ([`off_its_face`]), that crosses a cut on its
/// Face between the ends of both comes after it: two such cuts are no chords of one region together. The Face is there
/// and bounds the piece, the continuation beyond the other Face is not. E.g. a round that ends at the smooth Edge
/// between its wall and the cylinder of a rounded corner: beyond that Edge the cylinder goes on inside the round,
/// across the whole of it to beyond the wall at its other end.
///
/// # Parameters
/// - `cuts`: the cuts of the piece, and whether all of them off their Faces come later: those of a piece with a mitre
///   beyond its Edge.
///
/// # Errors
/// [`BlendError::IntersectionFailed`] if the crossing of two cuts fails.
///
/// # Cost
/// A classification per cut; one intersection of two Curves per cut off its Face and cut on its Face whose boxes meet.
fn behind_cuts_on_faces<'c>(
    world: &World,
    traced: &Traced,
    points: &[SewPoint],
    (cuts, all_later): (Vec<&'c SewCut>, bool),
    support_pieces: &BTreeMap<FaceId, Vec<FaceId>>,
) -> Result<(Vec<&'c SewCut>, Vec<LaterCut<'c>>), BlendError> {
    let off: Vec<bool> = cuts
        .iter()
        .map(|cut| off_its_face(world, cut, support_pieces))
        .collect();
    let on_faces = || cuts.iter().zip(&off).filter(|&(_, &off)| !off).map(|(&cut, _)| cut);
    let (mut first, mut later) = (Vec::with_capacity(cuts.len()), Vec::new());
    for (&cut, &beyond) in cuts.iter().zip(&off) {
        let mut crossed = Vec::new();
        for other in on_faces().filter(|_| beyond) {
            let blend = |cut: &SewCut| traced.pieces[cut.piece].edge;
            if cross_between_their_ends(points, cut, other)
                .map_err(|why| failed(blend(cut), SewPartner::Sheet(BlendCell::Blend(blend(other))), why))?
            {
                crossed.push(other);
            }
        }
        if (beyond && all_later) || !crossed.is_empty() {
            later.push(LaterCut { cut, crossed });
        } else {
            first.push(cut);
        }
    }
    Ok((first, later))
}

/// Whether two cuts cross each other at a point that is no end of either: a crossing within the tolerances of an end is
/// that end. A cut that touches the other stays on its side of it, and a closed cut has no end.
///
/// # Errors
/// [`IntersectionError`] if the intersection of both Curves fails.
///
/// # Cost
/// Two boxes; where they meet one intersection of two Curves.
fn cross_between_their_ends(points: &[SewPoint], a: &SewCut, b: &SewCut) -> Result<bool, IntersectionError> {
    let along = |cut: &SewCut| cut.curve.bounding_box(cut.t0, cut.t1).expanded(cut.deviation);
    if !along(a).intersects(&along(b)) {
        return Ok(false);
    }
    let tol = floored_tolerance(a.deviation) + floored_tolerance(b.deviation);
    let x = a.curve.intersect_curve(&b.curve, a.t0, a.t1, b.t0, b.t1, tol)?;
    let at_an_end = |position: Vec3| {
        [a, b]
            .into_iter()
            .flat_map(|cut| cut.ends)
            .flatten()
            .any(|end| points[end].position.coincides(position, points[end].tol + tol))
    };
    Ok(x.points
        .iter()
        .any(|p| p.contact == Contact::Transversal && !at_an_end(p.position)))
}

/// Partition every piece on the sheet before the wall edits. A cut can bound a
/// chord of either participant. Its unused copies on the sheet are discarded,
/// while its Edge on the Body remains available to the walls.
///
/// # Errors
/// As for the partition by chords and the imprint of rings.
///
/// # Cost
/// O(K log K) to index K cuts plus their order ([`behind_cuts_on_faces`]), the partitions and imprints on each piece.
fn split_at_cuts(
    world: &mut World,
    traced: &Traced,
    sheet_body: &mut SheetBody,
    (cuts, splits_piece): (&mut [SewCut], &[bool]),
    mitres_beyond: &[bool],
    (support_pieces, points): (&BTreeMap<FaceId, Vec<FaceId>>, &[SewPoint]),
    names: &[Name],
) -> Result<Vec<Region>, BlendError> {
    let mut by_piece = vec![Vec::new(); traced.sheet.pieces.len()];
    let mut in_mitres_beyond = BTreeSet::new();
    for (k, cut) in cuts.iter().enumerate() {
        if !splits_piece[k] {
            continue;
        }
        by_piece[cut.piece].push(cut);
        if let SewOther::Piece(j) = cut.other {
            by_piece[j].push(cut);
            if mitres_beyond[k] {
                in_mitres_beyond.extend([cut.piece, j]);
            }
        }
    }
    let mut regions = Vec::with_capacity(by_piece.len());
    for (piece, on_piece) in by_piece.into_iter().enumerate() {
        let face = sheet_body.piece_face(piece);
        if on_piece.is_empty() {
            regions.push(Region { piece, face });
            continue;
        }
        let (first, later) = behind_cuts_on_faces(
            world,
            traced,
            points,
            (on_piece, in_mitres_beyond.contains(&piece)),
            support_pieces,
        )?;
        let partition = split_region(world, face, piece, &first, &later)?;
        let faces = sheet_body.replace_piece(world, &traced.sheet, piece, &names[piece], partition.regions);
        regions.extend(
            imprint_rings(world, faces, partition.rings)?
                .into_iter()
                .map(|face| Region { piece, face }),
        );
    }
    // The edges on the sheet of the cuts no region took: of a cut with a face its edge on the piece, of a cut between
    // two pieces both where neither took it (one of them alone is the place the other is counted at).
    let unused = |world: &World, e: Option<EdgeId>| e.is_some_and(|e| world.edge(e).lanes().next().is_none());
    for c in cuts.iter_mut() {
        let bare: Vec<EdgeId> = match c.other {
            SewOther::Face(_) => c.own.filter(|&e| unused(world, Some(e))).into_iter().collect(),
            SewOther::Piece(_) if unused(world, c.own) && unused(world, c.edge) => {
                c.own.into_iter().chain(c.edge).collect()
            }
            SewOther::Piece(_) => Vec::new(),
        };
        for e in bare {
            sheet_body.discard(world, e);
            for side in [&mut c.edge, &mut c.own] {
                if *side == Some(e) {
                    *side = None;
                }
            }
        }
    }
    Ok(regions)
}

/// What a gap in a loop of a crossing face is bounded by (C5).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Gap {
    /// A run of lanes from anchor to anchor: vertices on the sheet, reached from the ends of the run of lanes in strips
    /// by walking away from it.
    Anchored,
    /// The whole rim lies on strips or is bounded by stations. Its replacement
    /// is a ring or a closed chain of cuts.
    Strip,
    /// The Loop runs beyond the strips without reaching any station. Its replacement
    /// is the ring inside the Face. Without such a ring the Face goes with its wedge.
    Unanchored,
}

/// Lanes between successive surviving uses of a wall. Both ends belong to
/// the original Loop, even after the plan for another Loop is complete.
struct Opening {
    /// Old uses paired to a possible Lane of the band. They participate in
    /// the same section as the new uses between fixed wall Lanes.
    imprints: Vec<LaneId>,
    from: LaneId,
    to: LaneId,
    kind: Gap,
}

impl RerouteTables<'_> {
    /// Collect all sections that lose their old rim. An interval between stations
    /// stays or goes as a whole. Both Lanes of an Edge give it up together, except
    /// where the sheet itself supplies a partner. Propagate this equivalence before
    /// reading out any of the runs.
    ///
    /// # Cost
    /// O(L log L + K log K) time for L incident Lanes and K cuts and links, with
    /// one set index per Lane and one index per shared Edge.
    fn openings(
        &self,
        world: &World,
        body: BodyId,
        crossing: &[FaceId],
        cuts: &[SewCut],
        lost: &BTreeSet<FaceId>,
        rerouted: &BTreeSet<FaceId>,
    ) -> BTreeMap<FaceId, Vec<Opening>> {
        let initial: BTreeSet<_> = crossing.iter().copied().collect();
        let walls: BTreeSet<_> = cuts
            .iter()
            .filter_map(|cut| match cut.other {
                SewOther::Face(f) => Some(f),
                SewOther::Piece(_) => None,
            })
            .chain(self.links.iter().filter(|l| l.piece.is_some()).map(|l| l.face))
            .collect();
        let mut runs = BTreeMap::new();
        let mut loops = Vec::new();
        let mut seeds = Vec::new();
        let mut anchors = Vec::new();
        let mut lanes = Vec::new();
        for face in world.body(body).faces() {
            let f = face.id();
            if lost.contains(&f) || rerouted.contains(&f) {
                continue;
            }
            if initial.contains(&f) {
                runs.insert(f, Vec::new());
            } else if !walls.contains(self.origin.get(&f).unwrap_or(&f)) {
                continue;
            }
            for lp in face.loops() {
                let first = lanes.len();
                for l in lp.lanes() {
                    let e = l.edge().id();
                    seeds.push(
                        self.replaced.contains(&l.id())
                            || !self.sheet_edges.contains(&e)
                                && (self.strip_edges.contains(&e) && !self.rim_links.contains(&e)
                                    || self.under_links.contains(&e)),
                    );
                    anchors.push(l.start_vertex().is_some_and(|v| {
                        self.sheet_vertices.contains(&v.id())
                            || self.rim_anchors.get(&f).is_some_and(|a| a.contains(&v.id()))
                    }));
                    lanes.push(l);
                }
                if first != lanes.len() {
                    loops.push((f, first..lanes.len()));
                }
            }
        }
        let mut sets = pm_numerics::DisjointSets::new(lanes.len());
        let mut other = BTreeMap::new();
        for (_, span) in &loops {
            let mut last = span.end - 1;
            for i in span.clone() {
                if !anchors[i] {
                    sets.union(last, i);
                }
                let e = lanes[i].edge().id();
                if !self.sheet_edges.contains(&e)
                    && let Some(j) = other.insert(e, i)
                {
                    sets.union(i, j);
                }
                last = i;
            }
        }
        let mut removed = vec![false; lanes.len()];
        for (i, &seed) in seeds.iter().enumerate() {
            if seed {
                removed[sets.find(i)] = true;
            }
        }
        for (f, span) in loops {
            let run = &lanes[span.clone()];
            let n = run.len();
            let missing = |j| removed[sets.find(span.start + j)];
            let flags: Vec<_> = (0..n).map(missing).collect();
            if !flags.iter().any(|&v| v) {
                continue;
            }
            let out = runs.entry(f).or_default();
            let candidate = |i: usize| {
                let e = run[i].edge().id();
                !flags[i] && self.sheet_edges.contains(&e) && self.strip_edges.contains(&e)
            };
            let involved = |i| flags[i] || candidate(i);
            let imprints = |i: usize, len: usize| {
                (0..len)
                    .map(|k| (i + k) % n)
                    .filter(|&j| candidate(j))
                    .map(|j| run[j].id())
                    .collect()
            };
            if (0..n).all(involved) {
                let anchored = anchors[span.clone()].iter().any(|&v| v);
                let strip = seeds[span].iter().all(|&v| v);
                out.push(Opening {
                    imprints: imprints(0, n),
                    from: run[0].id(),
                    to: run[n - 1].id(),
                    kind: if strip || anchored { Gap::Strip } else { Gap::Unanchored },
                });
                continue;
            }
            for i in 0..n {
                if !involved(i) || involved((i + n - 1) % n) {
                    continue;
                }
                let mut j = i;
                let mut removed = flags[i];
                while involved((j + 1) % n) {
                    j = (j + 1) % n;
                    removed |= flags[j];
                }
                if !removed {
                    continue;
                }
                out.push(Opening {
                    imprints: imprints(i, (j + n - i) % n + 1),
                    from: run[i].id(),
                    to: run[j].id(),
                    kind: Gap::Anchored,
                });
            }
        }
        runs
    }
}

/// A full replacement of an interval on one Loop. Tracing fixes the oriented
/// Lanes, periodic shifts, cut uses and inherited blend sides together.
struct Replacement {
    run: LoopReroute,
    cuts: Vec<EdgeId>,
    sides: Vec<(EdgeId, Direction, BlendSide)>,
}

/// Trace a section against the intact wall. An entire Loop may disappear
/// together with its strip, leaving no replacement.
///
/// # Errors
/// A missing or ambiguous oriented section leaves the wall unclosed.
fn trace_section(
    world: &World,
    c: FaceId,
    gap: Opening,
    tables: &RerouteTables<'_>,
    cuts: &[SewCut],
    intervals: &wall::Intervals,
) -> Result<Option<Replacement>, BlendError> {
    let RerouteTables {
        traced,
        strip_edges,
        links,
        edge_ranges,
        ..
    } = *tables;
    let Opening {
        from,
        to,
        kind,
        imprints,
    } = gap;
    let start = world.lane(from).start_vertex().map(|v| v.id());
    let end = world.lane(to).end_vertex().map(|v| v.id());
    let n = cuts.len();
    let mine = intervals.incident(
        (kind == Gap::Anchored && imprints.is_empty())
            .then_some(start)
            .flatten(),
    );
    let rings = || mine.iter().copied().filter(|&k| intervals.ends(k).is_none());
    let exposed = wall::growth(world, from, to, strip_edges, traced.largest_radius());
    let section = || {
        let mut wall = wall::WallSection::new(exposed);
        for (i, &id) in imprints.iter().enumerate() {
            let l = world.lane(id);
            if let (Some(a), Some(b)) = (l.edge().start(), l.edge().end()) {
                wall.link(n + links.len() + i, [a.id(), b.id()], Some(l.direction()));
            }
        }
        for &k in mine {
            let Some([a, b]) = intervals.ends(k) else {
                continue;
            };
            if let Some(j) = k.checked_sub(n) {
                wall.link(k, [a, b], links[j].direction);
            } else {
                let cut = &cuts[k];
                if cut.own.is_none() {
                    continue;
                }
                let x = cut.curve.eval((cut.t0 + cut.t1) / 2.0);
                if !in_wedge_of_another(traced, cut.piece, x, edge_ranges) {
                    wall.cut(world, tables, c, k, cut, [a, b]);
                }
            }
        }
        wall
    };
    let path = if kind == Gap::Strip {
        let grows = |k: usize| exposed[usize::from(traced.pieces[cuts[k].piece].convex)];
        let beyond_face = |k: usize| {
            k < n
                && !grows(k)
                && world
                    .face(c)
                    .try_classify(cuts[k].on_other.eval((cuts[k].t0 + cuts[k].t1) / 2.0))
                    == Some(Containment::Outside)
        };
        if !mine.is_empty() && mine.iter().all(|&k| beyond_face(k)) {
            return Ok(None);
        }
        let all: Vec<usize> = rings().collect();
        let facing = ring_facing_rim(world, traced, from, cuts, &all);
        match *facing.as_ref().map_or(&all[..], std::slice::from_ref) {
            [k] if k < n => vec![(
                k,
                cuts[k]
                    .keeps_left(world, traced, c)
                    .ok_or_else(|| cuts[k].unclosed(c, 0))?
                    != grows(k),
            )],
            [k] => vec![(k, true)],
            [] => section().closed(world, from).ok_or(BlendError::Unclosed(c, None))?,
            _ => return Err(BlendError::Unclosed(c, None)),
        }
    } else if kind == Gap::Unanchored {
        // Of the rings only those inside the face as it is: a ring beyond its rim (on the continuation of its
        // surface) is no rest of it.
        let face = world.face(c);
        let inside: Vec<usize> = rings()
            .filter(|&k| {
                let (pcurve, t) = match k.checked_sub(n) {
                    None => (&cuts[k].on_other, (cuts[k].t0 + cuts[k].t1) / 2.0),
                    Some(j) => {
                        let e = world.edge(links[j].edge);
                        (&links[j].pcurve, (e.t0() + e.t1()) / 2.0)
                    }
                };
                face.classify(pcurve.eval(t)) == Containment::Inside
            })
            .collect();
        let k = match inside[..] {
            [] => return Ok(None),
            [k] => k,
            _ => ring_facing_rim(world, traced, from, cuts, &inside).ok_or(BlendError::Unclosed(c, None))?,
        };
        // The face keeps the side of the ring away from its old rim, which lies in the wedge: run the ring so that
        // the start of the gap lies outside the region it bounds. A ring and a rim that bound nothing together
        // (around a torus, one winding and one not) leave the face without a side to keep.
        let (edge, pcurve) = match k.checked_sub(n) {
            None => (
                cuts[k].edge.expect("every cut is an edge before C5"),
                cuts[k].on_other.clone(),
            ),
            Some(j) => (links[j].edge, links[j].pcurve.clone()),
        };
        let ring = LoopSpec {
            lanes: vec![LaneSpec {
                edge,
                direction: Direction::Along,
                pcurve,
            }],
        };
        match rim_against_ring(world, from, &ring) {
            Some(Containment::Inside) => vec![(k, false)],
            Some(Containment::Outside | Containment::Boundary(..)) => vec![(k, true)],
            None => return Err(BlendError::Unclosed(c, None)),
        }
    } else {
        let (Some(start), Some(end)) = (start, end) else {
            return Err(BlendError::Unclosed(c, None));
        };
        section().between(start, end).ok_or_else(|| {
            let ends = [start, end].map(|v| world.vertex(v).point());
            BlendError::Unclosed(c, Some(Box::new(ends)))
        })?
    };
    // Across a joint the side must be established on both incident cuts.
    // At a tangency only the branch inside each bounded interval applies.
    let count = if start == end || kind != Gap::Anchored {
        path.len()
    } else {
        path.len().saturating_sub(1)
    };
    for (&(a, forward), &(b, next)) in path.iter().zip(path.iter().cycle().skip(1)).take(count) {
        if a < n && b < n && cuts[a].piece != cuts[b].piece {
            for (cut, j) in [(&cuts[a], usize::from(forward)), (&cuts[b], usize::from(!next))] {
                if cut.incidence(world, traced, c, j).is_none() && !cut.resolves_touch(world, traced, c, j) {
                    return Err(cut.unclosed(c, j));
                }
            }
        }
    }
    let mut lanes = Vec::with_capacity(path.len());
    let mut used = Vec::new();
    let mut sides = Vec::new();
    for (k, forward) in path {
        let direction = if forward { Direction::Along } else { Direction::Against };
        let (edge, pcurve) = if let Some(i) = k.checked_sub(n + links.len()) {
            let l = world.lane(imprints[i]);
            if let Some(side) = l.blend_side() {
                sides.push((l.edge().id(), direction, side));
            }
            (l.edge().id(), l.pcurve().clone())
        } else if let Some(j) = k.checked_sub(n) {
            let link = &links[j];
            if let Some(side) = link.side {
                sides.push((link.edge, direction, side));
            }
            (link.edge, link.pcurve.clone())
        } else {
            let edge = cuts[k].edge.expect("every wall cut is an Edge before attachment");
            used.push(edge);
            (edge, cuts[k].on_other.clone())
        };
        lanes.push(LaneSpec {
            edge,
            direction,
            pcurve,
        });
    }
    // The path attaches where the gap began: its curves moved by whole periods to start there.
    let first = world.lane(from);
    let e = first.edge();
    let anchor = first.pcurve().eval(match first.direction() {
        Direction::Along => e.t0(),
        Direction::Against => e.t1(),
    });
    let surface = world.face(c).surface().clone();
    let lanes = align(&surface, &lanes, world, Some(anchor), world.face(c).facing());
    Ok(Some(Replacement {
        run: LoopReroute {
            face: c,
            from,
            to,
            path: lanes,
        },
        cuts: used,
        sides,
    }))
}

impl Replacement {
    /// Install every section together. A strip incident on a new use gives
    /// up its Lanes in the same edit, even where an Edge has strips on both
    /// sides. Each new use receives the side of its own directed predecessor.
    ///
    /// # Errors
    /// A direction already claimed on a retained Edge leaves the Face unclosed.
    fn apply_all(
        world: &mut World,
        replacements: Vec<Self>,
        strips: &[FaceId],
        on_paths: &mut BTreeSet<EdgeId>,
    ) -> Result<(), BlendError> {
        let mut runs = Vec::with_capacity(replacements.len());
        let mut sides = Vec::new();
        let mut remove = BTreeSet::new();
        for r in replacements {
            let face = r.run.face;
            for lane in &r.run.path {
                remove.extend(
                    world
                        .edge(lane.edge)
                        .faces()
                        .map(|f| f.id())
                        .filter(|f| strips.binary_search(f).is_ok()),
                );
            }
            sides.extend(
                r.sides
                    .into_iter()
                    .map(|(edge, direction, side)| (face, edge, direction, side)),
            );
            on_paths.extend(r.cuts);
            runs.push(r.run);
        }
        crate::align::reroute(world, runs, &remove).map_err(|why| {
            let e = world.edge(why.edge);
            let ends = [e.t0(), e.t1()].map(|t| e.curve().eval(t));
            BlendError::Unclosed(why.face, Some(Box::new(ends)))
        })?;
        for (face, edge, direction, side) in sides {
            let grown = world
                .edge(edge)
                .lanes()
                .find(|l| l.face().id() == face && l.direction() == direction)
                .expect("each installed Lane belongs to its requesting Face and direction")
                .id();
            world.lane_mut(grown).set_blend_side(Some(side));
        }
        Ok(())
    }
}

/// The vertices where the open cuts of `cuts` with the face `source` end.
fn cut_ends<'a>(
    cuts: impl Iterator<Item = &'a SewCut> + 'a,
    points: &'a [SewPoint],
    source: FaceId,
) -> impl Iterator<Item = VertexId> + 'a {
    cuts.filter(move |cut| cut.other == SewOther::Face(source))
        .filter_map(|cut| cut.ends)
        .flatten()
        .filter_map(|point| points[point].vertex)
}

/// What [`rim_links`] asks about the sheet and the cuts.
struct RimTables<'a> {
    /// The faces that are rerouted.
    crossing: &'a [FaceId],
    /// The edges of the strips.
    strip_edges: &'a BTreeSet<EdgeId>,
    /// The edges of the sheet.
    sheet_edges: &'a BTreeSet<EdgeId>,
    /// The vertices of the sheet.
    sheet_vertices: &'a BTreeSet<VertexId>,
    /// The strips, ascending.
    strips: &'a [FaceId],
    /// The cuts of the pieces.
    cuts: &'a [SewCut],
    /// The sewing points the ends of the cuts index.
    points: &'a [SewPoint],
    /// The face of the body before C4 that every piece of an imprinted support comes from.
    origin: &'a BTreeMap<FaceId, FaceId>,
    /// Per cut whether it bounds nothing of its face: it lies beyond it ([`lies_beyond_its_face`]), was handed over
    /// ([`handed_over`]) or lies on another face of its surface ([`on_another_face_of_its_surface`]).
    beyond_faces: &'a [bool],
}

/// An edge of the body along which a crossing face grows, see [`rim_links`].
struct RimLink {
    /// The edge, which stays with the face on its other side.
    edge: EdgeId,
    /// The face that grows along the edge.
    face: FaceId,
    /// The curve of the edge on that face.
    pcurve: PCurve,
}

/// The existing edges along which a crossing face grows up to the sheet: at a vertex off the sheet of a lane of the
/// face in a strip, an edge that is no lane of the face, lies on its surface, is no edge of the sheet and ends at a
/// vertex of the sheet where a cut of the face ends too, one that bounds something of it (not beyond it,
/// [`lies_beyond_its_face`], [`handed_over`], [`on_another_face_of_its_surface`]); on its one side a strip, on the
/// other a face that stays.
///
/// A concave round of a wall at the foot of a curved rib: the strip takes the wall below the underside of the plate
/// over the rib, whose edge with the wall runs on from the crest line of the rib along its surface; the rib grows along
/// that edge up to the contact curve on the wall, and from there along its cut with the sheet.
///
/// Returned: the links, and per face the vertices where they begin, which anchor its gap.
///
/// # Cost
/// Per lane of a crossing face in a strip the edges at its vertices, and a closed form of curve x surface per
/// candidate.
fn rim_links(world: &World, t: &RimTables<'_>) -> (Vec<RimLink>, BTreeMap<FaceId, BTreeSet<VertexId>>) {
    let mut links: Vec<RimLink> = Vec::new();
    let mut anchors: BTreeMap<FaceId, BTreeSet<VertexId>> = BTreeMap::new();
    for &c in t.crossing {
        let face = world.face(c);
        let source = t.origin.get(&c).copied().unwrap_or(c);
        let bounding = t
            .cuts
            .iter()
            .zip(t.beyond_faces)
            .filter(|&(_, &beyond)| !beyond)
            .map(|(cut, _)| cut);
        let ends: BTreeSet<VertexId> = cut_ends(bounding, t.points, source).collect();
        for lane in face.lanes() {
            let edge = lane.edge();
            if !t.strip_edges.contains(&edge.id()) || t.sheet_edges.contains(&edge.id()) {
                continue;
            }
            for v in edge.vertices().filter(|v| !t.sheet_vertices.contains(&v.id())) {
                for x in v.edges() {
                    let far = x.vertices().find(|w| w.id() != v.id()).map(|w| w.id());
                    let sides: Vec<FaceId> = x.faces().map(|f| f.id()).collect();
                    let stays = sides.iter().filter(|f| t.strips.binary_search(f).is_err()).count();
                    if !far.is_some_and(|w| t.sheet_vertices.contains(&w) && ends.contains(&w))
                        || t.sheet_edges.contains(&x.id())
                        || sides.contains(&c)
                        || sides.len() != 2
                        || stays != 1
                        || links.iter().any(|l| l.edge == x.id())
                    {
                        continue;
                    }
                    let tol = floored_tolerance(x.tolerance());
                    let region = face.surface().grown_range(face.uv_box(), face.space_box().diagonal());
                    let Some(pcurve) = crate::merge::section(x, (x.t0(), x.t1()), face.surface(), region, tol) else {
                        continue;
                    };
                    links.push(RimLink {
                        edge: x.id(),
                        face: c,
                        pcurve,
                    });
                    anchors.entry(c).or_default().insert(v.id());
                }
            }
        }
    }
    (links, anchors)
}

/// What [`edges_under_links`] asks about the sheet and the cuts.
struct UnderLinkTables<'a> {
    /// The edges of the sheet.
    sheet_edges: &'a BTreeSet<EdgeId>,
    /// The cuts of the pieces.
    cuts: &'a [SewCut],
    /// The sewing points the ends of the cuts index.
    points: &'a [SewPoint],
    /// The face of the body before C4 that every piece of an imprinted support comes from.
    origin: &'a BTreeMap<FaceId, FaceId>,
}

/// The edges of the body that a link of a path replaces: between the same two vertices as a continuation of an edge
/// that lies on no support, along it, with a way around for each of their faces: that same link, or a cut of the face
/// that ends at one of the vertices. The top edge of a low step under the end of a round whose ball stands above the
/// step, which the wall above the step continues across: the riser of the step shrinks to its cut, the wall above it
/// grows along the continuation, and the face on top of the step takes the continuation in place of the edge.
///
/// # Cost
/// Per link the edges at one of its vertices, and per such edge the cuts.
fn edges_under_links(world: &World, t: &UnderLinkTables<'_>, links: &[Link]) -> BTreeSet<EdgeId> {
    let mut covered = BTreeSet::new();
    for link in links {
        if world.edges().try_get(link.edge).is_none() {
            continue;
        }
        let edge = world.edge(link.edge);
        let (Some(start), Some(end)) = (edge.start().map(|v| v.id()), edge.end().map(|v| v.id())) else {
            continue;
        };
        let middle = edge.curve().eval((edge.t0() + edge.t1()) / 2.0);
        let tol = floored_tolerance(edge.tolerance());
        let has_a_way = |face: FaceId| {
            let source = t.origin.get(&face).copied().unwrap_or(face);
            links.iter().any(|l| l.edge == link.edge && l.face == source)
                || cut_ends(t.cuts.iter(), t.points, source).any(|v| v == start || v == end)
        };
        for x in world.vertex(start).edges() {
            if x.id() == link.edge || t.sheet_edges.contains(&x.id()) || links.iter().any(|l| l.edge == x.id()) {
                continue;
            }
            let x_middle = x.curve().eval((x.t0() + x.t1()) / 2.0);
            if x.vertices().any(|v| v.id() == end)
                && x_middle.coincides(middle, tol + floored_tolerance(x.tolerance()))
                && x.faces().all(|f| has_a_way(f.id()))
            {
                covered.insert(x.id());
            }
        }
    }
    covered
}

/// Which of several closed cuts bounds the changed region with this rim.
/// The rim must be on the wedge side of the cut. In the other direction,
/// the cut must be on the same side of this rim as of the whole Face. Thus
/// a cut in a hole can only extend that hole's own rim. Winding Loops on a
/// doubly periodic Surface name their common strip by winding alone.
///
/// # Preconditions
/// The cuts already have Edges and the same original Face as the rim.
///
/// # Cost
/// One classification in each direction per ring, plus the test of the ball
/// against the Face. One copy of the old Loop.
fn ring_facing_rim(world: &World, traced: &Traced, from: LaneId, cuts: &[SewCut], rings: &[usize]) -> Option<usize> {
    if rings.len() < 2 {
        return None;
    }
    let rim = world.lane(from).r#loop();
    let face = rim.face();
    let old = LoopSpec {
        lanes: rim.lanes().map(|l| l.spec()).collect(),
    };
    let mut matched = None;
    for &k in rings {
        let cut = cuts.get(k)?;
        let c = face.id();
        let left = cut.keeps_left(world, traced, c)?;
        let ring = LoopSpec {
            lanes: vec![LaneSpec {
                edge: cut.edge?,
                direction: if left { Direction::Along } else { Direction::Against },
                pcurve: cut.on_other.clone(),
            }],
        };
        let middle = cut.on_other.eval((cut.t0 + cut.t1) / 2.0);
        if !bounds_wall_section(world, from, &old, &ring, middle)? || !cut.centre_behind_face(world, traced, c) {
            continue;
        }
        if matched.is_some() {
            return None;
        }
        matched = Some(k);
    }
    matched
}

/// Whether these oriented Loops face the same section. A nonseparating rim
/// needs the second Loop to enclose a region. A separating rim can be queried
/// on its own. None means that a side could not be established.
fn bounds_wall_section(world: &World, from: LaneId, old: &LoopSpec, ring: &LoopSpec, on_ring: Vec2) -> Option<bool> {
    let rim = world.lane(from).r#loop();
    let face = rim.face();
    if face.surface().is_doubly_periodic() && rim.winding() != (0, 0) {
        return Some(rim_against_ring_around(world, from, ring) == Some(Containment::Outside));
    }
    if rim_against_ring(world, from, ring) != Some(Containment::Outside) {
        return Some(false);
    }
    let in_face = face.try_classify(on_ring)?;
    let in_rim = face.try_classify_against(std::slice::from_ref(old), on_ring)?;
    Some(matches!(
        (in_face, in_rim),
        (Containment::Inside, Containment::Inside) | (Containment::Outside, Containment::Outside)
    ))
}

/// Where the rim of a gap lies against the side that a ring inside its face keeps: `Outside` where the ring faces the
/// rim, so that the rim and the ring, run against that side, bound the part of the face between them; `Inside` where
/// the ring keeps the side of the rim; `Boundary` where the rim touches the ring. The rim is the loop of the lane
/// `from`, asked at the start of that lane; `ring` runs with the side it keeps on its left. Empty where the rim and the
/// ring bound nothing together.
///
/// A ring that closes in the parameter plane bounds a disc on every surface, and a ring around a surface with at most
/// one period (a cylinder, a cone, a sphere) cuts it in two: the rim is classified against the ring alone. A ring
/// around a surface with two periods (a torus) cuts it nowhere in two, so that the ring alone bounds no region and a
/// classification against it has no answer; there the windings of the rim and the ring decide
/// ([`rim_against_ring_around`]).
///
/// # Preconditions
/// `ring` is a planned Loop on the Surface of the Face of `from`. Its Edges exist.
///
/// # Cost
/// A classification against one loop, or on a torus the windings of the ring and the rim.
fn rim_against_ring(world: &World, from: LaneId, ring: &LoopSpec) -> Option<Containment> {
    let lane = world.lane(from);
    let face = lane.face();
    if face.surface().is_doubly_periodic() && ring.winding(world, face.surface(), face.facing()) != (0, 0) {
        return rim_against_ring_around(world, from, ring);
    }
    face.try_classify_against(std::slice::from_ref(ring), lane.start_uv())
}

/// [`rim_against_ring`] for a ring around the surface, by the windings of the rim and the ring alone. Two loops that run
/// around the surface the same number of times in each direction, one of them against the other, bound together the
/// band between them. The face lies on the left of its rim and the ring inside the face, so the band between them in
/// the face lies on the left of the rim. Where the ring winds as the rim does, the side it keeps (its left) points away
/// from the rim, which lies outside it; where it winds the other way, its left points back to the rim, which lies
/// inside. A ring with any other winding (around another direction than the rim, or around a rim that closes in the
/// parameter plane) bounds nothing with the rim: empty. The windings do not see whether the rim touches the ring:
/// never `Boundary`.
///
/// On a surface with one period the classification against the ring alone tells the same for a rim around the surface
/// apart from the ring, which the tests compare.
///
/// # Preconditions
/// As for [`rim_against_ring`]. At least one Loop winds around the Surface.
///
/// # Cost
/// The windings of the ring and the rim: two evaluations of curves in the parameter plane per lane.
fn rim_against_ring_around(world: &World, from: LaneId, ring: &LoopSpec) -> Option<Containment> {
    let rim = world.lane(from).r#loop();
    let face = rim.face();
    let (u, v) = ring.winding(world, face.surface(), face.facing());
    let around = rim.winding();
    assert!(
        (u, v) != (0, 0) || around != (0, 0),
        "at least one Loop winds around the Surface"
    );
    if around == (u, v) {
        Some(Containment::Outside)
    } else if around == (-u, -v) {
        Some(Containment::Inside)
    } else {
        None
    }
}

impl SewCut {
    /// Whether the original Face keeps the side left of the oriented cut, away from
    /// the wedge removed or filled by the band. None at an unresolved tangency.
    fn keeps_left(&self, world: &World, traced: &Traced, face: FaceId) -> Option<bool> {
        self.keeps_left_at(world, traced, face, (self.t0 + self.t1) / 2.0)
    }

    /// The side at a specified station. The side between two events need not
    /// establish a transverse turn where the bands meet.
    fn keeps_left_at(&self, world: &World, traced: &Traced, face: FaceId, t: f64) -> Option<bool> {
        let p = self.curve.eval(t);
        let left = world
            .face(face)
            .normal(self.on_other.eval(t))
            .cross(self.curve.derivative(t));
        match toward_wedge(&traced.pieces[self.piece], left, side_of_edge(traced, self.piece, p)) {
            Comparison::Less => Some(true),
            Comparison::Greater => Some(false),
            Comparison::Within => None,
        }
    }

    /// Whether a cut on an established wall path keeps its side right up to a tangent joint.
    /// At the joint the wedge normal and wall normal are parallel. The rate at which they
    /// separate across the cut must resolve the same side as the interior of this interval.
    /// The ball of the band touches the wall at the joint as well. Where it crosses the wall there, as a ball does that
    /// touches a smaller round from inside, it cannot roll on, and the joint is none.
    ///
    /// The cut lies on both Surfaces within its tolerance, and so its tangent in their common tangent plane only within
    /// that tolerance over the cut: beside a touch the points between the last node of a traced branch and its end are
    /// corrected by nothing. The rates are those of the direction the tangent has in the plane. A tangent that leaves
    /// the plane by more than the tolerance belongs to no cut of the two Surfaces, and the joint is none.
    ///
    /// # Preconditions
    /// The cut joins this wall to its band, and `j` is 0 for the start or 1 for the end.
    ///
    /// # Cost
    /// Two second derivatives, two tangent rates and one side test inside the cut.
    fn resolves_touch(&self, world: &World, traced: &Traced, face: FaceId, j: usize) -> bool {
        let t = [self.t0, self.t1][j];
        let Some(tangent) = self.curve.derivative(t).normalized() else {
            return false;
        };
        let piece = &traced.pieces[self.piece];
        let wall = world.face(face);
        let sign = traced.sheet.pieces[self.piece].facing.normal_sign();
        let tol = self.deviation + LINEAR_RESOLUTION;
        let chord = self.curve.eval(self.t0).dist(self.curve.eval(self.t1));
        let reach = pm_numerics::smaller_exact(
            chord,
            piece.radius,
            "both the cut chord and the ball radius bound the lever",
        );
        let along = |surface: &Surface, uv: Vec2, sign: f64| {
            let d = surface.derivatives(uv.x, uv.y, 2);
            let shape = d.oriented_normal_by(sign)?;
            if !tangent.is_perpendicular_within(shape.n, reach, tol) {
                return None;
            }
            let velocity = d.resolved_parameters_of(tangent.perpendicular_to(shape.n).normalized()?)?;
            Some((shape.n, shape.rate(velocity)))
        };
        let Some((side, ds)) = along(
            &piece.blended.surface,
            self.on_piece.eval(t),
            if piece.convex { sign } else { -sign },
        ) else {
            return false;
        };
        let Some((normal, dn)) = along(wall.surface(), self.on_other.eval(t), wall.facing().normal_sign()) else {
            return false;
        };
        if !side.is_parallel_within(normal, piece.radius, tol)
            || ball_crosses(wall, self.on_other.eval(t), piece.convex, piece.radius)
        {
            return false;
        }
        // Differentiate side · (normal × tangent). The term containing the turn of the cut
        // vanishes at parallel normals. Approach the end from inside the interval.
        let change = ds - dn * normal.dot(side);
        let departure = change.dot(normal.cross(tangent)) * if j == 0 { 1.0 } else { -1.0 };
        let left = match pm_numerics::classify(departure * reach * reach, tol) {
            Comparison::Less => true,
            Comparison::Greater => false,
            Comparison::Within => return false,
        };
        self.keeps_left(world, traced, face) == Some(left)
    }

    /// The incidence of the retained Lane at a transverse end, positive at
    /// its start and negative at its end.
    fn incidence(&self, world: &World, traced: &Traced, face: FaceId, j: usize) -> Option<isize> {
        let along = self.keeps_left_at(world, traced, face, [self.t0, self.t1][j])?;
        Some(if along == (j == 0) { 1 } else { -1 })
    }

    /// True if at the middle of this cut of a blend with the face `c` the centre of the ball lies on the side of the face the
    /// ball belongs to: behind it (in the material) for a convex blend, before it (in the air) for a concave one. False
    /// also where the measurement does not tell the sides apart.
    ///
    /// # Cost
    /// One projection and two normals.
    fn centre_behind_face(&self, world: &World, traced: &Traced, c: FaceId) -> bool {
        let piece = &traced.pieces[self.piece];
        let t = (self.t0 + self.t1) / 2.0;
        let to_centre = -side_of_edge(traced, self.piece, self.curve.eval(t));
        let side = to_centre.side_within(
            world.face(c).normal(self.on_other.eval(t)),
            piece.radius,
            LINEAR_RESOLUTION,
        );
        side == if piece.convex {
            Comparison::Less
        } else {
            Comparison::Greater
        }
    }
}

/// The lost faces: the strips (removed already, their edges `strip_edges`) and the consumed faces, and every face
/// that borders a lost face at an edge that is no curve of the sheet and no cut on a path (`on_paths`), repeated.
///
/// # Errors
/// [`BlendError::Unclosed`] if that reaches a face that was rerouted.
fn spread_lost(
    world: &World,
    mut lost: BTreeSet<FaceId>,
    strip_edges: &BTreeSet<EdgeId>,
    sheet_edges: &BTreeSet<EdgeId>,
    on_paths: &BTreeSet<EdgeId>,
    rerouted: &BTreeSet<FaceId>,
) -> Result<BTreeSet<FaceId>, BlendError> {
    let mut edges: Vec<EdgeId> = strip_edges.iter().copied().collect();
    let mut stack: Vec<FaceId> = lost
        .iter()
        .copied()
        .filter(|&f| world.faces().try_get(f).is_some())
        .collect();
    loop {
        if let Some(f) = stack.pop() {
            edges.extend(world.face(f).edges().map(|e| e.id()));
        }
        let Some(e) = edges.pop() else {
            if stack.is_empty() {
                break;
            }
            continue;
        };
        if sheet_edges.contains(&e) || on_paths.contains(&e) || world.edges().try_get(e).is_none() {
            continue;
        }
        for o in world.edge(e).lanes() {
            let g = o.face().id();
            if lost.contains(&g) {
                continue;
            }
            if rerouted.contains(&g) {
                return Err(BlendError::Unclosed(g, None));
            }
            lost.insert(g);
            stack.push(g);
        }
    }
    Ok(lost)
}

/// The faces of the shells of `body` that lie whole in the spandrel of a convex blend: a shell apart from the supports,
/// no face of which a cut of the sheet reaches and a point of which lies beyond the ball of a piece ([`beside_ball`]).
/// The spandrel is the material the blend takes away, so a cavity in it goes with it, and its faces with the lost ones.
///
/// One point of the shell decides: no cut reaches it, so all of it lies on one side of the sheet.
///
/// # Cost
/// O(faces of the body) to gather the shells, and per shell apart a point and its cross section per piece.
fn cavities_in_spandrels(world: &World, traced: &Traced, body: BodyId, cuts: &[SewCut]) -> Vec<FaceId> {
    let on_sheet: BTreeSet<_> = traced
        .sheet
        .supports
        .iter()
        .filter(|&&f| world.faces().try_get(f).is_some())
        .map(|&f| world.face(f).shell().id())
        .collect();
    // A cut on the continuation of the surface of a face, beyond its rim, does not reach the face. Asked only of the
    // shells apart from the supports, whose faces the sewing has left as they were.
    let reached = |f: FaceId| {
        cuts.iter().any(|c| {
            c.other == SewOther::Face(f)
                && world.face(f).classify(c.on_other.eval((c.t0 + c.t1) / 2.0)) != Containment::Outside
        })
    };
    let mut out = Vec::new();
    for shell in world.body(body).shells() {
        let faces: Vec<FaceId> = shell.faces().map(|f| f.id()).collect();
        let Some(&first) = faces.first() else {
            continue;
        };
        if on_sheet.contains(&shell.id()) || faces.iter().any(|&f| reached(f)) {
            continue;
        }
        let face = world.face(first);
        let uv = face.inner_point();
        let point = face.surface().eval(uv.x, uv.y);
        let spandrel = traced.pieces.iter().any(|piece| {
            piece.convex
                && beside_ball(piece, point)
                    .is_some_and(|sector| classify(sector.beyond, LINEAR_RESOLUTION) == Comparison::Greater)
        });
        if spandrel {
            out.extend(faces);
        }
    }
    out
}

/// The surviving Faces of one piece, two binary searches in the list in piece order.
fn retained_regions(faces: &[(usize, FaceId)], piece: usize) -> &[(usize, FaceId)] {
    let start = faces.partition_point(|&(i, _)| i < piece);
    let end = faces.partition_point(|&(i, _)| i <= piece);
    &faces[start..end]
}

/// A cut off the wall sections must not meet both a surviving wall interior and
/// a retained band. Check complete Faces on the joined Body, after the removal
/// of empty Faces and the internal boundaries of each piece.
///
/// # Preconditions
/// The retained Faces are in piece order. The cuts are split at every change of
/// participant. A wall section has its Edges in `on_paths`.
///
/// # Errors
/// A cut on both participants breaks into the wall. A classification without a
/// decision leaves the wall unresolved.
///
/// # Cost
/// Two binary searches among the retained regions per cut. One classification
/// per wall descendant and, where needed, per surviving region of the band.
fn check_crossings(
    world: &World,
    faces: &[(usize, FaceId)],
    on_paths: &BTreeSet<EdgeId>,
    imprints: &BTreeMap<FaceId, Vec<FaceId>>,
    cuts: &[SewCut],
) -> Result<(), BlendError> {
    for cut in cuts {
        let SewOther::Face(f) = cut.other else { continue };
        let edge = cut.edge.expect("every wall cut has its Edge on the Body");
        if on_paths.contains(&edge) {
            continue;
        }
        let regions = retained_regions(faces, cut.piece);
        if regions.is_empty() {
            continue;
        }
        let middle = (cut.t0 + cut.t1) / 2.0;
        let classify = |face: FaceRef<'_>, at| face.try_classify(at).ok_or(BlendError::Unclosed(f, None));
        let at = cut.on_other.eval(middle);
        for wall in imprinted_faces(world, imprints, &f) {
            if classify(wall, at)? != Containment::Inside {
                continue;
            }
            let probe = cut.on_piece.eval(middle);
            for &(_, r) in regions {
                let face = world.face(r);
                if face.edges().any(|e| e.id() == edge) || classify(face, probe)? == Containment::Inside {
                    return Err(BlendError::Breakthrough(f));
                }
            }
        }
    }
    Ok(())
}

/// Support obligations left for the surviving regions. Established by
/// [`Material::pending`] before the first change of topology. The indices
/// refer to the unchanged list of traced pieces and their original walls.
struct Material {
    before: World,
    walls: Vec<(usize, FaceId)>,
}

impl Material {
    /// Discharge any bounds that hold over the whole band independently
    /// of its trim. Its final tolerance is at least linear resolution.
    ///
    /// # Cost
    /// Two checks of [`TracedPiece::whole_clearance`] per piece. Only
    /// remaining obligations keep the uncut World alive, sharing its
    /// unchanged pages.
    fn pending(world: &World, body: BodyId, traced: &Traced) -> Option<Self> {
        if world.body(body).kind() != BodyKind::Solid {
            return None;
        }
        let mut walls = Vec::new();
        for (i, piece) in traced.pieces.iter().enumerate() {
            for (index, id) in piece.supports.into_iter().enumerate() {
                let wall = world.face(id);
                let Some(level) = wall.surface().implicit() else {
                    continue;
                };
                let tolerance = LINEAR_RESOLUTION + wall.largest_edge_tolerance();
                if !piece.whole_clearance(index, wall, level, -tolerance) {
                    walls.push((i, id));
                }
            }
        }
        (!walls.is_empty()).then(|| Self {
            before: world.clone(),
            walls,
        })
    }

    /// Check the signed material condition on the surviving bands of a
    /// solid. A rectangle of the underlying Surface can extend past a trim
    /// of either participant. A violation needs a point interior to the
    /// band, a foot interior to the original support and the wrong side of
    /// the original Body. Neither trim nor partner changes during this check.
    ///
    /// # Errors
    /// [`BlendError::WrongMaterial`] with the participants, point and
    /// signed distance bounds. A loose bound, or a support without a
    /// signed distance, supplies no counterexample.
    ///
    /// # Cost
    /// Two binary searches per pending wall. One clearance check per
    /// surviving region on that wall. Only a strictly negative result needs the
    /// two trim queries and a Body classification.
    fn check(&self, after: &World, body: BodyId, traced: &Traced, faces: &[(usize, FaceId)]) -> Result<(), BlendError> {
        let solid = self.before.body(body);
        for &(i, id) in &self.walls {
            let piece = &traced.pieces[i];
            let wall = self.before.face(id);
            let level = wall
                .surface()
                .implicit()
                .expect("only supports with signed distance are pending");
            let side = super::sheet::centre_side(wall.facing(), piece.convex);
            for &(_, f) in retained_regions(faces, i) {
                let band = after.face(f);
                let surface = band.surface();
                let region = surface.domain(band.uv_box()).range;
                let tolerance = band.largest_edge_tolerance() + wall.largest_edge_tolerance();
                let Err(probe) = surface.verified_clearance(region, level, side, -tolerance) else {
                    continue;
                };
                let Some(bounds) = probe.violation(-tolerance) else {
                    continue;
                };
                let uv = probe.region.center();
                let p = surface.eval(uv.x, uv.y);
                let foot = level.uv_of(p, wall.uv_box().center());
                if band.try_classify(uv) != Some(Containment::Inside)
                    || wall.try_classify(foot) != Some(Containment::Inside)
                {
                    continue;
                }
                let wrong = if piece.convex {
                    Containment3::Outside
                } else {
                    Containment3::Inside
                };
                if solid.classify(p, None) == wrong {
                    return Err(BlendError::WrongMaterial(piece.edge, id, p, bounds));
                }
            }
        }
        Ok(())
    }
}

/// The regions bounded by chords and the closed cuts still to imprint on them.
/// A ring has at least one Lane and forms one cycle, including on periodic Surfaces.
struct Partition {
    regions: Vec<Vec<LoopSpec>>,
    rings: Vec<Vec<LaneSpec>>,
}

/// Imprint each ring on its unique containing Face. Assign all rings against the
/// same partition before the imprint distributes any nested Loops.
///
/// # Preconditions
/// The rings are closed, split at every meeting and have no Lanes on the sheet.
/// Each open interval of a ring lies on one side of the boundaries of the Faces.
///
/// # Errors
/// Report an unresolved attachment at the first unassigned interval or failed imprint.
///
/// # Cost
/// At most one classification per Face per ring when the piece is split into
/// several regions. One imprint per affected Face.
/// Temporary storage linear in the number of Faces and intervals.
fn imprint_rings(world: &mut World, faces: Vec<FaceId>, rings: Vec<Vec<LaneSpec>>) -> Result<Vec<FaceId>, BlendError> {
    if rings.is_empty() {
        return Ok(faces);
    }
    let mut imprints = vec![Vec::new(); faces.len()];
    for ring in rings {
        // The entire cycle lies on the piece. Only a chord could have separated
        // it from another region. No chord crosses a closed cut between events.
        let i = if faces.len() == 1 {
            0
        } else {
            let lane = &ring[0];
            let edge = world.edge(lane.edge);
            let probe = lane.pcurve.eval((edge.t0() + edge.t1()) / 2.0);
            let mut holder = None;
            for (i, &face) in faces.iter().enumerate() {
                let face = world.face(face);
                let reach = face.uv_box();
                if reach.is_finite() && !face.surface().region_holds(reach, probe) {
                    continue;
                }
                match face.try_classify(probe) {
                    Some(Containment::Inside) if holder.is_none() => holder = Some(i),
                    Some(Containment::Outside) => {}
                    _ => return Err(BlendError::NotManifold(vec![edge.middle()])),
                }
            }
            holder.ok_or_else(|| BlendError::NotManifold(vec![edge.middle()]))?
        };
        imprints[i].extend(ring.into_iter().map(|lane| ImprintEdge {
            edge: lane.edge,
            pcurve: lane.pcurve,
        }));
    }
    let mut split = Vec::with_capacity(faces.len());
    for (face, rings) in faces.into_iter().zip(imprints) {
        if rings.is_empty() {
            split.push(face);
        } else {
            split.extend(
                try_imprint_face(world, face, &rings, FreeNet::Refused)
                    .map_err(|_| BlendError::NotManifold(vec![world.edge(rings[0].edge).middle()]))?,
            );
        }
    }
    Ok(split)
}

/// Plan the chords of the piece and collect the rings on the resulting Faces. The cuts `later` may end a chord only
/// where the cuts `cuts` alone end none, and no longer once a cut they cross is part of one.
///
/// # Errors
/// A cut without an unambiguous region leaves an unresolved attachment.
fn split_region(
    world: &World,
    face: FaceId,
    piece: usize,
    cuts: &[&SewCut],
    later: &[LaterCut<'_>],
) -> Result<Partition, BlendError> {
    let face = world.face(face);
    let surface = face.surface();
    let region: Vec<_> = face
        .loops()
        .map(|l| LoopSpec {
            lanes: l.lanes().map(|lane| lane.spec()).collect(),
        })
        .collect();
    let lane_of = |c: &SewCut| LaneSpec {
        edge: if c.piece == piece { c.own } else { c.edge }.expect("a cut on a piece has its edge there"),
        direction: Direction::Along,
        pcurve: if c.piece == piece {
            c.on_piece.clone()
        } else {
            c.on_other.clone()
        },
    };
    if region.is_empty() {
        // A ring piece whose contact points are poles on both sides has no rim, and no cut can reach it: nothing of it
        // borders anything of the body.
        return Ok(Partition {
            regions: vec![region],
            rings: Vec::new(),
        });
    }
    let mut regions = vec![region];
    let mut rings = Vec::new();
    // The cuts that may end a chord, those of `cuts` the first `first` of them.
    let mut open: Vec<LaneSpec> = Vec::new();
    let mut first = 0;
    for (k, &c) in cuts.iter().chain(later.iter().map(|l| &l.cut)).enumerate() {
        let lane = lane_of(c);
        if c.ends.is_none() {
            rings.push(vec![lane]);
        } else if lane.start_vertex(world).is_some() && lane.end_vertex(world).is_some() {
            open.push(lane);
            if k < cuts.len() {
                first += 1;
            }
        }
    }
    // The Edges of the later cuts that go with the Edge of a cut that crosses them.
    let mut ruled_out: BTreeMap<EdgeId, Vec<EdgeId>> = BTreeMap::new();
    for l in later {
        for c in &l.crossed {
            ruled_out.entry(lane_of(c).edge).or_default().push(lane_of(l.cut).edge);
        }
    }
    let facing = face.facing();
    loop {
        let found = match find_chord(world, surface, facing, &regions, &open[..first])? {
            Some(chord) => Some(chord),
            None if first < open.len() => find_chord(world, surface, facing, &regions, &open)?,
            None => None,
        };
        let Some(RegionChord {
            region: at,
            boundary,
            path,
        }) = found
        else {
            break;
        };
        // The chord can come from a prefix of the open cuts. Retire
        // exactly its arcs and what they rule out from the full list,
        // preserving both groups.
        let mut used = vec![false; open.len()];
        let chord: Vec<_> = path
            .into_iter()
            .map(|(k, forward)| {
                used[k] = true;
                if forward { open[k].clone() } else { open[k].reversed() }
            })
            .collect();
        let gone: Vec<EdgeId> = chord
            .iter()
            .filter_map(|lane| ruled_out.get(&lane.edge))
            .flatten()
            .copied()
            .collect();
        for (used, lane) in used.iter_mut().zip(&open) {
            *used |= gone.contains(&lane.edge);
        }
        first -= used[..first].iter().filter(|&&took| took).count();
        let mut occupied = used.into_iter();
        open.retain(|_| !occupied.next().expect("one entry per open cut"));
        let r = regions.remove(at);
        let rim = &r[boundary].lanes;
        let n = rim.len();
        let (a, b) = (
            chord[0].start_vertex(world).expect("a chord starts at a vertex"),
            chord[chord.len() - 1]
                .end_vertex(world)
                .expect("a chord ends at a vertex"),
        );
        let i = (0..n)
            .find(|&k| rim[k].start_vertex(world) == Some(a))
            .expect("a chord starts on its boundary loop");
        let j = (0..n)
            .find(|&k| rim[k].start_vertex(world) == Some(b))
            .expect("a chord ends on its boundary loop");
        let run = |from: usize, to: usize| -> Vec<LaneSpec> {
            let count = (to + n - from) % n;
            (0..count).map(|m| rim[(from + m) % n].clone()).collect()
        };
        let mut first = run(j, i);
        first.extend(chord.iter().cloned());
        let mut second = run(i, j);
        second.extend(chord.iter().rev().map(LaneSpec::reversed));
        let mut halves = [first, second].map(|lanes| {
            vec![LoopSpec {
                lanes: align(surface, &lanes, world, None, facing),
            }]
        });
        // A chord on either rim of a periodic band splits off a disc; its other rim stays with the band. For
        // contractible boundaries the same classifier assigns every other loop to the side that contains it.
        let around = halves
            .each_ref()
            .map(|r| r[0].winding(world, surface, facing) != (0, 0));
        for (index, rim) in r.into_iter().enumerate().filter(|&(k, _)| k != boundary) {
            let edge = world.edge(rim.lanes[0].edge);
            let probe = rim.lanes[0].pcurve.eval((edge.t0() + edge.t1()) / 2.0);
            let holder = match around {
                [true, false] => 0,
                [false, true] => 1,
                [false, false] => {
                    let places = halves
                        .each_ref()
                        .map(|r| PlannedFace::new(world, surface, facing, r).try_classify(probe));
                    match places {
                        [Some(Containment::Inside), Some(Containment::Outside)] => 0,
                        [Some(Containment::Outside), Some(Containment::Inside)] => 1,
                        _ => return Err(BlendError::NotManifold(vec![surface.eval(probe.x, probe.y)])),
                    }
                }
                [true, true] => return Err(BlendError::NotManifold(vec![surface.eval(probe.x, probe.y)])),
            };
            if index == 0 {
                halves[holder].insert(0, rim);
            } else {
                halves[holder].push(rim);
            }
        }
        regions.extend(halves);
    }
    rings.extend(rings_of_open_cuts(world, &open));
    Ok(Partition { regions, rings })
}

/// Closed chains among the unused chords. The partition uses the same
/// admitted intervals for a whole ring and for a ring split at Vertices.
/// A continued wall can supply a complete cycle beyond its old trim.
///
/// # Cost
/// O(K log K) for indexing K intervals and a linear traversal of the graph.
fn rings_of_open_cuts(world: &World, open: &[LaneSpec]) -> Vec<Vec<LaneSpec>> {
    let CutGraph { nodes, arcs } = CutGraph::new(world, open);
    let edges: Vec<_> = arcs.into_iter().map(Some).collect();
    pm_numerics::simple_rings(nodes.len(), &edges)
        .into_iter()
        .map(|ring| {
            ring.into_iter()
                .map(|(i, along)| if along { open[i].clone() } else { open[i].reversed() })
                .collect()
        })
        .collect()
}

/// Incidences of the open cuts. Every arc has two ends. Their indices are
/// consecutive in first occurrence order, established by [`CutGraph::new`].
struct CutGraph {
    nodes: BTreeMap<VertexId, usize>,
    arcs: Vec<(usize, usize)>,
}

impl CutGraph {
    /// Index the cuts once for all boundaries of the current partition.
    fn new(world: &World, open: &[LaneSpec]) -> Self {
        let mut nodes = BTreeMap::new();
        let mut index = |v: Option<VertexId>| {
            let next = nodes.len();
            *nodes
                .entry(v.expect("an open cut has both end Vertices"))
                .or_insert(next)
        };
        let arcs = open
            .iter()
            .map(|l| (index(l.start_vertex(world)), index(l.end_vertex(world))))
            .collect();
        Self { nodes, arcs }
    }
}

/// A simple path of oriented cut indices across one boundary of a region.
/// Established by [`find_chord`] on an initial segment of the open cuts.
struct RegionChord {
    region: usize,
    boundary: usize,
    path: Vec<(usize, bool)>,
}

/// A chord of one region along the open cuts, on any boundary Loop. Its
/// first Lane lies inside the whole region or on its boundary within tolerance.
/// Testing one Loop alone cannot classify a periodic band.
///
/// # Errors
/// [`BlendError::NotManifold`] if a planned boundary cannot be classified.
///
/// # Cost
/// O(K log K) to index K cuts. For each rim mark its Vertices, then
/// [`pm_numerics::first_chord`] on the cut graph. O(K) auxiliary space.
/// Classify each possible start at most once per region.
fn find_chord(
    world: &World,
    surface: &Surface,
    facing: Facing,
    regions: &[Vec<LoopSpec>],
    open: &[LaneSpec],
) -> Result<Option<RegionChord>, BlendError> {
    if open.is_empty() {
        return Ok(None);
    }
    let CutGraph { nodes, arcs } = CutGraph::new(world, open);
    for (region, loops) in regions.iter().enumerate() {
        let face = PlannedFace::new(world, surface, facing, loops);
        let mut places = vec![None; open.len()];
        for (boundary, rim) in loops.iter().enumerate() {
            let mut marked = vec![false; nodes.len()];
            for lane in &rim.lanes {
                if let Some(&v) = lane.start_vertex(world).and_then(|v| nodes.get(&v)) {
                    marked[v] = true;
                }
            }
            let path = pm_numerics::first_chord(&arcs, &marked, |k| -> Result<_, BlendError> {
                let place = match places[k] {
                    Some(place) => place,
                    None => {
                        let cut = &open[k];
                        let e = world.edge(cut.edge);
                        let probe = cut.pcurve.eval((e.t0() + e.t1()) / 2.0);
                        let place = face
                            .try_classify(probe)
                            .ok_or_else(|| BlendError::NotManifold(vec![surface.eval(probe.x, probe.y)]))?;
                        places[k] = Some(place);
                        place
                    }
                };
                Ok(place != Containment::Outside)
            })?;
            if let Some(path) = path {
                return Ok(Some(RegionChord { region, boundary, path }));
            }
        }
    }
    Ok(None)
}

/// The lanes of a loop or a path with their curves in the parameter plane moved by whole periods so that they form a
/// chain, starting at `anchor` (up to whole periods) or where the first lane starts, and running along every pole
/// with the face facing `facing` on its side ([`GeometricAlgorithmsSurface::align_loop`]).
pub(super) fn align(
    surface: &Surface,
    lanes: &[LaneSpec],
    world: &World,
    anchor: Option<Vec2>,
    facing: Facing,
) -> Vec<LaneSpec> {
    let pieces: Vec<pm_geometric_algorithms::LoopPiece> = lanes
        .iter()
        .map(|l| {
            let e = world.edge(l.edge);
            pm_geometric_algorithms::LoopPiece {
                pcurve: l.pcurve.clone(),
                t0: e.t0(),
                t1: e.t1(),
                reversed: l.direction == Direction::Against,
            }
        })
        .collect();
    let first = &pieces[0];
    let anchor = anchor.unwrap_or_else(|| first.pcurve.eval(if first.reversed { first.t1 } else { first.t0 }));
    let tol = largest_tolerance(lanes.iter().map(|l| world.edge(l.edge).largest_vertex_tolerance()));
    surface
        .align_loop(&pieces, Some(anchor), facing == Facing::Outward, tol)
        .into_iter()
        .zip(lanes)
        .map(|(pcurve, l)| LaneSpec { pcurve, ..l.clone() })
        .collect()
}

/// C6 attaches regions along the rim. At each occupied place there must be one Lane in each direction across
/// the Edge and its counterparts. Each region contributes all of its Lanes together. A free rim excludes its region.
/// Count fixed and still possible Lanes separately. A fixed Lane requires its last possible partner, excludes
/// competitors in its direction and propagates these constraints to all other places on the same regions.
///
/// # Preconditions
/// The Edges at a place run in the same direction. Only a free rim can refer to an Edge already removed.
/// `consumed` means every Face of the Body is lost.
///
/// # Errors
/// Returns [`BlendError::NotManifold`] at an unmatched or ambiguous place. A pre-existing sheet rim may keep
/// its single Lane where no region joins it.
///
/// # Cost
/// O(L log L + B log L) for L region Lanes of bounded incidence and B retained Body Lanes, O(L) space.
/// Each Lane schedules its place at most once after the initial pass.
#[allow(
    clippy::too_many_arguments,
    reason = "the retained Body and the correspondence of sheet Edges"
)]
fn choose(
    world: &World,
    body: BodyId,
    regions: &[Region],
    lost: &BTreeSet<FaceId>,
    consumed: bool,
    excluded: &BTreeSet<FaceId>,
    rim: &BTreeMap<EdgeId, Direction>,
    key: impl Fn(EdgeId) -> EdgeId,
) -> Result<Vec<bool>, BlendError> {
    let mut state = vec![None; regions.len()];
    let mut lanes = Vec::new();
    for (i, region) in regions.iter().enumerate() {
        if excluded.contains(&region.face) {
            state[i] = Some(false);
            continue;
        }
        for lane in world.face(region.face).lanes() {
            lanes.push((key(lane.edge().id()), i, lane.direction()));
        }
    }

    // One contiguous list per place. The Body remains fixed during attachment.
    let retained = |edge: EdgeId| {
        let mut count = [0; 2];
        // At an exposed Edge the outside of the sheet occupies the opposite direction. The same
        // incidence equation then requires exactly one real Lane in the direction of the rim.
        if let Some(direction) = rim.get(&edge) {
            count[direction.ordered(1, 0).0] = 1;
        }
        for lane in world.edge(edge).lanes() {
            if lane.face().body().id() == body && !lost.contains(&lane.face().id()) {
                count[lane.direction().ordered(0, 1).0] += 1;
            }
        }
        count
    };
    lanes.sort_unstable_by_key(|l| l.0);
    let mut places = BTreeMap::new();
    let mut pending = Vec::with_capacity(lanes.len());
    for group in lanes.chunk_by(|a, b| a.0 == b.0) {
        let edge = group[0].0;
        places.insert(edge, (retained(edge), group));
        pending.push(edge);
    }
    while let Some(edge) = pending.pop() {
        let (mut fixed, group) = places[&edge];
        let mut possible = fixed;
        for &(_, i, direction) in group {
            let d = direction.ordered(0, 1).0;
            fixed[d] += usize::from(state[i] == Some(true));
            possible[d] += usize::from(state[i] != Some(false));
        }
        for &(_, i, direction) in group {
            if state[i].is_some() {
                continue;
            }
            let (same, opposite) = direction.ordered(0, 1);
            let excluded = fixed[same] != 0 || possible[opposite] == 0;
            let required = fixed[opposite] != 0 && possible[same] == 1;
            if excluded || required {
                state[i] = Some(required);
                pending.extend(world.face(regions[i].face).lanes().map(|l| key(l.edge().id())));
            }
        }
    }

    // With no retained Face to anchor the sheet, the remaining regions must close as a whole.
    let mut wrong = Vec::new();
    for (&edge, &(mut count, group)) in &places {
        let mut used = false;
        let mut unresolved = false;
        for &(_, i, direction) in group {
            unresolved |= state[i].is_none() && !consumed;
            if state[i].unwrap_or(consumed) {
                used = true;
                count[direction.ordered(0, 1).0] += 1;
            }
        }
        if unresolved || (used && count != [1, 1]) || (!used && count[0] != count[1]) {
            wrong.push(world.edge(edge).middle());
        }
    }
    for &edge in rim.keys() {
        if !places.contains_key(&edge) && retained(edge) != [1, 1] {
            wrong.push(world.edge(edge).middle());
        }
    }
    for f in world.body(body).faces().filter(|f| !lost.contains(&f.id())) {
        for l in f.lanes() {
            let e = l.edge().id();
            if !places.contains_key(&e) && !rim.contains_key(&e) && retained(e) != [1, 1] {
                wrong.push(l.edge().middle());
            }
        }
    }
    if !wrong.is_empty() {
        return Err(BlendError::NotManifold(wrong));
    }
    Ok(state.into_iter().map(|s| s.unwrap_or(consumed)).collect())
}

/// Whether a point on one blend lies between the ball and the supports of another within its contact range.
///
///
/// # Cost
/// Per other piece the cross section through the point and its centre and contact points.
fn in_wedge_of_another(traced: &Traced, piece: usize, x: Vec3, edge_ranges: &[(f64, f64)]) -> bool {
    let me = &traced.pieces[piece];
    traced.pieces.iter().enumerate().any(|(j, other)| {
        j != piece
            && other.edge != me.edge
            && beside_ball(other, x).is_some_and(|sector| {
                // A contact can end inside the extension of a blend. Check its limit in
                // the same section that establishes the material side.
                let inside = match classify(sector.beyond, LINEAR_RESOLUTION) {
                    Comparison::Within => false,
                    Comparison::Greater => other.convex,
                    Comparison::Less => !other.convex,
                };
                inside && !beyond_contacts_at(traced, j, sector.u, edge_ranges[j])
            })
            && behind_caps(other, x)
    })
}

/// Whether the point `x` in the cross section of `piece` lies behind the caps of the piece: the wedge of a capped piece
/// ends at its caps, not at the farthest place of a cap along the edge, where its range ends. The point of the blend
/// nearest to x, the foot of x on the band, lies inside the piece or on its rim. Every point lies behind the caps of a
/// piece without caps.
///
/// # Cost
/// None without caps; one projection onto the blend and the place of the foot in the piece otherwise.
fn behind_caps(piece: &super::trace::TracedPiece, x: Vec3) -> bool {
    if piece.caps.iter().all(Option::is_none) {
        return true;
    }
    let surface = &piece.blended.surface;
    let (uv, _) = surface.project(x, piece.band());
    piece.locate(uv, surface.eval(uv.x, uv.y), LINEAR_RESOLUTION) != PiecePlace::Outside
}

/// Where `x` lies against the ball of `piece` inside the sector of its cross section through `x`, the part of its plane
/// between the centre and both contact points as seen from the centre, without an end outwards: the cross section, if
/// it lies in the closed range of the piece and holds `x` in that sector. A section at a joint belongs
/// to the swept volume of both adjacent pieces. On a fitted curvature
/// strip the sector consists of rays from the centre through the
/// actual parameter line between the springs. A chamfer measured from its edge has no centre behind its chord; its
/// sector lies between the normals of its supports ([`BallSector::between_normals`]).
///
/// # Cost
/// The cross section through the point and its centre and contact points.
fn ball_sector(piece: &super::trace::TracedPiece, x: Vec3) -> Option<BallSector> {
    let (a, b) = piece.range;
    let range = Range::new(a, b);
    if let Some((_, strip)) = piece.blended.fitted() {
        let region = piece
            .blended
            .surface_region(piece.range, piece.blended.contact_places());
        let seed = piece.blended.surface.project(x, region).0;
        let (uv, beyond) = strip.radial_place(x, seed, region).ok()?;
        let (centre, contacts) = piece.blended.ball_and_contacts(uv.x).ok()?;
        return Some(BallSector {
            u: uv.x,
            centre,
            contacts,
            normals: None,
            beyond,
        });
    }
    let u = match piece.blended.procedural() {
        Some(surface) => surface.section_through_in(x, range),
        None => piece.blended.section_through(x, range.middle()),
    }
    .ok()?;
    if range.holds(u) != Placement::Within {
        return None;
    }
    let (centre, [left, right]) = piece.blended.ball_and_contacts(u).ok()?;
    let d = x - centre;
    // Between both contact directions: d = α·(left − centre) + β·(right − centre) with α, β ≥ 0, in their plane.
    let (l, r) = (left - centre, right - centre);
    // Contact directions without an angle between them span no wedge.
    let n = l.cross(r).normalized()?;
    let beyond = piece.blended.beyond_section(x, u, centre, left);
    if piece.blended.edge_chord().is_some() {
        let [Some(a), Some(b)] = piece
            .blended
            .contact_normals(u)?
            .map(|normal| normal.perpendicular_to(n).normalized())
        else {
            return None;
        };
        let sector = BallSector {
            u,
            centre,
            contacts: [left, right],
            normals: Some([a, b]),
            beyond,
        };
        return sector.between_normals(n, x).then_some(sector);
    }
    // (d × r) · n is the offset of x from the line of the contact direction r in their plane times |r|, and alike
    // (l × d) · n for l: within the linear resolution of either line, x lies on the rim of the wedge, which belongs to
    // it.
    let between = |a: Vec3, b: Vec3, lever: f64| match classify(a.cross(b).dot(n), LINEAR_RESOLUTION * lever) {
        Comparison::Within | Comparison::Greater => true,
        Comparison::Less => false,
    };
    (between(d, r, r.length()) && between(l, d, l.length())).then_some(BallSector {
        u,
        centre,
        contacts: [left, right],
        normals: None,
        beyond,
    })
}

/// The place of a point in the cross section of a blend ([`ball_sector`]). The contacts lie at the distances of the
/// section from the centre: the radius, or the offset of their side.
struct BallSector {
    /// Station of the section through the query point, in the coordinates of the piece.
    u: f64,
    /// The centre of the ball; of a chamfer measured from its edge the point of the edge.
    centre: Vec3,
    /// The contact points on both supports.
    contacts: [Vec3; 2],
    /// The unit normals of both supports at the contact points in the plane of the section, each on the side of the
    /// section, where the centre does not lie on them: of a chamfer measured from its edge.
    normals: Option<[Vec3; 2]>,
    /// How far the point lies beyond the sheet in the cross section ([`pm_geometry::Blended::beyond_section`]).
    beyond: f64,
}

impl BallSector {
    /// From the contact point on the support `side` along its normal to the side of the section, of any length: to the
    /// centre of a ball or of two offsets.
    fn inward(&self, side: usize) -> Vec3 {
        self.normals
            .map_or_else(|| self.centre - self.contacts[side], |normals| normals[side])
    }

    /// Whether `x` lies on the side of the support `side` on which the section lies, within the linear resolution: of
    /// its tangent plane at the contact point, or of the plane through the contact point and the edge. A curved support
    /// runs from the contact point to the edge on one side of one of the two.
    ///
    /// # Preconditions
    /// The section is measured from its edge.
    fn inside_support(&self, side: usize, x: Vec3) -> bool {
        let (contact, tangent) = (self.contacts[side], self.inward(side));
        let along = (self.centre - contact).normalized();
        let chord = along.and_then(|along| tangent.perpendicular_to(along).normalized());
        [Some(tangent), chord].into_iter().flatten().any(|normal| {
            match classify((x - contact).dot(normal), LINEAR_RESOLUTION) {
                Comparison::Within | Comparison::Greater => true,
                Comparison::Less => false,
            }
        })
    }

    /// Whether the sector of a chamfer measured from its edge, in the plane with the unit normal `plane`, holds `x`:
    /// at each contact point `x` lies on the side of the edge of the normal of the support there, or between the chord
    /// and that support. The sector of a ball lies between the same two normals, which meet in its centre; where they
    /// do not meet behind the chord, as beside one long and one short length at an edge that opens wide, the part
    /// between the chord and the edge still belongs to the section.
    ///
    /// # Preconditions
    /// The section is measured from its edge.
    ///
    /// # Cost
    /// O(1).
    fn between_normals(&self, plane: Vec3, x: Vec3) -> bool {
        let past_the_chord = classify(self.beyond, LINEAR_RESOLUTION) != Comparison::Less;
        (0..2).all(|side| {
            let contact = self.contacts[side];
            let along = plane.cross(self.inward(side));
            let to_edge = match classify((self.centre - contact).dot(along), LINEAR_RESOLUTION) {
                Comparison::Greater | Comparison::Within => along,
                Comparison::Less => -along,
            };
            classify((x - contact).dot(to_edge), LINEAR_RESOLUTION) != Comparison::Less
                || (past_the_chord && self.inside_support(side, x))
        })
    }

    /// Whether the fill of a concave blend holds `x`, which lies beyond its sheet in its sector: a round fills the
    /// corner up to where its centre reaches ([`BallSector::fill_reach`]), a chamfer measured from its edge the part
    /// between its chord and both supports.
    ///
    /// # Cost
    /// A projection onto the Edge for a round, O(1) for a chamfer measured from its edge.
    fn fills(&self, edge: Option<EdgeRef<'_>>, x: Vec3) -> bool {
        if self.normals.is_some() {
            return (0..2).all(|side| self.inside_support(side, x));
        }
        self.fill_reach(edge).is_none_or(|reach| {
            match compare_with_tolerance(self.centre.dist(x), reach, LINEAR_RESOLUTION) {
                Comparison::Less | Comparison::Within => true,
                Comparison::Greater => false,
            }
        })
    }

    /// How far the fill of a concave round reaches from the centre in this section: up to where the tangents of the
    /// section at both contacts meet, or up to the sharp Edge where the supports curve and it lies farther. Empty where
    /// the tangents are parallel and nothing bounds the fill, at a full round.
    ///
    /// # Cost
    /// A projection onto the Edge.
    fn fill_reach(&self, edge: Option<EdgeRef<'_>>) -> Option<f64> {
        let [l, r] = self.contacts.map(|c| c - self.centre);
        // The corner α·l + β·r lies on both tangents: its product with l is |l|², with r is |r|².
        let (ll, rr, lr) = (l.dot(l), r.dot(r), l.dot(r));
        let area = l.cross(r).length();
        match classify(
            area,
            LINEAR_RESOLUTION * larger_exact(l.length(), r.length(), "two radii, for a scale"),
        ) {
            Comparison::Greater => {}
            Comparison::Within | Comparison::Less => return None,
        }
        let determinant = area * area;
        let corner = l * (rr * (ll - lr) / determinant) + r * (ll * (rr - lr) / determinant);
        let sharp = edge.map(|e| e.project(self.centre).1);
        Some(sharp.map_or(corner.length(), |d| {
            larger_exact(corner.length(), d, "the farther of two bounds of one region")
        }))
    }
}

/// The section of `piece` through `x` where `x` lies inside its sector and on the centre side of both
/// support tangent planes. Positive excess over the ball is in the spandrel between strip and sheet.
/// Negative excess is in the region the ball sweeps.
///
/// # Cost
/// The cross section through the point and its centre and contact points.
fn beside_ball(piece: &super::trace::TracedPiece, x: Vec3) -> Option<BallSector> {
    let sector = ball_sector(piece, x)?;
    // (x − c) · (centre − c) is the distance of x from the tangent plane of the support at c, towards the centre, times
    // the distance of c from the centre. On that plane within the resolution, x lies on the support, not between it and
    // the sheet. Also of a chamfer: the planes are those of the supports, not of the sheet.
    (0..2)
        .all(|side| {
            let (contact, inward) = (sector.contacts[side], sector.inward(side));
            match classify((x - contact).dot(inward), LINEAR_RESOLUTION * inward.length()) {
                Comparison::Greater => true,
                Comparison::Within | Comparison::Less => false,
            }
        })
        .then_some(sector)
}

impl Traced {
    /// A witness against removing a whole Face. Test one interior point against the
    /// sectors removed or filled by the band. A convex round removes all that lies beyond its sheet in the sector, also
    /// a boss that rises past the Edge; a concave one fills the corner up to the Edge and no farther
    /// ([`BallSector::fills`]), so that a Face behind the supports stays. An empty result only establishes
    /// agreement at this point. A Face narrower than the minimum size has no point in its interior and is no witness.
    /// The divisions at the contact and wall intervals are required.
    ///
    /// # Cost
    /// One interior point and at most one section through it per piece, for a concave piece with a projection onto its
    /// Edge.
    fn outside_removal(&self, world: &World, face: FaceRef<'_>) -> Option<Vec3> {
        let x = face.point(face.inner_points().next()?);
        let covered = self.pieces.iter().any(|piece| {
            ball_sector(piece, x).is_some_and(|sector| {
                // Within the resolution of the sphere of the ball, the point lies on the rim of the spandrel.
                let past_the_sheet = match classify(sector.beyond, LINEAR_RESOLUTION) {
                    Comparison::Within | Comparison::Greater => true,
                    Comparison::Less => false,
                };
                let filled = || {
                    let edge = world.edges().try_get(piece.edge).map(|_| world.edge(piece.edge));
                    sector.fills(edge, x)
                };
                past_the_sheet && (piece.convex || filled())
            })
        });
        (!covered).then_some(x)
    }
}

/// Part of phase D, here because C7 removes the lost faces: every lost face that is no strip (consumed in C5 or lost
/// with them) lies beyond the sheet of a piece of the round, which the round removes (convex) or fills (concave).
/// Tested at one point inside each such face ([`FaceAlgorithmsFaceRef::inner_points`]): beyond the ball of some piece,
/// in the sector of its cross section ([`ball_sector`]), for a concave one also within the reach of its fill. The loss
/// spreads from face to face over the edges no cut separates ([`spread_lost`]), so it also reaches a face the round
/// leaves alone where a cut between them is missing.
///
/// The limit: one point per face, so that a face only partly outside the spandrels is found only where its point lies
/// there.
///
/// # Errors
/// [`BlendError::Unclosed`] with the first lost face that lies beyond no sheet: its boundary has no continuation where
/// the round separates it from what it takes.
///
/// # Cost
/// Per lost face that is no strip an inner point and a cross section per piece.
fn check_lost(world: &World, traced: &Traced, lost: &BTreeSet<FaceId>, strips: &[FaceId]) -> Result<(), BlendError> {
    lost.iter()
        .filter(|f| strips.binary_search(f).is_err())
        .filter_map(|&f| world.faces().try_get(f).map(|_| world.face(f)))
        .find(|&face| traced.outside_removal(world, face).is_some())
        .map_or(Ok(()), |face| Err(BlendError::Unclosed(face.id(), None)))
}

/// The normal of the face a piece becomes at the point p of its surface: the normal of the surface, against it for
/// a face that faces inward.
fn face_normal(traced: &Traced, piece: usize, p: Vec3) -> Vec3 {
    let t = &traced.pieces[piece];
    let s = &traced.sheet.pieces[piece];
    let uv = t.blended.surface.uv_of(p, Vec2::ZERO).unwrap_or_else(|| {
        let region = piece_region(t);
        t.blended.surface.project(p, region).0
    });
    let n = t.blended.surface.normal(uv.x, uv.y);
    n * s.facing.normal_sign()
}

/// The side of the edge of a piece at p: the direction in which its wedge lies, the normal of its face for a convex
/// blend, against it for a concave one.
fn side_of_edge(traced: &Traced, piece: usize, p: Vec3) -> Vec3 {
    let n = face_normal(traced, piece, p);
    let convex = traced.pieces[piece].convex;

    if convex { n } else { -n }
}

/// The side of the direction `direction` against the side `side` of the edge of `piece` ([`side_of_edge`]): `Greater`
/// where it points into the wedge of the piece, `Less` out of it, `Within` where it runs along the rim of the wedge
/// within the linear resolution over the radius of the piece ([`Vec3::side_within`]), the extent over which the wedge
/// reaches from the edge; also for a direction of length zero, which points nowhere.
fn toward_wedge(piece: &TracedPiece, direction: Vec3, side: Vec3) -> Comparison {
    match direction.normalized() {
        Some(d) => d.side_within(side, piece.radius, LINEAR_RESOLUTION),
        None => Comparison::Within,
    }
}

/// True if the edge `e` lies along the whole of an edge of a lane of `face` that it shares one end with: the rest of
/// `e` goes on past the other end of that edge, and what lies between them has no width.
///
/// # Cost
/// Per lane sharing an end a comparison of boxes, and up to three projections where they meet.
fn beside_a_lane(world: &World, face: FaceId, e: EdgeId) -> bool {
    let edge = world.edge(e);
    let ends = |x: EdgeRef<'_>| [x.start().map(|v| v.id()), x.end().map(|v| v.id())];
    let own = ends(edge);
    let reach = edge.space_box().expanded(edge.tolerance());
    world.face(face).lanes().any(|lane| {
        let other = lane.edge();
        let theirs = ends(other);
        let lies_on =
            |p: Vec3| classify(edge.project(p).1, edge.tolerance() + other.tolerance()) != Comparison::Greater;
        own.iter().filter(|v| v.is_some() && theirs.contains(v)).count() == 1
            && other.space_box().intersects(&reach)
            && lies_on(other.middle())
            && other.vertices().all(|v| lies_on(v.point()))
    })
}

#[cfg(test)]
mod tests {
    use crate::SectionCourses;
    use std::f64::consts::{PI, TAU};
    use std::sync::Arc;

    use pm_face_algorithms::Containment;
    use pm_face_algorithms::prelude::*;
    use pm_geometric_algorithms::prelude::*;
    use pm_geometric_algorithms::{Contact, CurveSurfacePoint};
    use pm_geometry::{
        BlendSection, Circle, Circle2, Curve, CurveEval, Cylinder, EdgeChord, Frame, Frame2, Law, Line, Line2,
        NurbsCurve, PCurve, PCurveEval, Plane, SupportSide, Surface, SurfaceCurve, SurfaceEval,
    };
    use pm_naming::Token;
    use pm_numerics::{Box2, LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, Vec2, Vec3};
    use pm_oriented_geometry::prelude::*;
    use pm_topology::{BodyId, Direction, FaceId, LaneId, LaneSpec, LoopSpec, World};

    use super::super::sheet::{SheetCurve, SheetCurveKind};
    use super::{
        BranchEnds, CutPlace, IntersectionBranch, SewCut, SewOther, bounds_wall_section, is_its_cap_edges,
        rim_against_ring, rim_against_ring_around, split_cuts,
    };
    use crate::imprint::{GroupMember, ImprintEdge, PointGroups};
    use crate::prelude::*;

    /// The sheet of the rounds of radius `radius` along `edges` of `body`, traced, with the points the table of the
    /// sewing starts with, its corners; `later` are the edges a later round blends.
    fn traced_with_its_corners(
        world: &World,
        body: BodyId,
        edges: (Vec<pm_topology::EdgeId>, &[pm_topology::EdgeId]),
        radius: f64,
    ) -> (super::Traced, Vec<super::SewPoint>) {
        traced_with_section(world, body, edges, BlendSection::circular(Law::Constant(radius)))
    }

    /// [`traced_with_its_corners`] for blends of the cross section `section`.
    fn traced_with_section(
        world: &World,
        body: BodyId,
        (edges, later): (Vec<pm_topology::EdgeId>, &[pm_topology::EdgeId]),
        section: BlendSection,
    ) -> (super::Traced, Vec<super::SewPoint>) {
        use crate::blend::BlendOptions;
        use crate::blend::definition::chains_of_whole_edges as chains;
        use crate::blend::trace::{Continuations, Tracing, trace};
        let spec = crate::BlendChainSpec {
            edges,
            section: Arc::new(section),
            skip_unblendable: false,
            courses: SectionCourses::default(),
        };
        let options = BlendOptions::default();
        let found = chains(
            world,
            body,
            &[spec],
            (|_| options.propagation.follows_tangents(), options.propagation.kink()),
        )
        .expect("the edges can be blended");
        let traced = match trace(world, &found, later, &options, &Continuations::new()).expect("phase B succeeds") {
            Tracing::Traced(traced) => *traced,
            Tracing::Overlap(..) => panic!("rounds of one convexity overlap nothing"),
        };
        let points = traced
            .sheet
            .corners
            .iter()
            .map(|c| super::SewPoint {
                position: c.position,
                tol: c.tol,
                vertex: None,
                on_edge: None,
                hint: false,
            })
            .collect();
        (traced, points)
    }

    /// The edge of `body` between the points `a` and `b`.
    fn edge_from(world: &World, body: BodyId, a: Vec3, b: Vec3) -> pm_topology::EdgeId {
        let at = |v: Option<pm_topology::VertexRef<'_>>, p: Vec3| v.is_some_and(|v| v.point().dist(p) < 1e-9);
        world
            .body(body)
            .edges()
            .find(|e| (at(e.start(), a) && at(e.end(), b)) || (at(e.start(), b) && at(e.end(), a)))
            .map(|e| e.id())
            .expect("an edge between the two points")
    }

    /// Where a point lies against the section of the one piece of `traced` through it: how far beyond the sheet, for
    /// each of the questions of the sewing that hold it, in the sector of the section and beside the ball.
    fn against_the_section(traced: &super::Traced, x: Vec3) -> [Option<f64>; 2] {
        let [piece] = &traced.pieces[..] else {
            panic!("one piece")
        };
        [super::ball_sector(piece, x), super::beside_ball(piece, x)].map(|sector| sector.map(|s| s.beyond))
    }

    #[test]
    fn the_section_of_lengths_and_that_of_offsets_with_the_same_chord_hold_the_same_points_past_the_chord() {
        // The top edge of a cube along x at y = 0, z = 10. At a right angle the offsets 1 and 2 have their contact
        // points at the lengths 1 on the top and 2 on the front, the chord from (0, 8) to (1, 10) in the plane across
        // the edge. Every point of a grid past that chord lies in both sectors or in none: in the triangle, in the
        // corner outside the cube past both faces, before the front and above the top beside it.
        let mut world = World::new();
        let body = crate::boolean_tests::cube(&mut world);
        let edge = edge_from(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
        let lane_on_top = world
            .edge(edge)
            .lanes()
            .find(|l| l.face().normal(l.face().uv_box().center()).z > 0.9)
            .expect("the top at its edge");
        // Along the edge the left support lies to the left of it, seen from outside: the top where its lane runs along.
        let top_left = lane_on_top.direction() == Direction::Along;
        let pair = |top: f64, front: f64| if top_left { [top, front] } else { [front, top] };
        let of = |section| traced_with_section(&world, body, (vec![edge], &[]), section).0;
        let lengths = of(BlendSection::EdgeChord(EdgeChord::Lengths(pair(1.0, 2.0))));
        let [left, right] = pair(2.0, 1.0).map(Law::Constant);
        let offsets = of(BlendSection::Chamfer(left, right));
        let past = |[sector, beside]: [Option<f64>; 2]| {
            let past = |beyond: Option<f64>| beyond.filter(|&b| b > 0.0);
            [past(sector), past(beside)]
        };
        let mut held = [0, 0];
        for i in 0..20 {
            for j in 0..20 {
                let x = Vec3::new(5.0, -3.05 + 0.31 * f64::from(i), 6.03 + 0.31 * f64::from(j));
                let (mine, theirs) = (
                    past(against_the_section(&lengths, x)),
                    past(against_the_section(&offsets, x)),
                );
                for (k, (a, b)) in mine.into_iter().zip(theirs).enumerate() {
                    assert_eq!(a.is_some(), b.is_some(), "question {k} at {x:?}: {a:?} {b:?}");
                    if let (Some(a), Some(b)) = (a, b) {
                        assert!((a - b).abs() < 1e-9, "question {k} at {x:?}: {a} {b}");
                        held[k] += 1;
                    }
                }
            }
        }
        assert!(
            held[0] > held[1] && held[1] > 0,
            "points in the triangle and beyond it: {held:?}"
        );
    }

    #[test]
    fn a_chord_with_a_long_and_a_short_length_at_a_sharp_edge_holds_its_whole_triangle() {
        // A prism over a triangle with the angle of 30° at the edge, the lengths 1 and 9 on its sides: the chord meets
        // the short side at an obtuse angle, so that most of the triangle lies on the far side of the normal of that
        // side at its contact point.
        let mut world = World::new();
        let (s, c) = pm_numerics::sin_cos(30f64.to_radians());
        let corners = [(0.0, 0.0), (20.0, 0.0), (20.0 * c, 20.0 * s)];
        let body = crate::boolean_tests::prism_at(&mut world, 1, &corners, 0.0, 10.0);
        crate::boolean_tests::name_all(&mut world);
        let edge = edge_from(&world, body, Vec3::ZERO, Vec3::new(0.0, 0.0, 10.0));
        let at = |along_x: f64, along_slope: f64| Vec3::new(along_x + along_slope * c, along_slope * s, 5.0);
        for lengths in [[1.0, 9.0], [9.0, 1.0]] {
            let section = BlendSection::EdgeChord(EdgeChord::Lengths(lengths));
            let (traced, _) = traced_with_section(&world, body, (vec![edge], &[]), section);
            // The supports of the edge take the lengths in the order of the chain, which its direction decides.
            let contacts = [SupportSide::Left, SupportSide::Right]
                .map(|side| traced.pieces[0].blended.contact_at(side, 5.0).expect("a section"));
            let on_x = contacts
                .iter()
                .position(|c| c.y.abs() < 1e-9)
                .expect("a contact point on y = 0");
            let [x, slope] = [on_x, 1 - on_x].map(|k| contacts[k].dist(Vec3::new(0.0, 0.0, 5.0)));
            assert!(
                (x - 1.0).abs() < 1e-9 && (slope - 9.0).abs() < 1e-9
                    || (x - 9.0).abs() < 1e-9 && (slope - 1.0).abs() < 1e-9
            );
            // The triangle has the corners 0, x on the first side and `slope` on the second: points of it by their
            // shares of both, which add up to less than 1.
            for i in 1..10 {
                for j in 1..10 - i {
                    let p = at(x * f64::from(i) / 10.0, slope * f64::from(j) / 10.0);
                    let [sector, beside] = against_the_section(&traced, p);
                    assert!(sector.is_some_and(|b| b > 0.0), "{lengths:?} at {p:?}");
                    assert!(beside.is_some_and(|b| b > 0.0), "{lengths:?} at {p:?}");
                }
            }
            // On a side beyond the chord, off the body beside it, and in the body behind the chord.
            assert_eq!(against_the_section(&traced, at(x + 0.5, 0.0))[1], None, "on the side");
            assert_eq!(
                against_the_section(&traced, at(x / 2.0, 0.0) - Vec3::Y * 0.1)[1],
                None,
                "before the side"
            );
            let behind = against_the_section(&traced, at(x * 0.6, slope * 0.6));
            assert!(behind[0].is_none_or(|b| b < 0.0), "behind the chord: {behind:?}");
        }
    }

    #[test]
    fn the_fill_of_a_chord_measured_from_a_concave_edge_ends_at_its_supports() {
        // An L with the concave edge at (4, 4): the chord of the lengths 1 and 2 fills the triangle between it and the
        // two faces, and nothing of the solid behind them, though it lies in the sector past the chord.
        let mut world = World::new();
        let corners = [
            (0.0, 0.0),
            (10.0, 0.0),
            (10.0, 4.0),
            (4.0, 4.0),
            (4.0, 10.0),
            (0.0, 10.0),
        ];
        let body = crate::boolean_tests::prism_at(&mut world, 1, &corners, 0.0, 10.0);
        crate::boolean_tests::name_all(&mut world);
        let edge = edge_from(&world, body, Vec3::new(4.0, 4.0, 0.0), Vec3::new(4.0, 4.0, 10.0));
        let section = BlendSection::EdgeChord(EdgeChord::Lengths([1.0, 2.0]));
        let (traced, _) = traced_with_section(&world, body, (vec![edge], &[]), section);
        let [piece] = &traced.pieces[..] else {
            panic!("one piece")
        };
        assert!(!piece.convex);
        let filled = |x: f64, y: f64| {
            let p = Vec3::new(x, y, 5.0);
            super::ball_sector(piece, p).map(|sector| (sector.beyond > 0.0, sector.fills(Some(world.edge(edge)), p)))
        };
        assert_eq!(filled(4.2, 4.2), Some((true, true)), "in the triangle");
        assert_eq!(filled(3.8, 3.8), Some((true, false)), "in the solid at the edge");
        assert_eq!(filled(4.2, 3.5), Some((true, false)), "in the solid behind one face");
        assert_eq!(filled(6.5, 4.2), None, "beside the triangle");
    }

    #[test]
    fn a_cut_tells_its_side_at_a_touch_by_its_direction_in_the_tangent_plane() {
        // The round along the top edge of the cube at y = 0 touches the top along y = 2, a post along y under the top
        // touches it along x = 5: both touch in (5, 2, 10). Beside it the round falls off by (2 − y)² / 4 and the post
        // by (x − 5)² / 6, so they cut along x − 5 = ± √(3/2) · (2 − y).
        const ROUND: f64 = 2.0;
        const POST: f64 = 3.0;
        const LONG: f64 = 0.2;
        let mut world = World::new();
        let body = crate::boolean_tests::cube(&mut world);
        let axis = Frame::new(Vec3::new(5.0, -2.0, 10.0 - POST), Vec3::Y, Vec3::Z).expect("not parallel");
        let post = crate::boolean_tests::column_on(&mut world, 2, axis, POST, 14.0);
        let edge = edge_from(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
        let (traced, _) = traced_with_its_corners(&world, body, (vec![edge], &[]), ROUND);
        let face = face_on(&world, post, |s| matches!(s, Surface::Cylinder(_)));
        let surfaces = [
            traced.pieces[0].blended.surface.clone(),
            world.face(face).surface().clone(),
        ];
        let touch = Vec3::new(5.0, ROUND, 10.0);
        // The cut from the touch on in the direction (`across`, −1) of the plane, and whether it tells its side at the
        // touch if its tangent there leaves the plane by `off`; run away from the touch or into it.
        let tells = |across: f64, off: f64, into: bool| {
            let along = Vec3::new(across, -1.0, 0.0).normalized().expect("a direction");
            let (from, way) = if into {
                (touch + along * LONG, -along)
            } else {
                (touch, along)
            };
            let [on_piece, on_other] = surfaces.each_ref().map(|s| {
                let uv = s.uv_of(touch, Vec2::ZERO).expect("a closed form");
                let rate = s.derivatives(uv.x, uv.y, 1).parameters_of(way).expect("regular");
                PCurve::Line2(Line2::new(if into { uv - rate * LONG } else { uv }, rate))
            });
            let tangent = (way + Vec3::Z * off).normalized().expect("a direction");
            let cut = SewCut {
                other: SewOther::Face(face),
                on_piece,
                on_other,
                surfaces: surfaces.clone(),
                ..cut(Curve::Line(Line::new(from, tangent)), 0.0, LONG, None)
            };
            cut.resolves_touch(&world, &traced, face, usize::from(into))
        };
        let across = pm_numerics::sqrt(POST / ROUND);
        for (across, into) in [(across, false), (across, true), (-across, false), (-across, true)] {
            assert!(tells(across, 0.0, into), "in the plane: {across}, {into}");
            // The direction of a cut between two points of its data: far more than a rounding out of the plane, but the
            // cut stays within its tolerance of it.
            for off in [1e-7, -1e-5] {
                assert!(tells(across, off, into), "{off} out of the plane: {across}, {into}");
            }
            // A direction that leads the cut out of the plane by more than its tolerance is that of no cut of the two.
            assert!(!tells(across, 1e-2, into), "{across}, {into}");
        }
        // Along the top line of the post the surfaces do not part to either side.
        assert!(!tells(0.0, 0.0, false));
    }

    #[test]
    fn rim_uses_keep_the_orientations_of_both_sides_of_each_joint() {
        let mut world = World::new();
        let body = crate::blend_tests::rounded_block(&mut world);
        let rim = edge_from(&world, body, Vec3::new(3.0, 0.0, 10.0), Vec3::new(17.0, 0.0, 10.0));
        let (traced, _) = traced_with_its_corners(&world, body, (vec![rim], &[]), 1.0);
        let uses = &traced.rims;
        let mut joints = 0;
        for (i, curve) in traced.sheet.curves.iter().enumerate() {
            if matches!(curve.kind, SheetCurveKind::Cross) {
                let [Some((a, da)), Some((b, db))] = uses[i].uses else {
                    panic!("both sides of a joint")
                };
                assert_ne!(a, b);
                assert_eq!(da, db.reversed());
                assert!(uses[i].shared());
                joints += 1;
            }
            if matches!(curve.kind, SheetCurveKind::Contact(..)) {
                let boundary = uses[i].boundary(&traced);
                let piece = &traced.sheet.pieces[boundary.owner];
                let lane = piece
                    .loops
                    .iter()
                    .flatten()
                    .find(|u| u.curve == i)
                    .expect("on its band");
                assert_eq!(boundary.replacement, Some(lane.direction));
                assert!(!uses[i].shared());
            }
        }
        assert_eq!(joints, traced.pieces.len(), "a closed chain has one joint per piece");
    }

    #[test]
    fn the_cut_of_two_closely_joined_pieces_holds_nothing_inside_both() {
        // The top of a block with rounded corners, its rim one chain of straight edges and quarter circles: every
        // piece is joined closely to the next, and the cut of each such pair, computed all the same, finds their
        // cross circle and nothing inside both. The check agrees and says nothing.
        let mut world = World::new();
        let body = crate::blend_tests::rounded_block(&mut world);
        let rim = edge_from(&world, body, Vec3::new(3.0, 0.0, 10.0), Vec3::new(17.0, 0.0, 10.0));
        let (traced, points) = traced_with_its_corners(&world, body, (vec![rim], &[]), 1.0);
        let bands = traced.sewing_bands();
        let events = std::collections::BTreeMap::new();
        let mut joined = 0;
        for i in 0..traced.pieces.len() {
            for j in i + 1..traced.pieces.len() {
                if !super::joined_closely(&world, &traced, &bands, i, j) {
                    continue;
                }
                joined += 1;
                let through = super::shared_points(&traced.sheet, &events, &points, (i, j), &bands);
                let cut = super::cut_of_two_pieces(&world, &traced, (i, j), &bands, &through, &points)
                    .expect("the cut of two pieces that continue each other")
                    .expect("their tight bands meet at the joint");
                let (a, b) = (&traced.pieces[i], &traced.pieces[j]);
                assert!(
                    cut.branches.iter().all(|branch| !super::lies_inside_both(branch, a, b)),
                    "pieces {i} and {j}: {:?}",
                    cut.branches
                );
                assert!(!cut.branches.is_empty(), "pieces {i} and {j} share their cross circle");
                super::joined_pieces_share_no_cut(&world, &traced, &events, &points, (i, j), &bands);
            }
        }
        assert!(
            joined >= 8,
            "each of the eight pieces is joined closely to its two neighbours: {joined}"
        );
    }

    #[test]
    fn a_cut_inside_both_pieces_contradicts_that_they_are_not_cut() {
        // Two top edges of a cube that meet at a corner, rounded with r = 2, whose vertical edge a later round blends:
        // they end there without a cap, reach beyond the corner and cut each other in the mitre from the corner to the
        // crossing (2, 2, 10) of their contact curves on the top. They are not joined closely; asked as if they were,
        // the check finds the mitre inside both and raises the contradiction.
        let mut world = World::new();
        let body = crate::boolean_tests::cube(&mut world);
        crate::boolean_tests::name_all(&mut world);
        let p = |x: f64, y: f64| Vec3::new(x, y, 10.0);
        let edges = vec![
            edge_from(&world, body, p(0.0, 0.0), p(10.0, 0.0)),
            edge_from(&world, body, p(0.0, 0.0), p(0.0, 10.0)),
        ];
        let vertical = edge_from(&world, body, Vec3::ZERO, p(0.0, 0.0));
        let (traced, points) = traced_with_its_corners(&world, body, (edges, &[vertical]), 2.0);
        let bands = traced.sewing_bands();
        assert_eq!(traced.pieces.len(), 2);
        assert!(!super::joined_closely(&world, &traced, &bands, 0, 1));
        let events = std::collections::BTreeMap::new();
        // The crossing of their contact curves on the top is a point both share.
        let through = super::shared_points(&traced.sheet, &events, &points, (0, 1), &bands);
        assert!(
            through.iter().any(|&(at, _)| at.dist(p(2.0, 2.0)) < 1e-6),
            "{through:?}"
        );
        let cut = super::cut_of_two_pieces(&world, &traced, (0, 1), &bands, &through, &points)
            .expect("the cut of the two rounds")
            .expect("their tight bands meet");
        let (a, b) = (&traced.pieces[0], &traced.pieces[1]);
        let inside: Vec<_> = cut
            .branches
            .iter()
            .filter(|branch| super::lies_inside_both(branch, a, b))
            .collect();
        assert_eq!(inside.len(), 1, "the mitre: {:?}", cut.branches);
        let payload = pm_errors::Bug::guard(|| {
            super::joined_pieces_share_no_cut(&world, &traced, &events, &points, (0, 1), &bands);
        })
        .expect_err("the cut contradicts the exclusion");
        assert_eq!(payload.kind, pm_errors::BugKind::Inconsistent);
        assert_eq!(payload.objects.len(), 2, "the two edges: {:?}", payload.objects);
        assert!(payload.detail.contains("holds 1 of its"), "{}", payload.detail);
    }

    #[test]
    fn the_two_ends_of_a_chain_that_closes_over_a_vertex_are_cut_against_each_other() {
        // A prism 40 high over the pentagon (0, 0), (40, 0), (40, 20), (20, 40), (0, 40), whose vertical edge at
        // (40, 20) has 135° inside, and a boss of radius 6 along x about y = 20, z = 20 across that edge: its feet on
        // the side x = 40 and on the slope x + y = 60 meet the edge at z = 14 and z = 26. The edge above the boss,
        // rounded with r = 4 first, joins the two feet by the foot over its band, tangent to both: one chain from
        // z = 14 around the boss back to z = 14, where the edge below the boss is not rounded. Rounded with r = 4,
        // the chain is joined closely through the short pieces over the round band, and its two end pieces end at
        // that one vertex, where their bands cut each other in a mitre: they are cut against each other, and their
        // cut holds that mitre inside both. Every pair that is joined closely holds nothing inside both.
        let mut world = World::new();
        let corners = [(0.0, 0.0), (40.0, 0.0), (40.0, 20.0), (20.0, 40.0), (0.0, 40.0)];
        let body = crate::boolean_tests::prism_at(&mut world, 1, &corners, 0.0, 40.0);
        let axis = Frame::new(Vec3::new(25.0, 20.0, 20.0), Vec3::X, Vec3::Z).expect("not parallel");
        let boss = crate::boolean_tests::column_on(&mut world, 2, axis, 6.0, 25.0);
        world
            .boolean(body, &[boss], crate::BoolOp::Unite)
            .expect("the boss across the edge");
        crate::boolean_tests::name_all(&mut world);
        let above = edge_from(&world, body, Vec3::new(40.0, 20.0, 26.0), Vec3::new(40.0, 20.0, 40.0));
        crate::blend_tests::fillet(&mut world, body, &[(vec![above], 4.0)]).expect("the round above the boss");
        crate::boolean_tests::name_all(&mut world);
        let on_the_side = |e: pm_topology::EdgeRef<'_>| {
            (e.middle().x - 40.0).abs() < 1e-9
                && e.faces().any(|f| matches!(f.surface(), Surface::Cylinder(_)))
                && e.faces()
                    .any(|f| matches!(f.surface(), Surface::Plane(p) if p.frame().z().x.abs() > 0.99))
        };
        let foot = world
            .body(body)
            .edges()
            .find(|&e| on_the_side(e))
            .map(|e| e.id())
            .expect("the foot of the boss on the side");
        let (traced, points) = traced_with_its_corners(&world, body, (vec![foot], &[]), 4.0);
        let bands = traced.sewing_bands();
        let below = world
            .body(body)
            .vertices()
            .find(|v| v.point().dist(Vec3::new(40.0, 20.0, 14.0)) < 1e-9)
            .map(|v| v.id())
            .expect("the vertex below the boss");
        let ending_below: Vec<usize> = (0..traced.pieces.len())
            .filter(|&p| {
                traced.ends[p]
                    .iter()
                    .any(|end| matches!(end, super::PieceEnd::Open(v) if *v == below))
            })
            .collect();
        let [i, j] = ending_below[..] else {
            panic!("the chain ends below the boss from both sides: {:?}", traced.ends)
        };
        assert!(!super::joined_closely(&world, &traced, &bands, i, j));
        let events = std::collections::BTreeMap::new();
        let through = super::shared_points(&traced.sheet, &events, &points, (i, j), &bands);
        let cut = super::cut_of_two_pieces(&world, &traced, (i, j), &bands, &through, &points)
            .expect("the cut of the two ends")
            .expect("their tight bands meet");
        let (a, b) = (&traced.pieces[i], &traced.pieces[j]);
        let inside = cut
            .branches
            .iter()
            .filter(|branch| super::lies_inside_both(branch, a, b))
            .count();
        assert_eq!(inside, 1, "the mitre: {:?}", cut.branches);
        for p in 0..traced.pieces.len() {
            for q in p + 1..traced.pieces.len() {
                if super::joined_closely(&world, &traced, &bands, p, q) {
                    super::joined_pieces_share_no_cut(&world, &traced, &events, &points, (p, q), &bands);
                }
            }
        }
    }

    #[test]
    fn a_cut_with_a_face_crosses_the_other_piece_where_it_runs_through_it() {
        // The two rounds of the mitre again, and cuts made by hand as cuts of the first with a face: a segment
        // through the middle of the band of the second along its normal there, from one unit before it.
        let mut world = World::new();
        let body = crate::boolean_tests::cube(&mut world);
        crate::boolean_tests::name_all(&mut world);
        let p = |x: f64, y: f64| Vec3::new(x, y, 10.0);
        let edges = vec![
            edge_from(&world, body, p(0.0, 0.0), p(10.0, 0.0)),
            edge_from(&world, body, p(0.0, 0.0), p(0.0, 10.0)),
        ];
        let (traced, mut points) = traced_with_its_corners(&world, body, (edges, &[]), 2.0);
        let bands = traced.sewing_bands();
        let regions = [0, 1].map(|k| (bands[k].region, bands[k].space));
        let second = &traced.pieces[1].blended.surface;
        let middle = traced.pieces[1].tight_band().center();
        let (on_band, normal) = (second.eval(middle.x, middle.y), second.normal(middle.x, middle.y));
        let face = world.body(body).faces().next().expect("a face").id();
        // The points of the table at the ends of the cuts: one unit before the band, one behind it, and on it.
        let table = |points: &mut Vec<super::SewPoint>, position: Vec3| {
            points.push(super::SewPoint {
                position,
                tol: TOL,
                vertex: None,
                on_edge: None,
                hint: false,
            });
            points.len() - 1
        };
        let (before, behind) = (
            table(&mut points, on_band - normal),
            table(&mut points, on_band + normal),
        );
        let at_band = table(&mut points, on_band);
        let through = |t1: f64, end: usize| SewCut {
            other: SewOther::Face(face),
            ..cut(
                Curve::Line(Line::new(on_band - normal, normal)),
                0.0,
                t1,
                Some([before, end]),
            )
        };
        // Through the band: one crossing inside the second piece, at the parameter 1 of the cut. The face lies on the
        // surface of no support of either piece.
        let no_supports = [super::OnSupports::new(), super::OnSupports::new()];
        let across = through(2.0, behind);
        let crossings = super::crossings_of_face_cuts(
            &world,
            &traced,
            &no_supports,
            std::slice::from_ref(&across),
            (0, 1),
            regions,
        )
        .expect("a segment against a round");
        let [
            super::Crossing::At {
                cut: 0,
                t,
                position,
                inside: true,
                ..
            },
        ] = crossings[..]
        else {
            panic!("one crossing inside the piece: {crossings:?}");
        };
        assert!(
            (t - 1.0).abs() < 1e-6 && position.dist(on_band) < 1e-6,
            "{t}, {position:?}"
        );
        // A cut of a third piece is none of the pair; one that ends before the band crosses nothing.
        let of_a_third = SewCut {
            piece: 2,
            ..across.clone()
        };
        let short = through(0.5, behind);
        for other in [of_a_third, short] {
            let none = super::crossings_of_face_cuts(&world, &traced, &no_supports, &[other], (0, 1), regions)
                .expect("as before");
            assert!(none.is_empty(), "{none:?}");
        }
        // The check of closely joined pieces: a crossing inside a cut, away from its ends, contradicts that their
        // cuts with the faces are not asked against each other; a cut that ends at the crossing does not.
        let payload = pm_errors::Bug::guard(|| {
            super::joined_pieces_cross_no_face_cut(
                &world,
                (&traced, &no_supports),
                std::slice::from_ref(&across),
                &points,
                (0, 1),
                regions,
            );
        })
        .expect_err("the crossing splits the cut");
        assert_eq!(payload.kind, pm_errors::BugKind::Inconsistent);
        assert!(payload.detail.contains("away from its ends"), "{}", payload.detail);
        let ending = through(1.0, at_band);
        super::joined_pieces_cross_no_face_cut(&world, (&traced, &no_supports), &[ending], &points, (0, 1), regions);
    }

    #[test]
    fn a_vertex_is_near_the_points_within_the_sum_of_their_tolerances_once() {
        // The cube [0, 10]³: a point beside a corner is near that vertex, listed once though three faces and three
        // lanes meet there; a point far from every vertex is near none, unless its tolerance reaches one.
        let mut world = World::new();
        let body = crate::boolean_tests::cube(&mut world);
        let faces: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
        let point = |position: Vec3, tol: f64| super::SewPoint {
            position,
            tol,
            vertex: None,
            on_edge: None,
            hint: false,
        };
        let corner = Vec3::new(10.0, 10.0, 10.0);
        let near_to = |points: &[super::SewPoint]| -> Vec<Vec3> {
            super::near_vertices(&world, &faces, points)
                .into_iter()
                .map(|v| world.vertex(v).point())
                .collect()
        };
        let beside = near_to(&[point(corner + Vec3::new(1e-6, 0.0, 0.0), 0.0)]);
        assert_eq!(beside.len(), 1);
        assert!(beside[0].dist(corner) < 1e-9, "{beside:?}");
        assert!(near_to(&[point(corner + Vec3::new(0.01, 0.0, 0.0), 0.0)]).is_empty());
        assert!(near_to(&[point(Vec3::new(5.0, 5.0, 5.0), 0.0)]).is_empty());
        assert!(near_to(&[]).is_empty());
        // A tolerance of a unit reaches the corner from a tenth of a unit away, and no other vertex.
        assert_eq!(near_to(&[point(corner + Vec3::new(0.1, 0.0, 0.0), 1.0)]).len(), 1);
        // Two points near two corners: both found, in the order of the vertices.
        let (a, b) = (Vec3::ZERO, corner);
        let both = near_to(&[point(a, 1e-6), point(b, 1e-6)]);
        assert_eq!(both.len(), 2);
    }

    #[test]
    fn a_test_leaves_the_checks_of_the_special_cases_out_for_its_body_alone() {
        assert!(super::verifies_special_cases(), "every test checks");
        let inside = super::unverified(super::verifies_special_cases);
        assert!(!inside);
        assert!(super::verifies_special_cases(), "and again after");
        // Also where the body unwinds.
        let unwound = std::panic::catch_unwind(|| super::unverified(|| panic!("inside")));
        assert!(unwound.is_err());
        assert!(super::verifies_special_cases());
    }

    /// The stretch of the line y = 5 on the top of a block (z = 10, x and y from 0 to 20) from x = `from` to x = `to`
    /// with its curve on the plane of `top`; beyond x = 20 it lies on the continuation of that plane.
    fn on_the_top(top: pm_topology::FaceRef<'_>, from: f64, to: f64) -> (Curve, PCurve) {
        let line = Curve::Line(Line::new(Vec3::new(0.0, 5.0, 10.0), Vec3::X));
        let (on_top, _) = line
            .pcurve_on(top.surface(), from, to, false)
            .expect("a line on a plane");
        (line, on_top)
    }

    /// A branch of the cut of a piece with `top` along the line of [`on_the_top`], lifted by `lift` across it.
    fn branch_on_the_top(top: pm_topology::FaceRef<'_>, from: f64, to: f64, lift: f64) -> IntersectionBranch {
        let (line, on_top) = on_the_top(top, from, to);
        let curve = match lift {
            0.0 => line,
            _ => Curve::Line(Line::new(Vec3::new(0.0, 5.0 + lift, 10.0), Vec3::X)),
        };
        IntersectionBranch {
            curve,
            pcurve_a: on_top.clone(),
            pcurve_b: on_top,
            t0: from,
            t1: to,
            ends: BranchEnds::Closed,
            contact: Contact::Transversal,
            deviation: 0.0,
        }
    }

    #[test]
    fn a_branch_is_its_cap_edges_where_it_meets_one_and_lies_beside_the_face_everywhere_else() {
        let mut world = World::new();
        let body = crate::boolean_tests::block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 10.0));
        let top = world
            .body(body)
            .faces()
            .find(|f| {
                f.lanes()
                    .all(|l| l.start_vertex().is_some_and(|v| (v.point().z - 10.0).abs() < 1e-9))
            })
            .expect("the top of the block");
        // The cap edge on the top from x = 12 to the rim of the top at x = 20, where the cap turns onto the side.
        let (curve, on_top) = on_the_top(top, 12.0, 20.0);
        let cap = SheetCurve {
            curve,
            t0: 12.0,
            t1: 20.0,
            start: None,
            end: None,
            tol: LINEAR_RESOLUTION,
            kind: SheetCurveKind::Cap(top.id(), on_top),
            beyond_data: None,
        };
        let caps = [&cap];
        let is = |from: f64, to: f64, lift: f64| {
            is_its_cap_edges(&branch_on_the_top(top, from, to, lift), top, &caps, false).unwrap()
        };
        // The cap edge itself, the cap edge with the plane continued past the turn, and that continuation alone, which
        // begins at the turn: none is a cut.
        assert!(is(12.0, 20.0, 0.0));
        assert!(is(12.0, 26.0, 0.0));
        assert!(is(20.0, 26.0, 0.0));
        // A stretch on the face is a cut, before the cap edge on its branch or ending at its start.
        assert!(!is(5.0, 26.0, 0.0));
        assert!(!is(5.0, 12.0, 0.0));
        // A branch beside the face that meets no cap edge is judged as any cut beside its face, not here; without a
        // cap edge of the face nothing is one.
        assert!(!is(20.0, 26.0, 4.0));
        assert!(!is_its_cap_edges(&branch_on_the_top(top, 12.0, 26.0, 0.0), top, &[], false).unwrap());
        // An empty visit has the same result for a whole branch and both of its pieces.
        for (a, b) in [(22.0, 26.0), (22.0, 24.0), (24.0, 26.0)] {
            assert!(is_its_cap_edges(&branch_on_the_top(top, a, b, 0.0), top, &[], true).unwrap());
        }
        // The middle lies outside but this branch crosses the actual Face.
        assert!(!is_its_cap_edges(&branch_on_the_top(top, 18.0, 26.0, 0.0), top, &[], true).unwrap());
    }

    fn axes() -> Frame {
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")
    }

    #[test]
    fn a_tangential_hit_near_an_end_of_a_cut_is_one_touch_with_that_end() {
        // A line tangent to a cylinder of radius 1 at its end t = 0: it stays within the tolerance of 10⁻⁵ of the
        // cylinder for about 4.5·10⁻³ from there.
        let cylinder = Surface::Cylinder(Cylinder::new(axes(), 1.0));
        let cut = SewCut {
            piece: 0,
            other: SewOther::Piece(1),
            curve: Curve::Line(Line::new(Vec3::X, Vec3::Y)),
            on_piece: PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X)),
            on_other: PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X)),
            surfaces: [cylinder.clone(), cylinder.clone()],
            t0: -1.0,
            t1: 0.0,
            ends: Some([3, 7]),
            deviation: LINEAR_RESOLUTION,
            edge: None,
            own: None,
        };
        let uv = Box2::new(Vec2::new(-1.0, -2.0), Vec2::new(1.0, 2.0));
        let hit = |t: f64, contact: Contact| CurveSurfacePoint {
            t,
            uv: Vec2::new(t, 0.0),
            position: cut.curve.eval(t),
            contact,
            zone: pm_numerics::Range::point(t),
            origin: pm_geometric_algorithms::Origin::Constructed,
        };
        assert_eq!(
            cut.end_of_touch(&hit(-0.001, Contact::Tangential), &cylinder, uv),
            Some(7)
        );
        assert_eq!(cut.end_of_touch(&hit(0.0, Contact::Tangential), &cylinder, uv), Some(7));
        assert_eq!(
            cut.end_of_touch(&hit(-0.5, Contact::Tangential), &cylinder, uv),
            None,
            "the cut leaves the surface between the hit and the end"
        );
        assert_eq!(
            cut.end_of_touch(&hit(-0.001, Contact::Transversal), &cylinder, uv),
            None
        );
        let closed = SewCut {
            ends: None,
            ..cut.clone()
        };
        assert_eq!(
            closed.end_of_touch(&hit(-0.001, Contact::Tangential), &cylinder, uv),
            None
        );
        // The measure by itself, whatever the hit is called: from a parameter in the zone the cut stays within its
        // tolerance up to that end, from one far outside it does not, and a closed cut has no end.
        assert_eq!(cut.end_within_tolerance_from(-0.001, &cylinder, uv), Some(7));
        assert_eq!(cut.end_within_tolerance_from(0.0, &cylinder, uv), Some(7));
        assert_eq!(cut.end_within_tolerance_from(-0.5, &cylinder, uv), None);
        assert_eq!(closed.end_within_tolerance_from(-0.001, &cylinder, uv), None);
    }

    #[test]
    fn a_cut_runs_along_a_curve_from_the_end_it_shares_with_it_up_to_where_they_part() {
        // Cuts x = f(y) over y in [0, 1] beside the line x = 0, each a cubic in the plane z = 0 through the line at
        // its start and at one place inside its range.
        let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::Y));
        let range = (0.0, 1.0);
        let plane = Surface::Plane(Plane::new(axes()));
        let across = |controls: [f64; 4]| {
            let points = (0..4).map(|k| Vec3::new(controls[k], k as f64 / 3.0, 0.0)).collect();
            SewCut {
                piece: 0,
                other: SewOther::Piece(1),
                curve: Curve::Nurbs(Arc::new(NurbsCurve::bezier(points).expect("a regular cubic"))),
                on_piece: PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::Y)),
                on_other: PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::Y)),
                surfaces: [plane.clone(), plane.clone()],
                t0: 0.0,
                t1: 1.0,
                ends: Some([3, 7]),
                deviation: LINEAR_RESOLUTION,
                edge: None,
                own: None,
            }
        };
        // x = y² (y − c) leaves the line along it and crosses it at y = c, three tolerances from its start: up to
        // there, and up to y = 0.02, it lies at most 10⁻⁵ from the line.
        let c = 3.0 * LINEAR_RESOLUTION;
        let flat = across([0.0, 0.0, -c / 3.0, 1.0 - c]);
        for t in [0.0, c, 0.02] {
            assert_eq!(flat.end_along(t, &line, range, LINEAR_RESOLUTION), Some(3), "up to {t}");
        }
        assert_eq!(flat.end_along(0.5, &line, range, LINEAR_RESOLUTION), None);
        // x = y (y − 0.5) crosses the line at y = 0.5 and lies far off it between.
        let wide = across([0.0, -1.0 / 6.0, 0.0, 0.5]);
        assert_eq!(wide.end_along(0.5, &line, range, LINEAR_RESOLUTION), None);
        // x = y (y − 0.25) (y − 0.5) lies on the line at its start, halfway and at y = 0.5, but not between.
        let winding = across([0.0, 1.0 / 24.0, -1.0 / 6.0, 0.375]);
        assert_eq!(winding.end_along(0.5, &line, range, LINEAR_RESOLUTION), None);
        // The same from the other end of a cut that runs the other way.
        let back = SewCut {
            curve: flat.curve.reversed(),
            t0: -1.0,
            t1: 0.0,
            ..flat.clone()
        };
        assert_eq!(back.end_along(-c, &line, range, LINEAR_RESOLUTION), Some(7));
        assert_eq!(back.end_along(-0.5, &line, range, LINEAR_RESOLUTION), None);
        // A closed cut has no end.
        let closed = SewCut { ends: None, ..flat };
        assert_eq!(closed.end_along(c, &line, range, LINEAR_RESOLUTION), None);
    }

    /// Two pieces of a sheet beside each other on the plane z = 0, x in [0, 2] and [2, 4], joined by their cross
    /// curve x = 2 (y in [0, 1]), the blends of the edges `edges`; the second piece on the plane z = `lift` (its
    /// surface moved, its curve kept).
    fn joint(edges: [pm_topology::EdgeId; 2], lift: f64) -> super::super::sheet::Sheet {
        use super::super::sheet::{Sheet, SheetCurve, SheetCurveKind, SheetPiece, SheetUse};
        use pm_topology::{BlendKind, Facing};
        let plane = |z: f64| {
            Surface::Plane(Plane::new(
                Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel"),
            ))
        };
        let cross = SheetCurve {
            curve: Curve::Line(Line::new(Vec3::new(2.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0))),
            t0: 0.0,
            t1: 1.0,
            start: None,
            end: None,
            tol: pm_numerics::LINEAR_RESOLUTION,
            kind: SheetCurveKind::Cross,
            beyond_data: None,
        };
        let piece = |edge, z: f64| SheetPiece {
            cell: super::super::BlendCell::Blend(edge),
            surface: plane(z),
            facing: Facing::Outward,
            blend: BlendKind::End,
            loops: vec![vec![SheetUse {
                curve: 0,
                direction: Direction::Along,
                pcurve: PCurve::Line2(Line2::new(Vec2::new(2.0, 0.0), Vec2::new(0.0, 1.0))),
                proven: None,
            }]],
            contacts: Vec::new(),
        };
        Sheet {
            pieces: vec![piece(edges[0], 0.0), piece(edges[1], lift)],
            curves: vec![cross],
            corners: Vec::new(),
            blended: edges.to_vec(),
            supports: Vec::new(),
        }
    }

    /// Two named edges for [`joint`].
    fn two_edges(world: &mut World) -> [pm_topology::EdgeId; 2] {
        [1, 2].map(|n| {
            let line = Curve::Line(Line::new(Vec3::new(f64::from(n), 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0)));
            let edge = world.add_edge(line, 0.0, 1.0, None, None, None, None);
            world
                .edge_mut(edge)
                .set_name(pm_naming::Name::numbered(None, pm_naming::Token::Fillet, n));
            edge
        })
    }

    #[test]
    fn a_cross_curve_on_both_blends_of_a_joint_within_its_tolerance_passes_the_check() {
        let mut world = World::new();
        let [a, b] = two_edges(&mut world);
        joint([a, b], 0.0).verified_rims(&world).expect("exact joint");
        joint([a, b], pm_numerics::LINEAR_RESOLUTION / 2.0)
            .verified_rims(&world)
            .expect("within tolerance");
    }

    #[test]
    fn a_misplaced_joint_reports_the_participant_the_interval_and_the_measurement() {
        use super::{BlendCell, BlendError, SewPartner};
        let mut world = World::new();
        let [a, b] = two_edges(&mut world);
        let lift = 10.0 * pm_numerics::LINEAR_RESOLUTION;
        let sheet = joint([a, b], lift);
        let error = sheet
            .verified_rims(&world)
            .expect_err("the second PCurve misses the joint");
        let BlendError::UnverifiedBoundary(SewPartner::Sheet(BlendCell::Blend(edge)), interval) = error else {
            panic!("expected the interval of the missed joint, got {error:?}")
        };
        assert_eq!(edge, b);
        assert!(interval.measured > interval.tolerance);
        assert_eq!(interval.measured, lift);
        assert_eq!(interval.range, pm_numerics::Range::new(0.0, 1.0));
        assert_eq!(interval.point, Vec3::new(2.0, 0.5, 0.0));
        assert!(interval.upper.is_some_and(|upper| upper >= lift));
    }

    #[test]
    fn a_use_proven_over_a_range_that_holds_its_curve_is_not_proven_again() {
        // The special case against the general one: the misplaced joint fails its check; a proof the builder carries
        // over a range that holds the curve's, within its tolerance, stands for the check, and one over less of the
        // curve or at a larger tolerance does not.
        let mut world = World::new();
        let [a, b] = two_edges(&mut world);
        let lift = 10.0 * pm_numerics::LINEAR_RESOLUTION;
        let proven = |proof: (f64, (f64, f64))| {
            let mut sheet = joint([a, b], lift);
            sheet.pieces[1].loops[0][0].proven = Some(proof);
            sheet.verified_rims(&world)
        };
        let tol = pm_numerics::LINEAR_RESOLUTION;
        assert!(joint([a, b], lift).verified_rims(&world).is_err());
        assert!(proven((tol, (0.0, 1.0))).is_ok());
        assert!(proven((tol / 2.0, (-0.5, 1.5))).is_ok());
        assert!(proven((tol, (0.0, 0.5))).is_err());
        assert!(proven((tol, (0.5, 1.0))).is_err());
        assert!(proven((2.0 * tol, (0.0, 1.0))).is_err());
    }

    /// The tolerance of every point and cut of the tests.
    const TOL: f64 = 1e-4;

    /// The length of the open cuts of the tests, far above every tolerance.
    const LENGTH: f64 = 10.0;

    /// A cut along `curve` over [t0, t1] with the points `ends` at its ends, or closed without them.
    fn cut(curve: Curve, t0: f64, t1: f64, ends: Option<[usize; 2]>) -> SewCut {
        let plane = Surface::Plane(Plane::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
        ));
        let pcurve = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X));
        SewCut {
            piece: 0,
            other: SewOther::Piece(1),
            curve,
            on_piece: pcurve.clone(),
            on_other: pcurve,
            surfaces: [plane.clone(), plane],
            t0,
            t1,
            ends,
            deviation: TOL,
            edge: None,
            own: None,
        }
    }

    /// The open cut along the x axis from 0 to [`LENGTH`], from the point 0 to the point 1.
    fn line_cut() -> SewCut {
        cut(Curve::Line(Line::new(Vec3::ZERO, Vec3::X)), 0.0, LENGTH, Some([0, 1]))
    }

    /// The groups of points on the x axis at `xs`, each with the tolerance `tol`.
    fn groups(xs: &[f64], tol: f64) -> PointGroups {
        let positions: Vec<Vec3> = xs.iter().map(|&x| Vec3::new(x, 0.0, 0.0)).collect();
        groups_at(&positions, tol)
    }

    /// The groups of points at `positions`, each with the tolerance `tol`.
    fn groups_at(positions: &[Vec3], tol: f64) -> PointGroups {
        let members: Vec<GroupMember> = positions
            .iter()
            .map(|&position| GroupMember {
                position,
                tol,
                vertex: None,
                owner: None,
            })
            .collect();
        PointGroups::new(&members, &[]).expect("the points group")
    }

    /// The places at the points from 2 on, at the parameters `ts` of cut 0.
    fn places(ts: &[f64]) -> Vec<CutPlace> {
        ts.iter()
            .enumerate()
            .map(|(k, &t)| CutPlace {
                cut: 0,
                t,
                point: k + 2,
            })
            .collect()
    }

    /// The ranges and ends of the cuts.
    fn pieces(cuts: &[SewCut]) -> Vec<(f64, f64, Option<[usize; 2]>)> {
        cuts.iter().map(|c| (c.t0, c.t1, c.ends)).collect()
    }

    #[test]
    fn a_place_within_the_tolerances_of_an_end_of_a_cut_splits_nothing() {
        // Half the tolerance before the end: the place is the end, and no cut shorter than the tolerance arises.
        let near = LENGTH - 0.5 * TOL;
        let out = split_cuts(
            vec![line_cut()],
            &places(&[near]),
            &groups(&[0.0, LENGTH, near], TOL),
            |_, _| true,
        );
        assert_eq!(pieces(&out), vec![(0.0, LENGTH, Some([0, 1]))]);
        let near = 0.5 * TOL;
        let out = split_cuts(
            vec![line_cut()],
            &places(&[near]),
            &groups(&[0.0, LENGTH, near], TOL),
            |_, _| true,
        );
        assert_eq!(pieces(&out), vec![(0.0, LENGTH, Some([0, 1]))], "at the start");
    }

    #[test]
    fn a_place_beyond_the_tolerances_of_both_ends_splits_the_cut_there() {
        let at = 2.5 * TOL;
        let out = split_cuts(
            vec![line_cut()],
            &places(&[at]),
            &groups(&[0.0, LENGTH, at], TOL),
            |_, _| true,
        );
        assert_eq!(pieces(&out), vec![(0.0, at, Some([0, 2])), (at, LENGTH, Some([2, 1]))]);
    }

    #[test]
    fn the_pieces_of_a_split_cut_that_do_not_stay_go() {
        // The cut leaves its piece at the place: the part beyond it goes, the part before it stays as the cut the
        // split without the rule gives there.
        let at = 2.5 * TOL;
        let g = groups(&[0.0, LENGTH, at], TOL);
        let all = split_cuts(vec![line_cut()], &places(&[at]), &g, |_, _| true);
        let out = split_cuts(vec![line_cut()], &places(&[at]), &g, |k, piece| {
            assert_eq!(k, 0, "the index of the cut that was split");
            piece.t1 <= at
        });
        assert_eq!(pieces(&out), pieces(&all[..1]));
        // A station at an existing end can hide or expose the whole interval.
        for stays in [true, false] {
            let whole = split_cuts(vec![line_cut()], &[], &g, |_, _| stays);
            assert_eq!(whole.len(), usize::from(stays));
        }
    }

    #[test]
    fn a_curve_on_the_first_part_of_a_split_edge_has_the_parts_of_that_part_alone() {
        // An edge of the block split at a third, which gives a curve of the sheet its first part and another one its
        // second; then the first part once more.
        let mut world = World::new();
        let body = crate::boolean_tests::block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 10.0, 5.0));
        let edge = crate::blend_tests::edge_between(&world, body, Vec3::ZERO, Vec3::X * 20.0);
        let mut split = |edge, share: f64| {
            let x = world.edge(edge);
            let t = x.t0() + (x.t1() - x.t0()) * share;
            let (point, tol) = (x.curve().eval(t), x.tolerance());
            let vertex = world.add_vertex(point, Some(tol), None);
            super::split_edges(&mut world, &[super::EdgeSplit { edge, t, vertex }])
        };
        let early = split(edge, 1.0 / 3.0);
        let [first, second] = early[0].pieces[..] else {
            panic!("two parts")
        };
        assert_eq!(first, edge, "the first part keeps the ID");
        let mut curves = super::CurveEdges {
            edges: vec![first, second],
            splits: Vec::new(),
        };
        assert_eq!((curves.parts(0), curves.parts(1)), (vec![first], vec![second]));
        curves.splits = split(first, 0.5);
        let parts = curves.splits[0].pieces.clone();
        assert_eq!((curves.parts(0), curves.parts(1)), (parts.clone(), vec![second]));
        // All splits together tell the parts of the whole edge.
        let all: Vec<_> = early.into_iter().chain(curves.splits).collect();
        assert_eq!(super::pieces_of(&all, edge), [&parts[..], &[second]].concat());
    }

    #[test]
    fn two_cuts_cross_where_they_meet_between_the_ends_of_both_and_neither_at_an_end_nor_where_they_touch() {
        let line = |from: Vec3, to: Vec3, ends: [usize; 2]| {
            let along = to - from;
            let curve = Curve::Line(Line::new(from, along.normalized().expect("two points")));
            cut(curve, 0.0, along.length(), Some(ends))
        };
        let crosses = |b: SewCut, ends: [Vec3; 2]| {
            let points: Vec<super::SewPoint> = [Vec3::ZERO, Vec3::X * LENGTH]
                .into_iter()
                .chain(ends)
                .map(|position| super::SewPoint {
                    position,
                    tol: TOL,
                    vertex: None,
                    on_edge: None,
                    hint: false,
                })
                .collect();
            let both = [(&line_cut(), &b), (&b, &line_cut())]
                .map(|(a, b)| super::cross_between_their_ends(&points, a, b).expect("the intersection"));
            assert_eq!(both[0], both[1], "in either order");
            both[0]
        };
        let straight = |from: Vec3, to: Vec3| crosses(line(from, to, [2, 3]), [from, to]);
        let at = |x: f64, y: f64| Vec3::new(x, y, 0.0);
        assert!(straight(at(3.0, -1.0), at(4.0, 1.0)), "in the middle of both");
        assert!(!straight(at(3.0, 1.0), at(4.0, 2.0)), "apart");
        assert!(!straight(at(0.0, 0.0), at(4.0, 2.0)), "a common end");
        assert!(
            !straight(at(3.0, 0.0), at(4.0, 2.0)),
            "an end of the one inside the other"
        );
        assert!(!straight(at(3.0, -TOL), at(3.0, 2.0)), "an end within the tolerances");
        assert!(
            !straight(at(LENGTH, -1.0), at(LENGTH, 1.0)),
            "through the end of the other"
        );

        let ring = |centre: f64| {
            let frame = Frame::new(at(5.0, centre), Vec3::Z, Vec3::X).expect("not parallel");
            cut(Curve::Circle(Circle::new(frame, 1.0)), 0.0, TAU, None)
        };
        assert!(crosses(ring(0.5), [Vec3::ZERO; 2]), "a closed cut across the other");
        assert!(
            !crosses(ring(1.0), [Vec3::ZERO; 2]),
            "a closed cut that touches the other"
        );
    }

    #[test]
    fn places_chained_within_their_tolerances_split_a_cut_once_in_any_order() {
        // Each point with half the tolerance: 0.8 TOL apart they fall together, 1.6 TOL apart they do not, but the
        // three are one group through the middle one, decided once for all of them. The cut is split once, at the
        // first of them along it, whatever the order of the places.
        let xs = [0.0, LENGTH, 5.0, 5.0 + 0.8 * TOL, 5.0 + 1.6 * TOL];
        let g = groups(&xs, 0.5 * TOL);
        assert_eq!(g.group_of[2], g.group_of[4], "one group through the middle point");
        let forward = places(&xs[2..]);
        let mut backward = forward.clone();
        backward.reverse();
        for order in [forward, backward] {
            let out = split_cuts(vec![line_cut()], &order, &g, |_, _| true);
            assert_eq!(
                pieces(&out),
                vec![(0.0, 5.0, Some([0, 2])), (5.0, LENGTH, Some([2, 1]))]
            );
        }
    }

    #[test]
    fn places_of_two_groups_apart_by_more_than_their_tolerances_split_a_cut_twice() {
        // 1.5 tolerances apart with half the tolerance each: two groups.
        let xs = [0.0, LENGTH, 5.0, 5.0 + 1.5 * TOL];
        let out = split_cuts(vec![line_cut()], &places(&xs[2..]), &groups(&xs, 0.5 * TOL), |_, _| {
            true
        });
        assert_eq!(
            pieces(&out),
            vec![
                (0.0, 5.0, Some([0, 2])),
                (5.0, xs[3], Some([2, 3])),
                (xs[3], LENGTH, Some([3, 1]))
            ]
        );
    }

    #[test]
    fn a_cut_whose_ends_are_one_group_goes_below_the_minimum_size_and_stays_as_a_loop_above_it() {
        // A stretch of half the tolerance between two points of one group is a place, no cut.
        let short = cut(
            Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
            0.0,
            0.5 * TOL,
            Some([0, 1]),
        );
        assert!(split_cuts(vec![short], &[], &groups(&[0.0, 0.5 * TOL], TOL), |_, _| true).is_empty());
        // A whole circle of radius 1 from the point at its seam back to it: a loop at one vertex, far longer than
        // MIN_FEATURE_FACTOR times the tolerance.
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let circle = Curve::Circle(Circle::new(frame, 1.0));
        let end = TAU - TOL;
        let ends = [circle.eval(0.0), circle.eval(end)];
        const { assert!(MIN_FEATURE_FACTOR * TOL < TAU) };
        let out = split_cuts(
            vec![cut(circle.clone(), 0.0, end, Some([0, 1]))],
            &[],
            &groups_at(&ends, TOL),
            |_, _| true,
        );
        assert_eq!(pieces(&out), vec![(0.0, end, Some([0, 1]))]);
    }

    #[test]
    fn a_closed_cut_is_split_at_its_places_around_its_period_once_per_group() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let circle = Curve::Circle(Circle::new(frame, 1.0));
        // Two places a quarter turn apart and one within the tolerances of the second: two groups.
        let ts = [1.0, 2.0, 2.0 + 0.5 * TOL];
        // The points 0 and 1 are no ends of the closed cut; they stand apart, far from the places.
        let positions: Vec<Vec3> = [Vec3::new(5.0, 0.0, 0.0), Vec3::new(-5.0, 0.0, 0.0)]
            .into_iter()
            .chain(ts.iter().map(|&t| circle.eval(t)))
            .collect();
        let out = split_cuts(
            vec![cut(circle.clone(), 0.0, TAU, None)],
            &places(&ts),
            &groups_at(&positions, TOL),
            |_, _| true,
        );
        assert_eq!(
            pieces(&out),
            vec![(1.0, 2.0, Some([2, 3])), (2.0, 1.0 + TAU, Some([3, 2]))]
        );
    }

    /// The radius of the circle about which the tube of [`torus_band`] runs, and that of its tube: a ring torus.
    const TORUS_RADII: (f64, f64) = (3.0, 1.0);

    /// The radius and the height of the cylinder of [`cylinder_band`].
    const CYLINDER: (f64, f64) = (1.0, 2.0);

    /// The turn of the band of [`torus_band`] in the tests that need two rims: more than half a turn, so that the band
    /// lies between the levels of its rims, and less than a full one.
    const BAND_TURN: f64 = 5.0;

    /// Where between its rims a ring of a band lies, as a share of the way from one rim to the other: well inside the
    /// band, and a ring at the share and one at 1 minus it lie apart.
    const RING_SHARE: f64 = 0.2;

    /// The radius in the parameter plane of a ring that closes there, small against the band of [`torus_band`].
    const SMALL_RING: f64 = 0.3;

    /// The tube of [`TORUS_RADII`] about the y axis, turned by `angle` from the ground plane: the face on the torus, a
    /// band between the two rim circles of the tube for less than a full turn, the whole torus without loops for a full
    /// one. The rims lie at constant u and run around the tube in v.
    fn torus_band(world: &mut World, angle: f64) -> FaceId {
        let (major, minor) = TORUS_RADII;
        let profile = crate::tests::circle(Vec3::new(major, 0.0, 0.0), minor, Direction::Along);
        let sheet = crate::tests::sheet(world, std::slice::from_ref(&profile));
        let body = world
            .revolve(
                sheet,
                &Line::new(Vec3::ZERO, Vec3::Y),
                angle,
                crate::tests::name(Token::Body, 1),
                |_, _| Some(crate::tests::name(Token::Revolve, 1)),
            )
            .expect("a piece of a torus");
        world.remove_body(sheet);
        face_on(world, body, |s| matches!(s, Surface::Torus(_)))
    }

    /// The mantle of the cylinder of [`CYLINDER`] about the z axis, up from the ground plane: a band between its two
    /// rim circles, which lie at constant v and run around it in u.
    fn cylinder_band(world: &mut World) -> FaceId {
        let (radius, height) = CYLINDER;
        let profile = crate::tests::circle(Vec3::ZERO, radius, Direction::Along);
        let sheet = crate::tests::sheet(world, std::slice::from_ref(&profile));
        let body = world
            .extrude(
                sheet,
                Vec3::new(0.0, 0.0, height),
                crate::tests::name(Token::Body, 1),
                |_, _| Some(crate::tests::name(Token::Extrude, 1)),
            )
            .expect("a cylinder");
        world.remove_body(sheet);
        face_on(world, body, |s| matches!(s, Surface::Cylinder(_)))
    }

    /// The face of `body` on a surface of the kind `kind`.
    fn face_on(world: &World, body: BodyId, kind: impl Fn(&Surface) -> bool) -> FaceId {
        world
            .body(body)
            .faces()
            .find(|f| kind(f.surface()))
            .expect("a face on that surface")
            .id()
    }

    /// A closed edge on the surface of `face` along `pcurve` from 0 to `end`, as a planned loop of one lane.
    fn ring_of(world: &mut World, face: FaceId, pcurve: PCurve, end: f64) -> LoopSpec {
        let surface = world.face(face).surface().clone();
        let curve = Curve::Surface(Arc::new(SurfaceCurve::new(surface, pcurve.clone())));
        let edge = world.add_edge(curve, 0.0, end, None, None, None, None);
        LoopSpec {
            lanes: vec![LaneSpec {
                edge,
                direction: Direction::Along,
                pcurve,
            }],
        }
    }

    /// The ring of `face` along the parameter line at `level` of the parameter `across` (0 for u, 1 for v), once around
    /// the other parameter, forward along it or back.
    fn ring_at(world: &mut World, face: FaceId, across: usize, level: f64, forward: bool) -> LoopSpec {
        let sense = if forward { 1.0 } else { -1.0 };
        let (origin, direction) = if across == 0 {
            (Vec2::new(level, 0.0), Vec2::new(0.0, sense))
        } else {
            (Vec2::new(0.0, level), Vec2::new(sense, 0.0))
        };
        ring_of(world, face, PCurve::Line2(Line2::new(origin, direction)), TAU)
    }

    /// Per rim loop of `face` its first lane and the level of the parameter `across` it lies at, ascending.
    fn rims(world: &World, face: FaceId, across: usize) -> Vec<(LaneId, f64)> {
        let mut rims: Vec<(LaneId, f64)> = world
            .face(face)
            .loops()
            .map(|l| {
                let lane = l.lanes().next().expect("a rim lane");
                let level = lane.start_uv();
                (lane.id(), if across == 0 { level.x } else { level.y })
            })
            .collect();
        rims.sort_by(|a, b| a.1.total_cmp(&b.1));
        rims
    }

    /// Whether the side that `ring` keeps, its left seen from the normal of `face`, points at its parameter `t` along
    /// `toward` in the parameter plane: measured on the derivatives of the surface, without a classification.
    fn keeps_toward(world: &World, face: FaceId, ring: &LoopSpec, t: f64, toward: Vec2) -> bool {
        let lane = &ring.lanes[0];
        let uv = lane.pcurve.eval(t);
        let f = world.face(face);
        let d = f.surface().derivatives(uv.x, uv.y, 1);
        let tangent = world.edge(lane.edge).curve().derivative(t);
        let left = f.normal(uv).cross(tangent);
        left.dot(d.at(1, 0) * toward.x + d.at(0, 1) * toward.y) > 0.0
    }

    /// The side of a rim at `rim` against a ring at `ring` across a band that keeps the side of the larger levels
    /// (`larger`) or the other.
    fn expected_side(rim: f64, ring: f64, larger: bool) -> Containment {
        if (rim < ring) == larger {
            Containment::Outside
        } else {
            Containment::Inside
        }
    }

    /// The rings across a band at [`RING_SHARE`] from each of its rims, both ways around: (level, forward, ring).
    fn rings_across(world: &mut World, face: FaceId, across: usize, low: f64, high: f64) -> Vec<(f64, LoopSpec)> {
        let mut out = Vec::new();
        for level in [low + RING_SHARE * (high - low), high - RING_SHARE * (high - low)] {
            for forward in [true, false] {
                let ring = ring_at(world, face, across, level, forward);
                let middle = ring.lanes[0].pcurve.eval(TAU / 2.0);
                assert_eq!(
                    world.face(face).classify(middle),
                    Containment::Inside,
                    "the ring lies inside the band"
                );
                out.push((level, ring));
            }
        }
        out
    }

    #[test]
    fn a_ring_around_a_torus_faces_the_rim_it_winds_alike_with() {
        // A band over most of the turn: both rims and the rings across it run around the tube.
        let mut world = World::new();
        let face = torus_band(&mut world, BAND_TURN);
        let rims = rims(&world, face, 0);
        let [(_, low), (_, high)] = rims[..] else {
            panic!("a band between two rims, got {rims:?}");
        };
        assert!(high - low > PI, "the band lies between the levels of its rims");
        for (level, ring) in rings_across(&mut world, face, 0, low, high) {
            let larger = keeps_toward(&world, face, &ring, 1.0, Vec2::new(1.0, 0.0));
            for &(rim, at) in &rims {
                let old = LoopSpec {
                    lanes: world.lane(rim).r#loop().lanes().map(|l| l.spec()).collect(),
                };
                let on = ring.lanes[0].pcurve.eval(1.0);
                assert_eq!(
                    bounds_wall_section(&world, rim, &old, &ring, on),
                    Some(expected_side(at, level, larger) == Containment::Outside)
                );
                assert_eq!(
                    rim_against_ring(&world, rim, &ring),
                    Some(expected_side(at, level, larger)),
                    "the rim at u = {at} against the ring at u = {level}"
                );
            }
        }
    }

    #[test]
    fn a_ring_around_a_cylinder_tells_by_its_winding_what_its_classification_tells() {
        // The surface of one period, where a ring around it bounds a region alone: the windings, which a torus needs,
        // against the classification.
        let mut world = World::new();
        let face = cylinder_band(&mut world);
        let rims = rims(&world, face, 1);
        let [(_, low), (_, high)] = rims[..] else {
            panic!("a band between two rims, got {rims:?}");
        };
        for (level, ring) in rings_across(&mut world, face, 1, low, high) {
            let larger = keeps_toward(&world, face, &ring, 1.0, Vec2::new(0.0, 1.0));
            for &(rim, at) in &rims {
                let classified = rim_against_ring(&world, rim, &ring);
                let old = LoopSpec {
                    lanes: world.lane(rim).r#loop().lanes().map(|l| l.spec()).collect(),
                };
                let on = ring.lanes[0].pcurve.eval(1.0);
                assert_eq!(
                    bounds_wall_section(&world, rim, &old, &ring, on),
                    Some(expected_side(at, level, larger) == Containment::Outside)
                );
                assert_eq!(
                    classified,
                    Some(expected_side(at, level, larger)),
                    "v = {at} against v = {level}"
                );
                assert_eq!(
                    rim_against_ring_around(&world, rim, &ring),
                    classified,
                    "v = {at} against v = {level}"
                );
            }
        }
    }

    #[test]
    fn a_ring_that_closes_on_a_torus_is_classified_alone() {
        let mut world = World::new();
        let face = torus_band(&mut world, BAND_TURN);
        let rims = rims(&world, face, 0);
        let [(_, low), (_, high)] = rims[..] else {
            panic!("a band between two rims, got {rims:?}");
        };
        let centre = Vec2::new((low + high) / 2.0, PI);
        for sense in [1.0, -1.0] {
            let frame = Frame2::new(centre, Vec2::new(1.0, 0.0), Vec2::new(0.0, sense));
            let ring = ring_of(&mut world, face, PCurve::Circle2(Circle2::new(frame, SMALL_RING)), TAU);
            let at = ring.lanes[0].pcurve.eval(1.0);
            // Keeping the disc it bounds, the ring leaves both rims outside; keeping the rest, inside.
            let side = if keeps_toward(&world, face, &ring, 1.0, centre - at) {
                Containment::Outside
            } else {
                Containment::Inside
            };
            for &(rim, _) in &rims {
                assert_eq!(rim_against_ring(&world, rim, &ring), Some(side), "sense {sense}");
            }
        }
    }

    #[test]
    fn nested_cuts_assign_the_same_regions_on_a_torus_across_seams_and_splits() {
        for split in [false, true] {
            for outer_first in [false, true] {
                for sense in [1.0, -1.0] {
                    let mut world = World::new();
                    let face = torus_band(&mut world, BAND_TURN);
                    let [(_, low), (_, high)] = rims(&world, face, 0)[..] else {
                        panic!("a band has two rims")
                    };
                    let centre = Vec2::new((low + high) / 2.0, 0.0);
                    let frame = Frame2::new(centre, Vec2::new(1.0, 0.0), Vec2::new(0.0, sense));
                    let mut rings = Vec::new();
                    let mut pieces = Vec::new();
                    let radii = [SMALL_RING, SMALL_RING / 2.0];
                    for radius in if outer_first { radii } else { [radii[1], radii[0]] } {
                        let ring = ring_of(&mut world, face, PCurve::Circle2(Circle2::new(frame, radius)), TAU);
                        if split {
                            let mut lane = ring.lanes.into_iter().next().unwrap();
                            let e = lane.edge;
                            for t in [0.0, PI] {
                                let v = world.add_vertex(world.edge(e).curve().eval(t), None, None);
                                if let Some(other) = world.split_edge(e, t, v) {
                                    pieces.push(lane.clone());
                                    lane.edge = other;
                                }
                            }
                            pieces.push(lane);
                        } else {
                            rings.push(ring.lanes);
                        }
                    }
                    rings.extend(super::rings_of_open_cuts(&world, &pieces));
                    assert_eq!(rings.len(), 2);
                    let faces = super::imprint_rings(&mut world, vec![face], rings).unwrap();
                    assert_eq!(faces.len(), 3);
                    // The disk has its rim, the annulus both circles, the remainder
                    // the outer circle and the two rims of the original band.
                    for (distance, count) in [(0.0, 1), (3.0 * SMALL_RING / 4.0, 2), (2.0 * SMALL_RING, 3)] {
                        for shift in [-TAU, 0.0, TAU] {
                            let probe = centre + Vec2::new(0.0, distance + shift);
                            let mut inside = Vec::new();
                            for &id in &faces {
                                let region = world.face(id);
                                match region.classify(probe) {
                                    Containment::Inside => inside.push(region.loops().count()),
                                    Containment::Outside => {}
                                    Containment::Boundary(..) => panic!("probe away from all rims"),
                                }
                            }
                            assert_eq!(inside, [count]);
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn the_strip_between_crossed_contacts_has_no_lane_on_the_old_rim() {
        // Two rounds of the rim circles of a cylinder. The same two imprints leave a middle band or
        // remove it, according to which way the replacement Lanes run on the two circles.
        let mut world = World::new();
        let face = cylinder_band(&mut world);
        let body = world.face(face).body().id();
        let edges = world.face(face).edges().map(|e| e.id()).collect();
        let radius = RING_SHARE * CYLINDER.1;
        let (traced, _) = traced_with_its_corners(&world, body, (edges, &[]), radius);
        let uses = &traced.rims;
        let mut boundary = std::collections::BTreeMap::new();
        let mut imprints = Vec::new();
        for (i, c) in traced.sheet.curves.iter().enumerate() {
            if let SheetCurveKind::Contact(f, pcurve) = &c.kind
                && *f == face
            {
                let edge = world.add_edge(c.curve.clone(), c.t0, c.t1, None, None, Some(c.tol), None);
                imprints.push(ImprintEdge {
                    edge,
                    pcurve: pcurve.clone(),
                });
                boundary.insert(edge, uses[i].boundary(&traced));
            }
        }
        assert_eq!(imprints.len(), 2);
        let pieces = world.imprint_face(face, &imprints);
        assert_eq!(pieces.len(), 3);
        let origin = pieces.iter().map(|&f| (f, face)).collect();
        let middle = pieces
            .iter()
            .copied()
            .find(|&f| world.face(f).edges().all(|e| boundary.contains_key(&e.id())))
            .expect("between the two imprints");
        let apart = super::strips(&world, &traced, &origin, &boundary, &[]);
        let numbers: std::collections::BTreeSet<usize> = apart.of_strip.values().copied().collect();
        assert_eq!(
            (apart.of_strip.len(), numbers.len()),
            (2, 2),
            "two regions of one strip each"
        );
        assert!(!apart.of_strip.contains_key(&middle));
        assert!(apart.inner.is_empty());
        for rim in boundary.values_mut() {
            rim.replacement = rim.replacement.map(Direction::reversed);
        }
        let crossed = super::strips(&world, &traced, &origin, &boundary, &[]);
        assert_eq!(crossed.of_strip.len(), pieces.len());
        assert!(crossed.of_strip.contains_key(&middle));
    }

    #[test]
    fn a_ring_around_a_torus_bounds_nothing_with_a_rim_that_closes() {
        // The whole torus with a disc cut out of it: its rim closes in the parameter plane, and a ring around the tube
        // on the far side of the torus runs around a hole of genus one with it, bounding nothing.
        let mut world = World::new();
        let whole = torus_band(&mut world, TAU);
        let centre = Vec2::new(PI, PI);
        let frame = Frame2::new(centre, Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0));
        let disc = ring_of(&mut world, whole, PCurve::Circle2(Circle2::new(frame, SMALL_RING)), TAU);
        let lane = &disc.lanes[0];
        let pieces = world.imprint_face(
            whole,
            &[ImprintEdge {
                edge: lane.edge,
                pcurve: lane.pcurve.clone(),
            }],
        );
        let rest = pieces
            .into_iter()
            .find(|&f| world.face(f).classify(centre) == Containment::Outside)
            .expect("the torus without the disc");
        let rim = world.face(rest).lanes().next().expect("the rim of the disc").id();
        assert_eq!(world.lane(rim).r#loop().winding(), (0, 0));
        for forward in [true, false] {
            let ring = ring_at(&mut world, rest, 0, 0.0, forward);
            assert_eq!(rim_against_ring(&world, rim, &ring), None, "forward {forward}");
        }
    }
}
