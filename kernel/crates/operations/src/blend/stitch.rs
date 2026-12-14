//! Phase C of the blend in general: the sheet of phase B sewn into the body.
//!
//! The sheet becomes a body of its own, of kind sheet ([`SheetBody`]): its regions are faces with their own vertices
//! and edges, paired with the edges of the same curves on the side of the body, and joined to the body after the
//! choice as the boolean joins its operands ([`crate::arrangement::join::join`]). The side of the body keeps an edge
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
//!   the strips found by reaching from the blended edges.
//! - **C5 Reroute:** every crossing face (a face with a lane on an edge whose other lane lies in a strip) gets the
//!   path along its cuts with the sheet (and along the continuations of its edges and the contact curves beyond it)
//!   between the anchors of each gap in its rim; the lost faces are the strips, the consumed faces and what hangs
//!   only on them. The cap edges on faces that are no supports are links of the paths of the faces that cap the
//!   blends, oriented as their cuts.
//! - **C6 Choice:** the face of every piece replaced by the faces of its regions, split by its cuts (before C5, which
//!   changes only faces of the body); a region at a free rim (or at a contact curve beyond its support that no face
//!   grew over) goes, a region in the wedge of another blend goes, at a cut with another piece outside a mitre inside
//!   a common support the region on the side of the edge of that piece goes, and from there every place of an edge
//!   asks for exactly two lanes that run against each other, counted over the edge and its counterpart. Two regions
//!   of one piece that both stay are one face across their cut, which bounds nothing there.
//! - **C7 Assembly:** the regions that go and the lost faces removed, the rest of the sheet joined to the body along
//!   the pairs and moved into it, the edges nobody uses removed, the tangential edges marked smooth.
//!
//! The faces of the pieces are split on a plan of their regions by chords and rings of cuts, not by imprinting the cuts
//! into them: the cuts of a piece may cross without a common vertex (on the
//! continuations of faces beyond their rims) or lie on each other (where an edge of the body lies on the blend), and
//! the split decides those by the order of its search, which imprinting a face, made for a net of cuts that meet only
//! at vertices, does not reproduce.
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

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::PI;
use std::sync::Arc;

use pm_errors::{Bug, BugKind};
use pm_face_algorithms::prelude::*;
use pm_face_algorithms::{Containment, Convexity, FaceExtent, settle_uncertain};
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{
    BranchEnds, BranchGuess, Contact, CurveSurfaceIntersection, CurveSurfacePoint, Hints, IntersectionBranch,
    IntersectionError, Origin, PointKind, SearchRegion, SurfaceIntersection,
};
use pm_geometry::{
    Carrier, Curve, CurveContinuation, CurveEval, Line2, PCurve, PCurveEval, Surface, SurfaceCurve, SurfaceEval, unroll,
};
use pm_naming::Name;
use pm_numerics::{
    Box2, Box3, Comparison, DisjointSets, LINEAR_RESOLUTION, MAX_LOCAL_TOL, MIN_FEATURE_FACTOR, MODEL_SPACING,
    Placement, Range, Vec2, Vec3, classify, compare_exact, compare_parameters, compare_with_tolerance,
    consecutive_stops, exceeds_local_tolerance, floored_tolerance, larger_exact, larger_tolerance, largest_tolerance,
    orient, part_bound, same_parameter, smaller_exact,
};
use pm_oriented_geometry::PlannedFace;
use pm_oriented_geometry::prelude::*;
use pm_topology::{
    BlendSide, BodyId, Direction, EdgeId, EdgeRef, FaceId, FaceRef, Facing, LaneId, LaneSpec, LoopSpec, VertexId, World,
};
use pm_trace::Module;

use super::sheet::{AcrossTheData, CornerOn, Sheet, SheetCurve, SheetCurveKind, inside};
use super::sheet_body::{Collapses, SheetBody};
use super::trace::{PieceEnd, PiecePlace, PieceRim, Traced, TracedPiece, in_strip, mitre_ends, of_opposite_convexity};
use super::{BlendCell, BlendError, BlendUnsupported, SewPartner, is_on_a_support_by};
use crate::OperationsWorld;
use crate::arrangement::join::join;
use crate::arrangement::{inconsistent, names_at};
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

/// True if the intersection `x` of a curve over `range` with `surface`, a blend surface, measured the curve lying on it
/// over the whole range: a section from its start to its end within the parameter resolution, decided against the
/// tolerance ([`Origin::Within`]), not known from the carriers of the curve ([`Origin::Constructed`], which the sewing
/// takes as any result). That was the failure `Unsupported` before the intersection fitted curves in the parameter
/// plane of a blend surface; the sewing reads it as it read that failure, until it takes the sections of its curves
/// on its pieces as results. A piece whose surface is analytic (a round that is a cylinder or a torus) always had its
/// sections, which the sewing takes as any result.
///
/// # Cost
/// O(sections).
fn lies_wholly_within(x: &CurveSurfaceIntersection, (t0, t1): (f64, f64), surface: &Surface) -> bool {
    matches!(surface, Surface::Blend(_))
        && x.sections
            .iter()
            .any(|s| matches!(s.origin, Origin::Within(_)) && same_parameter(s.t0, t0) && same_parameter(s.t1, t1))
}

impl SewCut {
    /// True if the intersection `x` of the cut with `surface` measured the cut lying on it over its whole range
    /// ([`lies_wholly_within`]).
    ///
    /// # Cost
    /// O(sections).
    fn lies_wholly_within(&self, x: &CurveSurfaceIntersection, surface: &Surface) -> bool {
        lies_wholly_within(x, (self.t0, self.t1), surface)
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
}

/// What the rerouting of the crossing faces (C5) reads.
#[derive(Clone, Copy)]
struct RerouteTables<'a> {
    /// What phase B traced.
    traced: &'a Traced,
    /// Per cut whether it lies beyond the contact curves of its piece ([`beyond_its_contacts`]).
    beyond_contacts: &'a [bool],
    /// Whether two pieces meet in a mitre beyond their contact curves ([`mitres_beyond_contacts`]).
    mitres_beyond: bool,
    /// The strips, ascending.
    strips: &'a [FaceId],
    /// The edges of the strips, before any of them goes.
    strip_edges: &'a BTreeSet<EdgeId>,
    /// The vertices of the points of the table.
    sheet_vertices: &'a BTreeSet<VertexId>,
    /// The edges of the curves of the sheet.
    sheet_edges: &'a BTreeSet<EdgeId>,
    /// The points of the table.
    points: &'a [SewPoint],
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
    /// Where the link continues an edge of the face (an edge that grows along it), the side of a blend that the lane
    /// of that edge in the face records ([`pm_topology::BlendSide`]): the lane of the face along the link is the growth
    /// of that lane, and a contact curve of a blend face grown along its continuation is one contact curve still.
    /// Empty for the other links.
    side: Option<BlendSide>,
}

/// A planned lane of a piece.
#[derive(Clone, Debug)]
pub(super) struct PlannedLane {
    pub(super) edge: EdgeId,
    pub(super) direction: Direction,
    pub(super) pcurve: PCurve,
}

impl PlannedLane {
    fn start(&self, world: &World) -> Option<VertexId> {
        let e = world.edge(self.edge);
        match self.direction {
            Direction::Along => e.start(),
            Direction::Against => e.end(),
        }
        .map(|v| v.id())
    }

    fn end(&self, world: &World) -> Option<VertexId> {
        let e = world.edge(self.edge);
        match self.direction {
            Direction::Along => e.end(),
            Direction::Against => e.start(),
        }
        .map(|v| v.id())
    }

    fn reversed(&self) -> PlannedLane {
        PlannedLane {
            direction: self.direction.reversed(),
            ..self.clone()
        }
    }

    pub(super) fn spec(&self) -> LaneSpec {
        LaneSpec {
            edge: self.edge,
            direction: self.direction,
            pcurve: self.pcurve.clone(),
        }
    }
}

/// A region of a piece: planned loops, the first the outer one.
#[derive(Clone, Debug)]
struct PlannedRegion {
    piece: usize,
    loops: Vec<Vec<PlannedLane>>,
}

impl PlannedRegion {
    /// The boundary specifications for the shared face algorithms and for committing the region to the topology.
    ///
    /// # Cost
    /// O(lanes), cloning their curves; one vector for the loops and one per loop for its lanes.
    fn loop_specs(&self) -> Vec<LoopSpec> {
        self.loops
            .iter()
            .map(|lanes| LoopSpec {
                lanes: lanes.iter().map(PlannedLane::spec).collect(),
            })
            .collect()
    }
}

/// A region of a piece: a face of the sheet once its piece is split at its cuts, with the lanes of its loops, the first
/// the outer one.
///
/// Invariant: `loops` are the loops of `face` as it was made; the face and its loops do not change from the split of
/// the pieces to the assembly (C5 changes faces of the body only). Established by [`split_at_cuts`].
#[derive(Clone, Debug)]
struct Region {
    piece: usize,
    face: FaceId,
    loops: Vec<Vec<PlannedLane>>,
}

/// What sewing a sheet into the body did, for the rounds that follow: the new faces and how the edges and faces of
/// the body before the sewing were split.
pub(super) struct Sewn {
    /// The new faces, in the order of the pieces.
    pub faces: Vec<FaceId>,
    /// Every split of an edge, in the order the splits happened ([`pieces_of`] follows them); an edge none of whose
    /// pieces is left was lost with a strip or in the wedge.
    pub splits: Vec<EdgePieces>,
    /// Per support the pieces its imprint split it into, the first with its ID; the strips among them are gone.
    pub supports: BTreeMap<FaceId, Vec<FaceId>>,
}

/// Sews the traced sheet into the body and returns the new faces, in the order of the pieces, with the splits of the
/// edges and supports.
///
/// The first step of C6, every cut an edge and every piece split at its cuts into regions (the faces of the sheet
/// body), runs before C5, and C6 chooses among the regions after it. C5 changes the world: a strip beside a path goes
/// at once, and the replaced lanes are removed, each edge left without lanes with them. After C5 the topology is read
/// once: a region whose edge has lost its counterpart in C5 borders nothing, like a free curve, and goes in C6. Which
/// cuts bound the lost faces (`spread_lost`) is whether a cut lies on a path of C5. Before C7 every created edge that
/// is a slit goes (the cross curve of a closed chain of one edge, which joins its piece to itself), with the edges at
/// its vertices merged. In C7 the shells are regrouped, and a result with more shells than the body had fails
/// ([`BlendError::SplitsBody`]).
///
/// # Preconditions
/// `traced` comes from phase B on this world, unchanged since; `names` has one name per piece.
///
/// # Errors
/// [`BlendError::ToleranceExceeded`] (C1, C3); [`BlendError::IntersectionFailed`] (C2);
/// [`BlendError::BelowMinimumSize`] (C3);
/// [`BlendError::Unclosed`], [`BlendError::ConsumesBody`] (C5); [`BlendError::NotManifold`],
/// [`BlendError::Breakthrough`] (C6); [`BlendError::SplitsBody`] (C7).
///
/// # Cost
/// C2 an imprint per support on a copy of the world for the faces that may grow, then one intersection of surfaces
/// per piece and face near it with an event (two where a cut of a face that does not grow leaves the narrow search;
/// for a support or a face on the surface of one, with its contact curves as known branches, only where an event lies
/// away from them) and per pair of pieces near each other, the rims against the faces, the supports included, and the
/// edges and curves of the sheet against the pieces; C3 O(n log n) in the points; C4 an imprint per support; C5
/// O(lanes) per crossing face and a search over its cuts; C6 O(regions + edges) for the choice.
pub(super) fn sew(world: &mut World, traced: &Traced, names: Vec<Name>) -> Result<Sewn, BlendError> {
    let sheet = &traced.sheet;
    // Two faces on one surface that a cap runs over as one are one face from here on: its loop passes their common
    // vertex twice until C5 reroutes it along the cap, past that vertex.
    for piece in &traced.pieces {
        for cap in piece.caps.iter().flatten() {
            if let Some(united) = cap.unites {
                world.unite_faces_at(united.keep, united.with, united.at);
            }
        }
    }
    let body = world.face(sheet.supports[0]).body().id();
    let shells = world.body(body).shells().count();
    // The rim of a sheet body before anything is split: its edges with one lane, which keep their one lane where no
    // blend reaches them.
    let sheet_rim: BTreeSet<EdgeId> = world
        .body(body)
        .edges()
        .filter(|e| e.data().lane_count() == 1)
        .map(|e| e.id())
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
    check_sheet(world, sheet);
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
    // The sheet as a body of its own, beside the curves among the edges of the body, a face per piece.
    let mut sheet_body = SheetBody::new(world, body, sheet, &curve_edges, &names);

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
    let events = rim_events(world, traced, (&on_supports, &passed), &curve_edges, &mut points)?;
    // The faces whose cuts are searched beyond them, within the reach of the piece: those that may grow up to the
    // sheet ([`growing_faces`]), as far as that is known before the cuts. The strips that decide it are those of C4,
    // found on a copy of the world imprinted with the curves of the sheet as C1 left them: the splits of C4 at the
    // points of C2 and C3 split edges, no region of a support, so the strips are the same faces, unless the groups of
    // C3 join the end of a contact curve to its support (below). The copy is a clone of the world, O(1); its imprint
    // takes later IDs of the family of the world, which enter no name or result. Where the trial closes no ring on a
    // support, every face beside a support may grow.
    let strip_barriers_now = strip_barriers(sheet, &curve_edges, &split_pieces, &events);
    let may_grow: BTreeSet<FaceId> = {
        let mut trial = world.clone();
        match imprint_supports(&mut trial, traced, &curve_edges, &split_pieces) {
            Ok(imprinted) => growing_faces(&trial, body, &imprinted, &strip_barriers_now),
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
                .map(|f| f.id())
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
        let region = piece.band();
        let traced_in = piece.traced_band();
        let reach = piece.reach;
        let own = piece.blended.surface.bounding_box(region);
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
        // The faces that touch the piece tangentially where it joins its neighbours in the chain: their supports,
        // which continue its own across the smooth edge at the joint. Not cut, like its own supports.
        let touching: BTreeSet<FaceId> = joined_supports(world, traced, i);
        // Edges of the body that pierce the piece: of faces it does not pass, away from the blended edges and from
        // the curves of its rim on edges of the body, each point inside the edge and inside the piece (the wall of a
        // pocket deeper than the blend). Not a point where a contact curve of the piece crosses the edge at the place
        // of a lane in a face on the surface of its support: the blend touches that surface there, and the corner of
        // the sheet where the curve crosses the edge is the event ([`at_its_contact`]).
        let mut pierced: Vec<(EdgeId, Vec3, usize)> = Vec::new();
        let blended: BTreeSet<EdgeId> = sheet.blended.iter().copied().collect();
        let on_rim: BTreeSet<EdgeId> = sheet.pieces[i]
            .loops
            .iter()
            .flatten()
            .filter(|u| matches!(sheet.curves[u.curve].kind, SheetCurveKind::OnEdge(_)))
            .map(|u| curve_edges[u.curve])
            .collect();
        let mut seen: BTreeSet<EdgeId> = BTreeSet::new();
        for &f in &body_faces {
            if passed[i].binary_search(&f).is_ok() || world.faces().try_get(f).is_none() {
                continue;
            }
            for l in world.face(f).lanes() {
                let e = l.edge();
                if blended.contains(&e.id())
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
            let grows = beside && may_grow.contains(&f);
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
                    // A rim lying on a face of a blend over its whole range fails as it failed when the intersection
                    // gave no section on a blend surface: the sewing has no hints for it yet.
                    if lies_wholly_within(&x, (c.t0, c.t1), face.surface()) {
                        return Err(fail(IntersectionError::Unsupported(c.curve.eval((c.t0 + c.t1) / 2.0))));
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
                            on_edge: Some((curve_edges[rim], p.t)),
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
                // event has no cut.
                let events = through.len() + touches.len();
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
                    || !beside
                    || !leaves_its_range(face, &x).map_err(|why| failed(piece.edge, SewPartner::Face(f), why))?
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
                let m = (branch.t0 + branch.t1) / 2.0;
                let (middle, tol) = (branch.curve.eval(m), branch.tolerance());
                if piece.locate(branch.pcurve_a.eval(m), middle, tol) != PiecePlace::Inside {
                    continue;
                }
                // So is a branch that meets a cap edge of this face and lies beside the face wherever it is not that
                // cap edge: the surface of the face continued past the turn of the cap.
                if is_its_cap_edges(&branch, face, &caps) {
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
                        IntersectionError::NotConverged(branch.curve.eval((branch.t0 + branch.t1) / 2.0)),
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
            settle_uncertain(&x, [None, Some(face)], tol, |k| used[k])
                .map_err(|why| failed(piece.edge, SewPartner::Face(f), why))?;
        }
    }
    let mut places = contact_crossings_of_cuts(traced, &cuts, &curve_edges, &mut points)?;
    let leaving: BTreeSet<usize> = places.iter().map(|p| p.cut).collect();
    places.extend(cut_pieces(
        world,
        traced,
        &events,
        &on_supports,
        &mut points,
        &mut cuts,
    )?);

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
    // Of a cut that crosses a contact curve of its piece the parts inside the piece stay.
    let mut cuts = split_cuts(cuts, &places, &groups, |k, piece| {
        !leaving.contains(&k) || !outside_its_piece(traced, piece)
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
    sheet_body.split(world, sheet, &curve_edges, &late_splits, &late);
    split_pieces.extend(late);
    // The pieces, the loops of their faces on the edges of the sheet.
    let regions: Vec<PlannedRegion> = (0..sheet.pieces.len())
        .map(|i| PlannedRegion {
            piece: i,
            loops: world
                .face(sheet_body.piece_face(i))
                .loops()
                .map(|l| {
                    l.lanes()
                        .map(|lane| PlannedLane {
                            edge: lane.edge().id(),
                            direction: lane.direction(),
                            pcurve: lane.pcurve().clone(),
                        })
                        .collect()
                })
                .collect(),
        })
        .collect();
    let wedged = wedged(
        world,
        traced,
        &events,
        &points,
        &curve_edges,
        &split_pieces,
        &edge_ranges,
    );
    let imprinted = imprint_supports(world, traced, &curve_edges, &split_pieces)?;
    // The faces that grow, for the judgment of the cuts: where the trial before the cuts closed, the same as there.
    let growing = growing_faces(
        world,
        body,
        &imprinted,
        &strip_barriers(sheet, &curve_edges, &split_pieces, &events),
    );
    let Imprinted {
        support_pieces,
        origin,
        links,
        strips,
    } = imprinted;
    // The pieces of the curves of the sheet in the wedge of another piece are no links: the face is rerouted across
    // them as across its strip.
    let mut links: Vec<Link> = links.into_iter().filter(|l| !wedged.contains(&l.edge)).collect();
    pm_trace::Trace::step(pm_trace::Module::Operations, "blend.C4", || {
        (
            format!("{} strips: {strips:?}", strips.len()),
            vec![
                pm_trace::Tagged::value("world", pm_analysis::TracedWorld::new(world.clone())),
                pm_trace::Tagged::value("strip", pm_analysis::TracedWorld::faces(world.clone(), strips.to_vec())),
            ],
        )
    });

    // The rims: the pieces of the curves of the sheet that are not in the wedge of another piece.
    let sheet_edges: BTreeSet<EdgeId> = curve_edges
        .iter()
        .flat_map(|&e| pieces_of(&split_pieces, e))
        .filter(|e| !wedged.contains(e))
        .collect();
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
    let crossing: Vec<FaceId> = world
        .body(body)
        .faces()
        .map(|f| f.id())
        .filter(|f| !lost.contains(f))
        .filter(|&f| {
            world.face(f).lanes().any(|l| {
                !sheet_edges.contains(&l.edge().id())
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
    let mitres_beyond = mitres_beyond_contacts(world, sheet, &cuts, &beyond_contacts, &edge_vertices, &support_pieces);
    let is_mitre_beyond = |c: &SewCut| match c.other {
        SewOther::Piece(j) => mitres_beyond.contains(&[c.piece.min(j), c.piece.max(j)]),
        SewOther::Face(_) => false,
    };
    let splits_piece: Vec<bool> = cuts
        .iter()
        .enumerate()
        .map(|(k, c)| {
            let between_pieces = matches!(c.other, SewOther::Piece(_));
            !beyond_faces[k] && !(between_pieces && beyond_contacts[k] && !is_mitre_beyond(c))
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
                let tol = cut_tolerance(cut)?;
                let edge = world.add_edge(curve.clone(), cut.t0, cut.t1, ends[0], ends[1], Some(tol), None);
                cut.edge = Some(edge);
                if splits_piece[k] {
                    cut.own = Some(sheet_body.add_cut(world, geometry, ends, tol, Some(edge)));
                }
            }
            SewOther::Piece(_) if splits_piece[k] => {
                let tol = cut_tolerance(cut)?;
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
        regions,
        (&mut cuts, &splits_piece),
        &is_mitre_beyond,
        &support_pieces,
        &names,
    )?;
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
            face: origin.get(&link.face).copied().unwrap_or(link.face),
            edge: link.edge,
            pcurve: link.pcurve,
            side: None,
            piece: None,
        });
    }
    let tables = RerouteTables {
        traced,
        beyond_contacts: &beyond_contacts,
        strips: &strips,
        strip_edges: &strip_edges,
        sheet_vertices: &sheet_vertices,
        sheet_edges: &sheet_edges,
        points: &points,
        links: &links,
        origin: &origin,
        edge_ranges: &edge_ranges,
        rim_links: &rim_edge_ids,
        under_links: &under_links,
        rim_anchors: &rim_anchors,
        mitres_beyond: !mitres_beyond.is_empty(),
    };
    // A face of C5 that does not close is named as the body has it: a piece of a support split off in C4 exists only in
    // the world of the sewing, which the caller of the blend does not see, so the failure names the support.
    let of_the_body = |error: BlendError| match error {
        BlendError::Unclosed(f) => BlendError::Unclosed(origin.get(&f).copied().unwrap_or(f)),
        other => other,
    };
    // A rerouted face gives up the edges of its gap, and a face beyond them that the sheet cuts loses them too, though
    // none of its lanes borders a strip: a face with a cut of C2, or with a cap edge, its cut known from phase B (the
    // middle face of a cap over three faces, which meets the strips in the vertex at the end of the chain only).
    // Faces without a cut stay with [`spread_lost`], which takes them whole.
    let mut passed: BTreeSet<EdgeId> = BTreeSet::new();
    let mut next = crossing.clone();
    while !next.is_empty() {
        for c in next {
            match reroute(world, c, &tables, &cuts, &mut on_paths, &mut passed).map_err(of_the_body)? {
                true => {
                    rerouted.insert(c);
                }
                false => {
                    lost.insert(c);
                }
            }
        }
        next = world
            .body(body)
            .faces()
            .filter(|f| {
                !lost.contains(&f.id())
                    && !rerouted.contains(&f.id())
                    && f.lanes().any(|l| passed.contains(&l.edge().id()))
                    && (cuts.iter().any(|cut| cut.other == SewOther::Face(f.id()))
                        || links.iter().any(|link| {
                            link.piece.is_some() && link.face == origin.get(&f.id()).copied().unwrap_or(f.id())
                        }))
            })
            .map(|f| f.id())
            .collect();
    }
    let mut lost = spread_lost(world, lost, &strip_edges, &sheet_edges, &on_paths, &rerouted).map_err(of_the_body)?;
    lost.extend(cavities_in_spandrels(world, traced, body, &cuts));
    // A blend that loses every face of the body fails once the lost faces are known, with the edge of its first piece,
    // unless the regions close by themselves: where the contact curves lie on each other on every support, the regions
    // sewn to each other along them are the whole result (a tube or a ball).
    let consumed = world.body(body).faces().all(|f| lost.contains(&f.id()));
    // No region with a rim to sew: a ball that touches every support in a pole has nothing to bound (the rim of a lens
    // rounded with its inscribed ball).
    if consumed && all_regions.iter().all(|r| r.loops.is_empty()) {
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
    // C6, step 2: the regions chosen, with the topology read anew after C5. The rims that border nothing: the free
    // curves, the pieces of contact curves beyond their supports and the cap edges that no face grew over in C5, and
    // every edge of a region that C5 removed.
    let mut free_edges: BTreeSet<EdgeId> = all_regions
        .iter()
        .flat_map(|r| r.loops.iter().flatten().map(|l| sheet_body.key(l.edge)))
        .filter(|&e| world.edges().try_get(e).is_none())
        .collect();
    for (i, c) in sheet.curves.iter().enumerate() {
        let free = matches!(c.kind, SheetCurveKind::Free);
        if free || matches!(c.kind, SheetCurveKind::Off(..) | SheetCurveKind::Cap(..)) {
            free_edges.extend(pieces_of(&split_pieces, curve_edges[i]).into_iter().filter(|&e| {
                free || world.edges().try_get(e).is_none()
                    || !world.edge(e).lanes().any(|l| !lost.contains(&l.face().id()))
            }));
        }
    }

    let chosen = choose(
        world,
        body,
        traced,
        &all_regions,
        &lost,
        &cuts,
        &free_edges,
        &sheet_rim,
        &edge_ranges,
        &|e| sheet_body.key(e),
    );
    let chosen = if consumed {
        let first = traced.pieces.first().expect("a blend with strips has pieces");
        match chosen {
            Ok(c) if c.iter().any(|&stays| stays) => Ok(c),
            _ => return Err(BlendError::ConsumesBody(first.edge)),
        }
    } else {
        chosen
    };
    let stays = chosen.as_deref().ok();
    if let Some(f) = broken_into(world, traced, (&all_regions, stays), (&lost, &on_paths), &cuts, &|e| {
        sheet_body.key(e)
    }) {
        return Err(BlendError::Breakthrough(f));
    }
    let chosen = chosen?;
    check_lost(world, traced, &lost, &strips);
    pm_trace::Trace::step(pm_trace::Module::Operations, "blend.C6", || {
        let mut values: Vec<std::sync::Arc<dyn pm_trace::TraceValue>> = Vec::new();
        for (k, r) in all_regions.iter().enumerate() {
            for l in r.loops.iter().flatten() {
                if let Some(e) = world.edges().try_get(l.edge) {
                    values.push(pm_trace::Tagged::value(
                        if chosen[k] { "region.kept" } else { "region.dropped" },
                        pm_geometric_algorithms::TracedCurve::new(e.curve().clone(), e.t0(), e.t1()),
                    ));
                }
            }
        }
        let kept = chosen.iter().filter(|&&c| c).count();
        (format!("{} regions, {kept} kept", all_regions.len()), values)
    });

    // C7: assembly. The regions that go and the lost faces removed, the rest of the sheet joined to the body along
    // the pairs, then its faces moved into the body.
    for (r, _) in all_regions.iter().zip(&chosen).filter(|&(_, &stays)| !stays) {
        world.remove_face(r.face);
    }
    for &f in &lost {
        if world.faces().try_get(f).is_some() {
            world.remove_face(f);
        }
    }
    let mut root: BTreeMap<FaceId, FaceId> = origin.clone();
    root.extend(all_regions.iter().map(|r| (r.face, r.face)));
    let stamped = sheet_body.stamped(root, &group_vertex);
    let joined = join(world, &stamped);
    if !joined.apart.is_empty() {
        // The choice gave every place of the sheet exactly two lanes, so no pair holds more.
        inconsistent(
            joined.apart.iter().flat_map(|&[a, _]| names_at(world, a)).collect(),
            format!(
                "the pairs {:?} of the sewing hold more than two lanes after the choice",
                joined.apart
            ),
        );
    }
    let shell = world
        .body(body)
        .shells()
        .next()
        .expect("a body keeps its shells while its faces go")
        .id();
    sheet_body.dissolve(world, shell);
    let mut faces = Vec::new();
    // The rims of end faces a face of the body grew over: another face beyond such a rim may lie on the same plane.
    let mut flush_rims: Vec<EdgeId> = Vec::new();
    let mut grown: Vec<(FaceId, FaceId)> = Vec::new();
    for (r, _) in all_regions.iter().zip(&chosen).filter(|&(_, &stays)| stays) {
        // An end face over which a face of the body grows becomes part of that face, with its name.
        let grows = traced.end_face(r.piece).and_then(|end| {
            end.grows.into_iter().flatten().find(|&g| {
                world.faces().try_get(g).is_some()
                    && world
                        .face(r.face)
                        .lanes()
                        .any(|l| l.edge().lanes().any(|o| o.face().id() == g))
            })
        });
        match grows {
            Some(g) => {
                let name = world.face(g).name().clone();
                world.face_mut(r.face).set_name(name);
                grown.push((g, r.face));
                flush_rims.extend(world.face(r.face).edges().map(|e| e.id()));
            }
            None => faces.push((r.piece, r.face)),
        }
    }
    // After the last region: a merge removes the edges between the two faces, which another region may hold (the two
    // end faces of the blends that end at one vertex in one plane).
    for (g, face) in grown {
        world.merge_faces(g, face, Vec::new());
    }
    merge_regions_of_one_piece(world, &mut faces);
    let created: Vec<EdgeId> = curve_edges
        .iter()
        .copied()
        .chain(cuts.iter().filter_map(|c| c.edge))
        .collect();
    let mut removed: BTreeSet<EdgeId> = BTreeSet::new();
    for e in created.iter().flat_map(|&e| pieces_of(&split_pieces, e)) {
        if world.edges().try_get(e).is_some() && world.edge(e).lanes().count() == 0 && removed.insert(e) {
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
            SheetCurveKind::Contact(..) | SheetCurveKind::Off(..) if rim_of_a_chord(traced, i) => Some(false),
            SheetCurveKind::Cross if rim_of_a_chord(traced, i) => {
                for e in pieces_of(&split_pieces, curve_edges[i]) {
                    if world.edges().try_get(e).is_some() {
                        let edge = world.edge(e);
                        let tangent = edge.lanes().count() == 2
                            && matches!(edge.convexity((edge.t0() + edge.t1()) / 2.0), Convexity::Smooth);
                        world.edge_mut(e).set_smooth(tangent);
                    }
                }
                None
            }
            SheetCurveKind::Contact(..)
            | SheetCurveKind::Off(..)
            | SheetCurveKind::Cross
            | SheetCurveKind::RunOut(..) => Some(true),
            SheetCurveKind::Cap(..) => Some(false),
            SheetCurveKind::OnEdge(edge) if traced.pieces.iter().any(|piece| piece.rolls_on.contains(&Some(edge))) => {
                // A cliff edge constrains the contact point, not the tangent plane. Keeping a formerly smooth
                // edge may create a crease; its earlier smooth flag no longer describes the new pair of faces.
                Some(false)
            }
            _ => None,
        };
        if let Some(smooth) = smooth {
            for e in pieces_of(&split_pieces, curve_edges[i]) {
                if world.edges().try_get(e).is_some() {
                    world.edge_mut(e).set_smooth(smooth);
                }
            }
        }
    }
    record_contact_sides(world, traced, (&curve_edges, &split_pieces), &faces, &origin);
    // The continuations of edges merged back into the pieces of their edges.
    for (i, c) in sheet.curves.iter().enumerate() {
        let SheetCurveKind::Extension(x) = c.kind else {
            continue;
        };
        if let [extension] = pieces_of(&split_pieces, curve_edges[i])[..]
            && world.edges().try_get(extension).is_some()
        {
            let owner = extension_owner(traced, i);
            merge_extension(world, x, &split_pieces, extension, (c.t0, c.t1), c.beyond_data.as_ref())
                .map_err(|why| failed(traced.pieces[owner].edge, SewPartner::Edge(x), why))?;
        }
    }
    // An edge the sewing created with one face on both sides in one loop is a slit, which separates nothing and which
    // no result keeps, as after a boolean: the cross curve of a piece joined to itself, where a closed chain of one
    // edge goes on into itself at its vertex. It goes, and the edges left alone or two at its vertices are merged:
    // the contact edges it joined, closed there, are rings where they close over one period of their curve.
    let created: Vec<EdgeId> = created.iter().flat_map(|&e| pieces_of(&split_pieces, e)).collect();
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
    faces.sort_by_key(|&(piece, f)| (piece, f));
    pm_trace::Trace::step(pm_trace::Module::Operations, "blend.C7", || {
        (
            format!("{} new faces", faces.len()),
            vec![pm_trace::Tagged::value(
                "world",
                pm_analysis::TracedWorld::new(world.clone()),
            )],
        )
    });
    Ok(Sewn {
        faces: faces.into_iter().map(|(_, f)| f).collect(),
        splits: split_pieces,
        supports: support_pieces,
    })
}

/// Records on every lane of a blend face along one of its contact curves the side of the blend on which the support of
/// that curve lies ([`SheetPiece::contacts`], [`pm_topology::BlendSide`]), where the face across the lane comes from
/// that support (`origin`, the support of every piece of a support): along the curve where it lies on the support, and
/// along its piece off the support where the support grew over it at a mitre. Where another face lies across (another
/// blend whose contact curve coincides with it, the face between them gone, or a face beyond an edge the curve runs
/// on), the lane borders no support and records nothing. `faces` are the faces of the sheet with their pieces,
/// `curve_edges` the edges of the curves of the sheet, `split_pieces` every split of an edge so far.
///
/// # Cost
/// Per contact curve of a kept face the pieces of its edge, O(log faces) each.
fn record_contact_sides(
    world: &mut World,
    traced: &Traced,
    (curve_edges, split_pieces): (&[EdgeId], &[EdgePieces]),
    faces: &[(usize, FaceId)],
    origin: &BTreeMap<FaceId, FaceId>,
) {
    let sheet = &traced.sheet;
    for &(p, face) in faces {
        for &(c, side) in &sheet.pieces[p].contacts {
            let (SheetCurveKind::Contact(support, _) | SheetCurveKind::Off(support, _)) = sheet.curves[c].kind else {
                continue;
            };
            for e in pieces_of(split_pieces, curve_edges[c]) {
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
struct Imprinted {
    /// Per support the pieces its imprint split it into, the first with its ID.
    support_pieces: BTreeMap<FaceId, Vec<FaceId>>,
    /// The support every piece of a support comes from.
    origin: BTreeMap<FaceId, FaceId>,
    /// The links of the paths of C5 that the continuations of edges and the contact curves beyond their supports give,
    /// every piece of their edges, also those in the wedge of another piece.
    links: Vec<Link>,
    /// The strips, ascending.
    strips: Vec<FaceId>,
}

/// C4 after the splits: every support imprinted with its contact curves and the continuations of edges that bound its
/// strip, the links of the paths of C5 those curves give, and the strips found by reaching from the blended edges
/// ([`strips`]). `curve_edges` are the edges of the curves of the sheet, `split_pieces` every split of an edge so far.
///
/// # Errors
/// [`BlendError::IntersectionFailed`] if a continuation of an edge has no curve on a face of that edge;
/// [`BlendError::Unsupported`] for a contact curve along an edge of its support that ends beside it;
/// [`BlendError::Unclosed`] if the imprint of a support closes no ring.
///
/// # Cost
/// An imprint per support, a curve on a face per lane of a continued edge, and the search for the strips.
fn imprint_supports(
    world: &mut World,
    traced: &Traced,
    curve_edges: &[EdgeId],
    split_pieces: &[EdgePieces],
) -> Result<Imprinted, BlendError> {
    let sheet = &traced.sheet;
    let mut imprints: BTreeMap<FaceId, Vec<ImprintEdge>> = BTreeMap::new();
    // The contact edges with the piece whose contact curve they are; the rims of an end face on the supports belong
    // to the piece it closes, whose strips they end.
    let mut owner: BTreeMap<usize, usize> = BTreeMap::new();
    for (p, piece) in sheet.pieces.iter().enumerate() {
        let Some(blend) = traced.blend_of(p) else {
            continue;
        };
        for u in piece.loops.iter().flatten() {
            owner.entry(u.curve).or_insert(blend);
        }
    }
    for corner in traced.corners.iter().filter(|c| c.inherited.is_some()) {
        let piece = *corner.pieces.last().expect("the corner's own piece follows its blends");
        for u in sheet.pieces[piece].loops.iter().flatten() {
            owner.entry(u.curve).or_insert(corner.pieces[0]);
        }
    }
    let mut contact_edges: BTreeMap<EdgeId, usize> = BTreeMap::new();
    // A contact curve that two blends share (a full round) is not imprinted: its support lies whole in the strips of
    // both and goes whole, and the curve stays an edge between the two blends alone.
    let mut uses = vec![0usize; sheet.curves.len()];
    for u in sheet.pieces.iter().flat_map(|p| p.loops.iter().flatten()) {
        uses[u.curve] += 1;
    }
    let mut whole: BTreeSet<FaceId> = BTreeSet::new();
    for (i, c) in sheet.curves.iter().enumerate() {
        if let SheetCurveKind::Contact(face, pcurve)
        | SheetCurveKind::EndOn(face, pcurve)
        | SheetCurveKind::RunOut(face, pcurve) = &c.kind
        {
            for piece in pieces_of(split_pieces, curve_edges[i]) {
                contact_edges.insert(piece, owner[&i]);
                if uses[i] > 1 {
                    whole.insert(*face);
                    continue;
                }
                imprints.entry(*face).or_default().push(ImprintEdge {
                    edge: piece,
                    pcurve: pcurve.clone(),
                });
            }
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
        let ends = [c.start, c.end].map(|k| k.expect("a continuation ends at its vertex and at its point"));
        let ends_at = |d: &super::sheet::SheetCurve| ends.iter().any(|k| [d.start, d.end].contains(&Some(*k)));
        let x = world.edge(e);
        if traced.inner.iter().any(|(_, k)| ends.contains(k)) {
            let owner = extension_owner(traced, i);
            for (k, l) in x.lanes().enumerate() {
                let pcurve = c
                    .continued_lane(&sheet.corners, l.face().surface(), (l.pcurve(), k))
                    .map_err(|why| failed(traced.pieces[owner].edge, SewPartner::Edge(e), why))?;
                for piece in pieces_of(split_pieces, curve_edges[i]) {
                    links.push(Link {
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
        // The curves of the lanes of the edge on both faces, continued over the range of the continuation.
        let lane_on = |f: FaceId| -> Result<Option<PCurve>, BlendError> {
            let Some((k, l)) = x.lanes().enumerate().find(|(_, l)| l.face().id() == f) else {
                return Ok(None);
            };
            c.continued_lane(&sheet.corners, l.face().surface(), (l.pcurve(), k))
                .map(Some)
                .map_err(|why| failed(traced.pieces[owner[&contact]].edge, SewPartner::Edge(e), why))
        };
        let Some(on_support) = lane_on(support)? else {
            continue;
        };
        let Some(beyond) = x.faces().map(|f| f.id()).find(|&f| f != support) else {
            continue;
        };
        let on_beyond = lane_on(beyond)?.expect("the face of a lane of the edge");
        let side = x.lane_in(beyond).and_then(|l| l.blend_side());
        for piece in pieces_of(split_pieces, curve_edges[i]) {
            contact_edges.insert(piece, owner[&contact]);
            imprints.entry(support).or_default().push(ImprintEdge {
                edge: piece,
                pcurve: on_support.clone(),
            });
            links.push(Link {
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
        for piece in pieces_of(split_pieces, curve_edges[i]) {
            contact_edges.insert(piece, owner[&contact]);
            imprints.entry(*onto).or_default().push(ImprintEdge {
                edge: piece,
                pcurve: on_onto.clone(),
            });
            links.push(Link {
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
            for edge in pieces_of(split_pieces, curve_edges[i]) {
                links.push(Link {
                    face: *face,
                    edge,
                    pcurve: pcurve.clone(),
                    piece: None,
                    side: None,
                });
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
            for piece in pieces_of(split_pieces, curve_edges[i]) {
                contact_edges.insert(piece, owner[&i]);
                imprints.entry(*face).or_default().push(ImprintEdge {
                    edge: piece,
                    pcurve: pcurve.clone(),
                });
            }
            continue;
        }
        if let SheetCurveKind::Off(face, pcurve) | SheetCurveKind::Cap(face, pcurve) = &c.kind {
            let piece = matches!(c.kind, SheetCurveKind::Cap(..)).then(|| owner[&i]);
            for edge in pieces_of(split_pieces, curve_edges[i]) {
                links.push(Link {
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
                        let own = contact_edges.get(&i.edge).copied();
                        traced
                            .pieces
                            .iter()
                            .enumerate()
                            .any(|(j, piece)| Some(j) != own && in_strip(world, piece, face, p))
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
                .map_err(|NoRing(piece)| BlendError::Unclosed(piece))?,
            None => vec![face],
        };
        support_pieces.insert(face, pieces);
    }
    // The support every piece of a support comes from.
    let origin: BTreeMap<FaceId, FaceId> = support_pieces
        .iter()
        .flat_map(|(&s, pieces)| pieces.iter().map(move |&f| (f, s)))
        .collect();
    let strips = self::strips(world, traced, &support_pieces, &origin, &contact_edges, split_pieces);
    Ok(Imprinted {
        support_pieces,
        origin,
        links,
        strips,
    })
}

/// The edges across which a strip bounds no face that grows ([`growing_faces`]): every piece of the edges of the curves
/// of the sheet (`curve_edges`, split as `split_pieces` says), but those of a curve on an edge of the body that meets
/// another piece (an event of `events`, [`rim_events`]).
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
    curve_edges: &[EdgeId],
    split_pieces: &[EdgePieces],
    events: &BTreeMap<(usize, usize), Vec<usize>>,
) -> BTreeSet<EdgeId> {
    let met: BTreeSet<usize> = events.keys().map(|&(_, k)| k).collect();
    sheet
        .curves
        .iter()
        .enumerate()
        .filter(|(k, c)| !(matches!(c.kind, SheetCurveKind::OnEdge(_)) && met.contains(k)))
        .flat_map(|(k, _)| pieces_of(split_pieces, curve_edges[k]))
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
fn growing_faces(world: &World, body: BodyId, imprinted: &Imprinted, barriers: &BTreeSet<EdgeId>) -> BTreeSet<FaceId> {
    let is_strip = |f: FaceId| imprinted.strips.binary_search(&f).is_ok();
    world
        .body(body)
        .faces()
        .filter(|f| !is_strip(f.id()))
        .filter(|f| {
            f.lanes().any(|l| {
                !barriers.contains(&l.edge().id())
                    && l.edge()
                        .lanes()
                        .any(|o| o.face().id() != f.id() && is_strip(o.face().id()))
            })
        })
        .map(|f| imprinted.origin.get(&f.id()).copied().unwrap_or(f.id()))
        .collect()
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
/// Where the piece does not end with the data the continuation starts from, or they cannot be joined (not proven
/// regular across the joint), the two stay apart.
///
/// # Preconditions
/// `beyond_data` is the extension of `x` the curve of `extension` comes from, if any.
///
/// # Errors
/// [`IntersectionError::NotConverged`] if the curve of a lane has to be fitted over the grown range and cannot.
///
/// # Cost
/// Across the data the joins of the three curves; otherwise per lane of the piece the continued curve of the lane.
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
    if world.vertex(v).edges().count() != 2 {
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
    if let Some(across) = beyond_data {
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
        let pcurves = joined.pcurves.to_vec();
        world.merge_edges_at_along(v, piece, far, joined.curve, pcurves, tol);
        return Ok(());
    }
    let curve = edge.curve().clone();
    let mut pcurves = Vec::with_capacity(edge.lanes().count());
    for lane in edge.lanes() {
        let (pcurve, deviation) = curve.continued_pcurve(lane.face().surface(), lane.pcurve(), grown, held, tol)?;
        tol = larger_tolerance(tol, deviation);
        pcurves.push(pcurve);
    }
    world.merge_edges_at(v, piece, far, pcurves, tol);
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
        if sheet.blended.contains(&edge.id()) {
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

/// The blend a failure about the continuation of an edge, the curve `curve` of the sheet, names: the piece whose loop
/// holds the curve, where one does, else the first piece of the sheet (a continuation bounds no piece, it ends on one).
fn extension_owner(traced: &Traced, curve: usize) -> usize {
    traced
        .sheet
        .pieces
        .iter()
        .position(|p| p.loops.iter().flatten().any(|u| u.curve == curve))
        .and_then(|p| traced.blend_of(p))
        .unwrap_or(0)
}

/// Whether the curve `c` of the sheet lies on the rim of a piece whose cross section crosses its supports
/// ([`pm_geometry::Blended::contacts_tangential`]). A chain has one kind of section, and a curve lies on the pieces of
/// one chain or on a corner of them.
///
/// # Cost
/// O(uses of the sheet) for a round with such a piece; O(pieces) otherwise.
fn rim_of_a_chord(traced: &Traced, c: usize) -> bool {
    traced.pieces.iter().any(|p| !p.blended.contacts_tangential())
        && traced
            .sheet
            .pieces
            .iter()
            .enumerate()
            .take(traced.pieces.len())
            .any(|(p, piece)| {
                !traced.pieces[p].blended.contacts_tangential() && piece.loops.iter().flatten().any(|u| u.curve == c)
            })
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

/// The piece of the (split) edge `edge` between the vertices `start` and `end`, in either direction; of the two pieces
/// of a ring split at these two vertices, the one nearer to `near`, a point of the curve that lies on it.
///
/// # Cost
/// O(pieces); a projection per piece between the vertices if there is more than one.
fn piece_between(
    world: &World,
    splits: &[EdgePieces],
    edge: EdgeId,
    (start, end): (Option<VertexId>, Option<VertexId>),
    near: Vec3,
) -> Option<EdgeId> {
    pieces_of(splits, edge)
        .into_iter()
        .filter(|&e| {
            let x = world.edge(e);
            let (s, t) = (x.start().map(|v| v.id()), x.end().map(|v| v.id()));
            (s == start && t == end) || (s == end && t == start)
        })
        .min_by(|&p, &q| {
            let off = |e: EdgeId| world.edge(e).project(near).1;
            compare_exact(
                off(p),
                off(q),
                "the pieces between the vertices of a split ring: the curve lies on one, the other is far off",
            )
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
/// it there) and those that lie on the faces `passed[i]` the piece passes ([`SheetCurveKind::lies_on_any`]). Every
/// point inside the curve and inside the piece becomes a point of the table on the edge of the curve, but where the
/// curve lies on a face on the surface of a support of the piece (`on_supports[i]`, with the sides whose supports'
/// surfaces it lies on) and the point lies where the blend touches that surface along a contact curve, at the place of
/// the curve there ([`at_its_contact`]): a contact curve on a support of the piece meets the piece where it crosses the
/// contact curve of the piece there, a corner from B6; an edge of a support, or its continuation beyond its vertex,
/// meets it where it crosses that contact curve, a corner from B2 or the end of the continuation. The points per
/// (piece, curve), each question asked once: the hints of the cuts of the piece with the faces on whose surfaces the
/// curves lie (stage 1) and with the pieces of the curves (stage 3).
///
/// # Errors
/// [`BlendError::IntersectionFailed`].
///
/// # Cost
/// One intersection of a curve and a surface per piece and curve whose boxes meet; per point of a curve on the surface
/// of a support a projection onto each contact curve of the piece on it.
fn rim_events(
    world: &World,
    traced: &Traced,
    (on_supports, passed): (&[OnSupports], &[Vec<FaceId>]),
    curve_edges: &[EdgeId],
    points: &mut Vec<SewPoint>,
) -> Result<BTreeMap<(usize, usize), Vec<usize>>, BlendError> {
    let sheet = &traced.sheet;
    let blends = traced.pieces.len();
    // The blends whose pieces (theirs or their end faces) the curve bounds, and the cross curves of every blend.
    let mut owners: Vec<BTreeSet<usize>> = vec![BTreeSet::new(); sheet.curves.len()];
    let mut crosses: Vec<BTreeSet<usize>> = vec![BTreeSet::new(); blends];
    for (p, piece) in sheet.pieces.iter().enumerate() {
        let Some(blend) = traced.blend_of(p) else {
            continue;
        };
        for u in piece.loops.iter().flatten() {
            owners[u.curve].insert(blend);
            if p < blends && matches!(sheet.curves[u.curve].kind, SheetCurveKind::Cross) {
                crosses[p].insert(u.curve);
            }
        }
    }
    let mut events: BTreeMap<(usize, usize), Vec<usize>> = BTreeMap::new();
    for (i, piece) in traced.pieces.iter().enumerate() {
        let region = piece.band();
        let own = piece.blended.surface.bounding_box(region);
        for (k, c) in sheet.curves.iter().enumerate() {
            let joined = owners[k]
                .iter()
                .any(|&j| j == i || !crosses[j].is_disjoint(&crosses[i]));
            if joined
                || c.kind.lies_on_any(world, &passed[i])
                || !c.curve.bounding_box(c.t0, c.t1).expanded(c.tol).intersects(&own)
            {
                continue;
            }
            let fail = |why| {
                let j = *owners[k].first().expect("every curve of the sheet bounds a piece");
                failed(
                    piece.edge,
                    SewPartner::Sheet(BlendCell::Blend(traced.pieces[j].edge)),
                    why,
                )
            };
            let x = c
                .curve
                .intersect_surface(&piece.blended.surface, c.t0, c.t1, region, c.tol)
                .map_err(fail)?;
            // Whether the point of the curve at `t` lies where the blend touches the surface of a face the curve lies on
            // along a contact curve, at the place of the curve there.
            let touch = |t: f64, x: Vec3| {
                c.kind.faces_on(world).any(|(g, on)| {
                    on_supports[i].get(&g).is_some_and(|&sides| {
                        let at = on.map(|pcurve| pcurve.eval(t));
                        at_its_contact(world, piece, (g, sides), (x, at.as_slice()), c.tol)
                    })
                })
            };
            // A curve of the sheet lying on the piece over its whole range lies along a contact curve of the piece
            // where it lies on the surface of that support, the touch, and has no event (the contact curve of a
            // neighbour at a mitre on their common support). Any other fails as it failed when the intersection gave
            // no section on a blend surface: the sewing has no events for it yet.
            if lies_wholly_within(&x, (c.t0, c.t1), &piece.blended.surface) {
                let middle = (c.t0 + c.t1) / 2.0;
                if touch(middle, c.curve.eval(middle)) {
                    continue;
                }
                return Err(fail(IntersectionError::Unsupported(c.curve.eval(middle))));
            }
            for p in x.points {
                let place = piece.locate(p.uv, p.position, c.tol);
                if place != PiecePlace::Outside && !touch(p.t, p.position) {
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
    curve_edges: &[EdgeId],
    split_pieces: &[EdgePieces],
    edge_ranges: &[(f64, f64)],
) -> BTreeSet<EdgeId> {
    let sheet = &traced.sheet;
    let mut out = BTreeSet::new();
    for (&(i, k), found) in events {
        let c = &sheet.curves[k];
        // The ends of the range of the piece of the curve at vertices where the chain of piece i ends too, with the
        // parameter there.
        let mitre_ends: Vec<(usize, f64)> = if matches!(c.kind, SheetCurveKind::Contact(..) | SheetCurveKind::Off(..)) {
            sheet.pieces[..traced.pieces.len()]
                .iter()
                .enumerate()
                .filter(|(j, p)| *j != i && p.loops.iter().flatten().any(|u| u.curve == k))
                .flat_map(|(j, _)| {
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
            // Beyond the contact curves of piece i it has no wedge ([`in_another_wedge`]).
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
            let next = pieces_of(split_pieces, curve_edges[k]).into_iter().find(|&e| {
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
    events: &BTreeMap<(usize, usize), Vec<usize>>,
    on_supports: &[OnSupports],
    points: &mut Vec<SewPoint>,
    cuts: &mut Vec<SewCut>,
) -> Result<Vec<CutPlace>, BlendError> {
    let sheet = &traced.sheet;
    let curves_of = |i: usize| -> BTreeSet<usize> { sheet.pieces[i].loops.iter().flatten().map(|u| u.curve).collect() };
    let mut places: Vec<CutPlace> = Vec::new();
    let face_cuts = cuts.len();
    for i in 0..traced.pieces.len() {
        for j in i + 1..traced.pieces.len() {
            let (a, b) = (&traced.pieces[i], &traced.pieces[j]);
            let (ri, rj) = (a.band(), b.band());
            let (si, sj) = (a.blended.surface.bounding_box(ri), b.blended.surface.bounding_box(rj));
            if !si.intersects(&sj) {
                continue;
            }
            let (ci, cj) = (curves_of(i), curves_of(j));
            // Two pieces that end at their mitre share it as a curve of the sheet: that is their cut.
            if ci
                .intersection(&cj)
                .any(|&c| matches!(sheet.curves[c].kind, SheetCurveKind::Mitre))
            {
                continue;
            }
            if joined_closely(world, traced, i, j) {
                #[cfg(any(test, feature = "verify-special-cases"))]
                if verifies_special_cases() {
                    joined_pieces_share_no_cut(world, traced, events, points, (i, j), (&ci, &cj));
                    let regions = [(ri, si), (rj, sj)];
                    let with = (traced, on_supports);
                    joined_pieces_cross_no_face_cut(world, with, &cuts[..face_cuts], points, (i, j), regions);
                }
                continue;
            }
            let mut through = shared_points(sheet, events, points, (i, j), (&ci, &cj));
            // The crossings of stage 2: where a cut of one piece with a face of the body meets the other piece, the
            // cut of both pieces meets that face; both cuts are split there. Every crossing on the other piece or on
            // its rim is a point of the table and a place of the cut, also one at an end of the cut: C3 groups it with
            // that end where they lie within their tolerances (3·10⁻⁷ mm at the round of three edges at r = 7, where
            // the cut ends at an edge of the face that the other piece meets too), and a place in the group of an end
            // splits nothing ([`split_cuts`]).
            let regions = [(ri, si), (rj, sj)];
            for crossing in crossings_of_face_cuts(world, traced, on_supports, &cuts[..face_cuts], (i, j), regions)? {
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
            let Some(x) = cut_of_two_pieces(world, traced, (i, j), (&ci, &cj), &through, points)? else {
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
    }
    triple_points(traced, &cuts[face_cuts..], face_cuts, points, &mut places)?;
    Ok(places)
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
/// in the table: the ends of the curves of the sheet that bound both (`ci`, `cj` the curves of each), the corners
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
    (ci, cj): (&BTreeSet<usize>, &BTreeSet<usize>),
) -> Vec<(Vec3, usize)> {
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
    (ci, cj): (&BTreeSet<usize>, &BTreeSet<usize>),
    through: &[(Vec3, usize)],
    points: &[SewPoint],
) -> Result<Option<SurfaceIntersection>, BlendError> {
    let sheet = &traced.sheet;
    let (a, b) = (&traced.pieces[i], &traced.pieces[j]);
    // The cut over the tight bands of both ([`TracedPiece::tight_band`]), and no cut where the boxes of the tight bands
    // miss each other by more than twice the largest local tolerance. A cut stays only if the middle of its branch
    // lies inside both pieces, so inside both tight bands; a branch that reaches a rim ends at the bound of the region,
    // at the point of the table there where the table holds one.
    let (ti, tj) = (a.tight_band(), b.tight_band());
    let (bi, bj) = (a.blended.surface.bounding_box(ti), b.blended.surface.bounding_box(tj));
    if !bi.expanded(2.0 * MAX_LOCAL_TOL).intersects(&bj) {
        return Ok(None);
    }
    let search = SearchRegion {
        uv_a: ti,
        uv_b: tj,
        space: bi.union(&bj),
    };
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
        known: common_cross_sections(traced, i, j),
        touching,
        // The bands in parts along each piece: the search region is the box of each tight band, which holds
        // stretches of the blend beside the band where the band swings across it, and only a cut inside both
        // pieces stays (below).
        asked: [a.tight_band_parts(), b.tight_band_parts()],
    };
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

/// Whether the branch `branch` of a cut of the pieces `a` and `b` ([`cut_of_two_pieces`], a on the first surface)
/// lies inside both: its middle, within its tolerance ([`TracedPiece::locate`]).
///
/// # Cost
/// One evaluation of the branch and of its curves on both surfaces; two places on a piece.
fn lies_inside_both(branch: &IntersectionBranch, a: &TracedPiece, b: &TracedPiece) -> bool {
    let m = (branch.t0 + branch.t1) / 2.0;
    let (middle, tol) = (branch.curve.eval(m), branch.tolerance());
    a.locate(branch.pcurve_a.eval(m), middle, tol) == PiecePlace::Inside
        && b.locate(branch.pcurve_b.eval(m), middle, tol) == PiecePlace::Inside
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
    (ci, cj): (&BTreeSet<usize>, &BTreeSet<usize>),
) {
    let (a, b) = (&traced.pieces[i], &traced.pieces[j]);
    let through = shared_points(&traced.sheet, events, points, (i, j), (ci, cj));
    // Per cut how many of its branches lie inside both pieces, and how many it has; all of it unrecorded.
    let cut = pm_trace::Trace::unrecorded(|| {
        cut_of_two_pieces(world, traced, (i, j), (ci, cj), &through, points).map(|cut| {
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
    sheet_cuts: &[SewCut],
    first: usize,
    points: &mut Vec<SewPoint>,
    places: &mut Vec<CutPlace>,
) -> Result<(), BlendError> {
    // Per triple point the three pieces, its point in the table and the deviation of the cut that found it.
    let mut found: Vec<([usize; 3], usize, f64)> = Vec::new();
    for (k, cut) in sheet_cuts.iter().enumerate() {
        let SewOther::Piece(j) = cut.other else {
            continue;
        };
        let along = cut.curve.bounding_box(cut.t0, cut.t1);
        for (m, third) in traced.pieces.iter().enumerate() {
            if m == cut.piece || m == j {
                continue;
            }
            let region = third.band();
            if !along.intersects(&third.blended.surface.bounding_box(region)) {
                continue;
            }
            let x = match cut.curve.intersect_surface_knowing(
                &third.blended.surface,
                (cut.t0, cut.t1),
                region,
                cut.deviation,
                &cut.carriers(),
                &|| None,
            ) {
                // The cut lies on the third piece within the tolerance over its whole range: no place of its own.
                Ok(x) if cut.lies_wholly_within(&x, &third.blended.surface) => continue,
                Ok(x) => x,
                Err(why) => {
                    return Err(failed(
                        traced.pieces[cut.piece].edge,
                        SewPartner::Sheet(BlendCell::Blend(third.edge)),
                        why,
                    ));
                }
            };
            for p in x.points {
                if third.locate(p.uv, p.position, cut.deviation) != PiecePlace::Inside {
                    continue;
                }
                points.push(SewPoint {
                    position: p.position,
                    tol: cut.deviation,
                    vertex: None,
                    on_edge: None,
                    hint: true,
                });
                places.push(CutPlace {
                    cut: first + k,
                    t: p.t,
                    point: points.len() - 1,
                });
                found.push(([cut.piece, j, m], points.len() - 1, cut.deviation));
            }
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

/// The places where a cut of a piece with a face (`cuts`, every one of them so far) that leaves an end on a contact
/// curve of its piece outwards ([`leaves_its_piece_at_an_end`]) crosses a contact curve of its piece on a support
/// inside its range, away from its ends: there the cut crosses the rim of its piece, and [`split_cuts`] splits it
/// once C3 has grouped the points and drops what lies outside the piece. Each crossing is a point of the table on the
/// edge of the contact curve (of `curve_edges`), its tolerance the sum of those of the two curves.
///
/// Not covered: a cut that leaves the piece and enters it again between two ends inside it.
///
/// # Errors
/// [`BlendError::IntersectionFailed`] if an intersection of a contact curve with a cut fails.
///
/// # Cost
/// Per cut with a face the places of its ends on the piece and, at an end on a contact curve, the direction across
/// it; for a cut that leaves an end outwards one intersection of two curves per contact curve of its piece whose box
/// meets the cut.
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
                    .any(|&e| points[e].position.coincides(p.position, points[e].tol + tol));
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
/// - Of a cut split at its places, the pieces for which `stays(k, piece)` (k the index of the cut) is false go: the
///   parts of a cut that crosses a contact curve of its piece outside the piece ([`contact_crossings_of_cuts`]). The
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
    let mut out = Vec::with_capacity(cuts.len() + sorted.len());
    for (k, cut) in cuts.into_iter().enumerate() {
        let ends = cut.ends.map(|e| e.map(group));
        let mut inner: Vec<(f64, usize)> = Vec::new();
        for p in sorted.iter().filter(|p| p.cut == k) {
            let g = group(p.point);
            let at_end = ends.is_some_and(|e| e.contains(&g));
            if !at_end && inner.last().is_none_or(|&(_, q)| group(q) != g) {
                inner.push((p.t, p.point));
            }
        }
        if ends.is_none() && inner.len() > 1 && group(inner[0].1) == group(inner[inner.len() - 1].1) {
            inner.pop();
        }
        let pieces: Vec<SewCut> = if inner.is_empty() {
            vec![cut.clone()]
        } else {
            let period = cut.ends.is_none().then(|| {
                cut.curve
                    .period()
                    .expect("a closed branch of an intersection runs over one period of its curve")
            });
            if let Some([start, end]) = cut.ends {
                inner.insert(0, (cut.t0, start));
                inner.push((cut.t1, end));
            }
            consecutive_stops(&inner, period)
                .into_iter()
                .map(|[(t0, a), (t1, b)]| SewCut {
                    t0,
                    t1,
                    ends: Some([a, b]),
                    ..cut.clone()
                })
                .filter(|c| stays(k, c))
                .collect()
        };
        out.extend(pieces.into_iter().filter(|c| match c.ends {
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
        }));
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
fn joined_closely(world: &World, traced: &Traced, i: usize, j: usize) -> bool {
    let open = |p: usize| {
        traced.ends[p].iter().filter_map(|end| match end {
            PieceEnd::Open(v) => Some(*v),
            _ => None,
        })
    };
    if open(i).any(|v| open(j).any(|w| w == v)) {
        return false;
    }
    let crosses = |p: usize| traced.sheet.cross_curves(p);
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
        if !own.is_disjoint(&target) {
            return true;
        }
        for q in 0..traced.pieces.len() {
            if q != j
                && !seen.contains(&q)
                && !own.is_disjoint(&crosses(q))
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
fn common_cross_sections(traced: &Traced, i: usize, j: usize) -> Vec<IntersectionBranch> {
    let (a, b) = (&traced.pieces[i], &traced.pieces[j]);
    // The ends of a piece at a joint with the range of the circle there, half a turn on each side of its band.
    let sections = |p: usize, piece: &TracedPiece| -> Vec<(f64, (f64, f64))> {
        let (v0, v1) = piece.blended.contact_places();
        let middle = (v0 + v1) / 2.0;
        let ends = [piece.range.0, piece.range.1];
        traced.ends[p]
            .iter()
            .zip(ends)
            .filter(|(end, _)| matches!(end, PieceEnd::Joint(..)))
            .map(|(_, u)| (u, (middle - PI, middle + PI)))
            .collect()
    };
    // The cross sections of a piece at the balls of the joints of the other, where it holds them.
    let through = |piece: &TracedPiece, other: &[(f64, (f64, f64))], beside: &TracedPiece| -> Vec<(f64, (f64, f64))> {
        let (v0, v1) = piece.blended.contact_places();
        let middle = (v0 + v1) / 2.0;
        let (r0, r1) = piece.range;
        other
            .iter()
            .filter_map(|&(u, _)| {
                let centre = beside.blended.centre_at(u);
                let at = piece.blended.ball_through(centre, (r0 + r1) / 2.0).ok()?;
                let holds = (piece.is_ring() || inside(r0, r1, at))
                    && piece.blended.centre_at(at).coincides(centre, LINEAR_RESOLUTION);
                holds.then_some((at, (middle - PI, middle + PI)))
            })
            .collect()
    };
    let (own_a, own_b) = (sections(i, a), sections(j, b));
    let of_a: Vec<_> = own_a.iter().copied().chain(through(a, &own_b, b)).collect();
    let of_b: Vec<_> = own_b.iter().copied().chain(through(b, &own_a, a)).collect();
    // How far apart the cross circles of both may lie at a joint: the tolerance of the cross curves both share.
    let sheet = &traced.sheet;
    let within = largest_tolerance(
        sheet
            .cross_curves(i)
            .intersection(&sheet.cross_curves(j))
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

/// The strips: per run of pieces joined at their cross curves or at a mitre, the pieces of their supports reachable
/// from their blended edges without crossing a contact curve of the run and without entering a face that is not a
/// piece of one of their supports (`support_of`: the support of every piece of one). Ascending.
///
/// From a piece of one support to a piece of another the strip passes only a blended edge of the run or a smooth edge
/// (a change of support), never a sharp edge between two supports. From a piece of a support to another piece of it
/// the strip passes only where the edge between them lies at one place of their surface
/// ([`pm_topology::EdgeRef::lies_at_two_places`]). The barrier is the contact curves of the run, not of the chain or of
/// all pieces: a contact curve of another piece may run through a strip, and the strip continues beyond it.
fn strips(
    world: &World,
    traced: &Traced,
    support_pieces: &BTreeMap<FaceId, Vec<FaceId>>,
    support_of: &BTreeMap<FaceId, FaceId>,
    contact_edges: &BTreeMap<EdgeId, usize>,
    split_pieces: &[EdgePieces],
) -> Vec<FaceId> {
    let sheet = &traced.sheet;
    let mut runs = DisjointSets::new(traced.pieces.len());
    // Two pieces also share a contact curve (a full round, in whole or along a part): it is no edge of the support, so
    // their strips are one region there, and only the contact curves of both beside it close that. Two pieces that end
    // at their mitre bound their strips together as well: the contact curves of both end where they meet on the
    // common support, and on the other support of the smaller blend the cap edge of the larger one ends its strip.
    let mut shared_by: BTreeMap<usize, usize> = BTreeMap::new();
    for (p, piece) in sheet.pieces.iter().enumerate().take(traced.pieces.len()) {
        for u in piece.loops.iter().flatten() {
            if matches!(
                sheet.curves[u.curve].kind,
                SheetCurveKind::Cross | SheetCurveKind::Contact(..) | SheetCurveKind::Mitre
            ) {
                match shared_by.get(&u.curve) {
                    Some(&q) => runs.union(p, q),
                    None => {
                        shared_by.insert(u.curve, p);
                    }
                }
            }
        }
    }
    // The two blends of a mitre whose contact curves meet on a common support: beyond the meeting the contact curve
    // of each is no rim of the support (it is free there, see the segments of phase B), so their strips there are one
    // region, bounded by the contact curve of each up to the meeting, and only both together close it.
    for &[p, q] in &traced.mitres {
        runs.union(p, q);
    }
    // The blends at a corner face: their contact curves meet where the sphere touches their common faces and bound
    // the strips there together, the region of each face at the vertex between two of them.
    for corner in &traced.corners {
        for pair in corner.pieces.windows(2) {
            if pair[1] < traced.pieces.len() {
                runs.union(pair[0], pair[1]);
            }
        }
    }
    let run_of = runs.labels();
    let mut out = BTreeSet::new();
    for (run, members) in runs.groups().iter().enumerate() {
        let inherited: Vec<_> = traced
            .corners
            .iter()
            .filter(|c| members.contains(&c.pieces[0]))
            .filter_map(|c| c.inherited.as_ref())
            .collect();
        // The edges of blends without extent at the corners of the run, and with them their faces: the tip of a tooth
        // rounded all around lies in the strips though no blend left runs along an edge of it.
        let vanished: Vec<EdgeId> = traced
            .corners
            .iter()
            .filter(|c| members.contains(&c.pieces[0]))
            .flat_map(|c| c.vanished.iter().copied())
            .collect();
        let allowed: BTreeSet<FaceId> = members
            .iter()
            .flat_map(|&p| traced.pieces[p].supports)
            .chain(
                members
                    .iter()
                    .flat_map(|&p| traced.pieces[p].passed.iter().flatten().copied()),
            )
            .chain(inherited.iter().flat_map(|i| i.bordered()))
            .chain(vanished.iter().flat_map(|&e| world.edge(e).faces().map(|f| f.id())))
            .flat_map(|s| support_pieces.get(&s).cloned().unwrap_or_default())
            .filter(|&f| world.faces().try_get(f).is_some())
            .collect();
        let blended: BTreeSet<EdgeId> = members
            .iter()
            .map(|&p| traced.pieces[p].edge)
            .chain(inherited.iter().flat_map(|i| i.crossed()))
            .chain(vanished.iter().copied())
            .flat_map(|e| pieces_of(split_pieces, e))
            .collect();
        let mut stack: Vec<FaceId> = members
            .iter()
            .map(|&p| traced.pieces[p].edge)
            .chain(inherited.iter().flat_map(|i| i.edges.iter().copied()))
            .chain(vanished.iter().copied())
            .flat_map(|e| world.edge(e).faces().map(|f| f.id()))
            .collect();
        let mut seen: BTreeSet<FaceId> = BTreeSet::new();
        while let Some(f) = stack.pop() {
            if !allowed.contains(&f) || !seen.insert(f) {
                continue;
            }
            for l in world.face(f).lanes() {
                if contact_edges.get(&l.edge().id()).is_some_and(|&p| run_of[p] == run) {
                    continue;
                }
                let passes = l.edge().is_smooth() || blended.contains(&l.edge().id());
                for o in l.edge().lanes() {
                    let g = o.face().id();
                    let same_support = support_of.get(&g).is_some_and(|s| support_of.get(&f) == Some(s))
                        && !l.edge().lies_at_two_places();
                    if g != f && allowed.contains(&g) && !seen.contains(&g) && (passes || same_support) {
                        stack.push(g);
                    }
                }
            }
        }
        out.extend(seen);
    }
    out.into_iter().collect()
}

/// The pairs of pieces (the smaller index first) that meet in a mitre beyond the ends of their edges, where no contact
/// curve of either lies: their blended edges share a vertex of the body, and one of their cuts beyond their contacts
/// ends on the body. A wall thinner than the radius of the round of its rim holds no contact curve on its end face: the
/// rounds of a hexagonal bore of r = 10 in a wall 5.1 thick cross from each corner of the bore through the wall, and
/// each ends at that mitre (library part 00537991).
///
/// Both ends of the cut may also be where the piece leaves a face of the body, a cut of it on that face ending
/// there, without being corners of the sheet. Two edges opposite each other at a vertex of four, the sharp edge of a
/// block and the mitre between two bands of a chamfer of its rim: the round of the block edge has no contact curve above
/// the bands, the two rounds meet between the contact curves of the mitre on the bands, and each end of their cut is
/// where the round of the block edge leaves one band.
///
/// # Cost
/// O(cuts) with a comparison of the two or fewer ends of two edges per cut; per cut beyond the contacts between pieces
/// with a common vertex a walk over the cuts with a classification each.
fn mitres_beyond_contacts(
    world: &World,
    sheet: &Sheet,
    cuts: &[SewCut],
    beyond_contacts: &[bool],
    edge_vertices: &[Vec<VertexId>],
    support_pieces: &BTreeMap<FaceId, Vec<FaceId>>,
) -> BTreeSet<[usize; 2]> {
    let on_body = |e: usize| sheet.corners.get(e).is_some_and(|c| !matches!(c.on, CornerOn::Nothing));
    let leaves_a_face = |e: usize, piece: usize| {
        cuts.iter().any(|c| {
            c.piece == piece
                && matches!(c.other, SewOther::Face(_))
                && c.ends.is_some_and(|ends| ends.contains(&e))
                && !off_its_face(world, c, support_pieces)
        })
    };
    cuts.iter()
        .zip(beyond_contacts)
        .filter_map(|(c, &beyond)| {
            let SewOther::Piece(j) = c.other else {
                return None;
            };
            (beyond
                && edge_vertices[c.piece].iter().any(|v| edge_vertices[j].contains(v))
                && c.ends.is_some_and(|ends| {
                    ends.iter().any(|&e| on_body(e)) || ends.iter().all(|&e| leaves_a_face(e, c.piece))
                }))
            .then_some([c.piece.min(j), c.piece.max(j)])
        })
        .collect()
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
                let at = contact.curve.eval(u);
                let (s, _) = c.curve.project(at, c.t0, c.t1);
                classify(at.dist(c.curve.eval(s)), c.tol + contact.tolerance()) != Comparison::Greater
            }),
            SheetCurveKind::EndOn(..)
            | SheetCurveKind::Section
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
///
/// A cap edge is the cut of the piece with the face that caps it, from one turn of the cap to the next, and a curve of
/// the rim of the piece. Past a turn another face caps the piece, and the surface of this one bounds nothing there,
/// also where its continuation runs through the piece: at a turn on a concave edge of the body the surfaces of both
/// faces go on inside the material, below the cap edge of the other. The search hands the continuation over as a
/// part of the branch of the cap edge or as a branch of its own that begins at the turn.
///
/// # Preconditions
/// The curves of `caps` are cap edges on `face`; the second curve of `branch` lies on the surface of `face`.
///
/// # Cost
/// Three projections onto the branch per cap edge and one classification on the face per stretch beside them.
fn is_its_cap_edges(branch: &IntersectionBranch, face: FaceRef<'_>, caps: &[&SheetCurve]) -> bool {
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
        return false;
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
            return false;
        }
        from = larger_exact(
            from,
            end,
            "the end of what the cap edges cover so far, places on one branch",
        );
    }
    beside(from, branch.t1)
}

/// Whether `cut` lies wholly on the continuation of the surface of a face beyond that face, which stays as it is: a
/// face that does not grow up to the sheet (not in `growing`, [`growing_faces`]), whose boundary the cut does not
/// meet. Such a cut bounds nothing. It comes from the search for cuts, which reaches beyond every face that may grow
/// and follows every branch that meets a face as far as it runs. The pieces are not split at such a cut; its edge goes
/// with the other edges no lane uses in C7.
///
/// # Errors
/// [`BlendError::IntersectionFailed`] if the crossings with the boundary of the face fail.
///
/// # Cost
/// For a cut with a face that does not grow one classification and the crossings of the cut with its lanes.
fn lies_beyond_its_face(
    world: &World,
    traced: &Traced,
    cut: &SewCut,
    growing: &BTreeSet<FaceId>,
    support_pieces: &BTreeMap<FaceId, Vec<FaceId>>,
) -> Result<bool, BlendError> {
    let SewOther::Face(f) = cut.other else {
        return Ok(false);
    };
    if growing.contains(&f) {
        return Ok(false);
    }
    // A support of another blend is split by its imprint, into the pieces its cuts are asked of.
    let single = [f];
    let faces: &[FaceId] = support_pieces.get(&f).map_or(&single, Vec::as_slice);
    for &g in faces {
        let Some(face) = world.faces().try_get(g).map(|_| world.face(g)) else {
            continue;
        };
        let meets = face
            .meets(
                &cut.curve,
                &cut.on_other,
                cut.t0,
                cut.t1,
                floored_tolerance(cut.deviation),
            )
            .map_err(|why| failed(traced.pieces[cut.piece].edge, SewPartner::Face(g), why))?;
        if meets {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Whether a branch of `x`, the intersection of a piece with `face` within the range of the face grown by twice the
/// largest local tolerance (the narrow search of C2), meets the face ([`FaceAlgorithmsFaceRef::meets`]) and ends at
/// the rim of that range: at a point where only the search region ends (a `Boundary` without a reason), off the range
/// of the face grown by one such tolerance. Its cut with the face runs on beyond the rim, and the judgment keeps it
/// whole ([`lies_beyond_its_face`]).
///
/// # Errors
/// [`IntersectionError::NotConverged`] if the crossings of a branch with the boundary of the face fail.
///
/// # Cost
/// Per branch with such an end a classification and, off the face, its crossings with the boundary of the face.
fn leaves_its_range(face: FaceRef<'_>, x: &SurfaceIntersection) -> Result<bool, IntersectionError> {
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
        if at_rim && face.meets(&branch.curve, &branch.pcurve_b, branch.t0, branch.t1, tol)? {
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
    let pieces = |f: FaceId| -> Vec<FaceId> {
        let single = [f];
        let all: &[FaceId] = support_pieces.get(&f).map_or(&single, Vec::as_slice);
        all.iter()
            .copied()
            .filter(|&g| world.faces().try_get(g).is_some())
            .collect()
    };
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
        let Some(&own) = pieces(f).first() else {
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
            .flat_map(|&g| pieces(g))
            .any(|g| on_one_surface(own, g) && inside(g))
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
    let single = [f];
    let faces: &[FaceId] = support_pieces.get(&f).map_or(&single, Vec::as_slice);
    let middle = cut.on_other.eval((cut.t0 + cut.t1) / 2.0);
    faces
        .iter()
        .filter(|&&g| world.faces().try_get(g).is_some())
        .all(|&g| world.face(g).classify(middle) == Containment::Outside)
}

/// The tolerance of the edges of a cut, on each side: the deviation of the branch, at least the distance of its curve
/// from its curves on both surfaces as the check of an edge measures it.
///
/// # Errors
/// [`BlendError::ToleranceExceeded`] if the tolerance would exceed the largest local tolerance.
///
/// # Cost
/// Per surface one evaluation of the curve and of its curve on the surface per sample of the check.
fn cut_tolerance(cut: &SewCut) -> Result<f64, BlendError> {
    let lanes = [&cut.on_piece, &cut.on_other];
    let tol = cut
        .surfaces
        .iter()
        .zip(lanes)
        .map(|(surface, pcurve)| cut.curve.deviation_on_surface(surface, pcurve, cut.t0, cut.t1))
        .fold(cut.deviation, larger_tolerance);
    if exceeds_local_tolerance(tol) {
        return Err(BlendError::ToleranceExceeded(
            cut.curve.eval((cut.t0 + cut.t1) / 2.0),
            tol,
        ));
    }
    Ok(tol)
}

/// C6, step 1, the split: every piece split at the cuts that split it (`splits_piece`, per cut of `cuts`) into regions
/// by [`split_region`], planned on the loops of its face (`regions`) and the edges of the cuts, then its face replaced
/// by the faces of its regions ([`SheetBody::replace_piece`]), named by `names` (one per piece). A cut that no region took splits nothing; its edges on the sheet go, and it keeps none
/// there (its edge on a face stays, a path of C5 may run along it).
///
/// A piece with a mitre beyond the contact curves (`is_mitre_beyond`) splits first at the cuts on their faces, so that
/// such a cut does not split it as a chord across the place the mitre bounds.
///
/// # Errors
/// As [`split_region`].
///
/// # Cost
/// The split of every piece ([`split_region`]), a face per region, a lookup per cut edge.
#[allow(clippy::too_many_arguments, reason = "the tables of the sewing the split reads")]
fn split_at_cuts(
    world: &mut World,
    traced: &Traced,
    sheet_body: &mut SheetBody,
    regions: Vec<PlannedRegion>,
    (cuts, splits_piece): (&mut [SewCut], &[bool]),
    is_mitre_beyond: &dyn Fn(&SewCut) -> bool,
    support_pieces: &BTreeMap<FaceId, Vec<FaceId>>,
    names: &[Name],
) -> Result<Vec<Region>, BlendError> {
    let on_a_face = |edge: EdgeId| {
        cuts.iter()
            .find(|c| c.edge == Some(edge) || c.own == Some(edge))
            .is_some_and(|c| !off_its_face(world, c, support_pieces))
    };
    let mut planned: Vec<Vec<PlannedRegion>> = Vec::new();
    for r in regions {
        let on_piece: Vec<&SewCut> = cuts
            .iter()
            .enumerate()
            .filter(|&(k, c)| splits_piece[k] && (c.piece == r.piece || c.other == SewOther::Piece(r.piece)))
            .map(|(_, c)| c)
            .collect();
        let (on_faces, off_faces): (Vec<&SewCut>, Vec<&SewCut>) = if on_piece.iter().any(|c| is_mitre_beyond(c)) {
            on_piece
                .into_iter()
                .partition(|c| !off_its_face(world, c, support_pieces))
        } else {
            (on_piece, Vec::new())
        };
        planned.push(split_region(world, traced, r, &on_faces, &off_faces, &on_a_face)?);
    }
    let mut regions: Vec<Region> = Vec::new();
    for (piece, of_piece) in planned.into_iter().enumerate() {
        let specs: Vec<Vec<LoopSpec>> = of_piece.iter().map(PlannedRegion::loop_specs).collect();
        let faces = sheet_body.replace_piece(world, &traced.sheet, piece, &names[piece], specs);
        regions.extend(faces.into_iter().zip(of_piece).map(|(face, r)| Region {
            piece: r.piece,
            face,
            loops: r.loops,
        }));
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
    /// The whole loop lies on strips: a gap without ends, whose path is a ring or a closed chain of cuts.
    Strip,
    /// The loop has lanes on strips but no vertex on the sheet: walking from its gap finds no anchor, and the whole
    /// loop lies in the wedge. Its path is the one ring of the face inside it; without one the face is consumed.
    Unanchored,
}

/// C5 for the crossing face `c`: every gap in its loops (a maximal run of lanes whose edges have their other lane in
/// a strip and are no curves of the sheet) replaced by the path along the cuts of `c` and the edges that lie on it
/// already (its [`Link`]s) between its anchors. True if `c` was rerouted; false if it is consumed (a loop without a
/// vertex on the sheet and without a ring of `c` inside it).
///
/// The links of a path are the cuts of `c` and the continuations of its edges, and also the pieces of the contact
/// curves of other blends that have left their support `c` (`Off`): beyond its support a contact curve borders nothing
/// unless its support grows over it.
///
/// A loop with lanes on strips but no vertex on the sheet is a gap without ends ([`Gap::Unanchored`]), as a loop wholly
/// on strips is. Its path is a ring of the face: of the closed cuts of the face, the one whose middle lies inside the
/// face as it is before the rerouting, run so that the old rim lies outside it; the face keeps the part of it that the
/// ring bounds. Without such a ring the face is consumed (the wall of a blind hole shallower than the blend); with more
/// than one, [`BlendError::Unclosed`].
///
/// The path of a loop wholly on strips is a closed chain of cuts where the face has no ring: the end face of
/// a square beam whose four long edges are rounded with half its width, cut by each of the four rounds. The path runs
/// with the face on its left ([`keeps_left`]), which may shrink or grow up to it, also where it is a ring.
///
/// Behind a rim of the opposite convexity the face grows up to the cuts, so the path runs with the part it
/// keeps on the other side than behind a rim of the same convexity: a wall at the foot of a square boss rounded all
/// around with half its width grows over the foot up to a ring. Of several chains of cuts on the face, the first one
/// through a vertex of the loop itself is taken: two such bosses on one wall each leave a chain inscribed in the loop
/// of their foot, and any chain would close both loops.
///
/// A face with a rim on strips, every cut of which lies on the continuation of its surface beyond it, while
/// its rim does not make it grow, has no rest: the sheet passes under it, and nothing of it remains on the side the
/// body keeps. The wall of a boss on a round of its foot, whose ball is wider than the foot and passes through the wall
/// below that round (a block with a cylinder on it, the top rim of a side of the block rounded with r = 55 where the
/// round of the foot reaches over it): the body keeps what lies below the sheet, the boss goes with the spandrel.
///
/// A lane gives way to a path also where another face has given up its edge (`passed`, which this face adds
/// the edges of its gaps to): the tip of a face in the wedge of a blend, beside the faces that border its strip. And
/// where pieces meet in a mitre beyond their contact curves, of several paths those on the face itself come first: the
/// extension of a neighbouring round runs around the continuation of a face inside its contact range, and would take it
/// for the rim where the round of its own edge cuts it.
///
/// # Errors
/// [`BlendError::Unclosed`] if a gap has anchors but not exactly one path between them. No path at all is no
/// consumption: the face has anchors on the sheet, but the sheet misses it between them (a notch over a sharp edge
/// whose blend runs on along the continuation of its support beyond the point where that continuation re-enters the
/// face behind the edge). Taking such a face as consumed would spread the loss over every face it borders.
fn reroute(
    world: &mut World,
    c: FaceId,
    tables: &RerouteTables<'_>,
    cuts: &[SewCut],
    on_paths: &mut BTreeSet<EdgeId>,
    passed: &mut BTreeSet<EdgeId>,
) -> Result<bool, BlendError> {
    let RerouteTables {
        traced,
        beyond_contacts,
        mitres_beyond,
        strips,
        strip_edges,
        sheet_vertices,
        sheet_edges,
        points,
        links,
        origin,
        edge_ranges,
        rim_links,
        under_links,
        rim_anchors,
    } = *tables;
    // The cuts and continuations of c are those of the face it comes from: a support of one blend that is a crossing
    // face of another (a mitre of blends on different supports) is split in C4 after its cuts were found, and the
    // path between the anchors of a gap picks those of its piece.
    let source = origin.get(&c).copied().unwrap_or(c);
    // Every round replaces one gap by a path that is no gap: at most as many rounds as the face has lanes.
    let rounds = world.face(c).lanes().count();
    for _ in 0..=rounds {
        let face = world.face(c);
        let in_strip = |l: pm_topology::LaneRef<'_>| {
            let e = l.edge().id();
            !sheet_edges.contains(&e)
                && ((strip_edges.contains(&e) && !rim_links.contains(&e))
                    || under_links.contains(&e)
                    || passed.contains(&e))
        };
        let mut gap: Option<(LaneId, LaneId, Gap)> = None;
        for lp in face.loops() {
            let lanes: Vec<_> = lp.lanes().collect();
            let n = lanes.len();
            let flags: Vec<bool> = lanes.iter().map(|&l| in_strip(l)).collect();
            if !flags.iter().any(|&f| f) {
                continue;
            }
            if flags.iter().all(|&f| f) {
                gap = Some((lanes[0].id(), lanes[n - 1].id(), Gap::Strip));
                break;
            }
            let first = (0..n)
                .find(|&k| flags[k] && !flags[(k + n - 1) % n])
                .expect("a run of flags that is not the whole loop has a start");
            let mut last = first;
            while flags[(last + 1) % n] {
                last = (last + 1) % n;
            }
            // Anchors: walk away from the gap until a vertex on the sheet (rule 2), the gap growing by the lanes.
            let mut from = first;
            let mut to = last;
            let on_sheet = |v: Option<pm_topology::VertexRef<'_>>| {
                v.is_some_and(|v| {
                    sheet_vertices.contains(&v.id()) || rim_anchors.get(&c).is_some_and(|a| a.contains(&v.id()))
                })
            };
            let mut steps = 0;
            while !on_sheet(lanes[from].start_vertex()) && steps < n {
                from = (from + n - 1) % n;
                steps += 1;
            }
            steps = 0;
            while !on_sheet(lanes[to].end_vertex()) && steps < n {
                to = (to + 1) % n;
                steps += 1;
            }
            // Both walks went around the loop: no vertex of it lies on the sheet, and the whole loop lies in the wedge.
            if !on_sheet(lanes[from].start_vertex()) || !on_sheet(lanes[to].end_vertex()) {
                gap = Some((lanes[0].id(), lanes[n - 1].id(), Gap::Unanchored));
                break;
            }
            gap = Some((lanes[from].id(), lanes[to].id(), Gap::Anchored));
            break;
        }
        let Some((mut from, mut to, kind)) = gap else {
            return Ok(true);
        };
        let start = world.lane(from).start_vertex().map(|v| v.id());
        let end = world.lane(to).end_vertex().map(|v| v.id());
        // The links of the paths: the cuts of c, then the edges that lie on it already (index from the count of cuts).
        let n = cuts.len();
        // A link that an earlier rerouting removed (its lanes went with lost faces) joins no path any more.
        let ext: Vec<(&Link, [Option<VertexId>; 2])> = links
            .iter()
            .filter(|x| x.face == source && world.edges().try_get(x.edge).is_some())
            .map(|x| {
                let e = world.edge(x.edge);
                (x, [e.start().map(|v| v.id()), e.end().map(|v| v.id())])
            })
            .collect();
        let mine: Vec<usize> = (0..n)
            .filter(|&k| cuts[k].other == SewOther::Face(source))
            .chain(n..n + ext.len())
            .collect();
        let vertex_of = |k: usize, side: usize| match k.checked_sub(n) {
            None => cuts[k].ends.map(|e| points[e[side]].vertex.expect("grouped")),
            Some(j) => ext[j].1[side],
        };
        // The cuts of c with a piece, and the cap edges among its links: the piece, the curve, its curve on c and the
        // middle of its range, by which a path is oriented.
        let curves: Vec<(Curve, f64)> = ext
            .iter()
            .map(|(x, _)| {
                let e = world.edge(x.edge);
                (e.curve().clone(), (e.t0() + e.t1()) / 2.0)
            })
            .collect();
        let owned = |k: usize| -> Option<(usize, &Curve, &PCurve, f64)> {
            match k.checked_sub(n) {
                None => Some((
                    cuts[k].piece,
                    &cuts[k].curve,
                    &cuts[k].on_other,
                    (cuts[k].t0 + cuts[k].t1) / 2.0,
                )),
                Some(j) => ext[j].0.piece.map(|p| (p, &curves[j].0, &ext[j].0.pcurve, curves[j].1)),
            }
        };
        let rings = || {
            mine.iter().copied().filter(|&k| match k.checked_sub(n) {
                None => cuts[k].ends.is_none(),
                Some(j) => ext[j].1 == [None, None],
            })
        };
        let path = if kind == Gap::Strip {
            // Behind an edge of the opposite convexity the face grows into the wedge up to the cuts, the wall at the
            // foot of a boss rounded all around; else it shrinks to them.
            let rim = world.lane(from).edge();
            // The face beyond the rim went with an earlier rerouting: the rim has no convexity left to tell whether
            // this face grows or shrinks, and the sewing fails.
            if rim.lanes().count() < 2 {
                return Err(BlendError::Unclosed(c));
            }
            let grows_of = |piece: usize| of_opposite_convexity(traced.pieces[piece].convex, rim);
            let grows = |k: usize| grows_of(cuts[k].piece);
            let beyond_face = |k: usize| {
                k < n
                    && !grows(k)
                    && world
                        .face(c)
                        .try_classify(cuts[k].on_other.eval((cuts[k].t0 + cuts[k].t1) / 2.0))
                        == Some(Containment::Outside)
            };
            if !mine.is_empty() && mine.iter().all(|&k| beyond_face(k)) {
                return Ok(false);
            }
            let all: Vec<usize> = rings().collect();
            let facing = ring_facing_rim(world, traced, c, from, cuts, &all);
            match *facing.as_ref().map_or(&all[..], std::slice::from_ref) {
                [k] if k < n => vec![(
                    k,
                    keeps_left(world, traced, c, &cuts[k]).ok_or(BlendError::Unclosed(c))? != grows(k),
                )],
                [k] => vec![(k, true)],
                [] => {
                    // The cuts reach beyond the corners of the chain they close (the rounds of a box beyond its
                    // bottom face, each cut running on to the end of its piece): the chain runs through a vertex that
                    // lies on a cycle, not through every end of a cut.
                    //
                    // Of the chains first one through a vertex of the loop itself: two bosses on one wall, each rounded
                    // all around with half its width, each leave a chain of cuts inscribed in the loop of their foot,
                    // touching it at the middles of its sides, and the first chain found would close both loops.
                    let starts: Vec<VertexId> = mine.iter().filter_map(|&k| vertex_of(k, 0)).collect();
                    let on_this_loop: BTreeSet<VertexId> = world
                        .lane(from)
                        .r#loop()
                        .lanes()
                        .filter_map(|l| l.start_vertex().map(|v| v.id()))
                        .collect();
                    let mut cycles = Vec::new();
                    for &start in starts.iter().filter(|v| on_this_loop.contains(v)).chain(starts.iter()) {
                        cycles = paths_between(&mine, &|k, s| vertex_of(k, s), start, start)
                            .ok_or(BlendError::Unclosed(c))?;
                        if !cycles.is_empty() {
                            break;
                        }
                    }
                    // A cut in the wedge of another blend bounds nothing: two rounds of a wall overlapping across a
                    // bore each cut all of the bore, and each stays only up to their common ridge.
                    let oriented: Vec<&Vec<(usize, bool)>> = cycles
                        .iter()
                        .filter(|path| {
                            path.iter()
                                .find_map(|&(k, forward)| owned(k).map(|o| (o, forward)))
                                .is_some_and(|(o, forward)| {
                                    keeps_left_of(world, traced, c, o) == Some(forward != grows_of(o.0))
                                })
                        })
                        .filter(|path| {
                            !path.iter().any(|&(k, _)| {
                                k < n && {
                                    let x = cuts[k].curve.eval((cuts[k].t0 + cuts[k].t1) / 2.0);
                                    in_wedge_of_another(traced, cuts[k].piece, x, edge_ranges)
                                }
                            })
                        })
                        .collect();
                    match oriented[..] {
                        [path] => path.clone(),
                        _ => return Err(BlendError::Unclosed(c)),
                    }
                }
                _ => return Err(BlendError::Unclosed(c)),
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
                            let e = world.edge(ext[j].0.edge);
                            (&ext[j].0.pcurve, (e.t0() + e.t1()) / 2.0)
                        }
                    };
                    face.classify(pcurve.eval(t)) == Containment::Inside
                })
                .collect();
            let k = match inside[..] {
                [] => return Ok(false),
                [k] => k,
                _ => ring_facing_rim(world, traced, c, from, cuts, &inside).ok_or(BlendError::Unclosed(c))?,
            };
            // The face keeps the side of the ring away from its old rim, which lies in the wedge: run the ring so that
            // the start of the gap lies outside the region it bounds. A ring and a rim that bound nothing together
            // (around a torus, one winding and one not) leave the face without a side to keep.
            let (edge, pcurve) = match k.checked_sub(n) {
                None => (
                    cuts[k].edge.expect("every cut is an edge before C5"),
                    cuts[k].on_other.clone(),
                ),
                Some(j) => (ext[j].0.edge, ext[j].0.pcurve.clone()),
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
                None => return Err(BlendError::Unclosed(c)),
            }
        } else {
            let (Some(start), Some(end)) = (start, end) else {
                return Err(BlendError::Unclosed(c));
            };
            let mut paths = paths_between(&mine, &|k, s| vertex_of(k, s), start, end).ok_or(BlendError::Unclosed(c))?;
            if paths.is_empty() {
                let (past_from, past_to) = tips_beside_gap(world, traced, sheet_edges, from, to);
                'widen: for &(lane, vertex) in &past_from {
                    for &(other, beyond) in &past_to {
                        let found = paths_between(&mine, &|k, s| vertex_of(k, s), vertex, beyond)
                            .ok_or(BlendError::Unclosed(c))?;
                        if !found.is_empty() {
                            (from, to, paths) = (lane, other, found);
                            break 'widen;
                        }
                    }
                }
            }
            if paths.len() > 1 && mitres_beyond {
                let face = world.face(c);
                let on_the_face = |path: &Vec<(usize, bool)>| {
                    path.iter().all(|&(k, _)| {
                        k >= n
                            || face.try_classify(cuts[k].on_other.eval((cuts[k].t0 + cuts[k].t1) / 2.0))
                                == Some(Containment::Inside)
                    })
                };
                if paths.iter().any(on_the_face) {
                    paths.retain(on_the_face);
                }
            }
            // A path with a cut beyond the contact curves gives way to one without, unless that one runs around the
            // back of the surface, which is no path at all ([`runs_around_the_back`]): then the paths beyond the
            // contact curves stay. A band of a round between two cuts that both join the anchors of its gap, one
            // across the band beyond the contact curves and one around the back of its cylinder, keeps the path across
            // the band. Where every path has a cut beyond the contact curves, none stays.
            if paths.len() > 1 {
                let (beyond, plain): (Vec<_>, Vec<_>) = std::mem::take(&mut paths)
                    .into_iter()
                    .partition(|path| path.iter().any(|&(k, _)| k < n && beyond_contacts[k]));
                let (around, through): (Vec<_>, Vec<_>) = plain
                    .into_iter()
                    .partition(|path| runs_around_the_back(world, c, path, cuts));
                paths = if through.is_empty() && !around.is_empty() {
                    beyond
                } else {
                    through.into_iter().chain(around).collect()
                };
            }
            paths.retain(|path| !runs_around_the_back(world, c, path, cuts));
            if paths.len() > 1 {
                // A cut can run around a crossing face in either direction between the same anchors. Only a path
                // with the retained material on its left can replace the old loop. The other arc of a bore, for
                // example, would grow its wall into the air instead of trimming it to the round. Reuse the same
                // local wedge decision as for closed paths after excluding paths without contact ownership.
                paths.retain(|path| {
                    path.iter().all(|&(k, forward)| {
                        owned(k).is_none_or(|o| keeps_left_of(world, traced, c, o).is_none_or(|left| left == forward))
                    })
                });
            }
            match &paths[..] {
                [p] => p.clone(),
                _ => return Err(BlendError::Unclosed(c)),
            }
        };
        let fixed: Vec<(EdgeId, PCurve)> = ext.iter().map(|(x, _)| (x.edge, x.pcurve.clone())).collect();
        let mut lanes: Vec<PlannedLane> = Vec::with_capacity(path.len());
        for &(k, forward) in &path {
            let direction = if forward { Direction::Along } else { Direction::Against };
            if let Some(j) = k.checked_sub(n) {
                lanes.push(PlannedLane {
                    edge: fixed[j].0,
                    direction,
                    pcurve: fixed[j].1.clone(),
                });
                continue;
            }
            let edge = cuts[k].edge.expect("every cut is an edge before C5");
            on_paths.insert(edge);
            lanes.push(PlannedLane {
                edge,
                direction: if forward { Direction::Along } else { Direction::Against },
                pcurve: cuts[k].on_other.clone(),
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
        // A continuation of an edge on a support borders the strip there until the strips go in C7; the strip goes
        // now, since a path may hold only edges with at most one lane. An edge with strips on both sides keeps one of
        // them until C7: without lanes it would go with the strips, and the path needs it. Two contact curves that
        // meet exactly on a rib twice as wide as their chamfers leave such an edge, the ridge, between their strips
        // (three pockets of library part 00423125 around one corner of the grid of its ribs).
        for l in &lanes {
            let edge = world.edge(l.edge);
            if edge.lanes().count() > 1 {
                let beside: Vec<FaceId> = edge
                    .faces()
                    .map(|f| f.id())
                    .filter(|f| strips.binary_search(f).is_ok())
                    .collect();
                let kept = usize::from(beside.len() == edge.lanes().count());
                for f in beside.into_iter().skip(kept) {
                    world.remove_face(f);
                }
            }
        }
        let gap_lanes: Vec<LaneId> = world.lane(from).r#loop().lanes().map(|l| l.id()).collect();
        let first_of_gap = gap_lanes
            .iter()
            .position(|&l| l == from)
            .expect("a gap starts on its loop");
        let last_of_gap = gap_lanes.iter().position(|&l| l == to).expect("a gap ends on its loop");
        let span = (last_of_gap + gap_lanes.len() - first_of_gap) % gap_lanes.len();
        passed.extend((0..=span).map(|k| world.lane(gap_lanes[(first_of_gap + k) % gap_lanes.len()]).edge().id()));
        world.reroute_loop(c, from, to, lanes.iter().map(PlannedLane::spec).collect());
        // A lane along the continuation of an edge of the face is the growth of its lane on that edge: it records the
        // side of a blend that lane records.
        for lane in &lanes {
            let side = links
                .iter()
                .find(|link| link.face == source && link.edge == lane.edge)
                .and_then(|link| link.side);
            if let Some(side) = side {
                let grown = world
                    .edge(lane.edge)
                    .lane_in(c)
                    .expect("a lane of the path lies in the face")
                    .id();
                world.lane_mut(grown).set_blend_side(Some(side));
            }
        }
    }
    Err(BlendError::Unclosed(c))
}

/// Where a gap may start and end instead, for one without a path between its anchors: from its lanes `from` and `to`
/// outwards over the lanes on contact curves in the wedge of a blend, each lane with the vertex at its far end, nearest
/// first after the anchors of the gap themselves. The tip of a contact curve in the wedge of another blend is no rim,
/// so an anchor at its far end bounds no gap; the wedge here is the one of the ball alone.
///
/// # Cost
/// Per lane walked the cross sections of the pieces through its middle; only where a gap has no path.
fn tips_beside_gap(
    world: &World,
    traced: &Traced,
    sheet_edges: &BTreeSet<EdgeId>,
    from: LaneId,
    to: LaneId,
) -> (Vec<AnchorPast>, Vec<AnchorPast>) {
    let in_a_wedge = |lane: pm_topology::LaneRef<'_>| {
        let edge = lane.edge();
        sheet_edges.contains(&edge.id()) && {
            let middle = edge.curve().eval((edge.t0() + edge.t1()) / 2.0);
            traced.pieces.iter().any(|piece| {
                beside_ball(piece, middle).is_some_and(|off| match classify(off, LINEAR_RESOLUTION) {
                    Comparison::Within => false,
                    Comparison::Greater => piece.convex,
                    Comparison::Less => !piece.convex,
                })
            })
        }
    };
    let walk = |first: LaneId, step: fn(pm_topology::LaneRef<'_>) -> pm_topology::LaneRef<'_>, far: VertexOfLane| {
        let mut out: Vec<AnchorPast> = far(world.lane(first)).map(|v| (first, v)).into_iter().collect();
        let mut lane = world.lane(first);
        for _ in 0..lane.r#loop().lanes().count() {
            lane = step(lane);
            if lane.id() == first || !in_a_wedge(lane) {
                break;
            }
            out.extend(far(lane).map(|v| (lane.id(), v)));
        }
        out
    };
    (
        walk(from, |l| l.previous(), |l| l.start_vertex().map(|v| v.id())),
        walk(to, |l| l.next(), |l| l.end_vertex().map(|v| v.id())),
    )
}

/// A lane a gap may start or end with, and the vertex at the far end of that lane.
type AnchorPast = (LaneId, VertexId);

/// The vertex at one end of a lane, if the lane has ends.
type VertexOfLane = fn(pm_topology::LaneRef<'_>) -> Option<VertexId>;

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

/// Of the rings `rings` (cuts of the face `c`, or an index beyond them for the other links), where more than one would
/// close the gap that begins at the lane `from`, the one the face reaches up to. A ring that faces the rim lies inside
/// the face and leaves the rim there outside the part of the face it keeps ([`rim_against_ring`]): every other ring
/// lies beyond it. On a torus a ring around it bounds that part only together with the rim: the round of the tip of a
/// teardrop revolved into a ring, with a radius beyond that of the round end of the teardrop, cuts the torus of that
/// end in a circle near each of its rims. A bore
/// through a ring as thin as its rounds meet on both of its rims, each round cutting the wall in a ring close to its
/// rim, has one such ring, and a ring on the continuation of the surface of the face beyond its other rim is no rest of
/// it. Without one the face grows, and all rings are candidates. Several candidates choose the nearest to the rim (pegs
/// on one wall, each rounded around its rim, have a ring each about their rims), but only where the ball stays on its
/// side of the face at each: beyond the face the ball leaves the material over the rim and would have to roll along it,
/// which no cut of the surface of the blend closes (a thin ring whose ends are rounded with a radius beyond its wall).
/// None if `rings` are fewer than two or several candidates do not choose.
///
/// # Cost
/// A classification per ring.
fn ring_facing_rim(
    world: &World,
    traced: &Traced,
    c: FaceId,
    from: LaneId,
    cuts: &[SewCut],
    rings: &[usize],
) -> Option<usize> {
    if rings.len() < 2 {
        return None;
    }
    let face = world.face(c);
    let facing: Vec<usize> = rings
        .iter()
        .copied()
        .filter(|&k| {
            let Some(cut) = cuts.get(k) else {
                return false;
            };
            let middle = cut.on_other.eval((cut.t0 + cut.t1) / 2.0);
            if face.classify(middle) != Containment::Inside {
                return false;
            }
            let (Some(edge), Some(left)) = (cut.edge, keeps_left(world, traced, c, cut)) else {
                return false;
            };
            let ring = LoopSpec {
                lanes: vec![LaneSpec {
                    edge,
                    direction: if left { Direction::Along } else { Direction::Against },
                    pcurve: cut.on_other.clone(),
                }],
            };
            rim_against_ring(world, from, &ring) == Some(Containment::Outside)
        })
        .collect();
    let candidates = if facing.is_empty() { rings } else { &facing[..] };
    if let [k] = candidates {
        return Some(*k);
    }
    let on_its_side = |&k: &usize| cuts.get(k).is_some_and(|cut| centre_behind_face(world, traced, c, cut));
    if !candidates.iter().all(on_its_side) {
        return None;
    }
    let edge = world.lane(from).edge();
    let on_rim = edge.curve().eval((edge.t0() + edge.t1()) / 2.0);
    candidates.iter().copied().min_by(|&p, &q| {
        let distance = |k: usize| cuts[k].curve.project(on_rim, cuts[k].t0, cuts[k].t1).1;
        compare_exact(
            distance(p),
            distance(q),
            "distances of rings from a rim, the nearest of which closes it; a tie keeps the first",
        )
    })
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
/// `ring` is a planned loop on the face of `from`, inside that face, whose edges exist.
///
/// # Cost
/// A classification against one loop, or on a torus the windings of the ring and the rim.
fn rim_against_ring(world: &World, from: LaneId, ring: &LoopSpec) -> Option<Containment> {
    let lane = world.lane(from);
    let face = lane.face();
    if face.surface().is_doubly_periodic() && ring.winding(world, face.surface(), face.facing()) != (0, 0) {
        return rim_against_ring_around(world, from, ring);
    }
    Some(face.classify_against(std::slice::from_ref(ring), lane.start_uv()))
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
/// As for [`rim_against_ring`]; the ring runs around the surface.
///
/// # Cost
/// The windings of the ring and the rim: two evaluations of curves in the parameter plane per lane.
fn rim_against_ring_around(world: &World, from: LaneId, ring: &LoopSpec) -> Option<Containment> {
    let rim = world.lane(from).r#loop();
    let face = rim.face();
    let (u, v) = ring.winding(world, face.surface(), face.facing());
    assert!(
        (u, v) != (0, 0),
        "a ring that closes in the parameter plane bounds a region alone"
    );
    let around = rim.winding();
    if around == (u, v) {
        Some(Containment::Outside)
    } else if around == (-u, -v) {
        Some(Containment::Inside)
    } else {
        None
    }
}

/// Whether `path` runs around the back of the surface of `c`, so that it cannot bound the face: the face takes less than
/// half a period of a periodic surface (a band of a round on a cylinder), and the path travels half a period or more.
/// Two points of such a face are joined across it by the shorter way; the longer one leaves the face on the far side,
/// where the surface bounds nothing of the body, and a loop along it does not close in the parameter plane. Such a path
/// is refused, whether it is the only path or not, so that the gap has no path and the blend reports it.
///
/// # Cost
/// O(cuts on the path) evaluations on a periodic surface, none otherwise; the box of the face in the parameter plane
/// only for a path that travels that far.
fn runs_around_the_back(world: &World, c: FaceId, path: &[(usize, bool)], cuts: &[SewCut]) -> bool {
    let face = world.face(c);
    let periods = face.surface().periods();
    let below_half = |value: f64, period: f64| match compare_parameters(value, period / 2.0) {
        Comparison::Less => true,
        Comparison::Within | Comparison::Greater => false,
    };
    // The way between two points of a cut along one parameter, the shorter way around its period: a cut runs less than
    // half a period between its end and its middle, being a piece of a section the face meets once.
    let travels_far = |period: f64, coordinate: fn(Vec2) -> f64| {
        let step = |from: f64, to: f64| {
            let turns = (to - from) / period;
            (turns - turns.round()).abs() * period
        };
        let travel: f64 = path
            .iter()
            .filter(|&&(k, _)| k < cuts.len())
            .map(|&(k, _)| {
                let cut = &cuts[k];
                let at = |t: f64| coordinate(cut.on_other.eval(t));
                let middle = at((cut.t0 + cut.t1) / 2.0);
                step(at(cut.t0), middle) + step(middle, at(cut.t1))
            })
            .sum();
        !below_half(travel, period)
    };
    let far_u = periods.0.filter(|&p| travels_far(p, |uv| uv.x));
    let far_v = periods.1.filter(|&p| travels_far(p, |uv| uv.y));
    if far_u.is_none() && far_v.is_none() {
        return false;
    }
    let span = face.uv_box();
    far_u.is_some_and(|p| below_half(span.max.x - span.min.x, p))
        || far_v.is_some_and(|p| below_half(span.max.y - span.min.y, p))
}

/// Whether the face `c` that stays lies to the left of `cut` along its curve, seen from the normal of the face: at the
/// middle of the cut the side of the face out of the wedge of the piece, which is what the sheet takes (the material
/// of a convex blend) or fills (the air of a concave one), and a face can grow or shrink to the cut alike. None where
/// the face runs along the rim of the wedge there.
fn keeps_left(world: &World, traced: &Traced, c: FaceId, cut: &SewCut) -> Option<bool> {
    keeps_left_of(
        world,
        traced,
        c,
        (cut.piece, &cut.curve, &cut.on_other, (cut.t0 + cut.t1) / 2.0),
    )
}

/// [`keeps_left`] for a curve of the piece `piece` with the face `c` at `t`, given by its curve and its curve on the
/// face: a cut, or a cap edge known from phase B.
fn keeps_left_of(
    world: &World,
    traced: &Traced,
    c: FaceId,
    (piece, curve, on_face, t): (usize, &Curve, &PCurve, f64),
) -> Option<bool> {
    let p = curve.eval(t);
    let left = world.face(c).normal(on_face.eval(t)).cross(curve.derivative(t));
    match toward_wedge(&traced.pieces[piece], left, side_of_edge(traced, piece, p)) {
        Comparison::Less => Some(true),
        Comparison::Greater => Some(false),
        Comparison::Within => None,
    }
}

/// True if at the middle of `cut` of a blend with the face `c` the centre of the ball lies on the side of the face the
/// ball belongs to: behind it (in the material) for a convex blend, before it (in the air) for a concave one. False
/// also where the measurement does not tell the sides apart.
///
/// # Cost
/// One projection and two normals.
fn centre_behind_face(world: &World, traced: &Traced, c: FaceId, cut: &SewCut) -> bool {
    let piece = &traced.pieces[cut.piece];
    let t = (cut.t0 + cut.t1) / 2.0;
    let to_centre = -side_of_edge(traced, cut.piece, cut.curve.eval(t));
    let side = to_centre.side_within(
        world.face(c).normal(cut.on_other.eval(t)),
        piece.radius,
        LINEAR_RESOLUTION,
    );
    side == if piece.convex {
        Comparison::Less
    } else {
        Comparison::Greater
    }
}

/// How many partial paths [`paths_between`] looks at before it gives up: 2^16, so that it searches a face in full where
/// a path has two ways to go at each of 16 cuts, more than a face that closes has. The number of paths grows with the
/// factorial of the cuts where many of them join the same vertices: a chamfer far wider than its faces leaves that, and
/// a search without a bound takes all memory within seconds (library part 00748184).
const PATH_SEARCH_LIMIT: usize = 1 << 16;

/// The paths from `start` to `end` along the cuts `mine`, each cut once, as (cut, forward) in the order of travel;
/// `vertex(k, side)` the vertex at the start (0) or end (1) of cut k.
///
/// # Returns
/// The paths; empty where there is none; `None` where the search exceeds [`PATH_SEARCH_LIMIT`], so that no answer is
/// known. Several paths are that many open questions to the caller, so no path is chosen out of an incomplete list.
///
/// # Cost
/// At most [`PATH_SEARCH_LIMIT`] partial paths, each a clone of its cuts.
fn paths_between(
    mine: &[usize],
    vertex: &dyn Fn(usize, usize) -> Option<VertexId>,
    start: VertexId,
    end: VertexId,
) -> Option<Vec<Vec<(usize, bool)>>> {
    let mut out = Vec::new();
    let mut stack: Vec<(VertexId, Vec<(usize, bool)>)> = vec![(start, Vec::new())];
    let mut searched = 0;
    while let Some((at, path)) = stack.pop() {
        searched += 1;
        if searched > PATH_SEARCH_LIMIT {
            return None;
        }
        if at == end && !path.is_empty() {
            out.push(path);
            continue;
        }
        for &k in mine {
            if path.iter().any(|&(x, _)| x == k) {
                continue;
            }
            for (forward, from, to) in [(true, 0, 1), (false, 1, 0)] {
                if vertex(k, from) == Some(at)
                    && let Some(next) = vertex(k, to)
                {
                    let mut p = path.clone();
                    p.push((k, forward));
                    stack.push((next, p));
                }
            }
        }
    }
    Some(out)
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
                return Err(BlendError::Unclosed(g));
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
                && beside_ball(piece, point).is_some_and(|off| classify(off, LINEAR_RESOLUTION) == Comparison::Greater)
        });
        if spandrel {
            out.extend(faces);
        }
    }
    out
}

/// A face of the body that the sheet breaks into (C6, step 3): a cut with a face that stays, on no path of C5, whose
/// middle lies inside that face and in a region of the sheet that stays, on its rim or inside it (the cuts around a
/// cavity meet inside the piece and split nothing). `chosen` says which of `regions` stay, none where the choice
/// failed: that such a cut split the sheet is then the reason. A region holds the cut on its rim where the key of one of
/// its edges (`key`, see [`choose`]) is the edge of the cut.
///
/// # Cost
/// O(cuts · lanes of the regions), a classification per cut with a face that stays.
fn broken_into(
    world: &World,
    traced: &Traced,
    (regions, chosen): (&[Region], Option<&[bool]>),
    (lost, on_paths): (&BTreeSet<FaceId>, &BTreeSet<EdgeId>),
    cuts: &[SewCut],
    key: &dyn Fn(EdgeId) -> EdgeId,
) -> Option<FaceId> {
    cuts.iter().find_map(|cut| {
        let (SewOther::Face(f), Some(edge)) = (cut.other, cut.edge) else {
            return None;
        };
        if lost.contains(&f) || on_paths.contains(&edge) || world.faces().try_get(f).is_none() {
            return None;
        }
        let middle = (cut.t0 + cut.t1) / 2.0;
        let surface = &traced.sheet.pieces[cut.piece].surface;
        let probe = cut.on_piece.eval(middle);
        let in_a_region = regions
            .iter()
            .enumerate()
            .filter(|&(k, r)| r.piece == cut.piece && chosen.is_none_or(|c| c[k]))
            .any(|(_, r)| {
                r.loops.iter().flatten().any(|l| key(l.edge) == edge)
                    || r.loops.first().is_some_and(|outer| holds(world, surface, outer, probe))
            });
        // The face may be rerouted already, with loops that leave no path to the place.
        let inside = world.face(f).try_classify(cut.on_other.eval(middle)) == Some(Containment::Inside);
        (in_a_region && inside).then_some(f)
    })
}

/// The net drift of a loop in the parameter plane: what its lanes add up to along their direction of travel, zero for
/// a loop that closes there, a whole period in a direction in which it runs around the surface.
fn loop_drift(world: &World, lanes: &[PlannedLane]) -> Vec2 {
    lanes.iter().fold(Vec2::ZERO, |drift, l| {
        let e = world.edge(l.edge);
        let (from, to) = match l.direction {
            Direction::Along => (e.t0(), e.t1()),
            Direction::Against => (e.t1(), e.t0()),
        };
        drift + (l.pcurve.eval(to) - l.pcurve.eval(from))
    })
}

/// Whether the net drift `d` of a loop in one parameter is at least one `period` of the surface there: a drift is a
/// whole number of periods up to rounding, and half a period lies far from every such number.
fn drifts_a_period(d: f64, period: Option<f64>) -> bool {
    period.is_some_and(|p| {
        compare_exact(
            d.abs(),
            p / 2.0,
            "a whole number of periods against half a period, never near each other",
        ) == Ordering::Greater
    })
}

/// Whether the net drift of a loop on `surface` is that of a loop around it ([`loop_drift`]).
fn is_around(surface: &Surface, drift: Vec2) -> bool {
    let (pu, pv) = surface.periods();
    drifts_a_period(drift.x, pu) || drifts_a_period(drift.y, pv)
}

/// Points per lane of the polygon by which [`winds_around`] decides whether a loop holds a point: the loops of a piece
/// are bounded by its contact curves, its cross curves and its cuts, none of which turns by more than a quarter turn
/// within a lane on the blend (a cut by a plane across a blend is an arc of its cross section), so that 16 chords per
/// lane stay within a small fraction of the width of the piece from the lane; a ring of cuts lies well inside.
const WINDING_SAMPLES: usize = 16;

/// Whether the loop, as a polygon through [`WINDING_SAMPLES`] points per lane in the parameter plane, winds around
/// `probe` (non-zero winding number). For the choice of the region that holds a ring of cuts inside a piece.
fn winds_around(world: &World, lanes: &[PlannedLane], probe: Vec2) -> bool {
    let mut polygon = Vec::with_capacity(lanes.len() * WINDING_SAMPLES);
    for l in lanes {
        let e = world.edge(l.edge);
        for k in 0..WINDING_SAMPLES {
            let t = match l.direction {
                Direction::Along => part_bound(e.t0(), e.t1(), WINDING_SAMPLES, k),
                Direction::Against => part_bound(e.t1(), e.t0(), WINDING_SAMPLES, k),
            };
            polygon.push(l.pcurve.eval(t));
        }
    }
    // The winding number of the polygon itself, exactly: the polygon stands in for the loop, and its winding number is
    // a property of its points, which a tolerance would make inconsistent between neighbouring chords. A chord counts
    // where it runs upwards through the height of the probe (its lower end included, its upper end not, so that a
    // corner at that height counts once) and the probe lies strictly to its left, downwards alike to its right; a probe
    // on a chord is counted by neither.
    let mut winding = 0i32;
    let below = |y: f64| {
        compare_exact(
            y,
            probe.y,
            "heights of the corners of a polygon, whose winding number is exact",
        ) != Ordering::Greater
    };
    for (k, &a) in polygon.iter().enumerate() {
        let b = polygon[(k + 1) % polygon.len()];
        let side = orient(a, b, probe);
        if below(a.y) && !below(b.y) && side == Ordering::Greater {
            winding += 1;
        } else if !below(a.y) && below(b.y) && side == Ordering::Less {
            winding -= 1;
        }
    }
    winding != 0
}

/// Whether the loop holds `probe` on the surface: [`winds_around`] for the probe moved by up to one period in each
/// periodic direction, since the curves of a loop and of a cut may lie a period apart in the parameter plane.
fn holds(world: &World, surface: &Surface, lanes: &[PlannedLane], probe: Vec2) -> bool {
    let (pu, pv) = surface.periods();
    let shifts = |period: Option<f64>| -> Vec<f64> {
        match period {
            Some(p) => vec![0.0, -p, p],
            None => vec![0.0],
        }
    };
    shifts(pu).into_iter().any(|du| {
        shifts(pv)
            .into_iter()
            .any(|dv| winds_around(world, lanes, probe + Vec2::new(du, dv)))
    })
}

/// The regions of a piece after its split at the cuts on it: every chord (a path of cuts from one boundary vertex
/// through vertices inside a region to another vertex of the same boundary loop) splits the region that holds it, so
/// that cuts meeting inside the piece (the cuts of a mitre of different radii with an end face and with each other)
/// split it one after the other; every closed cut or ring of cuts inside it becomes a hole and a region of its own. A chord along
/// `cuts` goes before any that also takes `later`.
///
/// # Errors
/// [`BlendError::NotManifold`] if a planned boundary cannot be classified or a remaining loop has no unique side.
fn split_region(
    world: &World,
    traced: &Traced,
    region: PlannedRegion,
    cuts: &[&SewCut],
    later: &[&SewCut],
    on_a_face: &impl Fn(EdgeId) -> bool,
) -> Result<Vec<PlannedRegion>, BlendError> {
    let piece = region.piece;
    let surface = &traced.sheet.pieces[piece].surface;
    let lane_of = |c: &SewCut| PlannedLane {
        edge: if c.piece == piece { c.own } else { c.edge }.expect("a cut on a piece has its edge there"),
        direction: Direction::Along,
        pcurve: if c.piece == piece {
            c.on_piece.clone()
        } else {
            c.on_other.clone()
        },
    };
    if region.loops.is_empty() {
        // A ring piece whose contact points are poles on both sides has no rim, and no cut can reach it: nothing of it
        // borders anything of the body.
        return Ok(vec![region]);
    }
    let mut regions = vec![region];
    let mut rings = Vec::new();
    // The cuts that may end a chord, those of `cuts` the first `first` of them.
    let mut open: Vec<PlannedLane> = Vec::new();
    let mut first = 0;
    for (k, c) in cuts.iter().chain(later).enumerate() {
        let lane = lane_of(c);
        if c.ends.is_none() {
            rings.push(lane);
        } else if lane.start(world).is_some() && lane.end(world).is_some() {
            open.push(lane);
            if k < cuts.len() {
                first += 1;
            }
        }
    }
    let facing = traced.sheet.pieces[piece].facing;
    loop {
        let found = match find_chord(world, surface, facing, &regions, &open[..first])? {
            Some(chord) => Some(chord),
            None if first < open.len() => find_chord(world, surface, facing, &regions, &open)?,
            None => None,
        };
        let Some(RegionChord {
            region: at,
            boundary,
            lanes: chord,
            used,
        }) = found
        else {
            break;
        };
        for k in used.into_iter().rev() {
            open.remove(k);
            if k < first {
                first -= 1;
            }
        }
        let r = regions.remove(at);
        let rim = &r.loops[boundary];
        let n = rim.len();
        let (a, b) = (
            chord[0].start(world).expect("a chord starts at a vertex"),
            chord[chord.len() - 1].end(world).expect("a chord ends at a vertex"),
        );
        let i = (0..n)
            .find(|&k| rim[k].start(world) == Some(a))
            .expect("a chord starts on its boundary loop");
        let j = (0..n)
            .find(|&k| rim[k].start(world) == Some(b))
            .expect("a chord ends on its boundary loop");
        let run = |from: usize, to: usize| -> Vec<PlannedLane> {
            let count = (to + n - from) % n;
            (0..count).map(|m| rim[(from + m) % n].clone()).collect()
        };
        let mut first = run(j, i);
        first.extend(chord.iter().cloned());
        let mut second = run(i, j);
        second.extend(chord.iter().rev().map(PlannedLane::reversed));
        let mut halves = [first, second].map(|lanes| PlannedRegion {
            piece,
            loops: vec![align(surface, &lanes, world, None, facing)],
        });
        // A chord on either rim of a periodic band splits off a disc; its other rim stays with the band. For
        // contractible boundaries the same classifier assigns every other loop to the side that contains it.
        let around = halves
            .each_ref()
            .map(|r| is_around(surface, loop_drift(world, &r.loops[0])));
        for (index, lanes) in r.loops.into_iter().enumerate().filter(|&(k, _)| k != boundary) {
            let edge = world.edge(lanes[0].edge);
            let probe = lanes[0].pcurve.eval((edge.t0() + edge.t1()) / 2.0);
            let holder = match around {
                [true, false] => 0,
                [false, true] => 1,
                [false, false] => {
                    let places = halves.each_ref().map(|r| {
                        let loops = r.loop_specs();
                        PlannedFace::new(world, surface, facing, &loops).try_classify(probe)
                    });
                    match places {
                        [Some(Containment::Inside), Some(Containment::Outside)] => 0,
                        [Some(Containment::Outside), Some(Containment::Inside)] => 1,
                        _ => return Err(BlendError::NotManifold(vec![surface.eval(probe.x, probe.y)])),
                    }
                }
                [true, true] => return Err(BlendError::NotManifold(vec![surface.eval(probe.x, probe.y)])),
            };
            if index == 0 {
                halves[holder].loops.insert(0, lanes);
            } else {
                halves[holder].loops.push(lanes);
            }
        }
        regions.extend(halves);
    }
    for lanes in rings_of_open_cuts(world, &open, on_a_face) {
        let e = world.edge(lanes[0].edge);
        let probe = lanes[0].pcurve.eval((e.t0() + e.t1()) / 2.0);
        if is_around(surface, loop_drift(world, &lanes)) {
            continue;
        }
        let inside = |r: &PlannedRegion| {
            let loops = r.loop_specs();
            PlannedFace::new(world, surface, facing, &loops).try_classify(probe) == Some(Containment::Inside)
        };
        let Some(holder) = regions.iter().position(inside) else {
            continue;
        };
        let ring = around_its_inside(world, surface, facing, &regions[holder], lanes);
        regions[holder]
            .loops
            .push(ring.iter().rev().map(PlannedLane::reversed).collect());
        regions.push(PlannedRegion {
            piece,
            loops: vec![ring],
        });
    }
    for ring in rings {
        // On a band between two rims around the surface. A closed cut around the surface of a piece of its width
        // alone, whose rim closes in the parameter plane, bounds a region inside it like any ring.
        let in_band = piece < traced.pieces.len()
            && is_around(surface, loop_drift(world, std::slice::from_ref(&ring)))
            && regions
                .iter()
                .any(|r| r.loops.iter().any(|l| is_around(surface, loop_drift(world, l))));
        if in_band {
            split_at_ring_around(world, traced, surface, &mut regions, ring);
            continue;
        }
        let e = world.edge(ring.edge);
        let probe = ring.pcurve.eval((e.t0() + e.t1()) / 2.0);
        let holder = regions
            .iter()
            .position(|r| holds(world, surface, &r.loops[0], probe))
            .unwrap_or(0);
        let ring = oriented_ring(world, traced, (piece, facing), &regions[holder], ring);
        regions[holder].loops.push(vec![ring.reversed()]);
        regions.push(PlannedRegion {
            piece,
            loops: vec![vec![ring]],
        });
    }
    Ok(regions)
}

/// The closed path `lanes` on a piece, aligned on its surface and in the direction in which it bounds the region inside
/// it: the rim of the region `holder` around it then lies outside it.
///
/// # Cost
/// The alignment of the path and a classification of a point against it.
fn around_its_inside(
    world: &World,
    surface: &Surface,
    facing: Facing,
    holder: &PlannedRegion,
    lanes: Vec<PlannedLane>,
) -> Vec<PlannedLane> {
    let ring = align(surface, &lanes, world, None, facing);
    let rim = &holder.loops[0][0];
    let edge = world.edge(rim.edge);
    let on_rim = rim.pcurve.eval((edge.t0() + edge.t1()) / 2.0);
    let alone = PlannedRegion {
        piece: holder.piece,
        loops: vec![ring.clone()],
    };
    let specs = alone.loop_specs();
    match PlannedFace::new(world, surface, facing, &specs).try_classify(on_rim) {
        Some(Containment::Inside) => ring.iter().rev().map(PlannedLane::reversed).collect(),
        _ => ring,
    }
}

/// The rings among the open cuts that no chord took and that lie on their faces (`on_a_face`, asked of their edges):
/// the closed paths through vertices at which exactly two of those cuts meet. They run inside a region without touching
/// its boundary and bound a region of their own, like a closed cut: the band of a chamfer across a tube, cut by its
/// inner walls one after the other, whose hole has four sides. A vertex with more than two such cuts leaves its cuts as
/// they were, and the choice of the regions reports the edges no region took.
///
/// # Cost
/// A classification per open cut left with no free end, usually none; O(cuts³) comparisons of vertices at worst; a piece
/// has a handful of cuts.
fn rings_of_open_cuts(
    world: &World,
    open: &[PlannedLane],
    on_a_face: &impl Fn(EdgeId) -> bool,
) -> Vec<Vec<PlannedLane>> {
    // Cuts with a free end close nothing: left out first, as a cut on a face is the costly question.
    let mut closing: Vec<&PlannedLane> = open.iter().collect();
    loop {
        let shared = |v: Option<VertexId>, me: &PlannedLane| {
            closing
                .iter()
                .any(|l| l.edge != me.edge && (l.start(world) == v || l.end(world) == v))
        };
        let kept: Vec<&PlannedLane> = closing
            .iter()
            .copied()
            .filter(|l| shared(l.start(world), l) && shared(l.end(world), l))
            .collect();
        if kept.len() == closing.len() {
            break;
        }
        closing = kept;
    }
    let open: Vec<&PlannedLane> = closing.into_iter().filter(|l| on_a_face(l.edge)).collect();
    let meeting = |v: VertexId| {
        open.iter()
            .filter(|l| l.start(world) == Some(v) || l.end(world) == Some(v))
            .count()
    };
    let mut used = vec![false; open.len()];
    let mut rings = Vec::new();
    for first in 0..open.len() {
        if used[first] {
            continue;
        }
        let mut path = vec![(first, (*open[first]).clone())];
        let start = open[first].start(world);
        let closed = loop {
            let end = path[path.len() - 1].1.end(world);
            if end == start {
                break true;
            }
            let Some(at) = end.filter(|&v| meeting(v) == 2) else {
                break false;
            };
            let next = open.iter().enumerate().find_map(|(k, l)| {
                if path.iter().any(|(taken, _)| *taken == k) {
                    None
                } else if l.start(world) == Some(at) {
                    Some((k, (*l).clone()))
                } else if l.end(world) == Some(at) {
                    Some((k, l.reversed()))
                } else {
                    None
                }
            });
            let Some(next) = next else {
                break false;
            };
            path.push(next);
        };
        if closed && start.is_some_and(|v| meeting(v) == 2) {
            for (k, _) in &path {
                used[*k] = true;
            }
            rings.push(path.into_iter().map(|(_, l)| l).collect());
        }
    }
    rings
}

/// The closed cut `ring` on a piece, in the direction in which it bounds the region inside it: with that region on its
/// left seen from the normal of the face, counterclockwise in the parameter plane of a face that faces outward and
/// clockwise in that of one that faces inward, which is seen mirrored there
/// ([`pm_oriented_geometry::OrientedFaceRef::is_uv_mirrored`]).
///
/// The sense of the ring is that of its polygon through [`WINDING_SAMPLES`] points in the parameter plane, the sign
/// of the area of that polygon, exactly: the polygon stands in for the ring as in [`winds_around`]. Where the ring
/// closes no polygon there (it runs around a periodic surface) or its polygon has no area, the rim of the region
/// `holder` around it decides by a classification: it lies outside the ring. Every ring is asked: the direction of a
/// closed cut says nothing by itself.
///
/// # Cost
/// [`WINDING_SAMPLES`] evaluations of the curve of the ring in the parameter plane; a classification of a point
/// against the ring only where its polygon does not tell.
fn oriented_ring(
    world: &World,
    traced: &Traced,
    (piece, facing): (usize, Facing),
    holder: &PlannedRegion,
    ring: PlannedLane,
) -> PlannedLane {
    let surface = &traced.sheet.pieces[piece].surface;
    if !is_around(surface, loop_drift(world, std::slice::from_ref(&ring))) {
        let e = world.edge(ring.edge);
        let polygon = (0..WINDING_SAMPLES).map(|k| {
            let t = match ring.direction {
                Direction::Along => part_bound(e.t0(), e.t1(), WINDING_SAMPLES, k),
                Direction::Against => part_bound(e.t1(), e.t0(), WINDING_SAMPLES, k),
            };
            ring.pcurve.eval(t)
        });
        let sense = compare_exact(
            Vec2::signed_area(polygon),
            0.0,
            "the area of the polygon that stands in for a ring, exactly: its sign is the sense of that polygon",
        );
        let outward = match facing {
            Facing::Outward => true,
            Facing::Inward => false,
        };
        match sense {
            Ordering::Greater => return if outward { ring } else { ring.reversed() },
            Ordering::Less => return if outward { ring.reversed() } else { ring },
            Ordering::Equal => {}
        }
    }
    let Some(rim) = holder.loops[0].first() else {
        return ring;
    };
    let edge = world.edge(rim.edge);
    let on_rim = rim.pcurve.eval((edge.t0() + edge.t1()) / 2.0);
    let alone = PlannedRegion {
        piece,
        loops: vec![vec![ring.clone()]],
    };
    let specs = alone.loop_specs();
    match PlannedFace::new(world, surface, facing, &specs).try_classify(on_rim) {
        Some(Containment::Inside) => ring.reversed(),
        _ => ring,
    }
}

/// A simple path of open cuts across one boundary of a region. `used` indexes the supplied cuts in ascending order;
/// `lanes` follows the path. Established by `find_chord` from shared vertices and classification in the whole region.
struct RegionChord {
    region: usize,
    boundary: usize,
    lanes: Vec<PlannedLane>,
    used: Vec<usize>,
}

/// A chord of one region along the open cuts, on any boundary loop. A candidate's first lane must lie inside the
/// whole region or on its boundary within tolerance; a path outside a periodic band splits nothing. Testing one loop
/// alone cannot classify a band, whose rims do not enclose polygons in the parameter plane.
///
/// # Errors
/// [`BlendError::NotManifold`] if a planned boundary cannot be classified.
///
/// # Cost
/// The vertices of each cut and of each boundary lane once, then a search over the paths of the cuts by their
/// vertices, and per first cut of a path in a region one classification; the lane specifications of a region are
/// cloned only for the first candidate classified in it. A piece has a handful of cuts; the classifier is shared with
/// created faces.
fn find_chord(
    world: &World,
    surface: &Surface,
    facing: Facing,
    regions: &[PlannedRegion],
    open: &[PlannedLane],
) -> Result<Option<RegionChord>, BlendError> {
    let mut plans: Vec<Option<Vec<LoopSpec>>> = vec![None; regions.len()];
    // Where the first cut of a path lies in a region: a path is judged by its first cut alone, at its middle.
    let mut places: Vec<Vec<Option<Containment>>> = vec![vec![None; open.len()]; regions.len()];
    let rims: Vec<(usize, usize, BTreeSet<VertexId>)> = regions
        .iter()
        .enumerate()
        .flat_map(|(at, r)| {
            r.loops
                .iter()
                .enumerate()
                .map(move |(boundary, lanes)| (at, boundary, lanes.iter().filter_map(|l| l.start(world)).collect()))
        })
        .collect();
    // The start and the end of each cut run along its direction; run against it, the two change places.
    let vertices: Vec<[Option<VertexId>; 2]> = open.iter().map(|c| [c.start(world), c.end(world)]).collect();
    let start_of = |(k, forward): (usize, bool)| vertices[k][usize::from(!forward)];
    let end_of = |(k, forward): (usize, bool)| vertices[k][usize::from(forward)];
    for (at, boundary, rim) in &rims {
        let mut stack: Vec<Vec<(usize, bool)>> = Vec::new();
        for k in 0..open.len() {
            for forward in [true, false] {
                if start_of((k, forward)).is_some_and(|v| rim.contains(&v)) {
                    stack.push(vec![(k, forward)]);
                }
            }
        }
        while let Some(path) = stack.pop() {
            let start = start_of(path[0]).expect("checked above");
            let end = end_of(path[path.len() - 1]).expect("an open cut has vertices");
            if rim.contains(&end) {
                let first = path[0].0;
                let place = match places[*at][first] {
                    Some(place) => place,
                    None => {
                        let cut = &open[first];
                        let e = world.edge(cut.edge);
                        let probe = cut.pcurve.eval((e.t0() + e.t1()) / 2.0);
                        let specs = plans[*at].get_or_insert_with(|| regions[*at].loop_specs());
                        let place = PlannedFace::new(world, surface, facing, specs)
                            .try_classify(probe)
                            .ok_or_else(|| BlendError::NotManifold(vec![surface.eval(probe.x, probe.y)]))?;
                        places[*at][first] = Some(place);
                        place
                    }
                };
                if place == Containment::Outside {
                    // No path that begins with this cut is a chord.
                    stack.retain(|other| other[0].0 != first);
                    continue;
                }
                if end != start {
                    let lanes = path
                        .iter()
                        .map(|&(k, forward)| if forward { open[k].clone() } else { open[k].reversed() })
                        .collect();
                    let mut used: Vec<usize> = path.iter().map(|&(k, _)| k).collect();
                    used.sort_unstable();
                    return Ok(Some(RegionChord {
                        region: *at,
                        boundary: *boundary,
                        lanes,
                        used,
                    }));
                }
                continue;
            }
            for k in 0..open.len() {
                if path.iter().any(|&(x, _)| x == k) {
                    continue;
                }
                for forward in [true, false] {
                    // A chord passes a vertex once: one that came back to it (four cuts meet where three blends do)
                    // would be no cut of the region in two.
                    let again = end_of((k, forward)).is_some_and(|v| path.iter().any(|&l| start_of(l) == Some(v)));
                    if start_of((k, forward)) == Some(end) && !again {
                        let mut next = path.clone();
                        next.push((k, forward));
                        stack.push(next);
                    }
                }
            }
        }
    }
    Ok(None)
}

/// Splits the region of a ring piece that holds the closed cut `ring` around the surface in two: a cut around the band
/// between its two rims (a rim of a disc rounded with more than its height, cut by the face beyond the wall) leaves a
/// part between it and each rim. A loop stays on the side of the ring it lies on across the band, and the ring runs
/// against the loops around the surface on its side, as the two rims of a band do. A side without such a loop (at a
/// pole of the blend) takes the ring in the other direction.
///
/// # Preconditions
/// `ring` runs around the surface, on a piece of a blend, and `regions` hold a loop around it.
fn split_at_ring_around(
    world: &World,
    traced: &Traced,
    surface: &Surface,
    regions: &mut Vec<PlannedRegion>,
    ring: PlannedLane,
) {
    let e = world.edge(ring.edge);
    let middle = (e.t0() + e.t1()) / 2.0;
    let piece = regions[0].piece;
    let band = traced.pieces[piece].band();
    let centre = (band.min + band.max) * 0.5;
    let facing = traced.sheet.pieces[piece].facing;
    let aligned = align(surface, std::slice::from_ref(&ring), world, Some(centre), facing);
    let ring = aligned.into_iter().next().expect("one lane in, one lane out");
    let drift = loop_drift(world, std::slice::from_ref(&ring));
    // Across the band: the parameter in which the ring does not run around.
    let along_u = drifts_a_period(drift.x, surface.periods().0);
    let across = |uv: Vec2| {
        let near = surface.unrolled(uv, centre);
        if along_u { near.y } else { near.x }
    };
    let place = across(ring.pcurve.eval(middle));
    let of_loop = |lanes: &Vec<PlannedLane>| {
        let first = &lanes[0];
        let x = world.edge(first.edge);
        across(first.pcurve.eval((x.t0() + x.t1()) / 2.0))
    };
    let around = |lanes: &Vec<PlannedLane>| is_around(surface, loop_drift(world, lanes));
    // The region whose loops around the surface enclose the ring across the band, or the first with such a loop.
    let holder = regions
        .iter()
        .position(|r| {
            let sides: Vec<Ordering> = r
                .loops
                .iter()
                .filter(|&l| around(l))
                .map(|l| {
                    compare_exact(
                        of_loop(l),
                        place,
                        "places across the band of curves that do not meet there",
                    )
                })
                .collect();
            sides.contains(&Ordering::Less) && sides.contains(&Ordering::Greater)
        })
        .or_else(|| regions.iter().position(|r| r.loops.iter().any(around)))
        .expect("a ring piece has a loop around its surface");
    let region = regions.remove(holder);
    let (low, high): (Vec<Vec<PlannedLane>>, Vec<Vec<PlannedLane>>) = region.loops.into_iter().partition(|l| {
        compare_exact(
            of_loop(l),
            place,
            "places across the band of curves that do not meet there",
        ) == Ordering::Less
    });
    // The ring for the side that holds a loop around the surface, against that loop.
    let against = |loops: &[Vec<PlannedLane>]| {
        loops.iter().find(|l| around(l)).map(|l| {
            let same_way = compare_exact(
                loop_drift(world, l).dot(drift),
                0.0,
                "two drifts of whole periods along one direction, far from zero",
            ) == Ordering::Greater;
            if same_way { ring.reversed() } else { ring.clone() }
        })
    };
    let (low_ring, high_ring) = match (against(&low), against(&high)) {
        (Some(a), Some(b)) => (a, b),
        (Some(a), None) => {
            let b = a.reversed();
            (a, b)
        }
        (None, Some(b)) => (b.reversed(), b),
        (None, None) => unreachable!("the holder of the ring has a loop around the surface"),
    };
    for (mut loops, ring) in [(low, low_ring), (high, high_ring)] {
        loops.push(vec![ring]);
        regions.push(PlannedRegion { piece, loops });
    }
}

/// The lanes of a loop or a path with their curves in the parameter plane moved by whole periods so that they form a
/// chain, starting at `anchor` (up to whole periods) or where the first lane starts, and running along every pole
/// with the face facing `facing` on its side ([`GeometricAlgorithmsSurface::align_loop`]).
pub(super) fn align(
    surface: &Surface,
    lanes: &[PlannedLane],
    world: &World,
    anchor: Option<Vec2>,
    facing: Facing,
) -> Vec<PlannedLane> {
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
        .map(|(pcurve, l)| PlannedLane { pcurve, ..l.clone() })
        .collect()
}

/// C6, the choice: which regions stay so that every edge has exactly two lanes, which run against each other, but for
/// an edge of the rim of a sheet body (`rim`) that no region uses, which keeps its one lane. A region
/// at a free curve of the sheet goes; a region in the wedge of another blend of the round goes
/// ([`in_another_wedge`]), the first decision for every region; at a cut between two pieces that meet in no mitre inside a common support, of the regions still
/// open the one of each on the side of the edge of the other goes; then an edge with one lane of the body asks for
/// exactly one region running against it, and a region that stays asks the same at each of its edges; a region at an
/// edge where no partner is possible goes. Repeated until nothing changes; the rule that every edge has two lanes
/// stays as the check of the result.
///
/// The regions are faces of the sheet, their places the keys of their edges (`key`, the edge of the counterpart on the
/// side of the body, or of a cut between two pieces the edge of one of them): at a place it counts the lanes of the
/// faces of the body that stay and the lanes of the regions on the edges of that key, which run as the key does.
///
/// # Errors
/// [`BlendError::NotManifold`] with the middles of the edges whose lanes do not come out at two.
#[allow(clippy::too_many_arguments, reason = "the tables of the sewing the choice reads")]
fn choose(
    world: &World,
    body: BodyId,
    traced: &Traced,
    regions: &[Region],
    lost: &BTreeSet<FaceId>,
    cuts: &[SewCut],
    free_edges: &BTreeSet<EdgeId>,
    rim: &BTreeSet<EdgeId>,
    edge_ranges: &[(f64, f64)],
    key: &dyn Fn(EdgeId) -> EdgeId,
) -> Result<Vec<bool>, BlendError> {
    let consumed = world.body(body).faces().all(|f| lost.contains(&f.id()));
    // None: undecided.
    let mut state: Vec<Option<bool>> = vec![None; regions.len()];
    for (k, r) in regions.iter().enumerate() {
        if r.loops.iter().flatten().any(|l| free_edges.contains(&key(l.edge))) {
            state[k] = Some(false);
        }
    }
    // First: a region of a blend in the wedge of another blend of the round goes.
    for (k, r) in regions.iter().enumerate() {
        if state[k].is_none() && r.piece < traced.pieces.len() && in_another_wedge(world, traced, r, edge_ranges) {
            state[k] = Some(false);
        }
    }
    // Then, at a cut between two pieces that meet in no mitre inside a common support: of the regions still open, the
    // one on the side of the edge of the other goes, it lies in its wedge near the cut. At a mitre inside a common
    // support the region of each that stays lies on the side of the edge of the other, where the side of the edge
    // would choose wrongly.
    for cut in cuts {
        let (SewOther::Piece(j), Some(edge)) = (cut.other, cut.edge) else {
            continue;
        };
        if traced.mitres.contains(&[cut.piece.min(j), cut.piece.max(j)]) {
            continue;
        }
        let e = world.edge(edge);
        let p = e.middle();
        let tangent = e.curve().derivative((e.t0() + e.t1()) / 2.0);
        for (me, other) in [(cut.piece, j), (j, cut.piece)] {
            let other_normal = side_of_edge(traced, other, p);
            for (k, r) in regions.iter().enumerate() {
                if r.piece != me {
                    continue;
                }
                let Some(l) = r.loops.iter().flatten().find(|l| key(l.edge) == edge) else {
                    continue;
                };
                // The direction into the region, perpendicular to the edge in the tangent plane of the piece: the
                // region lies left of its lane seen from the normal of its face.
                let normal = face_normal(traced, me, p);
                let along = if l.direction == Direction::Along {
                    tangent
                } else {
                    -tangent
                };
                let inward = normal.cross(along);
                let in_wedge = match toward_wedge(&traced.pieces[other], inward, other_normal) {
                    Comparison::Greater => true,
                    // Along the rim of the wedge of the other within the tolerance, the region lies in it no more
                    // than beside it: this rule does not decide it, and it stays open for the others.
                    Comparison::Within | Comparison::Less => false,
                };
                if in_wedge && state[k].is_none() {
                    state[k] = Some(false);
                }
            }
        }
    }
    // The lanes of the body at a place, those of the faces that stay: the place of a cut between two pieces is an edge
    // of the sheet, whose lanes are those of regions.
    let lanes_of = |e: EdgeId| -> Vec<Direction> {
        world
            .edge(e)
            .lanes()
            .filter(|l| l.face().body().id() == body && !lost.contains(&l.face().id()))
            .map(|l| l.direction())
            .collect()
    };
    let mut changed = true;
    while changed {
        changed = false;
        let mut at_edge: BTreeMap<EdgeId, Vec<(usize, Direction)>> = BTreeMap::new();
        for (k, r) in regions.iter().enumerate() {
            if state[k] == Some(false) {
                continue;
            }
            for l in r.loops.iter().flatten() {
                at_edge.entry(key(l.edge)).or_default().push((k, l.direction));
            }
        }
        for (&e, candidates) in &at_edge {
            let body = lanes_of(e);
            let kept: Vec<&(usize, Direction)> = candidates.iter().filter(|c| state[c.0] == Some(true)).collect();
            let open: Vec<&(usize, Direction)> = candidates.iter().filter(|c| state[c.0].is_none()).collect();
            match body[..] {
                [d] => {
                    let fits: Vec<&&(usize, Direction)> = open.iter().filter(|c| c.1 != d).collect();
                    if kept.is_empty() && fits.len() == 1 && open.len() == 1 {
                        state[fits[0].0] = Some(true);
                        changed = true;
                    }
                    for c in &open {
                        if c.1 == d || !kept.is_empty() {
                            state[c.0] = Some(false);
                            changed = true;
                        }
                    }
                }
                [] => {
                    if let [k] = kept[..] {
                        for c in &open {
                            if c.1 != k.1 && open.len() == 1 {
                                state[c.0] = Some(true);
                                changed = true;
                            } else if c.1 == k.1 {
                                state[c.0] = Some(false);
                                changed = true;
                            }
                        }
                    } else if kept.is_empty() && open.len() == 1 {
                        state[open[0].0] = Some(false);
                        changed = true;
                    }
                }
                _ => {
                    for c in &open {
                        state[c.0] = Some(false);
                        changed = true;
                    }
                }
            }
        }
        // With no face of the body left nothing asks for a region at its edges: a region not excluded above stays, as
        // the start of a result that closes by itself, and every edge of it asks for the rest. A wrong start does not
        // come out at two lanes per edge and fails below.
        if !changed
            && consumed
            && let Some(k) = state.iter().position(Option::is_none)
        {
            state[k] = Some(true);
            changed = true;
        }
    }
    let mut wrong = Vec::new();
    let mut at_edge: BTreeMap<EdgeId, Vec<Direction>> = BTreeMap::new();
    for (k, r) in regions.iter().enumerate() {
        if state[k] != Some(true) {
            if state[k].is_none() {
                let e = world.edge(r.loops[0][0].edge);
                wrong.push(e.middle());
            }
            continue;
        }
        for l in r.loops.iter().flatten() {
            at_edge.entry(key(l.edge)).or_default().push(l.direction);
        }
    }
    // Every place of an edge has two lanes that run against each other: the faces on both sides of it lie on one
    // side of the shell each.
    for (&e, directions) in &at_edge {
        let mut all = directions.clone();
        all.extend(lanes_of(e));
        if !matches!(all[..], [a, b] if a != b) {
            let x = world.edge(e);
            wrong.push(x.middle());
        }
    }
    // Every edge of a face that stays, also one no region uses, keeps the lanes it had: two, or the one of an edge of
    // the rim of a sheet body (`rim`). With fewer it loses a lane with the lost faces, or is a rim of the blend's
    // sheet no region took: the body would be open there.
    for f in world.body(body).faces().filter(|f| !lost.contains(&f.id())) {
        for l in f.lanes() {
            let e = l.edge().id();
            let had = if rim.contains(&e) { 1 } else { 2 };
            if !at_edge.contains_key(&e) && lanes_of(e).len() != had {
                let x = world.edge(e);
                wrong.push(x.middle());
            }
        }
    }
    if !wrong.is_empty() {
        return Err(BlendError::NotManifold(wrong));
    }
    Ok(state.into_iter().map(|s| s == Some(true)).collect())
}

/// Whether the region `region` of a blend lies in the wedge of another blend of the round: its point ([`probe`]) lies,
/// in the cross section of that blend through it (inside the range of that piece), between the centre and both
/// contact points as seen from the centre, beyond the ball (farther than the radius, plus the linear resolution, from
/// the centre), and on the side of the centre of the tangent plane of each support at its contact point. That is the
/// region between the strip and the sheet: material that goes for a convex blend, air that becomes material for a
/// concave one. A region there goes.
///
/// # Cost
/// Per other piece the cross section through the point and its centre and contact points.
fn in_another_wedge(world: &World, traced: &Traced, region: &Region, edge_ranges: &[(f64, f64)]) -> bool {
    let me = &traced.pieces[region.piece];
    let Some(uv) = probe(world, &me.blended.surface, region) else {
        return false;
    };
    in_wedge_of_another(traced, region.piece, me.blended.surface.eval(uv.x, uv.y), edge_ranges)
}

/// Whether the point `x` of the blend of the piece `piece` lies in the wedge of another blend of the round: see
/// [`in_another_wedge`].
///
/// # Cost
/// Per other piece the cross section through the point and its centre and contact points.
fn in_wedge_of_another(traced: &Traced, piece: usize, x: Vec3, edge_ranges: &[(f64, f64)]) -> bool {
    let me = &traced.pieces[piece];
    traced.pieces.iter().enumerate().any(|(j, other)| {
        j != piece
            && other.edge != me.edge
            && beside_ball(other, x).is_some_and(|off| match classify(off, LINEAR_RESOLUTION) {
                // On the sphere of the ball within the resolution, the point lies neither beyond nor inside it.
                Comparison::Within => false,
                Comparison::Greater => other.convex,
                Comparison::Less => !other.convex,
            })
            // Beyond the contact curves of the other no ball of it touches anything: its wedge ends with them. The
            // extension of the round of an edge reaches over the next edge of a slight kink, whose own round lies a
            // hair beside that ball.
            && other
                .blended
                .section_through(x, (other.range.0 + other.range.1) / 2.0)
                .is_ok_and(|u| !beyond_contacts_at(traced, j, u, edge_ranges[j]))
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
/// it lies inside the range of the piece and holds `x` in that sector; none elsewhere.
///
/// # Cost
/// The cross section through the point and its centre and contact points.
fn ball_sector(piece: &super::trace::TracedPiece, x: Vec3) -> Option<BallSector> {
    let (a, b) = piece.range;
    let u = piece.blended.section_through(x, (a + b) / 2.0).ok()?;
    if !inside(a, b, u) {
        return None;
    }
    let centre = piece.blended.centre_at(u);
    let left = piece.blended.contact_at(pm_geometry::SupportSide::Left, u).ok()?;
    let right = piece.blended.contact_at(pm_geometry::SupportSide::Right, u).ok()?;
    let d = x - centre;
    // Between both contact directions: d = α·(left − centre) + β·(right − centre) with α, β ≥ 0, in their plane.
    let (l, r) = (left - centre, right - centre);
    // Contact directions without an angle between them span no wedge.
    let n = l.cross(r).normalized()?;
    // (d × r) · n is the offset of x from the line of the contact direction r in their plane times |r|, and alike
    // (l × d) · n for l: within the linear resolution of either line, x lies on the rim of the wedge, which belongs to
    // it.
    let between = |a: Vec3, b: Vec3, lever: f64| match classify(a.cross(b).dot(n), LINEAR_RESOLUTION * lever) {
        Comparison::Within | Comparison::Greater => true,
        Comparison::Less => false,
    };
    (between(d, r, r.length()) && between(l, d, l.length())).then(|| BallSector {
        centre,
        contacts: [left, right],
        beyond: piece.blended.beyond_section(x, u, centre, left),
    })
}

/// The place of a point in the cross section of a blend ([`ball_sector`]). The contacts lie at the distances of the
/// section from the centre: the radius, or the offset of their side.
struct BallSector {
    /// The centre of the ball.
    centre: Vec3,
    /// The contact points on both supports.
    contacts: [Vec3; 2],
    /// How far the point lies beyond the sheet in the cross section ([`pm_geometry::Blended::beyond_section`]).
    beyond: f64,
}

/// Where `x` lies against the ball of `piece`, as far as its cross section through `x` sees it: the distance of `x`
/// from the centre less the radius, if `x` lies in the sector of the cross section ([`ball_sector`]) and on the side of
/// the centre of the tangent plane of each support at its contact point; none elsewhere. Beyond the ball (positive)
/// that is the spandrel between strip and sheet, inside it (negative) the region the ball sweeps.
///
/// # Cost
/// The cross section through the point and its centre and contact points.
fn beside_ball(piece: &super::trace::TracedPiece, x: Vec3) -> Option<f64> {
    let sector = ball_sector(piece, x)?;
    // (x − c) · (centre − c) is the distance of x from the tangent plane of the support at c, towards the centre, times
    // the distance of c from the centre. On that plane within the resolution, x lies on the support, not between it and
    // the sheet. Also of a chamfer: the planes are those of the supports, not of the sheet.
    sector
        .contacts
        .iter()
        .all(|&c| {
            match classify(
                (x - c).dot(sector.centre - c),
                LINEAR_RESOLUTION * c.dist(sector.centre),
            ) {
                Comparison::Greater => true,
                Comparison::Within | Comparison::Less => false,
            }
        })
        .then_some(sector.beyond)
}

/// The intervals into which [`check_sheet`] divides each curve of the sheet, measuring at their ends: two, the ends and
/// the middle. A curve off a piece it bounds is off at a joint whose two blends disagree, the deviation growing from
/// one end of the cross curve to the other, or along the
/// construction of the curve; both show at an end or the middle. The full check of the result measures at every span.
/// Not more: the check runs in every blend, and eight intervals added up to 15 % to the evaluations of the small
/// analytic rounds, whose own work is a few hundred evaluations. Depends on nothing else.
const SHEET_CHECK_INTERVALS: usize = 2;

/// The invariant of the sheet that phase B establishes and phase C builds on, checked before C1 makes an edge of any
/// curve: every curve of the rim of a piece lies on the surface of that piece within its tolerance, at the same
/// parameter on its curve there ([`GeometricAlgorithmsCurve::worst_on_surface`], at the ends of
/// [`SHEET_CHECK_INTERVALS`] intervals), up to the rounding of a distance computed from coordinates
/// ([`MODEL_SPACING`]): phase B gives the cross curve of a joint the distance of the second blend from it as its
/// tolerance, measured the same way along another path of evaluation, and the two differed in the last bit. A curve
/// that bounds two pieces (the cross curve of a joint, the contact curve of a mitre) lies on both.
///
/// A curve off a piece it bounds is a bug of phase B ([`BugKind::Check`] with the blended edges or vertices of the
/// pieces it bounds, the curve, the piece, the deviation and the point), not a failure of the sewing.
///
/// # Cost
/// Per use of a curve in a loop of a piece `SHEET_CHECK_INTERVALS` + 1 evaluations of the curve, of its curve on the
/// surface and of the surface; no allocation.
fn check_sheet(world: &World, sheet: &super::sheet::Sheet) {
    let name = |cell: &BlendCell| match *cell {
        BlendCell::Blend(e) | BlendCell::End(e, _) => world.edge(e).name().cloned(),
        BlendCell::Corner(v) => world.vertex(v).name().cloned(),
    };
    for (i, piece) in sheet.pieces.iter().enumerate() {
        for u in piece.loops.iter().flatten() {
            let c = &sheet.curves[u.curve];
            let at: [f64; SHEET_CHECK_INTERVALS + 1] =
                std::array::from_fn(|k| part_bound(c.t0, c.t1, SHEET_CHECK_INTERVALS, k));
            let (deviation, t) = c.curve.worst_on_surface(&piece.surface, &u.pcurve, &at);
            let held = compare_exact(
                deviation,
                c.tol + MODEL_SPACING,
                "a deviation against the tolerance it is checked against: the tolerance is the contract, a deviation at \
                 it holds",
            ) != Ordering::Greater;
            if held {
                continue;
            }
            let bounded: Vec<usize> = (0..sheet.pieces.len())
                .filter(|&k| sheet.pieces[k].loops.iter().flatten().any(|x| x.curve == u.curve))
                .collect();
            Bug::raise(
                BugKind::Check,
                Module::Operations,
                bounded.iter().filter_map(|&k| name(&sheet.pieces[k].cell)).collect(),
                format!(
                    "curve {} of the sheet, a rim of the pieces {bounded:?}, lies {deviation:e} off piece {i} at {:?}, \
                     beyond its tolerance {:e}",
                    u.curve,
                    c.curve.eval(t),
                    c.tol
                ),
            );
        }
    }
}

/// Part of phase D, here because C7 removes the lost faces: every lost face that is no strip (consumed in C5 or lost
/// with them) lies beyond the sheet of a piece of the round, which the round removes (convex) or fills (concave).
/// Tested at one point inside each such face ([`FaceAlgorithmsFaceRef::inner_point`]): beyond the ball of some piece,
/// in the sector of its cross section ([`ball_sector`]). A lost face outside every spandrel is a wrong decision of C5
/// and a bug ([`BugKind::Check`] with the face and the point), not a result.
///
/// The limit: one point per face, so that a face only partly outside the spandrels is found only where its point lies
/// there.
///
/// # Cost
/// Per lost face that is no strip an inner point and a cross section per piece.
fn check_lost(world: &World, traced: &Traced, lost: &BTreeSet<FaceId>, strips: &[FaceId]) {
    for &f in lost {
        if strips.binary_search(&f).is_ok() || world.faces().try_get(f).is_none() {
            continue;
        }
        let face = world.face(f);
        let x = face.point(face.inner_point());
        if !traced.pieces.iter().any(|piece| {
            // Within the resolution of the sphere of the ball, the point lies on the rim of the spandrel.
            ball_sector(piece, x).is_some_and(|sector| match classify(sector.beyond, LINEAR_RESOLUTION) {
                Comparison::Within | Comparison::Greater => true,
                Comparison::Less => false,
            })
        }) {
            Bug::raise(
                BugKind::Check,
                Module::Operations,
                vec![face.name().clone()],
                format!("the blend loses {f:?}, which lies beyond no sheet of the round at {x:?}"),
            );
        }
    }
}

/// Points per lane of the outer loop of a region whose polygon in the parameter plane of its surface gives the point
/// inside it that [`in_another_wedge`] tests: as for [`winds_around`].
const PROBE_SAMPLES: usize = WINDING_SAMPLES;

/// A point inside the region of a blend: the centroid of the polygon of its outer loop in the parameter plane of its
/// surface ([`PROBE_SAMPLES`] points per lane), if the loop holds it; empty for a region whose polygon has no area or
/// whose centroid lies outside it (a crescent). An outer loop around the surface closes no polygon there: the region is
/// a band, whose point comes from [`band_probe`].
fn probe(world: &World, surface: &Surface, region: &Region) -> Option<Vec2> {
    let drift = loop_drift(world, &region.loops[0]);
    if is_around(surface, drift) {
        return band_probe(world, surface, region, drift);
    }
    let mut polygon = Vec::new();
    for l in &region.loops[0] {
        let e = world.edge(l.edge);
        for n in 0..PROBE_SAMPLES {
            let t = match l.direction {
                Direction::Along => part_bound(e.t0(), e.t1(), PROBE_SAMPLES, n),
                Direction::Against => part_bound(e.t1(), e.t0(), PROBE_SAMPLES, n),
            };
            polygon.push(l.pcurve.eval(t));
        }
    }
    let (mut area, mut sum) = (0.0, Vec2::ZERO);
    for (n, &a) in polygon.iter().enumerate() {
        let b = polygon[(n + 1) % polygon.len()];
        let w = a.cross(b);
        area += w;
        sum = sum + (a + b) * w;
    }
    // Only an area of exactly zero leaves the centroid undefined; a tiny one gives a centroid far off, which the test
    // of the loop below rejects.
    let empty = compare_exact(
        area,
        0.0,
        "a divisor, undefined only at zero; the test of the loop decides the rest",
    );
    if empty == Ordering::Equal {
        return None;
    }
    let centroid = sum * (1.0 / (3.0 * area));
    holds(world, surface, &region.loops[0], centroid).then_some(centroid)
}

/// A point inside a region whose outer loop runs around `surface` with the net `drift`: halfway across the band from
/// the middle of a lane of that loop to the nearest place, around the surface, on its other loops, the first such point
/// of the lanes in order that the region holds. Empty for a band without another loop (a pole on its other side).
///
/// Example: the round of the rim of a hole near the wall of a boss, where the strips of the two rounds overlap, loses a
/// disc beyond its cut with the round of the wall; the band that stays has a cut in its outer rim and the rim of the
/// hole as its inner one, and the centroid of the open polygon of the outer rim says nothing about it.
///
/// # Cost
/// [`PROBE_SAMPLES`] points per lane of the other loops; per lane tried one search among them and, on a band that cuts
/// have split, one classification.
fn band_probe(world: &World, surface: &Surface, region: &Region, drift: Vec2) -> Option<Vec2> {
    let (period_u, period_v) = surface.periods();
    let around_u = drifts_a_period(drift.x, period_u);
    let period = if around_u { period_u } else { period_v }?;
    let around = |p: Vec2| if around_u { p.x } else { p.y };
    let across = |p: Vec2| if around_u { p.y } else { p.x };
    let others: Vec<Vec2> = region.loops[1..]
        .iter()
        .flatten()
        .flat_map(|l| {
            let e = world.edge(l.edge);
            (0..PROBE_SAMPLES).map(move |n| l.pcurve.eval(part_bound(e.t0(), e.t1(), PROBE_SAMPLES, n)))
        })
        .collect();
    // Two closed rims and nothing else: a place halfway across lies between them by construction.
    let uncut = region.loops.iter().all(|l| l.len() == 1);
    let face = world.face(region.face);
    region.loops[0].iter().find_map(|l| {
        let e = world.edge(l.edge);
        let middle = l.pcurve.eval((e.t0() + e.t1()) / 2.0);
        let apart = |p: Vec2| {
            let d = (around(p) - around(middle)).rem_euclid(period);
            smaller_exact(
                d,
                period - d,
                "the two ways around a period, the shorter of which is the distance; a tie \
                                          is either",
            )
        };
        let nearest = others.iter().copied().min_by(|&p, &q| {
            compare_exact(
                apart(p),
                apart(q),
                "distances around the surface of samples of a rim, the nearest of which stands across the band; a tie \
                 keeps the first",
            )
        })?;
        let halfway = (across(middle) + across(nearest)) / 2.0;
        let inside_band = if around_u {
            Vec2::new(middle.x, halfway)
        } else {
            Vec2::new(halfway, middle.y)
        };
        (uncut || face.try_classify(inside_band) == Some(Containment::Inside)).then_some(inside_band)
    })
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
        Circle, Circle2, Curve, CurveEval, Cylinder, Frame, Frame2, Line, Line2, PCurve, PCurveEval, Plane, Surface,
        SurfaceCurve, SurfaceEval,
    };
    use pm_naming::Token;
    use pm_numerics::{Box2, LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, Vec2, Vec3};
    use pm_oriented_geometry::prelude::*;
    use pm_topology::{BodyId, Direction, FaceId, LaneId, LaneSpec, LoopSpec, World};

    use super::super::sheet::{SheetCurve, SheetCurveKind};
    use super::{
        BranchEnds, CutPlace, IntersectionBranch, SewCut, SewOther, check_sheet, is_its_cap_edges, paths_between,
        rim_against_ring, rim_against_ring_around, split_cuts,
    };
    use crate::imprint::{GroupMember, ImprintEdge, PointGroups};
    use crate::prelude::*;

    /// The sheet of the rounds of radius `radius` along `edges` of `body`, traced, with the points the table of the
    /// sewing starts with, its corners; `later` are the edges a later round blends.
    fn traced_with_its_corners(
        world: &World,
        body: BodyId,
        (edges, later): (Vec<pm_topology::EdgeId>, &[pm_topology::EdgeId]),
        radius: f64,
    ) -> (super::Traced, Vec<super::SewPoint>) {
        use crate::blend::BlendOptions;
        use crate::blend::definition::chains_of_whole_edges as chains;
        use crate::blend::trace::{Continuations, Tracing, trace};
        let spec = crate::BlendChainSpec {
            edges,
            section: Arc::new(pm_geometry::BlendSection::circular(pm_geometry::Law::Constant(radius))),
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
        .expect("the edges can be rounded");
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

    /// The curves of the sheet that bound its piece `i`.
    fn curves_of(traced: &super::Traced, i: usize) -> std::collections::BTreeSet<usize> {
        traced.sheet.pieces[i].loops.iter().flatten().map(|u| u.curve).collect()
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

    #[test]
    fn the_cut_of_two_closely_joined_pieces_holds_nothing_inside_both() {
        // The top of a block with rounded corners, its rim one chain of straight edges and quarter circles: every
        // piece is joined closely to the next, and the cut of each such pair, computed all the same, finds their
        // cross circle and nothing inside both. The check agrees and says nothing.
        let mut world = World::new();
        let body = crate::blend_tests::rounded_block(&mut world);
        let rim = edge_from(&world, body, Vec3::new(3.0, 0.0, 10.0), Vec3::new(17.0, 0.0, 10.0));
        let (traced, points) = traced_with_its_corners(&world, body, (vec![rim], &[]), 1.0);
        let events = std::collections::BTreeMap::new();
        let mut joined = 0;
        for i in 0..traced.pieces.len() {
            for j in i + 1..traced.pieces.len() {
                if !super::joined_closely(&world, &traced, i, j) {
                    continue;
                }
                joined += 1;
                let (ci, cj) = (curves_of(&traced, i), curves_of(&traced, j));
                let through = super::shared_points(&traced.sheet, &events, &points, (i, j), (&ci, &cj));
                let cut = super::cut_of_two_pieces(&world, &traced, (i, j), (&ci, &cj), &through, &points)
                    .expect("the cut of two pieces that continue each other")
                    .expect("their tight bands meet at the joint");
                let (a, b) = (&traced.pieces[i], &traced.pieces[j]);
                assert!(
                    cut.branches.iter().all(|branch| !super::lies_inside_both(branch, a, b)),
                    "pieces {i} and {j}: {:?}",
                    cut.branches
                );
                assert!(!cut.branches.is_empty(), "pieces {i} and {j} share their cross circle");
                super::joined_pieces_share_no_cut(&world, &traced, &events, &points, (i, j), (&ci, &cj));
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
        assert_eq!(traced.pieces.len(), 2);
        assert!(!super::joined_closely(&world, &traced, 0, 1));
        let events = std::collections::BTreeMap::new();
        let (ci, cj) = (curves_of(&traced, 0), curves_of(&traced, 1));
        // The crossing of their contact curves on the top is a point both share.
        let through = super::shared_points(&traced.sheet, &events, &points, (0, 1), (&ci, &cj));
        assert!(
            through.iter().any(|&(at, _)| at.dist(p(2.0, 2.0)) < 1e-6),
            "{through:?}"
        );
        let cut = super::cut_of_two_pieces(&world, &traced, (0, 1), (&ci, &cj), &through, &points)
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
            super::joined_pieces_share_no_cut(&world, &traced, &events, &points, (0, 1), (&ci, &cj));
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
        assert!(!super::joined_closely(&world, &traced, i, j));
        let events = std::collections::BTreeMap::new();
        let (ci, cj) = (curves_of(&traced, i), curves_of(&traced, j));
        let through = super::shared_points(&traced.sheet, &events, &points, (i, j), (&ci, &cj));
        let cut = super::cut_of_two_pieces(&world, &traced, (i, j), (&ci, &cj), &through, &points)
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
                if super::joined_closely(&world, &traced, p, q) {
                    let (cp, cq) = (curves_of(&traced, p), curves_of(&traced, q));
                    super::joined_pieces_share_no_cut(&world, &traced, &events, &points, (p, q), (&cp, &cq));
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
        let regions = [0, 1].map(|k| {
            let piece = &traced.pieces[k];
            let band = piece.band();
            (band, piece.blended.surface.bounding_box(band))
        });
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

    #[test]
    fn the_paths_between_two_vertices_are_every_way_along_the_cuts_once_each() {
        let mut world = World::new();
        let [a, b, c] = [Vec3::ZERO, Vec3::X, Vec3::Y].map(|point| world.add_vertex(point, None, None));
        // Two ways from a to b, one of them through c.
        let cuts = [(a, b), (a, c), (c, b)];
        let vertex = |k: usize, side: usize| Some(if side == 0 { cuts[k].0 } else { cuts[k].1 });
        let paths = paths_between(&[0, 1, 2], &vertex, a, b).expect("a small search");
        assert_eq!(paths.len(), 2, "directly and through c");
        assert!(paths.contains(&vec![(0, true)]));
        assert!(paths.contains(&vec![(1, true), (2, true)]));
        let none = paths_between(&[1], &vertex, a, b).expect("a small search");
        assert!(none.is_empty(), "nothing leads to b");
    }

    #[test]
    fn a_search_for_paths_gives_up_instead_of_taking_all_memory() {
        let mut world = World::new();
        let [a, b, nowhere] = [Vec3::ZERO, Vec3::X, Vec3::Y].map(|point| world.add_vertex(point, None, None));
        // Parallel cuts between two vertices and a goal that none reaches: every walk back and forth is tried, the
        // factorial of the cuts.
        let mine: Vec<usize> = (0..40).collect();
        let vertex = |_: usize, side: usize| Some(if side == 0 { a } else { b });
        assert_eq!(paths_between(&mine, &vertex, a, nowhere), None);
    }

    /// The frame of the surfaces of the tests.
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
        let is = |from: f64, to: f64, lift: f64| is_its_cap_edges(&branch_on_the_top(top, from, to, lift), top, &caps);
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
        assert!(!is_its_cap_edges(&branch_on_the_top(top, 12.0, 26.0, 0.0), top, &[]));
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
        check_sheet(&world, &joint([a, b], 0.0));
        check_sheet(&world, &joint([a, b], pm_numerics::LINEAR_RESOLUTION / 2.0));
    }

    #[test]
    fn a_cross_curve_beside_one_of_the_blends_of_its_joint_is_a_bug_of_the_sheet() {
        let mut world = World::new();
        let [a, b] = two_edges(&mut world);
        // Ten times its tolerance beside the second blend: a bug that names the curve, the pieces and the point.
        let sheet = joint([a, b], 10.0 * pm_numerics::LINEAR_RESOLUTION);
        let payload = pm_errors::Bug::guard(|| check_sheet(&world, &sheet)).expect_err("a bug of the sheet");
        assert_eq!(payload.kind, pm_errors::BugKind::Check);
        assert_eq!(payload.module, Some(pm_trace::Module::Operations));
        assert!(
            payload
                .detail
                .contains("curve 0 of the sheet, a rim of the pieces [0, 1]")
                && payload.detail.contains("off piece 1"),
            "{}",
            payload.detail
        );
        assert_eq!(payload.objects.len(), 2, "the blended edges of both pieces");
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
        // An unsplit cut is asked nothing.
        let whole = split_cuts(vec![line_cut()], &[], &g, |_, _| false);
        assert_eq!(pieces(&whole), vec![(0.0, LENGTH, Some([0, 1]))]);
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
