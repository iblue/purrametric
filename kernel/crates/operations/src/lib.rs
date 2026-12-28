//! Operations: they create and change bodies in a world. They get everything as finished parameters and know neither
//! the history of features nor references. They are methods of the world (the extension [`OperationsWorld`]): they
//! take IDs, write into the world and return the IDs of the new objects. The world they run on is the working copy
//! of the feature; the input state stays unchanged.
//!
//! # Names
//!
//! Operations invent no names. Every new face and every new body gets its name from the feature: as a parameter where
//! the feature knows the object before the call, otherwise through a callback the operation calls for every new
//! object with what the object arises from. The operation does not know what a name means, and the feature not in
//! which order the operation creates.
//!
//! Present are the operations the features Extrude, Revolve, Sweep and Loft need: [`OperationsWorld::planar_sheet`]
//! builds a planar sheet from a profile, [`OperationsWorld::extrude`], [`OperationsWorld::revolve`] and
//! [`OperationsWorld::sweep`] sweep it into a solid; [`OperationsWorld::curve_profile`] puts the curves of a profile
//! into the world, and [`OperationsWorld::extrude_curves`], [`OperationsWorld::revolve_curves`] and
//! [`OperationsWorld::sweep_curves`] sweep them into sheets; [`OperationsWorld::loft`] lofts a stack of planar sheets
//! into a solid, [`OperationsWorld::loft_surface`] the contours of sheets and of curves, closed or open, into sheets
//! ([`OperationsWorld::edge_profile`] takes edges of bodies as curves), and the boolean unites, subtracts and intersects
//! the tools with the bodies of a scope, on the building blocks of imprinting ([`OperationsWorld::split_edges`],
//! [`OperationsWorld::imprint_face`], [`PointGroups`]); [`OperationsWorld::merge_faces_along`] merges the faces a
//! boolean leaves side by side on one surface. Blends join with their feature. [`OperationsWorld::surface_sheet`] builds
//! a sheet of one face from a polygon in the parameter plane of any surface, for tests and tools.
#![cfg_attr(dylint_lib = "float_comparison", deny(float_comparison))]

mod align;
mod arrangement;
mod band;
mod blend;
mod boolean;
mod chains;
mod convex;
mod delete;
mod draft;
mod drafted;
mod enclosed;
mod extend;
mod extend_beside;
mod face_motion;
mod freeform;
mod freeform_split;
mod import;
mod imprint;
mod interference;
mod knit;
mod knit_gap;
pub use knit_gap::MAX_KNIT_TOLERANCE;
mod local;
mod loft;
mod meownurbs;
mod merge;
mod mutual_trim;
mod nested;
mod parameter_cut;
mod patch;
mod pipe_cut;
mod planar;
mod product;
mod profile;
mod projection;
mod recognize;
mod ruled;
mod sheet;
mod sides;
mod skin;
mod solid_offset;
mod subd;
mod sweep;
mod thicken;
mod unknit;

pub use arrangement::CandidatePair;
pub use band::{Band, BandEdge, BandError};
pub use blend::{
    BLEND_EXTENSION_LIMIT, BlendCell, BlendChainSpec, BlendError, BlendFailure, BlendOptions, BlendResult,
    BlendUnsupported, CONVEXITY_SAMPLES, Control, ControlPlace, ControlRef, CornerStyle, CourseKind, CourseMarker,
    ExtendTarget, MixedOrder, OlderRounds, OverflowPolicy, Propagation, SectionCourses, SewPartner, TangentEnds,
    Transition,
};
pub use boolean::shared::{ContactCurve, Contacts, SharedRegion};
pub use boolean::{BoolOp, BooleanError, BooleanResult};
pub use chains::{BesideEnd, BoundaryChain, ChainBranch, OpenEnd};
pub use draft::DraftError;
pub use enclosed::EnclosedRegion;
pub use extend::{ExtendError, Extended};
pub use extend_beside::{Beside, BesideShape, SectionLength};
pub use face_motion::MoveFacesError;
pub use freeform::{
    EdgeJoint, EdgeMiss, FREEFORM_MAX_SPANS, FREEFORM_ONE_SPAN_DEGREE, FreeformCut, FreeformEdge, FreeformEdgeChoice,
    FreeformError, FreeformFace, FreeformFaceEdits, FreeformReport, FreeformSpace, FreeformSpec, JointTarget,
    LightestNet, NoChartReason, TargetPart, TargetReason,
};
pub use import::{BoundaryEdge, BoundaryFace, BoundarySolid, BoundarySpec, ImportCell, ImportError};
pub use imprint::{EdgePieces, EdgeSplit, GroupError, GroupMember, ImprintEdge, PointGroup, PointGroups};
pub use interference::{
    Contact, InterferenceCache, InterferenceFrame, InterferenceItem, InterferencePair, InterferenceSolid, Meeting,
    PairRegion, SharedVolume, Undecided, interference, pair_region,
};
pub use knit::{KnitError, KnitSurvey, Knitted};
pub use local::{LocalOperationError, RebuildError};
pub use loft::{
    GuideInfluence, LoftAlignment, LoftCell, LoftEnds, LoftError, LoftPoint, LoftProfile, LoftRail, SectionPoint,
    SheetConnection, SheetGuide,
};
pub use meownurbs::{
    ClosedGap, Faired, GapClosing, MEOW_STRENGTH_DEFAULT, MeowCell, MeowError, MeowGuide, MeowPiece, MeowSheet,
    MeowSource, MissedPiece, NetFailure, NetFill,
};
pub use mutual_trim::{FaceSide, KeptPieces, SheetDivision, SheetPiece};
pub use parameter_cut::ParameterCutError;
pub use patch::PatchError;
pub use pipe_cut::{PipeCutError, PipeCutRim, PipeCutSource};
pub use planar::{AgainstCurve, BoundaryCurve, PlanarCell, PlanarError, PlanarSide};
pub use profile::{
    CurveFit, CurveProfile, ProfileContour, ProfileError, ProfileLoop, ProfilePlane, ProfileSegment, enclosed_area,
};
pub use projection::{ProjectedEnd, ProjectedPiece, Projection, ProjectionError, ProjectionFace};
pub use sheet::SheetError;
pub use skin::{FaceImage, OffsetFacesError, Skin, SkinCell, SkinError, SkinFace};
pub use solid_offset::SolidOffsetError;
pub use subd::SubdCell;
pub use sweep::{SweepCell, SweepEnd, SweepError, SweepOrientation, SweepPath, SweepPiece};
pub use thicken::{ThickenCell, ThickenError, Thickened};

use std::fmt::Debug;

use pm_errors::{Bug, BugKind};
use pm_geometric_algorithms::{Draft, NetSpace};
use pm_geometry::{Line, ParameterAxis, Plane, Surface};
use pm_naming::Name;
use pm_numerics::{Transform, Vec2, Vec3};
use pm_subd::Complex;
use pm_topology::{BodyId, EdgeChain, EdgeId, FaceId, Facing, World};
use pm_trace::Module;

/// The operations of this layer as methods of the world.
pub trait OperationsWorld {
    /// A sheet body of one face on `plane` bounded by `loops`, with the names `face` and `body`; returns its ID.
    ///
    /// 1. Checks every corner: the ends of the segments that meet there (by their direction) lie within the linear
    ///    resolution of the corner. Otherwise [`ProfileError::GapAtCorner`], before anything is created.
    /// 2. One body (a sheet named `body`), one shell, one vertex per corner at the point of the corner.
    /// 3. One edge per segment with its curve, range and name; start and end are the vertices of its corners, swapped
    ///    for a segment run against its curve. A loop without corners gives a ring edge.
    /// 4. The face on `plane`, `Outward`, named `face`; every lane has the direction of its segment and the curve of
    ///    the segment in the parameter plane of `plane` (exact, because the map into a plane is affine). A plane has
    ///    no period, so the curves need no alignment.
    ///
    /// The corners are passed instead of computed from the curves: two segments that meet share a vertex because they
    /// follow each other in the loop, a stored equality, not a decision with a tolerance. Whether the loops intersect
    /// or nest correctly is not checked; the caller guarantees it (e.g. the boundary of a region of a sketch).
    ///
    /// # Preconditions
    /// Every loop has as many corners as segments, or one segment without corners on a curve closed over its range;
    /// every curve lies in `plane` within the linear resolution; t0 < t1 for every segment.
    ///
    /// # Errors
    /// [`ProfileError::GapAtCorner`].
    ///
    /// # Cost
    /// O(segments); a vertex, an edge and a lane per segment.
    fn planar_sheet(
        &mut self,
        plane: Plane,
        loops: &[ProfileLoop],
        face: Name,
        body: Name,
    ) -> Result<BodyId, ProfileError>;

    /// Planar faces bounded by curves that close in one plane, each face a sheet of its own; returns the sheets.
    ///
    /// What is given is the boundary, not the area. The loose curves `curves` are joined at their common ends into
    /// chains, wherever they come from, and every closed chain is a loop, as the loops `loops` already are. A loop
    /// that lies in no other one is the outer contour of a face; the loops directly inside it are its holes; a loop
    /// inside a hole is an outer contour again.
    ///
    /// | The curves | Result |
    /// |---|---|
    /// | one closed chain | one face, one sheet |
    /// | closed chains inside each other | the outer one with those directly inside it as holes; a chain inside a hole bounds a further face |
    /// | closed chains beside each other | a face per chain, a sheet per face |
    /// | an end that joins no other curve | [`PlanarError::NotClosed`] |
    /// | more than two curves at a point | [`PlanarError::NotAChain`]; if one of them is closed by itself, a whole circle, [`PlanarError::NotClosed`] |
    /// | curves that cross, touch or lie on each other elsewhere than at a common end | [`PlanarError::Crosses`] |
    /// | a loop that encloses no area in the plane | [`PlanarError::NoArea`] |
    /// | curves that lie in no common plane, or on one line | [`PlanarError::NotPlanar`] |
    ///
    /// The steps are also the order of the errors.
    ///
    /// 1. The plane is the plane through the curves: its origin at the first point of the first curve, its x axis
    ///    towards the point of the curves farthest from it. Where a plane of `side` holds every curve within its
    ///    tolerance, it is the first such plane, exactly. Every curve lies in the plane, checked at its ends and two
    ///    points between.
    /// 2. Two ends of loose curves are one corner where they lie within the sum of the tolerances of their curves, at
    ///    most the largest tolerance a vertex holds; the vertex there gets the distance between them as its tolerance.
    /// 3. Every pair of curves whose boxes meet is intersected once: they may meet only where they follow each other
    ///    in a loop.
    /// 4. Every loop is turned by the sign of its area ([`pm_geometric_algorithms::PlanarLoop::signed_area`]), and
    ///    which loop lies inside which is decided by rays from points of the inner one
    ///    ([`pm_geometric_algorithms::PlanarLoop::winding`]).
    /// 5. The faces face as `side` tells ([`PlanarSide`]): along the normal of its plane that holds the curves;
    ///    without one so that the loop through a curve runs against a direction along it ([`AgainstCurve`]), against
    ///    the lane of an edge the new face then continues the face of that lane; without that along the normal of the
    ///    plane through the curves.
    /// 6. Per outer contour a sheet named by `name` with one face on the plane, `Outward`; a vertex per corner and an
    ///    edge per curve with the curve itself, its range, the larger of its tolerance and of what it lies off the
    ///    plane, and the name `name` gives for its source. A curve that lies provably in the plane has its exact
    ///    curve in the parameter plane, any other one a fit.
    ///
    /// A single curve that crosses itself is not found: it is intersected with the other curves only.
    ///
    /// # Parameters
    /// - `side`: the planes known with their normals, and the lane the faces continue where none of them holds the
    ///   curves.
    /// - `loops`: closed loops known as such, with their corners, e.g. the loops of the regions of a sketch; in
    ///   either direction.
    /// - `curves`: curves still to be joined, e.g. curves of sketches and edges of bodies.
    /// - `name`: the name of each sheet, face and edge ([`PlanarCell`]).
    ///
    /// # Returns
    /// The sheets, in the order of the first curve of the outer contour of each: the loops in their order, then the
    /// chains by the curve of the smallest index.
    ///
    /// # Preconditions
    /// At least one loop or curve; every range has t0 < t1; the loops are valid as for
    /// [`OperationsWorld::planar_sheet`]; the index of [`AgainstCurve`] is that of a loose curve.
    ///
    /// # Errors
    /// [`PlanarError`]; the world is unchanged after an error.
    ///
    /// # Cost
    /// O(n²) for n curves: comparisons of ends and of boxes, an intersection per pair of curves whose boxes meet, and
    /// per pair of loops a few rays; a vertex, an edge and a lane per curve.
    ///
    /// # Examples
    /// ```
    /// use pm_analysis::prelude::*;
    /// use pm_geometry::{Curve, Frame, Line, Plane};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::{LINEAR_RESOLUTION, Vec3};
    /// use pm_operations::prelude::*;
    /// use pm_operations::{BoundaryCurve, PlanarCell, PlanarSide};
    /// use pm_topology::World;
    ///
    /// // The four sides of a rectangle of 4 by 3 at the height 5, given in no order.
    /// let corners = [(0.0, 0.0), (4.0, 0.0), (4.0, 3.0), (0.0, 3.0)].map(|(x, y)| Vec3::new(x, y, 5.0));
    /// let named = |token, n: usize| Name::numbered(None, token, n as u32);
    /// let side = |from: usize, to: usize| {
    ///     let d = corners[to] - corners[from];
    ///     BoundaryCurve {
    ///         curve: Curve::Line(Line::new(corners[from], d * (1.0 / d.length()))),
    ///         t0: 0.0,
    ///         t1: d.length(),
    ///         tol: LINEAR_RESOLUTION,
    ///         source: named(Token::Line, from + 1),
    ///     }
    /// };
    /// let curves = [side(2, 3), side(0, 1), side(3, 0), side(1, 2)];
    /// let frame = Frame::new(Vec3::new(0.0, 0.0, 5.0), Vec3::Z, Vec3::X).expect("not parallel");
    /// let side = PlanarSide {
    ///     planes: vec![Plane::new(frame)],
    ///     against: None,
    /// };
    ///
    /// let mut world = World::new();
    /// let sheets = world
    ///     .planar_faces(side, &[], &curves, |cell| match cell {
    ///         PlanarCell::Body => named(Token::Body, 1),
    ///         PlanarCell::Face(_) => named(Token::Face, 1),
    ///         PlanarCell::Edge(source) => Name::created(named(Token::Fill, 1), Token::Copy, vec![source.clone()]),
    ///     })
    ///     .expect("the sides close");
    /// assert_eq!(sheets.len(), 1);
    /// let area = world.body(sheets[0]).area(1e-9).expect("converges");
    /// assert!((area - 12.0).abs() < 1e-9);
    /// ```
    fn planar_faces(
        &mut self,
        side: PlanarSide,
        loops: &[ProfileLoop],
        curves: &[BoundaryCurve],
        name: impl FnMut(PlanarCell<'_>) -> Name,
    ) -> Result<Vec<BodyId>, PlanarError>;

    /// A meowNURBS fill: a sheet body of one face on the fairest NURBS surface through the closed boundary of
    /// `pieces` (one closed chain, or two for the ring between them), meeting the face beside each boundary edge of a
    /// sheet with the continuity asked for, drawn toward `guides` by `strength` (0 to 1); returns the sheet
    /// with the gaps of the boundary it closed by itself.
    ///
    /// The Edges of the fill keep the Curves of the pieces, so Knit joins the fill with the sheets beside it.
    /// Between open chains a terminal Edge can be shortened to the unique loose end on its interior when its
    /// other end is attached. The source Edge stays whole. A single open chain closes along a short portion
    /// of an adjacent free Edge when unique and otherwise by a straight segment, a curved fill only where the segment is
    /// longer than a thousandth of the boundary: along a shorter one it would have a crease. Whatever closes a gap between two given
    /// pieces is reported ([`MeowSheet::gaps`]).
    ///
    /// # Parameters
    /// - `pieces`: the boundary, edges of bodies and curves, in any order and direction.
    /// - `guides`: curves the fill is drawn toward, not through.
    /// - `strength`: how strongly the guides draw the fill, 0 (not at all) to 1 (capped a little short of it).
    /// - `name`: the name of the sheet, its face and each edge ([`MeowCell`]).
    ///
    /// # Preconditions
    /// At least one piece; every edge is an edge of the world.
    ///
    /// # Errors
    /// [`MeowError`]; the world is unchanged after an error.
    fn meow_fill(
        &mut self,
        pieces: &[MeowPiece],
        guides: &[MeowGuide],
        strength: f64,
        name: impl FnMut(MeowCell<'_>) -> Name,
    ) -> Result<MeowSheet, MeowError>;

    /// A fill by the thin plate, the default fairing of the earlier application's fill: a sheet body of one face through
    /// the closed boundary of `pieces` as [`OperationsWorld::meow_fill`] makes it, its surface of one chain the fill of
    /// least bending, of two the band of profiles from rim to rim ([`pm_geometric_algorithms::thin_plate_fill`]); it
    /// takes no guides. Returns the sheet with the gaps it closed.
    ///
    /// # Parameters
    /// - `pieces`: the boundary, edges of bodies and curves, in any order and direction.
    /// - `name`: the name of the sheet, its face and each edge ([`MeowCell`]).
    ///
    /// # Preconditions
    /// At least one piece; every edge is an edge of the world.
    ///
    /// # Errors
    /// [`MeowError`]; the world is unchanged after an error.
    fn thin_plate_fill(
        &mut self,
        pieces: &[MeowPiece],
        name: impl FnMut(MeowCell<'_>) -> Name,
    ) -> Result<MeowSheet, MeowError>;

    /// The light patch: the fill of [`OperationsWorld::meow_fill`] or [`OperationsWorld::thin_plate_fill`] (`faired`) on
    /// a net of the chosen space `net` in place of the fine one the fill is solved on. The rows of the net along the
    /// boundary continue the faces beside with the continuity asked for as far as the net allows, its other control
    /// points lie nearest to the fill. U runs along the first piece; the Edges keep the Curves of the pieces.
    ///
    /// # Returns
    /// The sheet and the pieces whose continuity the net misses, with how far: a miss is no failure.
    ///
    /// # Preconditions
    /// At least one piece; every edge is an edge of the world; the degrees and spans of `net` make a net
    /// ([`NetSpace`]).
    ///
    /// # Errors
    /// [`MeowError`], [`MeowError::Net`] where the boundary has no four sides, the net stays farther from a piece than an
    /// Edge may lie from its Face, or folds. The world is unchanged after an error.
    ///
    /// # Cost
    /// The fill and one rebuild of its Face ([`OperationsWorld::freeform`]).
    fn net_fill(
        &mut self,
        pieces: &[MeowPiece],
        faired: Faired<'_>,
        net: NetSpace,
        name: impl FnMut(MeowCell<'_>) -> Name,
    ) -> Result<NetFill, MeowError>;

    /// The bodies of the surface of a cage: one per component of `complex`, a solid where the component is closed and
    /// a sheet where it has a boundary; returns them in the order of the components.
    ///
    /// | Complex | World |
    /// |---|---|
    /// | vertex | a vertex at its point, without a tolerance |
    /// | edge | an edge on its NURBS curve over its range between its two vertices; a ring edge without vertices |
    /// | face | a face on its NURBS surface, facing outward unless the complex reverses it, with the loops of the rules of the module: one loop of its four sides, a loop per ring of a tube, none for a torus |
    ///
    /// The edges and vertices are unnamed: the feature layer names them from the faces around them. No tolerance is
    /// needed: the curve of an edge is an iso-curve of the surfaces of both its faces, and a vertex is the common corner
    /// of its faces, each up to rounding.
    ///
    /// # Parameters
    /// - `complex`: the surface of a cage ([`pm_subd::Layout::surface`]).
    /// - `name`: the name of every body and face, asked once per object in the order they are created: for each
    ///   component its body, then its faces in the order of the complex ([`SubdCell`]).
    ///
    /// # Returns
    /// The bodies, one per component.
    ///
    /// # Preconditions
    /// `complex` meets its invariants: every edge of a face is an edge of the complex, every face has its sides listed
    /// counter-clockwise with edges that follow each other along them, and the faces of a component form one shell
    /// (closed exactly where the component says so). A violation is a bug of the complex, found by the check at the end
    /// of the feature.
    ///
    /// # Cost
    /// A clone of the surface of every face and of the curve of every edge; O(sides) lanes; no search.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_naming::{Name, Token};
    /// use pm_operations::prelude::*;
    /// use pm_operations::SubdCell;
    /// use pm_subd::{Anchor, BoxParameters, Cage, CageOp, NoGeometry, Placement, SubdFaces};
    /// use pm_topology::{BodyKind, World};
    ///
    /// let op = CageOp::Box(BoxParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 1.0,
    ///     width: 1.0,
    ///     height: 1.0,
    ///     faces: [1, 1, 1],
    /// });
    /// let cage = Cage::new().apply(&op, &NoGeometry).expect("a box").cage;
    /// let layout = cage.layout(SubdFaces::Merged).expect("a box has a layout");
    /// let complex = layout.surface(&cage.positions()).expect("a box has a surface");
    /// let mut world = World::new();
    /// let name = |cell: SubdCell| match cell {
    ///     SubdCell::Body(n) => Name::numbered(None, Token::Body, n as u32),
    ///     SubdCell::Face(n) => Name::numbered(None, Token::Face, n as u32),
    /// };
    /// let bodies = world.subd_bodies(&complex, name);
    /// // A closed cage is a solid: 24 faces, the cells of its 8 caps.
    /// assert_eq!(world.body(bodies[0]).kind(), BodyKind::Solid);
    /// assert_eq!(world.body(bodies[0]).faces().count(), 24);
    /// ```
    fn subd_bodies(&mut self, complex: &Complex, name: impl FnMut(SubdCell) -> Name) -> Vec<BodyId>;

    /// A sheet body of one face on `surface`, `facing` as given, bounded by the polygons `loops` in its parameter
    /// plane, with the names `face` and `body`; returns its ID. The first loop is the outer boundary, counterclockwise
    /// in (u, v); every further one a hole, clockwise. Fills a gap: the profile of a feature is planar, while a test
    /// or a tool needs a bounded piece of any surface, e.g. to intersect two faces as the kernel does inside a boolean
    /// or a blend.
    ///
    /// 1. Checks the corners: each lies in the domain of the surface, and on a pole only with a side along that pole
    ///    to a neighbouring corner (preconditions), and no two lie within the linear resolution of each other in
    ///    space but those joined along a pole ([`SheetError::CornersCoincide`]), before anything is created.
    /// 2. One body (a sheet named `body`), one shell, one vertex per corner at the point of the surface there, the
    ///    corners joined along a pole one vertex; unnamed (implicit, as the feature layer names them from their faces).
    /// 3. One edge per side, unnamed as well: a side of constant v or u is the parameter line of the surface through
    ///    it (a line or a circle on the analytic surfaces), over the range of the side in its parameter; every other
    ///    side the line in (u, v) with its arc length there as parameter, in space a line on a plane and a curve on
    ///    the surface otherwise. The curve of every lane in the parameter plane is the line of its side, so the lanes
    ///    form a chain in (u, v) also across the seam of a periodic surface. A side along a pole is one point in space
    ///    and no edge: the loop moves along the pole there, as the loop of a face up to the apex of a cone does.
    /// 4. The face on `surface`, named `face`. A face `Inward` runs its loops against the polygons, so that it lies
    ///    left of them seen from its normal; the region is the same.
    ///
    /// # Preconditions
    /// At least one loop, each of at least three corners and not all of its sides along poles; every corner finite,
    /// in the domain of the surface, and on a pole only with a side along it; every polygon simple, the holes inside
    /// the outer one and apart from each other, in (u, v) and in space (a polygon less than a period wide on a
    /// periodic surface); no side runs through a pole but along it. On a surface closed by its periods and poles (a
    /// sphere) a single loop may run clockwise: the face is then the rest of the surface, which reaches around the
    /// periods to the poles. Only the corners are checked; the caller guarantees the rest, as for
    /// [`OperationsWorld::planar_sheet`].
    ///
    /// # Errors
    /// [`SheetError::CornersCoincide`].
    ///
    /// # Cost
    /// O(corners²) for the check of the corners in space; a vertex, an edge and a lane per corner.
    fn surface_sheet(
        &mut self,
        surface: Surface,
        loops: &[Vec<Vec2>],
        facing: Facing,
        face: Name,
        body: Name,
    ) -> Result<BodyId, SheetError>;

    /// A new solid in the same world, named `body`: the profile swept along `vector`. The profile is a sheet of one
    /// face on a plane, e.g. from [`OperationsWorld::planar_sheet`], and stays unchanged; `name` gives the names of
    /// the other objects from the cell of the sweep they arise from (see [`SweepCell`]). For faces it must give a name;
    /// for edges and vertices an empty name means implicit (the feature layer names them from their faces).
    ///
    /// The sweep is a product: every object of the result is the product of an object of the profile with one of the
    /// path (a segment with two vertices and one edge). Every cell is created directly with the connections that
    /// follow from the product; nothing is searched, and only two things are decided geometrically: on which side of
    /// the profile `vector` lies, and per vertex whether its side edge is smooth.
    ///
    /// - **Orientation.** `up` is true if `vector` points to the side of the normal of the profile face. The cap at
    ///   `Start` is reversed if `up`, the cap at `End` if not: the material lies between the caps, so the normal of
    ///   the cap on the side `vector` points to points along `vector`. The copy at the bottom runs in the side face
    ///   along the lane of the profile if `up`, against it otherwise; the copy at the top against the bottom one; side
    ///   edges up (`Along`) at the end of the bottom copy and down (`Against`) at its start. So every edge has one lane
    ///   `Along` and one `Against`.
    /// - **Facing of a side face.** The profile lies left of its lanes, so lane direction × profile normal points away
    ///   from the profile; the normal of an extrusion is curve′ × vector; their product is ±(vector · profile normal),
    ///   plus where the lane runs along its curve. So the side face is `Outward` if (lane along its edge) = `up`,
    ///   switched if the swept surface has its normal reversed.
    /// - **Smooth side edges.** If the two edges of the profile at a vertex join tangentially, their side faces join
    ///   tangentially along the side edge, recorded as `smooth`. Tangential as every comparison of directions in the
    ///   kernel decides it, by the distance their angle opens over the length that matters: the angle between the
    ///   tangents of the two edges at the vertex times the length of the shorter one is at most the tolerance of the
    ///   vertex. A sketch with a tangency solves to the constraint resolution,
    ///   so the product stays a tenth of the linear resolution however long the pieces are; pieces drawn only nearly
    ///   tangent by hand stay sharp.
    ///
    /// The bottom copy shares all geometry with the profile (points, curves, plane, curves in the parameter plane);
    /// the top copy uses the moved geometry, and because a translation does not change the parametrization of a
    /// plane, both caps use the curves of the profile. A side edge starts at the point of its vertex, the side face at
    /// curve(t); both lie within the tolerance of the vertex, so the side edge takes it over. A planar profile swept
    /// along a vector out of its plane does not intersect itself; the result is valid if the profile is.
    ///
    /// The callback gets the world to read besides the cell, because the operation holds the world for
    /// writing while it asks, and the feature needs the names of the objects of the profile (e.g. the name of the edge
    /// of a side face). The names of all faces are asked before anything is created, so that a missing one fails
    /// without leaving a half-built body; the callback is asked once per cell, for vertices and edges in the order of
    /// creation.
    ///
    /// # Preconditions
    /// The profile is a sheet of one face on a plane; the callback names every face (the caps and the side faces),
    /// otherwise [`pm_errors::BugKind::Unnamed`], raised before anything is created.
    ///
    /// # Errors
    /// [`SweepError::TooShort`] if the height of `vector` over the plane lies below the minimum size.
    ///
    /// # Cost
    /// O(objects of the profile) plus O(faces of the world) for finding the face of the profile; per edge of the
    /// profile two edges, a side face of four lanes and a surface.
    fn extrude(
        &mut self,
        profile: BodyId,
        vector: Vec3,
        body: Name,
        name: impl FnMut(&World, SweepCell) -> Option<Name>,
    ) -> Result<BodyId, SweepError>;

    /// A new solid in the same world, named `body`: the profile extruded by `vector` along the normal of its plane with
    /// drafted sides. As the profile travels, every edge of its boundary moves in its plane along its own normal by the
    /// distance travelled times `taper` (the tangent of the draft angle), away from the face where `taper` is positive
    /// (outward) and into it where it is negative (inward); neighbouring edges are extended or cut back to where they
    /// meet again, so that a corner stays a corner and a tangential join stays tangential. The profile is a sheet of
    /// one face on a plane and stays unchanged; `name` as for [`OperationsWorld::extrude`], with the same cells: the
    /// side face of an edge, its copies at the start and at the end, the side edge of a vertex, the caps.
    ///
    /// The side face of a line is a plane tilted by the draft angle against the direction, that of an arc or a circle
    /// a cone with the draft angle as its half opening angle. The side edges are lines (between two lines, at a
    /// tangential join) or conics (beside an arc), exact; the cap at the end is bounded by the moved edges, lines
    /// parallel to the edges and circles of the radius grown or shrunk. The curve of a side edge on a cone is fitted,
    /// and the edge takes the deviation of the fit as its tolerance where it exceeds that of the profile. A loop that
    /// shrinks to a point before the end (a circle to its centre, lines whose corners meet in one point) ends there at
    /// an apex: a hole is missing from the cap at the end, an outer loop ends the body without that cap. The rule and
    /// its cases are in the module `drafted`.
    ///
    /// # Preconditions
    /// The profile is a sheet of one face on a plane; `vector` is perpendicular to it within the linear resolution over
    /// the size of the profile; `taper` is finite and not 0 (without a draft it is [`OperationsWorld::extrude`]); the
    /// callback names every face.
    ///
    /// # Errors
    /// [`SweepError::TooShort`] as for the straight extrusion; [`SweepError::Unsupported`] for an edge that is neither
    /// a line nor a circle (a drafted surface over an ellipse or a spline has no type of the geometry yet);
    /// [`SweepError::DraftCollapses`] where the draft moves an edge to nothing before the end, other than one whose
    /// neighbours go on in a corner of their own (a line, an arc between tangential joins) or a loop that closes in a
    /// point; [`SweepError::DraftCrosses`] where it moves two edges onto each other, also where an outer
    /// loop closes around a hole. The world is unchanged after an error.
    ///
    /// # Cost
    /// O(objects of the profile) objects, a fit per side edge beside a cone, and O(n²) boxes and an intersection per
    /// pair of the n moved edges at the end whose boxes meet.
    ///
    /// # Examples
    /// ```
    /// use pm_analysis::prelude::*;
    /// use pm_geometry::{Curve, Frame, Line, Plane};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_operations::prelude::*;
    /// use pm_operations::{ProfileLoop, ProfileSegment, SweepCell};
    /// use pm_topology::{Direction, World};
    ///
    /// let named = |token, n: u32| Name::numbered(None, token, n);
    /// let corners = [(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
    /// let segments = (0..4)
    ///     .map(|i| {
    ///         let (a, b) = (corners[i], corners[(i + 1) % 4]);
    ///         ProfileSegment {
    ///             curve: Curve::Line(Line::new(a, (b - a) * 0.25)),
    ///             t0: 0.0,
    ///             t1: 4.0,
    ///             direction: Direction::Along,
    ///             name: named(Token::Line, i as u32 + 1),
    ///         }
    ///     })
    ///     .collect();
    /// let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"));
    /// let square = [ProfileLoop { segments, corners: corners.to_vec() }];
    /// let mut world = World::new();
    /// let sheet = world
    ///     .planar_sheet(plane, &square, named(Token::Region, 1), named(Token::Body, 1))
    ///     .expect("a square");
    ///
    /// // 3 high with each side moving out by 1/3 of the height: the frustum of a pyramid from 4 × 4 to 6 × 6,
    /// // h/3 · (A₁ + A₂ + √(A₁ A₂)) = 1 · (16 + 36 + 24).
    /// let extrude = Name::numbered(None, Token::Extrude, 1);
    /// let solid = world
    ///     .extrude_drafted(sheet, Vec3::new(0.0, 0.0, 3.0), 1.0 / 3.0, named(Token::Body, 2), |_, cell| match cell {
    ///         SweepCell::Side(..) | SweepCell::Cap(..) => Some(Name::created(extrude.clone(), Token::Side, vec![])),
    ///         _ => None,
    ///     })
    ///     .expect("the frustum");
    /// assert_eq!(world.body(solid).faces().count(), 6);
    /// let volume = world.body(solid).mass_properties(1e-9).expect("converges").volume;
    /// assert!((volume - 76.0).abs() < 1e-6, "{volume}");
    /// ```
    fn extrude_drafted(
        &mut self,
        profile: BodyId,
        vector: Vec3,
        taper: f64,
        body: Name,
        name: impl FnMut(&World, SweepCell) -> Option<Name>,
    ) -> Result<BodyId, SweepError>;

    /// A new solid in the same world, named `body`: the profile turned about `axis` by `angle` (counterclockwise
    /// looking against the direction of the axis); a full turn for an angle of exactly 2π. The profile is a sheet of
    /// one face on a plane, through the axis or not, and stays unchanged; `name` as for [`OperationsWorld::extrude`].
    ///
    /// The same product as the extrusion, with a turn as the path: the side edges are circles about the axis, the side
    /// faces surfaces of revolution (planes, cylinders, cones, spheres and tori, NURBS surfaces of revolution of
    /// splines, and where an edge has no analytic one, such as an ellipse or an edge off every plane through the axis,
    /// the sweep surface along a circle about the axis), the cap at the end lies in the plane of the profile turned.
    /// Every point of the profile moves through its plane to the same side, as along a path
    /// ([`OperationsWorld::sweep`]). Orientation and smooth side edges follow the same rules, with the velocity of the
    /// turn, axis × x for the direction x from the axis to the profile, in place of the vector. An object of the
    /// profile on the axis does not move (see [`SweepCell`]): a vertex there gives no side edge and is one vertex at
    /// both ends, a line there gives no side face and is one edge between the caps. A full turn has no caps and no
    /// copies; its side edges are ring edges. Without caps, every inner loop of the profile and every piece of a loop
    /// between two of its edges on the axis sweeps a shell of its own: the one that points outwards is the outer shell,
    /// the others are cavities. A turn that leaves its ends closer than the minimum size at the point of the profile
    /// farthest from the axis is a full turn. A profile on one side of the axis turned by at most a full turn does not
    /// intersect itself; the result is valid if the profile is. The cells carry the segment of the path, always 0 here.
    ///
    /// # Preconditions
    /// The profile is a sheet of one face on a plane; 0 < `angle` ≤ 2π; the callback names every face.
    ///
    /// # Errors
    /// [`SweepError::CrossesAxis`] if the profile lies on both sides of the axis (for an axis off its plane, of the
    /// line in its plane where the turn moves points along the plane); [`SweepError::TooShort`] if the point of the
    /// profile farthest from the axis moves less than the minimum size; [`SweepError::Unsupported`] for an edge without
    /// an analytic surface of revolution that reaches the axis, where its sweep surface would not be regular.
    ///
    /// # Cost
    /// As [`OperationsWorld::extrude`]; a full turn creates no copies and no caps.
    fn revolve(
        &mut self,
        profile: BodyId,
        axis: &Line,
        angle: f64,
        body: Name,
        name: impl FnMut(&World, SweepCell) -> Option<Name>,
    ) -> Result<BodyId, SweepError>;

    /// A new solid in the same world, named `body`: the profile swept along `path`, a chain of plane curves (lines,
    /// arcs, ellipses, non-rational NURBS curves), twisted about the path by the rate of the path. Each segment is a
    /// motion of the profile: without twist a line the translation from its start to its end, an arc the turn about
    /// its axis; any other segment, and every segment with a twist, the motion of the frame of the path along it,
    /// turned about the tangent by the twist (side faces on sweep surfaces, folded to cylinders and tori where they
    /// are). The profile keeps its place relative to the path (it is carried rigidly, not projected), so a path that
    /// starts in the plane of the profile and perpendicular to it keeps the profile perpendicular. At a corner of the
    /// path the frame turns by the angle of the corner about the axis across both tangents, and the segments on both
    /// sides meet on the plane that halves that angle (a mitre), where the copies of the edges are the profile moved
    /// along the tangent onto it. The product has side faces per segment and copies of the edges and vertices at every
    /// joint, smooth between two segments where the path is tangent and its curvature, times the twist, changes within
    /// the tolerance, and caps only at the ends of an open path. Everything else as for [`OperationsWorld::extrude`]
    /// and [`OperationsWorld::revolve`], per segment.
    ///
    /// Along a path of [`SweepOrientation::Kept`] every segment translates the profile instead: every point runs along
    /// the path moved to it, a side face is the sum of its edge and the segment (a plane, a cylinder, an extrusion or a
    /// NURBS surface where it is one), and a corner of the path needs no mitre, the copies of the edges there are the
    /// profile itself. The volume is the area of the profile times the way of the path across its plane.
    ///
    /// A segment that brings the profile back to itself, or to that of the segment after it, fails
    /// ([`SweepError::MeetsItself`]). Not checked: whether two segments that do not follow each other sweep through
    /// each other, nor two on both sides of a corner; the result is then not valid, and its faces, which share no edge,
    /// cross ([`pm_face_algorithms::FaceAlgorithmsBodyRef::crosses_itself`]).
    ///
    /// # Preconditions
    /// The profile is a sheet of one face on a plane; the path as in [`SweepPath`]; the callback names every face.
    ///
    /// # Errors
    /// [`SweepError::UnsupportedPath`] for a segment that is no motion of the profile (see [`SweepError`]);
    /// [`SweepError::PathCorner`] where the path runs back or has a corner next to a segment that is no translation;
    /// [`SweepError::TooShort`] where the mitres of a segment cross within the profile; [`SweepError::Unsupported`] for
    /// an edge whose copy on a mitre has no exact form; [`SweepError::Reverses`] for a segment that sweeps to the other
    /// side of the profile; [`SweepError::Folds`] where a point of the profile does not move forward through its plane
    /// (it reaches the centre of curvature of the path, an oblique profile meets its own side lines, or the twist turns
    /// it faster than it moves); [`SweepError::MeetsItself`] where the path comes nearer to itself than the profile is
    /// wide; [`SweepError::TwistDoesNotClose`] for a closed path whose twist with the turn its frames gather around it
    /// is no whole number of turns; per segment those of [`OperationsWorld::extrude`] and [`OperationsWorld::revolve`].
    /// For a profile that keeps its direction, [`SweepError::AlongProfile`] for a segment that runs along the plane of
    /// the profile somewhere or turns back through it, [`SweepError::ClosedPath`] for a closed path, and [`SweepError::PathCorner`] only where the path runs back.
    ///
    /// # Cost
    /// O(objects of the profile × segments of the path), see the extrusion per segment.
    fn sweep(
        &mut self,
        profile: BodyId,
        path: &SweepPath,
        body: Name,
        name: impl FnMut(&World, SweepCell) -> Option<Name>,
    ) -> Result<BodyId, SweepError>;

    /// The curves of a profile as vertices and edges of the world, without faces and in no body: per contour a vertex
    /// per corner and an edge per segment with its curve, range and name, as the loops of
    /// [`OperationsWorld::planar_sheet`] get them; the vertices at the ends of an open contour carry its names. What
    /// [`OperationsWorld::extrude_curves`], [`OperationsWorld::revolve_curves`] and [`OperationsWorld::sweep_curves`]
    /// sweep into sheets. The topology has no body of curves, so the profile is no body: the caller removes it after
    /// the sweep ([`OperationsWorld::remove_curve_profile`]), as it removes the sheet of a profile that bounds an
    /// area, and before the world is checked.
    ///
    /// # Parameters
    /// - `plane`: the plane the contours lie in; its normal says which side of a contour is the front of what it
    ///   sweeps ([`ProfileContour::segments`]).
    /// - `contours`: the contours, closed or open, at least one.
    ///
    /// # Returns
    /// The profile, to sweep and then to remove.
    ///
    /// # Preconditions
    /// At least one contour; every contour as the invariant of [`ProfileContour`] says; every curve lies in `plane`
    /// within the linear resolution, unless the caller reads the profile over the plane ([`CurveProfile::read_over`]);
    /// t0 < t1 for every segment. Whether contours cross is not checked: each sweeps sheets of its own.
    ///
    /// # Errors
    /// [`ProfileError::GapAtCorner`] where the end of a segment lies farther than the linear resolution from its
    /// corner, before anything is created.
    ///
    /// # Cost
    /// O(segments); a vertex and an edge per segment.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Frame, Line, Plane};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_operations::prelude::*;
    /// use pm_operations::{ProfileContour, ProfileSegment};
    /// use pm_topology::{Direction, World};
    ///
    /// let named = |token, n| Name::numbered(None, token, n);
    /// let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"));
    /// // An L of two lines: from (2, 0) to the origin and on to (0, 3), an open contour with three corners.
    /// let corners = vec![Vec3::new(2.0, 0.0, 0.0), Vec3::ZERO, Vec3::new(0.0, 3.0, 0.0)];
    /// let line = |from: Vec3, to: Vec3, n| ProfileSegment {
    ///     curve: Curve::Line(Line::new(from, (to - from) * (1.0 / (to - from).length()))),
    ///     t0: 0.0,
    ///     t1: (to - from).length(),
    ///     direction: Direction::Along,
    ///     name: named(Token::Line, n),
    /// };
    /// let contour = ProfileContour {
    ///     segments: vec![line(corners[0], corners[1], 1), line(corners[1], corners[2], 2)],
    ///     corners,
    ///     ends: Some([named(Token::SketchPoint, 1), named(Token::SketchPoint, 3)]),
    /// };
    ///
    /// let mut world = World::new();
    /// let profile = world.curve_profile(plane, &[contour]).expect("the corners match");
    /// // Two edges that share the vertex at the origin, and no body.
    /// assert_eq!((world.edges().live(), world.vertices().live(), world.bodies().live()), (2, 3, 0));
    /// world.remove_curve_profile(profile);
    /// assert_eq!((world.edges().live(), world.vertices().live()), (0, 0));
    /// ```
    fn curve_profile(&mut self, plane: Plane, contours: &[ProfileContour]) -> Result<CurveProfile, ProfileError>;

    /// The chains of edges `chains` of bodies as a profile of curves in this world: per chain one contour of copies of
    /// its edges and vertices, in no body, in the direction of the chain, each copy with the curve, range, tolerance and
    /// name of its original, moved by `place`, so that the edges of bodies are lofted
    /// ([`OperationsWorld::loft_surface`]) or swept without being changed. Its plane is that of its curves
    /// ([`ProfilePlane::OfCurves`]): the loft reads it from them, a sweep is given it ([`CurveProfile::on_plane`]).
    ///
    /// # Parameters
    /// - `chains`: the chains, as [`World::edge_chains`] joins chosen edges, at least one.
    /// - `place`: the rigid motion of the copies; the identity for copies on their originals.
    ///
    /// # Returns
    /// The profile, to be removed by the caller ([`OperationsWorld::remove_curve_profile`]).
    ///
    /// # Preconditions
    /// The edges of the chains live, each in one chain.
    ///
    /// # Cost
    /// A vertex per vertex and an edge per edge of the chains, each with a clone of its curve.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Line};
    /// use pm_numerics::{Transform, Vec3};
    /// use pm_operations::prelude::*;
    /// use pm_topology::World;
    ///
    /// // Two lines that meet at (1, 0, 0), as the edges a user picked.
    /// let mut world = World::new();
    /// let [a, b, c] = [Vec3::ZERO, Vec3::X, Vec3::new(1.0, 1.0, 0.0)].map(|p| world.add_vertex(p, None, None));
    /// let first = world.add_edge(Curve::Line(Line::new(Vec3::ZERO, Vec3::X)), 0.0, 1.0, Some(a), Some(b), None, None);
    /// let second = world.add_edge(Curve::Line(Line::new(Vec3::X, Vec3::Y)), 0.0, 1.0, Some(b), Some(c), None, None);
    /// let chains = world.edge_chains(&[first, second]).expect("no branch");
    ///
    /// let profile = world.edge_profile(&chains, &Transform::IDENTITY);
    /// // The copies of the two edges and three vertices beside the originals.
    /// assert_eq!(profile.edges().count(), 2);
    /// assert_eq!((world.edges().live(), world.vertices().live()), (4, 6));
    /// world.remove_curve_profile(profile);
    /// assert_eq!((world.edges().live(), world.vertices().live()), (2, 3));
    /// ```
    fn edge_profile(&mut self, chains: &[EdgeChain], place: &Transform) -> CurveProfile;

    /// Removes the curves of a profile from the world: its edges, and with them their vertices.
    ///
    /// # Parameters
    /// - `profile`: the profile, as [`OperationsWorld::curve_profile`] returned it.
    ///
    /// # Preconditions
    /// The edges of the profile live and have no lanes: nothing but sweeps used them.
    ///
    /// # Cost
    /// O(edges of the profile). The example of [`OperationsWorld::curve_profile`] removes its profile so.
    fn remove_curve_profile(&mut self, profile: CurveProfile);

    /// New sheets in the same world, each named `body`: the curves of `profile` swept along `vector`. The product of
    /// [`OperationsWorld::extrude`] without the face of the profile: a side face per edge, a side edge per vertex and
    /// the copies of the edges and vertices at both ends, no caps. The copies at the ends and the side edges at the
    /// ends of an open contour are the boundary of the sheet. Every contour sweeps a sheet of its own, since a sheet
    /// is one connected piece.
    ///
    /// The side faces face as those of the solid whose area lies left of the contours seen from the normal of the
    /// plane of the profile: the front of a sheet lies right of its contour, whichever way `vector` points. `name`
    /// names the cells as for [`OperationsWorld::extrude`] ([`SweepCell`], no caps): a face must get a name; an edge or
    /// a vertex without one is implicit.
    ///
    /// Curves in their plane ([`ProfilePlane::Given`]) move out of it, or within it across their edges. Curves read
    /// over a plane ([`ProfilePlane::ReadOver`]) move along its normal, the side of their images there. Before
    /// anything is created the sweep is checked to give every point of a sheet once, from one point of a contour and
    /// one length: a contour carried out of its plane meets itself only where its edges follow each other, and no two
    /// points of a contour read over a plane lie on one line along `vector` within its length.
    ///
    /// # Parameters
    /// - `profile`: the curves of the profile, which stay unchanged.
    /// - `vector`: the translation: out of the plane or within it for curves in their plane, along the normal of the
    ///   plane for curves read over it.
    /// - `body`: the name of every new sheet.
    /// - `name`: called with the world and the cell an object arises from; returns its name.
    ///
    /// # Returns
    /// The sheets, one per connected piece, in the order of their first faces.
    ///
    /// # Preconditions
    /// `profile` lives in this world and has its plane given ([`ProfilePlane::Given`], [`ProfilePlane::ReadOver`]);
    /// for curves read over a plane `vector` runs along its normal; the callback names every side face, otherwise
    /// [`pm_errors::BugKind::Unnamed`], raised before anything is created.
    ///
    /// # Errors
    /// - [`SweepError::TooShort`] if the height of `vector` over the plane of curves in it lies below the minimum size
    ///   and the curves do not move across themselves by it within the plane, or where a tangent of curves read over a
    ///   plane runs along `vector`, with the narrowest width swept.
    /// - [`SweepError::Folds`] where a motion within the plane carries an edge to both of its sides.
    /// - [`SweepError::CrossesItself`] with the two edges of a contour that the sweep would carry through each other,
    ///   the same edge twice for one that meets itself.
    ///
    /// # Cost
    /// O(objects of the profile) plus O(faces of the world) to tell the pieces apart; per edge of the profile two
    /// edges, a side face of four lanes and a surface. For a motion out of the plane and for curves read over a plane,
    /// the intersections of the edges of every contour with each other and with themselves, of their images along
    /// `vector` for the latter.
    ///
    /// # Examples
    /// ```
    /// use pm_analysis::prelude::*;
    /// use pm_geometry::{Curve, Frame, Line, Plane};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_operations::prelude::*;
    /// use pm_operations::{ProfileContour, ProfileSegment, SweepCell};
    /// use pm_topology::{BodyKind, Direction, World};
    ///
    /// let named = |token, n| Name::numbered(None, token, n);
    /// let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"));
    /// // One line of length 2 along x.
    /// let line = ProfileContour {
    ///     segments: vec![ProfileSegment {
    ///         curve: Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
    ///         t0: 0.0,
    ///         t1: 2.0,
    ///         direction: Direction::Along,
    ///         name: named(Token::Line, 1),
    ///     }],
    ///     corners: vec![Vec3::ZERO, Vec3::new(2.0, 0.0, 0.0)],
    ///     ends: Some([named(Token::SketchPoint, 1), named(Token::SketchPoint, 2)]),
    /// };
    ///
    /// let mut world = World::new();
    /// let profile = world.curve_profile(plane, &[line]).expect("the corners match");
    /// let extrude = named(Token::Extrude, 1);
    /// let sheets = world
    ///     .extrude_curves(&profile, Vec3::new(0.0, 0.0, 3.0), named(Token::Body, 1), |_, cell| match cell {
    ///         SweepCell::Side(..) => Some(Name::created(extrude.clone(), Token::Side, vec![])),
    ///         _ => None,
    ///     })
    ///     .expect("a height of 3");
    /// world.remove_curve_profile(profile);
    ///
    /// // A rectangle of 2 by 3: one sheet of one face between four boundary edges.
    /// let sheet = world.body(sheets[0]);
    /// assert_eq!((sheets.len(), sheet.kind(), sheet.faces().count(), sheet.edges().count()), (1, BodyKind::Sheet, 1, 4));
    /// assert!((sheet.area(1e-9).expect("converges") - 6.0).abs() < 1e-9);
    /// ```
    fn extrude_curves(
        &mut self,
        profile: &CurveProfile,
        vector: Vec3,
        body: Name,
        name: impl FnMut(&World, SweepCell) -> Option<Name>,
    ) -> Result<Vec<BodyId>, SweepError>;

    /// The projection of the open or closed contour `contour` on `plane` along the normal d of the plane onto the
    /// Faces `faces`, over the heights `heights` = (h0, h1) above the plane: the points of the Faces whose image along
    /// d lies on the contour and whose height lies in [h0, h1], as chains of pieces on the Faces, each in the order of
    /// the source parameter and the height (the module `projection` says how: the arrangement of the extrusion of the
    /// contour over the heights with the Faces, phases 1 to 4, in a clone of this World).
    ///
    /// # Parameters
    /// - `plane`: the plane of the contour; its normal is the direction of the projection.
    /// - `contour`: the image of the source in the plane, one segment per source piece, in the direction of the source.
    /// - `heights`: the range of heights over the plane that count.
    /// - `faces`: the Faces projected onto, of solids and sheets.
    ///
    /// # Returns
    /// The chains ([`Projection`]), at least one, in the order of their starts: one per connected part of the set, e.g.
    /// one over the front and one over the back of a body. This World is unchanged.
    ///
    /// # Errors
    /// [`ProjectionError::Profile`] if the contour does not join at a corner; [`ProjectionError::Misses`] for no piece;
    /// [`ProjectionError::Branches`] where more than two pieces meet at a point;
    /// [`ProjectionError::FaceOnSheet`] for a Face on the extrusion over a region; [`ProjectionError::SourceOverlaps`]
    /// where the contour lies on itself; [`ProjectionError::Intersection`] where the arrangement fails.
    ///
    /// # Preconditions
    /// The contour lies on `plane` and its segments are regular ([`OperationsWorld::curve_profile`]); h0 < h1, both
    /// finite, h1 − h0 above the minimum size; every Face lives; at least one Face.
    ///
    /// # Cost
    /// A clone of the World in O(1), a sheet of one Face per segment, and the table of the arrangement of the sheet
    /// with the Faces ([`crate::OperationsWorld::boolean`] pays the same for the same participants), nothing stamped;
    /// O(pieces log pieces + pieces · chains) for the chains.
    fn projection(
        &self,
        plane: &Plane,
        contour: &ProfileContour,
        heights: (f64, f64),
        faces: &[FaceId],
    ) -> Result<Vec<Projection>, ProjectionError>;

    /// New sheets in the same world, each named `body`: the curves of `profile` turned about `axis` by `angle`
    /// (counterclockwise looking against the direction of the axis); a full turn for an angle of exactly 2π, or one
    /// that leaves its ends closer than the minimum size. The product of [`OperationsWorld::revolve`] without the face
    /// of the profile, as [`OperationsWorld::extrude_curves`] is that of the extrusion.
    ///
    /// A solid holds what lies on the axis by its caps; a sheet has none. An edge on the axis sweeps no side face and
    /// is no part of the result, and a contour falls into the pieces beside it, each a sheet of its own; e.g. a half
    /// circle closed by its diameter on the axis sweeps the sphere alone. A vertex on the axis at the end of such a
    /// piece is the apex of its side face, without a side edge. A contour that runs through a vertex on the axis
    /// between two edges off it fails: the two side faces would meet in that point and share no edge.
    ///
    /// # Parameters
    /// - `profile`: the curves of the profile, in a plane through the axis, on one side of it.
    /// - `axis`: the axis of the turn.
    /// - `angle`: the angle of the turn in radians.
    /// - `body`: the name of every new sheet.
    /// - `name`: called with the world and the cell an object arises from; returns its name.
    ///
    /// # Returns
    /// The sheets, one per connected piece, in the order of their first faces.
    ///
    /// # Preconditions
    /// `profile` lives in this world; 0 < `angle` ≤ 2π; the callback names every side face.
    ///
    /// # Errors
    /// Those of [`OperationsWorld::revolve`]; [`SweepError::TouchesAxis`] for a vertex on the axis between two edges
    /// off it.
    ///
    /// # Cost
    /// As [`OperationsWorld::extrude_curves`]; a full turn creates no copies.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::{FRAC_PI_2, PI, TAU};
    ///
    /// use pm_analysis::prelude::*;
    /// use pm_geometry::{Circle, Curve, Frame, Line, Plane};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_operations::prelude::*;
    /// use pm_operations::{ProfileContour, ProfileSegment, SweepCell};
    /// use pm_topology::{Closedness, Direction, World};
    ///
    /// let named = |token, n| Name::numbered(None, token, n);
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// // The half circle of radius 2 from (0, −2) to (0, 2) on the side x ≥ 0: an open contour between two points of
    /// // the y axis.
    /// let half = ProfileContour {
    ///     segments: vec![ProfileSegment {
    ///         curve: Curve::Circle(Circle::new(frame, 2.0)),
    ///         t0: -FRAC_PI_2,
    ///         t1: FRAC_PI_2,
    ///         direction: Direction::Along,
    ///         name: named(Token::Arc, 1),
    ///     }],
    ///     corners: vec![Vec3::new(0.0, -2.0, 0.0), Vec3::new(0.0, 2.0, 0.0)],
    ///     ends: Some([named(Token::SketchPoint, 1), named(Token::SketchPoint, 2)]),
    /// };
    ///
    /// let mut world = World::new();
    /// let profile = world.curve_profile(Plane::new(frame), &[half]).expect("the corners match");
    /// let revolve = named(Token::Revolve, 1);
    /// let sheets = world
    ///     .revolve_curves(&profile, &Line::new(Vec3::ZERO, Vec3::Y), TAU, named(Token::Body, 1), |_, cell| match cell {
    ///         SweepCell::Side(..) => Some(Name::created(revolve.clone(), Token::Side, vec![])),
    ///         _ => None,
    ///     })
    ///     .expect("a full turn");
    /// world.remove_curve_profile(profile);
    ///
    /// // The whole sphere of radius 2: a closed sheet of one face without an edge, of the area 4 π r².
    /// let sphere = world.body(sheets[0]);
    /// assert_eq!((sphere.faces().count(), sphere.edges().count()), (1, 0));
    /// assert_eq!(sphere.outer_shell().expect("a shell").closedness(), Closedness::Closed);
    /// assert!((sphere.area(1e-9).expect("converges") - 16.0 * PI).abs() < 1e-6);
    /// ```
    fn revolve_curves(
        &mut self,
        profile: &CurveProfile,
        axis: &Line,
        angle: f64,
        body: Name,
        name: impl FnMut(&World, SweepCell) -> Option<Name>,
    ) -> Result<Vec<BodyId>, SweepError>;

    /// New sheets in the same world, each named `body`: the curves of `profile` swept along `path`, twisted about it
    /// by its rate. The product of [`OperationsWorld::sweep`] without the face of the profile, as
    /// [`OperationsWorld::extrude_curves`] is that of the extrusion and [`OperationsWorld::revolve_curves`] that of the
    /// turn, per segment: side faces per segment, copies of the edges and vertices at every joint, boundary edges at
    /// the ends of an open path only. Along a closed path a closed contour sweeps a closed sheet.
    ///
    /// A twist that maps the profile onto itself around a closed segment closes as for a solid where every edge
    /// arrives on an edge run the same way; a contour that would arrive turned over (a line through the path by half
    /// a turn, a band of Möbius) has no orientation and does not close.
    ///
    /// Not checked: whether the sheet runs through itself; the result is then not valid.
    ///
    /// # Parameters
    /// - `profile`: the curves of the profile.
    /// - `path`: the path, as [`SweepPath`] says.
    /// - `body`: the name of every new sheet.
    /// - `name`: called with the world and the cell an object arises from; returns its name.
    ///
    /// # Returns
    /// The sheets, one per connected piece, in the order of their first faces.
    ///
    /// # Preconditions
    /// `profile` lives in this world; the path as in [`SweepPath`]; the callback names every side face.
    ///
    /// # Errors
    /// Those of [`OperationsWorld::sweep`]; [`SweepError::TouchesAxis`] as for
    /// [`OperationsWorld::revolve_curves`], for a vertex on the axis of every segment. Contours that keep their
    /// direction also follow a path that runs along their plane or turns back through it, if it lies in a plane that
    /// every contour crosses to one side; else [`SweepError::AlongProfile`], [`SweepError::MeetsItself`] where such
    /// a path meets itself and [`SweepError::CrossesItself`] where a contour does.
    ///
    /// # Cost
    /// O(objects of the profile × segments of the path) plus O(faces of the world) to tell the pieces apart.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::FRAC_PI_2;
    ///
    /// use pm_analysis::prelude::*;
    /// use pm_geometry::{ChainPiece, Circle, Curve, CurveChain, Frame, Line, Plane};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_operations::prelude::*;
    /// use pm_operations::{ProfileContour, ProfileSegment, SweepCell, SweepPath};
    /// use pm_topology::{Direction, World};
    ///
    /// let named = |token, n| Name::numbered(None, token, n);
    /// let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"));
    /// // A line of length 1 along y through the origin, in the ground plane.
    /// let line = ProfileContour {
    ///     segments: vec![ProfileSegment {
    ///         curve: Curve::Line(Line::new(Vec3::new(0.0, -0.5, 0.0), Vec3::Y)),
    ///         t0: 0.0,
    ///         t1: 1.0,
    ///         direction: Direction::Along,
    ///         name: named(Token::Line, 1),
    ///     }],
    ///     corners: vec![Vec3::new(0.0, -0.5, 0.0), Vec3::new(0.0, 0.5, 0.0)],
    ///     ends: Some([named(Token::SketchPoint, 1), named(Token::SketchPoint, 2)]),
    /// };
    /// // The path in the plane y = 0: up by 2, then a quarter turn of radius 3 about the y axis through (3, 0, 2).
    /// let up = ChainPiece::new(Curve::Line(Line::new(Vec3::ZERO, Vec3::Z)), 0.0, 2.0, false);
    /// let bend_frame = Frame::new(Vec3::new(3.0, 0.0, 2.0), Vec3::Y, -Vec3::X).expect("not parallel");
    /// let bend = ChainPiece::new(Curve::Circle(Circle::new(bend_frame, 3.0)), 0.0, FRAC_PI_2, false);
    /// let path = SweepPath::planar(CurveChain::new(vec![up, bend], false), Vec3::Y, 0.0).expect("a line and an arc");
    ///
    /// let mut world = World::new();
    /// let profile = world.curve_profile(plane, &[line]).expect("the corners match");
    /// let sweep = named(Token::Sweep, 1);
    /// let sheets = world
    ///     .sweep_curves(&profile, &path, named(Token::Body, 1), |_, cell| match cell {
    ///         SweepCell::Side(_, k) => Some(Name::created(sweep.clone(), Token::Side, vec![named(Token::Line, k + 1)])),
    ///         _ => None,
    ///     })
    ///     .expect("a tangent path");
    /// world.remove_curve_profile(profile);
    ///
    /// // A band of width 1: a plane along the line and a quarter of a cylinder of radius 3, 1 · (2 + 3 π / 2).
    /// let band = world.body(sheets[0]);
    /// assert_eq!((sheets.len(), band.faces().count()), (1, 2));
    /// assert!((band.area(1e-9).expect("converges") - (2.0 + 3.0 * FRAC_PI_2)).abs() < 1e-8);
    /// ```
    fn sweep_curves(
        &mut self,
        profile: &CurveProfile,
        path: &SweepPath,
        body: Name,
        name: impl FnMut(&World, SweepCell) -> Option<Name>,
    ) -> Result<Vec<BodyId>, SweepError>;

    /// A new solid in the same world, named `body`: the loft through the planar sheets `sections`, in their order, with
    /// two caps (the faces of the first and the last section) and one side face per matched piece through all
    /// sections, no edges at the sections between. Where the loft begins or ends in a point (`ends`), that end has no
    /// cap: the point is a section whose curve has shrunk to it, every side face closes at it and every side edge ends
    /// in its vertex, the apex ([`LoftEnds`]). `name` gives the names of the other objects from the cell of the loft
    /// they arise from (see [`LoftCell`]): for faces it must give a name; for edges and vertices an empty name means
    /// implicit (the feature layer names them from their faces).
    ///
    /// 1. **Matching** (see the module of the loft): per section its profile and the centroids of its loops; the
    ///    direction of the loft at each section between the centroids of its neighbours, a section whose normal points
    ///    against it read backwards; outer loop to outer loop, a hole to the nearest hole; from the section of `start`
    ///    (or the first section with vertices, from the start of its loop) to both sides section by section: equal
    ///    numbers of vertices in order with the shift of the least sum of distances, a ring against m vertices in m arcs
    ///    of equal parameter length from its point nearest to the start of its neighbour, two rings seam on seam, a
    ///    poorer loop against a richer one by the nearest fraction of the arc length, its pieces split into equal
    ///    parameter parts. With `connections`, the outer loops are cut at their points instead, and the arcs between
    ///    two connections matched in order or by the fractions of their arc length. The sheets are split at the split
    ///    points.
    /// 2. **Surfaces:** the nodes in v from the chord lengths between the centroids of the sections, from 0; per
    ///    matched piece the map of each section, affine in the parameter of its curve except at an end at a vertex where
    ///    every section is smooth (a smooth vertex of the sheet, or a split point inside a curve): there a monotone cubic
    ///    whose slope gives the shared speed, the harmonic mean of the lengths of the two pieces beside it (Fritsch and
    ///    Butland), at most twice the secant of either, so that the side faces join tangentially and the side edge is
    ///    smooth; the surface through the pieces ([`pm_geometric_algorithms::loft`]), a plane, a cylinder, a cone or an
    ///    extrusion where the loft of two sections is one.
    /// 3. **Checks:** the loft surface of every piece regular over its face (its normal cone excludes the zero over the
    ///    face, or over its quarters, down to [`pm_geometry::REGULARITY_MAX_DEPTH`]), and leaving the first and the last
    ///    section to one side, the same for every piece (the sign of the normal of the section times S_v over the
    ///    section, by interval arithmetic), as the caps lie in the planes of these sections.
    /// 4. **Cells:** the copies of the vertices and edges of the first and the last section, one side edge per matched
    ///    vertex, the cap at the start reversed if the material lies on the side of the normal of the first section (n₀
    ///    · S_v > 0), the cap at the end reversed if nₙ · S_v < 0, a side face per piece facing by the rule of the sweep
    ///    with S_v in place of the vector; a ring gives a side face of two loops.
    /// 5. **Penetration:** a result whose faces cut each other is removed and fails.
    ///
    /// The callback gets the world to read besides the cell, as for [`OperationsWorld::extrude`]; the names of all
    /// faces are asked before anything of the result is created, after the sheets are split; a failure of the fit of
    /// the curve of a section in the parameter plane of a side face fails as [`LoftError::NotConverged`].
    ///
    /// # Parameters
    /// - `sections`: the planar sheets of the sections in the order of the loft, each of one face on a plane.
    /// - `ends`: the points the loft begins or ends in, before the first sheet and after the last; [`LoftEnds::NONE`]
    ///   for none.
    /// - `start`: the matching of the outer loops ([`LoftAlignment`]). A vertex chooses the start on its loop
    ///   when there are no connections. None uses the first corner and uniform spacing on a ring.
    /// - `connections`: points of the outer loops, one per section, through which the loft runs a side edge each
    ///   ([`SheetConnection`]); empty for none.
    /// - `guides`: curves that meet the outer loop of every section once, along which the loft runs a side edge each,
    ///   the side faces beside it following the curve ([`SheetGuide`]); empty for none.
    /// - `body`: the name of the new solid.
    /// - `name`: called with the world and what an object arises from ([`LoftCell`]); returns its name, which it must
    ///   give for the caps and the side faces.
    ///
    /// # Returns
    /// The new solid.
    ///
    /// Postcondition: the edges of the sheets are split at the split points, also where the loft fails after the
    /// matching; the sheets stay valid, and the caller removes them, as after a sweep.
    ///
    /// # Preconditions
    /// At least two sections with the points of `ends`, at least one of them a sheet, each sheet of one face on a
    /// plane; no guides where the loft begins or ends in a point; `start`, if given, a vertex on the outer loop of one
    /// of them; every connection has a point per section, on an edge of the outer loop of its sheet, in the range of the
    /// edge; the callback names every face, otherwise [`pm_errors::BugKind::Unnamed`], raised before the result is
    /// created.
    ///
    /// # Errors
    /// [`LoftError::TooShort`] where the centroid of a section lies within the minimum size of the plane of the one
    /// before; [`LoftError::PointTooNear`] where a point at an end lies within it of the plane of the sheet beside it;
    /// [`LoftError::HolesToPoint`] for sheets with holes beside a point; [`LoftError::SectionAlongLoft`] where the
    /// plane of a section contains the direction of the loft;
    /// [`LoftError::LoopCountMismatch`] and [`LoftError::HolesAmbiguous`] for loops that do not match;
    /// [`LoftError::GuideMissesSection`], [`LoftError::GuideMeetsSectionTwice`] and [`LoftError::GuideReverses`] where
    /// a guide does not meet each section once, in their order; [`LoftError::ConnectionsCross`] where the points of the
    /// connections and the guides lie in another order around a section than around the first one, or two at one point;
    /// [`LoftError::PieceTooShort`] for a split piece below the minimum size; [`LoftError::Folds`] for a side face that
    /// is not regular; [`LoftError::Reverses`] where the side faces leave a cap to both sides;
    /// [`LoftError::GuideTurnsBack`] where the loft would run back along a guide between the sections;
    /// [`LoftError::NotConverged`] where the curve of a section on a side face does not converge;
    /// [`LoftError::CrossesItself`] where two faces of the result cut each other.
    ///
    /// # Cost
    /// The matching (O(m²) per pair of sections for m vertices, an area integral per loop, a split per split point);
    /// per matched piece a surface from n + 1 shared curves, its normal cone and the intervals of S_v at its ends; O
    /// (pieces × sections) objects; for the penetration O(faces²) box tests and an intersection per pair whose boxes
    /// meet.
    ///
    /// # Examples
    /// ```
    /// use pm_analysis::prelude::*;
    /// use pm_geometry::{Curve, Frame, Line, Plane};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_operations::prelude::*;
    /// use pm_operations::{GuideInfluence, LoftCell, LoftEnds, ProfileLoop, ProfileSegment, SweepEnd};
    /// use pm_topology::{BodyId, Direction, World};
    ///
    /// # fn named(token: Token, n: u32) -> Name {
    /// #     Name::numbered(None, token, n)
    /// # }
    /// // The square of side `side` about the z axis at the height `z`, as a planar sheet.
    /// # fn square(world: &mut World, side: f64, z: f64) -> BodyId {
    /// #     let h = side / 2.0;
    /// #     let corners = [(-h, -h), (h, -h), (h, h), (-h, h)].map(|(x, y)| Vec3::new(x, y, z));
    /// #     let segments = (0..4)
    /// #         .map(|i| {
    /// #             let (a, b) = (corners[i], corners[(i + 1) % 4]);
    /// #             ProfileSegment {
    /// #                 curve: Curve::Line(Line::new(a, (b - a) * (1.0 / side))),
    /// #                 t0: 0.0,
    /// #                 t1: side,
    /// #                 direction: Direction::Along,
    /// #                 name: named(Token::Line, i as u32 + 1),
    /// #             }
    /// #         })
    /// #         .collect();
    /// #     let plane = Plane::new(Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel"));
    /// #     let square = [ProfileLoop { segments, corners: corners.to_vec() }];
    /// #     let sheet = world.planar_sheet(plane, &square, named(Token::Region, 1), named(Token::Body, 1));
    /// #     sheet.expect("a valid profile")
    /// # }
    /// let mut world = World::new();
    /// let (below, above) = (square(&mut world, 4.0, 0.0), square(&mut world, 2.0, 3.0));
    ///
    /// let loft = Name::numbered(None, Token::Loft, 1);
    /// let solid = world
    ///     .loft(&[below, above], LoftEnds::NONE, None, &[], &[], GuideInfluence::ToNextSharp, named(Token::Body, 2), |_, cell| {
    ///         let created = |role| Some(Name::created(loft.clone(), role, vec![]));
    ///         match cell {
    ///             LoftCell::Side(..) => created(Token::Side),
    ///             LoftCell::Cap(_, SweepEnd::Start) => created(Token::Start),
    ///             LoftCell::Cap(_, SweepEnd::End) => created(Token::End),
    ///             LoftCell::Rail(..) | LoftCell::JointVertex(..) | LoftCell::Joint(..) => None,
    ///             LoftCell::EdgeCopy(..) | LoftCell::VertexCopy(..) | LoftCell::Apex(_) => None,
    ///         }
    ///     })
    ///     .expect("two squares one above the other");
    /// world.remove_body(below);
    /// world.remove_body(above);
    ///
    /// // A frustum of a pyramid: two caps and four planar sides, h/3 · (A₁ + A₂ + √(A₁ A₂)) = 1 · (16 + 4 + 8).
    /// assert_eq!(world.body(solid).faces().count(), 6);
    /// let volume = world.body(solid).mass_properties(1e-9).expect("converges").volume;
    /// assert!((volume - 28.0).abs() < 1e-6);
    /// ```
    #[allow(
        clippy::too_many_arguments,
        reason = "the sections, the points at their ends, the start, the connections and the guides of a loft with their influence"
    )]
    fn loft(
        &mut self,
        sections: &[BodyId],
        ends: LoftEnds,
        start: impl Into<LoftAlignment>,
        connections: &[SheetConnection],
        guides: &[SheetGuide],
        influence: GuideInfluence,
        body: Name,
        name: impl FnMut(&World, LoftCell<'_>) -> Option<Name>,
    ) -> Result<BodyId, LoftError>;

    /// New sheets in the same world, each named `body`: the loft through the side of the sections `sections`, sheets
    /// and profiles of curves ([`LoftProfile`]), one side face per matched piece through all sections, the surfaces as
    /// for [`OperationsWorld::loft`], without caps.
    ///
    /// - **Closed sections** (sheets, closed contours of curves): matched as for the solid, by the areas their contours
    ///   bound, so the side faces of sheets are the side faces of the solid, on the same surface and with the same
    ///   facing: away from the areas of the sections. The copies of the edges of the first and the last section are
    ///   the boundary of the sheets. The chain of the outer contours and every chain of holes share no edge without the
    ///   caps: each is a sheet of its own.
    /// - **Open sections** (open contours of curves): an open contour is an arc between two connections every section
    ///   has of its own, its ends: ends are matched to ends, and what lies between as the arcs of a loop between two
    ///   connections are, in order where two sections have as many pieces, else by the fractions of their arc length.
    ///   So a contour of m pieces gives m side faces between m + 1 side edges, the first and the last of which are
    ///   boundary edges of the sheet. Section 0 runs as its contour runs; every further one runs in the admissible
    ///   direction of the least cost: a direction is admissible if the points of the connections and guides lie along
    ///   the contour in the order they have in section 0, a point at the start of the contour there at its start and
    ///   one at its end at its end; the cost is the sum of the distances of the two ends from the matching ends of the
    ///   section before, each relative to the centroid of its section, across the course of the loft. The front of
    ///   the sheet lies to the right of the contour of section 0, seen from the normal of its plane, as the side faces
    ///   of [`OperationsWorld::extrude_curves`] do.
    /// - **The front** of side faces that leave section 0 to both sides of its plane, which no solid has, is that of
    ///   side faces that leave it to the side the course of the loft goes to.
    /// - **The plane of a section:** that of a sheet, or the one given with its curves; for curves of bodies
    ///   ([`ProfilePlane::OfCurves`], [`OperationsWorld::edge_profile`]) the plane they lie in or fit best, facing so
    ///   that a closed contour runs counterclockwise about it and an open one along the course of the loft, and for
    ///   straight curves the plane through their line that the course leaves most steeply. The normal, the course, the
    ///   distances from the neighbours and the area and centroid of a closed contour are taken over that plane (of its
    ///   projection where the curves lie in none); the side faces run through the curves themselves.
    ///
    /// # Parameters
    /// - `sections`: the sections in the order of the loft, all closed or all open.
    /// - `ends`: the points the loft begins or ends in, before the first section and after the last, through sheets
    ///   only; [`LoftEnds::NONE`] for none.
    /// - `start`: the matching of the outer loops ([`LoftAlignment`]). A vertex chooses the start on its loop
    ///   when there are no connections. None uses the first corner and uniform spacing on a ring.
    ///   Open sections begin at their ends.
    /// - `connections`: points of the outer loops or the open contours, one per section, through which the loft runs a
    ///   side edge each ([`SheetConnection`]); empty for none.
    /// - `guides`: curves that meet the outer loop or the contour of every section once, along which the loft runs a
    ///   side edge each, the side faces beside it following the curve ([`SheetGuide`]); empty for none.
    /// - `body`: the name of every new sheet.
    /// - `name`: called with the world and what an object arises from ([`LoftCell`]); returns its name, which it must
    ///   give for the side faces. It is never asked for a cap ([`LoftCell::Cap`]). The IDs are those of the edges and
    ///   vertices of the sections after splitting.
    ///
    /// # Returns
    /// The sheets, the one of the outer contours first, then one per chain of holes in the order of their first
    /// faces; one through open sections.
    ///
    /// Postcondition: the edges of the sections are split at the split points, and the contour of every profile of
    /// curves holds its pieces in the direction of the loft, also where the loft fails after the matching; the
    /// sections stay the caller's to remove ([`OperationsWorld::remove_curve_profile`]).
    ///
    /// # Preconditions
    /// The sheets are planar sheets of one face, the profiles of curves have one contour each, all in this world; all
    /// sections closed or all open; points only through sheets and without guides; every connection has a point per
    /// section on its outer loop or its contour; the callback names every side face, otherwise
    /// [`pm_errors::BugKind::Unnamed`].
    ///
    /// # Errors
    /// Those of [`OperationsWorld::loft`] that do not concern caps, so never [`LoftError::Reverses`]: without a cap in
    /// the plane of a section, the side faces may leave it to both sides, as long as each is regular
    /// ([`LoftError::Folds`]) and none cuts another ([`LoftError::CrossesItself`]);
    /// [`LoftError::EndsAmbiguous`] where an open section runs either way at the same cost;
    /// [`LoftError::ConnectionsCross`] where neither direction of an open section is admissible;
    /// [`LoftError::SectionFolds`] where a closed contour of curves encloses no area over its plane.
    ///
    /// # Cost
    /// As [`OperationsWorld::loft`] without the caps, plus O(faces of the world) to tell the sheets apart; per edge of a
    /// section of curves the quadrature of its length, for a fitted plane points along it, for a closed contour the
    /// quadrature of its area.
    ///
    /// # Examples
    /// ```
    /// use pm_analysis::prelude::*;
    /// use pm_geometry::{Curve, Frame, Line, Plane};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_operations::prelude::*;
    /// use pm_operations::{GuideInfluence, LoftCell, LoftEnds, LoftProfile, ProfileLoop, ProfileSegment};
    /// use pm_topology::{BodyId, BodyKind, Closedness, Direction, World};
    ///
    /// # fn named(token: Token, n: u32) -> Name {
    /// #     Name::numbered(None, token, n)
    /// # }
    /// // The square of side `side` about the z axis at the height `z`, as a planar sheet.
    /// # fn square(world: &mut World, side: f64, z: f64) -> BodyId {
    /// #     let h = side / 2.0;
    /// #     let corners = [(-h, -h), (h, -h), (h, h), (-h, h)].map(|(x, y)| Vec3::new(x, y, z));
    /// #     let segments = (0..4)
    /// #         .map(|i| {
    /// #             let (a, b) = (corners[i], corners[(i + 1) % 4]);
    /// #             ProfileSegment {
    /// #                 curve: Curve::Line(Line::new(a, (b - a) * (1.0 / side))),
    /// #                 t0: 0.0,
    /// #                 t1: side,
    /// #                 direction: Direction::Along,
    /// #                 name: named(Token::Line, i as u32 + 1),
    /// #             }
    /// #         })
    /// #         .collect();
    /// #     let plane = Plane::new(Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel"));
    /// #     let square = [ProfileLoop { segments, corners: corners.to_vec() }];
    /// #     let sheet = world.planar_sheet(plane, &square, named(Token::Region, 1), named(Token::Body, 1));
    /// #     sheet.expect("a valid profile")
    /// # }
    /// let mut world = World::new();
    /// let (below, above) = (square(&mut world, 4.0, 0.0), square(&mut world, 4.0, 3.0));
    /// let mut sections = [LoftProfile::Sheet(below), LoftProfile::Sheet(above)];
    ///
    /// let loft = Name::numbered(None, Token::Loft, 1);
    /// let sheets = world
    ///     .loft_surface(&mut sections, LoftEnds::NONE, None, &[], &[], GuideInfluence::ToNextSharp, named(Token::Body, 2), |_, cell| match cell {
    ///         LoftCell::Side(..) => Some(Name::created(loft.clone(), Token::Side, vec![])),
    ///         _ => None,
    ///     })
    ///     .expect("two squares one above the other");
    /// world.remove_body(below);
    /// world.remove_body(above);
    ///
    /// // The four walls of a box of 4 × 4 × 3, open at both ends: 4 · 4 · 3.
    /// let walls = world.body(sheets[0]);
    /// assert_eq!((sheets.len(), walls.kind(), walls.faces().count()), (1, BodyKind::Sheet, 4));
    /// assert_eq!(walls.outer_shell().expect("a shell").closedness(), Closedness::Open);
    /// assert!((walls.area(1e-9).expect("converges") - 48.0).abs() < 1e-6);
    /// ```
    #[allow(
        clippy::too_many_arguments,
        reason = "the sections, the points at their ends, the start, the connections and the guides of a loft with their influence"
    )]
    fn loft_surface(
        &mut self,
        sections: &mut [LoftProfile],
        ends: LoftEnds,
        start: impl Into<LoftAlignment>,
        connections: &[SheetConnection],
        guides: &[SheetGuide],
        influence: GuideInfluence,
        body: Name,
        name: impl FnMut(&World, LoftCell<'_>) -> Option<Name>,
    ) -> Result<Vec<BodyId>, LoftError>;

    /// Where the side edges of the outer loop of the loft through `sections` would run, without building or changing
    /// anything: per matched piece of the outer loop, per section in the order of the loft, the point where the piece
    /// begins, on the sheet as it is (a vertex, or a parameter inside an edge where the loft would split it), and the
    /// connection or the guide it runs through ([`LoftRail`]). A loft of rings that are not split has one piece, beginning where
    /// each ring is matched to begin, and no side edge; a loft of open contours has a side edge more, through their
    /// ends, and its first and last side edges are fixed ([`LoftRail::fixed`]): no connection moves them. What an
    /// application shows as the connectors of a loft, for the user to move them ([`SheetConnection`]).
    ///
    /// # Parameters
    /// - `sections`: the sections in the order of the loft, as for [`OperationsWorld::loft_surface`]; the sheets of a
    ///   solid loft ([`OperationsWorld::loft`]) as [`LoftProfile::Sheet`].
    /// - `ends`: the points the loft begins or ends in, before the first sheet and after the last; [`LoftEnds::NONE`]
    ///   for none.
    /// - `start`: the matching of the outer loops ([`LoftAlignment`]). A vertex chooses the start on its loop
    ///   when there are no connections. None uses the first corner and uniform spacing on a ring.
    /// - `connections`: points of the outer loops, one per section, through which the loft runs a side edge each
    ///   ([`SheetConnection`]); empty for none.
    /// - `guides`: curves that meet the outer loop of every section once, along which the loft runs a side edge each,
    ///   the side faces beside it following the curve ([`SheetGuide`]); empty for none.
    ///
    /// # Preconditions
    /// As [`OperationsWorld::loft_surface`], without the callback.
    ///
    /// # Errors
    /// The errors of the matching of [`OperationsWorld::loft_surface`]: [`LoftError::TooShort`],
    /// [`LoftError::PointTooNear`], [`LoftError::HolesToPoint`], [`LoftError::SectionAlongLoft`], [`LoftError::LoopCountMismatch`], [`LoftError::HolesAmbiguous`],
    /// [`LoftError::GuideMissesSection`], [`LoftError::GuideMeetsSectionTwice`], [`LoftError::GuideReverses`] (for the
    /// order of its points; whether it turns back between them is asked where the loft is built),
    /// [`LoftError::ConnectionsCross`] and [`LoftError::PieceTooShort`].
    ///
    /// # Cost
    /// The matching of the loft, without the splits; O(pieces × sections) for the result.
    fn loft_rails(
        &self,
        sections: &[LoftProfile],
        ends: LoftEnds,
        start: impl Into<LoftAlignment>,
        connections: &[SheetConnection],
        guides: &[SheetGuide],
    ) -> Result<Vec<LoftRail>, LoftError>;

    /// Splits every edge at all its places. Per edge: places whose vertex is already the start or the end of the edge
    /// fall away, places with the same vertex count once with the smallest t; the rest sorted by t. A ring edge
    /// becomes a closed edge at its first place (the other parameters moved behind it by the period); then from the
    /// back to the front `split_edge` at every place, so that the edge keeps its ID for the piece at the start and
    /// every place lies in the range of the edge being split. The topology evaluates no geometry: parameter and vertex
    /// come from the caller. Returns per split edge its pieces, sorted by the ID of the edge.
    ///
    /// # Preconditions
    /// Every place lies in the range of its edge (t0 < t < t1; for a ring edge anywhere, moved into the range by the
    /// period); two places of an edge with different vertices have different t; the curve of a ring edge repeats over
    /// its range ([`pm_topology::EdgeRef::repeats_over_range`]).
    ///
    /// # Cost
    /// O(s log s) for sorting the s places, a `split_edge` per place.
    fn split_edges(&mut self, splits: &[EdgeSplit]) -> Vec<EdgePieces>;

    /// Inserts `edges` into the face, chain by chain, and returns the pieces, `face` first, the others in the order
    /// they arise.
    ///
    /// 1. **Chains:** a vertex is a node if it lies on a loop of the face or if not exactly two of the edges end there;
    ///    a chain is a path of edges between two nodes without a node inside, or a cycle without nodes (a single ring
    ///    edge is one). Numbered by their smallest edge, each run in the direction in which that edge runs along its
    ///    curve.
    /// 2. **Insertion:** while chains are left, the first of the first kind that applies: from one loop of its piece
    ///    to another with `join_loops` (first, so that a hole a chain interrupts is joined to the rim before the rest
    ///    of the chain splits the piece), from a loop to the same loop with `split_face`, closed without touching a
    ///    loop with `cut_ring`. If none applies, a net of chains lies inside the piece: from a chain with an end on a
    ///    loop, the path turning most to the left at every node is inserted as one chain where it reaches a loop, and
    ///    with `insert_slit` where it ends at a node no other chain goes on from (a curve that ends inside the face);
    ///    a net that touches no loop gets a ring of it, the chain turning most to the left at every node, cut first,
    ///    and where that path ends at a node no other chain goes on from, the path is inserted with
    ///    `insert_free_slit` (a curve that lies inside the face with both ends), after which the rest of the net
    ///    touches a loop.
    /// 3. **Attachment:** where a vertex occurs more than once in a loop, the chain attaches between the lane that
    ///    begins there and the reversed lane that ends there in whose angle its tangent in (u, v) lies,
    ///    counterclockwise from the beginning lane, on the side of the face.
    /// 4. **Loops of the new piece:** `try_classify_against` the loop the new piece gets, at the middle of the first
    ///    lane of every other loop; inside means the loop falls into the new piece.
    /// 5. **Pieces of the chains:** after a split, every remaining chain lies in one of the two pieces, tested at the
    ///    middle of its first edge.
    /// 6. **Alignment:** after every insertion the loops along the inserted edges are aligned in place, and every loop
    ///    of the pieces concerned is checked to be ([`pm_topology::World::check_aligned`]), so that the windings and
    ///    classifications of the next step see curves that form a chain; at the end every loop is put into [0, P).
    ///
    /// Afterwards every edge has in this face as many lanes as it has sides in the face: two where both sides belong
    /// to the face, also in the same piece (a slit after `join_loops`, `insert_slit` or `insert_free_slit`).
    ///
    /// The slit, for a chain that ends inside the face, e.g. a tangential piece of a boolean that is
    /// imprinted because a transversal one ends at one of its ends, while its other end lies inside this face (the
    /// flat end of a cylinder touching another along a line that ends at the rim of the other's end); the topology
    /// keeps an edge ending inside a face as a slit. The same for a chain that lies inside the face with both ends,
    /// e.g. the edge of a body lying on a face of another that its faces only touch there: a slit in a loop of its own.
    ///
    /// For created faces only, not for a planned face.
    ///
    /// # Preconditions
    /// The edges meet each other and the lanes of the face only in vertices, lie in the face, and their curves in the
    /// parameter plane join continuously at the vertices (on periodic surfaces moved by the caller by multiples of the
    /// period). A violation is a bug ([`pm_errors::BugKind::Inconsistent`] or [`pm_errors::BugKind::LocalInvariant`]).
    ///
    /// # Cost
    /// For k chains and L lanes of the face O(k · (k + loops) · L) for the tests of steps 4 and 5; usually one to
    /// three chains.
    fn imprint_face(&mut self, face: FaceId, edges: &[ImprintEdge]) -> Vec<FaceId>;

    /// Unites, subtracts or intersects the solids `tools` with the solid `target`, all in this world; or trims with
    /// sheets (see the module of the boolean): a sheet tool subtracted from a solid leaves what lies in front of it,
    /// intersected what lies behind it; a solid subtracted from a sheet target leaves the pieces of the sheet outside
    /// it, intersected those inside; a sheet subtracted from a sheet target leaves the pieces of the target in front
    /// of it, intersected those behind it, and a sheet target keeps no face of its tool. The tools are
    /// processed one after the other in their order, each against all bodies the previous one left; for a union or a
    /// subtraction of solids, consecutive tools whose boxes lie apart are processed together, as one step with the
    /// same result (a pattern of holes). Per step: the
    /// candidate pairs of objects of both operands by their boxes; the events and sections of the pairs below faces
    /// against faces; the cut pieces of the pairs of faces, or that they lie on each other; the groups of all points;
    /// both operands imprinted on their own; every region of their faces inside, outside or on the other operand,
    /// locally at the seams; the pieces chosen by `op`, the operands joined along their seams, the shells regrouped
    /// and arranged into bodies. At the end the topology is checked.
    ///
    /// The target keeps its ID and its name if a piece contains faces of it; further pieces are new bodies named
    /// after the first operand (target, then tools) whose faces they contain. The tools are consumed. Faces are only
    /// split, never created: every piece carries the name of its original, and new edges and vertices are unnamed,
    /// so the feature names them at its end.
    ///
    /// # Preconditions
    /// The target and the tools are bodies of this world, different from each other.
    ///
    /// # Errors
    /// [`BooleanError::OpenOperand`] for a solid operand with an open shell; [`BooleanError::SheetOperands`] for a
    /// union with a sheet; [`BooleanError::NotDividing`] for a sheet tool whose rim lies in the target;
    /// [`BooleanError::ToleranceExceeded`] and
    /// [`BooleanError::BelowMinimumSize`] from grouping the points; [`BooleanError::IntersectionFailed`] for a pair
    /// whose intersection fails or is not supported yet; [`BooleanError::NotManifold`] and [`BooleanError::Touching`]
    /// for touches within one body of the result (also a vertex where faces meet in more than one fan). An empty
    /// result is no error.
    ///
    /// # Cost
    /// Per step (a tool, or a batch of tools apart) the boxes of all objects of both operands, O(n log n) for the
    /// candidates, an intersection per
    /// candidate pair, the sections indexed by face once (O(s log n) for s sections) and per pair of faces only those
    /// at its faces, the grouping in O(n log n), and imprinting, classifying and assembling in O(objects touched)
    /// plus O(faces of the world) for regrouping the shells.
    fn boolean(&mut self, target: BodyId, tools: &[BodyId], op: BoolOp) -> Result<BooleanResult, BooleanError>;

    /// The region the solids `a` and `b` share and the places where they only touch, as the boolean classifies the
    /// pair: its phases 1 to 6 ([`OperationsWorld::boolean`]: candidates, events, cut curves, groups, both solids
    /// imprinted into this world, every region of their faces inside, outside or on the other), stopped before it
    /// assembles a body. The region inside both is bounded by the pieces an intersection keeps: those of each inside
    /// the other, and once those of `a` lying on `b` with the same sense. Where the boundaries meet outside it, the
    /// solids touch: in an area where pieces lie on each other with opposite sense, along a curve where a cut edge or
    /// a tangential piece bounds no piece of the region, in a point where a group of points or a touch of two
    /// surfaces lies on none (see the module `shared` of the boolean). Interference detection decides by it: the
    /// solids share volume exactly where the region has faces, the same decision as [`BooleanResult::overlaps`],
    /// without a threshold of volume, and a pair whose intersection would not be manifold (two regions touching in
    /// an edge) is decided as well.
    ///
    /// The world keeps both solids imprinted: their faces split along the cut edges, which a caller works on a copy
    /// of the world for (a clone of the world costs O(1)).
    ///
    /// # Parameters
    /// - `a`: the first solid; its pieces on `b` with the same sense bound the region, and those with the opposite
    ///   sense are the areas of contact.
    /// - `b`: the second solid.
    ///
    /// # Returns
    /// The faces of the region and the contacts, faces after the imprinting of this world.
    ///
    /// # Preconditions
    /// `a` and `b` are different solids of this world.
    ///
    /// # Errors
    /// [`BooleanError::OpenOperand`] for a solid with an open shell; the errors of the phases 1 to 6 of the boolean:
    /// [`BooleanError::ToleranceExceeded`], [`BooleanError::BelowMinimumSize`], [`BooleanError::IntersectionFailed`],
    /// [`BooleanError::SeamedRing`], [`BooleanError::Unresolved`], [`BooleanError::NotManifold`] (a ring the
    /// imprinting cannot insert).
    ///
    /// # Cost
    /// The phases 1 to 6 of one step of the boolean (see [`OperationsWorld::boolean`]); then a box tree of the faces of
    /// the region and, per cut edge, tangential piece and point where the solids meet, a lookup and a projection onto
    /// the faces of the region near it.
    ///
    /// # Examples
    /// ```
    /// use pm_operations::prelude::*;
    /// # use pm_geometry::{Curve, Frame, Line, Plane};
    /// # use pm_naming::{Name, Token};
    /// # use pm_numerics::Vec3;
    /// # use pm_operations::{ProfileLoop, ProfileSegment, SweepCell};
    /// # use pm_topology::{BodyId, Direction, World};
    /// # fn block(world: &mut World, n: u32, min: Vec3, max: Vec3) -> BodyId {
    /// #     let c = [min, Vec3::new(max.x, min.y, min.z), Vec3::new(max.x, max.y, min.z), Vec3::new(min.x, max.y, min.z)];
    /// #     let name = |token, k: u32| Name::numbered(None, token, n * 100 + k);
    /// #     let segments = (0..4).map(|i| {
    /// #         let (p, q) = (c[i], c[(i + 1) % 4]);
    /// #         let curve = Curve::Line(Line::new(p, (q - p).normalized().expect("not zero")));
    /// #         let (direction, name) = (Direction::Along, name(Token::Line, i as u32));
    /// #         ProfileSegment { curve, t0: 0.0, t1: p.dist(q), direction, name }
    /// #     }).collect();
    /// #     let loops = [ProfileLoop { segments, corners: c.to_vec() }];
    /// #     let plane = Plane::new(Frame::new(min, Vec3::Z, Vec3::X).expect("not parallel"));
    /// #     let (region, body) = (name(Token::Region, 10), name(Token::Body, 11));
    /// #     let sheet = world.planar_sheet(plane, &loops, region, body).expect("a profile");
    /// #     let mut k = 20;
    /// #     let made = |_: &World, _: SweepCell| { k += 1; Some(name(Token::Side, k)) };
    /// #     let solid = world.extrude(sheet, Vec3::Z * (max.z - min.z), name(Token::Body, 12), made).expect("a solid");
    /// #     world.remove_body(sheet);
    /// #     solid
    /// # }
    /// // Two blocks that overlap in a box of 2 × 3 × 4: six faces bound the region, three of each block.
    /// let mut world = World::new();
    /// let a = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
    /// let b = block(&mut world, 2, Vec3::new(8.0, 7.0, 6.0), Vec3::new(20.0, 20.0, 20.0));
    /// let region = world.shared_region(a, b).expect("decided");
    /// assert_eq!(region.faces.len(), 6);
    /// assert!(region.contacts.faces.is_empty());
    /// ```
    fn shared_region(&mut self, a: BodyId, b: BodyId) -> Result<SharedRegion, BooleanError>;

    /// Removes the faces `faces` from their bodies, with the edges and vertices no other face uses. A body without one
    /// of its faces bounds no material: what remains of it is a sheet, and where its remaining faces fall into pieces
    /// that share no edge, a sheet per piece. The first piece stays the body, every further one is a new sheet of the
    /// same name. A body that loses all its faces is removed. The edges the removed faces shared with remaining ones
    /// stay, as boundary edges of the sheets, with their names; none of them is smooth any more
    /// ([`pm_topology::EdgeRef::is_smooth`]), since it joins no two faces. At each new boundary Vertex,
    /// disconnected groups of incident Edges receive separate Vertices at the same position, according to
    /// [`World::separate_fans`].
    ///
    /// | Body | Faces removed | What remains |
    /// |---|---|---|
    /// | solid or sheet | some, the rest in one piece | the body, a sheet |
    /// | solid or sheet | some, the rest in several pieces | the body and a new sheet per further piece |
    /// | solid or sheet | all | nothing: the body is removed |
    ///
    /// # Parameters
    /// - `faces`: the faces to remove, of any bodies.
    ///
    /// # Returns
    /// The sheets that remain of the bodies of `faces`, body by body in the order of their IDs, the pieces of one in
    /// the order of their smallest face.
    ///
    /// # Preconditions
    /// The faces live in this world, each named once.
    ///
    /// # Cost
    /// For L Lanes of the removed Faces, O(L log L) time and O(L) temporary storage for membership and
    /// the new boundary, plus [`World::separate_fans`] at each Vertex of that boundary. Per affected Body
    /// O(Faces of the World + Lanes of the Body) to find the connected pieces.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Frame, Line, Plane};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_operations::prelude::*;
    /// use pm_operations::{ProfileLoop, ProfileSegment, SweepCell, SweepEnd};
    /// use pm_topology::{BodyKind, Closedness, Direction, FaceId, World};
    ///
    /// # let named = |token, n| Name::numbered(None, token, n);
    /// # let corners = [(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
    /// # let segments = (0..4)
    /// #     .map(|i| {
    /// #         let (a, b) = (corners[i], corners[(i + 1) % 4]);
    /// #         ProfileSegment {
    /// #             curve: Curve::Line(Line::new(a, (b - a) * 0.5)),
    /// #             t0: 0.0,
    /// #             t1: 2.0,
    /// #             direction: Direction::Along,
    /// #             name: named(Token::Line, i as u32 + 1),
    /// #         }
    /// #     })
    /// #     .collect();
    /// # let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"));
    /// # let square = [ProfileLoop { segments, corners: corners.to_vec() }];
    /// let mut world = World::new();
    /// // A cube of edge 2 from a square and an extrusion, its setup hidden here.
    /// # let sheet = world
    /// #     .planar_sheet(plane, &square, named(Token::Region, 1), named(Token::Body, 1))
    /// #     .expect("a valid profile");
    /// # let cube = world
    /// #     .extrude(sheet, Vec3::new(0.0, 0.0, 2.0), named(Token::Body, 2), |_, cell| match cell {
    /// #         SweepCell::Side(..) => Some(named(Token::Side, 1)),
    /// #         SweepCell::Cap(_, SweepEnd::Start) => Some(named(Token::Start, 1)),
    /// #         SweepCell::Cap(_, SweepEnd::End) => Some(named(Token::End, 1)),
    /// #         _ => None,
    /// #     })
    /// #     .expect("a height of 2");
    /// # world.remove_body(sheet);
    /// let top = named(Token::End, 1);
    /// let lid: Vec<FaceId> = world.body(cube).faces().filter(|f| *f.name() == top).map(|f| f.id()).collect();
    ///
    /// // Without its top the cube is an open box: one sheet of five faces, the same body.
    /// assert_eq!(world.delete_faces(&lid), vec![cube]);
    /// let open = world.body(cube);
    /// assert_eq!((open.kind(), open.faces().count()), (BodyKind::Sheet, 5));
    /// assert_eq!(open.outer_shell().expect("a shell").closedness(), Closedness::Open);
    /// ```
    fn delete_faces(&mut self, faces: &[FaceId]) -> Vec<BodyId>;

    /// Removes from the Faces of the Bodies of the Edges `edges` every point nearer to them than `radius`, and keeps
    /// what lies at the radius or farther, as sheets: the pipe cut. The zone is the union of the open balls of the
    /// radius about the points of the Edges, their Vertices included. Its boundary is made of a tube about every Edge
    /// and a part of a sphere about every Vertex where the Edges leave directions behind them all, not trimmed against
    /// each other; every Face is cut along all of them, and each piece is kept or removed by the distance of one inner
    /// point from the Edges against the radius, where a distance at the radius within the tolerance of the Edge keeps
    /// it. No Face is created: every kept piece is a piece of a Face of the Body on its Surface with its facing, and
    /// the kept pieces of one Face that a cut does not separate are one Face again. A solid becomes sheets, one per
    /// connected piece. A new Edge between a kept and a removed piece of a Face, a rim, is named by `name`; every
    /// other new Edge and Vertex is left without a name.
    ///
    /// # Parameters
    /// - `edges`: the Edges, sorted, each once; each lies on a Face, and every Body with one of them is cut by the zone
    ///   of all of them.
    /// - `radius`: the radius of the zone in mm.
    /// - `name`: the name of a rim, from the World as it is then and the kept Face and the source of the rim
    ///   ([`PipeCutRim`]).
    ///
    /// # Returns
    /// Per Body of the Edges, in the order of their IDs, its sheets: the Body first where anything of it remains, then
    /// its further pieces in the order of their smallest Face; empty where nothing remains, and the Body is gone.
    ///
    /// # Preconditions
    /// `edges` is not empty, sorted, each once, every one an Edge of a Face of the World; `radius` is finite and above
    /// 0.
    ///
    /// # Errors
    /// [`PipeCutError::Folds`] for an Edge whose tube folds at the radius; [`PipeCutError::UnsupportedEdge`] for an
    /// Edge the sweep cannot carry; [`PipeCutError::Cusp`] for a Vertex where two Edges leave in the same direction;
    /// the failures of the arrangement ([`PipeCutError::IntersectionFailed`], [`PipeCutError::ToleranceExceeded`],
    /// [`PipeCutError::BelowMinimumSize`], [`PipeCutError::SeamedRing`], [`PipeCutError::NoRing`]). The folds, the
    /// carrying and the cusps are decided before the World changes; after a failure of the arrangement the World is
    /// left as it stands, to be discarded.
    ///
    /// # Cost
    /// Per Edge a tube (a sweep surface, closed forms about a line and a circle) and the proof that it does not fold;
    /// per Vertex its joint; per Body the arrangement of its Faces with the zone, then per piece one inner point and a
    /// projection onto each Edge within reach.
    ///
    /// # Examples
    /// ```
    /// use pm_analysis::prelude::*;
    /// use pm_geometry::{Frame, Plane, Surface};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::{Vec2, Vec3};
    /// use pm_operations::prelude::*;
    /// use pm_topology::{EdgeId, Facing, World};
    ///
    /// let named = |token, n| Name::numbered(None, token, n);
    /// let plane = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")));
    /// let corners = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)].map(|(u, v)| Vec2::new(u, v));
    /// let mut world = World::new();
    /// let sheet = world
    ///     .surface_sheet(plane, &[corners.to_vec()], Facing::Outward, named(Token::Face, 1), named(Token::Body, 1))
    ///     .expect("corners apart");
    /// let edge: EdgeId = world
    ///     .body(sheet)
    ///     .edges()
    ///     .find(|e| e.vertices().all(|v| v.point().y.abs() < 1e-9))
    ///     .map(|e| e.id())
    ///     .expect("the edge y = 0");
    ///
    /// // Within 2 of the edge y = 0 lies the strip of the sheet below y = 2: 80 of its 100 remain.
    /// let cut = world.pipe_cut(&[edge], 2.0, |_, _| named(Token::Boundary, 1)).expect("no fold");
    /// assert_eq!(cut, vec![(sheet, vec![sheet])]);
    /// let area: f64 = world.body(sheet).faces().map(|f| f.area().expect("converges")).sum();
    /// assert!((area - 80.0).abs() < 1e-6);
    /// ```
    fn pipe_cut(
        &mut self,
        edges: &[EdgeId],
        radius: f64,
        name: impl FnMut(&World, PipeCutRim) -> Name,
    ) -> Result<Vec<(BodyId, Vec<BodyId>)>, PipeCutError>;

    /// Removes the faces `faces` from their bodies and closes what they leave with the faces around them: each grows
    /// on its own surface, and each edge at the hole along its own curve, until they meet. The body keeps its kind, a
    /// solid stays a solid and a sheet a sheet with the same boundary. No surface and no face is created; new are only
    /// the edges and vertices where faces meet that were no neighbours before (see the module `patch`):
    ///
    /// | The deleted faces that hang together | How the hole closes |
    /// |---|---|
    /// | faces beyond inner loops of the faces around them (a hole, a pocket, a boss) | each face covers the disc of its loop on its surface |
    /// | a disk whose boundary has vertices (a fillet, a chamfer, a face with corners) | the faces around meet in one point, or in the points every three of them meet in, with new edges between them |
    /// | a band between two rings, each one edge without vertices (a fillet or a chamfer on the rim of a cylinder) | the two faces across meet in one ring edge |
    /// | an annulus, between two rings over several faces or with vertices (a round on a rim whose end is cut by a plane) | the edge at each corner of the faces around one ring grows until it meets a face around the other, and new edges between such points join them |
    /// | recorded blend sections whose gap stays open | restore the sharp Edges from the contacts, supports and ends |
    /// | two polygonal sides and the top of a straight partition | each surrounding plane continues across the gap |
    /// | any other shape | [`PatchError::NotCovered`] |
    ///
    /// The patched body is a new body that takes the place of the old one: its faces have new IDs, and keep their
    /// names, as do the body and every edge and vertex that stays one; the new edges and vertices have no name. Faces
    /// of several bodies are patched body by body.
    ///
    /// # Parameters
    /// - `faces`: the faces to delete, of any bodies.
    ///
    /// # Returns
    /// The patched bodies, one per body of `faces`, in the order of the IDs of those bodies.
    ///
    /// # Preconditions
    /// The faces live in this world, each named once, at least one.
    ///
    /// # Errors
    /// [`PatchError::DoesNotClose`] where the faces around a deleted face do not meet so, or nothing is left;
    /// [`PatchError::OpenWound`] for a deleted face at the boundary of a sheet; [`PatchError::NotCovered`] for a
    /// shape that is not built; [`PatchError::Crosses`] where a face that grew runs through another;
    /// [`PatchError::Skin`] where a surface or an edge cannot grow as far as the patch needs, or a face that grew
    /// would fold over itself there. The world is unchanged then.
    ///
    /// # Cost
    /// Per region of faces beyond inner loops its feet; for the other regions the plan of the skin of the body at
    /// distance 0, O(1) per face and edge away from them besides the points where the faces around them meet, and the
    /// fold check of the faces that grew on surfaces that may fold; the new body, O(objects of the body); and its
    /// check for faces that cut each other, O(faces²) box tests. A straight partition also needs a copy of the
    /// solid, the extrusion of one side, a Boolean subtraction and a merge along the affected Edges.
    /// Restoring sharp Edges beneath blends needs two copies sharing geometry and the intersections
    /// of the supports along the bands and at their ends.
    ///
    /// # Examples
    /// ```
    /// use pm_analysis::prelude::*;
    /// use pm_geometry::{Circle, Curve, Frame, Line, Plane};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_operations::prelude::*;
    /// use pm_operations::{ProfileLoop, ProfileSegment};
    /// use pm_topology::{BodyKind, Direction, FaceId, World};
    /// use std::f64::consts::TAU;
    ///
    /// # let named = |token, n| Name::numbered(None, token, n);
    /// # let corners = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
    /// # let segments = (0..4)
    /// #     .map(|i| {
    /// #         let (a, b) = (corners[i], corners[(i + 1) % 4]);
    /// #         ProfileSegment {
    /// #             curve: Curve::Line(Line::new(a, (b - a) * 0.1)),
    /// #             t0: 0.0,
    /// #             t1: 10.0,
    /// #             direction: Direction::Along,
    /// #             name: named(Token::Line, i as u32 + 1),
    /// #         }
    /// #     })
    /// #     .collect();
    /// # let frame = Frame::new(Vec3::new(5.0, 5.0, 0.0), Vec3::Z, Vec3::X).expect("not parallel");
    /// # let hole = ProfileSegment {
    /// #     curve: Curve::Circle(Circle::new(frame, 2.0)),
    /// #     t0: 0.0,
    /// #     t1: TAU,
    /// #     direction: Direction::Against,
    /// #     name: named(Token::Circle, 1),
    /// # };
    /// # let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"));
    /// # let profile = [
    /// #     ProfileLoop { segments, corners: corners.to_vec() },
    /// #     ProfileLoop { segments: vec![hole], corners: Vec::new() },
    /// # ];
    /// let mut world = World::new();
    /// // A plate of 10 × 10 × 2 with a hole of radius 2 through it, its setup hidden here.
    /// # let sheet = world
    /// #     .planar_sheet(plane, &profile, named(Token::Region, 1), named(Token::Body, 1))
    /// #     .expect("a valid profile");
    /// # let plate = world
    /// #     .extrude(sheet, Vec3::new(0.0, 0.0, 2.0), named(Token::Body, 2), |_, _| Some(named(Token::Side, 1)))
    /// #     .expect("a height of 2");
    /// # world.remove_body(sheet);
    /// let wall: Vec<FaceId> = world
    ///     .body(plate)
    ///     .faces()
    ///     .filter(|f| matches!(f.surface(), pm_geometry::Surface::Cylinder(_)))
    ///     .map(|f| f.id())
    ///     .collect();
    ///
    /// // Without the wall of the hole, top and bottom close over it: a plate of six faces.
    /// let patched = world.delete_and_patch_faces(&wall).expect("the hole closes");
    /// let body = world.body(patched[0]);
    /// assert_eq!((body.kind(), body.faces().count()), (BodyKind::Solid, 6));
    /// let volume = body.mass_properties(1e-9).expect("converges").volume;
    /// assert!((volume - 200.0).abs() < 1e-6);
    /// ```
    fn delete_and_patch_faces(&mut self, faces: &[FaceId]) -> Result<Vec<BodyId>, PatchError>;

    /// Knits sheets: joins them along the boundary edges they share into one sheet, which becomes a solid where
    /// `solid` asks for one and the result is closed.
    ///
    /// Knit joins what lies on each other. No face is lost and none is created: two boundary edges on one curve
    /// become one edge with two faces. The result is one body, that of the first sheet, under its name; the other
    /// bodies go.
    ///
    /// | Two boundary edges | Result |
    /// |---|---|
    /// | on one curve over the same length, within the sum of their tolerances | one edge; their vertices become one |
    /// | on one curve, one ending in the middle of the other | both are split at the vertices of the other; the common part becomes one edge, the rest stays boundary |
    /// | touching in a point only | nothing is joined there |
    /// | three or more on one curve | [`KnitError::NonManifold`] |
    /// | farther apart than their tolerances | they stay boundary |
    /// | farther apart than their tolerances, within `tolerance` | as on one curve: joined, the gap their tolerance |
    ///
    /// With `tolerance`, the gap control, what lies within it counts as lying on each other: a boundary edge no longer
    /// than it collapses into one vertex before the sheets are sewn, every other boundary edge and vertex on one takes
    /// part with at least half of it, and after the knit every object so raised carries what it had or what its
    /// geometry needs, whichever is more (module `knit_gap`).
    ///
    /// | The sheets | Result |
    /// |---|---|
    /// | all hang together through common boundary edges | one sheet |
    /// | one shares no boundary edge with the others | [`KnitError::Apart`]; the world is unchanged |
    /// | two meet in the interior of a face: crossing, touching, lying on each other, a boundary ending inside | [`KnitError::Crosses`]; the world is unchanged |
    /// | the faces at a joined edge face opposite ways | the sheets chosen later are reversed; where that contradicts itself, [`KnitError::NotOrientable`] |
    /// | closed, and a solid is asked for | a solid whose normals point outward |
    /// | a boundary edge is left, and a solid is asked for | [`KnitError::NotClosed`] |
    /// | a single sheet | itself; a solid where it is closed and one is asked for |
    ///
    /// Where the sheets meet, the arrangement tells that the boolean runs as well: its table of the pairs of
    /// objects of two sheets, the stamping that splits edges at the vertices of the others and names the pairs of
    /// counterparts, and the joining of the pairs. Knitting selects nothing between stamping and joining: every
    /// face stays. A joined edge is the edge of the sheet chosen earlier and keeps its name.
    ///
    /// # Parameters
    /// - `sheets`: the sheets, in the order chosen: the first gives the result its body and its name and keeps the
    ///   way it faces as a sheet.
    /// - `solid`: whether the result is to be a solid.
    /// - `tolerance`: the tolerance of its own in mm, the gap control; none for the tolerances of the sheets.
    ///
    /// # Returns
    /// The body of the result and the edges along which sheets were joined ([`Knitted`]).
    ///
    /// # Preconditions
    /// At least one body; every body is a sheet of this world, named once; a tolerance lies in (0,
    /// [`MAX_KNIT_TOLERANCE`]].
    ///
    /// # Errors
    /// [`KnitError`]. Without a tolerance the world is unchanged where the sheets cross, where one lies apart and where
    /// the table of the arrangement fails; after any other error, and after every error with a tolerance, it is changed
    /// and to be given up.
    ///
    /// # Cost
    /// The arrangement of the sheets: a question per pair of their objects whose boxes meet; a split per vertex of
    /// one sheet on an edge of another and a merge per pair of counterparts; O(faces) to gather the body.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Frame, Line, Plane};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_operations::prelude::*;
    /// use pm_operations::{ProfileLoop, ProfileSegment};
    /// use pm_topology::{BodyKind, Direction, World};
    ///
    /// // Two squares of side 10 that meet along the line from (10, 0, 0) to (10, 10, 0): one in the plane z = 0, one
    /// // standing on that line in the plane x = 10.
    /// let named = |token, n: u32| Name::numbered(None, token, n);
    /// let square = |world: &mut World, corners: [Vec3; 4], normal: Vec3, n: u32| {
    ///     let segments = (0..4)
    ///         .map(|i| {
    ///             let d = corners[(i + 1) % 4] - corners[i];
    ///             ProfileSegment {
    ///                 curve: Curve::Line(Line::new(corners[i], d * (1.0 / d.length()))),
    ///                 t0: 0.0,
    ///                 t1: d.length(),
    ///                 direction: Direction::Along,
    ///                 name: named(Token::Line, 10 * n + i as u32),
    ///             }
    ///         })
    ///         .collect();
    ///     let frame = Frame::new(corners[0], normal, corners[1] - corners[0]).expect("not parallel");
    ///     let loops = [ProfileLoop { segments, corners: corners.to_vec() }];
    ///     world
    ///         .planar_sheet(Plane::new(frame), &loops, named(Token::Face, n), named(Token::Body, n))
    ///         .expect("the corners match")
    /// };
    /// let p = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
    /// let mut world = World::new();
    /// let on_ground = [p(0.0, 0.0, 0.0), p(10.0, 0.0, 0.0), p(10.0, 10.0, 0.0), p(0.0, 10.0, 0.0)];
    /// let upright = [p(10.0, 0.0, 0.0), p(10.0, 0.0, 10.0), p(10.0, 10.0, 10.0), p(10.0, 10.0, 0.0)];
    /// let floor = square(&mut world, on_ground, Vec3::Z, 1);
    /// let wall = square(&mut world, upright, Vec3::X, 2);
    ///
    /// let knitted = world.knit(&[floor, wall], false, None).expect("the squares share an edge");
    /// assert_eq!(knitted.body, floor);
    /// let sheet = world.body(floor);
    /// assert_eq!((sheet.kind(), sheet.faces().count(), sheet.edges().count()), (BodyKind::Sheet, 2, 7));
    /// assert_eq!(knitted.joined.len(), 1);
    /// ```
    fn knit(&mut self, sheets: &[BodyId], solid: bool, tolerance: Option<f64>) -> Result<Knitted, KnitError>;

    /// Divides `sheets` along the curves in which they meet each other and the boundaries of `solids`, all at once, into
    /// their pieces: the faces of a sheet that hang together across edges that are no cuts. The sheets stay bodies,
    /// their faces split along the cuts; which pieces stay the caller then says to [`OperationsWorld::keep_pieces`].
    /// The solids only cut, and are unchanged.
    ///
    /// A cut that ends inside a face, because the other sheet ends there, separates nothing. A sheet no other body
    /// divides is one piece. Faces of two sheets that lie on each other are divided along each other's boundaries.
    ///
    /// # Parameters
    /// - `sheets`: the sheets that cut each other, in the order that decides which name a joined sheet gets.
    /// - `solids`: solids that cut them too.
    ///
    /// # Returns
    /// The division with its pieces ([`SheetDivision::pieces`]).
    ///
    /// # Preconditions
    /// The bodies are of this world, each named once; `sheets` are sheets, at least one, `solids` solids; two bodies or
    /// more in all.
    ///
    /// # Errors
    /// The failures of the arrangement: [`KnitError::IntersectionFailed`], [`KnitError::ToleranceExceeded`],
    /// [`KnitError::BelowMinimumSize`], [`KnitError::SeamedRing`] and [`KnitError::Unresolved`]. The world may be
    /// changed after them and is to be given up.
    ///
    /// # Cost
    /// The arrangement of the bodies, a question per pair of their objects whose boxes meet; a copy of every solid;
    /// O(lanes) to find the pieces and a reading of the faces at every cut edge.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Frame, Line, Plane};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_operations::prelude::*;
    /// use pm_operations::{ProfileLoop, ProfileSegment};
    /// use pm_topology::{Direction, World};
    ///
    /// let named = |token, n: u32| Name::numbered(None, token, n);
    /// let square = |world: &mut World, corners: [Vec3; 4], normal: Vec3, n: u32| {
    ///     let segments = (0..4)
    ///         .map(|i| {
    ///             let d = corners[(i + 1) % 4] - corners[i];
    ///             ProfileSegment {
    ///                 curve: Curve::Line(Line::new(corners[i], d * (1.0 / d.length()))),
    ///                 t0: 0.0,
    ///                 t1: d.length(),
    ///                 direction: Direction::Along,
    ///                 name: named(Token::Line, 10 * n + i as u32),
    ///             }
    ///         })
    ///         .collect();
    ///     let frame = Frame::new(corners[0], normal, corners[1] - corners[0]).expect("not parallel");
    ///     let loops = [ProfileLoop { segments, corners: corners.to_vec() }];
    ///     world
    ///         .planar_sheet(Plane::new(frame), &loops, named(Token::Face, n), named(Token::Body, n))
    ///         .expect("the corners match")
    /// };
    /// // A floor of side 10, and a wall across its middle that reaches as far below it as above.
    /// let p = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
    /// let mut world = World::new();
    /// let on_ground = [p(0.0, 0.0, 0.0), p(10.0, 0.0, 0.0), p(10.0, 10.0, 0.0), p(0.0, 10.0, 0.0)];
    /// let upright = [p(5.0, 0.0, -5.0), p(5.0, 10.0, -5.0), p(5.0, 10.0, 5.0), p(5.0, 0.0, 5.0)];
    /// let floor = square(&mut world, on_ground, Vec3::Z, 1);
    /// let wall = square(&mut world, upright, Vec3::X, 2);
    /// let division = world.divide_sheets(&[floor, wall], &[]).expect("two planes cross");
    /// assert_eq!(division.pieces().iter().map(|piece| piece.sheet).collect::<Vec<_>>(), [floor, floor, wall, wall]);
    /// ```
    fn divide_sheets(&mut self, sheets: &[BodyId], solids: &[BodyId]) -> Result<SheetDivision, KnitError>;

    /// Keeps the pieces of a `division` that `keep` marks and drops the others. With `join` the pieces that stay are
    /// joined along the cuts at which two of them meet, turned to face the same way where they do not (the pieces of
    /// the sheet named first stay as they are), and every set that hangs together is one sheet, the body of the first
    /// sheet it has faces of; without it every sheet keeps what stays of it, one body per connected set.
    ///
    /// Faces that lie side by side on one surface across a cut are not merged: the caller does so along the edges of
    /// the result ([`OperationsWorld::merge_faces_along`]).
    ///
    /// # Parameters
    /// - `division`: the division of the sheets.
    /// - `keep`: per piece whether it stays, in the order of [`SheetDivision::pieces`].
    /// - `join`: whether the pieces that stay are joined.
    ///
    /// # Returns
    /// The sheets that remain, and the edges the cuts created or changed.
    ///
    /// # Preconditions
    /// `division` was made in this world, which nothing changed since; `keep` has an entry per piece, at least one of
    /// them true.
    ///
    /// # Errors
    /// With `join` [`KnitError::NonManifold`] for the edges of a cut at which more than two faces would meet, and
    /// [`KnitError::NotOrientable`]; in either case [`KnitError::ToleranceExceeded`] where an edge of the result lies
    /// too far off its faces. The world is changed after them and is to be given up.
    ///
    /// # Cost
    /// O(lanes of the dropped faces) to remove them; per pair of cut edges a merge; O(faces of the world) per sheet to
    /// gather and regroup them.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Frame, Line, Plane};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_operations::prelude::*;
    /// use pm_operations::{ProfileLoop, ProfileSegment};
    /// use pm_topology::{Direction, World};
    ///
    /// let named = |token, n: u32| Name::numbered(None, token, n);
    /// let square = |world: &mut World, corners: [Vec3; 4], normal: Vec3, n: u32| {
    ///     let segments = (0..4)
    ///         .map(|i| {
    ///             let d = corners[(i + 1) % 4] - corners[i];
    ///             ProfileSegment {
    ///                 curve: Curve::Line(Line::new(corners[i], d * (1.0 / d.length()))),
    ///                 t0: 0.0,
    ///                 t1: d.length(),
    ///                 direction: Direction::Along,
    ///                 name: named(Token::Line, 10 * n + i as u32),
    ///             }
    ///         })
    ///         .collect();
    ///     let frame = Frame::new(corners[0], normal, corners[1] - corners[0]).expect("not parallel");
    ///     let loops = [ProfileLoop { segments, corners: corners.to_vec() }];
    ///     world
    ///         .planar_sheet(Plane::new(frame), &loops, named(Token::Face, n), named(Token::Body, n))
    ///         .expect("the corners match")
    /// };
    /// // A floor of side 10, and a wall across its middle that reaches as far below it as above.
    /// let p = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
    /// let mut world = World::new();
    /// let on_ground = [p(0.0, 0.0, 0.0), p(10.0, 0.0, 0.0), p(10.0, 10.0, 0.0), p(0.0, 10.0, 0.0)];
    /// let upright = [p(5.0, 0.0, -5.0), p(5.0, 10.0, -5.0), p(5.0, 10.0, 5.0), p(5.0, 0.0, 5.0)];
    /// let floor = square(&mut world, on_ground, Vec3::Z, 1);
    /// let wall = square(&mut world, upright, Vec3::X, 2);
    /// let division = world.divide_sheets(&[floor, wall], &[]).expect("two planes cross");
    /// // One half of the floor and one half of the wall, joined into an angle.
    /// let kept = world.keep_pieces(&division, &[true, false, true, false], true).expect("two pieces meet");
    /// assert_eq!(kept.bodies, [floor]);
    /// assert_eq!((world.body(floor).faces().count(), world.body(floor).edges().count()), (2, 7));
    /// ```
    fn keep_pieces(&mut self, division: &SheetDivision, keep: &[bool], join: bool) -> Result<KeptPieces, KnitError>;

    /// The regions of space that `sheets` enclose together, with the faces of `solids`, each as a new solid. The sheets
    /// need no trimming before: they are cut where they cross, what hangs over or only stands in a region is left out,
    /// and where two regions share a wall, each has a copy of it. Nothing between the sheets is a region where they
    /// leave a gap. What lies in the material of a solid is none.
    ///
    /// Faces that lie side by side on one surface, across an edge from which a sheet that stands there was left out,
    /// are not merged: the caller does so along [`EnclosedRegion::edges`] ([`OperationsWorld::merge_faces_along`]).
    ///
    /// # Parameters
    /// - `sheets`: the sheets; they are used up.
    /// - `solids`: solids whose faces take part as walls; they stay as they are.
    ///
    /// # Returns
    /// The regions, those of the sheets named first before the others; none where the sheets enclose nothing. The
    /// solids and their faces, edges and vertices have the names of what they are copies of.
    ///
    /// # Preconditions
    /// The bodies are of this world, each named once; `sheets` are sheets, at least one, `solids` solids.
    ///
    /// # Errors
    /// The failures of the arrangement, as [`OperationsWorld::divide_sheets`]; [`KnitError::Tangent`] where three faces
    /// or more meet along an edge and two of them touch there; [`KnitError::Pinched`] for a region that touches
    /// itself along an edge; [`KnitError::Unresolved`] for one thinner than the tolerances. The world may be changed
    /// after them and is to be given up.
    ///
    /// # Cost
    /// The arrangement of the bodies, a question per pair of their objects whose boxes meet; per region a copy of every
    /// body with a wall of it, and the join along its cuts; for a region inside another a point classified against it.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Frame, Line, Plane};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_operations::prelude::*;
    /// use pm_operations::{ProfileLoop, ProfileSegment};
    /// use pm_topology::{BodyKind, Direction, World};
    ///
    /// let named = |token, n: u32| Name::numbered(None, token, n);
    /// let triangle = |world: &mut World, corners: [Vec3; 3], normal: Vec3, n: u32| {
    ///     let segments = (0..3)
    ///         .map(|i| {
    ///             let d = corners[(i + 1) % 3] - corners[i];
    ///             ProfileSegment {
    ///                 curve: Curve::Line(Line::new(corners[i], d * (1.0 / d.length()))),
    ///                 t0: 0.0,
    ///                 t1: d.length(),
    ///                 direction: Direction::Along,
    ///                 name: named(Token::Line, 10 * n + i as u32),
    ///             }
    ///         })
    ///         .collect();
    ///     let frame = Frame::new(corners[0], normal, corners[1] - corners[0]).expect("not parallel");
    ///     let loops = [ProfileLoop { segments, corners: corners.to_vec() }];
    ///     world
    ///         .planar_sheet(Plane::new(frame), &loops, named(Token::Face, n), named(Token::Body, n))
    ///         .expect("the corners match")
    /// };
    /// // Three coordinate planes and a slanted one, all far larger than the tetrahedron of side 6 between them.
    /// let p = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
    /// let mut world = World::new();
    /// let sheets = [
    ///     triangle(&mut world, [p(-1.0, -1.0, 0.0), p(20.0, -1.0, 0.0), p(-1.0, 20.0, 0.0)], Vec3::Z, 1),
    ///     triangle(&mut world, [p(0.0, -1.0, -1.0), p(0.0, 20.0, -1.0), p(0.0, -1.0, 20.0)], Vec3::X, 2),
    ///     triangle(&mut world, [p(-1.0, 0.0, -1.0), p(-1.0, 0.0, 20.0), p(20.0, 0.0, -1.0)], Vec3::Y, 3),
    ///     triangle(&mut world, [p(8.0, -1.0, -1.0), p(-1.0, 8.0, -1.0), p(-1.0, -1.0, 8.0)], p(1.0, 1.0, 1.0), 4),
    /// ];
    /// let regions = world.enclosed_regions(&sheets, &[]).expect("four planes cross");
    /// assert_eq!(regions.len(), 1);
    /// let solid = world.body(regions[0].body);
    /// assert_eq!((solid.kind(), solid.faces().count(), solid.edges().count()), (BodyKind::Solid, 4, 6));
    /// assert_eq!(world.bodies().live(), 1);
    /// ```
    fn enclosed_regions(&mut self, sheets: &[BodyId], solids: &[BodyId]) -> Result<Vec<EnclosedRegion>, KnitError>;

    /// Takes `faces` off their Bodies, as sheets of their own: the inverse of [`OperationsWorld::knit`], which gives the
    /// Body back. Every Face keeps its Surface, its Loops and its name. An Edge between two Faces that come apart
    /// becomes two boundary Edges on the same Curve with the same ends, one for each Face, both with its name, and a
    /// Vertex between Faces that no longer hang together becomes one for each of them.
    ///
    /// | The Faces of one Body chosen | What becomes of them, and of the Body |
    /// |---|---|
    /// | some | a sheet per connected piece of them; the Body is a sheet of the others, further pieces of those are sheets of its name |
    /// | all of a solid, `together` | a sheet per Shell; the Body is gone |
    /// | all, not `together` | a sheet per Face; the Body is gone |
    /// | all of a sheet, `together`, or the only Face of a sheet | nothing comes apart: the Body stays as it is, with its name |
    ///
    /// # Parameters
    /// - `faces`: the Faces to take off, of solids or sheets.
    /// - `together`: whether chosen Faces that share an Edge stay one sheet; otherwise each is a sheet of its own.
    /// - `name`: the name of the sheets taken off a Body, from the name of the Body. All those of one Body get the same.
    ///
    /// # Returns
    /// The new sheets, by Body in the order of their IDs; empty where nothing comes apart, and the World is unchanged
    /// then.
    ///
    /// # Preconditions
    /// The Faces live in this World, each named once.
    ///
    /// # Cost
    /// For L Lanes of the Faces O(L log L), a new Edge per Edge that parts, and per Body
    /// O(Faces of the World + Lanes of the Body) to find the connected pieces.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Frame, Line, Plane};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_operations::prelude::*;
    /// use pm_operations::{ProfileLoop, ProfileSegment, SweepCell, SweepEnd};
    /// use pm_topology::{BodyId, BodyKind, Direction, FaceId, World};
    ///
    /// # let named = |token, n| Name::numbered(None, token, n);
    /// # let corners = [(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
    /// # let segments = (0..4)
    /// #     .map(|i| {
    /// #         let (a, b) = (corners[i], corners[(i + 1) % 4]);
    /// #         ProfileSegment {
    /// #             curve: Curve::Line(Line::new(a, (b - a) * 0.5)),
    /// #             t0: 0.0,
    /// #             t1: 2.0,
    /// #             direction: Direction::Along,
    /// #             name: named(Token::Line, i as u32 + 1),
    /// #         }
    /// #     })
    /// #     .collect();
    /// # let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"));
    /// # let square = [ProfileLoop { segments, corners: corners.to_vec() }];
    /// let mut world = World::new();
    /// // A cube of edge 2 from a square and an extrusion, its setup hidden here.
    /// # let sheet = world
    /// #     .planar_sheet(plane, &square, named(Token::Region, 1), named(Token::Body, 1))
    /// #     .expect("a valid profile");
    /// # let cube = world
    /// #     .extrude(sheet, Vec3::new(0.0, 0.0, 2.0), named(Token::Body, 2), |_, cell| match cell {
    /// #         SweepCell::Side(..) => Some(named(Token::Side, 1)),
    /// #         SweepCell::Cap(_, SweepEnd::Start) => Some(named(Token::Start, 1)),
    /// #         SweepCell::Cap(_, SweepEnd::End) => Some(named(Token::End, 1)),
    /// #         _ => None,
    /// #     })
    /// #     .expect("a height of 2");
    /// # world.remove_body(sheet);
    /// let faces: Vec<FaceId> = world.body(cube).faces().map(|f| f.id()).collect();
    ///
    /// // Every Face of the cube a sheet of its own, and knit again the cube.
    /// let sheets: Vec<BodyId> = world.unknit(&faces, false, Name::clone);
    /// assert_eq!(sheets.len(), 6);
    /// assert!(sheets.iter().all(|&s| world.body(s).faces().count() == 1));
    /// let again = world.knit(&sheets, true, None).expect("the Faces close").body;
    /// let again = world.body(again);
    /// assert_eq!((again.kind(), again.faces().count(), again.edges().count()), (BodyKind::Solid, 6, 12));
    /// ```
    fn unknit(&mut self, faces: &[FaceId], together: bool, name: impl Fn(&Name) -> Name) -> Vec<BodyId>;

    /// What [`OperationsWorld::knit`] of `sheets` with `tolerance` would meet in its first steps, without changing the
    /// world: the groups of the sheets that hang together through the boundary edges they share, directly or through
    /// others (the sheets it would join into one body, where it does not refuse them for lying apart), and the pairs
    /// of faces of different sheets that meet in the interior of one of them (the first of which it refuses as
    /// crossing). Two
    /// sheets share an edge where a boundary edge of one lies on a boundary edge of the other, by the table of the
    /// arrangement that knitting builds first, with the sheets loosened to the tolerance where one is given; nothing
    /// else is asked (whether more than two edges lie on one curve), so a group may still fail to knit.
    ///
    /// | The sheets | Groups | Crossings |
    /// |---|---|---|
    /// | one | that sheet | none |
    /// | all hang together | one, all of them | none |
    /// | one shares no boundary edge with another | a group of that sheet alone | none |
    /// | they only cross, touch or lie on each other in a face, or a boundary of one ends inside the other | apart: a group each | every two faces that do |
    /// | they share a boundary edge and also cross, touch or lie on each other in a face | one group | every two faces that do |
    ///
    /// # Parameters
    /// - `sheets`: the sheets, in an order the groups keep.
    /// - `tolerance`: the tolerance of the knit of its own, as for [`OperationsWorld::knit`]; none for the tolerances
    ///   of the sheets.
    ///
    /// # Returns
    /// The groups, each in the order of `sheets`, the groups by their first sheet in that order; and the crossings,
    /// each pair once.
    ///
    /// # Preconditions
    /// At least one body; every body is a sheet of this world, named once; a tolerance lies in (0,
    /// [`MAX_KNIT_TOLERANCE`]].
    ///
    /// # Errors
    /// The failures of the table of the arrangement, as for [`OperationsWorld::knit`]:
    /// [`KnitError::IntersectionFailed`], [`KnitError::ToleranceExceeded`], [`KnitError::BelowMinimumSize`]. The world
    /// is never changed.
    ///
    /// # Cost
    /// The table of the arrangement of the sheets, as the first step of [`OperationsWorld::knit`]: a question per
    /// pair of their objects whose boxes meet; nothing for a single sheet. With a tolerance, a copy of the world (O(1))
    /// loosened as the knit loosens it.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Frame, Line, Plane};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_operations::prelude::*;
    /// use pm_operations::{ProfileLoop, ProfileSegment};
    /// use pm_topology::{Direction, World};
    ///
    /// // Squares of side 10: one on the ground, one standing on its edge at x = 10, one on the ground far away.
    /// let named = |token, n: u32| Name::numbered(None, token, n);
    /// let square = |world: &mut World, corners: [Vec3; 4], normal: Vec3, n: u32| {
    ///     let segments = (0..4)
    ///         .map(|i| {
    ///             let d = corners[(i + 1) % 4] - corners[i];
    ///             ProfileSegment {
    ///                 curve: Curve::Line(Line::new(corners[i], d * (1.0 / d.length()))),
    ///                 t0: 0.0,
    ///                 t1: d.length(),
    ///                 direction: Direction::Along,
    ///                 name: named(Token::Line, 10 * n + i as u32),
    ///             }
    ///         })
    ///         .collect();
    ///     let frame = Frame::new(corners[0], normal, corners[1] - corners[0]).expect("not parallel");
    ///     let loops = [ProfileLoop { segments, corners: corners.to_vec() }];
    ///     world
    ///         .planar_sheet(Plane::new(frame), &loops, named(Token::Face, n), named(Token::Body, n))
    ///         .expect("the corners match")
    /// };
    /// let p = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
    /// let mut world = World::new();
    /// let away = [p(50.0, 0.0, 0.0), p(60.0, 0.0, 0.0), p(60.0, 10.0, 0.0), p(50.0, 10.0, 0.0)];
    /// let on_ground = [p(0.0, 0.0, 0.0), p(10.0, 0.0, 0.0), p(10.0, 10.0, 0.0), p(0.0, 10.0, 0.0)];
    /// let upright = [p(10.0, 0.0, 0.0), p(10.0, 0.0, 10.0), p(10.0, 10.0, 10.0), p(10.0, 10.0, 0.0)];
    /// let far = square(&mut world, away, Vec3::Z, 1);
    /// let floor = square(&mut world, on_ground, Vec3::Z, 2);
    /// let wall = square(&mut world, upright, Vec3::X, 3);
    ///
    /// let survey = world.knit_survey(&[far, floor, wall], None).expect("the table is built");
    /// assert_eq!(survey.groups, vec![vec![far], vec![floor, wall]]);
    /// assert!(survey.crossings.is_empty());
    /// ```
    fn knit_survey(&self, sheets: &[BodyId], tolerance: Option<f64>) -> Result<KnitSurvey, KnitError>;

    /// The skin of `faces` at `distance`: their offset along their normals as a new sheet, towards the side the faces
    /// face for a positive distance and behind them for a negative one. The offset keeps the topology and replaces
    /// the geometry: every face lies on the offset of its surface, every edge where the offsets of its faces meet,
    /// every vertex where its edges meet. The faces given stay as they are.
    ///
    /// | Edge | Its new curve |
    /// |---|---|
    /// | on the boundary of the faces given (one of them at it) | its image on the offset of the surface |
    /// | between two of the faces that are tangent along it (stored as smooth, or their normals differ by less than moves a point at the distance by the linear resolution) | its image, the same on both offsets |
    /// | sharp | the intersection of the two offsets: towards the convex side the faces grow up to it, towards the concave side they are cut at it |
    ///
    /// | Vertex | Its new point |
    /// |---|---|
    /// | all its faces have one normal there | its image, moved by the distance along that normal |
    /// | on the boundary of the faces given, where a sharp edge ends towards whose convex side they move | the end of the new edge in the plane across the old one there, and per face its image: between the two the face has a new edge in that plane |
    /// | the same towards the concave side | the end of the first of the two faces that ends there; a face that goes on has a new edge from there to its image, in the plane across the edge |
    /// | otherwise | the common point of its new edges: the two that meet most steeply give it, every other one has to run through it |
    ///
    /// So every point of the skin lies at the distance above a point of the faces, or over a sharp edge, where the
    /// offsets of its two faces go on until they meet, and the skin ends where the normals at the boundary end.
    ///
    /// An edge that has to run on beyond its old end to its new vertex runs on along its curve, the edge of an
    /// intersection past the end of its data along the intersection of the surfaces of its two faces. An edge at the
    /// boundary whose end the offset beyond the next edge has grown over is cut where the two meet.
    ///
    /// Beside those new edges the topology changes only where a face keeps no region on its offset:
    ///
    /// | The face | The offset |
    /// |---|---|
    /// | inside the faces given | the faces around it meet where their offsets do and close the gap |
    /// | at their boundary, turned inside out everywhere (a round of a radius of at most the distance), and tangent to the faces beside it, which lie on one side of it | that of the other faces alone: they end at the image of the edge they shared with it |
    /// | every face of a piece, or any other at the boundary | none: the skin fails |
    /// | every face given, turned inside out everywhere | nothing is left: the offset has no points but at the rims of the faces |
    ///
    /// # Parameters
    /// - `faces`: the faces, of one body or of several; edges between two of them stay edges between their images.
    /// - `distance`: the signed distance, in mm; at 0 every image is the object itself, and the sheets are a copy of
    ///   the faces.
    /// - `name`: the name of the new sheets and of each new face ([`SkinCell`]); edges and vertices get none.
    ///
    /// # Returns
    /// The new sheets with the image of every face, edge and vertex that has one ([`Skin`]): one per connected piece of
    /// the faces that keep a region (two faces are connected that share an edge), in the order of their first faces. A
    /// sheet is one connected piece, so faces that share no edge become sheets of their own, also where they share a
    /// vertex.
    ///
    /// # Preconditions
    /// At least one face, each named once; `distance` is finite.
    ///
    /// # Errors
    /// [`OffsetFacesError::NothingLeft`] where the distance reaches the centres of curvature of every face everywhere:
    /// the offset is empty. Otherwise, where it is not built, [`OffsetFacesError::Skin`] with
    /// [`SkinError::SurfaceEnds`] where the surface of a face has no offset at the distance over the face, or its
    /// offset folds over itself inside the new face (a round whose path of centres bends more tightly than its grown
    /// balls); [`SkinError::EdgeLost`] where the offsets of the faces of a sharp edge do not meet near it, or a curve
    /// ends before the new vertex of its edge; [`SkinError::VertexSplits`] where the new edges of a vertex do not meet
    /// in one point and no rule splits it into several; [`SkinError::OverlapsAtRim`] where an edge between two faces
    /// ends at the boundary, and their offsets cut into each other and end apart in a way no rule covers, as where both
    /// boundary edges lean back over it, or part and what lies over the edge meets the offset of a face again beside
    /// its end; [`SkinError::Collapses`] where an edge keeps no length or turns around; [`SkinError::LoopsPass`] where
    /// the loops of a new face cross. The world is unchanged then.
    ///
    /// # Cost
    /// Per face an offset of its surface (a fit for a surface without a closed form); per sharp edge an intersection
    /// of two surfaces; per vertex where normals differ a closest approach of two curves; O(objects) to build.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Plane, Surface};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::{Vec2, Vec3};
    /// use pm_operations::SkinCell;
    /// use pm_operations::prelude::*;
    /// use pm_topology::{Facing, World};
    ///
    /// // A square of 10 in the ground plane that faces up, as a sheet; its skin 3 above it.
    /// let name = |n: u32| Name::numbered(None, Token::Extrude, n);
    /// let ground = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"));
    /// let corners = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)].map(|(u, v)| Vec2::new(u, v));
    /// let mut world = World::new();
    /// let sheet = world
    ///     .surface_sheet(Surface::Plane(ground), &[corners.to_vec()], Facing::Outward, name(1), name(2))
    ///     .expect("corners apart");
    /// let face = world.body(sheet).faces().next().expect("a face").id();
    ///
    /// let skins = world
    ///     .offset_faces(&[face], 3.0, |cell| match cell {
    ///         SkinCell::Body => name(3),
    ///         SkinCell::Face(..) | SkinCell::Step(..) => name(4),
    ///     })
    ///     .expect("a plane has an offset everywhere");
    /// let moved = world.body(skins[0].body).faces().next().expect("a face");
    /// assert!(matches!(moved.surface(), Surface::Plane(_)));
    /// assert!(world.body(skins[0].body).vertices().all(|v| v.point().z == 3.0));
    /// ```
    fn offset_faces(
        &mut self,
        faces: &[FaceId],
        distance: f64,
        name: impl Fn(SkinCell<'_>) -> Name,
    ) -> Result<Vec<Skin>, OffsetFacesError>;

    /// The offset of the solid `body` by a distance per face: every face taken to its image (`image`, [`FaceImage`]: an
    /// offset along its normal, a place on another surface, or the identity for a face that stays where it is), as new
    /// solids. The result is the regularized raw image: the points the raw image winds around at least once. The raw
    /// image follows one rule: every face lies on its image, every edge between two faces is decided by the images of
    /// its places under the two faces (where they agree, its image; where they differ and the normals of the two image
    /// surfaces agree, a step with a step face; otherwise where the two images meet), and every vertex is its image
    /// where the images of it under all its faces agree, and otherwise where its edges meet. For an offset this is the
    /// rule of [`OperationsWorld::offset_faces`] with a distance per face. Where the raw image keeps the topology of
    /// the solid it is the skin of the solid. Where a face keeps no region beside its neighbours, the skin without it
    /// is the result only if it is what the faces leave as they move: the round over an edge that moves in by more than
    /// its radius leaves nothing behind, a boss whose top moves down past its foot leaves a pit. Wherever there is no
    /// such skin, the solid is taken by what it is made of: decomposed at its shells and at its features, the parts of
    /// the solid or of the space outside it that discs cut off (holes, pockets, bosses, a column standing in a ball):
    /// each disc on the surface of a face, bounded by a loop of it, and otherwise inside the solid for a protrusion,
    /// outside it for a depression; each piece with fewer faces than the solid. Each feature is closed by its own faces
    /// where they close it within the solid, each piece taken by the same rule (a piece every face of which stays is
    /// its own result), and the results united or subtracted, as the winding numbers add, by the boolean, which finds
    /// every edge between them anew (see the module `solid_offset`); solids that are not what the faces leave as they
    /// move are refused. Faces of the result that the operation brings side by side on one surface (a step in the plane
    /// of a wall, a face moved into the plane of its neighbour) are one face, merged as after a boolean
    /// ([`OperationsWorld::merge_faces_along`]), with `Merged` of their names; faces the solid given already kept side
    /// by side on one surface (across the edge of a Split Line) stay apart. The solid given stays as it is.
    ///
    /// # Parameters
    /// - `body`: the solid.
    /// - `image`: the image of each face of the solid.
    /// - `name`: the name of the new solids and of each new face ([`SkinCell`]); edges and vertices get none.
    ///
    /// # Returns
    /// The solids of the result, with the shells their faces make: one where the raw image keeps the topology, none
    /// where nothing is left (a ring thinner than twice the distance; every face vanishes, as the faces of a disc
    /// thinner than twice the distance; the raw image is turned inside out), several where it falls apart. A piece
    /// of a decomposition of which nothing is left is left out of the union or the difference.
    ///
    /// # Preconditions
    /// `body` is a solid; not every image is the identity; `name` gives the body a name it gives no face of `body`
    /// ([`SkinCell`]).
    ///
    /// # Errors
    /// [`SolidOffsetError::Skin`] with the failure of the skin of the solid where nothing else helps: those of
    /// [`OperationsWorld::offset_faces`], [`SkinError::Steps`] where the step face at a smooth edge between faces whose
    /// images part does not close, and [`SkinError::Crosses`] where the images of two faces apart cut each other;
    /// [`SolidOffsetError::Boolean`] where the boolean that combines the results of the pieces fails;
    /// [`SolidOffsetError::UnevenWall`] where the skin or the pieces give solids that are not the offset, with the face
    /// or the edge over which they are not. The world is unchanged then.
    ///
    /// # Cost
    /// That of [`OperationsWorld::offset_faces`] for all faces of the solid, where an edge between two faces that stay
    /// and a vertex among such faces cost no evaluation, and the check of the faces that changed for faces that cut
    /// them ([`pm_face_algorithms::FaceAlgorithmsBodyRef::crossing_faces_of`]), and per edge of the result at a face
    /// that moved whether its faces share their surface. Decomposed, only where the skin fails: per loop that bounds a
    /// disc away from its face with edges of one kind two copies of the solid and a boolean of the disc with the solid;
    /// per pair of discs of one decomposition whose boxes meet two booleans of the two; per feature a copy of the solid
    /// for B₀ and one for the feature, the patch of the caps of the feature and, where it closes, one boolean that
    /// tells whether what grew lies in the solid, the result of each piece and a boolean that combines it. Where a face
    /// keeps no region, and where the solid is decomposed, the result is proven: up to about a hundred questions per
    /// face of the solid and of the result, each how a point lies to the solid and to the faces beside it. On freeform
    /// faces, onto which every question projects its point, that can cost several times what the offset itself does.
    /// Where every face keeps a region, nothing is asked.
    ///
    /// # Examples
    /// ```
    /// use pm_analysis::prelude::*;
    /// use pm_face_algorithms::prelude::*;
    /// use pm_geometry::{Frame, Plane, Surface};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::{Vec2, Vec3};
    /// use pm_operations::prelude::*;
    /// use pm_operations::{FaceImage, SkinCell};
    /// use pm_oriented_geometry::prelude::*;
    /// use pm_topology::{BodyKind, Facing, World};
    ///
    /// // A plate of 10 × 10 × 3 whose faces move inwards by 1, all but the top, which stays: a plate of 8 × 8 × 2.
    /// let name = |n: u32| Name::numbered(None, Token::Hollow, n);
    /// let ground = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"));
    /// let corners = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)].map(|(u, v)| Vec2::new(u, v));
    /// let mut world = World::new();
    /// let sheet = world
    ///     .surface_sheet(Surface::Plane(ground), &[corners.to_vec()], Facing::Outward, name(1), name(2))
    ///     .expect("corners apart");
    /// let plate = world.thicken(sheet, 2.0, 1.0, |_| name(3)).expect("a flat sheet").body;
    /// let top = world.body(plate).faces().find(|f| f.normal(f.inner_point()).z > 0.5).expect("a top").id();
    ///
    /// let image = |face| if face == top { FaceImage::identity() } else { FaceImage::offset(-1.0) };
    /// let offset = world
    ///     .offset_solid(plate, image, |cell| match cell {
    ///         SkinCell::Body => name(4),
    ///         SkinCell::Face(..) | SkinCell::Step(..) => name(5),
    ///     })
    ///     .expect("a box has an offset");
    /// let inner = world.body(offset[0]);
    /// assert_eq!((inner.kind(), inner.faces().count()), (BodyKind::Solid, 6));
    /// let volume = inner.mass_properties(1e-9).expect("converges").volume;
    /// assert!((volume - 128.0).abs() < 1e-6);
    ///
    /// // Only the top moves, up by 2: a plate of 10 × 10 × 5, the sides grown to the new top.
    /// let image = |face| if face == top { FaceImage::offset(2.0) } else { FaceImage::identity() };
    /// let raised = world
    ///     .offset_solid(plate, image, |cell| match cell {
    ///         SkinCell::Body => name(6),
    ///         SkinCell::Face(..) | SkinCell::Step(..) => name(7),
    ///     })
    ///     .expect("a box has an offset");
    /// let volume = world.body(raised[0]).mass_properties(1e-9).expect("converges").volume;
    /// assert!((volume - 500.0).abs() < 1e-6);
    /// ```
    fn offset_solid(
        &mut self,
        body: BodyId,
        image: impl Fn(FaceId) -> FaceImage,
        name: impl Fn(SkinCell<'_>) -> Name,
    ) -> Result<Vec<BodyId>, SolidOffsetError>;

    /// The local operation on the solid `body` with its rounds and chamfers kept: the faces `chosen` taken to their
    /// images (`image`, [`FaceImage`]), every other face where it is, and every blend that touches what changes built
    /// again on the result. The solid is read as what it is made of: a face moves the piece it belongs to and no other.
    /// The end of a column that stands in a ball, moved past the top of the ball, takes the column away and leaves the
    /// ball whole; by [`OperationsWorld::offset_solid`], which moves the boundary as it is, it leaves a pit in the
    /// ball.
    ///
    /// A blend is no face with a shape of its own but the blend of the sharp edge between its two supports, as the
    /// solid records it ([`pm_topology::BlendKind`]): taken out are the blends one of whose supports is chosen, the
    /// blends chosen themselves (which get no image), and every blend that shares an edge with one of those; the sharp
    /// edges under them come back, the faces of that solid are taken to their images, and each blend is built again on
    /// the edges between the faces that descend from its supports by their names: those that hold the name of the
    /// support ([`pm_naming::Name::holds`]: a face merged with a face beside it holds the names of both) and no other
    /// name that held it before (a face merged from a piece of the support earlier), with its cross section and its
    /// name. The blends that one call built are built again together, with its corners, its policy of overflows and its
    /// order, and the calls in the order in which they were made ([`pm_topology::BlendCall`]); where the order of a
    /// call no longer closes, it is arranged anew. A blend that stands on another blend taken out is taken out before
    /// it, in layers; the edges of a chain of blends in the result are its one path, band after band, from an end of
    /// the chain. For a single Face clear of all the lower layers, the operation first rebuilds only the top layer. The
    /// sharp image must respect the neighbours exposed by its removal and the final solid must respect the original
    /// neighbours of each retained blend. A failed trial leaves the full group to be rebuilt. The operation of Move
    /// Face, Draft, Dome and the band of a Lip; the offset of a solid by distances from all of its boundary (Hollow) is
    /// [`OperationsWorld::offset_solid`], in which a round is offset like every face. The solid given stays as it is.
    ///
    /// What is taken out at this stage, and what fails the operation as in the way ([`RebuildError::InTheWay`]), is
    /// listed by the module of the local operation.
    /// For a parallel move of a pocket floor bounded by equal circular rounds and spherical corners, the recorded
    /// contacts can determine a cycle of planar walls even when a whole layer cannot be removed. The operation then
    /// rebuilds the cavity beyond its rim and trims the two sheets together. Covered bands and corners disappear.
    ///
    /// A blend whose face records no edge it was built for ([`pm_topology::BlendKind::Section`] without its
    /// [`pm_topology::BlendEdge`]) is a reading of that face, as the recognition of the blends of a body read from a
    /// file writes it ([`OperationsWorld::import_bodies`]), and binds nothing: nothing but the shape of the face says
    /// that it is to follow an edge. A face chosen that records one is taken as the face it is and gets its image. And
    /// where the operation fails with the readings of the solid, it reads as ordinary faces those the failure names
    /// (they cannot be taken out, the solid has no image under them, they are not built again), or every reading of
    /// the solid where the failure names none, and runs again: its result is then that of the solid without them. A
    /// blend built for an edge binds: the operation is refused rather than built against its old surface.
    ///
    /// # Parameters
    /// - `body`: the solid.
    /// - `chosen`: the faces of `body` the operation changes.
    /// - `image`: the image of a face chosen, asked once for each that is no blend built for an edge.
    /// - `name`: the name of the new solids and of each new face ([`SkinCell`]); a blend built again is named as the
    ///   image of its face ([`SkinCell::Face`] with the name of the blend). Edges and vertices get none.
    ///
    /// # Returns
    /// The solids of the result, as [`OperationsWorld::offset_solid`] gives them, with the blends built again.
    ///
    /// # Preconditions
    /// `body` is a solid; `chosen` is not empty and holds faces of `body`; the image of a face chosen that is no blend
    /// built for an edge is not the identity; `name` gives the body a name it gives no face of `body` ([`SkinCell`]).
    ///
    /// # Errors
    /// [`LocalOperationError::OnlyBlends`] where every face chosen is a blend built for an edge: nothing would change.
    /// [`LocalOperationError::Offset`] with the errors of [`OperationsWorld::offset_solid`] on the solid without the
    /// blends taken out; [`LocalOperationError::OffsetUnderBlends`] where such an error names an object that exists
    /// only once blends are taken out (the sharp edge under a blend), with the blends of `body` it lies under.
    /// [`LocalOperationError::Rebuild`] where a blend cannot be taken out at this stage, the path of
    /// its chain by the names of its supports is not unique, or blends stand on each other in a ring, where the supports of a blend share no edge in the
    /// result, or where the blend fails on its edges there. Where the operation ran again without readings and has no
    /// result either, the error is the first: that of the solid with every blend as it records it. The world is
    /// unchanged then.
    ///
    /// # Cost
    /// That of [`OperationsWorld::offset_solid`], and where blends are touched: per blend taken out its lanes and three
    /// intersections ([`OperationsWorld::blend`] takes one round out by the same means), the search of the edges of
    /// each result for the names of the supports (O(edges)), one blend of those edges per layer, and a copy of each
    /// result from the working copy of the world. A trial confined to the top layer can add one such pass
    /// for that layer. Reordering a mixed round can add one blend per result and keeps a copy of the sharp
    /// image until the layers close. All of it once more per time the operation fails at readings: at
    /// most once per reading of the solid and once without any. An independently recovered pocket adds a blend
    /// of the cavity, the extension of the rim and one Boolean arrangement.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::PI;
    /// use std::sync::Arc;
    ///
    /// use pm_analysis::prelude::*;
    /// use pm_face_algorithms::prelude::*;
    /// use pm_geometry::{BlendSection, Curve, Frame, Law, Line, Plane};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_operations::prelude::*;
    /// use pm_operations::{
    ///     BlendCell, BlendChainSpec, BlendOptions, FaceImage, LocalOperationError, ProfileLoop, ProfileSegment,
    ///     SectionCourses, SkinCell, SweepCell, SweepEnd,
    /// };
    /// use pm_oriented_geometry::prelude::*;
    /// use pm_topology::{BlendKind, Direction, World};
    ///
    /// # fn named(token: Token, n: u32) -> Name {
    /// #     Name::numbered(None, token, n)
    /// # }
    /// # let corners = [Vec3::ZERO, Vec3::new(10.0, 0.0, 0.0), Vec3::new(10.0, 10.0, 0.0), Vec3::new(0.0, 10.0, 0.0)];
    /// # let segments = (0..4).map(|i| {
    /// #     let (a, b) = (corners[i], corners[(i + 1) % 4]);
    /// #     ProfileSegment {
    /// #         curve: Curve::Line(Line::new(a, (b - a) * 0.1)),
    /// #         t0: 0.0,
    /// #         t1: 10.0,
    /// #         direction: Direction::Along,
    /// #         name: named(Token::Line, i as u32 + 1),
    /// #     }
    /// # }).collect();
    /// # let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// # let square = [ProfileLoop { segments, corners: corners.to_vec() }];
    /// let mut world = World::new();
    /// // A cube of edge 10 from a square and an extrusion, its setup hidden here.
    /// # let sheet = world
    /// #     .planar_sheet(Plane::new(frame), &square, named(Token::Region, 1), named(Token::Body, 1))
    /// #     .expect("a valid profile");
    /// # let extrude = named(Token::Extrude, 1);
    /// # let body = world
    /// #     .extrude(sheet, Vec3::Z * 10.0, named(Token::Body, 1), |w, cell| {
    /// #         let created = |role, sources| Some(Name::created(extrude.clone(), role, sources));
    /// #         match cell {
    /// #             SweepCell::Side(e, _) => created(Token::Side, vec![w.edge(e).name().cloned().expect("named")]),
    /// #             SweepCell::Cap(_, SweepEnd::Start) => created(Token::Start, vec![]),
    /// #             SweepCell::Cap(_, SweepEnd::End) => created(Token::End, vec![]),
    /// #             SweepCell::Rail(..) | SweepCell::EdgeCopy(..) | SweepCell::VertexCopy(..) => None,
    /// #         }
    /// #     })
    /// #     .expect("a solid");
    /// # world.remove_body(sheet);
    /// # let edges: Vec<_> = world.edges().iter().map(|(e, _)| e).collect();
    /// # for e in edges {
    /// #     let faces: Vec<Name> = world.edge(e).lanes().map(|l| l.face().name().clone()).collect();
    /// #     world.edge_mut(e).set_name(Name::edge(faces));
    /// # }
    /// // One edge of its top, rounded with radius 2.
    /// let top = world.body(body).faces().find(|f| f.normal(f.inner_point()).z > 0.5).expect("a top").id();
    /// let edge = world.face(top).edges().next().expect("the top has edges").id();
    /// let chain = BlendChainSpec {
    ///     edges: vec![edge],
    ///     section: Arc::new(BlendSection::circular(Law::Constant(2.0))),
    ///     skip_unblendable: false,
    ///     courses: SectionCourses::default(),
    /// };
    /// let fillet = named(Token::Fillet, 1);
    /// let round = world
    ///     .blend(body, &[chain], BlendOptions::default(), |w, cell| match cell {
    ///         BlendCell::Blend(e) => Some(Name::created(fillet.clone(), Token::Blend, vec![w.edge_name(e)?])),
    ///         BlendCell::Corner(_) | BlendCell::End(..) => None,
    ///     })
    ///     .expect("a radius of 2 fits a cube of 10")
    ///     .faces[0];
    ///
    /// // The top moved up by 3: the round follows it with its radius, the cube is 13 high less the round. The blend gave
    /// // the top a new face.
    /// let top = world.body(body).faces().find(|f| f.blend().is_none() && f.normal(f.inner_point()).z > 0.5);
    /// let top = top.expect("the top").id();
    /// let up = |_| FaceImage::offset(3.0);
    /// let keep = |cell: SkinCell<'_>| match cell {
    ///     SkinCell::Body => named(Token::Body, 1),
    ///     SkinCell::Face(_, source) => source.clone(),
    ///     SkinCell::Step(..) => named(Token::Side, 1),
    /// };
    /// let moved = world.local_operation(body, &[top], up, keep).expect("the round is built again");
    /// let result = world.body(moved[0]);
    /// let volume = result.mass_properties(1e-9).expect("converges").volume;
    /// assert!((volume - (1300.0 - (4.0 - PI) * 10.0)).abs() < 1e-6);
    /// let again = result.faces().find(|f| f.name() == world.face(round).name()).expect("the round, by its name");
    /// assert!(matches!(again.blend(), Some(BlendKind::Section(..))));
    ///
    /// // The round alone has no shape of its own to move.
    /// assert_eq!(world.local_operation(body, &[round], up, keep), Err(LocalOperationError::OnlyBlends));
    /// ```
    fn local_operation(
        &mut self,
        body: BodyId,
        chosen: &[FaceId],
        image: impl Fn(FaceId) -> FaceImage,
        name: impl Fn(SkinCell<'_>) -> Name,
    ) -> Result<Vec<BodyId>, LocalOperationError>;

    /// Drafts the faces `faces` of the solid `body` about the neutral plane of `draft`: each is replaced by its drafted
    /// surface, the ruled surface through the curve in which its rulings meet the plane whose rulings make the draft
    /// angle with the pull and lean into the material along it, each point carried along its ruling onto it
    /// ([`GeometricAlgorithmsSurface::drafted`](pm_geometric_algorithms::GeometricAlgorithmsSurface::drafted), the side
    /// out of the material from the facing of the face, the decisions with the linear resolution). Every other face
    /// stays where it is. The local operation ([`OperationsWorld::local_operation`]) with those images decides every
    /// edge and vertex: an edge on the neutral plane stays, the faces around the drafted ones grow or shrink to meet
    /// them, a face that the drafted ones close over vanishes, and a round or a chamfer on a drafted face is taken out
    /// and built again. A face of `faces` that is a blend built for an edge has no drafted surface of its own: it is
    /// taken out and built again as well. One that records a reading of its shape is drafted as the face it is
    /// ([`OperationsWorld::local_operation`]).
    ///
    /// # Parameters
    /// - `body`: the solid.
    /// - `faces`: the faces to draft, of `body`.
    /// - `draft`: the neutral plane, the pull and the draft angle.
    /// - `name`: the names of the new bodies, faces and step faces, as for [`OperationsWorld::offset_solid`].
    ///
    /// # Returns
    /// The new solids, as [`OperationsWorld::offset_solid`] gives them; `body` stays.
    ///
    /// # Preconditions
    /// `body` is a solid of this world; every face of `faces` is one of its faces; `name` gives the body a name it
    /// gives no face of `body` ([`SkinCell`]).
    ///
    /// # Errors
    /// [`DraftError::NoNeutralCurve`] and [`DraftError::NotDraftable`] with the first face whose surface has no drafted
    /// surface, before anything changes; [`DraftError::Offset`] with the error of the local operation (among them
    /// [`LocalOperationError::OnlyBlends`] where every face of `faces` is a blend). The world is unchanged then.
    ///
    /// # Cost
    /// Per face its drafted surface, then that of [`OperationsWorld::offset_solid`], in which the plan proves each
    /// drafted surface regular over what its face needs.
    ///
    /// # Examples
    /// ```
    /// use pm_analysis::prelude::*;
    /// use pm_face_algorithms::prelude::*;
    /// use pm_geometric_algorithms::Draft;
    /// use pm_geometry::{Frame, Plane, Surface};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::{Vec2, Vec3};
    /// use pm_operations::SkinCell;
    /// use pm_operations::prelude::*;
    /// use pm_oriented_geometry::prelude::*;
    /// use pm_topology::{Facing, World};
    ///
    /// // A plate of 10 × 10 × 3 standing on z = 0, its four sides drafted by 5° about the ground with the pull up: a
    /// // frustum whose top is 10 − 2 · 3 · tan 5° wide.
    /// let name = |n: u32| Name::numbered(None, Token::Draft, n);
    /// let ground = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"));
    /// let corners = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)].map(|(u, v)| Vec2::new(u, v));
    /// let mut world = World::new();
    /// let sheet = world
    ///     .surface_sheet(Surface::Plane(ground), &[corners.to_vec()], Facing::Outward, name(1), name(2))
    ///     .expect("corners apart");
    /// let plate = world.thicken(sheet, 3.0, 0.0, |_| name(3)).expect("a flat sheet").body;
    /// let sides: Vec<_> =
    ///     world.body(plate).faces().filter(|f| f.normal(f.inner_point()).z.abs() < 0.5).map(|f| f.id()).collect();
    /// let draft = Draft::new(Vec3::ZERO, Vec3::Z, 5f64.to_radians());
    /// // The solid is named apart from its faces.
    /// let named = |cell: SkinCell<'_>| match cell {
    ///     SkinCell::Body => name(4),
    ///     SkinCell::Face(..) | SkinCell::Step(..) => name(5),
    /// };
    /// let drafted = world.draft_faces(plate, &sides, &draft, named).expect("a frustum");
    /// let (a, b) = (10.0, 10.0 - 6.0 * 5f64.to_radians().tan());
    /// let volume = world.body(drafted[0]).mass_properties(1e-9).expect("converges").volume;
    /// assert!((volume - (a * a + a * b + b * b)).abs() < 1e-6);
    /// ```
    fn draft_faces(
        &mut self,
        body: BodyId,
        faces: &[FaceId],
        draft: &Draft,
        name: impl Fn(SkinCell<'_>) -> Name,
    ) -> Result<Vec<BodyId>, DraftError>;

    /// Moves the faces `faces` of the solid `body` by the similarity `motion` and offsets them by `distance`: each is
    /// replaced by the image of its surface under `motion`, taken as a set
    /// ([`Surface::set_image`](pm_geometry::Surface::set_image) about the inner point of the face), at `distance`
    /// along the normal of the image. Every other face stays where it is. A face moves by what `motion` does to its
    /// surface: where the image moves no point of the box of the face by more than the linear resolution (a shift in a
    /// plane, a turn of a cylinder about its axis), the face stays on its surface, offset by `distance` alone. The
    /// local operation ([`OperationsWorld::local_operation`]) with those images decides every edge and vertex: the
    /// faces around the moved ones grow or shrink to meet them, a face that the moved ones close over vanishes, and a
    /// round or a chamfer on a moved face is taken out and built again. A face of `faces` that is a blend built for an
    /// edge has no image of its own: it is taken out and built again as well. One that records a reading of its shape
    /// moves as the face it is ([`OperationsWorld::local_operation`]).
    ///
    /// # Parameters
    /// - `body`: the solid.
    /// - `faces`: the faces to move, of `body`.
    /// - `motion`: the similarity, no reflection.
    /// - `distance`: how far each face is offset, in mm, positive out of the material.
    /// - `name`: the names of the new bodies, faces and step faces, as for [`OperationsWorld::offset_solid`].
    ///
    /// # Returns
    /// The new solids, as [`OperationsWorld::offset_solid`] gives them; `body` stays. None where no face of `faces`
    /// moves and none is a blend built for an edge: nothing changes.
    ///
    /// # Preconditions
    /// `body` is a solid of this world; every face of `faces` is one of its faces; `motion` is no reflection;
    /// `distance` is finite; `name` gives the body a name it gives no face of `body` ([`SkinCell`]).
    ///
    /// # Errors
    /// [`MoveFacesError::NoImage`] with the first face whose surface has no image, before anything changes;
    /// [`MoveFacesError::Offset`] with the error of the local operation (among them
    /// [`LocalOperationError::OnlyBlends`] where every face of `faces` is a blend). The world is unchanged then.
    ///
    /// # Cost
    /// Per Face its image, O(1) for an analytic Surface, then that of [`OperationsWorld::local_operation`].
    /// A growing straight end can require a copy of the solid, an extrusion, a union and a merge.
    /// A turning partition can require a copy of the solid, a patch, four plane cuts, a subtraction
    /// and a union. Both constructions use a scratch World and check for crossing Faces.
    ///
    /// # Examples
    /// ```
    /// use pm_analysis::prelude::*;
    /// use pm_face_algorithms::prelude::*;
    /// use pm_geometry::{Frame, Plane, Surface};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::{Transform, Vec2, Vec3};
    /// use pm_operations::SkinCell;
    /// use pm_operations::prelude::*;
    /// use pm_oriented_geometry::prelude::*;
    /// use pm_topology::{Facing, World};
    ///
    /// // A plate of 10 × 10 × 3 standing on z = 0.
    /// let name = |n: u32| Name::numbered(None, Token::MoveFace, n);
    /// let ground = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"));
    /// let corners = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)].map(|(u, v)| Vec2::new(u, v));
    /// let mut world = World::new();
    /// let sheet = world
    ///     .surface_sheet(Surface::Plane(ground), &[corners.to_vec()], Facing::Outward, name(1), name(2))
    ///     .expect("corners apart");
    /// let plate = world.thicken(sheet, 3.0, 0.0, |_| name(3)).expect("a flat sheet").body;
    /// let top = world.body(plate).faces().find(|f| f.normal(f.inner_point()).z > 0.5).expect("a top").id();
    /// // The solid is named apart from its faces.
    /// let named = |cell: SkinCell<'_>| match cell {
    ///     SkinCell::Body => name(4),
    ///     SkinCell::Face(..) | SkinCell::Step(..) => name(5),
    /// };
    /// // Shifted in its plane the top stays where it is: nothing changes.
    /// let slide = Transform::from_translation(Vec3::new(4.0, -2.0, 0.0));
    /// assert_eq!(world.move_faces(plate, &[top], &slide, 0.0, named), Ok(None));
    /// // Shifted askew it moves by the part along its normal: the plate is 5 high.
    /// let lift = Transform::from_translation(Vec3::new(4.0, -2.0, 2.0));
    /// let moved = world.move_faces(plate, &[top], &lift, 0.0, named).expect("a plate").expect("it moves");
    /// let volume = world.body(moved[0]).mass_properties(1e-9).expect("converges").volume;
    /// assert!((volume - 500.0).abs() < 1e-6);
    /// ```
    fn move_faces(
        &mut self,
        body: BodyId,
        faces: &[FaceId],
        motion: &Transform,
        distance: f64,
        name: impl Fn(SkinCell<'_>) -> Name,
    ) -> Result<Option<Vec<BodyId>>, MoveFacesError>;

    /// The solid `outer` without the solid `inner`, where `inner` lies in it and their boundaries meet only where a face
    /// of `inner` lies in the interior of one of `outer`, on its surface with its facing: built from the faces of both,
    /// without cutting any. The special case of [`OperationsWorld::boolean`] with [`BoolOp::Subtract`] in which nothing
    /// is cut, proven from the faces before anything changes, e.g. the walls of a solid hollowed by its offset
    /// ([`OperationsWorld::offset_solid`]).
    ///
    /// `outer` keeps its ID, its name, its faces and theirs; a face with one of `inner` on it is made anew around it,
    /// under its name. The faces of `inner` are turned around and keep their names; `inner` is gone. Nothing is created
    /// and nothing needs a name.
    ///
    /// # Parameters
    /// - `outer`: the solid that stays.
    /// - `inner`: the solid taken from it.
    ///
    /// # Returns
    /// True where this is the case and `outer` is the difference. False otherwise, the world unchanged: where a solid
    /// has several shells; where faces on one surface share a place other than as said (two of them side by side, a
    /// face of `inner` with several loops, or reaching the boundary of that of `outer`); where other faces meet; and
    /// where that is not proven. The boolean then gives the difference.
    ///
    /// # Preconditions
    /// `outer` and `inner` are different solids of this world, each with a closed boundary that does not run through
    /// itself.
    ///
    /// # Cost
    /// An intersection per pair of a face of `outer` and one of `inner` whose boxes meet, up to the first that meet, and
    /// O(objects of both) plus O(faces of the world).
    ///
    /// # Examples
    /// ```
    /// use pm_analysis::prelude::*;
    /// use pm_face_algorithms::prelude::*;
    /// use pm_geometry::{Frame, Plane, Surface};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::{Vec2, Vec3};
    /// use pm_operations::prelude::*;
    /// use pm_operations::{FaceImage, SkinCell};
    /// use pm_oriented_geometry::prelude::*;
    /// use pm_topology::{Facing, World};
    ///
    /// // A plate of 10 × 10 × 3, open at its top, and its offset inwards by 1: a tray.
    /// let name = |n: u32| Name::numbered(None, Token::Hollow, n);
    /// let ground = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"));
    /// let corners = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)].map(|(u, v)| Vec2::new(u, v));
    /// let mut world = World::new();
    /// let sheet = world
    ///     .surface_sheet(Surface::Plane(ground), &[corners.to_vec()], Facing::Outward, name(1), name(2))
    ///     .expect("corners apart");
    /// let plate = world.thicken(sheet, 2.0, 1.0, |_| name(3)).expect("a flat sheet").body;
    /// let top = world.body(plate).faces().find(|f| f.normal(f.inner_point()).z > 0.5).expect("a top").id();
    /// let image = |face| if face == top { FaceImage::identity() } else { FaceImage::offset(-1.0) };
    /// let offset = world
    ///     .offset_solid(plate, image, |cell| match cell {
    ///         SkinCell::Body => name(4),
    ///         SkinCell::Face(..) | SkinCell::Step(..) => name(5),
    ///     })
    ///     .expect("a box has an offset");
    ///
    /// assert!(world.subtract_nested(plate, offset[0]));
    /// let volume = world.body(plate).mass_properties(1e-9).expect("converges").volume;
    /// assert!((volume - (300.0 - 128.0)).abs() < 1e-6);
    /// assert_eq!(world.body(plate).faces().count(), 11);
    /// ```
    fn subtract_nested(&mut self, outer: BodyId, inner: BodyId) -> bool;

    /// Thickens the sheet `sheet`: the solid between two skins of it ([`OperationsWorld::offset_faces`]), the one in
    /// front of its faces by `front` and the one behind them by `behind` (a skin at 0 is the sheet itself), closed by
    /// a side face per boundary edge: the ruled surface the normal of the face sweeps along the edge. The solid takes
    /// the place of the sheet and has its name.
    ///
    /// | Of the sheet | What becomes of it |
    /// |---|---|
    /// | a face | two faces, one per skin; the one behind faces the other way. For a skin at 0 it is the face of the sheet itself, under its name |
    /// | a boundary edge | a side face between its two images |
    /// | a vertex of the boundary | an edge between its two images: the line between them, which has to lie on both side faces beside it |
    /// | a vertex of the boundary where an edge between two faces ends that part on the side of a skin | the wall over that edge, out to where the two skins meet, ends in the plane across it: in a face of its own there, or in the side over a boundary edge that lies in that plane |
    /// | an edge or a vertex inside | nothing of its own: both skins have it |
    ///
    /// So every point of the wall lies on a normal of the sheet, or over a sharp edge between the normals of its two
    /// faces.
    ///
    /// Where planar walls meet smoothly through circular rounds of a common radius, the skin towards the
    /// centres can reduce a boundary arc to a Point. The arc closes with a sector. At greater thickness the
    /// surviving planar sheet supplies the rest of the wall, with sharp Edges between the planes.
    ///
    /// The side face is in general a fit of the ruled surface. Special cases, each taken only where its boundary lies
    /// on it and it meets the ruled surface where that is measured: the plane (a line on a flat face, a circle or a
    /// ruling of a cylinder), the cylinder or the cone about the axis of a circle whose normal turns with it, and the
    /// extrusion of the edge along a normal that stays the same along it. Side faces that lie beside each other on
    /// one surface stay apart; [`OperationsWorld::merge_faces_along`] along the edges of the result merges them.
    ///
    /// # Parameters
    /// - `sheet`: the sheet.
    /// - `front`: the thickness in front of its faces, on the side they face, in mm.
    /// - `behind`: the thickness behind them, in mm.
    /// - `name`: the names of the new faces ([`ThickenCell`]); edges and vertices get none.
    ///
    /// # Returns
    /// The solid, and the new edges between the images of the vertices of the boundary ([`Thickened`]).
    ///
    /// # Preconditions
    /// `sheet` is a sheet; `front` and `behind` are finite and not negative, and not both zero.
    ///
    /// # Errors
    /// [`ThickenError::FacesPart`] with the edge, the place and the angle where the offsets of two faces have no edge
    /// between them; [`ThickenError::Skin`] where a skin fails otherwise, also with [`SkinError::VertexSplits`] where
    /// the wall over an edge ends in a face of its own, or free beside a side that leans, at a vertex of the boundary
    /// beside a second skin, with [`SkinError::OverlapsAtRim`] also where the normal of a face at a vertex of the
    /// boundary leaves the wall over the face beside it, or [`SkinError::Crosses`] when Faces with no shared Edge or
    /// Vertex meet along a Curve, or when the two sides at a Vertex of the boundary lie on each other there.
    /// [`ThickenError::SidesDoNotClose`] where an edge between the images of a vertex of the boundary does not lie on a
    /// side face beside it; [`ThickenError::SideFails`] where a side face cannot be built. The world is unchanged then.
    ///
    /// # Cost
    /// That of the skins and the [`pm_face_algorithms::FaceAlgorithmsBodyRef::crossing_faces`] check on
    /// the complete boundary. Per boundary edge the curves of its boundary on a side surface, and a fit of a surface
    /// where no special case holds. Building the sheet of centres takes O(n log n) time and O(n) storage for
    /// n Lanes, followed by a regular sheet offset for any remaining thickness.
    ///
    /// # Examples
    /// ```
    /// use pm_analysis::prelude::*;
    /// use pm_geometry::{Frame, Plane, Surface};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::{Vec2, Vec3};
    /// use pm_operations::prelude::*;
    /// use pm_topology::{BodyKind, Facing, World};
    ///
    /// // A square of 10 in the ground plane that faces up, thickened by 2 upwards and by 1 downwards: a plate of
    /// // 10 by 10 by 3.
    /// let name = |n: u32| Name::numbered(None, Token::Extrude, n);
    /// let ground = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"));
    /// let corners = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)].map(|(u, v)| Vec2::new(u, v));
    /// let mut world = World::new();
    /// let sheet = world
    ///     .surface_sheet(Surface::Plane(ground), &[corners.to_vec()], Facing::Outward, name(1), name(2))
    ///     .expect("corners apart");
    ///
    /// let plate = world.thicken(sheet, 2.0, 1.0, |_| name(3)).expect("a flat sheet");
    /// let solid = world.body(plate.body);
    /// assert_eq!(solid.kind(), BodyKind::Solid);
    /// assert_eq!(solid.faces().count(), 6);
    /// let volume = solid.mass_properties(1e-9).expect("converges").volume;
    /// assert!((volume - 300.0).abs() < 1e-6);
    /// ```
    fn thicken(
        &mut self,
        sheet: BodyId,
        front: f64,
        behind: f64,
        name: impl Fn(ThickenCell<'_>) -> Name,
    ) -> Result<Thickened, ThickenError>;

    /// Extends a sheet at the boundary edges `edges`: each moves outward across the surface of its face by
    /// `distance`, and its face grows up to it. No face is created, since every surface is defined on its whole
    /// natural range.
    ///
    /// What moves is the boundary of the sheet. The distance is measured across the Surface along the geodesics
    /// that leave the chosen Edge perpendicularly. The two incident Edges determine each new Vertex.
    ///
    /// | What joins a chosen edge at an end | How it grows | The new vertex |
    /// |---|---|---|
    /// | an edge between two faces of the sheet | by the distance along its curve, whether one of its faces grows or both | its new end |
    /// | a boundary edge that is not chosen, at an angle | along its curve until it lies at the distance from the chosen edge | its new end |
    /// | a free boundary whose data end at the Vertex | a new path with the same geodesic curvature | its new end |
    /// | a chosen boundary edge of the same face, at an angle | not at all: both move | the point at the distance from both |
    /// | a chosen boundary edge that continues it smoothly | not at all: both move | the end of the geodesic that leaves the old vertex perpendicularly |
    /// | an edge that continues it smoothly and is not chosen | not at all | the end of that geodesic, which is a new edge; the old vertex stays |
    /// | nothing: a ring edge | | none; the new ring closes |
    ///
    /// Beyond an end of a chosen edge the distance is measured from the path that continues the edge with its
    /// direction and geodesic curvature there, so a line goes on straight and a circle as that circle. A chosen edge
    /// moves as a whole, between the places its two new vertices lie opposite, at the distance each has from it: the
    /// distance given, except at an edge between two faces, which grows by that distance along itself.
    ///
    /// An edge between two faces stays their common edge: its new part lies between both where both grow, and is a
    /// boundary edge of the one that grows otherwise, to which the other is joined when it is extended later, as far
    /// as both reach. Two faces extended in one call or one after the other by one distance give the same sheet.
    ///
    /// An Edge grows along its Curve within its domain. For a shared line, circle or ellipse whose new endpoint
    /// leaves either Surface, the new Edge follows their transverse intersection from the original Vertex.
    /// The curve of an edge between two faces whose data end before the new end
    /// (the curve of an intersection) is joined with more of the intersection of the surfaces of its faces, traced on
    /// from the end of the data ([`pm_face_algorithms::FaceAlgorithmsEdgeRef::extended_beyond`]); the edge, its new
    /// part and a boundary that already lies on that curve then all take the joined curve, so that they are pieces of
    /// one curve. If an unselected free boundary runs out of data at its Vertex, a new Edge continues it on
    /// the Face with the geodesic curvature at that end. The free boundary and its Vertex stay in place.
    ///
    /// The surfaces grow before the curves on them. A face whose surface has data over a window only (a blend
    /// surface) gets the same surface with more of its data from its definition, as far as the growth needs them
    /// ([`pm_geometric_algorithms::GeometricAlgorithmsSurface::with_more_data`]), and a face one of whose edges got
    /// its curve on more of the surface than the face had gets the surface with those data
    /// ([`pm_geometric_algorithms::GeometricAlgorithmsSurface::with_data_over`]).
    ///
    /// A moved edge is a new edge with the name of the chosen one, and so is a boundary edge that grew; a moved vertex
    /// has the name of the old one. The new edges at vertices that stay, and their ends, are unnamed, so the feature
    /// names them at its end.
    ///
    /// # Parameters
    /// - `edges`: the boundary edges to move, of any sheets, each once.
    /// - `distance`: how far they move, in mm, measured along the surface.
    ///
    /// # Returns
    /// The edges that took the place of `edges`, in their order, and every edge of the new boundaries
    /// ([`Extended`]). The operation merges nothing: an edge between two faces and its new part are two edges on one
    /// curve, which [`OperationsWorld::merge_faces_along`] joins where both faces lie at both.
    ///
    /// # Preconditions
    /// The edges live in this world, each named once; `distance` > 0 and finite.
    ///
    /// # Errors
    /// [`ExtendError::NotBoundary`] for an edge that has not exactly one face; [`ExtendError::EdgeEnds`] where an edge
    /// would have to grow beyond the end of its curve and nothing continues it there (a geometric limit,
    /// or an intersection that ends before); [`ExtendError::SurfaceEnds`] where the surface of a face ends
    /// before the distance, including a pole, a fold inside the new boundary or a missing blend cross section
    /// ([`pm_analysis::AnalysisWorld::fold_check_faces`] checks the interior for folds).
    /// [`ExtendError::SidesDoNotMeet`] where what joins a moved edge does not reach the distance from it or leaves the
    /// surface of the face by more than [`pm_numerics::MAX_LOCAL_TOL`], or two sides meet before the distance;
    /// [`ExtendError::CrossesItself`] where the new boundary of a face would cover a place of its surface twice: a
    /// moved edge would run back on itself or more than once around its closed curve, a face would reach once around
    /// a periodic surface, or a face that grew does not pass the check of its geometry
    /// ([`pm_analysis::AnalysisWorld::check_faces`]); [`ExtendError::NotConverged`] where the curve of a moved edge
    /// cannot be fitted. The world is unchanged after an error.
    ///
    /// # Cost
    /// The check of the geometry of every face that grew, a few evaluations per span of its edges.
    /// Per chosen edge its moved curve ([`pm_geometric_algorithms::Offsets::curve`]: a geodesic per place measured,
    /// and a fit where the curve has no closed form) and per end of it a few steps of Newton with a geodesic each;
    /// per edge between two faces whose data end, the tracing of its intersection up to the new end, once;
    /// O(lanes of the loops) for the new boundaries.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::FRAC_PI_2;
    ///
    /// use pm_analysis::prelude::*;
    /// use pm_geometry::{Cylinder, Frame, Surface};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::{Vec2, Vec3};
    /// use pm_operations::prelude::*;
    /// use pm_topology::{EdgeId, Facing, World};
    ///
    /// // A quarter of a cylinder of radius 20, 30 high: the face over a rectangle of its parameter plane.
    /// let named = |token, n| Name::numbered(None, token, n);
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let corners = [(0.0, 0.0), (FRAC_PI_2, 0.0), (FRAC_PI_2, 30.0), (0.0, 30.0)].map(|(u, v)| Vec2::new(u, v));
    /// let mut world = World::new();
    /// let cylinder = Surface::Cylinder(Cylinder::new(frame, 20.0));
    /// let sheet = world
    ///     .surface_sheet(cylinder, &[corners.to_vec()], Facing::Outward, named(Token::Face, 1), named(Token::Body, 1))
    ///     .expect("corners apart");
    ///
    /// // Its upper edge, the arc at the height 30, moved by 10 along the cylinder: the face is 40 high.
    /// let top: EdgeId = world
    ///     .body(sheet)
    ///     .edges()
    ///     .find(|e| e.vertices().all(|v| (v.point().z - 30.0).abs() < 1e-9))
    ///     .map(|e| e.id())
    ///     .expect("the arc at the top");
    /// world.extend_edges(&[top], 10.0).expect("the cylinder goes on");
    /// let area = world.body(sheet).area(1e-9).expect("converges");
    /// assert!((area - 20.0 * FRAC_PI_2 * 40.0).abs() < 1e-6);
    /// ```
    fn extend_edges(&mut self, edges: &[EdgeId], distance: f64) -> Result<Extended, ExtendError>;

    /// Extends sheets by a new face beside each of the boundary edges `edges`, swept by the section of `shape` along
    /// it (see the module `extend_beside`): the edge stays where it is and becomes the edge between its face and the
    /// new face, which leaves it tangent (Linear) or with its curvature across the edge (Soft). Every section has the
    /// arc length of [`SectionLength::Distance`], or ends where its end first reaches the plane of
    /// [`SectionLength::UpToPlane`] ahead of the edge. The new face lies on a NURBS surface fitted to the sections, in
    /// the shell of the face of the edge and facing as that face does; it is closed around where the curve of the edge
    /// repeats over its range, and has the sections at the ends of the edge as sides otherwise. Where exactly two
    /// chosen edges end at a vertex with the same section there, within the tolerance of the vertex, their new faces
    /// share the side.
    ///
    /// | At an end of a chosen edge | The side of its new face |
    /// |---|---|
    /// | none: the curve of the edge repeats over its range | none: the face is a band around |
    /// | one other chosen edge with the same section there | shared by both new faces |
    /// | another chosen edge whose section differs, or two or more others | the corner is not built: an error |
    /// | anything else | a boundary edge of the sheet, the section at the end |
    ///
    /// # Parameters
    /// - `edges`: the boundary edges, in an order the new faces keep; one named twice counts once.
    /// - `shape`: the shape of the sections.
    /// - `length`: how long the sections are.
    /// - `name`: the name of the new face beside an edge.
    ///
    /// # Returns
    /// The new faces, one per edge in the order given; their edges and vertices have no name.
    ///
    /// # Preconditions
    /// At least one edge, each of this world; a distance above 0 and finite.
    ///
    /// # Errors
    /// [`ExtendError::NotBoundary`] for an edge that has not exactly one face; [`ExtendError::SurfaceEnds`] with
    /// [`pm_geometry::DomainLimit::Pole`] where the face has no tangent plane at a point of its edge;
    /// [`ExtendError::TargetNotReached`] where a section does not reach the plane ahead of its edge;
    /// [`ExtendError::CornerNotBuilt`] at a vertex where chosen edges meet as the table says;
    /// [`ExtendError::NotConverged`] where a surface or the leg of a soft section cannot be found;
    /// [`ExtendError::CrossesItself`] where the sections of an edge that turns reach the axis it turns about or lead
    /// beyond it, so that the new face would fold back (a hole of radius 5 extended inwards by more than 5), and where
    /// a new face is no valid face ([`pm_analysis::AnalysisWorld::check_faces`]).
    /// The world is unchanged after an error.
    ///
    /// # Cost
    /// Per edge the fit of one surface ([`pm_geometry::NurbsSurface::fit`]): per place of the fit the frame of the
    /// face at a point of the edge, and for Soft by a distance the leg of the length, a few lengths of a cubic; the
    /// check of the new faces.
    ///
    /// # Examples
    /// ```
    /// use pm_analysis::prelude::*;
    /// use pm_geometry::{Curve, Frame, Line, Plane};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_operations::prelude::*;
    /// use pm_operations::{BesideShape, ProfileLoop, ProfileSegment, SectionLength};
    /// use pm_topology::{Direction, World};
    ///
    /// // A square of side 10 on the ground; its edge along y = 10 gets a linear face of 10 by 5 beside it.
    /// let named = |token, n: u32| Name::numbered(None, token, n);
    /// let corners = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
    /// let segments = (0..4)
    ///     .map(|i| {
    ///         let d = corners[(i + 1) % 4] - corners[i];
    ///         ProfileSegment {
    ///             curve: Curve::Line(Line::new(corners[i], d * (1.0 / d.length()))),
    ///             t0: 0.0,
    ///             t1: d.length(),
    ///             direction: Direction::Along,
    ///             name: named(Token::Line, i as u32),
    ///         }
    ///     })
    ///     .collect();
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let loops = [ProfileLoop { segments, corners: corners.to_vec() }];
    /// let mut world = World::new();
    /// let sheet = world
    ///     .planar_sheet(Plane::new(frame), &loops, named(Token::Face, 1), named(Token::Body, 1))
    ///     .expect("the corners match");
    /// let top = world
    ///     .body(sheet)
    ///     .edges()
    ///     .find(|e| e.vertices().all(|v| (v.point().y - 10.0).abs() < 1e-9))
    ///     .map(|e| e.id())
    ///     .expect("the edge at the top");
    /// let beside = world
    ///     .extend_beside(&[top], BesideShape::Linear, &SectionLength::Distance(5.0), |_| named(Token::Side, 1))
    ///     .expect("a flat face runs on");
    /// assert_eq!(beside.faces.len(), 1);
    /// let area = world.body(sheet).area(1e-9).expect("converges");
    /// assert!((area - 150.0).abs() < 1e-6);
    /// ```
    fn extend_beside(
        &mut self,
        edges: &[EdgeId],
        shape: BesideShape,
        length: &SectionLength,
        name: impl FnMut(EdgeId) -> Name,
    ) -> Result<Beside, ExtendError>;

    /// Rebuilds every Face of `spec` as a B-spline net of the space asked over its square map, nearest to the Face
    /// while it meets the condition of each held Edge, and moves the control points of the net as the edits say, the
    /// ones a held Edge binds left where they are; see the module `freeform`. The topology stays: no ID and no name
    /// changes, held Edges keep their curves, free Edges and their Vertices follow the new Surface. Only a Face whose net
    /// does not reach an Edge that it shares with another Face comes off its Body along all its Edges, as
    /// [`OperationsWorld::unknit`] takes it off: a sheet of its own with the name of the Body.
    ///
    /// # Parameters
    /// - `spec`: the Faces, the space or the tolerance that finds it, the direction, the corners, the conditions and joints, the softness and the edits.
    ///
    /// # Returns
    /// Per Face its base net and how far that lies from the Face, the control points bound, the new Surface, the conditions of its Edges and how far they
    /// are met, why it came off its Body, what each entry moved, the edits as one layer, and how far the Face went; the
    /// Edges asked for that lie on no chosen Face; the sheets of the Faces that came off.
    ///
    /// # Preconditions
    /// The Faces are distinct Faces of the World, at least one; edits only of these, corners only with one Face; the
    /// space, the joints, the softness and every edit are valid (the feature checks them: knots the kernel takes, nodes
    /// inside their spaces, positive tensions, a softness that is not negative);
    /// a tolerance is above the linear resolution.
    ///
    /// # Errors
    /// [`FreeformError`]; the World is changed in part after an error, which the feature discards.
    ///
    /// # Cost
    /// Per Face the base fit (m_u · m_v evaluations of its Surface for m = spans · 4 (p + 1) places per direction, and
    /// per order a least squares of the free control points, O(N · b²) for N control points and the half bandwidth b =
    /// p_u · n_v + p_v), the edits, the gap and the continuity of every held Edge, and the crossings of the Face with
    /// its Body. With a tolerance a base fit per count tried, and per try of all Faces together a copy of the World.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::NetSpace;
    /// use pm_geometry::{CurveEval, SurfaceEval};
    /// use pm_operations::{FreeformSpace, FreeformSpec};
    /// use pm_operations::prelude::*;
    /// # use pm_geometry::{Curve, Frame, Line, Plane};
    /// # use pm_naming::{Name, Token};
    /// # use pm_numerics::Vec3;
    /// # use pm_operations::{ProfileLoop, ProfileSegment, SweepCell};
    /// # use pm_topology::{BodyId, Direction, World};
    /// # fn block(world: &mut World, n: u32, min: Vec3, max: Vec3) -> BodyId {
    /// #     let c = [min, Vec3::new(max.x, min.y, min.z), Vec3::new(max.x, max.y, min.z), Vec3::new(min.x, max.y, min.z)];
    /// #     let name = |token, k: u32| Name::numbered(None, token, n * 100 + k);
    /// #     let segments = (0..4).map(|i| {
    /// #         let (p, q) = (c[i], c[(i + 1) % 4]);
    /// #         let curve = Curve::Line(Line::new(p, (q - p).normalized().expect("not zero")));
    /// #         let (direction, name) = (Direction::Along, name(Token::Line, i as u32));
    /// #         ProfileSegment { curve, t0: 0.0, t1: p.dist(q), direction, name }
    /// #     }).collect();
    /// #     let loops = [ProfileLoop { segments, corners: c.to_vec() }];
    /// #     let plane = Plane::new(Frame::new(min, Vec3::Z, Vec3::X).expect("not parallel"));
    /// #     let (region, body) = (name(Token::Region, 10), name(Token::Body, 11));
    /// #     let sheet = world.planar_sheet(plane, &loops, region, body).expect("a profile");
    /// #     let mut k = 20;
    /// #     let made = |_: &World, _: SweepCell| { k += 1; Some(name(Token::Side, k)) };
    /// #     let solid = world.extrude(sheet, Vec3::Z * (max.z - min.z), name(Token::Body, 12), made).expect("a solid");
    /// #     world.remove_body(sheet);
    /// #     solid
    /// # }
    /// // The top of a block rebuilt as a bicubic net: the same plane, the same Face.
    /// let mut world = World::new();
    /// let solid = block(&mut world, 1, Vec3::ZERO, Vec3::new(4.0, 3.0, 2.0));
    /// let on_top = |f: &pm_topology::FaceRef<'_>| f.lanes().all(|l| (l.edge().curve().eval(l.edge().t0()).z - 2.0).abs() < 1e-9);
    /// let top = world.body(solid).faces().find(on_top).map(|f| f.id()).expect("a top");
    /// let spec = FreeformSpec::new(vec![top], NetSpace { degree: [3, 3], spans: [1, 1] });
    /// let report = world.freeform(&spec).expect("a plane rebuilt");
    /// assert_eq!(report.faces[0].face, top);
    /// assert!((world.face(top).surface().eval(0.3, 0.6).z - 2.0).abs() < 1e-12);
    /// ```
    fn freeform(&mut self, spec: &FreeformSpec) -> Result<FreeformReport, FreeformError>;

    /// The Edges of the Faces the Freeform `spec` rebuilds with their default conditions and those it asks for, each
    /// Edge once, by Face in the order of the sides of its net from the first (in the order of its Loops where it has
    /// no four sides). Read from the World before the rebuild, so that they are known also where the rebuild fails.
    ///
    /// # Preconditions
    /// The Faces, Edges and Vertices of `spec` are of the World.
    ///
    /// # Cost
    /// The sides of the Faces and a tangency test per Edge.
    fn freeform_edges(&self, spec: &FreeformSpec) -> Vec<FreeformEdgeChoice>;

    /// The net with the fewest control points that stays within `tolerance` of `face` and of its held Edges where the
    /// Freeform `spec` rebuilds it, sought among the nets of one span per direction up to the degree 7 and of quintic
    /// spans beyond; of two with equally many the one with the plainer directions. The softness, the joints and the
    /// edits of `spec` do not count. The World is not changed.
    ///
    /// # Returns
    /// Its space with the Edge its first direction runs along and its largest distance from the Face; none where the
    /// finest net sought is farther than the tolerance.
    ///
    /// # Preconditions
    /// As for [`OperationsWorld::freeform`]; `face` is a Face of `spec`; `tolerance` > 0.
    ///
    /// # Errors
    /// Those of the rebuild of the Face as the finest net.
    ///
    /// # Cost
    /// A base fit and a measure of its distance per net tried: at most 22 to bound each direction, and then the pairs
    /// from the lightest on, mostly few.
    fn lightest_net(
        &self,
        face: FaceId,
        spec: &FreeformSpec,
        tolerance: f64,
    ) -> Result<Option<LightestNet>, FreeformError>;

    /// Cuts the face `face` along the line of its surface on which the parameter `held` is constant, at the share
    /// `share` of the range of the face in that parameter: every stretch of the line inside the face becomes an edge in
    /// it, which splits the face where it separates its parts. The edges are the parameter lines of the surface
    /// themselves ([`pm_geometry::SurfaceEval::parameter_line`]), not fitted curves. The cases (holes, periodic
    /// surfaces, poles, edges on the line) are in the module `parameter_cut`.
    ///
    /// # Parameters
    /// - `face`: the face.
    /// - `held`: the parameter that is constant on the line: U cuts along a line that runs in v.
    /// - `share`: where the line lies between the least (0) and the largest (1) value of `held` on the face.
    ///
    /// # Returns
    /// The new edges in their order along the line, without names. Empty where no stretch of the line lies inside the
    /// face, as where it runs along its edges; the world is unchanged then.
    ///
    /// # Preconditions
    /// `share` lies in [0, 1]; the range of the face is bounded, as that of every face with a loop is.
    ///
    /// # Errors
    /// [`ParameterCutError::AtPole`] where the line is a pole of the surface; [`ParameterCutError::IntersectionFailed`]
    /// where its places on the boundary cannot be found; [`ParameterCutError::Crowded`] where two of its ends, or an
    /// end and a vertex, are neither one point nor apart. The world is unchanged by an error.
    ///
    /// # Cost
    /// The intersections of one curve with the edges of the face, and [`OperationsWorld::imprint_face`].
    ///
    /// # Examples
    /// ```
    /// use pm_analysis::prelude::*;
    /// use pm_geometry::{Frame, ParameterAxis, Plane, Surface};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::{Vec2, Vec3};
    /// use pm_operations::prelude::*;
    /// use pm_topology::{Facing, World};
    ///
    /// // A rectangle of 10 × 4, cut at a quarter of its length: pieces of 10 and 30.
    /// let named = |token, n| Name::numbered(None, token, n);
    /// let plane = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")));
    /// let corners = [(0.0, 0.0), (10.0, 0.0), (10.0, 4.0), (0.0, 4.0)].map(|(u, v)| Vec2::new(u, v));
    /// let mut world = World::new();
    /// let sheet = world
    ///     .surface_sheet(plane, &[corners.to_vec()], Facing::Outward, named(Token::Face, 1), named(Token::Body, 1))
    ///     .expect("corners apart");
    /// let face = world.body(sheet).faces().next().expect("one face").id();
    /// let edges = world.cut_along_parameter(face, ParameterAxis::U, 0.25).expect("a line of a plane");
    /// assert_eq!(edges.len(), 1);
    /// let mut areas: Vec<f64> = world.body(sheet).faces().map(|f| f.area().expect("converges")).collect();
    /// areas.sort_by(f64::total_cmp);
    /// assert!((areas[0] - 10.0).abs() < 1e-9 && (areas[1] - 30.0).abs() < 1e-9);
    /// ```
    fn cut_along_parameter(
        &mut self,
        face: FaceId,
        held: ParameterAxis,
        share: f64,
    ) -> Result<Vec<EdgeId>, ParameterCutError>;

    /// Splits the band of width `width` along the chains of `edges` off the faces `faces`: the faces are split along
    /// the curve at that distance from the chain, measured across their surface along the geodesics that leave the
    /// chain perpendicularly, and the pieces between the chain and that curve are the band (see the module `band`).
    /// Its ends and corners follow the table by which [`OperationsWorld::extend_edges`] moves an edge, here into the
    /// face: a mitre where two chain edges meet at an angle, the curve of an edge not chosen where it joins the chain
    /// at an angle (on the edge itself at a convex corner, on its continuation at a reflex one), a square end where it
    /// continues the chain smoothly. An edge at a convex corner that ends nearer to the chain than the width bounds the
    /// band whole, and the band ends on the first edge beyond it that reaches the width. With `propagate` each chosen
    /// edge continues along the boundary of the faces through every vertex where the next edge joins it tangentially.
    ///
    /// # Returns
    /// The faces of the band, the edges of its chains, and what every new edge of its boundary comes from
    /// ([`Band`]).
    ///
    /// # Preconditions
    /// `faces` are faces of one body, each once; `edges` is not empty; `width` is finite and positive.
    ///
    /// # Errors
    /// [`BandError::EdgeNotOnFaces`] for a chosen edge that bounds none of the faces or two; [`BandError::TooWide`]
    /// where the band reaches the rest of the boundary of its faces otherwise than along whole edges, another band, a
    /// centre of curvature of a chain edge or an end of the surface, or where the boundary beyond an end of a chain
    /// comes to a chosen edge or to the other side of the chain before it reaches the width;
    /// [`BandError::LeavesSurface`] where it reaches an edge between two of the faces on different surfaces;
    /// [`BandError::EndNotFound`] where the curve of an edge not chosen that joins a chain at a reflex corner ends
    /// before the band does on its continuation; [`BandError::OffsetFailed`] where an offset does not reach the accuracy
    /// of its fit. The world is unchanged by an error.
    ///
    /// # Cost
    /// Per chosen edge a walk along the boundary while it propagates; per end or corner of a chain one point problem
    /// of a few geodesics per step of Newton; per chain edge its offset (exact for a line or a circle of the parameter
    /// plane, else a fit); per new curve an intersection in the parameter plane with every edge of its faces whose
    /// box it meets and with the other new curves; per face with new edges [`OperationsWorld::imprint_face`].
    ///
    /// # Examples
    /// ```
    /// use pm_analysis::prelude::*;
    /// use pm_geometry::{Frame, Plane, Surface};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::{Vec2, Vec3};
    /// use pm_operations::prelude::*;
    /// use pm_topology::{EdgeId, Facing, World};
    ///
    /// // A square of 10 in the plane z = 0, the band of width 2 along its edge y = 0: a strip of 10 × 2.
    /// let named = |token, n| Name::numbered(None, token, n);
    /// let plane = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")));
    /// let corners = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)].map(|(u, v)| Vec2::new(u, v));
    /// let mut world = World::new();
    /// let sheet = world
    ///     .surface_sheet(plane, &[corners.to_vec()], Facing::Outward, named(Token::Face, 1), named(Token::Body, 1))
    ///     .expect("corners apart");
    /// let face = world.body(sheet).faces().next().expect("one face").id();
    /// let edge: EdgeId = world
    ///     .body(sheet)
    ///     .edges()
    ///     .find(|e| e.vertices().all(|v| v.point().y.abs() < 1e-9))
    ///     .map(|e| e.id())
    ///     .expect("the edge y = 0");
    /// let band = world.split_band(&[face], &[edge], true, 2.0).expect("the strip");
    /// let area: f64 = band.faces.iter().map(|&f| world.face(f).area().expect("converges")).sum();
    /// assert!((area - 20.0).abs() < 1e-9);
    /// assert_eq!(world.body(sheet).faces().count(), 2);
    /// ```
    fn split_band(
        &mut self,
        faces: &[FaceId],
        edges: &[EdgeId],
        propagate: bool,
        width: f64,
    ) -> Result<Band, BandError>;

    /// Merges faces side by side on one surface across `edges` into one face each, and then edges that continue each
    /// other on one curve at a vertex between them alone into one edge each: the cleanup a feature calls after its
    /// booleans with [`BooleanResult::edges`], because merging joins the names of the faces. Faces are merged where
    /// they share their surface ([`pm_face_algorithms::FaceAlgorithmsFaceRef::shares_surface`]); edges at the vertices
    /// of `edges` and of the edges the merges remove.
    ///
    /// 1. **Groups:** every pair of different faces across one of `edges` is asked once whether it shares its
    ///    surface; the pairs that do form groups, decided together, independent of the order of `edges`.
    /// 2. **Faces:** each group merges into its face with the smallest ID, which keeps its surface, facing and ID
    ///    ([`World::merge_faces`]): a member is merged once it lies next to the face grown so far, its lanes with
    ///    their curves in the parameter plane of the kept surface, from the lanes of the kept face on the edges
    ///    between them and otherwise from the section of their edge on that surface (curve × surface in closed form,
    ///    as the boolean finds an edge lying on a face). The section must fit the Edge over its range and each
    ///    Vertex at its end within their respective tolerances. Otherwise the member stays apart.
    ///    On a periodic surface the loops are aligned again.
    /// 3. **Edges:** at every remaining vertex with exactly two edges between the same faces, the edge with the
    ///    larger ID is merged into the other ([`World::merge_edges_at`]) if it continues it on its curve: the pieces
    ///    of one curve, or a line or a periodic curve lying on the same curve within the sum of their tolerances.
    ///    A Vertex at an end of the merged Edge that the Curve or a Lane misses takes the distance as its tolerance,
    ///    up to [`pm_numerics::MAX_LOCAL_TOL`]. Beyond that the two Edges stay apart.
    ///    Removing a Vertex changes which lane ends have to fit. Reconsider the remaining members of each group
    ///    after such a change, until no further Vertex goes.
    ///
    /// Names: a merged face gets `Merged` of the names of its parts, a merged edge of the parts that have a name
    /// ([`pm_naming::Name::merged_or_single`]); the removed edges and vertices go with their names. Faces and edges
    /// on one surface or curve that the operation did not touch stay as they are.
    ///
    /// # Preconditions
    /// The faces at `edges` belong to a valid body; `edges` may contain edges that no longer exist.
    ///
    /// # Cost
    /// O(e log e) for the e Edges and a surface comparison per pair of Faces across them. Each attempt to transfer
    /// a Lane takes one Curve × Surface intersection and at most two endpoint evaluations. Each additional pass
    /// over unfinished groups removes at least one Face or stops. No pass over the Bodies.
    fn merge_faces_along(&mut self, edges: &[EdgeId]);

    /// Merges `faces`, the new faces of a blend ([`BlendResult::faces`]), with their neighbours that lie side by side
    /// with them on one surface ([`OperationsWorld::merge_faces_along`] along their edges): the two rounds of a full
    /// round whose radius is half the width of the face between them roll about one axis, and their pieces lie on one
    /// cylinder; the flat corner of three chamfers can lie in the plane of one of them. The last step of a blend, of a
    /// new one as of one built again by a local operation. A merged face joins the names of its parts, and of `faces`
    /// the ones merged into another are gone.
    ///
    /// # Preconditions
    /// The faces are faces of the world.
    ///
    /// # Cost
    /// One pair of faces per edge of `faces` and a closed form per pair.
    fn merge_blended(&mut self, faces: &[FaceId]);

    /// Removes every face across `edges` that bounds nothing: one loop of two edges with the same ends that lie on each
    /// other within their tolerances, as far as each may lie from its exact place, its ends included
    /// ([`pm_topology::EdgeRef::largest_tolerance`]). The two edges become one, between the faces beyond them, and that
    /// edge is returned, for [`OperationsWorld::merge_faces_along`] of the faces on its sides. The edge with the
    /// smaller ID stays and takes the lane of the other, with its curve laid onto the surface of that face: the section
    /// in closed form where there is one, otherwise fitted. A face stays where that curve would lie farther from the
    /// surface than the larger of the tolerances of the two edges: an operation does not grow the tolerance of an
    /// edge.
    ///
    /// The corner of a box on a peg of the same radius, rounded with that radius, leaves of its bottom only such a
    /// face between the rim of the peg and the rim of the round, and the walls of peg and round, one cylinder, would
    /// stay apart across it. Asked after a blend, whose rounds alone leave such faces.
    ///
    /// # Preconditions
    /// The faces across `edges` belong to a valid body; `edges` may contain edges that no longer exist.
    ///
    /// # Cost
    /// O(edges · log) for the faces; for a face of two lanes two measurements of the largest distance of one edge from
    /// the other, and for one that closes a closed form of curve × surface or a fit.
    fn close_empty_faces(&mut self, edges: &[EdgeId]) -> Vec<EdgeId>;

    /// True if [`OperationsWorld::merge_faces_along`] makes the faces `a` and `b` one along an edge between them: they
    /// share their Surface and every transferred Lane fits its Edge and both end Vertices within their respective
    /// tolerances, which merging does not grow. A question that fails counts as not shared.
    ///
    /// # Preconditions
    /// `a` and `b` are different faces of one valid body with an edge between them.
    ///
    /// # Cost
    /// A closed form for the surfaces, and one of curve × surface per lane of the face with the larger ID.
    fn merges_faces(&self, a: FaceId, b: FaceId) -> bool;

    /// New solids and sheets in this world from a boundary description, e.g. read from a file, one per solid and per
    /// sheet of `spec`; returns their IDs in the order of `spec`, the solids first. `name` gives the names from the index of the object in `spec` (see
    /// [`ImportCell`]): every body and every face; for edges and vertices an empty name leaves them unnamed.
    ///
    /// 1. **Ranges.** Every vertex at an edge is projected onto its curve; its parameter bounds the edge. On a
    ///    periodic curve the end is the first parameter after the start, a whole period for an edge that starts and
    ///    ends at the same vertex.
    /// 2. **Curves of the lanes.** Exact where the curve of the edge lies in a plane within the linear resolution,
    ///    otherwise fitted on the analytic or NURBS surface, and per loop aligned so that they form a chain in the
    ///    parameter plane. An edge between two faces whose curve lies beside them by more than the largest local
    ///    tolerance (or misses its vertices, or cannot be fitted) gets the intersection of their surfaces between its
    ///    vertices instead, with its curves on both, where that lies near the curve: an exporter's approximation of
    ///    it, also where the curve ends before its vertex.
    /// 3. **Seams.** A face may run through an edge twice, in opposite directions. Where its two lanes then lie in one
    ///    loop at one place of the face, the edge is a slit, as another system writes the seam of a periodic face: it
    ///    bounds nothing and is removed ([`pm_topology::World::remove_slit`]), which leaves the boundaries it joined
    ///    (the two rims of a cylinder) or none (a whole sphere).
    /// 4. **Orientation.** The facing and the loops are taken as given; a shell of a solid whose faces then point the
    ///    wrong way (the outer shell inward, a cavity outward) is reversed as a whole, as the file can only be wrong as
    ///    a whole. A sheet has no inside to tell its orientation: it stays as given.
    /// 5. **Tolerances.** The deviation of every edge (the curves of its lanes from its curve) and of every vertex
    ///    (from the ends of the curves at it) is measured and becomes its tolerance where it exceeds the linear
    ///    resolution: the file decides how exact its geometry is, the import only measures it, up to the tolerance of
    ///    a file ([`pm_numerics::MAX_IMPORT_TOL`]). A tolerance above the bound of this world raises that bound
    ///    ([`pm_topology::World::raise_tolerance_bound`]): the world admits what its bodies carry, and the operations
    ///    keep what they create within [`pm_numerics::MAX_LOCAL_TOL`] as before.
    /// 6. **Minimum size.** An edge shorter than the minimum size of its tolerance (as the full check judges it) is no
    ///    edge at the accuracy of its file: its two vertices become one, in the middle between them
    ///    ([`pm_topology::World::contract_edge`]). A face whose two sides are one edge within their tolerances bounds
    ///    no area: it goes, and its two edges become one. Repeated until nothing is left to join; what cannot be
    ///    joined within the tolerance of a file stays for the full check.
    /// 7. **Blends.** A description names no blend. Every edge along which its two faces join tangentially is stored
    ///    as smooth, as a blend stores it, and every face that the kernel's own blend rebuilds between two of its
    ///    neighbours records that blend: its cross section ([`pm_topology::BlendKind::Section`]) and the side of the
    ///    support across each of its contact lanes ([`pm_topology::BlendSide`]), without the faces of an edge it was
    ///    built for, since none was. Such a record is a reading of the face: the local operation takes the blend out
    ///    and builds it again where it can, and reads the face as an ordinary face where it cannot
    ///    ([`OperationsWorld::local_operation`]).
    ///
    /// The description is not checked for validity beyond that; the caller runs the full check on the result.
    ///
    /// # Preconditions
    /// `name` names every body and every face, otherwise [`pm_errors::BugKind::Unnamed`].
    ///
    /// # Errors
    /// See [`ImportError`]; the world may then hold the objects created before the failure.
    ///
    /// # Cost
    /// Per edge a projection of its two vertices, per lane on a plane O(1) and otherwise a fit, per shell the test of
    /// its orientation, per edge and vertex the measurement of its deviation; per edge replaced by an intersection
    /// the intersection of the two surfaces near it; per seam a walk of its loop; per pass of the minimum size the
    /// lengths of the edges a chord does not prove long enough. For the blends, per edge a few normals of its two
    /// faces, and per
    /// face the pairs of the runs of its lanes, each a projection and a root along an edge; per pair that measures as
    /// the cross section of a blend the branch of its two support surfaces through one point, one blend surface and
    /// the comparison of that surface with the face.
    fn import_bodies(
        &mut self,
        spec: &BoundarySpec,
        name: impl FnMut(ImportCell) -> Option<Name>,
    ) -> Result<Vec<BodyId>, ImportError>;

    /// Rounds the edges of `chains` on `body` with a rolling ball, all chains together; returns the new faces.
    ///
    /// 1. **Definition:** every edge is checked (two lanes in different faces, not smooth, a radius above the
    ///    minimum size, the same convexity all along), and with `options.propagation` every chain grows along the edges
    ///    that continue it tangentially at a vertex; chains that meet so are united.
    /// 2. **Geometry:** per edge the blend surface and its contact curves on both supports, per vertex the end of the
    ///    sheet (a cap, a mitre, a sphere corner or a joint), all before anything is written. A corner also includes
    ///    two earlier cylindrical rounds of the same circular section when the final edge completes it.
    /// 3. **Sewing:** the rim of the sheet becomes edges, the supports are imprinted with it, the strips between the
    ///    contact curves are removed with the blended edges, the faces that cap a chain are rerouted to its rim, and
    ///    the pieces of the sheet are added as faces named by `name`.
    /// 4. **Check:** `check_topology` of what the operation touched.
    ///
    /// Where chains of different convexity end at a vertex or their strips overlap, steps 2 to 4 run in two rounds,
    /// the convexity of `options.order` first; the second round blends the pieces of its edges that the first left,
    /// with the tangential edges the first created, and fails with [`BlendError::Consumed`] for a chain it left none
    /// of. With [`MixedOrder::MinorityFirst`], two rounds defined by a shared Vertex with an unresolved section,
    /// missing cap or failed sewing are tried in the other order from the original Edges. If both attempts fail,
    /// the first failure stands.
    /// The new faces of both rounds are returned, those of the first as far as the second kept them.
    ///
    /// Where the ball rolls along the edge of a support narrower than its reach along the whole piece, which the table
    /// of overflows keeps where the blend can be built with it, and the blend fails, it runs once more from the start
    /// with the notch there ([`BlendOptions::notch_beyond`]). If both fail, the notch failure is reported
    /// with the original rejection in [`BlendFailure::before_notch`]. The same retry applies to rebuilt rounds.
    ///
    /// At an end where its two Faces become tangent the blend closes as they tell. Where it fails so and met such an
    /// end that they do not tell, it runs once more from the start and is closed there
    /// ([`BlendOptions::tangent_ends`]). The new Faces record which of both ways built them.
    ///
    /// `name` gives the name of every new face from what it arises from ([`BlendCell`]), an object of the body
    /// before the operation also in the second round; the world before the operation is passed to read the names of
    /// the objects of the body. The edges and vertices of the rim stay unnamed; the feature names them
    /// from their faces. The body keeps its ID and name and changes completely or not at all.
    ///
    /// # Parameters
    /// - `body`: the solid to round. It keeps its ID and its name.
    /// - `chains`: what to round: per chain its edges, the cross section along it, and whether edges that cannot be
    ///   blended are passed over. All chains are blended together, so that they meet in one corner.
    /// - `options`: how chains grow and end: propagation along tangential edges, the corner, which convexity goes
    ///   first, and what may happen where a round overflows an edge. [`BlendOptions::default`] for the usual case.
    /// - `name`: called with the world before the operation and what a new face arises from; returns the name of the
    ///   face. It decides how later features find the face again.
    ///
    /// # Returns
    /// The new faces in a fixed order ([`BlendResult::faces`]).
    ///
    /// # Preconditions
    /// `body` is a valid body of this world and every edge of `chains` belongs to it; `name` names every new face,
    /// otherwise [`pm_errors::BugKind::Unnamed`], raised before anything is changed.
    ///
    /// # Errors
    /// A [`BlendFailure`]: why it failed ([`BlendError`]), and which other arrangement of the same blend can still
    /// change that. On failure every arena of the World has its input version, including after sewing.
    ///
    /// # Cost
    /// Per edge its blend surface (folded O(1), otherwise a fit), its contact curves traced against the loops of their
    /// supports and [`CONVEXITY_SAMPLES`] evaluations of its opening; per corner a Newton of three unknowns; per piece
    /// of the sheet an intersection with every face and piece near it; per support an imprint, O(lanes of the face).
    /// One further pair of rounds if the automatic order of a mixed corner fails. Up to twice that for a blend that
    /// fails after keeping the edge of such a narrow support, and up to twice for one that fails at a tangent end as
    /// its Faces tell.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{BlendSection, Curve, Frame, Law, Line, Plane};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_operations::prelude::*;
    /// use pm_operations::{
    ///     BlendCell, BlendChainSpec, BlendOptions, ProfileLoop, ProfileSegment, SectionCourses, SweepCell, SweepEnd,
    /// };
    /// use pm_topology::{Direction, World};
    ///
    /// # fn named(token: Token, n: u32) -> Name {
    /// #     Name::numbered(None, token, n)
    /// # }
    /// # let corners = [Vec3::ZERO, Vec3::new(10.0, 0.0, 0.0), Vec3::new(10.0, 10.0, 0.0), Vec3::new(0.0, 10.0, 0.0)];
    /// # let segments = (0..4).map(|i| {
    /// #     let (a, b) = (corners[i], corners[(i + 1) % 4]);
    /// #     ProfileSegment {
    /// #         curve: Curve::Line(Line::new(a, (b - a) * 0.1)),
    /// #         t0: 0.0,
    /// #         t1: 10.0,
    /// #         direction: Direction::Along,
    /// #         name: named(Token::Line, i as u32 + 1),
    /// #     }
    /// # }).collect();
    /// # let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// # let square = [ProfileLoop { segments, corners: corners.to_vec() }];
    /// let mut world = World::new();
    /// // A cube of edge 10 from a square and an extrusion, its setup hidden here.
    /// # let sheet = world
    /// #     .planar_sheet(Plane::new(frame), &square, named(Token::Region, 1), named(Token::Body, 1))
    /// #     .expect("a valid profile");
    /// # let extrude = named(Token::Extrude, 1);
    /// # let body = world
    /// #     .extrude(sheet, Vec3::Z * 10.0, named(Token::Body, 1), |w, cell| {
    /// #         let created = |role, sources| Some(Name::created(extrude.clone(), role, sources));
    /// #         match cell {
    /// #             SweepCell::Side(e, _) => created(Token::Side, vec![w.edge(e).name().cloned().expect("named")]),
    /// #             SweepCell::Cap(_, SweepEnd::Start) => created(Token::Start, vec![]),
    /// #             SweepCell::Cap(_, SweepEnd::End) => created(Token::End, vec![]),
    /// #             SweepCell::Rail(..) | SweepCell::EdgeCopy(..) | SweepCell::VertexCopy(..) => None,
    /// #         }
    /// #     })
    /// #     .expect("a solid");
    /// # world.remove_body(sheet);
    /// # let edges: Vec<_> = world.edges().iter().map(|(e, _)| e).collect();
    /// # for e in edges {
    /// #     let faces: Vec<Name> = world.edge(e).lanes().map(|l| l.face().name().clone()).collect();
    /// #     world.edge_mut(e).set_name(Name::edge(faces));
    /// # }
    ///
    /// // One edge of the top face, rounded with radius 2.
    /// let edge = world
    ///     .body(body)
    ///     .edges()
    ///     .find(|e| e.start().is_some_and(|v| v.point().z == 10.0) && e.end().is_some_and(|v| v.point().z == 10.0))
    ///     .map(|e| e.id())
    ///     .expect("a cube has top edges");
    /// let chain = BlendChainSpec {
    ///     edges: vec![edge],
    ///     section: Arc::new(BlendSection::circular(Law::Constant(2.0))),
    ///     skip_unblendable: false,
    ///     courses: SectionCourses::default(),
    /// };
    ///
    /// let feature = Name::numbered(None, Token::Fillet, 1);
    /// let result = world
    ///     .blend(body, &[chain], BlendOptions::default(), |world, cell| {
    ///         let sources = match cell {
    ///             BlendCell::Blend(e) => world.edge(e).name().cloned().into_iter().collect(),
    ///             BlendCell::Corner(_) | BlendCell::End(..) => Vec::new(),
    ///         };
    ///         Some(Name::created(feature.clone(), Token::Blend, sources))
    ///     })
    ///     .expect("a radius of 2 fits a cube of 10");
    ///
    /// assert_eq!(result.faces.len(), 1);
    /// assert_eq!(world.body(body).faces().count(), 7);
    /// ```
    fn blend(
        &mut self,
        body: BodyId,
        chains: &[BlendChainSpec],
        options: BlendOptions,
        name: impl FnMut(&World, BlendCell) -> Option<Name>,
    ) -> Result<BlendResult, BlendFailure>;

    /// The places of the courses of `chains` on the edges of `body` that [`OperationsWorld::blend`] with `options`
    /// would round, for an application to show and to let the user pick: every vertex of an edge with courses, of the
    /// runs and made at control places inside edges, once, with the size there and the controls placed there. The world
    /// does not change.
    ///
    /// # Preconditions
    /// Those of [`OperationsWorld::blend`].
    ///
    /// # Errors
    /// The errors of [`OperationsWorld::blend`] that phase A gives, but [`BlendError::ChainConflict`] between chains
    /// that are not one group of courses.
    ///
    /// # Cost
    /// Phase A of the blend on a copy of the world, O(1) until written; nothing for chains without courses beyond it.
    fn course_markers(
        &self,
        body: BodyId,
        chains: &[BlendChainSpec],
        options: &BlendOptions,
    ) -> Result<Vec<CourseMarker>, BlendError>;

    /// The contact points of the ball of radius `radius` that rounds the edge `edge` at its parameter t, on its faces,
    /// left and right as the blend takes its supports: the cross section of the circular blend of the edge at t, for
    /// an application to show where a round touches the faces. Empty where the edge does not have a face on each side
    /// (laminar or slit), where it does not open for the ball there (smooth, or its band within its tolerance), and
    /// where no ball of that radius touches both faces at t.
    ///
    /// # Preconditions
    /// t lies in the range of the edge; `radius` > 0.
    ///
    /// # Cost
    /// The opening of the edge at t, and a cross section of the ball, about a dozen Newton solves.
    fn ball_contacts(&self, edge: EdgeId, t: f64, radius: f64) -> Option<[Vec3; 2]>;
}

impl OperationsWorld for World {
    fn planar_sheet(
        &mut self,
        plane: Plane,
        loops: &[ProfileLoop],
        face: Name,
        body: Name,
    ) -> Result<BodyId, ProfileError> {
        profile::planar_sheet(self, plane, loops, face, body)
    }

    fn planar_faces(
        &mut self,
        side: PlanarSide,
        loops: &[ProfileLoop],
        curves: &[BoundaryCurve],
        name: impl FnMut(PlanarCell<'_>) -> Name,
    ) -> Result<Vec<BodyId>, PlanarError> {
        planar::planar_faces(self, side, loops, curves, name)
    }

    fn meow_fill(
        &mut self,
        pieces: &[MeowPiece],
        guides: &[MeowGuide],
        strength: f64,
        name: impl FnMut(MeowCell<'_>) -> Name,
    ) -> Result<MeowSheet, MeowError> {
        meownurbs::fill(self, pieces, Faired::MeowNurbs { guides, strength }, None, name).map(MeowSheet::from)
    }

    fn thin_plate_fill(
        &mut self,
        pieces: &[MeowPiece],
        name: impl FnMut(MeowCell<'_>) -> Name,
    ) -> Result<MeowSheet, MeowError> {
        meownurbs::fill(self, pieces, Faired::ThinPlate, None, name).map(MeowSheet::from)
    }

    fn net_fill(
        &mut self,
        pieces: &[MeowPiece],
        faired: Faired<'_>,
        net: NetSpace,
        name: impl FnMut(MeowCell<'_>) -> Name,
    ) -> Result<NetFill, MeowError> {
        meownurbs::fill(self, pieces, faired, Some(net), name)
    }

    fn subd_bodies(&mut self, complex: &Complex, name: impl FnMut(SubdCell) -> Name) -> Vec<BodyId> {
        subd::subd_bodies(self, complex, name)
    }

    fn surface_sheet(
        &mut self,
        surface: Surface,
        loops: &[Vec<Vec2>],
        facing: Facing,
        face: Name,
        body: Name,
    ) -> Result<BodyId, SheetError> {
        sheet::surface_sheet(self, surface, loops, facing, face, body)
    }

    fn extrude(
        &mut self,
        profile: BodyId,
        vector: Vec3,
        body: Name,
        name: impl FnMut(&World, SweepCell) -> Option<Name>,
    ) -> Result<BodyId, SweepError> {
        sweep::extrude(self, profile, vector, body, name)
    }

    fn extrude_drafted(
        &mut self,
        profile: BodyId,
        vector: Vec3,
        taper: f64,
        body: Name,
        name: impl FnMut(&World, SweepCell) -> Option<Name>,
    ) -> Result<BodyId, SweepError> {
        drafted::extrude_drafted(self, profile, vector, taper, body, name)
    }

    fn revolve(
        &mut self,
        profile: BodyId,
        axis: &Line,
        angle: f64,
        body: Name,
        name: impl FnMut(&World, SweepCell) -> Option<Name>,
    ) -> Result<BodyId, SweepError> {
        sweep::revolve(self, profile, axis, angle, body, name)
    }

    fn sweep(
        &mut self,
        profile: BodyId,
        path: &SweepPath,
        body: Name,
        name: impl FnMut(&World, SweepCell) -> Option<Name>,
    ) -> Result<BodyId, SweepError> {
        sweep::sweep(self, profile, path, body, name)
    }

    fn curve_profile(&mut self, plane: Plane, contours: &[ProfileContour]) -> Result<CurveProfile, ProfileError> {
        profile::curve_profile(self, plane, contours)
    }

    fn edge_profile(&mut self, chains: &[EdgeChain], place: &Transform) -> CurveProfile {
        profile::edge_profile(self, chains, place)
    }

    fn remove_curve_profile(&mut self, profile: CurveProfile) {
        profile::remove_curve_profile(self, profile);
    }

    fn extrude_curves(
        &mut self,
        profile: &CurveProfile,
        vector: Vec3,
        body: Name,
        name: impl FnMut(&World, SweepCell) -> Option<Name>,
    ) -> Result<Vec<BodyId>, SweepError> {
        sweep::extrude_curves(self, profile, vector, body, name)
    }

    fn projection(
        &self,
        plane: &Plane,
        contour: &ProfileContour,
        heights: (f64, f64),
        faces: &[FaceId],
    ) -> Result<Vec<Projection>, ProjectionError> {
        projection::projection(self, plane, contour, heights, faces)
    }

    fn revolve_curves(
        &mut self,
        profile: &CurveProfile,
        axis: &Line,
        angle: f64,
        body: Name,
        name: impl FnMut(&World, SweepCell) -> Option<Name>,
    ) -> Result<Vec<BodyId>, SweepError> {
        sweep::revolve_curves(self, profile, axis, angle, body, name)
    }

    fn sweep_curves(
        &mut self,
        profile: &CurveProfile,
        path: &SweepPath,
        body: Name,
        name: impl FnMut(&World, SweepCell) -> Option<Name>,
    ) -> Result<Vec<BodyId>, SweepError> {
        sweep::sweep_curves(self, profile, path, body, name)
    }

    fn loft(
        &mut self,
        sections: &[BodyId],
        ends: LoftEnds,
        start: impl Into<LoftAlignment>,
        connections: &[SheetConnection],
        guides: &[SheetGuide],
        influence: GuideInfluence,
        body: Name,
        name: impl FnMut(&World, LoftCell<'_>) -> Option<Name>,
    ) -> Result<BodyId, LoftError> {
        loft::loft(
            self,
            sections,
            ends,
            start.into(),
            connections,
            guides,
            influence,
            body,
            name,
        )
    }

    fn loft_surface(
        &mut self,
        sections: &mut [LoftProfile],
        ends: LoftEnds,
        start: impl Into<LoftAlignment>,
        connections: &[SheetConnection],
        guides: &[SheetGuide],
        influence: GuideInfluence,
        body: Name,
        name: impl FnMut(&World, LoftCell<'_>) -> Option<Name>,
    ) -> Result<Vec<BodyId>, LoftError> {
        loft::loft_surface(
            self,
            sections,
            ends,
            start.into(),
            connections,
            guides,
            influence,
            body,
            name,
        )
    }

    fn delete_faces(&mut self, faces: &[FaceId]) -> Vec<BodyId> {
        delete::delete_faces(self, faces)
    }

    fn pipe_cut(
        &mut self,
        edges: &[EdgeId],
        radius: f64,
        name: impl FnMut(&World, PipeCutRim) -> Name,
    ) -> Result<Vec<(BodyId, Vec<BodyId>)>, PipeCutError> {
        pipe_cut::pipe_cut(self, edges, radius, name)
    }

    fn delete_and_patch_faces(&mut self, faces: &[FaceId]) -> Result<Vec<BodyId>, PatchError> {
        patch::delete_and_patch_faces(self, faces)
    }

    fn offset_faces(
        &mut self,
        faces: &[FaceId],
        distance: f64,
        name: impl Fn(SkinCell<'_>) -> Name,
    ) -> Result<Vec<Skin>, OffsetFacesError> {
        skin::offset_faces(self, faces, distance, name)
    }

    fn offset_solid(
        &mut self,
        body: BodyId,
        image: impl Fn(FaceId) -> FaceImage,
        name: impl Fn(SkinCell<'_>) -> Name,
    ) -> Result<Vec<BodyId>, SolidOffsetError> {
        solid_offset::offset_solid(self, body, image, name)
    }

    fn local_operation(
        &mut self,
        body: BodyId,
        chosen: &[FaceId],
        image: impl Fn(FaceId) -> FaceImage,
        name: impl Fn(SkinCell<'_>) -> Name,
    ) -> Result<Vec<BodyId>, LocalOperationError> {
        local::local_operation(self, body, chosen, image, name)
    }

    fn draft_faces(
        &mut self,
        body: BodyId,
        faces: &[FaceId],
        draft: &Draft,
        name: impl Fn(SkinCell<'_>) -> Name,
    ) -> Result<Vec<BodyId>, DraftError> {
        draft::draft_faces(self, body, faces, draft, name)
    }

    fn move_faces(
        &mut self,
        body: BodyId,
        faces: &[FaceId],
        motion: &Transform,
        distance: f64,
        name: impl Fn(SkinCell<'_>) -> Name,
    ) -> Result<Option<Vec<BodyId>>, MoveFacesError> {
        face_motion::move_faces(self, body, faces, motion, distance, name)
    }

    fn subtract_nested(&mut self, outer: BodyId, inner: BodyId) -> bool {
        nested::subtract_nested(self, outer, inner)
    }

    fn thicken(
        &mut self,
        sheet: BodyId,
        front: f64,
        behind: f64,
        name: impl Fn(ThickenCell<'_>) -> Name,
    ) -> Result<Thickened, ThickenError> {
        thicken::thicken(self, sheet, front, behind, name)
    }

    fn knit(&mut self, sheets: &[BodyId], solid: bool, tolerance: Option<f64>) -> Result<Knitted, KnitError> {
        knit::knit(self, sheets, solid, tolerance)
    }

    fn divide_sheets(&mut self, sheets: &[BodyId], solids: &[BodyId]) -> Result<SheetDivision, KnitError> {
        mutual_trim::divide_sheets(self, sheets, solids)
    }

    fn keep_pieces(&mut self, division: &SheetDivision, keep: &[bool], join: bool) -> Result<KeptPieces, KnitError> {
        mutual_trim::keep_pieces(self, division, keep, join)
    }

    fn enclosed_regions(&mut self, sheets: &[BodyId], solids: &[BodyId]) -> Result<Vec<EnclosedRegion>, KnitError> {
        enclosed::enclosed_regions(self, sheets, solids)
    }

    fn unknit(&mut self, faces: &[FaceId], together: bool, name: impl Fn(&Name) -> Name) -> Vec<BodyId> {
        unknit::unknit(self, faces, together, name)
    }

    fn knit_survey(&self, sheets: &[BodyId], tolerance: Option<f64>) -> Result<KnitSurvey, KnitError> {
        knit::knit_survey(self, sheets, tolerance)
    }

    fn extend_edges(&mut self, edges: &[EdgeId], distance: f64) -> Result<Extended, ExtendError> {
        extend::extend_edges(self, edges, distance)
    }

    fn extend_beside(
        &mut self,
        edges: &[EdgeId],
        shape: BesideShape,
        length: &SectionLength,
        name: impl FnMut(EdgeId) -> Name,
    ) -> Result<Beside, ExtendError> {
        extend_beside::extend_beside(self, edges, shape, length, name)
    }

    fn freeform(&mut self, spec: &FreeformSpec) -> Result<FreeformReport, FreeformError> {
        freeform::freeform(self, spec)
    }

    fn freeform_edges(&self, spec: &FreeformSpec) -> Vec<FreeformEdgeChoice> {
        freeform::freeform_edges(self, spec)
    }

    fn lightest_net(
        &self,
        face: FaceId,
        spec: &FreeformSpec,
        tolerance: f64,
    ) -> Result<Option<LightestNet>, FreeformError> {
        freeform::lightest_net(self, face, spec, tolerance)
    }

    fn cut_along_parameter(
        &mut self,
        face: FaceId,
        held: ParameterAxis,
        share: f64,
    ) -> Result<Vec<EdgeId>, ParameterCutError> {
        parameter_cut::cut_along_parameter(self, face, held, share)
    }

    fn split_band(
        &mut self,
        faces: &[FaceId],
        edges: &[EdgeId],
        propagate: bool,
        width: f64,
    ) -> Result<Band, BandError> {
        band::split_band(self, faces, edges, propagate, width)
    }

    fn loft_rails(
        &self,
        sections: &[LoftProfile],
        ends: LoftEnds,
        start: impl Into<LoftAlignment>,
        connections: &[SheetConnection],
        guides: &[SheetGuide],
    ) -> Result<Vec<LoftRail>, LoftError> {
        loft::rails(self, sections, ends, start.into(), connections, guides)
    }

    fn split_edges(&mut self, splits: &[EdgeSplit]) -> Vec<EdgePieces> {
        imprint::split_edges(self, splits)
    }

    fn imprint_face(&mut self, face: FaceId, edges: &[ImprintEdge]) -> Vec<FaceId> {
        imprint::imprint_face(self, face, edges)
    }

    fn shared_region(&mut self, a: BodyId, b: BodyId) -> Result<SharedRegion, BooleanError> {
        boolean::shared::shared_region(self, a, b, None)
    }

    fn boolean(&mut self, target: BodyId, tools: &[BodyId], op: BoolOp) -> Result<BooleanResult, BooleanError> {
        boolean::boolean(self, target, tools, op)
    }

    fn merge_faces_along(&mut self, edges: &[EdgeId]) {
        merge::merge_faces_along(self, edges);
    }

    fn merge_blended(&mut self, faces: &[FaceId]) {
        merge::merge_blended(self, faces);
    }

    fn close_empty_faces(&mut self, edges: &[EdgeId]) -> Vec<EdgeId> {
        merge::close_empty_faces(self, edges, None)
    }

    fn merges_faces(&self, a: FaceId, b: FaceId) -> bool {
        merge::merges_faces(self, a, b)
    }

    fn import_bodies(
        &mut self,
        spec: &BoundarySpec,
        name: impl FnMut(ImportCell) -> Option<Name>,
    ) -> Result<Vec<BodyId>, ImportError> {
        import::import_bodies(self, spec, name)
    }

    fn blend(
        &mut self,
        body: BodyId,
        chains: &[BlendChainSpec],
        options: BlendOptions,
        name: impl FnMut(&World, BlendCell) -> Option<Name>,
    ) -> Result<BlendResult, BlendFailure> {
        blend::blend(self, body, chains, options, name)
    }

    fn course_markers(
        &self,
        body: BodyId,
        chains: &[BlendChainSpec],
        options: &BlendOptions,
    ) -> Result<Vec<CourseMarker>, BlendError> {
        blend::course_markers(self, body, chains, options)
    }

    fn ball_contacts(&self, edge: EdgeId, t: f64, radius: f64) -> Option<[Vec3; 2]> {
        blend::ball_contacts(self, edge, t, radius)
    }
}

/// Raises [`BugKind::Unnamed`] for the object `cell` of an operation that the naming callback of the feature left
/// without a name, although the contract of the operation requires one (a new face or body).
#[cold]
#[track_caller]
pub(crate) fn unnamed(cell: impl Debug) -> ! {
    Bug::raise(
        BugKind::Unnamed,
        Module::Operations,
        Vec::new(),
        format!("the feature gives no name for {cell:?}"),
    )
}

/// The extensions of this layer, to import with `use pm_operations::prelude::*`.
pub mod prelude {
    pub use crate::OperationsWorld;
}

#[cfg(test)]
mod band_tests;
#[cfg(test)]
mod blend_tests;
#[cfg(test)]
mod boolean_tests;
#[cfg(test)]
mod crossing_sweeps_tests;
#[cfg(test)]
mod curve_sweep_tests;
#[cfg(test)]
mod delete_tests;
#[cfg(test)]
mod draft_tests;
#[cfg(test)]
mod drafted_tests;
#[cfg(test)]
mod edit_face_fuzz_tests;
#[cfg(test)]
mod enclosed_tests;
#[cfg(test)]
mod extend_beside_tests;
#[cfg(test)]
mod extend_tests;
#[cfg(test)]
mod face_motion_sweep_tests;
#[cfg(test)]
mod face_motion_tests;
#[cfg(test)]
mod freeform_tests;
#[cfg(test)]
mod kept_sweep_tests;
#[cfg(test)]
mod knit_gap_tests;
#[cfg(test)]
mod knit_tests;
#[cfg(test)]
mod local_face_tests;
#[cfg(test)]
mod local_sweep_tests;
#[cfg(test)]
mod long_sweep_tests;
#[cfg(test)]
mod meownurbs_tests;
#[cfg(test)]
mod mutual_trim_tests;
#[cfg(test)]
mod nested_tests;
#[cfg(test)]
mod parameter_cut_tests;
#[cfg(test)]
mod patch_tests;
#[cfg(test)]
mod pipe_cut_tests;
#[cfg(test)]
mod planar_tests;
#[cfg(test)]
mod projection_tests;
#[cfg(test)]
mod recognize_tests;
#[cfg(test)]
mod skin_tests;
#[cfg(test)]
mod subd_tests;
#[cfg(test)]
mod sweep_tests;
#[cfg(test)]
mod tangent_edge_tests;
#[cfg(test)]
mod tests;
#[cfg(test)]
mod thicken_tests;
#[cfg(test)]
mod unknit_tests;
