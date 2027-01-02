//! What a failed feature returns, and where the reproduction file of a bug goes.
//!
//! An error answers four questions: **what** (the variant), **when** (the feature, the operation in it), **where** (the
//! objects as names, a place in space) and **why** (the numbers the decision fell from). Objects are names, never IDs:
//! names outlive the feature, and the application resolves them in the state before the feature to mark the objects.
//! An operation knows no names of its input in the sense of the feature; it reports IDs or indices, and the feature
//! translates them, because only it knows what it built the input from.
//!
//! No error carries text for a user. Which text is shown is decided by the application by the variant; only the
//! reproduction file of a bug carries text, for developers.

use std::cmp::Ordering;
use std::f64::consts::FRAC_PI_2;

use pm_errors::{BugId, BugKind, BugPayload};
use pm_expression::VariableTable;
use pm_face_algorithms::LineCrossingError;
use pm_geometry::Continuity;
use pm_naming::Name;
use pm_numerics::{Vec3, compare_exact};
use pm_operations::{
    BandError, BlendError, BooleanError, ClosedGap, ExtendError, FreeformError, KnitError, LoftError,
    MAX_KNIT_TOLERANCE, MeowError, OffsetFacesError, ParameterCutError, PatchError, PipeCutError, PlanarError,
    ProfileError, RebuildError, SkinError, SkinFace, SweepError, ThickenError,
};
use pm_sketch::SketchError;
use pm_topology::ImageError;
use pm_trace::Module;

use crate::curves::CurveFailure;
use crate::feature::Feature;
use crate::import::ImportFailure;
use crate::reference::ReferenceError;
use crate::state::State;
use crate::subd::SubdFailure;

/// A feature failed: which one and why.
#[derive(Clone, Debug)]
pub struct FeatureFailure {
    /// The index of the failed feature in the list of the part.
    pub feature: usize,
    /// Its name, e.g. Extrude 3.
    pub feature_name: Name,
    /// Why.
    pub error: FeatureError,
}

/// Why a feature failed.
#[derive(Clone, Debug)]
pub enum FeatureError {
    /// The parameters of the feature do not fit together or to the model.
    Parameter(ParameterError),
    /// The reference with this index (in the order of the references of the feature) could not be resolved.
    Reference(usize, ReferenceError),
    /// An operation failed.
    Operation(OperationFailure),
    /// The sketch feature could not solve its sketch or form its regions, or a feature could not form profiles from
    /// the chosen regions.
    Sketch(SketchError),
    /// The result does not keep the minimum size.
    Check(CheckFailure),
    /// A bug of the kernel, caught at the boundary of the feature.
    Internal(BugReport),
    /// The cage of a Subd feature does not convert into bodies.
    Subd(SubdFailure),
    /// The optimization has invalid data or cannot produce a feasible solid.
    Optimization(pm_optimization::Failure),
    /// An import feature creates no bodies from its file.
    Import(ImportFailure),
    /// A curve feature cannot make its curve.
    Curve(CurveFailure),
    /// Pattern, mirror: a seed feature failed in its copy, the instance with this index of a pattern (none for the
    /// image of a mirror), with the error of the seed feature there.
    Instance {
        /// The index of the instance: along the first direction, along the second.
        index: Option<(u32, u32)>,
        /// The seed feature that failed, e.g. Extrude 3.
        feature: Name,
        /// Why it failed there.
        error: Box<FeatureError>,
    },
}

/// The parameters of a feature do not fit together or to the model.
///
/// Only the variants of the features that exist are present.
#[derive(Clone, Debug, PartialEq)]
pub enum ParameterError {
    /// The resolved regions and curves of a profile lie in more than one sketch. The sketches, sorted by name.
    ProfileFromDifferentSketches(Vec<Name>),
    /// The profile of a feature that sweeps it lies in this spatial sketch, which spans no plane and has no profile.
    ProfileInSpace(Name),
    /// The closed path of a solid Sweep is the boundary of this profile region and cannot carry it.
    ProfileIsPath(Name),
    /// Sweep and Extrude of a surface: the profile holds both curves of a sketch and curves of the model (edges of
    /// bodies, construction curves).
    ProfileOfSketchAndEdges,
    /// Sweep and Extrude of a surface: more than two edges of the profile meet at one vertex, so they form no chain:
    /// the edges that meet there, by the names of their references.
    ProfileBranches(Vec<Name>),
    /// Sweep and Extrude of a surface: the curves of the profile, in no plane of a sketch, lie on one line that runs
    /// along the path or the chosen direction, so no plane across it holds them.
    ProfileAlongPath,
    /// Sweep and Extrude of a surface: the curves of the profile, in no plane of a sketch, lie in no plane within their
    /// tolerance, and no direction is chosen for the Extrude, over whose plane across it they would be read; or one
    /// lies at its tolerance from their plane, where whether it lies in it is not decided.
    ProfileInNoPlane,
    /// Extrude of a surface without a chosen direction: the contours of curves without a plane of a sketch enclose no
    /// area (a line, a symmetric S), so nothing tells the side the extrusion goes to.
    ProfileWithoutSide,
    /// Extrude with an end up to a vertex: the vertex or the point of a sketch lies behind the sketch, not on the side
    /// the extrusion goes to.
    EndOnWrongSide {
        /// The vertex or the point of a sketch.
        vertex: Name,
        /// Its distance from the plane of the sketch, with sign, in the direction of the side.
        distance: f64,
    },
    /// Extrude with an end up to a vertex: the vertex or the point of a sketch lies in the plane of the sketch, on
    /// neither side, so there is no length to extrude.
    EndInSketchPlane {
        /// The vertex or the point of a sketch.
        vertex: Name,
    },
    /// Extrude with an end up to a face: the plane of the face (or the base or construction plane) contains the
    /// direction of the side, so the side runs along it and never reaches it.
    EndPlaneAlongDirection,
    /// Extrude with an end up to a face: the plane does not lie ahead of the whole profile on the side the extrusion
    /// goes to, it lies behind the sketch, in its plane, or crosses the profile.
    EndPlaneNotAhead {
        /// The least distance from a point of the profile to the plane along the direction of the side, with sign:
        /// 0 or below.
        distance: f64,
    },
    /// Extrude with an end up to a face on a curved surface: the region of the surface that the profile meets first
    /// cannot be bounded by a sheet, because it wraps around the surface or reaches a pole, or the lines from the
    /// profile cannot be intersected with the surface.
    EndFaceUnsupported {
        /// The face.
        face: Name,
    },
    /// Extrude with an end up to the next body or up to a body: over part of the profile the extrusion meets no face
    /// of the bodies, so the side has no end there; e.g. the bodies lie behind the sketch or beside the profile, or the
    /// part has no solid. A cut or an intersection up to next fails so only where the profile meets no face at all.
    /// Likewise with an end up to a face whose surface a line from the profile does not cross ahead. The regions of the
    /// profile, sorted.
    EndNotReached(Vec<Name>),
    /// Extrude with an end through all and a new body: the part has no body before the feature, so there is nothing
    /// to go through and no length to extrude.
    NoBodyToGoThrough,
    /// Extrude with an end through all: the bodies it goes through (those of the scope, for a new body every body of
    /// the part) lie behind the sketch or in its plane, none on the side the end goes to, so there is no length; with
    /// two sides through all, on neither side.
    BodiesBehindSketch {
        /// The distance of the far side of their box from the plane of the sketch, with sign, in the direction of the
        /// side.
        distance: f64,
    },
    /// Extrude as a surface: an end at which the sheet would have to be cut where it meets a face or bodies (up to
    /// the next body, up to a body, up to a face on a plane tilted against the sketch or on a curved surface). A sheet
    /// ends where its profile arrives after a length.
    EndTrimsSurface,
    /// Extend Surface: an end up to a surface with the shape Same surface, which grows the faces on their surfaces and
    /// ends at a distance only; the ends up to a surface are those of the new faces of the shapes Linear and Soft.
    EndNotForShape,
    /// Knit: a tolerance of its own above the bound of a stored tolerance: no edge of the kernel holds a gap that wide.
    ToleranceAboveBound {
        /// The tolerance asked for, in mm.
        tolerance: f64,
        /// The bound, [`pm_operations::MAX_KNIT_TOLERANCE`], in mm.
        bound: f64,
    },
    /// Sweep as a surface: a sheet along a path of several segments runs through itself.
    SurfaceCrossesItself,
    /// Extrude, Draft: a draft angle outside (0, π/2), both ends excluded, or not finite.
    DraftAngleOutOfRange {
        /// The angle, in rad.
        angle: f64,
    },
    /// Extrude as a surface with a draft: a contour of curves has no outside for its boundary to move to.
    DraftOnSurface,
    /// Extrude with a draft along a direction oblique to the sketch: a draft tilts the side faces against the normal of
    /// the sketch, and is built only along it.
    DraftOblique,
    /// Extrude along the direction of an object: the direction lies in the plane of the sketch, so the profile would
    /// sweep no volume.
    DirectionInSketchPlane,
    /// Fillet with a conic cross section: the place of its shoulder outside (0, 1), both ends excluded: at 0 the arc
    /// is the straight chord, at 1 the sharp corner of the tangents.
    ConicShapeOutOfRange {
        /// The place of the shoulder between the middle of the contact points (0) and the apex (1).
        rho: f64,
    },
    /// Fillet with a curvature-continuous cross section: the share of the turn its transitions take outside
    /// [`crate::CURVATURE_SHAPE_MIN`, `crate::CURVATURE_SHAPE_MAX`].
    CurvatureShapeOutOfRange {
        /// The share of the turn of the section that the transitions take.
        shape: f64,
    },
    /// Extrude: a blind or symmetric length not above 0; chamfer: a length not above 0; extend surface, offset
    /// surface, move face: a distance not above 0 or not finite; hollow, thicken: a thickness not above 0 or not finite;
    /// linear pattern: a spacing not above 0.
    LengthNotPositive {
        /// The length.
        length: f64,
    },
    /// Revolve: an angle of the extent not above 0; circular pattern: an angle between instances or a total angle not
    /// above 0.
    AngleNotPositive {
        /// The angle, in rad.
        angle: f64,
    },
    /// Revolve: the angles of the extent add up to more than a full turn; circular pattern with equal spacing: the
    /// total angle is more than a full turn.
    AngleAboveFullTurn {
        /// Their sum, in rad.
        angle: f64,
    },
    /// Loft: the profile gives fewer than two sections, a point at an end counted as one. A loft takes one section
    /// per Face, per sketch whose regions it has and per chain of curves of a sketch or of edges, and needs two at
    /// least.
    TooFewSections,
    /// Loft: the regions chosen in this sketch form more than one profile, or it has both regions and curves; the
    /// regions of a sketch give one section, a connected profile.
    SectionNotConnected {
        /// The sketch.
        sketch: Name,
    },
    /// Loft: more than two edges of the profile meet at one vertex, so they form no chain: the edges that meet there,
    /// by the names of their references. A section of edges is one chain.
    SectionBranches(Vec<Name>),
    /// Loft as a surface: some sections are open chains of curves and others closed contours. A loft runs through
    /// loops or from end to end, not both.
    SectionsOpenAndClosed,
    /// Loft with a thin wall: which wall of one section belongs to which wall of the next has no rule.
    ThinLoft,
    /// Loft: the start is no point of a sketch of a section at a corner of the outer loop of its profile, and no vertex
    /// at a corner of a section of edges.
    StartNotOnSection,
    /// Loft: a point of this connection lies on no entity or edge of the contour of its section, the outer loop of its
    /// profile or its chain (an entity of another sketch, an edge of another chain, a hole, a part of the entity off
    /// the outer loop), or the connection has another number of points than the loft has sections.
    ConnectionNotOnSection {
        /// The index of the connection among the connections of the loft.
        connection: u32,
    },
    /// Loft or meowNURBS: this guide is a point of a sketch, which gives no curve to follow.
    GuideNotCurve {
        /// The name of the point.
        guide: Name,
    },
    /// Loft: more than two curves of the guides meet at one point of a sketch or at one vertex, so they form no chain:
    /// the curves that meet there, by the names of their references.
    GuidesBranch(Vec<Name>),
    /// Loft: it begins or ends in a point and has guides; the side of a loft into a point follows no guide.
    PointWithGuides,
    /// Loft as a surface: it begins or ends in a point and its sections are open chains of curves; a point closes the
    /// loops of closed sections.
    PointBesideOpenSections,
    /// Construction plane offset from a plane: the distance is below 0 or not a number. The distance goes along the
    /// normal of the source and has no sign; 0 is the plane of the source itself. Transform along a direction: the
    /// distance is below 0; it has no sign either, the direction is reversed instead.
    DistanceNegative {
        /// The distance, in mm.
        distance: f64,
    },
    /// Construction plane: its references determine no plane, e.g. three points on one line, a point on the line a plane
    /// passes through, a line along the normal of the plane an angle is measured from, or an angle that is not a
    /// number.
    PlaneUndetermined,
    /// Construction plane of curves: the curves lie in no plane, and leave the one they come nearest to too far to give
    /// it (e.g. a helix, two skew arcs).
    CurvesInNoPlane {
        /// How far the curves leave the plane they come nearest to, in mm.
        deviation: f64,
    },
    /// Construction plane perpendicular to a line or at an angle about it: the object gives no line, being neither
    /// straight nor a circle, an arc or a face of revolution with an axis (e.g. a planar face, which gives only a
    /// normal); in the middle of a line: the object is not straight.
    NoAxis {
        /// The object.
        object: Name,
    },
    /// Construction plane perpendicular to a curve: the object is no curve, e.g. a point of a sketch.
    NoCurve {
        /// The object.
        object: Name,
    },
    /// Transform scaling bodies: the factor is not above 0 or not a number. A factor of 1 moves nothing.
    ScaleNotPositive {
        /// The factor.
        factor: f64,
    },
    /// Helix: a given pitch, height or number of revolutions is not finite or not positive, or the pitch or the height
    /// lies within the linear resolution.
    HelixSize {
        /// The rise per revolution, given or following from the others.
        pitch: f64,
        /// The rise from the start to the end, given or following from the others.
        height: f64,
        /// The number of revolutions, given or following from the others.
        revolutions: f64,
    },
    /// Helix: the half angle of its cone is not below a quarter turn in magnitude, or not a number.
    HelixTaper {
        /// The signed half angle, in radians.
        taper: f64,
    },
    /// Helix: its cone narrows it to a radius within the linear resolution (or below 0) at its end.
    HelixRadius {
        /// The radius at the end, r + h·tan α.
        radius: f64,
    },
    /// Construction point on a curve, Split Line along a line of the Surface: the share of the length of the curve or of
    /// the range of the Face is below 0, above 1 or not a number.
    ShareOutOfRange {
        /// The share, 0 at the start and 1 at the end.
        share: f64,
    },
    /// meowNURBS: the strength of the guides is below 0, above 1 or not a number.
    StrengthOutOfRange {
        /// The strength, 0 (the guides do not draw the fill) to 1.
        strength: f64,
    },
    /// meowNURBS: a fill faired by the thin plate has guides, which only the fairing meowNURBS draws a fill toward.
    GuidesWithThinPlate,
    /// Construction point on a curve: the length of the curve does not converge to the resolution, so the place at a
    /// share of it is not known.
    LengthUnmeasured {
        /// The curve.
        object: Name,
    },
    /// Sketch or construction plane on a face: the surface of the face is no plane.
    NotPlanarFace {
        /// The face.
        face: Name,
    },
    /// Pattern, mirror, Transform Sketch: the sketch lies on Faces (a Surface Sketch, or a copy on Faces), which do not
    /// move with it, so a moved sketch or a moved copy of it would no longer lie on them.
    SketchOnFaces {
        /// The sketch.
        sketch: Name,
    },
    /// Transform Sketch: the source lies in the other space than the copy, a 3D sketch in a plane or on Faces, or a
    /// planar sketch in the space of the part.
    CopySpace {
        /// The source.
        sketch: Name,
    },
    /// Surface Sketch: the Face is not joined to the Face of the origin through smooth Edges of the set (it meets the
    /// others only at sharp Edges or a Vertex, or lies on another Body).
    NotTangent {
        /// The Face.
        face: Name,
    },
    /// Surface Sketch: the Faces cannot be laid out in a plane: they close on themselves without a boundary or over a
    /// handle, two independent ways around them go around, or going around them would reflect the flat (a sheet
    /// without two sides). The Faces named, sorted.
    NoFlattening(Vec<Name>),
    /// Surface Sketch: the developable Faces cannot keep their true lengths together: per Edge whose two developments
    /// do not meet, and per Edge joining a Face of double curvature to a developable one, the Faces it joins, sorted.
    DevelopmentsDoNotFit(Vec<Vec<Name>>),
    /// Surface Sketch: the Face reaches a point where its Surface is not smooth (the apex of a cone).
    NoSmoothCover {
        /// The Face.
        face: Name,
        /// The point.
        point: Vec3,
    },
    /// Surface Sketch: the flat lies over itself; the Faces that come to lie over each other, sorted.
    FlatteningOverlaps(Vec<Name>),
    /// Surface Sketch: laid flat with the least strain, these Faces fold over themselves: they are curved too strongly
    /// to be laid flat. Sorted.
    FlatteningFolds(Vec<Name>),
    /// Surface Sketch: the flattening of the Face could not be computed (a failure of the kernel).
    FlatteningFails {
        /// The Face.
        face: Name,
    },
    /// Split Line: no curve of the sketch splits a Face: every curve lies on an Edge of the Faces, beyond them, or has
    /// the same piece of the Faces on both sides, or no Face lies in the plane of the sketch.
    NothingSplit {
        /// The sketch.
        sketch: Name,
    },
    /// Split Line along a line of the Surface: no stretch of the line lies inside the Face, as where it runs along Edges
    /// of the Face or beyond it.
    LineCutsNothing {
        /// The Face.
        face: Name,
    },
    /// Extrude with `Add`, `Remove` or `Intersect`: no reference in the scope.
    EmptyScope,
    /// Lip, Pipe Cut: no edge of a chain is chosen, or no Edge is chosen or lies on a chosen Face.
    NoEdges,
    /// Lip: no rim face is chosen, so no band has faces to lie on.
    NoRimFaces,
    /// Extrude with a scope, mirror with merging: a resolved body is a sheet, and the boolean only takes solids.
    /// Hollow, Move Face, Lip: a face, an edge or a body chosen is of a sheet, and they change solids only.
    NotSolid {
        /// The body.
        body: Name,
    },
    /// Hollow: every face of a solid is chosen to be open, so that no face is left to become a wall.
    EveryFaceOpen {
        /// The solid.
        body: Name,
    },
    /// Hollow: the walls of the thickness fill the solid, whose offset has nothing left (a ring or a plate no thicker
    /// than twice the thickness): nothing is hollowed.
    NoRoomForWalls {
        /// The solid.
        body: Name,
    },
    /// Move Face, Draft: nothing of the solid is left where its faces moved, the result of the local operation is
    /// empty (the boolean of the pieces of a decomposed solid leaves nothing). Pipe Cut: nothing of any Body is left
    /// outside the zone; the first Body. Mutual trim, enclose: no piece stays; the first
    /// sheet.
    NothingLeft {
        /// The solid.
        body: Name,
    },
    /// Move Face, Draft: every face chosen on a solid is a round, a chamfer or a corner of blends, which has no shape of
    /// its own to move or to draft (the local operation takes it out and builds it again with its cross section), so
    /// nothing would change. The faces of that solid, in the order chosen.
    OnlyBlends {
        /// The faces.
        faces: Vec<Name>,
    },
    /// Move Face with a motion: the middle of the faces chosen, about which the motion turns and scales, is not
    /// found: the area of this face has no quadrature.
    NoPivot {
        /// The face.
        face: Name,
    },
    /// Draft: the rulings of the face do not meet the neutral plane (a plane parallel to it, a cone whose apex lies in
    /// it), so there is nothing to tilt the face about.
    NoNeutralCurve {
        /// The face.
        face: Name,
    },
    /// Draft: the surface of the face is none a draft takes (only planes, and cylinders, cones, extruded surfaces and
    /// sweeps of a line along the pull).
    NotDraftable {
        /// The face.
        face: Name,
    },
    /// Trim surface, mutual trim, knit: a resolved body to trim or to knit is a solid, and only sheets are trimmed and
    /// knit.
    NotSheet {
        /// The body.
        body: Name,
    },
    /// Trim surface: no tool cuts these sheets, which would stay whole or go as a whole. The sheets, sorted.
    NothingTrimmed(Vec<Name>),
    /// Mutual trim: no cut runs through one of the sheets from boundary to boundary or closes in it, so that each is
    /// one piece. The sheets, sorted.
    NothingDivided(Vec<Name>),
    /// Mutual trim: more than two of the pieces that stay meet along a cut, which no sheet does. The faces that meet
    /// there, sorted.
    PiecesCrowded(Vec<Name>),
    /// Enclose: the sheets, with the faces of the solids, enclose no region: they leave gaps, or lie apart. The sheets,
    /// sorted.
    NothingEnclosed(Vec<Name>),
    /// Unknit: every Face and Body chosen is a sheet of its own already, a sheet of a single Face or all Faces of a sheet
    /// that are to stay together. The Faces and the Bodies, in the order chosen.
    NothingToUnknit(Vec<Name>),
    /// Extrude with `Add`, or a pattern or a mirror whose copies of bodies are added: a tool touches no body of the
    /// scope, or only in an edge or a point, and would stay a body of its own. The regions of the profiles, or the
    /// copies, whose tools stay separate, sorted.
    NoContact(Vec<Name>),
    /// Rib: pieces of the slab border the chain, and the bodies close none of them off: on the side the rib grows to
    /// they reach beyond the bodies. The entities of the chain, sorted.
    RibOpen(Vec<Name>),
    /// Rib: no piece of the slab outside the bodies borders the chain: the chain lies inside the bodies on the side the
    /// rib grows to. The entities of the chain, sorted.
    RibWithin(Vec<Name>),
    /// Extrude with `Remove`, Boolean with `Subtract`: no tool shares volume with a body of the scope or a target,
    /// e.g. because the direction points away from the part.
    NothingRemoved,
    /// Extrude with `Intersect`: a body of the scope shares no volume with the extrusion and would be removed. Boolean
    /// with `Intersect`: the bodies share no volume, all would be removed; the bodies.
    NoOverlap(Vec<Name>),
    /// Boolean: a union or an intersection with fewer than two bodies, a subtraction without a target or a tool.
    /// Mirror, pattern, transform, enclose: no body. Mutual trim: no sheet, or a single one and no solid.
    TooFewBodies {
        /// The bodies the short list resolved to.
        count: usize,
    },
    /// Boolean with `Subtract`: a body is target and tool.
    BodyInBothRoles {
        /// The body.
        body: Name,
    },
    /// Boolean with `Unite`: no two bodies touch or overlap, nothing merged; the bodies.
    NothingMerged(Vec<Name>),
    /// Linear pattern, transform, extrude along a direction: the object chosen as a direction gives none: it is no
    /// straight edge or line of a sketch, no circle or arc, no planar face or face of revolution, and no construction
    /// plane.
    NoDirection {
        /// The object.
        object: Name,
    },
    /// Circular pattern, transform by a rotation, revolve: the object chosen as the axis gives no line: it is a planar
    /// face or a construction plane, which gives only a normal, or gives no direction at all (e.g. an ellipse).
    NoAxisLine {
        /// The object.
        object: Name,
    },
    /// Pattern: a direction with no instance. The count includes the seed and is at least 1.
    InstanceCountZero,
    /// Transform: a number of the motion is not a finite number: a component of the vector, the distance along a
    /// direction or the angle of a rotation.
    MotionUndetermined,
    /// Linear pattern: the two directions are parallel, either way, so that the instances would not form a grid.
    DirectionsParallel,
    /// Pattern: the seed, the instance (1, 1), is among the instances to skip; the seed is the original and is never
    /// copied.
    SkipSeed,
    /// Pattern, mirror: no seed feature; the features the list names resolved to.
    TooFewFeatures {
        /// The features the list resolved to.
        count: usize,
    },
    /// Linear pattern up to a reference: the direction runs along the plane of the reference, which it never reaches.
    ReferenceParallel,
    /// Linear pattern up to a reference: the reference, less the offset, lies at or behind the seed along the
    /// direction, at this distance in mm (0 or below).
    ReferenceBehind {
        /// The distance from the seed to the reference less the offset, along the direction.
        distance: f64,
    },
    /// Pattern: more instances than a pattern may have, by its counts or by its spacing up to a reference.
    TooManyInstances {
        /// The instances asked for, of the whole pattern or, where the spacing gives them, along one direction, the
        /// seed and the skipped ones included; the largest number of its type for more than it holds.
        count: u64,
        /// The most a pattern may have.
        limit: u32,
    },
    /// Pattern: an increment of the spacing of a direction that does not give its spacing: up to a reference, or
    /// with equal spacing.
    IncrementNotApplicable,
    /// Linear pattern: Vary sketch on a direction that is no dimension of a sketch.
    VarySketchWithoutDimension,
    /// Pattern with Geometry pattern: it varies numbers of its seed features (a dimension increment, a value of a
    /// modified instance, Vary sketch), but it copies what the seed features built and solves nothing of them again.
    GeometryVaried,
    /// Pattern, instances to vary: the feature is not one of the seed features.
    VariedNotSeed {
        /// The feature.
        feature: Name,
    },
    /// Pattern, instances to vary: the seed feature has no such parameter as it is (e.g. the second side of a
    /// one-sided extrusion).
    NoSuchParameter {
        /// The seed feature.
        feature: Name,
    },
    /// Pattern, mirror: no construction plane to copy; the planes the list resolved to.
    TooFewPlanes {
        /// The planes the list resolved to.
        count: usize,
    },
    /// Pattern, mirror: a seed feature is not a feature of the part before the pattern or the mirror (it was deleted
    /// or moved behind it).
    SeedNotBefore {
        /// The feature.
        feature: Name,
    },
    /// Pattern, mirror: a seed feature has nothing that moves with a copy (no sketch and no object of an earlier seed
    /// feature), so every copy would do what it does, or it changes no body (a sketch, a construction plane, point or
    /// curve); with Geometry pattern also a pattern or a mirror of features without Geometry pattern, which has no
    /// geometry of its own to copy.
    NotPatternable {
        /// The feature.
        feature: Name,
    },
    /// Sketch: the silhouette of a face whose surface the kernel cannot outline yet (every curved surface but a
    /// cylinder).
    SilhouetteUnsupported {
        /// The face.
        face: Name,
    },
    /// Sketch: an edge whose image a derivation cannot take: a curve on a surface whose image cannot be fitted by a
    /// NURBS curve within the accuracy of the fits, or a NURBS curve whose image folds (its tangent lies along the
    /// normal of the sketch) and whose arcs cannot be fitted.
    ProjectionUnsupported {
        /// The edge.
        edge: Name,
    },
    /// Sketch: a point is put where a curve pierces the plane of the sketch, and the curve pierces it nowhere: it ends
    /// before the plane, or lies in it or parallel to it.
    NotPierced {
        /// The curve.
        curve: Name,
    },
    /// Sketch: a point is put where a curve pierces the plane of the sketch, and the curve pierces it at two places
    /// equally near to the point.
    PierceTied {
        /// The curve.
        curve: Name,
    },
    /// The points where a curve pierces the plane of a sketch cannot be found: an edge that a sketch takes them from,
    /// or a curve of the path of a sweep, at whose crossing with the plane of the profile the profile lies.
    PierceFailed {
        /// The edge, or the curve of the path.
        edge: Name,
        /// Where the search failed.
        near: Vec3,
    },
    /// Sketch: the curves in which a face meets the plane of the sketch, or the places where its outline seen from
    /// there ends, cannot be found.
    SectionFailed {
        /// The face.
        face: Name,
        /// Where the search failed.
        near: Vec3,
    },
    /// Fillet, chamfer: an edge lies in two sets with different measures, chosen or through a face.
    EdgeInTwoSets {
        /// The edge.
        edge: Name,
        /// The indices of the two sets.
        sets: Vec<usize>,
    },
    /// Fillet, chamfer: no edge was blended, because all came from faces and are smooth or open.
    NothingToBlend,
    /// Fillet: a control of a set with neither a size nor a rho.
    ControlWithoutValue {
        /// The index of the set.
        set: usize,
        /// The index of the control in the set.
        control: usize,
    },
    /// Fillet: the fraction of a control place inside an edge outside (0, 1), both ends excluded: at the ends the place
    /// is a vertex. On a ring edge, which has no vertex, outside [0, 1): 0 is the start of its range, 1 the same place.
    ControlFractionOutOfRange {
        /// The fraction.
        fraction: f64,
    },
    /// Fillet: two controls of a set name the same place.
    ControlsCoincide {
        /// The index of the set.
        set: usize,
        /// The indices of the two controls in the set.
        controls: Vec<usize>,
    },
    /// Fillet: a size of a control below 0.
    LengthNegative {
        /// The length.
        length: f64,
    },
    /// Chamfer: an angle outside (0, π/2), both ends excluded.
    ChamferAngleOutOfRange {
        /// The angle, in rad.
        angle: f64,
    },
    /// Hole: a measure not above 0 (or not a number).
    HoleMeasureNotPositive {
        /// Which measure.
        measure: HoleMeasure,
        /// Its value, in mm or rad.
        value: f64,
    },
    /// Hole: the angle of a countersink not below a half turn, where the cone would open flat.
    HoleAngleNotBelowHalfTurn {
        /// Which angle.
        measure: HoleMeasure,
        /// Its value, in rad.
        angle: f64,
    },
    /// Hole: the angle of the drill point above a half turn, beyond the flat bottom.
    HoleAngleAboveHalfTurn {
        /// Which angle.
        measure: HoleMeasure,
        /// Its value, in rad.
        angle: f64,
    },
    /// Hole: the counterbore or the countersink is not wider than the bore, within the linear resolution.
    HeadNotWiderThanBore {
        /// The diameter of the counterbore or the countersink, in mm.
        head: f64,
        /// The diameter of the bore, in mm.
        bore: f64,
    },
    /// Hole: the counterbore or the countersink reaches as deep as the hole or deeper, within the linear resolution, so
    /// that no bore remains below it.
    HeadTooDeep {
        /// The depth of the counterbore or the countersink, in mm.
        head: f64,
        /// The depth of the hole to its shoulder, or for a hole through all its length through the bodies, in mm.
        depth: f64,
    },
    /// Hole with a thread: the major diameter of the thread is not larger than the bore, within the linear resolution.
    ThreadNotWiderThanBore {
        /// The major diameter of the thread, in mm.
        major: f64,
        /// The diameter of the bore, in mm.
        bore: f64,
    },
    /// Blind hole with a thread: the thread is deeper than the hole to its shoulder.
    ThreadTooDeep {
        /// The depth of the thread, in mm.
        thread: f64,
        /// The depth of the hole, in mm.
        depth: f64,
    },
    /// Hole starting at the part: the axis at this point, which lies in front of the material, meets the boundary of a
    /// body before it enters one at a place the tolerance leaves undecided (an edge, a surface it grazes), so that
    /// where the hole starts is not known.
    HoleStartUndecided {
        /// The point of the sketch.
        point: Name,
        /// The face met there.
        face: Name,
    },
    /// Freeform: a degree of a net or of an entry outside 1 to [`pm_geometry::MAX_NURBS_DEGREE`].
    DegreeOutOfRange {
        /// The degree.
        value: usize,
    },
    /// Freeform: a number of spans of a net or of an entry outside 1 to [`pm_operations::FREEFORM_MAX_SPANS`].
    SpansOutOfRange {
        /// The number of spans.
        value: usize,
    },
    /// Freeform: more than one span at a degree up to [`pm_operations::FREEFORM_ONE_SPAN_DEGREE`], which cannot be C2 at the
    /// knots between them.
    SpansBelowCubic {
        /// The degree.
        degree: usize,
        /// The number of spans.
        spans: usize,
    },
    /// Freeform: a tolerance of the nets not above the linear resolution, finer than which no distance is measured.
    NetToleranceTooFine {
        /// The tolerance, in mm.
        value: f64,
    },
    /// Freeform: the falloff of an entry negative or not a number.
    RadiusOutOfRange {
        /// The index of the entry.
        entry: usize,
        /// The falloff, in control points.
        value: f64,
    },
    /// Freeform: how far the net may leave the Face, or the tolerance of the lightest net, negative or not a number.
    SoftnessOutOfRange {
        /// The value as given, in mm.
        value: f64,
    },
    /// Freeform: another number of corners than four.
    CornersNotFour {
        /// Their number.
        count: usize,
    },
    /// Freeform: the tension of a condition not above 0, or its fullness not a number.
    JointOutOfRange {
        /// The index of the condition.
        condition: usize,
        /// The number that is out of range, as given.
        value: f64,
    },
    /// Freeform: a layer names no Face, has another number of displacements than its net has control points or one that is
    /// not finite, or is the second one of its Face. Only a program makes one.
    InvalidLayer {
        /// The index of the layer.
        layer: usize,
    },
    /// Freeform: a stroke names no Face, control points its net does not have, another net than the one of the feature or
    /// numbers out of range. Only a program makes one.
    InvalidStroke {
        /// The index of the stroke.
        stroke: usize,
    },
    /// Freeform: entries name control points of one net, or corners those of one Face, and the reference resolves to
    /// another number of Faces than one.
    EditsNeedOneFace {
        /// The Faces resolved.
        count: usize,
    },
    /// Freeform: an entry without control points.
    EntryWithoutPoints {
        /// The index of the entry.
        entry: usize,
    },
    /// Freeform: a control point of an entry outside the net of its space.
    EntryPointOutside {
        /// The index of the entry.
        entry: usize,
        /// The control point (i, j).
        point: [usize; 2],
    },
}

impl ParameterError {
    /// Checks a length as the user gave it (a distance or a thickness) against the rule of such a parameter: above 0,
    /// since a length of 0 changes nothing and a negative one is the other side, which a flag chooses; and finite.
    ///
    /// # Errors
    /// [`ParameterError::LengthNotPositive`] for a length not above 0, infinite or NaN.
    ///
    /// # Examples
    /// ```
    /// use pm_features::ParameterError;
    ///
    /// assert_eq!(ParameterError::check_length(2.0), Ok(()));
    /// for length in [0.0, -2.0, f64::INFINITY] {
    ///     assert_eq!(ParameterError::check_length(length), Err(ParameterError::LengthNotPositive { length }));
    /// }
    /// assert!(matches!(ParameterError::check_length(f64::NAN), Err(ParameterError::LengthNotPositive { .. })));
    /// ```
    pub fn check_length(length: f64) -> Result<(), ParameterError> {
        // NaN is not finite, so it is refused before the comparison, which takes numbers only.
        let positive = length.is_finite()
            && compare_exact(length, 0.0, "a length as the user gave it, checked against zero") == Ordering::Greater;
        if positive {
            Ok(())
        } else {
            Err(ParameterError::LengthNotPositive { length })
        }
    }

    /// Checks a distance without a sign as the user gave it (how far faces move or a sheet lies from them, on the side
    /// a flag chooses) against the rule of such a parameter: not below 0, since a negative one is the other side,
    /// while 0 is a result of its own (the faces where they are); and finite.
    ///
    /// # Errors
    /// [`ParameterError::DistanceNegative`] for a distance below 0, infinite or NaN.
    ///
    /// # Examples
    /// ```
    /// use pm_features::ParameterError;
    ///
    /// for distance in [2.0, 0.0] {
    ///     assert_eq!(ParameterError::check_distance(distance), Ok(()));
    /// }
    /// for distance in [-2.0, f64::INFINITY] {
    ///     assert_eq!(ParameterError::check_distance(distance), Err(ParameterError::DistanceNegative { distance }));
    /// }
    /// assert!(matches!(ParameterError::check_distance(f64::NAN), Err(ParameterError::DistanceNegative { .. })));
    /// ```
    pub fn check_distance(distance: f64) -> Result<(), ParameterError> {
        // NaN is not finite, so it is refused before the comparison, which takes numbers only.
        let valid = distance.is_finite()
            && compare_exact(
                distance,
                0.0,
                "a distance as the user gave it, checked against the rule of the parameter: it has no sign",
            ) != Ordering::Less;
        if valid {
            Ok(())
        } else {
            Err(ParameterError::DistanceNegative { distance })
        }
    }
}

impl ParameterError {
    /// Checks a draft angle as the user gave it against the rule of such a parameter: inside (0, π/2), both ends
    /// excluded, since at 0 there is no draft and at a right angle a drafted face would lie across the pull; and finite.
    ///
    /// # Errors
    /// [`ParameterError::DraftAngleOutOfRange`] for an angle outside that range, infinite or NaN.
    ///
    /// # Examples
    /// ```
    /// use pm_features::ParameterError;
    /// use std::f64::consts::FRAC_PI_2;
    ///
    /// assert_eq!(ParameterError::check_draft_angle(3f64.to_radians()), Ok(()));
    /// for angle in [0.0, -0.1, FRAC_PI_2, 2.0, f64::INFINITY] {
    ///     assert_eq!(ParameterError::check_draft_angle(angle), Err(ParameterError::DraftAngleOutOfRange { angle }));
    /// }
    /// assert!(ParameterError::check_draft_angle(f64::NAN).is_err());
    /// ```
    pub fn check_draft_angle(angle: f64) -> Result<(), ParameterError> {
        // NaN is not finite, so it is refused before the comparisons, which take numbers only.
        let inside = angle.is_finite()
            && compare_exact(
                angle,
                0.0,
                "an angle as the user gave it, checked against the rule of the parameter: at 0 there is no draft",
            ) == Ordering::Greater
            && compare_exact(
                angle,
                FRAC_PI_2,
                "an angle as the user gave it, checked against the rule of the parameter: at a right angle a drafted \
                 face lies across the pull",
            ) == Ordering::Less;
        if inside {
            Ok(())
        } else {
            Err(ParameterError::DraftAngleOutOfRange { angle })
        }
    }

    /// Checks a tolerance of its own as the user gave it (the gap control of a knit) against the rule of such a
    /// parameter: above 0, as a length is, and at most [`MAX_KNIT_TOLERANCE`], the largest a knit takes so that the
    /// edges and vertices it joins across the gaps stay within the bound of every stored tolerance.
    ///
    /// # Errors
    /// [`ParameterError::LengthNotPositive`] for a tolerance not above 0, infinite or NaN;
    /// [`ParameterError::ToleranceAboveBound`] for one above the bound.
    ///
    /// # Examples
    /// ```
    /// use pm_features::ParameterError;
    /// use pm_operations::MAX_KNIT_TOLERANCE;
    ///
    /// assert_eq!(ParameterError::check_tolerance(4e-4), Ok(()));
    /// assert_eq!(ParameterError::check_tolerance(MAX_KNIT_TOLERANCE), Ok(()));
    /// assert_eq!(ParameterError::check_tolerance(0.0), Err(ParameterError::LengthNotPositive { length: 0.0 }));
    /// assert_eq!(
    ///     ParameterError::check_tolerance(0.01),
    ///     Err(ParameterError::ToleranceAboveBound { tolerance: 0.01, bound: MAX_KNIT_TOLERANCE })
    /// );
    /// ```
    pub fn check_tolerance(tolerance: f64) -> Result<(), ParameterError> {
        ParameterError::check_length(tolerance)?;
        match compare_exact(
            tolerance,
            MAX_KNIT_TOLERANCE,
            "a tolerance as the user gave it against its bound, a contract",
        ) {
            Ordering::Greater => Err(ParameterError::ToleranceAboveBound {
                tolerance,
                bound: MAX_KNIT_TOLERANCE,
            }),
            Ordering::Less | Ordering::Equal => Ok(()),
        }
    }
}

/// Which measure of a hole an error names.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum HoleMeasure {
    /// The diameter of the bore.
    Diameter,
    /// The depth of a blind hole to its shoulder.
    Depth,
    /// The diameter of the counterbore or the countersink.
    HeadDiameter,
    /// The depth of the counterbore.
    HeadDepth,
    /// The full angle of the countersink.
    HeadAngle,
    /// The full angle of the drill point.
    TipAngle,
    /// The major diameter of the thread.
    ThreadDiameter,
    /// The pitch of the thread.
    ThreadPitch,
    /// The depth of the thread.
    ThreadDepth,
}

/// An operation of a feature failed.
#[derive(Clone, Debug, PartialEq)]
pub struct OperationFailure {
    /// Which operation of the feature.
    pub operation: OperationKind,
    /// The error of the operation with its data.
    pub error: OperationError,
    /// The objects involved, translated by the feature from the IDs of the operation. Empty if the operation names
    /// none.
    pub objects: Vec<Name>,
    /// Where in space, if the failure has a place.
    pub position: Option<Vec3>,
}

/// An operation a feature calls.
///
/// Lives here, not with the operations: it only says which call of a feature failed or was running when a bug
/// occurred, and the operations never need it. Only the operations that exist are present.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum OperationKind {
    /// The planar sheet of a profile.
    PlanarSheet,
    /// The curves of a profile in the world, and their removal.
    CurveProfile,
    /// A sheet of one face on a surface, e.g. on the plane an extrusion ends at, which cuts its tool there.
    SurfaceSheet,
    /// The extrusion of a sheet.
    Extrude,
    /// The revolution of a sheet.
    Revolve,
    /// The sweep of a sheet along a path.
    Sweep,
    /// The loft through the sheets of sections.
    Loft,
    /// A boolean.
    Boolean,
    /// Merging the faces on one surface after a boolean.
    MergeFaces,
    /// A blend.
    Blend,
    /// The crossings of a line with a solid, where a hole starts at the part.
    LineCrossings,
    /// Removing faces from their bodies.
    DeleteFaces,
    /// Removing faces from their bodies and closing what they leave with the faces around them.
    DeleteAndPatchFaces,
    /// Moving boundary edges of sheets outward.
    ExtendEdges,
    /// Planar faces bounded by curves.
    PlanarFaces,
    /// A meowNURBS fill through a closed boundary.
    MeowFill,
    /// Faces rebuilt as nets and their control points moved.
    Freeform,
    /// Knitting sheets.
    Knit,
    /// Taking Faces off their Bodies as sheets.
    Unknit,
    /// The skin of faces: their offset by a distance.
    OffsetFaces,
    /// The offset of a solid, each face carried by its own image: offset by a distance (Hollow, Move Face) or carried
    /// onto another surface (Draft), the faces around them grown or cut back to meet them.
    OffsetSolid,
    /// Thickening a sheet.
    Thicken,
    /// Splitting faces along the curve at a distance from a chain of their edges: the band of a lip.
    SplitBand,
    /// The image of a body under a similarity.
    Transform,
    /// The curves of a Surface Sketch imprinted into its Faces.
    Imprint,
    /// The bodies of the surface of a cage.
    SubdBodies,
    /// The bodies of a file read into the world.
    Import,
    /// The projection of a curve onto Faces.
    Projection,
    /// Removing what lies within a radius of Edges from the Faces of their Bodies.
    PipeCut,
    /// Cutting a Face along a line of its Surface.
    ParameterCut,
    /// Dividing sheets by each other and by solids, and joining the pieces that stay.
    MutualTrim,
    /// Finding the regions sheets enclose, and making solids of them.
    Enclose,
}

/// The error of an operation, as the operation reports it.
///
/// Lives here for the reason given at [`OperationKind`]: every operation has its own error type, and only the feature
/// layer needs one type for all of them.
#[derive(Clone, Debug, PartialEq)]
pub enum OperationError {
    /// The planar sheet of a profile.
    Profile(ProfileError),
    /// A sweep.
    Sweep(SweepError),
    /// A loft; boxed for the reason of the boolean: its errors name a guide, a section and a place.
    Loft(Box<LoftError>),
    /// A boolean; boxed, because its error is the largest and would make every result of a feature larger.
    Boolean(Box<BooleanError>),
    /// A blend; boxed for the reason of the boolean.
    Blend(Box<BlendError>),
    /// The crossings of a line with a solid.
    LineCrossings(LineCrossingError),
    /// Extending a sheet at boundary edges.
    Extend(ExtendError),
    /// Closing what deleted faces leave with the faces around them.
    Patch(PatchError),
    /// Planar faces bounded by curves.
    Planar(PlanarError),
    /// A meowNURBS fill.
    Meow(MeowError),
    /// Faces rebuilt as nets.
    Freeform(FreeformError),
    /// Knitting sheets; boxed, as the error of the boolean, whose failures of the arrangement it shares.
    Knit(Box<KnitError>),
    /// The offset of faces as sheets.
    OffsetFaces(OffsetFacesError),
    /// The skin of a solid in a local operation.
    Skin(SkinError),
    /// The offset of a solid would leave a wall that has not the thickness everywhere, over this face of the solid or
    /// beside this edge of it.
    UnevenWall(SkinFace),
    /// A blend that a local operation takes out is not built again.
    Rebuild(RebuildError),
    /// Thickening a sheet.
    Thicken(ThickenError),
    /// Splitting faces along the curve at a distance from a chain of their edges.
    Band(BandError),
    /// The image of a body under a similarity: an object whose geometry has no image of its type, or whose tolerance
    /// grows beyond the bound.
    Image(ImageError),
    /// Removing what lies within a radius of Edges; boxed, as the error of knitting, whose failures of the arrangement
    /// it shares.
    PipeCut(Box<PipeCutError>),
    /// Cutting a Face along a line of its Surface; boxed for the reason of the boolean.
    ParameterCut(Box<ParameterCutError>),
}

/// The result of a feature does not keep the minimum size.
#[derive(Clone, Debug, PartialEq)]
pub struct CheckFailure {
    /// The body of the result.
    pub body: Name,
    /// Every violation, not only the first, so that the application can mark every place.
    pub errors: Vec<CheckError>,
}

/// A violation of the minimum size in the result of a feature: a failure, not a bug, because it depends on the model
/// and the user has to change a dimension. An edge can be too short, a face can have no width at all between two
/// of its loops, and the body can meet itself where it is not joined.
///
/// The other findings of the full check (a violated invariant of the topology, geometry beyond the tolerances) are
/// bugs of the operation that left them and arrive as [`FeatureError::Internal`]. The width and the waist of faces are
/// absent until the full check measures them.
#[derive(Clone, Debug, PartialEq)]
pub enum CheckError {
    /// An edge of the result is shorter than its minimum size.
    EdgeTooShort {
        /// The edge.
        edge: Name,
        /// Its length.
        length: f64,
    },
    /// Two loops of a face of the result lie on each other along these two edges, e.g. where a round consumes
    /// exactly the width of a rim.
    LoopsCoincide {
        /// The face.
        face: Name,
        /// The two edges on each other.
        edges: [Name; 2],
    },
    /// Two loops of a face of the result cross, or one loop crosses itself: these two edges cross inside the face, so
    /// that the face bounds no region.
    LoopsCross {
        /// The face.
        face: Name,
        /// The two edges that cross.
        edges: [Name; 2],
    },
    /// The result touches or passes through itself where it is not joined: these two objects meet, e.g. a face of a
    /// round and the wall of a cavity behind it.
    MeetsItself {
        /// The two objects, each a vertex, an edge or a face.
        objects: [Name; 2],
    },
    /// Whether these two objects of the result meet although it is not joined there is not decided, so that the result
    /// is not known to be right.
    MeetingUndecided {
        /// The two objects, each an edge or a face.
        objects: [Name; 2],
    },
    /// An edge or a face of the result touches or runs through itself, e.g. the wall of a slot moved outward by more
    /// than half the slot.
    RunsThroughItself {
        /// The edge or the face.
        object: Name,
    },
    /// Whether an edge or a face of the result meets itself is not decided, so that the result is not known to be
    /// right.
    SelfMeetingUndecided {
        /// The edge or the face.
        object: Name,
    },
}

/// What a feature that built says about its result: not wrong enough to fail, but the user should know. The feature
/// stays computed, and the features after it go on.
#[derive(Clone, Debug, PartialEq)]
pub enum FeatureWarning {
    /// The path of a sweep brings the profile back through its own way. The result is the union of what the profile
    /// passes, with the edges where it runs through itself; the solid is valid, but it is rarely what was meant.
    SweepSelfIntersecting {
        /// The regions of the profile.
        regions: Vec<Name>,
    },
    /// Pattern, mirror: a copy is not made, because a seed feature has no effect there: its tools and the bodies of its
    /// scope do not meet (e.g. a boss whose copy stands beside the part, a trim whose moved tool cuts no sheet). The
    /// instance by its index (none for the image of a mirror) and the seed feature.
    CopyWithoutEffect {
        /// The index of the instance: along the first direction, along the second.
        index: Option<(u32, u32)>,
        /// The seed feature without effect.
        feature: Name,
    },
    /// A rebuild within a tolerance misses it even with the most control points: the curve is the closest fit found.
    ToleranceNotReached {
        /// The deviation of the closest fit, in mm.
        deviation: f64,
        /// The tolerance asked for, in mm.
        tolerance: f64,
        /// The number of control points of the closest fit.
        count: usize,
    },
    /// Construction plane of curves: the curves are not quite flat, and the plane is the one they come nearest to.
    PlaneNearCurves {
        /// How far the curves leave the plane, in mm.
        deviation: f64,
    },
    /// Edit Curve: moves made on a base with another number of control points act on the control points nearest to
    /// their shares.
    MovesMatchedByPlace {
        /// The indices of the moves, ascending.
        moves: Vec<usize>,
        /// The number of control points of the base now.
        count: usize,
    },
    /// Rib: a piece of the slab borders the chain but is not closed off by the bodies, e.g. beyond a wall the chain
    /// runs through; it is left out beside the ribs the bodies close off.
    RibPartlyOpen {
        /// The entities of the chain, sorted.
        entities: Vec<Name>,
    },
    /// Loft: a blend has taken an edge of a guide whole, so it no longer exists; the guide runs along the edges of the
    /// blend chosen beside it.
    GuideEdgeTaken {
        /// The edge.
        edge: Name,
    },
    /// Fill: the pieces of the boundary leave a gap, which the fill closed by itself; the fill climbs whatever step it
    /// makes there.
    BoundaryGapClosed(ClosedGap),
    /// Freeform: a condition is asked for an Edge that no chosen Face has; it is not used.
    ConditionUnused {
        /// The Edge.
        edge: Name,
    },
    /// Freeform: the net of a Face does not reach an Edge that the Face shares with another one, by more than the Edges
    /// there may bridge; the Face came off its Body as a sheet of its own.
    TakenOff {
        /// The Face.
        face: Name,
        /// The Edge the net leaves the farthest.
        edge: Name,
        /// By how much, in mm, before the net was shaped by hand.
        gap: f64,
        /// The most it may be, in mm: [`pm_numerics::MAX_LOCAL_TOL`], or what the length of a short Edge there allows.
        most: f64,
        /// Whether the Face was to be cut where its sides jump and could not be, because they jump in both directions.
        jumps_both_ways: bool,
    },
    /// Freeform: the Faces at an Edge do not continue each other as its condition asks; the net is the nearest to it, and
    /// more control points across the Edge bring it nearer.
    ContinuityMissed {
        /// The Edge.
        edge: Name,
        /// The order missed first, G0 for an Edge that does not reach its target and an open one that the net leaves.
        order: Continuity,
        /// Its largest value: a gap in mm, the angle between the normals in rad, or the relative difference of the
        /// curvatures or of their rates.
        measured: f64,
    },
    /// Freeform: at an end of an Edge that is asked to be tangent or more, the held sides of the net that meet there span
    /// another tangent plane than the one the Edge asks for. The net follows its sides, so it misses the tangency there
    /// with any number of spans; the Edge can be held in position.
    CornerOffTangent {
        /// The Edge.
        edge: Name,
        /// The angle between the two planes, in radians.
        angle: f64,
    },
    /// Freeform: an entry was made on a net of another space that the current one does not contain; it is applied as
    /// the nearest field in the current net.
    EditsReplaced {
        /// The index of the entry.
        entry: usize,
    },
    /// Freeform: the held Edges bind every control point an entry moves, so it moves nothing; more spans free some.
    EditsBound {
        /// The index of the entry.
        entry: usize,
    },
    /// Freeform: the held Edges bind every control point of a net, so none is left that shapes the Face between them;
    /// more spans free some.
    NetBound {
        /// The Face.
        face: Name,
    },
}

/// A bug of the kernel as the application sees it: what, where and when, and the number of the reproduction file.
#[derive(Clone, Debug, PartialEq)]
pub struct BugReport {
    /// The number under which the sink stored the reproduction file.
    pub id: BugId,
    /// The version of the kernel, [`crate::KERNEL_VERSION`].
    pub version: String,
    /// What.
    pub kind: BugKind,
    /// Where in the kernel; empty for an abort of the language, which does not say.
    pub module: Option<Module>,
    /// When: the index of the feature.
    pub feature: usize,
    /// When: the operation that was running, if one was.
    pub operation: Option<OperationKind>,
    /// Where: objects the place of the abort named, often empty.
    pub objects: Vec<Name>,
}

/// Everything a developer needs to reproduce a bug on another machine: the kernel computes
/// deterministically and a state is an immutable value.
#[derive(Clone, Debug)]
pub struct BugFile {
    /// The version of the kernel, to take the same build.
    pub version: String,
    /// The features of the part with their parameters and references, to build the model from the start.
    pub features: Vec<Feature>,
    /// The variables of the part, whose values the driven numbers of the features hold.
    pub variables: VariableTable,
    /// The index of the feature that failed.
    pub feature: usize,
    /// The state before the feature, to run only this feature; a bug in an earlier feature then does not hide it.
    pub input: State,
    /// The place of the abort, the stack and the message.
    pub payload: BugPayload,
}

/// Writes the reproduction file of a bug and returns its number. Set by the application when it creates the part:
/// the kernel is a library and does not know whether it runs on a desktop, a server or in a browser; where the file
/// goes is decided by the application, that it is written by the kernel.
///
/// Every clone of a part (the history of a session holds many) shares one sink; an implementation that counts or
/// collects uses interior mutability.
pub trait BugSink: Send + Sync {
    /// Stores the file and returns its number.
    fn write(&self, file: BugFile) -> BugId;
}
