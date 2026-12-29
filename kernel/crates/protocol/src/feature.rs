//! The parameters of features, as the UI sets them.
//!
//! The same description of a feature serves the wire and the file. What differs is how it names an object, so the types
//! that name one are generic: `R` stands for a reference to the model (a picked face, a region of a sketch), `N` for a
//! name alone (a seed feature, a dimension). On the wire both are [`NameId`]s of objects the UI received in a model view,
//! the default; the session turns each into a reference of the kernel when the feature is applied. In a file they are what
//! the file keeps of a reference and of a name.
//!
//! The names of the variants and of their fields are those of the file as well: a change of one needs a version of the
//! file that reads the old one.

use serde::{Deserialize, Serialize};
use ts_rs::TS;

use crate::measure::ContinuityLevel;
use crate::name::NameId;
use crate::sketch::FrameView;
use crate::variables::NumberKindView;

/// The parameters of a feature.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
#[ts(export, concrete(R = NameId, N = NameId))]
pub enum FeatureSpec<R = NameId, N = NameId> {
    /// A sketch in a plane. Its content is edited separately (see the sketch requests); applying the spec to an
    /// existing sketch feature keeps its content.
    Sketch {
        /// Where the sketch lies.
        placement: PlaneChoice<R>,
        /// Turn the normal: the sketch looks at its plane from the other side.
        flip: bool,
    },
    /// A sketch in the space of the part: its points have three coordinates in the frame of the world, and it takes
    /// points, lines, arcs and splines, no regions.
    SpatialSketch,
    /// A sketch on Faces that are not planar (Surface Sketch): a planar sketch on the Faces laid flat, from the origin
    /// on. Its content is edited separately, as that of a sketch in a plane.
    SurfaceSketch {
        /// The Faces, joined along smooth Edges.
        faces: Vec<R>,
        /// Where the origin lies on them.
        origin: SurfaceOrigin,
    },
    /// A sketch moved, copied or linked by a rigid motion (Transform Sketch): a turn about one axis of a motion frame
    /// through its origin, then a shift along its axes. A copy is a sketch of its own, named after the feature, which
    /// the sketcher edits, so its sketch is no parameter; a linked copy shows the geometry of its source at every
    /// regeneration.
    TransformSketch {
        /// The sketch transformed: a sketch feature, or a Transform Sketch that makes a copy.
        source: R,
        /// What the feature makes.
        result: SketchResult,
        /// Where a copy lies before the motion; where the source lies for a move.
        placement: TransformPlacement<R>,
        /// The origin of the motion frame, which the turn keeps and the handles stand at before the shift; none for the
        /// origin of the sketch where it lies before the motion.
        origin: Option<PointChoice<R>>,
        /// The axes of the motion frame.
        axes: MotionAxes,
        /// The motion.
        motion: SketchMotion,
    },
    /// The profile of a planar sketch extruded along the normal of its plane or along the direction an object gives;
    /// for a surface also curves without a plane of a sketch, extruded from the plane they lie in or read over the
    /// plane across the direction.
    Extrude {
        /// The profile, in the order chosen: regions and curves of one sketch, regions only for a solid; for a surface
        /// instead edges of bodies and construction curves, not mixed with those of a sketch.
        profile: Vec<R>,
        /// How far.
        extent: ExtrudeExtent<R>,
        /// Extrude against the sketch's normal instead of along it.
        flip: bool,
        /// What the extrusion builds.
        result: ProfileResult<R>,
        /// Where the extrusion starts: every length and end is measured from there.
        start: ExtrudeStart,
        /// The draft of the side in the direction of extrusion: of the one side, of the first of two, of both halves of
        /// a symmetric extent; none without one. Only a solid has drafts.
        draft: Option<Draft>,
        /// The draft of the second of two sides; none without one, and for every other extent.
        second_draft: Option<Draft>,
        /// The object whose direction the extrusion goes along, turned to the side of the normal of the sketch and
        /// reversed with `flip`: a line its direction, a circle or a face of revolution its axis, a planar face or a
        /// construction plane its normal; none for the normal of the sketch. Every length is measured along it.
        direction: Option<AxisChoice<R, N>>,
    },
    /// The profile of a planar sketch turned about an axis in its plane.
    Revolve {
        /// The profile, all of one sketch, in the order chosen: regions, and for a surface also curves of the sketch.
        profile: Vec<R>,
        /// The axis: a line of a sketch or a straight edge. None while a draft awaits it, as the regions of a draft may be
        /// empty; the kernel builds no revolution without one.
        axis: Option<R>,
        /// How far.
        extent: RevolveExtent,
        /// Turn the other way: clockwise instead of counterclockwise looking against the axis.
        flip: bool,
        /// What the revolution builds.
        result: ProfileResult<R>,
    },
    /// The profile of a planar sketch swept along a path of lines, arcs and ellipses, twisted about it.
    Sweep {
        /// The profile, all of one sketch, in the order chosen: regions, and for a surface also curves of the sketch.
        profile: Vec<R>,
        /// The entities of the path, all of one sketch, forming one chain.
        path: Vec<R>,
        /// The angle in radians by which the profile turns about the path from its start to its end, of any size;
        /// positive counterclockwise looking against the direction of travel.
        twist: f64,
        /// What the sweep builds.
        result: ProfileResult<R>,
        /// The object whose direction carries the profile along the curves of the path in space that have no
        /// direction of their own (no plane, no helix): the binormal of their frame is that direction made
        /// perpendicular to the tangent. None for the frame that does not turn about the path there.
        direction: Option<AxisChoice<R, N>>,
        /// Whether the profile turns with the path. One that keeps its direction takes no twist and no direction: both
        /// are dropped. A file without it holds a profile that turns with the path.
        #[serde(default)]
        orientation: SweepOrientation,
    },
    /// Sections lofted through: planar faces, the regions of sketches, and for a surface chains of curves and edges.
    Loft {
        /// The profile, grouped into sections: per planar face one, per sketch its regions, which form one profile, and
        /// for a surface a section per chain the chosen curves of a sketch form at the points they share and per chain
        /// the chosen edges of bodies form at their vertices. The sections follow the order in which their faces,
        /// regions and chains are first hit, the order of the choice.
        profile: Vec<R>,
        /// A point of a sketch of a section at a corner of the outer loop of its profile, or a vertex at a corner of a
        /// section of edges, where the matching of the sections begins; none for the default, the start of the outer
        /// loop of the first section with corners.
        /// Without effect where there are connections.
        start: Option<R>,
        /// The points of the sections the loft connects by side edges, whatever its matching would match them to;
        /// empty for none.
        connections: Vec<LoftConnectionSpec<R>>,
        /// The guides: each an entity of a sketch or an edge that meets the outer loop of every section once, which
        /// the side of the loft follows; empty for none.
        guides: Vec<R>,
        /// How far the move of a guide reaches across the sections; without guides of no effect.
        influence: GuideInfluence,
        /// Match a circle by the directions of the corners of the opposite section when possible.
        radial: bool,
        /// The point the loft begins in, before its first section: its side closes there in an apex; none for none.
        first_point: Option<PointChoice<R>>,
        /// The point the loft ends in, after its last section; none for none.
        last_point: Option<PointChoice<R>>,
        /// What the loft builds.
        result: ProfileResult<R>,
    },
    /// Bodies united, subtracted or intersected.
    Boolean {
        /// What happens to which bodies.
        operation: BooleanOperation<R>,
    },
    /// Rounded edges.
    Fillet {
        /// The sets of edges with their size and control places; at least one.
        sets: Vec<FilletSet<R>>,
        /// What the size of the sets measures: the radius or the chord width.
        size_kind: FilletSizeKind,
        /// Take along edges that continue a chosen edge tangentially.
        propagate: bool,
        /// Which body those tangential edges are read from.
        propagates_over: PropagatesOver,
        /// What happens where a round overflows a sharp edge of the opposite convexity.
        overflow: Overflow,
        /// The cross section of all rounds.
        cross_section: FilletCrossSection,
        /// How every course of the cross section goes between two control places.
        transition: FilletTransition,
    },
    /// Edges cut along a straight chord.
    Chamfer {
        /// The sets of edges with their measure; at least one.
        sets: Vec<ChamferSet<R>>,
        /// Take along edges that continue a chosen edge tangentially.
        propagate: bool,
        /// Which body those tangential edges are read from.
        propagates_over: PropagatesOver,
        /// What is built where three chamfers close a corner.
        corner: ChamferCorner,
    },
    /// Holes at points of sketches, cut into the bodies of the scope.
    Hole {
        /// Points of sketches; the axis of each hole runs against the normal of its sketch.
        locations: Vec<R>,
        /// The shape of every hole.
        shape: HoleShape,
        /// Where the holes start.
        start: HoleStart,
        /// Where the holes end.
        end: HoleEnd,
        /// Along the normal of the sketch instead of against it.
        flip: bool,
        /// The bodies the holes are cut into.
        scope: Vec<R>,
        /// The cosmetic thread of every hole; none for holes without a thread.
        thread: Option<Thread>,
    },
    /// Material grown from chains of curves of one planar sketch, in its plane, to one side up to the solids that
    /// close it off, as a slab of a thickness about the plane, added to the solids. The chains are extended straight
    /// at their ends; a piece that borders a chain and is not closed off is left out with a warning.
    Rib {
        /// Curves of one planar sketch; at least one.
        profile: Vec<R>,
        /// The thickness about the plane of the sketch: its front along the normal of the sketch.
        wall: ThinWallSpec,
        /// Whether the material grows to the back of the chains (left of them seen from the normal of the sketch)
        /// instead of their front.
        flip: bool,
        /// The solids the ribs are added to and that close them off; at least one.
        scope: Vec<R>,
    },
    /// A construction plane: a plane of its own with a name, on which sketches lie.
    Plane {
        /// How the plane is made.
        definition: PlaneDefinition<R, N>,
        /// Turn the normal: sketches on the plane look at it from the other side, planes offset from it go the
        /// other way.
        flip: bool,
    },
    /// A construction point: a point of its own with a name, through which construction planes pass.
    Point {
        /// How the point is made.
        definition: PointDefinition<R>,
    },
    /// A helix: a construction curve that winds about the axis of a circle, along which a sweep makes a thread or a
    /// spring.
    Helix {
        /// The circle it starts on: a circle or an arc of a planar sketch, or an edge on a circle. None while a draft
        /// awaits it.
        circle: Option<R>,
        /// Its size by two of its pitch, height and revolutions.
        size: HelixSize,
        /// The signed half angle of its cone, in radians: 0 for a cylinder, positive for a helix that widens as it
        /// rises, negative for one that narrows.
        taper: f64,
        /// It turns clockwise about its axis seen from its tip as it rises; otherwise counterclockwise (right-handed).
        left_handed: bool,
        /// The angle from the x axis of the circle (of its sketch, or of the frame of the edge's circle) at which it
        /// starts, counterclockwise about its axis, in radians.
        start_angle: f64,
        /// It rises against the normal of the circle instead of along it.
        reverse: bool,
    },
    /// Curves of sketches or construction curves projected along the normal of a plane onto Faces: a construction
    /// curve on the Faces.
    ProjectCurve {
        /// The curves to project: entities of sketches and construction curves, which join into one chain. Empty
        /// while a draft awaits them.
        source: Vec<R>,
        /// The plane whose normal is the direction: a base plane, a planar face or a construction plane; none for the
        /// plane the source lies in.
        along: Option<PlaneChoice<R>>,
        /// The Faces projected onto; none for every Face of the part.
        faces: Option<Vec<R>>,
        /// Which heights over the plane count.
        sense: ProjectionSense,
        /// The rebuild of the curve as B-splines within a tolerance, per run between its corners; none for the exact
        /// curve.
        rebuild: Option<ProjectionRebuild>,
    },
    /// A curve rebuilt from curves as a B-spline (its base), with control points of the base moved and the result
    /// laid into a plane on request: a construction curve.
    EditCurve {
        /// The curves, which join into one chain: Edges, entities of sketches and construction curves. Empty while a
        /// draft awaits them.
        inputs: Vec<R>,
        /// How the base is rebuilt.
        rebuild: CurveRebuild,
        /// The moves of control points, in the order they act in.
        moves: Vec<ControlMove<R>>,
        /// The plane the control points are laid into along its normal: a base plane, a planar face or a construction
        /// plane; none to leave them in space.
        flatten_onto: Option<PlaneChoice<R>>,
    },
    /// The mirror images of bodies in a plane.
    Mirror {
        /// The mirror plane: a base plane, a planar face or a construction plane.
        plane: PlaneChoice<R>,
        /// What to mirror: bodies with the operation of their images, or features regenerated again in the mirror
        /// image.
        seed: Seed<R, N>,
        /// The images take the looks and the cosmetic threads of their originals.
        propagate: bool,
    },
    /// Copies of bodies along one or two directions, each copy a body of its own.
    LinearPattern {
        /// What to copy: bodies, or features regenerated again at every instance.
        seed: Seed<R, N>,
        /// The first direction.
        first: LinearDirection<R, N>,
        /// The second direction, if any.
        second: Option<LinearDirection<R, N>>,
        /// With a second direction: copy only the bodies themselves along it, not their copies along the first.
        seed_only: bool,
        /// The instances not to make, by their indices; the bodies themselves are the instance (1, 1).
        skip: Vec<InstanceIndex>,
        /// The copies take the looks and the cosmetic threads of their originals.
        propagate: bool,
        /// Numbers of the seed features that change from instance to instance, and instances with numbers of
        /// their own; only for features as the seed.
        vary: Vary<N>,
    },
    /// Copies of bodies turned about an axis, each copy a body of its own.
    CircularPattern {
        /// What to copy: bodies, or features regenerated again at every instance.
        seed: Seed<R, N>,
        /// The axis: a line; a plane or a planar face gives none.
        axis: AxisChoice<R, N>,
        /// Reverses the sense of the turn, otherwise right-handed about the direction of the axis.
        flip: bool,
        /// The first arm.
        first: CircularDirection,
        /// The second arm, turning the other way, if any.
        second: Option<CircularSecond>,
        /// The instances not to make, by their indices; the bodies themselves are the instance (1, 1).
        skip: Vec<InstanceIndex>,
        /// The copies take the looks and the cosmetic threads of their originals.
        propagate: bool,
        /// Numbers of the seed features that change from instance to instance, and instances with numbers of
        /// their own; only for features as the seed.
        vary: Vary<N>,
    },
    /// Faces removed from their bodies: by the option, a body that loses a face is a sheet of its other faces from
    /// then on, one sheet per piece where they share no edge any more, or the faces around the hole close it and
    /// the body keeps its kind.
    DeleteFace {
        /// The faces to remove, of solids or sheets; at least one.
        faces: Vec<R>,
        /// Whether the hole the faces leave stays or is patched.
        option: DeleteFaceOption,
    },
    /// Bodies removed from the part.
    DeleteBody {
        /// The bodies to remove, solids or sheets; at least one.
        bodies: Vec<R>,
    },
    /// Sheets trimmed at a tool, of which the pieces on one side of the tool remain. The tool stays as it is.
    TrimSurface {
        /// The sheets to trim; at least one.
        targets: Vec<R>,
        /// What they are trimmed at.
        tool: TrimTool<R>,
        /// Which pieces of them remain.
        keep: TrimKeep,
    },
    /// Solids cut at a tool, of which the part on one side of the tool remains, closed by the pieces of the tool
    /// inside it. The tool stays as it is.
    CutWithSurface {
        /// The solids to cut; at least one.
        targets: Vec<R>,
        /// What they are cut at: a sheet or a plane.
        tool: TrimTool<R>,
        /// Which part of them remains.
        keep: TrimKeep,
    },
    /// Boundary edges of sheets extended outward. With the shape Same surface they move across the surfaces of their
    /// faces, which grow up to them, and what joins a moved edge at its ends runs on along its own curve up to it;
    /// with the shapes Linear and Soft each edge stays and gets a new face beside it.
    ExtendSurface {
        /// The boundary edges to extend; at least one.
        edges: Vec<R>,
        /// How the sheet runs on beyond them.
        shape: ExtendShape,
        /// Where the extension ends.
        end: ExtendEnd<R>,
    },
    /// Faces moved by a distance along their normals, as a new surface body with their topology on the offsets of
    /// their surfaces. The faces named stay as they are.
    OffsetSurface {
        /// The faces to offset, of surface bodies or of solids; at least one.
        faces: Vec<R>,
        /// How far the new body lies from them, in mm; not below 0, and at 0 the body is a copy of them.
        distance: f64,
        /// Whether it lies behind the faces; otherwise on the side they face.
        flip: bool,
    },
    /// Planar faces bounded by curves that close in one plane: regions and curves of sketches and edges of bodies,
    /// also mixed. Every face is a new surface body; nothing is joined to the bodies whose edges are named.
    PlanarSurface {
        /// What bounds the faces, in the order chosen; at least one. The first tells which way the faces face.
        boundary: Vec<R>,
    },
    /// A meowNURBS fill: a new surface body of one face on the fairest NURBS surface through a closed boundary of
    /// edges of bodies, curves of sketches and pieces of them, meeting the face beside each boundary edge of a surface
    /// body with the continuity chosen for it, faired by meowNURBS (drawn toward the guides) or by the thin plate.
    /// Nothing is joined to the bodies whose edges are named.
    MeowNurbs {
        /// The pieces of the boundary, in the order chosen; at least one.
        boundary: Vec<MeowPieceSpec<R>>,
        /// The edges, curves of sketches and pieces of them the fill is drawn toward, not through; empty for none,
        /// and none with the thin plate.
        guides: Vec<R>,
        /// How strongly the guides draw the fill, 0 (not at all) to 1.
        strength: f64,
        /// What the fill is faired by.
        fairing: Fairing,
        /// The net the fill lies on, U along the first piece, for a boundary of four sides: what it misses of a
        /// continuity is a warning. Left out for the net the fill is solved on, which meets every continuity.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        #[ts(optional)]
        net: Option<NetSpace>,
    },
    /// Faces rebuilt as B-spline nets of a chosen degree and number of spans, their control points moved, every held
    /// edge kept with its continuity to the face beside it. No object is created; without edits it is what Rebuild
    /// Face makes. The edits of a face apply in the order entries, layer, strokes; what is edited names the face by its
    /// index in `faces`, whose reference then gives one face.
    Freeform {
        /// The faces, each rebuilt on its own; at least one. Empty while a draft awaits them.
        faces: Vec<R>,
        /// The degree of the nets along U and along V, 1 to the highest degree of the kernel.
        degree: [u32; 2],
        /// The number of uniform spans along U and along V, or the tolerance that finds it.
        spans: FreeformSpans,
        /// The edge along which U runs; none for the side along which the face's surface changes most in its first
        /// parameter.
        direction: Option<R>,
        /// The four vertices between the sides of the net, in any order, for a face with more or fewer corners; empty
        /// for the corners the face has.
        #[serde(default = "Vec::new", skip_serializing_if = "Vec::is_empty")]
        #[ts(optional, as = "Option<Vec<R>>")]
        corners: Vec<R>,
        /// How far the nets may leave the faces to run more evenly, in millimetres; 0 for the nearest nets.
        #[serde(default, skip_serializing_if = "is_zero")]
        #[ts(optional, as = "Option<f64>")]
        softness: f64,
        /// The conditions asked per edge; the edges not named keep their defaults (free where open, G1 where smooth,
        /// G0 otherwise).
        edges: Vec<FreeformEdgeSpec<R>>,
        /// The entries, in the order they apply: moves with numbers of their own.
        edits: Vec<FreeformEntrySpec<R>>,
        /// The layers, at most one per face: everything shaped by hand.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        #[ts(optional, as = "Option<Vec<FreeformLayerSpec>>")]
        layers: Vec<FreeformLayerSpec>,
        /// The plane the moves among the strokes are mirrored about where they name none; none for no mirror.
        #[serde(default = "Option::default", skip_serializing_if = "Option::is_none")]
        #[ts(optional)]
        symmetric: Option<PlaneChoice<R>>,
        /// The strokes not yet summed into the layers, in the order they apply.
        #[serde(default = "Vec::new", skip_serializing_if = "Vec::is_empty")]
        #[ts(optional, as = "Option<Vec<FreeformStrokeSpec<R>>>")]
        strokes: Vec<FreeformStrokeSpec<R>>,
        /// Whether a face is cut into pieces with a net each where the curvature of its sides jumps so far that no net
        /// follows them. False where it is missing, and left out of a file where it is false.
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        #[ts(optional, as = "Option<bool>")]
        split: bool,
    },
    /// Surface bodies joined along the boundary edges they share into one surface body, or into a solid where the
    /// result is closed. No face is lost and none is created.
    Knit {
        /// The surface bodies, in the order chosen; at least one. The first gives the result its body and its name.
        bodies: Vec<R>,
        /// What they become.
        result: KnitResult,
        /// The tolerance of its own in mm, the gap control: boundaries within it of each other are joined; above 0 and
        /// at most the bound of a stored tolerance. None: within the tolerances of the surface bodies.
        tolerance: Option<f64>,
    },
    /// Faces taken off their bodies as surface bodies of their own, or copies of them: the inverse of a knit. No face
    /// changes, and each keeps its name.
    Unknit {
        /// The faces to take off, of solids or surface bodies; what is left of a body is a surface body with its name.
        /// May be empty if `bodies` is not.
        faces: Vec<R>,
        /// Bodies taken apart into a surface body per face. May be empty if `faces` is not.
        bodies: Vec<R>,
        /// Whether faces of `faces` that share an edge stay one surface body; otherwise each is one of its own.
        together: bool,
        /// Whether the bodies stay as they are and the surface bodies are copies.
        keep: bool,
    },
    /// Surface bodies made solids of a thickness: the solid between the offset of a surface body in front of it and
    /// the one behind it, closed along its boundary. The solid takes the place of its surface body.
    Thicken {
        /// The surface bodies to thicken; at least one.
        bodies: Vec<R>,
        /// The thickness on the side, or on each of both sides, in mm; above 0.
        thickness: f64,
        /// On which side of the surface bodies it lies.
        side: ThickenSide,
    },
    /// Bodies moved by one rigid motion, in place or as copies. A moved body keeps its names; a copy is a body of its
    /// own, never united with another.
    Transform {
        /// The bodies to move, solids or sheets.
        bodies: Vec<R>,
        /// How they move.
        motion: Motion<R, N>,
        /// Each body stays and its image is a new body; otherwise each body itself moves.
        copy: bool,
    },
    /// Solids made walls of a thickness (a shell): the faces that stay closed move by the thickness, inwards or
    /// outwards, and the faces to open stay where they are, open. The walls take the place of their solid.
    Hollow {
        /// The faces to open; every solid one of them lies on is hollowed. May be empty if `bodies` is not.
        faces: Vec<R>,
        /// Solids to hollow closed, around a cavity, where no face of `faces` lies on them. May be empty if `faces` is
        /// not.
        bodies: Vec<R>,
        /// The thickness of the walls, in mm; above 0.
        thickness: f64,
        /// On which side of the faces of the solids the walls lie.
        side: HollowSide,
    },
    /// Faces of solids moved by a motion (a shift, a turn, a scaling) and along their normals by a distance; the faces
    /// around them grow or are cut back to meet them, and a step face joins a moved face to a tangent neighbour that
    /// stays. A face moves by what the motion does to its surface: where the motion slides the surface along itself
    /// (a shift in a plane, a turn of a cylinder about its axis), the face stays. Every face keeps its name, every
    /// solid its name.
    MoveFace {
        /// The faces to move, of solids; at least one.
        faces: Vec<R>,
        /// How far along the normals, in mm; at least 0.
        distance: f64,
        /// Whether the faces move by the distance into the material (the solid shrinks) instead of out of it (it
        /// grows).
        flip: bool,
        /// The motion of the faces before they move by the distance.
        motion: FaceMotion,
    },
    /// A band of rim faces of solids along a chain of their edges raised (a lip) or sunk (a groove): the band at the
    /// width from the chain is split off the rim faces and moved along its normal by the height, every other face
    /// stays; the walls beside it grow or are cut back to meet it, and a step face stands where it joins a face
    /// smoothly. Every face keeps its name, every solid its name.
    Lip {
        /// Whether the band rises or sinks.
        kind: LipKind,
        /// The faces the band lies on, of solids; at least one when the feature regenerates.
        rim: Vec<R>,
        /// The edges of the chain, each an edge of exactly one rim face; at least one when the feature regenerates.
        edges: Vec<R>,
        /// The width of the band across the rim from the chain, in mm; above 0.
        width: f64,
        /// The height of the lip or the depth of the groove, in mm; above 0.
        height: f64,
        /// Whether each edge continues along the boundary of its rim through every vertex where the next edge
        /// continues it smoothly.
        propagate: bool,
    },
    /// Everything of the Faces of Bodies nearer than a radius to the Edges removed, and the rest kept as sheets: a
    /// strip cut along a rim or a seam, for a fill or a knit that follows. Every kept piece of a Face keeps its name,
    /// every Body its name; a new rim Edge is named by its Face and the Edge or Vertex it runs about.
    PipeCut {
        /// The Edges whose zone is removed.
        edges: Vec<R>,
        /// Faces every Edge of which is cut along; with `edges` at least one Edge when the feature regenerates.
        faces: Vec<R>,
        /// The radius of the zone, in mm; above 0.
        radius: f64,
    },
    /// Design a second, minimum-compliance solid within an existing one.
    OptimizeTopology {
        /// Complete study definition, including the displayed units.
        study: Box<crate::optimization::OptimizationSpec<R, N>>,
    },
    /// Sheets that cut each other along their intersections, and a solid that may cut them too; of the pieces the user
    /// keeps some, joined into one sheet where they meet. Every piece keeps the names of its Faces, the solid stays as
    /// it is.
    MutualTrim {
        /// The sheets; at least one, and two or more without a solid.
        sheets: Vec<R>,
        /// The solid that cuts the sheets.
        solid: Option<R>,
        /// The picked pieces, by the names the preview gives them ([`TrimPieceView`]).
        picks: Vec<R>,
        /// What picking a piece means.
        meaning: PiecePick,
        /// Whether the pieces that stay are joined where they meet; else every sheet stays one of its own.
        join: bool,
    },
    /// Solids from the regions that sheets enclose together, which need no trimming before; the sheets are used up.
    /// Solids may take part with their faces and stay as they are.
    Enclose {
        /// The sheets; at least one.
        sheets: Vec<R>,
        /// The solids whose faces take part.
        solids: Vec<R>,
        /// The picked regions, by the names the preview gives them ([`TrimPieceView`]).
        picks: Vec<R>,
        /// What picking a region means.
        meaning: PiecePick,
    },
    /// Faces of solids tilted to a draft angle against a pull direction, about the curve in which they cross a
    /// neutral plane, so that the part narrows along the pull; the faces around them grow or are cut back to meet
    /// them. Every face keeps its name, every solid its name.
    Draft {
        /// The neutral plane: a base plane, a planar face or a construction plane. The pull is its normal, against it
        /// for a face (away from the material of the face).
        neutral: PlaneChoice<R>,
        /// The faces to draft, of solids; at least one.
        faces: Vec<R>,
        /// The draft angle, in rad; in (0, π/2).
        angle: f64,
        /// Whether the pull runs the other way.
        flip: bool,
        /// Whether the faces joined to those chosen along smooth edges are drafted as well.
        propagate: bool,
    },
    /// Faces split along curves that lie on them: the Faces of a Surface Sketch along its curves, as the regions of the
    /// sketch split them; every planar Face in the plane of a sketch, along the curves that separate two sides of it; or
    /// one Face along a line of its Surface. The new Edges along a sketch are named after the entities lying on them.
    SplitLine {
        /// The sketch, on Faces or in a plane. None while a draft awaits it, and where the feature splits along `line`.
        sketch: Option<R>,
        /// The line of the Surface of a Face to split along, instead of a sketch. Left out without one, as in files
        /// written before a Split Line could take one, so that a kernel that knows no such line reads the feature.
        #[serde(default = "Option::default", skip_serializing_if = "Option::is_none")]
        #[ts(optional)]
        line: Option<SurfaceLine<R>>,
    },
    /// The bodies of the surface of a control cage: a solid where the cage closes, a sheet where it has a boundary. The
    /// cage is edited separately in the mode of the cage; applying the spec to an existing Subd feature keeps its
    /// cage, and a Subd feature inserted with this spec has an empty cage and creates no body.
    Subd {
        /// Whether a face of the result may reach across the edges of the cage.
        faces: SubdFaces,
    },
    /// The solids and sheets of a STEP file as new bodies. The text of the file is sent where it changes: to insert the
    /// feature, or to replace its file. Applying the spec without text to an existing import keeps the text it holds;
    /// a view of the feature never carries the text, since the part is in many replies.
    Import {
        /// The name of the file, as the user chose it; shown, never read.
        file: String,
        /// The content of the file; none keeps the content of the import the spec is applied to.
        text: Option<String>,
    },
}

/// A line of the Surface of a Face along which one of its parameters is constant.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
#[ts(export, concrete(R = NameId))]
pub struct SurfaceLine<R = NameId> {
    /// The Face. None while a draft awaits it.
    pub face: Option<R>,
    /// The parameter that is constant on the line, in which its place is given: for u the line runs in v.
    pub held: SurfaceParameter,
    /// The share of the range of the Face in that parameter at which the line lies, from 0 to 1.
    pub share: f64,
}

/// A parameter of a Surface.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum SurfaceParameter {
    /// The first parameter, u.
    U,
    /// The second parameter, v.
    V,
}

/// Whether the faces of the bodies of a Subd feature may reach across the edges of its cage.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
pub enum SubdFaces {
    /// A face may continue across an edge of the cage where its cells continue each other.
    Merged,
    /// An edge of the cage is always the boundary of a face: no face reaches across it.
    PerCageFace,
}

/// How a transform moves its bodies.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
#[ts(export, concrete(R = NameId, N = NameId))]
pub enum Motion<R = NameId, N = NameId> {
    /// A translation by a vector.
    Translate {
        /// The vector, in mm, in world coordinates; finite.
        vector: [f64; 3],
    },
    /// A translation along a direction by a distance.
    Along {
        /// The direction: a line gives its direction, a planar face or a plane its normal.
        direction: AxisChoice<R, N>,
        /// How far, in mm; at least 0.
        distance: f64,
        /// Reverses the direction.
        flip: bool,
    },
    /// A translation from one point to another.
    Between {
        /// Where the translation starts.
        from: PointChoice<R>,
        /// Where it ends.
        to: PointChoice<R>,
    },
    /// A rotation about an axis, right-handed about its direction.
    Rotate {
        /// The axis: an object that gives a line.
        axis: AxisChoice<R, N>,
        /// The angle in radians, of any sign; finite.
        angle: f64,
        /// Reverses the sense of the turn.
        flip: bool,
    },
    /// A uniform scaling about a point: every length times the factor.
    Scale {
        /// The point that stays where it is.
        centre: PointChoice<R>,
        /// The factor, above 0.
        factor: f64,
    },
}

impl Motion {
    /// The names the motion refers to: the object or the dimension of its direction or its axis, or its points that
    /// are no origin (also the centre of a scaling); none for a vector.
    ///
    /// # Examples
    /// ```
    /// use pm_protocol::NameId;
    /// use pm_protocol::feature::{Motion, PointChoice};
    ///
    /// let between = Motion::Between { from: PointChoice::Origin, to: PointChoice::On { reference: NameId(3) } };
    /// assert_eq!(between.names(), [NameId(3)]);
    /// assert!(Motion::Translate { vector: [1.0, 0.0, 0.0] }.names().is_empty());
    /// ```
    pub fn names(&self) -> Vec<NameId> {
        match self {
            Motion::Translate { .. } => Vec::new(),
            Motion::Along { direction: axis, .. } | Motion::Rotate { axis, .. } => axis.name().into_iter().collect(),
            Motion::Between { from, to } => from.reference().into_iter().chain(to.reference()).collect(),
            Motion::Scale { centre, .. } => centre.reference().into_iter().collect(),
        }
    }
}

/// What a delete face feature does with the hole the faces leave.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum DeleteFaceOption {
    /// The hole stays: a body that loses a face is a sheet of its other faces.
    Delete,
    /// The faces around the hole grow on their surfaces until they close it: a solid stays a solid, a sheet a sheet.
    Patch,
}

/// On which side of the faces of a solid a hollow feature lays its walls.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum HollowSide {
    /// Inside the solid, which keeps its size.
    Inside,
    /// Outside the solid, which grows by the thickness.
    Outside,
}

/// Whether the band of a lip feature rises or sinks.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum LipKind {
    /// Out of the material by the height: a lip.
    Lip,
    /// Into the material by the height: a groove.
    Groove,
}

/// On which side of a surface body a thicken feature adds its thickness.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum ThickenSide {
    /// In front, on the side the faces face.
    Front,
    /// Behind the faces.
    Behind,
    /// On both sides, the thickness on each.
    Both,
}

/// How an extend surface feature runs its sheet on beyond the edges.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum ExtendShape {
    /// The faces grow on their own surfaces; no face is created.
    SameSurface,
    /// A new face beside each edge, straight on along the tangent of the face across it.
    Linear,
    /// A new face beside each edge that leaves it with the curvature of the face across it and runs out straight.
    Soft,
}

/// Where an extend surface feature ends.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
#[ts(export, concrete(R = NameId))]
pub enum ExtendEnd<R = NameId> {
    /// At a distance from the edges.
    Distance {
        /// The distance in mm, along the surface for the same surface and along each new face for the others; above
        /// 0.
        distance: f64,
    },
    /// Where each section of a new face first reaches a plane ahead of its edge; only with the shapes Linear and
    /// Soft.
    UpToSurface {
        /// The plane: a base plane, a planar face or a construction plane.
        plane: PlaneChoice<R>,
    },
}

/// What a knit feature makes of its surface bodies.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum KnitResult {
    /// One surface body, whether it is closed or not.
    Sheet,
    /// A solid: the result must be closed, otherwise the feature fails.
    Solid,
}

/// What a trim surface feature or a cut with surface feature trims at.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
#[ts(export, concrete(R = NameId))]
pub enum TrimTool<R = NameId> {
    /// Bodies of the part: a sheet, in front of which lies the side its normals point to, or a solid, in front of
    /// which lies its outside.
    Bodies {
        /// The bodies; at least one.
        bodies: Vec<R>,
    },
    /// A plane, in front of which lies the side its normal points to.
    Plane {
        /// The plane: a base plane, a planar face or a construction plane.
        plane: PlaneChoice<R>,
    },
}

impl TrimTool {
    /// The objects the tool refers to: its bodies, or the face or construction plane of its plane.
    pub fn references(&self) -> Vec<NameId> {
        match self {
            TrimTool::Bodies { bodies } => bodies.clone(),
            TrimTool::Plane { plane } => plane.reference().into_iter().collect(),
        }
    }
}

/// What picking a piece of sheets that cut each other means.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum PiecePick {
    /// The picked pieces stay, all others go.
    Keep,
    /// The picked pieces go, all others stay.
    Drop,
}

/// Which pieces of a trimmed sheet, or which part of a cut solid, remain.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum TrimKeep {
    /// What lies in front of the tool: on the side the normals of a sheet or a plane point to, outside a solid.
    Front,
    /// What lies behind the tool.
    Behind,
}

/// Where the origin of a Surface Sketch lies on its Faces: the place that goes to (0, 0) of the sketch.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
#[ts(export)]
pub enum SurfaceOrigin {
    /// A place on a Face, as the kernel reports it for an existing sketch.
    Place {
        /// The index of the Face among the Faces of the sketch.
        face: u32,
        /// The parameters (u, v) on its Surface.
        uv: [f64; 2],
        /// Per direction (u, v) the range of the data of the Surface in which the parameter keeps its share when the
        /// Surface is replaced upstream; none where it keeps its value.
        ranges: [Option<[f64; 2]>; 2],
    },
    /// The place of a Face nearest to a point, e.g. the point of the Face under the pointer where the user opened the
    /// sketch.
    Near {
        /// The index of the Face among the Faces of the sketch.
        face: u32,
        /// The point in the coordinates of the part.
        point: [f64; 3],
    },
}

/// The plane something stands on: the plane a sketch lies on, or the plane a construction plane is offset from.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
#[ts(export, concrete(R = NameId))]
pub enum PlaneChoice<R = NameId> {
    /// One of the three base planes through the origin.
    Base {
        /// Which plane.
        plane: BasePlane,
    },
    /// A planar face or a construction plane.
    On {
        /// The face, or the plane feature of the construction plane.
        reference: R,
    },
}

impl PlaneChoice {
    /// The face or construction plane chosen; none for a base plane.
    ///
    /// # Returns
    /// The name of the object, which the session resolves; none for a base plane, which is a value.
    ///
    /// # Examples
    /// ```
    /// use pm_protocol::NameId;
    /// use pm_protocol::feature::{BasePlane, PlaneChoice};
    ///
    /// assert_eq!(PlaneChoice::On { reference: NameId(4) }.reference(), Some(NameId(4)));
    /// assert_eq!(PlaneChoice::Base { plane: BasePlane::Top }.reference(), None);
    /// ```
    pub fn reference(&self) -> Option<NameId> {
        match self {
            PlaneChoice::Base { .. } => None,
            PlaneChoice::On { reference } => Some(*reference),
        }
    }
}

/// A point something passes through.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
#[ts(export, concrete(R = NameId))]
pub enum PointChoice<R = NameId> {
    /// The origin of the world.
    Origin,
    /// A vertex, a point of a sketch or a construction point.
    On {
        /// The vertex or the point.
        reference: R,
    },
}

impl PointChoice {
    /// The vertex, point of a sketch or construction point chosen; none for the origin, which is a value.
    ///
    /// # Examples
    /// ```
    /// use pm_protocol::NameId;
    /// use pm_protocol::feature::PointChoice;
    ///
    /// assert_eq!(PointChoice::On { reference: NameId(2) }.reference(), Some(NameId(2)));
    /// assert_eq!(PointChoice::Origin.reference(), None);
    /// ```
    pub fn reference(&self) -> Option<NameId> {
        match self {
            PointChoice::Origin => None,
            PointChoice::On { reference } => Some(*reference),
        }
    }
}

/// The size of a helix by two of its pitch (the rise per revolution), its height and its number of revolutions; the
/// third follows from them.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
#[ts(export)]
pub enum HelixSize {
    /// The pitch and the revolutions: the height is pitch · revolutions.
    PitchRevolutions {
        /// The rise per revolution, in mm.
        pitch: f64,
        /// The number of revolutions, not necessarily whole.
        revolutions: f64,
    },
    /// The height and the revolutions: the pitch is height / revolutions.
    HeightRevolutions {
        /// The rise from the start to the end along the axis, in mm.
        height: f64,
        /// The number of revolutions, not necessarily whole.
        revolutions: f64,
    },
    /// The height and the pitch: the revolutions are height / pitch.
    HeightPitch {
        /// The rise from the start to the end along the axis, in mm.
        height: f64,
        /// The rise per revolution, in mm.
        pitch: f64,
    },
}

/// How a construction point is made.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
#[ts(export, concrete(R = NameId))]
pub enum PointDefinition<R = NameId> {
    /// On a curve, at a share of its length from its start.
    OnCurve {
        /// An edge or an entity of a sketch. None while a draft awaits it.
        curve: Option<R>,
        /// The share of the length from the start of the curve, from 0 to 1; 0.5 is its middle by length.
        share: f64,
    },
}

impl PointDefinition {
    /// The objects the definition refers to, in the order of its fields.
    ///
    /// # Examples
    /// ```
    /// use pm_protocol::NameId;
    /// use pm_protocol::feature::PointDefinition;
    ///
    /// let on = PointDefinition::OnCurve { curve: Some(NameId(3)), share: 0.5 };
    /// assert_eq!(on.references(), vec![NameId(3)]);
    /// assert!(PointDefinition::OnCurve { curve: None, share: 0.5 }.references().is_empty());
    /// ```
    pub fn references(&self) -> Vec<NameId> {
        match self {
            PointDefinition::OnCurve { curve, .. } => curve.iter().copied().collect(),
        }
    }
}

/// How a construction plane is made.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
#[ts(export, concrete(R = NameId, N = NameId))]
pub enum PlaneDefinition<R = NameId, N = NameId> {
    /// Parallel to a plane, moved along its normal.
    Offset {
        /// The plane it is parallel to.
        base: PlaneChoice<R>,
        /// How far along the normal of `base`, in millimetres, at least 0.
        distance: f64,
        /// Move against the normal of `base` instead of along it; the distance has no sign.
        reverse: bool,
    },
    /// Parallel to a plane, through a point.
    ThroughPoint {
        /// The plane it is parallel to.
        base: PlaneChoice<R>,
        /// The point it passes through.
        point: PointChoice<R>,
    },
    /// Through three points; their order decides the side of the normal.
    ThreePoints {
        /// The points.
        points: [PointChoice<R>; 3],
    },
    /// Perpendicular to a line, through a point.
    NormalToLine {
        /// A straight edge or line of a sketch, or a circle, an arc or a face of revolution for its axis. None while a
        /// draft awaits it.
        line: Option<R>,
        /// The point it passes through.
        point: PointChoice<R>,
    },
    /// Perpendicular to a curve at the place nearest to a point, through that point.
    NormalToCurve {
        /// An edge or an entity of a sketch. None while a draft awaits it.
        curve: Option<R>,
        /// The point it passes through.
        point: PointChoice<R>,
    },
    /// The plane curves lie in together; of curves that are not quite flat the one they come nearest to, with a warning.
    OfCurves {
        /// Edges, entities of a sketch or construction curves, at least one.
        curves: Vec<R>,
    },
    /// In the middle of objects.
    Middle {
        /// Of what.
        of: PlaneMiddle<R>,
    },
    /// Through a line, at an angle about it.
    AtAngle {
        /// An axis of the world, or an object that gives a line: a straight edge or line of a sketch, a circle or an
        /// arc for its axis, a face of revolution for its axis. None while a draft awaits it.
        line: Option<AxisChoice<R, N>>,
        /// What the angle is measured from; without it a plane that depends on the line alone.
        from: Option<AngleFrom<R>>,
        /// The angle in radians, about the line as its direction says.
        angle: f64,
        /// Turn the other way.
        reverse: bool,
    },
    /// A plane given as a value, made from no object of the part, e.g. the plane of a face of another component taken
    /// while the part is edited in its assembly. It follows nothing.
    Fixed {
        /// A point of the plane, in the coordinates of the part.
        point: [f64; 3],
        /// The unit normal of the plane.
        normal: [f64; 3],
    },
}

/// An object picked for a construction plane, before it is known which part it plays in it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum PlanePick {
    /// A base plane.
    Base {
        /// Which plane.
        plane: BasePlane,
    },
    /// The origin of the world.
    Origin,
    /// An object of the model, of any kind.
    On {
        /// The object.
        reference: NameId,
    },
}

/// What a construction plane lies in the middle of.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
#[ts(export, concrete(R = NameId))]
pub enum PlaneMiddle<R = NameId> {
    /// Between two planes.
    Planes {
        /// The plane whose normal counts.
        first: PlaneChoice<R>,
        /// The other plane.
        second: PlaneChoice<R>,
        /// Of crossing planes the other of their two bisecting planes.
        other_bisector: bool,
    },
    /// Perpendicular to a line through its middle.
    Line {
        /// A straight edge or line of a sketch. None while a draft awaits it.
        line: Option<R>,
    },
    /// Perpendicular to the way between two points through its middle.
    Points {
        /// The point it comes from.
        first: PointChoice<R>,
        /// The point it goes to.
        second: PointChoice<R>,
    },
}

/// What the angle of a plane about a line is measured from.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
#[ts(export, concrete(R = NameId))]
pub enum AngleFrom<R = NameId> {
    /// From a plane.
    Plane {
        /// The plane.
        plane: PlaneChoice<R>,
    },
    /// From a point.
    Point {
        /// The point.
        point: PointChoice<R>,
    },
    /// From a second line.
    Line {
        /// A straight edge or line of a sketch, or a circle, an arc or a face of revolution for its axis.
        line: R,
    },
}

/// The choice of a direction or an axis of a pattern, a transform or an extrusion: a base axis or an object of the
/// model.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
#[ts(export, concrete(R = NameId, N = NameId))]
pub enum AxisChoice<R = NameId, N = NameId> {
    /// One of the axes of the world through the origin.
    Base {
        /// Which axis.
        axis: BaseAxis,
    },
    /// An edge, a line, circle or arc of a sketch, a face, a construction plane or a sketch: a line gives its
    /// direction, a circle and a face of revolution their axis, a planar face, a plane and a sketch their normal.
    On {
        /// The object.
        reference: R,
    },
    /// A dimension of a sketch: a distance gives the line it measures along, an angle, a radius or a diameter the line
    /// through its vertex or centre along the normal of the sketch.
    Dimension {
        /// The constraint of the dimension.
        dimension: N,
    },
}

impl AxisChoice {
    /// The object chosen; none for a base axis.
    ///
    /// # Examples
    /// ```
    /// use pm_protocol::NameId;
    /// use pm_protocol::feature::{AxisChoice, BaseAxis};
    ///
    /// assert_eq!(AxisChoice::On { reference: NameId(4) }.reference(), Some(NameId(4)));
    /// assert_eq!(AxisChoice::Base { axis: BaseAxis::Z }.reference(), None);
    /// ```
    pub fn reference(&self) -> Option<NameId> {
        match self {
            AxisChoice::Base { .. } | AxisChoice::Dimension { .. } => None,
            AxisChoice::On { reference } => Some(*reference),
        }
    }

    /// The name the choice holds: the object or the dimension; none for a base axis.
    ///
    /// # Examples
    /// ```
    /// use pm_protocol::NameId;
    /// use pm_protocol::feature::AxisChoice;
    ///
    /// assert_eq!(AxisChoice::Dimension { dimension: NameId(5) }.name(), Some(NameId(5)));
    /// ```
    pub fn name(&self) -> Option<NameId> {
        match self {
            AxisChoice::Base { .. } => None,
            AxisChoice::On { reference } => Some(*reference),
            AxisChoice::Dimension { dimension } => Some(*dimension),
        }
    }
}

/// The axes of the world.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[ts(export)]
pub enum BaseAxis {
    /// The x axis.
    X,
    /// The y axis.
    Y,
    /// The z axis.
    Z,
}

/// One direction of a linear pattern.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
#[ts(export, concrete(R = NameId, N = NameId))]
pub struct LinearDirection<R = NameId, N = NameId> {
    /// Where the direction runs.
    pub direction: AxisChoice<R, N>,
    /// Reverses the direction.
    pub flip: bool,
    /// The distance between neighbouring instances, in mm; above 0. Up to a reference only if it is the number given.
    pub spacing: f64,
    /// The number of instances along the direction, the bodies themselves included; at least 1. Up to a reference
    /// only if it is the number given.
    pub count: u32,
    /// Up to a reference: the last instance lies at the reference less an offset, and the number not given follows;
    /// none for spacing and instances as given.
    pub up_to: Option<UpTo<R>>,
    /// Vary sketch: with a dimension as the direction, every instance solves its sketch again with the dimension
    /// larger by its distance instead of moving it.
    pub vary_sketch: bool,
    /// The increment of the spacing from one pair of neighbours to the next, in mm; 0 for none. Only with spacing and
    /// instances.
    pub increment: f64,
}

/// Where the last instance of a linear direction lies: at a reference, less an offset.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
#[ts(export, concrete(R = NameId))]
pub struct UpTo<R = NameId> {
    /// A vertex or a point of a sketch, a planar face or a construction plane.
    pub reference: R,
    /// The distance of the last instance from the reference, in mm, 0 or above.
    pub offset: f64,
    /// Takes the offset beyond the reference.
    pub reverse_offset: bool,
    /// Which number of the direction is given.
    pub given: UpToGiven,
    /// The point of the seed the length is measured from, a vertex or a point of a sketch; none for the centre of the
    /// box of the seed.
    pub from: Option<R>,
}

/// Which number of a direction up to a reference is given.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum UpToGiven {
    /// The spacing; the count follows.
    Spacing,
    /// The count; the spacing follows.
    Count,
}

/// How the instances of an arm of a circular pattern are spaced.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
#[ts(export)]
pub enum AngularSpacing {
    /// The angle between neighbouring instances.
    Instance {
        /// In rad; above 0.
        angle: f64,
    },
    /// The instances spread evenly over a total angle, the last at its end; over a full turn they divide it into
    /// equal parts.
    Equal {
        /// In rad; above 0, at most a full turn.
        total: f64,
    },
}

/// One arm of a circular pattern.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
#[ts(export)]
pub struct CircularDirection {
    /// How the instances are spaced.
    pub spacing: AngularSpacing,
    /// The number of instances in the arm, the bodies themselves included; at least 1.
    pub count: u32,
    /// The increment of the angle from one pair of neighbours to the next, in rad; 0 for none. Only with instance
    /// spacing.
    pub increment: f64,
}

/// The second arm of a circular pattern.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
#[ts(export)]
pub enum CircularSecond {
    /// The spacing and count of the first arm.
    Symmetric,
    /// A spacing and count of its own.
    Own {
        /// The arm.
        direction: CircularDirection,
    },
}

/// What a pattern or a mirror copies.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", deny_unknown_fields)]
#[ts(export, concrete(R = NameId, N = NameId))]
pub enum Seed<R = NameId, N = NameId> {
    /// Bodies, solids or sheets, each copied; the copies of all instances are the tools of `operation`.
    Bodies {
        /// The bodies.
        bodies: Vec<R>,
        /// What happens to the copies, as to the bodies an extrusion makes: each a body of its own, or all united
        /// with, subtracted from or intersected with the bodies of the scope. Merge solids of a mirror is `add` with
        /// the bodies as the scope. Any operation but `newBody` takes solids.
        operation: ToolOperation<R>,
    },
    /// Features before the pattern or the mirror, regenerated again for every copy in the order of the part; with
    /// Geometry pattern what they built copied instead.
    Features {
        /// The features.
        features: Vec<N>,
        /// Geometry pattern: the tools the features built are copied and applied with the operation of each feature,
        /// and only the features that build no tools are regenerated again on the copies.
        geometry: bool,
    },
    /// Construction planes, each copied as a construction plane of its own.
    Planes {
        /// The planes, by the names of their plane features.
        planes: Vec<R>,
    },
}

impl Seed {
    /// The names the seed refers to: the bodies and the scope of their operation, the features or the planes.
    ///
    /// # Examples
    /// ```
    /// use pm_protocol::NameId;
    /// use pm_protocol::feature::{Seed, ToolOperation};
    ///
    /// assert_eq!(Seed::Features { features: vec![NameId(4)], geometry: false }.names(), [NameId(4)]);
    /// let operation = ToolOperation::Add { scope: vec![NameId(2)] };
    /// assert_eq!(Seed::Bodies { bodies: vec![NameId(1)], operation }.names(), [NameId(1), NameId(2)]);
    /// ```
    pub fn names(&self) -> Vec<NameId> {
        match self {
            Seed::Bodies { bodies, operation } => bodies.iter().chain(operation.scope()).copied().collect(),
            Seed::Features { features, .. } => features.clone(),
            Seed::Planes { planes } => planes.clone(),
        }
    }
}

/// The index of an instance of a pattern: its place along the first and along the second direction, each counted
/// from 1 at the bodies themselves.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(deny_unknown_fields)]
#[ts(export)]
pub struct InstanceIndex {
    /// Along the first direction or arm.
    pub first: u32,
    /// Along the second direction or arm.
    pub second: u32,
}

/// Where the UI shows an instance of a pattern, of a feature or in a sketch, for the user to pick it as one to skip:
/// every instance but the seed, skipped ones included.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[ts(export)]
pub struct InstanceMarkerView {
    /// The index of the instance.
    pub index: InstanceIndex,
    /// The centre of the box of the bodies moved by the motion of the instance; in a sketch the point its step starts
    /// at, moved so, in the coordinates of the sketch.
    pub position: [f64; 3],
}

/// A piece of sheets that cut each other, or a region that sheets enclose, for the UI to show it and for the user to
/// pick it.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[ts(export)]
pub struct TrimPieceView {
    /// The name a pick of it goes by; no object of the part carries it.
    pub piece: NameId,
    /// The sheet it is a piece of; none for a region.
    pub sheet: Option<NameId>,
    /// A point inside it, in mm.
    pub position: [f64; 3],
    /// Whether it is picked, by its own name or by that of a piece it was cut from.
    pub picked: bool,
}

/// Which heights over the plane of a projection of curves count.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum ProjectionSense {
    /// Every height: the Faces on both sides of the plane.
    Both,
    /// The heights along the normal of the plane.
    Along,
    /// The heights against the normal of the plane.
    Against,
}

/// The rebuild of a projection: per run between its corners, its ends held, as B-splines of a degree within a
/// tolerance.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
#[ts(export)]
pub struct ProjectionRebuild {
    /// The degree, from 2 to the highest degree of the kernel.
    pub degree: u32,
    /// The largest distance of the rebuilt curve from the exact one, in millimetres; above the linear resolution.
    pub tolerance: f64,
}

/// How an Edit Curve rebuilds its base from its input.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
#[ts(export)]
pub struct CurveRebuild {
    /// The degree, from 2 to the highest degree of the kernel.
    pub degree: u32,
    /// By a number of control points or within a tolerance.
    pub method: RebuildMethod,
    /// The base starts and ends where the input does.
    pub hold_ends: bool,
    /// The base leaves and reaches its ends along the tangents of the input there.
    pub hold_tangents: bool,
    /// The corners of the input stay corners of the base, through which it passes.
    pub keep_corners: bool,
}

/// How many control points a rebuild has.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
#[ts(export)]
pub enum RebuildMethod {
    /// This number.
    Count {
        /// The number of control points.
        count: u32,
    },
    /// The fewest within this largest distance from the input, in millimetres.
    Tolerance {
        /// The tolerance.
        tolerance: f64,
    },
}

/// A move of a control point of the base of an Edit Curve.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
#[ts(export, concrete(R = NameId))]
pub struct ControlMove<R = NameId> {
    /// The index of the control point the move was made on, below `of`.
    pub index: u32,
    /// The number of control points of the base when the move was made.
    pub of: u32,
    /// The share of that control point then, from 0 to 1, as the kernel reported it: where the move acts when the
    /// number of control points changed.
    pub share: f64,
    /// The axes of the offset.
    pub frame: MoveFrame,
    /// The offset: x, y, z in the frame of the world; along the tangent, the normal and the binormal in the frame of
    /// the curve. In millimetres.
    pub offset: [f64; 3],
    /// The point the control point is placed at, plus the offset: a vertex, a point of a sketch, a construction point
    /// or a point of a curve; none to move it from where it is.
    pub to: Option<R>,
    /// The weight of the control point, positive; none for 1.
    pub weight: Option<f64>,
    /// The move acts; an inactive one keeps its data.
    pub active: bool,
}

/// The axes of the offset of a move of a control point.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[ts(export)]
pub enum MoveFrame {
    /// The axes of the world.
    World,
    /// The tangent, the normal and the binormal of the base at the control point.
    Curve,
}

/// The control points of an Edit Curve, as its page and its handles show them.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct EditCurveView {
    /// The degree of the base.
    pub degree: u32,
    /// The control points of the base, in world coordinates.
    pub base: Vec<[f64; 3]>,
    /// The control points after the moves and the flattening.
    pub points: Vec<[f64; 3]>,
    /// The weight of each control point.
    pub weights: Vec<f64>,
    /// The share of each control point, from 0 to 1: what a move made on it keeps.
    pub shares: Vec<f64>,
    /// The frame of the base at each control point: its tangent, normal and binormal, unit vectors.
    pub frames: Vec<[[f64; 3]; 3]>,
    /// Per move, the control point it acts on and whether the place decided it (the number of control points changed
    /// since it was made).
    pub moves: Vec<MoveTargetView>,
    /// The indices of the control points at kept corners.
    pub corners: Vec<u32>,
    /// The largest distance between the base and the input, in millimetres.
    pub base_deviation: f64,
    /// The largest distance of the edited curve from the input, in millimetres.
    pub edited_deviation: f64,
    /// The distance of the edited curve from the input at places along it, in order: for its colours.
    pub deviations: Vec<DeviationView>,
    /// A rebuild within a tolerance reached it.
    pub reached: bool,
}

/// The control point a move acts on.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct MoveTargetView {
    /// Its index.
    pub point: u32,
    /// The number of control points changed since the move was made, and the nearest share decided.
    pub by_place: bool,
}

/// The distance of a curve from another at a place on it.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct DeviationView {
    /// The place, in world coordinates.
    pub at: [f64; 3],
    /// The distance, in millimetres.
    pub deviation: f64,
}

/// The fit of a rebuilt curve: the number of control points of its B-splines and their largest distance from the
/// curves they were rebuilt from.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct CurveFitView {
    /// The number of control points.
    pub count: u32,
    /// The largest distance, in millimetres.
    pub deviation: f64,
}

/// What a changed or inserted curve feature reports for its page, from its curve in the state after it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct CurvePreviewView {
    /// The number of pieces of the curve.
    pub pieces: u32,
    /// The number of its joints that are corners.
    pub corners: u32,
    /// Its length in millimetres; none where it cannot be measured.
    pub length: Option<f64>,
    /// It returns to its start.
    pub closed: bool,
    /// The direction of a projection with the place on its source to draw it at; none for other curve features and
    /// where the source or its plane does not resolve.
    pub direction: Option<DirectionMarkerView>,
    /// The fit of a rebuilt curve; none for an exact one and where the curve fails.
    pub fit: Option<CurveFitView>,
    /// The control points of an Edit Curve; none for other curve features and where it fails.
    pub edit: Option<EditCurveView>,
}

/// A direction drawn as an arrow at a place.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct DirectionMarkerView {
    /// Where the arrow starts, in world coordinates.
    pub at: [f64; 3],
    /// The unit direction it points to.
    pub direction: [f64; 3],
}

/// The base planes.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[ts(export)]
pub enum BasePlane {
    /// Normal Z, x = X, y = Y.
    Top,
    /// Normal −Y, x = X, y = Z.
    Front,
    /// Normal X, x = Y, y = Z.
    Right,
}

/// How far an extrusion goes.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
#[ts(export, concrete(R = NameId))]
pub enum ExtrudeExtent<R = NameId> {
    /// From the sketch in the direction of extrusion.
    OneSide {
        /// Where it ends.
        end: EndCondition<R>,
    },
    /// `first` in the direction of extrusion, `second` against it.
    TwoSides {
        /// The end in the direction of extrusion.
        first: EndCondition<R>,
        /// The end against it.
        second: EndCondition<R>,
    },
    /// Half of `length` on each side of the sketch.
    Symmetric {
        /// The total length in millimetres, greater than 0.
        length: f64,
    },
}

/// Where an extrusion starts: the plane its profile is moved into before it is extruded.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
#[ts(export)]
pub enum ExtrudeStart {
    /// In the plane of the sketch.
    Sketch,
    /// In the plane parallel to the sketch at `distance` along the direction of extrusion.
    Offset {
        /// The distance in millimetres along the direction of extrusion, behind the sketch where negative; finite.
        distance: f64,
    },
}

/// The draft of one side of an extrusion: as the side goes away from the start plane, the boundary of the profile moves
/// in its plane, perpendicular to itself, by the distance times the tangent of the angle.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
#[ts(export)]
pub struct Draft {
    /// The angle between the side faces and the direction of extrusion, in radians, between 0 and a right angle.
    pub angle: f64,
    /// The profile grows with the distance from the start plane (draft outward); it shrinks otherwise.
    pub outward: bool,
}

/// How far a revolution turns.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
#[ts(export)]
pub enum RevolveExtent {
    /// From the sketch in the direction of the turn.
    OneSide {
        /// The angle in radians, greater than 0, at most 2π (a full turn).
        angle: f64,
    },
    /// `first` in the direction of the turn, `second` against it.
    TwoSides {
        /// The angle in the direction of the turn, in radians, greater than 0.
        first: f64,
        /// The angle against it, in radians, greater than 0.
        second: f64,
    },
    /// Half of `angle` on each side of the sketch.
    Symmetric {
        /// The total angle in radians, greater than 0, at most 2π.
        angle: f64,
    },
}

/// Where one side of an extrusion ends. An end up to an object has an offset: the side ends at the object moved by
/// the offset along the side towards the start, beyond the object where it is negative.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
#[ts(export, concrete(R = NameId))]
pub enum EndCondition<R = NameId> {
    /// At a distance from the start along the side.
    Blind {
        /// The distance in millimetres, greater than 0.
        length: f64,
    },
    /// At the plane through a vertex or a point of a sketch, parallel to the sketch.
    UpToVertex {
        /// The vertex or the point of a sketch.
        vertex: R,
        /// How far the end lies before the object, in millimetres along the side; finite, 0 at the object.
        offset: f64,
    },
    /// At the surface of a face, a base plane or a construction plane, extended as far as the profile needs: parallel
    /// to the sketch at its distance, otherwise in a cap on the surface.
    UpToFace {
        /// The face (planar or curved), base plane or construction plane.
        face: PlaneChoice<R>,
        /// How far the end lies before the object, as for a vertex.
        offset: f64,
    },
    /// At the faces of the solids of the part the profile meets next, beyond the sketch.
    UpToNext {
        /// How far the end lies before the faces, as for a vertex.
        offset: f64,
    },
    /// At the faces of one solid the profile meets next.
    UpToBody {
        /// The body.
        body: R,
        /// How far the end lies before the faces, as for a vertex.
        offset: f64,
    },
    /// Through every body the extrusion acts on (those of the scope, for a new body every body of the part), a
    /// little beyond the far side of their box; the kernel derives the length at every regeneration.
    ThroughAll,
}

/// How the profile of a sweep moves along the path.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum SweepOrientation {
    /// It turns with the path, in the place relative to it in which it is drawn.
    #[default]
    FollowsPath,
    /// It keeps its direction in space: every point of it runs along the path moved to it.
    Kept,
}

/// What an extrusion, a revolution or a sweep builds from its profile: the dimension of what it sweeps decides the
/// kind of its bodies.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
#[ts(export, concrete(R = NameId))]
pub enum ProfileResult<R = NameId> {
    /// Solids from the areas of the regions of the profile, and what happens to them. A curve in the profile bounds
    /// no area and fails the feature.
    Solid {
        /// What happens to the solids.
        operation: ToolOperation<R>,
    },
    /// Solids from the wall of the contours of the profile (its regions and its curves), and what happens to them. A
    /// loft has no wall and fails with one.
    Thin {
        /// What happens to the solids.
        operation: ToolOperation<R>,
        /// The thickness of the wall on each side of the contours.
        wall: ThinWallSpec,
    },
    /// Sheets from the contours of the profile, each a new body: the boundaries of its regions, and its curves, which
    /// form chains where they share a point.
    Surface,
}

impl ProfileResult {
    /// The bodies of the scope of a solid ([`ToolOperation::scope`]); none for a surface, whose sheets are new bodies.
    ///
    /// # Returns
    /// The names of the bodies.
    ///
    /// # Examples
    /// ```
    /// use pm_protocol::feature::ProfileResult;
    ///
    /// assert!(ProfileResult::Surface.scope().is_empty());
    /// ```
    pub fn scope(&self) -> &[NameId] {
        match self {
            ProfileResult::Solid { operation } | ProfileResult::Thin { operation, .. } => operation.scope(),
            ProfileResult::Surface => &[],
        }
    }
}

/// The thickness of a wall on each side of its contours, in millimetres, each above 0. The front of a contour lies
/// right of it seen from the normal of its sketch: away from a region for the outline of a region.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
#[ts(export)]
pub enum ThinWallSpec {
    /// The whole thickness in front of the contours.
    Front {
        /// The thickness.
        thickness: f64,
    },
    /// The whole thickness behind the contours.
    Back {
        /// The thickness.
        thickness: f64,
    },
    /// Half the thickness on each side.
    Symmetric {
        /// The whole thickness.
        thickness: f64,
    },
    /// A thickness of its own on each side.
    TwoSides {
        /// The thickness in front.
        front: f64,
        /// The thickness behind.
        back: f64,
    },
}

/// What happens to the bodies an extrusion, a revolution, a sweep or a loft makes.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
#[ts(export, concrete(R = NameId))]
pub enum ToolOperation<R = NameId> {
    /// Each becomes a body of its own.
    NewBody,
    /// They are united with the bodies of the scope.
    Add {
        /// The bodies.
        scope: Vec<R>,
    },
    /// They are subtracted from the bodies of the scope (a cut).
    Remove {
        /// The bodies.
        scope: Vec<R>,
    },
    /// Of the bodies of the scope, what lies in them remains.
    Intersect {
        /// The bodies.
        scope: Vec<R>,
    },
}

impl EndCondition {
    /// The object the end refers to: the vertex, the face or construction plane, the body; none for the others and a
    /// base plane.
    ///
    /// # Returns
    /// The name of the object; none for an end without one.
    ///
    /// # Examples
    /// ```
    /// use pm_protocol::NameId;
    /// use pm_protocol::feature::EndCondition;
    ///
    /// assert_eq!(EndCondition::UpToBody { body: NameId(7), offset: 0.0 }.reference(), Some(NameId(7)));
    /// assert_eq!(EndCondition::UpToNext { offset: 2.0 }.reference(), None);
    /// ```
    pub fn reference(&self) -> Option<NameId> {
        match self {
            EndCondition::UpToVertex { vertex, .. } => Some(*vertex),
            EndCondition::UpToFace { face, .. } => face.reference(),
            EndCondition::UpToBody { body, .. } => Some(*body),
            EndCondition::Blind { .. } | EndCondition::UpToNext { .. } | EndCondition::ThroughAll => None,
        }
    }
}

impl ToolOperation {
    /// The bodies of the scope, empty for a new body.
    pub fn scope(&self) -> &[NameId] {
        match self {
            ToolOperation::NewBody => &[],
            ToolOperation::Add { scope } | ToolOperation::Remove { scope } | ToolOperation::Intersect { scope } => {
                scope
            }
        }
    }
}

/// What a boolean feature does with which bodies.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
#[ts(export, concrete(R = NameId))]
pub enum BooleanOperation<R = NameId> {
    /// All bodies united; at least two.
    Unite {
        /// The bodies.
        bodies: Vec<R>,
    },
    /// The tools subtracted from every target.
    Subtract {
        /// The bodies material is removed from.
        targets: Vec<R>,
        /// The bodies removed from every target.
        tools: Vec<R>,
        /// The tools stay as bodies.
        keep_tools: bool,
    },
    /// What lies in all bodies; at least two.
    Intersect {
        /// The bodies.
        bodies: Vec<R>,
    },
}

/// How many uniform spans the nets of a Freeform have.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(untagged, deny_unknown_fields)]
#[ts(export)]
pub enum FreeformSpans {
    /// These numbers along U and along V, from 1; one at a degree below 3.
    Fixed([u32; 2]),
    /// Per net the fewest that keep it within a distance of its face, its rows of control points in order and its held
    /// edges in place. Once a net was shaped by an entry, a layer or a stroke, it keeps the spans of the net the first of
    /// them was made on.
    Tolerance {
        /// The largest distance of a net from its face, in millimetres.
        tolerance: f64,
    },
}

/// The condition a Freeform asks for edges.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
#[ts(export, concrete(R = NameId))]
pub struct FreeformEdgeSpec<R = NameId> {
    /// The edges, by a reference to an edge.
    pub edge: R,
    /// The continuity they keep to the face beside them, or to that of their target; none for free, which only an open
    /// edge may be.
    pub condition: Option<ContinuityLevel>,
    /// The edge they are brought to, only for open edges; none to leave them where they are.
    #[serde(default = "Option::default", skip_serializing_if = "Option::is_none")]
    #[ts(optional)]
    pub target: Option<FreeformTargetSpec<R>>,
    /// The length of the derivative across, against the one the face has: above 0, 1 to leave it.
    #[serde(default = "one", skip_serializing_if = "is_one")]
    #[ts(optional, as = "Option<f64>")]
    pub tension: f64,
    /// How far the third row slides along the derivative across, in distances of the first two rows; 0 to leave it.
    #[serde(default, skip_serializing_if = "is_zero")]
    #[ts(optional, as = "Option<f64>")]
    pub fullness: f64,
    /// The number of rows behind the held ones that follow them.
    #[serde(default, skip_serializing_if = "is_none_of_them")]
    #[ts(optional, as = "Option<u32>")]
    pub blend: u32,
}

/// The edge an edge of a Freeform is brought to.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
#[ts(export, concrete(R = NameId))]
pub struct FreeformTargetSpec<R = NameId> {
    /// The edge, on no face of the Freeform.
    pub edge: R,
    /// Which part of it.
    pub part: FreeformTargetPart,
}

/// The part of a target edge an edge of a Freeform comes to lie on.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum FreeformTargetPart {
    /// All of it, end to end.
    Whole,
    /// The part between the points nearest to the ends of the edge.
    Beside,
}

/// The displacements of all control points of the net of a face of a Freeform.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
#[ts(export)]
pub struct FreeformLayerSpec {
    /// The index of the face in the faces of the feature.
    pub face: u32,
    /// The degree of the net it was made on, along U and V.
    pub degree: [u32; 2],
    /// The spans of the net it was made on, along U and V.
    pub spans: [u32; 2],
    /// Per control point (i, j) of that net, at i · (degree V + spans V) + j, its displacement along U on the base net,
    /// across it and along its outward normal, in millimetres.
    pub displacements: Vec<[f64; 3]>,
}

/// A change of the net of a face of a Freeform not yet summed into its layer.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
#[ts(export, concrete(R = NameId))]
pub enum FreeformStrokeSpec<R = NameId> {
    /// Control points moved.
    Move {
        /// The move, as an entry; its `enabled` does not count.
        entry: FreeformEntrySpec<R>,
    },
    /// Control points turned or stretched together about a centre.
    Transform {
        /// The index of the face in the faces of the feature.
        face: u32,
        /// The degree along U and V of the net it was made on.
        degree: [u32; 2],
        /// The spans along U and V of that net.
        spans: [u32; 2],
        /// The control points (i, j) of that net, i along U; at least one.
        points: Vec<[u32; 2]>,
        /// The axes of the motion.
        frame: FreeformFrame<R>,
        /// The control point whose axes count where those of the frame differ from one to the next.
        at: [u32; 2],
        /// The control point that is the centre; none for the middle of `points`.
        centre: Option<[u32; 2]>,
        /// The falloff in control points, not negative: the control points within it follow by a share that falls to 0.
        radius: f64,
        /// What happens to them.
        motion: FreeformMotion,
    },
    /// Control points brought to where the net runs evenly between the others.
    Even {
        /// The index of the face in the faces of the feature.
        face: u32,
        /// The degree along U and V of the net it was made on.
        degree: [u32; 2],
        /// The spans along U and V of that net.
        spans: [u32; 2],
        /// The control points (i, j) of that net, i along U.
        points: Vec<[u32; 2]>,
        /// Which part of the way they go.
        part: FreeformEvening,
        /// The share of the way, from 0 to 1.
        share: f64,
    },
}

/// What a stroke of a Freeform does to control points about a centre, in the axes of its frame.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
#[ts(export)]
pub enum FreeformMotion {
    /// They turn about an axis through the centre.
    Turn {
        /// The axis.
        axis: Coordinate,
        /// The angle in radians, counter-clockwise looking against the axis.
        angle: f64,
    },
    /// They are stretched away from the centre.
    Scale {
        /// The axis along which alone they are, what lies at right angles to it staying; none for all directions alike.
        axis: Option<Coordinate>,
        /// The factor, not negative: 1 changes nothing, 0 flattens them into the plane through the centre at right angles
        /// to the axis.
        factor: f64,
    },
}

/// Which part of the way to the even net control points go.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum FreeformEvening {
    /// All of it.
    Full,
    /// Only along the normals: the heights even out, the rows stay where they are.
    Height,
    /// Only along the surface: the rows even out, the shape stays nearly as it is.
    Flow,
}

/// What a number of a Freeform is where a file does not name it: a tension that changes nothing.
fn one() -> f64 {
    1.0
}

/// Whether a number is the one [`one`] stands for, bit for bit, for which it is left out of a file.
fn is_one(value: &f64) -> bool {
    value.to_bits() == one().to_bits()
}

/// Whether a number is 0, bit for bit, for which it is left out of a file.
fn is_zero(value: &f64) -> bool {
    value.to_bits() == 0.0_f64.to_bits()
}

/// Whether a count is 0, for which it is left out of a file.
fn is_none_of_them(count: &u32) -> bool {
    *count == 0
}

/// An entry of a Freeform: control points of a net moved together.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
#[ts(export, concrete(R = NameId))]
pub struct FreeformEntrySpec<R = NameId> {
    /// The index of the face whose net it moves in the faces of the feature.
    #[serde(default, skip_serializing_if = "is_none_of_them")]
    #[ts(optional, as = "Option<u32>")]
    pub face: u32,
    /// The degree of the net the entry was made on, along U and V.
    pub degree: [u32; 2],
    /// The spans of the net the entry was made on, along U and V.
    pub spans: [u32; 2],
    /// The picked control points (i, j) of that net, i along U.
    pub points: Vec<[u32; 2]>,
    /// The axes of the offset.
    pub frame: FreeformFrame<R>,
    /// The offset along the axes of the frame, in millimetres.
    pub offset: [f64; 3],
    /// The falloff in control points, not negative: the control points within it move by a share that falls to 0.
    pub radius: f64,
    /// The plane the entry is mirrored about; none for no mirror.
    pub symmetric: Option<PlaneChoice<R>>,
    /// The entry acts; a disabled one keeps its data.
    pub enabled: bool,
}

/// The axes of the offset of an entry of a Freeform, or of a turn or a scaling.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
#[ts(export, concrete(R = NameId))]
pub enum FreeformFrame<R = NameId> {
    /// The axes of the world.
    World,
    /// At each control point: along U on the base net, across it, and its outward normal.
    Surface,
    /// At each control point: the directions of the two rows of the net through it, along U and along V, as they run
    /// before the edit, and the outward normal of the base net.
    Rows,
    /// Axes given as directions, e.g. those of the view: the first along `x`, the second at right angles to it in the
    /// plane of both, on the side of `y`, the third x × y.
    Axes {
        /// The first direction; not zero.
        x: [f64; 3],
        /// The direction that gives the plane of the first two; not parallel to `x`.
        y: [f64; 3],
    },
    /// The x axis, the y axis and the normal of a plane.
    Plane {
        /// The plane.
        plane: PlaneChoice<R>,
    },
}

/// What a changed or inserted Freeform reports for its page and its view, per rebuilt face.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct FreeformView {
    /// The rebuilt faces, in the order of the definition; a face that is cut with its pieces, which share its name.
    pub faces: Vec<FreeformFaceView>,
    /// The cuts, those of one face in their order: a face with n cuts has n + 1 pieces.
    pub cuts: Vec<FreeformCutView>,
}

/// A cut between two pieces of a face a Freeform rebuilt.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct FreeformCutView {
    /// The face, as the definition names it.
    pub face: NameId,
    /// The edge along the cut.
    pub edge: NameId,
    /// The vertices of the face from which it runs, where the curvature of a side jumps: one or two.
    pub vertices: Vec<NameId>,
    /// The largest angle between the two nets along it, in degrees, where the edge is not smooth by the kernel's rule;
    /// none for a smooth edge.
    pub angle: Option<f64>,
    /// Whether the edge is sharp: whether that angle is beyond the one at which a net is accepted.
    pub sharp: bool,
}

/// The net of a face a Freeform rebuilt.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct FreeformFaceView {
    /// The face.
    pub face: NameId,
    /// The face of the definition by whose place entries, layers and strokes name this one; none for the pieces of a
    /// face that is cut and where a face of the definition stands for several, which take none.
    pub edited_as: Option<NameId>,
    /// The edge along which U runs.
    pub direction: NameId,
    /// The number of control points along U and along V.
    pub counts: [u32; 2],
    /// The degree of the net along U and along V.
    pub degree: [u32; 2],
    /// The number of its spans along U and along V, as asked or as its tolerance found it.
    pub spans: [u32; 2],
    /// The largest distance of the base net from the face before the rebuild, in millimetres.
    pub base_deviation: f64,
    /// The control points of the net after the entries, in world coordinates, row by row: (i, j) at i · counts[1] + j.
    pub nodes: Vec<[f64; 3]>,
    /// The control points of the base net, before the entries, in the same order.
    pub base: Vec<[f64; 3]>,
    /// Per control point whether a held edge binds it: it does not move. Where the face came off its body only an edge
    /// along which it continues itself does.
    pub bound: Vec<bool>,
    /// Per control point the frame of the base net there: along U, across it, the outward normal, unit vectors.
    pub frames: Vec<[[f64; 3]; 3]>,
    /// Per control point the axes along its rows: the directions of the row through it along U and of the one along V, as
    /// they run through `nodes`, and the outward normal of the base net, unit vectors; the two directions need not stand
    /// at right angles.
    pub rows: Vec<[[f64; 3]; 3]>,
    /// The edges of the face in the order of its sides, with their conditions, as the definition names them: a part of
    /// an edge that a cut divides is that edge. Without the cuts, which take no condition.
    pub edges: Vec<FreeformEdgeView>,
    /// Per entry of the definition what it moved; none for a disabled entry and one of another face.
    pub entries: Vec<Option<FreeformEntryView>>,
    /// The layer and the strokes of the face as one layer of its net, which gives the same net in place of both; none
    /// where it has neither.
    pub layer: Option<FreeformLayerSpec>,
    /// The share of the displacements of the last stroke that the bound control points leave, 0 to 1; none without a
    /// stroke and for one that moves nothing.
    pub stroke_kept: Option<f64>,
    /// The degree and spans of the net the face had before; none where its surface is no net.
    pub own: Option<NetSpace>,
    /// The largest distance of the new surface from the face before, in millimetres.
    pub deviation: f64,
    /// The point of the new surface where it is.
    pub deviation_at: [f64; 3],
    /// Places of an even grid over the net, each as the nearest point of the face before and the point of the net:
    /// where and to which side the net left the face. Also beyond the trims of a face on a rectangular net.
    pub needles: Vec<[[f64; 3]; 2]>,
}

/// The degree and the number of spans of a net per direction.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct NetSpace {
    /// The degree along U and V.
    pub degree: [u32; 2],
    /// The spans along U and V.
    pub spans: [u32; 2],
}

/// How far two faces are from continuing each other along an edge: the largest mismatch per level.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct FreeformJointView {
    /// The gap, in millimetres.
    pub gap: f64,
    /// The angle between the normals, in radians.
    pub angle: f64,
    /// The difference of the normal curvatures across, in 1/mm; none where a face has none (a pole).
    pub curvature: Option<f64>,
    /// The sum of the rates of the curvature into each face, in 1/mm²; none where a face has none.
    pub rate: Option<f64>,
}

/// The net with the fewest control points that stays within a tolerance of a face.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct LightestNetView {
    /// The degree and spans of the net.
    pub space: NetSpace,
    /// The edge along which U runs, by which the two directions are told apart.
    pub direction: NameId,
    /// Its largest distance from the face, in millimetres.
    pub deviation: f64,
}

/// An edge of a face that a Freeform rebuilds and the condition it is asked for, known whether or not the net can be
/// built.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct FreeformEdgeChoiceView {
    /// The edge.
    pub edge: NameId,
    /// The condition it has by default; none for free.
    pub default: Option<ContinuityLevel>,
    /// The condition asked, the default where the feature asks for none; none for free.
    pub used: Option<ContinuityLevel>,
    /// The side of the net it lies along, as in [`FreeformEdgeView::side`]; none for a face without four sides, and
    /// where the feature does not decide which of them is the first.
    pub side: Option<u32>,
}

/// An edge of a face a Freeform rebuilt, its condition and how it is met.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct FreeformEdgeView {
    /// The edge, by its name before the feature.
    pub edge: NameId,
    /// The condition it has by default; none for free.
    pub default: Option<ContinuityLevel>,
    /// The condition used; none for free.
    pub used: Option<ContinuityLevel>,
    /// The edge it is brought to; none where it stays.
    pub target: Option<NameId>,
    /// The side of the net it lies along, from which the held rows count inward: 0 is the column 0 of V, 1 the last row
    /// along U, 2 the last column, 3 the row 0. None for a free edge that lies on no side.
    pub side: Option<u32>,
    /// How far the faces are from continuing each other there, also where they came apart; none for a free edge and one
    /// held to the face before.
    pub joint: Option<FreeformJointView>,
    /// The levels of the condition that the edge misses by the kernel's rule although the net is accepted, the lowest
    /// first; none where the edge meets them all. Where the gap is more than a body may bridge (at a target, where the
    /// face came off its body, at an open edge the net does not reach) that is G0 alone.
    pub missed: Vec<MissedLevelView>,
}

/// A level of continuity that an edge misses by a little.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct MissedLevelView {
    /// The level.
    pub level: ContinuityLevel,
    /// Its largest value along the edge: the gap in mm (G0), the angle between the normals in rad (G1), the relative difference of the
    /// curvatures (G2) or of their rates (G3), as [`crate::RequestBody::Continuity`] gives them.
    pub value: f64,
}

/// What an entry of a Freeform moved.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct FreeformEntryView {
    /// The control points of the net its displacement reaches, the bound ones included, as indices of the nodes.
    pub moved: Vec<u32>,
    /// The share of its displacement that the bound control points leave, 0 to 1; none where it moves nothing.
    pub kept: Option<f64>,
    /// It was made on a net the current one does not contain and is applied as the nearest field.
    pub replaced: bool,
    /// The axes of its frame where they are the same at every control point: x, y and z of the world, the x axis, the
    /// y axis and the normal of its plane, or the axes given; none for the frame of the surface and that of the rows,
    /// which differ per control point.
    pub axes: Option<[[f64; 3]; 3]>,
}

/// A piece of the boundary of a meowNURBS fill.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
#[ts(export, concrete(R = NameId))]
pub struct MeowPieceSpec<R = NameId> {
    /// An edge of a body, a curve of a sketch or a piece of one.
    pub piece: R,
    /// The continuity with the face beside the piece; above G0 it holds only along a boundary edge of a surface body.
    pub continuity: ContinuityLevel,
}

/// Edges rounded with one size, or with courses of the cross section between control places.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
#[ts(export, concrete(R = NameId))]
pub struct FilletSet<R = NameId> {
    /// Edges, or faces whose edges are rounded.
    pub targets: Vec<R>,
    /// The size in millimetres, greater than 0, as the size kind of the fillet measures it (a radius or a chord
    /// width): the value of a run without a control place of the size.
    pub size: f64,
    /// The control places of the courses, in the order the user added them; empty for a constant set.
    pub controls: Vec<FilletControl<R>>,
}

/// A control of the courses of a set of a fillet: its place and the values of the cross section there.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
#[ts(export, concrete(R = NameId))]
pub struct FilletControl<R = NameId> {
    /// Where on the edges of the set.
    pub place: ControlPlace<R>,
    /// The size there in millimetres, at least 0; none: the course of the size has no control here.
    pub size: Option<f64>,
    /// The rho of a conic there, in (0, 1); none: the course of the rho has no control here. Kept and not read for a
    /// circular cross section.
    pub rho: Option<f64>,
}

/// A place on the edges of a set of a fillet that its courses take a value at.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
#[ts(export, concrete(R = NameId))]
pub enum ControlPlace<R = NameId> {
    /// A vertex of an edge of the set, or of an edge its run propagates to.
    Vertex {
        /// The vertex.
        vertex: R,
    },
    /// A place inside an edge: the share `fraction` of its arc length from the vertex `from`.
    Along {
        /// The edge.
        edge: R,
        /// The vertex the share is measured from, an end of the edge; none only on a ring edge, measured from the start
        /// of its curve.
        from: Option<R>,
        /// The share of the arc length, in (0, 1); on a ring edge (without `from`) in [0, 1), 0 at the start of its
        /// curve.
        fraction: f64,
    },
}

impl ControlPlace {
    /// The names of the place: its vertex, or its edge and the vertex it is measured from.
    pub fn names(&self) -> Vec<NameId> {
        match *self {
            ControlPlace::Vertex { vertex } => vec![vertex],
            ControlPlace::Along { edge, from, .. } => std::iter::once(edge).chain(from).collect(),
        }
    }
}

/// How far the move of a guide of a loft reaches across the outer loop of its sections, and how the side between the
/// guides follows them.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum GuideInfluence {
    /// To the next sharp side edge: the loop is cut there into stretches, each follows its guides by the affine map of
    /// them and keeps its sharp side edges without a guide; the default.
    #[default]
    ToNextSharp,
    /// To the next guide: every point between two guides moves by the blend of their moves, past sharp side edges;
    /// only the ends of an open contour stay.
    ToNextGuide,
}

/// How the courses of a fillet go between two control places.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum FilletTransition {
    /// Linearly in the share of the arc length between them; the default.
    #[default]
    Straight,
    /// By the cubic 3t² − 2t³ of that share, without a crease at a control place.
    Smooth,
}

/// A control place of a fillet as the preview shows it: every vertex of an edge with courses that the fillet rounds,
/// and every place inside an edge.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct ControlMarkerView {
    /// The index of the set.
    pub set: u32,
    /// The index of the control in the set placed there; none for a vertex without a control.
    pub control: Option<u32>,
    /// The point of the place.
    pub position: [f64; 3],
    /// The vertex there; none at a place inside an edge.
    pub vertex: Option<NameId>,
    /// The size there in millimetres, as the size kind of the fillet measures it.
    pub value: f64,
    /// The rho of a conic cross section there; none for the other cross sections.
    pub rho: Option<f64>,
}

/// What the preview of a fillet shows beside its parameters.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct FilletPreviewView {
    /// The control places of its courses, set by set.
    pub controls: Vec<ControlMarkerView>,
    /// For a curvature-continuous cross section, where its springs lie, set by set; empty for the other sections.
    pub springs: Vec<SpringView>,
}

/// Where the springs of a set of a curvature-continuous fillet lie, measured at the middle of its first edge.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SpringView {
    /// The index of the set.
    pub set: u32,
    /// The distance of the springs (the contact lines) from the edge in millimetres, the larger of the two sides.
    pub distance: f64,
    /// The angle between the faces of the edge there in radians, in (0, π).
    pub angle: f64,
}

/// What the size of the sets of a fillet measures.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum FilletSizeKind {
    /// The radius of the rolling ball; of a curvature-continuous section, the radius of its middle at a right angle.
    Radius,
    /// The distance between the contact lines of the round.
    ChordWidth,
}

/// Edges cut with one measure.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
#[ts(export)]
pub enum ChamferMeasure {
    /// Both offsets are the same.
    Equal {
        /// The offset from both supports in millimetres, greater than 0.
        width: f64,
    },
    /// Two offsets of their own.
    TwoOffsets {
        /// The offset from the left support in millimetres, greater than 0.
        first: f64,
        /// The offset from the right support in millimetres, greater than 0.
        second: f64,
        /// Swaps the sides.
        flip: bool,
    },
    /// One offset and the angle of the chord against the other support.
    OffsetAngle {
        /// The offset from the left support in millimetres, greater than 0.
        width: f64,
        /// The angle between the chord and the right support in radians, in (0, π/2).
        angle: f64,
        /// Swaps the sides.
        flip: bool,
    },
}

/// A set of edges of a chamfer with its measure.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
#[ts(export, concrete(R = NameId))]
pub struct ChamferSet<R = NameId> {
    /// Edges, or faces whose edges are cut.
    pub targets: Vec<R>,
    /// How far the chamfer cuts.
    pub measure: ChamferMeasure,
}

/// What a fill is faired by.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum Fairing {
    /// meowNURBS: the variation of curvature with a share of the plate, the continuity laid order by order; the
    /// default of a new fill.
    MeowNurbs,
    /// The thin plate, the default fairing of the earlier application's fill: of one chain the fill of least bending,
    /// of a ring the band of profiles from rim to rim. It takes no guides.
    ThinPlate,
}

/// What a chamfer builds at a vertex where three of its chamfers of one convexity end and every sharp edge at it is cut.
/// Where chamfers end together at any other vertex they cut each other pairwise, whatever the choice.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum ChamferCorner {
    /// A flat triangle through the points where the contact lines of the chamfers meet on the faces at the vertex; the
    /// default.
    Face,
    /// The chamfers cut each other pairwise, and the corner stays sharp.
    Mitre,
}

/// Which body the tangential edges of a fillet or chamfer with propagation are read from. The two differ where rounds
/// of different convexity meet: an edge that continues a chosen edge tangentially only over the rim of another round
/// of the same feature is a tangential edge of the body as the rounds leave it, and none of the body as given.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum PropagatesOver {
    /// The body as the rounds or chamfers of the feature leave it; the default.
    BodyAsRounded,
    /// The body as it is given to the feature: what a translated program holds. The UI keeps it on such a part and
    /// does not offer it.
    BodyAsGiven,
}

/// What a fillet does where a round overflows a sharp edge of its support, e.g. the round of the foot of a boss
/// standing nearer to the rim of the block than the radius, whose contact curve on the top runs past that rim.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum Overflow {
    /// By the convexity of the overflowed edge: it stays where it has the opposite convexity in the middle of the
    /// chain, otherwise the round runs on over it; the default.
    ByConvexity,
    /// The ball rolls along every overflowed edge, which stays; the fillet fails where it cannot.
    KeepEdge,
    /// As `KeepEdge` where a ball can keep the edge, a notch or the defaults otherwise: what a translated program holds.
    /// The UI shows it on such a part and does not offer it.
    KeepEdgeOrFallback,
    /// The round runs on along the continuation of its support over every overflowed edge and is cut off by the face
    /// behind the edge, which grows or shrinks up to it.
    KeepSurface,
}

/// The cross section of the rounds of a fillet.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
#[ts(export)]
pub enum FilletCrossSection {
    /// The arc of the rolling ball; the default.
    Circular,
    /// The conic arc between the contact points of the same ball, tangent to both faces there.
    Conic {
        /// Where its shoulder lies between the middle of the contact points (0) and the corner where the tangents meet
        /// (1), strictly between: below 1/2 an ellipse, at 1/2 a parabola, above a hyperbola.
        rho: f64,
    },
    /// Two transitions and a middle arc that meet the faces without a jump in curvature.
    Curvature {
        /// The share of the turn of the section that the transitions take, from 0.1 to 1.
        shape: f64,
        /// Whether the rate of the curvature is continuous too (G3).
        g3: bool,
    },
}

/// The shape of a hole.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
#[ts(export)]
pub struct HoleShape {
    /// The diameter of the bore in millimetres, greater than 0.
    pub diameter: f64,
    /// What widens the hole at its start.
    pub head: HoleHead,
    /// The full angle of the drill point at the bottom of a blind hole in radians, in (0, π).
    pub tip_angle: f64,
}

/// What widens a hole at its start.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
#[ts(export)]
pub enum HoleHead {
    /// Nothing.
    Plain,
    /// A wider cylinder with a flat shoulder.
    Counterbore {
        /// Its diameter in millimetres, larger than the bore.
        diameter: f64,
        /// Its depth to the shoulder in millimetres.
        depth: f64,
    },
    /// A cone from its diameter down to the bore.
    Countersink {
        /// Its diameter at the start in millimetres, larger than the bore.
        diameter: f64,
        /// Its full angle in radians, in (0, π).
        angle: f64,
    },
}

/// Where holes start.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum HoleStart {
    /// Where the axis first enters a body of the scope.
    Part,
    /// At the point in the plane of its sketch.
    Sketch,
}

/// Where holes end.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
#[ts(export)]
pub enum HoleEnd {
    /// At a depth from the start to the shoulder; the drill point lies beyond.
    Blind {
        /// The depth in millimetres, greater than 0.
        depth: f64,
    },
    /// Through every body of the scope.
    ThroughAll,
}

/// A cosmetic thread: data, not geometry.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
#[ts(export)]
pub struct Thread {
    /// The major diameter in millimetres.
    pub major_diameter: f64,
    /// The pitch in millimetres.
    pub pitch: f64,
    /// How far it runs.
    pub extent: ThreadExtent,
    /// Which standard thread it is, if chosen from a table.
    pub designation: Option<ThreadDesignation>,
}

/// How far a thread runs along its faces.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
#[ts(export)]
pub enum ThreadExtent {
    /// Over the whole length of its faces.
    Full,
    /// This far from the start of the hole.
    Depth {
        /// The depth in millimetres.
        depth: f64,
    },
}

/// A standard thread: codes of the tables.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
#[ts(export)]
pub struct ThreadDesignation {
    /// The standard.
    pub standard: ThreadStandard,
    /// The size as its standard writes it, e.g. `M4` or `#8`, shown as it is.
    pub size: String,
    /// The share of the depth of the thread a screw engages, e.g. 0.75.
    pub engagement: Option<f64>,
}

/// The standards of thread tables.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[ts(export)]
pub enum ThreadStandard {
    /// ISO metric.
    Iso,
    /// ANSI unified inch.
    Ansi,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_freeform_has_the_choice_to_cut_in_a_file_only_where_it_cuts() {
        let read = |stored: &str| serde_json::from_str::<FeatureSpec>(stored).expect("a Freeform");
        let without =
            r#"{"type":"freeform","faces":[1],"degree":[5,5],"spans":[2,2],"direction":null,"edges":[],"edits":[]}"#;
        let with = without.replace("}", r#","split":true}"#);
        assert!(matches!(read(without), FeatureSpec::Freeform { split: false, .. }));
        assert!(matches!(read(&with), FeatureSpec::Freeform { split: true, .. }));
        for stored in [without, &with] {
            assert_eq!(serde_json::to_string(&read(stored)).expect("written"), stored);
        }
        // Where it is written as off it reads as off, and is written no more.
        let off = without.replace("}", r#","split":false}"#);
        assert_eq!(serde_json::to_string(&read(&off)).expect("written"), without);
    }

    #[test]
    fn the_spans_of_a_freeform_are_two_numbers_or_a_tolerance() {
        let read = |text: &str| serde_json::from_str::<FreeformSpans>(text).ok();
        let within = FreeformSpans::Tolerance { tolerance: 0.01 };
        for (text, spans) in [
            ("[2,3]", FreeformSpans::Fixed([2, 3])),
            (r#"{"tolerance":0.01}"#, within),
        ] {
            assert_eq!(read(text), Some(spans));
            assert_eq!(
                serde_json::to_string(&spans).ok().as_deref(),
                Some(text),
                "written as it was read"
            );
        }
        for text in ["[2]", "2", "{}", r#"{"tolerance":0.01,"spans":[1,1]}"#] {
            assert_eq!(read(text), None, "{text}");
        }
    }

    #[test]
    fn the_scope_of_an_operation_is_its_bodies_and_empty_for_a_new_body() {
        let bodies = vec![NameId(3), NameId(5)];
        assert!(ToolOperation::NewBody.scope().is_empty());
        for operation in [
            ToolOperation::Add { scope: bodies.clone() },
            ToolOperation::Remove { scope: bodies.clone() },
            ToolOperation::Intersect { scope: bodies.clone() },
        ] {
            assert_eq!(operation.scope(), bodies.as_slice());
        }
    }

    #[test]
    fn an_end_refers_to_its_vertex_face_plane_or_body_and_a_base_plane_to_nothing() {
        let (a, b) = (NameId(3), NameId(5));
        assert_eq!(PlaneChoice::On { reference: a }.reference(), Some(a));
        assert_eq!(PlaneChoice::Base { plane: BasePlane::Top }.reference(), None);
        let cases = [
            (EndCondition::Blind { length: 2.0 }, None),
            (EndCondition::UpToVertex { vertex: a, offset: 0.0 }, Some(a)),
            (
                EndCondition::UpToFace {
                    face: PlaneChoice::On { reference: b },
                    offset: 1.0,
                },
                Some(b),
            ),
            (
                EndCondition::UpToFace {
                    face: PlaneChoice::Base {
                        plane: BasePlane::Front,
                    },
                    offset: 0.0,
                },
                None,
            ),
            (EndCondition::UpToNext { offset: -1.0 }, None),
            (EndCondition::UpToBody { body: b, offset: 0.0 }, Some(b)),
            (EndCondition::ThroughAll, None),
        ];
        for (end, reference) in cases {
            assert_eq!(end.reference(), reference, "{end:?}");
        }
    }

    #[test]
    fn a_revolution_without_its_axis_carries_none_on_the_wire() {
        let spec = FeatureSpec::Revolve {
            profile: vec![NameId(1)],
            axis: None,
            extent: RevolveExtent::Symmetric { angle: 1.0 },
            flip: false,
            result: ProfileResult::Solid {
                operation: ToolOperation::NewBody,
            },
        };
        let json = serde_json::to_string(&spec).expect("serializes");
        assert!(json.contains(r#""axis":null"#), "{json}");
        assert!(json.contains(r#""extent":{"type":"symmetric","angle":1.0}"#), "{json}");
        assert_eq!(serde_json::from_str::<FeatureSpec>(&json).expect("parses"), spec);
    }

    #[test]
    fn a_chamfer_carries_its_measures_on_the_wire() {
        for (measure, text) in [
            (ChamferMeasure::Equal { width: 1.5 }, r#"{"type":"equal","width":1.5}"#),
            (
                ChamferMeasure::TwoOffsets {
                    first: 1.0,
                    second: 2.0,
                    flip: true,
                },
                r#"{"type":"twoOffsets","first":1.0,"second":2.0,"flip":true}"#,
            ),
            (
                ChamferMeasure::OffsetAngle {
                    width: 1.0,
                    angle: 0.5,
                    flip: false,
                },
                r#"{"type":"offsetAngle","width":1.0,"angle":0.5,"flip":false}"#,
            ),
        ] {
            let spec = FeatureSpec::Chamfer {
                sets: vec![ChamferSet {
                    targets: vec![NameId(2)],
                    measure,
                }],
                propagate: true,
                propagates_over: PropagatesOver::BodyAsRounded,
                corner: ChamferCorner::Face,
            };
            let json = serde_json::to_string(&spec).expect("a spec serializes");
            assert_eq!(
                json,
                format!(
                    concat!(
                        r#"{{"type":"chamfer","sets":[{{"targets":[2],"measure":{text}}}],"#,
                        r#""propagate":true,"propagatesOver":"bodyAsRounded","corner":"face"}}"#
                    ),
                    text = text
                )
            );
            let back: FeatureSpec = serde_json::from_str(&json).expect("the spec reads back");
            assert_eq!(back, spec);
        }
    }

    #[test]
    fn a_hole_carries_its_shape_start_end_and_thread_on_the_wire() {
        let spec = FeatureSpec::Hole {
            locations: vec![NameId(1)],
            shape: HoleShape {
                diameter: 3.3,
                head: HoleHead::Counterbore {
                    diameter: 6.0,
                    depth: 2.0,
                },
                tip_angle: 2.0,
            },
            start: HoleStart::Part,
            end: HoleEnd::Blind { depth: 8.0 },
            flip: false,
            scope: vec![NameId(2)],
            thread: Some(Thread {
                major_diameter: 4.0,
                pitch: 0.7,
                extent: ThreadExtent::Depth { depth: 6.0 },
                designation: Some(ThreadDesignation {
                    standard: ThreadStandard::Iso,
                    size: "M4".to_string(),
                    engagement: Some(0.75),
                }),
            }),
        };
        let json = serde_json::to_string(&spec).expect("serializes");
        assert_eq!(
            json,
            concat!(
                r#"{"type":"hole","locations":[1],"shape":{"diameter":3.3,"head":{"type":"counterbore","diameter":6.0,"#,
                r#""depth":2.0},"tipAngle":2.0},"start":"part","end":{"type":"blind","depth":8.0},"flip":false,"#,
                r#""scope":[2],"thread":{"majorDiameter":4.0,"pitch":0.7,"extent":{"type":"depth","depth":6.0},"#,
                r#""designation":{"standard":"Iso","size":"M4","engagement":0.75}}}"#
            )
        );
        assert_eq!(serde_json::from_str::<FeatureSpec>(&json).expect("parses"), spec);
    }

    #[test]
    fn a_fillet_carries_its_overflow_on_the_wire() {
        for (overflow, text) in [
            (Overflow::ByConvexity, "byConvexity"),
            (Overflow::KeepEdge, "keepEdge"),
            (Overflow::KeepEdgeOrFallback, "keepEdgeOrFallback"),
            (Overflow::KeepSurface, "keepSurface"),
        ] {
            let spec = FeatureSpec::Fillet {
                sets: vec![FilletSet {
                    targets: vec![NameId(2)],
                    size: 1.5,
                    controls: Vec::new(),
                }],
                size_kind: FilletSizeKind::Radius,
                propagate: true,
                propagates_over: PropagatesOver::BodyAsRounded,
                overflow,
                cross_section: FilletCrossSection::Circular,
                transition: FilletTransition::Straight,
            };
            let json = serde_json::to_string(&spec).expect("serializes");
            assert_eq!(
                json,
                format!(
                    concat!(
                        r#"{{"type":"fillet","sets":[{{"targets":[2],"size":1.5,"controls":[]}}],"#,
                        r#""sizeKind":"radius","propagate":true,"propagatesOver":"bodyAsRounded","overflow":"{text}","#,
                        r#""crossSection":{{"type":"circular"}},"transition":"straight"}}"#
                    ),
                    text = text
                )
            );
            assert_eq!(serde_json::from_str::<FeatureSpec>(&json).expect("parses"), spec);
        }
    }

    #[test]
    fn a_blend_names_the_body_whose_tangents_it_follows_on_the_wire() {
        for (over, wire) in [
            (PropagatesOver::BodyAsRounded, "bodyAsRounded"),
            (PropagatesOver::BodyAsGiven, "bodyAsGiven"),
        ] {
            let spec = FeatureSpec::Chamfer {
                sets: vec![ChamferSet {
                    targets: vec![NameId(2)],
                    measure: ChamferMeasure::Equal { width: 1.0 },
                }],
                propagate: true,
                propagates_over: over,
                corner: ChamferCorner::Face,
            };
            let json = serde_json::to_string(&spec).expect("a spec serializes");
            assert!(json.contains(&format!(r#""propagatesOver":"{wire}""#)), "{json}");
            let back: FeatureSpec = serde_json::from_str(&json).expect("a spec deserializes");
            assert_eq!(back, spec);
        }
    }

    #[test]
    fn a_fill_names_its_fairing_on_the_wire() {
        for (fairing, wire) in [(Fairing::MeowNurbs, "meowNurbs"), (Fairing::ThinPlate, "thinPlate")] {
            let spec = FeatureSpec::MeowNurbs {
                boundary: vec![MeowPieceSpec {
                    piece: NameId(2),
                    continuity: ContinuityLevel::G1,
                }],
                guides: Vec::new(),
                strength: 0.5,
                fairing,
                net: None,
            };
            let json = serde_json::to_string(&spec).expect("a spec serializes");
            assert!(json.contains(&format!(r#""fairing":"{wire}""#)), "{json}");
            // A fill on the net it is solved on says nothing about a net, as one written before nets could be chosen.
            assert!(!json.contains("net"), "{json}");
            let back: FeatureSpec = serde_json::from_str(&json).expect("a spec deserializes");
            assert_eq!(back, spec);
        }
    }

    #[test]
    fn a_chamfer_names_its_corner_on_the_wire() {
        for (corner, wire) in [(ChamferCorner::Face, "face"), (ChamferCorner::Mitre, "mitre")] {
            let spec = FeatureSpec::Chamfer {
                sets: vec![ChamferSet {
                    targets: vec![NameId(2)],
                    measure: ChamferMeasure::Equal { width: 1.0 },
                }],
                propagate: true,
                propagates_over: PropagatesOver::BodyAsRounded,
                corner,
            };
            let json = serde_json::to_string(&spec).expect("a spec serializes");
            assert!(json.contains(&format!(r#""corner":"{wire}""#)), "{json}");
            let back: FeatureSpec = serde_json::from_str(&json).expect("a spec deserializes");
            assert_eq!(back, spec);
        }
    }

    #[test]
    fn a_fillet_carries_its_curvature_continuous_cross_section_and_its_chord_width_on_the_wire() {
        let spec = FeatureSpec::Fillet {
            sets: vec![FilletSet {
                targets: vec![NameId(2)],
                size: 1.5,
                controls: Vec::new(),
            }],
            size_kind: FilletSizeKind::ChordWidth,
            propagate: false,
            propagates_over: PropagatesOver::BodyAsRounded,
            overflow: Overflow::ByConvexity,
            cross_section: FilletCrossSection::Curvature { shape: 0.5, g3: true },
            transition: FilletTransition::Straight,
        };
        let json = serde_json::to_string(&spec).expect("serializes");
        assert!(json.contains(r#""sizeKind":"chordWidth""#), "{json}");
        assert!(
            json.ends_with(r#""crossSection":{"type":"curvature","shape":0.5,"g3":true},"transition":"straight"}"#),
            "{json}"
        );
        assert_eq!(serde_json::from_str::<FeatureSpec>(&json).expect("parses"), spec);
    }

    #[test]
    fn a_fillet_carries_its_conic_cross_section_on_the_wire() {
        let spec = FeatureSpec::Fillet {
            sets: vec![FilletSet {
                targets: vec![NameId(2)],
                size: 1.5,
                controls: Vec::new(),
            }],
            size_kind: FilletSizeKind::Radius,
            propagate: false,
            propagates_over: PropagatesOver::BodyAsRounded,
            overflow: Overflow::ByConvexity,
            cross_section: FilletCrossSection::Conic { rho: 0.5 },
            transition: FilletTransition::Straight,
        };
        let json = serde_json::to_string(&spec).expect("serializes");
        assert!(
            json.ends_with(r#""crossSection":{"type":"conic","rho":0.5},"transition":"straight"}"#),
            "{json}"
        );
        assert_eq!(serde_json::from_str::<FeatureSpec>(&json).expect("parses"), spec);
    }

    #[test]
    fn a_fillet_carries_its_control_places_and_transition_on_the_wire() {
        let spec = FeatureSpec::Fillet {
            sets: vec![FilletSet {
                targets: vec![NameId(2)],
                size: 1.5,
                controls: vec![
                    FilletControl {
                        place: ControlPlace::Vertex { vertex: NameId(3) },
                        size: Some(1.0),
                        rho: None,
                    },
                    FilletControl {
                        place: ControlPlace::Along {
                            edge: NameId(2),
                            from: Some(NameId(4)),
                            fraction: 0.25,
                        },
                        size: None,
                        rho: Some(0.6),
                    },
                ],
            }],
            size_kind: FilletSizeKind::Radius,
            propagate: true,
            propagates_over: PropagatesOver::BodyAsRounded,
            overflow: Overflow::ByConvexity,
            cross_section: FilletCrossSection::Conic { rho: 0.5 },
            transition: FilletTransition::Smooth,
        };
        let json = serde_json::to_string(&spec).expect("serializes");
        assert!(
            json.contains(concat!(
                r#""controls":[{"place":{"type":"vertex","vertex":3},"size":1.0,"rho":null},"#,
                r#"{"place":{"type":"along","edge":2,"from":4,"fraction":0.25},"size":null,"rho":0.6}]"#
            )),
            "{json}"
        );
        assert!(json.ends_with(r#""transition":"smooth"}"#), "{json}");
        assert_eq!(serde_json::from_str::<FeatureSpec>(&json).expect("parses"), spec);
    }

    #[test]
    fn the_other_constructions_of_a_plane_keep_their_tags_on_the_wire() {
        let origin = PointChoice::Origin;
        let top = PlaneChoice::Base { plane: BasePlane::Top };
        let cases = [
            (
                PlaneDefinition::ThroughPoint {
                    base: top,
                    point: origin,
                },
                r#"{"type":"throughPoint","base":{"type":"base","plane":"Top"},"point":{"type":"origin"}}"#,
            ),
            (
                PlaneDefinition::Middle {
                    of: PlaneMiddle::Planes {
                        first: top,
                        second: top,
                        other_bisector: true,
                    },
                },
                r#"{"type":"middle","of":{"type":"planes","first":{"type":"base","plane":"Top"},"second":{"type":"base","plane":"Top"},"otherBisector":true}}"#,
            ),
            (
                PlaneDefinition::AtAngle {
                    line: Some(AxisChoice::On { reference: NameId(3) }),
                    from: Some(AngleFrom::Point { point: origin }),
                    angle: 0.5,
                    reverse: false,
                },
                r#"{"type":"atAngle","line":{"type":"on","reference":3},"from":{"type":"point","point":{"type":"origin"}},"angle":0.5,"reverse":false}"#,
            ),
            (
                PlaneDefinition::AtAngle {
                    line: Some(AxisChoice::Base { axis: BaseAxis::X }),
                    from: None,
                    angle: 0.5,
                    reverse: true,
                },
                r#"{"type":"atAngle","line":{"type":"base","axis":"X"},"from":null,"angle":0.5,"reverse":true}"#,
            ),
        ];
        for (definition, wire) in cases {
            assert_eq!(serde_json::to_string(&definition).expect("serializes"), wire);
            assert_eq!(
                serde_json::from_str::<PlaneDefinition>(wire).expect("parses"),
                definition
            );
        }
    }

    #[test]
    fn a_plane_on_a_reference_carries_its_offset_on_the_wire() {
        let spec = FeatureSpec::Plane {
            definition: PlaneDefinition::Offset {
                base: PlaneChoice::On { reference: NameId(4) },
                distance: 2.5,
                reverse: true,
            },
            flip: true,
        };
        let json = serde_json::to_string(&spec).expect("serializes");
        assert_eq!(
            json,
            concat!(
                r#"{"type":"plane","definition":{"type":"offset","base":{"type":"on","reference":4},"#,
                r#""distance":2.5,"reverse":true},"flip":true}"#
            )
        );
        assert_eq!(serde_json::from_str::<FeatureSpec>(&json).expect("parses"), spec);
    }
}

/// A number of the seed of a pattern that can vary: a parameter of a seed feature, or a dimension of a sketch the seed
/// features use.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
#[ts(export, concrete(N = NameId))]
pub enum VariedNumber<N = NameId> {
    /// A parameter of the seed feature.
    Parameter {
        /// The parameter.
        parameter: FeatureParameter,
    },
    /// A dimension of the sketch.
    Dimension {
        /// The constraint of the dimension.
        dimension: N,
    },
}

/// A number of the seed of a pattern, with its value in the seed, for the user to pick it as one to vary.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SeedParameterView {
    /// The seed feature, or for a dimension its sketch.
    pub feature: NameId,
    /// The number.
    pub number: VariedNumber,
    /// The value in the seed, in the unit of its kind: mm, rad, a share or plain.
    pub value: f64,
    /// The kind of the number; never a count, which a pattern does not vary.
    pub kind: NumberKindView,
}

/// Instances to vary of a pattern of features.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
#[ts(export, concrete(N = NameId))]
pub struct Vary<N = NameId> {
    /// The numbers that change, each with its increments.
    pub variations: Vec<Variation<N>>,
    /// The instances with numbers of their own.
    pub modified: Vec<ModifiedInstance<N>>,
}

/// Nothing varies. Written out, because a derived default would ask one of `N`.
impl<N> Default for Vary<N> {
    fn default() -> Vary<N> {
        Vary {
            variations: Vec::new(),
            modified: Vec::new(),
        }
    }
}

/// A number of a seed feature that changes from instance to instance: in the instance (i, j) its value in the seed plus
/// (i − 1) times the first increment plus (j − 1) times the second.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
#[ts(export, concrete(N = NameId))]
pub struct Variation<N = NameId> {
    /// The seed feature, or for a dimension its sketch.
    pub feature: N,
    /// The number.
    pub number: VariedNumber<N>,
    /// The increment per instance along the first direction or arm.
    pub first: f64,
    /// The increment per instance along the second direction or arm.
    pub second: f64,
}

/// An instance with numbers or a place of its own instead of those its variations and its spacing give it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
#[ts(export, concrete(N = NameId))]
pub struct ModifiedInstance<N = NameId> {
    /// The index of the instance.
    pub index: InstanceIndex,
    /// The numbers of the seed in this instance; only for features as the seed.
    pub values: Vec<ParameterValue<N>>,
    /// Its own place along the first direction or arm, from the seed, in mm or rad; none for the place its index gives.
    pub first: Option<f64>,
    /// Its own place along the second direction or arm.
    pub second: Option<f64>,
}

/// A number of a seed feature with its value in one instance.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
#[ts(export, concrete(N = NameId))]
pub struct ParameterValue<N = NameId> {
    /// The seed feature, or for a dimension its sketch.
    pub feature: N,
    /// The number.
    pub number: VariedNumber<N>,
    /// The value, in mm or rad.
    pub value: f64,
}

/// Which of two: the first or the second side or end of an extrusion, direction of a linear pattern or arm of a
/// circular one. A feature of one side has only the first.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum OfTwo {
    /// The first, or the only one.
    First,
    /// The second.
    Second,
}

/// A coordinate axis of the world.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum Coordinate {
    /// x.
    X,
    /// y.
    Y,
    /// z.
    Z,
}

/// What a Transform Sketch makes of its source.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum SketchResult {
    /// The source itself moves, for the features after the Transform Sketch.
    Move,
    /// A copy: a sketch of its own, edited in the sketcher; later changes of the source do not reach it.
    Copy,
    /// A linked copy: the geometry of its source at every regeneration; not edited itself.
    Link,
}

/// Where the copy of a Transform Sketch lies before the motion.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
#[ts(export, concrete(R = NameId))]
pub enum TransformPlacement<R = NameId> {
    /// Where the source lies: its frame, and on Faces its Faces.
    Source,
    /// In a plane.
    Plane {
        /// The plane.
        placement: PlaneChoice<R>,
        /// Turn the normal: the copy looks at its plane from the other side.
        flip: bool,
    },
    /// On Faces that are not planar: a Surface Sketch with their boundary.
    Faces {
        /// The Faces, joined along smooth Edges.
        faces: Vec<R>,
        /// Where the origin lies on them.
        origin: SurfaceOrigin,
    },
    /// In the space of the part: a 3D sketch.
    Space,
}

/// The axes of the motion frame of a Transform Sketch.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum MotionAxes {
    /// Those of the sketch where it lies before the motion: x and y in its plane, z its normal.
    Sketch,
    /// Those of the world.
    World,
}

/// The motion of a Transform Sketch: a turn about one axis of its motion frame through its origin, then a shift along
/// the axes of the frame. The motion that moves nothing has no shift and the angle 0.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
#[ts(export)]
pub struct SketchMotion {
    /// The shift along the x, y and z axis of the frame, in mm.
    pub shift: [f64; 3],
    /// The axis of the frame the turn is about.
    pub axis: Coordinate,
    /// The angle of the turn, in rad, right-handed about the axis.
    pub angle: f64,
}

impl SketchMotion {
    /// The motion that moves nothing: what a new Transform Sketch has.
    pub const NEUTRAL: SketchMotion = SketchMotion {
        shift: [0.0; 3],
        axis: Coordinate::Z,
        angle: 0.0,
    };
}

/// The frame the motion of a move of faces is given in; its origin is the middle of the faces in either.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum MotionSpace {
    /// The axes of the world.
    World,
    /// The axes of the first face at a point inside it: z its normal out of the material, x the direction of the
    /// first parameter of its surface, y = z × x.
    Face,
}

/// The motion of the faces of a move of faces: a turn about one axis of its frame through the middle of the faces, a
/// scaling about that middle, and a shift along the axes of the frame. The motion that moves nothing has no shift,
/// the angle 0 and the factor 1.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
#[ts(export)]
pub struct FaceMotion {
    /// The frame.
    pub space: MotionSpace,
    /// The shift along the x, y and z axis of the frame, in mm.
    pub shift: [f64; 3],
    /// The axis of the frame the turn is about.
    pub axis: Coordinate,
    /// The angle of the turn, in rad, right-handed about the axis.
    pub angle: f64,
    /// The factor of every length; above 0, 1 scales nothing.
    pub factor: f64,
}

impl FaceMotion {
    /// The motion that moves nothing, in the frame of the first face: what a new move of faces has.
    pub const NEUTRAL: FaceMotion = FaceMotion {
        space: MotionSpace::Face,
        shift: [0.0; 3],
        axis: Coordinate::Z,
        angle: 0.0,
        factor: 1.0,
    };
}

/// A number of a feature: one the feature takes by value, as the user types it into a field; which number a
/// [`ParameterView`], a driver or a number of a seed is about. A number addressed by an index (a set of a fillet or a
/// chamfer, an instance of Instances to Vary) is addressed by its index in the feature.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
#[ts(export)]
pub enum FeatureParameter {
    /// The one number of the extent: the length of a one-sided blind extrusion or the total length of a symmetric one;
    /// the angle of a one-sided revolution or the total angle of a symmetric one.
    Extent,
    /// The number of the first of two sides: its blind length, or its angle.
    First,
    /// The number of the second of two sides.
    Second,
    /// The size of a set of a fillet: its radius or its chord width.
    Size {
        /// The index of the set.
        set: u32,
    },
    /// The width or the first offset of a set of a chamfer.
    ChamferFirst {
        /// The index of the set.
        set: u32,
    },
    /// The second offset of a set of a chamfer.
    ChamferSecond {
        /// The index of the set.
        set: u32,
    },
    /// The angle of a set of a chamfer, in radians.
    ChamferAngle {
        /// The index of the set.
        set: u32,
    },
    /// The radius at a control place of a set of a fillet.
    ControlSize {
        /// The index of the set.
        set: u32,
        /// The index of the control in the set.
        control: u32,
    },
    /// The rho of a conic at a control place of a set of a fillet.
    ControlRho {
        /// The index of the set.
        set: u32,
        /// The index of the control in the set.
        control: u32,
    },
    /// The fraction of a control place inside an edge of a set of a fillet.
    ControlFraction {
        /// The index of the set.
        set: u32,
        /// The index of the control in the set.
        control: u32,
    },
    /// The distance of a construction plane from the plane it is offset from.
    Distance,
    /// The angle of a construction plane about its line, in radians.
    Angle,
    /// The whole angle of the twist of a sweep, in radians.
    Twist,
    /// The diameter of the bore of a hole.
    HoleDiameter,
    /// The depth of a blind hole to its shoulder.
    HoleDepth,
    /// The diameter of the counterbore or the countersink of a hole.
    HeadDiameter,
    /// The depth of the counterbore of a hole.
    HeadDepth,
    /// The offset of the end of a side of an extrusion up to an object.
    EndOffset {
        /// The one side or the first of two, or the second.
        side: OfTwo,
    },
    /// The distance of the start plane of an extrusion from its sketch.
    StartOffset,
    /// The angle of a draft: of the faces of a draft feature; of the one side of an extrusion, of its first, or of
    /// both halves of a symmetric one.
    Draft,
    /// The angle of the draft of the second of two sides of an extrusion.
    SecondDraft,
    /// The place of the shoulder of the conic cross section of a fillet, a share.
    ConicShape,
    /// The share of the turn of the curvature-continuous cross section of a fillet that its transitions take.
    CurvatureShape,
    /// The full angle of the countersink of a hole.
    HeadAngle,
    /// The full angle of the drill point of a hole.
    TipAngle,
    /// The major diameter of the thread of a hole.
    ThreadDiameter,
    /// The pitch of the thread of a hole.
    ThreadPitch,
    /// The depth of the thread of a hole that does not run its full length.
    ThreadDepth,
    /// The share of the depth of the thread of a hole a screw engages.
    Engagement,
    /// The rise of a helix per revolution.
    Pitch,
    /// The rise of a helix from its start to its end; the height of a lip or the depth of a groove.
    Height,
    /// The number of revolutions of a helix, not necessarily whole.
    Revolutions,
    /// The half angle of the cone of a helix.
    Taper,
    /// The angle a helix starts at.
    StartAngle,
    /// The spacing of a direction of a linear pattern (a length) or of an arm of a circular one (an angle: between
    /// neighbours, or the total angle of equal spacing).
    Spacing {
        /// The direction or the arm.
        direction: OfTwo,
    },
    /// The number of instances of a direction or an arm of a pattern, the seed included.
    Count {
        /// The direction or the arm.
        direction: OfTwo,
    },
    /// The increment of the spacing of a direction or an arm of a pattern from one pair of neighbours to the next.
    Increment {
        /// The direction or the arm.
        direction: OfTwo,
    },
    /// The offset of the last instance of a direction of a linear pattern from the reference it reaches up to.
    UpToOffset {
        /// The direction.
        direction: OfTwo,
    },
    /// The own place of a modified instance of Instances to Vary along a direction or an arm.
    ModifiedPlace {
        /// The index of the modified instance in Instances to Vary.
        entry: u32,
        /// The direction or the arm.
        direction: OfTwo,
    },
    /// The thickness of a thickened sheet or the walls of a hollowed solid; of the wall of a thin extrusion, revolution
    /// or sweep its one thickness, or the thickness in front of two sides.
    Thickness,
    /// The thickness behind the contours of the wall of two sides of a thin extrusion, revolution or sweep.
    SecondThickness,
    /// The strength of the fairing of a meowNURBS sheet, a share.
    Strength,
    /// A coordinate of the vector of the translation of a transform.
    Vector {
        /// The coordinate.
        axis: Coordinate,
    },
    /// The factor of the scaling of a transform.
    Factor,
    /// The share of the length of a curve at which a construction point lies.
    Share,
    /// The degree of a rebuilt curve: of an Edit Curve, of the rebuild of a Project Curve.
    Degree,
    /// The number of control points of an Edit Curve rebuilt by a count.
    ControlPoints,
    /// The tolerance of a rebuilt curve: of an Edit Curve rebuilt within one, of the rebuild of a Project Curve.
    Tolerance,
    /// A coordinate of the offset of a move of a control point of an Edit Curve: x, y and z in the frame of the world;
    /// along the tangent, the normal and the binormal in the frame of the curve. Of the offset of an entry of a
    /// Freeform: along the axes of its frame.
    MoveOffset {
        /// The index of the move.
        entry: u32,
        /// The coordinate.
        axis: Coordinate,
    },
    /// The weight a move of a control point of an Edit Curve sets.
    MoveWeight {
        /// The index of the move.
        entry: u32,
    },
    /// The width of the band of a lip or a groove, across its rim from the chain.
    Width,
    /// The falloff of an entry of a Freeform, in control points.
    MoveRadius {
        /// The index of the entry.
        entry: u32,
    },
    /// How far the nets of a Freeform may leave the faces to run more evenly.
    Softness,
    /// The tension of a condition of a Freeform.
    Tension {
        /// The index of the condition.
        condition: u32,
    },
    /// The fullness of a condition of a Freeform.
    Fullness {
        /// The index of the condition.
        condition: u32,
    },
}

/// A direction to show, or a line or circle along which the UI can measure a parameter in its frame.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum ParameterGeometryView {
    /// An arrow along the x axis from the origin of the frame, without a length to drag.
    Direction {
        /// The axis of the arrow.
        frame: FrameView,
    },
    /// A length along the x axis of `frame`: the value v lies at (rate · v, 0, 0) in the frame, the value 0 at its
    /// origin; the axes y and z complete it in no particular way.
    Linear {
        /// The line: the origin where the value 0 lies, x the direction in which the value grows.
        frame: FrameView,
        /// How far the point moves per unit of the value: 1, or 1/2 for a total that spreads to both sides.
        rate: f64,
    },
    /// An angle (radians) about the z axis of `frame`: the value v lies at radius · (cos(rate · v), sin(rate · v), 0)
    /// in the frame, turned counterclockwise looking against z from x, where the value 0 lies.
    Angular {
        /// The circle: the origin its centre on the axis, z the axis, x towards the point at the value 0.
        frame: FrameView,
        /// The radius of the circle.
        radius: f64,
        /// How far the point turns per unit of the value: 1, or 1/2 for a total that spreads to both sides.
        rate: f64,
    },
}

/// A point on the profile of a section of a loft: on an entity of the sketch of the section or an edge of a section of
/// edges, at a fraction of the parameter range of its curve or of the edge: 0 at its start, 1 at its end, on a circle
/// or a ring edge once around from where its range begins (beyond 1 the same points once more).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
#[ts(export, concrete(R = NameId))]
pub struct ProfilePointSpec<R = NameId> {
    /// The entity or the edge.
    pub entity: R,
    /// The fraction of the range of its curve or of the edge.
    pub at: f64,
}

/// A connection of a loft: per section, in the order of the sections, a point on the outer loop of its profile; the
/// loft runs a side edge through them.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
#[ts(export, concrete(R = NameId))]
pub struct LoftConnectionSpec<R = NameId> {
    /// Per section its point.
    pub points: Vec<ProfilePointSpec<R>>,
}

/// A place on the contour of a section of a loft: the entity or the edge and the fraction of its range as a connection
/// names it ([`ProfilePointSpec`]), and the point in space.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct OutlinePointView {
    /// The entity or the edge.
    pub entity: NameId,
    /// The fraction of the range of its curve or of the edge.
    pub at: f64,
    /// The point in space.
    pub position: [f64; 3],
}

/// A connector of a loft: where a side edge runs through the sections as the loft matches them, so that the UI can draw
/// it and let the user drag its points along the outlines of the sections; a loft of rings has one, where they begin.
/// The side edges through the ends of open sections are fixed: drawn, with nothing to drag.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct LoftConnectorView {
    /// Per section, in the order of the sections, its point.
    pub points: Vec<OutlinePointView>,
    /// The index of the connection of the loft it runs through; none where the matching put it.
    pub connection: Option<u32>,
    /// It runs through the ends of open sections, where no connection can move it.
    pub fixed: bool,
    /// The section whose corner anchors a radial connector. Only the circular end slides.
    pub anchor: Option<u32>,
}

/// The connectors of a loft and the outlines of its sections they slide along.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct LoftConnectorsView {
    /// Per section, in the order of the sections, its contour as a polyline in its direction: the outer loop of its
    /// profile once around, its last point the first again, or its open chain from end to end. Per entity its samples
    /// from its start to its end, two at every corner, whose fractions grow or fall monotonically, so that the UI may
    /// interpolate the fraction between two neighbours of one entity.
    pub outlines: Vec<Vec<OutlinePointView>>,
    /// The contours of the sections are loops; open chains otherwise, whose outlines end where the chains end.
    pub closed: bool,
    /// The connectors, around the loft from where its matching begins, or along it from the start of open sections.
    pub connectors: Vec<LoftConnectorView>,
}

/// A mark of a feature parameter. Lengths and angles carry the geometry of the drag. A direction alone
/// marks the side of an extent whose end is determined by the model.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct ParameterView {
    /// Which parameter.
    pub parameter: FeatureParameter,
    /// Where it lies.
    pub geometry: ParameterGeometryView,
}
