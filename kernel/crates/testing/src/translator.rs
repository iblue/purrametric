//! The translation of a FeatureScript program of the library into a part of the kernel: every operation becomes the
//! feature of the kernel that does the same, and every query of the program a reference to the object of the kernel
//! that corresponds to it. The part is built feature by feature, because a query is resolved in the state before its
//! feature.
//!
//! The queries of the library name objects structurally, as the naming of the kernel does, so they are translated
//! structurally, not by position:
//!
//! - `qCreatedBy(makeId("Top.planeOp"))`, `Front`, `Right`: the base plane.
//! - `qSketchRegion(sketch, filterInnerLoops)`: the regions of the sketch; with the filter only those with an edge
//!   or a corner on the outline of the area of the sketch.
//! - An `IMPRINT` face, bounded by imprint edges of entities with a sense ±1, each told by the vertices at its ends
//!   (intersections with other entities or with the edges of the face of the sketch, by their order where several):
//!   the region bounded by these pieces of the entities on the side. For a sketch on a face, the regions of the
//!   sketch with the edges of the face imprinted, which divide and close them as CADFS's imprint does:
//!   the edges of a face of the model, or of the imprint faces or regions of another sketch the sketch lies on, whose
//!   imprint edges the query names as edges of its own; a piece on an edge of the face is read in the direction of that
//!   edge. A side where no region lies names nothing, and so does a piece that bounds no region (construction
//!   geometry, a bridge inside a region, a piece outside every region).
//! - The `SWEPT_FACE` of an extrude, a revolve or a sweep from entities: the faces `Side` of the feature from them.
//! - The `CAP_FACE` of an extrude or a revolve, `isStart`: the face `Start` or `End` whose regions are bounded by the
//!   entities; for a sketch plane the faces whose regions most of them bound.
//! - `COPY`, `MERGE`, `SPLIT` of a boolean, for a sketch plane: the face it derives from, which lies in the same
//!   plane; for a fillet or a chamfer: every face that derives from what it names.
//! - `BLEND_FACE` of a fillet or a chamfer, by the entities of the walls of its edge: the face `Blend`. `BLEND_EDGE`,
//!   by `blendedFrom` and `blendedInto`: the edge between that face and the face its contact curve lies on.
//! - The `CAP_EDGE` of an extrude or a revolve from entities: the edges between the face `Side` from the entities
//!   and the face `Start` or `End` they bound; the `SWEPT_EDGE` from entities: the edges between two faces `Side`,
//!   each from some of the entities and both together from all (an entity lying on another gives a face from both).
//!   `COPY`, `MERGE`, `SPLIT` of a boolean:
//!   the edges it derives from; `INTERSECT`: the edges between the faces it derives from.
//! - The `SWEPT_BODY` of an extrude or a revolve from entities: every body with a face that feature created from one of
//!   them.
//! - The `COPY` of a mirror, a pattern or a transform (`opPattern`) of what a query `derivedFrom` names, the copy
//!   `instanceName`: the objects of the copy whose originals that query names, its criteria seen through the copy (the
//!   kernel's names of a copy are those of its originals wrapped, `CopyOf`). The faces, edges and bodies of an
//!   extrude, a revolve or a sweep, and copies of copies.
//! - The points of a hole: points of sketches (`sQuery(…, VERTEX, …)`), a point entity by its own id or the start, end
//!   or centre of an entity.
//! - The axis of a revolve: a line of a sketch (`sQuery`), or an edge query naming one edge.
//! - `cPlane`: a construction plane of the kernel, from a face, a base plane or another construction plane
//!   (`qCreatedBy(id + "F0.planeOp")`, also as the plane of a sketch), the points `sQuery(…, VERTEX, "E0.end")` of a
//!   sketch, the `CAP_VERTEX` of an extrude, the world origin (`qCreatedBy(makeId("Origin.pointOp"))`), construction
//!   points (`qCreatedBy(id + "F4", VERTEX)`), and the edges and the entities of sketches that give it a line or a
//!   curve.
//! - `cPoint`: a construction point of the kernel on an edge or an entity of a sketch, at a share of its length.
//!
//! The frame of a sketch: the coordinates of the program are those of CADFS's frame, which
//! the translation turns into the kernel's frame on the same plane ([`reference_turn`]). Both frames have the
//! projection of the world origin as their origin and the normal of the face; they differ in the x axis on tilted
//! planes.
//!
//! A query of an object the program does not have (yet) names nothing, as CADFS evaluates it at its
//! feature: an entity no sketch has, a sketch the program creates later, a face of an entity on the side where it
//! bounds no region. An intersection of entities that do not meet only tells no piece of its edge. A query of the faces
//! of a feature names an entity of another sketch where the feature swept its projection into the sketch of its
//! regions: a projection stands for what it projects.
//!
//! An operation, an option or a sketch entity the kernel does not have makes the program unsupported, not failed, and
//! so does a query whose faces the kernel's regions do not reproduce: a face CADFS names by the order of
//! intersections where that order decides, or by its side along an edge of the face whose direction is not known where
//! the side decides. A face query is a filter of the imprint faces: where several regions lie beside all its edges on
//! their sides, it names all of them. A piece that several entities of the sketch lie on is named by the earliest of
//! them, the one whose curve the arrangement takes; a later one lying on it names nothing there. A query that does
//! not resolve otherwise makes the translation fail.
//!
//! Where CADFS's extrude or revolve does more than the kernel's, the translation builds what CADFS
//! builds from features of the kernel, instead of the kernel taking over CADFS's rules:
//! the regions of several sketches are extruded or revolved one sketch after the other (an extrude in the one
//! direction of its first entity), a tool that adds to no part becomes a body of its own, and a feature that removes
//! nothing is suppressed.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::{FRAC_PI_4, TAU};
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_features::prelude::*;
use pm_features::{
    AngleFrom, AxisChoice, BasePlane, BugSink, ChamferFeature, ChamferMeasure, ChamferSet, CopyOf, Draft, EndCondition,
    EndObject, ExtrudeExtent, ExtrudeFeature, ExtrudeStart, Feature, FeatureError, FeatureFailure, FilletCrossSection,
    FilletFeature, FilletSet, Located, LoftConnection, LoftFeature, LoftPoints, Need, Overflow, ParameterError, Part,
    PatternFeature, PlaneChoice, PlaneDefinition, PlaneFeature, PlaneMiddle, PointChoice, ProfilePoint, ProfileResult,
    RevolveExtent, RevolveFeature, SketchEntry, SketchFeature, State, SweepFeature, ToolOperation,
};
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Curve, CurveEval, Frame, PCurveEval, Surface, SurfaceEval};
use pm_naming::{Evidence, FIRST_NUMBER, Name, NameBody, Reference, RegionSide, Token};
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, LINEAR_RESOLUTION, MAX_LOCAL_TOL, MIN_FEATURE_FACTOR, Vec2, Vec3, atan2, classify,
    compare_exact, compare_with_tolerance, sin_cos,
};
use pm_operations::Propagation;
use pm_sketch::{
    ArcEntity, CircleEntity, DerivationKind, EllipseEntity, EntityGeometry, InterpolatingSplineEntity, LineEntity,
    PointEntity, Region, Sketch, SketchEdit, SketchObject, SketchPointId, SketchRef, SketchSegment, SketchSpace,
};
use pm_topology::{BodyId, BodyKind, Direction, EdgeId, EdgeRef, FaceId, FaceRef, LaneRef, World};

use crate::featurescript::{Call, Expr, read_program};
use crate::sketch_sources::{CircleDirections, SketchSources};
use pm_font::FontSource;

mod bodies;
mod dependency;
mod elliptical_arc;
mod face_profile;
mod hole;
mod point;
mod shell;
mod spline;
mod surface;
mod sweep;
mod text;
mod transform;

use face_profile::ProfileGroups;
use hole::hole_instance;

/// The most orders of the intersections named by their order in the queries of one extrude that the translation
/// tries (see `Builder::regions`): 4! for four intersections of one pair, or two pairs of two and one of three. The
/// regions are resolved once per order; the library's extrudes name at most a few pairs of two.
const MAX_INTERSECTION_ORDERS: usize = 24;

/// The number of the first copy of a pattern in the queries of CADFS, which number the copies of each
/// pattern from 1, the seed not among them.
const FIRST_COPY: u32 = 1;

/// The place of the shoulder of a conic fillet whose program does not give `rho`: the default of the fillet of the
/// system the programs come from, the parabola.
const DEFAULT_CONIC_RHO: f64 = 0.5;

/// The index of the kernel's instances along the single direction of a pattern of the library: the seed's.
const FIRST_INDEX: u32 = 1;

/// The distance within which two ends of entities of a program are one point of its sketch: the minimum size of an
/// edge at the linear resolution, `MIN_FEATURE_FACTOR` · `LINEAR_RESOLUTION`, 10⁻⁴ mm. A gap narrower than that is no
/// edge the kernel could build between them; see `OpenSketch::end`.
pub(crate) const JOIN_DISTANCE: f64 = MIN_FEATURE_FACTOR * LINEAR_RESOLUTION;

/// Why a program cannot be translated.
#[derive(Clone, Debug, PartialEq)]
pub enum TranslationError {
    /// An operation, an option or an entity the kernel does not have yet, e.g. `chamfer` or `extrude endBound
    /// THROUGH_ALL`; the program is not supported, which is no failure.
    Unsupported(String),
    /// A query does not resolve to an object of the kernel.
    Query(String),
    /// The program does not have the shape the reader knows.
    Syntax(String),
}

/// A part built from a program: the features translated up to the first that failed, and how the last regeneration
/// ended.
pub struct Translation {
    /// The part.
    pub part: Part,
    /// The failure of the feature at which the translation stopped, or success.
    pub result: Result<(), FeatureFailure>,
    /// What the translation left out without failing, for the developer: e.g. a variable of an old part the earlier
    /// code base could not evaluate either.
    pub notes: Vec<String>,
}

/// A decided edge of a chamfer with a side: its first face, its other face and whether it needs `flip`.
///
/// Invariant: `first` and `second` are the two faces of `edge`. Established by [`ChamferSide::new`].
struct ChamferSide {
    edge: EdgeId,
    first: FaceId,
    second: FaceId,
    flip: bool,
}

impl ChamferSide {
    /// The two lanes of `edge`.
    ///
    /// # Preconditions
    /// The edge lies between two faces: the edges a query names do.
    fn lanes(world: &World, edge: EdgeId) -> [LaneRef<'_>; 2] {
        let mut lanes = world.edge(edge).lanes();
        match (lanes.next(), lanes.next()) {
            (Some(a), Some(b)) => [a, b],
            _ => panic!("a query names edges between two faces, {edge:?} is not one"),
        }
    }

    /// The side of `edge` with `first` as its first face.
    ///
    /// # Preconditions
    /// `first` is a face of the edge.
    fn new(world: &World, edge: EdgeId, first: FaceId) -> ChamferSide {
        let [a, b] = ChamferSide::lanes(world, edge);
        let (on_first, other) = if a.face().id() == first { (a, b) } else { (b, a) };
        ChamferSide {
            edge,
            first,
            second: other.face().id(),
            // A lane along its edge has its face on the left of the edge.
            flip: on_first.direction() == Direction::Along,
        }
    }

    /// The first face of `edge` from an edge of `decided` it shares a face with; see [`Builder::chamfer_flips`].
    fn shared(world: &World, edge: EdgeId, decided: &[ChamferSide]) -> Option<FaceId> {
        let [a, b] = ChamferSide::lanes(world, edge).map(|l| l.face().id());
        decided.iter().find_map(|d| {
            let touching = world
                .edge(edge)
                .vertices()
                .any(|v| world.edge(d.edge).vertices().any(|w| w.id() == v.id()));
            let carries = |face: FaceId| touching || !matches!(world.face(face).name().body(), NameBody::Merged { .. });
            for (face, other) in [(a, b), (b, a)] {
                if face == d.first && carries(face) {
                    return Some(face);
                }
                if face == d.second && carries(face) {
                    return Some(other);
                }
            }
            None
        })
    }

    /// The first face of an `edge` that shares none with a decided one, named by a query of `kind`.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for a kind of query the rule has no data for.
    fn first_of(world: &World, edge: EdgeId, kind: &str, opposite: bool) -> Result<FaceId, TranslationError> {
        let left = match kind {
            "CAP_EDGE" | "SPLIT" | "BLEND_EDGE" | "COPY" => !opposite,
            "SWEPT_EDGE" | "INTERSECT" => opposite,
            _ => return Err(TranslationError::Unsupported(format!("chamfer side of a {kind}"))),
        };
        let [a, b] = ChamferSide::lanes(world, edge);
        Ok(if (a.direction() == Direction::Along) == left {
            a.face().id()
        } else {
            b.face().id()
        })
    }
}

/// Settles the tool feature at `at` of `part`, whose regeneration gave `result`, as a system with one solid of many
/// lumps builds it, and returns the result with the name of a second feature where one was made:
///
/// - **Apart:** an `Add` whose tools from the regions `apart` touch no body of its scope
///   ([`ParameterError::NoContact`]): those tools become new bodies, the others are added. The feature keeps its name
///   and the regions that touch; a second feature after it, named by `token`, makes the new bodies; with no region
///   that touches, the feature makes them itself.
/// - **Nothing removed** ([`ParameterError::NothingRemoved`]): the feature is suppressed, the parts stay as they are.
/// - Any other result stays as it is.
///
/// `make` builds the feature from its name, its regions and the operation.
///
/// # Preconditions
/// `at` is the feature `make` built of `regions` and `operation`, regenerated to `result`.
///
/// # Cost
/// At most two more regenerations of the feature and one of a second feature.
pub(crate) fn settle_tool(
    part: &mut Part,
    at: usize,
    result: Result<(), FeatureFailure>,
    make: &dyn Fn(Name, Vec<Reference>, ToolOperation) -> Feature,
    token: Token,
    regions: Vec<Reference>,
    operation: ToolOperation,
) -> (Result<(), FeatureFailure>, Option<Name>) {
    match result {
        Err(FeatureFailure {
            error: FeatureError::Parameter(ParameterError::NoContact(apart)),
            ..
        }) => {
            let name = part.features()[at].name().clone();
            let (separate, joined): (Vec<Reference>, Vec<Reference>) =
                regions.into_iter().partition(|r| apart.contains(r.name()));
            if joined.is_empty() {
                part.replace(at, make(name, separate, ToolOperation::NewBody));
                return (part.regenerate(at), None);
            }
            part.replace(at, make(name, joined, operation));
            if let Err(failure) = part.regenerate(at) {
                return (Err(failure), None);
            }
            let second = part.new_feature_name(token);
            let next = part.insert(make(second.clone(), separate, ToolOperation::NewBody));
            (part.regenerate(next), Some(second))
        }
        Err(FeatureFailure {
            error: FeatureError::Parameter(ParameterError::NothingRemoved),
            ..
        }) => {
            part.suppress(at, true);
            (part.regenerate(at), None)
        }
        other => (other, None),
    }
}

/// The rank of a face without a sketch entity in the order of [`sketch_entity_order`]: after every kind of entity.
const NO_SKETCH_ENTITY: u8 = 3;

/// The place of the sketch entity a side face was swept from, among those of a cap: lines before arcs before circles,
/// each by its number. For a merged face that of its first part with such an entity. Empty for any other face.
fn sketch_entity_order(face: &Name) -> Option<(u8, u32)> {
    match face.body() {
        NameBody::Created { sources, .. } => sources.iter().find_map(|source| match source.body() {
            NameBody::Numbered { kind, number, .. } => {
                let rank = match kind {
                    Token::Line => 0,
                    Token::Arc => 1,
                    Token::Circle => 2,
                    _ => return None,
                };
                Some((rank, *number))
            }
            _ => None,
        }),
        NameBody::Merged { parts } => parts.iter().find_map(sketch_entity_order),
        _ => None,
    }
}

/// The translator of FeatureScript programs into parts, with the fonts of their texts.
///
/// `translate` takes the sink of the bugs of the part and returns how the last regeneration ended: the translation
/// regenerates every feature to resolve the queries of the next, so the caller does not regenerate again.
#[derive(Clone, Copy, Debug)]
pub struct FeatureScriptTranslator<'a> {
    /// Where the fonts of the texts of a program come from.
    pub fonts: &'a dyn FontSource,
}

impl FeatureScriptTranslator<'_> {
    /// Translates `program` into a part whose bugs go to `sink`. The features are inserted and regenerated one by
    /// one; the translation stops at the first feature that fails, which the result carries. Before the work of each
    /// feature (resolving its queries, solving its sketch, regenerating it) `started` gets the index the feature
    /// takes in the part, e.g. so that a caller can give every feature its own timeout. Circles and their query senses
    /// are those supplied by the program, using canonical counterclockwise circles; to restore directions omitted while
    /// flattening an original model, use [`Self::translate_with_sketches`].
    ///
    /// # Preconditions
    /// None.
    ///
    /// # Errors
    /// [`TranslationError`] for a program that is not supported, a query that does not resolve, or a program that
    /// cannot be read.
    ///
    /// # Cost
    /// One regeneration per feature, of that feature only; a call of `started` per feature.
    pub fn translate(
        &self,
        program: &str,
        sink: Arc<dyn BugSink>,
        started: &mut dyn FnMut(usize),
    ) -> Result<Translation, TranslationError> {
        self.translate_with_sketches(program, None, sink, started)
    }

    /// Translates a flattened program with the original sketch metadata, preserving the circle directions that
    /// flattening omitted. The kernel's circles stay canonical; query sides and ends are mapped to that direction.
    ///
    /// # Preconditions
    /// `sources`, when supplied, describes the original sketches of this program.
    ///
    /// # Errors
    /// Those of [`Self::translate`]; [`TranslationError::Unsupported`] if a query needs a circle direction whose
    /// source is missing or ambiguous. No direction is inferred from an entity's generated name.
    ///
    /// # Cost
    /// That of [`Self::translate`], plus matching source primitives once before translating the features.
    pub fn translate_with_sketches(
        &self,
        program: &str,
        sources: Option<&SketchSources>,
        sink: Arc<dyn BugSink>,
        started: &mut dyn FnMut(usize),
    ) -> Result<Translation, TranslationError> {
        let calls =
            read_program(program).map_err(|e| TranslationError::Syntax(format!("{} at {}", e.expected, e.offset)))?;
        let mut imprinted = BTreeSet::new();
        for call in &calls {
            for arg in &call.args {
                arg.walk(&mut |e| {
                    if let Expr::Call(f, args) = e
                        && f == "makeQuery"
                        && kind_of(args) == Some("IMPRINT")
                        && matches!(args.get(2), Some(Expr::Name(n)) if n == "FACE")
                        && let Some((sketch, _)) = args.first().and_then(Expr::feature_id)
                    {
                        imprinted.insert(sketch.to_string());
                    }
                });
            }
        }
        let mut builder = Builder {
            circle_directions: sources.map(|s| s.directions(&calls)),
            entity_directions: BTreeMap::new(),
            imprinted,
            part: Part::new(sink),
            features: BTreeMap::new(),
            added: BTreeSet::new(),
            further: BTreeMap::new(),
            sketches: BTreeMap::new(),
            starts: BTreeMap::new(),
            lofts: BTreeMap::new(),
            own_regions: BTreeMap::new(),
            face_edges: BTreeMap::new(),
            imprinted_from: BTreeMap::new(),
            unimprinted: BTreeSet::new(),
            placements: BTreeMap::new(),
            hole_points: BTreeMap::new(),
            open: None,
            started,
            fonts: self.fonts,
        };
        for call in calls {
            if let Err(failure) = builder.call(call)? {
                return Ok(Translation {
                    part: builder.part,
                    result: Err(failure),
                    notes: Vec::new(),
                });
            }
        }
        if builder.open.is_some() {
            return Err(TranslationError::Syntax("a sketch without skSolve".to_string()));
        }
        Ok(Translation {
            part: builder.part,
            result: Ok(()),
            notes: Vec::new(),
        })
    }
}

/// A sketch of the program while its entities are read.
struct OpenSketch {
    /// The id of the feature in the program, e.g. `F0`.
    id: String,
    /// Where it lies.
    placement: PlaneChoice,
    /// From the coordinates of the program to those of the kernel's frame.
    turn: PlaneTurn,
    /// The edits that create its points and entities.
    edits: Vec<SketchEdit>,
    /// Per point of the program (by its bits) the edit that creates it, so that entities that meet share a point.
    points: BTreeMap<(u64, u64), usize>,
    /// The ends of lines and arcs created so far with the edits of their points, joined within [`JOIN_DISTANCE`].
    ends: Vec<(Vec2, usize)>,
    /// Per entity of the program its id and the edit that creates it.
    entities: Vec<(String, usize)>,
    /// The edit that creates the point at the start of the first line or arc that is no construction geometry, as the
    /// program draws it.
    first_start: Option<usize>,
    /// The texts whose place the initial guess has not given yet.
    texts: Vec<text::PendingText>,
    /// The arcs of ellipses whose place the initial guess has not given yet.
    elliptical_arcs: Vec<elliptical_arc::PendingEllipticalArc>,
    /// The ids of the texts placed so far, whose strokes queries name.
    placed_texts: Vec<String>,
    /// The sketch of the program on whose imprint faces or regions this sketch lies, with the names of the regions of
    /// its feature that the query of the plane names; empty names where it names none or does not resolve.
    on_regions: Option<(String, Option<Vec<Name>>)>,
}

/// The state of a translation.
struct Builder<'a> {
    part: Part,
    /// Original circle directions, before canonicalization, by the ids in the flattened program.
    circle_directions: Option<CircleDirections>,
    /// The same direction by the kernel entity name, for edges inherited from earlier features. Missing entries
    /// are non-circular entities; an unknown circle stays `None` and is refused when a query needs its direction.
    entity_directions: BTreeMap<Name, Option<bool>>,
    /// Per id of a feature of the program the name of the feature of the kernel.
    features: BTreeMap<String, Name>,
    /// The features among `features` that add their tool to an older body.
    added: BTreeSet<String>,
    /// Per id of a feature of the program the names of the further features of the kernel it became, e.g. the
    /// extrude of the regions of a second sketch; queries of the faces it created name all of them.
    further: BTreeMap<String, Vec<Name>>,
    /// Per id of a sketch of the program the names of its entities by their ids in the program.
    sketches: BTreeMap<String, BTreeMap<String, Name>>,
    /// Per id of a sketch of the program the name of the point at the start of its first line or arc that is no
    /// construction geometry, where CADFS begins the matching of a loft ([`Builder::loft_start`]).
    starts: BTreeMap<String, Name>,
    /// Per id of a loft of the program the names of the sketches of its first and its last section, which tell its
    /// caps apart, and the entities of the loops of all its sections in their order around each loop, which tell its
    /// side faces apart ([`Builder::lofted_face`]).
    lofts: BTreeMap<String, LoftNaming>,
    /// The ids of the sketches of the program whose imprint faces a query of the program names (`IMPRINT` faces),
    /// which alone get the edges of their faces imprinted (see [`Builder::imprint`]).
    imprinted: BTreeSet<String>,
    /// Per id of a sketch of the program on a face whose edges its sketch feature imprints, the regions of its own
    /// entities alone, which `qSketchRegion` names (see [`Builder::imprint`]).
    own_regions: BTreeMap<String, Vec<Region>>,
    /// Per id of such a sketch the edges of its face (see [`Builder::runs_against_face`]).
    face_edges: BTreeMap<String, FaceEdges>,
    /// Per id of such a sketch that lies on imprint faces or regions of another sketch of the program, the id of that
    /// sketch, whose edges it imprints ([`Builder::region_imprint`]).
    imprinted_from: BTreeMap<String, String>,
    /// The ids of the sketches of the program whose imprint faces a query names, which lie on a face of the model whose
    /// edges the translation could not imprint ([`Imprint::Unknown`]): their regions are not CADFS's
    /// imprint faces where the edges of the face would divide or close them.
    unimprinted: BTreeSet<String>,
    /// Per id of a sketch of the program where it lies and the turn of its coordinates, so that a sketch on one of its
    /// imprint faces lies there too ([`Builder::new_sketch`]).
    placements: BTreeMap<String, (PlaneChoice, PlaneTurn)>,
    /// Per id of a hole of the program the names of its points in the order of its locations, by which queries into
    /// the hole name its instances (see [`Builder::hole_face`]).
    hole_points: BTreeMap<String, Vec<Name>>,
    open: Option<OpenSketch>,
    /// Told the index of every feature before its work, see [`FeatureScriptTranslator::translate`].
    started: &'a mut dyn FnMut(usize),
    /// Where the fonts of texts come from.
    fonts: &'a dyn FontSource,
}

/// The outcome of a call: done, or the failure of the feature it inserted.
type Step = Result<Result<(), FeatureFailure>, TranslationError>;

impl Builder<'_> {
    fn call(&mut self, call: Call) -> Step {
        let f = call.function.as_str();
        match f {
            "newSketch" => self.new_sketch(&call.args),
            "skSolve" => self.solve(),
            "skSetInitialGuess" => self.initial_guess(&call.args),
            "skText" => self.text(&call.args),
            "skEllipticalArc" => self.elliptical_arc(&call.args),
            "skLineSegment" | "skArc" | "skCircle" | "skPoint" | "skEllipse" | "skFitSpline" => {
                self.entity(f, &call.args)
            }
            "extrude" => self.extrude(&call.args),
            "revolve" => self.revolve(&call.args),
            "loft" => self.loft(&call.args),
            "fillet" => self.fillet(&call.args),
            "chamfer" => self.chamfer(&call.args),
            "hole" => self.hole(&call.args),
            "mirror" => self.mirror(&call.args),
            "circularPattern" => self.circular_pattern(&call.args),
            "booleanBodies" => self.boolean_bodies(&call.args),
            "sweep" => self.sweep_along(&call.args),
            "deleteBodies" => self.delete_bodies(&call.args),
            "transform" => self.transform(&call.args),
            "shell" => self.shell(&call.args),
            "cPlane" => self.construction_plane(&call.args),
            "cPoint" => self.construction_point(&call.args),
            "makeQuery" | "sQuery" | "makeId" => Ok(Ok(())),
            // A variable of the part, which the reader put in where it is used.
            "assignVariable" => Ok(Ok(())),
            _ if f.starts_with('q') => Ok(Ok(())),
            _ => Err(TranslationError::Unsupported(f.to_string())),
        }
    }

    /// The state before the next feature.
    fn state(&self) -> &State {
        self.part.current()
    }

    fn new_sketch(&mut self, args: &[Expr]) -> Step {
        let (id, _) = args
            .get(1)
            .and_then(Expr::feature_id)
            .ok_or_else(|| syntax("the id of a sketch"))?;
        let plane = args
            .get(2)
            .and_then(|m| m.get("sketchPlane"))
            .and_then(single)
            .ok_or_else(|| syntax("the plane of a sketch"))?;
        let on_regions = imprint_sketch(plane, "FACE")
            .or_else(|| sketch_region_sketch(plane))
            .filter(|of| self.features.contains_key(*of))
            .map(|of| {
                let regions = self
                    .region_names(plane, &IntersectionOrders::new(), &mut BTreeMap::new())
                    .ok();
                (of.to_string(), regions.filter(|r| !r.is_empty()))
            });
        let (placement, turn) = match (base_plane(plane), self.sketch_plane(plane)?) {
            (_, Some(placed)) => placed,
            (Some(base), None) => (PlaneChoice::Base(base), PlaneTurn::NONE),
            (None, None) => {
                let face = match self.construction_plane_of(plane)? {
                    Some(on) => on,
                    None => self.face(plane)?,
                };
                // A face without a frame is no plane: the sketch fails as it regenerates.
                let turn = match self.face_frame(&face) {
                    Some(frame) => reference_turn(&frame),
                    None => PlaneTurn::NONE,
                };
                (PlaneChoice::On(face), turn)
            }
        };
        self.open = Some(OpenSketch {
            id: id.to_string(),
            placement,
            turn,
            edits: Vec::new(),
            points: BTreeMap::new(),
            ends: Vec::new(),
            entities: Vec::new(),
            first_start: None,
            texts: Vec::new(),
            placed_texts: Vec::new(),
            elliptical_arcs: Vec::new(),
            on_regions,
        });
        Ok(Ok(()))
    }

    /// An entity of the open sketch.
    fn entity(&mut self, function: &str, args: &[Expr]) -> Step {
        let sketch = self.open.as_mut().ok_or_else(|| syntax("an entity outside a sketch"))?;
        let Some(Expr::String(id)) = args.get(1) else {
            return Err(syntax("the id of an entity"));
        };
        let map = args.get(2).ok_or_else(|| syntax("the parameters of an entity"))?;
        let construction = map.get("construction") == Some(&Expr::Bool(true));
        let point = |key: &str| map.get(key).and_then(Expr::point).ok_or_else(|| syntax("a point"));
        let length = |key: &str| map.get(key).and_then(Expr::number).ok_or_else(|| syntax("a length"));
        let geometry = match function {
            "skPoint" => EntityGeometry::Point(PointEntity {
                point: sketch.point(point("position")?),
            }),
            "skLineSegment" => match sketch.line(point("start")?, point("end")?) {
                Some(line) => line,
                None => return Ok(Ok(())),
            },
            "skCircle" => EntityGeometry::Circle(CircleEntity {
                center: sketch.point(point("center")?),
                radius: length("radius")?,
            }),
            "skArc" => {
                let (start, through, end) = (point("start")?, point("mid")?, point("end")?);
                match arc(start, through, end) {
                    Some(arc) => EntityGeometry::Arc(ArcEntity {
                        center: sketch.point(arc.center),
                        start: sketch.end(arc.start),
                        mid: sketch.mid_point(arc.mid),
                        end: sketch.end(arc.end),
                    }),
                    // Its middle within the linear resolution of its chord: within that resolution it is the chord.
                    None => match sketch.line(start, end) {
                        Some(line) => line,
                        None => return Ok(Ok(())),
                    },
                }
            }
            "skEllipse" => {
                let center = point("center")?;
                let (a, b) = (length("majorRadius")?, length("minorRadius")?);
                let (ux, uy) = map
                    .get("majorAxis")
                    .and_then(Expr::vector)
                    .ok_or_else(|| syntax("the axis of an ellipse"))?;
                let norm = Vec2::new(ux, uy).length();
                let (ux, uy) = (ux / norm, uy / norm);
                EntityGeometry::Ellipse(EllipseEntity {
                    center: sketch.point(center),
                    major: sketch.point((center.0 + a * ux, center.1 + a * uy)),
                    minor: sketch.point((center.0 - b * uy, center.1 + b * ux)),
                })
            }
            "skFitSpline" => sketch.spline(map)?,
            other => return Err(TranslationError::Unsupported(other.to_string())),
        };
        if !construction && sketch.first_start.is_none() && matches!(function, "skLineSegment" | "skArc") {
            // The start as the program draws it, also of an arc the kernel runs the other way ([`arc`]): every end of
            // a line or an arc is one of the points of the sketch by its coordinates.
            let (x, y) = point("start")?;
            sketch.first_start = sketch.points.get(&(x.to_bits(), y.to_bits())).copied();
        }
        sketch.entities.push((id.clone(), sketch.edits.len()));
        sketch.edits.push(SketchEdit::AddEntity { geometry, construction });
        Ok(Ok(()))
    }

    /// Builds the open sketch, inserts it and regenerates it.
    fn solve(&mut self) -> Step {
        let open = self.open.take().ok_or_else(|| syntax("skSolve outside a sketch"))?;
        if !open.texts.is_empty() {
            return Err(unsupported("skText without an initial guess"));
        }
        if !open.elliptical_arcs.is_empty() {
            return Err(unsupported("skEllipticalArc without an initial guess"));
        }
        (self.started)(self.part.features().len());
        let name = self.part.new_feature_name(Token::Sketch);
        let at = self.part.features().len();
        let blank = Sketch::new(name.clone(), BasePlane::Top.frame(false));
        let mut edits = open.edits.clone();
        // The face the sketch lies on, imprinted only where a query names its imprint faces.
        let imprint = match (&open.on_regions, &open.placement) {
            _ if !self.imprinted.contains(&open.id) => Imprint::Plane,
            (Some((of, Some(regions))), _) => self.region_imprint(of, regions),
            (Some((_, None)), _) => Imprint::Unknown,
            (None, PlaneChoice::On(face)) => self.imprint(face),
            (None, PlaneChoice::Base(_)) => Imprint::Plane,
        };
        let own = match (imprint, blank.edit(&open.edits)) {
            (Imprint::Plane, _) => None,
            (Imprint::Face(imprinted), Ok((own, _))) => match own.regions() {
                Ok(own) => {
                    let (imprint, face) = *imprinted;
                    edits.push(imprint);
                    self.face_edges.insert(open.id.clone(), face);
                    if let Some((of, _)) = &open.on_regions {
                        self.imprinted_from.insert(open.id.clone(), of.clone());
                    }
                    Some(own)
                }
                Err(_) => {
                    self.unimprinted.insert(open.id.clone());
                    None
                }
            },
            (Imprint::Face(..) | Imprint::Unknown, _) => {
                self.unimprinted.insert(open.id.clone());
                None
            }
        };
        let (sketch, names) = match blank.edit(&edits) {
            Ok(solved) => solved,
            Err(error) => {
                return Ok(Err(FeatureFailure {
                    feature: at,
                    feature_name: name,
                    error: FeatureError::Sketch(error),
                }));
            }
        };
        let mut entities: BTreeMap<String, Name> = open
            .entities
            .into_iter()
            .map(|(id, edit)| (id, names[edit][0].clone()))
            .collect();
        // The strokes of a text by the ids CADFS gives them, the pieces of its outline in their order.
        for id in &open.placed_texts {
            let name = entities[id].clone();
            let Ok(SketchObject::Entity(text)) = sketch.object(&name) else {
                panic!("a placed text is an entity of its sketch");
            };
            let EntityGeometry::Text(t) = &sketch.entity(text).geometry else {
                panic!("a placed text is a text");
            };
            for k in 0..t.content.outline().piece_count() {
                entities.insert(text::stroke_id(id, k), pm_sketch::stroke_name(&name, k));
            }
        }
        if let Some(directions) = self.circle_directions.as_ref().and_then(|d| d.get(&open.id)) {
            for (id, direction) in directions {
                if let Some(entity) = entities.get(id) {
                    self.entity_directions.insert(entity.clone(), *direction);
                }
            }
        }
        self.sketches.insert(open.id.clone(), entities);
        if let Some(edit) = open.first_start {
            self.starts.insert(open.id.clone(), names[edit][0].clone());
        }
        if let Some(own) = own {
            self.own_regions.insert(open.id.clone(), own);
        }
        self.placements
            .insert(open.id.clone(), (open.placement.clone(), open.turn));
        self.features.insert(open.id, name.clone());
        let feature = SketchFeature::new(name, open.placement, false, sketch);
        let at = self.part.insert(Feature::Sketch(feature));
        Ok(self.part.regenerate(at))
    }

    /// The edit that imprints the edges of the face `face` into a sketch on it: a projection (`Convert`) of the face,
    /// which stands for all its edges, as entities of the sketch that bound regions, with the edges and their source
    /// directions ([`Builder::swept_reversal`]; unknown for an edge of no sweep). [`Imprint::Plane`] for a construction
    /// plane, which has no edges; [`Imprint::Unknown`] where the face cannot be resolved or the sketch has no entity
    /// for the image of one of its edges.
    ///
    /// CADFS imprints the face a sketch lies on into the sketch (the option `disableImprinting` of
    /// `newSketch`, false in every program of the library): the faces of its imprint are the regions of the sketch
    /// divided by the edges of the face, and closed by them, while `qSketchRegion` names the regions of the sketch's
    /// own entities. The translation gives the sketch feature the projection of the face, which the kernel derives anew
    /// at every regeneration, so that its regions are CADFS's imprint faces; the regions of the entities
    /// alone are kept for `qSketchRegion` (see [`Builder::sketch_query_regions`]).
    ///
    /// Only a sketch whose imprint faces a query of the program names gets them: the projected edges bound the regions
    /// of the feature, whose names, and so those of the faces of the features from them, change with them, which a
    /// `qSketchRegion` alone does not see in CADFS (library part 00206306: a fillet of the faces of an
    /// extrude of the regions of a sketch on a cap named other edges).
    fn imprint(&self, face: &Reference) -> Imprint {
        let state = self.state();
        let Ok(resolution) = face.resolve(state, Need::One) else {
            return Imprint::Unknown;
        };
        // A construction plane has no edges to imprint: the regions of the sketch are its imprint faces.
        if matches!(resolution.hits[0], Located::Plane(_)) {
            return Imprint::Plane;
        }
        let Some(frame) = self.face_frame(face) else {
            return Imprint::Unknown;
        };
        if !matches!(resolution.hits[0], Located::Face(_)) {
            return Imprint::Unknown;
        }
        let Ok(derived) = state.derived(
            DerivationKind::Convert,
            &resolution.hits,
            &frame,
            SketchSpace::Planar,
            None,
        ) else {
            return Imprint::Unknown;
        };
        let mut pieces = Vec::new();
        for hit in &resolution.hits {
            let Located::Face(f) = *hit else {
                continue;
            };
            for edge in state.world().face(f).edges() {
                pieces.push(FaceEdge {
                    curve: edge.curve().clone(),
                    t0: edge.t0(),
                    t1: edge.t1(),
                    construction: self.swept_reversal(edge),
                });
            }
        }
        let edit = SketchEdit::AddDerivation {
            kind: DerivationKind::Convert,
            sources: vec![face.clone()],
            construction: false,
            derived,
        };
        Imprint::Face(Box::new((edit, FaceEdges { frame, edges: pieces })))
    }

    /// The edit that imprints the edges of `regions`, regions of the feature of the sketch `of` of the program, into a
    /// sketch on them: a projection (`Convert`) of the regions, which stands for their edges (the pieces of their
    /// loops), with those edges and their source directions. [`Imprint::Unknown`] where a region does not
    /// resolve or its edges have no images in the sketch.
    ///
    /// A sketch on an imprint face or a region of another sketch (`makeQuery(id + "F0.imprint", "IMPRINT", FACE, …)`,
    /// `qSketchRegion`) lies on that face of CADFS's sketch, whose edges CADFS imprints
    /// as it imprints the edges of a face of the model ([`Builder::imprint`]). The direction of such an edge is that of
    /// the edge of the face of `of` it lies on ([`Builder::runs_against_face`]), else that of its entity: CADFS
    /// keeps the edges of the other sketch.
    ///
    /// # Cost
    /// The projection of the edges of the regions; per edge a projection onto each edge of the face of `of`.
    fn region_imprint(&self, of: &str, regions: &[Name]) -> Imprint {
        let state = self.state();
        let Ok(entry) = self.sketch_entry(of) else {
            return Imprint::Unknown;
        };
        let frame = *entry.sketch.frame();
        let under = self.face_edges.get(of);
        let mut edges: Vec<FaceEdge> = Vec::new();
        for region in entry.regions.iter().filter(|r| regions.contains(&r.name)) {
            for segment in region.loops.iter().flat_map(|l| &l.segments) {
                let middle = frame.global(segment.curve.eval(0.5 * (segment.t0 + segment.t1)));
                let on_face: Vec<&FaceEdge> = under
                    .map(|face| face.edges.iter().filter(|e| e.lies_under(middle)).collect())
                    .unwrap_or_default();
                if on_face.is_empty() {
                    edges.push(FaceEdge {
                        curve: segment.curve.transformed(&frame.to_world()),
                        t0: segment.t0,
                        t1: segment.t1,
                        construction: Some(
                            self.entity_directions
                                .get(&segment.entity)
                                .copied()
                                .unwrap_or(Some(false)),
                        ),
                    });
                } else {
                    edges.extend(on_face.into_iter().cloned());
                }
            }
        }
        let references: Option<Vec<Reference>> = regions.iter().map(|r| reference(state, r.clone()).ok()).collect();
        let hits: Option<Vec<Located>> = regions.iter().map(|r| state.locate(r)).collect();
        let (Some(references), Some(hits)) = (references, hits) else {
            return Imprint::Unknown;
        };
        let Ok(derived) = state.derived(DerivationKind::Convert, &hits, &frame, SketchSpace::Planar, None) else {
            return Imprint::Unknown;
        };
        let edit = SketchEdit::AddDerivation {
            kind: DerivationKind::Convert,
            sources: references,
            construction: false,
            derived,
        };
        Imprint::Face(Box::new((edit, FaceEdges { frame, edges })))
    }

    /// A rail between two sides of the same sweep: a straight edge of an extrusion or a circular edge of a revolve,
    /// made by a vertex of the profile. Kernel rails follow the motion of the sweep (from start to end, about the axis
    /// by the right hand); the source's imprinted rail runs against it. Edges of unrelated sides have no such
    /// construction and cannot inherit that orientation.
    ///
    /// # Cost
    /// O(a * b) name comparisons for a and b source parts of the adjacent faces; two temporary vectors of names.
    fn swept_rail(edge: pm_topology::EdgeRef<'_>) -> bool {
        let motion = match edge.curve() {
            Curve::Line(_) => Token::Extrude,
            Curve::Circle(_) => Token::Revolve,
            _ => return false,
        };
        let mut faces = edge.faces();
        let (Some(a), Some(b)) = (faces.next(), faces.next()) else {
            return false;
        };
        let a = face_parts(a.name());
        let b = face_parts(b.name());
        a.iter().any(|a| {
            let NameBody::Created {
                creator,
                role: Token::Side,
                ..
            } = a.body()
            else {
                return false;
            };
            matches!(creator.body(), NameBody::Numbered { kind, .. } if *kind == motion)
                && b.iter().any(
                    |b| matches!(b.body(), NameBody::Created { creator: other, role: Token::Side, .. } if creator == other),
                )
        })
    }

    /// Whether the source's direction of the sweep edge `edge` runs against the kernel's, by each construction the
    /// edge has: a rail between two sides of the same sweep runs against it ([`Builder::swept_rail`]); a cap edge,
    /// between a side and a cap, has the source direction of the entities of its sides
    /// ([`Builder::swept_edge_direction`]). An edge of faces a boolean merged can have both, e.g. a cap edge of one
    /// extrude that is a rail of another whose side lies in the same plane. Unknown (`Some(None)`) where the entities of
    /// a cap edge disagree or the constructions do; None for an edge of no sweep, which inherits no direction.
    fn swept_reversal(&self, edge: pm_topology::EdgeRef<'_>) -> Option<Option<bool>> {
        let rail = Self::swept_rail(edge).then_some(Some(true));
        let cap = (edge.faces().any(|g| swept(g.name(), &[Token::Side]))
            && edge.faces().any(|g| swept(g.name(), &[Token::Start, Token::End])))
        .then(|| self.swept_edge_direction(edge));
        match (rail, cap) {
            (None, None) => None,
            (Some(one), None) | (None, Some(one)) => Some(one),
            (Some(rail), Some(cap)) => Some(if rail == cap { rail } else { None }),
        }
    }

    /// Whether the source's direction of the line or edge `line`, chosen as a direction or an axis, runs against the
    /// kernel's: that of a sweep edge ([`Builder::swept_reversal`]); the kernel's for a line of a sketch, which keeps
    /// its direction from start to end, and for every other edge.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for a cap edge whose entities disagree in their source direction.
    fn line_reversed(&self, line: &Reference) -> Result<bool, TranslationError> {
        let Some(Located::Edge(edge)) = self.state().locate(line.name()) else {
            return Ok(false);
        };
        match self.swept_reversal(self.state().world().edge(edge)) {
            None => Ok(false),
            Some(reversed) => reversed.ok_or_else(|| unsupported("an edge direction ambiguous in the source sketches")),
        }
    }

    /// The source's direction against the kernel's canonical direction. Entities without a direction of their own
    /// (lines) and programs without source metadata keep their supplied direction; an unresolved source circle or arc
    /// cannot decide a query's side.
    fn source_reversed(&self, entity: &Name) -> Result<bool, TranslationError> {
        self.entity_directions
            .get(entity)
            .copied()
            .unwrap_or(Some(false))
            .ok_or_else(|| unsupported("a circle direction missing or ambiguous in the source sketches"))
    }

    /// The entity of the sketch `id` that its imprint projected from the one edge of the face it lies on that the query
    /// `query` names; empty if the sketch imprints no face, the query names no such edge or several, or the edge has
    /// several pieces in the imprint.
    ///
    /// The edge is the one the query names: for a sketch on a face of the model ([`Builder::imprint`]) an edge of the
    /// model; for a sketch on regions of another sketch ([`Builder::region_imprint`]) an imprint edge of that sketch
    /// (`makeQuery(id + "F0.imprint", "IMPRINT", EDGE, …)`), the piece of its entity or of the edge it projected in
    /// turn, or an edge of the model that sketch projected.
    ///
    /// A vertex of an imprint edge where an entity crosses an edge of the face (`INTERSECT` of the edge and
    /// the entity) is a point of the sketch once the face is imprinted, and tells the piece of the entity as a vertex
    /// between two entities does.
    fn projected_entity(&self, id: &str, query: &Expr) -> Option<Name> {
        if !self.face_edges.contains_key(id) {
            return None;
        }
        let solved = &self.sketch_entry(id).ok()?.sketch;
        let source = match (imprint_sketch(query, "EDGE"), self.imprinted_from.get(id)) {
            (Some(sketch), Some(of)) if sketch == of => match imprinted_entity(query) {
                Some(entity) => self.sketches.get(of)?.get(entity)?.clone(),
                None => self.projected_entity(of, imprint_source(query)?)?,
            },
            (Some(_), _) => return None,
            (None, Some(of)) => self.projected_entity(of, query)?,
            (None, None) => {
                let names = self.edge_names(query).ok()?;
                let [edge] = names.as_slice() else {
                    return None;
                };
                edge.clone()
            }
        };
        let mut projected = solved.entities().filter(|(_, e)| {
            e.derivation.is_some()
                && matches!(e.name.stem().body(), NameBody::Created { sources, .. } if sources.contains(&source))
        });
        match (projected.next(), projected.next()) {
            (Some((_, e)), None) => Some(e.name.clone()),
            _ => None,
        }
    }

    /// The common source direction of the entities whose side faces border a swept cap edge. The orientation of
    /// these edges is inherited from the sketch curves. A disagreement remains unknown rather than selecting one.
    fn swept_edge_direction(&self, edge: pm_topology::EdgeRef<'_>) -> Option<bool> {
        let mut direction = None;
        for face in edge.faces() {
            for part in face_parts(face.name()) {
                if let NameBody::Created {
                    role: Token::Side,
                    sources,
                    ..
                } = part.body()
                {
                    for source in sources {
                        let next = self.entity_directions.get(source).copied().unwrap_or(Some(false))?;
                        if direction.is_some_and(|previous| previous != next) {
                            return None;
                        }
                        direction = Some(next);
                    }
                }
            }
        }
        direction.or(Some(false))
    }

    /// The direction in which an imprint face query of `entity` reads its side and its ends along `segment`, a segment
    /// of a region of the sketch `id`: along the entity ([`Reading::Own`]) unless the segment lies on an edge of the
    /// face of the sketch, then along that edge.
    ///
    /// CADFS's imprint keeps the edge of the face where an entity lies on it, and the sense of an
    /// imprint face query of such an entity refers to the direction of that edge (circles drawn on the rims of a face,
    /// a line on its side). That direction follows from the construction of the edge ([`Builder::swept_reversal`]): a
    /// cap edge inherits its swept entity's direction, a rail between two sides of the same sweep the reverse of the
    /// kernel's direction along the motion ([`Builder::swept_rail`]); both give [`Reading::Inherited`], relative to the
    /// entity's source direction. Where the constructions of the edge, or the entities of a cap edge, disagree, the
    /// direction is not known ([`Reading::Unknown`]). An edge of no sweep (of a boolean, a blend) has no construction
    /// the translation derives a direction from: the piece is read along its entity ([`Reading::Unconstructed`]).
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] if the source direction of the entity is unknown, edges of known direction
    /// under the segment disagree, or the angular resolution cannot decide the alignment with one of them.
    ///
    /// # Cost
    /// Per edge of the face a projection of the middle of the segment.
    fn runs_against_face(&self, id: &str, segment: &SketchSegment, entity: &Name) -> Result<Reading, TranslationError> {
        let Some(face) = self.face_edges.get(id) else {
            return Ok(Reading::Own);
        };
        let t = 0.5 * (segment.t0 + segment.t1);
        let middle = face.frame.global(segment.curve.eval(t));
        let Some(direction) = segment.curve.derivative(t).normalized() else {
            return Ok(Reading::Own);
        };
        let mut reversal = None;
        let (mut unknown, mut unconstructed) = (false, false);
        for edge in &face.edges {
            if !edge.lies_under(middle) {
                continue;
            }
            let (s, _) = edge.curve.project(middle, edge.t0, edge.t1);
            let Some(construction) = edge.construction else {
                unconstructed = true;
                continue;
            };
            let Some(tangent) = face.frame.local_vector(edge.curve.derivative(s)).normalized() else {
                continue;
            };
            let against = match direction.side_within(tangent, segment.bounding_box().diagonal(), LINEAR_RESOLUTION) {
                Comparison::Less => true,
                Comparison::Greater => false,
                Comparison::Within => {
                    return Err(unsupported("an inherited edge direction within the angular resolution"));
                }
            };
            let Some(inherited) = construction else {
                unknown = true;
                continue;
            };
            let next = (against != inherited) != self.source_reversed(entity)?;
            if reversal.is_some_and(|previous| previous != next) {
                return Err(unsupported("conflicting inherited edge directions"));
            }
            reversal = Some(next);
        }
        // A segment on edges of different kinds (where the edges of the face meet) is read as on the least known.
        Ok(match (unknown, reversal, unconstructed) {
            (true, _, _) | (false, Some(_), true) => Reading::Unknown,
            (false, Some(reversal), false) => Reading::Inherited(reversal),
            (false, None, true) => Reading::Unconstructed,
            (false, None, false) => Reading::Own,
        })
    }

    /// An extrude of regions of sketches, as CADFS's `extrude` defines its parameters:
    ///
    /// - `endBound` (by default `BLIND`): `BLIND` by `depth`, a negative depth turning the direction; `SYMMETRIC` by
    ///   `depth` in all, half of it to each side of the sketch; `THROUGH_ALL`; `UP_TO_NEXT`; `UP_TO_SURFACE` up to the
    ///   face or plane of `endBoundEntityFace`; `UP_TO_BODY` up to the part of `endBoundEntityBody`; `UP_TO_VERTEX` up
    ///   to the vertex or point of a sketch of `endBoundEntityVertex` ([`Builder::end_condition`]). A bound that is not
    ///   blind ignores the depth the program still writes (the default of the field CADFS hides):
    ///   neither its value nor its sign acts.
    /// - `oppositeDirection` against the normal of the sketch.
    /// - `hasSecondDirection`: a second side with `secondDirectionBound`, `secondDirectionDepth` and the entity of its
    ///   bound (`secondDirectionBoundEntityFace`, …), against the normal unless `secondDirectionOppositeDirection` is
    ///   false. Both depths are measured from the sketch. A second direction on the side of the first bounds the tool
    ///   on the side of the sketch: the region between its blind depth and the end of the first, the kernel's start
    ///   offset ([`ExtrudeStart::Offset`]) by the second depth with the first end measured from there.
    /// - `hasDraft` with `draftAngle` and `draftPullDirection`: the draft of the first side, and of both halves of a
    ///   symmetric extrude ([`Builder::draft`]); `hasSecondDirectionDraft` with the angle and the pull direction of the
    ///   second direction the draft of the second side, acting only with `hasSecondDirection`. Both are measured from
    ///   the sketch, the kernel's from its start plane: beside a second direction on the side of the first they are not
    ///   translated.
    /// - `hasOffset` with `offsetDistance` and `offsetOppositeDirection`: the offset of the end of the first side up
    ///   to an object ([`end_offset`]); `hasSecondDirectionOffset` with the fields of the second direction that of the
    ///   second side. A bound that ends at no object (blind, symmetric, through all) has no offset, and its switch
    ///   changes nothing.
    /// - `operationType` and the scope of the operation ([`Builder::sweep`]).
    /// - `bodyType` `SOLID`, the default, or `SURFACE` ([`Builder::surface`]). The parameters of a surface
    ///   (`surfaceEntities`, `surfaceOperationType`) are ignored for a solid, as for a revolve; a surface has no
    ///   draft.
    /// - `domain` `MODEL`, the default: the extrude acts on the model, where the operation on the flat pattern of sheet
    ///   metal (`flatOperationType`) changes nothing.
    ///
    /// Only the entity of the bound in effect is read; the entities of the other bounds (`endBoundEntityFace` beside
    /// `UP_TO_BODY`, `endBoundEntity` beside `UP_TO_NEXT`, …) are ignored, as `offsetDistance` without `hasOffset`.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for a parameter or a value the kernel does not have, each with its own
    /// reason; [`TranslationError::Syntax`] for a missing depth; those of [`Builder::end_condition`] and
    /// [`Builder::sweep`].
    fn extrude(&mut self, args: &[Expr]) -> Step {
        (self.started)(self.part.features().len());
        let (id, _) = args
            .get(1)
            .and_then(Expr::feature_id)
            .ok_or_else(|| syntax("the id of an extrude"))?;
        let map = args.get(2).ok_or_else(|| syntax("the parameters of an extrude"))?;
        let Expr::Map(entries) = map else {
            return Err(syntax("the parameters of an extrude"));
        };
        for (key, value) in entries {
            let supported = match key.as_str() {
                "entities"
                | "depth"
                | "operationType"
                | "oppositeDirection"
                | "symmetric"
                // The offset of an end bound up to an object, which acts only with `hasOffset` and on a bound that
                // ends at an object; without it, it is the default (25 mm or 1 in) that the later programs of the
                // library write. Its direction and the offset of the second direction likewise act only with their
                // switches ([`end_offset`]).
                | "offsetDistance"
                | "offsetOppositeDirection"
                | "secondDirectionOffsetDistance"
                | "secondDirectionOffsetOppositeDirection"
                | "hasOffset"
                | "hasSecondDirectionOffset"
                | "hasSecondDirection"
                | "secondDirectionDepth"
                | "secondDirectionOppositeDirection"
                // Read only with their switches, `hasDraft` and `hasSecondDirectionDraft`.
                | "draftAngle"
                | "draftPullDirection"
                | "secondDirectionDraftAngle"
                | "secondDirectionDraftPullDirection"
                | "hasDraft"
                | "hasSecondDirectionDraft"
                // Read only for their bound (see above).
                | "endBoundEntity"
                | "endBoundEntityFace"
                | "endBoundEntityBody"
                | "endBoundEntityVertex"
                | "secondDirectionBoundEntity"
                | "secondDirectionBoundEntityFace"
                | "secondDirectionBoundEntityBody"
                | "secondDirectionBoundEntityVertex" => true,
                "endBound" | "secondDirectionBound" => {
                    matches!(value, Expr::Name(n) if BOUNDS.iter().any(|(bound, _)| n.ends_with(bound)))
                }
                "surfaceEntities" | "surfaceOperationType" => true,
                "bodyType" => matches!(value, Expr::Name(n) if n.ends_with(".SOLID") || n.ends_with(".SURFACE")),
                // The extrude acts on the model, the default; on the flat pattern of sheet metal it is unsupported, and
                // what it does there (`flatOperationType`) changes nothing on the model.
                "domain" => matches!(value, Expr::Name(n) if n.ends_with(".MODEL")),
                "flatOperationType" => !matches!(map.get("domain"), Some(Expr::Name(n)) if n.ends_with(".FLAT")),
                _ => false,
            };
            if !supported {
                return Err(TranslationError::Unsupported(format!(
                    "extrude {key} {}",
                    describe(value)
                )));
            }
        }
        let flag = |key: &str| map.get(key) == Some(&Expr::Bool(true));
        let depth = map
            .get("depth")
            .and_then(Expr::number)
            .ok_or_else(|| syntax("the depth of an extrude"))?;
        let first = bound(map, "endBound");
        let symmetric = flag("symmetric") || first == Bound::Symmetric;
        // The direction of the program: along the normal of the sketch unless oppositeDirection; a negative depth
        // turns it.
        let negative = |value: f64| {
            compare_exact(
                value,
                0.0,
                "a value as the program gives it: its sign is a datum of the program, not a measurement",
            ) == Ordering::Less
        };
        let zero = |value: f64| {
            compare_exact(
                value,
                0.0,
                "a value as the program gives it: its sign is a datum of the program, not a measurement",
            ) == Ordering::Equal
        };
        let blind = |bound: Bound| matches!(bound, Bound::Blind | Bound::Symmetric);
        let turns = |bound: Bound, depth: f64| blind(bound) && negative(depth);
        let none = |bound: Bound, depth: f64| blind(bound) && zero(depth);
        let mut flip = flag("oppositeDirection") != turns(first, depth);
        let mut start = ExtrudeStart::Sketch;
        let first_draft = self.draft(map, "hasDraft", "draftAngle", "draftPullDirection")?;
        let second_draft = if flag("hasSecondDirection") {
            let keys = ("secondDirectionDraftAngle", "secondDirectionDraftPullDirection");
            self.draft(map, "hasSecondDirectionDraft", keys.0, keys.1)?
        } else {
            None
        };
        // The drafts of the side along the direction and of the second of two sides, as the extent comes out.
        let mut drafts = (first_draft, None);
        // A symmetric extrude through all goes through all on both sides: two sides through all.
        let extent = if symmetric && first == Bound::ThroughAll {
            drafts = (first_draft, first_draft);
            ExtrudeExtent::TwoSides {
                first: EndCondition::ThroughAll,
                second: EndCondition::ThroughAll,
            }
        } else if symmetric && blind(first) {
            ExtrudeExtent::Symmetric(depth.abs())
        } else if symmetric {
            return Err(unsupported("extrude symmetric up to an object"));
        } else if flag("hasSecondDirection") {
            let second_bound = bound(map, "secondDirectionBound");
            let second = map
                .get("secondDirectionDepth")
                .and_then(Expr::number)
                .ok_or_else(|| syntax("the depth of the second direction"))?;
            // Each direction is given against the normal of the sketch, not against the other: the first with
            // oppositeDirection, the second with secondDirectionOppositeDirection (true unless the program says
            // false), each turned by a negative depth of a blind bound. CADFS's extrude splits the tool
            // at the sketch exactly where the two differ, so they lie on opposite sides only then.
            let second_against = (map.get("secondDirectionOppositeDirection") != Some(&Expr::Bool(false)))
                != turns(second_bound, second);
            // Two directions of which one has the blind depth 0 extrude to the other side only: one side.
            if none(second_bound, second) {
                ExtrudeExtent::OneSide(self.end_condition(map, "endBound", first, depth)?)
            } else if second_against == flip {
                // On the side of the first, the second direction starts the tool at its depth; the start cap of CADFS
                // lies there, as the kernel's does at its start plane.
                if !blind(second_bound) {
                    return Err(unsupported(
                        "extrude second direction up to an object on the side of the first",
                    ));
                }
                if first_draft.is_some() || second_draft.is_some() {
                    return Err(unsupported(
                        "extrude draft beside a second direction on the side of the first",
                    ));
                }
                let offset = second.abs();
                let end = if blind(first) {
                    let beyond = compare_exact(
                        depth.abs(),
                        offset,
                        "two depths as the program gives them: which reaches farther is a datum of the program",
                    );
                    if beyond != Ordering::Greater {
                        return Err(unsupported("extrude second direction beyond the first on its side"));
                    }
                    EndCondition::Blind(depth.abs() - offset)
                } else {
                    self.end_condition(map, "endBound", first, depth)?
                };
                start = ExtrudeStart::Offset(offset);
                ExtrudeExtent::OneSide(end)
            } else if none(first, depth) {
                flip = !flip;
                drafts = (second_draft, None);
                ExtrudeExtent::OneSide(self.end_condition(map, "secondDirectionBound", second_bound, second)?)
            } else {
                drafts = (first_draft, second_draft);
                ExtrudeExtent::TwoSides {
                    first: self.end_condition(map, "endBound", first, depth)?,
                    second: self.end_condition(map, "secondDirectionBound", second_bound, second)?,
                }
            }
        } else {
            ExtrudeExtent::OneSide(self.end_condition(map, "endBound", first, depth)?)
        };
        let surface = matches!(map.get("bodyType"), Some(Expr::Name(n)) if n.ends_with(".SURFACE"));
        if surface && (drafts.0.is_some() || drafts.1.is_some()) {
            return Err(unsupported("extrude draft of a surface"));
        }
        self.sweep(
            id,
            map,
            &Sweep::Extrude {
                extent,
                flip,
                start,
                drafts,
                direction: None,
            },
        )
    }

    /// The draft of a side of the extrude `map` where its switch `has` is true: the angle under `angle` and the pull
    /// direction under `pull`. CADFS grows the profile with the distance by default and shrinks it with
    /// the pull direction (00052995 grows a circle drafted by 5°, 00137536 shrinks one with the pull direction); a
    /// negative angle turns the pull direction as well. An angle of 0 is no draft.
    ///
    /// # Errors
    /// [`TranslationError::Syntax`] for a draft without its angle.
    fn draft(&self, map: &Expr, has: &str, angle: &str, pull: &str) -> Result<Option<Draft>, TranslationError> {
        if map.get(has) != Some(&Expr::Bool(true)) {
            return Ok(None);
        }
        let angle = map
            .get(angle)
            .and_then(Expr::angle)
            .ok_or_else(|| syntax("the angle of a draft of an extrude"))?;
        let sign = compare_exact(
            angle,
            0.0,
            "an angle as the program gives it: its sign is a datum of the program, not a measurement",
        );
        if sign == Ordering::Equal {
            return Ok(None);
        }
        let pulled = map.get(pull) == Some(&Expr::Bool(true));
        Ok(Some(Draft {
            angle: angle.abs(),
            outward: pulled == (sign == Ordering::Less),
        }))
    }

    /// The end condition of the bound `bound` of the extrude `map` under the key `key` (`endBound` or
    /// `secondDirectionBound`) with the depth `depth`: blind by the magnitude of the depth, through all, up to next,
    /// or up to the object the entity of the bound names, `<key>EntityFace`, `<key>EntityBody` or `<key>EntityVertex`
    /// ([`Builder::end_plane`], [`Builder::end_body`], [`Builder::end_point`]); an end up to an object with the offset
    /// of the bound ([`end_offset`]).
    ///
    /// # Errors
    /// [`TranslationError::Syntax`] for a missing entity or offset; [`TranslationError::Unsupported`] for an entity of
    /// several objects; those of the three.
    fn end_condition(&self, map: &Expr, key: &str, bound: Bound, depth: f64) -> Result<EndCondition, TranslationError> {
        let entity = |suffix: &str| -> Result<&Expr, TranslationError> {
            let union = map
                .get(&format!("{key}{suffix}"))
                .ok_or_else(|| syntax(&format!("the entity of the bound {key}")))?;
            single(union).ok_or_else(|| unsupported(&format!("an end {key} of several objects")))
        };
        let object = match bound {
            Bound::Blind | Bound::Symmetric => return Ok(EndCondition::Blind(depth.abs())),
            Bound::ThroughAll => return Ok(EndCondition::ThroughAll),
            Bound::UpToNext => EndObject::Next,
            Bound::UpToFace => EndObject::Face(self.end_plane(entity("EntityFace")?)?),
            Bound::UpToBody => EndObject::Body(self.end_body(entity("EntityBody")?)?),
            Bound::UpToVertex => EndObject::Vertex(self.end_point(entity("EntityVertex")?)?),
        };
        Ok(EndCondition::UpTo {
            object,
            offset: end_offset(map, key)?,
        })
    }

    /// The plane an end up to a face goes to: the base plane, construction plane or face the query names
    /// ([`Builder::plane_object`]).
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for a point or a line; those of [`Builder::plane_object`].
    fn end_plane(&self, query: &Expr) -> Result<PlaneChoice, TranslationError> {
        match self.plane_object(query)? {
            PlaneObject::Plane(choice) => Ok(choice),
            PlaneObject::Point(_) | PlaneObject::Line(_) => Err(unsupported("an end up to a face that is no face")),
        }
    }

    /// The body an end up to a part goes to: the one body the query names ([`Builder::queried_bodies`]).
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for a query of several bodies; those of [`Builder::queried_bodies`].
    fn end_body(&self, query: &Expr) -> Result<Reference, TranslationError> {
        match self.queried_bodies(query)?.as_slice() {
            [one] => reference(self.state(), one.clone()),
            _ => Err(unsupported("an end up to a part named by several bodies")),
        }
    }

    /// The vertex or point of a sketch an end up to a vertex goes to ([`Builder::plane_object`]).
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for the origin of the world, a plane or a line; those of
    /// [`Builder::plane_object`].
    fn end_point(&self, query: &Expr) -> Result<Reference, TranslationError> {
        match self.plane_object(query)? {
            PlaneObject::Point(PointChoice::On(point)) => Ok(point),
            PlaneObject::Point(PointChoice::Origin) => Err(unsupported("an end up to the origin")),
            PlaneObject::Plane(_) | PlaneObject::Line(_) => Err(unsupported("an end up to a vertex that is no point")),
        }
    }

    /// A revolve of regions of sketches about a line of a sketch or a straight edge, as CADFS's
    /// `revolve` defines its parameters:
    ///
    /// - `revolveType`: `FULL` (the default) a full turn, `ONE_DIRECTION` by `angle`, `SYMMETRIC` by `angle` in all,
    ///   half of it to each side of the sketch, `TWO_DIRECTIONS` by `angle` and the other way by `angleBack`.
    /// - `oppositeDirection` turns the other way about the axis, as the kernel's `flip`.
    /// - `operationType` and the scope of the operation as for an extrude ([`Builder::sweep`]); only the default
    ///   scope, all parts.
    /// - `bodyType` `SOLID`, the default, or `SURFACE` ([`Builder::surface`]). The parameters of a surface
    ///   (`surfaceEntities`, `surfaceOperationType`) are ignored for a solid.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for a parameter or a value the kernel does not have, each with its own
    /// reason; [`TranslationError::Syntax`] for a missing angle or axis; those of [`Builder::revolve_axis`] and
    /// [`Builder::sweep`].
    fn revolve(&mut self, args: &[Expr]) -> Step {
        (self.started)(self.part.features().len());
        let (id, _) = args
            .get(1)
            .and_then(Expr::feature_id)
            .ok_or_else(|| syntax("the id of a revolve"))?;
        let map = args.get(2).ok_or_else(|| syntax("the parameters of a revolve"))?;
        let Expr::Map(entries) = map else {
            return Err(syntax("the parameters of a revolve"));
        };
        for (key, value) in entries {
            let supported = match key.as_str() {
                "entities"
                | "axis"
                | "revolveType"
                | "oppositeDirection"
                | "angle"
                | "angleBack"
                | "operationType"
                | "surfaceEntities"
                | "surfaceOperationType" => true,
                "bodyType" => matches!(value, Expr::Name(n) if n.ends_with(".SOLID") || n.ends_with(".SURFACE")),
                "defaultScope" => *value == Expr::Bool(true),
                _ => false,
            };
            if !supported {
                return Err(TranslationError::Unsupported(format!(
                    "revolve {key} {}",
                    describe(value)
                )));
            }
        }
        let angle = |key: &str| {
            map.get(key)
                .and_then(Expr::angle)
                .ok_or_else(|| syntax("an angle of a revolve"))
        };
        let extent = match map.get("revolveType") {
            None => RevolveExtent::OneSide(TAU),
            Some(Expr::Name(n)) => match n.rsplit('.').next() {
                Some("FULL") => RevolveExtent::OneSide(TAU),
                Some("ONE_DIRECTION") => RevolveExtent::OneSide(angle("angle")?),
                Some("SYMMETRIC") => RevolveExtent::Symmetric(angle("angle")?),
                Some("TWO_DIRECTIONS") => {
                    let (first, second) = (angle("angle")?, angle("angleBack")?);
                    // Both directions together by more than a full turn are unsupported, not failed.
                    match compare_with_tolerance(first + second, TAU, ANGULAR_RESOLUTION) {
                        Comparison::Greater => {
                            return Err(unsupported("revolve two directions by more than a full turn"));
                        }
                        Comparison::Less | Comparison::Within => RevolveExtent::TwoSides { first, second },
                    }
                }
                _ => return Err(unsupported(&format!("revolve revolveType {n}"))),
            },
            Some(other) => return Err(unsupported(&format!("revolve revolveType {}", describe(other)))),
        };
        let axis = map
            .get("axis")
            .and_then(single)
            .ok_or_else(|| syntax("the axis of a revolve"))?;
        let axis = self.revolve_axis(axis)?;
        let flip = map.get("oppositeDirection") == Some(&Expr::Bool(true));
        self.sweep(id, map, &Sweep::Revolve { axis, extent, flip })
    }

    /// The reference to the axis of a revolve its query names: an entity of a sketch (`sQuery`), or the one edge or face
    /// a query of the model names ([`Builder::edge_names`], [`Builder::face_names`]). The kernel's revolve turns about
    /// the line the object gives, as CADFS does: a line or a straight edge, the axis of a circle, an arc
    /// or a circular edge, the axis of a face of revolution; it fails for an object that gives none.
    ///
    /// # Errors
    /// [`TranslationError::Query`] if the query names no entity a sketch has, no edge or no face;
    /// [`TranslationError::Unsupported`] for a query of another kind and for one that names several edges or faces.
    fn revolve_axis(&self, query: &Expr) -> Result<Reference, TranslationError> {
        if let Some((sketch, entity)) = sketch_entity(query) {
            let name = self
                .sketches
                .get(sketch)
                .and_then(|entities| entities.get(entity))
                .cloned()
                .ok_or_else(|| query_error("an axis a sketch has", query))?;
            return reference(self.state(), name);
        }
        let names = match query {
            Expr::Call(_, args) if args.get(2) == Some(&Expr::Name("EDGE".to_string())) => self.edge_names(query)?,
            Expr::Call(_, args) if args.get(2) == Some(&Expr::Name("FACE".to_string())) => self.face_names(query)?,
            _ => {
                return Err(TranslationError::Unsupported(format!(
                    "revolve axis {}",
                    describe(query)
                )));
            }
        };
        match names.as_slice() {
            [one] => reference(self.state(), one.clone()),
            [] => Err(query_error("an axis named so", query)),
            [_, _, ..] => Err(unsupported("a revolve axis named by several objects")),
        }
    }

    /// Inserts the construction plane `cPlane` of the program as a plane feature and regenerates it. The objects of its
    /// `entities` keep their order, which decides the side of the normal of a plane through three points and which of
    /// two planes or lines counts first.
    ///
    /// By its `cplaneType`, with what each takes: `OFFSET` a plane and its `offset`, against the normal with
    /// `oppositeDirection`; `PLANE_POINT` a plane and a point; `THREE_POINT` three points; `LINE_POINT` a line and a
    /// point; `CURVE_POINT` a curve and a point; `MID_PLANE` two planes, with `flipAlignment` the other bisecting
    /// plane, or a line, or two points; `LINE_ANGLE` a line, its `angle`, the other way with `oppositeDirection`, and
    /// possibly a plane, a point or a second line. These other flags and `offset` mean nothing for the other types: the
    /// frames the library stores for sketches on such planes do not depend on them. `width` and `height` are the size
    /// of its display.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for another parameter or another combination of objects; those of the queries
    /// of its objects.
    fn construction_plane(&mut self, args: &[Expr]) -> Step {
        (self.started)(self.part.features().len());
        let (id, _) = args
            .get(1)
            .and_then(Expr::feature_id)
            .ok_or_else(|| syntax("the id of a plane"))?;
        let map = args.get(2).ok_or_else(|| syntax("the parameters of a plane"))?;
        let Expr::Map(entries) = map else {
            return Err(syntax("the parameters of a plane"));
        };
        for (key, value) in entries {
            if !matches!(
                key.as_str(),
                "entities"
                    | "cplaneType"
                    | "offset"
                    | "angle"
                    | "oppositeDirection"
                    | "flipAlignment"
                    | "width"
                    | "height"
            ) {
                return Err(TranslationError::Unsupported(format!(
                    "cPlane {key} {}",
                    describe(value)
                )));
            }
        }
        let flag = |key: &str| map.get(key) == Some(&Expr::Bool(true));
        let Some(Expr::Call(union, list)) = map.get("entities") else {
            return Err(syntax("the entities of a plane"));
        };
        let [Expr::List(queries)] = list.as_slice() else {
            return Err(syntax("the entities of a plane"));
        };
        if union != "qUnion" {
            return Err(syntax("the entities of a plane"));
        }
        let objects = queries
            .iter()
            .map(|q| self.plane_object(q))
            .collect::<Result<Vec<PlaneObject>, TranslationError>>()?;
        let kind = match map.get("cplaneType") {
            Some(Expr::Name(kind)) => kind.rsplit('.').next().unwrap_or(kind),
            _ => return Err(syntax("the type of a plane")),
        };
        let definition = plane_definition(
            kind,
            objects,
            &|key| map.get(key).cloned(),
            flag("oppositeDirection"),
            flag("flipAlignment"),
        )?;
        let name = self.part.new_feature_name(Token::Plane);
        self.features.insert(id.to_string(), name.clone());
        let at = self
            .part
            .insert(Feature::Plane(PlaneFeature::new(name, definition, false)));
        Ok(self.part.regenerate(at))
    }

    /// The object of an entity of a construction plane, by the type of entity its query names. An imprint face of a
    /// sketch is the plane the sketch lies on ([`Builder::sketch_plane`]).
    ///
    /// # Errors
    /// Those of the queries of faces, edges and vertices; [`TranslationError::Unsupported`] for another query.
    fn plane_object(&self, query: &Expr) -> Result<PlaneObject, TranslationError> {
        if let Some(base) = base_plane(query) {
            return Ok(PlaneObject::Plane(PlaneChoice::Base(base)));
        }
        if is_world_origin(query) {
            return Ok(PlaneObject::Point(PointChoice::Origin));
        }
        if let Some(point) = self.construction_point_of(query)? {
            return Ok(PlaneObject::Point(PointChoice::On(point)));
        }
        if let Some(plane) = self.construction_plane_of(query)? {
            return Ok(PlaneObject::Plane(PlaneChoice::On(plane)));
        }
        if let Some((placement, _)) = self.sketch_plane(query)? {
            return Ok(PlaneObject::Plane(placement));
        }
        let Expr::Call(f, args) = query else {
            return Err(query_error("an entity of a plane", query));
        };
        let of_type = |name: &str| args.iter().any(|a| matches!(a, Expr::Name(n) if n == name));
        if of_type("FACE") {
            return Ok(PlaneObject::Plane(PlaneChoice::On(self.face(query)?)));
        }
        if of_type("VERTEX") {
            let name = if f == "sQuery" {
                self.sketch_point_name(query)?
            } else {
                self.vertex_name(query)?
            };
            return Ok(PlaneObject::Point(PointChoice::On(reference(self.state(), name)?)));
        }
        if of_type("EDGE") {
            if let Some((sketch, entity)) = sketch_entity(query) {
                let name = self
                    .sketches
                    .get(sketch)
                    .and_then(|entities| entities.get(entity))
                    .cloned()
                    .ok_or_else(|| query_error("an entity a sketch has", query))?;
                return Ok(PlaneObject::Line(reference(self.state(), name)?));
            }
            return match self.edge_names(query)?.as_slice() {
                [one] => Ok(PlaneObject::Line(reference(self.state(), one.clone())?)),
                [] => Err(query_error("a line named so", query)),
                [_, _, ..] => Err(unsupported("a line of a plane named by several edges")),
            };
        }
        Err(TranslationError::Unsupported(format!(
            "plane entity {}",
            describe(query)
        )))
    }

    /// Where the sketch whose imprint face or regions a query names lies, and the turn of its coordinates: an imprint
    /// face of a sketch (`makeQuery(…, "IMPRINT", FACE, …)`) or its regions (`qSketchRegion`) lie in the plane of the
    /// sketch, and a sketch on them has its frame. Empty for another query.
    ///
    /// # Errors
    /// [`TranslationError::Query`] for a sketch the program has not made.
    fn sketch_plane(&self, query: &Expr) -> Result<Option<(PlaneChoice, PlaneTurn)>, TranslationError> {
        imprint_sketch(query, "FACE")
            .or_else(|| sketch_region_sketch(query))
            .map(|of| {
                self.placements
                    .get(of)
                    .cloned()
                    .ok_or_else(|| query_error("the plane of a sketch the program has made", query))
            })
            .transpose()
    }

    /// The reference to the construction plane a query names, `qCreatedBy(id + "F0.planeOp", FACE)`; empty for another
    /// query.
    ///
    /// # Errors
    /// [`TranslationError::Query`] if it names a feature the program has not made.
    fn construction_plane_of(&self, query: &Expr) -> Result<Option<Reference>, TranslationError> {
        let Expr::Call(f, args) = query else {
            return Ok(None);
        };
        let Some((id, "planeOp")) = args.first().and_then(Expr::feature_id) else {
            return Ok(None);
        };
        if f != "qCreatedBy" {
            return Ok(None);
        }
        let name = self
            .features
            .get(id)
            .cloned()
            .ok_or_else(|| query_error("a plane the program has made", query))?;
        reference(self.state(), name).map(Some)
    }

    /// The name of the point of a sketch `sQuery(id + "F0.wireOp", VERTEX, "E0.end")` names: a point entity by its own
    /// id, or the `start`, `end` or `center` of an entity ([`point_entity`]).
    ///
    /// # Errors
    /// [`TranslationError::Query`] if the sketch has no such point.
    fn sketch_point_name(&self, query: &Expr) -> Result<Name, TranslationError> {
        let missing = || query_error("a point a sketch has", query);
        let (sketch, id) = sketch_entity(query).ok_or_else(missing)?;
        self.sketch_point(sketch, id)?.ok_or_else(missing)
    }

    /// The name of the point `id` of the sketch `sketch` of the program, e.g. `E0.end`: a point entity by its own id,
    /// or the `start`, `end` or `center` of an entity, or a fit point of a spline ([`point_entity`],
    /// [`spline_point`]); none if the sketch has no such point.
    ///
    /// # Errors
    /// Those of [`Builder::sketch_entry`] for a sketch the program has not made.
    fn sketch_point(&self, sketch: &str, id: &str) -> Result<Option<Name>, TranslationError> {
        let Some((name, part)) = self
            .sketches
            .get(sketch)
            .and_then(|entities| point_entity(entities, id))
        else {
            return Ok(None);
        };
        let solved = &self.sketch_entry(sketch)?.sketch;
        let Ok(SketchObject::Entity(entity)) = solved.object(name) else {
            return Ok(None);
        };
        let point = match (&solved.entity(entity).geometry, part) {
            (EntityGeometry::Point(p), None) => p.point,
            (EntityGeometry::Line(l), Some("start")) => l.start,
            (EntityGeometry::Line(l), Some("end")) => l.end,
            (EntityGeometry::Arc(a), Some("start")) => a.start,
            (EntityGeometry::Arc(a), Some("end")) => a.end,
            (EntityGeometry::Arc(a), Some("center")) => a.center,
            (EntityGeometry::Circle(c), Some("center")) => c.center,
            (EntityGeometry::Ellipse(e), Some("center")) => e.center,
            (EntityGeometry::InterpolatingSpline(s), Some(part)) => match spline_point(s, part) {
                Some(point) => point,
                None => return Ok(None),
            },
            _ => return Ok(None),
        };
        Ok(Some(solved.point(point).name.clone()))
    }

    /// The name of the vertex a query of the model names:
    ///
    /// - The `CAP_VERTEX` of an extrude or a revolve from entities, `isStart`: the vertex in which the cap edges of
    ///   these entities meet ([`Builder::edge_names`] of their `CAP_EDGE`s).
    /// - `COPY`, `MERGE` of a boolean: the vertex the first query it derives from names.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for another query; [`TranslationError::Query`] if the cap edges do not meet in
    /// one vertex.
    fn vertex_name(&self, query: &Expr) -> Result<Name, TranslationError> {
        let Expr::Call(f, args) = query else {
            return Err(query_error("a vertex query", query));
        };
        if f != "makeQuery" {
            return Err(TranslationError::Unsupported(format!(
                "vertex query {}",
                describe(query)
            )));
        }
        let data = args.get(3);
        let kind = kind_of(args);
        let (_, op) = args
            .first()
            .and_then(Expr::feature_id)
            .ok_or_else(|| query_error("the feature of a vertex query", query))?;
        if op.ends_with("opBoolean") && matches!(kind, Some("COPY" | "MERGE")) {
            let derived = data
                .and_then(|d| d.get("derivedFrom"))
                .ok_or_else(|| query_error("what a boolean vertex derives from", query))?;
            let first = match derived {
                Expr::List(list) => list.first().ok_or_else(|| query_error("a derived vertex", query))?,
                one => one,
            };
            return self.vertex_name(first);
        }
        if kind != Some("CAP_VERTEX") || !is_sweep(op) {
            return Err(TranslationError::Unsupported(format!(
                "vertex query {}",
                describe(query)
            )));
        }
        let entities = match data.and_then(|d| d.get("disambiguationData")) {
            Some(Expr::List(sets)) => sets
                .iter()
                .filter_map(|set| match set {
                    Expr::Call(_, inner) => match inner.as_slice() {
                        [Expr::List(entities)] => Some(entities.clone()),
                        _ => None,
                    },
                    _ => None,
                })
                .flatten()
                .collect::<Vec<Expr>>(),
            _ => return Err(query_error("the entities of a cap vertex", query)),
        };
        let world = self.state().world();
        let mut common: Option<Vec<Name>> = None;
        for entity in entities {
            let mut map = vec![(
                "disambiguationData".to_string(),
                Expr::List(vec![Expr::Call("OSD".to_string(), vec![Expr::List(vec![entity])])]),
            )];
            if let Some(start) = data.and_then(|d| d.get("isStart")) {
                map.push(("isStart".to_string(), start.clone()));
            }
            let edge = Expr::Call(
                "makeQuery".to_string(),
                vec![
                    args[0].clone(),
                    Expr::String("CAP_EDGE".to_string()),
                    Expr::Name("EDGE".to_string()),
                    Expr::Map(map),
                ],
            );
            let mut vertices: Vec<Name> = Vec::new();
            for name in self.edge_names(&edge)? {
                if let Some(Located::Edge(e)) = self.state().locate(&name) {
                    vertices.extend(world.edge(e).vertices().filter_map(|v| v.name().cloned()));
                }
            }
            vertices.sort();
            vertices.dedup();
            common = Some(match common {
                None => vertices,
                Some(before) => before.into_iter().filter(|name| vertices.contains(name)).collect(),
            });
        }
        match common.unwrap_or_default().as_slice() {
            [one] => Ok(one.clone()),
            _ => Err(query_error("cap edges that meet in one vertex", query)),
        }
    }

    /// Inserts the tool features of the extrude, revolve or sweep `id` of the program with the parameters `map`, which
    /// sweep its regions by `sweep`: the regions of its `entities` (of a sweep its `profiles`), also of the faces of the
    /// model among them ([`Builder::profile_groups`]), grouped by sketch ([`Builder::regions`]), one feature per
    /// group, with its `operationType` (`NEW` by default, `ADD`, `REMOVE` or `INTERSECT`) on the bodies of the part;
    /// the features of an extrude all go in the direction of its first entity ([`Builder::group_sweeps`]).
    ///
    /// # Errors
    /// [`TranslationError::Query`] if the entities name no region; [`TranslationError::Unsupported`] for another
    /// operation and for an intersection of regions of several sketches; those of [`Builder::regions`] and
    /// [`Builder::group_sweeps`].
    fn sweep(&mut self, id: &str, map: &Expr, sweep: &Sweep) -> Step {
        if matches!(map.get("bodyType"), Some(Expr::Name(n)) if n.ends_with(".SURFACE")) {
            return self.surface(id, map, sweep);
        }
        let what = sweep.what();
        let entities = map
            .get(sweep.regions_key())
            .ok_or_else(|| syntax(&format!("the regions of the {what}")))?;
        let ProfileGroups { groups, leading } = match self.profile_groups(entities)? {
            Ok(groups) => groups,
            Err(failure) => return Ok(Err(failure)),
        };
        if groups.is_empty() {
            return Err(query_error("a region", entities));
        }
        let sweeps = self.group_sweeps(sweep, &groups, leading)?;
        let kind = result_kind(map, what, groups.len() == 1)?;
        let name = self.part.new_feature_name(sweep.token());
        self.features.insert(id.to_string(), name.clone());
        if kind == ResultKind::Add {
            self.added.insert(id.to_string());
        }
        for (k, (regions, sweep)) in groups.into_iter().zip(&sweeps).enumerate() {
            let name = if k == 0 {
                name.clone()
            } else {
                self.part.new_feature_name(sweep.token())
            };
            let operation = self.tool_operation(kind, &name, &regions, sweep)?;
            if let Err(failure) = self.insert_tool(id, name, regions, sweep, operation) {
                return Ok(Err(failure));
            }
        }
        Ok(Ok(()))
    }

    /// The sweep of each of `groups` of one tool feature of the program swept by `sweep`, the profiles of one sketch
    /// each (regions, or the curves of a surface): an extrude has one direction for all of them, the normal of the plane
    /// of the group `leading` (that of the first entity of the program, [`ProfileGroups::leading`]) as `sweep` turns it.
    /// A group in a plane parallel to that of the leading group goes along its own normal, against it where its plane
    /// faces the other way; a group in an oblique plane goes along the normal of the leading sketch, the direction the
    /// sketch gives ([`AxisChoice::On`]), which the kernel turns to the side of the normal of the group: it gets the
    /// `flip` that takes it the one way, against that side where the normal of the group points away from the
    /// direction. The sketch, not the face it lies on, gives the direction: a group extruded before may have changed
    /// the face. A revolve, a sweep along a path and a loft take each group as it is.
    ///
    /// # Preconditions
    /// `leading` indexes `groups`; every group has a profile.
    ///
    /// # Errors
    /// [`TranslationError::Query`] for a group that lies in no sketch.
    ///
    /// # Cost
    /// The location of the first profile of each group.
    pub(super) fn group_sweeps(
        &self,
        sweep: &Sweep,
        groups: &[Vec<Reference>],
        leading: usize,
    ) -> Result<Vec<Sweep>, TranslationError> {
        let Sweep::Extrude { flip, .. } = sweep else {
            return Ok(vec![sweep.clone(); groups.len()]);
        };
        let state = self.state();
        let sketch = |profile: &[Reference]| -> Result<u32, TranslationError> {
            match profile.first().and_then(|r| state.locate(r.name())) {
                Some(Located::Region(sketch, _) | Located::SketchEntity(sketch, _)) => Ok(sketch),
                _ => Err(TranslationError::Query(
                    "a profile of a sketch of an extrude".to_string(),
                )),
            }
        };
        let normal = |profile: &[Reference]| -> Result<Vec3, TranslationError> {
            Ok(state.sketch_at(sketch(profile)?).sketch.frame().z())
        };
        let leading_sketch = sketch(&groups[leading])?;
        let direction = state.sketch_at(leading_sketch).sketch.frame().z();
        // The leading sketch, whose normal is the direction of a group oblique to it.
        let plane = || reference(state, state.sketch_at(leading_sketch).name.clone()).map(AxisChoice::On);
        groups
            .iter()
            .map(|profile| {
                let own = normal(profile)?;
                // The normals as the tips of unit vectors, within the angular resolution.
                let (turned, along) = if own.coincides(direction, ANGULAR_RESOLUTION) {
                    (false, None)
                } else if own.coincides(-direction, ANGULAR_RESOLUTION) {
                    (true, None)
                } else {
                    // The kernel turns the direction to the side of the normal of the group. Where the direction lies
                    // in the plane of the group, the kernel fails the feature on either side.
                    let turned = match classify(own.dot(direction), ANGULAR_RESOLUTION) {
                        Comparison::Less => true,
                        Comparison::Within | Comparison::Greater => false,
                    };
                    (turned, Some(plane()?))
                };
                let mut sweep = sweep.clone();
                if let Sweep::Extrude {
                    flip: own_flip,
                    direction: own_direction,
                    ..
                } = &mut sweep
                {
                    *own_flip = *flip != turned;
                    *own_direction = along;
                }
                Ok(sweep)
            })
            .collect()
    }

    /// The operation of the tool feature named `name` of `regions` swept by `sweep` with the result kind `kind`, on the
    /// bodies of the part ([`Builder::operation_on_bodies`]).
    ///
    /// # Errors
    /// Those of [`Builder::operation_on_bodies`].
    ///
    /// # Cost
    /// That of [`Builder::operation_on_bodies`].
    fn tool_operation(
        &mut self,
        kind: ResultKind,
        name: &Name,
        regions: &[Reference],
        sweep: &Sweep,
    ) -> Result<ToolOperation, TranslationError> {
        let trial = |operation: ToolOperation| sweep.feature(name.clone(), regions.to_vec(), operation);
        self.operation_on_bodies(kind, &trial, &[])
    }

    /// The operation with the result kind `kind` of the tools of the feature `trial` builds with an operation, on the
    /// bodies of the part: an `Add` on the bodies `seeds` it copies and those its tools or the seeds touch
    /// ([`Builder::touched`]), a new body where there are none; a removal on every body but the seeds; an intersection
    /// on every body. `seeds` are the bodies a mirror or a pattern copies, which CADFS's `ADD` and
    /// `REMOVE` take as tools together with their copies (the caller subtracts them after a removal,
    /// [`Builder::insert_copies`]); empty for a feature that copies no body.
    ///
    /// # Errors
    /// [`TranslationError::Query`] if a body cannot be referred to.
    ///
    /// # Cost
    /// That of [`Builder::touched`] for an `Add`, a reference per body.
    pub(super) fn operation_on_bodies(
        &mut self,
        kind: ResultKind,
        trial: &dyn Fn(ToolOperation) -> Feature,
        seeds: &[Name],
    ) -> Result<ToolOperation, TranslationError> {
        let all = self.solid_names();
        let scope = if kind == ResultKind::Add {
            self.touched(trial, all.clone(), seeds)
        } else {
            all.clone()
        };
        let bodies = |names: &[Name]| -> Result<Vec<Reference>, TranslationError> {
            names.iter().map(|n| reference(self.state(), n.clone())).collect()
        };
        Ok(match kind {
            ResultKind::Add if scope.is_empty() => ToolOperation::NewBody,
            ResultKind::Add => ToolOperation::Add(bodies(&scope)?),
            ResultKind::Remove => {
                let others: Vec<Name> = all.iter().filter(|n| !seeds.contains(n)).cloned().collect();
                ToolOperation::Remove(bodies(&others)?)
            }
            ResultKind::Intersect => ToolOperation::Intersect(bodies(&all)?),
            ResultKind::New => ToolOperation::NewBody,
        })
    }

    /// A loft through regions of planar sketches, as CADFS's `loft` defines its parameters:
    ///
    /// - `sheetProfilesArray`: per entry the regions its `sheetProfileEntities` names, one section, in the order of the
    ///   array; each entry names regions of one sketch, and no two entries the same sketch; a face of the model is the
    ///   region of a sketch on it. The first or the last entry may name one point instead (a query of a `VERTEX`: a
    ///   point of a sketch, a vertex, the world origin), where the loft begins or ends ([`LoftPoints`]); a point between
    ///   sections or among other entities is unsupported.
    /// - `operationType` and the scope of the operation as for an extrude ([`Builder::sweep`]); the loft is one
    ///   feature, so an intersection is one too.
    /// - The start of the matching, which the program does not carry, as CADFS chooses it
    ///   ([`Builder::loft_start`]).
    /// - `connections` where `matchConnections` is true ([`Builder::loft_connection`]), and `guidesArray` where
    ///   `addGuides` is true ([`Builder::loft_guide`]).
    ///
    /// - `bodyType` `SURFACE`: the curves of the sketches its `wireProfilesArray` names (`wireProfileEntities`, one
    ///   section per entry and sketch) lofted into sheets, one feature ([`ProfileResult::Surface`]).
    ///
    /// Start and end conditions, a spine and added sections are options the kernel's loft does not have, each
    /// unsupported with its own reason; `false` for a switch of them is its default and changes nothing.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for an option or a value the kernel does not have, each with its own reason;
    /// [`TranslationError::Syntax`] for missing profiles; [`TranslationError::Query`] for a profile that names no
    /// region; those of [`Builder::regions`] and [`Builder::tool_operation`].
    fn loft(&mut self, args: &[Expr]) -> Step {
        (self.started)(self.part.features().len());
        let (id, _) = args
            .get(1)
            .and_then(Expr::feature_id)
            .ok_or_else(|| syntax("the id of a loft"))?;
        let map = args.get(2).ok_or_else(|| syntax("the parameters of a loft"))?;
        let Expr::Map(entries) = map else {
            return Err(syntax("the parameters of a loft"));
        };
        for (key, value) in entries {
            let reason = match key.as_str() {
                "sheetProfilesArray" | "operationType" | "connections" | "matchConnections" | "guidesArray"
                | "addGuides" => continue,
                "addSections" if *value == Expr::Bool(false) => continue,
                "startCondition" | "startMagnitude" => "loft startCondition",
                "endCondition" | "endMagnitude" => "loft endCondition",
                "spine" => "loft spine",
                // The curves of the sections of a surface, read with the body type.
                "wireProfilesArray" => continue,
                "bodyType" if matches!(value, Expr::Name(n) if n.ends_with(".SOLID") || n.ends_with(".SURFACE")) => {
                    continue;
                }
                "bodyType" => "loft bodyType",
                "addSections" | "sectionCount" => "loft addSections",
                _ => {
                    return Err(TranslationError::Unsupported(format!("loft {key} {}", describe(value))));
                }
            };
            return Err(unsupported(reason));
        }
        // A surface lofts the curves of its wire profiles into a sheet, a solid the regions of its sheet profiles.
        let surface = matches!(map.get("bodyType"), Some(Expr::Name(n)) if n.ends_with(".SURFACE"));
        let (array, entry) = if surface {
            ("wireProfilesArray", "wireProfileEntities")
        } else {
            ("sheetProfilesArray", "sheetProfileEntities")
        };
        let Some(Expr::List(profiles)) = map.get(array) else {
            return Err(syntax("the profiles of a loft"));
        };
        let mut sections: Vec<Vec<Reference>> = Vec::with_capacity(profiles.len());
        let mut sketches: Vec<u32> = Vec::with_capacity(profiles.len());
        let mut points = LoftPoints::NONE;
        for (k, profile) in profiles.iter().enumerate() {
            let entities = profile
                .get(entry)
                .ok_or_else(|| syntax("the entities of a profile of a loft"))?;
            let queries: Vec<&Expr> = match entities {
                Expr::Call(_, args) => args
                    .iter()
                    .flat_map(|q| match q {
                        Expr::List(list) => list.iter().collect(),
                        one => vec![one],
                    })
                    .collect(),
                _ => Vec::new(),
            };
            if queries.iter().any(|q| is_point_query(q)) {
                let point = match queries[..] {
                    [query] => match self.plane_object(query)? {
                        PlaneObject::Point(point) => point,
                        PlaneObject::Plane(_) | PlaneObject::Line(_) => return Err(query_error("a point", entities)),
                    },
                    _ => return Err(unsupported("loft point section of several entities")),
                };
                let slot = if k == 0 {
                    &mut points.first
                } else if k + 1 == profiles.len() {
                    &mut points.last
                } else {
                    return Err(unsupported("loft point section between sections"));
                };
                *slot = Some(point);
                continue;
            }
            if surface {
                let mut curves = Vec::new();
                for query in &queries {
                    curves.extend(self.curves(query, "a curve of a loft section")?);
                }
                let sketch = match curves.first().and_then(|c| self.state().locate(c.name())) {
                    Some(Located::SketchEntity(sketch, _)) => sketch,
                    _ => return Err(query_error("a curve of a sketch", entities)),
                };
                if sketches.contains(&sketch) {
                    return Err(unsupported("loft profiles in one sketch"));
                }
                sketches.push(sketch);
                sections.push(curves);
                continue;
            }
            // A face of the model as a section is the region of a sketch on it, as a face as the profile of an extrude.
            let groups = match self.profile_groups(entities)? {
                Ok(groups) => groups.groups,
                Err(failure) => return Ok(Err(failure)),
            };
            let section = match <[Vec<Reference>; 1]>::try_from(groups) {
                Ok([section]) => section,
                Err(groups) if groups.is_empty() => return Err(query_error("a region", entities)),
                Err(_) => return Err(unsupported("loft profile of regions of several sketches")),
            };
            let sketch = match self.state().locate(section[0].name()) {
                Some(Located::Region(sketch, _)) => sketch,
                _ => return Err(query_error("a region of a sketch", entities)),
            };
            if sketches.contains(&sketch) {
                return Err(unsupported("loft profiles in one sketch"));
            }
            sketches.push(sketch);
            sections.push(section);
        }
        if sketches.is_empty() {
            return Err(syntax("a section of a loft that is no point"));
        }
        let kind = result_kind(map, "loft", true)?;
        let naming = self.loft_naming(&sketches, &sections, &points);
        self.lofts.insert(id.to_string(), naming);
        let start = self.loft_start(&sketches, &sections)?;
        let connections = if map.get("matchConnections") == Some(&Expr::Bool(true)) {
            match map.get("connections") {
                Some(Expr::List(list)) => list
                    .iter()
                    .map(|c| self.loft_connection(c, &sketches))
                    .collect::<Result<_, _>>()?,
                None => Vec::new(),
                Some(_) => return Err(syntax("the connections of a loft")),
            }
        } else {
            Vec::new()
        };
        let guides = if map.get("addGuides") == Some(&Expr::Bool(true)) {
            match map.get("guidesArray") {
                Some(Expr::List(list)) => {
                    let mut curves = Vec::new();
                    for g in list {
                        curves.extend(self.loft_guide(g)?);
                    }
                    curves
                }
                None => Vec::new(),
                Some(_) => return Err(syntax("the guides of a loft")),
            }
        } else {
            Vec::new()
        };
        let sweep = Sweep::Loft {
            start,
            connections,
            guides,
            points,
        };
        let name = self.part.new_feature_name(sweep.token());
        self.features.insert(id.to_string(), name.clone());
        let profile: Vec<Reference> = sections.into_iter().flatten().collect();
        if surface {
            let at = self.part.insert(sweep.built(name, profile, ProfileResult::Surface));
            return Ok(self.part.regenerate(at));
        }
        if kind == ResultKind::Add {
            self.added.insert(id.to_string());
        }
        let operation = self.tool_operation(kind, &name, &profile, &sweep)?;
        Ok(self.insert_tool(id, name, profile, &sweep, operation))
    }

    /// What tells the faces of a loft through the sections `sections` in the sketches `sketches` (indices in the state)
    /// and the points `points` apart: the sketches of its caps, those of its first and its last section where no point
    /// lies beyond (CADFS calls its only cap the start either way, so the sketch tells the cap), and
    /// the places of the loops of every section in order around each loop, a place per segment with every entity the
    /// segment lies on ([`SketchSegment::entities`]), once where the pieces of the same entities follow each other. A
    /// section whose profile cannot be read adds no loops; its faces are then named by the entities alone.
    ///
    /// # Cost
    /// The profile of each section.
    fn loft_naming(&self, sketches: &[u32], sections: &[Vec<Reference>], points: &LoftPoints) -> LoftNaming {
        let state = self.state();
        let cap = |k: u32, point: &Option<PointChoice>| point.is_none().then(|| state.sketch_at(k).name.clone());
        let ends = [
            cap(sketches[0], &points.first),
            cap(sketches[sketches.len() - 1], &points.last),
        ];
        let mut loops = Vec::new();
        for (&sketch, section) in sketches.iter().zip(sections) {
            let regions: Vec<Name> = section.iter().map(|r| r.name().clone()).collect();
            let Ok(profiles) = state.sketch_at(sketch).sketch.profiles(&regions) else {
                continue;
            };
            for lp in profiles.iter().flat_map(|p| &p.loops) {
                let mut places: Vec<Vec<Name>> = Vec::new();
                for segment in &lp.segments {
                    let mut entities: Vec<Name> = segment.entities().cloned().collect();
                    entities.sort();
                    if places.last() != Some(&entities) {
                        places.push(entities);
                    }
                }
                if places.len() > 1 && places.first() == places.last() {
                    places.pop();
                }
                loops.push(places);
            }
        }
        LoftNaming {
            ends,
            loops,
            sections: sketches.len() + usize::from(points.first.is_some()) + usize::from(points.last.is_some()),
        }
    }

    /// The start of the matching of a loft through the sections `sections` in the sketches `sketches` (indices in the
    /// state), as CADFS chooses it: the start of the first line or arc that is no construction geometry,
    /// as the program draws it, in the sketch of the first section whose profile has corners. None where no section has
    /// corners (rings against rings start at their seams) or that sketch has no such line or arc.
    ///
    /// # Errors
    /// [`TranslationError::Query`] if the point cannot be referred to.
    ///
    /// # Cost
    /// The profile of each section up to the first with corners.
    fn loft_start(&self, sketches: &[u32], sections: &[Vec<Reference>]) -> Result<Option<Reference>, TranslationError> {
        let state = self.state();
        for (&sketch, section) in sketches.iter().zip(sections) {
            let entry = state.sketch_at(sketch);
            let regions: Vec<Name> = section.iter().map(|r| r.name().clone()).collect();
            let has_corners = entry
                .sketch
                .profiles(&regions)
                .is_ok_and(|profiles| profiles.first().is_some_and(|p| !p.loops[0].corners.is_empty()));
            if !has_corners {
                continue;
            }
            let point = self
                .features
                .iter()
                .find(|(_, name)| **name == entry.name)
                .and_then(|(id, _)| self.starts.get(id));
            return point.map(|p| reference(state, p.clone())).transpose();
        }
        Ok(None)
    }

    /// The guide `{ "guideEntities": qUnion([…]), "guideDerivativeType": …, "guideDerivativeMagnitude": … }` of a loft:
    /// the curves its entities name, each an entity of a sketch that is no point (`sQuery`), the curves of a sketch
    /// that are no construction geometry (`qConstructionFilter(qBodyType(qCreatedBy(id + "F0", EDGE), BodyType.WIRE),
    /// ConstructionObject.NO)`), or the edges an edge query names ([`Builder::edge_names`]). CADFS joins
    /// the curves of one guide into a chain, as the kernel's loft joins the curves that share their ends. The kernel's
    /// guide holds the position of the loft only, which is CADFS's `DEFAULT`; its magnitude then means
    /// nothing.
    ///
    /// # Errors
    /// [`TranslationError::Syntax`] for a guide without entities; [`TranslationError::Query`] if a query names no
    /// entity a sketch has, a sketch without curves, or no edge; [`TranslationError::Unsupported`] for a point of a
    /// sketch, for another query, and for a derivative type other than `DEFAULT`.
    fn loft_guide(&self, guide: &Expr) -> Result<Vec<Reference>, TranslationError> {
        match guide.get("guideDerivativeType") {
            None => {}
            Some(Expr::Name(kind)) if kind.ends_with(".DEFAULT") => {}
            Some(other) => {
                return Err(TranslationError::Unsupported(format!(
                    "loft guide derivative {}",
                    describe(other)
                )));
            }
        }
        let entities = guide
            .get("guideEntities")
            .ok_or_else(|| syntax("the entities of a guide of a loft"))?;
        let queries: Vec<&Expr> = match entities {
            Expr::Call(_, args) => args
                .iter()
                .flat_map(|q| match q {
                    Expr::List(list) => list.iter().collect(),
                    one => vec![one],
                })
                .collect(),
            _ => Vec::new(),
        };
        if queries.is_empty() {
            return Err(syntax("the entities of a guide of a loft"));
        }
        let mut curves = Vec::new();
        for query in queries {
            curves.extend(self.curves(query, "a loft guide")?);
        }
        Ok(curves)
    }

    /// The curves one query of a guide of a loft or of the path of a sweep names, `what` (e.g. "a loft guide"): an
    /// entity of a sketch that is no point (`sQuery`), the curves of a sketch that are no construction geometry
    /// ([`sketch_wires`]), or the edges an edge query names ([`Builder::edge_names`]).
    ///
    /// # Errors
    /// [`TranslationError::Query`] if the query names no entity a sketch has, a sketch without curves, or no edge;
    /// [`TranslationError::Unsupported`] for a point of a sketch and for another query.
    pub(super) fn curves(&self, query: &Expr, what: &str) -> Result<Vec<Reference>, TranslationError> {
        if let Some((sketch, entity)) = sketch_entity(query) {
            let name = self
                .sketches
                .get(sketch)
                .and_then(|entities| entities.get(entity))
                .cloned()
                .ok_or_else(|| query_error(&format!("{what} a sketch has"), query))?;
            let solved = &self.sketch_entry(sketch)?.sketch;
            let Ok(SketchObject::Entity(entity)) = solved.object(&name) else {
                return Err(query_error("an entity of a sketch", query));
            };
            if matches!(solved.entity(entity).geometry, EntityGeometry::Point(_)) {
                return Err(unsupported(&format!("{what} of a point")));
            }
            return Ok(vec![reference(self.state(), name)?]);
        }
        if let Some(sketch) = sketch_wires(query) {
            let solved = &self.sketch_entry(sketch)?.sketch;
            let curves: Vec<Name> = solved
                .entities()
                .filter(|(_, e)| !e.construction && !matches!(e.geometry, EntityGeometry::Point(_)))
                .map(|(_, e)| e.name.clone())
                .collect();
            if curves.is_empty() {
                return Err(query_error("a sketch with curves", query));
            }
            return curves.into_iter().map(|name| reference(self.state(), name)).collect();
        }
        let edge = matches!(query, Expr::Call(_, args) if args.get(2) == Some(&Expr::Name("EDGE".to_string())));
        if !edge {
            return Err(TranslationError::Unsupported(format!("{what} {}", describe(query))));
        }
        let names = self.edge_names(query)?;
        if names.is_empty() {
            return Err(query_error(&format!("{what} named so"), query));
        }
        names.into_iter().map(|name| reference(self.state(), name)).collect()
    }

    /// The connection `{ "connectionEntities": qUnion([…]), "connectionEdgeQueries": …, "connectionEdgeParameters": …
    /// }` of a loft through the sections in the sketches `sketches` (indices in the state, in the order of the
    /// sections): per section the one point of its sketch among the entities, the start or the end of an entity
    /// (`sQuery(id + "F0.wireOp", VERTEX, "E1.end")`), as the fraction 0 or 1 of the range of its curve, which runs
    /// from the start of the entity to its end. CADFS uses the connections only where `matchConnections`
    /// is true; the caller reads them only then.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for a point on an edge at a parameter, a vertex of the model, a point that is
    /// no end of an entity, and a section with no point or two; [`TranslationError::Syntax`] for another form.
    fn loft_connection(&self, connection: &Expr, sketches: &[u32]) -> Result<LoftConnection, TranslationError> {
        let queries = |key: &str| -> Result<Vec<&Expr>, TranslationError> {
            match connection.get(key) {
                Some(Expr::Call(f, args)) if f == "qUnion" => Ok(args
                    .iter()
                    .flat_map(|q| match q {
                        Expr::List(list) => list.iter().collect(),
                        one => vec![one],
                    })
                    .collect()),
                _ => Err(syntax("the queries of a connection of a loft")),
            }
        };
        if !queries("connectionEdgeQueries")?.is_empty() {
            return Err(unsupported("loft connection on an edge"));
        }
        let mut points: Vec<Option<ProfilePoint>> = vec![None; sketches.len()];
        for query in queries("connectionEntities")? {
            let Some((sketch, id)) = sketch_entity(query) else {
                return Err(unsupported("loft connection of a vertex of the model"));
            };
            let missing = || query_error("a point a sketch has", query);
            let entities = self.sketches.get(sketch).ok_or_else(missing)?;
            let (entity, part) = point_entity(entities, id).ok_or_else(missing)?;
            let at = match part {
                Some("start") => 0.0,
                Some("end") => 1.0,
                _ => return Err(unsupported("loft connection at a point that is no end of an entity")),
            };
            let name = self.features.get(sketch).ok_or_else(missing)?;
            let section = match self.state().locate(name) {
                Some(Located::Sketch(index)) => sketches.iter().position(|&s| s == index),
                _ => None,
            };
            let Some(section) = section else {
                return Err(unsupported("loft connection off its sections"));
            };
            if points[section].is_some() {
                return Err(unsupported("loft connection with two points on a section"));
            }
            points[section] = Some(ProfilePoint {
                entity: reference(self.state(), entity.clone())?,
                at,
            });
        }
        let points = points
            .into_iter()
            .collect::<Option<Vec<_>>>()
            .ok_or_else(|| unsupported("loft connection without a point on a section"))?;
        Ok(LoftConnection { points })
    }

    /// A fillet of constant radius along edges and the edges of faces, with or without tangent propagation.
    ///
    /// `allowEdgeOverflow : false` asks to keep the edges a blend overflows, [`Overflow::KeepEdgeOrFallback`]: the ball
    /// rolls along such an edge where the blend can build that, and the round notches where not, as the system of the
    /// references does. Where a contact curve overflows a whole rim (a round wider than the side it stands on, around a
    /// ring) no cliff edge is built yet, and the shape is the notch's. Library part 00805167 shows the difference: four
    /// rounds of radius 3 overflowing a convex edge of 6.6° on an extrusion 7 deep take 17.887 mm² per corner with the
    /// notch, 16.695 mm² in CADFS. Without it, or with `true`, the program leaves the overflow to the
    /// defaults of its system, which resolve it by the convexity of the
    /// overflowed edge as the blend does, [`Overflow::ByConvexity`].
    ///
    /// `tangentPropagation` reads the tangential edges from the body before the feature
    /// ([`Propagation::BodyAsGiven`]): the references of the library stop a round where an edge nobody chose continues
    /// it only over the rim of another round of the same feature (library part 00843391, whose plate keeps 11087.93
    /// mm³ where rounding on leaves 10650.34).
    ///
    /// `tangentPropagation` propagates only when the program says `true`: a parameter the program leaves out is unset,
    /// which the language reads as false, and no program of the library writes `false`. Library part 00513087 shows it:
    /// its two rounds of radius 5 without the parameter are two cylinders in the reference, and propagated they run on
    /// over the arcs of an earlier round into a pocket.
    ///
    /// `crossSection : FilletCrossSection.CONIC` is the conic of [`FilletCrossSection::Conic`] with the shoulder at
    /// `rho`, [`DEFAULT_CONIC_RHO`] where the program leaves it out; a `rho` beside the circle shapes nothing. The cross
    /// section by curvature, variable radii, a partial fillet and settings per vertex are unsupported, each with its own
    /// reason; chamfers are another operation.
    fn fillet(&mut self, args: &[Expr]) -> Step {
        let (id, _) = args
            .get(1)
            .and_then(Expr::feature_id)
            .ok_or_else(|| syntax("the id of a fillet"))?;
        let map = args.get(2).ok_or_else(|| syntax("the parameters of a fillet"))?;
        let Expr::Map(entries) = map else {
            return Err(syntax("the parameters of a fillet"));
        };
        let mut entries: Vec<&(String, Expr)> = entries.iter().collect();
        entries.sort_by_key(|(key, _)| key != "crossSection");
        for (key, value) in entries {
            let supported = match key.as_str() {
                "entities" | "radius" | "tangentPropagation" | "allowEdgeOverflow" | "defaultsChanged" => true,
                "crossSection" => matches!(value, Expr::Name(n) if n.ends_with(".CIRCULAR") || n.ends_with(".CONIC")),
                // The shape of a conic cross section, which an unsupported cross section reports first.
                "rho" => true,
                "vertexSettings" => *value == Expr::List(Vec::new()),
                "isVariable" | "isPartial" => *value == Expr::Bool(false),
                _ => false,
            };
            if !supported {
                return Err(TranslationError::Unsupported(format!(
                    "fillet {key} {}",
                    describe(value)
                )));
            }
        }
        let radius = map
            .get("radius")
            .and_then(Expr::number)
            .ok_or_else(|| syntax("the radius of a fillet"))?;
        let propagate = map.get("tangentPropagation") == Some(&Expr::Bool(true));
        let targets = self.blend_targets(map, "fillet")?;
        let name = self.part.new_feature_name(Token::Fillet);
        self.features.insert(id.to_string(), name.clone());
        let overflow = if map.get("allowEdgeOverflow") == Some(&Expr::Bool(false)) {
            Overflow::KeepEdgeOrFallback
        } else {
            Overflow::ByConvexity
        };
        let cross_section = match map.get("crossSection") {
            Some(Expr::Name(n)) if n.ends_with(".CONIC") => FilletCrossSection::Conic {
                rho: match map.get("rho") {
                    Some(rho) => rho.number().ok_or_else(|| syntax("the rho of a fillet"))?,
                    None => DEFAULT_CONIC_RHO,
                },
            },
            _ => FilletCrossSection::Circular,
        };
        let feature = FilletFeature::new(
            name,
            vec![FilletSet {
                targets,
                size: radius,
                controls: Vec::new(),
            }],
            propagate,
        )
        .with_propagation(program_propagation(propagate))
        .with_overflow(overflow)
        .with_cross_section(cross_section);
        let at = self.part.insert(Feature::Fillet(feature));
        Ok(self.part.regenerate(at))
    }

    /// A chamfer along edges and the edges of faces, with or without tangent propagation, as a fillet reads them.
    ///
    /// `width` alone or `ChamferType.EQUAL_OFFSETS` is [`ChamferMeasure::Equal`]. `ChamferType.TWO_OFFSETS` with
    /// `width1` = `width2`, and `ChamferType.OFFSET_ANGLE` at 45°, have equal offsets at a right-angled edge and no
    /// side, and are equal measures too: `oppositeDirection` means nothing for them. Any other measure has a side per
    /// edge ([`Self::chamfer_flips`]): the edges that want the same `flip` make a set.
    ///
    /// At right-angled edges `width1` and the `width` of an angle are the distance of the contact curve from the edge
    /// on the first face, `width2` and `width` · tan(`angle`) on the other; `width` at 45° is the distance on either
    /// face. At edges that are not right-angled the numbers are lengths along the supports ([`ChamferMeasure`]).
    fn chamfer(&mut self, args: &[Expr]) -> Step {
        let (id, _) = args
            .get(1)
            .and_then(Expr::feature_id)
            .ok_or_else(|| syntax("the id of a chamfer"))?;
        let map = args.get(2).ok_or_else(|| syntax("the parameters of a chamfer"))?;
        let Expr::Map(entries) = map else {
            return Err(syntax("the parameters of a chamfer"));
        };
        for (key, value) in entries {
            let known = matches!(
                key.as_str(),
                "entities"
                    | "width"
                    | "width1"
                    | "width2"
                    | "angle"
                    | "chamferType"
                    | "oppositeDirection"
                    | "tangentPropagation"
                    | "defaultsChanged"
            );
            if !known {
                return Err(TranslationError::Unsupported(format!(
                    "chamfer {key} {}",
                    describe(value)
                )));
            }
        }
        let length = |key: &str| {
            map.get(key)
                .and_then(Expr::number)
                .ok_or_else(|| syntax(&format!("the {key} of a chamfer")))
        };
        let equal = |width: f64| ChamferMeasure::Equal { width };
        let measure = match map.get("chamferType") {
            None => equal(length("width")?),
            Some(Expr::Name(kind)) if kind.ends_with(".EQUAL_OFFSETS") => equal(length("width")?),
            Some(Expr::Name(kind)) if kind.ends_with(".TWO_OFFSETS") => ChamferMeasure::TwoOffsets {
                first: length("width1")?,
                second: length("width2")?,
                flip: false,
            },
            // An angle of 45 degrees is an equal chamfer at every opening, as parts of the other system show: at an
            // edge whose normals enclose 45 degrees (where a chord at that angle would never reach the other support)
            // the contact curves of three parts lie at width · tan(a/2) on both sides, those of an equal chamfer.
            Some(Expr::Name(kind)) if kind.ends_with(".OFFSET_ANGLE") => {
                let angle = map
                    .get("angle")
                    .and_then(Expr::angle)
                    .ok_or_else(|| syntax("the angle of a chamfer"))?;
                match compare_with_tolerance(angle, FRAC_PI_4, ANGULAR_RESOLUTION) {
                    Comparison::Within => equal(length("width")?),
                    Comparison::Less | Comparison::Greater => ChamferMeasure::OffsetAngle {
                        width: length("width")?,
                        angle,
                        flip: false,
                    },
                }
            }
            Some(other) => {
                return Err(TranslationError::Unsupported(format!(
                    "chamfer chamferType {}",
                    describe(other)
                )));
            }
        };
        let propagate = map.get("tangentPropagation") == Some(&Expr::Bool(true));
        let targets = self.blend_targets(map, "chamfer")?;
        let sets = if !measure.has_side() {
            vec![ChamferSet { targets, measure }]
        } else {
            let opposite = map.get("oppositeDirection") == Some(&Expr::Bool(true));
            self.chamfer_sets(map, measure, opposite)?
        };
        let name = self.part.new_feature_name(Token::Chamfer);
        self.features.insert(id.to_string(), name.clone());
        let at = self.part.insert(Feature::Chamfer(
            ChamferFeature::new(name, sets, propagate).with_propagation(program_propagation(propagate)),
        ));
        Ok(self.part.regenerate(at))
    }

    /// The sets of a chamfer with a side: the edges `entities` name, by the `flip` of [`Self::chamfer_flips`].
    ///
    /// # Errors
    /// As for [`Self::chamfer_flips`].
    fn chamfer_sets(
        &self,
        map: &Expr,
        measure: ChamferMeasure,
        opposite: bool,
    ) -> Result<Vec<ChamferSet>, TranslationError> {
        let flips = self.chamfer_flips(map, opposite)?;
        if flips.is_empty() {
            // Only smooth edges named: the feature gets them all and says what it thinks of them, as without a side.
            return Ok(vec![ChamferSet {
                targets: self.blend_targets(map, "chamfer")?,
                measure,
            }]);
        }
        let state = self.state();
        [false, true]
            .into_iter()
            .filter_map(|flip| {
                let names: Vec<Name> = flips
                    .iter()
                    .filter(|(_, f)| *f == flip)
                    .map(|(n, _)| n.clone())
                    .collect();
                (!names.is_empty()).then_some((names, flip))
            })
            .map(|(names, flip)| {
                Ok(ChamferSet {
                    targets: names
                        .into_iter()
                        .map(|n| reference(state, n))
                        .collect::<Result<Vec<Reference>, TranslationError>>()?,
                    measure: measure.with_flip(flip),
                })
            })
            .collect()
    }

    /// Per sharp edge the `entities` of a chamfer name, whether it needs `flip`: the rule the programs of the library
    /// follow for which face of an edge the first number of a chamfer is measured on. Edges in the order of their
    /// queries:
    ///
    /// 1. An edge that shares a face with an edge already decided keeps that face in its role: the first face stays
    ///    the first. Except a merged face shared by edges that do not touch: the faces of two bosses joined on a wall.
    /// 2. Otherwise the first face of the edge is the one left of its direction from outside for a cap edge or a split,
    ///    the one right of it for a swept edge or an intersection: `oppositeDirection` swaps them.
    ///
    /// Our cap edges run along their sketch entities, so the rule is in effect that the other kernel measures from the
    /// left of the entity along which it runs; its swept edges run against ours. The first face is on the right of the
    /// edge where `flip` is false: the first offset belongs to the left support, and a contact curve lies at the offset
    /// of the other support ([`ChamferMeasure`]).
    ///
    /// A cap face named as a whole starts from the edge next to its sketch entity that comes first by
    /// [`sketch_entity_order`], as a cap edge; the other edges share the cap, so that the rule above keeps it in its
    /// role.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] with `chamfer side of a face` for `entities` that name a face that is no cap
    /// or a cap with no edge beside a sketch entity; with `chamfer side of a <kind>` where the rule has to decide by a
    /// kind of query it has no data for.
    fn chamfer_flips(&self, map: &Expr, opposite: bool) -> Result<Vec<(Name, bool)>, TranslationError> {
        let Some(Expr::Call(_, union)) = map.get("entities") else {
            return Err(syntax("the entities of a chamfer"));
        };
        let [Expr::List(queries)] = union.as_slice() else {
            return Err(syntax("the entities of a chamfer"));
        };
        let state = self.state();
        let world = state.world();
        let mut pending: Vec<(Name, EdgeId, &str)> = Vec::new();
        for query in queries {
            let Expr::Call(_, args) = query else {
                return Err(query_error("an edge or a face", query));
            };
            if args.get(2) != Some(&Expr::Name("EDGE".to_string())) {
                if kind_of(args) != Some("CAP_FACE") {
                    return Err(unsupported("chamfer side of a face"));
                }
                for name in self.target_names(query)? {
                    let Some(Located::Face(face)) = state.locate(&name) else {
                        return Err(query_error("an edge or a face", query));
                    };
                    let mut edges: Vec<(Name, EdgeId, (u8, u32))> = Vec::new();
                    for lane in world.face(face).lanes() {
                        let edge = lane.edge();
                        let Some(other) = edge.lanes().find(|l| l.face().id() != face) else {
                            continue;
                        };
                        let order = sketch_entity_order(other.face().name()).unwrap_or((NO_SKETCH_ENTITY, 0));
                        if !edge.is_smooth() && pending.iter().all(|(_, known, _)| *known != edge.id()) {
                            let name = edge.name().cloned().ok_or_else(|| syntax("a named edge"))?;
                            edges.push((name, edge.id(), order));
                        }
                    }
                    edges.sort_by_key(|&(_, _, order)| order);
                    if edges.first().is_none_or(|&(_, _, (kind, _))| kind == NO_SKETCH_ENTITY) {
                        return Err(unsupported("chamfer side of a face"));
                    }
                    pending.extend(edges.into_iter().map(|(name, edge, _)| (name, edge, "CAP_EDGE")));
                }
                continue;
            }
            let kind = kind_of(args).unwrap_or_default();
            for name in self.edge_names(query)? {
                if let Some(Located::Edge(edge)) = state.locate(&name)
                    && !world.edge(edge).is_smooth()
                    && pending.iter().all(|(_, known, _)| *known != edge)
                {
                    pending.push((name, edge, kind));
                }
            }
        }
        let mut decided: Vec<ChamferSide> = Vec::new();
        let mut flips = Vec::with_capacity(pending.len());
        while !pending.is_empty() {
            let shared = pending
                .iter()
                .enumerate()
                .find_map(|(i, (_, edge, _))| ChamferSide::shared(world, *edge, &decided).map(|first| (i, first)));
            let (at, first) = match shared {
                Some(found) => found,
                None => {
                    let (_, edge, kind) = pending[0];
                    (0, ChamferSide::first_of(world, edge, kind, opposite)?)
                }
            };
            let (name, edge, _) = pending.remove(at);
            let side = ChamferSide::new(world, edge, first);
            flips.push((name, side.flip));
            decided.push(side);
        }
        Ok(flips)
    }

    /// The references to what the `entities` of a fillet or a chamfer name: the edges and faces of the queries of its
    /// union, sorted, in the current state.
    ///
    /// # Parameters
    /// - `map`: the parameters of the operation.
    /// - `feature`: what the operation is, for the reasons of a failure.
    ///
    /// # Returns
    /// The references; smooth edges left out unless they are all that is named.
    ///
    /// # Errors
    /// [`TranslationError::Syntax`] for `entities` that are no union; the error of a query, or that of the first query
    /// that names nothing where none names anything.
    fn blend_targets(&self, map: &Expr, feature: &str) -> Result<Vec<Reference>, TranslationError> {
        let Some(Expr::Call(f, union)) = map.get("entities") else {
            return Err(syntax(&format!("the entities of a {feature}")));
        };
        let [Expr::List(queries)] = union.as_slice() else {
            return Err(syntax(&format!("the entities of a {feature}")));
        };
        if f != "qUnion" {
            return Err(syntax(&format!("the entities of a {feature}")));
        }
        // A query that names nothing drops out of the union, as CADFS evaluates a union: the edge it
        // named is gone by this feature. Only a union that names nothing at all fails.
        let mut names = Vec::new();
        let mut missing = None;
        for query in queries {
            let hits = match self.target_names(query) {
                Err(TranslationError::Query(_)) if self.names_what_is_absent(query) => Vec::new(),
                other => other?,
            };
            if hits.is_empty() {
                missing.get_or_insert_with(|| query_error("an edge or a face named so", query));
            }
            names.extend(hits);
        }
        if names.is_empty()
            && let Some(failure) = missing
        {
            for query in queries {
                names.extend(self.names_on_the_older_body(query));
            }
            if names.is_empty() {
                return Err(failure);
            }
        }
        names.sort();
        names.dedup();
        let state = self.state();
        // A smooth edge among the named ones rounds nothing, and the system of the programs passes over it: library
        // parts 00309251 and 00691410 name the edge where a line of a profile runs into its fillet arc together with
        // sharp edges, and build. The feature refuses an edge named on its own, which a user wants to hear about, so
        // the translation leaves it out here. Where nothing else is named the feature's error stands.
        let sharp: Vec<Name> = names.iter().filter(|&n| !is_smooth_edge(state, n)).cloned().collect();
        if !sharp.is_empty() {
            names = sharp;
        }
        names.into_iter().map(|n| reference(state, n)).collect()
    }

    /// The names of the edges or the faces a query among the targets of a blend names, in the current state.
    ///
    /// # Errors
    /// [`TranslationError::Query`] for a query that is neither of an edge nor of a face or does not resolve; what
    /// resolving it reports otherwise.
    fn target_names(&self, query: &Expr) -> Result<Vec<Name>, TranslationError> {
        match query {
            Expr::Call(_, q) if q.get(2) == Some(&Expr::Name("EDGE".to_string())) => self.edge_names(query),
            Expr::Call(_, q) if q.get(2) == Some(&Expr::Name("FACE".to_string())) => {
                let pieces = self.faces_matching(&self.face_criteria(query)?);
                Ok(match query {
                    Expr::Call(_, q) if kind_of(q) == Some("SPLIT") => self.pieces_beside(pieces, q.get(3)),
                    _ => pieces,
                })
            }
            _ => Err(query_error("an edge or a face", query)),
        }
    }

    /// What `query`, in a union of a blend none of which names anything, names where a tool was added to an older body:
    /// a cap edge of that tool whose cap lay on a plane face of the body is now the edge of its wall on that face, and
    /// a swept edge of it with an entity of an older sketch is now the edge between its wall and the wall of that
    /// entity. A merge or a split names what the edges it derives from name. Nothing for any other query; a query that
    /// fails so names nothing.
    ///
    /// # Cost
    /// Per query a pass over the edges of the world, as [`Builder::edges_meeting`].
    fn names_on_the_older_body(&self, query: &Expr) -> Vec<Name> {
        let Expr::Call(_, args) = query else {
            return Vec::new();
        };
        let Some((id, op)) = args.first().and_then(Expr::feature_id) else {
            return Vec::new();
        };
        let data = args.get(3);
        let kind = kind_of(args);
        if op.ends_with("opBoolean") && matches!(kind, Some("MERGE" | "SPLIT")) {
            let derived: Vec<&Expr> = match data.and_then(|d| d.get("derivedFrom")) {
                Some(Expr::List(list)) => list.iter().collect(),
                Some(one) => vec![one],
                None => Vec::new(),
            };
            return derived
                .into_iter()
                .flat_map(|d| self.names_on_the_older_body(d))
                .collect();
        }
        if !is_sweep(op) || !self.added.contains(id) {
            return Vec::new();
        }
        let (Ok(creators), Ok(entities)) = (self.creators(id), self.named_entities(data, query)) else {
            return Vec::new();
        };
        match kind {
            Some("CAP_EDGE") => {
                let wall = FaceCriterion {
                    creators,
                    roles: &[Token::Side],
                    entities,
                    rule: FaceRule::Each,
                    scope: Vec::new(),
                    through: Vec::new(),
                };
                let criteria = [EdgeCriterion::OnAnOlderPlane { wall: wall.clone() }];
                let found = self.edges_meeting(&criteria).unwrap_or_default();
                found
                    .into_iter()
                    .filter(|name| self.lies_across_its_wall(name, &wall))
                    .collect()
            }
            Some("SWEPT_EDGE") => {
                let creators: Vec<Name> = self.features.values().cloned().collect();
                let walls = self.walls_of(&creators, &entities);
                if walls.len() < 2 {
                    return Vec::new();
                }
                self.edges_meeting(&[EdgeCriterion::Sides {
                    creators,
                    walls,
                    through: Vec::new(),
                }])
                .unwrap_or_default()
            }
            _ => Vec::new(),
        }
    }

    /// Whether the edge `name` lies between a face of `wall` and a plane perpendicular to that face at the edge: the
    /// plane of a cap, across the sweep of the wall.
    ///
    /// # Cost
    /// One lookup of the edge and one evaluation per face.
    fn lies_across_its_wall(&self, name: &Name, wall: &FaceCriterion) -> bool {
        let state = self.state();
        let Some(Located::Edge(edge)) = state.locate(name) else {
            return false;
        };
        let world = state.world();
        let edge = world.edge(edge);
        let (t, size) = ((edge.t0() + edge.t1()) / 2.0, edge.space_box().diagonal());
        let normal_of = |lane: LaneRef<'_>| {
            let uv = lane.pcurve().eval(t);
            lane.face().surface().normal(uv.x, uv.y)
        };
        let lanes: Vec<LaneRef<'_>> = edge.lanes().collect();
        let [a, b] = lanes[..] else {
            return false;
        };
        let (on_wall, other) = if wall.matches(a.face().name()) { (a, b) } else { (b, a) };
        matches!(other.face().surface(), Surface::Plane(_))
            && normal_of(on_wall).is_perpendicular_within(normal_of(other), size, LINEAR_RESOLUTION)
    }

    /// True if `query` mentions a feature the program has not made by this statement, or an entity or a point
    /// ([`point_entity`]) no sketch has. CADFS evaluates such a query to nothing, as any object the
    /// program does not have: a feature by a raw id that no statement creates, or a feature of a later statement.
    ///
    /// # Cost
    /// One walk of the expression.
    fn names_what_is_absent(&self, query: &Expr) -> bool {
        let mut absent = false;
        query.walk(&mut |e| {
            if let Some((id, op)) = e.feature_id()
                && !op.ends_with("wireOp")
                && !op.ends_with("imprint")
                && !self.features.contains_key(id)
                && !self.sketches.contains_key(id)
            {
                absent = true;
            }
            if let Expr::Call(f, args) = e
                && f == "sQuery"
                && sketch_entity(e).is_some_and(|(sketch, entity)| {
                    // The lines of the profile of a hole are no entities of a sketch of the program.
                    !self.hole_points.contains_key(sketch)
                        && self.sketches.get(sketch).is_none_or(|entities| {
                            if matches!(args.get(1), Some(Expr::Name(k)) if k == "VERTEX") {
                                point_entity(entities, entity).is_none()
                            } else {
                                entities.get(entity).is_none()
                            }
                        })
                })
            {
                absent = true;
            }
        });
        absent
    }

    /// The names of the edges in the current state an edge query names: the edges between two faces that meet one of
    /// its criteria; with a true dependency that tells them apart only one ([`dependency_tells_apart`]).
    ///
    /// # Errors
    /// Those of [`Builder::edge_criteria`]; [`TranslationError::Unsupported`] for several edges a true dependency
    /// would tell apart.
    fn edge_names(&self, query: &Expr) -> Result<Vec<Name>, TranslationError> {
        let names = self.edges_meeting(&self.edge_criteria(query)?)?;
        let tells_apart = match query {
            Expr::Call(_, args) => dependency_tells_apart(args),
            _ => false,
        };
        if tells_apart && names.len() > 1 {
            let data = match query {
                Expr::Call(_, args) => args.get(3),
                _ => None,
            };
            let told = self.told_by_dependency(names, data, false)?;
            if told.len() != 1 {
                return Err(unsupported("edges a true dependency tells apart"));
            }
            return Ok(told);
        }
        Ok(names)
    }

    /// The names of the edges of the current state that meet one of `criteria`.
    ///
    /// # Errors
    /// [`TranslationError::Syntax`] for such an edge without a name.
    ///
    /// # Cost
    /// One pass over the edges of the world.
    fn edges_meeting(&self, criteria: &[EdgeCriterion]) -> Result<Vec<Name>, TranslationError> {
        let world = self.state().world();
        let mut names = Vec::new();
        for (id, edge) in world.edges().iter() {
            let faces: Vec<Name> = edge.lanes().map(|l| world.lane(l).face().name().clone()).collect();
            let [a, b] = faces.as_slice() else {
                continue;
            };
            if criteria
                .iter()
                .any(|c| (c.matches(a, b) || c.matches(b, a)) && c.touches(world.edge(id)))
            {
                names.push(edge.name().cloned().ok_or_else(|| syntax("a named edge"))?);
            }
        }
        Ok(names)
    }

    /// The criteria of a tweak edge of the sweep `id`: where a face of the feature meets a face the program names with
    /// it (e.g. the wall of an extrude up to the next body on the face it ends at). `TWEAK_EDGE` derives from two
    /// objects, each a face by its query or an imprint edge of an entity of a sketch, which stands for the wall the
    /// feature sweeps from that entity (`Side`); the edges lie between the faces of both. An entity the program does not
    /// have names nothing, as any object it lacks.
    ///
    /// # Errors
    /// [`TranslationError::Query`] for a query without what it derives from; [`TranslationError::Unsupported`] for
    /// another number of objects than two or an imprint edge of geometry of the model; those of
    /// [`Builder::face_criteria`] and [`Builder::creators`].
    fn tweak_edge(&self, id: &str, data: Option<&Expr>, query: &Expr) -> Result<Vec<EdgeCriterion>, TranslationError> {
        let Some(Expr::List(derived)) = data.and_then(|d| d.get("derivedFrom")) else {
            return Err(query_error("what a tweak edge derives from", query));
        };
        let [a, b] = derived.as_slice() else {
            return Err(unsupported("a tweak edge of other than two objects"));
        };
        let creators = self.creators(id)?;
        let faces = |item: &Expr| -> Result<Option<Vec<FaceCriterion>>, TranslationError> {
            let Some(source) = imprint_source(item) else {
                return self.face_criteria(item).map(Some);
            };
            let (sketch, entity) =
                sketch_entity(source).ok_or_else(|| unsupported("a tweak edge of geometry of the model"))?;
            Ok(self.sketches.get(sketch).and_then(|e| e.get(entity)).map(|name| {
                vec![FaceCriterion {
                    creators: creators.clone(),
                    roles: &[Token::Side],
                    entities: vec![name.clone()],
                    rule: FaceRule::Each,
                    scope: Vec::new(),
                    through: Vec::new(),
                }]
            }))
        };
        Ok(match (faces(a)?, faces(b)?) {
            (Some(a), Some(b)) => vec![EdgeCriterion::Between(a, b)],
            _ => Vec::new(),
        })
    }

    /// The criteria of the faces on both sides of the edges an edge query names.
    fn edge_criteria(&self, query: &Expr) -> Result<Vec<EdgeCriterion>, TranslationError> {
        let Expr::Call(f, args) = query else {
            return Err(query_error("an edge query", query));
        };
        if f != "makeQuery" {
            return Err(TranslationError::Unsupported(format!("edge query {}", describe(query))));
        }
        let (id, op) = args
            .first()
            .and_then(Expr::feature_id)
            .ok_or_else(|| query_error("the feature of an edge query", query))?;
        if let Some((copy, original)) = self.copy_query(query)? {
            return self
                .edge_criteria(original)?
                .into_iter()
                .map(|c| c.seen_through(&Through::Copy(copy.clone())))
                .collect();
        }
        let data = args.get(3);
        let kind = kind_of(args);
        let derived = || -> Result<Vec<&Expr>, TranslationError> {
            match data.and_then(|d| d.get("derivedFrom")) {
                Some(Expr::List(list)) => Ok(list.iter().collect()),
                Some(one) => Ok(vec![one]),
                None => Err(query_error("what a boolean edge derives from", query)),
            }
        };
        if op.ends_with("opBoolean") && matches!(kind, Some("COPY" | "MERGE" | "SPLIT")) {
            let mut pairs = Vec::new();
            for d in derived()? {
                // What the program lacks takes no edge away from a merge, as it names nothing anywhere: library part
                // 00281402 merges an edge of an older boolean with one of a feature deleted from its program, and its
                // reference rounds the edge that is left.
                if kind == Some("MERGE") && self.names_what_is_absent(d) {
                    continue;
                }
                let criteria = self.edge_criteria(d)?;
                // A merge names one edge from all the edges it derives from; an edge it derives from that is gone
                // leaves nothing to name.
                if kind == Some("MERGE") && self.edges_meeting(&criteria)?.is_empty() {
                    return Ok(Vec::new());
                }
                pairs.extend(criteria);
            }
            let of_tool = |q: &Expr| match q {
                Expr::Call(_, a) => a.first().and_then(Expr::feature_id).is_some_and(|(i, _)| i == id),
                _ => false,
            };
            let edge_of_tool = derived()?.into_iter().all(of_tool);
            return self.told_pieces(pairs, data, edge_of_tool, &of_tool);
        }
        if op.ends_with("opBoolean") && kind == Some("INTERSECT") {
            let [a, b] = derived()?[..] else {
                return Err(query_error("the two faces of an intersection", query));
            };
            return Ok(vec![EdgeCriterion::Between(
                self.face_criteria(a)?,
                self.face_criteria(b)?,
            )]);
        }
        if is_blend(op) && kind == Some("BLEND_EDGE") {
            return self.blend_edge(id, data, query);
        }
        if op == "opShell" && kind == Some("OFFSET_EDGE") {
            return self.offset_edge(id, data, query);
        }
        // An edge of the profile of a hole is unsupported: no name of the kernel tells the rim of the bore at the start
        // of the hole from the rim where a hole through all leaves the part.
        if hole_instance(op).is_some() {
            return Err(unsupported(&format!("edge query of a hole {}", describe(query))));
        }
        if op == "opSweep" && kind == Some("MID_CAP_EDGE") {
            return self.mid_cap_edge(id, data, query);
        }
        if op == "opLoft" && kind == Some("MID_CAP_EDGE") {
            return self.loft_cap_edge(id, data, query);
        }
        if is_sweep(op) && kind == Some("TWEAK_EDGE") {
            return self.tweak_edge(id, data, query);
        }
        if !is_sweep(op) || !matches!(kind, Some("CAP_EDGE" | "SWEPT_EDGE")) {
            return Err(TranslationError::Unsupported(format!("edge query {}", describe(query))));
        }
        let creators = self.creators(id)?;
        let entities = self.named_entities(data, query)?;
        // An edge of an entity no sketch has names nothing, as any object the program does not have: the program of
        // library part 00039647 still names lines deleted from its sketch.
        if entities.is_empty() {
            return Ok(Vec::new());
        }
        match kind {
            Some("CAP_EDGE") => {
                let roles: &'static [Token] = match data.and_then(|d| d.get("isStart")) {
                    Some(Expr::Bool(true)) => &[Token::Start],
                    Some(Expr::Bool(false)) => &[Token::End],
                    _ => &[Token::Start, Token::End],
                };
                // As for a swept edge, an entity lying on another whose piece the region names by the other names the
                // wall of that other, and one without such a wall is left out, where a wall is left.
                let walls = self.walls_of(&creators, &entities);
                let named = if walls.is_empty() {
                    vec![entities]
                } else {
                    // A few choices: the entities of the query, each with the lines lying on it.
                    let places: Vec<&[Name]> = walls.iter().map(Vec::as_slice).collect();
                    Name::one_of_each_as_sets(&places)
                };
                // A cap the boolean took away names nothing, and the query then drops out of the union.
                Ok(named
                    .into_iter()
                    .map(|entities| {
                        let side = FaceCriterion {
                            creators: creators.clone(),
                            roles: &[Token::Side],
                            entities: entities.clone(),
                            rule: FaceRule::Each,
                            scope: Vec::new(),
                            through: Vec::new(),
                        };
                        let cap = FaceCriterion {
                            creators: creators.clone(),
                            roles,
                            entities,
                            rule: FaceRule::Each,
                            scope: Vec::new(),
                            through: Vec::new(),
                        };
                        EdgeCriterion::Between(vec![side], vec![cap])
                    })
                    .collect())
            }
            Some("SWEPT_EDGE") => {
                // A swept edge is named by every entity that meets at its vertex, also by one lying on another there
                // whose piece the region names by the other. Such an entity bounds no face of the feature and is left
                // out where at least two walls are left ([`Self::walls_of`]); otherwise the query keeps all its
                // entities, which name no edge. An entity of an older sketch is no wall of the tool, and with fewer
                // than two walls left the query names nothing.
                let walls = self.walls_of(&creators, &entities);
                let walls = if walls.len() >= 2 {
                    walls
                } else {
                    entities.into_iter().map(|e| vec![e]).collect()
                };
                if walls.len() < 2 {
                    return Err(TranslationError::Unsupported(format!("edge query {}", describe(query))));
                }
                Ok(vec![EdgeCriterion::Sides {
                    creators,
                    walls,
                    through: Vec::new(),
                }])
            }
            _ => Err(TranslationError::Unsupported(format!("edge query {}", describe(query)))),
        }
    }

    /// The criteria of a `BLEND_EDGE` of the fillet or chamfer `id`: the edge between its face `Blend` from the edge
    /// `blendedFrom` names first and the face `blendedInto` names, where its contact curve lies; with an empty
    /// `blendedInto` the edge between its faces `Blend` from the two edges `blendedFrom` names, where two bands meet at
    /// a corner. The edges a blend comes from no longer exist; their names live on as the sources of those faces. A
    /// `SPLIT` face in `blendedInto` is the piece its `TD` names, not every piece of that face.
    ///
    /// An `OD(i)` among the data tells the pieces of one such edge apart by an order the kernel does not reproduce: it
    /// is unsupported with its own reason.
    ///
    /// # Errors
    /// [`TranslationError::Query`] for missing or malformed data; [`TranslationError::Unsupported`] for an `OD`.
    fn blend_edge(&self, id: &str, data: Option<&Expr>, query: &Expr) -> Result<Vec<EdgeCriterion>, TranslationError> {
        if let Some(Expr::List(items)) = data.and_then(|d| d.get("disambiguationData"))
            && items.iter().any(|item| matches!(item, Expr::Call(od, _) if od == "OD"))
        {
            return Err(unsupported("blend edge disambiguation OD"));
        }
        let list = |key: &str| match data.and_then(|d| d.get(key)) {
            Some(Expr::List(list)) => Ok(list.iter().collect::<Vec<_>>()),
            Some(one) => Ok(vec![one]),
            None => Err(query_error("what a blend edge names", query)),
        };
        let creators = self.creators(id)?;
        let from = list("blendedFrom")?;
        let into = list("blendedInto")?;
        let first = from
            .first()
            .ok_or_else(|| query_error("what a blend edge names", query))?;
        let edges = self.edge_criteria(first)?;
        if let Some(face) = into.first() {
            let into = self.face_criteria(face)?;
            let beside = self.neighbours_of_named_piece(face, &into);
            return Ok(edges
                .into_iter()
                .map(|edge| EdgeCriterion::Blended {
                    creators: creators.clone(),
                    edge: Box::new(edge),
                    into: into.clone(),
                    beside: beside.clone(),
                })
                .collect());
        }
        let [_, second] = from[..] else {
            return Err(query_error("the two edges of a blend edge", query));
        };
        let seconds = self.edge_criteria(second)?;
        Ok(edges
            .iter()
            .flat_map(|a| {
                seconds.iter().map(|b| EdgeCriterion::BetweenBlends {
                    creators: creators.clone(),
                    edges: Box::new((a.clone(), b.clone())),
                })
            })
            .collect())
    }

    /// `pairs`, the criteria of the edges a boolean derives from what it split, with the face queries of the data
    /// `data` of the query that tell the pieces: `topologyDisambiguationEdgeConnected` names the face a piece bounds,
    /// which takes the place of the swept face beside the piece where the boolean replaced it; `TD` names a face a
    /// piece touches, at least at a vertex. Data of another kind (vertices with their senses) tells nothing here, and
    /// neither does a face the state does not have or one no piece lies at: as a vertex a sketch does not have, it only
    /// disambiguates and takes no piece away.
    ///
    /// `edge_of_tool` says that the derived edge belongs to the tool of the boolean; `of_tool` tells that of a query.
    /// Where the face that `topologyDisambiguationEdgeConnected` names lies on a body the tool was added to, a piece of
    /// the edge of the tool stays beside its own swept face, and that face alone tells which piece: the one that
    /// touches it.
    ///
    /// # Errors
    /// [`TranslationError::Syntax`] if a piece the data keeps has no name.
    ///
    /// # Cost
    /// Per disambiguation a pass over the edges of the world.
    fn told_pieces(
        &self,
        mut pairs: Vec<EdgeCriterion>,
        data: Option<&Expr>,
        edge_of_tool: bool,
        of_tool: &dyn Fn(&Expr) -> bool,
    ) -> Result<Vec<EdgeCriterion>, TranslationError> {
        let Some(Expr::List(items)) = data.and_then(|d| d.get("disambiguationData")) else {
            return Ok(pairs);
        };
        for item in items {
            let Expr::Call(kind, args) = item else {
                continue;
            };
            let [Expr::List(queries)] = args.as_slice() else {
                continue;
            };
            let mut faces = Vec::new();
            for query in queries.iter().filter(|q| matches!(q, Expr::Call(..))) {
                faces.extend(self.face_criteria(query).unwrap_or_default());
            }
            if faces.is_empty() {
                continue;
            }
            let told: Vec<EdgeCriterion> = match kind.as_str() {
                "topologyDisambiguationEdgeConnected" if edge_of_tool && !queries.iter().any(of_tool) => pairs
                    .iter()
                    .map(|pair| EdgeCriterion::Touching {
                        edges: Box::new(pair.clone()),
                        faces: faces.clone(),
                    })
                    .collect(),
                "topologyDisambiguationEdgeConnected" => pairs
                    .iter()
                    .map(|pair| match pair {
                        EdgeCriterion::Between(_, other) => EdgeCriterion::Between(faces.clone(), other.clone()),
                        other => other.clone(),
                    })
                    .collect(),
                "TD" => pairs
                    .iter()
                    .map(|pair| EdgeCriterion::Touching {
                        edges: Box::new(pair.clone()),
                        faces: faces.clone(),
                    })
                    .collect(),
                _ => continue,
            };
            if !self.edges_meeting(&told)?.is_empty() {
                pairs = told;
            }
        }
        Ok(pairs)
    }

    /// Per entity of `entities` that has a wall the entities it may name that wall by: those from which one of
    /// `creators` made a face `Side` in the current state ([`Self::side_sources`]), the entity itself, or else the
    /// entities whose names the pieces of region boundaries lying on it carry ([`Self::carriers`]). An entity with no
    /// wall is left out, a choice two entities share counts once. An entity lying on the wall of another names that
    /// wall.
    ///
    /// # Cost
    /// That of [`Self::side_sources`] and per entity without a wall of its own that of [`Self::carriers`].
    fn walls_of(&self, creators: &[Name], entities: &[Name]) -> Vec<Vec<Name>> {
        let sides = self.side_sources(creators);
        let mut walls: Vec<Vec<Name>> = Vec::new();
        for entity in entities {
            let wall = if sides.binary_search(entity).is_ok() {
                vec![entity.clone()]
            } else {
                let mut carriers = self.carriers(entity);
                carriers.retain(|c| sides.binary_search(c).is_ok());
                carriers
            };
            if !wall.is_empty() && !walls.contains(&wall) {
                walls.push(wall);
            }
        }
        walls
    }

    /// The entities, sorted and each once, that the pieces of the region boundaries of the sketch of `entity` lie on
    /// ([`SketchSegment::entities`]) where they lie on `entity` ([`SketchSegment::lies_on`]), which may be
    /// construction geometry, itself not among them. Empty for what is no entity with a curve of a sketch.
    ///
    /// # Cost
    /// One measurement per segment of the loops of the regions of that sketch.
    fn carriers(&self, entity: &Name) -> Vec<Name> {
        let Some(entry) = entity.owning_feature().and_then(|sketch| self.state().sketch(&sketch)) else {
            return Vec::new();
        };
        let Ok(Some(curve)) = entry.sketch.named_curve(entity) else {
            return Vec::new();
        };
        let mut found: Vec<Name> = entry
            .regions
            .iter()
            .flat_map(|region| &region.loops)
            .flat_map(|lane| &lane.segments)
            .filter(|segment| segment.lies_on(&curve))
            .flat_map(|segment| segment.entities().filter(|on| *on != entity).cloned())
            .collect();
        found.sort();
        found.dedup();
        found
    }

    /// The entities from which one of `creators` made a face `Side` in the current state, also as a part of a face
    /// a boolean merged; sorted, each once.
    ///
    /// # Cost
    /// One pass over the faces of the world and a sort of the sources.
    fn side_sources(&self, creators: &[Name]) -> Vec<Name> {
        let mut sources = Vec::new();
        for (_, face) in self.state().world().faces().iter() {
            for part in face_parts(face.name()) {
                if let NameBody::Created {
                    creator,
                    role: Token::Side,
                    sources: from,
                } = part.body()
                    && creators.contains(creator)
                {
                    sources.extend(from.iter().flat_map(entity_origins));
                }
            }
        }
        sources.sort();
        sources.dedup();
        sources
    }

    /// The criteria of the faces a face query names, for a fillet: those of an extrude or a revolve, or of what a face
    /// of a boolean derives from.
    fn face_criteria(&self, query: &Expr) -> Result<Vec<FaceCriterion>, TranslationError> {
        let Expr::Call(f, args) = query else {
            return Err(query_error("a face query", query));
        };
        let op = args.first().and_then(Expr::feature_id).map(|(_, op)| op);
        if f == "makeQuery"
            && op.is_some_and(|op| op.ends_with("opBoolean"))
            && matches!(kind_of(args), Some("COPY" | "MERGE" | "SPLIT"))
        {
            let derived = match args.get(3).and_then(|d| d.get("derivedFrom")) {
                Some(Expr::List(list)) => list.iter().collect(),
                Some(one) => vec![one],
                None => return Err(query_error("what a boolean face derives from", query)),
            };
            let mut criteria = Vec::new();
            for d in derived {
                criteria.extend(self.face_criteria(d)?);
            }
            return Ok(criteria);
        }
        Ok(vec![self.swept_face(query)?])
    }

    /// The names of the faces of the current state that meet one of `criteria`.
    fn faces_matching(&self, criteria: &[FaceCriterion]) -> Vec<Name> {
        self.state()
            .world()
            .faces()
            .iter()
            .map(|(_, face)| face.name())
            .filter(|name| criteria.iter().any(|c| c.matches(name)))
            .cloned()
            .collect()
    }

    /// The bodies of `all` an `Add` of the feature `trial` builds with an operation acts on, as CADFS
    /// adds: the tools are the new bodies of the feature and the bodies `seeds` it copies (empty for a feature that
    /// copies none), and the scope is every seed in `all` and every other body of `all` a tool touches: shares volume
    /// with it or meets it in a face, an edge or a point ([`AnalysisWorld::bodies_touch`]). A body no tool touches
    /// stays as it is, also where it touches another body that a tool touches. The union of the scope with the tools
    /// then joins what shares volume or a face; bodies that only meet in an edge or a point stay apart.
    ///
    /// The tools come from a preview of the feature without a boolean (its new bodies). A feature that fails there
    /// reports its failure itself: the scope is then all of `all`.
    ///
    /// # Cost
    /// For one body none; otherwise a preview of the feature without a boolean and [`AnalysisWorld::bodies_touch`] for
    /// every tool and body.
    fn touched(&mut self, trial: &dyn Fn(ToolOperation) -> Feature, all: Vec<Name>, seeds: &[Name]) -> Vec<Name> {
        if all.len() < 2 {
            return all;
        }
        let at = self.part.insert(trial(ToolOperation::NewBody));
        let preview = self.part.preview(at);
        self.part.remove(at);
        let Ok(state) = preview else {
            return all;
        };
        let before = self.state();
        let old: Vec<&Name> = before.bodies().iter().map(|&b| before.world().body(b).name()).collect();
        let world = state.world();
        let tools: Vec<BodyId> = state
            .bodies()
            .iter()
            .copied()
            .filter(|&b| {
                let body = world.body(b);
                body.kind() == BodyKind::Solid && (!old.contains(&body.name()) || seeds.contains(body.name()))
            })
            .collect();
        let touched: Vec<&Name> = state
            .bodies()
            .iter()
            .copied()
            .filter(|&b| {
                let name = world.body(b).name();
                all.contains(name)
                    && (seeds.contains(name) || tools.iter().any(|&t| t != b && world.bodies_touch(t, b)))
            })
            .map(|b| world.body(b).name())
            .collect();
        all.iter().filter(|n| touched.contains(n)).cloned().collect()
    }

    /// The names of the solids of the current state: the bodies an operation on solids acts on, as CADFS's
    /// scope of a solid feature holds its parts and not its surfaces.
    fn solid_names(&self) -> Vec<Name> {
        let state = self.state();
        state
            .bodies()
            .iter()
            .map(|&b| state.world().body(b))
            .filter(|body| body.kind() == BodyKind::Solid)
            .map(|body| body.name().clone())
            .collect()
    }

    /// Inserts and regenerates a tool feature of the program `id` (its first or a further feature) named `name`, which
    /// sweeps `regions` by `sweep`, as CADFS builds it ([`settle_tool`]): a tool that an `Add` cannot join
    /// stays a body of its own, and a feature that removes nothing does nothing. A query of the program names the faces
    /// of the first feature.
    ///
    /// The regions of several sketches become one feature per sketch, in the order of the program: new bodies from
    /// each, added to or removed from all bodies by each. The new bodies of the regions of different sketches are not
    /// united, even where they overlap. Intersecting is not split, because the intersection with the union of the tools
    /// is not the intersection with each tool in turn.
    fn insert_tool(
        &mut self,
        id: &str,
        name: Name,
        regions: Vec<Reference>,
        sweep: &Sweep,
        operation: ToolOperation,
    ) -> Result<(), FeatureFailure> {
        if self.features.get(id) != Some(&name) {
            self.further.entry(id.to_string()).or_default().push(name.clone());
        }
        let at = self
            .part
            .insert(sweep.feature(name, regions.clone(), operation.clone()));
        let result = self.part.regenerate(at);
        match result {
            Err(FeatureFailure {
                error: FeatureError::Parameter(ParameterError::StartNotOnSection),
                ..
            }) => {
                // The start of the first entity of a sketch lies at no corner of the profile of its section: the loft
                // begins at its own default, the smallest corner.
                let name = self.part.features()[at].name().clone();
                self.part.remove(at);
                if self.features.get(id) != Some(&name) {
                    self.further.entry(id.to_string()).or_default().pop();
                }
                let Sweep::Loft {
                    connections,
                    guides,
                    points,
                    ..
                } = sweep
                else {
                    panic!("only a loft has a start that lies on a section");
                };
                let unstarted = Sweep::Loft {
                    start: None,
                    connections: connections.clone(),
                    guides: guides.clone(),
                    points: points.clone(),
                };
                self.insert_tool(id, name, regions, &unstarted, operation)
            }
            other => {
                let make = |name: Name, regions: Vec<Reference>, operation: ToolOperation| {
                    sweep.feature(name, regions, operation)
                };
                let (result, second) = settle_tool(&mut self.part, at, other, &make, sweep.token(), regions, operation);
                if let Some(second) = second {
                    self.further.entry(id.to_string()).or_default().push(second);
                }
                result
            }
        }
    }

    /// The references to the regions an extrude or a revolve takes: `qUnion([…])` of region queries, grouped by the
    /// sketch the query names, the groups in the order in which the queries name their sketches first.
    ///
    /// Imprint edges named by the order of an intersection (`OD(k)`) are resolved under every order of the
    /// intersections the queries name; where they all give the same regions, those are the regions. Of orders that give
    /// different regions, one under which a face query names only regions that a `qSketchRegion` of the same union
    /// names too is left out; where the orders left agree, theirs are the regions, and otherwise the extrude is
    /// unsupported.
    ///
    /// # Errors
    /// [`TranslationError::Syntax`] for anything but a union; those of [`Builder::region_names`];
    /// [`TranslationError::Unsupported`] if the regions depend on the order of intersections, or more orders than
    /// [`MAX_INTERSECTION_ORDERS`] would have to be tried.
    ///
    /// # Cost
    /// The resolution of the queries once per order of the intersections they name, at most
    /// [`MAX_INTERSECTION_ORDERS`] times.
    fn regions(&self, entities: &Expr) -> Result<Vec<Vec<Reference>>, TranslationError> {
        let Expr::Call(f, args) = entities else {
            return Err(syntax("a union of regions"));
        };
        let [Expr::List(queries)] = args.as_slice() else {
            return Err(syntax("a union of regions"));
        };
        if f != "qUnion" {
            return Err(syntax("a union of regions"));
        }
        // A union in the union names what its queries name.
        let queries = flattened_union(queries);
        let queries = queries.as_slice();
        let mut ordered = BTreeMap::new();
        let first = self.region_groups(queries, &BTreeMap::new(), &mut ordered);
        let mut all = vec![first];
        for orders in intersection_orders(&ordered)? {
            all.push(self.region_groups(queries, &orders, &mut BTreeMap::new()));
        }
        let groups = |r: &Result<(Vec<Vec<Name>>, bool), TranslationError>| match r {
            Ok((g, _)) => Ok(g.clone()),
            Err(e) => Err(e.clone()),
        };
        let chosen = if all.iter().all(|r| groups(r) == groups(&all[0])) {
            groups(&all[0])?
        } else {
            let distinct: Vec<&Vec<Vec<Name>>> = all
                .iter()
                .filter_map(|r| r.as_ref().ok())
                .filter(|(_, redundant)| !redundant)
                .map(|(g, _)| g)
                .collect();
            match distinct.first() {
                Some(&one) if distinct.iter().all(|g| *g == one) => one.clone(),
                _ => return Err(unsupported("an imprint edge named by the order of intersections")),
            }
        };
        let state = self.state();
        chosen
            .into_iter()
            .map(|names| names.into_iter().map(|n| reference(state, n)).collect())
            .collect()
    }

    /// The names of the regions the queries select under the orders of intersections `orders`, grouped by the
    /// sketch the query names, each group sorted, the groups in the order in which the queries name their sketches
    /// first; and whether a face query that names regions names only regions a `qSketchRegion` of the union names
    /// too. A query that selects no region, e.g. of an empty sketch, adds nothing. `ordered` collects the pairs of
    /// entities whose intersections the queries name by their order, with the number of intersections.
    fn region_groups(
        &self,
        queries: &[Expr],
        orders: &IntersectionOrders,
        ordered: &mut BTreeMap<EntityPair, usize>,
    ) -> Result<(Vec<Vec<Name>>, bool), TranslationError> {
        let mut named: Vec<(Option<&str>, Vec<Name>)> = Vec::with_capacity(queries.len());
        for q in queries {
            let sketch = match q {
                Expr::Call(_, args) => args.first().and_then(Expr::feature_id).map(|(id, _)| id),
                _ => None,
            };
            named.push((sketch, self.region_names(q, orders, ordered)?));
        }
        let whole = |q: &Expr| matches!(q, Expr::Call(f, _) if f == "qSketchRegion");
        let selected: Vec<&Name> = queries
            .iter()
            .zip(&named)
            .filter(|(q, _)| whole(q))
            .flat_map(|(_, (_, names))| names)
            .collect();
        let redundant = queries
            .iter()
            .zip(&named)
            .any(|(q, (_, names))| !whole(q) && !names.is_empty() && names.iter().all(|n| selected.contains(&n)));
        let mut groups: Vec<(Option<&str>, Vec<Name>)> = Vec::new();
        for (sketch, names) in named {
            match groups.iter_mut().find(|(s, _)| *s == sketch) {
                Some((_, group)) => group.extend(names),
                None => groups.push((sketch, names)),
            }
        }
        let groups = groups
            .into_iter()
            .filter(|(_, names)| !names.is_empty())
            .map(|(_, mut names)| {
                names.sort();
                names.dedup();
                names
            })
            .collect();
        Ok((groups, redundant))
    }

    /// The names of the regions a query selects, intersections named by their order taken in `orders` (see
    /// [`Builder::region_groups`]).
    fn region_names(
        &self,
        query: &Expr,
        orders: &IntersectionOrders,
        ordered: &mut BTreeMap<EntityPair, usize>,
    ) -> Result<Vec<Name>, TranslationError> {
        let Expr::Call(f, args) = query else {
            return Err(query_error("a region query", query));
        };
        match f.as_str() {
            "qSketchRegion" => {
                let (id, _) = args
                    .first()
                    .and_then(Expr::feature_id)
                    .ok_or_else(|| query_error("the sketch of qSketchRegion", query))?;
                // A sketch that does not exist yet, e.g. one the program creates later, has no regions, as CADFS
                // evaluates the query at this feature.
                if !self.features.contains_key(id) {
                    return Ok(Vec::new());
                }
                self.sketch_query_regions(id, args.get(1) == Some(&Expr::Bool(true)))
            }
            "makeQuery" if kind_of(args) == Some("IMPRINT") => {
                let (id, _) = args
                    .first()
                    .and_then(Expr::feature_id)
                    .ok_or_else(|| query_error("the sketch of an imprint", query))?;
                match self.imprint_edges(id, args.get(3), query, orders, ordered)? {
                    Some(edges) => Ok(self.imprint_region(id, &edges)?.into_iter().collect()),
                    None => Ok(Vec::new()),
                }
            }
            _ => Err(TranslationError::Unsupported(format!(
                "region query {}",
                describe(query)
            ))),
        }
    }

    /// The regions of the sketch `id` that `qSketchRegion` names, with the filter of inner loops if `filtered`: those
    /// of the entities of the sketch. Where its feature imprints the edges of its face ([`Builder::imprint`]), each of
    /// them is the union of the regions of the feature that lie in it, told by a point inside each
    /// ([`Region::interior_points`]); a region of the feature in none, closed by the edges of the face, is no region of
    /// the query.
    ///
    /// # Errors
    /// [`TranslationError::Query`] if `id` is no sketch, or a region of the feature has no point inside it.
    ///
    /// # Cost
    /// Those of [`Builder::inner_regions`]; for an imprint per region of the feature a point inside it and a test
    /// against the regions of the entities.
    fn sketch_query_regions(&self, id: &str, filtered: bool) -> Result<Vec<Name>, TranslationError> {
        let entry = self.sketch_entry(id)?;
        let own = self.own_regions.get(id).unwrap_or(&entry.regions);
        let inner = if filtered {
            self.inner_regions(id, own)?
        } else {
            Vec::new()
        };
        let selected: Vec<&Region> = own.iter().filter(|r| !inner.contains(&r.name)).collect();
        if !self.own_regions.contains_key(id) {
            return Ok(selected.iter().map(|r| r.name.clone()).collect());
        }
        let mut names = Vec::new();
        for piece in &entry.regions {
            if let Some(own) = self.own_region_of(id, piece)?
                && selected.iter().any(|r| r.name == own.name)
            {
                names.push(piece.name.clone());
            }
        }
        Ok(names)
    }

    /// The regions of the sketch `id` that the imprint edges `edges` of an imprint face query bound; empty if the
    /// query names no face.
    ///
    /// The query is a filter of CADFS's imprint faces: it names every face that lies beside each of
    /// its edges, on the edge's side and between its vertices, one or several (e.g. the pieces of one region of the
    /// entities that the edges of the face divide, or the regions on one side of an entity that others divide), and
    /// none where no face does (a query made for a face the sketch no longer has). The imprint faces are the regions
    /// of the sketch, with the edges of its face imprinted where it lies on a face of the part ([`Builder::imprint`]);
    /// outside them, beyond the edges of the face and off a construction or base plane, there is no face. The kernel's
    /// regions are these faces, and the filter is applied to them, except where the translation does not know what
    /// the filter selects; then the query is unsupported where the answer depends on it. An edge of a face is a piece
    /// of its loops; a piece beside which no region lies, a bridge inside a region or a piece outside every region, is
    /// no edge of a face. By the regions beside all edges:
    ///
    /// - One: it. Also where its side along an edge of the face of unknown direction cannot be read
    ///   ([`Beside::Unread`]): the query was made for a face beside the piece. A vertex the sketch does not have only
    ///   disambiguates: it does not take away a face the edge names by itself.
    /// - Several: all of them; none if a vertex the sketch does not have would have told them apart; unsupported if
    ///   the side along an edge of unknown direction would have.
    /// - None: none, unless the faces of CADFS or the reading of the side are not known there:
    ///   unsupported where the sketch lies on a face whose edges the translation could not imprint
    ///   ([`Imprint::Unknown`]), which would close or divide the regions, and where a piece of the query lies on an
    ///   edge of the face of no sweep, read along its entity for want of the edge's direction
    ///   ([`Reading::Unconstructed`]).
    ///
    /// A piece that several entities of the sketch lie on is an edge of the earliest of them only
    /// ([`ImprintEdge::names`]): a query of a later one names no face beside it. Matching uses the complete piece, and
    /// maps the query's side and endpoints to its own direction or the direction of the edge of the face it lies on.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for the cases above; [`TranslationError::Query`] if `id` is no sketch.
    ///
    /// # Cost
    /// Per queried edge visits the regions' loop segments. The entities on a segment are enumerated lazily by
    /// [`Region::entities_on`], with one additional projection for the direction of the entity when it is not the
    /// segment's and no sweep is inherited.
    /// One result vector per query; no temporary source list per segment.
    fn imprint_region(&self, id: &str, edges: &[ImprintEdge]) -> Result<Vec<Name>, TranslationError> {
        let entry = self.sketch_entry(id)?;
        let regions = &entry.regions;
        let against = |s: &SketchSegment, entity: &Name| self.runs_against_face(id, s, entity);
        let mut matching = Vec::new();
        let mut unread = false;
        'regions: for region in regions {
            let mut beside = Beside::OnSide;
            for edge in edges {
                match edge.bounds(region, &entry.sketch, &against)? {
                    Beside::No => continue 'regions,
                    Beside::Unread => beside = Beside::Unread,
                    Beside::OnSide => {}
                }
            }
            unread |= beside == Beside::Unread;
            matching.push(region.name.clone());
        }
        let missing_vertex = edges.iter().any(|e| e.missing_vertex);
        match (matching.len(), missing_vertex, unread) {
            (1, _, _) => return Ok(matching),
            (0, _, _) => {}
            (_, true, _) => return Ok(Vec::new()),
            (_, false, true) => {
                return Err(unsupported(
                    "an imprint edge on an edge of the face whose direction is unknown",
                ));
            }
            (_, false, false) => return Ok(matching),
        }
        let mut guessed = false;
        for edge in edges {
            for region in regions {
                guessed |= edge.on_unconstructed_edge(region, &entry.sketch, &against)?;
            }
        }
        if guessed || self.unimprinted.contains(id) {
            return Err(unsupported("a region closed by the face of the sketch"));
        }
        Ok(Vec::new())
    }

    /// The region of the entities of the sketch `id` alone that holds `piece`, a region of its feature, where the
    /// feature imprints the edges of its face ([`Builder::imprint`]); empty for another sketch, and for a piece the
    /// edges of the face close outside every region of the entities.
    ///
    /// # Errors
    /// [`TranslationError::Query`] if no point inside the piece ([`Region::interior_points`]) is decided by the rays
    /// of all regions of the entities.
    fn own_region_of(&self, id: &str, piece: &Region) -> Result<Option<&Region>, TranslationError> {
        let Some(own) = self.own_regions.get(id) else {
            return Ok(None);
        };
        for inside in piece.interior_points() {
            let decided: Option<Vec<bool>> = own.iter().map(|r| r.contains_point(inside)).collect();
            if let Some(decided) = decided {
                return Ok(own.iter().zip(decided).find(|(_, holds)| *holds).map(|(r, _)| r));
            }
        }
        Err(TranslationError::Query(format!(
            "no point inside the region {} that the regions of the entities decide",
            piece.name.to_text()
        )))
    }

    /// The regions `qSketchRegion` leaves out with its filter of inner loops, as CADFS documents the
    /// filter: the regions fully contained in other regions, where "a region whose border has a vertex or edge on the
    /// outside boundary is not considered contained". The outside boundary is that of the area of the sketch: the edges
    /// with a region on one side only. A region is kept if one of its edges lies on it or one of its corners lies at an
    /// end of such an edge, and left out otherwise: a hole of another region, the pieces of a circle inside the area
    /// that a line halves, the inside of a closed chain of lines, but also a cell that lines across the sketch
    /// surround, and a sliver between a chord and a circle inside the area.
    ///
    /// # Errors
    /// [`TranslationError::Query`] if `id` is no sketch.
    ///
    /// # Cost
    /// O(s log s) for the s segments of the loops of all regions, and per corner of a region a comparison with the
    /// ends of the edges on the outer boundary; sketches of the library have at most a few hundred segments.
    fn inner_regions(&self, id: &str, regions: &[Region]) -> Result<Vec<Name>, TranslationError> {
        self.sketch_entry(id)?;
        // The curves the edges lie on (entities, strokes of texts), sorted, each once: an edge is told by its curve's
        // index among them.
        let mut curves: Vec<&Name> = regions
            .iter()
            .flat_map(|r| r.loops.iter().flat_map(|l| &l.segments))
            .map(|s| &s.entity)
            .collect();
        curves.sort();
        curves.dedup();
        let curve = |name: &Name| {
            curves
                .binary_search(&name)
                .expect("every curve of a segment is among the curves")
        };
        // Per edge of the plane graph of the sketch, by its curve and its range, which are the same on both its sides:
        // the regions it bounds.
        let mut edges: BTreeMap<(usize, u64, u64), RegionEdge> = BTreeMap::new();
        for (i, region) in regions.iter().enumerate() {
            for s in region.loops.iter().flat_map(|l| &l.segments) {
                edges
                    .entry((curve(&s.entity), s.t0.to_bits(), s.t1.to_bits()))
                    .or_insert_with(|| RegionEdge {
                        regions: Vec::new(),
                        ends: [s.curve.eval(s.t0), s.curve.eval(s.t1)],
                    })
                    .regions
                    .push(i);
            }
        }
        let outside: Vec<&RegionEdge> = edges.values().filter(|edge| edge.regions.len() == 1).collect();
        let on_outline: BTreeSet<usize> = outside.iter().map(|edge| edge.regions[0]).collect();
        let outer_corners: Vec<Vec3> = outside.iter().flat_map(|edge| edge.ends).collect();
        let at_outer_corner = |p: &Vec3| outer_corners.iter().any(|c| c.coincides(*p, LINEAR_RESOLUTION));
        Ok(regions
            .iter()
            .enumerate()
            .filter(|&(i, r)| !on_outline.contains(&i) && !r.loops.iter().flat_map(|l| &l.corners).any(at_outer_corner))
            .map(|(_, r)| r.name.clone())
            .collect())
    }

    /// The sketch with the id `id` in the program, solved, with its regions, in the current state.
    ///
    /// # Errors
    /// [`TranslationError::Query`] if `id` names no feature or no sketch.
    fn sketch_entry(&self, id: &str) -> Result<&SketchEntry, TranslationError> {
        let name = self
            .features
            .get(id)
            .ok_or_else(|| TranslationError::Query(format!("no feature {id}")))?;
        self.state()
            .sketch(name)
            .ok_or_else(|| TranslationError::Query(format!("{id} is no sketch")))
    }

    /// The imprint edges an imprint face query of the sketch `sketch` names in `data`: per edge the entity it
    /// derives from, the side of the entity its face lies on (sense +1: to the left in the direction of the entity)
    /// and the vertices that tell the piece of the entity: an intersection with another entity (`INTERSECT`, by its
    /// order `OD(k)` among the intersections of the two, taken in `orders`, see [`Builder::regions`]) or an end of
    /// an entity (`IMPRINT` of one entity), sense +1 at the end of the piece in the direction of the entity, -1 at
    /// its start. A vertex on an edge of the model is told by the entity the imprint of the face of the sketch
    /// projected from it ([`Builder::projected_entity`]); other vertices of geometry of the model tell nothing the
    /// sketch knows and are left out. `ordered` collects the pairs whose intersections are named by their order.
    ///
    /// Further rules:
    /// - The side follows the sense in the direction of the entity on every plane.
    /// - The sense of a vertex: +1 at the end of the piece.
    /// - The intersections of two entities are those of the regions (the linear resolution), along the first entity
    ///   of the query.
    ///
    /// # Errors
    /// [`TranslationError::Query`] for a malformed query, an entity the sketch does not have, an order beyond the
    /// intersections; [`TranslationError::Unsupported`] for an edge of geometry of the model.
    fn imprint_edges(
        &self,
        sketch: &str,
        data: Option<&Expr>,
        query: &Expr,
        orders: &IntersectionOrders,
        ordered: &mut BTreeMap<EntityPair, usize>,
    ) -> Result<Option<Vec<ImprintEdge>>, TranslationError> {
        // A sketch that does not exist (yet) has no imprint faces.
        let Some(entities) = self.sketches.get(sketch) else {
            return Ok(None);
        };
        let solved = &self.sketch_entry(sketch)?.sketch;
        let mut edges = Vec::new();
        for (edge, sense) in topology(data).ok_or_else(|| query_error("the edges of an imprint", query))? {
            let entity = match imprinted_entity(edge) {
                // An entity the sketch does not have has no imprint edges, nor has construction geometry, which bounds
                // no face.
                Some(id) => match entities.get(id) {
                    Some(entity) if !solved.is_construction(entity) => entity.clone(),
                    Some(_) | None => return Ok(None),
                },
                // An edge of the model that the face of the sketch imprints: the entity its projection made of it.
                None => imprint_source(edge)
                    .and_then(|model| self.projected_entity(sketch, model))
                    .ok_or_else(|| {
                        TranslationError::Unsupported(format!("imprint of model geometry {}", describe(edge)))
                    })?,
            };
            let reversed = self.source_reversed(&entity)?;
            let edge_data = match edge {
                Expr::Call(_, args) => args.get(3),
                _ => None,
            };
            let mut vertices = Vec::new();
            let mut missing_vertex = false;
            for (vertex, vertex_sense) in topology(edge_data).unwrap_or_default() {
                let Expr::Call(_, vertex_args) = vertex else {
                    return Err(query_error("a vertex of an imprint edge", query));
                };
                let vertex_data = vertex_args.get(3);
                let derived: Vec<&Expr> = match vertex_data.and_then(|d| d.get("derivedFrom")) {
                    Some(Expr::List(list)) => list.iter().collect(),
                    Some(one) => vec![one],
                    None => Vec::new(),
                };
                // Per source its key in the orders of intersections and its entity: an entity of the sketch, or the
                // entity an imprinted face projected from an edge of the model.
                let mut ids: Vec<String> = Vec::new();
                let mut sources: Vec<Name> = Vec::new();
                let (mut told, mut projected) = (true, false);
                for d in &derived {
                    match sketch_entity(d) {
                        Some((s, e)) if s == sketch => {
                            let Some(name) = entities.get(e) else {
                                return Ok(None);
                            };
                            ids.push(e.to_string());
                            sources.push(name.clone());
                        }
                        Some(_) => told = false,
                        None => match self.projected_entity(sketch, d) {
                            Some(name) => {
                                ids.push(name.to_text());
                                sources.push(name);
                                projected = true;
                            }
                            None => told = false,
                        },
                    }
                }
                if !told {
                    continue;
                }
                let points = match (kind_of(vertex_args), sources.as_slice()) {
                    (Some("INTERSECT"), [a, b, others @ ..]) => {
                        let intersections = |x: &Name, y: &Name| {
                            solved
                                .curve_intersections(x, y)
                                .map_err(|e| TranslationError::Query(format!("{e:?}")))
                        };
                        let mut hits = intersections(a, b)?;
                        // A vertex of more entities lies on each of them.
                        for c in others {
                            let on_c = intersections(a, c)?;
                            hits.retain(|h| on_c.iter().any(|o| o.position.coincides(h.position, LINEAR_RESOLUTION)));
                        }
                        // Crossings of an edge of the model named by their order are left out.
                        match order(vertex_data) {
                            Some(_) if projected && hits.len() > 1 => continue,
                            Some(k) => {
                                let pair = (sketch.to_string(), ids[0].clone(), ids[1].clone());
                                let at = orders.get(&pair).map_or(Some(k), |order| order.get(k).copied());
                                if hits.len() > 1 {
                                    ordered.insert(pair, hits.len());
                                }
                                // Entities that touch within the resolution have one point here, where a program may
                                // count two crossings a rounding apart: every order names it.
                                let only = if let [hit] = hits[..] { Some(hit) } else { None };
                                only.or(at.and_then(|i| hits.get(i).copied()))
                                    .map(|h| h.position)
                                    .into_iter()
                                    .collect()
                            }
                            None => hits.iter().map(|h| h.position).collect(),
                        }
                    }
                    // The ends of an open curve, an entity or a stroke of a text; a closed one has none.
                    (Some("IMPRINT"), [a]) => match solved.named_curve(a) {
                        Ok(Some(c)) if !c.closed => vec![c.curve.eval(c.t0), c.curve.eval(c.t1)],
                        Ok(_) => Vec::new(),
                        Err(_) => return Err(TranslationError::Query(format!("no entity {}", a.to_text()))),
                    },
                    _ => return Err(query_error("a vertex of an imprint edge", query)),
                };
                // The entities do not meet (there): a vertex the sketch does not have tells no piece, see
                // `Builder::imprint_region`.
                if points.is_empty() {
                    missing_vertex = true;
                    continue;
                }
                vertices.push(ImprintVertex {
                    points,
                    at_end: (compare_exact(
                        vertex_sense,
                        0.0,
                        "a value as the program gives it: its sign is a datum of the program, not a measurement",
                    ) == Ordering::Greater)
                        != reversed,
                });
            }
            edges.push(ImprintEdge {
                entity,
                side: if (compare_exact(
                    sense,
                    0.0,
                    "a value as the program gives it: its sign is a datum of the program, not a measurement",
                ) == Ordering::Greater)
                    != reversed
                {
                    RegionSide::Left
                } else {
                    RegionSide::Right
                },
                vertices,
                missing_vertex,
            });
        }
        Ok(Some(edges))
    }

    /// The reference to the face a query names, as a sketch plane: of the faces the query names (see
    /// [`Builder::face_names`]) the first, if a sketch lies on each of them in the same frame. A face CADFS
    /// merged from coplanar pieces is named by all the entities of its pieces, which the kernel keeps apart.
    ///
    /// # Errors
    /// Those of [`Builder::face_names`]; [`TranslationError::Query`] if the faces give different frames.
    fn face(&self, query: &Expr) -> Result<Reference, TranslationError> {
        let state = self.state();
        let names = self.face_names(query)?;
        let references = names
            .into_iter()
            .map(|n| reference(state, n))
            .collect::<Result<Vec<Reference>, TranslationError>>()?;
        let frame = |r: &Reference| self.face_frame(r);
        let first = frame(&references[0]);
        let alike = first.as_ref().is_some_and(|f| {
            references[1..].iter().all(|r| {
                frame(r).is_some_and(|g| {
                    // The axes as the tips of unit vectors, within the angular resolution.
                    f.origin().coincides(g.origin(), LINEAR_RESOLUTION)
                        && f.x().coincides(g.x(), ANGULAR_RESOLUTION)
                        && f.z().coincides(g.z(), ANGULAR_RESOLUTION)
                })
            })
        });
        if references.len() > 1 && !alike {
            return Err(query_error("a single plane named so", query));
        }
        Ok(references
            .into_iter()
            .next()
            .expect("face_names names at least one face"))
    }

    /// The kernel's frame of a sketch on the face `face` in the current state; empty if the face is no plane or the
    /// reference does not resolve to one face.
    ///
    /// # Cost
    /// The resolution of the reference and a box of the face.
    fn face_frame(&self, face: &Reference) -> Option<Frame> {
        // A sketch that is never inserted, to ask the kernel for the frame on the face.
        let probe = Sketch::new(
            Name::numbered(None, Token::Sketch, FIRST_NUMBER),
            BasePlane::Top.frame(false),
        );
        SketchFeature::new(probe.name().clone(), PlaneChoice::On(face.clone()), false, probe)
            .frame(self.state())
            .ok()
    }

    /// The names of the faces in the current state that a query of a face names, at least one, sorted, for a sketch
    /// plane: any piece of a face lies in its plane.
    ///
    /// - `COPY`, `MERGE`, `SPLIT` of a boolean: the faces the first face it derives from names; of a `SPLIT` only the
    ///   pieces beside the faces its disambiguation names ([`Builder::pieces_beside`]).
    /// - `SWEPT_FACE` of an extrude or a revolve from entities: the faces `Side` of the feature from them.
    /// - `CAP_FACE` of an extrude or a revolve from entities, `isStart`: the faces `Start` or `End` whose regions
    ///   most of the entities bound.
    ///
    /// A face a boolean merged is named by each of its parts. An entity the sketch does not have (any more) names
    /// nothing, as CADFS evaluates a query of it: the other entities of the set decide.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for a query of another operation or kind; [`TranslationError::Query`] if no
    /// face matches or the query is malformed.
    fn face_names(&self, query: &Expr) -> Result<Vec<Name>, TranslationError> {
        let Expr::Call(f, args) = query else {
            return Err(query_error("a face query", query));
        };
        if f != "makeQuery" {
            return Err(TranslationError::Unsupported(format!("face query {}", describe(query))));
        }
        let (_, op) = args
            .first()
            .and_then(Expr::feature_id)
            .ok_or_else(|| query_error("the feature of a face query", query))?;
        let data = args.get(3);
        let kind = kind_of(args);
        if op.ends_with("opBoolean") && matches!(kind, Some("COPY" | "MERGE" | "SPLIT")) {
            let derived = data
                .and_then(|d| d.get("derivedFrom"))
                .ok_or_else(|| query_error("what a boolean face derives from", query))?;
            let first = match derived {
                Expr::List(list) => list.first().ok_or_else(|| query_error("a derived face", query))?,
                one => one,
            };
            let pieces = self.face_names(first)?;
            return Ok(if kind == Some("SPLIT") {
                self.pieces_beside(pieces, data)
            } else {
                pieces
            });
        }
        let criterion = self.swept_face(query)?;
        let scored: Vec<(usize, Name)> = self
            .state()
            .world()
            .faces()
            .iter()
            .map(|(_, face)| (criterion.score(face.name()), face.name().clone()))
            .filter(|(score, _)| *score > 0)
            .collect();
        let best = scored.iter().map(|(score, _)| *score).max();
        let mut names: Vec<Name> = scored
            .into_iter()
            .filter(|(score, _)| Some(*score) == best)
            .map(|(_, name)| name)
            .collect();
        names.sort();
        if names.is_empty() {
            return Err(query_error("a face named so", query));
        }
        if dependency_tells_apart(args) && names.len() > 1 {
            let told = self.told_by_dependency(names, data, true)?;
            if told.len() != 1 {
                return Err(unsupported("faces a true dependency tells apart"));
            }
            return Ok(told);
        }
        Ok(names)
    }

    /// Of the pieces `pieces` of a face a boolean split, those beside every face the disambiguation `data` of the query
    /// names (`TD([face, …])`): beside means sharing an edge. All pieces if the data names no face the part has, or no
    /// piece lies beside them, since such a neighbour tells nothing about the pieces.
    ///
    /// # Cost
    /// The resolution of the neighbours, and per piece a search of the faces of the part and a visit of its edges.
    fn pieces_beside(&self, pieces: Vec<Name>, data: Option<&Expr>) -> Vec<Name> {
        let neighbours = self.neighbours_told(data);
        if neighbours.is_empty() {
            return pieces;
        }
        let world = self.state().world();
        let beside: Vec<Name> = pieces
            .iter()
            .filter(|&piece| {
                world
                    .faces()
                    .iter()
                    .any(|(id, face)| face.name() == piece && lies_beside(world.face(id), &neighbours))
            })
            .cloned()
            .collect();
        if beside.is_empty() { pieces } else { beside }
    }

    /// The names of the faces of the current state per face the disambiguation `data` of a query names (`TD([face,
    /// …])`), leaving out what names no face the part has.
    ///
    /// # Cost
    /// Per neighbour a pass over the faces of the world.
    fn neighbours_told(&self, data: Option<&Expr>) -> Vec<Vec<Name>> {
        adjacent_objects(data)
            .unwrap_or_default()
            .into_iter()
            .filter_map(|q| self.face_criteria(q).ok())
            .map(|criteria| self.faces_matching(&criteria))
            .filter(|names| !names.is_empty())
            .collect()
    }

    /// The neighbours that tell the piece the `SPLIT` face query `face`, with the criteria `into`, names, by the rule
    /// of [`Builder::pieces_beside`]: empty for another query, or if no face that meets `into` lies beside them. Pieces
    /// can share one name, so a [`EdgeCriterion::Blended`] asks this of the face at the edge itself.
    ///
    /// # Cost
    /// [`Builder::neighbours_told`], and a pass over the faces of the world with a visit of their edges.
    fn neighbours_of_named_piece(&self, face: &Expr, into: &[FaceCriterion]) -> Vec<Vec<Name>> {
        let Expr::Call(_, q) = face else {
            return Vec::new();
        };
        if kind_of(q) != Some("SPLIT") {
            return Vec::new();
        }
        let neighbours = self.neighbours_told(q.get(3));
        let world = self.state().world();
        let told = world
            .faces()
            .iter()
            .any(|(id, f)| into.iter().any(|c| c.matches(f.name())) && lies_beside(world.face(id), &neighbours));
        if told { neighbours } else { Vec::new() }
    }

    /// The criterion of the faces a face query of an extrude or a revolve names: `SWEPT_FACE` the face `Side` from its
    /// entity, `CAP_FACE` the face `Start` or `End` (both without `isStart`) whose regions its entities bound.
    ///
    /// CADFS names the faces of both alike: the swept face of an entity, the cap at the sketch where the
    /// sweep starts (`isStart`) and the cap where it ends. So does the kernel, whose revolve starts at the sketch for
    /// one direction and at the far end of the second for two. A face query into a hole is [`Builder::hole_face`].
    fn swept_face(&self, query: &Expr) -> Result<FaceCriterion, TranslationError> {
        if let Some((copy, original)) = self.copy_query(query)? {
            return Ok(self.swept_face(original)?.seen_through(&Through::Copy(copy)));
        }
        let Expr::Call(_, args) = query else {
            return Err(query_error("a face query", query));
        };
        let (id, op) = args
            .first()
            .and_then(Expr::feature_id)
            .ok_or_else(|| query_error("the feature of a face query", query))?;
        if let Some(instance) = hole_instance(op) {
            return self.hole_face(id, instance, query);
        }
        if op == "opShell" && kind_of(args) == Some("OFFSET_FACE") {
            return self.offset_face(id, args.get(3), query);
        }
        let blend = is_blend(op) && kind_of(args) == Some("BLEND_FACE");
        let data = args.get(3);
        if op == "opLoft" {
            return self.lofted_face(id, kind_of(args), data, query);
        }
        if !is_sweep(op) && !blend {
            return Err(TranslationError::Unsupported(format!("face query {}", describe(query))));
        }
        let roles: &'static [Token] = match (kind_of(args), data.and_then(|d| d.get("isStart"))) {
            (Some("BLEND_FACE"), _) if blend => &[Token::Blend],
            (Some("SWEPT_FACE"), _) => &[Token::Side],
            (Some("CAP_FACE"), Some(Expr::Bool(true))) => &[Token::Start],
            (Some("CAP_FACE"), Some(Expr::Bool(false))) => &[Token::End],
            (Some("CAP_FACE"), _) => &[Token::Start, Token::End],
            _ => return Err(TranslationError::Unsupported(format!("face query {}", describe(query)))),
        };
        let creators = self.creators(id)?;
        let mut entities = self.disambiguation_entities(data, query)?;
        // A wall is named by every entity lying on it, also those that bound no face of their own, as a swept edge
        // is. Where each entity has exactly one wall those walls are what the query names.
        if roles == [Token::Side] {
            let walls = self.walls_of(&creators, &entities);
            if !walls.is_empty() && walls.iter().all(|w| w.len() == 1) {
                entities = walls.into_iter().flatten().collect();
            }
        }
        Ok(FaceCriterion {
            creators,
            roles,
            entities,
            rule: FaceRule::Each,
            scope: Vec::new(),
            through: Vec::new(),
        })
    }

    /// The criterion of the faces a face query of the loft `id` of the program names: `CAP_FACE` the cap `Start` or
    /// `End` of the section whose sketch its original set names ([`Builder::loft_cap`]), `SWEPT_FACE` every side face
    /// whose entities in the sections the original set names lie among its own entities there ([`FaceRule::Among`],
    /// [`LoftNaming::own`]).
    ///
    /// CADFS builds one side face over a chain of pieces that meet smoothly, where the kernel builds a
    /// face per matched piece; its query names the face by all entities of the chain, so it names several faces here. A
    /// loft has one cap at each end, so the end tells it; the regions its query names by imprint faces need not be
    /// read.
    ///
    /// CADFS names a side face by its entity, or its chain, together with the entity before and the one
    /// after it around the loop, and the side face of a loft through more than two sections mostly by its first two
    /// sections alone.
    ///
    /// # Errors
    /// [`TranslationError::Query`] for a loft that was not translated; [`TranslationError::Unsupported`] for another
    /// kind; those of [`Builder::loft_cap`] and [`Builder::disambiguation_entities`].
    fn lofted_face(
        &self,
        id: &str,
        kind: Option<&str>,
        data: Option<&Expr>,
        query: &Expr,
    ) -> Result<FaceCriterion, TranslationError> {
        let naming = self
            .lofts
            .get(id)
            .ok_or_else(|| TranslationError::Query(format!("no loft {id}")))?;
        let (roles, entities, scope): (&'static [Token], Vec<Name>, Vec<Name>) = match kind {
            Some("SWEPT_FACE") => {
                let named = self.disambiguation_entities(data, query)?;
                (&[Token::Side], naming.own(&named), naming.scope(&named))
            }
            Some("CAP_FACE") => (self.loft_cap(naming, data, query)?, Vec::new(), Vec::new()),
            _ => return Err(TranslationError::Unsupported(format!("face query {}", describe(query)))),
        };
        Ok(FaceCriterion {
            creators: self.creators(id)?,
            roles,
            entities,
            rule: FaceRule::Among,
            scope,
            through: Vec::new(),
        })
    }

    /// The criteria of a `MID_CAP_EDGE` of the loft `id`: the edge of the section at `capPos` (its index among the
    /// sections of the program, points counted) on the side face its original set names, as a `SWEPT_FACE` names it
    /// ([`Builder::lofted_face`]). At the first and the last section that edge lies between the side face and the cap
    /// there, `Start` or `End`; the kernel's loft has no edge at a section between, where its side faces run on.
    ///
    /// # Errors
    /// [`TranslationError::Query`] for a loft that was not translated or without `capPos`; [`TranslationError::Unsupported`]
    /// for a section between the first and the last, or an end that is a point; those of [`Builder::lofted_face`].
    fn loft_cap_edge(
        &self,
        id: &str,
        data: Option<&Expr>,
        query: &Expr,
    ) -> Result<Vec<EdgeCriterion>, TranslationError> {
        let naming = self
            .lofts
            .get(id)
            .ok_or_else(|| TranslationError::Query(format!("no loft {id}")))?;
        let at = data
            .and_then(|d| d.get("capPos"))
            .and_then(Expr::number)
            .ok_or_else(|| query_error("the section of a cap edge of a loft", query))?;
        let last = naming.sections - 1;
        let end = |k: usize| {
            matches!(
                compare_exact(at, k as f64, "a whole index of a section as written"),
                Ordering::Equal
            )
        };
        let (role, cap): (&'static [Token], &Option<Name>) = if end(0) {
            (&[Token::Start], &naming.ends[0])
        } else if end(last) {
            (&[Token::End], &naming.ends[1])
        } else {
            return Err(unsupported("loft edge at a section between the first and the last"));
        };
        if cap.is_none() {
            return Err(unsupported("loft edge at a point"));
        }
        let side = self.lofted_face(id, Some("SWEPT_FACE"), data, query)?;
        let cap = FaceCriterion {
            creators: self.creators(id)?,
            roles: role,
            entities: Vec::new(),
            rule: FaceRule::Among,
            scope: Vec::new(),
            through: Vec::new(),
        };
        Ok(vec![EdgeCriterion::Between(vec![side], vec![cap])])
    }

    /// The names of the bodies a body query names: the `SWEPT_BODY` of an extrude or a revolve from entities, every
    /// body of the state with a face that feature created from one of the entities (a face `Side` from it, or a cap
    /// whose regions it bounds); the `COPY` of a mirror or a pattern, every body with a face of the copy whose original
    /// the query it derives from names ([`Builder::body_criteria`]). Every such body is named, not only the one with
    /// the most of the entities; a body an `Add` joined to an older body is that older body.
    ///
    /// # Errors
    /// Those of [`Builder::body_criteria`]; [`TranslationError::Query`] if no body has such a face.
    ///
    /// # Cost
    /// Per body of the state a pass over its faces per entity of the query.
    fn queried_bodies(&self, query: &Expr) -> Result<Vec<Name>, TranslationError> {
        let criteria = self.body_criteria(query)?;
        let state = self.state();
        let names: Vec<Name> = state
            .bodies()
            .iter()
            .map(|&b| state.world().body(b))
            .filter(|body| body.faces().any(|face| criteria.iter().any(|c| c.matches(face.name()))))
            .map(|body| body.name().clone())
            .collect();
        if names.is_empty() {
            return Err(query_error("a body named so", query));
        }
        Ok(names)
    }

    /// The criteria of the faces of the bodies a body query names: per entity of a `SWEPT_BODY` of an extrude or a
    /// revolve the faces the feature created from it; of a `SWEPT_BODY` of a loft, whose one body the regions of its
    /// sections name, every face the loft made ([`FaceRule::Among`] over the entities of all its sections); of a
    /// `COPY` of a mirror or a pattern those of the query it derives from, seen through the copy
    /// ([`Builder::copy_query`]).
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for a query of another kind or feature; [`TranslationError::Query`] for
    /// malformed data or a feature the program has not made.
    fn body_criteria(&self, query: &Expr) -> Result<Vec<FaceCriterion>, TranslationError> {
        if let Some((copy, original)) = self.copy_query(query)? {
            return Ok(self
                .body_criteria(original)?
                .into_iter()
                .map(|c| c.seen_through(&Through::Copy(copy.clone())))
                .collect());
        }
        let Expr::Call(f, args) = query else {
            return Err(query_error("a body query", query));
        };
        let refused = || TranslationError::Unsupported(format!("body query {}", describe(query)));
        if f != "makeQuery" || kind_of(args) != Some("SWEPT_BODY") {
            return Err(refused());
        }
        let (id, op) = args
            .first()
            .and_then(Expr::feature_id)
            .ok_or_else(|| query_error("the feature of a body query", query))?;
        // A loft builds one body, which the regions of its sections name: every face it made, a cap or a side from
        // the entities of the sections.
        if op == "opLoft" {
            let naming = self
                .lofts
                .get(id)
                .ok_or_else(|| query_error("a loft the program has made", query))?;
            let entities: Vec<Name> = naming.loops.iter().flatten().flatten().cloned().collect();
            return Ok(vec![FaceCriterion {
                creators: self.creators(id)?,
                roles: &[Token::Side, Token::Start, Token::End],
                entities: entities.clone(),
                rule: FaceRule::Among,
                scope: entities,
                through: Vec::new(),
            }]);
        }
        if !is_sweep(op) {
            return Err(refused());
        }
        let creators = self.creators(id)?;
        Ok(self
            .disambiguation_entities(args.get(3), query)?
            .into_iter()
            .map(|entity| FaceCriterion {
                creators: creators.clone(),
                roles: &[Token::Side, Token::Start, Token::End],
                entities: vec![entity],
                rule: FaceRule::Each,
                scope: Vec::new(),
                through: Vec::new(),
            })
            .collect())
    }

    /// The copy a `COPY` query of a mirror, a pattern or a transform of the program names, `makeQuery(id +
    /// "F2.opPattern", "COPY", …, {"derivedFrom": q, "instanceName": "k"})`, and the query `q` of the original it
    /// derives from; empty for any other query. CADFS numbers the copies of a pattern from 1, the seed
    /// not among them, where the kernel's instance (1, 1) is the seed: its copy k is the kernel's instance (k + 1, 1). A
    /// mirror and a transform make one copy, which the kernel names without an instance.
    ///
    /// # Errors
    /// [`TranslationError::Query`] for a feature the program has not made, no query it derives from, or an instance
    /// that is no copy; [`TranslationError::Unsupported`] for a copy of another feature.
    fn copy_query<'q>(&self, query: &'q Expr) -> Result<Option<(CopyOf, &'q Expr)>, TranslationError> {
        let Expr::Call(f, args) = query else {
            return Ok(None);
        };
        let Some((id, "opPattern")) = args.first().and_then(Expr::feature_id) else {
            return Ok(None);
        };
        if f != "makeQuery" || kind_of(args) != Some("COPY") {
            return Ok(None);
        }
        let data = args.get(3);
        let original = match data.and_then(|d| d.get("derivedFrom")) {
            Some(Expr::List(list)) => match list.as_slice() {
                [one] => one,
                _ => return Err(unsupported("a copy derived from several queries")),
            },
            Some(one) => one,
            None => return Err(query_error("what a copy derives from", query)),
        };
        let owner = self
            .features
            .get(id)
            .cloned()
            .ok_or_else(|| query_error("a copy of a feature the program has made", query))?;
        let NameBody::Numbered { kind, .. } = owner.body() else {
            return Err(query_error("a copy of a feature", query));
        };
        let instance = match kind {
            Token::Mirror | Token::Transform => None,
            Token::CircularPattern | Token::LinearPattern => {
                let copy = match data.and_then(|d| d.get("instanceName")) {
                    Some(Expr::String(k)) => k.parse::<u32>().ok().filter(|&k| k >= FIRST_COPY),
                    _ => None,
                }
                .ok_or_else(|| query_error("the instance of a copy", query))?;
                Some(PatternFeature::instance_name(&owner, (copy + 1, FIRST_INDEX)))
            }
            _ => {
                return Err(unsupported(
                    "a copy of a feature that is no mirror, pattern or transform",
                ));
            }
        };
        Ok(Some((CopyOf { owner, instance }, original)))
    }

    /// The cap of the loft of `naming` that a `CAP_FACE` query names: `Start` where its original set names the sketch
    /// of the first section (its imprint face or its entities), `End` where it names that of the last one. The section
    /// tells the cap, not `isStart`, which the programs write as true for the caps at either end.
    ///
    /// # Errors
    /// [`TranslationError::Query`] for malformed data, or an original set that names the sketch of neither end or of
    /// both.
    fn loft_cap(
        &self,
        naming: &LoftNaming,
        data: Option<&Expr>,
        query: &Expr,
    ) -> Result<&'static [Token], TranslationError> {
        let [first, last] = naming.ends.each_ref().map(Option::as_ref);
        let Some(Expr::List(items)) = data.and_then(|d| d.get("disambiguationData")) else {
            return Err(query_error("the original set of a cap", query));
        };
        let mut named = Vec::new();
        for item in items {
            let Expr::Call(osd, osd_args) = item else {
                return Err(query_error("an original set", query));
            };
            // A true dependency tells apart what the original sets name together; it is checked where the query
            // resolves ([`dependency_tells_apart`]).
            if osd == "TDD" {
                continue;
            }
            let [Expr::List(set)] = osd_args.as_slice() else {
                return Err(query_error("an original set", query));
            };
            if osd != "OSD" {
                return Err(TranslationError::Unsupported(format!("face disambiguation {osd}")));
            }
            for s in set {
                let sketch = match s {
                    Expr::Call(_, args) => args.first().and_then(Expr::feature_id).map(|(sketch, _)| sketch),
                    _ => None,
                };
                named.extend(sketch.and_then(|sketch| self.features.get(sketch)));
            }
        }
        let names = |end: Option<&Name>| end.is_some_and(|sketch| named.contains(&sketch));
        match (names(first), names(last)) {
            (true, false) => Ok(&[Token::Start]),
            (false, true) => Ok(&[Token::End]),
            _ => Err(query_error(
                "the face of the first or the last section of a loft",
                query,
            )),
        }
    }

    /// The features of the kernel that the feature `id` of the program became: its own and the further ones its
    /// translation inserted (an extrude or a revolve per sketch, the new bodies of an `Add` without contact).
    fn creators(&self, id: &str) -> Result<Vec<Name>, TranslationError> {
        let creator = self
            .features
            .get(id)
            .ok_or_else(|| TranslationError::Query(format!("no feature {id}")))?;
        Ok(std::iter::once(creator)
            .chain(self.further.get(id).into_iter().flatten())
            .cloned()
            .collect())
    }

    /// The entities of the sketches an `OSD([sQuery(…), …])` names that the sketches have.
    ///
    /// # Errors
    /// [`TranslationError::Query`] for malformed data or if it names no entity a sketch has;
    /// [`TranslationError::Unsupported`] for another disambiguation.
    fn disambiguation_entities(&self, data: Option<&Expr>, query: &Expr) -> Result<Vec<Name>, TranslationError> {
        let names = self.named_entities(data, query)?;
        if names.is_empty() {
            return Err(query_error("an entity a sketch has", query));
        }
        Ok(names)
    }

    /// The entities of the sketches an `OSD([sQuery(…), …])` names that the sketches have, possibly none.
    ///
    /// # Errors
    /// [`TranslationError::Query`] for malformed data; [`TranslationError::Unsupported`] for another disambiguation.
    fn named_entities(&self, data: Option<&Expr>, query: &Expr) -> Result<Vec<Name>, TranslationError> {
        let Some(Expr::List(items)) = data.and_then(|d| d.get("disambiguationData")) else {
            return Err(query_error("the entities of a face", query));
        };
        let mut names = Vec::new();
        for item in items {
            let Expr::Call(osd, osd_args) = item else {
                return Err(query_error("an original set", query));
            };
            // A true dependency tells apart what the original sets name together; it is checked where the query
            // resolves ([`dependency_tells_apart`]).
            if osd == "TDD" {
                continue;
            }
            let [Expr::List(set)] = osd_args.as_slice() else {
                return Err(query_error("an original set", query));
            };
            if osd != "OSD" {
                return Err(TranslationError::Unsupported(format!("face disambiguation {osd}")));
            }
            for s in set {
                let (sketch, entity) = sketch_entity(s).ok_or_else(|| query_error("an entity of a sketch", query))?;
                names.extend(self.sketches.get(sketch).and_then(|e| e.get(entity)).cloned());
            }
        }
        Ok(names)
    }
}

/// How a tool feature of the program sweeps its regions, everything of it but the regions and the operation: what
/// the translation keeps the same over the features it makes of one operation of the program ([`Builder::sweep`],
/// [`Builder::loft`]).
#[derive(Clone, Debug)]
enum Sweep {
    /// An extrude along the normal of the sketch or along a direction.
    Extrude {
        /// How far.
        extent: ExtrudeExtent,
        /// Against the normal.
        flip: bool,
        /// Where it starts.
        start: ExtrudeStart,
        /// The drafts of the side along the direction and of the second of two sides.
        drafts: (Option<Draft>, Option<Draft>),
        /// The object whose direction it goes along; none for the normal of the sketch.
        direction: Option<AxisChoice>,
    },
    /// A revolve about an axis.
    Revolve {
        /// The line of a sketch or the straight edge.
        axis: Reference,
        /// How far.
        extent: RevolveExtent,
        /// The other way about the axis.
        flip: bool,
    },
    /// A sweep along a path of entities of a sketch, without twist.
    Path {
        /// The entities of the path.
        path: Vec<Reference>,
    },
    /// A loft through the sections of the regions, one per sketch.
    Loft {
        /// The point where the matching begins; none for the default of the kernel.
        start: Option<Reference>,
        /// The connections of the program.
        connections: Vec<LoftConnection>,
        /// The guides of the program.
        guides: Vec<Reference>,
        /// The points the loft begins or ends in.
        points: LoftPoints,
    },
}

impl Sweep {
    /// The feature of the kernel named `name` that sweeps `regions` so, with `operation`.
    fn feature(&self, name: Name, regions: Vec<Reference>, operation: ToolOperation) -> Feature {
        self.built(name, regions, ProfileResult::Solid(operation))
    }

    /// The feature of the kernel named `name` that sweeps `profile` so and builds `result`: solids of regions, or
    /// sheets of regions and curves.
    fn built(&self, name: Name, profile: Vec<Reference>, result: ProfileResult) -> Feature {
        match self {
            Sweep::Extrude {
                extent,
                flip,
                start,
                drafts,
                direction,
            } => {
                let feature = ExtrudeFeature::new(name, profile, extent.clone(), *flip, result);
                Feature::Extrude(
                    feature
                        .with_start(*start)
                        .with_drafts(drafts.0, drafts.1)
                        .with_direction(direction.clone()),
                )
            }
            Sweep::Revolve { axis, extent, flip } => Feature::Revolve(RevolveFeature::new(
                name,
                profile,
                axis.clone(),
                extent.clone(),
                *flip,
                result,
            )),
            Sweep::Loft {
                start,
                connections,
                guides,
                points,
            } => Feature::Loft(LoftFeature::new(
                name,
                profile,
                start.clone(),
                connections.clone(),
                guides.clone(),
                points.clone(),
                result,
            )),
            Sweep::Path { path } => Feature::Sweep(SweepFeature::new(name, profile, path.clone(), 0.0, result)),
        }
    }

    /// The key of the program under which its operation names the curves of a surface.
    fn surface_key(&self) -> &'static str {
        match self {
            Sweep::Path { .. } => "surfaceProfiles",
            Sweep::Extrude { .. } | Sweep::Revolve { .. } | Sweep::Loft { .. } => "surfaceEntities",
        }
    }

    /// The key of the program under which its operation names the regions.
    fn regions_key(&self) -> &'static str {
        match self {
            Sweep::Path { .. } => "profiles",
            Sweep::Extrude { .. } | Sweep::Revolve { .. } | Sweep::Loft { .. } => "entities",
        }
    }

    /// The token of the names of its features.
    fn token(&self) -> Token {
        match self {
            Sweep::Extrude { .. } => Token::Extrude,
            Sweep::Revolve { .. } => Token::Revolve,
            Sweep::Loft { .. } => Token::Loft,
            Sweep::Path { .. } => Token::Sweep,
        }
    }

    /// The operation of the program, for the reasons of the translation.
    fn what(&self) -> &'static str {
        match self {
            Sweep::Extrude { .. } => "extrude",
            Sweep::Revolve { .. } => "revolve",
            Sweep::Loft { .. } => "loft",
            Sweep::Path { .. } => "sweep",
        }
    }
}

/// The result kind of a tool feature of the program, its `operationType`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum ResultKind {
    /// `NEW`, the default: new bodies.
    New,
    /// `ADD`: united with the bodies it touches.
    Add,
    /// `REMOVE`: subtracted from every body.
    Remove,
    /// `INTERSECT`: what lies in the tools of every body.
    Intersect,
}

/// The result kind the `operationType` of the parameters `map` of the operation `what` of the program asks for, `NEW`
/// where it gives none. An intersection only where the translation makes one feature of the operation (`single`):
/// intersecting with the union of the tools is not intersecting with each tool in turn.
///
/// # Errors
/// [`TranslationError::Unsupported`] for another kind, and for an intersection of several features.
pub(super) fn result_kind(map: &Expr, what: &str, single: bool) -> Result<ResultKind, TranslationError> {
    match map.get("operationType") {
        None => Ok(ResultKind::New),
        Some(Expr::Name(n)) => match n.rsplit('.').next() {
            Some("NEW") => Ok(ResultKind::New),
            Some("ADD") => Ok(ResultKind::Add),
            Some("REMOVE") => Ok(ResultKind::Remove),
            Some("INTERSECT") if single => Ok(ResultKind::Intersect),
            Some("INTERSECT") => Err(unsupported(&format!("{what} INTERSECT of regions of several sketches"))),
            _ => Err(unsupported(&format!("{what} operationType {n}"))),
        },
        Some(other) => Err(unsupported(&format!("{what} operationType {}", describe(other)))),
    }
}

/// True if the query `query` names points: a `qCreatedBy`, `sQuery` or `makeQuery` of the entity type `VERTEX`.
fn is_point_query(query: &Expr) -> bool {
    let Expr::Call(f, args) = query else {
        return false;
    };
    let kind = match f.as_str() {
        "qCreatedBy" | "sQuery" => args.get(1),
        "makeQuery" => args.get(2),
        _ => None,
    };
    matches!(kind, Some(Expr::Name(n)) if n == "VERTEX" || n.ends_with(".VERTEX"))
}

/// True if the query `query` names faces of bodies: a `makeQuery` of the entity type `FACE` that is no imprint of a
/// sketch, whose faces are its regions.
pub(super) fn is_body_face_query(query: &Expr) -> bool {
    let Expr::Call(f, args) = query else {
        return false;
    };
    f == "makeQuery"
        && kind_of(args) != Some("IMPRINT")
        && matches!(args.get(2), Some(Expr::Name(n)) if n == "FACE" || n.ends_with(".FACE"))
}

/// True for the operation of an id of the program that makes the faces of a blend: `opFillet` or `opChamfer`, whose
/// faces both name as `BLEND_FACE` and `BLEND_EDGE`, and the kernel as `Blend`.
fn is_blend(op: &str) -> bool {
    matches!(op, "opFillet" | "opChamfer")
}

/// True for the operation of an id of the program that creates the faces of a tool feature: `opExtrude`, `opRevolve`
/// or `opSweep`, whose faces all name as `SWEPT_FACE` and `CAP_FACE`, and the kernel as `Side`, `Start` and `End`.
fn is_sweep(op: &str) -> bool {
    matches!(op, "opExtrude" | "opRevolve" | "opSweep")
}

/// An edge of the plane graph of a sketch, as the loops of its regions run along it.
struct RegionEdge {
    /// The indices of the regions on its sides: one on the outer boundary of the sketch, two inside its area.
    regions: Vec<usize>,
    /// Its ends in the coordinates of the sketch.
    ends: [Vec3; 2],
}

/// The edges of the face a sketch imprints, with the frame of the sketch (see `Builder::imprint`).
struct FaceEdges {
    /// The frame of the sketch.
    frame: Frame,
    /// The edges of the face.
    edges: Vec<FaceEdge>,
}

/// An edge of the face a sketch imprints.
#[derive(Clone)]
struct FaceEdge {
    /// The curve of the edge, in the world.
    curve: Curve,
    /// The start of the range of the edge.
    t0: f64,
    /// The end of the range of the edge.
    t1: f64,
    /// Whether its source direction runs against the kernel's, as its construction gives it
    /// ([`Builder::swept_reversal`]): empty for an edge of no sweep, `Some(None)` where its constructions or the entities
    /// of a cap edge disagree.
    construction: Option<Option<bool>>,
}

impl FaceEdge {
    /// True if the point `at` of the world lies on the edge, within the largest local tolerance: a piece of an entity
    /// through it lies on the edge.
    ///
    /// # Cost
    /// A projection onto the curve of the edge.
    fn lies_under(&self, at: Vec3) -> bool {
        let (_, distance) = self.curve.project(at, self.t0, self.t1);
        match compare_with_tolerance(distance, 0.0, MAX_LOCAL_TOL) {
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        }
    }
}

/// What a sketch on a face or a plane gets imprinted ([`Builder::imprint`], [`Builder::region_imprint`]).
enum Imprint {
    /// The edges of the face the sketch lies on, a face of the model or regions of another sketch: the edit that
    /// projects them into the sketch, and the edges.
    Face(Box<(SketchEdit, FaceEdges)>),
    /// A construction plane, which has no edges: the regions of the sketch are its imprint faces.
    Plane,
    /// A face the translation cannot imprint: it does not resolve to faces of the model, regions of another sketch or
    /// a construction plane, or its edges have no images in the sketch.
    Unknown,
}

/// The direction in which an imprint face query reads the side and the ends of an imprint edge along a segment of a
/// region ([`Builder::runs_against_face`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Reading {
    /// Along the entity of the query, in its source direction: the segment lies on no edge of the face of the sketch.
    Own,
    /// Along the edge of the face the segment lies on, whose source direction is known: true where it runs against the
    /// source direction of the entity.
    Inherited(bool),
    /// Along an edge of the face whose constructions, or the source directions of the entities of a cap edge,
    /// disagree: neither the side nor the ends can be read.
    Unknown,
    /// On an edge of the face of no sweep, read along the entity: what that reading does not find does not tell that
    /// CADFS has no face there ([`Builder::imprint_region`]).
    Unconstructed,
}

/// How an imprint edge lies beside a region ([`ImprintEdge::bounds`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Beside {
    /// No piece of the entity between the vertices bounds the region on the side of the query.
    No,
    /// A piece between the vertices bounds the region on the side of the query.
    OnSide,
    /// A piece bounds the region along an edge of the face whose direction is unknown ([`Reading::Unknown`]): its
    /// vertices are those of the query, in either order, and the side cannot be read.
    Unread,
}

/// A piece of an entity that an imprint face query names as a boundary of its region.
struct ImprintEdge {
    /// The entity.
    entity: Name,
    /// The side of the entity, seen in its direction, on which the region lies.
    side: RegionSide,
    /// The vertices that tell the piece from the other pieces of the entity.
    vertices: Vec<ImprintVertex>,
    /// The query also names a vertex the sketch does not have: an intersection of entities that do not meet, e.g. a
    /// line the sketch trimmed back after the query was made. It tells no piece ([`Builder::imprint_region`]).
    missing_vertex: bool,
}

/// A vertex of an imprint edge.
struct ImprintVertex {
    /// Where the vertex may lie, in the coordinates of the sketch: the intersection the query names, or each of
    /// several where it names none of them.
    points: Vec<Vec3>,
    /// The vertex is the end of the piece in the direction of the entity, not its start.
    at_end: bool,
}

impl ImprintEdge {
    /// How a loop of `region` runs along a piece of the entity: [`Beside::OnSide`] with the region on the side of the
    /// query and the vertices at the ends of the piece, [`Beside::Unread`] along an edge of the face of the sketch whose
    /// direction is unknown with the vertices at its ends in either order, [`Beside::No`] otherwise. Only a piece the
    /// entity names counts ([`ImprintEdge::names`]). Side and ends are read in the entity's direction, or in the
    /// direction of the edge of the face the piece lies on, which `against` gives ([`Builder::runs_against_face`]); a
    /// piece read on its side is preferred to one that cannot be read.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] if the entity or an inherited sweep has no resolved direction;
    /// [`TranslationError::Query`] if a boundary's source cannot be read from the solved sketch.
    fn bounds(
        &self,
        region: &Region,
        sketch: &Sketch,
        against: &impl Fn(&SketchSegment, &Name) -> Result<Reading, TranslationError>,
    ) -> Result<Beside, TranslationError> {
        if !region.bounds.iter().any(|bound| bound.entity == self.entity) {
            return Ok(Beside::No);
        }
        let mut unread = false;
        for lane in &region.loops {
            for (i, segment) in lane.segments.iter().enumerate() {
                if !self.names(segment, sketch) {
                    continue;
                }
                // Whether the direction in which side and ends are read runs against the segment's entity; none where
                // it is not known.
                let reversal = match against(segment, &self.entity)? {
                    Reading::Inherited(reversal) => Some(reversal),
                    Reading::Unknown => None,
                    Reading::Own | Reading::Unconstructed if segment.entity == self.entity => Some(false),
                    Reading::Own | Reading::Unconstructed => Some(self.runs_against(segment, sketch)?),
                };
                if let Some(reversal) = reversal
                    && segment.reversed != ((self.side == RegionSide::Right) != reversal)
                {
                    continue;
                }
                // The start and the end of the piece in the direction of the segment's entity; none for a loop
                // without corners, a closed curve, which no vertex tells.
                let ends = lane.corners.get(i).map(|&first| {
                    let second = lane.corners[(i + 1) % lane.corners.len()];
                    if segment.reversed {
                        (second, first)
                    } else {
                        (first, second)
                    }
                });
                let at = |vertex: &ImprintVertex, corner: Vec3| {
                    vertex.points.iter().any(|p| p.coincides(corner, LINEAR_RESOLUTION))
                };
                let matches = self.vertices.iter().all(|vertex| match (ends, reversal) {
                    (None, _) => false,
                    // A coincident imprint edge inherits both its side and its ends from the edge of the face: reversing
                    // only the side could select the neighbouring piece, or lose the requested one.
                    (Some((start, end)), Some(reversal)) => {
                        at(vertex, if vertex.at_end != reversal { end } else { start })
                    }
                    (Some((start, end)), None) => at(vertex, start) || at(vertex, end),
                });
                match (matches, reversal) {
                    (true, Some(_)) => return Ok(Beside::OnSide),
                    (true, None) => unread = true,
                    (false, _) => {}
                }
            }
        }
        Ok(if unread { Beside::Unread } else { Beside::No })
    }

    /// True if a piece of the entity on a loop of `region` lies on an edge of the face of the sketch of no sweep
    /// ([`Reading::Unconstructed`]), where its side is read along the entity for want of the edge's direction.
    ///
    /// # Errors
    /// Those of `against`.
    fn on_unconstructed_edge(
        &self,
        region: &Region,
        sketch: &Sketch,
        against: &impl Fn(&SketchSegment, &Name) -> Result<Reading, TranslationError>,
    ) -> Result<bool, TranslationError> {
        for segment in region.loops.iter().flat_map(|l| &l.segments) {
            if self.names(segment, sketch) && against(segment, &self.entity)? == Reading::Unconstructed {
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// True if the entity names `segment`, a segment of a loop of `region`, as an imprint edge: it is the earliest
    /// entity of the sketch lying on the segment, the one of the smallest name, whose curve the arrangement takes
    /// (step 4 of the regions); or an edge of the face of the sketch projected into it lying there, which CADFS
    /// keeps beside the entities on it. A later entity lying on an earlier one names no piece of it: CADFS's
    /// imprint makes the common piece an edge of the earlier.
    ///
    /// # Cost
    /// The entities on the segment ([`SketchSegment::entities`]), each looked up in `sketch`.
    fn names(&self, segment: &SketchSegment, sketch: &Sketch) -> bool {
        let projected = |name: &Name| matches!(sketch.object(name), Ok(SketchObject::Entity(e)) if sketch.entity(e).derivation.is_some());
        let mut on = segment.entities();
        if projected(&self.entity) {
            return on.any(|entity| *entity == self.entity);
        }
        on.filter(|entity| !projected(entity)).min() == Some(&self.entity)
    }

    /// Whether the entity runs against `segment`, a segment of a region that it lies on together with the entity of
    /// the segment, from their tangents at the middle of the segment.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] if the angular resolution cannot decide it; [`TranslationError::Query`] if the
    /// entity has no curve in `sketch`.
    fn runs_against(&self, segment: &SketchSegment, sketch: &Sketch) -> Result<bool, TranslationError> {
        let curve = sketch
            .named_curve(&self.entity)
            .map_err(|e| TranslationError::Query(format!("{e:?}")))?
            .ok_or_else(|| TranslationError::Query(format!("no entity {}", self.entity.to_text())))?;
        let t = 0.5 * (segment.t0 + segment.t1);
        let (s, _) = curve.curve.project(segment.curve.eval(t), curve.t0, curve.t1);
        let tangent = curve
            .curve
            .derivative(s)
            .normalized()
            .expect("a boundary entity has a regular curve");
        let direction = segment
            .curve
            .derivative(t)
            .normalized()
            .expect("a region's segment has a regular curve");
        match direction.side_within(tangent, segment.bounding_box().diagonal(), LINEAR_RESOLUTION) {
            Comparison::Less => Ok(true),
            Comparison::Greater => Ok(false),
            Comparison::Within => Err(unsupported(
                "an overlapping entity direction within the angular resolution",
            )),
        }
    }
}

/// What a face query of a tool feature, a blend or a hole names, structurally: a face one of the features `creators`
/// created in one of `roles`, told by `entities` by the rule `rule`.
#[derive(Clone)]
struct FaceCriterion {
    /// The features that may have created the face ([`Builder::creators`]).
    creators: Vec<Name>,
    /// The roles of the face.
    roles: &'static [Token],
    /// The entities that name the face (`Builder::disambiguation_entities`); not empty for [`FaceRule::Each`].
    entities: Vec<Name>,
    /// How the entities tell the face.
    rule: FaceRule,
    /// For [`FaceRule::Among`] the entities of the loops of the sections the query names; a source of a side face from
    /// none of them is not asked about. Empty otherwise.
    scope: Vec<Name>,
    /// What its faces are seen through, the outermost first ([`seen_parts`]): a query of the copy of a face (a `COPY`
    /// of a mirror or a pattern) names the faces of the copy whose originals the query of the original names, a query
    /// of the offset of a face (an `OFFSET_FACE` of a shell) the walls of the hollow whose sources it names. Empty for
    /// the faces themselves.
    through: Vec<Through>,
}

/// What the faces of a criterion are seen through ([`seen_parts`]): the faces it names are made of the faces the
/// criterion inside names.
#[derive(Clone)]
enum Through {
    /// The copy of a mirror or a pattern: its faces `Copy(original)`.
    Copy(CopyOf),
    /// The hollow feature of this name: its walls `Offset(source)`, the offsets of the faces of its solid.
    Offset(Name),
}

impl Through {
    /// The face `part` comes from: the original of a face of the copy, the source of a wall of the hollow; none for a
    /// face that is neither.
    fn original_of(&self, part: &Name) -> Option<Name> {
        match self {
            Through::Copy(copy) => copy.original_of(part),
            Through::Offset(hollow) => match part.body() {
                NameBody::Created {
                    creator,
                    role: Token::Offset,
                    sources,
                } if creator == hollow => match sources.as_slice() {
                    [source] => Some(source.clone()),
                    _ => None,
                },
                _ => None,
            },
        }
    }
}

/// How the entities of a [`FaceCriterion`] tell its faces.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum FaceRule {
    /// Every entity names the face: its sources (for `Side`), the bounds of its regions (for `Start` and `End`), the
    /// walls of the edge it comes from (for `Blend`) or the points of its instance (for the `Bore` of a hole) contain
    /// all of them. The faces of an extrude, a revolve, a blend or a hole.
    Each,
    /// The entities are exactly those that name the face as for [`FaceRule::Each`], no fewer and no more: a face told
    /// by its original set alone, without its role, such as the source of an offset face of a shell, which is the
    /// side face of one entity or the cap whose regions the entities bound.
    Exactly,
    /// The sources of a side face from the sections the query names (its scope) lie among the entities; a cap is told
    /// by its role alone. The faces of a loft, whose side faces each come from one entity per section, and which has
    /// one cap at each end.
    Among,
}

/// What tells the faces of a loft apart in the queries of the program ([`Builder::loft_naming`]).
///
/// Invariant: every loop lists its places in order around the loop, a place per side face of the section: the entities
/// its segment lies on, sorted and not empty; consecutive places differ, the first not repeated at the end. Established
/// by [`Builder::loft_naming`].
struct LoftNaming {
    /// The sketches of the caps at the start and the end: of the first and the last section of regions; none at an end
    /// where the loft begins or ends in a point, which has no cap.
    ends: [Option<Name>; 2],
    /// The number of the sections of the program, its points among them.
    sections: usize,
    /// The places of every loop of every section, each with the entities its segment lies on.
    loops: Vec<Vec<Vec<Name>>>,
}

impl LoftNaming {
    /// True if one of the entities `named` lies on the place `place`.
    fn is_named(place: &[Name], named: &[Name]) -> bool {
        place.iter().any(|e| named.contains(e))
    }

    /// The loops that hold one of the entities `named`.
    fn named_loops<'a>(&'a self, named: &'a [Name]) -> impl Iterator<Item = &'a Vec<Vec<Name>>> {
        self.loops
            .iter()
            .filter(|l| l.iter().any(|place| LoftNaming::is_named(place, named)))
    }

    /// The entities of the loops that hold one of the entities `named`: the scope of a query of a side face.
    fn scope(&self, named: &[Name]) -> Vec<Name> {
        self.named_loops(named).flatten().flatten().cloned().collect()
    }

    /// The entities among `named` that are a side face's own, loop by loop: those of the places whose neighbours on
    /// both sides around their loop are named too, as CADFS names a side face by its entity, or its
    /// chain, and the two around it; those of all places named in a loop where none is surrounded so (one entity, or
    /// one named without its neighbours); and those of no loop. A place is named by any of its entities: a segment
    /// that lies on several entities is one side face, which the program may name by any of them.
    fn own(&self, named: &[Name]) -> Vec<Name> {
        let mut own = Vec::new();
        let named_on = |place: &[Name]| {
            place
                .iter()
                .filter(|e| named.contains(e))
                .cloned()
                .collect::<Vec<Name>>()
        };
        for l in self.named_loops(named) {
            let n = l.len();
            let is_named = |i: usize| LoftNaming::is_named(&l[i], named);
            let surrounded: Vec<usize> = (0..n)
                .filter(|&i| is_named(i) && is_named((i + n - 1) % n) && is_named((i + 1) % n))
                .collect();
            if surrounded.is_empty() {
                own.extend(l.iter().flat_map(|place| named_on(place)));
            } else {
                own.extend(surrounded.into_iter().flat_map(|i| named_on(&l[i])));
            }
        }
        let scope = self.scope(named);
        own.extend(named.iter().filter(|e| !scope.contains(e)).cloned());
        own
    }
}

/// What an edge query names, by the faces on both sides of its edges.
#[derive(Clone)]
enum EdgeCriterion {
    /// One face meets one of the first criteria, the other one of the second.
    Between(Vec<FaceCriterion>, Vec<FaceCriterion>),
    /// Both faces are faces `Side` (or merged from such faces) of one of `creators`, each from entities of `walls`, and
    /// both together from one entity of every wall ([`Builder::walls_of`]), the faces seen through the copies
    /// `through` ([`seen_parts`]).
    Sides {
        creators: Vec<Name>,
        walls: Vec<Vec<Name>>,
        through: Vec<Through>,
    },
    /// One face meets `wall`, the other is no face of the creators of `wall`: where a wall of a tool ends on an older
    /// face that took the place of its cap ([`Builder::names_on_the_older_body`]).
    OnAnOlderPlane { wall: FaceCriterion },
    /// An edge of `edges` that touches a face of `faces`, at least at a vertex.
    Touching {
        edges: Box<EdgeCriterion>,
        faces: Vec<FaceCriterion>,
    },
    /// One face is a face `Blend` of one of `creators` from an edge that met `edge` in the state before it; the other
    /// meets one of `into`, and shares an edge with a face of each of `beside`: where the contact curve of a blend
    /// lies.
    Blended {
        creators: Vec<Name>,
        edge: Box<EdgeCriterion>,
        into: Vec<FaceCriterion>,
        beside: Vec<Vec<Name>>,
    },
    /// Both faces are faces `Blend` of one of `creators`, one from an edge that met the first of `edges` in the state
    /// before it, the other from an edge that met the second: where two bands meet at a corner.
    BetweenBlends {
        creators: Vec<Name>,
        edges: Box<(EdgeCriterion, EdgeCriterion)>,
    },
    /// The offset of an edge `edge` names, by the hollow feature `hollow`: one face is a wall `Offset(source)` of the
    /// hollow, the other a wall too or the rim of an opening (a face `Side(source)` of the hollow, or a piece of the
    /// open face itself), and `edge` names the edge between the sources ([`offset_sides`]).
    Offset { hollow: Name, edge: Box<EdgeCriterion> },
}

impl EdgeCriterion {
    /// The criterion of the copies under `copy` of the edges this one names: the same, with the faces seen through
    /// `copy` ([`seen_parts`]).
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for an edge of a blend, whose faces it reads by the edges they come from.
    fn seen_through(self, copy: &Through) -> Result<EdgeCriterion, TranslationError> {
        let faces = |criteria: Vec<FaceCriterion>| criteria.into_iter().map(|c| c.seen_through(copy)).collect();
        Ok(match self {
            EdgeCriterion::Between(x, y) => EdgeCriterion::Between(faces(x), faces(y)),
            EdgeCriterion::Sides {
                creators,
                walls,
                mut through,
            } => {
                through.insert(0, copy.clone());
                EdgeCriterion::Sides {
                    creators,
                    walls,
                    through,
                }
            }
            EdgeCriterion::OnAnOlderPlane { wall } => EdgeCriterion::OnAnOlderPlane {
                wall: wall.seen_through(copy),
            },
            EdgeCriterion::Touching { edges, faces: touched } => EdgeCriterion::Touching {
                edges: Box::new(edges.seen_through(copy)?),
                faces: faces(touched),
            },
            EdgeCriterion::Blended { .. } | EdgeCriterion::BetweenBlends { .. } => {
                return Err(unsupported("an edge of the copy of a blend"));
            }
            EdgeCriterion::Offset { .. } => return Err(unsupported("an edge of the copy of a shell")),
        })
    }

    /// True if `edge`, which has the faces of [`EdgeCriterion::matches`], touches what the criterion asks it to touch.
    ///
    /// # Cost
    /// The faces at the ends of the edge, each against the faces of the criterion.
    fn touches(&self, edge: EdgeRef<'_>) -> bool {
        match self {
            EdgeCriterion::Touching { edges, faces } => {
                edges.touches(edge)
                    && edge
                        .vertices()
                        .any(|v| v.faces().any(|f| faces.iter().any(|c| c.matches(f.name()))))
            }
            EdgeCriterion::Blended { into, beside, .. } => edge
                .faces()
                .any(|f| into.iter().any(|c| c.matches(f.name())) && lies_beside(f, beside)),
            EdgeCriterion::Between(..)
            | EdgeCriterion::Sides { .. }
            | EdgeCriterion::OnAnOlderPlane { .. }
            | EdgeCriterion::BetweenBlends { .. }
            | EdgeCriterion::Offset { .. } => true,
        }
    }

    /// True if an edge with the face `a` on one side and `b` on the other meets the criterion in this order.
    fn matches(&self, a: &Name, b: &Name) -> bool {
        match self {
            EdgeCriterion::Touching { edges, .. } => edges.matches(a, b),
            EdgeCriterion::Blended {
                creators, edge, into, ..
            } => into.iter().any(|c| c.matches(b)) && blended_from(a, creators, edge),
            EdgeCriterion::BetweenBlends { creators, edges } => {
                blended_from(a, creators, &edges.0) && blended_from(b, creators, &edges.1)
            }
            EdgeCriterion::Between(x, y) => x.iter().any(|c| c.matches(a)) && y.iter().any(|c| c.matches(b)),
            EdgeCriterion::Offset { hollow, edge } => {
                offset_sides(hollow, a, b).is_some_and(|(a, b)| edge.matches(&a, &b))
            }
            EdgeCriterion::OnAnOlderPlane { wall } => wall.matches(a)
                && seen_parts(&wall.through, b).iter().all(
                    |part| !matches!(part.body(), NameBody::Created { creator, .. } if wall.creators.contains(creator)),
                ),
            EdgeCriterion::Sides {
                creators,
                walls,
                through,
            } => {
                // The sources of the parts of a face (all of them of the entities) that are faces `Side` of one of the
                // creators: a face a boolean merged from the sides of entities in a row, e.g. two lines on one cone,
                // counts with the parts the query names.
                let sources = |name: &Name| {
                    let mut from: Vec<Name> = Vec::new();
                    for part in seen_parts(through, name) {
                        if let NameBody::Created {
                            creator: c,
                            role: Token::Side,
                            sources,
                        } = part.body()
                            && creators.contains(c)
                            && !sources.is_empty()
                            && sources
                                .iter()
                                .all(|s| entity_origins(s).iter().any(|o| walls.iter().flatten().any(|e| e == o)))
                        {
                            from.extend(sources.iter().flat_map(entity_origins));
                        }
                    }
                    (!from.is_empty()).then_some(from)
                };
                let (Some(x), Some(y)) = (sources(a), sources(b)) else {
                    return false;
                };
                walls
                    .iter()
                    .all(|wall| wall.iter().any(|e| x.contains(e) || y.contains(e)))
            }
        }
    }
}

/// The faces `a` and `b` of an edge seen through the offset of the hollow feature `hollow`: the source of a wall
/// `Offset(source)` of it; the source of the rim `Side(source)` of an opening, or a face of another feature itself (a
/// piece of an open face, which keeps its name), on the other side of a wall. None where neither is a wall: an edge
/// the hollow did not make.
fn offset_sides(hollow: &Name, a: &Name, b: &Name) -> Option<(Name, Name)> {
    let wall = |name: &Name| {
        face_parts(name)
            .iter()
            .find_map(|part| Through::Offset(hollow.clone()).original_of(part))
    };
    let rim = |name: &Name| match name.stem().body() {
        NameBody::Created {
            creator,
            role: Token::Side,
            sources,
        } if creator == hollow && sources.len() == 1 => sources[0].clone(),
        _ => name.clone(),
    };
    match (wall(a), wall(b)) {
        (Some(a), Some(b)) => Some((a, b)),
        (Some(a), None) => Some((a, rim(b))),
        (None, Some(b)) => Some((rim(a), b)),
        (None, None) => None,
    }
}

/// True if `face` shares an edge with a face of each of `neighbours`: true without any.
///
/// # Cost
/// A visit of the edges of the face per neighbour.
fn lies_beside(face: FaceRef<'_>, neighbours: &[Vec<Name>]) -> bool {
    neighbours.iter().all(|names| {
        face.edges()
            .any(|edge| edge.faces().any(|other| names.contains(other.name())))
    })
}

/// True if the face named `face` (or a part of it) is a face `Blend` of one of `creators` from an edge that met `edge`,
/// whose faces its name keeps.
fn blended_from(face: &Name, creators: &[Name], edge: &EdgeCriterion) -> bool {
    face_parts(face).iter().any(|part| {
        let NameBody::Created {
            creator,
            role: Token::Blend,
            sources,
        } = part.body()
        else {
            return false;
        };
        creators.contains(creator)
            && sources.iter().any(|source| match source.stem().body() {
                NameBody::Edge { faces } => match faces.as_slice() {
                    [x, y] => edge.matches(x, y) || edge.matches(y, x),
                    _ => false,
                },
                _ => false,
            })
    })
}

impl FaceCriterion {
    /// The criterion of the faces made under `copy` of the faces this one names (their copies, their offsets): the
    /// same, with the faces seen through `copy` as well, outside what it sees through already.
    fn seen_through(mut self, copy: &Through) -> FaceCriterion {
        self.through.insert(0, copy.clone());
        self
    }

    /// True if the face named `name` meets the criterion: its stem, or for a merged face the stem of one of its parts.
    fn matches(&self, name: &Name) -> bool {
        match self.rule {
            FaceRule::Each | FaceRule::Exactly => self.score(name) == self.entities.len(),
            FaceRule::Among => self.score(name) > 0,
        }
    }

    /// How many of the entities name the face named `name`: of its stem, or for a merged face of its parts together,
    /// those parts counting that one of the creators created in one of the roles; 0 otherwise.
    ///
    /// By [`FaceRule::Among`] 1 for a face that meets the criterion and 0 otherwise; by [`FaceRule::Exactly`] the
    /// number of the entities for a face named by exactly them and 0 otherwise.
    fn score(&self, name: &Name) -> usize {
        if self.rule == FaceRule::Among {
            return usize::from(seen_parts(&self.through, name).iter().any(|part| self.among(part)));
        }
        let bounded = self.bounded(name);
        let found = self.entities.iter().filter(|e| bounded.contains(e)).count();
        match self.rule {
            FaceRule::Exactly if bounded.iter().any(|e| !self.entities.contains(e)) => 0,
            FaceRule::Each | FaceRule::Exactly | FaceRule::Among => found,
        }
    }

    /// The entities that name the face named `name` as [`FaceRule::Each`] reads them: of its stem, or for a merged
    /// face of its parts together, those parts counting that one of the creators created in one of the roles.
    fn bounded(&self, name: &Name) -> Vec<Name> {
        let mut bounded: Vec<Name> = Vec::new();
        for part in seen_parts(&self.through, name) {
            let NameBody::Created { creator, role, sources } = part.body() else {
                continue;
            };
            if !self.creators.contains(creator) || !self.roles.contains(role) {
                continue;
            }
            if *role == Token::Side {
                bounded.extend(sources.iter().flat_map(entity_origins));
            } else if *role == Token::Bore {
                // The face of a hole has the points of its instance as its sources.
                bounded.extend(sources.iter().cloned());
            } else if *role == Token::Blend {
                bounded.extend(sources.iter().flat_map(edge_walls));
            } else {
                bounded.extend(
                    sources
                        .iter()
                        .flat_map(region_entities)
                        .flat_map(|e| entity_origins(&e)),
                );
            }
        }
        bounded
    }

    /// True if one of the creators created the face `part` in one of the roles and, for a side face, every source of it
    /// with an origin in the scope has an origin among the entities, and one source has ([`FaceRule::Among`]).
    fn among(&self, part: &Name) -> bool {
        let NameBody::Created { creator, role, sources } = part.body() else {
            return false;
        };
        if !self.creators.contains(creator) || !self.roles.contains(role) {
            return false;
        }
        if *role != Token::Side {
            return true;
        }
        let asked: Vec<Vec<Name>> = sources
            .iter()
            .map(entity_origins)
            .filter(|origins| origins.iter().any(|o| self.scope.contains(o)))
            .collect();
        !asked.is_empty()
            && asked
                .iter()
                .all(|origins| origins.iter().any(|o| self.entities.contains(o)))
    }
}

impl OpenSketch {
    /// The reference to the point at `p`: the one created before at the same coordinates, or a new one.
    fn point(&mut self, p: (f64, f64)) -> SketchRef {
        SketchRef::Created {
            edit: self.point_edit(p),
            index: 0,
        }
    }

    /// The edit that creates the point at `p`, as [`OpenSketch::point`] takes it.
    fn point_edit(&mut self, p: (f64, f64)) -> usize {
        let key = (p.0.to_bits(), p.1.to_bits());
        match self.points.get(&key) {
            Some(&edit) => edit,
            None => {
                let edit = self.edits.len();
                self.edits.push(SketchEdit::AddPoint {
                    position: self.turn.apply(p),
                });
                self.points.insert(key, edit);
                edit
            }
        }
    }

    /// The reference to the point at `p` as the end of a line or an arc: the point of the first end created before
    /// within [`JOIN_DISTANCE`] of it where none lies within the linear resolution, otherwise as
    /// [`OpenSketch::point`].
    ///
    /// # Cost
    /// O(ends of the sketch so far): sketches of the library have at most a few thousand.
    fn end(&mut self, p: (f64, f64)) -> SketchRef {
        SketchRef::Created {
            edit: self.end_edit(p),
            index: 0,
        }
    }

    /// The edit that creates the point at `p` as an end, as [`OpenSketch::end`] takes it.
    fn end_edit(&mut self, p: (f64, f64)) -> usize {
        let at = Vec2::new(p.0, p.1);
        // Ends within the linear resolution the kernel's sketch joins itself, where they stay points of their own.
        let resolved = self.ends.iter().any(|(q, _)| q.coincides(at, LINEAR_RESOLUTION));
        let joined = self
            .ends
            .iter()
            .find(|(q, _)| !resolved && q.coincides(at, JOIN_DISTANCE))
            .map(|&(_, edit)| edit);
        match joined {
            Some(edit) => {
                self.points.entry((p.0.to_bits(), p.1.to_bits())).or_insert(edit);
                edit
            }
            None => {
                let edit = self.point_edit(p);
                self.ends.push((at, edit));
                edit
            }
        }
    }

    /// The line from `start` to `end`. Empty for a line whose ends are one point ([`OpenSketch::end`]), which bounds
    /// nothing and is no entity of the kernel: the entities meeting there share the point.
    fn line(&mut self, start: (f64, f64), end: (f64, f64)) -> Option<EntityGeometry<SketchRef>> {
        if Vec2::new(start.0, start.1).coincides(Vec2::new(end.0, end.1), LINEAR_RESOLUTION) {
            self.merge(start, end);
            return None;
        }
        let (a, b) = (self.end(start), self.end(end));
        if a == b {
            return None;
        }
        Some(EntityGeometry::Line(LineEntity { start: a, end: b }))
    }

    /// Makes `p` and `q`, within the linear resolution of each other, one point: the entities created at either share
    /// the point created at the first of them. Points both already created stay two, which the kernel's sketch joins.
    fn merge(&mut self, p: (f64, f64), q: (f64, f64)) {
        let key = |p: (f64, f64)| (p.0.to_bits(), p.1.to_bits());
        let (kp, kq) = (key(p), key(q));
        match (self.points.get(&kp).copied(), self.points.get(&kq).copied()) {
            (Some(_), Some(_)) => {}
            (Some(edit), None) => {
                self.points.insert(kq, edit);
            }
            (None, Some(edit)) => {
                self.points.insert(kp, edit);
            }
            (None, None) => {
                let edit = self.end_edit(p);
                self.points.insert(kq, edit);
            }
        }
    }

    /// A new point that no other entity shares: the middle of an arc.
    fn mid_point(&mut self, p: (f64, f64)) -> SketchRef {
        let edit = self.edits.len();
        self.edits.push(SketchEdit::AddPoint {
            position: self.turn.apply(p),
        });
        SketchRef::Created { edit, index: 0 }
    }
}

/// A turn about the normal of a sketch plane, from the coordinates of CADFS's frame to those of the
/// kernel's.
///
/// Invariant: cos² + sin² = 1 within the rounding of a unit vector. Established by [`reference_turn`].
#[derive(Clone, Copy, Debug, PartialEq)]
struct PlaneTurn {
    /// The cosine of the angle from the kernel's x axis to CADFS's.
    cos: f64,
    /// Its sine, towards the kernel's y axis.
    sin: f64,
}

impl PlaneTurn {
    /// No turn: the frames agree, as on the base planes.
    const NONE: PlaneTurn = PlaneTurn { cos: 1.0, sin: 0.0 };

    /// The point (u, v) of CADFS's frame in the kernel's frame, on the plane (z = 0).
    /// A vector of the plane (a derivative) turns the same way: the turn keeps the origin.
    fn apply(self, (u, v): (f64, f64)) -> Vec3 {
        if self == PlaneTurn::NONE {
            return Vec3::new(u, v, 0.0);
        }
        Vec3::new(self.cos * u - self.sin * v, self.sin * u + self.cos * v, 0.0)
    }
}

/// The turn from CADFS's frame of a sketch on a face to the kernel's frame `frame` on the same plane.
///
/// CADFS's frame, reconstructed from the frames the library stores with its sketches: the base plane
/// whose normal lies nearest to the normal of the face (Top, Front or Right, either way) gives its x axis of a sketch
/// on it with that orientation, and the projection of that axis onto the plane is the x axis. Where the normal lies
/// equally near to two base planes, within the angular resolution, Front goes before Right and Right before Top. The
/// origin is the projection of the world origin, as the kernel's. On a plane parallel to a base plane the frames agree,
/// and on one parallel to Z as well.
fn reference_turn(frame: &Frame) -> PlaneTurn {
    let normal = frame.z();
    let plane = BasePlane::nearest(normal);
    // The normal makes a cosine of at least 1/√3 with the nearest of three perpendicular axes: Within does not occur.
    let reversed = match classify(normal.dot(plane.normal()), ANGULAR_RESOLUTION) {
        Comparison::Less => true,
        Comparison::Within | Comparison::Greater => false,
    };
    let x = Frame::new(frame.origin(), normal, plane.frame(reversed).x())
        .expect("the x axis of the nearest base plane is not parallel to the normal")
        .x();
    // The axes as the tips of unit vectors, within the angular resolution.
    if x.coincides(frame.x(), ANGULAR_RESOLUTION) {
        return PlaneTurn::NONE;
    }
    PlaneTurn {
        cos: x.dot(frame.x()),
        sin: x.dot(frame.y()),
    }
}

/// The points of an arc of a program as the kernel's arc takes them.
#[derive(Clone, Copy, Debug, PartialEq)]
struct ArcPoints {
    /// The centre.
    center: (f64, f64),
    /// The start, from which the arc runs counterclockwise.
    start: (f64, f64),
    /// The middle of the arc, halfway between start and end.
    mid: (f64, f64),
    /// The end.
    end: (f64, f64),
}

/// The arc from `start` through `through` to `end` as the kernel's arc of CADFS's: its centre, its ends
/// in the counterclockwise order, and its middle (the kernel's arc has its middle point halfway along it; the program's
/// third point lies anywhere on it). Empty for three points on a line: the middle one within the linear resolution of
/// the chord. The ends of an arc drawn clockwise are swapped, so that the kernel's arc runs counterclockwise as CADFS's
/// does; where the source metadata says an arc runs clockwise (a mirrored entity), its queries are
/// mapped to this direction like those of a circle ([`Builder::source_reversed`]).
fn arc(start: (f64, f64), through: (f64, f64), end: (f64, f64)) -> Option<ArcPoints> {
    let (a, b, c) = (
        Vec2::new(start.0, start.1),
        Vec2::new(through.0, through.1),
        Vec2::new(end.0, end.1),
    );
    // Twice the signed area of the triangle: |c − a| times the distance of `through` from the chord. Within the linear
    // resolution of the chord the three points lie on a line and give no arc.
    let counterclockwise = match classify(Vec2::double_area(a, b, c), LINEAR_RESOLUTION * (c - a).length()) {
        Comparison::Less => false,
        Comparison::Within => return None,
        Comparison::Greater => true,
    };
    let center = Vec2::circumcentre(a, b, c)?;
    let radius = (a - center).length();
    let angle = |p: Vec2| atan2(p.y - center.y, p.x - center.x);
    let (from, to) = (angle(a), angle(c));
    let tau = std::f64::consts::TAU;
    let sweep = if counterclockwise {
        (to - from).rem_euclid(tau)
    } else {
        -(from - to).rem_euclid(tau)
    };
    let (sin, cos) = sin_cos(from + sweep / 2.0);
    let mid = center + Vec2::new(cos, sin) * radius;
    let (start, end) = if counterclockwise { (start, end) } else { (end, start) };
    Some(ArcPoints {
        center: (center.x, center.y),
        start,
        mid: (mid.x, mid.y),
        end,
    })
}

/// The base plane a query of a plane names, if it is one.
fn base_plane(query: &Expr) -> Option<BasePlane> {
    let Expr::Call(f, args) = query else {
        return None;
    };
    let Some(Expr::Call(make, made)) = args.first() else {
        return None;
    };
    let [Expr::String(plane)] = made.as_slice() else {
        return None;
    };
    if f != "qCreatedBy" || make != "makeId" {
        return None;
    }
    match plane.as_str() {
        "Top.planeOp" => Some(BasePlane::Top),
        "Front.planeOp" => Some(BasePlane::Front),
        "Right.planeOp" => Some(BasePlane::Right),
        _ => None,
    }
}

/// The single query of `qUnion([q])`.
fn single(union: &Expr) -> Option<&Expr> {
    match union {
        Expr::Call(f, args) if f == "qUnion" => match args.as_slice() {
            [Expr::List(list)] if list.len() == 1 => list.first(),
            _ => None,
        },
        _ => None,
    }
}

/// The queries of a union with the queries of every union in it in its place, in their order.
fn flattened_union(queries: &[Expr]) -> Vec<Expr> {
    queries
        .iter()
        .flat_map(|q| match q {
            Expr::Call(f, args) if f == "qUnion" => match args.as_slice() {
                [Expr::List(inner)] => flattened_union(inner),
                _ => vec![q.clone()],
            },
            _ => vec![q.clone()],
        })
        .collect()
}

/// The sketch whose imprint object of the kind `kind` (`FACE`, `EDGE`) `makeQuery(id + "F0.imprint", "IMPRINT", kind,
/// …)` names, `F0`; empty for another query.
fn imprint_sketch<'a>(query: &'a Expr, kind: &str) -> Option<&'a str> {
    let Expr::Call(f, args) = query else {
        return None;
    };
    let (sketch, "imprint") = args.first().and_then(Expr::feature_id)? else {
        return None;
    };
    (f == "makeQuery" && kind_of(args) == Some("IMPRINT") && matches!(args.get(2), Some(Expr::Name(n)) if n == kind))
        .then_some(sketch)
}

/// The sketch whose regions `qSketchRegion(id + "F0", …)` names, `F0`; empty for another query.
fn sketch_region_sketch(query: &Expr) -> Option<&str> {
    let Expr::Call(f, args) = query else {
        return None;
    };
    (f == "qSketchRegion")
        .then(|| args.first().and_then(Expr::feature_id))
        .flatten()
        .map(|(sketch, _)| sketch)
}

/// The kind of a `makeQuery(id, kind, …)`, e.g. `IMPRINT`.
fn kind_of(args: &[Expr]) -> Option<&str> {
    match args.get(1) {
        Some(Expr::String(kind)) => Some(kind),
        _ => None,
    }
}

/// True for `qCreatedBy(makeId("Origin.pointOp"), VERTEX)`.
fn is_world_origin(query: &Expr) -> bool {
    let Expr::Call(f, args) = query else {
        return false;
    };
    let Some(Expr::Call(make, made)) = args.first() else {
        return false;
    };
    f == "qCreatedBy" && make == "makeId" && matches!(made.as_slice(), [Expr::String(s)] if s == "Origin.pointOp")
}

/// The bound of one direction of an extrude, without its entity ([`Builder::end_condition`] reads it). A value of
/// [`BOUNDS`] read by [`bound`]; it has no invariant of its own.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Bound {
    /// By the depth.
    Blind,
    /// By the depth in all, half of it to each side of the sketch; only for the first direction.
    Symmetric,
    /// Through every body.
    ThroughAll,
    /// Up to the next body.
    UpToNext,
    /// Up to a face or a plane.
    UpToFace,
    /// Up to a part.
    UpToBody,
    /// Up to a vertex or a point of a sketch.
    UpToVertex,
}

/// The values of a bound of an extrude by the end of their name (`BoundingType.UP_TO_NEXT`,
/// `SecondDirectionBoundingType.UP_TO_NEXT`).
const BOUNDS: [(&str, Bound); 7] = [
    (".BLIND", Bound::Blind),
    (".SYMMETRIC", Bound::Symmetric),
    (".THROUGH_ALL", Bound::ThroughAll),
    (".UP_TO_NEXT", Bound::UpToNext),
    (".UP_TO_SURFACE", Bound::UpToFace),
    (".UP_TO_BODY", Bound::UpToBody),
    (".UP_TO_VERTEX", Bound::UpToVertex),
];

/// The offset of the end of the bound under `key` (`endBound` or `secondDirectionBound`) of the extrude `map`, a bound
/// that ends at an object, as the kernel's end up to an object takes it: with the switch of the bound (`hasOffset`,
/// `hasSecondDirectionOffset`) its distance (`offsetDistance`, `secondDirectionOffsetDistance`) towards the sketch,
/// turned beyond the object by its opposite direction (`offsetOppositeDirection`,
/// `secondDirectionOffsetOppositeDirection`); 0 without the switch, whatever distance the program writes.
///
/// # Preconditions
/// `key` is `endBound` or `secondDirectionBound`.
///
/// # Errors
/// [`TranslationError::Syntax`] for a switch without its distance.
fn end_offset(map: &Expr, key: &str) -> Result<f64, TranslationError> {
    let (has, distance, opposite) = match key {
        "endBound" => ("hasOffset", "offsetDistance", "offsetOppositeDirection"),
        "secondDirectionBound" => (
            "hasSecondDirectionOffset",
            "secondDirectionOffsetDistance",
            "secondDirectionOffsetOppositeDirection",
        ),
        other => panic!("the bounds of an extrude are endBound and secondDirectionBound, not {other}"),
    };
    if map.get(has) != Some(&Expr::Bool(true)) {
        return Ok(0.0);
    }
    let distance = map
        .get(distance)
        .and_then(Expr::number)
        .ok_or_else(|| syntax("the offset distance of a bound of an extrude"))?;
    Ok(if map.get(opposite) == Some(&Expr::Bool(true)) {
        -distance
    } else {
        distance
    })
}

/// The bound of the extrude `map` under `key`, blind if the program gives none.
///
/// # Preconditions
/// The value under `key`, if any, is one of [`BOUNDS`]; the extrude checks it first.
fn bound(map: &Expr, key: &str) -> Bound {
    match map.get(key) {
        None => Bound::Blind,
        Some(Expr::Name(n)) => BOUNDS
            .iter()
            .find(|(end, _)| n.ends_with(end))
            .map(|&(_, bound)| bound)
            .expect("the extrude checked its bounds"),
        Some(other) => panic!("the extrude checked its bounds, not {other:?}"),
    }
}

/// An object among the entities of a construction plane.
enum PlaneObject {
    /// A base plane, a planar face or a construction plane.
    Plane(PlaneChoice),
    /// The world origin, a vertex, a point of a sketch or a construction point.
    Point(PointChoice),
    /// An edge or an entity of a sketch.
    Line(Reference),
}

/// The definition of the plane the type `kind` of `cPlane` makes from `objects`, which keep their order; the numbers
/// from `number`, the flags as given. See [`Builder::construction_plane`].
///
/// # Errors
/// [`TranslationError::Unsupported`] for another type or another combination of objects, or a number that is no value.
fn plane_definition(
    kind: &str,
    objects: Vec<PlaneObject>,
    number: &dyn Fn(&str) -> Option<Expr>,
    opposite: bool,
    flip_alignment: bool,
) -> Result<PlaneDefinition, TranslationError> {
    let mut planes = Vec::new();
    let mut points = Vec::new();
    let mut lines = Vec::new();
    for object in objects {
        match object {
            PlaneObject::Plane(plane) => planes.push(plane),
            PlaneObject::Point(point) => points.push(point),
            PlaneObject::Line(line) => lines.push(line),
        }
    }
    let shape = (planes.len(), points.len(), lines.len());
    let no = || {
        TranslationError::Unsupported(format!(
            "cPlane {kind} of {} planes, {} points, {} lines",
            shape.0, shape.1, shape.2
        ))
    };
    let mut plane = planes.into_iter();
    let mut point = points.into_iter();
    let mut line = lines.into_iter();
    Ok(match (kind, shape) {
        ("OFFSET", (1, 0, 0)) => {
            let value = number("offset")
                .as_ref()
                .and_then(Expr::number)
                .ok_or_else(|| unsupported("a cPlane offset that is no number"))?;
            PlaneDefinition::Offset {
                base: plane.next().ok_or_else(no)?,
                distance: value.abs(),
                reverse: opposite
                    != compare_exact(value, 0.0, "the sign of a number of the program, which says the side").is_lt(),
            }
        }
        ("PLANE_POINT", (1, 1, 0)) => PlaneDefinition::ThroughPoint {
            base: plane.next().ok_or_else(no)?,
            point: point.next().ok_or_else(no)?,
        },
        ("THREE_POINT", (0, 3, 0)) => {
            let (a, b, c) = (point.next(), point.next(), point.next());
            PlaneDefinition::ThreePoints {
                points: [a.ok_or_else(no)?, b.ok_or_else(no)?, c.ok_or_else(no)?],
            }
        }
        ("LINE_POINT", (0, 1, 1)) => PlaneDefinition::NormalToLine {
            line: line.next().ok_or_else(no)?,
            point: point.next().ok_or_else(no)?,
        },
        ("CURVE_POINT", (0, 1, 1)) => PlaneDefinition::NormalToCurve {
            curve: line.next().ok_or_else(no)?,
            point: point.next().ok_or_else(no)?,
        },
        ("MID_PLANE", (2, 0, 0)) => {
            let (first, second) = (plane.next().ok_or_else(no)?, plane.next().ok_or_else(no)?);
            PlaneDefinition::Middle {
                of: PlaneMiddle::Planes {
                    first,
                    second,
                    other_bisector: flip_alignment,
                },
            }
        }
        ("MID_PLANE", (0, 0, 1)) => PlaneDefinition::Middle {
            of: PlaneMiddle::Line {
                line: line.next().ok_or_else(no)?,
            },
        },
        ("MID_PLANE", (0, 2, 0)) => {
            let (first, second) = (point.next().ok_or_else(no)?, point.next().ok_or_else(no)?);
            PlaneDefinition::Middle {
                of: PlaneMiddle::Points { first, second },
            }
        }
        ("LINE_ANGLE", (_, _, _)) if shape.2 >= 1 && shape.0 + shape.1 + shape.2 <= 2 => {
            let angle = number("angle")
                .as_ref()
                .and_then(Expr::angle)
                .ok_or_else(|| unsupported("a cPlane angle that is no number"))?;
            let axis = line.next().ok_or_else(no)?;
            let from = match (plane.next(), point.next(), line.next()) {
                (Some(on), None, None) => Some(AngleFrom::Plane(on)),
                (None, Some(on), None) => Some(AngleFrom::Point(on)),
                (None, None, Some(second)) => Some(AngleFrom::Line(second)),
                (None, None, None) => None,
                _ => return Err(no()),
            };
            PlaneDefinition::AtAngle {
                line: axis,
                from,
                angle,
                reverse: opposite,
            }
        }
        _ => return Err(no()),
    })
}

/// The entity of the point `id` of a vertex query of a sketch with the entities `entities` (by their ids in the
/// program), and the part of it: a point entity by its own id, which may end like a part (`E61.center`), else the
/// `start`, `end` or `center` of the entity before the last dot, or a fit point `k.internal` of a spline (the fit point
/// of index k among all of them, from 0). None if the sketch has no such entity.
fn point_entity<'e>(entities: &'e BTreeMap<String, Name>, id: &'e str) -> Option<(&'e Name, Option<&'e str>)> {
    if let Some(name) = entities.get(id) {
        return Some((name, None));
    }
    match id.rsplit_once('.') {
        Some((entity, part @ ("start" | "end" | "center"))) => entities.get(entity).map(|name| (name, Some(part))),
        Some((rest, "internal")) => {
            let (entity, index) = rest.rsplit_once('.')?;
            index.parse::<usize>().ok()?;
            entities.get(entity).map(|name| (name, Some(&id[entity.len() + 1..])))
        }
        _ => None,
    }
}

/// The fit point of the spline `spline` that the part `part` of a vertex query names: its first point for `start`, its
/// last for `end` (of an open spline), the fit point of index k for `k.internal`, where the point that closes a closed
/// spline is its first. None for another part or an index beyond the fit points.
fn spline_point(spline: &InterpolatingSplineEntity<SketchPointId>, part: &str) -> Option<SketchPointId> {
    let index = match part {
        "start" if !spline.is_closed() => 0,
        "end" if !spline.is_closed() => spline.points.len() - 1,
        _ => part.strip_suffix(".internal")?.parse::<usize>().ok()?,
    };
    match spline.points.get(index) {
        Some(&point) => Some(point),
        None if spline.is_closed() && index == spline.points.len() => Some(spline.points[0]),
        None => None,
    }
}

/// The sketch and the entity of `sQuery(id + "F0.wireOp", EDGE, "E1")`.
fn sketch_entity(query: &Expr) -> Option<(&str, &str)> {
    let Expr::Call(f, args) = query else {
        return None;
    };
    let (Some((sketch, _)), Some(Expr::String(entity))) = (args.first().and_then(Expr::feature_id), args.get(2)) else {
        return None;
    };
    (f == "sQuery").then_some((sketch, entity.as_str()))
}

/// The sketch whose wire edges that are no construction geometry a query names:
/// `qConstructionFilter(qBodyType(qCreatedBy(id + "F0", EDGE), BodyType.WIRE), ConstructionObject.NO)`, the curves of
/// the sketch `F0` as CADFS's dialogs pick them; empty for another query.
fn sketch_wires(query: &Expr) -> Option<&str> {
    let Expr::Call(filter, args) = query else {
        return None;
    };
    let (Some(Expr::Call(body_type, inner)), Some(Expr::Name(construction))) = (args.first(), args.get(1)) else {
        return None;
    };
    let (Some(Expr::Call(created, of)), Some(Expr::Name(wire))) = (inner.first(), inner.get(1)) else {
        return None;
    };
    let edges = matches!(of.get(1), Some(Expr::Name(kind)) if kind == "EDGE" || kind == "EntityType.EDGE");
    let (sketch, rest) = of.first().and_then(Expr::feature_id)?;
    (filter == "qConstructionFilter"
        && construction == "ConstructionObject.NO"
        && body_type == "qBodyType"
        && wire == "BodyType.WIRE"
        && created == "qCreatedBy"
        && edges
        && rest.is_empty())
    .then_some(sketch)
}

/// The entity an imprint edge derives from: `makeQuery(…, "IMPRINT", EDGE, {"derivedFrom": sQuery(…), …})`; empty if
/// it derives from geometry of the model.
fn imprinted_entity(edge: &Expr) -> Option<&str> {
    sketch_entity(imprint_source(edge)?).map(|(_, entity)| entity)
}

/// The query an imprint edge derives from, `derivedFrom` of `makeQuery(…, "IMPRINT", EDGE, {…})`: an entity of the
/// sketch (`sQuery`) or an edge of the model the face of the sketch imprints; empty for another query.
fn imprint_source(edge: &Expr) -> Option<&Expr> {
    let Expr::Call(f, args) = edge else {
        return None;
    };
    if f != "makeQuery" || kind_of(args) != Some("IMPRINT") {
        return None;
    }
    args.get(3)?.get("derivedFrom")
}

/// Per pair of entities whose intersections a query names by their order (`OD(k)`): which of the intersections,
/// counted along the first entity, is the k-th in CADFS's order. A pair without an entry is in the order
/// along the first entity.
type IntersectionOrders = BTreeMap<EntityPair, Vec<usize>>;

/// A pair of entities of a sketch by their ids in the program: the sketch, the first and the second entity.
type EntityPair = (String, String, String);

/// The orders of intersections other than along the first entity: every permutation of the intersections of every
/// pair in `ordered` (with their number), combined over the pairs.
///
/// # Errors
/// [`TranslationError::Unsupported`] if there are more than [`MAX_INTERSECTION_ORDERS`] combinations.
fn intersection_orders(ordered: &BTreeMap<EntityPair, usize>) -> Result<Vec<IntersectionOrders>, TranslationError> {
    let mut count: usize = 1;
    for &n in ordered.values() {
        count = (1..=n).try_fold(count, usize::checked_mul).unwrap_or(usize::MAX);
        if count > MAX_INTERSECTION_ORDERS {
            return Err(unsupported("an imprint edge named by the order of many intersections"));
        }
    }
    let mut all = vec![IntersectionOrders::new()];
    for (pair, &n) in ordered {
        let mut next = Vec::with_capacity(all.len());
        for orders in &all {
            for permutation in permutations(n) {
                let mut more = orders.clone();
                more.insert(pair.clone(), permutation);
                next.push(more);
            }
        }
        all = next;
    }
    let identity = |o: &IntersectionOrders| o.values().all(|p| p.iter().enumerate().all(|(i, &j)| i == j));
    Ok(all.into_iter().filter(|o| !identity(o)).collect())
}

/// Every permutation of 0..n, the identity first.
fn permutations(n: usize) -> Vec<Vec<usize>> {
    if n == 0 {
        return vec![Vec::new()];
    }
    let mut all = Vec::new();
    for shorter in permutations(n - 1) {
        for at in (0..n).rev() {
            let mut p = shorter.clone();
            p.insert(at, n - 1);
            all.push(p);
        }
    }
    all
}

/// The pairs of a topology disambiguation in the data of a query, `{"disambiguationData": [TD([[q, sense], …]), …]}`:
/// each adjacent object with its sense. None if the data has no such list or one of its pairs is malformed.
fn topology(data: Option<&Expr>) -> Option<Vec<(&Expr, f64)>> {
    let Some(Expr::List(items)) = data.and_then(|d| d.get("disambiguationData")) else {
        return None;
    };
    let mut pairs = Vec::new();
    for item in items {
        let Expr::Call(td, td_args) = item else {
            return None;
        };
        if td != "TD" {
            continue;
        }
        let [Expr::List(list)] = td_args.as_slice() else {
            return None;
        };
        for pair in list {
            let Expr::List(pair) = pair else {
                return None;
            };
            let [object, sense] = pair.as_slice() else {
                return None;
            };
            pairs.push((object, sense.number()?));
        }
    }
    Some(pairs)
}

/// The objects of the topology disambiguations in the data of a query, with or without a sense: `TD([q, …])` as a split
/// of a boolean writes it, `TD([[q, sense], …])` as [`topology`] reads it. None if the data has no list of them.
fn adjacent_objects(data: Option<&Expr>) -> Option<Vec<&Expr>> {
    let Some(Expr::List(items)) = data.and_then(|d| d.get("disambiguationData")) else {
        return None;
    };
    let mut objects = Vec::new();
    for item in items {
        let Expr::Call(td, td_args) = item else {
            return None;
        };
        if td != "TD" {
            continue;
        }
        let [Expr::List(list)] = td_args.as_slice() else {
            return None;
        };
        for entry in list {
            match entry {
                Expr::List(pair) => objects.push(pair.first()?),
                object => objects.push(object),
            }
        }
    }
    Some(objects)
}

/// True if the data of a query holds a true dependency, `{"disambiguationData": [TDD([…]), …]}`: the object the
/// query names depends on the objects it lists, which tells apart the pieces its original sets name together, e.g.
/// the side faces of the pieces of one entity. Where the original sets name one object, the true dependency is met by
/// it; where they name several, it tells the one that lies over its piece ([`Builder::told_by_dependency`]).
fn has_true_dependency(data: Option<&Expr>) -> bool {
    matches!(data.and_then(|d| d.get("disambiguationData")), Some(Expr::List(items))
        if items.iter().any(|item| matches!(item, Expr::Call(f, _) if f == "TDD")))
}

/// True if the query of the arguments `args` has a true dependency that tells apart what its original sets name
/// together ([`has_true_dependency`]): one its criterion does not read. The criterion of an offset of a shell
/// (`OFFSET_FACE`, `OFFSET_EDGE`) reads its true dependency as the face or edge it is the offset of
/// ([`Builder::offset_face`]), and every piece of that offset depends on it alike.
fn dependency_tells_apart(args: &[Expr]) -> bool {
    !matches!(kind_of(args), Some("OFFSET_FACE" | "OFFSET_EDGE")) && has_true_dependency(args.get(3))
}

/// The order of an order disambiguation in the data of a query, `{"disambiguationData": [OD(k)]}`; None without one.
fn order(data: Option<&Expr>) -> Option<usize> {
    let Some(Expr::List(items)) = data.and_then(|d| d.get("disambiguationData")) else {
        return None;
    };
    items.iter().find_map(|item| match item {
        Expr::Call(od, args) if od == "OD" => match args.as_slice() {
            [k] => k.number().map(|k| k as usize),
            _ => None,
        },
        _ => None,
    })
}

/// The stems of the names a face has from the features that created it: of its name, or for a face a boolean merged
/// of the names of its parts.
fn face_parts(name: &Name) -> Vec<Name> {
    let stem = name.stem();
    match stem.body() {
        NameBody::Merged { parts } => parts.iter().map(Name::stem).collect(),
        _ => vec![stem],
    }
}

/// The parts of the face named `name` ([`face_parts`]) as seen through the copies and offsets `through`, the outermost
/// first: per copy the parts that are faces of the copy, each taken back to the parts of its original
/// ([`Through::original_of`]); a part that is no face of the copy (of a face a boolean merged with a face of the copy)
/// drops out. The parts themselves without copies.
///
/// # Examples
/// The face `Mirror 1 · Copy(Extrude 1 · End)` seen through Mirror 1 is `Extrude 1 · End`; `Extrude 1 · End` seen
/// through it is nothing.
///
/// # Cost
/// O(parts) per copy.
fn seen_parts(through: &[Through], name: &Name) -> Vec<Name> {
    through.iter().fold(face_parts(name), |parts, copy| {
        parts
            .iter()
            .filter_map(|part| copy.original_of(part))
            .flat_map(|original| face_parts(&original))
            .collect()
    })
}

/// True if the face named `name` (or a part of it) is a face an extrude or a revolve created in one of `roles`.
fn swept(name: &Name, roles: &[Token]) -> bool {
    face_parts(name).iter().any(|part| {
        matches!(part.body(), NameBody::Created { creator, role, .. }
            if roles.contains(role)
                && matches!(creator.body(), NameBody::Numbered { kind: Token::Extrude | Token::Revolve, .. }))
    })
}

/// The entity `entity` itself and, for a projection of an edge into a sketch, the entities from which that edge's faces
/// were swept, for a projection of an entity of another sketch (the edge of a region a sketch on it imprints) that
/// entity, down to the entities no projection made.
///
/// # Cost
/// Linear in the size of the name of `entity`.
fn entity_origins(entity: &Name) -> Vec<Name> {
    let mut origins = vec![entity.clone()];
    let stem = entity.stem();
    if let NameBody::Created {
        role: Token::Projected,
        sources,
        ..
    } = stem.body()
    {
        for source in sources {
            if let NameBody::Edge { faces } = source.stem().body() {
                for part in faces.iter().flat_map(face_parts) {
                    if let NameBody::Created {
                        role: Token::Side,
                        sources: swept,
                        ..
                    } = part.body()
                    {
                        origins.extend(swept.iter().flat_map(entity_origins));
                    }
                }
            } else {
                origins.extend(entity_origins(source));
            }
        }
    }
    origins
}

/// The entities of the walls beside an edge named `edge`: the sources of the faces `Side` it lies between, by which a
/// program names the blend of that edge, whether that edge is a cap edge of one wall or a swept edge of two.
fn edge_walls(edge: &Name) -> Vec<Name> {
    let stem = edge.stem();
    let NameBody::Edge { faces } = stem.body() else {
        return Vec::new();
    };
    let mut walls = Vec::new();
    for part in faces.iter().flat_map(face_parts) {
        if let NameBody::Created {
            role: Token::Side,
            sources,
            ..
        } = part.body()
        {
            walls.extend(sources.iter().flat_map(entity_origins));
        }
    }
    walls
}

/// The entities that bound a region, from the evidence of its name.
fn region_entities(region: &Name) -> Vec<Name> {
    region
        .links()
        .iter()
        .flat_map(|link| match &link.key().evidence {
            Evidence::Bounded(bounds) => bounds.iter().map(|b| b.entity.clone()).collect(),
            _ => Vec::new(),
        })
        .collect()
}

/// The reference to the object named `name` in `state`.
fn reference(state: &State, name: Name) -> Result<Reference, TranslationError> {
    Reference::new(state, name.clone()).map_err(|e| TranslationError::Query(format!("{}: {e:?}", name.to_text())))
}

/// Whether `name` names an edge that the body marks as smooth, its faces tangential along it.
fn is_smooth_edge(state: &State, name: &Name) -> bool {
    matches!(state.locate(name), Some(Located::Edge(e)) if state.world().edge(e).is_smooth())
}

fn syntax(expected: &str) -> TranslationError {
    TranslationError::Syntax(expected.to_string())
}

fn unsupported(what: &str) -> TranslationError {
    TranslationError::Unsupported(what.to_string())
}

fn query_error(expected: &str, query: &Expr) -> TranslationError {
    TranslationError::Query(format!("{expected}: {}", describe(query)))
}

/// A short form of an expression for reports: the function and its kind, without the nested queries.
fn describe(value: &Expr) -> String {
    match value {
        Expr::Name(n) => n.clone(),
        Expr::Bool(b) => b.to_string(),
        Expr::Number(n) => n.to_string(),
        Expr::String(s) => s.clone(),
        Expr::Call(f, args) => match kind_of(args) {
            Some(kind) => format!("{f} {kind}"),
            None => f.clone(),
        },
        _ => "expression".to_string(),
    }
}

/// The propagation of a fillet or chamfer of a program: its system reads the tangential edges from the body before the
/// feature, where the program asks for them at all.
fn program_propagation(propagate: bool) -> Propagation {
    if propagate {
        Propagation::BodyAsGiven
    } else {
        Propagation::None
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use pm_api::{BugFile, BugId};

    use super::*;
    use crate::runner::figures;
    use pm_numerics::{acos, sqrt};

    /// A sink for programs that cause no bug.
    pub(crate) struct NoBugs;

    impl BugSink for NoBugs {
        fn write(&self, _file: BugFile) -> BugId {
            panic!("no bug in these programs")
        }
    }

    /// The program of a feature function with these statements.
    pub(super) fn program(statements: &str) -> String {
        format!("precondition{{}}\n{{\n{statements}\n}}")
    }

    /// The statements of a sketch `F0` on Top: the rectangle 20 × 10 from the origin of the lines `E0` (along x) to
    /// `E3`, and `more`.
    pub(super) fn rectangle(more: &str) -> String {
        format!(
            "var sketch = newSketch(context, id + \"F0\", \
             {{\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])}});\n\
             skLineSegment(sketch, \"E0\", {{\"start\": v(0, 0) * mm, \"end\": v(20, 0) * mm}});\n\
             skLineSegment(sketch, \"E1\", {{\"start\": v(20, 0) * mm, \"end\": v(20, 10) * mm}});\n\
             skLineSegment(sketch, \"E2\", {{\"start\": v(20, 10) * mm, \"end\": v(0, 10) * mm}});\n\
             skLineSegment(sketch, \"E3\", {{\"start\": v(0, 10) * mm, \"end\": v(0, 0) * mm}});\n\
             {more}\n\
             skSolve(sketch);"
        )
    }

    /// An extrude `id` of the regions `entities` by `depth` mm.
    pub(super) fn extrude(id: &str, entities: &str, depth: f64) -> String {
        format!("extrude(context, id + \"{id}\", {{\"entities\" : {entities}, \"depth\" : {depth:?} * mm}});")
    }

    /// The imprint face of the sketch `F0` bounded by the entity `entity` on the side of `sense`.
    fn imprint(entity: &str, sense: f64) -> String {
        format!("qUnion([{}])", imprint_face(entity, sense, ""))
    }

    /// The imprint face query of the sketch `F0` bounded by the entity `entity` on the side of `sense`, its edge
    /// told by the vertices `vertices` (see [`vertex`]).
    fn imprint_face(entity: &str, sense: f64, vertices: &str) -> String {
        let told = if vertices.is_empty() {
            String::new()
        } else {
            format!("\"disambiguationData\" : [TD([{vertices}])], ")
        };
        format!(
            "makeQuery(id + \"F0.imprint\", \"IMPRINT\", FACE, {{\"disambiguationData\" : [TD([[makeQuery(id + \
             \"F0.imprint\", \"IMPRINT\", EDGE, {{{told}\"derivedFrom\" : sQuery(id + \"F0.wireOp\", EDGE, \
             \"{entity}\")}}), {sense:?}]])]}})"
        )
    }

    /// A vertex of an imprint edge with its sense: the intersection of the entities `a` and `b` of the sketch `F0`,
    /// the `order`-th if given.
    fn vertex(a: &str, b: &str, order: Option<usize>, sense: f64) -> String {
        let order = order.map_or(String::new(), |k| format!("\"disambiguationData\" : [OD({k:?}.0)], "));
        format!(
            "[makeQuery(id + \"F0.imprint\", \"INTERSECT\", VERTEX, {{{order}\"derivedFrom\" : [sQuery(id + \
             \"F0.wireOp\", EDGE, \"{a}\"), sQuery(id + \"F0.wireOp\", EDGE, \"{b}\")]}}), {sense:?}]"
        )
    }

    /// The union of queries.
    fn union(queries: &[String]) -> String {
        format!("qUnion([{}])", queries.join(", "))
    }

    /// The translation of `statements` with the sample font of the font crate under every name.
    pub(super) fn translate(statements: &str) -> Result<Translation, TranslationError> {
        let translator = FeatureScriptTranslator {
            fonts: &pm_font::test_support::SampleFonts,
        };
        translator.translate(&program(statements), Arc::new(NoBugs), &mut |_| {})
    }

    /// The volumes of the bodies of the last state of a translation, sorted.
    pub(crate) fn volumes(translation: &Translation) -> Vec<f64> {
        let state = translation.part.current();
        let mut volumes: Vec<f64> = state
            .bodies()
            .iter()
            .map(|&b| figures(state.world().body(b)).expect("measurable").volume)
            .collect();
        volumes.sort_by(f64::total_cmp);
        volumes
    }

    pub(crate) fn assert_volumes(translation: &Translation, expected: &[f64]) {
        let got = volumes(translation);
        assert_eq!(got.len(), expected.len(), "{got:?}");
        for (g, e) in got.iter().zip(expected) {
            assert!((g - e).abs() < 1e-6 * e, "{got:?} instead of {expected:?}");
        }
    }

    pub(super) const ALL_REGIONS: &str = "qUnion([qSketchRegion(id + \"F0\", false)])";

    /// The frame of the construction plane the program makes after [`rectangle`] and an extrude of its regions: a line
    /// `E0` from (0, 0) to (20, 0), `E1` on to (20, 10), and so on, with `F2` the plane of the parameters `plane`.
    fn plane_frame(plane: &str) -> Frame {
        let statements = format!(
            "{}\n{}\ncPlane(context, id + \"F2\", {plane});",
            rectangle(""),
            extrude("F1", ALL_REGIONS, 5.0)
        );
        let translation = translate(&statements).expect("translated");
        assert!(translation.result.is_ok(), "{:?}", translation.result.err());
        let at = translation.part.features().len() - 1;
        let state = translation.part.state_after(at).expect("computed");
        state.planes().last().expect("the plane").frame
    }

    fn assert_plane(frame: &Frame, normal: (f64, f64, f64), point: (f64, f64, f64)) {
        let normal = Vec3::new(normal.0, normal.1, normal.2).normalized().expect("not zero");
        let point = Vec3::new(point.0, point.1, point.2);
        assert!(frame.z().dist(normal) < 1e-9, "the normal of {frame:?}, not {normal:?}");
        assert!(
            (point - frame.origin()).dot(frame.z()).abs() < 1e-9,
            "{point:?} off {frame:?}"
        );
    }

    const TOP: &str = "qCreatedBy(makeId(\"Top.planeOp\"), FACE)";
    const FRONT: &str = "qCreatedBy(makeId(\"Front.planeOp\"), FACE)";
    const ORIGIN: &str = "qCreatedBy(makeId(\"Origin.pointOp\"), VERTEX)";
    const LINE: &str = "sQuery(id + \"F0.wireOp\", EDGE, \"E0\")";
    const OTHER_LINE: &str = "sQuery(id + \"F0.wireOp\", EDGE, \"E2\")";
    const START: &str = "sQuery(id + \"F0.wireOp\", VERTEX, \"E0.start\")";
    const END: &str = "sQuery(id + \"F0.wireOp\", VERTEX, \"E0.end\")";
    const FAR: &str = "sQuery(id + \"F0.wireOp\", VERTEX, \"E1.end\")";

    /// The parameters of a plane of the type `kind` on `entities`, with `more`.
    fn plane_of(kind: &str, entities: &[&str], more: &str) -> String {
        format!(
            "{{\"entities\" : qUnion([{}]), \"cplaneType\" : CPlaneType.{kind}, \"offset\" : 25.4 * mm, \
             \"width\" : 150 * mm, \"height\" : 150 * mm{more}}}",
            entities.join(", ")
        )
    }

    /// A construction plane in a program: its entities, its type, more parameters, its normal and a point on it.
    type PlaneCase<'a> = (&'a [&'a str], &'a str, &'a str, (f64, f64, f64), (f64, f64, f64));

    #[test]
    fn every_type_of_a_construction_plane_gives_its_plane() {
        let cases: [PlaneCase; 12] = [
            (&[TOP], "OFFSET", "", (0.0, 0.0, 1.0), (0.0, 0.0, 25.4)),
            (
                &[TOP],
                "OFFSET",
                ", \"oppositeDirection\" : true",
                (0.0, 0.0, 1.0),
                (0.0, 0.0, -25.4),
            ),
            (&[FRONT, FAR], "PLANE_POINT", "", (0.0, -1.0, 0.0), (0.0, 10.0, 0.0)),
            (&[START, END, FAR], "THREE_POINT", "", (0.0, 0.0, -1.0), (0.0, 0.0, 0.0)),
            (&[END, START, FAR], "THREE_POINT", "", (0.0, 0.0, 1.0), (0.0, 0.0, 0.0)),
            (&[LINE, FAR], "LINE_POINT", "", (1.0, 0.0, 0.0), (20.0, 0.0, 0.0)),
            (&[FAR, LINE], "CURVE_POINT", "", (1.0, 0.0, 0.0), (20.0, 0.0, 0.0)),
            (&[LINE], "MID_PLANE", "", (1.0, 0.0, 0.0), (10.0, 0.0, 0.0)),
            (&[ORIGIN, END], "MID_PLANE", "", (1.0, 0.0, 0.0), (10.0, 0.0, 0.0)),
            (
                &[TOP, FRONT],
                "MID_PLANE",
                ", \"flipAlignment\" : true",
                (0.0, -1.0, 1.0),
                (5.0, 0.0, 0.0),
            ),
            (
                &[LINE],
                "LINE_ANGLE",
                ", \"angle\" : 90 * degree",
                (0.0, 0.0, 1.0),
                (5.0, 0.0, 0.0),
            ),
            (
                &[LINE, OTHER_LINE],
                "LINE_ANGLE",
                ", \"angle\" : 0 * degree",
                (0.0, 0.0, 1.0),
                (5.0, 10.0, 0.0),
            ),
        ];
        for (entities, kind, more, normal, point) in cases {
            let frame = plane_frame(&plane_of(kind, entities, more));
            assert_plane(&frame, normal, point);
        }
    }

    #[test]
    fn a_plane_on_a_vertex_of_a_cap_takes_the_vertex_the_edges_of_its_entities_meet_in() {
        let cap = "makeQuery(id + \"F1.opExtrude\", \"CAP_VERTEX\", VERTEX, {\"disambiguationData\" : \
                   [OSD([sQuery(id + \"F0.wireOp\", EDGE, \"E0\"), sQuery(id + \"F0.wireOp\", EDGE, \"E1\")])], \
                   \"isStart\" : true})";
        let frame = plane_frame(&plane_of("PLANE_POINT", &[TOP, cap], ""));
        assert_plane(&frame, (0.0, 0.0, 1.0), (20.0, 0.0, 0.0));
    }

    #[test]
    fn a_sketch_on_a_construction_plane_extrudes_from_it() {
        let statements = format!(
            "{}\n{}\ncPlane(context, id + \"F2\", {});\n\
             var sketch = newSketch(context, id + \"F3\", {{\"sketchPlane\" : qUnion([qCreatedBy(id + \"F2.planeOp\", \
             FACE)])}});\nskCircle(sketch, \"E4\", {{\"center\": v(5, 5) * mm, \"radius\": 1 * mm}});\nskSolve(sketch);",
            rectangle(""),
            extrude("F1", ALL_REGIONS, 5.0),
            plane_of("OFFSET", &[TOP], ""),
        );
        let translation = translate(&statements).expect("translated");
        assert!(translation.result.is_ok());
        let at = translation.part.features().len() - 1;
        let state = translation.part.state_after(at).expect("computed");
        let frame = state.sketches().last().expect("the sketch").sketch.frame();
        assert_eq!(frame.origin(), Vec3::new(0.0, 0.0, 25.4));
    }

    #[test]
    fn a_construction_plane_of_other_objects_or_parameters_is_unsupported() {
        let run = |plane: &str| {
            translate(&format!(
                "{}\n{}\ncPlane(context, id + \"F2\", {plane});",
                rectangle(""),
                extrude("F1", ALL_REGIONS, 5.0)
            ))
            .err()
        };
        assert!(matches!(
            run(&plane_of("OFFSET", &[TOP, FRONT], "")),
            Some(TranslationError::Unsupported(_))
        ));
        assert!(matches!(
            run(&plane_of("OTHER", &[TOP], "")),
            Some(TranslationError::Unsupported(_))
        ));
        assert!(matches!(
            run(&plane_of("OFFSET", &[TOP], ", \"flipNormal\" : true")),
            Some(TranslationError::Unsupported(_))
        ));
    }

    #[test]
    fn a_rectangle_on_top_extruded_by_its_region_is_a_box() {
        let translation = translate(&format!("{}\n{}", rectangle(""), extrude("F1", ALL_REGIONS, 5.0))).expect("ok");
        assert!(translation.result.is_ok());
        assert_eq!(translation.part.features().len(), 2);
        assert_volumes(&translation, &[1000.0]);
    }

    #[test]
    fn a_line_not_longer_than_the_resolution_is_dropped_and_its_ends_are_one_point() {
        // The rectangle 20 × 10 with its corner (20, 0) split by a line of 1e-9 to (20, 1e-9), where the next side
        // starts: once before that side (the ends become one point), once after it (two points within the
        // resolution, which the sketch joins).
        let side = |id: &str, from: &str, to: &str| {
            format!("skLineSegment(sketch, \"{id}\", {{\"start\": v({from}) * mm, \"end\": v({to}) * mm}});\n")
        };
        let short = side("E5", "20, 0", "20, 0.000000001");
        let rest = [
            side("E1", "20, 0.000000001", "20, 10"),
            side("E2", "20, 10", "0, 10"),
            side("E3", "0, 10", "0, 0"),
        ]
        .concat();
        let first = side("E0", "0, 0", "20, 0");
        for lines in [format!("{first}{short}{rest}"), format!("{first}{rest}{short}")] {
            let sketch = format!(
                "var sketch = newSketch(context, id + \"F0\", \
                 {{\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])}});\n{lines}skSolve(sketch);"
            );
            let translation = translate(&format!("{sketch}\n{}", extrude("F1", ALL_REGIONS, 5.0))).expect("ok");
            assert!(
                translation.result.is_ok(),
                "{:?}",
                translation.result.err().map(|f| f.error)
            );
            assert_volumes(&translation, &[1000.0]);
        }
    }

    #[test]
    fn ends_within_the_minimum_size_of_an_edge_are_one_point_and_close_the_outline() {
        // The side E1 of the rectangle starts `gap` mm right of the end of E0 at (20, 0): within the minimum size of an
        // edge the ends are one point and the rectangle a region, beyond it the outline stays open.
        let block = |gap: f64| {
            let sketch = rectangle("").replace(
                "skLineSegment(sketch, \"E1\", {\"start\": v(20, 0) * mm",
                &format!("skLineSegment(sketch, \"E1\", {{\"start\": v({:?}, 0) * mm", 20.0 + gap),
            );
            translate(&format!("{sketch}\n{}", extrude("F1", ALL_REGIONS, 5.0)))
        };
        for gap in [0.5 * LINEAR_RESOLUTION, 5.0 * LINEAR_RESOLUTION, 0.9 * JOIN_DISTANCE] {
            assert_volumes(&block(gap).expect("closed"), &[1000.0]);
        }
        assert!(
            matches!(block(1.5 * JOIN_DISTANCE), Err(TranslationError::Query(_))),
            "no region"
        );
    }

    #[test]
    fn an_added_tool_that_touches_no_body_becomes_a_body_of_its_own() {
        // The box 20 × 10 × 5 and a sketch on Top with a disc of radius 2 inside the rectangle and, if `inside`, one
        // far from it, added with a depth of 5: the disc inside lies in the box, the one outside stays apart.
        let disc = std::f64::consts::PI * 4.0 * 5.0;
        for (inside, expected) in [(true, vec![disc, 1000.0]), (false, vec![disc, 1000.0])] {
            let near = if inside {
                "skCircle(sketch, \"E5\", {\"center\": v(10, 5) * mm, \"radius\": 2 * mm});\n"
            } else {
                ""
            };
            let program = format!(
                "{}\n{}\nvar sketch = newSketch(context, id + \"F2\", \
                 {{\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])}});\n{near}\
                 skCircle(sketch, \"E4\", {{\"center\": v(50, 5) * mm, \"radius\": 2 * mm}});\nskSolve(sketch);\n\
                 extrude(context, id + \"F3\", {{\"entities\" : qUnion([qSketchRegion(id + \"F2\", false)]), \
                 \"depth\" : 5 * mm, \"operationType\" : NewBodyOperationType.ADD}});",
                rectangle(""),
                extrude("F1", ALL_REGIONS, 5.0)
            );
            let translation = translate(&program).expect("ok");
            assert!(
                translation.result.is_ok(),
                "{:?}",
                translation.result.err().map(|f| f.error)
            );
            assert_volumes(&translation, &expected);
            // The disc inside is added by the extrude of the program, the one apart by a second one.
            assert_eq!(translation.part.features().len(), if inside { 5 } else { 4 });
        }
    }

    #[test]
    fn regions_of_two_sketches_are_extruded_one_sketch_after_the_other() {
        // The rectangle 20 × 10 and, in a second sketch on Top, a disc of radius 2 about its corner (20, 10).
        let disc = "var sketch = newSketch(context, id + \"F2\", \
                    {\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])});\n\
                    skCircle(sketch, \"E4\", {\"center\": v(20, 10) * mm, \"radius\": 2 * mm});\nskSolve(sketch);";
        let both = "qUnion([qSketchRegion(id + \"F0\", false), qSketchRegion(id + \"F2\", false)])";
        let area = std::f64::consts::PI * 4.0;
        // New: two bodies, apart although they overlap, as CADFS keeps them.
        let new = translate(&format!("{}\n{disc}\n{}", rectangle(""), extrude("F3", both, 5.0))).expect("ok");
        assert!(new.result.is_ok(), "{:?}", new.result.err().map(|f| f.error));
        assert_volumes(&new, &[area * 5.0, 1000.0]);
        assert_eq!(new.part.features().len(), 4, "two sketches and an extrude of each");
        // Added to a slab below: the box, the disc and the slab are one body; a quarter of the disc lies in the box.
        let slab = format!(
            "var sketch = newSketch(context, id + \"F4\", \
             {{\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])}});\n\
             skCircle(sketch, \"E5\", {{\"center\": v(10, 5) * mm, \"radius\": 30 * mm}});\nskSolve(sketch);\n{}",
            extrude("F5", "qUnion([qSketchRegion(id + \"F4\", false)])", -1.0)
        );
        let add = format!(
            "{}\n{disc}\n{slab}\nextrude(context, id + \"F3\", {{\"entities\" : {both}, \"depth\" : 5 * mm, \
             \"operationType\" : NewBodyOperationType.ADD}});",
            rectangle("")
        );
        let added = translate(&add).expect("ok");
        assert!(added.result.is_ok(), "{:?}", added.result.err().map(|f| f.error));
        let slab_volume = std::f64::consts::PI * 900.0;
        assert_volumes(&added, &[slab_volume + 1000.0 + area * 5.0 * 0.75]);
    }

    #[test]
    fn two_directions_of_which_the_first_has_no_depth_extrude_to_the_second_side() {
        let program = format!(
            "{}\nextrude(context, id + \"F1\", {{\"entities\" : {ALL_REGIONS}, \"depth\" : 0 * mm, \
             \"hasSecondDirection\" : true, \"secondDirectionOppositeDirection\" : true, \
             \"secondDirectionDepth\" : 5 * mm}});",
            rectangle("")
        );
        let translation = translate(&program).expect("ok");
        assert!(
            translation.result.is_ok(),
            "{:?}",
            translation.result.err().map(|f| f.error)
        );
        assert_volumes(&translation, &[1000.0]);
        let state = translation.part.current();
        let body = state.world().body(state.bodies()[0]);
        let centroid = figures(body).expect("measurable").centroid;
        assert!(
            (centroid[2] + 2.5).abs() < 1e-9,
            "below Top, against its normal: {centroid:?}"
        );
        // An empty sketch adds no region; with nothing else the extrude has none.
        let empty = "var sketch = newSketch(context, id + \"F2\", \
                     {\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])});\nskSolve(sketch);";
        let both = "qUnion([qSketchRegion(id + \"F2\", true), qSketchRegion(id + \"F0\", false)])";
        let with_empty = translate(&format!("{}\n{empty}\n{}", rectangle(""), extrude("F3", both, 5.0))).expect("ok");
        assert_volumes(&with_empty, &[1000.0]);
        let only_empty = "qUnion([qSketchRegion(id + \"F2\", true)])";
        let none = translate(&format!(
            "{}\n{empty}\n{}",
            rectangle(""),
            extrude("F3", only_empty, 5.0)
        ));
        assert!(matches!(none.err(), Some(TranslationError::Query(_))));
    }

    /// The box 20 × 10 × 5 and the disc of radius 2 at (5, 5) on Top, removed by the parameters `bounds` of the
    /// extrude besides its regions.
    fn disc_removed(bounds: &str) -> String {
        format!(
            "{}\n{}\nvar sketch = newSketch(context, id + \"F2\", \
             {{\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])}});\n\
             skCircle(sketch, \"E4\", {{\"center\": v(5, 5) * mm, \"radius\": 2 * mm}});\nskSolve(sketch);\n\
             extrude(context, id + \"F3\", {{\"entities\" : qUnion([qSketchRegion(id + \"F2\", false)]), \
             \"operationType\" : NewBodyOperationType.REMOVE, {bounds}}});",
            rectangle(""),
            extrude("F1", ALL_REGIONS, 5.0)
        )
    }

    #[test]
    fn a_bound_through_all_goes_through_the_part_whatever_depth_the_program_writes() {
        let hole = 1000.0 - std::f64::consts::PI * 4.0 * 5.0;
        // Along the normal of Top through the box, against it (where the box lies in the plane of the sketch), on both
        // sides, symmetric, and with a second blind direction; the depth acts in none of them.
        let cases = [
            (
                "\"endBound\" : BoundingType.THROUGH_ALL, \"depth\" : -1 * mm",
                Some(hole),
            ),
            (
                "\"endBound\" : BoundingType.THROUGH_ALL, \"depth\" : 25 * mm, \"oppositeDirection\" : true",
                None,
            ),
            (
                "\"endBound\" : BoundingType.THROUGH_ALL, \"depth\" : 0 * mm, \"hasSecondDirection\" : true, \
                 \"secondDirectionBound\" : BoundingType.THROUGH_ALL, \"secondDirectionDepth\" : 0 * mm",
                Some(hole),
            ),
            (
                "\"endBound\" : BoundingType.THROUGH_ALL, \"depth\" : 25 * mm, \"symmetric\" : true",
                Some(hole),
            ),
            (
                "\"endBound\" : BoundingType.BLIND, \"depth\" : 1 * mm, \"oppositeDirection\" : true, \
                 \"hasSecondDirection\" : true, \"secondDirectionBound\" : BoundingType.THROUGH_ALL, \
                 \"secondDirectionOppositeDirection\" : false, \"secondDirectionDepth\" : 25 * mm",
                Some(hole),
            ),
        ];
        for (bounds, expected) in cases {
            let translation = translate(&disc_removed(bounds)).expect("ok");
            match expected {
                Some(volume) => {
                    assert!(
                        translation.result.is_ok(),
                        "{bounds}: {:?}",
                        translation.result.err().map(|f| f.error)
                    );
                    assert_volumes(&translation, &[volume]);
                }
                None => assert!(
                    matches!(
                        translation.result,
                        Err(FeatureFailure {
                            error: FeatureError::Parameter(ParameterError::BodiesBehindSketch { .. }),
                            ..
                        })
                    ),
                    "{bounds}: {:?}",
                    translation.result.err().map(|f| f.error)
                ),
            }
        }
    }

    #[test]
    fn bounds_up_to_an_object_end_at_it_whatever_depth_the_program_writes() {
        // The disc on Top, the plane of the bottom of the box, cut upwards: up to next it leaves the box at its top,
        // up to the top face, up to the box and up to a vertex of its top it ends there too; each a hole through the
        // box. The entities of the other bounds beside them act in none.
        let hole = 1000.0 - std::f64::consts::PI * 4.0 * 5.0;
        let top = extrude_query("CAP_FACE", "FACE", &["E0", "E1", "E2", "E3"], ", \"isStart\" : false");
        let corner = extrude_query("CAP_VERTEX", "VERTEX", &["E0", "E1"], ", \"isStart\" : false");
        let body = extrude_query("SWEPT_BODY", "BODY", &["E0", "E1", "E2", "E3"], "");
        let cases = [
            "\"endBound\" : BoundingType.UP_TO_NEXT, \"depth\" : -3 * mm".to_string(),
            format!(
                "\"endBound\" : BoundingType.UP_TO_NEXT, \"depth\" : 1 * mm, \"endBoundEntityFace\" : qUnion([{top}])"
            ),
            format!(
                "\"endBound\" : BoundingType.UP_TO_SURFACE, \"depth\" : 1 * mm, \"endBoundEntityFace\" : qUnion([{top}])"
            ),
            format!(
                "\"endBound\" : BoundingType.UP_TO_BODY, \"depth\" : 1 * mm, \"endBoundEntityBody\" : qUnion([{body}]), \
                 \"endBoundEntityFace\" : qUnion([{top}])"
            ),
            format!(
                "\"endBound\" : BoundingType.UP_TO_VERTEX, \"depth\" : 1 * mm, \"endBoundEntityVertex\" : qUnion([{corner}])"
            ),
        ];
        for bounds in cases {
            let translation = translate(&disc_removed(&bounds)).expect("ok");
            assert!(
                translation.result.is_ok(),
                "{bounds}: {:?}",
                translation.result.err().map(|f| f.error)
            );
            assert_volumes(&translation, &[hole]);
        }
        // Up to the top from the plane of the bottom on both sides: up and 2 down, which cuts nothing more.
        let two = format!(
            "\"endBound\" : BoundingType.UP_TO_SURFACE, \"depth\" : 1 * mm, \"endBoundEntityFace\" : qUnion([{top}]), \
             \"hasSecondDirection\" : true, \"secondDirectionBound\" : SecondDirectionBoundingType.BLIND, \
             \"secondDirectionDepth\" : 2 * mm"
        );
        let translation = translate(&disc_removed(&two)).expect("ok");
        assert!(
            translation.result.is_ok(),
            "{:?}",
            translation.result.err().map(|f| f.error)
        );
        assert_volumes(&translation, &[hole]);

        // Without its entity the bound is malformed; a symmetric bound up to an object the kernel does not have.
        let missing = disc_removed("\"endBound\" : BoundingType.UP_TO_SURFACE, \"depth\" : 1 * mm");
        assert!(matches!(translate(&missing).err(), Some(TranslationError::Syntax(_))));
        let symmetric =
            disc_removed("\"endBound\" : BoundingType.UP_TO_NEXT, \"depth\" : 1 * mm, \"symmetric\" : true");
        assert_eq!(
            translate(&symmetric).err(),
            Some(TranslationError::Unsupported(
                "extrude symmetric up to an object".to_string()
            ))
        );
    }

    #[test]
    fn the_second_direction_lies_opposite_to_the_first_where_their_flags_against_the_normal_differ() {
        let hole = 1000.0 - std::f64::consts::PI * 4.0 * 5.0;
        let bounds = |first_against: bool, second_against: bool| {
            format!(
                "\"endBound\" : BoundingType.THROUGH_ALL, \"depth\" : 25 * mm, \"oppositeDirection\" : \
                 {first_against}, \"hasSecondDirection\" : true, \"secondDirectionBound\" : \
                 BoundingType.THROUGH_ALL, \"secondDirectionOppositeDirection\" : {second_against}, \
                 \"secondDirectionDepth\" : 25 * mm"
            )
        };
        for (first_against, second_against) in [(false, true), (true, false)] {
            let translation = translate(&disc_removed(&bounds(first_against, second_against))).expect("ok");
            assert!(
                translation.result.is_ok(),
                "{first_against} {second_against}: {:?}",
                translation.result.err().map(|f| f.error)
            );
            assert_volumes(&translation, &[hole]);
        }
        for (first_against, second_against) in [(false, false), (true, true)] {
            assert_eq!(
                translate(&disc_removed(&bounds(first_against, second_against))).err(),
                Some(unsupported(
                    "extrude second direction up to an object on the side of the first"
                )),
                "{first_against} {second_against}"
            );
        }
    }

    #[test]
    fn a_draft_tapers_the_side_outward_and_its_pull_direction_or_a_negative_angle_turns_it_inward() {
        // The rectangle 20 × 10 extruded 5 with a draft of 10°: each side moves by s·tan 10° at the height s, the
        // area (20 + 2ks)(10 + 2ks) over the height, 1000 + 30·k·25 + 4/3·k²·125.
        let program = |extra: &str| {
            format!(
                "{}\nextrude(context, id + \"F1\", {{\"entities\" : {ALL_REGIONS}, \"depth\" : 5 * mm{extra}}});",
                rectangle("")
            )
        };
        let k = pm_numerics::tan(10.0_f64.to_radians());
        let volume = |k: f64| 1000.0 + 30.0 * k * 25.0 + 4.0 / 3.0 * k * k * 125.0;
        let cases = [
            (", \"hasDraft\" : true, \"draftAngle\" : 10 * degree", volume(k), true),
            (
                ", \"hasDraft\" : true, \"draftAngle\" : 10 * degree, \"draftPullDirection\" : true",
                volume(-k),
                false,
            ),
            (
                ", \"hasDraft\" : true, \"draftAngle\" : -10 * degree",
                volume(-k),
                false,
            ),
        ];
        for (extra, expected, outward) in cases {
            let translation = translate(&program(extra)).expect("ok");
            assert!(
                translation.result.is_ok(),
                "{extra}: {:?}",
                translation.result.err().map(|f| f.error)
            );
            assert_volumes(&translation, &[expected]);
            let Some(Feature::Extrude(extrude)) = translation.part.features().last() else {
                panic!("the extrude")
            };
            assert_eq!(extrude.draft().map(|d| d.outward), Some(outward), "{extra}");
        }
        // An angle of 0 is no draft, and the draft of a second direction acts only with one.
        for extra in [
            ", \"hasDraft\" : true, \"draftAngle\" : 0 * degree",
            ", \"hasSecondDirectionDraft\" : true, \"secondDirectionDraftAngle\" : 3 * degree",
        ] {
            let translation = translate(&program(extra)).expect("ok");
            assert_volumes(&translation, &[1000.0]);
        }
        // Beside a second direction on the side of the first the drafts would turn about another plane; a surface has
        // none.
        let beside = ", \"hasDraft\" : true, \"draftAngle\" : 10 * degree, \"hasSecondDirection\" : true, \
                      \"secondDirectionOppositeDirection\" : false, \"secondDirectionDepth\" : 2 * mm";
        assert_eq!(
            translate(&program(beside)).err(),
            Some(unsupported(
                "extrude draft beside a second direction on the side of the first"
            ))
        );
        let surface = ", \"hasDraft\" : true, \"draftAngle\" : 10 * degree, \"bodyType\" : ToolBodyType.SURFACE";
        assert_eq!(
            translate(&program(surface)).err(),
            Some(unsupported("extrude draft of a surface"))
        );
    }

    #[test]
    fn a_second_direction_on_the_side_of_the_first_starts_the_tool_at_its_depth() {
        // The rectangle 20 × 10 extruded 5 with a second direction of 2 on the same side: the region from 2 to 5.
        let program = |first: &str, second: &str| {
            format!(
                "{}\nextrude(context, id + \"F1\", {{\"entities\" : {ALL_REGIONS}, \"depth\" : {first} * mm, \
                 \"hasSecondDirection\" : true, \"secondDirectionOppositeDirection\" : false, \
                 \"secondDirectionDepth\" : {second} * mm}});",
                rectangle("")
            )
        };
        let translation = translate(&program("5", "2")).expect("ok");
        assert!(
            translation.result.is_ok(),
            "{:?}",
            translation.result.err().map(|f| f.error)
        );
        assert_volumes(&translation, &[600.0]);
        let Some(Feature::Extrude(extrude)) = translation.part.features().last() else {
            panic!("the extrude")
        };
        assert_eq!(extrude.start(), ExtrudeStart::Offset(2.0));
        assert_eq!(extrude.extent(), &ExtrudeExtent::OneSide(EndCondition::Blind(3.0)));
        // A depth of 0 on the side of the first is no second side; one that reaches as far or farther is not built.
        let translation = translate(&program("5", "0")).expect("ok");
        assert_volumes(&translation, &[1000.0]);
        for second in ["5", "7"] {
            assert_eq!(
                translate(&program("5", second)).err(),
                Some(unsupported("extrude second direction beyond the first on its side")),
                "{second}"
            );
        }

        // A disc removed through all from 2 above the bottom of the box 5 high, on the side of the first: the
        // disc of radius 2 leaves the box beneath it 2 high.
        let from_two = "\"endBound\" : BoundingType.THROUGH_ALL, \"depth\" : 25 * mm, \"hasSecondDirection\" : true, \
                        \"secondDirectionBound\" : SecondDirectionBoundingType.BLIND, \
                        \"secondDirectionOppositeDirection\" : false, \"secondDirectionDepth\" : 2 * mm";
        let translation = translate(&disc_removed(from_two)).expect("ok");
        assert!(
            translation.result.is_ok(),
            "{:?}",
            translation.result.err().map(|f| f.error)
        );
        assert_volumes(&translation, &[1000.0 - std::f64::consts::PI * 4.0 * 3.0]);
    }

    #[test]
    fn a_removal_that_misses_every_body_is_suppressed() {
        // The box 20 × 10 × 5 and a disc far from it removed: the box stays as it is, the extrude does nothing.
        let program = format!(
            "{}\n{}\nvar sketch = newSketch(context, id + \"F2\", \
             {{\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])}});\n\
             skCircle(sketch, \"E4\", {{\"center\": v(50, 5) * mm, \"radius\": 2 * mm}});\nskSolve(sketch);\n\
             extrude(context, id + \"F3\", {{\"entities\" : qUnion([qSketchRegion(id + \"F2\", false)]), \
             \"depth\" : 5 * mm, \"operationType\" : NewBodyOperationType.REMOVE}});",
            rectangle(""),
            extrude("F1", ALL_REGIONS, 5.0)
        );
        let translation = translate(&program).expect("ok");
        assert!(
            translation.result.is_ok(),
            "{:?}",
            translation.result.err().map(|f| f.error)
        );
        assert_volumes(&translation, &[1000.0]);
        let features = translation.part.features();
        assert_eq!(features.len(), 4);
        assert!(features[3].is_suppressed());
    }

    #[test]
    fn a_hole_is_left_out_with_the_filter_of_inner_loops() {
        let ring = rectangle("skCircle(sketch, \"E4\", {\"center\": v(10, 5) * mm, \"radius\": 2 * mm});");
        let disk = std::f64::consts::PI * 4.0;
        let both = translate(&format!("{ring}\n{}", extrude("F1", ALL_REGIONS, 1.0))).expect("ok");
        // The disk and the face around it touch: one extrude of both is one body.
        assert_volumes(&both, &[200.0]);
        let outer = "qUnion([qSketchRegion(id + \"F0\", true)])";
        let filtered = translate(&format!("{ring}\n{}", extrude("F1", outer, 1.0))).expect("ok");
        assert_volumes(&filtered, &[200.0 - disk]);
        // The disk lies in the hole of the face around it, not the other way round, and no region in its own hole.
        let state = both.part.current();
        let regions = &state
            .sketch(&both.part.features()[0].name().clone())
            .expect("the sketch")
            .regions;
        let (face, hole): (Vec<&Region>, Vec<&Region>) = regions.iter().partition(|r| r.loops.len() == 2);
        assert!(hole[0].lies_in_hole_of(face[0]));
        assert!(!face[0].lies_in_hole_of(hole[0]));
        assert!(!face[0].lies_in_hole_of(face[0]) && !hole[0].lies_in_hole_of(hole[0]));
    }

    #[test]
    fn the_filter_of_inner_loops_leaves_out_a_circle_inside_the_sketch_also_where_a_line_halves_it() {
        // A circle inside the rectangle, halved by a line across both: each half disc touches the half of the
        // rectangle beside it, so neither lies in a hole, but the circle lies inside the area of the sketch.
        let halved = rectangle(
            "skCircle(sketch, \"E4\", {\"center\": v(10, 5) * mm, \"radius\": 2 * mm});\n\
             skLineSegment(sketch, \"E5\", {\"start\": v(0, 5) * mm, \"end\": v(20, 5) * mm});",
        );
        let disk = std::f64::consts::PI * 4.0;
        let outer = "qUnion([qSketchRegion(id + \"F0\", true)])";
        let filtered = translate(&format!("{halved}\n{}", extrude("F1", outer, 1.0))).expect("ok");
        assert_volumes(&filtered, &[200.0 - disk]);
        // A circle that reaches beyond the rectangle bounds the area of the sketch: its regions stay.
        let beyond = rectangle("skCircle(sketch, \"E4\", {\"center\": v(20, 5) * mm, \"radius\": 2 * mm});");
        let kept = translate(&format!("{beyond}\n{}", extrude("F1", outer, 1.0))).expect("ok");
        assert_volumes(&kept, &[200.0 + disk / 2.0]);
    }

    /// A line of a program: its id, start and end.
    type ProgramLine = (&'static str, (f64, f64), (f64, f64));

    /// The lines `lines` as statements of a sketch.
    fn lines(lines: &[ProgramLine]) -> String {
        lines
            .iter()
            .map(|(id, (x0, y0), (x1, y1))| {
                format!(
                    "skLineSegment(sketch, \"{id}\", {{\"start\": v({x0:?}, {y0:?}) * mm, \"end\": v({x1:?}, {y1:?}) * \
                     mm}});\n"
                )
            })
            .collect()
    }

    #[test]
    fn the_filter_of_inner_loops_leaves_out_a_chain_of_lines_inside_the_sketch() {
        // The square from (5, 2) to (15, 8) inside the rectangle, its vertical sides split at y = 5 where the lines
        // E8 and E9 join them to the sides of the rectangle: the square touches both halves of the frame, so it lies
        // in no hole, but its sides close a chain inside the area of the sketch.
        let square = [
            ("E5", (15.0, 2.0), (15.0, 5.0)),
            ("E6", (15.0, 5.0), (15.0, 8.0)),
            ("E7", (15.0, 8.0), (5.0, 8.0)),
            ("E10", (5.0, 8.0), (5.0, 5.0)),
            ("E11", (5.0, 5.0), (5.0, 2.0)),
            ("E8", (0.0, 5.0), (5.0, 5.0)),
            ("E9", (15.0, 5.0), (20.0, 5.0)),
        ];
        let bottom = ("E4", (5.0, 2.0), (15.0, 2.0));
        let outer = "qUnion([qSketchRegion(id + \"F0\", true)])";
        let frame = rectangle(&lines(&[&[bottom], &square[..]].concat()));
        let filtered = translate(&format!("{frame}\n{}", extrude("F1", outer, 1.0))).expect("ok");
        assert_volumes(&filtered, &[140.0]);
        // The bottom of the square lies on the longer line E12 drawn before it, which names the edge they share: the
        // chain still closes, through the line lying on E12.
        let longer = ("E12", (3.0, 2.0), (17.0, 2.0));
        let covered = rectangle(&lines(&[&[longer, bottom], &square[..]].concat()));
        let filtered = translate(&format!("{covered}\n{}", extrude("F1", outer, 1.0))).expect("ok");
        assert_volumes(&filtered, &[140.0]);
        // Lines across the rectangle surround the cell between them, which touches the outline of the sketch neither
        // with an edge nor with a corner: it is left out, although no chain closes at the ends of the lines. The cells
        // around it touch the outline and stay.
        let grid = rectangle(&lines(&[
            ("E4", (5.0, 0.0), (5.0, 10.0)),
            ("E5", (15.0, 0.0), (15.0, 10.0)),
            ("E6", (0.0, 2.0), (20.0, 2.0)),
            ("E7", (0.0, 8.0), (20.0, 8.0)),
        ]));
        let filtered = translate(&format!("{grid}\n{}", extrude("F1", outer, 1.0))).expect("ok");
        assert_volumes(&filtered, &[140.0]);
        // The triangle that E4 cuts off below the crossing of E5 and E6, whose ends join no chain around it (E7 and E8
        // carry the path of E5 and E6 to the sides of the rectangle): its corners are crossings inside the area, and
        // it is left out. Its base runs on y = 2 from x = 6 + 5/7 to 14 − 5/7, its apex lies at y = 6.6.
        let triangle = rectangle(&lines(&[
            ("E4", (5.0, 2.0), (15.0, 2.0)),
            ("E5", (6.0, 1.0), (11.0, 8.0)),
            ("E6", (14.0, 1.0), (9.0, 8.0)),
            ("E7", (0.0, 5.0), (6.0, 1.0)),
            ("E8", (14.0, 1.0), (20.0, 5.0)),
        ]));
        let filtered = translate(&format!("{triangle}\n{}", extrude("F1", outer, 1.0))).expect("ok");
        assert_volumes(&filtered, &[200.0 - 0.5 * (46.0 / 7.0) * 4.6]);
    }

    #[test]
    fn an_imprint_face_is_the_region_on_the_side_of_its_entity() {
        let inside = translate(&format!(
            "{}\n{}",
            rectangle(""),
            extrude("F1", &imprint("E0", 1.0), 2.0)
        ))
        .expect("ok");
        assert_volumes(&inside, &[400.0]);
        // Right of E0, which runs along x, lies no region of the sketch: the query names nothing, and the extrude
        // has no region.
        let outside = translate(&format!(
            "{}\n{}",
            rectangle(""),
            extrude("F1", &imprint("E0", -1.0), 2.0)
        ));
        assert!(
            matches!(outside, Err(TranslationError::Query(_))),
            "{:?}",
            outside.err()
        );
        // An entity outside every region is beside no face either.
        let open = rectangle("skLineSegment(sketch, \"E4\", {\"start\": v(30, 0) * mm, \"end\": v(40, 0) * mm});");
        let dangling = translate(&format!("{open}\n{}", extrude("F1", &imprint("E4", 1.0), 2.0)));
        assert!(
            matches!(dangling, Err(TranslationError::Query(_))),
            "{:?}",
            dangling.err()
        );
    }

    #[test]
    fn a_bridge_inside_a_region_is_no_edge_of_it() {
        // The line E4 from the middle of the rectangle to its right side bounds no area: it is no edge of the face of
        // the rectangle, and a query of either side names no face; beside E0 the rectangle stays the face.
        let bridged = rectangle("skLineSegment(sketch, \"E4\", {\"start\": v(10, 5) * mm, \"end\": v(20, 5) * mm});");
        for sense in [1.0, -1.0] {
            let named = translate(&format!("{bridged}\n{}", extrude("F1", &imprint("E4", sense), 2.0)));
            assert!(matches!(named, Err(TranslationError::Query(_))), "{:?}", named.err());
        }
        let both = union(&[imprint_face("E4", 1.0, ""), imprint_face("E0", 1.0, "")]);
        let translated = translate(&format!("{bridged}\n{}", extrude("F1", &both, 2.0))).expect("ok");
        assert_volumes(&translated, &[400.0]);
    }

    #[test]
    fn construction_geometry_is_no_imprint_edge() {
        // E4 halves the rectangle as construction geometry: it bounds no face, and a query of it names none.
        let halved = rectangle(
            "skLineSegment(sketch, \"E4\", {\"start\": v(5, 0) * mm, \"end\": v(5, 10) * mm, \"construction\": true});",
        );
        let named = union(&[imprint_face("E4", 1.0, ""), imprint_face("E0", 1.0, "")]);
        let translated = translate(&format!("{halved}\n{}", extrude("F1", &named, 2.0))).expect("ok");
        assert_volumes(&translated, &[400.0]);
        let alone = translate(&format!("{halved}\n{}", extrude("F1", &imprint("E4", 1.0), 2.0)));
        assert!(matches!(alone, Err(TranslationError::Query(_))), "{:?}", alone.err());
    }

    /// The statements of a sketch `F1` on the imprint face of `F0` left of `E0`, the rectangle of [`rectangle`], with
    /// the rectangle 16 × 6 inside it from (2, 2) of the lines `E10` (along x) to `E13`.
    fn on_the_imprint_face() -> String {
        format!(
            "{}\nvar sketch = newSketch(context, id + \"F1\", {{\"sketchPlane\" : {}}});\n\
             skLineSegment(sketch, \"E10\", {{\"start\": v(2, 2) * mm, \"end\": v(18, 2) * mm}});\n\
             skLineSegment(sketch, \"E11\", {{\"start\": v(18, 2) * mm, \"end\": v(18, 8) * mm}});\n\
             skLineSegment(sketch, \"E12\", {{\"start\": v(18, 8) * mm, \"end\": v(2, 8) * mm}});\n\
             skLineSegment(sketch, \"E13\", {{\"start\": v(2, 8) * mm, \"end\": v(2, 2) * mm}});\n\
             skSolve(sketch);",
            rectangle(""),
            imprint("E0", 1.0)
        )
    }

    /// The imprint face query of the sketch `F1` bounded by the imprint edge `edge` on the side of `sense`.
    fn imprint_of_f1(edge: &str, sense: f64) -> String {
        format!(
            "qUnion([makeQuery(id + \"F1.imprint\", \"IMPRINT\", FACE, {{\"disambiguationData\" : [TD([[makeQuery(id + \
             \"F1.imprint\", \"IMPRINT\", EDGE, {{\"derivedFrom\" : {edge}}}), {sense:?}]])]}})])"
        )
    }

    #[test]
    fn a_sketch_on_an_imprint_face_of_another_imprints_the_edges_of_that_face() {
        // Right of E10, between the inner rectangle and the edges of the face of F0, lies the ring of 200 − 96.
        let entity = "sQuery(id + \"F1.wireOp\", EDGE, \"E10\")";
        let ring = translate(&format!(
            "{}\n{}",
            on_the_imprint_face(),
            extrude("F2", &imprint_of_f1(entity, -1.0), 2.0)
        ))
        .expect("ok");
        assert_volumes(&ring, &[208.0]);
        // The same ring by the imprint edge of F0 it lies beside, which F1 has as an edge of its face.
        let edge = "makeQuery(id + \"F0.imprint\", \"IMPRINT\", EDGE, {\"derivedFrom\" : sQuery(id + \"F0.wireOp\", \
                    EDGE, \"E0\")})";
        let by_edge = translate(&format!(
            "{}\n{}",
            on_the_imprint_face(),
            extrude("F2", &imprint_of_f1(edge, 1.0), 2.0)
        ))
        .expect("ok");
        assert_volumes(&by_edge, &[208.0]);
        // Beyond the edge of the face lies no face.
        let beyond = translate(&format!(
            "{}\n{}",
            on_the_imprint_face(),
            extrude("F2", &imprint_of_f1(edge, -1.0), 2.0)
        ));
        assert!(matches!(beyond, Err(TranslationError::Query(_))), "{:?}", beyond.err());
    }

    #[test]
    fn the_faces_swept_from_the_imprinted_edge_of_another_sketch_are_named_by_its_entity() {
        // The ring of F1 extruded by 2, its cap named by E0 of F0, whose projection bounds the ring: a sketch on that
        // cap with a disc of radius 0.5 in the ring, extruded by 1 into a body of its own.
        let entity = "sQuery(id + \"F1.wireOp\", EDGE, \"E10\")";
        let statements = format!(
            "{}\n{}\nvar sketch = newSketch(context, id + \"F3\", {{\"sketchPlane\" : qUnion([makeQuery(id + \
             \"F2.opExtrude\", \"CAP_FACE\", FACE, {{\"disambiguationData\" : [OSD([sQuery(id + \"F0.wireOp\", EDGE, \
             \"E0\")])], \"isStart\" : false}})])}});\n\
             skCircle(sketch, \"E20\", {{\"center\": v(1, 1) * mm, \"radius\": 0.5 * mm}});\n\
             skSolve(sketch);\n{}",
            on_the_imprint_face(),
            extrude("F2", &imprint_of_f1(entity, -1.0), 2.0),
            extrude("F4", "qUnion([qSketchRegion(id + \"F3\", false)])", 1.0)
        );
        let translated = translate(&statements).expect("ok");
        let disc = std::f64::consts::PI * 0.25;
        assert_volumes(&translated, &[disc, 208.0]);
    }

    /// The rectangle 20 × 10 divided by the line `E4` at x = 5 into a left part of 50 and a right one of 150.
    fn divided() -> String {
        rectangle("skLineSegment(sketch, \"E4\", {\"start\": v(5, 0) * mm, \"end\": v(5, 10) * mm});")
    }

    #[test]
    fn a_vertex_of_an_imprint_edge_tells_the_piece_of_the_entity_by_its_end() {
        // E0 runs along x: the piece ending at E4 is the left one, the piece starting there the right one.
        let at_end = imprint_face("E0", 1.0, &vertex("E0", "E4", None, 1.0));
        let left = translate(&format!("{}\n{}", divided(), extrude("F1", &union(&[at_end]), 2.0))).expect("ok");
        assert_volumes(&left, &[100.0]);
        let at_start = imprint_face("E0", 1.0, &vertex("E0", "E4", None, -1.0));
        let right = translate(&format!("{}\n{}", divided(), extrude("F1", &union(&[at_start]), 2.0))).expect("ok");
        assert_volumes(&right, &[300.0]);
        // Without a vertex, E0 bounds both parts, and the query names both.
        let both = translate(&format!("{}\n{}", divided(), extrude("F1", &imprint("E0", 1.0), 2.0))).expect("ok");
        assert_volumes(&both, &[400.0]);
    }

    #[test]
    fn an_imprint_query_of_what_the_sketch_does_not_have_names_nothing() {
        let left = imprint_face("E0", 1.0, &vertex("E0", "E4", None, 1.0));
        // No region right of E0; no entity E9; no intersection of E0 with the line E5 above it; no sketch F7 yet.
        let apart = "skLineSegment(sketch, \"E5\", {\"start\": v(0, 20) * mm, \"end\": v(20, 20) * mm});";
        let sketch = divided().replace("skSolve(sketch);", &format!("{apart}\nskSolve(sketch);"));
        for stale in [
            imprint_face("E0", -1.0, ""),
            imprint_face("E9", 1.0, ""),
            imprint_face("E0", 1.0, &vertex("E0", "E5", Some(0), 1.0)),
            "qSketchRegion(id + \"F7\", false)".to_string(),
        ] {
            let program = format!(
                "{sketch}\n{}",
                extrude("F1", &union(&[left.clone(), stale.clone()]), 2.0)
            );
            let translation = translate(&program).unwrap_or_else(|e| panic!("{stale}: {e:?}"));
            assert_volumes(&translation, &[100.0]);
        }
    }

    #[test]
    fn a_vertex_the_sketch_does_not_have_leaves_the_one_region_its_edge_bounds() {
        let apart = "skLineSegment(sketch, \"E5\", {\"start\": v(0, 20) * mm, \"end\": v(20, 20) * mm});";
        // The whole rectangle is the one region left of E0; E0 and E5 do not meet.
        let face = imprint_face("E0", 1.0, &vertex("E0", "E5", None, 1.0));
        let program = format!("{}\n{}", rectangle(apart), extrude("F1", &union(&[face]), 2.0));
        assert_volumes(&translate(&program).expect("the query names the rectangle"), &[400.0]);
    }

    #[test]
    fn what_a_chain_encloses_with_a_corner_on_the_outer_boundary_is_no_hole() {
        // A diamond through the middles of the sides of the rectangle, a chain of lines between regions: the triangles
        // around it meet only at its corners on the outline, and the filter of inner loops keeps it.
        let diamond = rectangle(
            "skLineSegment(sketch, \"E4\", {\"start\": v(10, 0) * mm, \"end\": v(20, 5) * mm});\n\
             skLineSegment(sketch, \"E5\", {\"start\": v(20, 5) * mm, \"end\": v(10, 10) * mm});\n\
             skLineSegment(sketch, \"E6\", {\"start\": v(10, 10) * mm, \"end\": v(0, 5) * mm});\n\
             skLineSegment(sketch, \"E7\", {\"start\": v(0, 5) * mm, \"end\": v(10, 0) * mm});",
        );
        let all = "qUnion([qSketchRegion(id + \"F0\", true)])";
        let translation = translate(&format!("{diamond}\n{}", extrude("F1", all, 1.0))).expect("translated");
        assert_volumes(&translation, &[200.0]);
        // The same diamond inside the rectangle encloses a hole of the region around it.
        let inside = rectangle(
            "skLineSegment(sketch, \"E4\", {\"start\": v(10, 1) * mm, \"end\": v(19, 5) * mm});\n\
             skLineSegment(sketch, \"E5\", {\"start\": v(19, 5) * mm, \"end\": v(10, 9) * mm});\n\
             skLineSegment(sketch, \"E6\", {\"start\": v(10, 9) * mm, \"end\": v(1, 5) * mm});\n\
             skLineSegment(sketch, \"E7\", {\"start\": v(1, 5) * mm, \"end\": v(10, 1) * mm});",
        );
        let translation = translate(&format!("{inside}\n{}", extrude("F1", all, 1.0))).expect("translated");
        assert_volumes(&translation, &[200.0 - 72.0]);
    }

    #[test]
    fn every_order_names_the_one_point_of_a_touch() {
        // A circle tangent to the sides y = 0 and y = 10 of the rectangle, a circle a program may have crossing a side
        // twice a rounding apart.
        let tangent = rectangle("skCircle(sketch, \"E4\", {\"center\": v(10, 5) * mm, \"radius\": 5 * mm});");
        for k in [0, 1] {
            let piece = imprint_face("E4", -1.0, &vertex("E4", "E0", Some(k), 1.0));
            let translation = translate(&format!("{tangent}\n{}", extrude("F1", &union(&[piece]), 1.0)));
            assert!(translation.is_ok(), "order {k}: {:?}", translation.err());
        }
    }

    #[test]
    fn an_imprint_edge_named_by_the_order_of_intersections_resolves_only_where_the_order_does_not_matter() {
        // A circle inside the rectangle, cut by the chord E5 at y = 6 into a small cap above and the rest below.
        let chord = rectangle(
            "skCircle(sketch, \"E4\", {\"center\": v(10, 5) * mm, \"radius\": 2 * mm});\n\
             skLineSegment(sketch, \"E5\", {\"start\": v(4, 6) * mm, \"end\": v(16, 6) * mm});",
        );
        let piece = |k: usize| imprint_face("E4", 1.0, &vertex("E4", "E5", Some(k), 1.0));
        let one = translate(&format!("{chord}\n{}", extrude("F1", &union(&[piece(0)]), 1.0)));
        assert_eq!(
            one.err(),
            Some(TranslationError::Unsupported(
                "an imprint edge named by the order of intersections".to_string()
            ))
        );
        // Both pieces: the whole disc under either order.
        let both = translate(&format!(
            "{chord}\n{}",
            extrude("F1", &union(&[piece(0), piece(1)]), 1.0)
        ))
        .expect("ok");
        assert_volumes(&both, &[std::f64::consts::PI * 4.0]);
    }

    #[test]
    fn an_order_under_which_a_face_query_adds_nothing_to_the_others_is_left_out() {
        // The line E5 halves the rectangle and the circle inside it; the filter of inner loops leaves out both half
        // discs. The piece of E5 that starts at its first intersection with E4 is the one inside the circle (its
        // left the left half disc) or the one above it (its left the left half of the rectangle, which the filter
        // keeps): only the first adds a face to the sketch's regions.
        let halved = rectangle(
            "skCircle(sketch, \"E4\", {\"center\": v(10, 5) * mm, \"radius\": 2 * mm});\n\
             skLineSegment(sketch, \"E5\", {\"start\": v(10, 0) * mm, \"end\": v(10, 10) * mm});",
        );
        let piece = imprint_face("E5", 1.0, &vertex("E5", "E4", Some(0), -1.0));
        let filtered = "qSketchRegion(id + \"F0\", true)".to_string();
        let translation =
            translate(&format!("{halved}\n{}", extrude("F1", &union(&[filtered, piece]), 1.0))).expect("ok");
        assert_volumes(&translation, &[200.0 - 2.0 * std::f64::consts::PI]);
    }

    #[test]
    fn an_imprint_edge_of_an_entity_lying_on_an_earlier_one_names_nothing_there() {
        // E4 lies on the first half of E0, which is earlier: the shared piece is an edge of E0, which names the
        // rectangle, and the query of E4 names nothing.
        let on = rectangle("skLineSegment(sketch, \"E4\", {\"start\": v(0, 0) * mm, \"end\": v(10, 0) * mm});");
        let kept = translate(&format!("{on}\n{}", extrude("F1", &imprint("E0", 1.0), 2.0))).expect("ok");
        assert_volumes(&kept, &[400.0]);
        let both = union(&[imprint_face("E4", 1.0, ""), imprint_face("E0", 1.0, "")]);
        let with_other = translate(&format!("{on}\n{}", extrude("F1", &both, 2.0))).expect("ok");
        assert_volumes(&with_other, &[400.0]);
        let only = translate(&format!("{on}\n{}", extrude("F1", &imprint("E4", 1.0), 2.0)));
        assert!(
            matches!(only.err(), Some(TranslationError::Query(_))),
            "the later line names nothing"
        );
    }

    #[test]
    fn the_earliest_of_coincident_boundaries_names_them_by_its_sides_and_endpoints() {
        for reversed in [false, true] {
            let (start, end, side) = if reversed { (20, 0, -1.0) } else { (0, 20, 1.0) };
            let alias =
                format!("skLineSegment(sketch, \"E4\", {{\"start\": v({start},0)*mm,\"end\": v({end},0)*mm}});");
            for first in [false, true] {
                let mut sketch = rectangle(&format!(
                    "{alias}\n\
                     skLineSegment(sketch, \"E5\", {{\"start\":v(7,0)*mm,\"end\":v(7,10)*mm}});"
                ));
                if first {
                    sketch = sketch.replace(&alias, "").replace(
                        "skLineSegment(sketch, \"E0\"",
                        &format!("{alias}\nskLineSegment(sketch, \"E0\""),
                    );
                }
                // The alias E4 drawn before E0 is the earlier line and names the bottom; drawn after it names nothing,
                // and E0 (from x = 0 to 20) names it.
                let (namer, later, side) = if first { ("E4", "E0", side) } else { ("E0", "E4", 1.0) };
                let late = imprint_face(later, 1.0, "");
                let named = translate(&format!("{sketch}\n{}", extrude("F1", &union(&[late]), 2.0)));
                assert!(
                    matches!(named.err(), Some(TranslationError::Query(_))),
                    "{later} names nothing"
                );
                for left in [false, true] {
                    let sense = if left { side } else { -side };
                    let query = imprint_face(namer, side, &vertex(namer, "E5", None, sense));
                    let translated = translate(&format!("{sketch}\n{}", extrude("F1", &union(&[query]), 2.0)))
                        .expect("the earliest boundary resolves");
                    assert!(translated.result.is_ok());
                    let (volume, x) = if left { (140.0, 3.5) } else { (260.0, 13.5) };
                    assert_volumes(&translated, &[volume]);
                    assert!(centroid(&translated).coincides(Vec3::new(x, 5.0, 1.0), LINEAR_RESOLUTION));
                }
            }
        }
    }

    #[test]
    fn a_face_query_without_a_distinguishing_endpoint_names_every_region_beside_its_edges() {
        // E5 divides the rectangle into two regions beside E0: the query of E0 alone names both, as the two pieces
        // told by their ends at E5 name them together.
        let sketch = rectangle("skLineSegment(sketch, \"E5\", {\"start\":v(7,0)*mm,\"end\":v(7,10)*mm});");
        let both = translate(&format!("{sketch}\n{}", extrude("F1", &imprint("E0", 1.0), 2.0)))
            .expect("the query names both regions");
        assert_volumes(&both, &[400.0]);
        let pieces = union(&[
            imprint_face("E0", 1.0, &vertex("E0", "E5", None, -1.0)),
            imprint_face("E0", 1.0, &vertex("E0", "E5", None, 1.0)),
        ]);
        let resolved = translate(&format!("{sketch}\n{}", extrude("F1", &pieces, 2.0))).expect("both pieces resolve");
        assert_volumes(&resolved, &[400.0]);
    }

    #[test]
    fn the_earliest_of_coincident_rectangle_sides_names_their_shared_piece() {
        // A frame on a beam's top side E2 (running down x), with three later copies of a part of it. The six cells of
        // the upper rectangle fill a plate where the cell above the shared piece is named by E2; named by its later
        // copy E6 it is no face of the query, and the plate keeps a hole of 12 × 18.
        let sketch = rectangle(
            "skLineSegment(sketch, \"E4\", {\"start\":v(18,10)*mm,\"end\":v(2,10)*mm});\n\
             skLineSegment(sketch, \"E5\", {\"start\":v(18,10)*mm,\"end\":v(2,10)*mm});\n\
             skLineSegment(sketch, \"E6\", {\"start\":v(2,10)*mm,\"end\":v(18,10)*mm});\n\
             skLineSegment(sketch, \"E7\", {\"start\":v(2,10)*mm,\"end\":v(2,30)*mm});\n\
             skLineSegment(sketch, \"E8\", {\"start\":v(2,30)*mm,\"end\":v(18,30)*mm});\n\
             skLineSegment(sketch, \"E9\", {\"start\":v(18,10)*mm,\"end\":v(18,30)*mm});\n\
             skLineSegment(sketch, \"E10\", {\"start\":v(4,10)*mm,\"end\":v(4,30)*mm});\n\
             skLineSegment(sketch, \"E11\", {\"start\":v(16,10)*mm,\"end\":v(16,30)*mm});\n\
             skLineSegment(sketch, \"E12\", {\"start\":v(2,28)*mm,\"end\":v(18,28)*mm});",
        );
        let cells = |middle: String| {
            union(&[
                imprint_face("E8", -1.0, &vertex("E8", "E7", None, -1.0)),
                imprint_face("E8", -1.0, &vertex("E8", "E10", None, -1.0)),
                imprint_face("E8", -1.0, &vertex("E8", "E9", None, 1.0)),
                imprint_face("E10", 1.0, &vertex("E10", "E2", None, -1.0)),
                imprint_face("E11", -1.0, &vertex("E11", "E2", None, -1.0)),
                middle,
            ])
        };
        let earliest = imprint_face("E2", -1.0, &vertex("E2", "E11", None, -1.0));
        let translated = translate(&format!("{sketch}\n{}", extrude("F1", &cells(earliest), 3.0))).expect("ok");
        assert!(translated.result.is_ok());
        assert_volumes(&translated, &[960.0]);
        assert!(centroid(&translated).coincides(Vec3::new(10.0, 20.0, 1.5), LINEAR_RESOLUTION));
        let later = imprint_face("E6", 1.0, &vertex("E6", "E11", None, 1.0));
        let translated = translate(&format!("{sketch}\n{}", extrude("F1", &cells(later), 3.0))).expect("ok");
        assert_volumes(&translated, &[960.0 - 12.0 * 18.0 * 3.0]);
    }

    #[test]
    fn of_coincident_circles_and_arcs_the_earliest_names_the_boundary() {
        let circles = rectangle(
            "skCircle(sketch, \"E4\", {\"center\":v(10,5)*mm,\"radius\":2*mm});\n\
             skCircle(sketch, \"E5\", {\"center\":v(10,5)*mm,\"radius\":2*mm});",
        );
        let disc = |entity: &str| translate(&format!("{circles}\n{}", extrude("F1", &imprint(entity, 1.0), 1.0)));
        assert_volumes(
            &disc("E4").expect("the earlier circle names the disc"),
            &[4.0 * std::f64::consts::PI],
        );
        assert!(
            matches!(disc("E5").err(), Some(TranslationError::Query(_))),
            "the later circle names nothing"
        );
        for (start, end) in [("20,0", "0,0"), ("0,0", "20,0")] {
            let arcs = format!(
                "var sketch = newSketch(context, id + \"F0\", \
                 {{\"sketchPlane\":qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])}});\n\
                 skLineSegment(sketch, \"E0\", {{\"start\":v(0,0)*mm,\"end\":v(20,0)*mm}});\n\
                 skArc(sketch, \"E1\", {{\"start\":v(20,0)*mm,\"mid\":v(10,10)*mm,\"end\":v(0,0)*mm}});\n\
                 skArc(sketch, \"E2\", {{\"start\":v({start})*mm,\"mid\":v(10,10)*mm,\"end\":v({end})*mm}});\n\
                 skSolve(sketch);"
            );
            let half = |entity: &str| translate(&format!("{arcs}\n{}", extrude("F1", &imprint(entity, 1.0), 1.0)));
            assert_volumes(
                &half("E1").expect("the earlier arc names the half-disc"),
                &[50.0 * std::f64::consts::PI],
            );
            assert!(
                matches!(half("E2").err(), Some(TranslationError::Query(_))),
                "the later arc names nothing"
            );
        }
    }

    #[test]
    fn an_arc_runs_counterclockwise_however_the_program_draws_it() {
        let ccw = arc((20.0, 0.0), (10.0, 10.0), (0.0, 0.0)).expect("an arc");
        let cw = arc((0.0, 0.0), (10.0, 10.0), (20.0, 0.0)).expect("an arc");
        assert_eq!(ccw.start, (20.0, 0.0));
        assert_eq!(ccw.end, (0.0, 0.0));
        assert_eq!(cw, ccw, "the ends of the clockwise arc swapped");
        assert!(Vec2::new(ccw.center.0 - 10.0, ccw.center.1).length() < 1e-12);
        assert!(Vec2::new(ccw.mid.0 - 10.0, ccw.mid.1 - 10.0).length() < 1e-12);
        assert_eq!(arc((0.0, 0.0), (1.0, 1.0), (2.0, 2.0)), None);
        // The half disc above the diameter E0, its arc E1 drawn either way: the sense +1 of the arc is its inside.
        let half = std::f64::consts::PI * 100.0 / 2.0;
        for (from, to) in [("20, 0", "0, 0"), ("0, 0", "20, 0")] {
            let program = format!(
                "var sketch = newSketch(context, id + \"F0\", \
                 {{\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])}});\n\
                 skLineSegment(sketch, \"E0\", {{\"start\": v(0, 0) * mm, \"end\": v(20, 0) * mm}});\n\
                 skArc(sketch, \"E1\", {{\"start\": v({from}) * mm, \"mid\": v(10, 10) * mm, \"end\": v({to}) * \
                 mm}});\nskSolve(sketch);\n{}",
                extrude("F1", &imprint("E1", 1.0), 1.0)
            );
            let translation = translate(&program).unwrap_or_else(|e| panic!("from {from}: {e:?}"));
            assert_volumes(&translation, &[half]);
        }
    }

    #[test]
    fn an_arc_clockwise_in_its_source_turns_the_side_of_its_queries() {
        // A half disc between the line E0 and the arc E1 over it: seen along a clockwise arc it lies to the right,
        // so the sense -1 names it.
        let program = format!(
            "var sketch = newSketch(context, id + \"F0\", \
             {{\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])}});\n\
             skLineSegment(sketch, \"E0\", {{\"start\": v(0, 0) * mm, \"end\": v(20, 0) * mm}});\n\
             skArc(sketch, \"E1\", {{\"start\": v(20, 0) * mm, \"mid\": v(10, 10) * mm, \"end\": v(0, 0) * mm}});\n\
             skSolve(sketch);\n{}",
            extrude("F1", &imprint("E1", -1.0), 1.0)
        );
        let sources = SketchSources::read(
            r#"{"sketches":[{"entities":[
                {"sketchEntityType":"skLineSegment","isConstruction":false,
                 "startPosition2d":{"x":0.0,"y":0.0},"endPosition2d":{"x":0.02,"y":0.0}},
                {"sketchEntityType":"skArc","isConstruction":false,"startPosition2d":{"x":0.02,"y":0.0},
                 "midPosition2d":{"x":0.01,"y":0.01},"endPosition2d":{"x":0.0,"y":0.0},
                 "geometry":{"clockWise":true}}]}]}"#,
        )
        .expect("source sketches");
        let translation = FeatureScriptTranslator {
            fonts: &pm_font::NoFonts,
        }
        .translate_with_sketches(
            &self::program(&program),
            Some(&sources),
            Arc::new(crate::runner::BugFiles::new(std::env::temp_dir(), "arc".to_string())),
            &mut |_| {},
        )
        .expect("translated");
        assert_volumes(&translation, &[std::f64::consts::PI * 100.0 / 2.0]);
    }

    #[test]
    fn an_arc_with_its_middle_on_its_chord_is_that_chord() {
        // A square of side 10 whose last side is an arc through a point of the side, off by 10⁻⁹: the same square.
        let program = format!(
            "var sketch = newSketch(context, id + \"F0\", \
             {{\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])}});\n\
             skLineSegment(sketch, \"E0\", {{\"start\": v(0, 0) * mm, \"end\": v(10, 0) * mm}});\n\
             skLineSegment(sketch, \"E1\", {{\"start\": v(10, 0) * mm, \"end\": v(10, 10) * mm}});\n\
             skLineSegment(sketch, \"E2\", {{\"start\": v(10, 10) * mm, \"end\": v(0, 10) * mm}});\n\
             skArc(sketch, \"E3\", {{\"start\": v(0, 10) * mm, \"mid\": v(0.000000001, 5) * mm, \"end\": v(0, 0) * \
             mm}});\nskSolve(sketch);\n{}",
            extrude("F1", ALL_REGIONS, 1.0)
        );
        let translation = translate(&program).expect("translated");
        assert_volumes(&translation, &[100.0]);
    }

    #[test]
    fn the_intersection_orders_are_every_other_permutation_up_to_the_limit() {
        let pair = |a: &str| ("F0".to_string(), a.to_string(), "E9".to_string());
        assert!(intersection_orders(&BTreeMap::new()).expect("none").is_empty());
        let two = intersection_orders(&BTreeMap::from([(pair("E1"), 2)])).expect("one");
        assert_eq!(two, vec![BTreeMap::from([(pair("E1"), vec![1, 0])])]);
        let six = intersection_orders(&BTreeMap::from([(pair("E1"), 2), (pair("E2"), 3)])).expect("eleven");
        assert_eq!(six.len(), 2 * 6 - 1);
        assert_eq!(permutations(3).len(), 6);
        assert_eq!(permutations(3)[0], vec![0, 1, 2]);
        let many = BTreeMap::from([(pair("E1"), 5)]);
        assert!(matches!(
            intersection_orders(&many),
            Err(TranslationError::Unsupported(_))
        ));
    }

    #[test]
    fn a_sketch_on_a_side_merged_from_entities_in_a_row_lies_in_its_plane() {
        // The bottom of the rectangle in two lines in a row; CADFS names its one side face by both.
        let split = rectangle("").replace(
            "skLineSegment(sketch, \"E0\", {\"start\": v(0, 0) * mm, \"end\": v(20, 0) * mm});",
            "skLineSegment(sketch, \"E0\", {\"start\": v(0, 0) * mm, \"end\": v(10, 0) * mm});\n\
             skLineSegment(sketch, \"E5\", {\"start\": v(10, 0) * mm, \"end\": v(20, 0) * mm});",
        );
        let program = format!(
            "{split}\n{}\nvar sketch = newSketch(context, id + \"F2\", {{\"sketchPlane\" : qUnion([makeQuery(id + \
             \"F1.opExtrude\", \"SWEPT_FACE\", FACE, {{\"disambiguationData\" : [OSD([sQuery(id + \"F0.wireOp\", EDGE, \
             \"E0\"), sQuery(id + \"F0.wireOp\", EDGE, \"E5\")])]}})])}});\n\
             skCircle(sketch, \"E0\", {{\"center\": v(2, 2) * mm, \"radius\": 1 * mm}});\nskSolve(sketch);",
            extrude("F1", ALL_REGIONS, 5.0)
        );
        let translation = translate(&program).expect("ok");
        assert!(translation.result.is_ok());
        let state = translation.part.current();
        let feature = translation.part.features()[2].name().clone();
        let frame = state.sketch(&feature).expect("the sketch").sketch.frame();
        assert!(frame.z().dist(-Vec3::Y) < 1e-12, "{:?}", frame.z());
    }

    #[test]
    fn an_added_tool_unites_only_with_the_bodies_it_touches() {
        // The box 20 × 10 × 5 and beside it, touching it, the box of the rectangle moved by 20 along x as a body of
        // its own; a disc added that overlaps the first joins it, the second stays apart. The disc of radius 2 inside
        // the first lies far from the box of the second; the disc of radius 3 about (17.5, 12.5) reaches into the
        // box of the second, beyond its corner (20, 10) at the distance √12.5 > 3, and into the first below y = 10
        // by the circular segment of the chord 2.5 from the centre.
        let beside = rectangle("")
            .replace("F0", "F2")
            .replace("v(20, ", "v(40, ")
            .replace("v(0, ", "v(20, ");
        let segment = 9.0 * acos(2.5 / 3.0) - 2.5 * sqrt(9.0 - 6.25);
        let pi = std::f64::consts::PI;
        for (center, radius, joined) in [
            ("10, 5", 2.0, 1000.0 + pi * 4.0 * 8.0 - pi * 4.0 * 5.0),
            ("17.5, 12.5", 3.0, 1000.0 + pi * 9.0 * 8.0 - segment * 5.0),
        ] {
            let disc = format!(
                "var sketch = newSketch(context, id + \"F4\", \
                 {{\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])}});\n\
                 skCircle(sketch, \"E9\", {{\"center\": v({center}) * mm, \"radius\": {radius:?} * mm}});\n\
                 skSolve(sketch);"
            );
            let program = format!(
                "{}\n{}\n{beside}\n{}\n{disc}\nextrude(context, id + \"F5\", {{\"entities\" : qUnion([qSketchRegion(id \
                 + \"F4\", false)]), \"depth\" : 8 * mm, \"operationType\" : NewBodyOperationType.ADD}});",
                rectangle(""),
                extrude("F1", ALL_REGIONS, 5.0),
                extrude("F3", "qUnion([qSketchRegion(id + \"F2\", false)])", 5.0)
            );
            let translation = translate(&program).expect("ok");
            assert!(
                translation.result.is_ok(),
                "{:?}",
                translation.result.err().map(|f| f.error)
            );
            assert_volumes(&translation, &[1000.0, joined]);
        }
    }

    #[test]
    fn an_added_tool_brings_a_body_it_touches_in_an_edge_into_the_union() {
        // The box A from x = −20 to 0 and the box B from 0 to 20 (y from 0 to 10, z from 0 to 5) as bodies of their
        // own, sharing the face x = 0. The tool T from x = −10 to 0, y = 10 to 20 shares the face y = 10 with A and
        // touches B only along the line x = 0, y = 10: B is in the scope, and the union joins A, B and T, A and B by
        // their face. Moved by 0.5 away from B along x, T touches B nowhere, and B stays apart.
        let rect = |sketch: &str, extrude: &str, x: [f64; 2], y: [f64; 2], more: &str| {
            let corner = |i: usize| match i {
                0 => (x[0], y[0]),
                1 => (x[1], y[0]),
                2 => (x[1], y[1]),
                _ => (x[0], y[1]),
            };
            let lines: String = (0..4)
                .map(|i| {
                    let (a, b) = (corner(i), corner((i + 1) % 4));
                    format!(
                        "skLineSegment(sketch, \"E{sketch}{i}\", {{\"start\": v({:?}, {:?}) * mm, \"end\": v({:?}, \
                         {:?}) * mm}});\n",
                        a.0, a.1, b.0, b.1
                    )
                })
                .collect();
            format!(
                "var sketch = newSketch(context, id + \"{sketch}\", \
                 {{\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])}});\n{lines}skSolve(sketch);\n\
                 extrude(context, id + \"{extrude}\", {{\"entities\" : qUnion([qSketchRegion(id + \"{sketch}\", \
                 false)]), \"depth\" : 5 * mm{more}}});"
            )
        };
        let add = ", \"operationType\" : NewBodyOperationType.ADD";
        for (shift, expected) in [(0.0, vec![2500.0]), (0.5, vec![1000.0, 1500.0])] {
            let program = format!(
                "{}\n{}\n{}",
                rect("F0", "F1", [-20.0, 0.0], [0.0, 10.0], ""),
                rect("F2", "F3", [0.0, 20.0], [0.0, 10.0], ""),
                rect("F4", "F5", [-10.0 - shift, -shift], [10.0, 20.0], add)
            );
            let translation = translate(&program).expect("ok");
            assert!(
                translation.result.is_ok(),
                "{:?}",
                translation.result.err().map(|f| f.error)
            );
            assert_volumes(&translation, &expected);
        }
    }

    #[test]
    fn each_profile_of_an_add_joins_the_body_it_touches_also_beside_the_first_of_the_scope() {
        // The shaft A, a disc of radius 5 on Top extruded by 20, and on its top the head B, the ring from radius 5 to
        // 15 about it extruded by 30 to z = 50: a body of its own that touches A only along the rim of its top. Circles
        // of radius 6 on Front about z = −2 and z = 52, extruded by 5 to both sides, cross the foot of A and the top
        // of B. Both added by one extrude give what each added by an extrude of its own gives: A and B, each with
        // its cross piece, and no tool apart.
        let bodies = "var sketch = newSketch(context, id + \"F0\", \
             {\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])});\n\
             skCircle(sketch, \"E0\", {\"center\": v(0, 0) * mm, \"radius\": 5 * mm});\nskSolve(sketch);\n\
             extrude(context, id + \"F1\", {\"entities\" : qUnion([qSketchRegion(id + \"F0\", false)]), \
             \"depth\" : 20 * mm});\n\
             var sketch = newSketch(context, id + \"F2\", {\"sketchPlane\" : qUnion([makeQuery(id + \"F1.opExtrude\", \
             \"CAP_FACE\", FACE, {\"disambiguationData\" : [OSD([sQuery(id + \"F0.wireOp\", EDGE, \"E0\")])], \
             \"isStart\" : false})])});\n\
             skCircle(sketch, \"E1\", {\"center\": v(0, 0) * mm, \"radius\": 15 * mm});\nskSolve(sketch);\n\
             extrude(context, id + \"F3\", {\"entities\" : qUnion([makeQuery(id + \"F2.imprint\", \"IMPRINT\", FACE, \
             {\"disambiguationData\" : [TD([[makeQuery(id + \"F2.imprint\", \"IMPRINT\", EDGE, {\"derivedFrom\" : \
             sQuery(id + \"F2.wireOp\", EDGE, \"E1\")}), 1.0]])]})]), \"depth\" : 30 * mm});";
        let crossing = |sketch: &str, extrude: &str, centres: &[f64]| {
            let circles: String = centres
                .iter()
                .enumerate()
                .map(|(k, z)| {
                    format!(
                        "skCircle(sketch, \"E{sketch}{k}\", {{\"center\": v(0, {z:?}) * mm, \"radius\": 6 * mm}});\n"
                    )
                })
                .collect();
            format!(
                "var sketch = newSketch(context, id + \"{sketch}\", \
                 {{\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Front.planeOp\"), FACE)])}});\n{circles}skSolve(sketch);\n\
                 extrude(context, id + \"{extrude}\", {{\"entities\" : qUnion([qSketchRegion(id + \"{sketch}\", false)]), \
                 \"operationType\" : NewBodyOperationType.ADD, \"depth\" : 10 * mm, \"symmetric\" : true}});"
            )
        };
        let built = |program: &str| {
            let translation = translate(program).expect("translated");
            assert!(
                translation.result.is_ok(),
                "{:?}",
                translation.result.as_ref().err().map(|f| &f.error)
            );
            volumes(&translation)
        };
        let together = built(&format!("{bodies}\n{}", crossing("F4", "F5", &[-2.0, 52.0])));
        let apart = built(&format!(
            "{bodies}\n{}\n{}",
            crossing("F4", "F5", &[-2.0]),
            crossing("F6", "F7", &[52.0])
        ));
        assert_eq!(together.len(), 2, "{together:?}");
        assert_eq!(apart.len(), 2, "{apart:?}");
        for (t, a) in together.iter().zip(&apart) {
            assert!((t - a).abs() < 1e-6 * a, "{together:?} instead of {apart:?}");
        }
    }

    #[test]
    fn a_sketch_on_a_cap_or_a_side_of_an_extrude_lies_in_its_plane() {
        let base = format!("{}\n{}", rectangle(""), extrude("F1", ALL_REGIONS, 5.0));
        let on = |kind: &str, start: &str| {
            format!(
                "{base}\nvar sketch = newSketch(context, id + \"F2\", {{\"sketchPlane\" : qUnion([makeQuery(id + \
                 \"F1.opExtrude\", \"{kind}\", FACE, {{\"disambiguationData\" : [OSD([sQuery(id + \"F0.wireOp\", EDGE, \
                 \"E0\")])]{start}}})])}});\n\
                 skCircle(sketch, \"E0\", {{\"center\": v(2, 2) * mm, \"radius\": 1 * mm}});\nskSolve(sketch);"
            )
        };
        for (kind, start, normal) in [
            ("CAP_FACE", ", \"isStart\" : false", Vec3::Z),
            ("CAP_FACE", ", \"isStart\" : true", -Vec3::Z),
            ("SWEPT_FACE", "", -Vec3::Y),
        ] {
            let translation = translate(&on(kind, start)).expect("ok");
            assert!(translation.result.is_ok(), "{kind}{start}");
            let state = translation.part.current();
            let feature = translation.part.features()[2].name().clone();
            let frame = state.sketch(&feature).expect("the sketch").sketch.frame();
            assert!(frame.z().dist(normal) < 1e-12, "{kind}{start}: {:?}", frame.z());
        }
        let unknown = on("CAP_FACE", ", \"isStart\" : true").replace("\"E0\")])]", "\"E9\")])]");
        assert!(matches!(translate(&unknown).err(), Some(TranslationError::Query(_))));
    }

    /// The solid `base` (from the sketch `F0` by the extrude `F1`) and a sketch `F2` on the cap of `F1` from the
    /// entity `E0`, its start with `start`, with the statements `entities`.
    pub(super) fn on_cap(base: &str, start: bool, entities: &str) -> String {
        format!(
            "{base}\nvar sketch = newSketch(context, id + \"F2\", {{\"sketchPlane\" : qUnion([makeQuery(id + \
             \"F1.opExtrude\", \"CAP_FACE\", FACE, {{\"disambiguationData\" : [OSD([sQuery(id + \"F0.wireOp\", EDGE, \
             \"E0\")])], \"isStart\" : {start}}})])}});\n{entities}\nskSolve(sketch);"
        )
    }

    /// The imprint face of the sketch `F2` bounded by `entity` on the side of `sense`.
    fn imprint_of_f2(entity: &str, sense: f64) -> String {
        imprint(entity, sense).replace("F0.", "F2.")
    }

    #[test]
    fn the_face_of_a_sketch_divides_its_imprint_faces_but_not_its_regions() {
        // The rectangle from x = 15 to 25 on the top of the box 20 × 10 × 5 (x up to 20): the face right of its left
        // side E4 is the piece on the top, the face right of its right side E6 (running down) the piece beyond it;
        // the regions of the sketch are the whole rectangle, and the face right of its bottom E7, which bounds both
        // pieces that only the edge of the face divides, is both.
        let base = format!("{}\n{}", rectangle(""), extrude("F1", ALL_REGIONS, 5.0));
        let rectangle = "skLineSegment(sketch, \"E4\", {\"start\": v(15, 2) * mm, \"end\": v(15, 8) * mm});\n\
                         skLineSegment(sketch, \"E5\", {\"start\": v(15, 8) * mm, \"end\": v(25, 8) * mm});\n\
                         skLineSegment(sketch, \"E6\", {\"start\": v(25, 8) * mm, \"end\": v(25, 2) * mm});\n\
                         skLineSegment(sketch, \"E7\", {\"start\": v(25, 2) * mm, \"end\": v(15, 2) * mm});";
        let built = |entities: &str| {
            translate(&format!(
                "{}\n{}",
                on_cap(&base, false, rectangle),
                extrude("F3", entities, 2.0)
            ))
            .expect("ok")
        };
        assert_volumes(&built(&imprint_of_f2("E4", -1.0)), &[60.0, 1000.0]);
        assert_volumes(&built(&imprint_of_f2("E6", -1.0)), &[60.0, 1000.0]);
        assert_volumes(&built(&imprint_of_f2("E7", -1.0)), &[120.0, 1000.0]);
        assert_volumes(&built("qUnion([qSketchRegion(id + \"F2\", false)])"), &[120.0, 1000.0]);
        // Left of E4 lies the rest of the top, a face of the imprint closed by the edges of the top.
        assert_volumes(&built(&imprint_of_f2("E4", 1.0)), &[340.0, 1000.0]);
    }

    #[test]
    fn a_side_beyond_the_face_and_the_regions_of_a_sketch_names_no_face() {
        // The rectangle from x = 15 to 25 on the top of the box 20 × 10 × 5: left of its right side E6 (running down)
        // lies neither a region of the sketch nor the top, so that query names nothing and the extrude takes the
        // piece right of E4 alone.
        let base = format!("{}\n{}", rectangle(""), extrude("F1", ALL_REGIONS, 5.0));
        let rectangle = "skLineSegment(sketch, \"E4\", {\"start\": v(15, 2) * mm, \"end\": v(15, 8) * mm});\n\
                         skLineSegment(sketch, \"E5\", {\"start\": v(15, 8) * mm, \"end\": v(25, 8) * mm});\n\
                         skLineSegment(sketch, \"E6\", {\"start\": v(25, 8) * mm, \"end\": v(25, 2) * mm});\n\
                         skLineSegment(sketch, \"E7\", {\"start\": v(25, 2) * mm, \"end\": v(15, 2) * mm});";
        let queries = format!(
            "qUnion([{}, {}])",
            imprint_face("E6", 1.0, "").replace("F0.", "F2."),
            imprint_face("E4", -1.0, "").replace("F0.", "F2.")
        );
        let program = format!("{}\n{}", on_cap(&base, false, rectangle), extrude("F3", &queries, 2.0));
        assert_volumes(&translate(&program).expect("ok"), &[60.0, 1000.0]);
        // On a construction plane, which has no edges, the same: outside the rectangle there is no face.
        let program = format!(
            "cPlane(context, id + \"F1\", {{\"entities\" : qUnion([{TOP}]), \"cplaneType\" : CPlaneType.OFFSET, \
             \"offset\" : 10 * mm, \"width\" : 150 * mm, \"height\" : 150 * mm}});\n\
             var sketch = newSketch(context, id + \"F2\", \
             {{\"sketchPlane\" : qUnion([qCreatedBy(id + \"F1.planeOp\", FACE)])}});\n{rectangle}\nskSolve(sketch);\n{}",
            extrude("F3", &queries, 2.0)
        );
        assert_volumes(&translate(&program).expect("ok"), &[120.0]);
    }

    /// The box 20 × 10 × 5 of [`rectangle`] with its top edge along E1 (x = 20) rounded by r = 1, and a sketch `F3` on
    /// its top, which now ends at the edge to the round at x = 19, with the statements `entities`.
    fn on_rounded_top(entities: &str) -> String {
        let base = format!("{}\n{}", rectangle(""), extrude("F1", ALL_REGIONS, 5.0));
        let edge = extrude_query("CAP_EDGE", "EDGE", &["E1"], ", \"isStart\" : false");
        format!(
            "{base}\n{}\nvar sketch = newSketch(context, id + \"F3\", {{\"sketchPlane\" : qUnion([{}])}});\n\
             {entities}\nskSolve(sketch);",
            fillet(&[edge], 1.0, ""),
            extrude_query("CAP_FACE", "FACE", &["E0", "E1", "E2", "E3"], ", \"isStart\" : false")
        )
    }

    #[test]
    fn an_imprint_edge_on_an_edge_of_the_face_of_no_sweep_is_read_along_its_entity() {
        // The rectangle from x = 15 to 19 has its right side E6 (running down) on the edge of the top to the round,
        // whose direction no sweep gives: right of E6 lies the rectangle; left of it the round, where reading along
        // E6 finds no region, which does not tell that CADFS has no face there.
        let rectangle = "skLineSegment(sketch, \"E4\", {\"start\": v(15, 2) * mm, \"end\": v(15, 8) * mm});\n\
                         skLineSegment(sketch, \"E5\", {\"start\": v(15, 8) * mm, \"end\": v(19, 8) * mm});\n\
                         skLineSegment(sketch, \"E6\", {\"start\": v(19, 8) * mm, \"end\": v(19, 2) * mm});\n\
                         skLineSegment(sketch, \"E7\", {\"start\": v(19, 2) * mm, \"end\": v(15, 2) * mm});";
        let rounded = 1000.0 - (1.0 - std::f64::consts::PI / 4.0) * 10.0;
        let program = |sense: f64| {
            let query = format!("qUnion([{}])", imprint_face("E6", sense, "").replace("F0.", "F3."));
            format!("{}\n{}", on_rounded_top(rectangle), extrude("F4", &query, 2.0))
        };
        assert_volumes(&translate(&program(-1.0)).expect("ok"), &[48.0, rounded]);
        assert_eq!(
            translate(&program(1.0)).err(),
            Some(TranslationError::Unsupported(
                "a region closed by the face of the sketch".to_string()
            ))
        );
    }

    #[test]
    fn an_offset_of_a_face_is_no_face_of_a_sweep() {
        let sketch = Name::numbered(None, Token::Sketch, FIRST_NUMBER);
        let line = Name::numbered(Some(sketch), Token::Line, FIRST_NUMBER);
        let side = Name::created(
            Name::numbered(None, Token::Extrude, FIRST_NUMBER),
            Token::Side,
            vec![line],
        );
        let wall = Name::created(
            Name::numbered(None, Token::Hollow, FIRST_NUMBER),
            Token::Offset,
            vec![side.clone()],
        );
        assert!(swept(&side, &[Token::Side]));
        assert!(
            !swept(&wall, &[Token::Side]),
            "the wall of a hollow is no face of the sweep"
        );
    }

    #[test]
    fn an_imprint_on_a_straight_rail_follows_the_source_sweep_direction_for_both_ends_and_sides() {
        for flipped in [false, true] {
            let (length, low, high, sense) = if flipped {
                (-5.0, -4.0, -1.0, -1.0)
            } else {
                (5.0, 1.0, 4.0, 1.0)
            };
            let sweep = extrude("F1", ALL_REGIONS, 5.0).replace(
                "\"depth\" :",
                &format!("\"oppositeDirection\" : {flipped}, \"depth\" :"),
            );
            let base = format!("{}\n{sweep}", rectangle(""));
            let plane = extrude_query("SWEPT_FACE", "FACE", &["E0"], "");
            for reversed in [false, true] {
                let (start, end) = if reversed { (length, 0.0) } else { (0.0, length) };
                let sketch = format!(
                    "{base}\nvar sketch = newSketch(context, id + \"F2\", {{\"sketchPlane\":qUnion([{plane}])}});\n\
                     skLineSegment(sketch, \"E10\", {{\"start\":v(0,{start})*mm,\"end\":v(0,{end})*mm}});\n\
                     skLineSegment(sketch, \"E11\", {{\"start\":v(-2,{low})*mm,\"end\":v(2,{low})*mm}});\n\
                     skLineSegment(sketch, \"E12\", {{\"start\":v(2,{low})*mm,\"end\":v(2,{high})*mm}});\n\
                     skLineSegment(sketch, \"E13\", {{\"start\":v(2,{high})*mm,\"end\":v(-2,{high})*mm}});\n\
                     skLineSegment(sketch, \"E14\", {{\"start\":v(-2,{high})*mm,\"end\":v(-2,{low})*mm}});\n\
                     skSolve(sketch);"
                );
                let query = imprint_face("E10", sense, &vertex("E10", "E11", None, sense)).replace("F0.", "F2.");
                let translated = translate(&format!("{sketch}\n{}", extrude("F3", &union(&[query]), 1.0)))
                    .expect("the rail query resolves");
                assert!(translated.result.is_ok());
                assert_volumes(&translated, &[6.0, 1000.0]);
                let state = translated.part.current();
                let tool = state
                    .bodies()
                    .iter()
                    .map(|&b| figures(state.world().body(b)).expect("measurable"))
                    .find(|body| (body.volume - 6.0).abs() < 1e-6)
                    .expect("the selected half-window was extruded");
                assert!((tool.centroid[0] - 1.0).abs() < 1e-6, "{tool:?}");
                assert!((tool.centroid[2] - (low + high) / 2.0).abs() < 1e-6, "{tool:?}");
            }
        }
    }

    #[test]
    fn an_imprint_edge_inherited_from_a_cap_maps_its_endpoint_as_well_as_its_side() {
        let base = format!("{}\n{}", rectangle(""), extrude("F1", ALL_REGIONS, 5.0));
        // The window straddles the front rim. Its upper half is 6 by 2. The rim inherits the earlier edge's +x
        // direction even when the new sketch draws its line on it against x. Its start at the left crossing must
        // select the half-window, rather than the surrounding area on the cap. E15, drawn on E10 later, names nothing.
        for (start, end) in [(20.0, 0.0), (0.0, 20.0)] {
            let lines = format!(
                "skLineSegment(sketch, \"E10\", {{\"start\":v({start},0)*mm,\"end\":v({end},0)*mm}});\n\
                 skLineSegment(sketch, \"E11\", {{\"start\":v(2,-2)*mm,\"end\":v(2,2)*mm}});\n\
                 skLineSegment(sketch, \"E12\", {{\"start\":v(2,2)*mm,\"end\":v(8,2)*mm}});\n\
                 skLineSegment(sketch, \"E13\", {{\"start\":v(8,2)*mm,\"end\":v(8,-2)*mm}});\n\
                 skLineSegment(sketch, \"E14\", {{\"start\":v(8,-2)*mm,\"end\":v(2,-2)*mm}});\n\
                 skLineSegment(sketch, \"E15\", {{\"start\":v({end},0)*mm,\"end\":v({start},0)*mm}});"
            );
            let window = |entity: &str| {
                let query = imprint_face(entity, 1.0, &vertex(entity, "E11", None, -1.0)).replace("F0.", "F2.");
                translate(&format!(
                    "{}\n{}",
                    on_cap(&base, false, &lines),
                    extrude("F3", &union(&[query]), 1.0)
                ))
            };
            let translated = window("E10").expect("translated");
            assert!(translated.result.is_ok());
            assert_volumes(&translated, &[12.0, 1000.0]);
            assert!(matches!(window("E15").err(), Some(TranslationError::Query(_))));
        }
    }

    #[test]
    fn the_side_of_an_entity_on_the_edge_of_a_cap_follows_that_edge() {
        // A cylinder of radius 2 extruded from Top by 5, and on its bottom, whose normal points down, a circle on its
        // rim and one of radius 4 around it. The edge of the rim runs as the circle it was swept from,
        // counterclockwise about +z, clockwise seen from the sketch: the face left of the circle on it, in the
        // direction of the edge, is the ring between the circles, not the bottom of the cylinder. On the top the
        // edge runs as the circle on it, and the face left of that is the top.
        let base = format!(
            "var sketch = newSketch(context, id + \"F0\", {{\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), \
             FACE)])}});\nskCircle(sketch, \"E0\", {{\"center\": v(0, 0) * mm, \"radius\": 2 * mm}});\nskSolve(sketch);\n{}",
            extrude("F1", ALL_REGIONS, 5.0)
        );
        let circles = "skCircle(sketch, \"E10\", {\"center\": v(0, 0) * mm, \"radius\": 2 * mm});\n\
                       skCircle(sketch, \"E11\", {\"center\": v(0, 0) * mm, \"radius\": 4 * mm});";
        let pi = std::f64::consts::PI;
        let cylinder = pi * 4.0 * 5.0;
        for (start, expected) in [(true, pi * 12.0), (false, pi * 4.0)] {
            let program = format!(
                "{}\n{}",
                on_cap(&base, start, circles),
                extrude("F3", &imprint_of_f2("E10", 1.0), 1.0)
            );
            let translation = translate(&program).expect("ok");
            let mut volumes = vec![expected, cylinder];
            volumes.sort_by(f64::total_cmp);
            assert_volumes(&translation, &volumes);
        }
    }

    /// Original source sketches consisting of circles; their coordinates in the source schema are metres.
    fn circle_sources(sketches: &[&[(f64, f64, f64, bool)]]) -> SketchSources {
        let sketches: Vec<_> = sketches
            .iter()
            .map(|circles| {
                let entities: Vec<_> = circles
                    .iter()
                    .map(|&(x, y, radius, clockwise)| {
                        serde_json::json!({
                            "sketchEntityType": "skCircle", "isConstruction": false,
                            "geometry": {"center2d": {"x": x / 1000.0, "y": y / 1000.0},
                                "radius": radius / 1000.0, "clockWise": clockwise}
                        })
                    })
                    .collect();
                serde_json::json!({"entities": entities})
            })
            .collect();
        SketchSources::read(&serde_json::json!({"sketches": sketches}).to_string()).expect("source metadata")
    }

    #[test]
    fn opposite_source_circle_directions_cut_two_holes_instead_of_the_surrounding_region() {
        let base = format!("{}\n{}", rectangle(""), extrude("F1", ALL_REGIONS, 5.0));
        let circles = "skCircle(sketch, \"E4\", {\"center\": v(5, 5) * mm, \"radius\": 1 * mm});\n\
                       skCircle(sketch, \"E5\", {\"center\": v(15, 5) * mm, \"radius\": 1 * mm});";
        let source = circle_sources(&[&[(5.0, 5.0, 1.0, false), (15.0, 5.0, 1.0, true)]]);
        let entities = union(&[imprint_face("E4", 1.0, ""), imprint_face("E5", -1.0, "")]).replace("F0.", "F2.");
        let statements = format!(
            "{}\nextrude(context, id + \"F3\", {{\"entities\": {entities}, \
            \"operationType\": NewBodyOperationType.REMOVE, \"oppositeDirection\": true, \"depth\": 5 * mm}});",
            on_cap(&base, false, circles)
        );
        let got = FeatureScriptTranslator {
            fonts: &pm_font::NoFonts,
        }
        .translate_with_sketches(&program(&statements), Some(&source), Arc::new(NoBugs), &mut |_| {})
        .expect("translated");
        assert!(got.result.is_ok(), "{:?}", got.result);
        assert_volumes(&got, &[1000.0 - 10.0 * std::f64::consts::PI]);
        let canonical = translate(&statements.replace("-1.0", "1.0")).expect("canonical queries");
        assert_eq!(
            volumes(&canonical),
            volumes(&got),
            "canonical circles describe the same two holes"
        );
        let failure = FeatureScriptTranslator {
            fonts: &pm_font::NoFonts,
        }
        .translate_with_sketches(
            &program(&statements),
            Some(&SketchSources::default()),
            Arc::new(NoBugs),
            &mut |_| {},
        );
        assert!(
            matches!(failure, Err(TranslationError::Unsupported(reason)) if reason.contains("circle direction")),
            "missing source is refused"
        );
    }

    #[test]
    fn reversing_a_circle_maps_both_query_side_and_endpoint_without_forcing_the_inside() {
        // The circle touches the top and bottom of the rectangle, separating its outside into two crescents.
        // The endpoint at the lower touch distinguishes them; their equal volumes alone would miss a wrong end.
        let sketch = rectangle("skCircle(sketch, \"E4\", {\"center\":v(10,5)*mm,\"radius\":5*mm});");
        let points = [(0.0, 0.0), (0.020, 0.0), (0.020, 0.010), (0.0, 0.010)];
        let mut entities: Vec<_> = (0..points.len())
            .map(|i| {
                let (a, b) = (points[i], points[(i + 1) % points.len()]);
                serde_json::json!({"sketchEntityType":"skLineSegment","isConstruction":false,
                "startPosition2d":{"x":a.0,"y":a.1},"endPosition2d":{"x":b.0,"y":b.1}})
            })
            .collect();
        entities.push(serde_json::json!({"sketchEntityType":"skCircle","isConstruction":false,
            "geometry":{"center2d":{"x":0.010,"y":0.005},"radius":0.005,"clockWise":true}}));
        let source =
            SketchSources::read(&serde_json::json!({"sketches":[{"entities":entities}]}).to_string()).expect("source");
        let canonical = imprint_face("E4", -1.0, &vertex("E4", "E0", None, 1.0));
        let original = imprint_face("E4", 1.0, &vertex("E4", "E0", None, -1.0));
        let expected =
            translate(&format!("{sketch}\n{}", extrude("F1", &union(&[canonical]), 1.0))).expect("canonical query");
        let statements = format!("{sketch}\n{}", extrude("F1", &union(&[original]), 1.0));
        let got = FeatureScriptTranslator {
            fonts: &pm_font::NoFonts,
        }
        .translate_with_sketches(&program(&statements), Some(&source), Arc::new(NoBugs), &mut |_| {})
        .expect("original query");
        assert!(got.result.is_ok());
        assert_volumes(&got, &[100.0 - std::f64::consts::PI * 25.0 / 2.0]);
        assert!(
            centroid(&got).coincides(centroid(&expected), LINEAR_RESOLUTION),
            "the correct crescent, not its twin"
        );
    }

    #[test]
    fn an_inherited_rim_keeps_its_source_direction_while_the_new_circle_changes_direction() {
        let base = format!(
            "var sketch = newSketch(context, id + \"F0\", \
             {{\"sketchPlane\": qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])}});\n\
             skCircle(sketch, \"E0\", {{\"center\": v(0, 0) * mm, \"radius\": 2 * mm}});\nskSolve(sketch);\n{}",
            extrude("F1", ALL_REGIONS, 5.0)
        );
        let circles = "skCircle(sketch, \"E10\", {\"center\": v(0, 0) * mm, \"radius\": 2 * mm});\n\
                       skCircle(sketch, \"E11\", {\"center\": v(0, 0) * mm, \"radius\": 4 * mm});";
        for first in [false, true] {
            for second in [false, true] {
                let source = circle_sources(&[
                    &[(0.0, 0.0, 2.0, first)],
                    &[(0.0, 0.0, 2.0, second), (0.0, 0.0, 4.0, false)],
                ]);
                for start in [false, true] {
                    // A rim inherits its orientation from the earlier extrusion, irrespective of the new circle.
                    let canonical = format!(
                        "{}\n{}",
                        on_cap(&base, start, circles),
                        extrude("F3", &imprint_of_f2("E10", if first { -1.0 } else { 1.0 }), 1.0)
                    );
                    let statements = format!(
                        "{}\n{}",
                        on_cap(&base, start, circles),
                        extrude("F3", &imprint_of_f2("E10", 1.0), 1.0)
                    );
                    let expected = translate(&canonical).expect("canonical translation");
                    let got = FeatureScriptTranslator {
                        fonts: &pm_font::NoFonts,
                    }
                    .translate_with_sketches(&program(&statements), Some(&source), Arc::new(NoBugs), &mut |_| {})
                    .expect("source translation");
                    assert_volumes(&got, &volumes(&expected));
                }
            }
        }
    }

    /// The kernel's frame of a sketch on the plane with the normal `normal`: its x axis the horizontal Z × n.
    fn kernel_frame(normal: Vec3) -> Frame {
        Frame::new(Vec3::ZERO, normal, Vec3::Z.cross(normal)).expect("a plane not parallel to Top")
    }

    #[test]
    fn cadfs_turns_the_frame_on_a_plane_nearer_to_top_than_to_the_others() {
        // Nearer to Top: CADFS's x axis is the projection of X, (2, 0, −1) / √5, which is −y of the
        // kernel's frame with x = Y.
        let tilted = kernel_frame(Vec3::new(1.0, 0.0, 2.0).normalized().expect("not zero"));
        let turn = reference_turn(&tilted);
        assert!((turn.cos).abs() < 1e-12 && (turn.sin + 1.0).abs() < 1e-12, "{turn:?}");
        let reference_x = Vec3::new(2.0, 0.0, -1.0).normalized().expect("not zero");
        let mapped = turn.apply((1.0, 0.0));
        let world = tilted.x() * mapped.x + tilted.y() * mapped.y;
        assert!(world.dist(reference_x) < 1e-12, "{world:?}");
        // Parallel to Z, or nearer to Front or Right: the frames agree.
        for normal in [
            Vec3::new(0.6, 0.8, 0.0),
            Vec3::new(2.0, 0.0, 1.0),
            Vec3::new(0.0, -2.0, 1.0),
        ] {
            let frame = kernel_frame(normal.normalized().expect("not zero"));
            assert_eq!(reference_turn(&frame), PlaneTurn::NONE, "{normal:?}");
        }
        // At the same angle to Right and Top, Right goes first: the frames agree as well.
        let half = std::f64::consts::FRAC_1_SQRT_2;
        assert_eq!(
            reference_turn(&kernel_frame(Vec3::new(half, 0.0, half))),
            PlaneTurn::NONE
        );
        assert_eq!(PlaneTurn::NONE.apply((3.0, 4.0)), Vec3::new(3.0, 4.0, 0.0));
    }

    #[test]
    fn a_sketch_on_a_face_nearer_to_top_takes_the_reference_frame() {
        // The triangle (0, 0), (20, 0), (0, 10) on Front extruded by 5 along −Y; on the side of its hypotenuse E1,
        // with the outer normal (1, 0, 2) / √5, the disc of radius 1 about (5, −2.5) in CADFS's frame:
        // the origin (4, 0, 8), x = (2, 0, −1) / √5 and y = Y. Extruded by 1 along the normal, its centroid lies half
        // of that above the centre (4 + √20, −2.5, 8 − √5).
        let program = format!(
            "var sketch = newSketch(context, id + \"F0\", \
             {{\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Front.planeOp\"), FACE)])}});\n{}skSolve(sketch);\n{}\n\
             var sketch = newSketch(context, id + \"F2\", {{\"sketchPlane\" : qUnion([makeQuery(id + \
             \"F1.opExtrude\", \"SWEPT_FACE\", FACE, {{\"disambiguationData\" : [OSD([sQuery(id + \"F0.wireOp\", \
             EDGE, \"E1\")])]}})])}});\n\
             skCircle(sketch, \"E3\", {{\"center\": v(5, -2.5) * mm, \"radius\": 1 * mm}});\nskSolve(sketch);\n{}",
            lines(&[
                ("E0", (0.0, 0.0), (20.0, 0.0)),
                ("E1", (20.0, 0.0), (0.0, 10.0)),
                ("E2", (0.0, 10.0), (0.0, 0.0)),
            ]),
            extrude("F1", ALL_REGIONS, 5.0),
            extrude("F3", "qUnion([qSketchRegion(id + \"F2\", false)])", 1.0)
        );
        let translation = translate(&program).expect("ok");
        assert!(
            translation.result.is_ok(),
            "{:?}",
            translation.result.err().map(|f| f.error)
        );
        assert_volumes(&translation, &[std::f64::consts::PI, 500.0]);
        let state = translation.part.current();
        let disc = state
            .bodies()
            .iter()
            .map(|&b| figures(state.world().body(b)).expect("measurable"))
            .min_by(|a, b| a.volume.total_cmp(&b.volume))
            .expect("the disc");
        let normal = Vec3::new(1.0, 0.0, 2.0) * (1.0 / sqrt(5.0));
        let expected = Vec3::new(4.0 + sqrt(20.0), -2.5, 8.0 - sqrt(5.0)) + normal * 0.5;
        assert!(Vec3::from(disc.centroid).dist(expected) < 1e-6, "{:?}", disc.centroid);
    }

    /// A fillet `F2` of the extrude `F1` from the sketch `F0` with radius `radius` on the queries `queries`, with
    /// `more` parameters.
    fn fillet(queries: &[String], radius: f64, more: &str) -> String {
        format!(
            "fillet(context, id + \"F2\", {{\"entities\" : qUnion([{}]), \"radius\" : {radius:?} * mm, \
             \"tangentPropagation\" : true, \"allowEdgeOverflow\" : false{more}}});",
            queries.join(", ")
        )
    }

    #[test]
    fn a_tweak_edge_lies_between_a_wall_of_the_feature_and_the_face_it_ends_at() {
        use std::f64::consts::PI;
        // The block 20 × 10 × 5 and a column 10 × 6 from a plane at z = 20 down to the next body, the block's top. The
        // tweak edge of the column's wall from E4 and the top is its foot along y = 2, from x = 5 to 15; a round of
        // r = 1 there fills (1 − π/4) · 1 over its length 10.
        let top = extrude_query("CAP_FACE", "FACE", &["E0", "E1", "E2", "E3"], ", \"isStart\" : false");
        let wall = "makeQuery(id + \"F3.imprint\", \"IMPRINT\", EDGE, \
                    {\"derivedFrom\" : sQuery(id + \"F3.wireOp\", EDGE, \"E4\")})";
        let program = |fillet: &str| {
            format!(
                "{}\n{}\n\
                 cPlane(context, id + \"F2\", {{\"entities\" : qUnion([{TOP}]), \"cplaneType\" : CPlaneType.OFFSET, \
                 \"offset\" : 20 * mm, \"width\" : 150 * mm, \"height\" : 150 * mm}});\n\
                 var sketch = newSketch(context, id + \"F3\", \
                 {{\"sketchPlane\" : qUnion([qCreatedBy(id + \"F2.planeOp\", FACE)])}});\n\
                 skLineSegment(sketch, \"E4\", {{\"start\": v(5, 2) * mm, \"end\": v(15, 2) * mm}});\n\
                 skLineSegment(sketch, \"E5\", {{\"start\": v(15, 2) * mm, \"end\": v(15, 8) * mm}});\n\
                 skLineSegment(sketch, \"E6\", {{\"start\": v(15, 8) * mm, \"end\": v(5, 8) * mm}});\n\
                 skLineSegment(sketch, \"E7\", {{\"start\": v(5, 8) * mm, \"end\": v(5, 2) * mm}});\n\
                 skSolve(sketch);\n\
                 extrude(context, id + \"F4\", {{\"entities\" : qUnion([qSketchRegion(id + \"F3\", false)]), \
                 \"operationType\" : NewBodyOperationType.ADD, \"endBound\" : BoundingType.UP_TO_NEXT, \
                 \"oppositeDirection\" : true, \"depth\" : 25 * mm}});\n{fillet}",
                rectangle(""),
                extrude("F1", ALL_REGIONS, 5.0)
            )
        };
        let tweak =
            format!("makeQuery(id + \"F4.opExtrude\", \"TWEAK_EDGE\", EDGE, {{\"derivedFrom\" : [{top}, {wall}]}})");
        let rounded = program(&format!(
            "fillet(context, id + \"F5\", {{\"entities\" : qUnion([{tweak}]), \"radius\" : 1 * mm}});"
        ));
        let translation = translate(&rounded).expect("translated");
        assert!(
            translation.result.is_ok(),
            "{:?}",
            translation.result.as_ref().err().map(|f| &f.error)
        );
        let plain = 20.0 * 10.0 * 5.0 + 10.0 * 6.0 * 15.0;
        assert_volumes(&translate(&program("")).expect("translated"), &[plain]);
        assert_volumes(&translation, &[plain + (1.0 - PI / 4.0) * 10.0]);
    }

    #[test]
    fn a_sketch_on_the_regions_of_a_sketch_lies_in_the_plane_of_that_sketch() {
        // The rectangle on a plane 10 above Top, and a circle of radius 2 about (5, 5) in a sketch on its regions: the
        // general case is the same sketch on the plane itself. Each extruded by 1 beside the block of the rectangle.
        let program = |plane: &str| {
            format!(
                "cPlane(context, id + \"F5\", {{\"entities\" : qUnion([{TOP}]), \"cplaneType\" : CPlaneType.OFFSET, \
                 \"offset\" : 10 * mm, \"width\" : 150 * mm, \"height\" : 150 * mm}});\n{}\n{}\n\
                 var sketch = newSketch(context, id + \"F2\", {{\"sketchPlane\" : qUnion([{plane}])}});\n\
                 skCircle(sketch, \"E4\", {{\"center\": v(5, 5) * mm, \"radius\": 2 * mm}});\nskSolve(sketch);\n\
                 extrude(context, id + \"F3\", {{\"entities\" : qUnion([qSketchRegion(id + \"F2\", false)]), \
                 \"operationType\" : NewBodyOperationType.NEW, \"oppositeDirection\" : true, \"depth\" : 1 * mm}});",
                rectangle("").replace(
                    "qCreatedBy(makeId(\"Top.planeOp\"), FACE)",
                    "qCreatedBy(id + \"F5.planeOp\", FACE)"
                ),
                extrude("F1", ALL_REGIONS, 5.0)
            )
        };
        let on_regions = translate(&program("qSketchRegion(id + \"F0\", true)")).expect("translated");
        let on_plane = translate(&program("qCreatedBy(id + \"F5.planeOp\", FACE)")).expect("translated");
        assert!(
            on_regions.result.is_ok(),
            "{:?}",
            on_regions.result.as_ref().err().map(|f| &f.error)
        );
        assert_volumes(&on_regions, &volumes(&on_plane));
        assert_eq!(
            super::bodies::tests::centres(&on_regions),
            super::bodies::tests::centres(&on_plane)
        );
    }

    /// The query of an edge or face `kind` of the extrude `F1` from the entities `entities` of the sketch `F0`.
    pub(super) fn extrude_query(kind: &str, entity: &str, entities: &[&str], start: &str) -> String {
        let set: Vec<String> = entities
            .iter()
            .map(|e| format!("sQuery(id + \"F0.wireOp\", EDGE, \"{e}\")"))
            .collect();
        format!(
            "makeQuery(id + \"F1.opExtrude\", \"{kind}\", {entity}, {{\"disambiguationData\" : [OSD([{}])]{start}}})",
            set.join(", ")
        )
    }

    #[test]
    fn a_face_a_split_edge_touches_names_the_piece_at_that_face() {
        // The block 20 × 10 × 5 with a notch across E0 from x = 8 to 12: the top edge along E0 falls into two pieces of
        // 8, of which only the one at x = 20 touches the side from E1. It loses (1 − π/4)·1 over its length.
        let notch = "var sketch = newSketch(context, id + \"F2\", \
             {\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])});\n\
             skLineSegment(sketch, \"E4\", {\"start\": v(8, -2) * mm, \"end\": v(12, -2) * mm});\n\
             skLineSegment(sketch, \"E5\", {\"start\": v(12, -2) * mm, \"end\": v(12, 2) * mm});\n\
             skLineSegment(sketch, \"E6\", {\"start\": v(12, 2) * mm, \"end\": v(8, 2) * mm});\n\
             skLineSegment(sketch, \"E7\", {\"start\": v(8, 2) * mm, \"end\": v(8, -2) * mm});\n\
             skSolve(sketch);\n\
             extrude(context, id + \"F3\", {\"entities\" : qUnion([qSketchRegion(id + \"F2\", true)]), \
             \"operationType\" : NewBodyOperationType.REMOVE, \"depth\" : 10 * mm});";
        let cap = extrude_query("CAP_EDGE", "EDGE", &["E0"], ", \"isStart\" : false");
        let side = extrude_query("SWEPT_FACE", "FACE", &["E1"], "");
        let piece = format!(
            "makeQuery(id + \"F3.boolean.opBoolean\", \"SPLIT\", EDGE, {{\"disambiguationData\" : [TD([{side}])], \
             \"derivedFrom\" : {cap}}})"
        );
        let round = format!(
            "fillet(context, id + \"F9\", {{\"entities\" : qUnion([{piece}]), \"radius\" : 1 * mm, \
             \"tangentPropagation\" : true, \"allowEdgeOverflow\" : false}});"
        );
        let program = format!(
            "{}\n{}\n{notch}\n{round}",
            rectangle(""),
            extrude("F1", ALL_REGIONS, 5.0)
        );
        let translation = translate(&program).expect("translated");
        assert!(translation.result.is_ok(), "{:?}", translation.result.err());
        let spandrel = 1.0 - std::f64::consts::PI / 4.0;
        assert_volumes(&translation, &[1000.0 - 4.0 * 2.0 * 5.0 - spandrel * 8.0]);
    }

    #[test]
    fn a_face_a_split_edge_bounds_names_the_piece_beside_that_face() {
        // A bar 5 × 35 by 10 and, added along the upper 5 of its side from E5, a bar 25 × 5 by 20. The edge of the top
        // of the first along E5 falls into a piece on its own side and one at the foot of the side of the second, which
        // the query names by that side: the round fills (1 − π/4)·1 over its length 5.
        let lines = [
            ("E4", (-5, -35), (0, -35)),
            ("E5", (0, -35), (0, 0)),
            ("E6", (25, 0), (-5, 0)),
            ("E7", (-5, 0), (-5, -35)),
            ("E8", (0, -5), (25, -5)),
            ("E9", (25, -5), (25, 0)),
        ]
        .map(|(name, (a, b), (c, d))| {
            format!("skLineSegment(sketch, \"{name}\", {{\"start\": v({a}, {b}) * mm, \"end\": v({c}, {d}) * mm}});\n")
        })
        .concat();
        let sketch = format!(
            "var sketch = newSketch(context, id + \"F0\", \
             {{\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])}});\n{lines}skSolve(sketch);"
        );
        let second = format!(
            "extrude(context, id + \"F3\", {{\"entities\" : {}, \"operationType\" : NewBodyOperationType.ADD, \
             \"depth\" : 20 * mm}});",
            imprint("E9", 1.0)
        );
        let cap = extrude_query("CAP_EDGE", "EDGE", &["E5"], ", \"isStart\" : false");
        let side = extrude_query("SWEPT_FACE", "FACE", &["E5"], "").replace("F1.opExtrude", "F3.opExtrude");
        let piece = format!(
            "makeQuery(id + \"F3.boolean.opBoolean\", \"SPLIT\", EDGE, {{\"disambiguationData\" : \
             [topologyDisambiguationEdgeConnected([{side}])], \"derivedFrom\" : {cap}}})"
        );
        let round = format!(
            "fillet(context, id + \"F9\", {{\"entities\" : qUnion([{piece}]), \"radius\" : 1 * mm, \
             \"tangentPropagation\" : true, \"allowEdgeOverflow\" : false}});"
        );
        let program = format!(
            "{sketch}\n{}\n{second}\n{round}",
            extrude("F1", &imprint("E7", 1.0), 10.0)
        );
        let translation = translate(&program).expect("translated");
        assert!(translation.result.is_ok(), "{:?}", translation.result.err());
        let spandrel = 1.0 - std::f64::consts::PI / 4.0;
        assert_volumes(&translation, &[5.0 * 35.0 * 10.0 + 25.0 * 5.0 * 20.0 + spandrel * 5.0]);
    }

    #[test]
    fn a_fillet_rounds_the_edges_and_faces_its_queries_name() {
        // The block 20 × 10 × 5. One cap edge along E0 at the top with r = 1: the block loses (1 − π/4)·1 over 20.
        // The side edge between E0 and E1 with r = 1: (1 − π/4)·1 over the height 5. The top face with r = 1: the
        // spandrel along the perimeter 60 and the overlaps r³·(5/3 − π/2) at the four corners counted twice.
        let base = format!("{}\n{}", rectangle(""), extrude("F1", ALL_REGIONS, 5.0));
        let spandrel = 1.0 - std::f64::consts::PI / 4.0;
        let cap = extrude_query("CAP_EDGE", "EDGE", &["E0"], ", \"isStart\" : false");
        let swept = extrude_query("SWEPT_EDGE", "EDGE", &["E0", "E1"], "");
        let top = extrude_query("CAP_FACE", "FACE", &["E0", "E1", "E2", "E3"], ", \"isStart\" : false");
        let overlap = 5.0 / 3.0 - std::f64::consts::PI / 2.0;
        for (query, volume) in [
            (cap, 1000.0 - spandrel * 20.0),
            (swept, 1000.0 - spandrel * 5.0),
            (top, 1000.0 - spandrel * 60.0 + 4.0 * overlap),
        ] {
            let translation = translate(&format!("{base}\n{}", fillet(&[query], 1.0, ""))).expect("translated");
            assert!(translation.result.is_ok(), "{:?}", translation.result.err());
            assert_eq!(translation.part.features().len(), 3);
            assert_volumes(&translation, &[volume]);
        }
    }

    #[test]
    fn a_query_that_names_nothing_drops_out_of_the_union_of_a_fillet() {
        // The block 20 × 10 × 5. The side edge between the opposite sides E0 and E2 does not exist. Beside the cap edge
        // along E0 with r = 1 it changes nothing, (1 − π/4)·1 over 20 (see the test above); alone it is the failure of
        // the translation.
        let base = format!("{}\n{}", rectangle(""), extrude("F1", ALL_REGIONS, 5.0));
        let spandrel = 1.0 - std::f64::consts::PI / 4.0;
        let cap = extrude_query("CAP_EDGE", "EDGE", &["E0"], ", \"isStart\" : false");
        let nothing = extrude_query("SWEPT_EDGE", "EDGE", &["E0", "E2"], "");
        let translation =
            translate(&format!("{base}\n{}", fillet(&[nothing.clone(), cap], 1.0, ""))).expect("translated");
        assert!(translation.result.is_ok(), "{:?}", translation.result.err());
        assert_volumes(&translation, &[1000.0 - spandrel * 20.0]);
        assert!(matches!(
            translate(&format!("{base}\n{}", fillet(&[nothing], 1.0, ""))),
            Err(TranslationError::Query(_))
        ));
    }

    #[test]
    fn a_query_of_an_entity_no_sketch_has_names_nothing() {
        // The program still names a line deleted from its sketch. Beside the cap edge along E0 with r = 1 it changes
        // nothing; alone it is the failure of the translation at the fillet, as for any query that names nothing.
        let base = format!("{}\n{}", rectangle(""), extrude("F1", ALL_REGIONS, 5.0));
        let spandrel = 1.0 - std::f64::consts::PI / 4.0;
        let cap = extrude_query("CAP_EDGE", "EDGE", &["E0"], ", \"isStart\" : false");
        for gone in [
            extrude_query("CAP_EDGE", "EDGE", &["deleted"], ", \"isStart\" : false"),
            extrude_query("SWEPT_EDGE", "EDGE", &["deleted", "gone"], ""),
        ] {
            let translation =
                translate(&format!("{base}\n{}", fillet(&[gone.clone(), cap.clone()], 1.0, ""))).expect("translated");
            assert!(translation.result.is_ok(), "{:?}", translation.result.err());
            assert_volumes(&translation, &[1000.0 - spandrel * 20.0]);
            assert!(matches!(
                translate(&format!("{base}\n{}", fillet(&[gone], 1.0, ""))),
                Err(TranslationError::Query(_))
            ));
        }
    }

    #[test]
    fn a_merge_of_edges_names_nothing_where_one_of_them_is_gone() {
        // The block 20 × 10 × 5. The start of the wall of E0 and its end are both there: the merge of them rounds both,
        // r = 1 along 20 each. The side edge between the opposite sides E0 and E2 does not exist: a merge with it names
        // nothing, and the round along E0 it also derives from stays out.
        let base = format!("{}\n{}", rectangle(""), extrude("F1", ALL_REGIONS, 5.0));
        let spandrel = 1.0 - std::f64::consts::PI / 4.0;
        let merge = |edges: &[String]| {
            format!(
                "makeQuery(id + \"F1.boolean.opBoolean\", \"MERGE\", EDGE, {{\"derivedFrom\" : [{}]}})",
                edges.join(", ")
            )
        };
        let top = extrude_query("CAP_EDGE", "EDGE", &["E0"], ", \"isStart\" : false");
        let bottom = extrude_query("CAP_EDGE", "EDGE", &["E0"], ", \"isStart\" : true");
        let other = extrude_query("CAP_EDGE", "EDGE", &["E1"], ", \"isStart\" : false");
        let nothing = extrude_query("SWEPT_EDGE", "EDGE", &["E0", "E2"], "");
        let both = translate(&format!(
            "{base}\n{}",
            fillet(&[merge(&[top.clone(), bottom])], 1.0, "")
        ))
        .expect("translated");
        assert!(both.result.is_ok(), "{:?}", both.result.err());
        assert_volumes(&both, &[1000.0 - spandrel * 40.0]);
        let gone = fillet(&[merge(&[top, nothing]), other], 1.0, "");
        let one = translate(&format!("{base}\n{gone}")).expect("translated");
        assert!(one.result.is_ok(), "{:?}", one.result.err());
        assert_volumes(&one, &[1000.0 - spandrel * 10.0]);
    }

    #[test]
    fn a_cap_edge_leaves_out_an_entity_that_lies_on_another_and_bounds_no_face() {
        // The block 20 × 10 × 5 of a rectangle with a line E8 lying on the first 8 of its side E0. The side of the
        // block along E0 is one face of E0: E8 bounds no face. The query names the cap edge by both; the round of r = 1
        // along the whole side, 20, loses (1 − π/4)·1 per unit.
        let sketch = format!(
            "var sketch = newSketch(context, id + \"F0\", \
             {{\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])}});\n{}skSolve(sketch);",
            lines(&[
                ("E0", (0.0, 0.0), (20.0, 0.0)),
                ("E1", (20.0, 0.0), (20.0, 10.0)),
                ("E2", (20.0, 10.0), (0.0, 10.0)),
                ("E3", (0.0, 10.0), (0.0, 0.0)),
                ("E8", (0.0, 0.0), (8.0, 0.0)),
            ]),
        );
        let base = format!("{sketch}\n{}", extrude("F1", ALL_REGIONS, 5.0));
        let cap = extrude_query("CAP_EDGE", "EDGE", &["E0", "E8"], ", \"isStart\" : false");
        let translation = translate(&format!("{base}\n{}", fillet(&[cap], 1.0, ""))).expect("translated");
        assert!(translation.result.is_ok(), "{:?}", translation.result.err());
        let spandrel = 1.0 - std::f64::consts::PI / 4.0;
        assert_volumes(&translation, &[1000.0 - spandrel * 20.0]);
    }

    #[test]
    fn a_cap_edge_names_a_wall_swept_from_the_boundary_of_the_face_of_the_sketch_by_the_older_entity() {
        // The ring of r 2..8, height 2, and on its top a ring of r 2..5, height 10, whose inner wall comes from the
        // edge of the top face, not from an entity of its own sketch. The query names the rim of that wall by the
        // circle E0 of r = 2 of the first sketch. The round of r = 1 takes (1 − π/4) per unit around the circle; the
        // centroid of that spandrel lies 1 − 2/(3·(4 − π)) from the wall in, as its moment about the wall is 5/6 − π/4.
        let pi = std::f64::consts::PI;
        let first = "var sketch = newSketch(context, id + \"F0\", \
                     {\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])});\n\
                     skCircle(sketch, \"E0\", {\"center\": v(0, 0) * mm, \"radius\": 2 * mm});\n\
                     skCircle(sketch, \"E1\", {\"center\": v(0, 0) * mm, \"radius\": 8 * mm});\nskSolve(sketch);";
        let second = "var sketch = newSketch(context, id + \"F2\", {\"sketchPlane\" : qUnion([makeQuery(id + \
                      \"F1.opExtrude\", \"CAP_FACE\", FACE, {\"disambiguationData\" : [OSD([sQuery(id + \
                      \"F0.wireOp\", EDGE, \
                      \"E0\"), sQuery(id + \"F0.wireOp\", EDGE, \"E1\")])], \"isStart\" : false})])});\n\
                      skCircle(sketch, \"E2\", {\"center\": v(0, 0) * mm, \"radius\": 5 * mm});\nskSolve(sketch);";
        let ring = "qUnion([makeQuery(id + \"F2.imprint\", \"IMPRINT\", FACE, {\"disambiguationData\" : \
                    [TD([[makeQuery(id + \"F2.imprint\", \"IMPRINT\", EDGE, {\"derivedFrom\" : \
                    sQuery(id + \"F2.wireOp\", EDGE, \"E2\")}), 1.0]])]})])";
        let base = format!(
            "{first}\n{}\n{second}\nextrude(context, id + \"F3\", {{\"entities\" : {ring}, \"operationType\" : \
             NewBodyOperationType.ADD, \"depth\" : 10.0 * mm}});",
            extrude("F1", &imprint("E0", -1.0), 2.0),
        );
        let rim = "makeQuery(id + \"F3.opExtrude\", \"CAP_EDGE\", EDGE, {\"disambiguationData\" : [OSD([sQuery(id + \
                   \"F0.wireOp\", EDGE, \"E0\")])], \"isStart\" : false})"
            .to_string();
        let translation = translate(&format!("{base}\n{}", fillet(&[rim], 1.0, ""))).expect("translated");
        assert!(translation.result.is_ok(), "{:?}", translation.result.err());
        let solid = pi * (64.0 - 4.0) * 2.0 + pi * (25.0 - 4.0) * 10.0;
        let spandrel = 2.0 * pi * (2.0 * (1.0 - pi / 4.0) + 5.0 / 6.0 - pi / 4.0);
        assert_volumes(&translation, &[solid - spandrel]);
    }

    /// The block A of x −20..0, y 0..10, height 5, and from the same sketch the block B of x 0..4, y −2..12, height 10,
    /// whose wall x = 0 runs along the side `E1` of A in `E7`.
    fn two_blocks() -> String {
        let sketch = format!(
            "var sketch = newSketch(context, id + \"F0\", \
             {{\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])}});\n{}skSolve(sketch);",
            lines(&[
                ("E0", (-20.0, 0.0), (0.0, 0.0)),
                ("E1", (0.0, 0.0), (0.0, 10.0)),
                ("E2", (0.0, 10.0), (-20.0, 10.0)),
                ("E3", (-20.0, 10.0), (-20.0, 0.0)),
                ("E4", (0.0, -2.0), (4.0, -2.0)),
                ("E5", (4.0, -2.0), (4.0, 12.0)),
                ("E6", (4.0, 12.0), (0.0, 12.0)),
                ("E7", (0.0, 12.0), (0.0, -2.0)),
            ]),
        );
        let added = "extrude(context, id + \"F2\", {\"entities\" : qUnion([makeQuery(id + \"F0.imprint\", \"IMPRINT\", \
                     FACE, {\"disambiguationData\" : [TD([[makeQuery(id + \"F0.imprint\", \"IMPRINT\", EDGE, \
                     {\"derivedFrom\" : sQuery(id + \"F0.wireOp\", EDGE, \"E5\")}), 1.0]])]})]), \
                     \"operationType\" : NewBodyOperationType.ADD, \
                     \"depth\" : 10.0 * mm});";
        format!("{sketch}\n{}\n{added}", extrude("F1", &imprint("E0", 1.0), 5.0))
    }

    #[test]
    fn a_cap_edge_names_a_wall_merged_from_entities_by_all_of_them() {
        // The wall x = 0 of B is merged from the pieces of E7 and the piece that carries the name of E1, lying on it.
        // The query names the rim of that wall at the end of B by both, along all of its 14. The round of r = 1 takes
        // (1 − π/4) per unit.
        let rim = "makeQuery(id + \"F2.opExtrude\", \"CAP_EDGE\", EDGE, {\"disambiguationData\" : [OSD([sQuery(id + \
                   \"F0.wireOp\", EDGE, \"E1\"), sQuery(id + \"F0.wireOp\", EDGE, \"E7\")])], \"isStart\" : false})"
            .to_string();
        let translation = translate(&format!("{}\n{}", two_blocks(), fillet(&[rim], 1.0, ""))).expect("translated");
        assert!(translation.result.is_ok(), "{:?}", translation.result.err());
        let solid = 20.0 * 10.0 * 5.0 + 4.0 * 14.0 * 10.0;
        assert_volumes(&translation, &[solid - (1.0 - std::f64::consts::PI / 4.0) * 14.0]);
    }

    #[test]
    fn a_swept_edge_names_the_wall_of_the_entity_its_own_lies_on() {
        // The block 20 × 10 × 5 of a rectangle with a line E8 lying on the end of its side E3. The side of the block
        // along E3 is one face of E3. The query names the edge at the corner by E0 and E8; the round of r = 1 over the
        // height 5 takes (1 − π/4) per unit. Without E8 standing for that wall, the query names nothing.
        let sketch = format!(
            "var sketch = newSketch(context, id + \"F0\", \
             {{\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])}});\n{}skSolve(sketch);",
            lines(&[
                ("E0", (0.0, 0.0), (20.0, 0.0)),
                ("E1", (20.0, 0.0), (20.0, 10.0)),
                ("E2", (20.0, 10.0), (0.0, 10.0)),
                ("E3", (0.0, 10.0), (0.0, 0.0)),
                ("E8", (0.0, 3.0), (0.0, 0.0)),
            ]),
        );
        let base = format!("{sketch}\n{}", extrude("F1", ALL_REGIONS, 5.0));
        let corner = extrude_query("SWEPT_EDGE", "EDGE", &["E0", "E8"], "");
        let translation = translate(&format!("{base}\n{}", fillet(&[corner], 1.0, ""))).expect("translated");
        assert!(translation.result.is_ok(), "{:?}", translation.result.err());
        assert_volumes(&translation, &[1000.0 - (1.0 - std::f64::consts::PI / 4.0) * 5.0]);
    }

    #[test]
    fn a_swept_edge_names_a_wall_by_a_construction_line_under_it() {
        // The profile 20 × 10 with a notch in its side along x, as two lines E0 and E9, and under them the construction
        // line E8 along all of that side, which bounds nothing. The query names the edge at the corner (0, 0) by E8 and
        // E3: only E0 carries a wall there. The round of r = 1 over the height 5 takes (1 − π/4) per unit.
        let sketch = format!(
            "var sketch = newSketch(context, id + \"F0\", \
             {{\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])}});\n{}\
             skLineSegment(sketch, \"E8\", {{\"start\": v(0, 0) * mm, \"end\": v(20, 0) * mm, \
             \"construction\": true}});\n\
             skSolve(sketch);",
            lines(&[
                ("E0", (0.0, 0.0), (8.0, 0.0)),
                ("E4", (8.0, 0.0), (8.0, 2.0)),
                ("E5", (8.0, 2.0), (12.0, 2.0)),
                ("E6", (12.0, 2.0), (12.0, 0.0)),
                ("E9", (12.0, 0.0), (20.0, 0.0)),
                ("E1", (20.0, 0.0), (20.0, 10.0)),
                ("E2", (20.0, 10.0), (0.0, 10.0)),
                ("E3", (0.0, 10.0), (0.0, 0.0)),
            ]),
        );
        let base = format!("{sketch}\n{}", extrude("F1", ALL_REGIONS, 5.0));
        let corner = extrude_query("SWEPT_EDGE", "EDGE", &["E8", "E3"], "");
        let translation = translate(&format!("{base}\n{}", fillet(&[corner], 1.0, ""))).expect("translated");
        assert!(translation.result.is_ok(), "{:?}", translation.result.err());
        assert_volumes(
            &translation,
            &[(200.0 - 8.0) * 5.0 - (1.0 - std::f64::consts::PI / 4.0) * 5.0],
        );
    }

    #[test]
    fn a_cap_edge_of_a_loft_lies_between_the_side_face_named_and_the_cap_of_its_section() {
        // The squares of half 3 on Top and of half 1 10 above it lofted into a frustum of 10 / 3 · (36 + 4 + 12); a
        // round of r = 0.5 on the edge of the side face of E0 (with E3 and E1 around it) at the first section, or of
        // E4 (with E7 and E5) at the last, takes a little of it, at each a different amount.
        let frustum = 10.0 / 3.0 * (36.0 + 4.0 + 12.0);
        let rounded = |entities: [&str; 3], at: f64| {
            let named = entities
                .map(|e| {
                    format!(
                        "sQuery(id + \"F{}.wireOp\", EDGE, \"{e}\")",
                        if at > 0.0 { 2 } else { 0 }
                    )
                })
                .join(", ");
            let after = format!(
                "fillet(context, id + \"F4\", {{\"entities\" : qUnion([makeQuery(id + \"F3.opLoft\", \
                 \"MID_CAP_EDGE\", EDGE, {{\"disambiguationData\" : [OSD([{named}])], \"capPos\" : {at:?}}})]), \
                 \"radius\" : 0.5 * mm, \"tangentPropagation\" : false, \"allowEdgeOverflow\" : false}});"
            );
            let program = loft_program(&loft_square(3.0, 0), &loft_square(1.0, 4), "", &after);
            let translation = translate(&program).expect("translated");
            assert!(
                translation.result.is_ok(),
                "{:?}",
                translation.result.as_ref().err().map(|f| &f.error)
            );
            volumes(&translation)[0]
        };
        let (first, last) = (rounded(["E0", "E3", "E1"], 0.0), rounded(["E4", "E7", "E5"], 1.0));
        assert!(first < frustum && last < frustum, "{first}, {last} against {frustum}");
        assert!((first - last).abs() > 1e-6, "the two edges differ: {first}, {last}");
    }

    #[test]
    fn a_side_face_of_a_loft_is_named_by_its_entity_and_the_two_around_it_in_the_sections_named() {
        // Three rectangles, entities 10 to 13, 20 to 23 and 30 to 33 around their loops, and a ring 40; a place per
        // entity.
        let e = |n: u32| Name::numbered(None, Token::Line, n);
        let places = |entities: std::ops::Range<u32>| entities.map(|n| vec![e(n)]).collect::<Vec<Vec<Name>>>();
        let rectangle = |first: u32| places(first..first + 4);
        let naming = LoftNaming {
            ends: [Some(e(1)), Some(e(3))],
            sections: 3,
            loops: vec![
                rectangle(10),
                rectangle(20),
                rectangle(30),
                vec![vec![e(40)]],
                places(50..56),
            ],
        };
        // The second side and the two around it in the first two sections, as library part 00478865 names a face.
        let named = [e(10), e(11), e(12), e(20), e(21), e(22)];
        let mut own = naming.own(&named);
        own.sort();
        assert_eq!(own, vec![e(11), e(21)]);
        assert_eq!(naming.scope(&named).len(), 8, "the loops of the first two sections");
        // One entity per section is its own, without its neighbours; so is a ring; and an entity of no loop.
        assert_eq!(naming.own(&[e(10), e(20)]), vec![e(10), e(20)]);
        assert_eq!(naming.own(&[e(40)]), vec![e(40)]);
        assert_eq!(naming.own(&[e(99)]), vec![e(99)]);
        // A chain of two and the two around it: both of the chain. A loop named whole names all its faces.
        assert_eq!(naming.own(&[e(50), e(51), e(52), e(53)]), vec![e(51), e(52)]);
        assert_eq!(naming.own(&[e(10), e(11), e(12), e(13)]).len(), 4);

        // The criterion takes a side face whose sources in the sections named are its own, and asks nothing of the
        // third section; not the face beside it.
        let loft = Name::numbered(None, Token::Loft, 1);
        let criterion = FaceCriterion {
            creators: vec![loft.clone()],
            roles: &[Token::Side],
            entities: naming.own(&named),
            rule: FaceRule::Among,
            scope: naming.scope(&named),
            through: Vec::new(),
        };
        let side = |a: u32, b: u32, c: u32| Name::created(loft.clone(), Token::Side, vec![e(a), e(b), e(c)]);
        assert!(criterion.matches(&side(11, 21, 31)));
        assert!(!criterion.matches(&side(10, 20, 30)));
        assert!(
            !criterion.matches(&side(31, 32, 33)),
            "a face of no section named is not named"
        );
    }

    #[test]
    fn a_place_of_a_loop_of_a_loft_on_several_entities_is_named_by_any_of_them() {
        // A rectangle 60 to 63 whose second side also lies on the line 69, drawn onto it: one place of both.
        let e = |n: u32| Name::numbered(None, Token::Line, n);
        let naming = LoftNaming {
            ends: [Some(e(1)), Some(e(3))],
            sections: 2,
            loops: vec![vec![vec![e(60)], vec![e(61), e(69)], vec![e(62)], vec![e(63)]]],
        };
        // The side and the two around it, the side named by either entity: the named one is the face's own.
        assert_eq!(naming.own(&[e(60), e(61), e(62)]), vec![e(61)]);
        assert_eq!(naming.own(&[e(60), e(69), e(62)]), vec![e(69)]);
        // The neighbour named by the later entity surrounds the first side as well as by the earlier one.
        assert_eq!(naming.own(&[e(63), e(60), e(69)]), vec![e(60)]);
        assert_eq!(naming.own(&[e(63), e(60), e(61)]), vec![e(60)]);
        // The scope is every entity of the loop, the later one of the shared side among them.
        let mut scope = naming.scope(&[e(69)]);
        scope.sort();
        assert_eq!(scope, vec![e(60), e(61), e(62), e(63), e(69)]);
        // The merged side face is taken by the criterion whichever entity names it.
        let loft = Name::numbered(None, Token::Loft, 1);
        let side = |a: u32| Name::created(loft.clone(), Token::Side, vec![e(a)]);
        let merged = Name::merged_or_single(vec![side(61), side(69)]);
        for named in [[e(60), e(61), e(62)], [e(60), e(69), e(62)]] {
            let criterion = FaceCriterion {
                creators: vec![loft.clone()],
                roles: &[Token::Side],
                entities: naming.own(&named),
                rule: FaceRule::Among,
                scope: naming.scope(&named),
                through: Vec::new(),
            };
            assert!(criterion.matches(&merged), "named by {named:?}");
            assert!(
                !criterion.matches(&side(62)),
                "not the face beside it, named by {named:?}"
            );
        }
    }

    #[test]
    fn a_tool_keeps_only_the_edges_it_did_not_lose_against_the_body_it_is_added_to() {
        // The block A of x 0..10, y 0..10, height 10, and added to its side x = 0, from the same line E3, the plate B
        // of x −5..0, y 2..15, height 5. Where they touch, the walls from E3 cancel. Of the cap edge of B along E3 only
        // the piece y 10..15 stays an edge of B, between its cap and its own wall, as the reference of library part
        // 00490262 rounds it; the piece along the wall of A is the foot of B on A. The side edge of B between E3 and E4
        // at y = 2 lost its wall the same way: it names nothing, also where the wall of A meets the wall of B from E4.
        let sketch = format!(
            "var sketch = newSketch(context, id + \"F0\", \
             {{\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])}});\n{}skSolve(sketch);",
            lines(&[
                ("E0", (0.0, 0.0), (10.0, 0.0)),
                ("E1", (10.0, 0.0), (10.0, 10.0)),
                ("E2", (10.0, 10.0), (0.0, 10.0)),
                ("E3", (0.0, 15.0), (0.0, 0.0)),
                ("E4", (0.0, 2.0), (-5.0, 2.0)),
                ("E5", (-5.0, 2.0), (-5.0, 15.0)),
                ("E6", (-5.0, 15.0), (0.0, 15.0)),
            ]),
        );
        let plate = format!(
            "extrude(context, id + \"F3\", {{\"entities\" : {}, \"operationType\" : NewBodyOperationType.ADD, \
             \"depth\" : 5 * mm}});",
            imprint("E5", -1.0)
        );
        let of_plate = |query: String| query.replace("F1.opExtrude", "F3.opExtrude");
        let cap = of_plate(extrude_query("CAP_EDGE", "EDGE", &["E3"], ", \"isStart\" : false"));
        let wall_of_block = extrude_query("SWEPT_FACE", "FACE", &["E3"], "");
        let piece = format!(
            "makeQuery(id + \"F3.boolean.opBoolean\", \"SPLIT\", EDGE, {{\"disambiguationData\" : \
             [topologyDisambiguationEdgeConnected([{wall_of_block}])], \"derivedFrom\" : {cap}}})"
        );
        let lost = of_plate(extrude_query("SWEPT_EDGE", "EDGE", &["E3", "E4"], ""));
        let program = format!(
            "{sketch}\n{}\n{plate}\n{}",
            extrude("F1", &imprint("E1", 1.0), 10.0),
            fillet(&[piece, lost], 1.0, "")
        );
        let translation = translate(&program).expect("translated");
        let at = translation.part.features().len() - 1;
        let state = translation.part.state_before(at).expect("the state before the fillet");
        let Feature::Fillet(round) = &translation.part.features()[at] else {
            panic!("the last feature is the fillet");
        };
        let targets = &round.sets()[0].targets;
        assert_eq!(targets.len(), 1, "only the piece beyond the block");
        let hits = targets[0].resolve(state, Need::One).expect("resolved").hits;
        let [Located::Edge(edge)] = hits[..] else {
            panic!("an edge");
        };
        let middle = state.world().edge(edge).middle();
        assert!(
            middle.dist(Vec3::new(0.0, 12.5, 5.0)) < 1e-9,
            "the piece y 10..15 at the height of the plate, got {middle:?}"
        );
    }

    #[test]
    fn a_split_of_a_face_names_the_piece_beside_the_face_of_its_disambiguation() {
        // A wall across the middle of the top of the block splits it in two pieces, mirror images of each other.
        // Rounding the piece beside one side face changes the volume half as much as rounding both pieces, which the
        // query names without that face.
        let base = format!(
            "{}\n{}\nvar sketch = newSketch(context, id + \"F5\", {{\"sketchPlane\" : qUnion([{}])}});\n{}skSolve(sketch);\n\
             extrude(context, id + \"F3\", {{\"entities\" : qUnion([qSketchRegion(id + \"F5\", false)]), \
             \"operationType\" : NewBodyOperationType.ADD, \"depth\" : 5 * mm}});",
            rectangle(""),
            extrude("F1", ALL_REGIONS, 5.0),
            extrude_query("CAP_FACE", "FACE", &["E0", "E1", "E2", "E3"], ", \"isStart\" : false"),
            lines(&[
                ("E4", (8.0, 0.0), (12.0, 0.0)),
                ("E5", (12.0, 0.0), (12.0, 10.0)),
                ("E6", (12.0, 10.0), (8.0, 10.0)),
                ("E7", (8.0, 10.0), (8.0, 0.0)),
            ]),
        );
        let top = extrude_query("CAP_FACE", "FACE", &["E0", "E1", "E2", "E3"], ", \"isStart\" : false");
        let split = |disambiguation: &str| {
            format!(
                "makeQuery(id + \"F3.boolean.opBoolean\", \"SPLIT\", FACE, {{{disambiguation}\"derivedFrom\" : {top}}})"
            )
        };
        let side = extrude_query("SWEPT_FACE", "FACE", &["E3"], "");
        let volume = |query: String| {
            let translation = translate(&format!("{base}\n{}", fillet(&[query], 1.0, ""))).expect("translated");
            assert!(translation.result.is_ok(), "{:?}", translation.result.err());
            volumes(&translation)[0]
        };
        let plain = 1000.0 + 4.0 * 10.0 * 5.0;
        let one = volume(split(&format!("\"disambiguationData\" : [TD([{side}])], ")));
        let both = volume(split(""));
        assert!((one - plain).abs() > 1.0, "{one}");
        assert!(
            ((both - plain) - 2.0 * (one - plain)).abs() < 1e-6 * plain,
            "{one} and {both}"
        );
    }

    #[test]
    fn a_split_face_a_blend_edge_runs_into_is_the_piece_beside_the_face_of_its_disambiguation() {
        // A wall across the middle of the top of the block splits it in two pieces, and a chamfer runs along the edge
        // of one of them. The wall has a side at each piece: only the side at that piece names the edge between the
        // chamfer and the top.
        let cap = extrude_query("CAP_EDGE", "EDGE", &["E3"], ", \"isStart\" : false");
        let base = format!(
            "{}\n{}\nvar sketch = newSketch(context, id + \"F5\", {{\"sketchPlane\" : qUnion([{}])}});\n{}skSolve(sketch);\n\
             extrude(context, id + \"F3\", {{\"entities\" : qUnion([qSketchRegion(id + \"F5\", false)]), \
             \"operationType\" : NewBodyOperationType.ADD, \"depth\" : 5 * mm}});\n\
             chamfer(context, id + \"F6\", {{\"entities\" : qUnion([{cap}]), \"width\" : 1 * mm}});",
            rectangle(""),
            extrude("F1", ALL_REGIONS, 5.0),
            extrude_query("CAP_FACE", "FACE", &["E0", "E1", "E2", "E3"], ", \"isStart\" : false"),
            lines(&[
                ("E4", (8.0, 0.0), (12.0, 0.0)),
                ("E5", (12.0, 0.0), (12.0, 10.0)),
                ("E6", (12.0, 10.0), (8.0, 10.0)),
                ("E7", (8.0, 10.0), (8.0, 0.0)),
            ]),
        );
        let top = extrude_query("CAP_FACE", "FACE", &["E0", "E1", "E2", "E3"], ", \"isStart\" : false");
        let targets = |wall: &str| {
            let side = format!(
                "makeQuery(id + \"F3.opExtrude\", \"SWEPT_FACE\", FACE, {{\"disambiguationData\" : \
                 [OSD([sQuery(id + \"F5.wireOp\", EDGE, \"{wall}\")])]}})"
            );
            let piece = format!(
                "makeQuery(id + \"F3.boolean.opBoolean\", \"SPLIT\", FACE, {{\"disambiguationData\" : [TD([{side}])], \
                 \"derivedFrom\" : {top}}})"
            );
            let edge = format!(
                "makeQuery(id + \"F6.opChamfer\", \"BLEND_EDGE\", EDGE, {{\"blendedFrom\" : [{cap}, {piece}], \
                 \"blendedInto\" : [{piece}]}})"
            );
            let other = extrude_query("CAP_EDGE", "EDGE", &["E1"], ", \"isStart\" : false");
            let translation = translate(&format!("{base}\n{}", fillet(&[edge, other], 0.2, ""))).expect("translated");
            let at = translation.part.features().len() - 1;
            let Feature::Fillet(round) = &translation.part.features()[at] else {
                panic!("the last feature is the round");
            };
            round.sets()[0].targets.len()
        };
        assert_eq!(targets("E7"), 2, "the side at the piece of the chamfer");
        assert_eq!(targets("E5"), 1, "the side at the other piece");
    }

    #[test]
    fn a_fillet_that_does_not_allow_the_edges_to_overflow_keeps_them_and_one_that_does_overflows_by_convexity() {
        let base = format!("{}\n{}", rectangle(""), extrude("F1", ALL_REGIONS, 5.0));
        let cap = extrude_query("CAP_EDGE", "EDGE", &["E0"], ", \"isStart\" : false");
        let kept = format!("{base}\n{}", fillet(std::slice::from_ref(&cap), 1.0, ""));
        let allowed = kept.replace("\"allowEdgeOverflow\" : false", "\"allowEdgeOverflow\" : true");
        let left = kept.replace(", \"allowEdgeOverflow\" : false", "");
        for (program, overflow) in [
            (kept, Overflow::KeepEdgeOrFallback),
            (allowed, Overflow::ByConvexity),
            (left, Overflow::ByConvexity),
        ] {
            let translation = translate(&program).expect("translated");
            assert!(translation.result.is_ok(), "{:?}", translation.result.err());
            let Feature::Fillet(fillet) = &translation.part.features()[2] else {
                panic!("the third feature is the fillet");
            };
            assert_eq!(fillet.overflow(), overflow, "{program}");
        }
    }

    #[test]
    fn a_conic_fillet_keeps_its_shoulder_and_a_rho_beside_the_circle_shapes_nothing() {
        let base = format!("{}\n{}", rectangle(""), extrude("F1", ALL_REGIONS, 5.0));
        let cap = extrude_query("CAP_EDGE", "EDGE", &["E0"], ", \"isStart\" : false");
        let round = |more: &str| format!("{base}\n{}", fillet(std::slice::from_ref(&cap), 1.0, more));
        for (more, section) in [
            (
                ", \"crossSection\" : FilletCrossSection.CONIC, \"rho\" : 0.3",
                FilletCrossSection::Conic { rho: 0.3 },
            ),
            (
                ", \"crossSection\" : FilletCrossSection.CONIC",
                FilletCrossSection::Conic { rho: DEFAULT_CONIC_RHO },
            ),
            (
                ", \"crossSection\" : FilletCrossSection.CIRCULAR, \"rho\" : 0.3",
                FilletCrossSection::Circular,
            ),
            ("", FilletCrossSection::Circular),
        ] {
            let translation = translate(&round(more)).expect("translated");
            assert!(translation.result.is_ok(), "{:?}", translation.result.err());
            let Feature::Fillet(fillet) = &translation.part.features()[2] else {
                panic!("the third feature is the fillet");
            };
            assert_eq!(fillet.cross_section(), section, "{more}");
        }
    }

    #[test]
    fn a_fillet_propagates_only_where_the_program_says_so() {
        let base = format!("{}\n{}", rectangle(""), extrude("F1", ALL_REGIONS, 5.0));
        let cap = extrude_query("CAP_EDGE", "EDGE", &["E0"], ", \"isStart\" : false");
        let propagated = format!("{base}\n{}", fillet(std::slice::from_ref(&cap), 1.0, ""));
        let left = propagated.replace("\"tangentPropagation\" : true, ", "");
        for (program, propagate) in [(propagated, true), (left, false)] {
            let translation = translate(&program).expect("translated");
            assert!(translation.result.is_ok(), "{:?}", translation.result.err());
            let Feature::Fillet(fillet) = &translation.part.features()[2] else {
                panic!("the third feature is the fillet");
            };
            assert_eq!(fillet.propagate(), propagate, "{program}");
            // The tangential edges of a program are those of the body before the feature.
            let expected = if propagate {
                Propagation::BodyAsGiven
            } else {
                Propagation::None
            };
            assert_eq!(fillet.propagation(), expected, "{program}");
        }
    }

    #[test]
    fn a_fillet_passes_over_a_smooth_edge_named_among_others_and_refuses_one_named_alone() {
        // A line running tangentially into a half circle at (20, 0): the swept edge between them is smooth.
        let sketch = "var sketch = newSketch(context, id + \"F0\", \
             {\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])});\n\
             skLineSegment(sketch, \"E0\", {\"start\": v(0, 0) * mm, \"end\": v(20, 0) * mm});\n\
             skArc(sketch, \"E1\", {\"start\": v(20, 0) * mm, \"mid\": v(25, 5) * mm, \"end\": v(20, 10) * mm});\n\
             skLineSegment(sketch, \"E2\", {\"start\": v(20, 10) * mm, \"end\": v(0, 10) * mm});\n\
             skLineSegment(sketch, \"E3\", {\"start\": v(0, 10) * mm, \"end\": v(0, 0) * mm});\n\
             skSolve(sketch);";
        let base = format!("{sketch}\n{}", extrude("F1", ALL_REGIONS, 5.0));
        let smooth = extrude_query("SWEPT_EDGE", "EDGE", &["E0", "E1"], "");
        let sharp = extrude_query("SWEPT_EDGE", "EDGE", &["E2", "E3"], "");
        let both = format!("{base}\n{}", fillet(&[smooth.clone(), sharp], 1.0, ""));
        let translation = translate(&both).expect("translated");
        assert!(translation.result.is_ok(), "{:?}", translation.result.err());
        let Feature::Fillet(rounded) = &translation.part.features()[2] else {
            panic!("the third feature is the fillet");
        };
        assert_eq!(rounded.references().len(), 1, "the smooth edge is left out");
        let alone = format!("{base}\n{}", fillet(&[smooth], 1.0, ""));
        assert!(translate(&alone).expect("translated").result.is_err());
    }

    /// A chamfer `F2` of the extrude `F1` from the sketch `F0` on the queries `queries`, with `more` among its
    /// parameters.
    fn chamfer(queries: &[String], more: &str) -> String {
        format!(
            "chamfer(context, id + \"F2\", {{\"entities\" : qUnion([{}]){more}}});",
            queries.join(", ")
        )
    }

    /// The measure of the only set of the chamfer that is the third feature of `program`.
    fn chamfer_measure(program: &str) -> ChamferMeasure {
        let translation = translate(program).expect("translated");
        let Feature::Chamfer(chamfer) = &translation.part.features()[2] else {
            panic!("the third feature is the chamfer");
        };
        assert_eq!(chamfer.sets().len(), 1);
        chamfer.sets()[0].measure
    }

    #[test]
    fn a_chamfer_keeps_the_measure_it_is_written_as() {
        let base = format!("{}\n{}", rectangle(""), extrude("F1", ALL_REGIONS, 5.0));
        let cap = extrude_query("CAP_EDGE", "EDGE", &["E0"], ", \"isStart\" : false");
        for (more, measure) in [
            (", \"width\" : 1 * mm", ChamferMeasure::Equal { width: 1.0 }),
            (
                ", \"chamferType\" : ChamferType.EQUAL_OFFSETS, \"width\" : 1 * mm",
                ChamferMeasure::Equal { width: 1.0 },
            ),
            // Equal lengths along the faces are not equal offsets at an edge that is not right-angled, so they stay
            // lengths; they have no side, so `oppositeDirection` changes nothing.
            (
                ", \"chamferType\" : ChamferType.TWO_OFFSETS, \"width1\" : 1 * mm, \"width2\" : 1 * mm, \
                 \"oppositeDirection\" : true",
                ChamferMeasure::TwoOffsets {
                    first: 1.0,
                    second: 1.0,
                    flip: false,
                },
            ),
            (
                ", \"chamferType\" : ChamferType.OFFSET_ANGLE, \"width\" : 1 * mm, \"angle\" : 45 * degree, \
                 \"oppositeDirection\" : true",
                ChamferMeasure::Equal { width: 1.0 },
            ),
        ] {
            let program = format!("{base}\n{}", chamfer(std::slice::from_ref(&cap), more));
            assert_eq!(chamfer_measure(&program), measure, "{more}");
        }
    }

    /// The chamfer of `program`, the third feature: per set its measure and the names of its edges.
    fn chamfer_sets_of(program: &str) -> Vec<(ChamferMeasure, usize)> {
        let translation = translate(program).expect("translates");
        let Feature::Chamfer(chamfer) = &translation.part.features()[2] else {
            panic!("the third feature is the chamfer");
        };
        chamfer.sets().iter().map(|s| (s.measure, s.targets.len())).collect()
    }

    #[test]
    fn a_cap_edge_measures_from_the_left_of_it_and_a_swept_edge_from_the_right() {
        let base = format!("{}\n{}", rectangle(""), extrude("F1", ALL_REGIONS, 5.0));
        let cap = extrude_query("CAP_EDGE", "EDGE", &["E0"], ", \"isStart\" : false");
        let swept = extrude_query("SWEPT_EDGE", "EDGE", &["E0", "E1"], "");
        let two = ", \"chamferType\" : ChamferType.TWO_OFFSETS, \"width1\" : 1 * mm, \"width2\" : 2 * mm";
        let flip_of = |query: &str, more: &str| {
            let sets = chamfer_sets_of(&format!("{base}\n{}", chamfer(&[query.to_string()], more)));
            assert_eq!(sets.len(), 1, "one edge, one set");
            let ChamferMeasure::TwoOffsets { first, second, flip } = sets[0].0 else {
                panic!("two offsets");
            };
            assert_eq!((first, second), (1.0, 2.0));
            flip
        };
        let opposite = format!("{two}, \"oppositeDirection\" : true");
        // The first face left of a cap edge is its flip; the option swaps it, and so does a swept edge.
        assert!(flip_of(&cap, two));
        assert!(!flip_of(&cap, &opposite));
        assert!(!flip_of(&swept, two));
        assert!(flip_of(&swept, &opposite));
        let angle = ", \"chamferType\" : ChamferType.OFFSET_ANGLE, \"width\" : 1 * mm, \"angle\" : 30 * degree";
        let sets = chamfer_sets_of(&format!("{base}\n{}", chamfer(std::slice::from_ref(&cap), angle)));
        assert!(
            matches!(sets[0].0, ChamferMeasure::OffsetAngle { flip: true, .. }),
            "{sets:?}"
        );
    }

    #[test]
    fn edges_of_one_cap_keep_it_as_their_first_face_whatever_their_direction() {
        let base = format!("{}\n{}", rectangle(""), extrude("F1", ALL_REGIONS, 5.0));
        let queries: Vec<String> = ["E0", "E1", "E2", "E3"]
            .iter()
            .map(|e| extrude_query("CAP_EDGE", "EDGE", &[e], ", \"isStart\" : false"))
            .collect();
        let two = ", \"chamferType\" : ChamferType.TWO_OFFSETS, \"width1\" : 1 * mm, \"width2\" : 0.5 * mm";
        let program = format!("{base}\n{}", chamfer(&queries, two));
        let translation = translate(&program).expect("translates");
        translation.result.as_ref().expect("the chamfer builds");
        // Every edge keeps the face of the first one as its first, although their directions differ. With 1 mm on the
        // cap and 0.5 mm down the sides: a box of 20 × 10 × 4.5 mm below a frustum 0.5 mm high up to 18 × 8 mm, by the
        // formula of the prismatoid. With the numbers on the other faces it would be 985.33 mm³.
        let state = translation.part.current();
        let volume = state
            .world()
            .body(state.bodies()[0])
            .mass_properties(1e-6)
            .expect("converges")
            .volume;
        let expected = 20.0 * 10.0 * 4.5 + 0.5 / 6.0 * (20.0 * 10.0 + 18.0 * 8.0 + 4.0 * 19.0 * 9.0);
        assert!((volume - expected).abs() < 1e-3, "{volume} against {expected}");
    }

    #[test]
    fn a_cap_named_as_a_whole_is_the_first_face_as_at_its_first_edge() {
        let base = format!("{}\n{}", rectangle(""), extrude("F1", ALL_REGIONS, 5.0));
        let cap = extrude_query("CAP_FACE", "FACE", &["E0"], ", \"isStart\" : false");
        let volume_of = |more: &str| {
            let program = format!("{base}\n{}", chamfer(std::slice::from_ref(&cap), more));
            let translation = translate(&program).expect("translates");
            translation.result.as_ref().expect("the chamfer builds");
            let state = translation.part.current();
            state
                .world()
                .body(state.bodies()[0])
                .mass_properties(1e-6)
                .expect("converges")
                .volume
        };
        let two = ", \"chamferType\" : ChamferType.TWO_OFFSETS, \"width1\" : 1 * mm, \"width2\" : 0.5 * mm";
        // 1 mm on the cap and 0.5 mm down the sides, as the formula of the prismatoid has it for all four edges of the
        // cap named one by one; with the numbers swapped 0.5 mm on the cap and 1 mm down the sides.
        let on_the_cap = 20.0 * 10.0 * 4.5 + 0.5 / 6.0 * (20.0 * 10.0 + 18.0 * 8.0 + 4.0 * 19.0 * 9.0);
        let swapped = 20.0 * 10.0 * 4.0 + 1.0 / 6.0 * (20.0 * 10.0 + 19.0 * 9.0 + 4.0 * 19.5 * 9.5);
        let plain = volume_of(two);
        let opposite = volume_of(&format!("{two}, \"oppositeDirection\" : true"));
        assert!((plain - on_the_cap).abs() < 1e-3, "{plain} against {on_the_cap}");
        assert!((opposite - swapped).abs() < 1e-3, "{opposite} against {swapped}");
    }

    #[test]
    fn a_chord_around_a_tangent_rim_is_the_same_whichever_way_its_entities_run() {
        // A stadium of two lines 10 long at y = 0 and y = 10 and two half circles of radius 5, with 1 mm on the cap and
        // 0.5 mm down the side, in the chain of its tangent edges: the prism below and the frustum up to the outline
        // 1 mm further in, by the formula of the prismatoid. In the first program every entity runs around the rim the
        // same way, in the second the arcs and the other line run against the first line, as sketches do.
        let area = |r: f64| 10.0 * 2.0 * r + std::f64::consts::PI * r * r;
        let expected = area(5.0) * 4.5 + 0.5 / 6.0 * (area(5.0) + area(4.0) + 4.0 * area(4.5));
        let around = [
            "skLineSegment(sketch, \"E0\", {\"start\": v(0, 0) * mm, \"end\": v(10, 0) * mm});",
            "skArc(sketch, \"E1\", {\"start\": v(10, 0) * mm, \"mid\": v(15, 5) * mm, \"end\": v(10, 10) * mm});",
            "skLineSegment(sketch, \"E2\", {\"start\": v(10, 10) * mm, \"end\": v(0, 10) * mm});",
            "skArc(sketch, \"E3\", {\"start\": v(0, 10) * mm, \"mid\": v(-5, 5) * mm, \"end\": v(0, 0) * mm});",
        ];
        let against = [
            around[0],
            "skArc(sketch, \"E1\", {\"start\": v(10, 10) * mm, \"mid\": v(15, 5) * mm, \"end\": v(10, 0) * mm});",
            "skLineSegment(sketch, \"E2\", {\"start\": v(0, 10) * mm, \"end\": v(10, 10) * mm});",
            "skArc(sketch, \"E3\", {\"start\": v(0, 0) * mm, \"mid\": v(-5, 5) * mm, \"end\": v(0, 10) * mm});",
        ];
        let cap = extrude_query("CAP_FACE", "FACE", &["E0"], ", \"isStart\" : false");
        let two = ", \"chamferType\" : ChamferType.TWO_OFFSETS, \"width1\" : 1 * mm, \"width2\" : 0.5 * mm";
        for entities in [around, against] {
            let program = format!(
                "var sketch = newSketch(context, id + \"F0\", \
                 {{\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])}});\n{}\nskSolve(sketch);\n{}\n{}",
                entities.join("\n"),
                extrude("F1", ALL_REGIONS, 5.0),
                chamfer(std::slice::from_ref(&cap), two),
            );
            let translation = translate(&program).expect("translates");
            translation.result.as_ref().expect("the chamfer builds");
            let state = translation.part.current();
            let volume = state
                .world()
                .body(state.bodies()[0])
                .mass_properties(1e-6)
                .expect("converges")
                .volume;
            assert!((volume - expected).abs() < 1e-3, "{volume} against {expected}");
        }
    }

    #[test]
    fn a_chamfer_with_a_side_that_names_a_side_face_is_unsupported() {
        let base = format!("{}\n{}", rectangle(""), extrude("F1", ALL_REGIONS, 5.0));
        let side = extrude_query("SWEPT_FACE", "FACE", &["E0"], "");
        let two = ", \"chamferType\" : ChamferType.TWO_OFFSETS, \"width1\" : 1 * mm, \"width2\" : 2 * mm";
        let program = format!("{base}\n{}", chamfer(&[side], two));
        assert!(matches!(
            translate(&program).map(|_| ()),
            Err(TranslationError::Unsupported(reason)) if reason == "chamfer side of a face"
        ));
    }

    #[test]
    fn a_chamfer_refuses_what_it_does_not_know_and_propagates_only_where_the_program_says_so() {
        let base = format!("{}\n{}", rectangle(""), extrude("F1", ALL_REGIONS, 5.0));
        let cap = extrude_query("CAP_EDGE", "EDGE", &["E0"], ", \"isStart\" : false");
        let unknown = format!(
            "{base}\n{}",
            chamfer(
                std::slice::from_ref(&cap),
                ", \"width\" : 1 * mm, \"directionOverride\" : true"
            )
        );
        assert_eq!(
            translate(&unknown).err(),
            Some(TranslationError::Unsupported(
                "chamfer directionOverride true".to_string()
            ))
        );
        let kind = format!(
            "{base}\n{}",
            chamfer(
                std::slice::from_ref(&cap),
                ", \"chamferType\" : ChamferType.OTHER, \"width\" : 1 * mm"
            )
        );
        assert_eq!(
            translate(&kind).err(),
            Some(TranslationError::Unsupported(
                "chamfer chamferType ChamferType.OTHER".to_string()
            ))
        );
        for (more, propagate) in [("", false), (", \"tangentPropagation\" : true", true)] {
            let program = format!(
                "{base}\n{}",
                chamfer(std::slice::from_ref(&cap), &format!(", \"width\" : 1 * mm{more}"))
            );
            let translation = translate(&program).expect("translated");
            let Feature::Chamfer(cut) = &translation.part.features()[2] else {
                panic!("the third feature is the chamfer");
            };
            assert_eq!(cut.propagate(), propagate, "{program}");
        }
    }

    #[test]
    fn a_query_that_names_nothing_drops_out_of_the_union_of_a_chamfer() {
        let base = format!("{}\n{}", rectangle(""), extrude("F1", ALL_REGIONS, 5.0));
        let cap = extrude_query("CAP_EDGE", "EDGE", &["E0"], ", \"isStart\" : false");
        let nothing = extrude_query("SWEPT_EDGE", "EDGE", &["E0", "E2"], "");
        let both = format!("{base}\n{}", chamfer(&[nothing.clone(), cap], ", \"width\" : 1 * mm"));
        let translation = translate(&both).expect("translated");
        let Feature::Chamfer(cut) = &translation.part.features()[2] else {
            panic!("the third feature is the chamfer");
        };
        assert_eq!(cut.sets()[0].targets.len(), 1);
        assert!(matches!(
            translate(&format!("{base}\n{}", chamfer(&[nothing], ", \"width\" : 1 * mm"))).err(),
            Some(TranslationError::Query(_))
        ));
    }

    /// The program of a block and the blend `f` as `F2`, with `op_parameter` for its size, on the cap edge of `E0`.
    fn blended_cap(f: &str, op_parameter: &str) -> String {
        let cap = extrude_query("CAP_EDGE", "EDGE", &["E0"], ", \"isStart\" : false");
        format!(
            "{}\n{}\n{f}(context, id + \"F2\", {{\"entities\" : qUnion([{cap}]), {op_parameter}}});",
            rectangle(""),
            extrude("F1", ALL_REGIONS, 5.0)
        )
    }

    /// A round of radius 0.2 as `F3` on `query`, which names something of the blend before it.
    fn round_after(query: &str) -> String {
        format!("fillet(context, id + \"F3\", {{\"entities\" : qUnion([{query}]), \"radius\" : 0.2 * mm}});")
    }

    #[test]
    fn a_blend_edge_names_the_contact_of_the_blend_on_the_face_it_runs_into() {
        for (f, op, parameter) in [
            ("chamfer", "opChamfer", "\"width\" : 1 * mm"),
            ("fillet", "opFillet", "\"radius\" : 1 * mm"),
        ] {
            let cap = extrude_query("CAP_EDGE", "EDGE", &["E0"], ", \"isStart\" : false");
            let top = extrude_query("CAP_FACE", "FACE", &["E0", "E1", "E2", "E3"], ", \"isStart\" : false");
            let wall = extrude_query("SWEPT_FACE", "FACE", &["E0"], "");
            for (into, other) in [(&top, &wall), (&wall, &top)] {
                let query = format!(
                    "makeQuery(id + \"F2.{op}\", \"BLEND_EDGE\", EDGE, {{\"blendedFrom\" : [{cap}, {into}], \
                     \"blendedInto\" : [{into}]}})"
                );
                let program = format!("{}\n{}", blended_cap(f, parameter), round_after(&query));
                let translation = translate(&program).expect("translated");
                let at = translation.part.features().len() - 1;
                let Feature::Fillet(round) = &translation.part.features()[at] else {
                    panic!("the last feature is the round");
                };
                assert_eq!(round.sets()[0].targets.len(), 1, "{f}");
                let state = translation.part.state_before(at).expect("the state before the round");
                let Some(Located::Edge(edge)) = state.locate(round.sets()[0].targets[0].name()) else {
                    panic!("an edge");
                };
                let faces: Vec<Name> = state
                    .world()
                    .edge(edge)
                    .lanes()
                    .map(|l| l.face().name().clone())
                    .collect();
                assert!(
                    faces
                        .iter()
                        .any(|n| matches!(n.body(), NameBody::Created { role: Token::Blend, .. })),
                    "{f}: one side is the blend"
                );
                let other_named = |query: &String| -> bool {
                    let token = if query == &wall { Token::Side } else { Token::End };
                    faces
                        .iter()
                        .any(|n| matches!(n.body(), NameBody::Created { role, .. } if *role == token))
                };
                assert!(other_named(into), "{f}: the other side is the face it runs into");
                assert!(
                    !other_named(other),
                    "{f}: and not the face on the other side of the blend"
                );
            }
        }
    }

    #[test]
    fn a_blend_edge_into_nothing_names_where_two_bands_of_a_corner_meet() {
        let bottom = extrude_query("CAP_EDGE", "EDGE", &["E0"], ", \"isStart\" : false");
        let left = extrude_query("CAP_EDGE", "EDGE", &["E1"], ", \"isStart\" : false");
        let blend = format!(
            "{}\n{}\nchamfer(context, id + \"F2\", {{\"entities\" : qUnion([{bottom}, {left}]), \"width\" : 1 * mm}});",
            rectangle(""),
            extrude("F1", ALL_REGIONS, 5.0)
        );
        let query = format!(
            "makeQuery(id + \"F2.opChamfer\", \"BLEND_EDGE\", EDGE, {{\"blendedFrom\" : [{bottom}, {left}], \
             \"blendedInto\" : []}})"
        );
        let translation = translate(&format!("{blend}\n{}", round_after(&query))).expect("translated");
        let at = translation.part.features().len() - 1;
        let Feature::Fillet(round) = &translation.part.features()[at] else {
            panic!("the last feature is the round");
        };
        assert_eq!(round.sets()[0].targets.len(), 1);
        let state = translation.part.state_before(at).expect("the state before the round");
        let Some(Located::Edge(edge)) = state.locate(round.sets()[0].targets[0].name()) else {
            panic!("an edge");
        };
        assert!(
            state
                .world()
                .edge(edge)
                .lanes()
                .all(|l| matches!(l.face().name().body(), NameBody::Created { role: Token::Blend, .. })),
            "both sides are bands of the chamfer"
        );
    }

    #[test]
    fn a_blend_edge_told_by_an_order_is_unsupported() {
        let cap = extrude_query("CAP_EDGE", "EDGE", &["E0"], ", \"isStart\" : false");
        let top = extrude_query("CAP_FACE", "FACE", &["E0", "E1", "E2", "E3"], ", \"isStart\" : false");
        let query = format!(
            "makeQuery(id + \"F2.opChamfer\", \"BLEND_EDGE\", EDGE, {{\"disambiguationData\" : [OD(0.0)], \
             \"blendedFrom\" : [{cap}, {top}], \"blendedInto\" : [{top}]}})"
        );
        let program = format!(
            "{}\n{}",
            blended_cap("chamfer", "\"width\" : 1 * mm"),
            round_after(&query)
        );
        assert_eq!(
            translate(&program).err(),
            Some(TranslationError::Unsupported(
                "blend edge disambiguation OD".to_string()
            ))
        );
    }

    #[test]
    fn a_blend_face_names_the_blend_of_the_edge_of_its_walls() {
        for (f, op, parameter) in [
            ("chamfer", "opChamfer", "\"width\" : 1 * mm"),
            ("fillet", "opFillet", "\"radius\" : 1 * mm"),
        ] {
            let query = format!(
                "makeQuery(id + \"F2.{op}\", \"BLEND_FACE\", FACE, {{\"disambiguationData\" : \
                 [OSD([sQuery(id + \"F0.wireOp\", EDGE, \"E0\")])]}})"
            );
            let program = format!("{}\n{}", blended_cap(f, parameter), round_after(&query));
            let translation = translate(&program).expect("translated");
            let at = translation.part.features().len() - 1;
            let Feature::Fillet(round) = &translation.part.features()[at] else {
                panic!("the last feature is the round");
            };
            assert_eq!(round.sets()[0].targets.len(), 1, "{f}");
            assert!(matches!(
                round.sets()[0].targets[0].name().body(),
                NameBody::Created { role: Token::Blend, .. }
            ));
            let other = query.replace("\"E0\"", "\"E1\"");
            let program = format!("{}\n{}", blended_cap(f, parameter), round_after(&other));
            assert!(
                matches!(translate(&program).err(), Some(TranslationError::Query(_))),
                "{f}: the blend of another wall does not exist"
            );
        }
    }

    /// The block `F1` of the rectangle of `F0` with a square boss `F3` from the sketch `F2` on its end face, added.
    fn block_with_a_boss() -> String {
        let top = extrude_query("CAP_FACE", "FACE", &["E0", "E1", "E2", "E3"], ", \"isStart\" : false");
        format!(
            "{}\n{}\nvar sketch = newSketch(context, id + \"F2\", {{\"sketchPlane\" : qUnion([{top}])}});\n\
             skLineSegment(sketch, \"E5\", {{\"start\": v(5, 2) * mm, \"end\": v(12, 2) * mm}});\n\
             skLineSegment(sketch, \"E6\", {{\"start\": v(12, 2) * mm, \"end\": v(12, 7) * mm}});\n\
             skLineSegment(sketch, \"E7\", {{\"start\": v(12, 7) * mm, \"end\": v(5, 7) * mm}});\n\
             skLineSegment(sketch, \"E8\", {{\"start\": v(5, 7) * mm, \"end\": v(5, 2) * mm}});\n\
             skSolve(sketch);\n\
             extrude(context, id + \"F3\", {{\"entities\" : qUnion([qSketchRegion(id + \"F2\", true)]), \
             \"depth\" : 3 * mm, \"operationType\" : NewBodyOperationType.ADD}});",
            rectangle(""),
            extrude("F1", ALL_REGIONS, 5.0)
        )
    }

    /// The query of the cap edge of the boss of [`block_with_a_boss`] from the entity `entity`, at its start or its
    /// end.
    fn boss_cap(entity: &str, start: bool) -> String {
        format!(
            "makeQuery(id + \"F3.opExtrude\", \"CAP_EDGE\", EDGE, {{\"disambiguationData\" : \
             [OSD([sQuery(id + \"F2.wireOp\", EDGE, \"{entity}\")])], \"isStart\" : {start}}})"
        )
    }

    /// A fillet `F4` of radius 0.5 on `queries`.
    fn round_of_a_boss(queries: &[String]) -> String {
        format!(
            "fillet(context, id + \"F4\", {{\"entities\" : qUnion([{}]), \"radius\" : 0.5 * mm}});",
            queries.join(", ")
        )
    }

    #[test]
    fn a_merge_leaves_out_an_edge_of_a_feature_the_program_lacks() {
        let base = format!("{}\n{}", rectangle(""), extrude("F1", ALL_REGIONS, 5.0));
        let top = extrude_query("CAP_EDGE", "EDGE", &["E0"], ", \"isStart\" : false");
        let lacked = top.replace("F1.opExtrude", "F76PT.opExtrude");
        let merge = format!(
            "makeQuery(id + \"F76PT.boolean.opBoolean\", \"MERGE\", EDGE, {{\"derivedFrom\" : [{top}, {lacked}]}})"
        );
        let translation = translate(&format!("{base}\n{}", fillet(&[merge], 1.0, ""))).expect("translated");
        assert!(translation.result.is_ok(), "{:?}", translation.result.err());
        let spandrel = 1.0 - std::f64::consts::PI / 4.0;
        assert_volumes(&translation, &[1000.0 - spandrel * 20.0]);
    }

    #[test]
    fn a_union_that_names_only_a_cap_an_added_tool_lost_names_the_foot_of_its_wall() {
        let program = format!("{}\n{}", block_with_a_boss(), round_of_a_boss(&[boss_cap("E5", true)]));
        let translation = translate(&program).expect("translated");
        let at = translation.part.features().len() - 1;
        let Feature::Fillet(round) = &translation.part.features()[at] else {
            panic!("the last feature is the round");
        };
        assert_eq!(round.sets()[0].targets.len(), 1);
        let state = translation.part.state_before(at).expect("the state before the round");
        let Some(Located::Edge(edge)) = state.locate(round.sets()[0].targets[0].name()) else {
            panic!("an edge");
        };
        let faces: Vec<String> = state
            .world()
            .edge(edge)
            .lanes()
            .map(|l| l.face().name().to_text())
            .collect();
        assert!(faces.iter().any(|f| f.starts_with("Extrude 2 · Side")), "{faces:?}");
        assert!(faces.iter().any(|f| f.starts_with("Extrude 1 · End")), "{faces:?}");
    }

    #[test]
    fn a_split_of_a_cap_an_added_tool_lost_names_the_foot_of_its_wall_too() {
        let split = format!(
            "makeQuery(id + \"F3.boolean.opBoolean\", \"SPLIT\", EDGE, {{\"derivedFrom\" : {}}})",
            boss_cap("E5", true)
        );
        let program = format!("{}\n{}", block_with_a_boss(), round_of_a_boss(&[split]));
        let translation = translate(&program).expect("translated");
        let Feature::Fillet(round) = translation.part.features().last().expect("features") else {
            panic!("the last feature is the round");
        };
        assert_eq!(round.sets()[0].targets.len(), 1);
    }

    #[test]
    fn a_wall_named_by_its_line_and_one_lying_on_it_is_the_wall_of_its_line() {
        let on = rectangle("skLineSegment(sketch, \"E4\", {\"start\": v(0, 0) * mm, \"end\": v(10, 0) * mm});");
        let wall = extrude_query("SWEPT_FACE", "FACE", &["E0", "E4"], "");
        let program = format!(
            "{on}\n{}\n{}",
            extrude("F1", ALL_REGIONS, 5.0),
            fillet(&[wall], 1.0, "")
        );
        let translation = translate(&program).expect("translated");
        assert!(matches!(translation.part.features().last(), Some(Feature::Fillet(_))));
    }

    #[test]
    fn a_union_that_names_only_a_cap_of_a_tool_that_removes_fails() {
        let program = format!("{}\n{}", block_with_a_boss(), round_of_a_boss(&[boss_cap("E5", true)]))
            .replace("NewBodyOperationType.ADD", "NewBodyOperationType.REMOVE");
        assert!(matches!(translate(&program).err(), Some(TranslationError::Query(_))));
    }

    #[test]
    fn a_cap_the_boolean_took_stays_nothing_beside_a_query_that_names_something() {
        // The other query names an edge: the union is what the program names, as before.
        let queries = [boss_cap("E5", true), boss_cap("E6", false)];
        let program = format!("{}\n{}", block_with_a_boss(), round_of_a_boss(&queries));
        let translation = translate(&program).expect("translated");
        let Feature::Fillet(round) = translation.part.features().last().expect("features") else {
            panic!("the last feature is the round");
        };
        assert_eq!(round.sets()[0].targets.len(), 1);
    }

    #[test]
    fn a_query_of_a_feature_or_an_entity_the_program_lacks_names_nothing() {
        let base = format!("{}\n{}", rectangle(""), extrude("F1", ALL_REGIONS, 5.0));
        let cap = extrude_query("CAP_EDGE", "EDGE", &["E0"], ", \"isStart\" : false");
        let no_feature = cap.replace("F1.opExtrude", "F76PT.opExtrude");
        let no_entity = extrude_query("SWEPT_FACE", "FACE", &["yO3e"], "");
        for absent in [no_feature, no_entity] {
            let both = format!("{base}\n{}", fillet(&[absent.clone(), cap.clone()], 1.0, ""));
            let translation = translate(&both).expect("translated");
            let Feature::Fillet(round) = &translation.part.features()[2] else {
                panic!("the third feature is the fillet");
            };
            assert_eq!(round.sets()[0].targets.len(), 1, "{absent}");
            assert!(
                matches!(
                    translate(&format!("{base}\n{}", fillet(std::slice::from_ref(&absent), 1.0, ""))).err(),
                    Some(TranslationError::Query(_))
                ),
                "alone it names nothing: {absent}"
            );
        }
    }

    #[test]
    fn an_edge_query_of_a_kind_the_kernel_lacks_is_unsupported() {
        let base = format!("{}\n{}", rectangle(""), extrude("F1", ALL_REGIONS, 5.0));
        // A tweak edge of a hollow, which the kernel names by no rule of the translation.
        let tweak = "makeQuery(id + \"F1.opShell\", \"TWEAK_EDGE\", EDGE, {\"derivedFrom\" : []})".to_string();
        assert!(matches!(
            translate(&format!("{base}\n{}", fillet(&[tweak], 1.0, ""))).err(),
            Some(TranslationError::Unsupported(reason)) if reason.contains("TWEAK_EDGE")
        ));
    }

    #[test]
    fn what_the_kernel_lacks_is_unsupported_and_a_broken_program_fails() {
        let draft = format!("{}\ndraft(context, id + \"F1\", {{}});", rectangle(""));
        assert_eq!(
            translate(&draft).err(),
            Some(TranslationError::Unsupported("draft".to_string()))
        );
        let base = format!("{}\n{}", rectangle(""), extrude("F1", ALL_REGIONS, 5.0));
        let cap = extrude_query("CAP_EDGE", "EDGE", &["E0"], ", \"isStart\" : false");
        for (more, reason) in [
            (
                ", \"crossSection\" : FilletCrossSection.CURVATURE",
                "fillet crossSection FilletCrossSection.CURVATURE",
            ),
            (", \"isVariable\" : true", "fillet isVariable true"),
        ] {
            let program = format!("{base}\n{}", fillet(std::slice::from_ref(&cap), 1.0, more));
            assert_eq!(
                translate(&program).err(),
                Some(TranslationError::Unsupported(reason.to_string()))
            );
        }
        // A blind bound ends at no object an offset could move: the switch changes nothing, as the general case
        // without it.
        let blind = |switch: &str| {
            format!(
                "{}\nextrude(context, id + \"F1\", {{\"entities\" : {ALL_REGIONS}, \"depth\" : 5 * mm{switch}}});",
                rectangle("")
            )
        };
        // On the model, the default domain, the operation on the flat pattern changes nothing; on the flat pattern the
        // extrude is unsupported.
        let on_model = translate(&blind(
            ", \"domain\" : OperationDomain.MODEL, \"flatOperationType\" : FlatOperationType.REMOVE",
        ))
        .expect("translated");
        assert_volumes(&on_model, &[20.0 * 10.0 * 5.0]);
        assert_eq!(
            translate(&blind(", \"domain\" : OperationDomain.FLAT")).err(),
            Some(TranslationError::Unsupported(
                "extrude domain OperationDomain.FLAT".to_string()
            ))
        );
        let with_switch = translate(&blind(", \"hasOffset\" : true, \"offsetDistance\" : 1 * mm")).expect("translated");
        assert_volumes(&with_switch, &volumes(&translate(&blind("")).expect("translated")));
        assert_volumes(&with_switch, &[20.0 * 10.0 * 5.0]);
        let unsolved = rectangle("").replace("skSolve(sketch);", "");
        assert_eq!(
            translate(&unsolved).err(),
            Some(TranslationError::Syntax("a sketch without skSolve".to_string()))
        );
        // A sketch that does not exist has no regions, and an extrude without regions fails.
        let no_sketch = extrude("F1", "qUnion([qSketchRegion(id + \"F9\", false)])", 5.0);
        assert_eq!(
            translate(&no_sketch).err(),
            Some(TranslationError::Query("a region: qUnion".to_string()))
        );
    }

    /// The rectangle 20 × 10 of the sketch `F0` on Top with the construction line `E4` along x at y = −5, the axis of
    /// the revolves below: the rectangle turns about it between the radii 5 and 15 over the length 20.
    fn beside_axis() -> String {
        rectangle(
            "skLineSegment(sketch, \"E4\", {\"start\": v(0, -5) * mm, \"end\": v(20, -5) * mm, \"construction\": \
             true});",
        )
    }

    /// The query of the line `entity` of the sketch `F0`.
    fn line(entity: &str) -> String {
        format!("sQuery(id + \"F0.wireOp\", EDGE, \"{entity}\")")
    }

    /// A revolve `id` of the regions `entities` about the axis `axis` with the further parameters `more`.
    fn revolve(id: &str, entities: &str, axis: &str, more: &str) -> String {
        format!(
            "revolve(context, id + \"{id}\", {{\"entities\" : {entities}, \"axis\" : qUnion([{axis}]), \
             \"revolveType\" : {more}}});"
        )
    }

    /// A disc of radius 50 and height 10 from the circle `E0`, a ring of the radii 20 and 30 and height 5 added on its
    /// cap, a sketch on the piece of the cap beside the side of the ring from `neighbour` with a circle of radius 25,
    /// and a removal of what that circle bounds through the disc.
    fn cut_on_a_piece_of_a_split_cap(neighbour: &str) -> String {
        let cap = extrude_query("CAP_FACE", "FACE", &["E0"], ", \"isStart\" : false");
        format!(
            "var sketch = newSketch(context, id + \"F0\", \
             {{\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])}});\n\
             skCircle(sketch, \"E0\", {{\"center\": v(0, 0) * mm, \"radius\": 50 * mm}});\n\
             skSolve(sketch);\n{}\n\
             var sketch = newSketch(context, id + \"F2\", {{\"sketchPlane\" : qUnion([{cap}])}});\n\
             skCircle(sketch, \"E5\", {{\"center\": v(0, 0) * mm, \"radius\": 30 * mm}});\n\
             skCircle(sketch, \"E6\", {{\"center\": v(0, 0) * mm, \"radius\": 20 * mm}});\n\
             skSolve(sketch);\n\
             extrude(context, id + \"F3\", {{\"entities\" : {}, \"operationType\" : NewBodyOperationType.ADD, \
             \"depth\" : 5 * mm}});\n\
             var sketch = newSketch(context, id + \"F4\", {{\"sketchPlane\" : qUnion([makeQuery(id + \
             \"F3.boolean.opBoolean\", \"SPLIT\", FACE, {{\"disambiguationData\" : [TD([makeQuery(id + \"F3.opExtrude\", \
             \"SWEPT_FACE\", FACE, {{\"disambiguationData\" : [OSD([sQuery(id + \"F2.wireOp\", EDGE, \"{neighbour}\")])]}})])], \
             \"derivedFrom\" : {cap}}})])}});\n\
             skCircle(sketch, \"E7\", {{\"center\": v(0, 0) * mm, \"radius\": 25 * mm}});\n\
             skSolve(sketch);\n\
             extrude(context, id + \"F5\", {{\"entities\" : {}, \"operationType\" : NewBodyOperationType.REMOVE, \
             \"oppositeDirection\" : true, \"depth\" : 15 * mm}});",
            extrude("F1", ALL_REGIONS, 10.0),
            imprint_of_f2("E5", 1.0),
            imprint_of_f2("E7", 1.0).replace("F2.", "F4."),
        )
    }

    #[test]
    fn a_split_face_is_the_piece_beside_the_face_its_query_names() {
        use std::f64::consts::PI;
        // What stays of the disc beside the cut, with the ring on it.
        let rest = PI * (2500.0 - 625.0) * 10.0 + PI * (900.0 - 400.0) * 5.0;
        // On the inner piece, whose edge divides the circle's region: the cut is the ring from 20 to 25 and leaves a
        // core.
        let inner = translate(&cut_on_a_piece_of_a_split_cap("E6")).expect("resolves");
        assert!(inner.result.is_ok());
        assert_volumes(&inner, &[PI * 400.0 * 10.0, rest]);
        // On the outer piece, the circle lies off the face: the cut is the whole disc inside it.
        let outer = translate(&cut_on_a_piece_of_a_split_cap("E5")).expect("resolves");
        assert!(outer.result.is_ok());
        assert_volumes(&outer, &[rest]);
    }

    #[test]
    fn an_imprint_on_the_rim_of_a_revolve_runs_against_the_turn_about_the_axis() {
        // A tube of the radii 5 and 8 from x = 0 to 20, turned about the line E0, with a sketch on either of its ends:
        // a circle on the inner rim and one beyond the outer rim. The rim runs against the right hand about the line,
        // so the ring on the end lies on the left of the rim where the normal of the sketch is along the line.
        const INNER: f64 = 5.0;
        const OUTER: f64 = 8.0;
        const LENGTH: f64 = 20.0;
        let tube = std::f64::consts::PI * (OUTER * OUTER - INNER * INNER);
        let disc = std::f64::consts::PI * INNER * INNER;
        for (start, end) in [(0.0, LENGTH), (LENGTH, 0.0)] {
            let base = format!(
                "var sketch = newSketch(context, id + \"F0\", \
                 {{\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Front.planeOp\"), FACE)])}});\n\
                 skLineSegment(sketch, \"E0\", {{\"start\": v({start:?}, 0) * mm, \"end\": v({end:?}, 0) * mm, \
                 \"construction\": true}});\n\
                 skLineSegment(sketch, \"E1\", {{\"start\": v(0, {INNER:?}) * mm, \"end\": v({LENGTH:?}, {INNER:?}) * mm}});\n\
                 skLineSegment(sketch, \"E2\", {{\"start\": v(0, {OUTER:?}) * mm, \"end\": v({LENGTH:?}, {OUTER:?}) * mm}});\n\
                 skLineSegment(sketch, \"E3\", {{\"start\": v(0, {INNER:?}) * mm, \"end\": v(0, {OUTER:?}) * mm}});\n\
                 skLineSegment(sketch, \"E4\", {{\"start\": v({LENGTH:?}, {INNER:?}) * mm, \"end\": v({LENGTH:?}, {OUTER:?}) * mm}});\n\
                 skSolve(sketch);\n{}",
                revolve("F1", ALL_REGIONS, &line("E0"), "RevolveType.FULL")
            );
            // The end at x = 0 has its normal along -x, the one at x = 20 along +x.
            for (end_entity, normal_along_x) in [("E3", false), ("E4", true)] {
                let along_axis = normal_along_x == (end > start);
                let plane = extrude_query("SWEPT_FACE", "FACE", &[end_entity], "").replace("opExtrude", "opRevolve");
                for (sense, ring) in [(1.0, along_axis), (-1.0, !along_axis)] {
                    let sketch = format!(
                        "{base}\nvar sketch = newSketch(context, id + \"F2\", {{\"sketchPlane\" : qUnion([{plane}])}});\n\
                         skCircle(sketch, \"E5\", {{\"center\": v(0, 0) * mm, \"radius\": {INNER:?} * mm}});\n\
                         skCircle(sketch, \"E6\", {{\"center\": v(0, 0) * mm, \"radius\": 12 * mm}});\n\
                         skSolve(sketch);"
                    );
                    let query = imprint_of_f2("E5", sense);
                    let translated = translate(&format!("{sketch}\n{}", extrude("F3", &query, 1.0)))
                        .expect("the query of the rim resolves");
                    assert!(translated.result.is_ok());
                    let tool = if ring { tube } else { disc };
                    assert_volumes(&translated, &[tool, tube * LENGTH]);
                }
            }
        }
    }

    /// The volume of the turn of the rectangle beside its axis by `angle` rad: the ring between the radii 5 and 15.
    fn ring(angle: f64) -> f64 {
        (225.0 - 25.0) / 2.0 * angle * 20.0
    }

    /// The centroid of the only body of the last state of a translation.
    fn centroid(translation: &Translation) -> Vec3 {
        let state = translation.part.current();
        let [body] = state.bodies()[..] else {
            panic!("one body, got {}", state.bodies().len());
        };
        Vec3::from(figures(state.world().body(body)).expect("measurable").centroid)
    }

    #[test]
    fn a_revolve_turns_its_regions_by_the_angles_of_its_type() {
        let pi = std::f64::consts::PI;
        let half = std::f64::consts::FRAC_PI_2;
        for (more, angle) in [
            ("RevolveType.FULL", 2.0 * pi),
            ("RevolveType.ONE_DIRECTION, \"angle\" : 90 * degree", half),
            ("RevolveType.SYMMETRIC, \"angle\" : 180 * degree", pi),
            (
                "RevolveType.TWO_DIRECTIONS, \"angle\" : 90 * degree, \"angleBack\" : 45 * degree",
                0.75 * pi,
            ),
            // Both directions together by a full turn are a full turn.
            (
                "RevolveType.TWO_DIRECTIONS, \"angle\" : 200 * degree, \"angleBack\" : 160 * degree",
                2.0 * pi,
            ),
        ] {
            let program = format!("{}\n{}", beside_axis(), revolve("F1", ALL_REGIONS, &line("E4"), more));
            let translation = translate(&program).unwrap_or_else(|e| panic!("{more}: {e:?}"));
            assert!(translation.result.is_ok(), "{more}: {:?}", translation.result.err());
            assert_volumes(&translation, &[ring(angle)]);
            let Feature::Revolve(feature) = &translation.part.features()[1] else {
                panic!("the second feature is the revolve");
            };
            assert_eq!(
                feature.result(),
                &ProfileResult::Solid(ToolOperation::NewBody),
                "{more}"
            );
        }
        // The axis runs along +x: one direction turns the rectangle up from Top, the opposite direction down, and
        // the symmetric revolve to both sides alike.
        let one = |more: &str| {
            let program = format!(
                "{}\n{}",
                beside_axis(),
                revolve(
                    "F1",
                    ALL_REGIONS,
                    &line("E4"),
                    &format!("RevolveType.ONE_DIRECTION, \"angle\" : 90 * degree{more}")
                )
            );
            centroid(&translate(&program).expect("translated"))
        };
        assert!(one("").z > 1.0, "{:?}", one(""));
        assert!(one(", \"oppositeDirection\" : true").z < -1.0);
        let symmetric = format!(
            "{}\n{}",
            beside_axis(),
            revolve(
                "F1",
                ALL_REGIONS,
                &line("E4"),
                "RevolveType.SYMMETRIC, \"angle\" : 90 * degree"
            )
        );
        assert!(centroid(&translate(&symmetric).expect("translated")).z.abs() < 1e-6);
    }

    #[test]
    fn a_revolve_turns_about_the_axis_of_a_circle_or_of_a_cylindrical_face() {
        use std::f64::consts::PI;
        // A circle of radius 1 on Front about (-5, 0), extruded into a cylinder along y, and the rectangle 0..20 x 0..10
        // on Top turned a full turn about the axis of the circle or of the side of the cylinder: the same line, x = -5
        // along y, so the same ring of the radii 5 and 25 and the height 10 beside the cylinder.
        let program = |axis: &str| {
            format!(
                "var sketch = newSketch(context, id + \"F0\", {{\"sketchPlane\" : qUnion([{FRONT}])}});\n\
                 skCircle(sketch, \"E0\", {{\"center\": v(-5, 0) * mm, \"radius\": 1 * mm}});\n\
                 skSolve(sketch);\n{}\n\
                 var sketch = newSketch(context, id + \"F2\", {{\"sketchPlane\" : qUnion([{TOP}])}});\n\
                 skLineSegment(sketch, \"E1\", {{\"start\": v(0, 0) * mm, \"end\": v(20, 0) * mm}});\n\
                 skLineSegment(sketch, \"E2\", {{\"start\": v(20, 0) * mm, \"end\": v(20, 10) * mm}});\n\
                 skLineSegment(sketch, \"E3\", {{\"start\": v(20, 10) * mm, \"end\": v(0, 10) * mm}});\n\
                 skLineSegment(sketch, \"E4\", {{\"start\": v(0, 10) * mm, \"end\": v(0, 0) * mm}});\n\
                 skSolve(sketch);\n{}",
                extrude("F1", ALL_REGIONS, 5.0),
                revolve(
                    "F3",
                    "qUnion([qSketchRegion(id + \"F2\", false)])",
                    axis,
                    "RevolveType.FULL"
                )
            )
        };
        let swept_face = "makeQuery(id + \"F1.opExtrude\", \"SWEPT_FACE\", FACE, {\"disambiguationData\" : \
                          [OSD([sQuery(id + \"F0.wireOp\", EDGE, \"E0\")])]})";
        for axis in [line("E0"), swept_face.to_string()] {
            let translation = translate(&program(&axis)).expect("translated");
            assert!(
                translation.result.is_ok(),
                "{:?}",
                translation.result.as_ref().err().map(|f| &f.error)
            );
            assert_volumes(&translation, &[PI * 5.0, PI * (625.0 - 25.0) * 10.0]);
        }
    }

    #[test]
    fn a_revolve_ignores_the_parameters_of_a_surface_and_refuses_what_the_kernel_lacks() {
        let full = |more: &str| {
            format!(
                "{}\n{}",
                beside_axis(),
                revolve("F1", ALL_REGIONS, &line("E4"), &format!("RevolveType.FULL{more}"))
            )
        };
        let hidden = full(
            ", \"surfaceOperationType\" : NewSurfaceOperationType.NEW, \"surfaceEntities\" : qUnion([]), \
             \"bodyType\" : ToolBodyType.SOLID, \"defaultScope\" : true",
        );
        assert_volumes(
            &translate(&hidden).expect("translated"),
            &[ring(2.0 * std::f64::consts::PI)],
        );
        for (program, reason) in [
            (full(", \"defaultScope\" : false"), "revolve defaultScope false"),
            (
                format!(
                    "{}\n{}",
                    beside_axis(),
                    revolve("F1", ALL_REGIONS, &line("E4"), "RevolveType.UP_TO")
                ),
                "revolve revolveType RevolveType.UP_TO",
            ),
            (
                format!(
                    "{}\n{}",
                    beside_axis(),
                    revolve(
                        "F1",
                        ALL_REGIONS,
                        &line("E4"),
                        "RevolveType.TWO_DIRECTIONS, \"angle\" : 300 * degree, \"angleBack\" : 330 * degree"
                    )
                ),
                "revolve two directions by more than a full turn",
            ),
        ] {
            assert_eq!(
                translate(&program).err(),
                Some(TranslationError::Unsupported(reason.to_string()))
            );
        }
        // An axis the sketch does not have fails the translation.
        let missing = format!(
            "{}\n{}",
            beside_axis(),
            revolve("F1", ALL_REGIONS, &line("E9"), "RevolveType.FULL")
        );
        assert!(matches!(translate(&missing).err(), Some(TranslationError::Query(_))));
        let no_angle = format!(
            "{}\n{}",
            beside_axis(),
            revolve("F1", ALL_REGIONS, &line("E4"), "RevolveType.ONE_DIRECTION")
        );
        assert!(matches!(translate(&no_angle).err(), Some(TranslationError::Syntax(_))));
    }

    #[test]
    fn a_revolve_about_an_edge_builds_and_adds_and_removes_as_an_extrude() {
        // The box 20 × 10 × 5 of the rectangle, and its region turned by 90° about the bottom edge along E0: a quarter
        // of the cylinder of radius 10 and length 20, a body of its own.
        let base = format!("{}\n{}", rectangle(""), extrude("F1", ALL_REGIONS, 5.0));
        let edge = extrude_query("CAP_EDGE", "EDGE", &["E0"], ", \"isStart\" : true");
        let quarter = std::f64::consts::PI * 100.0 * 20.0 / 4.0;
        let new = format!(
            "{base}\n{}",
            revolve(
                "F2",
                ALL_REGIONS,
                &edge,
                "RevolveType.ONE_DIRECTION, \"angle\" : 90 * degree"
            )
        );
        let translation = translate(&new).expect("translated");
        assert!(translation.result.is_ok(), "{:?}", translation.result.err());
        assert_volumes(&translation, &[1000.0, quarter]);
        // A revolve that removes from a disc far from the box removes nothing and is suppressed; one that adds a disc
        // apart makes it a body of its own.
        let far = "var sketch = newSketch(context, id + \"F3\", \
                   {\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Front.planeOp\"), FACE)])});\n\
                   skCircle(sketch, \"E5\", {\"center\": v(60, 10) * mm, \"radius\": 2 * mm});\n\
                   skLineSegment(sketch, \"E6\", {\"start\": v(70, 0) * mm, \"end\": v(70, 20) * mm, \"construction\": \
                   true});\nskSolve(sketch);";
        let disc = |operation: &str| {
            format!(
                "{base}\n{far}\nrevolve(context, id + \"F4\", {{\"entities\" : qUnion([qSketchRegion(id + \"F3\", \
                 false)]), \"axis\" : qUnion([sQuery(id + \"F3.wireOp\", EDGE, \"E6\")]), \"revolveType\" : \
                 RevolveType.FULL, \"operationType\" : NewBodyOperationType.{operation}}});"
            )
        };
        let torus = 2.0 * std::f64::consts::PI * 10.0 * std::f64::consts::PI * 4.0;
        let removed = translate(&disc("REMOVE")).expect("translated");
        assert!(removed.result.is_ok(), "{:?}", removed.result.err());
        assert_volumes(&removed, &[1000.0]);
        assert!(removed.part.features()[3].is_suppressed());
        let added = translate(&disc("ADD")).expect("translated");
        assert!(added.result.is_ok(), "{:?}", added.result.err());
        assert_volumes(&added, &[torus, 1000.0]);
    }

    /// The query of an edge or face `kind` of the revolve `F1` from the entities `entities` of the sketch `F0`.
    fn revolve_query(kind: &str, entity: &str, entities: &[&str], start: &str) -> String {
        extrude_query(kind, entity, entities, start).replace("F1.opExtrude", "F1.opRevolve")
    }

    #[test]
    fn the_faces_and_edges_of_a_revolve_are_named_as_those_of_an_extrude() {
        // The quarter turn of the rectangle up from Top about the axis along +x: its start cap lies in Top facing
        // down, its end cap in the plane y = −5 facing −y, the side of E1 at x = 20 facing +x.
        let quarter = format!(
            "{}\n{}",
            beside_axis(),
            revolve(
                "F1",
                ALL_REGIONS,
                &line("E4"),
                "RevolveType.ONE_DIRECTION, \"angle\" : 90 * degree"
            )
        );
        for (query, normal) in [
            (
                revolve_query("CAP_FACE", "FACE", &["E0"], ", \"isStart\" : true"),
                -Vec3::Z,
            ),
            (
                revolve_query("CAP_FACE", "FACE", &["E0"], ", \"isStart\" : false"),
                -Vec3::Y,
            ),
            (revolve_query("SWEPT_FACE", "FACE", &["E1"], ""), Vec3::X),
        ] {
            let program = format!(
                "{quarter}\nvar sketch = newSketch(context, id + \"F2\", {{\"sketchPlane\" : qUnion([{query}])}});\n\
                 skCircle(sketch, \"E9\", {{\"center\": v(2, 2) * mm, \"radius\": 1 * mm}});\nskSolve(sketch);"
            );
            let translation = translate(&program).unwrap_or_else(|e| panic!("{query}: {e:?}"));
            assert!(translation.result.is_ok(), "{query}");
            let state = translation.part.current();
            let feature = translation.part.features()[2].name().clone();
            let frame = state.sketch(&feature).expect("the sketch").sketch.frame();
            assert!(frame.z().dist(normal) < 1e-12, "{query}: {:?}", frame.z());
        }
        // The full turn rounded at its outer circle at x = 20, the swept edge of E1 and E2: the spandrel of radius 1
        // turned about the axis at the radius of its centroid, 15 − c with c = (10 − 3π) / (12 − 3π) of the radius.
        let full = format!(
            "{}\n{}",
            beside_axis(),
            revolve("F1", ALL_REGIONS, &line("E4"), "RevolveType.FULL")
        );
        let pi = std::f64::consts::PI;
        let spandrel = 1.0 - pi / 4.0;
        let c = (10.0 - 3.0 * pi) / (12.0 - 3.0 * pi);
        let swept = revolve_query("SWEPT_EDGE", "EDGE", &["E1", "E2"], "");
        let rounded = translate(&format!("{full}\n{}", fillet(&[swept], 1.0, ""))).expect("translated");
        assert!(rounded.result.is_ok(), "{:?}", rounded.result.err());
        assert_volumes(&rounded, &[ring(2.0 * pi) - spandrel * 2.0 * pi * (15.0 - c)]);
        // The cap edge of E2 at the end of the quarter turn: one straight edge.
        let cap = revolve_query("CAP_EDGE", "EDGE", &["E2"], ", \"isStart\" : false");
        let rounded = translate(&format!("{quarter}\n{}", fillet(&[cap], 1.0, ""))).expect("translated");
        assert!(rounded.result.is_ok(), "{:?}", rounded.result.err());
        let Feature::Fillet(round) = &rounded.part.features()[2] else {
            panic!("the third feature is the fillet");
        };
        assert_eq!(round.sets()[0].targets.len(), 1);
    }

    #[test]
    fn a_swept_edge_leaves_out_an_entity_lying_on_another_and_counts_a_merged_side() {
        // Two rectangles on the axis, the upper wider, the top of the lower lying on the bottom of the upper:
        // CADFS names the edge at their inner corner (4, 4.5) by the three lines meeting there, of which
        // the top of the lower bounds no face. Revolved fully about the bottom E0, the round of r = 0.5 there fills the
        // concave corner. Each query of the edge names one edge.
        let program = format!(
            "var sketch = newSketch(context, id + \"F0\", \
             {{\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])}});\n{}skSolve(sketch);\n{}",
            lines(&[
                ("E0", (0.0, 0.0), (10.0, 0.0)),
                ("E1", (0.0, 4.5), (6.0, 4.5)),
                ("E2", (6.0, 4.5), (6.0, 7.0)),
                ("E3", (6.0, 7.0), (0.0, 7.0)),
                ("E4", (0.0, 7.0), (0.0, 4.5)),
                ("E5", (0.0, 4.5), (4.0, 4.5)),
                ("E6", (4.0, 4.5), (4.0, 0.0)),
                ("E7", (4.0, 0.0), (0.0, 0.0)),
                ("E8", (0.0, 0.0), (0.0, 4.5)),
            ]),
            revolve(
                "F1",
                "qUnion([qSketchRegion(id + \"F0\", true)])",
                &line("E0"),
                "RevolveType.FULL"
            )
        );
        let corner = revolve_query("SWEPT_EDGE", "EDGE", &["E1", "E5", "E6"], "");
        let translation = translate(&format!("{program}\n{}", fillet(&[corner], 0.5, ""))).expect("translated");
        assert!(translation.result.is_ok(), "{:?}", translation.result.err());
        let Feature::Fillet(round) = &translation.part.features()[2] else {
            panic!("the third feature is the fillet");
        };
        assert_eq!(round.sets()[0].targets.len(), 1);
        // The concave round adds its spandrel in the empty corner below the upper rectangle, turned at the radius of
        // its centroid, 4.5 − c · 0.5 from the axis.
        let pi = std::f64::consts::PI;
        let c = (10.0 - 3.0 * pi) / (12.0 - 3.0 * pi);
        let body = pi * (4.5 * 4.5 * 4.0 + (49.0 - 4.5 * 4.5) * 6.0);
        assert_volumes(
            &translation,
            &[body + (1.0 - pi / 4.0) * 0.25 * 2.0 * pi * (4.5 - 0.5 * c)],
        );
        // Two lines in a row on one cone give one merged face; the swept edge of the second with its neighbour
        // names the edge of the merged face.
        let cone = format!(
            "var sketch = newSketch(context, id + \"F0\", \
             {{\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])}});\n{}skSolve(sketch);\n{}",
            lines(&[
                ("E0", (0.0, 0.0), (10.0, 0.0)),
                ("E1", (10.0, 0.0), (10.0, 2.0)),
                ("E2", (10.0, 2.0), (6.0, 4.0)),
                ("E3", (6.0, 4.0), (2.0, 6.0)),
                ("E4", (2.0, 6.0), (0.0, 6.0)),
                ("E5", (0.0, 6.0), (0.0, 0.0)),
            ]),
            revolve("F1", ALL_REGIONS, &line("E0"), "RevolveType.FULL")
        );
        let edge = revolve_query("SWEPT_EDGE", "EDGE", &["E3", "E4"], "");
        let translation = translate(&format!("{cone}\n{}", fillet(&[edge], 0.5, ""))).expect("translated");
        assert!(translation.result.is_ok(), "{:?}", translation.result.err());
        let Feature::Fillet(round) = &translation.part.features()[2] else {
            panic!("the third feature is the fillet");
        };
        assert_eq!(round.sets()[0].targets.len(), 1);
    }

    #[test]
    fn a_failing_feature_stops_the_translation_with_its_failure() {
        let translation = translate(&format!(
            "{}\n{}\n{}",
            rectangle(""),
            extrude("F1", ALL_REGIONS, 0.0),
            extrude("F2", ALL_REGIONS, 1.0)
        ))
        .expect("translated");
        let failure = translation.result.expect_err("the extrude of depth 0 fails");
        assert_eq!(failure.feature, 1);
        assert_eq!(
            translation.part.features().len(),
            2,
            "the translation stops at the failure"
        );
    }

    /// The statements of a loft `F3` from the sketch `F0` on Top with the entities `bottom` to the sketch `F2` with the
    /// entities `top` on the plane `F1` 10 mm above Top, with the parameters `more` and the faces of the loft queried
    #[test]
    fn the_body_query_of_a_loft_names_the_body_it_built() {
        // The frustum lofted from the square of side 6 to the square of side 2 ten above it, and a block 10 × 10 × 5
        // apart: deleting the swept body of the loft leaves the block alone.
        let block = "var sketch = newSketch(context, id + \"F4\", {\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])});\n\
             skLineSegment(sketch, \"E8\", {\"start\": v(20, 0) * mm, \"end\": v(30, 0) * mm});\n\
             skLineSegment(sketch, \"E9\", {\"start\": v(30, 0) * mm, \"end\": v(30, 10) * mm});\n\
             skLineSegment(sketch, \"E10\", {\"start\": v(30, 10) * mm, \"end\": v(20, 10) * mm});\n\
             skLineSegment(sketch, \"E11\", {\"start\": v(20, 10) * mm, \"end\": v(20, 0) * mm});\n\
             skSolve(sketch);\n\
             extrude(context, id + \"F5\", {\"entities\" : qUnion([qSketchRegion(id + \"F4\", false)]), \
             \"operationType\" : NewBodyOperationType.NEW, \"depth\" : 5 * mm});";
        let swept = "makeQuery(id + \"F3.opLoft\", \"SWEPT_BODY\", BODY, {\"disambiguationData\" : [OSD([])]})";
        let both = loft_program(&loft_square(3.0, 0), &loft_square(1.0, 4), "", block);
        let frustum = 10.0 / 3.0 * (36.0 + 4.0 + 12.0);
        assert_volumes(&translate(&both).expect("translated"), &[frustum, 500.0]);
        let deleted = loft_program(
            &loft_square(3.0, 0),
            &loft_square(1.0, 4),
            "",
            &format!("{block}\ndeleteBodies(context, id + \"F6\", {{\"entities\" : qUnion([{swept}])}});"),
        );
        let translation = translate(&deleted).expect("translated");
        assert!(
            translation.result.is_ok(),
            "{:?}",
            translation.result.as_ref().err().map(|f| &f.error)
        );
        assert_volumes(&translation, &[500.0]);
    }

    #[test]
    fn a_surface_loft_lofts_the_curves_of_its_wire_profiles_into_a_sheet() {
        use pm_analysis::prelude::*;
        // The line from (0, 0) to (10, 0) on Top and the same line on a plane 10 above it: the square sheet between them.
        let line =
            |id: &str| format!("skLineSegment(sketch, \"{id}\", {{\"start\": v(0, 0) * mm, \"end\": v(10, 0) * mm}});");
        let program = loft_program(&line("E0"), &line("E1"), "", "").replace(
            "loft(context, id + \"F3\", {\"sheetProfilesArray\" : [\
             { \"sheetProfileEntities\" : qUnion([qSketchRegion(id + \"F0\", false)]) }, \
             { \"sheetProfileEntities\" : qUnion([qSketchRegion(id + \"F2\", false)]) }]});",
            "loft(context, id + \"F3\", {\"bodyType\" : ToolBodyType.SURFACE, \"wireProfilesArray\" : [\
             { \"wireProfileEntities\" : qUnion([sQuery(id + \"F0.wireOp\", EDGE, \"E0\")]) }, \
             { \"wireProfileEntities\" : qUnion([sQuery(id + \"F2.wireOp\", EDGE, \"E1\")]) }]});",
        );
        assert!(program.contains("ToolBodyType.SURFACE"), "{program}");
        let translation = translate(&program).expect("translated");
        assert!(
            translation.result.is_ok(),
            "{:?}",
            translation.result.as_ref().err().map(|f| &f.error)
        );
        let state = translation.part.current();
        let area: f64 = state
            .bodies()
            .iter()
            .map(|&b| state.world().body(b))
            .inspect(|b| assert_eq!(b.kind(), pm_topology::BodyKind::Sheet))
            .flat_map(|b| b.faces())
            .map(|f| f.area().expect("measurable"))
            .sum();
        assert!((area - 100.0).abs() < 1e-6, "{area}");
    }

    /// by `after`.
    fn loft_program(bottom: &str, top: &str, more: &str, after: &str) -> String {
        format!(
            "var sketch = newSketch(context, id + \"F0\", {{\"sketchPlane\" : qUnion([{TOP}])}});\n\
             {bottom}\n\
             skSolve(sketch);\n\
             cPlane(context, id + \"F1\", {{\"entities\" : qUnion([{TOP}]), \"cplaneType\" : CPlaneType.OFFSET, \
             \"offset\" : 10 * mm, \"width\" : 150 * mm, \"height\" : 150 * mm}});\n\
             var sketch = newSketch(context, id + \"F2\", \
             {{\"sketchPlane\" : qUnion([qCreatedBy(id + \"F1.planeOp\", FACE)])}});\n\
             {top}\n\
             skSolve(sketch);\n\
             loft(context, id + \"F3\", {{\"sheetProfilesArray\" : [\
             {{ \"sheetProfileEntities\" : qUnion([qSketchRegion(id + \"F0\", false)]) }}, \
             {{ \"sheetProfileEntities\" : qUnion([qSketchRegion(id + \"F2\", false)]) }}]{more}}});\n\
             {after}"
        )
    }

    /// The lines of the rectangle [−4, 4] × [−2, 2], drawn counterclockwise from the corner `first` (0 lower left,
    /// 1 lower right, 2 upper right, 3 upper left), the ids `E1` to `E4`.
    fn loft_rectangle(first: usize) -> String {
        let corners = [(-4, -2), (4, -2), (4, 2), (-4, 2)];
        (0..4)
            .map(|k| {
                let (a, b) = (corners[(first + k) % 4], corners[(first + k + 1) % 4]);
                format!(
                    "skLineSegment(sketch, \"E{}\", {{\"start\": v({}, {}) * mm, \"end\": v({}, {}) * mm}});",
                    k + 1,
                    a.0,
                    a.1,
                    b.0,
                    b.1
                )
            })
            .collect::<Vec<_>>()
            .join("\n")
    }

    /// The square [−half, half]² as the lines `E{first}` to `E{first + 3}`, the first along the bottom.
    fn loft_square(half: f64, first: usize) -> String {
        let corners = [(-half, -half), (half, -half), (half, half), (-half, half)];
        (0..4)
            .map(|k| {
                let (a, b) = (corners[k], corners[(k + 1) % 4]);
                format!(
                    "skLineSegment(sketch, \"E{}\", {{\"start\": v({:?}, {:?}) * mm, \"end\": v({:?}, {:?}) * mm}});",
                    first + k,
                    a.0,
                    a.1,
                    b.0,
                    b.1
                )
            })
            .collect::<Vec<_>>()
            .join("\n")
    }

    const LOFT_CIRCLE: &str = "skCircle(sketch, \"E0\", {\"center\": v(0, 0) * mm, \"radius\": 5 * mm});";

    /// True if the newest body of the translation has a vertex on Top on the circle of radius 5 in the direction of
    /// (x, y).
    fn split_toward(translation: &Translation, x: f64, y: f64) -> bool {
        let state = translation.part.current();
        let body = state.world().body(*state.bodies().last().expect("the loft"));
        let toward = Vec3::new(x, y, 0.0) * (5.0 / sqrt(x * x + y * y));
        body.vertices().any(|v| v.point().dist(toward) < 1e-9)
    }

    #[test]
    fn a_loft_begins_at_the_start_of_the_first_entity_of_the_first_sketch_with_corners() {
        for (first, corner) in [(0, (-4.0, -2.0)), (1, (4.0, -2.0)), (2, (4.0, 2.0))] {
            let translation =
                translate(&loft_program(LOFT_CIRCLE, &loft_rectangle(first), "", "")).expect("translated");
            assert!(translation.result.is_ok(), "{:?}", translation.result.err());
            let Some(Feature::Loft(loft)) = translation.part.features().last() else {
                panic!("a loft");
            };
            assert!(loft.start().is_some(), "the start of the first line");
            assert!(
                split_toward(&translation, corner.0, corner.1),
                "the circle is split toward the start of the first line from corner {first}"
            );
        }
    }

    #[test]
    fn a_first_entity_off_the_profile_leaves_the_start_to_the_loft() {
        let top = format!(
            "skLineSegment(sketch, \"E9\", {{\"start\": v(20, 20) * mm, \"end\": v(30, 20) * mm}});\n{}",
            loft_rectangle(1)
        );
        let translation = translate(&loft_program(LOFT_CIRCLE, &top, "", "")).expect("translated");
        assert!(translation.result.is_ok(), "{:?}", translation.result.err());
        let Some(Feature::Loft(loft)) = translation.part.features().last() else {
            panic!("a loft");
        };
        assert!(loft.start().is_none(), "the loose line bounds no corner of the section");
        assert!(
            split_toward(&translation, -4.0, -2.0),
            "the default: the smallest corner"
        );
    }

    #[test]
    fn two_squares_loft_into_a_frustum_whose_faces_queries_name() {
        // The cap is the one of the section whose face the original set names; CADFS writes `isStart :
        // true` for both, so it tells nothing.
        let cap = |face: &str| {
            format!(
                "makeQuery(id + \"F3.opLoft\", \"CAP_FACE\", FACE, {{\"disambiguationData\" : [OSD([{face}])], \
                 \"isStart\" : true}})"
            )
        };
        let bottom = imprint_face("E0", 1.0, "");
        let top = bottom.replace("F0.", "F2.").replace("\"E0\"", "\"E4\"");
        let side = "makeQuery(id + \"F3.opLoft\", \"SWEPT_FACE\", FACE, {\"disambiguationData\" : \
                    [OSD([sQuery(id + \"F0.wireOp\", EDGE, \"E0\"), sQuery(id + \"F2.wireOp\", EDGE, \"E4\")])]})";
        for (query, normal) in [
            (cap(&top), Vec3::Z),
            (cap(&bottom), -Vec3::Z),
            (
                side.to_string(),
                Vec3::new(0.0, -5.0, 1.0).normalized().expect("not zero"),
            ),
        ] {
            let after = format!(
                "var sketch = newSketch(context, id + \"F4\", {{\"sketchPlane\" : qUnion([{query}])}});\n\
                 skSolve(sketch);"
            );
            let program = loft_program(&loft_square(3.0, 0), &loft_square(1.0, 4), "", &after);
            let translation = translate(&program).expect("translated");
            assert!(translation.result.is_ok(), "{:?}", translation.result.err());
            assert_volumes(&translation, &[10.0 / 3.0 * (36.0 + 4.0 + 12.0)]);
            let state = translation.part.current();
            let frame = state.sketches().last().expect("the sketch on the face").sketch.frame();
            assert!(frame.z().dist(normal) < 1e-9, "{query}: {:?}", frame.z());
        }
        // An original set that names the face of no section names no cap.
        let elsewhere = cap(&bottom.replace("F0.", "F1."));
        let after = format!(
            "var sketch = newSketch(context, id + \"F4\", {{\"sketchPlane\" : qUnion([{elsewhere}])}});\n\
             skSolve(sketch);"
        );
        let program = loft_program(&loft_square(3.0, 0), &loft_square(1.0, 4), "", &after);
        assert!(matches!(translate(&program), Err(TranslationError::Query(_))));
    }

    #[test]
    fn a_loft_with_an_option_the_kernel_lacks_is_unsupported_with_its_reason() {
        let cases = [
            (
                ", \"startCondition\" : LoftEndDerivativeType.NORMAL_TO_PROFILE",
                "loft startCondition",
            ),
            (
                ", \"endCondition\" : LoftEndDerivativeType.NORMAL_TO_PROFILE",
                "loft endCondition",
            ),
            (", \"spine\" : qUnion([])", "loft spine"),
            (", \"bodyType\" : ToolBodyType.OTHER", "loft bodyType"),
            (", \"addSections\" : true", "loft addSections"),
        ];
        for (more, reason) in cases {
            let program = loft_program(LOFT_CIRCLE, &loft_rectangle(0), more, "");
            match translate(&program) {
                Err(TranslationError::Unsupported(why)) => assert_eq!(why, reason),
                other => panic!("{more}: {:?}", other.map(|t| t.result.is_ok())),
            }
        }
        let program = loft_program(LOFT_CIRCLE, &loft_rectangle(0), ", \"addGuides\" : false", "");
        let translation = translate(&program).expect("a switch that is off changes nothing");
        assert!(translation.result.is_ok(), "{:?}", translation.result.err());
    }

    /// The statements of the sketch `F4` on Front with the arc `E9` from (5, 0) through (5 − √75 + 10, 5) to (5, 10):
    /// the meridian of the torus about the z axis with the radii √75 − 5 … through the circles of radius 5 on Top and
    /// 10 above it, whose tube of radius 10 about the height 5 they lie on, together with the loft `F3` of those
    /// circles along it with the guide options `guide`.
    fn guided_circles(guide: &str) -> String {
        let mid = 15.0 - sqrt(75.0);
        let sketch = format!(
            "var sketch = newSketch(context, id + \"F4\", {{\"sketchPlane\" : qUnion([{FRONT}])}});\n\
             skArc(sketch, \"E9\", {{\"start\": v(5, 0) * mm, \"mid\": v({mid:?}, 5) * mm, \"end\": v(5, 10) * mm}});\n\
             skSolve(sketch);"
        );
        let top = "skCircle(sketch, \"E1\", {\"center\": v(0, 0) * mm, \"radius\": 5 * mm});";
        format!("{sketch}\n{}", loft_program(LOFT_CIRCLE, top, guide, ""))
    }

    /// The guide options of a loft along the queries `entities` with the derivative type `kind`.
    fn loft_guides(entities: &str, kind: &str) -> String {
        format!(
            ", \"addGuides\" : true, \"guidesArray\" : [{{ \"guideEntities\" : qUnion([{entities}]), \
             \"guideDerivativeType\" : LoftGuideDerivativeType.{kind}, \"guideDerivativeMagnitude\" : 1 }}]"
        )
    }

    #[test]
    fn a_loft_follows_an_arc_of_a_sketch_as_its_guide() {
        let arc = "sQuery(id + \"F4.wireOp\", EDGE, \"E9\")";
        let translation = translate(&guided_circles(&loft_guides(arc, "DEFAULT"))).expect("translated");
        assert!(translation.result.is_ok(), "{:?}", translation.result.err());
        let Some(Feature::Loft(loft)) = translation.part.features().last() else {
            panic!("a loft");
        };
        assert_eq!(loft.guides().len(), 1);
        // As CADFS: one guide scales the circle about its centre, the belt of the torus with the tube of
        // radius 10 about the circle of radius c = 5 − √75 at the height 5:
        // π ∫ (c + √(100 − w²))² dw over [−5, 5] = π (10 c² + 2 c (5 √75 + 100 π / 6) + 1000 − 250 / 3).
        let c = 5.0 - sqrt(75.0);
        let pi = std::f64::consts::PI;
        let belt = pi * (10.0 * c * c + 2.0 * c * (5.0 * sqrt(75.0) + 100.0 * pi / 6.0) + 1000.0 - 250.0 / 3.0);
        assert_volumes(&translation, &[belt]);

        // Without `addGuides` CADFS keeps the guides and does not use them: the cylinder.
        let kept = format!(", \"guidesArray\" : [{{ \"guideEntities\" : qUnion([{arc}]) }}]");
        let translation = translate(&guided_circles(&kept)).expect("translated");
        assert!(translation.result.is_ok(), "{:?}", translation.result.err());
        assert_volumes(&translation, &[std::f64::consts::PI * 25.0 * 10.0]);
    }

    #[test]
    fn the_curves_of_one_guide_are_joined_into_a_chain_also_from_a_whole_sketch() {
        // The meridian of `guided_circles` drawn as two arcs that meet halfway, in the sketch `F5`: named one by one or
        // as the curves of the sketch, they guide the loft as the one arc does.
        let (cx, r) = (5.0 - sqrt(75.0), 10.0);
        let at = |degrees: f64| {
            let a = degrees.to_radians();
            format!(
                "v({:?}, {:?}) * mm",
                cx + r * pm_numerics::cos(a),
                5.0 + r * pm_numerics::sin(a)
            )
        };
        let halves = format!(
            "var sketch = newSketch(context, id + \"F5\", {{\"sketchPlane\" : qUnion([{FRONT}])}});\n\
             skArc(sketch, \"E10\", {{\"start\": {}, \"mid\": {}, \"end\": {}}});\n\
             skArc(sketch, \"E11\", {{\"start\": {}, \"mid\": {}, \"end\": {}}});\n\
             skLineSegment(sketch, \"E12\", {{\"start\": v(0, 0) * mm, \"end\": v(0, 10) * mm, \
             \"construction\": true}});\n\
             skSolve(sketch);\n",
            at(-30.0),
            at(-15.0),
            at(0.0),
            at(0.0),
            at(15.0),
            at(30.0)
        );
        let one = translate(&guided_circles(&loft_guides(
            "sQuery(id + \"F4.wireOp\", EDGE, \"E9\")",
            "DEFAULT",
        )))
        .expect("translated");
        let expected = volumes(&one);
        for entities in [
            "sQuery(id + \"F5.wireOp\", EDGE, \"E10\"), sQuery(id + \"F5.wireOp\", EDGE, \"E11\")".to_string(),
            "qConstructionFilter(qBodyType(qCreatedBy(id + \"F5\", EDGE), BodyType.WIRE), ConstructionObject.NO)"
                .to_string(),
        ] {
            let program = format!("{halves}{}", guided_circles(&loft_guides(&entities, "DEFAULT")));
            let translation = translate(&program).expect("translated");
            assert!(translation.result.is_ok(), "{entities}: {:?}", translation.result.err());
            let Some(Feature::Loft(loft)) = translation.part.features().last() else {
                panic!("a loft");
            };
            assert_eq!(
                loft.guides().len(),
                2,
                "{entities}: the two arcs, not the construction line"
            );
            assert_volumes(&translation, &expected);
        }
    }

    #[test]
    fn a_loft_guide_the_kernel_cannot_take_is_unsupported_with_its_reason() {
        let arc = "sQuery(id + \"F4.wireOp\", EDGE, \"E9\")";
        let cases = [(loft_guides(arc, "NORMAL_TO_GUIDE"), "loft guide derivative")];
        for (guide, reason) in cases {
            match translate(&guided_circles(&guide)) {
                Err(TranslationError::Unsupported(why)) => assert!(why.starts_with(reason), "{why}"),
                other => panic!("{guide}: {:?}", other.map(|t| t.result.is_ok())),
            }
        }
    }

    /// The connection of a loft through the points `points` (queries) and on the edges `edges`.
    fn loft_connection(points: &[&str], edges: &[&str]) -> String {
        format!(
            "{{ \"connectionEntities\" : qUnion([{}]), \"connectionEdgeQueries\" : qUnion([{}]), \
             \"connectionEdgeParameters\" : [] }}",
            points.join(", "),
            edges.join(", ")
        )
    }

    /// The loft of two squares of side 6, 10 apart, with the options `more`.
    fn twin_squares(more: &str) -> String {
        loft_program(&loft_square(3.0, 0), &loft_square(3.0, 4), more, "")
    }

    #[test]
    fn a_loft_connection_of_two_ends_of_lines_twists_the_loft_where_connections_are_matched() {
        // The lower left corner below, the start of E0, to the lower right one above, the start of E5.
        let connection = loft_connection(
            &[
                "sQuery(id + \"F0.wireOp\", VERTEX, \"E0.start\")",
                "sQuery(id + \"F2.wireOp\", VERTEX, \"E5.start\")",
            ],
            &[],
        );
        let matched = format!(", \"matchConnections\" : true, \"connections\" : [{connection}]");
        let translation = translate(&twin_squares(&matched)).expect("translated");
        assert!(translation.result.is_ok(), "{:?}", translation.result.err());
        let Some(Feature::Loft(loft)) = translation.part.features().last() else {
            panic!("a loft");
        };
        let at: Vec<f64> = loft.connections()[0].points.iter().map(|p| p.at).collect();
        assert_eq!(at, vec![0.0, 0.0], "the starts of the lines");
        // The midpoints of the rulings from each corner to the next one make a square of half the area:
        // 10/6 · (36 + 4 · 18 + 36), against 360 untwisted.
        assert_volumes(&translation, &[10.0 / 6.0 * (36.0 + 4.0 * 18.0 + 36.0)]);

        // Without `matchConnections` CADFS keeps the connections and does not use them.
        let kept = format!(", \"connections\" : [{connection}]");
        let translation = translate(&twin_squares(&kept)).expect("translated");
        assert!(translation.result.is_ok(), "{:?}", translation.result.err());
        assert_volumes(&translation, &[360.0]);
    }

    #[test]
    fn a_loft_connection_the_kernel_cannot_take_is_unsupported_with_its_reason() {
        let below = "sQuery(id + \"F0.wireOp\", VERTEX, \"E0.start\")";
        let above = "sQuery(id + \"F2.wireOp\", VERTEX, \"E5.start\")";
        let model = "makeQuery(id + \"F1.planeOp\", \"CORNER\", VERTEX, {})";
        let cases = [
            (
                loft_connection(&[below, above], &["sQuery(id + \"F0.wireOp\", EDGE, \"E1\")"]),
                "loft connection on an edge",
            ),
            (
                loft_connection(&[below, model], &[]),
                "loft connection of a vertex of the model",
            ),
            (
                loft_connection(&[below, "sQuery(id + \"F0.wireOp\", VERTEX, \"E1.start\")"], &[]),
                "loft connection with two points on a section",
            ),
            (
                loft_connection(&[below], &[]),
                "loft connection without a point on a section",
            ),
        ];
        for (connection, reason) in cases {
            let more = format!(", \"matchConnections\" : true, \"connections\" : [{connection}]");
            match translate(&twin_squares(&more)) {
                Err(TranslationError::Unsupported(why)) => assert_eq!(why, reason),
                other => panic!("{connection}: {:?}", other.map(|t| t.result.is_ok())),
            }
        }
    }

    /// A program with the circle of [`LOFT_CIRCLE`] on a plane 10 above Top and a loft whose profiles are
    /// `profiles`, the region of the circle being `REGION`.
    fn point_loft_program(profiles: &str) -> String {
        let region = "{ \"sheetProfileEntities\" : qUnion([qSketchRegion(id + \"F2\", false)]) }";
        format!(
            "cPlane(context, id + \"F1\", {{\"entities\" : qUnion([{TOP}]), \"cplaneType\" : CPlaneType.OFFSET, \
             \"offset\" : 10 * mm, \"width\" : 150 * mm, \"height\" : 150 * mm}});\n\
             var sketch = newSketch(context, id + \"F2\", \
             {{\"sketchPlane\" : qUnion([qCreatedBy(id + \"F1.planeOp\", FACE)])}});\n\
             {LOFT_CIRCLE}\n\
             skSolve(sketch);\n\
             loft(context, id + \"F3\", {{\"sheetProfilesArray\" : [{}]}});",
            profiles.replace("REGION", region)
        )
    }

    #[test]
    fn a_loft_from_the_origin_to_a_circle_is_a_cone_with_its_apex_at_the_first_point() {
        let profiles = format!("{{ \"sheetProfileEntities\" : qUnion([{ORIGIN}]) }}, REGION");
        let translation = translate(&point_loft_program(&profiles)).expect("translated");
        assert!(
            translation.result.is_ok(),
            "{:?}",
            translation.result.as_ref().err().map(|f| &f.error)
        );
        let Some(Feature::Loft(loft)) = translation.part.features().last() else {
            panic!("the loft");
        };
        assert_eq!(loft.points().first, Some(PointChoice::Origin));
        assert_eq!(loft.points().last, None);
        let state = translation.part.current();
        let body = state.world().body(*state.bodies().last().expect("the loft"));
        let volume = body.mass_properties(1e-9).expect("converges").volume;
        assert!(
            (volume - std::f64::consts::PI * 25.0 * 10.0 / 3.0).abs() < 1e-6,
            "{volume}"
        );
    }

    #[test]
    fn a_point_between_two_sections_or_among_regions_is_unsupported() {
        let between = format!(
            "REGION, {{ \"sheetProfileEntities\" : qUnion([{ORIGIN}]) }}, \
             {{ \"sheetProfileEntities\" : qUnion([qSketchRegion(id + \"F2\", false)]) }}"
        );
        let among =
            format!("{{ \"sheetProfileEntities\" : qUnion([{ORIGIN}, qSketchRegion(id + \"F2\", false)]) }}, REGION");
        for (profiles, reason) in [
            (between, "loft point section between sections"),
            (among, "loft point section of several entities"),
        ] {
            match translate(&point_loft_program(&profiles)) {
                Err(TranslationError::Unsupported(why)) => assert_eq!(why, reason),
                other => panic!("{:?}", other.map(|t| t.result.is_ok())),
            }
        }
    }

    #[test]
    fn a_loft_to_a_face_of_a_body_lofts_to_the_region_of_a_sketch_on_the_face() {
        let cap = "makeQuery(id + \"F5.opExtrude\", \"CAP_FACE\", FACE, {\"disambiguationData\" : \
                   [OSD([sQuery(id + \"F2.wireOp\", EDGE, \"E4\")])], \"isStart\" : false})";
        let after = format!(
            "{}\n\
             loft(context, id + \"F6\", {{\"sheetProfilesArray\" : [\
             {{ \"sheetProfileEntities\" : qUnion([qSketchRegion(id + \"F0\", false)]) }}, \
             {{ \"sheetProfileEntities\" : qUnion([{cap}]) }}]}});",
            extrude("F5", "qUnion([qSketchRegion(id + \"F2\", false)])", 5.0)
        );
        let program = loft_program(&loft_square(3.0, 0), &loft_square(1.0, 4), "", &after);
        let translation = translate(&program).expect("translated");
        assert!(
            translation.result.is_ok(),
            "{:?}",
            translation.result.as_ref().err().map(|f| &f.error)
        );
        // The section of the face is the region of a sketch on it, before the loft.
        let loft = translation.part.features().last().expect("the loft");
        assert!(matches!(loft, Feature::Loft(_)), "{:?}", loft.kind());
    }

    #[test]
    fn a_loft_removed_from_a_block_takes_the_operation_of_an_extrude() {
        let after = format!(
            "var sketch = newSketch(context, id + \"F4\", {{\"sketchPlane\" : qUnion([{TOP}])}});\n\
             skLineSegment(sketch, \"E20\", {{\"start\": v(-10, -10) * mm, \"end\": v(10, -10) * mm}});\n\
             skLineSegment(sketch, \"E21\", {{\"start\": v(10, -10) * mm, \"end\": v(10, 10) * mm}});\n\
             skLineSegment(sketch, \"E22\", {{\"start\": v(10, 10) * mm, \"end\": v(-10, 10) * mm}});\n\
             skLineSegment(sketch, \"E23\", {{\"start\": v(-10, 10) * mm, \"end\": v(-10, -10) * mm}});\n\
             skSolve(sketch);\n\
             {}\n\
             loft(context, id + \"F6\", {{\"operationType\" : NewBodyOperationType.REMOVE, \"sheetProfilesArray\" : [\
             {{ \"sheetProfileEntities\" : qUnion([qSketchRegion(id + \"F0\", false)]) }}, \
             {{ \"sheetProfileEntities\" : qUnion([qSketchRegion(id + \"F2\", false)]) }}]}});",
            extrude("F5", "qUnion([qSketchRegion(id + \"F4\", false)])", 20.0)
        );
        let program = loft_program(&loft_square(3.0, 0), &loft_square(1.0, 4), "", &after);
        let translation = translate(&program).expect("translated");
        assert!(translation.result.is_ok(), "{:?}", translation.result.err());
        // The second loft removes itself from the block and from the first loft, which lies inside it and goes.
        assert_volumes(&translation, &[8000.0 - 10.0 / 3.0 * 52.0]);
    }
}
