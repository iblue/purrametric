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
//!   sketch with the edges of the face imprinted, which divide and close them as Onshape's imprint does.
//! - The `SWEPT_FACE` of an extrude or a revolve from entities: the faces `Side` of the feature from them.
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
//! - The points of a hole: points of sketches (`sQuery(…, VERTEX, …)`), a point entity by its own id or the start, end
//!   or centre of an entity.
//! - The axis of a revolve: a line of a sketch (`sQuery`), or an edge query naming one edge.
//! - `cPlane`: a construction plane of the kernel, from a face, a base plane or another construction plane
//!   (`qCreatedBy(id + "F0.planeOp")`, also as the plane of a sketch), the points `sQuery(…, VERTEX, "E0.end")` of a
//!   sketch, the `CAP_VERTEX` of an extrude, the world origin (`qCreatedBy(makeId("Origin.pointOp"))`), and the edges
//!   and the entities of sketches that give it a line or a curve.
//!
//! Decisions for the frame of a sketch: the coordinates of the program are those of Onshape's frame, which the
//! translation turns into the kernel's frame on the same plane ([`onshape_turn`]). Both frames have the projection
//! of the world origin as their origin and the normal of the face; they differ in the x axis on tilted planes.
//! Rejected: reading the stored frames, because the library stores them by the original names of the features, which
//! the programs no longer carry, and matching sketches by coordinates is ambiguous for 8 % of them.
//!
//! A query of an object the program does not have (yet) names nothing, as Onshape evaluates it at its feature: an
//! entity no sketch has, a sketch the program creates later, a face of an entity on the side where it bounds no
//! region. An intersection of entities that do not meet only tells no piece of its edge.
//!
//! An operation, an option or a sketch entity the kernel does not have makes the program unsupported, not failed, and
//! so does a query whose faces the kernel's regions do not reproduce: a face Onshape names by the order of
//! intersections where that order decides, a face several regions match that are not the pieces of one region the
//! edges of the face of the sketch divide. Every coincident source of a boundary can name its shared pieces;
//! the representative entity of the arrangement does not decide a query's identity, side or endpoints. A query
//! that does not resolve otherwise makes the translation fail.
//!
//! Where Onshape's extrude or revolve does more than the kernel's, the translation builds what Onshape builds from
//! features of the kernel, instead of the kernel taking over Onshape's rules: the regions of several sketches are
//! extruded or revolved one sketch after the other, a tool that adds to no part becomes a body of its own, and a
//! feature that removes nothing is suppressed.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::{FRAC_PI_4, TAU};
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_features::prelude::*;
use pm_features::{
    AngleFrom, BasePlane, BugSink, ChamferFeature, ChamferMeasure, ChamferSet, EndCondition, ExtrudeExtent,
    ExtrudeFeature, Feature, FeatureError, FeatureFailure, FilletFeature, FilletSet, Located, LoftConnection,
    LoftFeature, Need, Overflow, ParameterError, Part, PlaneChoice, PlaneDefinition, PlaneFeature, PlaneMiddle,
    PointChoice, ProfilePoint, RevolveExtent, RevolveFeature, SketchEntry, SketchFeature, State, ToolOperation,
};
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Curve, CurveEval, Frame, PCurveEval, Surface, SurfaceEval};
use pm_naming::{Evidence, FIRST_NUMBER, Name, NameBody, Reference, RegionSide, Token};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box3, Comparison, LINEAR_RESOLUTION, MAX_LOCAL_TOL, MIN_FEATURE_FACTOR, Transform, Vec2, Vec3,
    atan2, classify, compare_exact, compare_with_tolerance, sin_cos,
};
use pm_sketch::{
    ArcEntity, CircleEntity, DerivationKind, EllipseEntity, EntityGeometry, EntityId, LineEntity, PointEntity, Region,
    Sketch, SketchEdit, SketchObject, SketchRef, SketchSegment,
};
use pm_topology::{BodyRef, Direction, EdgeId, EdgeRef, FaceId, FaceRef, LaneRef, World};

use crate::featurescript::{Call, Expr, read_program};
use crate::sketch_sources::{CircleDirections, SketchSources};

mod hole;

use hole::hole_instance;

/// The most orders of the intersections named by their order in the queries of one extrude that the translation
/// tries (see `Builder::regions`): 4! for four intersections of one pair, or two pairs of two and one of three. The
/// regions are resolved once per order; the library's extrudes name at most a few pairs of two.
const MAX_INTERSECTION_ORDERS: usize = 24;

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

/// The translator of FeatureScript programs into parts. Without state.
///
/// `translate` takes the sink of the bugs of the part and returns how the last regeneration ended: the translation
/// regenerates every feature to resolve the queries of the next, so the caller does not regenerate again.
pub struct FeatureScriptTranslator;

impl FeatureScriptTranslator {
    /// Translates `program` into a part whose bugs go to `sink`. The features are inserted and regenerated one by
    /// one; the translation stops at the first feature that fails, which the result carries. Before the work of each
    /// feature (resolving its queries, solving its sketch, regenerating it) `started` gets the index the feature
    /// takes in the part, e.g. so that a caller can give every feature its own timeout.
    ///
    /// Decision: a callback, not a translation that returns after each feature. The caller only watches; the
    /// translation stays one call that the library and the tests use alike. Circles and their query senses are those
    /// supplied by the program, using canonical counterclockwise circles. To restore directions omitted while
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
            hole_points: BTreeMap::new(),
            open: None,
            started,
        };
        for call in calls {
            if let Err(failure) = builder.call(call)? {
                return Ok(Translation {
                    part: builder.part,
                    result: Err(failure),
                });
            }
        }
        if builder.open.is_some() {
            return Err(TranslationError::Syntax("a sketch without skSolve".to_string()));
        }
        Ok(Translation {
            part: builder.part,
            result: Ok(()),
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
    /// construction geometry, where Onshape begins the matching of a loft ([`Builder::loft_start`]).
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
    /// Per id of a hole of the program the names of its points in the order of its locations, by which queries into
    /// the hole name its instances (see [`Builder::hole_face`]).
    hole_points: BTreeMap<String, Vec<Name>>,
    open: Option<OpenSketch>,
    /// Told the index of every feature before its work, see [`FeatureScriptTranslator::translate`].
    started: &'a mut dyn FnMut(usize),
}

/// The outcome of a call: done, or the failure of the feature it inserted.
type Step = Result<Result<(), FeatureFailure>, TranslationError>;

impl Builder<'_> {
    fn call(&mut self, call: Call) -> Step {
        let f = call.function.as_str();
        match f {
            "newSketch" => self.new_sketch(&call.args),
            "skSolve" => self.solve(),
            "skSetInitialGuess" => Ok(Ok(())),
            "skLineSegment" | "skArc" | "skCircle" | "skPoint" | "skEllipse" => self.entity(f, &call.args),
            "extrude" => self.extrude(&call.args),
            "revolve" => self.revolve(&call.args),
            "loft" => self.loft(&call.args),
            "fillet" => self.fillet(&call.args),
            "chamfer" => self.chamfer(&call.args),
            "hole" => self.hole(&call.args),
            "cPlane" => self.construction_plane(&call.args),
            "makeQuery" | "sQuery" | "makeId" => Ok(Ok(())),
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
        let (placement, turn) = match base_plane(plane) {
            Some(base) => (PlaneChoice::Base(base), PlaneTurn::NONE),
            None => {
                let face = match self.construction_plane_of(plane)? {
                    Some(on) => on,
                    None => self.face(plane)?,
                };
                // A face without a frame is no plane: the sketch fails as it regenerates.
                let turn = match self.face_frame(&face) {
                    Some(frame) => onshape_turn(&frame),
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
        (self.started)(self.part.features().len());
        let name = self.part.new_feature_name(Token::Sketch);
        let at = self.part.features().len();
        let blank = Sketch::new(name.clone(), BasePlane::Top.frame(false));
        let mut edits = open.edits.clone();
        let own = match &open.placement {
            PlaneChoice::On(face) if self.imprinted.contains(&open.id) => {
                match (self.imprint(face), blank.edit(&open.edits)) {
                    (Some((imprint, face)), Ok((own, _))) => own.regions().ok().inspect(|_| {
                        edits.push(imprint);
                        self.face_edges.insert(open.id.clone(), face);
                    }),
                    _ => None,
                }
            }
            PlaneChoice::On(_) | PlaneChoice::Base(_) => None,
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
        let entities: BTreeMap<String, Name> = open
            .entities
            .into_iter()
            .map(|(id, edit)| (id, names[edit][0].clone()))
            .collect();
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
        self.features.insert(open.id, name.clone());
        let feature = SketchFeature::new(name, open.placement, false, sketch);
        let at = self.part.insert(Feature::Sketch(feature));
        Ok(self.part.regenerate(at))
    }

    /// The edit that imprints the edges of the face `face` into a sketch on it: a projection (`Convert`) of the face,
    /// which stands for all its edges, as entities of the sketch that bound regions. Empty where the face cannot be
    /// resolved or the sketch has no entity for the image of one of its edges.
    ///
    /// Onshape imprints the face a sketch lies on into the sketch (the option `disableImprinting` of `newSketch`,
    /// false in every program of the library): the faces of its imprint are the regions of the sketch divided by the
    /// edges of the face, and closed by them, while `qSketchRegion` names the regions of the sketch's own entities.
    /// The translation gives the sketch feature the projection of the face, which the kernel derives anew at every
    /// regeneration, so that its regions are Onshape's imprint faces; the regions of the entities alone are kept for
    /// `qSketchRegion` (see [`Builder::sketch_query_regions`]).
    ///
    /// Only a sketch whose imprint faces a query of the program names gets them: the projected edges bound the regions
    /// of the feature, whose names, and so those of the faces of the features from them, change with them, which a
    /// `qSketchRegion` alone does not see in Onshape (library part 00206306: a fillet of the faces of an extrude of the
    /// regions of a sketch on a cap named other edges).
    ///
    /// Decision (the regions of the entities alone for both queries): measured on the library, 25 parts that built
    /// but differed had a face query of a region the edges of the face divide, where Onshape builds the piece next to
    /// the entity of the query, e.g. a boss without the hole of the cap it stands on, or a rectangle overhanging the
    /// face cut back to it. Of 54 parts with such a query that built right, the piece left out lies inside the part
    /// (a boss pushed into the face) or in the air beside it (a cut across the edge), where the whole region builds
    /// the same. Rejected: making these queries unsupported, which lost those 54 parts.
    fn imprint(&self, face: &Reference) -> Option<(SketchEdit, FaceEdges)> {
        let frame = self.face_frame(face)?;
        let state = self.state();
        let resolution = face.resolve(state, Need::One).ok()?;
        // A construction plane has no edges to imprint: the regions of the sketch are its imprint faces.
        if !matches!(resolution.hits[0], Located::Face(_)) {
            return None;
        }
        let derived = state.derived(DerivationKind::Convert, &resolution.hits, &frame).ok()?;
        let mut pieces = Vec::new();
        for hit in &resolution.hits {
            let Located::Face(f) = *hit else {
                continue;
            };
            // Inherit only sweep edges with a known source direction. A face merged from caps no longer identifies
            // a single sweep; see `Builder::runs_against_face`.
            let face = state.world().face(f);
            if matches!(face.name().stem().body(), NameBody::Merged { .. }) {
                continue;
            }
            for edge in face.edges() {
                let cap = edge.faces().any(|g| swept(g.name(), &[Token::Side]))
                    && edge.faces().any(|g| swept(g.name(), &[Token::Start, Token::End]));
                let rail = Self::swept_rail(edge);
                if !cap && !rail {
                    continue;
                }
                pieces.push(FaceEdge {
                    curve: edge.curve().clone(),
                    t0: edge.t0(),
                    t1: edge.t1(),
                    source_reversed: if rail {
                        Some(true)
                    } else {
                        self.swept_edge_direction(edge)
                    },
                });
            }
        }
        let edit = SketchEdit::AddDerivation {
            kind: DerivationKind::Convert,
            sources: vec![face.clone()],
            construction: false,
            derived,
        };
        Some((edit, FaceEdges { frame, edges: pieces }))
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

    /// The entity of the sketch `id` that its imprint ([`Builder::imprint`]) projected from the one edge of the model
    /// the query `query` names; empty if the sketch imprints no face, the query names no edge or several, or the face
    /// of the sketch does not have it.
    ///
    /// Addition: a vertex of an imprint edge where an entity crosses an edge of the face (`INTERSECT` of the edge and
    /// the entity) is a point of the sketch once the face is imprinted, and tells the piece of the entity as a vertex
    /// between two entities does; before, such vertices were left out.
    fn projected_entity(&self, id: &str, query: &Expr) -> Option<Name> {
        if !self.face_edges.contains_key(id) {
            return None;
        }
        let names = self.edge_names(query).ok()?;
        let [edge] = names.as_slice() else {
            return None;
        };
        let solved = &self.sketch_entry(id).ok()?.sketch;
        let mut projected = solved.entities().filter(|(_, e)| {
            e.derivation.is_some()
                && matches!(e.name.body(), NameBody::Created { sources, .. } if sources.contains(edge))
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

    /// The reversal of a segment of the sketch `id` against an inherited sweep edge, relative to a query of
    /// `entity`. Empty if no sweep edge supplies an inherited direction. Both query side and endpoints inherit it.
    ///
    /// Onshape's imprint keeps the edge of the face where an entity lies on it, and the sense of an imprint face query
    /// of such an entity refers to the direction of that edge. Measured on the library: of the 6 parts that built but
    /// differed with such a query (circles drawn on the rims of a face, a line on its side), the direction of the
    /// curve of the edge builds 4 right (00409914, 00430890, 00622325, 00814838), that of the entity none. Rejected:
    /// the direction of the loop of the face (its outer loop counterclockwise, its holes clockwise), which builds 2
    /// right. A cap edge inherits its swept entity's direction; a rail between two sides of the same sweep inherits
    /// the reverse of the kernel's direction along the motion ([`Builder::swept_rail`]). Using the native rail
    /// direction instead loses one of the two middle cut regions in 00009032 and reverses queries in 00307156; on the
    /// circular rails of a revolve, circles drawn on them selected the disc inside the rim instead of the ring outside
    /// it in 00379937 and 00741640 (axes along +z and -x, on either end of the part), and no part of the 10,000 of
    /// the library got worse. Rejected: inheriting every edge's native direction, which also turns a circle on the
    /// rim of a round left on a cap (00000716). Faces merged from caps also remain excluded:
    /// their rim no longer identifies a single sweep (00180094).
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] if the source direction is unknown, coincident sweep edges disagree, or
    /// the angular resolution cannot decide the alignment.
    ///
    /// # Cost
    /// Per edge of the face a projection of the middle of the segment.
    fn runs_against_face(
        &self,
        id: &str,
        segment: &SketchSegment,
        entity: &Name,
    ) -> Result<Option<bool>, TranslationError> {
        let Some(face) = self.face_edges.get(id) else {
            return Ok(None);
        };
        let t = 0.5 * (segment.t0 + segment.t1);
        let middle = face.frame.global(segment.curve.eval(t));
        let Some(direction) = segment.curve.derivative(t).normalized() else {
            return Ok(None);
        };
        let mut reversal = None;
        for edge in &face.edges {
            let (s, distance) = edge.curve.project(middle, edge.t0, edge.t1);
            let on = match compare_with_tolerance(distance, 0.0, MAX_LOCAL_TOL) {
                Comparison::Less | Comparison::Within => true,
                Comparison::Greater => false,
            };
            if !on {
                continue;
            }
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
            let inherited = edge
                .source_reversed
                .ok_or_else(|| unsupported("an inherited circle direction ambiguous in the source sketches"))?;
            let next = (against != inherited) != self.source_reversed(entity)?;
            if reversal.is_some_and(|previous| previous != next) {
                return Err(unsupported("conflicting inherited edge directions"));
            }
            reversal = Some(next);
        }
        Ok(reversal)
    }

    /// An extrude of regions of sketches, as Onshape's `extrude` defines its parameters:
    ///
    /// - `endBound` (by default `BLIND`): `BLIND` by `depth`, a negative depth turning the direction; `SYMMETRIC` by
    ///   `depth` in all, half of it to each side of the sketch; `THROUGH_ALL`; `UP_TO_NEXT`; `UP_TO_SURFACE` up to the
    ///   face or plane of `endBoundEntityFace`; `UP_TO_BODY` up to the part of `endBoundEntityBody`; `UP_TO_VERTEX` up
    ///   to the vertex or point of a sketch of `endBoundEntityVertex` ([`Builder::end_condition`]). A bound that is not
    ///   blind ignores the depth the program still writes (the default of the field Onshape hides): neither its value
    ///   nor its sign acts.
    /// - `oppositeDirection` against the normal of the sketch.
    /// - `hasSecondDirection`: a second side with `secondDirectionBound`, `secondDirectionDepth` and the entity of its
    ///   bound (`secondDirectionBoundEntityFace`, …), against the normal unless `secondDirectionOppositeDirection` is
    ///   false.
    /// - `operationType` and the scope of the operation ([`Builder::sweep`]).
    ///
    /// Decision for the entities of the other bounds (`endBoundEntityFace` beside `UP_TO_BODY`, `endBoundEntity` beside
    /// `UP_TO_NEXT`, …): Onshape's extrude reads only the entity of the bound in effect, so the others are the hidden
    /// remains of the dialog and change nothing, as `offsetDistance` without `hasOffset`. Measured on the library: 3
    /// of the 8 extrudes up to a part carry a face beside the part. Rejected: refusing them, which would leave extrudes
    /// unbuilt for parameters Onshape does not read.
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
                // The offset of an end bound up to a face, which acts only with `hasOffset`; without it, it is the
                // default (25 mm or 1 in) that the later programs of the library write. Measured: 142 of 150 parts
                // built right among those programs carry it. Its direction and the offset of the second direction
                // likewise act only with their switches.
                | "offsetDistance"
                | "offsetOppositeDirection"
                | "secondDirectionOffsetDistance"
                | "secondDirectionOffsetOppositeDirection"
                | "hasSecondDirection"
                | "secondDirectionDepth"
                | "secondDirectionOppositeDirection"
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
                "hasDraft" | "hasOffset" | "hasSecondDirectionDraft" | "hasSecondDirectionOffset" => {
                    *value == Expr::Bool(false)
                }
                "surfaceEntities" => is_empty_union(value),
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
        let extent = if symmetric && first == Bound::ThroughAll {
            // Decision: Onshape's symmetric extrude through all goes through all on both sides; the kernel has no
            // symmetric extent through all, because the end of a side through all lies beyond the part by a margin
            // and no cut or intersection depends on it, so it is two sides through all.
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
            // false), each turned by a negative depth of a blind bound. Onshape's extrude splits the tool at the
            // sketch exactly where the two differ, so they lie on opposite sides only then.
            let second_against = (map.get("secondDirectionOppositeDirection") != Some(&Expr::Bool(false)))
                != turns(second_bound, second);
            if second_against == flip {
                return Err(unsupported("extrude second direction on the side of the first"));
            }
            // Decision: Onshape extrudes two directions of which one has the blind depth 0 to the other side only;
            // the kernel's two sides each need a positive length (`LengthNotPositive`), so that extrude is one side.
            // Rejected: two extrudes, which would split the faces the program names.
            if none(first, depth) {
                flip = !flip;
                ExtrudeExtent::OneSide(self.end_condition(map, "secondDirectionBound", second_bound, second)?)
            } else if none(second_bound, second) {
                ExtrudeExtent::OneSide(self.end_condition(map, "endBound", first, depth)?)
            } else {
                ExtrudeExtent::TwoSides {
                    first: self.end_condition(map, "endBound", first, depth)?,
                    second: self.end_condition(map, "secondDirectionBound", second_bound, second)?,
                }
            }
        } else {
            ExtrudeExtent::OneSide(self.end_condition(map, "endBound", first, depth)?)
        };
        self.sweep(id, map, &Sweep::Extrude { extent, flip })
    }

    /// The end condition of the bound `bound` of the extrude `map` under the key `key` (`endBound` or
    /// `secondDirectionBound`) with the depth `depth`: blind by the magnitude of the depth, through all, up to next,
    /// or up to the object the entity of the bound names, `<key>EntityFace`, `<key>EntityBody` or `<key>EntityVertex`
    /// ([`Builder::end_plane`], [`Builder::end_body`], [`Builder::end_point`]).
    ///
    /// # Errors
    /// [`TranslationError::Syntax`] for a missing entity; [`TranslationError::Unsupported`] for an entity of several
    /// objects; those of the three.
    fn end_condition(&self, map: &Expr, key: &str, bound: Bound, depth: f64) -> Result<EndCondition, TranslationError> {
        let entity = |suffix: &str| -> Result<&Expr, TranslationError> {
            let union = map
                .get(&format!("{key}{suffix}"))
                .ok_or_else(|| syntax(&format!("the entity of the bound {key}")))?;
            single(union).ok_or_else(|| unsupported(&format!("an end {key} of several objects")))
        };
        Ok(match bound {
            Bound::Blind | Bound::Symmetric => EndCondition::Blind(depth.abs()),
            Bound::ThroughAll => EndCondition::ThroughAll,
            Bound::UpToNext => EndCondition::UpToNext,
            Bound::UpToFace => EndCondition::UpToFace(self.end_plane(entity("EntityFace")?)?),
            Bound::UpToBody => EndCondition::UpToBody(self.end_body(entity("EntityBody")?)?),
            Bound::UpToVertex => EndCondition::UpToVertex(self.end_point(entity("EntityVertex")?)?),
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

    /// A revolve of regions of sketches about a line of a sketch or a straight edge, as Onshape's `revolve` defines
    /// its parameters:
    ///
    /// - `revolveType`: `FULL` (the default) a full turn, `ONE_DIRECTION` by `angle`, `SYMMETRIC` by `angle` in all,
    ///   half of it to each side of the sketch, `TWO_DIRECTIONS` by `angle` and the other way by `angleBack`.
    /// - `oppositeDirection` turns the other way about the axis, as the kernel's `flip`.
    /// - `operationType` and the scope of the operation as for an extrude ([`Builder::sweep`]); only the default
    ///   scope, all parts.
    /// - `bodyType` only `SOLID`, the default.
    ///
    /// Decision for the parameters of a surface (`surfaceEntities`, `surfaceOperationType`): Onshape's revolve reads
    /// them only for a body of the type `SURFACE`, which the translation does not support; for a solid they are the
    /// hidden remains of the dialog and change nothing. Measured on the library: 326 of the 1129 revolves of the 902
    /// parts that stopped at the revolve carry them. Rejected: refusing them as unsupported, which would leave more
    /// than a quarter of the revolves unbuilt for parameters Onshape does not read.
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
                "bodyType" => matches!(value, Expr::Name(n) if n.ends_with(".SOLID")),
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
                    // Decision: both directions together by more than a full turn, which the kernel's revolve refuses
                    // (`AngleAboveFullTurn`), are unsupported, not failed: Onshape builds a shape from them by a rule
                    // the library does not tell. Measured: 300° and 330° build 330° of the turn, not a full one, and
                    // the caps of the only other such revolve (82° and 320°) are named by later queries, which a full
                    // turn does not have. Rejected: a full turn, which builds the first part wrong.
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

    /// The reference to the axis of a revolve its query names: a line of a sketch (`sQuery`), or the one straight edge
    /// an edge query names ([`Builder::edge_names`]).
    ///
    /// Onshape also takes the axis of a circle, an arc or a cylindrical face, its line through the centre along the
    /// normal; the kernel's revolve takes lines only, so these are unsupported, not failed.
    ///
    /// # Errors
    /// [`TranslationError::Query`] if the query names no entity a sketch has, or no edge;
    /// [`TranslationError::Unsupported`] for an entity or an edge that is not straight, for another query, e.g. of a
    /// face, and for an edge query that names several edges.
    fn revolve_axis(&self, query: &Expr) -> Result<Reference, TranslationError> {
        if let Some((sketch, entity)) = sketch_entity(query) {
            let name = self
                .sketches
                .get(sketch)
                .and_then(|entities| entities.get(entity))
                .cloned()
                .ok_or_else(|| query_error("an axis a sketch has", query))?;
            let solved = &self.sketch_entry(sketch)?.sketch;
            let Ok(SketchObject::Entity(entity)) = solved.object(&name) else {
                return Err(query_error("an entity of a sketch", query));
            };
            if !matches!(solved.entity(entity).geometry, EntityGeometry::Line(_)) {
                return Err(unsupported("a revolve axis of a sketch curve that is no line"));
            }
            return reference(self.state(), name);
        }
        let edge = matches!(query, Expr::Call(_, args) if args.get(2) == Some(&Expr::Name("EDGE".to_string())));
        if !edge {
            return Err(TranslationError::Unsupported(format!(
                "revolve axis {}",
                describe(query)
            )));
        }
        let name = match self.edge_names(query)?.as_slice() {
            [one] => one.clone(),
            [] => return Err(query_error("an axis named so", query)),
            [_, _, ..] => return Err(unsupported("a revolve axis named by several edges")),
        };
        let world = self.state().world();
        let straight = world
            .edges()
            .iter()
            .any(|(_, e)| e.name() == Some(&name) && matches!(e.curve(), Curve::Line(_)));
        if !straight {
            return Err(unsupported("a revolve axis of an edge that is not straight"));
        }
        reference(self.state(), name)
    }

    /// Inserts the construction plane `cPlane` of the program as a plane feature and regenerates it. The objects of its
    /// `entities` keep their order, which decides the side of the normal of a plane through three points and which of
    /// two planes or lines counts first.
    ///
    /// By its `cplaneType`, with what each takes: `OFFSET` a plane and its `offset`, against the normal with
    /// `oppositeDirection`; `PLANE_POINT` a plane and a point; `THREE_POINT` three points; `LINE_POINT` a line and a point;
    /// `CURVE_POINT` a curve and a point; `MID_PLANE` two planes, with `flipAlignment` the other bisecting plane, or a line,
    /// or two points; `LINE_ANGLE` a line, its `angle`, the other way with `oppositeDirection`, and possibly a plane, a
    /// point or a second line. These other flags and `offset` mean nothing for the other types: the frames the library
    /// stores for sketches on such planes do not depend on them. `width` and `height` are the size of its display.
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

    /// The object of an entity of a construction plane, by the type of entity its query names.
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
        if let Some(plane) = self.construction_plane_of(query)? {
            return Ok(PlaneObject::Plane(PlaneChoice::On(plane)));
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
        let entities = self.sketches.get(sketch).ok_or_else(missing)?;
        let (name, part) = point_entity(entities, id).ok_or_else(missing)?;
        let solved = &self.sketch_entry(sketch)?.sketch;
        let Ok(SketchObject::Entity(entity)) = solved.object(name) else {
            return Err(missing());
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
            _ => return Err(missing()),
        };
        Ok(solved.point(point).name.clone())
    }

    /// The name of the vertex a query of the model names:
    ///
    /// - The `CAP_VERTEX` of an extrude or a revolve from entities, `isStart`: the vertex in which the cap edges of these
    ///   entities meet ([`Builder::edge_names`] of their `CAP_EDGE`s).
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

    /// Inserts the tool features of the extrude or revolve `id` of the program with the parameters `map`, which sweep
    /// its regions by `sweep`: the regions of its `entities` grouped by sketch ([`Builder::regions`]), one feature per
    /// group, with its `operationType` (`NEW` by default, `ADD`, `REMOVE` or `INTERSECT`) on the bodies of the part.
    ///
    /// # Errors
    /// [`TranslationError::Query`] if the entities name no region; [`TranslationError::Unsupported`] for another
    /// operation and for an intersection of regions of several sketches; those of [`Builder::regions`].
    fn sweep(&mut self, id: &str, map: &Expr, sweep: &Sweep) -> Step {
        let what = sweep.what();
        let entities = map
            .get("entities")
            .ok_or_else(|| syntax(&format!("the regions of the {what}")))?;
        let groups = self.regions(entities)?;
        if groups.is_empty() {
            return Err(query_error("a region", entities));
        }
        let kind = result_kind(map, what, groups.len() == 1)?;
        let name = self.part.new_feature_name(sweep.token());
        self.features.insert(id.to_string(), name.clone());
        if kind == ResultKind::Add {
            self.added.insert(id.to_string());
        }
        for (k, regions) in groups.into_iter().enumerate() {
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

    /// The operation of the tool feature named `name` of `regions` swept by `sweep` with the result kind `kind`, on the
    /// bodies of the part: an `Add` on those its tools touch ([`Builder::touched`]), a new body where they touch none;
    /// a removal and an intersection on every body.
    ///
    /// # Errors
    /// [`TranslationError::Query`] if a body cannot be referred to.
    ///
    /// # Cost
    /// That of [`Builder::touched`] for an `Add`, a reference per body.
    fn tool_operation(
        &mut self,
        kind: ResultKind,
        name: &Name,
        regions: &[Reference],
        sweep: &Sweep,
    ) -> Result<ToolOperation, TranslationError> {
        let all = self.body_names();
        let scope = if kind == ResultKind::Add {
            self.touched(name, regions, sweep, all.clone())
        } else {
            all.clone()
        };
        let bodies = |names: &[Name]| -> Result<Vec<Reference>, TranslationError> {
            names.iter().map(|n| reference(self.state(), n.clone())).collect()
        };
        Ok(match kind {
            ResultKind::Add if scope.is_empty() => ToolOperation::NewBody,
            ResultKind::Add => ToolOperation::Add(bodies(&scope)?),
            ResultKind::Remove => ToolOperation::Remove(bodies(&all)?),
            ResultKind::Intersect => ToolOperation::Intersect(bodies(&all)?),
            ResultKind::New => ToolOperation::NewBody,
        })
    }

    /// A loft through regions of planar sketches, as Onshape's `loft` defines its parameters:
    ///
    /// - `sheetProfilesArray`: per entry the regions its `sheetProfileEntities` names, one section, in the order of the
    ///   array; each entry names regions of one sketch, and no two entries the same sketch. An entry that names a
    ///   point (a query of a `VERTEX`) or a face of a body (a query of a `FACE` that is no imprint of a sketch) is a
    ///   section the kernel's loft does not take yet.
    /// - `operationType` and the scope of the operation as for an extrude ([`Builder::sweep`]); the loft is one
    ///   feature, so an intersection is one too.
    /// - The start of the matching, which the program does not carry, as Onshape chooses it ([`Builder::loft_start`]).
    /// - `connections` where `matchConnections` is true ([`Builder::loft_connection`]), and `guidesArray` where
    ///   `addGuides` is true ([`Builder::loft_guide`]).
    ///
    /// Start and end conditions, a spine, wire profiles, a body type and added sections are options the kernel's loft
    /// does not have, each unsupported with its own reason; `false` for a switch of them is its default and changes
    /// nothing.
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
                "wireProfilesArray" => "loft wireProfilesArray",
                "bodyType" => "loft bodyType",
                "addSections" | "sectionCount" => "loft addSections",
                _ => {
                    return Err(TranslationError::Unsupported(format!("loft {key} {}", describe(value))));
                }
            };
            return Err(unsupported(reason));
        }
        let Some(Expr::List(profiles)) = map.get("sheetProfilesArray") else {
            return Err(syntax("the profiles of a loft"));
        };
        let mut sections: Vec<Vec<Reference>> = Vec::with_capacity(profiles.len());
        let mut sketches: Vec<u32> = Vec::with_capacity(profiles.len());
        for profile in profiles {
            let entities = profile
                .get("sheetProfileEntities")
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
                return Err(unsupported("loft point section"));
            }
            if queries.iter().any(|q| is_body_face_query(q)) {
                return Err(unsupported("loft face section"));
            }
            let section = match <[Vec<Reference>; 1]>::try_from(self.regions(entities)?) {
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
        let kind = result_kind(map, "loft", true)?;
        let naming = self.loft_naming(&sketches, &sections);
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
        };
        let name = self.part.new_feature_name(sweep.token());
        self.features.insert(id.to_string(), name.clone());
        if kind == ResultKind::Add {
            self.added.insert(id.to_string());
        }
        let regions: Vec<Reference> = sections.into_iter().flatten().collect();
        let operation = self.tool_operation(kind, &name, &regions, &sweep)?;
        Ok(self.insert_tool(id, name, regions, &sweep, operation))
    }

    /// What tells the faces of a loft through the sections `sections` in the sketches `sketches` (indices in the state)
    /// apart: the sketches of its first and its last section, and the entities of the loops of every section, in
    /// order around each loop, each entity once where its pieces follow each other. A section whose profile cannot be
    /// read adds no loops; its faces are then named by the entities alone.
    ///
    /// # Cost
    /// The profile of each section.
    fn loft_naming(&self, sketches: &[u32], sections: &[Vec<Reference>]) -> LoftNaming {
        let state = self.state();
        let ends = [sketches[0], sketches[sketches.len() - 1]].map(|k| state.sketch_at(k).name.clone());
        let mut loops = Vec::new();
        for (&sketch, section) in sketches.iter().zip(sections) {
            let regions: Vec<Name> = section.iter().map(|r| r.name().clone()).collect();
            let Ok(profiles) = state.sketch_at(sketch).sketch.profiles(&regions) else {
                continue;
            };
            for lp in profiles.iter().flat_map(|p| &p.loops) {
                let mut entities: Vec<Name> = Vec::new();
                for segment in &lp.segments {
                    if entities.last() != Some(&segment.entity) {
                        entities.push(segment.entity.clone());
                    }
                }
                if entities.len() > 1 && entities.first() == entities.last() {
                    entities.pop();
                }
                loops.push(entities);
            }
        }
        LoftNaming { ends, loops }
    }

    /// The start of the matching of a loft through the sections `sections` in the sketches `sketches` (indices in the
    /// state), as Onshape chooses it: the start of the first line or arc that is no construction geometry, as the
    /// program draws it, in the sketch of the first section whose profile has corners. None where no section has
    /// corners (rings against rings start at their seams) or that sketch has no such line or arc.
    ///
    /// Decision, measured on the references of lofts (a ring against a loop with corners): where a ring is split
    /// unevenly against the corners, the split begins in the direction of the start of the first entity of the
    /// sketch, at the first or the last section alike (100 of 101). It is no geometric rule, so the kernel's loft takes
    /// it as a parameter, which the program does not carry. Rejected: the default of the kernel, the smallest corner,
    /// which builds those lofts in another shape.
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
    /// ConstructionObject.NO)`), or the edges an edge query names ([`Builder::edge_names`]). Onshape joins the curves
    /// of one guide into a chain, as the kernel's loft joins the curves that share their ends. The kernel's guide holds
    /// the position of the loft only, which is Onshape's `DEFAULT`; its magnitude then means nothing.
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
            curves.extend(self.guide_curves(query)?);
        }
        Ok(curves)
    }

    /// The curves one query of a guide of a loft names (see [`Builder::loft_guide`]).
    ///
    /// # Errors
    /// Those of [`Builder::loft_guide`] for the query.
    fn guide_curves(&self, query: &Expr) -> Result<Vec<Reference>, TranslationError> {
        if let Some((sketch, entity)) = sketch_entity(query) {
            let name = self
                .sketches
                .get(sketch)
                .and_then(|entities| entities.get(entity))
                .cloned()
                .ok_or_else(|| query_error("a guide a sketch has", query))?;
            let solved = &self.sketch_entry(sketch)?.sketch;
            let Ok(SketchObject::Entity(entity)) = solved.object(&name) else {
                return Err(query_error("an entity of a sketch", query));
            };
            if matches!(solved.entity(entity).geometry, EntityGeometry::Point(_)) {
                return Err(unsupported("a loft guide of a point"));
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
            return Err(TranslationError::Unsupported(format!("loft guide {}", describe(query))));
        }
        let names = self.edge_names(query)?;
        if names.is_empty() {
            return Err(query_error("a guide named so", query));
        }
        names.into_iter().map(|name| reference(self.state(), name)).collect()
    }

    /// The connection `{ "connectionEntities": qUnion([…]), "connectionEdgeQueries": …, "connectionEdgeParameters": … }`
    /// of a loft through the sections in the sketches `sketches` (indices in the state, in the order of the sections):
    /// per section the one point of its sketch among the entities, the start or the end of an entity
    /// (`sQuery(id + "F0.wireOp", VERTEX, "E1.end")`), as the fraction 0 or 1 of the range of its curve, which runs from
    /// the start of the entity to its end. Onshape uses the connections only where `matchConnections` is true; the
    /// caller reads them only then.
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
    /// notch, 16.695 mm² in Onshape. Without it, or with `true`, the program leaves the overflow to the defaults of its
    /// system, which resolve it by the convexity of the
    /// overflowed edge as the blend does, [`Overflow::ByConvexity`].
    ///
    /// `tangentPropagation` propagates only when the program says `true`: a parameter the program leaves out is unset,
    /// which the language reads as false, and no program of the library writes `false`. Library part 00513087 shows it:
    /// its two rounds of radius 5 without the parameter are two cylinders in the reference, and propagated they run on
    /// over the arcs of an earlier round into a pocket.
    ///
    /// A conic cross section, variable radii, a partial fillet and settings per vertex are unsupported, each with its
    /// own reason; chamfers are another operation.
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
                "crossSection" => matches!(value, Expr::Name(n) if n.ends_with(".CIRCULAR")),
                // The shape of a conic cross section, which the cross section reports first.
                "rho" => !matches!(map.get("crossSection"), Some(Expr::Name(n)) if !n.ends_with(".CIRCULAR")),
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
        let feature = FilletFeature::new(name, vec![FilletSet { targets, radius }], propagate).with_overflow(overflow);
        let at = self.part.insert(Feature::Fillet(feature));
        Ok(self.part.regenerate(at))
    }

    /// A chamfer along edges and the edges of faces, with or without tangent propagation, as a fillet reads them.
    ///
    /// `width` alone or `ChamferType.EQUAL_OFFSETS` is [`ChamferMeasure::Equal`]. `ChamferType.TWO_OFFSETS` with
    /// `width1` = `width2`, and `ChamferType.OFFSET_ANGLE` at 45°, have equal offsets at a right-angled edge and no side,
    /// and are equal measures too: `oppositeDirection` means nothing for them. Any other measure has a side per edge
    /// ([`Self::chamfer_flips`]): the edges that want the same `flip` make a set.
    ///
    /// Measured on the library by where the reference has the contact curves: at right-angled edges `width1` and the
    /// `width` of an angle are the distance of the contact curve from the edge on the first face, `width2` and
    /// `width` · tan(`angle`) on the other (488 edges with an angle, 389 with two offsets). `width` at 45° is the distance
    /// on either face at 185 of 203 edges; the others are cut by later features. Too few edges of the library are not
    /// right-angled (11 among 1,189) to settle what the numbers mean there.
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
            // An angle of 45 degrees is an equal chamfer at every opening, as parts of the other system show: at an edge
            // whose normals enclose 45 degrees (where a chord at that angle would never reach the other support) the
            // contact curves of three parts lie at width · tan(a/2) on both sides, those of an equal chamfer.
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
        let at = self
            .part
            .insert(Feature::Chamfer(ChamferFeature::new(name, sets, propagate)));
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
    /// follow for which face of an edge the first number of a chamfer is measured on. Edges in the order of their queries:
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
    /// Decision: per edge, with the reference used only to find the rule. Measured by the contact curves the reference
    /// has, at edges with a side: 162 of 166 edges of the 10,000 parts it was found on (83 of 85 features), and 393 of 412
    /// edges of the parts out of a further 2,000 with a chamfer, which it had not seen (95.4 %; 181 of 192 features).
    /// Built and audited: 57 of 62 parts of the first set have the shape of their reference, 110 of 126 of the second.
    /// Rule 1 without the exception for merged faces: 389. The edge of a mirrored entity follows the same rule (4 of 4).
    /// Rejected: the direction of our edge alone (29 parts left of it, 49 right of it), the entity's region side, the
    /// sense of the extrude and the order of the numbers, none of which tell the features apart; a set per chain that
    /// keeps a chain direction, which fails at two parallel edges of one cap.
    ///
    /// A cap face named as a whole starts from the edge next to its sketch entity that comes first by
    /// [`sketch_entity_order`], as a cap edge; the other edges share the cap, so that the rule above keeps it in its role.
    /// Measured the same way: 16 of 17 features with a labelled edge (272 of 274 edges) on the parts it was looked for on.
    /// On 150 parts with such a chamfer it had not seen, 38 build through: 35 have the shape of their reference.
    /// Rejected: the selected face as the first face, right at only 7 of those; the first entity in the order of the
    /// sketch whatever its kind, right at 14 of 19. A side face named as a whole has too little data: 2 features, that
    /// disagree. They stay unsupported.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] with `chamfer side of a face` for `entities` that name a face that is no cap or
    /// a cap with no edge beside a sketch entity; with `chamfer side of a <kind>` where the rule has to decide by a kind
    /// of query it has no data for.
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
        // Decision: a query that names nothing drops out of the union, as Onshape evaluates a union: the edge it named
        // is gone by this feature, e.g. merged away by a boolean. Only a union that names nothing at all fails.
        // Measured on the library: of the 101 parts whose translation failed at such a query and now gets further, 41
        // build right, 16 differed from their references and 44 stop at something else; no correct part changes. Of
        // those differences most were a query that should have named an edge, which [`Self::walls_of`] and
        // [`entity_origins`] now find. Rejected: failing the translation at the first such query, which refused parts
        // that build right with the rest of their edges.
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
    /// [`TranslationError::Query`] for a query that is neither of an edge nor of a face or does not resolve; what resolving
    /// it reports otherwise.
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
    /// a cap edge of that tool whose cap lay on a plane face of the body is now the edge of its wall on that face, and a
    /// swept edge of it with an entity of an older sketch is now the edge between its wall and the wall of that entity.
    /// A merge or a split names what the edges it derives from name. Nothing for any other query; a query that fails so
    /// names nothing.
    ///
    /// Decision: an added tool loses a cap to the face it lies on, and the edge of that cap goes on as the rim of the wall
    /// on that face, in the plane of the cap. A tool that removes has no cap in the body at all, and a first feature no
    /// boolean: what such a query does not find is gone, or was never there in the reference. Measured on the library
    /// among the parts whose union names nothing: 00690440 and 00525448 build right so, as they did when every query was
    /// read so. Rejected: every query read so, also those of tools that remove (`COPY`), which rounded edges their
    /// references leave sharp: 00279428 one rim of a slot too many, 295 mm³ off of 242,855; 00451798 and 00334011
    /// likewise. Rejected: reading so also beside a query that names something, which 17 parts refute: only the original
    /// models of those programs round such edges (00187318).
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
                self.edges_meeting(&[EdgeCriterion::Sides { creators, walls }])
                    .unwrap_or_default()
            }
            _ => Vec::new(),
        }
    }

    /// Whether the edge `name` lies between a face of `wall` and a plane perpendicular to that face at the edge: the plane
    /// of a cap, across the sweep of the wall.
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
    /// ([`point_entity`]) no sketch has. Onshape evaluates such a query to nothing, as any object the program does not
    /// have.
    ///
    /// Measured on the library: the programs of 00281402, 00426483, 00673209, 00766700 and 00866956 name features by raw
    /// ids that no statement of theirs creates (e.g. `F76PTgu7nN6sp4q_1`), and 00139955 names a fillet of a later
    /// statement.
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
    /// its criteria.
    fn edge_names(&self, query: &Expr) -> Result<Vec<Name>, TranslationError> {
        self.edges_meeting(&self.edge_criteria(query)?)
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
                // Decision: a merge names one edge from all the edges it derives from, and an edge it derives from that
                // is gone leaves nothing to name. Library part 00059484 merges the rim of a wall with the start edge of
                // the pocket that took that rim's cap edge away, and the reference of its program has no such round.
                // Rejected: the edges of any of them, which rounds that wall.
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
        // Decision: an edge of the profile of a hole is unsupported. The swept edge of `core_line_2` and `core_line_3`
        // is the rim of the bore at the start of the hole ([`Builder::hole_face`]); in the kernel that is the edge
        // between the face `Bore` and the face the hole starts on, which no name of the kernel tells from the rim where
        // a hole through all leaves the part. Rejected: the rim nearest to the point along the axis, which would repeat
        // where the kernel puts the axis and the start of a hole.
        if hole_instance(op).is_some() {
            return Err(unsupported(&format!("edge query of a hole {}", describe(query))));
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
                // Decision: as for a swept edge, an entity lying on another whose piece the region names by the other
                // names the wall of that other, and one without such a wall is left out, where a wall is left. Library
                // part 00359372 names the bottom edge of a block by the line of that block and the shorter line of a
                // second block lying on it, and builds right so. Rejected: a face from every entity, which names no
                // edge there.
                let walls = self.walls_of(&creators, &entities);
                let named = if walls.is_empty() {
                    vec![entities]
                } else {
                    one_of_each(&walls)
                };
                // Decision: a cap the boolean took away names nothing. A tool added on the face of a body loses the cap
                // lying on that face, and the query then drops out of the union. Measured on the library, naming
                // instead the edge of the wall on the plane of the cap: 17 parts stop building like their references
                // from the program, among them 00187318, whose rounds only the original model has. Rejected for that
                // reason.
                Ok(named
                    .into_iter()
                    .map(|entities| {
                        let side = FaceCriterion {
                            creators: creators.clone(),
                            roles: &[Token::Side],
                            entities: entities.clone(),
                            rule: FaceRule::Each,
                            scope: Vec::new(),
                        };
                        let cap = FaceCriterion {
                            creators: creators.clone(),
                            roles,
                            entities,
                            rule: FaceRule::Each,
                            scope: Vec::new(),
                        };
                        EdgeCriterion::Between(vec![side], vec![cap])
                    })
                    .collect())
            }
            Some("SWEPT_EDGE") => {
                // Decision: Onshape names a swept edge by every entity that meets at its vertex, also by one lying
                // on another there whose piece the region names by the other: an edge of a rectangle lying on the
                // edge of a rectangle beside it, where the regions are united into one profile. That entity bounds no
                // face of the feature, in the kernel as in Onshape, and is left out, as an entity the sketch does not
                // have, where at least two walls are left ([`Self::walls_of`]); otherwise the edge lies beside a face
                // of no entity of the feature, and the query keeps all its entities, which name no edge. Measured on
                // the library, with the merged faces of `EdgeCriterion::Sides`: of the parts whose translation failed
                // at an edge or a face named so, 81 without a revolve now get further, 28 of them build right and 3
                // wrong; of the 8 such parts with a revolve 3 build right; no other part changes. Rejected: requiring
                // a face of every entity, which leaves these edges unnamed.
                // Decision: an entity of an older sketch is no wall of the tool, also where the tool lies against the
                // wall of that entity, and with fewer than two walls left the query names nothing. Measured on the
                // library, taking the older wall as one of the two: 5 parts stop building like their references from
                // the program (00557666, 00838639, 00004952, 00926103, 00885191), only their original models round
                // those edges, and no part builds right that did not. Rejected for that reason.
                let walls = self.walls_of(&creators, &entities);
                let walls = if walls.len() >= 2 {
                    walls
                } else {
                    entities.into_iter().map(|e| vec![e]).collect()
                };
                if walls.len() < 2 {
                    return Err(TranslationError::Unsupported(format!("edge query {}", describe(query))));
                }
                Ok(vec![EdgeCriterion::Sides { creators, walls }])
            }
            _ => Err(TranslationError::Unsupported(format!("edge query {}", describe(query)))),
        }
    }

    /// The criteria of a `BLEND_EDGE` of the fillet or chamfer `id`: the edge between its face `Blend` from the edge
    /// `blendedFrom` names first and the face `blendedInto` names, where its contact curve lies; with an empty
    /// `blendedInto` the edge between its faces `Blend` from the two edges `blendedFrom` names, where two bands meet at a
    /// corner. The edges a blend comes from no longer exist; their names live on as the sources of those faces.
    ///
    /// Decision: a `SPLIT` face in `blendedInto` is the piece its `TD` names, not every piece of that face. Library part
    /// 00096780 names the edge between a chamfer and the piece of the top beside a slot, and a later cut parted that
    /// piece from the one the chamfer lies on: the query names no edge, and its reference does not round the four
    /// edges where the chamfers meet the top. Rejected: every piece of the face, which rounded them, 12 mm of edge in
    /// that part.
    ///
    /// An `OD(i)` among the data tells the pieces of one such edge apart by an order the kernel does not reproduce: it
    /// is unsupported with its own reason. Rejected: all pieces, which blends more than the program names.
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
    /// disambiguates and takes no piece away (measured on the library: 00521602, 00651692 build right with all pieces).
    ///
    /// Decision: without these the query named every piece of the derived edge. Library part 00180610 rounded the
    /// piece that lies on the old side instead of the one on the face that was added, 30 mm³ off per side; 00565789
    /// rounded the piece of an edge beyond a slot too, a face more than the reference. Rejected: a choice by position
    /// along the edge, which the query does not name.
    ///
    /// Decision: `edge_of_tool` says that the derived edge belongs to the tool of the boolean; `of_tool` tells that of
    /// a query. Where the face that `topologyDisambiguationEdgeConnected` names lies on a body the tool was added to, a
    /// piece of the edge of the tool stays beside its own swept face and that face only tells which piece, the one that
    /// touches it. What the tool lost against that face is no edge of the tool any more: library part 00490262 adds a
    /// plate to the end face of a revolved body, and of the edge of the plate along that face its reference rounds the
    /// piece beyond the rim of the end face, not the piece on it. Rejected: the piece on that face as for an edge of
    /// the older body (00180610), which rounds the piece the reference leaves alone.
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
    /// wall is left out, a choice two entities share counts once.
    ///
    /// Decision: an entity lying on the wall of another still names that wall. Library part 00986368 rounds the corner
    /// of a plate by a short line lying on the end of its long side, and the wall there carries the name of the long
    /// line; 00980791 rounds it by a construction line under two lines of the profile, either of which carries the wall
    /// there. Their references have those rounds. Rejected: leaving such an entity out, which leaves a swept edge one
    /// entity and names nothing.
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

    /// The entities, sorted and each once, whose names the pieces of the region boundaries of the sketch of `entity`
    /// carry that lie on `entity` ([`SketchSegment::lies_on`]), which may be construction geometry, itself not among
    /// them. Empty for what is no entity with a curve of a sketch.
    ///
    /// # Cost
    /// One measurement per segment of the loops of the regions of that sketch.
    fn carriers(&self, entity: &Name) -> Vec<Name> {
        let NameBody::Numbered { owner: Some(owner), .. } = entity.body() else {
            return Vec::new();
        };
        let Some(entry) = self.state().sketch(owner) else {
            return Vec::new();
        };
        let Ok(SketchObject::Entity(id)) = entry.sketch.object(entity) else {
            return Vec::new();
        };
        let Ok(Some(curve)) = entry.sketch.entity_curve(id) else {
            return Vec::new();
        };
        let mut found: Vec<Name> = entry
            .regions
            .iter()
            .flat_map(|region| &region.loops)
            .flat_map(|lane| &lane.segments)
            .filter(|segment| segment.entity != *entity && segment.lies_on(&curve))
            .map(|segment| segment.entity.clone())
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

    /// The bodies of `all` that the tools of an `Add` named `name` of `regions` swept by `sweep` touch, as Onshape adds
    /// them: a part the tools do not touch stays as it is, also where it touches another part that they touch.
    ///
    /// First the tools alone, from a preview of the feature without a boolean: a body whose box misses the boxes of
    /// all tools (each grown by the largest tolerance) touches none of them. If at most one body is left, it is the
    /// scope: a tool that does not touch it after all stays a body of its own through [`Builder::separate`]. Otherwise
    /// each of the bodies left is tried as the only scope of the feature in a preview: the kernel's `Add` fails with
    /// `NoContact` for all regions exactly if no tool touches the body. A preview that fails otherwise keeps the body
    /// in the scope, so that the feature itself reports the failure.
    ///
    /// Decision: the kernel's `Add` unites every body of its scope with the tools and so with each other, by its
    /// documented rule; Onshape's (`booleanBodies` with the tools grouped with the parts they touch) leaves parts
    /// that only touch each other apart. The translation narrows the scope to what Onshape unites. Whether a tool
    /// touches a body is the boolean's decision, within the tolerances of both; the boxes only spare the booleans
    /// of the bodies far from the tools. Measured on the library: the 15 parts traced to the scope of `Add` build as
    /// with a preview per body, with 12 previews with a boolean instead of 72, and of 500 parts none changes, with
    /// 35 such previews instead of 69. Rejected: the boxes alone, which overlap for bodies that do not touch; one
    /// preview with every body, whose union also joins the bodies that only touch each other; and a contact test of
    /// its own, which would repeat the first phases of the boolean (its candidates, events and cut curves) in the
    /// translator, a second implementation of what the boolean decides.
    ///
    /// # Cost
    /// For one body none; otherwise a preview of the feature without a boolean, the box of every body, and a preview
    /// with a boolean per body whose box meets that of a tool, if there are two or more.
    fn touched(&mut self, name: &Name, regions: &[Reference], sweep: &Sweep, all: Vec<Name>) -> Vec<Name> {
        if all.len() < 2 {
            return all;
        }
        let trial = |operation: ToolOperation| sweep.feature(name.clone(), regions.to_vec(), operation);
        let at = self.part.insert(trial(ToolOperation::NewBody));
        let reach = |body: BodyRef<'_>| body.bounding_box(&Transform::IDENTITY).expanded(MAX_LOCAL_TOL);
        let tools: Vec<Box3> = match self.part.preview(at) {
            Ok(state) => state
                .bodies()
                .iter()
                .map(|&b| state.world().body(b))
                .filter(|b| !all.contains(b.name()))
                .map(reach)
                .collect(),
            Err(_) => {
                // The feature fails without a boolean: it reports its failure itself.
                self.part.remove(at);
                return all;
            }
        };
        let state = self.state();
        let near: Vec<Name> = state
            .bodies()
            .iter()
            .map(|&b| state.world().body(b))
            .filter(|&b| all.contains(b.name()) && tools.iter().any(|t| t.intersects(&reach(b))))
            .map(|b| b.name().clone())
            .collect();
        if near.len() < 2 {
            self.part.remove(at);
            return near;
        }
        let mut touched = Vec::new();
        for body in near {
            let Ok(scope) = reference(self.state(), body.clone()) else {
                continue;
            };
            self.part.replace(at, trial(ToolOperation::Add(vec![scope])));
            let apart = match self.part.preview(at) {
                Err(FeatureFailure {
                    error: FeatureError::Parameter(ParameterError::NoContact(apart)),
                    ..
                }) => apart.len() == regions.len(),
                _ => false,
            };
            if !apart {
                touched.push(body);
            }
        }
        self.part.remove(at);
        touched
    }

    /// The names of the bodies of the current state.
    fn body_names(&self) -> Vec<Name> {
        let state = self.state();
        state
            .bodies()
            .iter()
            .map(|&b| state.world().body(b).name().clone())
            .collect()
    }

    /// Inserts and regenerates a tool feature of the program `id` (its first or a further feature) named `name`, which
    /// sweeps `regions` by `sweep`, as Onshape builds it: a tool that an `Add` cannot join stays a body of its own
    /// ([`Builder::separate`]), and a feature that removes nothing does nothing.
    ///
    /// Decision for the regions of several sketches: Onshape extrudes or revolves them in one feature, the kernel's
    /// features take the regions of one sketch (`RegionsFromDifferentSketches`). The translation makes one feature
    /// per sketch, in the order of the program: new bodies from each, added to or removed from all bodies by each.
    /// Onshape keeps the new bodies of the regions of different sketches apart even where they overlap (a rectangle
    /// and a circle across it on one plane are two parts), so they are not united. Intersecting is not split, because
    /// the intersection with the union of the tools is not the intersection with each tool in turn. Rejected: one
    /// sketch holding copies of the entities of all, which renames every face the program names by its entities and
    /// unites what Onshape keeps apart.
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
                error: FeatureError::Parameter(ParameterError::NoContact(apart)),
                ..
            }) => self.separate(id, at, sweep, regions, operation, &apart),
            Err(FeatureFailure {
                error: FeatureError::Parameter(ParameterError::StartNotOnSection),
                ..
            }) => {
                // Decision: the start of the first entity of a sketch lies at no corner of the profile of its section
                // where that entity bounds other regions or none, and the program tells nothing of how Onshape begins
                // then. The loft begins at its own default, the smallest corner. Rejected: failing, which loses a part
                // whose shape the start may not even change (equal numbers of corners match by distance).
                let name = self.part.features()[at].name().clone();
                self.part.remove(at);
                if self.features.get(id) != Some(&name) {
                    self.further.entry(id.to_string()).or_default().pop();
                }
                let Sweep::Loft {
                    connections, guides, ..
                } = sweep
                else {
                    panic!("only a loft has a start that lies on a section");
                };
                let unstarted = Sweep::Loft {
                    start: None,
                    connections: connections.clone(),
                    guides: guides.clone(),
                };
                self.insert_tool(id, name, regions, &unstarted, operation)
            }
            Err(FeatureFailure {
                error: FeatureError::Parameter(ParameterError::NothingRemoved),
                ..
            }) => {
                // Decision: in Onshape an extrude or a revolve that removes nothing leaves the parts as they are,
                // which the kernel's `Remove` refuses with `NothingRemoved` by its documented rule. The translation
                // follows Onshape and suppresses the feature, which then does nothing. Rejected: leaving it out of
                // the part, which loses the feature a later query of the program may name; and translating it as a
                // new body, which Onshape does not create.
                self.part.suppress(at, true);
                self.part.regenerate(at)
            }
            other => other,
        }
    }

    /// Rebuilds the tool feature at `at` of `regions` swept by `sweep`, whose `operation` (an `Add`) failed because
    /// the tools of the regions `apart` touch no body of its scope, as Onshape builds it: those tools as new bodies,
    /// the others added. The feature keeps its name and the regions that touch; the new bodies come from a second
    /// feature after it. A query of the program names the faces of the first.
    ///
    /// Decision: in Onshape an extrude or a revolve that adds a tool touching no part makes that tool a part of its
    /// own, which the kernel's `Add` refuses with `NoContact` by its documented rule. The translation follows
    /// Onshape, not the kernel's rule. Rejected: translating every `ADD` as two features up front, which costs a
    /// second feature for every part and changes the names of the faces of most of them.
    fn separate(
        &mut self,
        id: &str,
        at: usize,
        sweep: &Sweep,
        regions: Vec<Reference>,
        operation: ToolOperation,
        apart: &[Name],
    ) -> Result<(), FeatureFailure> {
        let name = self.part.features()[at].name().clone();
        let (separate, joined): (Vec<Reference>, Vec<Reference>) =
            regions.into_iter().partition(|r| apart.contains(r.name()));
        if joined.is_empty() {
            self.part
                .replace(at, sweep.feature(name, separate, ToolOperation::NewBody));
            return self.part.regenerate(at);
        }
        self.part.replace(at, sweep.feature(name, joined, operation));
        self.part.regenerate(at)?;
        let second = self.part.new_feature_name(sweep.token());
        self.further.entry(id.to_string()).or_default().push(second.clone());
        let at = self
            .part
            .insert(sweep.feature(second, separate, ToolOperation::NewBody));
        self.part.regenerate(at)
    }

    /// The references to the regions an extrude or a revolve takes: `qUnion([…])` of region queries, grouped by the
    /// sketch the query names, the groups in the order in which the queries name their sketches first.
    ///
    /// Decision for imprint edges named by the order of an intersection (`OD(k)`): Onshape numbers the
    /// intersections of two entities in an order the program does not carry. Measured on the library, no rule
    /// predicts it for every part whose shape depends on it: along the first or the second entity, along a circle
    /// from any of its quadrant points, by the coordinates in the sketch, or with the ends of the entities last.
    /// The regions are therefore resolved under every order of the intersections the queries name; where they all
    /// give the same regions (most often because the queries name the pieces on both sides of every intersection),
    /// those are the regions, and otherwise the extrude is unsupported. Rejected: a fixed order. Of the 81 parts of
    /// the library whose regions depend on it, the order along the first entity builds 6 right and 20 wrong, the
    /// reversed order 11 right and 11 wrong.
    ///
    /// Decision for orders that give different regions: an order under which a face query names only regions that a
    /// `qSketchRegion` of the same union names too is left out. Onshape records the faces the user picked, and a face
    /// picked besides the sketch already selected adds what the sketch's query leaves out: in library parts 00019963
    /// and 00662153 the filter of inner loops leaves out the lens between two circles of a slot, and the face query
    /// of one order names that lens, of the other a region the filter keeps. Where the orders left agree, theirs are
    /// the regions. Rejected: unsupported, as before, which loses both parts that built right with the filter that
    /// kept the lens; and leaving out an order under which a face query names only what other face queries name,
    /// which builds 6 more parts of the library right but 5 wrong.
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
                // A sketch that does not exist yet, e.g. one the program creates later, has no regions, as Onshape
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
    /// Onshape's imprint faces are the regions of the sketch, also where the sketch lies on a face of the part,
    /// where the edges of the face divide and close them too ([`Builder::imprint`]). A query names one face, or the
    /// pieces of one region of the entities that only the edges of the face divide: its edge is then all pieces of
    /// its entity, and its face all faces beside them (measured on the library: 19 parts that built right with the
    /// whole region do so again). Where no region matches, or several others, the regions of the kernel's sketch
    /// are not the faces of Onshape's imprint, for one of these reasons, which make the program unsupported:
    ///
    /// - The sketch lies on a face and its edges close the region: an entity of the query bounds no region, or none
    ///   on the side of the query.
    /// - An entity bounds no region on a base plane: it lies inside a region, which Onshape's face has as an edge
    ///   on both its sides; the kernel's regions leave such bridges out.
    /// - Several regions match: Onshape's faces differ from the regions, e.g. where an entity added after the face
    ///   was selected divides it. Measured on the library, taking all of them builds two of three of these parts
    ///   wrong.
    ///
    /// Otherwise, if the entities bound regions on the side of the query but none at its vertices, the query names
    /// no face, as Onshape evaluates a query that was made for a face the sketch no longer has (e.g. both sides of a
    /// line of which only one bounds a region): it selects nothing. Measured on the library, those parts build
    /// right where they build at all (4 of 5); the extrude still needs a region from its other queries.
    ///
    /// A vertex the sketch does not have only disambiguates: it does not take away a face the edge names by itself.
    /// With one region beside the edge on its side, that region is the face; with several the vertex would have told
    /// them apart, and the query names none of them. Measured on the library: a disc whose tangent line was trimmed
    /// back after the query was made (00654648), and the cells of a pattern of crossing lines (00371960), lost their
    /// regions while the references hold them; keeping the several apart keeps 00726017, whose reference does not hold
    /// them. Rejected: naming nothing in both cases, and taking all of the several.
    ///
    /// Coincident entities remain sources of their shared boundary. The arrangement's representative curve is a
    /// storage choice, not the identity of an imported edge. Matching uses the complete piece, and maps the query's
    /// side and endpoints to its own direction or a known inherited sweep direction. Rejected: discarding a query
    /// of a non-representative entity, which loses regions when the representative changes with insertion order.
    /// Comparisons against regenerated, processed references concealed this error; original references expose it.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for the reasons above; [`TranslationError::Query`] if `id` is no sketch.
    ///
    /// # Cost
    /// Per queried edge visits the regions' loop segments. Coincident sources are enumerated lazily by
    /// [`Region::entities_on`], with one additional projection for their direction when no sweep is inherited.
    /// One result vector per query; no temporary source list per segment.
    fn imprint_region(&self, id: &str, edges: &[ImprintEdge]) -> Result<Vec<Name>, TranslationError> {
        let entry = self.sketch_entry(id)?;
        let regions = &entry.regions;
        let against = |s: &SketchSegment, entity: &Name| self.runs_against_face(id, s, entity);
        let mut matching = Vec::new();
        for region in regions {
            let mut matches = true;
            for edge in edges {
                if !edge.bounds(region, &entry.sketch, &against)? {
                    matches = false;
                    break;
                }
            }
            if matches {
                matching.push(region);
            }
        }
        match matching.as_slice() {
            [one] => return Ok(vec![one.name.clone()]),
            // The vertex that should have told them apart does not exist: the query names no face of this sketch.
            [_, ..] if edges.iter().any(|e| e.missing_vertex) => return Ok(Vec::new()),
            [first, rest @ ..] => {
                // Pieces of one region of the entities that only the edges of the face divide: the edge of the query
                // is all pieces of its entity there, and its face all pieces beside them.
                let own = self.own_region_of(id, first)?;
                for piece in rest {
                    if own.is_none() || self.own_region_of(id, piece)?.map(|r| &r.name) != own.map(|r| &r.name) {
                        return Err(unsupported("an imprint face that names several regions"));
                    }
                }
                return Ok(matching.iter().map(|r| r.name.clone()).collect());
            }
            [] => {}
        }
        let sided = |e: &ImprintEdge, r: &Region| r.bounds.iter().any(|b| b.entity == e.entity && b.side == e.side);
        if self.on_face(id) && edges.iter().any(|e| !regions.iter().any(|r| sided(e, r))) {
            return Err(unsupported("a region closed by the face of the sketch"));
        }
        if edges
            .iter()
            .any(|e| !regions.iter().any(|r| r.bounds.iter().any(|b| b.entity == e.entity)))
        {
            return Err(unsupported("an imprint edge that bounds no region"));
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

    /// The regions `qSketchRegion` leaves out with its filter of inner loops, as Onshape documents the filter: the
    /// regions fully contained in other regions, where "a region whose border has a vertex or edge on the outside
    /// boundary is not considered contained". The outside boundary is that of the area of the sketch: the edges with a
    /// region on one side only. A region is kept if one of its edges lies on it or one of its corners lies at an end
    /// of such an edge, and left out otherwise: a hole of another region, the pieces of a circle inside the area
    /// that a line halves, the inside of a closed chain of lines, but also a cell that lines across the sketch
    /// surround, and a sliver between a chord and a circle inside the area.
    ///
    /// Decision (the regions enclosed by closed chains of entities that lie inside the area, plus those reached
    /// from the outer boundary only across a chain, and with the exception of a corner on the outer boundary): the
    /// chains reproduced the holes, circles and frames Onshape leaves out, but not what other entities enclose
    /// without a chain closing at their ends: a triangle of lines ending on each other, the sliver of 0.003 mm²
    /// between a circle and a chord across its top, the regions at the bottom of crossing slots, the panels between
    /// bars. Measured on the library, the documented rule explains all 15 parts of the 103 that built but differed
    /// whose difference the classification traced to the filter (e.g. 00110042, 00227855, 00628070, 00735000,
    /// 00846015); the chains explained none of them. Rejected: keeping the chains and adding slivers by their width,
    /// which follows no rule of Onshape's.
    ///
    /// # Errors
    /// [`TranslationError::Query`] if `id` is no sketch.
    ///
    /// # Cost
    /// O(s log s) for the s segments of the loops of all regions, and per corner of a region a comparison with the
    /// ends of the edges on the outer boundary; sketches of the library have at most a few hundred segments.
    fn inner_regions(&self, id: &str, regions: &[Region]) -> Result<Vec<Name>, TranslationError> {
        let sketch = &self.sketch_entry(id)?.sketch;
        let entity = |name: &Name| match sketch.object(name) {
            Ok(SketchObject::Entity(id)) => id,
            _ => panic!(
                "{} bounds a region of the sketch but is no entity of it",
                name.to_text()
            ),
        };
        // Per edge of the plane graph of the sketch, by its entity and range, which are the same on both its sides:
        // the regions it bounds.
        let mut edges: BTreeMap<(EntityId, u64, u64), RegionEdge> = BTreeMap::new();
        for (i, region) in regions.iter().enumerate() {
            for s in region.loops.iter().flat_map(|l| &l.segments) {
                edges
                    .entry((entity(&s.entity), s.t0.to_bits(), s.t1.to_bits()))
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

    /// True if the sketch with the id `id` in the program lies on a face of the part.
    fn on_face(&self, id: &str) -> bool {
        let Some(name) = self.features.get(id) else {
            return false;
        };
        self.part
            .features()
            .iter()
            .any(|f| f.name() == name && matches!(f, Feature::Sketch(s) if matches!(s.placement(), PlaneChoice::On(_))))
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
    /// Decisions, measured on the library:
    /// - The side follows the sense in the direction of the entity on every plane. That names a region for 98 % of
    ///   these queries on every orientation of the plane; for the others the opposite side would, without a
    ///   property of the program that tells them apart.
    /// - The sense of a vertex: +1 at the end of the piece. The start builds 30 parts right where the end builds
    ///   76 of the parts these queries decide.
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
        let id_of = |name: &Name| match solved.object(name) {
            Ok(SketchObject::Entity(id)) => Ok(id),
            _ => Err(TranslationError::Query(format!("no entity {}", name.to_text()))),
        };
        let mut edges = Vec::new();
        for (edge, sense) in topology(data).ok_or_else(|| query_error("the edges of an imprint", query))? {
            let entity = imprinted_entity(edge).ok_or_else(|| {
                TranslationError::Unsupported(format!("imprint of model geometry {}", describe(edge)))
            })?;
            // An entity the sketch does not have has no imprint edges.
            let Some(entity) = entities.get(entity).cloned() else {
                return Ok(None);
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
                                .entity_intersections(id_of(x)?, id_of(y)?)
                                .map_err(|e| TranslationError::Query(format!("{e:?}")))
                        };
                        let mut hits = intersections(a, b)?;
                        // A vertex of more entities lies on each of them.
                        for c in others {
                            let on_c = intersections(a, c)?;
                            hits.retain(|h| on_c.iter().any(|o| o.position.coincides(h.position, LINEAR_RESOLUTION)));
                        }
                        match order(vertex_data) {
                            // Decision: crossings of an edge of the model named by their order are left out, as
                            // before the face was imprinted. Measured on the library: resolved under every order,
                            // their order decided 7 parts that built right with the vertex left out (00078766,
                            // 00180094, …), and 2 that differed. Rejected: unsupported where the order decides.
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
                    (Some("IMPRINT"), [a]) => match solved.entity(id_of(a)?).geometry.ends() {
                        Some((start, end)) => vec![solved.point(start).position, solved.point(end).position],
                        None => Vec::new(),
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
    /// [`Builder::face_names`]) the first, if a sketch lies on each of them in the same frame.
    ///
    /// Decision: Onshape names a face it merged from coplanar pieces, e.g. the side of an extrude along several
    /// lines in a row, or a cap that lies in the plane of a face of the part it was added to, by all the entities of
    /// its pieces. The kernel keeps the pieces apart. Each of them places a sketch alike where the kernel gives each
    /// the same frame, which decides the plane; the first is taken. Rejected: requiring one face, which leaves these
    /// sketches unplaced although their plane is determined.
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
    /// nothing, as Onshape evaluates a query of it: the other entities of the set decide.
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
        Ok(names)
    }

    /// Of the pieces `pieces` of a face a boolean split, those beside every face the disambiguation `data` of the query
    /// names (`TD([face, …])`): beside means sharing an edge. All pieces if the data names no face the part has, or no
    /// piece lies beside them, since such a neighbour tells nothing about the pieces.
    ///
    /// Why: the faces around a piece decide, as they do in the query. A sketch on a piece imprints the edges of that
    /// piece, so the regions of the sketch depend on which it is; any piece gives the same plane, but not the same
    /// regions. Measured on the library: in 00863512 a ring added on a cap splits it into a disc and an outer piece,
    /// and a sketch on the disc cuts a ring around it; on the outer piece it cut the disc away with the ring. A top
    /// face split in three by two walls has one name for all its pieces, and a fillet of two of them asked for all
    /// three: the program of 00607187 names each by the side face at its end. Rejected: telling the pieces by a point
    /// of the sketch or by the name of the piece, neither of which the query names.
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

    /// The names of the faces of the current state per face the disambiguation `data` of a query names (`TD([face, …])`),
    /// leaving out what names no face the part has.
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

    /// The neighbours that tell the piece the `SPLIT` face query `face`, with the criteria `into`, names, by the rule of
    /// [`Builder::pieces_beside`]: empty for another query, or if no face that meets `into` lies beside them. Pieces can
    /// share one name, so a [`EdgeCriterion::Blended`] asks this of the face at the edge itself.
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
    /// Onshape names the faces of both alike: the swept face of an entity, the cap at the sketch where the sweep
    /// starts (`isStart`) and the cap where it ends. So does the kernel, whose revolve starts at the sketch for one
    /// direction and at the far end of the second for two. A face query into a hole is [`Builder::hole_face`].
    fn swept_face(&self, query: &Expr) -> Result<FaceCriterion, TranslationError> {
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
        // Decision: a wall is named by every entity lying on it, also those that bound no face of their own, as a swept
        // edge is: library part 00847634 rounds the wall of a long line by that line and three shorter ones on it. Where
        // each entity has exactly one wall those walls are what the query names. Rejected: requiring a face from every
        // entity, which names no face there.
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
        })
    }

    /// The criterion of the faces a face query of the loft `id` of the program names: `CAP_FACE` the cap `Start` or
    /// `End` of the section whose sketch its original set names ([`Builder::loft_cap`]), `SWEPT_FACE` every side face
    /// whose entities in the sections the original set names lie among its own entities there ([`FaceRule::Among`],
    /// [`LoftNaming::own`]).
    ///
    /// Onshape builds one side face over a chain of pieces that meet smoothly, where the kernel builds a face per
    /// matched piece; its query names the face by all entities of the chain, so it names several faces here. A loft has
    /// one cap at each end, so the end tells it; the regions its query names by imprint faces need not be read.
    ///
    /// Measured on the programs of the library, in the original sets of the queries of side faces of lofts: Onshape
    /// names a side face by its entity, or its chain, together with the entity before and the one after it around the
    /// loop (of 6,856 sets of the entities of one section, 4,204 are three, an entity and its two neighbours, and 1,482
    /// one ring), and the side face of a loft through more than two sections mostly by its first two sections alone
    /// (127 of the 155 such queries in the 40 most frequent patterns). Library part 00478865 rounds the end face of a
    /// loft through three rectangles by the end and both long sides of the first two; its reference has that round
    /// and no other of that radius. Rejected: every face whose entities lie among those named, which names the
    /// neighbours too, and none at all where the third section goes unnamed.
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
        })
    }

    /// The names of the bodies a body query names: the `SWEPT_BODY` of an extrude or a revolve from entities, every
    /// body of the state with a face that feature created from one of the entities (a face `Side` from it, or a cap
    /// whose regions it bounds).
    ///
    /// Decision: every body with such a face, not the one with the most of the entities. Onshape resolves a query to
    /// all that derives from what it named, so the pieces of a body a later feature split are all named; the bodies
    /// one extrude made of regions apart have no entity in common. A body an `Add` joined to an older body is that
    /// older body, which carries the faces of the tool.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for a query of another operation or kind; [`TranslationError::Query`] if no
    /// body has such a face or the query is malformed.
    ///
    /// # Cost
    /// Per body of the state a pass over its faces per entity of the query.
    fn queried_bodies(&self, query: &Expr) -> Result<Vec<Name>, TranslationError> {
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
        if !is_sweep(op) {
            return Err(refused());
        }
        let creators = self.creators(id)?;
        let criteria: Vec<FaceCriterion> = self
            .disambiguation_entities(args.get(3), query)?
            .into_iter()
            .map(|entity| FaceCriterion {
                creators: creators.clone(),
                roles: &[Token::Side, Token::Start, Token::End],
                entities: vec![entity],
                rule: FaceRule::Each,
                scope: Vec::new(),
            })
            .collect();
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

    /// The cap of the loft of `naming` that a `CAP_FACE` query names: `Start` where its original set names the sketch
    /// of the first section (its imprint face or its entities), `End` where it names that of the last one.
    ///
    /// Decision: the section, not `isStart`, tells the cap. Onshape writes `isStart : true` for the caps of a loft at
    /// either end (3,198 of 3,210 queries of loft caps in a third of the library); library part 00637868 sketches on
    /// the cap of the last section with `isStart : true` and lofts from there, which on the cap of the first section
    /// has no length. The original set names the face of the section the cap was made from.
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
        let [first, last] = &naming.ends;
        let Some(Expr::List(items)) = data.and_then(|d| d.get("disambiguationData")) else {
            return Err(query_error("the original set of a cap", query));
        };
        let mut named = Vec::new();
        for item in items {
            let Expr::Call(osd, osd_args) = item else {
                return Err(query_error("an original set", query));
            };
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
        match (named.contains(&first), named.contains(&last)) {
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
    /// An extrude along the normal of the sketch.
    Extrude {
        /// How far.
        extent: ExtrudeExtent,
        /// Against the normal.
        flip: bool,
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
    /// A loft through the sections of the regions, one per sketch.
    Loft {
        /// The point where the matching begins; none for the default of the kernel.
        start: Option<Reference>,
        /// The connections of the program.
        connections: Vec<LoftConnection>,
        /// The guides of the program.
        guides: Vec<Reference>,
    },
}

impl Sweep {
    /// The feature of the kernel named `name` that sweeps `regions` so, with `operation`.
    fn feature(&self, name: Name, regions: Vec<Reference>, operation: ToolOperation) -> Feature {
        match self {
            Sweep::Extrude { extent, flip } => {
                Feature::Extrude(ExtrudeFeature::new(name, regions, extent.clone(), *flip, operation))
            }
            Sweep::Revolve { axis, extent, flip } => Feature::Revolve(RevolveFeature::new(
                name,
                regions,
                axis.clone(),
                extent.clone(),
                *flip,
                operation,
            )),
            Sweep::Loft {
                start,
                connections,
                guides,
            } => Feature::Loft(LoftFeature::new(
                name,
                regions,
                start.clone(),
                connections.clone(),
                guides.clone(),
                operation,
            )),
        }
    }

    /// The token of the names of its features.
    fn token(&self) -> Token {
        match self {
            Sweep::Extrude { .. } => Token::Extrude,
            Sweep::Revolve { .. } => Token::Revolve,
            Sweep::Loft { .. } => Token::Loft,
        }
    }

    /// The operation of the program, for the reasons of the translation.
    fn what(&self) -> &'static str {
        match self {
            Sweep::Extrude { .. } => "extrude",
            Sweep::Revolve { .. } => "revolve",
            Sweep::Loft { .. } => "loft",
        }
    }
}

/// The result kind of a tool feature of the program, its `operationType`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ResultKind {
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
fn result_kind(map: &Expr, what: &str, single: bool) -> Result<ResultKind, TranslationError> {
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
fn is_body_face_query(query: &Expr) -> bool {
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

/// True for the operation of an id of the program that creates the faces of a tool feature: `opExtrude` or
/// `opRevolve`, whose faces both name as `SWEPT_FACE` and `CAP_FACE`, and the kernel as `Side`, `Start` and `End`.
fn is_sweep(op: &str) -> bool {
    matches!(op, "opExtrude" | "opRevolve")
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
struct FaceEdge {
    /// The curve of the edge, in the world.
    curve: Curve,
    /// The start of the range of the edge.
    t0: f64,
    /// The end of the range of the edge.
    t1: f64,
    /// The orientation of its original source curve against the kernel's canonical curve.
    source_reversed: Option<bool>,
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
    /// True if a loop of `region` runs along a piece of the entity with the region on the side, with the vertices
    /// at the ends of the piece. Every coincident source of the entire piece can name it. Both side and endpoints
    /// follow that source's direction, or the inherited sweep direction supplied by `against`.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] if a coincident source or inherited sweep has no resolved direction;
    /// [`TranslationError::Query`] if a boundary's source cannot be read from the solved sketch.
    fn bounds(
        &self,
        region: &Region,
        sketch: &Sketch,
        against: &impl Fn(&SketchSegment, &Name) -> Result<Option<bool>, TranslationError>,
    ) -> Result<bool, TranslationError> {
        if !region.bounds.iter().any(|bound| bound.entity == self.entity) {
            return Ok(false);
        }
        for lane in &region.loops {
            for (i, segment) in lane.segments.iter().enumerate() {
                if !region.entities_on(segment, sketch).any(|entity| *entity == self.entity) {
                    continue;
                }
                let inherited_reversal = match against(segment, &self.entity)? {
                    Some(reversal) => reversal,
                    None if segment.entity == self.entity => false,
                    None => {
                        let Ok(SketchObject::Entity(id)) = sketch.object(&self.entity) else {
                            return Err(TranslationError::Query(format!("no entity {}", self.entity.to_text())));
                        };
                        let curve = sketch
                            .entity_curve(id)
                            .map_err(|e| TranslationError::Query(format!("{e:?}")))?
                            .expect("an entity of a region's boundary has a curve");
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
                            Comparison::Less => true,
                            Comparison::Greater => false,
                            Comparison::Within => {
                                return Err(unsupported(
                                    "an overlapping entity direction within the angular resolution",
                                ));
                            }
                        }
                    }
                };
                if segment.reversed != ((self.side == RegionSide::Right) != inherited_reversal) {
                    continue;
                }
                let matches = self.vertices.iter().all(|vertex| {
                    let Some(&first) = lane.corners.get(i) else {
                        return false;
                    };
                    let second = lane.corners[(i + 1) % lane.corners.len()];
                    let (start, end) = if segment.reversed {
                        (second, first)
                    } else {
                        (first, second)
                    };
                    // A coincident imprint edge inherits both its side and its endpoints from the earlier rim.
                    // Reversing only the side can select the neighbouring piece, or lose the requested piece.
                    let corner = if vertex.at_end != inherited_reversal {
                        end
                    } else {
                        start
                    };
                    vertex.points.iter().any(|p| p.coincides(corner, LINEAR_RESOLUTION))
                });
                if matches {
                    return Ok(true);
                }
            }
        }
        Ok(false)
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
}

/// How the entities of a [`FaceCriterion`] tell its faces.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum FaceRule {
    /// Every entity names the face: its sources (for `Side`), the bounds of its regions (for `Start` and `End`), the
    /// walls of the edge it comes from (for `Blend`) or the points of its instance (for the `Bore` of a hole) contain
    /// all of them. The faces of an extrude, a revolve, a blend or a hole.
    Each,
    /// The sources of a side face from the sections the query names (its scope) lie among the entities; a cap is told
    /// by its role alone. The faces of a loft, whose side faces each come from one entity per section, and which has
    /// one cap at each end.
    Among,
}

/// What tells the faces of a loft apart in the queries of the program ([`Builder::loft_naming`]).
///
/// Invariant: every loop lists each entity once, in order around the loop, the first not repeated at the end.
/// Established by [`Builder::loft_naming`].
struct LoftNaming {
    /// The sketches of the first and the last section.
    ends: [Name; 2],
    /// The entities of every loop of every section.
    loops: Vec<Vec<Name>>,
}

impl LoftNaming {
    /// The loops that hold one of the entities `named`.
    fn named_loops<'a>(&'a self, named: &'a [Name]) -> impl Iterator<Item = &'a Vec<Name>> {
        self.loops.iter().filter(|l| l.iter().any(|e| named.contains(e)))
    }

    /// The entities of the loops that hold one of the entities `named`: the scope of a query of a side face.
    fn scope(&self, named: &[Name]) -> Vec<Name> {
        self.named_loops(named).flatten().cloned().collect()
    }

    /// The entities among `named` that are a side face's own, loop by loop: those whose neighbours on both sides around
    /// their loop are named too, as Onshape names a side face by its entity, or its chain, and the two around it; all
    /// those named in a loop where none is surrounded so (one entity, or one named without its neighbours); and those
    /// of no loop.
    fn own(&self, named: &[Name]) -> Vec<Name> {
        let mut own = Vec::new();
        for l in self.named_loops(named) {
            let n = l.len();
            let surrounded: Vec<&Name> = (0..n)
                .filter(|&i| {
                    named.contains(&l[i]) && named.contains(&l[(i + n - 1) % n]) && named.contains(&l[(i + 1) % n])
                })
                .map(|i| &l[i])
                .collect();
            if surrounded.is_empty() {
                own.extend(l.iter().filter(|e| named.contains(e)).cloned());
            } else {
                own.extend(surrounded.into_iter().cloned());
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
    /// both together from one entity of every wall ([`Builder::walls_of`]).
    ///
    /// Decision: both of `creators`. A face of an older feature from the same entity is another face: the wall of the
    /// tool that lay against it is gone, and with it the edge the query names, which the boolean replaced by an edge
    /// between that face and the wall beside it. Library part 00490262 adds a plate to the end face of a revolved
    /// body, both from the same line of the sketch, and its reference does not round the edge where the plate meets
    /// that end face. Measured on the library: that part and 00582579 change, no other. Rejected: the first of
    /// `creators` alone, which named that edge.
    Sides { creators: Vec<Name>, walls: Vec<Vec<Name>> },
    /// One face meets `wall`, the other is no face of the creators of `wall`: where a wall of a tool ends on an older
    /// face that took the place of its cap ([`Builder::names_on_the_older_body`]).
    OnAnOlderPlane { wall: FaceCriterion },
    /// An edge of `edges` that touches a face of `faces`, at least at a vertex.
    Touching {
        edges: Box<EdgeCriterion>,
        faces: Vec<FaceCriterion>,
    },
    /// One face is a face `Blend` of one of `creators` from an edge that met `edge` in the state before it; the other
    /// meets one of `into`, and shares an edge with a face of each of `beside`: where the contact curve of a blend lies.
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
}

impl EdgeCriterion {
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
            | EdgeCriterion::BetweenBlends { .. } => true,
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
            EdgeCriterion::OnAnOlderPlane { wall } => wall.matches(a)
                && face_parts(b).iter().all(
                    |part| !matches!(part.body(), NameBody::Created { creator, .. } if wall.creators.contains(creator)),
                ),
            EdgeCriterion::Sides { creators, walls } => {
                // The sources of the parts of a face (all of them of the entities) that are faces `Side` of one of the
                // creators: a face a boolean merged from the sides of entities in a row, e.g. two lines on one cone,
                // counts with the parts the query names.
                let sources = |name: &Name| {
                    let mut from: Vec<Name> = Vec::new();
                    for part in face_parts(name) {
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
    /// True if the face named `name` meets the criterion: its stem, or for a merged face the stem of one of its parts.
    fn matches(&self, name: &Name) -> bool {
        match self.rule {
            FaceRule::Each => self.score(name) == self.entities.len(),
            FaceRule::Among => self.score(name) > 0,
        }
    }

    /// How many of the entities name the face named `name`: of its stem, or for a merged face of its parts together,
    /// those parts counting that one of the creators created in one of the roles; 0 otherwise.
    ///
    /// Decision: the parts together. Onshape names the wall merged from collinear entities by all of them, and its edge
    /// too. Library part 00651052 rounds the rim of a wall merged from a line of a rectangle and a longer one lying on
    /// it by both lines, and its reference has that round. Rejected: the part with the most entities, by which no part
    /// of such a wall meets the query.
    ///
    /// By [`FaceRule::Among`] 1 for a face that meets the criterion and 0 otherwise.
    fn score(&self, name: &Name) -> usize {
        if self.rule == FaceRule::Among {
            return usize::from(face_parts(name).iter().any(|part| self.among(part)));
        }
        let mut bounded: Vec<Name> = Vec::new();
        for part in face_parts(name) {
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
        self.entities.iter().filter(|e| bounded.contains(e)).count()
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
    /// Decision (every point by its coordinates): Onshape closes the gaps a program leaves between the ends of
    /// entities, where the kernel's sketch joins ends only within the linear resolution, 10⁻⁵ mm, which is Onshape's
    /// `TOLERANCE.zeroLength` (10⁻⁸ m in its standard library). Library parts 00614441 (imported lines and arcs up to
    /// 1.04·10⁻⁵ mm apart) and 00693281 (up to 1.91·10⁻⁵ mm, the largest edge tolerance of its reference) built with
    /// their outlines closed, by tolerant edges, and built open here; part 00896431 built with a gap of 1.4·10⁻⁴ mm
    /// open. The minimum size of an edge lies between: joining the ends within it builds the first two right, and 4
    /// parts more, with none changed that built right; within the largest local tolerance, 00896431 closed wrong. Only
    /// ends beyond the linear resolution are joined: within it the kernel's sketch joins them into one node itself, and
    /// one point for both moved an arc tangent to a circle of its radius by 2·10⁻⁶ mm into a touch of second order the
    /// regions refuse (library part 00880762). Rejected: making a gap within the largest tolerance unsupported,
    /// which also left 13 parts unbuilt that built right (their gaps close nothing or are closed either way).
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
    ///
    /// Decision: Onshape's programs keep lines between points closer than the linear resolution, the remains of
    /// trims and of fillets of radius 0, which the kernel's sketch rejects as degenerate (`Sketch.Degenerate`, the
    /// second most frequent failure of the library). Onshape built those parts, so the line bounds nothing there.
    /// Rejected: keeping the line, which the kernel rightly refuses; and joining points of the program by distance
    /// in general, which would change sketches whose points lie apart on purpose (see [`OpenSketch::end`] for ends).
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

/// A turn about the normal of a sketch plane, from the coordinates of Onshape's frame to those of the kernel's.
///
/// Invariant: cos² + sin² = 1 within the rounding of a unit vector. Established by [`onshape_turn`].
#[derive(Clone, Copy, Debug, PartialEq)]
struct PlaneTurn {
    /// The cosine of the angle from the kernel's x axis to Onshape's.
    cos: f64,
    /// Its sine, towards the kernel's y axis.
    sin: f64,
}

impl PlaneTurn {
    /// No turn: the frames agree, as on the base planes.
    const NONE: PlaneTurn = PlaneTurn { cos: 1.0, sin: 0.0 };

    /// The point (u, v) of Onshape's frame in the kernel's frame, on the plane (z = 0).
    fn apply(self, (u, v): (f64, f64)) -> Vec3 {
        if self == PlaneTurn::NONE {
            return Vec3::new(u, v, 0.0);
        }
        Vec3::new(self.cos * u - self.sin * v, self.sin * u + self.cos * v, 0.0)
    }
}

/// The turn from Onshape's frame of a sketch on a face to the kernel's frame `frame` on the same plane.
///
/// Onshape's frame, reconstructed from the frames the library stores with its sketches: the base plane whose normal
/// lies nearest to the normal of the face (Top, Front or Right, either way) gives its x axis of a sketch on it with
/// that orientation, and the projection of that axis onto the plane is the x axis. Where the normal lies equally near
/// to two base planes, within the angular resolution, Front goes before Right and Right before Top. The origin is the
/// projection of the world origin, as the kernel's. On a plane parallel to a base plane the frames agree, and on one
/// parallel to Z as well.
///
/// Decision, measured on the library: of the 2768 sketches on tilted planes among 40,000 parts, the rule gives the
/// stored x axis of 2689 and the kernel's rule (the horizontal direction Z × n) of 1974; the others lie at the same
/// angle to two base planes, where Onshape follows the last bits of its normal, which the program does not carry and
/// the kernel's normal does not reproduce. For exactly equal components Onshape takes the base planes in the order of
/// the rule, as the kernel's rule does. On 300 parts with sketches at such angles the order builds the 19 parts right
/// that the kernel's rule builds right, the strict comparison of the kernel's components 11; on 300 parts with other
/// tilted sketches the rule builds 17 right and none wrong, the kernel's rule 14 right and 3 wrong. Rejected: the
/// kernel's rule for Onshape's, which built 6 parts of the library wrong; refusing the ties as unsupported, which
/// left those 19 parts unbuilt; and changing the kernel's rule, whose frame depends only on the plane as Onshape's
/// does and serves the kernel's own sketches.
fn onshape_turn(frame: &Frame) -> PlaneTurn {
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

/// The arc from `start` through `through` to `end` as the kernel's arc of Onshape's: its centre, its ends in the
/// counterclockwise order, and its middle (the kernel's arc has its middle point halfway along it; the program's third
/// point lies anywhere on it). Empty for three points on a line: the middle one within the linear resolution of the
/// chord.
///
/// Decision: Onshape runs every arc of a sketch counterclockwise, whichever way the program draws it, as the kernel
/// runs its circles: the sense of an imprint edge of an arc and the ends of its pieces refer to that direction. The
/// translation swaps the ends of an arc drawn clockwise, so that the kernel's arc runs as Onshape's. Measured on the
/// library: of the 8 parts whose difference the classification traced to the sense of a clockwise arc, 7 build right,
/// and none of 500 parts changes otherwise. Where the source metadata says an arc runs clockwise (a mirrored entity),
/// its queries are mapped to this direction like those of a circle ([`Builder::source_reversed`]): 23 parts more of
/// the audit against original models build right. The direction a program draws an arc in alone tells neither.
/// Rejected: keeping the program's direction and turning the sense of the
/// queries of clockwise arcs, which would have to follow the arc into every query that tells a piece or a side of it.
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

/// True for `qUnion([])`.
fn is_empty_union(value: &Expr) -> bool {
    matches!(value, Expr::Call(f, args) if f == "qUnion" && matches!(args.as_slice(), [Expr::List(l)] if l.is_empty()))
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
    /// The world origin, a vertex or a point of a sketch.
    Point(PointChoice),
    /// An edge or an entity of a sketch.
    Line(Reference),
}

/// The definition of the plane the type `kind` of `cPlane` makes from `objects`, which keep their order; the numbers from
/// `number`, the flags as given. See [`Builder::construction_plane`].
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
/// `start`, `end` or `center` of the entity before the last dot. None if the sketch has no such entity.
fn point_entity<'e>(entities: &'e BTreeMap<String, Name>, id: &'e str) -> Option<(&'e Name, Option<&'e str>)> {
    if let Some(name) = entities.get(id) {
        return Some((name, None));
    }
    match id.rsplit_once('.') {
        Some((entity, part @ ("start" | "end" | "center"))) => entities.get(entity).map(|name| (name, Some(part))),
        _ => None,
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
/// the sketch `F0` as Onshape's dialogs pick them; empty for another query.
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
    let Expr::Call(f, args) = edge else {
        return None;
    };
    if f != "makeQuery" || kind_of(args) != Some("IMPRINT") {
        return None;
    }
    let derived = args.get(3)?.get("derivedFrom")?;
    sketch_entity(derived).map(|(_, entity)| entity)
}

/// Per pair of entities whose intersections a query names by their order (`OD(k)`): which of the intersections,
/// counted along the first entity, is the k-th in Onshape's order. A pair without an entry is in the order along the
/// first entity.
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

/// True if the face named `name` (or a part of it) is a face an extrude or a revolve created in one of `roles`.
fn swept(name: &Name, roles: &[Token]) -> bool {
    face_parts(name).iter().any(|part| {
        matches!(part.body(), NameBody::Created { creator, role, .. }
            if roles.contains(role)
                && matches!(creator.body(), NameBody::Numbered { kind: Token::Extrude | Token::Revolve, .. }))
    })
}

/// Every choice of one name from each of `choices`, sorted, each once.
///
/// # Cost The product of the lengths of `choices`, which a query keeps at a few: its entities, each with the lines
/// lying on it.
fn one_of_each(choices: &[Vec<Name>]) -> Vec<Vec<Name>> {
    let mut all: Vec<Vec<Name>> = vec![Vec::new()];
    for choice in choices {
        all = all
            .iter()
            .flat_map(|sofar| {
                choice.iter().map(move |name| {
                    let mut next = sofar.clone();
                    next.push(name.clone());
                    next.sort();
                    next.dedup();
                    next
                })
            })
            .collect();
    }
    all.sort();
    all.dedup();
    all
}

/// The entity `entity` itself and, for a projection of an edge into a sketch, the entities from which that edge's faces
/// were swept, down to the entities no projection made.
///
/// Decision: a sketch on a face takes the boundary of that face as a projection, and a region it bounds sweeps a wall
/// from that projection. Onshape names that wall and its edges by the entity of the older sketch that made the edge,
/// as its boundary has no entity of its own. Library part 00466419 rounds the rim of a ring extruded from the cap of a
/// ring by the circle of the first sketch, and its reference has that round. Rejected: resolving such a query to
/// nothing, which leaves the round out without a word.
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

#[cfg(test)]
mod tests {
    use pm_api::{BugFile, BugId};

    use super::*;
    use crate::runner::figures;
    use pm_numerics::{acos, sqrt};

    /// A sink for programs that cause no bug.
    struct NoBugs;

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

    pub(super) fn translate(statements: &str) -> Result<Translation, TranslationError> {
        FeatureScriptTranslator.translate(&program(statements), Arc::new(NoBugs), &mut |_| {})
    }

    /// The volumes of the bodies of the last state of a translation, sorted.
    pub(super) fn volumes(translation: &Translation) -> Vec<f64> {
        let state = translation.part.current();
        let mut volumes: Vec<f64> = state
            .bodies()
            .iter()
            .map(|&b| figures(state.world().body(b)).expect("measurable").volume)
            .collect();
        volumes.sort_by(f64::total_cmp);
        volumes
    }

    pub(super) fn assert_volumes(translation: &Translation, expected: &[f64]) {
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
        // New: two bodies, apart although they overlap, as Onshape keeps them.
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
                Some(unsupported("extrude second direction on the side of the first")),
                "{first_against} {second_against}"
            );
        }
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
        // An entity on a base plane that bounds no region lies inside a region Onshape's face has as an edge.
        let open = rectangle("skLineSegment(sketch, \"E4\", {\"start\": v(30, 0) * mm, \"end\": v(40, 0) * mm});");
        let dangling = translate(&format!("{open}\n{}", extrude("F1", &imprint("E4", 1.0), 2.0)));
        assert_eq!(
            dangling.err(),
            Some(TranslationError::Unsupported(
                "an imprint edge that bounds no region".to_string()
            ))
        );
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
        // Without a vertex, E0 bounds both parts: Onshape's faces are not the regions.
        let both = translate(&format!("{}\n{}", divided(), extrude("F1", &imprint("E0", 1.0), 2.0)));
        assert_eq!(
            both.err(),
            Some(TranslationError::Unsupported(
                "an imprint face that names several regions".to_string()
            ))
        );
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
    fn an_imprint_edge_of_an_entity_lying_on_another_names_the_same_boundary() {
        // E4 lies on the first half of E0. The arrangement keeps E0 as the representative curve, but both
        // entities are sources of the shared boundary and select the rectangle independently.
        let on = rectangle("skLineSegment(sketch, \"E4\", {\"start\": v(0, 0) * mm, \"end\": v(10, 0) * mm});");
        let kept = translate(&format!("{on}\n{}", extrude("F1", &imprint("E0", 1.0), 2.0))).expect("ok");
        assert_volumes(&kept, &[400.0]);
        let both = union(&[imprint_face("E4", 1.0, ""), imprint_face("E0", 1.0, "")]);
        let with_other = translate(&format!("{on}\n{}", extrude("F1", &both, 2.0))).expect("ok");
        assert_volumes(&with_other, &[400.0]);
        let only = translate(&format!("{on}\n{}", extrude("F1", &imprint("E4", 1.0), 2.0))).expect("translated");
        assert_volumes(&only, &[400.0]);
    }

    #[test]
    fn coincident_boundaries_keep_query_sides_and_endpoints_independently_of_insertion_order() {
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
                for left in [false, true] {
                    let sense = if left { side } else { -side };
                    let query = imprint_face("E4", side, &vertex("E4", "E5", None, sense));
                    let translated = translate(&format!("{sketch}\n{}", extrude("F1", &union(&[query]), 2.0)))
                        .expect("the coincident boundary resolves");
                    assert!(translated.result.is_ok());
                    let (volume, x) = if left { (140.0, 3.5) } else { (260.0, 13.5) };
                    assert_volumes(&translated, &[volume]);
                    assert!(centroid(&translated).coincides(Vec3::new(x, 5.0, 1.0), LINEAR_RESOLUTION));
                }
            }
        }
    }

    #[test]
    fn coincident_boundaries_do_not_choose_between_regions_without_a_distinguishing_endpoint() {
        let sketch = rectangle(
            "skLineSegment(sketch, \"E4\", {\"start\":v(20,0)*mm,\"end\":v(0,0)*mm});\n\
             skLineSegment(sketch, \"E5\", {\"start\":v(7,0)*mm,\"end\":v(7,10)*mm});",
        );
        let ambiguous = translate(&format!("{sketch}\n{}", extrude("F1", &imprint("E4", -1.0), 2.0)));
        assert!(matches!(ambiguous, Err(TranslationError::Unsupported(_))));
        let pieces = union(&[
            imprint_face("E4", -1.0, &vertex("E4", "E5", None, -1.0)),
            imprint_face("E4", -1.0, &vertex("E4", "E5", None, 1.0)),
        ]);
        let resolved = translate(&format!("{sketch}\n{}", extrude("F1", &pieces, 2.0))).expect("both pieces resolve");
        assert_volumes(&resolved, &[400.0]);
    }

    #[test]
    fn coincident_rectangle_sides_do_not_leave_a_hole_when_all_frame_regions_are_selected() {
        // A frame on a beam's top side, with two extra copies of its bottom side. The six explicit cells of the
        // upper rectangle must fill a plate; choosing a different representative of the shared bottom changes none.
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
        let cells = union(&[
            imprint_face("E8", -1.0, &vertex("E8", "E7", None, -1.0)),
            imprint_face("E8", -1.0, &vertex("E8", "E10", None, -1.0)),
            imprint_face("E8", -1.0, &vertex("E8", "E9", None, 1.0)),
            imprint_face("E10", 1.0, &vertex("E10", "E6", None, -1.0)),
            imprint_face("E11", -1.0, &vertex("E11", "E6", None, -1.0)),
            imprint_face("E6", 1.0, &vertex("E6", "E11", None, 1.0)),
        ]);
        let translated = translate(&format!("{sketch}\n{}", extrude("F1", &cells, 3.0)))
            .expect("all coincident sources remain addressable");
        assert!(translated.result.is_ok());
        assert_volumes(&translated, &[960.0]);
        assert!(centroid(&translated).coincides(Vec3::new(10.0, 20.0, 1.5), LINEAR_RESOLUTION));
    }

    #[test]
    fn coincident_circles_and_arcs_keep_all_sources_of_the_boundary() {
        let circles = rectangle(
            "skCircle(sketch, \"E4\", {\"center\":v(10,5)*mm,\"radius\":2*mm});\n\
             skCircle(sketch, \"E5\", {\"center\":v(10,5)*mm,\"radius\":2*mm});",
        );
        for entity in ["E4", "E5"] {
            let translated = translate(&format!("{circles}\n{}", extrude("F1", &imprint(entity, 1.0), 1.0)))
                .expect("either source names the disc");
            assert_volumes(&translated, &[4.0 * std::f64::consts::PI]);
        }
        for (start, end) in [("20,0", "0,0"), ("0,0", "20,0")] {
            let arcs = format!(
                "var sketch = newSketch(context, id + \"F0\", \
                 {{\"sketchPlane\":qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])}});\n\
                 skLineSegment(sketch, \"E0\", {{\"start\":v(0,0)*mm,\"end\":v(20,0)*mm}});\n\
                 skArc(sketch, \"E1\", {{\"start\":v(20,0)*mm,\"mid\":v(10,10)*mm,\"end\":v(0,0)*mm}});\n\
                 skArc(sketch, \"E2\", {{\"start\":v({start})*mm,\"mid\":v(10,10)*mm,\"end\":v({end})*mm}});\n\
                 skSolve(sketch);"
            );
            let translated = translate(&format!("{arcs}\n{}", extrude("F1", &imprint("E2", 1.0), 1.0)))
                .expect("the coincident arc names the half-disc");
            assert_volumes(&translated, &[50.0 * std::f64::consts::PI]);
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
        let translation = FeatureScriptTranslator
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
        // The bottom of the rectangle in two lines in a row; Onshape names its one side face by both.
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
        // direction even when the new sketch draws its coincident line against x. Its start at the left crossing
        // must select the half-window, rather than the surrounding area on the cap.
        for (start, end) in [(20.0, 0.0), (0.0, 20.0)] {
            let lines = format!(
                "skLineSegment(sketch, \"E10\", {{\"start\":v({start},0)*mm,\"end\":v({end},0)*mm}});\n\
                 skLineSegment(sketch, \"E11\", {{\"start\":v(2,-2)*mm,\"end\":v(2,2)*mm}});\n\
                 skLineSegment(sketch, \"E12\", {{\"start\":v(2,2)*mm,\"end\":v(8,2)*mm}});\n\
                 skLineSegment(sketch, \"E13\", {{\"start\":v(8,2)*mm,\"end\":v(8,-2)*mm}});\n\
                 skLineSegment(sketch, \"E14\", {{\"start\":v(8,-2)*mm,\"end\":v(2,-2)*mm}});\n\
                 skLineSegment(sketch, \"E15\", {{\"start\":v({end},0)*mm,\"end\":v({start},0)*mm}});"
            );
            for entity in ["E10", "E15"] {
                let query = imprint_face(entity, 1.0, &vertex(entity, "E11", None, -1.0)).replace("F0.", "F2.");
                let translated = translate(&format!(
                    "{}\n{}",
                    on_cap(&base, false, &lines),
                    extrude("F3", &union(&[query]), 1.0)
                ))
                .expect("translated");
                assert!(translated.result.is_ok());
                assert_volumes(&translated, &[12.0, 1000.0]);
            }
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
        let got = FeatureScriptTranslator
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
        let failure = FeatureScriptTranslator.translate_with_sketches(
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
        let got = FeatureScriptTranslator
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
                    let got = FeatureScriptTranslator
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
    fn onshape_turns_the_frame_on_a_plane_nearer_to_top_than_to_the_others() {
        // Nearer to Top: Onshape's x axis is the projection of X, (2, 0, −1) / √5, which is −y of the kernel's frame
        // with x = Y.
        let tilted = kernel_frame(Vec3::new(1.0, 0.0, 2.0).normalized().expect("not zero"));
        let turn = onshape_turn(&tilted);
        assert!((turn.cos).abs() < 1e-12 && (turn.sin + 1.0).abs() < 1e-12, "{turn:?}");
        let onshape_x = Vec3::new(2.0, 0.0, -1.0).normalized().expect("not zero");
        let mapped = turn.apply((1.0, 0.0));
        let world = tilted.x() * mapped.x + tilted.y() * mapped.y;
        assert!(world.dist(onshape_x) < 1e-12, "{world:?}");
        // Parallel to Z, or nearer to Front or Right: the frames agree.
        for normal in [
            Vec3::new(0.6, 0.8, 0.0),
            Vec3::new(2.0, 0.0, 1.0),
            Vec3::new(0.0, -2.0, 1.0),
        ] {
            let frame = kernel_frame(normal.normalized().expect("not zero"));
            assert_eq!(onshape_turn(&frame), PlaneTurn::NONE, "{normal:?}");
        }
        // At the same angle to Right and Top, Right goes first: the frames agree as well.
        let half = std::f64::consts::FRAC_1_SQRT_2;
        assert_eq!(onshape_turn(&kernel_frame(Vec3::new(half, 0.0, half))), PlaneTurn::NONE);
        assert_eq!(PlaneTurn::NONE.apply((3.0, 4.0)), Vec3::new(3.0, 4.0, 0.0));
    }

    #[test]
    fn a_sketch_on_a_face_nearer_to_top_takes_onshapes_frame() {
        // The triangle (0, 0), (20, 0), (0, 10) on Front extruded by 5 along −Y; on the side of its hypotenuse E1,
        // with the outer normal (1, 0, 2) / √5, the disc of radius 1 about (5, −2.5) in Onshape's frame: the origin
        // (4, 0, 8), x = (2, 0, −1) / √5 and y = Y. Extruded by 1 along the normal, its centroid lies half of that
        // above the centre (4 + √20, −2.5, 8 − √5).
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
    fn a_side_face_of_a_loft_is_named_by_its_entity_and_the_two_around_it_in_the_sections_named() {
        // Three rectangles, entities 10 to 13, 20 to 23 and 30 to 33 around their loops, and a ring 40.
        let e = |n: u32| Name::numbered(None, Token::Line, n);
        let rectangle = |first: u32| (first..first + 4).map(e).collect::<Vec<Name>>();
        let naming = LoftNaming {
            ends: [e(1), e(3)],
            loops: vec![
                rectangle(10),
                rectangle(20),
                rectangle(30),
                vec![e(40)],
                (50..56).map(e).collect(),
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
    fn one_choice_from_each_list_of_names() {
        let [a, b, c] = ["a", "b", "c"].map(|n| Name::numbered(None, Token::Extrude, u32::from(n.as_bytes()[0])));
        let choices = one_of_each(&[vec![a.clone(), b.clone()], vec![c.clone()]]);
        assert_eq!(choices, vec![vec![a.clone(), c.clone()], vec![b.clone(), c.clone()]]);
        // A name chosen twice counts once, and a choice twice as well.
        assert_eq!(one_of_each(&[vec![a.clone()], vec![a.clone()]]), vec![vec![a]]);
        assert_eq!(one_of_each(&[]), vec![Vec::<Name>::new()]);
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
        // A wall across the middle of the top of the block splits it in two pieces, and a chamfer runs along the edge of
        // one of them. The wall has a side at each piece: only the side at that piece names the edge between the chamfer
        // and the top.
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

    /// A chamfer `F2` of the extrude `F1` from the sketch `F0` on the queries `queries`, with `more` among its parameters.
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

    /// The query of the cap edge of the boss of [`block_with_a_boss`] from the entity `entity`, at its start or its end.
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
        let tweak = "makeQuery(id + \"F1.opExtrude\", \"TWEAK_EDGE\", EDGE, {\"derivedFrom\" : []})".to_string();
        assert!(matches!(
            translate(&format!("{base}\n{}", fillet(&[tweak], 1.0, ""))).err(),
            Some(TranslationError::Unsupported(reason)) if reason.contains("TWEAK_EDGE")
        ));
    }

    #[test]
    fn what_the_kernel_lacks_is_unsupported_and_a_broken_program_fails() {
        let shell = format!("{}\nshell(context, id + \"F1\", {{}});", rectangle(""));
        assert_eq!(
            translate(&shell).err(),
            Some(TranslationError::Unsupported("shell".to_string()))
        );
        let base = format!("{}\n{}", rectangle(""), extrude("F1", ALL_REGIONS, 5.0));
        let cap = extrude_query("CAP_EDGE", "EDGE", &["E0"], ", \"isStart\" : false");
        for (more, reason) in [
            (
                ", \"crossSection\" : FilletCrossSection.CONIC, \"rho\" : 0.5",
                "fillet crossSection FilletCrossSection.CONIC",
            ),
            (", \"isVariable\" : true", "fillet isVariable true"),
        ] {
            let program = format!("{base}\n{}", fillet(std::slice::from_ref(&cap), 1.0, more));
            assert_eq!(
                translate(&program).err(),
                Some(TranslationError::Unsupported(reason.to_string()))
            );
        }
        let offset = format!(
            "{}\nextrude(context, id + \"F1\", {{\"entities\" : {ALL_REGIONS}, \"depth\" : 5 * mm, \
             \"endBound\" : BoundingType.UP_TO_NEXT, \"hasOffset\" : true, \"offsetDistance\" : 1 * mm}});",
            rectangle("")
        );
        assert_eq!(
            translate(&offset).err(),
            Some(TranslationError::Unsupported("extrude hasOffset true".to_string()))
        );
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
            assert_eq!(feature.operation(), &ToolOperation::NewBody, "{more}");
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
        let circle = beside_axis().replace(
            "skSolve(sketch);",
            "skCircle(sketch, \"E5\", {\"center\": v(40, 40) * mm, \"radius\": 1 * mm});\nskSolve(sketch);",
        );
        let block = format!("{}\n{}", rectangle(""), extrude("F1", ALL_REGIONS, 5.0));
        let swept_face = "makeQuery(id + \"F1.opExtrude\", \"SWEPT_FACE\", FACE, {\"disambiguationData\" : \
                          [OSD([sQuery(id + \"F0.wireOp\", EDGE, \"E0\")])]})";
        for (program, reason) in [
            (
                full(", \"bodyType\" : ToolBodyType.SURFACE"),
                "revolve bodyType ToolBodyType.SURFACE",
            ),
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
            (
                format!(
                    "{circle}\n{}",
                    revolve("F1", ALL_REGIONS, &line("E5"), "RevolveType.FULL")
                ),
                "a revolve axis of a sketch curve that is no line",
            ),
            (
                format!(
                    "{block}\n{}",
                    revolve("F2", ALL_REGIONS, swept_face, "RevolveType.FULL")
                ),
                "revolve axis makeQuery SWEPT_FACE",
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
        // Onshape names the edge at their inner corner (4, 4.5) by the three lines meeting there, of which the top
        // of the lower bounds no face. Revolved fully about the bottom E0, the round of r = 0.5 there fills the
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
        // The cap is the one of the section whose face the original set names; Onshape writes `isStart : true` for
        // both, so it tells nothing.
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
            (", \"bodyType\" : ToolBodyType.SURFACE", "loft bodyType"),
            (", \"addSections\" : true", "loft addSections"),
            (", \"wireProfilesArray\" : []", "loft wireProfilesArray"),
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
    /// the meridian of the torus about the z axis with the radii √75 − 5 … through the circles of radius 5 on Top and 10
    /// above it, whose tube of radius 10 about the height 5 they lie on, together with the loft `F3` of those circles
    /// along it with the guide options `guide`.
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
        // As Onshape: one guide scales the circle about its centre, the belt of the torus with the tube of radius 10
        // about the circle of radius c = 5 − √75 at the height 5:
        // π ∫ (c + √(100 − w²))² dw over [−5, 5] = π (10 c² + 2 c (5 √75 + 100 π / 6) + 1000 − 250 / 3).
        let c = 5.0 - sqrt(75.0);
        let pi = std::f64::consts::PI;
        let belt = pi * (10.0 * c * c + 2.0 * c * (5.0 * sqrt(75.0) + 100.0 * pi / 6.0) + 1000.0 - 250.0 / 3.0);
        assert_volumes(&translation, &[belt]);

        // Without `addGuides` Onshape keeps the guides and does not use them: the cylinder.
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

        // Without `matchConnections` Onshape keeps the connections and does not use them.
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

    #[test]
    fn a_loft_to_a_point_is_unsupported() {
        let program = program(&format!(
            "var sketch = newSketch(context, id + \"F0\", {{\"sketchPlane\" : qUnion([{TOP}])}});\n\
             {LOFT_CIRCLE}\n\
             skSolve(sketch);\n\
             loft(context, id + \"F3\", {{\"sheetProfilesArray\" : [\
             {{ \"sheetProfileEntities\" : qUnion([qSketchRegion(id + \"F0\", false)]) }}, \
             {{ \"sheetProfileEntities\" : qUnion([{ORIGIN}]) }}]}});"
        ));
        match FeatureScriptTranslator.translate(&program, Arc::new(NoBugs), &mut |_| {}) {
            Err(TranslationError::Unsupported(why)) => assert_eq!(why, "loft point section"),
            other => panic!("{:?}", other.map(|t| t.result.is_ok())),
        }
    }

    #[test]
    fn a_loft_to_a_face_of_a_body_is_unsupported() {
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
        match translate(&program) {
            Err(TranslationError::Unsupported(why)) => assert_eq!(why, "loft face section"),
            other => panic!("{:?}", other.map(|t| t.result.is_ok())),
        }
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
