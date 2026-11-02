//! The translation of a FeatureScript program of the library into a part of the kernel: every operation becomes the
//! feature of the kernel that does the same, and every query of the program a reference to the object of the kernel
//! that corresponds to it. The part is built feature by feature, because a query is resolved in the state before its
//! feature.
//!
//! The queries of the library name objects structurally, as the naming of the kernel does, so they are translated
//! structurally, not by position:
//!
//! - `qCreatedBy(makeId("Top.planeOp"))`, `Front`, `Right`: the base plane.
//! - `qSketchRegion(sketch, filterInnerLoops)`: the regions of the sketch; with the filter without those in a hole of
//!   another and those inside a closed curve that lies inside the area of the sketch.
//! - An `IMPRINT` face, bounded by imprint edges of entities with a sense ±1, each told by the vertices at its ends
//!   (intersections with other entities, by their order where several): the region bounded by these pieces of the
//!   entities on the side.
//! - The `SWEPT_FACE` of an extrude or a revolve from entities: the faces `Side` of the feature from them.
//! - The `CAP_FACE` of an extrude or a revolve, `isStart`: the face `Start` or `End` whose regions are bounded by the
//!   entities; for a sketch plane the faces whose regions most of them bound.
//! - `COPY`, `MERGE`, `SPLIT` of a boolean, for a sketch plane: the face it derives from, which lies in the same
//!   plane; for a fillet: every face that derives from what it names.
//! - The `CAP_EDGE` of an extrude or a revolve from entities: the edges between the face `Side` from the entities
//!   and the face `Start` or `End` they bound; the `SWEPT_EDGE` from entities: the edges between two faces `Side`,
//!   one of the feature, each from some of the entities and both together from all (an entity lying on another
//!   gives a face from both, the edges of a boolean faces of two features). `COPY`, `MERGE`, `SPLIT` of a boolean:
//!   the edges it derives from; `INTERSECT`: the edges between the faces it derives from.
//! - The axis of a revolve: a line of a sketch (`sQuery`), or an edge query naming one edge.
//!
//! Decisions for the frame of a sketch: the coordinates of the program are those of Onshape's frame, which the
//! translation turns into the kernel's frame on the same plane ([`onshape_turn`]). Both frames have the projection
//! of the world origin as their origin and the normal of the face; they differ in the x axis on tilted planes.
//! Rejected: reading the stored frames, because the library stores them by the original names of the features, which
//! the programs no longer carry, and matching sketches by coordinates is ambiguous for 8 % of them.
//!
//! A query of an object the program does not have (yet) names nothing, as Onshape evaluates it at its feature: an
//! entity no sketch has, a sketch the program creates later, an intersection of entities that do not meet, a face of
//! an entity on the side where it bounds no region.
//!
//! An operation, an option or a sketch entity the kernel does not have makes the program unsupported, not failed, and
//! so does a query whose faces the kernel's regions do not reproduce: a region Onshape closes with the edges of the
//! face a sketch lies on, a face Onshape names by the order of intersections where that order decides, a face several
//! regions match. A piece of entities lying on each other is named by the entity the kernel's region names it by; a
//! query of another of them names nothing. A query that does not resolve otherwise makes the translation fail.
//!
//! Where Onshape's extrude or revolve does more than the kernel's, the translation builds what Onshape builds from
//! features of the kernel, instead of the kernel taking over Onshape's rules: the regions of several sketches are
//! extruded or revolved one sketch after the other, a tool that adds to no part becomes a body of its own, and a
//! feature that removes nothing is suppressed.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::TAU;
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_features::prelude::*;
use pm_features::{
    BasePlane, BugSink, EndCondition, ExtrudeExtent, ExtrudeFeature, Feature, FeatureError, FeatureFailure,
    FilletFeature, FilletSet, Overflow, ParameterError, Part, PlaneChoice, RevolveExtent, RevolveFeature, SketchEntry,
    SketchFeature, State, ToolOperation,
};
use pm_geometry::{Curve, CurveEval, Frame};
use pm_naming::{Evidence, FIRST_NUMBER, Name, NameBody, Reference, RegionSide, Token};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box3, Comparison, DisjointSets, LINEAR_RESOLUTION, MAX_LOCAL_TOL, Transform, Vec2, Vec3, atan2,
    bridges, classify, compare_exact, compare_with_tolerance, largest_exact, sin_cos,
};
use pm_sketch::{
    ArcEntity, CircleEntity, EllipseEntity, Entity, EntityGeometry, EntityId, LineEntity, PointEntity, Region, Sketch,
    SketchEdit, SketchObject, SketchRef,
};
use pm_topology::BodyRef;

use crate::featurescript::{Call, Expr, read_program};

/// The most orders of the intersections named by their order in the queries of one extrude that the translation
/// tries (see `Builder::regions`): 4! for four intersections of one pair, or two pairs of two and one of three. The
/// regions are resolved once per order; the library's extrudes name at most a few pairs of two.
const MAX_INTERSECTION_ORDERS: usize = 24;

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
    /// translation stays one call that the library and the tests use alike.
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
        let calls =
            read_program(program).map_err(|e| TranslationError::Syntax(format!("{} at {}", e.expected, e.offset)))?;
        let mut builder = Builder {
            part: Part::new(sink),
            features: BTreeMap::new(),
            further: BTreeMap::new(),
            sketches: BTreeMap::new(),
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
    /// Per entity of the program its id and the edit that creates it.
    entities: Vec<(String, usize)>,
}

/// The state of a translation.
struct Builder<'a> {
    part: Part,
    /// Per id of a feature of the program the name of the feature of the kernel.
    features: BTreeMap<String, Name>,
    /// Per id of a feature of the program the names of the further features of the kernel it became, e.g. the
    /// extrude of the regions of a second sketch; queries of the faces it created name all of them.
    further: BTreeMap<String, Vec<Name>>,
    /// Per id of a sketch of the program the names of its entities by their ids in the program.
    sketches: BTreeMap<String, BTreeMap<String, Name>>,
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
            "fillet" => self.fillet(&call.args),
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
                let face = self.face(plane)?;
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
            entities: Vec::new(),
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
                        start: sketch.point(arc.start),
                        mid: sketch.mid_point(arc.mid),
                        end: sketch.point(arc.end),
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
        let (sketch, names) = match Sketch::new(name.clone(), BasePlane::Top.frame(false)).edit(&open.edits) {
            Ok(solved) => solved,
            Err(error) => {
                return Ok(Err(FeatureFailure {
                    feature: at,
                    feature_name: name,
                    error: FeatureError::Sketch(error),
                }));
            }
        };
        let entities = open
            .entities
            .into_iter()
            .map(|(id, edit)| (id, names[edit][0].clone()))
            .collect();
        self.sketches.insert(open.id.clone(), entities);
        self.features.insert(open.id, name.clone());
        let feature = SketchFeature::new(name, open.placement, false, sketch);
        let at = self.part.insert(Feature::Sketch(feature));
        Ok(self.part.regenerate(at))
    }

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
                // built right among those programs carry it.
                | "offsetDistance"
                | "hasSecondDirection"
                | "secondDirectionDepth"
                | "secondDirectionOppositeDirection" => true,
                "endBound" | "secondDirectionBound" => matches!(
                    value,
                    Expr::Name(n) if n.ends_with(".BLIND") || n.ends_with(".SYMMETRIC") || n.ends_with(".THROUGH_ALL")
                ),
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
        let symmetric =
            flag("symmetric") || matches!(map.get("endBound"), Some(Expr::Name(n)) if n.ends_with(".SYMMETRIC"));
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
        // A bound through all ignores the depth the program still writes (the default of the field Onshape hides):
        // neither its value nor its sign acts.
        let through = |key: &str| matches!(map.get(key), Some(Expr::Name(n)) if n.ends_with(".THROUGH_ALL"));
        let (first_through, second_through) = (through("endBound"), through("secondDirectionBound"));
        let end = |through_all: bool, depth: f64| {
            if through_all {
                EndCondition::ThroughAll
            } else {
                EndCondition::Blind(depth.abs())
            }
        };
        let turns = |through_all: bool, depth: f64| !through_all && negative(depth);
        let none = |through_all: bool, depth: f64| !through_all && zero(depth);
        let mut flip = flag("oppositeDirection") != turns(first_through, depth);
        let extent = if symmetric && first_through {
            // Decision: Onshape's symmetric extrude through all goes through all on both sides; the kernel has no
            // symmetric extent through all, because the end of a side through all lies beyond the part by a margin
            // and no cut or intersection depends on it, so it is two sides through all.
            ExtrudeExtent::TwoSides {
                first: EndCondition::ThroughAll,
                second: EndCondition::ThroughAll,
            }
        } else if symmetric {
            ExtrudeExtent::Symmetric(depth.abs())
        } else if flag("hasSecondDirection") {
            let second = map
                .get("secondDirectionDepth")
                .and_then(Expr::number)
                .ok_or_else(|| syntax("the depth of the second direction"))?;
            // Each direction is given against the normal of the sketch, not against the other: the first with
            // oppositeDirection, the second with secondDirectionOppositeDirection (true unless the program says
            // false), each turned by a negative depth of a blind bound. Onshape's extrude splits the tool at the
            // sketch exactly where the two differ, so they lie on opposite sides only then.
            let second_against = (map.get("secondDirectionOppositeDirection") != Some(&Expr::Bool(false)))
                != turns(second_through, second);
            if second_against == flip {
                return Err(unsupported("extrude second direction on the side of the first"));
            }
            // Decision: Onshape extrudes two directions of which one has the blind depth 0 to the other side only;
            // the kernel's two sides each need a positive length (`LengthNotPositive`), so that extrude is one side.
            // Rejected: two extrudes, which would split the faces the program names.
            if none(first_through, depth) {
                flip = !flip;
                ExtrudeExtent::OneSide(end(second_through, second))
            } else if none(second_through, second) {
                ExtrudeExtent::OneSide(end(first_through, depth))
            } else {
                ExtrudeExtent::TwoSides {
                    first: end(first_through, depth),
                    second: end(second_through, second),
                }
            }
        } else {
            ExtrudeExtent::OneSide(end(first_through, depth))
        };
        self.sweep(id, map, &Sweep::Extrude { extent, flip })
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
        let kind = match map.get("operationType") {
            None => "NEW",
            Some(Expr::Name(n)) => match n.rsplit('.').next() {
                Some(kind @ ("NEW" | "ADD" | "REMOVE")) => kind,
                Some("INTERSECT") if groups.len() == 1 => "INTERSECT",
                Some("INTERSECT") => {
                    return Err(unsupported(&format!("{what} INTERSECT of regions of several sketches")));
                }
                _ => return Err(unsupported(&format!("{what} operationType {n}"))),
            },
            Some(other) => return Err(unsupported(&format!("{what} operationType {}", describe(other)))),
        };
        let name = self.part.new_feature_name(sweep.token());
        self.features.insert(id.to_string(), name.clone());
        for (k, regions) in groups.into_iter().enumerate() {
            let name = if k == 0 {
                name.clone()
            } else {
                self.part.new_feature_name(sweep.token())
            };
            let all = self.body_names();
            let scope = if kind == "ADD" {
                self.touched(&name, &regions, sweep, all.clone())
            } else {
                all.clone()
            };
            let bodies = |names: &[Name]| -> Result<Vec<Reference>, TranslationError> {
                names.iter().map(|n| reference(self.state(), n.clone())).collect()
            };
            let operation = match kind {
                "ADD" if scope.is_empty() => ToolOperation::NewBody,
                "ADD" => ToolOperation::Add(bodies(&scope)?),
                "REMOVE" => ToolOperation::Remove(bodies(&all)?),
                "INTERSECT" => ToolOperation::Intersect(bodies(&all)?),
                _ => ToolOperation::NewBody,
            };
            if let Err(failure) = self.insert_tool(id, name, regions, sweep, operation) {
                return Ok(Err(failure));
            }
        }
        Ok(Ok(()))
    }

    /// A fillet of constant radius along edges and the edges of faces, with or without tangent propagation.
    ///
    /// `allowEdgeOverflow : false` asks to keep the edges a blend overflows, [`Overflow::KeepEdge`]: the ball rolls along
    /// such an edge where the blend can build that, and notches where not. Where a contact curve overflows a whole rim
    /// (a round wider than the side it stands on, around a ring) no cliff edge is built yet, and the shape is the
    /// notch's. Library part 00805167 shows the difference: four rounds of radius 3 overflowing a convex edge of 6.6° on
    /// an extrusion 7 deep take 17.887 mm² per corner with the notch, 16.695 mm² in Onshape. Without it, or with
    /// `true`, the program leaves the overflow to the defaults of its system, which resolve it by the convexity of the
    /// overflowed edge as the blend does, [`Overflow::ByConvexity`].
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
        let propagate = map.get("tangentPropagation") != Some(&Expr::Bool(false));
        let Some(Expr::Call(f, union)) = map.get("entities") else {
            return Err(syntax("the entities of a fillet"));
        };
        let [Expr::List(queries)] = union.as_slice() else {
            return Err(syntax("the entities of a fillet"));
        };
        if f != "qUnion" {
            return Err(syntax("the entities of a fillet"));
        }
        let mut names = Vec::new();
        for query in queries {
            let hits = match query {
                Expr::Call(_, q) if q.get(2) == Some(&Expr::Name("EDGE".to_string())) => self.edge_names(query)?,
                Expr::Call(_, q) if q.get(2) == Some(&Expr::Name("FACE".to_string())) => {
                    self.faces_matching(&self.face_criteria(query)?)
                }
                _ => return Err(query_error("an edge or a face", query)),
            };
            if hits.is_empty() {
                return Err(query_error("an edge or a face named so", query));
            }
            names.extend(hits);
        }
        names.sort();
        names.dedup();
        let state = self.state();
        let targets = names
            .into_iter()
            .map(|n| reference(state, n))
            .collect::<Result<Vec<_>, _>>()?;
        let name = self.part.new_feature_name(Token::Fillet);
        self.features.insert(id.to_string(), name.clone());
        let overflow = if map.get("allowEdgeOverflow") == Some(&Expr::Bool(false)) {
            Overflow::KeepEdge
        } else {
            Overflow::ByConvexity
        };
        let feature = FilletFeature::new(name, vec![FilletSet { targets, radius }], propagate).with_overflow(overflow);
        let at = self.part.insert(Feature::Fillet(feature));
        Ok(self.part.regenerate(at))
    }

    /// The names of the edges in the current state an edge query names: the edges between two faces that meet one of
    /// its criteria.
    fn edge_names(&self, query: &Expr) -> Result<Vec<Name>, TranslationError> {
        let criteria = self.edge_criteria(query)?;
        let world = self.state().world();
        let mut names = Vec::new();
        for (_, edge) in world.edges().iter() {
            let faces: Vec<Name> = edge.lanes().map(|l| world.lane(l).face().name().clone()).collect();
            let [a, b] = faces.as_slice() else {
                continue;
            };
            if criteria.iter().any(|c| c.matches(a, b) || c.matches(b, a)) {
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
                pairs.extend(self.edge_criteria(d)?);
            }
            return Ok(pairs);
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
        if !is_sweep(op) {
            return Err(TranslationError::Unsupported(format!("edge query {}", describe(query))));
        }
        let creators = self.creators(id)?;
        let entities = self.disambiguation_entities(data, query)?;
        match kind {
            Some("CAP_EDGE") if !entities.is_empty() => {
                let roles: &'static [Token] = match data.and_then(|d| d.get("isStart")) {
                    Some(Expr::Bool(true)) => &[Token::Start],
                    Some(Expr::Bool(false)) => &[Token::End],
                    _ => &[Token::Start, Token::End],
                };
                let side = FaceCriterion {
                    creators: creators.clone(),
                    roles: &[Token::Side],
                    entities: entities.clone(),
                };
                let cap = FaceCriterion {
                    creators,
                    roles,
                    entities,
                };
                Ok(vec![EdgeCriterion::Between(vec![side], vec![cap])])
            }
            Some("SWEPT_EDGE") => {
                // Decision: Onshape names a swept edge by every entity that meets at its vertex, also by one lying
                // on another there whose piece the region names by the other: an edge of a rectangle lying on the
                // edge of a rectangle beside it, where the regions are united into one profile. That entity bounds no
                // face of the feature, in the kernel as in Onshape, and is left out, as an entity the sketch does not
                // have, where at least two entities with a face are left; otherwise the edge lies beside a face of
                // no entity of the feature, and the query keeps all its entities, which name no edge. Measured on
                // the library, with the merged faces of `EdgeCriterion::Sides`: of the parts whose translation failed
                // at an edge or a face named so, 81 without a revolve now get further, 28 of them build right and 3
                // wrong; of the 8 such parts with a revolve 3 build right; no other part changes. Rejected: requiring
                // a face of every entity, which leaves these edges unnamed.
                let sides = self.side_sources(&creators);
                let with_face: Vec<Name> = entities
                    .iter()
                    .filter(|e| sides.binary_search(e).is_ok())
                    .cloned()
                    .collect();
                let entities = if with_face.len() >= 2 { with_face } else { entities };
                if entities.len() < 2 {
                    return Err(TranslationError::Unsupported(format!("edge query {}", describe(query))));
                }
                Ok(vec![EdgeCriterion::Sides { creators, entities }])
            }
            _ => Err(TranslationError::Unsupported(format!("edge query {}", describe(query)))),
        }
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
                    sources.extend(from.iter().cloned());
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

    /// The references to the regions an extrude or a revolve takes: `qUnion([…])` of region queries, grouped by the sketch the
    /// query names, the groups in the order in which the queries name their sketches first.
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
        for orders in intersection_orders(&ordered)? {
            if self.region_groups(queries, &orders, &mut BTreeMap::new()) != first {
                return Err(unsupported("an imprint edge named by the order of intersections"));
            }
        }
        let state = self.state();
        first?
            .into_iter()
            .map(|names| names.into_iter().map(|n| reference(state, n)).collect())
            .collect()
    }

    /// The names of the regions the queries select under the orders of intersections `orders`, grouped by the
    /// sketch the query names, each group sorted, the groups in the order in which the queries name their sketches
    /// first. A query that selects no region, e.g. of an empty sketch, adds nothing. `ordered` collects the pairs of
    /// entities whose intersections the queries name by their order, with the number of intersections.
    fn region_groups(
        &self,
        queries: &[Expr],
        orders: &IntersectionOrders,
        ordered: &mut BTreeMap<EntityPair, usize>,
    ) -> Result<Vec<Vec<Name>>, TranslationError> {
        let mut groups: Vec<(Option<&str>, Vec<Name>)> = Vec::new();
        for q in queries {
            let sketch = match q {
                Expr::Call(_, args) => args.first().and_then(Expr::feature_id).map(|(id, _)| id),
                _ => None,
            };
            let names = self.region_names(q, orders, ordered)?;
            match groups.iter_mut().find(|(s, _)| *s == sketch) {
                Some((_, group)) => group.extend(names),
                None => groups.push((sketch, names)),
            }
        }
        Ok(groups
            .into_iter()
            .filter(|(_, names)| !names.is_empty())
            .map(|(_, mut names)| {
                names.sort();
                names.dedup();
                names
            })
            .collect())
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
                let regions = self.sketch_regions(id)?;
                let inner = if args.get(1) == Some(&Expr::Bool(true)) {
                    self.inner_regions(id)?
                } else {
                    Vec::new()
                };
                Ok(regions
                    .iter()
                    .filter(|r| !inner.contains(&r.name))
                    .map(|r| r.name.clone())
                    .collect())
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

    /// The region of the sketch `id` that the imprint edges `edges` of an imprint face query bound; empty if the
    /// query names no face.
    ///
    /// Onshape's imprint faces are the regions of the sketch, also where the sketch lies on a face of the part,
    /// where the edges of the face bound them too. A query names one face. Where no region matches, or several,
    /// the regions of the kernel's sketch are not the faces of Onshape's imprint, for one of these reasons, which
    /// make the program unsupported:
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
    /// Decision for entities lying on each other where the region is bounded: the kernel's region names the piece
    /// they share by one of them (the entity of the smallest name, see the arrangement of the sketch), and a query
    /// of another of them names no face, as Onshape derives the edge of the shared piece from one entity only and
    /// finds no edge derived from the other. Measured on the library: of the 28 parts the classification traced to
    /// such a query, 27 build right, the other wrong by an extrude elsewhere; of 480 parts that failed or differed
    /// otherwise, 4 more build right and 1 wrong, where a line lies on two others, one of them a rectangle of no
    /// height. Rejected: refusing these queries as unsupported, which left all these parts unbuilt; and naming no face
    /// also for a query of the entity the region keeps, which builds none of the 28 right.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for the reasons above; [`TranslationError::Query`] if `id` is no sketch.
    fn imprint_region(&self, id: &str, edges: &[ImprintEdge]) -> Result<Option<Name>, TranslationError> {
        let regions = self.sketch_regions(id)?;
        let matching: Vec<&Region> = regions.iter().filter(|r| edges.iter().all(|e| e.bounds(r))).collect();
        match matching.as_slice() {
            [one] => return Ok(Some(one.name.clone())),
            [_, _, ..] => return Err(unsupported("an imprint face that names several regions")),
            [] => {}
        }
        let sided = |e: &ImprintEdge, r: &Region| r.bounds.iter().any(|b| b.entity == e.entity && b.side == e.side);
        if self.on_face(id) && edges.iter().any(|e| !regions.iter().any(|r| sided(e, r))) {
            return Err(unsupported("a region closed by the face of the sketch"));
        }
        // An entity on the side of a region whose loops do not run along it lies on another entity there, which
        // the region names for the shared piece: the query names no face.
        let overlapped = edges.iter().any(|e| {
            regions
                .iter()
                .any(|r| sided(e, r) && !r.loops.iter().flat_map(|l| &l.segments).any(|s| s.entity == e.entity))
        });
        if overlapped {
            return Ok(None);
        }
        if edges
            .iter()
            .any(|e| !regions.iter().any(|r| r.bounds.iter().any(|b| b.entity == e.entity)))
        {
            return Err(unsupported("an imprint edge that bounds no region"));
        }
        Ok(None)
    }

    /// The regions `qSketchRegion` leaves out with its filter of inner loops: those in a hole of another region, and
    /// those enclosed by closed chains of entities that lie inside the area of the sketch, also where other entities
    /// divide the area inside them.
    ///
    /// A closed chain is a closed curve (a circle, an ellipse) or a cycle of lines and arcs joined at their ends; it
    /// lies inside the area of the sketch if every edge its entities lie on lies between two regions, an entity lying
    /// on another counting with the edges it shares ([`Region::entities_on`]). The regions not enclosed by such
    /// chains are those reached from a region on the outer boundary of the sketch (one with an edge that has no region
    /// on its other side) across edges on which no chain lies, and those with a corner on the outer boundary; the
    /// others are left out. Where what a chain encloses reaches the outer boundary at a corner, the regions around it do
    /// not close around it, and it is no hole of their union: a hexagon whose corners lie on the outline of the sketch
    /// keeps its inside (library part 00336758, four regions around a hexagon, 1 solid). The strips drawn as rectangles
    /// along the sides of a rectangle end on the outer boundary with their sides, but the rectangle they enclose does not.
    ///
    /// Decision (only the regions in a hole of another region were left out): Onshape leaves out the regions inside
    /// such a chain whether or not another entity divides them; measured on the library, a circle inside a rectangle
    /// and halved by a line across both, a circle inside a triangle crossed by a line from a corner, and two
    /// concentric circles on the diameter of a rectangle each built without the whole disc, which the regions in a
    /// hole do not cover, because each half of the disc touches the outer contour of the region beside it; and a
    /// frame of two rectangles joined by two short lines, or four strips drawn as rectangles along the sides of a
    /// rectangle, whose inner rectangle no hole holds. The chains are closed by the ends of the entities, not by their
    /// intersections: a line through a circle closes no chain with it, and the regions on both its sides inside the
    /// circle are enclosed by the circle alone. Measured on the library: of the 11 parts whose difference the
    /// classification traced to chains of lines, 7 build right, and none of the 240 parts with this filter among
    /// 500 changes. Rejected: leaving out every region the union of the others encloses, which also leaves out the
    /// lower half of the ring between the two concentric circles, and the pieces between the circle of a gear and the
    /// bases of its teeth, which Onshape keeps (2 of those 240 parts built wrong); and only closed curves as chains,
    /// which keeps the inner rectangle of the frame.
    ///
    /// # Errors
    /// [`TranslationError::Query`] if `id` is no sketch.
    ///
    /// # Cost
    /// O(s log s) for the s segments of the loops of all regions, per edge the entities on it
    /// ([`Region::entities_on`]), linear in the entities for the chains, and the tests of [`Region::lies_in_hole_of`]
    /// for every pair of regions; sketches of the library have at most a few hundred segments.
    fn inner_regions(&self, id: &str) -> Result<Vec<Name>, TranslationError> {
        let entry = self.sketch_entry(id)?;
        let (regions, sketch) = (&entry.regions, &entry.sketch);
        let entity = |name: &Name| match sketch.object(name) {
            Ok(SketchObject::Entity(id)) => id,
            _ => panic!(
                "{} bounds a region of the sketch but is no entity of it",
                name.to_text()
            ),
        };
        // Per edge of the plane graph of the sketch, by its entity and range, which are the same on both its sides:
        // the regions it bounds and the entities lying on it.
        let mut edges: BTreeMap<(EntityId, u64, u64), RegionEdge> = BTreeMap::new();
        for (i, region) in regions.iter().enumerate() {
            for s in region.loops.iter().flat_map(|l| &l.segments) {
                edges
                    .entry((entity(&s.entity), s.t0.to_bits(), s.t1.to_bits()))
                    .or_insert_with(|| RegionEdge {
                        regions: Vec::new(),
                        on: region.entities_on(s, sketch).iter().map(entity).collect(),
                        ends: [s.curve.eval(s.t0), s.curve.eval(s.t1)],
                    })
                    .regions
                    .push(i);
            }
        }
        // The entities on an edge and with every edge they lie on between two regions.
        let mut between: BTreeMap<EntityId, bool> = BTreeMap::new();
        for edge in edges.values() {
            for &e in &edge.on {
                *between.entry(e).or_insert(true) &= edge.regions.len() == 2;
            }
        }
        // The chains among them: closed curves, and lines and arcs that are no bridge of the graph of their ends. Ends
        // within the linear resolution of each other are one node: the program's ends of a chain differ in the last
        // bits where a pattern or a mirror drew it.
        let inside: Vec<(EntityId, &Entity)> = sketch
            .entities()
            .filter(|(e, _)| between.get(e) == Some(&true))
            .collect();
        let positions: Vec<Vec3> = inside
            .iter()
            .filter_map(|(_, e)| e.geometry.ends())
            .flat_map(|(a, b)| [sketch.point(a).position, sketch.point(b).position])
            .collect();
        let mut nodes = DisjointSets::new(positions.len());
        nodes.unite_touching(|i| (positions[i], LINEAR_RESOLUTION / 2.0));
        // The ends of the k-th entity with ends are the positions 2k and 2k + 1.
        let mut with_ends = 0;
        let mut ends: Vec<Option<(usize, usize)>> = Vec::with_capacity(inside.len());
        for (_, e) in &inside {
            ends.push(e.geometry.ends().map(|_| {
                let at = 2 * with_ends;
                with_ends += 1;
                (nodes.find(at), nodes.find(at + 1))
            }));
        }
        let chains: BTreeSet<EntityId> = inside
            .iter()
            .zip(bridges(positions.len(), &ends))
            .filter(|(_, bridge)| !bridge)
            .map(|(&(e, _), _)| e)
            .collect();
        // The regions reached from the outer boundary across the edges on which no chain lies.
        let mut reached = DisjointSets::new(regions.len());
        for edge in edges.values() {
            if let [a, b] = edge.regions[..]
                && !edge.on.iter().any(|e| chains.contains(e))
            {
                reached.union(a, b);
            }
        }
        let mut outer: BTreeSet<usize> = edges
            .values()
            .filter_map(|edge| match edge.regions[..] {
                [one] => Some(reached.find(one)),
                _ => None,
            })
            .collect();
        // What a chain encloses with a corner on the outer boundary is no hole of the regions around it.
        let outer_corners: Vec<Vec3> = edges
            .values()
            .filter(|edge| edge.regions.len() == 1)
            .flat_map(|edge| edge.ends)
            .collect();
        let at_outer_corner = |p: Vec3| outer_corners.iter().any(|c| c.coincides(p, LINEAR_RESOLUTION));
        for edge in edges.values() {
            if edge.ends.into_iter().any(at_outer_corner) {
                for &region in &edge.regions {
                    outer.insert(reached.find(region));
                }
            }
        }
        Ok(regions
            .iter()
            .enumerate()
            .filter(|&(i, r)| !outer.contains(&reached.find(i)) || regions.iter().any(|other| r.lies_in_hole_of(other)))
            .map(|(_, r)| r.name.clone())
            .collect())
    }

    /// The regions of the sketch with the id `id` in the program, in the current state.
    ///
    /// # Errors
    /// [`TranslationError::Query`] if `id` names no feature or no sketch.
    fn sketch_regions(&self, id: &str) -> Result<&[Region], TranslationError> {
        Ok(self.sketch_entry(id)?.regions.as_slice())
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
    /// its start. Vertices of geometry of the model tell nothing the sketch knows and are left out. `ordered`
    /// collects the pairs whose intersections are named by their order.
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
            let edge_data = match edge {
                Expr::Call(_, args) => args.get(3),
                _ => None,
            };
            let mut vertices = Vec::new();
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
                let sources: Option<Vec<&str>> = derived
                    .iter()
                    .map(|d| sketch_entity(d).filter(|(s, _)| *s == sketch).map(|(_, e)| e))
                    .collect();
                let Some(sources) = sources else {
                    continue;
                };
                let ids = sources;
                let Some(sources) = ids
                    .iter()
                    .map(|e| entities.get(*e).cloned())
                    .collect::<Option<Vec<Name>>>()
                else {
                    return Ok(None);
                };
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
                            Some(k) => {
                                let pair = (sketch.to_string(), ids[0].to_string(), ids[1].to_string());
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
                // The entities do not meet (there): the query names a vertex the sketch does not have.
                if points.is_empty() {
                    return Ok(None);
                }
                vertices.push(ImprintVertex {
                    points,
                    at_end: compare_exact(
                        vertex_sense,
                        0.0,
                        "a value as the program gives it: its sign is a datum of the program, not a measurement",
                    ) == Ordering::Greater,
                });
            }
            edges.push(ImprintEdge {
                entity,
                side: if compare_exact(
                    sense,
                    0.0,
                    "a value as the program gives it: its sign is a datum of the program, not a measurement",
                ) == Ordering::Greater
                {
                    RegionSide::Left
                } else {
                    RegionSide::Right
                },
                vertices,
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
    /// - `COPY`, `MERGE`, `SPLIT` of a boolean: the faces the first face it derives from names.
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
            return self.face_names(first);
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

    /// The criterion of the faces a face query of an extrude or a revolve names: `SWEPT_FACE` the face `Side` from its
    /// entity, `CAP_FACE` the face `Start` or `End` (both without `isStart`) whose regions its entities bound.
    ///
    /// Onshape names the faces of both alike: the swept face of an entity, the cap at the sketch where the sweep
    /// starts (`isStart`) and the cap where it ends. So does the kernel, whose revolve starts at the sketch for one
    /// direction and at the far end of the second for two.
    fn swept_face(&self, query: &Expr) -> Result<FaceCriterion, TranslationError> {
        let Expr::Call(_, args) = query else {
            return Err(query_error("a face query", query));
        };
        let (id, op) = args
            .first()
            .and_then(Expr::feature_id)
            .ok_or_else(|| query_error("the feature of a face query", query))?;
        if !is_sweep(op) {
            return Err(TranslationError::Unsupported(format!("face query {}", describe(query))));
        }
        let data = args.get(3);
        let roles: &'static [Token] = match (kind_of(args), data.and_then(|d| d.get("isStart"))) {
            (Some("SWEPT_FACE"), _) => &[Token::Side],
            (Some("CAP_FACE"), Some(Expr::Bool(true))) => &[Token::Start],
            (Some("CAP_FACE"), Some(Expr::Bool(false))) => &[Token::End],
            (Some("CAP_FACE"), _) => &[Token::Start, Token::End],
            _ => return Err(TranslationError::Unsupported(format!("face query {}", describe(query)))),
        };
        let creators = self.creators(id)?;
        Ok(FaceCriterion {
            creators,
            roles,
            entities: self.disambiguation_entities(data, query)?,
        })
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
        if names.is_empty() {
            return Err(query_error("an entity a sketch has", query));
        }
        Ok(names)
    }
}

/// How a tool feature of the program sweeps its regions, everything of it but the regions and the operation: what
/// the translation keeps the same over the features it makes of one operation of the program ([`Builder::sweep`]).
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
        }
    }

    /// The token of the names of its features.
    fn token(&self) -> Token {
        match self {
            Sweep::Extrude { .. } => Token::Extrude,
            Sweep::Revolve { .. } => Token::Revolve,
        }
    }

    /// The operation of the program, for the reasons of the translation.
    fn what(&self) -> &'static str {
        match self {
            Sweep::Extrude { .. } => "extrude",
            Sweep::Revolve { .. } => "revolve",
        }
    }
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
    /// The entities lying on it, the one it comes from first ([`Region::entities_on`]).
    on: Vec<EntityId>,
    /// Its ends in the coordinates of the sketch.
    ends: [Vec3; 2],
}

/// A piece of an entity that an imprint face query names as a boundary of its region.
struct ImprintEdge {
    /// The entity.
    entity: Name,
    /// The side of the entity, seen in its direction, on which the region lies.
    side: RegionSide,
    /// The vertices that tell the piece from the other pieces of the entity.
    vertices: Vec<ImprintVertex>,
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
    /// at the ends of the piece.
    fn bounds(&self, region: &Region) -> bool {
        region.loops.iter().any(|l| {
            l.segments.iter().enumerate().any(|(i, s)| {
                // The region lies to the left of its loops: on the left of the entity where the loop runs along it.
                if s.entity != self.entity || s.reversed != (self.side == RegionSide::Right) {
                    return false;
                }
                self.vertices.iter().all(|v| {
                    let Some(&first) = l.corners.get(i) else {
                        return false;
                    };
                    let second = l.corners[(i + 1) % l.corners.len()];
                    let (start, end) = if s.reversed { (second, first) } else { (first, second) };
                    let corner = if v.at_end { end } else { start };
                    v.points.iter().any(|p| p.coincides(corner, LINEAR_RESOLUTION))
                })
            })
        })
    }
}

/// What a face query of an extrude or a revolve names, structurally: a face the feature `creator` created in one of `roles`, whose
/// sources (for `Side`) or whose regions' bounds (for `Start` and `End`) contain all `entities`.
struct FaceCriterion {
    /// The features that may have created the face ([`Builder::creators`]).
    creators: Vec<Name>,
    /// The roles of the face.
    roles: &'static [Token],
    /// The entities that name the face, not empty (`Builder::disambiguation_entities`).
    entities: Vec<Name>,
}

/// What an edge query names, by the faces on both sides of its edges.
enum EdgeCriterion {
    /// One face meets one of the first criteria, the other one of the second.
    Between(Vec<FaceCriterion>, Vec<FaceCriterion>),
    /// Both faces are faces `Side` (or merged from such faces), the first of one of `creators`, each from some of
    /// `entities` and both together from all.
    Sides { creators: Vec<Name>, entities: Vec<Name> },
}

impl EdgeCriterion {
    /// True if an edge with the face `a` on one side and `b` on the other meets the criterion in this order.
    fn matches(&self, a: &Name, b: &Name) -> bool {
        match self {
            EdgeCriterion::Between(x, y) => x.iter().any(|c| c.matches(a)) && y.iter().any(|c| c.matches(b)),
            EdgeCriterion::Sides { creators, entities } => {
                // The sources of the parts of a face (all of them of the entities) that are faces `Side`, of one of
                // the creators where `own`: a face a boolean merged from the sides of entities in a row, e.g. two
                // lines on one cone, counts with the parts the query names.
                let sources = |name: &Name, own: bool| {
                    let mut from: Vec<Name> = Vec::new();
                    for part in face_parts(name) {
                        if let NameBody::Created {
                            creator: c,
                            role: Token::Side,
                            sources,
                        } = part.body()
                            && (!own || creators.contains(c))
                            && !sources.is_empty()
                            && sources.iter().all(|s| entities.contains(s))
                        {
                            from.extend(sources.iter().cloned());
                        }
                    }
                    (!from.is_empty()).then_some(from)
                };
                let (Some(x), Some(y)) = (sources(a, true), sources(b, false)) else {
                    return false;
                };
                entities.iter().all(|e| x.contains(e) || y.contains(e))
            }
        }
    }
}

impl FaceCriterion {
    /// True if the face named `name` meets the criterion: its stem, or for a merged face the stem of one of its parts.
    fn matches(&self, name: &Name) -> bool {
        self.score(name) == self.entities.len()
    }

    /// How many of the entities name the face named `name`: of its stem, or for a merged face of the part with the
    /// most, if it was created by one of the creators in one of the roles; 0 otherwise.
    fn score(&self, name: &Name) -> usize {
        face_parts(name)
            .iter()
            .filter_map(|part| {
                let NameBody::Created { creator, role, sources } = part.body() else {
                    return None;
                };
                if !self.creators.contains(creator) || !self.roles.contains(role) {
                    return None;
                }
                let bounded: Vec<Name> = if *role == Token::Side {
                    sources.clone()
                } else {
                    sources.iter().flat_map(region_entities).collect()
                };
                Some(self.entities.iter().filter(|e| bounded.contains(e)).count())
            })
            .max()
            .unwrap_or(0)
    }
}

impl OpenSketch {
    /// The reference to the point at `p`: the one created before at the same coordinates, or a new one.
    fn point(&mut self, p: (f64, f64)) -> SketchRef {
        let key = (p.0.to_bits(), p.1.to_bits());
        let edit = match self.points.get(&key) {
            Some(&edit) => edit,
            None => {
                let edit = self.edits.len();
                self.edits.push(SketchEdit::AddPoint {
                    position: self.turn.apply(p),
                });
                self.points.insert(key, edit);
                edit
            }
        };
        SketchRef::Created { edit, index: 0 }
    }

    /// Makes `p` and `q` one point: the entities created at either share the point created at the first of them.
    /// Points both already created stay two, within the linear resolution of each other.
    ///
    /// Decision: Onshape's programs keep lines between points closer than the linear resolution, the remains of
    /// trims and of fillets of radius 0, which the kernel's sketch rejects as degenerate (`Sketch.Degenerate`, the
    /// second most frequent failure of the library). Onshape built those parts, so the line bounds nothing there.
    /// Rejected: keeping the line, which the kernel rightly refuses; and joining points of the program by distance
    /// in general, which would change sketches whose points lie apart on purpose.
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
                // A new point is created by the next edit.
                let edit = self.edits.len();
                self.point(p);
                self.points.insert(kq, edit);
            }
        }
    }

    /// The line from `start` to `end`. Empty for a line not longer than the linear resolution, which bounds nothing and is
    /// no entity of the kernel: its ends become one point, which the entities meeting there share.
    fn line(&mut self, start: (f64, f64), end: (f64, f64)) -> Option<EntityGeometry<SketchRef>> {
        if Vec2::new(start.0, start.1).coincides(Vec2::new(end.0, end.1), LINEAR_RESOLUTION) {
            self.merge(start, end);
            return None;
        }
        Some(EntityGeometry::Line(LineEntity {
            start: self.point(start),
            end: self.point(end),
        }))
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
    let planes: Vec<(f64, BasePlane)> = [BasePlane::Front, BasePlane::Right, BasePlane::Top]
        .into_iter()
        .map(|plane| (normal.dot(plane.normal()).abs(), plane))
        .collect();
    let nearest = largest_exact(
        planes.iter().map(|p| p.0),
        0.0,
        "the cosines to the base planes, of which the largest is the nearest; a tie changes nothing",
    );
    // No cosine lies above the largest: Greater does not occur, and those within the angular resolution of it are
    // equally near, of which the order of the rule takes the first.
    let plane = planes
        .iter()
        .find(|p| match compare_with_tolerance(p.0, nearest, ANGULAR_RESOLUTION) {
            Comparison::Less => false,
            Comparison::Within | Comparison::Greater => true,
        })
        .expect("one is nearest")
        .1;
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
/// and none of 500 parts changes otherwise. Rejected: keeping the program's direction and turning the sense of the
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
    fn program(statements: &str) -> String {
        format!("precondition{{}}\n{{\n{statements}\n}}")
    }

    /// The statements of a sketch `F0` on Top: the rectangle 20 × 10 from the origin of the lines `E0` (along x) to
    /// `E3`, and `more`.
    fn rectangle(more: &str) -> String {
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
    fn extrude(id: &str, entities: &str, depth: f64) -> String {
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

    fn translate(statements: &str) -> Result<Translation, TranslationError> {
        FeatureScriptTranslator.translate(&program(statements), Arc::new(NoBugs), &mut |_| {})
    }

    /// The volumes of the bodies of the last state of a translation, sorted.
    fn volumes(translation: &Translation) -> Vec<f64> {
        let state = translation.part.current();
        let mut volumes: Vec<f64> = state
            .bodies()
            .iter()
            .map(|&b| figures(state.world().body(b)).expect("measurable").volume)
            .collect();
        volumes.sort_by(f64::total_cmp);
        volumes
    }

    fn assert_volumes(translation: &Translation, expected: &[f64]) {
        let got = volumes(translation);
        assert_eq!(got.len(), expected.len(), "{got:?}");
        for (g, e) in got.iter().zip(expected) {
            assert!((g - e).abs() < 1e-6 * e, "{got:?} instead of {expected:?}");
        }
    }

    const ALL_REGIONS: &str = "qUnion([qSketchRegion(id + \"F0\", false)])";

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
        // Lines across the rectangle surround the cell between them, but close no chain at their ends: it stays.
        let grid = rectangle(&lines(&[
            ("E4", (5.0, 0.0), (5.0, 10.0)),
            ("E5", (15.0, 0.0), (15.0, 10.0)),
            ("E6", (0.0, 2.0), (20.0, 2.0)),
            ("E7", (0.0, 8.0), (20.0, 8.0)),
        ]));
        let kept = translate(&format!("{grid}\n{}", extrude("F1", outer, 1.0))).expect("ok");
        assert_volumes(&kept, &[200.0]);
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
    fn an_imprint_edge_of_an_entity_lying_on_the_one_the_region_keeps_names_nothing() {
        // E4 lies on the first half of E0; the region names E0 for that piece, so a query of E4 names nothing and a
        // query of E0 the rectangle.
        let on = rectangle("skLineSegment(sketch, \"E4\", {\"start\": v(0, 0) * mm, \"end\": v(10, 0) * mm});");
        let kept = translate(&format!("{on}\n{}", extrude("F1", &imprint("E0", 1.0), 2.0))).expect("ok");
        assert_volumes(&kept, &[400.0]);
        let both = union(&[imprint_face("E4", 1.0, ""), imprint_face("E0", 1.0, "")]);
        let with_other = translate(&format!("{on}\n{}", extrude("F1", &both, 2.0))).expect("ok");
        assert_volumes(&with_other, &[400.0]);
        // Alone, the query of E4 leaves the extrude without a region.
        let only = translate(&format!("{on}\n{}", extrude("F1", &imprint("E4", 1.0), 2.0)));
        assert!(matches!(only.err(), Some(TranslationError::Query(_))));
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
            .find(|f| f.volume < 500.0)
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
    fn extrude_query(kind: &str, entity: &str, entities: &[&str], start: &str) -> String {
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
    fn a_fillet_that_does_not_allow_the_edges_to_overflow_keeps_them_and_one_that_does_overflows_by_convexity() {
        let base = format!("{}\n{}", rectangle(""), extrude("F1", ALL_REGIONS, 5.0));
        let cap = extrude_query("CAP_EDGE", "EDGE", &["E0"], ", \"isStart\" : false");
        let kept = format!("{base}\n{}", fillet(std::slice::from_ref(&cap), 1.0, ""));
        let allowed = kept.replace("\"allowEdgeOverflow\" : false", "\"allowEdgeOverflow\" : true");
        let left = kept.replace(", \"allowEdgeOverflow\" : false", "");
        for (program, overflow) in [
            (kept, Overflow::KeepEdge),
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
    fn what_the_kernel_lacks_is_unsupported_and_a_broken_program_fails() {
        let chamfer = format!("{}\nchamfer(context, id + \"F1\", {{}});", rectangle(""));
        assert_eq!(
            translate(&chamfer).err(),
            Some(TranslationError::Unsupported("chamfer".to_string()))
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
        let next = format!(
            "{}\nextrude(context, id + \"F1\", {{\"entities\" : {ALL_REGIONS}, \"depth\" : 5 * mm, \
             \"endBound\" : BoundingType.UP_TO_NEXT}});",
            rectangle("")
        );
        assert!(matches!(translate(&next).err(), Some(TranslationError::Unsupported(_))));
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
}
