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
//! - An `IMPRINT` face, bounded by imprint edges of entities with a sense ±1: the region bounded by these entities on
//!   the side.
//! - The `SWEPT_FACE` of an extrude from an entity: the face `Side` of the extrude from the entity.
//! - The `CAP_FACE` of an extrude, `isStart`: the face `Start` or `End` whose regions are bounded by the entities.
//! - `COPY`, `MERGE`, `SPLIT` of a boolean, for a sketch plane: the face it derives from, which lies in the same
//!   plane.
//!
//! Decisions for the frame of a sketch: the kernel's rule for the frame of a sketch on a face is taken as Onshape's,
//! and the coordinates of the program are used as they are. Measured on the frames the library stores with its
//! sketches, the rules agree for 99.8 % of the sketches; the others lie on tilted planes, whose parts the comparison
//! with the reference shows as wrong. Rejected: reading the stored frames, because the library stores them by the
//! original names of the features, which the programs no longer carry, and matching sketches by coordinates is
//! ambiguous for 8 % of them.
//!
//! An operation, an option or a sketch entity the kernel does not have makes the program unsupported, not failed, and
//! so does a region Onshape closes with the edges of the face a sketch lies on, which the kernel's sketch does not
//! do; a query that does not resolve makes the translation fail.

use std::collections::BTreeMap;
use std::sync::Arc;

use pm_features::prelude::*;
use pm_features::{
    BasePlane, BugSink, EndCondition, ExtrudeExtent, ExtrudeFeature, Feature, FeatureError, FeatureFailure, Part,
    SketchFeature, SketchPlacement, State, ToolOperation,
};
use pm_naming::{Bound, Evidence, Name, NameBody, Reference, RegionSide, Token};
use pm_numerics::{Vec2, Vec3, atan2, sin_cos};
use pm_sketch::{
    ArcEntity, CircleEntity, EllipseEntity, EntityGeometry, LineEntity, PointEntity, Region, Sketch, SketchEdit,
    SketchRef, SketchSegment,
};

use crate::featurescript::{Call, Expr, read_program};

/// Why a program cannot be translated.
#[derive(Clone, Debug, PartialEq)]
pub enum TranslationError {
    /// An operation, an option or an entity the kernel does not have yet, e.g. `fillet` or `extrude endBound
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
    /// one; the translation stops at the first feature that fails, which the result carries.
    ///
    /// # Errors
    /// [`TranslationError`] for a program that is not supported, a query that does not resolve, or a program that
    /// cannot be read.
    ///
    /// # Cost
    /// One regeneration per feature, of that feature only.
    pub fn translate(&self, program: &str, sink: Arc<dyn BugSink>) -> Result<Translation, TranslationError> {
        let calls =
            read_program(program).map_err(|e| TranslationError::Syntax(format!("{} at {}", e.expected, e.offset)))?;
        let mut builder = Builder {
            part: Part::new(sink),
            features: BTreeMap::new(),
            sketches: BTreeMap::new(),
            open: None,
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
    placement: SketchPlacement,
    /// The edits that create its points and entities.
    edits: Vec<SketchEdit>,
    /// Per point of the program (by its bits) the edit that creates it, so that entities that meet share a point.
    points: BTreeMap<(u64, u64), usize>,
    /// Per entity of the program its id and the edit that creates it.
    entities: Vec<(String, usize)>,
}

/// The state of a translation.
struct Builder {
    part: Part,
    /// Per id of a feature of the program the name of the feature of the kernel.
    features: BTreeMap<String, Name>,
    /// Per id of a sketch of the program the names of its entities by their ids in the program.
    sketches: BTreeMap<String, BTreeMap<String, Name>>,
    open: Option<OpenSketch>,
}

/// The outcome of a call: done, or the failure of the feature it inserted.
type Step = Result<Result<(), FeatureFailure>, TranslationError>;

impl Builder {
    fn call(&mut self, call: Call) -> Step {
        let f = call.function.as_str();
        match f {
            "newSketch" => self.new_sketch(&call.args),
            "skSolve" => self.solve(),
            "skSetInitialGuess" => Ok(Ok(())),
            "skLineSegment" | "skArc" | "skCircle" | "skPoint" | "skEllipse" => self.entity(f, &call.args),
            "extrude" => self.extrude(&call.args),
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
        let placement = match base_plane(plane) {
            Some(base) => SketchPlacement::Base(base),
            None => SketchPlacement::OnFace(self.face(plane)?),
        };
        self.open = Some(OpenSketch {
            id: id.to_string(),
            placement,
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
            "skLineSegment" => {
                let (start, end) = (point("start")?, point("end")?);
                if start == end {
                    // A line without length bounds nothing and is no entity of the kernel.
                    return Ok(Ok(()));
                }
                EntityGeometry::Line(LineEntity {
                    start: sketch.point(start),
                    end: sketch.point(end),
                })
            }
            "skCircle" => EntityGeometry::Circle(CircleEntity {
                center: sketch.point(point("center")?),
                radius: length("radius")?,
            }),
            "skArc" => {
                let (start, through, end) = (point("start")?, point("mid")?, point("end")?);
                let (center, mid) = arc(start, through, end).ok_or_else(|| unsupported("a degenerate arc"))?;
                EntityGeometry::Arc(ArcEntity {
                    center: sketch.point(center),
                    start: sketch.point(start),
                    mid: sketch.mid_point(mid),
                    end: sketch.point(end),
                })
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
                | "offsetDistance"
                | "hasSecondDirection"
                | "secondDirectionDepth"
                | "secondDirectionOppositeDirection" => true,
                "endBound" | "secondDirectionBound" => {
                    matches!(value, Expr::Name(n) if n.ends_with(".BLIND") || n.ends_with(".SYMMETRIC"))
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
        let symmetric =
            flag("symmetric") || matches!(map.get("endBound"), Some(Expr::Name(n)) if n.ends_with(".SYMMETRIC"));
        // The direction of the program: along the normal of the sketch unless oppositeDirection; a negative depth
        // turns it.
        let flip = flag("oppositeDirection") != (depth < 0.0);
        let extent = if symmetric {
            ExtrudeExtent::Symmetric(depth.abs())
        } else if flag("hasSecondDirection") {
            let second = map
                .get("secondDirectionDepth")
                .and_then(Expr::number)
                .ok_or_else(|| syntax("the depth of the second direction"))?;
            // The second direction is opposite to the first unless secondDirectionOppositeDirection is false; a
            // negative depth turns it.
            let opposite = map.get("secondDirectionOppositeDirection") != Some(&Expr::Bool(false));
            if opposite == (second < 0.0) {
                return Err(unsupported("extrude second direction on the side of the first"));
            }
            ExtrudeExtent::TwoSides {
                first: EndCondition::Blind(depth.abs()),
                second: EndCondition::Blind(second.abs()),
            }
        } else {
            ExtrudeExtent::OneSide(EndCondition::Blind(depth.abs()))
        };
        let entities = map.get("entities").ok_or_else(|| syntax("the regions of an extrude"))?;
        let regions = self.regions(entities)?;
        let bodies = || -> Result<Vec<Reference>, TranslationError> {
            let state = self.state();
            state
                .bodies()
                .iter()
                .map(|&b| reference(state, state.world().body(b).name().clone()))
                .collect()
        };
        let operation = match map.get("operationType") {
            None => ToolOperation::NewBody,
            Some(Expr::Name(n)) => match n.rsplit('.').next() {
                Some("NEW") => ToolOperation::NewBody,
                Some("ADD") if self.state().bodies().is_empty() => ToolOperation::NewBody,
                Some("ADD") => ToolOperation::Add(bodies()?),
                Some("REMOVE") => ToolOperation::Remove(bodies()?),
                Some("INTERSECT") => ToolOperation::Intersect(bodies()?),
                _ => return Err(unsupported(&format!("extrude operationType {n}"))),
            },
            Some(other) => return Err(unsupported(&format!("extrude operationType {}", describe(other)))),
        };
        let name = self.part.new_feature_name(Token::Extrude);
        self.features.insert(id.to_string(), name.clone());
        let feature = ExtrudeFeature::new(name, regions, extent, flip, operation);
        let at = self.part.insert(Feature::Extrude(feature));
        Ok(self.part.regenerate(at))
    }

    /// The references to the regions an extrude takes: `qUnion([…])` of region queries.
    fn regions(&self, entities: &Expr) -> Result<Vec<Reference>, TranslationError> {
        let Expr::Call(f, args) = entities else {
            return Err(syntax("a union of regions"));
        };
        let [Expr::List(queries)] = args.as_slice() else {
            return Err(syntax("a union of regions"));
        };
        if f != "qUnion" {
            return Err(syntax("a union of regions"));
        }
        let mut names = Vec::new();
        for q in queries {
            names.extend(self.region_names(q)?);
        }
        names.sort();
        names.dedup();
        let state = self.state();
        names.into_iter().map(|n| reference(state, n)).collect()
    }

    /// The names of the regions a query selects.
    fn region_names(&self, query: &Expr) -> Result<Vec<Name>, TranslationError> {
        let Expr::Call(f, args) = query else {
            return Err(query_error("a region query", query));
        };
        match f.as_str() {
            "qSketchRegion" => {
                let (id, _) = args
                    .first()
                    .and_then(Expr::feature_id)
                    .ok_or_else(|| query_error("the sketch of qSketchRegion", query))?;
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
                let bounds = self.imprint_bounds(id, args.get(3), query)?;
                let regions = self.sketch_regions(id)?;
                let matching: Vec<&Region> = regions
                    .iter()
                    .filter(|r| {
                        bounds.iter().all(|(b, neighbours)| {
                            r.bounds.contains(b) && neighbours.iter().all(|n| r.bounds.iter().any(|x| x.entity == *n))
                        })
                    })
                    .collect();
                let unbounded = bounds
                    .iter()
                    .any(|(b, _)| !regions.iter().any(|r| r.bounds.iter().any(|x| x.entity == b.entity)));
                match matching.as_slice() {
                    [one] => Ok(vec![one.name.clone()]),
                    // Onshape closes the curves of a sketch on a face with the edges of the face; the regions of the
                    // kernel's sketch are bounded by its own entities only, so an entity that bounds none of them
                    // bounds such a region.
                    [] if unbounded => Err(unsupported("a region closed by the face of the sketch")),
                    [] => Err(query_error("a region bounded so", query)),
                    _ => Err(query_error("a single region bounded so", query)),
                }
            }
            _ => Err(TranslationError::Unsupported(format!(
                "region query {}",
                describe(query)
            ))),
        }
    }

    /// The regions of the sketch with the id `id` in the program, in the current state.
    /// The regions `qSketchRegion` leaves out with its filter of inner loops: those in a hole of another region, and
    /// those inside a closed curve (a circle or an ellipse) whose every edge lies between two regions, so that it lies
    /// inside the area of the sketch, also where lines divide the area inside it.
    ///
    /// Decision (only the regions in a hole of another region were left out): Onshape leaves out the regions inside
    /// such a curve whether or not another curve divides them; measured on the library, a circle inside a rectangle
    /// and halved by a line across both, a circle inside a triangle crossed by a line from a corner, and two
    /// concentric circles on the diameter of a rectangle each built without the whole disc, which the regions in a
    /// hole do not cover, because each half of the disc touches the outer contour of the region beside it. Rejected:
    /// leaving out every region the union of the others encloses, which would also leave out the lower half of the
    /// ring between the two concentric circles, which Onshape keeps. Not covered: closed chains of lines and arcs as
    /// such curves (a frame of two rectangles joined by two short lines, whose inner rectangle Onshape leaves out),
    /// which need the cycles among the ends of the entities.
    ///
    /// # Errors
    /// [`TranslationError::Query`] if `id` is no sketch.
    ///
    /// # Cost
    /// O(s²) comparisons for the s segments of the loops of all regions, and the tests of [`Region::lies_in_hole_of`]
    /// for every pair of regions; sketches of the library have at most a few hundred segments.
    fn inner_regions(&self, id: &str) -> Result<Vec<Name>, TranslationError> {
        let regions = self.sketch_regions(id)?;
        let name = self
            .features
            .get(id)
            .ok_or_else(|| TranslationError::Query(format!("no feature {id}")))?;
        let sketch = &self
            .state()
            .sketch(name)
            .ok_or_else(|| TranslationError::Query(format!("{id} is no sketch")))?
            .sketch;
        // The closed curves whose every edge, by its range, lies on the loops of two regions. A closed curve of the
        // sketch runs counterclockwise: the area inside lies on its left.
        let segments: Vec<&SketchSegment> = regions
            .iter()
            .flat_map(|r| r.loops.iter().flat_map(|l| &l.segments))
            .collect();
        let inner: Vec<&Name> = sketch
            .entities()
            .filter(|(_, e)| !e.construction)
            .filter(|(_, e)| matches!(e.geometry, EntityGeometry::Circle(_) | EntityGeometry::Ellipse(_)))
            .map(|(_, e)| &e.name)
            .filter(|&c| {
                let on = |s: &&&SketchSegment| s.entity == *c;
                segments.iter().filter(on).all(|s| {
                    let same = |o: &&&SketchSegment| on(o) && o.t0 == s.t0 && o.t1 == s.t1;
                    segments.iter().filter(same).count() == 2
                })
            })
            .collect();
        Ok(regions
            .iter()
            .filter(|r| {
                regions.iter().any(|other| r.lies_in_hole_of(other))
                    || r.bounds
                        .iter()
                        .any(|b| b.side == RegionSide::Left && inner.contains(&&b.entity))
            })
            .map(|r| r.name.clone())
            .collect())
    }

    fn sketch_regions(&self, id: &str) -> Result<&[Region], TranslationError> {
        let name = self
            .features
            .get(id)
            .ok_or_else(|| TranslationError::Query(format!("no feature {id}")))?;
        self.state()
            .sketch(name)
            .map(|entry| entry.regions.as_slice())
            .ok_or_else(|| TranslationError::Query(format!("{id} is no sketch")))
    }

    /// The bounds an imprint face query names: per imprint edge of an entity with a sense, the entity and the side
    /// (sense +1 runs along the entity with the face to its left), and the other entities of the sketch at whose
    /// intersections with it the edge ends, where the query names the piece of the entity by them. The region the
    /// query names is bounded by the entity on that side and by each of those other entities: at a vertex where two
    /// entities cross, each region around it lies at both.
    ///
    /// Decision: the side follows the sense in the direction of the entity on every plane. Measured on the library,
    /// that names a region for 98 % of these queries on every orientation of the plane; for the others the opposite
    /// side would, without a property of the program that tells them apart. They fail as queries instead of a second
    /// rule that guesses.
    fn imprint_bounds(
        &self,
        sketch: &str,
        data: Option<&Expr>,
        query: &Expr,
    ) -> Result<Vec<(Bound, Vec<Name>)>, TranslationError> {
        let entities = self
            .sketches
            .get(sketch)
            .ok_or_else(|| TranslationError::Query(format!("no sketch {sketch}")))?;
        let Some(Expr::List(items)) = data.and_then(|d| d.get("disambiguationData")) else {
            return Err(query_error("the edges of an imprint", query));
        };
        let mut bounds = Vec::new();
        for item in items {
            let Expr::Call(td, td_args) = item else {
                return Err(query_error("a topology disambiguation", query));
            };
            let [Expr::List(pairs)] = td_args.as_slice() else {
                return Err(query_error("a topology disambiguation", query));
            };
            if td != "TD" {
                return Err(query_error("a topology disambiguation", query));
            }
            for pair in pairs {
                let Expr::List(pair) = pair else {
                    return Err(query_error("an edge with its sense", query));
                };
                let [edge, sense] = pair.as_slice() else {
                    return Err(query_error("an edge with its sense", query));
                };
                let sense = sense
                    .number()
                    .ok_or_else(|| query_error("the sense of an edge", query))?;
                let entity = imprinted_entity(edge).ok_or_else(|| {
                    TranslationError::Unsupported(format!("imprint of model geometry {}", describe(edge)))
                })?;
                let lookup = |entity: &str| {
                    entities
                        .get(entity)
                        .cloned()
                        .ok_or_else(|| TranslationError::Query(format!("no entity {entity} in {sketch}")))
                };
                let bound = Bound {
                    entity: lookup(entity)?,
                    side: if sense > 0.0 {
                        RegionSide::Left
                    } else {
                        RegionSide::Right
                    },
                };
                let neighbours = crossing_entities(edge, entity)
                    .into_iter()
                    .map(lookup)
                    .collect::<Result<Vec<Name>, TranslationError>>()?;
                bounds.push((bound, neighbours));
            }
        }
        Ok(bounds)
    }

    /// The reference to the face a query names, as a sketch plane.
    fn face(&self, query: &Expr) -> Result<Reference, TranslationError> {
        let state = self.state();
        let name = self.face_name(query)?;
        reference(state, name)
    }

    /// The name of a face in the current state that a query of a face names, for a sketch plane: any piece of it
    /// lies in the same plane.
    fn face_name(&self, query: &Expr) -> Result<Name, TranslationError> {
        let Expr::Call(f, args) = query else {
            return Err(query_error("a face query", query));
        };
        if f != "makeQuery" {
            return Err(TranslationError::Unsupported(format!("face query {}", describe(query))));
        }
        let (id, op) = args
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
            return self.face_name(first);
        }
        if op != "opExtrude" {
            return Err(TranslationError::Unsupported(format!("face query {}", describe(query))));
        }
        let creator = self
            .features
            .get(id)
            .ok_or_else(|| TranslationError::Query(format!("no feature {id}")))?;
        let entities = self.disambiguation_entities(data, query)?;
        let roles: &[Token] = match (kind, data.and_then(|d| d.get("isStart"))) {
            (Some("SWEPT_FACE"), _) => &[Token::Side],
            (Some("CAP_FACE"), Some(Expr::Bool(true))) => &[Token::Start],
            (Some("CAP_FACE"), Some(Expr::Bool(false))) => &[Token::End],
            (Some("CAP_FACE"), _) => &[Token::Start, Token::End],
            _ => return Err(TranslationError::Unsupported(format!("face query {}", describe(query)))),
        };
        let state = self.state();
        let mut hits: Vec<Name> = Vec::new();
        for (_, face) in state.world().faces().iter() {
            let name = face.name();
            let stem = name.stem();
            let NameBody::Created {
                creator: c,
                role,
                sources,
            } = stem.body()
            else {
                continue;
            };
            if c != creator || !roles.contains(role) {
                continue;
            }
            let bounded: Vec<Name> = if *role == Token::Side {
                sources.clone()
            } else {
                sources.iter().flat_map(region_entities).collect()
            };
            if entities.iter().all(|e| bounded.contains(e)) {
                hits.push(name.clone());
            }
        }
        let mut stems: Vec<Name> = hits.iter().map(Name::stem).collect();
        stems.sort();
        stems.dedup();
        match (hits.first(), stems.len()) {
            (Some(first), 1) => Ok(first.clone()),
            (None, _) => Err(query_error("a face named so", query)),
            _ => Err(query_error("a single face named so", query)),
        }
    }

    /// The entities of the sketch an `OSD([sQuery(…), …])` names.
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
                let name = self
                    .sketches
                    .get(sketch)
                    .and_then(|e| e.get(entity))
                    .ok_or_else(|| TranslationError::Query(format!("no entity {entity} in {sketch}")))?;
                names.push(name.clone());
            }
        }
        Ok(names)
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
                    position: Vec3::new(p.0, p.1, 0.0),
                });
                self.points.insert(key, edit);
                edit
            }
        };
        SketchRef::Created { edit, index: 0 }
    }

    /// A new point that no other entity shares: the middle of an arc.
    fn mid_point(&mut self, p: (f64, f64)) -> SketchRef {
        let edit = self.edits.len();
        self.edits.push(SketchEdit::AddPoint {
            position: Vec3::new(p.0, p.1, 0.0),
        });
        SketchRef::Created { edit, index: 0 }
    }
}

/// The centre of the arc from `start` through `through` to `end`, and the middle of the arc between `start` and
/// `end` (the kernel's arc has its middle point halfway along it; the program's third point lies anywhere on it).
/// Empty for three points on a line.
fn arc(start: (f64, f64), through: (f64, f64), end: (f64, f64)) -> Option<((f64, f64), (f64, f64))> {
    let (a, b, c) = (
        Vec2::new(start.0, start.1),
        Vec2::new(through.0, through.1),
        Vec2::new(end.0, end.1),
    );
    let turn = (b - a).cross(c - b);
    if turn == 0.0 {
        return None;
    }
    // The circumcentre: equidistant from a, b and c.
    let (ab, ac) = (b - a, c - a);
    let d = 2.0 * ab.cross(ac);
    let (lb, lc) = (ab.dot(ab), ac.dot(ac));
    let center = a + Vec2::new(ac.y * lb - ab.y * lc, ab.x * lc - ac.x * lb) * (1.0 / d);
    let radius = (a - center).length();
    let angle = |p: Vec2| atan2(p.y - center.y, p.x - center.x);
    let (from, to) = (angle(a), angle(c));
    let tau = std::f64::consts::TAU;
    let sweep = if turn > 0.0 {
        (to - from).rem_euclid(tau)
    } else {
        -(from - to).rem_euclid(tau)
    };
    let (sin, cos) = sin_cos(from + sweep / 2.0);
    let mid = center + Vec2::new(cos, sin) * radius;
    Some(((center.x, center.y), (mid.x, mid.y)))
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

/// The other entities of the sketch at whose intersections with `entity` the imprint edge `edge` ends: the
/// `INTERSECT` vertices of its disambiguation that derive from two entities of the sketch. Vertices that derive from
/// geometry of the model give none.
fn crossing_entities<'e>(edge: &'e Expr, entity: &str) -> Vec<&'e str> {
    let Expr::Call(_, args) = edge else {
        return Vec::new();
    };
    let Some(Expr::List(items)) = args.get(3).and_then(|d| d.get("disambiguationData")) else {
        return Vec::new();
    };
    let mut others = Vec::new();
    for item in items {
        let Expr::Call(td, td_args) = item else {
            continue;
        };
        let [Expr::List(pairs)] = td_args.as_slice() else {
            continue;
        };
        if td != "TD" {
            continue;
        }
        for pair in pairs {
            let Expr::List(pair) = pair else {
                continue;
            };
            let Some(Expr::Call(f, vertex)) = pair.first() else {
                continue;
            };
            if f != "makeQuery" || kind_of(vertex) != Some("INTERSECT") {
                continue;
            }
            let Some(Expr::List(sources)) = vertex.get(3).and_then(|d| d.get("derivedFrom")) else {
                continue;
            };
            others.extend(
                sources
                    .iter()
                    .filter_map(sketch_entity)
                    .map(|(_, e)| e)
                    .filter(|&e| e != entity),
            );
        }
    }
    others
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
        format!(
            "qUnion([makeQuery(id + \"F0.imprint\", \"IMPRINT\", FACE, {{\"disambiguationData\" : [TD([[makeQuery(id + \
             \"F0.imprint\", \"IMPRINT\", EDGE, {{\"derivedFrom\" : sQuery(id + \"F0.wireOp\", EDGE, \"{entity}\")}}), \
             {sense:?}]])]}})])"
        )
    }

    fn translate(statements: &str) -> Result<Translation, TranslationError> {
        FeatureScriptTranslator.translate(&program(statements), Arc::new(NoBugs))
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

    #[test]
    fn an_imprint_face_is_the_region_on_the_side_of_its_entity() {
        let inside = translate(&format!(
            "{}\n{}",
            rectangle(""),
            extrude("F1", &imprint("E0", 1.0), 2.0)
        ))
        .expect("ok");
        assert_volumes(&inside, &[400.0]);
        // Right of E0, which runs along x, lies no region of the sketch.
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
        // An entity that bounds no region bounds one Onshape closes with the face of the sketch.
        let open = rectangle("skLineSegment(sketch, \"E4\", {\"start\": v(30, 0) * mm, \"end\": v(40, 0) * mm});");
        let closed_by_face = translate(&format!("{open}\n{}", extrude("F1", &imprint("E4", 1.0), 2.0)));
        assert_eq!(
            closed_by_face.err(),
            Some(TranslationError::Unsupported(
                "a region closed by the face of the sketch".to_string()
            ))
        );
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

    #[test]
    fn what_the_kernel_lacks_is_unsupported_and_a_broken_program_fails() {
        let fillet = format!("{}\nfillet(context, id + \"F1\", {{}});", rectangle(""));
        assert_eq!(
            translate(&fillet).err(),
            Some(TranslationError::Unsupported("fillet".to_string()))
        );
        let through = format!(
            "{}\nextrude(context, id + \"F1\", {{\"entities\" : {ALL_REGIONS}, \"depth\" : 5 * mm, \
             \"endBound\" : BoundingType.THROUGH_ALL}});",
            rectangle("")
        );
        assert!(matches!(
            translate(&through).err(),
            Some(TranslationError::Unsupported(_))
        ));
        let unsolved = rectangle("").replace("skSolve(sketch);", "");
        assert_eq!(
            translate(&unsolved).err(),
            Some(TranslationError::Syntax("a sketch without skSolve".to_string()))
        );
        let no_sketch = extrude("F1", "qUnion([qSketchRegion(id + \"F9\", false)])", 5.0);
        assert_eq!(
            translate(&no_sketch).err(),
            Some(TranslationError::Query("no feature F9".to_string()))
        );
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
