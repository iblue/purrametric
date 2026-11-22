//! The translation of CADFS's operations on bodies into the kernel's features: `mirror` and
//! `circularPattern` of parts (copies of bodies under a motion), `booleanBodies` and `deleteBodies`.
//!
//! The bodies of every operation come as a union of body queries ([`Builder::queried_bodies`]), also of the copies an
//! earlier mirror or pattern made (`COPY`, [`Builder::copy_query`]). Every key and every value that acts is known; any
//! other key or value is unsupported, with its own reason.

use std::cmp::Ordering;

use pm_features::{
    AngularSpacing, AxisChoice, BooleanFeature, BooleanSpec, CircularDirection, DeleteBodyFeature, Feature,
    FeatureError, FeatureFailure, MirrorFeature, ParameterError, PatternFeature, PatternLayout, PlaneChoice, Seed,
    ToolOperation,
};
use pm_naming::{Name, Reference, Token};
use pm_numerics::compare_exact;

use super::{Builder, PlaneObject, Step, TranslationError, describe, reference, result_kind, syntax, unsupported};
use crate::featurescript::Expr;

impl Builder<'_> {
    /// The mirror `mirror` of the program as the kernel's mirror of bodies, as CADFS's `mirror` defines
    /// its parameters:
    ///
    /// - `entities`: the bodies to mirror ([`Builder::body_references`]); `mirrorPlane`: a base plane, a planar face or
    ///   a construction plane ([`Builder::plane_object`]).
    /// - `operationType`: `NEW`, the default, every image a body of its own; `ADD`, `REMOVE` or `INTERSECT` the images
    ///   as the tools of that operation on the bodies of the part, as for an extrude ([`Builder::operation_on_bodies`]);
    ///   `ADD` and `REMOVE` take the mirrored bodies as tools too ([`Builder::insert_copies`]).
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for a parameter or a value the kernel does not have, e.g. the faces of
    /// `patternType` `FACE`, each with its own reason, and a plane that is no plane; [`TranslationError::Syntax`] for missing bodies or a missing plane; those of the queries.
    pub(super) fn mirror(&mut self, args: &[Expr]) -> Step {
        (self.started)(self.part.features().len());
        let (id, map) = feature_call(args, "mirror")?;
        let kind = result_kind(map, "mirror", true)?;
        supported_keys(map, "mirror", &|key, value| match key {
            "entities" | "mirrorPlane" | "operationType" => true,
            "patternType" => matches!(value, Expr::Name(n) if n == "MirrorType.PART"),
            _ => false,
        })?;
        let bodies = self.body_references(map, "entities", "mirror")?;
        let plane = match map.get("mirrorPlane").map(|p| single_query(p, "the plane of a mirror")) {
            Some(query) => match self.plane_object(query?)? {
                PlaneObject::Plane(plane) => plane,
                PlaneObject::Point(_) | PlaneObject::Line(_) => {
                    return Err(unsupported("a mirror plane that is no plane"));
                }
            },
            None => return Err(syntax("the plane of a mirror")),
        };
        let name = self.part.new_feature_name(Token::Mirror);
        self.features.insert(id.to_string(), name.clone());
        let mirror = |operation: ToolOperation| {
            let seed = Seed::Bodies {
                bodies: bodies.clone(),
                operation,
            };
            Feature::Mirror(MirrorFeature::new(name.clone(), plane.clone(), seed, false))
        };
        let seeds: Vec<Name> = bodies.iter().map(|b| b.name().clone()).collect();
        let operation = self.operation_on_bodies(kind, &mirror, &seeds)?;
        self.insert_copies(id, &mirror, operation, &bodies)
    }

    /// The circular pattern `circularPattern` of the program as the kernel's circular pattern of bodies, as CADFS's
    /// `circularPattern` defines its parameters:
    ///
    /// - `entities`: the bodies to pattern ([`Builder::body_references`]); `axis`: a line of a sketch, a straight or
    ///   circular edge or a face of revolution ([`Builder::axis_object`]), turned by `oppositeDirection`.
    /// - `instanceCount` instances, the seed among them; `angle` between neighbouring instances, or with `equalSpace`
    ///   the angle they are spread over ([`AngularSpacing`]). A negative angle turns the other way.
    /// - `operationType` as for a mirror ([`Builder::mirror`]), with the copies of all instances as the tools, and for
    ///   `ADD` and `REMOVE` the patterned bodies too.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for a parameter or a value the kernel does not have, e.g. the faces of
    /// `patternType` `FACE` or a centred pattern, each with its own reason, and an axis that is no line; [`TranslationError::Syntax`] for a missing or malformed number, axis or
    /// body; those of the queries.
    pub(super) fn circular_pattern(&mut self, args: &[Expr]) -> Step {
        (self.started)(self.part.features().len());
        let (id, map) = feature_call(args, "circular pattern")?;
        let kind = result_kind(map, "circularPattern", true)?;
        supported_keys(map, "circularPattern", &|key, value| match key {
            // How CADFS computes the transforms of the instances, which the count, the angle and the
            // axis determine.
            "entities"
            | "axis"
            | "angle"
            | "instanceCount"
            | "equalSpace"
            | "oppositeDirection"
            | "operationType"
            | "computeTransformsWithoutBuiltin" => true,
            "patternType" => matches!(value, Expr::Name(n) if n == "PatternType.PART"),
            "isCentered" | "fullFeaturePattern" => *value == Expr::Bool(false),
            _ => false,
        })?;
        let bodies = self.body_references(map, "entities", "circular pattern")?;
        let (axis, against) = match map
            .get("axis")
            .map(|a| single_query(a, "the axis of a circular pattern"))
        {
            Some(query) => self.axis_object(query?, "a circular pattern axis")?,
            None => return Err(syntax("the axis of a circular pattern")),
        };
        let angle = map
            .get("angle")
            .and_then(Expr::angle)
            .ok_or_else(|| syntax("the angle of a circular pattern"))?;
        let count = map
            .get("instanceCount")
            .and_then(Expr::count)
            .ok_or_else(|| syntax("the instance count of a circular pattern"))?;
        let flag = |key: &str| map.get(key) == Some(&Expr::Bool(true));
        // The sign of the angle is a datum of the program, not a measurement.
        let negative = compare_exact(
            angle,
            0.0,
            "an angle as the program gives it: its sign is a datum of the program",
        ) == Ordering::Less;
        let spacing = if flag("equalSpace") {
            AngularSpacing::Equal(angle.abs())
        } else {
            AngularSpacing::Instance(angle.abs())
        };
        let layout = PatternLayout::Circular {
            axis,
            flip: flag("oppositeDirection") ^ negative ^ against,
            first: CircularDirection {
                spacing,
                count,
                increment: 0.0,
            },
            second: None,
        };
        let name = self.part.new_feature_name(Token::CircularPattern);
        self.features.insert(id.to_string(), name.clone());
        let pattern = |operation: ToolOperation| {
            let seed = Seed::Bodies {
                bodies: bodies.clone(),
                operation,
            };
            Feature::Pattern(PatternFeature::new(
                name.clone(),
                layout.clone(),
                seed,
                Vec::new(),
                false,
            ))
        };
        let seeds: Vec<Name> = bodies.iter().map(|b| b.name().clone()).collect();
        let operation = self.operation_on_bodies(kind, &pattern, &seeds)?;
        self.insert_copies(id, &pattern, operation, &bodies)
    }

    /// Inserts and regenerates the mirror or pattern `copies` builds with `operation`, that of the program `id` of the
    /// bodies `seeds`, as CADFS builds it: its operation takes the seeds as tools together with their
    /// copies.
    ///
    /// - An `Add` has the seeds in its scope ([`Builder::operation_on_bodies`]). Where a copy touches no body of the
    ///   scope, the kernel's `Add` fails (`NoContact`), while CADFS's union leaves it a body of its
    ///   own, as it does with the tools of an extrude ([`Builder::separate`]): the copies are then new bodies, and a
    ///   further feature of `id` unites them with the scope; copies that touch nothing stay as they are. Where
    ///   nothing merges at all, the union is left out.
    /// - After a removal the seeds are subtracted from the bodies of its scope and are gone, by a subtraction that
    ///   does not keep its tools, a further feature of `id`; where they share no volume with any of them, they are
    ///   gone all the same, removed by a feature that deletes them.
    ///
    /// # Cost
    /// The regeneration of the copies; after a removal or a failed `Add` that of one more feature.
    fn insert_copies(
        &mut self,
        id: &str,
        copies: &dyn Fn(ToolOperation) -> Feature,
        operation: ToolOperation,
        seeds: &[Reference],
    ) -> Step {
        let before: Vec<Name> = self.solid_names();
        let at = self.part.insert(copies(operation.clone()));
        let spec = match (self.part.regenerate(at), operation) {
            (
                Err(FeatureFailure {
                    error: FeatureError::Parameter(ParameterError::NoContact(_)),
                    ..
                }),
                ToolOperation::Add(scope),
            ) => {
                self.part.replace(at, copies(ToolOperation::NewBody));
                if let Err(failure) = self.part.regenerate(at) {
                    return Ok(Err(failure));
                }
                let made: Vec<Reference> = self
                    .solid_names()
                    .into_iter()
                    .filter(|n| !before.contains(n))
                    .map(|n| reference(self.state(), n))
                    .collect::<Result<_, _>>()?;
                BooleanSpec::Unite(scope.into_iter().chain(made).collect())
            }
            (Err(failure), _) => return Ok(Err(failure)),
            (Ok(()), ToolOperation::Remove(targets)) => BooleanSpec::Subtract {
                targets,
                tools: seeds.to_vec(),
                keep_tools: false,
            },
            (Ok(()), _) => return Ok(Ok(())),
        };
        let name = self.part.new_feature_name(Token::Boolean);
        self.further.entry(id.to_string()).or_default().push(name.clone());
        let at = self.part.insert(Feature::Boolean(BooleanFeature::new(name, spec)));
        match self.part.regenerate(at) {
            Err(FeatureFailure {
                error: FeatureError::Parameter(ParameterError::NothingMerged(_)),
                ..
            }) => {
                self.part.remove(at);
                self.further.entry(id.to_string()).or_default().pop();
                Ok(Ok(()))
            }
            Err(FeatureFailure {
                error: FeatureError::Parameter(ParameterError::NothingRemoved),
                ..
            }) => {
                self.part.remove(at);
                self.further.entry(id.to_string()).or_default().pop();
                let name = self.part.new_feature_name(Token::DeleteBody);
                self.further.entry(id.to_string()).or_default().push(name.clone());
                let at = self
                    .part
                    .insert(Feature::DeleteBody(DeleteBodyFeature::new(name, seeds.to_vec())));
                Ok(self.part.regenerate(at))
            }
            other => Ok(other),
        }
    }

    /// The boolean `booleanBodies` of the program as the kernel's boolean feature, as CADFS's
    /// `booleanBodies` defines its parameters:
    ///
    /// - `operationType`: `UNION` the bodies `tools` united, `INTERSECTION` what lies in all of them, `SUBTRACTION` the
    ///   `tools` subtracted from every body of `targets`, the tools kept with `keepTools`.
    /// - `offset` only false, the default: no faces of the tools are offset first.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for a parameter or a value the kernel does not have, each with its own
    /// reason; [`TranslationError::Syntax`] for a missing operation or missing bodies; those of the queries.
    pub(super) fn boolean_bodies(&mut self, args: &[Expr]) -> Step {
        (self.started)(self.part.features().len());
        let (id, map) = feature_call(args, "boolean")?;
        supported_keys(map, "booleanBodies", &|key, value| match key {
            "operationType" | "tools" | "targets" | "keepTools" => true,
            "offset" => *value == Expr::Bool(false),
            _ => false,
        })?;
        let operation = match map.get("operationType") {
            Some(Expr::Name(n)) => n.rsplit('.').next().unwrap_or(n),
            _ => return Err(syntax("the operation of a boolean")),
        };
        let spec = match operation {
            "UNION" => BooleanSpec::Unite(self.body_references(map, "tools", "boolean")?),
            "INTERSECTION" => BooleanSpec::Intersect(self.body_references(map, "tools", "boolean")?),
            "SUBTRACTION" => BooleanSpec::Subtract {
                targets: self.body_references(map, "targets", "boolean")?,
                tools: self.body_references(map, "tools", "boolean")?,
                keep_tools: map.get("keepTools") == Some(&Expr::Bool(true)),
            },
            other => {
                return Err(TranslationError::Unsupported(format!(
                    "booleanBodies operationType {other}"
                )));
            }
        };
        let name = self.part.new_feature_name(Token::Boolean);
        self.features.insert(id.to_string(), name.clone());
        let at = self.part.insert(Feature::Boolean(BooleanFeature::new(name, spec)));
        Ok(self.part.regenerate(at))
    }

    /// The deletion `deleteBodies` of the program as the kernel's feature that removes bodies: the bodies its
    /// `entities` name.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for another parameter; [`TranslationError::Syntax`] for missing bodies; those
    /// of the queries, e.g. unsupported for a sketch or a plane among the entities.
    pub(super) fn delete_bodies(&mut self, args: &[Expr]) -> Step {
        (self.started)(self.part.features().len());
        let (id, map) = feature_call(args, "delete bodies")?;
        supported_keys(map, "deleteBodies", &|key, _| key == "entities")?;
        let bodies = self.body_references(map, "entities", "delete bodies")?;
        let name = self.part.new_feature_name(Token::DeleteBody);
        self.features.insert(id.to_string(), name.clone());
        let at = self
            .part
            .insert(Feature::DeleteBody(DeleteBodyFeature::new(name, bodies)));
        Ok(self.part.regenerate(at))
    }

    /// The axis the object `query` names, an axis of the program's circular pattern or rotation, and whether the
    /// program's direction of it runs against the kernel's ([`Builder::line_reversed`]): a line of a sketch or an edge
    /// gives its line, a face its axis or none ([`AxisChoice::On`]). `what` names the axis in an error.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for a plane or a point, which give no axis; those of the query.
    pub(super) fn axis_object(&self, query: &Expr, what: &str) -> Result<(AxisChoice, bool), TranslationError> {
        match self.plane_object(query)? {
            PlaneObject::Line(line) => {
                let against = self.line_reversed(&line)?;
                Ok((AxisChoice::On(line), against))
            }
            PlaneObject::Plane(PlaneChoice::On(face)) => Ok((AxisChoice::On(face), false)),
            PlaneObject::Plane(PlaneChoice::Base(_)) | PlaneObject::Point(_) => {
                Err(unsupported(&format!("{what} that is no line")))
            }
        }
    }

    /// The references to the bodies the union `qUnion([…])` under `key` of `map` names, each body once in the order
    /// in which the queries name them first ([`Builder::queried_bodies`]).
    ///
    /// # Errors
    /// [`TranslationError::Syntax`] for a missing union or one that names no body (`what` tells the feature); those of
    /// the queries.
    pub(super) fn body_references(
        &self,
        map: &Expr,
        key: &str,
        what: &str,
    ) -> Result<Vec<Reference>, TranslationError> {
        let queries = map
            .get(key)
            .and_then(union_queries)
            .ok_or_else(|| syntax(&format!("the bodies of a {what}")))?;
        let mut names: Vec<Name> = Vec::new();
        for query in queries {
            for name in self.queried_bodies(query)? {
                if !names.contains(&name) {
                    names.push(name);
                }
            }
        }
        if names.is_empty() {
            return Err(syntax(&format!("the bodies of a {what}")));
        }
        names.into_iter().map(|n| reference(self.state(), n)).collect()
    }
}

/// The id of the feature of a call `f(context, id + "F0", {…})` and the map of its parameters.
///
/// # Errors
/// [`TranslationError::Syntax`] for a call of another shape (`what` tells the feature).
pub(super) fn feature_call<'a>(args: &'a [Expr], what: &str) -> Result<(&'a str, &'a Expr), TranslationError> {
    let (id, _) = args
        .get(1)
        .and_then(Expr::feature_id)
        .ok_or_else(|| syntax(&format!("the id of a {what}")))?;
    match args.get(2) {
        Some(map @ Expr::Map(_)) => Ok((id, map)),
        _ => Err(syntax(&format!("the parameters of a {what}"))),
    }
}

/// Checks that `supported` accepts every key with its value of `map`, the parameters of the function `function`.
///
/// # Errors
/// [`TranslationError::Unsupported`] for the first key it refuses, named with the function, the key and the value.
pub(super) fn supported_keys(
    map: &Expr,
    function: &str,
    supported: &dyn Fn(&str, &Expr) -> bool,
) -> Result<(), TranslationError> {
    let Expr::Map(entries) = map else {
        return Ok(());
    };
    match entries.iter().find(|(key, value)| !supported(key, value)) {
        Some((key, value)) => Err(TranslationError::Unsupported(format!(
            "{function} {key} {}",
            describe(value)
        ))),
        None => Ok(()),
    }
}

/// The queries of `qUnion([…])`; empty for anything else.
pub(super) fn union_queries(union: &Expr) -> Option<&[Expr]> {
    match union {
        Expr::Call(f, args) if f == "qUnion" => match args.as_slice() {
            [Expr::List(list)] => Some(list),
            _ => None,
        },
        _ => None,
    }
}

/// The single query of `qUnion([q])`.
///
/// # Errors
/// [`TranslationError::Syntax`] for anything else, `what` telling what it should have been; unsupported for a union of
/// several queries.
pub(super) fn single_query<'e>(union: &'e Expr, what: &str) -> Result<&'e Expr, TranslationError> {
    match union_queries(union) {
        Some([one]) => Ok(one),
        Some([]) | None => Err(syntax(what)),
        Some(_) => Err(unsupported(&format!("{what} of several entities"))),
    }
}

#[cfg(test)]
pub(super) mod tests {
    use std::f64::consts::PI;

    use pm_features::CopyOf;
    use pm_naming::FIRST_NUMBER;
    use pm_numerics::{Box3, Transform};

    use super::super::tests::{ALL_REGIONS, assert_volumes, extrude, extrude_query, rectangle, translate};
    use pm_analysis::prelude::*;

    use super::super::{Translation, TranslationError};
    use super::*;

    /// The box 20 × 10 × 5 of the rectangle of the sketch `F0` on Top, extruded by `F1` up from Top.
    pub(in crate::translator) fn block() -> String {
        format!("{}\n{}", rectangle(""), extrude("F1", ALL_REGIONS, 5.0))
    }

    /// The query of the body of [`block`].
    pub(in crate::translator) fn block_body() -> String {
        extrude_query("SWEPT_BODY", "BODY", &["E0", "E1", "E2", "E3"], "")
    }

    /// The query of the copy `instance` the mirror or pattern `feature` made of what `of` names, of the kind `kind`.
    pub(in crate::translator) fn copy(of: &str, feature: &str, kind: &str, instance: &str) -> String {
        format!(
            "makeQuery(id + \"{feature}.opPattern\", \"COPY\", {kind}, {{\"derivedFrom\" : {of}, \"instanceName\" : \
             \"{instance}\"}})"
        )
    }

    /// The mirror `F2` of the body of [`block`] in Top, with the parameters `more`.
    fn mirrored(more: &str) -> String {
        format!(
            "{}\nmirror(context, id + \"F2\", {{\"entities\" : qUnion([{}]), \"mirrorPlane\" : \
             qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)]){more}}});",
            block(),
            block_body()
        )
    }

    /// The boxes of the bodies of the last state, by volume.
    pub(in crate::translator) fn boxes(translation: &Translation) -> Vec<Box3> {
        let state = translation.part.current();
        state
            .bodies()
            .iter()
            .map(|&b| state.world().body(b).bounding_box(&Transform::IDENTITY))
            .collect()
    }

    /// The translation of `statements`, which succeeds.
    pub(in crate::translator) fn built(statements: &str) -> Translation {
        let translation = translate(statements).expect("translated");
        assert!(
            translation.result.is_ok(),
            "{:?}",
            translation.result.as_ref().err().map(|f| &f.error)
        );
        translation
    }

    #[test]
    fn a_mirror_makes_an_image_of_every_body_as_a_body_of_its_own() {
        let translation = built(&mirrored(""));
        assert_volumes(&translation, &[1000.0, 1000.0]);
        // The image of the box above Top lies below it.
        let below = boxes(&translation).iter().filter(|b| b.max.z < 1e-9).count();
        assert_eq!(below, 1);
    }

    #[test]
    fn an_edge_of_an_image_is_named_by_the_query_of_its_original_seen_through_the_copy() {
        // The top edge along E0 of the image, rounded by 1: the image loses (1 − π/4)·1 over its length 20.
        let edge = copy(
            &extrude_query("CAP_EDGE", "EDGE", &["E0"], ", \"isStart\" : false"),
            "F2",
            "EDGE",
            "1",
        );
        let translation = built(&format!(
            "{}\nfillet(context, id + \"F3\", {{\"entities\" : qUnion([{edge}]), \"radius\" : 1 * mm}});",
            mirrored("")
        ));
        let rounded = 1000.0 - 20.0 * (1.0 - PI / 4.0);
        assert_volumes(&translation, &[rounded, 1000.0]);
        let state = translation.part.current();
        let image = state
            .bodies()
            .iter()
            .map(|&b| state.world().body(b))
            .find(|b| b.bounding_box(&Transform::IDENTITY).max.z < 1e-9)
            .expect("the image below Top");
        let volume = crate::runner::figures(image).expect("measurable").volume;
        assert!((volume - rounded).abs() < 1e-6, "{volume}");
    }

    #[test]
    fn a_face_of_an_image_is_named_by_the_query_of_its_original_seen_through_the_copy() {
        // A disc of radius 2 on the cap of the image that is the copy of the top of the box, extruded by 5 away from
        // it: below the image, from z = −5 down to z = −10.
        let cap = copy(
            &extrude_query("CAP_FACE", "FACE", &["E0"], ", \"isStart\" : false"),
            "F2",
            "FACE",
            "1",
        );
        let translation = built(&format!(
            "{}\nvar sketch = newSketch(context, id + \"F3\", {{\"sketchPlane\" : qUnion([{cap}])}});\n\
             skCircle(sketch, \"E4\", {{\"center\": v(10, 5) * mm, \"radius\": 2 * mm}});\nskSolve(sketch);\n\
             extrude(context, id + \"F4\", {{\"entities\" : qUnion([qSketchRegion(id + \"F3\", false)]), \
             \"depth\" : 5 * mm}});",
            mirrored("")
        ));
        let disc = boxes(&translation)
            .into_iter()
            .find(|b| (b.max.x - b.min.x - 4.0).abs() < 1e-6)
            .expect("the disc");
        assert!(
            (disc.max.z + 5.0).abs() < 1e-6 && (disc.min.z + 10.0).abs() < 1e-6,
            "{disc:?}"
        );
    }

    #[test]
    fn a_mirror_that_adds_its_images_unites_them_with_the_bodies_they_touch() {
        // The image of the box in Top touches it in its bottom face: one body of twice its volume.
        let translation = built(&mirrored(", \"operationType\" : NewBodyOperationType.ADD"));
        assert_volumes(&translation, &[2000.0]);
    }

    /// The rectangle `E0`…`E3` of [`rectangle`] from x = `from` to x = `to` (y from 0 to 10) in the sketch `sketch` on
    /// Top, extruded up by 5 as a new body by the extrude `extrude`; with the query of that body.
    fn slab(sketch: &str, extrude_id: &str, from: f64, to: f64) -> (String, String) {
        let statements = format!(
            "{}\n{}",
            rectangle("")
                .replace("F0", sketch)
                .replace("v(20, ", &format!("v({to:?}, "))
                .replace("v(0, ", &format!("v({from:?}, ")),
            extrude(
                extrude_id,
                &format!("qUnion([qSketchRegion(id + \"{sketch}\", false)])"),
                5.0
            )
        );
        let set: Vec<String> = ["E0", "E1", "E2", "E3"]
            .iter()
            .map(|e| format!("sQuery(id + \"{sketch}.wireOp\", EDGE, \"{e}\")"))
            .collect();
        let body = format!(
            "makeQuery(id + \"{extrude_id}.opExtrude\", \"SWEPT_BODY\", BODY, {{\"disambiguationData\" : [OSD([{}])]}})",
            set.join(", ")
        );
        (statements, body)
    }

    /// The mirror `F9` of the body `body` in Right (x = 0), adding its image.
    fn mirror_adding(body: &str) -> String {
        mirror_with("ADD", body)
    }

    /// The mirror `F9` of the body `body` in Right (x = 0) with the operation `operation`.
    fn mirror_with(operation: &str, body: &str) -> String {
        format!(
            "mirror(context, id + \"F9\", {{\"operationType\" : NewBodyOperationType.{operation}, \"entities\" : \
             qUnion([{body}]), \"mirrorPlane\" : qUnion([qCreatedBy(makeId(\"Right.planeOp\"), FACE)])}});"
        )
    }

    #[test]
    fn a_mirror_that_removes_subtracts_its_seeds_with_their_images_and_they_are_gone() {
        // The slab A from x = −20 to 20 (2000) and the slab B from 15 to 25 (500), which reaches 5 into A; its image
        // lies from −25 to −15. Both cut 5 · 10 · 5 = 250 out of A, and B is gone.
        let (a, _) = slab("F0", "F1", -20.0, 20.0);
        let (b, b_body) = slab("F2", "F3", 15.0, 25.0);
        let translation = built(&format!("{a}\n{b}\n{}", mirror_with("REMOVE", &b_body)));
        assert_volumes(&translation, &[1500.0]);
        // B from 12 to 22 lies apart from A from −20 to 10: only its image from −22 to −12 cuts A, by 8 · 10 · 5 = 400,
        // and B is gone all the same.
        let (a, _) = slab("F0", "F1", -20.0, 10.0);
        let (b, b_body) = slab("F2", "F3", 12.0, 22.0);
        let translation = built(&format!("{a}\n{b}\n{}", mirror_with("REMOVE", &b_body)));
        assert_volumes(&translation, &[1100.0]);
    }

    #[test]
    fn a_mirror_that_adds_unites_its_seeds_as_tools_with_the_bodies_they_touch() {
        // The slab A from x = −10 to 10 (volume 1000), beside it the slab B from 10 to 20 (500) as a body of its own.
        // The image of B in Right lies from −20 to −10 and touches A: A, B and the image are one body.
        let (a, _) = slab("F0", "F1", -10.0, 10.0);
        let (b, b_body) = slab("F2", "F3", 10.0, 20.0);
        let translation = built(&format!("{a}\n{b}\n{}", mirror_adding(&b_body)));
        assert_volumes(&translation, &[2000.0]);
    }

    #[test]
    fn an_image_of_an_added_mirror_that_touches_nothing_stays_a_body_of_its_own() {
        // The slab A from x = 0 to 20 (1000) and the slab B from 30 to 40 (500), both mirrored in Right: the image of
        // A touches A, and they are one body; B and its image from −40 to −30 touch nothing and stay bodies of their
        // own, as the tools of an extrude that touch nothing do.
        let (a, a_body) = slab("F0", "F1", 0.0, 20.0);
        let (b, b_body) = slab("F2", "F3", 30.0, 40.0);
        let translation = built(&format!("{a}\n{b}\n{}", mirror_adding(&format!("{a_body}, {b_body}"))));
        assert_volumes(&translation, &[500.0, 500.0, 2000.0]);
        // Only B mirrored: its image touches nothing, and nothing merges.
        let translation = built(&format!("{a}\n{b}\n{}", mirror_adding(&b_body)));
        assert_volumes(&translation, &[500.0, 500.0, 1000.0]);
    }

    #[test]
    fn a_body_a_seed_of_an_added_mirror_touches_joins_it_and_one_only_that_body_touches_stays() {
        // The slab A from x = 0 to 20 (1000), its image in Right from −20 to 0; the slab O from 20 to 30 (500) touches
        // only A, the slab P from 30 to 40 (500) only O. A is a tool of the union with its image, so O joins them; P
        // touches no tool and stays a body of its own.
        let (a, a_body) = slab("F0", "F1", 0.0, 20.0);
        let (o, _) = slab("F2", "F3", 20.0, 30.0);
        let (p, _) = slab("F4", "F5", 30.0, 40.0);
        let translation = built(&format!("{a}\n{o}\n{p}\n{}", mirror_adding(&a_body)));
        assert_volumes(&translation, &[500.0, 2500.0]);
    }

    /// [`block`], a circle `E4` of radius 1 about its centre in a sketch `F2` on Top, and the pattern `F3` of the box
    /// about the axis of the circle with the parameters `numbers`.
    fn turned(numbers: &str) -> String {
        format!(
            "{}\nvar sketch = newSketch(context, id + \"F2\", \
             {{\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])}});\n\
             skCircle(sketch, \"E4\", {{\"center\": v(10, 5) * mm, \"radius\": 1 * mm}});\nskSolve(sketch);\n\
             circularPattern(context, id + \"F3\", {{\"entities\" : qUnion([{}]), \"axis\" : \
             qUnion([sQuery(id + \"F2.wireOp\", EDGE, \"E4\")]), {numbers}}});",
            block(),
            block_body()
        )
    }

    /// The centres of the boxes of the bodies of the last state, sorted.
    pub(in crate::translator) fn centres(translation: &Translation) -> Vec<(i64, i64, i64)> {
        // In units of a thousandth of a millimetre, so that equal centres compare equal.
        let rounded = |v: f64| (v * 1000.0).round() as i64;
        let mut centres: Vec<(i64, i64, i64)> = boxes(translation)
            .iter()
            .map(|b| {
                let c = b.center();
                (rounded(c.x), rounded(c.y), rounded(c.z))
            })
            .collect();
        centres.sort_unstable();
        centres
    }

    #[test]
    fn a_circular_pattern_copies_the_bodies_about_its_axis() {
        // Four boxes turned by a quarter turn each about their centre: two lie along x, two along y.
        let translation = built(&turned("\"angle\" : 90 * degree, \"instanceCount\" : 4"));
        assert_volumes(&translation, &[1000.0; 4]);
        let along_y = boxes(&translation)
            .iter()
            .filter(|b| (b.max.y - b.min.y - 20.0).abs() < 1e-6)
            .count();
        assert_eq!(along_y, 2);
        // With equal spacing the angle is the whole turn the instances divide.
        let equal = built(&turned(
            "\"angle\" : 360 * degree, \"instanceCount\" : 4, \"equalSpace\" : true",
        ));
        assert_eq!(centres(&equal), centres(&translation));
        // How CADFS computes the transforms changes none of them.
        let computed = built(&turned(
            "\"angle\" : 90 * degree, \"instanceCount\" : 4, \"computeTransformsWithoutBuiltin\" : true",
        ));
        assert_eq!(centres(&computed), centres(&translation));
    }

    #[test]
    fn the_copy_k_of_a_pattern_is_the_instance_after_k_others() {
        // The copy 1 of the program is the first instance after the seed, the kernel's (2, 1).
        let translation = built(&format!(
            "{}\ndeleteBodies(context, id + \"F4\", {{\"entities\" : qUnion([{}])}});",
            turned("\"angle\" : 90 * degree, \"instanceCount\" : 4"),
            copy(&block_body(), "F3", "BODY", "1")
        ));
        let state = translation.part.current();
        let names: Vec<Name> = state
            .bodies()
            .iter()
            .map(|&b| state.world().body(b).name().clone())
            .collect();
        assert_eq!(names.len(), 3);
        let pattern = Name::numbered(None, Token::CircularPattern, FIRST_NUMBER);
        let seed = names
            .iter()
            .find(|n| CopyOf::of_name(n).is_none())
            .expect("the seed")
            .clone();
        let copy_at = |first| {
            CopyOf {
                owner: pattern.clone(),
                instance: Some(PatternFeature::instance_name(&pattern, (first, 1))),
            }
            .copied(&seed)
        };
        assert!(!names.contains(&copy_at(2)), "{names:?}");
        assert!(names.contains(&copy_at(3)) && names.contains(&copy_at(4)), "{names:?}");
    }

    #[test]
    fn a_pattern_adds_or_removes_its_copies_as_tools() {
        // The box and its copy turned by a quarter turn about its centre overlap in a square 10 × 10 × 5: added, one
        // body of 1500. Removed, the box is a tool as its copy is, and no body is left to remove them from.
        let numbers = "\"angle\" : 90 * degree, \"instanceCount\" : 2";
        let add = built(&turned(&format!(
            "{numbers}, \"operationType\" : NewBodyOperationType.ADD"
        )));
        assert_volumes(&add, &[1500.0]);
        let remove = translate(&turned(&format!(
            "{numbers}, \"operationType\" : NewBodyOperationType.REMOVE"
        )))
        .expect("translated");
        assert!(
            matches!(
                remove.result,
                Err(FeatureFailure {
                    error: FeatureError::Parameter(ParameterError::EmptyScope),
                    ..
                })
            ),
            "{:?}",
            remove.result.err().map(|f| f.error)
        );
    }

    #[test]
    fn a_boolean_unites_subtracts_or_intersects_bodies_and_their_copies() {
        // The box and its copy turned by a quarter turn about its centre overlap in a square 10 × 10 × 5.
        let pattern = turned("\"angle\" : 90 * degree, \"instanceCount\" : 2");
        let other = copy(&block_body(), "F3", "BODY", "1");
        let boolean = |parameters: String| {
            built(&format!(
                "{pattern}\nbooleanBodies(context, id + \"F4\", {{{parameters}}});"
            ))
        };
        let unite = boolean(format!(
            "\"operationType\" : BooleanOperationType.UNION, \"tools\" : qUnion([{}, {other}])",
            block_body()
        ));
        assert_volumes(&unite, &[1500.0]);
        let intersect = boolean(format!(
            "\"operationType\" : BooleanOperationType.INTERSECTION, \"tools\" : qUnion([{}, {other}])",
            block_body()
        ));
        assert_volumes(&intersect, &[500.0]);
        // The copy across the middle of the box leaves its two ends, 5 × 10 × 5 each.
        for (keep, expected) in [(false, vec![250.0, 250.0]), (true, vec![250.0, 250.0, 1000.0])] {
            let subtract = boolean(format!(
                "\"operationType\" : BooleanOperationType.SUBTRACTION, \"targets\" : qUnion([{}]), \"tools\" : \
                 qUnion([{other}]), \"keepTools\" : {keep}",
                block_body()
            ));
            assert_volumes(&subtract, &expected);
        }
    }

    #[test]
    fn a_pattern_of_faces_or_a_centred_pattern_is_unsupported() {
        for (more, reason) in [
            (
                ", \"patternType\" : PatternType.FACE",
                "circularPattern patternType PatternType.FACE",
            ),
            (", \"isCentered\" : true", "circularPattern isCentered true"),
        ] {
            let result = translate(&turned(&format!(
                "\"angle\" : 90 * degree, \"instanceCount\" : 2{more}"
            )));
            assert_eq!(result.err(), Some(TranslationError::Unsupported(reason.to_string())));
        }
    }
}
