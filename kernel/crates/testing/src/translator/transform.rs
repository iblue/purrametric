//! The translation of CADFS's `transform` into the kernel's transform feature: bodies moved by a
//! translation, a rotation or a uniform scaling, in place or as copies (`makeCopy`). The copies are named as those of a mirror, so that a
//! later `COPY` query of the transform names them ([`Builder::copy_query`]); a moved body keeps its names.
//!
//! Every key and every value that acts is known; any other key or value is unsupported with its own reason.

use std::cmp::Ordering;

use pm_features::{AxisChoice, Feature, Motion, PointChoice, TransformFeature};
use pm_naming::Token;
use pm_numerics::{Vec3, compare_exact};

use super::bodies::{feature_call, single_query, supported_keys, union_queries};
use super::{Builder, PlaneObject, Step, TranslationError, describe, reference, sketch_entity, syntax, unsupported};
use crate::featurescript::Expr;

impl Builder<'_> {
    /// The transform `transform` of the program as the kernel's transform, as CADFS's `transform`
    /// defines its parameters:
    ///
    /// - `entities`: the bodies to move ([`Builder::body_references`]); `makeCopy`: copies instead of moving them.
    /// - `transformType`:
    ///   - `TRANSLATION_3D`: by the vector (`dx`, `dy`, `dz`) ([`Motion::Translate`]).
    ///   - `TRANSLATION_DISTANCE`: along `transformDirection` by `distance`, against it with `oppositeDirection`
    ///     ([`Motion::Along`]); a negative distance goes the other way.
    ///   - `TRANSLATION_ENTITY`: from the start to the end of the line of a sketch `transformLine`, or from its first
    ///     point to its second, the other way with `oppositeDirectionEntity` ([`Motion::Between`]).
    ///   - `ROTATION`: about `transformAxis` by `angle`, the other way with `oppositeDirection` ([`Motion::Rotate`]).
    ///   - `SCALE_UNIFORMLY`: every length times `scale` about the point `scalePoint` ([`Motion::Scale`]).
    ///   - `COPY`: a copy in place, the translation by zero, always copied.
    ///
    /// An axis is an object as for a circular pattern ([`Builder::axis_object`]): a line of a sketch or an edge gives
    /// its line in the program's direction, a face its axis. A direction is also a plane or a planar face, which gives
    /// its normal ([`Builder::transform_axis`]).
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for another type and for a key the type does not take, each with its own
    /// reason, and for a point of a scaling that is no point; [`TranslationError::Syntax`] for a missing or malformed number, direction, axis,
    /// line or body; those of the queries.
    pub(super) fn transform(&mut self, args: &[Expr]) -> Step {
        (self.started)(self.part.features().len());
        let (id, map) = feature_call(args, "transform")?;
        let kind = match map.get("transformType") {
            Some(Expr::Name(n)) => n.rsplit('.').next().unwrap_or(n),
            _ => return Err(syntax("the type of a transform")),
        };
        let keys: &[&str] = match kind {
            "TRANSLATION_3D" => &["dx", "dy", "dz"],
            "TRANSLATION_DISTANCE" => &["transformDirection", "distance", "oppositeDirection"],
            "TRANSLATION_ENTITY" => &["transformLine", "oppositeDirectionEntity"],
            "ROTATION" => &["transformAxis", "angle", "oppositeDirection"],
            "SCALE_UNIFORMLY" => &["scale", "scalePoint"],
            "COPY" => &[],
            other => {
                return Err(TranslationError::Unsupported(format!(
                    "transform transformType {other}"
                )));
            }
        };
        supported_keys(map, "transform", &|key, _| {
            matches!(key, "entities" | "transformType" | "makeCopy") || keys.contains(&key)
        })?;
        let bodies = self.body_references(map, "entities", "transform")?;
        let flag = |key: &str| map.get(key) == Some(&Expr::Bool(true));
        let length = |key: &str| {
            map.get(key)
                .and_then(Expr::number)
                .ok_or_else(|| syntax(&format!("the {key} of a transform")))
        };
        let motion = match kind {
            "TRANSLATION_3D" => Motion::Translate(Vec3::new(length("dx")?, length("dy")?, length("dz")?)),
            "TRANSLATION_DISTANCE" => {
                let (direction, against) = self.transform_axis(map, "transformDirection", false)?;
                let distance = length("distance")?;
                Motion::Along {
                    direction,
                    distance: distance.abs(),
                    flip: flag("oppositeDirection") ^ against ^ negative(distance),
                }
            }
            "TRANSLATION_ENTITY" => {
                let (from, to) = self.transform_line(map)?;
                if flag("oppositeDirectionEntity") {
                    Motion::Between { from: to, to: from }
                } else {
                    Motion::Between { from, to }
                }
            }
            "ROTATION" => {
                let (axis, against) = self.transform_axis(map, "transformAxis", true)?;
                let angle = map
                    .get("angle")
                    .and_then(Expr::angle)
                    .ok_or_else(|| syntax("the angle of a transform"))?;
                Motion::Rotate {
                    axis,
                    angle,
                    flip: flag("oppositeDirection") ^ against,
                }
            }
            "SCALE_UNIFORMLY" => {
                let factor = map
                    .get("scale")
                    .and_then(Expr::number)
                    .ok_or_else(|| syntax("the scale of a transform"))?;
                let union = map.get("scalePoint").ok_or_else(|| syntax("the point of a scaling"))?;
                let query = single_query(union, "the point of a scaling")?;
                let centre = match self.plane_object(query)? {
                    PlaneObject::Point(point) => point,
                    PlaneObject::Plane(_) | PlaneObject::Line(_) => {
                        return Err(unsupported("a transform scalePoint that is no point"));
                    }
                };
                Motion::Scale { centre, factor }
            }
            _ => Motion::Translate(Vec3::ZERO),
        };
        let copy = kind == "COPY" || flag("makeCopy");
        let name = self.part.new_feature_name(Token::Transform);
        self.features.insert(id.to_string(), name.clone());
        let at = self
            .part
            .insert(Feature::Transform(TransformFeature::new(name, bodies, motion, copy)));
        Ok(self.part.regenerate(at))
    }

    /// The object under `key` of `map`, the one object of a union, as a direction (`axis` false) or an axis, and
    /// whether the program's direction runs against the kernel's: an axis as for a circular pattern
    /// ([`Builder::axis_object`]); a direction also from a construction plane or a planar face (its normal), and from a
    /// base plane, its normal as a base axis, against it for Front ([`pm_features::BasePlane::normal_axis`]).
    ///
    /// # Errors
    /// [`TranslationError::Syntax`] for a missing union; [`TranslationError::Unsupported`] for several objects, a point,
    /// and a plane as an axis; those of the query.
    fn transform_axis(&self, map: &Expr, key: &str, axis: bool) -> Result<(AxisChoice, bool), TranslationError> {
        let what = if axis {
            "the axis of a transform"
        } else {
            "the direction of a transform"
        };
        let union = map.get(key).ok_or_else(|| syntax(what))?;
        let query = single_query(union, what)?;
        if axis {
            return self.axis_object(query, "a transform axis");
        }
        match self.plane_object(query)? {
            PlaneObject::Plane(plane) => Ok(plane.normal_choice()),
            PlaneObject::Line(_) => self.axis_object(query, "a transform direction"),
            PlaneObject::Point(_) => Err(unsupported("a transform direction that is a point")),
        }
    }

    /// The two points of the `transformLine` of `map`: the start and the end of one line of a sketch, or two points
    /// (vertices, points of sketches, the world origin) in their order.
    ///
    /// # Errors
    /// [`TranslationError::Syntax`] for a missing union or a line no sketch has; [`TranslationError::Unsupported`] for
    /// an edge of the model, an object that is no point among two, or another number of objects; those of the queries.
    fn transform_line(&self, map: &Expr) -> Result<(PointChoice, PointChoice), TranslationError> {
        let queries = map
            .get("transformLine")
            .and_then(union_queries)
            .ok_or_else(|| syntax("the line of a transform"))?;
        match queries {
            [line] => {
                let Some((sketch, entity)) = sketch_entity(line) else {
                    return Err(TranslationError::Unsupported(format!(
                        "transform transformLine {}",
                        describe(line)
                    )));
                };
                let point = |end: &str| -> Result<PointChoice, TranslationError> {
                    let name = self
                        .sketch_point(sketch, &format!("{entity}.{end}"))?
                        .ok_or_else(|| syntax("a line of a sketch as the line of a transform"))?;
                    Ok(PointChoice::On(reference(self.state(), name)?))
                };
                Ok((point("start")?, point("end")?))
            }
            [first, second] => {
                let point = |query: &Expr| match self.plane_object(query)? {
                    PlaneObject::Point(point) => Ok(point),
                    PlaneObject::Plane(_) | PlaneObject::Line(_) => Err(TranslationError::Unsupported(format!(
                        "transform transformLine {}",
                        describe(query)
                    ))),
                };
                Ok((point(first)?, point(second)?))
            }
            _ => Err(unsupported("a transform line of other than one line or two points")),
        }
    }
}

/// Whether a number as the program gives it is below 0: its sign is a datum of the program, not a measurement.
fn negative(value: f64) -> bool {
    compare_exact(
        value,
        0.0,
        "a number as the program gives it: its sign is a datum of the program",
    ) == Ordering::Less
}

#[cfg(test)]
mod tests {
    use super::super::bodies::tests::{block, block_body, built, centres, copy};
    use super::super::tests::{assert_volumes, translate};
    use super::super::{Translation, TranslationError};

    /// [`block`] and the transform `F3` of its body with the parameters `parameters`, after `before`.
    fn transformed(before: &str, parameters: &str) -> String {
        format!(
            "{}\n{before}\ntransform(context, id + \"F3\", {{\"entities\" : qUnion([{}]), {parameters}}});",
            block(),
            block_body()
        )
    }

    /// The centre of the one body of `translation`, in thousandths of a millimetre.
    fn centre(translation: &Translation) -> (i64, i64, i64) {
        let [one] = centres(translation)[..] else {
            panic!("one body");
        };
        one
    }

    /// A sketch `F2` on Top with the line `E4` from (0, 0) to (5, 5), the line of a translation.
    const LINE: &str = "var sketch = newSketch(context, id + \"F2\", \
         {\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])});\n\
         skLineSegment(sketch, \"E4\", {\"start\": v(0, 0) * mm, \"end\": v(5, 5) * mm});\nskSolve(sketch);";

    #[test]
    fn a_translation_by_a_vector_moves_the_body_or_copies_it() {
        let by = "\"transformType\" : TransformType.TRANSLATION_3D, \"dx\" : 0 * mm, \"dy\" : 30 * mm, \"dz\" : 0 * mm";
        let moved = built(&transformed("", &format!("{by}, \"makeCopy\" : false")));
        assert_eq!(centre(&moved), (10_000, 35_000, 2_500));
        let copied = built(&transformed("", &format!("{by}, \"makeCopy\" : true")));
        assert_eq!(centres(&copied), vec![(10_000, 5_000, 2_500), (10_000, 35_000, 2_500)]);
        // The copy, named by the query of its original seen through the transform, is deleted: the original stays.
        let deleted = built(&format!(
            "{}\ndeleteBodies(context, id + \"F4\", {{\"entities\" : qUnion([{}])}});",
            transformed("", &format!("{by}, \"makeCopy\" : true")),
            copy(&block_body(), "F3", "BODY", "1")
        ));
        assert_eq!(centre(&deleted), (10_000, 5_000, 2_500));
        // A copy in place lies on its original.
        let in_place = built(&transformed("", "\"transformType\" : TransformType.COPY"));
        assert_eq!(centres(&in_place), vec![(10_000, 5_000, 2_500); 2]);
    }

    #[test]
    fn a_translation_along_a_direction_goes_along_its_normal_or_against_it() {
        let along = |plane: &str, opposite: bool| {
            built(&transformed(
                "",
                &format!(
                    "\"transformType\" : TransformType.TRANSLATION_DISTANCE, \"transformDirection\" : \
                     qUnion([qCreatedBy(makeId(\"{plane}.planeOp\"), FACE)]), \"distance\" : 7 * mm, \
                     \"oppositeDirection\" : {opposite}"
                ),
            ))
        };
        assert_eq!(centre(&along("Top", false)), (10_000, 5_000, 9_500));
        assert_eq!(centre(&along("Top", true)), (10_000, 5_000, -4_500));
        // The normal of Front is −Y.
        assert_eq!(centre(&along("Front", false)), (10_000, -2_000, 2_500));
    }

    #[test]
    fn a_translation_by_a_line_goes_from_its_start_to_its_end() {
        let by_line = |opposite: bool| {
            built(&transformed(
                LINE,
                &format!(
                    "\"transformType\" : TransformType.TRANSLATION_ENTITY, \"transformLine\" : \
                     qUnion([sQuery(id + \"F2.wireOp\", EDGE, \"E4\")]), \"oppositeDirectionEntity\" : {opposite}"
                ),
            ))
        };
        assert_eq!(centre(&by_line(false)), (15_000, 10_000, 2_500));
        assert_eq!(centre(&by_line(true)), (5_000, 0, 2_500));
    }

    #[test]
    fn a_rotation_turns_about_a_line_in_the_direction_of_the_program() {
        // A quarter turn about the line E4 through the origin, up along (1, 1): the centre (10, 5, 2.5) turns about it.
        let about_line = built(&transformed(
            LINE,
            "\"transformType\" : TransformType.ROTATION, \"transformAxis\" : qUnion([sQuery(id + \"F2.wireOp\", EDGE, \
             \"E4\")]), \"angle\" : 180 * degree",
        ));
        assert_eq!(centre(&about_line), (5_000, 10_000, -2_500));
        // The rail of the block at (20, 0) runs down in the program, against the extrusion: a quarter turn about it
        // turns clockwise seen from above, the centre from (−10, 5) of the rail to (5, 10) of it.
        let rail = "makeQuery(id + \"F1.opExtrude\", \"SWEPT_EDGE\", EDGE, {\"disambiguationData\" : \
                    [OSD([sQuery(id + \"F0.wireOp\", EDGE, \"E0\"), sQuery(id + \"F0.wireOp\", EDGE, \"E1\")])]})";
        let about_rail = |opposite: bool| {
            built(&transformed(
                "",
                &format!(
                    "\"transformType\" : TransformType.ROTATION, \"transformAxis\" : qUnion([{rail}]), \"angle\" : 90 * \
                     degree, \"oppositeDirection\" : {opposite}"
                ),
            ))
        };
        assert_eq!(centre(&about_rail(false)), (25_000, 10_000, 2_500));
        assert_eq!(centre(&about_rail(true)), (15_000, -10_000, 2_500));
    }

    #[test]
    fn a_scaling_scales_the_body_about_its_point_and_a_key_of_another_type_is_unsupported() {
        let scaled = |by: &str| {
            built(&transformed(
                "",
                &format!(
                    "\"transformType\" : TransformType.SCALE_UNIFORMLY, \"scale\" : {by}, \"scalePoint\" : \
                     qUnion([qCreatedBy(makeId(\"Origin.pointOp\"), VERTEX)])"
                ),
            ))
        };
        // The block of 20 × 10 × 5 about (10, 5, 2.5), twice as large about the origin, and a seventh of it.
        let twice = scaled("2");
        assert_eq!(centre(&twice), (20_000, 10_000, 5_000));
        assert_volumes(&twice, &[8000.0]);
        assert_eq!(centre(&scaled("1 / 2")), (5_000, 2_500, 1_250));
        let result = translate(&transformed(
            "",
            "\"transformType\" : TransformType.TRANSLATION_3D, \"dx\" : 1 * mm, \"dy\" : 0 * mm, \"dz\" : 0 * mm, \
             \"angle\" : 90 * degree",
        ));
        assert_eq!(
            result.err(),
            Some(TranslationError::Unsupported("transform angle expression".to_string()))
        );
        // A moved body keeps its volume.
        let moved = built(&transformed(
            "",
            "\"transformType\" : TransformType.TRANSLATION_3D, \"dx\" : (sqrt(2) * 5 / 2) * mm, \"dy\" : 0 * mm, \
             \"dz\" : 0 * mm",
        ));
        assert_volumes(&moved, &[1000.0]);
    }
}
