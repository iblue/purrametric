//! The translation of CADFS's `sweep` into the kernel's sweep feature: regions of a sketch swept along a
//! path of entities of another sketch, through the same tool features as an extrude or a revolve
//! ([`Builder::sweep`]).

use pm_naming::Reference;

use super::{
    Builder, Step, Sweep, TranslationError, describe, query_error, sketch_entity, sketch_wires, syntax, unsupported,
};
use crate::featurescript::Expr;

impl Builder<'_> {
    /// The sweep `sweep` of the program as the kernel's sweep, as CADFS's `sweep` defines its
    /// parameters:
    ///
    /// - `profiles`: regions of sketches ([`Builder::regions`]); `path`: lines, arcs and ellipses of a sketch, named
    ///   one by one or as all curves of the sketch ([`Builder::path`]), which the kernel's sweep follows as one chain.
    /// - `operationType` and the scope of the operation as for an extrude ([`Builder::sweep`]).
    /// - `bodyType` only `SOLID`, the default; `keepProfileOrientation` only false, the default, so that the profile
    ///   turns with the path. The parameters of a surface (`surfaceProfiles`, `surfaceOperationType`) are ignored for a
    ///   solid.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for a parameter or a value the kernel does not have, each with its own
    /// reason, and a path of edges of a body; [`TranslationError::Syntax`] for a missing path; those of
    /// [`Builder::sweep`].
    pub(super) fn sweep_along(&mut self, args: &[Expr]) -> Step {
        (self.started)(self.part.features().len());
        let (id, _) = args
            .get(1)
            .and_then(Expr::feature_id)
            .ok_or_else(|| syntax("the id of a sweep"))?;
        let map = args.get(2).ok_or_else(|| syntax("the parameters of a sweep"))?;
        let Expr::Map(entries) = map else {
            return Err(syntax("the parameters of a sweep"));
        };
        for (key, value) in entries {
            let supported = match key.as_str() {
                "profiles" | "path" | "operationType" | "surfaceProfiles" | "surfaceOperationType" => true,
                "bodyType" => matches!(value, Expr::Name(n) if n.ends_with(".SOLID") || n.ends_with(".SURFACE")),
                "keepProfileOrientation" => *value == Expr::Bool(false),
                "defaultScope" => *value == Expr::Bool(true),
                _ => false,
            };
            if !supported {
                return Err(TranslationError::Unsupported(format!(
                    "sweep {key} {}",
                    describe(value)
                )));
            }
        }
        let path = self.path(map.get("path").ok_or_else(|| syntax("the path of a sweep"))?)?;
        self.sweep(id, map, &Sweep::Path { path })
    }

    /// The references to the curves the path `qUnion([…])` of a sweep names, in its order: entities of sketches,
    /// one by one or all curves of a sketch ([`Builder::curves`]).
    ///
    /// # Errors
    /// [`TranslationError::Syntax`] for anything but a union; [`TranslationError::Unsupported`] for an edge of a body,
    /// which the kernel's sweep does not follow; [`TranslationError::Query`] for a path that names no curve; those of
    /// [`Builder::curves`], except for a query of what the program does not have, which names nothing
    /// ([`Builder::names_what_is_absent`]).
    fn path(&self, union: &Expr) -> Result<Vec<Reference>, TranslationError> {
        let Expr::Call(f, args) = union else {
            return Err(syntax("the path of a sweep"));
        };
        let [Expr::List(queries)] = args.as_slice() else {
            return Err(syntax("the path of a sweep"));
        };
        if f != "qUnion" || queries.is_empty() {
            return Err(syntax("the path of a sweep"));
        }
        let mut path = Vec::new();
        for query in queries {
            if sketch_entity(query).is_none() && sketch_wires(query).is_none() {
                return Err(unsupported(&format!("sweep path {}", describe(query))));
            }
            // A query of what the program does not have names nothing, as CADFS evaluates it: library
            // part 00002526 names a fillet arc of its path that its sketch replaced by a line.
            match self.curves(query, "a sweep path") {
                Err(TranslationError::Query(_)) if self.names_what_is_absent(query) => {}
                curves => path.extend(curves?),
            }
        }
        if path.is_empty() {
            return Err(query_error("a sweep path a sketch has", union));
        }
        Ok(path)
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::super::tests::{assert_volumes, translate};
    use super::*;

    /// A line `E0` from the origin 30 along y in a sketch `F0` on Top, a circle `E1` of radius 2 about the origin in a
    /// sketch `F1` on Front, and the sweep `F2` of the circle along the path `path` with the parameters `more`.
    fn swept(path: &str, more: &str) -> String {
        format!(
            "var sketch = newSketch(context, id + \"F0\", \
             {{\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])}});\n\
             skLineSegment(sketch, \"E0\", {{\"start\": v(0, 0) * mm, \"end\": v(0, 30) * mm}});\nskSolve(sketch);\n\
             var sketch = newSketch(context, id + \"F1\", \
             {{\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Front.planeOp\"), FACE)])}});\n\
             skCircle(sketch, \"E1\", {{\"center\": v(0, 0) * mm, \"radius\": 2 * mm}});\nskSolve(sketch);\n\
             sweep(context, id + \"F2\", {{\"profiles\" : qUnion([qSketchRegion(id + \"F1\", false)]), \"path\" : \
             qUnion([{path}]){more}}});"
        )
    }

    /// The cylinder of radius 2 and length 30 the sweep of [`swept`] builds.
    const CYLINDER: f64 = PI * 4.0 * 30.0;

    #[test]
    fn a_profile_is_swept_along_the_entities_of_a_sketch() {
        for path in [
            "sQuery(id + \"F0.wireOp\", EDGE, \"E0\")",
            "qConstructionFilter(qBodyType(qCreatedBy(id + \"F0\", EDGE), BodyType.WIRE), ConstructionObject.NO)",
            // An entity the sketch does not have names nothing.
            "sQuery(id + \"F0.wireOp\", EDGE, \"E0\"), sQuery(id + \"F0.wireOp\", EDGE, \"E9\")",
        ] {
            let translation = translate(&swept(path, "")).expect("translated");
            assert!(
                translation.result.is_ok(),
                "{path}: {:?}",
                translation.result.as_ref().err().map(|f| &f.error)
            );
            assert_volumes(&translation, &[CYLINDER]);
        }
    }

    #[test]
    fn a_path_of_edges_of_a_body_or_a_profile_that_keeps_its_orientation_is_unsupported() {
        let edge = "makeQuery(id + \"F9.opExtrude\", \"CAP_EDGE\", EDGE, {})";
        assert!(matches!(
            translate(&swept(edge, "")).err(),
            Some(TranslationError::Unsupported(reason)) if reason.starts_with("sweep path")
        ));
        assert_eq!(
            translate(&swept(
                "sQuery(id + \"F0.wireOp\", EDGE, \"E0\")",
                ", \"keepProfileOrientation\" : true"
            ))
            .err(),
            Some(TranslationError::Unsupported(
                "sweep keepProfileOrientation true".to_string()
            ))
        );
    }
}
