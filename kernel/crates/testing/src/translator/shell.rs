//! The translation of CADFS's `shell` into the kernel's hollow feature ([`HollowFeature`]): solids
//! turned into walls of a thickness, open at the faces chosen or closed around a cavity; and of the queries of what
//! the shell made, the offsets of faces and edges (`OFFSET_FACE`, `OFFSET_EDGE`).

use pm_features::{Feature, HollowFeature, HollowSide};
use pm_naming::{Name, Reference, Token};

use super::bodies::{feature_call, supported_keys, union_queries};
use super::{
    Builder, EdgeCriterion, FaceCriterion, FaceRule, Step, Through, TranslationError, query_error, reference, syntax,
    unsupported,
};
use crate::featurescript::Expr;

impl Builder<'_> {
    /// The shell `shell` of the program as the kernel's hollow feature, as CADFS's `shell` defines its
    /// parameters:
    ///
    /// - `isHollow` false, the default: `entities` are the faces to open ([`Builder::face_names`]), and every solid
    ///   they lie on is hollowed; `parts` is a setting of the other mode and means nothing.
    /// - `isHollow` true: `parts` are the solids to hollow closed ([`Builder::queried_bodies`]); `entities` mean
    ///   nothing.
    /// - `thickness` of the walls; `oppositeDirection` lays them outside the solids instead of inside.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for a parameter the kernel does not have, with its own reason;
    /// [`TranslationError::Syntax`] for a missing thickness, faces or bodies; those of the queries.
    pub(super) fn shell(&mut self, args: &[Expr]) -> Step {
        (self.started)(self.part.features().len());
        let (id, map) = feature_call(args, "shell")?;
        supported_keys(map, "shell", &|key, _| {
            matches!(
                key,
                "entities" | "parts" | "isHollow" | "thickness" | "oppositeDirection"
            )
        })?;
        let thickness = map
            .get("thickness")
            .and_then(Expr::number)
            .ok_or_else(|| syntax("the thickness of a shell"))?;
        let flag = |key: &str| map.get(key) == Some(&Expr::Bool(true));
        let side = if flag("oppositeDirection") {
            HollowSide::Outside
        } else {
            HollowSide::Inside
        };
        let (faces, bodies) = if flag("isHollow") {
            (Vec::new(), self.body_references(map, "parts", "shell")?)
        } else {
            (self.open_faces(map)?, Vec::new())
        };
        let name = self.part.new_feature_name(Token::Hollow);
        self.features.insert(id.to_string(), name.clone());
        let at = self.part.insert(Feature::Hollow(HollowFeature::new(
            name, faces, bodies, thickness, side,
        )));
        Ok(self.part.regenerate(at))
    }

    /// The references to the faces `entities` of a shell names: every face each of its queries names
    /// ([`Builder::face_names`]), each once.
    ///
    /// # Errors
    /// [`TranslationError::Syntax`] where the shell names no face; those of the queries.
    fn open_faces(&self, map: &Expr) -> Result<Vec<Reference>, TranslationError> {
        let queries = map
            .get("entities")
            .and_then(union_queries)
            .ok_or_else(|| syntax("the faces of a shell"))?;
        let mut names: Vec<Name> = Vec::new();
        for query in queries {
            for name in self.face_names(query)? {
                if !names.contains(&name) {
                    names.push(name);
                }
            }
        }
        if names.is_empty() {
            return Err(syntax("the faces of a shell"));
        }
        names.into_iter().map(|n| reference(self.state(), n)).collect()
    }

    /// The criterion of the faces an `OFFSET_FACE` query of the shell `id` names: the walls `Offset(source)` of the
    /// hollow feature it became ([`Through::Offset`]) whose source the true dependency of the query names
    /// (`TDD([face query])`, the first criterion of it as for a face a boolean derives from), or, without one, whose
    /// source its original set names exactly ([`FaceRule::Exactly`]): the side face of one entity, the cap whose
    /// regions the entities bound, of whichever feature made it.
    ///
    /// # Errors
    /// [`TranslationError::Query`] for a shell the program has not made or malformed data; those of the query of the
    /// source.
    pub(super) fn offset_face(
        &self,
        id: &str,
        data: Option<&Expr>,
        query: &Expr,
    ) -> Result<FaceCriterion, TranslationError> {
        let hollow = self.hollow(id)?;
        let (entities, dependency) = self.offset_data(data, query)?;
        let source = match dependency {
            Some(face) => self
                .face_criteria(face)?
                .into_iter()
                .next()
                .ok_or_else(|| query_error("the face of an offset", query))?,
            None => FaceCriterion {
                creators: self.every_creator(),
                roles: &[Token::Side, Token::Start, Token::End],
                entities,
                rule: FaceRule::Exactly,
                scope: Vec::new(),
                through: Vec::new(),
            },
        };
        Ok(source.seen_through(&Through::Offset(hollow)))
    }

    /// The criteria of the edges an `OFFSET_EDGE` query of the shell `id` names: the edges between a wall of the hollow
    /// feature it became and a wall or a rim ([`EdgeCriterion::Offset`]) whose sources meet in the edge the true
    /// dependency of the query names (`TDD([edge query])`), or, without one, the edge its original set names: of two
    /// entities the edge between their side faces, of one entity an edge between its side face and a cap.
    ///
    /// # Errors
    /// [`TranslationError::Query`] for a shell the program has not made or malformed data;
    /// [`TranslationError::Unsupported`] for an original set of more than two entities without a dependency; those of
    /// the query of the source.
    pub(super) fn offset_edge(
        &self,
        id: &str,
        data: Option<&Expr>,
        query: &Expr,
    ) -> Result<Vec<EdgeCriterion>, TranslationError> {
        let hollow = self.hollow(id)?;
        let (entities, dependency) = self.offset_data(data, query)?;
        let sources = match dependency {
            Some(edge) => self.edge_criteria(edge)?,
            None => {
                let creators = self.every_creator();
                let side = |entity: &Name| FaceCriterion {
                    creators: creators.clone(),
                    roles: &[Token::Side],
                    entities: vec![entity.clone()],
                    rule: FaceRule::Each,
                    scope: Vec::new(),
                    through: Vec::new(),
                };
                match entities.as_slice() {
                    [entity] => {
                        let cap = FaceCriterion {
                            roles: &[Token::Start, Token::End],
                            ..side(entity)
                        };
                        vec![EdgeCriterion::Between(vec![side(entity)], vec![cap])]
                    }
                    [first, second] => vec![EdgeCriterion::Between(vec![side(first)], vec![side(second)])],
                    _ => return Err(unsupported("an offset edge of more than two entities")),
                }
            }
        };
        Ok(sources
            .into_iter()
            .map(|edge| EdgeCriterion::Offset {
                hollow: hollow.clone(),
                edge: Box::new(edge),
            })
            .collect())
    }

    /// The hollow feature the shell `id` of the program became.
    ///
    /// # Errors
    /// [`TranslationError::Query`] for a shell the program has not made.
    fn hollow(&self, id: &str) -> Result<Name, TranslationError> {
        self.features
            .get(id)
            .cloned()
            .ok_or_else(|| TranslationError::Query(format!("no shell {id}")))
    }

    /// Every feature of the kernel the program became so far: the creators a face of an original set may come from.
    fn every_creator(&self) -> Vec<Name> {
        self.features
            .values()
            .chain(self.further.values().flatten())
            .cloned()
            .collect()
    }

    /// The disambiguation of an offset query: the entities of its original sets that the sketches have
    /// ([`Builder::named_entities`]), and the query of its true dependency (`TDD([query])`), the object it is the
    /// offset of, if it has one.
    ///
    /// # Errors
    /// Those of [`Builder::named_entities`]; [`TranslationError::Unsupported`] for a true dependency of several
    /// objects.
    fn offset_data<'q>(
        &self,
        data: Option<&'q Expr>,
        query: &Expr,
    ) -> Result<(Vec<Name>, Option<&'q Expr>), TranslationError> {
        let entities = self.named_entities(data, query)?;
        let mut dependency = None;
        if let Some(Expr::List(items)) = data.and_then(|d| d.get("disambiguationData")) {
            for item in items {
                if let Expr::Call(kind, args) = item
                    && kind == "TDD"
                {
                    match args.as_slice() {
                        [Expr::List(set)] if set.len() == 1 => dependency = set.first(),
                        _ => return Err(unsupported("an offset of several dependencies")),
                    }
                }
            }
        }
        Ok((entities, dependency))
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::super::Translation;
    use super::super::tests::{ALL_REGIONS, assert_volumes, extrude, extrude_query, rectangle, translate};

    /// The block 20 × 10 × 5 of the rectangle of the sketch `F0` on Top extruded by `F1`, and the shell `F2` of it with
    /// the parameters `parameters`.
    fn shelled(parameters: &str) -> String {
        format!(
            "{}\n{}\nshell(context, id + \"F2\", {{{parameters}}});",
            rectangle(""),
            extrude("F1", ALL_REGIONS, 5.0)
        )
    }

    /// The query of the top of the block of [`shelled`].
    fn top() -> String {
        extrude_query("CAP_FACE", "FACE", &["E0", "E1", "E2", "E3"], ", \"isStart\" : false")
    }

    /// The translation of `statements`, which succeeds.
    fn built(statements: &str) -> Translation {
        let translation = translate(statements).expect("translated");
        assert!(
            translation.result.is_ok(),
            "{:?}",
            translation.result.as_ref().err().map(|f| &f.error)
        );
        translation
    }

    #[test]
    fn a_shell_opens_the_faces_it_names_with_walls_inside_or_outside() {
        // Walls of 1 inside: the block loses the box 18 × 8 × 4; outside they are the box 22 × 12 × 6 around the
        // block, open where its top was.
        let inside = built(&shelled(&format!(
            "\"entities\" : qUnion([{}]), \"thickness\" : 1 * mm",
            top()
        )));
        assert_volumes(&inside, &[1000.0 - 18.0 * 8.0 * 4.0]);
        let outside = built(&shelled(&format!(
            "\"entities\" : qUnion([{}]), \"thickness\" : 1 * mm, \"oppositeDirection\" : true",
            top()
        )));
        assert_volumes(&outside, &[22.0 * 12.0 * 6.0 - 1000.0]);
    }

    #[test]
    fn a_hollow_shell_hollows_its_parts_closed_whatever_faces_it_still_names() {
        let body = extrude_query("SWEPT_BODY", "BODY", &["E0", "E1", "E2", "E3"], "");
        let hollow = built(&shelled(&format!(
            "\"isHollow\" : true, \"entities\" : qUnion([{}]), \"parts\" : qUnion([{body}]), \"thickness\" : 1 * mm",
            top()
        )));
        assert_volumes(&hollow, &[1000.0 - 18.0 * 8.0 * 3.0]);
    }

    #[test]
    fn an_offset_face_and_an_offset_edge_name_the_walls_the_shell_made() {
        // A sketch on the offset of the bottom, the floor of the cavity at z = 1: a disc of radius 2 on it, extruded
        // up by 1, adds its volume. The offset of the edge between the sides from E0 and E1, an inner corner of the
        // walls 4 high, rounded by 0.5, adds (1 − π/4) · 0.25 · 4.
        let floor = "makeQuery(id + \"F2.opShell\", \"OFFSET_FACE\", FACE, {\"disambiguationData\" : \
                     [OSD([sQuery(id + \"F0.wireOp\", EDGE, \"E0\"), sQuery(id + \"F0.wireOp\", EDGE, \"E1\"), \
                     sQuery(id + \"F0.wireOp\", EDGE, \"E2\"), sQuery(id + \"F0.wireOp\", EDGE, \"E3\")])]})";
        let corner = "makeQuery(id + \"F2.opShell\", \"OFFSET_EDGE\", EDGE, {\"disambiguationData\" : \
                      [OSD([sQuery(id + \"F0.wireOp\", EDGE, \"E0\"), sQuery(id + \"F0.wireOp\", EDGE, \"E1\")])]})";
        let statements = format!(
            "{}\nvar sketch = newSketch(context, id + \"F3\", {{\"sketchPlane\" : qUnion([{floor}])}});\n\
             skCircle(sketch, \"E4\", {{\"center\": v(10, 5) * mm, \"radius\": 2 * mm}});\nskSolve(sketch);\n\
             extrude(context, id + \"F4\", {{\"entities\" : qUnion([qSketchRegion(id + \"F3\", false)]), \"depth\" : \
             1 * mm, \"operationType\" : NewBodyOperationType.ADD}});\n\
             fillet(context, id + \"F5\", {{\"entities\" : qUnion([{corner}]), \"radius\" : 0.5 * mm}});",
            shelled(&format!("\"entities\" : qUnion([{}]), \"thickness\" : 1 * mm", top()))
        );
        let translation = built(&statements);
        let walls = 1000.0 - 18.0 * 8.0 * 4.0;
        assert_volumes(&translation, &[walls + PI * 4.0 + (1.0 - PI / 4.0) * 0.25 * 4.0]);
    }

    #[test]
    fn an_offset_face_split_in_pieces_is_named_by_its_true_dependency_as_a_whole() {
        // A slot 2 wide across the bottom, 1.5 high, cuts the bottom wall in two and the floor of the cavity with it
        // (22 of material). The offset of the bottom, named with the bottom as its true dependency, is both pieces of
        // the floor: a disc of radius 1 sketched on it and extruded up by 1 adds its volume.
        let bottom = extrude_query("CAP_FACE", "FACE", &["E0", "E1", "E2", "E3"], ", \"isStart\" : true");
        let entities: Vec<String> = ["E0", "E1", "E2", "E3"]
            .iter()
            .map(|e| format!("sQuery(id + \"F0.wireOp\", EDGE, \"{e}\")"))
            .collect();
        let floor = format!(
            "makeQuery(id + \"F2.opShell\", \"OFFSET_FACE\", FACE, {{\"disambiguationData\" : [OSD([{}]), \
             TDD([{bottom}])]}})",
            entities.join(", ")
        );
        let statements = format!(
            "{}\nvar sketch = newSketch(context, id + \"F3\", \
             {{\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])}});\n\
             skLineSegment(sketch, \"E4\", {{\"start\": v(9, -1) * mm, \"end\": v(11, -1) * mm}});\n\
             skLineSegment(sketch, \"E5\", {{\"start\": v(11, -1) * mm, \"end\": v(11, 11) * mm}});\n\
             skLineSegment(sketch, \"E6\", {{\"start\": v(11, 11) * mm, \"end\": v(9, 11) * mm}});\n\
             skLineSegment(sketch, \"E7\", {{\"start\": v(9, 11) * mm, \"end\": v(9, -1) * mm}});\nskSolve(sketch);\n\
             extrude(context, id + \"F4\", {{\"entities\" : qUnion([qSketchRegion(id + \"F3\", false)]), \"depth\" : \
             1.5 * mm, \"operationType\" : NewBodyOperationType.REMOVE}});\n\
             var sketch = newSketch(context, id + \"F5\", {{\"sketchPlane\" : qUnion([{floor}])}});\n\
             skCircle(sketch, \"E8\", {{\"center\": v(5, 5) * mm, \"radius\": 1 * mm}});\nskSolve(sketch);\n\
             extrude(context, id + \"F6\", {{\"entities\" : qUnion([qSketchRegion(id + \"F5\", false)]), \"depth\" : \
             1 * mm, \"operationType\" : NewBodyOperationType.ADD}});",
            shelled(&format!("\"entities\" : qUnion([{}]), \"thickness\" : 1 * mm", top()))
        );
        let translation = built(&statements);
        let walls = 1000.0 - 18.0 * 8.0 * 4.0 - 22.0;
        assert_volumes(&translation, &[walls + PI]);
    }
}
