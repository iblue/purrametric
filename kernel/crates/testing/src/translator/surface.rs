//! Surfaces of the program: an extrude or a revolve with `bodyType` `SURFACE` sweeps the curves of sketches its
//! `surfaceEntities` name into sheets, as the kernel's features do with [`ProfileResult::Surface`]. The faces of the
//! sheets are named as those of a solid, `Side` after their entities, so the queries of a tool feature name them.

use pm_features::ProfileResult;
use pm_naming::Reference;

use super::{
    Builder, Step, Sweep, TranslationError, describe, flattened_union, query_error, sketch_entity, sketch_wires,
    syntax, unsupported,
};
use crate::featurescript::Expr;

impl Builder<'_> {
    /// The sheets the surface `id` of the program with the parameters `map` sweeps by `sweep`: the curves its
    /// surface entities name (`surfaceEntities`, of a sweep `surfaceProfiles`; entities of sketches one by one or all
    /// curves of a sketch, [`Builder::curves`]), one feature per sketch in the order the queries name the sketches
    /// first, an extrude in the direction of the first sketch ([`Builder::group_sweeps`]). A query of what the program
    /// does not have names nothing ([`Builder::names_what_is_absent`]).
    /// `surfaceOperationType` only `NEW`, the default: every sheet a body of its own.
    ///
    /// # Errors
    /// [`TranslationError::Syntax`] for missing curves; [`TranslationError::Unsupported`] for another surface operation
    /// or an edge of a body among the curves; [`TranslationError::Query`] for curves that name nothing; those of
    /// [`Builder::curves`].
    pub(super) fn surface(&mut self, id: &str, map: &Expr, sweep: &Sweep) -> Step {
        let what = sweep.what();
        match map.get("surfaceOperationType") {
            None => {}
            Some(Expr::Name(n)) if n.ends_with(".NEW") => {}
            Some(other) => {
                return Err(TranslationError::Unsupported(format!(
                    "{what} surfaceOperationType {}",
                    describe(other)
                )));
            }
        }
        let union = map
            .get(sweep.surface_key())
            .ok_or_else(|| syntax(&format!("the curves of a surface {what}")))?;
        let Expr::Call(f, args) = union else {
            return Err(syntax(&format!("the curves of a surface {what}")));
        };
        let [Expr::List(queries)] = args.as_slice() else {
            return Err(syntax(&format!("the curves of a surface {what}")));
        };
        if f != "qUnion" {
            return Err(syntax(&format!("the curves of a surface {what}")));
        }
        let mut groups: Vec<(String, Vec<Reference>)> = Vec::new();
        for query in flattened_union(queries) {
            let Some(sketch) = sketch_entity(&query)
                .map(|(sketch, _)| sketch)
                .or_else(|| sketch_wires(&query))
            else {
                return Err(unsupported(&format!("{what} surface of {}", describe(&query))));
            };
            let curves = match self.curves(&query, "a curve of a surface") {
                Err(TranslationError::Query(_)) if self.names_what_is_absent(&query) => continue,
                curves => curves?,
            };
            match groups.iter_mut().find(|(s, _)| s == sketch) {
                Some((_, group)) => group.extend(curves),
                None => groups.push((sketch.to_string(), curves)),
            }
        }
        if groups.is_empty() {
            return Err(query_error("a curve of a surface", union));
        }
        let profiles: Vec<Vec<Reference>> = groups.into_iter().map(|(_, profile)| profile).collect();
        // The groups come in the order of the queries: the first is that of the first entity.
        let sweeps = self.group_sweeps(sweep, &profiles, 0)?;
        let name = self.part.new_feature_name(sweep.token());
        self.features.insert(id.to_string(), name.clone());
        for (k, (profile, sweep)) in profiles.into_iter().zip(&sweeps).enumerate() {
            let name = if k == 0 {
                name.clone()
            } else {
                let further = self.part.new_feature_name(sweep.token());
                self.further.entry(id.to_string()).or_default().push(further.clone());
                further
            };
            let at = self.part.insert(sweep.built(name, profile, ProfileResult::Surface));
            if let Err(failure) = self.part.regenerate(at) {
                return Ok(Err(failure));
            }
        }
        Ok(Ok(()))
    }
}

#[cfg(test)]
mod tests {
    use pm_analysis::prelude::*;
    use pm_topology::BodyKind;

    use super::super::tests::{rectangle, translate};

    #[test]
    fn a_surface_extrude_sweeps_curves_into_sheets() {
        // The lines E0 and E1 of the rectangle extruded by 5 as a surface: one sheet of two faces, 20 × 5 and 10 × 5.
        let program = format!(
            "{}\nextrude(context, id + \"F1\", {{\"bodyType\" : ToolBodyType.SURFACE, \"surfaceEntities\" : \
             qUnion([sQuery(id + \"F0.wireOp\", EDGE, \"E0\"), sQuery(id + \"F0.wireOp\", EDGE, \"E1\")]), \
             \"depth\" : 5 * mm}});",
            rectangle("")
        );
        let translation = translate(&program).expect("translated");
        assert!(
            translation.result.is_ok(),
            "{:?}",
            translation.result.as_ref().err().map(|f| &f.error)
        );
        let state = translation.part.current();
        let sheets: Vec<_> = state.bodies().iter().map(|&b| state.world().body(b)).collect();
        assert!(sheets.iter().all(|b| b.kind() == BodyKind::Sheet), "only sheets");
        let area: f64 = sheets
            .iter()
            .flat_map(|b| b.faces())
            .map(|f| f.area().expect("measurable"))
            .sum();
        assert!((area - 150.0).abs() < 1e-6, "{area}");
    }
}
