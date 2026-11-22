//! The translation of CADFS's construction point `cPoint` into the kernel's point feature, and of the
//! query of the point it makes, `qCreatedBy(id + "F4", VERTEX)`, into a reference to it.
//!
//! The point lies on an edge or an entity of a sketch at the share `parameter` of its length from its start, as CADFS
//! parametrizes an edge by its length.

use pm_features::{Feature, PointDefinition, PointFeature};
use pm_naming::{NameBody, Reference, Token};

use super::bodies::{feature_call, single_query, supported_keys};
use super::{Builder, PlaneObject, Step, TranslationError, query_error, reference, syntax, unsupported};
use crate::featurescript::Expr;

impl Builder<'_> {
    /// Inserts the construction point `cPoint` of the program as a point feature and regenerates it: on the one curve of
    /// its `entities` (an edge or an entity of a sketch, [`Builder::plane_object`]) at the share `parameter` of its
    /// length ([`PointDefinition::OnCurve`]).
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for another key, for several entities and for an entity that is no curve;
    /// [`TranslationError::Syntax`] for a missing union or parameter; those of the query.
    pub(super) fn construction_point(&mut self, args: &[Expr]) -> Step {
        (self.started)(self.part.features().len());
        let (id, map) = feature_call(args, "cPoint")?;
        supported_keys(map, "cPoint", &|key, _| matches!(key, "entities" | "parameter"))?;
        let union = map.get("entities").ok_or_else(|| syntax("the entities of a point"))?;
        let query = single_query(union, "the entities of a point")?;
        let curve = match self.plane_object(query)? {
            PlaneObject::Line(curve) => curve,
            PlaneObject::Point(_) => return Err(unsupported("a cPoint on a point")),
            PlaneObject::Plane(_) => return Err(unsupported("a cPoint on a plane")),
        };
        let share = map
            .get("parameter")
            .and_then(Expr::number)
            .ok_or_else(|| syntax("the parameter of a point"))?;
        let name = self.part.new_feature_name(Token::ConstructionPoint);
        self.features.insert(id.to_string(), name.clone());
        let definition = PointDefinition::OnCurve { curve, share };
        let at = self.part.insert(Feature::Point(PointFeature::new(name, definition)));
        Ok(self.part.regenerate(at))
    }

    /// The reference to the construction point a query names, `qCreatedBy(id + "F4", VERTEX)` of a `cPoint` of the
    /// program; empty for another query, also for the vertices of another feature.
    ///
    /// # Errors
    /// [`TranslationError::Query`] if the point is not in the state, e.g. because its feature failed.
    pub(super) fn construction_point_of(&self, query: &Expr) -> Result<Option<Reference>, TranslationError> {
        let Expr::Call(f, args) = query else {
            return Ok(None);
        };
        let Some((id, "")) = args.first().and_then(Expr::feature_id) else {
            return Ok(None);
        };
        let vertices = matches!(args.get(1), Some(Expr::Name(kind)) if kind == "VERTEX");
        let Some(name) = self.features.get(id).filter(|_| f == "qCreatedBy" && vertices) else {
            return Ok(None);
        };
        if !matches!(
            name.body(),
            NameBody::Numbered {
                kind: Token::ConstructionPoint,
                ..
            }
        ) {
            return Ok(None);
        }
        if self.state().locate(name).is_none() {
            return Err(query_error("a construction point in the state", query));
        }
        reference(self.state(), name.clone()).map(Some)
    }
}

#[cfg(test)]
mod tests {
    use pm_numerics::Vec3;

    use super::super::bodies::tests::{block, built};
    use super::super::tests::translate;
    use super::super::{Translation, TranslationError};

    /// [`block`] with the construction points `F2` in the middle of the line `E0` of its sketch and `F3` a quarter along
    /// `E1`, then `after`.
    fn with_points(after: &str) -> String {
        format!(
            "{}\ncPoint(context, id + \"F2\", {{\"entities\" : qUnion([sQuery(id + \"F0.wireOp\", EDGE, \"E0\")]), \
             \"parameter\" : 0.5}});\ncPoint(context, id + \"F3\", {{\"entities\" : qUnion([sQuery(id + \"F0.wireOp\", \
             EDGE, \"E1\")]), \"parameter\" : 0.25}});\n{after}",
            block()
        )
    }

    /// The places of the construction points of `translation`, in the order of their features.
    fn points(translation: &Translation) -> Vec<Vec3> {
        translation.part.current().points().map(|p| p.position).collect()
    }

    #[test]
    fn a_point_lies_at_the_share_of_the_length_of_its_line() {
        let places = points(&built(&with_points("")));
        assert_eq!(places.len(), 2);
        assert!(places[0].dist(Vec3::new(10.0, 0.0, 0.0)) < 1e-9, "{places:?}");
        assert!(places[1].dist(Vec3::new(20.0, 2.5, 0.0)) < 1e-9, "{places:?}");
    }

    #[test]
    fn a_plane_passes_through_the_points_a_query_of_their_vertices_names() {
        let translation = built(&with_points(
            "cPlane(context, id + \"F4\", {\"entities\" : qUnion([qCreatedBy(id + \"F2\", VERTEX), \
             qCreatedBy(id + \"F3\", VERTEX), sQuery(id + \"F0.wireOp\", VERTEX, \"E2.end\")]), \
             \"cplaneType\" : CPlaneType.THREE_POINT});",
        ));
        let plane = translation.part.current().planes().next().expect("the plane").frame;
        assert!(plane.z().cross(Vec3::Z).length() < 1e-12, "{plane:?}");
    }

    #[test]
    fn a_point_on_a_point_or_with_another_key_is_unsupported() {
        let on_point = format!(
            "{}\ncPoint(context, id + \"F2\", {{\"entities\" : qUnion([sQuery(id + \"F0.wireOp\", VERTEX, \
             \"E0.start\")]), \"parameter\" : 0.5}});",
            block()
        );
        let unsupported = |program: &str| match translate(program) {
            Err(TranslationError::Unsupported(reason)) => reason,
            other => panic!("unsupported, not {:?}", other.map(|t| t.result.is_ok())),
        };
        assert_eq!(unsupported(&on_point), "a cPoint on a point");
        let other_key = format!(
            "{}\ncPoint(context, id + \"F2\", {{\"entities\" : qUnion([sQuery(id + \"F0.wireOp\", EDGE, \"E0\")]), \
             \"parameter\" : 0.5, \"projection\" : true}});",
            block()
        );
        assert!(unsupported(&other_key).starts_with("cPoint projection"));
    }
}
