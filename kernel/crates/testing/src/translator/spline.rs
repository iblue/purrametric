//! The translation of CADFS's `skFitSpline` into the kernel's spline through fit points
//! ([`OpenSketch::spline`]).

use pm_geometry::CubicEnds;
use pm_sketch::{EntityGeometry, InterpolatingSplineEntity, LineEntity, SketchEdit, SketchRef};

use super::{OpenSketch, TranslationError, syntax, unsupported};
use crate::featurescript::Expr;

impl OpenSketch {
    /// The spline `skFitSpline` of the program with the parameters `map`, as the kernel's spline through fit points,
    /// which is CADFS's: the cubic B-spline through the points at their centripetal nodes over [0, 1],
    /// its end derivatives by that parameter where given, natural ends otherwise:
    ///
    /// - `points`: the fit points; the first and the last are ends as those of a line ([`OpenSketch::end`]), the
    ///   others points of their own coordinates ([`OpenSketch::point`]). A spline whose last point is its first (by
    ///   their coordinates as written) is closed, without the repeated point.
    /// - `startDerivative`, `endDerivative`: vectors in the plane of the sketch, each converted once into the handle of
    ///   its end, a point a third of it inside the end (H = P + D/3 at the start, P − D/3 at the end) with its leg, a
    ///   construction line from the end to it, as the kernel's spline keeps its end derivatives; turned into the
    ///   kernel's frame like the points.
    ///
    /// # Errors
    /// [`TranslationError::Syntax`] for missing or malformed points; [`TranslationError::Unsupported`] for a closed
    /// spline with an end derivative, a key the translation does not know, or fewer than two points.
    pub(super) fn spline(&mut self, map: &Expr) -> Result<EntityGeometry<SketchRef>, TranslationError> {
        let Expr::Map(entries) = map else {
            return Err(syntax("the parameters of a spline"));
        };
        if let Some((key, _)) = entries.iter().find(|(key, _)| {
            !matches!(
                key.as_str(),
                "points" | "startDerivative" | "endDerivative" | "construction"
            )
        }) {
            return Err(unsupported(&format!("skFitSpline {key}")));
        }
        let Some(Expr::List(list)) = map.get("points") else {
            return Err(syntax("the points of a spline"));
        };
        let mut points: Vec<(f64, f64)> = list
            .iter()
            .map(|p| p.point().ok_or_else(|| syntax("a point of a spline")))
            .collect::<Result<_, _>>()?;
        let derivative = |key: &str| {
            map.get(key)
                .map(|d| d.point().ok_or_else(|| syntax("a derivative of a spline")))
                .transpose()
        };
        let given = [derivative("startDerivative")?, derivative("endDerivative")?];
        let bits = |p: (f64, f64)| (p.0.to_bits(), p.1.to_bits());
        let closed = points.len() > 1 && bits(points[0]) == bits(points[points.len() - 1]);
        if closed {
            if given.iter().any(Option::is_some) {
                return Err(unsupported("skFitSpline closed with an end derivative"));
            }
            points.pop();
        }
        if points.len() < 2 {
            return Err(unsupported("skFitSpline through fewer than two points"));
        }
        let last = points.len() - 1;
        let references: Vec<SketchRef> = points
            .iter()
            .enumerate()
            .map(|(i, &p)| {
                if !closed && (i == 0 || i == last) {
                    self.end(p)
                } else {
                    self.point(p)
                }
            })
            .collect();
        let ends = if closed {
            CubicEnds::Closed
        } else {
            let mut handle = |k: usize, d: Option<(f64, f64)>| {
                d.map(|(dx, dy)| {
                    let (end, sense) = if k == 0 {
                        (references[0].clone(), 1.0)
                    } else {
                        (references[last].clone(), -1.0)
                    };
                    let p = points[if k == 0 { 0 } else { last }];
                    let at = (p.0 + sense * dx / 3.0, p.1 + sense * dy / 3.0);
                    let edit = self.edits.len();
                    self.edits.push(SketchEdit::AddPoint {
                        position: self.turn.apply(at),
                    });
                    let handle = SketchRef::Created { edit, index: 0 };
                    self.edits.push(SketchEdit::AddEntity {
                        geometry: EntityGeometry::Line(LineEntity {
                            start: end,
                            end: handle.clone(),
                        }),
                        construction: true,
                    });
                    handle
                })
            };
            CubicEnds::Open([handle(0, given[0]), handle(1, given[1])])
        };
        Ok(EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
            points: references,
            ends,
            nodes: None,
        }))
    }
}

#[cfg(test)]
mod tests {
    use pm_geometry::Curve;
    use pm_sketch::Sketch;

    use super::super::tests::{ALL_REGIONS, extrude, translate, volumes};
    use super::super::{Translation, TranslationError};
    use super::*;

    /// A sketch `F0` on Top with the entities `entities`.
    fn on_top(entities: &str) -> String {
        format!(
            "var sketch = newSketch(context, id + \"F0\", \
             {{\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])}});\n{entities}\nskSolve(sketch);"
        )
    }

    /// The sketch of the last sketch feature of a translation.
    fn last_sketch(translation: &Translation) -> Sketch {
        translation
            .part
            .current()
            .sketches()
            .last()
            .expect("a sketch")
            .sketch
            .clone()
    }

    /// The fit points of an open spline and its end derivatives, as a program writes them.
    const OPEN: &str = "skFitSpline(sketch, \"E0\", {\"points\": [v(-18.19097250699997, 0) * mm, \
                        v(-24.187998846173286, 7.79613619670272) * mm, v(0, 39.61785510182381) * mm, \
                        v(24.987611919641495, 8.595739491283894) * mm, v(18.99058185517788, 0) * mm, \
                        v(18.59077624976635, 0) * mm], \"startDerivative\": vector(-27.777693633681487, \
                        23.822842444946517) * mm, \"endDerivative\": vector(-35.114794206584364, 0) * mm});";

    #[test]
    fn a_spline_with_end_derivatives_is_the_b_spline_cadfs_builds() {
        let translation = translate(&on_top(OPEN)).expect("translated");
        assert!(translation.result.is_ok(), "{:?}", translation.result.err());
        let sketch = last_sketch(&translation);
        // The spline among the legs of its handles, construction lines.
        let (id, _) = sketch
            .entities()
            .find(|(_, e)| matches!(e.geometry, EntityGeometry::InterpolatingSpline(_)))
            .expect("the spline");
        assert_eq!(
            sketch.entities().count(),
            3,
            "the spline and the legs of its two handles"
        );
        let curve = sketch.entity_curve(id).expect("valid").expect("a curve");
        let Curve::Nurbs(spline) = &curve.curve else {
            panic!("a spline is a NURBS curve, got {:?}", curve.curve);
        };
        // The knots and the control points of the B-spline CADFS exported for this spline, in mm.
        let knots = [
            0.159688105478768,
            0.481601471607036,
            0.802962921056247,
            0.967804814959131,
        ];
        let inner = &spline.knots().knots()[4..8];
        assert!(inner.iter().zip(knots).all(|(a, b)| (a - b).abs() < 1e-12), "{inner:?}");
        let reference = [
            (-18.1909725069999, 0.0),
            (-19.6695615973107, 1.2680748590509),
            (-31.5218205619641, 6.59756385924724),
            (-0.610339950003081, 60.8836229472418),
            (33.454673817213, 8.6532250580118),
            (18.5397888265179, -0.302851388408989),
            (18.9676186821507, 0.0),
            (18.5907762497663, 0.0),
        ];
        assert_eq!(spline.points().len(), reference.len());
        for (p, (x, y)) in spline.points().iter().zip(reference) {
            assert!(
                (p.x - x).abs() < 1e-9 && (p.y - y).abs() < 1e-9,
                "{p:?} against ({x}, {y})"
            );
        }
    }

    #[test]
    fn a_spline_back_to_its_first_point_is_closed_and_bounds_a_region() {
        let closed = "skFitSpline(sketch, \"E0\", {\"points\": [v(0, 0) * mm, v(20, -2) * mm, v(24, 12) * mm, \
                      v(4, 15) * mm, v(0, 0) * mm]});";
        let statements = format!("{}\n{}", on_top(closed), extrude("F1", ALL_REGIONS, 5.0));
        let translation = translate(&statements).expect("translated");
        assert!(translation.result.is_ok(), "{:?}", translation.result.err());
        let state = translation.part.current();
        let entry = state.sketches().last().expect("the sketch");
        let (_, entity) = entry.sketch.entities().next().expect("the spline");
        let EntityGeometry::InterpolatingSpline(spline) = &entity.geometry else {
            panic!("a spline, got {:?}", entity.geometry);
        };
        assert!(spline.is_closed());
        assert_eq!(spline.points.len(), 4, "the first point is not repeated");
        let area = entry.regions[0].loops[0].signed_area();
        assert_eq!(volumes(&translation).len(), 1);
        assert!((volumes(&translation)[0] - 5.0 * area).abs() < 1e-6 * area);
    }

    #[test]
    fn the_points_of_a_spline_are_its_ends_and_its_fit_points_by_index() {
        // A plane parallel to Right through a point of the spline: its origin lies at the x of that point.
        let open = "skFitSpline(sketch, \"E0\", {\"points\": [v(1, 0) * mm, v(4, 3) * mm, v(9, 1) * mm]});";
        for (point, x) in [
            ("E0.start", 1.0),
            ("E0.1.internal", 4.0),
            ("E0.end", 9.0),
            ("E0.2.internal", 9.0),
        ] {
            let statements = format!(
                "{}\ncPlane(context, id + \"F1\", {{\"entities\" : qUnion([sQuery(id + \"F0.wireOp\", VERTEX, \
                 \"{point}\"), qCreatedBy(makeId(\"Right.planeOp\"), FACE)]), \"cplaneType\" : \
                 CPlaneType.PLANE_POINT}});",
                on_top(open)
            );
            let translation = translate(&statements).expect("translated");
            assert!(translation.result.is_ok(), "{point}: {:?}", translation.result.err());
            let frame = translation.part.current().planes().last().expect("the plane").frame;
            assert!((frame.origin().x - x).abs() < 1e-9, "{point}: {:?}", frame.origin());
        }
        let beyond = format!(
            "{}\ncPlane(context, id + \"F1\", {{\"entities\" : qUnion([sQuery(id + \"F0.wireOp\", VERTEX, \
             \"E0.3.internal\"), qCreatedBy(makeId(\"Right.planeOp\"), FACE)]), \"cplaneType\" : \
             CPlaneType.PLANE_POINT}});",
            on_top(open)
        );
        assert!(matches!(translate(&beyond).err(), Some(TranslationError::Query(_))));
    }

    #[test]
    fn a_closed_spline_with_a_derivative_and_an_unknown_key_are_unsupported() {
        let closed = "skFitSpline(sketch, \"E0\", {\"points\": [v(0, 0) * mm, v(20, -2) * mm, v(24, 12) * mm, \
                      v(0, 0) * mm], \"startDerivative\": vector(1, 0) * mm, \"endDerivative\": vector(1, 0) * mm});";
        assert!(matches!(
            translate(&on_top(closed)).err(),
            Some(TranslationError::Unsupported(_))
        ));
        let second = "skFitSpline(sketch, \"E0\", {\"points\": [v(0, 0) * mm, v(20, -2) * mm], \
                      \"startSecondDerivative\": vector(1, 0) * mm});";
        assert!(matches!(
            translate(&on_top(second)).err(),
            Some(TranslationError::Unsupported(_))
        ));
    }
}
