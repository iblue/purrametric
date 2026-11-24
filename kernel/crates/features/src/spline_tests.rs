//! Tests of the features on regions bounded by splines through fit points: extruded, revolved and as a planar sheet,
//! measured against the integrals of the spline.

use std::f64::consts::{PI, TAU};

use pm_geometry::{CubicEnds, CurveEval, Surface};
use pm_naming::{NameBody, Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, Quadrature, Vec3};
use pm_sketch::{EntityGeometry, InterpolatingSplineEntity, LineEntity, SketchEdit};

use pm_analysis::prelude::*;

use crate::planar_tests::{last, new_part, planar};
use crate::prelude::*;
use crate::tests::{created, extrude_with, region_reference, sketch_on};
use crate::{
    BasePlane, EndCondition, ExtrudeExtent, Feature, Part, PlaneChoice, ProfileResult, RevolveExtent, RevolveFeature,
    ToolOperation,
};

/// The fit points of an arch from (0, 0) over (3, 4) and (7, 3) to (10, 0).
const ARCH: [(f64, f64); 4] = [(0.0, 0.0), (3.0, 4.0), (7.0, 3.0), (10.0, 0.0)];

/// The edits of the arch (points 0–3, the spline 4) with natural ends and the line back from its end to its start
/// (edit 5): one region above the x axis.
fn arch() -> Vec<SketchEdit> {
    let mut edits: Vec<SketchEdit> = ARCH
        .iter()
        .map(|&(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        })
        .collect();
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
            points: (0..ARCH.len()).map(created).collect(),
            ends: CubicEnds::Open([None, None]),
            nodes: None,
        }),
        construction: false,
    });
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(ARCH.len() - 1),
            end: created(0),
        }),
        construction: false,
    });
    edits
}

/// ∫ f(x, y) dx along the curve of the spline of the sketch at `at` (Top: x and y of the world), by quadrature.
fn along_spline(part: &Part, at: usize, f: impl Fn(f64, f64) -> f64) -> f64 {
    let state = part.state_after(at).expect("computed");
    let entry = state.sketches().last().expect("a sketch");
    let (id, _) = entry
        .sketch
        .entities()
        .find(|(_, e)| matches!(e.geometry, EntityGeometry::InterpolatingSpline(_)))
        .expect("a spline");
    let curve = entry.sketch.entity_curve(id).expect("valid").expect("a curve");
    let integrand = |t: f64| {
        let d = curve.curve.derivatives(t, 1);
        f(d.at(0).x, d.at(0).y) * d.at(1).x
    };
    Quadrature::integrate(integrand, curve.t0, curve.t1, 1e-12).expect("a smooth integrand")
}

#[test]
fn a_region_bounded_by_a_spline_extrudes_to_its_area_times_the_depth() {
    let mut part = new_part();
    let sketch = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &arch());
    let at = extrude_with(
        &mut part,
        sketch,
        ExtrudeExtent::OneSide(EndCondition::Blind(4.0)),
        false,
    )
    .expect("the arch extrudes");
    // The area under the arch: ∫ y dx along it, as it runs from x = 0 to x = 10 over the region.
    let area = along_spline(&part, sketch, |_, y| y);
    let state = last(&part);
    let body = state.world().body(state.bodies()[0]);
    let volume = body.mass_properties(LINEAR_RESOLUTION).expect("converges").volume;
    assert!(
        (volume - 4.0 * area).abs() < 1e-6 * volume,
        "{volume} against {}",
        4.0 * area
    );
    // The side face of the spline is named after it and lies on the extrusion of its curve.
    let feature = part.features()[at].name().clone();
    let spline = state
        .world()
        .faces()
        .iter()
        .find(|(_, f)| {
            matches!(f.name().body(), NameBody::Created { creator, role: Token::Side, .. } if *creator == feature)
                && f.name().to_text().contains("InterpolatingSpline")
        })
        .map(|(_, f)| f.surface().clone())
        .expect("the side face of the spline");
    assert!(matches!(spline, Surface::Extrusion(_)), "{spline:?}");
}

#[test]
fn a_closed_spline_extrudes_into_a_cylinder_of_its_shape() {
    let points = [(0.0, 0.0), (6.0, -1.0), (8.0, 4.0), (3.0, 7.0), (-2.0, 4.0)];
    let mut edits: Vec<SketchEdit> = points
        .iter()
        .map(|&(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        })
        .collect();
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
            points: (0..points.len()).map(created).collect(),
            ends: CubicEnds::Closed,
            nodes: None,
        }),
        construction: false,
    });
    let mut part = new_part();
    let sketch = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &edits);
    extrude_with(&mut part, sketch, ExtrudeExtent::Symmetric(3.0), false).expect("the closed spline extrudes");
    // A closed curve run counterclockwise encloses −∮ y dx.
    let area = -along_spline(&part, sketch, |_, y| y);
    assert!(area > 0.0);
    let state = last(&part);
    let body = state.world().body(state.bodies()[0]);
    let volume = body.mass_properties(LINEAR_RESOLUTION).expect("converges").volume;
    assert!(
        (volume - 3.0 * area).abs() < 1e-6 * volume,
        "{volume} against {}",
        3.0 * area
    );
}

/// Revolves the only region of a sketch about the first line of it by `angle` into a new body of a new part; the part
/// and the index of the sketch.
fn revolved(edits: &[SketchEdit], angle: f64) -> (Part, usize) {
    let mut part = new_part();
    let sketch = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), edits);
    let axis = {
        let state = part.state_after(sketch).expect("computed");
        let entry = state.sketches().last().expect("a sketch");
        let (_, line) = entry
            .sketch
            .entities()
            .find(|(_, e)| matches!(e.geometry, EntityGeometry::Line(_)))
            .expect("the line");
        Reference::new(state, line.name.clone()).expect("the line exists")
    };
    let name = part.new_feature_name(Token::Revolve);
    let at = part.insert(Feature::Revolve(RevolveFeature::new(
        name,
        vec![region_reference(&part, sketch, 0)],
        axis,
        RevolveExtent::OneSide(angle),
        false,
        ProfileResult::Solid(ToolOperation::NewBody),
    )));
    part.regenerate(at).expect("the region revolves");
    (part, sketch)
}

#[test]
fn a_region_bounded_by_a_spline_revolves_about_its_line_with_poles_at_the_ends_of_the_spline() {
    // The ends of the arch lie on its line, the axis: the surface of the spline closes at both poles. Its solid about
    // the x axis: π ∫ y² dx over x from 0 to 10, along the arch; a half turn half of it.
    for (angle, share) in [(TAU, 1.0), (PI, 0.5)] {
        let (part, sketch) = revolved(&arch(), angle);
        let expected = share * PI * along_spline(&part, sketch, |_, y| y * y);
        let state = last(&part);
        let body = state.world().body(state.bodies()[0]);
        let volume = body.mass_properties(LINEAR_RESOLUTION).expect("converges").volume;
        assert!((volume - expected).abs() < 1e-6 * volume, "{volume} against {expected}");
    }
}

#[test]
fn the_half_of_a_spline_trimmed_at_its_axis_revolves_to_the_solid_of_the_spline() {
    // A natural spline over the axis x = 0, trimmed there to its right half, and the corner (0, 0) to close the profile.
    let mut edits: Vec<SketchEdit> = [(-30.0, 0.0), (0.0, 30.0), (30.0, 0.0), (0.0, 0.0)]
        .iter()
        .map(|&(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        })
        .collect();
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
            points: (0..3).map(created).collect(),
            ends: CubicEnds::Open([None, None]),
            nodes: None,
        }),
        construction: false,
    });
    for (start, end) in [(3, 1), (2, 3)] {
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(start),
                end: created(end),
            }),
            construction: false,
        });
    }
    edits.push(SketchEdit::Trim {
        entity: created(4),
        pick: Vec3::new(-15.0, 20.6, 0.0),
    });
    let (part, _) = revolved(&edits, TAU);
    let state = last(&part);
    let body = state.world().body(state.bodies()[0]);
    let volume = body.mass_properties(LINEAR_RESOLUTION).expect("converges").volume;
    // With v = 1 − x / 30 the right half is y = 30 (1.5 v − 0.5 v³), so 2π ∫ x y dx = 2π · 30³ · 0.225.
    let expected = TAU * 27_000.0 * 0.225;
    assert!(
        (volume - expected).abs() < 1e-6 * expected,
        "{volume} against {expected}"
    );
}

#[test]
fn a_region_bounded_by_a_spline_is_a_planar_sheet_of_its_area() {
    let mut part = new_part();
    let sketch = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &arch());
    let region = region_reference(&part, sketch, 0);
    planar(&mut part, vec![region]).expect("the arch is a sheet");
    let area = along_spline(&part, sketch, |_, y| y);
    let state = last(&part);
    let body = state.world().body(*state.bodies().last().expect("a sheet"));
    let measured = body.area(LINEAR_RESOLUTION).expect("converges");
    assert!((measured - area).abs() < 1e-6 * area, "{measured} against {area}");
}
