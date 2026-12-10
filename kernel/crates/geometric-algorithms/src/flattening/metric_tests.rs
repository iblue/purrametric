//! Tests of the metric of the sketch on a flattening: the flat's own on a patch that unrolls, the metric of the Face on
//! a strained one, continuous across the boundary, its derivatives, and its turns.

use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::sync::Arc;

use pm_geometry::{Frame, MetricForm, MetricLength, PlaneMetric, Surface, SurfaceEval, SymmetricForm2};
use pm_numerics::{CONSTRAINT_RESOLUTION, QuadratureTarget, TENTH, Vec2, Vec3};

use super::tests::{cylinder_band, lane, torus_band};
use super::*;

/// The largest difference of the entries of two forms.
fn apart(a: &SymmetricForm2, b: &SymmetricForm2) -> f64 {
    let d = [a.xx - b.xx, a.xy - b.xy, a.yy - b.yy];
    d.iter().fold(0.0, |m: f64, x| m.max(x.abs()))
}

/// A cap of the sphere of radius 10 around its north pole, down to 0.5 rad from it, laid flat from its middle.
fn cap() -> (Arc<Flattening>, Surface) {
    let sphere = Surface::Sphere(pm_geometry::Sphere::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        10.0,
    ));
    let patch = FlatPatch {
        surface: sphere.clone(),
        against: false,
        loops: vec![vec![lane(Vec2::new(0.0, FRAC_PI_2 - 0.5), Vec2::X, TAU, false, None)]],
        winds: Some(0),
    };
    let origin = FlatOrigin {
        patch: 0,
        uv: Vec2::new(1.0, FRAC_PI_2 - 0.25),
    };
    (
        Arc::new(Flattening::new(vec![patch], Vec::new(), origin).expect("the cap lies flat")),
        sphere,
    )
}

/// The derivatives of `metric` at `p` against central difference quotients of its form.
fn assert_derivatives(metric: &FacesMetric, p: Vec2, tol: f64) {
    let h = 1e-6;
    let form = metric.form(p);
    let quotient = |d: Vec2| {
        let (a, b) = (metric.form(p + d).value, metric.form(p - d).value);
        a.plus(&b.scaled(-1.0)).scaled(0.5 / h)
    };
    let (x, y) = (quotient(Vec2::new(h, 0.0)), quotient(Vec2::new(0.0, h)));
    assert!(
        apart(&form.by_x, &x) < tol,
        "∂/∂x at {p:?}: {:?} against {x:?}",
        form.by_x
    );
    assert!(
        apart(&form.by_y, &y) < tol,
        "∂/∂y at {p:?}: {:?} against {y:?}",
        form.by_y
    );
}

#[test]
fn on_a_patch_that_unrolls_the_metric_is_the_flats_own() {
    let flat = Arc::new(cylinder_band(0.3));
    let metric = FacesMetric::new(flat.clone());
    for p in [Vec2::new(0.5, 1.0), Vec2::new(-3.0, 0.5), Vec2::new(2.0, 1.5)] {
        let form = metric.form(p);
        assert!(apart(&form.value, &SymmetricForm2::IDENTITY) < 1e-9, "{p:?}: {form:?}");
        assert!(apart(&form.by_x, &SymmetricForm2::ZERO) < 1e-7 && apart(&form.by_y, &SymmetricForm2::ZERO) < 1e-7);
    }
}

#[test]
fn on_a_strained_patch_a_length_in_the_metric_is_the_length_of_its_image_on_the_face() {
    let (flat, sphere) = cap();
    let metric = FacesMetric::new(flat.clone());
    // A segment across the cap, passing the image of the pole at about 0.56: its length in the metric against the
    // length of its image on the sphere, summed over fine chords.
    let pole = flat.point(0, Vec2::new(0.0, FRAC_PI_2));
    let (a, b) = (pole + Vec2::new(-3.0, 1.0), pole + Vec2::new(2.5, -2.0));
    let measured = metric
        // To a tenth of the resolution of a sketch, as a solve asks of a length.
        .length_of_segment(a, b, QuadratureTarget::absolute(CONSTRAINT_RESOLUTION / TENTH))
        .expect("integrated");
    let steps = 20_000;
    let image = |t: f64| {
        let place = flat.place_of(a + (b - a) * t, None).expect("on the cap");
        assert!(place.on_patch);
        sphere.eval(place.uv.x, place.uv.y)
    };
    let on_face: f64 = (0..steps)
        .map(|k| image(k as f64 / steps as f64).dist(image((k + 1) as f64 / steps as f64)))
        .sum();
    // The chords fall short of the arcs by their sag, of the second order in the step: below 1e-7 here.
    assert!(
        (measured.length - on_face).abs() < 1e-6,
        "{} against {on_face}",
        measured.length
    );
    // Strained, so not the length in the flat.
    assert!((measured.length - (b - a).length()).abs() > 1e-4);
    for p in [a, b, pole + Vec2::new(0.4, 0.3), pole + Vec2::new(-4.0, -1.0)] {
        assert_derivatives(&metric, p, 1e-6);
    }
}

#[test]
fn beyond_a_strained_patch_the_metric_fades_into_the_flats_own_continuously() {
    let (flat, _) = cap();
    let metric = FacesMetric::new(flat.clone());
    // The rim of the cap in the flat lies at about 5 from the pole's image; outward along a ray from it.
    let pole = flat.point(0, Vec2::new(0.0, FRAC_PI_2));
    let direction = Vec2::new(0.6, 0.8);
    let at = |r: f64| pole + direction * r;
    let rim = (0..2000)
        .map(|k| 4.0 + 2.0 * k as f64 / 2000.0)
        .find(|&r| !flat.place_of(at(r), None).is_some_and(|place| place.on_patch))
        .expect("the rim is crossed");
    // Just inside and just outside the boundary the forms agree; across the band they reach the flat's own.
    let (inside, outside) = (metric.form(at(rim - 1e-7)), metric.form(at(rim + 1e-7)));
    assert!(apart(&inside.value, &outside.value) < 1e-6, "{inside:?} {outside:?}");
    let far = metric.form(at(rim + 3.0));
    assert_eq!(far, MetricForm::FLAT);
    // In the band its derivatives are those of the faded form.
    for r in [rim + 0.1, rim + 0.3] {
        assert_derivatives(&metric, at(r), 1e-5);
    }
}

#[test]
fn on_another_turn_the_metric_is_that_of_the_main_turn_turned() {
    let origin = FlatOrigin {
        patch: 0,
        uv: Vec2::new(0.8, PI),
    };
    let flat = Arc::new(Flattening::new(vec![torus_band(FRAC_PI_2)], Vec::new(), origin).expect("the band lies flat"));
    let r = flat.turns().motion().expect("the band goes around");
    let metric = FacesMetric::new(flat.clone());
    let p = flat.point(0, Vec2::new(0.5, 2.0));
    let (here, there) = (metric.form(p), metric.form(r.apply(p)));
    let back = r.inverse();
    let columns = [back.apply_vector(Vec2::X), back.apply_vector(Vec2::Y)];
    assert!(
        apart(&there.value, &here.value.pulled(columns)) < 1e-9,
        "{here:?} {there:?}"
    );
    assert!(apart(&there.by_x, &here.along(columns[0]).pulled(columns)) < 1e-7);
}
