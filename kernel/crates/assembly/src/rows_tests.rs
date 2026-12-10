//! Tests of the equations of mates: the gradient of every measure against central differences, the rows of the case
//! tables, their residuals where the mate holds, and the pairs outside the tables.

use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, TAU};

use pm_features::BasePlane;
use pm_geometric_algorithms::PreparedCurve;
use pm_geometry::{Circle, Curve, Frame, Sphere, Surface};
use pm_numerics::{Box2, LINEAR_RESOLUTION, Transform, Vec2, Vec3, cos, sin, tan};

use crate::element::{ElementForm, ElementKind, MateElement};
use crate::mate::{Alignment, BaseGeometry, MateKind, MateReference, Side};
use crate::motion::Covector;
use crate::pose::Pose;
use crate::rows::{CompileError, Compiled, Feet, Hold, Measure, Offsets, compile, evaluate};

/// The lever of the angular rows of the tests, in mm.
const LEVER: f64 = 7.0;

/// The step of the central differences.
const STEP: f64 = 1e-6;

/// The unit vector along (x, y, z).
fn unit(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z).normalized().expect("not the zero vector")
}

/// An element of `form` at `origin` along `axis`.
fn element(form: ElementForm, origin: Vec3, axis: Vec3) -> MateElement {
    MateElement::new(form, origin, axis, LINEAR_RESOLUTION)
}

/// A point.
fn point(p: Vec3) -> MateElement {
    element(ElementForm::Point, p, Vec3::Z)
}

/// The free surface of the tests: a sphere of radius 4 about the origin, as a surface of no kind of its own.
fn free_surface() -> MateElement {
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let form = ElementForm::Surface {
        surface: Surface::Sphere(Sphere::new(frame, 4.0)),
        region: Box2::new(Vec2::new(0.0, -1.2), Vec2::new(TAU, 1.2)),
        facing: 1.0,
    };
    MateElement::in_frame(form, LINEAR_RESOLUTION).transformed(&placement())
}

/// The free curve of the tests: a circle of radius 3 about the origin, as a curve of no kind of its own.
fn free_curve() -> MateElement {
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let form = ElementForm::Curve {
        curve: Curve::Circle(Circle::new(frame, 3.0)),
        range: (0.0, TAU),
    };
    MateElement::in_frame(form, LINEAR_RESOLUTION).transformed(&placement())
}

/// A proper motion that moves the free elements off the frame of the coordinates.
fn placement() -> Transform {
    Transform::from_rotation(unit(1.0, -2.0, 0.5), 0.8).then(&Transform::from_translation(Vec3::new(0.5, -1.0, 2.0)))
}

/// The feet of the free elements of the tests: the surface's from the middle of its region, the curve prepared.
fn feet() -> Feet {
    let ElementForm::Curve { curve, range } = free_curve().form else {
        unreachable!("the free curve is a curve")
    };
    Feet {
        surface: vec![Vec2::new(1.0, 0.0)],
        curves: vec![PreparedCurve::new(&curve, range.0, range.1)],
    }
}

/// The rows of `measure` between `first` and `second` held at `value`.
fn rows(
    measure: Measure,
    first: &MateElement,
    second: &MateElement,
    value: f64,
    feet: &mut Feet,
) -> Vec<(f64, Covector, Covector)> {
    let mut out = Vec::new();
    evaluate(measure, first, second, LEVER, value, feet, &mut |r, cf, cs| {
        out.push((r, cf, cs))
    });
    out
}

/// `element` moved by the twist (v, ω) for the time `h`: turned about the origin by h·ω, then shifted by h·v.
fn twisted(element: &MateElement, v: Vec3, w: Vec3, h: f64) -> MateElement {
    let turn = if w == Vec3::ZERO {
        Transform::IDENTITY
    } else {
        Transform::from_rotation(w.normalized().expect("not the zero vector"), w.length() * h)
    };
    element.transformed(&turn.then(&Transform::from_translation(v * h)))
}

/// Asserts that the covectors of the rows of `measure` are the derivatives of its residuals by each twist of the
/// first and of the second element, against central differences.
fn assert_gradients(measure: Measure, first: &MateElement, second: &MateElement, value: f64) {
    let mut scratch = feet();
    let analytic = rows(measure, first, second, value, &mut scratch);
    assert_eq!(analytic.len(), measure.rows(), "{measure:?} gives its rows");
    for moving_first in [true, false] {
        for k in 0..6 {
            let mut basis = [0.0; 6];
            basis[k] = 1.0;
            let (v, w) = (
                Vec3::new(basis[0], basis[1], basis[2]),
                Vec3::new(basis[3], basis[4], basis[5]),
            );
            let mut at = |h: f64| {
                let (f, s) = if moving_first {
                    (twisted(first, v, w, h), second.clone())
                } else {
                    (first.clone(), twisted(second, v, w, h))
                };
                rows(measure, &f, &s, value, &mut scratch)
                    .into_iter()
                    .map(|row| row.0)
                    .collect::<Vec<_>>()
            };
            let (plus, minus) = (at(STEP), at(-STEP));
            for (i, (_, cf, cs)) in analytic.iter().enumerate() {
                let c = if moving_first { cf } else { cs };
                let expected = c.v.dot(v) + c.w.dot(w);
                let numeric = (plus[i] - minus[i]) / (2.0 * STEP);
                assert!(
                    (numeric - expected).abs() < 1e-6 * (1.0 + expected.abs()),
                    "{measure:?}, row {i}, {} element, twist {k}: {expected} analytic against {numeric}",
                    if moving_first { "first" } else { "second" }
                );
            }
        }
    }
}

#[test]
fn the_gradient_of_every_measure_is_the_derivative_of_its_residuals_by_both_motions() {
    let p = point(Vec3::new(1.3, -0.7, 2.1));
    let line = element(ElementForm::Line, Vec3::new(0.2, 0.5, -0.3), unit(0.3, -0.4, 0.8));
    for which in [Offsets::Full, Offsets::Across, Offsets::Along] {
        assert_gradients(Measure::Offset(which), &p, &line, 0.4);
    }
    assert_gradients(Measure::Radial, &p, &line, 1.0);
    assert_gradients(Measure::Distance, &p, &point(Vec3::new(-1.0, 0.4, 0.2)), 2.0);
    let other = element(ElementForm::Line, Vec3::new(-0.5, 1.0, 0.7), unit(-0.2, 0.9, 0.3));
    for sign in [1.0, -1.0] {
        assert_gradients(Measure::Turn { sign }, &line, &other, 0.0);
        for complement in [false, true] {
            assert_gradients(Measure::Angle { sign, complement }, &line, &other, 0.6);
        }
    }
    let cone = element(
        ElementForm::Cone { half_angle: 0.4 },
        Vec3::new(0.1, -0.2, -1.0),
        unit(0.1, 0.2, 1.0),
    );
    assert_gradients(Measure::Cone { half_angle: 0.4 }, &p, &cone, 0.0);
    let torus = element(
        ElementForm::Torus { major: 2.5, minor: 0.5 },
        Vec3::new(0.3, 0.1, 0.6),
        unit(0.2, -0.1, 1.0),
    );
    assert_gradients(Measure::Spine { major: 2.5 }, &p, &torus, 0.5);
    // A foot on the surface is stationary, so the rows are exact wherever the foot is found.
    assert_gradients(
        Measure::Surface { foot: 0 },
        &point(Vec3::new(3.0, 2.5, 4.0)),
        &free_surface(),
        0.0,
    );
    let frame = |axis: Vec3, angle: f64, at: Vec3| {
        MateElement::whole().transformed(&Transform::from_rotation(axis, angle).then(&Transform::from_translation(at)))
    };
    assert_gradients(
        Measure::Frames,
        &frame(unit(1.0, 2.0, -0.5), 0.9, Vec3::X),
        &frame(unit(-0.3, 0.1, 1.0), 0.4, Vec3::Y),
        0.0,
    );
}

#[test]
fn the_rows_of_a_curve_have_their_gradient_where_the_point_lies_on_it() {
    let curve = free_curve();
    let on = curve.from_frame(Vec3::new(3.0 * 0.6, 3.0 * 0.8, 0.0));
    assert_gradients(Measure::Curve { curve: 0 }, &point(on), &curve, 0.0);
    let off = rows(
        Measure::Curve { curve: 0 },
        &point(on + curve.axis * 0.5),
        &curve,
        0.0,
        &mut feet(),
    );
    let distance = Vec2::new(off[0].0, off[1].0).length();
    assert!(
        (distance - 0.5).abs() < 1e-12,
        "the rows measure the offset from the curve, {distance}"
    );
}

#[test]
fn the_turn_has_its_gradient_where_the_directions_agree_and_at_both_signs() {
    let line = element(ElementForm::Line, Vec3::new(0.2, 0.5, -0.3), unit(0.3, -0.4, 0.8));
    let same = element(ElementForm::Line, Vec3::new(1.0, 0.0, 0.0), line.axis);
    let opposed = element(ElementForm::Line, Vec3::new(1.0, 0.0, 0.0), -line.axis);
    assert_gradients(Measure::Turn { sign: 1.0 }, &line, &same, 0.0);
    assert_gradients(Measure::Turn { sign: -1.0 }, &line, &opposed, 0.0);
    for (r, _, _) in rows(Measure::Turn { sign: 1.0 }, &line, &same, 0.0, &mut feet()) {
        assert_eq!(r, 0.0, "aligned directions have no turn");
    }
}

#[test]
fn the_turn_of_opposed_directions_is_a_half_turn_across_with_a_gradient_towards_the_first_direction_across() {
    let line = element(ElementForm::Line, Vec3::ZERO, Vec3::Z);
    let opposed = element(ElementForm::Line, Vec3::X, -Vec3::Z);
    let out = rows(Measure::Turn { sign: 1.0 }, &line, &opposed, 0.0, &mut feet());
    let rho = Vec2::new(out[0].0, out[1].0).length() / LEVER;
    assert!((rho - std::f64::consts::PI).abs() < 1e-12, "a half turn, {rho}");
    // A turn of the first direction against Jᵀ·r, the direction of steepest descent, lowers the residual.
    let descent = out.iter().fold(Vec3::ZERO, |sum, (r, cf, _)| sum + cf.w * *r);
    let turned = twisted(&line, Vec3::ZERO, -descent.normalized().expect("a gradient"), 1e-3);
    let after = rows(Measure::Turn { sign: 1.0 }, &turned, &opposed, 0.0, &mut feet());
    let norm = Vec2::new(after[0].0, after[1].0).length();
    assert!(norm < rho * LEVER, "the residual falls, {norm} from {}", rho * LEVER);
}

/// A reference that the case tables do not read.
fn anywhere() -> MateReference {
    MateReference::Assembly(BaseGeometry::Origin)
}

/// The kinds of mate of the tests by name, with `value` their distance or angle.
fn kind(name: &str, value: f64) -> MateKind {
    let (a, b) = (anywhere(), anywhere());
    match name {
        "coincident" => MateKind::Coincident { a, b },
        "concentric" => MateKind::Concentric { a, b },
        "parallel" => MateKind::Parallel { a, b },
        "perpendicular" => MateKind::Perpendicular { a, b },
        "tangent" => MateKind::Tangent { a, b },
        "distance" => MateKind::Distance { a, b, distance: value },
        "angle" => MateKind::Angle { a, b, angle: value },
        "lock" => MateKind::Lock {
            a,
            b,
            relative: Pose::IDENTITY,
        },
        _ => unreachable!("a kind of the tests"),
    }
}

/// The number of equations of a compiled mate.
fn equations(compiled: &Compiled) -> usize {
    compiled
        .terms
        .iter()
        .filter(|t| matches!(t.hold, Hold::At(_)))
        .map(|t| t.measure.rows())
        .sum()
}

/// The residuals of the equations of `compiled` between `a` and `b`.
fn residuals(compiled: &Compiled, a: &MateElement, b: &MateElement) -> Vec<f64> {
    let mut scratch = feet();
    let mut out = Vec::new();
    for term in &compiled.terms {
        let Hold::At(value) = term.hold else { continue };
        let (first, second) = if term.a_first { (a, b) } else { (b, a) };
        evaluate(
            term.measure,
            first,
            second,
            compiled.lever,
            value,
            &mut scratch,
            &mut |r, _, _| out.push(r),
        );
    }
    out
}

/// A case of the tables: a mate between two elements placed so that it holds, and its number of equations.
struct Case {
    name: &'static str,
    kind: MateKind,
    alignment: Option<Alignment>,
    side: Option<Side>,
    a: MateElement,
    b: MateElement,
    equations: usize,
}

/// The cases: per kind of mate each pair of its tables, placed where the mate holds.
fn cases() -> Vec<Case> {
    let o = Vec3::new(0.4, -0.3, 1.2);
    let d = unit(0.2, 0.3, 1.0);
    let base = element(ElementForm::Line, o, d);
    let (x, y) = (base.across[0], base.across[1]);
    let (alpha, angle) = (0.35, 0.6);
    let at = |form: ElementForm, origin: Vec3, axis: Vec3| element(form, origin, axis);
    let line = |origin: Vec3, axis: Vec3| at(ElementForm::Line, origin, axis);
    let plane = |origin: Vec3, normal: Vec3| at(ElementForm::Plane, origin, normal);
    let cylinder = |radius: f64, origin: Vec3, axis: Vec3| at(ElementForm::Cylinder { radius }, origin, axis);
    let sphere = |radius: f64, origin: Vec3| at(ElementForm::Sphere { radius }, origin, Vec3::Z);
    let circle = |radius: f64, origin: Vec3, axis: Vec3| at(ElementForm::Circle { radius }, origin, axis);
    let cone = |origin: Vec3, axis: Vec3| at(ElementForm::Cone { half_angle: alpha }, origin, axis);
    let torus = |origin: Vec3, axis: Vec3| at(ElementForm::Torus { major: 5.0, minor: 1.0 }, origin, axis);
    let case = |name, kind, a, b, equations| Case {
        name,
        kind,
        alignment: None,
        side: None,
        a,
        b,
        equations,
    };
    let (tilted, elevated) = (d * cos(angle) + x * sin(angle), x * cos(angle) + d * sin(angle));
    let k = |name: &str| kind(name, 0.0);
    let mut cases = vec![
        case("point on point", k("coincident"), point(o), point(o), 3),
        case("point on line", k("coincident"), point(o + d * 3.0), line(o, d), 2),
        case("line through point", k("coincident"), line(o, d), point(o + d * 3.0), 2),
        case(
            "point on plane",
            k("coincident"),
            point(o + x * 2.0 - y),
            plane(o, d),
            1,
        ),
        case(
            "point on cylinder",
            k("coincident"),
            point(o + d * 4.0 + x * 2.0),
            cylinder(2.0, o, d),
            1,
        ),
        case(
            "point on sphere",
            k("coincident"),
            point(o + unit(1.0, 2.0, -1.0) * 3.0),
            sphere(3.0, o),
            1,
        ),
        case(
            "point on cone",
            k("coincident"),
            point(o + d * 2.0 + x * (2.0 * tan(alpha))),
            cone(o, d),
            1,
        ),
        case(
            "point on torus",
            k("coincident"),
            point(o + x * (5.0 + cos(angle)) + d * sin(angle)),
            torus(o, d),
            1,
        ),
        case("line on line", k("coincident"), line(o + d, d), line(o, d), 4),
        case("line in plane", k("coincident"), line(o + x, y), plane(o, d), 2),
        case(
            "line on cylinder",
            k("coincident"),
            line(o + x * 2.0, d),
            cylinder(2.0, o, d),
            3,
        ),
        case(
            "line on cone",
            k("coincident"),
            line(o, d * cos(alpha) + x * sin(alpha)),
            cone(o, d),
            3,
        ),
        case("plane on plane", k("coincident"), plane(o + x, d), plane(o, d), 3),
        case(
            "circle on circle",
            k("coincident"),
            circle(2.0, o, d),
            circle(2.0, o, d),
            5,
        ),
        case(
            "cylinder on cylinder",
            k("coincident"),
            cylinder(2.0, o + d, d),
            cylinder(2.0, o, d),
            4,
        ),
        case("sphere on sphere", k("coincident"), sphere(3.0, o), sphere(3.0, o), 3),
        case("cone on cone", k("coincident"), cone(o, d), cone(o, d), 5),
        case(
            "circle as a plane",
            k("coincident"),
            circle(2.0, o + x, d),
            plane(o, d),
            3,
        ),
        case(
            "circle as a line",
            k("coincident"),
            circle(2.0, o + d, d),
            line(o, d),
            4,
        ),
        case("circle as a point", k("coincident"), circle(2.0, o, d), point(o), 3),
        case(
            "circle as an axis on a cylinder",
            k("coincident"),
            circle(1.0, o + x * 2.0, d),
            cylinder(2.0, o, d),
            3,
        ),
        case(
            "circle as a point on a sphere",
            k("coincident"),
            circle(1.0, o + x * 3.0, d),
            sphere(3.0, o),
            1,
        ),
        case(
            "point on a free surface",
            k("coincident"),
            point(Vec3::ZERO),
            free_surface(),
            1,
        ),
        case(
            "point on a free curve",
            k("coincident"),
            point(Vec3::ZERO),
            free_curve(),
            2,
        ),
        case("axes", k("concentric"), cylinder(1.0, o + d, d), cylinder(3.0, o, d), 4),
        case(
            "circle on a cone's axis",
            k("concentric"),
            circle(1.0, o + d, d),
            cone(o, d),
            4,
        ),
        case("centres", k("concentric"), sphere(1.0, o), circle(2.0, o, d), 3),
        case(
            "point on an axis",
            k("concentric"),
            point(o + d * 2.0),
            cylinder(1.0, o, d),
            2,
        ),
        case(
            "axis through a point",
            k("concentric"),
            line(o, d),
            sphere(2.0, o + d * 2.0),
            2,
        ),
        case("parallel planes", k("parallel"), plane(o + x * 3.0, d), plane(o, d), 2),
        case(
            "line parallel to a plane",
            k("parallel"),
            line(o + d * 3.0, x),
            plane(o, d),
            1,
        ),
        case(
            "plane parallel to a line",
            k("parallel"),
            plane(o, d),
            line(o + d * 3.0, y),
            1,
        ),
        case(
            "perpendicular planes",
            k("perpendicular"),
            plane(o + d, x),
            plane(o, d),
            1,
        ),
        case(
            "line along a normal",
            k("perpendicular"),
            line(o + x, d),
            plane(o, d),
            2,
        ),
        case(
            "angle of planes",
            kind("angle", angle),
            plane(o + x, tilted),
            plane(o, d),
            1,
        ),
        case(
            "elevation of a line",
            kind("angle", angle),
            line(o + x, elevated),
            plane(o, d),
            1,
        ),
        case("angle 0 is the turn", kind("angle", 0.0), line(o + x, d), line(o, d), 2),
        case(
            "points at a distance",
            kind("distance", 4.0),
            point(o + x * 4.0),
            point(o),
            1,
        ),
        case("points at 0", kind("distance", 0.0), point(o), point(o), 3),
        case(
            "point from a line",
            kind("distance", 4.0),
            point(o + d + y * 4.0),
            line(o, d),
            1,
        ),
        case(
            "point from a plane",
            kind("distance", 4.0),
            point(o + x + d * 4.0),
            plane(o, d),
            1,
        ),
        case(
            "parallel lines",
            kind("distance", 4.0),
            line(o + x * 4.0 + d, d),
            line(o, d),
            3,
        ),
        case("lines at 0", kind("distance", 0.0), line(o + d, d), line(o, d), 4),
        case(
            "line above a plane",
            kind("distance", 4.0),
            line(o + d * 4.0, y),
            plane(o, d),
            2,
        ),
        case(
            "planes at a distance",
            kind("distance", 4.0),
            plane(o + d * 4.0, d),
            plane(o, d),
            3,
        ),
        case(
            "point from a cylinder's axis",
            kind("distance", 4.0),
            point(o + x * 4.0),
            cylinder(1.0, o, d),
            1,
        ),
        case(
            "spheres' centres",
            kind("distance", 4.0),
            sphere(1.0, o + y * 4.0),
            sphere(2.0, o),
            1,
        ),
        case(
            "plane on a cylinder",
            k("tangent"),
            plane(o + x * 2.0, -x),
            cylinder(2.0, o, d),
            2,
        ),
        case(
            "cylinder on a plane",
            k("tangent"),
            cylinder(2.0, o, d),
            plane(o - x * 2.0, x),
            2,
        ),
        case(
            "plane on a sphere",
            k("tangent"),
            plane(o + y * 3.0, -y),
            sphere(3.0, o),
            1,
        ),
        case(
            "plane on a cone",
            k("tangent"),
            plane(o, x * cos(alpha) + d * sin(alpha)),
            cone(o, d),
            2,
        ),
        case("plane on a torus", k("tangent"), plane(o - d, d), torus(o, d), 3),
        case(
            "cylinders outside",
            k("tangent"),
            cylinder(1.0, o + x * 3.0, d),
            cylinder(2.0, o, d),
            3,
        ),
        case(
            "cylinder and sphere",
            k("tangent"),
            cylinder(1.0, o, d),
            sphere(2.0, o + x * 3.0 + d),
            1,
        ),
        case(
            "spheres outside",
            k("tangent"),
            sphere(1.0, o + y * 3.0),
            sphere(2.0, o),
            1,
        ),
        case(
            "line on a cylinder",
            k("tangent"),
            line(o + x * 2.0, d),
            cylinder(2.0, o, d),
            3,
        ),
        case(
            "point on a free surface",
            k("tangent"),
            point(Vec3::ZERO),
            free_surface(),
            1,
        ),
        case(
            "sphere on a free surface",
            k("tangent"),
            sphere(1.0, Vec3::ZERO),
            free_surface(),
            1,
        ),
        case("frames", k("lock"), MateElement::whole(), MateElement::whole(), 6),
    ];
    // The free elements: the points placed on them, the sphere off the surface by its radius.
    let surface = free_surface();
    let on_surface = surface.from_frame(unit(1.0, 1.0, 0.5) * 4.0);
    let on_curve = free_curve().from_frame(Vec3::new(0.0, 3.0, 0.0));
    for c in &mut cases {
        match c.name {
            "point on a free surface" => c.a = point(on_surface),
            "point on a free curve" => c.a = point(on_curve),
            "sphere on a free surface" => {
                let outward = (on_surface - surface.origin).normalized().expect("off the centre");
                c.a = sphere(1.0, on_surface + outward);
            }
            _ => {}
        }
    }
    let mut anti = case("anti-aligned planes", k("coincident"), plane(o + x, -d), plane(o, d), 3);
    anti.alignment = Some(Alignment::AntiAligned);
    let mut below = case(
        "point below a plane",
        kind("distance", 4.0),
        point(o - d * 4.0),
        plane(o, d),
        1,
    );
    below.side = Some(Side::Negative);
    let mut inside = case(
        "cylinders inside",
        k("tangent"),
        cylinder(1.0, o + x, d),
        cylinder(2.0, o, d),
        3,
    );
    inside.side = Some(Side::Negative);
    let mut opposite = case(
        "angle π is the turn back",
        kind("angle", std::f64::consts::PI),
        plane(o, -d),
        plane(o, d),
        2,
    );
    opposite.alignment = Some(Alignment::Aligned);
    cases.extend([anti, below, inside, opposite]);
    cases
}

#[test]
fn every_case_of_the_tables_has_its_equations_and_they_hold_where_the_mate_holds() {
    for case in cases() {
        let compiled = compile(&case.kind, case.alignment, case.side, None, &case.a, &case.b, LEVER)
            .unwrap_or_else(|error| panic!("{}: {error:?}", case.name));
        assert_eq!(equations(&compiled), case.equations, "{}: {compiled:?}", case.name);
        for r in residuals(&compiled, &case.a, &case.b) {
            assert!(r.abs() < 1e-9, "{}: the residual {r} where the mate holds", case.name);
        }
    }
}

#[test]
fn the_equations_of_every_case_grow_where_the_first_element_moves_off() {
    for case in cases() {
        let compiled = compile(&case.kind, case.alignment, case.side, None, &case.a, &case.b, LEVER).expect("compiles");
        // A motion of the first element that every mate of the tables feels: a shift along and across, a turn.
        let moved = twisted(&case.a, Vec3::new(0.3, -0.2, 0.5), Vec3::new(0.2, 0.1, -0.3), 1e-3);
        let largest = residuals(&compiled, &moved, &case.b)
            .into_iter()
            .fold(0.0_f64, |m, r| m.max(r.abs()));
        assert!(largest > 1e-5, "{}: the residual {largest} after a motion", case.name);
        assert!(
            largest < 1e-2,
            "{}: the residual {largest} is of the order of the motion",
            case.name
        );
    }
}

#[test]
fn pairs_outside_the_tables_are_unsupported() {
    let plane = element(ElementForm::Plane, Vec3::ZERO, Vec3::Z);
    let cylinder = element(ElementForm::Cylinder { radius: 1.0 }, Vec3::ZERO, Vec3::Z);
    let p = point(Vec3::ZERO);
    let whole = MateElement::whole();
    for (name, a, b) in [
        ("coincident", &plane, &cylinder),
        ("concentric", &plane, &cylinder),
        ("parallel", &p, &plane),
        ("tangent", &p, &plane),
        ("distance", &plane, &free_surface()),
        ("coincident", &whole, &plane),
    ] {
        assert!(
            matches!(
                compile(&kind(name, 1.0), None, None, None, a, b, LEVER),
                Err(CompileError::Unsupported(..))
            ),
            "{name} of {:?} and {:?}",
            a.kind(),
            b.kind()
        );
    }
    assert_eq!(whole.kind(), ElementKind::Occurrence);
}

#[test]
fn round_elements_to_coincide_need_equal_radii_and_an_elevation_is_at_most_a_right_angle() {
    let a = element(ElementForm::Cylinder { radius: 2.0 }, Vec3::ZERO, Vec3::Z);
    let b = element(ElementForm::Cylinder { radius: 2.5 }, Vec3::X, Vec3::Z);
    assert_eq!(
        compile(&kind("coincident", 0.0), None, None, None, &a, &b, LEVER),
        Err(CompileError::RadiiDiffer(2.0, 2.5))
    );
    let line = element(ElementForm::Line, Vec3::ZERO, Vec3::X);
    let plane = MateElement::of_base(BaseGeometry::Plane(BasePlane::Top));
    assert_eq!(
        compile(&kind("angle", 2.0), None, None, None, &line, &plane, LEVER),
        Err(CompileError::AngleOutOfRange(2.0))
    );
    assert!(compile(&kind("angle", 2.0), None, None, None, &plane, &plane, LEVER).is_ok());
}

#[test]
fn limits_hold_a_range_on_the_side_of_the_mate_and_never_compile_to_the_norm() {
    let p = point(Vec3::ZERO);
    let plane = element(ElementForm::Plane, Vec3::ZERO, Vec3::Z);
    let held = |side, a: &MateElement, b: &MateElement| {
        compile(&kind("distance", 0.0), None, side, Some((0.0, 3.0)), a, b, LEVER)
            .expect("compiles")
            .terms
    };
    assert_eq!(held(None, &p, &plane)[0].hold, Hold::Within(0.0, 3.0));
    assert_eq!(held(Some(Side::Negative), &p, &plane)[0].hold, Hold::Within(-3.0, 0.0));
    let terms = held(None, &p, &point(Vec3::X));
    assert_eq!(
        (terms[0].measure, terms[0].hold),
        (Measure::Distance, Hold::Within(0.0, 3.0))
    );
    let angle = compile(
        &kind("angle", 0.0),
        None,
        None,
        Some((0.0, FRAC_PI_4)),
        &plane,
        &plane,
        LEVER,
    )
    .expect("compiles");
    assert_eq!(
        angle.terms[0].measure,
        Measure::Angle {
            sign: 1.0,
            complement: false
        },
        "a range of angles is the angle, also from 0"
    );
    assert_eq!(angle.terms[0].hold, Hold::Within(0.0, FRAC_PI_4));
    let elevation = compile(
        &kind("angle", FRAC_PI_2),
        None,
        None,
        None,
        &element(ElementForm::Line, Vec3::ZERO, Vec3::Z),
        &plane,
        LEVER,
    )
    .expect("compiles");
    assert_eq!(
        elevation.terms[0].measure,
        Measure::Turn { sign: 1.0 },
        "a line at the elevation of a right angle is along the normal: the turn"
    );
}
