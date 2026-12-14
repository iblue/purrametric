//! Tests of what the solver of an old sketch held as constraints of the kernel: small solved old sketches, translated,
//! and the constraints of the sketch of the kernel read back.

use pm_features::Feature;
use pm_numerics::Vec3;
use pm_sketch::{
    Constraint, EntityGeometry, GeometricConstraint as G, Sketch, SketchEdit, SketchRef, ValueConstraint as V,
};
use serde_json::{Value, json};

use super::*;
use crate::tests::{Translated as Translation, block, top_located, translate, translate_with};

/// The old sketch `F1` of `points`, `entities` and `constraints` on the old standard plane `plane`.
fn old_sketch(plane: &str, points: Value, entities: Value, constraints: Value) -> Value {
    json!({
        "id": "F1", "type": "sketch", "plane": {"kind": "std", "id": plane},
        "points": points, "entities": entities, "constraints": constraints
    })
}

/// The sketch of the kernel the last sketch feature of a translation holds.
fn sketch_of(translation: &Translation) -> &Sketch {
    translation
        .part
        .features()
        .iter()
        .rev()
        .find_map(|feature| match feature {
            Feature::Sketch(sketch) => Some(sketch.sketch()),
            _ => None,
        })
        .expect("a sketch")
}

/// The variant of a constraint, e.g. `HorizontalLine`.
fn variant<P: std::fmt::Debug, E: std::fmt::Debug>(constraint: &Constraint<P, E>) -> String {
    let text = format!("{constraint:?}");
    let inner = text.split_once('(').expect("geometric or value").1;
    inner.split([' ', '{', '(']).next().expect("a variant").to_string()
}

/// The variants of the constraints of a sketch, in their order.
fn variants(sketch: &Sketch) -> Vec<String> {
    sketch.constraints().map(|(_, c)| variant(&c.constraint)).collect()
}

/// Translates the old sketch of `points`, `entities` and `constraints` on the old front plane, which the kernel must
/// build, and gives the variants of its constraints.
fn held_by(points: Value, entities: Value, constraints: Value) -> Vec<String> {
    let translation = translate(vec![old_sketch("front", points, entities, constraints)]).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    variants(sketch_of(&translation))
}

/// The reason the old sketch of `points`, `entities` and `constraints` on the old front plane is not translated.
fn refused(points: Value, entities: Value, constraints: Value) -> TranslationError {
    translate(vec![old_sketch("front", points, entities, constraints)])
        .map(|_| ())
        .expect_err("no counterpart")
}

/// The points of two lines from the origin: `e1` along x to (10, 0), `e2` to (`x`, `y`).
fn two_lines(x: f64, y: f64) -> (Value, Value) {
    (
        json!([
            {"id": "O", "x": 0, "y": 0, "fixed": true}, {"id": "a", "x": 10, "y": 0}, {"id": "b", "x": x, "y": y}
        ]),
        json!([
            {"id": "e1", "type": "line", "p1": "O", "p2": "a"}, {"id": "e2", "type": "line", "p1": "O", "p2": "b"}
        ]),
    )
}

/// The old rectangle from the origin to (20, 10) with its lines horizontal and vertical and its two sizes, on `plane`.
fn dimensioned_rectangle(plane: &str, width: Value) -> Value {
    old_sketch(
        plane,
        json!([
            {"id": "O", "x": 0, "y": 0, "fixed": true}, {"id": "p2", "x": 20, "y": 0},
            {"id": "p3", "x": 20, "y": 10}, {"id": "p4", "x": 0, "y": 10}
        ]),
        json!([
            {"id": "e1", "type": "line", "p1": "O", "p2": "p2"}, {"id": "e2", "type": "line", "p1": "p2", "p2": "p3"},
            {"id": "e3", "type": "line", "p1": "p3", "p2": "p4"}, {"id": "e4", "type": "line", "p1": "p4", "p2": "O"}
        ]),
        json!([
            {"id": "k1", "type": "horizontal", "refs": ["e1"]}, {"id": "k2", "type": "vertical", "refs": ["e2"]},
            {"id": "k3", "type": "horizontal", "refs": ["e3"]}, {"id": "k4", "type": "vertical", "refs": ["e4"]},
            width, {"id": "k6", "type": "vdist", "refs": ["p2", "p3"], "value": 10}
        ]),
    )
}

/// The places of the points of a sketch, sorted.
fn places(sketch: &Sketch) -> Vec<(i64, i64)> {
    let mut places: Vec<(i64, i64)> = sketch
        .points()
        .map(|(_, p)| ((p.position.x * 1e6).round() as i64, (p.position.y * 1e6).round() as i64))
        .collect();
    places.sort_unstable();
    places
}

#[test]
fn a_solved_sketch_keeps_its_places_and_its_constraints_hold_it() {
    let width = json!({"id": "k5", "type": "hdist", "refs": ["O", "p2"], "value": 20});
    let translation = translate(vec![dimensioned_rectangle("front", width)]).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let sketch = sketch_of(&translation);
    assert_eq!(
        variants(sketch),
        [
            "HorizontalLine",
            "VerticalLine",
            "HorizontalLine",
            "VerticalLine",
            "HorizontalDistance",
            "VerticalDistance"
        ]
    );
    // The old origin is the origin of the sketch, which needs no Fix, and nothing moved.
    assert_eq!(sketch.points().count(), 4);
    let corners = vec![(0, 0), (0, 10_000_000), (20_000_000, 0), (20_000_000, 10_000_000)];
    assert_eq!(places(sketch), corners);
    // The constraints hold the sketch: a wider width moves the right side, and the lines stay upright.
    let (width, _) = sketch
        .constraints()
        .find(|(_, c)| variant(&c.constraint) == "HorizontalDistance")
        .expect("the width");
    let name = sketch.constraint(width).name.clone();
    let (wider, _) = sketch
        .edit(&[SketchEdit::SetValue {
            constraint: SketchRef::Name(name),
            value: 30.0,
        }])
        .expect("solved");
    let moved = vec![(0, 0), (0, 10_000_000), (30_000_000, 0), (30_000_000, 10_000_000)];
    assert_eq!(places(&wider), moved);
}

#[test]
fn horizontal_and_vertical_follow_the_axis_of_the_kernels_frame_the_old_axis_lies_along() {
    let width = || json!({"id": "k5", "type": "hdist", "refs": ["O", "p2"], "value": 20});
    // The old top plane and the kernel's Front plane have the same x axis: horizontal stays horizontal.
    let top = translate(vec![dimensioned_rectangle("top", width())]).expect("translated");
    assert!(top.result.is_ok(), "{:?}", top.result);
    assert_eq!(variants(sketch_of(&top))[0], "HorizontalLine");
    assert_eq!(variants(sketch_of(&top))[4], "HorizontalDistance");
    // The old x axis of the right plane is −Z, the kernel's y axis there: horizontal is vertical, and the reverse.
    let right = translate(vec![dimensioned_rectangle("right", width())]).expect("translated");
    assert!(right.result.is_ok(), "{:?}", right.result);
    assert_eq!(
        variants(sketch_of(&right)),
        [
            "VerticalLine",
            "HorizontalLine",
            "VerticalLine",
            "HorizontalLine",
            "VerticalDistance",
            "HorizontalDistance"
        ]
    );
    // Either way the solved sketch is a solution: the rectangle is 20 by 10 in space.
    for translation in [&top, &right] {
        let sketch = sketch_of(translation);
        let mut sides: Vec<i64> = sketch
            .entities()
            .filter_map(|(_, e)| match &e.geometry {
                EntityGeometry::Line(l) => {
                    Some((sketch.point(l.start).position.dist(sketch.point(l.end).position) * 1e6).round() as i64)
                }
                _ => None,
            })
            .collect();
        sides.sort_unstable();
        assert_eq!(sides, [10_000_000, 10_000_000, 20_000_000, 20_000_000]);
    }
}

/// The old sketch `F3` on the top of the block, in a frame turned by `degrees` about the normal: a line from the
/// origin of the frame along its x axis, with `constraints`.
fn turned_sketch(degrees: f64, constraints: Value) -> Vec<Value> {
    let (sin, cos) = pm_numerics::sin_cos(degrees.to_radians());
    let mut located = top_located();
    located["frame"] = json!({"origin": [0, 0, 5], "x": [cos, sin, 0], "y": [-sin, cos, 0], "z": [0, 0, 1]});
    let mut features = block();
    features.push(json!({
        "id": "F3", "type": "sketch", "plane": {"kind": "face", "id": "F2.C1"},
        "points": [{"id": "O", "x": 0, "y": 0, "fixed": true}, {"id": "a", "x": 8, "y": 0}],
        "entities": [{"id": "e1", "type": "line", "p1": "O", "p2": "a"}],
        "constraints": constraints, "located": located
    }));
    features
}

#[test]
fn a_sketch_turned_against_the_kernels_axes_has_no_horizontal_but_keeps_what_does_not_name_an_axis() {
    let horizontal = || json!([{"id": "k1", "type": "horizontal", "refs": ["e1"]}]);
    // A quarter turn: the old horizontal is the kernel's vertical.
    let quarter = translate(turned_sketch(90.0, horizontal())).expect("translated");
    assert!(quarter.result.is_ok(), "{:?}", quarter.result);
    assert_eq!(variants(sketch_of(&quarter)), ["VerticalLine"]);
    // Turned by 30°: neither axis of the kernel is the old x axis.
    let error = translate(turned_sketch(30.0, horizontal()))
        .map(|_| ())
        .expect_err("no axis");
    assert!(
        matches!(&error, TranslationError::Unsupported(what) if what.contains("horizontal")),
        "{error:?}"
    );
    for kind in ["vertical", "hdist", "vdist"] {
        let constraint = json!([{"id": "k1", "type": kind, "refs": ["O", "a"], "value": 8}]);
        assert!(
            matches!(
                translate(turned_sketch(30.0, constraint)).map(|_| ()),
                Err(TranslationError::Unsupported(_))
            ),
            "{kind}"
        );
    }
    // A length does not depend on the axes.
    let length = json!([{"id": "k1", "type": "distance", "refs": ["O", "a"], "value": 8}]);
    let turned = translate(turned_sketch(30.0, length)).expect("translated");
    assert!(turned.result.is_ok(), "{:?}", turned.result);
    assert_eq!(variants(sketch_of(&turned)), ["PointPointDistance"]);
}

#[test]
fn coincident_points_are_one_point_at_the_place_of_the_fixed_one() {
    // Two lines whose ends the old sketch relates: `b` is fixed, so the end `a` of the first line lies where `b` does.
    let points = json!([
        {"id": "p", "x": -5, "y": 0}, {"id": "a", "x": 0.25, "y": 0},
        {"id": "b", "x": 0, "y": 0.5, "fixed": true}, {"id": "q", "x": 0, "y": 5}
    ]);
    let entities = json!([
        {"id": "e1", "type": "line", "p1": "p", "p2": "a"}, {"id": "e2", "type": "line", "p1": "b", "p2": "q"}
    ]);
    let constraints = json!([{"id": "k1", "type": "coincident", "refs": ["a", "b"]}]);
    let translation = translate(vec![old_sketch("front", points, entities, constraints)]).expect("translated");
    let sketch = sketch_of(&translation);
    // The origin, the two free ends and the one joined point, which is fixed.
    assert_eq!(sketch.points().count(), 4);
    assert_eq!(variants(sketch), ["Fix"]);
    assert!(places(sketch).contains(&(0, 500_000)), "{:?}", places(sketch));
    // A point related to a circle lies at its centre, as a concentric circle does.
    let points = json!([{"id": "c", "x": 1, "y": 2}, {"id": "p", "x": 1.5, "y": 2}, {"id": "d", "x": 1, "y": 2.5}]);
    let entities = json!([
        {"id": "e1", "type": "circle", "c": "c", "r": 3}, {"id": "e2", "type": "circle", "c": "d", "r": 5},
        {"id": "e3", "type": "point", "p": "p"}
    ]);
    let constraints = json!([
        {"id": "k1", "type": "coincident", "refs": ["p", "e1"]},
        {"id": "k2", "type": "concentric", "refs": ["e1", "e2"]}
    ]);
    let translation = translate(vec![old_sketch("front", points, entities, constraints)]).expect("translated");
    let sketch = sketch_of(&translation);
    assert_eq!(sketch.points().count(), 1 + 1, "the origin and the one centre");
    assert!(variants(sketch).is_empty());
    // A relation that names nothing is malformed.
    let dangling = json!([{"id": "k1", "type": "coincident", "refs": ["c", "nothing"]}]);
    assert!(matches!(
        refused(json!([{"id": "c", "x": 1, "y": 2}]), json!([]), dangling),
        TranslationError::Malformed(_)
    ));
}

#[test]
fn every_relation_becomes_the_relation_of_the_kernel_that_holds_the_same() {
    let line = |id: &str, a: &str, b: &str| json!({"id": id, "type": "line", "p1": a, "p2": b});
    let point = |id: &str, x: f64, y: f64| json!({"id": id, "x": x, "y": y});
    // Two lines, parallel at a distance of 4, and a point in the middle of the first.
    let points = json!([
        point("a", 0.0, 0.0),
        point("b", 10.0, 0.0),
        point("c", 0.0, 4.0),
        point("d", 10.0, 4.0),
        point("m", 5.0, 0.0)
    ]);
    let lines = json!([line("e1", "a", "b"), line("e2", "c", "d"), line("e3", "a", "c")]);
    for (constraint, expected) in [
        (json!({"type": "parallel", "refs": ["e1", "e2"]}), "Parallel"),
        (json!({"type": "perpendicular", "refs": ["e1", "e3"]}), "Perpendicular"),
        (json!({"type": "equal", "refs": ["e1", "e2"]}), "EqualLength"),
        (json!({"type": "pointOnLine", "refs": ["m", "e1"]}), "PointOnCurve"),
        (json!({"type": "midpoint", "refs": ["m", "e1"]}), "Midpoint"),
        (json!({"type": "horizontal", "refs": ["a", "b"]}), "HorizontalPoints"),
        (json!({"type": "vertical", "refs": ["a", "c"]}), "VerticalPoints"),
        (json!({"type": "symmetric", "refs": ["b", "d"], "value": null}), "none"),
        (
            json!({"type": "distance", "refs": ["a", "b"], "value": 10}),
            "PointPointDistance",
        ),
        (
            json!({"type": "pldist", "refs": ["c", "e1"], "value": 4}),
            "PointLineDistance",
        ),
        (json!({"type": "fix", "refs": ["a"]}), "Fix"),
        (
            json!({"type": "pierce", "refs": ["a"], "value": [0, 0], "ext": {"sketch": "F0", "entity": "e1"}}),
            "Fix",
        ),
    ] {
        let mut constraint = constraint;
        constraint["id"] = json!("k1");
        if expected == "none" {
            // A symmetry without its line lacks a reference.
            assert!(
                matches!(
                    refused(points.clone(), lines.clone(), json!([constraint])),
                    TranslationError::Malformed(_)
                ),
                "{constraint}"
            );
        } else {
            assert_eq!(
                held_by(points.clone(), lines.clone(), json!([constraint.clone()])),
                [expected],
                "{constraint}"
            );
        }
    }
    // Two points mirrored at a line, and two lines on one straight line.
    let points = json!([
        point("a", 0.0, 0.0),
        point("b", 0.0, 10.0),
        point("l", -3.0, 2.0),
        point("r", 3.0, 2.0),
        point("c", 0.0, 12.0),
        point("d", 0.0, 20.0)
    ]);
    let lines = json!([line("e1", "a", "b"), line("e2", "c", "d")]);
    let symmetric = json!([{"id": "k1", "type": "symmetric", "refs": ["l", "r", "e1"]}]);
    assert_eq!(held_by(points.clone(), lines.clone(), symmetric), ["Symmetric"]);
    let collinear = json!([{"id": "k1", "type": "collinear", "refs": ["e1", "e2"]}]);
    assert_eq!(held_by(points, lines, collinear), ["Collinear"]);
}

/// The points and entities of round things: the circle `e1` of radius 5 about the origin, the circle `e2` of radius 5
/// about (20, 0), the arc `e3` of radius 5 about (0, 20) from (5, 20) to (0, 25), the line `e4` along y = 5, which
/// touches `e1`, the line `e5` from the origin to (10, 0), the ellipse `e6` about (40, 0) with the semi-axes 8 and 3,
/// and the point `q` at (5, 0), on `e1`.
fn rounds() -> (Value, Value) {
    (
        json!([
            {"id": "O", "x": 0, "y": 0, "fixed": true}, {"id": "c2", "x": 20, "y": 0}, {"id": "c3", "x": 0, "y": 20},
            {"id": "s", "x": 5, "y": 20}, {"id": "t", "x": 0, "y": 25}, {"id": "u", "x": -10, "y": 5},
            {"id": "v", "x": 10, "y": 5}, {"id": "w", "x": 10, "y": 0}, {"id": "c6", "x": 40, "y": 0},
            {"id": "m6", "x": 48, "y": 0}, {"id": "q", "x": 5, "y": 0}
        ]),
        json!([
            {"id": "e1", "type": "circle", "c": "O", "r": 5}, {"id": "e2", "type": "circle", "c": "c2", "r": 5},
            {"id": "e3", "type": "arc", "c": "c3", "p1": "s", "p2": "t"},
            {"id": "e4", "type": "line", "p1": "u", "p2": "v"}, {"id": "e5", "type": "line", "p1": "O", "p2": "w"},
            {"id": "e6", "type": "ellipse", "c": "c6", "p": "m6", "r": 3}
        ]),
    )
}

#[test]
fn relations_and_dimensions_of_round_things_take_circles_and_arcs_and_an_ellipse_where_the_kernel_does() {
    let (points, entities) = rounds();
    let held = |constraint: Value| {
        let mut constraint = constraint;
        constraint["id"] = json!("k1");
        held_by(points.clone(), entities.clone(), json!([constraint]))
    };
    let none = |constraint: Value| {
        let mut constraint = constraint;
        constraint["id"] = json!("k1");
        refused(points.clone(), entities.clone(), json!([constraint]))
    };
    assert_eq!(held(json!({"type": "equal", "refs": ["e1", "e2"]})), ["EqualRadius"]);
    assert_eq!(held(json!({"type": "equal", "refs": ["e1", "e3"]})), ["EqualRadius"]);
    assert_eq!(held(json!({"type": "tangent", "refs": ["e4", "e1"]})), ["Tangent"]);
    assert_eq!(
        held(json!({"type": "pointOnCircle", "refs": ["q", "e1"]})),
        ["PointOnCurve"]
    );
    assert_eq!(
        held(json!({"type": "pointOnCircle", "refs": ["m6", "e6"]})),
        ["PointOnCurve"]
    );
    assert_eq!(held(json!({"type": "radius", "refs": ["e1"], "value": 5})), ["Radius"]);
    assert_eq!(
        held(json!({"type": "diameter", "refs": ["e3"], "value": 10})),
        ["Diameter"]
    );
    // The radius of an ellipse is its second semi-axis: the distance from its centre to the end of that axis.
    assert_eq!(
        held(json!({"type": "radius", "refs": ["e6"], "value": 3})),
        ["PointPointDistance"]
    );
    // A distance between a point and a circle measures to the centre.
    assert_eq!(
        held(json!({"type": "distance", "refs": ["c2", "e1"], "value": 20})),
        ["PointPointDistance"]
    );
    // What the old solver took and the kernel has no constraint for.
    for constraint in [
        json!({"type": "equal", "refs": ["e5", "e1"]}),
        json!({"type": "equal", "refs": ["e1", "e6"]}),
        json!({"type": "tangent", "refs": ["e4", "e6"]}),
        json!({"type": "diameter", "refs": ["e6"], "value": 6}),
        json!({"type": "raddiff", "refs": ["e1", "e2"], "value": 0}),
        json!({"type": "pointOnLine", "refs": ["q", "e1"]}),
        json!({"type": "radius", "refs": ["e1"], "value": -5}),
        json!({"type": "unheard", "refs": ["e1"]}),
    ] {
        assert!(
            matches!(none(constraint.clone()), TranslationError::Unsupported(_)),
            "{constraint}"
        );
    }
    // A dimension without a value is malformed.
    assert!(matches!(
        none(json!({"type": "radius", "refs": ["e1"]})),
        TranslationError::Malformed(_)
    ));
    // A kind only the solver of a 3D sketch knew has no counterpart in a planar sketch.
    for constraint in [
        json!({"type": "alongX", "refs": ["e5"]}),
        json!({"type": "corner", "refs": ["q", "e4", "e5"]}),
    ] {
        assert!(
            matches!(none(constraint.clone()), TranslationError::Unsupported(_)),
            "{constraint}"
        );
    }
}

#[test]
fn an_angle_measures_the_sector_of_the_two_lines_that_has_the_old_value() {
    // The lines enclose 45°: the old 45° is the angle between their directions, the old 135° the one to the reverse.
    for (x, y, degrees, supplementary) in [
        (10.0, 10.0, 45.0_f64, false),
        (10.0, 10.0, 135.0, true),
        (-10.0, 10.0, 135.0, false),
        (-10.0, 10.0, 45.0, true),
        (0.0, 10.0, 90.0, false),
    ] {
        let (points, entities) = two_lines(x, y);
        let angle = json!([{"id": "k1", "type": "angle", "refs": ["e1", "e2"], "value": degrees, "s1": -1}]);
        let translation = translate(vec![old_sketch("front", points, entities, angle)]).expect("translated");
        assert!(translation.result.is_ok(), "{:?}", translation.result);
        let sketch = sketch_of(&translation);
        let [(_, constraint)] = sketch.constraints().collect::<Vec<_>>()[..] else {
            panic!("one constraint");
        };
        let Constraint::Value(V::Angle {
            value,
            supplementary: held,
            ..
        }) = constraint.constraint
        else {
            panic!("an angle");
        };
        assert!((value - degrees.to_radians()).abs() < 1e-12, "{value}");
        assert_eq!(held, supplementary, "({x}, {y}) at {degrees}°");
        // The solved sketch is a solution: the second line stays where it was.
        assert!(
            places(sketch).contains(&((x * 1e6) as i64, (y * 1e6) as i64)),
            "{:?}",
            places(sketch)
        );
    }
    assert!(!sector(0.5, 0.5));
    assert!(sector(0.5, std::f64::consts::PI - 0.5));
    // An angle beyond a half turn has no counterpart.
    let (points, entities) = two_lines(10.0, 10.0);
    let beyond = json!([{"id": "k1", "type": "angle", "refs": ["e1", "e2"], "value": 225}]);
    assert!(matches!(
        refused(points, entities, beyond),
        TranslationError::Unsupported(_)
    ));
}

#[test]
fn a_dimension_follows_its_expression_with_the_value_the_variables_give() {
    // The width of the file is stale: the old regeneration solved the sketch with the value of the expression.
    let width = json!({"id": "k5", "type": "hdist", "refs": ["O", "p2"], "value": 5, "expr": "w * 2"});
    let translation = translate_with(
        json!([{"name": "w", "expr": "10"}]),
        vec![dimensioned_rectangle("front", width)],
    )
    .expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let sketch = sketch_of(&translation);
    let (_, width) = sketch
        .constraints()
        .find(|(_, c)| variant(&c.constraint) == "HorizontalDistance")
        .expect("the width");
    assert_eq!(width.constraint.value(), Some(20.0));
    assert_eq!(width.expression.as_ref().map(|e| e.text()), Some("w * 2"));
    // A constant expression leaves its value only; an angle is given in degrees.
    let (points, entities) = two_lines(10.0, 10.0);
    let angle = json!([{"id": "k1", "type": "angle", "refs": ["e1", "e2"], "value": 0, "expr": "90 / 2"}]);
    let translation = translate(vec![old_sketch("front", points, entities, angle)]).expect("translated");
    let (_, angle) = sketch_of(&translation).constraints().next().expect("the angle");
    assert!(angle.expression.is_none());
    let value = angle.constraint.value().expect("a dimension");
    assert!((value - 45f64.to_radians()).abs() < 1e-12, "{value}");
}

#[test]
fn a_fixed_point_is_fixed_and_what_follows_the_model_keeps_its_size() {
    // A fixed point, a circle that follows a circular edge and a converted arc, whose points are fixed.
    let points = json!([
        {"id": "O", "x": 0, "y": 0, "fixed": true}, {"id": "f", "x": 3, "y": 4, "fixed": true},
        {"id": "c", "x": 10, "y": 0, "fixed": true, "ext": {"faces": ["F2.C0"], "at": [0, 0, 0], "centre": true}},
        {"id": "a", "x": 30, "y": 0, "fixed": true}, {"id": "s", "x": 35, "y": 0, "fixed": true},
        {"id": "t", "x": 30, "y": 5, "fixed": true}
    ]);
    let entities = json!([
        {"id": "e0", "type": "point", "p": "f"},
        {"id": "e1", "type": "circle", "c": "c", "r": 2, "construction": true,
         "ext": {"faces": ["F2.C0"], "at": [0, 0, 0]}},
        {"id": "e2", "type": "arc", "c": "a", "p1": "s", "p2": "t",
         "from": {"kind": "edge", "faces": ["F2.C0"], "at": [0, 0, 0]}}
    ]);
    let held = held_by(points, entities, json!([{"id": "k1", "type": "fix", "refs": ["f"]}]));
    // One Fix per fixed point (the origin needs none, and the old `fix` of a fixed point adds none), and the radius of
    // the circle. The middle of the arc is a point of the kernel alone.
    assert_eq!(held, ["Fix", "Fix", "Fix", "Fix", "Fix", "Radius"]);
}

#[test]
fn a_relation_between_two_points_that_are_one_holds_nothing_and_a_dimension_between_them_has_no_counterpart() {
    // `a` and `b` lie at one place and are one point of the kernel.
    let points = json!([{"id": "a", "x": 1, "y": 1}, {"id": "b", "x": 1, "y": 1}, {"id": "c", "x": 5, "y": 1}]);
    let entities = json!([
        {"id": "e1", "type": "line", "p1": "a", "p2": "c"}, {"id": "e2", "type": "line", "p1": "b", "p2": "b"}
    ]);
    let relation = json!([{"id": "k1", "type": "vertical", "refs": ["a", "b"]}]);
    assert!(held_by(points.clone(), entities.clone(), relation).is_empty());
    let dimension = json!([{"id": "k1", "type": "distance", "refs": ["a", "b"], "value": 0}]);
    assert!(matches!(
        refused(points.clone(), entities.clone(), dimension),
        TranslationError::Unsupported(_)
    ));
    // The line from `b` to `b` has no curve in the kernel: a constraint on it has no counterpart.
    let on_nothing = json!([{"id": "k1", "type": "horizontal", "refs": ["e2"]}]);
    assert!(matches!(
        refused(points, entities, on_nothing),
        TranslationError::Unsupported(_)
    ));
}

/// A cubic by the control points (0, 0), (5, 0), (10, 5), (15, 5) with its legs, which leaves the line `e1` from
/// (−10, 0) to the origin along it; `p` at a quarter of the line.
fn bridge() -> (Value, Value) {
    (
        json!([
            {"id": "O", "x": 0, "y": 0, "fixed": true}, {"id": "l", "x": -10, "y": 0}, {"id": "q1", "x": 5, "y": 0},
            {"id": "q2", "x": 10, "y": 5}, {"id": "q3", "x": 15, "y": 5}, {"id": "p", "x": -7.5, "y": 0}
        ]),
        json!([
            {"id": "e1", "type": "line", "p1": "l", "p2": "O"},
            {"id": "e2", "type": "cvspline", "pts": ["O", "q1", "q2", "q3"], "degree": 3},
            {"id": "e3", "type": "line", "p1": "O", "p2": "q1", "construction": true, "leg": "e2"},
            {"id": "e4", "type": "line", "p1": "q1", "p2": "q2", "construction": true, "leg": "e2"},
            {"id": "e5", "type": "line", "p1": "q2", "p2": "q3", "construction": true, "leg": "e2"}
        ]),
    )
}

#[test]
fn a_continuity_a_tension_and_a_fraction_of_a_spline_by_control_points_are_those_of_the_kernel() {
    let (points, entities) = bridge();
    // The first leg is 5 long, the chord between the ends √250: the tension is 5 · 3 / √250.
    let tension = 15.0 / pm_numerics::sqrt(250.0);
    let constraints = json!([
        {"id": "k1", "type": "g1", "refs": ["e2", "e1"], "at": "O"},
        {"id": "k2", "type": "tension", "refs": ["e2"], "at": "O", "value": tension},
        {"id": "k3", "type": "onCurve", "refs": ["p", "e1"], "value": 0.25},
        {"id": "k4", "type": "horizontal", "refs": ["e3"]}
    ]);
    let translation =
        translate(vec![old_sketch("front", points.clone(), entities.clone(), constraints)]).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let sketch = sketch_of(&translation);
    assert_eq!(
        variants(sketch),
        ["Tangent", "DistanceRatio", "CurveFraction", "HorizontalLine"]
    );
    // The horizontal names the leg the kernel made between the first two control points, and nothing moved.
    let (_, on_leg) = sketch.constraints().last().expect("the horizontal");
    let Constraint::Geometric(G::HorizontalLine { line }) = on_leg.constraint else {
        panic!("a horizontal line");
    };
    assert!(sketch.entity(line).construction);
    for at in [
        (5_000_000, 0),
        (10_000_000, 5_000_000),
        (15_000_000, 5_000_000),
        (-7_500_000, 0),
    ] {
        assert!(places(sketch).contains(&at), "{at:?} in {:?}", places(sketch));
    }
    let Some((_, ratio)) = sketch.constraints().nth(1) else {
        panic!("the tension");
    };
    let Constraint::Value(V::DistanceRatio { parts, value, .. }) = ratio.constraint else {
        panic!("a distance ratio");
    };
    assert_eq!(parts, 3);
    assert!((value - tension).abs() < 1e-15);
    // A continuity with a circle, a tension at a point that is no end, and a fraction at an end have no counterpart.
    let mut with_circle = entities.clone();
    with_circle
        .as_array_mut()
        .expect("a list")
        .push(json!({"id": "e9", "type": "circle", "c": "O", "r": 2}));
    for (entities, constraint) in [
        (
            with_circle,
            json!({"id": "k1", "type": "g2", "refs": ["e2", "e9"], "at": "O"}),
        ),
        (
            entities.clone(),
            json!({"id": "k1", "type": "tension", "refs": ["e2"], "at": "q1", "value": 1}),
        ),
        (
            entities.clone(),
            json!({"id": "k1", "type": "onCurve", "refs": ["p", "e1"], "value": 0}),
        ),
        (
            entities.clone(),
            json!({"id": "k1", "type": "g1", "refs": ["e1", "e2"]}),
        ),
    ] {
        assert!(
            matches!(
                refused(points.clone(), entities, json!([constraint.clone()])),
                TranslationError::Unsupported(_)
            ),
            "{constraint}"
        );
    }
}

#[test]
fn the_relations_of_a_3d_sketch_name_the_axes_of_the_world() {
    let sketch = |constraints: Value| {
        json!({
            "id": "F1", "type": "sketch3d",
            "points": [
                {"id": "O", "x": 0, "y": 0, "z": 0, "fixed": true}, {"id": "a", "x": 0, "y": 0, "z": 10},
                {"id": "b", "x": 6, "y": 0, "z": 10}, {"id": "c", "x": 6, "y": 8, "z": 10}
            ],
            "entities": [
                {"id": "e1", "type": "line", "p1": "O", "p2": "a"}, {"id": "e2", "type": "line", "p1": "a", "p2": "b"},
                {"id": "e3", "type": "line", "p1": "b", "p2": "c"}
            ],
            "constraints": constraints
        })
    };
    let constraints = json!([
        {"id": "k1", "type": "alongZ", "refs": ["e1"]}, {"id": "k2", "type": "alongX", "refs": ["e2"]},
        {"id": "k3", "type": "alongY", "refs": ["b", "c"]}, {"id": "k4", "type": "perpendicular", "refs": ["e2", "e3"]},
        {"id": "k5", "type": "distance", "refs": ["b", "c"], "value": 8},
        {"id": "k6", "type": "fix", "refs": ["a"], "value": [0, 0, 10]},
        {"id": "k7", "type": "corner", "refs": ["b", "e2", "e3"]}
    ]);
    let translation = translate(vec![sketch(constraints)]).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let held = sketch_of(&translation);
    assert_eq!(
        variants(held),
        [
            "DepthLine",
            "HorizontalLine",
            "VerticalPoints",
            "Perpendicular",
            "PointPointDistance",
            "Fix",
            "PointOnCurve",
            "PointOnCurve"
        ]
    );
    let at = |x: f64, y: f64, z: f64| held.points().any(|(_, p)| p.position.dist(Vec3::new(x, y, z)) < 1e-9);
    assert!(at(6.0, 8.0, 10.0) && at(0.0, 0.0, 10.0));
    // A plane of an old 3D sketch has no counterpart, nor a kind only the solver of a planar sketch knew.
    for constraint in [
        json!({"id": "k1", "type": "onPlane", "refs": ["a"], "plane": "front"}),
        json!({"id": "k1", "type": "horizontal", "refs": ["e2"]}),
        json!({"id": "k1", "type": "concentric", "refs": ["a", "b"]}),
    ] {
        assert!(
            matches!(
                translate(vec![sketch(json!([constraint.clone()]))]).map(|_| ()),
                Err(TranslationError::Unsupported(_))
            ),
            "{constraint}"
        );
    }
}

#[test]
fn the_axes_of_two_frames_of_one_plane_are_the_same_swapped_or_turned() {
    let frame = |degrees: f64| {
        let (sin, cos) = pm_numerics::sin_cos(degrees.to_radians());
        Frame::from_axes(Vec3::ZERO, Vec3::new(cos, sin, 0.0), Vec3::new(-sin, cos, 0.0), Vec3::Z)
    };
    let kernel = frame(0.0);
    for (degrees, axes) in [
        (0.0, Axes::Same),
        (180.0, Axes::Same),
        (90.0, Axes::Swapped),
        (270.0, Axes::Swapped),
        (30.0, Axes::Turned),
    ] {
        assert_eq!(Axes::of(&frame(degrees), &kernel, 100.0), axes, "{degrees}");
    }
    // A flipped frame, whose normal is the other way, keeps its x axis.
    let flipped = Frame::from_axes(Vec3::ZERO, Vec3::X, -Vec3::Y, -Vec3::Z);
    assert_eq!(Axes::of(&flipped, &kernel, 100.0), Axes::Same);
    // Over a larger sketch the same small turn is no longer within the resolution.
    let slight = frame(1e-9_f64.to_degrees());
    assert_eq!(Axes::of(&slight, &kernel, 1.0), Axes::Same);
    assert_eq!(Axes::of(&slight, &kernel, 1e6), Axes::Turned);
}

#[test]
fn a_3d_sketch_takes_the_relations_and_dimensions_of_lines_and_arcs_in_space() {
    // In the plane z = 10: a line `e1` from (0, 0) to (10, 0), a parallel `e2` of the same length from (0, 4), a line
    // `e3` on the straight line of `e1`, a point `m` in the middle of `e1`, an arc `e4` about (10, 5) that leaves the
    // end of `e1` along it, and an arc `e5` of the same radius.
    let sketch = |constraints: Value| {
        json!({
            "id": "F1", "type": "sketch3d",
            "points": [
                {"id": "a", "x": 0, "y": 0, "z": 10}, {"id": "b", "x": 10, "y": 0, "z": 10},
                {"id": "c", "x": 0, "y": 4, "z": 10}, {"id": "d", "x": 10, "y": 4, "z": 10},
                {"id": "f", "x": 20, "y": 0, "z": 10}, {"id": "g", "x": 30, "y": 0, "z": 10},
                {"id": "m", "x": 5, "y": 0, "z": 10}, {"id": "k", "x": 10, "y": 5, "z": 10},
                {"id": "t", "x": 15, "y": 5, "z": 10}, {"id": "k2", "x": 40, "y": 5, "z": 10},
                {"id": "s2", "x": 40, "y": 0, "z": 10}, {"id": "t2", "x": 45, "y": 5, "z": 10}
            ],
            "entities": [
                {"id": "e1", "type": "line", "p1": "a", "p2": "b"}, {"id": "e2", "type": "line", "p1": "c", "p2": "d"},
                {"id": "e3", "type": "line", "p1": "f", "p2": "g"},
                {"id": "e4", "type": "arc", "c": "k", "p1": "b", "p2": "t"},
                {"id": "e5", "type": "arc", "c": "k2", "p1": "s2", "p2": "t2"}
            ],
            "constraints": constraints
        })
    };
    for (constraint, expected) in [
        (json!({"type": "parallel", "refs": ["e1", "e2"]}), "Parallel"),
        (json!({"type": "collinear", "refs": ["e1", "e3"]}), "Collinear"),
        (json!({"type": "equal", "refs": ["e1", "e2"]}), "EqualLength"),
        (json!({"type": "equal", "refs": ["e4", "e5"]}), "EqualRadius"),
        (json!({"type": "pointOnLine", "refs": ["m", "e1"]}), "PointOnCurve"),
        (json!({"type": "midpoint", "refs": ["m", "e1"]}), "Midpoint"),
        (json!({"type": "radius", "refs": ["e4"], "value": 5}), "Radius"),
        (json!({"type": "tangent", "refs": ["e1", "e4"]}), "Tangent"),
        (json!({"type": "angle", "refs": ["e1", "e2"], "value": 0}), "Angle"),
        (json!({"type": "coincident", "refs": ["a", "a"]}), ""),
    ] {
        let mut constraint = constraint;
        constraint["id"] = json!("k1");
        let translation = translate(vec![sketch(json!([constraint.clone()]))]).expect("translated");
        assert!(translation.result.is_ok(), "{constraint}: {:?}", translation.result);
        let held = variants(sketch_of(&translation));
        let expected: Vec<&str> = [expected].into_iter().filter(|e| !e.is_empty()).collect();
        assert_eq!(held, expected, "{constraint}");
    }
}

/// An old 3D sketch: the line `l1` from (0, 0, 0) to (10, 0, 0), the line `l2` from (40, 20, 10) to (40, 20, 0), and
/// the spline `s1` through (10, 0, 0), (25, 10, 0) and (40, 20, 0), which shares an end with each line, held by
/// `constraints`.
fn line_and_spline(constraints: Value) -> Value {
    json!({
        "id": "F1", "type": "sketch3d",
        "points": [
            {"id": "q0", "x": 0, "y": 0, "z": 0}, {"id": "q1", "x": 10, "y": 0, "z": 0},
            {"id": "q2", "x": 25, "y": 10, "z": 0}, {"id": "q3", "x": 40, "y": 20, "z": 0},
            {"id": "q4", "x": 40, "y": 20, "z": 10}
        ],
        "entities": [
            {"id": "l1", "type": "line", "p1": "q0", "p2": "q1"},
            {"id": "s1", "type": "spline", "pts": ["q1", "q2", "q3"]},
            {"id": "l2", "type": "line", "p1": "q4", "p2": "q3"}
        ],
        "constraints": constraints
    })
}

#[test]
fn a_tangent_of_a_line_and_a_spline_through_points_holds_the_leg_of_the_end_along_the_line() {
    let constraints = json!([
        {"id": "t1", "type": "tangent", "refs": ["l1", "s1"]}, {"id": "t2", "type": "tangent", "refs": ["s1", "l2"]}
    ]);
    let translation = translate(vec![line_and_spline(constraints)]).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let sketch = sketch_of(&translation);
    assert_eq!(variants(sketch), ["Tangent", "Tangent"]);
    // Each tangent names a line of the old sketch and the leg of an end of the spline, a construction line on it.
    for (_, c) in sketch.constraints() {
        let Constraint::Geometric(G::Tangent { curve_a, curve_b }) = c.constraint else {
            panic!("a tangent");
        };
        assert!(sketch.entity(curve_a).construction && !sketch.entity(curve_b).construction);
    }
    // The spline leaves (10, 0, 0) along +x, the way l1 runs on, and arrives at (40, 20, 0) along +z, into l2, each
    // at the speed of the sum of its chords by its parameter, as the old curve by the chord length at the speed 1.
    let (spline, _) = sketch
        .entities()
        .find(|(_, e)| matches!(e.geometry, EntityGeometry::InterpolatingSpline(_)))
        .expect("the spline");
    let curve = sketch.entity_curve(spline).expect("a curve").expect("a curve");
    let chords = 2.0 * Vec3::new(15.0, 10.0, 0.0).length();
    let derivative = |t: f64| pm_geometry::CurveEval::derivative(&curve.curve, t);
    assert!(derivative(curve.t0).dist(Vec3::X * chords) < 1e-9 * chords);
    assert!(derivative(curve.t1).dist(Vec3::Z * chords) < 1e-9 * chords);
}

#[test]
fn a_tangent_that_shaped_no_end_of_the_spline_has_no_counterpart() {
    let unsupported = |sketch: Value| {
        matches!(
            translate(vec![sketch]).map(|_| ()),
            Err(TranslationError::Unsupported(_))
        )
    };
    // The line meets the spline at no end of it.
    let mut apart = line_and_spline(json!([{"id": "t1", "type": "tangent", "refs": ["l1", "s1"]}]));
    apart["entities"][0]["p2"] = json!("q2");
    assert!(unsupported(apart));
    // A later tangent at the same end shaped it: the first held nothing.
    let mut twice = line_and_spline(json!([
        {"id": "t1", "type": "tangent", "refs": ["l1", "s1"]}, {"id": "t2", "type": "tangent", "refs": ["l2", "s1"]}
    ]));
    twice["entities"][2]["p2"] = json!("q1");
    assert!(unsupported(twice));
    // The old planar sketch knew no tangent of a spline through points.
    let planar = old_sketch(
        "front",
        json!([{"id": "a", "x": 0, "y": 0}, {"id": "b", "x": 10, "y": 0}, {"id": "c", "x": 20, "y": 5}]),
        json!([
            {"id": "l1", "type": "line", "p1": "a", "p2": "b"}, {"id": "s1", "type": "spline", "pts": ["b", "c"]}
        ]),
        json!([{"id": "t1", "type": "tangent", "refs": ["l1", "s1"]}]),
    );
    assert!(unsupported(planar));
}
