//! Tests of the translation of old mates: small old assemblies written here with the located blocks the earlier code
//! base writes for a mate, each at the old final placements where its mates hold.

use std::f64::consts::FRAC_PI_2;

use pm_assembly::{Alignment, ElementKind, Mate, MateKind, MateReference, MateStatus};
use pm_numerics::Vec3;
use serde_json::{Value, json};

use super::super::tests::{X, Y, frame, located, old_box, old_insert, old_part, own_stop, translate};
use super::super::{AssemblyTranslation, Inserted, Inserts, occurrence};
use super::{Form, paired};
use crate::TranslationError;

/// The located frame of a placement moved by `origin` only.
fn shifted(origin: [f64; 3]) -> Value {
    frame(origin, X, Y)
}

/// The old mate `id` of `kind` between `a` and `b` with the further fields `extra`, located as the earlier code base
/// locates it: per face name its points `faces`, per component the placement before the mate `placed`, applied with
/// the sign `sign`, holding nothing.
#[allow(clippy::too_many_arguments)]
fn old_mate(id: &str, kind: &str, a: Value, b: Value, extra: Value, faces: Value, placed: Value, sign: f64) -> Value {
    old_mate_held(id, kind, a, b, extra, faces, placed, sign, json!({"kind": "none"}))
}

/// [`old_mate`] with the held values `held`.
#[allow(clippy::too_many_arguments)]
fn old_mate_held(
    id: &str,
    kind: &str,
    a: Value,
    b: Value,
    extra: Value,
    faces: Value,
    placed: Value,
    sign: f64,
    held: Value,
) -> Value {
    let mut mate = json!({
        "id": id, "type": "mate", "kind": kind, "a": a, "b": b,
        "located": {"faces": faces, "placed": placed, "applied": {"swapped": false, "sign": sign, "held": held}}
    });
    if let (Some(fields), Some(target)) = (extra.as_object(), mate.as_object_mut()) {
        target.extend(fields.clone());
    }
    mate
}

/// The located points of a face: one piece at `at` with the outward normal `normal`.
fn piece(name: &str, at: [f64; 3], normal: [f64; 3]) -> Value {
    json!([{"name": name, "at": at, "normal": normal}])
}

/// The old insert `id` of `part` at `origin`, fixed.
fn fixed(id: &str, name: &str, part: Value, origin: [f64; 3]) -> Value {
    let mut insert = old_insert(id, name, part, origin, X, Y);
    insert["fixed"] = json!(true);
    insert
}

/// The mates of the root of `translated`, after a translation that did not stop.
fn mates(translated: &AssemblyTranslation) -> &[Mate] {
    assert!(translated.stops.is_empty(), "{:?}", translated.stops);
    translated.document.root_assembly().mates()
}

/// Asserts that every mate of the root of `translated` holds and that the components lie at `poses` (their origins).
fn holding(translated: &AssemblyTranslation, origins: &[[f64; 3]]) {
    let document = &translated.document;
    let solution = document.mate_solution(document.root()).expect("solved");
    for (name, status) in &solution.mates {
        assert!(
            matches!(
                status,
                MateStatus::Holds | MateStatus::Redundant | MateStatus::Suppressed
            ),
            "{} {status:?}",
            name.to_text()
        );
    }
    let components = document.root_assembly().components();
    for (component, origin) in components.iter().zip(origins) {
        assert!(
            component.pose.origin().dist(Vec3::from(*origin)) < 1e-9,
            "{component:?}"
        );
    }
}

/// The base: a box of 20 × 10 × 5, fixed at the origin; the lid: a box of 20 × 10 × 2 on it, at z = 5, which lay at
/// z = 20 before its mate.
fn base_and_lid() -> Vec<Value> {
    vec![
        fixed("F1", "Base", old_box(5.0), [0.0; 3]),
        old_insert("F2", "Lid", old_box(2.0), [0.0, 0.0, 5.0], X, Y),
    ]
}

/// The coincident mate of the bottom of the lid and the top of the base (the faces face each other, sign −1), its
/// points where the lid lay before the mate.
fn lid_on_base(extra: Value) -> Value {
    old_mate(
        "F3",
        "coincident",
        json!("F2.C0@F2.1"),
        json!("F2.C1@F1.1"),
        extra,
        json!({
            "F2.C0@F2.1": piece("F2.C0@F2.1", [10.0, 5.0, 20.0], [0.0, 0.0, -1.0]),
            "F2.C1@F1.1": piece("F2.C1@F1.1", [10.0, 5.0, 5.0], [0.0, 0.0, 1.0])
        }),
        json!({"F2.1": shifted([0.0, 0.0, 20.0]), "F1.1": shifted([0.0; 3])}),
        -1.0,
    )
}

#[test]
fn a_coincident_of_two_planar_faces_holds_at_the_old_placements_anti_aligned_by_the_old_sign() {
    let mut features = base_and_lid();
    features.push(lid_on_base(Value::Null));
    let translated = translate(features, Value::Null).expect("translated");
    let [mate] = mates(&translated) else {
        panic!("one mate");
    };
    let MateKind::Coincident { a, b } = &mate.kind else {
        panic!("a coincident, got {:?}", mate.kind);
    };
    let components = translated.document.root_assembly().components();
    assert_eq!(a.path().map(|p| p.first()), Some(&components[1].name), "the lid");
    assert_eq!(b.path().map(|p| p.first()), Some(&components[0].name), "the base");
    assert_eq!(mate.alignment, Some(Alignment::AntiAligned));
    holding(&translated, &[[0.0; 3], [0.0, 0.0, 5.0]]);
}

#[test]
fn a_mate_that_does_not_hold_at_the_old_placements_ends_the_assembly_before_it() {
    let mut features = base_and_lid();
    // The lid lies 2 above the base: the coincident would move it.
    features[1] = old_insert("F2", "Lid", old_box(2.0), [0.0, 0.0, 7.0], X, Y);
    let mut mate = lid_on_base(Value::Null);
    mate["located"]["placed"]["F2.1"] = shifted([0.0, 0.0, 22.0]);
    mate["located"]["faces"]["F2.C0@F2.1"] = piece("F2.C0@F2.1", [10.0, 5.0, 22.0], [0.0, 0.0, -1.0]);
    features.push(mate);
    let translated = translate(features, Value::Null).expect("translated as far as it goes");
    let (position, id, error) = own_stop(&translated);
    assert_eq!((position, id), (2, "F3"));
    assert!(
        matches!(error, TranslationError::Unsupported(text) if text.contains("moves")),
        "{error:?}"
    );
    let document = &translated.document;
    assert!(
        document.root_assembly().mates().is_empty(),
        "the mate is taken out again"
    );
    assert!(
        document.root_assembly().components()[1]
            .pose
            .origin()
            .dist(Vec3::new(0.0, 0.0, 7.0))
            < 1e-12
    );
}

#[test]
fn a_mate_without_the_placements_of_its_components_before_it_is_not_resolved() {
    let mut features = base_and_lid();
    let mut mate = lid_on_base(Value::Null);
    mate["located"].as_object_mut().expect("an object").remove("placed");
    features.push(mate);
    let translated = translate(features, Value::Null).expect("translated as far as it goes");
    let (_, id, error) = own_stop(&translated);
    assert_eq!(id, "F3");
    assert!(
        matches!(error, TranslationError::Unresolved(text) if text.contains("placement")),
        "{error:?}"
    );
}

/// The old round bar of radius 3 and height 10, its cylinder `F2.S.o0`.
fn bar() -> Value {
    old_part(&[], &[[0.0, 0.0, 3.0]], 10.0)
}

/// The fixed bar F1 at the origin and the bar F2 at `origin`, which lay 40 further along x before its mate, and
/// the old mate F3 of `kind` between their cylinders with the further fields `extra`, applied with `sign` and `held`.
fn two_bars(kind: &str, origin: [f64; 3], extra: Value, sign: f64, held: Value) -> Vec<Value> {
    let before = [origin[0] + 40.0, origin[1], origin[2]];
    vec![
        fixed("F1", "Bar", bar(), [0.0; 3]),
        old_insert("F2", "Pin", bar(), origin, X, Y),
        old_mate_held(
            "F3",
            kind,
            json!("F2.S.o0@F2.1"),
            json!("F2.S.o0@F1.1"),
            extra,
            json!({
                "F2.S.o0@F2.1": piece("F2.S.o0@F2.1", [before[0], before[1] + 3.0, before[2] + 5.0], Y),
                "F2.S.o0@F1.1": piece("F2.S.o0@F1.1", [0.0, 3.0, 5.0], Y)
            }),
            json!({"F2.1": shifted(before), "F1.1": shifted([0.0; 3])}),
            sign,
            held,
        ),
    ]
}

#[test]
fn an_old_coincident_or_concentric_of_two_cylinders_is_a_concentric_of_their_axes() {
    for kind in ["coincident", "concentric"] {
        let translated = translate(
            two_bars(kind, [0.0, 0.0, 10.0], Value::Null, 1.0, json!({"kind": "none"})),
            Value::Null,
        )
        .expect("translated");
        let [mate] = mates(&translated) else {
            panic!("one mate");
        };
        assert!(
            matches!(mate.kind, MateKind::Concentric { .. }),
            "{kind}: {:?}",
            mate.kind
        );
        holding(&translated, &[[0.0; 3], [0.0, 0.0, 10.0]]);
    }
}

#[test]
fn an_old_coincident_of_a_cylinder_and_a_plane_is_a_distance_0_of_its_axis_from_the_plane() {
    let mate = old_mate(
        "F2",
        "coincident",
        json!("F2.S.o0@F1.1"),
        json!({"kind": "std", "id": "right"}),
        Value::Null,
        json!({"F2.S.o0@F1.1": piece("F2.S.o0@F1.1", [0.0, 3.0, 5.0], Y)}),
        json!({"F1.1": shifted([0.0; 3])}),
        1.0,
    );
    let translated =
        translate(vec![old_insert("F1", "Bar", bar(), [0.0; 3], X, Y), mate], Value::Null).expect("translated");
    let [mate] = mates(&translated) else {
        panic!("one mate");
    };
    let MateKind::Distance { b, distance, .. } = &mate.kind else {
        panic!("a distance, got {:?}", mate.kind);
    };
    assert_eq!(*distance, 0.0);
    assert!(matches!(b, MateReference::Assembly(_)), "the base plane Right");
    holding(&translated, &[[0.0; 3]]);
}

#[test]
fn an_old_lock_locks_the_two_occurrences_as_they_lie() {
    let mut features = base_and_lid();
    let mut mate = lid_on_base(Value::Null);
    mate["kind"] = json!("lock");
    // The components of its faces are all a lock needs: no located point and no placement before it.
    mate["located"] = json!({"applied": {"swapped": false, "sign": 1, "held": {"kind": "lock"}}});
    features.push(mate);
    let translated = translate(features, Value::Null).expect("translated");
    let [mate] = mates(&translated) else {
        panic!("one mate");
    };
    let MateKind::Lock { a, b, relative } = &mate.kind else {
        panic!("a lock, got {:?}", mate.kind);
    };
    for side in [a, b] {
        assert!(
            matches!(side, MateReference::On(on) if on.reference.is_none()),
            "a whole occurrence"
        );
    }
    assert!(
        relative.origin().dist(Vec3::new(0.0, 0.0, 5.0)) < 1e-12,
        "the lid in the base's coordinates"
    );
    holding(&translated, &[[0.0; 3], [0.0, 0.0, 5.0]]);
}

#[test]
fn an_old_angle_between_planes_keeps_its_limits_in_radians_with_the_old_sign() {
    // The box F2 turned a quarter about z at x = 50: its face at x = 20 faces +y, the face of F1 at x = 20 faces +x.
    let turned = [0.0, 1.0, 0.0];
    let back = [-1.0, 0.0, 0.0];
    let placement = frame([50.0, 0.0, 0.0], turned, back);
    let mate = old_mate(
        "F3",
        "angle",
        json!("F2.S.e0_1@F2.1"),
        json!("F2.S.e0_1@F1.1"),
        json!({"angle": 90, "min": 105, "max": 75, "flip": false}),
        json!({
            "F2.S.e0_1@F2.1": piece("F2.S.e0_1@F2.1", [45.0, 20.0, 2.5], turned),
            "F2.S.e0_1@F1.1": piece("F2.S.e0_1@F1.1", [20.0, 5.0, 2.5], X)
        }),
        json!({"F2.1": placement, "F1.1": shifted([0.0; 3])}),
        -1.0,
    );
    let translated = translate(
        vec![
            fixed("F1", "Base", old_box(5.0), [0.0; 3]),
            old_insert("F2", "Turned", old_box(5.0), [50.0, 0.0, 0.0], turned, back),
            mate,
        ],
        Value::Null,
    )
    .expect("translated");
    let [mate] = mates(&translated) else {
        panic!("one mate");
    };
    let MateKind::Angle { angle, .. } = mate.kind else {
        panic!("an angle, got {:?}", mate.kind);
    };
    assert!((angle - FRAC_PI_2).abs() < 1e-12);
    let (lo, hi) = mate.limits.expect("limits");
    assert!((lo - 75f64.to_radians()).abs() < 1e-12 && (hi - 105f64.to_radians()).abs() < 1e-12);
    assert_eq!(mate.alignment, Some(Alignment::AntiAligned), "the old sign");
    holding(&translated, &[[0.0; 3], [50.0, 0.0, 0.0]]);
}

#[test]
fn an_old_gear_takes_the_signed_ratio_it_held_and_a_screw_becomes_a_concentric_and_a_screw() {
    let held = |q: f64| json!({"kind": "gear", "a0": 0, "b0": 0, "sa": 1, "q": q, "world": null});
    for (flip, q, reverse) in [(false, 2.0, false), (true, -2.0, true)] {
        let features = two_bars(
            "gear",
            [10.0, 0.0, 0.0],
            json!({"ratio": 2, "flip": flip}),
            1.0,
            held(q),
        );
        let translated = translate(features, Value::Null).expect("translated");
        let [mate] = mates(&translated) else {
            panic!("one mate");
        };
        assert!(
            matches!(mate.kind, MateKind::Gear { ratio, reverse: r, .. } if ratio == 2.0 && r == reverse),
            "{:?}",
            mate.kind
        );
        holding(&translated, &[[0.0; 3], [10.0, 0.0, 0.0]]);
    }
    // A ratio the old gear did not hold is no file of the earlier application.
    let features = two_bars("gear", [10.0, 0.0, 0.0], json!({"ratio": 3}), 1.0, held(2.0));
    let translated = translate(features, Value::Null).expect("translated as far as it goes");
    assert!(matches!(own_stop(&translated).2, TranslationError::Malformed(_)));
    let screw = json!({"kind": "screw", "t0": 0, "s0": 10});
    for (pitch, flip, reverse) in [(1.5, false, false), (-1.5, false, true), (1.5, true, true)] {
        let features = two_bars(
            "screw",
            [0.0, 0.0, 10.0],
            json!({"pitch": pitch, "flip": flip}),
            -1.0,
            screw.clone(),
        );
        let translated = translate(features, Value::Null).expect("translated");
        let [concentric, coupled] = mates(&translated) else {
            panic!("two mates");
        };
        assert!(matches!(concentric.kind, MateKind::Concentric { .. }));
        assert!(
            matches!(coupled.kind, MateKind::Screw { pitch: p, reverse: r, .. } if p == 1.5 && r == reverse),
            "{:?}",
            coupled.kind
        );
        holding(&translated, &[[0.0; 3], [0.0, 0.0, 10.0]]);
    }
}

#[test]
fn an_old_width_centres_a_tab_of_two_faces_in_a_groove() {
    // The fork: two blocks with the gap from x = 10 to x = 20; the tab, 4 wide, at x = 13.
    let fork = old_part(&[[0.0, 0.0, 10.0, 10.0], [20.0, 0.0, 10.0, 10.0]], &[], 5.0);
    let tab = old_part(&[[0.0, 0.0, 4.0, 10.0]], &[], 5.0);
    let mate = old_mate(
        "F3",
        "width",
        json!("F2.S.e0_3@F2.1"),
        json!("F2.S.e0_1@F1.1"),
        json!({"a2": "F2.S.e0_1@F2.1", "b2": "F2.S.e1_3@F1.1", "flip": false}),
        json!({
            "F2.S.e0_3@F2.1": piece("F2.S.e0_3@F2.1", [13.0, 5.0, 2.5], [-1.0, 0.0, 0.0]),
            "F2.S.e0_1@F2.1": piece("F2.S.e0_1@F2.1", [17.0, 5.0, 2.5], X),
            "F2.S.e0_1@F1.1": piece("F2.S.e0_1@F1.1", [10.0, 5.0, 2.5], X),
            "F2.S.e1_3@F1.1": piece("F2.S.e1_3@F1.1", [20.0, 5.0, 2.5], [-1.0, 0.0, 0.0])
        }),
        json!({"F2.1": shifted([13.0, 0.0, 0.0]), "F1.1": shifted([0.0; 3])}),
        1.0,
    );
    let translated = translate(
        vec![
            fixed("F1", "Fork", fork, [0.0; 3]),
            old_insert("F2", "Tab", tab, [13.0, 0.0, 0.0], X, Y),
            mate,
        ],
        Value::Null,
    )
    .expect("translated");
    let [mate] = mates(&translated) else {
        panic!("one mate");
    };
    assert!(
        matches!(mate.kind, MateKind::Width { a2: Some(_), .. }),
        "{:?}",
        mate.kind
    );
    holding(&translated, &[[0.0; 3], [13.0, 0.0, 0.0]]);
}

#[test]
fn a_mate_that_did_nothing_is_suppressed_or_left_out_with_a_note() {
    let mut features = base_and_lid();
    let mut suppressed = lid_on_base(Value::Null);
    suppressed["suppressed"] = json!(true);
    features.push(suppressed);
    // A failed mate whose face the old assembly did not have.
    let mut failed = lid_on_base(Value::Null);
    failed["id"] = json!("F4");
    failed["located"]["faces"]["F2.C1@F1.1"] = json!([]);
    failed["located"]["after"] = json!({"error": "missingReference"});
    features.push(failed);
    let translated = translate(features, Value::Null).expect("translated");
    let [mate] = mates(&translated) else {
        panic!("the suppressed mate only");
    };
    assert!(mate.suppressed);
    assert!(
        translated
            .notes
            .iter()
            .any(|n| n.contains("F4") && n.contains("did nothing"))
    );
    holding(&translated, &[[0.0; 3], [0.0, 0.0, 5.0]]);
}

#[test]
fn every_field_of_a_mate_is_read_and_a_kind_not_translated_yet_ends_the_assembly() {
    // The fields of another kind the coincident was switched from, which the old coincident did not read.
    let mut features = base_and_lid();
    features.push(lid_on_base(
        json!({"distance": 4, "ratio": 2, "at": "center", "flip": false}),
    ));
    assert_eq!(mates(&translate(features, Value::Null).expect("translated")).len(), 1);
    let unread = {
        let mut features = base_and_lid();
        features.push(lid_on_base(json!({"tolerance": 0.1})));
        translate(features, Value::Null).expect("translated as far as it goes")
    };
    assert!(matches!(own_stop(&unread).2, TranslationError::Unsupported(text) if text.contains("tolerance")));
    let hinge = {
        let mut features = base_and_lid();
        let mut mate = lid_on_base(Value::Null);
        mate["kind"] = json!("hinge");
        features.push(mate);
        translate(features, Value::Null).expect("translated as far as it goes")
    };
    assert!(matches!(own_stop(&hinge).2, TranslationError::Unsupported(text) if text.contains("hinge")));
}

#[test]
fn a_face_inside_an_embedded_assembly_is_reached_through_its_marks() {
    let inner = located("assembly", vec![fixed("F1", "Box", old_box(5.0), [0.0, 20.0, 0.0])]);
    let mate = old_mate(
        "F3",
        "coincident",
        json!("F2.C0@F1.1@F2.1"),
        json!("F2.C1@F1.1"),
        Value::Null,
        json!({
            "F2.C0@F1.1@F2.1": piece("F2.C0@F1.1@F2.1", [110.0, 25.0, 30.0], [0.0, 0.0, -1.0]),
            "F2.C1@F1.1": piece("F2.C1@F1.1", [10.0, 5.0, 5.0], [0.0, 0.0, 1.0])
        }),
        json!({"F2.1": shifted([100.0, 0.0, 30.0]), "F1.1": shifted([0.0; 3])}),
        -1.0,
    );
    let translated = translate(
        vec![
            fixed("F1", "Base", old_box(5.0), [0.0; 3]),
            old_insert("F2", "Inner", inner, [100.0, 0.0, 5.0], X, Y),
            mate,
        ],
        Value::Null,
    )
    .expect("translated");
    let [mate] = mates(&translated) else {
        panic!("one mate");
    };
    let MateKind::Coincident { a, .. } = &mate.kind else {
        panic!("a coincident, got {:?}", mate.kind);
    };
    assert_eq!(
        a.path().map(|p| p.names().len()),
        Some(2),
        "the box inside the sub-assembly"
    );
    holding(&translated, &[[0.0; 3], [100.0, 0.0, 5.0]]);
}

#[test]
fn the_old_pairing_takes_a_circle_in_the_form_of_the_other_side() {
    use ElementKind::{Circle, Cylinder, Line, Plane, Point, Sphere};
    let axis = Form::Axis { round: false };
    assert_eq!(paired(Circle, Plane), Ok((Form::Plane, Form::Plane)));
    assert_eq!(paired(Point, Circle), Ok((Form::Point, Form::Point)));
    assert_eq!(paired(Circle, Circle), Ok((axis, axis)));
    assert_eq!(paired(Circle, Line), Ok((axis, axis)));
    assert_eq!(paired(Cylinder, Plane), Ok((Form::Axis { round: true }, Form::Plane)));
    assert!(matches!(paired(Sphere, Plane), Err(TranslationError::Unsupported(_))));
}

#[test]
fn the_marks_of_a_face_name_decode_to_the_path_of_its_component() {
    let name = |n: u32| pm_naming::Name::numbered(None, pm_naming::Token::Component, n);
    let component = |n: u32, inner: Option<Inserts>| Inserted::Component {
        component: name(n),
        inner,
    };
    let mut inner = Inserts::new();
    inner.insert("F1".to_string(), component(7, None));
    let mut inserts = Inserts::new();
    inserts.insert("F2".to_string(), component(1, Some(inner)));
    inserts.insert("F3".to_string(), component(2, None));
    // The pattern F12 of the insert F3: its copy 2 stands as the member 9.
    let copies = [("F3.1@F12.2".to_string(), name(9))].into_iter().collect();
    inserts.insert("F12".to_string(), Inserted::Copies(copies));
    let (path, unit) = occurrence(&inserts, "F2.C1@F1.1@F2.1").expect("decoded");
    assert_eq!((path.names(), unit), (&[name(1), name(7)][..], "F2.1"));
    // A mark inside a part belongs to the name of the face in that part.
    let (path, unit) = occurrence(&inserts, "F4.S.h1@F5.4@F3.1").expect("decoded");
    assert_eq!((path.names(), unit), (&[name(2)][..], "F3.1"));
    // A copy: the member that stands for it, keyed by its marks from its insert on.
    let (path, unit) = occurrence(&inserts, "F2.C0@F3.1@F12.2").expect("decoded");
    assert_eq!((path.names(), unit), (&[name(9)][..], "F3.1@F12.2"));
    for (face, unresolved) in [
        ("F2.C0@F3.1@F12.3", true),
        ("F2.C1@F9.1", true),
        ("F2.C1@F3.2", false),
        ("F2.C1", false),
        ("F2.C1@F2.1", false),
        ("F2.C1@F12.2", false),
    ] {
        match (unresolved, occurrence(&inserts, face)) {
            (true, Err(TranslationError::Unresolved(_))) | (false, Err(TranslationError::Malformed(_))) => {}
            other => panic!("{face}: {other:?}"),
        }
    }
}
