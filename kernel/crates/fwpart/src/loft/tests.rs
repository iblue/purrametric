use pm_analysis::prelude::*;
use pm_features::Feature;
use pm_numerics::{asin, sin};
use pm_operations::GuideInfluence;
use serde_json::{Value, json};

use crate::TranslationError;
use crate::tests::{Translated, translate};

/// The radius of the arcs of the guides of [`guided`]: through two points 10 apart and 2 out from their chord halfway,
/// (5² + 2²) / (2 · 2).
const GUIDE_RADIUS: f64 = 7.25;

/// How far the volume of the loft of [`guided`] to the next sharp side edge lies from the earlier kernel's at most,
/// relatively: the earlier kernel blended the moves of a stretch where the kernel fits their affine map, and the two
/// differ by 0.02 % here; a tenth of a percent bounds that and catches a stretch cut or moved otherwise.
const EARLIER_SHARP: f64 = 1e-3;

/// The old rectangle `id` from (0, 0) to (20, 10) on `plane`, with the block `located`.
fn rectangle(id: &str, plane: Value, located: Value) -> Value {
    json!({
        "id": id, "type": "sketch", "plane": plane, "located": located,
        "points": [
            {"id": "p1", "x": 0, "y": 0}, {"id": "p2", "x": 20, "y": 0},
            {"id": "p3", "x": 20, "y": 10}, {"id": "p4", "x": 0, "y": 10}
        ],
        "entities": [
            {"id": "e1", "type": "line", "p1": "p1", "p2": "p2"}, {"id": "e2", "type": "line", "p1": "p2", "p2": "p3"},
            {"id": "e3", "type": "line", "p1": "p3", "p2": "p4"}, {"id": "e4", "type": "line", "p1": "p4", "p2": "p1"}
        ],
        "constraints": []
    })
}

/// The old part of a loft `loft` (its `id`, `type` and `sketches` added): the rectangle from (0, 0) to (20, 10) on the
/// old front plane (the x-y plane) and the same 10 above it, `F1` and `F3`, and in the plane y = 5 the arcs `g1` and
/// `g2` of [`GUIDE_RADIUS`] in `F5` through the middles of their sides x = 20 and x = 0, bulging out by 2 halfway up.
fn guided(loft: Value) -> Vec<Value> {
    let mut loft = loft;
    loft["id"] = json!("F6");
    loft["type"] = json!("loft");
    loft["sketches"] = json!(["F1", "F3"]);
    vec![
        rectangle("F1", json!({"kind": "std", "id": "front"}), Value::Null),
        json!({"id": "F2", "type": "plane", "mode": "offset", "base": {"kind": "std", "id": "front"}, "offset": 10}),
        rectangle(
            "F3",
            json!({"kind": "feature", "id": "F2"}),
            json!({"frame": {"origin": [0, 0, 10], "x": [1, 0, 0], "y": [0, 1, 0], "z": [0, 0, 1]}}),
        ),
        // The old top plane has the normal +y and the sketch y along −z.
        json!({"id": "F4", "type": "plane", "mode": "offset", "base": {"kind": "std", "id": "top"}, "offset": 5}),
        json!({
            "id": "F5", "type": "sketch", "plane": {"kind": "feature", "id": "F4"},
            "located": {"frame": {"origin": [0, 5, 0], "x": [1, 0, 0], "y": [0, 0, -1], "z": [0, 1, 0]}},
            "points": [
                {"id": "c1", "x": 14.75, "y": -5}, {"id": "a1", "x": 20, "y": -10}, {"id": "b1", "x": 20, "y": 0},
                {"id": "c2", "x": 5.25, "y": -5}, {"id": "a2", "x": 0, "y": 0}, {"id": "b2", "x": 0, "y": -10}
            ],
            "entities": [
                {"id": "g1", "type": "arc", "c": "c1", "p1": "a1", "p2": "b1"},
                {"id": "g2", "type": "arc", "c": "c2", "p1": "a2", "p2": "b2"}
            ],
            "constraints": []
        }),
        loft,
    ]
}

/// The two guides of [`guided`], each with the extra fields `extra`.
fn guides(extra: [Value; 2]) -> Value {
    let mut all = Vec::new();
    for (entity, extra) in ["g1", "g2"].into_iter().zip(extra) {
        let mut guide = json!({"kind": "sketchCurve", "sketch": "F5", "entity": entity});
        if let Value::Object(fields) = extra {
            guide.as_object_mut().expect("an object").extend(fields);
        }
        all.push(guide);
    }
    Value::Array(all)
}

/// The area the arc of a guide of [`guided`] encloses with its chord, ρ² (θ − sin θ) / 2 with the angle θ = 2 asin(5 /
/// ρ) of the chord of 10: the integral of the move of a guide over the height.
fn bulge_area() -> f64 {
    let theta = 2.0 * asin(5.0 / GUIDE_RADIUS);
    GUIDE_RADIUS * GUIDE_RADIUS * (theta - sin(theta)) / 2.0
}

/// The volume of the solid of a translation, which has one.
fn volume(translation: &Translated) -> f64 {
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let state = translation.part.current();
    let solids: Vec<f64> = state
        .bodies()
        .iter()
        .filter_map(|&b| {
            state
                .world()
                .body(b)
                .measure()
                .expect("measurable")
                .mass
                .map(|m| m.volume)
        })
        .collect();
    assert_eq!(solids.len(), 1, "{solids:?}");
    solids[0]
}

/// The influence of the guides of the loft of a translation, its last feature.
fn influence(translation: &Translated) -> GuideInfluence {
    match translation.part.features().last().expect("a feature") {
        Feature::Loft(loft) => loft.influence(),
        other => panic!("a loft, not {}", other.name().to_text()),
    }
}

/// Asserts that `volume` is `expected` to a millionth.
fn assert_volume(volume: f64, expected: f64) {
    assert!(
        (volume - expected).abs() < 1e-6 * expected,
        "{volume} instead of {expected}"
    );
}

/// Whether the old part of `features` is unsupported.
fn unsupported(features: Vec<Value>) -> bool {
    matches!(translate(features).err(), Some(TranslationError::Unsupported(_)))
}

#[test]
fn an_old_loft_without_guides_is_the_loft_of_its_sketches() {
    let translation = translate(guided(json!({"op": "add", "guides": []}))).expect("translated");
    assert_volume(volume(&translation), 2000.0);
}

#[test]
fn old_guides_by_default_reach_to_the_next_guide() {
    // Every point of a rectangle moves by the moves of the two guides beside it, blended by the fraction of the way
    // round between them (30 each way): the corners, a sixth of the way from a guide, by ±2/3 of its move b. Each
    // section is 20 + 4b/3 wide at its long sides and 20 + 2b at the guides, 200 + 50b/3 in area. The earlier kernel
    // gives 2229.17873, the same to 1e-7.
    let translation =
        translate(guided(json!({"op": "add", "guides": guides([json!({}), json!({})])}))).expect("translated");
    assert_eq!(influence(&translation), GuideInfluence::ToNextGuide);
    assert_volume(volume(&translation), 2000.0 + 50.0 / 3.0 * bulge_area());
    let next = guides([
        json!({"influence": "next"}),
        json!({"influence": "next", "tangency": "none"}),
    ]);
    let named = translate(guided(json!({"op": "add", "guides": next}))).expect("translated");
    assert_volume(volume(&named), volume(&translation));
}

#[test]
fn old_guides_that_reach_to_the_next_sharp_joint_reach_to_the_next_sharp_side_edge() {
    // The sides of the guides tilt about the kept corners out to the guides, the other sides stay. The guides run with
    // their angle, not with the height, so the points of the sides between a corner and a guide do not move
    // horizontally, and the volume has no closed form; the earlier kernel, which blended the moves of the same
    // stretches, gives 2136.096.
    let sharp = guides([json!({"influence": "sharp"}), json!({"influence": "sharp"})]);
    let translation = translate(guided(json!({"op": "add", "guides": sharp}))).expect("translated");
    assert_eq!(influence(&translation), GuideInfluence::ToNextSharp);
    let (measured, earlier) = (volume(&translation), 2136.096);
    assert!(
        (measured - earlier).abs() < EARLIER_SHARP * earlier,
        "{measured} against {earlier}"
    );
    // Less than with the influence to the next guide, which moves the long sides as well.
    assert!(measured < 2000.0 + 50.0 / 3.0 * bulge_area());
}

#[test]
fn the_connectors_of_a_guided_loft_are_left_out_as_the_old_loft_left_them_out() {
    let plain = translate(guided(json!({"op": "add", "guides": guides([json!({}), json!({})])}))).expect("translated");
    for connectors in [json!([null, 0.5]), json!([[0.1, 0.6], [0.2, 0.7]])] {
        let loft = json!({"op": "add", "guides": guides([json!({}), json!({})]), "connectors": connectors});
        let translation = translate(guided(loft)).expect("translated");
        assert_volume(volume(&translation), volume(&plain));
    }
}

#[test]
fn fields_that_set_nothing_are_no_condition() {
    // A condition switched off, a continuity without a tangent, a centre line's options without one and connectors
    // without a start on any section.
    let loft = json!({
        "op": "add", "guides": [], "startNormal": false, "endTangent": null, "startContinuity": "G2",
        "followNormal": true, "sections": 12, "connectors": [null, null], "name": "Grip", "visible": false, "num": 3
    });
    let translation = translate(guided(loft)).expect("translated");
    assert_volume(volume(&translation), 2000.0);
}

#[test]
fn what_the_loft_has_no_counterpart_for_is_unsupported() {
    let two = || guides([json!({}), json!({})]);
    let cases = [
        json!({"op": "add", "guides": [], "centreLine": {"sketch": "F5"}}),
        json!({"op": "add", "guides": [], "startNormal": 1}),
        json!({"op": "add", "guides": [], "endTangent": true}),
        json!({"op": "add", "guides": [], "connectors": [0.25, null]}),
        json!({"op": "add", "guides": guides([json!({"influence": "global"}), json!({"influence": "global"})])}),
        json!({"op": "add", "guides": guides([json!({"influence": "sharp"}), json!({})])}),
        json!({"op": "add", "guides": guides([json!({"tangency": "tangent"}), json!({})])}),
        json!({"op": "add", "guides": [two()[0].clone()]}),
        json!({"op": "add", "guides": [], "profiles": [{"sketch": "F1"}, {"edges": []}]}),
        // A field of a guide the translation does not read.
        json!({"op": "add", "guides": guides([json!({"weight": 2}), json!({})])}),
    ];
    for loft in cases {
        assert!(unsupported(guided(loft.clone())), "{loft}");
    }
}

#[test]
fn an_unknown_influence_or_tangency_is_malformed() {
    for extra in [json!({"influence": "far"}), json!({"tangency": "smooth"})] {
        let loft = json!({"op": "add", "guides": guides([extra.clone(), json!({})])});
        let error = translate(guided(loft)).err();
        assert!(
            matches!(error, Some(TranslationError::Malformed(_))),
            "{extra}: {error:?}"
        );
    }
}

/// The old part of two planar surfaces of the rectangles from (0, 0) to (20, 10), `F2` on the old front plane (z = 0)
/// and `F5` 10 above it, and a surface loft `F6` between edges of their rims: `lower` and `upper` are the middles of
/// the edges each section names.
fn lofted_rims(lower: &[[f64; 3]], upper: &[[f64; 3]]) -> Vec<Value> {
    let face = |id: &str, z: f64| json!([{"name": format!("{id}.P"), "at": [10, 5, z], "normal": [0, 0, 1]}]);
    let edges = |sheet: &str, middles: &[[f64; 3]]| {
        let edges: Vec<Value> = middles
            .iter()
            .map(|at| json!({"faces": [format!("{sheet}.P")], "at": at, "edge": at}))
            .collect();
        json!({ "edges": edges })
    };
    vec![
        rectangle("F1", json!({"kind": "std", "id": "front"}), Value::Null),
        json!({"id": "F2", "type": "surfacePlanar", "sketch": "F1"}),
        json!({"id": "F3", "type": "plane", "mode": "offset", "base": {"kind": "std", "id": "front"}, "offset": 10}),
        rectangle(
            "F4",
            json!({"kind": "feature", "id": "F3"}),
            json!({"frame": {"origin": [0, 0, 10], "x": [1, 0, 0], "y": [0, 1, 0], "z": [0, 0, 1]}}),
        ),
        json!({"id": "F5", "type": "surfacePlanar", "sketch": "F4"}),
        json!({
            "id": "F6", "type": "loft", "op": "add", "surface": true, "sketches": [], "guides": [],
            "profiles": [edges("F2", lower), edges("F5", upper)],
            "located": {"faces": {"F2.P": face("F2", 0.0), "F5.P": face("F5", 10.0)}}
        }),
    ]
}

/// The area of the sheets of a translation.
fn sheet_area(translation: &Translated) -> f64 {
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let state = translation.part.current();
    state
        .bodies()
        .iter()
        .map(|&b| state.world().body(b).measure().expect("measurable"))
        .filter(|m| m.mass.is_none())
        .map(|m| m.area)
        .sum()
}

#[test]
fn an_open_section_of_edges_closes_along_the_rim_of_its_sheet_where_another_section_is_closed() {
    let rim = [
        [10.0, 0.0, 10.0],
        [20.0, 5.0, 10.0],
        [10.0, 10.0, 10.0],
        [0.0, 5.0, 10.0],
    ];
    // One edge of the lower rectangle and the whole rim of the upper one: the lower section is its whole rim too, and
    // the loft is the side of a box 20 × 10 × 10 (60 · 10) beside the two rectangles (200 each).
    let closed = translate(lofted_rims(&[[10.0, 0.0, 0.0]], &rim)).expect("translated");
    let area = sheet_area(&closed);
    assert!((area - 1000.0).abs() < 1e-6, "{area}");
    // Both sections one edge: an open strip between the two edges (20 · 10), as the old loft lofted open chains.
    let open = translate(lofted_rims(&[[10.0, 0.0, 0.0]], &[[10.0, 0.0, 10.0]])).expect("translated");
    let area = sheet_area(&open);
    assert!((area - 600.0).abs() < 1e-6, "{area}");
}
