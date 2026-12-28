//! Tests of the translation of old sheet features this module translates onto the shapes and ends of Extend Surface,
//! the tolerance of a Knit, a fill whose curves leave a gap at a corner and the band of a Delete Face that fills two
//! holes of one face. Each old part is located as the earlier code base located it, and each test names what the
//! earlier kernel built of it.

use pm_analysis::prelude::*;
use pm_naming::Token;
use pm_numerics::{LINEAR_RESOLUTION, Vec2};
use pm_topology::BodyKind;
use serde_json::{Value, json};

use crate::TranslationError;
use crate::tests::{Translated, translate};

/// Whether `a` and `b` agree within the share `share` of `b`.
fn within(a: f64, b: f64, share: f64) -> bool {
    (a - b).abs() <= share * b.abs()
}

/// The volume of the one solid of the last state of `translation`.
fn volume(translation: &Translated) -> f64 {
    let state = translation.part.current();
    let solids: Vec<f64> = state
        .bodies()
        .iter()
        .map(|&b| state.world().body(b))
        .filter(|b| b.kind() == BodyKind::Solid)
        .map(|b| {
            b.measure()
                .expect("measurable")
                .mass
                .expect("a solid has a mass")
                .volume
        })
        .collect();
    let [volume] = solids[..] else {
        panic!("one solid, got {solids:?}");
    };
    volume
}

/// The lampshade of the probe parts: the old sketch of a degree-5 control polygon from (64, 0) to (25, 76) in the
/// plane front, and its sheet revolved about the y axis, `F2`.
fn lampshade() -> Vec<Value> {
    let points = [(64, 0), (50, 10), (44, 34), (34, 58), (28, 66), (25, 76)];
    let mut sketch_points: Vec<Value> = vec![json!({"id": "O", "x": 0, "y": 0, "fixed": true})];
    for (k, (x, y)) in points.iter().enumerate() {
        sketch_points.push(json!({"id": format!("p{}", k + 1), "x": x, "y": y}));
    }
    sketch_points.push(json!({"id": "a0", "x": 0, "y": -20}));
    sketch_points.push(json!({"id": "a1", "x": 0, "y": 100}));
    vec![
        json!({
            "id": "F1", "type": "sketch", "plane": {"kind": "std", "id": "front"}, "points": sketch_points,
            "entities": [
                {"id": "wall", "type": "cvspline", "pts": ["p1", "p2", "p3", "p4", "p5", "p6"], "degree": 5},
                {"id": "ax", "type": "line", "p1": "a0", "p2": "a1", "construction": true}
            ],
            "constraints": [], "visible": false, "located": null
        }),
        json!({"id": "F2", "type": "surfaceRevolve", "sketch": "F1", "axis": "ax", "angle": 360, "located": {}}),
    ]
}

/// The located block of a feature that names the wall of the lampshade.
fn wall_located() -> Value {
    json!({"faces": {"F2.S.wall": [{
        "name": "F2.S.wall", "at": [32.50436689143592, 52.73820515469404, 13.270372887511739],
        "normal": [0.846126409789824, 0.4058806284615002, 0.3454432139959917]
    }]}})
}

/// The old extend `F3` of the lower rim of the lampshade by 14 in the shape `shape`.
fn lower_rim(shape: &str) -> Value {
    json!({
        "id": "F3", "type": "extend", "distance": 14, "shape": shape,
        "edges": [{"faces": ["F2.S.wall"], "at": [-64, 0, 0], "edge": [-64, 0, -7.83773951454306e-15]}],
        "located": wall_located()
    })
}

/// The old thickening `F6` of the sheet `key` by 1.2 to its front, which the earlier kernel measures by its volume,
/// with the faces of that sheet as the earlier kernel located them: the wall and the face `added` the extension added,
/// at `at` with the normal `normal`.
fn thickened(key: &str, added: &str, at: [f64; 3], normal: [f64; 3]) -> Value {
    json!({
        "id": "F6", "type": "thicken", "surface": key, "thickness": 1.2, "side": "front", "op": "add",
        "located": {"sheets": {key: [
            {"name": "F2.S.wall", "at": [32.50436689143592, 52.73820515469404, 13.270372887511739],
             "normal": [0.846126409789824, 0.4058806284615002, 0.3454432139959917]},
            {"name": added, "at": at, "normal": normal}
        ]}}
    })
}

#[test]
fn an_old_soft_or_linear_extend_adds_the_face_the_old_one_did() {
    // The lower rim by 14, thickened by 1.2: 35172.994 mm³ soft and 35218.546 linear by the earlier kernel, 27824.503
    // the wall alone.
    let soft = (
        [-71.0153837215748, -3.8895933844444954, -8.610038987473427],
        [-0.36186590230138016, 0.9311971874621412, -0.04387330411771753],
    );
    let linear = (
        [-70.47096444010798, -4.990730146937586, -8.544032567550227],
        [-0.5770127384990541, 0.8137334712067308, -0.06995811209336068],
    );
    for (shape, earlier, (at, normal)) in [("soft", 35_172.993_715, soft), ("linear", 35_218.546_494, linear)] {
        let mut features = lampshade();
        features.push(lower_rim(shape));
        features.push(thickened("F3", "F3.X0", at, normal));
        let translation = translate(features).expect("translated");
        assert!(translation.result.is_ok(), "{shape}: {:?}", translation.result);
        let got = volume(&translation);
        assert!(within(got, earlier, 1e-4), "{shape}: {got} against {earlier}");
    }
}

#[test]
fn an_old_linear_extend_up_to_a_plane_ends_on_it() {
    // The upper rim up to the plane 84 above top, thickened by 1.2: 29359.471 mm³ by the earlier kernel.
    let mut features = lampshade();
    features.push(json!({
        "id": "F4", "type": "plane", "mode": "offset", "base": {"kind": "std", "id": "top"}, "offset": 84,
        "flip": false,
        "located": {"after": {"plane": {"origin": [0, 84, 0], "x": [1, 0, 0], "y": [0, 0, -1], "z": [0, 1, 0]}}}
    }));
    features.push(json!({
        "id": "F5", "type": "extend", "distance": 5, "shape": "linear", "end": "surface",
        "target": {"kind": "feature", "id": "F4"},
        "edges": [{"faces": ["F2.S.wall"], "at": [-25, 76, 0], "edge": [-25, 76, -3.061616997868383e-15]}],
        "located": wall_located()
    }));
    features.push(thickened(
        "F5",
        "F5.X0",
        [21.722168473669395, 80.90650103359907, 9.03971896758242],
        [0.8843089083153354, 0.2873478855663912, 0.3680067218607072],
    ));
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let got = volume(&translation);
    assert!(within(got, 29_359.470_816, 1e-4), "{got}");
}

#[test]
fn an_old_extend_of_a_shape_or_end_this_kernel_builds_otherwise_is_unsupported() {
    // The soft sections up to a surface had one length in the old part, cut at the target; a reflective shape and an
    // end at a vertex have no counterpart; an extension up to a surface left untrimmed ran past it.
    let cases = [
        json!({"shape": "soft", "end": "surface", "target": {"kind": "std", "id": "top"}}),
        json!({"shape": "reflective"}),
        json!({"shape": "linear", "end": "vertex"}),
        json!({"shape": "linear", "end": "surface", "target": {"kind": "std", "id": "top"}, "trim": false}),
        json!({"shape": "linear", "end": "surface", "target": {"kind": "surface", "id": "F2"}}),
    ];
    for case in cases {
        let mut extend = lower_rim("same");
        for (key, value) in case.as_object().expect("an object") {
            extend[key] = value.clone();
        }
        let mut features = lampshade();
        features.push(extend);
        match translate(features) {
            Err(TranslationError::Unsupported(_)) => {}
            other => panic!("{case}: unsupported, got {:?}", other.map(|t| t.result)),
        }
    }
}

/// The old sketch `id` on the plane `plane` of the closed polyline through `corners`, its last line back to the first.
fn polyline(id: &str, plane: Value, corners: &[(f64, f64)]) -> Value {
    let points: Vec<Value> = corners
        .iter()
        .enumerate()
        .map(|(k, &(x, y))| json!({"id": format!("p{}", k + 1), "x": x, "y": y}))
        .collect();
    let entities: Vec<Value> = (0..corners.len())
        .map(|k| {
            json!({
                "id": format!("e{}", k + 1), "type": "line",
                "p1": format!("p{}", k + 1), "p2": format!("p{}", (k + 1) % corners.len() + 1)
            })
        })
        .collect();
    json!({
        "id": id, "type": "sketch", "plane": plane, "points": points, "entities": entities, "constraints": [],
        "visible": false, "located": null
    })
}

/// The sides of the rectangle whose corner a gap leaves open ([`bridged_rectangle`]).
const RECTANGLE: Vec2 = Vec2::new(20.0, 10.0);

/// The step from the end of its first side to the start of the second, 0.34 µm long: more than two exact ends may lie
/// apart, far less than what a Vertex may span.
const GAP: Vec2 = Vec2::new(0.00034, 0.000_042_3);

/// The rectangle [`RECTANGLE`] in the plane front with its first corner at `corner`, whose second corner a line over
/// [`GAP`] bridges, `F1`: its lines e1 to e5, e2 the bridge.
fn bridged_rectangle(corner: Vec2) -> Value {
    let (x, y) = (corner.x, corner.y);
    polyline(
        "F1",
        json!({"kind": "std", "id": "front"}),
        &[
            (x, y),
            (x + RECTANGLE.x, y),
            (x + RECTANGLE.x + GAP.x, y + GAP.y),
            (x + RECTANGLE.x, y + RECTANGLE.y),
            (x, y + RECTANGLE.y),
        ],
    )
}

/// The old fill `F2` of the lines of `F1` but the bridge.
fn fill_without_bridge() -> Value {
    let curve = |e: &str| json!({"kind": "sketchCurve", "sketch": "F1", "entity": e});
    json!({
        "id": "F2", "type": "fill", "edges": [curve("e1"), curve("e3"), curve("e4"), curve("e5")], "merge": false,
        "continuity": "G0", "fairing": "meowNURBS", "located": {}
    })
}

#[test]
fn an_old_fill_whose_curves_leave_a_corner_bridged_is_closed_there() {
    // Thickened by 1, the rectangle with the gap closed by a line has the volume of its area. The fill joins the two ends
    // in one Vertex instead, as the old fill did, and no Edge runs between them. An area measured as the integral of
    // r × dr / 2 along the Edges lacks the part over the gap: the triangle of the gap and the point r is taken from, at
    // most half of the gap times the largest lever within the rectangle, its diagonal.
    let exact = RECTANGLE.x * RECTANGLE.y + GAP.x * RECTANGLE.y / 2.0;
    let sliver = GAP.length() * RECTANGLE.length() / 2.0;
    // Moved by a metre, the solid is the same: the lever is one within the rectangle, not the way to the origin.
    for corner in [Vec2::ZERO, Vec2::new(1000.0, 0.0), Vec2::new(0.0, 1000.0)] {
        let inside = corner + Vec2::new(7.73374741600202, 3.183098861837907);
        let features = vec![
            bridged_rectangle(corner),
            fill_without_bridge(),
            json!({
                "id": "F3", "type": "thicken", "surface": "F2", "thickness": 1, "side": "front", "op": "add",
                "located": {"sheets": {"F2": [{"name": "F2.F", "at": [inside.x, inside.y, 0], "normal": [0, 0, 1]}]}}
            }),
        ];
        let translation = translate(features).expect("translated");
        assert!(translation.result.is_ok(), "{:?}", translation.result);
        let filled = translation.part.state_after(1).expect("computed");
        let [sheet] = filled.bodies()[..] else {
            panic!("the fill alone, got {:?}", filled.bodies());
        };
        let world = filled.world();
        let body = world.body(sheet);
        assert_eq!((body.edges().count(), body.vertices().count()), (4, 4));
        let spans = body
            .vertices()
            .any(|vertex| vertex.tolerance() >= GAP.length() - LINEAR_RESOLUTION);
        assert!(spans, "a Vertex covers the gap");
        assert_eq!(world.deep_check(Some(sheet)), vec![]);
        let got = volume(&translation);
        assert!((got - exact).abs() <= sliver, "{got} against {exact} at {corner:?}");
    }
}

/// The open box of the knits with a tolerance: the walls `F2` over the rectangle of 20 by 10 in the plane front, 5
/// high, its bottom `F4`, and a lid `F7` 5 above front whose side at x = 0 lies `shift` inside the walls, a gap along
/// that wall.
fn box_with_lid(shift: f64) -> Vec<Value> {
    let front = json!({"kind": "std", "id": "front"});
    let rectangle = [(0.0, 0.0), (20.0, 0.0), (20.0, 10.0), (0.0, 10.0)];
    let lid = [(shift, 0.0), (20.0, 0.0), (20.0, 10.0), (shift, 10.0)];
    vec![
        polyline("F1", front.clone(), &rectangle),
        json!({
            "id": "F2", "type": "surfaceExtrude", "sketch": "F1", "end": "blind", "depth": 5, "flip": false,
            "located": {"direction": [0, 0, 1]}
        }),
        polyline("F3", front.clone(), &rectangle),
        json!({"id": "F4", "type": "surfacePlanar", "sketch": "F3"}),
        json!({
            "id": "F5", "type": "plane", "mode": "offset", "base": front, "offset": 5, "flip": false,
            "located": {"after": {"plane": {"origin": [0, 0, 5], "x": [1, 0, 0], "y": [0, 1, 0], "z": [0, 0, 1]}}}
        }),
        {
            let mut sketch = polyline("F6", json!({"kind": "feature", "id": "F5"}), &lid);
            sketch["located"] = json!({"frame": {"origin": [0, 0, 5], "x": [1, 0, 0], "y": [0, 1, 0], "z": [0, 0, 1]}});
            sketch
        },
        json!({"id": "F7", "type": "surfacePlanar", "sketch": "F6"}),
    ]
}

#[test]
fn an_old_knit_joins_what_lies_within_its_tolerance() {
    // The lid leaves a gap of 0.3 µm along a wall: the knit with a tolerance of 0.41 µm closes the box, 999.995 mm³ by
    // the earlier kernel; with 0.2 µm it stays open there, as the old knit did (knitNotClosed).
    // The faces of the three sheets as the earlier kernel located them for the knit.
    let sheets = json!({
        "F2": [
            {"name": "F2.S.e1", "at": [6.366197723675814, 0, 3.066563145999495], "normal": [0, -1, 0]},
            {"name": "F2.S.e2", "at": [20, 3.183098861837907, 2.36625258399798], "normal": [1, 0, 0]},
            {"name": "F2.S.e3", "at": [13.633802276324186, 10, 3.066563145999495], "normal": [0, 1, 0]},
            {"name": "F2.S.e4", "at": [0, 6.816901138162093, 2.36625258399798], "normal": [-1, 0, 0]}
        ],
        "F4": [{"name": "F4.P", "at": [6.366197723675814, 4.73250516799596, 0], "normal": [0, 0, 1]}],
        "F7": [{"name": "F7.P", "at": [6.3664022307099595, 6.13312629199899, 5], "normal": [0, 0, 1]}]
    });
    let knit = |tolerance: f64| {
        json!({
            "id": "F8", "type": "knit", "surfaces": ["F2", "F4", "F7"], "solid": true, "tolerance": tolerance,
            "located": {"sheets": sheets}
        })
    };
    let mut features = box_with_lid(0.0003);
    features.push(knit(0.00041));
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    // The joined edge is the wall's, so the lid here reaches the wall where the earlier one kept its edge 0.3 µm inside:
    // the two volumes differ by at most the strip of the gap, the tolerance times the side of 10 times the height of 5.
    let strip = 0.000_41 * 10.0 * 5.0;
    assert!(
        (volume(&translation) - 999.995).abs() <= strip,
        "{}",
        volume(&translation)
    );
    let knits: Vec<_> = translation
        .part
        .features()
        .iter()
        .filter(|f| f.kind() == Token::Knit)
        .collect();
    assert_eq!(knits.len(), 1);

    let mut features = box_with_lid(0.0003);
    features.push(knit(0.0002));
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_err(), "the box stays open");
}

/// The ring of 20 and 10 in radius extruded by 10, `F2`, its bottom deleted and filled by the old Delete Face `F3`.
fn filled_ring() -> Vec<Value> {
    vec![
        json!({
            "id": "F1", "type": "sketch", "plane": {"kind": "std", "id": "top"},
            "points": [{"id": "O", "x": 0, "y": 0, "fixed": true}],
            "entities": [{"id": "e1", "type": "circle", "c": "O", "r": 20}, {"id": "e2", "type": "circle", "c": "O", "r": 10}],
            "constraints": [], "visible": false, "located": null
        }),
        json!({"id": "F2", "type": "extrude", "op": "add", "end": "blind", "depth": 10, "flip": false, "sketch": "F1"}),
        json!({
            "id": "F3", "type": "deleteFace", "faces": ["F2.C0"], "mode": "fill", "continuity": "G0", "edges": [],
            "located": {"faces": {"F2.C0": [{
                "name": "F2.C0", "at": [-4.972756697657434, 0, 14.38646244992772], "normal": [0, -1, 0]
            }]}}
        }),
    ]
}

#[test]
fn an_old_delete_face_fills_two_holes_of_one_face_by_a_band_where_their_patches_cross() {
    // The bottom of a ring: a disc in each of its circles would lie on each other and run through the inner wall, so
    // the old Delete Face filled the ring between them; the solid is the ring again, π (20² − 10²) · 10 mm³.
    let translation = translate(filled_ring()).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    assert!(
        within(volume(&translation), 9_424.777_960_769, 1e-6),
        "{}",
        volume(&translation)
    );
    let fills = translation
        .part
        .features()
        .iter()
        .filter(|f| f.kind() == Token::MeowNurbs)
        .count();
    assert_eq!(fills, 1, "one band, the patches gone");
}

#[test]
fn an_old_solid_knit_without_a_tolerance_closes_a_gap_below_a_micron_as_the_old_one_did() {
    // The lid leaves a gap of 0.3 µm along a wall and the knit names no tolerance: the old knit, asked for a solid,
    // knit again at its automatic gap of 1 µm and closed the box (999.995 mm³ by the earlier kernel).
    let mut features = box_with_lid(0.0003);
    let mut knit = json!({"id": "F8", "type": "knit", "surfaces": ["F2", "F4", "F7"], "solid": true});
    knit["located"] = json!({"sheets": {
        "F2": [
            {"name": "F2.S.e1", "at": [6.366197723675814, 0, 3.066563145999495], "normal": [0, -1, 0]},
            {"name": "F2.S.e2", "at": [20, 3.183098861837907, 2.36625258399798], "normal": [1, 0, 0]},
            {"name": "F2.S.e3", "at": [13.633802276324186, 10, 3.066563145999495], "normal": [0, 1, 0]},
            {"name": "F2.S.e4", "at": [0, 6.816901138162093, 2.36625258399798], "normal": [-1, 0, 0]}
        ],
        "F4": [{"name": "F4.P", "at": [6.366197723675814, 4.73250516799596, 0], "normal": [0, 0, 1]}],
        "F7": [{"name": "F7.P", "at": [6.3664022307099595, 6.13312629199899, 5], "normal": [0, 0, 1]}]
    }});
    features.push(knit);
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let strip = 0.000_41 * 10.0 * 5.0;
    assert!(
        (volume(&translation) - 999.995).abs() <= strip,
        "{}",
        volume(&translation)
    );
}
