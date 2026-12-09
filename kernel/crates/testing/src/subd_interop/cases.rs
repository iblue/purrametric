//! The cases of the interoperation tests: for each row of the table of features a part that builds the result a user
//! gets, and where the other feature has a documented limit on the faces of a cage, the part that meets it.
//!
//! Every case builds a scene from a cage, tools of the kind a user draws (boxes, cylinders and spheres from sketches),
//! and ends with the feature it asks something of.

use pm_features::{
    BasePlane, BooleanFeature, BooleanSpec, ChamferFeature, ChamferMeasure, ChamferSet, EndCondition, ExtrudeExtent,
    ExtrudeStart, Feature, FeatureError, FilletFeature, FilletSet, HollowFeature, HollowSide, PlaneChoice,
    ProfileResult, RevolveExtent, RevolveFeature, ToolOperation,
};
use pm_naming::{Reference, Token};
use pm_numerics::Vec3;
use pm_subd::SubdFaces;

use super::cages::{PEBBLE_FACES, PEBBLE_SIZE, RIDGE_FACTOR, pebble_cage, pebble_level, saddle_cage};
use super::scene::{Scene, circle_edits, half_disc_edits, rectangle_edits};

/// How a case is built.
pub(super) type Build = fn() -> Scene;

/// The cases of every file, in the order of the table of features.
pub(super) fn all() -> Vec<(&'static str, Build)> {
    BOOLEANS_AND_BLENDS
        .iter()
        .chain(super::sheet_cases::CASES)
        .chain(super::placement_cases::CASES)
        .chain(super::sketch_cases::CASES)
        .copied()
        .collect()
}

/// The cases of the rows Boolean, Fillet, Chamfer and Hollow.
const BOOLEANS_AND_BLENDS: &[(&str, Build)] = &[
    ("interop/boolean/pebble-united-with-a-box", || {
        pebble_boolean(box_tool, Boolean::Unite)
    }),
    ("interop/boolean/pebble-cut-by-a-box", || {
        pebble_boolean(box_tool, Boolean::Subtract)
    }),
    ("interop/boolean/pebble-intersected-with-a-box", || {
        pebble_boolean(box_tool, Boolean::Intersect)
    }),
    ("interop/boolean/pebble-united-with-a-cylinder", || {
        pebble_boolean(cylinder_tool, Boolean::Unite)
    }),
    ("interop/boolean/pebble-cut-by-a-cylinder", || {
        pebble_boolean(cylinder_tool, Boolean::Subtract)
    }),
    ("interop/boolean/pebble-intersected-with-a-cylinder", || {
        pebble_boolean(cylinder_tool, Boolean::Intersect)
    }),
    ("interop/boolean/pebble-united-with-a-sphere", || {
        pebble_boolean(sphere_tool, Boolean::Unite)
    }),
    ("interop/boolean/pebble-cut-by-a-sphere", || {
        pebble_boolean(sphere_tool, Boolean::Subtract)
    }),
    ("interop/boolean/pebble-intersected-with-a-sphere", || {
        pebble_boolean(sphere_tool, Boolean::Intersect)
    }),
    ("interop/boolean/block-cut-by-the-saddle", block_cut_by_the_saddle),
    ("interop/boolean/pebble-united-with-a-cylinder-on-its-bottom", || {
        pebble_on_its_bottom(Boolean::Unite, false, CAP_IN_ONE_FACE)
    }),
    ("interop/boolean/pebble-cut-by-a-cylinder-from-its-bottom", || {
        pebble_on_its_bottom(Boolean::Subtract, true, CAP_IN_ONE_FACE)
    }),
    (
        "interop/boolean/pebble-united-with-a-cylinder-across-its-flat-bottom",
        || pebble_on_its_bottom(Boolean::Unite, false, CAP_ACROSS_FACES),
    ),
    (
        "interop/boolean/pebble-cut-by-a-cylinder-across-its-flat-bottom",
        || pebble_on_its_bottom(Boolean::Subtract, true, CAP_ACROSS_FACES),
    ),
    (
        "interop/boolean/pebble-united-with-a-cylinder-across-its-flat-bottom-beside-its-middle",
        || pebble_on_its_bottom(Boolean::Unite, false, CAP_ACROSS_FACES_BESIDE_THE_MIDDLE),
    ),
    (
        "interop/boolean/pebble-cut-by-a-cylinder-across-its-flat-bottom-beside-its-middle",
        || pebble_on_its_bottom(Boolean::Subtract, true, CAP_ACROSS_FACES_BESIDE_THE_MIDDLE),
    ),
    ("interop/fillet/crease-of-the-pebble", || crease_blend(Blend::Fillet)),
    ("interop/chamfer/crease-of-the-pebble", || crease_blend(Blend::Chamfer)),
    ("interop/fillet/edge-of-a-cut-of-the-pebble", || {
        cut_edge_blend(Blend::Fillet)
    }),
    ("interop/chamfer/edge-of-a-cut-of-the-pebble", || {
        cut_edge_blend(Blend::Chamfer)
    }),
    ("interop/hollow/pebble-open-at-a-cut", pebble_hollowed),
];

/// The length of a tool along z that goes through the pebble from one side to the other, in mm.
pub(super) const THROUGH: f64 = 12.0;

/// The box tool: the centre (x, y) of its rectangle, its width along x and along y, and its height along z, in mm. It
/// cuts across the ridge of the pebble at the side of larger x and ends inside the pebble above and below.
const BOX_TOOL: ([f64; 2], [f64; 2], f64) = ([4.0, 2.0], [8.0, 6.0], 4.0);

/// The cylinder tool: the centre (x, y) of its circle and its radius, in mm: a bore through the pebble beside its
/// middle.
const CYLINDER_TOOL: ([f64; 2], f64) = ([-2.5, 1.0], 2.5);

/// The sphere tool: the centre (x, z) in the plane y = 0 and the radius, in mm. It bites the side of the pebble of larger
/// x and passes its ridge.
const SPHERE_TOOL: ([f64; 2], f64) = ([5.5, 1.0], 3.5);

/// The circle of the cylinder on the bottom that lies in one Face of the bottom: the centre (x, y) and the radius, in
/// mm. The middle Face of the 3 × 3 Faces of the bottom of the pebble is flat, 4 × 3 mm, and the conversion makes of it
/// four Faces, one per cell, round the Vertex at its middle; this circle lies in the one at smaller x and y, whose
/// quarter of the Face spans x from −2 to 0 and y from −1.5 to 0.
const CAP_IN_ONE_FACE: ([f64; 2], f64) = ([-1.0, -0.75], 0.5);

/// The circle of the cylinder on the bottom that lies across the four flat Faces of the bottom: the centre (x, y) and the
/// radius, in mm. Its centre is the Vertex where the four meet, and each Face holds a quarter of it.
const CAP_ACROSS_FACES: ([f64; 2], f64) = ([0.0, 0.0], 1.0);

/// The circle of the cylinder on the bottom that lies across the four flat Faces of the bottom with its centre beside the
/// Vertex where they meet: the centre (x, y) and the radius, in mm. The circle starts at its largest x, (1.5, 0.3),
/// inside the Face of larger x and y, whose two parts of it, on each side of the start, are two sections of that Face;
/// it crosses the Edges between the Faces in four places, none of them the start, and stays in the flat part of the
/// bottom, which spans x from −2 to 2 and y from −1.5 to 1.5.
const CAP_ACROSS_FACES_BESIDE_THE_MIDDLE: ([f64; 2], f64) = ([0.5, 0.3], 1.0);

/// The height of the cylinder on the bottom, in mm.
const BOTTOM_CYLINDER_HEIGHT: f64 = 4.0;

/// The block the saddle sheet cuts: its width along x and y and its height, in mm, about the origin.
const BLOCK: (f64, f64) = (8.0, 7.0);

/// The height of the cut of the pebble by a plane, in mm: above the ridge, below the top.
const CUT_HEIGHT: f64 = 1.5;

/// The depth of the box that cuts the pebble above [`CUT_HEIGHT`], in mm: more than what lies above.
const CUT_DEPTH: f64 = 10.0;

/// The width of the square of the cutting box, in mm: more than the pebble.
const CUT_WIDTH: f64 = 30.0;

/// The radius of the fillet and the width of the chamfer along the crease, in mm.
const CREASE_BLEND: f64 = 0.4;

/// The radius of the fillet and the width of the chamfer on the edge of the cut, in mm.
const CUT_BLEND: f64 = 0.5;

/// The thickness of the walls of the hollow pebble, in mm.
const WALL: f64 = 0.8;

/// A Boolean of the pebble with a tool.
#[derive(Clone, Copy)]
enum Boolean {
    Unite,
    Subtract,
    Intersect,
}

/// A fillet or a chamfer.
#[derive(Clone, Copy)]
enum Blend {
    Fillet,
    Chamfer,
}

/// The pebble as the first feature.
fn pebble_scene() -> Scene {
    let mut scene = Scene::new();
    scene.subd(&pebble_cage(), SubdFaces::Merged);
    scene
}

/// The box tool as a new body.
fn box_tool(scene: &mut Scene) {
    let ([cx, cy], [width, depth], height) = BOX_TOOL;
    let (sketch, _) = scene.sketch(
        PlaneChoice::Base(BasePlane::Top),
        &rectangle_edits(cx, cy, width, depth),
    );
    scene
        .extrude(
            sketch,
            ExtrudeExtent::Symmetric(height),
            ExtrudeStart::Sketch,
            ToolOperation::NewBody,
        )
        .expect("the box extrudes");
}

/// The cylinder tool as a new body.
fn cylinder_tool(scene: &mut Scene) {
    let ([cx, cy], radius) = CYLINDER_TOOL;
    let (sketch, _) = scene.sketch(PlaneChoice::Base(BasePlane::Top), &circle_edits(cx, cy, radius));
    scene
        .extrude(
            sketch,
            ExtrudeExtent::Symmetric(THROUGH),
            ExtrudeStart::Sketch,
            ToolOperation::NewBody,
        )
        .expect("the cylinder extrudes");
}

/// The sphere tool as a new body: the half disc on the plane Front, turned about its diameter.
fn sphere_tool(scene: &mut Scene) {
    let ([cx, cz], radius) = SPHERE_TOOL;
    let (sketch, created) = scene.sketch(PlaneChoice::Base(BasePlane::Front), &half_disc_edits(cx, cz, radius));
    let profile = scene.region(sketch, 0);
    // The first line of the sketch is the diameter, the axis; the four points come first.
    let axis = scene.reference_in(sketch, created[4][0].clone());
    let name = scene.name(Token::Revolve);
    scene
        .push(Feature::Revolve(RevolveFeature::new(
            name,
            vec![profile],
            axis,
            RevolveExtent::OneSide(std::f64::consts::TAU),
            false,
            ProfileResult::Solid(ToolOperation::NewBody),
        )))
        .expect("the sphere revolves");
}

/// The pebble and a tool, and the Boolean `operation` of the two bodies.
fn pebble_boolean(tool: fn(&mut Scene), operation: Boolean) -> Scene {
    let mut scene = pebble_scene();
    tool(&mut scene);
    boolean(&mut scene, operation).expect("the Boolean builds");
    scene
}

/// The cylinder whose cap, on the circle `cap` (centre and radius), lies in the plane of the bottom of the pebble, as a
/// new body: `inside` it stands in the pebble on its bottom, with its cap facing the way the bottom does, otherwise
/// under it as a boss, with its cap facing the bottom.
fn bottom_cylinder(scene: &mut Scene, inside: bool, cap: ([f64; 2], f64)) {
    let bottom = -0.5 * PEBBLE_SIZE[2];
    let ([cx, cy], radius) = cap;
    let (sketch, _) = scene.sketch(PlaneChoice::Base(BasePlane::Top), &circle_edits(cx, cy, radius));
    let start = if inside {
        bottom
    } else {
        bottom - BOTTOM_CYLINDER_HEIGHT
    };
    scene
        .extrude(
            sketch,
            ExtrudeExtent::OneSide(EndCondition::Blind(BOTTOM_CYLINDER_HEIGHT)),
            ExtrudeStart::Offset(start),
            ToolOperation::NewBody,
        )
        .expect("the cylinder extrudes");
}

/// The pebble and a cylinder whose cap, the circle `cap`, lies in its flat bottom, and the Boolean `operation` of the
/// two: united the cylinder is a boss under it, cut the cylinder is a blind bore from the bottom.
fn pebble_on_its_bottom(operation: Boolean, inside: bool, cap: ([f64; 2], f64)) -> Scene {
    let mut scene = pebble_scene();
    bottom_cylinder(&mut scene, inside, cap);
    boolean(&mut scene, operation).expect("the Boolean builds");
    scene
}

/// The Boolean of the first two bodies of the scene: the first is united with the second, cut by it or intersected with
/// it.
fn boolean(scene: &mut Scene, operation: Boolean) -> Result<usize, FeatureError> {
    let (first, second) = (scene.body(0), scene.body(1));
    let spec = match operation {
        Boolean::Unite => BooleanSpec::Unite(vec![first, second]),
        Boolean::Subtract => BooleanSpec::Subtract {
            targets: vec![first],
            tools: vec![second],
            keep_tools: false,
        },
        Boolean::Intersect => BooleanSpec::Intersect(vec![first, second]),
    };
    let name = scene.name(Token::Boolean);
    scene.push(Feature::Boolean(BooleanFeature::new(name, spec)))
}

/// The saddle sheet as the first body, a block across it as the second, and the block subtracted by the sheet: the
/// part of the block in front of the sheet stays.
fn block_cut_by_the_saddle() -> Scene {
    let mut scene = Scene::new();
    scene.subd(&saddle_cage(), SubdFaces::Merged);
    let (width, height) = BLOCK;
    let (sketch, _) = scene.sketch(
        PlaneChoice::Base(BasePlane::Top),
        &rectangle_edits(0.0, 0.0, width, width),
    );
    scene
        .extrude(
            sketch,
            ExtrudeExtent::Symmetric(height),
            ExtrudeStart::Sketch,
            ToolOperation::NewBody,
        )
        .expect("the block extrudes");
    let (sheet, block) = (scene.body(0), scene.body(1));
    let name = scene.name(Token::Boolean);
    let _ = scene.push(Feature::Boolean(BooleanFeature::new(
        name,
        BooleanSpec::Subtract {
            targets: vec![block],
            tools: vec![sheet],
            keep_tools: false,
        },
    )));
    scene
}

/// A fillet of radius `size` or a chamfer of width `size` on `edge`, with the edges that continue it tangentially.
fn blend(scene: &mut Scene, kind: Blend, edge: Reference, size: f64) -> Result<usize, FeatureError> {
    match kind {
        Blend::Fillet => {
            let name = scene.name(Token::Fillet);
            scene.push(Feature::Fillet(FilletFeature::new(
                name,
                vec![FilletSet {
                    targets: vec![edge],
                    radius: size,
                    controls: Vec::new(),
                }],
                true,
            )))
        }
        Blend::Chamfer => {
            let name = scene.name(Token::Chamfer);
            scene.push(Feature::Chamfer(ChamferFeature::new(
                name,
                vec![ChamferSet {
                    targets: vec![edge],
                    measure: ChamferMeasure::Equal { width: size },
                }],
                true,
            )))
        }
    }
}

/// The pebble with one Edge of its crease rounded or chamfered, the rest of the creased loop with it by propagation.
fn crease_blend(kind: Blend) -> Scene {
    let mut scene = pebble_scene();
    // The cage edge of the ridge at the middle of the side of larger x runs from y = −1.77 to 1.77; the cuts of the
    // surface halve it at y = 0, and the Edge between y = 0 and 1.77 has its middle a quarter of the cage edge from 0.
    let ridge = Vec3::new(
        0.5 * PEBBLE_SIZE[0] * RIDGE_FACTOR,
        0.25 * RIDGE_FACTOR * PEBBLE_SIZE[1] / f64::from(PEBBLE_FACES),
        pebble_level(PEBBLE_SIZE[2], 1),
    );
    let edge = scene.sharp_edge_near(ridge);
    let _ = blend(&mut scene, kind, edge, CREASE_BLEND);
    scene
}

/// The pebble cut by the plane z = [`CUT_HEIGHT`]: everything above it removed by a box, which leaves a planar Face on
/// the pebble and Edges between that Face and the Faces of the cage. The index of the cut.
fn cut_the_pebble(scene: &mut Scene) -> usize {
    let (sketch, _) = scene.sketch(
        PlaneChoice::Base(BasePlane::Top),
        &rectangle_edits(0.0, 0.0, CUT_WIDTH, CUT_WIDTH),
    );
    let scope = vec![scene.body(0)];
    scene
        .extrude(
            sketch,
            ExtrudeExtent::OneSide(EndCondition::Blind(CUT_DEPTH)),
            ExtrudeStart::Offset(CUT_HEIGHT),
            ToolOperation::Remove(scope),
        )
        .expect("the cut builds")
}

/// The pebble cut by a plane, and an Edge between the planar Face and a Face of the cage rounded or chamfered.
fn cut_edge_blend(kind: Blend) -> Scene {
    let mut scene = pebble_scene();
    cut_the_pebble(&mut scene);
    // The cut meets the side of larger x about 0.1 mm beyond the cage; the cuts of the surface split the curve at y = 0,
    // and the Edge between y = 0 and the next cut has its middle a quarter of a cage face from 0.
    let place = Vec3::new(
        0.5 * PEBBLE_SIZE[0],
        0.25 * PEBBLE_SIZE[1] / f64::from(PEBBLE_FACES),
        CUT_HEIGHT,
    );
    let edge = scene.sharp_edge_near(place);
    let _ = blend(&mut scene, kind, edge, CUT_BLEND);
    scene
}

/// The pebble cut by a plane and hollowed, open at the planar Face of the cut.
fn pebble_hollowed() -> Scene {
    let mut scene = pebble_scene();
    let cut = cut_the_pebble(&mut scene);
    let opened = scene.faces_created_by(cut);
    assert_eq!(opened.len(), 1, "the cut makes one Face");
    let name = scene.name(Token::Hollow);
    let _ = scene.push(Feature::Hollow(HollowFeature::new(
        name,
        opened,
        Vec::new(),
        WALL,
        HollowSide::Inside,
    )));
    scene
}
