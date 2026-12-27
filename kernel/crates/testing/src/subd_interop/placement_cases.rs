//! The cases of the rows of the table of features that place, copy or cut with respect to the Faces of a body: Extrude up
//! to a Face, Surface Sketch, Split Line, Hole, Mirror, Linear Pattern and Transform.

use std::sync::Arc;

use pm_features::{
    AxisChoice, BaseAxis, BasePlane, DeleteFaceFeature, DeleteFaceOption, EndCondition, EndObject, ExtrudeExtent,
    ExtrudeFeature, Feature, HoleEnd, HoleFeature, HoleHead, HoleShape, HoleStart, LinearDirection, Located, Motion,
    PatternFeature, PatternLayout, PlaneChoice, ProfileResult, STANDARD_DRILL_POINT_ANGLE, Seed, SketchFeature,
    SketchPlacement, SplitAlong, SplitLineFeature, SurfacePlacement, ToolOperation, TransformFeature, resolve_faces,
};
use pm_naming::{Reference, Token};
use pm_numerics::Vec3;
use pm_oriented_geometry::prelude::*;
use pm_sketch::{Sketch, SketchEdit, SurfacePlace};
use pm_subd::SubdFaces;

use super::cages::{pebble_cage, saddle_cage};
use super::cases::Build;
use super::scene::{Scene, circle_edits};

/// The cases of this file.
pub(super) const CASES: &[(&str, Build)] = &[
    ("interop/extrude/pebble-up-to-its-top-face", cylinder_up_to_the_top),
    ("interop/surface-sketch/saddle-across-smooth-edges", || {
        saddle_strip_sketch(false)
    }),
    ("interop/split-line/saddle-split-by-a-circle", || {
        saddle_strip_sketch(true)
    }),
    ("interop/hole/pebble-from-a-sketch-above", pebble_drilled),
    ("interop/mirror/pebble-beside-its-image", || {
        pebble_mirrored(ToolOperation::NewBody)
    }),
    ("interop/mirror/pebble-united-with-its-image", || {
        pebble_mirrored_and_united()
    }),
    ("interop/pattern/pebble-in-a-row", pebble_in_a_row),
    ("interop/transform/pebble-turned", || pebble_turned(false)),
    ("interop/transform/pebble-copied-and-turned", || pebble_turned(true)),
    ("interop/transform/pebble-translated", pebble_translated),
];

/// The circle of the profile that goes up to the top Face, its centre (x, y) and its radius, in mm: under the Face at the
/// middle of the top.
const BOSS: ([f64; 2], f64) = ([0.05, 0.0], 0.5);

/// The Face of the top of the pebble the profile goes up to: its centre, in mm.
const BOSS_FACE: Vec3 = Vec3 {
    x: 0.05,
    y: 0.0,
    z: 3.495,
};

/// The centre (x, y) and the radius of the circle of a Surface Sketch, in mm of the flat: a Face is about 1.5 mm wide,
/// and the circle lies across the Edge between the first Face, at the origin, and the next one.
const SKETCH_CIRCLE: ([f64; 2], f64) = ([0.75, 0.0], 0.5);

/// The centre of the circle of the Surface Sketch in space, in mm, and how far from it the centres of the two pieces it
/// cuts from the Faces lie at most: the other pieces lie further out.
const DISC_AT: Vec3 = Vec3 {
    x: -4.5,
    y: -5.25,
    z: 1.44,
};

/// See [`DISC_AT`].
const DISC_REACH: f64 = 0.4;

/// The centres of the Faces of the strip of the saddle along its first row, from the corner: a Face at the corner, the
/// Face beside it above, and three Faces along the boundary, each joined to the one before it by a smooth Edge, in mm.
const SADDLE_STRIP: [Vec3; 5] = [
    Vec3 {
        x: -5.25,
        y: -5.25,
        z: 1.68,
    },
    Vec3 {
        x: -3.75,
        y: -5.25,
        z: 1.20,
    },
    Vec3 {
        x: -2.25,
        y: -5.24,
        z: 0.72,
    },
    Vec3 {
        x: -0.75,
        y: -5.25,
        z: 0.24,
    },
    Vec3 {
        x: -5.25,
        y: -3.75,
        z: 1.20,
    },
];

/// The height of the sketch of the hole above the origin, in mm: above the top of the pebble.
const HOLE_PLANE: f64 = 6.0;

/// The place of the hole (x, y), its diameter and its depth, in mm.
const HOLE: ([f64; 2], f64, f64) = ([-2.5, 1.0], 2.4, 5.0);

/// The offset of the plane of the mirror from the plane Right, in mm: through the pebble, so that it and its image
/// cross.
const MIRROR_AT: f64 = 5.0;

/// The distance of the pebbles of the row, in mm: more than their width across the ridge, 14.16 mm.
const ROW_SPACING: f64 = 16.0;

/// The pebbles of the row.
const ROW_COUNT: u32 = 3;

/// The turn of the pebble about the y axis, in rad.
const TURN: f64 = 0.5;

/// The translation of the pebble, in mm: a vector of no special direction, so that no coordinate stays where it was.
const SHIFT: Vec3 = Vec3 { x: 3.0, y: 2.0, z: 1.0 };

/// The pebble as the first feature.
fn pebble_scene() -> Scene {
    let mut scene = Scene::new();
    scene.subd(&pebble_cage(), SubdFaces::Merged);
    scene
}

/// The cylinder of the profile [`BOSS`] from the plane Top up to the Face at the top of the pebble above it, as a new body.
fn cylinder_up_to_the_top() -> Scene {
    let mut scene = pebble_scene();
    let ([x, y], radius) = BOSS;
    let (sketch, _) = scene.sketch(PlaneChoice::Base(BasePlane::Top), &circle_edits(x, y, radius));
    let top = scene.face_near(BOSS_FACE);
    let region = scene.region(sketch, 0);
    let name = scene.name(Token::Extrude);
    let _ = scene.push(Feature::Extrude(ExtrudeFeature::new(
        name,
        vec![region],
        ExtrudeExtent::OneSide(EndCondition::UpTo {
            object: EndObject::Face(PlaneChoice::On(top)),
            offset: 0.0,
        }),
        false,
        ProfileResult::Solid(ToolOperation::NewBody),
    )));
    scene
}

/// The place in the middle of the box of the parameters of the Face `face` as the face number `index` of a placement.
fn middle_of(scene: &Scene, face: &Reference, index: u32) -> SurfacePlace {
    let state = scene.state();
    let Some(Located::Face(id)) = state.locate(face.name()) else {
        panic!("a Face")
    };
    let face = state.world().face(id);
    SurfacePlace {
        face: index,
        parameters: face.surface().carried(face.uv_box().center()),
    }
}

/// A Surface Sketch with a circle on `faces` of `scene`: the origin of the sketch at the middle of the first. With `split` a
/// Split Line along the circle follows.
fn surface_sketch_on(mut scene: Scene, faces: Vec<Reference>, split: bool) -> Scene {
    assert!(faces.len() > 1, "a Surface Sketch across Edges has several Faces");
    let origin = middle_of(&scene, &faces[0], 0);
    let input = scene.state().clone();
    let placement = Arc::new(
        SurfacePlacement::new(
            &input,
            &resolve_faces(&faces, &input).expect("the Faces resolve"),
            &origin,
        )
        .expect("the Faces are laid flat"),
    );
    let name = scene.name(Token::SurfaceSketch);
    let [x, y] = SKETCH_CIRCLE.0;
    let edits: Vec<SketchEdit> = circle_edits(x, y, SKETCH_CIRCLE.1);
    let (sketch, _) = Sketch::new_on_faces(name.clone(), placement.frame(), placement.clone(), placement.boundary())
        .expect("the boundary")
        .edit(&edits)
        .expect("the edits apply");
    let feature = SketchFeature::placed(name.clone(), SketchPlacement::Faces { faces, origin }, sketch);
    let at = scene
        .push(Feature::Sketch(feature))
        .expect("the Surface Sketch regenerates");
    if split {
        let sketch = scene.reference_in(at, name);
        let name = scene.name(Token::SplitLine);
        let split = scene
            .push(Feature::SplitLine(SplitLineFeature::new(
                name,
                SplitAlong::Sketch(sketch),
            )))
            .expect("the Faces split");
        let _ = split;
        let disc = scene.faces_within(DISC_AT, DISC_REACH);
        assert_eq!(
            disc.len(),
            2,
            "the circle cuts one piece from each of the two Faces it lies across"
        );
        let name = scene.name(Token::DeleteFace);
        let _ = scene.push(Feature::DeleteFace(DeleteFaceFeature::new(
            name,
            disc,
            DeleteFaceOption::Delete,
        )));
    }
    scene
}

/// A Surface Sketch on the strip of Faces of the saddle, with a Split Line if `split`.
fn saddle_strip_sketch(split: bool) -> Scene {
    let scene = saddle_scene();
    let faces = SADDLE_STRIP.iter().map(|&place| scene.face_near(place)).collect();
    surface_sketch_on(scene, faces, split)
}

/// The saddle as the first feature.
fn saddle_scene() -> Scene {
    let mut scene = Scene::new();
    scene.subd(&saddle_cage(), SubdFaces::Merged);
    scene
}

/// A hole from a sketch above the pebble, into its top.
fn pebble_drilled() -> Scene {
    let mut scene = pebble_scene();
    let plane = scene.offset_plane(BasePlane::Top, HOLE_PLANE);
    let ([x, y], diameter, depth) = HOLE;
    let (sketch, created) = scene.sketch(
        plane,
        &[SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        }],
    );
    let location = scene.reference_in(sketch, created[0][0].clone());
    let scope = vec![scene.body(0)];
    let name = scene.name(Token::Hole);
    let _ = scene.push(Feature::Hole(HoleFeature::new(
        name,
        vec![location],
        HoleShape {
            diameter,
            head: HoleHead::Plain,
            tip_angle: STANDARD_DRILL_POINT_ANGLE,
        },
        HoleStart::Part,
        HoleEnd::Blind(depth),
        false,
        scope,
        None,
    )));
    scene
}

/// The pebble mirrored at a plane through it, the image treated as `operation`.
fn pebble_mirrored(operation: ToolOperation) -> Scene {
    let mut scene = pebble_scene();
    let plane = scene.offset_plane(BasePlane::Right, MIRROR_AT);
    let seed = Seed::Bodies {
        bodies: vec![scene.body(0)],
        operation,
    };
    let name = scene.name(Token::Mirror);
    let _ = scene.push(Feature::Mirror(pm_features::MirrorFeature::new(
        name, plane, seed, false,
    )));
    scene
}

/// The pebble mirrored at a plane through it and united with its image.
fn pebble_mirrored_and_united() -> Scene {
    let mut scene = pebble_scene();
    let plane = scene.offset_plane(BasePlane::Right, MIRROR_AT);
    let pebble = scene.body(0);
    let seed = Seed::Bodies {
        bodies: vec![pebble.clone()],
        operation: ToolOperation::Add(vec![pebble]),
    };
    let name = scene.name(Token::Mirror);
    let _ = scene.push(Feature::Mirror(pm_features::MirrorFeature::new(
        name, plane, seed, false,
    )));
    scene
}

/// The pebble copied in a row along x.
fn pebble_in_a_row() -> Scene {
    let mut scene = pebble_scene();
    let seed = Seed::bodies(vec![scene.body(0)]);
    let layout = PatternLayout::Linear {
        first: LinearDirection {
            direction: AxisChoice::Base(BaseAxis::X),
            flip: false,
            spacing: ROW_SPACING,
            count: ROW_COUNT,
            up_to: None,
            increment: 0.0,
            vary_sketch: false,
        },
        second: None,
        seed_only: false,
    };
    let name = scene.name(layout.kind());
    let _ = scene.push(Feature::Pattern(PatternFeature::new(
        name,
        layout,
        seed,
        Vec::new(),
        false,
    )));
    scene
}

/// The pebble turned about the y axis by [`TURN`], in place or as a copy.
fn pebble_turned(copy: bool) -> Scene {
    pebble_moved(
        Motion::Rotate {
            axis: AxisChoice::Base(BaseAxis::Y),
            angle: TURN,
            flip: false,
        },
        copy,
    )
}

/// The pebble translated by [`SHIFT`], in place.
fn pebble_translated() -> Scene {
    pebble_moved(Motion::Translate(SHIFT), false)
}

/// The pebble moved by `motion`, in place or as a copy.
fn pebble_moved(motion: Motion, copy: bool) -> Scene {
    let mut scene = pebble_scene();
    let bodies = vec![scene.body(0)];
    let name = scene.name(Token::Transform);
    let _ = scene.push(Feature::Transform(TransformFeature::new(name, bodies, motion, copy)));
    scene
}
