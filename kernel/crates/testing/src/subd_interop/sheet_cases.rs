//! The cases of the rows of the table of features that work on sheets and on the Faces of a body: Thicken, Offset
//! Surface, Trim Surface, Extend Surface, Knit, meowNURBS, Delete Face and Loft.

use pm_features::{
    BasePlane, DeleteFaceFeature, DeleteFaceOption, ExtendSurfaceFeature, ExtrudeExtent, ExtrudeStart, Feature,
    KnitFeature, KnitResult, LoftFeature, LoftPoints, MeowBoundary, MeowNurbsFeature, OffsetSurfaceFeature,
    PlanarSurfaceFeature, PlaneChoice, ProfileResult, ThickenFeature, ThickenSide, ToolOperation, TrimKeep,
    TrimSurfaceFeature, TrimTool,
};
use pm_geometry::Continuity;
use pm_naming::Token;
use pm_numerics::Vec3;
use pm_operations::MEOW_STRENGTH_DEFAULT;
use pm_subd::SubdFaces;

use super::cages::{BARREL_FACES, barrel_cage, barrel_level, pebble_cage, saddle_cage};
use super::cases::{Build, THROUGH};
use super::scene::{PICK_RADIUS, Scene, circle_edits, near};

/// The cases of Thicken: parts the kernel builds in a fraction of a second, whose side Faces (surfaces of a loft between
/// the boundary of a sheet and its offset) the check of a part test for folds does not finish on. They are no part tests;
/// the tests of this crate build them and measure what they make.
pub(super) const THICKEN: &[(&str, Build)] = &[("interop/thicken/saddle-sheet", saddle_thickened)];

/// The cases of this file.
pub(super) const CASES: &[(&str, Build)] = &[
    ("interop/offset-surface/saddle-sheet", saddle_offset),
    ("interop/trim-surface/saddle-at-a-plane", saddle_trimmed_at_a_plane),
    (
        "interop/trim-surface/saddle-along-its-edges",
        saddle_trimmed_along_its_edges,
    ),
    (
        "interop/trim-surface/saddle-at-a-cylinder",
        saddle_trimmed_at_a_cylinder,
    ),
    ("interop/extend-surface/saddle-rim", || saddle_extended(|_| true)),
    ("interop/knit/barrel-closed-by-two-planar-surfaces", barrel_knit),
    ("interop/meownurbs/saddle-hole-filled-g1", || {
        saddle_hole_filled(Continuity::G1)
    }),
    ("interop/meownurbs/saddle-hole-filled-g2", || {
        saddle_hole_filled(Continuity::G2)
    }),
    ("interop/delete-face/pebble-without-a-top-face", pebble_without_a_face),
    (
        "interop/delete-face/pebble-patched-across-a-cap",
        pebble_patched_across_a_cap,
    ),
    ("interop/loft/barrel-rim-to-a-circle", barrel_lofted_to_a_circle),
];

/// The thickness of the saddle thickened, in mm.
const SADDLE_THICKNESS: f64 = 1.0;

/// How far the faces of the saddle are offset, in mm.
const SADDLE_OFFSET: f64 = 1.5;

/// The radius of the cylinder that trims the saddle, in mm: inside the sheet of 12 × 12 mm.
const TRIM_RADIUS: f64 = 4.0;

/// The distance of the plane that trims the saddle from the plane Right, in mm: between two lines of the grid of the
/// cage, which lie 3 mm apart, so that the plane crosses the cells and runs along none of their sides.
const TRIM_PLANE_AT: f64 = 0.7;

/// How far the rim of the saddle is extended, in mm.
const EXTENSION: f64 = 1.0;

/// The place of the centre of the Face of the saddle that is deleted, in mm: a Face between the middle and the rim, away
/// from the vertices of valence 5. The centre of a Face is the average of the middles of its Edges as the complex of the
/// cage lays them out.
const HOLE_AT: Vec3 = Vec3 {
    x: -2.33,
    y: 3.67,
    z: -0.50,
};

/// The place of the centre of the Face of the pebble that is deleted, in mm: a Face of the top between the Faces of the
/// caps of its corners.
const TOP_FACE_AT: Vec3 = Vec3 {
    x: -1.10,
    y: 2.15,
    z: 3.48,
};

/// The height of the circle the barrel is lofted to above its top ring, in mm.
const LOFT_RISE: f64 = 6.0;

/// The radius of that circle, in mm.
const LOFT_RADIUS: f64 = 2.5;

/// The saddle sheet as the first body.
fn saddle_scene() -> Scene {
    let mut scene = Scene::new();
    scene.subd(&saddle_cage(), SubdFaces::Merged);
    scene
}

/// The saddle thickened to its front side.
fn saddle_thickened() -> Scene {
    let mut scene = saddle_scene();
    let sheet = scene.body(0);
    let name = scene.name(Token::Thicken);
    let _ = scene.push(Feature::Thicken(ThickenFeature::new(
        name,
        vec![sheet],
        SADDLE_THICKNESS,
        ThickenSide::Front,
    )));
    scene
}

/// Every Face of the saddle offset along its normals.
fn saddle_offset() -> Scene {
    let mut scene = saddle_scene();
    let faces = scene.faces_of(0);
    let name = scene.name(Token::OffsetSurface);
    let _ = scene.push(Feature::OffsetSurface(OffsetSurfaceFeature::new(
        name,
        faces,
        SADDLE_OFFSET,
        false,
    )));
    scene
}

/// The saddle trimmed at the plane parallel to Right at [`TRIM_PLANE_AT`]: the part at larger x stays.
fn saddle_trimmed_at_a_plane() -> Scene {
    let mut scene = saddle_scene();
    let plane = scene.offset_plane(BasePlane::Right, TRIM_PLANE_AT);
    let sheet = scene.body(0);
    let name = scene.name(Token::TrimSurface);
    let _ = scene.push(Feature::TrimSurface(TrimSurfaceFeature::new(
        name,
        vec![sheet],
        TrimTool::Plane(plane),
        TrimKeep::Front,
    )));
    scene
}

/// The saddle trimmed at the plane Right, x = 0, which runs along a line of Edges of the grid of the cage: the part at
/// larger x stays.
fn saddle_trimmed_along_its_edges() -> Scene {
    let mut scene = saddle_scene();
    let sheet = scene.body(0);
    let name = scene.name(Token::TrimSurface);
    let _ = scene.push(Feature::TrimSurface(TrimSurfaceFeature::new(
        name,
        vec![sheet],
        TrimTool::Plane(PlaneChoice::Base(BasePlane::Right)),
        TrimKeep::Front,
    )));
    scene
}

/// The saddle trimmed at a cylinder about the z axis: the part inside it stays.
fn saddle_trimmed_at_a_cylinder() -> Scene {
    let mut scene = saddle_scene();
    let (sketch, _) = scene.sketch(PlaneChoice::Base(BasePlane::Top), &circle_edits(0.0, 0.0, TRIM_RADIUS));
    scene
        .extrude(
            sketch,
            ExtrudeExtent::Symmetric(THROUGH),
            ExtrudeStart::Sketch,
            ToolOperation::NewBody,
        )
        .expect("the cylinder extrudes");
    let (sheet, cylinder) = (scene.body(0), scene.body(1));
    let name = scene.name(Token::TrimSurface);
    let _ = scene.push(Feature::TrimSurface(TrimSurfaceFeature::new(
        name,
        vec![sheet],
        TrimTool::Bodies(vec![cylinder]),
        TrimKeep::Behind,
    )));
    scene
}

/// The Edges of the rim of the saddle whose middles satisfy `keep`, extended.
fn saddle_extended(keep: fn(Vec3) -> bool) -> Scene {
    let mut scene = saddle_scene();
    let rim = scene.boundary_edges(keep);
    let name = scene.name(Token::ExtendSurface);
    let _ = scene.push(Feature::ExtendSurface(ExtendSurfaceFeature::new(name, rim, EXTENSION)));
    scene
}

/// The barrel closed by a planar surface on each of its two rings and knit into a solid.
fn barrel_knit() -> Scene {
    let mut scene = Scene::new();
    scene.subd(&barrel_cage(), SubdFaces::Merged);
    let ring_at = |scene: &Scene, level: usize| {
        let height = barrel_level(level);
        scene.boundary_edges(|middle| near(middle.z, height))
    };
    for level in [0, BARREL_FACES[1]] {
        let ring = ring_at(&scene, level);
        assert_eq!(ring.len(), 1, "one ring Edge at the level {level}");
        let name = scene.name(Token::PlanarSurface);
        scene
            .push(Feature::PlanarSurface(PlanarSurfaceFeature::new(name, ring)))
            .expect("the ring closes in a plane");
    }
    let bodies: Vec<_> = (0..3).map(|i| scene.body(i)).collect();
    let name = scene.name(Token::Knit);
    let _ = scene.push(Feature::Knit(KnitFeature::new(name, bodies, KnitResult::Solid)));
    scene
}

/// The Face of the saddle at [`HOLE_AT`] deleted, and the hole filled through the Edges of its rim with `continuity`.
fn saddle_hole_filled(continuity: Continuity) -> Scene {
    let mut scene = saddle_scene();
    let face = scene.face_near(HOLE_AT);
    let name = scene.name(Token::DeleteFace);
    scene
        .push(Feature::DeleteFace(DeleteFaceFeature::new(
            name,
            vec![face],
            DeleteFaceOption::Delete,
        )))
        .expect("the Face is deleted");
    let rim = scene.boundary_edges(|middle| middle.coincides(HOLE_AT, 2.0 * PICK_RADIUS));
    assert!(rim.len() >= 4, "the hole has at least four Edges, found {}", rim.len());
    let boundary = rim
        .into_iter()
        .map(|piece| MeowBoundary { piece, continuity })
        .collect();
    let name = scene.name(Token::MeowNurbs);
    let _ = scene.push(Feature::MeowNurbs(MeowNurbsFeature::new(
        name,
        boundary,
        Vec::new(),
        MEOW_STRENGTH_DEFAULT,
    )));
    scene
}

/// The pebble without the Face at the middle of its top.
fn pebble_without_a_face() -> Scene {
    let mut scene = Scene::new();
    scene.subd(&pebble_cage(), SubdFaces::Merged);
    let face = scene.face_near(TOP_FACE_AT);
    let name = scene.name(Token::DeleteFace);
    let _ = scene.push(Feature::DeleteFace(DeleteFaceFeature::new(
        name,
        vec![face],
        DeleteFaceOption::Delete,
    )));
    scene
}

/// The pebble with a Face of the cap of a corner deleted and the hole patched.
fn pebble_patched_across_a_cap() -> Scene {
    let mut scene = Scene::new();
    scene.subd(&pebble_cage(), SubdFaces::Merged);
    let cap = scene.faces_with_role(Token::VertexCap);
    let name = scene.name(Token::DeleteFace);
    let _ = scene.push(Feature::DeleteFace(DeleteFaceFeature::new(
        name,
        cap.into_iter().take(1).collect(),
        DeleteFaceOption::Patch,
    )));
    scene
}

/// The boundary Edge at the top of the barrel and a circle above it lofted into a sheet.
fn barrel_lofted_to_a_circle() -> Scene {
    let mut scene = Scene::new();
    scene.subd(&barrel_cage(), SubdFaces::Merged);
    let top = barrel_level(BARREL_FACES[1]);
    let ring = scene.boundary_edges(|middle| near(middle.z, top));
    assert_eq!(ring.len(), 1, "one ring Edge at the top");
    let plane = scene.offset_plane(BasePlane::Top, top + LOFT_RISE);
    let (sketch, _) = scene.sketch(plane, &circle_edits(0.0, 0.0, LOFT_RADIUS));
    let mut profile = ring;
    // A circle of a sketch takes part as a curve, one section.
    let circle = scene.entity_names(sketch).into_iter().next().expect("the circle");
    profile.push(scene.reference_in(sketch, circle));
    let name = scene.name(Token::Loft);
    let _ = scene.push(Feature::Loft(LoftFeature::new(
        name,
        profile,
        None,
        Vec::new(),
        Vec::new(),
        LoftPoints::NONE,
        ProfileResult::Surface,
    )));
    scene
}
