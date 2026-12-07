//! The cases of the row Sketch of the table of features: the objects of a Body made from a cage as the references of a
//! sketch (Convert Entities, Pierce, a dimension to a Vertex).

use pm_features::{BasePlane, ExtrudeExtent, ExtrudeStart, PlaneChoice, ToolOperation};
use pm_naming::Reference;
use pm_numerics::Vec3;
use pm_sketch::{
    CircleEntity, Constraint, DerivationKind, Derived, EntityGeometry, SketchEdit, SketchRef, ValueConstraint,
};
use pm_subd::SubdFaces;

use super::cages::{PEBBLE_SIZE, pebble_cage, pebble_level};
use super::cases::Build;
use super::scene::Scene;

/// The cases of this file.
pub(super) const CASES: &[(&str, Build)] = &[
    ("interop/sketch/crease-converted-into-a-sketch", crease_converted),
    ("interop/sketch/crease-pierces-a-plane", crease_pierces_a_plane),
    (
        "interop/sketch/circle-dimensioned-to-a-vertex",
        circle_dimensioned_to_a_vertex,
    ),
];

/// The distances of the centre of the circle from the Vertex it is dimensioned to, along x and along y, in mm.
const OFFSET_FROM_VERTEX: [f64; 2] = [-2.0, 1.5];

/// The radius of the circle dimensioned to the Vertex, in mm.
const CIRCLE_RADIUS: f64 = 1.0;

/// The length of the cylinder extruded from that circle, in mm.
const CYLINDER_LENGTH: f64 = 3.0;

/// The place of the Vertex the circle is dimensioned to, in mm: where the crease of the pebble crosses the cut of its
/// surface at y = 0 on the side of larger x, as the complex lays it out.
const VERTEX_AT: Vec3 = Vec3 {
    x: 7.05,
    y: 0.0,
    z: -1.1667,
};

/// The pebble as the first feature.
fn pebble_scene() -> Scene {
    let mut scene = Scene::new();
    scene.subd(&pebble_cage(), SubdFaces::Merged);
    scene
}

/// The References to the Edges of the crease of the pebble, every one.
fn crease_edges(scene: &Scene) -> Vec<Reference> {
    let ridge = pebble_level(PEBBLE_SIZE[2], 1);
    scene.sharp_edges(|middle| super::scene::near(middle.z, ridge))
}

/// The crease of the pebble converted into a sketch on the plane Top: its outline seen from above.
fn crease_converted() -> Scene {
    let mut scene = pebble_scene();
    let sources = crease_edges(&scene);
    let (sketch, _) = scene.sketch(
        PlaneChoice::Base(BasePlane::Top),
        &[SketchEdit::AddDerivation {
            kind: DerivationKind::Convert,
            sources,
            construction: false,
            derived: Derived::default(),
        }],
    );
    let _ = scene.extrude(
        sketch,
        ExtrudeExtent::Symmetric(CYLINDER_LENGTH),
        ExtrudeStart::Sketch,
        ToolOperation::NewBody,
    );
    scene
}

/// The points where the crease of the pebble pierces the plane Front.
fn crease_pierces_a_plane() -> Scene {
    let mut scene = pebble_scene();
    let sources = crease_edges(&scene);
    scene.sketch(
        PlaneChoice::Base(BasePlane::Front),
        &[SketchEdit::AddDerivation {
            kind: DerivationKind::Intersection,
            sources,
            construction: true,
            derived: Derived::default(),
        }],
    );
    scene
}

/// A circle on the plane Top whose centre is dimensioned to a Vertex of the pebble (its projection into the plane), and
/// extruded into a cylinder.
fn circle_dimensioned_to_a_vertex() -> Scene {
    let mut scene = pebble_scene();
    let vertex = scene.vertex_near(VERTEX_AT);
    // The projection of the Vertex into the plane of the sketch, a fixed point.
    let (sketch, _) = scene.sketch(
        PlaneChoice::Base(BasePlane::Top),
        &[SketchEdit::AddDerivation {
            kind: DerivationKind::Convert,
            sources: vec![vertex],
            construction: false,
            derived: Derived::default(),
        }],
    );
    let projected = scene
        .point_names(sketch)
        .into_iter()
        .next()
        .expect("the projection of the Vertex");
    let at = |edit: usize| SketchRef::Created { edit, index: 0 };
    let [dx, dy] = OFFSET_FROM_VERTEX;
    scene.edit_sketch(
        sketch,
        &[
            SketchEdit::AddPoint {
                position: Vec3::new(VERTEX_AT.x + dx, VERTEX_AT.y + dy, 0.0),
            },
            SketchEdit::AddEntity {
                geometry: EntityGeometry::Circle(CircleEntity {
                    center: at(0),
                    radius: CIRCLE_RADIUS,
                }),
                construction: false,
            },
            SketchEdit::AddConstraint {
                constraint: Constraint::Value(ValueConstraint::HorizontalDistance {
                    a: SketchRef::Name(projected.clone()),
                    b: at(0),
                    value: dx.abs(),
                }),
            },
            SketchEdit::AddConstraint {
                constraint: Constraint::Value(ValueConstraint::VerticalDistance {
                    a: SketchRef::Name(projected),
                    b: at(0),
                    value: dy.abs(),
                }),
            },
        ],
    );
    let _ = scene.extrude(
        sketch,
        ExtrudeExtent::Symmetric(CYLINDER_LENGTH),
        ExtrudeStart::Sketch,
        ToolOperation::NewBody,
    );
    scene
}
