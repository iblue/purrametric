//! Tests of the elements of mates: the objects of a part reduced to their elements by their shapes, and the base
//! objects.

use pm_analysis::prelude::*;
use pm_analysis::{Element, Shape};
use pm_features::{BaseAxis, BasePlane, Located, Part, State};
use pm_numerics::Vec3;

use crate::tests::{block, round};
use crate::*;

/// The final state of `part`.
fn state(part: &Part) -> &State {
    part.state_after(part.features().len() - 1).expect("regenerated")
}

/// The element of each face of `state`, with its shape.
fn faces(state: &State) -> Vec<(Shape, MateElement)> {
    let world = state.world();
    world
        .faces()
        .iter()
        .map(|(id, _)| {
            let element = MateElement::of_located(state, Located::Face(id))
                .expect("a face has no image to fail")
                .expect("a face gives an element");
            (world.shape(Element::Face(id)), element)
        })
        .collect()
}

#[test]
fn faces_edges_and_vertices_reduce_to_the_elements_of_their_shapes() {
    let bar = round(5.0, 20.0);
    let state = state(&bar);
    let elements = faces(state);
    let cylinder = elements
        .iter()
        .find(|(shape, _)| matches!(shape, Shape::Cylinder { .. }))
        .map(|(_, e)| e)
        .expect("the bar's side");
    assert!(matches!(cylinder.form, ElementForm::Cylinder { radius } if (radius - 5.0).abs() < 1e-12));
    assert!(cylinder.axis.cross(Vec3::Z).length() < 1e-12);
    assert!(Vec3::new(cylinder.origin.x, cylinder.origin.y, 0.0).length() < 1e-12);
    let top = elements
        .iter()
        .find(|(_, e)| e.kind() == ElementKind::Plane && e.axis.dist(Vec3::Z) < 1e-12)
        .map(|(_, e)| e)
        .expect("the bar's top");
    assert!((top.origin.z - 20.0).abs() < 1e-12);
    for element in elements.iter().map(|(_, e)| e) {
        let frame = [element.across[0], element.across[1], element.axis];
        assert!(frame.iter().all(|d| (d.length() - 1.0).abs() < 1e-12));
        assert!(
            element.across[0].cross(element.across[1]).dist(element.axis) < 1e-12,
            "right-handed"
        );
    }
    let world = state.world();
    let circles = world
        .edges()
        .iter()
        .filter_map(|(id, _)| MateElement::of_located(state, Located::Edge(id)).expect("no image to fail"))
        .filter(|e| matches!(e.form, ElementForm::Circle { radius } if (radius - 5.0).abs() < 1e-12))
        .count();
    assert_eq!(circles, 2, "the rims of the bar are circles");
    let cube = block(10.0, 10.0, 10.0);
    let state = cube.state_after(cube.features().len() - 1).expect("regenerated");
    let world = state.world();
    for (id, _) in world.edges().iter() {
        let element = MateElement::of_located(state, Located::Edge(id)).expect("no image to fail");
        assert_eq!(element.map(|e| e.kind()), Some(ElementKind::Line));
    }
    for (id, vertex) in world.vertices().iter() {
        let element = MateElement::of_located(state, Located::Vertex(id))
            .expect("no image to fail")
            .expect("a vertex is a point");
        assert_eq!((element.kind(), element.origin), (ElementKind::Point, vertex.point()));
    }
    let body = world.bodies().iter().next().map(|(id, _)| id).expect("a body");
    assert!(
        MateElement::of_located(state, Located::Body(body))
            .expect("no image to fail")
            .is_none(),
        "a body gives no element"
    );
}

#[test]
fn base_objects_are_planes_axes_and_the_origin() {
    for (plane, normal) in [(BasePlane::Top, Vec3::Z), (BasePlane::Right, Vec3::X)] {
        let element = MateElement::of_base(BaseGeometry::Plane(plane));
        assert_eq!(
            (element.kind(), element.axis, element.origin),
            (ElementKind::Plane, normal, Vec3::ZERO)
        );
    }
    let axis = MateElement::of_base(BaseGeometry::Axis(BaseAxis::Y));
    assert_eq!((axis.kind(), axis.axis), (ElementKind::Line, Vec3::Y));
    let origin = MateElement::of_base(BaseGeometry::Origin);
    assert_eq!((origin.kind(), origin.origin), (ElementKind::Point, Vec3::ZERO));
}
