//! What elements of the topology measure, for the measuring tool of an application: the shape of a face or an edge
//! (the kind of its geometry with its radius, centre, axis, normal or direction), and between two elements their
//! distance, the angle between their planes and lines, the distance of two parallel planes and that of their centres
//! or axes. Also the direction a plane or a line gives, e.g. the pull direction of a draft analysis.

use std::f64::consts::FRAC_PI_2;

use pm_geometry::{Curve, Surface};
use pm_numerics::{Vec3, atan2, floored_tolerance};
use pm_oriented_geometry::prelude::*;
use pm_topology::{FaceRef, World};

use crate::distance::{Distance, Element};

/// The shape of an element: the kind of its geometry with the measures that kind has.
///
/// Invariant: every axis, normal and direction is a unit vector; radii are positive. Established by
/// [`crate::AnalysisWorld::shape`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Shape {
    /// A planar face.
    Plane {
        /// A point of the plane: the origin of its frame.
        origin: Vec3,
        /// The normal of the face, out of the material.
        normal: Vec3,
    },
    /// A face on a circular cylinder.
    Cylinder {
        /// The point of the axis level with the middle of the face's range along it.
        centre: Vec3,
        /// The direction of the axis.
        axis: Vec3,
        /// The radius.
        radius: f64,
    },
    /// A face on a circular cone.
    Cone {
        /// The point of the axis level with the middle of the face's range along it.
        centre: Vec3,
        /// The direction of the axis, towards where the cone widens.
        axis: Vec3,
        /// The apex, where the cone's radius is 0.
        apex: Vec3,
        /// The half opening angle, in rad.
        half_angle: f64,
    },
    /// A face on a sphere.
    Sphere {
        /// The centre.
        centre: Vec3,
        /// The radius.
        radius: f64,
    },
    /// A face on a torus.
    Torus {
        /// The centre, on the axis.
        centre: Vec3,
        /// The direction of the axis.
        axis: Vec3,
        /// The major radius, from the axis to the middle of the tube.
        major: f64,
        /// The minor radius, of the tube.
        minor: f64,
    },
    /// A straight edge.
    Line {
        /// A point of the line: the start of the edge.
        origin: Vec3,
        /// The direction of the edge, of rising parameter.
        direction: Vec3,
    },
    /// An edge on a circle, or an arc of it.
    Circle {
        /// The centre.
        centre: Vec3,
        /// The axis, the normal of the plane of the circle.
        axis: Vec3,
        /// The radius.
        radius: f64,
    },
    /// A vertex.
    Point(Vec3),
    /// A face or an edge of another kind (a free form, an ellipse): no measure of its kind.
    Free,
}

impl Shape {
    /// The centre of a shape that has one: a circle, a sphere, a torus, the point on the axis of a cylinder or a cone.
    pub fn centre(&self) -> Option<Vec3> {
        match *self {
            Shape::Cylinder { centre, .. }
            | Shape::Cone { centre, .. }
            | Shape::Sphere { centre, .. }
            | Shape::Torus { centre, .. }
            | Shape::Circle { centre, .. } => Some(centre),
            Shape::Plane { .. } | Shape::Line { .. } | Shape::Point(_) | Shape::Free => None,
        }
    }

    /// The axis of a shape of revolution that has one: a cylinder, a cone, a torus, a circle.
    pub fn axis(&self) -> Option<Vec3> {
        match *self {
            Shape::Cylinder { axis, .. }
            | Shape::Cone { axis, .. }
            | Shape::Torus { axis, .. }
            | Shape::Circle { axis, .. } => Some(axis),
            Shape::Plane { .. } | Shape::Sphere { .. } | Shape::Line { .. } | Shape::Point(_) | Shape::Free => None,
        }
    }

    /// The direction of a plane (its normal) or of a line, the one an application takes as a direction from a pick.
    pub fn direction(&self) -> Option<Vec3> {
        match *self {
            Shape::Plane { normal, .. } => Some(normal),
            Shape::Line { direction, .. } => Some(direction),
            Shape::Cylinder { .. }
            | Shape::Cone { .. }
            | Shape::Sphere { .. }
            | Shape::Torus { .. }
            | Shape::Circle { .. }
            | Shape::Point(_)
            | Shape::Free => None,
        }
    }

    /// The radius of a cylinder, a sphere or a circle.
    pub fn radius(&self) -> Option<f64> {
        match *self {
            Shape::Cylinder { radius, .. } | Shape::Sphere { radius, .. } | Shape::Circle { radius, .. } => {
                Some(radius)
            }
            Shape::Plane { .. }
            | Shape::Cone { .. }
            | Shape::Torus { .. }
            | Shape::Line { .. }
            | Shape::Point(_)
            | Shape::Free => None,
        }
    }
}

/// What two elements measure against each other ([`crate::AnalysisWorld::measure_pair`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PairMeasure {
    /// The minimum distance and its feet.
    pub distance: Distance,
    /// The angle between two planes, two lines, or a plane and a line, in [0, π/2] rad: between the normals or the
    /// directions without their sense, and for a plane and a line the complement of that between the normal and the
    /// line. None for other shapes.
    pub angle: Option<f64>,
    /// The distance between two parallel planes along their normal; none unless both are planes and parallel.
    pub normal_distance: Option<f64>,
    /// The distance between the centres of two shapes that have one: between their axes where both have parallel
    /// axes; between the centres where one has no axis or is an edge; none for two faces whose axes are not parallel.
    pub centre_distance: Option<f64>,
}

/// The shape of `element`: see [`crate::AnalysisWorld::shape`].
pub(crate) fn shape(world: &World, element: Element) -> Shape {
    match element {
        Element::Vertex(v) => Shape::Point(world.vertex(v).point()),
        Element::Edge(e) => {
            let edge = world.edge(e);
            match edge.curve() {
                Curve::Line(line) => Shape::Line {
                    origin: edge.point(edge.t0()),
                    direction: line.direction(),
                },
                Curve::Circle(circle) => Shape::Circle {
                    centre: circle.frame().origin(),
                    axis: circle.frame().z(),
                    radius: circle.radius(),
                },
                Curve::Ellipse(_) | Curve::Nurbs(_) | Curve::Surface(_) => Shape::Free,
            }
        }
        Element::Face(f) => face_shape(world.face(f)),
    }
}

/// The shape of a face.
fn face_shape(face: FaceRef<'_>) -> Shape {
    let middle = face.uv_box().center();
    // The point of the axis through `origin` along `axis` level with the middle of the face.
    let on_axis = |origin: Vec3, axis: Vec3| origin + axis * axis.dot(face.point(middle) - origin);
    match face.surface() {
        Surface::Plane(plane) => Shape::Plane {
            origin: plane.frame().origin(),
            normal: face.normal(middle),
        },
        Surface::Cylinder(cylinder) => Shape::Cylinder {
            centre: on_axis(cylinder.frame().origin(), cylinder.frame().z()),
            axis: cylinder.frame().z(),
            radius: cylinder.radius(),
        },
        Surface::Cone(cone) => Shape::Cone {
            centre: on_axis(cone.frame().origin(), cone.frame().z()),
            axis: cone.frame().z(),
            apex: cone.apex(),
            half_angle: cone.half_angle(),
        },
        Surface::Sphere(sphere) => Shape::Sphere {
            centre: sphere.frame().origin(),
            radius: sphere.radius(),
        },
        Surface::Torus(torus) => Shape::Torus {
            centre: torus.frame().origin(),
            axis: torus.frame().z(),
            major: torus.major(),
            minor: torus.minor(),
        },
        Surface::Nurbs(_)
        | Surface::Subd(_)
        | Surface::Extrusion(_)
        | Surface::Blend(_)
        | Surface::Sweep(_)
        | Surface::Loft(_)
        | Surface::GuidedLoft(_)
        | Surface::Offset(_) => Shape::Free,
    }
}

/// How far the element may lie from its exact place: the largest tolerance of the edges of a face, of an edge and its
/// vertices, of a vertex; at least the linear resolution.
pub(crate) fn tolerance(world: &World, element: Element) -> f64 {
    floored_tolerance(match element {
        Element::Vertex(v) => world.vertex(v).tolerance(),
        Element::Edge(e) => world.edge(e).largest_tolerance(),
        Element::Face(f) => world.face(f).largest_edge_tolerance(),
    })
}

/// What `a` and `b` measure against each other: see [`crate::AnalysisWorld::measure_pair`].
pub(crate) fn measure_pair(world: &World, a: Element, b: Element) -> PairMeasure {
    let distance = crate::distance::model_distance(world, a, b);
    let (sa, sb) = (shape(world, a), shape(world, b));
    // Directions are compared by the deviation they cause over the extent of both elements, against the sum of their
    // tolerances.
    let lever = crate::distance::element_box(world, a)
        .union(&crate::distance::element_box(world, b))
        .diagonal();
    let tol = tolerance(world, a) + tolerance(world, b);
    let parallel = |x: Vec3, y: Vec3| x.is_parallel_within(y, lever, tol);
    // The angle between two directions without their sense, in [0, π/2].
    let acute = |x: Vec3, y: Vec3| atan2(x.cross(y).length(), x.dot(y).abs());
    let angle = match (sa, sb) {
        (Shape::Plane { normal: x, .. }, Shape::Plane { normal: y, .. })
        | (Shape::Line { direction: x, .. }, Shape::Line { direction: y, .. }) => Some(acute(x, y)),
        (Shape::Plane { normal, .. }, Shape::Line { direction, .. })
        | (Shape::Line { direction, .. }, Shape::Plane { normal, .. }) => Some(FRAC_PI_2 - acute(normal, direction)),
        _ => None,
    };
    let normal_distance = match (sa, sb) {
        (Shape::Plane { origin: oa, normal: na }, Shape::Plane { origin: ob, .. }) => match sb.direction() {
            Some(nb) if parallel(na, nb) => Some(na.dot(ob - oa).abs()),
            _ => None,
        },
        _ => None,
    };
    let is_edge = |e: Element| matches!(e, Element::Edge(_));
    let centre_distance = match (sa.centre(), sb.centre()) {
        (Some(ca), Some(cb)) => match (sa.axis(), sb.axis()) {
            (Some(xa), Some(xb)) if parallel(xa, xb) => Some((cb - ca).perpendicular_to(xa).length()),
            (Some(_), Some(_)) if !(is_edge(a) || is_edge(b)) => None,
            _ => Some(ca.dist(cb)),
        },
        _ => None,
    };
    PairMeasure {
        distance,
        angle,
        normal_distance,
        centre_distance,
    }
}
