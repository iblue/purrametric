//! The elements of mates: what a reference of a mate is reduced to (a point, a line, a plane, a circle, a surface of
//! revolution, a free surface or curve), in the coordinates of a definition, and how it lies in the assembly.
//!
//! An element carries a frame: its point (`origin`), its direction (`axis`: the normal of a plane, the direction of a
//! line, the axis of a circle or a surface of revolution) and two unit directions across it, fixed in the element,
//! that a mate measures offsets and turns across the axis with. A free surface or curve and the chain of a path are
//! given in the frame's coordinates.

use pm_analysis::prelude::*;
use pm_analysis::{Element, Shape};
use pm_features::{FeatureError, Located, State};
use pm_geometry::{Curve, CurveChain, CurveEval, Surface, SurfaceEval};
use pm_numerics::{Box2, LINEAR_RESOLUTION, SolveError, TARGET_DIVISOR, Transform, Vec3};
use pm_oriented_geometry::prelude::*;
use pm_topology::FaceId;
use pm_topology::Facing;

use crate::mate::BaseGeometry;

/// The kind of an element, without its data: what an error of a mate names. Declared in the order of the case tables
/// of the mates, which name a pair of kinds lower kind first.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum ElementKind {
    /// A point.
    Point,
    /// A straight line.
    Line,
    /// A plane.
    Plane,
    /// A circle.
    Circle,
    /// A circular cylinder.
    Cylinder,
    /// A circular cone.
    Cone,
    /// A sphere.
    Sphere,
    /// A torus.
    Torus,
    /// Any other face.
    Surface,
    /// Any other edge or curve.
    Curve,
    /// A chain of edges or curves: the path of a path mate.
    Path,
    /// An occurrence as a whole.
    Occurrence,
    /// An object that gives no element: a body, a sketch, a region.
    Other,
}

/// The form of an element with its measures.
#[derive(Clone, Debug)]
pub enum ElementForm {
    /// A point: the origin.
    Point,
    /// A line through the origin along the axis.
    Line,
    /// The plane through the origin with the axis as its normal (out of the material for a face).
    Plane,
    /// The circle about the origin in the plane across the axis.
    Circle {
        /// The radius, > 0.
        radius: f64,
    },
    /// The cylinder about the line through the origin along the axis.
    Cylinder {
        /// The radius, > 0.
        radius: f64,
    },
    /// The cone with its apex at the origin, widening along the axis.
    Cone {
        /// The half opening angle, in (0, π/2) rad.
        half_angle: f64,
    },
    /// The sphere about the origin.
    Sphere {
        /// The radius, > 0.
        radius: f64,
    },
    /// The torus about the origin with the axis as its axis.
    Torus {
        /// The major radius, from the axis to the middle of the tube.
        major: f64,
        /// The minor radius, of the tube, > 0.
        minor: f64,
    },
    /// A face on another surface, given in the frame's coordinates.
    Surface {
        /// The surface.
        surface: Surface,
        /// The parameters of the face.
        region: Box2,
        /// +1 if the normal of the surface points out of the material, −1 if into it.
        facing: f64,
    },
    /// An edge or a curve of another kind, given in the frame's coordinates.
    Curve {
        /// The curve.
        curve: Curve,
        /// Its range.
        range: (f64, f64),
    },
    /// A chain of edges or curves, the path of a path mate, given in the frame's coordinates.
    Path {
        /// The chain, in the direction of travel from its start.
        chain: CurveChain,
    },
    /// An occurrence as a whole: the frame of its definition.
    Occurrence,
}

/// An element of a mate.
///
/// Invariant: `axis`, `across[0]` and `across[1]` are unit vectors, pairwise perpendicular and right-handed
/// (across[0] × across[1] = axis); `tolerance` ≥ the linear resolution. Established by the constructors, kept by
/// [`MateElement::transformed`] (proper rigid motions only).
#[derive(Clone, Debug)]
pub struct MateElement {
    /// The form with its measures.
    pub form: ElementForm,
    /// The point of the element.
    pub origin: Vec3,
    /// The direction of the element.
    pub axis: Vec3,
    /// Two directions across the axis, fixed in the element.
    pub across: [Vec3; 2],
    /// How far the element may lie from its exact place.
    pub tolerance: f64,
}

impl MateElement {
    /// An element of the form `form` at `origin` along the unit `axis`, with the directions across it chosen from the
    /// axis alone ([`Vec3::any_perpendicular`]).
    ///
    /// # Preconditions
    /// `axis` is a unit vector; `tolerance` ≥ the linear resolution.
    pub fn new(form: ElementForm, origin: Vec3, axis: Vec3, tolerance: f64) -> MateElement {
        let first = axis.any_perpendicular();
        MateElement {
            form,
            origin,
            axis,
            across: [first, axis.cross(first)],
            tolerance,
        }
    }

    /// An element of the form `form` in the frame of the coordinates: origin 0, axis z, across x and y.
    pub fn in_frame(form: ElementForm, tolerance: f64) -> MateElement {
        MateElement {
            form,
            origin: Vec3::ZERO,
            axis: Vec3::Z,
            across: [Vec3::X, Vec3::Y],
            tolerance,
        }
    }

    /// The element of a base object: a base plane through the origin with its normal, a base axis, the origin.
    ///
    /// # Examples
    /// ```
    /// use pm_assembly::{BaseGeometry, ElementKind, MateElement};
    /// use pm_features::BasePlane;
    /// use pm_numerics::Vec3;
    ///
    /// let front = MateElement::of_base(BaseGeometry::Plane(BasePlane::Front));
    /// assert_eq!((front.kind(), front.axis), (ElementKind::Plane, -Vec3::Y));
    /// ```
    pub fn of_base(base: BaseGeometry) -> MateElement {
        match base {
            BaseGeometry::Plane(plane) => {
                MateElement::new(ElementForm::Plane, Vec3::ZERO, plane.normal(), LINEAR_RESOLUTION)
            }
            BaseGeometry::Axis(axis) => {
                let line = axis.line();
                MateElement::new(ElementForm::Line, line.origin(), line.direction(), LINEAR_RESOLUTION)
            }
            BaseGeometry::Origin => MateElement::in_frame(ElementForm::Point, LINEAR_RESOLUTION),
        }
    }

    /// The element of an occurrence as a whole: the frame of its definition.
    pub fn whole() -> MateElement {
        MateElement::in_frame(ElementForm::Occurrence, LINEAR_RESOLUTION)
    }

    /// The element of an object of `state`, in the coordinates of its definition: of a face or an edge by its shape
    /// ([`AnalysisWorld::shape`]; a face or an edge of another kind as a free surface or curve), of a vertex, a
    /// point of a sketch or a construction point its point, of an entity or a piece of a sketch or a construction
    /// curve its curve (a line, a circle or a free curve), of a construction plane its plane. None for an object that
    /// gives no element (a body, a sketch, a region) or a curve of several pieces.
    ///
    /// # Errors
    /// Those of [`State::point_of`] and [`State::curve_of`] for an object of a sketch whose image fails.
    ///
    /// # Cost
    /// O(1) for an analytic face or edge; a face on a surface of revolution its range; a sketch object its image.
    pub fn of_located(state: &State, located: Located) -> Result<Option<MateElement>, FeatureError> {
        let world = state.world();
        let element = match located {
            Located::Face(f) => {
                let face = world.face(f);
                let tolerance = world.tolerance(Element::Face(f));
                match world.shape(Element::Face(f)) {
                    Shape::Free => {
                        let facing = match face.facing() {
                            Facing::Outward => 1.0,
                            Facing::Inward => -1.0,
                        };
                        let form = ElementForm::Surface {
                            surface: face.surface().clone(),
                            region: face.uv_box(),
                            facing,
                        };
                        Some(MateElement::in_frame(form, tolerance))
                    }
                    shape => MateElement::of_shape(shape, tolerance),
                }
            }
            Located::Edge(e) => {
                let edge = world.edge(e);
                let tolerance = world.tolerance(Element::Edge(e));
                match world.shape(Element::Edge(e)) {
                    Shape::Free => {
                        let form = ElementForm::Curve {
                            curve: edge.curve().clone(),
                            range: (edge.t0(), edge.t1()),
                        };
                        Some(MateElement::in_frame(form, tolerance))
                    }
                    shape => MateElement::of_shape(shape, tolerance),
                }
            }
            Located::Vertex(v) => Some(MateElement::point(
                world.vertex(v).point(),
                world.tolerance(Element::Vertex(v)),
            )),
            Located::SketchPoint(..) | Located::Point(_) | Located::CurvePoint(..) => state
                .point_of(located)?
                .map(|p| MateElement::point(p, LINEAR_RESOLUTION)),
            Located::SketchEntity(..) | Located::SketchPiece(..) | Located::EdgePiece(..) | Located::Curve(_) => state
                .curve_of(located)?
                .map(|(curve, t0, t1)| MateElement::of_curve(curve, t0, t1)),
            Located::Plane(p) => {
                let frame = state.plane_at(p).frame;
                Some(MateElement::new(
                    ElementForm::Plane,
                    frame.origin(),
                    frame.z(),
                    LINEAR_RESOLUTION,
                ))
            }
            Located::Body(_) | Located::Sketch(_) | Located::Region(..) => None,
        };
        Ok(element)
    }

    /// The element of an analytic shape.
    fn of_shape(shape: Shape, tolerance: f64) -> Option<MateElement> {
        let element = match shape {
            Shape::Plane { origin, normal } => MateElement::new(ElementForm::Plane, origin, normal, tolerance),
            Shape::Cylinder { centre, axis, radius } => {
                MateElement::new(ElementForm::Cylinder { radius }, centre, axis, tolerance)
            }
            Shape::Cone {
                axis, apex, half_angle, ..
            } => MateElement::new(ElementForm::Cone { half_angle }, apex, axis, tolerance),
            Shape::Sphere { centre, radius } => MateElement::in_frame(ElementForm::Sphere { radius }, tolerance)
                .transformed(&Transform::from_translation(centre)),
            Shape::Torus {
                centre,
                axis,
                major,
                minor,
            } => MateElement::new(ElementForm::Torus { major, minor }, centre, axis, tolerance),
            Shape::Line { origin, direction } => MateElement::new(ElementForm::Line, origin, direction, tolerance),
            Shape::Circle { centre, axis, radius } => {
                MateElement::new(ElementForm::Circle { radius }, centre, axis, tolerance)
            }
            Shape::Point(p) => MateElement::point(p, tolerance),
            Shape::Free => return None,
        };
        Some(element)
    }

    /// The element of a point.
    fn point(p: Vec3, tolerance: f64) -> MateElement {
        MateElement::in_frame(ElementForm::Point, tolerance).transformed(&Transform::from_translation(p))
    }

    /// The element of a curve of a sketch or a construction curve over [t0, t1]: a line from its start, a circle, or a
    /// free curve.
    fn of_curve(curve: Curve, t0: f64, t1: f64) -> MateElement {
        match &curve {
            Curve::Line(line) => {
                MateElement::new(ElementForm::Line, line.eval(t0), line.direction(), LINEAR_RESOLUTION)
            }
            Curve::Circle(circle) => MateElement::new(
                ElementForm::Circle {
                    radius: circle.radius(),
                },
                circle.frame().origin(),
                circle.frame().z(),
                LINEAR_RESOLUTION,
            ),
            Curve::Ellipse(_) | Curve::Nurbs(_) | Curve::Surface(_) => {
                MateElement::in_frame(ElementForm::Curve { curve, range: (t0, t1) }, LINEAR_RESOLUTION)
            }
        }
    }

    /// The kind of the element.
    pub fn kind(&self) -> ElementKind {
        match self.form {
            ElementForm::Point => ElementKind::Point,
            ElementForm::Line => ElementKind::Line,
            ElementForm::Plane => ElementKind::Plane,
            ElementForm::Circle { .. } => ElementKind::Circle,
            ElementForm::Cylinder { .. } => ElementKind::Cylinder,
            ElementForm::Cone { .. } => ElementKind::Cone,
            ElementForm::Sphere { .. } => ElementKind::Sphere,
            ElementForm::Torus { .. } => ElementKind::Torus,
            ElementForm::Surface { .. } => ElementKind::Surface,
            ElementForm::Curve { .. } => ElementKind::Curve,
            ElementForm::Path { .. } => ElementKind::Path,
            ElementForm::Occurrence => ElementKind::Occurrence,
        }
    }

    /// The element carried by the proper rigid motion `motion`: its point and its directions; a free surface or curve
    /// keeps its coordinates in the frame.
    ///
    /// # Preconditions
    /// `motion` is rigid and proper (a pose: the mirror image of a definition is a definition of its own).
    pub fn transformed(&self, motion: &Transform) -> MateElement {
        assert!(
            !motion.is_mirror(),
            "an element is carried by poses, which are proper; a mirror image is a definition of its own"
        );
        MateElement {
            form: self.form.clone(),
            origin: motion.apply_point(self.origin),
            axis: motion.apply_direction(self.axis),
            across: self.across.map(|d| motion.apply_direction(d)),
            tolerance: self.tolerance,
        }
    }

    /// The mirror image of the element in the reflection `reflection`: its point and its directions reflected, the two
    /// directions across swapped so that they stay right-handed about the reflected axis (a reflection turns the hand
    /// of a frame, and any two perpendicular directions across serve the measures of a mate).
    ///
    /// # Preconditions
    /// `reflection` is a mirror; the element has no shape given in its frame's coordinates (a free surface or curve, a
    /// path), which a frame of the other hand would not carry.
    pub fn mirrored(&self, reflection: &Transform) -> MateElement {
        assert!(reflection.is_mirror(), "a mirror image is taken in a reflection");
        assert!(
            !matches!(
                self.form,
                ElementForm::Surface { .. } | ElementForm::Curve { .. } | ElementForm::Path { .. }
            ),
            "only an element of an analytic form is mirrored, got {:?}",
            self.kind()
        );
        MateElement {
            form: self.form.clone(),
            origin: reflection.apply_point(self.origin),
            axis: reflection.apply_direction(self.axis),
            across: [
                reflection.apply_direction(self.across[1]),
                reflection.apply_direction(self.across[0]),
            ],
            tolerance: self.tolerance,
        }
    }

    /// The curve of a piece of a path over its range: of an edge its curve, of an entity or a piece of a sketch or a
    /// construction curve its curve; none for an object without one or a curve of several pieces.
    ///
    /// # Errors
    /// Those of [`State::curve_of`] for an object of a sketch whose image fails.
    ///
    /// # Cost
    /// O(1) for an edge; a sketch object its image.
    pub fn piece_of(state: &State, located: Located) -> Result<Option<(Curve, f64, f64)>, FeatureError> {
        Ok(match located {
            Located::Edge(e) => {
                let edge = state.world().edge(e);
                Some((edge.curve().clone(), edge.t0(), edge.t1()))
            }
            Located::SketchEntity(..) | Located::SketchPiece(..) | Located::EdgePiece(..) | Located::Curve(_) => {
                state.curve_of(located)?
            }
            Located::Face(_)
            | Located::Vertex(_)
            | Located::SketchPoint(..)
            | Located::Point(_)
            | Located::CurvePoint(..)
            | Located::Plane(_)
            | Located::Body(_)
            | Located::Sketch(_)
            | Located::Region(..) => None,
        })
    }

    /// The centre of the profile of the planar face `face` of `state`: the area centroid of the region its outer loop
    /// bounds, in the coordinates of its definition; none for a face without an outer loop.
    ///
    /// # Preconditions
    /// The face lies on a plane.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] where the area of the loop does not converge.
    ///
    /// # Cost
    /// An adaptive quadrature over the lanes of the outer loop.
    pub fn profile_centre(state: &State, face: FaceId) -> Result<Option<Vec3>, SolveError> {
        let face = state.world().face(face);
        let Some(outer) = face.outer_loop() else {
            return Ok(None);
        };
        // The centroid within a hundredth of the linear resolution: its moment over the area, which is of the order of
        // the square of the size, needs the integrals to that accuracy times the size.
        let size = face.space_box().diagonal();
        let (_, uv) = face
            .loops()
            .nth(outer)
            .expect("the outer loop is one of the loops of the face")
            .uv_area_centroid(LINEAR_RESOLUTION * size / TARGET_DIVISOR)?;
        Ok(Some(face.surface().eval(uv.x, uv.y)))
    }

    /// The point of the frame coordinates `local` in the coordinates the element lies in.
    pub fn from_frame(&self, local: Vec3) -> Vec3 {
        self.origin + self.across[0] * local.x + self.across[1] * local.y + self.axis * local.z
    }

    /// The direction of the frame coordinates `local` in the coordinates the element lies in.
    pub fn direction_from_frame(&self, local: Vec3) -> Vec3 {
        self.across[0] * local.x + self.across[1] * local.y + self.axis * local.z
    }

    /// The frame coordinates of the point `p`.
    pub fn to_frame(&self, p: Vec3) -> Vec3 {
        let q = p - self.origin;
        Vec3::new(q.dot(self.across[0]), q.dot(self.across[1]), q.dot(self.axis))
    }
}
