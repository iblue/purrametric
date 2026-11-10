//! Moving a body by a rigid motion: every point, curve and surface of the body is replaced by its image, and under a
//! reflection the orientation of every face is reversed.

use std::sync::Arc;

use pm_geometry::{BlendSection, CurveEval, SurfaceEval};
use pm_numerics::Transform;

use crate::ids::{BodyId, FaceId};
use crate::objects::BlendKind;
use crate::world::World;

impl World {
    /// Moves `body` by the rigid motion `t`: the point of every vertex, the curve of every edge and the surface of
    /// every face are replaced by their images under `t`. Everything else stays: the IDs and the connections, the
    /// names, the tolerances, the smoothness of the edges, the blends, the ranges of the edges and the curves of the
    /// lanes in the parameter planes, because the image of a curve or a surface keeps its parametrization
    /// ([`CurveEval::transformed`], [`SurfaceEval::transformed`]).
    ///
    /// A reflection reverses the orientation of space, and the image of a surface keeps S_u × S_v as its normal, which
    /// then points against the image of the old normal. So every shell is reversed ([`World::reverse_shell`]):
    /// `facing` switches, every loop runs the other way round, and every face still covers the same part of its
    /// surface with its normal out of the material. E.g. the mirror image of a block is a block whose faces all are
    /// `Inward` on mirrored planes.
    ///
    /// The cross section of a blend ([`BlendKind::Section`]) keeps its courses, which are lengths; under a reflection
    /// the two offsets of a chamfer change places ([`BlendSection::swapped`]). They belong to the supports on the left
    /// and on the right of the direction of the chain, seen from outside the material, and a reflection exchanges
    /// left and right: the image of a chamfered body is what the same chamfer with its offsets exchanged makes of the
    /// image of the body.
    ///
    /// # Parameters
    /// - `body`: the body to move; every other body of the world stays untouched.
    /// - `t`: the motion, a rotation or a reflection with a translation.
    ///
    /// # Preconditions
    /// `t` is a rigid motion ([`Transform::is_rigid`]); a scaling would change the lengths that the parameters of the
    /// geometry are.
    ///
    /// # Cost
    /// O(faces of the world) to find the faces, then one image per vertex, edge and face of the body, each written
    /// into its arena, and O(lanes of the body) more under a reflection. Every object gets an image of its own: two
    /// faces that shared a surface hold equal surfaces afterwards, which the image of a shared object (a NURBS
    /// surface, a traced curve) stores twice.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, Curve, Cylinder, Frame, Line2, PCurve, Surface};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::{Transform, Vec2, Vec3};
    /// use pm_topology::{BodyKind, Direction, Facing, LaneSpec, LoopSpec, World};
    ///
    /// // A sheet of one face: the mantle of a cylinder of radius 1 about z, between its rings at z = 0 and z = 2.
    /// let name = |n| Name::numbered(None, Token::Extrude, n);
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let mut world = World::new();
    /// let body = world.add_body(BodyKind::Sheet, name(1));
    /// let shell = world.add_shell(body);
    /// let ring = |world: &mut World, z: f64, direction| {
    ///     let at = Frame::new(Vec3::Z * z, Vec3::Z, Vec3::X).expect("not parallel");
    ///     let circle = Curve::Circle(Circle::new(at, 1.0));
    ///     let edge = world.add_edge(circle, 0.0, std::f64::consts::TAU, None, None, None, None);
    ///     let pcurve = PCurve::Line2(Line2::new(Vec2::new(0.0, z), Vec2::new(1.0, 0.0)));
    ///     LoopSpec { lanes: vec![LaneSpec { edge, direction, pcurve }] }
    /// };
    /// let loops = vec![ring(&mut world, 0.0, Direction::Along), ring(&mut world, 2.0, Direction::Against)];
    /// let mantle = Surface::Cylinder(Cylinder::new(frame, 1.0));
    /// let face = world.add_face(shell, mantle, Facing::Outward, name(2), None, loops);
    ///
    /// // Mirrored in the plane x = 3, the axis stands at x = 6 and the face is seen from the other side of its
    /// // surface.
    /// world.transform_body(body, &Transform::from_reflection(Vec3::X * 3.0, Vec3::X));
    /// let Surface::Cylinder(image) = world.face(face).surface() else { panic!("a cylinder stays a cylinder") };
    /// assert_eq!(image.frame().origin(), Vec3::X * 6.0);
    /// assert_eq!(world.face(face).facing(), Facing::Inward);
    /// ```
    pub fn transform_body(&mut self, body: BodyId, t: &Transform) {
        assert!(
            t.is_rigid(),
            "a body is moved by rigid motions only, got the scale {}",
            t.scale()
        );
        let faces: Vec<FaceId> = self.body(body).faces().map(|f| f.id()).collect();
        let (edges, vertices) = self.edges_and_vertices(&faces);
        for v in vertices {
            let vertex = self.vertices.get_mut(v);
            vertex.point = t.apply_point(vertex.point);
        }
        for e in edges {
            let edge = self.edges.get_mut(e);
            edge.curve = edge.curve.transformed(t);
        }
        for &f in &faces {
            let face = self.faces.get_mut(f);
            face.surface = face.surface.transformed(t);
        }
        if t.is_mirror() {
            self.reverse_faces(&faces);
            for &f in &faces {
                let face = self.faces.get(f);
                let Some(BlendKind::Section(section)) = &face.blend else {
                    continue;
                };
                let swapped = BlendSection::swapped(section);
                // A circle has no sides and stays the shared object it is; only an exchanged chamfer is written.
                if !Arc::ptr_eq(&swapped, section) {
                    self.faces.get_mut(f).blend = Some(BlendKind::Section(swapped));
                }
            }
        }
    }
}
