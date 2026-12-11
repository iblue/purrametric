//! Moving a body by a similarity, a rigid motion or a uniform scaling with either: every point, curve and surface of
//! the body is replaced by its image, the parameters of the edges and of the curves of the lanes follow the parameters
//! that are lengths, the tolerances grow with the lengths, and under a reflection the orientation of every face is
//! reversed.

use std::cmp::Ordering;
use std::sync::Arc;

use pm_geometry::{BlendSection, Curve, CurveEval, PCurve, Surface, SurfaceEval};
use pm_numerics::{LINEAR_RESOLUTION, Transform, Vec2, compare_exact};

use crate::ids::{BodyId, EdgeId, FaceId, LaneId, VertexId};
use crate::objects::BlendKind;
use crate::world::{World, local_tol};

/// Why a body has no image under a similarity: an object whose geometry no type represents there. Under a rigid motion
/// every body has its image.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ImageError {
    /// The surface of the face has no image of its type ([`SurfaceEval::similar`]), e.g. a blend under a scaling.
    Surface(FaceId),
    /// The curve of the edge has none ([`CurveEval::similar`]).
    Curve(EdgeId),
    /// The curve of the lane in the parameter plane of its face has none ([`PCurve::mapped`]).
    PCurve(LaneId),
    /// The tolerance of the edge grows beyond the bound of the world ([`World::tolerance_bound`]).
    EdgeTolerance(EdgeId),
    /// The tolerance of the vertex grows beyond the bound of the world.
    VertexTolerance(VertexId),
}

/// The tolerance of an object under a similarity with the length factor `factor`: its stored tolerance, or the linear
/// resolution an empty one means, times the factor, in its stored form ([`local_tol`]: empty at or below the
/// resolution); none where it grows beyond `bound`. A rigid motion keeps it.
fn scaled_tol(tol: Option<f64>, factor: f64, bound: f64) -> Option<Option<f64>> {
    let scaled = tol.unwrap_or(LINEAR_RESOLUTION) * factor;
    let within = compare_exact(
        scaled,
        bound,
        "a tolerance as stored, scaled, against the bound of the model: the bound is the contract, one at it is kept",
    ) != Ordering::Greater;
    within.then(|| local_tol(Some(scaled), None, bound))
}

impl World {
    /// Moves `body` by the similarity `t` (a rigid motion, a uniform scaling by the factor s, a reflection, or several
    /// of them): every object of the body is replaced by its image, by one rule for every type of geometry.
    ///
    /// - **Vertex:** its point mapped, its tolerance times s: an empty one means the linear resolution, so that a
    ///   scaling by s > 1 gives it s times that, and one at or below the resolution after a scaling by s < 1 is empty.
    /// - **Edge:** the image of its curve ([`CurveEval::similar`]), whose parameter is that of the curve times the
    ///   factor k of the curve ([`CurveEval::parameter_factor`]: s where the parameter is a length, else 1), so the range
    ///   [k · t0, k · t1]; its tolerance times s, as for a vertex.
    /// - **Face:** the image of its surface ([`SurfaceEval::similar`]), whose parameters are those of the surface times
    ///   (k_u, k_v) ([`SurfaceEval::parameter_factors`]); the cross section of a blend with its lengths times s
    ///   ([`BlendSection::similar`]).
    /// - **Lane:** the curve in the parameter plane mapped by the factor of its edge and those of its face
    ///   ([`PCurve::mapped`]), so that it still runs over the parameter of its edge onto the surface of its face.
    ///
    /// A rigid motion is the special case s = 1: every factor is exactly 1, every parameter, range and tolerance stays,
    /// and every curve and surface keeps its parametrization. Everything else stays too: the IDs and the connections,
    /// the names, the smoothness of the edges, the blends' kinds and the sides of their contact curves.
    ///
    /// A reflection reverses the orientation of space, and the image of a surface keeps S_u × S_v as its normal, which
    /// then points against the image of the old normal. So every shell is reversed ([`World::reverse_shell`]):
    /// `facing` switches, every loop runs the other way round, and every face still covers the same part of its
    /// surface with its normal out of the material. E.g. the mirror image of a block is a block whose faces all are
    /// `Inward` on mirrored planes. The cross section of a blend ([`BlendKind::Section`]) belongs to the supports on the
    /// left and on the right of the direction of the chain, seen from outside the material, and the reversal exchanges
    /// left and right: the two offsets of a chamfer change places, and so does the side every contact curve of a blend
    /// records ([`crate::BlendSide`]).
    ///
    /// Every image is made before anything is written, so a body without an image stays as it was.
    ///
    /// # Parameters
    /// - `body`: the body to move; every other body of the world stays untouched.
    /// - `t`: the similarity.
    ///
    /// # Errors
    /// [`ImageError`] for the first object, in the order faces, edges, lanes, vertices, whose geometry has no image
    /// under `t` or whose tolerance grows beyond the bound of the world; never for a rigid motion.
    ///
    /// # Cost
    /// O(faces of the world) to find the faces, then one image per vertex, edge, lane and face of the body, each
    /// written into its arena, and O(lanes of the body) more under a reflection. Every object gets an image of its
    /// own: two faces that shared a surface hold equal surfaces afterwards, which the image of a shared object (a
    /// NURBS surface, a traced curve) stores twice.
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
    /// world.transform_body(body, &Transform::from_reflection(Vec3::X * 3.0, Vec3::X)).expect("a rigid motion");
    /// let Surface::Cylinder(image) = world.face(face).surface() else { panic!("a cylinder stays a cylinder") };
    /// assert_eq!(image.frame().origin(), Vec3::X * 6.0);
    /// assert_eq!(world.face(face).facing(), Facing::Inward);
    ///
    /// // Scaled by 2, the radius doubles; the angle of the rings stays their parameter.
    /// world.transform_body(body, &Transform::from_scale(2.0)).expect("a cylinder and circles have images");
    /// let Surface::Cylinder(image) = world.face(face).surface() else { panic!("a cylinder stays a cylinder") };
    /// assert_eq!(image.radius(), 2.0);
    /// ```
    pub fn transform_body(&mut self, body: BodyId, t: &Transform) -> Result<(), ImageError> {
        let factor = t.length_factor();
        let faces: Vec<FaceId> = self.body(body).faces().map(|f| f.id()).collect();
        let (edges, vertices) = self.edges_and_vertices(&faces);
        let surfaces: Vec<(Surface, Vec2)> = faces
            .iter()
            .map(|&f| {
                let surface = self.faces.get(f).surface();
                Ok((
                    surface.similar(t).ok_or(ImageError::Surface(f))?,
                    surface.parameter_factors(t),
                ))
            })
            .collect::<Result<_, ImageError>>()?;
        let bound = self.tolerance_bound();
        let curves: Vec<(Curve, f64, Option<f64>)> = edges
            .iter()
            .map(|&e| {
                let edge = self.edges.get(e);
                let image = edge.curve.similar(t).ok_or(ImageError::Curve(e))?;
                let tol = scaled_tol(edge.tol, factor, bound).ok_or(ImageError::EdgeTolerance(e))?;
                Ok((image, edge.curve.parameter_factor(t), tol))
            })
            .collect::<Result<_, ImageError>>()?;
        let mut pcurves: Vec<(LaneId, PCurve)> = Vec::new();
        for (&f, (_, across)) in faces.iter().zip(&surfaces) {
            for &l in self.faces.get(f).loops() {
                for &lane in self.loops.get(l).lanes() {
                    let along = self.edges.get(self.lanes.get(lane).edge).curve.parameter_factor(t);
                    let pcurve = self.lanes.get(lane).pcurve.mapped(along, *across);
                    pcurves.push((lane, pcurve.ok_or(ImageError::PCurve(lane))?));
                }
            }
        }
        let tolerances: Vec<Option<f64>> = vertices
            .iter()
            .map(|&v| scaled_tol(self.vertices.get(v).tol, factor, bound).ok_or(ImageError::VertexTolerance(v)))
            .collect::<Result<_, ImageError>>()?;
        for (v, tol) in vertices.into_iter().zip(tolerances) {
            let vertex = self.vertices.get_mut(v);
            vertex.point = t.apply_point(vertex.point);
            vertex.tol = tol;
        }
        for (e, (curve, k, tol)) in edges.into_iter().zip(curves) {
            let edge = self.edges.get_mut(e);
            edge.curve = curve;
            (edge.t0, edge.t1) = (edge.t0 * k, edge.t1 * k);
            edge.tol = tol;
        }
        for (lane, pcurve) in pcurves {
            self.lanes.get_mut(lane).pcurve = pcurve;
        }
        for (&f, (surface, _)) in faces.iter().zip(surfaces) {
            let face = self.faces.get_mut(f);
            face.surface = surface;
            if let Some(BlendKind::Section(section, edge)) = &face.blend {
                // The reflection exchanges the sides of a chamfer and of the faces of its edge with the orientation,
                // below.
                let image = BlendSection::similar(section, factor, false);
                // A circle under the factor 1 has no sides and stays the shared object it is.
                if !Arc::ptr_eq(&image, section) {
                    face.blend = Some(BlendKind::Section(image, edge.clone()));
                }
            }
        }
        if t.is_mirror() {
            self.reverse_faces(&faces);
        }
        Ok(())
    }
}
