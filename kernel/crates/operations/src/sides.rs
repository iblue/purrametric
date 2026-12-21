//! The sides of the faces of a solid, and a solid taken as the intersection of the sides of its faces, as a union of
//! such intersections, or as one of them less pieces cut out of it.
//!
//! The side of a face is the region its surface bounds on the side of the material: the half-space behind a plane,
//! the inside of a cylinder, a sphere or a torus where the face faces away from the axis or the centre (its normal is
//! the normal of the surface), their outside where it faces towards them. A solid that is exactly the intersection of
//! the sides of its faces (a column, a block, a ball, a slab of a torus between planes) is told by its surfaces and
//! facings alone, and its image under images of its faces is the intersection of the sides of their images, whatever
//! its topology becomes: two faces that were apart come to meet, a face whose side holds the rest goes, a ring closes
//! around its axis. Nothing new is defined: every face of the image lies on the image of a face.
//!
//! The sides are taken within a cube about the solid that lies in the model space ([`Cube`]): the intersection starts
//! from the cube and takes one side after the other by the boolean. A plane trims by a sheet over the cube, which
//! keeps what lies behind it; a cylinder, a sphere and a torus give a solid of their own, the column of the cylinder
//! through the cube, the ball, the solid of the torus, and the side is that solid or the cube less it. What reaches a
//! face of the cube or an end of a column is unbounded within the cube and no solid; sides that leave a direction
//! open (a cylinder and the plane of one end) are told so before any boolean ([`leave_a_direction_open`]).
//!
//! | The surface of a face | Its side within the cube |
//! |---|---|
//! | a plane | what lies behind a sheet on the plane over the projection of the cube; the whole cube or nothing where the plane misses the cube |
//! | a cylinder | the column of the cylinder along its axis through the cube, or the cube less it; nothing or the whole cube where the cylinder misses the cube |
//! | a sphere | the ball, or the cube less it |
//! | a torus whose tube does not reach its axis | the solid of the torus, or the cube less it |
//! | any other surface, a torus whose tube reaches its axis, a side that would leave the model space | none: the solid is not taken so |
//! | a blend (a round, a chamfer, a corner or an end of blends), whatever its surface | none: it is the blend of the edge between its supports, no face with a side of its own; the solid is read so once its blends are taken out |
//!
//! A solid that is a union of such pieces (two revolves of which the second passes through the first) is the union of
//! the intersections of the sides of their images. Its pieces are read along its concave edges ([`pieces`]): the
//! sets of faces of the cut across several faces, two sets with faces on one surface facing one side joined, each
//! with the shared faces that border it; one piece is the solid. One surface is one set of points, whatever values
//! reach it ([`have_one_side`]): the faces of an image each take their surface for themselves.
//!
//! A solid that is one such piece less pieces cut out of it (a block with a notch over an edge, a step) is read by
//! what its faces bound ([`image_less_cuts`]): the faces whose side holds the solid bound it from outside, and the
//! others, joined along the concave edges between them, bound the pieces cut out, each the intersection of the sides
//! of its faces turned.
//!
//! The reading by pieces tells where a skin of the solid is no longer the union of the images of its pieces. Of
//! single cells without building the pieces ([`not_the_union`]): a vertex of a cut that lies beyond the side of a face
//! of its piece, two faces that share no piece and meet along a convex edge, a corner of a piece that lay inside
//! another and lies outside every other. And of all cells at once ([`skin_left_the_union`]): the skin is asked what
//! shows the solid to be the union of its pieces, with the sides of the images.
//!
//! Cost: per face one boolean of the solids so far with its side, and per plane or cylinder a sheet or a column; the
//! questions of single cells of a skin take no boolean, the question of the union the booleans of the reading twice.

use std::cell::OnceCell;
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::TAU;

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_face_algorithms::{Containment, Convexity};
use pm_geometric_algorithms::GeometricAlgorithmsSurface;
use pm_geometry::{Circle, Coincidence, Curve, Frame, Implicit, Line, Plane, Surface, SurfaceEval};
use pm_naming::Name;
use pm_numerics::{
    ANGULAR_RESOLUTION, Box3, Comparison, DisjointSets, LINEAR_RESOLUTION, MODEL_EXTENT, Vec3, classify,
    compare_with_tolerance, sqrt,
};
use pm_oriented_geometry::faces_space_box;
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, Direction, EdgeRef, FaceId, FaceRef, Facing, VertexId, VertexRef, World};

use crate::boolean::boolean;
use crate::prelude::*;
use crate::skin::Skin;
use crate::solid_offset::{Extent, is_concave};
use crate::{BoolOp, FaceImage, ProfileLoop, ProfileSegment, SkinCell, SweepCell, SweepEnd};

/// How far the farthest point of a solid of the construction lies from the centre of the cube, in half-sizes of the
/// cube: a sheet on a plane through the cube reaches √(2² + 2²) + √3 ≈ 4.6 of them (its square of half-size
/// [`SPAN`] about the foot of the centre, which lies within √3 of it), a column √(2² + 3) ≈ 2.7 beside its radius;
/// eight leave room for the radius of a column and for rounding.
const CUBE_REACH: f64 = 8.0;

/// How exactly the area of a solid is measured where it scales the tolerance of its volume, in mm²: the tolerance
/// needs the size of the area, not its digits.
const AREA_ACCURACY: f64 = 1.0;

/// The half-size of a sheet on a plane and the half-length of a column along its axis, in half-sizes of the cube:
/// two, more than the √3 within which every point of the cube lies from its centre, so that the rim of a sheet and the
/// ends of a column lie outside the cube.
const SPAN: f64 = 2.0;

/// The cube within which the sides of the faces of a solid are built: about the centre of the box of the solid, so
/// large that every solid of the construction lies in the model space.
///
/// Invariant: `half` is positive, and the cube about `centre` reaches no farther than [`MODEL_EXTENT`] /
/// [`CUBE_REACH`] beyond it. Established by [`Cube::about`].
#[derive(Clone, Copy, Debug)]
struct Cube {
    centre: Vec3,
    half: f64,
}

impl Cube {
    /// The cube about `bounds`, the box of a solid: about its centre, with the half-size that keeps every solid of the
    /// construction in the model space. None where that cube does not hold the box with room around it, the box
    /// reaching more than half way to its faces.
    ///
    /// # Cost
    /// O(1).
    fn about(bounds: Box3) -> Option<Cube> {
        let centre = bounds.center();
        let half = (MODEL_EXTENT - centre.length()) / CUBE_REACH;
        let reach = (bounds.max - bounds.min).max_norm();
        match compare_with_tolerance(reach, half, LINEAR_RESOLUTION) {
            Comparison::Less => Some(Cube { centre, half }),
            Comparison::Within | Comparison::Greater => None,
        }
    }

    /// Whether the plane through `origin` with the unit normal `normal` misses the cube: every point of the cube lies
    /// farther from it than its tolerance. The signed distance of the centre from the plane along `normal` with it.
    fn misses_plane(&self, origin: Vec3, normal: Vec3) -> (bool, f64) {
        let signed = (self.centre - origin).dot(normal);
        let reach = self.half * sqrt(3.0);
        let misses = match compare_with_tolerance(signed.abs(), reach, LINEAR_RESOLUTION) {
            Comparison::Greater => true,
            Comparison::Less | Comparison::Within => false,
        };
        (misses, signed)
    }

    /// The diagonal of the cube: the extent of what is built within it.
    fn diagonal(&self) -> f64 {
        2.0 * self.half * sqrt(3.0)
    }

    /// Whether `face`, a face of a solid built within the cube, lies on a face of the cube: its inner point lies on
    /// the boundary of the cube within the linear resolution. A side of a face of the model lies inside the cube,
    /// which holds the solid with room around it ([`Cube::about`]).
    ///
    /// # Cost
    /// The inner point of the face.
    fn holds_on_its_boundary(&self, face: FaceRef<'_>) -> bool {
        let reach = (face.point(face.inner_point()) - self.centre).max_norm();
        match compare_with_tolerance(reach, self.half, LINEAR_RESOLUTION) {
            Comparison::Within | Comparison::Greater => true,
            Comparison::Less => false,
        }
    }

    /// The cube as a solid, every face named `rest`, the body named `body`.
    fn solid(&self, world: &mut World, rest: &Name, body: &Name) -> Option<BodyId> {
        let frame = Frame::new(self.centre - Vec3::new(0.0, 0.0, self.half), Vec3::Z, Vec3::X)?;
        let corners = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
            .map(|(x, y)| frame.origin() + frame.x() * (x * self.half) + frame.y() * (y * self.half));
        extruded(
            world,
            frame,
            square(&corners, rest),
            frame.z() * (2.0 * self.half),
            rest,
            rest,
            body,
        )
    }
}

/// The side of a face within the cube ([`side_of`]).
enum Side {
    /// The whole cube: its surface misses the cube, which lies on the side of the material.
    Whole,
    /// Nothing of the cube: its surface misses the cube, which lies on the other side.
    Nothing,
    /// What lies behind the sheet `body`, a face on the plane over the cube that faces out of the material.
    Behind(BodyId),
    /// The solid `body` (a column, a ball, the solid of a torus): the side is that solid where `inside`, the cube less
    /// it otherwise.
    Solid { body: BodyId, inside: bool },
}

/// The side of a face on `surface` facing `facing` within `cube` ([`Side`]): its face on the surface named `name`,
/// every other face (the ends of a column) `rest`, the body `body`. None for a surface the module does not take a side
/// of, or where a solid of it would leave the model space.
///
/// # Cost
/// A sheet or a column for a plane or a cylinder that crosses the cube, one face for a sphere or a torus.
fn side_of(
    world: &mut World,
    surface: &Surface,
    facing: Facing,
    cube: Cube,
    name: &Name,
    rest: &Name,
    body: &Name,
) -> Option<Side> {
    with_side(surface)?;
    // The normal of the face points out of the material; that of the surface points away from an axis or a centre.
    let outward = facing == Facing::Outward;
    match surface {
        Surface::Plane(plane) => {
            let frame = plane.frame();
            let front = if outward { frame.z() } else { -frame.z() };
            let (misses, signed) = cube.misses_plane(frame.origin(), front);
            if misses {
                // The centre lies behind the face (in the material) where its distance along the front is negative;
                // the plane misses the cube, so the distance is not within the tolerance of zero.
                return match classify(signed, LINEAR_RESOLUTION) {
                    Comparison::Less => Some(Side::Whole),
                    Comparison::Greater => Some(Side::Nothing),
                    Comparison::Within => None,
                };
            }
            let foot = cube.centre - front * signed;
            let sheet = Frame::new(foot, front, frame.x())?;
            let reach = SPAN * cube.half;
            let corners = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
                .map(|(x, y)| foot + sheet.x() * (x * reach) + sheet.y() * (y * reach));
            let made = world.planar_sheet(Plane::new(sheet), &[square(&corners, rest)], name.clone(), body.clone());
            made.ok().map(Side::Behind)
        }
        Surface::Cylinder(cylinder) => {
            let frame = cylinder.frame();
            let (axis, radius) = (frame.z(), cylinder.radius());
            let along = (cube.centre - frame.origin()).dot(axis);
            let off = (cube.centre - frame.origin() - axis * along).length();
            let misses = match compare_with_tolerance(off, radius + cube.half * sqrt(3.0), LINEAR_RESOLUTION) {
                Comparison::Greater => true,
                Comparison::Less | Comparison::Within => false,
            };
            if misses {
                // The cube lies outside the cylinder: none of the inside, the whole of the outside.
                return Some(if outward { Side::Nothing } else { Side::Whole });
            }
            let reach = SPAN * cube.half;
            if !in_model_space(cube.centre, reach + radius + off) {
                return None;
            }
            let start = Frame::new(frame.origin() + axis * (along - reach), axis, frame.x())?;
            let circle = ProfileLoop {
                segments: vec![ProfileSegment {
                    curve: Curve::Circle(Circle::new(start, radius)),
                    t0: 0.0,
                    t1: TAU,
                    direction: Direction::Along,
                    name: rest.clone(),
                }],
                corners: vec![],
            };
            let column = extruded(world, start, circle, axis * (2.0 * reach), name, rest, body)?;
            Some(Side::Solid {
                body: column,
                inside: outward,
            })
        }
        Surface::Sphere(sphere) => {
            if !in_model_space(sphere.frame().origin(), sphere.radius()) {
                return None;
            }
            Some(Side::Solid {
                body: closed_face(world, surface.clone(), name, body),
                inside: outward,
            })
        }
        Surface::Torus(torus) => {
            if !in_model_space(torus.frame().origin(), torus.major() + torus.minor()) {
                return None;
            }
            Some(Side::Solid {
                body: closed_face(world, surface.clone(), name, body),
                inside: outward,
            })
        }
        _ => None,
    }
}

/// The surface as one that has a side ([`side_of`]), with its signed distance: a plane, a cylinder, a sphere, a torus
/// whose tube does not reach its axis. None for every other surface.
fn with_side(surface: &Surface) -> Option<Implicit<'_>> {
    match surface {
        Surface::Plane(_) | Surface::Cylinder(_) | Surface::Sphere(_) => surface.implicit(),
        Surface::Torus(torus) => match compare_with_tolerance(torus.minor(), torus.major(), LINEAR_RESOLUTION) {
            Comparison::Less => surface.implicit(),
            Comparison::Within | Comparison::Greater => None,
        },
        _ => None,
    }
}

/// The side of the face `face` ([`with_side`]): that of its surface, and none for a blend. A round, a chamfer and the
/// corner and end faces of blends are no faces with a shape of their own but the blend of the edge between their
/// supports, which is built again on whatever that edge becomes; read as a side, the surface of a round would stay
/// where it is while its supports move. A solid with a blend left in it is not read by its sides.
fn side_of_face(face: FaceRef<'_>) -> Option<Implicit<'_>> {
    if face.blend().is_some() {
        return None;
    }
    with_side(face.surface())
}

/// The extent of the faces `faces`, over which directions count where the surfaces of two of them are compared
/// ([`have_one_side`]): the diagonal of the box of their vertices, which costs no evaluation; where they have no
/// vertex (a column between two rings), that of the boxes of the faces.
///
/// # Cost
/// The lanes of the faces; the boxes of the faces only where none has a vertex.
fn extent_of(world: &World, faces: &[FaceId]) -> f64 {
    let mut corners = faces
        .iter()
        .flat_map(|&face| world.face(face).lanes())
        .filter_map(|lane| lane.start_vertex())
        .map(|vertex| vertex.point())
        .peekable();
    if corners.peek().is_some() {
        return Box3::from_points(corners).diagonal();
    }
    faces
        .iter()
        .map(|&face| world.face(face).space_box())
        .reduce(|a, b| a.union(&b))
        .map_or(0.0, |bounds| bounds.diagonal())
}

/// Whether a face on the surface `a.0` with the facing `a.1` and a face on `b.0` with `b.1` have one side
/// ([`side_of`]): the two surfaces are one set of points, and the material lies on the same side of both. Equal
/// surfaces are one. So are two surfaces with a side whose definitions make one set of points
/// ([`Surface::coincidence`], within the linear resolution over the extent `extent` gives): the two pieces of the side
/// of a column that another passes through, once each has taken its image for itself, are one cylinder reached by
/// two frames that differ along its axis. The normal of a plane is that of its frame, so two planes that are one have
/// one side where their normals agree and the facings are equal, or where neither holds; the normal of a cylinder, a
/// sphere and a torus points away from the axis or the centre whatever the frame, so two of them that are one have
/// one side where the facings are equal. Surfaces whose definitions do not decide it are one only where they are
/// equal.
///
/// # Preconditions
/// The extent `extent` gives is not negative.
///
/// # Cost
/// O(1); `extent` is asked at most once, where the surfaces differ and a direction decides.
fn have_one_side(a: (&Surface, Facing), b: (&Surface, Facing), extent: impl FnOnce() -> f64) -> bool {
    if a.0 == b.0 {
        return a.1 == b.1;
    }
    if with_side(a.0).is_none() || with_side(b.0).is_none() {
        return false;
    }
    match a.0.coincidence(b.0, LINEAR_RESOLUTION, extent) {
        Coincidence::Same => {}
        Coincidence::Apart | Coincidence::Undecided => return false,
    }
    let normals_agree = match (a.0, b.0) {
        (Surface::Plane(first), Surface::Plane(second)) => {
            // Two planes that are one have their normals along one line: with each other or against.
            match first
                .frame()
                .z()
                .side_within(second.frame().z(), 1.0, ANGULAR_RESOLUTION)
            {
                Comparison::Greater => true,
                Comparison::Less => false,
                Comparison::Within => return false,
            }
        }
        _ => true,
    };
    normals_agree == (a.1 == b.1)
}

/// Whether every face of `faces`, the faces of a piece, has a side and lies in the side of every other face of `faces`
/// at a point where it bounds the piece, within the linear resolution: what holds where the faces bound the
/// intersection of their sides, each on its boundary. It needs no boolean and rules most readings out before them: a
/// face outside the side of another (the top of the foot of an L in front of the plane of its leg, a face of a block
/// outside the cylinder of a round on it). Faces on one surface facing one side have one side ([`have_one_side`])
/// and are not asked against each other.
///
/// A face of the piece alone bounds it everywhere and is asked at its inner point. A face of `shared`, which another
/// piece has as well (the bottom two rings stand on), bounds this piece only where this piece reaches it; its inner
/// point may lie under the other piece. It is asked in the middle of an edge it has with a face of the piece alone
/// ([`bounding_point`]), a point of the piece, and is not asked where it has no such edge: no point of it is known to
/// bound the piece, and the booleans decide.
///
/// # Preconditions
/// `shared` are faces of `faces`.
///
/// # Cost
/// A point per face and a signed distance per pair of faces; per shared face its lanes.
fn lies_in_its_sides(world: &World, faces: &[FaceId], shared: &[FaceId]) -> bool {
    // The extent of the piece, over which directions count, found once and only where a direction decides.
    let found = OnceCell::new();
    let extent = || *found.get_or_init(|| extent_of(world, faces));
    let mut sides: Vec<(Implicit<'_>, Facing, &Surface)> = Vec::with_capacity(faces.len());
    for &face in faces {
        let face = world.face(face);
        let Some(implicit) = side_of_face(face) else {
            return false;
        };
        sides.push((implicit, face.facing(), face.surface()));
    }
    faces.iter().zip(&sides).all(|(&face, (_, facing, surface))| {
        let Some(point) = bounding_point(world, face, faces, shared) else {
            return true;
        };
        sides
            .iter()
            .filter(|(_, other, on)| !have_one_side((on, *other), (surface, *facing), extent))
            .all(
                |(implicit, other, _)| match classify(beyond_side(implicit, *other, point), LINEAR_RESOLUTION) {
                    Comparison::Less | Comparison::Within => true,
                    Comparison::Greater => false,
                },
            )
    })
}

/// Whether the sides `sides`, each the surface and the facing of a face, leave a direction open: one along which
/// what they hold in common ends nowhere, within the linear resolution over the extent `size`. Such sides bound no
/// solid, which is told here without a boolean. A ball and the solid of a torus end every direction; the inside of a
/// cylinder ends every direction but the two along its axis; a half-space ends the directions that leave it; the
/// outside of a cylinder, a sphere or a torus ends none. So a direction is open where no side is a ball or the solid
/// of a torus, and
///
/// - the insides of cylinders have one axis, and along it or against it no half-space ends, or
/// - no side is the inside of a cylinder, and the half-spaces leave a direction open ([`Vec3::open_direction`]).
///
/// False is no promise that the sides bound a solid within the cube: what ends beyond the cube is unbounded within
/// it, and nothing may be left at all; the booleans tell.
///
/// # Preconditions
/// `size` ≥ 0.
///
/// # Cost
/// O(n³) dot products for n planes, one vector per plane and per cylinder.
fn leave_a_direction_open(sides: &[(Surface, Facing, Name)], size: f64) -> bool {
    let mut outward: Vec<Vec3> = Vec::new();
    let mut axes: Vec<Vec3> = Vec::new();
    for (surface, facing, _) in sides {
        match (surface, facing) {
            (Surface::Sphere(_) | Surface::Torus(_), Facing::Outward) => return false,
            (Surface::Plane(plane), Facing::Outward) => outward.push(plane.frame().z()),
            (Surface::Plane(plane), Facing::Inward) => outward.push(-plane.frame().z()),
            (Surface::Cylinder(cylinder), Facing::Outward) => axes.push(cylinder.frame().z()),
            _ => {}
        }
    }
    let Some((&axis, rest)) = axes.split_first() else {
        return Vec3::open_direction(&outward, size, LINEAR_RESOLUTION).is_some();
    };
    if !rest
        .iter()
        .all(|other| axis.is_parallel_within(*other, size, LINEAR_RESOLUTION))
    {
        return false;
    }
    [axis, -axis].into_iter().any(|direction| {
        outward
            .iter()
            .all(|normal| match normal.side_within(direction, size, LINEAR_RESOLUTION) {
                Comparison::Less | Comparison::Within => true,
                Comparison::Greater => false,
            })
    })
}

/// How far the point `point` lies beyond the side of a face with the signed distance `implicit` of its surface and the
/// facing `facing`: positive in front of the face, negative in its side. The material lies on the side away from the
/// normal of the face: below the surface where the face faces as the surface does.
fn beyond_side(implicit: &Implicit<'_>, facing: Facing, point: Vec3) -> f64 {
    let (distance, _) = implicit.signed_distance(point);
    if facing == Facing::Outward { distance } else { -distance }
}

/// How the vertex `vertex` lies to the side of the face `face` ([`side_of_face`]), within the tolerance of the
/// vertex: `Less` in the side, `Within` on its surface, `Greater` beyond it. None for a face without a side.
fn against_side(face: FaceRef<'_>, vertex: VertexRef<'_>) -> Option<Comparison> {
    let implicit = side_of_face(face)?;
    Some(classify(
        beyond_side(&implicit, face.facing(), vertex.point()),
        vertex.tolerance(),
    ))
}

/// The pieces of the solid `body` ([`pieces`]), each as a set of its faces.
///
/// # Cost
/// That of [`pieces`] and one set per piece.
fn piece_sets(world: &World, body: BodyId) -> Vec<BTreeSet<FaceId>> {
    pieces(world, body)
        .into_iter()
        .map(|piece| piece.into_iter().collect())
        .collect()
}

/// Two faces of the solid `body` between which `skin`, a skin of it, is no longer the union of the images of the pieces
/// of the solid ([`pieces`]), both of `body`; none where the skin may be that union. A solid read by its pieces is the
/// union of them, and its image the union of their images. The skin keeps the topology the solid shows and cannot
/// know what one piece hides of another; asked without building the pieces, it is not their union where
///
/// - a vertex of a cut lies beyond the side of a face of its piece ([`outgrown`]): the skin has uncovered a corner of
///   a piece that the solid hid, with the faces the solid showed;
/// - two faces that share no piece meet along a convex edge ([`met_convexly`]): the skin has cut one piece by a face
///   of another, where a union has them meet along concave edges;
/// - a corner of a piece on a face that moved lay inside another piece and lies outside every other piece
///   ([`uncovered_corner`]): the corner has come out of the piece that hid it, where the skin has no face to cut.
///
/// All hold in the solid given, by how its pieces are read: its faces hang together across the edges that are not
/// concave.
///
/// # Preconditions
/// `skin` is a skin of `body`, and `world` holds both.
///
/// # Cost
/// The reading of the solid along its concave edges ([`pieces`]: the convexity of every edge at one place); then that
/// of [`outgrown`], of [`met_convexly`] and of [`uncovered_corner`].
pub(crate) fn not_the_union(world: &World, body: BodyId, skin: &Skin) -> Option<(FaceId, FaceId)> {
    let pieces = piece_sets(world, body);
    outgrown(world, body, skin, &pieces)
        .or_else(|| met_convexly(world, skin, &pieces))
        .or_else(|| uncovered_corner(world, skin, &pieces))
}

/// The sides of the faces of a piece, each with the facing of its face, in the order of the faces.
type Sides<'w> = Vec<(Implicit<'w>, Facing)>;

/// The sides of `faces` ([`side_of_face`]); none where one of them has none.
fn sides_of<'w>(faces: &[FaceRef<'w>]) -> Option<Sides<'w>> {
    faces
        .iter()
        .map(|&face| side_of_face(face).map(|side| (side, face.facing())))
        .collect()
}

/// Where `point` lies to the piece with the sides `sides`, within `tol`: `Less` in every side, `Greater` beyond one,
/// `Within` otherwise, on the boundary of the piece.
fn against_sides(sides: &Sides<'_>, point: Vec3, tol: f64) -> Comparison {
    let mut on_the_boundary = false;
    for (side, facing) in sides {
        match classify(beyond_side(side, *facing, point), tol) {
            Comparison::Less => {}
            Comparison::Within => on_the_boundary = true,
            Comparison::Greater => return Comparison::Greater,
        }
    }
    if on_the_boundary {
        Comparison::Within
    } else {
        Comparison::Less
    }
}

/// Whether a plane or cylinder can carry an unchanged generator along `axis` over `reach`.
fn axial_wall(surface: &Surface, axis: Vec3, reach: f64) -> bool {
    match surface {
        Surface::Plane(wall) => axis.is_perpendicular_within(wall.frame().z(), reach, LINEAR_RESOLUTION),
        Surface::Cylinder(wall) => axis.is_parallel_within(wall.frame().z(), reach, LINEAR_RESOLUTION),
        _ => false,
    }
}

/// Outward direction common to the straight walls of an end. A cylinder fixes it directly.
/// For planes take the wall of least ID and the most transverse remaining wall. This only
/// proposes a direction. Every wall must still admit it over the full length of the sweep.
fn wall_direction(face: FaceRef<'_>, normal: Vec3, size: f64) -> Option<Vec3> {
    let walls = || face.lanes().filter_map(|lane| lane.partner().map(|other| other.face()));
    let cylinder = walls()
        .filter_map(|wall| match wall.surface() {
            Surface::Cylinder(c) => Some((wall.id(), c.frame().z())),
            _ => None,
        })
        .min_by_key(|&(id, _)| id);
    let direction = if let Some((_, axis)) = cylinder {
        axis
    } else {
        let first = plane_of(walls().min_by_key(|wall| wall.id())?)?.frame().z();
        let other = walls()
            .filter_map(|wall| {
                let beside = plane_of(wall)?.frame().z();
                Some((first.cross(beside), wall.id(), beside))
            })
            .max_by_key(|&(cross, id, _)| (pm_numerics::total_order_key(cross.length()), std::cmp::Reverse(id)))?;
        if first.is_parallel_within(other.2, size, LINEAR_RESOLUTION) {
            return None;
        }
        other.0.normalized()?
    };
    match direction.side_within(normal, size, LINEAR_RESOLUTION) {
        Comparison::Greater => Some(direction),
        Comparison::Less => Some(-direction),
        Comparison::Within => None,
    }
}

/// Grow a planar end along straight walls, trimming the swept material against the rest of the
/// solid. Surviving strips carry the names of the walls they continue.
///
/// # Preconditions
/// The Face belongs to a named solid in a temporary World. The image describes the only moved Face.
///
/// # Errors
/// None unless the end moves outwards parallel to itself, the adjacent walls can continue
/// unchanged and the union gives one solid without crossing Faces. Consumes the temporary
/// World’s input solid on a successful Boolean.
///
/// # Cost
/// One pass over the Lanes, a prism, a union, a merge along affected Edges and a crossing check.
pub(crate) fn grow_end(world: &mut World, end: FaceId, image: &FaceImage) -> Option<BodyId> {
    let face = world.face(end);
    if !face.has_simple_boundary() || image.is_on_steps() {
        return None;
    }
    let body = face.body().id();
    let normal = plane_of(face)?.frame().z() * face.facing().normal_sign();
    let (Surface::Plane(target), facing) = image.surface_of(face)? else {
        return None;
    };
    let front = target.frame().z() * facing.normal_sign();
    let size = face.space_box().diagonal();
    if !normal.is_same_direction_within(front, size, LINEAR_RESOLUTION) {
        return None;
    }
    let axis = wall_direction(face, normal, size)?;
    let uv = face.inner_point();
    let distance = target.distance_along(face.surface().eval(uv.x, uv.y), axis);
    match classify(distance, LINEAR_RESOLUTION) {
        Comparison::Greater => {}
        Comparison::Less | Comparison::Within => return None,
    }
    let cap = face.name().clone();
    let mut walls = Vec::new();
    for lane in face.lanes() {
        let wall = lane.partner()?.face();
        if !axial_wall(wall.surface(), axis, distance + size) {
            return None;
        }
        walls.push(wall.name().clone());
    }
    let prism = crate::sweep::face_prism(world, end, axis * distance, &cap, &walls)?;
    let union = world.boolean(body, &[prism], BoolOp::Unite).ok()?;
    let [one] = union.bodies[..] else {
        return None;
    };
    world.merge_faces_along(&union.edges);
    world.body(one).crossing_faces().is_none().then_some(one)
}

/// The walls joining a single planar cap to the other end of the solid. Both rims
/// must be convex where they meet the walls, so the caps bound the material from outside.
fn walls_at(cap: FaceRef<'_>) -> Option<BTreeSet<FaceId>> {
    if cap.loops().count() != 1 || !cap.has_simple_boundary() {
        return None;
    }
    cap.lanes()
        .map(|lane| {
            let edge = lane.edge();
            if !matches!(edge.convexity((edge.t0() + edge.t1()) / 2.0), Convexity::Convex(_)) {
                return None;
            }
            Some(lane.partner()?.face().id())
        })
        .collect()
}

/// The image of a Body between two planar ends when the inward movement of one end
/// makes its rim cross the other on `wall`. Form the walls between the original planes
/// and trim them by the moved plane. The cut may leave several Faces of one wall.
///
/// # Preconditions
/// The images cover the solid, `wall` belongs to it and `name` names its cells.
///
/// # Errors
/// Returns None unless the same walls join both ends and the construction succeeds.
/// The walls either keep their places or move by the same inward offset as the end.
///
/// # Cost
/// One pass over the images, two sets of the walls, a copy or a skin of the Body and
/// a Boolean intersection with the half space of the new end.
pub(crate) fn clipped_end(
    world: &mut World,
    body: BodyId,
    wall: FaceId,
    images: &BTreeMap<FaceId, FaceImage>,
    name: &dyn Fn(SkinCell<'_>) -> Name,
) -> Option<Vec<BodyId>> {
    let stationary = images.get(&wall)?.is_identity();
    let mut distinct = images.iter().filter(|(_, image)| image.is_identity() != stationary);
    let (&one, _) = distinct.next()?;
    if distinct.next().is_some() {
        return None;
    }
    let walls = walls_at(world.face(one))?;
    if !walls.contains(&wall) || walls.len() + 2 != images.len() {
        return None;
    }
    let other = *images.keys().find(|&&id| id != one && !walls.contains(&id))?;
    if walls_at(world.face(other))? != walls {
        return None;
    }
    let (end, open) = if stationary { (one, other) } else { (other, one) };
    let image = &images[&end];
    if image.is_on_steps()
        || (!stationary && (image.base().is_some() || walls.iter().any(|id| !images[id].is_same_as(image))))
    {
        return None;
    }

    let cap = world.face(end);
    let base = plane_of(cap)?;
    let normal = base.frame().z() * cap.facing().normal_sign();
    let rim = world.face(open);
    let axis = plane_of(rim)?.frame().z() * rim.facing().normal_sign();
    let (surface, facing) = image.surface_of(cap)?;
    let Surface::Plane(plane) = &surface else { return None };
    let front = plane.frame().z() * facing.normal_sign();
    let bounds = faces_space_box(world.body(body).faces());
    let size = bounds.diagonal();
    let displacement = (plane.frame().origin() - base.frame().origin()).dot(normal);
    if normal.side_within(axis, size, LINEAR_RESOLUTION) != Comparison::Less
        || !normal.is_same_direction_within(front, size, LINEAR_RESOLUTION)
        || classify(displacement, LINEAR_RESOLUTION) != Comparison::Less
    {
        return None;
    }
    let cap_name = name(SkinCell::Face(end, cap.name()));
    let rest = name(SkinCell::Body);
    let raw = if stationary {
        let copy = world.copy_body_mapped(body);
        crate::solid_offset::name_copy(world, &copy, name);
        copy.body
    } else {
        let walls_only = |id| {
            if id == end {
                FaceImage::identity()
            } else {
                images[&id].clone()
            }
        };
        crate::skin::solid_skin(world, body, walls_only, name).ok()??.body
    };
    let cube = Cube::about(faces_space_box(world.body(raw).faces()));
    cut_at_end(world, raw, &surface, facing, cube, &cap_name, &rest)
}

/// The image of a straight prism when just one end is tilted. The walls run along the old normal between
/// two parallel caps. Continue them past the entire new plane and intersect with the material side of that
/// plane, so the caps can meet across a nonconvex section or across a hole.
///
/// # Preconditions
/// The images cover the solid. Their names distinguish the Body from each Face.
///
/// # Errors
/// Returns None unless the solid has this form, the new cap still bounds it in the axial direction and
/// both the extension and the cut succeed. The given solid stays in the World in either case.
///
/// # Cost
/// One pass over the Faces, a parallel offset of one Face and a Boolean intersection with a plane.
pub(crate) fn tilted_end(
    world: &mut World,
    body: BodyId,
    images: &BTreeMap<FaceId, FaceImage>,
    name: &dyn Fn(SkinCell<'_>) -> Name,
) -> Option<Vec<BodyId>> {
    let mut changed = images.iter().filter(|(_, image)| !image.is_identity());
    let (&end, image) = changed.next()?;
    if changed.next().is_some() || image.is_on_steps() {
        return None;
    }
    let cap = world.face(end);
    let axis = plane_of(cap)?.frame().z() * cap.facing().normal_sign();
    let (surface, facing) = image.surface_of(cap)?;
    let Surface::Plane(plane) = &surface else { return None };
    let front = plane.frame().z() * facing.normal_sign();
    let bounds = faces_space_box(world.body(body).faces());
    let size = bounds.diagonal();
    match axis.side_within(front, size, LINEAR_RESOLUTION) {
        Comparison::Greater => {}
        Comparison::Less | Comparison::Within => return None,
    }
    if axis.is_parallel_within(front, size, LINEAR_RESOLUTION) {
        return None;
    }
    // Move the old cap by the greatest axial reach from the box to the plane plus a box diagonal.
    // The excess keeps the temporary cap wholly beyond the cut even at a corner of the box.
    let reach = (plane.frame().origin().dot(front) - bounds.extent_along(front).0) / front.dot(axis);
    let distance = reach + size;
    match classify(distance, LINEAR_RESOLUTION) {
        Comparison::Less | Comparison::Within => return None,
        Comparison::Greater => {}
    }
    let shift = axis * distance;
    let cube = Cube::about(bounds.union(&Box3::new(bounds.min + shift, bounds.max + shift)))?;
    let extent = size + distance;
    let mut opposite = false;
    for face in world.body(body).faces().filter(|f| f.id() != end) {
        if axial_wall(face.surface(), axis, extent) {
            continue;
        }
        let outward = plane_of(face)?.frame().z() * face.facing().normal_sign();
        if opposite || !axis.is_same_direction_within(-outward, extent, LINEAR_RESOLUTION) {
            return None;
        }
        opposite = true;
    }
    if !opposite {
        return None;
    }
    let cap_name = name(SkinCell::Face(end, cap.name()));
    let rest = name(SkinCell::Body);
    let extend = |id| {
        if id == end {
            FaceImage::offset(distance)
        } else {
            FaceImage::identity()
        }
    };
    let extended = crate::skin::solid_skin(world, body, extend, name).ok()??.body;
    cut_at_end(world, extended, &surface, facing, Some(cube), &cap_name, &rest)
}

/// Keep the material behind the end plane. The temporary Body is consumed even if the cut fails.
fn cut_at_end(
    world: &mut World,
    extended: BodyId,
    surface: &Surface,
    facing: Facing,
    cube: Option<Cube>,
    cap_name: &Name,
    rest: &Name,
) -> Option<Vec<BodyId>> {
    let Some(Side::Behind(sheet)) = cube.and_then(|cube| side_of(world, surface, facing, cube, cap_name, rest, rest))
    else {
        world.remove_body(extended);
        return None;
    };
    match boolean(world, extended, &[sheet], BoolOp::Intersect) {
        Ok(done) => Some(done.bodies),
        Err(_) => {
            remove_all(world, &[extended, sheet]);
            None
        }
    }
}

/// Adds the bounded component of free space between the given sides containing the interior Point
/// `seed`. Discard any component open at the enclosing cube.
///
/// # Preconditions
/// The solid and every temporary Body are in a disposable World. The caller takes out only the
/// returned Body. The planes include a base on the solid, so a valid union has one solid.
///
/// # Errors
/// None if any Boolean fails, the Point identifies no unique bounded component, or the result
/// has more than one Body or has crossing Faces.
///
/// # Cost
/// One intersection of sides, a subtraction, a classification per component, a union and a local
/// merge. Temporary storage for the solids of all the components and the Boolean operations.
pub(crate) fn fill_at(
    world: &mut World,
    body: BodyId,
    sides: &[(Surface, Facing, Name)],
    seed: Vec3,
) -> Option<BodyId> {
    let cube = Cube::about(faces_space_box(world.body(body).faces()))?;
    let rest = world.body(body).name().clone();
    let slab = intersection(world, sides, cube, &rest, &rest)?;
    let [slab] = slab[..] else { return None };
    let copy = world.copy_body(body);
    let spaces = boolean(world, slab, &[copy], BoolOp::Subtract).ok()?;
    let mut selected = None;
    for id in spaces.bodies {
        if is_unbounded(world, id, cube) {
            continue;
        }
        match world.body(id).classify(seed, None) {
            pm_face_algorithms::Containment3::Inside if selected.is_none() => selected = Some(id),
            pm_face_algorithms::Containment3::Outside => {}
            pm_face_algorithms::Containment3::Inside | pm_face_algorithms::Containment3::OnFace(..) => return None,
        }
    }
    let solid = boolean(world, body, &[selected?], BoolOp::Unite).ok()?;
    let [one] = solid.bodies[..] else { return None };
    world.merge_faces_along(&solid.edges);
    world.body(one).crossing_faces().is_none().then_some(one)
}

/// The plane of the face `face`; none where its surface is another.
fn plane_of<'w>(face: FaceRef<'w>) -> Option<&'w Plane> {
    match face.surface() {
        Surface::Plane(plane) => Some(plane),
        _ => None,
    }
}

/// The corner of a piece bounded by the planes `planes`, with the sides `sides` in the same order, where its faces
/// `three` meet: the point where the three planes meet ([`Plane::meeting_point`]) and the tolerance it is known
/// within, the linear resolution times the lever of the point. None where the planes meet in no point or the point
/// lies beyond the side of another face of the piece: the three faces have no corner of the piece.
fn corner_of(planes: &[&Plane], sides: &Sides<'_>, three: [usize; 3]) -> Option<(Vec3, f64)> {
    let [a, b, c] = three;
    let (point, lever) = planes[a].meeting_point(planes[b], planes[c])?;
    let tol = LINEAR_RESOLUTION * lever;
    let held = sides
        .iter()
        .enumerate()
        .filter(|(k, _)| !three.contains(k))
        .all(
            |(_, (side, facing))| match classify(beyond_side(side, *facing, point), tol) {
                Comparison::Less | Comparison::Within => true,
                Comparison::Greater => false,
            },
        );
    held.then_some((point, tol))
}

/// A face that moved in `skin`, a skin of a solid with the pieces `pieces`, and another face of its piece, where a
/// corner of that piece on the two lay inside another piece and lies outside every other piece after the images; none
/// where every corner the solid hid stays hidden. A corner of a piece is the point where three of its faces meet,
/// within the sides of all its other faces ([`corner_of`]). One that lies inside another piece is no vertex of the
/// solid, and stays inside a piece in the image: where a face of the corner moves it out of every other piece, the
/// solid has a vertex there that the skin has not, with new faces and edges around it (the corner of a block inside
/// another, pushed out through a face of the other that the block did not touch).
///
/// Asked of the corners on a face whose surface changed, of a piece whose faces are flat before and after. Inside is
/// within every side of another piece by more than the tolerance of the corner, outside is beyond one side of every
/// other piece by more than it; a corner on the boundary of a piece is neither. A corner that lay inside no piece is
/// not asked: the solid did not hide it (a piece need not be the intersection of the sides of its faces). Where a
/// corner is found, every piece is asked whether it lies in the sides of its own faces in the solid given
/// ([`lies_in_its_sides`]); where one does not, or a face of another piece has no side or no image, what the pieces
/// hold is not known by their sides, and no corner is named.
///
/// # Preconditions
/// `skin` is a skin of the solid whose pieces `pieces` are ([`piece_sets`]), and `world` holds both.
///
/// # Cost
/// Nothing where the solid is one piece or no face moved. Else per face that moved and pair of other faces of its
/// piece two points where three planes meet and a signed distance per face of the solid, without an evaluation of a
/// face; where a corner is found, a point per face and a signed distance per pair of faces of each piece.
fn uncovered_corner(world: &World, skin: &Skin, pieces: &[BTreeSet<FaceId>]) -> Option<(FaceId, FaceId)> {
    if pieces.len() < 2 {
        return None;
    }
    let image_of: BTreeMap<FaceId, FaceId> = skin.faces.iter().copied().collect();
    let moved = |face: &FaceId| {
        image_of
            .get(face)
            .is_some_and(|&image| world.face(image).surface() != world.face(*face).surface())
    };
    if !pieces.iter().any(|piece| piece.iter().any(moved)) {
        return None;
    }
    // The faces of every piece before and after the images, and their sides; none after where a face has no image.
    let before: Vec<Vec<FaceRef<'_>>> = pieces
        .iter()
        .map(|piece| piece.iter().map(|&face| world.face(face)).collect())
        .collect();
    let after: Vec<Option<Vec<FaceRef<'_>>>> = pieces
        .iter()
        .map(|piece| {
            piece
                .iter()
                .map(|face| image_of.get(face).map(|&image| world.face(image)))
                .collect()
        })
        .collect();
    let sides_before: Vec<Option<Sides<'_>>> = before.iter().map(|faces| sides_of(faces)).collect();
    let sides_after: Vec<Option<Sides<'_>>> = after
        .iter()
        .map(|faces| faces.as_ref().and_then(|faces| sides_of(faces)))
        .collect();
    // Whether every piece lies in the sides of its own faces in the solid given.
    let read_by_their_sides = || {
        (0..pieces.len()).all(|k| {
            let faces: Vec<FaceId> = pieces[k].iter().copied().collect();
            let shared: Vec<FaceId> = faces
                .iter()
                .copied()
                .filter(|face| {
                    pieces
                        .iter()
                        .enumerate()
                        .any(|(j, other)| j != k && other.contains(face))
                })
                .collect();
            lies_in_its_sides(world, &faces, &shared)
        })
    };
    for k in (0..pieces.len()).filter(|&k| pieces[k].iter().any(moved)) {
        let (Some(own_before), Some(own_after), Some(faces_after)) = (&sides_before[k], &sides_after[k], &after[k])
        else {
            continue;
        };
        let planes_before: Option<Vec<&Plane>> = before[k].iter().map(|&face| plane_of(face)).collect();
        let planes_after: Option<Vec<&Plane>> = faces_after.iter().map(|&face| plane_of(face)).collect();
        let (Some(planes_before), Some(planes_after)) = (planes_before, planes_after) else {
            continue;
        };
        // The other pieces by their sides before and after; none where one of them has a face without a side.
        let others: Option<Vec<(&Sides<'_>, &Sides<'_>)>> = (0..pieces.len())
            .filter(|&j| j != k)
            .map(|j| Some((sides_before[j].as_ref()?, sides_after[j].as_ref()?)))
            .collect();
        let Some(others) = others else {
            continue;
        };
        let sources: Vec<FaceId> = pieces[k].iter().copied().collect();
        for m in (0..sources.len()).filter(|&m| moved(&sources[m])) {
            for g in (0..sources.len()).filter(|&g| g != m) {
                for h in (g + 1..sources.len()).filter(|&h| h != m) {
                    let Some((was, known_within)) = corner_of(&planes_before, own_before, [m, g, h]) else {
                        continue;
                    };
                    let was_hidden = others
                        .iter()
                        .any(|(other, _)| match against_sides(other, was, known_within) {
                            Comparison::Less => true,
                            Comparison::Within | Comparison::Greater => false,
                        });
                    if !was_hidden {
                        continue;
                    }
                    let Some((is, known_within)) = corner_of(&planes_after, own_after, [m, g, h]) else {
                        continue;
                    };
                    let is_shown = others
                        .iter()
                        .all(|(_, other)| match against_sides(other, is, known_within) {
                            Comparison::Greater => true,
                            Comparison::Less | Comparison::Within => false,
                        });
                    if is_shown {
                        return read_by_their_sides().then_some((sources[m], sources[g]));
                    }
                }
            }
        }
    }
    None
}

/// Two faces of a solid that share none of its pieces `pieces` and whose images in `skin`, a skin of the solid, meet
/// along a convex edge at a face that changed ([`Skin::changed`]); none where no such edge is convex. The pieces of a
/// solid are united: where a face of one meets a face of another across an edge, the solid fills more than half of the
/// space around the edge. Along a convex edge the skin has cut one piece by a face of the other (the bottom of a block
/// turned up into a column that lies flush in its side: the skin trims the column at the bottom, which bounds the
/// block alone). A smooth edge is none: two pieces that touch along a common tangent plane meet so in their union.
/// An edge at a step face is not asked: a step face is the image of no face.
///
/// # Cost
/// Per edge of a face that changed its convexity at one place; per convex one the pieces of its two faces.
fn met_convexly(world: &World, skin: &Skin, pieces: &[BTreeSet<FaceId>]) -> Option<(FaceId, FaceId)> {
    if pieces.len() < 2 {
        return None;
    }
    let source_of: BTreeMap<FaceId, FaceId> = skin.faces.iter().map(|&(old, new)| (new, old)).collect();
    let changed = |face: FaceId| skin.changed.binary_search(&face).is_ok();
    world.body(skin.body).edges().find_map(|edge| {
        let mut sources = edge.lanes().map(|lane| source_of.get(&lane.face().id()).copied());
        let (Some(Some(a)), Some(Some(b)), None) = (sources.next(), sources.next(), sources.next()) else {
            return None;
        };
        if a == b || !(changed(a) || changed(b)) {
            return None;
        }
        if pieces.iter().any(|piece| piece.contains(&a) && piece.contains(&b)) {
            return None;
        }
        match edge.convexity((edge.t0() + edge.t1()) / 2.0) {
            Convexity::Convex(_) => Some((a, b)),
            Convexity::Concave(_) | Convexity::Smooth => None,
        }
    })
}

/// A vertex on a concave edge of the solid `body` that `skin`, a skin of it, puts beyond the side of a face of one of
/// its pieces along its chain of concave edges, where the vertex lay within that side in the solid: a face of that
/// piece at the vertex and the face whose side it left, both of `body`. None where every such vertex stays.
///
/// Two pieces that run through each other meet along a chain of concave edges (edges that hang together at their
/// vertices), and the faces of each along the chain go on under the other piece until they close among themselves, at
/// edges and corners the solid does not show. The skin moves the edges of the chain over those faces and keeps the
/// topology the solid shows: a vertex it moves past such a hidden corner lies beyond the side of the face that ends
/// its piece there (the corner of a block inside another block, uncovered as a face of the other moves in). The
/// pieces are those of the reading by the sides ([`pieces`]); a face has the side of that reading
/// ([`side_of_face`]) and is not asked without one, a face that kept no region in the skin neither. A vertex and a
/// face are asked where the face or a face at the vertex changed in the skin ([`Skin::changed`]); no chain is looked
/// at where no face that changed has a concave edge.
///
/// # Preconditions
/// `skin` is a skin of `body`, and `world` holds both; `pieces` are the pieces of `body` ([`piece_sets`]).
///
/// # Cost
/// The convexity of every edge of the faces that changed, at one place; nothing more where none of them is concave.
/// Else that of every edge of the solid, and per vertex of a chain with a face that changed and per face along that
/// chain two signed distances.
fn outgrown(world: &World, body: BodyId, skin: &Skin, pieces: &[BTreeSet<FaceId>]) -> Option<(FaceId, FaceId)> {
    let changed = |face: FaceId| skin.changed.binary_search(&face).is_ok();
    let touched = skin
        .changed
        .iter()
        .any(|&face| world.face(face).lanes().any(|lane| is_concave(lane.edge())));
    if !touched {
        return None;
    }
    let concave: Vec<EdgeRef<'_>> = world.body(body).edges().filter(|&edge| is_concave(edge)).collect();
    // The chains: the concave edges that hang together at their vertices.
    let mut chains = DisjointSets::new(concave.len());
    let mut first_at: BTreeMap<VertexId, usize> = BTreeMap::new();
    for (k, edge) in concave.iter().enumerate() {
        for vertex in edge.vertices() {
            match first_at.get(&vertex.id()) {
                Some(&other) => chains.union(other, k),
                None => {
                    first_at.insert(vertex.id(), k);
                }
            }
        }
    }
    let image_of: BTreeMap<FaceId, FaceId> = skin.faces.iter().copied().collect();
    let source_of: BTreeMap<FaceId, FaceId> = skin.faces.iter().map(|&(old, new)| (new, old)).collect();
    let mut images_of: BTreeMap<VertexId, Vec<VertexId>> = BTreeMap::new();
    for &(old, new) in &skin.vertices {
        images_of.entry(old).or_default().push(new);
    }
    let one_piece = |a: FaceId, b: FaceId| pieces.iter().any(|piece| piece.contains(&a) && piece.contains(&b));
    for chain in chains.groups() {
        let along: BTreeSet<FaceId> = chain
            .iter()
            .flat_map(|&k| concave[k].faces())
            .map(|face| face.id())
            .collect();
        if !along.iter().any(|&face| changed(face)) {
            continue;
        }
        let vertices: BTreeSet<VertexId> = chain
            .iter()
            .flat_map(|&k| concave[k].vertices())
            .map(|vertex| vertex.id())
            .collect();
        for &vertex in &vertices {
            let vertex = world.vertex(vertex);
            let at: Vec<FaceId> = vertex.faces().map(|face| face.id()).collect();
            let moved = at.iter().any(|&face| changed(face));
            for &face in along.iter().filter(|face| !at.contains(face)) {
                if !moved && !changed(face) {
                    continue;
                }
                // A face at the vertex of a piece of the face: the vertex is a point of that piece.
                let Some(&beside) = at.iter().find(|&&beside| one_piece(beside, face)) else {
                    continue;
                };
                // Only a vertex that lay within the side of the face in the solid is held to it.
                match against_side(world.face(face), vertex) {
                    Some(Comparison::Less | Comparison::Within) => {}
                    Some(Comparison::Greater) | None => continue,
                }
                let Some(&image) = image_of.get(&face) else {
                    continue;
                };
                // An image of the vertex is a point of that piece while it lies on the image of a face of it: where
                // every such face at the vertex kept no region, the image lies on other pieces alone.
                let left = images_of.get(&vertex.id()).is_some_and(|images| {
                    images.iter().any(|&point| {
                        let point = world.vertex(point);
                        let of_the_piece = point
                            .faces()
                            .filter_map(|on| source_of.get(&on.id()))
                            .any(|&source| one_piece(source, face));
                        of_the_piece
                            && match against_side(world.face(image), point) {
                                Some(Comparison::Greater) => true,
                                Some(Comparison::Less | Comparison::Within) | None => false,
                            }
                    })
                });
                if left
                    && pieces
                        .iter()
                        .filter(|piece| piece.contains(&beside) && piece.contains(&face))
                        .all(|piece| keeps_its_sides(world, piece, &image_of))
                {
                    return Some((beside, face));
                }
            }
        }
    }
    None
}

/// Whether the faces of the piece `piece` that have one side in the solid ([`have_one_side`]) have one side under
/// `image_of` as well, which gives per face of the solid its image in a skin of it; a face without an image, which
/// kept no region, is not asked ([`sides_keep_one_image`]).
///
/// # Cost
/// Per pair of faces of the piece a comparison of their surfaces, and of those of their images where they have one
/// side.
fn keeps_its_sides(world: &World, piece: &BTreeSet<FaceId>, image_of: &BTreeMap<FaceId, FaceId>) -> bool {
    let faces: Vec<FaceId> = piece.iter().copied().collect();
    // The extent of the piece, over which directions count, found once and only where a direction decides.
    let found = OnceCell::new();
    let extent = || *found.get_or_init(|| extent_of(world, &faces));
    let side_of = |face: FaceId| {
        let face = world.face(face);
        (face.surface(), face.facing())
    };
    let before: Vec<(&Surface, Facing)> = faces.iter().map(|&face| side_of(face)).collect();
    let after: Vec<SideAfter<'_>> = faces
        .iter()
        .map(|face| match image_of.get(face) {
            Some(&image) => {
                let (surface, facing) = side_of(image);
                SideAfter::On(surface, facing)
            }
            None => SideAfter::NotAsked,
        })
        .collect();
    sides_keep_one_image(&before, &after, extent)
}

/// Whether the faces of a piece with the sides `before` that have one side have one image in `images_of`, the sides
/// of their images in the same order ([`sides_keep_one_image`]); `size` is the extent over which directions count.
fn one_image_each(before: &[(Surface, Facing, Name)], images_of: &[ImageSide], size: f64) -> bool {
    let was: Vec<(&Surface, Facing)> = before.iter().map(|(surface, facing, _)| (surface, *facing)).collect();
    let is: Vec<SideAfter<'_>> = images_of.iter().map(ImageSide::after).collect();
    sides_keep_one_image(&was, &is, || size)
}

/// The image of the side of a face, as [`sides_keep_one_image`] compares it.
#[derive(Clone, Copy)]
enum SideAfter<'a> {
    /// The face has no image to ask: it kept no region in a skin.
    NotAsked,
    /// The distance has used the surface of the face up ([`FaceImage::inverts`]).
    UsedUp,
    /// The side of this surface, faced so.
    On(&'a Surface, Facing),
}

/// Whether the faces of a piece that have one side ([`have_one_side`]) have one side under their images as well:
/// `before` holds per face its surface and how it faces it, `after` its image ([`SideAfter`]); `extent` gives the
/// extent over which directions count. Two faces of a piece on one surface facing one side are one side of it, the
/// parts other pieces leave of it, and a piece is read by its sides only while each side has one image: both on one
/// surface facing one side, or both used up. Where one of two such faces moves alone (one of the two parts of a top
/// that a bar crosses, raised), the piece has two sides where it had one: it is no longer what its sides say, and
/// they tell nothing of where it ends. A face that is not asked agrees with every other.
///
/// # Preconditions
/// `before` and `after` hold the same faces in the same order.
///
/// # Cost
/// Per pair of faces a comparison of their surfaces, and of those of their images where they have one side.
fn sides_keep_one_image(before: &[(&Surface, Facing)], after: &[SideAfter<'_>], extent: impl Fn() -> f64) -> bool {
    (0..before.len()).all(|a| {
        (a + 1..before.len()).all(|b| {
            let one_image = match (after[a], after[b]) {
                (SideAfter::NotAsked, _) | (_, SideAfter::NotAsked) => return true,
                (SideAfter::UsedUp, SideAfter::UsedUp) => true,
                (SideAfter::On(first, facing), SideAfter::On(second, other)) => {
                    have_one_side((first, facing), (second, other), &extent)
                }
                (SideAfter::UsedUp, SideAfter::On(..)) | (SideAfter::On(..), SideAfter::UsedUp) => false,
            };
            one_image || !have_one_side(before[a], before[b], &extent)
        })
    })
}

/// A point at which the face `face` of the piece of the faces `faces` bounds that piece: its inner point where the
/// piece has it alone; where another piece has it as well (it is one of `shared`), the middle of the first edge it has
/// with a face of the piece alone, which lies on that face and so in the piece. None for a shared face without such an
/// edge.
///
/// # Cost
/// O(1) for a face of the piece alone; the lanes of a shared face.
fn bounding_point(world: &World, face: FaceId, faces: &[FaceId], shared: &[FaceId]) -> Option<Vec3> {
    let alone = |id: FaceId| faces.contains(&id) && !shared.contains(&id);
    let face = world.face(face);
    if alone(face.id()) {
        return Some(face.point(face.inner_point()));
    }
    face.lanes()
        .find(|lane| lane.partner().is_some_and(|across| alone(across.face().id())))
        .map(|lane| lane.edge().middle())
}

/// Whether every point within `reach` of `centre` lies in the model space.
fn in_model_space(centre: Vec3, reach: f64) -> bool {
    match compare_with_tolerance(centre.length() + reach, MODEL_EXTENT, LINEAR_RESOLUTION) {
        Comparison::Less => true,
        Comparison::Within | Comparison::Greater => false,
    }
}

/// The loop through `corners`, counterclockwise about the normal of their plane, its edges named `name`.
fn square(corners: &[Vec3; 4], name: &Name) -> ProfileLoop {
    let segments = (0..4)
        .map(|k| {
            let (a, b) = (corners[k], corners[(k + 1) % 4]);
            let length = (b - a).length();
            ProfileSegment {
                curve: Curve::Line(Line::new(a, (b - a) * (1.0 / length))),
                t0: 0.0,
                t1: length,
                direction: Direction::Along,
                name: name.clone(),
            }
        })
        .collect();
    ProfileLoop {
        segments,
        corners: corners.to_vec(),
    }
}

/// The solid of the profile `profile` in the plane of `frame` extruded by `by`: its sides named `side`, its two caps
/// `cap`, the body `body`. None where the profile or the extrusion fails.
fn extruded(
    world: &mut World,
    frame: Frame,
    profile: ProfileLoop,
    by: Vec3,
    side: &Name,
    cap: &Name,
    body: &Name,
) -> Option<BodyId> {
    let sheet = world
        .planar_sheet(Plane::new(frame), &[profile], cap.clone(), body.clone())
        .ok()?;
    let solid = world.extrude(sheet, by, body.clone(), |_, cell| match cell {
        SweepCell::Side(..) => Some(side.clone()),
        SweepCell::Cap(_, SweepEnd::Start | SweepEnd::End) => Some(cap.clone()),
        SweepCell::Rail(..) | SweepCell::EdgeCopy(..) | SweepCell::VertexCopy(..) => None,
    });
    world.remove_body(sheet);
    solid.ok()
}

/// The solid bounded by the one face on the closed surface `surface` (a sphere, a torus), without loops, facing
/// outward, named `name`, the body `body`.
fn closed_face(world: &mut World, surface: Surface, name: &Name, body: &Name) -> BodyId {
    let solid = world.add_body(BodyKind::Solid, body.clone());
    let shell = world.add_shell(solid);
    world.add_face(shell, surface, Facing::Outward, name.clone(), None, vec![]);
    solid
}

/// The intersection of the sides of the faces `sides` (per face its surface, its facing and the name its face of the
/// intersection gets) within `cube`: the solids it is, none of them where it is empty. The faces of the cube and the
/// ends of the columns are named `rest`, the bodies `body`. None where a side is not taken ([`side_of`]) or a boolean
/// fails; the world keeps nothing of the construction then.
///
/// # Cost
/// Per side a boolean of every solid so far with it.
fn intersection(
    world: &mut World,
    sides: &[(Surface, Facing, Name)],
    cube: Cube,
    rest: &Name,
    body: &Name,
) -> Option<Vec<BodyId>> {
    let mut solids = vec![cube.solid(world, rest, body)?];
    for (k, (surface, facing, name)) in sides.iter().enumerate() {
        // A side taken already is taken once: two faces on one surface facing one side have one side.
        if sides[..k]
            .iter()
            .any(|(s, f, _)| have_one_side((s, *f), (surface, *facing), || cube.diagonal()))
        {
            continue;
        }
        let Some(side) = side_of(world, surface, *facing, cube, name, rest, body) else {
            remove_all(world, &solids);
            return None;
        };
        let (tool, op) = match side {
            Side::Whole => continue,
            Side::Nothing => {
                remove_all(world, &solids);
                return Some(Vec::new());
            }
            Side::Behind(sheet) => (sheet, BoolOp::Intersect),
            Side::Solid { body: solid, inside } => (solid, if inside { BoolOp::Intersect } else { BoolOp::Subtract }),
        };
        let mut next = Vec::with_capacity(solids.len());
        for (k, &solid) in solids.iter().enumerate() {
            let tool = if k + 1 == solids.len() {
                tool
            } else {
                world.copy_body(tool)
            };
            match boolean(world, solid, &[tool], op) {
                Ok(done) => next.extend(done.bodies),
                Err(_) => {
                    remove_all(world, &solids[k..]);
                    remove_all(world, &next);
                    remove_all(world, &[tool]);
                    return None;
                }
            }
        }
        solids = next;
        if solids.is_empty() {
            return Some(Vec::new());
        }
    }
    Some(solids)
}

/// Whether the solid `body` is the intersection `sides_of` of the sides of its faces `sides` within `cube`: it lies in
/// the side of each of its faces (what lies outside each side leaves nothing of a copy of it), and the two have one
/// volume within the area of the solid times the linear resolution, the most two boundaries that agree within that
/// resolution enclose apart. A solid within a solid of its volume is that solid. False where a side is not taken, a
/// boolean fails or a measure does not converge: that the two are one is not known.
///
/// The boolean of the solid with the intersection itself, whose every face lies on a face of the other, is not asked:
/// each boolean here has one face of the solid on the boundary of its tool. Nor is the side of a face without loops,
/// which is the whole of its closed surface and bounds the solid of one shell alone.
///
/// # Preconditions
/// `sides` are those of the faces of `body` in the order of its faces; the solid has one shell.
///
/// # Cost
/// Per face a boolean of a copy of the solid with its side; the volumes of both and the area of the solid.
fn is_the_same(
    world: &mut World,
    body: BodyId,
    sides_of: BodyId,
    sides: &[(Surface, Facing, Name)],
    cube: Cube,
    rest: &Name,
    whole: &Name,
) -> bool {
    let faces: Vec<FaceId> = world.body(body).faces().map(|face| face.id()).collect();
    lies_in_the_sides(world, body, &faces, sides, cube, rest, whole) && has_the_volume_of(world, body, &[sides_of])
}

/// Whether the solid `body` lies in the side of each of its faces `faces`, whose sides are `sides` in that order,
/// within `cube`: what lies outside each side leaves nothing of a copy of the solid. A side taken already is asked
/// once ([`have_one_side`]); a face without loops is the whole of its closed surface and bounds the solid of one
/// shell alone, which lies in its side by its facing, and is not asked. False where a side is not taken or a boolean
/// fails. Each boolean has one face of the solid on the boundary of its tool.
///
/// # Cost
/// Per face a boolean of a copy of the solid with its side.
fn lies_in_the_sides(
    world: &mut World,
    body: BodyId,
    faces: &[FaceId],
    sides: &[(Surface, Facing, Name)],
    cube: Cube,
    rest: &Name,
    whole: &Name,
) -> bool {
    for (k, (surface, facing, name)) in sides.iter().enumerate() {
        let taken = sides[..k]
            .iter()
            .any(|(s, f, _)| have_one_side((s, *f), (surface, *facing), || cube.diagonal()));
        if taken || world.face(faces[k]).loops().next().is_none() {
            continue;
        }
        let Some(side) = side_of(world, surface, *facing, cube, name, rest, whole) else {
            return false;
        };
        // What lies outside the side: in front of the sheet of a plane, outside the solid of an inside, inside the
        // solid of an outside.
        let (tool, op) = match side {
            Side::Whole => continue,
            Side::Nothing => return false,
            Side::Behind(sheet) => (sheet, BoolOp::Subtract),
            Side::Solid { body: solid, inside } => (solid, if inside { BoolOp::Subtract } else { BoolOp::Intersect }),
        };
        let copy = world.copy_body(body);
        if crate::solid_offset::leaves_nothing(world, copy, &[tool], op) != Some(true) {
            return false;
        }
    }
    true
}

/// Whether the solids `others` together have the volume of the solid `body` within its area times the linear
/// resolution, the most two boundaries that agree within that resolution enclose apart. False where a measure does
/// not converge.
///
/// # Preconditions
/// `others` lie apart: their volumes add up.
///
/// # Cost
/// The area of the solid and the volume of each.
fn has_the_volume_of(world: &World, body: BodyId, others: &[BodyId]) -> bool {
    let solid = world.body(body);
    let Ok(area) = solid.area(AREA_ACCURACY) else {
        return false;
    };
    let tol = area * LINEAR_RESOLUTION;
    let Ok(own) = solid.mass_properties(tol) else {
        return false;
    };
    let mut theirs = 0.0;
    for &other in others {
        let Ok(measured) = world.body(other).mass_properties(tol) else {
            return false;
        };
        theirs += measured.volume;
    }
    // Each volume measured within the tolerance, and the two apart by at most it.
    match compare_with_tolerance(own.volume, theirs, tol + tol + tol) {
        Comparison::Within => true,
        Comparison::Less | Comparison::Greater => false,
    }
}

/// Whether a face of the solid `made`, built within `cube`, lies on a face of the cube
/// ([`Cube::holds_on_its_boundary`]): the solid is unbounded within it. Told by where the face lies, not by its name:
/// the faces of the cube carry the name of the solid, and so may a face of the model (the cap that closes a feature).
fn is_unbounded(world: &World, made: BodyId, cube: Cube) -> bool {
    world.body(made).faces().any(|face| cube.holds_on_its_boundary(face))
}

/// Removes those of `bodies` the world still has.
fn remove_all(world: &mut World, bodies: &[BodyId]) {
    for &made in bodies {
        if world.bodies().try_get(made).is_some() {
            world.remove_body(made);
        }
    }
}

/// The pieces the solid `body` is read in as a union of intersections of the sides of their faces
/// ([`image_as_union`]): the sets of its faces along its concave edges ([`crate::solid_offset::concave_sets`]), two
/// sets with faces on one surface facing one side joined (one surface has one side, [`have_one_side`]), each with
/// the shared faces that
/// border it (share an edge with a face of the set), every piece in the order of the faces of the body. One piece of
/// every face where the body has no concave edge or its sets join into one.
///
/// # Cost
/// The reading along the concave edges; per two sets a comparison of the surfaces of their faces; per shared face its
/// lanes.
fn pieces(world: &World, body: BodyId) -> Vec<Vec<FaceId>> {
    let faces: Vec<FaceId> = world.body(body).faces().map(|face| face.id()).collect();
    let Some((sets, shared)) = crate::solid_offset::concave_sets(world, body) else {
        return vec![faces];
    };
    // The extent of the solid, over which directions count, found once and only where a direction decides.
    let found = OnceCell::new();
    let extent = || *found.get_or_init(|| extent_of(world, &faces));
    let on_one_side = |a: FaceId, b: FaceId| {
        let (a, b) = (world.face(a), world.face(b));
        have_one_side((a.surface(), a.facing()), (b.surface(), b.facing()), extent)
    };
    let mut joined = DisjointSets::new(sets.len());
    for i in 0..sets.len() {
        for j in i + 1..sets.len() {
            if sets[i].iter().any(|&a| sets[j].iter().any(|&b| on_one_side(a, b))) {
                joined.union(i, j);
            }
        }
    }
    let groups = joined.groups();
    if groups.len() < 2 {
        return vec![faces];
    }
    groups
        .iter()
        .map(|members| {
            let mut own: BTreeSet<FaceId> = members.iter().flat_map(|&k| sets[k].iter().copied()).collect();
            let bordering: Vec<FaceId> = shared
                .iter()
                .copied()
                .filter(|&face| {
                    world
                        .face(face)
                        .lanes()
                        .any(|lane| lane.partner().is_some_and(|across| own.contains(&across.face().id())))
                })
                .collect();
            own.extend(bordering);
            faces.iter().copied().filter(|face| own.contains(face)).collect()
        })
        .collect()
}

/// Whether the solid `body` is the union of the intersections of the sides of the pieces `pieces` within `cube`:
/// every piece is bounded (no face of it lies on the cube) and lies in the solid (it less a copy of the solid leaves
/// nothing), and the union of the pieces has the volume of the solid ([`has_the_volume_of`]). A union within the solid
/// that has its volume is the solid. False where a side is not taken, a boolean fails or a measure does not
/// converge: that the two are one is not known. Every boolean has a piece and the solid that differ.
///
/// # Preconditions
/// Two pieces at least, each the sides of its faces.
///
/// # Cost
/// Per piece an intersection of its sides and a containment test ([`crate::solid_offset::contained_in`]). The union
/// of the pieces and the volumes and the area of the solid.
fn is_the_union(
    world: &mut World,
    body: BodyId,
    pieces: &[Vec<(Surface, Facing, Name)>],
    cube: Cube,
    rest: &Name,
    whole: &Name,
) -> bool {
    let mut made: Vec<BodyId> = Vec::new();
    for sides in pieces {
        let Some(solids) = intersection(world, sides, cube, rest, whole) else {
            remove_all(world, &made);
            return false;
        };
        made.extend(solids.iter().copied());
        let within = !solids.is_empty()
            && solids.iter().all(|&solid| {
                !is_unbounded(world, solid, cube) && crate::solid_offset::contained_in(world, solid, body)
            });
        if !within {
            remove_all(world, &made);
            return false;
        }
    }
    let Ok(union) = crate::solid_offset::combined(world, made[..1].to_vec(), made[1..].to_vec(), BoolOp::Unite) else {
        return false;
    };
    let same = has_the_volume_of(world, body, &union);
    remove_all(world, &union);
    same
}

/// A solid read as a union of pieces by the sides of its faces ([`UnionReading::of`]): what the booleans are asked
/// about, of the solid ([`UnionReading::holds`]), of its image ([`image_as_union`]) and of a skin of it
/// ([`skin_left_the_union`]).
///
/// Invariant: `faces` are the pieces of the solid ([`pieces`]); `before` holds, per piece and in the order of its
/// faces, the sides of its faces; `after` holds, per piece of whose image something is left ([`bounding`]) and in
/// their order, the sides of the images of its faces that bound it. Every piece lies in its own sides
/// ([`lies_in_its_sides`]), the sides of none leave a direction open ([`leave_a_direction_open`]), and the faces of
/// a piece that have one side have one image ([`sides_keep_one_image`]). `cube` holds the solid with room around it
/// ([`Cube::about`]). Established by [`UnionReading::of`].
struct UnionReading {
    cube: Cube,
    faces: Vec<Vec<FaceId>>,
    before: Vec<Vec<(Surface, Facing, Name)>>,
    after: Vec<Vec<(Surface, Facing, Name)>>,
    /// The name of the bodies of the construction and of its faces that are no sides.
    rest: Name,
}

impl UnionReading {
    /// The reading of the solid `body` under `images`, the faces of the construction named by `name` as the skin
    /// names them, without a boolean. None where the solid has none: a face has no side ([`side_of_face`]: its
    /// surface has none, or it is a blend) or no image surface in closed form ([`FaceImage::surface_of`]), a piece
    /// does not lie in its own sides, a face that several pieces have asked where it bounds each, the sides of a
    /// piece leave a direction open (a boss with parallel sides, whose start is no face), or two faces of a piece that
    /// have one side get two images ([`sides_keep_one_image`]: one of the two parts of a top that a bar crosses,
    /// moved alone). An image whose surface the distance uses up is none of these: its side holds nothing or the
    /// whole space ([`sides_of_images`]).
    ///
    /// # Cost
    /// The reading along the concave edges ([`pieces`]); a point per face and a signed distance per pair of faces of
    /// a piece; per face a copy of its surface and one offset of it.
    fn of(
        world: &World,
        body: BodyId,
        images: &BTreeMap<FaceId, FaceImage>,
        name: &dyn Fn(SkinCell<'_>) -> Name,
    ) -> Option<UnionReading> {
        let solid = world.body(body);
        let bounds = faces_space_box(solid.faces());
        let cube = Cube::about(bounds)?;
        let faces = pieces(world, body);
        let in_its_sides = faces.iter().enumerate().all(|(k, piece)| {
            // The faces of the piece that another piece has as well.
            let held_twice = |face: &FaceId| {
                faces
                    .iter()
                    .enumerate()
                    .any(|(other, of)| other != k && of.contains(face))
            };
            let shared: Vec<FaceId> = piece.iter().copied().filter(held_twice).collect();
            lies_in_its_sides(world, piece, &shared)
        });
        if !in_its_sides {
            return None;
        }
        let before: Vec<Vec<(Surface, Facing, Name)>> = faces
            .iter()
            .map(|piece| sides_of_faces(world, piece, false, name))
            .collect();
        let images_of: Vec<Vec<ImageSide>> = faces
            .iter()
            .map(|piece| sides_of_images(world, piece, images, false, name))
            .collect::<Option<_>>()?;
        // Sides that leave a direction open bound no solid, and the solid is bounded: no boolean is needed to tell.
        let size = cube.diagonal();
        if before.iter().any(|sides| leave_a_direction_open(sides, size)) {
            return None;
        }
        // A side in several parts has one image: with two, the piece is not what the sides of the images say.
        if !before
            .iter()
            .zip(&images_of)
            .all(|(was, is)| one_image_each(was, is, size))
        {
            return None;
        }
        // A piece of whose image nothing is left is no piece of the image.
        let after: Vec<Vec<(Surface, Facing, Name)>> = images_of.into_iter().filter_map(bounding).collect();
        Some(UnionReading {
            cube,
            faces,
            before,
            after,
            rest: name(SkinCell::Body),
        })
    }

    /// Reattach the names of separate faces on a side taken once by [`intersection`]. An interior point of
    /// each source face, carried by its image, identifies its piece only where the points and the output faces
    /// correspond one to one. A split, a merger or an ambiguous point leaves the names of the construction.
    ///
    /// # Preconditions
    /// `output` is the union built from this reading for `images`. The source faces still exist.
    ///
    /// # Cost
    /// A comparison per pair of sides of each piece. Only a repeated side with distinct names needs a scan of
    /// the output and a projection and a classification per pair of source and output faces on that side.
    fn restore_side_names(&self, world: &mut World, images: &BTreeMap<FaceId, FaceImage>, output: &[BodyId]) {
        let extent = || self.cube.diagonal();
        let mut changes = BTreeMap::new();
        for (faces, sides) in self.faces.iter().zip(&self.before) {
            for (i, (surface, facing, first)) in sides.iter().enumerate() {
                let same = |(s, f, _): &(Surface, Facing, Name)| have_one_side((surface, *facing), (s, *f), extent);
                if sides[..i].iter().any(same) || !sides[i + 1..].iter().any(|side| same(side) && side.2 != *first) {
                    continue;
                }
                let group: Vec<_> = faces.iter().zip(sides).filter(|(_, side)| same(side)).collect();
                let Some((after, facing)) = images[&faces[i]].surface_of(world.face(faces[i])) else {
                    continue;
                };
                let parts: Vec<_> = output
                    .iter()
                    .flat_map(|&body| world.body(body).faces())
                    .filter(|face| {
                        group.iter().any(|(_, side)| face.name() == &side.2)
                            && have_one_side((&after, facing), (face.surface(), face.facing()), extent)
                    })
                    .collect();
                if parts.len() != group.len() {
                    continue;
                }
                let mut names = BTreeMap::new();
                for (&id, (_, _, name)) in group {
                    let image = &images[&id];
                    let face = world.face(id);
                    let Some((surface, _)) = image.surface_of(face) else {
                        break;
                    };
                    let at = image.map().global(face.inner_point());
                    let point = surface.eval(at.x, at.y);
                    let mut owners = parts.iter().filter(|part| {
                        let (uv, _) = part.surface().project(point, part.uv_box());
                        point.coincides(part.point(uv), LINEAR_RESOLUTION) && part.classify(uv) == Containment::Inside
                    });
                    let Some(owner) = owners.next() else { break };
                    if owners.next().is_some() || names.insert(owner.id(), name).is_some() {
                        break;
                    }
                }
                if names.len() == parts.len() {
                    changes.extend(names);
                }
            }
        }
        for (id, name) in changes {
            world.face_mut(id).set_name(name.clone());
        }
    }

    /// Whether the sides of the images of a piece leave a direction open ([`leave_a_direction_open`]): the image of
    /// that piece is no bounded solid, which no boolean is needed to tell.
    fn opens(&self) -> bool {
        let size = self.cube.diagonal();
        self.after.iter().any(|sides| leave_a_direction_open(sides, size))
    }

    /// Whether the solid `body` is what the reading says: as one piece the intersection of the sides of its faces
    /// ([`is_the_same`]), as several their union ([`is_the_union`]).
    ///
    /// # Preconditions
    /// The reading is that of `body`.
    ///
    /// # Cost
    /// An intersection of the sides of the faces of each piece, a boolean per face; for one piece a boolean per face
    /// that compares the solid with its side, for several a boolean per piece and their union.
    fn holds(&self, world: &mut World, body: BodyId) -> bool {
        let (cube, rest) = (self.cube, &self.rest);
        match &self.before[..] {
            [one] => {
                let Some(sides) = intersection(world, one, cube, rest, rest) else {
                    return false;
                };
                let is_it = match sides[..] {
                    [sides_of] => is_the_same(world, body, sides_of, one, cube, rest, rest),
                    _ => false,
                };
                remove_all(world, &sides);
                is_it
            }
            several => is_the_union(world, body, several, cube, rest, rest),
        }
    }
}

/// The image of the solid `body` as the union of the intersections of the sides of the images of the faces of its
/// pieces, where the solid is such a union ([`UnionReading`]): per face of it its image in `images`, whose surface
/// has a closed form ([`FaceImage::surface_of`]). One piece is the solid as the intersection of the sides of its
/// faces; several are its pieces where it is their union ([`UnionReading::holds`]), and the images of the pieces are
/// united, with the faces the union leaves side by side on one surface merged. A piece one of whose sides the distance
/// uses up is gone, and a side used up to the whole space bounds its piece no more ([`sides_of_images`]). The faces
/// of the image are named by `name` as the skin names them; the bodies by it too. Empty where nothing is left. None
/// where the solid has no such reading or is not what it says, a boolean fails, or the image of a piece is unbounded
/// where the solid stays
/// ([`Extent::Bounded`]): its sides leave a direction open ([`UnionReading::opens`]), or a face of it lies on a face
/// of the cube. The image of a solid that is taken away ([`Extent::AsFarAsItsSides`]) may be unbounded: it is what
/// its sides hold within the cube, which holds the solid with room around it ([`Cube::about`]), so it takes away what
/// the whole would.
///
/// # Cost
/// Two intersections of the sides of the faces of each piece, each a boolean per face; for one piece a boolean per
/// face that compares the solid with its side, for several a boolean per piece and their union, and the union of the
/// images.
pub(crate) fn image_as_union(
    world: &mut World,
    body: BodyId,
    images: &BTreeMap<FaceId, FaceImage>,
    name: &dyn Fn(SkinCell<'_>) -> Name,
    extent: Extent,
) -> Option<Vec<BodyId>> {
    let reading = UnionReading::of(world, body, images, name)?;
    // The solid is bounded; its image has to be only where it stays.
    if (extent == Extent::Bounded && reading.opens()) || !reading.holds(world, body) {
        return None;
    }
    let (cube, rest) = (reading.cube, &reading.rest);
    // Where nothing is left of the image of any piece, nothing is left.
    let mut image = Vec::new();
    for sides in &reading.after {
        let Some(made) = intersection(world, sides, cube, rest, rest) else {
            remove_all(world, &image);
            return None;
        };
        image.extend(made);
    }
    if extent == Extent::Bounded && image.iter().any(|&made| is_unbounded(world, made, cube)) {
        remove_all(world, &image);
        return None;
    }
    if reading.after.len() >= 2 && image.len() >= 2 {
        image = crate::solid_offset::combined(world, image[..1].to_vec(), image[1..].to_vec(), BoolOp::Unite).ok()?;
    }
    reading.restore_side_names(world, images, &image);
    Some(image)
}

/// Two faces of the solid `body` between which the solid `skin`, a skin of it under `images`, is not the image of
/// the solid read as a union of pieces by the sides of its faces; none where the skin is that image, and where that
/// is not known.
///
/// A solid that is the union of pieces, each the intersection of the sides of its faces, has as its image the union
/// of the same pieces of the sides of the images ([`image_as_union`]). Each piece shows a part of its boundary and
/// hides the rest in other pieces, and a skin keeps what the solid shows: it is the image while every cell of every
/// piece keeps its state, shown or hidden. The union of the pieces tells that of all cells at once, so the skin is
/// asked what the solid is asked ([`is_the_union`]), with the sides of the images: every piece of them lies in the
/// skin, and their union has its volume. [`not_the_union`] asks the same of single cells without a boolean and is
/// asked first; this is the general case, which it is tested against.
///
/// Not known, and none: the solid is one piece, which hides nothing; it has no such reading ([`UnionReading::of`]);
/// or it is not the union the reading says ([`UnionReading::holds`]), which is asked only where the skin is not the
/// union of the pieces of the images: a skin that is that union is the image by either reading. The faces named are
/// a face whose image is not the identity and a face of another piece: where the image of the one piece cuts the
/// other anew is what the union of the pieces builds.
///
/// # Preconditions
/// `skin` is a solid in `world`, a skin of `body` under `images`; `images` holds an image per face of `body`.
///
/// # Cost
/// The reading alone where the solid is one piece or has none. Else, for the skin: per piece an intersection of its
/// sides (a boolean per face) and a boolean with a copy of the skin, the union of the pieces and the volumes; and the
/// same once more for the solid only where the skin is not that union.
pub(crate) fn skin_left_the_union(
    world: &mut World,
    body: BodyId,
    images: &BTreeMap<FaceId, FaceImage>,
    skin: BodyId,
    name: &dyn Fn(SkinCell<'_>) -> Name,
) -> Option<(FaceId, FaceId)> {
    let reading = UnionReading::of(world, body, images, name)?;
    if reading.faces.len() < 2 {
        return None;
    }
    // The skin is asked first. Where it is the union of the pieces of the images it is the image, whatever the solid
    // is; only where it is not does it matter whether the solid is the union of its pieces.
    // The union of no pieces is nothing, which no skin is.
    let is_the_image = !reading.after.is_empty()
        && is_the_union(world, skin, &reading.after, reading.cube, &reading.rest, &reading.rest);
    if is_the_image || !reading.holds(world, body) {
        return None;
    }
    // A face that moved, and a face of another piece than the first that holds it.
    let all = || reading.faces.iter().flatten().copied();
    let moved = all()
        .find(|face| !images[face].is_identity())
        .or_else(|| all().next())?;
    let of = reading.faces.iter().find(|piece| piece.contains(&moved))?;
    let other = all().find(|face| !of.contains(face))?;
    Some((moved, other))
}

/// The sides of the faces `faces` as [`intersection`] takes them: per face its surface, how it faces it and its name
/// as `name` gives it to the face. With `turned`, each side faces the other way: the sides of the space the faces
/// bound from outside, a piece that is cut out.
///
/// # Cost
/// Per face a copy of its surface.
fn sides_of_faces(
    world: &World,
    faces: &[FaceId],
    turned: bool,
    name: &dyn Fn(SkinCell<'_>) -> Name,
) -> Vec<(Surface, Facing, Name)> {
    faces
        .iter()
        .map(|&face| {
            let face = world.face(face);
            let facing = if turned {
                face.facing().reversed()
            } else {
                face.facing()
            };
            (
                face.surface().clone(),
                facing,
                name(SkinCell::Face(face.id(), face.name())),
            )
        })
        .collect()
}

/// The side of the image of a face, as its piece takes it ([`sides_of_images`]).
enum ImageSide {
    /// The side of this surface, with how the image faces it and the name its face gets.
    On(Surface, Facing, Name),
    /// The distance has used the surface up ([`FaceImage::inverts`]), and the side was the inside of it: the inside of
    /// nothing, which holds nothing.
    Nothing,
    /// The same where the side was the outside of it: the outside of nothing, which holds the whole space.
    Everything,
}

impl ImageSide {
    /// The side as [`sides_keep_one_image`] compares it.
    fn after(&self) -> SideAfter<'_> {
        match self {
            ImageSide::On(surface, facing, _) => SideAfter::On(surface, *facing),
            ImageSide::Nothing | ImageSide::Everything => SideAfter::UsedUp,
        }
    }
}

/// The sides of the images of the faces `faces` under `images`, per face and in their order: the surface of the image
/// and how the image faces it ([`FaceImage::surface_of`]), named as `name` gives it to the face; or, where the
/// distance uses the surface of the face up ([`FaceImage::inverts`]: a column offset inwards by its radius or more),
/// what is left of its side: nothing of an inside, the whole space of an outside. With `turned`, each side faces the
/// other way, as for [`sides_of_faces`]. None where an image has no surface in closed form otherwise.
///
/// # Preconditions
/// `images` holds an image per face of `faces`.
///
/// # Cost
/// Per face one offset of its surface.
fn sides_of_images(
    world: &World,
    faces: &[FaceId],
    images: &BTreeMap<FaceId, FaceImage>,
    turned: bool,
    name: &dyn Fn(SkinCell<'_>) -> Name,
) -> Option<Vec<ImageSide>> {
    faces
        .iter()
        .map(|&face| {
            let face = world.face(face);
            let image = &images[&face.id()];
            let turned_if = |facing: Facing| if turned { facing.reversed() } else { facing };
            if image.inverts(face) {
                // The side of a face that faces away from the axis or the centre is the inside of its surface.
                return Some(match turned_if(face.facing()) {
                    Facing::Outward => ImageSide::Nothing,
                    Facing::Inward => ImageSide::Everything,
                });
            }
            let (surface, facing) = image.surface_of(face)?;
            Some(ImageSide::On(
                surface,
                turned_if(facing),
                name(SkinCell::Face(face.id(), face.name())),
            ))
        })
        .collect()
}

/// The sides of `sides` that bound their piece, in their order: a side that holds the whole space bounds nothing and
/// is left out. None where a side holds nothing: nothing is left of the piece.
fn bounding(sides: Vec<ImageSide>) -> Option<Vec<(Surface, Facing, Name)>> {
    let mut bounding = Vec::with_capacity(sides.len());
    for side in sides {
        match side {
            ImageSide::On(surface, facing, name) => bounding.push((surface, facing, name)),
            ImageSide::Everything => {}
            ImageSide::Nothing => return None,
        }
    }
    Some(bounding)
}

/// The faces `faces` of a solid by what they bound ([`image_less_cuts`]): the faces whose side holds the solid, and
/// the others in groups, each the faces of one piece that is cut out. A face holds the solid where the inner point
/// of every other face lies in its side within the linear resolution; faces on one surface facing one side have one
/// side ([`have_one_side`]) and are not asked against each other. The faces that do not hold the solid are joined
/// along the concave edges between them ([`is_concave`]): around a convex space that is cut out, its faces meet
/// along concave edges of the solid, and the faces of two such spaces that cross meet along convex ones. None where a
/// face has no side ([`side_of_face`]), and where the faces that hold the solid are not those of one piece: joined
/// along the edges between them that are not concave, or on one surface facing one side ([`have_one_side`]). A face
/// belongs to one piece and bounds that piece alone; the end of a column standing through a plate holds the plate
/// between its planes and does not bound it, and a solid of several pieces is not read so.
///
/// The points sort the faces and prove nothing: whether the solid is what the sides of the two kinds say is asked of
/// the booleans ([`is_less_its_cuts`]).
///
/// # Cost
/// A point per face and a signed distance per pair of faces; the lanes of the faces that do not hold the solid.
fn held_and_cut(world: &World, faces: &[FaceId]) -> Option<(Vec<FaceId>, Vec<Vec<FaceId>>)> {
    // The extent of the solid, over which directions count, found once and only where a direction decides.
    let found = OnceCell::new();
    let extent = || *found.get_or_init(|| extent_of(world, faces));
    let mut sides: Vec<(Implicit<'_>, Facing, &Surface, Vec3)> = Vec::with_capacity(faces.len());
    for &face in faces {
        let face = world.face(face);
        sides.push((
            side_of_face(face)?,
            face.facing(),
            face.surface(),
            face.point(face.inner_point()),
        ));
    }
    let holds = |k: usize| {
        let (implicit, facing, surface, _) = &sides[k];
        sides.iter().enumerate().all(|(other, (_, of, on, point))| {
            other == k
                || have_one_side((on, *of), (surface, *facing), extent)
                || match classify(beyond_side(implicit, *facing, *point), LINEAR_RESOLUTION) {
                    Comparison::Less | Comparison::Within => true,
                    Comparison::Greater => false,
                }
        })
    };
    let (held, cut): (Vec<FaceId>, Vec<FaceId>) = {
        let holding: Vec<bool> = (0..faces.len()).map(holds).collect();
        let of = |wanted: bool| {
            faces
                .iter()
                .zip(&holding)
                .filter(|&(_, &holds)| holds == wanted)
                .map(|(&face, _)| face)
                .collect()
        };
        (of(true), of(false))
    };
    // The faces `of` joined along the edges between them that are concave (`along_concave`) or not.
    let joined_along = |of: &[FaceId], along_concave: bool| {
        let mut joined = DisjointSets::new(of.len());
        for (k, &face) in of.iter().enumerate() {
            for lane in world.face(face).lanes() {
                let across = lane
                    .partner()
                    .and_then(|across| of.iter().position(|&other| other == across.face().id()));
                if let Some(other) = across
                    && is_concave(lane.edge()) == along_concave
                {
                    joined.union(k, other);
                }
            }
        }
        joined
    };
    // The faces that hold the solid are those of one piece: joined along the edges between them that are not concave,
    // and where two lie on one surface facing one side (the two parts of a top that a channel runs through).
    let mut one_piece = joined_along(&held, false);
    let side_of = |face: FaceId| {
        let face = world.face(face);
        (face.surface(), face.facing())
    };
    for i in 0..held.len() {
        for j in i + 1..held.len() {
            if have_one_side(side_of(held[i]), side_of(held[j]), extent) {
                one_piece.union(i, j);
            }
        }
    }
    if one_piece.groups().len() > 1 {
        return None;
    }
    let groups = joined_along(&cut, true)
        .groups()
        .iter()
        .map(|members| members.iter().map(|&k| cut[k]).collect())
        .collect();
    Some((held, groups))
}

/// Whether the solid `body` is the intersection of the sides `held` of its faces `faces`, less the pieces `cuts`,
/// each the intersection of its sides, within `cube`: what the sides `held` hold is bounded, the solid lies in each
/// of them ([`lies_in_the_sides`]) and in none of the pieces (a copy of it and a piece have nothing in common), and
/// what the sides hold less the pieces has the volume of the solid ([`has_the_volume_of`]). A solid within a solid of
/// its volume is that solid. False where a side is not taken, a boolean fails or a measure does not converge: that the
/// two are one is not known.
///
/// # Preconditions
/// `held` are the sides of `faces` in that order; one piece at least.
///
/// # Cost
/// The intersections of the sides, per face of `faces` and per piece a boolean with a copy of the solid, the
/// difference, the volumes and the area of the solid.
#[allow(
    clippy::too_many_arguments,
    reason = "the solid, the sides of its two kinds of faces and the cube and names of the construction"
)]
fn is_less_its_cuts(
    world: &mut World,
    body: BodyId,
    faces: &[FaceId],
    held: &[(Surface, Facing, Name)],
    cuts: &[Vec<(Surface, Facing, Name)>],
    cube: Cube,
    rest: &Name,
    whole: &Name,
) -> bool {
    if !lies_in_the_sides(world, body, faces, held, cube, rest, whole) {
        return false;
    }
    let Some(kept) = intersection(world, held, cube, rest, whole) else {
        return false;
    };
    if kept.iter().any(|&made| is_unbounded(world, made, cube)) {
        remove_all(world, &kept);
        return false;
    }
    let mut taken: Vec<BodyId> = Vec::new();
    for sides in cuts {
        let Some(pieces) = intersection(world, sides, cube, rest, whole) else {
            remove_all(world, &kept);
            remove_all(world, &taken);
            return false;
        };
        // The solid and what is cut out of it have nothing in common.
        let apart = pieces.iter().all(|&piece| {
            let (target, tool) = (world.copy_body(body), world.copy_body(piece));
            crate::solid_offset::leaves_nothing(world, target, &[tool], BoolOp::Intersect) == Some(true)
        });
        taken.extend(pieces);
        if !apart {
            remove_all(world, &kept);
            remove_all(world, &taken);
            return false;
        }
    }
    let Ok(left) = crate::solid_offset::combined(world, kept, taken, BoolOp::Subtract) else {
        return false;
    };
    let same = has_the_volume_of(world, body, &left);
    remove_all(world, &left);
    same
}

/// The image of the solid `body` as what the sides of the images of its faces hold, less the pieces cut out of it,
/// where the solid is so: the faces whose side holds the solid bound it from outside, and the others, in groups along
/// the concave edges between them, each bound a piece that is cut out, the intersection of their sides turned
/// ([`held_and_cut`], [`is_less_its_cuts`]). A notch over an edge, a step, a slot open at an end, and a slot, a pocket
/// or a hole as well: a solid that is no union of pieces and whose cuts stand on no loop of one face. The image is the
/// intersection of the sides of the images of the first, less the same pieces of the images of the others; what is
/// cut out reaches as far as its sides let it, and what stays is bounded where the solid stays
/// ([`Extent`]). Per face of the solid its image in `images`, whose surface has a closed form
/// ([`FaceImage::surface_of`]) or is used up by the distance ([`sides_of_images`]: a hole that closes is a piece cut
/// out of which nothing is left). A side in several parts has one image ([`sides_keep_one_image`]). The faces of the image are named by `name` as the skin names them; the bodies by it
/// too. Empty where nothing is left. None where every face holds the solid (it is one piece, [`image_as_union`]), a
/// face has no side or no image surface, the solid is not so, a boolean fails, or what stays is unbounded where it
/// must not be.
///
/// # Cost
/// Two intersections of the sides of each kind of faces and of each piece, each a boolean per face; a boolean per
/// face that holds the solid and per piece that compares the solid with it; two differences.
pub(crate) fn image_less_cuts(
    world: &mut World,
    body: BodyId,
    images: &BTreeMap<FaceId, FaceImage>,
    name: &dyn Fn(SkinCell<'_>) -> Name,
    extent: Extent,
) -> Option<Vec<BodyId>> {
    let solid = world.body(body);
    let bounds = faces_space_box(solid.faces());
    let cube = Cube::about(bounds)?;
    let faces: Vec<FaceId> = solid.faces().map(|face| face.id()).collect();
    let (held, cuts) = held_and_cut(world, &faces)?;
    if cuts.is_empty() {
        return None;
    }
    // The sides of the faces that hold the solid as they face, those of what is cut out turned.
    let held_before = sides_of_faces(world, &held, false, name);
    let held_images = sides_of_images(world, &held, images, false, name)?;
    let cuts_before: Vec<Vec<(Surface, Facing, Name)>> =
        cuts.iter().map(|of| sides_of_faces(world, of, true, name)).collect();
    let cuts_images: Vec<Vec<ImageSide>> = cuts
        .iter()
        .map(|of| sides_of_images(world, of, images, true, name))
        .collect::<Option<_>>()?;
    // A side in several parts has one image: with two, a piece is not what the sides of the images say.
    let size = cube.diagonal();
    if !one_image_each(&held_before, &held_images, size)
        || !cuts_before
            .iter()
            .zip(&cuts_images)
            .all(|(was, is)| one_image_each(was, is, size))
    {
        return None;
    }
    // Of what stays nothing may be left; a piece cut out of which nothing is left takes nothing away.
    let held_after = bounding(held_images);
    let cuts_after: Vec<Vec<(Surface, Facing, Name)>> = cuts_images.into_iter().filter_map(bounding).collect();
    // What stays is a solid: its sides leave no direction open, nor do those of its image where it has to be bounded.
    if leave_a_direction_open(&held_before, size)
        || (extent == Extent::Bounded
            && held_after
                .as_ref()
                .is_some_and(|sides| leave_a_direction_open(sides, size)))
    {
        return None;
    }
    let rest = name(SkinCell::Body);
    let whole = rest.clone();
    if !is_less_its_cuts(world, body, &held, &held_before, &cuts_before, cube, &rest, &whole) {
        return None;
    }
    let Some(held_after) = held_after else {
        return Some(Vec::new());
    };
    let kept = intersection(world, &held_after, cube, &rest, &whole)?;
    if extent == Extent::Bounded && kept.iter().any(|&made| is_unbounded(world, made, cube)) {
        remove_all(world, &kept);
        return None;
    }
    let mut taken: Vec<BodyId> = Vec::new();
    for sides in &cuts_after {
        let Some(pieces) = intersection(world, sides, cube, &rest, &whole) else {
            remove_all(world, &kept);
            remove_all(world, &taken);
            return None;
        };
        taken.extend(pieces);
    }
    crate::solid_offset::combined(world, kept, taken, BoolOp::Subtract).ok()
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use pm_naming::Token;
    use pm_numerics::{Transform, asin, atan, cos, gauss_legendre, sin, tan};

    use super::*;
    use crate::boolean_tests::{ball, block, column_on, extruded, extruded_from, name_all};
    use crate::tests::segment;

    /// The names of the image as the skin gives them: every face keeps its own.
    fn keep(cell: SkinCell<'_>) -> Name {
        match cell {
            SkinCell::Body => Name::numbered(None, Token::Body, 9),
            SkinCell::Face(_, source) => source.clone(),
            SkinCell::Step(..) => panic!("an intersection of sides has no step"),
        }
    }

    /// The volume of `body` to a billionth of it, of which a first rough one tells the size.
    fn volume(world: &World, body: BodyId) -> f64 {
        let rough = world.body(body).mass_properties(1.0).expect("converges").volume;
        world
            .body(body)
            .mass_properties(1e-9 * rough)
            .expect("converges")
            .volume
    }

    /// The bodies of `world` that `before` does not hold, with their faces: what a construction left.
    fn left_over(world: &World, before: &[BodyId]) -> Vec<(BodyId, usize)> {
        world
            .bodies()
            .iter()
            .map(|(b, _)| b)
            .filter(|b| !before.contains(b))
            .map(|b| (b, world.body(b).faces().count()))
            .collect()
    }

    /// The faces, edges and vertices of `body`.
    fn counts(world: &World, body: BodyId) -> (usize, usize, usize) {
        let b = world.body(body);
        (b.faces().count(), b.edges().count(), b.vertices().count())
    }

    /// Asserts that `body` passes the full check once its edges and vertices are named.
    fn assert_valid(world: &mut World, body: BodyId) {
        name_all(world);
        assert_eq!(world.deep_check(Some(body)), vec![], "the full check");
    }

    /// The images of the faces of `body`: `image` for `chosen`, the identity for every other.
    fn images(world: &World, body: BodyId, chosen: &[FaceId], image: &FaceImage) -> BTreeMap<FaceId, FaceImage> {
        world
            .body(body)
            .faces()
            .map(|face| {
                let own = if chosen.contains(&face.id()) {
                    image.clone()
                } else {
                    FaceImage::identity()
                };
                (face.id(), own)
            })
            .collect()
    }

    /// The column of radius 10 along x from x = 0 to 50, and its end.
    fn column(world: &mut World) -> (BodyId, FaceId) {
        let frame = Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("not parallel");
        let body = column_on(world, 1, frame, 10.0, 50.0);
        let end = world
            .body(body)
            .faces()
            .find(|f| matches!(f.surface(), Surface::Plane(p) if p.frame().origin().x > 25.0))
            .expect("the end")
            .id();
        (body, end)
    }

    /// The radius of the circle the tube of [`half_torus`] runs about.
    const HALF_TORUS_MAJOR: f64 = 30.0;

    /// The radius of the tube of [`half_torus`].
    const HALF_TORUS_MINOR: f64 = 10.0;

    /// The tube of radius 10 about the circle of radius 30 about z, turned by π from the plane y = 0 towards +y: both
    /// caps lie on that plane and face −y. The body and its caps.
    fn half_torus(world: &mut World) -> (BodyId, Vec<FaceId>) {
        let frame = Frame::new(Vec3::ZERO, Vec3::Y, Vec3::X).expect("not parallel");
        let circle = ProfileLoop {
            segments: vec![ProfileSegment {
                curve: Curve::Circle(Circle::new(
                    Frame::new(Vec3::new(HALF_TORUS_MAJOR, 0.0, 0.0), Vec3::Y, Vec3::X).expect("not parallel"),
                    HALF_TORUS_MINOR,
                )),
                t0: 0.0,
                t1: TAU,
                direction: Direction::Along,
                name: Name::numbered(None, Token::Circle, 1),
            }],
            corners: vec![],
        };
        let sheet = world
            .planar_sheet(
                Plane::new(frame),
                &[circle],
                Name::numbered(None, Token::Region, 1),
                Name::numbered(None, Token::Body, 1),
            )
            .expect("a disc");
        let body = world
            .revolve(
                sheet,
                &Line::new(Vec3::ZERO, Vec3::Z),
                PI,
                Name::numbered(None, Token::Body, 2),
                |_, cell| {
                    Some(match cell {
                        SweepCell::Side(..) => Name::numbered(None, Token::Side, 3),
                        SweepCell::Cap(_, SweepEnd::Start) => Name::numbered(None, Token::Start, 3),
                        SweepCell::Cap(_, SweepEnd::End) => Name::numbered(None, Token::End, 3),
                        SweepCell::Rail(..) | SweepCell::EdgeCopy(..) | SweepCell::VertexCopy(..) => return None,
                    })
                },
            )
            .expect("half a torus");
        world.remove_body(sheet);
        let caps: Vec<FaceId> = world
            .body(body)
            .faces()
            .filter(|f| matches!(f.surface(), Surface::Plane(_)))
            .map(|f| f.id())
            .collect();
        (body, caps)
    }

    /// The column of radius 10 along x from −25 to 25 united with the column of radius 6 along y from −20 to 20, both
    /// about the origin: the second passes through the first, and its side is two faces, one on each side. The body and
    /// the end of the first column at x = 25.
    fn crossing_columns(world: &mut World) -> (BodyId, FaceId) {
        let (along_x, along_y) = columns_apart(world);
        let done = world
            .boolean(along_x, &[along_y], BoolOp::Unite)
            .expect("the columns crossing");
        world.merge_faces_along(&done.edges);
        let [body] = done.bodies[..] else {
            panic!("one solid, got {:?}", done.bodies);
        };
        (body, end_at(world, body, 25.0))
    }

    /// The two columns of [`crossing_columns`], apart.
    fn columns_apart(world: &mut World) -> (BodyId, BodyId) {
        let x = Frame::new(Vec3::new(-25.0, 0.0, 0.0), Vec3::X, Vec3::Y).expect("not parallel");
        let y = Frame::new(Vec3::new(0.0, -20.0, 0.0), Vec3::Y, Vec3::Z).expect("not parallel");
        (column_on(world, 1, x, 10.0, 50.0), column_on(world, 2, y, 6.0, 40.0))
    }

    /// The face of `body` on the plane x = `x`.
    fn end_at(world: &World, body: BodyId, x: f64) -> FaceId {
        world
            .body(body)
            .faces()
            .find(|f| matches!(f.surface(), Surface::Plane(p) if (p.frame().origin().x - x).abs() < 1e-9))
            .expect("a face on that plane")
            .id()
    }

    /// The plane of the face `end` turned by `degrees` about the y axis through (x, 0, 0) of its origin.
    fn turned(world: &World, end: FaceId, degrees: f64) -> Surface {
        let face = world.face(end);
        let Surface::Plane(plane) = face.surface() else {
            panic!("an end on a plane");
        };
        let pivot = Vec3::new(plane.frame().origin().x, 0.0, 0.0);
        let turn = Transform::from_rotation_about(pivot, Vec3::Y, degrees.to_radians());
        face.surface()
            .set_image(&turn, face.inner_point())
            .expect("a plane turns")
            .surface
    }

    /// The census of `bodies`: per solid its faces, edges, vertices and volume, ordered by the volume.
    fn census(world: &World, bodies: &[BodyId]) -> Vec<(usize, usize, usize, f64)> {
        let mut all: Vec<(usize, usize, usize, f64)> = bodies
            .iter()
            .map(|&b| {
                let (f, e, v) = counts(world, b);
                (f, e, v, volume(world, b))
            })
            .collect();
        all.sort_by(|a, b| a.3.total_cmp(&b.3));
        all
    }

    /// Asserts that two censuses agree: the counts exactly, the volumes to a millionth.
    fn assert_same_census(got: &[(usize, usize, usize, f64)], general: &[(usize, usize, usize, f64)]) {
        assert_eq!(got.len(), general.len(), "{got:?} against {general:?}");
        for (a, b) in got.iter().zip(general) {
            assert_eq!((a.0, a.1, a.2), (b.0, b.1, b.2), "{got:?} against {general:?}");
            assert!((a.3 - b.3).abs() < 1e-6 * b.3, "{got:?} against {general:?}");
        }
    }

    /// `moved` united with `other` as the boolean unites them, the faces it leaves side by side on one surface merged.
    fn united(world: &mut World, moved: &[BodyId], other: BodyId) -> Vec<BodyId> {
        let done = world.boolean(other, moved, BoolOp::Unite).expect("united");
        world.merge_faces_along(&done.edges);
        done.bodies
    }

    #[test]
    fn the_cube_about_a_solid_holds_it_within_the_model_space() {
        let small = Box3::new(Vec3::new(-10.0, 0.0, 5.0), Vec3::new(10.0, 20.0, 30.0));
        let cube = Cube::about(small).expect("room around a small solid");
        assert!(cube.centre.coincides(Vec3::new(0.0, 10.0, 17.5), 1e-12));
        assert!((cube.half - (MODEL_EXTENT - cube.centre.length()) / CUBE_REACH).abs() < 1e-9);
        // A solid that reaches more than half way to the faces of its cube has no room around it.
        let wide = Box3::new(
            Vec3::new(-MODEL_EXTENT / 8.0, 0.0, 0.0),
            Vec3::new(MODEL_EXTENT / 8.0, 1.0, 1.0),
        );
        assert!(Cube::about(wide).is_none());
    }

    #[test]
    fn a_block_a_column_and_a_ball_are_their_own_images_under_the_identity() {
        // Each is the intersection of the sides of its faces; under the identity that intersection is the solid.
        let mut world = World::new();
        let solids = [
            block(&mut world, 1, Vec3::new(-5.0, 0.0, 2.0), Vec3::new(15.0, 8.0, 6.0)),
            column(&mut world).0,
            ball(&mut world, 3, Vec3::new(4.0, -2.0, 1.0), 7.0),
        ];
        for body in solids {
            let identity = images(&world, body, &[], &FaceImage::identity());
            let made = image_as_union(&mut world, body, &identity, &keep, Extent::Bounded).expect("its own sides");
            let [one] = made[..] else {
                panic!("one solid, got {made:?}");
            };
            assert_eq!(counts(&world, one).0, counts(&world, body).0);
            assert!((volume(&world, one) - volume(&world, body)).abs() < 1e-7 * volume(&world, body));
            assert_valid(&mut world, one);
        }
    }

    #[test]
    fn cutting_at_an_inward_end_agrees_with_the_skin_before_the_rims_meet() {
        // The offset is half the radius of the column, so the inner wall remains regular.
        const WIDTH: f64 = 5.0;
        // A tenth of a part per million for independent constructions of the same volume.
        const RELATIVE_VOLUME: f64 = 1e-7;
        let mut world = World::new();
        let (body, end) = column(&mut world);
        let wall = world
            .body(body)
            .faces()
            .find(|f| plane_of(*f).is_none())
            .expect("the cylinder")
            .id();
        for changed in [&[end][..], &[end, wall][..]] {
            let map = images(&world, body, changed, &FaceImage::offset(-WIDTH));
            let cut = clipped_end(&mut world, body, wall, &map, &keep).expect("a section of the column");
            let [one] = cut[..] else { panic!("one solid") };
            let skin = crate::skin::solid_skin(&mut world, body, |f| map[&f].clone(), keep)
                .expect("disjoint rims")
                .expect("material remains");
            assert_eq!(counts(&world, one), counts(&world, skin.body));
            let expected = volume(&world, skin.body);
            assert!((volume(&world, one) - expected).abs() < RELATIVE_VOLUME * expected);
            assert_valid(&mut world, one);
        }
        let outward = images(&world, body, &[end], &FaceImage::offset(WIDTH));
        assert!(clipped_end(&mut world, body, wall, &outward, &keep).is_none());
    }

    #[test]
    fn trimming_a_prism_at_a_tilted_end_agrees_with_intersecting_its_sides() {
        // A column five radii long keeps its full section under a shallow tilt and loses part of
        // the opposite cap under a steep one. A turn past a right angle leaves it open.
        const SHALLOW: f64 = 20.0;
        const STEEP: f64 = 80.0;
        const OPEN: f64 = 95.0;
        // Two independent Boolean constructions must agree within a tenth of a part per million.
        const RELATIVE_VOLUME: f64 = 1e-7;
        let mut world = World::new();
        let (body, end) = column(&mut world);
        for angle in [SHALLOW, STEEP] {
            let map = images(&world, body, &[end], &FaceImage::moved(turned(&world, end, angle)));
            let cut = tilted_end(&mut world, body, &map, &keep).expect("one end of a straight column");
            let sides = image_as_union(&mut world, body, &map, &keep, Extent::Bounded).expect("bounded sides");
            let ([a], [b]) = (&cut[..], &sides[..]) else {
                panic!("each construction gives one solid");
            };
            assert_eq!(counts(&world, *a), counts(&world, *b));
            assert!((volume(&world, *a) - volume(&world, *b)).abs() < RELATIVE_VOLUME * volume(&world, *b));
            assert_valid(&mut world, *a);
        }
        let open = images(&world, body, &[end], &FaceImage::moved(turned(&world, end, OPEN)));
        assert!(tilted_end(&mut world, body, &open, &keep).is_none());
        let parallel = images(&world, body, &[end], &FaceImage::offset(LINEAR_RESOLUTION));
        assert!(tilted_end(&mut world, body, &parallel, &keep).is_none());
    }

    #[test]
    fn the_end_of_a_column_turned_until_it_crosses_the_start_is_the_column_cut_by_both_planes() {
        // The end turned by 80° about the y axis through its centre: its plane x = 50 + z · tan 80° crosses the start
        // x = 0 inside the column, where z < −50 / tan 80°. The skin keeps the topology and cannot build that; the
        // column is the intersection of the sides of its faces, and so is its image: the start and the end meet in a
        // new edge, a line, and each of them and the side is one face with one loop.
        let mut world = World::new();
        let (body, end) = column(&mut world);
        let turn = Transform::from_rotation_about(Vec3::new(50.0, 0.0, 0.0), Vec3::Y, -80.0_f64.to_radians());
        let made = world
            .move_faces(body, &[end], &turn, 0.0, keep)
            .expect("the column cut by both planes")
            .expect("it moves");
        let [one] = made[..] else {
            panic!("one solid, got {made:?}");
        };
        // By hand: the length of the column at the height z is max(0, 50 + z t), over the disc of radius 10.
        let (r, t) = (10.0_f64, tan(80.0_f64.to_radians()));
        let z0 = -50.0 / t;
        let primitive = |z: f64| z * sqrt(r * r - z * z) + r * r * asin(z / r);
        let moment = |z: f64| -(2.0 / 3.0) * (r * r - z * z) * sqrt(r * r - z * z);
        let expected = 50.0 * (primitive(r) - primitive(z0)) + t * (moment(r) - moment(z0));
        assert!(
            (volume(&world, one) - expected).abs() < 1e-7 * expected,
            "{} against {expected}",
            volume(&world, one)
        );
        assert_eq!(counts(&world, one), (3, 3, 2));
        assert_valid(&mut world, one);
    }

    #[test]
    fn a_turned_end_the_skin_builds_is_the_intersection_of_the_sides_as_well() {
        // The end turned by 20°: the skin keeps the topology and builds it; the intersection of the sides of the images
        // gives the same solid, the special case against the general one.
        let mut world = World::new();
        let (body, end) = column(&mut world);
        let turn = Transform::from_rotation_about(Vec3::new(50.0, 0.0, 0.0), Vec3::Y, 20.0_f64.to_radians());
        let face = world.face(end);
        let plane = face
            .surface()
            .set_image(&turn, face.inner_point())
            .expect("a plane turns")
            .surface;
        let images = images(&world, body, &[end], &FaceImage::moved(plane));
        let general = image_as_union(&mut world, body, &images, &keep, Extent::Bounded).expect("its own sides");
        let skin = world
            .move_faces(body, &[end], &turn, 0.0, keep)
            .expect("the skin")
            .expect("it moves");
        let ([a], [b]) = (&general[..], &skin[..]) else {
            panic!("one solid each, got {general:?} and {skin:?}");
        };
        assert_eq!(counts(&world, *a), counts(&world, *b));
        assert!((volume(&world, *a) - volume(&world, *b)).abs() < 1e-7 * volume(&world, *b));
    }

    #[test]
    fn an_end_turned_past_parallel_to_the_axis_leaves_an_unbounded_image_and_none() {
        // Turned by 95°, the plane of the end leaves the column open towards −x beyond the start: the intersection
        // reaches the faces of the cube.
        let mut world = World::new();
        let (body, end) = column(&mut world);
        let turn = Transform::from_rotation_about(Vec3::new(50.0, 0.0, 0.0), Vec3::Y, 95.0_f64.to_radians());
        let face = world.face(end);
        let plane = face
            .surface()
            .set_image(&turn, face.inner_point())
            .expect("a plane turns")
            .surface;
        let images = images(&world, body, &[end], &FaceImage::moved(plane));
        let before: Vec<BodyId> = world.bodies().iter().map(|(b, _)| b).collect();
        assert_eq!(image_as_union(&mut world, body, &images, &keep, Extent::Bounded), None);
        assert_eq!(
            left_over(&world, &before),
            vec![],
            "nothing of the construction is left"
        );
    }

    /// The face of `body` whose normal at its inner point is `normal`.
    fn facing(world: &World, body: BodyId, normal: Vec3) -> FaceId {
        world
            .body(body)
            .faces()
            .find(|face| face.normal(face.inner_point()).coincides(normal, 1e-9))
            .expect("a face of that normal")
            .id()
    }

    #[test]
    fn a_face_named_as_the_solid_does_not_make_its_solid_unbounded() {
        // The block 20 × 20 × 10 with its side x = 20 moved out by 5. Its top is named as the solid, as the cap that
        // closes a feature is: the faces of the cube the sides are cut from carry that name too, and the image is
        // bounded all the same, since no face of it lies on the cube.
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 10.0));
        let (side, top) = (facing(&world, body, Vec3::X), facing(&world, body, Vec3::Z));
        let images = images(&world, body, &[side], &FaceImage::offset(5.0));
        let capped = |cell: SkinCell<'_>| match cell {
            SkinCell::Face(face, _) if face == top => keep(SkinCell::Body),
            cell => keep(cell),
        };
        let made = image_as_union(&mut world, body, &images, &capped, Extent::Bounded).expect("its own sides");
        let [one] = made[..] else {
            panic!("one solid, got {made:?}");
        };
        assert!((volume(&world, one) - 25.0 * 20.0 * 10.0).abs() < 1e-6);
        assert_eq!(counts(&world, one), (6, 12, 8));
    }

    #[test]
    fn the_image_of_what_is_taken_away_reaches_as_far_as_its_sides_let_it() {
        // The block 20 × 20 × 10, the space of a pocket, with its top turned by a third of a turn about the line along
        // x through its middle: the turned plane faces down and towards −y, and above it the sides of the block end
        // nothing. Where the solid stays that is no solid. Where it is taken away, it is what the sides hold: taken
        // out of a column 20 × 20 × 40 on the same foot, it leaves the wedge under the turned plane, z below
        // 10 − √3 · (y − 10).
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 10.0));
        let top = world.face(facing(&world, body, Vec3::Z));
        let turn = Transform::from_rotation_about(Vec3::new(10.0, 10.0, 10.0), Vec3::X, 2.0 * PI / 3.0);
        let turned = top
            .surface()
            .set_image(&turn, top.inner_point())
            .expect("the image of a plane")
            .surface;
        let images = images(&world, body, &[top.id()], &FaceImage::moved(turned));
        let before: Vec<BodyId> = world.bodies().iter().map(|(b, _)| b).collect();
        assert_eq!(image_as_union(&mut world, body, &images, &keep, Extent::Bounded), None);
        assert_eq!(
            left_over(&world, &before),
            vec![],
            "nothing of the construction is left"
        );
        let made = image_as_union(&mut world, body, &images, &keep, Extent::AsFarAsItsSides).expect("its own sides");
        let [open] = made[..] else {
            panic!("one solid, got {made:?}");
        };
        let column = block(&mut world, 2, Vec3::ZERO, Vec3::new(20.0, 20.0, 40.0));
        let left = world
            .boolean(column, &[open], BoolOp::Subtract)
            .expect("the column less what the sides hold")
            .bodies;
        let [wedge] = left[..] else {
            panic!("one solid, got {left:?}");
        };
        let root = sqrt(3.0);
        let by_hand = 20.0 * (10.0 + 10.0 * root) * (10.0 + 10.0 / root) / 2.0;
        assert!(
            (volume(&world, wedge) - by_hand).abs() < 1e-6,
            "{}",
            volume(&world, wedge)
        );
    }

    /// The block 40 × 30 × 20 with a notch over its edge between the top and the side x = 40: the box from
    /// (30, 10, 12) to (45, 20, 25) cut out. With the solid the faces of the notch: its wall across x, its two walls
    /// across y and its floor.
    fn notched_block(world: &mut World) -> (BodyId, [FaceId; 4]) {
        let whole = block(world, 1, Vec3::ZERO, Vec3::new(40.0, 30.0, 20.0));
        let tool = block(world, 2, Vec3::new(30.0, 10.0, 12.0), Vec3::new(45.0, 20.0, 25.0));
        let done = world.boolean(whole, &[tool], BoolOp::Subtract).expect("a notch");
        world.merge_faces_along(&done.edges);
        let body = done.bodies[0];
        let at = |point: Vec3, normal: Vec3| {
            world
                .body(body)
                .faces()
                .find(|face| {
                    let uv = face.inner_point();
                    face.normal(uv).coincides(normal, 1e-9) && (face.point(uv) - point).dot(normal).abs() < 1e-9
                })
                .expect("a face of the notch")
                .id()
        };
        let notch = [
            at(Vec3::new(30.0, 15.0, 16.0), Vec3::X),
            at(Vec3::new(35.0, 10.0, 16.0), Vec3::Y),
            at(Vec3::new(35.0, 20.0, 16.0), -Vec3::Y),
            at(Vec3::new(35.0, 15.0, 12.0), Vec3::Z),
        ];
        (body, notch)
    }

    #[test]
    fn the_faces_of_a_notch_are_those_that_do_not_hold_the_solid_joined_along_their_concave_edges() {
        // The six faces of the block hold the solid; the four of the notch do not, and meet along concave edges: one
        // piece that is cut out. A plate with a column through it is two pieces: the ends of the column hold the plate
        // between their planes, the sides of the plate hold the column, and the two kinds share no edge that is not
        // concave. Such a solid is not read as one piece less what is cut out.
        let mut world = World::new();
        let (body, notch) = notched_block(&mut world);
        let faces: Vec<FaceId> = world.body(body).faces().map(|face| face.id()).collect();
        let (held, cuts) = held_and_cut(&world, &faces).expect("every face has a side");
        assert_eq!(held.len(), 6);
        let [cut] = &cuts[..] else {
            panic!("one piece cut out, got {cuts:?}");
        };
        let mut expected = notch.to_vec();
        expected.sort();
        let mut found = cut.clone();
        found.sort();
        assert_eq!(found, expected);
        let mut world = World::new();
        let plate = block(&mut world, 1, Vec3::new(-30.0, -30.0, 0.0), Vec3::new(30.0, 30.0, 8.0));
        let frame = Frame::new(Vec3::new(0.0, 0.0, -10.0), Vec3::Z, Vec3::X).expect("not parallel");
        let column = column_on(&mut world, 2, frame, 5.0, 30.0);
        let done = world.boolean(plate, &[column], BoolOp::Unite).expect("united");
        world.merge_faces_along(&done.edges);
        let faces: Vec<FaceId> = world.body(done.bodies[0]).faces().map(|face| face.id()).collect();
        assert_eq!(held_and_cut(&world, &faces), None);
    }

    #[test]
    fn a_block_with_a_notch_is_what_its_sides_hold_less_the_notch_and_so_is_its_image() {
        // The notched block read as the block less the space of the notch, against the block less the box built with
        // the moved faces: as it is; the floor of the notch lowered by 3; its wall across x moved back by 5; and its
        // two walls across y shifted by 15 until the notch runs out over the side y = 0 of the block as well, where
        // the skin of the solid does not follow.
        let general = |low: Vec3, high: Vec3| {
            let mut world = World::new();
            let whole = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 30.0, 20.0));
            let tool = block(&mut world, 2, low, high);
            let done = world.boolean(whole, &[tool], BoolOp::Subtract).expect("a notch");
            world.merge_faces_along(&done.edges);
            (volume(&world, done.bodies[0]), counts(&world, done.bodies[0]))
        };
        let (low, high) = (Vec3::new(30.0, 10.0, 12.0), Vec3::new(45.0, 20.0, 25.0));
        let shift = Vec3::new(0.0, -15.0, 0.0);
        type Moved = fn(&[FaceId; 4]) -> Vec<(FaceId, FaceImage)>;
        let cases: [(&str, Moved, Vec3, Vec3); 4] = [
            ("as it is", |_| Vec::new(), low, high),
            (
                "the floor lowered",
                |notch| vec![(notch[3], FaceImage::offset(-3.0))],
                Vec3::new(30.0, 10.0, 9.0),
                high,
            ),
            (
                "the wall moved back",
                |notch| vec![(notch[0], FaceImage::offset(-5.0))],
                Vec3::new(25.0, 10.0, 12.0),
                high,
            ),
            (
                "the walls across y shifted",
                |notch| {
                    vec![
                        (notch[1], FaceImage::offset(-15.0)),
                        (notch[2], FaceImage::offset(15.0)),
                    ]
                },
                low + shift,
                high + shift,
            ),
        ];
        for (what, moved, low, high) in cases {
            let mut world = World::new();
            let (body, notch) = notched_block(&mut world);
            let mut images = images(&world, body, &[], &FaceImage::identity());
            images.extend(moved(&notch));
            let made = image_less_cuts(&mut world, body, &images, &keep, Extent::Bounded).expect("read by its sides");
            let [one] = made[..] else {
                panic!("{what}: one solid, got {made:?}");
            };
            assert_valid(&mut world, one);
            let (expected, same_counts) = general(low, high);
            assert!(
                (volume(&world, one) - expected).abs() < 1e-6,
                "{what}: {}",
                volume(&world, one)
            );
            assert_eq!(counts(&world, one), same_counts, "{what}");
        }
        // The union of pieces does not take the notched block: it is one piece, and more than its sides hold.
        let mut world = World::new();
        let (body, _) = notched_block(&mut world);
        let identity = images(&world, body, &[], &FaceImage::identity());
        assert_eq!(
            image_as_union(&mut world, body, &identity, &keep, Extent::Bounded),
            None
        );
    }

    #[test]
    fn a_solid_whose_faces_all_hold_it_is_not_read_as_a_piece_less_cuts() {
        // A block: every face holds it, nothing is cut out, and the reading of one piece by its sides is the one
        // that takes it.
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 10.0));
        let identity = images(&world, body, &[], &FaceImage::identity());
        let before: Vec<BodyId> = world.bodies().iter().map(|(b, _)| b).collect();
        assert_eq!(
            image_less_cuts(&mut world, body, &identity, &keep, Extent::Bounded),
            None
        );
        assert_eq!(
            left_over(&world, &before),
            vec![],
            "nothing of the construction is left"
        );
    }

    #[test]
    fn a_hole_through_a_block_is_a_side_of_one_piece_and_one_that_ends_in_it_a_piece_cut_out() {
        // The block 40 × 30 × 20 with a hole of radius 5 along z. Through the block, the outside of the cylinder holds
        // the block: every face holds the solid, which is one piece, the intersection of its sides. From the top down
        // to z = 10, the bottom of the block lies under the hole, outside the side of its wall: the wall and the floor
        // of the hole bound a piece that is cut out.
        for (from, height, through) in [(-5.0, 30.0, true), (10.0, 20.0, false)] {
            let mut world = World::new();
            let whole = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 30.0, 20.0));
            let frame = Frame::new(Vec3::new(20.0, 15.0, from), Vec3::Z, Vec3::X).expect("not parallel");
            let tool = column_on(&mut world, 2, frame, 5.0, height);
            let done = world.boolean(whole, &[tool], BoolOp::Subtract).expect("a hole");
            world.merge_faces_along(&done.edges);
            let body = done.bodies[0];
            let faces: Vec<FaceId> = world.body(body).faces().map(|face| face.id()).collect();
            let (held, cuts) = held_and_cut(&world, &faces).expect("every face has a side");
            let cut: Vec<usize> = cuts.iter().map(Vec::len).collect();
            let identity = images(&world, body, &[], &FaceImage::identity());
            let as_one = image_as_union(&mut world, body, &identity, &keep, Extent::Bounded);
            let less_cuts = image_less_cuts(&mut world, body, &identity, &keep, Extent::Bounded);
            if through {
                assert_eq!((held.len(), cut), (7, vec![]));
                assert!(as_one.is_some() && less_cuts.is_none());
            } else {
                assert_eq!((held.len(), cut), (6, vec![2]));
                assert!(as_one.is_none() && less_cuts.is_some());
            }
        }
    }

    #[test]
    fn a_solid_that_is_more_than_the_intersection_of_its_sides_is_not_taken() {
        // An L of two blocks: the sides of its faces hold only the corner they share.
        let mut world = World::new();
        let foot = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 10.0, 5.0));
        let leg = block(&mut world, 2, Vec3::ZERO, Vec3::new(5.0, 10.0, 20.0));
        let done = world.boolean(foot, &[leg], BoolOp::Unite).expect("the L");
        world.merge_faces_along(&done.edges);
        let body = done.bodies[0];
        let identity = images(&world, body, &[], &FaceImage::identity());
        let before: Vec<BodyId> = world.bodies().iter().map(|(b, _)| b).collect();
        assert_eq!(
            image_as_union(&mut world, body, &identity, &keep, Extent::Bounded),
            None
        );
        assert_eq!(
            left_over(&world, &before),
            vec![],
            "nothing of the construction is left"
        );
    }

    #[test]
    fn both_caps_of_half_a_torus_moved_past_its_inner_radius_close_its_ring() {
        // The tube of radius 10 about the circle of radius 30 about z, turned by π from the plane y = 0: both caps lie
        // on that plane and face −y. Moved by 25 along their normal, past the inner radius 20, the plane cuts the torus
        // in one region: the ring closes around its axis, the torus less what lies beyond y = −25.
        let (big, small, d) = (HALF_TORUS_MAJOR, HALF_TORUS_MINOR, 25.0_f64);
        let mut world = World::new();
        let (body, caps) = half_torus(&mut world);
        assert_eq!(caps.len(), 2);
        let images = images(&world, body, &caps, &FaceImage::offset(d));
        let made = image_as_union(&mut world, body, &images, &keep, Extent::Bounded).expect("its own sides");
        let [one] = made[..] else {
            panic!("one solid, got {made:?}");
        };
        // By hand: per radius ρ of the tube the angle about z within y ≥ −d is π + 2 asin(d / ρ), or the whole turn
        // where ρ ≤ d; ρ = R + r sin φ over the section of the tube, split at ρ = d.
        let (x, w) = gauss_legendre(40);
        let integrand = |phi: f64| {
            let rho = big + small * sin(phi);
            let angle = if rho <= d { 2.0 * PI } else { PI + 2.0 * asin(d / rho) };
            2.0 * small * small * cos(phi) * cos(phi) * rho * angle
        };
        let split = asin((d - big) / small);
        let part = |a: f64, b: f64| {
            let pieces = 200;
            let h = (b - a) / f64::from(pieces);
            (0..pieces)
                .map(|k| {
                    let lo = a + h * f64::from(k);
                    x.iter()
                        .zip(&w)
                        .map(|(t, w)| w * h / 2.0 * integrand(lo + h * (t + 1.0) / 2.0))
                        .sum::<f64>()
                })
                .sum::<f64>()
        };
        let expected = part(-PI / 2.0, split) + part(split, PI / 2.0);
        assert!(
            (volume(&world, one) - expected).abs() < 1e-6 * expected,
            "{} against {expected}",
            volume(&world, one)
        );
        assert_eq!(counts(&world, one).0, 2, "the torus and one cap");
        assert_valid(&mut world, one);
    }

    #[test]
    fn a_block_with_a_column_through_its_bottom_is_read_in_the_block_and_the_column_with_the_side_they_share() {
        // The start of the column is one face with the side of the block at x = 0: it lies at the ends of the chain of
        // concave edges along the column, and both pieces have it.
        let mut world = World::new();
        let (body, side, end) = crate::patch_tests::block_with_a_column_through_its_bottom(&mut world);
        let pieces = pieces(&world, body);
        assert_eq!(pieces.len(), 2);
        let shared: Vec<FaceId> = pieces[0].iter().copied().filter(|f| pieces[1].contains(f)).collect();
        let [start] = shared[..] else {
            panic!("one shared face, got {shared:?}");
        };
        let face = world.face(start);
        assert!(face.point(face.inner_point()).x.abs() < 1e-9, "the side at x = 0");
        let column = pieces
            .iter()
            .find(|p| p.contains(&side))
            .expect("the piece of the column");
        assert_eq!(column.len(), 3, "the side, the end and the start");
        assert!(column.contains(&end));
        let block = pieces
            .iter()
            .find(|p| !p.contains(&side))
            .expect("the piece of the block");
        assert_eq!(block.len(), 7, "the six sides of the block, the bottom in two");
    }

    #[test]
    fn the_two_faces_of_a_column_that_another_passes_through_are_one_piece_with_its_caps() {
        // The concave edges are the two rings where the sides meet; the faces fall into three sets, the column along x
        // and each half of the column along y, and the two halves have faces on one surface: one piece.
        let mut world = World::new();
        let (body, _) = crossing_columns(&mut world);
        let mut sizes: Vec<usize> = pieces(&world, body).iter().map(Vec::len).collect();
        sizes.sort_unstable();
        assert_eq!(
            sizes,
            vec![3, 4],
            "the column along x; the two halves of the side along y with its caps"
        );
    }

    #[test]
    fn surfaces_that_are_one_set_of_points_have_one_side_where_the_material_lies_on_one_side_of_both() {
        let extent = || 100.0;
        let frame = |origin: Vec3, z: Vec3, x: Vec3| Frame::new(origin, z, x).expect("not parallel");
        let cylinder = |origin: Vec3, z: Vec3, x: Vec3, radius: f64| {
            Surface::Cylinder(pm_geometry::Cylinder::new(frame(origin, z, x), radius))
        };
        // One cylinder of radius 5 about the x axis: as given, from another point of its axis, turned about it, and
        // with its axis reversed. Each faces away from the axis whatever its frame.
        let given = cylinder(Vec3::ZERO, Vec3::X, Vec3::Y, 5.0);
        let others = [
            cylinder(Vec3::ZERO, Vec3::X, Vec3::Y, 5.0),
            cylinder(Vec3::new(3.5, 0.0, 0.0), Vec3::X, Vec3::Y, 5.0),
            cylinder(Vec3::ZERO, Vec3::X, Vec3::Z, 5.0),
            cylinder(Vec3::new(-7.0, 0.0, 0.0), -Vec3::X, Vec3::Y, 5.0),
        ];
        for other in &others {
            assert!(have_one_side(
                (&given, Facing::Outward),
                (other, Facing::Outward),
                extent
            ));
            assert!(have_one_side((&given, Facing::Inward), (other, Facing::Inward), extent));
            assert!(!have_one_side(
                (&given, Facing::Outward),
                (other, Facing::Inward),
                extent
            ));
        }
        // Another radius, an axis beside it, an axis across it: other cylinders.
        for other in [
            cylinder(Vec3::ZERO, Vec3::X, Vec3::Y, 5.5),
            cylinder(Vec3::new(0.0, 1.0, 0.0), Vec3::X, Vec3::Y, 5.0),
            cylinder(Vec3::ZERO, Vec3::Y, Vec3::X, 5.0),
        ] {
            assert!(!have_one_side(
                (&given, Facing::Outward),
                (&other, Facing::Outward),
                extent
            ));
        }
        // One plane from two points of it: with the normals along each other the facings are equal, with the
        // normals against each other they differ, and the material lies below either way.
        let plane = |origin: Vec3, z: Vec3| Surface::Plane(Plane::new(frame(origin, z, z.any_perpendicular())));
        let up = plane(Vec3::new(0.0, 0.0, 2.0), Vec3::Z);
        let moved = plane(Vec3::new(4.0, -3.0, 2.0), Vec3::Z);
        let down = plane(Vec3::new(4.0, -3.0, 2.0), -Vec3::Z);
        assert!(have_one_side((&up, Facing::Outward), (&moved, Facing::Outward), extent));
        assert!(!have_one_side((&up, Facing::Outward), (&moved, Facing::Inward), extent));
        assert!(have_one_side((&up, Facing::Outward), (&down, Facing::Inward), extent));
        assert!(!have_one_side((&up, Facing::Outward), (&down, Facing::Outward), extent));
        let above = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
        assert!(!have_one_side(
            (&up, Facing::Outward),
            (&above, Facing::Outward),
            extent
        ));
        // A cone has no side: two cones are one where they are equal, not where their definitions make one cone.
        let cone = |origin: Vec3| Surface::Cone(pm_geometry::Cone::new(frame(origin, Vec3::Z, Vec3::X), 1.0, 0.5));
        assert!(have_one_side(
            (&cone(Vec3::ZERO), Facing::Outward),
            (&cone(Vec3::ZERO), Facing::Outward),
            extent
        ));
        assert!(with_side(&cone(Vec3::ZERO)).is_none());
    }

    #[test]
    fn the_two_pieces_of_the_side_of_a_column_turned_through_a_block_are_one_piece_still() {
        // A column of radius 5 along x through a block: its side is two faces of one cylinder, one on each side of the
        // block, each with an end, and the two are one piece. Both turned by 5° about the vertical through the middle
        // of the block: the skin gives each face its image for itself, and the two cylinders, one set of points, are
        // no longer equal. They are one piece still, and the solid is read by its sides.
        let mut world = World::new();
        let solid = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
        let frame = Frame::new(Vec3::new(-20.0, 20.0, 10.0), Vec3::X, Vec3::Y).expect("not parallel");
        let column = column_on(&mut world, 2, frame, 5.0, 80.0);
        let done = world.boolean(solid, &[column], BoolOp::Unite).expect("united");
        world.merge_faces_along(&done.edges);
        let body = done.bodies[0];
        name_all(&mut world);
        let round = |world: &World, body: BodyId| -> Vec<FaceId> {
            world
                .body(body)
                .faces()
                .filter(|face| matches!(face.surface(), Surface::Cylinder(_)))
                .map(|face| face.id())
                .collect()
        };
        let sizes = |world: &World, body: BodyId| {
            let mut sizes: Vec<usize> = pieces(world, body).iter().map(Vec::len).collect();
            sizes.sort_unstable();
            sizes
        };
        let both = round(&world, body);
        assert_eq!(both.len(), 2);
        assert_eq!(world.face(both[0]).surface(), world.face(both[1]).surface());
        assert_eq!(sizes(&world, body), vec![4, 6], "the column with both ends; the block");
        let turn = Transform::from_rotation_about(Vec3::new(20.0, 20.0, 10.0), Vec3::Z, 5.0 * PI / 180.0);
        let moved = world
            .move_faces(body, &both, &turn, 0.0, keep)
            .expect("the side turned")
            .expect("a result");
        let [turned] = moved[..] else {
            panic!("one solid");
        };
        name_all(&mut world);
        let after = round(&world, turned);
        assert_eq!(after.len(), 2);
        let (first, second) = (world.face(after[0]), world.face(after[1]));
        assert_ne!(first.surface(), second.surface(), "each face took its image for itself");
        assert_eq!(
            first
                .surface()
                .coincidence(second.surface(), LINEAR_RESOLUTION, || 100.0),
            Coincidence::Same
        );
        assert_eq!(sizes(&world, turned), vec![4, 6], "one piece still");
        let identity = images(&world, turned, &[], &FaceImage::identity());
        let read = image_as_union(&mut world, turned, &identity, &keep, Extent::Bounded).expect("read by its sides");
        let [image] = read[..] else {
            panic!("one solid");
        };
        assert!((volume(&world, image) - volume(&world, turned)).abs() < 1e-6);
    }

    #[test]
    fn a_column_turned_where_another_crosses_it_is_the_union_of_the_turned_column_and_the_other() {
        // The end of the column along x turned by 80° until its plane crosses the start: each piece is the intersection
        // of the sides of its faces, and the image is the union of the turned column, cut by both planes, with the
        // other. The general case: the column turned alone and united with the other.
        let mut world = World::new();
        let (body, end) = crossing_columns(&mut world);
        let moving = images(&world, body, &[end], &FaceImage::moved(turned(&world, end, -80.0)));
        let made = image_as_union(&mut world, body, &moving, &keep, Extent::Bounded).expect("the union of the pieces");
        for &one in &made {
            assert_valid(&mut world, one);
        }
        let got = census(&world, &made);

        let mut apart = World::new();
        let (along_x, along_y) = columns_apart(&mut apart);
        let end = end_at(&apart, along_x, 25.0);
        let alone = images(&apart, along_x, &[end], &FaceImage::moved(turned(&apart, end, -80.0)));
        let moved =
            image_as_union(&mut apart, along_x, &alone, &keep, Extent::Bounded).expect("the column turned alone");
        let general = united(&mut apart, &moved, along_y);
        assert_same_census(&got, &census(&apart, &general));
    }

    #[test]
    fn both_caps_of_half_a_torus_a_column_passes_through_close_its_ring_and_keep_the_column() {
        // The column of radius 4 along y through the tube of the half torus where it runs along x, from y = 12 to 48:
        // its side is two faces, inside and outside the ring. Both caps moved by 25 past the inner radius 20: the ring
        // closes around its axis, and the column stays. The general case: the half torus moved alone and united with
        // the column.
        let column_of = |world: &mut World| {
            let frame = Frame::new(Vec3::new(0.0, 12.0, 0.0), Vec3::Y, Vec3::Z).expect("not parallel");
            column_on(world, 4, frame, 4.0, 36.0)
        };
        let mut world = World::new();
        let (torus, _) = half_torus(&mut world);
        let column = column_of(&mut world);
        let done = world.boolean(torus, &[column], BoolOp::Unite).expect("united");
        world.merge_faces_along(&done.edges);
        let [body] = done.bodies[..] else {
            panic!("one solid, got {:?}", done.bodies);
        };
        assert_eq!(pieces(&world, body).len(), 2);
        let caps: Vec<FaceId> = world
            .body(body)
            .faces()
            .filter(|f| matches!(f.surface(), Surface::Plane(p) if p.frame().origin().y.abs() < 1e-9))
            .map(|f| f.id())
            .collect();
        assert_eq!(caps.len(), 2, "the caps of the half torus");
        let moving = images(&world, body, &caps, &FaceImage::offset(25.0));
        let made = image_as_union(&mut world, body, &moving, &keep, Extent::Bounded).expect("the union of the pieces");
        for &one in &made {
            assert_valid(&mut world, one);
        }
        let got = census(&world, &made);

        let mut apart = World::new();
        let (torus, caps) = half_torus(&mut apart);
        let alone = images(&apart, torus, &caps, &FaceImage::offset(25.0));
        let moved =
            image_as_union(&mut apart, torus, &alone, &keep, Extent::Bounded).expect("the half torus moved alone");
        let column = column_of(&mut apart);
        let general = united(&mut apart, &moved, column);
        assert_same_census(&got, &census(&apart, &general));
    }

    #[test]
    fn a_column_standing_in_a_block_is_not_read_as_a_union_of_sides() {
        // The column of radius 5 from z = 10 inside the block 40 × 40 × 20 up to 40: its start lies inside the block
        // and is no face, so the side of the column runs on to the bounds of the cube. Not taken; the cut across several
        // faces takes it.
        let mut world = World::new();
        let solid = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
        let frame = Frame::new(Vec3::new(20.0, 20.0, 10.0), Vec3::Z, Vec3::X).expect("not parallel");
        let column = column_on(&mut world, 2, frame, 5.0, 30.0);
        let done = world.boolean(solid, &[column], BoolOp::Unite).expect("united");
        world.merge_faces_along(&done.edges);
        let body = done.bodies[0];
        assert_eq!(pieces(&world, body).len(), 2);
        let identity = images(&world, body, &[], &FaceImage::identity());
        let before: Vec<BodyId> = world.bodies().iter().map(|(b, _)| b).collect();
        assert_eq!(
            image_as_union(&mut world, body, &identity, &keep, Extent::Bounded),
            None
        );
        assert_eq!(
            left_over(&world, &before),
            vec![],
            "nothing of the construction is left"
        );
    }

    #[test]
    fn a_plane_a_cylinder_a_sphere_and_a_ring_torus_have_sides_and_a_cone_and_a_spindle_torus_none() {
        let frame = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Z, Vec3::X).expect("not parallel");
        let with = [
            Surface::Plane(Plane::new(frame)),
            Surface::Cylinder(pm_geometry::Cylinder::new(frame, 4.0)),
            Surface::Sphere(pm_geometry::Sphere::new(frame, 4.0)),
            Surface::Torus(pm_geometry::Torus::new(frame, 10.0, 4.0)),
        ];
        for surface in &with {
            assert!(with_side(surface).is_some(), "{surface:?}");
        }
        let without = [
            Surface::Cone(pm_geometry::Cone::new(frame, 4.0, 0.3)),
            Surface::Torus(pm_geometry::Torus::new(frame, 4.0, 10.0)),
        ];
        for surface in &without {
            assert!(with_side(surface).is_none(), "{surface:?}");
        }
    }

    #[test]
    fn a_face_outside_the_side_of_another_of_its_piece_rules_the_reading_out_before_any_boolean() {
        // A block and a ball lie in the sides of their faces. The top of the foot of an L lies in front of the plane of
        // its leg; a block with a rounded edge has a blend, which has no side although its cylinder has one: neither
        // lies in its sides, and the general case agrees (the intersection of the sides is not the solid,
        // `image_as_union` takes neither).
        let mut world = World::new();
        let solid = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 10.0, 5.0));
        let round = ball(&mut world, 2, Vec3::new(4.0, -2.0, 1.0), 7.0);
        for body in [solid, round] {
            let faces: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
            assert!(lies_in_its_sides(&world, &faces, &[]));
        }
        let foot = block(&mut world, 3, Vec3::ZERO, Vec3::new(20.0, 10.0, 5.0));
        let leg = block(&mut world, 4, Vec3::ZERO, Vec3::new(5.0, 10.0, 20.0));
        let done = world.boolean(foot, &[leg], BoolOp::Unite).expect("the L");
        world.merge_faces_along(&done.edges);
        let l = done.bodies[0];
        let rounded = block(&mut world, 5, Vec3::ZERO, Vec3::new(20.0, 10.0, 5.0));
        name_all(&mut world);
        let edge =
            crate::blend_tests::edge_between(&world, rounded, Vec3::new(0.0, 0.0, 5.0), Vec3::new(20.0, 0.0, 5.0));
        crate::blend_tests::fillet(&mut world, rounded, &[(vec![edge], 2.0)]).expect("the edge rounded");
        let round = world
            .body(rounded)
            .faces()
            .find(|f| f.blend().is_some())
            .expect("the round");
        assert!(
            with_side(round.surface()).is_some(),
            "the cylinder of the round has a side"
        );
        assert!(side_of_face(round).is_none(), "the round has none");
        let beside = world
            .body(rounded)
            .faces()
            .find(|f| f.blend().is_none())
            .expect("a face of the block");
        assert!(side_of_face(beside).is_some());
        for body in [l, rounded] {
            let faces: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
            assert!(!lies_in_its_sides(&world, &faces, &[]));
            let identity = images(&world, body, &[], &FaceImage::identity());
            assert_eq!(
                image_as_union(&mut world, body, &identity, &keep, Extent::Bounded),
                None
            );
        }
    }

    /// The height of the narrow column of [`columns_on_one_bottom`].
    const NARROW_HEIGHT: f64 = 30.0;

    /// A column of radius 10 about the z axis, 20 high, and a column of radius 4 about the axis through (12, 0, 0),
    /// `narrow` high, both standing on the plane z = 0 and reaching into each other: apart, the wide one first.
    fn columns_on_one_bottom_apart(world: &mut World, narrow: f64) -> (BodyId, BodyId) {
        let wide = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let beside = Frame::new(Vec3::new(12.0, 0.0, 0.0), Vec3::Z, Vec3::X).expect("not parallel");
        (
            column_on(world, 1, wide, 10.0, 20.0),
            column_on(world, 2, beside, 4.0, narrow),
        )
    }

    /// The two columns of [`columns_on_one_bottom_apart`] united, the narrow one [`NARROW_HEIGHT`] high: their bottoms
    /// are one face, which both pieces have. The body, that bottom and the top of the narrow column.
    fn columns_on_one_bottom(world: &mut World) -> (BodyId, FaceId, FaceId) {
        let (wide, narrow) = columns_on_one_bottom_apart(world, NARROW_HEIGHT);
        let done = world.boolean(wide, &[narrow], BoolOp::Unite).expect("united");
        world.merge_faces_along(&done.edges);
        let [body] = done.bodies[..] else {
            panic!("one solid, got {:?}", done.bodies);
        };
        let plane_at = |z: f64| {
            world
                .body(body)
                .faces()
                .find(|f| matches!(f.surface(), Surface::Plane(p) if (p.frame().origin().z - z).abs() < 1e-9))
                .expect("a face on that plane")
                .id()
        };
        (body, plane_at(0.0), plane_at(NARROW_HEIGHT))
    }

    #[test]
    fn a_face_two_pieces_share_is_asked_where_it_bounds_each_of_them() {
        // Two columns standing on one plane: the bottom is one face of both pieces, and its inner point lies under one
        // of them only. Asked there, the other piece would not lie in its sides (the special case of a face of one
        // piece, wrong for a shared one); asked on an edge of the bottom with a face of the piece alone, each does.
        let mut world = World::new();
        let (body, bottom, _) = columns_on_one_bottom(&mut world);
        let pieces = pieces(&world, body);
        assert_eq!(pieces.len(), 2);
        assert!(
            pieces.iter().all(|piece| piece.contains(&bottom)),
            "both have the bottom"
        );
        let face = world.face(bottom);
        let inner = face.point(face.inner_point());
        let under = |piece: &[FaceId]| {
            piece.iter().all(|&f| match world.face(f).surface() {
                Surface::Cylinder(c) => {
                    let off = inner - c.frame().origin();
                    (off - c.frame().z() * off.dot(c.frame().z())).length() < c.radius()
                }
                _ => true,
            })
        };
        let held: Vec<bool> = pieces.iter().map(|piece| under(piece)).collect();
        assert!(
            held.contains(&false),
            "the inner point of the bottom lies under one column only"
        );
        for (piece, &held) in pieces.iter().zip(&held) {
            assert!(lies_in_its_sides(&world, piece, &[bottom]));
            assert_eq!(lies_in_its_sides(&world, piece, &[]), held, "asked at the inner point");
            let on_the_bottom = bounding_point(&world, bottom, piece, &[bottom]).expect("an edge with the column");
            assert!(on_the_bottom.z.abs() < 1e-9);
            assert!(piece.iter().any(|&f| match world.face(f).surface() {
                Surface::Cylinder(c) => {
                    let off = on_the_bottom - c.frame().origin();
                    ((off - c.frame().z() * off.dot(c.frame().z())).length() - c.radius()).abs() < 1e-9
                }
                _ => false,
            }));
        }
        // A shared face without an edge to a face of the piece alone is not asked: the top of the narrow column as a
        // piece with the bottom has no point of the bottom known to bound it.
        let top_alone: Vec<FaceId> = pieces
            .iter()
            .flatten()
            .copied()
            .filter(|&f| {
                f == bottom || matches!(world.face(f).surface(), Surface::Plane(p) if p.frame().origin().z > 25.0)
            })
            .collect();
        assert_eq!(bounding_point(&world, bottom, &top_alone, &[bottom]), None);
    }

    #[test]
    fn a_column_lowered_beside_another_on_one_bottom_is_the_union_of_the_two() {
        // The top of the narrow column moved down from 30 to 10, below the top of the wide one at 20: the edge between
        // the top of the wide column and the side of the narrow one is gone, and the narrow top meets the wide side
        // anew. The pieces share the bottom, whose inner point lies under one of them. The general case: the columns
        // built with the narrow one 10 high, united.
        let mut world = World::new();
        let (body, _, top) = columns_on_one_bottom(&mut world);
        let moving = images(&world, body, &[top], &FaceImage::offset(10.0 - NARROW_HEIGHT));
        let made = image_as_union(&mut world, body, &moving, &keep, Extent::Bounded).expect("the union of the pieces");
        for &one in &made {
            assert_valid(&mut world, one);
        }
        let got = census(&world, &made);

        let mut apart = World::new();
        let (wide, narrow) = columns_on_one_bottom_apart(&mut apart, 10.0);
        let general = united(&mut apart, &[wide], narrow);
        assert_same_census(&got, &census(&apart, &general));
    }

    /// The block between the planes x − y = `near` and 12, x + y = 14 and 30, z = 4 and 16: turned by 45° about z.
    fn turned_block(world: &mut World, near: f64) -> BodyId {
        // The corner where x − y = d and x + y = s.
        let corner = |d: f64, s: f64| Vec3::new((s + d) / 2.0, (s - d) / 2.0, 4.0);
        let c = [
            corner(near, 14.0),
            corner(12.0, 14.0),
            corner(12.0, 30.0),
            corner(near, 30.0),
        ];
        let loops = [ProfileLoop {
            segments: (0..4).map(|i| segment(c[i], c[(i + 1) % 4], i as u32 + 1)).collect(),
            corners: c.to_vec(),
        }];
        extruded(world, 2, 4.0, &loops, 12.0)
    }

    /// The block from the origin to (10, 10, 10) united with [`turned_block`], its near side at x − y = `near`. With
    /// −2 the corner (10, 10, 10) of the first block lies inside the turned one: the first block shows neither that
    /// corner nor its edge along z above 4.
    fn blocks_through_each_other(world: &mut World, near: f64) -> BodyId {
        let first = block(world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        let second = turned_block(world, near);
        let [body] = united(world, &[second], first)[..] else {
            panic!("one solid");
        };
        name_all(world);
        body
    }

    /// The face of `body` on the plane with the unit normal `normal` at the distance `at` from the origin along it.
    fn plane_face(world: &World, body: BodyId, normal: Vec3, at: f64) -> FaceId {
        world
            .body(body)
            .faces()
            .find(|face| {
                let uv = face.inner_point();
                matches!(face.surface(), Surface::Plane(_))
                    && (face.normal(uv) - normal).length() < 1e-9
                    && (face.point(uv).dot(normal) - at).abs() < 1e-9
            })
            .map(|face| face.id())
            .expect("a face on the plane")
    }

    /// The skin of `body` with `face` moved by `distance` along its normal and every other face in its place.
    fn skin_of(world: &mut World, body: BodyId, face: FaceId, distance: f64) -> Skin {
        let moving = images(world, body, &[face], &FaceImage::offset(distance));
        crate::skin::solid_skin(world, body, |face| moving[&face].clone(), keep)
            .expect("the skin holds")
            .expect("something is left")
    }

    /// The tray between the origin and (60, 30, 100), open towards +y, with two compartments along z, from 10 to 48
    /// and from 52 to 90: the floor of each at the height `floors` gives it, its walls at x = 10 and x = 50 up to
    /// y = 25, and a lip above them that narrows the opening to between x = 15 and x = 45 at the top. The wall between
    /// the two ends at y = 28, under the top, so that the lips run on over it and the edges of the two compartments
    /// hang together there. The walls of the two at x = 10 lie on one plane facing one side, as do those at x = 50
    /// and, at one height, the floors. A floor above y = 25 lies between the lips, and its compartment has no walls.
    fn tray(world: &mut World, floors: [f64; 2]) -> BodyId {
        let whole = block(world, 1, Vec3::ZERO, Vec3::new(60.0, 30.0, 100.0));
        // The space over the wall between the two is that of a compartment with its floor on the wall.
        let spaces = [(10.0, 38.0, floors[0]), (52.0, 38.0, floors[1]), (47.0, 6.0, 28.0)];
        let tools: Vec<BodyId> = spaces
            .into_iter()
            .zip(2..)
            .map(|((z, length, floor), n)| {
                let at = |x: f64, y: f64| Vec3::new(x, y, z);
                // The section of the space, counterclockwise about z, on beyond the top of the block.
                let above = [at(45.0, 30.0), at(45.0, 35.0), at(15.0, 35.0), at(15.0, 30.0)];
                let mut c = if floor < 25.0 {
                    vec![at(10.0, floor), at(50.0, floor), at(50.0, 25.0)]
                } else {
                    vec![at(floor - 15.0, floor), at(75.0 - floor, floor)]
                };
                c.extend(above);
                if floor < 25.0 {
                    c.push(at(10.0, 25.0));
                }
                let loops = [ProfileLoop {
                    segments: (0..c.len())
                        .map(|i| segment(c[i], c[(i + 1) % c.len()], i as u32 + 1))
                        .collect(),
                    corners: c.clone(),
                }];
                extruded(world, n, z, &loops, length)
            })
            .collect();
        let done = world
            .boolean(whole, &tools, BoolOp::Subtract)
            .expect("two compartments");
        world.merge_faces_along(&done.edges);
        name_all(world);
        done.bodies[0]
    }

    /// The face of the tray on the plane with the unit normal `normal` at the distance `at` from the origin along it,
    /// in the first compartment (`first`) or in the second.
    fn of_compartment(world: &World, body: BodyId, normal: Vec3, at: f64, first: bool) -> FaceId {
        world
            .body(body)
            .faces()
            .find(|face| {
                let uv = face.inner_point();
                (face.normal(uv) - normal).length() < 1e-9
                    && (face.point(uv).dot(normal) - at).abs() < 1e-9
                    && (face.point(uv).z < 50.0) == first
            })
            .map(|face| face.id())
            .expect("a face of the compartment")
    }

    #[test]
    fn a_floor_raised_past_its_walls_is_held_to_the_sides_of_no_piece_it_has_left() {
        // The floor of the first compartment raised from y = 10 to y = 27, past the tops of its walls at y = 25: the
        // walls keep no region, and the floor meets the lips. A corner of the floor lay on the wall x = 10, one side
        // with the wall of the second compartment on the same plane; its image lies on the lip at x = 12, in front of
        // that plane, and on no face of that piece. The two floors were one side as well and are two now: their piece
        // is not read by its sides under these images. Nothing was hidden and nothing is uncovered: the skin is the
        // tray built so.
        let mut world = World::new();
        let body = tray(&mut world, [10.0, 10.0]);
        let [floor, other_floor] = [true, false].map(|first| of_compartment(&world, body, Vec3::Y, 10.0, first));
        let [wall, other_wall] = [true, false].map(|first| of_compartment(&world, body, Vec3::X, 10.0, first));
        let pieces = piece_sets(&world, body);
        let piece_of = |a: FaceId, b: FaceId| {
            pieces
                .iter()
                .find(|piece| piece.contains(&a) && piece.contains(&b))
                .expect("two faces on one surface facing one side are of one piece")
        };
        let skin = skin_of(&mut world, body, floor, 17.0);
        let image_of: BTreeMap<FaceId, FaceId> = skin.faces.iter().copied().collect();
        assert!(!image_of.contains_key(&wall), "the wall keeps no region");
        assert!(keeps_its_sides(&world, piece_of(wall, other_wall), &image_of));
        assert!(!keeps_its_sides(&world, piece_of(floor, other_floor), &image_of));
        assert_eq!(outgrown(&world, body, &skin, &pieces), None);
        assert_eq!(not_the_union(&world, body, &skin), None);
        assert_valid(&mut world, skin.body);
        let got = census(&world, &[skin.body]);

        let mut anew = World::new();
        let general = tray(&mut anew, [27.0, 10.0]);
        assert_same_census(&got, &census(&anew, &[general]));
    }

    #[test]
    fn a_side_of_a_piece_in_two_parts_is_one_side_while_both_have_one_image() {
        // The floor of the first compartment raised by 5, its walls staying: the two floors, one side of their piece
        // in the solid, are two sides. With both floors raised alike the side keeps one image.
        let mut world = World::new();
        let body = tray(&mut world, [10.0, 10.0]);
        let [floor, other_floor] = [true, false].map(|first| of_compartment(&world, body, Vec3::Y, 10.0, first));
        let pieces = piece_sets(&world, body);
        let piece = pieces
            .iter()
            .find(|piece| piece.contains(&floor) && piece.contains(&other_floor))
            .expect("the two floors are of one piece");
        for (moved, kept) in [(vec![floor], false), (vec![floor, other_floor], true)] {
            let moving = images(&world, body, &moved, &FaceImage::offset(5.0));
            let skin = crate::skin::solid_skin(&mut world, body, |face| moving[&face].clone(), keep)
                .expect("the skin holds")
                .expect("something is left");
            let image_of: BTreeMap<FaceId, FaceId> = skin.faces.iter().copied().collect();
            assert_eq!(keeps_its_sides(&world, piece, &image_of), kept, "{moved:?}");
            assert_eq!(outgrown(&world, body, &skin, &pieces), None, "{moved:?}");
            world.remove_body(skin.body);
        }
    }

    /// The block from the origin to (40, 40, 20) united with the ball of radius 12 about (20, 20, 14): the ball shows
    /// a cap above the top of the block, around a ring without vertices, and hides the rest inside the block, where
    /// it reaches from x = 8 to x = 32 at the height of its centre.
    fn block_with_a_ball_in_it(world: &mut World, from_x: f64) -> BodyId {
        let whole = block(world, 1, Vec3::new(from_x, 0.0, 0.0), Vec3::new(40.0, 40.0, 20.0));
        let inside = ball(world, 2, Vec3::new(20.0, 20.0, 14.0), 12.0);
        let [body] = united(world, &[inside], whole)[..] else {
            panic!("one solid");
        };
        name_all(world);
        body
    }

    #[test]
    fn a_skin_that_uncovers_what_no_single_cell_shows_is_told_by_the_union_of_the_pieces() {
        // The side x = 0 of the block moved in to x = 9: past the ball inside, which reaches to x = 8, and short of
        // the ring where the ball leaves the top, which reaches to x = 9.6. In the union of the pieces a small cap of
        // the ball stands out of the moved side, an island in the middle of that face. No vertex of the solid moves
        // past anything, no edge changes its kind, and the block has no corner inside the ball: the cells asked one
        // by one show nothing, and the skin, a valid solid, is the block cut back with the ball cut off flush. The
        // union of the pieces of the sides of the images tells it: the ball does not lie in the skin.
        let mut world = World::new();
        let body = block_with_a_ball_in_it(&mut world, 0.0);
        let side = plane_face(&world, body, -Vec3::X, 0.0);
        let sphere = world
            .body(body)
            .faces()
            .find(|face| matches!(face.surface(), Surface::Sphere(_)))
            .expect("the cap of the ball")
            .id();
        let moving = images(&world, body, &[side], &FaceImage::offset(-9.0));
        let skin = skin_of(&mut world, body, side, -9.0);
        assert_valid(&mut world, skin.body);
        assert_eq!(not_the_union(&world, body, &skin), None);
        assert_eq!(
            skin_left_the_union(&mut world, body, &moving, skin.body, &keep),
            Some((side, sphere))
        );
        let cut_flush = volume(&world, skin.body);
        world.remove_body(skin.body);
        // The image of the solid by its pieces is the block from x = 9 united with the whole ball.
        let made = image_as_union(&mut world, body, &moving, &keep, Extent::Bounded).expect("a union of pieces");
        let mut anew = World::new();
        let general = block_with_a_ball_in_it(&mut anew, 9.0);
        assert_same_census(&census(&world, &made), &census(&anew, &[general]));
        // What stands out of the side: the cap of the ball beyond x = 9, of height 1.
        let cap = PI * (12.0 - 1.0 / 3.0);
        assert!((volume(&world, made[0]) - cut_flush - cap).abs() < 1e-6, "{cut_flush}");
    }

    #[test]
    fn a_skin_that_keeps_what_the_solid_hides_is_the_union_of_the_pieces() {
        // The same side moved in to x = 5, short of the ball: nothing comes out, and the skin is the image. The
        // special case against the general one: the union of the pieces of the sides of the images is the same solid.
        let mut world = World::new();
        let body = block_with_a_ball_in_it(&mut world, 0.0);
        let side = plane_face(&world, body, -Vec3::X, 0.0);
        let moving = images(&world, body, &[side], &FaceImage::offset(-5.0));
        let skin = skin_of(&mut world, body, side, -5.0);
        assert_eq!(not_the_union(&world, body, &skin), None);
        assert_eq!(skin_left_the_union(&mut world, body, &moving, skin.body, &keep), None);
        let made = image_as_union(&mut world, body, &moving, &keep, Extent::Bounded).expect("a union of pieces");
        assert_same_census(&census(&world, &made), &census(&world, &[skin.body]));
    }

    #[test]
    fn a_solid_of_one_piece_or_without_a_reading_by_its_sides_is_not_asked_of_a_union() {
        // A block alone is one piece, which hides nothing. The tray of two compartments has pieces that do not lie in
        // their own sides: its walls face each other across the space they bound.
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
        name_all(&mut world);
        let side = plane_face(&world, body, -Vec3::X, 0.0);
        let moving = images(&world, body, &[side], &FaceImage::offset(-5.0));
        let skin = skin_of(&mut world, body, side, -5.0);
        let before: Vec<BodyId> = world.bodies().iter().map(|(b, _)| b).collect();
        assert_eq!(skin_left_the_union(&mut world, body, &moving, skin.body, &keep), None);
        assert_eq!(
            left_over(&world, &before),
            vec![],
            "nothing of the construction is left"
        );

        let mut world = World::new();
        let body = tray(&mut world, [10.0, 10.0]);
        let floor = of_compartment(&world, body, Vec3::Y, 10.0, true);
        let moving = images(&world, body, &[floor], &FaceImage::offset(5.0));
        assert!(UnionReading::of(&world, body, &moving, &keep).is_none());
        let skin = skin_of(&mut world, body, floor, 5.0);
        assert_eq!(skin_left_the_union(&mut world, body, &moving, skin.body, &keep), None);
    }

    /// The faces of `body` on a cylinder.
    fn on_a_cylinder(world: &World, body: BodyId) -> Vec<FaceId> {
        world
            .body(body)
            .faces()
            .filter(|face| matches!(face.surface(), Surface::Cylinder(_)))
            .map(|face| face.id())
            .collect()
    }

    #[test]
    fn a_column_whose_side_the_distance_uses_up_is_gone_and_its_block_is_left() {
        // The block from the origin to (40, 40, 20) with the column of radius 8 about the line along z through
        // (20, 20), from z = −10 to z = 30, through it: the side of the column shows above and below the block, two
        // faces of one side. Offset inwards by 9, more than its radius, its image has no surface; its inside is
        // nothing, so nothing is left of the column, and the image is the block alone. One of the two faces offset
        // alone would leave one side with two images: no reading.
        let mut world = World::new();
        let whole = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
        let frame = Frame::new(Vec3::new(20.0, 20.0, -10.0), Vec3::Z, Vec3::X).expect("not parallel");
        let through = column_on(&mut world, 2, frame, 8.0, 40.0);
        let [body] = united(&mut world, &[through], whole)[..] else {
            panic!("one solid");
        };
        name_all(&mut world);
        let side = on_a_cylinder(&world, body);
        assert_eq!(side.len(), 2);
        let alone = images(&world, body, &side[..1], &FaceImage::offset(-9.0));
        assert!(UnionReading::of(&world, body, &alone, &keep).is_none());
        let both = images(&world, body, &side, &FaceImage::offset(-9.0));
        let made = image_as_union(&mut world, body, &both, &keep, Extent::Bounded).expect("a union of pieces");
        let [one] = made[..] else {
            panic!("one solid, got {made:?}");
        };
        assert_valid(&mut world, one);
        assert_eq!(counts(&world, one), (6, 12, 8));
        assert!((volume(&world, one) - 40.0 * 40.0 * 20.0).abs() < 1e-6);
        // Against the general case: inwards by 3 the column of radius 5 is left, through the block.
        let narrower = images(&world, body, &side, &FaceImage::offset(-3.0));
        let made = image_as_union(&mut world, body, &narrower, &keep, Extent::Bounded).expect("a union of pieces");
        let by_hand = 40.0 * 40.0 * 20.0 + PI * 25.0 * 20.0;
        assert!(
            (volume(&world, made[0]) - by_hand).abs() < 1e-6,
            "{}",
            volume(&world, made[0])
        );
    }

    #[test]
    fn a_hole_whose_wall_the_distance_uses_up_bounds_its_solid_no_more() {
        // The block 40 × 30 × 20 with a hole of radius 5 along z. Its wall faces its axis; moved along its normal by
        // 6, more than its radius, the hole has closed: the outside of nothing is the whole space. Through the block
        // the wall is a side of the one piece and is left out of its sides; ending in the block at z = 10 it is, with
        // its floor, a piece cut out, of which nothing is left. Either way the image is the block.
        for (from, height) in [(-5.0, 30.0), (10.0, 20.0)] {
            let mut world = World::new();
            let whole = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 30.0, 20.0));
            let frame = Frame::new(Vec3::new(20.0, 15.0, from), Vec3::Z, Vec3::X).expect("not parallel");
            let tool = column_on(&mut world, 2, frame, 5.0, height);
            let done = world.boolean(whole, &[tool], BoolOp::Subtract).expect("a hole");
            world.merge_faces_along(&done.edges);
            let body = done.bodies[0];
            let wall = on_a_cylinder(&world, body);
            let closing = images(&world, body, &wall, &FaceImage::offset(6.0));
            let through = from < 0.0;
            let made = if through {
                image_as_union(&mut world, body, &closing, &keep, Extent::Bounded)
            } else {
                image_less_cuts(&mut world, body, &closing, &keep, Extent::Bounded)
            }
            .expect("read by its sides");
            let [one] = made[..] else {
                panic!("one solid, got {made:?}");
            };
            assert_valid(&mut world, one);
            assert_eq!(counts(&world, one), (6, 12, 8), "from {from}");
            assert!((volume(&world, one) - 40.0 * 30.0 * 20.0).abs() < 1e-6, "from {from}");
        }
    }

    /// The lower block and a bar across its top, leaving two disjoint pieces of the top.
    fn block_under_bar(world: &mut World, height: f64) -> BodyId {
        let low = block(world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, height));
        let bar = block(world, 2, Vec3::new(-10.0, 15.0, 5.0), Vec3::new(50.0, 25.0, 20.0));
        let [body] = united(world, &[bar], low)[..] else {
            panic!("one solid");
        };
        name_all(world);
        body
    }

    /// The two parts of the top of the lower block.
    fn tops_under_bar(world: &World, body: BodyId, height: f64) -> Vec<FaceId> {
        let tops: Vec<FaceId> = world
            .body(body)
            .faces()
            .filter(|face| {
                let uv = face.inner_point();
                (face.normal(uv) - Vec3::Z).length() < 1e-9 && (face.point(uv).z - height).abs() < 1e-9
            })
            .map(|face| face.id())
            .collect();
        assert_eq!(tops.len(), 2);
        tops
    }

    #[test]
    fn separate_faces_of_one_side_retain_their_names_when_stationary_or_raised_together() {
        let mut world = World::new();
        let body = block_under_bar(&mut world, 10.0);
        let tops = tops_under_bar(&world, body, 10.0);
        let front = |world: &World, id| {
            let face = world.face(id);
            face.point(face.inner_point()).y < 15.0
        };
        // Name the two parts individually, as when a subsequent operation singles out one rim.
        for &id in &tops {
            let label = if front(&world, id) { 1 } else { 2 };
            world.face_mut(id).set_name(Name::numbered(None, Token::Side, label));
        }
        for lift in [0.0, 2.0] {
            let moving = images(&world, body, &tops, &FaceImage::offset(lift));
            let made = image_as_union(&mut world, body, &moving, &keep, Extent::Bounded).expect("a union");
            assert_eq!(made.len(), 1);
            for id in tops_under_bar(&world, made[0], 10.0 + lift) {
                let label = if front(&world, id) { 1 } else { 2 };
                assert_eq!(world.face(id).name(), &Name::numbered(None, Token::Side, label));
            }
        }
    }

    #[test]
    fn a_side_in_two_parts_of_which_one_moves_alone_has_no_reading_by_the_sides() {
        // The block from the origin to (40, 40, 10) with a bar across its top, from (−10, 15, 5) to (50, 25, 20): the
        // top of the block is in two parts, one side of it. Both raised by 2, the block is 12 high under the bar.
        // One raised alone, the block would have two tops: the intersection of its sides would keep the lower one and
        // lose the motion, so the solid is not read by its sides under these images.
        let mut world = World::new();
        let body = block_under_bar(&mut world, 10.0);
        let tops = tops_under_bar(&world, body, 10.0);
        let alone = images(&world, body, &tops[..1], &FaceImage::offset(2.0));
        assert!(UnionReading::of(&world, body, &alone, &keep).is_none());
        assert_eq!(image_as_union(&mut world, body, &alone, &keep, Extent::Bounded), None);
        let both = images(&world, body, &tops, &FaceImage::offset(2.0));
        let made = image_as_union(&mut world, body, &both, &keep, Extent::Bounded).expect("a union of pieces");
        let mut anew = World::new();
        let general = block_under_bar(&mut anew, 12.0);
        assert_same_census(&census(&world, &made), &census(&anew, &[general]));
    }

    #[test]
    fn a_side_moved_in_short_of_a_hidden_corner_keeps_the_vertices_of_the_cut_within_their_sides() {
        // The near side of the turned block moved in from x − y = −2 to −0.5: the corner of the first block, where
        // x − y = 0, stays inside the turned one. The skin is the image: the two blocks united, built anew.
        let away = Vec3::new(-1.0, 1.0, 0.0) * (1.0 / sqrt(2.0));
        let mut world = World::new();
        let body = blocks_through_each_other(&mut world, -2.0);
        let near = plane_face(&world, body, away, sqrt(2.0));
        let skin = skin_of(&mut world, body, near, -1.5 / sqrt(2.0));
        assert_eq!(outgrown(&world, body, &skin, &piece_sets(&world, body)), None);
        assert_eq!(not_the_union(&world, body, &skin), None);
        assert_valid(&mut world, skin.body);
        let got = census(&world, &[skin.body]);

        let mut anew = World::new();
        let general = blocks_through_each_other(&mut anew, -0.5);
        assert_same_census(&got, &census(&anew, &[general]));
    }

    #[test]
    fn a_side_moved_in_past_a_hidden_corner_puts_a_vertex_of_the_cut_beyond_the_face_that_ends_its_piece() {
        // The near side moved in to x − y = 3, past the corner of the first block. The skin keeps the topology: the
        // vertex of the face y = 10 of the first block with the near side and the bottom of the turned block, at
        // (8, 10, 4), goes along y = 10 to (13, 10, 4), beyond the face x = 10 that ends the first block there. The
        // skin passes the full check and is too large; the solid is the two blocks united, built anew.
        let away = Vec3::new(-1.0, 1.0, 0.0) * (1.0 / sqrt(2.0));
        let mut world = World::new();
        let body = blocks_through_each_other(&mut world, -2.0);
        let near = plane_face(&world, body, away, sqrt(2.0));
        let [right, back, top] = [(Vec3::X, 10.0), (Vec3::Y, 10.0), (Vec3::Z, 10.0)]
            .map(|(normal, at)| plane_face(&world, body, normal, at));
        let skin = skin_of(&mut world, body, near, -5.0 / sqrt(2.0));
        let (beside, ending) =
            outgrown(&world, body, &skin, &piece_sets(&world, body)).expect("a vertex beyond its piece");
        assert_eq!(not_the_union(&world, body, &skin), Some((beside, ending)));
        assert_eq!(ending, right);
        assert!(beside == back || beside == top, "{beside:?}");
        assert_valid(&mut world, skin.body);
        let too_large = volume(&world, skin.body);
        world.remove_body(skin.body);

        let made = world
            .local_operation(body, &[near], |_| FaceImage::offset(-5.0 / sqrt(2.0)), keep)
            .expect("the blocks united");
        for &one in &made {
            assert_valid(&mut world, one);
        }
        let got = census(&world, &made);
        let mut anew = World::new();
        let general = blocks_through_each_other(&mut anew, 3.0);
        assert_same_census(&got, &census(&anew, &[general]));
        assert!(too_large > got[0].3 + 1.0, "{too_large} against {got:?}");
    }

    /// A plate of 20 × 10 × 2 with a step up to 5 over x from 0 to 8, and a block from (4, `front`, 1) to (14, 7, 9)
    /// across the step. Returns the solid.
    fn block_across_a_step(world: &mut World, front: f64) -> BodyId {
        let low = block(world, 1, Vec3::ZERO, Vec3::new(20.0, 10.0, 2.0));
        let high = block(world, 2, Vec3::ZERO, Vec3::new(8.0, 10.0, 5.0));
        let across = block(world, 3, Vec3::new(4.0, front, 1.0), Vec3::new(14.0, 7.0, 9.0));
        let [plate] = united(world, &[high], low)[..] else {
            panic!("one plate");
        };
        let [body] = united(world, &[across], plate)[..] else {
            panic!("one solid");
        };
        name_all(world);
        body
    }

    #[test]
    fn a_vertex_outside_the_side_of_a_face_of_its_piece_in_the_solid_is_not_held_to_it() {
        // The stepped plate is one piece and not the intersection of the sides of its faces: the upper level lies
        // outside the side of the lower top, the lower level outside the side of the wall of the step. The front of
        // the block moved out from y = 3 to 2 moves vertices of the cut on both levels, each outside such a side
        // before and after. The skin is the image.
        let mut world = World::new();
        let body = block_across_a_step(&mut world, 3.0);
        let front = plane_face(&world, body, -Vec3::Y, -3.0);
        let low_top = world
            .body(body)
            .faces()
            .find(|face| {
                let uv = face.inner_point();
                (face.normal(uv) - Vec3::Z).length() < 1e-9 && (face.point(uv).z - 2.0).abs() < 1e-9
            })
            .expect("the lower top");
        let on_high = world
            .body(body)
            .vertices()
            .find(|vertex| vertex.point().coincides(Vec3::new(4.0, 3.0, 5.0), 1e-9))
            .expect("the vertex of the cut on the upper level");
        assert_eq!(against_side(low_top, on_high), Some(Comparison::Greater));

        let skin = skin_of(&mut world, body, front, 1.0);
        assert_eq!(outgrown(&world, body, &skin, &piece_sets(&world, body)), None);
        assert_eq!(not_the_union(&world, body, &skin), None);
        assert_valid(&mut world, skin.body);
        let got = census(&world, &[skin.body]);
        let mut anew = World::new();
        let general = block_across_a_step(&mut anew, 2.0);
        assert_same_census(&got, &census(&anew, &[general]));
    }

    /// The block from (−22, −18, −16) to (22, 18, 16) with a column of radius 9 along x from x = −22 over 60, its axis
    /// at y = 17 and z = 3: the column lies in the block and out of its side y = 18, and its start is one face with the
    /// side x = −22 of the block. The bottom of the block lies on z = −16 − `slope` · x. Built of the two apart.
    fn block_with_a_flush_column(world: &mut World, slope: f64) -> BodyId {
        let (low, high) = (-16.0 + 22.0 * slope, -16.0 - 22.0 * slope);
        let c = [
            Vec3::new(-22.0, -18.0, 16.0),
            Vec3::new(22.0, -18.0, 16.0),
            Vec3::new(22.0, -18.0, high),
            Vec3::new(-22.0, -18.0, low),
        ];
        let loops = [ProfileLoop {
            segments: (0..4).map(|i| segment(c[i], c[(i + 1) % 4], i as u32 + 1)).collect(),
            corners: c.to_vec(),
        }];
        let front = Frame::new(Vec3::new(0.0, -18.0, 0.0), Vec3::Y, Vec3::Z).expect("not parallel");
        let block = extruded_from(world, 1, front, &loops, 36.0);
        let along = Frame::new(Vec3::new(-22.0, 17.0, 3.0), Vec3::X, Vec3::Y).expect("not parallel");
        let column = column_on(world, 2, along, 9.0, 60.0);
        let [body] = united(world, &[column], block)[..] else {
            panic!("one solid");
        };
        name_all(world);
        body
    }

    /// The skin of the block with a flush column with its bottom turned up about the line x = 0 in it until it lies on
    /// z = −16 − `slope` · x, the solid, its bottom and the side of its column.
    fn bottom_turned(world: &mut World, slope: f64) -> (Skin, BodyId, FaceId, FaceId) {
        let body = block_with_a_flush_column(world, 0.0);
        let bottom = plane_face(world, body, -Vec3::Z, 16.0);
        let side = world
            .body(body)
            .faces()
            .find(|face| matches!(face.surface(), Surface::Cylinder(_)))
            .expect("the side of the column")
            .id();
        let turn = Transform::from_rotation_about(Vec3::new(0.0, 0.0, -16.0), Vec3::Y, atan(slope));
        let face = world.face(bottom);
        let plane = face
            .surface()
            .set_image(&turn, face.inner_point())
            .expect("a plane turns")
            .surface;
        let moving = images(world, body, &[bottom], &FaceImage::moved(plane));
        let skin = crate::skin::solid_skin(world, body, |face| moving[&face].clone(), keep)
            .expect("the skin holds")
            .expect("something is left");
        (skin, body, bottom, side)
    }

    #[test]
    fn a_face_of_one_piece_that_trims_another_meets_it_along_a_convex_edge() {
        // The bottom turned up by 45°, onto z = −16 − x: at the side x = −22 it lies at z = 6, above the lowest line
        // of the column at z = −6. The edge between that side and the face y = 18 of the block below the column
        // collapses, and the skin lets the bottom grow on until it meets the column and trims it: a convex edge
        // between the bottom, which bounds the block alone, and the side of the column. The solid is the block cut by
        // the turned bottom united with the whole column.
        let mut world = World::new();
        let (skin, body, bottom, side) = bottom_turned(&mut world, 1.0);
        let pieces = piece_sets(&world, body);
        assert_eq!(pieces.len(), 2, "{pieces:?}");
        let met = met_convexly(&world, &skin, &pieces).expect("a convex edge between two pieces");
        assert!(met == (bottom, side) || met == (side, bottom), "{met:?}");
        assert_eq!(not_the_union(&world, body, &skin), Some(met));
        assert_valid(&mut world, skin.body);
        let too_small = volume(&world, skin.body);
        world.remove_body(skin.body);

        let turn = Transform::from_rotation_about(Vec3::new(0.0, 0.0, -16.0), Vec3::Y, atan(1.0));
        let made = world
            .move_faces(body, &[bottom], &turn, 0.0, keep)
            .expect("the block cut and the column whole")
            .expect("it moves");
        for &one in &made {
            assert_valid(&mut world, one);
        }
        let got = census(&world, &made);
        let mut anew = World::new();
        let general = block_with_a_flush_column(&mut anew, 1.0);
        assert_same_census(&got, &census(&anew, &[general]));
        assert!(too_small < got[0].3 - 1.0, "{too_small} against {got:?}");
    }

    #[test]
    fn a_face_turned_short_of_another_piece_meets_no_face_of_it() {
        // The bottom turned up by the slope 0.4: at the side x = −22 it lies at z = −7.2, below the lowest line of the
        // column. No face of the block meets the column anew, and the skin is the image.
        let mut world = World::new();
        let (skin, body, ..) = bottom_turned(&mut world, 0.4);
        assert_eq!(met_convexly(&world, &skin, &piece_sets(&world, body)), None);
        assert_eq!(not_the_union(&world, body, &skin), None);
        assert_valid(&mut world, skin.body);
        let got = census(&world, &[skin.body]);
        let mut anew = World::new();
        let general = block_with_a_flush_column(&mut anew, 0.4);
        assert_same_census(&got, &census(&anew, &[general]));
    }

    #[test]
    fn one_piece_has_no_other_to_meet() {
        // The block across the step of a plate is a piece of its own, the stepped plate another; a block alone is one
        // piece, and no edge of its skin is asked.
        let mut world = World::new();
        let alone = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        name_all(&mut world);
        let top = plane_face(&world, alone, Vec3::Z, 10.0);
        let skin = skin_of(&mut world, alone, top, 2.0);
        let pieces = piece_sets(&world, alone);
        assert_eq!(pieces.len(), 1);
        assert_eq!(met_convexly(&world, &skin, &pieces), None);
    }

    /// A square bar along y from 10 to 20, turned by 45° about its axis so that an edge of it points down: between
    /// the planes x + z = 17 and 33 and x − z = −3 and `right`. With `right` = 13 its lowest edge lies at x = 15 and
    /// z = 2.
    fn bar_on_edge(world: &mut World, right: f64) -> BodyId {
        // The corner where x + z = s and x − z = d, on the plane y = 10.
        let corner = |s: f64, d: f64| Vec3::new((s + d) / 2.0, 10.0, (s - d) / 2.0);
        let c = [
            corner(17.0, right),
            corner(17.0, -3.0),
            corner(33.0, -3.0),
            corner(33.0, right),
        ];
        let loops = [ProfileLoop {
            segments: (0..4).map(|i| segment(c[i], c[(i + 1) % 4], i as u32 + 1)).collect(),
            corners: c.to_vec(),
        }];
        let front = Frame::new(Vec3::new(0.0, 10.0, 0.0), Vec3::Y, Vec3::Z).expect("not parallel");
        extruded_from(world, 2, front, &loops, 10.0)
    }

    /// The plate from the origin to (30, 30, 4) with [`bar_on_edge`] dipping into its top: the lowest edge of the bar
    /// and the two corners at its ends lie inside the plate, and the bar leaves the plate through its top alone.
    fn bar_dipping_into_a_plate(world: &mut World, right: f64) -> BodyId {
        let plate = block(world, 1, Vec3::ZERO, Vec3::new(30.0, 30.0, 4.0));
        let bar = bar_on_edge(world, right);
        let [body] = united(world, &[bar], plate)[..] else {
            panic!("one solid");
        };
        name_all(world);
        body
    }

    /// The face of the bar on the plane x − z = 13, which faces down and towards +x.
    fn lower_right(world: &World, body: BodyId) -> FaceId {
        plane_face(
            world,
            body,
            Vec3::new(1.0, 0.0, -1.0) * (1.0 / sqrt(2.0)),
            13.0 / sqrt(2.0),
        )
    }

    #[test]
    fn a_corner_moved_within_the_piece_that_hides_it_stays_hidden() {
        // The lower right face of the bar moved out from x − z = 13 to 15: the lowest edge of the bar goes to x = 16
        // and z = 1, still inside the plate. The skin is the image.
        let mut world = World::new();
        let body = bar_dipping_into_a_plate(&mut world, 13.0);
        let face = lower_right(&world, body);
        let skin = skin_of(&mut world, body, face, 2.0 / sqrt(2.0));
        assert_eq!(uncovered_corner(&world, &skin, &piece_sets(&world, body)), None);
        assert_eq!(not_the_union(&world, body, &skin), None);
        assert_valid(&mut world, skin.body);
        let got = census(&world, &[skin.body]);
        let mut anew = World::new();
        let general = bar_dipping_into_a_plate(&mut anew, 15.0);
        assert_same_census(&got, &census(&anew, &[general]));
    }

    #[test]
    fn a_corner_moved_out_of_the_piece_that_hides_it_is_no_vertex_of_the_skin() {
        // The face moved out to x − z = 19: the lowest edge of the bar goes to x = 18 and z = −1, below the plate, and
        // its two ends with it. They are corners of the bar on the moved face, the solid shows neither, and the plate
        // no longer holds them: the bar comes out through the bottom of the plate, which it did not touch. The skin
        // moves the foot of the bar on the top and nothing else; it is 10 short, a prism of 2 × 1 / 2 over 10.
        let mut world = World::new();
        let body = bar_dipping_into_a_plate(&mut world, 13.0);
        let face = lower_right(&world, body);
        let lower_left = plane_face(
            &world,
            body,
            Vec3::new(-1.0, 0.0, -1.0) * (1.0 / sqrt(2.0)),
            -17.0 / sqrt(2.0),
        );
        let ends = [(-Vec3::Y, -10.0), (Vec3::Y, 20.0)].map(|(normal, at)| plane_face(&world, body, normal, at));
        let skin = skin_of(&mut world, body, face, 6.0 / sqrt(2.0));
        let pieces = piece_sets(&world, body);
        assert_eq!(outgrown(&world, body, &skin, &pieces), None);
        assert_eq!(met_convexly(&world, &skin, &pieces), None);
        let (moved, other) = uncovered_corner(&world, &skin, &pieces).expect("a corner out of the plate");
        assert_eq!(moved, face);
        assert!(other == lower_left || ends.contains(&other), "{other:?}");
        assert_eq!(not_the_union(&world, body, &skin), Some((moved, other)));
        assert_valid(&mut world, skin.body);
        let short = volume(&world, skin.body);
        world.remove_body(skin.body);

        let made = world
            .local_operation(body, &[face], |_| FaceImage::offset(6.0 / sqrt(2.0)), keep)
            .expect("the bar through the plate");
        for &one in &made {
            assert_valid(&mut world, one);
        }
        let got = census(&world, &made);
        let mut anew = World::new();
        let general = bar_dipping_into_a_plate(&mut anew, 19.0);
        assert_same_census(&got, &census(&anew, &[general]));
        assert!((got[0].3 - short - 10.0).abs() < 1e-6, "{short} against {got:?}");
    }

    #[test]
    fn a_corner_beside_a_piece_that_does_not_lie_in_its_own_sides_is_not_asked() {
        // The bar dips into a stepped plate, whose upper level lies outside the side of its lower top: what the plate
        // holds is not told by the sides of its faces, and a corner of the bar is not asked against it.
        let mut world = World::new();
        let low = block(&mut world, 1, Vec3::ZERO, Vec3::new(30.0, 30.0, 4.0));
        let high = block(&mut world, 3, Vec3::new(0.0, 0.0, 0.0), Vec3::new(5.0, 30.0, 8.0));
        let bar = bar_on_edge(&mut world, 13.0);
        let [plate] = united(&mut world, &[high], low)[..] else {
            panic!("one plate");
        };
        let [body] = united(&mut world, &[bar], plate)[..] else {
            panic!("one solid");
        };
        name_all(&mut world);
        let face = lower_right(&world, body);
        let skin = skin_of(&mut world, body, face, 6.0 / sqrt(2.0));
        assert_eq!(uncovered_corner(&world, &skin, &piece_sets(&world, body)), None);
    }

    #[test]
    fn a_corner_that_the_solid_never_hid_is_not_asked() {
        // The bar stands on a plate from z = 3 to 4, and what the union has below the plate is cut away: the lowest
        // edge of the bar, at z = 2, would lie in the air below the plate. The planes of the bar meet there, but the
        // solid has nothing there and hides nothing: it is not the union of the sides of its pieces. Moving the lower
        // face moves that point of the planes, which says nothing about the solid, and the skin is its image.
        let mut world = World::new();
        let plate = block(&mut world, 1, Vec3::new(0.0, 0.0, 3.0), Vec3::new(30.0, 30.0, 4.0));
        let bar = bar_on_edge(&mut world, 13.0);
        let [whole] = united(&mut world, &[bar], plate)[..] else {
            panic!("one solid");
        };
        let below = block(
            &mut world,
            3,
            Vec3::new(-10.0, -10.0, -10.0),
            Vec3::new(40.0, 40.0, 3.0),
        );
        let cut = world
            .boolean(whole, &[below], BoolOp::Subtract)
            .expect("cut below the plate");
        world.merge_faces_along(&cut.edges);
        let [body] = cut.bodies[..] else {
            panic!("one solid");
        };
        name_all(&mut world);
        assert_eq!(counts(&world, body), (12, 27, 18), "the plate with the bar above it");
        let face = lower_right(&world, body);
        let skin = skin_of(&mut world, body, face, 6.0 / sqrt(2.0));
        let pieces = piece_sets(&world, body);
        assert_eq!(pieces.len(), 2);
        assert_eq!(uncovered_corner(&world, &skin, &pieces), None);
        assert_eq!(not_the_union(&world, body, &skin), None);
        assert_valid(&mut world, skin.body);
        // The same solid with the plate down to z = 0 hides the corner, and the same motion uncovers it.
        let mut hiding = World::new();
        let thick = bar_dipping_into_a_plate(&mut hiding, 13.0);
        let face = lower_right(&hiding, thick);
        let skin = skin_of(&mut hiding, thick, face, 6.0 / sqrt(2.0));
        assert!(uncovered_corner(&hiding, &skin, &piece_sets(&hiding, thick)).is_some());
    }

    /// The side of a face on the plane through `origin` with the outer normal `normal`.
    fn half_space(origin: Vec3, normal: Vec3) -> (Surface, Facing, Name) {
        let frame = Frame::new(origin, normal, normal.any_perpendicular()).expect("not parallel");
        (
            Surface::Plane(Plane::new(frame)),
            Facing::Outward,
            Name::numbered(None, Token::Side, 1),
        )
    }

    /// The side of a face on the cylinder of radius 5 about the line through `origin` along `axis`, facing `facing`.
    fn round_side(origin: Vec3, axis: Vec3, facing: Facing) -> (Surface, Facing, Name) {
        let frame = Frame::new(origin, axis, axis.any_perpendicular()).expect("not parallel");
        (
            Surface::Cylinder(pm_geometry::Cylinder::new(frame, 5.0)),
            facing,
            Name::numbered(None, Token::Side, 2),
        )
    }

    #[test]
    fn sides_leave_a_direction_open_where_nothing_ends_what_they_hold_along_it() {
        let extent = 100.0;
        let top = half_space(Vec3::new(0.0, 0.0, 10.0), Vec3::Z);
        let bottom = half_space(Vec3::ZERO, -Vec3::Z);
        let walls = [Vec3::X, -Vec3::X, Vec3::Y, -Vec3::Y].map(|normal| half_space(normal * 8.0, normal));
        let shaft = round_side(Vec3::ZERO, Vec3::Z, Facing::Outward);
        let hole = round_side(Vec3::ZERO, Vec3::Z, Facing::Inward);
        let across = round_side(Vec3::ZERO, Vec3::X, Facing::Outward);
        let with = |sides: &[&(Surface, Facing, Name)]| -> Vec<(Surface, Facing, Name)> {
            sides.iter().map(|&side| side.clone()).collect()
        };
        let block: Vec<&(Surface, Facing, Name)> = walls.iter().chain([&top, &bottom]).collect();
        // A block is bounded; without its top it is open upwards; a hole through it ends nothing and opens nothing.
        assert!(!leave_a_direction_open(&with(&block), extent));
        assert!(leave_a_direction_open(&with(&block[..5]), extent));
        let mut drilled = block.clone();
        drilled.push(&hole);
        assert!(!leave_a_direction_open(&with(&drilled), extent));
        assert!(leave_a_direction_open(&with(&[&hole]), extent));
        // A column is bounded by its two ends; with one end it is open along its axis away from that end, whichever
        // end it is; a boss with parallel sides and a top is a column with one end.
        assert!(!leave_a_direction_open(&with(&[&shaft, &top, &bottom]), extent));
        assert!(leave_a_direction_open(&with(&[&shaft, &top]), extent));
        assert!(leave_a_direction_open(&with(&[&shaft, &bottom]), extent));
        assert!(leave_a_direction_open(&with(&[&shaft]), extent));
        // An end along the axis ends neither direction of it; a wall across the axis does not help.
        assert!(leave_a_direction_open(&with(&[&shaft, &walls[0]]), extent));
        // Two cylinders across each other hold a bounded region; two along one axis are one shaft.
        assert!(!leave_a_direction_open(&with(&[&shaft, &across]), extent));
        let beside = round_side(Vec3::new(2.0, 0.0, 0.0), Vec3::Z, Facing::Outward);
        assert!(leave_a_direction_open(&with(&[&shaft, &beside, &top]), extent));
        // A ball and the solid of a torus end every direction, whatever else there is.
        let ball_frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let ball = (
            Surface::Sphere(pm_geometry::Sphere::new(ball_frame, 5.0)),
            Facing::Outward,
            Name::numbered(None, Token::Side, 3),
        );
        let ring = (
            Surface::Torus(pm_geometry::Torus::new(ball_frame, 20.0, 5.0)),
            Facing::Outward,
            Name::numbered(None, Token::Side, 4),
        );
        assert!(!leave_a_direction_open(&with(&[&ball]), extent));
        assert!(!leave_a_direction_open(&with(&[&ring, &top]), extent));
        // The outside of a ball ends nothing.
        let hollow = (ball.0.clone(), Facing::Inward, ball.2.clone());
        assert!(leave_a_direction_open(&with(&[&hollow, &top]), extent));
    }

    #[test]
    fn a_boss_with_parallel_sides_is_ruled_out_without_a_boolean() {
        // The column standing in a block: its start is no face, and the sides of its faces, a cylinder and the plane
        // of its top, leave the direction down its axis open. The general case, which builds the column through the
        // cube and finds it on a face of the cube, agrees; here no boolean is taken.
        let mut world = World::new();
        let solid = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
        let frame = Frame::new(Vec3::new(20.0, 20.0, 10.0), Vec3::Z, Vec3::X).expect("not parallel");
        let column = column_on(&mut world, 2, frame, 5.0, 30.0);
        let done = world.boolean(solid, &[column], BoolOp::Unite).expect("united");
        world.merge_faces_along(&done.edges);
        let body = done.bodies[0];
        name_all(&mut world);
        let identity = images(&world, body, &[], &FaceImage::identity());
        let (image, record) = pm_trace::Trace::record(
            pm_trace::TraceLevel::Spans,
            "sides".to_string(),
            pm_trace::monotonic_clock,
            || image_as_union(&mut world, body, &identity, &keep, Extent::Bounded),
        );
        assert_eq!(image, None);
        let counters = record.expect("recorded").counters;
        assert_eq!(counters.get(pm_trace::Counter::FaceIntersections), 0);
        // The block and a column through it, both ends shown, are read so, with booleans.
        let mut through = World::new();
        let solid = block(&mut through, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
        let frame = Frame::new(Vec3::new(20.0, 20.0, -10.0), Vec3::Z, Vec3::X).expect("not parallel");
        let column = column_on(&mut through, 2, frame, 5.0, 40.0);
        let done = through.boolean(solid, &[column], BoolOp::Unite).expect("united");
        through.merge_faces_along(&done.edges);
        let body = done.bodies[0];
        name_all(&mut through);
        let identity = images(&through, body, &[], &FaceImage::identity());
        let (image, record) = pm_trace::Trace::record(
            pm_trace::TraceLevel::Spans,
            "sides".to_string(),
            pm_trace::monotonic_clock,
            || image_as_union(&mut through, body, &identity, &keep, Extent::Bounded),
        );
        assert!(image.is_some());
        assert!(
            record
                .expect("recorded")
                .counters
                .get(pm_trace::Counter::FaceIntersections)
                > 0
        );
    }

    #[test]
    fn a_skin_that_changes_no_face_with_a_concave_edge_has_no_cut_to_ask() {
        // A block alone has no concave edge; the top of the block across the step has none either, and its sides,
        // which change with it, keep every vertex of the cut where it was.
        let mut world = World::new();
        let alone = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        name_all(&mut world);
        let top = plane_face(&world, alone, Vec3::Z, 10.0);
        let skin = skin_of(&mut world, alone, top, 2.0);
        assert_eq!(outgrown(&world, alone, &skin, &piece_sets(&world, alone)), None);

        let body = block_across_a_step(&mut world, 3.0);
        let top = plane_face(&world, body, Vec3::Z, 9.0);
        let skin = skin_of(&mut world, body, top, 2.0);
        assert_eq!(outgrown(&world, body, &skin, &piece_sets(&world, body)), None);
    }
}
