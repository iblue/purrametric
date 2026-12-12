//! The sides of the faces of a solid, and a solid taken as the intersection of the sides of its faces.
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
//! face of the cube or an end of a column is unbounded within the cube and no solid.
//!
//! | The surface of a face | Its side within the cube |
//! |---|---|
//! | a plane | what lies behind a sheet on the plane over the projection of the cube; the whole cube or nothing where the plane misses the cube |
//! | a cylinder | the column of the cylinder along its axis through the cube, or the cube less it; nothing or the whole cube where the cylinder misses the cube |
//! | a sphere | the ball, or the cube less it |
//! | a torus whose tube does not reach its axis | the solid of the torus, or the cube less it |
//! | any other surface, a torus whose tube reaches its axis, a side that would leave the model space | none: the solid is not taken so |
//!
//! Cost: per face one boolean of the solids so far with its side, and per plane or cylinder a sheet or a column.

use std::collections::BTreeMap;
use std::f64::consts::TAU;

use pm_analysis::prelude::*;
use pm_geometry::{Circle, Curve, Frame, Line, Plane, Surface};
use pm_naming::Name;
use pm_numerics::{Box3, Comparison, LINEAR_RESOLUTION, MODEL_EXTENT, Vec3, classify, compare_with_tolerance, sqrt};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, Direction, FaceId, FaceRef, Facing, World};

use crate::boolean::boolean;
use crate::prelude::*;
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
            let ring = match compare_with_tolerance(torus.minor(), torus.major(), LINEAR_RESOLUTION) {
                Comparison::Less => true,
                Comparison::Within | Comparison::Greater => false,
            };
            if !ring || !in_model_space(torus.frame().origin(), torus.major() + torus.minor()) {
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
    let remove_all = |world: &mut World, bodies: &[BodyId]| {
        for &made in bodies {
            if world.bodies().try_get(made).is_some() {
                world.remove_body(made);
            }
        }
    };
    for (k, (surface, facing, name)) in sides.iter().enumerate() {
        // A side taken already is taken once: two faces on one surface facing one side have one side.
        if sides[..k].iter().any(|(s, f, _)| s == surface && f == facing) {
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
    // A face without loops is the whole of its closed surface and bounds the solid of one shell alone: the solid
    // lies in its side by its facing.
    let loopless: Vec<FaceId> = world
        .body(body)
        .faces()
        .filter(|face| face.loops().next().is_none())
        .map(|face| face.id())
        .collect();
    let faces: Vec<FaceId> = world.body(body).faces().map(|face| face.id()).collect();
    for (k, (surface, facing, name)) in sides.iter().enumerate() {
        if sides[..k].iter().any(|(s, f, _)| s == surface && f == facing) || loopless.contains(&faces[k]) {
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
    let solid = world.body(body);
    let Ok(area) = solid.area(AREA_ACCURACY) else {
        return false;
    };
    let tol = area * LINEAR_RESOLUTION;
    let (Ok(own), Ok(theirs)) = (solid.mass_properties(tol), world.body(sides_of).mass_properties(tol)) else {
        return false;
    };
    // Each volume measured within the tolerance, and the two apart by at most it.
    match compare_with_tolerance(own.volume, theirs.volume, tol + tol + tol) {
        Comparison::Within => true,
        Comparison::Less | Comparison::Greater => false,
    }
}

/// The image of the solid `body` as the intersection of the sides of the images of its faces, where the solid is the
/// intersection of the sides of its faces: per face of it its image in `images`, whose surface has a closed form
/// ([`FaceImage::surface_of`]). The faces of the image are named by `name` as the skin names them; the bodies by it too.
/// Empty where nothing is left. None where a face has no side or no image surface, the solid is not the intersection
/// of the sides of its faces ([`is_the_same`]), a boolean fails, or the image is unbounded: a face of it lies on a face
/// of the cube.
///
/// # Cost
/// Two intersections of the sides of the faces, each a boolean per face, and per face a boolean that compares the
/// solid with its side ([`is_the_same`]).
pub(crate) fn image_as_intersection(
    world: &mut World,
    body: BodyId,
    images: &BTreeMap<FaceId, FaceImage>,
    name: &dyn Fn(SkinCell<'_>) -> Name,
) -> Option<Vec<BodyId>> {
    let solid = world.body(body);
    let bounds = solid.faces().map(|face| face.space_box()).reduce(|a, b| a.union(&b))?;
    let cube = Cube::about(bounds)?;
    let named = |face: FaceRef<'_>| name(SkinCell::Face(face.id(), face.name()));
    let before: Vec<(Surface, Facing, Name)> = solid
        .faces()
        .map(|face| (face.surface().clone(), face.facing(), named(face)))
        .collect();
    let after: Vec<(Surface, Facing, Name)> = solid
        .faces()
        .map(|face| {
            let (surface, facing) = images[&face.id()].surface_of(face)?;
            Some((surface, facing, named(face)))
        })
        .collect::<Option<_>>()?;
    let rest = name(SkinCell::Body);
    let whole = rest.clone();
    let sides = intersection(world, &before, cube, &rest, &whole)?;
    let is_it = match sides[..] {
        [one] => is_the_same(world, body, one, &before, cube, &rest, &whole),
        _ => false,
    };
    for made in sides {
        world.remove_body(made);
    }
    if !is_it {
        return None;
    }
    let image = intersection(world, &after, cube, &rest, &whole)?;
    let unbounded = image
        .iter()
        .any(|&made| world.body(made).faces().any(|face| *face.name() == rest));
    if unbounded {
        for made in image {
            world.remove_body(made);
        }
        return None;
    }
    Some(image)
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use pm_face_algorithms::prelude::*;
    use pm_naming::Token;
    use pm_numerics::{Transform, asin, cos, gauss_legendre, sin, tan};

    use super::*;
    use crate::boolean_tests::{ball, block, column_on, name_all};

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
            let made = image_as_intersection(&mut world, body, &identity, &keep).expect("its own sides");
            let [one] = made[..] else {
                panic!("one solid, got {made:?}");
            };
            assert_eq!(counts(&world, one).0, counts(&world, body).0);
            assert!((volume(&world, one) - volume(&world, body)).abs() < 1e-7 * volume(&world, body));
            assert_valid(&mut world, one);
        }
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
        let general = image_as_intersection(&mut world, body, &images, &keep).expect("its own sides");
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
        assert_eq!(image_as_intersection(&mut world, body, &images, &keep), None);
        assert_eq!(
            left_over(&world, &before),
            vec![],
            "nothing of the construction is left"
        );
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
        assert_eq!(image_as_intersection(&mut world, body, &identity, &keep), None);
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
        let (big, small, d) = (30.0_f64, 10.0_f64, 25.0_f64);
        let mut world = World::new();
        let frame = Frame::new(Vec3::ZERO, Vec3::Y, Vec3::X).expect("not parallel");
        let circle = ProfileLoop {
            segments: vec![ProfileSegment {
                curve: Curve::Circle(Circle::new(
                    Frame::new(Vec3::new(big, 0.0, 0.0), Vec3::Y, Vec3::X).expect("not parallel"),
                    small,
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
        assert_eq!(caps.len(), 2);
        let images = images(&world, body, &caps, &FaceImage::offset(d));
        let made = image_as_intersection(&mut world, body, &images, &keep).expect("its own sides");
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
}
