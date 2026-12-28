//! Tests of the skin of faces: what becomes of faces that meet sharply to either side, of faces tangent along their
//! edge, of a corner of three faces and of a rim between a curved face and a flat one, and the failures.

use std::collections::BTreeMap;
use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI, SQRT_2};
use std::sync::Arc;

use pm_analysis::DeepCheckError;
use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::{GeometricAlgorithmsBlendSurface, GeometricAlgorithmsCurve};
use pm_geometry::test_support::blend_fixtures::{circular, seeds};
use pm_geometry::{
    BlendSection, BlendStart, BlendSupport, BlendSurface, Circle, Cone, Curve, CurveEval, Cylinder, DomainLimit,
    Ellipse, Frame, KnotVector, Law, Line2, NormalSide, NurbsCurve, NurbsSurface, PCurve, PCurveEval, Plane, Surface,
    SurfaceEval,
};
use pm_naming::{Name, Token};
use pm_numerics::{
    FIT_ACCURACY, LINEAR_RESOLUTION, MAX_LOCAL_TOL, Vec2, Vec3, acos, asin, sin, sin_cos, sin_cos_degrees, sqrt, tan,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, CheckScope, EdgeId, EdgeRef, FaceId, FaceRef, Facing, LaneRef, VertexRef, World};

use crate::blend_tests::fillet;
use crate::boolean_tests::{block, column, column_on, extruded, extruded_along, extruded_from, name_all};
use crate::local::tests::blended;
use crate::local_sweep_tests::keep;
use crate::prelude::*;
use crate::sweep_tests::{by_cell, polygon, y_axis};
use crate::tests::segment as side;
use crate::tests::{segment, slot};
use crate::{BoolOp, FaceImage, OffsetFacesError, ProfileLoop, SkinCell, SkinError, SkinFace, SolidOffsetError};

fn name(token: Token, n: u32) -> Name {
    Name::numbered(None, token, n)
}

fn near(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-6
}

pub(crate) fn area(world: &World, body: BodyId) -> f64 {
    world.body(body).area(1e-9).expect("converges")
}

/// The numbers of faces, edges and vertices of a body.
fn counts(world: &World, body: BodyId) -> (usize, usize, usize) {
    let b = world.body(body);
    (b.faces().count(), b.edges().count(), b.vertices().count())
}

/// The faces of a body, in their order.
fn faces_of(world: &World, body: BodyId) -> Vec<FaceId> {
    world.body(body).faces().map(|f| f.id()).collect()
}

/// The box over [0, 20] × [0, 10] × [0, 30] reduced to its sides with the outward normals `keep`, as one sheet.
fn sides(world: &mut World, keep: &[Vec3]) -> BodyId {
    let body = block(world, 1, Vec3::ZERO, Vec3::new(20.0, 10.0, 30.0));
    let outward = |f: pm_topology::FaceRef<'_>| f.normal(f.inner_point());
    let gone: Vec<FaceId> = world
        .body(body)
        .faces()
        .filter(|f| !keep.iter().any(|k| outward(*f).coincides(*k, 1e-9)))
        .map(|f| f.id())
        .collect();
    assert_eq!(world.delete_faces(&gone), vec![body]);
    body
}

/// The skin of all faces of `body` at `distance`, checked: the same topology as the faces it came from, valid, and
/// with the image of every object.
fn skin_of(world: &mut World, body: BodyId, distance: f64) -> BodyId {
    name_all(world);
    let faces = faces_of(world, body);
    let before = counts(world, body);
    let skins = world
        .offset_faces(&faces, distance, |cell| match cell {
            SkinCell::Body => name(Token::Body, 9),
            SkinCell::Face(_, source) => Name::created(name(Token::Extrude, 9), Token::Face, vec![source.clone()]),
            SkinCell::Step(_, source) => Name::created(
                name(Token::Extrude, 9),
                Token::Side,
                source.into_iter().cloned().collect(),
            ),
        })
        .expect("the faces have a skin");
    let [skin] = skins.as_slice() else {
        panic!("the faces of one shell have one skin, not {}", skins.len());
    };
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    assert_eq!(counts(world, skin.body), before, "the topology stays");
    assert_eq!(
        (skin.faces.len(), skin.edges.len(), skin.vertices.len()),
        before,
        "every object has an image"
    );
    assert_eq!(counts(world, body), before, "the faces given stay");
    name_all(world);
    assert_eq!(world.deep_check(Some(skin.body)), vec![], "the full check");
    skin.body
}

/// The numbers of bodies, faces, edges and vertices of the world: what a failed operation leaves as it was.
fn sizes(world: &World) -> [usize; 4] {
    [
        world.bodies().iter().count(),
        world.faces().iter().count(),
        world.edges().iter().count(),
        world.vertices().iter().count(),
    ]
}

/// Whether `body` has a vertex at `point`.
fn has_vertex(world: &World, body: BodyId, point: Vec3) -> bool {
    world.body(body).vertices().any(|v| v.point().coincides(point, 1e-9))
}

#[test]
fn a_face_alone_moves_along_its_normal() {
    // The side of the box in y = 0, which faces −y: by 3 it lies in y = −3, by −3 in y = 3, as large as it was.
    for (distance, y) in [(3.0, -3.0), (-3.0, 3.0)] {
        let mut world = World::new();
        let body = sides(&mut world, &[-Vec3::Y]);
        let skin = skin_of(&mut world, body, distance);
        assert!(near(area(&world, skin), 600.0));
        assert!(world.body(skin).vertices().all(|v| near(v.point().y, y)));
        assert!(has_vertex(&world, skin, Vec3::new(20.0, y, 30.0)));
    }
}

#[test]
fn walls_grow_to_the_convex_side_and_are_cut_at_the_concave_one() {
    // Two walls at a right angle, 20 × 30 and 10 × 30, facing outwards. By 3 to the convex side they are 23 × 30 and
    // 13 × 30 with a sharp corner between them; by 3 to the concave side 17 × 30 and 7 × 30. Two faces, seven edges.
    for (distance, sizes, corner) in [
        (3.0, [23.0, 13.0], Vec3::new(23.0, -3.0, 0.0)),
        (-3.0, [17.0, 7.0], Vec3::new(17.0, 3.0, 0.0)),
    ] {
        let mut world = World::new();
        let body = sides(&mut world, &[-Vec3::Y, Vec3::X]);
        let skin = skin_of(&mut world, body, distance);
        assert_eq!(counts(&world, skin), (2, 7, 6));
        assert!(
            near(area(&world, skin), (sizes[0] + sizes[1]) * 30.0),
            "{}",
            area(&world, skin)
        );
        assert!(has_vertex(&world, skin, corner), "the corner between the walls");
        assert!(has_vertex(&world, skin, corner + Vec3::new(0.0, 0.0, 30.0)));
        // The edge between them is the line both offsets meet in.
        let shared = world
            .body(skin)
            .edges()
            .find(|e| e.lanes().count() == 2)
            .expect("the edge between the walls");
        assert!(matches!(shared.curve(), Curve::Line(_)));
    }
}

#[test]
fn three_faces_at_a_corner_meet_in_the_common_point_of_their_offsets() {
    // The sides in x = 0 and y = 0 and the top of the box, which meet in the corner (0, 0, 30): by 3 outwards the
    // corner lies at (−3, −3, 33), and the three faces are 13 × 33, 23 × 33 and 23 × 13.
    let mut world = World::new();
    let body = sides(&mut world, &[-Vec3::X, -Vec3::Y, Vec3::Z]);
    let skin = skin_of(&mut world, body, 3.0);
    assert!(has_vertex(&world, skin, Vec3::new(-3.0, -3.0, 33.0)));
    let expected = 13.0 * 33.0 + 23.0 * 33.0 + 23.0 * 13.0;
    assert!(near(area(&world, skin), expected), "{}", area(&world, skin));
    // Inwards the corner lies at (3, 3, 27).
    let mut world = World::new();
    let body = sides(&mut world, &[-Vec3::X, -Vec3::Y, Vec3::Z]);
    let skin = skin_of(&mut world, body, -3.0);
    assert!(has_vertex(&world, skin, Vec3::new(3.0, 3.0, 27.0)));
    let expected = 7.0 * 27.0 + 17.0 * 27.0 + 17.0 * 7.0;
    assert!(near(area(&world, skin), expected), "{}", area(&world, skin));
}

/// A flat face 20 × 30 in the plane y = 10 that runs smoothly into a quarter of a cylinder of radius 10 about z, both
/// facing away from the axis, knit into one sheet.
fn flat_into_round(world: &mut World) -> BodyId {
    let upright = Frame::new(Vec3::new(0.0, 10.0, 0.0), Vec3::Y, Vec3::X).expect("not parallel");
    let flat = world
        .surface_sheet(
            Surface::Plane(Plane::new(upright)),
            &[[(-20.0, -30.0), (0.0, -30.0), (0.0, 0.0), (-20.0, 0.0)]
                .map(|(u, v)| Vec2::new(u, v))
                .to_vec()],
            Facing::Outward,
            name(Token::Face, 1),
            name(Token::Body, 1),
        )
        .expect("corners apart");
    let about = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let round = world
        .surface_sheet(
            Surface::Cylinder(Cylinder::new(about, 10.0)),
            &[[(0.0, 0.0), (FRAC_PI_2, 0.0), (FRAC_PI_2, 30.0), (0.0, 30.0)]
                .map(|(u, v)| Vec2::new(u, v))
                .to_vec()],
            Facing::Outward,
            name(Token::Face, 2),
            name(Token::Body, 2),
        )
        .expect("corners apart");
    world
        .knit(&[flat, round], false, None)
        .expect("one edge in common")
        .body
}

#[test]
fn faces_tangent_along_their_edge_keep_it_between_their_offsets() {
    // The flat face stays 20 × 30, the cylinder has the radius 13 or 7, and the edge between them is the image of
    // the old one on both: a line.
    for (distance, radius, y) in [(3.0, 13.0, 13.0), (-3.0, 7.0, 7.0)] {
        let mut world = World::new();
        let body = flat_into_round(&mut world);
        assert_eq!(counts(&world, body), (2, 7, 6));
        let skin = skin_of(&mut world, body, distance);
        let expected = 600.0 + radius * FRAC_PI_2 * 30.0;
        assert!(near(area(&world, skin), expected), "{}", area(&world, skin));
        let shared = world
            .body(skin)
            .edges()
            .find(|e| e.lanes().count() == 2)
            .expect("the edge between the faces");
        assert!(matches!(shared.curve(), Curve::Line(_)));
        assert!(has_vertex(&world, skin, Vec3::new(0.0, y, 0.0)));
        let round = world
            .body(skin)
            .faces()
            .find_map(|f| match f.surface() {
                Surface::Cylinder(c) => Some(c.radius()),
                _ => None,
            })
            .expect("a face on a cylinder");
        assert!(near(round, radius));
    }
}

/// Two walls 10 long and 30 high that meet in a crease at the angle `angle`, as one sheet: the wall in y = 0 over x
/// from −10 to 0, facing −y, and the wall from the origin along (cos α, sin α, 0), facing (sin α, −cos α, 0).
pub(crate) fn creased_walls(world: &mut World, angle: f64) -> BodyId {
    leaning_walls(world, angle, 0.0)
}

/// The walls of [`creased_walls`] whose crease leans along x by `lean` per unit of its height: the walls run along
/// (`lean`, 0, 1), and their boundary meets the crease at an angle.
pub(crate) fn leaning_walls(world: &mut World, angle: f64, lean: f64) -> BodyId {
    let (sin, cos) = sin_cos(angle);
    let c = [
        Vec3::new(-10.0, 0.0, 0.0),
        Vec3::ZERO,
        Vec3::new(10.0 * cos, 10.0 * sin, 0.0),
        Vec3::new(10.0 * cos, 20.0, 0.0),
        Vec3::new(-10.0, 20.0, 0.0),
    ];
    let loops = [ProfileLoop {
        segments: (0..c.len())
            .map(|i| segment(c[i], c[(i + 1) % c.len()], i as u32 + 1))
            .collect(),
        corners: c.to_vec(),
    }];
    let up = Vec3::new(lean, 0.0, 1.0) * 30.0;
    let ground = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let body = extruded_along(world, 1, ground, &loops, up);
    let second = Vec3::new(cos, sin, 0.0).cross(up).normalized();
    let walls = [-Vec3::Y, second.expect("a wall")];
    let gone: Vec<FaceId> = world
        .body(body)
        .faces()
        .filter(|f| !walls.iter().any(|w| f.normal(f.inner_point()).coincides(*w, 1e-9)))
        .map(|f| f.id())
        .collect();
    assert_eq!(world.delete_faces(&gone), vec![body]);
    body
}

#[test]
fn a_crease_whose_faces_part_at_its_ends_is_where_their_offsets_cross() {
    // By 2, the image of the crease under the wall in y = 0 is the line through (0, −2), that under the other wall the
    // line through 2 · (sin α, −cos α), and each lies off the offset of the other wall by 2 · (1 − cos α): at α = 0.003
    // 9.0·10⁻⁶, within what an edge holds (MAX_LOCAL_TOL, 10⁻³), at α = 0.05 2.5·10⁻³, beyond it. Either way the walls
    // part at the ends of the crease as in its middle, so that the images of a vertex there lie 4 · sin(α / 2) apart:
    // the vertex is no image, and neither is the edge. It is the line in which the offsets cross, through
    // (2 · tan(α / 2), −2), 0.003 from either image at α = 0.003.
    for angle in [0.003, 0.05] {
        let mut world = World::new();
        let body = creased_walls(&mut world, angle);
        let skin = skin_of(&mut world, body, 2.0);
        let crease = world
            .body(skin)
            .edges()
            .find(|e| e.lanes().count() == 2)
            .expect("the crease");
        let at = crease.curve().eval(0.5 * (crease.t0() + crease.t1()));
        let (sin, cos) = sin_cos(0.5 * angle);
        assert!(
            near(at.x, 2.0 * sin / cos) && near(at.y, -2.0),
            "where the offsets cross at {angle}: {at:?}"
        );
    }
}

/// The sheet of [`creased_walls`] whose walls turn by `angle`, with the edge between them stored as smooth: over the
/// size of the walls, 33, that takes a tolerance of 33 times the angle, and the edge gets 40 times.
fn walls_stored_as_smooth(world: &mut World, angle: f64) -> BodyId {
    let body = creased_walls(world, angle);
    name_all(world);
    let crease = world.body(body).edges().find(|e| e.lanes().count() == 2);
    let crease = crease.map(|e| e.id()).expect("the crease");
    world.edge_mut(crease).set_tol(40.0 * angle.abs());
    world.edge_mut(crease).set_smooth(true);
    assert_eq!(world.deep_check(Some(body)), vec![], "{angle}");
    body
}

#[test]
fn the_vertices_of_an_edge_stored_as_smooth_lie_in_the_middle_of_its_images() {
    // Walls that turn by 10⁻⁵, either way: over the distance 20 the images of the ends of the edge part by 2·10⁻⁴.
    // Halfway between them each lies 10⁻⁴ off, which the vertex holds.
    let (angle, distance): (f64, f64) = (1e-5, 20.0);
    for angle in [angle, -angle] {
        let mut world = World::new();
        let body = walls_stored_as_smooth(&mut world, angle);
        let skin = skin_of(&mut world, body, distance);
        let image = world.body(skin).edges().find(|e| e.lanes().count() == 2);
        let (sin, cos) = sin_cos(angle);
        let images = [Vec3::new(0.0, -distance, 0.0), Vec3::new(sin, -cos, 0.0) * distance];
        for vertex in image.expect("the image of the crease").vertices() {
            let height = Vec3::Z * vertex.point().z;
            let middle = (images[0] + images[1]) * 0.5 + height;
            assert!(vertex.point().coincides(middle, 1e-9), "{:?}", vertex.point());
            let half = 0.5 * angle.abs() * distance;
            let tolerance = vertex.tolerance();
            assert!(
                tolerance > half - 1e-9 && tolerance < half + LINEAR_RESOLUTION,
                "{tolerance}"
            );
        }
        assert_eq!(world.deep_check(Some(skin)), vec![], "{angle}");
    }
}

#[test]
fn a_vertex_does_not_hold_images_beyond_the_largest_local_tolerance() {
    // The same walls over 220: the images part by 2.2·10⁻³, and either lies 1.1·10⁻³ from the middle, more than the
    // 10⁻³ a vertex may take.
    let mut world = World::new();
    let body = walls_stored_as_smooth(&mut world, 1e-5);
    let faces = faces_of(&world, body);
    let failed = world.offset_faces(&faces, 220.0, |_| name(Token::Body, 9));
    assert!(
        matches!(failed, Err(OffsetFacesError::Skin(SkinError::VertexSplits(_)))),
        "{failed:?}"
    );
}

/// How far below the top the second of the walls of [`walls_that_part_along_their_crease`] comes off the crease.
const PARTS_OVER: f64 = 1.0;

/// The walls of [`creased_walls`] that turn by `angle`, the second one bent: at the crease it lies up to `off` beside
/// it, comes back to it over the last [`PARTS_OVER`] below the top, and leans along it there by 3 · `off` /
/// [`PARTS_OVER`]. Across the crease the walls turn by `angle` all the way, and the crease is known to `off`. The bend
/// fades out up to the far side of the wall, whose other edges stay where they were.
fn walls_that_part_along_their_crease(world: &mut World, angle: f64, off: f64) -> BodyId {
    const HEIGHT: f64 = 30.0;
    const LENGTH: f64 = 10.0;
    let body = creased_walls(world, angle);
    let (sin, cos) = sin_cos(angle);
    let (along, outwards) = (Vec3::new(cos, sin, 0.0), Vec3::new(sin, -cos, 0.0));
    let wall = face_facing(world, body, outwards);
    // Outwards is the normal u × v of a surface whose u leads away from the crease and whose v leads up.
    let way = match world.face(wall).facing() {
        Facing::Outward => 1.0,
        Facing::Inward => -1.0,
    };
    let knots = [0.0, 0.0, 0.0, 0.0, HEIGHT - PARTS_OVER, HEIGHT, HEIGHT, HEIGHT, HEIGHT];
    // A cubic is z itself where its control values are the means of three knots in a row. The last but one is the only
    // control value of the bend: the bend is 0 at the top, with its slope.
    let bend = [0.0, 0.0, 0.0, off, 0.0];
    let mut sides = [(0.0, 1.0), (way * LENGTH, 0.0)];
    sides.sort_by(|a, b| a.0.total_cmp(&b.0));
    let points = sides.iter().flat_map(|&(u, share)| {
        (0..bend.len()).map(move |i| {
            let z = knots[i + 1..i + 4].iter().sum::<f64>() / 3.0;
            along * (way * u) + Vec3::Z * z + outwards * (share * bend[i])
        })
    });
    let clamped = |degree, values: &[f64]| Arc::new(KnotVector::new(degree, values.to_vec(), false).expect("clamped"));
    let [first, last] = sides.map(|(u, _)| u);
    let bent = NurbsSurface::new(
        clamped(1, &[first, first, last, last]),
        clamped(3, &knots),
        points.collect(),
        Vec::new(),
    );
    let place = |p: Vec3| Vec2::new(way * p.dot(along), p.z);
    let lanes: Vec<_> = world
        .face(wall)
        .lanes()
        .map(|lane| (lane.id(), lane.edge().id()))
        .collect();
    world
        .face_mut(wall)
        .set_surface(Surface::Nurbs(Arc::new(bent.expect("regular"))));
    for (lane, edge) in lanes {
        let line = world.edge(edge).curve();
        let (from, to) = (place(line.eval(0.0)), place(line.eval(1.0)));
        world
            .lane_mut(lane)
            .set_pcurve(PCurve::Line2(Line2::new(from, to - from)));
    }
    let crease = world.body(body).edges().find(|e| e.lanes().count() == 2);
    let crease = crease.map(|e| e.id()).expect("the crease");
    world.edge_mut(crease).set_tol(off);
    world.edge_mut(crease).set_smooth(false);
    name_all(world);
    assert_eq!(world.deep_check(Some(body)), vec![], "{angle}, {off}");
    body
}

#[test]
fn the_end_of_a_crease_holds_the_images_of_walls_that_lean_along_it() {
    // The normal of the second wall leans along the crease by 3.6·10⁻⁴ at its upper end and by next to nothing 1 below
    // it, while the walls turn across it by 10⁻⁵ only. What they lean moves the images of the crease along itself, so
    // that it has its image at every distance. The two images of its upper end part by 3.6·10⁻⁴ times the distance,
    // along the new crease: 7.2·10⁻⁴ at 2 and 1.8·10⁻³ at 5, where the new vertex holds both, and 2.9·10⁻³ at 8, more
    // than twice what a vertex may hold.
    for (distance, holds) in [(2.0, true), (5.0, true), (8.0, false)] {
        for way in [1.0, -1.0] {
            let mut world = World::new();
            let body = walls_that_part_along_their_crease(&mut world, 1e-5, 1.2e-4);
            let distance = way * distance;
            let faces = faces_of(&world, body);
            let made = world.clone().offset_faces(&faces, distance, |_| name(Token::Body, 9));
            if !holds {
                assert!(
                    matches!(made, Err(OffsetFacesError::Skin(SkinError::VertexSplits(_)))),
                    "{distance}: {made:?}"
                );
                continue;
            }
            let skin = skin_of(&mut world, body, distance);
            let crease = world.body(skin).edges().find(|e| e.lanes().count() == 2);
            let crease = crease.expect("the image of the crease");
            for vertex in crease.vertices() {
                assert!(vertex.tolerance() <= MAX_LOCAL_TOL);
            }
            let middle = crease.curve().eval((crease.t0() + crease.t1()) / 2.0);
            assert!(
                middle.coincides(Vec3::new(0.0, -distance, middle.z), 1e-4),
                "{middle:?}"
            );
        }
    }
}

/// A prism of 40 × 20 × 10 along a direction that leans by 0.1, whose front bends inwards by twice 0.1° at its middle,
/// with a round of 1 on both front edges of the top, and all faces moved outwards by `out`: made at the new places, so
/// that nothing is offset.
fn rounded_with_a_bent_front(world: &mut World, out: f64) -> BodyId {
    let (half, depth, height, slant) = (20.0, 20.0, 10.0, 0.1);
    let drop = -half * tan(0.1_f64.to_radians());
    let ring = [
        Vec3::new(-half, drop, 0.0),
        Vec3::ZERO,
        Vec3::new(half, drop, 0.0),
        Vec3::new(half, depth, 0.0),
        Vec3::new(-half, depth, 0.0),
    ];
    let next = |k: usize| (k + 1) % ring.len();
    // The line of each side at the new height of the bottom. A side that leans by a share of the lean of the prism
    // moves in the plane of the bottom by more than its distance.
    let sides: Vec<(Vec3, Vec3)> = (0..ring.len())
        .map(|k| {
            let along = (ring[next(k)] - ring[k]).normalized().expect("a side");
            let outwards = Vec3::new(along.y, -along.x, 0.0);
            let lean = outwards.x * slant;
            let by = out * sqrt(1.0 + lean * lean);
            (ring[k] + outwards * by - Vec3::new(slant * out, 0.0, 0.0), along)
        })
        .collect();
    let corners: Vec<Vec3> = (0..ring.len())
        .map(|k| {
            let ((p, d), (q, e)) = (sides[(k + ring.len() - 1) % ring.len()], sides[k]);
            p + d * ((q - p).cross(e).z / d.cross(e).z) - Vec3::Z * out
        })
        .collect();
    let up = Vec3::new(slant, 0.0, 1.0) * (height + 2.0 * out);
    let loops = [ProfileLoop {
        segments: (0..ring.len())
            .map(|k| segment(corners[k], corners[next(k)], k as u32 + 1))
            .collect(),
        corners: corners.clone(),
    }];
    let bottom = Frame::new(Vec3::new(0.0, 0.0, -out), Vec3::Z, Vec3::X).expect("not parallel");
    let body = extruded_along(world, 1, bottom, &loops, up);
    name_all(world);
    let tip = corners[1] + up;
    let front: Vec<EdgeId> = world
        .body(body)
        .edges()
        .filter(|e| {
            let ends: Vec<Vec3> = e.vertices().map(|v| v.point()).collect();
            ends.iter().all(|p| (p.z - tip.z).abs() < 1e-9) && ends.iter().any(|p| p.coincides(tip, 1e-9))
        })
        .map(|e| e.id())
        .collect();
    assert_eq!(front.len(), 2, "the two front edges of the top");
    fillet(world, body, &[(front, 1.0 + out)]).expect("both rounds");
    name_all(world);
    body
}

#[test]
fn a_corner_that_two_rounds_share_lies_in_the_middle_of_its_images() {
    // The two rounds end on the crease of the front 3.5·10⁻⁴ apart, and one vertex between the two ends holds both.
    // The offset by t moves the ends to (1 + t) times that. From one of them the other is too far for the tolerance of
    // the old vertex at -0.1, and at 2 for any; from the middle none is farther than half of it. Over 0.1 the crease
    // itself has no side: its two images part by 3.5·10⁻⁴, and the vertex holds both.
    let turn = 2.0 * 0.1_f64.to_radians();
    let apart = 2.0 * 0.1 * sin(0.1_f64.to_radians()) * sqrt(1.01);
    for out in [-0.5, -0.1, 0.5, 2.0, 4.0] {
        let mut world = World::new();
        let body = rounded_with_a_bent_front(&mut world, 0.0);
        let before = counts(&world, body);
        let made = world
            .offset_solid(body, |_| FaceImage::offset(out), keep)
            .unwrap_or_else(|why| panic!("by {out}: {why:?}"));
        let [moved] = made[..] else {
            panic!("one solid, by {out}, got {}", made.len());
        };
        name_all(&mut world);
        assert_eq!(world.deep_check(Some(moved)), vec![], "by {out}");
        assert_eq!(counts(&world, moved), before, "the topology stays, by {out}");
        let widest = world.body(moved).vertices().map(|v| v.tolerance()).fold(0.0, f64::max);
        let own = world.body(body).vertices().map(|v| v.tolerance()).fold(0.0, f64::max);
        let parted = Some(turn * out.abs()).filter(|&parting| parting <= MAX_LOCAL_TOL);
        let half = 0.5 * (apart * (1.0 + out) + parted.unwrap_or(0.0));
        assert!(
            widest <= own.max(half + 2.0 * LINEAR_RESOLUTION),
            "by {out}: {widest} for {half}"
        );
        let anew = rounded_with_a_bent_front(&mut world, out);
        let volume = |body: BodyId| world.body(body).mass_properties(1e-10).expect("a solid").volume;
        assert!(
            (volume(moved) - volume(anew)).abs() < 1e-6,
            "by {out}: {} against {}",
            volume(moved),
            volume(anew)
        );
    }
}

#[test]
fn a_sharp_edge_moved_by_less_than_an_edge_may_be_off_lies_where_the_offsets_cross() {
    // A block moved outwards by 5·10⁻⁴: its edges have no side over so little, and the images of an edge under its two
    // faces part by 7·10⁻⁴. But the offsets cross at right angles in a known line.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 20.0, 30.0));
    name_all(&mut world);
    let out = 0.5 * MAX_LOCAL_TOL;
    let made = world.offset_solid(body, |_| FaceImage::offset(out), keep);
    let made = made.expect("the moved block")[0];
    for vertex in world.body(made).vertices() {
        let at = vertex.point();
        let off = |x: f64, far: f64| (x + out).abs().min((x - far - out).abs());
        let off = off(at.x, 10.0).max(off(at.y, 20.0)).max(off(at.z, 30.0));
        assert!(off < 1e-9 && vertex.tolerance() < 2.0 * LINEAR_RESOLUTION, "{at:?}");
    }
}

#[test]
fn a_crease_without_a_side_over_the_distance_keeps_its_edge() {
    // Walls that turn by 0.0003, either way: over 2 their offsets part by 6·10⁻⁴ at the crease, no more than an edge
    // may be off. The edge is its image and holds both, and so do its vertices. Over 5 they part by 1.5·10⁻³, and the
    // edge is the line in which they cross, at 5 · tan(α / 2) beside the crease.
    for angle in [0.0003, -0.0003] {
        for (distance, stays) in [(2.0, true), (5.0, false)] {
            let mut world = World::new();
            let body = creased_walls(&mut world, angle);
            let skin = skin_of(&mut world, body, distance);
            let crease = world
                .body(skin)
                .edges()
                .find(|e| e.lanes().count() == 2)
                .expect("the crease");
            let at = crease.curve().eval(0.5 * (crease.t0() + crease.t1()));
            let (sin, cos) = sin_cos(0.5 * angle);
            let crossing = Vec3::new(distance * sin / cos, -distance, at.z);
            let parting = 2.0 * distance * sin.abs();
            let largest = crease
                .vertices()
                .map(|v| v.tolerance())
                .fold(crease.tolerance(), f64::max);
            if stays {
                assert!(at.dist(crossing) < parting, "{angle}, {distance}: {at:?}");
                assert!(largest > 0.5 * parting && largest <= MAX_LOCAL_TOL, "{largest}");
            } else {
                assert!(at.dist(crossing) < 1e-9, "{angle}, {distance}: {at:?}");
                assert!(largest < 2.0 * LINEAR_RESOLUTION, "{largest}");
            }
            assert_eq!(world.deep_check(Some(skin)), vec![], "{angle}, {distance}");
        }
    }
}

#[test]
fn the_skin_at_the_distance_0_is_a_copy_of_the_faces() {
    // The general case at the distance 0: every face on its own surface, every edge on its own curve and every vertex
    // at its own point, at a sharp corner of three faces, along a tangent edge and around a curved face alike.
    let corner = |world: &mut World| sides(world, &[-Vec3::X, -Vec3::Y, Vec3::Z]);
    for build in [corner, flat_into_round] {
        let mut world = World::new();
        let body = build(&mut world);
        let skin = skin_of(&mut world, body, 0.0);
        assert!(near(area(&world, skin), area(&world, body)));
        for (face, copy) in world.body(body).faces().zip(world.body(skin).faces()) {
            assert_eq!(copy.surface(), face.surface(), "the face lies on its own surface");
            assert_eq!(copy.facing(), face.facing());
        }
        for vertex in world.body(body).vertices() {
            assert!(
                has_vertex(&world, skin, vertex.point()),
                "the vertex at {:?}",
                vertex.point()
            );
        }
    }
}

#[test]
fn a_rim_between_a_mantle_and_its_lid_is_where_their_offsets_meet() {
    // A cylinder of radius 5 and height 10 without its bottom: by 2 outwards the mantle has the radius 7 and reaches
    // up to the lid at the height 12; by 2 inwards the radius 3 up to the height 8. The rim is a circle.
    for (distance, radius, height) in [(2.0, 7.0, 12.0), (-2.0, 3.0, 8.0)] {
        let mut world = World::new();
        let body = column(&mut world, 1, 0.0, 0.0, 5.0, 0.0, 10.0);
        let bottom: Vec<FaceId> = world
            .body(body)
            .faces()
            .filter(|f| f.normal(f.inner_point()).coincides(-Vec3::Z, 1e-9))
            .map(|f| f.id())
            .collect();
        assert_eq!(world.delete_faces(&bottom), vec![body]);
        let skin = skin_of(&mut world, body, distance);
        let expected = 2.0 * PI * radius * height + PI * radius * radius;
        assert!(near(area(&world, skin), expected), "{}", area(&world, skin));
        let rim = world
            .body(skin)
            .edges()
            .find(|e| {
                e.lanes()
                    .map(|l| l.face().id())
                    .collect::<std::collections::BTreeSet<_>>()
                    .len()
                    == 2
            })
            .expect("the rim between the mantle and the lid");
        assert!(matches!(rim.curve(), Curve::Circle(c) if near(c.radius(), radius)));
    }
}

#[test]
fn a_face_without_a_closed_form_lies_on_the_offset_surface_of_its_surface() {
    // A face on a saddle given as a NURBS surface: its skin lies on the offset surface on the saddle, every vertex
    // moved by the distance along the normal there, and its edges are the curves of the old ones on that surface.
    let breaks = vec![-1.0, 0.0, 1.0];
    let (saddle, _) = pm_geometry::NurbsSurface::fit(breaks.clone(), breaks, [false; 2], |x, y| {
        Ok(Vec3::new(10.0 * x, 10.0 * y, 2.0 * x * y))
    })
    .expect("fits");
    let saddle = Surface::Nurbs(std::sync::Arc::new(saddle));
    let corners = [(-0.8, -0.6), (0.7, -0.6), (0.7, 0.9), (-0.8, 0.9)].map(|(u, v)| Vec2::new(u, v));
    for distance in [0.5, -0.5] {
        let mut world = World::new();
        let body = world
            .surface_sheet(
                saddle.clone(),
                &[corners.to_vec()],
                Facing::Outward,
                name(Token::Face, 1),
                name(Token::Body, 1),
            )
            .expect("corners apart");
        let skin = skin_of(&mut world, body, distance);
        let face = world.body(skin).faces().next().expect("a face");
        assert!(matches!(face.surface(), Surface::Offset(_)));
        for corner in corners {
            let moved = saddle.eval(corner.x, corner.y) + saddle.normal(corner.x, corner.y) * distance;
            assert!(
                world
                    .body(skin)
                    .vertices()
                    .any(|v| v.point().coincides(moved, 2.0 * pm_numerics::FIT_ACCURACY)),
                "the corner at {corner:?}"
            );
        }
        assert!(world.body(skin).edges().all(|e| matches!(e.curve(), Curve::Surface(_))));
    }
}

/// A sheet of one face on `surface`, over the first quarter of a turn along u and 30 along v, that faces as its surface
/// does; its names have the number `number`.
fn patch_of(world: &mut World, surface: Surface, number: u32) -> FaceId {
    let corners = [(0.0, 0.0), (FRAC_PI_2, 0.0), (FRAC_PI_2, 30.0), (0.0, 30.0)].map(|(u, v)| Vec2::new(u, v));
    let sheet = world
        .surface_sheet(
            surface,
            &[corners.to_vec()],
            Facing::Outward,
            name(Token::Face, number),
            name(Token::Body, number),
        )
        .expect("corners apart");
    faces_of(world, sheet)[0]
}

#[test]
fn nothing_is_left_of_faces_the_distance_turns_inside_out_and_the_widest_of_them_says_from_where_on() {
    // Quarters of cylinders of the radii 5, 20 and 12 that face away from their common axis, and a flat face in a plane
    // through it. Towards the axis by 20 or more nothing is left of any quarter, in whichever order they are given; by
    // less, or with the flat face among them, something is left, and the failure is another one.
    let about = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let mut world = World::new();
    let quarters = [(5.0, 1), (20.0, 2), (12.0, 3)]
        .map(|(radius, number)| patch_of(&mut world, Surface::Cylinder(Cylinder::new(about, radius)), number));
    let flat = patch_of(&mut world, Surface::Plane(Plane::new(about)), 4);
    let before = sizes(&world);
    let [narrow, wide, middle] = quarters;
    for (faces, distance) in [
        (vec![narrow, wide, middle], -20.0),
        (vec![wide, middle, narrow], -25.0),
        (vec![middle, wide], -20.0),
    ] {
        let failed = world.offset_faces(&faces, distance, |_| name(Token::Body, 9));
        assert_eq!(
            failed,
            Err(OffsetFacesError::NothingLeft {
                face: wide,
                reach: 20.0
            }),
            "{faces:?} by {distance}"
        );
    }
    for (faces, distance) in [(vec![narrow, wide], -19.0), (vec![narrow, flat], -25.0)] {
        let failed = world.offset_faces(&faces, distance, |_| name(Token::Body, 9));
        assert_eq!(
            failed,
            Err(SkinError::SurfaceEnds(narrow).into()),
            "{faces:?} by {distance}"
        );
    }
    assert_eq!(sizes(&world), before, "a failure leaves the world as it was");
}

#[test]
fn a_surface_has_no_skin_beyond_its_centre_of_curvature() {
    // A quarter of a cylinder of radius 20 that faces away from its axis: towards the axis by 19 it is a cylinder of
    // radius 1, by 25 there is none.
    let quarter = |world: &mut World| {
        let about = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let face = patch_of(world, Surface::Cylinder(Cylinder::new(about, 20.0)), 1);
        world.face(face).body().id()
    };
    let mut world = World::new();
    let body = quarter(&mut world);
    let skin = skin_of(&mut world, body, -19.0);
    assert!(near(area(&world, skin), FRAC_PI_2 * 30.0));
    let mut world = World::new();
    let body = quarter(&mut world);
    let face = faces_of(&world, body)[0];
    let before = sizes(&world);
    let failed = world.offset_faces(&[face], -25.0, |_| name(Token::Body, 9));
    assert_eq!(failed, Err(OffsetFacesError::NothingLeft { face, reach: 20.0 }));
    assert_eq!(sizes(&world), before, "a failure leaves the world as it was");
}

/// The sheet of `flat_into_round` with a wall 20 × 30 in the plane x = 10, which faces +x and into which the round runs
/// smoothly at its other end: a rounded corner of 90° between two walls.
fn flats_beside_a_round(world: &mut World) -> BodyId {
    let sheet = flat_into_round(world);
    let sideways = Frame::new(Vec3::new(10.0, 0.0, 0.0), Vec3::X, Vec3::Y).expect("not parallel");
    let wall = world
        .surface_sheet(
            Surface::Plane(Plane::new(sideways)),
            &[[(-20.0, 0.0), (0.0, 0.0), (0.0, 30.0), (-20.0, 30.0)]
                .map(|(u, v)| Vec2::new(u, v))
                .to_vec()],
            Facing::Outward,
            name(Token::Face, 3),
            name(Token::Body, 3),
        )
        .expect("corners apart");
    world
        .knit(&[sheet, wall], false, None)
        .expect("one edge in common")
        .body
}

#[test]
fn a_round_at_the_rim_of_a_sheet_is_lost_beyond_its_centre_and_its_neighbour_keeps_its_edges() {
    // A round of radius 10 at the end of a flat face: towards its axis by 10 it is the axis, by 12 turned inside out.
    // The offset is that of the flat face alone, 20 × 30, whose edge towards the round is the image of the old one and
    // now lies at the rim. By 9 the round is still there, with the radius 1.
    let mut world = World::new();
    let body = flat_into_round(&mut world);
    let kept = skin_of(&mut world, body, -9.0);
    assert!(near(area(&world, kept), 600.0 + FRAC_PI_2 * 30.0));
    for distance in [10.0, 12.0] {
        let mut world = World::new();
        let body = flat_into_round(&mut world);
        let faces = faces_of(&world, body);
        let skins = world
            .offset_faces(&faces, -distance, |_| name(Token::Body, 9))
            .expect("the flat face has an offset");
        let [skin] = skins.as_slice() else {
            panic!("one sheet, not {}", skins.len());
        };
        assert_eq!(counts(&world, skin.body), (1, 4, 4), "by {distance}");
        assert!(near(area(&world, skin.body), 600.0), "by {distance}");
        assert!(has_vertex(&world, skin.body, Vec3::new(0.0, 10.0 - distance, 0.0)));
        assert!(has_vertex(&world, skin.body, Vec3::new(0.0, 10.0 - distance, 30.0)));
        assert_eq!(skin.faces.len(), 1, "the round has no image");
        name_all(&mut world);
        assert_eq!(world.deep_check(Some(skin.body)), vec![], "by {distance}");
    }
}

#[test]
fn a_round_between_two_faces_of_a_sheet_is_not_dropped_from_its_rim() {
    // The round lies at the rim with its two arcs, but the walls beside it are two sides of it: dropped, it would leave
    // two sheets that pass through each other. The skin fails and leaves the world as it was.
    let mut world = World::new();
    let body = flats_beside_a_round(&mut world);
    let faces = faces_of(&world, body);
    let round = faces
        .iter()
        .copied()
        .find(|&face| matches!(world.face(face).surface(), Surface::Cylinder(_)))
        .expect("the round");
    let before = sizes(&world);
    let failed = world.offset_faces(&faces, -12.0, |_| name(Token::Body, 9));
    assert_eq!(failed, Err(SkinError::SurfaceEnds(round).into()));
    assert_eq!(sizes(&world), before);
    // With one of the walls alone it is lost: the offset is that of the wall.
    let beside: Vec<FaceId> = faces
        .iter()
        .copied()
        .filter(|&face| {
            !world
                .face(face)
                .normal(world.face(face).inner_point())
                .coincides(Vec3::X, 1e-9)
        })
        .collect();
    let skins = world
        .offset_faces(&beside, -12.0, |_| name(Token::Body, 9))
        .expect("the wall has an offset");
    assert_eq!(skins.len(), 1);
    assert_eq!(counts(&world, skins[0].body), (1, 4, 4));
}

/// The faces of `body` that lie on a cylinder about the axis of `about`, and those with the normal `normal`: the side
/// of a column and its flat ends, without what else the body has.
fn side_and_caps(world: &World, body: BodyId, about: Vec3, normal: Vec3) -> Vec<FaceId> {
    world
        .body(body)
        .faces()
        .filter(|face| match face.surface() {
            Surface::Cylinder(cylinder) => cylinder.frame().z().cross(about).length() < 0.5,
            _ => face.normal(face.inner_point()).coincides(normal, 1e-9),
        })
        .map(|face| face.id())
        .collect()
}

#[test]
fn a_rim_ends_above_its_vertex_and_a_new_edge_in_the_plane_across_the_old_one() {
    // A column of radius 5 up to z = 20 with a groove of radius 4 about the line y = 0, z = 18 from the axis outwards.
    // The rim of its side is an intersection of two cylinders whose data end at the top, at the points V = (√13, ±√12,
    // 20) of the edge between the side and the top. By 1 outwards the side has the radius 6 and the top lies at z = 21.
    // The new edge between the two is the arc of radius 6 over the old one and ends beside V in the plane through the
    // axis; neither the rim of the side nor that of the top runs on: they end at the ends of the normals at V, 6/5 V at
    // the height 20 and V at the height 21, and a free edge joins each to the new edge.
    let mut world = World::new();
    let post = column(&mut world, 1, 0.0, 0.0, 5.0, 0.0, 20.0);
    let across = Frame::new(Vec3::new(0.0, 0.0, 18.0), Vec3::X, Vec3::Y).expect("not parallel");
    let tool = column_on(&mut world, 2, across, 4.0, 10.0);
    let body = world.boolean(post, &[tool], BoolOp::Subtract).expect("a groove").bodies[0];
    let faces = side_and_caps(&world, body, Vec3::Z, Vec3::Z);
    assert_eq!(faces.len(), 2, "the side and the top");
    let skins = world
        .offset_faces(&faces, 1.0, |_| name(Token::Body, 9))
        .expect("the rim ends above its vertex");
    let [skin] = skins.as_slice() else {
        panic!("one sheet, not {}", skins.len());
    };
    for sign in [-1.0, 1.0] {
        let out = Vec3::new(sqrt(13.0), sign * sqrt(12.0), 0.0);
        for point in [
            out * 1.2 + Vec3::Z * 21.0,
            out * 1.2 + Vec3::Z * 20.0,
            out + Vec3::Z * 21.0,
        ] {
            assert!(
                world
                    .body(skin.body)
                    .vertices()
                    .any(|v| v.point().coincides(point, 1e-5)),
                "{point:?}"
            );
        }
    }
    name_all(&mut world);
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    assert_eq!(world.deep_check(Some(skin.body)), vec![]);
}

/// Two faces along a fold at x = 10, z = 0 from y = 0 to 10, facing +z and +x: the ground from (0,0) and (10,0) up to
/// the fold, from its end (10,10) along `rim` to (0,14) and back, and the wall upright below the fold down to z = −8.
pub(crate) fn fold_with_rim(world: &mut World, rim: Vec<crate::ProfileSegment>) -> BodyId {
    let corner = |x: f64, y: f64| Vec3::new(x, y, 0.0);
    let mut segments = vec![
        segment(corner(0.0, 0.0), corner(10.0, 0.0), 1),
        segment(corner(10.0, 0.0), corner(10.0, 10.0), 2),
    ];
    segments.extend(rim);
    segments.push(segment(corner(0.0, 14.0), corner(0.0, 0.0), 3));
    let corners = segments
        .iter()
        .map(|s| match s.direction {
            pm_topology::Direction::Along => s.curve.eval(s.t0),
            pm_topology::Direction::Against => s.curve.eval(s.t1),
        })
        .collect();
    let level = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let ground = world
        .planar_sheet(
            Plane::new(level),
            &[ProfileLoop { segments, corners }],
            name(Token::Face, 7),
            name(Token::Body, 7),
        )
        .expect("a ground");
    let upright = [(0.0, 0.0), (0.0, -8.0), (10.0, -8.0), (10.0, 0.0)].map(|(y, z)| Vec3::new(10.0, y, z));
    let wall = flat_faces(world, &[upright.to_vec()], false);
    world.knit(&[ground, wall], false, None).expect("the fold").body
}

/// The rim of [`fold_with_rim`] from the end (10, 10) of the fold back over the wall to (20, `end`), on to (20, 14) and
/// to (0, 14).
fn turned_back_to(end: f64) -> Vec<crate::ProfileSegment> {
    let corners = [(10.0, 10.0), (20.0, end), (20.0, 14.0), (0.0, 14.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
    (0..3)
        .map(|k| segment(corners[k], corners[k + 1], 4 + k as u32))
        .collect()
}

/// The rim of [`fold_with_rim`] from the end (10, 10) of the fold along an arc of radius 2 that leaves it away from the
/// wall and comes back to y = 10 at x = `back`, on to where the arc runs at 45 degrees, and to (20, 14) and (0, 14).
pub(crate) fn bent_back_at(back: f64) -> Vec<crate::ProfileSegment> {
    let half = (back - 10.0) / 2.0;
    let about = Vec3::new(10.0 + half, 10.0 - sqrt(4.0 - half * half), 0.0);
    let circle = Circle::new(Frame::new(about, Vec3::Z, Vec3::X).expect("not parallel"), 2.0);
    let end = circle.eval(FRAC_PI_4);
    vec![
        crate::ProfileSegment {
            t0: FRAC_PI_4,
            t1: PI - acos(half / 2.0),
            curve: Curve::Circle(circle),
            direction: pm_topology::Direction::Against,
            name: name(Token::Arc, 4),
        },
        segment(end, Vec3::new(20.0, 14.0, 0.0), 5),
        segment(Vec3::new(20.0, 14.0, 0.0), Vec3::new(0.0, 14.0, 0.0), 6),
    ]
}

#[test]
fn a_rim_that_bends_over_the_strip_farther_on_is_found_by_the_check_of_the_sheet() {
    // By 1 outwards the ground goes on beyond the fold to x = 11 up to y = 10. The rim leaves the end of the fold away
    // from that strip, so nothing at the vertex tells whether it comes back over it: at x = 11.5 it passes beyond the
    // strip, and the offset is the ground with 10 mm² more and the wall 9 high. At x = 10.8 it cuts the end of the
    // strip: the image of the ground covers a place twice, and its boundary crosses itself there.
    for (back, whole) in [(11.5, true), (10.8, false)] {
        let mut world = World::new();
        let fold = fold_with_rim(&mut world, bent_back_at(back));
        let given = area(&world, fold);
        let faces = faces_of(&world, fold);
        let skins = world
            .offset_faces(&faces, 1.0, |_| name(Token::Body, 9))
            .expect("the vertex tells nothing against it");
        let skin = &skins[0];
        assert_eq!(counts(&world, skin.body), (2, 10, 9), "{back}");
        name_all(&mut world);
        let found = world.deep_check(Some(skin.body));
        if whole {
            assert_eq!(found, vec![]);
            assert!(near(area(&world, skin.body), given + 10.0 + 10.0));
        } else {
            let ground = skin
                .faces
                .iter()
                .map(|&(_, image)| world.face(image))
                .find(|image| image.normal(image.inner_point()).coincides(Vec3::Z, 1e-9))
                .expect("the image of the ground");
            assert!(
                matches!(found[..], [DeepCheckError::LoopsCross { face, .. }] if face == ground.id()),
                "{found:?}"
            );
        }
    }
}

#[test]
fn a_face_that_reaches_over_the_strip_beyond_its_edge_is_refused_at_the_vertex() {
    // The rim of the ground turns back over the wall to (20, 9), in front of the plane y = 10 across the fold. By 1
    // outwards the ground goes on beyond the fold to x = 11 up to y = 10, where its offset lies already beyond the
    // rim: the wall over the ground and the one over the fold share a wedge. By 1 inwards nothing goes on.
    let mut world = World::new();
    let fold = fold_with_rim(&mut world, turned_back_to(9.0));
    let faces = faces_of(&world, fold);
    let before = sizes(&world);
    let failed = world.offset_faces(&faces, 1.0, |_| name(Token::Body, 9)).err();
    let Some(OffsetFacesError::Skin(SkinError::OverlapsAtRim(vertex))) = failed else {
        panic!("the offset covers itself: {failed:?}");
    };
    assert!(
        world
            .vertex(vertex)
            .point()
            .coincides(Vec3::new(10.0, 10.0, 0.0), LINEAR_RESOLUTION)
    );
    assert_eq!(sizes(&world), before, "a failure leaves the world as it was");
    let skins = world
        .offset_faces(&faces, -1.0, |_| name(Token::Body, 9))
        .expect("the ground goes on beyond the wall");
    assert_eq!(counts(&world, skins[0].body), (2, 10, 9));
    let found = area(&world, skins[0].body);
    assert!(near(found, 185.0 + 80.0 - 20.0), "{found}");
}

#[test]
fn the_strips_beyond_two_edges_of_a_face_that_looks_inwards_are_refused_at_their_vertex() {
    // An L-shaped ground, whose corner V = (10, 10, 0) looks into it, with a wall down from either side of that corner.
    // The walls part from V downwards. By 1 outwards the ground goes on beyond both edges, and both strips cover the
    // square beside V.
    let at = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
    let faces = [
        vec![
            at(0.0, 0.0, 0.0),
            at(20.0, 0.0, 0.0),
            at(20.0, 10.0, 0.0),
            at(10.0, 10.0, 0.0),
            at(10.0, 20.0, 0.0),
            at(0.0, 20.0, 0.0),
        ],
        vec![
            at(10.0, 10.0, 0.0),
            at(20.0, 10.0, 0.0),
            at(20.0, 10.0, -8.0),
            at(12.0, 10.0, -8.0),
        ],
        vec![
            at(10.0, 20.0, 0.0),
            at(10.0, 10.0, 0.0),
            at(10.0, 12.0, -8.0),
            at(10.0, 20.0, -8.0),
        ],
    ];
    let mut world = World::new();
    let sheet = flat_faces(&mut world, &faces, false);
    let given = faces_of(&world, sheet);
    let failed = world.offset_faces(&given, 1.0, |_| name(Token::Body, 9)).err();
    let Some(OffsetFacesError::Skin(SkinError::OverlapsAtRim(vertex))) = failed else {
        panic!("the strips share a square: {failed:?}");
    };
    assert!(
        world
            .vertex(vertex)
            .point()
            .coincides(at(10.0, 10.0, 0.0), LINEAR_RESOLUTION)
    );
}

#[test]
fn a_sheet_ends_where_the_normals_at_its_rim_end() {
    // The wall ends in the plane y = 10 across the fold, the ground goes on beyond it: along a slanted rim, along the
    // arc of a rounded corner that is tangent to the fold, along a rim that turns back at the fold, in the plane
    // itself, or along one that turns back less, with a wedge between it and the plane. By 1 inwards the offset of the
    // ground is cut by that of the wall in a strip of 1 × 10 along the fold, not beyond it: a free edge in the plane y
    // = 10 leads from the end of the new fold to the image of the vertex. By 1 outwards both offsets run on to the new
    // fold, 10 long, and the strip is added. There the same free edge bounds the ground; where the rim turns back it
    // runs on up to the new fold instead.
    let corner = |x: f64, y: f64| Vec3::new(x, y, 0.0);
    let slanted = vec![segment(corner(10.0, 10.0), corner(0.0, 14.0), 4)];
    let about = Frame::new(corner(6.0, 10.0), Vec3::Z, Vec3::X).expect("not parallel");
    let rounded = vec![
        crate::ProfileSegment {
            curve: Curve::Circle(Circle::new(about, 4.0)),
            t0: 0.0,
            t1: FRAC_PI_2,
            direction: pm_topology::Direction::Along,
            name: name(Token::Arc, 4),
        },
        segment(corner(6.0, 14.0), corner(0.0, 14.0), 5),
    ];
    let turned = vec![
        segment(corner(10.0, 10.0), corner(20.0, 10.0), 4),
        segment(corner(20.0, 10.0), corner(20.0, 14.0), 5),
        segment(corner(20.0, 14.0), corner(0.0, 14.0), 6),
    ];
    let wedged = turned_back_to(11.0);
    for (rim, ground, inwards, outwards) in [
        (slanted, 120.0, (2, 8, 7), (2, 8, 7)),
        (rounded, 140.0 - 16.0 + 4.0 * PI, (2, 9, 8), (2, 9, 8)),
        (turned, 180.0, (2, 10, 9), (2, 9, 8)),
        (wedged, 175.0, (2, 10, 9), (2, 10, 9)),
    ] {
        let mut base = World::new();
        let fold = fold_with_rim(&mut base, rim);
        for (distance, expected) in [(-1.0, inwards), (1.0, outwards)] {
            let mut world = base.clone();
            let faces = faces_of(&world, fold);
            let skins = world
                .offset_faces(&faces, distance, |_| name(Token::Body, 9))
                .expect("the wall ends in the plane across the fold");
            let [skin] = &skins[..] else {
                panic!("one sheet, not {}", skins.len());
            };
            assert_eq!(counts(&world, skin.body), expected, "{ground} by {distance}");
            let whole = ground + 80.0 + 20.0 * distance;
            let found = area(&world, skin.body);
            assert!(near(found, whole), "{ground} by {distance}: {found} instead of {whole}");
            let tip = Vec3::new(10.0 + distance, 10.0, distance);
            assert!(has_vertex(&world, skin.body, tip), "{ground} by {distance}");
            let turns_outwards = ground == 180.0 && distance > 0.0;
            assert_eq!(
                has_vertex(&world, skin.body, Vec3::new(10.0, 10.0, distance)),
                !turns_outwards,
                "{ground} by {distance}"
            );
            name_all(&mut world);
            assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
            assert_eq!(world.deep_check(Some(skin.body)), vec![]);
        }
    }
}

/// The fold of [`fold_with_rim`] with the slanted rim from its end (10, 10) to (0, 14), its ground divided by a
/// straight edge from there to (0, `to`): two faces of one plane, the first of the fold.
pub(crate) fn fold_with_a_divided_ground(world: &mut World, to: f64) -> BodyId {
    let [end, far, divided] = [(10.0, 10.0), (0.0, 14.0), (0.0, to)].map(|(x, y)| Vec3::new(x, y, 0.0));
    let ground = vec![Vec3::ZERO, Vec3::new(10.0, 0.0, 0.0), end, divided];
    let upright = [(0.0, 0.0), (0.0, -8.0), (10.0, -8.0), (10.0, 0.0)].map(|(y, z)| Vec3::new(10.0, y, z));
    flat_faces(world, &[ground, vec![end, far, divided], upright.to_vec()], false)
}

/// Three faces: a square ground of 10 × 10 facing +z, a wall upright below its side x = 10, 8 high and facing +x, and a
/// quarter of a cylinder of radius 3 in which the ground goes on downwards beyond its side y = 10, or beyond y = 0
/// where `at_start`.
pub(crate) fn fold_into_a_round(world: &mut World, at_start: bool) -> BodyId {
    let ground = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
    let upright = [(0.0, 0.0), (0.0, -8.0), (10.0, -8.0), (10.0, 0.0)].map(|(y, z)| Vec3::new(10.0, y, z));
    let flats = flat_faces(world, &[ground.to_vec(), upright.to_vec()], false);
    // From straight up (u = 0) away from the ground, along x from 0 to 10.
    let (y, axis, along) = if at_start {
        (0.0, Vec3::X, (0.0, 10.0))
    } else {
        (10.0, -Vec3::X, (-10.0, 0.0))
    };
    let frame = Frame::new(Vec3::new(0.0, y, -3.0), axis, Vec3::Z).expect("not parallel");
    let round = strip(
        world,
        &Surface::Cylinder(Cylinder::new(frame, 3.0)),
        (0.0, FRAC_PI_2),
        along,
    );
    world
        .knit(&[flats, round], false, None)
        .expect("the round begins at a side of the ground")
        .body
}

#[test]
fn a_face_that_ends_in_the_plane_across_a_cut_hands_on_to_the_one_across_its_smooth_edge() {
    // By 1 inwards the wall ends in the plane across the fold and cuts the ground in a strip of 1 × 10 along the fold,
    // not beyond it. Where an edge of the ground runs in that plane, the first face of the ground ends at the tip, and
    // the face across goes on from the image of the vertex; where it runs beyond the plane, the first goes on itself.
    for to in [10.0, 12.0] {
        let mut world = World::new();
        let fold = fold_with_a_divided_ground(&mut world, to);
        let faces = faces_of(&world, fold);
        let skins = world
            .offset_faces(&faces, -1.0, |_| name(Token::Body, 9))
            .expect("the wall ends in the plane across the fold");
        let skin = skins[0].body;
        // The four corners of the wall, two more of the first face of the ground and two of the second.
        assert_eq!(counts(&world, skin), (3, 10, 8), "{to}");
        assert!(near(area(&world, skin), 120.0 + 80.0 - 20.0), "{to}");
        for corner in [
            Vec3::new(9.0, 10.0, -1.0),
            Vec3::new(10.0, 10.0, -1.0),
            Vec3::new(0.0, to, -1.0),
        ] {
            assert!(has_vertex(&world, skin, corner), "{to}: {corner:?}");
        }
        name_all(&mut world);
        assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
        assert_eq!(world.deep_check(Some(skin)), vec![]);
    }
    // Before the plane the new fold crosses the image of the edge.
    let mut world = World::new();
    let fold = fold_with_a_divided_ground(&mut world, 5.0);
    let faces = faces_of(&world, fold);
    let before = sizes(&world);
    let failed = world.offset_faces(&faces, -1.0, |_| name(Token::Body, 9));
    let Err(OffsetFacesError::Skin(SkinError::OverlapsAtRim(vertex))) = failed else {
        panic!("the new fold crosses the edge: {failed:?}");
    };
    assert!(
        world
            .vertex(vertex)
            .point()
            .coincides(Vec3::new(10.0, 10.0, 0.0), 1e-12)
    );
    assert_eq!(sizes(&world), before);

    // The same where the face across is a round tangent to the ground, at either end of the fold.
    for at_start in [false, true] {
        let mut world = World::new();
        let fold = fold_into_a_round(&mut world, at_start);
        let faces = faces_of(&world, fold);
        let skins = world
            .offset_faces(&faces, -1.0, |_| name(Token::Body, 9))
            .expect("the wall ends in the plane across the fold");
        let skin = skins[0].body;
        // The round has three corners of its own.
        assert_eq!(counts(&world, skin), (3, 11, 9), "{at_start}");
        assert!(near(area(&world, skin), 100.0 + 80.0 - 20.0 + 10.0 * PI), "{at_start}");
        name_all(&mut world);
        assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
        assert_eq!(world.deep_check(Some(skin)), vec![]);
    }
}

/// A floor in z = 0, facing +z, whose straight rim y = -5 runs tangentially into the foot of a round wall of radius 5
/// about the z axis, 10 high, which stands on it: the floor lies between y = -5 and y = 0 from the wall to x = 20.
pub(crate) fn floor_with_a_round_wall(world: &mut World) -> BodyId {
    let arc = crate::ProfileSegment {
        curve: Curve::Circle(Circle::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
            5.0,
        )),
        t0: -FRAC_PI_2,
        t1: 0.0,
        direction: pm_topology::Direction::Against,
        name: name(Token::Arc, 4),
    };
    let p = [(0.0, -5.0), (20.0, -5.0), (20.0, 0.0), (5.0, 0.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
    let mut segments: Vec<crate::ProfileSegment> = (0..3).map(|i| segment(p[i], p[i + 1], i as u32 + 1)).collect();
    segments.push(arc);
    let loops = [ProfileLoop {
        segments,
        corners: p.to_vec(),
    }];
    let about = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let floor = world
        .planar_sheet(Plane::new(about), &loops, name(Token::Face, 1), name(Token::Body, 1))
        .expect("a floor");
    let wall = world
        .surface_sheet(
            Surface::Cylinder(Cylinder::new(about, 5.0)),
            &[[(-FRAC_PI_2, 0.0), (0.0, 0.0), (0.0, 10.0), (-FRAC_PI_2, 10.0)]
                .map(|(u, v)| Vec2::new(u, v))
                .to_vec()],
            Facing::Outward,
            name(Token::Face, 2),
            name(Token::Body, 2),
        )
        .expect("corners apart");
    world
        .knit(&[floor, wall], false, None)
        .expect("one edge in common")
        .body
}

#[test]
fn a_round_wall_goes_on_beyond_the_rim_of_the_floor_tangent_to_its_foot() {
    // By 1 the floor lies at z = 1 and the wall has the radius 6. The floor ends at its rim: the wall is cut at z = 1
    // from (6, 0) to (√11, -5), goes down along y = -5 to its own foot at z = 0 and along that to (0, -6).
    let mut world = World::new();
    let sheet = floor_with_a_round_wall(&mut world);
    let faces = faces_of(&world, sheet);
    let skins = world
        .offset_faces(&faces, 1.0, |_| name(Token::Body, 9))
        .expect("the wall goes on beyond the floor");
    let skin = skins[0].body;
    let cut = acos(5.0 / 6.0);
    let behind = (36.0 * cut - 5.0 * sqrt(11.0)) / 2.0;
    let expected = 100.0 - (9.0 * PI - behind) + 6.0 * (10.0 * FRAC_PI_2 - (FRAC_PI_2 - cut));
    let found = area(&world, skin);
    assert!(
        (found - expected).abs() < 400.0 * LINEAR_RESOLUTION,
        "{found} for {expected}"
    );
    for corner in [
        Vec3::new(sqrt(11.0), -5.0, 1.0),
        Vec3::new(sqrt(11.0), -5.0, 0.0),
        Vec3::new(0.0, -6.0, 0.0),
    ] {
        assert!(has_vertex(&world, skin, corner), "{corner:?}");
    }
    name_all(&mut world);
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    assert_eq!(world.deep_check(Some(skin)), vec![]);
}

/// The post of the radius 3 at the floor z = 0 that widens upwards by 45° about the z axis.
fn widening_post() -> Surface {
    let about = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    Surface::Cone(Cone::new(about, 3.0, FRAC_PI_4))
}

/// The round of the radius 1 between `post` and `floor` along their edge `foot` over [t0, t1], its balls below the
/// post. With the distance along its normal that grows its balls by 1.
fn round_at_the_foot(post: Surface, floor: Surface, foot: Curve, (t0, t1): (f64, f64)) -> (Surface, f64) {
    let start = BlendStart::Edge(seeds(&post, &floor, &foot, t0));
    let round = BlendSurface::new(
        BlendSupport::Surface(post, NormalSide::Positive),
        BlendSupport::Surface(floor, NormalSide::Positive),
        circular(Law::Constant(1.0)),
        foot,
        t0,
        t1,
        start,
    )
    .expect("a cross section everywhere");
    let middle = (t0 + t1) / 2.0;
    let centre = round.section_at(middle).expect("a cross section").ball;
    let round = Surface::Blend(Arc::new(round));
    let away = round.eval(middle, 0.0) - centre;
    let grows = if round.normal(middle, 0.0).dot(away) > 0.0 {
        1.0
    } else {
        -1.0
    };
    (round, grows)
}

/// The round at the foot of the widening post on the floor z = 0, over a turn of 0.5 to 2.0 rad of the foot. With the
/// distance along its normal that grows its balls by 1.
///
/// The wedge between the floor and the post opens by 45°, so the centres lie at the height 1 on the circle of the
/// radius 3 + 1 / tan 22.5° = 4 + √2 about the axis. Seen from a centre the floor lies at −90°, the post at 135° and
/// the axis at 180°, between the two: a ball grown to more than 4 + √2 about the same centre reaches over the axis, and
/// the band folds around that direction, while its contact with the post, (4 + √2 + 1) / √2 away from it, stays short
/// of the axis. The place v = 0 lies at −157.5°, towards the foot.
pub(crate) fn round_under_a_widening_post() -> (Surface, f64) {
    let about = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let floor = Surface::Plane(Plane::new(about));
    let foot = Curve::Circle(Circle::new(about, 3.0));
    round_at_the_foot(widening_post(), floor, foot, (0.5, 2.0))
}

/// The round at the foot of the widening post on a floor through the origin that rises by γ = 20° towards +y, over the
/// foot within 1.2 rad of its upper end. With the distance along its normal that grows its balls by 1.
///
/// The floor cuts the post in an ellipse of the semi-axes 3 cos γ / cos 2γ = 3.680 along the slope and
/// 3 cos γ / √cos 2γ = 3.221 across it, about the point 3 sin γ / cos 2γ = 1.339 up the slope; its parameter is 0 at
/// the upper end. The centres of the balls run on the ellipse that the floor and the post moved by 1 cut, bent with a
/// radius of 5.148 at that end and of 7.409 at the places of the foot 1 rad from it. There the wedge between the floor
/// and the post opens by 25° (35.7° at 1 rad): the band, 155° wide, holds the principal normal of the path of the
/// centres, 12.5° from its middle towards the post, and the offset folds where a grown ball is larger than the radius
/// of curvature of the path in the direction of that normal. The path has no symmetry about the axis of the post, and
/// a grown ball stays clear of that axis: at the upper end its centre lies 8.613 from it.
pub(crate) fn round_on_a_tilted_floor() -> (Surface, f64) {
    let (sin_tilt, cos_tilt) = sin_cos_degrees(20.0);
    let (up, slope) = (Vec3::new(0.0, -sin_tilt, cos_tilt), Vec3::new(0.0, cos_tilt, sin_tilt));
    let floor = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, up, Vec3::X).expect("not parallel")));
    let cos_twice = cos_tilt * cos_tilt - sin_tilt * sin_tilt;
    let centre = slope * (3.0 * sin_tilt / cos_twice);
    let foot = Curve::Ellipse(Ellipse::new(
        Frame::new(centre, up, slope).expect("perpendicular"),
        3.0 * cos_tilt / cos_twice,
        3.0 * cos_tilt / sqrt(cos_twice),
    ));
    round_at_the_foot(widening_post(), floor, foot, (-1.2, 1.2))
}

/// A sheet on `surface` over [u0, u1] × [v0, v1] of its parameters.
pub(crate) fn strip(world: &mut World, surface: &Surface, (u0, u1): (f64, f64), (v0, v1): (f64, f64)) -> BodyId {
    world
        .surface_sheet(
            surface.clone(),
            &[[(u0, v0), (u1, v0), (u1, v1), (u0, v1)]
                .map(|(u, v)| Vec2::new(u, v))
                .to_vec()],
            Facing::Outward,
            name(Token::Face, 1),
            name(Token::Body, 1),
        )
        .expect("corners apart")
}

#[test]
fn a_round_has_no_skin_where_its_band_folds_inside_the_face() {
    // The round on the tilted floor over 1 rad of the foot to either side of its upper end and 1 rad to either side of
    // the middle of the band. Grown by 3 the balls have the radius 4, below the radius of curvature of the path of the
    // centres everywhere: the face has a skin, which does not fold. Grown by 5 they have 6: the band folds where the
    // path bends with less than 6, within about 0.45 rad of the upper end, and at that end from 18.4° on the side of
    // the floor to 43.4° on the side of the post of the middle of the band, inside the face; its edges, where the path
    // bends with 7.409, stay clear of it. The offset of a round is exact and compared only with the radius of its
    // balls and the offsets of its supports: the fold is found in the face of the skin.
    let (round, grows) = round_on_a_tilted_floor();
    let mut world = World::new();
    let body = strip(&mut world, &round, (-1.0, 1.0), (-1.0, 1.0));
    let skin = skin_of(&mut world, body, 3.0 * grows);
    let grown = faces_of(&world, skin);
    assert_eq!(world.fold_check_faces(&grown), vec![]);
    let mut world = World::new();
    let body = strip(&mut world, &round, (-1.0, 1.0), (-1.0, 1.0));
    let face = faces_of(&world, body)[0];
    let before = sizes(&world);
    let failed = world.offset_faces(&[face], 5.0 * grows, |_| name(Token::Body, 9));
    assert_eq!(failed, Err(SkinError::SurfaceEnds(face).into()));
    assert_eq!(sizes(&world), before, "a failure leaves the world as it was");
}

#[test]
fn a_round_whose_grown_edges_meet_on_the_axis_has_no_skin() {
    // The radius 1 throughout, the centres on the circle of 4 + √2 about the axis. Grown by 4 the whole band has a
    // skin, at the distance 5 from that circle. Grown by 5 every cross section of the band is an arc of 6 that passes
    // the axis at the height 1 + √(36 − (4 + √2)²) = 3.59: the edges at u = 0.6 and u = 1.9 meet there, and the loops
    // of the skin cross before its fold is asked.
    let (round, grows) = round_under_a_widening_post();
    let from_centres = |p: Vec3| {
        let rho = Vec3::new(p.x, p.y, 0.0).length();
        Vec3::new(rho - (4.0 + sqrt(2.0)), 0.0, p.z - 1.0).length()
    };
    let mut world = World::new();
    let body = strip(&mut world, &round, (0.6, 1.9), (-1.1, 1.1));
    let skin = skin_of(&mut world, body, 4.0 * grows);
    assert!(
        world
            .body(skin)
            .vertices()
            .all(|v| (from_centres(v.point()) - 5.0).abs() < LINEAR_RESOLUTION)
    );
    let mut world = World::new();
    let body = strip(&mut world, &round, (0.6, 1.9), (-1.1, 1.1));
    let face = faces_of(&world, body)[0];
    let before = sizes(&world);
    let failed = world.offset_faces(&[face], 5.0 * grows, |_| name(Token::Body, 9));
    assert_eq!(failed, Err(SkinError::LoopsPass(face).into()));
    assert_eq!(sizes(&world), before, "a failure leaves the world as it was");
}

#[test]
fn a_round_that_folds_only_outside_its_face_has_a_skin() {
    // The same balls of the radius 6: the band folds where a place lies within acos((4 + √2) / 6) = 25.5° of the
    // direction of the axis, 22.5° from v = 0 on the side of the post. The side of the floor, |v| from 0.2 to 1.1,
    // stays clear of it, and a face there has its skin, at the distance 6 from the circle of the centres, though the
    // band it is a part of folds.
    let (round, grows) = round_under_a_widening_post();
    let side = if round.eval(1.0, 1.1).z < round.eval(1.0, -1.1).z {
        (0.2, 1.1)
    } else {
        (-1.1, -0.2)
    };
    let mut world = World::new();
    let body = strip(&mut world, &round, (0.6, 1.9), side);
    let skin = skin_of(&mut world, body, 5.0 * grows);
    let Surface::Blend(grown) = world.body(skin).faces().next().expect("a face").surface().clone() else {
        panic!("the offset of a round is a round");
    };
    assert!(grown.band_folds(0.6, 1.9).is_some(), "the band folds beside the face");
    for v in world.body(skin).vertices() {
        let rho = Vec3::new(v.point().x, v.point().y, 0.0).length();
        let d = Vec3::new(rho - (4.0 + sqrt(2.0)), 0.0, v.point().z - 1.0).length();
        assert!((d - 6.0).abs() < LINEAR_RESOLUTION, "{d}");
    }
}

#[test]
fn a_wall_cut_away_from_both_sides_collapses() {
    // Three walls as a U, the middle one 20 wide. Towards the inside by 9 it is 2 wide; by 12 the walls beside it
    // would pass each other, and its edges would turn around.
    let u = [-Vec3::X, -Vec3::Y, Vec3::X];
    let mut world = World::new();
    let body = sides(&mut world, &u);
    let skin = skin_of(&mut world, body, -9.0);
    assert!(
        near(area(&world, skin), (1.0 + 2.0 + 1.0) * 30.0),
        "{}",
        area(&world, skin)
    );
    let mut world = World::new();
    let body = sides(&mut world, &u);
    let faces = faces_of(&world, body);
    let before = sizes(&world);
    let failed = world.offset_faces(&faces, -12.0, |_| name(Token::Body, 9));
    assert!(
        matches!(failed, Err(OffsetFacesError::Skin(SkinError::Collapses(_)))),
        "{failed:?}"
    );
    assert_eq!(sizes(&world), before, "a failure leaves the world as it was");
}

/// A pyramid of four sides with its apex at (0, 0, 10) over the points `base` of the ground plane, without its
/// bottom, as one sheet that faces outwards.
pub(crate) fn pyramid(world: &mut World, base: [(f64, f64); 4]) -> BodyId {
    triangles_around(
        world,
        Vec3::new(0.0, 0.0, 10.0),
        base.map(|(x, y)| Vec3::new(x, y, 0.0)),
    )
}

/// The flat faces bounded by `polygons`, each facing the side from which its corners run counterclockwise, knit along
/// the sides they share: a solid (`closed`), or a sheet.
pub(crate) fn flat_faces(world: &mut World, polygons: &[Vec<Vec3>], closed: bool) -> BodyId {
    let sheets: Vec<BodyId> = polygons
        .iter()
        .zip(1..)
        .map(|(corners, number)| {
            let normal = Vec3::area_vector(corners.iter().copied())
                .normalized()
                .expect("a polygon of an area");
            let along = (corners[1] - corners[0]).normalized().expect("apart");
            let frame = Frame::new(corners[0], normal, along).expect("not parallel");
            let segments = (0..corners.len())
                .map(|k| segment(corners[k], corners[(k + 1) % corners.len()], 10 * number + k as u32))
                .collect();
            let corners = corners.clone();
            world
                .planar_sheet(
                    Plane::new(frame),
                    &[ProfileLoop { segments, corners }],
                    name(Token::Face, number),
                    name(Token::Body, number),
                )
                .expect("a polygon")
        })
        .collect();
    world
        .knit(&sheets, closed, None)
        .expect("faces that share their edges")
        .body
}

/// The four triangles from `apex` to the sides of the quadrilateral `base`, as one sheet whose faces face the side from
/// which `base` runs counterclockwise.
fn triangles_around(world: &mut World, apex: Vec3, base: [Vec3; 4]) -> BodyId {
    let sides: Vec<Vec<Vec3>> = (0..4).map(|k| vec![base[k], base[(k + 1) % 4], apex]).collect();
    let pyramid = flat_faces(world, &sides, false);
    assert_eq!(counts(world, pyramid), (4, 8, 5));
    pyramid
}

/// Four flat faces around `apex`, as one sheet that faces the side from which the points `towards` run counterclockwise
/// about it. Four edges run from the apex towards these points, each `length` long, and between two neighbours lies the
/// quadrilateral with a right angle at the end of either: the boundary leaves every edge in the plane across it.
fn kites_around(world: &mut World, apex: Vec3, towards: [Vec3; 4], length: f64) -> BodyId {
    let along = towards.map(|point| (point - apex).normalized().expect("apart from the apex"));
    let kites: Vec<Vec<Vec3>> = (0..4)
        .map(|k| {
            let (a, b) = (along[k], along[(k + 1) % 4]);
            let far = (a + b) * (length / (1.0 + a.dot(b)));
            vec![apex + a * length, apex + far, apex + b * length, apex]
        })
        .collect();
    let sheet = flat_faces(world, &kites, false);
    assert_eq!(counts(world, sheet), (4, 12, 9));
    sheet
}

#[test]
fn four_faces_whose_offsets_share_a_point_keep_their_vertex() {
    // A pyramid over a square with its corners 10 from the axis: its sides are the planes ±x ± y + z = 10, and their
    // offsets by 1 the planes ±x ± y + z = 10 + √3, which share the point (0, 0, 10 + √3), the one point over the apex.
    // At the foot every edge ends in the plane across it: the one down to (10, 0, 0) in x − z = 10, between the tip
    // (10 + √3 / 2, 0, √3 / 2) on both planes and the images (10 + 1 / √3, ±1 / √3, 1 / √3) of the vertex. So a side,
    // an equilateral triangle of the edge 10 √2, keeps its area 50 √3 and gets over each of its two edges a strip of
    // the width 1 / √2, 10 √2 long at the triangle and √6 / 2 longer at the new edge, which runs up to the new apex.
    let mut world = World::new();
    let body = pyramid(&mut world, [(10.0, 0.0), (0.0, 10.0), (-10.0, 0.0), (0.0, -10.0)]);
    name_all(&mut world);
    let faces = faces_of(&world, body);
    let skins = world
        .offset_faces(&faces, 1.0, |_| name(Token::Body, 9))
        .expect("the planes meet in a point");
    let skin = skins[0].body;
    // At each of the four vertices of the boundary two more edges and two more points.
    assert_eq!(counts(&world, skin), (4, 8 + 2 * 4, 5 + 2 * 4));
    let root = sqrt(3.0);
    assert!(has_vertex(&world, skin, Vec3::new(0.0, 0.0, 10.0 + root)));
    assert!(has_vertex(&world, skin, Vec3::new(10.0 + root / 2.0, 0.0, root / 2.0)));
    for side in [1.0, -1.0] {
        assert!(has_vertex(
            &world,
            skin,
            Vec3::new(10.0 + 1.0 / root, side / root, 1.0 / root)
        ));
    }
    let strip = (10.0 * SQRT_2 + sqrt(6.0) / 4.0) / SQRT_2;
    let expected = 4.0 * (50.0 * root + 2.0 * strip);
    assert!(near(area(&world, skin), expected), "{}", area(&world, skin));
    name_all(&mut world);
    assert_eq!(world.deep_check(Some(skin)), vec![], "the full check");
}

#[test]
fn faces_that_share_no_edge_have_a_skin_each() {
    // Of a pyramid two opposite sides, which share its apex and no edge: two sheets. With the sides between them they
    // hang together.
    let mut world = World::new();
    let body = pyramid(&mut world, [(10.0, 0.0), (0.0, 10.0), (-10.0, 0.0), (0.0, -10.0)]);
    name_all(&mut world);
    let faces = faces_of(&world, body);
    let beside = |a: FaceId, b: FaceId| {
        let lanes = world.face(a).lanes();
        lanes
            .filter_map(|lane| lane.partner())
            .any(|lane| lane.face().id() == b)
    };
    let (first, second) = faces
        .iter()
        .flat_map(|&a| faces.iter().map(move |&b| (a, b)))
        .find(|&(a, b)| a < b && !beside(a, b))
        .expect("opposite sides share no edge");
    let skins = world
        .offset_faces(&[first, second], 1.0, |_| name(Token::Body, 9))
        .expect("planes have offsets");
    assert_eq!(skins.len(), 2, "a sheet per face");
    for (skin, face) in skins.iter().zip([first, second]) {
        assert_eq!(counts(&world, skin.body), (1, 3, 3), "a triangle of its own");
        assert_eq!(skin.faces[0].0, face, "in the order of the faces given");
    }
    let skins = world
        .offset_faces(&faces, 1.0, |_| name(Token::Body, 9))
        .expect("planes have offsets");
    assert_eq!(skins.len(), 1, "the sides between hold both");
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
}

/// The points of the faces' offsets around `apex` that lie below all of them: what the corner of the solid below
/// the planes of `faces`, moved by `distance`, is, computed from the planes alone.
fn corner_points(world: &World, faces: &[FaceId], apex: Vec3, distance: f64) -> Vec<Vec3> {
    let planes: Vec<(Vec3, f64)> = faces
        .iter()
        .map(|&f| {
            let face = world.face(f);
            let uv = face.lanes().next().expect("a lane").start_uv();
            let flip = if face.facing() == Facing::Outward { 1.0 } else { -1.0 };
            let normal = face.surface().normal(uv.x, uv.y) * flip;
            (normal, normal.dot(apex) + distance)
        })
        .collect();
    let mut points = Vec::new();
    for a in 0..planes.len() {
        for b in a + 1..planes.len() {
            for c in b + 1..planes.len() {
                let ((na, da), (nb, db), (nc, dc)) = (planes[a], planes[b], planes[c]);
                let det = na.dot(nb.cross(nc));
                let point = (nb.cross(nc) * da + nc.cross(na) * db + na.cross(nb) * dc) * (1.0 / det);
                if planes.iter().all(|(n, d)| n.dot(point) <= d + 1e-9) {
                    points.push(point);
                }
            }
        }
    }
    points
}

#[test]
fn faces_whose_offsets_meet_in_no_point_split_a_vertex() {
    // The upper part of a pyramid without symmetry: the offsets of its sides are four planes that share no point.
    // Outwards and inwards two of them become neighbours: the new corner is that of the solid below the four planes,
    // two points and a ridge. At the foot every edge ends in the plane across it, in which both sides end as well.
    for distance in [1.0, -1.0] {
        let mut world = World::new();
        let apex = Vec3::new(0.0, 0.0, 10.0);
        let base = [(10.0, 0.0), (0.0, 10.0), (-6.0, 0.0), (0.0, -4.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
        let body = kites_around(&mut world, apex, base, 10.0);
        name_all(&mut world);
        let faces = faces_of(&world, body);
        let expected = corner_points(&world, &faces, apex, distance);
        assert_eq!(expected.len(), 2, "{expected:?}");
        let skins = world
            .offset_faces(&faces, distance, |_| name(Token::Body, 9))
            .expect("the vertex splits");
        let skin = &skins[0];
        for point in expected {
            assert!(has_vertex(&world, skin.body, point), "{point:?}");
        }
        assert_eq!(
            counts(&world, skin.body),
            (4, 12 + 1, 9 + 1),
            "a ridge and a point more"
        );
        // The boundary of every face moves with its plane; the free edges lie along the edges between two faces.
        for &(old, new) in &skin.edges {
            let (old, new) = (world.edge(old), world.edge(new));
            if old.lanes().count() == 2 {
                continue;
            }
            let lane = old.lanes().next().expect("a boundary edge has a lane");
            let uv = lane.pcurve().eval(old.t0());
            let flip = if lane.face().facing() == Facing::Outward {
                1.0
            } else {
                -1.0
            };
            let moved = lane.face().surface().normal(uv.x, uv.y) * (flip * distance);
            let start = old.start().expect("an open edge").point() + moved;
            let along = (old.end().expect("an open edge").point() + moved - start)
                .normalized()
                .expect("an edge of a length");
            for end in [new.start(), new.end()] {
                let off = end.expect("an open edge").point() - start;
                assert!(off.cross(along).length() < 1e-9, "{off:?} along {along:?}");
            }
        }
        assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
        name_all(&mut world);
        assert_eq!(world.deep_check(Some(skin.body)), vec![], "the full check");
    }
}

/// The four-sided pyramid with its base on the ground plane, closed as a solid.
pub(crate) fn closed_pyramid(world: &mut World) -> BodyId {
    let base = [(10.0, 0.0), (0.0, 10.0), (-6.0, 0.0), (0.0, -4.0)];
    let base = base.map(|(x, y)| Vec3::new(x, y, 0.0));
    let apex = Vec3::new(0.0, 0.0, 10.0);
    let sides = (0..4).map(|k| vec![base[k], base[(k + 1) % 4], apex]);
    let bottom = base.iter().rev().copied().collect();
    let faces: Vec<Vec<Vec3>> = sides.chain([bottom]).collect();
    flat_faces(world, &faces, true)
}

#[test]
fn a_solid_whose_offset_splits_a_vertex_is_the_solid_between_its_planes() {
    // The same pyramid closed by its base, with every face moved inwards by 1: the solid below the four planes and above
    // the base. Its volume against the count of the cells of a grid inside all of them.
    let mut world = World::new();
    let body = closed_pyramid(&mut world);
    name_all(&mut world);
    let offset = world
        .offset_solid(body, |_| FaceImage::offset(-1.0), keep)
        .expect("the solid has an offset");
    let [offset] = offset.as_slice() else {
        panic!("one solid, got {offset:?}");
    };
    assert_eq!(counts(&world, *offset), (5, 8 + 1, 5 + 1), "a ridge and a vertex more");
    name_all(&mut world);
    assert_eq!(world.deep_check(Some(*offset)), vec![], "the full check");
    // The sides x / a + y / b + z / 10 ≤ 1, moved by 1.
    let inside = |p: Vec3| {
        let side = |a: f64, b: f64| {
            let length = sqrt(1.0 / (a * a) + 1.0 / (b * b) + 0.01);
            p.x / a + p.y / b + p.z / 10.0 <= 1.0 - length
        };
        p.z >= 1.0 && side(10.0, 10.0) && side(-6.0, 10.0) && side(-6.0, -4.0) && side(10.0, -4.0)
    };
    let cell = 0.1;
    let mut cells = 0usize;
    for i in 0..160 {
        for j in 0..140 {
            for k in 0..80 {
                let at = |m: i32, from: f64| from + (f64::from(m) + 0.5) * cell;
                cells += usize::from(inside(Vec3::new(at(i, -6.0), at(j, -4.0), at(k, 1.0))));
            }
        }
    }
    let expected = cells as f64 * cell * cell * cell;
    let found = volume(&world, *offset);
    assert!((found - expected).abs() < 0.01 * expected, "{found} against {expected}");
}

#[test]
fn faces_that_form_a_saddle_split_no_vertex() {
    // Around an apex the corners alternately above and below it: each of the two splits turns no face over, so neither
    // is the one.
    let mut world = World::new();
    let corners = [
        (10.0, 0.0, 6.0),
        (0.0, 10.0, -5.0),
        (-9.0, 0.0, 7.0),
        (0.0, -11.0, -8.0),
    ];
    let body = kites_around(
        &mut world,
        Vec3::ZERO,
        corners.map(|(x, y, z)| Vec3::new(x, y, z)),
        10.0,
    );
    let faces = faces_of(&world, body);
    let before = sizes(&world);
    let failed = world.offset_faces(&faces, 1.0, |_| name(Token::Body, 9));
    assert!(
        matches!(failed, Err(OffsetFacesError::Skin(SkinError::VertexSplits(_)))),
        "{failed:?}"
    );
    assert_eq!(sizes(&world), before, "a failure leaves the world as it was");
}

/// The offset of the solid `body` with the distance `distance` per face, checked: a valid solid with the topology of
/// the body.
fn solid_offset(world: &mut World, body: BodyId, distance: impl Fn(FaceId) -> f64) -> BodyId {
    name_all(world);
    let before = counts(world, body);
    let offset = world
        .offset_solid(
            body,
            |face| FaceImage::offset(distance(face)),
            |cell| match cell {
                SkinCell::Body => name(Token::Body, 9),
                SkinCell::Face(_, source) => Name::created(name(Token::Hollow, 9), Token::Offset, vec![source.clone()]),
                SkinCell::Step(_, source) => Name::created(
                    name(Token::Hollow, 9),
                    Token::Side,
                    source.into_iter().cloned().collect(),
                ),
            },
        )
        .expect("the solid has an offset");
    let [offset] = offset.as_slice() else {
        panic!("one solid, got {offset:?}");
    };
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    assert_eq!(world.body(*offset).kind(), BodyKind::Solid);
    assert_eq!(counts(world, *offset), before, "the topology stays");
    assert_eq!(counts(world, body), before, "the solid given stays");
    name_all(world);
    assert_eq!(world.deep_check(Some(*offset)), vec![], "the full check");
    *offset
}

/// The regularized offset of the solid `body` with the distance `distance` per face, checked: valid solids, the solid
/// given unchanged and no piece of the decomposition left. Its solids.
fn regular_offset(world: &mut World, body: BodyId, distance: impl Fn(FaceId) -> f64) -> Vec<BodyId> {
    name_all(world);
    let before = counts(world, body);
    let bodies_before = world.bodies().iter().count();
    let offset = world
        .offset_solid(
            body,
            |face| FaceImage::offset(distance(face)),
            |cell| match cell {
                SkinCell::Body => name(Token::Body, 9),
                SkinCell::Face(_, source) => Name::created(name(Token::Hollow, 9), Token::Offset, vec![source.clone()]),
                SkinCell::Step(_, source) => Name::created(
                    name(Token::Hollow, 9),
                    Token::Side,
                    source.into_iter().cloned().collect(),
                ),
            },
        )
        .expect("the solid has an offset");
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    assert_eq!(counts(world, body), before, "the solid given stays");
    assert_eq!(
        world.bodies().iter().count(),
        bodies_before + offset.len(),
        "the pieces are gone"
    );
    name_all(world);
    for &b in &offset {
        assert_eq!(world.body(b).kind(), BodyKind::Solid);
        assert_eq!(world.deep_check(Some(b)), vec![], "the full check");
    }
    offset
}

/// The skin of all faces of the solid `body` at `distance`, without a decomposition, taken back: whether the raw
/// offset keeps the topology of the solid and runs into nothing.
fn raw_skin(world: &mut World, body: BodyId, distance: f64) -> Result<(), SkinError> {
    let skin = crate::skin::solid_skin(world, body, |_| FaceImage::offset(distance), |_| name(Token::Body, 9))?;
    if let Some(skin) = skin {
        world.remove_body(skin.body);
    }
    Ok(())
}

/// The face of `body` whose normal at its inner point is `normal`.
pub(crate) fn face_facing(world: &World, body: BodyId, normal: Vec3) -> FaceId {
    world
        .body(body)
        .faces()
        .find(|f| f.normal(f.inner_point()).coincides(normal, 1e-9))
        .expect("a face of that normal")
        .id()
}

/// The two lanes of the edge between the faces `a` and `b`, in the order of the lanes of the edge.
pub(crate) fn lanes_between(world: &World, a: FaceId, b: FaceId) -> [LaneRef<'_>; 2] {
    let edge = world
        .face(a)
        .lanes()
        .map(|lane| lane.edge())
        .find(|edge| edge.lanes().any(|lane| lane.face().id() == b))
        .expect("an edge between the two faces");
    let lanes: Vec<LaneRef<'_>> = edge.lanes().collect();
    lanes.try_into().expect("an edge between two faces has two lanes")
}

fn volume(world: &World, body: BodyId) -> f64 {
    world.body(body).mass_properties(1e-9).expect("converges").volume
}

#[test]
fn the_narrow_cap_of_a_frustum_closes_at_the_moving_apex() {
    // At height y the radius is 10 − 0.4y. Moving the cone inwards along the normal by d
    // reduces the radius at a fixed height by d times the length of (1, 0.4).
    let slope = 0.4;
    let scale = sqrt(1.0 + slope * slope);
    for reduction in [5.0, 6.0, 7.0] {
        let mut world = World::new();
        let (body, _) = crate::blend_tests::frustum(&mut world, 2.0 * PI);
        let side = world
            .body(body)
            .faces()
            .find(|f| matches!(f.surface(), Surface::Cone(_)))
            .expect("the frustum has a conical side")
            .id();
        let solids = regular_offset(&mut world, body, |f| if f == side { -reduction / scale } else { 0.0 });
        let [solid] = solids.as_slice() else {
            panic!("a frustum remains one solid when its narrow end closes");
        };
        let base = 10.0 - reduction;
        let end = (6.0 - reduction).max(0.0);
        let height = (base - end) / slope;
        let expected = PI * height * (base * base + base * end + end * end) / 3.0;
        assert!(near(volume(&world, *solid), expected), "radius reduced by {reduction}");
        let topology = if end > 0.0 { (3, 2, 0) } else { (2, 1, 0) };
        assert_eq!(counts(&world, *solid), topology);
    }
}

#[test]
fn a_box_moved_inwards_but_at_its_top_is_the_box_inside_its_walls() {
    // The box 20 × 10 × 30, every face by 2 inwards but the top, which stays: the box from (2, 2, 2) to (18, 8, 30).
    // All faces by 2 outwards: the box from (−2, −2, −2) to (22, 12, 32).
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 10.0, 30.0));
    let top = face_facing(&world, body, Vec3::Z);
    let inner = solid_offset(&mut world, body, |face| if face == top { 0.0 } else { -2.0 });
    assert!(
        near(volume(&world, inner), 16.0 * 6.0 * 28.0),
        "{}",
        volume(&world, inner)
    );
    assert!(has_vertex(&world, inner, Vec3::new(2.0, 2.0, 30.0)));
    assert!(has_vertex(&world, inner, Vec3::new(18.0, 8.0, 2.0)));
    let outer = solid_offset(&mut world, body, |_| 2.0);
    assert!(
        near(volume(&world, outer), 24.0 * 14.0 * 34.0),
        "{}",
        volume(&world, outer)
    );
}

#[test]
fn faces_tangent_to_each_other_that_move_apart_meet_at_a_step() {
    // The slot 4 long with ends of radius 1, 5 high: its flat side at y = 0 stays, every other face moves inwards by
    // 0.5. Along the edges where the half cylinders are tangent to the flat side their offsets lie apart; a step face
    // along the common normal joins them, from y = 0 to y = 0.5, and the bottom and the top each get an edge across
    // it at either end. The section is the rectangle 4 × 1.5 with two half discs of radius 0.5, over z from 0.5 to
    // 4.5.
    let mut world = World::new();
    let body = extruded(&mut world, 1, 0.0, &[slot()], 5.0);
    let flat = face_facing(&world, body, -Vec3::Y);
    let offset = regular_offset(&mut world, body, |face| if face == flat { 0.0 } else { -0.5 });
    let [inner] = offset[..] else {
        panic!("one solid, got {offset:?}");
    };
    assert_eq!(
        counts(&world, inner),
        (8, 18, 12),
        "two step faces, an edge across each at either end"
    );
    assert!(
        near(volume(&world, inner), (6.0 + PI / 4.0) * 4.0),
        "{}",
        volume(&world, inner)
    );
    for corner in [(0.0, 0.0, 0.5), (0.0, 0.5, 0.5), (4.0, 0.0, 4.5), (4.0, 0.5, 4.5)] {
        assert!(
            has_vertex(&world, inner, Vec3::new(corner.0, corner.1, corner.2)),
            "{corner:?}"
        );
    }
}

#[test]
fn a_step_between_two_faces_of_a_sheet_ends_at_its_rim() {
    // The flat face 20 × 30 stays, and the quarter of a cylinder of radius 10 beside it moves out by 3: between them
    // the step stands on their edge, 3 × 30, and ends in the normals at both ends of the edge.
    let mut world = World::new();
    let body = flat_into_round(&mut world);
    name_all(&mut world);
    let faces = faces_of(&world, body);
    let images: Vec<FaceImage> = faces
        .iter()
        .map(|&face| match world.face(face).surface() {
            Surface::Cylinder(_) => FaceImage::offset(3.0),
            _ => FaceImage::offset(0.0),
        })
        .collect();
    let plan = crate::skin::planned(&world, &faces, &images).expect("both faces have an image");
    let skin = crate::skin::built(&mut world, &plan, BodyKind::Sheet, |_| name(Token::Body, 9));
    assert_eq!(skin.steps.len(), 1);
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    name_all(&mut world);
    assert_eq!(world.deep_check(Some(skin.body)), vec![], "the full check");
    assert_eq!(counts(&world, skin.body), (3, 10, 8), "the step has two free edges");
    assert_eq!(
        world.body(skin.body).edges().filter(|e| e.lanes().count() == 1).count(),
        8
    );
    let expected = 600.0 + 13.0 * FRAC_PI_2 * 30.0 + 90.0;
    assert!(near(area(&world, skin.body), expected), "{}", area(&world, skin.body));
}

#[test]
fn a_step_that_lies_across_the_edges_beside_it_takes_their_mitre() {
    // The slot 4 long with ends of radius 1, 5 high: its flat side at y = 0 moves outwards by 2, every other face by 1.
    // The steps where the half cylinders are tangent to the flat side stand across the edges of the bottom and of the
    // top: the step faces lie in the planes of the mitres over their ends and reach from z = −1 to 6. The section is
    // the rectangle of 4 × 5 with two half discs of radius 2.
    let mut world = World::new();
    let body = extruded(&mut world, 1, 0.0, &[slot()], 5.0);
    let flat = face_facing(&world, body, -Vec3::Y);
    let offset = regular_offset(&mut world, body, |face| if face == flat { 2.0 } else { 1.0 });
    let [outer] = offset[..] else {
        panic!("one solid, got {offset:?}");
    };
    assert_eq!(
        counts(&world, outer),
        (8, 18, 12),
        "two step faces, an edge across each at either end"
    );
    assert!(
        near(volume(&world, outer), (20.0 + 4.0 * PI) * 7.0),
        "{}",
        volume(&world, outer)
    );
}

/// The box [0, 20] × [0, 10] with its top at z = 30 and its bottom in the plane z = 0.75 x, whose side y = 0 is divided
/// into two faces by the upright edge x = 8.
fn slanted_box_with_a_divided_side(world: &mut World) -> BodyId {
    let bottom = |x: f64, y: f64| Vec3::new(x, y, 0.75 * x);
    let top = |x: f64, y: f64| Vec3::new(x, y, 30.0);
    let faces = [
        vec![bottom(0.0, 0.0), bottom(8.0, 0.0), top(8.0, 0.0), top(0.0, 0.0)],
        vec![bottom(8.0, 0.0), bottom(20.0, 0.0), top(20.0, 0.0), top(8.0, 0.0)],
        vec![bottom(20.0, 10.0), bottom(0.0, 10.0), top(0.0, 10.0), top(20.0, 10.0)],
        vec![bottom(0.0, 10.0), bottom(0.0, 0.0), top(0.0, 0.0), top(0.0, 10.0)],
        vec![bottom(20.0, 0.0), bottom(20.0, 10.0), top(20.0, 10.0), top(20.0, 0.0)],
        vec![
            bottom(0.0, 0.0),
            bottom(0.0, 10.0),
            bottom(20.0, 10.0),
            bottom(20.0, 0.0),
            bottom(8.0, 0.0),
        ],
        vec![
            top(0.0, 0.0),
            top(8.0, 0.0),
            top(20.0, 0.0),
            top(20.0, 10.0),
            top(0.0, 10.0),
        ],
    ];
    flat_faces(world, &faces, true)
}

#[test]
fn a_step_askew_to_the_edges_beside_it_ends_in_a_ruling_and_their_mitre_stands_beyond_it() {
    // Of the box with the slanted bottom, whose normal is (0.6, 0, −0.8), the bottom moves outwards by 2, the side at
    // x < 8 by a and the one at x > 8 by b. The step between the two ends with the normal of the vertex V = (8, 0, 6),
    // from (8, −a, 6) to (8, −b, 6), and both edges of the bottom in the plane 0.8 (x − 8) + 0.6 (z − 6) = 0 across
    // them, at (9.2, −a, 4.4) and (9.2, −b, 4.4): between them stands the mitre. The box grows below by 2 · 1.25 over
    // all its ground, to 10 · 500. Before y = 0 the faces move over what lies above the new bottom z = 0.75 x − 2.5: at
    // x < 8 over 236, at x > 8 over 264, and the triangle of 1.5 between the step and the mitre goes with the left.
    for (left, right) in [(3.0, 1.0), (1.0, 3.0), (3.0, 0.0)] {
        let mut world = World::new();
        let body = slanted_box_with_a_divided_side(&mut world);
        let slanted = face_facing(&world, body, Vec3::new(0.6, 0.0, -0.8));
        let side_at = |x: f64| {
            world
                .body(body)
                .faces()
                .find(|f| {
                    let uv = f.inner_point();
                    let inside = f.surface().eval(uv.x, uv.y);
                    f.normal(uv).coincides(-Vec3::Y, 1e-9) && (inside.x < 8.0) == (x < 8.0)
                })
                .expect("a part of the divided side")
                .id()
        };
        let (first, second) = (side_at(4.0), side_at(14.0));
        let moves = [(slanted, 2.0), (first, left), (second, right)];
        let distance = |face| moves.iter().find(|(id, _)| *id == face).map_or(0.0, |&(_, d)| d);
        let offset = regular_offset(&mut world, body, distance);
        let [outer] = offset[..] else {
            panic!("one solid, got {offset:?}");
        };
        // The step and the mitre more; four points for V and two for the upper end of the step.
        assert_eq!(counts(&world, outer), (9, 21, 14), "{left}, {right}");
        for y in [-left, -right] {
            assert!(has_vertex(&world, outer, Vec3::new(8.0, y, 6.0)), "{left}, {right}");
            assert!(has_vertex(&world, outer, Vec3::new(9.2, y, 4.4)), "{left}, {right}");
        }
        let expected = 5000.0 + left * (236.0 + 1.5) + right * (264.0 - 1.5);
        assert!(
            near(volume(&world, outer), expected),
            "{left}, {right}: {} instead of {expected}",
            volume(&world, outer)
        );
    }
}

/// The arc x = 8 + 4 √(1 − (y/10 − 0.5)²) of an ellipse in the plane z = 30, over its range from y = 0 to y = 10.
fn arc_across() -> (Curve, (f64, f64)) {
    // Seen from above the arc runs from y = 0 to y = 10 as its parameter goes from π/3 to 2π/3.
    let frame = Frame::new(Vec3::new(8.0, 5.0, 30.0), Vec3::Z, -Vec3::Y).expect("not parallel");
    (
        Curve::Ellipse(Ellipse::new(frame, 10.0, 4.0)),
        (PI / 3.0, 2.0 * PI / 3.0),
    )
}

/// The slab over 0 ≤ x ≤ 20 between z = 26 and z = 30 with the walls y = 10 and y = `lean` (z − 30), whose top is
/// divided along the curve `across` over its range [t0, t1], from y = 0 to y = 10.
fn slab_with_a_divided_top(world: &mut World, lean: f64, (across, (t0, t1)): (Curve, (f64, f64))) -> BodyId {
    let at = |x: f64, far: bool, z: f64| Vec3::new(x, if far { 10.0 } else { lean * (z - 30.0) }, z);
    let ring = |x: f64| {
        vec![
            at(x, false, 26.0),
            at(x, false, 30.0),
            at(x, true, 30.0),
            at(x, true, 26.0),
        ]
    };
    let (left, right) = (ring(0.0), ring(20.0));
    let mut faces: Vec<Vec<Vec3>> = (0..4)
        .map(|k| vec![left[k], right[k], right[(k + 1) % 4], left[(k + 1) % 4]])
        .collect();
    faces.push(left.clone());
    faces.push(right.iter().rev().copied().collect());
    let body = flat_faces(world, &faces, true);
    let top = face_facing(world, body, Vec3::Z);
    let ends = [t0, t1].map(|t| {
        let point = across.eval(t);
        let rim = world
            .face(top)
            .lanes()
            .map(|lane| lane.edge())
            .find(|edge| edge.curve().project(point, edge.t0(), edge.t1()).1 < 1e-9)
            .expect("the curve ends at the rim");
        let (edge, t) = (rim.id(), rim.curve().project(point, rim.t0(), rim.t1()).0);
        let vertex = world.add_vertex(point, None, None);
        world.split_edges(&[crate::EdgeSplit { edge, t, vertex }]);
        vertex
    });
    let (pcurve, off) = crate::ruled::on_side(world.face(top).surface(), &across, (t0, t1), false).expect("on the top");
    assert!(off < 1e-9);
    let edge = world.add_edge(across, t0, t1, Some(ends[0]), Some(ends[1]), None, None);
    let halves = world.imprint_face(top, &[crate::ImprintEdge { edge, pcurve }]);
    assert_eq!(halves.len(), 2);
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    body
}

#[test]
fn a_step_over_an_arc_of_an_ellipse_ends_in_the_wall_it_runs_into() {
    // The top moves up by 2 on the side of x = 0 of the arc and by 1 beyond it. The step between them is the piece of
    // the elliptic cylinder over the arc; at the wall y = lean (z − 30), which stays, it ends in its section with that
    // wall: a ruling where the wall is upright, a curve where it leans inwards. Where the wall leans outwards or an
    // upright one moves out by 1, both parts of the top grow over its upper edge, each up to the plane across that edge
    // at the end of the arc, in which a mitre stands over the end of the step.
    let arc_at = |y: f64| 8.0 + 4.0 * sqrt(1.0 - (y / 10.0 - 0.5) * (y / 10.0 - 0.5));
    for (lean, out) in [(0.0, 0.0), (0.5, 0.0), (-0.5, 0.0), (0.0, 1.0)] {
        let mut world = World::new();
        let body = slab_with_a_divided_top(&mut world, lean, arc_across());
        let tops: Vec<(FaceId, f64)> = world
            .body(body)
            .faces()
            .filter(|f| f.normal(f.inner_point()).coincides(Vec3::Z, 1e-9))
            .map(|f| (f.id(), if f.point(f.inner_point()).x < 11.0 { 2.0 } else { 1.0 }))
            .collect();
        assert!(tops.len() == 2 && tops[0].1 != tops[1].1);
        let wall = world
            .body(body)
            .faces()
            .find(|f| f.normal(f.inner_point()).y < -0.5)
            .expect("the wall y = 0")
            .id();
        let distance = |face| match tops.iter().find(|(id, _)| *id == face) {
            Some(&(_, up)) => up,
            None if face == wall => out,
            None => 0.0,
        };
        let offset = regular_offset(&mut world, body, distance);
        let [solid] = offset[..] else {
            panic!("one solid, got {offset:?}");
        };
        let grows = out > 0.0 || lean < 0.0;
        assert_eq!(
            world.body(solid).faces().count(),
            if grows { 9 } else { 8 },
            "{lean}, {out}"
        );
        // The slab, the layer of 1 over all of the top, and the one over the piece before the arc.
        let mut expected = 20.0 * (40.0 + 8.0 * lean + 4.0 * out) + 20.0 * (10.0 - lean / 2.0 + out);
        let (layers, parts) = (200, 1000);
        for i in 0..layers {
            let from = lean * (1.0 + (f64::from(i) + 0.5) / f64::from(layers));
            let step = (10.0 - from) / f64::from(parts);
            let area: f64 = (0..parts)
                .map(|k| arc_at((from + step * (f64::from(k) + 0.5)).max(0.0)) * step)
                .sum();
            expected += area / f64::from(layers);
        }
        expected += out * arc_at(0.0);
        let found = volume(&world, solid);
        assert!(
            (found - expected).abs() < 1e-4,
            "{lean}, {out}: {found} instead of {expected}"
        );
    }
}

#[test]
fn a_step_over_a_curve_without_a_continuation_ends_where_the_curve_does() {
    // The slab with upright walls, its top divided along the cubic (10 + 9 t (1 − t), 10 t), which is known over
    // [0, 1] alone, as a branch of an intersection is. The top moves up by 2 before it and by 1 beyond it: the step is
    // the piece of the extrusion of the cubic between the walls, and that surface ends with it.
    let knots = KnotVector::new(3, [[0.0; 4], [1.0; 4]].concat(), false).expect("one span");
    let points = [(10.0, 0.0), (13.0, 10.0 / 3.0), (13.0, 20.0 / 3.0), (10.0, 10.0)];
    let points = points.map(|(x, y)| Vec3::new(x, y, 30.0)).to_vec();
    let cubic = NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("a cubic");
    let cubic = Curve::Nurbs(Arc::new(cubic.bounded([DomainLimit::EndOfData; 2])));
    let mut world = World::new();
    let body = slab_with_a_divided_top(&mut world, 0.0, (cubic, (0.0, 1.0)));
    let up = |face: FaceRef<'_>| match face.normal(face.inner_point()).coincides(Vec3::Z, 1e-9) {
        true if face.point(face.inner_point()).x < 11.0 => 2.0,
        true => 1.0,
        false => 0.0,
    };
    let distance: BTreeMap<FaceId, f64> = world.body(body).faces().map(|face| (face.id(), up(face))).collect();
    let [solid] = regular_offset(&mut world, body, |face| distance[&face])[..] else {
        panic!("one solid");
    };
    assert_eq!(world.body(solid).faces().count(), 8);
    // The slab, the layer of 1 over all of the top, and the one over the piece before the cubic: ∫ x dy along it.
    let found = volume(&world, solid);
    assert!((found - (800.0 + 200.0 + 115.0)).abs() < 1e-6, "{found}");
}

#[test]
fn a_round_step_that_ends_askew_at_a_cut_keeps_its_length() {
    // The column of radius 10 up to z = 20 with its top edge rounded by 4, cut off at x = 3: the top, its round and
    // the cut meet at V = (3, √27, 20), where the edge of the top runs along the circle of radius 6. The cut moves
    // outwards by 1.5, the top by 2, the round and the wall it is tangent to by 1, the bottom stays. The step over the
    // circle ends above V; the edges of the cut end in the plane y = √27 across them, at (4.5, √27, 22) on the top and
    // on the round, now of radius 5 about the circle of radius 6 at z = 16, at x = 4.5.
    let mut world = World::new();
    let whole = column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 20.0);
    let top = face_facing(&world, whole, Vec3::Z);
    let rim = world.face(top).lanes().map(|lane| lane.edge().id()).collect();
    crate::blend_tests::fillet(&mut world, whole, &[(rim, 4.0)]).expect("the round fits on the column");
    let half = block(&mut world, 2, Vec3::new(3.0, -20.0, -5.0), Vec3::new(20.0, 20.0, 30.0));
    let cut = world.boolean(whole, &[half], BoolOp::Subtract).expect("a cut").bodies[0];
    let (top, bottom) = (face_facing(&world, cut, Vec3::Z), face_facing(&world, cut, -Vec3::Z));
    let end = face_facing(&world, cut, Vec3::X);
    let moved_by = |up: f64| {
        move |face: FaceId| match face {
            face if face == top => up,
            face if face == bottom => 0.0,
            face if face == end => 1.5,
            _ => 1.0,
        }
    };
    let even = regular_offset(&mut world, cut, moved_by(1.0));
    let stepped = regular_offset(&mut world, cut, moved_by(2.0));
    let ([even], [stepped]) = (&even[..], &stepped[..]) else {
        panic!("one solid each, got {even:?} and {stepped:?}");
    };
    let across = sqrt(27.0);
    let ring = |x: f64| sqrt(x * x + 27.0) - 6.0;
    for side in [across, -across] {
        for z in [21.0, 22.0] {
            assert!(has_vertex(&world, *stepped, Vec3::new(3.0, side, z)));
        }
        assert!(has_vertex(&world, *stepped, Vec3::new(4.5, side, 22.0)));
        let on_the_round = Vec3::new(4.5, side, 16.0 + sqrt(25.0 - ring(4.5) * ring(4.5)));
        // The plane is that across the edge of the round and the cut, which is fitted: its tangent turns the plane.
        let ends_there = |v: VertexRef<'_>| v.point().coincides(on_the_round, FIT_ACCURACY);
        assert!(world.body(*stepped).vertices().any(ends_there), "{side}");
    }
    // The step and a mitre at each of its ends more.
    assert_eq!(
        world.body(*stepped).faces().count(),
        world.body(*even).faces().count() + 3
    );
    // The top by 1 more lifts its area, the disc of radius 6 at x < 3, and the strip up to the new edge, 1.5 wide and
    // 2 √27 long, from where the body without the step ends there: at z = 21 over the disc and on the round beyond it.
    let disc = 36.0 * (PI - acos(0.5)) + 3.0 * across;
    let mut strip = 0.0;
    let (across_parts, along_parts) = (300, 1000);
    let (dx, dy) = (1.5 / f64::from(across_parts), 2.0 * across / f64::from(along_parts));
    for i in 0..across_parts {
        for k in 0..along_parts {
            let (x, y) = (3.0 + dx * (f64::from(i) + 0.5), dy * (f64::from(k) + 0.5) - across);
            let out = (sqrt(x * x + y * y) - 6.0).max(0.0);
            strip += (22.0 - 16.0 - sqrt(25.0 - out * out)) * dx * dy;
        }
    }
    let lifted = volume(&world, *stepped) - volume(&world, *even);
    assert!(
        (lifted - disc - strip).abs() < 1e-4,
        "{lifted} instead of {}",
        disc + strip
    );
}

#[test]
fn two_rounds_that_meet_in_a_mitre_at_an_opened_face_step_in_one_edge() {
    // The box 20 × 16 × 10 with its four top edges rounded by 3: the top stays, every other face moves inwards by t.
    // At each corner of the top the offsets of the two rounds end on the line below it at z = 10 − t, where both steps
    // end too, in one edge from there up to the corner. Inside is the box a × b = (20 − 2t) × (16 − 2t) from z = t to
    // 10 − t with its top edges rounded by r = 3 − t, and on it the prism of the top, 14 × 10 × t. At the height h
    // into the rounds their section is inset by d = r − √(r² − h²) on every side, so they hold the integral of
    // (a − 2d)(b − 2d) over h from 0 to r: abr − 2(a + b)(1 − π/4)r² + 4(5/3 − π/2)r³. The mitres shrink with r: at 1
    // the planes across the old ones still meet them, at 2.5 and 2.9 no more.
    let mut source = World::new();
    let body = block(&mut source, 1, Vec3::ZERO, Vec3::new(20.0, 16.0, 10.0));
    let top = face_facing(&source, body, Vec3::Z);
    let edges = source.face(top).lanes().map(|lane| lane.edge().id()).collect();
    crate::blend_tests::fillet(&mut source, body, &[(edges, 3.0)]).expect("the rounds fit on the box");
    let top = face_facing(&source, body, Vec3::Z);
    for t in [1.0, 2.5, 2.9] {
        let mut world = source.clone();
        let offset = regular_offset(&mut world, body, |face| if face == top { 0.0 } else { -t });
        let [inner] = offset[..] else {
            panic!("one solid at {t}, got {offset:?}");
        };
        // The top, the bottom, four walls, four rounds and four steps.
        assert_eq!(world.body(inner).faces().count(), 14, "{t}");
        for (x, y) in [(3.0, 3.0), (17.0, 3.0), (17.0, 13.0), (3.0, 13.0)] {
            for z in [10.0 - t, 10.0] {
                assert!(has_vertex(&world, inner, Vec3::new(x, y, z)), "{t}: ({x}, {y}, {z})");
            }
        }
        let (a, b, r) = (20.0 - 2.0 * t, 16.0 - 2.0 * t, 3.0 - t);
        let rounds = a * b * r - 2.0 * (a + b) * (1.0 - PI / 4.0) * r * r + 4.0 * (5.0 / 3.0 - PI / 2.0) * r * r * r;
        let expected = a * b * (10.0 - 2.0 * t - r) + rounds + 14.0 * 10.0 * t;
        assert!(
            near(volume(&world, inner), expected),
            "{t}: {} instead of {expected}",
            volume(&world, inner)
        );
    }
}

#[test]
fn a_hole_that_grows_past_the_offset_of_a_wall_is_cut_from_the_offset_of_the_box() {
    // The box 20 × 20 × 10 with a hole of radius 2 about (16, 10), 2 from the wall at x = 20: moved inwards by 3,
    // the hole has the radius 5 and reaches x = 21, beyond the wall at x = 17, so the loops of the top and the bottom
    // pass each other. The offset is that of the box without the hole, (3, 3, 3) to (17, 17, 7), minus the grown
    // hole: the disc of radius 5 cut at 1 from its centre loses the segment 25 · acos(0.2) − √24.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 10.0));
    let tool = column(&mut world, 2, 16.0, 10.0, 2.0, -1.0, 12.0);
    let holed = world.boolean(body, &[tool], BoolOp::Subtract).expect("a hole").bodies[0];
    let raw = raw_skin(&mut world, holed, -3.0);
    assert!(matches!(raw, Err(SkinError::LoopsPass(_))), "{raw:?}");
    let offset = regular_offset(&mut world, holed, |_| -3.0);
    assert_eq!(offset.len(), 1);
    let disc = PI * 25.0 - (25.0 * acos(0.2) - sqrt(24.0));
    let expected = 14.0 * 14.0 * 4.0 - disc * 4.0;
    assert!(
        near(volume(&world, offset[0]), expected),
        "{}",
        volume(&world, offset[0])
    );
}

#[test]
fn a_cavity_that_grows_into_the_offset_of_a_wall_is_cut_from_it() {
    // The cube of 20 with the cavity (14, 8, 8) to (18, 12, 12), 2 from the wall at x = 20: moved inwards by 3, the
    // cavity reaches x = 21, beyond the wall at x = 17. Their faces share no edge, the raw offset runs through itself;
    // the offset is the cube (3, 3, 3) to (17, 17, 17) minus the grown cavity (11, 5, 5) to (21, 15, 15).
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 20.0));
    let tool = block(&mut world, 2, Vec3::new(14.0, 8.0, 8.0), Vec3::new(18.0, 12.0, 12.0));
    let hollow = world.boolean(body, &[tool], BoolOp::Subtract).expect("a cavity").bodies[0];
    assert_eq!(world.body(hollow).shells().count(), 2);
    let raw = raw_skin(&mut world, hollow, -3.0);
    assert!(matches!(raw, Err(SkinError::Crosses(..))), "{raw:?}");
    let offset = regular_offset(&mut world, hollow, |_| -3.0);
    assert_eq!(offset.len(), 1);
    assert_eq!(
        world.body(offset[0]).shells().count(),
        1,
        "the cavity opened into the wall"
    );
    let expected = 14.0 * 14.0 * 14.0 - 6.0 * 10.0 * 10.0;
    assert!(
        near(volume(&world, offset[0]), expected),
        "{}",
        volume(&world, offset[0])
    );
    // By 0.5 the cavity stays inside, 1 from the wall: the offset has both shells.
    let inner = solid_offset(&mut world, hollow, |_| -0.5);
    assert_eq!(world.body(inner).shells().count(), 2);
    assert!(
        near(volume(&world, inner), 19.0 * 19.0 * 19.0 - 5.0 * 5.0 * 5.0),
        "{}",
        volume(&world, inner)
    );
    // By 1 the cavity reaches the wall at x = 19 and lies on it with its own wall there: no face of the one cuts a
    // face of the other, and the raw offset holds with both shells, a wall of no thickness between them. The boolean
    // that combines the shells opens the cavity into the wall: one shell, the two faces that lay on each other gone
    // where they did, the wall with a window.
    raw_skin(&mut world, hollow, -1.0).expect("the raw offset holds");
    let touching = regular_offset(&mut world, hollow, |_| -1.0);
    assert_eq!(touching.len(), 1);
    assert_eq!(
        world.body(touching[0]).shells().count(),
        1,
        "the cavity opened into the wall"
    );
    assert_eq!(world.body(touching[0]).faces().count(), 11);
    assert!(
        near(volume(&world, touching[0]), 18.0 * 18.0 * 18.0 - 6.0 * 6.0 * 6.0),
        "{}",
        volume(&world, touching[0])
    );
}

#[test]
fn a_shell_turned_inside_out_leaves_nothing_and_a_cavity_keeps_pointing_into_itself() {
    // The column of radius 5 from z = 0 to 20 less the ball of radius 10 about (0, 0, −8): its bottom is the sphere,
    // turned towards the centre of the ball, from z = 0.66 at the rim up to z = 2. Its end moved in by 21 lies at
    // z = −1, below the sphere: the side keeps no region, and the end and the sphere meet where both grew over it, in
    // the circle of radius √51 at z = −1. The lens they bound, the ball above z = −1, has its normals pointing into
    // it: the image is turned inside out, and nothing is left, as of the column 20 − 21 long of the general case.
    let mut world = World::new();
    let body = column(&mut world, 1, 0.0, 0.0, 5.0, 0.0, 20.0);
    let tool = crate::boolean_tests::ball(&mut world, 2, Vec3::new(0.0, 0.0, -8.0), 10.0);
    let cut = world
        .boolean(body, &[tool], BoolOp::Subtract)
        .expect("the ball cut off")
        .bodies[0];
    assert_eq!(counts(&world, cut).0, 3, "the side, the end and the sphere");
    let end = face_facing(&world, cut, Vec3::Z);
    name_all(&mut world);
    let before = sizes(&world);
    let image = |face: FaceId| {
        if face == end {
            FaceImage::offset(-21.0)
        } else {
            FaceImage::identity()
        }
    };
    let skin = crate::skin::solid_skin(&mut world, cut, image, |_| name(Token::Body, 9));
    assert!(matches!(skin, Ok(None)), "{skin:?}");
    assert_eq!(sizes(&world), before, "nothing is added to the world");
    // By 10 the end lies at z = 10: the column of length 10 less the ball, the same shell turned the same way.
    let shorter = world
        .offset_solid(
            cut,
            |face| {
                if face == end {
                    FaceImage::offset(-10.0)
                } else {
                    FaceImage::identity()
                }
            },
            keep,
        )
        .expect("a shorter column");
    // What is cut off lies above the ball.
    assert!(
        near(volume(&world, shorter[0]), volume(&world, cut) - 25.0 * PI * 10.0),
        "{}",
        volume(&world, shorter[0])
    );

    // The cube of 20 with a spherical cavity of radius 3 about its middle, moved outwards by 4: the sphere of the
    // cavity is turned inside out everywhere and goes, the cavity is filled, and the outer shell is kept: the cube of
    // 28. Moved outwards by 1 the cavity keeps pointing into itself, with radius 2.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 20.0));
    let tool = crate::boolean_tests::ball(&mut world, 2, Vec3::new(10.0, 10.0, 10.0), 3.0);
    let hollow = world.boolean(body, &[tool], BoolOp::Subtract).expect("a cavity").bodies[0];
    assert_eq!(world.body(hollow).shells().count(), 2);
    let filled = regular_offset(&mut world, hollow, |_| 4.0);
    let [filled] = filled[..] else {
        panic!("one solid, got {filled:?}");
    };
    assert_eq!(counts(&world, filled), (6, 12, 8));
    assert_eq!(world.body(filled).shells().count(), 1);
    assert!(
        near(volume(&world, filled), 28.0 * 28.0 * 28.0),
        "{}",
        volume(&world, filled)
    );
    let kept = solid_offset(&mut world, hollow, |_| 1.0);
    assert_eq!(world.body(kept).shells().count(), 2);
    let expected = 22.0 * 22.0 * 22.0 - 4.0 / 3.0 * PI * 8.0;
    assert!(near(volume(&world, kept), expected), "{}", volume(&world, kept));
}

#[test]
fn a_ring_thinner_than_twice_the_distance_has_no_offset() {
    // The ring of radii 13 and 16, 10 high, open at its top, moved inwards by 3: the hole grows to the radius 16, the
    // outside shrinks to 13. The ring is the disc minus the hole, and of their offsets nothing is left.
    let mut world = World::new();
    let body = column(&mut world, 1, 0.0, 0.0, 16.0, 0.0, 10.0);
    let tool = column(&mut world, 2, 0.0, 0.0, 13.0, -1.0, 12.0);
    let ring = world.boolean(body, &[tool], BoolOp::Subtract).expect("a ring").bodies[0];
    let top = face_facing(&world, ring, Vec3::Z);
    let offset = regular_offset(&mut world, ring, |face| if face == top { 0.0 } else { -3.0 });
    assert_eq!(offset, vec![]);
}

#[test]
fn a_plate_thinner_than_twice_the_distance_turns_its_side_inside_out_and_nothing_is_left() {
    // A disc of radius 10 and 3 thick moved inwards by 2: its top would lie at z = 1, below its bottom at z = 2, and
    // the two circles of its side pass each other. The side keeps no region, and the top and the bottom, parallel, do
    // not meet: each closes its ring, and as each lies inside its ring on its plane, it keeps no region either. Every
    // face goes: nothing is left, as of the disc 3 − 4 thick of the general case. By 1 the disc of radius 9, 1 thick.
    let mut world = World::new();
    let body = column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 3.0);
    name_all(&mut world);
    let before = sizes(&world);
    let nothing = world
        .offset_solid(body, |_| FaceImage::offset(-2.0), keep)
        .expect("nothing is left");
    assert!(nothing.is_empty(), "{nothing:?}");
    assert_eq!(sizes(&world), before, "nothing is added to the world");
    let thin = solid_offset(&mut world, body, |_| -1.0);
    assert!(near(volume(&world, thin), PI * 81.0), "{}", volume(&world, thin));
}

#[test]
fn edges_and_a_vertex_between_faces_that_stay_are_their_own_images() {
    // The box 20 × 10 × 30 whose faces at x = 20, y = 10 and z = 30 stay and whose other faces move inwards by 2:
    // the box from (2, 2, 2) to (20, 10, 30), with the corner (20, 10, 30) of the three faces that stay.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 10.0, 30.0));
    let stay = [Vec3::X, Vec3::Y, Vec3::Z].map(|n| face_facing(&world, body, n));
    let inner = solid_offset(&mut world, body, |face| if stay.contains(&face) { 0.0 } else { -2.0 });
    assert!(
        near(volume(&world, inner), 18.0 * 8.0 * 28.0),
        "{}",
        volume(&world, inner)
    );
    assert!(has_vertex(&world, inner, Vec3::new(20.0, 10.0, 30.0)));
}

#[test]
fn a_face_that_stays_grows_up_to_the_offsets_of_its_neighbours() {
    // The box 20 × 10 × 30 moved outwards by 2 but at one face, which stays and grows by 2 to every side to meet the
    // offsets of its neighbours: the box grown by 2 but on that side. Each face in turn, so that it is the first lane
    // of some of its edges and the second of others.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 10.0, 30.0));
    for normal in [Vec3::X, -Vec3::X, Vec3::Y, -Vec3::Y, Vec3::Z, -Vec3::Z] {
        let open = face_facing(&world, body, normal);
        let outer = solid_offset(&mut world, body, |face| if face == open { 0.0 } else { 2.0 });
        let grown = |size: f64, along: f64| size + 4.0 - 2.0 * along.abs();
        let expected = grown(20.0, normal.x) * grown(10.0, normal.y) * grown(30.0, normal.z);
        assert!(
            near(volume(&world, outer), expected),
            "{normal:?}: {}",
            volume(&world, outer)
        );
    }
}

#[test]
fn an_edge_that_runs_on_beyond_the_distance_still_meets_its_vertex() {
    // The prism along x from 0 to 30 over the profile (y, z) = (6, 0), (20, 0), (20, 8), (0, 8), whose side from (0, 8)
    // to (6, 0) leans with the normal (0, −0.8, −0.6). Its top stays, every other face moves inwards by 4. At the
    // corner of the top, the leaning side and the end x = 0 the edge between the top and the end runs 5 along y, more
    // than the distance: the section is (8, 4), (16, 4), (16, 8), (5, 8), of the area 38, over x from 4 to 26.
    let mut world = World::new();
    let corners = [(6.0, 0.0), (20.0, 0.0), (20.0, 8.0), (0.0, 8.0)].map(|(y, z)| Vec3::new(0.0, y, z));
    let profile = ProfileLoop {
        segments: (0..4)
            .map(|i| side(corners[i], corners[(i + 1) % 4], i as u32 + 1))
            .collect(),
        corners: corners.to_vec(),
    };
    let frame = Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("not parallel");
    let body = extruded_from(&mut world, 1, frame, &[profile], 30.0);
    let top = face_facing(&world, body, Vec3::Z);
    let inner = solid_offset(&mut world, body, |face| if face == top { 0.0 } else { -4.0 });
    assert!(near(volume(&world, inner), 38.0 * 22.0), "{}", volume(&world, inner));
    assert!(has_vertex(&world, inner, Vec3::new(4.0, 5.0, 8.0)));
}

#[test]
fn a_curved_face_grows_to_meet_a_face_that_stays_at_a_flat_angle() {
    // The ball of radius 50 cut at x = −44.75, where the normals of the sphere and of the cut meet at about 26°. The
    // sphere moves inwards by 1.5, the cut stays: the offset is the ball of radius 48.5 cut at the same place, and the
    // sphere grows beyond its own rim to the cut by more than the mitre of its tangent plane, which its bending adds.
    let mut world = World::new();
    let ball = crate::boolean_tests::ball(&mut world, 1, Vec3::ZERO, 50.0);
    let cut = block(
        &mut world,
        2,
        Vec3::new(-100.0, -100.0, -100.0),
        Vec3::new(-44.75, 100.0, 100.0),
    );
    let cap = world
        .boolean(ball, &[cut], BoolOp::Subtract)
        .expect("a cut ball")
        .bodies[0];
    let flat = face_facing(&world, cap, -Vec3::X);
    let inner = solid_offset(&mut world, cap, |face| if face == flat { 0.0 } else { -1.5 });
    let (r, h) = (48.5, 48.5 - 44.75);
    let expected = 4.0 / 3.0 * PI * r * r * r - PI * h * h * (3.0 * r - h) / 3.0;
    let measured = world
        .body(inner)
        .mass_properties(1e-9 * expected)
        .expect("converges")
        .volume;
    assert!((measured - expected).abs() < 1e-6 * expected, "{measured}");
}

/// The block 10 × 10 × 20 at the origin whose edge along z at the origin is replaced by `corner`, the segments from
/// (0, c, 0) to (c, 0, 0) for its leg `c`.
fn block_with_corner(world: &mut World, c: f64, corner: Vec<crate::ProfileSegment>) -> BodyId {
    let p = [
        Vec3::new(c, 0.0, 0.0),
        Vec3::new(10.0, 0.0, 0.0),
        Vec3::new(10.0, 10.0, 0.0),
        Vec3::new(0.0, 10.0, 0.0),
        Vec3::new(0.0, c, 0.0),
    ];
    let mut segments: Vec<crate::ProfileSegment> = (0..4).map(|i| segment(p[i], p[i + 1], i as u32 + 1)).collect();
    segments.extend(corner);
    let loops = [ProfileLoop {
        segments,
        corners: p.to_vec(),
    }];
    extruded(world, 1, 0.0, &loops, 20.0)
}

#[test]
fn a_band_narrower_than_its_neighbours_grow_vanishes_and_they_meet_in_an_edge() {
    // The block with its edge along z at the origin cut by a flat band of legs 1. Moved inwards by t, the walls x = 0
    // and y = 0 meet at (t, t) and the band lies on x + y = 1 + t · √2: it keeps a width up to t = 1 / (2 − √2), about
    // 1.707. The general case, by 1: the band stays, with legs of √2 − 1 at the corner (1, 1) of the square from 1 to
    // 9, 18 high.
    let mut world = World::new();
    let band = |c: f64| vec![segment(Vec3::new(0.0, c, 0.0), Vec3::new(c, 0.0, 0.0), 5)];
    let body = block_with_corner(&mut world, 1.0, band(1.0));
    let [kept] = regular_offset(&mut world, body, |_| -1.0)[..] else {
        panic!("one solid");
    };
    let leg = sqrt(2.0) - 1.0;
    assert_eq!(counts(&world, kept), (7, 15, 10));
    assert!(
        near(volume(&world, kept), (64.0 - leg * leg / 2.0) * 18.0),
        "{}",
        volume(&world, kept)
    );
    // By 2 the band is gone: the walls beside it meet in the edge at (2, 2), and the solid is the box from (2, 2, 2)
    // to (8, 8, 18).
    let [gone] = regular_offset(&mut world, body, |_| -2.0)[..] else {
        panic!("one solid");
    };
    assert_eq!(counts(&world, gone), (6, 12, 8));
    assert!(near(volume(&world, gone), 6.0 * 6.0 * 16.0), "{}", volume(&world, gone));
    assert!(has_vertex(&world, gone, Vec3::new(2.0, 2.0, 2.0)));
    assert!(has_vertex(&world, gone, Vec3::new(2.0, 2.0, 18.0)));
}

#[test]
fn a_round_of_a_radius_below_the_distance_vanishes_and_its_neighbours_meet_in_an_edge() {
    // The block with its edge along z at the origin rounded by 1: a quarter of a cylinder about the axis through
    // (1, 1). Moved inwards by 0.5 it is the cylinder of radius 0.5 about the same axis, which takes 0.25 · (1 − π / 4)
    // off the square from 0.5 to 9.5, 19 high.
    let mut world = World::new();
    let round = |r: f64| {
        vec![crate::ProfileSegment {
            curve: Curve::Circle(pm_geometry::Circle::new(
                Frame::new(Vec3::new(r, r, 0.0), Vec3::Z, Vec3::X).expect("not parallel"),
                r,
            )),
            t0: PI,
            t1: 1.5 * PI,
            direction: pm_topology::Direction::Along,
            name: name(Token::Arc, 5),
        }]
    };
    let body = block_with_corner(&mut world, 1.0, round(1.0));
    let [kept] = regular_offset(&mut world, body, |_| -0.5)[..] else {
        panic!("one solid");
    };
    assert_eq!(counts(&world, kept), (7, 15, 10));
    assert!(
        near(volume(&world, kept), (81.0 - 0.25 * (1.0 - PI / 4.0)) * 19.0),
        "{}",
        volume(&world, kept)
    );
    // By 2 its offset is turned inside out everywhere: the walls beside it meet in the edge at (2, 2), as those beside
    // the band do. By its radius within the resolution likewise.
    for (distance, side) in [(2.0, 6.0), (1.0, 8.0)] {
        let [gone] = regular_offset(&mut world, body, |_| -distance)[..] else {
            panic!("one solid");
        };
        assert_eq!(counts(&world, gone), (6, 12, 8), "by {distance}");
        assert!(
            near(volume(&world, gone), side * side * (20.0 - 2.0 * distance)),
            "by {distance}: {}",
            volume(&world, gone)
        );
        assert!(has_vertex(&world, gone, Vec3::new(distance, distance, distance)));
    }
}

/// A disc about the y axis, 25 high from its foot at y = 0 and 30 in radius there but for the round of 2 around the rim
/// of the foot, whose side leans out by `lean` per height; with its foot.
fn disc_rounded_at_its_foot(world: &mut World, lean: f64) -> (BodyId, FaceId) {
    let wide = 30.0 + 25.0 * lean;
    let profile = [(0.0, 0.0), (30.0, 0.0), (wide, 25.0), (0.0, 25.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
    let sheet = crate::tests::sheet(world, &[polygon(&profile)]);
    let body = world
        .revolve(sheet, &y_axis(), 2.0 * PI, name(Token::Body, 1), by_cell)
        .expect("a disc");
    let foot = face_facing(world, body, -Vec3::Y);
    let rim = world.face(foot).edges().next().expect("a rim").id();
    blended(world, body, &[rim], BlendSection::circular(Law::Constant(2.0)));
    (body, face_facing(world, body, -Vec3::Y))
}

/// The volume of the frustum of a cone `high` high with the radii `a` and `b` at its ends.
fn frustum(a: f64, b: f64, high: f64) -> f64 {
    PI * high / 3.0 * (a * a + a * b + b * b)
}

#[test]
fn a_face_at_rest_is_cut_by_the_side_beyond_a_vanished_round_on_either_side_of_its_ring() {
    // The foot of the disc stays and all else moves inwards by t, past the centre of the round: the side goes on over
    // the round up to the plane of the foot and cuts it, beyond the ring in which the round touched it or inside. Left
    // is what lies between the two planes, 25 − t apart, inside the side moved by t.
    for (lean, distances) in [(-0.08, [2.5, 3.5]), (0.0, [2.0, 3.5]), (0.08, [2.0, 3.5])] {
        let mut world = World::new();
        let (body, foot) = disc_rounded_at_its_foot(&mut world, lean);
        for t in distances {
            let [kept] = regular_offset(&mut world, body, |face| if face == foot { 0.0 } else { -t })[..] else {
                panic!("one solid by {t} with a side that leans by {lean}");
            };
            let radius = |y: f64| 30.0 + lean * y - t * sqrt(1.0 + lean * lean);
            let expected = frustum(radius(0.0), radius(25.0 - t), 25.0 - t);
            let found = volume(&world, kept);
            assert!(
                near(found, expected),
                "by {t}, leaning by {lean}: {found} instead of {expected}"
            );
            assert_eq!(counts(&world, kept), (3, 2, 0), "by {t}, leaning by {lean}");
        }
    }
}

#[test]
fn a_step_stands_beside_a_vanished_round_until_the_side_that_leans_over_a_face_at_rest_has_come_to_its_ring() {
    // The side of the disc leans in by the angle whose tangent is 0.1, and all but the foot moves inwards by t. The
    // round touches the foot at the radius of its centre and sweeps what lies above up to there. By less than its
    // radius a step stands over that ring, and something is left of the round above the step. By its radius nothing is
    // left of it, and the image of the side still passes the ring outside: up to the plane of the foot it would take a
    // strip of the round with it. So the step stands up to where the side crosses it. From the distance on at which the
    // side goes through the ring the round is covered.
    let lean: f64 = -0.1;
    let slope = sqrt(1.0 + lean * lean);
    let (sine, cosine) = (-lean / slope, 1.0 / slope);
    let mut world = World::new();
    let (body, foot) = disc_rounded_at_its_foot(&mut world, lean);
    let ring = 30.0 - 2.0 * (1.0 + sine) / cosine;
    let over = world.face(foot).edges().next().expect("a rim");
    assert!((over.middle().length() - ring).abs() < 1e-9);
    let moved = |t: f64| move |face: FaceId| if face == foot { 0.0 } else { -t };
    let radius = |y: f64, t: f64| 30.0 + lean * y - t * slope;

    let t = 1.999;
    let [kept] = regular_offset(&mut world, body, moved(t))[..] else {
        panic!("one solid by {t}");
    };
    // The arc left of the round goes from right above its centre's foot to the side, around by a right angle and more.
    let left = 2.0 - t;
    let height = left * (1.0 + sine);
    let arc = ring * left * left * (sine * cosine + asin(sine) + FRAC_PI_2) + (ring * ring + left * left) * height
        - left * left * left * (sine * sine * sine + 1.0) / 3.0;
    let above = 2.0 + left * sine;
    let expected = PI * (ring * ring * t + arc) + frustum(radius(above, t), radius(25.0 - t, t), 25.0 - t - above);
    let found = volume(&world, kept);
    assert!(near(found, expected), "by {t}: {found} instead of {expected}");
    assert_eq!(counts(&world, kept), (5, 4, 0), "by {t}");

    let through_the_ring = 2.0 * (1.0 + sine);
    for t in [2.0, 2.1, through_the_ring - 0.002] {
        let [kept] = regular_offset(&mut world, body, moved(t))[..] else {
            panic!("one solid by {t}");
        };
        let crossed = (radius(0.0, t) - ring) / -lean;
        let expected = PI * ring * ring * crossed + frustum(ring, radius(25.0 - t, t), 25.0 - t - crossed);
        let found = volume(&world, kept);
        assert!(near(found, expected), "by {t}: {found} instead of {expected}");
        assert_eq!(counts(&world, kept), (4, 3, 0), "by {t}");
    }
    for t in [through_the_ring, 2.25, 3.0] {
        let [kept] = regular_offset(&mut world, body, moved(t))[..] else {
            panic!("one solid by {t}");
        };
        let expected = frustum(radius(0.0, t), radius(25.0 - t, t), 25.0 - t);
        let found = volume(&world, kept);
        assert!(near(found, expected), "by {t}: {found} instead of {expected}");
        assert_eq!(counts(&world, kept), (3, 2, 0), "by {t}");
    }
}

#[test]
fn a_refuted_skin_tells_its_place_where_its_pieces_are_not_combined() {
    // A disc 25 high, 30 in radius at its foot and narrower above, the rim of the foot rounded by 2. The side stays and
    // all else moves inwards by 2, the radius of the round: the image of the foot goes on over the round up to the side
    // and leaves a strip of what the round sweeps out of the wall. The pieces of the disc are not combined either.
    let mut world = World::new();
    let (body, _) = disc_rounded_at_its_foot(&mut world, -0.08);
    let is_side = |face: &FaceRef<'_>| matches!(face.surface(), Surface::Cone(_));
    let side = world.body(body).faces().find(is_side).expect("a side").id();
    let is_round = |face: FaceRef<'_>| matches!(face.surface(), Surface::Torus(_));
    let ends_round = |edge: &EdgeRef<'_>| edge.faces().any(is_round);
    let step = world.face(side).edges().find(ends_round).expect("a rim").id();
    let image = |face: FaceId| FaceImage::offset(if face == side { 0.0 } else { -2.0 });
    let refused = world.offset_solid(body, image, keep);
    assert_eq!(refused, Err(SolidOffsetError::UnevenWall(SkinFace::Step(step))));
}

/// The area of the disc of radius `r` about the origin over y > `d`, between x = −`half` and x = `half`.
fn segment_between(r: f64, d: f64, half: f64) -> f64 {
    let w = half.min(sqrt(r * r - d * d));
    w * sqrt(r * r - w * w) + r * r * asin(w / r) - 2.0 * d * w
}

#[test]
fn a_face_between_an_arc_and_its_chord_keeps_its_middle_where_its_short_edges_are_gone() {
    // The prism of height 12 over the disc of radius 10 beyond its chord y = 4, whose tips are cut off at x = ±8.6. By
    // 0.3 all its faces stay. By 1 the cuts are gone, 1.1 wide before: at the top and at the bottom the arc and the
    // chord, no neighbours before, cross twice, and no corner of the old loop lies between them. What they bound stays
    // up to 3, the half of its height.
    let (r, d, half) = (10.0, 4.0, 8.6);
    let high = sqrt(r * r - half * half);
    let corners = [(half, high), (-half, high), (-half, d), (half, d)].map(|(x, y)| Vec3::new(x, y, 0.0));
    let start = acos(half / r);
    let mut segments = vec![crate::ProfileSegment {
        curve: Curve::Circle(Circle::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
            r,
        )),
        t0: start,
        t1: PI - start,
        direction: pm_topology::Direction::Along,
        name: name(Token::Arc, 5),
    }];
    segments.extend((1..4).map(|i| segment(corners[i], corners[(i + 1) % 4], i as u32)));
    let loops = [ProfileLoop {
        segments,
        corners: corners.to_vec(),
    }];
    let mut world = World::new();
    let body = extruded(&mut world, 1, 0.0, &loops, 12.0);
    name_all(&mut world);
    for (t, topology) in [(0.3, (6, 12, 8)), (1.0, (4, 6, 4)), (2.0, (4, 6, 4)), (2.8, (4, 6, 4))] {
        assert_eq!(raw_skin(&mut world, body, -t), Ok(()), "by {t}");
        let [kept] = regular_offset(&mut world, body, |_| -t)[..] else {
            panic!("one solid by {t}");
        };
        assert_eq!(counts(&world, kept), topology, "by {t}");
        let expected = segment_between(r - t, d + t, half - t) * (12.0 - 2.0 * t);
        let found = volume(&world, kept);
        assert!(near(found, expected), "by {t}: {found} instead of {expected}");
    }
    assert!(raw_skin(&mut world, body, -3.1).is_err());
    assert_eq!(regular_offset(&mut world, body, |_| -3.1), vec![]);
}

#[test]
fn a_band_between_parallel_faces_that_pass_each_other_closes_no_gap() {
    // The plate 20 × 10 × 3 moved inwards by 2: its sides are bands whose neighbours, the top and the bottom, pass each
    // other. They are parallel and meet nowhere: the plate has no skin, and the failure names an edge that collapses.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 10.0, 3.0));
    let before = sizes(&world);
    let failed = raw_skin(&mut world, body, -2.0);
    assert!(
        matches!(failed, Err(SkinError::Collapses(_) | SkinError::LoopsPass(_))),
        "{failed:?}"
    );
    assert_eq!(sizes(&world), before, "a failure leaves the world as it was");
}

#[test]
fn a_face_without_loops_is_its_image_on_the_whole_of_its_surface() {
    // The ball of radius 10, one face on a whole sphere without loops: it has no edge and no vertex to plan, and its
    // image is the whole sphere of radius 10 + d. Against the closed form (4/3)π(10 + d)³, outwards and inwards.
    for d in [5.0, -4.0] {
        let mut world = World::new();
        let body = crate::boolean_tests::ball(&mut world, 1, Vec3::ZERO, 10.0);
        let moved = solid_offset(&mut world, body, |_| d);
        let r: f64 = 10.0 + d;
        let expected = 4.0 / 3.0 * PI * r * r * r;
        let measured = world
            .body(moved)
            .mass_properties(1e-9 * expected)
            .expect("converges")
            .volume;
        assert!(
            (measured - expected).abs() < 1e-6 * expected,
            "{measured} for {expected}"
        );
        assert_eq!(counts(&world, moved), (1, 0, 0), "one face, no edge, no vertex");
    }
    // Moved inwards beyond its centre the sphere is turned inside out everywhere: the face keeps no region, has no
    // loop to draw together, and goes. Nothing is left, as of the ball of radius 10 − 12 of the general case.
    let mut world = World::new();
    let body = crate::boolean_tests::ball(&mut world, 1, Vec3::ZERO, 10.0);
    name_all(&mut world);
    let before = sizes(&world);
    let skin = crate::skin::solid_skin(&mut world, body, |_| FaceImage::offset(-12.0), |_| name(Token::Body, 9));
    assert!(matches!(skin, Ok(None)), "{skin:?}");
    let nothing = world
        .offset_solid(body, |_| FaceImage::offset(-12.0), keep)
        .expect("nothing is left");
    assert!(nothing.is_empty(), "{nothing:?}");
    assert_eq!(sizes(&world), before, "nothing is added to the world");
}

#[test]
fn the_image_of_a_closed_edge_closes_with_the_period_of_the_edge() {
    // A ball of radius 10 with a hole of radius 3 bored through it 1 beside its axis: a rim of the hole on the ball is
    // no circle, and its curve on the sphere is a fitted one that winds once around. Moved outwards by 2, the image of
    // the rim on the sphere of radius 12 closes as the rim does, with its period.
    let mut world = World::new();
    let body = crate::boolean_tests::ball(&mut world, 1, Vec3::ZERO, 10.0);
    let tool = column(&mut world, 2, 1.0, 0.0, 3.0, -20.0, 40.0);
    let holed = world.boolean(body, &[tool], BoolOp::Subtract).expect("a hole").bodies[0];
    let round = world
        .body(holed)
        .faces()
        .find(|face| matches!(face.surface(), Surface::Sphere(_)))
        .expect("the face on the sphere")
        .id();
    let rims: Vec<_> = world.face(round).lanes().map(|lane| lane.edge().id()).collect();
    assert_eq!(rims.len(), 2, "a rim at either end of the hole");
    let plan = crate::skin::planned(&world, &[round], &[FaceImage::offset(2.0)]).expect("a sphere grows");
    for rim in rims {
        let old = world.edge(rim);
        assert!(old.is_ring());
        let period = old.curve().period().expect("a rim closes");
        let (image, (t0, t1), _) = plan.edge(rim).expect("the rim keeps its image");
        assert_eq!(image.period(), Some(period), "the image of the rim");
        assert!(near(t1 - t0, period));
        // It lies on the sphere of radius 12, over the point of the rim.
        for part in [0.0, 0.3, 0.7] {
            let t = old.t0() + part * period;
            assert!(image.eval(t).dist(old.curve().eval(t) * 1.2) < 1e-6);
        }
    }
}

#[test]
fn the_image_of_an_edge_with_one_face_in_the_skin_is_not_smooth() {
    // Two walls of a box at a right angle, as a sheet. A boundary edge of it that still says it joins two faces
    // tangentially has one face in the skin: its image joins nothing, whatever the edge says.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 30.0));
    let keep = [Vec3::X, Vec3::Y];
    let gone: Vec<FaceId> = world
        .body(body)
        .faces()
        .filter(|f| !keep.iter().any(|k| f.normal(f.inner_point()).coincides(*k, 1e-9)))
        .map(|f| f.id())
        .collect();
    assert_eq!(world.delete_faces(&gone), vec![body]);
    let rim: Vec<_> = world
        .body(body)
        .edges()
        .filter(|e| e.lanes().count() == 1)
        .map(|e| e.id())
        .collect();
    assert_eq!(rim.len(), 6);
    for &edge in &rim {
        world.edge_mut(edge).set_smooth(true);
    }
    let faces: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
    let skin = world
        .offset_faces(&faces, 1.0, |_| name(Token::Body, 9))
        .expect("two walls move");
    assert_eq!(skin.len(), 1);
    let edges: Vec<(usize, bool)> = world
        .body(skin[0].body)
        .edges()
        .map(|e| (e.lanes().count(), e.is_smooth()))
        .collect();
    assert_eq!(edges.iter().filter(|&&(lanes, _)| lanes == 1).count(), 6);
    assert!(edges.iter().all(|&(_, smooth)| !smooth), "{edges:?}");
}

/// A column with a ridge along its side that sinks into it at both ends: the loft through three pentagons 10 apart,
/// whose fifth corner lies on the side x = 10 at the foot and at the top and `out` beyond it in the middle (a groove
/// for a negative one). The body and the edge along the ridge, at both ends of which its faces are tangent.
pub(crate) fn ridged_column(world: &mut World, out: f64) -> (BodyId, pm_topology::EdgeId) {
    use crate::loft::tests::{polygon, sheet};
    let sections = [(10.0, 0.0), (10.0 + out, 10.0), (10.0, 20.0)].map(|(corner, z)| {
        let pentagon = [(0.0, 0.0), (10.0, 0.0), (corner, 5.0), (10.0, 10.0), (0.0, 10.0)];
        sheet(world, &[polygon(&pentagon, z)], z, false)
    });
    let body = world
        .loft(
            &sections,
            crate::LoftEnds::NONE,
            None,
            &[],
            &[],
            crate::GuideInfluence::ToNextSharp,
            name(Token::Body, 2),
            crate::loft::operation_tests::namer(),
        )
        .expect("a loft of three pentagons");
    for section in sections {
        world.remove_body(section);
    }
    let edge = crate::blend_tests::edge_between(world, body, Vec3::new(10.0, 5.0, 0.0), Vec3::new(10.0, 5.0, 20.0));
    (body, edge)
}

#[test]
fn a_solid_whose_round_closes_in_a_point_at_both_ends_moves_in_by_less_than_its_radius_by_it_and_by_more() {
    // The walls beside the ridge x = 10 + g(z) become tangent at its ends, with g(z) = 2·(1 − 1.5·t² + 0.5·|t|³) and
    // t = (z − 10) / 10, the natural spline through the three corners. The round between them closes there in a point
    // of the foot and of the top. All faces but the foot move inwards. By less than the
    // radius a narrower round stays, which does not close at the foot: there the point on the normal of both walls
    // leaves the plane of the foot, and beside it the walls open. By the radius and more the round vanishes, and the
    // walls meet in a sharp edge from end to end, as without a round.
    //
    // By hand: the integral over y and z of the lower envelope of both walls x = 10 + g(z) · y / 5, mirrored at y = 5,
    // moved along their normals, with the ball of the radius that is left rolled along between them; beyond its ends
    // the ridge goes on straight.
    let (sharp, rounded) = ((7, 15, 10), (8, 18, 12));
    for (radius, by, by_hand, shape) in [
        (0.0, 0.5, 1698.957214049, sharp),
        (0.0, 1.0, 1327.963906392, sharp),
        (0.0, 1.5, 1009.099239341, sharp),
        (0.0, 2.0, 739.490029379, sharp),
        (1.0, 0.3, 1862.525734414, rounded),
        (1.0, 0.5, 1698.918081533, rounded),
        (1.0, 1.0, 1327.963906392, sharp),
        (1.0, 1.5, 1009.099239341, sharp),
        (1.0, 2.0, 739.490029379, sharp),
        (2.0, 0.5, 1698.604080699, rounded),
        (2.0, 1.5, 1009.061531853, rounded),
        (2.0, 2.0, 739.490029379, sharp),
    ] {
        let mut world = World::new();
        let (body, ridge) = ridged_column(&mut world, 2.0);
        name_all(&mut world);
        if radius > 0.0 {
            crate::blend_tests::fillet(&mut world, body, &[(vec![ridge], radius)]).expect("a round along the ridge");
            assert_eq!(
                counts(&world, body),
                (8, 16, 10),
                "it closes in the vertices of the ridge"
            );
            name_all(&mut world);
        }
        let foot = face_facing(&world, body, -Vec3::Z);
        let image = |face: FaceId| match face == foot {
            true => FaceImage::identity(),
            false => FaceImage::offset(-by),
        };
        let moved = world.offset_solid(body, image, keep).expect("the solid moved inwards");
        let [moved] = moved[..] else {
            panic!("one solid, got {moved:?}");
        };
        name_all(&mut world);
        assert_eq!(
            world.deep_check(Some(moved)),
            Vec::new(),
            "round {radius} moved by {by}"
        );
        assert_eq!(counts(&world, moved), shape, "round {radius} moved by {by}");
        let volume = volume(&world, moved);
        assert!(
            (volume - by_hand).abs() < 1e-4,
            "round {radius} moved by {by}: {volume} against {by_hand}"
        );
    }
}
