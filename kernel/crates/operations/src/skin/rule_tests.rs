//! Tests of the rule by which the skin decides the edges and vertices of a local operation: from the images of their
//! places under the images of their faces ([`FaceImage`]), for offsets and for faces taken onto other surfaces.

use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometry::{
    Cone, Curve, CurveEval, DomainLimit, Frame, Frame2, KnotVector, NurbsCurve, NurbsCurve2, PCurve, PCurveEval, Plane,
    Surface, SurfaceEval,
};
use pm_naming::{Name, Token};
use pm_numerics::{LINEAR_RESOLUTION, Transform, Vec2, Vec3};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, EdgeId, FaceId, LaneId, World};

use super::{EdgeKind, FaceImage, Gaps, Moving, SkinError, changed_faces, edge_kinds, planned, solid_skin};
use crate::boolean_tests::{block, extruded, name_all};
use crate::tests::slot;

/// The angle by which a drafted face is turned about its foot in these tests, in rad.
const DRAFT: f64 = 0.1;

fn name(n: u32) -> Name {
    Name::numbered(None, Token::Body, n)
}

/// The face of `body` whose normal at its inner point is `normal`.
fn facing(world: &World, body: BodyId, normal: Vec3) -> FaceId {
    world
        .body(body)
        .faces()
        .find(|f| f.normal(f.inner_point()).coincides(normal, 1e-9))
        .expect("a face of that normal")
        .id()
}

/// The edge the faces `a` and `b` share.
fn between(world: &World, a: FaceId, b: FaceId) -> EdgeId {
    world
        .face(a)
        .lanes()
        .map(|lane| lane.edge())
        .find(|edge| edge.lanes().any(|lane| lane.face().id() == b))
        .expect("the faces share an edge")
        .id()
}

/// What the edge `edge` of `body` is in the skin of all its faces under `image`.
fn kind(world: &World, body: BodyId, image: &dyn Fn(FaceId) -> FaceImage, edge: EdgeId) -> EdgeKind {
    let faces: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
    let index = faces.iter().enumerate().map(|(k, &f)| (f, k)).collect();
    let moving: Vec<Moving> = faces.iter().map(|&f| Moving::of(world.face(f), &image(f))).collect();
    let ids: Vec<_> = world.body(body).edges().map(|e| e.id()).collect();
    edge_kinds(world, &ids, &index, &moving, &Gaps::default()).0[&edge]
}

/// The surface of `face` turned rigidly by `by`: a surface with the parameters of the old one.
fn turned(world: &World, face: FaceId, by: &Transform) -> FaceImage {
    FaceImage::onto(world.face(face).surface().transformed(by), identity_map())
}

/// μ = the identity.
fn identity_map() -> Frame2 {
    Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y)
}

/// The slot 4 long with ends of radius 1 and 5 high ([`slot`]): its flat side at y = 0 and the half cylinder at x = 4
/// beside it, tangent along the vertical edge at (4, 0).
fn slot_with_tangent_end(world: &mut World) -> (BodyId, FaceId, FaceId) {
    let body = extruded(world, 1, 0.0, &[slot()], 5.0);
    let flat = facing(world, body, -Vec3::Y);
    let end = facing(world, body, Vec3::X);
    (body, flat, end)
}

#[test]
fn an_edge_is_decided_by_the_images_of_its_places_and_the_normals_there() {
    // The rule: images that agree give the image; images that differ give a step where the normals agree and a sharp
    // edge where they do not.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 10.0, 10.0));
    let (top, side, front) = (
        facing(&world, body, Vec3::Z),
        facing(&world, body, Vec3::X),
        facing(&world, body, -Vec3::Y),
    );
    let (rim, corner) = (between(&world, top, side), between(&world, side, front));
    // A face moved and a neighbour at an angle: sharp; two faces not chosen: the image.
    let top_up = |face: FaceId| {
        if face == top {
            FaceImage::offset(5.0)
        } else {
            FaceImage::identity()
        }
    };
    assert_eq!(kind(&world, body, &top_up, rim), EdgeKind::Sharp);
    assert_eq!(kind(&world, body, &top_up, corner), EdgeKind::Image);
    // Every face offset by one distance: every sharp edge stays sharp.
    let all = |_: FaceId| FaceImage::offset(2.0);
    assert_eq!(kind(&world, body, &all, rim), EdgeKind::Sharp);
    assert_eq!(kind(&world, body, &all, corner), EdgeKind::Sharp);
    // The same move of the top as a replaced surface, the plane 5 higher with the parameters of the old one.
    let lifted = turned(&world, top, &Transform::from_translation(Vec3::Z * 5.0));
    let top_onto = |face: FaceId| {
        if face == top {
            lifted.clone()
        } else {
            FaceImage::identity()
        }
    };
    assert_eq!(kind(&world, body, &top_onto, rim), EdgeKind::Sharp);
    assert_eq!(kind(&world, body, &top_onto, corner), EdgeKind::Image);
}

#[test]
fn faces_tangent_along_an_edge_keep_it_where_their_images_agree_and_step_where_only_their_normals_do() {
    // The flat side of the slot and its end are tangent along the edge at (4, 0), which is stored as smooth. Each case
    // is decided once by the special case of the stored smoothness and once by the general one, the images and the
    // normals at the places, with the smoothness cleared.
    let mut world = World::new();
    let (body, flat, end) = slot_with_tangent_end(&mut world);
    let edge = between(&world, flat, end);
    assert!(world.edge(edge).is_smooth());
    let pair = |a: FaceImage, b: FaceImage| {
        move |face: FaceId| {
            if face == flat {
                a.clone()
            } else if face == end {
                b.clone()
            } else {
                FaceImage::identity()
            }
        }
    };
    let half = LINEAR_RESOLUTION / 2.0;
    let cases = [
        // Both moved by one distance: the image.
        (FaceImage::offset(1.0), FaceImage::offset(1.0), EdgeKind::Image),
        // A moved face and an unmoved one tangent to it: a step.
        (FaceImage::offset(1.0), FaceImage::identity(), EdgeKind::Step),
        // Distances that differ by half the resolution: the images agree, the image.
        (FaceImage::offset(1.0), FaceImage::offset(1.0 + half), EdgeKind::Image),
        // Neither moves: the image.
        (FaceImage::identity(), FaceImage::identity(), EdgeKind::Image),
    ];
    for smooth in [true, false] {
        world.edge_mut(edge).set_smooth(smooth);
        for (a, b, expected) in &cases {
            assert_eq!(
                kind(&world, body, &pair(a.clone(), b.clone()), edge),
                *expected,
                "smooth {smooth}: {a:?} and {b:?}"
            );
        }
    }
    // The flat side moved by 1 onto its plane moved along its normal, with the old parameters: against the end at rest
    // a step, against the end offset by 1 the image.
    let moved = turned(&world, flat, &Transform::from_translation(-Vec3::Y));
    assert_eq!(
        kind(&world, body, &pair(moved.clone(), FaceImage::identity()), edge),
        EdgeKind::Step
    );
    assert_eq!(
        kind(&world, body, &pair(moved, FaceImage::offset(1.0)), edge),
        EdgeKind::Image
    );
}

#[test]
fn a_drafted_face_keeps_its_foot_and_cuts_its_other_neighbours() {
    // The side x = 20 of the block 20 × 10 × 10 turned by the draft about its foot, the line z = 0 in it, outwards.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 10.0, 10.0));
    let [side, front, top, bottom] = [Vec3::X, -Vec3::Y, Vec3::Z, -Vec3::Z].map(|n| facing(&world, body, n));
    let side_draft = turned(
        &world,
        side,
        &Transform::from_rotation_about(Vec3::new(20.0, 0.0, 0.0), Vec3::Y, DRAFT),
    );
    let front_draft = turned(
        &world,
        front,
        &Transform::from_rotation_about(Vec3::ZERO, Vec3::X, DRAFT),
    );
    let drafted = |faces: Vec<(FaceId, FaceImage)>| {
        move |face: FaceId| {
            faces
                .iter()
                .find(|(of, _)| *of == face)
                .map_or_else(FaceImage::identity, |(_, image)| image.clone())
        }
    };
    let one = drafted(vec![(side, side_draft.clone())]);
    // The parting edge, in the neutral plane: its images agree, it stays.
    assert_eq!(kind(&world, body, &one, between(&world, side, bottom)), EdgeKind::Image);
    // The top of the drafted wall and the edge to the undrafted front: their images differ, so do the normals.
    assert_eq!(kind(&world, body, &one, between(&world, side, top)), EdgeKind::Sharp);
    assert_eq!(kind(&world, body, &one, between(&world, side, front)), EdgeKind::Sharp);
    // Two drafted walls at a corner: the two drafted surfaces cut.
    let two = drafted(vec![(side, side_draft), (front, front_draft)]);
    assert_eq!(kind(&world, body, &two, between(&world, side, front)), EdgeKind::Sharp);
}

#[test]
fn drafted_faces_tangent_along_a_ruling_stay_tangent_and_a_drafted_face_cuts_an_undrafted_tangent_one() {
    // The flat side of the slot turned by the draft about its foot (y = 0, z = 0) outwards, and the end drafted onto
    // the cone through its foot circle that opens by the draft, with v the length along the ruling: both rulings
    // through the foot of the tangent edge become the one ruling of both images.
    let mut world = World::new();
    let (body, flat, end) = slot_with_tangent_end(&mut world);
    let edge = between(&world, flat, end);
    let flat_draft = turned(
        &world,
        flat,
        &Transform::from_rotation_about(Vec3::ZERO, Vec3::X, DRAFT),
    );
    let Surface::Cylinder(cylinder) = world.face(end).surface() else {
        panic!("the end of a slot lies on a cylinder");
    };
    let cone = Surface::Cone(Cone::new(*cylinder.frame(), cylinder.radius(), DRAFT));
    let end_draft = FaceImage::onto(cone, identity_map());
    let both = |face: FaceId| {
        if face == flat {
            flat_draft.clone()
        } else if face == end {
            end_draft.clone()
        } else {
            FaceImage::identity()
        }
    };
    assert_eq!(kind(&world, body, &both, edge), EdgeKind::Image);
    // Only the flat side drafted: the images agree at the foot and part above it, and the drafted plane crosses the
    // cylinder there.
    let flat_only = |face: FaceId| {
        if face == flat {
            flat_draft.clone()
        } else {
            FaceImage::identity()
        }
    };
    assert_eq!(kind(&world, body, &flat_only, edge), EdgeKind::Sharp);
}

/// The skin of all faces of the solid `body` under `image`, with its volume and its numbers of faces, edges and
/// vertices.
fn skin(world: &mut World, body: BodyId, image: impl Fn(FaceId) -> FaceImage) -> (BodyId, f64, [usize; 3]) {
    let made = solid_skin(world, body, image, |_| name(9))
        .expect("the skin keeps the topology")
        .expect("something is left")
        .body;
    let of = world.body(made);
    assert_eq!(of.kind(), BodyKind::Solid);
    let counts = [of.faces().count(), of.edges().count(), of.vertices().count()];
    let volume = of.mass_properties(1e-9).expect("converges").volume;
    name_all(world);
    assert_eq!(world.deep_check(Some(made)), vec![], "the full check");
    (made, volume, counts)
}

#[test]
fn a_step_lower_than_the_resolution_is_no_face() {
    // The slot moved outwards by 1, its end by half the resolution more: the same solid as with 1 everywhere, without
    // a step face.
    let mut world = World::new();
    let (body, _, end) = slot_with_tangent_end(&mut world);
    name_all(&mut world);
    let (_, general, counts) = skin(&mut world, body, |_| FaceImage::offset(1.0));
    let (_, special, near) = skin(&mut world, body, |face| {
        FaceImage::offset(if face == end {
            1.0 + LINEAR_RESOLUTION / 2.0
        } else {
            1.0
        })
    });
    assert_eq!(near, counts);
    assert!((special - general).abs() < 1e-3, "{special} against {general}");
}

#[test]
fn a_surface_whose_map_exchanges_the_axes_or_reverses_a_sense_is_the_surface_with_the_old_parameters() {
    // The top of the block 20 × 10 × 10 onto the plane 5 above it: with the parameters of the old plane, with the axes
    // exchanged (u along the old v, v against the old u) and with the sense of v reversed (and the normal with it).
    // Each is the block 20 × 10 × 15.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 10.0, 10.0));
    name_all(&mut world);
    let top = facing(&world, body, Vec3::Z);
    let Surface::Plane(plane) = world.face(top).surface() else {
        panic!("the top of a block is a plane");
    };
    let frame = *plane.frame();
    let origin = frame.origin() + Vec3::Z * 5.0;
    let (x, y, z) = (frame.x(), frame.y(), frame.z());
    let images = [
        FaceImage::onto(
            Surface::Plane(Plane::new(Frame::new(origin, z, x).expect("axes"))),
            identity_map(),
        ),
        FaceImage::onto(
            Surface::Plane(Plane::new(Frame::new(origin, z, y).expect("axes"))),
            Frame2::new(Vec2::ZERO, -Vec2::Y, Vec2::X),
        ),
        FaceImage::onto(
            Surface::Plane(Plane::new(Frame::new(origin, -z, x).expect("axes"))),
            Frame2::new(Vec2::ZERO, Vec2::X, -Vec2::Y),
        ),
    ];
    let (general, volume, counts) = skin(&mut world, body, |face| {
        if face == top {
            images[0].clone()
        } else {
            FaceImage::identity()
        }
    });
    assert!((volume - 3000.0).abs() < 1e-6, "{volume}");
    let corners = |world: &World, of: BodyId| {
        let mut points: Vec<[i64; 3]> = world
            .body(of)
            .vertices()
            .map(|v| {
                let p = v.point();
                [p.x, p.y, p.z].map(|c| (c * 1e6).round() as i64)
            })
            .collect();
        points.sort_unstable();
        points
    };
    let expected = corners(&world, general);
    for image in &images[1..] {
        let (made, other, numbers) = skin(&mut world, body, |face| {
            if face == top {
                image.clone()
            } else {
                FaceImage::identity()
            }
        });
        assert_eq!(numbers, counts, "{image:?}");
        assert!((other - volume).abs() < 1e-6, "{image:?}: {other}");
        assert_eq!(corners(&world, made), expected, "{image:?}");
        let moved = world
            .body(made)
            .faces()
            .find(|f| f.normal(f.inner_point()).coincides(Vec3::Z, 1e-9))
            .expect("a top");
        let inner = moved.inner_point();
        assert!(
            (moved.surface().eval(inner.x, inner.y).z - 15.0).abs() < 1e-9,
            "the top faces up on its new surface"
        );
    }
}

#[test]
fn the_faces_that_change_are_the_moved_ones_and_those_at_a_vertex_of_them() {
    // The block with its top moved: the top and the four sides change, the bottom keeps its surface and its corners.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 10.0, 10.0));
    let (top, bottom) = (facing(&world, body, Vec3::Z), facing(&world, body, -Vec3::Z));
    let faces: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
    let images: Vec<FaceImage> = faces
        .iter()
        .map(|&face| {
            if face == top {
                FaceImage::offset(5.0)
            } else {
                FaceImage::identity()
            }
        })
        .collect();
    let plan = planned(&world, &faces, &images).expect("a block has the skin");
    let changed = changed_faces(&world, &plan);
    assert_eq!(changed.len(), 5);
    assert!(changed.contains(&top) && !changed.contains(&bottom));
    assert!(changed.is_sorted(), "ascending");
    // Every face offset: every face changes.
    let all = vec![FaceImage::offset(1.0); faces.len()];
    let plan = planned(&world, &faces, &all).expect("a block has the skin");
    assert_eq!(changed_faces(&world, &plan).len(), faces.len());
}

#[test]
fn a_face_that_meets_new_neighbours_over_one_that_vanishes_is_changed() {
    // A block 10 wide and 10 deep with the edge at (10, 10) cut by a face from (10, 8) to (8, 10). The side x = 10
    // moved in by 3 passes the cut, which keeps no region: the side y = 10, which had no edge and no vertex at the
    // moved side, meets its image at (7, 10) and is changed, with every face at a vertex of the moved side or of the
    // cut. The side x = 0 keeps its corners and is the face it was.
    let mut world = World::new();
    let corners = [(0.0, 0.0), (10.0, 0.0), (10.0, 8.0), (8.0, 10.0), (0.0, 10.0)];
    let body = crate::boolean_tests::prism_at(&mut world, 1, &corners, 0.0, 10.0);
    name_all(&mut world);
    let (right, back, left) = (
        facing(&world, body, Vec3::X),
        facing(&world, body, Vec3::Y),
        facing(&world, body, -Vec3::X),
    );
    let cut = facing(
        &world,
        body,
        Vec3::new(1.0, 1.0, 0.0).normalized().expect("a direction"),
    );
    let at_back = |v: pm_topology::VertexRef<'_>| v.faces().any(|f| f.id() == back);
    assert!(world.face(right).lanes().all(|l| !l.edge().vertices().any(at_back)));
    let image = |face: FaceId| {
        if face == right {
            FaceImage::offset(-3.0)
        } else {
            FaceImage::identity()
        }
    };
    let faces: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
    let skin = solid_skin(&mut world, body, image, |_| name(9))
        .expect("the skin holds")
        .expect("a solid is left");
    assert!(skin.faces.iter().all(|&(old, _)| old != cut), "the cut keeps no region");
    let unchanged: Vec<FaceId> = faces
        .iter()
        .copied()
        .filter(|f| skin.changed.binary_search(f).is_err())
        .collect();
    assert_eq!(
        unchanged,
        vec![cut, left],
        "the cut has no image, the side x = 0 the one it had"
    );
    // The image of the side y = 10 has the image of the moved side beside it, over the edge from (7, 10, 0) up.
    let image_of = |old: FaceId| skin.faces.iter().find(|&&(o, _)| o == old).expect("an image").1;
    let shared = between(&world, image_of(back), image_of(right));
    let ends = world.edge(shared).vertices().map(|v| v.point()).collect::<Vec<_>>();
    assert!(
        ends.iter()
            .all(|p| (p.x - 7.0).abs() < 1e-9 && (p.y - 10.0).abs() < 1e-9),
        "{ends:?}"
    );
    name_all(&mut world);
    assert_eq!(world.deep_check(Some(skin.body)), vec![], "the full check");
    let volume = world.body(skin.body).mass_properties(1e-9).expect("converges").volume;
    assert!((volume - 700.0).abs() < 1e-6, "{volume}");
}

#[test]
fn a_face_at_the_end_of_an_edge_that_collapses_is_changed() {
    // The bottom of the block 40 x 40 x 20 turned by 25 degrees about the line through the origin across its
    // diagonal: it rises past the top at the corner (40, 40), where the vertical edge collapses while both its sides
    // keep a region, and meets the top along a new edge. The top has no vertex at the bottom: its corner at
    // (40, 40, 20) lies at two sides that keep their image, and is taken from its place only by the edge that
    // collapses. All six faces are changed.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
    let (top, bottom) = (facing(&world, body, Vec3::Z), facing(&world, body, -Vec3::Z));
    let across = Vec3::new(1.0, -1.0, 0.0).normalized().expect("a direction");
    let motion = Transform::from_rotation_about(Vec3::ZERO, across, 25.0f64.to_radians());
    let turned = world
        .face(bottom)
        .surface()
        .set_image(&motion, world.face(bottom).inner_point())
        .expect("a plane has an image under a motion")
        .surface;
    let image = |face: FaceId| {
        if face == bottom {
            FaceImage::moved(turned.clone())
        } else {
            FaceImage::identity()
        }
    };
    let faces: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
    let skin = solid_skin(&mut world, body, image, |_| name(9))
        .expect("the skin holds")
        .expect("a solid is left");
    assert_eq!(skin.changed, faces, "every face, the top among them");
    let image_of = |old: FaceId| skin.faces.iter().find(|&&(o, _)| o == old).expect("an image").1;
    assert_eq!(
        world.face(image_of(top)).lanes().count(),
        5,
        "the top has an edge with the bottom"
    );
}

#[test]
#[should_panic(expected = "keeps the axes of the plane or exchanges them")]
fn a_map_that_turns_the_axes_is_no_image() {
    let ground = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("axes")));
    let half = std::f64::consts::FRAC_1_SQRT_2;
    FaceImage::onto(
        ground,
        Frame2::new(Vec2::ZERO, Vec2::new(half, half), Vec2::new(-half, half)),
    );
}

/// The straight edge `edge`, a line with lines in the parameter planes of its faces, stored instead as data that end
/// at its ends: its curve and the curves of its lanes as NURBS of degree 1 over its range, at the same parameter, bounded
/// where their data end, as the data of an intersection are. The same edge, whose curves do not go on beyond its ends.
fn as_data(world: &mut World, edge: EdgeId) {
    let (t0, t1) = (world.edge(edge).t0(), world.edge(edge).t1());
    let knots = || Arc::new(KnotVector::new(1, vec![t0, t0, t1, t1], false).expect("one span"));
    let curve = world.edge(edge).curve().clone();
    let nurbs = NurbsCurve::new(knots(), vec![curve.eval(t0), curve.eval(t1)], Vec::new())
        .expect("a segment")
        .bounded([DomainLimit::EndOfData; 2]);
    world.edge_mut(edge).set_curve(Curve::Nurbs(Arc::new(nurbs)));
    let lanes: Vec<(LaneId, PCurve)> = world.edge(edge).lanes().map(|l| (l.id(), l.pcurve().clone())).collect();
    for (lane, pcurve) in lanes {
        let data = NurbsCurve2::new(knots(), vec![pcurve.eval(t0), pcurve.eval(t1)], Vec::new())
            .expect("a segment")
            .bounded([DomainLimit::EndOfData; 2]);
        world.lane_mut(lane).set_pcurve(PCurve::Nurbs2(Arc::new(data)));
    }
    assert!(!world.edge(edge).is_analytic());
}

/// The image `moved` for the face `chosen`, the identity for every other.
fn only(chosen: FaceId, moved: FaceImage) -> impl Fn(FaceId) -> FaceImage {
    move |face: FaceId| {
        if face == chosen {
            moved.clone()
        } else {
            FaceImage::identity()
        }
    }
}

#[test]
fn an_edge_whose_images_agree_and_whose_image_surfaces_cross_is_its_image_only_where_its_curves_hold_it() {
    // The vertical edge between the side x = 20 and the front y = 0 of the block 20 × 10 × 10: neither moves, and the
    // two planes cross along it. The top moved up moves its upper vertex along it.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 10.0, 10.0));
    let [top, side, front, back] = [Vec3::Z, Vec3::X, -Vec3::Y, Vec3::Y].map(|n| facing(&world, body, n));
    let corner = between(&world, side, front);
    name_all(&mut world);
    let raised = only(top, FaceImage::offset(5.0).on_steps());
    let (volume, corners) = volume_and_corners(&mut world, body, &raised);
    let up = only(top, FaceImage::offset(5.0));
    // A line runs on beyond its ends: its image.
    assert_eq!(kind(&world, body, &up, corner), EdgeKind::Image);
    // The same edge as data that end at its ends: the branch of the two planes.
    as_data(&mut world, corner);
    assert_eq!(kind(&world, body, &up, corner), EdgeKind::Sharp);
    // On steps the top has its own point. Only the side and front constrain the upper end of the data.
    assert_eq!(kind(&world, body, &raised, corner), EdgeKind::Image);
    let (bounded, on_steps) = volume_and_corners(&mut world, body, &raised);
    assert!((bounded - volume).abs() < 1e-6);
    assert_eq!(on_steps, corners);
    // Moving the bottom without steps still takes the lower end beyond the data.
    let bottom = facing(&world, body, -Vec3::Z);
    let both = |face| {
        if face == bottom {
            FaceImage::offset(1.0)
        } else {
            raised(face)
        }
    };
    assert_eq!(kind(&world, body, &both, corner), EdgeKind::Sharp);
    // The back moved: no face at either vertex of the edge moves, its ends stay, and the data hold it.
    let away = only(back, FaceImage::offset(5.0));
    assert_eq!(kind(&world, body, &away, corner), EdgeKind::Image);
}

#[test]
fn one_step_leaves_the_corners_of_a_closed_fan_connected_through_the_other_edges() {
    // Growing the half cylinder leaves a step against the flat side. The top still joins both walls, so the
    // image of the half cylinder constrains the end of the edge between the flat side and the top.
    let mut world = World::new();
    let (body, flat, end) = slot_with_tangent_end(&mut world);
    let top = facing(&world, body, Vec3::Z);
    let edge = between(&world, flat, top);
    as_data(&mut world, edge);
    let grow = only(end, FaceImage::offset(1.0));
    assert_eq!(kind(&world, body, &grow, between(&world, flat, end)), EdgeKind::Step);
    assert_eq!(kind(&world, body, &grow, between(&world, top, end)), EdgeKind::Sharp);
    assert_eq!(kind(&world, body, &grow, edge), EdgeKind::Sharp);
}

#[test]
fn an_edge_whose_image_surfaces_touch_is_its_image_also_where_its_curves_end() {
    // The flat side and the end of the slot are tangent along the vertical edge at (4, 0), stored as data that end at
    // its ends: neither moves, the top moved up moves the upper vertex along it, and no branch can be followed there.
    let mut world = World::new();
    let (body, flat, end) = slot_with_tangent_end(&mut world);
    let top = facing(&world, body, Vec3::Z);
    let edge = between(&world, flat, end);
    as_data(&mut world, edge);
    assert_eq!(
        kind(&world, body, &only(top, FaceImage::offset(5.0)), edge),
        EdgeKind::Image
    );
}

/// The volume and the corners (rounded to 10⁻⁶) of the skin of `body` under `image`, which the full check passes.
fn volume_and_corners(world: &mut World, body: BodyId, image: impl Fn(FaceId) -> FaceImage) -> (f64, Vec<[i64; 3]>) {
    let (made, volume, _) = skin(world, body, image);
    let mut corners: Vec<[i64; 3]> = world
        .body(made)
        .vertices()
        .map(|v| {
            let p = v.point();
            [p.x, p.y, p.z].map(|c| (c * 1e6).round() as i64)
        })
        .collect();
    corners.sort_unstable();
    (volume, corners)
}

#[test]
fn an_edge_that_keeps_its_image_as_a_line_is_the_branch_of_its_faces_as_data_that_end() {
    // The block 20 × 10 × 10 with its top moved up by 5 and down by 4: every vertical edge keeps its image as a line
    // (the special case), and the one between the side x = 20 and the front y = 0 is followed as the branch of the two
    // planes once its curves end at its ends (the general case). Both are the block 20 × 10 × 15 and 20 × 10 × 6.
    for (shift, volume) in [(5.0, 3000.0), (-4.0, 1200.0)] {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 10.0, 10.0));
        name_all(&mut world);
        let [top, side, front] = [Vec3::Z, Vec3::X, -Vec3::Y].map(|n| facing(&world, body, n));
        let (special, corners) = volume_and_corners(&mut world, body, only(top, FaceImage::offset(shift)));
        let corner = between(&world, side, front);
        as_data(&mut world, corner);
        let (general, traced) = volume_and_corners(&mut world, body, only(top, FaceImage::offset(shift)));
        assert!((special - volume).abs() < 1e-6, "{shift}: {special}");
        assert!((general - special).abs() < 1e-6, "{shift}: {general} against {special}");
        assert_eq!(traced, corners, "{shift}");
    }
}

#[test]
fn a_vertex_that_moves_along_a_tangent_edge_past_the_end_of_its_curve_has_no_point() {
    // The slot 5 high whose tangent edge at (4, 0) is stored as data that end at its ends. The top moved down by 2
    // cuts the edge within its data, as the line does; moved up by 2 the upper vertex runs past the end of the data
    // between two surfaces that touch along it, where no branch can be followed: the skin fails at that vertex.
    let mut world = World::new();
    let (body, flat, end) = slot_with_tangent_end(&mut world);
    name_all(&mut world);
    let top = facing(&world, body, Vec3::Z);
    let edge = between(&world, flat, end);
    let (line, corners) = volume_and_corners(&mut world, body, only(top, FaceImage::offset(-2.0)));
    let upper = world
        .edge(edge)
        .vertices()
        .find(|v| v.point().z > 1.0)
        .expect("an upper end")
        .id();
    as_data(&mut world, edge);
    let (data, cut) = volume_and_corners(&mut world, body, only(top, FaceImage::offset(-2.0)));
    assert!((data - line).abs() < 1e-6, "{data} against {line}");
    assert_eq!(cut, corners);
    let raised = solid_skin(&mut world, body, only(top, FaceImage::offset(2.0)), |_| name(9));
    assert!(
        matches!(raised, Err(SkinError::VertexSplits(at)) if at == upper),
        "{raised:?}"
    );
}
