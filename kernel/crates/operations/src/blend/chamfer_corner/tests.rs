//! Tests of the flat corner where a band runs through to the third face: the lid of a prism at the corner of a floor
//! and a leaning wall, with nothing near the triangle, with the lid ending or a wall standing on it before the contact
//! lines of the floor and the wall meet, and the same corners with the solid and the room around it trading places.

use std::sync::Arc;

use pm_analysis::DeepCheckError;
use pm_analysis::prelude::*;
use pm_geometry::{BlendSection, Law};
use pm_naming::Token;
use pm_numerics::{Vec2, cos, sin, tan};
use pm_topology::VertexRef;

use super::*;
use crate::blend::BlendOptions;
use crate::blend_tests::{blend_sections, edge_between};
use crate::boolean_tests::{block, column, extruded, name_all};
use crate::profile::ProfileLoop;
use crate::tests::segment;
use crate::{BoolOp, OperationsWorld};

/// The height of the lid.
const LID: f64 = 10.0;
/// The width of the chamfers.
const WIDTH: f64 = 3.0;
/// How far the wall leans over the floor from upright, in radians: 20 degrees.
const LEAN: f64 = std::f64::consts::PI / 9.0;
/// The foot of the wall, seen from above.
const FOOT: Vec2 = Vec2::new(20.0, 10.0);
/// The right end of a lid that ends far beyond the corner.
const WIDE: f64 = 40.0;
/// The largest error of a volume compared with a closed form, in mm³.
const VOLUME_ERROR: f64 = 1e-6;

/// The solid whose corner is chamfered.
#[derive(Clone, Copy, Debug)]
struct Shape {
    /// Where the lid ends on the right.
    end: f64,
    /// Whether a wall stands there on a lid that is [`WIDE`], instead of the lid ending.
    wall: bool,
    /// Whether it is the room this shape takes from a larger block, so that every edge has the other convexity.
    inverse: bool,
}

/// The direction of the wall from its foot, seen from above.
fn up_the_wall() -> Vec2 {
    Vec2::new(-sin(LEAN), cos(LEAN))
}

/// The solid of `shape` and its three edges at the corner: the one between floor and wall, and those of the lid at the
/// floor and at the wall. Seen from above the prism is the floor from (0, 0) to y = 10 with a post on its right end,
/// whose left side is the wall and whose top lies at y = 30.
fn corner_of(world: &mut World, shape: Shape) -> (BodyId, [EdgeId; 3]) {
    let right = if shape.wall { WIDE } else { shape.end };
    let top = FOOT + up_the_wall() * (20.0 / cos(LEAN));
    let bottom = if shape.inverse { -1.0 } else { 0.0 };
    let at = |p: Vec2, z: f64| Vec3::new(p.x, p.y, z);
    let outline = [
        Vec2::new(0.0, 0.0),
        Vec2::new(right, 0.0),
        Vec2::new(right, 30.0),
        top,
        FOOT,
        Vec2::new(0.0, 10.0),
    ]
    .map(|p| at(p, bottom));
    let n = outline.len();
    let loops = [ProfileLoop {
        segments: (0..n)
            .map(|i| segment(outline[i], outline[(i + 1) % n], i as u32 + 1))
            .collect(),
        corners: outline.to_vec(),
    }];
    let mut body = extruded(world, 1, bottom, &loops, LID - bottom);
    if shape.wall {
        let (low, high) = (Vec3::new(shape.end, 0.0, LID), Vec3::new(right, 30.0, LID + 5.0));
        let wall = block(world, 2, low, high);
        let done = world
            .boolean(body, &[wall], BoolOp::Unite)
            .expect("the wall on the lid");
        world.merge_faces_along(&done.edges);
    }
    if shape.inverse {
        let around = block(world, 3, Vec3::new(-5.0, -5.0, 0.0), Vec3::new(50.0, 35.0, 20.0));
        world
            .boolean(around, &[body], BoolOp::Subtract)
            .expect("the room of the prism");
        body = around;
    }
    name_all(world);
    let lid = at(FOOT, LID);
    let edges = [at(FOOT, 0.0), Vec3::new(0.0, 10.0, LID), at(top, LID)];
    (body, edges.map(|other| edge_between(world, body, lid, other)))
}

/// The three edges chamfered on `shape` with the corner `style`: the world, the body and the faces of the blend.
fn chamfered(shape: Shape, style: Option<CornerStyle>) -> Result<(World, BodyId, Vec<FaceId>), BlendError> {
    let mut world = World::new();
    let (body, edges) = corner_of(&mut world, shape);
    let section = Arc::new(BlendSection::Chamfer(Law::Constant(WIDTH), Law::Constant(WIDTH)));
    let options = BlendOptions {
        corner: style,
        ..BlendOptions::default()
    };
    let result = blend_sections(&mut world, body, &[(edges.to_vec(), section)], options)?;
    Ok((world, body, result.faces))
}

/// The volume of `body`.
fn volume_of(world: &World, body: BodyId) -> f64 {
    world.body(body).mass_properties(1e-9).expect("converges").volume
}

/// The volume of `body`, which passes the full check.
fn valid_volume(world: &mut World, body: BodyId) -> f64 {
    name_all(world);
    assert_eq!(world.deep_check(Some(body)), vec![], "the full check of the body");
    volume_of(world, body)
}

/// The corners of the solid between the mitres and the triangle, in closed form: the meeting of the contact lines on
/// the lid, their ends at the band between floor and wall, and the meetings of the contact lines on the floor and the
/// wall. The angle between the normals of floor and wall is 90° + the lean, so that the band meets both at
/// w · tan(45° + lean / 2) from the foot; the other two edges are right-angled.
fn pyramid_in_closed_form() -> [Vec3; 5] {
    let along = up_the_wall();
    let reach = WIDTH * tan(std::f64::consts::FRAC_PI_4 + LEAN / 2.0);
    let (on_floor, on_wall) = (FOOT - Vec2::new(reach, 0.0), FOOT + along * reach);
    let across = |p: Vec2, d: Vec2, q: Vec2, e: Vec2| p + d * ((q - p).cross(e) / d.cross(e));
    let floor_line = (Vec2::new(0.0, FOOT.y - WIDTH), Vec2::new(1.0, 0.0));
    let wall_line = (FOOT + Vec2::new(along.y, -along.x) * WIDTH, along);
    let band = on_wall - on_floor;
    let apex = across(floor_line.0, floor_line.1, wall_line.0, wall_line.1);
    let ends = [floor_line, wall_line].map(|(p, d)| across(on_floor, band, p, d));
    let at = |p: Vec2, z: f64| Vec3::new(p.x, p.y, z);
    [
        at(apex, LID),
        at(ends[0], LID),
        at(ends[1], LID),
        at(on_floor, LID - WIDTH),
        at(on_wall, LID - WIDTH),
    ]
}

/// The volume of the pyramid with the apex `apex` over the plane quadrilateral `base`.
fn pyramid_volume(apex: Vec3, base: [Vec3; 4]) -> f64 {
    let tetrahedron = |a: Vec3, b: Vec3, c: Vec3| ((a - apex).cross(b - apex).dot(c - apex) / 6.0).abs();
    tetrahedron(base[0], base[1], base[2]) + tetrahedron(base[0], base[2], base[3])
}

/// What the triangle takes away or adds with the lid ending, or a wall standing on it, at x = `end`: the whole pyramid
/// without its tip beyond that plane.
fn taken(end: f64) -> f64 {
    let [apex, e0, e1, f0, f1] = pyramid_in_closed_form();
    let base = [e0, e1, f1, f0];
    let whole = pyramid_volume(apex, base);
    if apex.x <= end {
        return whole;
    }
    whole
        - pyramid_volume(
            apex,
            base.map(|p| apex + (p - apex) * ((apex.x - end) / (apex.x - p.x))),
        )
}

/// Asserts that the flat corner on `shape` differs from the mitres by what the closed form says, with `faces` more
/// faces, and that every contact line on the lid is recorded as one.
fn assert_corner(shape: Shape, faces: usize) {
    let (mut mitred, body, _) = chamfered(shape, Some(CornerStyle::Mitre)).expect("the mitres");
    let (mitre, before) = (valid_volume(&mut mitred, body), mitred.body(body).faces().count());
    let (mut world, body, blend) = chamfered(shape, None).unwrap_or_else(|e| panic!("{shape:?}: {e:?}"));
    let volume = valid_volume(&mut world, body);
    let sign = if shape.inverse { 1.0 } else { -1.0 };
    let expected = mitre + sign * taken(shape.end);
    assert!(
        (volume - expected).abs() < VOLUME_ERROR,
        "{shape:?}: {volume} against {expected}"
    );
    assert_eq!(world.body(body).faces().count(), before + faces, "{shape:?}");
    let of_kind = |corner: bool| {
        let world = &world;
        blend
            .iter()
            .filter(move |&&f| matches!(world.face(f).blend(), Some(BlendKind::Corner)) == corner)
            .copied()
            .collect::<Vec<_>>()
    };
    let ([triangle], [_, _, _]) = (&of_kind(true)[..], &of_kind(false)[..]) else {
        panic!("{shape:?}: one triangle and three bands: {blend:?}");
    };
    // The triangle is an end of every band; both supports of each are across lanes that record their side.
    for band in of_kind(false) {
        let sides: Vec<BlendSide> = world.face(band).lanes().filter_map(|l| l.blend_side()).collect();
        assert!(
            sides.contains(&BlendSide::Left) && sides.contains(&BlendSide::Right),
            "{shape:?}"
        );
        let on_triangle = world
            .face(band)
            .lanes()
            .find(|l| l.partner().is_some_and(|p| p.face().id() == *triangle));
        assert_eq!(on_triangle.expect("the triangle beside the band").blend_side(), None);
    }
}

#[test]
fn the_solid_of_the_corner_gives_what_rerouting_its_loops_gives() {
    // Nothing stands near the corner: the special case closes it, and the general case gives the same solid.
    for inverse in [false, true] {
        let shape = Shape {
            end: WIDE,
            wall: false,
            inverse,
        };
        let mut sharp = World::new();
        let (body, edges) = corner_of(&mut sharp, shape);
        let vertices = |e: EdgeId| sharp.edge(e).vertices().map(|v| v.id()).collect::<Vec<_>>();
        let vertex = vertices(edges[0])
            .into_iter()
            .find(|v| vertices(edges[1]).contains(v))
            .expect("the edges meet");
        let corner: VertexRef<'_> = sharp.vertex(vertex);
        let mut faces: Vec<FaceId> = corner.faces().map(|f| f.id()).collect();
        faces.sort_unstable();
        faces.dedup();
        let corner = ChamferCorner {
            vertex,
            point: corner.point(),
            faces: faces.try_into().expect("three faces"),
        };
        let (mitred, same, bands) = chamfered(shape, Some(CornerStyle::Mitre)).expect("the mitres");
        assert_eq!(same, body, "both worlds are built the same way");
        // What the rounds made of the faces at the corner, by their names.
        let pieces = corner.faces.map(|f| {
            let of_face = mitred.body(body).faces().filter(|g| g.name() == sharp.face(f).name());
            (f, of_face.map(|g| g.id()).collect())
        });
        let pieces = [BTreeMap::from(pieces)];
        let plan = Plan::of(&mitred, body, &corner, &pieces, &bands).expect("a corner of three plane bands");
        let pyramid = plan
            .pyramid
            .clone()
            .expect("the band between floor and wall runs through to the lid");
        assert!(pyramid.stands_alone(&mitred, body, &plan.ring));
        let name = Name::numbered(None, Token::Corner, 1);
        let mut general = mitred.clone();
        let closed = pyramid
            .close(&mut general, body, &plan.plane, &name)
            .expect("the solid of the corner");
        assert_eq!(closed.faces.len(), 1, "the triangle");
        let mut special = mitred.clone();
        plan.build(&mut special, name);
        let counts = |world: &World| {
            let body = world.body(body);
            (body.faces().count(), body.edges().count(), body.vertices().count())
        };
        assert_eq!(counts(&special), counts(&general));
        let (one, other) = (valid_volume(&mut special, body), valid_volume(&mut general, body));
        assert!((one - other).abs() < VOLUME_ERROR, "{one} against {other}");
        // The same lanes record the same sides of the bands.
        let sides = |world: &World| {
            let lanes = world.body(body).faces().flat_map(|f| f.lanes().collect::<Vec<_>>());
            let mut sides: Vec<(Name, String)> = lanes
                .filter_map(|l| Some((l.partner()?.face().name().clone(), format!("{:?}", l.blend_side()?))))
                .collect();
            sides.sort();
            sides
        };
        assert_eq!(sides(&special), sides(&general));
    }
}

#[test]
fn a_flat_corner_whose_tip_leaves_the_lid_ends_at_the_face_beyond_it() {
    // The contact lines on the lid meet at x = 20 + 3 / cos 20° + 3 · tan 20° = 24.28. A lid that ends before that, or
    // a wall that stands on it before that, cuts the corner off there, on a solid and on the room it leaves in a block.
    // The lid falls into two faces where it ends, and into two beside the wall.
    let apex = pyramid_in_closed_form()[0];
    assert!((apex.x - (FOOT.x + WIDTH / cos(LEAN) + WIDTH * tan(LEAN))).abs() < 1e-12);
    for inverse in [false, true] {
        for wall in [false, true] {
            for (end, faces) in [(25.0, 1), (24.2, 2), (24.0, 2), (23.5, 2)] {
                assert_corner(Shape { end, wall, inverse }, faces);
            }
        }
    }
}

#[test]
fn a_flat_corner_changes_steadily_where_its_tip_comes_to_the_edge_of_the_lid() {
    // From well inside the lid across its edge to well beyond it, also where the tip lies on the edge within the
    // tolerance: the solid of the closed form. Within a thousandth of a mm of the edge it can have edges below the
    // minimum size, which the check of a feature tells the user, or be refused; it is never another solid.
    let apex = pyramid_in_closed_form()[0].x;
    for offset in [1e-2, 1e-3, 1e-4, 1e-5, 1e-6, 0.0, -1e-6, -1e-5, -1e-4, -1e-3, -1e-2] {
        let shape = Shape {
            end: apex + offset,
            wall: false,
            inverse: false,
        };
        let (mut mitred, body, _) = chamfered(shape, Some(CornerStyle::Mitre)).expect("the mitres");
        let expected = valid_volume(&mut mitred, body) - taken(shape.end);
        match chamfered(shape, None) {
            Ok((mut world, body, _)) => {
                name_all(&mut world);
                let found = world.deep_check(Some(body));
                let too_short = |e: &DeepCheckError| matches!(e, DeepCheckError::EdgeTooShort { .. });
                assert!(
                    found.is_empty() || (offset.abs() < 1e-3 && found.iter().all(too_short)),
                    "{offset}: {found:?}"
                );
                let volume = volume_of(&world, body);
                assert!(
                    (volume - expected).abs() < 1e-3,
                    "{offset}: {volume} against {expected}"
                );
            }
            Err(BlendError::Unsupported(BlendUnsupported::Vertex(_))) => {
                assert!(
                    offset.abs() < 1e-3,
                    "{offset}: refused though the edge is clear of the tip"
                );
            }
            Err(error) => panic!("{offset}: {error:?}"),
        }
    }
}

#[test]
fn a_hole_in_the_tip_of_a_flat_corner_stays_a_hole() {
    // A hole of radius 0.5 through the lid at (21.5, 8.5), inside what the triangle takes away: the corner cut before
    // the hole is drilled is the same solid.
    let shape = Shape {
        end: WIDE,
        wall: false,
        inverse: false,
    };
    let drill = |world: &mut World, body: BodyId| {
        let tool = column(world, 9, 21.5, 8.5, 0.5, -1.0, LID + 2.0);
        world.boolean(body, &[tool], BoolOp::Subtract).expect("the hole");
    };
    let (mut after, body, _) = chamfered(shape, None).expect("the corner");
    drill(&mut after, body);
    let expected = valid_volume(&mut after, body);
    let mut world = World::new();
    let (body, edges) = corner_of(&mut world, shape);
    drill(&mut world, body);
    name_all(&mut world);
    let section = Arc::new(BlendSection::Chamfer(Law::Constant(WIDTH), Law::Constant(WIDTH)));
    blend_sections(&mut world, body, &[(edges.to_vec(), section)], BlendOptions::default()).expect("the corner");
    let volume = valid_volume(&mut world, body);
    assert!((volume - expected).abs() < VOLUME_ERROR, "{volume} against {expected}");
}
