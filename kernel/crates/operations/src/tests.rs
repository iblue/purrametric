//! Tests of the planar sheet and the extrusion: counts, orientation, names, smooth side edges and failures, and the
//! whole way from a profile to a checked, tessellated solid.

use std::collections::BTreeMap;
use std::f64::consts::{PI, TAU};

use pm_analysis::{MeshQuality, Tessellation};
use pm_errors::{Bug, BugKind};
use pm_geometry::{Circle, Curve, CurveEval, Frame, Line, Plane};
use pm_naming::{Name, Token};
use pm_numerics::Vec3;
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, CheckScope, Closedness, Direction, Facing, World};
use pm_trace::Module;

use crate::prelude::*;
use crate::{ProfileError, ProfileLoop, ProfileSegment, SweepCell, SweepEnd, SweepError};

pub(crate) fn entity(n: u32) -> Name {
    Name::numbered(Some(Name::numbered(None, Token::Sketch, 1)), Token::Line, n)
}

pub(crate) fn ground() -> Plane {
    Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"))
}

/// The segment of a line from `a` to `b`, run along it.
pub(crate) fn segment(a: Vec3, b: Vec3, n: u32) -> ProfileSegment {
    let d = b - a;
    ProfileSegment {
        curve: Curve::Line(Line::new(a, d * (1.0 / d.length()))),
        t0: 0.0,
        t1: d.length(),
        direction: Direction::Along,
        name: entity(n),
    }
}

/// A rectangle of `w` by `h` at the origin, counterclockwise seen from +z.
pub(crate) fn rectangle(w: f64, h: f64) -> ProfileLoop {
    let corners = vec![
        Vec3::ZERO,
        Vec3::new(w, 0.0, 0.0),
        Vec3::new(w, h, 0.0),
        Vec3::new(0.0, h, 0.0),
    ];
    let segments = (0..4)
        .map(|i| segment(corners[i], corners[(i + 1) % 4], i as u32 + 1))
        .collect();
    ProfileLoop { segments, corners }
}

/// A circle of radius `r` around `c` in the ground plane as a ring, run in `direction`.
pub(crate) fn circle(c: Vec3, r: f64, direction: Direction) -> ProfileLoop {
    let frame = Frame::new(c, Vec3::Z, Vec3::X).expect("not parallel");
    ProfileLoop {
        segments: vec![ProfileSegment {
            curve: Curve::Circle(Circle::new(frame, r)),
            t0: 0.0,
            t1: TAU,
            direction,
            name: entity(10),
        }],
        corners: vec![],
    }
}

/// A slot: two lines joined by two half circles, tangent at all four corners.
pub(crate) fn slot() -> ProfileLoop {
    let (a, b, c, d) = (
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(4.0, 0.0, 0.0),
        Vec3::new(4.0, 2.0, 0.0),
        Vec3::new(0.0, 2.0, 0.0),
    );
    let arc = |center: Vec3, t0: f64, n: u32| ProfileSegment {
        curve: Curve::Circle(Circle::new(
            Frame::new(center, Vec3::Z, Vec3::X).expect("not parallel"),
            1.0,
        )),
        t0,
        t1: t0 + PI,
        direction: Direction::Along,
        name: entity(n),
    };
    ProfileLoop {
        segments: vec![
            segment(a, b, 1),
            arc(Vec3::new(4.0, 1.0, 0.0), -PI / 2.0, 2),
            segment(c, d, 3),
            arc(Vec3::new(0.0, 1.0, 0.0), PI / 2.0, 4),
        ],
        corners: vec![a, b, c, d],
    }
}

pub(crate) fn name(token: Token, n: u32) -> Name {
    Name::numbered(None, token, n)
}

/// Names the faces after their cell, a side face after the edge of the profile, as the feature does, and leaves edges
/// and vertices implicit.
pub(crate) fn faces_only(world: &World, cell: SweepCell) -> Option<Name> {
    let feature = name(Token::Extrude, 1);
    match cell {
        SweepCell::Side(e, _) => {
            let source = world.edge(e).name().cloned().expect("the edges of a profile are named");
            Some(Name::created(feature, Token::Side, vec![source]))
        }
        SweepCell::Cap(_, SweepEnd::Start) => Some(Name::created(feature, Token::Start, vec![])),
        SweepCell::Cap(_, SweepEnd::End) => Some(Name::created(feature, Token::End, vec![])),
        _ => None,
    }
}

/// Tessellates the world and asserts that the mesh of every face of `body` meets the quality and that together they
/// enclose `volume` within a percent: a face turned the wrong way would subtract its share twice. Single triangles are
/// not checked for their orientation: at the apex of a cone the refinement leaves slivers smaller than the chord, some
/// of whose chords turn over where the surface bends round the apex.
pub(crate) fn assert_mesh_encloses(world: &World, body: BodyId, volume: f64) {
    let tessellation = Tessellation::new(world, MeshQuality::new(0.002, 0.1));
    let mut enclosed = 0.0;
    for face in world.body(body).faces() {
        let mesh = tessellation.face(face.id()).expect("a mesh per face");
        assert!(!mesh.triangles.is_empty(), "{:?} has triangles", face.name());
        assert!(mesh.complete, "{:?} meets the quality", face.name());
        for t in mesh.triangles.chunks(3) {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| mesh.points[i as usize]);
            enclosed += a.dot(b.cross(c)) / 6.0;
        }
    }
    assert!(
        (enclosed - volume).abs() < 0.01 * volume,
        "the mesh encloses {enclosed}, the solid {volume}"
    );
}

pub(crate) fn sheet(world: &mut World, loops: &[ProfileLoop]) -> BodyId {
    world
        .planar_sheet(ground(), loops, name(Token::Region, 1), name(Token::Body, 1))
        .expect("a valid profile")
}

#[test]
fn a_rectangle_with_a_hole_becomes_a_sheet() {
    let mut world = World::new();
    let hole = circle(Vec3::new(2.0, 1.0, 0.0), 0.5, Direction::Against);
    let body = sheet(&mut world, &[rectangle(4.0, 2.0), hole]);
    let b = world.body(body);
    assert_eq!(b.kind(), BodyKind::Sheet);
    let face = b.faces().next().expect("one face");
    assert_eq!(face.loops().count(), 2);
    assert_eq!(face.facing(), Facing::Outward);
    assert_eq!(world.edges().live(), 5);
    assert_eq!(world.vertices().live(), 4);
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    assert_eq!(b.outer_shell().expect("a shell").closedness(), Closedness::Open);
    for lane in face.lanes() {
        assert!(lane.edge().name().is_some(), "named by the segment");
        let start = face.point(lane.pcurve().eval_at(lane.range().0));
        assert!(start.dist(lane.start_point()) < 1e-12);
    }
}

trait EvalAt {
    fn eval_at(&self, t: f64) -> pm_numerics::Vec2;
}

impl EvalAt for pm_geometry::PCurve {
    fn eval_at(&self, t: f64) -> pm_numerics::Vec2 {
        pm_geometry::PCurveEval::eval(self, t)
    }
}

#[test]
fn a_gap_at_a_corner_fails_before_anything_is_created() {
    let mut world = World::new();
    let mut profile = rectangle(4.0, 2.0);
    profile.corners[2] = Vec3::new(4.0, 2.0 + 1e-4, 0.0);
    let result = world.planar_sheet(ground(), &[profile], name(Token::Region, 1), name(Token::Body, 1));
    assert_eq!(result, Err(ProfileError::GapAtCorner { r#loop: 0, corner: 2 }));
    assert_eq!(world.bodies().live(), 0);
    assert_eq!(world.edges().live(), 0);
}

#[test]
fn an_extruded_rectangle_is_a_closed_box() {
    let mut world = World::new();
    let profile = sheet(&mut world, &[rectangle(4.0, 2.0)]);
    let solid = world
        .extrude(profile, Vec3::new(0.0, 0.0, 3.0), name(Token::Body, 2), faces_only)
        .expect("a box");
    world.remove_body(profile);
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    let b = world.body(solid);
    assert_eq!(b.kind(), BodyKind::Solid);
    assert_eq!(b.faces().count(), 6);
    assert_eq!(world.edges().live(), 12);
    assert_eq!(world.vertices().live(), 8);
    let shell = b.outer_shell().expect("a shell");
    assert_eq!(shell.closedness(), Closedness::Closed);
    assert_eq!(shell.genus(), Ok(0));
    assert!(
        world.edges().iter().all(|(_, e)| !e.is_smooth()),
        "the corners of a rectangle are sharp"
    );
    // Every face normal points away from the centre of the box.
    let center = Vec3::new(2.0, 1.0, 1.5);
    for face in b.faces() {
        let lane = face.lanes().next().expect("a lane");
        let (t0, t1) = lane.range();
        let uv = lane.pcurve().eval_at((t0 + t1) / 2.0);
        let p = face.point(uv);
        assert!(face.normal(uv).dot(p - center) > 0.0, "{:?} points inward", face.name());
    }
}

#[test]
fn downwards_the_caps_swap_and_the_box_is_still_closed_outwards() {
    let mut world = World::new();
    let profile = sheet(&mut world, &[rectangle(4.0, 2.0)]);
    let solid = world
        .extrude(profile, Vec3::new(0.5, 0.0, -3.0), name(Token::Body, 2), faces_only)
        .expect("a box");
    assert_eq!(world.body(solid).faces().count(), 6);
    let center = Vec3::new(2.25, 1.0, -1.5);
    for face in world.body(solid).faces() {
        let lane = face.lanes().next().expect("a lane");
        let (t0, t1) = lane.range();
        let uv = lane.pcurve().eval_at((t0 + t1) / 2.0);
        assert!(face.normal(uv).dot(face.point(uv) - center) > 0.0);
    }
    world.remove_body(profile);
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    let masses = pm_analysis::prelude::AnalysisBodyRef::mass_properties(world.body(solid), 1e-9).expect("converges");
    assert!((masses.volume - 24.0).abs() <= 1e-9, "a sheared box keeps its volume");
    assert!(masses.centroid.dist(center) <= 1e-9);
}

#[test]
fn a_slot_has_smooth_side_edges() {
    let mut world = World::new();
    let profile = sheet(&mut world, &[slot()]);
    let solid = world
        .extrude(profile, Vec3::new(0.0, 0.0, 1.0), name(Token::Body, 2), faces_only)
        .expect("a slot");
    world.remove_body(profile);
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    let rails: Vec<bool> = world
        .edges()
        .iter()
        .filter(|(_, e)| matches!(e.curve(), Curve::Line(l) if l.direction() == Vec3::Z))
        .map(|(_, e)| e.is_smooth())
        .collect();
    assert_eq!(rails, vec![true; 4]);
    assert_eq!(world.body(solid).faces().count(), 6);
}

#[test]
fn the_callback_names_every_cell_once() {
    let mut world = World::new();
    let profile = sheet(&mut world, &[rectangle(4.0, 2.0)]);
    let mut asked: BTreeMap<SweepCell, usize> = BTreeMap::new();
    world
        .extrude(profile, Vec3::new(0.0, 0.0, 3.0), name(Token::Body, 2), |w, cell| {
            *asked.entry(cell).or_default() += 1;
            faces_only(w, cell)
        })
        .expect("a box");
    assert!(asked.values().all(|&n| n == 1));
    let count = |f: fn(&SweepCell) -> bool| asked.keys().filter(|c| f(c)).count();
    assert_eq!(count(|c| matches!(c, SweepCell::Side(..))), 4);
    assert_eq!(count(|c| matches!(c, SweepCell::Cap(..))), 2);
    assert_eq!(count(|c| matches!(c, SweepCell::Rail(..))), 4);
    assert_eq!(count(|c| matches!(c, SweepCell::EdgeCopy(..))), 8);
    assert_eq!(count(|c| matches!(c, SweepCell::VertexCopy(..))), 8);
}

#[test]
fn failures_of_the_sweep() {
    let mut world = World::new();
    let profile = sheet(&mut world, &[rectangle(4.0, 2.0)]);
    let flat = world.extrude(profile, Vec3::new(1.0, 0.0, 1e-5), name(Token::Body, 2), faces_only);
    assert_eq!(flat, Err(SweepError::TooShort(1e-5)));
    assert_eq!(world.bodies().live(), 1, "a failure leaves nothing behind");
}

#[test]
fn a_face_the_sweep_leaves_unnamed_is_a_bug_before_anything_is_created() {
    let mut world = World::new();
    let profile = sheet(&mut world, &[rectangle(4.0, 2.0)]);
    let before = world.clone();
    let payload = Bug::guard(|| {
        let _ = world.extrude(
            profile,
            Vec3::new(0.0, 0.0, 1.0),
            name(Token::Body, 2),
            |w, cell| match cell {
                SweepCell::Side(..) => None,
                other => faces_only(w, other),
            },
        );
    })
    .expect_err("a bug");
    assert_eq!(
        (payload.kind, payload.module),
        (BugKind::Unnamed, Some(Module::Operations))
    );
    assert!(payload.detail.contains("Side"), "{}", payload.detail);
    assert_eq!(world.bodies().live(), before.bodies().live(), "nothing is created");
}

#[test]
#[should_panic(expected = "is a sheet of one face on a plane")]
fn a_profile_that_is_no_planar_sheet_is_a_bug() {
    let mut world = World::new();
    let profile = sheet(&mut world, &[rectangle(4.0, 2.0)]);
    let solid = world
        .extrude(profile, Vec3::new(0.0, 0.0, 1.0), name(Token::Body, 2), faces_only)
        .expect("a box");
    let _ = world.extrude(solid, Vec3::new(0.0, 0.0, 1.0), name(Token::Body, 3), faces_only);
}

#[test]
fn a_circle_becomes_a_cylinder_with_two_rings() {
    let mut world = World::new();
    let profile = sheet(&mut world, &[circle(Vec3::ZERO, 2.0, Direction::Along)]);
    let solid = world
        .extrude(profile, Vec3::new(0.0, 0.0, 5.0), name(Token::Body, 2), faces_only)
        .expect("a cylinder");
    world.remove_body(profile);
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    let b = world.body(solid);
    assert_eq!(b.faces().count(), 3);
    assert_eq!(world.vertices().live(), 0);
    let mantle = b
        .faces()
        .find(|f| matches!(f.surface(), pm_geometry::Surface::Cylinder(_)))
        .expect("a cylinder mantle");
    let windings: Vec<(i32, i32)> = mantle.loops().map(|l| l.winding()).collect();
    assert_eq!(windings.iter().map(|w| w.0.abs()).sum::<i32>(), 2);
    let uv = mantle.lanes().next().expect("a ring").pcurve().eval_at(1.0);
    let p = mantle.point(uv);
    assert!(mantle.normal(uv).dot(Vec3::new(p.x, p.y, 0.0)) > 0.0);
    assert_eq!(b.outer_shell().expect("a shell").genus(), Ok(0));
    let edge = mantle.lanes().next().expect("a ring").edge();
    let p0 = edge.curve().eval(0.0);
    assert!(p0.dist(Vec3::new(2.0, 0.0, 0.0)).min(p0.dist(Vec3::new(2.0, 0.0, 5.0))) < 1e-12);
}

/// Names every edge and vertex from the names of the faces around it, as the feature layer does at the end of a
/// feature.
pub(crate) fn name_edges_and_vertices(world: &mut World) {
    let edges: Vec<pm_topology::EdgeId> = world.edges().iter().map(|(e, _)| e).collect();
    for e in edges {
        let faces: Vec<Name> = world.edge(e).lanes().map(|l| l.face().name().clone()).collect();
        world.edge_mut(e).set_name(Name::edge(faces));
    }
    let vertices: Vec<pm_topology::VertexId> = world.vertices().iter().map(|(v, _)| v).collect();
    for v in vertices {
        let around: Vec<Name> = world
            .vertex(v)
            .edges()
            .flat_map(|e| e.lanes().map(|l| l.face().name().clone()).collect::<Vec<_>>())
            .collect();
        world.vertex_mut(v).set_name(Name::vertex(around));
    }
}

#[test]
fn a_rectangle_with_a_circle_from_profile_to_mesh() {
    use pm_analysis::prelude::*;
    use pm_analysis::{MeshQuality, Tessellation};

    let mut world = World::new();
    let hole = circle(Vec3::new(2.0, 1.0, 0.0), 0.5, Direction::Against);
    let profile = sheet(&mut world, &[rectangle(4.0, 2.0), hole]);
    let solid = world
        .extrude(profile, Vec3::new(0.0, 0.0, 3.0), name(Token::Body, 2), faces_only)
        .expect("a plate with a hole");
    world.remove_body(profile);
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    name_edges_and_vertices(&mut world);
    assert_eq!(world.check_topology(CheckScope::Feature), vec![]);
    assert_eq!(world.deep_check(None), vec![]);

    let body = world.body(solid);
    assert_eq!(body.faces().count(), 7, "two caps, four sides and the wall of the hole");
    let shell = body.outer_shell().expect("one shell");
    assert_eq!(shell.closedness(), Closedness::Closed);
    assert_eq!(shell.genus(), Ok(1), "the hole goes through");

    let quality = MeshQuality::new(0.005, 0.2);
    let tessellation = Tessellation::new(&world, quality);
    assert_eq!(tessellation.len(), 7);
    let mut volume = 0.0;
    for face in world.body(solid).faces() {
        let mesh = tessellation.face(face.id()).expect("a mesh per face");
        assert_eq!(mesh.face, face.id());
        assert!(!mesh.triangles.is_empty());
        for t in mesh.triangles.chunks(3) {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| mesh.points[i as usize]);
            let n = (b - a).cross(c - a);
            let normal = mesh.normals[t[0] as usize] + mesh.normals[t[1] as usize] + mesh.normals[t[2] as usize];
            assert!(
                n.dot(normal) >= 0.0,
                "triangles counterclockwise from outside on {:?}",
                face.name()
            );
            // The divergence theorem over the closed mesh gives the volume of the solid.
            volume += a.dot(b.cross(c)) / 6.0;
        }
        // The normals point out of the material: into the hole on its wall, away from the plate elsewhere.
        let centre = Vec3::new(2.0, 1.0, 1.5);
        for (p, n) in mesh.points.iter().zip(&mesh.normals) {
            let from_axis = Vec3::new(p.x - 2.0, p.y - 1.0, 0.0);
            if from_axis.length() < 0.5 + 1e-9 && n.z == 0.0 {
                assert!(n.dot(from_axis) < 0.0, "the wall of the hole faces the hole");
            } else {
                let outside = (p.x - centre.x) * n.x / 2.0 + (p.y - centre.y) * n.y + (p.z - centre.z) * n.z / 1.5;
                assert!(outside > 0.0, "{:?} has a normal into the material", face.name());
            }
        }
        assert_eq!(mesh.edges.len(), face.lanes().count());
    }
    let exact = 4.0 * 2.0 * 3.0 - PI * 0.25 * 3.0;
    assert!(
        (volume - exact).abs() < 0.01 * exact,
        "the mesh encloses the solid: {volume} against {exact}"
    );
    // The mass properties are exact where the mesh is only close.
    let target = 1e-9 * exact;
    let masses = world.body(solid).mass_properties(target).expect("converges");
    assert!((masses.volume - exact).abs() <= target, "volume {}", masses.volume);
    assert!(masses.centroid.dist(Vec3::new(2.0, 1.0, 1.5)) <= 1e-8);
    let area = world.body(solid).area(1e-9).expect("converges");
    let exact_area = 2.0 * (8.0 - PI * 0.25) + 3.0 * (2.0 * (4.0 + 2.0) + TAU * 0.5);
    assert!((area - exact_area).abs() <= 1e-9, "area {area} against {exact_area}");
    let again = Tessellation::new(&world, quality);
    for face in world.body(solid).faces() {
        assert_eq!(again.face(face.id()), tessellation.face(face.id()), "deterministic");
    }
}

/// The tip of a corner between two lines from the origin at the angles `alpha` and `alpha + opening`, cut off by the
/// circle of radius `radius` tangent to both: the corner, the side along the first line to the tangent point, the
/// near side of the circle (clockwise) to the tangent point on the second line, and back along it. The circle has the
/// radius `radius · (1 + grow)`, so that with `grow` ≠ 0 it crosses the lines or misses them by about as much as a
/// solved tangency does; the corners stay those of the exact tangency.
pub(crate) fn corner_tip(alpha: f64, opening: f64, radius: f64, grow: f64) -> ProfileLoop {
    use pm_geometry::representative_from;
    use pm_numerics::{atan2, cos, sin, tan};
    let along = |angle: f64| Vec3::new(cos(angle), sin(angle), 0.0);
    let (a, b) = (along(alpha), along(alpha + opening));
    let reach = radius / tan(opening / 2.0);
    let (t1, t2) = (a * reach, b * reach);
    let centre = (a + b).normalized().expect("an opening below π") * (radius / sin(opening / 2.0));
    let angle_of = |p: Vec3| atan2(p.y - centre.y, p.x - centre.x);
    let start = angle_of(t2);
    let end = representative_from(angle_of(t1), start, TAU);
    let frame = Frame::new(centre, Vec3::Z, Vec3::X).expect("not parallel");
    let arc = ProfileSegment {
        curve: Curve::Circle(Circle::new(frame, radius * (1.0 + grow))),
        t0: start,
        t1: end,
        direction: Direction::Against,
        name: entity(10),
    };
    ProfileLoop {
        segments: vec![segment(Vec3::ZERO, t1, 1), arc, segment(t2, Vec3::ZERO, 2)],
        corners: vec![Vec3::ZERO, t1, t2],
    }
}

/// A sweep over corners cut off by a tangent circle, the cusps of every region that a circle touching two lines
/// leaves: every opening, rotations that put a quadrant point of the circle a hair inside or outside the range of
/// the arc at a tangent point (where the sampling breaks the circle), and circles that cross or miss the lines by
/// the target of the sketch solver. Each profile is extruded, checked, tessellated and its volume measured.
#[test]
fn corners_cut_off_by_a_tangent_circle_extrude_tessellate_and_have_their_volume() {
    use pm_analysis::prelude::*;
    use pm_analysis::{MeshQuality, Tessellation};
    use pm_numerics::tan;

    let (radius, height) = (5.0, 3.0);
    let hairs = [0.0, 1e-11, -1e-11, 1e-9, -1e-9];
    let mut cases = 0;
    for opening in [PI / 6.0, PI / 3.0, PI / 2.0, 2.0 * PI / 3.0] {
        // The tangent point on the first line lies at the angle alpha − π/2 seen from the centre: a quadrant point for
        // alpha = k · π/2.
        let quarters = (0..4).map(|k| k as f64 * PI / 2.0);
        let turns = (0..12).map(|k| k as f64 * PI / 6.0 + 0.1);
        for alpha in quarters.chain(turns) {
            for hair in hairs {
                for grow in [0.0, 1e-9, -1e-9] {
                    let mut world = World::new();
                    let profile = sheet(&mut world, &[corner_tip(alpha + hair, opening, radius, grow)]);
                    let solid = world
                        .extrude(profile, Vec3::new(0.0, 0.0, height), name(Token::Body, 2), faces_only)
                        .expect("a solid");
                    world.remove_body(profile);
                    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
                    let _ = Tessellation::new(&world, MeshQuality::new(0.01, 0.2));
                    let exact = height * radius * radius * (1.0 / tan(opening / 2.0) - (PI - opening) / 2.0);
                    let volume = world
                        .body(solid)
                        .mass_properties(1e-9 * exact)
                        .expect("converges")
                        .volume;
                    assert!(
                        (volume - exact).abs() <= 1e-6 * exact,
                        "opening {opening}, alpha {alpha} + {hair}, grow {grow}: {volume} against {exact}"
                    );
                    cases += 1;
                }
            }
        }
    }
    assert_eq!(cases, 4 * 16 * 5 * 3);
}
