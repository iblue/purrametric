//! Tests of the writing of STEP: every kind of surface and curve the writer handles in a body written and read back
//! by the reader of this crate, with the same counts, volume, area and centroid, and for the exact kinds the same
//! surfaces; the special topology (rings, closed edges on closed B-splines, faces without loops, poles, holes,
//! cavities, two bodies, a mirrored body), the header and the failures.

use std::collections::BTreeMap;
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{
    BlendSection, ChainPiece, Circle, Coincidence, ConicArc, Curve, CurveChain, Ellipse, FIT_BETWEEN_PLACES, Frame,
    KnotVector, Law, Line, NurbsCurve, NurbsSurface, Plane, Surface, SurfaceEval,
};
use pm_naming::{Name, Token};
use pm_numerics::{
    LINEAR_RESOLUTION, MAX_LOCAL_TOL, MEASURE_ACCURACY, Transform, Vec3, atan2, exceeds_local_tolerance, sin_cos, sqrt,
};
use pm_operations::prelude::*;
use pm_operations::{
    BlendCell, BlendChainSpec, BlendOptions, BoundaryEdge, BoundaryFace, BoundarySolid, BoundarySpec, FaceImage,
    GuideInfluence, LoftCell, LoftEnds, ProfileLoop, ProfileSegment, SectionCourses, SkinCell, SweepCell, SweepEnd,
    SweepPath,
};
use pm_topology::{BlendKind, BodyId, Direction, EdgeId, Facing, World};

use crate::step_write::flag;
use crate::{ExchangeBody, ImportCell, StepHeader, StepWriteError, WrittenStep, read_step, write_step};

/// The header of the files of the tests.
const HEADER: StepHeader<'static> = StepHeader {
    file_name: "test.step",
    time_stamp: "2026-11-14T12:00:00",
    product: "test",
};

/// A name for every object, numbered by its kind and index.
pub(crate) fn named(token: Token, n: usize) -> Name {
    Name::numbered(None, token, u32::try_from(n).expect("few objects") + 1)
}

/// The name of an object read from a file.
pub(crate) fn import_name(cell: ImportCell) -> Option<Name> {
    Some(match cell {
        ImportCell::Body(i) => named(Token::Body, i),
        ImportCell::Face(i) => named(Token::Face, i),
        ImportCell::Edge(i) => named(Token::Line, i),
        ImportCell::Vertex(i) => named(Token::Point, i),
    })
}

/// The ground plane z = 0.
pub(crate) fn ground() -> Plane {
    Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"))
}

/// The segment of a line from `a` to `b`.
pub(crate) fn segment(a: Vec3, b: Vec3, n: usize) -> ProfileSegment {
    let d = b - a;
    ProfileSegment {
        curve: Curve::Line(Line::new(a, d * (1.0 / d.length()))),
        t0: 0.0,
        t1: d.length(),
        direction: Direction::Along,
        name: named(Token::Line, n),
    }
}

/// The closed polygon through `corners` in the ground plane, counterclockwise seen from +z.
pub(crate) fn polygon(corners: &[Vec3]) -> ProfileLoop {
    let n = corners.len();
    ProfileLoop {
        segments: (0..n).map(|i| segment(corners[i], corners[(i + 1) % n], i)).collect(),
        corners: corners.to_vec(),
    }
}

/// A ring of one segment over the whole range of a curve closed over it.
fn ring(curve: Curve, t0: f64, t1: f64, direction: Direction) -> ProfileLoop {
    ProfileLoop {
        segments: vec![ProfileSegment {
            curve,
            t0,
            t1,
            direction,
            name: named(Token::Circle, 0),
        }],
        corners: Vec::new(),
    }
}

/// A circle about `c` in the ground plane as a ring.
pub(crate) fn circle(c: Vec3, r: f64, direction: Direction) -> ProfileLoop {
    let frame = Frame::new(c, Vec3::Z, Vec3::X).expect("not parallel");
    ring(Curve::Circle(Circle::new(frame, r)), 0.0, TAU, direction)
}

/// A sheet of the loops in the ground plane.
pub(crate) fn sheet(world: &mut World, loops: &[ProfileLoop]) -> BodyId {
    world
        .planar_sheet(ground(), loops, named(Token::Region, 0), named(Token::Body, 0))
        .expect("a valid profile")
}

/// Names the faces of a sweep, an extrusion or a revolution by their cell, each side face by its count; edges and
/// vertices implicit.
pub(crate) fn by_cell() -> impl FnMut(&World, SweepCell) -> Option<Name> {
    let mut sides = 0;
    move |_, cell| match cell {
        SweepCell::Side(..) => {
            sides += 1;
            Some(named(Token::Side, sides))
        }
        SweepCell::Cap(_, SweepEnd::Start) => Some(named(Token::Start, 0)),
        SweepCell::Cap(_, SweepEnd::End) => Some(named(Token::End, 0)),
        _ => None,
    }
}

/// The solid `profile` swept along `vector`, the profile removed.
pub(crate) fn extruded(loops: &[ProfileLoop], vector: Vec3) -> (World, BodyId) {
    let mut world = World::new();
    let profile = sheet(&mut world, loops);
    let solid = world
        .extrude(profile, vector, named(Token::Body, 1), by_cell())
        .expect("an extrusion");
    world.remove_body(profile);
    (world, solid)
}

/// The solid `profile` turned about the y axis by `angle`, the profile removed.
pub(crate) fn revolved(loops: &[ProfileLoop], angle: f64) -> (World, BodyId) {
    let mut world = World::new();
    let profile = sheet(&mut world, loops);
    let solid = world
        .revolve(
            profile,
            &Line::new(Vec3::ZERO, Vec3::Y),
            angle,
            named(Token::Body, 1),
            by_cell(),
        )
        .expect("a solid of revolution");
    world.remove_body(profile);
    (world, solid)
}

/// The half disc of radius `r` about the origin on the side x ≥ 0, its diameter on the y axis.
pub(crate) fn half_disc(r: f64) -> ProfileLoop {
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let (bottom, top) = (Vec3::new(0.0, -r, 0.0), Vec3::new(0.0, r, 0.0));
    ProfileLoop {
        segments: vec![
            ProfileSegment {
                curve: Curve::Circle(Circle::new(frame, r)),
                t0: -FRAC_PI_2,
                t1: FRAC_PI_2,
                direction: Direction::Along,
                name: named(Token::Arc, 0),
            },
            segment(top, bottom, 1),
        ],
        corners: vec![bottom, top],
    }
}

/// The half annulus between the radii `inner` and `outer` on the side x ≥ 0: turned fully about the y axis, a sphere
/// around a spherical cavity.
pub(crate) fn half_annulus(inner: f64, outer: f64) -> ProfileLoop {
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let at = |y: f64| Vec3::new(0.0, y, 0.0);
    let arc = |r: f64, direction: Direction, n: usize| ProfileSegment {
        curve: Curve::Circle(Circle::new(frame, r)),
        t0: -FRAC_PI_2,
        t1: FRAC_PI_2,
        direction,
        name: named(Token::Arc, n),
    };
    ProfileLoop {
        segments: vec![
            arc(outer, Direction::Along, 0),
            segment(at(outer), at(inner), 1),
            arc(inner, Direction::Against, 2),
            segment(at(-inner), at(-outer), 3),
        ],
        corners: vec![at(-outer), at(outer), at(inner), at(-inner)],
    }
}

/// Four profiles beside the y axis with a rational curve or an arc of an ellipse, by what they are: a vase, whose side
/// is a conic flatter than a parabola between a foot and a brim; a nut, a full conic from the axis to the axis; a
/// thorn on a foot, whose conic runs into the axis along it; and a bowl, an arc of an ellipse from its vertex on the
/// axis on to a point beside it.
pub(crate) fn rational_profiles() -> [(&'static str, ProfileLoop); 4] {
    let at = |x: f64, y: f64| Vec3::new(x, y, 0.0);
    let conic = |start: Vec3, apex: Vec3, end: Vec3, rho: f64| {
        let curve = NurbsCurve::conic(start, apex, end, ConicArc::weight_of(rho)).expect("regular");
        ProfileSegment {
            curve: Curve::Nurbs(Arc::new(curve)),
            t0: 0.0,
            t1: 1.0,
            direction: Direction::Along,
            name: named(Token::Conic, 0),
        }
    };
    let vase = [at(0.0, 0.0), at(6.0, 0.0), at(4.0, 9.0), at(0.0, 9.0)];
    let nut = [at(0.0, 0.0), at(0.0, 8.0)];
    let thorn = [at(0.0, -1.0), at(5.0, -1.0), at(5.0, 0.0), at(0.0, 8.0)];
    let (half_axes, end) = ((3.0, 2.0), 2.0);
    let ellipse = Ellipse::new(
        Frame::new(Vec3::ZERO, Vec3::Z, -Vec3::Y).expect("not parallel"),
        half_axes.0,
        half_axes.1,
    );
    let (sin, cos) = sin_cos(end);
    let bowl = [
        at(0.0, -half_axes.0),
        at(half_axes.1 * sin, -half_axes.0 * cos),
        at(0.0, -half_axes.0 * cos),
    ];
    [
        (
            "a vase",
            ProfileLoop {
                segments: vec![
                    segment(vase[0], vase[1], 1),
                    conic(vase[1], at(9.0, 5.0), vase[2], 0.3),
                    segment(vase[2], vase[3], 2),
                    segment(vase[3], vase[0], 3),
                ],
                corners: vase.to_vec(),
            },
        ),
        (
            "a nut",
            ProfileLoop {
                segments: vec![conic(nut[0], at(7.0, 3.0), nut[1], 0.7), segment(nut[1], nut[0], 1)],
                corners: nut.to_vec(),
            },
        ),
        (
            "a thorn",
            ProfileLoop {
                segments: vec![
                    segment(thorn[0], thorn[1], 1),
                    segment(thorn[1], thorn[2], 2),
                    conic(thorn[2], Vec3::ZERO, thorn[3], 0.4),
                    segment(thorn[3], thorn[0], 3),
                ],
                corners: thorn.to_vec(),
            },
        ),
        (
            "a bowl",
            ProfileLoop {
                segments: vec![
                    ProfileSegment {
                        curve: Curve::Ellipse(ellipse),
                        t0: 0.0,
                        t1: end,
                        direction: Direction::Along,
                        name: named(Token::Ellipse, 0),
                    },
                    segment(bowl[1], bowl[2], 1),
                    segment(bowl[2], bowl[0], 2),
                ],
                corners: bowl.to_vec(),
            },
        ),
    ]
}

/// A clamped cubic NURBS curve through `points` with uniform inner knots.
fn cubic(points: Vec<Vec3>) -> Curve {
    let n = points.len();
    let mut knots = vec![0.0; 4];
    knots.extend((1..n - 3).map(|i| i as f64));
    knots.extend([(n - 3) as f64; 4]);
    let knots = Arc::new(KnotVector::new(3, knots, false).expect("clamped knots"));
    Curve::Nurbs(Arc::new(NurbsCurve::new(knots, points, Vec::new()).expect("regular")))
}

/// What a body measures: volume, area and centroid.
fn measured(world: &World, body: BodyId) -> (f64, f64, Vec3) {
    let m = world.body(body).measure().expect("converges");
    let mass = m.mass.expect("a solid");
    (mass.volume, m.area, mass.centroid)
}

/// Writes the bodies, reads the file back and asserts the same solids: per body as many faces and edges, the vertices
/// and one more per ring, the volume, the area and the centroid within what the file and the measurement leave open
/// (the measurement to [`MEASURE_ACCURACY`] of the size of the body, the file by its uncertainty over the area), and
/// on every face written exactly a surface that is the same set of points. Returns the file and what was read.
fn round_trip(world: &World, bodies: &[BodyId]) -> (WrittenStep, World, Vec<BodyId>) {
    let names: Vec<String> = (0..bodies.len()).map(|i| format!("Body {}", i + 1)).collect();
    let solids: Vec<ExchangeBody<'_>> = bodies
        .iter()
        .zip(&names)
        .map(|(&body, name)| ExchangeBody { body, name })
        .collect();
    let written = write_step(world, &solids, &HEADER).expect("the solids are written");
    let mut read = World::new();
    let back = read_step(written.text.as_bytes(), &mut read, import_name).expect("the file reads back");
    assert_eq!(back.len(), bodies.len());
    assert_eq!(read.deep_check(None), vec![]);
    for (&a, &b) in bodies.iter().zip(&back) {
        let (original, again) = (world.body(a), read.body(b));
        let rings = original.edges().filter(|e| e.is_ring()).count();
        // A face the writer cut in two comes back as two faces, with the new edge and its vertex.
        let cuts = written
            .cut_faces
            .iter()
            .filter(|&&f| original.faces().any(|g| g.id() == f))
            .count();
        assert_eq!(again.faces().count(), original.faces().count() + cuts, "faces");
        assert_eq!(again.edges().count(), original.edges().count() + cuts, "edges");
        assert_eq!(
            again.vertices().count(),
            original.vertices().count() + rings + cuts,
            "vertices"
        );
        assert_eq!(again.shells().count(), original.shells().count(), "shells");
        let ((v0, a0, c0), (v1, a1, c1)) = (measured(world, a), measured(&read, b));
        let size = original.bounding_box(&Transform::IDENTITY).diagonal();
        let gap = written.uncertainty;
        let volume_slack = a0 * gap + 2.0 * MEASURE_ACCURACY * size * size * size;
        assert!(
            (v1 - v0).abs() <= volume_slack,
            "volume {v1} against {v0}, slack {volume_slack}"
        );
        let area_slack = 2.0 * MEASURE_ACCURACY * size * size + a0 * gap / size;
        assert!(
            (a1 - a0).abs() <= area_slack,
            "area {a1} against {a0}, slack {area_slack}"
        );
        let centroid_slack = gap + 2.0 * MEASURE_ACCURACY * size;
        assert!(c1.dist(c0) <= centroid_slack, "centroid {c1:?} against {c0:?}");
        // The faces come back in the order of the file, so that each pairs with its own where none was cut.
        for (f, g) in original
            .faces()
            .zip(again.faces())
            .take(if cuts == 0 { usize::MAX } else { 0 })
        {
            let exact = matches!(
                f.surface(),
                Surface::Plane(_) | Surface::Cylinder(_) | Surface::Cone(_) | Surface::Sphere(_) | Surface::Torus(_)
            );
            if exact {
                assert_eq!(
                    f.surface().coincidence(g.surface(), LINEAR_RESOLUTION, || size),
                    Coincidence::Same,
                    "{:?} read back as {:?}",
                    f.surface(),
                    g.surface()
                );
            }
        }
    }
    (written, read, back)
}

#[test]
fn a_box_with_a_hole_is_written_exactly_with_its_rings() {
    let rectangle = polygon(&[
        Vec3::ZERO,
        Vec3::new(4.0, 0.0, 0.0),
        Vec3::new(4.0, 3.0, 0.0),
        Vec3::new(0.0, 3.0, 0.0),
    ]);
    let hole = circle(Vec3::new(2.0, 1.5, 0.0), 1.0, Direction::Against);
    let (world, solid) = extruded(&[rectangle, hole], Vec3::new(0.0, 0.0, 2.0));
    let (written, _, _) = round_trip(&world, &[solid]);
    assert_eq!(
        (written.exact_faces, written.fitted_faces, written.fitted_edges),
        (7, 0, 0)
    );
    assert_eq!(written.deviation, 0.0);
    assert_eq!(
        written.uncertainty, LINEAR_RESOLUTION,
        "nothing fitted, no tolerance beyond the resolution"
    );
    for entity in [
        "CYLINDRICAL_SURFACE",
        "CIRCLE",
        "LINE",
        "PLANE",
        "MANIFOLD_SOLID_BREP('Body 1'",
    ] {
        assert!(written.text.contains(entity), "{entity}");
    }
}

/// The points of the vertex loops of a file.
fn vertex_loop_points(text: &str) -> Vec<Vec3> {
    let file = crate::Part21::parse(text.as_bytes()).expect("well formed");
    let referred = |p: &crate::Parameter| p.as_reference().and_then(|r| file.get(r)).expect("a reference");
    file.instances()
        .filter(|(_, i)| i.simple_name() == Some("VERTEX_LOOP"))
        .map(|(_, l)| {
            let vertex = referred(&l.first_part().1[1]);
            let point = referred(&vertex.first_part().1[1]);
            let c: Vec<f64> = point.first_part().1[1]
                .as_list()
                .expect("coordinates")
                .iter()
                .map(|x| x.as_number().expect("a number"))
                .collect();
            Vec3::new(c[0], c[1], c[2])
        })
        .collect()
}

#[test]
fn a_sphere_a_torus_and_a_cone_with_their_poles_are_written_exactly() {
    // A whole sphere and a whole torus: one face without a loop each, vertex loops in the file: at the two poles of the
    // sphere on the axis, at one point of the ring torus, which has none.
    for (profile, poles) in [
        (half_disc(2.0), 2),
        (circle(Vec3::new(3.0, 0.0, 0.0), 1.0, Direction::Along), 0),
    ] {
        let (world, solid) = revolved(std::slice::from_ref(&profile), TAU);
        assert_eq!(world.body(solid).edges().count(), 0);
        let (written, _, _) = round_trip(&world, &[solid]);
        let points = vertex_loop_points(&written.text);
        assert_eq!(points.len(), poles.max(1));
        if poles > 0 {
            for p in points {
                assert!((p.x.abs() + p.z.abs()) < 1e-12, "a pole on the axis, got {p:?}");
            }
        }
        // Part of a turn: caps, the seam-less periodic faces bounded by circles and the poles on edges.
        let (world, solid) = revolved(&[profile], 2.0);
        round_trip(&world, &[solid]);
    }
    // A cone from its apex on the axis, whole and in part.
    let triangle = polygon(&[Vec3::ZERO, Vec3::new(2.0, 0.0, 0.0), Vec3::new(0.0, 3.0, 0.0)]);
    for angle in [TAU, 1.0] {
        let (world, solid) = revolved(std::slice::from_ref(&triangle), angle);
        let (written, _, _) = round_trip(&world, &[solid]);
        assert!(written.text.contains("CONICAL_SURFACE"));
    }
}

#[test]
fn rational_curves_and_ellipses_revolved_are_written_as_b_spline_surfaces() {
    for (what, profile) in rational_profiles() {
        for angle in [TAU, 2.0] {
            let (world, solid) = revolved(std::slice::from_ref(&profile), angle);
            let (written, _, _) = round_trip(&world, &[solid]);
            assert!(written.text.contains("B_SPLINE_SURFACE"), "{what}, {angle}");
            assert_eq!(
                written.text.contains("RATIONAL_B_SPLINE_SURFACE"),
                world
                    .body(solid)
                    .faces()
                    .any(|f| matches!(f.surface(), Surface::Nurbs(s) if s.is_rational())),
                "{what}, {angle}"
            );
        }
    }
}

#[test]
fn an_apple_and_a_lemon_are_degenerate_tori_with_their_sheet() {
    // A circle through the axis, its centre at x = ±0.5 · r: the outer sheet beyond the axis is an apple, the arc on
    // the near side a lemon. Half discs of the circle on one side of the axis.
    let frame = |x: f64| Frame::new(Vec3::new(x, 0.0, 0.0), Vec3::Z, Vec3::X).expect("not parallel");
    for x in [0.5, -0.5] {
        // The arc of the circle about (x, 0) of radius 1 on the side x ≥ 0, from the axis round to the axis.
        let half = sqrt(1.0 - x * x);
        let (bottom, top) = (Vec3::new(0.0, -half, 0.0), Vec3::new(0.0, half, 0.0));
        let angle = |p: Vec3| atan2(p.y, p.x - x);
        let arc = ProfileSegment {
            curve: Curve::Circle(Circle::new(frame(x), 1.0)),
            t0: angle(bottom),
            t1: angle(top),
            direction: Direction::Along,
            name: named(Token::Arc, 0),
        };
        let profile = ProfileLoop {
            segments: vec![arc, segment(top, bottom, 1)],
            corners: vec![bottom, top],
        };
        let (world, solid) = revolved(&[profile], TAU);
        let torus = world
            .body(solid)
            .faces()
            .find_map(|f| match f.surface() {
                Surface::Torus(t) => Some(*t),
                _ => None,
            })
            .expect("a torus");
        assert!(torus.is_spindle());
        let (written, _, _) = round_trip(&world, &[solid]);
        // Its vertex loops at its two poles on the axis, not at a regular point of its sheet.
        let points = vertex_loop_points(&written.text);
        assert_eq!(points.len(), 2, "{x}");
        for p in points {
            assert!(
                (p.x.abs() + p.z.abs()) < 1e-12 && (p.y.abs() - half).abs() < 1e-12,
                "a pole, got {p:?}"
            );
        }
        let select_outer = if x > 0.0 { ",.T.);" } else { ",.F.);" };
        assert!(
            written
                .text
                .lines()
                .any(|l| l.contains("DEGENERATE_TOROIDAL_SURFACE") && l.ends_with(select_outer)),
            "{x}"
        );
    }
}

#[test]
fn a_cavity_is_written_as_a_void_and_read_back_as_one() {
    // A sphere around a spherical cavity, and a tube around a torus.
    let (world, solid) = revolved(&[half_annulus(2.0, 3.0)], TAU);
    assert_eq!(world.body(solid).shells().count(), 2);
    let (written, read, back) = round_trip(&world, &[solid]);
    assert!(written.text.contains("BREP_WITH_VOIDS('Body 1'"));
    assert!(written.text.contains("ORIENTED_CLOSED_SHELL('',*,"));
    let (volume, _, _) = measured(&read, back[0]);
    assert!((volume - 4.0 / 3.0 * PI * 19.0).abs() < 1e-6, "{volume}");
    let rectangle = polygon(&[
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(4.0, 0.0, 0.0),
        Vec3::new(4.0, 3.0, 0.0),
        Vec3::new(1.0, 3.0, 0.0),
    ]);
    let hole = circle(Vec3::new(2.5, 1.5, 0.0), 0.5, Direction::Against);
    let (world, solid) = revolved(&[rectangle, hole], TAU);
    round_trip(&world, &[solid]);
}

#[test]
fn two_bodies_are_two_solids_of_one_product_with_their_names() {
    let square = polygon(&[
        Vec3::ZERO,
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(1.0, 1.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
    ]);
    let mut world = World::new();
    let profile = sheet(&mut world, std::slice::from_ref(&square));
    let a = world
        .extrude(profile, Vec3::new(0.0, 0.0, 1.0), named(Token::Body, 1), by_cell())
        .expect("a cube");
    let b = world
        .extrude(profile, Vec3::new(0.0, 0.0, -2.0), named(Token::Body, 2), by_cell())
        .expect("a block below");
    world.remove_body(profile);
    let (written, read, back) = round_trip(&world, &[a, b]);
    assert!(written.text.contains("MANIFOLD_SOLID_BREP('Body 1'"));
    assert!(written.text.contains("MANIFOLD_SOLID_BREP('Body 2'"));
    assert_eq!(written.text.matches("PRODUCT('test','test'").count(), 1);
    assert!((measured(&read, back[1]).0 - 2.0).abs() < 1e-9);
}

#[test]
fn a_mirrored_body_keeps_its_orientation() {
    // The frames of the cylinder, the cone and the sphere of a mirrored body are left-handed: their normals are the
    // outward normals of STEP turned around.
    let profile = polygon(&[
        Vec3::ZERO,
        Vec3::new(2.0, 0.0, 0.0),
        Vec3::new(2.0, 1.0, 0.0),
        Vec3::new(1.0, 2.0, 0.0),
        Vec3::new(0.0, 2.0, 0.0),
    ]);
    let (mut world, solid) = revolved(
        &[profile, circle(Vec3::new(1.0, 0.9, 0.0), 0.3, Direction::Against)],
        2.5,
    );
    world
        .transform_body(
            solid,
            &Transform::from_reflection(Vec3::new(0.3, 0.0, 0.0), Vec3::new(1.0, 0.2, 0.1)),
        )
        .expect("a rigid motion has an image of every body");
    let mirrored = world.body(solid).faces().any(|f| match f.surface() {
        Surface::Cylinder(c) => c.frame().is_mirrored(),
        Surface::Cone(c) => c.frame().is_mirrored(),
        Surface::Torus(t) => t.frame().is_mirrored(),
        _ => false,
    });
    assert!(mirrored, "the reflection mirrors the frames");
    round_trip(&world, &[solid]);
}

#[test]
fn an_extruded_spline_is_a_b_spline_exactly_and_its_fit_is_the_same_solid() {
    // A line and a cubic bulging back to its start; extruded, the side of the cubic is the extrusion of a NURBS curve,
    // written as the B-spline surface it is.
    let (a, b) = (Vec3::ZERO, Vec3::new(4.0, 0.0, 0.0));
    let bulge = cubic(vec![b, Vec3::new(4.0, 3.0, 0.0), Vec3::new(0.0, 3.0, 0.0), a]);
    let profile = ProfileLoop {
        segments: vec![
            segment(a, b, 0),
            ProfileSegment {
                curve: bulge,
                t0: 0.0,
                t1: 1.0,
                direction: Direction::Along,
                name: named(Token::InterpolatingSpline, 0),
            },
        ],
        corners: vec![a, b],
    };
    let (world, solid) = extruded(&[profile], Vec3::new(0.0, 0.0, 2.0));
    assert!(
        world
            .body(solid)
            .faces()
            .any(|f| matches!(f.surface(), Surface::Extrusion(_)))
    );
    let (written, read, back) = round_trip(&world, &[solid]);
    assert_eq!(
        (written.exact_faces, written.fitted_faces, written.fitted_edges),
        (4, 0, 0)
    );
    assert!(written.text.contains("B_SPLINE_SURFACE_WITH_KNOTS"));
    assert!(written.text.contains("B_SPLINE_CURVE_WITH_KNOTS"));
    // The special case against the general one: the fit of the same extrusion encloses the same volume.
    let face = world
        .body(solid)
        .faces()
        .find(|f| matches!(f.surface(), Surface::Extrusion(_)))
        .expect("the side of the spline");
    let region = crate::step_write::fit_region(
        face.surface(),
        pm_oriented_geometry::prelude::OrientedFaceRef::uv_layout(face).range,
    );
    let (fitted, deviation) = face
        .surface()
        .fitted(region, pm_numerics::FIT_ACCURACY)
        .expect("a smooth surface");
    assert!(deviation <= pm_numerics::FIT_ACCURACY);
    let Surface::Nurbs(exact) = read
        .body(back[0])
        .faces()
        .map(|f| f.surface().clone())
        .find(|s| matches!(s, Surface::Nurbs(_)))
        .expect("read back as a B-spline")
    else {
        unreachable!("found as a NURBS surface");
    };
    for (u, v) in [(0.1, 0.5), (0.5, 1.0), (0.93, 1.9)] {
        let p = face.surface().eval(u, v);
        assert!(exact.eval(u, v).dist(p) < 1e-12, "exact at ({u}, {v})");
        assert!(
            fitted.eval(u, v).dist(p) <= pm_geometry::FIT_TRUE_ACCURACY,
            "fitted at ({u}, {v})"
        );
    }
}

#[test]
fn a_closed_clamped_spline_is_a_closed_edge_with_one_vertex_and_its_seam_a_lane_twice() {
    // A teardrop: a clamped cubic from the origin round to it, one segment with one corner. Its copies at both ends are
    // closed edges on a B-spline that ends where it starts, which the import takes over the whole range of the curve.
    let drop = cubic(vec![
        Vec3::ZERO,
        Vec3::new(3.0, -2.0, 0.0),
        Vec3::new(5.0, 0.0, 0.0),
        Vec3::new(3.0, 2.0, 0.0),
        Vec3::ZERO,
    ]);
    let profile = ProfileLoop {
        segments: vec![ProfileSegment {
            curve: drop,
            t0: 0.0,
            t1: 2.0,
            direction: Direction::Along,
            name: named(Token::InterpolatingSpline, 0),
        }],
        corners: vec![Vec3::ZERO],
    };
    let (world, solid) = extruded(&[profile], Vec3::new(0.0, 0.0, 1.5));
    let closed = world
        .body(solid)
        .edges()
        .filter(|e| e.start().map(|v| v.id()) == e.end().map(|v| v.id()) && matches!(e.curve(), Curve::Nurbs(_)));
    assert_eq!(closed.count(), 2, "the profile and its copy, each with one vertex");
    let body = [ExchangeBody {
        body: solid,
        name: "drop",
    }];
    let written = write_step(&world, &body, &HEADER).expect("written");
    assert_eq!(written.fitted_faces, 0);
    // Written as the standard has them: each closed edge one EDGE_CURVE from its vertex to it on a closed B-spline.
    let file = crate::Part21::parse(written.text.as_bytes()).expect("well formed");
    let closed_splines = file
        .instances()
        .filter(|(_, i)| i.simple_name() == Some("EDGE_CURVE"))
        .filter(|(_, i)| {
            let p = i.first_part().1;
            let curve = p[3].as_reference().and_then(|c| file.get(c)).expect("the curve");
            p[1] == p[2]
                && curve.simple_name() == Some("B_SPLINE_CURVE_WITH_KNOTS")
                && curve.first_part().1[4] == flag(true)
        })
        .count();
    assert_eq!(closed_splines, 2);
    // The side face runs through its side edge twice, along it and back, a seam: the import does not build such a
    // face yet (it has one curve in the parameter plane per edge and face), a finding against the reader, not the
    // file.
    let mut read = World::new();
    let error = read_step(written.text.as_bytes(), &mut read, import_name).expect_err("the import refuses seams");
    assert!(
        matches!(error, crate::StepError::Import(pm_operations::ImportError::Seam(_))),
        "{error:?}"
    );
}

#[test]
fn an_extruded_ellipse_is_fitted_within_the_accuracy() {
    let frame = Frame::new(Vec3::new(1.0, 2.0, 0.0), Vec3::Z, Vec3::new(1.0, 1.0, 0.0)).expect("not parallel");
    let ellipse = ring(
        Curve::Ellipse(Ellipse::new(frame, 3.0, 1.5)),
        0.0,
        TAU,
        Direction::Along,
    );
    let (world, solid) = extruded(&[ellipse], Vec3::new(0.0, 0.0, 2.0));
    let (written, _, _) = round_trip(&world, &[solid]);
    assert_eq!(
        (written.exact_faces, written.fitted_faces, written.fitted_edges),
        (2, 1, 0)
    );
    assert!(written.deviation * FIT_BETWEEN_PLACES <= LINEAR_RESOLUTION);
    assert!(written.uncertainty < 2.0 * LINEAR_RESOLUTION);
    assert!(written.text.contains("ELLIPSE"));
}

#[test]
fn the_offset_of_a_revolved_spline_is_fitted_within_the_linear_resolution() {
    // A spindle about the y axis with a side of six cubic spans, half a turn of it, every face moved inwards by 2: the
    // curvature of the offset of its side jumps at every knot of the side, in both directions.
    let side = [
        (23.0, 0.0),
        (23.5, 10.0),
        (24.7, 32.0),
        (33.2, 65.0),
        (41.4, 101.0),
        (42.4, 138.0),
        (41.3, 171.0),
        (32.4, 188.0),
        (29.0, 195.0),
    ];
    let (bottom, top) = (Vec3::ZERO, Vec3::new(0.0, 195.0, 0.0));
    let side: Vec<Vec3> = side.iter().map(|&(x, y)| Vec3::new(x, y, 0.0)).collect();
    let (first, last) = (side[0], side[side.len() - 1]);
    let profile = ProfileLoop {
        segments: vec![
            segment(bottom, first, 0),
            ProfileSegment {
                t0: 0.0,
                t1: (side.len() - 3) as f64,
                curve: cubic(side),
                direction: Direction::Along,
                name: named(Token::Line, 1),
            },
            segment(last, top, 2),
            segment(top, bottom, 3),
        ],
        corners: vec![bottom, first, last, top],
    };
    let (mut world, solid) = revolved(&[profile], PI);
    let inner = world
        .offset_solid(
            solid,
            |_| FaceImage::offset(-2.0),
            |cell| match cell {
                SkinCell::Body => named(Token::Body, 2),
                SkinCell::Face(_, name) => name.clone(),
                SkinCell::Step(..) => named(Token::Face, 9),
            },
        )
        .expect("the solid is wider than twice the distance");
    assert!(
        world
            .body(inner[0])
            .faces()
            .any(|f| matches!(f.surface(), Surface::Offset(_)))
    );
    let (written, _, _) = round_trip(&world, &inner);
    assert_eq!(written.fitted_faces, 1);
    assert!(
        written.deviation > pm_numerics::FIT_ACCURACY,
        "no finer than it has to be"
    );
    assert!(written.deviation * FIT_BETWEEN_PLACES <= LINEAR_RESOLUTION);
    assert!(
        written.uncertainty <= 2.0 * LINEAR_RESOLUTION,
        "{}",
        written.uncertainty
    );
}

#[test]
fn a_twisted_sweep_is_fitted_within_the_accuracy() {
    let square = polygon(&[
        Vec3::new(-0.5, -0.5, 0.0),
        Vec3::new(0.5, -0.5, 0.0),
        Vec3::new(0.5, 0.5, 0.0),
        Vec3::new(-0.5, 0.5, 0.0),
    ]);
    let path = SweepPath::planar(
        CurveChain::new(
            vec![ChainPiece::new(
                Curve::Line(Line::new(Vec3::ZERO, Vec3::Z)),
                0.0,
                3.0,
                false,
            )],
            false,
        ),
        Vec3::Y,
        FRAC_PI_2 / 3.0,
    )
    .expect("a path of curves with their spines");
    let mut world = World::new();
    let profile = sheet(&mut world, &[square]);
    let solid = world
        .sweep(profile, &path, named(Token::Body, 1), by_cell())
        .expect("a twisted prism");
    world.remove_body(profile);
    assert_eq!(
        world
            .body(solid)
            .faces()
            .filter(|f| matches!(f.surface(), Surface::Sweep(_)))
            .count(),
        4
    );
    let (written, _, _) = round_trip(&world, &[solid]);
    assert_eq!(written.fitted_faces, 4);
    assert!(written.fitted_edges > 0, "the side edges are curves on the sweep");
}

#[test]
fn a_ring_twisted_onto_its_neighbour_is_written_as_the_two_pieces_of_its_face_and_one_without_a_twist_as_it_is() {
    // A square swept around a whole circle: with a quarter turn of twist each side comes back as its neighbour, so the
    // sides are one face that runs through its edge at the start twice, a quarter of its period shifted, which no
    // surface closes across: it is written as two faces, the halves of the side on each side of its middle line, that
    // share the edge and a new one along that line. Without a twist each side closes on itself and is written as it
    // is.
    let (radius, half) = (5.0, 0.5);
    let square = polygon(&[
        Vec3::new(radius - half, -half, 0.0),
        Vec3::new(radius + half, -half, 0.0),
        Vec3::new(radius + half, half, 0.0),
        Vec3::new(radius - half, half, 0.0),
    ]);
    let around = Frame::new(Vec3::ZERO, Vec3::Y, Vec3::X).expect("not parallel");
    for (twist, sides) in [(FRAC_PI_2 / (TAU * radius), 1), (0.0, 4)] {
        let path = SweepPath::planar(
            CurveChain::new(
                vec![ChainPiece::new(
                    Curve::Circle(Circle::new(around, radius)),
                    0.0,
                    TAU,
                    false,
                )],
                true,
            ),
            Vec3::Y,
            twist,
        )
        .expect("a path of curves with their spines");
        let mut world = World::new();
        let profile = sheet(&mut world, std::slice::from_ref(&square));
        let solid = world
            .sweep(profile, &path, named(Token::Body, 1), by_cell())
            .expect("a ring");
        world.remove_body(profile);
        assert_eq!(world.body(solid).faces().count(), sides);
        let (written, read, back) = round_trip(&world, &[solid]);
        let cut = usize::from(sides == 1);
        assert_eq!(written.cut_faces.len(), cut, "{sides} sides");
        assert_eq!(read.body(back[0]).faces().count(), sides + cut, "{sides} sides");
        // In the file, whatever was cut, every edge is a boundary of exactly two faces: no face meets itself along an
        // edge any more, which a reader would take for a closure of its surface.
        let file = crate::Part21::parse(written.text.as_bytes()).expect("well formed");
        let faces = file
            .instances()
            .filter(|(_, i)| i.simple_name() == Some("ADVANCED_FACE"))
            .count();
        assert_eq!(faces, sides + cut, "{sides} sides");
        let mut uses: BTreeMap<u64, usize> = BTreeMap::new();
        for (_, instance) in file
            .instances()
            .filter(|(_, i)| i.simple_name() == Some("ORIENTED_EDGE"))
        {
            let edge = instance.first_part().1[3].as_reference().expect("an edge");
            *uses.entry(edge).or_default() += 1;
        }
        assert!(uses.values().all(|&n| n == 2), "{sides} sides: {uses:?}");
        // Every face has a surface of its own, the two pieces each its half: a reader finds the edge both lie along at
        // the rim of the piece it bounds, not of the other.
        let surfaces: std::collections::BTreeSet<u64> = file
            .instances()
            .filter(|(_, i)| i.simple_name() == Some("ADVANCED_FACE"))
            .map(|(_, i)| i.first_part().1[2].as_reference().expect("a surface"))
            .collect();
        assert_eq!(surfaces.len(), sides + cut, "{sides} sides");
    }
}

#[test]
fn a_loft_is_fitted_within_the_accuracy() {
    // A square below, a smaller one turned by 30° above: every side is a ruled loft surface.
    let square = |world: &mut World, side: f64, z: f64, turn: f64| {
        let h = side / 2.0;
        let (s, c) = sin_cos(turn);
        let corners: Vec<Vec3> = [(-h, -h), (h, -h), (h, h), (-h, h)]
            .iter()
            .map(|&(x, y)| Vec3::new(c * x - s * y, s * x + c * y, z))
            .collect();
        let plane = Plane::new(Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel"));
        world
            .planar_sheet(
                plane,
                &[polygon(&corners)],
                named(Token::Region, 0),
                named(Token::Body, 0),
            )
            .expect("a square")
    };
    let mut world = World::new();
    let (below, above) = (
        square(&mut world, 4.0, 0.0, 0.0),
        square(&mut world, 2.0, 3.0, PI / 6.0),
    );
    let mut sides = 0;
    let solid = world
        .loft(
            &[below, above],
            LoftEnds::NONE,
            None,
            &[],
            &[],
            GuideInfluence::ToNextSharp,
            named(Token::Body, 2),
            |_, cell| match cell {
                LoftCell::Side(..) => {
                    sides += 1;
                    Some(named(Token::Side, sides))
                }
                LoftCell::Cap(_, SweepEnd::Start) => Some(named(Token::Start, 0)),
                LoftCell::Cap(_, SweepEnd::End) => Some(named(Token::End, 0)),
                _ => None,
            },
        )
        .expect("a loft");
    world.remove_body(below);
    world.remove_body(above);
    let lofts = world
        .body(solid)
        .faces()
        .filter(|f| matches!(f.surface(), Surface::Loft(_)))
        .count();
    assert_eq!(lofts, 4);
    let (written, _, _) = round_trip(&world, &[solid]);
    assert_eq!(written.fitted_faces, 4);
}

/// The unit cube with its top face on a bilinear NURBS patch over exactly that face, as a file would give it.
pub(crate) fn cube_with_a_nurbs_top() -> BoundarySpec {
    cube_with_a_nurbs_top_to(1.0)
}

/// [`cube_with_a_nurbs_top`] with a patch that ends at x = `end`, so that the face runs on over its extension from
/// there to x = 1.
fn cube_with_a_nurbs_top_to(end: f64) -> BoundarySpec {
    let corner = |i: usize| Vec3::new((i & 1) as f64, ((i >> 1) & 1) as f64, (i >> 2) as f64);
    let vertices: Vec<Vec3> = (0..8).map(corner).collect();
    let mut edges = Vec::new();
    let mut index = std::collections::BTreeMap::new();
    for a in 0..8usize {
        for bit in [1usize, 2, 4] {
            if a & bit == 0 {
                let d = vertices[a | bit] - vertices[a];
                index.insert((a, a | bit), edges.len());
                edges.push(BoundaryEdge {
                    curve: Curve::Line(Line::new(vertices[a], d)),
                    start: a,
                    end: a | bit,
                });
            }
        }
    }
    let lanes = |corners: [usize; 4]| -> Vec<(usize, Direction)> {
        (0..4)
            .map(|k| {
                let (a, b) = (corners[k], corners[(k + 1) % 4]);
                match index.get(&(a, b)) {
                    Some(&e) => (e, Direction::Along),
                    None => (index[&(b, a)], Direction::Against),
                }
            })
            .collect()
    };
    let plane = |origin: Vec3, normal: Vec3, x: Vec3| {
        Surface::Plane(Plane::new(Frame::new(origin, normal, x).expect("not parallel")))
    };
    let linear = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("valid"));
    let top = NurbsSurface::new(
        Arc::clone(&linear),
        linear,
        vec![
            vertices[4],
            vertices[6],
            Vec3::new(end, 0.0, 1.0),
            Vec3::new(end, 1.0, 1.0),
        ],
        Vec::new(),
    )
    .expect("a flat patch");
    let face = |surface: Surface, corners: [usize; 4]| BoundaryFace {
        surface,
        facing: Facing::Outward,
        loops: vec![lanes(corners)],
        points: Vec::new(),
    };
    let faces = vec![
        face(plane(Vec3::ZERO, -Vec3::Z, Vec3::X), [0, 2, 3, 1]),
        face(Surface::Nurbs(Arc::new(top)), [4, 5, 7, 6]),
        face(plane(Vec3::ZERO, -Vec3::Y, Vec3::X), [0, 1, 5, 4]),
        face(plane(Vec3::Y, Vec3::Y, Vec3::X), [2, 6, 7, 3]),
        face(plane(Vec3::ZERO, -Vec3::X, Vec3::Y), [0, 4, 6, 2]),
        face(plane(Vec3::X, Vec3::X, Vec3::Y), [1, 3, 7, 5]),
    ];
    BoundarySpec {
        sheets: Vec::new(),
        vertices,
        edges,
        solids: vec![BoundarySolid { shells: vec![faces] }],
    }
}

#[test]
fn a_nurbs_surface_within_its_knots_is_written_as_it_is() {
    let mut world = World::new();
    let solid = world
        .import_bodies(&cube_with_a_nurbs_top(), import_name)
        .expect("a cube")[0];
    let (written, read, back) = round_trip(&world, &[solid]);
    assert_eq!((written.exact_faces, written.fitted_faces), (6, 0));
    let surfaces = |w: &World, b: BodyId| -> Vec<Surface> { w.body(b).faces().map(|f| f.surface().clone()).collect() };
    let (before, after) = (surfaces(&world, solid), surfaces(&read, back[0]));
    // The same B-spline: the same degrees and counts, its knots, weights and points read back within the accuracy of
    // a measurement.
    use pm_geometry::test_support::{same_value, same_vector};
    let (Surface::Nurbs(before), Surface::Nurbs(after)) = (&before[1], &after[1]) else {
        panic!(
            "a B-spline written and read back: {:?} against {:?}",
            before[1], after[1]
        );
    };
    for (a, b) in [(before.u_knots(), after.u_knots()), (before.v_knots(), after.v_knots())] {
        assert_eq!(
            (a.degree(), a.is_periodic(), a.knots().len()),
            (b.degree(), b.is_periodic(), b.knots().len())
        );
        assert!(
            a.knots().iter().zip(b.knots()).all(|(x, y)| same_value(*x, *y)),
            "the knots {:?} against {:?}",
            a.knots(),
            b.knots()
        );
    }
    assert_eq!(before.points().len(), after.points().len(), "the control points");
    for (p, q) in before.points().iter().zip(after.points()) {
        assert!(same_vector(*p, *q), "the control point {p:?} against {q:?}");
    }
    assert_eq!(before.weights().len(), after.weights().len(), "the weights");
    for (w, v) in before.weights().iter().zip(after.weights()) {
        assert!(same_value(*w, *v), "the weight {w} against {v}");
    }
}

#[test]
fn a_nurbs_surface_that_ends_before_its_face_by_less_than_the_tolerance_of_an_edge_is_written_as_it_is() {
    // The patch of the top ends `short` before the edge at x = 1. Whether the edge may miss it by that is up to the
    // tolerance of the edge; without one the face lies on a stretch the B-spline of the file does not have.
    let short = 5.0 * LINEAR_RESOLUTION;
    let written_with = |tolerance: f64| {
        let mut world = World::new();
        let solid = world
            .import_bodies(&cube_with_a_nurbs_top_to(1.0 - short), import_name)
            .expect("a cube")[0];
        let edges: Vec<EdgeId> = world.body(solid).edges().map(|e| e.id()).collect();
        for edge in edges {
            world.edge_mut(edge).set_tol(tolerance);
        }
        let (written, read, back) = round_trip(&world, &[solid]);
        let top = read
            .body(back[0])
            .faces()
            .find_map(|f| match f.surface() {
                Surface::Nurbs(top) => Some(top.u_knots().degree()),
                _ => None,
            })
            .expect("the top is a B-spline");
        (written, top)
    };
    let (written, degree) = written_with(2.0 * short);
    assert_eq!((written.exact_faces, written.fitted_faces, degree), (6, 0, 1));
    // The file states the gap between the edge and the end of the patch.
    assert!(
        written.uncertainty >= short - LINEAR_RESOLUTION && written.uncertainty <= 2.0 * short,
        "{}",
        written.uncertainty
    );
    let (written, degree) = written_with(LINEAR_RESOLUTION);
    assert_eq!((written.exact_faces, written.fitted_faces, degree), (5, 1, 3));
    assert!(written.uncertainty < short, "{}", written.uncertainty);
}

#[test]
fn a_vertex_off_its_edges_within_the_local_bound_is_written_with_that_distance_as_its_uncertainty() {
    // The corner of the cube where three edges end is moved by 0.9 · MAX_LOCAL_TOL along the diagonal, so that it lies
    // √(2/3) of that from each of the three edges, and the import ends each edge at its foot. The distance is measured
    // at one place, the end of the edge, so the file states it as it is and not widened by the margin of a gap
    // measured between places, which would take it beyond the bound.
    let shift = Vec3::new(1.0, 1.0, 1.0).normalized().expect("not zero") * (0.9 * MAX_LOCAL_TOL);
    let distance = sqrt(2.0 / 3.0) * shift.length();
    let mut spec = cube_with_a_nurbs_top();
    spec.vertices[7] = spec.vertices[7] + shift;
    let mut world = World::new();
    let solid = world.import_bodies(&spec, import_name).expect("a cube")[0];
    let (written, _, _) = round_trip(&world, &[solid]);
    assert!(
        written.uncertainty > distance - LINEAR_RESOLUTION && !exceeds_local_tolerance(written.uncertainty),
        "the file states {} for a distance of {distance}",
        written.uncertainty
    );
}

#[test]
fn an_edge_off_its_surface_within_the_local_bound_is_written_with_that_distance_as_its_uncertainty() {
    // The top of the cube lies 0.8 · MAX_LOCAL_TOL above the four edges that bound it: the kernel keeps that as their
    // tolerance, which holds all along them. Every surface is written as it is, so the file adds nothing to the gap,
    // and the margin for what lies between the places of the check, which would take it beyond the bound, has nothing
    // to widen.
    let distance = 0.8 * MAX_LOCAL_TOL;
    let mut spec = cube_with_a_nurbs_top();
    let top = spec.solids[0].shells[0]
        .iter_mut()
        .find(|face| matches!(face.surface, Surface::Nurbs(_)))
        .expect("the top");
    top.surface = top
        .surface
        .transformed(&Transform::from_translation(Vec3::Z * distance));
    let mut world = World::new();
    let solid = world.import_bodies(&spec, import_name).expect("a cube")[0];
    let (written, _, _) = round_trip(&world, &[solid]);
    assert_eq!((written.fitted_faces, written.fitted_edges), (0, 0));
    assert!(
        (written.uncertainty - distance).abs() < LINEAR_RESOLUTION,
        "the file states {} for a distance of {distance}",
        written.uncertainty
    );
}

#[test]
fn the_file_is_deterministic_and_carries_the_header_of_the_caller() {
    let (world, solid) = revolved(&[half_disc(2.0)], 2.0);
    let body = [ExchangeBody {
        body: solid,
        name: "Kugel – Bügel's",
    }];
    let first = write_step(&world, &body, &HEADER).expect("written");
    let second = write_step(&world, &body, &HEADER).expect("written");
    assert_eq!(first, second);
    let text = &first.text;
    assert!(text.starts_with("ISO-10303-21;\nHEADER;\n"));
    assert!(text.contains("FILE_NAME('test.step','2026-11-14T12:00:00',"));
    assert!(text.contains(&format!("FILE_SCHEMA(('{}'));", crate::STEP_SCHEMA)));
    assert!(text.contains("SI_UNIT(.MILLI.,.METRE.)"));
    assert!(
        text.contains("'Kugel \\X2\\2013\\X0\\ B\\X2\\00FC\\X0\\gel''s'"),
        "the name escaped"
    );
    assert!(text.contains("UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-5)"));
}

#[test]
fn nothing_or_a_sheet_is_refused() {
    let mut world = World::new();
    let square = polygon(&[
        Vec3::ZERO,
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(1.0, 1.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
    ]);
    let profile = sheet(&mut world, &[square]);
    assert_eq!(write_step(&world, &[], &HEADER), Err(StepWriteError::NoSolid));
    assert_eq!(
        write_step(
            &world,
            &[ExchangeBody {
                body: profile,
                name: "sheet"
            }],
            &HEADER
        ),
        Err(StepWriteError::NotSolid(profile))
    );
}

#[test]
fn a_round_and_a_chamfer_read_back_from_a_file_record_their_sections() {
    // A block of 10 × 10 × 10 with the edge along y at x = 10, z = 10 rounded by 2 and the one at x = 0 chamfered by 1
    // and 2. A file carries neither record: the import recognizes both from their faces.
    let corners = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
    let (mut world, block) = extruded(&[polygon(&corners)], Vec3::new(0.0, 0.0, 10.0));
    let edge_at = |world: &World, x: f64| {
        world
            .body(block)
            .edges()
            .find(|e| e.middle().coincides(Vec3::new(x, 5.0, 10.0), LINEAR_RESOLUTION))
            .map(|e| e.id())
            .expect("a top edge along y")
    };
    let chain = |edge, section| BlendChainSpec {
        edges: vec![edge],
        section: Arc::new(section),
        skip_unblendable: false,
        courses: SectionCourses::default(),
    };
    let chains = [
        chain(edge_at(&world, 10.0), BlendSection::circular(Law::Constant(2.0))),
        chain(
            edge_at(&world, 0.0),
            BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(2.0)),
        ),
    ];
    let name = |_: &World, _: BlendCell| Some(named(Token::Blend, 1));
    world
        .blend(block, &chains, BlendOptions::default(), name)
        .expect("both fit");
    let (_, read, back) = round_trip(&world, &[block]);
    let mut sections: Vec<(bool, [f64; 2])> = read
        .body(back[0])
        .faces()
        .filter_map(|f| match f.blend() {
            Some(BlendKind::Section(section, None)) => match section.as_ref() {
                BlendSection::Chamfer(..) | BlendSection::EdgeChord(_) => {
                    section.constant_offsets().map(|o| (false, o))
                }
                BlendSection::Ball { .. } => section.constant_size().map(|r| (true, [r, r])),
            },
            _ => None,
        })
        .collect();
    sections.sort_by_key(|s| s.0);
    assert_eq!(sections.len(), 2, "{sections:?}");
    let [(false, chamfer), (true, round)] = [sections[0], sections[1]] else {
        panic!("a chamfer and a round: {sections:?}");
    };
    assert!((round[0] - 2.0).abs() < 1e-9);
    // Which offset comes first depends on the direction in which the section reads; both are there.
    let (low, high) = if chamfer[0] < chamfer[1] {
        (chamfer[0], chamfer[1])
    } else {
        (chamfer[1], chamfer[0])
    };
    assert!((low - 1.0).abs() < 1e-9 && (high - 2.0).abs() < 1e-9, "{chamfer:?}");
}

#[test]
fn a_round_on_a_fitted_surface_read_back_from_a_file_records_its_section() {
    // The extrusion of an ellipse with the rim of its top rounded by 0.4: the round is a blend surface between the
    // top and the side, and the file carries both it and the side as B-spline surfaces fitted within the accuracy.
    // The import reads the round back from those faces, with a radius as accurate as the fit.
    let frame = Frame::new(Vec3::new(1.0, 2.0, 0.0), Vec3::Z, Vec3::new(1.0, 1.0, 0.0)).expect("not parallel");
    let ellipse = ring(
        Curve::Ellipse(Ellipse::new(frame, 3.0, 1.5)),
        0.0,
        TAU,
        Direction::Along,
    );
    let (mut world, solid) = extruded(&[ellipse], Vec3::new(0.0, 0.0, 2.0));
    let rim = world
        .body(solid)
        .edges()
        .find(|e| e.is_ring() && e.middle().z > 1.0)
        .map(|e| e.id())
        .expect("the rim of the top");
    let chain = BlendChainSpec {
        edges: vec![rim],
        section: Arc::new(BlendSection::circular(Law::Constant(0.4))),
        skip_unblendable: false,
        courses: SectionCourses::default(),
    };
    let name = |_: &World, _: BlendCell| Some(named(Token::Blend, 1));
    world
        .blend(solid, &[chain], BlendOptions::default(), name)
        .expect("the round fits");
    let (written, read, back) = round_trip(&world, &[solid]);
    assert!(written.fitted_faces >= 2, "the side and the round are fitted");
    let rounds: Vec<f64> = read
        .body(back[0])
        .faces()
        .filter_map(|f| match f.blend() {
            Some(BlendKind::Section(section, None)) => section.constant_size(),
            _ => None,
        })
        .collect();
    let [radius] = rounds[..] else {
        panic!("one round, got {rounds:?}");
    };
    assert!((radius - 0.4).abs() < LINEAR_RESOLUTION, "{radius}");
}
