//! The matrix of the questions of low dimension where an edge lies within the tolerance in a face or on another edge:
//! an edge of a NURBS curve along a path inside a face, displaced along the normal of its surface by 0, 0.9 and 1.5
//! tolerances or lying on it over a part only, against the face; and an edge along a line displaced the same way
//! against an edge of that line. The tolerance is the one the questions pass: the sum of the tolerances of both edges,
//! or that of the edge and the linear resolution of the face. The verdicts as in the matrix of the geometric
//! algorithms: within the tolerance one section (overlap) over the whole edge, beyond it nothing, over a part one
//! section that ends where the distance passes the tolerance.
//!
//! Beside it, thinner, the matrix of two faces that touch along a curve or in a point (the matrix of two surfaces of
//! the geometric algorithms at the level of the faces): a face against another, displaced by 0, ±0.9 and ±1.5
//! tolerances of the pair.

use std::sync::Arc;

use pm_geometric_algorithms::{Contact, GeometricAlgorithmsBlendSurface, Hints, IntersectionError, PointKind};
use pm_geometry::{
    BlendSection, BlendStart, BlendSupport, BlendSurface, Curve, CurveEval, Cylinder, Frame, Law, Line, Line2,
    NormalSide, NurbsCurve, PCurve, PCurveEval, Plane, SupportSide, Surface, SurfaceCurve, SurfaceEval,
};
use pm_naming::{Name, Token};
use pm_numerics::{Box2, FIT_ACCURACY, LINEAR_RESOLUTION, Vec2, Vec3, same_parameter};
use pm_topology::{BodyKind, Direction, EdgeId, FaceId, Facing, LaneSpec, LoopSpec, VertexId, World};

use crate::FaceIntersection;
use crate::prelude::*;

/// The tolerance of an edge of the matrix: the linear resolution, the default of an edge.
const EDGE_TOL: f64 = LINEAR_RESOLUTION;

/// The tolerance of the questions: an edge against a face (which counts with the linear resolution) or against an
/// edge, the sum of both.
const TOL: f64 = EDGE_TOL + LINEAR_RESOLUTION;

/// How far a fitted edge may lie from the curve it stands for: the accuracy of every fit of the kernel, a twentieth
/// of the tolerance, well inside the margins of the verdicts (a tenth of the tolerance at 0.9 and half of it at 1.5).
const FIT_ERROR: f64 = FIT_ACCURACY;

/// How many spans the fits start from over [0, 1].
const FIT_SPANS: usize = 8;

/// Where the edge over a part lies on the face: over [`PART_FROM`, `PART_TO`], leaving it by a cubic on both sides
/// that reaches the tolerance [`PART_REACH`] beyond.
const PART_FROM: f64 = 0.3;

/// See [`PART_FROM`].
const PART_TO: f64 = 0.7;

/// See [`PART_FROM`].
const PART_REACH: f64 = 0.05;

/// How accurately the end of a section over a part states where the distance passes the tolerance: the error of the
/// fit twice, which bounds the target of the root search on the distance besides.
const END_ACCURACY: f64 = 2.0 * FIT_ERROR + TOL / 100.0;

/// What lies between the edge and the face (or the other edge).
#[derive(Clone, Copy, Debug)]
enum Situation {
    /// Displaced by this many tolerances.
    Off(f64),
    /// On it over [`PART_FROM`, `PART_TO`] only.
    Part,
}

const SITUATIONS: [Situation; 4] = [
    Situation::Off(0.0),
    Situation::Off(0.9),
    Situation::Off(1.5),
    Situation::Part,
];

impl Situation {
    fn offset(self, t: f64) -> f64 {
        let cube = |x: f64| x * x * x;
        match self {
            Situation::Off(k) => k * TOL,
            Situation::Part => {
                let rate = TOL / cube(PART_REACH);
                rate * cube((PART_FROM - t).max(0.0)) + rate * cube((t - PART_TO).max(0.0))
            }
        }
    }

    fn kinks(self) -> Vec<f64> {
        match self {
            Situation::Part => vec![PART_FROM, PART_TO],
            Situation::Off(_) => Vec::new(),
        }
    }

    fn wanted(self) -> &'static str {
        match self {
            Situation::Off(k) if k < 1.0 => "whole",
            Situation::Off(_) => "none",
            Situation::Part => "part",
        }
    }

    fn name(self) -> String {
        match self {
            Situation::Off(k) => format!("off {k}"),
            Situation::Part => "part".to_string(),
        }
    }
}

/// The verdict of the sections (overlaps) and the points of an edge over [0, 1] in `situation`.
fn verdict(sections: &[(f64, f64)], points: usize, situation: Situation) -> String {
    match (sections, points) {
        ([], 0) => "none".to_string(),
        ([(t0, t1)], 0) if same_parameter(*t0, 0.0) && same_parameter(*t1, 1.0) => "whole".to_string(),
        ([(t0, t1)], 0) => {
            let ends = [*t0, *t1].map(|t| (situation.offset(t) - TOL).abs());
            match situation {
                Situation::Part if ends.iter().all(|&e| e <= END_ACCURACY) => "part".to_string(),
                _ => format!("section [{t0:.4}, {t1:.4}]"),
            }
        }
        _ => format!("{} sections, {points} points", sections.len()),
    }
}

fn name(n: u32) -> Name {
    Name::numbered(None, Token::Extrude, n)
}

/// A rectangle `range` of the parameter plane of `surface` as a sheet of one face (as in the tests of the crate).
fn uv_sheet(world: &mut World, surface: &Surface, range: Box2) -> FaceId {
    let body = world.add_body(BodyKind::Sheet, name(10));
    let shell = world.add_shell(body);
    let corners = [
        range.min,
        Vec2::new(range.max.x, range.min.y),
        range.max,
        Vec2::new(range.min.x, range.max.y),
    ];
    let vertices: Vec<VertexId> = corners
        .iter()
        .map(|c| world.add_vertex(surface.eval(c.x, c.y), None, None))
        .collect();
    let lanes = (0..corners.len())
        .map(|i| {
            let j = (i + 1) % corners.len();
            let side = corners[j] - corners[i];
            let pcurve = PCurve::Line2(Line2::new(corners[i], side.normalized().expect("a side with a length")));
            let curve = Curve::Surface(Arc::new(SurfaceCurve::new(surface.clone(), pcurve.clone())));
            let edge = world.add_edge(
                curve,
                0.0,
                side.length(),
                Some(vertices[i]),
                Some(vertices[j]),
                None,
                None,
            );
            LaneSpec {
                edge,
                direction: Direction::Along,
                pcurve,
            }
        })
        .collect();
    world.add_face(
        shell,
        surface.clone(),
        Facing::Outward,
        name(100),
        None,
        vec![LoopSpec { lanes }],
    )
}

/// A free edge of `curve` over [t0, t1] with its vertices, at the tolerance [`EDGE_TOL`].
fn free_edge(world: &mut World, curve: Curve, (t0, t1): (f64, f64)) -> EdgeId {
    let (a, b) = (curve.eval(t0), curve.eval(t1));
    let (va, vb) = (world.add_vertex(a, None, None), world.add_vertex(b, None, None));
    world.add_edge(curve, t0, t1, Some(va), Some(vb), Some(EDGE_TOL), None)
}

/// The NURBS curve over [0, 1] through `point`, within [`FIT_ERROR`].
fn fitted(point: impl Fn(f64) -> Vec3, kinks: &[f64]) -> Curve {
    let mut breaks: Vec<f64> = (0..=FIT_SPANS).map(|i| i as f64 / FIT_SPANS as f64).collect();
    breaks.extend_from_slice(kinks);
    breaks.sort_by(f64::total_cmp);
    breaks.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
    let (curve, error) = NurbsCurve::fit(breaks, |t| Ok(point(t)), |_, x, y| x.dist(y)).expect("fits");
    assert!(error <= FIT_ERROR, "a fit within {FIT_ERROR}, got {error}");
    Curve::Nurbs(Arc::new(curve))
}

/// The round of radius 2 of the edge x in [0, 10] of a box (front y = 0, top z = 10).
fn box_round() -> Surface {
    let plane =
        |origin: Vec3, normal: Vec3| Surface::Plane(Plane::new(Frame::new(origin, normal, Vec3::X).expect("a frame")));
    let front = plane(Vec3::ZERO, -Vec3::Y);
    let top = plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z);
    let corner = Vec3::new(0.0, 0.0, 10.0);
    let seeds = [&front, &top].map(|s| s.uv_of(corner, Vec2::ZERO).expect("a point of a plane"));
    Surface::Blend(Arc::new(
        BlendSurface::new(
            BlendSupport::Surface(front, NormalSide::Negative),
            BlendSupport::Surface(top, NormalSide::Negative),
            Arc::new(BlendSection::circular(Law::Constant(2.0))),
            Curve::Line(Line::new(corner, Vec3::X)),
            0.0,
            10.0,
            BlendStart::Edge(seeds),
        )
        .expect("a round between two perpendicular planes"),
    ))
}

/// The surfaces of the faces of the matrix with the rectangles of their faces and a path inside each from one
/// fraction of the rectangle to another.
fn faces() -> Vec<(&'static str, Surface, Box2)> {
    let frame = |z: Vec3| Frame::new(Vec3::ZERO, z, Vec3::X).expect("a frame");
    vec![
        (
            "plane",
            Surface::Plane(Plane::new(frame(Vec3::Z))),
            Box2::new(Vec2::new(-10.0, -10.0), Vec2::new(10.0, 10.0)),
        ),
        (
            "cylinder",
            Surface::Cylinder(Cylinder::new(frame(Vec3::Z), 5.0)),
            Box2::new(Vec2::new(0.2, -8.0), Vec2::new(3.0, 8.0)),
        ),
        (
            "blend",
            box_round(),
            Box2::new(Vec2::new(1.0, -0.7), Vec2::new(9.0, 0.7)),
        ),
    ]
}

/// A cell: its name, the verdict wanted and the one given.
type Cell = (String, &'static str, String);

/// The verdict a cell gives today where it differs from the tolerance model; empty where it gives what the model
/// wants, as every cell of this matrix does.
fn today(_name: &str) -> Option<&'static str> {
    None
}

/// Prints the cells and asserts that each gives its verdict of today ([`today`]).
fn check(cells: &[Cell]) {
    for (name, wanted, got) in cells {
        let mark = if got == wanted { "right" } else { "WRONG" };
        eprintln!("{name:<32} {wanted:<6} {mark:<5} {got}");
    }
    let changed: Vec<String> = cells
        .iter()
        .filter(|(name, wanted, got)| got != today(name).unwrap_or(wanted))
        .map(|(name, _, got)| format!("{name}: {got}"))
        .collect();
    assert!(changed.is_empty(), "cells that changed: {changed:#?}");
}

/// The name of the kind of a failure.
fn failure(e: &IntersectionError) -> &'static str {
    match e {
        IntersectionError::NotConverged(_) => "fails NotConverged",
        IntersectionError::Coincident(_) => "fails Coincident",
        IntersectionError::Tangential(_) => "fails Tangential",
        IntersectionError::Unsupported(_) => "fails Unsupported",
    }
}

/// The cells of edges in faces.
fn edge_face_cells() -> Vec<Cell> {
    let mut cells = Vec::new();
    for (face_name, surface, range) in faces() {
        let mut world = World::new();
        let face = uv_sheet(&mut world, &surface, range);
        let at = |x: f64, y: f64| {
            Vec2::new(
                range.min.x + (range.max.x - range.min.x) * x,
                range.min.y + (range.max.y - range.min.y) * y,
            )
        };
        let (a, b) = (at(0.1, 0.2), at(0.9, 0.8));
        for situation in SITUATIONS {
            let curve = fitted(
                |t| {
                    let uv = a + (b - a) * t;
                    surface.eval(uv.x, uv.y) + surface.normal(uv.x, uv.y) * situation.offset(t)
                },
                &situation.kinks(),
            );
            let edge = free_edge(&mut world, curve, (0.0, 1.0));
            let got = match world.edge(edge).intersect_face(world.face(face)) {
                Ok(x) => {
                    let sections: Vec<(f64, f64)> = x.sections.iter().map(|s| (s.t0, s.t1)).collect();
                    verdict(&sections, x.points.len(), situation)
                }
                Err(e) => failure(&e).to_string(),
            };
            cells.push((
                format!("edge in a {face_name} / {}", situation.name()),
                situation.wanted(),
                got,
            ));
        }
    }
    cells
}

/// The cells of edges on edges: a line and a NURBS curve along it, displaced across it.
fn edge_edge_cells() -> Vec<Cell> {
    let mut cells = Vec::new();
    let (a, b) = (Vec3::new(-4.0, -2.0, 1.0), Vec3::new(4.0, 3.0, 1.0));
    let direction = (b - a).normalized().expect("apart");
    let side = Vec3::Z.cross(direction);
    for situation in SITUATIONS {
        let mut world = World::new();
        let line = free_edge(&mut world, Curve::Line(Line::new(a, direction)), (0.0, a.dist(b)));
        let curve = fitted(|t| a + (b - a) * t + side * situation.offset(t), &situation.kinks());
        let other = free_edge(&mut world, curve, (0.0, 1.0));
        let got = match world.edge(other).intersect_edge(world.edge(line)) {
            Ok(x) => {
                let overlaps: Vec<(f64, f64)> = x.overlaps.iter().map(|o| (o.t0, o.t1)).collect();
                verdict(&overlaps, x.points.len(), situation)
            }
            Err(e) => failure(&e).to_string(),
        };
        cells.push((
            format!("edge on a line / {}", situation.name()),
            situation.wanted(),
            got,
        ));
    }
    cells
}

#[test]
fn the_matrix_of_edges_in_faces_and_on_edges() {
    let mut cells = edge_face_cells();
    cells.extend(edge_edge_cells());
    check(&cells);
}

/// The verdict of the intersection of two faces, as in the matrix of the surfaces of the geometric algorithms: `nT` n
/// tangential pieces, `nX` n transversal pieces, `nP` n points `Touching` that no hint gave, `nU` n undecided regions
/// beside the faces, `none` nothing; or the failure.
fn face_verdict(x: &Result<FaceIntersection, IntersectionError>) -> String {
    let x = match x {
        Err(e) => return failure(e).to_string(),
        Ok(x) => x,
    };
    let tangential = x.pieces.iter().filter(|p| p.contact == Contact::Tangential).count();
    let transversal = x.pieces.len() - tangential;
    let touching = x
        .points
        .iter()
        .filter(|p| p.kind == PointKind::Touching && p.hint.is_none())
        .count();
    let parts: Vec<String> = [
        (tangential, "T"),
        (transversal, "X"),
        (touching, "P"),
        (x.uncertain.len(), "U"),
    ]
    .into_iter()
    .filter(|&(n, _)| n > 0)
    .map(|(n, mark)| format!("{n}{mark}"))
    .collect();
    if parts.is_empty() {
        "none".to_string()
    } else {
        parts.join(" ")
    }
}

/// The blend of radius `r` between `left` and `right` (their centres on the negative sides of the normals) along
/// `edge` over [t0, t1], started at the edge.
fn round_between(left: &Surface, right: &Surface, edge: &Curve, (t0, t1): (f64, f64), r: f64) -> BlendSurface {
    let at = |s: &Surface| s.uv_of(edge.eval(t0), Vec2::ZERO).expect("an analytic support");
    <BlendSurface as GeometricAlgorithmsBlendSurface>::new(
        BlendSupport::Surface(left.clone(), NormalSide::Negative),
        BlendSupport::Surface(right.clone(), NormalSide::Negative),
        Arc::new(BlendSection::circular(Law::Constant(r))),
        edge.clone(),
        t0,
        t1,
        BlendStart::Edge([at(left), at(right)]),
    )
    .expect("a cross section everywhere")
}

/// The face of the band of `blend` over [u0, u1] between its contact curves, each side grown by half the width of the
/// band, as the sewing asks a piece.
fn band_of(blend: &BlendSurface, (u0, u1): (f64, f64)) -> Box2 {
    let mut v = (f64::INFINITY, f64::NEG_INFINITY);
    for side in [SupportSide::Left, SupportSide::Right] {
        let (on_blend, _, _) = blend.contact_pcurves(side, u0, u1).expect("contact curves");
        for i in 0..=8 {
            let p = on_blend.eval(u0 + (u1 - u0) * f64::from(i) / 8.0);
            v = (v.0.min(p.y), v.1.max(p.y));
        }
    }
    let margin = (v.1 - v.0) / 2.0;
    Box2::new(Vec2::new(u0, v.0 - margin), Vec2::new(u1, v.1 + margin))
}

/// The cells of faces touching along a curve, in a point, or at the joint of two rounds, each a face of a rectangle
/// of its parameter plane against another, without hints, displaced by `k` tolerances of the question (positive
/// apart): a plane and a cylinder lying on it, a round and its support, the rounds of a rim and of the straight edge
/// that continues it at the joint of their chain, and a sphere on a plane.
fn face_face_cells() -> Vec<Cell> {
    let frame = |origin: Vec3, z: Vec3| {
        Frame::new(origin, z, Vec3::X)
            .or_else(|| Frame::new(origin, z, Vec3::Y))
            .expect("a frame")
    };
    let plane = |origin: Vec3, normal: Vec3| Surface::Plane(Plane::new(frame(origin, normal)));
    let rect = |u: (f64, f64), v: (f64, f64)| Box2::new(Vec2::new(u.0, v.0), Vec2::new(u.1, v.1));
    let shifts = [0.0, 0.9, -0.9, 1.5, -1.5];
    let along = |k: f64| match k {
        k if k.abs() < 1.0 => "1T",
        k if k > 0.0 => "none",
        _ => "2X",
    };
    let at_point = |k: f64| match k {
        k if k.abs() < 1.0 => "1P",
        k if k > 0.0 => "none",
        _ => "1X",
    };
    let mut cells = Vec::new();
    let mut ask = |name: String, wanted: &'static str, a: (&Surface, Box2), b: (&Surface, Box2)| {
        let mut world = World::new();
        let fa = uv_sheet(&mut world, a.0, a.1);
        let fb = uv_sheet(&mut world, b.0, b.1);
        let got = face_verdict(&world.face(fa).intersect(world.face(fb), &Hints::default()));
        cells.push((name, wanted, got));
    };
    for k in shifts {
        let d = k * TOL;
        let cylinder = Surface::Cylinder(Cylinder::new(frame(Vec3::new(0.0, 0.0, 5.0 + d), Vec3::X), 5.0));
        // The cylinder about x through z = 5 with its x axis along y touches z = 0 at u = 3π/2.
        let contact = 1.5 * std::f64::consts::PI;
        ask(
            format!("plane / cylinder lying on it / {k:+}"),
            along(k),
            (&plane(Vec3::ZERO, Vec3::Z), rect((-8.0, 8.0), (-8.0, 8.0))),
            (&cylinder, rect((contact - 1.0, contact + 1.0), (-6.0, 6.0))),
        );
    }
    let (front, top) = (plane(Vec3::ZERO, -Vec3::Y), plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z));
    let edge = Curve::Line(Line::new(Vec3::new(0.0, 0.0, 10.0), Vec3::X));
    let round = round_between(&front, &top, &edge, (0.0, 10.0), 2.0);
    let band = band_of(&round, (1.0, 9.0));
    for k in shifts {
        let moved = plane(Vec3::new(0.0, 0.0, 10.0 + k * TOL), Vec3::Z);
        let support = if k == 0.0 { top.clone() } else { moved };
        ask(
            format!("round / its top support / {k:+}"),
            along(k),
            (&Surface::Blend(Arc::new(round.clone())), band),
            (&support, rect((-2.0, 12.0), (-2.0, 12.0))),
        );
    }
    // The rounds of radius 1 of the rim of a cylinder of radius 5 about z under its top z = 3 from u = 0 over a
    // quarter, and of the straight edge of the plane x = 5 that continues the mantle at u = 0 along −y: their cross
    // sections at the joint are one circle, each band on its side of it.
    let (roof, mantle) = (
        plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z),
        Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), 5.0)),
    );
    let rim = Curve::Circle(pm_geometry::Circle::new(frame(Vec3::new(0.0, 0.0, 3.0), Vec3::Z), 5.0));
    let rim_round = round_between(&mantle, &roof, &rim, (0.0, std::f64::consts::FRAC_PI_2), 1.0);
    let wall = plane(Vec3::new(5.0, 0.0, 0.0), Vec3::X);
    let straight_edge = Curve::Line(Line::new(Vec3::new(5.0, 0.0, 3.0), -Vec3::Y));
    let straight = round_between(&roof, &wall, &straight_edge, (0.0, 5.0), 1.0);
    ask(
        "straight round / rim round at their joint".to_string(),
        "1T",
        (
            &Surface::Blend(Arc::new(straight.clone())),
            band_of(&straight, (0.0, 5.0)),
        ),
        (
            &Surface::Blend(Arc::new(rim_round.clone())),
            band_of(&rim_round, (0.0, std::f64::consts::FRAC_PI_2)),
        ),
    );
    for k in shifts {
        // The sphere about y, so that its lowest point, where it touches the plane, lies at (π/2, 0) inside the face.
        let sphere = Surface::Sphere(pm_geometry::Sphere::new(
            frame(Vec3::new(0.0, 0.0, 5.0 + k * TOL), Vec3::Y),
            5.0,
        ));
        ask(
            format!("sphere / plane it lies on / {k:+}"),
            at_point(k),
            (&sphere, rect((0.6, 2.6), (-1.0, 1.0))),
            (&plane(Vec3::ZERO, Vec3::Z), rect((-8.0, 8.0), (-8.0, 8.0))),
        );
    }
    cells
}

/// The verdict a cell of faces gives today where it differs from the tolerance model. Each is a defect of the
/// intersection:
///
/// - **Two rounds at the joint of their chain** touch along the circle both cross sections share there, on the rim of
///   both faces. The intersection of the surfaces gives it (the relation of two rounds at a joint); but the piece lies
///   on the boundary of both faces at every point, which the intersection of two faces takes for a contradiction to the
///   questions of lower dimension (an edge lying on an edge) unless they pass it as a hint, as the cell does not.
fn faces_today(name: &str) -> Option<&'static str> {
    match name {
        "straight round / rim round at their joint" => Some("fails NotConverged"),
        _ => None,
    }
}

#[test]
fn the_matrix_of_faces_touching_each_other() {
    let cells = face_face_cells();
    for (name, wanted, got) in &cells {
        let mark = if got == wanted { "right" } else { "WRONG" };
        eprintln!("{name:<48} {wanted:<6} {mark:<5} {got}");
    }
    let changed: Vec<String> = cells
        .iter()
        .filter(|(name, wanted, got)| got != faces_today(name).unwrap_or(wanted))
        .map(|(name, _, got)| format!("{name}: {got}"))
        .collect();
    assert!(changed.is_empty(), "cells that changed: {changed:#?}");
}
