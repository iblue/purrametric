//! The sheet of a polygon in the parameter plane of a surface: one face on any surface, bounded by straight lines in
//! (u, v). Tests and tools build bounded pieces of surfaces with it, e.g. to intersect two faces in isolation, as the
//! kernel intersects them inside a boolean or a blend, where the loops bound the search.

use std::cmp::Ordering;
use std::sync::Arc;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Curve, Line2, PCurve, ParameterAxis, Surface, SurfaceCurve, SurfaceEval};
use pm_naming::Name;
use pm_numerics::{Box2, LINEAR_RESOLUTION, Vec2, Vec3, compare_exact, larger_exact, smaller_exact};
use pm_topology::{BodyId, BodyKind, Direction, Facing, LaneSpec, LoopSpec, World};
use pm_trace::{Module, Span, Trace};

/// The smallest number of corners of a polygon: a triangle.
const MIN_CORNERS: usize = 3;

/// Why a polygon in the parameter plane of a surface cannot become a sheet.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum SheetError {
    /// Two corners lie within the linear resolution of each other in space, though they differ in (u, v): a side
    /// between them would be shorter than the resolution, or the polygon closes on itself across a period of the
    /// surface. Each corner as (index of the loop, index of the corner in it), the first in the order of the loops.
    CornersCoincide {
        /// The first corner.
        first: (usize, usize),
        /// The second corner.
        second: (usize, usize),
    },
}

/// See [`crate::OperationsWorld::surface_sheet`].
pub(crate) fn surface_sheet(
    world: &mut World,
    surface: Surface,
    loops: &[Vec<Vec2>],
    facing: Facing,
    face: Name,
    body: Name,
) -> Result<BodyId, SheetError> {
    Trace::span(Span::SurfaceSheet, Module::Operations, || {
        check(&surface, loops);
        let points: Vec<Vec<Vec3>> = loops
            .iter()
            .map(|corners| corners.iter().map(|c| surface.eval(c.x, c.y)).collect())
            .collect();
        coincident(&points)?;
        let sheet = world.add_body(BodyKind::Sheet, body);
        let shell = world.add_shell(sheet);
        let mut specs = Vec::with_capacity(loops.len());
        for (corners, points) in loops.iter().zip(&points) {
            let vertices: Vec<_> = points.iter().map(|&p| world.add_vertex(p, None, None)).collect();
            let n = corners.len();
            // The region lies left of the polygon in (u, v); a face `Inward` runs its loops the other way, so that it
            // lies left of them seen from its own normal.
            let order: Vec<usize> = match facing {
                Facing::Outward => (0..n).collect(),
                Facing::Inward => (0..n).rev().collect(),
            };
            let lanes = (0..n)
                .map(|k| {
                    let (i, j) = (order[k], order[(k + 1) % n]);
                    let side = Side::between(&surface, corners[i], corners[j]);
                    let (start, end) = side.direction.ordered(vertices[i], vertices[j]);
                    let edge = world.add_edge(side.curve, side.t0, side.t1, Some(start), Some(end), None, None);
                    LaneSpec {
                        edge,
                        direction: side.direction,
                        pcurve: side.pcurve,
                    }
                })
                .collect();
            specs.push(LoopSpec { lanes });
        }
        world.add_face(shell, surface, facing, face, None, specs);
        Ok(sheet)
    })
}

/// The preconditions that can be checked at the corners: every loop has at least [`MIN_CORNERS`] corners, each in
/// the domain of the surface and on no pole.
fn check(surface: &Surface, loops: &[Vec<Vec2>]) {
    assert!(!loops.is_empty(), "a sheet has an outer loop");
    for (l, corners) in loops.iter().enumerate() {
        assert!(
            corners.len() >= MIN_CORNERS,
            "a polygon has at least {MIN_CORNERS} corners, loop {l} has {}",
            corners.len()
        );
        for &c in corners {
            assert!(
                c.is_finite() && !surface.domain(Box2::from_point(c)).range.is_empty(),
                "the corner {c:?} of loop {l} lies in the domain of the surface"
            );
            assert!(
                !surface.is_pole(c, LINEAR_RESOLUTION),
                "the corner {c:?} of loop {l} lies on no pole of the surface"
            );
        }
    }
}

/// The first two corners that lie within the linear resolution of each other in space, in the order of the loops
/// and corners.
///
/// # Cost
/// O(corners²), without allocation.
fn coincident(points: &[Vec<Vec3>]) -> Result<(), SheetError> {
    let all = || {
        points
            .iter()
            .enumerate()
            .flat_map(|(l, ps)| ps.iter().enumerate().map(move |(i, &p)| ((l, i), p)))
    };
    for (k, (first, p)) in all().enumerate() {
        if let Some((second, _)) = all().skip(k + 1).find(|&(_, q)| p.coincides(q, LINEAR_RESOLUTION)) {
            return Err(SheetError::CornersCoincide { first, second });
        }
    }
    Ok(())
}

/// A side of a polygon as an edge: its curve over [t0, t1], the direction in which the loop runs through it, and its
/// curve in the parameter plane with the parameter of the curve.
struct Side {
    curve: Curve,
    t0: f64,
    t1: f64,
    direction: Direction,
    pcurve: PCurve,
}

impl Side {
    /// The side from `a` to `b` in (u, v).
    ///
    /// Decision: a side of constant v or u is the parameter line of the surface through it
    /// ([`pm_geometry::SurfaceEval::parameter_line`]), whose parameter is that of the surface, so that its curve in the
    /// parameter plane is the line of constant v or u with the same parameter; a line or a circle on the analytic
    /// surfaces, which the intersections take in closed form. Every other side is the line from `a` to `b` in the
    /// parameter plane with the arc length in (u, v) as its parameter, in space its image: on a plane a line, otherwise
    /// a curve on the surface. Rejected: a curve on the surface for every side, which would hide from the intersections
    /// the closed forms of the rims every face of a feature has.
    fn between(surface: &Surface, a: Vec2, b: Vec2) -> Side {
        // Coordinates of corners as given: a side of constant v or u is given with equal coordinates.
        let equal = |x: f64, y: f64| {
            compare_exact(
                x,
                y,
                "coordinates of corners as given, of which a side of constant v or u has two equal",
            ) == Ordering::Equal
        };
        let axis = if equal(a.y, b.y) {
            Some(ParameterAxis::U)
        } else if equal(a.x, b.x) {
            Some(ParameterAxis::V)
        } else {
            None
        };
        if let Some(axis) = axis {
            let (along, across) = (axis.index(), axis.other().index());
            let at = a.component(across);
            if let Some(curve) = surface.parameter_line(axis, at) {
                let (from, to) = (a.component(along), b.component(along));
                let origin = Vec2::ZERO.with_component(across, at);
                return Side {
                    curve,
                    t0: smaller_exact(
                        from,
                        to,
                        "the ends of a side as given, the smaller of which is its start",
                    ),
                    t1: larger_exact(from, to, "the ends of a side as given, the larger of which is its end"),
                    direction: if compare_exact(from, to, "the ends of a side as given") == Ordering::Less {
                        Direction::Along
                    } else {
                        Direction::Against
                    },
                    pcurve: PCurve::Line2(Line2::new(origin, Vec2::ZERO.with_component(along, 1.0))),
                };
            }
        }
        let d = b - a;
        let length = d.length();
        let pcurve = PCurve::Line2(Line2::new(a, d * (1.0 / length)));
        let curve = match surface {
            Surface::Plane(plane) => pcurve.on(plane),
            _ => Curve::Surface(Arc::new(SurfaceCurve::new(surface.clone(), pcurve.clone()))),
        };
        Side {
            curve,
            t0: 0.0,
            t1: length,
            direction: Direction::Along,
            pcurve,
        }
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, TAU};

    use pm_analysis::DeepCheckError;
    use pm_analysis::prelude::*;
    use pm_face_algorithms::Containment;
    use pm_face_algorithms::prelude::*;
    use pm_geometry::{
        BlendSection, BlendStart, BlendSupport, BlendSurface, CurveEval, Cylinder, Frame, Law, NormalSide, PCurveEval,
        Plane, Sphere,
    };
    use pm_naming::Token;
    use pm_oriented_geometry::prelude::*;
    use pm_topology::{CheckError, FaceId};

    use super::*;
    use crate::prelude::*;

    fn name(n: u32) -> Name {
        Name::numbered(None, Token::Body, n)
    }

    fn frame(origin: Vec3, z: Vec3) -> Frame {
        Frame::new(origin, z, Vec3::X)
            .or_else(|| Frame::new(origin, z, Vec3::Y))
            .expect("not parallel")
    }

    fn corners(points: &[(f64, f64)]) -> Vec<Vec2> {
        points.iter().map(|&(u, v)| Vec2::new(u, v)).collect()
    }

    /// The sheet of `loops` on `surface` and its face, checked: no error of the deep check but the names of its
    /// edges and vertices, which the operation leaves to the feature layer.
    fn sheet(world: &mut World, surface: Surface, loops: &[Vec<Vec2>], facing: Facing) -> (BodyId, FaceId) {
        let body = world
            .surface_sheet(surface, loops, facing, name(1), name(2))
            .expect("a sheet");
        let errors = world.deep_check(Some(body));
        assert!(
            errors
                .iter()
                .all(|e| matches!(e, DeepCheckError::Topology(CheckError::Unnamed { .. }))),
            "valid: {errors:?}"
        );
        let face = world.body(body).faces().next().expect("a face").id();
        (body, face)
    }

    /// Every edge lies on the surface of the face by the curve of its lane in the parameter plane.
    fn on_surface(world: &World, face: FaceId) {
        let f = world.face(face);
        for lane in f.lanes() {
            let edge = lane.edge();
            for k in 0..=8 {
                let t = edge.t0() + (edge.t1() - edge.t0()) * f64::from(k) / 8.0;
                let uv = lane.pcurve().eval(t);
                let d = edge.curve().eval(t).dist(f.surface().eval(uv.x, uv.y));
                assert!(d < 1e-12, "{d} off the surface");
            }
        }
    }

    #[test]
    fn a_square_on_a_plane_has_four_line_edges_and_its_area() {
        let mut world = World::new();
        let plane = Surface::Plane(Plane::new(frame(Vec3::ZERO, Vec3::Z)));
        let square = corners(&[(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)]);
        let (body, face) = sheet(&mut world, plane, &[square], Facing::Outward);
        let b = world.body(body);
        assert_eq!(
            (b.kind(), b.faces().count(), b.edges().count(), b.vertices().count()),
            (BodyKind::Sheet, 1, 4, 4)
        );
        assert!(b.edges().all(|e| matches!(e.curve(), Curve::Line(_))));
        assert!((b.area(1e-9).expect("converges") - 4.0).abs() < 1e-9);
        on_surface(&world, face);
        assert_eq!(world.face(face).classify(Vec2::new(1.0, 1.0)), Containment::Inside);
        assert_eq!(world.face(face).classify(Vec2::new(3.0, 1.0)), Containment::Outside);
    }

    #[test]
    fn an_oblique_side_on_a_plane_is_a_line_as_its_image() {
        // The general case of a side on a plane, a line in (u, v) that is no parameter line, folds to a line in space;
        // the triangle has the area of its corners.
        let mut world = World::new();
        let plane = Surface::Plane(Plane::new(frame(Vec3::ZERO, Vec3::Z)));
        let triangle = corners(&[(0.0, 0.0), (4.0, 0.0), (0.0, 3.0)]);
        let (body, face) = sheet(&mut world, plane, &[triangle], Facing::Outward);
        assert!(world.body(body).edges().all(|e| matches!(e.curve(), Curve::Line(_))));
        assert!((world.body(body).area(1e-9).expect("converges") - 6.0).abs() < 1e-9);
        on_surface(&world, face);
    }

    #[test]
    fn a_hole_is_a_loop_run_clockwise() {
        let mut world = World::new();
        let plane = Surface::Plane(Plane::new(frame(Vec3::ZERO, Vec3::Z)));
        let outer = corners(&[(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0)]);
        let hole = corners(&[(1.0, 1.0), (1.0, 2.0), (2.0, 2.0), (2.0, 1.0)]);
        let (body, face) = sheet(&mut world, plane, &[outer, hole], Facing::Outward);
        assert!((world.body(body).area(1e-9).expect("converges") - 15.0).abs() < 1e-9);
        assert_eq!(world.face(face).classify(Vec2::new(1.5, 1.5)), Containment::Outside);
        assert_eq!(world.face(face).classify(Vec2::new(3.0, 3.0)), Containment::Inside);
    }

    #[test]
    fn a_strip_of_a_cylinder_across_its_seam_has_arcs_and_lines() {
        // u from −0.5 to 0.5 crosses the seam at u = 0: the bottom and top sides are arcs of the circles of the
        // cylinder, the sides at constant u its lines, all with the parameter of the surface.
        let (r, height) = (2.0, 10.0);
        let mut world = World::new();
        let cylinder = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), r));
        let strip = corners(&[(-0.5, 0.0), (0.5, 0.0), (0.5, height), (-0.5, height)]);
        let (body, face) = sheet(
            &mut world,
            cylinder.clone(),
            std::slice::from_ref(&strip),
            Facing::Outward,
        );
        let b = world.body(body);
        assert_eq!(b.edges().filter(|e| matches!(e.curve(), Curve::Circle(_))).count(), 2);
        assert_eq!(b.edges().filter(|e| matches!(e.curve(), Curve::Line(_))).count(), 2);
        assert!((b.area(1e-9).expect("converges") - r * height).abs() < 1e-8);
        on_surface(&world, face);
        assert_eq!(
            world.face(face).classify(Vec2::new(0.0, 5.0)),
            Containment::Inside,
            "on the seam"
        );
        assert_eq!(world.face(face).classify(Vec2::new(1.0, 5.0)), Containment::Outside);
        // The closed forms against the general case: a strip whose bottom side rises by 10⁻⁹ is no parameter line and
        // gets a curve on the surface there; the area stays within the change of its corner.
        let mut general = World::new();
        let slanted = corners(&[(-0.5, 0.0), (0.5, 1e-9), (0.5, height), (-0.5, height)]);
        let (body, face) = sheet(&mut general, cylinder, &[slanted], Facing::Outward);
        assert_eq!(
            general
                .body(body)
                .edges()
                .filter(|e| matches!(e.curve(), Curve::Surface(_)))
                .count(),
            1
        );
        assert!((general.body(body).area(1e-9).expect("converges") - r * height).abs() < 1e-8);
        on_surface(&general, face);
    }

    #[test]
    fn a_face_inward_runs_its_loop_the_other_way_and_points_against_the_surface() {
        let mut world = World::new();
        let cylinder = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), 2.0));
        let strip = corners(&[(0.0, 0.0), (1.0, 0.0), (1.0, 3.0), (0.0, 3.0)]);
        let (_, outward) = sheet(
            &mut world,
            cylinder.clone(),
            std::slice::from_ref(&strip),
            Facing::Outward,
        );
        let (_, inward) = sheet(&mut world, cylinder, &[strip], Facing::Inward);
        let at = Vec2::new(0.5, 1.5);
        let (o, i) = (world.face(outward), world.face(inward));
        assert!(o.normal(at).dot(i.normal(at)) < -0.99, "opposite normals");
        assert_eq!(i.classify(at), Containment::Inside, "the same region");
        assert_eq!(i.classify(Vec2::new(2.0, 1.5)), Containment::Outside);
    }

    #[test]
    fn a_band_of_a_blend_surface_lies_between_its_contact_curves() {
        // A blend of radius 1 between the planes y = 0 (normal −y) and z = 10 (normal +z) along their common edge
        // x ∈ [0, 10]: procedural, u the parameter of the edge, v the place on the cross section; the contacts lie a
        // quarter turn apart, at ±π/4 about the shoulder.
        let top = Surface::Plane(Plane::new(frame(Vec3::new(0.0, 0.0, 10.0), Vec3::Z)));
        let front = Surface::Plane(Plane::new(frame(Vec3::ZERO, -Vec3::Y)));
        let edge = Curve::Line(pm_geometry::Line::new(Vec3::new(0.0, 0.0, 10.0), Vec3::X));
        let start = edge.eval(0.0);
        let seed = |s: &Surface| s.uv_of(start, Vec2::ZERO).expect("analytic");
        let blend = BlendSurface::new(
            BlendSupport::Surface(front.clone(), NormalSide::Negative),
            BlendSupport::Surface(top.clone(), NormalSide::Negative),
            Arc::new(BlendSection::Circular(Law::Constant(1.0))),
            edge,
            0.0,
            10.0,
            BlendStart::Edge([seed(&front), seed(&top)]),
        )
        .expect("a cross section everywhere");
        let surface = Surface::Blend(Arc::new(blend));
        let quarter = FRAC_PI_2 / 2.0;
        let band = corners(&[(0.0, -quarter), (10.0, -quarter), (10.0, quarter), (0.0, quarter)]);
        let mut world = World::new();
        let (body, face) = sheet(&mut world, surface, &[band], Facing::Outward);
        // A quarter of a cylinder of radius 1 and length 10.
        let area = world.body(body).area(1e-9).expect("converges");
        assert!((area - 10.0 * FRAC_PI_2).abs() < 1e-5, "{area}");
        on_surface(&world, face);
    }

    #[test]
    fn a_polygon_around_a_whole_period_closes_on_itself() {
        let mut world = World::new();
        let cylinder = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), 2.0));
        let around = corners(&[(0.0, 0.0), (TAU, 0.0), (TAU, 1.0), (0.0, 1.0)]);
        assert_eq!(
            world.surface_sheet(cylinder, &[around], Facing::Outward, name(1), name(2)),
            Err(SheetError::CornersCoincide {
                first: (0, 0),
                second: (0, 1)
            })
        );
        assert_eq!(world.bodies().live(), 0, "nothing is created");
    }

    #[test]
    #[should_panic(expected = "lies in the domain of the surface")]
    fn a_corner_beyond_the_domain_is_a_bug() {
        let sphere = Surface::Sphere(Sphere::new(frame(Vec3::ZERO, Vec3::Z), 2.0));
        let beyond = corners(&[(0.0, 0.0), (1.0, 0.0), (1.0, 2.0)]);
        let _ = World::new().surface_sheet(sphere, &[beyond], Facing::Outward, name(1), name(2));
    }

    #[test]
    #[should_panic(expected = "lies on no pole of the surface")]
    fn a_corner_on_a_pole_is_a_bug() {
        let sphere = Surface::Sphere(Sphere::new(frame(Vec3::ZERO, Vec3::Z), 2.0));
        let to_pole = corners(&[(0.0, 0.0), (1.0, 0.0), (1.0, FRAC_PI_2)]);
        let _ = World::new().surface_sheet(sphere, &[to_pole], Facing::Outward, name(1), name(2));
    }

    #[test]
    fn a_circle_of_a_torus_is_a_side_with_the_parameter_of_the_surface() {
        // The parameter line of a torus at constant v is a circle about its axis, its parameter the angle u: a side
        // from u = 1 to u = 0 runs against it.
        let torus = Surface::Torus(pm_geometry::Torus::new(frame(Vec3::ZERO, Vec3::Z), 5.0, 1.0));
        let side = Side::between(&torus, Vec2::new(1.0, 0.5), Vec2::new(0.0, 0.5));
        assert!(matches!(side.curve, Curve::Circle(_)));
        assert_eq!((side.t0, side.t1, side.direction), (0.0, 1.0, Direction::Against));
        for t in [0.0, 0.25, 1.0] {
            let uv = side.pcurve.eval(t);
            assert!(side.curve.eval(t).dist(torus.eval(uv.x, uv.y)) < 1e-12);
        }
    }
}
