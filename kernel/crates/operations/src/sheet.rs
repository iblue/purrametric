//! The sheet of a polygon in the parameter plane of a surface: one face on any surface, bounded by straight lines in
//! (u, v). Tests and tools build bounded pieces of surfaces with it, e.g. to intersect two faces in isolation, as the
//! kernel intersects them inside a boolean or a blend, where the loops bound the search. And the loops around a box of
//! the parameter plane ([`Outline`]), which on a surface that closes on itself are rings, or none.

use std::cmp::Ordering;

use pm_geometry::{Curve, Line2, PCurve, ParameterAxis, Surface, SurfaceEval, covers_period};
use pm_naming::Name;
use pm_numerics::{Box2, LINEAR_RESOLUTION, Vec2, Vec3, compare_exact, larger_exact, smaller_exact};
use pm_topology::{BodyId, BodyKind, Direction, Facing, LaneSpec, LoopSpec, VertexId, World};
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
        let along = check(&surface, loops);
        let points: Vec<Vec<Vec3>> = loops
            .iter()
            .map(|corners| corners.iter().map(|c| surface.eval(c.x, c.y)).collect())
            .collect();
        coincident(&points, &along)?;
        let sheet = world.add_body(BodyKind::Sheet, body);
        let shell = world.add_shell(sheet);
        let specs = loops
            .iter()
            .zip(points.iter().zip(&along))
            .map(|(corners, (points, along))| polygon(world, &surface, corners, points, along, facing))
            .collect();
        world.add_face(shell, surface, facing, face, None, specs);
        Ok(sheet)
    })
}

/// The loop of a face `facing` on `surface` inside the polygon of the corners `corners`, with its new edges and
/// vertices. `points` are the corners in space; `along` tells per side whether it runs along a pole ([`check`]).
fn polygon(
    world: &mut World,
    surface: &Surface,
    corners: &[Vec2],
    points: &[Vec3],
    along: &[bool],
    facing: Facing,
) -> LoopSpec {
    let n = corners.len();
    // A corner after a side along a pole is the vertex of the corner before: the side is one point. The walk starts at
    // a corner after a side that is none (one is, see `check`).
    let start = (0..n)
        .find(|&k| !along[(k + n - 1) % n])
        .expect("a loop runs along poles in part only, checked");
    let mut vertices = vec![None; n];
    for step in 0..n {
        let (k, before) = ((start + step) % n, (start + step + n - 1) % n);
        vertices[k] = if step > 0 && along[before] {
            vertices[before]
        } else {
            Some(world.add_vertex(points[k], None, None))
        };
    }
    let vertices: Vec<_> = vertices
        .into_iter()
        .map(|v| v.expect("every corner has its vertex after the walk"))
        .collect();
    // The region lies left of the polygon in (u, v); a face `Inward` runs its loops the other way, so that it lies left
    // of them seen from its own normal.
    let order: Vec<usize> = match facing {
        Facing::Outward => (0..n).collect(),
        Facing::Inward => (0..n).rev().collect(),
    };
    // The side from corner i to the next along the polygon, whichever way the loop runs.
    let pole_side = |i: usize, j: usize| if (i + 1) % n == j { along[i] } else { along[j] };
    let lanes = (0..n)
        .filter(|&k| !pole_side(order[k], order[(k + 1) % n]))
        .map(|k| {
            let (i, j) = (order[k], order[(k + 1) % n]);
            Side::between(surface, corners[i], corners[j]).lane(world, Some([vertices[i], vertices[j]]))
        })
        .collect();
    LoopSpec { lanes }
}

/// The loops of a face that covers a box of the parameter plane of its surface.
#[derive(Clone, Debug)]
pub(crate) enum Outline {
    /// The box covers a period of the surface in no direction: the loop around it.
    Around(LoopSpec),
    /// It covers a period along the axis: the ring that bounds the face from below across it, and the one that bounds
    /// it from above, none where the surface closes there at a pole.
    Rings(ParameterAxis, [Option<LoopSpec>; 2]),
    /// It covers a period in both directions, where nothing bounds a face.
    Closed,
}

impl Outline {
    /// The outline of the box `region` for a face `facing` on `surface`, with its new edges and vertices. A side of the
    /// box along a pole of the surface is a point, and none of its edges.
    ///
    /// # Preconditions
    /// `region` is finite, has a width in both directions and lies in the domain of the surface.
    ///
    /// # Errors
    /// [`SheetError::CornersCoincide`] where two of its corners do in space, but not at a pole: it is narrower than the
    /// linear resolution, or that much short of a period. Nothing is added then.
    ///
    /// # Cost
    /// The four corners and the test for a pole at each; up to four edges.
    pub(crate) fn of(
        world: &mut World,
        surface: &Surface,
        region: Box2,
        facing: Facing,
    ) -> Result<Outline, SheetError> {
        let (min, max) = (region.min, region.max);
        let (period_u, period_v) = surface.periods();
        let covers = |axis: ParameterAxis, period: Option<f64>| {
            period.filter(|&period| covers_period(min.component(axis.index()), max.component(axis.index()), period))
        };
        let (axis, period) = match (covers(ParameterAxis::U, period_u), covers(ParameterAxis::V, period_v)) {
            (Some(_), Some(_)) => return Ok(Outline::Closed),
            (Some(period), None) => (ParameterAxis::U, period),
            (None, Some(period)) => (ParameterAxis::V, period),
            (None, None) => {
                let corners = [min, Vec2::new(max.x, min.y), max, Vec2::new(min.x, max.y)].to_vec();
                let points: Vec<Vec3> = corners.iter().map(|c| surface.eval(c.x, c.y)).collect();
                let along = check(surface, std::slice::from_ref(&corners));
                coincident(std::slice::from_ref(&points), &along)?;
                return Ok(Outline::Around(polygon(
                    world, surface, &corners, &points, &along[0], facing,
                )));
            }
        };
        let (along, across) = (axis.index(), axis.other().index());
        let rings = [(min, true), (max, false)].map(|(end, below)| {
            let from = min.with_component(across, end.component(across));
            if surface.pole_axis(from, LINEAR_RESOLUTION) == Some(axis) {
                return None;
            }
            let to = from.with_component(along, from.component(along) + period);
            // With the box on its left the ring below it runs along u, and against v; an inward face runs it the other
            // way.
            let forward = (below == (axis == ParameterAxis::U)) == (facing == Facing::Outward);
            let (a, b) = if forward { (from, to) } else { (to, from) };
            Some(LoopSpec {
                lanes: vec![Side::between(surface, a, b).lane(world, None)],
            })
        });
        Ok(Outline::Rings(axis, rings))
    }
}

/// The preconditions that can be checked at the corners: every loop has at least [`MIN_CORNERS`] corners, each in
/// the domain of the surface; a corner on a pole has a side along that pole ([`along_pole`]) to its neighbour before or
/// after it, and no loop runs along poles only. Returns per loop and side (from the corner to the next one, the last to
/// the first) whether the side runs along a pole. With the side along the pole, the face reaches the pole over the
/// range of that side, as a face up to the apex of a cone or the pole of a sphere does.
fn check(surface: &Surface, loops: &[Vec<Vec2>]) -> Vec<Vec<bool>> {
    assert!(!loops.is_empty(), "a sheet has an outer loop");
    loops
        .iter()
        .enumerate()
        .map(|(l, corners)| {
            let n = corners.len();
            assert!(
                n >= MIN_CORNERS,
                "a polygon has at least {MIN_CORNERS} corners, loop {l} has {n}"
            );
            for &c in corners {
                assert!(
                    c.is_finite() && !surface.domain(Box2::from_point(c)).range.is_empty(),
                    "the corner {c:?} of loop {l} lies in the domain of the surface"
                );
            }
            let along: Vec<bool> = (0..n)
                .map(|k| along_pole(surface, corners[k], corners[(k + 1) % n]))
                .collect();
            for (k, &c) in corners.iter().enumerate() {
                assert!(
                    !surface.is_pole(c, LINEAR_RESOLUTION) || along[k] || along[(k + n - 1) % n],
                    "the corner {c:?} of loop {l} lies on a pole of the surface only with a side along it"
                );
            }
            assert!(!along.iter().all(|&a| a), "loop {l} runs along poles only");
            along
        })
        .collect()
}

/// True if the side from `a` to `b` runs along a pole of `surface`: both corners lie on the same pole within the
/// linear resolution ([`Surface::pole_axis`]) and the side is the parameter line along it, of constant value across it
/// as given. The side is then one point in space, the move of the loop along the pole, and no edge.
///
/// # Cost
/// Two tests for a pole.
fn along_pole(surface: &Surface, a: Vec2, b: Vec2) -> bool {
    let Some(axis) = surface.pole_axis(a, LINEAR_RESOLUTION) else {
        return false;
    };
    let across = axis.other().index();
    surface.pole_axis(b, LINEAR_RESOLUTION) == Some(axis)
        && compare_exact(
            a.component(across),
            b.component(across),
            "coordinates of corners as given, of which a side along a pole has two equal",
        ) == Ordering::Equal
}

/// The first two corners that lie within the linear resolution of each other in space, in the order of the loops
/// and corners, but those joined by sides along a pole (`along`, per loop and side, see [`check`]), which are one
/// vertex.
///
/// # Cost
/// O(corners²), without allocation.
fn coincident(points: &[Vec<Vec3>], along: &[Vec<bool>]) -> Result<(), SheetError> {
    let all = || {
        points
            .iter()
            .enumerate()
            .flat_map(|(l, ps)| ps.iter().enumerate().map(move |(i, &p)| ((l, i), p)))
    };
    // Corners of one loop joined by a run of sides along a pole, either way round.
    let joined = |(l, i): (usize, usize), (m, j): (usize, usize)| {
        let n = points[l].len();
        let run = |from: usize, to: usize| {
            let mut k = from;
            while along[l][k] {
                k = (k + 1) % n;
                if k == to {
                    return true;
                }
                if k == from {
                    return false;
                }
            }
            false
        };
        l == m && (run(i, j) || run(j, i))
    };
    for (k, (first, p)) in all().enumerate() {
        if let Some((second, _)) = all()
            .skip(k + 1)
            .find(|&(c, q)| p.coincides(q, LINEAR_RESOLUTION) && !joined(first, c))
        {
            return Err(SheetError::CornersCoincide { first, second });
        }
    }
    Ok(())
}

/// A side of a polygon as an edge: its curve over [t0, t1], the direction in which the loop runs through it, and its
/// curve in the parameter plane with the parameter of the curve.
pub(crate) struct Side {
    pub(crate) curve: Curve,
    pub(crate) t0: f64,
    pub(crate) t1: f64,
    pub(crate) direction: Direction,
    pub(crate) pcurve: PCurve,
}

impl Side {
    /// The side from `a` to `b` in (u, v). A side of constant v or u is the parameter line of the surface through it
    /// ([`pm_geometry::SurfaceEval::parameter_line`]), whose parameter is that of the surface, so that its curve in the
    /// parameter plane is the line of constant v or u with the same parameter; a line or a circle on the analytic
    /// surfaces. Every other side is the line from `a` to `b` in the parameter plane with the arc length in (u, v) as
    /// its parameter, in space its image: on a plane a line, otherwise a curve on the surface.
    pub(crate) fn between(surface: &Surface, a: Vec2, b: Vec2) -> Side {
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
        // The line has the speed 1, so its image on a plane keeps its parameter, as a curve on the surface does.
        Side {
            curve: pcurve.curve_on(surface).0,
            t0: 0.0,
            t1: length,
            direction: Direction::Along,
            pcurve,
        }
    }

    /// The lane along the side, on a new edge between `ends`, the vertices where the lane starts and ends; a ring edge
    /// without them, for a side that closes on itself.
    pub(crate) fn lane(self, world: &mut World, ends: Option<[VertexId; 2]>) -> LaneSpec {
        let (start, end) = match ends {
            Some([a, b]) => {
                let (start, end) = self.direction.ordered(a, b);
                (Some(start), Some(end))
            }
            None => (None, None),
        };
        LaneSpec {
            edge: world.add_edge(self.curve, self.t0, self.t1, start, end, None, None),
            direction: self.direction,
            pcurve: self.pcurve,
        }
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, TAU};
    use std::sync::Arc;

    use pm_analysis::DeepCheckError;
    use pm_analysis::prelude::*;
    use pm_face_algorithms::Containment;
    use pm_face_algorithms::prelude::*;
    use pm_geometric_algorithms::prelude::*;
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
            Arc::new(BlendSection::circular(Law::Constant(1.0))),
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
    #[should_panic(expected = "lies on a pole of the surface only with a side along it")]
    fn a_corner_on_a_pole_without_a_side_along_it_is_a_bug() {
        let sphere = Surface::Sphere(Sphere::new(frame(Vec3::ZERO, Vec3::Z), 2.0));
        let to_pole = corners(&[(0.0, 0.0), (1.0, 0.0), (1.0, FRAC_PI_2)]);
        let _ = World::new().surface_sheet(sphere, &[to_pole], Facing::Outward, name(1), name(2));
    }

    #[test]
    fn a_lune_of_a_sphere_moves_along_both_poles_without_an_edge() {
        // From the south pole to the north pole between the meridians u = 0 and u = 1: the sides along the poles are
        // one point each, no edge; the two meridians meet in a vertex at each pole. The area of the lune is 2 r² Δu.
        let r = 2.0;
        let mut world = World::new();
        let sphere = Surface::Sphere(Sphere::new(frame(Vec3::ZERO, Vec3::Z), r));
        let lune = corners(&[(0.0, -FRAC_PI_2), (1.0, -FRAC_PI_2), (1.0, FRAC_PI_2), (0.0, FRAC_PI_2)]);
        let (body, face) = sheet(&mut world, sphere, &[lune], Facing::Outward);
        let b = world.body(body);
        assert_eq!((b.edges().count(), b.vertices().count()), (2, 2));
        assert!((b.area(1e-9).expect("converges") - 2.0 * r * r).abs() < 1e-8);
        on_surface(&world, face);
        assert_eq!(world.face(face).classify(Vec2::new(0.5, 0.0)), Containment::Inside);
        assert_eq!(world.face(face).classify(Vec2::new(2.0, 0.0)), Containment::Outside);
    }

    #[test]
    fn a_sector_of_a_cone_reaches_its_apex_by_a_side_along_it() {
        // The sector of the cone from its apex to v = 2 between u = 0 and u = 2: the generators meet at the apex in one
        // vertex, the side along the apex is no edge. Its area is ½ · Δu · sin α · v².
        let half_angle = 0.5;
        let mut world = World::new();
        let cone = Surface::Cone(pm_geometry::Cone::new(frame(Vec3::ZERO, Vec3::Z), 0.0, half_angle));
        let sector = corners(&[(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)]);
        let (body, face) = sheet(&mut world, cone, &[sector], Facing::Outward);
        let b = world.body(body);
        assert_eq!((b.edges().count(), b.vertices().count()), (3, 3));
        let expected = 0.5 * 2.0 * pm_numerics::sin(half_angle) * 4.0;
        assert!((b.area(1e-9).expect("converges") - expected).abs() < 1e-8);
        on_surface(&world, face);
    }

    /// The sheet over the box from `min` to `max` of `surface`, inside its [`Outline`], checked like [`sheet`], with
    /// the number of its loops and its area.
    fn covering(surface: Surface, min: (f64, f64), max: (f64, f64), facing: Facing) -> (usize, f64) {
        let mut world = World::new();
        let region = Box2::new(Vec2::new(min.0, min.1), Vec2::new(max.0, max.1));
        let loops = match Outline::of(&mut world, &surface, region, facing).expect("an outline") {
            Outline::Around(around) => vec![around],
            Outline::Rings(_, rings) => rings.into_iter().flatten().collect(),
            Outline::Closed => Vec::new(),
        };
        let body = world.add_body(BodyKind::Sheet, name(2));
        let shell = world.add_shell(body);
        let face = world.add_face(shell, surface, facing, name(1), None, loops);
        let errors = world.deep_check(Some(body));
        assert!(
            errors
                .iter()
                .all(|e| matches!(e, DeepCheckError::Topology(CheckError::Unnamed { .. }))),
            "valid: {errors:?}"
        );
        on_surface(&world, face);
        let area = world.body(body).area(1e-9).expect("converges");
        (world.face(face).loops().count(), area)
    }

    #[test]
    fn the_outline_of_a_box_is_a_loop_around_it() {
        let plane = Surface::Plane(Plane::new(frame(Vec3::ZERO, Vec3::Z)));
        for facing in [Facing::Outward, Facing::Inward] {
            let (loops, area) = covering(plane.clone(), (-1.0, 2.0), (3.0, 5.0), facing);
            assert_eq!(loops, 1);
            assert!((area - 12.0).abs() < 1e-9, "{area}");
        }
        // Half of a cylinder covers no period.
        let cylinder = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), 2.0));
        let (loops, area) = covering(cylinder, (-1.0, 0.0), (1.0, 5.0), Facing::Outward);
        assert_eq!(loops, 1);
        assert!((area - 20.0).abs() < 1e-8, "{area}");
    }

    #[test]
    fn the_outline_of_a_box_over_a_period_is_two_rings_and_none_at_a_pole() {
        let r = 2.0;
        for facing in [Facing::Outward, Facing::Inward] {
            // Around a cylinder the rings at both ends of the box; the whole turn begins anywhere.
            let cylinder = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), r));
            let (loops, area) = covering(cylinder, (1.0, 0.0), (1.0 + TAU, 5.0), facing);
            assert_eq!(loops, 2);
            assert!((area - TAU * r * 5.0).abs() < 1e-7, "{area}");
            // A half of a sphere closes at its pole; all of it has no edge.
            let sphere = Surface::Sphere(Sphere::new(frame(Vec3::ZERO, Vec3::Z), r));
            let (loops, area) = covering(sphere.clone(), (0.0, 0.0), (TAU, FRAC_PI_2), facing);
            assert_eq!(loops, 1);
            assert!((area - TAU * r * r).abs() < 1e-7, "{area}");
            let (loops, area) = covering(sphere, (0.0, -FRAC_PI_2), (TAU, FRAC_PI_2), facing);
            assert_eq!(loops, 0);
            assert!((area - 2.0 * TAU * r * r).abs() < 1e-7, "{area}");
        }
    }

    #[test]
    fn the_outline_of_a_box_on_a_torus_goes_by_the_periods_it_covers() {
        // A torus of the radii 5 and 1: a piece of its tube between two circles around the tube, a band around its
        // axis, and all of it.
        let torus = Surface::Torus(pm_geometry::Torus::new(frame(Vec3::ZERO, Vec3::Z), 5.0, 1.0));
        let whole = TAU * TAU * 5.0;
        for facing in [Facing::Outward, Facing::Inward] {
            let (loops, area) = covering(torus.clone(), (0.0, 0.0), (1.0, TAU), facing);
            assert_eq!(loops, 2);
            assert!((area - whole / TAU).abs() < 1e-7, "{area}");
            // The half of the tube away from the axis: 2π · (5π + 2).
            let (loops, area) = covering(torus.clone(), (0.0, -FRAC_PI_2), (TAU, FRAC_PI_2), facing);
            assert_eq!(loops, 2);
            assert!((area - (whole / 2.0 + 2.0 * TAU)).abs() < 1e-7, "{area}");
            let (loops, area) = covering(torus.clone(), (0.0, 0.0), (TAU, TAU), facing);
            assert_eq!(loops, 0);
            assert!((area - whole).abs() < 1e-7, "{area}");
        }
    }

    #[test]
    fn a_box_almost_a_period_wide_has_no_outline() {
        let mut world = World::new();
        let cylinder = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), 2.0));
        let region = Box2::new(Vec2::ZERO, Vec2::new(TAU - 1e-6, 1.0));
        let found = Outline::of(&mut world, &cylinder, region, Facing::Outward);
        assert!(matches!(found, Err(SheetError::CornersCoincide { .. })), "{found:?}");
        assert_eq!(world.edges().live(), 0, "nothing is added");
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
