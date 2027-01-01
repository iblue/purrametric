//! Tests of the sweep of a profile that keeps its direction: the volume by the principle of Cavalieri, the area of the
//! profile times the height of the path, the surfaces of the side faces, what the joints of the path leave between
//! them, the sheets of curves along paths the profile or the path crosses one way, and the failures.

use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometry::{
    ChainPiece, Continuity, ContinuityTolerances, Curve, CurveChain, CurveEval, Ellipse, Frame, KnotVector, NurbsCurve,
    Surface, SurfaceEval,
};
use pm_naming::Token;
use pm_numerics::{Vec3, sin, sqrt};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, Closedness, Direction, World};

use crate::curve_sweep_tests::{Sheets, closed, curves, polyline};
use crate::prelude::*;
use crate::sweep_tests::{arc, assert_volume, by_cell, checked, polygon, straight};
use crate::tests::{circle, entity, name, segment, sheet};
use crate::{ProfileContour, ProfileLoop, ProfileSegment, SweepError, SweepPath};

/// The path of `pieces` along which the profile keeps its direction.
fn kept(pieces: Vec<ChainPiece>, closed: bool) -> SweepPath {
    SweepPath::kept(CurveChain::new(pieces, closed)).expect("curves with their spines")
}

/// The Bezier curve of `points` as a curve.
fn bezier(points: &[Vec3]) -> Curve {
    Curve::Nurbs(Arc::new(NurbsCurve::bezier(points.to_vec()).expect("regular")))
}

/// The Bezier curve of `points` as a piece of a path.
fn spline(points: &[Vec3]) -> ChainPiece {
    ChainPiece::new(bezier(points), 0.0, 1.0, false)
}

/// The segment `n` of a profile along `curve` over [t0, t1].
fn along(curve: Curve, (t0, t1): (f64, f64), n: u32) -> ProfileSegment {
    ProfileSegment {
        curve,
        t0,
        t1,
        direction: Direction::Along,
        name: entity(n),
    }
}

/// The rectangle of 4 by 2 about the origin in the ground plane.
fn rectangle() -> ProfileLoop {
    polygon(&[
        Vec3::new(-2.0, -1.0, 0.0),
        Vec3::new(2.0, -1.0, 0.0),
        Vec3::new(2.0, 1.0, 0.0),
        Vec3::new(-2.0, 1.0, 0.0),
    ])
}

/// A solid swept along a path, checked.
struct Solid {
    world: World,
    body: BodyId,
    volume: f64,
    faces: usize,
}

/// Sweeps the face of `profile` along `path` and checks the result.
fn solid(profile: &[ProfileLoop], path: &SweepPath) -> Result<Solid, SweepError> {
    let mut world = World::new();
    let sheet = sheet(&mut world, profile);
    let body = world.sweep(sheet, path, name(Token::Body, 2), by_cell)?;
    assert!(!world.body(body).crosses_itself());
    let (volume, faces) = checked(&mut world, sheet, body);
    Ok(Solid {
        world,
        body,
        volume,
        faces,
    })
}

/// Sweeps the contours `contours` in the ground plane along `path` and checks the sheets.
fn sheets(contours: &[ProfileContour], path: &SweepPath) -> Result<Sheets, SweepError> {
    let mut world = World::new();
    let profile = curves(&mut world, contours);
    let bodies = world.sweep_curves(&profile, path, name(Token::Body, 2), by_cell)?;
    for &body in &bodies {
        assert!(!world.body(body).crosses_itself());
    }
    Ok(Sheets::checked(world, profile, bodies))
}

/// The kinds of the surfaces of the faces of `body`, sorted.
fn kinds(world: &World, body: BodyId) -> Vec<&'static str> {
    let mut kinds: Vec<_> = world
        .body(body)
        .faces()
        .map(|f| match f.surface() {
            Surface::Plane(_) => "plane",
            Surface::Cylinder(_) => "cylinder",
            Surface::Extrusion(_) => "extrusion",
            Surface::Nurbs(_) => "nurbs",
            Surface::Subd(_) => "subd",
            Surface::Sweep(_) => "sweep",
            _ => "other",
        })
        .collect();
    kinds.sort_unstable();
    kinds
}

#[test]
fn a_rectangle_keeps_its_section_along_a_line_and_an_arc_between_planes_and_cylinders() {
    // Up by 5, then an arc of radius 4 that leans over to +x by 60 degrees: it rises by 4 · sin 60°.
    let up = straight(Vec3::ZERO, Vec3::new(0.0, 0.0, 5.0));
    let bend = arc(Vec3::new(4.0, 0.0, 5.0), Vec3::Y, Vec3::new(0.0, 0.0, 5.0), PI / 3.0);
    let height = 5.0 + 4.0 * (sqrt(3.0) / 2.0);
    let swept = solid(&[rectangle()], &kept(vec![up, bend], false)).expect("a solid");
    assert_volume(swept.volume, 8.0 * height);
    assert_eq!(swept.faces, 2 + 2 * 4);
    // The edges across the plane of the path sweep cylinders, those along it stay in planes.
    assert_eq!(
        kinds(&swept.world, swept.body),
        [vec!["cylinder"; 2], vec!["plane"; 8]].concat()
    );
    // The end lies parallel to the start, moved by the path.
    let body = swept.world.body(swept.body);
    let top = body
        .faces()
        .map(|f| f.normal(f.uv_box().center()).z)
        .filter(|z| (z - 1.0).abs() < 1e-12)
        .count();
    assert_eq!(top, 1);
    // Only the four copies between the line and the arc, which go on tangentially, are smooth.
    assert_eq!(body.edges().filter(|e| e.is_smooth()).count(), 4);
}

#[test]
fn a_corner_of_the_path_leaves_the_profile_as_it_is_and_an_edge_without_a_mitre() {
    let corners = [Vec3::ZERO, Vec3::new(0.0, 0.0, 6.0), Vec3::new(5.0, 3.0, 10.0)];
    let path = kept(
        vec![straight(corners[0], corners[1]), straight(corners[1], corners[2])],
        false,
    );
    let swept = solid(&[rectangle(), circle(Vec3::ZERO, 0.5, Direction::Against)], &path).expect("a solid");
    assert_volume(swept.volume, (8.0 - PI * 0.25) * 10.0);
    let body = swept.world.body(swept.body);
    assert_eq!(body.edges().filter(|e| e.is_smooth()).count(), 0);
    // The five copies at the corner lie at its height, whole.
    let copies: Vec<_> = body
        .edges()
        .filter(|e| {
            let at = |t: f64| (e.curve().eval(t).z - 6.0).abs() < 1e-12;
            at(e.t0()) && at(e.t1()) && at((e.t0() + e.t1()) / 2.0)
        })
        .collect();
    assert_eq!(copies.len(), 5);
    // A curve next to a corner, which a profile that turns with the path cannot take.
    let bend = arc(corners[1] + Vec3::X * 4.0, Vec3::Y, corners[1], 1.0);
    let lean = straight(Vec3::new(-3.0, 0.0, 2.0), corners[1]);
    let swept = solid(&[rectangle()], &kept(vec![lean, bend], false)).expect("a corner beside an arc");
    assert_volume(swept.volume, 8.0 * (4.0 + 4.0 * sin(1.0)));
}

#[test]
fn two_splines_sweep_a_nurbs_surface_with_the_sums_of_their_control_points() {
    let side = [
        Vec3::new(2.0, -1.0, 0.0),
        Vec3::new(3.0, 0.0, 0.0),
        Vec3::new(2.0, 1.0, 0.0),
    ];
    let profile = ProfileLoop {
        segments: vec![
            along(bezier(&side), (0.0, 1.0), 1),
            segment(side[2], Vec3::new(-2.0, 0.0, 0.0), 2),
            segment(Vec3::new(-2.0, 0.0, 0.0), side[0], 3),
        ],
        corners: vec![side[0], side[2], Vec3::new(-2.0, 0.0, 0.0)],
    };
    let way = [
        Vec3::ZERO,
        Vec3::new(0.0, 0.0, 2.0),
        Vec3::new(1.0, 2.0, 4.0),
        Vec3::new(-1.0, 3.0, 7.0),
    ];
    // The triangle of base 2 and height 4 and two thirds of the triangle of the control points of the side.
    let area = 4.0 + 2.0 / 3.0;
    let swept = solid(std::slice::from_ref(&profile), &kept(vec![spline(&way)], false)).expect("a solid");
    assert_volume(swept.volume, area * 7.0);
    assert_eq!(
        kinds(&swept.world, swept.body),
        ["extrusion", "extrusion", "nurbs", "plane", "plane"]
    );
    let surface = swept
        .world
        .body(swept.body)
        .faces()
        .find_map(|f| match f.surface() {
            Surface::Nurbs(s) => Some(Arc::clone(s)),
            _ => None,
        })
        .expect("the side of the two splines");
    assert!(surface.weights().is_empty(), "polynomial");
    assert_eq!(surface.points().len(), side.len() * way.len());
    for (i, c) in side.iter().enumerate() {
        for (j, p) in way.iter().enumerate() {
            assert!(surface.points()[i * way.len() + j].dist(*c + *p) < 1e-14);
        }
    }
    // Run against its parameter the path gives the mirror of the way: down from where it starts.
    let back = ChainPiece::new(bezier(&way), 0.0, 1.0, true);
    let swept = solid(&[profile], &kept(vec![back], false)).expect("a solid below the profile");
    assert_volume(swept.volume, area * 7.0);
}

#[test]
fn conics_sweep_their_exact_translational_surface() {
    // A circle along an arc and along half an ellipse less its ends: sums of conics, no NURBS and no torus.
    let bend = arc(Vec3::new(5.0, 0.0, 0.0), Vec3::Y, Vec3::ZERO, 1.2);
    let frame = Frame::new(Vec3::ZERO, -Vec3::Y, Vec3::X).expect("not parallel");
    let ellipse = Curve::Ellipse(Ellipse::new(frame, 6.0, 3.0));
    let start = ellipse.eval(-1.2);
    let oval = ChainPiece::new(ellipse.clone(), -1.2, 1.2, false);
    for (path, height) in [(bend, 5.0 * sin(1.2)), (oval, ellipse.eval(1.2).z - start.z)] {
        let swept = solid(
            &[circle(Vec3::ZERO, 1.0, Direction::Along)],
            &kept(vec![path.clone()], false),
        )
        .expect("a solid");
        assert_volume(swept.volume, PI * height.abs());
        assert_eq!(kinds(&swept.world, swept.body), ["plane", "plane", "sweep"]);
        let side = swept
            .world
            .body(swept.body)
            .faces()
            .find(|f| matches!(f.surface(), Surface::Sweep(_)))
            .expect("the side");
        for (u, v) in [(0.3, 0.1), (4.0, 0.7), (2.0, 1.1)] {
            let point = side.surface().eval(u, v);
            let moved = path.curve.eval(v) - path.start();
            let from = Vec3::new(point.x - moved.x, point.y - moved.y, point.z - moved.z);
            assert!((from.length() - 1.0).abs() < 1e-12 && from.z.abs() < 1e-12, "{from:?}");
        }
    }
}

/// The corner of a part drawn for surfaces of class A: its outline in the ground plane from a point on one wall (x = 0)
/// over a rounding by a quintic to a point on the other (y = 0), 21.25, 13.5 and 6.7 mm from the corner, and the way it
/// goes up: straight to 23.7, over a quintic with ends of zero curvature to 25.9 and along a ramp to 62. The way moves
/// the front along y.
struct Front {
    outline: Vec<Vec3>,
    way: Vec<ChainPiece>,
}

/// The far ends of the walls of [`front`] from the corner, in mm: 76.93 along y and 130.45 along x.
const WALLS: (f64, f64) = (76.93043105099178, 130.44722975285485);

fn front() -> Front {
    let steps = [21.25, 13.5, 6.7];
    let outline = steps
        .iter()
        .map(|&s| Vec3::new(0.0, -s, 0.0))
        .chain(steps.iter().rev().map(|&s| Vec3::new(s, 0.0, 0.0)))
        .collect();
    let bend = [
        (0.0, 23.7),
        (0.0, 24.21),
        (0.0, 24.7),
        (0.217488354521205, 25.206636917436512),
        (0.572719333572483, 25.544143882582812),
        (0.947263061689913, 25.9),
    ]
    .map(|(y, z)| Vec3::new(0.0, y, z));
    let last = bend[5];
    let ramp = straight(last, Vec3::new(0.0, 38.94303698058522, 62.0));
    let way = vec![straight(Vec3::ZERO, bend[0]), spline(&bend), ramp];
    Front { outline, way }
}

#[test]
fn a_front_of_class_a_meets_with_equal_curvatures_at_every_joint() {
    let Front { outline, way } = front();
    let (start, end) = (Vec3::new(0.0, -WALLS.0, 0.0), Vec3::new(WALLS.1, 0.0, 0.0));
    let contour = ProfileContour {
        segments: vec![
            segment(start, outline[0], 1),
            along(bezier(&outline), (0.0, 1.0), 2),
            segment(outline[5], end, 3),
        ],
        corners: vec![start, outline[0], outline[5], end],
        ends: Some([entity(4), entity(5)]),
    };
    let swept = sheets(&[contour], &kept(way, false)).expect("a sheet");
    assert_eq!(swept.bodies.len(), 1);
    assert_eq!(swept.counts(0).0, 9);
    let body = swept.world.body(swept.bodies[0]);
    // The wall along the way is flat over its bend, the other wall and the rounding are what one curve sweeps along a
    // line, and the rounding over the bend is a net of 6 by 6 points.
    let kinds = kinds(&swept.world, swept.bodies[0]);
    assert_eq!(kinds, [vec!["extrusion"; 3], vec!["nurbs"], vec!["plane"; 5]].concat());
    let inner: Vec<_> = body.edges().filter(|e| e.data().lane_count() == 2).collect();
    assert_eq!(inner.len(), 12);
    let tolerances = ContinuityTolerances {
        gap: 1e-9,
        angle: 1e-9,
        curvature: 1e-6,
        rate: 1.0,
    };
    let ids: Vec<_> = inner.iter().map(|e| e.id()).collect();
    for edge in swept.world.continuity(&ids, Continuity::G2, &tolerances, 32) {
        let edge = edge.expect("converges");
        for sample in &edge.samples {
            let [a, b] = sample.curvatures.expect("no pole");
            assert!(sample.gap < 1e-11, "a gap of {}", sample.gap);
            assert!(sample.angle < 1e-11, "an angle of {}", sample.angle);
            assert!((a.abs() - b.abs()).abs() < 1e-9, "curvatures {a} and {b}");
        }
    }
    assert!(inner.iter().all(|e| e.is_smooth()));
}

#[test]
fn the_block_behind_a_front_of_class_a_has_the_volume_of_its_outline_times_its_height() {
    let Front { outline, way } = front();
    let corners = [
        Vec3::new(0.0, -WALLS.0, 0.0),
        Vec3::new(WALLS.1, 0.0, 0.0),
        Vec3::new(WALLS.1, -WALLS.0, 0.0),
    ];
    // Clockwise along the outline: run back for a loop that turns counterclockwise.
    let back: Vec<Vec3> = outline.iter().rev().copied().collect();
    let profile = ProfileLoop {
        segments: vec![
            segment(corners[0], corners[2], 1),
            segment(corners[2], corners[1], 2),
            segment(corners[1], back[0], 3),
            along(bezier(&back), (0.0, 1.0), 4),
            segment(back[5], corners[0], 5),
        ],
        corners: vec![corners[0], corners[2], corners[1], back[0], back[5]],
    };
    // What the rounding takes from the corner: the area between the walls and the quintic, ½ ∮ (x dy − y dx) in closed
    // form over its Bernstein coefficients.
    let binomial = |n: u32, k: u32| (0..k).fold(1.0, |b, i| b * f64::from(n - i) / f64::from(i + 1));
    let mut cut = 0.0;
    for i in 0..6u32 {
        for j in 0..5u32 {
            let (p, d) = (outline[i as usize], outline[j as usize + 1] - outline[j as usize]);
            let share = binomial(5, i) * binomial(4, j) / (binomial(9, i + j) * 10.0);
            cut += 0.5 * share * 5.0 * (p.x * d.y - p.y * d.x);
        }
    }
    let area = WALLS.0 * WALLS.1 - cut.abs();
    let swept = solid(&[profile], &kept(way, false)).expect("a solid");
    assert_volume(swept.volume, area * 62.0);
    assert_eq!(swept.faces, 2 + 3 * 5);
}

#[test]
fn a_closed_contour_sweeps_a_tube_without_caps() {
    let bend = arc(Vec3::new(5.0, 0.0, 0.0), Vec3::Y, Vec3::ZERO, 1.0);
    let ring = closed(&circle(Vec3::ZERO, 1.0, Direction::Along));
    let swept = sheets(&[ring], &kept(vec![bend], false)).expect("a tube");
    assert_eq!(swept.counts(0).0, 1);
    assert_eq!(swept.closedness(0), Closedness::Open);
}

#[test]
fn a_contour_that_crosses_the_plane_of_the_path_takes_an_arch_and_a_closed_path() {
    // The line along y, bent aside once, over half a circle in the plane y = 0: the path starts and ends along the
    // normal of the ground and turns back towards it, the line crosses the plane of the path throughout.
    let line = polyline(&[Vec3::ZERO, Vec3::new(0.0, 4.0, 0.0), Vec3::new(1.0, 7.0, 0.0)]);
    let arch = arc(Vec3::new(3.0, 0.0, 0.0), Vec3::Y, Vec3::ZERO, PI);
    let swept = sheets(std::slice::from_ref(&line), &kept(vec![arch], false)).expect("a vault");
    assert_eq!(swept.counts(0).0, 2);
    // Half a circle, closed by a line on the ground: a tube, its corners at the ends of the arc.
    let arch = arc(Vec3::new(3.0, 0.0, 0.0), Vec3::Y, Vec3::ZERO, PI);
    let floor = straight(Vec3::new(6.0, 0.0, 0.0), Vec3::ZERO);
    let straight_line = polyline(&[Vec3::ZERO, Vec3::new(0.0, 4.0, 0.0)]);
    let tube = sheets(std::slice::from_ref(&straight_line), &kept(vec![arch, floor], true)).expect("a tube");
    assert_eq!(tube.counts(0), (2, 6, 4, 4));
    assert_volume(tube.area(0), 4.0 * (3.0 * PI + 6.0));
    // One closed segment: a cylinder without a seam, and beside the bend an extrusion of the circle along the slant.
    let round = arc(Vec3::new(3.0, 0.0, 0.0), Vec3::Y, Vec3::ZERO, TAU);
    let pipe = sheets(&[straight_line], &kept(vec![round.clone()], true)).expect("a pipe");
    assert_eq!(kinds(&pipe.world, pipe.bodies[0]), ["cylinder"]);
    assert_volume(pipe.area(0), 4.0 * 6.0 * PI);
    let bent = sheets(&[line], &kept(vec![round], true)).expect("a bent pipe");
    assert_eq!(bent.counts(0).0, 2);
    // A path that rises and then runs level, along the plane of the profile, is no exception.
    let up = straight(Vec3::ZERO, Vec3::new(0.0, 0.0, 3.0));
    let over = arc(Vec3::new(2.0, 0.0, 3.0), Vec3::Y, Vec3::new(0.0, 0.0, 3.0), FRAC_PI_2);
    let level = straight(Vec3::new(2.0, 0.0, 5.0), Vec3::new(8.0, 0.0, 5.0));
    let wall = polyline(&[Vec3::ZERO, Vec3::new(0.0, 4.0, 0.0)]);
    let hood = sheets(&[wall], &kept(vec![up, over, level], false)).expect("a hood");
    assert_volume(hood.area(0), 4.0 * (3.0 + PI + 6.0));
}

#[test]
fn a_twist_and_the_directions_mean_nothing_and_a_straight_path_sweeps_as_it_does_turning() {
    let way = [Vec3::ZERO, Vec3::new(0.0, 0.0, 2.0), Vec3::new(1.0, 2.0, 4.0)];
    let plain = kept(vec![spline(&way)], false);
    let twisted = SweepPath {
        twist: 1.0,
        directions: vec![Some(Vec3::X)],
        ..plain.clone()
    };
    let faces = |path: &SweepPath| {
        let swept = solid(&[rectangle()], path).expect("a solid");
        let mut surfaces: Vec<_> = swept
            .world
            .body(swept.body)
            .faces()
            .map(|f| f.surface().clone())
            .collect();
        surfaces.sort_by_key(|s| s.to_string());
        surfaces
    };
    assert_eq!(faces(&plain), faces(&twisted));
    let line = vec![straight(Vec3::ZERO, Vec3::new(1.0, 0.0, 5.0))];
    let turning = SweepPath::planar(CurveChain::new(line.clone(), false), Vec3::Y, 0.0).expect("a line");
    assert_eq!(faces(&kept(line, false)), faces(&turning));
}

#[test]
fn a_path_cut_open_or_in_pieces_keeps_the_direction() {
    let bend = arc(Vec3::new(5.0, 0.0, 0.0), Vec3::Y, Vec3::ZERO, 1.0);
    let up = straight(bend.end(), bend.end() + Vec3::new(1.0, 1.0, 3.0));
    let path = kept(vec![bend, up], false);
    let whole = solid(&[rectangle()], &path).expect("a solid").volume;
    let mut sum = 0.0;
    for piece in path.pieces().expect("pieces") {
        assert_eq!(piece.path.orientation, path.orientation);
        // A place on the path moves the profile and does not turn it.
        assert!(piece.place.apply_vector(Vec3::X).dist(Vec3::X) < 1e-15);
        sum += solid(&[rectangle()], &piece.path).expect("a piece").volume;
    }
    assert_volume(sum, whole);
}

/// The failure of the sweep of the face of the rectangle.
fn failure(pieces: Vec<ChainPiece>, closed: bool) -> SweepError {
    solid(&[rectangle()], &kept(pieces, closed)).err().expect("no solid")
}

#[test]
fn a_solid_fails_where_the_path_runs_along_the_plane_of_the_profile_or_turns_back() {
    let top = Vec3::new(0.0, 0.0, 5.0);
    let up = straight(Vec3::ZERO, top);
    // A quarter of a circle ends level, a third turns down beyond it.
    let over = |angle: f64| arc(top + Vec3::X * 3.0, Vec3::Y, top, angle);
    assert_eq!(
        failure(vec![up.clone(), over(FRAC_PI_2)], false),
        SweepError::AlongProfile(1)
    );
    assert_eq!(
        failure(vec![up.clone(), over(TAU / 3.0)], false),
        SweepError::AlongProfile(1)
    );
    // A corner that goes level, one that goes down, and one that goes back the way it came.
    let to = |x: f64, z: f64| straight(top, Vec3::new(x, 0.0, z));
    assert_eq!(
        failure(vec![up.clone(), to(4.0, 5.0)], false),
        SweepError::AlongProfile(1)
    );
    assert_eq!(failure(vec![up.clone(), to(4.0, 2.0)], false), SweepError::Reverses(1));
    assert_eq!(failure(vec![up, to(0.0, 2.0)], false), SweepError::PathCorner(1));
    // A closed path comes back to the height it left.
    let round = arc(Vec3::new(3.0, 0.0, 0.0), Vec3::Y, Vec3::ZERO, TAU);
    assert_eq!(failure(vec![round], true), SweepError::ClosedPath);
    // Closed by straight pieces, none of which runs along the ground.
    let corners = [Vec3::ZERO, Vec3::new(4.0, 0.0, 5.0), Vec3::new(1.0, 0.0, 8.0)];
    let around = (0..3).map(|k| straight(corners[k], corners[(k + 1) % 3])).collect();
    assert_eq!(failure(around, true), SweepError::ClosedPath);
    // Too short a way up.
    assert!(matches!(
        failure(
            vec![spline(&[
                Vec3::ZERO,
                Vec3::new(0.0, 0.0, 1e-7),
                Vec3::new(0.0, 1e-7, 2e-7)
            ])],
            false
        ),
        SweepError::TooShort(_)
    ));
}

#[test]
fn a_sheet_fails_where_neither_crosses_the_plane_of_the_other_one_way() {
    let arch = || arc(Vec3::new(3.0, 0.0, 0.0), Vec3::Y, Vec3::ZERO, PI);
    // A contour that runs along the plane of the arch, one that turns back across it, and a closed one.
    let level = polyline(&[Vec3::ZERO, Vec3::new(4.0, 0.0, 0.0)]);
    let back = polyline(&[Vec3::ZERO, Vec3::new(1.0, 4.0, 0.0), Vec3::new(2.0, 1.0, 0.0)]);
    let ring = closed(&circle(Vec3::ZERO, 1.0, Direction::Along));
    for contour in [level, back, ring] {
        assert_eq!(
            sheets(&[contour], &kept(vec![arch()], false)).err(),
            Some(SweepError::AlongProfile(0))
        );
    }
    // A path in its plane that crosses itself, with a contour across it.
    let across = polyline(&[Vec3::ZERO, Vec3::new(0.0, 4.0, 0.0)]);
    let looped = spline(&[
        Vec3::ZERO,
        Vec3::new(10.0, 0.0, 8.0),
        Vec3::new(-6.0, 0.0, 8.0),
        Vec3::new(4.0, 0.0, 0.0),
    ]);
    assert_eq!(
        sheets(std::slice::from_ref(&across), &kept(vec![looped], false)).err(),
        Some(SweepError::MeetsItself(0, 0))
    );
    let triangle = vec![
        straight(Vec3::ZERO, Vec3::new(4.0, 0.0, 4.0)),
        straight(Vec3::new(4.0, 0.0, 4.0), Vec3::new(0.0, 0.0, 4.0)),
        straight(Vec3::new(0.0, 0.0, 4.0), Vec3::new(4.0, 0.0, 0.0)),
    ];
    assert_eq!(
        sheets(&[across], &kept(triangle, false)).err(),
        Some(SweepError::MeetsItself(0, 2))
    );
    // A contour that crosses itself, along any path.
    let bow = polyline(&[
        Vec3::ZERO,
        Vec3::new(2.0, 2.0, 0.0),
        Vec3::new(2.0, 0.0, 0.0),
        Vec3::new(0.0, 2.0, 0.0),
    ]);
    let up = spline(&[Vec3::ZERO, Vec3::new(0.0, 0.0, 2.0), Vec3::new(1.0, 2.0, 4.0)]);
    assert!(matches!(
        sheets(&[bow], &kept(vec![up], false)).err(),
        Some(SweepError::CrossesItself(..))
    ));
}

#[test]
fn a_part_of_a_spline_sweeps_the_net_of_that_part_and_a_closed_spline_a_ring() {
    // The knots of the path reach beyond the segment to a place where it runs level: only the segment counts.
    let knots = Arc::new(KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("clamped"));
    let points = vec![Vec3::ZERO, Vec3::new(0.0, 0.0, 6.0), Vec3::new(6.0, 0.0, 6.0)];
    let curve = Curve::Nurbs(Arc::new(NurbsCurve::new(knots, points, Vec::new()).expect("regular")));
    let half = ChainPiece::new(curve.clone(), 0.0, 0.5, false);
    let side = [
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(1.0, 1.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
    ];
    let profile = ProfileLoop {
        segments: vec![
            along(bezier(&side), (0.0, 1.0), 1),
            segment(side[2], Vec3::ZERO, 2),
            segment(Vec3::ZERO, side[0], 3),
        ],
        corners: vec![side[0], side[2], Vec3::ZERO],
    };
    let swept = solid(std::slice::from_ref(&profile), &kept(vec![half], false)).expect("a solid");
    assert_volume(swept.volume, 5.0 / 6.0 * curve.eval(0.5).z);
    assert!(kinds(&swept.world, swept.body).contains(&"nurbs"));
    let whole = ChainPiece::new(curve, 0.0, 1.0, false);
    assert_eq!(
        solid(&[profile], &kept(vec![whole], false)).err(),
        Some(SweepError::AlongProfile(0))
    );
}
