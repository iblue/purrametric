//! The round primitives: Disc, Cylinder, Cone, Sphere, Quadball and Torus.

use std::collections::BTreeSet;
use std::f64::consts::TAU;

use pm_geometry::{Frame, SurfaceEval};
use pm_numerics::{Comparison, LINEAR_RESOLUTION, Vec3, classify, cos, sin, sqrt};

use crate::cage::Cage;
use crate::complex::{Complex, SubdFaces};
use crate::curve_test_support::{arc, line};
use crate::error::{CageError, Parameter};
use crate::ids::{FaceIndex, VertexIndex};
use crate::ops::centre::Centre;
use crate::ops::disc_net::DiscNet;
use crate::ops_surface_tests::limit_points;
use crate::ops_test_support::{fails, snapshot};
use crate::sharpness::Sharpness;
use crate::{
    CageOp, Caps, ConeParameters, CylinderParameters, DiscParameters, FACES_PER_DIRECTION_MAX, NoGeometry,
    POLE_FACES_MAX, PipeEnd, PipeParameters, QuadballParameters, SphereParameters, TIP_FACES_MAX, TorusParameters,
};

fn built(op: CageOp) -> Cage {
    let applied = Cage::new().apply(&op, &NoGeometry).expect("the primitive is made");
    assert_eq!(applied.cage.check(), Ok(()));
    assert_eq!(
        applied.selection.faces.len(),
        applied.cage.face_count(),
        "the faces are selected"
    );
    applied.cage
}

/// The surface of a cage as a complex; the conversion succeeds.
fn surface_of(cage: &Cage) -> Complex {
    let layout = cage.layout(SubdFaces::Merged).expect("a primitive has a layout");
    layout.surface(&cage.positions()).expect("a primitive has a surface")
}

/// The Euler characteristic of the cage: V − E + F.
fn characteristic(cage: &Cage) -> i64 {
    cage.vertex_count() as i64 - cage.edge_count() as i64 + cage.face_count() as i64
}

/// The valence of every vertex of the cage.
fn valences(cage: &Cage) -> Vec<usize> {
    let topology = cage.topology();
    (0..topology.vertex_count())
        .map(|v| topology.valence(VertexIndex::from_at(v)))
        .collect()
}

/// A grid over each Face with the prescribed count along each parameter.
/// On a periodic wall include all the angular knots. Skipping entire spans
/// can visit only the interpolation sites of the original radial profile.
fn samples(complex: &Complex, steps: usize) -> Vec<Vec3> {
    let mut points = Vec::new();
    for face in complex.faces() {
        let range = face.surface.knot_range();
        let [a, b] = [face.surface.u_knots(), face.surface.v_knots()];
        let [nu, nv] = match (a.is_periodic(), b.is_periodic()) {
            (true, false) => [steps.max(a.intervals().count()), steps],
            (false, true) => [steps, steps.max(b.intervals().count())],
            _ => [steps, steps],
        };
        for i in 0..=nu {
            for j in 0..=nv {
                let u = range.min.x + (range.max.x - range.min.x) * i as f64 / nu as f64;
                let v = range.min.y + (range.max.y - range.min.y) * j as f64 / nv as f64;
                points.push(face.surface.eval(u, v));
            }
        }
    }
    points
}

/// Points along the sharp edges of the complex (the boundary and the creases of the surface): `steps` + 1 per edge.
fn along_sharp_edges(complex: &Complex, steps: usize) -> Vec<Vec3> {
    let mut points = Vec::new();
    for edge in complex.edges().iter().filter(|edge| edge.sharp) {
        for i in 0..=steps {
            let t = edge.range.lo() + (edge.range.hi() - edge.range.lo()) * i as f64 / steps as f64;
            points.push(edge.curve.eval(t));
        }
    }
    points
}

/// The most a function of points is away from zero.
fn worst(points: &[Vec3], distance: impl Fn(Vec3) -> f64) -> f64 {
    points.iter().map(|&p| distance(p).abs()).fold(0.0, f64::max)
}

fn rho(p: Vec3) -> f64 {
    sqrt(p.x * p.x + p.y * p.y)
}

/// The distance of a point from the surface of a solid of revolution about the z axis whose outline is the segment from
/// (`radii[0]`, 0) to (`radii[1]`, `height`), closed by discs at the ends that are capped.
fn from_revolution(p: Vec3, radii: [f64; 2], height: f64, caps: Caps) -> f64 {
    let (r, z) = (rho(p), p.z);
    let (a, b) = (Vec3::new(radii[0], 0.0, 0.0), Vec3::new(radii[1], 0.0, height));
    let outline = |from: Vec3, to: Vec3| {
        let d = to - from;
        let t = ((Vec3::new(r, 0.0, z) - from).dot(d) / d.dot(d)).clamp(0.0, 1.0);
        (Vec3::new(r, 0.0, z) - (from + d * t)).length()
    };
    let mut best = outline(a, b);
    if caps.bottom {
        best = best.min(outline(Vec3::ZERO, a));
    }
    if caps.top {
        best = best.min(outline(Vec3::new(0.0, 0.0, height), b));
    }
    best
}

fn from_torus(p: Vec3, major: f64, minor: f64) -> f64 {
    let r = rho(p);
    sqrt((r - major) * (r - major) + p.z * p.z) - minor
}

const BOTH: Caps = Caps {
    bottom: true,
    top: true,
};
const NONE: Caps = Caps {
    bottom: false,
    top: false,
};

fn disc(around: u32, inner: f64, rings: u32) -> CageOp {
    CageOp::Disc(DiscParameters {
        frame: Frame::WORLD,
        radius: 10.0,
        inner_radius: inner,
        faces_around: around,
        rings,
    })
}

fn cylinder(around: u32, along: u32, caps: Caps, cap_rings: u32) -> CageOp {
    CageOp::Cylinder(CylinderParameters {
        frame: Frame::WORLD,
        radius: 10.0,
        height: 25.0,
        faces: [around, along],
        caps,
        cap_rings,
    })
}

fn cone(radii: [f64; 2], around: u32, along: u32, caps: Caps) -> CageOp {
    CageOp::Cone(ConeParameters {
        frame: Frame::WORLD,
        radii,
        height: 25.0,
        faces: [around, along],
        caps,
        cap_rings: 2,
    })
}

fn sphere(around: u32, along: u32) -> CageOp {
    CageOp::Sphere(SphereParameters {
        frame: Frame::WORLD,
        radius: 10.0,
        faces: [around, along],
    })
}

fn quadball(faces: u32) -> CageOp {
    CageOp::Quadball(QuadballParameters {
        frame: Frame::WORLD,
        radius: 10.0,
        faces,
    })
}

fn torus(around: u32, tube: u32) -> CageOp {
    CageOp::Torus(TorusParameters {
        frame: Frame::WORLD,
        major_radius: 20.0,
        minor_radius: 5.0,
        faces: [around, tube],
    })
}

/// How far the middle of a span of the cubic spline through the vertices of a ring of `m` vertices on the circle of radius
/// `r` lies inside the circle: the cage ring has the radius R · 6 / (4 + 2 cos α) for α = 2π / m, and the spline at the
/// middle of a span is (P₋₁ + 23 P₀ + 23 P₁ + P₂) / 48 of four consecutive vertices, a point at the radius
/// R_cage (cos(3α/2) + 23 cos(α/2)) / 24 in the direction between the middle two.
fn spline_sag(r: f64, m: usize) -> f64 {
    let alpha = TAU / m as f64;
    r - cage_radius(r, m) * (cos(1.5 * alpha) + 23.0 * cos(0.5 * alpha)) / 24.0
}

/// The radius of the cage ring that puts the limit points of a ring of `m` vertices on the circle of radius `r`.
fn cage_radius(r: f64, m: usize) -> f64 {
    r * 6.0 / (4.0 + 2.0 * cos(TAU / m as f64))
}

// ----------------------------------------------------------------------------------------------------------------
// The measured deviations: how far the surface between the limit points lies from the nominal shape, at the counts the
// tests use, over a grid of 9 × 9 points per face of the complex and 41 points along every sharp edge. Each constant is
// the measured value rounded up in the third digit, in millimetres for the radius 10 (the torus: the minor radius 5); a
// change of the rules of the surface or of the placement changes them and must be looked at.

/// Disc of 16 faces around with 2 rings: the boundary curve is the cubic spline through the 16 limit points on the circle,
/// which lies inside the circle between them: at the middle of a span by [`spline_sag`].
const DISC_DEVIATION: f64 = 6.5e-4;
/// Disc of 16 faces around with a hole of radius 4 and 2 rings: the greatest distance of the two boundary circles from the
/// circles.
const DISC_HOLE_DEVIATION: f64 = 6.5e-4;
/// Cylinder of 16 faces around, 4 along, capped at both ends with 2 rings, radius 10 and height 25.
const CYLINDER_DEVIATION: f64 = 6.5e-4;
/// Truncated cone of radii 10 and 4 and height 25 with 16 faces around, 4 along, capped with 2 rings.
const CONE_DEVIATION: f64 = 5.8e-4;
/// Cone with a tip of base radius 10 and height 25, 16 faces around, 4 along: the frames of the fan at the tip.
const CONE_TIP_DEVIATION: f64 = 2.1e-2;
/// Sphere of radius 10 with 16 faces around and 8 bands: the largest deviation is near the poles.
const SPHERE_DEVIATION: f64 = 2.7e-2;
/// Quadball of radius 10 with 4 faces per side.
const QUADBALL_DEVIATION: f64 = 2.2e-2;
/// Quadball of radius 10 with 1 face per side: a cube, all caps.
const CUBE_DEVIATION: f64 = 3.1e-1;
/// Torus of radii 20 and 5 with 24 faces around the axis and 12 around the tube.
const TORUS_DEVIATION: f64 = 1.1e-3;

/// The measured deviation is the pinned one, to within 10 %: not above it, and not far below it, which would mean the
/// surface got better without anybody looking.
#[track_caller]
pub(crate) fn assert_pinned(measured: f64, pinned: f64) {
    assert!(
        measured <= pinned && measured >= pinned * 0.9,
        "the measured deviation is {measured:.4e}, pinned {pinned:.4e}"
    );
}

/// What every primitive satisfies: it converts, its complex has the characteristic of its cage, every limit point lies on
/// the nominal shape within the linear resolution, and a closed one has positive volume.
#[track_caller]
fn assert_sound(cage: &Cage, shape: impl Fn(Vec3) -> f64, closed: bool) -> Complex {
    let complex = surface_of(cage);
    assert_eq!(
        complex.euler_characteristic(),
        characteristic(cage),
        "the characteristic"
    );
    let off = limit_points(cage).iter().map(|&p| shape(p).abs()).fold(0.0, f64::max);
    assert!(off <= LINEAR_RESOLUTION, "a limit point lies {off:e} off the shape");
    if closed {
        assert!(cage.signed_volume() > 0.0, "a closed primitive faces outward");
    }
    complex
}

/// The cage radius of every vertex of the ring at `z` (the vertices of the cage with the height `z`) is the closed form.
#[track_caller]
fn assert_ring_radius(cage: &Cage, z: f64, around: usize, radius: f64) {
    let expected = cage_radius(radius, around);
    let ring: Vec<Vec3> = cage
        .positions()
        .into_iter()
        .filter(|p| (p.z - z).abs() < 0.5 && rho(*p) > radius * 0.9)
        .collect();
    assert_eq!(ring.len(), around, "the vertices of the ring at the height {z}");
    for p in ring {
        assert!(
            (rho(p) - expected).abs() < 10.0 * LINEAR_RESOLUTION,
            "the cage radius {} is not R · 6 / (4 + 2 cos(2π / m)) = {expected}",
            rho(p)
        );
    }
}

#[test]
fn a_disc_has_a_grid_in_the_middle_with_valences_three_and_four_and_faces_along_its_axis() {
    for (around, rings) in [(4, 1), (6, 2), (8, 1), (12, 3), (16, 2), (30, 2), (64, 4)] {
        let cage = built(disc(around, 0.0, rings));
        let (p, q) = (around as usize / 4, around as usize / 2 - around as usize / 4);
        assert_eq!(cage.face_count(), p * q + rings as usize * around as usize, "{around}");
        assert_eq!(characteristic(&cage), 1, "a disc: {around}");
        let valences = valences(&cage);
        assert!(valences.iter().all(|&v| v == 3 || v == 4), "{around}: {valences:?}");
        // The four corners of the grid and the vertices of the outer circle, a boundary, have valence 3.
        assert_eq!(
            valences.iter().filter(|&&v| v == 3).count(),
            4 + around as usize,
            "{around}"
        );
        let topology = cage.topology();
        for f in 0..topology.face_count() {
            let normal = cage.face_normal(FaceIndex::from_at(f)).expect("a face with an area");
            assert!(
                normal.z > 0.5,
                "the face {f} of the disc of {around} faces around faces along +z: {normal:?}"
            );
        }
        assert_sound(&cage, |p| p.z, false);
    }
}

/// The counts of faces around every test of the odd rule runs: the smallest ring, every count up to 9 (both parities and
/// the squares and the rectangles of the grid), and the default of the tools.
const AROUND_COUNTS: [u32; 8] = [3, 4, 5, 6, 7, 8, 9, 16];

/// The sides of the centre grid of a disc of `around` faces around, or none for the ring of 3 whose middle is a triangle:
/// p + q = ⌊around / 2⌋ with sides that differ by at most one.
fn grid_of(around: usize) -> Option<(usize, usize)> {
    (around >= 4).then(|| (around / 4, around / 2 - around / 4))
}

/// The faces, vertices and edges of a disc of `around` faces around and `rings` rings, counted from its construction: the
/// middle (a grid of p × q quads, or a triangle), and per ring `around` faces, `around` vertices and `around` edges
/// around plus `around` edges across.
fn disc_counts(around: usize, rings: usize) -> (usize, usize, usize) {
    let (faces, vertices, edges) = match grid_of(around) {
        Some((p, q)) => (p * q, (p + 1) * (q + 1), p * (q + 1) + q * (p + 1)),
        None => (1, 3, 3),
    };
    (
        faces + rings * around,
        vertices + rings * around,
        edges + rings * 2 * around,
    )
}

/// The reflection of a point about the line through the origin at the angle `axis` from the x axis, in the plane z = const.
fn reflected(p: Vec3, axis: f64) -> Vec3 {
    let (c, s) = (cos(2.0 * axis), sin(2.0 * axis));
    Vec3::new(c * p.x + s * p.y, s * p.x - c * p.y, p.z)
}

/// The line every disc is symmetric about, as its angle from the x axis: the x axis, which runs through the apex of an
/// odd ring and the middle of the base of its triangle, and through the middle of the right side of the grid of an even one.
const AXIS: f64 = 0.0;

/// Every point of `points` has its mirror image about `axis` among them, within a micrometre.
#[track_caller]
fn assert_symmetric(points: &[Vec3], axis: f64, what: &str) {
    for &p in points {
        let mirror = reflected(p, axis);
        assert!(
            points.iter().any(|&q| q.dist(mirror) < 1.0e-6),
            "{what}: the point {p:?} has no mirror image about the axis at {axis}"
        );
    }
}

#[test]
fn a_disc_of_any_count_has_the_elements_the_rule_gives_and_is_a_surface_in_its_plane() {
    for around in AROUND_COUNTS {
        for rings in [1, 2] {
            let n = around as usize;
            let cage = built(disc(around, 0.0, rings));
            let (faces, vertices, edges) = disc_counts(n, rings as usize);
            assert_eq!(cage.face_count(), faces, "{around} faces around, {rings} rings: faces");
            assert_eq!(
                cage.vertex_count(),
                vertices,
                "{around} faces around, {rings} rings: vertices"
            );
            assert_eq!(cage.edge_count(), edges, "{around} faces around, {rings} rings: edges");
            assert_eq!(characteristic(&cage), 1, "a disc: {around}");
            let topology = cage.topology();
            let complex = assert_sound(&cage, |p| p.z, false);
            // The surface faces along +z everywhere (the cage of a ring of 3, 5 or 7 faces with two rings folds over its
            // grid, the surface does not).
            for face in complex.faces() {
                let range = face.surface.knot_range();
                for i in 0..=4 {
                    for j in 0..=4 {
                        let u = range.min.x + (range.max.x - range.min.x) * i as f64 / 4.0;
                        let v = range.min.y + (range.max.y - range.min.y) * j as f64 / 4.0;
                        let normal = face.surface.normal(u, v) * if face.reversed { -1.0 } else { 1.0 };
                        assert!(
                            normal.z > 0.5,
                            "{around} faces around: the surface faces along +z: {normal:?}"
                        );
                    }
                }
            }
            assert!(
                worst(&samples(&complex, 4), |p| p.z) < LINEAR_RESOLUTION,
                "{around}: in the plane"
            );
            // A face that is not a quad is the one triangle of an odd ring, or the middle of the ring of 3.
            let not_quads = (0..topology.face_count())
                .filter(|&f| topology.face_sides(FaceIndex::from_at(f)) != 4)
                .count();
            assert_eq!(
                not_quads,
                usize::from(n % 2 == 1),
                "{around}: the faces that are not quads"
            );
        }
    }
}

#[test]
fn the_irregular_vertices_of_a_disc_are_the_corners_of_its_grid_and_the_apex_of_an_odd_ring() {
    for around in AROUND_COUNTS {
        let n = around as usize;
        let cage = built(disc(around, 0.0, 2));
        let topology = cage.topology();
        let inside: Vec<usize> = (0..topology.vertex_count())
            .map(VertexIndex::from_at)
            .filter(|&v| !topology.is_boundary_vertex(v))
            .map(|v| topology.valence(v))
            .collect();
        let count = |valence: usize| inside.iter().filter(|&&v| v == valence).count();
        // Inside the disc every vertex has valence 4 but the corners of the grid (3 each, 4 for the one the apex of the
        // triangle is at), the apex in the middle of a side (5), and the three vertices of the triangle of the ring of 3.
        let (threes, fives) = match (n, n % 2, n % 4) {
            (3, _, _) => (3, 0),
            (_, 0, _) => (4, 0),
            (_, _, 1) => (3, 0),
            _ => (4, 1),
        };
        assert_eq!(count(3), threes, "{around}: valence 3");
        assert_eq!(count(5), fives, "{around}: valence 5");
        assert_eq!(
            inside.iter().filter(|&&v| v > 5).count(),
            0,
            "{around}: no valence above 5"
        );
        // The vertices of the circle are boundary vertices with two faces (valence 3), also at the triangle of an odd
        // ring.
        let rim: Vec<usize> = (0..topology.vertex_count())
            .map(VertexIndex::from_at)
            .filter(|&v| topology.is_boundary_vertex(v))
            .map(|v| topology.valence(v))
            .collect();
        assert_eq!(rim, vec![3; n], "{around}: the circle");
    }
}

#[test]
fn a_disc_is_mirror_symmetric_about_the_line_through_its_apex_for_every_count() {
    for around in AROUND_COUNTS {
        let cage = built(disc(around, 0.0, 2));
        let axis = AXIS;
        assert_symmetric(&cage.positions(), axis, &format!("{around} faces around: the cage"));
        assert_symmetric(
            &limit_points(&cage),
            axis,
            &format!("{around} faces around: the limit points"),
        );
    }
}

#[test]
fn the_boundary_of_a_disc_of_an_odd_count_is_the_circle_whose_cage_has_the_radius_of_the_closed_form() {
    for around in [3, 5, 7, 9, 15, 31] {
        let cage = built(disc(around, 0.0, 2));
        let complex = surface_of(&cage);
        let sag = worst(&along_sharp_edges(&complex, 41), |p| rho(p) - 10.0);
        assert!(
            (sag - spline_sag(10.0, around as usize)).abs() < 1e-5,
            "the boundary of {around} faces around sags by {sag}, the closed form says {}",
            spline_sag(10.0, around as usize)
        );
        let topology = cage.topology();
        let expected = cage_radius(10.0, around as usize);
        let rim: Vec<Vec3> = (0..topology.vertex_count())
            .map(VertexIndex::from_at)
            .filter(|&v| topology.is_boundary_vertex(v))
            .map(|v| cage.position_at(v))
            .collect();
        assert_eq!(rim.len(), around as usize);
        assert!(
            rim.iter()
                .all(|&p| (rho(p) - expected).abs() < 10.0 * LINEAR_RESOLUTION),
            "{around}"
        );
    }
}

#[test]
fn a_capped_cylinder_or_cone_of_any_count_is_closed_symmetric_and_on_its_shape() {
    for around in AROUND_COUNTS {
        let n = around as usize;
        let (cap_faces, _, _) = disc_counts(n, 2);
        for (radii, name) in [
            ([10.0, 10.0], "cylinder"),
            ([10.0, 4.0], "cone"),
            ([10.0, 0.0], "pointed cone"),
        ] {
            let op = match name {
                "cylinder" => cylinder(around, 3, BOTH, 2),
                _ => cone(radii, around, 3, BOTH),
            };
            let cage = built(op);
            let caps = if name == "pointed cone" { 1 } else { 2 };
            assert_eq!(
                cage.face_count(),
                3 * n + caps * cap_faces,
                "{name} of {around} faces around: faces"
            );
            assert_eq!(characteristic(&cage), 2, "{name} of {around}: a sphere");
            let creases = cage.edges().filter(|(_, e)| e.sharpness() == Sharpness::Crease).count();
            assert_eq!(creases, caps * n, "{name} of {around}: the rims");
            assert_sound(&cage, |p| from_revolution(p, radii, 25.0, BOTH), true);
            assert_symmetric(&cage.positions(), AXIS, &format!("{name} of {around} faces around"));
        }
    }
}

#[test]
fn a_cone_with_a_tip_takes_an_odd_count_as_a_fan_with_or_without_a_cap() {
    for around in [3, 5, 7, 9] {
        let open = built(cone([10.0, 0.0], around, 2, NONE));
        let capped = built(cone([10.0, 0.0], around, 2, BOTH));
        let (cap_faces, _, _) = disc_counts(around as usize, 2);
        assert_eq!(open.face_count(), 2 * around as usize, "{around}: a fan and a ring");
        assert_eq!(
            capped.face_count(),
            open.face_count() + cap_faces,
            "{around}: and the cap at the base"
        );
        let tip = capped.vertices().find(|(_, v)| v.is_corner()).expect("the tip");
        let topology = capped.topology();
        let index = topology.vertex_index(tip.0).expect("a vertex");
        assert_eq!(topology.valence(index), around as usize, "{around}: the fan");
    }
}

#[test]
fn the_boundary_of_a_disc_is_the_circle_whose_cage_has_the_radius_of_the_closed_form() {
    for around in [8, 12, 16, 30] {
        let cage = built(disc(around, 0.0, 2));
        let complex = surface_of(&cage);
        // The boundary curve is a cubic spline through the limit points on the circle: it sags between them, most at the
        // middle of a span.
        let sag = worst(&along_sharp_edges(&complex, 41), |p| rho(p) - 10.0);
        assert!(
            (sag - spline_sag(10.0, around as usize)).abs() < 1e-5,
            "the boundary of {around} faces around sags by {sag}, the closed form says {}",
            spline_sag(10.0, around as usize)
        );
        // The vertices of the outer circle are the boundary vertices of the cage.
        let topology = cage.topology();
        let rim: Vec<Vec3> = (0..topology.vertex_count())
            .map(VertexIndex::from_at)
            .filter(|&v| topology.is_boundary_vertex(v))
            .map(|v| cage.position_at(v))
            .collect();
        assert_eq!(rim.len(), around as usize);
        let expected = cage_radius(10.0, around as usize);
        assert!(
            rim.iter()
                .all(|&p| (rho(p) - expected).abs() < 10.0 * LINEAR_RESOLUTION),
            "{around}"
        );
    }
}

#[test]
fn the_deviation_of_a_disc_from_its_circle_is_measured() {
    let complex = surface_of(&built(disc(16, 0.0, 2)));
    let deviation = worst(&along_sharp_edges(&complex, 41), |p| rho(p) - 10.0);
    assert_pinned(deviation, DISC_DEVIATION);
    // The surface stays in the plane of the disc and inside the circle's spline.
    let plane = worst(&samples(&complex, 8), |p| p.z);
    assert!(plane < LINEAR_RESOLUTION, "{plane}");
}

#[test]
fn a_disc_with_a_hole_is_a_ring_of_quads_between_two_circles() {
    let cage = built(disc(16, 4.0, 3));
    assert_eq!(cage.face_count(), 3 * 16);
    assert_eq!(characteristic(&cage), 0, "an annulus");
    assert!(valences(&cage).iter().all(|&v| v == 3 || v == 4));
    let complex = assert_sound(
        &cage,
        |p| {
            // On the plane, and on a circle of the rings: the radii are 4, 6, 8 and 10 in equal steps.
            let r = rho(p);
            [4.0, 6.0, 8.0, 10.0]
                .iter()
                .map(|c| (r - c).abs())
                .fold(f64::INFINITY, f64::min)
                .max(p.z.abs())
        },
        false,
    );
    let circles = worst(&along_sharp_edges(&complex, 41), |p| {
        (rho(p) - 10.0).abs().min((rho(p) - 4.0).abs())
    });
    assert_pinned(circles, DISC_HOLE_DEVIATION);
    // Both boundary rings follow the closed form of the cage radius.
    let topology = cage.topology();
    let mut radii: Vec<f64> = (0..topology.vertex_count())
        .map(VertexIndex::from_at)
        .filter(|&v| topology.is_boundary_vertex(v))
        .map(|v| rho(cage.position_at(v)))
        .collect();
    radii.sort_by(f64::total_cmp);
    assert_eq!(radii.len(), 32);
    for (k, r) in radii.iter().enumerate() {
        let expected = cage_radius(if k < 16 { 4.0 } else { 10.0 }, 16);
        assert!((r - expected).abs() < 10.0 * LINEAR_RESOLUTION, "{r} {expected}");
    }
}

#[test]
fn the_errors_of_a_disc_are_named() {
    let cage = Cage::new();
    let bad = |op: CageOp| fails(&cage, op);
    let with = |f: &dyn Fn(&mut DiscParameters)| {
        let CageOp::Disc(mut parameters) = disc(8, 0.0, 2) else {
            unreachable!("the disc")
        };
        f(&mut parameters);
        CageOp::Disc(parameters)
    };
    assert_eq!(
        bad(with(&|d| d.radius = 0.0)),
        CageError::SizeNotPositive(Parameter::Radius)
    );
    assert_eq!(
        bad(with(&|d| d.radius = f64::NAN)),
        CageError::SizeNotPositive(Parameter::Radius)
    );
    assert_eq!(
        bad(with(&|d| d.inner_radius = -1.0)),
        CageError::ValueOutOfRange(Parameter::InnerRadius)
    );
    assert_eq!(
        bad(with(&|d| d.inner_radius = 10.0)),
        CageError::ValueOutOfRange(Parameter::InnerRadius)
    );
    assert_eq!(
        bad(with(&|d| d.inner_radius = 12.0)),
        CageError::ValueOutOfRange(Parameter::InnerRadius)
    );
    assert_eq!(
        bad(with(&|d| d.inner_radius = f64::NAN)),
        CageError::ValueOutOfRange(Parameter::InnerRadius)
    );
    assert_eq!(
        bad(with(&|d| d.faces_around = 2)),
        CageError::CountOutOfRange(Parameter::FacesAround)
    );
    assert_eq!(
        bad(with(&|d| d.faces_around = FACES_PER_DIRECTION_MAX + 2)),
        CageError::CountOutOfRange(Parameter::FacesAround)
    );
    assert_eq!(
        bad(with(&|d| d.rings = 0)),
        CageError::CountOutOfRange(Parameter::Rings)
    );
    assert_eq!(
        bad(with(&|d| d.rings = FACES_PER_DIRECTION_MAX + 1)),
        CageError::CountOutOfRange(Parameter::Rings)
    );
    // An odd count is fine around a hole, and a hole within the linear resolution of 0 is no hole.
    let odd = Cage::new()
        .apply(&with(&|d| (d.faces_around, d.inner_radius) = (7, 4.0)), &NoGeometry)
        .expect("a ring of 7 faces around a hole");
    assert_eq!(odd.cage.face_count(), 14);
    let none = built(with(&|d| d.inner_radius = LINEAR_RESOLUTION / 2.0));
    assert_eq!(snapshot(&none), snapshot(&built(with(&|d| d.inner_radius = 0.0))));
    let outside = Cage::new().apply(&with(&|d| d.radius = 1.0e7), &NoGeometry);
    assert!(
        matches!(outside, Err(CageError::PositionOutsideModel(_))),
        "{outside:?}"
    );
}

#[test]
fn a_cylinder_tube_has_the_closed_form_radius_and_its_limit_points_on_the_cylinder() {
    for (around, along) in [(3, 1), (8, 2), (12, 3), (32, 5)] {
        let cage = built(cylinder(around, along, NONE, 1));
        assert_eq!(cage.vertex_count(), (around * (along + 1)) as usize);
        assert_eq!(cage.face_count(), (around * along) as usize);
        assert_eq!(characteristic(&cage), 0, "a tube");
        assert!(valences(&cage).iter().all(|&v| v == 4 || v == 3));
        assert_sound(&cage, |p| from_revolution(p, [10.0, 10.0], 25.0, NONE), false);
        for j in 0..=along {
            assert_ring_radius(&cage, 25.0 * f64::from(j) / f64::from(along), around as usize, 10.0);
        }
    }
}

#[test]
fn a_capped_cylinder_is_closed_with_a_crease_between_tube_and_cap() {
    let cage = built(cylinder(16, 4, BOTH, 2));
    let (p, q) = (4usize, 4usize);
    assert_eq!(cage.face_count(), 16 * 4 + 2 * (p * q + 2 * 16));
    assert_eq!(characteristic(&cage), 2, "a sphere");
    let creases: Vec<_> = cage
        .edges()
        .filter(|(_, e)| e.sharpness() == Sharpness::Crease)
        .collect();
    assert_eq!(creases.len(), 32, "the two rims");
    for (_, edge) in creases {
        let [a, b] = edge.vertices().map(|v| cage.vertex(v).position().z);
        assert!(
            (a - b).abs() < 1e-9 && (a.abs() < 1e-9 || (a - 25.0).abs() < 1e-9),
            "a rim edge lies at an end"
        );
    }
    let complex = assert_sound(&cage, |p| from_revolution(p, [10.0, 10.0], 25.0, BOTH), true);
    assert!(complex.components()[0].closed);
    // The rim is the circle of the radius: its crease curves are the sharp edges between tube and cap.
    let rim = worst(&along_sharp_edges(&complex, 41), |p| rho(p) - 10.0);
    assert!((rim - spline_sag(10.0, 16)).abs() < 1e-5, "{rim}");
    // One end capped: a sheet whose other end is a boundary.
    let one = built(cylinder(
        16,
        4,
        Caps {
            bottom: true,
            top: false,
        },
        2,
    ));
    assert_eq!(characteristic(&one), 1, "a disc");
    assert_eq!(valences(&one).len(), one.vertex_count());
    assert_sound(
        &one,
        |p| {
            from_revolution(
                p,
                [10.0, 10.0],
                25.0,
                Caps {
                    bottom: true,
                    top: false,
                },
            )
        },
        false,
    );
    let bottom_faces: Vec<_> = (0..one.topology().face_count())
        .map(|f| cage_face_normal(&one, f))
        .filter(|n| n.z < -0.5)
        .collect();
    assert_eq!(
        bottom_faces.len(),
        4 * 4 + 2 * 16,
        "the cap at the base faces against the axis"
    );
}

fn cage_face_normal(cage: &Cage, face: usize) -> Vec3 {
    cage.face_normal(FaceIndex::from_at(face)).expect("a face with an area")
}

#[test]
fn the_deviation_of_a_cylinder_from_its_nominal_shape_is_measured() {
    let cage = built(cylinder(16, 4, BOTH, 2));
    let standard = surface_of(&cage);
    let compact = cage
        .compact_layout()
        .expect("a capped cylinder has a compact layout")
        .surface(&cage.positions())
        .expect("a capped cylinder has a surface");
    assert!(compact.faces().len() < standard.faces().len());
    for (complex, periodic_walls) in [(&standard, 0), (&compact, 1)] {
        let periodic = complex
            .faces()
            .iter()
            .filter(|f| f.surface.u_knots().is_periodic() || f.surface.v_knots().is_periodic());
        assert_eq!(periodic.count(), periodic_walls);
        assert!(complex.components()[0].closed);
        assert_eq!(complex.euler_characteristic(), characteristic(&cage));
        let deviation = worst(&samples(complex, 8), |p| from_revolution(p, [10.0, 10.0], 25.0, BOTH));
        assert_pinned(deviation, CYLINDER_DEVIATION);
    }
}

#[test]
fn the_errors_of_a_cylinder_are_named() {
    let cage = Cage::new();
    let with = |f: &dyn Fn(&mut CylinderParameters)| {
        let CageOp::Cylinder(mut parameters) = cylinder(8, 2, BOTH, 2) else {
            unreachable!("the cylinder")
        };
        f(&mut parameters);
        CageOp::Cylinder(parameters)
    };
    assert_eq!(
        fails(&cage, with(&|c| c.radius = -1.0)),
        CageError::SizeNotPositive(Parameter::Radius)
    );
    assert_eq!(
        fails(&cage, with(&|c| c.height = 0.0)),
        CageError::SizeNotPositive(Parameter::Height)
    );
    assert_eq!(
        fails(&cage, with(&|c| c.faces[0] = 2)),
        CageError::CountOutOfRange(Parameter::FacesAround)
    );
    assert_eq!(
        fails(&cage, with(&|c| c.faces[1] = 0)),
        CageError::CountOutOfRange(Parameter::FacesAlong)
    );
    assert_eq!(
        fails(&cage, with(&|c| c.cap_rings = 0)),
        CageError::CountOutOfRange(Parameter::Rings)
    );
    // The cap rings do not matter without a cap.
    let open = with(&|c| (c.faces[0], c.caps, c.cap_rings) = (9, NONE, 0));
    assert_eq!(
        Cage::new()
            .apply(&open, &NoGeometry)
            .expect("an open tube")
            .cage
            .face_count(),
        18
    );
}

#[test]
fn a_cone_has_a_corner_at_its_tip_and_a_fan_of_triangles() {
    for (radii, tip_z) in [([10.0, 0.0], 25.0), ([0.0, 10.0], 0.0)] {
        let cage = built(cone(radii, 16, 4, NONE));
        assert_eq!(cage.face_count(), 16 + 3 * 16);
        assert_eq!(characteristic(&cage), 1, "a cone without its base is a disc");
        let corners: Vec<_> = cage.vertices().filter(|(_, v)| v.is_corner()).collect();
        assert_eq!(corners.len(), 1, "the tip");
        let tip = corners[0].1.position();
        assert!(
            tip.dist(Vec3::new(0.0, 0.0, tip_z)) < 1e-9,
            "the tip is its own limit point: {tip:?}"
        );
        let topology = cage.topology();
        let index = topology.vertex_index(corners[0].0).expect("a vertex");
        assert_eq!(topology.valence(index), 16, "a fan of 16 triangles");
        let complex = assert_sound(&cage, |p| from_revolution(p, radii, 25.0, NONE), false);
        assert!(
            complex
                .faces()
                .iter()
                .any(|f| matches!(f.kind, crate::FaceKind::CornerFrame { .. }))
        );
    }
}

#[test]
fn a_cone_capped_at_both_ends_is_closed_and_a_cap_on_a_tip_is_not_made() {
    let truncated = built(cone([10.0, 4.0], 16, 4, BOTH));
    assert_eq!(characteristic(&truncated), 2);
    assert_sound(&truncated, |p| from_revolution(p, [10.0, 4.0], 25.0, BOTH), true);
    let both = built(cone([10.0, 0.0], 16, 4, BOTH));
    let base_only = built(cone(
        [10.0, 0.0],
        16,
        4,
        Caps {
            bottom: true,
            top: false,
        },
    ));
    assert_eq!(snapshot(&both), snapshot(&base_only), "the tip closes its end");
    assert_eq!(characteristic(&both), 2);
    assert_sound(&both, |p| from_revolution(p, [10.0, 0.0], 25.0, BOTH), true);
    // Equal radii are a cylinder.
    assert_eq!(
        snapshot(&built(cone([10.0, 10.0], 16, 4, BOTH)).clone()).faces.len(),
        snapshot(&built(cylinder(16, 4, BOTH, 2))).faces.len()
    );
}

#[test]
fn the_deviation_of_a_cone_from_its_nominal_shape_is_measured() {
    let truncated = built(cone([10.0, 4.0], 16, 4, BOTH));
    let deviation = worst(&samples(&surface_of(&truncated), 8), |p| {
        from_revolution(p, [10.0, 4.0], 25.0, BOTH)
    });
    assert_pinned(deviation, CONE_DEVIATION);
    let tip = built(cone([10.0, 0.0], 16, 4, NONE));
    let deviation = worst(&samples(&surface_of(&tip), 8), |p| {
        from_revolution(p, [10.0, 0.0], 25.0, NONE)
    });
    assert_pinned(deviation, CONE_TIP_DEVIATION);
}

#[test]
fn the_errors_of_a_cone_are_named() {
    let cage = Cage::new();
    let with = |f: &dyn Fn(&mut ConeParameters)| {
        let CageOp::Cone(mut parameters) = cone([10.0, 4.0], 8, 2, BOTH) else {
            unreachable!("the cone")
        };
        f(&mut parameters);
        CageOp::Cone(parameters)
    };
    assert_eq!(
        fails(&cage, with(&|c| c.radii = [0.0, 0.0])),
        CageError::SizeNotPositive(Parameter::Radius)
    );
    assert_eq!(
        fails(&cage, with(&|c| c.radii = [-1.0, 4.0])),
        CageError::SizeNotPositive(Parameter::Radius)
    );
    assert_eq!(
        fails(&cage, with(&|c| c.radii = [10.0, f64::NAN])),
        CageError::SizeNotPositive(Parameter::Radius)
    );
    assert_eq!(
        fails(&cage, with(&|c| c.height = f64::INFINITY)),
        CageError::SizeNotPositive(Parameter::Height)
    );
    assert_eq!(
        fails(&cage, with(&|c| c.faces[0] = 2)),
        CageError::CountOutOfRange(Parameter::FacesAround)
    );
    assert_eq!(
        fails(&cage, with(&|c| c.faces[1] = 0)),
        CageError::CountOutOfRange(Parameter::FacesAlong)
    );
    assert_eq!(
        fails(
            &cage,
            with(&|c| (c.radii, c.faces[0], c.caps) = ([10.0, 0.0], TIP_FACES_MAX + 1, NONE))
        ),
        CageError::CountOutOfRange(Parameter::FacesAround)
    );
    // The most faces around a tip works; the tip is a corner of that many cells.
    let widest = with(&|c| (c.radii, c.faces[0], c.caps) = ([10.0, 0.0], TIP_FACES_MAX, NONE));
    assert!(Cage::new().apply(&widest, &NoGeometry).is_ok());
}

#[test]
fn a_sphere_has_a_pole_at_each_end_and_its_limit_points_on_the_sphere() {
    for (around, bands) in [(3, 2), (4, 2), (5, 3), (16, 8), (POLE_FACES_MAX, 6)] {
        let cage = built(sphere(around, bands));
        let (m, n) = (around as usize, bands as usize);
        assert_eq!(cage.vertex_count(), m * (n - 1) + 2);
        assert_eq!(cage.face_count(), m * n);
        assert_eq!(characteristic(&cage), 2);
        let valences = valences(&cage);
        assert_eq!(
            (valences[0], valences[valences.len() - 1]),
            (m, m),
            "the poles have the faces of the fan around them"
        );
        assert_sound(&cage, |p| p.length() - 10.0, true);
    }
    // The poles are the first and the last vertex, on the axis, at the radius.
    let cage = built(sphere(16, 8));
    let positions = cage.positions();
    let (north, south) = (positions[0], positions[positions.len() - 1]);
    assert!(
        rho(north) < LINEAR_RESOLUTION && north.z > 10.0,
        "the north pole of the cage lies out on the axis: {north:?}"
    );
    assert!(
        rho(south) < LINEAR_RESOLUTION && south.z < -10.0,
        "the south pole of the cage: {south:?}"
    );
}

#[test]
fn the_deviation_of_a_sphere_from_its_nominal_shape_is_measured() {
    let cage = built(sphere(16, 8));
    let deviation = worst(&samples(&surface_of(&cage), 8), |p| p.length() - 10.0);
    assert_pinned(deviation, SPHERE_DEVIATION);
}

#[test]
fn the_errors_of_a_sphere_are_named() {
    let cage = Cage::new();
    let with = |f: &dyn Fn(&mut SphereParameters)| {
        let CageOp::Sphere(mut parameters) = sphere(8, 4) else {
            unreachable!("the sphere")
        };
        f(&mut parameters);
        CageOp::Sphere(parameters)
    };
    assert_eq!(
        fails(&cage, with(&|s| s.radius = 0.0)),
        CageError::SizeNotPositive(Parameter::Radius)
    );
    assert_eq!(
        fails(&cage, with(&|s| s.faces[0] = 2)),
        CageError::CountOutOfRange(Parameter::FacesAround)
    );
    assert_eq!(
        fails(&cage, with(&|s| s.faces[0] = POLE_FACES_MAX + 1)),
        CageError::CountOutOfRange(Parameter::FacesAround)
    );
    assert_eq!(
        fails(&cage, with(&|s| s.faces[1] = 1)),
        CageError::CountOutOfRange(Parameter::FacesAlong)
    );
    assert_eq!(
        fails(&cage, with(&|s| s.faces[1] = FACES_PER_DIRECTION_MAX + 1)),
        CageError::CountOutOfRange(Parameter::FacesAlong)
    );
}

#[test]
fn a_quadball_is_all_quads_with_eight_vertices_of_valence_three() {
    for n in [1u32, 2, 3, 4, 8] {
        let cage = built(quadball(n));
        let n = n as usize;
        assert_eq!(cage.vertex_count(), 6 * n * n + 2);
        assert_eq!(cage.face_count(), 6 * n * n);
        assert_eq!(characteristic(&cage), 2);
        let valences = valences(&cage);
        assert_eq!(valences.iter().filter(|&&v| v == 3).count(), 8, "{n}");
        assert_eq!(valences.iter().filter(|&&v| v == 4).count(), 6 * n * n - 6, "{n}");
        assert_sound(&cage, |p| p.length() - 10.0, true);
        for (_, face) in cage.faces() {
            assert_eq!(face.corners().len(), 4);
        }
    }
}

#[test]
fn the_deviation_of_a_quadball_from_the_sphere_is_measured() {
    let cage = built(quadball(4));
    let deviation = worst(&samples(&surface_of(&cage), 8), |p| p.length() - 10.0);
    assert_pinned(deviation, QUADBALL_DEVIATION);
    let cube = built(quadball(1));
    let deviation = worst(&samples(&surface_of(&cube), 8), |p| p.length() - 10.0);
    assert_pinned(deviation, CUBE_DEVIATION);
}

#[test]
fn the_errors_of_a_quadball_are_named() {
    let cage = Cage::new();
    let with = |f: &dyn Fn(&mut QuadballParameters)| {
        let CageOp::Quadball(mut parameters) = quadball(2) else {
            unreachable!("the quadball")
        };
        f(&mut parameters);
        CageOp::Quadball(parameters)
    };
    assert_eq!(
        fails(&cage, with(&|q| q.radius = -2.0)),
        CageError::SizeNotPositive(Parameter::Radius)
    );
    assert_eq!(
        fails(&cage, with(&|q| q.faces = 0)),
        CageError::CountOutOfRange(Parameter::FacesAround)
    );
    assert_eq!(
        fails(&cage, with(&|q| q.faces = FACES_PER_DIRECTION_MAX + 1)),
        CageError::CountOutOfRange(Parameter::FacesAround)
    );
}

#[test]
fn a_torus_is_one_periodic_face_without_edges() {
    for (around, tube) in [(3, 3), (8, 6), (24, 12), (7, 5)] {
        let cage = built(torus(around, tube));
        let (m, n) = (around as usize, tube as usize);
        assert_eq!(cage.vertex_count(), m * n);
        assert_eq!(cage.face_count(), m * n);
        assert_eq!(characteristic(&cage), 0);
        assert!(valences(&cage).iter().all(|&v| v == 4));
        let complex = assert_sound(&cage, |p| from_torus(p, 20.0, 5.0), true);
        if around >= 4 && tube >= 4 {
            assert_eq!(
                complex.faces().len(),
                1,
                "{around} × {tube}: one Face periodic in both directions"
            );
            assert_eq!(complex.edges().len(), 0);
        }
    }
}

#[test]
fn the_deviation_of_a_torus_from_its_nominal_shape_is_measured() {
    let cage = built(torus(24, 12));
    let deviation = worst(&samples(&surface_of(&cage), 8), |p| from_torus(p, 20.0, 5.0));
    assert_pinned(deviation, TORUS_DEVIATION);
}

#[test]
fn the_errors_of_a_torus_are_named() {
    let cage = Cage::new();
    let with = |f: &dyn Fn(&mut TorusParameters)| {
        let CageOp::Torus(mut parameters) = torus(8, 6) else {
            unreachable!("the torus")
        };
        f(&mut parameters);
        CageOp::Torus(parameters)
    };
    assert_eq!(
        fails(&cage, with(&|t| t.major_radius = 0.0)),
        CageError::SizeNotPositive(Parameter::Radius)
    );
    assert_eq!(
        fails(&cage, with(&|t| t.minor_radius = 0.0)),
        CageError::SizeNotPositive(Parameter::MinorRadius)
    );
    assert_eq!(
        fails(&cage, with(&|t| t.minor_radius = 20.0)),
        CageError::ValueOutOfRange(Parameter::MinorRadius)
    );
    assert_eq!(
        fails(&cage, with(&|t| t.minor_radius = 25.0)),
        CageError::ValueOutOfRange(Parameter::MinorRadius)
    );
    assert_eq!(
        fails(&cage, with(&|t| t.faces[0] = 2)),
        CageError::CountOutOfRange(Parameter::FacesAround)
    );
    assert_eq!(
        fails(&cage, with(&|t| t.faces[1] = 2)),
        CageError::CountOutOfRange(Parameter::FacesAlong)
    );
    assert_eq!(
        fails(&cage, with(&|t| t.faces[1] = FACES_PER_DIRECTION_MAX + 1)),
        CageError::CountOutOfRange(Parameter::FacesAlong)
    );
}

/// A frame turned and moved, and one that mirrors.
fn placed_frames() -> [Frame; 2] {
    let axis = Vec3::new(1.0, 2.0, 2.0).normalized().expect("an axis");
    [
        Frame::new(Vec3::new(30.0, -20.0, 5.0), axis, Vec3::X).expect("a frame"),
        Frame::from_axes(Vec3::new(-4.0, 7.0, 1.0), Vec3::X, Vec3::Y, -Vec3::Z),
    ]
}

#[test]
fn a_primitive_stands_in_its_frame_and_a_frame_that_mirrors_keeps_the_faces_outward() {
    for frame in placed_frames() {
        let local = |cage: &Cage| -> Vec<Vec3> { limit_points(cage).into_iter().map(|p| frame.local(p)).collect() };
        let mut cylinder_op = cylinder(12, 3, BOTH, 2);
        let CageOp::Cylinder(ref mut parameters) = cylinder_op else {
            unreachable!("the cylinder")
        };
        parameters.frame = frame;
        let cage = built(cylinder_op);
        assert!(cage.signed_volume() > 0.0, "the faces of a cylinder face outward");
        assert!(
            local(&cage)
                .iter()
                .all(|&p| from_revolution(p, [10.0, 10.0], 25.0, BOTH).abs() < LINEAR_RESOLUTION)
        );
        let mut sphere_op = sphere(10, 5);
        let CageOp::Sphere(ref mut parameters) = sphere_op else {
            unreachable!("the sphere")
        };
        parameters.frame = frame;
        let cage = built(sphere_op);
        assert!(cage.signed_volume() > 0.0);
        assert!(
            local(&cage)
                .iter()
                .all(|&p| (p.length() - 10.0).abs() < LINEAR_RESOLUTION)
        );
        let mut disc_op = disc(12, 0.0, 2);
        let CageOp::Disc(ref mut parameters) = disc_op else {
            unreachable!("the disc")
        };
        parameters.frame = frame;
        let cage = built(disc_op);
        for f in 0..cage.topology().face_count() {
            let normal = frame.local_vector(cage_face_normal(&cage, f));
            assert!(normal.z > 0.5, "the disc faces along the z axis of its frame");
        }
    }
}

#[test]
fn a_primitive_is_added_as_a_component_of_its_own_and_is_deterministic() {
    let first = built(sphere(8, 4));
    let second = first
        .apply(&torus(8, 6), &NoGeometry)
        .expect("a torus beside a sphere")
        .cage;
    assert_eq!(second.check(), Ok(()));
    assert_eq!(second.topology().component_count(), 2);
    for (id, vertex) in first.vertices() {
        assert_eq!(
            second.vertex(id).position(),
            vertex.position(),
            "the sphere is untouched"
        );
    }
    let again = first.apply(&torus(8, 6), &NoGeometry).expect("again").cage;
    assert_eq!(snapshot(&second), snapshot(&again));
}

/// Every operation of the shapes is deterministic: the solve has no random part.
#[test]
fn every_shape_is_the_same_cage_when_made_twice() {
    for op in [
        disc(12, 0.0, 2),
        disc(12, 3.0, 2),
        cylinder(12, 3, BOTH, 2),
        cone([10.0, 0.0], 12, 3, NONE),
        sphere(10, 5),
        quadball(3),
        torus(9, 7),
    ] {
        let a = Cage::new().apply(&op, &NoGeometry).expect("made").cage;
        let b = Cage::new().apply(&op, &NoGeometry).expect("made").cage;
        assert_eq!(snapshot(&a), snapshot(&b), "{op:?}");
    }
}

// What no cage of a disc may have: a face that turns over against the normal of its disc.

/// The counts of faces around the tests of the fold run: the smallest rings, where the middle is one triangle, a grid of
/// one cell or a grid whose sides are not equal, and larger ones, among them powers of two and one less.
fn fold_counts() -> Vec<u32> {
    (3..=16).chain([31, 32, 64]).collect()
}

/// The numbers of rings of a disc the tests of the fold run.
const FOLD_RINGS: [u32; 4] = [1, 2, 3, 4];

/// The faces of the cage whose vertices all lie in the plane at the height `z`.
fn faces_in_plane(cage: &Cage, z: f64) -> Vec<usize> {
    let topology = cage.topology();
    (0..cage.face_count())
        .filter(|&f| {
            topology
                .face_vertices(FaceIndex::from_at(f))
                .all(|v| (cage.positions()[v.at()].z - z).abs() < LINEAR_RESOLUTION)
        })
        .collect()
}

/// Every face of `faces` has its normal on the side of `outward` of its centre, and, where `convex`, every corner turns
/// the same way as the face: a corner that turns over, or goes straight, is a fold of the cage.
///
/// # Parameters
/// - `cage`: the cage.
/// - `faces`: the faces to check, by index.
/// - `outward`: the direction the faces face at a point, from the centre of the face.
/// - `convex`: whether every corner is checked too.
/// - `what`: what is checked, for the failure.
#[track_caller]
fn assert_faces_face(cage: &Cage, faces: &[usize], outward: &dyn Fn(Vec3) -> Vec3, convex: bool, what: &str) {
    let topology = cage.topology();
    let positions = cage.positions();
    assert!(!faces.is_empty(), "{what}: there are faces to check");
    for &f in faces {
        let corners: Vec<Vec3> = topology
            .face_vertices(FaceIndex::from_at(f))
            .map(|v| positions[v.at()])
            .collect();
        let middle = corners.iter().fold(Vec3::ZERO, |sum, &p| sum + p) * (1.0 / corners.len() as f64);
        let direction = outward(middle).normalized().expect("a direction the face faces");
        let normal = cage.face_normal(FaceIndex::from_at(f)).expect("a face with an area");
        assert_eq!(
            normal.side_within(direction, Vec3::perimeter(&corners), LINEAR_RESOLUTION),
            Comparison::Greater,
            "{what}: the face {f} turns over: its normal {normal:?}, it should face {direction:?}"
        );
        if convex {
            for k in 0..corners.len() {
                let (a, b, c) = (
                    corners[k],
                    corners[(k + 1) % corners.len()],
                    corners[(k + 2) % corners.len()],
                );
                let (u, v) = (b - a, c - b);
                assert_eq!(
                    classify(u.cross(v).dot(direction), LINEAR_RESOLUTION * (u.length() + v.length())),
                    Comparison::Greater,
                    "{what}: the face {f} turns over or goes straight at its corner {}",
                    (k + 1) % corners.len()
                );
            }
        }
    }
}

#[test]
fn the_cage_of_a_flat_disc_is_the_embedding_of_its_net_each_inner_vertex_at_the_mean_of_its_neighbours() {
    for around in [3u32, 4, 5, 8, 11, 16, 33] {
        for rings in [1, 3] {
            let what = format!("a disc of {around} faces around, {rings} rings");
            let cage = built(disc(around, 0.0, rings));
            let net = DiscNet::new(around as usize, rings as usize, Some(Centre::of(around as usize)));
            let positions = cage.positions();
            let mut neighbours: Vec<BTreeSet<usize>> = vec![BTreeSet::new(); net.vertices];
            for face in &net.faces {
                for (k, &a) in face.iter().enumerate() {
                    let b = face[(k + 1) % face.len()];
                    neighbours[a].insert(b);
                    neighbours[b].insert(a);
                }
            }
            let outer = net.vertices - around as usize;
            for vertex in 0..outer {
                let sum = neighbours[vertex].iter().fold(Vec3::ZERO, |sum, &w| sum + positions[w]);
                let mean = sum * (1.0 / neighbours[vertex].len() as f64);
                assert!(
                    positions[vertex].dist(mean) < 10.0 * LINEAR_RESOLUTION,
                    "{what}: the vertex {vertex} is {:e} from the mean of its neighbours",
                    positions[vertex].dist(mean)
                );
            }
        }
    }
}

#[test]
fn the_cage_of_a_disc_has_no_face_that_turns_over_for_any_count_and_number_of_rings() {
    for around in fold_counts() {
        for rings in FOLD_RINGS {
            let what = format!("a disc of {around} faces around, {rings} rings");
            let cage = built(disc(around, 0.0, rings));
            let all: Vec<usize> = (0..cage.face_count()).collect();
            assert_faces_face(&cage, &all, &|_| Vec3::Z, true, &what);
            // The counts are those of the net, and the limit points lie in the plane and on the circle.
            let (faces, vertices, edges) = disc_counts(around as usize, rings as usize);
            assert_eq!(
                (cage.face_count(), cage.vertex_count(), cage.edge_count()),
                (faces, vertices, edges),
                "{what}: the counts"
            );
            assert_sound(&cage, |p| p.z, false);
            // The outer ring is the last `around` vertices; its cage radius is that of the closed form.
            let ring = &cage.positions()[vertices - around as usize..];
            assert!(
                ring.iter()
                    .all(|&p| (rho(p) - cage_radius(10.0, around as usize)).abs() < 10.0 * LINEAR_RESOLUTION),
                "{what}: the cage radius of the rim"
            );
        }
    }
}

#[test]
fn the_caps_of_a_cylinder_and_a_cone_have_no_face_that_turns_over() {
    for around in fold_counts() {
        for cap_rings in FOLD_RINGS {
            for (radii, name) in [
                ([10.0, 10.0], "cylinder"),
                ([10.0, 4.0], "cone"),
                ([4.0, 10.0], "flared cone"),
            ] {
                let what = format!("a {name} of {around} faces around, caps of {cap_rings} rings");
                let op = if name == "cylinder" {
                    cylinder(around, 2, BOTH, cap_rings)
                } else {
                    CageOp::Cone(ConeParameters {
                        frame: Frame::WORLD,
                        radii,
                        height: 25.0,
                        faces: [around, 2],
                        caps: BOTH,
                        cap_rings,
                    })
                };
                let cage = built(op);
                let bottom = faces_in_plane(&cage, 0.0);
                let top = faces_in_plane(&cage, 25.0);
                let (cap_faces, _, _) = disc_counts(around as usize, cap_rings as usize);
                assert_eq!(bottom.len(), cap_faces, "{what}: the bottom cap");
                assert_eq!(top.len(), cap_faces, "{what}: the top cap");
                assert_eq!(
                    cage.face_count(),
                    2 * around as usize + 2 * cap_faces,
                    "{what}: the faces"
                );
                assert_faces_face(&cage, &bottom, &|_| -Vec3::Z, true, &format!("{what}, bottom"));
                assert_faces_face(&cage, &top, &|_| Vec3::Z, true, &format!("{what}, top"));
                assert_sound(&cage, |p| from_revolution(p, radii, 25.0, BOTH), true);
            }
        }
    }
}

/// A pipe along the z axis from the origin to (0, 0, 25), of radius 10, with `around` faces around and `along` bands, and
/// the same ends on both sides.
fn straight_pipe(around: u32, along: u32, end: PipeEnd, cap_rings: u32) -> CageOp {
    CageOp::Pipe(PipeParameters {
        path: line(Vec3::ZERO, Vec3::new(0.0, 0.0, 25.0)),
        radius: 10.0,
        faces: [around, along],
        ends: [end, end],
        cap_rings,
    })
}

#[test]
fn the_flat_ends_of_a_pipe_have_no_face_that_turns_over() {
    for around in fold_counts() {
        for cap_rings in FOLD_RINGS {
            let what = format!("a pipe of {around} faces around, flat ends of {cap_rings} rings");
            let cage = built(straight_pipe(around, 2, PipeEnd::Flat, cap_rings));
            let (cap_faces, _, _) = disc_counts(around as usize, cap_rings as usize);
            assert_eq!(
                cage.face_count(),
                2 * around as usize + 2 * cap_faces,
                "{what}: the faces"
            );
            let (bottom, top) = (faces_in_plane(&cage, 0.0), faces_in_plane(&cage, 25.0));
            assert_eq!((bottom.len(), top.len()), (cap_faces, cap_faces), "{what}: the caps");
            assert_faces_face(&cage, &bottom, &|_| -Vec3::Z, true, &format!("{what}, bottom"));
            assert_faces_face(&cage, &top, &|_| Vec3::Z, true, &format!("{what}, top"));
            assert_sound(&cage, |p| from_revolution(p, [10.0, 10.0], 25.0, BOTH), true);
        }
    }
}

/// The faces of the round ends of a pipe: those after the faces of the tube, the end at the start of the path first,
/// then the one at its end, each of `cap_faces` faces (the order the tool numbers them in).
fn round_end_faces(cage: &Cage, tube_faces: usize, cap_faces: usize) -> [Vec<usize>; 2] {
    assert_eq!(cage.face_count(), tube_faces + 2 * cap_faces, "the faces");
    [
        (tube_faces..tube_faces + cap_faces).collect(),
        (tube_faces + cap_faces..tube_faces + 2 * cap_faces).collect(),
    ]
}

/// The distance of a point of the surface of a pipe along the z axis of radius 10 from 0 to 25, whose ends are the
/// half balls about the points of the axis, from its surface.
fn from_round_pipe(p: Vec3) -> f64 {
    if p.z < 0.0 {
        p.dist(Vec3::ZERO) - 10.0
    } else if p.z > 25.0 {
        p.dist(Vec3::new(0.0, 0.0, 25.0)) - 10.0
    } else {
        rho(p) - 10.0
    }
}

/// The counts of faces around the tests of the round ends run: 3 to 16 and larger ones, among them the powers of two.
fn round_end_counts() -> Vec<u32> {
    (3..=16).chain([31, 32, 64]).collect()
}

/// Every face of the round ends of the straight pipes of `bands` bands, for every count of faces around and every
/// number of rings of the ends, faces away from the middle of its ball.
fn assert_round_ends_face_outward(bands: u32) {
    let end = Vec3::new(0.0, 0.0, 25.0);
    for around in round_end_counts() {
        for cap_rings in FOLD_RINGS {
            let what = format!("a pipe of {around} faces around, {bands} bands, round ends of {cap_rings} rings");
            let cage = built(straight_pipe(around, bands, PipeEnd::Round, cap_rings));
            let (cap_faces, _, _) = disc_counts(around as usize, cap_rings as usize);
            let [bottom, top] = round_end_faces(&cage, (bands * around) as usize, cap_faces);
            assert_faces_face(&cage, &bottom, &|p| p, false, &format!("{what}, at the base"));
            assert_faces_face(&cage, &top, &|p| p - end, false, &format!("{what}, at the end"));
        }
    }
}

#[test]
fn the_round_ends_of_a_pipe_of_one_band_have_no_face_that_turns_over() {
    assert_round_ends_face_outward(1);
}

#[test]
fn the_round_ends_of_a_pipe_of_two_bands_have_no_face_that_turns_over() {
    assert_round_ends_face_outward(2);
}

#[test]
fn the_round_ends_of_a_pipe_of_three_bands_have_no_face_that_turns_over() {
    assert_round_ends_face_outward(3);
}

#[test]
fn the_round_ends_of_a_pipe_of_four_bands_have_no_face_that_turns_over() {
    assert_round_ends_face_outward(4);
}

#[test]
fn the_round_ends_of_a_pipe_along_a_curved_path_have_no_face_that_turns_over() {
    // A quarter of a circle of radius 20 about the origin in the plane z = 0, from (20, 0, 0) to (0, 20, 0).
    let centres = [Vec3::new(20.0, 0.0, 0.0), Vec3::new(0.0, 20.0, 0.0)];
    for around in [3u32, 4, 7, 8, 16, 31, 32] {
        for bands in [1u32, 2, 4] {
            for cap_rings in FOLD_RINGS {
                let what =
                    format!("a curved pipe of {around} faces around, {bands} bands, round ends of {cap_rings} rings");
                let cage = built(CageOp::Pipe(PipeParameters {
                    path: arc(Vec3::ZERO, Vec3::Z, 20.0, 0.0, std::f64::consts::FRAC_PI_2),
                    radius: 10.0,
                    faces: [around, bands],
                    ends: [PipeEnd::Round; 2],
                    cap_rings,
                }));
                let (cap_faces, _, _) = disc_counts(around as usize, cap_rings as usize);
                let [start, end] = round_end_faces(&cage, (bands * around) as usize, cap_faces);
                assert_faces_face(
                    &cage,
                    &start,
                    &|p| p - centres[0],
                    false,
                    &format!("{what}, at the start"),
                );
                assert_faces_face(&cage, &end, &|p| p - centres[1], false, &format!("{what}, at the end"));
            }
        }
    }
}

/// How far the surface of a straight pipe with round ends lies from the nominal shape where the cage of an end had to give
/// way to keep its faces: the cases whose cage folded when the cage was the solution of the limit points alone, at the
/// largest deviation of those cases measured over the counts of the tests (0.72 mm).
const ROUND_END_DEVIATION_MAX: f64 = 0.75;

#[test]
fn where_the_cage_of_a_round_end_gives_way_to_keep_its_faces_the_surface_stays_near_the_ball() {
    for (around, bands) in [
        (10u32, 1u32),
        (16, 1),
        (31, 1),
        (32, 1),
        (64, 1),
        (31, 2),
        (32, 2),
        (64, 2),
        (64, 4),
    ] {
        for cap_rings in FOLD_RINGS {
            let what = format!("a pipe of {around} faces around, {bands} bands, round ends of {cap_rings} rings");
            let cage = built(straight_pipe(around, bands, PipeEnd::Round, cap_rings));
            let off = worst(&samples(&surface_of(&cage), 6), from_round_pipe);
            assert!(
                off < ROUND_END_DEVIATION_MAX,
                "{what}: the surface is {off} from the pipe"
            );
        }
    }
}

#[test]
fn a_round_end_whose_cage_keeps_its_faces_without_help_is_the_unconstrained_solution_and_its_limit_points_lie_on_the_ball()
 {
    // A tube whose bands are as long as the rings of the ends are wide has no face that turns over, so the constraints are
    // inactive: every limit point of an end lies on its sphere to the linear resolution.
    let end = Vec3::new(0.0, 0.0, 25.0);
    for (around, bands, cap_rings) in [(8u32, 4u32, 2u32), (12, 4, 1), (16, 4, 3), (24, 4, 2)] {
        let what = format!("a pipe of {around} faces around, {bands} bands, round ends of {cap_rings} rings");
        let cage = built(straight_pipe(around, bands, PipeEnd::Round, cap_rings));
        for point in limit_points(&cage).iter().skip((bands as usize + 1) * around as usize) {
            assert!(
                (point.dist(Vec3::ZERO) - 10.0).abs() < LINEAR_RESOLUTION
                    || (point.dist(end) - 10.0).abs() < LINEAR_RESOLUTION,
                "{what}: the limit point {point:?} of an end is off its sphere"
            );
        }
    }
}
