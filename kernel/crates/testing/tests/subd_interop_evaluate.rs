//! The tools of Evaluate (mass properties, Measure, curvature, the comb of an Edge, Continuity) on the Faces and Edges of
//! Bodies made from cages, and the objects of the sketch that take their places from them, against closed forms: the
//! saddle z = c x y is reproduced exactly by the uniform cubic B-spline where the cage is regular, so its curvatures are
//! those of the graph of c x y; the crease of the pebble runs straight along its sides.

mod interop_support;

use interop_support::{assert_near, last, regenerated, volume};
use pm_analysis::prelude::*;
use pm_analysis::{ContinuityStatus, ContinuityTolerances, Element};
use pm_geometry::{Continuity, CurveEval};
use pm_numerics::{LINEAR_RESOLUTION, Vec3, acos, atan2, cos, sin};
use pm_subd::SubdFaces;
use pm_testing::{PLACE_TOLERANCE, VOLUME_TOLERANCE, mesh_measures, mesh_triangles, pebble_cage, saddle_cage};

/// The height of the ridge of the pebble above the origin, in mm: a third of 7 mm above the bottom at −3.5 mm.
const RIDGE: f64 = -3.5 + 7.0 / 3.0;

/// The samples per segment of a spline in [`closed_spline_area`].
const SPLINE_SAMPLES: usize = 400;

/// The tolerances of the continuity of the Faces of a cage, as the tests of the bodies of cages have them.
const TOLERANCES: ContinuityTolerances = ContinuityTolerances {
    gap: 1e-3 * LINEAR_RESOLUTION,
    angle: 1e-5,
    curvature: 1e-3,
    rate: 1.0,
};

/// The area enclosed by the closed cubic B-spline with the control polygon `ring`, by the midpoint rule over
/// [`SPLINE_SAMPLES`] samples per segment.
fn closed_spline_area(ring: &[Vec3]) -> f64 {
    let n = ring.len();
    let mut twice = 0.0;
    for i in 0..n {
        let [p0, p1, p2, p3] = [ring[(i + n - 1) % n], ring[i], ring[(i + 1) % n], ring[(i + 2) % n]];
        for k in 0..SPLINE_SAMPLES {
            let t = (k as f64 + 0.5) / SPLINE_SAMPLES as f64;
            let point = (p0 * ((1.0 - t) * (1.0 - t) * (1.0 - t))
                + p1 * (3.0 * t * t * t - 6.0 * t * t + 4.0)
                + p2 * (-3.0 * t * t * t + 3.0 * t * t + 3.0 * t + 1.0)
                + p3 * (t * t * t))
                * (1.0 / 6.0);
            let slope = (p0 * (-3.0 * (1.0 - t) * (1.0 - t))
                + p1 * (9.0 * t * t - 12.0 * t)
                + p2 * (-9.0 * t * t + 6.0 * t + 3.0)
                + p3 * (3.0 * t * t))
                * (1.0 / 6.0);
            twice += (point.x * slope.y - point.y * slope.x) / SPLINE_SAMPLES as f64;
        }
    }
    0.5 * twice
}

/// The vertices of the ridge of the cage of the pebble, in the order around the axis.
fn ridge_ring() -> Vec<Vec3> {
    let mut ring: Vec<Vec3> = pebble_cage()
        .vertices()
        .map(|(_, v)| v.position())
        .filter(|p| (p.z - RIDGE).abs() < 1e-9)
        .collect();
    ring.sort_by(|p, q| atan2(p.y, p.x).total_cmp(&atan2(q.y, q.x)));
    ring
}

#[test]
fn the_converted_crease_encloses_the_area_of_the_spline_through_the_ridge_of_the_cage() {
    // The Edges of a crease between regular vertices are the cubic B-spline of the control polygon of the loop.
    let part = regenerated("interop/sketch/crease-converted-into-a-sketch");
    assert_near(
        "the prism over the outline",
        volume(&part, 1),
        3.0 * closed_spline_area(&ridge_ring()),
        VOLUME_TOLERANCE,
    );
}

#[test]
fn the_crease_pierces_the_plane_front_where_the_ridge_crosses_y_equal_0() {
    let part = regenerated("interop/sketch/crease-pierces-a-plane");
    let sketch = &last(&part)
        .sketch(part.features()[1].name())
        .expect("the sketch")
        .sketch;
    let mut places: Vec<(f64, f64)> = sketch
        .points()
        .filter(|&(id, _)| id != sketch.origin())
        .map(|(_, p)| (p.position.x, p.position.y))
        .collect();
    places.sort_by(|p, q| p.0.total_cmp(&q.0));
    // On Front the sketch x is the x of the world and its y the z; the ridge lies at x = ±7.08 mm for y = 0, where the
    // cuts of the surface end two Edges of the crease in one Vertex: each of them pierces the plane there, so every place
    // is yielded twice.
    assert_eq!(places.len(), 4, "{places:?}");
    for (place, x) in places.iter().zip([-7.08, -7.08, 7.08, 7.08]) {
        assert!(
            (place.0 - x).abs() < 1e-6 && (place.1 - RIDGE).abs() < 1e-6,
            "{place:?}"
        );
    }
}

#[test]
fn the_cylinder_dimensioned_to_a_vertex_stands_where_the_dimensions_put_it() {
    let part = regenerated("interop/sketch/circle-dimensioned-to-a-vertex");
    let state = last(&part);
    let centroid = state
        .world()
        .body(state.bodies()[1])
        .mass_properties(LINEAR_RESOLUTION)
        .expect("converges")
        .centroid;
    // The Vertex lies at x = 0.5 · 12 · 1.18, y = 0; the centre is 2 mm before it along x and 1.5 mm beyond along y.
    assert!(
        (centroid.x - (7.08 - 2.0)).abs() < 1e-6 && (centroid.y - 1.5).abs() < 1e-6,
        "{centroid:?}"
    );
}

#[test]
fn the_mass_properties_of_the_turned_pebble_and_of_a_row_of_pebbles_are_those_of_the_mesh_moved() {
    let before = mesh_measures(&pebble_cage(), SubdFaces::Merged).expect("converts")[0];
    let (c, v) = (before.centroid.expect("closed"), before.volume.expect("closed"));
    let turned = regenerated("interop/transform/pebble-turned");
    let state = last(&turned);
    let mass = state
        .world()
        .body(state.bodies()[0])
        .mass_properties(LINEAR_RESOLUTION)
        .expect("converges");
    let phi = 0.5f64;
    let expected = Vec3::new(c.x * cos(phi) + c.z * sin(phi), c.y, -c.x * sin(phi) + c.z * cos(phi));
    assert!(
        mass.centroid.dist(expected) < PLACE_TOLERANCE * 10.0,
        "{:?} against {expected:?}",
        mass.centroid
    );
    assert_near("the turned pebble", mass.volume, v, VOLUME_TOLERANCE);
    let row = regenerated("interop/pattern/pebble-in-a-row");
    for (k, body) in last(&row).bodies().iter().enumerate() {
        let mass = last(&row)
            .world()
            .body(*body)
            .mass_properties(LINEAR_RESOLUTION)
            .expect("converges");
        assert!(
            (mass.centroid.x - c.x - 16.0 * k as f64).abs() < 0.1,
            "copy {k}: {:?}",
            mass.centroid
        );
        assert_near("a copy", mass.volume, v, VOLUME_TOLERANCE);
    }
}

#[test]
fn the_mass_properties_of_the_translated_pebble_are_those_of_the_mesh_moved() {
    // The Faces of the moved Body are the patches of the cage translated, and the extension of each (what the mass
    // properties of a flat patch ask for) is regular exactly where that of the patch in place is: a translation changes
    // no volume and moves the centroid by its vector.
    let before = mesh_measures(&pebble_cage(), SubdFaces::Merged).expect("converts")[0];
    let (c, v) = (before.centroid.expect("closed"), before.volume.expect("closed"));
    let part = regenerated("interop/transform/pebble-translated");
    let state = last(&part);
    let mass = state
        .world()
        .body(state.bodies()[0])
        .mass_properties(LINEAR_RESOLUTION)
        .expect("converges");
    assert!(
        mass.centroid.dist(c + Vec3::new(3.0, 2.0, 1.0)) < PLACE_TOLERANCE * 10.0,
        "{:?} against {:?}",
        mass.centroid,
        c + Vec3::new(3.0, 2.0, 1.0)
    );
    assert_near("the translated pebble", mass.volume, v, VOLUME_TOLERANCE);
}

#[test]
fn measure_finds_the_gap_between_the_creases_of_two_pebbles_of_a_row() {
    // The ridge reaches x = 7.08 mm on one side of the first pebble and x = 16 − 7.08 on the other side of the second:
    // the straight stretches of the crease at the middle of the sides lie 16 − 14.16 = 1.84 mm apart.
    let part = regenerated("interop/pattern/pebble-in-a-row");
    let state = last(&part);
    let world = state.world();
    let near = |body: usize, x: f64| {
        let id = state.bodies()[body];
        world
            .body(id)
            .edges()
            .find(|edge| {
                edge.lanes().count() == 2
                    && !edge.is_smooth()
                    && edge
                        .curve()
                        .eval(0.5 * (edge.t0() + edge.t1()))
                        .coincides(Vec3::new(x, 0.885, RIDGE), 0.1)
            })
            .map(|edge| edge.id())
            .expect("a crease Edge there")
    };
    let gap = world.distance(Element::Edge(near(0, 7.08)), Element::Edge(near(1, 16.0 - 7.08)));
    assert!((gap.distance - 1.84).abs() < 1e-6, "{gap:?}");
}

#[test]
fn the_gaussian_curvature_of_a_face_of_the_saddle_is_the_angle_defect_of_the_fine_mesh_there() {
    // At a vertex of the mesh inside a face, the angle defect 2π − Σ angles over a third of the area of the triangles
    // around it is the Gaussian curvature there to the second order of the size of the mesh.
    let triangles = mesh_triangles(&saddle_cage(), SubdFaces::Merged)
        .expect("converts")
        .remove(0);
    let target = Vec3::new(-2.32, 3.68, -0.5);
    let corner = triangles
        .iter()
        .flatten()
        .copied()
        .min_by(|p, q| p.dist(target).total_cmp(&q.dist(target)))
        .expect("a mesh");
    let (mut angles, mut area) = (0.0, 0.0);
    for [a, b, c] in &triangles {
        for (p, q, r) in [(a, b, c), (b, c, a), (c, a, b)] {
            if p.dist(corner) < 1e-9 {
                let (u, v) = (
                    (*q - *p).normalized().expect("an edge"),
                    (*r - *p).normalized().expect("an edge"),
                );
                angles += acos(u.dot(v).clamp(-1.0, 1.0));
                area += 0.5 * (*q - *p).cross(*r - *p).length() / 3.0;
            }
        }
    }
    assert!(
        (angles - std::f64::consts::TAU).abs() < 0.2,
        "an interior vertex: {angles}"
    );
    let discrete = (std::f64::consts::TAU - angles) / area;
    let part = regenerated("interop/offset-surface/saddle-sheet");
    let state = last(&part);
    let world = state.world();
    let mut found = None;
    for face in world.body(state.bodies()[0]).faces() {
        if let Some((foot, curvature)) = face.curvature_near(corner)
            && foot.dist(corner) < 1e-3
        {
            found = Some(curvature);
        }
    }
    let curvature = found.expect("the face under the point");
    assert!(
        (curvature.gaussian() - discrete).abs() < 0.15 * discrete.abs(),
        "{curvature:?} against the angle defect {discrete}"
    );
    // A saddle: the principal curvatures have opposite signs.
    assert!(curvature.k1 > 0.0 && curvature.k2 < 0.0, "{curvature:?}");
}

#[test]
fn the_comb_of_the_crease_is_straight_along_the_sides_of_the_ridge_and_turns_at_its_corners() {
    let part = regenerated("interop/sketch/crease-pierces-a-plane");
    let state = last(&part);
    let world = state.world();
    let mut straight = 0;
    let mut turning = 0;
    for edge in world.body(state.bodies()[0]).edges() {
        if edge.lanes().count() == 2 && !edge.is_smooth() {
            let largest = edge
                .comb(8)
                .iter()
                .flatten()
                .map(|tooth| tooth.curvature.length())
                .fold(0.0, f64::max);
            if largest < 1e-6 {
                straight += 1;
            } else if largest > 0.05 {
                turning += 1;
            }
        }
    }
    // Of the 24 Edges of the loop those along the sides of the box at the middle are straight, those around its four
    // vertical Edges turn.
    assert!(straight >= 8 && turning >= 4, "{straight} straight, {turning} turning");
}

#[test]
fn the_edges_between_faces_of_the_cut_pebble_that_the_boolean_kept_smooth_are_still_g1() {
    let part = regenerated("interop/boolean/pebble-cut-by-a-box");
    let state = last(&part);
    let world = state.world();
    let edges: Vec<_> = world
        .body(state.bodies()[0])
        .edges()
        .filter(|edge| edge.lanes().count() == 2 && edge.is_smooth())
        .map(|edge| edge.id())
        .collect();
    assert!(edges.len() > 50, "the cut body has many smooth Edges: {}", edges.len());
    for (edge, result) in edges
        .iter()
        .zip(world.continuity(&edges, Continuity::G1, &TOLERANCES, 8))
    {
        let result = result.expect("measures");
        assert_eq!(result.status, Some(ContinuityStatus::Ok), "{edge:?}: {result:?}");
    }
}
