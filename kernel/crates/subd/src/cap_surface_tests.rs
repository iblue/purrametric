//! The shape of the caps against the limit surface: for the fans of the poles of spheres of valence three to twelve, the
//! largest distance between a cap and the limit surface, as a fraction of the size of its cells.
//!
//! The limit surface is the mesh of the limit points of the vertices of the part of the cage around the pole refined
//! [`DEPTH`] times, those whose rule is regular, which is every vertex but a few near the pole.
//! The distance is that to the quads between those points, which is too long by the deviation of a quad from the surface.

use pm_geometry::SurfaceEval;

use crate::cage::Cage;
use crate::complex::{CapVertex, FaceKind, SubdFaces};
use crate::refine::Mesh;
use crate::surface_support::{LimitMesh, cage_of, jittered, sphere};

/// The number of rings of faces around the pole the part of the cage has: the cap needs two rings of points, and the limit
/// surface at the cap needs the rings of the points the cap reads.
const RINGS: usize = 3;

/// How often the part is refined to get the limit surface.
const DEPTH: usize = 6;

/// The number of samples along each side of a cell at which the cap is compared.
const SAMPLES: usize = 8;

/// The cage of the part around the north pole of a sphere with `valence` triangles around each pole, refined twice so that
/// all faces are quads and the cells of the pole have regular corners but the pole, and the number of the pole in it.
fn pole_cage(valence: usize) -> (Cage, u32) {
    let source = jittered(&sphere(valence, 6, 1.0), 0.01, valence as u64);
    let mut mesh = Mesh::from_cage(&source, |id, _| source.vertex(id).position());
    mesh = mesh.refine().mesh;
    mesh = mesh.refine().mesh;
    // The faces within RINGS rings of the pole, the vertex 0 of the mesh.
    let mut inside = vec![false; mesh.face_count()];
    let mut reached = vec![false; mesh.point_count()];
    reached[0] = true;
    for _ in 0..RINGS {
        for (f, flag) in inside.iter_mut().enumerate() {
            if mesh.face_vertices(f).iter().any(|&v| reached[v as usize]) {
                *flag = true;
            }
        }
        for (f, &flag) in inside.iter().enumerate() {
            if flag {
                for &v in mesh.face_vertices(f) {
                    reached[v as usize] = true;
                }
            }
        }
    }
    let faces: Vec<usize> = (0..mesh.face_count()).filter(|&f| inside[f]).collect();
    let part = mesh.restricted(&faces);
    assert_eq!(part.points[0], 0, "the pole is the first point of the part");
    (cage_of(&part.mesh), 1)
}

/// The largest distance of a cap of the pole of a fan of the valence `valence` from the limit surface, as a fraction of
/// the length of a spoke, and the number of cells of the cap.
fn cap_distance(valence: usize) -> (f64, usize) {
    let (cage, pole) = pole_cage(valence);
    let complex = cage
        .layout(SubdFaces::Merged)
        .expect("a layout")
        .surface(&cage.positions())
        .expect("a surface");
    let limits = LimitMesh::of(&cage, DEPTH);
    let mut worst: f64 = 0.0;
    let mut cells = 0;
    let mut spoke: f64 = 0.0;
    for face in complex.faces() {
        if !matches!(face.kind, FaceKind::Cap { vertex: CapVertex::Vertex(number) } if number == pole) {
            continue;
        }
        cells += 1;
        let surface = &face.surface;
        spoke = spoke.max(surface.eval(1.0, 0.0).dist(surface.eval(0.0, 0.0)));
        for i in 0..=SAMPLES {
            for j in 0..=SAMPLES {
                let p = surface.eval(i as f64 / SAMPLES as f64, j as f64 / SAMPLES as f64);
                worst = worst.max(limits.distance(p, 1e-2));
            }
        }
    }
    (worst / spoke, cells)
}

/// The bound each valence must keep: the distance of its cap to the limit surface as a fraction of the length of a spoke,
/// a tenth above what was measured (0.011, 0.050, 0.065, 0.076, 0.085, 0.090, 0.095, 0.098 and 0.101 for the valences 3
/// and 5 to 12). The caps of the larger valences are further from the limit surface, which has no bounded curvature
/// there.
const BOUNDS: [(usize, f64); 9] = [
    (3, 0.013),
    (5, 0.055),
    (6, 0.071),
    (7, 0.084),
    (8, 0.093),
    (9, 0.099),
    (10, 0.104),
    (11, 0.108),
    (12, 0.112),
];

#[test]
fn the_cap_of_a_fan_of_valence_three_to_twelve_stays_near_the_limit_surface() {
    for (valence, bound) in BOUNDS {
        let (distance, cells) = cap_distance(valence);
        println!("valence {valence}: {cells} cells, distance {distance:.5} of a cell");
        assert_eq!(cells, valence);
        assert!(distance < bound, "valence {valence}: {distance} against {bound}");
    }
}
