//! Groups of cells that close on themselves: a tube, a torus, and a torus with a shift, which is cut along a straight line
//! of cell edges into a tube whose two ring sides are one edge.

use pm_geometry::NurbsSurface;

use crate::cage::Cage;
use crate::complex::SubdFaces;
use crate::exact_tests::exact_on;
use crate::layout::Geometry;
use crate::surface_support::{jittered, lattice_torus, worst_curvature_jump};
use crate::surface_tests::checked;

/// The radii of the tori of the tests: the circle of the centres of the tube, and the tube.
const RADII: (f64, f64) = (3.0, 1.0);

/// A lattice of closing loops: the two loops as whole-number vectors of the grid, each the cells to walk along i and
/// along j to come back to the start.
type Loops = ((i64, i64), (i64, i64));

/// The tori with a shift of the tests, by the loops of their lattice.
///
/// | Loops | The torus |
/// |---|---|
/// | (8, 0), (1, 6) | the rings of 8 cells close, and after 6 rings the walk is one cell along the first loop from where it started |
/// | (8, 0), (4, 6) | the same with a shift of 4, which divides the 8 cells of a ring |
/// | (8, 0), (3, 6) | the same with a shift of 3, which has no common divisor with the ring |
/// | (8, 1), (1, 8) | no loop of the grid closes without a shift: both loops run as helices |
/// | (7, 1), (2, 6) | both loops run as helices, with 40 cells |
const SHIFTED: [Loops; 5] = [
    ((8, 0), (1, 6)),
    ((8, 0), (4, 6)),
    ((8, 0), (3, 6)),
    ((8, 1), (1, 8)),
    ((7, 1), (2, 6)),
];

/// The cells of level 1 along a side of a face of the cage: the first refinement makes a face of the cage 2 × 2 cells.
const CELLS_PER_FACE_SIDE: i64 = 2;

/// The corners of a face the tests list first: the cut goes along the grid direction that the side between the first two
/// corners is not along.
const FIRST_CORNERS: [usize; 2] = [0, 1];

/// Every torus with a shift of the tests with every first corner.
fn every_case() -> Vec<(Loops, usize)> {
    SHIFTED
        .iter()
        .flat_map(|&loops| FIRST_CORNERS.map(|corner| (loops, corner)))
        .collect()
}

/// The number of faces of the cage of the loops: the determinant of the two.
fn faces(loops: Loops) -> i64 {
    let ((a, b), (c, d)) = loops;
    a * d - b * c
}

/// The number of cells of the surface of the loops, which are of level 1: four to a face of the cage.
fn cells(loops: Loops) -> i64 {
    faces(loops) * CELLS_PER_FACE_SIDE * CELLS_PER_FACE_SIDE
}

fn gcd(a: i64, b: i64) -> i64 {
    if b == 0 { a.abs() } else { gcd(b, a % b) }
}

/// The shortest closing line of the grid of cells along each of its two directions: along the first the faces divided by
/// the greatest common divisor of the components of the two loops along the second, and the other way round, in cells.
fn straight_periods(loops: Loops) -> [i64; 2] {
    let ((a, b), (c, d)) = loops;
    [faces(loops) / gcd(b, d), faces(loops) / gcd(a, c)].map(|period| period * CELLS_PER_FACE_SIDE)
}

/// The one face of the complex of a torus with a shift, with the checks every complex passes.
fn converted(name: &str, cage: &Cage, option: SubdFaces) -> (std::sync::Arc<crate::layout::Layout>, crate::Complex) {
    let complex = checked(name, cage, option);
    let layout = cage.layout(option).expect("a layout");
    (layout, complex)
}

/// The directions in which the surface is periodic, along u and along v.
fn periodic(surface: &NurbsSurface) -> [bool; 2] {
    [surface.u_knots().is_periodic(), surface.v_knots().is_periodic()]
}

#[test]
fn a_torus_with_a_shift_is_one_tube_cut_along_a_line_with_both_its_ring_sides_one_edge() {
    for (loops, corner) in every_case() {
        let name = format!("torus {loops:?} from the corner {corner}");
        let cage = lattice_torus(loops.0, loops.1, corner, RADII.0, RADII.1);
        cage.check().unwrap_or_else(|e| panic!("{name}: {e:?}"));
        let (layout, complex) = converted(&name, &cage, SubdFaces::Merged);
        assert_eq!(complex.faces().len(), 1, "{name}");
        let face = &complex.faces()[0];
        let [along_u, along_v] = periodic(&face.surface);
        assert!(along_u != along_v, "{name}: periodic in one direction only");
        // The face covers every cell once: the period times the cells along the other direction.
        let Geometry::Rectangle { size, periodic, .. } = &layout.patches[0].geometry else {
            panic!("{name}: the face is a rectangle");
        };
        assert_eq!((size[0] * size[1]) as i64, cells(loops), "{name}");
        // The line is the straight line of the grid through the smallest edge between two cells: the one between the
        // quarters of the first face at its first two corners, which runs from the middle of the face to the middle of
        // the side between them. From the corner 0 that side runs along i, so the line runs along j; from the corner 1 it
        // is the other way round. The line closes after the shortest period along its direction.
        let period = if periodic[0] { size[0] } else { size[1] } as i64;
        assert_eq!(period, straight_periods(loops)[usize::from(corner == 0)], "{name}");
        // One ring edge, without vertices, the two ring sides of the face.
        assert_eq!((complex.vertices().len(), complex.edges().len()), (0, 1), "{name}");
        assert!(complex.edges()[0].ends.is_none() && !complex.edges()[0].sharp, "{name}");
        let uses: Vec<usize> = face.sides.iter().map(|side| side.len()).collect();
        assert_eq!(uses.iter().sum::<usize>(), 2, "{name}: {uses:?}");
        assert_eq!(complex.euler_characteristic(), 0, "{name}");
    }
}

#[test]
fn the_face_of_a_torus_with_a_shift_is_g1_and_c2_across_the_cut_and_exact() {
    for (loops, corner) in every_case() {
        let name = format!("torus {loops:?} from the corner {corner}");
        // A little off the regular shape, so that no symmetry hides a mistake of the phase of the two ring sides.
        let cage = jittered(&lattice_torus(loops.0, loops.1, corner, RADII.0, RADII.1), 0.02, 21);
        let (_, complex) = converted(&name, &cage, SubdFaces::Merged);
        // `checked` has measured the turn of the normals along the edge between the two ring sides: it is smooth.
        let jump = worst_curvature_jump(&complex, 9);
        assert!(
            jump < 1e-8,
            "{name}: the normal curvature jumps by {jump:e} across the cut"
        );
        exact_on(&name, &cage);
    }
}

#[test]
fn a_torus_without_a_shift_stays_one_face_periodic_in_both_directions() {
    // The product lattices, also given by loops of which one has both components: they are one torus without a cut.
    for loops in [((8, 0), (0, 6)), ((8, 0), (8, 6)), ((6, 0), (6, 5)), ((8, 6), (0, 6))] {
        let cage = lattice_torus(loops.0, loops.1, 0, RADII.0, RADII.1);
        let (_, complex) = converted(&format!("torus {loops:?}"), &cage, SubdFaces::Merged);
        let face = &complex.faces()[0];
        assert_eq!(periodic(&face.surface), [true, true], "{loops:?}");
        assert_eq!((complex.faces().len(), complex.edges().len()), (1, 0), "{loops:?}");
    }
}

#[test]
fn a_helical_ribbon_is_a_rectangle_and_no_closure() {
    // A strip of quads wrapped around an axis whose seam joins row j to row j + 1: the walk meets no cell twice at another
    // place, since the cuts from the irregular vertices of its ends keep the group a long rectangle.
    let cage = crate::surface_support::helix(10, 10, 2);
    let (_, complex) = converted("helix", &cage, SubdFaces::Merged);
    assert!(
        complex
            .faces()
            .iter()
            .all(|face| periodic(&face.surface) == [false, false])
    );
}
