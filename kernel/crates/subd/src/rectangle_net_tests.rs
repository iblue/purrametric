//! The control net of a rectangle: the points inside the lattice and the cells at the border give the net that all the cells
//! give.

use crate::cage::Cage;
use crate::complex::SubdFaces;
use crate::cuts::{cuts, rectangles};
use crate::cuts_tests::cell_key;
use crate::fans::{Fans, cell_levels};
use crate::layout::{NetCells, rectangle_lattice, rectangle_net};
use crate::local::level_stack;
use crate::sharpness::Sharpness;
use crate::surface_support::{helix, jittered, lattice_torus, prism, sphere, torus, tube, two_cubes};
use crate::test_support::{box_parameters, cube, grid, tagged};
use crate::{CageOp, NoGeometry};

/// How many rectangles were compared, and how many of them are periodic, touch the border of a cell grid on every side,
/// or have a net beyond a sharp side.
#[derive(Default, Debug)]
struct Counts {
    rectangles: usize,
    periodic: usize,
    single_cell: usize,
    sharp: usize,
}

/// Compares the net of every rectangle of every level of the cage, from the lattice and the border against all cells.
fn compare(name: &str, cage: &Cage, option: SubdFaces, counts: &mut Counts) {
    let fans = Fans::new(cage).expect("fans");
    let levels = cell_levels(cage, &fans);
    let (stack, _) = level_stack(cage, &levels);
    for (index, level) in stack.iter().enumerate() {
        let number = index + 1;
        let regular: Vec<bool> = (0..level.mesh.face_count())
            .map(|f| {
                let root = level.root[f] as usize;
                levels[root] as usize == number && fans.of_cell(root).next().is_none()
            })
            .collect();
        if !regular.iter().any(|&r| r) {
            continue;
        }
        let cut = cuts(level, &regular, option == SubdFaces::PerCageFace);
        for rectangle in rectangles(level, &regular, &cut, &cell_key(cage)) {
            let (lattice, _) = rectangle_lattice(&level.mesh, &rectangle);
            let from_border = rectangle_net(&level.mesh, &rectangle, &lattice, NetCells::Border);
            let from_all = rectangle_net(&level.mesh, &rectangle, &lattice, NetCells::All);
            assert_eq!(
                from_border, from_all,
                "{name} {option:?}: the net of a rectangle of {:?} cells of level {number}",
                rectangle.size
            );
            counts.rectangles += 1;
            counts.periodic += usize::from(rectangle.periodic.iter().any(|&p| p));
            counts.single_cell += usize::from(rectangle.cells.len() == 1);
            counts.sharp += usize::from(from_all.iter().any(|combo| combo.terms().len() > 1));
        }
    }
}

#[test]
fn the_border_cells_and_the_lattice_give_the_net_that_all_the_cells_give() {
    let boxed = Cage::new()
        .apply(&CageOp::Box(box_parameters([1.0, 1.0, 1.0], [4, 3, 5])), &NoGeometry)
        .expect("a box")
        .cage;
    let plain = grid(7, 5, |i, j| 0.2 * ((i * j + i) % 4) as f64);
    let loop_edges: Vec<((usize, usize), (usize, usize))> = (0..7).map(|i| ((i, 2), (i + 1, 2))).collect();
    let ends_inside: Vec<((usize, usize), (usize, usize))> = vec![((0, 3), (1, 3)), ((1, 3), (2, 3))];
    let cages: Vec<(&str, Cage)> = vec![
        ("cube", cube()),
        ("box", boxed),
        ("two cubes", two_cubes(3.0)),
        ("prism", prism(5, 1.0, 1.0)),
        ("sphere", sphere(12, 6, 2.0)),
        ("tube", tube(6, 3, 1.0, 2.0)),
        ("torus", torus(8, 6, 3.0, 1.0)),
        ("torus with a shift", lattice_torus((8, 0), (1, 6), 0, 3.0, 1.0)),
        (
            "torus with a shift from the other corner",
            lattice_torus((8, 0), (4, 6), 1, 3.0, 1.0),
        ),
        ("helix", helix(6, 4, 2)),
        ("open grid", plain.clone()),
        ("jittered grid", jittered(&plain, 0.05, 3)),
        (
            "grid with a crease across",
            tagged(&plain, 7, &loop_edges, Sharpness::Crease),
        ),
        (
            "grid with a crease that ends inside",
            tagged(&plain, 7, &ends_inside, Sharpness::Crease),
        ),
        (
            "grid with a semi-sharp loop",
            tagged(&plain, 7, &loop_edges, Sharpness::Semi(2.0)),
        ),
    ];
    let mut counts = Counts::default();
    for (name, cage) in &cages {
        for option in [SubdFaces::Merged, SubdFaces::PerCageFace] {
            compare(name, cage, option, &mut counts);
        }
    }
    // The sample reaches every kind of rectangle the net depends on.
    assert!(counts.rectangles > 100, "{counts:?}");
    assert!(counts.periodic > 0, "{counts:?}");
    assert!(counts.single_cell > 0, "{counts:?}");
    assert!(counts.sharp > 0, "{counts:?}");
}
