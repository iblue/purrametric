//! The cuts and the rectangles: the least set of cuts does not depend on the order of the edges, and every group is a
//! rectangle.

use pm_numerics::SplitMix64;

use crate::cage::Cage;
use crate::complex::{CellKey, Partition, SubdFaces};
use crate::cuts::{cuts, cuts_visiting, rectangles};
use crate::fans::{Fans, cell_levels};
use crate::ids::{FaceIndex, HalfEdgeIndex};
use crate::local::level_stack;
use crate::sharpness::Sharpness;
use crate::surface_support::{jittered, prism, sphere, torus, tube};
use crate::test_support::{box_parameters, cube, grid, tagged};
use crate::{CageOp, NoGeometry};

/// The regular cells of the first level of a cage.
fn first_level(cage: &Cage) -> (crate::local::Level, Vec<bool>) {
    let fans = Fans::new(cage).expect("fans");
    let levels = cell_levels(cage, &fans);
    let (mut stack, _) = level_stack(cage, &levels);
    let level = stack.swap_remove(0);
    let regular = (0..level.mesh.face_count())
        .map(|f| levels[level.root[f] as usize] == 1 && fans.of_cell(f).next().is_none())
        .collect();
    (level, regular)
}

/// The key of the cell of level 1 with the index `root` of a cage: the numbers of its face and of its vertex.
pub(crate) fn cell_key(cage: &Cage) -> impl Fn(u32) -> CellKey + '_ {
    move |root| {
        let topology = cage.topology();
        let half_edge = HalfEdgeIndex::from_at(root as usize);
        CellKey {
            face: cage.face(topology.face_id(topology.face(half_edge))).number(),
            corner: cage.vertex(topology.vertex_id(topology.origin(half_edge))).number(),
        }
    }
}

fn creased_grid() -> Cage {
    let flat = jittered(&grid(8, 8, |i, j| 0.1 * ((i + j) % 3) as f64), 0.02, 1);
    let mut edges: Vec<((usize, usize), (usize, usize))> = (0..5).map(|i| ((i, 4), (i + 1, 4))).collect();
    edges.extend((0..3).map(|j| ((6, j + 2), (6, j + 3))));
    tagged(&flat, 8, &edges, Sharpness::Crease)
}

#[test]
fn the_cuts_are_the_same_for_every_order_of_the_edges() {
    let box_cage = Cage::new()
        .apply(&CageOp::Box(box_parameters([1.0, 1.0, 1.0], [3, 3, 3])), &NoGeometry)
        .expect("a box")
        .cage;
    for (name, cage) in [
        ("creased grid", creased_grid()),
        ("sphere", sphere(8, 6, 1.0)),
        ("box", box_cage),
        ("prism", prism(5, 1.0, 1.0)),
        ("cube", cube()),
    ] {
        let (level, regular) = first_level(&cage);
        for partition in Partition::ALL {
            let reference = cuts(&level, &regular, partition);
            let mut random = SplitMix64::new(5);
            for _ in 0..8 {
                let mut order: Vec<usize> = (0..level.mesh.edge_count()).collect();
                for k in (1..order.len()).rev() {
                    order.swap(k, random.below(k as u64 + 1) as usize);
                }
                let shuffled = cuts_visiting(&level, &regular, partition, order.into_iter());
                assert_eq!(reference, shuffled, "{name}: the cuts depend on the order of the edges");
            }
        }
    }
}

#[test]
fn a_cut_goes_straight_on_through_a_regular_vertex() {
    // A crease along 5 edges of a grid ends inside it: the cut continues to the first irregular vertex or the boundary,
    // so that the cells on the two sides of the crease are never in one group.
    let cage = creased_grid();
    let (level, regular) = first_level(&cage);
    let cut = cuts(&level, &regular, Partition::Standard(SubdFaces::Merged));
    let rectangles = rectangles(&level, &regular, &cut, &cell_key(&cage));
    // Every regular cell is in exactly one rectangle of a grid of the size of its cells.
    let cells: usize = rectangles.iter().map(|r| r.cells.len()).sum();
    assert_eq!(cells, regular.iter().filter(|&&r| r).count());
    for rectangle in &rectangles {
        assert_eq!(rectangle.cells.len(), rectangle.size[0] * rectangle.size[1]);
    }
}

#[test]
fn partition_never_crosses_a_cage_edge_and_merged_faces_do() {
    let cage = jittered(&grid(5, 5, |i, j| 0.1 * ((i * j) % 3) as f64), 0.02, 2);
    let per_face = cage.layout(SubdFaces::PerCageFace).expect("a layout");
    assert!(per_face.patches.iter().all(|patch| patch.cage_faces.len() == 1));
    let merged = cage.layout(SubdFaces::Merged).expect("a layout");
    assert!(merged.patches.iter().any(|patch| patch.cage_faces.len() > 1));
    assert_eq!(per_face.face_count(), cage.face_count());
    // Bands around a tube close in one direction only with merged faces.
    let tube_cage = tube(6, 3, 1.0, 2.0);
    let per_tube = tube_cage.layout(SubdFaces::PerCageFace).expect("a layout");
    assert_eq!(per_tube.face_count(), tube_cage.face_count());
    let torus_cage = torus(6, 5, 3.0, 1.0);
    assert_eq!(torus_cage.layout(SubdFaces::Merged).expect("a layout").face_count(), 1);
    assert_eq!(
        torus_cage
            .layout(SubdFaces::PerCageFace)
            .expect("a layout")
            .face_count(),
        30
    );
    let _ = FaceIndex::from_at(0);
}

#[test]
fn only_a_compact_layout_stops_cuts_from_the_cap_at_the_crease_of_a_regular_wall() {
    // The lower half has a cap with an irregular cell. The upper half is one
    // regular wall. Its crease has several pieces, all on the same iso-curve.
    let mut creases = Vec::new();
    for x in 0..6 {
        creases.push(((x, 3), (x + 1, 3)));
    }
    let cage = tagged(
        &grid(6, 6, |_, y| y.saturating_sub(3) as f64),
        6,
        &creases,
        Sharpness::Crease,
    );
    let (level, mut regular) = first_level(&cage);
    assert!(regular.iter().all(|&r| r));
    let middle = 4 * (6 + 2);
    regular[middle] = false;
    for (partition, whole_walls) in [(Partition::Standard(SubdFaces::Merged), 0), (Partition::Compact, 1)] {
        let flags = cuts(&level, &regular, partition);
        let groups = rectangles(&level, &regular, &flags, &cell_key(&cage));
        assert_eq!(
            groups.iter().filter(|r| r.cells.len() == 6 * 3 * 4).count(),
            whole_walls
        );
        assert_eq!(groups.iter().map(|r| r.cells.len()).sum::<usize>(), regular.len() - 1);
    }
}
