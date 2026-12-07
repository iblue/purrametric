//! The cost of the layout and of the surface of a large cage: its times and its memory, printed, never asserted.
//!
//! The cage is a realistic large one: about 10⁴ faces and 200 irregular vertices, as 25 boxes of 8 × 8 × 8 faces, each
//! with its 8 vertices of valence three. Run with `--nocapture` to see the numbers.

use std::time::Instant;

use pm_numerics::{SplitMix64, Vec3};

use crate::builder::CageBuilder;
use crate::cage::Cage;
use crate::complex::SubdFaces;
use crate::layout::Layout;
use crate::{CageOp, NoGeometry};

/// The boxes of the large cage along each side of the grid they stand in.
const BOXES_PER_SIDE: usize = 5;

/// The faces of a box along each direction.
const FACES_PER_DIRECTION: u32 = 8;

/// How many vertices the drag of the update moves.
const MOVED: usize = 100;

/// A cage of `BOXES_PER_SIDE`² boxes, each its own component, copied from the box of the tool.
fn large_cage() -> Cage {
    let op = CageOp::Box(crate::test_support::box_parameters(
        [1.0, 1.0, 1.0],
        [FACES_PER_DIRECTION; 3],
    ));
    let one = Cage::new().apply(&op, &NoGeometry).expect("a box").cage;
    let mut builder = CageBuilder::new(&Cage::new());
    for i in 0..BOXES_PER_SIDE {
        for j in 0..BOXES_PER_SIDE {
            let offset = Vec3::new(3.0 * i as f64, 3.0 * j as f64, 0.0);
            let ids: Vec<_> = one
                .vertices()
                .map(|(_, v)| builder.add_vertex(v.position() + offset))
                .collect();
            for (_, face) in one.faces() {
                let corners: Vec<_> = face
                    .corners()
                    .iter()
                    .map(|&c| ids[one.vertex(c).number() as usize - 1])
                    .collect();
                builder.add_face(&corners);
            }
        }
    }
    builder.finish().cage
}

/// Makes the layout, the surface, an update of the moved vertices and a mesh of the cage with the option, and prints what
/// each cost.
fn measure(cage: &Cage, option: SubdFaces) {
    let started = Instant::now();
    let layout = Layout::build(cage, option).expect("a layout");
    let layout_time = started.elapsed();
    let terms = layout.term_count();
    // 4 bytes per vertex index and 8 per weight, and 4 per point for the offsets.
    let stencil_bytes = terms * 12 + layout.point_count() * 4;
    println!(
        "{option:?}: layout {:?}, {} faces, {} points, {} terms, stencils {:.1} MB",
        layout_time,
        layout.face_count(),
        layout.point_count(),
        terms,
        stencil_bytes as f64 / 1e6
    );

    let positions = cage.positions();
    let started = Instant::now();
    let points = layout.store.positions(&positions);
    println!(
        "  the points of the stencils: {:?} for {} points",
        started.elapsed(),
        points.len()
    );
    let started = Instant::now();
    let complex = layout.surface(&positions).expect("a surface");
    println!(
        "  surface: {:?}, {} faces, {} edges",
        started.elapsed(),
        complex.faces().len(),
        complex.edges().len()
    );
    let started = Instant::now();
    for face in complex.faces() {
        let surface = &face.surface;
        let again = pm_geometry::NurbsSurface::new(
            surface.u_knots().clone(),
            surface.v_knots().clone(),
            surface.points().to_vec(),
            Vec::new(),
        )
        .expect("regular");
        assert_eq!(again.points().len(), surface.points().len());
    }
    println!(
        "  the checks of regularity of the surfaces alone: {:?}",
        started.elapsed()
    );
    // The regular range of the extension of every surface, each computed once on a copy that has not been asked yet.
    let copies: Vec<_> = complex
        .faces()
        .iter()
        .map(|face| {
            let surface = &face.surface;
            pm_geometry::NurbsSurface::new(
                surface.u_knots().clone(),
                surface.v_knots().clone(),
                surface.points().to_vec(),
                Vec::new(),
            )
            .expect("regular")
        })
        .collect();
    let started = Instant::now();
    let limited = copies
        .iter()
        .filter(|surface| surface.regular_range().length.iter().any(|l| l.is_finite()))
        .count();
    println!(
        "  the regular range of the extension of {} surfaces: {:?}, {limited} of them with a side that ends",
        copies.len(),
        started.elapsed()
    );

    // The vertices are numbered box by box, so the first MOVED of them are one region of the cage: a drag.
    let mut random = SplitMix64::new(1);
    let mut scattered: Vec<usize> = (0..MOVED)
        .map(|_| random.below(positions.len() as u64) as usize)
        .collect();
    scattered.sort_unstable();
    scattered.dedup();
    let region: Vec<usize> = (0..MOVED).collect();
    let mut updated = complex.clone();
    for (kind, moved) in [("scattered", scattered), ("in one region", region)] {
        let mut moved_positions = positions.clone();
        for &v in &moved {
            moved_positions[v] =
                moved_positions[v] + Vec3::new(random.between(-0.01, 0.01), random.between(-0.01, 0.01), 0.01);
        }
        let started = Instant::now();
        let after = layout.update(&complex, &moved_positions, &moved).expect("an update");
        let update_time = started.elapsed();
        let shared = after
            .faces()
            .iter()
            .zip(complex.faces())
            .filter(|(a, b)| std::sync::Arc::ptr_eq(a, b))
            .count();
        println!(
            "  update of {} moved vertices {kind}: {:?}, {} of {} faces rebuilt",
            moved.len(),
            update_time,
            complex.faces().len() - shared,
            complex.faces().len()
        );
        updated = after;
    }

    let started = Instant::now();
    let mesh = layout.mesh(&updated, 4);
    println!(
        "  mesh at the density 4: {:?}, {} triangles",
        started.elapsed(),
        mesh.triangle_count()
    );
}

#[test]
fn the_layout_and_the_surface_of_a_large_cage_are_made_in_the_time_and_memory_printed() {
    let cage = large_cage();
    cage.check().expect("a valid cage");
    let irregular = (0..cage.topology().vertex_count())
        .filter(|&v| cage.topology().valence(crate::ids::VertexIndex::from_at(v)) != 4)
        .count();
    println!(
        "cage: {} faces, {} vertices, {} irregular vertices",
        cage.face_count(),
        cage.vertex_count(),
        irregular
    );
    assert_eq!(irregular, 200);
    measure(&cage, SubdFaces::Merged);
    measure(&cage, SubdFaces::PerCageFace);
}
