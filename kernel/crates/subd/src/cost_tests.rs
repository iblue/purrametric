//! The cost of the layout and of the surface of a large cage: its counters, asserted against bounds, and its times,
//! printed and never asserted (a time depends on the machine, a counter does not).
//!
//! The cage is a realistic large one: about 10⁴ faces and 200 irregular vertices, as 25 boxes of 8 × 8 × 8 faces, each
//! with its 8 vertices of valence three. The counters are the work the layout and the surface do, which a change of the
//! algorithm moves and a change of the machine does not: the terms and points of the stencils (the memory of the
//! layout), the control points of the surface, and for a drag of [`MOVED`] vertices the faces, control points and meshes
//! that are made again, which stay a small share of the cage as long as an update is local. Run with `--nocapture` to
//! see the numbers and the times.

use std::sync::Arc;
use std::time::{Duration, Instant};

use pm_numerics::{SplitMix64, Vec3};
use pm_trace::counter_bound;

use crate::builder::CageBuilder;
use crate::cage::Cage;
use crate::complex::{Complex, SubdFaces};
use crate::display::SurfaceMesh;
use crate::layout::Layout;
use crate::{CageOp, NoGeometry, SUBD_TRIANGLES_MAX};

/// The boxes of the large cage along each side of the grid they stand in.
const BOXES_PER_SIDE: usize = 5;

/// The faces of a box along each direction.
const FACES_PER_DIRECTION: u32 = 8;

/// How many vertices the drag of the update moves.
const MOVED: usize = 100;

/// The density of the meshes of the update, a power of two: the segments along the side of a cell of level 1.
const MESH_DENSITY: u32 = 4;

/// How many frames of a drag the times of an update are measured over: their median is printed, which one frame, with
/// the caches of the processor as the frame before left them, does not give.
const DRAG_FRAMES: usize = 15;

/// How many times the layout of the large cage is built for its time: the median is printed, which the first build, with
/// cold caches and a heap that has not seen the large lists yet, does not give.
const LAYOUT_RUNS: usize = 15;

/// The upper bounds of the counters of one option, each the value measured on the large cage with the margin of
/// [`counter_bound`].
struct Bounds {
    /// The faces of the surface: Faces that are one cell of the layout each for `PerCageFace`, the blocks of cells
    /// between the lines of the caps for `Merged`.
    faces: usize,
    /// The points of the stencils of the layout.
    points: usize,
    /// The weights of the stencils of the layout: its memory is 12 bytes per term and 4 per point.
    terms: usize,
    /// The control points of the surface made from the layout.
    control_points: usize,
    /// The faces an update of [`MOVED`] vertices scattered over the cage makes again.
    scattered_faces: usize,
    /// The control points of those faces.
    scattered_control_points: usize,
    /// The faces an update of [`MOVED`] neighbouring vertices makes again.
    region_faces: usize,
    /// The control points of those faces.
    region_control_points: usize,
}

/// The control points of the faces of `complex` selected by `keep`.
fn control_points(complex: &Complex, keep: impl Fn(usize) -> bool) -> usize {
    complex
        .faces()
        .iter()
        .enumerate()
        .filter(|(index, _)| keep(*index))
        .map(|(_, face)| face.surface.points().len())
        .sum()
}

/// Asserts that a counter is within its bound, naming both.
#[track_caller]
fn assert_within(name: &str, option: SubdFaces, measured: usize, limit: usize) {
    assert!(
        measured <= limit,
        "{option:?}: {name} is {measured}, above its bound {limit}: the work of the layout has grown"
    );
}

/// The medians of the three parts of a frame of a drag that moves the vertices `moved` back and forth between the
/// positions `rest` and `shifted`, from the complex and the meshes `complex` and `mesh` made for `rest`: the update of
/// the surface, the update of the meshes, and the release of the complex and the meshes that the frame replaces.
fn drag_frame_medians(
    layout: &Layout,
    complex: &Complex,
    mesh: &SurfaceMesh,
    rest: &[Vec3],
    shifted: &[Vec3],
    moved: &[usize],
) -> [Duration; 3] {
    let (mut current, mut current_mesh) = (complex.clone(), mesh.clone());
    let mut times: [Vec<Duration>; 3] = Default::default();
    for frame in 0..DRAG_FRAMES {
        let to = if frame % 2 == 0 { shifted } else { rest };
        let started = Instant::now();
        let after = layout.update(&current, to, moved).expect("an update");
        times[0].push(started.elapsed());
        let started = Instant::now();
        let after_mesh = layout.update_mesh(&current_mesh, &current, &after);
        times[1].push(started.elapsed());
        let started = Instant::now();
        drop(std::mem::replace(&mut current, after));
        drop(std::mem::replace(&mut current_mesh, after_mesh));
        times[2].push(started.elapsed());
    }
    times.map(|mut frames| {
        frames.sort();
        frames[frames.len() / 2]
    })
}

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
            builder.add_copy(&one, Vec3::new(3.0 * i as f64, 3.0 * j as f64, 0.0));
        }
    }
    builder.finish().cage
}

/// Makes the layout, the surface, an update of the moved vertices and a mesh of the cage with the option, and prints what
/// each cost.
fn measure(cage: &Cage, option: SubdFaces, bounds: &Bounds) {
    let mut layout_times = Vec::with_capacity(LAYOUT_RUNS);
    let mut built = None;
    for _ in 0..LAYOUT_RUNS {
        // The layout before is released outside the time of the build.
        drop(built.take());
        let started = Instant::now();
        let layout = Layout::build(cage, option).expect("a layout");
        layout_times.push(started.elapsed());
        built = Some(layout);
    }
    let layout = built.expect("the layout is built at least once");
    layout_times.sort();
    let layout_time = layout_times[layout_times.len() / 2];
    let terms = layout.term_count();
    // 4 bytes per vertex index and 8 per weight, and 4 per point for the offsets.
    let stencil_bytes = terms * 12 + layout.point_count() * 4;
    println!(
        "{option:?}: layout {:?} (median of {LAYOUT_RUNS}, fastest {:?}), {} faces, {} points, {} terms, stencils {:.1} MB",
        layout_time,
        layout_times[0],
        layout.face_count(),
        layout.point_count(),
        terms,
        stencil_bytes as f64 / 1e6
    );

    assert_within("the faces of the layout", option, layout.face_count(), bounds.faces);
    assert_within("the points of the layout", option, layout.point_count(), bounds.points);
    assert_within("the terms of the layout", option, terms, bounds.terms);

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
    let total_control_points = control_points(&complex, |_| true);
    println!("  control points of the surface: {total_control_points}");
    assert_within(
        "the control points of the surface",
        option,
        total_control_points,
        bounds.control_points,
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
    let started = Instant::now();
    let mesh = layout.mesh(&complex, MESH_DENSITY);
    println!(
        "  mesh at the density {MESH_DENSITY}: {:?}, {} triangles",
        started.elapsed(),
        mesh.triangle_count()
    );
    assert_within(
        "the triangles of the mesh",
        option,
        mesh.triangle_count(),
        SUBD_TRIANGLES_MAX,
    );
    let drags = [
        (
            "scattered",
            scattered,
            bounds.scattered_faces,
            bounds.scattered_control_points,
        ),
        (
            "in one region",
            region,
            bounds.region_faces,
            bounds.region_control_points,
        ),
    ];
    for (kind, moved, faces_bound, control_points_bound) in drags {
        let mut moved_positions = positions.clone();
        for &v in &moved {
            moved_positions[v] =
                moved_positions[v] + Vec3::new(random.between(-0.01, 0.01), random.between(-0.01, 0.01), 0.01);
        }
        let after = layout.update(&complex, &moved_positions, &moved).expect("an update");
        let unchanged = |index: usize| Arc::ptr_eq(&after.faces()[index], &complex.faces()[index]);
        let rebuilt = (0..complex.faces().len()).filter(|&index| !unchanged(index)).count();
        let rebuilt_control_points = control_points(&after, |index| !unchanged(index));
        assert_within("the faces an update makes again", option, rebuilt, faces_bound);
        assert_within(
            "the control points an update makes again",
            option,
            rebuilt_control_points,
            control_points_bound,
        );
        let updated_mesh = layout.update_mesh(&mesh, &complex, &after);
        let meshes_rebuilt = updated_mesh
            .faces
            .iter()
            .zip(&mesh.faces)
            .filter(|(a, b)| !Arc::ptr_eq(a, b))
            .count();
        assert_eq!(
            meshes_rebuilt, rebuilt,
            "{option:?}: the meshes made again are those of the faces that changed, no more"
        );
        let [surface_time, mesh_time, release_time] =
            drag_frame_medians(&layout, &complex, &mesh, &positions, &moved_positions, &moved);
        println!(
            "  a frame of {} moved vertices {kind}: surface {surface_time:?}, meshes {mesh_time:?}, release \
             {release_time:?} (medians of {DRAG_FRAMES}); {rebuilt} of {} faces and {rebuilt_control_points} control \
             points made again",
            moved.len(),
            complex.faces().len(),
        );
    }
}

#[test]
fn the_merged_layout_and_surface_of_a_large_cage_stay_within_the_counters_of_their_work() {
    // The values measured on the large cage; `counter_bound` adds the margin.
    let merged = Bounds {
        faces: counter_bound(1350),
        points: counter_bound(38650),
        terms: counter_bound(241450),
        control_points: counter_bound(105750),
        scattered_faces: counter_bound(455),
        scattered_control_points: counter_bound(51823),
        region_faces: counter_bound(33),
        region_control_points: counter_bound(2965),
    };
    measure(&checked_large_cage(), SubdFaces::Merged, &merged);
}

#[test]
fn the_layout_and_surface_of_a_large_cage_with_a_face_per_cage_face_stay_within_the_counters_of_their_work() {
    // The values measured on the large cage; `counter_bound` adds the margin.
    let per_cage_face = Bounds {
        faces: counter_bound(15000),
        points: counter_bound(38650),
        terms: counter_bound(241450),
        control_points: counter_bound(329400),
        scattered_faces: counter_bound(2338),
        scattered_control_points: counter_bound(51370),
        region_faces: counter_bound(246),
        region_control_points: counter_bound(5358),
    };
    measure(&checked_large_cage(), SubdFaces::PerCageFace, &per_cage_face);
}

/// The large cage, checked to be valid and to have its 200 irregular vertices.
fn checked_large_cage() -> Cage {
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
    cage
}
