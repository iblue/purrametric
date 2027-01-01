//! The layout as a cache, the orientation of the faces and the errors of the conversion.

use std::sync::Arc;

use pm_numerics::{SplitMix64, Vec3, cos, sin};

use crate::builder::CageBuilder;
use crate::cage::Cage;
use crate::complex::SubdFaces;
use crate::sharpness::Sharpness;
use crate::subd_error::SubdError;
use crate::surface_support::{jittered, prism, sphere, torus, tube, two_cubes};
use crate::test_support::{cube, grid, tagged};

/// The factor on the heights of a cube of side 2 that leaves it 1.5 · 10⁻⁵ thick: more than the linear resolution of its
/// faces, and a volume of 6 · 10⁻⁵ against the tolerance of 8 · 10⁻⁵ for its size.
const THIN: f64 = 0.75e-5;

#[test]
fn the_layout_of_a_version_is_kept_and_survives_a_change_of_positions() {
    let cage = grid(3, 3, |i, j| 0.1 * (i * j) as f64);
    let layout = cage.layout(SubdFaces::Merged).expect("a layout");
    let compact = cage.compact_layout().expect("a compact layout");
    assert_eq!(compact.faces_option(), SubdFaces::Merged);
    assert!(!Arc::ptr_eq(&layout, &compact));
    assert!(Arc::ptr_eq(&layout, &cage.layout(SubdFaces::Merged).expect("kept")));
    let mut builder = CageBuilder::new(&cage);
    let vertex = cage.vertices().next().expect("a vertex").0;
    builder.set_position(vertex, Vec3::new(0.1, 0.2, 0.3));
    let moved = builder.finish().cage;
    assert!(Arc::ptr_eq(&layout, &moved.layout(SubdFaces::Merged).expect("kept")));
    assert!(Arc::ptr_eq(&compact, &moved.compact_layout().expect("kept")));
    // The other option is another layout.
    let per_face = cage.layout(SubdFaces::PerCageFace).expect("a layout");
    assert!(!Arc::ptr_eq(&layout, &per_face));
}

#[test]
fn a_change_of_tags_or_of_connectivity_is_a_new_layout() {
    let cage = grid(3, 3, |_, _| 0.0);
    let layout = cage.layout(SubdFaces::Merged).expect("a layout");
    let creased = tagged(&cage, 3, &[((1, 1), (2, 1))], Sharpness::Crease);
    assert!(!Arc::ptr_eq(
        &layout,
        &creased.layout(SubdFaces::Merged).expect("a layout")
    ));
    let mut builder = CageBuilder::new(&cage);
    let vertex = crate::test_support::grid_vertex(&cage, 3, 1, 1);
    builder.set_corner(vertex, true);
    let cornered = builder.finish().cage;
    let with_corner = cornered.layout(SubdFaces::Merged).expect("a layout");
    assert!(!Arc::ptr_eq(&layout, &with_corner));
    assert!(with_corner.face_count() > layout.face_count());
    let bigger = grid(4, 3, |_, _| 0.0);
    assert!(!Arc::ptr_eq(
        &layout,
        &bigger.layout(SubdFaces::Merged).expect("a layout")
    ));
}

#[test]
fn a_cage_without_a_face_has_no_surface() {
    assert_eq!(Cage::new().layout(SubdFaces::Merged).err(), Some(SubdError::Empty));
    assert_eq!(Cage::new().compact_layout().err(), Some(SubdError::Empty));
}

#[test]
fn the_faces_of_a_cage_with_positive_volume_are_not_reversed_and_those_of_a_turned_inside_out_cage_are() {
    let cage = cube();
    let complex = cage
        .layout(SubdFaces::Merged)
        .expect("a layout")
        .surface(&cage.positions())
        .expect("a surface");
    assert!(complex.faces().iter().all(|face| !face.reversed));
    // The same cube with every face run the other way: the volume is negative.
    let mut builder = CageBuilder::new(&Cage::new());
    let ids: Vec<_> = cage.vertices().map(|(_, v)| builder.add_vertex(v.position())).collect();
    for (_, face) in cage.faces() {
        let corners: Vec<_> = face
            .corners()
            .iter()
            .rev()
            .map(|&c| ids[cage.vertex(c).number() as usize - 1])
            .collect();
        builder.add_face(&corners);
    }
    let inside_out = builder.finish().cage;
    inside_out.check().expect("a valid cage");
    let complex = inside_out
        .layout(SubdFaces::Merged)
        .expect("a layout")
        .surface(&inside_out.positions())
        .expect("a surface");
    assert!(complex.faces().iter().all(|face| face.reversed));
}

#[test]
fn only_the_closed_component_with_negative_volume_is_reversed() {
    // Two cubes, the second one inside out.
    let cage = two_cubes(3.0);
    let mut builder = CageBuilder::new(&Cage::new());
    let ids: Vec<_> = cage.vertices().map(|(_, v)| builder.add_vertex(v.position())).collect();
    for (n, (_, face)) in cage.faces().enumerate() {
        let mut corners: Vec<_> = face
            .corners()
            .iter()
            .map(|&c| ids[cage.vertex(c).number() as usize - 1])
            .collect();
        if n >= 6 {
            corners.reverse();
        }
        builder.add_face(&corners);
    }
    let mixed = builder.finish().cage;
    let complex = mixed
        .layout(SubdFaces::Merged)
        .expect("a layout")
        .surface(&mixed.positions())
        .expect("a surface");
    let reversed: Vec<bool> = complex
        .components()
        .iter()
        .map(|c| complex.faces()[c.faces.start].reversed)
        .collect();
    assert_eq!(reversed, vec![false, true]);
    assert!(complex.components().iter().all(|c| {
        complex.faces()[c.faces.clone()]
            .iter()
            .all(|f| f.reversed == complex.faces()[c.faces.start].reversed)
    }));
}

#[test]
fn a_sheet_is_never_reversed() {
    let cage = grid(3, 3, |_, _| 0.0);
    let complex = cage
        .layout(SubdFaces::Merged)
        .expect("a layout")
        .surface(&cage.positions())
        .expect("a surface");
    assert!(!complex.faces()[0].reversed);
}

#[test]
fn a_closed_component_thinner_than_the_resolution_has_no_volume() {
    let cage = cube();
    let mut builder = CageBuilder::new(&cage);
    let ids: Vec<_> = cage.vertices().map(|(id, _)| id).collect();
    for id in ids {
        let p = cage.vertex(id).position();
        // A thickness above the linear resolution, so that no face is degenerate, with a volume below its tolerance.
        builder.set_position(id, Vec3::new(p.x, p.y, p.z * THIN));
    }
    let flat = builder.finish().cage;
    let error = flat
        .layout(SubdFaces::Merged)
        .expect("a layout")
        .surface(&flat.positions())
        .expect_err("no volume");
    assert!(matches!(error, SubdError::ZeroVolume { .. }), "{error:?}");
}

#[test]
fn faces_whose_vertices_coincide_are_degenerate() {
    let cage = cube();
    let mut builder = CageBuilder::new(&cage);
    let (a, b) = (
        cage.vertex_by_number(1).expect("a vertex"),
        cage.vertex_by_number(2).expect("a vertex"),
    );
    builder.set_position(b, cage.vertex(a).position());
    let collapsed = builder.finish().cage;
    let error = collapsed
        .layout(SubdFaces::Merged)
        .expect("a layout")
        .surface(&collapsed.positions())
        .expect_err("a degenerate face");
    match error {
        SubdError::Degenerate { faces } => assert!(!faces.is_empty()),
        other => panic!("{other:?}"),
    }
}

#[test]
fn a_surface_that_folds_over_names_the_faces_of_its_cells() {
    let cage = grid(3, 3, |_, _| 0.0);
    let mut builder = CageBuilder::new(&cage);
    // The vertex in the middle pulled far beyond the opposite side: the faces around it fold over.
    builder.set_position(
        crate::test_support::grid_vertex(&cage, 3, 1, 1),
        Vec3::new(-6.0, -6.0, 0.0),
    );
    let folded = builder.finish().cage;
    let error = folded
        .layout(SubdFaces::Merged)
        .expect("a layout")
        .surface(&folded.positions())
        .expect_err("a fold");
    match error {
        SubdError::Fold { faces } => assert!(!faces.is_empty()),
        other => panic!("{other:?}"),
    }
}

#[test]
fn a_band_that_closes_with_a_shift_is_cut_into_a_tube_and_converts() {
    // A torus built of a grid of 4 × 3 faces whose last column is glued to the first with the rows shifted by one.
    let (nx, ny) = (4usize, 3usize);
    let mut builder = CageBuilder::new(&Cage::new());
    let mut ids = Vec::new();
    for i in 0..nx {
        for j in 0..ny {
            let (theta, phi) = (
                std::f64::consts::TAU * i as f64 / nx as f64,
                std::f64::consts::TAU * j as f64 / ny as f64,
            );
            let radius = 3.0 + cos(phi);
            ids.push(builder.add_vertex(Vec3::new(radius * cos(theta), radius * sin(theta), sin(phi))));
        }
    }
    let at = |i: usize, j: usize| {
        if i == nx {
            ids[(j + 1) % ny]
        } else {
            ids[i * ny + j % ny]
        }
    };
    for i in 0..nx {
        for j in 0..ny {
            builder.add_face(&[at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)]);
        }
    }
    let twisted = builder.finish().cage;
    if twisted.check().is_err() {
        // The gluing needs the vertices to be distinct: with 3 rows it is.
        panic!("the twisted torus is a valid cage");
    }
    let complex = twisted
        .layout(SubdFaces::Merged)
        .expect("a layout")
        .surface(&twisted.positions())
        .expect("a surface");
    // One face periodic in one direction, whose two ring sides are one edge.
    assert_eq!((complex.faces().len(), complex.edges().len()), (1, 1));
    assert_eq!(complex.euler_characteristic(), 0);
}

#[test]
fn the_layout_of_every_kind_of_cage_builds_for_random_tags() {
    let sources = [
        ("sphere", sphere(6, 4, 1.0)),
        ("prism", prism(5, 1.0, 1.0)),
        ("cube", cube()),
        ("tube", tube(5, 3, 1.0, 2.0)),
        ("torus", torus(5, 4, 3.0, 1.0)),
        ("grid", grid(5, 4, |i, j| 0.1 * ((i + j) % 3) as f64)),
    ];
    for (name, source) in &sources {
        for seed in 0..12u64 {
            let mut random = SplitMix64::new(100 + seed);
            let cage = jittered(source, 0.03, seed);
            let mut builder = CageBuilder::new(&cage);
            let edges: Vec<_> = cage.edges().map(|(id, _)| id).collect();
            for id in edges {
                match random.below(6) {
                    0 => builder.set_sharpness(id, Sharpness::Crease),
                    1 => builder.set_sharpness(id, Sharpness::Semi(0.25 + random.below(15) as f32 * 0.25)),
                    _ => {}
                }
            }
            let vertices: Vec<_> = cage.vertices().map(|(id, _)| id).collect();
            for id in vertices {
                if random.below(8) == 0 {
                    builder.set_corner(id, true);
                }
            }
            let tagged = builder.finish().cage;
            for option in [SubdFaces::Merged, SubdFaces::PerCageFace] {
                match tagged.layout(option) {
                    Ok(layout) => match layout.surface(&tagged.positions()) {
                        Ok(complex) => {
                            assert!(!complex.faces().is_empty(), "{name} {seed}");
                            assert_eq!(
                                complex.euler_characteristic(),
                                crate::surface_support::cage_characteristic(&tagged),
                                "{name} {seed} {option:?}"
                            );
                        }
                        // Random tags can make a cell fold or a fan unsupported: a clean refusal, never a panic.
                        Err(SubdError::Fold { .. }) => {}
                        Err(other) => panic!("{name} {seed}: {other:?}"),
                    },
                    Err(SubdError::FanUnsupported { .. }) => {}
                    Err(other) => panic!("{name} {seed}: {other:?}"),
                }
            }
        }
    }
}
