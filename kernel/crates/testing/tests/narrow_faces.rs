//! The mesh of a Body with Faces narrower than the chord: a band cut from a smooth shell, from which a second shell,
//! two cylinders and a turned body are subtracted. Two of its Faces lie between two Edges from one Vertex to another
//! that bow by about 0.013 mm and lie about 0.006 mm apart. At a chord above that both Edges are one straight side, and
//! the Face has no triangle.

use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_analysis::{BodyMesh, MeshQuality};
use pm_features::Part;
use pm_testing::{BugFiles, repository_parts};

/// The part, below `parts/`.
const BAND: &str = "bugs/a-band-of-a-subd-shell-less-the-shell-inside-it-with-faces-narrower-than-the-chord";

/// The chords of the meshes, in mm: those the app asks for from about 0.5 mm per pixel on, down to one at which the
/// narrow Faces have triangles.
const CHORDS: [f64; 6] = [0.25, 0.125, 0.0625, 0.03125, 0.015625, 0.0078125];

/// The angle of the meshes, in rad: the one the app asks for.
const ANGLE: f64 = 0.2;

/// The most triangles of a mesh of the test, far above what the finest chord takes.
const BUDGET: usize = 1 << 20;

/// The accuracy of the volume of the Body, in mm³: far below the smallest bound it is compared within, the finest
/// chord times the area.
const VOLUME_ACCURACY: f64 = 1e-2;

#[test]
fn a_band_with_faces_narrower_than_the_chord_has_a_closed_mesh_at_every_chord() {
    let file = repository_parts().join(format!("{BAND}.part.json"));
    let content = std::fs::read_to_string(&file).unwrap_or_else(|e| panic!("{}: {e}", file.display()));
    let sink = Arc::new(BugFiles::new(
        std::env::temp_dir().join("pm-narrow-faces-test"),
        "narrow-faces".to_string(),
    ));
    let opened = pm_api::file::read_part(&content, &pm_font::NoFonts).expect("the part reads");
    let mut part = Part::restore(
        sink,
        opened.features,
        opened.rollback,
        opened.counters,
        opened.variables,
    )
    .expect("the variables of the part apply");
    part.regenerate(0)
        .unwrap_or_else(|failure| panic!("{BAND} builds: {failure:?}"));
    let state = part.state_after(part.features().len() - 1).expect("computed");
    assert_eq!(state.bodies().len(), 1, "the band alone is left");
    let body = state.world().body(state.bodies()[0]);
    let area = body.area(VOLUME_ACCURACY).expect("converges");
    let volume = body.mass_properties(VOLUME_ACCURACY).expect("converges").volume;
    let without_triangle = CHORDS.map(|chord| {
        let mesh = BodyMesh::new(body, MeshQuality::new(chord, ANGLE), BUDGET).expect("every Face is meshed");
        assert!(mesh.mesh().unpaired_sides().is_empty(), "closed at a chord of {chord}");
        let enclosed = mesh.mesh().volume();
        assert!(
            (enclosed - volume).abs() <= chord * area,
            "the mesh at a chord of {chord} encloses {enclosed} of {volume}"
        );
        body.faces().count() - mesh.faces().len()
    });
    assert_eq!(without_triangle[0], 2, "the two narrow Faces: {without_triangle:?}");
    assert_eq!(without_triangle[5], 0, "every Face has triangles: {without_triangle:?}");
}
