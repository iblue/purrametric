//! The Hollow of a SubD box opened at NURBS Faces (bug reports 2026-12-07-232506 and 2026-12-08-001849, and the box
//! opened at a Face of each kind under `parts/subd/hollow/`): the volume of the Body the kernel measures against
//! estimates it does not make from the Boolean. The opened Face and its neighbours lie on one smooth surface, and the
//! offset subtracted from the box shares the opened Face with it: the intersection of their Faces decides contact on
//! the Faces, a point where two of them share only a corner, not the continuations of their surfaces.
//!
//! Two estimates: the volume the tessellation of the Body encloses (the signed tetrahedra its triangles span with the
//! origin, the triangles counterclockwise seen from outside), and for the first report the volume of the box less that
//! of its offset, both measured before the Boolean by the analysis of the bug report.

use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_features::Part;
use pm_numerics::LINEAR_RESOLUTION;
use pm_testing::{BugFiles, in_parallel, processors, repository_parts};

/// The chord of the tessellation of the estimate, in mm: the Faces of the box curve with radii from about 5 mm, so
/// the mesh lies within a few thousandths of a millimetre of them.
const MESH_CHORD: f64 = 0.005;

/// The largest angle between the normals of neighbouring points of the tessellation, in rad.
const MESH_ANGLE: f64 = 0.1;

/// The relative tolerance of the volume against the volume of its tessellation: the mesh is inscribed in the
/// surface, so it lies below the volume by about its chord times the area of the Body (2,800 mm² of a Body of
/// 2,700 mm³ at a chord of 0.005 mm: 5·10⁻³ at most).
const MESH_VOLUME_TOLERANCE: f64 = 5e-3;

/// The volume of the SubD box of the first report and of its offset (2 mm inward, open at the opened Face), in mm³,
/// as the kernel measured both Bodies before the Boolean in the analysis of the report: the Hollow is their
/// difference.
const BOX_VOLUME: f64 = 6294.7094;

/// See [`BOX_VOLUME`].
const OFFSET_VOLUME: f64 = 3598.4873;

/// The relative tolerance of the volume against the difference of the box and its offset: both were written with
/// four decimals, 10⁻⁴ mm³ against 2,700 mm³.
const DIFFERENCE_TOLERANCE: f64 = 1e-7;

/// The part test `name` (below `parts/`) regenerated, and the volume of its one Body after the last feature.
fn hollow(name: &str) -> (Part, f64) {
    let file = repository_parts().join(format!("{name}.part.json"));
    let content = std::fs::read_to_string(&file).unwrap_or_else(|e| panic!("{}: {e}", file.display()));
    let sink = Arc::new(BugFiles::new(
        std::env::temp_dir().join("pm-hollow-of-a-subd-box-test"),
        "hollow-of-a-subd-box".to_string(),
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
        .unwrap_or_else(|failure| panic!("{name} builds: {failure:?}"));
    let state = part.state_after(part.features().len() - 1).expect("computed");
    assert_eq!(state.bodies().len(), 1, "{name}: one Body");
    let volume = state
        .world()
        .body(state.bodies()[0])
        .mass_properties(LINEAR_RESOLUTION)
        .expect("converges")
        .volume;
    (part, volume)
}

/// The volume the tessellation of the one Body of the last state of `part` encloses.
fn mesh_volume(part: &Part) -> f64 {
    let state = part.state_after(part.features().len() - 1).expect("computed");
    let quality = pm_analysis::MeshQuality::new(MESH_CHORD, MESH_ANGLE);
    let mut six_volume = 0.0;
    let faces: Vec<_> = state.world().body(state.bodies()[0]).faces().map(|f| f.id()).collect();
    for mesh in state.world().meshes(&faces, quality) {
        assert!(mesh.complete, "the mesh of every Face meets its quality");
        for t in mesh.triangles.chunks(3) {
            let [a, b, c] = [t[0], t[1], t[2]].map(|k| mesh.points[k as usize]);
            six_volume += a.dot(b.cross(c));
        }
    }
    six_volume / 6.0
}

/// Asserts that `found` lies within `tolerance` of `expected` relative to `expected`.
fn assert_near(what: &str, found: f64, expected: f64, tolerance: f64) {
    assert!(
        (found - expected).abs() <= tolerance * expected.abs(),
        "{what}: {found} against the estimate {expected}"
    );
}

#[test]
fn the_hollow_of_the_first_report_is_the_box_less_its_offset_and_what_its_mesh_encloses() {
    let (part, volume) = hollow("bugs/report-232506-hollow-of-a-subd-box-open-at-one-face");
    assert_near(
        "the box less its offset",
        volume,
        BOX_VOLUME - OFFSET_VOLUME,
        DIFFERENCE_TOLERANCE,
    );
    assert_near("the mesh", mesh_volume(&part), volume, MESH_VOLUME_TOLERANCE);
}

#[test]
fn the_hollows_open_at_other_faces_enclose_what_their_meshes_enclose() {
    let names = [
        "bugs/report-001849-hollow-of-a-subd-box-open-at-many-faces",
        "subd/hollow/box-open-at-a-bottom-face",
        "subd/hollow/box-open-at-a-side-face",
        "subd/hollow/box-open-at-a-cap-face",
        "subd/hollow/box-open-at-a-strip-face",
    ];
    // The parts are independent: each is built and measured on a thread of its own.
    in_parallel(&names, processors(), |&name| {
        let (part, volume) = hollow(name);
        assert_near(name, mesh_volume(&part), volume, MESH_VOLUME_TOLERANCE);
    });
}
