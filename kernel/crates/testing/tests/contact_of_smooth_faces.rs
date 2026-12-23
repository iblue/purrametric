//! The check of interference of a light that lies in a slot of a smooth shell. The walls of the light and of the slot
//! are the same extruded outline, and the outer and inner Faces of both are cut from the same smooth surfaces, so that
//! every Edge of the light lies on one of the slot, and the intersections of their Faces run along the common Edges and
//! end a rounding beyond their Vertices, at corners of the Faces with a small angle.

use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_api::file::assembly::read_assembly;
use pm_assembly::InterferenceOptions;
use pm_geometry::Surface;
use pm_operations::{Contact, InterferenceCache, Meeting};
use pm_testing::BugFiles;

/// The assembly: the component of the shell, then that of the light.
const LIGHT_IN_A_SLOT: &str = include_str!("../testdata/light-in-a-slot-of-a-shell.purrasm");

/// How far the area of the contact may lie from that of the walls of the light, relative to it: the corners of the
/// cages of both are written with four decimals, 10⁻⁴ mm against walls 2.5 mm high.
const AREA_TOLERANCE: f64 = 1e-3;

#[test]
fn a_light_in_a_slot_of_a_smooth_shell_touches_it_along_its_walls() {
    let sink = Arc::new(BugFiles::new(
        std::env::temp_dir().join("pm-contact-of-smooth-faces-test"),
        "contact-of-smooth-faces".to_string(),
    ));
    let mut document = read_assembly(LIGHT_IN_A_SLOT, &pm_font::NoFonts, sink).expect("the assembly reads");
    document.regenerate();
    let options = InterferenceOptions {
        contacts: true,
        ..InterferenceOptions::default()
    };
    let check = document
        .interference(&[], options, &mut InterferenceCache::default())
        .expect("every occurrence");
    assert_eq!((check.solids.len(), check.pairs.len()), (2, 1));
    let Meeting::Decided {
        shared: None,
        contact: Some(Contact::Area { area }),
    } = check.pairs[0].meeting
    else {
        panic!("the light touches the shell, not {:?}", check.pairs[0].meeting);
    };
    // The independent measure: the walls of the light are its extruded faces, all of them on walls of the slot.
    let light = document.root_assembly().components()[1].definition;
    let part = document.definition(light).part().expect("the light is a part");
    let state = part.state_after(part.features().len() - 1).expect("computed");
    let walls: f64 = state
        .world()
        .body(state.bodies()[0])
        .faces()
        .filter(|face| !matches!(face.surface(), Surface::Nurbs(_)))
        .map(|face| face.area().expect("converges"))
        .sum();
    assert!(
        (area - walls).abs() <= AREA_TOLERANCE * walls,
        "the contact has the area {area}, the walls of the light {walls}"
    );
}
