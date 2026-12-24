//! The blends the import recognizes on a body read from a file that another kernel wrote: the bin of the part tests,
//! whose rounds and chamfers no record of this kernel ever named.

use std::collections::BTreeMap;

use pm_exchange::read_step;
use pm_geometry::{BlendSection, Surface};
use pm_naming::{Name, Token};
use pm_operations::ImportCell;
use pm_oriented_geometry::prelude::*;
use pm_testing::repository_parts;
use pm_topology::{BlendKind, World};

/// The part test whose first feature imports the bin.
const BIN: &str = "bugs/report-180125-the-floor-of-a-compartment-of-an-imported-bin-raised-past-its-walls";

/// How many hundredths of a millimetre a size is: what the sizes of the bin are told apart by.
fn hundredths(size: f64) -> i64 {
    (size * 100.0).round() as i64
}

/// The text of the file that the first feature of the part test `test` imports.
fn imported_text(test: &str) -> String {
    let path = repository_parts().join(format!("{test}.part.json"));
    let part: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(&path).expect("the part test exists")).expect("a part file");
    part["features"][0]["text"]
        .as_str()
        .expect("the first feature imports a file")
        .to_string()
}

/// A name for every object of a file, numbered by its kind and index.
fn import_name(cell: ImportCell) -> Option<Name> {
    let (token, index) = match cell {
        ImportCell::Body(i) => (Token::Body, i),
        ImportCell::Face(i) => (Token::Face, i),
        ImportCell::Edge(i) => (Token::Line, i),
        ImportCell::Vertex(i) => (Token::Point, i),
    };
    Some(Name::numbered(
        None,
        token,
        u32::try_from(index).expect("few objects") + 1,
    ))
}

#[test]
fn the_bin_read_from_a_file_records_its_rounds_and_chamfers_and_neither_its_walls_nor_its_tapered_corners() {
    let mut world = World::new();
    let bodies = read_step(imported_text(BIN).as_bytes(), &mut world, import_name).expect("the file imports");
    let body = world.body(bodies[0]);
    assert_eq!(body.faces().count(), 182);
    let mut rounds: BTreeMap<i64, usize> = BTreeMap::new();
    let mut chamfers: BTreeMap<[i64; 2], usize> = BTreeMap::new();
    let mut cones = [0, 0];
    for face in body.faces() {
        let is_cone = matches!(face.surface(), Surface::Cone(_));
        let upright_plane =
            matches!(face.surface(), Surface::Plane(_)) && face.normal(face.uv_box().center()).z.abs() < 1e-9;
        match face.blend() {
            Some(BlendKind::Section(section, None)) => match section.as_ref() {
                BlendSection::Chamfer(..) => {
                    let offsets = section
                        .constant_offsets()
                        .expect("a chamfer read from faces is constant");
                    *chamfers.entry(offsets.map(hundredths)).or_default() += 1;
                    assert!(!upright_plane, "a wall is no chamfer");
                    cones[0] += usize::from(is_cone);
                }
                BlendSection::Ball { .. } => {
                    let radius = section.constant_size().expect("a round read from faces is constant");
                    *rounds.entry(hundredths(radius)).or_default() += 1;
                    assert!(!is_cone, "a cone is no round of one radius");
                }
                BlendSection::EdgeChord(_) => panic!("a chamfer read from faces is measured by its offsets"),
            },
            Some(other) => panic!("a body read from a file records {other:?}"),
            None => cones[1] += usize::from(is_cone),
        }
    }
    // The rounds: 0.1 along the top of the lip (four cylinders and the four fitted faces where they turn around the
    // corners), 0.8 and four of 1.6 in the corners of the lip, 1.6 at the 16 corners of the feet, 3.15 and 3.75 at
    // the inner and the outer corners of the bin.
    assert_eq!(
        rounds,
        BTreeMap::from([(10, 8), (80, 4), (160, 20), (315, 4), (375, 4)])
    );
    // The chamfers: 0.8 around the bottom of each foot and 2.15 between the feet, flats and the cones on the rounds.
    // The four walls of the lip, each the chord between the slopes above and below it, are none: they go on into the
    // rounds of the corners of the lip.
    assert_eq!(chamfers, BTreeMap::from([([80, 80], 32), ([215, 215], 20)]));
    // The 28 cones of the chamfers; the 16 cones where a slope of 45 degrees turns around a corner between two
    // coaxial rounds are the taper of a rounded corner, tangent to the slopes beside them, and record nothing.
    assert_eq!(cones, [28, 16]);
}
