//! Tests of the writing and reading of STL: the binary and the ASCII layout, the file read back as a reader sees it
//! (closed, oriented, the numbers written), the deviation resolved and refused where it leaves no chord, the rounding
//! far from the origin, the limits of the size and the quality, and the failures.

use std::f64::consts::TAU;

use pm_analysis::prelude::*;
use pm_analysis::{BodyMesh, MeshQuality};
use pm_geometric_algorithms::TriangleMesh;
use pm_geometry::Line;
use pm_naming::Token;
use pm_numerics::{LINEAR_RESOLUTION, Transform, Vec3, single_precision_rounding};
use pm_operations::prelude::*;
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, Direction, World};

use crate::step_write_tests::named as named_as;
use crate::step_write_tests::{
    by_cell, circle, cube_with_a_nurbs_top, extruded, half_annulus, half_disc, import_name, polygon, rational_profiles,
    revolved, sheet,
};
use crate::stl::{STL_COUNT_BYTES, STL_HEADER_BYTES, STL_TRIANGLE_BYTES, file_numbers};
use crate::{
    ASCII_FACET_MAX_BYTES, ExchangeBody, STL_HEADER, StlAccuracy, StlDeviation, StlFormat, StlOptions, StlReadError,
    StlSolid, StlWriteError, WrittenStl, read_stl, write_stl,
};

/// The angle of the tests, that of the standard accuracy.
const ANGLE: f64 = 0.3;

/// The fraction of the tests, that of the standard accuracy.
const FRACTION: f64 = 1.0 / 2500.0;

/// The most bytes of a file of the tests: far above what their bodies need.
const MAX_BYTES: usize = 1 << 26;

/// Options of `format` at the standard accuracy.
fn standard(format: StlFormat) -> StlOptions {
    StlOptions {
        accuracy: StlAccuracy {
            deviation: StlDeviation::Relative { fraction: FRACTION },
            angle: ANGLE,
        },
        format,
        max_bytes: MAX_BYTES,
    }
}

/// Options of `format` with the absolute `deviation`.
fn absolute(deviation: f64, format: StlFormat) -> StlOptions {
    StlOptions {
        accuracy: StlAccuracy {
            deviation: StlDeviation::Absolute { deviation },
            angle: ANGLE,
        },
        format,
        max_bytes: MAX_BYTES,
    }
}

/// The rectangle from `min` with the sides `x` and `y` in the ground plane.
fn rectangle(min: Vec3, x: f64, y: f64) -> Vec<Vec3> {
    vec![
        min,
        min + Vec3::new(x, 0.0, 0.0),
        min + Vec3::new(x, y, 0.0),
        min + Vec3::new(0.0, y, 0.0),
    ]
}

/// A block of 4 × 3 × 2 mm from `min` with a hole of radius 1 through it.
fn block_with_a_hole(min: Vec3) -> (World, BodyId) {
    let hole = circle(min + Vec3::new(2.0, 1.5, 0.0), 1.0, Direction::Against);
    extruded(&[polygon(&rectangle(min, 4.0, 3.0)), hole], Vec3::new(0.0, 0.0, 2.0))
}

/// `bodies` named "Body 1", "Body 2", … for the file.
fn named<'n>(bodies: &[BodyId], names: &'n [String]) -> Vec<ExchangeBody<'n>> {
    bodies
        .iter()
        .zip(names)
        .map(|(&body, name)| ExchangeBody { body, name })
        .collect()
}

/// The names "Body 1", "Body 2", … of `n` bodies.
fn names(n: usize) -> Vec<String> {
    (1..=n).map(|i| format!("Body {i}")).collect()
}

/// The rounding r of a file of `body` alone: at the largest magnitude of a coordinate of its box, widened by its
/// tolerance.
fn rounding_of(world: &World, body: BodyId) -> f64 {
    let solid = world.body(body);
    let reach = solid.bounding_box(&Transform::IDENTITY);
    let extent = [reach.min, reach.max]
        .iter()
        .flat_map(|p| [p.x.abs(), p.y.abs(), p.z.abs()])
        .fold(0.0, f64::max);
    single_precision_rounding(extent + solid.largest_tolerance())
}

/// Writes `bodies` with `options` and checks the file as a reader sees it: the triangles and the numbers those of the
/// meshes of the bodies at the chord of the file, rounded to `f32`, body after body; per body its triangles joined by
/// their numbers closed, every piece of them with the Euler characteristic of its shell; every normal of length 1 on
/// the side of the winding, or zero; in an ASCII file a solid per body with its name; written again, the same bytes.
/// Returns the file and what was read.
fn checked(world: &World, bodies: &[BodyId], options: &StlOptions) -> (WrittenStl, Vec<StlSolid>) {
    let names = names(bodies.len());
    let solids = named(bodies, &names);
    let written = write_stl(world, &solids, options).expect("the solids are written");
    assert_eq!(
        write_stl(world, &solids, options).as_ref(),
        Ok(&written),
        "deterministic"
    );
    assert!(written.bytes.len() <= options.max_bytes);
    let read = read_stl(&written.bytes).expect("reads back");
    match options.format {
        StlFormat::Binary => assert_eq!(read.len(), 1),
        StlFormat::Ascii => {
            assert_eq!(read.len(), bodies.len());
            for (solid, name) in read.iter().zip(&names) {
                assert_eq!(solid.name.as_deref(), Some(name.as_str()));
            }
        }
    }
    let rounded = |p: Vec3| {
        let [x, y, z] = file_numbers(p).map(|bits| f64::from(f32::from_bits(bits)));
        Vec3::new(x, y, z)
    };
    let mut triangles: Vec<([Vec3; 3], Vec3)> = Vec::new();
    for solid in &read {
        assert_eq!(
            solid.facets,
            solid.mesh.triangles().len(),
            "no triangle without three points"
        );
        triangles.extend((0..solid.facets).map(|t| (solid.mesh.corners(t), solid.normals[t])));
    }
    assert_eq!(written.triangles as usize, triangles.len());
    for &([a, b, c], normal) in &triangles {
        if normal != Vec3::ZERO {
            assert!((normal.length() - 1.0).abs() < 1e-6, "a unit normal, got {normal:?}");
            assert!(
                normal.dot((b - a).cross(c - a)) > 0.0,
                "the normal on the side of the winding"
            );
        }
    }
    let quality = MeshQuality::new(written.chord, options.accuracy.angle);
    let mut rest = triangles.as_slice();
    for &b in bodies {
        let mesh = BodyMesh::new(world.body(b), quality, usize::MAX)
            .expect("meshed")
            .joined(file_numbers);
        let n = mesh.mesh().triangles().len();
        let (own, after) = rest.split_at(n);
        rest = after;
        for (t, (corners, _)) in own.iter().enumerate() {
            assert_eq!(
                *corners,
                mesh.mesh().corners(t).map(rounded),
                "the triangles and numbers of the mesh"
            );
        }
        let points: Vec<Vec3> = own.iter().flat_map(|(corners, _)| *corners).collect();
        let sides = (0..n as u32).map(|t| [3 * t, 3 * t + 1, 3 * t + 2]).collect();
        let (body, _) = TriangleMesh::new(points, sides).joined(file_numbers);
        assert!(
            body.unpaired_sides().is_empty(),
            "the triangles of a body are closed and oriented"
        );
        let mut characteristics: Vec<i64> = body.pieces().iter().map(TriangleMesh::euler_characteristic).collect();
        let mut genera: Vec<i64> = world
            .body(b)
            .shells()
            .map(|s| 2 - 2 * s.genus().expect("a genus") as i64)
            .collect();
        characteristics.sort_unstable();
        genera.sort_unstable();
        assert_eq!(characteristics, genera);
    }
    assert!(rest.is_empty());
    (written, read)
}

#[test]
fn a_binary_file_is_its_header_its_count_and_fifty_bytes_per_triangle() {
    let (world, block) = block_with_a_hole(Vec3::ZERO);
    let (written, read) = checked(&world, &[block], &standard(StlFormat::Binary));
    let bytes = &written.bytes;
    let n = written.triangles as usize;
    assert_eq!(bytes.len(), STL_HEADER_BYTES + STL_COUNT_BYTES + STL_TRIANGLE_BYTES * n);
    assert_eq!(&bytes[..STL_HEADER.len()], STL_HEADER.as_bytes());
    assert!(bytes[STL_HEADER.len()..STL_HEADER_BYTES].iter().all(|&b| b == 0));
    assert!(!bytes.starts_with(b"solid"), "not taken for the ASCII form");
    assert_eq!(
        &bytes[STL_HEADER_BYTES..STL_HEADER_BYTES + STL_COUNT_BYTES],
        &written.triangles.to_le_bytes()
    );
    for t in 0..n {
        let end = STL_HEADER_BYTES + STL_COUNT_BYTES + STL_TRIANGLE_BYTES * (t + 1);
        assert_eq!(&bytes[end - 2..end], &[0, 0], "attribute 0");
    }
    assert_eq!(read[0].name, None);
    assert_eq!(read[0].mesh.triangles().len(), n);
    // The deviation is the fraction of the diagonal of the box, the chord less the tolerance and the rounding.
    let diagonal = world.body(block).bounding_box(&Transform::IDENTITY).diagonal();
    assert_eq!(written.deviation, FRACTION * diagonal);
    let tolerance = world.body(block).largest_tolerance();
    assert_eq!(
        written.chord,
        written.deviation - tolerance - rounding_of(&world, block)
    );
}

#[test]
fn an_ascii_file_holds_a_named_block_per_body_with_the_triangles_and_numbers_of_the_binary_file() {
    let (mut world, block) = block_with_a_hole(Vec3::ZERO);
    let profile = sheet(&mut world, &[half_disc(2.0)]);
    let ball = world
        .revolve(
            profile,
            &Line::new(Vec3::new(-3.0, 0.0, 0.0), Vec3::Y),
            TAU,
            named_as(Token::Body, 2),
            by_cell(),
        )
        .expect("a ball");
    world.remove_body(profile);
    let bodies = [block, ball];
    let (ascii, read) = checked(&world, &bodies, &standard(StlFormat::Ascii));
    let (binary, from_binary) = checked(&world, &bodies, &standard(StlFormat::Binary));
    assert_eq!(
        (ascii.triangles, ascii.deviation, ascii.chord),
        (binary.triangles, binary.deviation, binary.chord)
    );
    // The binary file has one solid of all triangles, the ASCII file one per body, in order.
    let all: Vec<[Vec3; 3]> = read
        .iter()
        .flat_map(|s| (0..s.mesh.triangles().len()).map(|t| s.mesh.corners(t)))
        .collect();
    let binary_all: Vec<[Vec3; 3]> = (0..from_binary[0].mesh.triangles().len())
        .map(|t| from_binary[0].mesh.corners(t))
        .collect();
    assert_eq!(all, binary_all);
    // The layout: two spaces per level, the numbers in the exponent form, LF.
    let text = std::str::from_utf8(&ascii.bytes).expect("ASCII");
    let lines: Vec<&str> = text.split('\n').collect();
    assert_eq!(lines[0], "solid Body 1");
    assert!(lines[1].starts_with("  facet normal "));
    assert_eq!(lines[2], "    outer loop");
    assert!(lines[3].starts_with("      vertex "));
    assert_eq!(lines[6], "    endloop");
    assert_eq!(lines[7], "  endfacet");
    assert_eq!(lines[lines.len() - 2], format!("endsolid Body {}", bodies.len()));
    assert_eq!(lines[lines.len() - 1], "", "the text ends with a line end");
    assert!(!text.contains('\r'));
    for line in &lines {
        if let Some(numbers) = line.trim().strip_prefix("vertex ") {
            for word in numbers.split(' ') {
                assert!(word.contains('e'), "the exponent form, got {word}");
                let x: f32 = word.parse().expect("a number");
                assert_eq!(
                    format!("{x:e}"),
                    word,
                    "the shortest digits that read back to the same f32"
                );
            }
        }
    }
    let facets: usize = read.iter().map(|s| s.facets).sum();
    let fixed: usize = names(bodies.len()).iter().map(|n| 17 + 2 * n.len()).sum();
    assert!(ascii.bytes.len() <= fixed + facets * ASCII_FACET_MAX_BYTES);
}

#[test]
fn the_name_of_a_body_in_an_ascii_file_has_every_character_outside_printable_ascii_replaced() {
    let (world, block) = block_with_a_hole(Vec3::ZERO);
    let body = [ExchangeBody {
        body: block,
        name: "Kugel – Bügel\t1",
    }];
    let written = write_stl(&world, &body, &standard(StlFormat::Ascii)).expect("written");
    let text = std::str::from_utf8(&written.bytes).expect("ASCII");
    assert!(text.starts_with("solid Kugel _ B_gel_1\n"));
    assert!(text.ends_with("endsolid Kugel _ B_gel_1\n"));
    assert_eq!(
        read_stl(&written.bytes).expect("reads")[0].name.as_deref(),
        Some("Kugel _ B_gel_1")
    );
}

#[test]
fn spheres_tori_cones_rational_turns_cavities_and_several_bodies_are_closed_with_their_genus() {
    let annulus = revolved(&[half_annulus(2.0, 3.0)], TAU);
    let torus = revolved(&[circle(Vec3::new(3.0, 0.0, 0.0), 1.0, Direction::Along)], TAU);
    let triangle = polygon(&[Vec3::ZERO, Vec3::new(2.0, 0.0, 0.0), Vec3::new(0.0, 3.0, 0.0)]);
    let cone = revolved(std::slice::from_ref(&triangle), TAU);
    let part_cone = revolved(&[triangle], 1.0);
    let ball = revolved(&[half_disc(2.0)], 2.0);
    let rational = rational_profiles().map(|(_, profile)| revolved(&[profile], TAU));
    for (world, body) in [annulus, torus, cone, part_cone, ball].into_iter().chain(rational) {
        for format in [StlFormat::Binary, StlFormat::Ascii] {
            checked(&world, &[body], &standard(format));
        }
    }
    let square = polygon(&rectangle(Vec3::ZERO, 1.0, 1.0));
    let mut world = World::new();
    let profile = sheet(&mut world, std::slice::from_ref(&square));
    let a = world
        .extrude(profile, Vec3::new(0.0, 0.0, 1.0), named_as(Token::Body, 1), by_cell())
        .expect("a cube");
    let b = world
        .extrude(profile, Vec3::new(0.0, 0.0, -2.0), named_as(Token::Body, 2), by_cell())
        .expect("a block below");
    world.remove_body(profile);
    // The two blocks meet at the square z = 0, at the same numbers, each closed on its own: a reader that joins the
    // whole binary file by its numbers sees every side of the square four times.
    let (_, read) = checked(&world, &[a, b], &standard(StlFormat::Binary));
    assert!(!read[0].mesh.unpaired_sides().is_empty());
    checked(&world, &[a, b], &standard(StlFormat::Ascii));
}

#[test]
fn a_relative_deviation_gives_the_bytes_of_the_absolute_one_it_resolves_to() {
    let (world, block) = block_with_a_hole(Vec3::new(1.0, -2.0, 0.0));
    let body = [ExchangeBody {
        body: block,
        name: "Block",
    }];
    for format in [StlFormat::Binary, StlFormat::Ascii] {
        let relative = write_stl(&world, &body, &standard(format)).expect("written");
        let resolved = write_stl(&world, &body, &absolute(relative.deviation, format)).expect("written");
        assert_eq!(relative, resolved);
    }
}

#[test]
fn a_deviation_at_the_tolerance_the_rounding_and_the_resolution_is_too_fine_and_one_above_is_written() {
    // A block without curved faces: its mesh does not grow with a finer chord.
    let (world, block) = extruded(&[polygon(&rectangle(Vec3::ZERO, 4.0, 3.0))], Vec3::new(0.0, 0.0, 2.0));
    let body = [ExchangeBody {
        body: block,
        name: "Block",
    }];
    let finest = match write_stl(&world, &body, &absolute(LINEAR_RESOLUTION, StlFormat::Binary)) {
        Err(StlWriteError::TooFine(finest)) => finest,
        other => panic!("too fine, got {other:?}"),
    };
    let tolerance = world.body(block).largest_tolerance();
    assert_eq!(finest, tolerance + rounding_of(&world, block) + LINEAR_RESOLUTION);
    assert_eq!(
        write_stl(&world, &body, &absolute(finest, StlFormat::Binary)),
        Err(StlWriteError::TooFine(finest))
    );
    let written = write_stl(&world, &body, &absolute(finest.next_up(), StlFormat::Binary)).expect("written");
    assert_eq!(written.triangles, 12);
}

#[test]
fn a_block_far_from_the_origin_needs_a_deviation_above_the_rounding_there_which_at_the_origin_it_does_not() {
    let far = Vec3::new(4e5, 0.0, 0.0);
    let deviation = single_precision_rounding(4e5) * 0.75;
    let (world, block) = block_with_a_hole(far);
    let body = [ExchangeBody {
        body: block,
        name: "Block",
    }];
    assert!(matches!(
        write_stl(&world, &body, &absolute(deviation, StlFormat::Binary)),
        Err(StlWriteError::TooFine(_))
    ));
    let (world, block) = block_with_a_hole(Vec3::ZERO);
    checked(&world, &[block], &absolute(deviation, StlFormat::Binary));
    // Far away at a deviation above the rounding, the file is closed.
    let (world, block) = block_with_a_hole(far);
    checked(
        &world,
        &[block],
        &absolute(4.0 * single_precision_rounding(4e5), StlFormat::Binary),
    );
}

#[test]
fn a_slot_narrower_than_the_spacing_of_the_numbers_is_written_closed_or_refused_with_a_face_at_it() {
    // At 4 · 10⁵ mm the f32 numbers lie 1/32 mm apart; the slot is 1/100 mm wide, its sides fall onto one number.
    let x0 = 4e5;
    let (left, right) = (x0 + 5.0, x0 + 5.01);
    let corners = [
        Vec3::new(x0, 0.0, 0.0),
        Vec3::new(x0 + 10.0, 0.0, 0.0),
        Vec3::new(x0 + 10.0, 10.0, 0.0),
        Vec3::new(right, 10.0, 0.0),
        Vec3::new(right, 5.0, 0.0),
        Vec3::new(left, 5.0, 0.0),
        Vec3::new(left, 10.0, 0.0),
        Vec3::new(x0, 10.0, 0.0),
    ];
    assert_eq!(left as f32, right as f32);
    let (world, body) = extruded(&[polygon(&corners)], Vec3::new(0.0, 0.0, 10.0));
    let named = [ExchangeBody { body, name: "Slot" }];
    let options = absolute(0.1, StlFormat::Binary);
    match write_stl(&world, &named, &options) {
        Ok(_) => {
            checked(&world, &[body], &options);
        }
        Err(StlWriteError::Rounding(face)) => {
            let reach = world.face(face).bounding_box(&Transform::IDENTITY);
            let at_slot = reach.min.x <= right + 0.1 && reach.max.x >= left - 0.1 && reach.max.y >= 5.0;
            assert!(at_slot, "the face of the unpaired side reaches the slot");
        }
        other => panic!("written or refused for the rounding, got {other:?}"),
    }
}

#[test]
fn a_coordinate_of_minus_zero_is_written_with_the_bytes_of_plus_zero() {
    // The unit cube with its corner at the origin given as −0, as a file may give it.
    let mut spec = cube_with_a_nurbs_top();
    spec.vertices[0] = Vec3::new(-0.0, -0.0, -0.0);
    let mut world = World::new();
    let block = world.import_bodies(&spec, import_name).expect("a cube")[0];
    let minus_zero = world.body(block).vertices().any(|v| {
        let p = v.point();
        [p.x, p.y, p.z].iter().any(|x| x.to_bits() == (-0.0f64).to_bits())
    });
    assert!(minus_zero, "a vertex at −0");
    let written = write_stl(
        &world,
        &[ExchangeBody { body: block, name: "B" }],
        &standard(StlFormat::Binary),
    )
    .expect("written");
    let numbers = written.bytes[STL_HEADER_BYTES + STL_COUNT_BYTES..]
        .chunks(STL_TRIANGLE_BYTES)
        .flat_map(|t| {
            t[..48]
                .chunks(4)
                .map(|b| u32::from_le_bytes(b.try_into().expect("four bytes")))
        });
    for bits in numbers {
        assert_ne!(bits, (-0.0f32).to_bits());
    }
}

#[test]
fn the_same_bodies_built_with_other_ids_give_the_same_bytes() {
    let (world, block) = block_with_a_hole(Vec3::ZERO);
    let (mut other, _) = revolved(&[half_disc(2.0)], TAU);
    let hole = circle(Vec3::new(2.0, 1.5, 0.0), 1.0, Direction::Against);
    let profile = sheet(&mut other, &[polygon(&rectangle(Vec3::ZERO, 4.0, 3.0)), hole]);
    let again = other
        .extrude(profile, Vec3::new(0.0, 0.0, 2.0), named_as(Token::Body, 1), by_cell())
        .expect("an extrusion");
    other.remove_body(profile);
    assert_ne!(block, again);
    for format in [StlFormat::Binary, StlFormat::Ascii] {
        let here = write_stl(&world, &[ExchangeBody { body: block, name: "B" }], &standard(format));
        let there = write_stl(&other, &[ExchangeBody { body: again, name: "B" }], &standard(format));
        assert_eq!(here.expect("written").bytes, there.expect("written").bytes);
    }
}

#[test]
fn a_file_of_more_triangles_than_its_bytes_hold_is_too_large() {
    let (world, block) = block_with_a_hole(Vec3::ZERO);
    let body = [ExchangeBody {
        body: block,
        name: "Block",
    }];
    for (format, fixed, per_triangle) in [
        (
            StlFormat::Binary,
            STL_HEADER_BYTES + STL_COUNT_BYTES,
            STL_TRIANGLE_BYTES,
        ),
        (StlFormat::Ascii, 17 + 2 * "Block".len(), ASCII_FACET_MAX_BYTES),
    ] {
        let n = write_stl(&world, &body, &standard(format)).expect("written").triangles as usize;
        let exactly = StlOptions {
            max_bytes: fixed + n * per_triangle,
            ..standard(format)
        };
        assert!(write_stl(&world, &body, &exactly).is_ok());
        let less = StlOptions {
            max_bytes: fixed + n * per_triangle - 1,
            ..standard(format)
        };
        assert_eq!(
            write_stl(&world, &body, &less),
            Err(StlWriteError::TooLarge(n as u64 - 1))
        );
    }
}

#[test]
fn a_face_that_cannot_meet_the_deviation_within_the_most_points_leaves_the_file_unwritten() {
    // A ball of radius 10 at a chord of about the linear resolution needs millions of points.
    let (world, ball) = revolved(&[half_disc(10.0)], TAU);
    let sphere = world.body(ball).faces().next().expect("the sphere").id();
    assert_eq!(
        write_stl(
            &world,
            &[ExchangeBody {
                body: ball,
                name: "Ball"
            }],
            &absolute(3.0 * LINEAR_RESOLUTION, StlFormat::Binary)
        ),
        Err(StlWriteError::Incomplete(sphere))
    );
}

#[test]
fn nothing_or_a_sheet_is_refused() {
    let mut world = World::new();
    let profile = sheet(&mut world, &[polygon(&rectangle(Vec3::ZERO, 1.0, 1.0))]);
    let options = standard(StlFormat::Binary);
    assert_eq!(write_stl(&world, &[], &options), Err(StlWriteError::NoSolid));
    assert_eq!(
        write_stl(
            &world,
            &[ExchangeBody {
                body: profile,
                name: "Sheet"
            }],
            &options
        ),
        Err(StlWriteError::NotSolid(profile))
    );
}

#[test]
fn an_accuracy_from_outside_is_taken_only_with_positive_finite_numbers() {
    let relative = StlDeviation::Relative { fraction: FRACTION };
    assert_eq!(
        StlAccuracy::checked(relative, ANGLE),
        Some(StlAccuracy {
            deviation: relative,
            angle: ANGLE
        })
    );
    for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        assert_eq!(StlAccuracy::checked(relative, bad), None);
        assert_eq!(
            StlAccuracy::checked(StlDeviation::Relative { fraction: bad }, ANGLE),
            None
        );
        assert_eq!(
            StlAccuracy::checked(StlDeviation::Absolute { deviation: bad }, ANGLE),
            None
        );
    }
}

#[test]
#[should_panic(expected = "positive and finite")]
fn a_deviation_of_zero_is_a_bug() {
    let (world, block) = block_with_a_hole(Vec3::ZERO);
    let _ = write_stl(
        &world,
        &[ExchangeBody { body: block, name: "B" }],
        &absolute(0.0, StlFormat::Binary),
    );
}

#[test]
fn bytes_of_neither_form_or_off_the_layout_are_refused_with_the_line() {
    assert_eq!(read_stl(b""), Err(StlReadError::Unknown));
    assert_eq!(read_stl(b"not an STL file"), Err(StlReadError::Unknown));
    let facet = "solid a\n  facet normal 0e0 0e0 1e0\n    outer loop\n      vertex 0e0 0e0 0e0\n      vertex 1e0 0e0 0e0\n      vertex 0e0 1e0 0e0\n    endloop\n  endfacet\nendsolid a\n";
    let read = read_stl(facet.as_bytes()).expect("one triangle");
    assert_eq!(
        (read.len(), read[0].facets, read[0].mesh.unpaired_sides().len()),
        (1, 1, 3)
    );
    assert_eq!(read[0].normals, vec![Vec3::Z]);
    assert_eq!(
        read_stl(facet.replace("outer loop", "outer").as_bytes()),
        Err(StlReadError::Syntax(3))
    );
    assert_eq!(
        read_stl(facet.replace("1e0 0e0 0e0", "1e0 0e0").as_bytes()),
        Err(StlReadError::Syntax(5))
    );
    assert_eq!(
        read_stl(facet.replace("1e0 0e0 0e0", "inf 0 0").as_bytes()),
        Err(StlReadError::NotFinite)
    );
    assert_eq!(
        read_stl(facet.replace("endsolid a\n", "").as_bytes()),
        Err(StlReadError::Syntax(9))
    );
    assert_eq!(read_stl(b"solid"), Err(StlReadError::Syntax(2)));
}

#[test]
fn a_binary_file_is_told_apart_by_its_length_also_when_its_header_begins_with_solid() {
    let mut bytes = b"solid but binary".to_vec();
    bytes.resize(STL_HEADER_BYTES, 0);
    bytes.extend_from_slice(&1u32.to_le_bytes());
    for x in [0.0f32, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0] {
        bytes.extend_from_slice(&x.to_le_bytes());
    }
    bytes.extend_from_slice(&[0, 0]);
    let read = read_stl(&bytes).expect("binary");
    assert_eq!((read[0].name.as_deref(), read[0].facets), (None, 1));
    // A triangle whose corners are one point is counted, not kept.
    let mut flat = bytes.clone();
    flat[STL_HEADER_BYTES + STL_COUNT_BYTES + 24..STL_HEADER_BYTES + STL_COUNT_BYTES + 36].fill(0);
    let read = read_stl(&flat).expect("binary");
    assert_eq!((read[0].facets, read[0].mesh.triangles().len()), (1, 0));
    // A number that is not finite.
    let mut infinite = bytes;
    let at = STL_HEADER_BYTES + STL_COUNT_BYTES + 12;
    infinite[at..at + 4].copy_from_slice(&f32::INFINITY.to_le_bytes());
    assert_eq!(read_stl(&infinite), Err(StlReadError::NotFinite));
}
