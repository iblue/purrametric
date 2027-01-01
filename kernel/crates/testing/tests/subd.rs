//! The part tests of the bodies of a cage (`parts/subd/`) against what holds of every Subd body: the part files are the
//! ones the generator writes, the numbers of their expectations are those of a fine mesh of the complex, the edges and
//! vertices lie on their faces to a hundredth of the linear resolution, the faces join smoothly where the cage does, and
//! two of the solids come back from STEP; and the meshes of a flat band of faces whose parameter lines curve, a part of
//! the bug tests, have no triangle turned over.

use std::collections::BTreeSet;
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_analysis::{ContinuityStatus, EdgeKind, MeshQuality, Tessellation};
use pm_features::{Part, State};
use pm_geometry::{Continuity, ContinuityTolerances, CurveEval, PCurveEval, SurfaceEval};
use pm_numerics::{LINEAR_RESOLUTION, Vec3};
use pm_oriented_geometry::prelude::*;
use pm_subd::{FaceKind, SubdFaces};
use pm_testing::{
    BugFiles, Expectation, PartTest, SUBD_CASES, SUBD_PERF_CASES, SUBD_REFUSED, TestRoundTrip, TestRunner, Timing,
    mesh_measures, processors, repository_parts, step_round_trip_report, step_round_trips, step_round_trips_agree,
    subd_case, subd_part_file,
};

/// The number of places along an edge where a gap is measured, and the number of segments of its continuity.
const SAMPLES: usize = 16;

/// How much of the linear resolution the curve of an edge and the points of a vertex may lie beside the faces around
/// them: a hundredth, as the rounding of the evaluation of the surfaces leaves.
const GAP_SHARE: f64 = 0.01;

/// The tolerances of the continuity of the faces of a cage: a gap of a thousandth of the linear resolution, 1e-5 rad
/// between the normals, 1e-3 of the curvature; the rates are not judged.
const TOLERANCES: ContinuityTolerances = ContinuityTolerances {
    gap: 1e-3 * LINEAR_RESOLUTION,
    angle: 1e-5,
    curvature: 1e-3,
    rate: 1.0,
};

fn regenerated(name: &str) -> Part {
    let (cage, faces) = subd_case(name).expect("a case");
    let sink = Arc::new(BugFiles::new(
        std::env::temp_dir().join("pm-subd-test"),
        "subd".to_string(),
    ));
    let opened = pm_api::file::read_part(&subd_part_file(&cage, faces), &pm_font::NoFonts).expect("the part reads");
    let mut part = Part::restore(
        sink,
        opened.features,
        opened.rollback,
        opened.counters,
        opened.variables,
    )
    .expect("the variables of the part apply");
    part.regenerate(0).expect("the part builds");
    part
}

fn state(part: &Part) -> &State {
    part.state_after(0).expect("computed")
}

/// The directory of the part tests the case `name` lives in: `perf` for the cages of the cost budgets, `subd` for the
/// others.
fn directory_of(name: &str) -> &'static str {
    if SUBD_PERF_CASES.contains(&name) {
        "perf"
    } else {
        "subd"
    }
}

fn test_of(name: &str) -> PartTest {
    let full = format!("{}/{name}", directory_of(name));
    PartTest::discover(&repository_parts())
        .expect("the tests can be read")
        .into_iter()
        .find(|test| test.name == full)
        .unwrap_or_else(|| panic!("a part test {full}"))
}

#[test]
fn the_part_files_are_what_the_generator_writes() {
    for name in SUBD_CASES
        .iter()
        .copied()
        .chain(SUBD_PERF_CASES)
        .chain(SUBD_REFUSED.iter().map(|(name, _)| *name))
    {
        let (cage, faces) = subd_case(name).expect("a case");
        let file = repository_parts().join(format!("{}/{name}.part.json", directory_of(name)));
        let content = std::fs::read_to_string(&file).unwrap_or_else(|e| panic!("{}: {e}", file.display()));
        assert_eq!(content, subd_part_file(&cage, faces), "{name}");
    }
}

#[test]
fn the_expectations_of_every_part_test_are_those_of_a_fine_mesh_of_the_complex() {
    // The numbers of the files are the kernel's, measured by quadrature on the faces of the bodies; the mesh is made of
    // the complex without a Body: the two agree within the tolerances of the part tests.
    for name in SUBD_CASES.iter().copied().chain(SUBD_PERF_CASES) {
        let (cage, faces) = subd_case(name).expect("a case");
        let measures = mesh_measures(&cage, faces).expect("converts");
        let test = test_of(name);
        let mut areas = test.expectations.iter().filter_map(|e| match e {
            Expectation::Area { area, .. } => Some(*area),
            _ => None,
        });
        let mut volumes = test.expectations.iter().filter_map(|e| match e {
            Expectation::Volume { volume, .. } => Some(*volume),
            _ => None,
        });
        let mut centroids = test.expectations.iter().filter_map(|e| match e {
            Expectation::Centroid { centroid, .. } => Some(Vec3::from(*centroid)),
            _ => None,
        });
        for measure in &measures {
            let area = areas.next().unwrap_or_else(|| panic!("{name}: an area per body"));
            assert!(
                (area - measure.area).abs() < pm_testing::AREA_TOLERANCE * measure.area,
                "{name}: area {area} against the mesh {}",
                measure.area
            );
            if let Some(volume) = measure.volume {
                let expected = volumes.next().unwrap_or_else(|| panic!("{name}: a volume per solid"));
                assert!(
                    (expected - volume).abs() < pm_testing::VOLUME_TOLERANCE * volume,
                    "{name}: volume {expected} against the mesh {volume}"
                );
                let place = centroids
                    .next()
                    .unwrap_or_else(|| panic!("{name}: a centroid per solid"));
                let at = measure.centroid.expect("a closed component has its centroid");
                let size = pm_numerics::sqrt(measure.area);
                assert!(
                    place.dist(at) < pm_testing::PLACE_TOLERANCE * size,
                    "{name}: centroid {place:?} against the mesh {at:?}"
                );
            }
        }
        assert!(
            areas.next().is_none() && volumes.next().is_none(),
            "{name}: no body too many"
        );
    }
}

#[test]
fn every_edge_lies_on_both_its_faces_and_every_vertex_on_its_faces_below_a_hundredth_of_the_resolution() {
    let allowed = GAP_SHARE * LINEAR_RESOLUTION;
    for name in SUBD_CASES {
        let part = regenerated(name);
        let world = state(&part).world();
        for &body in state(&part).bodies() {
            for edge in world.body(body).edges() {
                for lane in edge.lanes() {
                    for k in 0..=SAMPLES {
                        let t = edge.t0() + (edge.t1() - edge.t0()) * k as f64 / SAMPLES as f64;
                        let uv = lane.pcurve().eval(t);
                        let gap = edge.curve().eval(t).dist(lane.face().surface().eval(uv.x, uv.y));
                        assert!(gap < allowed, "{name}: an edge is {gap:e} beside a face");
                    }
                }
            }
            for vertex in world.body(body).vertices() {
                for edge in vertex.edges() {
                    let t = if edge.start().map(|v| v.id()) == Some(vertex.id()) {
                        edge.t0()
                    } else {
                        edge.t1()
                    };
                    let gap = edge.curve().eval(t).dist(vertex.point());
                    assert!(gap < allowed, "{name}: a vertex is {gap:e} beside an edge");
                    for lane in edge.lanes() {
                        let uv = lane.pcurve().eval(t);
                        let gap = lane.face().surface().eval(uv.x, uv.y).dist(vertex.point());
                        assert!(gap < allowed, "{name}: a vertex is {gap:e} beside a face");
                    }
                }
            }
        }
    }
}

/// The edges of the bodies of the state that two faces share, with the kinds of the surfaces of both as the complex
/// made them.
fn shared_edges(state: &State) -> Vec<pm_topology::EdgeId> {
    let world = state.world();
    state
        .bodies()
        .iter()
        .flat_map(|&body| world.body(body).edges())
        .filter(|edge| edge.lanes().count() == 2)
        .map(|edge| edge.id())
        .collect()
}

#[test]
fn faces_join_in_g1_at_every_smooth_edge_and_in_g2_between_rectangles() {
    // The box of three faces per direction (caps and rectangles), the sphere with poles of triangles (caps of two
    // levels beside rectangles), a grid with a crease around a rectangle (caps with sharp spokes) and a box with a corner
    // tag (frames whose spokes are sharp) and two tori with a shift (one face whose two ring sides are one edge): every
    // edge the body marks smooth is G1, and where the faces on both sides are rectangles the curvatures agree as well.
    for name in [
        "box-3x3x3",
        "sphere-with-poles-of-8-triangles",
        "crease-around-a-rectangle",
        "corner-on-a-box-vertex",
        "twisted-torus",
        "torus-with-shifts-in-both-directions",
    ] {
        let (cage, option) = subd_case(name).expect("a case");
        let layout = cage.layout(option).expect("a layout");
        let complex = layout.surface(&cage.positions()).expect("a surface");
        let rectangles = complex
            .faces()
            .iter()
            .filter(|face| face.kind == FaceKind::Rectangle)
            .count();
        assert!(rectangles > 0, "{name}");
        let part = regenerated(name);
        let world = state(&part).world();
        let edges = shared_edges(state(&part));
        let required = Continuity::G1;
        let results = world.continuity(&edges, required, &TOLERANCES, SAMPLES);
        let (mut judged, mut rectangle_pairs) = (0, 0);
        for (edge, result) in edges.iter().zip(results) {
            let result = result.expect("measures");
            if world.edge(*edge).is_smooth() {
                judged += 1;
                assert_eq!(result.kind, EdgeKind::Judged, "{name}: a smooth edge is judged");
                assert_eq!(
                    result.status,
                    Some(ContinuityStatus::Ok),
                    "{name}: a smooth edge is not G1: {result:?}"
                );
            }
            let both_rectangles = world.edge(*edge).lanes().all(|lane| {
                let face = lane.face();
                matches!(face.surface(), pm_geometry::Surface::Subd(s) if s.net().u_knots().degree() == 3)
                    && face.name().to_text().contains("Patch")
            });
            if both_rectangles {
                rectangle_pairs += 1;
                let g2 = world.continuity(&[*edge], Continuity::G2, &TOLERANCES, SAMPLES);
                let g2 = g2[0].as_ref().expect("measures");
                if g2.kind == EdgeKind::Judged {
                    assert_eq!(
                        g2.status,
                        Some(ContinuityStatus::Ok),
                        "{name}: rectangles are not G2: {g2:?}"
                    );
                }
            }
        }
        assert!(judged > 0, "{name}: some edge is smooth");
        assert!(rectangle_pairs > 0, "{name}: some edge lies between two rectangles");
    }
}

#[test]
fn the_edge_of_a_crease_is_a_corner_and_is_not_marked_smooth() {
    let part = regenerated("crease-across-a-grid");
    let world = state(&part).world();
    let edges = shared_edges(state(&part));
    let results = world.continuity(&edges, Continuity::G1, &TOLERANCES, SAMPLES);
    let kinds: BTreeSet<String> = results
        .into_iter()
        .map(|r| format!("{:?}", r.expect("measures").kind))
        .collect();
    // The one edge two faces share is the crease: the normals part there, so it is a corner, not judged, and the body
    // does not mark it smooth.
    assert_eq!(kinds, BTreeSet::from(["Corner".to_string()]));
    assert!(edges.iter().all(|&edge| !world.edge(edge).is_smooth()));
    let _ = SubdFaces::Merged;
}

#[test]
fn a_solid_of_every_family_comes_back_from_step() {
    let runner = TestRunner::new(repository_parts(), Timing::Reported).with_jobs(processors());
    let filters = [
        "subd/box-3x3x3".to_string(),
        "subd/sphere-with-poles-of-8-triangles".to_string(),
    ];
    let results = step_round_trips(&runner, &filters, None).expect("the tests exist");
    let report = step_round_trip_report(&results);
    assert!(step_round_trips_agree(&results), "{report}");
}

#[test]
fn the_step_writer_cuts_a_face_that_meets_itself_along_the_cut_of_a_torus_with_a_shift_in_two() {
    // The one face of such a torus is a tube whose two ring sides are one edge: the surface written for it is not closed
    // across that edge, which the standard has only for a seam where the written surface closes on itself. The writer
    // writes the two faces its parameter rectangle falls into on either side of the line along its middle, each on its
    // half of the surface, with the edge of the line; the kernel reads them back as two faces, an edge and a vertex
    // more, over the same solid.
    let runner = TestRunner::new(repository_parts(), Timing::Reported).with_jobs(processors());
    let filters = [
        "subd/twisted-torus".to_string(),
        "subd/torus-with-shifts-in-both-directions".to_string(),
    ];
    let results = step_round_trips(&runner, &filters, None).expect("the tests exist");
    assert_eq!(results.len(), filters.len());
    let report = step_round_trip_report(&results);
    assert!(step_round_trips_agree(&results), "{report}");
    for (name, result) in results {
        match result {
            TestRoundTrip::Compared(bodies, _) => {
                assert_eq!(bodies.len(), 1, "{name}");
                assert_eq!(bodies[0].cut_faces, 1, "{name}");
                assert_eq!(bodies[0].surfaces.get("Subd"), Some(&1), "{name}");
            }
            other => panic!("{name}: {other:?}"),
        }
    }
}

/// The part of the bug test whose flat bottom is a band of Faces along a crease that ends at a dart: the parameter lines
/// of the band curve in its plane.
const FLAT_BAND: &str = "bugs/a-flat-subd-band-whose-parameter-lines-curve";

/// The qualities of the meshes of the views: the steps of the ladder of chords from a millimetre to about a micrometre
/// at the angle of a view at rest, and the two coarsest also at the angle of a drag.
const VIEW_QUALITIES: [(f64, f64); 13] = [
    (1.0, 0.4),
    (0.5, 0.4),
    (1.0, 0.2),
    (0.5, 0.2),
    (0.25, 0.2),
    (0.125, 0.2),
    (0.0625, 0.2),
    (0.03125, 0.2),
    (0.015625, 0.2),
    (0.0078125, 0.2),
    (0.00390625, 0.2),
    (0.001953125, 0.2),
    (0.0009765625, 0.2),
];

#[test]
fn no_triangle_of_a_flat_band_whose_parameter_lines_curve_is_turned_over_against_its_face() {
    // A triangle valid in (u, v) whose facet in space faces against its face covers its neighbours: the depth test
    // then decides between them pixel by pixel, and the image flickers. Triangles narrower than the chord are left to
    // the quality, as the tessellation leaves them.
    let file = repository_parts().join(format!("{FLAT_BAND}.part.json"));
    let content = std::fs::read_to_string(&file).unwrap_or_else(|e| panic!("{}: {e}", file.display()));
    let opened = pm_api::file::read_part(&content, &pm_font::NoFonts).expect("the part reads");
    let sink = Arc::new(BugFiles::new(
        std::env::temp_dir().join("pm-subd-test"),
        "subd".to_string(),
    ));
    let mut part = Part::restore(
        sink,
        opened.features,
        opened.rollback,
        opened.counters,
        opened.variables,
    )
    .expect("the variables of the part apply");
    part.regenerate(0).expect("the part builds");
    let world = state(&part).world();
    for (chord, angle) in VIEW_QUALITIES {
        let tessellation = Tessellation::new(world, MeshQuality::new(chord, angle));
        let mut judged = 0;
        for &body in state(&part).bodies() {
            for face in world.body(body).faces() {
                let mesh = tessellation.face(face.id()).expect("a mesh per face");
                for (k, corners) in mesh.triangles.chunks(3).enumerate() {
                    let [a, b, c] = [0, 1, 2].map(|i| mesh.points[corners[i] as usize]);
                    let facet = (b - a).cross(c - a);
                    let longest = a.dist(b).max(b.dist(c)).max(c.dist(a));
                    if facet.length() / longest <= chord {
                        continue;
                    }
                    judged += 1;
                    let [p, q, r] = [0, 1, 2].map(|i| mesh.uvs[corners[i] as usize]);
                    let normal = OrientedFaceRef::normal(face, (p + q + r) * (1.0 / 3.0));
                    assert!(
                        facet.dot(normal) > 0.0,
                        "chord {chord}: triangle {k} of {} is turned over: {a:?} {b:?} {c:?}",
                        face.name().to_text()
                    );
                }
            }
        }
        assert!(judged > 0, "chord {chord}: some triangle is wider than the chord");
    }
}
