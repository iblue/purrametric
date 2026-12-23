//! Runs every part test and every test of an intersection of the repository, on every processor of the machine: none
//! may fail. Changed tests pass and are listed; `pm-testing approve` writes their snapshots.

use std::sync::Arc;

use pm_analysis::{AnalysisWorld, MeshQuality, Tessellation};
use pm_api::file::{open_part, read_part, write_part};
use pm_features::Part;
use pm_protocol::testing::Verdict;
use pm_testing::{
    BugFiles, IntersectionTest, OPEN_ANGLE, OPEN_CHORD, PartSource, PartTest, TestRunner, Timing, processors,
    repository_parts,
};
use pm_trace::{Counter, CounterSet, Trace, TraceLevel, counter_bound, monotonic_clock};

#[test]
fn every_part_test_of_the_repository_passes() {
    let parts = repository_parts();
    let tests = PartTest::discover(&parts).expect("the tests of the repository can be read");
    assert!(
        !tests.is_empty(),
        "the repository has part tests in {}",
        parts.display()
    );
    let intersections = IntersectionTest::discover(&parts).expect("the tests of intersections can be read");
    let report = TestRunner::new(parts, Timing::Reported)
        .with_jobs(processors())
        .run_all(&tests, &intersections, &[]);
    let results = report
        .tests
        .iter()
        .map(|t| (&t.test, t.verdict, &t.failures, &t.changes))
        .chain(
            report
                .intersections
                .iter()
                .map(|t| (&t.test, t.verdict, &t.failures, &t.changes)),
        );
    let mut failed = Vec::new();
    for (test, verdict, failures, changes) in results {
        for c in changes {
            println!("{test}: changed: {c}");
        }
        if verdict == Verdict::Failed {
            failed.extend(failures.iter().map(|f| format!("{test}: {}", f.reason)));
        }
    }
    assert!(failed.is_empty(), "failed part tests:\n{}", failed.join("\n"));
}

#[test]
fn every_part_of_the_repository_is_the_same_after_it_is_written_and_read() {
    let parts = repository_parts();
    let tests = PartTest::discover(&parts).expect("the tests of the repository can be read");
    let mut kinds = Vec::new();
    for test in tests {
        let PartSource::File(path) = &test.source;
        let content = std::fs::read_to_string(path).expect("the part file reads");
        let part = open_part(&content, &pm_font::NoFonts, test_sink()).expect("the part opens");
        let written = write_part(&part);
        let again = open_part(&written, &pm_font::NoFonts, test_sink()).expect("what the kernel wrote opens");
        assert_eq!(write_part(&again), written, "{}", test.name);
        assert_eq!(
            format!("{:?}", again.features()),
            format!("{:?}", part.features()),
            "{}",
            test.name
        );
        kinds.extend(part.features().iter().map(|f| f.kind()));
    }
    kinds.sort_unstable();
    kinds.dedup();
    assert!(kinds.len() > 30, "the parts hold most kinds of features: {kinds:?}");
}

/// The evaluations of Surfaces and Curves that laying the regions of the sketch with fifteen shapes takes, measured.
const FIFTEEN_EVALUATIONS: usize = 283_024;

/// The triangles of the regions of the sketch with fifteen shapes, measured.
const FIFTEEN_TRIANGLES: usize = 4_115;

/// The evaluations of Surfaces and Curves that laying the regions of the first sketch of paws takes, measured.
const PAWS_EVALUATIONS: usize = 272_818;

/// The triangles of the regions of the sketch of paws with more of them, measured.
const PAWS_TRIANGLES: usize = 4_095;

/// Bug reports from a test Part go to a temporary directory.
fn test_sink() -> Arc<BugFiles> {
    Arc::new(BugFiles::new(
        std::env::temp_dir().join("pm-parts-test"),
        "test".to_string(),
    ))
}

/// The part of the repository whose file is `path` in the directory of the parts, built.
fn built(path: &str) -> Part {
    let content = std::fs::read_to_string(repository_parts().join(path)).expect("the part file reads");
    let opened = read_part(&content, &pm_font::NoFonts).expect("the part reads");
    let mut part = Part::restore(
        test_sink(),
        opened.features,
        opened.rollback,
        opened.counters,
        opened.variables,
    )
    .expect("the variables of the part apply");
    assert!(part.regenerate(0).is_ok(), "the part builds");
    part
}

/// What showing the regions of a Surface Sketch costs: the triangles of the Faces laid into the flat, the triangles of
/// every region laid on them, and the counters of laying the regions.
struct RegionsShown {
    laid: usize,
    regions: Vec<usize>,
    counters: CounterSet,
}

impl RegionsShown {
    /// The evaluations of Surfaces and Curves.
    fn evaluations(&self) -> u64 {
        self.counters.get(Counter::SurfaceEvaluations) + self.counters.get(Counter::CurveEvaluations)
    }
}

/// The regions of the Surface Sketch named `sketch` in `part` laid at the quality a part is opened with, as the view of
/// the open sketch lays them, with the counters of laying the regions on the laid Faces.
fn regions_shown(part: &Part, sketch: &str) -> RegionsShown {
    let at = part
        .features()
        .iter()
        .position(|f| f.name().to_text() == sketch)
        .expect("the sketch is a feature of the part");
    let state = part.state_after(at).expect("the part is built");
    let entry = state.sketch(part.features()[at].name()).expect("a sketch");
    let (placement, regions) = (
        entry.faces().expect("a Surface Sketch"),
        entry.regions_on_faces().expect("its regions"),
    );
    let quality = MeshQuality::new(OPEN_CHORD, OPEN_ANGLE);
    let laid = regions.laid_faces(placement, quality);
    let (shown, record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, || {
        regions.laid(placement, &laid, quality)
    });
    RegionsShown {
        laid: laid.faces.iter().map(|f| f.triangles.len() / 3).sum(),
        regions: shown.iter().map(|r| r.triangles.len() / 3).collect(),
        counters: record.expect("recorded").counters,
    }
}

/// A seam that crosses windows joins the windows into the boundary of the cut strip; the meshes of all faces, each
/// from the samples they share at their edges, then still enclose the solid, whose volume by hand is
/// π r² h − 2 · 6 · 2 (w √(r² − w²) + r² asin(w / r)) with r = 10, h = 20, w = 9.
#[test]
fn the_meshes_around_a_seam_through_windows_enclose_the_solid() {
    let part = built("bugs/windows-of-two-rows-covering-every-meridian-of-a-cylinder.part.json");
    let world = part.current().world();
    let tessellation = Tessellation::new(world, MeshQuality::new(0.002, 0.1));
    let mut enclosed = 0.0;
    for (id, _) in world.faces().iter() {
        let mesh = tessellation.face(id).expect("a mesh per face");
        assert!(mesh.complete, "{id:?} meets the quality");
        for t in mesh.triangles.chunks(3) {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| mesh.points[i as usize]);
            enclosed += a.dot(b.cross(c)) / 6.0;
        }
    }
    // The meshes deviate from the surfaces by at most the chord, over the area of the part.
    assert!(
        (enclosed - 2654.2163).abs() < 2766.35 * 0.002,
        "the meshes enclose {enclosed}"
    );
}

/// Every triangle of the part at `chord` and `angle` runs counterclockwise seen along the normals of its corners, by
/// more than the linear resolution as its height or within it.
fn no_triangle_is_turned(path: &str, chord: f64, angle: f64) {
    let part = built(path);
    let world = part.current().world();
    let tessellation = Tessellation::new(world, MeshQuality::new(chord, angle));
    for (id, _) in world.faces().iter() {
        let mesh = tessellation.face(id).expect("a mesh per face");
        assert!(mesh.complete, "{id:?} meets the quality");
        for t in mesh.triangles.chunks(3) {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| mesh.points[i as usize]);
            let normal = t
                .iter()
                .fold(pm_numerics::Vec3::ZERO, |sum, &i| sum + mesh.normals[i as usize]);
            let up = normal.normalized().expect("the normals of a triangle name a side");
            let height = (b - a).cross(c - a).dot(up) / a.dist(b).max(b.dist(c)).max(c.dist(a));
            assert!(
                height > -pm_numerics::LINEAR_RESOLUTION,
                "{id:?}: {a:?} {b:?} {c:?} stands turned by {height}"
            );
        }
    }
}

#[test]
fn the_mesh_of_a_round_with_samples_nearly_on_one_line_along_its_rim_does_not_fold() {
    no_triangle_is_turned(
        "bugs/round-that-grows-along-the-foot-of-a-plate-with-counterbores.part.json",
        0.02,
        0.15,
    );
}

/// The end of a lofted sheet whose rim is a V of two lines on the planar top at z = 35, apex (81.664, 0, 35), and an
/// arc on the planar bottom, filled G0. At the apex the fill's tangent plane is the plane of the top: the fill leaves
/// the apex outward, continuing the top, and no point of it near the top lies inside the V, where it would fold back
/// over the top.
#[test]
fn the_fill_of_a_nose_leaves_the_apex_of_its_v_rim_outward() {
    let part = built("meownurbs/a-g0-fill-of-a-nose-leaves-the-apex-of-its-v-rim-outward.part.json");
    let world = part.current().world();
    let fill = world
        .bodies()
        .iter()
        .map(|(id, _)| world.body(id))
        .find(|b| b.name().to_text() == "MeowNurbs 1 · Body()")
        .expect("the fill is a body of its own");
    // The V of the sketch at z = 35: from the apex to (65.890, ±60.141).
    let (apex, end) = ((81.66387436578209, 0.0), (65.8896532803774, 60.14104674639612));
    let inside_v = |x: f64, y: f64| x - apex.0 + y.abs() * (apex.0 - end.0) / end.1;
    let chord = 0.002;
    let tessellation = Tessellation::new(world, MeshQuality::new(chord, 0.1));
    let mut near_apex = 0;
    for face in fill.faces() {
        let mesh = tessellation.face(face.id()).expect("a mesh per face");
        for p in mesh.points.iter().filter(|p| p.z > 34.0 && p.y.abs() < 5.0) {
            near_apex += 1;
            assert!(
                inside_v(p.x, p.y) > -chord,
                "{p:?} lies inside the V, over the top, by {}",
                -inside_v(p.x, p.y)
            );
        }
    }
    assert!(near_apex > 0, "the mesh has points near the apex");
}

const STRAIGHT_RIM: &str = "bugs/annular-fill-with-a-straight-rim-edge.part.json";
const SPLIT_RIM: &str = "bugs/annular-fill-after-splitting-the-inner-rim.part.json";

/// Knit the two original sheets. The endpoints of the straight Edge identify it
/// independently of the names and directions assigned on import.
fn check_rim_blend(path: &str, kind: pm_naming::Token) {
    use pm_exchange::{ExchangeBody, StepHeader, write_step};
    use pm_features::prelude::*;
    use pm_features::{Feature, ImportFeature, KnitFeature, KnitResult};
    use pm_geometry::Curve;
    use pm_naming::{Reference, Token};

    let mut part = built(path);
    let state = part.current();
    let world = state.world();
    let fill = state
        .bodies()
        .iter()
        .map(|&id| world.body(id))
        .find(|body| body.faces().count() == 1)
        .expect("the fill is a single Face");
    let straight = fill
        .edges()
        .find(|e| matches!(e.curve(), Curve::Line(_)))
        .expect("straight rim");
    let ends: Vec<_> = straight.vertices().map(|v| v.point()).collect();
    let tolerance = straight.tolerance();
    let sheets = state
        .bodies()
        .iter()
        .map(|&id| Reference::new(state, world.body(id).name().clone()).expect("sheet reference"))
        .collect();
    let name = part.new_feature_name(Token::Knit);
    let at = part.insert(Feature::Knit(KnitFeature::new(name, sheets, KnitResult::Solid)));
    part.regenerate(at).expect("the sheets close a solid");

    // A round trip through the kernel can change the smooth flags and the stored tolerances.
    // The geometry and the two terminal Vertices of the chain must agree on both representations.
    const HEADER: StepHeader<'static> = StepHeader {
        file_name: "rim.step",
        time_stamp: "2026-01-01T00:00:00",
        product: "rim",
    };
    let state = part.current();
    let body = ExchangeBody {
        body: state.bodies()[0],
        name: HEADER.product,
    };
    let text = write_step(state.world(), &[body], &HEADER)
        .expect("export the solid")
        .text;
    let mut imported = Part::new(test_sink());
    let name = imported.new_feature_name(Token::Import);
    let file = ImportFeature::new(name, HEADER.file_name.to_owned(), Arc::from(text));
    let at = imported.insert(Feature::Import(file));
    imported.regenerate(at).expect("import the same solid");
    for solid in [part, imported] {
        blend_straight_rim(solid, kind, &ends, tolerance);
    }
}

/// Select only the straight Edge. The resulting strip must reach the two terminal Vertices
/// of the original five-Edge chain, with the requested section at both ends.
fn blend_straight_rim(mut part: Part, kind: pm_naming::Token, ends: &[pm_numerics::Vec3], tolerance: f64) {
    use pm_face_algorithms::prelude::*;
    use pm_features::prelude::*;
    use pm_features::{ChamferFeature, ChamferMeasure, ChamferSet, Feature, FilletFeature, FilletSet};
    use pm_geometry::Curve;
    use pm_naming::{Reference, Token};
    use pm_topology::{BlendKind, BodyKind};

    let state = part.current();
    let world = state.world();
    let solid = world.body(state.bodies()[0]);
    let edge = solid
        .edges()
        .find(|e| {
            matches!(e.curve(), Curve::Line(_))
                && ends
                    .iter()
                    .all(|&p| e.vertices().any(|v| p.coincides(v.point(), tolerance + e.tolerance())))
        })
        .expect("the straight Edge after knitting");
    let chain = edge.tangent_chain();
    assert_eq!(chain.len(), 5);
    let tips: Vec<_> = chain
        .iter()
        .flat_map(|&id| world.edge(id).vertices())
        .filter(|v| v.edges().filter(|e| chain.contains(&e.id())).count() == 1)
        .map(|v| (v.point(), v.tolerance()))
        .collect();
    assert_eq!(tips.len(), 2);
    let targets = vec![Reference::new(state, edge.name().expect("named Edge").clone()).expect("Edge reference")];
    let name = part.new_feature_name(kind);
    let size = 1.0;
    let feature = match kind {
        Token::Fillet => {
            let set = FilletSet {
                targets,
                size,
                controls: Vec::new(),
            };
            Feature::Fillet(FilletFeature::new(name, vec![set], true))
        }
        Token::Chamfer => {
            let set = ChamferSet {
                targets,
                measure: ChamferMeasure::Equal { width: size },
            };
            Feature::Chamfer(ChamferFeature::new(name, vec![set], true))
        }
        _ => unreachable!("a fillet or a chamfer"),
    };
    let at = part.insert(feature);
    part.regenerate(at)
        .expect("one selected Edge blends the whole tangent chain");
    let state = part.current();
    let world = state.world();
    let [id] = state.bodies() else {
        panic!("one Body after blending")
    };
    let body = world.body(*id);
    assert_eq!(body.kind(), BodyKind::Solid);
    let errors = world.deep_check(Some(*id));
    assert!(errors.is_empty(), "{errors:?}");
    for (p, tol) in tips {
        let cap = body
            .faces()
            .find(|f| {
                matches!(f.blend(), Some(BlendKind::End))
                    && f.edges()
                        .flat_map(|e| e.vertices())
                        .any(|v| p.coincides(v.point(), tol + v.tolerance()))
            })
            .unwrap_or_else(|| panic!("the blend reaches the end of the tangent chain at {p:?}"));
        let section = cap
            .edges()
            .flat_map(|edge| edge.faces())
            .find_map(|f| match f.blend() {
                Some(BlendKind::Section(section, _)) => Some(section),
                _ => None,
            })
            .expect("the end Face bounds a blend");
        assert_eq!(section.is_chord(), kind == Token::Chamfer);
        assert_eq!(section.constant_offsets(), Some([size, size]));
    }
}

#[test]
fn the_straight_rim_fillets_across_the_fill() {
    check_rim_blend(STRAIGHT_RIM, pm_naming::Token::Fillet);
}

#[test]
fn the_straight_rim_chamfers_across_the_fill() {
    check_rim_blend(STRAIGHT_RIM, pm_naming::Token::Chamfer);
}

#[test]
fn the_straight_rim_fillets_across_the_fill_after_the_inner_rim_is_split() {
    check_rim_blend(SPLIT_RIM, pm_naming::Token::Fillet);
}

#[test]
fn the_straight_rim_chamfers_across_the_fill_after_the_inner_rim_is_split() {
    check_rim_blend(SPLIT_RIM, pm_naming::Token::Chamfer);
}

/// The rounds of the plate end at the corners of the rim, on smooth edges that cross it at a slant. A flat end at the
/// station of a corner would stand beside that edge and border the underside instead of the round of the plate.
#[test]
fn the_round_of_the_rim_ends_on_the_smooth_edges_of_the_rounded_plate() {
    use pm_features::Feature;
    use pm_topology::BlendKind;

    let part = built("bugs/end-a-round-on-the-smooth-edges-of-a-rounded-plate.part.json");
    let fillets: Vec<_> = part
        .features()
        .iter()
        .filter(|feature| matches!(feature, Feature::Fillet(_)))
        .map(Feature::name)
        .collect();
    let [of_the_plate, of_the_rim] = fillets[..] else {
        panic!("two rounds, got {fillets:?}")
    };
    let state = part.current();
    let world = state.world();
    let ends: Vec<_> = state
        .bodies()
        .iter()
        .flat_map(|&body| world.body(body).faces())
        .filter(|face| {
            face.name().owning_feature().as_ref() == Some(of_the_rim)
                && !matches!(face.blend(), Some(BlendKind::Section(..)))
        })
        .collect();
    assert_eq!(ends.len(), 2, "an end Face at each corner");
    for end in ends {
        let borders_a_round_of_the_plate = end.lanes().any(|lane| {
            lane.edge()
                .faces()
                .any(|face| face.name().owning_feature().as_ref() == Some(of_the_plate))
        });
        assert!(borders_a_round_of_the_plate, "{:?} stands beside the edge", end.id());
    }
}

/// The outside rim has seven turns. Its tangent runs cross support boundaries,
/// including a change on the extension beyond the meeting of two bands.
#[test]
fn the_round_on_the_knitted_outer_rim_forms_one_closed_band() {
    use std::collections::BTreeSet;

    use pm_topology::{BlendKind, BodyKind};

    let part = built("bugs/fillet-of-the-outer-rim-across-changes-of-support.part.json");
    let fillet = part.features().last().expect("the last feature rounds the rim").name();
    let state = part.current();
    let world = state.world();
    let [id] = state.bodies() else {
        panic!("one Body after rounding")
    };
    let body = world.body(*id);
    assert_eq!(body.kind(), BodyKind::Solid);
    let errors = world.deep_check(Some(*id));
    assert!(errors.is_empty(), "{errors:?}");
    let tessellation = Tessellation::new(world, MeshQuality::new(OPEN_CHORD, OPEN_ANGLE));
    let mut band = BTreeSet::new();
    for face in body.faces() {
        let mesh = tessellation.face(face.id()).expect("a mesh for every Face");
        assert!(
            mesh.complete && !mesh.triangles.is_empty(),
            "incomplete mesh of {:?}",
            face.id()
        );
        if face.name().owning_feature().as_ref() == Some(fillet) {
            let Some(BlendKind::Section(section, _)) = face.blend() else {
                panic!("no end Face on a closed rim")
            };
            assert_eq!(section.constant_ball_radius(), Some(1.0));
            band.insert(face.id());
        }
    }

    // One circuit must visit every section Face exactly once. Each mitre is a shared sharp Edge.
    let start = *band.first().expect("the rim has a fillet");
    let mut visited = BTreeSet::new();
    let mut turns = BTreeSet::new();
    let mut current = start;
    let mut previous = None;
    while visited.insert(current) {
        let mut neighbours = BTreeSet::new();
        for edge in world.face(current).edges() {
            for other in edge
                .faces()
                .map(|f| f.id())
                .filter(|&f| f != current && band.contains(&f))
            {
                neighbours.insert(other);
                if !edge.is_smooth() {
                    turns.insert(edge.id());
                }
            }
        }
        assert_eq!(neighbours.len(), 2);
        let next = neighbours
            .into_iter()
            .find(|&f| Some(f) != previous)
            .expect("a way forward");
        previous = Some(current);
        current = next;
    }
    assert_eq!(current, start);
    assert_eq!(visited, band);
    assert_eq!(turns.len(), 7);
}

#[test]
fn the_mesh_of_a_fill_stays_inside_its_straight_rim_edge_as_the_view_zooms_in() {
    check_straight_rim(STRAIGHT_RIM, "MeowNurbs 3 · Body()");
}

#[test]
fn the_mesh_of_a_fill_stays_inside_its_straight_rim_edge_after_the_inner_rim_is_split() {
    check_straight_rim(SPLIT_RIM, "MeowNurbs 4 · Body()");
}

/// The ring is on one side of the plane through the straight Edge perpendicular to the inward direction at
/// its middle. The mesh must stay on that side within the tolerance of the Edge, even where the straight Edge
/// bends in the chart. The extrema of a plane distance over a triangle are at its corners.
fn check_straight_rim(path: &str, name: &str) {
    use pm_analysis::AnalysisFaceRef;
    use pm_geometry::Curve;
    use pm_oriented_geometry::OrientedLaneRef;

    let part = built(path);
    let world = part.current().world();
    let fill = world
        .bodies()
        .iter()
        .map(|(id, _)| world.body(id))
        .find(|body| body.name().to_text() == name)
        .expect("the ring is a Body of its own");
    let face = fill.faces().next().expect("the ring has one Face");
    let rim = face
        .lanes()
        .find(|lane| matches!(lane.edge().curve(), Curve::Line(_)))
        .expect("one straight Edge on the outer Loop");
    let (a, b) = rim.range();
    let inward = rim.inward((a + b) * 0.5).normalized().expect("a regular Lane");
    let origin = rim.start_point();
    let tolerance = rim.edge().tolerance();
    // The view halves its chord at each zoom step, from the opening chord down to a micrometre.
    const FINEST_CHORD: f64 = 1.0 / 1024.0;
    let mut chord = OPEN_CHORD;
    while chord >= FINEST_CHORD {
        let mesh = face.mesh(MeshQuality::new(chord, OPEN_ANGLE));
        assert!(mesh.complete, "the ring meets the quality at chord {chord}");
        let beyond = mesh
            .points
            .iter()
            .map(|&p| (origin - p).dot(inward))
            .fold(0.0, f64::max);
        assert!(
            beyond <= tolerance,
            "at chord {chord} the mesh reaches {beyond} past the Edge"
        );
        chord *= 0.5;
    }
}

/// Fifteen closed curves on a quarter of a lofted belly of 40 Faces, their 16 regions laid at the quality a part is
/// opened with: laying all of them costs fewer evaluations than the mesh of one Face of them with the samples of the
/// Body, and their triangles and evaluations stay within the values measured.
#[test]
fn the_regions_of_fifteen_shapes_on_a_belly_cost_their_boundaries_and_lie_on_the_laid_triangles() {
    let part = built("bugs/surface-sketch-with-fifteen-shapes.part.json");
    let shown = regions_shown(&part, "SurfaceSketch 1");
    assert_eq!(shown.regions.len(), 16);
    let at = part
        .features()
        .iter()
        .position(|f| f.name().to_text() == "SurfaceSketch 1")
        .expect("the sketch");
    let regions = part
        .state_after(at)
        .and_then(|state| state.sketch(part.features()[at].name()))
        .and_then(|entry| entry.regions_on_faces())
        .expect("its regions");
    let one = regions.regions()[0].faces[0].0;
    let (_, record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, || {
        regions.world().meshes(&[one], MeshQuality::new(OPEN_CHORD, OPEN_ANGLE))
    });
    let counters = record.expect("recorded").counters;
    let mesh_of_one = counters.get(Counter::SurfaceEvaluations) + counters.get(Counter::CurveEvaluations);
    let triangles: usize = shown.regions.iter().sum();
    println!(
        "{} evaluations, {triangles} triangles on {} laid, {mesh_of_one} evaluations for the mesh of one Face",
        shown.evaluations(),
        shown.laid
    );
    assert!(shown.evaluations() < mesh_of_one);
    // The values measured.
    assert!(shown.evaluations() <= counter_bound(FIFTEEN_EVALUATIONS) as u64);
    assert!(triangles <= counter_bound(FIFTEEN_TRIANGLES));
}

/// The same three paws on either side of a lofted belly, each embossed, so that the second sketch lies on a Body of 102
/// Faces and the first on one of 57: laying the regions of the second costs no more than those of the first, and the
/// triangles and evaluations of both stay within the values measured.
#[test]
fn the_regions_of_paws_on_either_side_of_a_belly_cost_alike() {
    let part = built("bugs/surface-sketches-on-both-sides-of-a-belly.part.json");
    let (first, second) = (
        regions_shown(&part, "SurfaceSketch 1"),
        regions_shown(&part, "SurfaceSketch 2"),
    );
    let triangles = |shown: &RegionsShown| shown.regions.iter().sum::<usize>();
    for shown in [&first, &second] {
        println!(
            "{} evaluations, {} triangles on {} laid",
            shown.evaluations(),
            triangles(shown),
            shown.laid
        );
    }
    // The values measured.
    assert!(second.evaluations() <= counter_bound(first.evaluations() as usize) as u64);
    assert!(first.evaluations() <= counter_bound(PAWS_EVALUATIONS) as u64);
    assert!(triangles(&first).max(triangles(&second)) <= counter_bound(PAWS_TRIANGLES));
}

#[test]
fn the_cut_and_its_round_stay_compact_after_repeated_offsets_of_a_chamfer_support() {
    use pm_geometry::{Curve, Surface};

    // Both the cut and the spine of the round use 1,008 control points. Allow a factor of two for changes
    // in the subdivision of the intersection.
    const MAX_CONTROL_POINTS: usize = 2 * 1_008;
    let part = built("bugs/round-a-cut-after-offsetting-a-chamfer-support.part.json");
    let state = part.current();
    let body = state.world().body(state.bodies()[0]);
    let check = |curve: &Curve| {
        if let Curve::Nurbs(spline) = curve {
            let count = spline.points().len();
            assert!(
                count <= MAX_CONTROL_POINTS,
                "the intersection uses {count} control points"
            );
        }
    };
    for edge in body.edges() {
        check(edge.curve());
    }
    let mut rounds = 0;
    for face in body.faces() {
        if let Surface::Blend(round) = face.surface() {
            check(round.edge());
            rounds += 1;
        }
    }
    // The two skins of the original round and the round on the cut.
    assert_eq!(rounds, 3);
}
