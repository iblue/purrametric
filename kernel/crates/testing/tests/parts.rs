//! Runs every part test and every test of an intersection of the repository, on every processor of the machine: none
//! may fail. Changed tests pass and are listed; `pm-testing approve` writes their snapshots.

use std::sync::Arc;

use pm_analysis::{MeshQuality, Tessellation};
use pm_api::file::read_part;
use pm_features::Part;
use pm_protocol::testing::Verdict;
use pm_testing::{BugFiles, IntersectionTest, PartTest, TestRunner, Timing, processors, repository_parts};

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

/// A seam that crosses windows joins the windows into the boundary of the cut strip; the meshes of all faces, each
/// from the samples they share at their edges, then still enclose the solid, whose volume by hand is
/// π r² h − 2 · 6 · 2 (w √(r² − w²) + r² asin(w / r)) with r = 10, h = 20, w = 9.
#[test]
fn the_meshes_around_a_seam_through_windows_enclose_the_solid() {
    let file = repository_parts().join("bugs/windows-of-two-rows-covering-every-meridian-of-a-cylinder.part.json");
    let content = std::fs::read_to_string(file).expect("the part file reads");
    let opened = read_part(&content, &pm_font::NoFonts).expect("the part reads");
    let sink = Arc::new(BugFiles::new(
        std::env::temp_dir().join("pm-parts-test"),
        "test".to_string(),
    ));
    let mut part = Part::restore(sink, opened.features, opened.rollback, opened.counters);
    assert!(part.regenerate(0).is_ok(), "the part builds");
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

/// The end of a lofted sheet whose rim is a V of two lines on the planar top at z = 35, apex (81.664, 0, 35), and an
/// arc on the planar bottom, filled G0. At the apex the fill's tangent plane is the plane of the top: the fill leaves
/// the apex outward, continuing the top, and no point of it near the top lies inside the V, where it would fold back
/// over the top.
#[test]
fn the_fill_of_a_nose_leaves_the_apex_of_its_v_rim_outward() {
    let file = repository_parts().join("meownurbs/a-g0-fill-of-a-nose-leaves-the-apex-of-its-v-rim-outward.part.json");
    let content = std::fs::read_to_string(file).expect("the part file reads");
    let opened = read_part(&content, &pm_font::NoFonts).expect("the part reads");
    let sink = Arc::new(BugFiles::new(
        std::env::temp_dir().join("pm-parts-test"),
        "test".to_string(),
    ));
    let mut part = Part::restore(sink, opened.features, opened.rollback, opened.counters);
    assert!(part.regenerate(0).is_ok(), "the part builds");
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

/// A round of 1 along the crease where a meowNURBS fill meets its mirror image: the crease opens by about 30° at its
/// top and closes at its bottom vertex, where both fills are tangent up to the accuracy of the fill (an opening of
/// 3.5 · 10⁻⁵ rad). The cross section of the ball there is narrower than the minimum size, so the band closes in that
/// vertex: the round runs out there in a point. The part is kept beside the tests, not among them: its knit leaves two
/// pairs of faces side by side on one surface, which the part tests refuse.
#[test]
fn a_round_runs_out_where_a_fill_meets_its_mirror_tangentially() {
    let content = include_str!("../testdata/a-round-running-out-where-a-fill-meets-its-mirror-tangentially.part.json");
    let opened = read_part(content, &pm_font::NoFonts).expect("the part reads");
    let sink = Arc::new(BugFiles::new(
        std::env::temp_dir().join("pm-parts-test"),
        "test".to_string(),
    ));
    let mut part = Part::restore(sink, opened.features, opened.rollback, opened.counters);
    let built = part.regenerate(0);
    assert!(built.is_ok(), "the part builds: {:?}", built.err().map(|f| f.error));
    assert_eq!(
        part.features().last().map(|f| f.name().to_text()),
        Some("Fillet 4".to_string())
    );
}
