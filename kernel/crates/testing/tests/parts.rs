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
