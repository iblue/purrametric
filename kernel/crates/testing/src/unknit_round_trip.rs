//! The round trip of the part tests through Unknit and Knit: every Body of every part test that builds, taken apart
//! into a sheet per Face ([`OperationsWorld::unknit`]) and knit again ([`OperationsWorld::knit`]), compared with what it
//! was: its kind, the names of its Faces, the numbers of its Loops, Lanes, Edges and Vertices, its volume and its area
//! within the accuracy of a measurement, and the full check of the kernel. The knit of the kernel merges no Faces, so
//! that every Body has to come back Face for Face.
//!
//! Two kinds of Bodies are left out and counted: a sheet of a single Face, from which nothing comes off, and a Body of
//! several shells (a solid with a cavity), whose shells share no Edge along which a knit could join them.

use std::collections::BTreeMap;
use std::fmt::Write;
use std::panic::{AssertUnwindSafe, catch_unwind};

use pm_analysis::prelude::*;
use pm_naming::Name;
use pm_numerics::Transform;
use pm_operations::prelude::*;
use pm_topology::{BodyId, BodyKind, BodyRef, FaceId, World};

use crate::TestRunner;
use crate::library::panic_text;
use crate::runner::MASS_TARGET;
use crate::step_round_trip::{surface_kinds, within};
use crate::test::PartTest;

/// What became of one Body of a part test taken apart and knit again.
#[derive(Clone, Debug, PartialEq)]
pub struct BodyUnknit {
    /// The name of the Body, as the logs of the kernel write it.
    pub name: String,
    /// The kinds of the Surfaces of its Faces with their counts ([`pm_geometry::Surface::variant_name`]).
    pub surfaces: BTreeMap<&'static str, usize>,
    /// What differs from the Body it was, or why it could not be knit; empty if it came back.
    pub differences: Vec<String>,
}

/// What became of the Bodies of one part test.
#[derive(Clone, Debug, PartialEq)]
pub enum TestUnknit {
    /// The part does not build: nothing to take apart.
    NotBuilt,
    /// The part could not be read or built: why.
    Failed(String),
    /// The Bodies taken apart and knit again, and the number of those left out (see the module).
    Compared(Vec<BodyUnknit>, usize),
}

/// The numbers of the objects of a Body, each with what it counts.
fn counts(body: BodyRef<'_>) -> [(&'static str, usize); 5] {
    [
        ("shells", body.shells().count()),
        ("loops", body.faces().map(|f| f.loops().count()).sum()),
        ("lanes", body.faces().map(|f| f.lanes().count()).sum()),
        ("edges", body.edges().count()),
        ("vertices", body.vertices().count()),
    ]
}

/// The names of the Faces of a Body, sorted.
fn face_names(body: BodyRef<'_>) -> Vec<&Name> {
    let mut names: Vec<&Name> = body.faces().map(|f| f.name()).collect();
    names.sort();
    names
}

/// What differs in the Body `body` of `world` after it was taken apart and knit again, in a copy of the World.
///
/// # Errors
/// A text for the developer if a measurement does not converge or the knit is refused.
fn compared(world: &World, body: BodyId) -> Result<Vec<String>, String> {
    let before = world.body(body);
    let faces: Vec<FaceId> = before.faces().map(|f| f.id()).collect();
    let mut changed = world.clone();
    let sheets = changed.unknit(&faces, false, Name::clone);
    if sheets.len() != faces.len() {
        return Ok(vec![format!("{} sheets of {} faces", sheets.len(), faces.len())]);
    }
    let solid = before.kind() == BodyKind::Solid;
    let knitted = changed
        .knit(&sheets, solid, None)
        .map_err(|e| format!("not knit: {e:?}"))?;
    let after = changed.body(knitted.body);
    let mut differences = Vec::new();
    if after.kind() != before.kind() {
        differences.push(format!("{:?} became {:?}", before.kind(), after.kind()));
    }
    if face_names(after) != face_names(before) {
        differences.push("the names of the faces".to_string());
    }
    for ((what, a), (_, b)) in counts(before).into_iter().zip(counts(after)) {
        if a != b {
            differences.push(format!("{what}: {a} became {b}"));
        }
    }
    let figures = |body: BodyRef<'_>| {
        let measured = body.measure().map_err(|e| format!("not measured: {e:?}"))?;
        Ok::<_, String>((measured.mass.map_or(0.0, |mass| mass.volume), measured.area))
    };
    let ((v0, a0), (v1, a1)) = (figures(before)?, figures(after)?);
    let size = before.bounding_box(&Transform::IDENTITY).diagonal();
    // Both sides are measured, each within the accuracy.
    let area_allowed = 2.0 * MASS_TARGET * size * size;
    if !within(v0, v1, area_allowed * size) {
        differences.push(format!("volume: {v0} became {v1}"));
    }
    if !within(a0, a1, area_allowed) {
        differences.push(format!("area: {a0} became {a1}"));
    }
    if let Some(problem) = changed.deep_check(Some(knitted.body)).first() {
        differences.push(format!("not valid: {problem:?}"));
    }
    Ok(differences)
}

/// The round trip of the Bodies of `test` through Unknit and Knit (see the module). A bug of the kernel in it is a
/// difference of the Body, not a failure of the run.
///
/// # Parameters
/// - `runner`: the runner that regenerates the part.
/// - `test`: the part test.
///
/// # Returns
/// What became of its Bodies.
///
/// # Cost
/// One regeneration of the part, and per Body a copy of the World, an unknit, a knit and two measurements.
pub fn unknit_round_trip(runner: &TestRunner, test: &PartTest) -> TestUnknit {
    let part = match runner.built(test) {
        Ok(Some(part)) => part,
        Ok(None) => return TestUnknit::NotBuilt,
        Err(reason) => return TestUnknit::Failed(reason),
    };
    let world = part.current().world();
    let (mut bodies, mut left_out) = (Vec::new(), 0);
    for &body in part.current().bodies() {
        let own = world.body(body);
        if own.shells().count() > 1 || (own.kind() == BodyKind::Sheet && own.faces().count() == 1) {
            left_out += 1;
            continue;
        }
        let differences = match catch_unwind(AssertUnwindSafe(|| compared(world, body))) {
            Ok(Ok(differences)) => differences,
            Ok(Err(reason)) => vec![reason],
            Err(panic) => vec![format!("a bug: {}", panic_text(&*panic))],
        };
        bodies.push(BodyUnknit {
            name: own.name().to_text(),
            surfaces: surface_kinds([own]),
            differences,
        });
    }
    TestUnknit::Compared(bodies, left_out)
}

/// The round trip of every part test under `runner`'s parts whose name `filters` match (all without filters), in the
/// order of their names (see [`unknit_round_trip`]).
///
/// # Errors
/// A text for the developer if the tests cannot be read or a filter matches no test.
///
/// # Cost
/// One [`unknit_round_trip`] per test, [`TestRunner::jobs`] of them at a time.
pub fn unknit_round_trips(runner: &TestRunner, filters: &[String]) -> Result<Vec<(String, TestUnknit)>, String> {
    runner.over_part_tests(filters, |test| unknit_round_trip(runner, test))
}

/// The text of a run: a summary (tests, Bodies taken apart, Bodies that came back, Bodies left out), then every test
/// that failed and every Body that did not come back, with its differences and the kinds of its Surfaces.
pub fn unknit_round_trip_report(results: &[(String, TestUnknit)]) -> String {
    let (mut built, mut taken, mut back, mut left_out) = (0, 0, 0, 0);
    let mut findings = String::new();
    for (test, result) in results {
        match result {
            TestUnknit::NotBuilt => {}
            TestUnknit::Failed(reason) => writeln!(findings, "FAILED {test}: {reason}").expect("a string"),
            TestUnknit::Compared(bodies, others) => {
                built += 1;
                left_out += others;
                taken += bodies.len();
                for b in bodies {
                    if b.differences.is_empty() {
                        back += 1;
                        continue;
                    }
                    writeln!(
                        findings,
                        "DIFFERS {test} / {}: {}; surfaces {:?}",
                        b.name,
                        b.differences.join("; "),
                        b.surfaces
                    )
                    .expect("a string");
                }
            }
        }
    }
    format!(
        "{} tests, {built} built; {taken} bodies taken apart and knit again, {back} came back; {left_out} bodies left \
         out\n{findings}",
        results.len()
    )
}

/// True if every Body that was taken apart came back and no test failed.
pub fn unknit_round_trips_agree(results: &[(String, TestUnknit)]) -> bool {
    results.iter().all(|(_, result)| match result {
        TestUnknit::NotBuilt => true,
        TestUnknit::Failed(_) => false,
        TestUnknit::Compared(bodies, _) => bodies.iter().all(|b| b.differences.is_empty()),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_run_agrees_only_if_every_body_came_back_and_names_those_that_did_not() {
        let body = |differences: Vec<String>| BodyUnknit {
            name: "Extrude 1 · Body()".to_string(),
            surfaces: BTreeMap::from([("Plane", 6)]),
            differences,
        };
        let good = vec![
            ("a".to_string(), TestUnknit::NotBuilt),
            ("b".to_string(), TestUnknit::Compared(vec![body(Vec::new())], 1)),
        ];
        assert!(unknit_round_trips_agree(&good));
        assert_eq!(
            unknit_round_trip_report(&good),
            "2 tests, 1 built; 1 bodies taken apart and knit again, 1 came back; 1 bodies left out\n"
        );
        let differing = vec![(
            "c".to_string(),
            TestUnknit::Compared(vec![body(vec!["edges: 12 became 13".to_string()])], 0),
        )];
        assert!(!unknit_round_trips_agree(&differing));
        assert!(unknit_round_trip_report(&differing).contains("DIFFERS c / Extrude 1 · Body(): edges: 12 became 13"));
        let failed = vec![("d".to_string(), TestUnknit::Failed("not read".to_string()))];
        assert!(!unknit_round_trips_agree(&failed));
        assert!(unknit_round_trip_report(&failed).contains("FAILED d: not read"));
    }
}
