//! The round trip of the part tests through STEP: the solids of every part test that builds, written as a STEP file
//! ([`write_step`]) and read back by the reader of the kernel ([`read_step`]), compared body by body with the solids
//! they were: as many shells, faces and edges, the vertices and one more per ring (a STEP edge has vertices, a ring
//! none), and the volume, the area and the centroid within the tolerances the file and the measurement leave open
//! ([`BodyRoundTrip`]). A body that does not come back is a finding about the writer, the reader or the import, listed
//! with the kinds of its surfaces.
//!
//! Sheets are not written ([`pm_exchange::StepWriteError::NotSolid`]), so a test counts its sheets and leaves them out.

use std::collections::BTreeMap;
use std::fmt::Write;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::path::Path;

use pm_analysis::prelude::*;
use pm_exchange::{StepBody, StepHeader, read_step, write_step};
use pm_geometry::CurveEval;
use pm_numerics::{Comparison, Transform, Vec3, compare_with_tolerance, larger_exact};
use pm_topology::{BodyId, BodyKind, BodyRef, World};

use crate::library::{panic_text, reference_name};
use crate::runner::{AREA_TOLERANCE, MASS_TARGET};
use crate::test::PartTest;
use crate::{TestRunner, unmatched_filters};

/// The header of the files of the round trip: the time stamp is fixed, so that the files are the same in every run.
const HEADER: StepHeader<'static> = StepHeader {
    file_name: "round-trip.step",
    time_stamp: "2026-01-01T00:00:00",
    product: "round trip",
};

/// What became of one solid of a part test written and read back.
///
/// Invariant: `volume`, `area` and `centroid` hold the figures before and after; `allowed` the deviations the
/// comparison allows for each. Established by [`step_round_trip`].
#[derive(Clone, Debug, PartialEq)]
pub struct BodyRoundTrip {
    /// The name of the body, as the logs of the kernel write it.
    pub name: String,
    /// The kinds of the surfaces of its faces with their counts ([`pm_geometry::Surface::variant_name`]).
    pub surfaces: BTreeMap<&'static str, usize>,
    /// The faces written exactly, the faces and the edges fitted, the largest deviation of a fit and the uncertainty of
    /// the file.
    pub written: (usize, usize, usize, f64, f64),
    /// The counts that differ: what, as many as before, as many as read back.
    pub counts: Vec<(&'static str, usize, usize)>,
    /// The volume before and read back.
    pub volume: (f64, f64),
    /// The area before and read back.
    pub area: (f64, f64),
    /// The centroid before and read back.
    pub centroid: (Vec3, Vec3),
    /// The deviations allowed for the volume, the area and the centroid: the uncertainty of the file over the area,
    /// twice the accuracy of a measurement ([`MASS_TARGET`]) of the box of the body, and for the area
    /// [`AREA_TOLERANCE`] relative.
    pub allowed: (f64, f64, f64),
}

impl BodyRoundTrip {
    /// True if the body came back: the same counts and every figure within what is allowed.
    pub fn agrees(&self) -> bool {
        let within = |a: f64, b: f64, tol: f64| match compare_with_tolerance(a, b, tol) {
            Comparison::Within => true,
            Comparison::Less | Comparison::Greater => false,
        };
        self.counts.is_empty()
            && within(self.volume.0, self.volume.1, self.allowed.0)
            && within(self.area.0, self.area.1, self.allowed.1)
            && within(self.centroid.0.dist(self.centroid.1), 0.0, self.allowed.2)
    }
}

/// What became of the solids of one part test.
#[derive(Clone, Debug, PartialEq)]
pub enum TestRoundTrip {
    /// The part does not build: nothing to write.
    NotBuilt,
    /// The part builds without a solid; the number of its sheets.
    NoSolid(usize),
    /// The solids could not be written, read or compared: why, and the kinds of the surfaces of the solids.
    Failed(String, BTreeMap<&'static str, usize>),
    /// The solids, each written and read back, and the number of sheets left out.
    Compared(Vec<BodyRoundTrip>, usize),
}

/// The kinds of the surfaces of the faces of `bodies` with their counts.
fn surface_kinds<'w>(bodies: impl IntoIterator<Item = BodyRef<'w>>) -> BTreeMap<&'static str, usize> {
    let mut kinds = BTreeMap::new();
    for body in bodies {
        for face in body.faces() {
            *kinds.entry(face.surface().variant_name()).or_insert(0) += 1;
        }
    }
    kinds
}

/// The volume, the area and the centroid of a solid.
///
/// # Errors
/// A text for the developer if the measurement does not converge.
fn figures(body: BodyRef<'_>) -> Result<(f64, f64, Vec3), String> {
    let measured = body
        .measure()
        .map_err(|e| format!("{}: not measured ({e:?})", body.name().to_text()))?;
    let mass = measured.mass.expect("a solid has mass properties");
    Ok((mass.volume, measured.area, mass.centroid))
}

/// The length of the edges of a body, each once: how far the boundaries of its faces reach, along which a boundary
/// that moves within the uncertainty of a file changes the area of the faces on both sides.
///
/// # Errors
/// A text for the developer if the length of an edge does not converge.
fn edge_length(body: BodyRef<'_>) -> Result<f64, String> {
    body.edges().try_fold(0.0, |sum, e| {
        e.curve()
            .length(e.t0(), e.t1())
            .map(|length| sum + length)
            .map_err(|error| format!("{}: the length of an edge ({error:?})", body.name().to_text()))
    })
}

/// Writes the solids `solids` of `world`, into `out` if given, reads them back and compares them.
///
/// # Errors
/// A text for the developer if writing, reading or a measurement fails.
fn compared(world: &World, solids: &[BodyId], out: Option<&Path>) -> Result<Vec<BodyRoundTrip>, String> {
    let names: Vec<String> = solids.iter().map(|&b| world.body(b).name().to_text()).collect();
    let bodies: Vec<StepBody<'_>> = solids
        .iter()
        .zip(&names)
        .map(|(&body, name)| StepBody { body, name })
        .collect();
    let written = write_step(world, &bodies, &HEADER).map_err(|e| format!("not written: {e:?}"))?;
    if let Some(path) = out {
        std::fs::write(path, &written.text).map_err(|e| format!("{}: {e}", path.display()))?;
    }
    let mut read = World::new();
    let back = read_step(written.text.as_bytes(), &mut read, reference_name).map_err(|e| format!("not read: {e:?}"))?;
    if back.len() != solids.len() {
        return Err(format!("{} solids read back of {}", back.len(), solids.len()));
    }
    let problems = read.deep_check(None);
    if !problems.is_empty() {
        return Err(format!("read back, but not valid: {:?}", problems.first()));
    }
    let mut result = Vec::with_capacity(solids.len());
    for (&a, &b) in solids.iter().zip(&back) {
        let (before, after) = (world.body(a), read.body(b));
        let rings = before.edges().filter(|e| e.is_ring()).count();
        let mut counts = Vec::new();
        for (what, x, y) in [
            ("shells", before.shells().count(), after.shells().count()),
            ("faces", before.faces().count(), after.faces().count()),
            ("edges", before.edges().count(), after.edges().count()),
            ("vertices", before.vertices().count() + rings, after.vertices().count()),
        ] {
            if x != y {
                counts.push((what, x, y));
            }
        }
        let ((v0, a0, c0), (v1, a1, c1)) = (figures(before)?, figures(after)?);
        let size = before.bounding_box(&Transform::IDENTITY).diagonal();
        let measurement = 2.0 * MASS_TARGET;
        let allowed = (
            a0 * written.uncertainty + measurement * size * size * size,
            larger_exact(
                AREA_TOLERANCE * a0,
                measurement * size * size,
                "two bounds of the deviation of an area, the larger of which is allowed; a tie changes nothing",
            ) + 2.0 * edge_length(before)? * written.uncertainty,
            written.uncertainty + measurement * size,
        );
        result.push(BodyRoundTrip {
            name: before.name().to_text(),
            surfaces: surface_kinds([before]),
            written: (
                written.exact_faces,
                written.fitted_faces,
                written.fitted_edges,
                written.deviation,
                written.uncertainty,
            ),
            counts,
            volume: (v0, v1),
            area: (a0, a1),
            centroid: (c0, c1),
            allowed,
        });
    }
    Ok(result)
}

/// The round trip of the solids of `test` through STEP (see the module). A bug of the kernel while writing or reading
/// is a failure of the test, not of the run.
///
/// # Parameters
/// - `runner`: the runner that regenerates the part.
/// - `test`: the part test.
/// - `out`: a directory to keep the file in, named after the test (`/` as `__`, e.g. `fillet__box.step`), for a look
///   at it or another system; none to keep it in memory only.
///
/// # Returns
/// What became of its solids.
///
/// # Cost
/// One regeneration of the part, a write, a read and two measurements per solid.
pub fn step_round_trip(runner: &TestRunner, test: &PartTest, out: Option<&Path>) -> TestRoundTrip {
    let part = match catch_unwind(AssertUnwindSafe(|| runner.regenerated(test))) {
        Ok(Ok(part)) if part.first_uncomputed().is_none() => part,
        Ok(Ok(_)) => return TestRoundTrip::NotBuilt,
        Ok(Err(reason)) => return TestRoundTrip::Failed(reason, BTreeMap::new()),
        Err(panic) => return TestRoundTrip::Failed(format!("not built: {}", panic_text(&*panic)), BTreeMap::new()),
    };
    let state = part.current();
    let world = state.world();
    let (solids, sheets): (Vec<BodyId>, Vec<BodyId>) = state
        .bodies()
        .iter()
        .partition(|&&b| world.body(b).kind() == BodyKind::Solid);
    if solids.is_empty() {
        return TestRoundTrip::NoSolid(sheets.len());
    }
    let kinds = || surface_kinds(solids.iter().map(|&b| world.body(b)));
    let file = out.map(|directory| directory.join(format!("{}.step", test.name.replace('/', "__"))));
    match catch_unwind(AssertUnwindSafe(|| compared(world, &solids, file.as_deref()))) {
        Ok(Ok(bodies)) => TestRoundTrip::Compared(bodies, sheets.len()),
        Ok(Err(reason)) => TestRoundTrip::Failed(reason, kinds()),
        Err(panic) => TestRoundTrip::Failed(format!("a bug: {}", panic_text(&*panic)), kinds()),
    }
}

/// The round trip of every part test under `runner`'s parts whose name `filters` match (all without filters), in the
/// order of their names, the files kept in `out` if given (see [`step_round_trip`]).
///
/// # Errors
/// A text for the developer if the tests cannot be read or a filter matches no test.
///
/// # Cost
/// One [`step_round_trip`] per test.
pub fn step_round_trips(
    runner: &TestRunner,
    filters: &[String],
    out: Option<&Path>,
) -> Result<Vec<(String, TestRoundTrip)>, String> {
    let tests = PartTest::discover(runner.parts()).map_err(|e| format!("the tests cannot be read: {e:?}"))?;
    let unmatched = unmatched_filters(filters, tests.iter().map(|t| t.name.as_str()));
    if !unmatched.is_empty() {
        return Err(format!("no test matches {unmatched:?}"));
    }
    Ok(tests
        .iter()
        .filter(|t| t.matches(filters))
        .map(|t| (t.name.clone(), step_round_trip(runner, t, out)))
        .collect())
}

/// The text of a run: a summary (tests, solids written, solids that came back, the largest deviation of a fit and
/// uncertainty), then every test that failed and every solid that did not come back, with its differences and the kinds
/// of its surfaces.
pub fn step_round_trip_report(results: &[(String, TestRoundTrip)]) -> String {
    let mut out = String::new();
    let (mut built, mut solids, mut agreeing, mut sheets, mut fitted_faces, mut fitted_edges) = (0, 0, 0, 0, 0, 0);
    let (mut deviation, mut uncertainty): (f64, f64) = (0.0, 0.0);
    let mut findings = String::new();
    let larger = |a: f64, b: f64| larger_exact(a, b, "figures of a run, the largest of which it reports");
    for (test, result) in results {
        match result {
            TestRoundTrip::NotBuilt => {}
            TestRoundTrip::NoSolid(n) => {
                built += 1;
                sheets += n;
            }
            TestRoundTrip::Failed(reason, kinds) => {
                built += 1;
                writeln!(findings, "FAILED {test}: {reason}; surfaces {kinds:?}").expect("a string");
            }
            TestRoundTrip::Compared(bodies, n) => {
                built += 1;
                sheets += n;
                for b in bodies {
                    solids += 1;
                    fitted_faces += b.written.1;
                    fitted_edges += b.written.2;
                    deviation = larger(deviation, b.written.3);
                    uncertainty = larger(uncertainty, b.written.4);
                    if b.agrees() {
                        agreeing += 1;
                        continue;
                    }
                    writeln!(
                        findings,
                        "DIFFERS {test} / {}: counts {:?}; volume {} → {} (Δ {:.3e}, allowed {:.3e}); area {} → {} \
                         (Δ {:.3e}, allowed {:.3e}); centroid Δ {:.3e} (allowed {:.3e}); surfaces {:?}",
                        b.name,
                        b.counts,
                        b.volume.0,
                        b.volume.1,
                        b.volume.1 - b.volume.0,
                        b.allowed.0,
                        b.area.0,
                        b.area.1,
                        b.area.1 - b.area.0,
                        b.allowed.1,
                        b.centroid.0.dist(b.centroid.1),
                        b.allowed.2,
                        b.surfaces
                    )
                    .expect("a string");
                }
            }
        }
    }
    writeln!(
        out,
        "{} tests, {built} built; {solids} solids written and read back, {agreeing} agree; {sheets} sheets left out; \
         {fitted_faces} faces and {fitted_edges} edges fitted, largest deviation of a fit {deviation:.3e} mm, largest \
         uncertainty {uncertainty:.3e} mm",
        results.len()
    )
    .expect("a string");
    out.push_str(&findings);
    out
}

/// True if every test that built came back: no failure and every solid within what is allowed.
pub fn step_round_trips_agree(results: &[(String, TestRoundTrip)]) -> bool {
    results.iter().all(|(_, r)| match r {
        TestRoundTrip::NotBuilt | TestRoundTrip::NoSolid(_) => true,
        TestRoundTrip::Failed(..) => false,
        TestRoundTrip::Compared(bodies, _) => bodies.iter().all(BodyRoundTrip::agrees),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A body of volume 10, area 30 and its centroid at the origin, read back as `after`.
    fn body(after: (f64, f64, Vec3), counts: Vec<(&'static str, usize, usize)>) -> BodyRoundTrip {
        BodyRoundTrip {
            name: "Extrude 1 · Body()".to_string(),
            surfaces: BTreeMap::from([("Plane", 6)]),
            written: (6, 0, 0, 0.0, 1e-5),
            counts,
            volume: (10.0, after.0),
            area: (30.0, after.1),
            centroid: (Vec3::ZERO, after.2),
            allowed: (1e-4, 1e-4, 1e-5),
        }
    }

    #[test]
    fn a_body_agrees_within_what_is_allowed_and_with_its_counts() {
        assert!(body((10.0 + 5e-5, 30.0 - 5e-5, Vec3::new(5e-6, 0.0, 0.0)), Vec::new()).agrees());
        assert!(
            !body((10.0 + 2e-4, 30.0, Vec3::ZERO), Vec::new()).agrees(),
            "the volume"
        );
        assert!(!body((10.0, 30.0 + 2e-4, Vec3::ZERO), Vec::new()).agrees(), "the area");
        assert!(
            !body((10.0, 30.0, Vec3::new(0.0, 2e-5, 0.0)), Vec::new()).agrees(),
            "the centroid"
        );
        assert!(
            !body((10.0, 30.0, Vec3::ZERO), vec![("faces", 6, 7)]).agrees(),
            "the counts"
        );
    }

    #[test]
    fn the_report_counts_the_solids_and_lists_every_finding() {
        let results = vec![
            ("a".to_string(), TestRoundTrip::NotBuilt),
            (
                "b".to_string(),
                TestRoundTrip::Compared(vec![body((10.0, 30.0, Vec3::ZERO), Vec::new())], 1),
            ),
            (
                "c".to_string(),
                TestRoundTrip::Compared(vec![body((11.0, 30.0, Vec3::ZERO), Vec::new())], 0),
            ),
            (
                "d".to_string(),
                TestRoundTrip::Failed("not read".to_string(), BTreeMap::new()),
            ),
        ];
        let report = step_round_trip_report(&results);
        assert!(report.starts_with("4 tests, 3 built; 2 solids written and read back, 1 agree; 1 sheets left out;"));
        assert!(report.contains("DIFFERS c / Extrude 1 · Body()"));
        assert!(report.contains("FAILED d: not read"));
        assert!(!step_round_trips_agree(&results));
        assert!(step_round_trips_agree(&results[..2]));
    }
}
