//! The export of the part tests as STL: every solid of every part test that builds written as a binary STL file at
//! the standard accuracy ([`write_stl`]), each solid in a file of its own, read back ([`read_stl`]) and judged as a
//! reader sees it, by the numbers of the file ([`BodyStl`]): closed and oriented (no unpaired side), every piece of
//! connected triangles with the Euler characteristic of its shell (V − E + F = 2 − 2 G), the volume within the
//! deviation of the file over the area of the solid, every normal of length 1 on the side of the winding of its
//! triangle, and the same bytes again after the part is rebuilt into a new family of IDs. A solid that is refused or
//! fails is a finding about the tessellation or the writer, listed with the kinds of its surfaces.
//!
//! Sheets are not written ([`pm_exchange::StlWriteError::NotSolid`]), so a test counts its sheets and leaves them out.

use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::fmt::Write;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::path::Path;

use pm_analysis::prelude::*;
use pm_exchange::{ExchangeBody, StlAccuracy, StlDeviation, StlFormat, StlOptions, read_stl, write_stl};
use pm_features::Part;
use pm_geometric_algorithms::TriangleMesh;
use pm_numerics::{
    Comparison, Transform, compare_exact, compare_with_tolerance, larger_exact, single_precision_rounding,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, World};

use crate::library::panic_text;
use crate::parallel::in_parallel;
use crate::runner::MASS_TARGET;
use crate::step_round_trip::surface_kinds;
use crate::test::PartTest;
use crate::{TestRunner, unmatched_filters};

/// The deviation of the files: 1/2500 of the diagonal of the box of the solid, the accuracy of the preset Standard of
/// the dialog of the export, which is that of the earlier application.
pub const STL_STANDARD_FRACTION: f64 = 1.0 / 2500.0;

/// The largest angle between the normals of neighbouring points of a mesh of the files, in rad: that of the preset
/// Standard of the dialog of the export.
pub const STL_STANDARD_ANGLE: f64 = 0.3;

/// The most bytes of a file of the sweep: those of a file of the export of the UI ([`pm_api::export::STL_MAX_BYTES`]).
const MAX_BYTES: usize = pm_api::export::STL_MAX_BYTES;

/// What one solid of a part test looks like in its STL file.
///
/// Invariant: `pieces` and `shells` are sorted; `volume` holds the volume of the solid and that of its triangles,
/// `allowed` the deviation the comparison allows. Established by [`stl_export`].
#[derive(Clone, Debug, PartialEq)]
pub struct BodyStl {
    /// The name of the body, as the logs of the kernel write it.
    pub name: String,
    /// The kinds of the surfaces of its faces with their counts ([`pm_geometry::Surface::variant_name`]).
    pub surfaces: BTreeMap<&'static str, usize>,
    /// The number of triangles of the file.
    pub triangles: u32,
    /// The deviation of the file, d, and the chord of its meshes, c, in mm.
    pub deviation: (f64, f64),
    /// The sides of triangles that meet no other triangle at the same two points running the other way, or more than
    /// one.
    pub unpaired: usize,
    /// The Euler characteristic V − E + F of every piece of connected triangles, sorted.
    pub pieces: Vec<i64>,
    /// 2 − 2 G of every shell of the solid, G its genus, sorted.
    pub shells: Vec<i64>,
    /// The volume of the solid and the signed volume of its triangles.
    pub volume: (f64, f64),
    /// The deviation allowed for the volume: d times the area of the solid, and the accuracy of the measurement
    /// ([`MASS_TARGET`]) of the box of the solid.
    pub allowed: f64,
    /// The triangles whose written normal is neither zero nor of length 1 on the side of the winding of its corners.
    pub wrong_normals: usize,
    /// Whether the file is the same, byte for byte, after the part is rebuilt into a new family of IDs.
    pub same_after_rebuild: bool,
}

impl BodyStl {
    /// True if the file holds the solid as the export promises: closed, every piece with the characteristic of its
    /// shell, the volume within what is allowed, the normals on their side, the same bytes after a rebuild.
    pub fn agrees(&self) -> bool {
        let volume = match compare_with_tolerance(self.volume.1, self.volume.0, self.allowed) {
            Comparison::Within => true,
            Comparison::Less | Comparison::Greater => false,
        };
        self.unpaired == 0 && self.pieces == self.shells && volume && self.wrong_normals == 0 && self.same_after_rebuild
    }
}

/// What became of the solids of one part test.
#[derive(Clone, Debug, PartialEq)]
pub enum TestStl {
    /// The part does not build: nothing to write.
    NotBuilt,
    /// The part builds without a solid; the number of its sheets.
    NoSolid(usize),
    /// The part could not be built, or a solid could not be written, read or judged: why, and the kinds of the
    /// surfaces of the solids.
    Failed(String, BTreeMap<&'static str, usize>),
    /// The solids, each written and judged, and the number of sheets left out.
    Written(Vec<BodyStl>, usize),
}

/// The options of the files of the sweep.
fn options() -> StlOptions {
    StlOptions {
        accuracy: StlAccuracy {
            deviation: StlDeviation::Relative {
                fraction: STL_STANDARD_FRACTION,
            },
            angle: STL_STANDARD_ANGLE,
        },
        format: StlFormat::Binary,
        max_bytes: MAX_BYTES,
    }
}

/// The file of the solid `body` of `world` alone, named as the logs of the kernel name it.
///
/// # Errors
/// A text for the developer if the writer refuses it.
fn file_of(world: &World, body: BodyId) -> Result<pm_exchange::WrittenStl, String> {
    let name = world.body(body).name().to_text();
    write_stl(world, &[ExchangeBody { body, name: &name }], &options()).map_err(|e| format!("not written: {e:?}"))
}

/// The solid `body` of `world` written, into `out` if given, read back and judged, but for the comparison after a
/// rebuild.
///
/// # Errors
/// A text for the developer if writing, reading or a measurement fails.
fn judged(world: &World, body: BodyId, out: Option<&Path>) -> Result<(BodyStl, Vec<u8>), String> {
    let solid = world.body(body);
    let written = file_of(world, body)?;
    if let Some(path) = out {
        std::fs::write(path, &written.bytes).map_err(|e| format!("{}: {e}", path.display()))?;
    }
    let read = read_stl(&written.bytes).map_err(|e| format!("not read: {e:?}"))?;
    let [file] = read.as_slice() else {
        return Err(format!("{} solids in a binary file", read.len()));
    };
    let mesh = &file.mesh;
    let unit = single_precision_rounding(1.0);
    let wrong_normals = (0..mesh.triangles().len())
        .filter(|&t| {
            let normal = file.normals[t];
            let zero = compare_exact(
                normal.length(),
                0.0,
                "the writer writes the normal of a triangle too small to have a direction as exactly zero",
            );
            if zero == Ordering::Equal {
                return false;
            }
            let [a, b, c] = mesh.corners(t);
            let length = match compare_with_tolerance(normal.length(), 1.0, unit) {
                Comparison::Within => true,
                Comparison::Less | Comparison::Greater => false,
            };
            let side = compare_exact(
                normal.dot((b - a).cross(c - a)),
                0.0,
                "the sign of the normal of the file against the winding of its corners, positive by construction",
            );
            !(length && side == Ordering::Greater)
        })
        .count();
    let mut pieces: Vec<i64> = mesh.pieces().iter().map(TriangleMesh::euler_characteristic).collect();
    pieces.sort_unstable();
    let mut shells = Vec::new();
    for shell in solid.shells() {
        let genus = shell.genus().map_err(|e| format!("no genus of a shell: {e:?}"))?;
        shells.push(2 - 2 * i64::try_from(genus).expect("a genus far below the largest i64"));
    }
    shells.sort_unstable();
    let measured = solid
        .measure()
        .map_err(|e| format!("{}: not measured ({e:?})", solid.name().to_text()))?;
    let exact = measured.mass.expect("a solid has mass properties").volume;
    let size = solid.bounding_box(&Transform::IDENTITY).diagonal();
    let allowed = written.deviation * (measured.area + MASS_TARGET * size * size) + MASS_TARGET * size * size * size;
    let judged = BodyStl {
        name: solid.name().to_text(),
        surfaces: surface_kinds([solid]),
        triangles: written.triangles,
        deviation: (written.deviation, written.chord),
        unpaired: mesh.unpaired_sides().len(),
        pieces,
        shells,
        volume: (exact, mesh.volume()),
        allowed,
        wrong_normals,
        same_after_rebuild: false,
    };
    Ok((judged, written.bytes))
}

/// The solids of `part` judged one by one (see [`judged`]), then compared with their files after `part` is rebuilt.
///
/// # Errors
/// A text for the developer if a solid fails, with the kinds of its surfaces.
fn written(
    part: &mut Part,
    solids: &[BodyId],
    test: &str,
    out: Option<&Path>,
) -> Result<Vec<BodyStl>, (String, BTreeMap<&'static str, usize>)> {
    let mut results = Vec::with_capacity(solids.len());
    {
        let world = part.current().world();
        for (k, &body) in solids.iter().enumerate() {
            let file = out.map(|directory| directory.join(format!("{}-{}.stl", test.replace('/', "__"), k + 1)));
            let kinds = || surface_kinds([world.body(body)]);
            match catch_unwind(AssertUnwindSafe(|| judged(world, body, file.as_deref()))) {
                Ok(Ok(result)) => results.push(result),
                Ok(Err(reason)) => return Err((reason, kinds())),
                Err(panic) => return Err((format!("a bug: {}", panic_text(&*panic)), kinds())),
            }
        }
    }
    let names: Vec<_> = solids
        .iter()
        .map(|&b| part.current().world().body(b).name().clone())
        .collect();
    match catch_unwind(AssertUnwindSafe(|| part.rebuild())) {
        Ok(Ok(())) => {}
        Ok(Err(failure)) => return Err((format!("not rebuilt: {failure:?}"), BTreeMap::new())),
        Err(panic) => return Err((format!("not rebuilt: {}", panic_text(&*panic)), BTreeMap::new())),
    }
    let world = part.current().world();
    for ((judged, bytes), name) in results.iter_mut().zip(&names) {
        let again = part.current().bodies().iter().find(|&&b| world.body(b).name() == name);
        judged.same_after_rebuild = match again {
            Some(&body) => catch_unwind(AssertUnwindSafe(|| file_of(world, body)))
                .is_ok_and(|file| file.is_ok_and(|file| file.bytes == *bytes)),
            None => false,
        };
    }
    Ok(results.into_iter().map(|(judged, _)| judged).collect())
}

/// The export of the solids of `test` as STL (see the module). A bug of the kernel while writing is a failure of the
/// test, not of the run.
///
/// # Parameters
/// - `runner`: the runner that regenerates the part.
/// - `test`: the part test.
/// - `out`: a directory to keep the files in, named after the test and the place of the solid among the solids of the
///   part (`/` as `__`, e.g. `fillet__box-1.stl`), for a look at them in a slicer; none to keep them in memory only.
///
/// # Returns
/// What became of its solids.
///
/// # Cost
/// Two regenerations of the part (the second the rebuild), per solid two files and a measurement.
pub fn stl_export(runner: &TestRunner, test: &PartTest, out: Option<&Path>) -> TestStl {
    let mut part = match catch_unwind(AssertUnwindSafe(|| runner.regenerated(test))) {
        Ok(Ok(part)) if part.first_uncomputed().is_none() => part,
        Ok(Ok(_)) => return TestStl::NotBuilt,
        Ok(Err(reason)) => return TestStl::Failed(reason, BTreeMap::new()),
        Err(panic) => return TestStl::Failed(format!("not built: {}", panic_text(&*panic)), BTreeMap::new()),
    };
    let (solids, sheets): (Vec<BodyId>, Vec<BodyId>) = {
        let state = part.current();
        state
            .bodies()
            .iter()
            .partition(|&&b| state.world().body(b).kind() == BodyKind::Solid)
    };
    if solids.is_empty() {
        return TestStl::NoSolid(sheets.len());
    }
    match written(&mut part, &solids, &test.name, out) {
        Ok(bodies) => TestStl::Written(bodies, sheets.len()),
        Err((reason, kinds)) => TestStl::Failed(reason, kinds),
    }
}

/// The export of every part test under `runner`'s parts whose name `filters` match (all without filters), in the order
/// of their names, the files kept in `out` if given (see [`stl_export`]).
///
/// # Errors
/// A text for the developer if the tests cannot be read or a filter matches no test.
///
/// # Cost
/// One [`stl_export`] per test, [`TestRunner::jobs`] of them at a time.
pub fn stl_exports(
    runner: &TestRunner,
    filters: &[String],
    out: Option<&Path>,
) -> Result<Vec<(String, TestStl)>, String> {
    let tests = PartTest::discover(runner.parts()).map_err(|e| format!("the tests cannot be read: {e:?}"))?;
    let unmatched = unmatched_filters(filters, tests.iter().map(|t| t.name.as_str()));
    if !unmatched.is_empty() {
        return Err(format!("no test matches {unmatched:?}"));
    }
    let matching: Vec<&PartTest> = tests.iter().filter(|t| t.matches(filters)).collect();
    Ok(in_parallel(&matching, runner.jobs(), |test| {
        (test.name.clone(), stl_export(runner, test, out))
    }))
}

/// The text of a run: a summary (tests, solids written, solids that are closed, solids that agree, triangles, the
/// largest share of the allowed deviation a volume took), then every test that failed and every solid that does not
/// agree, with what is wrong and the kinds of its surfaces.
pub fn stl_export_report(results: &[(String, TestStl)]) -> String {
    let mut out = String::new();
    let (mut built, mut solids, mut closed, mut agreeing, mut sheets, mut triangles) = (0, 0, 0, 0, 0, 0u64);
    let mut largest_share: f64 = 0.0;
    let mut findings = String::new();
    for (test, result) in results {
        match result {
            TestStl::NotBuilt => {}
            TestStl::NoSolid(n) => {
                built += 1;
                sheets += n;
            }
            TestStl::Failed(reason, kinds) => {
                built += 1;
                writeln!(findings, "FAILED {test}: {reason}; surfaces {kinds:?}").expect("a string");
            }
            TestStl::Written(bodies, n) => {
                built += 1;
                sheets += n;
                for b in bodies {
                    solids += 1;
                    triangles += u64::from(b.triangles);
                    largest_share = larger_exact(
                        largest_share,
                        (b.volume.1 - b.volume.0).abs() / b.allowed,
                        "figures of a run, the largest of which it reports",
                    );
                    if b.unpaired == 0 {
                        closed += 1;
                    }
                    if b.agrees() {
                        agreeing += 1;
                        continue;
                    }
                    writeln!(
                        findings,
                        "DIFFERS {test} / {}: {} triangles, d {:.3e}, c {:.3e}; {} sides unpaired; pieces {:?} against \
                         shells {:?}; volume {} → {} (Δ {:.3e}, allowed {:.3e}); {} normals wrong; {}; surfaces {:?}",
                        b.name,
                        b.triangles,
                        b.deviation.0,
                        b.deviation.1,
                        b.unpaired,
                        b.pieces,
                        b.shells,
                        b.volume.0,
                        b.volume.1,
                        b.volume.1 - b.volume.0,
                        b.allowed,
                        b.wrong_normals,
                        if b.same_after_rebuild {
                            "the same after a rebuild"
                        } else {
                            "other bytes after a rebuild"
                        },
                        b.surfaces
                    )
                    .expect("a string");
                }
            }
        }
    }
    writeln!(
        out,
        "{} tests, {built} built; {solids} solids written, {closed} closed, {agreeing} agree; {sheets} sheets left \
         out; {triangles} triangles; the largest error of a volume {largest_share:.3} of what is allowed",
        results.len()
    )
    .expect("a string");
    out.push_str(&findings);
    out
}

/// True if every test that built was written as promised: no failure and every solid agrees.
pub fn stl_exports_agree(results: &[(String, TestStl)]) -> bool {
    results.iter().all(|(_, r)| match r {
        TestStl::NotBuilt | TestStl::NoSolid(_) => true,
        TestStl::Failed(..) => false,
        TestStl::Written(bodies, _) => bodies.iter().all(BodyStl::agrees),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A body of volume 10 whose triangles enclose `volume`, with `unpaired` sides unpaired.
    fn body(volume: f64, unpaired: usize) -> BodyStl {
        BodyStl {
            name: "Extrude 1 · Body()".to_string(),
            surfaces: BTreeMap::from([("Plane", 4), ("Cylinder", 1)]),
            triangles: 120,
            deviation: (0.01, 0.00999),
            unpaired,
            pieces: vec![0],
            shells: vec![0],
            volume: (10.0, volume),
            allowed: 0.1,
            wrong_normals: 0,
            same_after_rebuild: true,
        }
    }

    #[test]
    fn a_body_agrees_when_closed_with_its_topology_volume_normals_and_bytes() {
        assert!(body(10.05, 0).agrees());
        assert!(!body(10.2, 0).agrees(), "the volume");
        assert!(!body(10.0, 2).agrees(), "unpaired sides");
        let mut torn = body(10.0, 0);
        torn.pieces = vec![0, 2];
        assert!(!torn.agrees(), "a piece too many");
        let mut turned = body(10.0, 0);
        turned.wrong_normals = 1;
        assert!(!turned.agrees(), "a normal");
        let mut other = body(10.0, 0);
        other.same_after_rebuild = false;
        assert!(!other.agrees(), "other bytes after a rebuild");
    }

    #[test]
    fn the_report_counts_the_solids_and_lists_every_finding() {
        let results = vec![
            ("a".to_string(), TestStl::Written(vec![body(10.0, 0), body(10.0, 3)], 1)),
            (
                "b".to_string(),
                TestStl::Failed("not written: TooFine(0.1)".to_string(), BTreeMap::new()),
            ),
            ("c".to_string(), TestStl::NotBuilt),
            ("d".to_string(), TestStl::NoSolid(2)),
        ];
        let report = stl_export_report(&results);
        assert!(report.starts_with("4 tests, 3 built; 2 solids written, 1 closed, 1 agree; 3 sheets left out;"));
        assert!(report.contains("DIFFERS a / Extrude 1 · Body(): 120 triangles"));
        assert!(report.contains("3 sides unpaired"));
        assert!(report.contains("FAILED b: not written: TooFine(0.1)"));
        assert!(!stl_exports_agree(&results));
        assert!(stl_exports_agree(&results[2..]));
    }
}
