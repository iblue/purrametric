//! The tests of intersections: two faces intersected in isolation, the second kind of test of the suite besides the
//! part tests. The intersection of two surfaces is the core of the kernel and of every boolean and blend; a part test
//! measures it only together with everything else a feature does. A test here measures one call of
//! [`FaceAlgorithmsFaceRef::intersect`] between two sheets: deterministically by the counters, and by the time where
//! the run checks times in a release build, against the budget of the test (see [`crate::Budget`]).
//!
//! A test `ssi/torus-touching-a-plane` consists of two files below the directory of the parts:
//!
//! - `ssi/torus-touching-a-plane.ssi.toml`, written by hand:
//!
//!   ```text
//!   description = "Why the case matters, and why its result has the pieces and points it has."
//!   through = [[0.0, 0.0, 6.0]]           # points every piece through which is split there, optional
//!
//!   [a]                                   # the first face, a sheet of one face
//!   facing = "outward"                    # or "inward": the normal of the face against that of the surface
//!   polygon = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]]   # the outer loop in (u, v), counterclockwise
//!   holes = []                            # further loops in (u, v), clockwise, optional
//!   [a.surface]
//!   type = "torus"                        # plane, cylinder, cone, sphere, torus: a frame and the sizes
//!   origin = [0.0, 0.0, 0.0]
//!   axis = [0.0, 0.0, 1.0]                # the z axis of the frame
//!   x = [1.0, 0.0, 0.0]                   # the hint for its x axis, optional (the x axis of the world, or its y
//!   major = 5.0                           # axis where the frame's axis is parallel to it)
//!   minor = 1.0
//!
//!   [b]                                   # the second face, the same way
//!   # type = "nurbs": degree = [3, 3], u_knots, v_knots (complete, clamped), points (rows of constant u, each a
//!   #   list of points along v), weights (the same shape, optional: not rational)
//!   # type = "blend": range = [t0, t1] of the edge; radius = r, or [r0, r1] growing linearly along the arc length
//!   #   of the edge; [b.surface.left] and [b.surface.right] with side = "negative" or "positive" (where the centre
//!   #   lies against the normal of the support) and surface = an analytic surface; [b.surface.edge] with
//!   #   type = "line" (origin, direction) or type = "circle" (origin, axis, x, radius)
//!
//!   [expect]                              # hard expectations, optional
//!   pieces = 1
//!   points = 2
//!
//!   [budget]                              # the bounds of the counters and of the time of the intersection, optional
//!   surface_evaluations = 20000
//!   time_ms = 10.0
//!   ```
//!
//! - `ssi/torus-touching-a-plane.snap.json`: the approved result ([`IntersectionSnapshot`]), written only by
//!   approving: per piece its contact, range, ends, deviation and its points at [`PIECE_SAMPLES`] equal steps; per point
//!   its kind and position; or the error; the hash of the bits of the result and the counters.
//!
//! **What is measured.** The surfaces and the sheets are built before the measurement (a blend surface fits its
//! cross sections over the range of its edge when it is built); the counters and the time are those of the call of
//! the intersection alone, which includes what the intersection builds on demand: the fit of a blend surface beyond
//! that range, the tracing of the intersection curves and the classification of their pieces against both faces. The
//! points of the snapshot are evaluated afterwards. Every run builds the surfaces anew, so that no cache of an earlier
//! run (the chunks of a fit, the nodes of a traced curve) makes a later one cheaper.
//!
//! **Budgets.** The budgets of the tests of the repository are the measurements of their first version: a counter
//! rounded up to a round number at most 10 % above it, a time rounded up and at least [`crate::PERF_MIN_TIME`]. The
//! work on the performance of the intersection lowers them step by step, down to the 30 ms a whole round may take.
//!
//! **Why sheets.** The kernel never intersects unbounded surfaces: a boolean or a blend intersects faces, whose loops
//! bound the search in the parameter planes and in space ([`FaceAlgorithmsFaceRef::intersect`]). A test of the
//! unbounded surfaces would measure a search the kernel never makes, over regions far larger than any face. A sheet of
//! one face on the surface, bounded by a polygon in its parameter plane, is the smallest model the kernel itself
//! intersects ([`pm_operations::OperationsWorld::surface_sheet`]).
//!
//! Deviation: the test is the boundary of its intersection, as the part is of its features: it catches a bug of the
//! kernel ([`Bug::guard`]) and reports it as the outcome `bug` with its kind, since no feature holds the call.

use std::cmp::Ordering;
use std::fs;
use std::hash::Hasher;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use pm_errors::{Bug, BugPayload};
use pm_face_algorithms::FaceIntersection;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::{BranchEnds, Contact, IntersectionError, PointKind};
use pm_geometry::{
    BlendSection, BlendStart, BlendSupport, BlendSurface, Circle, Cone, Curve, CurveEval, Cylinder, Frame, KnotVector,
    Law, Line, NormalSide, NurbsSurface, Plane, Sample, Sphere, Surface, Torus,
};
use pm_naming::{Name, Token};
use pm_numerics::{BitHash, StableHasher, Vec2, Vec3, compare_exact, equal_exact, part_bounds};
use pm_operations::prelude::*;
use pm_protocol::testing::{
    FeatureTime, IntersectionOutcome, IntersectionSnapshot, IntersectionTestResult, PieceContact, PieceEnds,
    PieceSnapshot, PointKindSnapshot, PointSnapshot, TestFailure, TimeCheck,
};
use pm_topology::{FaceId, Facing, World};
use pm_trace::{Trace, TraceLevel, TraceRecord, monotonic_clock};
use serde::Deserialize;

use crate::budget::{Budget, RELEASE, median};
use crate::runner::{NANOS_PER_MILLI, TestRunner, compare_counters, counters, failure, verdict};
use crate::test::{DiscoveryError, collect, name_below, name_matches};

/// The extension of the file of a test of an intersection.
pub const INTERSECTION_EXTENSION: &str = ".ssi.toml";

/// The number of equal steps of the parameter at which the snapshot keeps the points of a piece, its ends included:
/// enough to see the shape of a piece in a diff (a quarter of a circle per step on a full one), few enough to read.
pub const PIECE_SAMPLES: usize = 8;

/// The name of the one entry of the counters and the times of a test of an intersection, in the place of the name of
/// a feature.
pub const INTERSECT: &str = "Intersect";

/// A test of the intersection of two faces.
///
/// Invariant: `name` is the path of the file below the directory of the parts, without extension, with `/` as
/// separator. Established by [`IntersectionTest::discover`].
#[derive(Debug)]
pub struct IntersectionTest {
    /// Unique and stable, e.g. `ssi/torus-touching-a-plane`; the key of the snapshot.
    pub name: String,
    /// What the test is about, for developers.
    pub description: String,
    /// The file the test was read from.
    pub path: PathBuf,
    /// The bounds of its counters and of the time of the intersection.
    pub budget: Budget,
    file: IntersectionFile,
}

impl IntersectionTest {
    /// Every test of an intersection below `parts`, sorted by name.
    ///
    /// # Errors
    /// The first file that cannot be read or is not valid.
    ///
    /// # Cost
    /// One pass over the directory tree and one read per file.
    pub fn discover(parts: &Path) -> Result<Vec<IntersectionTest>, DiscoveryError> {
        let mut files = Vec::new();
        collect(parts, INTERSECTION_EXTENSION, &mut files)?;
        let mut tests = Vec::with_capacity(files.len());
        for path in files {
            let text = fs::read_to_string(&path).map_err(|e| DiscoveryError::Io(path.clone(), e))?;
            tests.push(IntersectionTest::read(parts, path, &text)?);
        }
        tests.sort_by(|a, b| a.name.cmp(&b.name));
        Ok(tests)
    }

    /// The test of the file `path` below `parts` with the content `text`.
    ///
    /// # Errors
    /// [`DiscoveryError::Expectations`] if the text is not a valid file of a test of an intersection.
    fn read(parts: &Path, path: PathBuf, text: &str) -> Result<IntersectionTest, DiscoveryError> {
        let file: IntersectionFile =
            toml::from_str(text).map_err(|e| DiscoveryError::Expectations(path.clone(), e.to_string()))?;
        let budget = match &file.budget {
            Some(table) => {
                Budget::read(table, Some(INTERSECT)).map_err(|e| DiscoveryError::Expectations(path.clone(), e))?
            }
            None => Budget::default(),
        };
        Ok(IntersectionTest {
            name: name_below(parts, &path, INTERSECTION_EXTENSION),
            description: file.description.clone(),
            path,
            budget,
            file,
        })
    }

    /// True if `filters` is empty or one of them is the name of the test or a directory above it, as for
    /// [`crate::PartTest::matches`].
    pub fn matches(&self, filters: &[String]) -> bool {
        name_matches(&self.name, filters)
    }

    /// The path of the snapshot of this test below `parts`.
    pub fn snapshot_path(&self, parts: &Path) -> PathBuf {
        parts.join(format!("{}{}", self.name, crate::test::SNAPSHOT_EXTENSION))
    }

    /// The two sheets of the test in a new world, and their faces.
    ///
    /// # Errors
    /// A text for the developer if a surface cannot be built or a polygon cannot become a sheet.
    pub fn sheets(&self) -> Result<(World, [FaceId; 2]), String> {
        let mut world = World::new();
        let mut faces = Vec::with_capacity(2);
        for (i, face) in [&self.file.a, &self.file.b].into_iter().enumerate() {
            let label = ["a", "b"][i];
            let surface = face
                .surface
                .build()
                .map_err(|e| format!("the surface of {label}: {e}"))?;
            let mut loops = vec![face.polygon.iter().map(|&p| Vec2::from(p)).collect::<Vec<_>>()];
            loops.extend(face.holes.iter().map(|h| h.iter().map(|&p| Vec2::from(p)).collect()));
            let number = i as u32 + 1;
            let body = world
                .surface_sheet(
                    surface,
                    &loops,
                    face.facing.into(),
                    Name::numbered(None, Token::Region, number),
                    Name::numbered(None, Token::Body, number),
                )
                .map_err(|e| format!("the sheet of {label}: {e:?}"))?;
            faces.push(world.body(body).faces().next().expect("a sheet of one face").id());
        }
        Ok((world, [faces[0], faces[1]]))
    }

    /// The points every piece through which is split there.
    pub fn through(&self) -> Vec<Vec3> {
        self.file.through.iter().map(|&p| Vec3::from(p)).collect()
    }
}

/// One intersection of the faces of a test: its result, or the bug it aborted with; the recording of the trace; the
/// time of the call.
struct Intersected {
    result: Result<Result<FaceIntersection, IntersectionError>, BugPayload>,
    record: Option<TraceRecord>,
    nanos: u64,
}

impl TestRunner {
    /// Runs every test of an intersection that matches `filters`, in the order of their names.
    pub fn run_intersections(&self, tests: &[IntersectionTest], filters: &[String]) -> Vec<IntersectionTestResult> {
        tests
            .iter()
            .filter(|t| t.matches(filters))
            .map(|t| self.run_intersection(t))
            .collect()
    }

    /// Builds the sheets of the test and intersects their faces three times, with the trace at `Spans` (the counters
    /// of the result), at `Off` (the time) and at `Full`, each in a world built anew; checks that the three give the
    /// same result, checks the expectations and the budget, forms the snapshot and compares it with the approved one.
    ///
    /// # Cost
    /// Three builds of the sheets and three intersections (the one without a trace [`crate::PERF_RUNS`] times in a
    /// release build where the run checks times and the test has a time budget), the third with every event of the
    /// trace.
    pub fn run_intersection(&self, test: &IntersectionTest) -> IntersectionTestResult {
        let failed = |reason: String| IntersectionTestResult {
            test: test.name.clone(),
            description: test.description.clone(),
            verdict: pm_protocol::testing::Verdict::Failed,
            failures: vec![failure(reason)],
            changes: vec![],
            times: vec![],
            counter_budgets: vec![],
            snapshot: None,
        };
        let timed = || -> Result<Vec<Intersected>, String> {
            (0..test.budget.runs(self.timing()))
                .map(|_| intersect(test, TraceLevel::Off))
                .collect()
        };
        let (main, quiet, full) = match (
            intersect(test, TraceLevel::Spans),
            timed(),
            intersect(test, TraceLevel::Full),
        ) {
            (Ok(main), Ok(quiet), Ok(full)) => (main, quiet, full),
            (Err(reason), ..) | (_, Err(reason), _) | (.., Err(reason)) => return failed(reason),
        };
        let mut failures = Vec::new();
        let (outcome, hash) = (outcome(&main), hash(&main));
        if let IntersectionOutcome::Failed { error, near } = &outcome {
            failures.push(failure(format!("the intersection fails with {error} near {near:?}")));
        }
        if let Err(bug) = &main.result {
            failures.push(failure(format!("the intersection aborts with the bug {:?}", bug.kind)));
        }
        let others = quiet.iter().map(|q| ("Off", q)).chain([("Full", &full)]);
        for (level, other) in others {
            if hash != self::hash(other) || outcome != self::outcome(other) {
                failures.push(failure(format!("the trace at {level} changes the result")));
            }
        }
        failures.extend(test.file.expect.iter().flat_map(|e| e.violations(&outcome)));
        let snapshot = IntersectionSnapshot {
            test: test.name.clone(),
            outcome,
            hash,
            counters: main.record.iter().map(counters).collect(),
        };
        let measured = FeatureTime {
            feature: INTERSECT.to_string(),
            time: median(quiet.iter().map(|q| q.nanos as f64 / NANOS_PER_MILLI).collect()),
            budget: None,
            check: TimeCheck::Unbudgeted,
        };
        let (times, time_failures) = test.budget.check_times(&[measured], RELEASE, self.timing());
        let (counter_budgets, budget_failures) = test.budget.check_counters(&snapshot.counters);
        failures.extend(time_failures);
        failures.extend(budget_failures);
        let approved = match crate::runner::approved(&test.snapshot_path(self.parts())) {
            Ok(approved) => approved,
            Err(reason) => {
                failures.push(failure(reason));
                None
            }
        };
        let (changes, counter_failures) = compare(&snapshot, approved.as_ref());
        failures.extend(counter_failures);
        IntersectionTestResult {
            test: test.name.clone(),
            description: test.description.clone(),
            verdict: verdict(&failures, &changes),
            failures,
            changes,
            times,
            counter_budgets,
            snapshot: Some(snapshot),
        }
    }
}

/// Builds the sheets of `test` and intersects their faces once with the trace at `level`, inside the boundary of bugs.
///
/// # Errors
/// A text for the developer if the sheets cannot be built, or their building aborts.
fn intersect(test: &IntersectionTest, level: TraceLevel) -> Result<Intersected, String> {
    let (world, [a, b]) = Bug::guard(|| test.sheets())
        .map_err(|bug| format!("building the sheets aborts with the bug {:?}: {}", bug.kind, bug.detail))??;
    let through = test.through();
    let start = monotonic_clock();
    let (result, record) = Trace::record(level, INTERSECT.to_string(), monotonic_clock, || {
        Bug::guard(|| world.face(a).intersect(world.face(b), &through, &[]))
    });
    let nanos = monotonic_clock().saturating_sub(start);
    Ok(Intersected { result, record, nanos })
}

/// The result of an intersection as the snapshot keeps it.
fn outcome(x: &Intersected) -> IntersectionOutcome {
    match &x.result {
        Ok(Ok(found)) => IntersectionOutcome::Intersected {
            pieces: found
                .pieces
                .iter()
                .map(|p| PieceSnapshot {
                    contact: match p.contact {
                        Contact::Transversal => PieceContact::Transversal,
                        Contact::Tangential => PieceContact::Tangential,
                    },
                    t0: p.t0,
                    t1: p.t1,
                    ends: match p.ends {
                        BranchEnds::Closed => PieceEnds::Closed,
                        BranchEnds::Open(start, end) => PieceEnds::Open {
                            start: start as u32,
                            end: end as u32,
                        },
                    },
                    deviation: p.deviation,
                    samples: part_bounds(p.t0, p.t1, PIECE_SAMPLES)
                        .map(|t| p.curve.eval(t).into())
                        .collect(),
                })
                .collect(),
            points: found
                .points
                .iter()
                .map(|p| PointSnapshot {
                    kind: match p.kind {
                        PointKind::Touching => PointKindSnapshot::Touching,
                        PointKind::Junction => PointKindSnapshot::Junction,
                        PointKind::Boundary(limit) => PointKindSnapshot::Boundary {
                            limit: limit.map(|l| format!("{l:?}")),
                        },
                    },
                    position: p.position.into(),
                    hint: p.hint.map(|h| h as u32),
                })
                .collect(),
        },
        Ok(Err(e)) => IntersectionOutcome::Failed {
            error: match e {
                IntersectionError::NotConverged(_) => "NotConverged",
                IntersectionError::Coincident(_) => "Coincident",
                IntersectionError::Tangential(_) => "Tangential",
                IntersectionError::Unsupported(_) => "Unsupported",
            }
            .to_string(),
            near: e.near().into(),
        },
        Err(bug) => IntersectionOutcome::Bug {
            kind: format!("{:?}", bug.kind),
        },
    }
}

/// The hash of the bits of the result, as 16 hexadecimal digits: per piece its curves, range, ends, contact and
/// deviation, per point its position, parameters, kind and hint; of an error its variant and place; of a bug its kind.
///
/// Decision: the values of the geometric algorithms (the ends, the contact, the kind of a point) are fed as the numbers
/// of their variants here, from the one place that reads a result for a test, instead of giving them a [`BitHash`] of
/// their own, which nothing else needs.
fn hash(x: &Intersected) -> String {
    let mut h = StableHasher::new();
    match &x.result {
        Ok(Ok(found)) => {
            0u64.bit_hash(&mut h);
            (found.pieces.len() as u64).bit_hash(&mut h);
            for p in &found.pieces {
                p.curve.bit_hash(&mut h);
                p.pcurve_a.bit_hash(&mut h);
                p.pcurve_b.bit_hash(&mut h);
                p.t0.bit_hash(&mut h);
                p.t1.bit_hash(&mut h);
                let (kind, start, end) = match p.ends {
                    BranchEnds::Closed => (0u64, 0, 0),
                    BranchEnds::Open(start, end) => (1, start as u64, end as u64),
                };
                [kind, start, end, p.contact as u64]
                    .iter()
                    .for_each(|n| n.bit_hash(&mut h));
                p.deviation.bit_hash(&mut h);
            }
            (found.points.len() as u64).bit_hash(&mut h);
            for p in &found.points {
                p.position.bit_hash(&mut h);
                p.uv_a.bit_hash(&mut h);
                p.uv_b.bit_hash(&mut h);
                let (kind, limit) = match p.kind {
                    PointKind::Touching => (0u64, 0u64),
                    PointKind::Junction => (1, 0),
                    PointKind::Boundary(limit) => (2, limit.map_or(0, |l| l as u64 + 1)),
                };
                [kind, limit, p.hint.map_or(0, |i| i as u64 + 1)]
                    .iter()
                    .for_each(|n| n.bit_hash(&mut h));
            }
        }
        Ok(Err(e)) => {
            let variant: u64 = match e {
                IntersectionError::NotConverged(_) => 0,
                IntersectionError::Coincident(_) => 1,
                IntersectionError::Tangential(_) => 2,
                IntersectionError::Unsupported(_) => 3,
            };
            [1, variant].iter().for_each(|n: &u64| n.bit_hash(&mut h));
            e.near().bit_hash(&mut h);
        }
        Err(bug) => {
            2u64.bit_hash(&mut h);
            h.write(format!("{:?}", bug.kind).as_bytes());
        }
    }
    format!("{:016x}", h.finish())
}

/// What differs between the new snapshot and the approved one, and the counters that grew beyond their tolerance.
/// Without an approved snapshot the only change is `new`.
fn compare(new: &IntersectionSnapshot, approved: Option<&IntersectionSnapshot>) -> (Vec<String>, Vec<TestFailure>) {
    let Some(old) = approved else {
        return (vec!["new".to_string()], vec![]);
    };
    let mut changes = Vec::new();
    let summary = |o: &IntersectionOutcome| match o {
        IntersectionOutcome::Intersected { pieces, points } => {
            format!("{} pieces, {} points", pieces.len(), points.len())
        }
        IntersectionOutcome::Failed { error, .. } => format!("fails with {error}"),
        IntersectionOutcome::Bug { kind } => format!("aborts with the bug {kind}"),
    };
    let (was, is) = (summary(&old.outcome), summary(&new.outcome));
    if was != is {
        changes.push(format!("{was} → {is}"));
    }
    if let (
        IntersectionOutcome::Intersected { pieces: before, .. },
        IntersectionOutcome::Intersected { pieces: after, .. },
    ) = (&old.outcome, &new.outcome)
    {
        for (i, (b, a)) in before.iter().zip(after).enumerate() {
            let same = compare_exact(
                b.deviation,
                a.deviation,
                "deviations of two snapshots, written and read back exactly: every change is one to report",
            );
            if same != Ordering::Equal {
                changes.push(format!("piece {i}: deviation {} → {}", b.deviation, a.deviation));
            }
        }
    }
    if new.hash != old.hash {
        changes.push(format!("hash {} → {}", old.hash, new.hash));
    }
    let (counter_changes, failures) = compare_counters(&new.counters, &old.counters);
    changes.extend(counter_changes);
    (changes, failures)
}

/// The file of a test of an intersection as written; see the module.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct IntersectionFile {
    description: String,
    #[serde(default)]
    through: Vec<[f64; 3]>,
    a: FaceFile,
    b: FaceFile,
    expect: Option<ExpectFile>,
    budget: Option<toml::Table>,
}

/// One face as written: its surface, the polygon in its parameter plane with the holes, the facing.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct FaceFile {
    surface: SurfaceFile,
    facing: FacingFile,
    polygon: Vec<[f64; 2]>,
    #[serde(default)]
    holes: Vec<Vec<[f64; 2]>>,
}

/// The facing as written.
#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(rename_all = "lowercase")]
enum FacingFile {
    Outward,
    Inward,
}

impl From<FacingFile> for Facing {
    fn from(f: FacingFile) -> Facing {
        match f {
            FacingFile::Outward => Facing::Outward,
            FacingFile::Inward => Facing::Inward,
        }
    }
}

/// A surface as written; see the module.
#[derive(Debug, Deserialize)]
#[serde(tag = "type", rename_all = "lowercase", deny_unknown_fields)]
enum SurfaceFile {
    Plane {
        origin: [f64; 3],
        axis: [f64; 3],
        x: Option<[f64; 3]>,
    },
    Cylinder {
        origin: [f64; 3],
        axis: [f64; 3],
        x: Option<[f64; 3]>,
        radius: f64,
    },
    Cone {
        origin: [f64; 3],
        axis: [f64; 3],
        x: Option<[f64; 3]>,
        radius: f64,
        half_angle: f64,
    },
    Sphere {
        origin: [f64; 3],
        axis: [f64; 3],
        x: Option<[f64; 3]>,
        radius: f64,
    },
    Torus {
        origin: [f64; 3],
        axis: [f64; 3],
        x: Option<[f64; 3]>,
        major: f64,
        minor: f64,
    },
    Nurbs {
        degree: [usize; 2],
        u_knots: Vec<f64>,
        v_knots: Vec<f64>,
        points: Vec<Vec<[f64; 3]>>,
        #[serde(default)]
        weights: Vec<Vec<f64>>,
    },
    Blend {
        left: Box<SupportFile>,
        right: Box<SupportFile>,
        edge: EdgeFile,
        radius: RadiusFile,
        range: [f64; 2],
    },
}

/// A support of a blend as written: the side of its normal on which the centre lies, and its surface.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct SupportFile {
    side: SideFile,
    surface: SurfaceFile,
}

/// The side of the normal of a support as written.
#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(rename_all = "lowercase")]
enum SideFile {
    Positive,
    Negative,
}

/// The edge of a blend as written.
#[derive(Debug, Deserialize)]
#[serde(tag = "type", rename_all = "lowercase", deny_unknown_fields)]
enum EdgeFile {
    Line {
        origin: [f64; 3],
        direction: [f64; 3],
    },
    Circle {
        origin: [f64; 3],
        axis: [f64; 3],
        x: Option<[f64; 3]>,
        radius: f64,
    },
}

/// The radius of a blend as written: constant, or growing linearly from the first value at the start of the edge to
/// the second at its end, along the arc length.
#[derive(Debug, Deserialize)]
#[serde(untagged)]
enum RadiusFile {
    Constant(f64),
    Linear([f64; 2]),
}

/// The hard expectations as written.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct ExpectFile {
    pieces: Option<usize>,
    points: Option<usize>,
}

impl ExpectFile {
    /// The failures of the expectations against `outcome`: a count that differs, or no result at all.
    fn violations(&self, outcome: &IntersectionOutcome) -> Vec<TestFailure> {
        let IntersectionOutcome::Intersected { pieces, points } = outcome else {
            return vec![failure("there is no intersection to count".to_string())];
        };
        [
            ("pieces", self.pieces, pieces.len()),
            ("points", self.points, points.len()),
        ]
        .into_iter()
        .filter_map(|(what, expected, got)| {
            expected
                .filter(|&n| n != got)
                .map(|n| failure(format!("{got} {what} instead of {n}")))
        })
        .collect()
    }
}

/// The frame at `origin` with the axis `axis` and the hint `x` for its x axis; without a hint the x axis of the world,
/// or its y axis where `axis` is parallel to it.
///
/// # Errors
/// A text for the developer if the axis is zero or parallel to the hint.
fn frame(origin: [f64; 3], axis: [f64; 3], x: Option<[f64; 3]>) -> Result<Frame, String> {
    let (origin, z) = (Vec3::from(origin), Vec3::from(axis));
    if equal_exact(&z, &Vec3::ZERO, "an axis as a test file gives it, checked as given") {
        return Err("an axis is not zero".to_string());
    }
    match x {
        Some(x) => {
            Frame::new(origin, z, Vec3::from(x)).ok_or_else(|| format!("the hint {x:?} is parallel to {axis:?}"))
        }
        None => Frame::new(origin, z, Vec3::X)
            .or_else(|| Frame::new(origin, z, Vec3::Y))
            .ok_or_else(|| format!("no frame about {axis:?}")),
    }
}

impl SurfaceFile {
    /// The surface; a blend surface is the procedural one, fitted over the range of its edge.
    ///
    /// Decision: a blend is always built as [`BlendSurface`], also where [`Surface::blend`] would fold it to a cylinder
    /// or a torus: the analytic surfaces have tests of their own type, and the procedural surface is the one whose
    /// intersections the blends of the kernel spend their time in.
    ///
    /// # Errors
    /// A text for the developer if the data do not make a surface: an axis parallel to its hint, knots or points of a
    /// NURBS that do not fit, a blend without a cross section, a support of a blend that is not analytic.
    fn build(&self) -> Result<Surface, String> {
        Ok(match *self {
            SurfaceFile::Plane { origin, axis, x } => Surface::Plane(Plane::new(frame(origin, axis, x)?)),
            SurfaceFile::Cylinder {
                origin,
                axis,
                x,
                radius,
            } => Surface::Cylinder(Cylinder::new(frame(origin, axis, x)?, radius)),
            SurfaceFile::Cone {
                origin,
                axis,
                x,
                radius,
                half_angle,
            } => Surface::Cone(Cone::new(frame(origin, axis, x)?, radius, half_angle)),
            SurfaceFile::Sphere {
                origin,
                axis,
                x,
                radius,
            } => Surface::Sphere(Sphere::new(frame(origin, axis, x)?, radius)),
            SurfaceFile::Torus {
                origin,
                axis,
                x,
                major,
                minor,
            } => Surface::Torus(Torus::new(frame(origin, axis, x)?, major, minor)),
            SurfaceFile::Nurbs {
                degree,
                ref u_knots,
                ref v_knots,
                ref points,
                ref weights,
            } => {
                let knots = |d: usize, k: &[f64]| {
                    KnotVector::new(d, k.to_vec(), false).map_err(|e| format!("the knots {k:?}: {e:?}"))
                };
                let nurbs = NurbsSurface::new(
                    Arc::new(knots(degree[0], u_knots)?),
                    Arc::new(knots(degree[1], v_knots)?),
                    points.iter().flatten().map(|&p| Vec3::from(p)).collect(),
                    weights.iter().flatten().copied().collect(),
                )
                .map_err(|e| format!("the NURBS: {e:?}"))?;
                Surface::Nurbs(Arc::new(nurbs))
            }
            SurfaceFile::Blend {
                ref left,
                ref right,
                ref edge,
                ref radius,
                range,
            } => {
                let edge = edge.build()?;
                let start = edge.eval(range[0]);
                let mut supports = Vec::with_capacity(2);
                let mut seeds = [Vec2::ZERO; 2];
                for (i, support) in [left, right].into_iter().enumerate() {
                    let surface = support.surface.build()?;
                    seeds[i] = surface
                        .uv_of(start, Vec2::ZERO)
                        .ok_or("a support of a blend is an analytic surface")?;
                    let side = match support.side {
                        SideFile::Positive => NormalSide::Positive,
                        SideFile::Negative => NormalSide::Negative,
                    };
                    supports.push(BlendSupport::Surface(surface, side));
                }
                let law = match *radius {
                    RadiusFile::Constant(r) => Law::Constant(r),
                    RadiusFile::Linear([r0, r1]) => {
                        Law::linear(vec![Sample { at: 0.0, value: r0 }, Sample { at: 1.0, value: r1 }])
                    }
                };
                let right = supports.pop().expect("two supports");
                let left = supports.pop().expect("two supports");
                let blend = BlendSurface::new(
                    left,
                    right,
                    Arc::new(BlendSection::Circular(law)),
                    edge,
                    range[0],
                    range[1],
                    BlendStart::Edge(seeds),
                )
                .map_err(|e| format!("the blend: {e:?}"))?;
                Surface::Blend(Arc::new(blend))
            }
        })
    }
}

impl EdgeFile {
    /// The curve.
    ///
    /// # Errors
    /// A text for the developer if a direction or an axis is zero or parallel to its hint.
    fn build(&self) -> Result<Curve, String> {
        Ok(match *self {
            EdgeFile::Line { origin, direction } => {
                let d = Vec3::from(direction)
                    .normalized()
                    .ok_or("the direction of a line is not zero")?;
                Curve::Line(Line::new(Vec3::from(origin), d))
            }
            EdgeFile::Circle {
                origin,
                axis,
                x,
                radius,
            } => Curve::Circle(Circle::new(frame(origin, axis, x)?, radius)),
        })
    }
}

#[cfg(test)]
mod tests {
    use pm_errors::BugKind;
    use pm_protocol::testing::{FeatureCounters, PartTestReport, Verdict};

    use super::*;
    use crate::budget::Timing;

    /// A fresh directory below the temporary directory of the system for one test, with a directory `ssi` in it.
    fn directory(test: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("pm-testing-ssi-{test}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(dir.join("ssi")).expect("a temporary directory");
        dir
    }

    /// A square from −`size` to `size` on the plane through `origin` with the normal `axis`, as a face of a file.
    fn square(origin: &str, axis: &str, size: f64) -> String {
        format!(
            "facing = \"outward\"\npolygon = [[{n:?}, {n:?}], [{size:?}, {n:?}], [{size:?}, {size:?}], [{n:?}, {size:?}]]\n\
             surface = {{ type = \"plane\", origin = {origin}, axis = {axis} }}\n",
            n = -size
        )
    }

    /// The file of two squares of `size` about the origin, the first in z = 0, the second in x = 0, with `extra` at its
    /// end: they cross in the line x = z = 0 from y = −size to size.
    fn crossing(size: f64, extra: &str) -> String {
        format!(
            "description = \"two squares that cross\"\n[a]\n{}[b]\n{}{extra}",
            square("[0.0, 0.0, 0.0]", "[0.0, 0.0, 1.0]", size),
            square("[0.0, 0.0, 0.0]", "[1.0, 0.0, 0.0]", size)
        )
    }

    /// The tests below `dir`, with the file `text` as `ssi/<name>.ssi.toml`.
    fn written(dir: &Path, name: &str, text: &str) -> Vec<IntersectionTest> {
        fs::write(dir.join(format!("ssi/{name}{INTERSECTION_EXTENSION}")), text).expect("writes");
        IntersectionTest::discover(dir).expect("reads")
    }

    #[test]
    fn tests_of_intersections_are_found_by_their_extension_and_named_by_their_path() {
        let dir = directory("discover");
        fs::write(dir.join("ssi/b.ssi.toml"), crossing(1.0, "")).expect("writes");
        fs::write(dir.join("ssi/a.ssi.toml"), crossing(2.0, "")).expect("writes");
        fs::write(dir.join("ssi/c.test.toml"), "description = \"a part test\"\n").expect("writes");
        let tests = IntersectionTest::discover(&dir).expect("reads");
        let names: Vec<&str> = tests.iter().map(|t| t.name.as_str()).collect();
        assert_eq!(names, ["ssi/a", "ssi/b"]);
        assert_eq!(tests[0].description, "two squares that cross");
        assert_eq!(tests[0].snapshot_path(&dir), dir.join("ssi/a.snap.json"));
        assert!(tests[0].matches(&[]) && tests[0].matches(&["ssi".to_string()]));
        assert!(!tests[0].matches(&["ssi/b".to_string()]));
        fs::write(dir.join("ssi/a.ssi.toml"), crossing(2.0, "unknown = 1\n")).expect("writes");
        assert!(matches!(
            IntersectionTest::discover(&dir),
            Err(DiscoveryError::Expectations(..))
        ));
        fs::remove_dir_all(&dir).expect("removes");
    }

    #[test]
    fn two_crossing_squares_meet_in_one_piece_that_its_snapshot_keeps() {
        let dir = directory("crossing");
        let tests = written(&dir, "cross", &crossing(1.0, "[expect]\npieces = 1\npoints = 2\n"));
        let runner = TestRunner::new(dir.clone(), Timing::Reported);
        let result = runner.run_intersection(&tests[0]);
        assert_eq!(result.verdict, Verdict::Changed, "{:?}", result.failures);
        assert_eq!(result.changes, ["new"]);
        assert_eq!(result.times.len(), 1);
        assert_eq!(result.times[0].feature, INTERSECT);
        let snapshot = result.snapshot.clone().expect("a snapshot");
        let IntersectionOutcome::Intersected { pieces, points } = &snapshot.outcome else {
            panic!("an intersection: {:?}", snapshot.outcome);
        };
        assert_eq!((pieces.len(), points.len()), (1, 2));
        assert_eq!(pieces[0].samples.len(), PIECE_SAMPLES + 1);
        for p in &pieces[0].samples {
            assert!(
                p[0].abs() < 1e-12 && p[2].abs() < 1e-12 && p[1].abs() <= 1.0 + 1e-12,
                "{p:?}"
            );
        }
        assert_eq!(snapshot.counters.len(), 1);
        assert_eq!(snapshot.counters[0].feature, INTERSECT);
        let counted = |name: &str| snapshot.counters[0].counters.get(name).copied();
        assert_eq!(counted("FaceIntersections"), Some(1), "one intersection of faces");
        assert_eq!(counted("SurfaceIntersections"), Some(1), "of their surfaces, once");
        let report = PartTestReport {
            tests: Vec::new(),
            intersections: vec![result],
        };
        assert_eq!(runner.approve(&report, false).expect("writes"), 1);
        let again = runner.run_intersection(&tests[0]);
        assert_eq!(again.verdict, Verdict::Unchanged, "{:?}", again.changes);
        fs::remove_dir_all(&dir).expect("removes");
    }

    #[test]
    fn a_budget_bounds_the_counters_and_the_one_time_of_the_intersection() {
        let dir = directory("budget");
        let tests = written(
            &dir,
            "cross",
            &crossing(1.0, "[budget]\nface_intersections = 0\ntime_ms = 1000.0\n"),
        );
        assert_eq!(tests[0].budget.times, vec![(INTERSECT.to_string(), 1000.0)]);
        let result = TestRunner::new(dir.clone(), Timing::Reported).run_intersection(&tests[0]);
        assert_eq!(result.verdict, Verdict::Failed);
        assert_eq!(
            result.failures[0].reason,
            "FaceIntersections: 1, more than its budget of 0"
        );
        assert_eq!(result.counter_budgets[0].count, 1);
        assert_eq!(result.times[0].budget, Some(1000.0));
        let refused = crossing(1.0, "[budget]\n[budget.time_ms]\nIntersect = 1.0\n");
        fs::write(dir.join("ssi/cross.ssi.toml"), refused).expect("writes");
        assert!(matches!(
            IntersectionTest::discover(&dir),
            Err(DiscoveryError::Expectations(..))
        ));
        fs::remove_dir_all(&dir).expect("removes");
    }

    #[test]
    fn a_count_other_than_expected_fails() {
        let dir = directory("expect");
        let tests = written(&dir, "cross", &crossing(1.0, "[expect]\npieces = 2\n"));
        let result = TestRunner::new(dir.clone(), Timing::Reported).run_intersection(&tests[0]);
        assert_eq!(result.verdict, Verdict::Failed);
        assert_eq!(result.failures[0].reason, "1 pieces instead of 2");
        fs::remove_dir_all(&dir).expect("removes");
    }

    #[test]
    fn a_surface_that_cannot_be_built_fails_the_test_without_a_snapshot() {
        let dir = directory("broken");
        let text = crossing(1.0, "").replacen(
            "axis = [0.0, 0.0, 1.0]",
            "axis = [0.0, 0.0, 1.0], x = [0.0, 0.0, 2.0]",
            1,
        );
        let tests = written(&dir, "broken", &text);
        let result = TestRunner::new(dir.clone(), Timing::Reported).run_intersection(&tests[0]);
        assert_eq!(result.verdict, Verdict::Failed);
        assert!(result.snapshot.is_none());
        assert!(
            result.failures[0].reason.starts_with("the surface of a:"),
            "{:?}",
            result.failures
        );
        fs::remove_dir_all(&dir).expect("removes");
    }

    #[test]
    fn a_bug_and_an_error_are_outcomes_with_their_kind() {
        let bug = Intersected {
            result: Err(BugPayload {
                kind: BugKind::Inconsistent,
                module: None,
                objects: Vec::new(),
                detail: String::new(),
            }),
            record: None,
            nanos: 0,
        };
        assert_eq!(
            outcome(&bug),
            IntersectionOutcome::Bug {
                kind: "Inconsistent".to_string()
            }
        );
        let error = Intersected {
            result: Ok(Err(IntersectionError::Tangential(Vec3::new(1.0, 2.0, 3.0)))),
            record: None,
            nanos: 0,
        };
        assert_eq!(
            outcome(&error),
            IntersectionOutcome::Failed {
                error: "Tangential".to_string(),
                near: [1.0, 2.0, 3.0]
            }
        );
        assert_ne!(hash(&bug), hash(&error));
    }

    #[test]
    fn the_comparison_names_the_counts_the_hash_and_the_counters_that_grew() {
        let counters = |n: u64| {
            vec![FeatureCounters {
                feature: INTERSECT.to_string(),
                counters: [("SurfaceEvaluations".to_string(), n)].into(),
            }]
        };
        let old = IntersectionSnapshot {
            test: "ssi/x".to_string(),
            outcome: IntersectionOutcome::Intersected {
                pieces: Vec::new(),
                points: Vec::new(),
            },
            hash: "0".repeat(16),
            counters: counters(100),
        };
        assert_eq!(compare(&old, None), (vec!["new".to_string()], vec![]));
        assert_eq!(compare(&old, Some(&old)), (vec![], vec![]));
        let new = IntersectionSnapshot {
            outcome: IntersectionOutcome::Bug {
                kind: "Inconsistent".to_string(),
            },
            hash: "1".repeat(16),
            counters: counters(120),
            ..old.clone()
        };
        let (changes, failures) = compare(&new, Some(&old));
        assert_eq!(changes[0], "0 pieces, 0 points → aborts with the bug Inconsistent");
        assert!(changes[1].starts_with("hash "));
        assert_eq!(failures.len(), 1);
        assert!(failures[0].counter);
    }
}
