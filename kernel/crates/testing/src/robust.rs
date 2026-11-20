//! The robust run of the intersection of two faces: random pairs drawn from a seed, each intersected and checked
//! against what holds for every pair, outside the gate (`pm-testing robust`). Where the tests of intersections check
//! chosen cases against their approved results, the robust run checks thousands of cases nobody chose against the
//! properties of every result, and reports what it finds; it decides nothing and changes no result of the kernel.
//!
//! **Pairs.** A pair is two faces, each a rectangle in the parameter plane of a surface of one of seven families
//! (plane, cylinder, cone, sphere, torus, bicubic NURBS with random control points, the band of a blend), in a random
//! rigid placement, written in the format of the tests of intersections ([`crate::IntersectionTest`]); see
//! [`pairs`]. The pair `k` of the seed `s` depends on `s` and `k` alone: a run on any number of threads, or the pair
//! alone (`--pair k`), gives the same pair, and `--toml` writes its file, a test of the repository as it stands.
//!
//! **Checks per pair**, through the public interface of the kernel only:
//!
//! - **R1:** the intersection of the faces neither aborts with a bug nor fails with `NotConverged` where the
//!   intersection of their surfaces over the region of the faces leaves no undecided region; the surfaces never fail
//!   with `NotConverged` (what they do not decide is a region with its reason). The report gives the share of pairs
//!   with a region per reason and per family, and the outcomes of the faces and of the surfaces per kind of error.
//!   **S13** (symmetry), the reflection and **S14** (divisibility) as the tests of intersections check them, within
//!   the tolerance.
//! - **R2:** where one surface has a signed distance, its signs over a grid on the other face (`--grid`, 512 points
//!   per direction by default) against the result, both ways ([`crate::intersection::SignGrid`]).
//! - **R3:** the pair under `--placements` (8) random rigid motions: the same pieces and points by kind, and their
//!   ends moved back within the tolerance of the intersection.
//! - **R4:** the points of the pair (control points, origins) one unit in the last place up and down and by half the
//!   tolerance out and back: the changes of the pieces and points are reported, not judged; the orders of the
//!   results along which a change is a neighbour (a touch, a loop, nothing) come with the results that tell them
//!   apart.
//! - **R5:** the first `--corner` pairs (1 000) moved to (4·10⁵, 4·10⁵, 4·10⁵): the same pieces and points by kind.
//! - **R6:** the time of the intersection of the faces per pair against three times the target of one call of its
//!   class ([`Class::target`]), and the time of the whole run.
//!
//! Not yet: the bound of the deviation of each piece (N2) and the reckoning of the crossings of the rims against the
//! branches, which come with the proof of the deviation ([`PENDING`]); the comparison with a second kernel, which
//! comes once the band decides every touch.
//!
//! **Findings.** A pair that aborts with a bug, an error where a region belongs, and every violation of S13, the
//! reflection, S14, R2, R3 and R5 is a finding with its pair; the run goes on. The report lists every finding and every
//! change of R4, sorted by pair, so that it does not depend on the order in which the threads finished.
//!
//! **Determinism.** Each pair is computed on one thread from its own data, and the kernel computes the same values
//! however many threads run beside it; only the times depend on the load.
//!
//! # Cost
//! Per pair about twenty intersections (R1, the symmetry, the reflection, three of the divisibility, the motions, the
//! disturbances, the corner) and the grid of R2: `--grid`² evaluations and signed distances.

pub mod pairs;
mod report;

use std::sync::Mutex;
use std::sync::atomic::{AtomicUsize, Ordering as AtomicOrdering};
use std::thread;
use std::time::Instant;

use pm_errors::Bug;
use pm_face_algorithms::FaceIntersection;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::{
    BranchEnds, Contact, Hints, IntersectionError, PointKind, SurfaceIntersection, UncertainReason,
};
use pm_numerics::{Transform, Vec3};
use pm_trace::TraceLevel;
use serde::{Deserialize, Serialize};

pub use pairs::{Class, Disturbance, Family};
pub use report::text;

use crate::IntersectionTest;
use crate::intersection::{
    Intersected, Places, SignGrid, Topology, ask_in, built, divisibility, outcome, reflection, summary, surfaces,
    symmetry,
};
use pairs::{CORNER, Pair};

/// The seed of a run that names none.
pub const DEFAULT_SEED: u64 = 1;

/// The pairs of a run that names no number: 10 000, as many as the robust run of the plan takes.
pub const DEFAULT_PAIRS: usize = 10_000;

/// The points per direction of the grid of R2 by default: 512, a cell of a face 10 mm across 0.02 mm.
pub const DEFAULT_GRID: usize = 512;

/// The rigid motions of R3 per pair by default.
pub const DEFAULT_PLACEMENTS: usize = 8;

/// The pairs that R5 moves to the corner of the model space by default: the first 1 000.
pub const DEFAULT_CORNER: usize = 1_000;

/// The factor over the target of its class above which the time of a pair is reported (R6).
pub const TIME_FACTOR: u64 = 3;

/// The target of the time of a whole run of the default size, in seconds: 30 minutes on 16 threads.
pub const RUN_TARGET_SECONDS: f64 = 1800.0;

/// The checks of the plan that the run does not make yet, with the work they wait for.
pub const PENDING: [(&str, &str); 2] = [
    (
        "N2: the deviation of every piece within its bound",
        "the proof of the deviation",
    ),
    (
        "the reckoning of the crossings of the rims against the branches",
        "the proof of the deviation",
    ),
];

/// The stack of a thread of the run: 16 MiB, twice the stack of the main thread of the platforms, on which the
/// kernel runs everywhere else.
const WORKER_STACK: usize = 16 << 20;

/// After how many pairs the run tells its progress on standard error.
const PROGRESS_EVERY: usize = 100;

/// What a run is asked to do.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RobustOptions {
    /// The seed of the pairs.
    pub seed: u64,
    /// The number of pairs, from 0.
    pub pairs: usize,
    /// Only this pair, instead of `pairs`.
    pub only: Option<usize>,
    /// The threads that intersect pairs at the same time.
    pub threads: usize,
    /// The points per direction of the grid of R2.
    pub grid: usize,
    /// The rigid motions of R3 per pair.
    pub placements: usize,
    /// The pairs from 0 that R5 moves to the corner of the model space.
    pub corner: usize,
}

impl Default for RobustOptions {
    fn default() -> RobustOptions {
        RobustOptions {
            seed: DEFAULT_SEED,
            pairs: DEFAULT_PAIRS,
            only: None,
            threads: thread::available_parallelism().map_or(1, |n| n.get()),
            grid: DEFAULT_GRID,
            placements: DEFAULT_PLACEMENTS,
            corner: DEFAULT_CORNER,
        }
    }
}

impl RobustOptions {
    /// The indices of the pairs of the run.
    fn indices(&self) -> Vec<usize> {
        match self.only {
            Some(k) => vec![k],
            None => (0..self.pairs).collect(),
        }
    }
}

/// The check a finding violates.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum Check {
    /// The sheets of the pair cannot be built: a fault of the generator or of a constructor of the kernel.
    Sheets,
    /// The kernel aborts with a bug.
    Bug,
    /// An error where an undecided region belongs (R1).
    Error,
    /// The symmetry (S13).
    Symmetry,
    /// The reflection: the mirror images of the faces give the mirror image of the result.
    Reflection,
    /// The divisibility (S14).
    Divisibility,
    /// The reference by sampling (R2).
    Sampling,
    /// A rigid motion (R3).
    Motion,
    /// The corner of the model space (R5).
    Corner,
    /// A check itself aborts.
    Aborted,
}

/// A violation of a check by one pair.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Finding {
    /// The check.
    pub check: Check,
    /// What was found, for the developer.
    pub detail: String,
}

/// A change of the pieces and points of a pair under a disturbance (R4).
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Change {
    /// The disturbance.
    pub disturbance: Disturbance,
    /// The result of the pair ([`shape`]).
    pub from: String,
    /// The result of the disturbed pair.
    pub to: String,
}

/// What an intersection of a pair gives (R1): of its faces, or of their surfaces over the region of the faces.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Outcome {
    /// Nothing was intersected: the sheets cannot be built, or the faces have no common region.
    NotAsked,
    /// A result, with the reasons of its undecided regions (each once, in the order of the reasons): of the faces
    /// those dropped beside them.
    Intersected(Vec<String>),
    /// An error of this kind.
    Failed(String),
    /// A bug of this kind.
    Bug(String),
}

impl Outcome {
    /// The outcome of the result `x` with the undecided regions `regions` of its value.
    fn of<T>(
        x: &Result<Result<T, IntersectionError>, pm_errors::BugPayload>,
        regions: impl Fn(&T) -> Vec<UncertainReason>,
    ) -> Outcome {
        match x {
            Ok(Ok(found)) => {
                let mut reasons = regions(found);
                reasons.sort();
                reasons.dedup();
                Outcome::Intersected(reasons.iter().map(|r| format!("{r:?}")).collect())
            }
            Ok(Err(e)) => Outcome::Failed(error_kind(e).to_string()),
            Err(bug) => Outcome::Bug(format!("{:?}", bug.kind)),
        }
    }
}

/// What one pair gave.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct PairResult {
    /// Its index under the seed of the run.
    pub index: usize,
    /// The families of its faces.
    pub families: [Family; 2],
    /// Its class by the target of its time.
    pub class: Class,
    /// The time of the intersection of its faces, in nanoseconds.
    pub nanos: u64,
    /// The result of the intersection of its faces in words ([`shape`]).
    pub outcome: String,
    /// The intersection of its faces.
    pub faces: Outcome,
    /// The intersection of its surfaces over the region of the faces.
    pub surfaces: Outcome,
    /// Which checks ran: S13, the reflection, S14, R2, the motions of R3, the disturbances of R4, R5.
    pub checked: Checked,
    /// Its findings.
    pub findings: Vec<Finding>,
    /// Its changes under the disturbances of R4.
    pub changes: Vec<Change>,
}

/// Which checks ran on a pair.
#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize)]
pub struct Checked {
    /// The symmetry (S13), on a result of the faces.
    pub symmetry: bool,
    /// The reflection, on an outcome of the faces that is no bug. Absent in the reports written before the check, on
    /// which it did not run.
    #[serde(default)]
    pub reflection: bool,
    /// The divisibility (S14), on a result of the surfaces.
    pub divisibility: bool,
    /// The sampling (R2), on a result of the faces with a signed distance on a side.
    pub sampling: bool,
    /// The rigid motions (R3).
    pub motions: usize,
    /// The disturbances (R4).
    pub disturbances: usize,
    /// The corner (R5).
    pub corner: bool,
}

impl PairResult {
    /// The result of `pair` before anything was intersected.
    fn new(pair: &Pair) -> PairResult {
        PairResult {
            index: pair.index,
            families: pair.families,
            class: Class::of(pair.families),
            nanos: 0,
            outcome: String::new(),
            faces: Outcome::NotAsked,
            surfaces: Outcome::NotAsked,
            checked: Checked::default(),
            findings: Vec::new(),
            changes: Vec::new(),
        }
    }

    /// Adds the finding `detail` of `check`.
    fn found(&mut self, check: Check, detail: String) {
        self.findings.push(Finding { check, detail });
    }
}

/// A run: what it was asked, how long it took, and per pair what it gave, sorted by index.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RobustReport {
    /// What the run was asked.
    pub options: RobustOptions,
    /// The time of the whole run on the wall, in seconds.
    pub seconds: f64,
    /// Per pair what it gave, by index.
    pub pairs: Vec<PairResult>,
}

/// Runs the pairs of `options` on its threads and reports them, sorted by index.
///
/// # Cost
/// Per pair the intersections and the grid of the module, divided over the threads; one [`PairResult`] per pair.
pub fn run(options: &RobustOptions) -> RobustReport {
    let start = Instant::now();
    let indices = options.indices();
    let next = AtomicUsize::new(0);
    let done = AtomicUsize::new(0);
    let results = Mutex::new(Vec::with_capacity(indices.len()));
    thread::scope(|scope| {
        for _ in 0..options.threads.max(1) {
            thread::Builder::new()
                .stack_size(WORKER_STACK)
                .spawn_scoped(scope, || {
                    while let Some(&index) = indices.get(next.fetch_add(1, AtomicOrdering::Relaxed)) {
                        let result = examined(options, index);
                        results
                            .lock()
                            .expect("no thread panics holding the results")
                            .push(result);
                        let finished = done.fetch_add(1, AtomicOrdering::Relaxed) + 1;
                        if finished.is_multiple_of(PROGRESS_EVERY) {
                            eprintln!("{finished} of {} pairs", indices.len());
                        }
                    }
                })
                .expect("a thread of the run starts");
        }
    });
    let mut pairs = results.into_inner().expect("no thread panics holding the results");
    pairs.sort_by_key(|p| p.index);
    RobustReport {
        options: options.clone(),
        seconds: start.elapsed().as_secs_f64(),
        pairs,
    }
}

/// The pair `index` of the run of `options`, examined inside the boundary of bugs: an abort of a check itself is a
/// finding of the pair.
pub fn examined(options: &RobustOptions, index: usize) -> PairResult {
    Bug::guard(|| examine(options, index)).unwrap_or_else(|bug| {
        let mut result = PairResult::new(&Pair::new(options.seed, index));
        result.found(
            Check::Aborted,
            format!(
                "a check aborts with the bug {:?}: {}",
                bug.kind,
                first_line(&bug.detail)
            ),
        );
        result
    })
}

/// The test of the pair `index` of the seed `seed`, made in memory: its file is the one `--toml` writes.
pub fn pair_test(seed: u64, index: usize) -> IntersectionTest {
    test_of(seed, index, Pair::new(seed, index).file)
}

/// The test of the pair `index` of the seed `seed` under the rigid motion `motion` of its check R3 (counted from 0 as
/// the findings of the check name it), made in memory: its file is the one `--toml --motion` writes, so that a
/// finding of the check is a test of its own.
///
/// # Cost
/// The motions of the pair up to `motion` and one copy of its file.
pub fn moved_pair_test(seed: u64, index: usize, motion: usize) -> IntersectionTest {
    let mut last = Pair::motions(seed, index, motion + 1)
        .pop()
        .expect("the motions up to one of a pair are at least one");
    test_of(seed, index, Pair::new(seed, index).mapped(&mut last))
}

/// The test of `file`, a variant of the pair `index` of the seed `seed`.
fn test_of(seed: u64, index: usize, file: crate::intersection::IntersectionFile) -> IntersectionTest {
    IntersectionTest::generated(format!("robust/{seed}/{index}"), file)
}

/// The first line of the text of a bug: its message without the place and the stack.
fn first_line(detail: &str) -> &str {
    detail.lines().next().unwrap_or_default()
}

/// The result of an intersection of faces in a few words, by kind: the pieces open and closed, transversal and
/// tangential, the points by kind; or the error; or the bug with its message ([`first_line`]), which tells one abort
/// from another where the kind does not. Two results of the same pair moved or disturbed have the same words where
/// they have the same topology.
pub(crate) fn shape(x: &Intersected) -> String {
    match &x.result {
        Ok(Ok(found)) => shape_of(found),
        Ok(Err(_)) => summary(&outcome(x)),
        Err(bug) => format!("aborts with the bug {:?}: {}", bug.kind, first_line(&bug.detail)),
    }
}

/// The words of [`shape`] for the result `found`.
fn shape_of(found: &FaceIntersection) -> String {
    let mut pieces = [0usize; 4];
    for p in &found.pieces {
        let closed = usize::from(p.ends == BranchEnds::Closed);
        let touching = usize::from(p.contact == Contact::Tangential);
        pieces[2 * closed + touching] += 1;
    }
    let mut points = [0usize; 4];
    for p in &found.points {
        points[match p.kind {
            PointKind::Boundary(_) => 0,
            PointKind::Junction => 1,
            PointKind::Touching => 2,
            PointKind::Uncertain(_) => 3,
        }] += 1;
    }
    let words = |counts: &[usize], names: &[&str]| {
        counts
            .iter()
            .zip(names)
            .filter(|(n, _)| **n > 0)
            .map(|(n, name)| format!("{n} {name}"))
            .collect::<Vec<_>>()
            .join(", ")
    };
    let pieces = words(&pieces, &["open", "open touching", "closed", "closed touching"]);
    let points = words(&points, &["on a rim", "junction", "touching", "undecided"]);
    match (pieces.is_empty(), points.is_empty()) {
        (true, true) => "nothing".to_string(),
        (false, true) => format!("pieces: {pieces}"),
        (true, false) => format!("points: {points}"),
        (false, false) => format!("pieces: {pieces}; points: {points}"),
    }
}

/// The name of the kind of `e`.
fn error_kind(e: &IntersectionError) -> &'static str {
    match e {
        IntersectionError::NotConverged(_) => "NotConverged",
        IntersectionError::Coincident(_) => "Coincident",
        IntersectionError::Tangential(_) => "Tangential",
        IntersectionError::Unsupported(_) => "Unsupported",
    }
}

/// Every check of the module on the pair `index` of the run of `options`.
fn examine(options: &RobustOptions, index: usize) -> PairResult {
    let seed = options.seed;
    let pair = Pair::new(seed, index);
    let mut result = PairResult::new(&pair);
    let test = test_of(seed, index, pair.file.clone());
    let (world, faces) = match built(&test) {
        Ok(built) => built,
        Err(reason) => {
            result.found(Check::Sheets, reason);
            return result;
        }
    };
    let [a, b] = faces.map(|f| world.face(f));
    let hints = Hints::default();
    let tol = a.intersection_tolerance(b);
    let base = ask_in(&world, faces, &hints, TraceLevel::Off, false);
    result.nanos = base.nanos;
    result.outcome = shape(&base);
    result.faces = Outcome::of(&base.result, |x: &FaceIntersection| {
        x.uncertain.iter().map(|r| r.reason).collect()
    });

    // R1: the surfaces over the region of the faces, their regions and errors.
    let surfaces = a.search_region(b, &hints).map(|region| surfaces(a, b, &region, &hints));
    result.surfaces = surfaces.as_ref().map_or(Outcome::NotAsked, |x| {
        Outcome::of(x, |x: &SurfaceIntersection| {
            x.uncertain.iter().map(|r| r.reason).collect()
        })
    });
    match &surfaces {
        Some(Err(bug)) => result.found(
            Check::Bug,
            format!(
                "the surfaces abort with the bug {:?}: {}",
                bug.kind,
                first_line(&bug.detail)
            ),
        ),
        Some(Ok(Err(IntersectionError::NotConverged(p)))) => {
            result.found(Check::Error, format!("the surfaces fail with NotConverged near {p:?}"));
        }
        _ => {}
    }
    match &base.result {
        Err(bug) => result.found(
            Check::Bug,
            format!(
                "the faces abort with the bug {:?}: {}",
                bug.kind,
                first_line(&bug.detail)
            ),
        ),
        Ok(Err(IntersectionError::NotConverged(p))) if result.surfaces == Outcome::Intersected(Vec::new()) => {
            result.found(
                Check::Error,
                format!("the faces fail with NotConverged near {p:?}, the surfaces leave no undecided region"),
            );
        }
        _ => {}
    }

    // S13 and S14, as every test of an intersection checks them.
    if let Ok(Ok(_)) = &base.result {
        result.checked.symmetry = true;
        for f in symmetry(&test, &base) {
            result.found(Check::Symmetry, f.reason);
        }
    }
    if base.result.is_ok() {
        result.checked.reflection = true;
        for f in reflection(&test, &base) {
            result.found(Check::Reflection, f.reason);
        }
    }
    if let Some(Ok(Ok(_))) = &surfaces {
        result.checked.divisibility = true;
        for f in divisibility(&test) {
            result.found(Check::Divisibility, f.reason);
        }
    }

    // R2: the reference by sampling, where a surface has a signed distance.
    if let Ok(Ok(found)) = &base.result
        && let Some(grid) = SignGrid::of(a, b, options.grid)
    {
        result.checked.sampling = true;
        for f in grid.missed(found) {
            result.found(Check::Sampling, f.reason);
        }
    }

    // R3: rigid motions; the ends of the pieces and the points moved back.
    let topology = |world: &pm_topology::World, [f, g]: [pm_topology::FaceId; 2], x: &Intersected| match &x.result {
        Ok(Ok(found)) => Some(Topology::of(&[found.into()], &Places::of(world.face(f), world.face(g)))),
        _ => None,
    };
    let base_topology = topology(&world, faces, &base);
    for (k, motion) in Pair::motions(seed, index, options.placements).iter().enumerate() {
        result.checked.motions += 1;
        let moved = test_of(seed, index, pair.mapped(&mut motion.clone()));
        let detail = match variant(&moved, &hints, &base) {
            Err(reason) => Some(reason),
            Ok((moved_world, moved_faces, x)) => match (&base_topology, topology(&moved_world, moved_faces, &x)) {
                (Some(Ok(given)), Some(Ok(other))) => given.matches(&other.moved(&motion.inverse()), tol, true).err(),
                (Some(Err(e)), _) => Some(format!("the topology of the pair: {e}")),
                (_, Some(Err(e))) => Some(format!("the topology of the moved pair: {e}")),
                _ => None,
            },
        };
        if let Some(detail) = detail {
            result.found(Check::Motion, format!("motion {k}: {detail}"));
        }
    }

    // R4: disturbances, reported only.
    for disturbance in Disturbance::ALL {
        result.checked.disturbances += 1;
        let disturbed = test_of(seed, index, disturbance.of(&pair, seed, tol));
        let to = match built(&disturbed) {
            Ok((w, f)) => shape(&ask_in(&w, f, &hints, TraceLevel::Off, false)),
            Err(reason) => reason,
        };
        if to != result.outcome {
            result.changes.push(Change {
                disturbance,
                from: result.outcome.clone(),
                to,
            });
        }
    }

    // R5: the corner of the model space.
    if index < options.corner {
        result.checked.corner = true;
        let far = test_of(
            seed,
            index,
            pair.mapped(&mut Transform::from_translation(Vec3::new(CORNER, CORNER, CORNER))),
        );
        if let Err(detail) = variant(&far, &hints, &base) {
            result.found(Check::Corner, detail);
        }
    }
    result
}

/// The variant `test` of a pair intersected, with its world and faces, where it has the same pieces and points by
/// kind as the pair (`base`, [`shape`]).
///
/// # Errors
/// A text for the developer: the sheets of the variant cannot be built, or its result differs.
fn variant(
    test: &IntersectionTest,
    hints: &Hints,
    base: &Intersected,
) -> Result<(pm_topology::World, [pm_topology::FaceId; 2], Intersected), String> {
    let (world, faces) = built(test)?;
    let x = ask_in(&world, faces, hints, TraceLevel::Off, false);
    let (given, got) = (shape(base), shape(&x));
    if given != got {
        return Err(format!("{given} becomes {got}"));
    }
    Ok((world, faces, x))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A run small enough for the gate: every family meets, nothing aborts, and the report is the same on one thread
    /// and on three.
    #[test]
    fn a_small_run_is_the_same_on_any_number_of_threads() {
        let options = RobustOptions {
            seed: DEFAULT_SEED,
            pairs: 6,
            only: None,
            threads: 1,
            grid: 32,
            placements: 1,
            corner: 2,
        };
        let one = run(&options);
        let three = run(&RobustOptions {
            threads: 3,
            ..options.clone()
        });
        assert_eq!(one.pairs.len(), 6);
        let digest = |r: &RobustReport| {
            r.pairs
                .iter()
                .map(|p| {
                    format!(
                        "{} {} {:?} {:?} {:?}",
                        p.index, p.outcome, p.surfaces, p.findings, p.changes
                    )
                })
                .collect::<Vec<_>>()
        };
        assert_eq!(digest(&one), digest(&three));
        assert!(
            one.pairs
                .iter()
                .all(|p| p.findings.iter().all(|f| f.check != Check::Aborted))
        );
        let alone = run(&RobustOptions {
            only: Some(4),
            ..options
        });
        assert_eq!(digest(&alone)[0], digest(&one)[4]);
        assert!(text(&one).contains("6 pairs"));
        let json = serde_json::to_string(&one).expect("a report serializes");
        let back: RobustReport = serde_json::from_str(&json).expect("and reads back");
        assert_eq!(text(&back), text(&one));
    }

    #[test]
    fn the_shape_names_pieces_and_points_by_kind() {
        assert_eq!(shape_of(&FaceIntersection::default()), "nothing");
    }

    #[test]
    fn the_shape_of_an_abort_names_the_kind_and_the_message_without_the_stack() {
        let aborted = Intersected {
            result: Err(pm_errors::BugPayload {
                kind: pm_errors::BugKind::Unspecified,
                module: None,
                objects: Vec::new(),
                detail: "a step is finite\nat some place\nstack".to_string(),
            }),
            record: None,
            nanos: 0,
        };
        assert_eq!(shape(&aborted), "aborts with the bug Unspecified: a step is finite");
    }

    /// The moved test of a pair is the pair under the motion the check R3 draws at that place, whatever the number of
    /// motions of the run, and differs from the pair itself.
    #[test]
    fn the_moved_test_of_a_pair_is_the_pair_under_that_motion_of_its_check() {
        let (seed, index) = (DEFAULT_SEED, 3);
        let motions = Pair::motions(seed, index, 4);
        for (k, motion) in motions.iter().enumerate() {
            let expected = test_of(seed, index, Pair::new(seed, index).mapped(&mut motion.clone()));
            let moved = moved_pair_test(seed, index, k);
            assert_eq!(
                moved.text().expect("a generated pair writes its file"),
                expected.text().expect("a generated pair writes its file"),
                "motion {k}"
            );
        }
        let plain = pair_test(seed, index).text().expect("a generated pair writes its file");
        let moved = moved_pair_test(seed, index, 0)
            .text()
            .expect("a generated pair writes its file");
        assert_ne!(plain, moved, "a motion changes the file of the pair");
    }
}
