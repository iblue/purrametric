//! The commands of the library: checking the archives, running parts in worker processes and writing the results.
//!
//! Every part runs in a worker process, so that a crash or a part that hangs ends only that part: the parent hands the
//! worker one id at a time on its standard input and reads, on its standard output, a line when each stage of the part
//! begins (every feature, then the comparison with the reference, see [`BuildStage`]) and then the result as one line
//! of JSON. Every stage has [`FEATURE_TIMEOUT_SECONDS`]: the clock starts again at each line. A worker that does not
//! report in time is killed and the part counts as `Timeout`; one that ends without a result as `Crash`. Either way the
//! next part gets a new worker; otherwise a worker serves many parts in a row. A hanging part so costs at most one
//! timeout, whatever its number of features.
//!
//! The same pool serves `audit`: the worker is told what to do with a part ([`Job`]), and everything around a part
//! (its queue, its timeouts, a new worker after a timeout or a crash) is the same for both ([`PartResult`]).

use std::collections::{BTreeMap, VecDeque};
use std::fs;
use std::io::{BufRead, BufReader, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, Command, Stdio};
use std::sync::mpsc::{Receiver, RecvTimeoutError, channel};
use std::sync::{Arc, Mutex, PoisonError};
use std::thread;
use std::time::Duration;

use pm_font::{FontDirectory, FontSource};
use pm_testing::{
    BuildStage, FEATURE_TIMEOUT_SECONDS, Library, LibraryAudit, LibraryManifest, LibraryOutcome, LibraryResult,
    SketchSources, audit, build, chunk, panic_text, report,
};
use serde::Serialize;
use serde::de::DeserializeOwned;

/// The prefix of the line with which a worker announces that a stage of a part begins, followed by the stage.
const STAGE: &str = "stage ";

/// The prefix of the line with which a worker answers with the result of a part.
const RESULT: &str = "result ";

/// The directory of the results per chunk below the output directory.
const RESULTS: &str = "results";

/// The file of the report in the output directory.
const REPORT: &str = "report.md";

/// The name of the directory of reproduction files of the library in the temporary directory of the system.
const BUG_DIRECTORY: &str = "purrametric-library-bugs";

/// What a worker does with a part, as the hidden command that starts it names it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Job {
    /// Builds the part and compares it with its reference.
    Build,
    /// Also audits its shape.
    Audit,
}

impl Job {
    /// The hidden command of the worker.
    fn command(self) -> &'static str {
        match self {
            Job::Build => "worker",
            Job::Audit => "audit-worker",
        }
    }
}

/// Why a part has no result of its worker.
#[derive(Clone, Debug, PartialEq)]
pub enum PartFailure {
    /// The program or the reference cannot be read from the archives, or the worker is lost.
    Crash(String),
    /// The source sketches of the part cannot be read.
    Sketches(String),
    /// A stage took longer than [`FEATURE_TIMEOUT_SECONDS`].
    Timeout,
}

/// A result of a part in the pool of workers.
pub trait PartResult: Serialize + DeserializeOwned + Send + 'static {
    /// The result of a part without an answer from its worker.
    fn failed(id: &str, failure: PartFailure) -> Self;
    /// The id of the part.
    fn id(&self) -> &str;
    /// The worker must not take another part.
    fn ends_worker(&self) -> bool;
}

impl PartResult for LibraryResult {
    fn failed(id: &str, failure: PartFailure) -> LibraryResult {
        let outcome = match failure {
            PartFailure::Crash(reason) => LibraryOutcome::Crash { reason },
            PartFailure::Sketches(reason) => LibraryOutcome::TranslationFailed { reason },
            PartFailure::Timeout => LibraryOutcome::Timeout,
        };
        LibraryResult {
            id: id.to_string(),
            outcome,
            time: 0.0,
        }
    }

    fn id(&self) -> &str {
        &self.id
    }

    fn ends_worker(&self) -> bool {
        matches!(self.outcome, LibraryOutcome::Timeout | LibraryOutcome::Crash { .. })
    }
}

impl PartResult for LibraryAudit {
    fn failed(id: &str, failure: PartFailure) -> LibraryAudit {
        match failure {
            PartFailure::Crash(reason) => LibraryAudit::failed(id, "Crash", reason),
            PartFailure::Sketches(reason) => LibraryAudit::failed(id, "TranslationFailed", reason),
            PartFailure::Timeout => LibraryAudit::failed(id, "Timeout", "a stage of the audit timed out".to_string()),
        }
    }

    fn id(&self) -> &str {
        &self.id
    }

    fn ends_worker(&self) -> bool {
        matches!(self.outcome.as_str(), "Timeout" | "Crash")
    }
}

/// Serves parts: reads ids from standard input until it ends and answers each with a line per stage as it begins and
/// its result, `job` of the part. Panics inside are caught per part; the hook that prints them is silenced, the text
/// goes into the result.
///
/// # Errors
/// A text for the developer if the library cannot be opened.
pub fn worker(job: Job, manifest: &LibraryManifest, data: &Path, fonts: &Path) -> Result<(), String> {
    let fonts = FontDirectory::new(fonts);
    match job {
        Job::Build => serve_parts(
            manifest,
            data,
            fonts,
            |id, program, sketches, reference, bugs, fonts, started| {
                build(id, program, sketches, reference, bugs, fonts, started)
            },
        ),
        Job::Audit => serve_parts(
            manifest,
            data,
            fonts,
            |id, program, sketches, reference, bugs, fonts, started| {
                audit(id, program, sketches, reference, bugs, fonts, started)
            },
        ),
    }
}

/// The loop of [`worker`] for one `job`, which takes the id, the program, the sketches, the reference, the directory of
/// the reproduction files and whom to tell of the stages.
fn serve_parts<R: PartResult>(
    manifest: &LibraryManifest,
    data: &Path,
    fonts: FontDirectory,
    job: impl Fn(&str, &str, Option<&SketchSources>, &[u8], &Path, &dyn FontSource, &mut dyn FnMut(BuildStage)) -> R,
) -> Result<(), String> {
    let mut library = Library::open(manifest, data)?;
    let bugs = std::env::temp_dir().join(BUG_DIRECTORY);
    std::panic::set_hook(Box::new(|_| {}));
    let stdin = std::io::stdin();
    let mut stdout = std::io::stdout();
    for line in stdin.lock().lines() {
        let id = line.map_err(|e| format!("cannot read an id: {e}"))?;
        let result = match (library.program(&id), library.reference(&id), library.sketches(&id)) {
            (Ok(program), Ok(reference), Ok(sketches)) => {
                // A report that cannot be written only costs the parent its patience: it times the part out.
                let mut started = |stage: BuildStage| {
                    let _ = writeln!(stdout, "{STAGE}{stage:?}").and_then(|()| stdout.flush());
                };
                job(
                    &id,
                    &program,
                    sketches.as_ref(),
                    &reference,
                    &bugs,
                    &fonts,
                    &mut started,
                )
            }
            (Err(reason), _, _) | (_, Err(reason), _) => R::failed(&id, PartFailure::Crash(reason)),
            (_, _, Err(reason)) => R::failed(&id, PartFailure::Sketches(reason)),
        };
        let json = serde_json::to_string(&result).map_err(|e| e.to_string())?;
        writeln!(stdout, "{RESULT}{json}").map_err(|e| e.to_string())?;
        stdout.flush().map_err(|e| e.to_string())?;
    }
    Ok(())
}

/// How many parts `run` builds unless told otherwise: five thousand spread evenly over the library take about twenty
/// seconds on sixteen cores and show every frequent outcome, while all parts take well over an hour. Running all of
/// them needs `--unlimited`.
pub const DEFAULT_LIMIT: usize = 5000;

/// The ids to run: those given, otherwise at most `limit` ids spread evenly over the sorted list (every k-th),
/// otherwise (no limit) all.
pub fn select(all: &[String], given: &[String], limit: Option<usize>) -> Vec<String> {
    if !given.is_empty() {
        return given.to_vec();
    }
    match limit {
        Some(n) if n < all.len() => (0..n).map(|i| all[i * all.len() / n].clone()).collect(),
        _ => all.to_vec(),
    }
}

/// Runs `ids` in `jobs` workers of the executable `exe` on the data in `data` and returns the results in the order
/// of the ids; prints the progress to standard error. Every worker reads the same explicit `manifest`, including its
/// optional source metadata, so a custom audit cannot silently use the default references, and takes the fonts of
/// texts from the directory `fonts`.
pub fn run<R: PartResult>(
    job: Job,
    exe: &Path,
    data: &Path,
    manifest: &Path,
    fonts: &Path,
    ids: Vec<String>,
    jobs: usize,
) -> Vec<R> {
    let total = ids.len();
    let queue = Arc::new(Mutex::new(ids.into_iter().collect::<VecDeque<String>>()));
    let results = Arc::new(Mutex::new(Vec::with_capacity(total)));
    let threads: Vec<_> = (0..jobs.max(1))
        .map(|_| {
            let (queue, results) = (queue.clone(), results.clone());
            let (exe, data, manifest) = (exe.to_path_buf(), data.to_path_buf(), manifest.to_path_buf());
            let fonts = fonts.to_path_buf();
            thread::spawn(move || serve(job, &exe, &data, &manifest, &fonts, &queue, &results, total))
        })
        .collect();
    for t in threads {
        if let Err(panic) = t.join() {
            eprintln!("a thread of the pool panicked: {}", panic_text(panic.as_ref()));
        }
    }
    let mut results = std::mem::take(&mut *results.lock().unwrap_or_else(PoisonError::into_inner));
    results.sort_by(|a: &R, b: &R| a.id().cmp(b.id()));
    results
}

/// A worker process with the receiver of its lines.
struct Worker {
    child: Child,
    stdin: ChildStdin,
    lines: Receiver<String>,
}

impl Worker {
    fn start(job: Job, exe: &Path, data: &Path, manifest: &Path, fonts: &Path) -> Option<Worker> {
        let mut child = Command::new(exe)
            .args(["library", job.command(), "--data"])
            .arg(data)
            .arg("--manifest")
            .arg(manifest)
            .arg("--fonts")
            .arg(fonts)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::null())
            .spawn()
            .ok()?;
        let stdin = child.stdin.take()?;
        let stdout = child.stdout.take()?;
        let (sender, lines) = channel();
        thread::spawn(move || {
            for line in BufReader::new(stdout).lines() {
                let Ok(line) = line else {
                    break;
                };
                if sender.send(line).is_err() {
                    break;
                }
            }
        });
        Some(Worker { child, stdin, lines })
    }

    /// Hands the worker one part and waits for its result, each stage within [`FEATURE_TIMEOUT_SECONDS`].
    fn part<R: PartResult>(&mut self, id: &str) -> R {
        if writeln!(self.stdin, "{id}").and_then(|()| self.stdin.flush()).is_err() {
            return R::failed(id, PartFailure::Crash("the worker does not take a part".to_string()));
        }
        match await_result(&self.lines, Duration::from_secs(FEATURE_TIMEOUT_SECONDS)) {
            Awaited::Result(json) => serde_json::from_str(&json)
                .unwrap_or_else(|e| R::failed(id, PartFailure::Crash(format!("an unreadable result: {e}")))),
            Awaited::Timeout => R::failed(id, PartFailure::Timeout),
            Awaited::Ended => {
                let status = self.child.wait().map(|s| s.to_string()).unwrap_or_default();
                R::failed(id, PartFailure::Crash(format!("the worker ended: {status}")))
            }
        }
    }

    fn stop(mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

/// How waiting for the result of a part ended.
#[derive(Debug, PartialEq, Eq)]
enum Awaited {
    /// The line of the result, without its prefix.
    Result(String),
    /// No line for longer than the timeout of a stage.
    Timeout,
    /// The worker closed its output.
    Ended,
}

/// Reads the lines of a worker until the result of the part: every line, a stage that begins or anything else the
/// worker writes, starts the clock of `timeout` again.
fn await_result(lines: &Receiver<String>, timeout: Duration) -> Awaited {
    loop {
        match lines.recv_timeout(timeout) {
            Ok(line) => {
                if let Some(json) = line.strip_prefix(RESULT) {
                    return Awaited::Result(json.to_string());
                }
            }
            Err(RecvTimeoutError::Timeout) => return Awaited::Timeout,
            Err(RecvTimeoutError::Disconnected) => return Awaited::Ended,
        }
    }
}

/// Takes parts from the queue until it is empty, each in the current worker, starting a new one after a timeout or a
/// crash.
#[allow(
    clippy::too_many_arguments,
    reason = "the loop of one thread of the pool, called once"
)]
fn serve<R: PartResult>(
    job: Job,
    exe: &Path,
    data: &Path,
    manifest: &Path,
    fonts: &Path,
    queue: &Mutex<VecDeque<String>>,
    results: &Mutex<Vec<R>>,
    total: usize,
) {
    let mut worker: Option<Worker> = None;
    loop {
        let Some(id) = queue.lock().unwrap_or_else(PoisonError::into_inner).pop_front() else {
            break;
        };
        let current = match worker.take() {
            Some(w) => Some(w),
            None => Worker::start(job, exe, data, manifest, fonts),
        };
        let result = match current {
            Some(mut w) => {
                let result: R = w.part(&id);
                if result.ends_worker() {
                    w.stop();
                } else {
                    worker = Some(w);
                }
                result
            }
            None => R::failed(&id, PartFailure::Crash("the worker does not start".to_string())),
        };
        let mut all = results.lock().unwrap_or_else(PoisonError::into_inner);
        all.push(result);
        let done = all.len();
        if done.is_multiple_of(PROGRESS_STEP) || done == total {
            eprintln!("{done} / {total}");
        }
    }
    if let Some(w) = worker {
        w.stop();
    }
}

/// Every this many parts the progress is printed.
const PROGRESS_STEP: usize = 100;

/// The file of the audit in the output directory.
const AUDIT: &str = "audit.json";

/// Writes the audits into `out/audit.json` as one object from the id of a part to its audit, in the order of the ids,
/// one line per part. An existing file is merged, the new audit winning, as [`write`] merges results. Returns the path.
///
/// # Errors
/// A text for the developer if the file cannot be read or written.
pub fn write_audits(out: &Path, audits: &[LibraryAudit]) -> Result<PathBuf, String> {
    fs::create_dir_all(out).map_err(|e| format!("cannot create {}: {e}", out.display()))?;
    let path = out.join(AUDIT);
    let mut merged: BTreeMap<String, LibraryAudit> = match fs::read_to_string(&path) {
        Ok(text) => serde_json::from_str(&text).map_err(|e| format!("{} holds no audits: {e}", path.display()))?,
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => BTreeMap::new(),
        Err(error) => return Err(format!("cannot read {}: {error}", path.display())),
    };
    for a in audits {
        merged.insert(a.id.clone(), a.clone());
    }
    let lines = merged
        .iter()
        .map(|(id, a)| Ok(format!("{}: {}", serde_json::to_string(id)?, serde_json::to_string(a)?)))
        .collect::<Result<Vec<String>, serde_json::Error>>()
        .map_err(|e| e.to_string())?;
    fs::write(&path, format!("{{\n{}\n}}\n", lines.join(",\n")))
        .map_err(|e| format!("cannot write {}: {e}", path.display()))?;
    Ok(path)
}

/// Writes the results into `out`: merged into the files of their chunks (`results/<chunk>.json`, a JSON array with one
/// line per part, sorted by id, so that the diff of a commit shows the parts that changed),
/// and the report of this run against the results the files held before. Returns the report.
///
/// # Errors
/// A text for the developer if a file cannot be read or written.
pub fn write(out: &Path, results: &[LibraryResult]) -> Result<String, String> {
    let directory = out.join(RESULTS);
    fs::create_dir_all(&directory).map_err(|e| format!("cannot create {}: {e}", directory.display()))?;
    let mut chunks: BTreeMap<&str, Vec<&LibraryResult>> = BTreeMap::new();
    for r in results {
        chunks.entry(chunk(&r.id)).or_default().push(r);
    }
    let mut previous = Vec::new();
    for (name, new) in chunks {
        let path: PathBuf = directory.join(format!("{name}.json"));
        let mut merged: BTreeMap<String, LibraryResult> = match fs::read_to_string(&path) {
            Ok(text) => serde_json::from_str::<Vec<LibraryResult>>(&text)
                .map_err(|e| format!("{} holds no results: {e}", path.display()))?
                .into_iter()
                .map(|r| (r.id.clone(), r))
                .collect(),
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => BTreeMap::new(),
            Err(error) => return Err(format!("cannot read {}: {error}", path.display())),
        };
        for r in new {
            if let Some(old) = merged.insert(r.id.clone(), r.clone()) {
                previous.push(old);
            }
        }
        let lines = merged
            .values()
            .map(serde_json::to_string)
            .collect::<Result<Vec<String>, _>>()
            .map_err(|e| e.to_string())?;
        let text = format!("[\n{}\n]\n", lines.join(",\n"));
        fs::write(&path, text).map_err(|e| format!("cannot write {}: {e}", path.display()))?;
    }
    let text = report(results, &previous);
    let path = out.join(REPORT);
    fs::write(&path, &text).map_err(|e| format!("cannot write {}: {e}", path.display()))?;
    Ok(text)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ids(n: usize) -> Vec<String> {
        (0..n).map(|i| format!("{i:08}")).collect()
    }

    /// A channel fed by a thread that sends `lines`, each after waiting `pause`.
    fn feed(lines: &[&str], pause: Duration) -> Receiver<String> {
        let (sender, receiver) = channel();
        let lines: Vec<String> = lines.iter().map(|l| l.to_string()).collect();
        thread::spawn(move || {
            for line in lines {
                thread::sleep(pause);
                if sender.send(line).is_err() {
                    break;
                }
            }
        });
        receiver
    }

    #[test]
    fn every_stage_starts_the_clock_again() {
        // Four lines 200 ms apart: 800 ms in all, longer than the timeout of 500 ms, but no stage takes that long, also
        // where a busy machine wakes the thread that feeds them some 100 ms late.
        let pause = Duration::from_millis(200);
        let timeout = Duration::from_millis(500);
        let lines = feed(
            &["stage Feature(0)", "stage Feature(1)", "stage Comparison", "result {}"],
            pause,
        );
        assert_eq!(await_result(&lines, timeout), Awaited::Result("{}".to_string()));
        // A stage that takes longer than the timeout.
        let lines = feed(&["stage Feature(0)", "stage Feature(1)"], Duration::from_millis(60));
        assert_eq!(await_result(&lines, Duration::from_millis(30)), Awaited::Timeout);
        // A worker that ends.
        assert_eq!(await_result(&feed(&[], pause), timeout), Awaited::Ended);
    }

    #[test]
    fn the_worker_reports_the_stages_it_begins() {
        assert_eq!(format!("{STAGE}{:?}", BuildStage::Feature(3)), "stage Feature(3)");
        assert_eq!(format!("{STAGE}{:?}", BuildStage::Comparison), "stage Comparison");
    }

    #[test]
    fn a_limit_spreads_the_parts_evenly_and_the_given_ids_win() {
        let all = ids(10);
        assert_eq!(select(&all, &[], Some(2)), ["00000000", "00000005"]);
        assert_eq!(select(&all, &[], Some(0)), Vec::<String>::new());
        assert_eq!(select(&all, &[], Some(20)), all);
        assert_eq!(select(&all, &[], None), all);
        let given = vec!["00000007".to_string()];
        assert_eq!(select(&all, &given, Some(2)), given);
    }

    /// A fresh empty directory below the temporary directory of the system, unique per test and process.
    fn directory(test: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("pm-library-run-{test}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("the temporary directory can be created");
        dir
    }

    fn result(id: &str, outcome: LibraryOutcome) -> LibraryResult {
        LibraryResult {
            id: id.to_string(),
            outcome,
            time: 1.0,
        }
    }

    fn stored(out: &Path, chunk: &str) -> Vec<LibraryResult> {
        let text = fs::read_to_string(out.join(RESULTS).join(format!("{chunk}.json"))).expect("the chunk exists");
        serde_json::from_str(&text).expect("the chunk holds results")
    }

    #[test]
    fn writing_creates_the_chunks_merges_into_them_and_reports_against_the_stored_results() {
        let out = directory("merge");
        let first = [
            result("00010001", LibraryOutcome::Correct),
            result("00010002", LibraryOutcome::Timeout),
            result("00020001", LibraryOutcome::Correct),
        ];
        write(&out, &first).expect("writes");
        assert_eq!(stored(&out, "0001"), first[..2]);
        assert_eq!(stored(&out, "0002"), first[2..]);
        let second = [result("00010001", LibraryOutcome::Timeout)];
        let text = write(&out, &second).expect("writes");
        assert!(text.contains("1 regressions, 0 improvements."), "{text}");
        assert_eq!(fs::read_to_string(out.join(REPORT)).expect("the report exists"), text);
        assert_eq!(stored(&out, "0001"), [second[0].clone(), first[1].clone()]);
        assert_eq!(stored(&out, "0002"), first[2..]);
        let _ = fs::remove_dir_all(&out);
    }

    #[test]
    fn audits_go_into_one_object_by_id_and_merge() {
        let out = directory("audits");
        let audit = |id: &str, ok: bool| LibraryAudit {
            id: id.to_string(),
            ok,
            reason: if ok { String::new() } else { "off".to_string() },
            outcome: "Correct".to_string(),
            shape: None,
            time: 1.0,
        };
        let path = write_audits(&out, &[audit("00020001", true), audit("00010001", false)]).expect("writes");
        write_audits(&out, &[audit("00010001", true)]).expect("merges");
        let text = fs::read_to_string(&path).expect("the file exists");
        let read: serde_json::Value = serde_json::from_str(&text).expect("one object of JSON");
        assert_eq!(read["00010001"]["ok"], true);
        assert_eq!(read["00010001"]["reason"], "");
        assert_eq!(read["00020001"]["ok"], true);
        assert!(text.find("00010001").expect("present") < text.find("00020001").expect("present"));
        fs::write(&path, "no json").expect("writes");
        let error = write_audits(&out, &[audit("00010001", true)]).expect_err("refuses");
        assert!(error.contains("holds no audits"), "{error}");
        let _ = fs::remove_dir_all(&out);
    }

    #[test]
    fn a_part_without_an_answer_fails_by_its_kind_and_ends_its_worker_where_the_worker_is_lost() {
        let crash = LibraryResult::failed("1", PartFailure::Crash("gone".to_string()));
        assert_eq!(
            crash.outcome,
            LibraryOutcome::Crash {
                reason: "gone".to_string()
            }
        );
        assert!(crash.ends_worker());
        let timeout = LibraryResult::failed("1", PartFailure::Timeout);
        assert_eq!(timeout.outcome, LibraryOutcome::Timeout);
        assert!(timeout.ends_worker());
        let sketches = LibraryResult::failed("1", PartFailure::Sketches("broken".to_string()));
        assert_eq!(
            sketches.outcome,
            LibraryOutcome::TranslationFailed {
                reason: "broken".to_string()
            }
        );
        assert!(!sketches.ends_worker());
        let audit = <LibraryAudit as PartResult>::failed("1", PartFailure::Timeout);
        assert!(!audit.ok);
        assert!(audit.ends_worker());
        let audit = <LibraryAudit as PartResult>::failed("1", PartFailure::Crash("gone".to_string()));
        assert!(audit.ends_worker());
        assert_eq!(audit.reason, "gone");
        let audit = <LibraryAudit as PartResult>::failed("1", PartFailure::Sketches("broken".to_string()));
        assert!(!audit.ends_worker());
    }

    #[test]
    fn a_chunk_that_cannot_be_read_is_an_error_and_stays_as_it_was() {
        let out = directory("unreadable");
        fs::create_dir_all(out.join(RESULTS)).expect("creates");
        let path = out.join(RESULTS).join("0001.json");
        let invalid_utf8 = [0xff, 0xfe, 0xfd];
        fs::write(&path, invalid_utf8).expect("writes");
        let error = write(&out, &[result("00010001", LibraryOutcome::Correct)]).expect_err("refuses");
        assert!(error.starts_with("cannot read"), "{error}");
        assert_eq!(fs::read(&path).expect("still there"), invalid_utf8);
        fs::write(&path, "no json").expect("writes");
        let error = write(&out, &[result("00010001", LibraryOutcome::Correct)]).expect_err("refuses");
        assert!(error.contains("holds no results"), "{error}");
        assert_eq!(fs::read_to_string(&path).expect("still there"), "no json");
        let _ = fs::remove_dir_all(&out);
    }
}
