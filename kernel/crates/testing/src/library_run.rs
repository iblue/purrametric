//! The commands of the library: checking the archives, running parts in worker processes and writing the results.
//!
//! Every part runs in a worker process, so that a crash or a part that hangs ends only that part: the parent hands
//! the worker one id at a time on its standard input and reads, on its standard output, a line when each stage of the
//! part begins (every feature, then the comparison with the reference, see [`BuildStage`]) and then the result as one
//! line of JSON. Every stage has [`FEATURE_TIMEOUT_SECONDS`]: the clock starts again at each line. A worker that does
//! not report in time is killed and the part counts as `Timeout`; one that ends without a result as `Crash`. Either
//! way the next part gets a new worker. A hanging part so costs at most one timeout, whatever its number of features.
//!
//! Deviation from the documentation, which gives every part a process of its own: a worker serves many parts,
//! because opening the archives costs more than most parts. It keeps what the rule is for: one part cannot take
//! others down, and a hanging feature is stopped. Rejected: a budget per part of its number of operations times the
//! timeout, which let a part that hangs in its first feature run for minutes.

use std::collections::{BTreeMap, VecDeque};
use std::fs;
use std::io::{BufRead, BufReader, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, Command, Stdio};
use std::sync::mpsc::{Receiver, RecvTimeoutError, channel};
use std::sync::{Arc, Mutex, PoisonError};
use std::thread;
use std::time::Duration;

use pm_testing::{
    BuildStage, FEATURE_TIMEOUT_SECONDS, Library, LibraryManifest, LibraryOutcome, LibraryResult, build, chunk,
    panic_text, report,
};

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

/// Serves parts: reads ids from standard input until it ends and answers each with a line per stage as it begins and
/// its result. Panics inside are caught per part; the hook that prints them is silenced, the text goes into the result.
///
/// # Errors
/// A text for the developer if the library cannot be opened.
pub fn worker(manifest: &LibraryManifest, data: &Path) -> Result<(), String> {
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
                build(&id, &program, sketches.as_ref(), &reference, &bugs, &mut started)
            }
            (Err(reason), _, _) | (_, Err(reason), _) => LibraryResult {
                id: id.clone(),
                outcome: LibraryOutcome::Crash { reason },
                time: 0.0,
            },
            (_, _, Err(reason)) => LibraryResult {
                id: id.clone(),
                outcome: LibraryOutcome::TranslationFailed { reason },
                time: 0.0,
            },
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
/// optional source metadata, so a custom audit cannot silently use the default references.
pub fn run(exe: &Path, data: &Path, manifest: &Path, ids: Vec<String>, jobs: usize) -> Vec<LibraryResult> {
    let total = ids.len();
    let queue = Arc::new(Mutex::new(ids.into_iter().collect::<VecDeque<String>>()));
    let results = Arc::new(Mutex::new(Vec::with_capacity(total)));
    let threads: Vec<_> = (0..jobs.max(1))
        .map(|_| {
            let (queue, results) = (queue.clone(), results.clone());
            let (exe, data, manifest) = (exe.to_path_buf(), data.to_path_buf(), manifest.to_path_buf());
            thread::spawn(move || serve(&exe, &data, &manifest, &queue, &results, total))
        })
        .collect();
    for t in threads {
        if let Err(panic) = t.join() {
            eprintln!("a thread of the pool panicked: {}", panic_text(panic.as_ref()));
        }
    }
    let mut results = std::mem::take(&mut *results.lock().unwrap_or_else(PoisonError::into_inner));
    results.sort_by(|a: &LibraryResult, b| a.id.cmp(&b.id));
    results
}

/// A worker process with the receiver of its lines.
struct Worker {
    child: Child,
    stdin: ChildStdin,
    lines: Receiver<String>,
}

impl Worker {
    fn start(exe: &Path, data: &Path, manifest: &Path) -> Option<Worker> {
        let mut child = Command::new(exe)
            .args(["library", "worker", "--data"])
            .arg(data)
            .arg("--manifest")
            .arg(manifest)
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
    fn part(&mut self, id: &str) -> LibraryResult {
        let failed = |outcome| LibraryResult {
            id: id.to_string(),
            outcome,
            time: 0.0,
        };
        if writeln!(self.stdin, "{id}").and_then(|()| self.stdin.flush()).is_err() {
            return failed(LibraryOutcome::Crash {
                reason: "the worker does not take a part".to_string(),
            });
        }
        match await_result(&self.lines, Duration::from_secs(FEATURE_TIMEOUT_SECONDS)) {
            Awaited::Result(json) => serde_json::from_str(&json).unwrap_or_else(|e| {
                failed(LibraryOutcome::Crash {
                    reason: format!("an unreadable result: {e}"),
                })
            }),
            Awaited::Timeout => failed(LibraryOutcome::Timeout),
            Awaited::Ended => {
                let status = self.child.wait().map(|s| s.to_string()).unwrap_or_default();
                failed(LibraryOutcome::Crash {
                    reason: format!("the worker ended: {status}"),
                })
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
fn serve(
    exe: &Path,
    data: &Path,
    manifest: &Path,
    queue: &Mutex<VecDeque<String>>,
    results: &Mutex<Vec<LibraryResult>>,
    total: usize,
) {
    let mut worker: Option<Worker> = None;
    loop {
        let Some(id) = queue.lock().unwrap_or_else(PoisonError::into_inner).pop_front() else {
            break;
        };
        let current = match worker.take() {
            Some(w) => Some(w),
            None => Worker::start(exe, data, manifest),
        };
        let result = match current {
            Some(mut w) => {
                let result = w.part(&id);
                if matches!(result.outcome, LibraryOutcome::Timeout | LibraryOutcome::Crash { .. }) {
                    w.stop();
                } else {
                    worker = Some(w);
                }
                result
            }
            None => LibraryResult {
                id: id.clone(),
                outcome: LibraryOutcome::Crash {
                    reason: "the worker does not start".to_string(),
                },
                time: 0.0,
            },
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
        // Four lines 40 ms apart: 160 ms in all, longer than the timeout of 100 ms, but no stage takes that long.
        let pause = Duration::from_millis(40);
        let timeout = Duration::from_millis(100);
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
