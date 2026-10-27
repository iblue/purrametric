//! The command line of the part tests:
//!
//! ```text
//! pm-testing [run] [--json] [--parts <directory>] [<prefix>…]   run the tests whose names begin with a prefix
//! pm-testing approve [--parts <directory>] [<prefix>…]          run them and write the snapshots that changed
//! pm-testing list [--parts <directory>]                         the names of the tests
//! pm-testing new <name> --description <text> [--parts <dir>]    a new test from the part file on standard input
//! ```
//!
//! A prefix is the name of a test or a directory of tests. `new` writes the part and the expectations proposed from
//! its result, which the author checks; the new test is changed until it is approved. `approve` with prefixes also
//! writes the snapshots of the tests they name that failed only by counters above their tolerance, more work that the
//! author approves as intended. `run` writes one line per test with its verdict, name and time, and below it what failed and what changed; with
//! `--json` it writes the report as JSON instead, for the development server of the UI. It ends with status 1 if a
//! test failed. Without `--parts` the tests are those of the repository.

use std::io::Read;
use std::path::PathBuf;
use std::process::ExitCode;

use pm_protocol::testing::{PartTestReport, Verdict};
use pm_testing::{PartTest, TestRunner, repository_parts};

/// What the command line asks for.
enum Command {
    Run,
    Approve,
    List,
    New,
}

/// The command line.
struct Options {
    command: Command,
    json: bool,
    parts: PathBuf,
    filters: Vec<String>,
    description: String,
}

/// Reads the command line.
///
/// # Errors
/// A text for the developer if an option is unknown or its value missing.
fn options() -> Result<Options, String> {
    let mut options = Options {
        command: Command::Run,
        json: false,
        parts: repository_parts(),
        filters: Vec::new(),
        description: String::new(),
    };
    let mut args = std::env::args().skip(1).peekable();
    match args.peek().map(String::as_str) {
        Some("run") => {
            args.next();
        }
        Some("approve") => {
            options.command = Command::Approve;
            args.next();
        }
        Some("list") => {
            options.command = Command::List;
            args.next();
        }
        Some("new") => {
            options.command = Command::New;
            args.next();
        }
        _ => {}
    }
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--json" => options.json = true,
            "--parts" => options.parts = PathBuf::from(args.next().ok_or("--parts needs a directory")?),
            "--description" => options.description = args.next().ok_or("--description needs a text")?,
            other if other.starts_with("--") => {
                return Err(format!(
                    "unknown option {other}; usage: pm-testing [run|approve|list|new] [--json] [--parts <directory>] \
                     [--description <text>] [<prefix>…]"
                ));
            }
            _ => options.filters.push(arg),
        }
    }
    Ok(options)
}

/// The text of a report, one line per test and its failures and changes below it.
fn text(report: &PartTestReport) -> String {
    let mut out = String::new();
    for t in &report.tests {
        let verdict = match t.verdict {
            Verdict::Unchanged => "unchanged",
            Verdict::Changed => "changed  ",
            Verdict::Failed => "FAILED   ",
        };
        let time: f64 = t.times.iter().map(|f| f.time).sum();
        out.push_str(&format!("{verdict} {} ({time:.1} ms)\n", t.test));
        for f in &t.failures {
            out.push_str(&format!("    failed: {}\n", f.reason));
        }
        for c in &t.changes {
            out.push_str(&format!("    changed: {c}\n"));
        }
    }
    let count = |v: Verdict| report.tests.iter().filter(|t| t.verdict == v).count();
    out.push_str(&format!(
        "{} tests: {} unchanged, {} changed, {} failed\n",
        report.tests.len(),
        count(Verdict::Unchanged),
        count(Verdict::Changed),
        count(Verdict::Failed)
    ));
    out
}

fn main() -> ExitCode {
    let options = match options() {
        Ok(options) => options,
        Err(message) => {
            eprintln!("{message}");
            return ExitCode::from(2);
        }
    };
    if let Command::New = options.command {
        let [name] = options.filters.as_slice() else {
            eprintln!("new needs the name of the test");
            return ExitCode::from(2);
        };
        let mut content = String::new();
        if let Err(error) = std::io::stdin().read_to_string(&mut content) {
            eprintln!("cannot read the part from standard input: {error}");
            return ExitCode::from(2);
        }
        return match TestRunner::new(options.parts.clone()).create(name, &options.description, &content) {
            Ok(result) => {
                print!("{}", text(&PartTestReport { tests: vec![result] }));
                ExitCode::SUCCESS
            }
            Err(reason) => {
                eprintln!("{reason}");
                ExitCode::FAILURE
            }
        };
    }
    let tests = match PartTest::discover(&options.parts) {
        Ok(tests) => tests,
        Err(error) => {
            eprintln!("cannot read the tests in {}: {error:?}", options.parts.display());
            return ExitCode::from(2);
        }
    };
    if let Command::List = options.command {
        for t in tests.iter().filter(|t| t.matches(&options.filters)) {
            println!("{}", t.name);
        }
        return ExitCode::SUCCESS;
    }
    let runner = TestRunner::new(options.parts.clone());
    let report = runner.run_all(&tests, &options.filters);
    if options.json {
        println!("{}", serde_json::to_string(&report).expect("a report serializes"));
    } else {
        print!("{}", text(&report));
    }
    if let Command::Approve = options.command {
        match runner.approve(&report.tests, !options.filters.is_empty()) {
            Ok(n) => eprintln!("{n} snapshots written"),
            Err(error) => {
                eprintln!("cannot write a snapshot: {error}");
                return ExitCode::FAILURE;
            }
        }
    }
    if report.tests.iter().any(|t| t.verdict == Verdict::Failed) {
        ExitCode::FAILURE
    } else {
        ExitCode::SUCCESS
    }
}
