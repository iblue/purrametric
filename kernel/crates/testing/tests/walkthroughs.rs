//! Runs the catalogs of the documentation: every stop gives what its catalog says, its steps match their snapshot, it
//! is deterministic, and every error has a case or a reason why it has none. `walkthrough <kernel> <output> approve`
//! writes the snapshots that changed. Checks that the code each step of the walkthroughs shows is still where its
//! anchor says.

use std::fs;
use std::path::Path;
use std::process::Command;

use serde::Deserialize;

#[test]
fn every_stop_of_the_catalogs_gives_what_they_say() {
    let kernel = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let output = Command::new(env!("CARGO_BIN_EXE_walkthrough"))
        .arg(&kernel)
        .arg(env!("CARGO_TARGET_TMPDIR"))
        .output()
        .expect("the walkthrough binary runs");
    let report = String::from_utf8_lossy(&output.stdout);
    let problems: Vec<&str> = report
        .lines()
        .filter(|l| l.starts_with("MISMATCH") || l.starts_with("CHANGED") || l.starts_with("UNCOVERED"))
        .collect();
    assert!(
        output.status.success(),
        "the catalogs differ from the kernel: {problems:#?}\n{}",
        report.lines().last().unwrap_or("")
    );
}

/// The part of a step of the walkthroughs (`walkthroughs/steps.toml`) that places its code: the file below `crates`
/// and the text of the line the code is shown around. A step that shows no code has neither.
#[derive(Deserialize)]
struct Placed {
    key: String,
    file: Option<String>,
    anchor: Option<String>,
}

/// The steps of the walkthroughs.
#[derive(Deserialize)]
struct Steps {
    step: Vec<Placed>,
}

/// Every anchor lies in exactly one line of its file. Why: the build of the documentation shows the code of a step
/// around the first line of its file that holds its anchor, and stops where none does; code that moves or changes
/// leaves the anchor behind, and so the text of the step, which then has to be looked at again, and an anchor in two
/// lines may show the wrong one. The gate finds that, not the next build of the documentation.
#[test]
fn every_anchor_of_the_steps_lies_in_its_file() {
    let kernel = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let text = fs::read_to_string(kernel.join("walkthroughs/steps.toml")).expect("the steps of the walkthroughs exist");
    let steps: Steps = toml::from_str(&text).expect("the steps of the walkthroughs are valid");
    let lost: Vec<String> = steps
        .step
        .iter()
        .filter_map(|s| match (&s.file, &s.anchor) {
            (None, None) => None,
            (Some(file), Some(anchor)) => match fs::read_to_string(kernel.join("crates").join(file)) {
                Ok(source) => match source.lines().filter(|l| l.contains(anchor.as_str())).count() {
                    1 => None,
                    0 => Some(format!("{}: the anchor {anchor:?} is not in {file}", s.key)),
                    n => Some(format!(
                        "{}: the anchor {anchor:?} is in {n} lines of {file}, not one",
                        s.key
                    )),
                },
                Err(e) => Some(format!(
                    "{}: the file {file} of the anchor {anchor:?} cannot be read: {e}",
                    s.key
                )),
            },
            _ => Some(format!(
                "{}: a file without an anchor or an anchor without a file",
                s.key
            )),
        })
        .collect();
    assert!(
        lost.is_empty(),
        "steps of the walkthroughs whose code is not where they say, in one line: {lost:#?}"
    );
}
