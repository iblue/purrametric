//! Runs the catalogs of the documentation: every stop gives what its catalog says, its steps match their snapshot, it
//! is deterministic, and every error has a case or a reason why it has none. `walkthrough <kernel> <output> approve`
//! writes the snapshots that changed.

use std::path::Path;
use std::process::Command;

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
