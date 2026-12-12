//! The time a part takes to open: the request the UI sends for a file, from the bytes of the request to the bytes of
//! the reply, which reads the file, regenerates every feature, tessellates the result and encodes the views. The
//! measure of the speed of the kernel as a whole, as a user meets it on opening a part, without the transport and the
//! drawing.
//!
//! The parts are opened one after the other, each in a session of its own, so that no part meets a cache another left
//! behind and no two share the machine; what the kernel computes side by side within a part, it does. The reply is
//! kept as its checksum: a change that only makes the kernel faster leaves every checksum as it was.

use std::collections::BTreeMap;
use std::fs;
use std::sync::Arc;

use pm_api::{Session, SessionConfig, StopToken, monotonic_clock};
use pm_protocol::model::MeshQualityView;
use pm_protocol::{PROTOCOL_VERSION, Reply, ReplyResult, Request, RequestBody, split_envelope};
use serde::Serialize;
use sha2::{Digest, Sha256};

use crate::calls::nearest_rank;
use crate::library::hex;
use crate::runner::BugFiles;
use crate::test::{PartSource, PartTest};

/// The chord of the meshes the request asks for, in mm: the step of the UI's ladder of chords it asks for at rest at
/// a zoom of about 0.1 mm per pixel, so that the tessellation measured is one a user waits for.
pub const OPEN_CHORD: f64 = 0.0625;

/// The angle of the meshes the request asks for, in rad: the angle the UI asks for at rest.
pub const OPEN_ANGLE: f64 = 0.2;

/// The runs over all parts without `--runs`: an odd number, so that the median is one of them.
pub const DEFAULT_OPEN_RUNS: usize = 3;

/// The percentiles the summary reports, in percent, besides the median.
const PERCENTILES: [usize; 2] = [90, 99];

/// Nanoseconds per millisecond. A unit conversion.
const NANOS_PER_MILLI: f64 = 1e6;

/// What opening one part took.
///
/// Invariant: `times` holds one time per run, `reply` is the checksum of the reply, the same in every run.
/// Established by [`open_parts`].
#[derive(Clone, Debug, Serialize)]
pub struct Opening {
    /// The name of the test whose part was opened.
    pub test: String,
    /// The time of the request in every run, in ns, in the order of the runs.
    pub times: Vec<u64>,
    /// The SHA-256 of the reply, in hexadecimal.
    pub reply: String,
}

impl Opening {
    /// The median of the times of the runs, in ns (nearest rank).
    ///
    /// # Preconditions
    /// None.
    pub fn time(&self) -> u64 {
        let mut sorted = self.times.clone();
        sorted.sort_unstable();
        nearest_rank(&sorted, 50)
    }
}

/// The request `body` with the number `id`, as the bytes the UI sends.
fn request(id: u32, body: RequestBody) -> Vec<u8> {
    serde_json::to_vec(&Request { id, body }).expect("a request serializes")
}

/// Whether `reply` is the envelope of a request that succeeded.
///
/// # Errors
/// A text for the developer if the bytes are no reply or the request failed.
fn succeeded(reply: &[u8]) -> Result<(), String> {
    let parts = split_envelope(reply).ok_or("the reply is no envelope")?;
    let header: Reply = serde_json::from_slice(parts.header).map_err(|e| format!("the reply does not parse: {e}"))?;
    match header.result {
        ReplyResult::Ok { .. } => Ok(()),
        ReplyResult::Failed { error } => Err(format!("the request failed: {error:?}")),
    }
}

/// The time of the request that opens the part `content` of the test `name` in a session of its own, in ns, and the
/// checksum of its reply.
///
/// # Errors
/// A text for the developer if the handshake or the request fails.
///
/// # Cost
/// A session, the opening itself (one regeneration and one tessellation of the part) and one hash of the reply; only
/// the opening is timed.
fn open_once(name: &str, content: &str) -> Result<(u64, String), String> {
    let sink = Arc::new(BugFiles::new(std::env::temp_dir().join("pm-open"), name.to_string()));
    let mut session = Session::new(SessionConfig::new(sink));
    // A measurement is never stopped.
    let unstopped = StopToken::new();
    succeeded(&session.handle(
        &request(
            1,
            RequestBody::Hello {
                version: PROTOCOL_VERSION,
            },
        ),
        &unstopped,
    ))?;
    let open = request(
        2,
        RequestBody::OpenPart {
            content: content.to_string(),
            quality: Some(MeshQualityView {
                chord: OPEN_CHORD,
                angle: OPEN_ANGLE,
            }),
        },
    );
    let start = monotonic_clock();
    let reply = session.handle(&open, &unstopped);
    let time = monotonic_clock().saturating_sub(start);
    succeeded(&reply)?;
    Ok((time, hex(&Sha256::digest(&reply))))
}

/// Opens the parts of `tests`, `runs` times each, in passes over all of them, so that a disturbance of the machine
/// falls on one run of some parts and not on all runs of one.
///
/// # Preconditions
/// `runs` ≥ 1.
///
/// # Errors
/// A text for the developer naming the first test whose part cannot be read or opened, or whose reply is not the same
/// in every run: the kernel computes deterministically.
///
/// # Cost
/// `runs` openings of every part, one after the other.
pub fn open_parts(tests: &[&PartTest], runs: usize) -> Result<Vec<Opening>, String> {
    assert!(runs >= 1, "a measurement needs a run");
    let mut contents = BTreeMap::new();
    for test in tests {
        let PartSource::File(path) = &test.source;
        let content = fs::read_to_string(path).map_err(|e| format!("{}: cannot read the part: {e}", test.name))?;
        contents.insert(test.name.as_str(), content);
    }
    let mut openings: Vec<Opening> = Vec::with_capacity(tests.len());
    for run in 0..runs {
        for (i, test) in tests.iter().enumerate() {
            let (time, reply) =
                open_once(&test.name, &contents[test.name.as_str()]).map_err(|e| format!("{}: {e}", test.name))?;
            if run == 0 {
                openings.push(Opening {
                    test: test.name.clone(),
                    times: vec![time],
                    reply,
                });
            } else {
                if openings[i].reply != reply {
                    return Err(format!("{}: the reply differs between two runs", test.name));
                }
                openings[i].times.push(time);
            }
        }
    }
    Ok(openings)
}

/// The report of `openings` as text: one line per part with the median of its times in ms, the first characters of the
/// checksum of its reply and its name, then the sum of the medians over all parts, their median, percentiles and
/// largest, and the sum of every run.
///
/// # Preconditions
/// Every opening has the same number of times, at least one.
pub fn open_report(openings: &[Opening]) -> String {
    /// The characters of a checksum a line shows: enough to tell two replies of one part apart.
    const SHOWN: usize = 16;
    let ms = |ns: u64| ns as f64 / NANOS_PER_MILLI;
    let mut out = String::new();
    for o in openings {
        out.push_str(&format!("{:10.2} {} {}\n", ms(o.time()), &o.reply[..SHOWN], o.test));
    }
    let mut times: Vec<u64> = openings.iter().map(Opening::time).collect();
    times.sort_unstable();
    out.push_str(&format!(
        "{} parts opened: sum {:.1} ms, median {:.2} ms",
        times.len(),
        ms(times.iter().sum()),
        ms(nearest_rank(&times, 50))
    ));
    for percent in PERCENTILES {
        out.push_str(&format!(", p{percent} {:.2} ms", ms(nearest_rank(&times, percent))));
    }
    out.push_str(&format!(", max {:.2} ms\n", ms(times.last().copied().unwrap_or(0))));
    let runs = openings.first().map_or(0, |o| o.times.len());
    for run in 0..runs {
        out.push_str(&format!(
            "run {}: sum {:.1} ms\n",
            run + 1,
            ms(openings.iter().map(|o| o.times[run]).sum())
        ));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::repository_parts;

    /// The tests of the repository with the names given.
    fn tests_named(names: &[&str]) -> Vec<PartTest> {
        let all = PartTest::discover(&repository_parts()).expect("the tests of the repository read");
        names
            .iter()
            .map(|n| {
                all.iter()
                    .find(|t| t.name == *n)
                    .expect("a test of the repository")
                    .clone()
            })
            .collect()
    }

    #[test]
    fn a_part_is_opened_with_the_same_reply_in_every_run() {
        let tests = tests_named(&["extrude/blind/box", "fillet/one-edge-of-a-block"]);
        let openings = open_parts(&tests.iter().collect::<Vec<_>>(), 2).expect("the parts open");
        assert_eq!(openings.len(), 2);
        assert!(openings.iter().all(|o| o.times.len() == 2 && o.reply.len() == 64));
        assert_ne!(openings[0].reply, openings[1].reply, "two parts have two replies");
        let report = open_report(&openings);
        assert!(report.contains("2 parts opened"), "{report}");
        assert!(report.contains("run 2: sum"), "{report}");
    }

    #[test]
    fn a_part_that_cannot_be_read_is_named() {
        let mut test = tests_named(&["extrude/blind/box"]).remove(0);
        test.source = PartSource::File(repository_parts().join("no-such-part.part.json"));
        let error = open_parts(&[&test], 1).expect_err("the part is missing");
        assert!(error.starts_with("extrude/blind/box: cannot read"), "{error}");
    }

    #[test]
    fn the_time_of_a_part_is_the_median_of_its_runs() {
        let opening = Opening {
            test: "t".to_string(),
            times: vec![30, 10, 20],
            reply: "0".repeat(64),
        };
        assert_eq!(opening.time(), 20);
    }
}
