//! The results of the part tests: the snapshot a test keeps in the repository and the report of a run, which the
//! debug tools of the UI show.
//!
//! The snapshot file of a test is the JSON of its [`Snapshot`], so the debug tools and the files share one definition.
//!
//! Deviations from the rules of the format, for developers only and never part of what a user sees:
//! - Objects are named by the text of their names as the logs of the kernel write it (e.g. `Extrude 1`), not by
//!   [`crate::NameId`]s: a snapshot is a file that outlives every session, and a developer compares it in a diff.
//! - Failures and changes carry texts for developers, shown as they are, e.g. `faces 6 → 7`.
//! - An error is its code without data (e.g. `Parameter.LengthNotPositive`): an expected failure names the code.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};
use ts_rs::TS;

/// The report of one run of the part tests, in the order of their names.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct PartTestReport {
    /// The results.
    pub tests: Vec<PartTestResult>,
}

/// The result of one part test.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct PartTestResult {
    /// The name of the test: the path of its part below the directory of the parts, without the extension, e.g.
    /// `extrude/blind/box`.
    pub test: String,
    /// What the test is about, as its author wrote it, for developers.
    pub description: String,
    /// The verdict against the snapshot.
    pub verdict: Verdict,
    /// The checks the result violates; empty unless the verdict is [`Verdict::Failed`].
    pub failures: Vec<TestFailure>,
    /// What differs from the snapshot, for developers, e.g. `Extrude 1: faces 6 → 7`; `new` for a test without one.
    pub changes: Vec<String>,
    /// The time of every computed feature in this run, in ms. Not deterministic, so not part of the snapshot.
    pub times: Vec<FeatureTime>,
    /// The result in the form of a snapshot, which approving the test writes; none if the part could not be read.
    pub snapshot: Option<Snapshot>,
}

/// The verdict of a part test against its snapshot.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum Verdict {
    /// The hash and the counters are those of the snapshot.
    Unchanged,
    /// Every check holds, but the hash or a counter differs from the snapshot, or there is none: to be approved.
    Changed,
    /// A check fails: the validity, the determinism, an expectation or a counter above its tolerance.
    Failed,
}

/// A check a result violates.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct TestFailure {
    /// Which check, with the numbers, for developers.
    pub reason: String,
    /// The place of the violation, where it has one.
    pub position: Option<[f64; 3]>,
    /// True if the check is a counter above its tolerance: more work than the snapshot, which its author may approve
    /// as intended (e.g. a cheaper step taken more often in place of a costly one), unlike every other check.
    pub counter: bool,
}

/// The time of one feature in a run.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct FeatureTime {
    /// The feature, e.g. `Extrude 1`.
    pub feature: String,
    /// The time, in ms.
    pub time: f64,
}

/// The kept result of a part test.
///
/// Invariant: numbers are written with every digit an `f64` needs to be read back bit for bit (the JSON of `serde`
/// does so); `bodies` are in the order of the state.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct Snapshot {
    /// The name of the test.
    pub test: String,
    /// How the regeneration ended.
    pub outcome: TestOutcome,
    /// The hash of the bits of the world of the last computed state after compacting it, 16 hexadecimal digits (a
    /// number of 64 bits does not fit into a number of JSON as a page reads it).
    pub hash: String,
    /// The figures of every body of the last computed state.
    pub bodies: Vec<BodySnapshot>,
    /// The counters of every computed feature, those above 0, by their identifiers.
    pub counters: Vec<FeatureCounters>,
}

/// How the regeneration of a part ended. Only the outcomes of the part tests; those of the library of foreign parts
/// (a translation that failed, a timeout, a crash) come with it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum TestOutcome {
    /// Every feature up to the rollback marker was computed.
    Built,
    /// A feature failed.
    FeatureFailed {
        /// Its index in the list of the part.
        feature: u32,
        /// Its name, e.g. `Extrude 2`.
        name: String,
        /// The code of the error, e.g. `Parameter.LengthNotPositive`.
        error: String,
    },
    /// A feature aborted with a bug of the kernel.
    Bug {
        /// Its index in the list of the part.
        feature: u32,
        /// Its name.
        name: String,
        /// The code of the bug, `Internal` and its kind, e.g. `Internal.InvalidId`.
        kind: String,
    },
}

/// The figures of one body, which do not depend on how it is cut into faces except for the counts and the names.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct BodySnapshot {
    /// The name of the body, e.g. `Extrude 1 · Body()`.
    pub name: String,
    /// Whether it is a solid (else a sheet).
    pub solid: bool,
    /// The number of its shells.
    pub shells: u32,
    /// The number of its faces.
    pub faces: u32,
    /// The number of its edges.
    pub edges: u32,
    /// The number of its vertices.
    pub vertices: u32,
    /// The sum of the genus of its shells.
    pub genus: u32,
    /// The volume, in mm³; 0 for a sheet.
    pub volume: f64,
    /// The area of its faces, in mm².
    pub area: f64,
    /// The centroid of its volume; of a sheet the centre of its box.
    pub centroid: [f64; 3],
    /// The smallest corner of its conservative box.
    pub min: [f64; 3],
    /// The largest corner of its conservative box.
    pub max: [f64; 3],
    /// The names of its faces, sorted as text.
    pub face_names: Vec<String>,
}

/// The counters of one feature.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct FeatureCounters {
    /// The feature, e.g. `Extrude 1`.
    pub feature: String,
    /// The value of every counter above 0, by its identifier, e.g. `NewtonSteps`.
    #[ts(type = "Record<string, number>")]
    pub counters: BTreeMap<String, u64>,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_outcome_is_tagged_and_its_fields_are_camel_case() {
        let outcome = TestOutcome::FeatureFailed {
            feature: 1,
            name: "Extrude 1".to_string(),
            error: "Parameter.LengthNotPositive".to_string(),
        };
        let json = serde_json::to_string(&outcome).expect("serializes");
        assert_eq!(
            json,
            r#"{"type":"featureFailed","feature":1,"name":"Extrude 1","error":"Parameter.LengthNotPositive"}"#
        );
        assert_eq!(serde_json::from_str::<TestOutcome>(&json).expect("parses"), outcome);
        assert_eq!(
            serde_json::to_string(&Verdict::Changed).expect("serializes"),
            r#""changed""#
        );
    }

    #[test]
    fn numbers_come_back_bit_for_bit() {
        let body = BodySnapshot {
            name: "Extrude 1".to_string(),
            solid: true,
            shells: 1,
            faces: 3,
            edges: 2,
            vertices: 0,
            genus: 0,
            volume: std::f64::consts::PI * 250.0,
            area: 1897.1681469282046,
            centroid: [1.0 / 3.0, -0.0, 1e-300],
            min: [0.0; 3],
            max: [1.0; 3],
            face_names: vec![],
        };
        let back: BodySnapshot = serde_json::from_str(&serde_json::to_string(&body).expect("writes")).expect("reads");
        assert_eq!(back.volume.to_bits(), body.volume.to_bits());
        assert_eq!(
            back.area.to_bits(),
            body.area.to_bits(),
            "read back exactly, not to the nearest but one"
        );
        assert_eq!(back.centroid.map(f64::to_bits), body.centroid.map(f64::to_bits));
    }
}
