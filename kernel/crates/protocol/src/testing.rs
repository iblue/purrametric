//! The results of the part tests: the snapshot a test keeps in the repository and the report of a run, which the
//! debug tools of the UI show. The suite has two kinds of tests: a part test builds a part, a test of an intersection
//! intersects two faces of sheets in isolation ([`IntersectionTestResult`]).
//!
//! The snapshot file of a test is the JSON of its [`Snapshot`] or [`IntersectionSnapshot`], so the debug tools and the
//! files share one definition.
//!
//! Deviations from the rules of the format, for developers only and never part of what a user sees:
//! - Objects are named by the text of their names as the logs of the kernel write it (e.g. `Extrude 1`), not by
//!   [`crate::NameId`]s: a snapshot is a file that outlives every session, and a developer compares it in a diff.
//! - Failures and changes carry texts for developers, shown as they are, e.g. `faces 6 → 7`.
//! - An error is its code without data (e.g. `Parameter.LengthNotPositive`): an expected failure names the code.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};
use ts_rs::TS;

/// The report of one run of the part tests, each kind in the order of the names.
///
/// Decision: one report with a list per kind of test, under the name of the suite, which both kinds belong to (they
/// run together before every push). Rejected: one list of results with a variant per kind, whose snapshots and
/// figures have nothing in common but the verdict; a report per kind, which would make every caller merge two runs.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct PartTestReport {
    /// The results of the part tests.
    pub tests: Vec<PartTestResult>,
    /// The results of the tests of intersections.
    pub intersections: Vec<IntersectionTestResult>,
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
    /// The counters the test gives a budget for, in the order of its file.
    pub counter_budgets: Vec<CounterBudget>,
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
    /// A check fails: the validity, the determinism, an expectation, a counter above its tolerance or a budget.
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

/// The time of one feature in a run, with its budget.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct FeatureTime {
    /// The feature, e.g. `Extrude 1`.
    pub feature: String,
    /// The time, in ms, of the run with the trace `Off`: the median of several runs where the feature has a budget,
    /// the run checks times and the build is a release build.
    pub time: f64,
    /// The budget of the time, in ms, if the test gives one.
    pub budget: Option<f64>,
    /// How the time was judged against its budget.
    pub check: TimeCheck,
}

/// How a time was judged against its budget.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum TimeCheck {
    /// The test gives no budget for it.
    Unbudgeted,
    /// Not checked: a debug build, whose times say nothing about a release build.
    Debug,
    /// Not checked: shorter than the shortest time that is checked, where the scatter of the system is as large as
    /// the time.
    Short,
    /// Within the budget and its tolerance.
    Within,
    /// Above the budget by more than its tolerance in a run that only reports times: the test does not fail, because
    /// a time measured once on a machine that may be busy is no verdict.
    Over,
    /// Above the budget by more than its tolerance in a run that checks times: the test fails.
    Exceeded,
}

/// A counter of a test against its budget.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct CounterBudget {
    /// The counter by its identifier, e.g. `SurfaceEvaluations`.
    pub counter: String,
    /// Its value over the whole test.
    pub count: u64,
    /// Its upper bound; above it the test fails.
    pub budget: u64,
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

/// The result of one test of the intersection of two faces.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct IntersectionTestResult {
    /// The name of the test: the path of its file below the directory of the parts, without the extension, e.g.
    /// `ssi/torus-touching-a-plane`.
    pub test: String,
    /// What the test is about, as its author wrote it, for developers.
    pub description: String,
    /// The verdict against the snapshot.
    pub verdict: Verdict,
    /// The checks the result violates; empty unless the verdict is [`Verdict::Failed`].
    pub failures: Vec<TestFailure>,
    /// What differs from the snapshot, for developers, e.g. `pieces 1 → 2`; `new` for a test without one.
    pub changes: Vec<String>,
    /// The time of the intersection in this run, in ms, as one entry named `Intersect`. Not deterministic, so not
    /// part of the snapshot.
    pub times: Vec<FeatureTime>,
    /// The counters the test gives a budget for, in the order of its file.
    pub counter_budgets: Vec<CounterBudget>,
    /// The result in the form of a snapshot, which approving the test writes; none if the faces could not be built.
    pub snapshot: Option<IntersectionSnapshot>,
}

/// The kept result of a test of the intersection of two faces.
///
/// Invariant: numbers are written with every digit an `f64` needs to be read back bit for bit, as in a [`Snapshot`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct IntersectionSnapshot {
    /// The name of the test.
    pub test: String,
    /// How the intersection ended.
    pub outcome: IntersectionOutcome,
    /// The hash of the bits of the result (the curves of the pieces with their ranges, ends, contacts and deviations,
    /// and the points), 16 hexadecimal digits as in a [`Snapshot`].
    pub hash: String,
    /// The counters of the intersection, those above 0, by their identifiers, as one entry named `Intersect`.
    pub counters: Vec<FeatureCounters>,
}

/// How the intersection of two faces ended.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum IntersectionOutcome {
    /// The pieces of the intersection curves that lie in both faces, and the points.
    Intersected {
        /// The pieces, in the order of the result.
        pieces: Vec<PieceSnapshot>,
        /// The points, in the order of the result; the ends of the pieces are indices into them.
        points: Vec<PointSnapshot>,
    },
    /// The intersection failed.
    Failed {
        /// The variant of the error, e.g. `NotConverged`.
        error: String,
        /// Where it failed.
        near: [f64; 3],
    },
    /// The intersection aborted with a bug of the kernel.
    Bug {
        /// The kind of the bug, e.g. `Inconsistent`.
        kind: String,
    },
}

/// One piece of an intersection curve of two faces.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct PieceSnapshot {
    /// Whether the faces cross or touch along it.
    pub contact: PieceContact,
    /// The start of the piece on its curve.
    pub t0: f64,
    /// The end.
    pub t1: f64,
    /// Where it ends.
    pub ends: PieceEnds,
    /// The largest deviation of its curve from its curves in the parameter planes, in mm.
    pub deviation: f64,
    /// The points of the curve at equal steps of the parameter from t0 to t1, both included.
    pub samples: Vec<[f64; 3]>,
}

/// Whether two faces cross or touch along a piece.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum PieceContact {
    /// They cross.
    Transversal,
    /// They only touch.
    Tangential,
}

/// Where a piece ends.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum PieceEnds {
    /// A closed piece without ends.
    Closed,
    /// The points at its start and its end, as indices into the points of the result.
    Open {
        /// The point at the start.
        start: u32,
        /// The point at the end.
        end: u32,
    },
}

/// A point of the intersection of two faces.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct PointSnapshot {
    /// What kind of point.
    pub kind: PointKindSnapshot,
    /// The point.
    pub position: [f64; 3],
    /// The index of the point among those the test passes through, if it is one of them.
    pub hint: Option<u32>,
}

/// What kind of point of an intersection.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum PointKindSnapshot {
    /// An isolated point where the surfaces touch, on no piece.
    Touching,
    /// Pieces meet, at a point the test passes through.
    Junction,
    /// A piece leaves the region searched: the boundary of a face, or the range of a surface.
    Boundary {
        /// Why the range of a surface ends there, e.g. `Pole`; none where only the region searched ends.
        limit: Option<String>,
    },
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_intersection_is_tagged_and_its_points_name_their_kind() {
        let outcome = IntersectionOutcome::Intersected {
            pieces: vec![PieceSnapshot {
                contact: PieceContact::Transversal,
                t0: 0.0,
                t1: 1.0,
                ends: PieceEnds::Open { start: 0, end: 1 },
                deviation: 1e-7,
                samples: vec![[0.0; 3], [1.0, 0.0, 0.0]],
            }],
            points: vec![PointSnapshot {
                kind: PointKindSnapshot::Boundary {
                    limit: Some("Pole".to_string()),
                },
                position: [0.0; 3],
                hint: None,
            }],
        };
        let json = serde_json::to_string(&outcome).expect("serializes");
        assert!(
            json.starts_with(r#"{"type":"intersected","pieces":[{"contact":"transversal""#),
            "{json}"
        );
        assert!(json.contains(r#""ends":{"type":"open","start":0,"end":1}"#), "{json}");
        assert!(json.contains(r#""kind":{"type":"boundary","limit":"Pole"}"#), "{json}");
        assert_eq!(
            serde_json::from_str::<IntersectionOutcome>(&json).expect("parses"),
            outcome
        );
        let failed = IntersectionOutcome::Failed {
            error: "NotConverged".to_string(),
            near: [1.0, 2.0, 3.0],
        };
        let json = serde_json::to_string(&failed).expect("serializes");
        assert_eq!(json, r#"{"type":"failed","error":"NotConverged","near":[1.0,2.0,3.0]}"#);
    }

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
