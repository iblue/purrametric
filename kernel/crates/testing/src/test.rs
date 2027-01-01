//! A part test and where it comes from: a part file with a file of expectations beside it in the directory of the
//! parts, found by walking that directory.
//!
//! A test `extrude/blind/box` consists of three files:
//!
//! - `extrude/blind/box.part.json`: the part, exactly as the kernel saves it.
//! - `extrude/blind/box.test.toml`: what the test expects beyond the validity of the result, written by hand:
//!
//!   ```text
//!   description = "A rectangle of 40 × 20 on Top, extruded blind by 10."
//!
//!   [fails]                       # the part must fail here, with this code
//!   feature = "Extrude 1"
//!   error = "Parameter.LengthNotPositive"
//!
//!   [[warns]]                     # the feature must be built and say this, with this code
//!   feature = "MeowNURBS 1"
//!   warning = "Meow.GapClosedByLine"
//!
//!   [[bodies]]                    # per body of the last computed state, by the text of its name
//!   name = "Extrude 1 · Body()"
//!   faces = 6                     # also shells, edges, vertices and genus
//!   volume = 8000.0
//!   area = 2800.0
//!   centroid = [20.0, 10.0, 5.0]
//!   face_names = ["…"]
//!   [bodies.curvature_swings]     # how often the mean curvature of each of its faces may swing along any line of its
//!   along_u = 1                   # parameters: at most once where u runs,
//!   along_v = 0                   # not at all where v runs
//!
//!   [budget]                      # the bounds of the work and the time, see the budgets
//!   surface_evaluations = 20000
//!   [budget.time_ms]
//!   "Extrude 1" = 10
//!   ```
//!
//! - `extrude/blind/box.snap.json`: the approved result ([`pm_protocol::testing::Snapshot`]), written only by
//!   [`crate::TestRunner::approve`].
//!
//! Whether a part should build or fail is said by its expectations, not by its directory: the failing variants of a
//! feature lie beside the working ones.
//!
//! In the file a failure names the feature by the text of its name and the error by its code; bodies are named by the
//! text of their names (as the logs write it). The file groups the expectations by body; [`PartTest::expectations`]
//! gives them as a list. `Genus` expects the number of holes through a body.

use std::fs;
use std::path::{Path, PathBuf};

use pm_geometry::ParameterAxis;
use pm_protocol::testing::{BodySnapshot, Snapshot, TestOutcome};
use serde::{Deserialize, Serialize};

use crate::budget::Budget;

/// The extension of the part file of a test.
pub const PART_EXTENSION: &str = ".part.json";

/// The extension of the file of expectations of a test.
pub const TEST_EXTENSION: &str = ".test.toml";

/// The extension of the snapshot of a test.
pub const SNAPSHOT_EXTENSION: &str = ".snap.json";

/// A part with expectations. What always holds (validity, and that the trace changes nothing) is not part of it.
///
/// Invariant: `name` is the path of the files below the directory of the parts, without extension, with `/` as
/// separator. Established by [`PartTest::discover`].
#[derive(Clone, Debug, PartialEq)]
pub struct PartTest {
    /// Unique and stable, e.g. `extrude/blind/box`; the key of the snapshot.
    pub name: String,
    /// What the test is about, for developers.
    pub description: String,
    /// Where the part comes from.
    pub source: PartSource,
    /// What the result must satisfy beyond the validity.
    pub expectations: Vec<Expectation>,
    /// The bounds of its counters and of the times of its features.
    pub budget: Budget,
}

/// Where the part of a test comes from. Only part files exist so far; parts built in code and the reproduction files
/// of bugs as regression tests come with the first test that needs them.
#[derive(Clone, Debug, PartialEq)]
pub enum PartSource {
    /// A part in the kernel's file format.
    File(PathBuf),
}

/// A hard expectation: violated means failed, whatever the snapshot says.
#[derive(Clone, Debug, PartialEq)]
pub enum Expectation {
    /// The regeneration must stop at the feature with this name, with an error of this code.
    Fails {
        /// The text of the name of the feature, e.g. `Extrude 1`.
        feature: String,
        /// The code of the error, e.g. `Parameter.LengthNotPositive`.
        error: String,
    },
    /// The feature with this name must be built and say a warning of this code. Other warnings are not looked at.
    Warns {
        /// The text of the name of the feature, e.g. `MeowNURBS 1`.
        feature: String,
        /// The code of the warning, e.g. `Meow.GapClosedByLine`.
        warning: String,
    },
    /// Exactly so many objects of the kind in the body.
    Count {
        /// The text of the name of the body.
        body: String,
        /// What is counted.
        kind: CountedKind,
        /// The number.
        count: u32,
    },
    /// Exactly this sum of the genus of the shells of the body.
    Genus {
        /// The text of the name of the body.
        body: String,
        /// The genus.
        genus: u32,
    },
    /// Exactly these names of the faces of the body, in any order.
    FaceNames {
        /// The text of the name of the body.
        body: String,
        /// The texts of the names.
        faces: Vec<String>,
    },
    /// The volume, within the tolerance derived from the area of the body.
    Volume {
        /// The text of the name of the body.
        body: String,
        /// The volume, in mm³.
        volume: f64,
    },
    /// The area, within the relative tolerance of areas.
    Area {
        /// The text of the name of the body.
        body: String,
        /// The area, in mm².
        area: f64,
    },
    /// The centroid of the volume, within the tolerance derived from the area of the body.
    Centroid {
        /// The text of the name of the body.
        body: String,
        /// The centroid.
        centroid: [f64; 3],
    },
    /// On no face of the body the mean curvature swings more often along any of the lines of its parameters that are
    /// looked at ([`crate::most_curvature_swings`]).
    CurvatureSwings {
        /// The text of the name of the body.
        body: String,
        /// The parameter that runs along the lines.
        along: ParameterAxis,
        /// The number of swings that are allowed on each of them.
        most: usize,
    },
}

/// A kind of object whose number in a body a test expects.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CountedKind {
    /// The shells.
    Shell,
    /// The faces.
    Face,
    /// The edges.
    Edge,
    /// The vertices.
    Vertex,
}

impl CountedKind {
    /// Every kind, in the order of the file of expectations.
    pub const ALL: [CountedKind; 4] = [
        CountedKind::Shell,
        CountedKind::Face,
        CountedKind::Edge,
        CountedKind::Vertex,
    ];

    /// The number of objects of this kind in `body`.
    pub fn count(self, body: &BodySnapshot) -> u32 {
        match self {
            CountedKind::Shell => body.shells,
            CountedKind::Face => body.faces,
            CountedKind::Edge => body.edges,
            CountedKind::Vertex => body.vertices,
        }
    }

    /// The plural of the kind, as the file of expectations and the messages of the runner write it, e.g. `faces`.
    pub fn plural(self) -> &'static str {
        match self {
            CountedKind::Shell => "shells",
            CountedKind::Face => "faces",
            CountedKind::Edge => "edges",
            CountedKind::Vertex => "vertices",
        }
    }
}

/// Why the tests cannot be read.
#[derive(Debug)]
pub enum DiscoveryError {
    /// A file or directory cannot be read.
    Io(PathBuf, std::io::Error),
    /// A file of expectations is not valid.
    Expectations(PathBuf, String),
    /// A file of expectations has no part beside it.
    NoPart(PathBuf),
}

/// The file of expectations as written: the one schema, read from the files and written for a proposal.
#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct TestFile {
    description: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    fails: Option<FailsFile>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    warns: Vec<WarnsFile>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    bodies: Vec<BodyFile>,
    #[serde(skip_serializing_if = "Option::is_none")]
    budget: Option<toml::Table>,
}

/// An expected failure as written.
#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct FailsFile {
    feature: String,
    error: String,
}

/// An expected warning as written.
#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct WarnsFile {
    feature: String,
    warning: String,
}

/// The expectations of one body as written.
#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct BodyFile {
    name: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    shells: Option<u32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    faces: Option<u32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    edges: Option<u32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    vertices: Option<u32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    genus: Option<u32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    face_names: Option<Vec<String>>,
    #[serde(skip_serializing_if = "Option::is_none")]
    volume: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    area: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    centroid: Option<[f64; 3]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    curvature_swings: Option<SwingsFile>,
}

/// The swings allowed on every line of the parameters as written: where u runs and where v runs, each only where a
/// number is given.
#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct SwingsFile {
    #[serde(skip_serializing_if = "Option::is_none")]
    along_u: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    along_v: Option<usize>,
}

impl SwingsFile {
    /// The given numbers with the parameter that runs along their lines.
    fn most(&self) -> impl Iterator<Item = (ParameterAxis, usize)> + '_ {
        [(ParameterAxis::U, self.along_u), (ParameterAxis::V, self.along_v)]
            .into_iter()
            .filter_map(|(along, most)| Some((along, most?)))
    }
}

impl TestFile {
    /// The expectations in the order of the file: the failure, the warnings, then per body its counts, genus, names and figures.
    fn expectations(self) -> Vec<Expectation> {
        let mut list = Vec::new();
        if let Some(f) = self.fails {
            list.push(Expectation::Fails {
                feature: f.feature,
                error: f.error,
            });
        }
        list.extend(self.warns.into_iter().map(|w| Expectation::Warns {
            feature: w.feature,
            warning: w.warning,
        }));
        for b in self.bodies {
            let counts = [
                (CountedKind::Shell, b.shells),
                (CountedKind::Face, b.faces),
                (CountedKind::Edge, b.edges),
                (CountedKind::Vertex, b.vertices),
            ];
            for (kind, count) in counts {
                if let Some(count) = count {
                    list.push(Expectation::Count {
                        body: b.name.clone(),
                        kind,
                        count,
                    });
                }
            }
            if let Some(genus) = b.genus {
                list.push(Expectation::Genus {
                    body: b.name.clone(),
                    genus,
                });
            }
            if let Some(faces) = b.face_names {
                list.push(Expectation::FaceNames {
                    body: b.name.clone(),
                    faces,
                });
            }
            if let Some(volume) = b.volume {
                list.push(Expectation::Volume {
                    body: b.name.clone(),
                    volume,
                });
            }
            if let Some(area) = b.area {
                list.push(Expectation::Area {
                    body: b.name.clone(),
                    area,
                });
            }
            if let Some(centroid) = b.centroid {
                list.push(Expectation::Centroid {
                    body: b.name.clone(),
                    centroid,
                });
            }
            let swings = b.curvature_swings.iter().flat_map(SwingsFile::most);
            list.extend(swings.map(|(along, most)| Expectation::CurvatureSwings {
                body: b.name.clone(),
                along,
                most,
            }));
        }
        list
    }
}

impl PartTest {
    /// Every test below `parts`, sorted by name: one per file of expectations, whose part lies beside it.
    ///
    /// # Errors
    /// The first file that cannot be read, a file of expectations that is not valid, or one without a part.
    ///
    /// # Cost
    /// One pass over the directory tree and one read per file of expectations.
    pub fn discover(parts: &Path) -> Result<Vec<PartTest>, DiscoveryError> {
        let mut files = Vec::new();
        collect(parts, TEST_EXTENSION, &mut files)?;
        let mut tests = Vec::with_capacity(files.len());
        for file in files {
            let text = fs::read_to_string(&file).map_err(|e| DiscoveryError::Io(file.clone(), e))?;
            let path = file.to_string_lossy();
            let stem = &path[..path.len() - TEST_EXTENSION.len()];
            let part = PathBuf::from(format!("{stem}{PART_EXTENSION}"));
            if !part.is_file() {
                return Err(DiscoveryError::NoPart(file));
            }
            let parsed: TestFile =
                toml::from_str(&text).map_err(|e| DiscoveryError::Expectations(file.clone(), e.to_string()))?;
            let budget = match &parsed.budget {
                Some(table) => Budget::read(table, None).map_err(|e| DiscoveryError::Expectations(file.clone(), e))?,
                None => Budget::default(),
            };
            tests.push(PartTest {
                name: name_below(parts, &file, TEST_EXTENSION),
                description: parsed.description.clone(),
                source: PartSource::File(part),
                expectations: parsed.expectations(),
                budget,
            });
        }
        tests.sort_by(|a, b| a.name.cmp(&b.name));
        Ok(tests)
    }

    /// The path of the snapshot of this test below `parts`.
    pub fn snapshot_path(&self, parts: &Path) -> PathBuf {
        parts.join(format!("{}{SNAPSHOT_EXTENSION}", self.name))
    }

    /// True if `filters` is empty or one of them is the name of the test or a directory above it, e.g.
    /// `extrude/blind/box` for that test and `extrude` or `extrude/` for every test of the extrusion; `extrude/blind/b`
    /// matches no test, so that a filter never takes along a test whose name only begins like another's.
    pub fn matches(&self, filters: &[String]) -> bool {
        name_matches(&self.name, filters)
    }

    /// True if `name` can name a test: at least two segments separated by `/` (the directory of the feature tested,
    /// then the test), each of lower-case ASCII letters, digits and `-`, not beginning with `-`.
    pub fn is_valid_name(name: &str) -> bool {
        let segments: Vec<&str> = name.split('/').collect();
        segments.len() >= 2
            && segments.iter().all(|s| {
                !s.is_empty()
                    && !s.starts_with('-')
                    && s.chars()
                        .all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '-')
            })
    }
}

/// The file of expectations proposed for a part from its result: its description, the failure if a feature failed,
/// and per body its counts, its genus and, of a solid, volume, area and centroid as the kernel computed them. A
/// proposal for the author to check, not a truth: the comment at its head says so.
///
/// # Errors
/// A text for the developer if the part aborts with a bug: a bug is never an expected outcome.
pub fn proposed_expectations(description: &str, snapshot: &Snapshot) -> Result<String, String> {
    let fails = match &snapshot.outcome {
        TestOutcome::Built => None,
        TestOutcome::FeatureFailed { name, error, .. } => Some(FailsFile {
            feature: name.clone(),
            error: error.clone(),
        }),
        TestOutcome::Bug { name, kind, .. } => return Err(format!("{name} aborts with the bug {kind}")),
    };
    let bodies = snapshot
        .bodies
        .iter()
        .map(|b| BodyFile {
            name: b.name.clone(),
            shells: Some(b.shells),
            faces: Some(b.faces),
            edges: Some(b.edges),
            vertices: Some(b.vertices),
            genus: Some(b.genus),
            face_names: None,
            volume: b.solid.then_some(b.volume),
            area: Some(b.area),
            centroid: b.solid.then_some(b.centroid),
            curvature_swings: None,
        })
        .collect();
    let file = TestFile {
        description: description.to_string(),
        fails,
        warns: Vec::new(),
        bodies,
        budget: None,
    };
    let text = toml::to_string(&file).expect("a file of expectations holds only strings, numbers, arrays and tables");
    Ok(format!("{PROPOSAL_COMMENT}\n{text}"))
}

/// The comment at the head of a proposed file of expectations.
const PROPOSAL_COMMENT: &str =
    "# Proposed from the result of the kernel: check every value against what the part should be.";

/// True if `filters` is empty or one of them is `name` or a directory above it (see [`PartTest::matches`]): the one
/// filter of the names of the tests of every kind.
pub(crate) fn name_matches(name: &str, filters: &[String]) -> bool {
    filters.is_empty()
        || filters.iter().any(|f| {
            let directory = f.trim_end_matches('/');
            name == directory || name.starts_with(&format!("{directory}/"))
        })
}

/// The filters among `filters` that match none of the tests named `names` ([`PartTest::matches`]), in their order: a
/// filter that names no test is a mistake of whoever wrote it, e.g. a misspelt name, and must not pass for a run
/// without tests.
///
/// # Cost
/// O(filters × names), one allocation for the result.
pub fn unmatched_filters<'f, 'n>(filters: &'f [String], names: impl Iterator<Item = &'n str> + Clone) -> Vec<&'f str> {
    filters
        .iter()
        .filter(|f| !names.clone().any(|name| name_matches(name, std::slice::from_ref(*f))))
        .map(String::as_str)
        .collect()
}

/// The name of the test of the file `file` below `parts` with the extension `extension`: its path below `parts`
/// without the extension, with `/` as separator.
///
/// # Preconditions
/// `file` lies below `parts` and ends with `extension`.
pub(crate) fn name_below(parts: &Path, file: &Path, extension: &str) -> String {
    let path = file.to_string_lossy();
    let stem = path
        .strip_suffix(extension)
        .expect("the files of tests are collected by their extension");
    Path::new(stem)
        .strip_prefix(parts)
        .expect("the files are collected below the directory of the parts")
        .components()
        .map(|c| c.as_os_str().to_string_lossy())
        .collect::<Vec<_>>()
        .join("/")
}

/// Appends every file whose name ends with `extension` below `directory` to `files`, depth first, in the order of the
/// names.
pub(crate) fn collect(directory: &Path, extension: &str, files: &mut Vec<PathBuf>) -> Result<(), DiscoveryError> {
    let io = |e| DiscoveryError::Io(directory.to_path_buf(), e);
    let mut entries: Vec<PathBuf> = fs::read_dir(directory)
        .map_err(io)?
        .map(|entry| entry.map(|e| e.path()))
        .collect::<Result<_, _>>()
        .map_err(io)?;
    entries.sort();
    for path in entries {
        if path.is_dir() {
            collect(&path, extension, files)?;
        } else if path.to_string_lossy().ends_with(extension) {
            files.push(path);
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A fresh directory below the temporary directory of the system for one test.
    fn directory(test: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("pm-testing-{test}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("a temporary directory");
        dir
    }

    #[test]
    fn tests_are_found_below_the_directory_with_their_expectations() {
        let dir = directory("discover");
        fs::create_dir_all(dir.join("extrude/blind")).expect("creates");
        fs::write(dir.join("extrude/blind/box.part.json"), "{}").expect("writes");
        fs::write(
            dir.join("extrude/blind/box.test.toml"),
            "description = \"a box\"\n[fails]\nfeature = \"Extrude 1\"\nerror = \"Parameter.LengthNotPositive\"\n\
             [[warns]]\nfeature = \"Sketch 1\"\nwarning = \"X.Y\"\n\
             [[bodies]]\nname = \"B\"\nfaces = 6\nvertices = 8\ngenus = 0\nvolume = 1.5\ncentroid = [1.0, 2.0, 3.0]\n\
             curvature_swings.along_v = 2\n",
        )
        .expect("writes");
        fs::write(dir.join("a.part.json"), "{}").expect("writes");
        fs::write(dir.join("a.test.toml"), "description = \"first\"\n").expect("writes");
        let tests = PartTest::discover(&dir).expect("reads");
        assert_eq!(tests.len(), 2);
        assert_eq!(tests[0].name, "a");
        assert!(tests[0].expectations.is_empty());
        let t = &tests[1];
        assert_eq!(t.name, "extrude/blind/box");
        assert_eq!(t.source, PartSource::File(dir.join("extrude/blind/box.part.json")));
        assert_eq!(t.snapshot_path(&dir), dir.join("extrude/blind/box.snap.json"));
        let body = || "B".to_string();
        assert_eq!(
            t.expectations,
            vec![
                Expectation::Fails {
                    feature: "Extrude 1".to_string(),
                    error: "Parameter.LengthNotPositive".to_string()
                },
                Expectation::Warns {
                    feature: "Sketch 1".to_string(),
                    warning: "X.Y".to_string()
                },
                Expectation::Count {
                    body: body(),
                    kind: CountedKind::Face,
                    count: 6
                },
                Expectation::Count {
                    body: body(),
                    kind: CountedKind::Vertex,
                    count: 8
                },
                Expectation::Genus { body: body(), genus: 0 },
                Expectation::Volume {
                    body: body(),
                    volume: 1.5
                },
                Expectation::Centroid {
                    body: body(),
                    centroid: [1.0, 2.0, 3.0]
                },
                Expectation::CurvatureSwings {
                    body: body(),
                    along: ParameterAxis::V,
                    most: 2
                },
            ]
        );
        let only = |f: &str| t.matches(&[f.to_string()]);
        assert!(t.matches(&[]) && only("extrude/") && only("extrude") && only("extrude/blind/box"));
        assert!(!only("sketch") && !only("extrude/blind/b") && !only("extrude/blind/box/x"));
        fs::remove_dir_all(&dir).expect("removes");
    }

    #[test]
    fn the_filters_without_a_test_are_named_in_their_order() {
        let names = ["extrude/blind/box", "ssi/plane-and-cylinder"];
        let filters: Vec<String> = ["extrud", "extrude", "ssi/", "extrude/blind/b", "fillet"]
            .map(str::to_string)
            .to_vec();
        assert_eq!(
            unmatched_filters(&filters, names.into_iter()),
            vec!["extrud", "extrude/blind/b", "fillet"]
        );
        assert!(
            unmatched_filters(&[], names.into_iter()).is_empty(),
            "no filter, nothing unmatched"
        );
        let any: Vec<String> = vec!["extrude".to_string()];
        assert_eq!(
            unmatched_filters(&any, std::iter::empty()),
            vec!["extrude"],
            "no test matches nothing"
        );
    }

    #[test]
    fn a_name_has_a_directory_and_plain_segments() {
        assert!(PartTest::is_valid_name("extrude/blind/box-2"));
        for bad in [
            "box",
            "extrude/",
            "/box",
            "extrude//box",
            "extrude/../x",
            "Extrude/box",
            "extrude/-x",
            "a b/c",
        ] {
            assert!(!PartTest::is_valid_name(bad), "{bad}");
        }
    }

    #[test]
    fn the_proposal_reads_back_as_the_expectations_of_the_result() {
        let body = pm_protocol::testing::BodySnapshot {
            name: "Extrude 1 · Body()".to_string(),
            solid: true,
            shells: 1,
            faces: 6,
            edges: 12,
            vertices: 8,
            genus: 0,
            volume: 2000.0000000000011,
            area: 1e-5,
            centroid: [10.0, -0.0, 5.0],
            min: [0.0; 3],
            max: [1.0; 3],
            face_names: vec![],
        };
        let snapshot = Snapshot {
            test: "x/y".to_string(),
            outcome: TestOutcome::FeatureFailed {
                feature: 3,
                name: "Extrude 2".to_string(),
                error: "Parameter.EndOnWrongSide".to_string(),
            },
            bodies: vec![body],
            counters: vec![],
        };
        let text = proposed_expectations("a \"box\"", &snapshot).expect("no bug");
        assert!(text.starts_with(PROPOSAL_COMMENT), "{text}");
        assert!(
            text.contains("\n[fails]\n") && text.contains("\n[[bodies]]\n"),
            "{text}"
        );
        let read: TestFile = toml::from_str(&text).expect("valid TOML");
        assert_eq!(read.description, "a \"box\"");
        let list = read.expectations();
        assert_eq!(
            list[0],
            Expectation::Fails {
                feature: "Extrude 2".to_string(),
                error: "Parameter.EndOnWrongSide".to_string()
            }
        );
        assert!(list.contains(&Expectation::Volume {
            body: "Extrude 1 · Body()".to_string(),
            volume: 2000.0000000000011
        }));
        assert!(list.contains(&Expectation::Area {
            body: "Extrude 1 · Body()".to_string(),
            area: 1e-5
        }));
        let bug = Snapshot {
            outcome: TestOutcome::Bug {
                feature: 1,
                name: "Extrude 1".to_string(),
                kind: "Internal.InvalidId".to_string(),
            },
            ..snapshot
        };
        assert!(proposed_expectations("", &bug).is_err());
    }

    #[test]
    fn a_broken_file_of_expectations_or_a_missing_part_is_refused() {
        let dir = directory("refused");
        fs::write(dir.join("a.test.toml"), "description = \"x\"\n").expect("writes");
        assert!(matches!(PartTest::discover(&dir), Err(DiscoveryError::NoPart(_))));
        fs::write(dir.join("a.part.json"), "{}").expect("writes");
        for written in [
            "unknown = 1\n",
            "[[bodies]]\nname = \"B\"\ncurvature_swings.along_u = -1\n",
        ] {
            fs::write(dir.join("a.test.toml"), format!("description = \"x\"\n{written}")).expect("writes");
            let read = PartTest::discover(&dir);
            assert!(matches!(read, Err(DiscoveryError::Expectations(..))), "{written}");
        }
        fs::remove_dir_all(&dir).expect("removes");
    }

    #[test]
    fn a_budget_is_read_with_the_expectations_and_refused_where_it_names_no_counter() {
        let dir = directory("budget");
        fs::write(dir.join("a.part.json"), "{}").expect("writes");
        fs::write(
            dir.join("a.test.toml"),
            "description = \"x\"\n[budget]\nnewton_steps = 5\n[budget.time_ms]\n\"Fillet 1\" = 30\n",
        )
        .expect("writes");
        let tests = PartTest::discover(&dir).expect("reads");
        assert_eq!(tests[0].budget.counters, vec![(pm_trace::Counter::NewtonSteps, 5)]);
        assert_eq!(tests[0].budget.times, vec![("Fillet 1".to_string(), 30.0)]);
        fs::write(dir.join("a.test.toml"), "description = \"x\"\n[budget]\nnewton = 5\n").expect("writes");
        assert!(matches!(
            PartTest::discover(&dir),
            Err(DiscoveryError::Expectations(..))
        ));
        fs::remove_dir_all(&dir).expect("removes");
    }
}
