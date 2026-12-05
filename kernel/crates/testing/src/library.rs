//! The library: real parts with their history of features, built by the kernel from their programs and compared
//! with the shape the other kernel built from the same program.
//!
//! The parts come from CADFS (Pyatov et al., "CADFS: A Big CAD Program Dataset and Framework for Computer-Aided
//! Design with Large Language Models", CVPR 2026; CC BY 4.0): FeatureScript programs of parts of the public library
//! of CADFS, and per program the STEP file it exported after running it. The archives stay outside the
//! repository, in a directory of the developer; the repository holds the manifest ([`LibraryManifest`]) with the
//! revision of the data set and the checksums of the archives, and the results.
//!
//! A part is built in four steps ([`build`]): the program is translated feature by feature
//! ([`crate::FeatureScriptTranslator`]), every body checked in full, the STEP read as the reference, and the bodies
//! compared with the reference by count, volume, area and centroid, with the tolerances of the part tests. The
//! outcome is one of [`LibraryOutcome`].
//!
//! Input/reference pairs are explicit manifests: the default audits processed programs against their processed STEP
//! exports. The original-model audit adds the source sketches that restore omitted circle directions and compares
//! against original STEP files. These audits keep separate results; changing one does not reclassify the other's
//! baseline. Missing or conflicting source directions are unsupported when a query needs them.

use std::cmp::Ordering;
use std::fs::{self, File};
use std::io::{BufReader, Read};
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::Arc;
use std::time::Instant;

use pm_analysis::prelude::*;
use pm_exchange::{ImportCell, read_step};
use pm_features::FeatureFailure;
use pm_naming::{Evidence, Key, Link, LinkKind, NO_RANK, Name, Token};
use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, MAX_LOCAL_TOL, MIN_FEATURE_FACTOR, QuadratureTarget, Vec3, classify, compare_exact,
};
use pm_protocol::testing::{BodySnapshot, TestFailure};
use pm_topology::{BodyId, BodyRef, World};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use zip::ZipArchive;

use crate::SketchSources;
use crate::runner::{
    AREA_TOLERANCE, BugFiles, FailedFeature, PLACE_TOLERANCE, SHAPE_DISTANCE, failure, figures, violation, within_reach,
};
use crate::test::Expectation;
use crate::translator::{FeatureScriptTranslator, Translation, TranslationError};
use pm_font::FontSource;

/// `bytes` in hexadecimal, two lower-case digits each: how a checksum is written.
///
/// # Preconditions
/// None.
pub(crate) fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

/// The time after which a feature counts as hanging (`Timeout`).
pub const FEATURE_TIMEOUT_SECONDS: u64 = 120;

/// Bytes read at once while computing the checksum of an archive: large enough that the calls do not count, small
/// enough to stay in the caches.
const CHECKSUM_BUFFER: usize = 1 << 20;

/// The command line tool of Hugging Face that downloads the files of the data set, from the Python package
/// `huggingface_hub`.
const DOWNLOADER: &str = "hf";

/// The name of the file of the manifest in the directory of the library of the repository.
pub const MANIFEST_FILE: &str = "manifest.toml";

/// The directory of the library of the repository, `kernel/library`, as this crate was compiled from it.
pub fn repository_library() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("..")
        .join("..")
        .join("library")
}

/// The manifest of the library in the repository: which data set in which fixed revision, and which of its files
/// the library reads, each with its checksum.
///
/// Invariant: `revision` is fixed, so that every run builds the same parts; changing it is a change of its own with
/// its own approval. Established by the author of the manifest.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LibraryManifest {
    /// The data set, e.g. `VladPyatov/CADFS` on Hugging Face.
    pub dataset: String,
    /// The commit of the data set.
    pub revision: String,
    /// The archive of the programs in full precision.
    pub programs: LibraryFile,
    /// The archive of the STEP files CADFS exported from the programs.
    pub references: LibraryFile,
    /// The list of the parts without duplicates, as a JSON array of ids.
    pub unique: LibraryFile,
    /// Original sketch metadata retaining the circle directions omitted from flattened programs. Optional for
    /// libraries whose programs already use canonical directions; the original-model audit includes it.
    #[serde(default)]
    pub sketches: Option<LibraryFile>,
}

/// A file of the data set: its path in the data set and the SHA-256 of its content in hexadecimal.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LibraryFile {
    /// The path below the directory of the data set.
    pub path: String,
    /// The SHA-256 of the file, 64 hexadecimal digits in lower case.
    pub sha256: String,
    /// The root directory of entries inside an archive, if different from the default for its input kind.
    /// Has no effect for a file that is not an archive.
    #[serde(default)]
    pub root: Option<String>,
}

impl LibraryManifest {
    /// Reads the manifest from `path`.
    ///
    /// # Errors
    /// A text for the developer if the file cannot be read or is not a manifest.
    pub fn read(path: &Path) -> Result<LibraryManifest, String> {
        let text = fs::read_to_string(path).map_err(|e| format!("cannot read {}: {e}", path.display()))?;
        toml::from_str(&text).map_err(|e| format!("{} is no manifest of the library: {e}", path.display()))
    }

    /// The command that downloads the files of the manifest at its revision into `data`, as the data set lays them
    /// out; files already there are kept. Its success does not check the content: [`LibraryManifest::verify`] does.
    pub fn download(&self, data: &Path) -> Command {
        let mut command = Command::new(DOWNLOADER);
        command
            .args(["download", &self.dataset])
            .args(self.files().map(|f| &f.path))
            .args(["--repo-type", "dataset", "--revision", &self.revision, "--local-dir"])
            .arg(data);
        command
    }

    /// Every input of this fixed dataset revision, including optional source metadata when configured.
    fn files(&self) -> impl Iterator<Item = &LibraryFile> {
        [&self.programs, &self.references, &self.unique]
            .into_iter()
            .chain(self.sketches.iter())
    }

    /// Checks the files of the manifest in `data` against their checksums.
    ///
    /// # Errors
    /// A text for the developer naming the first file that is missing or differs.
    ///
    /// # Cost
    /// Reads every file once: about a minute for the archives of the library.
    pub fn verify(&self, data: &Path) -> Result<(), String> {
        for file in self.files() {
            let path = data.join(&file.path);
            let mut reader = File::open(&path).map_err(|e| format!("cannot open {}: {e}", path.display()))?;
            let mut hasher = Sha256::new();
            let mut buffer = vec![0; CHECKSUM_BUFFER];
            loop {
                let n = reader
                    .read(&mut buffer)
                    .map_err(|e| format!("cannot read {}: {e}", path.display()))?;
                if n == 0 {
                    break;
                }
                hasher.update(&buffer[..n]);
            }
            let digest = hex(&hasher.finalize());
            if digest != file.sha256 {
                return Err(format!(
                    "{} has the checksum {digest} instead of {}",
                    path.display(),
                    file.sha256
                ));
            }
        }
        Ok(())
    }
}

/// One opened archive with its declared entry root. Byte reads and missing-record handling are shared by the
/// program, reference and metadata readers, so that selecting an original source never guesses an archive layout.
/// Invariant: `root` identifies the directory containing the chunk directories. Established by `open`.
struct LibraryArchive {
    archive: ZipArchive<BufReader<File>>,
    root: String,
}

impl LibraryArchive {
    /// Opens the archive, using its manifest root or the standard layout of this input kind.
    fn open(file: &LibraryFile, data: &Path, default_root: &str) -> Result<Self, String> {
        let path = data.join(&file.path);
        let reader = File::open(&path).map_err(|e| format!("cannot open {}: {e}", path.display()))?;
        let archive =
            ZipArchive::new(BufReader::new(reader)).map_err(|e| format!("cannot read {}: {e}", path.display()))?;
        Ok(Self {
            archive,
            root: file.root.as_deref().unwrap_or(default_root).to_string(),
        })
    }

    /// Reads one entry; a missing record is distinct from an archive or read error.
    fn bytes(&mut self, id: &str, extension: &str) -> Result<Option<Vec<u8>>, String> {
        let path = format!("{}/{}/{id}.{extension}", self.root, chunk(id));
        let mut entry = match self.archive.by_name(&path) {
            Ok(entry) => entry,
            Err(zip::result::ZipError::FileNotFound) => return Ok(None),
            Err(e) => return Err(format!("cannot open {path}: {e}")),
        };
        let mut bytes = Vec::new();
        entry
            .read_to_end(&mut bytes)
            .map_err(|e| format!("cannot read {path}: {e}"))?;
        Ok(Some(bytes))
    }

    /// Reads UTF-8 text without copying the byte buffer; invalid text remains a read error.
    fn text(&mut self, id: &str, extension: &str) -> Result<Option<String>, String> {
        self.bytes(id, extension)?
            .map(|bytes| String::from_utf8(bytes).map_err(|e| format!("invalid text for {id}: {e}")))
            .transpose()
    }
}

/// The archives of the library opened for reading the parts. Entries use their manifest's archive roots and the
/// library's chunked identifiers; absent optional metadata stays distinct from a missing record in a declared source.
/// Established by [`Library::open`].
pub struct Library {
    programs: LibraryArchive,
    references: LibraryArchive,
    sketches: Option<LibraryArchive>,
    ids: Vec<String>,
}

impl Library {
    /// Opens the files of `manifest` in the directory `data`.
    ///
    /// # Errors
    /// A text for the developer if a file cannot be opened or read.
    ///
    /// # Cost
    /// Reads the directories of the archives and the list of parts: a few hundred milliseconds.
    pub fn open(manifest: &LibraryManifest, data: &Path) -> Result<Library, String> {
        let unique = data.join(&manifest.unique.path);
        let text = fs::read_to_string(&unique).map_err(|e| format!("cannot read {}: {e}", unique.display()))?;
        let mut ids: Vec<String> =
            serde_json::from_str(&text).map_err(|e| format!("{} is no list of ids: {e}", unique.display()))?;
        ids.sort();
        Ok(Library {
            programs: LibraryArchive::open(&manifest.programs, data, "featurescript_fp")?,
            references: LibraryArchive::open(&manifest.references, data, "step")?,
            sketches: manifest
                .sketches
                .as_ref()
                .map(|file| LibraryArchive::open(file, data, "sketch_raw"))
                .transpose()?,
            ids,
        })
    }

    /// The ids of the parts without duplicates, sorted.
    pub fn ids(&self) -> &[String] {
        &self.ids
    }

    /// The program of the part `id`.
    ///
    /// # Errors
    /// A text for the developer if the archive has no such program or it is no text.
    pub fn program(&mut self, id: &str) -> Result<String, String> {
        self.programs.text(id, "txt")?.ok_or_else(|| format!("no program {id}"))
    }

    /// The original sketch metadata of `id`, or none when the manifest declares no source archive. A missing
    /// record is an empty source: queries requiring an omitted direction are then explicitly unsupported.
    ///
    /// # Preconditions
    /// `id` is an identifier of the library.
    ///
    /// # Errors
    /// A text for the developer if a record cannot be read or its JSON is invalid.
    ///
    /// # Cost
    /// Reads and deserializes the metadata of one model, with one allocation per source primitive.
    pub fn sketches(&mut self, id: &str) -> Result<Option<SketchSources>, String> {
        let Some(archive) = self.sketches.as_mut() else {
            return Ok(None);
        };
        match archive.text(id, "json")? {
            Some(text) => SketchSources::read(&text).map(Some),
            None => Ok(Some(SketchSources::default())),
        }
    }

    /// The STEP file of the part `id`.
    ///
    /// # Errors
    /// A text for the developer if the archive has no such file.
    pub fn reference(&mut self, id: &str) -> Result<Vec<u8>, String> {
        self.references
            .bytes(id, "step")?
            .ok_or_else(|| format!("no reference {id}"))
    }
}

/// The number of leading digits of the id of a part that name its chunk: the data set groups its parts in directories
/// by them, e.g. `0085` for `00850215`. Given by the layout of the data set.
pub const CHUNK_DIGITS: usize = 4;

/// The chunk of a part: the first [`CHUNK_DIGITS`] digits of its id, as the archives group the parts; an id that short
/// or shorter is its own chunk.
pub fn chunk(id: &str) -> &str {
    id.get(..CHUNK_DIGITS).unwrap_or(id)
}

/// How the build of a part of the library ended.
///
/// Additions to the documented outcomes: `Invalid` (built, but a body fails the full check, which the documentation
/// counts under the validity every built part must have) and `ReferenceFailed` (built and valid, but the reference
/// cannot be read or measured, so the part cannot be judged).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "outcome")]
pub enum LibraryOutcome {
    /// The translator does not know an operation, an option or an entity; does not count into the quota.
    Unsupported {
        /// What is missing, e.g. `fillet`.
        reason: String,
    },
    /// The translator knows every operation but fails at a query or at the program: an error of the translator or
    /// of the naming.
    TranslationFailed {
        /// Why.
        reason: String,
    },
    /// A feature fails. Because the part builds in CADFS, an error of the kernel, unless the kernel
    /// rejects on purpose what the other kernel allows.
    FeatureFailed {
        /// The index of the feature.
        feature: u32,
        /// The text of its name.
        name: String,
        /// The code of the error.
        error: String,
    },
    /// A bug of the kernel, with a reproduction file.
    Bug {
        /// The index of the feature.
        feature: u32,
        /// The text of its name.
        name: String,
        /// The code of the bug.
        kind: String,
    },
    /// Built, but a body fails the full check or cannot be measured.
    Invalid {
        /// The first violation.
        reason: String,
    },
    /// Built and valid, but the reference cannot be read or measured.
    ReferenceFailed {
        /// Why.
        reason: String,
    },
    /// Built and valid, but too far from the reference.
    Built {
        /// The first difference.
        reason: String,
    },
    /// Built, valid and within the tolerances of the reference.
    Correct,
    /// A stage of the part (a feature, or the comparison with the reference) took longer than
    /// [`FEATURE_TIMEOUT_SECONDS`].
    Timeout,
    /// The process ended without a result, or the build panicked outside the boundary of a feature.
    Crash {
        /// What is known.
        reason: String,
    },
}

impl LibraryOutcome {
    /// The name of the variant, for counting.
    pub fn kind(&self) -> &'static str {
        match self {
            LibraryOutcome::Unsupported { .. } => "Unsupported",
            LibraryOutcome::TranslationFailed { .. } => "TranslationFailed",
            LibraryOutcome::FeatureFailed { .. } => "FeatureFailed",
            LibraryOutcome::Bug { .. } => "Bug",
            LibraryOutcome::Invalid { .. } => "Invalid",
            LibraryOutcome::ReferenceFailed { .. } => "ReferenceFailed",
            LibraryOutcome::Built { .. } => "Built",
            LibraryOutcome::Correct => "Correct",
            LibraryOutcome::Timeout => "Timeout",
            LibraryOutcome::Crash { .. } => "Crash",
        }
    }
}

/// The result of one part.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LibraryResult {
    /// The id of the part in the data set.
    pub id: String,
    /// How it ended.
    #[serde(flatten)]
    pub outcome: LibraryOutcome,
    /// The time of the translation with its regenerations and of the comparison, in milliseconds. Not part of the
    /// judgement: it is measured on whatever machine runs the library.
    pub time: f64,
}

/// A stage of building a part of the library, reported when it begins: for a timeout per stage.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BuildStage {
    /// The feature with this index in the part: its queries, its sketch and its regeneration.
    Feature(usize),
    /// The check of the part and its comparison with the reference, which is read and measured.
    Comparison,
    /// A step of the audit of the shape: a direction of the distance, or the areas.
    Audit,
}

/// Builds the part `id` from `program`, checks it and compares it with the STEP `reference`; the reproduction files
/// of bugs go to the directory `bugs`. Panics outside the boundary of a feature (in the translator, the reading of
/// the reference or the measuring) are caught and become the outcome. `started` gets every stage when it begins.
/// With `sketches`, omitted circle directions are restored before resolving queries.
///
/// # Preconditions
/// `reference` describes the same input version as `program` and `sketches`: original metadata is paired with an
/// original reference, or neither is used for an audit of processed programs.
///
/// # Cost
/// The translation with one regeneration per feature, the full check and the mass properties of every body of the
/// part and of the reference.
pub fn build(
    id: &str,
    program: &str,
    sketches: Option<&SketchSources>,
    reference: &[u8],
    bugs: &Path,
    fonts: &dyn FontSource,
    started: &mut dyn FnMut(BuildStage),
) -> LibraryResult {
    let start = Instant::now();
    let outcome = match catch_unwind(AssertUnwindSafe(|| {
        outcome(id, program, sketches, reference, bugs, fonts, started)
    })) {
        Ok(outcome) => outcome,
        Err(panic) => LibraryOutcome::Crash {
            reason: format!("panic: {}", panic_text(panic.as_ref())),
        },
    };
    LibraryResult {
        id: id.to_string(),
        outcome,
        time: start.elapsed().as_secs_f64() * MILLIS_PER_SECOND,
    }
}

/// Milliseconds per second. A unit conversion.
pub(crate) const MILLIS_PER_SECOND: f64 = 1e3;

/// The text of a panic, if it carries one: the message of an abort of the language, or of a bug raised outside the
/// boundary of a feature (e.g. while the reference is read or a body measured) its kind, the first line of its detail
/// and the place where it was raised.
pub fn panic_text(panic: &(dyn std::any::Any + Send)) -> String {
    if let Some(bug) = panic.downcast_ref::<pm_errors::BugPayload>() {
        let mut lines = bug.detail.lines();
        let (what, place) = (lines.next().unwrap_or_default(), lines.next().unwrap_or_default());
        return format!("bug {}: {what} {place}", bug.kind.name());
    }
    match pm_errors::Bug::message(panic) {
        Some(s) => s.to_string(),
        None => "without a message".to_string(),
    }
}

/// A part built and valid with its reference read: what the comparison and the audit look at.
pub(crate) struct Compared {
    /// The part.
    pub(crate) translation: Translation,
    /// The measured solids of the part, the bodies of its state in their order.
    pub(crate) ours: Vec<Measured>,
    /// The world of the reference.
    pub(crate) reference: World,
    /// The bodies of the reference, in the order of the file.
    pub(crate) reference_bodies: Vec<BodyId>,
    /// The measured solids of the reference, in the order of `reference_bodies`.
    pub(crate) theirs: Vec<Measured>,
}

fn outcome(
    id: &str,
    program: &str,
    sketches: Option<&SketchSources>,
    reference: &[u8],
    bugs: &Path,
    fonts: &dyn FontSource,
    started: &mut dyn FnMut(BuildStage),
) -> LibraryOutcome {
    match compared(id, program, sketches, reference, bugs, fonts, started) {
        Ok(compared) => compared.outcome(),
        Err(outcome) => outcome,
    }
}

impl Compared {
    /// Whether the part has the figures of its reference.
    pub(crate) fn outcome(&self) -> LibraryOutcome {
        match difference(&self.ours, &self.theirs) {
            Some(reason) => LibraryOutcome::Built { reason },
            None => LibraryOutcome::Correct,
        }
    }
}

/// The part built from `program`, checked in full and measured, and its `reference` read and measured.
///
/// # Errors
/// The outcome of a part that does not get that far.
pub(crate) fn compared(
    id: &str,
    program: &str,
    sketches: Option<&SketchSources>,
    reference: &[u8],
    bugs: &Path,
    fonts: &dyn FontSource,
    started: &mut dyn FnMut(BuildStage),
) -> Result<Compared, LibraryOutcome> {
    let sink = Arc::new(BugFiles::new(bugs.to_path_buf(), id.to_string()));
    let translator = FeatureScriptTranslator { fonts };
    let translation =
        match translator.translate_with_sketches(program, sketches, sink, &mut |f| started(BuildStage::Feature(f))) {
            Ok(translation) => translation,
            Err(TranslationError::Unsupported(reason)) => return Err(LibraryOutcome::Unsupported { reason }),
            Err(TranslationError::Query(reason) | TranslationError::Syntax(reason)) => {
                return Err(LibraryOutcome::TranslationFailed { reason });
            }
        };
    if let Err(failure) = &translation.result {
        return Err(failed(failure));
    }
    started(BuildStage::Comparison);
    let state = translation.part.current();
    let mut ours: Vec<Measured> = Vec::new();
    for &b in state.bodies() {
        let body = state.world().body(b);
        if let Some(error) = state.world().deep_check(Some(b)).first() {
            return Err(LibraryOutcome::Invalid {
                reason: format!("{}: {error:?}", body.name().to_text()),
            });
        }
        // A body that passes the full check can still abort its measuring, e.g. a shell facing inwards, whose volume
        // is negative: the part is invalid, not the run crashed.
        match catch_unwind(AssertUnwindSafe(|| measured(body))) {
            Ok(Ok(solid)) => ours.push(solid),
            Ok(Err(f)) => return Err(LibraryOutcome::Invalid { reason: f.reason }),
            Err(panic) => {
                return Err(LibraryOutcome::Invalid {
                    reason: format!("{}: {}", body.name().to_text(), panic_text(panic.as_ref())),
                });
            }
        }
    }
    let read = match catch_unwind(AssertUnwindSafe(|| read_reference(reference))) {
        Ok(Ok(read)) => read,
        Ok(Err(reason)) => return Err(LibraryOutcome::ReferenceFailed { reason }),
        Err(panic) => {
            return Err(LibraryOutcome::ReferenceFailed {
                reason: format!("panic: {}", panic_text(panic.as_ref())),
            });
        }
    };
    let (reference, reference_bodies, theirs) = read;
    Ok(Compared {
        translation,
        ours,
        reference,
        reference_bodies,
        theirs,
    })
}

/// The outcome of a feature that failed.
fn failed(failure: &FeatureFailure) -> LibraryOutcome {
    let FailedFeature {
        feature,
        name,
        code,
        bug,
    } = FailedFeature::of(failure);
    if bug {
        LibraryOutcome::Bug {
            feature,
            name,
            kind: code,
        }
    } else {
        LibraryOutcome::FeatureFailed {
            feature,
            name,
            error: code,
        }
    }
}

/// The bound of the local tolerances of a reference: the minimum size of features at the largest local tolerance,
/// `MIN_FEATURE_FACTOR` · `MAX_LOCAL_TOL` = 10⁻² mm, which the import also lets a curve of a file lie off an
/// intersection and the audit lets the shapes differ. A reference is only measured, and a file that we do not read is
/// no defect of the data as long as its geometry is right.
const REFERENCE_TOLERANCE_BOUND: f64 = MIN_FEATURE_FACTOR * MAX_LOCAL_TOL;

/// The world of the STEP file with its solids and sheets, and the bodies measured. The file is read with its tolerances up to
/// [`REFERENCE_TOLERANCE_BOUND`]. A solid whose mean thickness 2·V / A lies within the linear resolution of 0 is a
/// sliver, the remains of a broken export, and the reference fails.
///
/// # Errors
/// A text for the developer if the file cannot be read, a body fails the full check or cannot be measured, or a solid
/// is a sliver.
fn read_reference(reference: &[u8]) -> Result<(World, Vec<BodyId>, Vec<Measured>), String> {
    let mut world = World::with_tolerance_bound(REFERENCE_TOLERANCE_BOUND);
    let bodies = read_step(reference, &mut world, reference_name).map_err(|e| format!("{e:?}"))?;
    if let Some(error) = world.deep_check(None).first() {
        return Err(format!("invalid: {error:?}"));
    }
    let solids = bodies
        .iter()
        .map(|&b| measured(world.body(b)).map_err(|f| f.reason))
        .collect::<Result<Vec<Measured>, String>>()?;
    for s in solids.iter().filter(|s| s.figures.solid) {
        let (volume, area) = (s.figures.volume, s.figures.area);
        match classify(2.0 * volume / area, LINEAR_RESOLUTION) {
            Comparison::Less | Comparison::Within => {
                return Err(format!(
                    "a sliver of volume {volume} and area {area}, thinner than the linear resolution"
                ));
            }
            Comparison::Greater => {}
        }
    }
    Ok((world, bodies, solids))
}

/// The measurements of a STEP reference used for an external kernel comparison.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ReferenceMetrics {
    /// Number of solid and sheet bodies in the file.
    pub bodies: usize,
    /// Number of solid bodies in the file.
    pub solid_bodies: usize,
    /// Number of sheet bodies in the file.
    pub sheet_bodies: usize,
    /// Number of faces over all bodies.
    pub faces: u32,
    /// Total volume of the solid bodies, in mm³.
    pub volume_mm3: f64,
    /// Total face area of all bodies, in mm².
    pub area_mm2: f64,
}

/// Reads a STEP reference and measures its topology, volume and face area with the library's import and analysis.
///
/// # Errors
/// A text for the developer if the file cannot be read, a body fails the full check or cannot be measured, or a solid
/// is a sliver.
///
/// # Cost
/// The import, full check and mass properties of every body of the file.
pub fn measure_reference(reference: &[u8]) -> Result<ReferenceMetrics, String> {
    let (_, _, measured) = read_reference(reference)?;
    Ok(ReferenceMetrics {
        bodies: measured.len(),
        solid_bodies: measured.iter().filter(|body| body.figures.solid).count(),
        sheet_bodies: measured.iter().filter(|body| !body.figures.solid).count(),
        faces: measured.iter().map(|body| body.figures.faces).sum(),
        volume_mm3: measured.iter().map(|body| body.figures.volume).sum(),
        area_mm2: measured.iter().map(|body| body.figures.area).sum(),
    })
}

/// A body as the comparison measures it: the figures of the part tests and its area sensitivity, which sets the
/// tolerance of its area against a shape known only within a distance.
///
/// Invariant: `sensitivity` ≥ 0. Established by [`measured`].
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Measured {
    /// Count, volume, area, centroid and box.
    pub(crate) figures: BodySnapshot,
    /// How fast its area changes when its boundary moves, in mm ([`AnalysisBodyRef::area_sensitivity`]).
    pub(crate) sensitivity: f64,
}

/// The accuracy of the area sensitivity of a body: a hundredth of it, and no finer than a hundredth of the diagonal of
/// its box. It only scales a tolerance, which needs no more than two digits, whatever the size of the sensitivity: a
/// solid has one of a few times its size (a cube of diagonal L about 5·L, a ball of diagonal L about 7·L), the
/// extrusion of a spline that winds back and forth one of many times its size. The bound by the diagonal keeps faces
/// that are flat but for the rounding of their curvature from chasing it.
const SENSITIVITY_ACCURACY: f64 = 1e-2;

/// The figures ([`figures`]) and the area sensitivity of `body`.
///
/// # Errors
/// Those of [`figures`]; a failure if the sensitivity does not converge.
pub(crate) fn measured(body: BodyRef<'_>) -> Result<Measured, TestFailure> {
    let figures = figures(body)?;
    let size = Vec3::from(figures.max).dist(Vec3::from(figures.min));
    let sensitivity = body
        .area_sensitivity(QuadratureTarget::relative_or_absolute(
            SENSITIVITY_ACCURACY,
            SENSITIVITY_ACCURACY * size,
        ))
        .map_err(|_| failure(format!("{}: the area sensitivity does not converge", figures.name)))?;
    Ok(Measured { figures, sensitivity })
}

/// The name of an object of a reference file, which no feature reads: a twin of its kind under `Import 1`, keyed by
/// its index in the file, so that every object has a name of its own, as the full check requires.
pub(crate) fn reference_name(cell: ImportCell) -> Option<Name> {
    let feature = Name::numbered(None, Token::Import, 1);
    let (role, index) = match cell {
        ImportCell::Body(i) => (Token::Body, i),
        ImportCell::Face(i) => (Token::Face, i),
        ImportCell::Edge(i) => (Token::SideEdge, i),
        ImportCell::Vertex(i) => (Token::Corner, i),
    };
    let key = Key {
        evidence: Evidence::Stored(vec![
            u32::try_from(index).expect("fewer objects in a file than u32 counts"),
        ]),
        rank: NO_RANK,
        ambiguous: false,
    };
    let base = Name::created(feature.clone(), role, vec![]);
    Some(Name::linked(base, Link::new(LinkKind::Twin, feature, key, None)))
}

/// The first difference between our bodies and those of the reference: the number of solids and of sheets, then per
/// solid of the reference its volume, area and centroid as expectations on one of our solids, and per sheet its area
/// and place (the centre of its box) on one of our sheets, with the tolerances of the part tests
/// ([`paired_difference`]). Empty if there is none. A reference that repeats all its solids is taken with the
/// repetition undone (see [`unrepeated`]).
fn difference(ours: &[Measured], theirs: &[Measured]) -> Option<String> {
    let (solids, sheets): (Vec<&Measured>, Vec<&Measured>) = ours.iter().partition(|b| b.figures.solid);
    let (their_solids, their_sheets): (Vec<Measured>, Vec<Measured>) =
        theirs.iter().cloned().partition(|b| b.figures.solid);
    let their_solids: Vec<&Measured> = unrepeated(&their_solids, solids.len())
        .into_iter()
        .map(|i| &their_solids[i])
        .collect();
    if solids.len() != their_solids.len() || sheets.len() != their_sheets.len() {
        return Some(format!(
            "{} bodies ({} solids) instead of {} bodies ({} solids)",
            ours.len(),
            solids.len(),
            their_solids.len() + their_sheets.len(),
            their_solids.len()
        ));
    }
    paired_difference(solids, their_solids).or_else(|| paired_difference(sheets, their_sheets.iter().collect()))
}

/// The first difference between `ours` and `theirs`, bodies of one kind as many on each side: each of theirs paired
/// with the first free one of ours that has its figures, otherwise with the nearest by centroid, whose difference is
/// reported. Empty if there is none.
fn paired_difference(ours: Vec<&Measured>, theirs: Vec<&Measured>) -> Option<String> {
    let mut free = ours;
    for reference in theirs {
        let at = Vec3::from(reference.figures.centroid);
        let matching = free.iter().position(|b| figure_difference(b, reference).is_none());
        let index = match matching {
            Some(i) => i,
            None => {
                free.iter()
                    .enumerate()
                    .map(|(i, b)| (i, Vec3::from(b.figures.centroid).dist(at)))
                    .min_by(|a, b| {
                        compare_exact(
                            a.1,
                            b.1,
                            "the nearest of the candidate bodies: a tie takes the first, and the figures decide after",
                        )
                    })?
                    .0
            }
        };
        let body = free.remove(index);
        if let Some(reason) = figure_difference(body, reference) {
            return Some(reason);
        }
    }
    None
}

/// The first of the volume, the area and the centroid (of a sheet the place, [`sheet_place_difference`]) of
/// `reference` that `body` misses; none if `body` has the figures of `reference`. The volume and the centroid as the expectations of the part tests on `body` with their
/// tolerances, the area with the tolerance of the part tests plus [`SHAPE_DISTANCE`] times the area sensitivity of
/// `body`.
pub(crate) fn figure_difference(body: &Measured, reference: &Measured) -> Option<String> {
    let name = body.figures.name.clone();
    let volume = Expectation::Volume {
        body: name.clone(),
        volume: reference.figures.volume,
    };
    let centroid = Expectation::Centroid {
        body: name,
        centroid: reference.figures.centroid,
    };
    // A sheet has no centroid: its place is the centre of its box, which the reference gives the same way.
    let place = || {
        if body.figures.solid {
            violation(&centroid, &body.figures)
        } else {
            sheet_place_difference(body, reference)
        }
    };
    violation(&volume, &body.figures)
        .or_else(|| area_difference(body, reference.figures.area))
        .or_else(place)
}

/// Why the sheet `body` misses the place of the sheet `reference`, the centre of its box, with the tolerance of a
/// centroid ([`PLACE_TOLERANCE`] of the diagonal of the box of `body`); none if it has it.
fn sheet_place_difference(body: &Measured, reference: &Measured) -> Option<String> {
    let diagonal = Vec3::from(body.figures.max).dist(Vec3::from(body.figures.min));
    (!within_reach(
        body.figures.centroid,
        reference.figures.centroid,
        diagonal,
        PLACE_TOLERANCE,
    ))
    .then(|| {
        format!(
            "place {:?} instead of {:?} (tolerance {PLACE_TOLERANCE} of the diagonal {diagonal})",
            body.figures.centroid, reference.figures.centroid
        )
    })
}

/// Why `body` misses the area `area`, with the tolerance of [`figure_difference`]; none if it has it.
fn area_difference(body: &Measured, area: f64) -> Option<String> {
    let tolerance = area_tolerance(area, body.sensitivity);
    let deviation = (body.figures.area - area).abs();
    (compare_exact(
        deviation,
        tolerance,
        "a deviation against the tolerance of the comparison: the tolerance is the decision, a deviation at it meets it",
    ) == Ordering::Greater)
        .then(|| format!("area {} instead of {area} (tolerance {tolerance})", body.figures.area))
}

/// The tolerance of an area `area` of a shape with the area sensitivity `sensitivity`, against a shape known only
/// within [`SHAPE_DISTANCE`] (see [`figure_difference`]).
pub(crate) fn area_tolerance(area: f64, sensitivity: f64) -> f64 {
    AREA_TOLERANCE * area + SHAPE_DISTANCE * sensitivity
}

/// The indices of the solids of a reference with a repetition of all of them undone: if the reference has k times as
/// many solids as `ours` (k > 1), and every solid occurs a multiple of k times in the same place, each occurs a k-th as
/// often; otherwise the solids as they are. Solids are the same if they have the same figures ([`figure_difference`])
/// and the same box. A solid the program builds twice in the same place is in our part twice too, which the k-th
/// keeps.
///
/// # Cost
/// O(n²) comparisons of figures for n solids of the reference; references have at most a few hundred.
pub(crate) fn unrepeated(theirs: &[Measured], ours: usize) -> Vec<usize> {
    let all = || (0..theirs.len()).collect();
    if ours == 0 || theirs.len() <= ours || !theirs.len().is_multiple_of(ours) {
        return all();
    }
    let k = theirs.len() / ours;
    let same = |a: &Measured, b: &Measured| {
        figure_difference(a, b).is_none()
            && Vec3::from(a.figures.min).coincides(Vec3::from(b.figures.min), box_tolerance(&a.figures))
            && Vec3::from(a.figures.max).coincides(Vec3::from(b.figures.max), box_tolerance(&a.figures))
    };
    let mut classes: Vec<(usize, usize)> = Vec::new();
    for (i, t) in theirs.iter().enumerate() {
        match classes.iter_mut().find(|(first, _)| same(&theirs[*first], t)) {
            Some((_, count)) => *count += 1,
            None => classes.push((i, 1)),
        }
    }
    if classes.iter().any(|&(_, count)| count % k != 0) {
        return all();
    }
    classes
        .into_iter()
        .flat_map(|(first, count)| std::iter::repeat_n(first, count / k))
        .collect()
}

/// How far the corners of the boxes of two copies of a solid may lie apart: the tolerance of a place of the part
/// tests, its share of the diagonal of the box. The boxes are conservative and computed from the same geometry, so
/// copies agree far closer.
fn box_tolerance(b: &BodySnapshot) -> f64 {
    PLACE_TOLERANCE * Vec3::from(b.max).dist(Vec3::from(b.min))
}

/// The number of entries in each list of the report: the most frequent reasons, the slowest parts.
const REPORT_TOP: usize = 15;

/// The report of a run as Markdown: the number of parts per outcome, the quota of `Correct` among the supported
/// parts, the regressions (`Correct` in `previous`, not any more) and improvements, the most frequent reasons per
/// outcome (the reasons of `Unsupported` in the order in which new features help most parts), and the slowest parts.
/// Reasons are grouped by their text up to the first colon or digit, so that names and numbers do not split a group.
///
/// # Cost
/// O(results · log results).
pub fn report(results: &[LibraryResult], previous: &[LibraryResult]) -> String {
    use std::collections::BTreeMap;
    use std::fmt::Write;
    let mut out = String::new();
    let mut counts: BTreeMap<&str, usize> = BTreeMap::new();
    for r in results {
        *counts.entry(r.outcome.kind()).or_default() += 1;
    }
    let count = |kind: &str| counts.get(kind).copied().unwrap_or(0);
    let supported = results.len() - count("Unsupported");
    let _ = writeln!(out, "# Library\n\n{} parts, {supported} supported.\n", results.len());
    let _ = writeln!(out, "| Outcome | Parts |\n|---|---|");
    for (kind, n) in &counts {
        let _ = writeln!(out, "| {kind} | {n} |");
    }
    if supported > 0 {
        let quota = 100.0 * count("Correct") as f64 / supported as f64;
        let _ = writeln!(out, "\nCorrect among the supported parts: {quota:.1} %.");
    }
    let before: BTreeMap<&str, &LibraryOutcome> = previous.iter().map(|r| (r.id.as_str(), &r.outcome)).collect();
    let mut regressions = Vec::new();
    let mut improvements = Vec::new();
    for r in results {
        match before.get(r.id.as_str()) {
            Some(LibraryOutcome::Correct) if r.outcome != LibraryOutcome::Correct => regressions.push(r),
            Some(old) if **old != LibraryOutcome::Correct && r.outcome == LibraryOutcome::Correct => {
                improvements.push(r)
            }
            _ => {}
        }
    }
    let _ = writeln!(out, "\n## Regressions\n");
    for r in &regressions {
        let _ = writeln!(out, "- {}: {}", r.id, describe(&r.outcome));
    }
    let _ = writeln!(
        out,
        "\n{} regressions, {} improvements.",
        regressions.len(),
        improvements.len()
    );
    for kind in [
        "Unsupported",
        "TranslationFailed",
        "FeatureFailed",
        "Bug",
        "Invalid",
        "ReferenceFailed",
        "Built",
        "Crash",
    ] {
        let mut reasons: BTreeMap<String, (usize, &str)> = BTreeMap::new();
        for r in results.iter().filter(|r| r.outcome.kind() == kind) {
            let entry = reasons.entry(group(&describe(&r.outcome))).or_insert((0, &r.id));
            entry.0 += 1;
        }
        if reasons.is_empty() {
            continue;
        }
        let mut sorted: Vec<(String, (usize, &str))> = reasons.into_iter().collect();
        sorted.sort_by(|a, b| b.1.0.cmp(&a.1.0).then_with(|| a.0.cmp(&b.0)));
        let _ = writeln!(out, "\n## {kind}\n\n| Parts | Reason | Example |\n|---|---|---|");
        for (reason, (n, example)) in sorted.iter().take(REPORT_TOP) {
            let _ = writeln!(out, "| {n} | {} | {example} |", reason.replace('|', "\\|"));
        }
    }
    let mut slowest: Vec<&LibraryResult> = results.iter().collect();
    slowest.sort_by(|a, b| {
        compare_exact(
            b.time,
            a.time,
            "measured times sorted for a report, exactly: an order with a tolerance would not be transitive",
        )
        .then_with(|| a.id.cmp(&b.id))
    });
    let _ = writeln!(
        out,
        "\n## Slowest parts\n\n| Part | Time (ms) | Outcome |\n|---|---|---|"
    );
    for r in slowest.iter().take(REPORT_TOP) {
        let _ = writeln!(out, "| {} | {:.0} | {} |", r.id, r.time, r.outcome.kind());
    }
    out
}

/// The reason of an outcome as one line.
fn describe(outcome: &LibraryOutcome) -> String {
    match outcome {
        LibraryOutcome::Unsupported { reason }
        | LibraryOutcome::TranslationFailed { reason }
        | LibraryOutcome::Invalid { reason }
        | LibraryOutcome::ReferenceFailed { reason }
        | LibraryOutcome::Built { reason }
        | LibraryOutcome::Crash { reason } => reason.clone(),
        LibraryOutcome::FeatureFailed { name, error, .. } => format!("{} {error}", feature_kind(name)),
        LibraryOutcome::Bug { name, kind, .. } => format!("{} {kind}", feature_kind(name)),
        LibraryOutcome::Correct | LibraryOutcome::Timeout => outcome.kind().to_string(),
    }
}

/// The kind of a feature from the text of its name, e.g. `Extrude` from `Extrude 3`.
fn feature_kind(name: &str) -> &str {
    name.split(' ').next().unwrap_or(name)
}

/// A reason up to its first colon or digit, trimmed: the group it is counted in.
fn group(reason: &str) -> String {
    let end = reason
        .find(|c: char| c == ':' || c.is_ascii_digit())
        .unwrap_or(reason.len());
    let head = reason[..end].trim();
    if head.is_empty() {
        reason.to_string()
    } else {
        head.to_string()
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    fn body(name: &str, volume: f64, area: f64, centroid: [f64; 3]) -> Measured {
        let figures = BodySnapshot {
            name: name.to_string(),
            solid: true,
            shells: 1,
            faces: 6,
            edges: 12,
            vertices: 8,
            genus: 0,
            volume,
            area,
            centroid,
            min: [0.0; 3],
            max: [10.0; 3],
            face_names: vec![],
        };
        Measured {
            figures,
            sensitivity: 0.0,
        }
    }

    /// A program of a rectangle of 20 × 10 on Top extruded by `depth` mm, the extrude written with `options`.
    pub(crate) fn block(depth: f64, options: &str) -> String {
        let line = |e: &str, (x0, y0): (f64, f64), (x1, y1): (f64, f64)| {
            format!(
                "skLineSegment(sketch, \"{e}\", \
                 {{\"start\": v({x0:?}, {y0:?}) * mm, \"end\": v({x1:?}, {y1:?}) * mm}});\n"
            )
        };
        let corners = [(0.0, 0.0), (20.0, 0.0), (20.0, 10.0), (0.0, 10.0)];
        let lines: String = (0..4)
            .map(|i| line(&format!("E{i}"), corners[i], corners[(i + 1) % 4]))
            .collect();
        format!(
            "precondition{{}}\n{{\n\
             var sketch = newSketch(context, id + \"F0\", \
             {{\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])}});\n{lines}skSolve(sketch);\n\
             extrude(context, id + \"F1\", {{\"entities\" : qUnion([qSketchRegion(id + \"F0\", false)]), \
             \"depth\" : {depth:?} * mm{options}}});\n}}"
        )
    }

    /// A box of 20 × 10 × 5 mm from the origin as a STEP file, the shape [`block`] builds with a depth of 5.
    pub(crate) const BOX: &[u8] = include_bytes!("../testdata/box-20x10x5.step");

    /// The box of [`BOX`] with its height of 5 mm reduced to 10⁻⁵ mm, the linear resolution: a sliver, as a broken
    /// export leaves it.
    fn sliver() -> Vec<u8> {
        let text = std::str::from_utf8(BOX).expect("the box is text");
        text.replace(",5.0));", ",0.00001));").into_bytes()
    }

    /// A fresh empty directory below the temporary directory of the system, unique per test and process.
    pub(crate) fn directory(test: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("pm-library-{test}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("the temporary directory can be created");
        dir
    }

    #[test]
    fn a_reference_is_measured_with_counts_volume_and_area() {
        let metrics = measure_reference(BOX).expect("the box reference is measured");
        assert_eq!(metrics.bodies, 1);
        assert_eq!(metrics.solid_bodies, 1);
        assert_eq!(metrics.sheet_bodies, 0);
        assert_eq!(metrics.faces, 6);
        const MEASUREMENT_TOLERANCE: f64 = 1e-9;
        assert!((metrics.volume_mm3 - 1000.0).abs() < MEASUREMENT_TOLERANCE);
        assert!((metrics.area_mm2 - 700.0).abs() < MEASUREMENT_TOLERANCE);
        assert!(measure_reference(b"no STEP").is_err());
    }

    #[test]
    fn a_part_is_correct_built_or_failed_by_how_it_compares_with_its_reference() {
        let bugs = directory("build");
        let outcome = |program: &str, reference: &[u8]| {
            build(
                "00010001",
                program,
                None,
                reference,
                &bugs,
                &pm_font::NoFonts,
                &mut |_| {},
            )
            .outcome
        };
        assert_eq!(outcome(&block(5.0, ""), BOX), LibraryOutcome::Correct);
        assert!(
            matches!(outcome(&block(6.0, ""), BOX), LibraryOutcome::Built { reason } if reason.starts_with("volume")),
            "a box too high"
        );
        assert!(matches!(
            outcome(&block(5.0, ""), b"no STEP"),
            LibraryOutcome::ReferenceFailed { .. }
        ));
        assert!(
            matches!(
                outcome(&block(5.0, ""), &sliver()),
                LibraryOutcome::ReferenceFailed { reason } if reason.starts_with("a sliver of volume")
            ),
            "a broken export"
        );
        assert_eq!(
            outcome(&block(0.0, ""), BOX),
            LibraryOutcome::FeatureFailed {
                feature: 1,
                name: "Extrude 1".to_string(),
                error: "Parameter.LengthNotPositive".to_string(),
            }
        );
        assert!(matches!(
            outcome(&block(5.0, ", \"symmetric\" : true, \"endBound\" : BoundingType.UP_TO_NEXT"), BOX),
            LibraryOutcome::Unsupported { reason } if reason == "extrude symmetric up to an object"
        ));
        let unknown = block(5.0, "").replace("qSketchRegion(id + \"F0\"", "qSketchRegion(id + \"F7\"");
        assert_eq!(
            outcome(&unknown, BOX),
            LibraryOutcome::TranslationFailed {
                reason: "a region: qUnion".to_string()
            }
        );
        let mut stages = Vec::new();
        let result = build(
            "00010001",
            &block(5.0, ""),
            None,
            BOX,
            &bugs,
            &pm_font::NoFonts,
            &mut |stage| stages.push(stage),
        );
        assert_eq!(result.id, "00010001");
        assert!(result.time >= 0.0);
        assert_eq!(
            stages,
            [BuildStage::Feature(0), BuildStage::Feature(1), BuildStage::Comparison],
            "the sketch, the extrude, the comparison"
        );
        let mut stages = Vec::new();
        build(
            "00010001",
            &block(0.0, ""),
            None,
            BOX,
            &bugs,
            &pm_font::NoFonts,
            &mut |stage| stages.push(stage),
        );
        assert_eq!(
            stages,
            [BuildStage::Feature(0), BuildStage::Feature(1)],
            "no comparison after a failed feature"
        );
        let _ = fs::remove_dir_all(&bugs);
    }

    /// A zip archive at `path` with the files `(name, content)`, stored without compression.
    fn archive(path: &Path, files: &[(&str, &[u8])]) {
        use std::io::Write;
        let mut zip = zip::ZipWriter::new(File::create(path).expect("creates"));
        let options = zip::write::SimpleFileOptions::default().compression_method(zip::CompressionMethod::Stored);
        for (name, content) in files {
            zip.start_file(*name, options).expect("starts a file");
            zip.write_all(content).expect("writes");
        }
        zip.finish().expect("finishes");
    }

    /// The SHA-256 of `bytes` in hexadecimal, as the manifest writes it.
    fn sha256(bytes: &[u8]) -> String {
        Sha256::digest(bytes).iter().map(|b| format!("{b:02x}")).collect()
    }

    /// A data set in `data` of the parts `00010001` and `00020001` and its manifest.
    fn data_set(data: &Path) -> LibraryManifest {
        let program = block(5.0, "");
        archive(
            &data.join("programs.zip"),
            &[
                ("featurescript_fp/0001/00010001.txt", program.as_bytes()),
                ("featurescript_fp/0002/00020001.txt", b"no program"),
            ],
        );
        archive(&data.join("references.zip"), &[("step/0001/00010001.step", BOX)]);
        fs::write(data.join("unique.json"), r#"["00020001", "00010001"]"#).expect("writes");
        let file = |path: &str| LibraryFile {
            path: path.to_string(),
            sha256: sha256(&fs::read(data.join(path)).expect("reads")),
            root: None,
        };
        LibraryManifest {
            dataset: "owner/set".to_string(),
            revision: "abc".to_string(),
            programs: file("programs.zip"),
            references: file("references.zip"),
            unique: file("unique.json"),
            sketches: None,
        }
    }

    #[test]
    fn the_files_of_the_manifest_are_verified_by_their_checksums() {
        let data = directory("verify");
        let manifest = data_set(&data);
        assert_eq!(manifest.verify(&data), Ok(()));
        let mut changed = manifest.clone();
        changed.references.sha256 = sha256(b"other");
        let error = changed.verify(&data).expect_err("differs");
        assert!(error.contains("references.zip has the checksum"), "{error}");
        fs::remove_file(data.join("unique.json")).expect("removes");
        let error = manifest.verify(&data).expect_err("missing");
        assert!(error.starts_with("cannot open"), "{error}");
        let _ = fs::remove_dir_all(&data);
    }

    #[test]
    fn an_opened_library_reads_its_sorted_ids_programs_and_references() {
        let data = directory("open");
        let manifest = data_set(&data);
        let mut library = Library::open(&manifest, &data).expect("opens");
        assert_eq!(library.ids(), ["00010001", "00020001"]);
        assert_eq!(library.program("00010001"), Ok(block(5.0, "")));
        assert_eq!(library.reference("00010001"), Ok(BOX.to_vec()));
        assert!(
            library
                .program("00030001")
                .expect_err("missing")
                .starts_with("no program 00030001")
        );
        assert!(
            library
                .reference("00020001")
                .expect_err("missing")
                .starts_with("no reference 00020001")
        );
        fs::write(data.join("unique.json"), "{}").expect("writes");
        assert!(Library::open(&manifest, &data).is_err(), "no list of ids");
        fs::remove_file(data.join("programs.zip")).expect("removes");
        assert!(Library::open(&manifest, &data).is_err(), "no archive");
        let _ = fs::remove_dir_all(&data);
    }

    #[test]
    fn original_archives_use_their_declared_roots_and_missing_or_invalid_metadata_is_explicit() {
        let data = directory("original-sources");
        let mut manifest = data_set(&data);
        let mut flat = Library::open(&manifest, &data).expect("opens without metadata");
        assert!(flat.sketches("00010001").expect("no archive").is_none());
        archive(&data.join("references.zip"), &[("step_abc/0001/00010001.step", BOX)]);
        manifest.references.root = Some("step_abc".to_string());
        manifest.references.sha256 = sha256(&fs::read(data.join("references.zip")).expect("reference archive"));
        let metadata = br#"{"sketches":[{"entities":[{"sketchEntityType":"skCircle","isConstruction":false,
            "geometry":{"center2d":{"x":0.0,"y":0.0},"radius":0.001,"clockWise":true}}]}]}"#;
        archive(
            &data.join("sketches.zip"),
            &[
                ("original_sketches/0001/00010001.json", metadata),
                ("original_sketches/0002/00020001.json", b"not JSON"),
            ],
        );
        manifest.sketches = Some(LibraryFile {
            path: "sketches.zip".to_string(),
            root: Some("original_sketches".to_string()),
            sha256: sha256(&fs::read(data.join("sketches.zip")).expect("source archive")),
        });
        assert_eq!(manifest.verify(&data), Ok(()));
        let mut library = Library::open(&manifest, &data).expect("all archives open");
        assert_eq!(
            library.reference("00010001"),
            Ok(BOX.to_vec()),
            "original root selected explicitly"
        );
        let calls = crate::read_program(
            r#"precondition{}{
            var sketch = newSketch(context, id + "F0", {"sketchPlane":qUnion([])});
            skCircle(sketch, "E0", {"center":v(0,0)*mm,"radius":1*mm}); skSolve(sketch);
        }"#,
        )
        .expect("program");
        let sources = library
            .sketches("00010001")
            .expect("valid source")
            .expect("declared archive");
        assert_eq!(sources.directions(&calls)["F0"]["E0"], Some(true));
        let missing = library
            .sketches("00030001")
            .expect("missing is unknown")
            .expect("declared archive");
        assert_eq!(missing.directions(&calls)["F0"]["E0"], None);
        assert!(
            library
                .sketches("00020001")
                .expect_err("invalid JSON")
                .starts_with("invalid sketch metadata")
        );
        manifest.sketches.as_mut().expect("declared").sha256 = sha256(b"changed");
        assert!(
            manifest
                .verify(&data)
                .expect_err("metadata is verified too")
                .contains("sketches.zip has the checksum")
        );
        let _ = fs::remove_dir_all(&data);
    }

    #[test]
    fn equal_figures_make_no_difference_and_the_bodies_pair_by_centroid() {
        let a = body("a", 1000.0, 600.0, [5.0, 5.0, 5.0]);
        let b = body("b", 8.0, 24.0, [20.0, 0.0, 0.0]);
        assert_eq!(difference(&[a.clone(), b.clone()], &[b, a]), None);
    }

    #[test]
    fn solids_about_one_centroid_pair_by_their_figures() {
        // Two rings about one axis: the centroids differ by less than the distance that would pair them crosswise.
        let inner = body("inner", 100.0, 200.0, [0.0, 0.0, 1e-3]);
        let outer = body("outer", 900.0, 800.0, [0.0, 0.0, 0.0]);
        let mut reference_inner = inner.clone();
        reference_inner.figures.centroid = [0.0, 0.0, 0.0];
        let mut reference_outer = outer.clone();
        reference_outer.figures.centroid = [0.0, 0.0, 1e-3];
        assert_eq!(
            difference(&[inner.clone(), outer.clone()], &[reference_inner, reference_outer]),
            None
        );
        // Without a match the nearest by centroid reports its difference.
        let mut bigger = outer.clone();
        bigger.figures.volume = 1000.0;
        let reason = difference(&[inner.clone(), outer], &[inner, bigger]).expect("differs");
        assert!(reason.starts_with("volume 900"), "{reason}");
    }

    #[test]
    fn a_volume_or_a_count_out_of_tolerance_is_a_difference() {
        let a = body("a", 1000.0, 600.0, [5.0, 5.0, 5.0]);
        let mut bigger = a.clone();
        bigger.figures.volume = 1020.0;
        let reason = difference(std::slice::from_ref(&a), &[bigger]).expect("differs");
        assert!(reason.starts_with("volume 1000"), "{reason}");
        let b = body("b", 8.0, 24.0, [20.0, 0.0, 0.0]);
        let reason = difference(std::slice::from_ref(&a), &[a.clone(), b]).expect("differs");
        assert_eq!(reason, "1 bodies (1 solids) instead of 2 bodies (2 solids)");
    }

    #[test]
    fn sheets_are_compared_with_the_sheets_of_the_reference() {
        let solid = body("a", 1000.0, 600.0, [5.0, 5.0, 5.0]);
        let mut sheet = body("s", 0.0, 50.0, [0.0, 0.0, 20.0]);
        sheet.figures.solid = false;
        let ours = [solid.clone(), sheet.clone()];
        assert_eq!(difference(&ours, &[sheet.clone(), solid.clone()]), None);
        let reason = difference(&ours, std::slice::from_ref(&solid)).expect("differs");
        assert_eq!(reason, "2 bodies (1 solids) instead of 1 bodies (1 solids)");
        let mut larger = sheet;
        larger.figures.area = 60.0;
        let reason = difference(&ours, &[solid, larger]).expect("differs");
        assert!(reason.starts_with("area 50 instead of 60"), "{reason}");
    }

    #[test]
    fn an_area_may_differ_by_the_distance_of_the_shapes_times_the_area_sensitivity() {
        // A body of area 600 and sensitivity 1000: the area may differ by its share of 600 and by the distance of
        // two shapes times 1000.
        let mut a = body("a", 1000.0, 600.0, [5.0, 5.0, 5.0]);
        a.sensitivity = 1000.0;
        let tolerance = AREA_TOLERANCE * 600.0 + SHAPE_DISTANCE * 1000.0;
        let mut within = a.clone();
        within.figures.area = 600.0 + 0.99 * tolerance;
        assert_eq!(difference(std::slice::from_ref(&a), &[within]), None);
        let mut beyond = a.clone();
        beyond.figures.area = 600.0 + 1.05 * tolerance;
        let reason = difference(std::slice::from_ref(&a), &[beyond]).expect("differs");
        assert!(reason.starts_with("area 600 instead of"), "{reason}");
        // Without curvature the tolerance of the part tests remains.
        let mut flat = a.clone();
        flat.sensitivity = 0.0;
        let mut off = flat.clone();
        off.figures.area = 600.0 + 2.0 * AREA_TOLERANCE * 600.0;
        assert!(difference(std::slice::from_ref(&flat), &[off]).is_some());
    }

    #[test]
    fn the_text_of_a_panic_is_its_message_or_the_kind_and_place_of_its_bug() {
        assert_eq!(panic_text(&"fixed"), "fixed");
        assert_eq!(panic_text(&"formatted".to_string()), "formatted");
        let bug = pm_errors::BugPayload {
            kind: pm_errors::BugKind::Inconsistent,
            module: None,
            objects: vec![],
            detail: "a valid solid has a positive volume\nat crates/analysis/src/mass.rs:93:13\n0: stack".to_string(),
        };
        assert_eq!(
            panic_text(&bug),
            "bug Inconsistent: a valid solid has a positive volume at crates/analysis/src/mass.rs:93:13"
        );
        assert_eq!(panic_text(&1_u8), "without a message");
    }

    #[test]
    fn a_reference_that_repeats_all_its_solids_counts_each_once() {
        let a = body("a", 1000.0, 600.0, [5.0, 5.0, 5.0]);
        let b = body("b", 8.0, 24.0, [20.0, 0.0, 0.0]);
        let ours = [a.clone(), b.clone()];
        let thrice = [a.clone(), b.clone(), a.clone(), b.clone(), a.clone(), b.clone()];
        assert_eq!(difference(&ours, &thrice), None);
        // A solid the part builds twice stays twice: half of its four copies.
        let twice = [a.clone(), a.clone()];
        assert_eq!(difference(&twice, &[a.clone(), a.clone(), a.clone(), a.clone()]), None);
        assert_eq!(unrepeated(&[a.clone(), a.clone(), a.clone(), a.clone()], 2).len(), 2);
        // Not every solid repeated as often: the count differs.
        let reason = difference(&ours, &[a.clone(), a.clone(), b.clone(), a.clone()]).expect("differs");
        assert_eq!(reason, "2 bodies (2 solids) instead of 4 bodies (4 solids)");
        // Copies in different places are no repetition.
        let mut moved = a.clone();
        moved.figures.min = [1.0; 3];
        let reason = difference(std::slice::from_ref(&a), &[a.clone(), moved]).expect("differs");
        assert_eq!(reason, "1 bodies (1 solids) instead of 2 bodies (2 solids)");
    }

    #[test]
    fn the_report_counts_outcomes_groups_reasons_and_finds_regressions() {
        let result = |id: &str, outcome: LibraryOutcome| LibraryResult {
            id: id.to_string(),
            outcome,
            time: 1.0,
        };
        let unsupported = |reason: &str| LibraryOutcome::Unsupported {
            reason: reason.to_string(),
        };
        let results = [
            result("1", LibraryOutcome::Correct),
            result("2", unsupported("fillet")),
            result("3", unsupported("fillet")),
            result("4", unsupported("revolve")),
            result(
                "5",
                LibraryOutcome::Built {
                    reason: "volume 12 instead of 13".to_string(),
                },
            ),
        ];
        let previous = [
            result("1", LibraryOutcome::Timeout),
            result("5", LibraryOutcome::Correct),
        ];
        let text = report(&results, &previous);
        assert!(text.contains("5 parts, 2 supported."), "{text}");
        assert!(text.contains("| Unsupported | 3 |"), "{text}");
        assert!(text.contains("Correct among the supported parts: 50.0 %."), "{text}");
        assert!(text.contains("- 5: volume 12 instead of 13"), "{text}");
        assert!(text.contains("1 regressions, 1 improvements."), "{text}");
        assert!(text.contains("| 2 | fillet | 2 |\n| 1 | revolve | 4 |"), "{text}");
        assert!(text.contains("| 1 | volume | 5 |"), "{text}");
    }

    #[test]
    fn chunks_are_the_first_four_digits() {
        assert_eq!(chunk("00850215"), "0085");
        assert_eq!(chunk("12"), "12");
    }

    #[test]
    fn the_manifest_of_the_repository_reads() {
        let manifest = LibraryManifest::read(&repository_library().join(MANIFEST_FILE)).expect("reads");
        assert_eq!(manifest.dataset, "VladPyatov/CADFS");
        assert_eq!(manifest.programs.sha256.len(), 64);
    }

    #[test]
    fn the_download_names_the_files_of_the_manifest_at_its_revision() {
        let file = |path: &str| LibraryFile {
            path: path.to_string(),
            sha256: String::new(),
            root: None,
        };
        let manifest = LibraryManifest {
            dataset: "owner/set".to_string(),
            revision: "abc".to_string(),
            programs: file("p.zip"),
            references: file("r.zip"),
            unique: file("u.json"),
            sketches: None,
        };
        let mut manifest = manifest;
        manifest.sketches = Some(file("s.zip"));
        let command = manifest.download(Path::new("/data"));
        assert_eq!(command.get_program(), DOWNLOADER);
        let args: Vec<&str> = command.get_args().filter_map(|a| a.to_str()).collect();
        assert_eq!(
            args,
            [
                "download",
                "owner/set",
                "p.zip",
                "r.zip",
                "u.json",
                "s.zip",
                "--repo-type",
                "dataset",
                "--revision",
                "abc",
                "--local-dir",
                "/data"
            ]
        );
    }
}
