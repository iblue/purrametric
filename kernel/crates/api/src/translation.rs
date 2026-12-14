//! The files of the earlier application as documents of a session: where a file of this kernel is read, a located
//! part or assembly file of the earlier application is translated ([`pm_fwpart`]), and the reply that opens or
//! inserts it reports where its translation ended ([`TranslationView`]).
//!
//! A translation that stops at one of the features of a part still gives the part as far as it went; only what is
//! wrong with the file as a whole refuses the request ([`Refusal::Translation`]).

use std::sync::Arc;

use pm_assembly::AssemblyDocument;
use pm_features::{BugSink, Part};
use pm_fwpart::{AssemblyTranslation, Cause, End, Stop, Translated, Translation};
use pm_protocol::translation::{TranslationStopView, TranslationView};

use crate::errors::{Refusal, StoppedAt, error_view};
use crate::file::assembly::canonical;
use crate::names::NameTable;

/// How the translation of a file of the earlier application went, beside the document it gave.
#[derive(Clone, Debug, Default)]
pub struct TranslationReport {
    /// The old features a translation stopped at, each with the label of the part or assembly it belongs to: none for
    /// the document itself (the part of a part file, the assembly of an assembly file), the label of the component for
    /// a part or an assembly embedded in an assembly.
    pub stops: Vec<(Option<String>, Stop)>,
    /// What the translation left out without ending, for developers.
    pub notes: Vec<String>,
}

/// The document a file of the earlier application became.
pub enum TranslatedDocument {
    /// A part. Boxed, so that an assembly does not take the size of a part.
    Part(Box<Part>),
    /// An assembly, regenerated.
    Assembly(AssemblyDocument),
}

/// The part and the report of the translation of a part file.
fn part_report(translation: Translation) -> (Part, TranslationReport) {
    let stops = match translation.end {
        End::Complete => Vec::new(),
        End::Stopped(stop) => vec![(None, stop)],
    };
    let report = TranslationReport {
        stops,
        notes: translation.notes,
    };
    (translation.part, report)
}

/// The document and the report of the translation of an assembly file.
fn assembly_report(translation: AssemblyTranslation) -> (AssemblyDocument, TranslationReport) {
    let report = TranslationReport {
        stops: translation
            .stops
            .into_iter()
            .map(|stopped| (stopped.part, stopped.stop))
            .collect(),
        notes: translation.notes,
    };
    (translation.document, report)
}

/// Translates the located part file `content` of the earlier application into a part whose bugs go to `sink`, computed
/// as far as the translation went, with the report of where it ended.
///
/// # Preconditions
/// None.
///
/// # Errors
/// [`Refusal::Translation`] for what refuses the file as a whole ([`pm_fwpart::translate_part`]): content that is no
/// part file of the earlier application, a file that is not located, an assembly.
///
/// # Cost
/// That of [`pm_fwpart::translate_part`]: a regeneration of every feature.
pub fn translated_part(content: &str, sink: Arc<dyn BugSink>) -> Result<(Part, TranslationReport), Refusal> {
    pm_fwpart::translate_part(content, sink)
        .map(part_report)
        .map_err(Refusal::Translation)
}

/// Translates the located assembly file `content` of the earlier application into an assembly document, regenerated,
/// whose parts write their bugs to `sink`, with the report of where the translations of its parts ended.
///
/// # Preconditions
/// None.
///
/// # Errors
/// [`Refusal::Translation`] for what refuses the file as a whole ([`pm_fwpart::translate_assembly`]).
///
/// # Cost
/// That of [`pm_fwpart::translate_assembly`].
pub fn translated_assembly(
    content: &str,
    sink: Arc<dyn BugSink>,
) -> Result<(AssemblyDocument, TranslationReport), Refusal> {
    pm_fwpart::translate_assembly(content, sink, &canonical)
        .map(assembly_report)
        .map_err(Refusal::Translation)
}

/// Translates the located file `content` of the earlier application by its kind, as [`translated_part`] or
/// [`translated_assembly`] does: what a component of an assembly is made of.
///
/// # Preconditions
/// None.
///
/// # Errors
/// [`Refusal::Translation`] for what refuses the file as a whole ([`pm_fwpart::translate`]).
///
/// # Cost
/// That of [`pm_fwpart::translate`].
pub fn translated(content: &str, sink: Arc<dyn BugSink>) -> Result<(TranslatedDocument, TranslationReport), Refusal> {
    match pm_fwpart::translate(content, sink, &canonical).map_err(Refusal::Translation)? {
        Translated::Part(translation) => {
            let (part, report) = part_report(*translation);
            Ok((TranslatedDocument::Part(Box::new(part)), report))
        }
        Translated::Assembly(translation) => {
            let (document, report) = assembly_report(translation);
            Ok((TranslatedDocument::Assembly(document), report))
        }
    }
}

/// The wire form of `report`; the names of the features that failed are numbered in `names`.
///
/// # Parameters
/// - `of_document`: whether the report is of the part the session holds as its document. The feature of the kernel a
///   stop failed at is then an object of its cause, which the feature tree of the reply shows; a part inside an
///   assembly has its own names, which a reply of the assembly does not carry.
///
/// # Cost
/// O(stops + notes), plus the numbering of new names.
pub fn translation_view(report: &TranslationReport, of_document: bool, names: &mut NameTable) -> TranslationView {
    let stops = report
        .stops
        .iter()
        .map(|(part, stop)| TranslationStopView {
            part: part.clone(),
            label: stop.label.clone(),
            cause: error_view(
                &StoppedAt {
                    stop,
                    named: of_document && part.is_none(),
                },
                names,
            ),
            detail: match &stop.cause {
                Cause::NotTranslated(error) => format!("{} of {}: {error:?}", stop.id, stop.position + 1 + stop.left),
                Cause::Failed(failure) => format!(
                    "{} of {}: {} fails: {:?}",
                    stop.id,
                    stop.position + 1 + stop.left,
                    failure.feature_name.to_text(),
                    failure.error
                ),
            },
        })
        .collect();
    TranslationView {
        stops,
        notes: report.notes.clone(),
    }
}
