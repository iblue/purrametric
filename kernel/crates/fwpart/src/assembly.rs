//! The translation of an assembly file of the earlier application into an assembly document of this kernel.
//!
//! | Old | New |
//! |---|---|
//! | `kind: "assembly"` of a located file ([`document_kind`]) | an assembly |
//! | `insertPart { part, name, fixed, … }` | a component of the definition of `part`, `fixed` as it is, at the placement the block `located` gives (`placed`: origin, x and y axes after the whole old regeneration) |
//! | `part` (embedded JSON, located as the file is) | a part translated as a part file is, as far as its translation goes ([`PartStop`]), or an assembly translated by this table; its `name` is the label; equal contents are one definition, at whatever level |
//! | `insertPart` suppressed | a suppressed component at the placement of its run aside |
//! | `insertPart` the old regeneration failed (its `located.after.error`) | a suppressed component of its part as far as it translates, of an empty part where the file holds none, at its located placement or, without one, the identity pose: the old regeneration placed nothing |
//! | `mate` | the mates of the module `mates`; one that did nothing in the old assembly (suppressed or failed) suppressed, or left out with a note where it is not translated |
//! | `cpattern`, `lpattern` | not translated yet: the placements of the old copies after the whole regeneration are not located |
//! | `exploded { offsets, frozen: true }` | one exploded view with a translation per key `S:<insert>` of a non-zero offset |
//! | `exploded { frozen: false, factor }` | one exploded view with one spread by `factor` of every component |
//! | `stdRefs`, `material` | not translated, with a note: the visibility of the base planes is a view setting, and a part has no physical material yet |
//! | `seq`, `counters` | not needed: the counters by which the old editor numbered features and their labels |
//! | `rollback` (not null) | none: an assembly of this kernel has no rollback; the file is unsupported |
//!
//! Every field of an insert, a mate and the assembly is read and judged, as the fields of the features of a part
//! (module `document`); the placement of an insert is never taken from its `dx`, `dy`, `dz`, `axis`, `angle` and
//! `place`, which are only where the old mates started, and its `source`, the file its part was taken from, changes
//! nothing the file holds.
//!
//! # Where a translation ends
//!
//! As that of a part: the translated assembly is the longest beginning of its features (inserts, mates, patterns)
//! that this kernel translates. The translation stops at the first feature that is not translated ([`PartStop`] of
//! the assembly); one that did nothing in the old assembly and is not translated is left out with a note. An
//! embedded part or assembly whose translation stops is in its assembly as far as it went. The exploded view is
//! translated where the features of its assembly are translated to their end and left out with a note otherwise;
//! an exploded offset of a single lump `S:<insert>[k]` refuses the file (it needs the located face of the lump), as
//! does what is wrong before any feature.

use std::collections::BTreeMap;
use std::sync::Arc;

use pm_assembly::{AssemblyDocument, ComponentSettings, Content, ExplodeMotion, Incoming, Moved, OccurrencePath, Pose};
use pm_features::{BugSink, Part};
use pm_naming::Name;
use serde_json::Value;

use super::document::{DocumentKind, OldFeature, document_kind, vec3};
use crate::{Cause, End, Stop, TranslationError, translate_part_document};

mod mates;

/// The prefix of an exploded key that names the bodies of an old feature.
const EXPLODED_KEY: &str = "S:";

/// The fields of an old assembly, each with what it is in the earlier application; any other field refuses the file.
const DOCUMENT_FIELDS: [(&str, &str); 12] = [
    ("format", "the format of the file, by which its kind is told"),
    ("version", "the version of the format of the earlier application"),
    (
        "kind",
        "part or assembly, written when the earlier code base located the file",
    ),
    ("located", "the marker of a located file"),
    ("name", "the label of the assembly"),
    ("features", "the inserts, mates and patterns, translated one by one"),
    ("seq", "the counter from which the old editor numbered new features"),
    (
        "counters",
        "the counters of the default labels of the features, per type",
    ),
    (
        "rollback",
        "the feature the old assembly was rolled back to, which an assembly of this kernel has not",
    ),
    ("exploded", "the exploded view"),
    ("stdRefs", "the visibility of the standard planes, a view setting here"),
    (
        "material",
        "the physical material, which a part of this kernel has not yet",
    ),
];

/// The canonical bytes of a content, as the file of this kernel writes it, by which the contents of two definitions
/// compare ([`AssemblyDocument::insert_component`]).
pub type Canonical<'a> = &'a dyn Fn(&Content) -> Vec<u8>;

/// A translation of an old assembly or of a part embedded in one that stopped: the document is in its assembly as
/// far as it went.
#[derive(Clone, Debug)]
pub struct PartStop {
    /// The label of the embedded part or assembly: the `name` of the old feature that inserts it, else its id; none
    /// for the assembly of the file itself.
    pub part: Option<String>,
    /// The old feature of the part or assembly the translation stopped at.
    pub stop: Stop,
}

/// An old assembly translated: the document, regenerated, and what the translation left out without failing.
pub struct AssemblyTranslation {
    /// The document.
    pub document: AssemblyDocument,
    /// The translations that stopped, of the assembly or of the parts and assemblies embedded in it at whatever
    /// level, an embedded one when it was inserted, an assembly after its own embedded ones.
    pub stops: Vec<PartStop>,
    /// What was left out, for developers, e.g. the stored visibility of the standard planes.
    pub notes: Vec<String>,
}

/// An old insert as translated: its component and, for an embedded assembly, the old inserts of that assembly.
#[derive(Clone, Debug)]
struct Inserted {
    /// The component in the assembly of the insert.
    component: Name,
    /// The inserts of the embedded assembly, by their old ids; none for a part.
    inner: Option<Inserts>,
}

/// The translated inserts of an old assembly by their old ids.
type Inserts = BTreeMap<String, Inserted>;

/// What a translation of an assembly gathers beside the document.
struct Gathered<'a> {
    /// Where the parts write their bugs.
    sink: &'a Arc<dyn BugSink>,
    /// The canonical bytes of a content.
    canonical: Canonical<'a>,
    /// The translations that stopped.
    stops: Vec<PartStop>,
    /// What was left out.
    notes: Vec<String>,
}

/// Translates the located assembly file `text` of the earlier application into an assembly document, whose parts
/// write their bugs to `sink`, and regenerates it. The document is labelled by the `name` of the file, and has no
/// label where the file has none.
///
/// # Parameters
/// - `canonical`: the canonical bytes of a content, as the file of this kernel writes it, by which equal embedded
///   parts become one definition.
///
/// # Preconditions
/// None.
///
/// # Errors
/// What refuses the file as a whole: [`TranslationError::Malformed`] for a file that is no assembly of the earlier
/// application; [`TranslationError::NotLocated`] and [`TranslationError::Unsupported`] as [`document_kind`] gives
/// them, for the file and for every embedded one; [`TranslationError::Unsupported`] for a field of the assembly the
/// translation does not know, an assembly rolled back and an exploded offset of a single lump; those that refuse an
/// embedded part as a whole ([`crate::translate_part`]). A feature that is not translated ends the translation of its
/// assembly, listed in [`AssemblyTranslation::stops`], it does not refuse the file.
///
/// # Cost
/// The translation of each embedded part, the insert of each component (a comparison of its content with those of the
/// document), per mate a solve of its assembly, and the regeneration of the document.
pub fn translate_assembly(
    text: &str,
    sink: Arc<dyn BugSink>,
    canonical: Canonical<'_>,
) -> Result<AssemblyTranslation, TranslationError> {
    let document: Value =
        serde_json::from_str(text).map_err(|e| TranslationError::Malformed(format!("not JSON: {e}")))?;
    translate_assembly_document(&document, sink, canonical)
}

/// Translates the located assembly file `document`, as [`translate_assembly`] translates its text.
///
/// # Errors
/// As [`translate_assembly`], but for the JSON.
pub(crate) fn translate_assembly_document(
    document: &Value,
    sink: Arc<dyn BugSink>,
    canonical: Canonical<'_>,
) -> Result<AssemblyTranslation, TranslationError> {
    let mut gathered = Gathered {
        sink: &sink,
        canonical,
        stops: Vec::new(),
        notes: Vec::new(),
    };
    let label = document.get("name").and_then(Value::as_str).unwrap_or_default();
    let (mut translated, _) = assembly(document, label, None, &mut gathered)?;
    translated.regenerate();
    Ok(AssemblyTranslation {
        document: translated,
        stops: gathered.stops,
        notes: gathered.notes,
    })
}

/// The assembly document of the old assembly `document` labelled `label`, regenerated, with its translated inserts.
/// `embedded` is the label of the insert that embeds it, none for the assembly of the file.
///
/// # Errors
/// As [`translate_assembly`].
fn assembly(
    document: &Value,
    label: &str,
    embedded: Option<&str>,
    gathered: &mut Gathered<'_>,
) -> Result<(AssemblyDocument, Inserts), TranslationError> {
    match document_kind(document)? {
        DocumentKind::Assembly => {}
        DocumentKind::Part => return Err(TranslationError::Malformed("a part, no assembly".to_string())),
    }
    if let Some((field, _)) = document
        .as_object()
        .into_iter()
        .flatten()
        .find(|(key, value)| !value.is_null() && !DOCUMENT_FIELDS.iter().any(|(known, _)| *known == key.as_str()))
    {
        return Err(TranslationError::Unsupported(format!(
            "the field {field} of the assembly {label}, which the translation does not read"
        )));
    }
    if let Some(rollback) = document.get("rollback").filter(|v| !v.is_null()) {
        return Err(TranslationError::Unsupported(format!(
            "the assembly {label} rolled back to {rollback}: an assembly of this kernel has no rollback"
        )));
    }
    let features = document
        .get("features")
        .and_then(Value::as_array)
        .ok_or_else(|| TranslationError::Malformed("no list of features".to_string()))?;
    let mut translating = Translating {
        document: AssemblyDocument::new(label.to_string()),
        inserts: Inserts::new(),
    };
    let mut end = End::Complete;
    for (position, json) in features.iter().enumerate() {
        let outcome = match OldFeature::new(json) {
            Ok(feature) => translating.feature(&feature, gathered)?,
            Err(error) => Err(error),
        };
        let Err(error) = outcome else {
            continue;
        };
        end = End::Stopped(Stop {
            position,
            id: json.get("id").and_then(Value::as_str).unwrap_or_default().to_string(),
            label: json.get("name").and_then(Value::as_str).map(str::to_string),
            cause: Cause::NotTranslated(error),
            left: features.len() - position - 1,
        });
        break;
    }
    let mut translated = translating.document;
    let exploded = document.get("exploded").filter(|v| !v.is_null());
    match (end, exploded) {
        (End::Complete, Some(exploded)) => explode(&mut translated, exploded, &translating.inserts)?,
        (End::Complete, None) => {}
        (End::Stopped(stop), exploded) => {
            if exploded.is_some() {
                gathered.notes.push(format!(
                    "the exploded view of {label} is left out: the translation stopped at {}",
                    stop.id
                ));
            }
            gathered.stops.push(PartStop {
                part: embedded.map(str::to_string),
                stop,
            });
        }
    }
    for left in ["stdRefs", "material"] {
        if document.get(left).is_some_and(|v| !v.is_null()) {
            gathered.notes.push(format!("{left} of {label} not translated"));
        }
    }
    translated.regenerate();
    Ok((translated, translating.inserts))
}

/// An old assembly as far as it is translated.
///
/// Invariant: every component of `inserts` is a component of the root of `document`, which is regenerated after each
/// feature. Established by [`Translating::feature`].
struct Translating {
    /// The document.
    document: AssemblyDocument,
    /// The components of the old inserts translated so far.
    inserts: Inserts,
}

impl Translating {
    /// Translates the old feature `feature` into the document: done, or why the translation of the assembly ends at
    /// it. A feature that did nothing in the old assembly and is not translated is left out with a note instead.
    ///
    /// # Errors
    /// What refuses the file as a whole: those that refuse an embedded part or assembly as a whole. What ends the
    /// translation at the feature is the inner error: [`TranslationError::Unsupported`] for a feature or an option
    /// not translated (yet) and for a field not read, [`TranslationError::Unresolved`] for a reference that does not
    /// resolve, [`TranslationError::Malformed`] for a feature that does not have the form of the format.
    fn feature(
        &mut self,
        feature: &OldFeature<'_>,
        gathered: &mut Gathered<'_>,
    ) -> Result<Result<(), TranslationError>, TranslationError> {
        let suppressed = feature.flag("suppressed");
        let did_nothing = suppressed || feature.old_error().is_some();
        let outcome = match feature.kind() {
            "insertPart" => self.insert(feature, gathered)?,
            "mate" => mates::translate(&mut self.document, &self.inserts, feature, did_nothing),
            "cpattern" | "lpattern" => Err(TranslationError::Unsupported(format!(
                "{} {}: a pattern of components, whose copies' placements are not located",
                feature.kind(),
                feature.id()
            ))),
            other => Err(TranslationError::Unsupported(format!(
                "{other} {}: a feature of an assembly",
                feature.id()
            ))),
        };
        Ok(match outcome {
            Err(error) if did_nothing => {
                gathered.notes.push(format!(
                    "{} {} did nothing in the old assembly and is not translated: {error:?}",
                    feature.kind(),
                    feature.id()
                ));
                Ok(())
            }
            outcome => outcome,
        })
    }

    /// Inserts the component of the old `insertPart` `feature` into the document: done, or why the translation of the
    /// assembly ends at it.
    ///
    /// # Errors
    /// As [`Translating::feature`].
    fn insert(
        &mut self,
        feature: &OldFeature<'_>,
        gathered: &mut Gathered<'_>,
    ) -> Result<Result<(), TranslationError>, TranslationError> {
        let id = feature.id();
        let label = feature.text("name").unwrap_or(id).to_string();
        let failed = feature.old_error();
        let suppressed = feature.flag("suppressed") || failed.is_some();
        let fixed = feature.flag("fixed");
        // Where the old mates started, and the file the embedded part was taken from: the placement is the located
        // one, and the part the one the file embeds.
        feature.unused(&["dx", "dy", "dz", "axis", "angle", "place", "source"]);
        let part = feature.get("part");
        if let Err(error) = feature.unread() {
            return Ok(Err(error));
        }
        let placed = feature.located().and_then(|l| l.get("placed"));
        let pose = match (placed, failed) {
            (Some(placed), _) => match placement(placed, id) {
                Ok(pose) => pose,
                Err(error) => return Ok(Err(error)),
            },
            (None, Some(_)) => Pose::IDENTITY,
            (None, None) => {
                return Ok(Err(TranslationError::Malformed(format!(
                    "{id} is not located: its placement is missing"
                ))));
            }
        };
        let (incoming, inner) = match part {
            Some(part) => {
                // An embedded part is stored as its JSON, either as an object or as the text of one.
                let parsed;
                let part = match part.as_str() {
                    Some(text) => match serde_json::from_str::<Value>(text) {
                        Ok(value) => {
                            parsed = value;
                            &parsed
                        }
                        Err(e) => {
                            return Ok(Err(TranslationError::Malformed(format!(
                                "the part of {id} is not JSON: {e}"
                            ))));
                        }
                    },
                    None => part,
                };
                match document_kind(part)? {
                    DocumentKind::Assembly => {
                        let (document, inner) = assembly(part, &label, Some(&label), gathered)?;
                        (Incoming::Document(document), Some(inner))
                    }
                    DocumentKind::Part => {
                        let translation = translate_part_document(part, gathered.sink.clone())?;
                        if let End::Stopped(stop) = translation.end {
                            gathered.stops.push(PartStop {
                                part: Some(label.clone()),
                                stop,
                            });
                        }
                        gathered.notes.extend(translation.notes);
                        let incoming = Incoming::Part {
                            part: Box::new(translation.part),
                            label,
                            source: None,
                        };
                        (incoming, None)
                    }
                }
            }
            None if failed.is_some() => {
                let incoming = Incoming::Part {
                    part: Box::new(Part::new(gathered.sink.clone())),
                    label,
                    source: None,
                };
                (incoming, None)
            }
            None => return Ok(Err(TranslationError::Malformed(format!("{id} inserts no part")))),
        };
        let component = match self.document.insert_component(incoming, pose, gathered.canonical) {
            Ok(component) => component,
            Err(e) => {
                return Ok(Err(TranslationError::Malformed(format!(
                    "{id} cannot be inserted: {e:?}"
                ))));
            }
        };
        let settings = ComponentSettings {
            fixed: Some(fixed),
            suppressed: Some(suppressed),
            ..ComponentSettings::default()
        };
        self.document
            .set_component(&component, settings)
            .expect("the component was just inserted");
        self.document.regenerate();
        self.inserts.insert(id.to_string(), Inserted { component, inner });
        Ok(Ok(()))
    }
}

/// The pose of the located placement `placed` (`{"origin", "x", "y", ...}`) of `what`, an insert or the component
/// of a mate.
///
/// # Errors
/// [`TranslationError::Malformed`] for a placement without its origin or axes, or one that is not a rigid motion.
fn placement(placed: &Value, what: &str) -> Result<Pose, TranslationError> {
    let axis = |key: &str| {
        placed
            .get(key)
            .and_then(vec3)
            .ok_or_else(|| TranslationError::Malformed(format!("the placement of {what} has no {key}")))
    };
    Pose::from_axes(axis("origin")?, axis("x")?, axis("y")?)
        .ok_or_else(|| TranslationError::Malformed(format!("the placement of {what} is not a rigid motion")))
}

/// Adds the old exploded view `exploded` to `document`, whose components of the old inserts are `inserts`.
///
/// # Errors
/// [`TranslationError::Malformed`] for a key or an offset that is not one, or a factor out of range;
/// [`TranslationError::Unsupported`] for the offset of a single lump.
fn explode(document: &mut AssemblyDocument, exploded: &Value, inserts: &Inserts) -> Result<(), TranslationError> {
    let view = document.add_exploded_view();
    let syntax = |what: String| TranslationError::Malformed(format!("the exploded view: {what}"));
    let frozen = exploded.get("frozen").and_then(Value::as_bool).unwrap_or(false);
    let steps: Vec<(Vec<Moved>, ExplodeMotion)> = if frozen {
        let offsets = exploded
            .get("offsets")
            .and_then(Value::as_object)
            .ok_or_else(|| syntax("no offsets".to_string()))?;
        let mut steps = Vec::with_capacity(offsets.len());
        for (key, offset) in offsets {
            let insert = key
                .strip_prefix(EXPLODED_KEY)
                .ok_or_else(|| syntax(format!("the key {key}")))?;
            if insert.contains('[') {
                return Err(TranslationError::Unsupported(format!(
                    "the exploded offset of the lump {key}"
                )));
            }
            let component = &inserts
                .get(insert)
                .ok_or_else(|| syntax(format!("{key} names no insert")))?
                .component;
            let shift = vec3(offset).ok_or_else(|| syntax(format!("the offset of {key}")))?;
            // An offset of zero moves nothing and has no direction: the old view kept it as a key only.
            let Some(direction) = shift.normalized() else {
                continue;
            };
            let moved = vec![Moved {
                path: OccurrencePath::top(component.clone()),
                body: None,
            }];
            let motion = ExplodeMotion::Translate {
                direction,
                distance: shift.length(),
            };
            steps.push((moved, motion));
        }
        steps
    } else {
        let factor = exploded
            .get("factor")
            .and_then(Value::as_f64)
            .ok_or_else(|| syntax("no factor".to_string()))?;
        // Every component, in the order of the old inserts.
        let moved = document
            .root_assembly()
            .components()
            .iter()
            .map(|component| Moved {
                path: OccurrencePath::top(component.name.clone()),
                body: None,
            })
            .collect();
        vec![(moved, ExplodeMotion::Spread { factor })]
    };
    for (moved, motion) in steps {
        document
            .set_explode_step(&view, None, moved, motion)
            .map_err(|e| syntax(format!("{e:?}")))?;
    }
    Ok(())
}

#[cfg(test)]
mod tests;
