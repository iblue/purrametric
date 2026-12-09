//! The translation of an assembly file of the earlier code base into an assembly document of this kernel.
//!
//! | Old | New |
//! |---|---|
//! | `kind: "assembly"`, or no `kind`, every feature an `insertPart`, `mate`, `cpattern` or `lpattern` and one an `insertPart` | an assembly |
//! | `insertPart { part, name, fixed, … }` | a component of the definition of `part`, `fixed` as it is, at the placement the block `located` gives (`placed`: origin, x and y axes after the whole old regeneration) |
//! | `part` (embedded JSON) | a part translated by [`super::translate_fwpart`], or an assembly translated by this table; its `name` is the label; equal contents are one definition, at whatever level |
//! | `insertPart` the old regeneration failed (its `located.after.error`) | a suppressed component; of an empty part where the file holds no part |
//! | `exploded { offsets, frozen: true }` | one exploded view with a translation per key `S:<insert>` of a non-zero offset |
//! | `exploded { frozen: false, factor }` | one exploded view with one spread by `factor` of every component |
//! | `stdRefs`, `material` | not translated: the visibility of the base planes is a view setting, and a part has no physical material yet |
//!
//! Not translated yet, each making the assembly unsupported: a `mate` (the mates come with their solve), a pattern of
//! components (its instances' old placements are needed to tell whether the pattern still holds), and an exploded
//! offset of a single lump `S:<insert>[k]` (it needs the located face of the lump). The placement of an insert is
//! never taken from its `dx`, `dy`, `dz`, `axis`, `angle` and `place`, which are only where the old mates started.

use std::sync::Arc;

use pm_api::file::assembly::canonical;
use pm_assembly::{AssemblyDocument, ComponentSettings, ExplodeMotion, Incoming, Moved, OccurrencePath, Pose};
use pm_features::{BugSink, Part};
use pm_naming::Name;
use pm_numerics::Vec3;
use serde_json::Value;

use super::document::{FORMAT, OldFeature};
use crate::translator::TranslationError;

/// The features an old assembly is made of.
const ASSEMBLY_KINDS: [&str; 4] = ["insertPart", "mate", "cpattern", "lpattern"];

/// The prefix of an exploded key that names the bodies of an old feature.
const EXPLODED_KEY: &str = "S:";

/// An old assembly translated: the document, regenerated, and what the translation left out without failing.
pub struct AssemblyTranslation {
    /// The document.
    pub document: AssemblyDocument,
    /// What was left out, for the developer, e.g. the stored visibility of the standard planes.
    pub notes: Vec<String>,
}

/// Whether the old file `document` is an assembly: its `kind` says so, or it has none and every feature is one of an
/// assembly and one of them inserts a part (the old inference).
///
/// # Preconditions
/// None.
pub fn is_fwassembly(document: &Value) -> bool {
    match document.get("kind").and_then(Value::as_str) {
        Some(kind) => kind == "assembly",
        None => {
            let types = || {
                document
                    .get("features")
                    .and_then(Value::as_array)
                    .into_iter()
                    .flatten()
                    .map(|f| f.get("type").and_then(Value::as_str))
            };
            types().any(|t| t == Some("insertPart")) && types().all(|t| t.is_some_and(|t| ASSEMBLY_KINDS.contains(&t)))
        }
    }
}

/// Translates the assembly file `text` of the earlier code base into an assembly document labelled `label`, whose
/// parts write their bugs to `sink`, and regenerates it.
///
/// # Preconditions
/// None.
///
/// # Errors
/// [`TranslationError::Syntax`] for a file that is no assembly of the earlier code base, an insert without its
/// located placement or with one that is not a rigid motion; [`TranslationError::Unsupported`] for what the table of
/// the module leaves out; those of translating the parts.
///
/// # Cost
/// The translation of each embedded part, the insert of each component (a comparison of its content with those of the
/// document) and the regeneration of the document.
pub fn translate_fwassembly(
    text: &str,
    label: &str,
    sink: Arc<dyn BugSink>,
) -> Result<AssemblyTranslation, TranslationError> {
    let document: Value = serde_json::from_str(text).map_err(|e| TranslationError::Syntax(format!("not JSON: {e}")))?;
    let mut notes = Vec::new();
    let mut translated = assembly(&document, label, &sink, &mut notes)?;
    translated.regenerate();
    Ok(AssemblyTranslation {
        document: translated,
        notes,
    })
}

/// The assembly document of the old assembly `document`, not regenerated.
///
/// # Errors
/// As [`translate_fwassembly`].
fn assembly(
    document: &Value,
    label: &str,
    sink: &Arc<dyn BugSink>,
    notes: &mut Vec<String>,
) -> Result<AssemblyDocument, TranslationError> {
    if document.get("format").and_then(Value::as_str) != Some(FORMAT) || !is_fwassembly(document) {
        return Err(TranslationError::Syntax(format!("no assembly of a {FORMAT} file")));
    }
    let features = document
        .get("features")
        .and_then(Value::as_array)
        .ok_or_else(|| TranslationError::Syntax("no list of features".to_string()))?;
    let mut translated = AssemblyDocument::new(label.to_string());
    let mut inserts: Vec<(String, Name)> = Vec::new();
    for json in features {
        let feature = OldFeature::new(json)?;
        if feature.flag("suppressed") {
            continue;
        }
        match feature.kind() {
            "insertPart" => {
                let name = insert(&mut translated, &feature, sink, notes)?;
                inserts.push((feature.id().to_string(), name));
            }
            "mate" => {
                return Err(TranslationError::Unsupported(format!(
                    "mate {}: the mates are translated with their solve",
                    feature.id()
                )));
            }
            other => {
                return Err(TranslationError::Unsupported(format!(
                    "{other} {}: a pattern of components",
                    feature.id()
                )));
            }
        }
    }
    if let Some(exploded) = document.get("exploded").filter(|v| !v.is_null()) {
        explode(&mut translated, exploded, &inserts)?;
    }
    for left in ["stdRefs", "material"] {
        if document.get(left).is_some_and(|v| !v.is_null()) {
            notes.push(format!("{left} of {label} not translated"));
        }
    }
    Ok(translated)
}

/// Inserts the component of the old `insertPart` `feature` into `document`.
///
/// # Errors
/// As [`translate_fwassembly`].
fn insert(
    document: &mut AssemblyDocument,
    feature: &OldFeature<'_>,
    sink: &Arc<dyn BugSink>,
    notes: &mut Vec<String>,
) -> Result<Name, TranslationError> {
    let id = feature.id();
    let label = feature.text("name").unwrap_or(id).to_string();
    let failed = feature.old_error();
    let incoming = match feature.get("part").filter(|v| !v.is_null()) {
        Some(part) => {
            // An embedded part is stored as its JSON, either as an object or as the text of one.
            let parsed;
            let part = match part.as_str() {
                Some(text) => {
                    parsed = serde_json::from_str::<Value>(text)
                        .map_err(|e| TranslationError::Syntax(format!("the part of {id} is not JSON: {e}")))?;
                    &parsed
                }
                None => part,
            };
            if is_fwassembly(part) {
                Incoming::Document(assembly(part, &label, sink, notes)?)
            } else {
                let translation = super::translate_fwpart(&part.to_string(), sink.clone())?;
                if let Err(failure) = &translation.result {
                    notes.push(format!("the part of {id} stops at {}", failure.feature_name.to_text()));
                }
                notes.extend(translation.notes);
                Incoming::Part {
                    part: Box::new(translation.part),
                    label,
                    source: None,
                }
            }
        }
        None if failed.is_some() => Incoming::Part {
            part: Box::new(Part::new(sink.clone())),
            label,
            source: None,
        },
        None => return Err(TranslationError::Syntax(format!("{id} inserts no part"))),
    };
    let placed = feature
        .located()
        .and_then(|l| l.get("placed"))
        .ok_or_else(|| TranslationError::Syntax(format!("{id} is not located: its placement is missing")))?;
    let axis = |key: &str| {
        placed
            .get(key)
            .and_then(Value::as_array)
            .and_then(|a| match a.as_slice() {
                [x, y, z] => Some(Vec3::new(x.as_f64()?, y.as_f64()?, z.as_f64()?)),
                _ => None,
            })
            .ok_or_else(|| TranslationError::Syntax(format!("the placement of {id} has no {key}")))
    };
    let pose = Pose::from_axes(axis("origin")?, axis("x")?, axis("y")?)
        .ok_or_else(|| TranslationError::Syntax(format!("the placement of {id} is not a rigid motion")))?;
    let name = document
        .insert_component(incoming, pose, &canonical)
        .map_err(|e| TranslationError::Syntax(format!("{id} cannot be inserted: {e:?}")))?;
    let settings = ComponentSettings {
        fixed: Some(feature.flag("fixed")),
        suppressed: Some(failed.is_some()),
        ..ComponentSettings::default()
    };
    document
        .set_component(&name, settings)
        .expect("the component was just inserted");
    Ok(name)
}

/// Adds the old exploded view `exploded` to `document`, whose components of the old inserts are `inserts`.
///
/// # Errors
/// [`TranslationError::Syntax`] for a key or an offset that is not one, or a factor out of range;
/// [`TranslationError::Unsupported`] for the offset of a single lump.
fn explode(
    document: &mut AssemblyDocument,
    exploded: &Value,
    inserts: &[(String, Name)],
) -> Result<(), TranslationError> {
    let view = document.add_exploded_view();
    let syntax = |what: String| TranslationError::Syntax(format!("the exploded view: {what}"));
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
            let (_, component) = inserts
                .iter()
                .find(|(id, _)| id == insert)
                .ok_or_else(|| syntax(format!("{key} names no insert")))?;
            let shift = offset
                .as_array()
                .and_then(|a| match a.as_slice() {
                    [x, y, z] => Some(Vec3::new(x.as_f64()?, y.as_f64()?, z.as_f64()?)),
                    _ => None,
                })
                .ok_or_else(|| syntax(format!("the offset of {key}")))?;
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
        let moved = inserts
            .iter()
            .map(|(_, component)| Moved {
                path: OccurrencePath::top(component.clone()),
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
