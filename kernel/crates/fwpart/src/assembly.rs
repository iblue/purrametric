//! The translation of an assembly file of the earlier application into an assembly document of this kernel.
//!
//! | Old | New |
//! |---|---|
//! | `kind: "assembly"` of a located file ([`document_kind`]) | an assembly |
//! | `insertPart { part, name, fixed, … }` | a component of the definition of `part`, `fixed` as it is, at the placement the block `located` gives (`placed`: origin, x and y axes after the whole old regeneration) |
//! | `part` (embedded JSON, located as the file is) | a part translated as a part file is, as far as its translation goes ([`PartStop`]), or an assembly translated by this table; its `name` is the label; equal contents are one definition, at whatever level |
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

use pm_assembly::{AssemblyDocument, ComponentSettings, Content, ExplodeMotion, Incoming, Moved, OccurrencePath, Pose};
use pm_features::{BugSink, Part};
use pm_naming::Name;
use pm_numerics::Vec3;
use serde_json::Value;

use super::document::{DocumentKind, OldFeature, document_kind};
use crate::{End, Stop, TranslationError, translate_part_document};

/// The prefix of an exploded key that names the bodies of an old feature.
const EXPLODED_KEY: &str = "S:";

/// The canonical bytes of a content, as the file of this kernel writes it, by which the contents of two definitions
/// compare ([`AssemblyDocument::insert_component`]).
pub type Canonical<'a> = &'a dyn Fn(&Content) -> Vec<u8>;

/// An embedded part of an old assembly whose translation stopped: the part is in the document as far as it went.
#[derive(Clone, Debug)]
pub struct PartStop {
    /// The label of the part: the `name` of the old feature that inserts it, else its id.
    pub part: String,
    /// The old feature of the part the translation stopped at.
    pub stop: Stop,
}

/// An old assembly translated: the document, regenerated, and what the translation left out without failing.
pub struct AssemblyTranslation {
    /// The document.
    pub document: AssemblyDocument,
    /// The embedded parts whose translation stopped, in the order they were inserted, at whatever level.
    pub stops: Vec<PartStop>,
    /// What was left out, for developers, e.g. the stored visibility of the standard planes.
    pub notes: Vec<String>,
}

/// What a translation of an assembly gathers beside the document.
struct Gathered<'a> {
    /// Where the parts write their bugs.
    sink: &'a Arc<dyn BugSink>,
    /// The canonical bytes of a content.
    canonical: Canonical<'a>,
    /// The embedded parts whose translation stopped.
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
/// [`TranslationError::Malformed`] for a file that is no assembly of the earlier application, an insert without its
/// located placement or with one that is not a rigid motion; [`TranslationError::NotLocated`] and
/// [`TranslationError::Unsupported`] as [`document_kind`] gives them, for the file and for every embedded one;
/// [`TranslationError::Unsupported`] for what the table of the module leaves out; those that refuse an embedded part
/// as a whole ([`crate::translate_part`]). An embedded part whose translation stops at one of its features does not
/// refuse the assembly: it is listed in [`AssemblyTranslation::stops`].
///
/// # Cost
/// The translation of each embedded part, the insert of each component (a comparison of its content with those of the
/// document) and the regeneration of the document.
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
    let mut translated = assembly(document, label, &mut gathered)?;
    translated.regenerate();
    Ok(AssemblyTranslation {
        document: translated,
        stops: gathered.stops,
        notes: gathered.notes,
    })
}

/// The assembly document of the old assembly `document`, not regenerated.
///
/// # Errors
/// As [`translate_assembly`].
fn assembly(document: &Value, label: &str, gathered: &mut Gathered<'_>) -> Result<AssemblyDocument, TranslationError> {
    match document_kind(document)? {
        DocumentKind::Assembly => {}
        DocumentKind::Part => return Err(TranslationError::Malformed("a part, no assembly".to_string())),
    }
    let features = document
        .get("features")
        .and_then(Value::as_array)
        .ok_or_else(|| TranslationError::Malformed("no list of features".to_string()))?;
    let mut translated = AssemblyDocument::new(label.to_string());
    let mut inserts: Vec<(String, Name)> = Vec::new();
    for json in features {
        let feature = OldFeature::new(json)?;
        if feature.flag("suppressed") {
            continue;
        }
        match feature.kind() {
            "insertPart" => {
                let name = insert(&mut translated, &feature, gathered)?;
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
            gathered.notes.push(format!("{left} of {label} not translated"));
        }
    }
    Ok(translated)
}

/// Inserts the component of the old `insertPart` `feature` into `document`.
///
/// # Errors
/// As [`translate_assembly`].
fn insert(
    document: &mut AssemblyDocument,
    feature: &OldFeature<'_>,
    gathered: &mut Gathered<'_>,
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
                        .map_err(|e| TranslationError::Malformed(format!("the part of {id} is not JSON: {e}")))?;
                    &parsed
                }
                None => part,
            };
            match document_kind(part)? {
                DocumentKind::Assembly => Incoming::Document(assembly(part, &label, gathered)?),
                DocumentKind::Part => {
                    let translation = translate_part_document(part, gathered.sink.clone())?;
                    if let End::Stopped(stop) = translation.end {
                        gathered.stops.push(PartStop {
                            part: label.clone(),
                            stop,
                        });
                    }
                    gathered.notes.extend(translation.notes);
                    Incoming::Part {
                        part: Box::new(translation.part),
                        label,
                        source: None,
                    }
                }
            }
        }
        None if failed.is_some() => Incoming::Part {
            part: Box::new(Part::new(gathered.sink.clone())),
            label,
            source: None,
        },
        None => return Err(TranslationError::Malformed(format!("{id} inserts no part"))),
    };
    let placed = feature
        .located()
        .and_then(|l| l.get("placed"))
        .ok_or_else(|| TranslationError::Malformed(format!("{id} is not located: its placement is missing")))?;
    let axis = |key: &str| {
        placed
            .get(key)
            .and_then(Value::as_array)
            .and_then(|a| match a.as_slice() {
                [x, y, z] => Some(Vec3::new(x.as_f64()?, y.as_f64()?, z.as_f64()?)),
                _ => None,
            })
            .ok_or_else(|| TranslationError::Malformed(format!("the placement of {id} has no {key}")))
    };
    let pose = Pose::from_axes(axis("origin")?, axis("x")?, axis("y")?)
        .ok_or_else(|| TranslationError::Malformed(format!("the placement of {id} is not a rigid motion")))?;
    let name = document
        .insert_component(incoming, pose, gathered.canonical)
        .map_err(|e| TranslationError::Malformed(format!("{id} cannot be inserted: {e:?}")))?;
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
/// [`TranslationError::Malformed`] for a key or an offset that is not one, or a factor out of range;
/// [`TranslationError::Unsupported`] for the offset of a single lump.
fn explode(
    document: &mut AssemblyDocument,
    exploded: &Value,
    inserts: &[(String, Name)],
) -> Result<(), TranslationError> {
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
