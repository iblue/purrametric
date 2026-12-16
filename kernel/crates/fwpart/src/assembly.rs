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
//! | `cpattern`, `lpattern` of components (`bodies`) | a component pattern when all final placements agree, otherwise fixed components at the old placements (module `pattern`) |
//! | `exploded { offsets, frozen: true }` | one translation per non-zero offset of a whole insert (`S:<insert>`) or the occurrence and Body identified by the Face in `located.lumps` |
//! | `exploded { frozen: false, factor }` | one exploded view with one spread by `factor` of every member of the assembly |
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
//! an exploded offset the translation cannot place (a key the file does not locate, two lumps of one body, a turn)
//! refuses the file, as does what is wrong before any feature.
//!
//! An old face name finds its occurrence by its marks ([`occurrence`]): `F2.C1@F1.1@F2.1` is the face `F2.C1` of the
//! part of the insert F1 inside the assembly of the insert F2, `F2.S.e1@F6.1@F12.2` the face of the copy 2 of the
//! insert F6 by the pattern F12.

use std::collections::BTreeMap;
use std::sync::Arc;

use pm_assembly::{
    AssemblyDocument, ComponentSettings, Content, DefinitionId, ExplodeMotion, Incoming, Moved, OccurrencePath,
    OccurrenceReference, Pose,
};
use pm_features::{BugSink, Need, Part};
use pm_naming::Name;
use pm_numerics::{Transform, largest_exact};
use pm_topology::BodyKind;
use serde_json::Value;

use super::document::{DocumentKind, OldFeature, document_kind, vec3};
use crate::{Cause, End, Stop, TranslationError, locate, translate_part_document};

mod mates;
mod pattern;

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

/// An old feature of an assembly as translated, by which the marks of old face names find their occurrences
/// ([`occurrence`]).
#[derive(Clone, Debug)]
enum Inserted {
    /// An insert: its component and, for an embedded assembly, the old features of that assembly.
    Component {
        /// The component in the assembly of the insert.
        component: Name,
        /// The old features of the embedded assembly, by their old ids; none for a part.
        inner: Option<Inserts>,
    },
    /// Each old key `<insert>.1@<pattern>.<k>` names its instance or fixed component.
    Copies(BTreeMap<String, Name>),
}

/// The translated inserts and patterns of an old assembly by their old ids.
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
/// translation does not know or an assembly rolled back. An exploded view that cannot be placed gives the errors
/// of `explode`. An embedded part can also refuse the file as a whole ([`crate::translate_part`]).
/// A feature that is not translated ends the translation of its
/// assembly, listed in [`AssemblyTranslation::stops`], it does not refuse the file.
///
/// # Cost
/// The translation of each embedded part, the insert of each component (a comparison of its content with those of the
/// document), a solve per mate, generation and comparison of the instances per pattern, and a final regeneration.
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
        (End::Complete, Some(exploded)) => {
            let lumps = document.get("located").and_then(|l| l.get("lumps"));
            explode(&mut translated, exploded, &translating.inserts, lumps)?;
        }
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
/// Invariant: every top-level entry of `inserts` names members of the root of `document`. [`Translating::feature`]
/// establishes this and regenerates the document after each feature.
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
            "cpattern" | "lpattern" => self.pattern(feature, gathered.canonical, did_nothing),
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
        self.inserts
            .insert(id.to_string(), Inserted::Component { component, inner });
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

/// Adds the old exploded view `exploded` to `document`, whose members of the old features are `inserts`; `lumps` is
/// the block of the located file that gives a face per key of a lump.
///
/// # Errors
/// [`TranslationError::Malformed`] for a key or an offset that is not one, or a factor out of range;
/// [`TranslationError::Unsupported`] for a key the file does not locate, two keys of the lumps of one body and an
/// offset with a turn; those of [`lump`].
fn explode(
    document: &mut AssemblyDocument,
    exploded: &Value,
    inserts: &Inserts,
    lumps: Option<&Value>,
) -> Result<(), TranslationError> {
    let view = document.add_exploded_view();
    let syntax = |what: String| TranslationError::Malformed(format!("the exploded view: {what}"));
    let frozen = exploded.get("frozen").and_then(Value::as_bool).unwrap_or(false);
    let steps = if frozen {
        let offsets = exploded
            .get("offsets")
            .and_then(Value::as_object)
            .ok_or_else(|| syntax("no offsets".to_string()))?;
        let mut steps: Vec<(Vec<Moved>, ExplodeMotion)> = Vec::with_capacity(offsets.len());
        for (key, offset) in offsets {
            let id = key
                .strip_prefix(EXPLODED_KEY)
                .ok_or_else(|| syntax(format!("the key {key}")))?;
            let shift = match vec3(offset) {
                Some(shift) => shift,
                None if offset.is_object() => {
                    return Err(TranslationError::Unsupported(format!(
                        "the exploded offset of {key} with a turn"
                    )));
                }
                None => return Err(syntax(format!("the offset of {key}"))),
            };
            // Zero offsets in the view name no motion.
            let Some(direction) = shift.normalized() else {
                continue;
            };
            // An unindexed insert names its whole component, even when suppressed and without a Face.
            let moved = match inserts.get(id) {
                Some(Inserted::Component { component, .. }) => Moved {
                    path: OccurrencePath::top(component.clone()),
                    body: None,
                },
                Some(Inserted::Copies(_)) | None => lump(document, inserts, key, lumps)?,
            };
            if steps.iter().any(|(objects, _)| objects.contains(&moved)) {
                return Err(TranslationError::Unsupported(format!(
                    "the exploded key {key}, a lump of a body another key moves"
                )));
            }
            let motion = ExplodeMotion::Translate {
                direction,
                distance: shift.length(),
            };
            steps.push((vec![moved], motion));
        }
        steps
    } else {
        let factor = exploded
            .get("factor")
            .and_then(Value::as_f64)
            .ok_or_else(|| syntax("no factor".to_string()))?;
        // Every member of the assembly: the old spread moved every lump.
        let moved = document
            .members(document.root())
            .0
            .into_iter()
            .map(|member| Moved {
                path: OccurrencePath::top(member.name),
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

/// Resolves an exploded key to its occurrence and, in a part with several solids, the Body at the located Face.
/// For indexed keys and pattern copies, which do not name a whole insert.
///
/// # Errors
/// [`TranslationError::Malformed`] for a face without its name or point; those of [`occurrence`];
/// [`TranslationError::Unresolved`] for an occurrence that does not resolve or no body at the point.
/// [`TranslationError::Unsupported`] for a key without an occurrence in the file.
fn lump(
    document: &AssemblyDocument,
    inserts: &Inserts,
    key: &str,
    lumps: Option<&Value>,
) -> Result<Moved, TranslationError> {
    let face = lumps
        .and_then(|table| table.get(key))
        .ok_or_else(|| TranslationError::Unsupported(format!("the exploded key {key} has no location")))?;
    let malformed = || TranslationError::Malformed(format!("the located lump {key}"));
    let name = face.get("name").and_then(Value::as_str).ok_or_else(malformed)?;
    let at = face.get("at").and_then(vec3).ok_or_else(malformed)?;
    let (path, _) = occurrence(inserts, name)?;
    let whole = OccurrenceReference {
        path: path.clone(),
        reference: None,
    };
    let resolved = document
        .resolve(&whole, Need::One)
        .map_err(|e| TranslationError::Unresolved(format!("the lump {key}: {e:?}")))?;
    let body = if let Some(state) = resolved.state
        && state.bodies_of(BodyKind::Solid).nth(1).is_some()
    {
        let found = locate::body_at(state, resolved.pose.inverse().apply_point(at), &[])?;
        Some(state.world().body(found).name().clone())
    } else {
        None
    };
    Ok(Moved { path, body })
}

/// The occurrence path of the old face `name` (see the module) among the translated old features `inserts`, and its
/// component key: its marks from the outermost insert on (`F2.1`, a copy `F6.1@F12.2`), by which the block `located`
/// of a mate keys the placements of its components. The marks are read from the outermost; the first that names a
/// part ends the path, and the marks inside it belong to the face's name in that part.
///
/// # Errors
/// [`TranslationError::Unresolved`] for a mark that names no translated insert or pattern, or a copy the pattern does
/// not hold; [`TranslationError::Malformed`] for a name without marks, a mark that is not `<feature>.<k>`, a copy
/// without its seed and a name that ends in an assembly.
fn occurrence<'a>(inserts: &Inserts, name: &'a str) -> Result<(OccurrencePath, &'a str), TranslationError> {
    let malformed = |what: &str| TranslationError::Malformed(format!("the face {name}: {what}"));
    let mut level = inserts;
    let mut path = Vec::new();
    let mut unit = None;
    let mut rest = name;
    loop {
        let (inside, mark) = rest
            .rsplit_once('@')
            .ok_or_else(|| malformed("missing component mark"))?;
        let (id, index) = mark
            .rsplit_once('.')
            .ok_or_else(|| malformed("missing instance index"))?;
        let feature = level
            .get(id)
            .ok_or_else(|| TranslationError::Unresolved(format!("{name}: {id} is no translated insert or pattern")))?;
        match feature {
            Inserted::Component { component, inner } => {
                if index != "1" {
                    return Err(malformed("an insert of another instance than 1"));
                }
                let top = *unit.get_or_insert(mark);
                path.push(component.clone());
                let Some(inner) = inner else {
                    return Ok((OccurrencePath::new(path), top));
                };
                level = inner;
                rest = inside;
            }
            Inserted::Copies(copies) => {
                // A component pattern copies parts. The pair of marks ends the path at that part.
                let (face, _) = inside
                    .rsplit_once('@')
                    .ok_or_else(|| malformed("a copy without a seed"))?;
                let key = &rest[face.len() + 1..];
                let member = copies
                    .get(key)
                    .ok_or_else(|| TranslationError::Unresolved(format!("{name}: no copy {key}")))?;
                path.push(member.clone());
                return Ok((OccurrencePath::new(path), unit.unwrap_or(key)));
            }
        }
    }
}

/// How far a member of the definition `id` moves from the pose `from` to the pose `to`: the longest path of a corner
/// of the box of the definition, which bounds that of every point of it; of the origin of the definition for a
/// definition without bodies.
///
/// # Preconditions
/// `document` is regenerated.
fn displacement(document: &AssemblyDocument, id: DefinitionId, from: &Pose, to: &Pose) -> f64 {
    let bounds = document.occurrence_box(id, &Transform::IDENTITY);
    if bounds.is_empty() {
        return from.origin().dist(to.origin());
    }
    let paths = bounds
        .corners()
        .into_iter()
        .map(|c| to.apply_point(c).dist(from.apply_point(c)));
    largest_exact(
        paths,
        0.0,
        "the paths of the corners, of which the longest bounds the motion",
    )
}

#[cfg(test)]
mod tests;
