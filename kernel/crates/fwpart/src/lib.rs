//! The translation of a part file of the earlier application (`.fwpart`, a JSON list of features) into a part of this
//! kernel: every feature becomes the feature of the kernel that does the same, built feature by feature, so that every
//! reference of a feature is resolved in the state of the kernel before it. The translation holds no geometry of its
//! own: what the kernel lacks is not translated.
//!
//! | Old feature | Feature of the kernel |
//! |---|---|
//! | `sketch` | Sketch: its points and entities at the positions the old regeneration solved them to, held by the constraints of the kernel for what the old solver held |
//! | `sketch3d` | 3D Sketch: likewise, its points where it has them; a reference to the model in it is unsupported |
//! | `extrude`, `revolve`, `surfaceExtrude`, `surfaceRevolve` | Extrude, Revolve: solid or surface, a solid not of a 3D sketch and not along a direction; an end up to a face at the located face; a `surfaceExtrude` of `curves`, Edges and curve features, of a 3D sketch or of a sketch along a picked `direction`, as an Extrude of those curves, its side from the picked `direction` or `located.direction`; a side through all with a draft, where the part has a solid, as a blind end where the old one ended (the far side of the solids plus 1 mm) |
//! | `sweep` | Sweep |
//! | `loft` | Loft: its sections, guides and their influence field by field (module `loft`); a centre line, conditions at the ends, one guide, guides tangent to faces and connectors without guides are unsupported |
//! | `fillet`, `chamfer` | Fillet, Chamfer: the distances of a chamfer, also the one of an equal chamfer, as lengths along the faces from the edge, and the mitre of the old one where three of its chamfers close a corner |
//! | `plane` | Plane: offset, at an angle about an axis, through three points or the plane of a circle, or normal to a curve, by its mode (module `planes`) |
//! | `surfacePlanar`, `surfaceOffset`, `extend`, `trimSurface`, `knit`, `thicken` | a Planar Surface per region, Offset Surface, Extend Surface, Trim Surface, Knit, Thicken; a `trimSurface` with `mutual` as a copy, two Trim Surfaces, a Delete Body and a Knit; an `extend` of the shapes same, linear and soft by a distance, linear also up to a plane; a `knit` with its `tolerance` as that of its Knits (module `surfaces`) |
//! | `cutWithSurface` | Cut With Surface of every solid at the sheet, which stays; the old fallback for a sheet that does not divide the solid (the sheet thickened far into a tool) is not built |
//! | `shell` | Hollow |
//! | `moveFace` | Move Face: the distance as a magnitude, `flip` where the old sign and flip point into the material |
//! | `draft` | Draft: one per group of faces drafted to one angle, the old angle relative to each face made absolute |
//! | `moveBody` | Transform |
//! | `mirror`, `cpattern`, `lpattern` | Mirror, Circular and Linear Pattern: features copied by Geometry pattern, sheets, bodies and the solid copied whole (module `patterns`) |
//! | `deleteFace` | Delete Face, with "Delete and Patch" for the mode `patch`; the mode `fill` below |
//! | `deleteBody` | Delete Body |
//! | `rib` | Rib: the curves of the open chains of its sketch, one Rib per side they grow to |
//! | `fill` | meowNURBS of the old fairing, with a Knit after it for `merge` |
//! | `helix` | Helix: the same curve on the circle the old one took, its start angle and its direction told in the frame the kernel gives the sketch (module `curves`) |
//! | `projectCurve` | Project Curve, rebuilt per run between its corners as the old one was rebuilt as one NURBS |
//! | `editCurve` | Edit Curve: its rebuild and its entries in the world as moves |
//! | `freeform` | Freeform: its faces, net and entries, each edge held by the old default (module `freeform`) |
//! | `hole` | Hole: at the points of its sketch, from the sketch, with the measures the old regeneration drilled, a standard size by the diameters of the old table (module `hole`) |
//! | `pipeCut` | Pipe Cut: its edges, the faces of its names (the boundary of their union where a name is several faces), its radius (module `pipe_cut`) |
//!
//! A filled surface, `fill`, is a meowNURBS through its edges and the curves of sketches, each edge with its own
//! continuity or that of the feature (`auto`, of parts from before a continuity was chosen, is that of the context: G0
//! for the feature, the feature's for an edge), faired as the old one: the thin plate, which the old fill took where the file names none, by the fairing thin
//! plate, meowNURBS by meowNURBS (drawn toward the guides, which the old fill read for meowNURBS only); the minimum
//! curvature and the minimum variation with its tension, which the kernel does not build, as meowNURBS, as before.
//! With `merge`, the old fill was joined to the sheets its edges lie on, a solid where that closed
//! them: a Knit of those sheets and the fill after it, a solid where the knit sheet is closed. A Delete Face of the
//! mode `fill` is a Delete Face, a meowNURBS per hole the deletion leaves (a closed chain of the new boundary edges;
//! the two holes of one connected region of deleted faces are one band, a fill of both chains, where they border
//! different pieces of the rest, and where a patch of each fails or the patches cross each other or the rest) with the
//! continuity of the edge points of the feature, else of the feature, and a Knit of the rest and the fills: a solid
//! where the body was a solid, else a solid where the knit sheet is closed. A fill whose curves leave one gap closes
//! it by a line between the ends, as meowNURBS closes one open chain, where the old fill joined the two ends.
//!
//! The old knit joined its sheets where their boundaries met and kept the pieces that met none as further shells of
//! its one sheet; so did the merge of a mirror, a fill and a thickening, which knit their sheets as well. Every such
//! knit becomes one Knit per group of the sheets that share boundary edges, directly or through others
//! ([`pm_operations::OperationsWorld::knit_survey`]): a group of one sheet stays as it is, and a solid is asked of each
//! group. A group whose sheets cross each other or lie on each other in a face (a mirror whose image lies on part of
//! its seed) stays apart where a sheet is asked for: the old knit joined them into a sheet that crossed itself, which
//! no body of this kernel is. A mirror of a sheet that lies on its own image (`located.onImage`, a sheet the old
//! mirror trimmed again with the image of the tool it was trimmed with) is the Mirror of the features of that trim,
//! its tool and the trim, as seeds, and a Delete Body of the image of the tool: the image of the trimmed sheet is
//! trimmed by the image of the tool as the old mirror did. A pattern of a sheet that a trim at a sheet made is likewise
//! the Pattern of the features of that trim, the trim done again with the tool moved by each instance, an instance
//! whose tool cuts nothing not made, and a Delete Body of the copies of the tool; where no instance cuts, the old
//! pattern copied the sheet, and so does the Pattern. A planar surface fills each region of its sketch with a
//! face of its own, as the old one did: one Planar Surface per region, since one of several regions unites those that
//! touch.
//!
//! References name objects by the names of the earlier code base (`F2.C1`, the end cap of feature F2), which another
//! kernel does not reproduce, and an edge also by a point near it (`{"faces": [...], "at": [x, y, z]}`, which the old
//! regeneration takes only to choose among the edges of the faces named). So the file is first located by the earlier
//! code base: it regenerates the part, every feature of the file whatever its rollback (a suppressed one aside, its
//! result dropped), and adds what its references resolve to, in space. A located file carries the marker `located`
//! with the `version` of what was added ([`document::LOCATED_VERSION`]) and its `kind`, `part` or `assembly`. An edge
//! reference gets the middle of the edge it resolved to (`edge`), a reference to a vertex the point it resolved to
//! (`vertex`); every feature gets the block `located` with `planes` (per face it names as a plane, the frame the old
//! kernel resolved the name to, which tells the piece where the name has pieces in several planes), `faces`
//! (per face name it names, the interior points of the faces of that name in the state before the feature, with their
//! normals; no point where the old part has no such face, which the name then does not name), `sheets` (the same for
//! the faces of the sheets it names by their keys), for a sketch its `frame` and its solved `points`, for a thin
//! extrude or revolve with a wall on one side its `chains` (per chain the old regeneration offset, a point `at` in the
//! middle of its first piece and the unit vector `front` towards its old front there, in space), for a rib its `ribs`
//! (per open chain a point `at` of it and a point `inside` of the piece the old rib kept, in space), and `after` (the
//! error of the feature in the old regeneration and, for a plane, its frame); for a surface extrude whose file does
//! not tell the sign of its direction (curves without a `direction`, or an Edge as the `direction`) its `direction`,
//! the unit vector the first side of the old extrusion went along. A face is then the face of this kernel at such a
//! point (within the reach of a reference, or over its interior by a share of how deep the point lies in it, since
//! the two kernels compute some surfaces differently), and an edge the nearest of the edges with as many faces as the
//! reference names that lie within the reach of its point or, where every face it names is found, between those faces
//! (where edges lie on each other, the rim of a sheet on the edge of a solid, the one whose faces the reference
//! names); module `locate`. A name the file does not locate, an object that is not there or one that is not told apart
//! from another is not resolved, and its feature is not translated.
//!
//! The variables of the old part become the table of the part, in the order of the file, their names and expressions
//! as they are (the grammar of the earlier code base is the language of the kernel); one the earlier code base could
//! not evaluate either (a bad name, a bad expression, a cycle) is left out, with a note, and one that mixes quantities,
//! which the earlier code base took, makes the file unsupported. A number of a feature given as `=…` follows its
//! expression where the kernel's number is the old one: the depth of an extrude (Extent, or First and Second for two
//! sides), the offset of a plane (Distance, composed as `-(…)` where the kernel measures it the other way) and the
//! counts of a pattern (the first Count, the second for the second direction of a linear pattern), and the pitch, the
//! revolutions, the height and the start angle of a helix (module `curves`); an expression at another number makes
//! its feature unsupported. The old regeneration evaluated every expression of a feature before it built it, so a
//! feature with an expression without a value failed there, as below. A dimension of a sketch given by an expression
//! follows it.
//!
//! A feature is translated with every field it has, or not at all. The reading of an old feature records every field
//! its translation reads, of the feature and of the objects in it that the translation reads field by field (a second
//! side `dir2`, a start `from`, the walls `thin`, an edge reference, a curve, a direction); a field with a value that
//! its translation did not read makes the feature unsupported, naming the field. Only the fields that say nothing about
//! what a feature builds need no reading: its `id`, `type`, `num`, `name` and `located`, its visibility and the counter
//! `seq` of a sketch and whether it is suppressed (the list in the module `document`, each with what it is). A
//! translation reads every field of its type and judges it: a value that changes what the old feature built is
//! translated or makes the feature unsupported; a field the old feature did not read in the case at hand (one of
//! another mode, of an end of another kind, of the type the feature was switched from) is marked as judged and changes
//! nothing. Thus a chamfer of equal distances passes its `distance2` and `angle`, a plane offset from a plane the
//! fields of the other modes, a Delete Face that deletes or patches how the mode `fill` would have filled; a sweep
//! along guides and a loft with connectors and no guides or with a condition at an end are unsupported.
//!
//! The old part holds one solid (all its lumps) and sheets by the feature that made them: an operation on the solid
//! acts on every solid of the kernel, a reference to a sheet by its feature takes the bodies of the kernel the
//! translation of that feature left. An old feature that left several sheets (a Delete Face, one per body it deleted
//! faces from, each the whole rest of that body: here every sheet of its key, also those that keep all their faces)
//! keyed them `<id>`, `<id>.2`, … in an order of the old kernel: each of those keys takes every sheet the
//! translation left until a feature names it, whose block `located` gives the faces of its old sheet (`sheets`);
//! before that feature, the key keeps the sheets nearest to those faces, which leave the other keys. A solid a sheet
//! feature makes (a knit, a thickening) and a copy a mirror or a pattern makes as a new solid join the solids they
//! touch by a Boolean, as the old solid took them, but for a copy of a body and an image of the solid without `merge`,
//! which stayed lumps of their own (module `patterns`). A feature
//! type, an option or a sketch entity the kernel lacks makes its feature unsupported: among them a mutual trim of
//! several surfaces, a mirror of sheets of which only some lie on their own images or of one on its image that no
//! trim at a sheet made or that a mutual trim made, the old axis feature, a plane tangent to a face, an extend of
//! the shape reflective, up to a vertex or of a shape other than linear up to a surface, cut thickening and
//! rotating moves.
//!
//! # Where a translation ends
//!
//! The translated part is the longest beginning of the old history that this kernel builds: the features of the file
//! in their order, up to the first that is not translated or that fails here ([`End`]).
//!
//! | The old feature | In the part | The translation |
//! |---|---|---|
//! | is translated and builds | its features of the kernel | goes on |
//! | did nothing in the old part and is translated | its features of the kernel, suppressed | goes on |
//! | did nothing in the old part and is not translated | nothing; a note | goes on |
//! | is not translated (unsupported, not resolved, malformed) | nothing | stops before it ([`Cause::NotTranslated`]) |
//! | is translated and one of its features of the kernel fails | its features up to the failed one, which stays failed | stops at it ([`Cause::Failed`]) |
//!
//! A feature did nothing in the old part if it is suppressed there, or if the old regeneration failed it (the block
//! `located` gives its error, or one of its expressions has no value, which the old regeneration evaluated before it
//! built the feature) and a feature that is not suppressed follows it: the features after it build on the part
//! without it. A failed feature that none follows stays as it is, so that the part asks the kernel what the old part
//! asked. The features behind the rollback of the file are translated as the others, and the part gets its rollback
//! where the file has it.
//!
//! An assembly file of the earlier application (`kind: "assembly"`) is translated by
//! [`assembly::translate_assembly`], each embedded part by this translation.

#![cfg_attr(dylint_lib = "float_comparison", deny(float_comparison))]

pub mod assembly;
mod constraints;
mod curves;
mod document;
mod freeform;
mod hole;
mod locate;
mod loft;
mod patterns;
mod pipe_cut;
mod planes;
mod sketch;
mod solids;
mod surfaces;
mod tool;

use std::collections::BTreeMap;
use std::sync::Arc;

use pm_expression::{ExpressionError, Variable, VariableError, VariableTable};
use pm_features::prelude::*;
use pm_features::{BugSink, Feature, FeatureFailure, Part, State, ToolOperation};
use pm_naming::{Name, Reference, Token};
use pm_topology::{BodyId, BodyKind};
use serde_json::Value;

pub use assembly::{AssemblyTranslation, Canonical, PartStop, translate_assembly};
pub use document::{DocumentKind, FORMAT, LOCATED_VERSION, document_kind};
pub use sketch::JOIN_DISTANCE;
pub use tool::settle_tool;

use document::OldFeature;
use sketch::OldSketch;

/// Why an old feature, or a file as a whole, is not translated. The texts say what was met, for developers: the user
/// is told the kind of the reason and the feature.
#[derive(Clone, Debug, PartialEq)]
pub enum TranslationError {
    /// A feature type, an option or an entity the kernel has no counterpart for, e.g. a mutual trim of several surfaces.
    Unsupported(String),
    /// A reference that does not resolve to one object of the kernel, or that the file does not locate.
    Unresolved(String),
    /// The file does not have the shape of a file of the earlier application, e.g. a feature without a type.
    Malformed(String),
    /// The file is one of the earlier application that the earlier kernel has not located: it lacks the marker
    /// `located`.
    NotLocated,
}

/// Why a translation stopped at an old feature.
#[derive(Clone, Debug)]
pub enum Cause {
    /// The old feature is not translated; the part ends before it.
    NotTranslated(TranslationError),
    /// A feature of the kernel the old feature became fails; the part ends with it, failed.
    Failed(FeatureFailure),
}

/// The old feature a translation stopped at.
///
/// Invariant: `position` + 1 + `left` is the number of features of the file. Established by [`translate_part`].
#[derive(Clone, Debug)]
pub struct Stop {
    /// The position of the old feature in the list of the file, from 0.
    pub position: usize,
    /// The id of the old feature in the file, e.g. `F12`; empty for a feature without one.
    pub id: String,
    /// The name the user gave the old feature (`name`), if the file has one.
    pub label: Option<String>,
    /// Why the translation stopped there.
    pub cause: Cause,
    /// The number of features of the file behind the old feature, none of which is translated.
    pub left: usize,
}

/// Where a translation ended.
#[derive(Clone, Debug)]
pub enum End {
    /// Every feature of the file is in the part.
    Complete,
    /// At an old feature: the part holds what the features before it became, and with [`Cause::Failed`] its own
    /// features up to the failed one.
    Stopped(Stop),
}

/// A part translated from a file of the earlier application.
///
/// Invariant: every feature of `part` before its rollback is computed, but the feature a [`Cause::Failed`] names and
/// those behind it. Established by [`translate_part`].
pub struct Translation {
    /// The part.
    pub part: Part,
    /// Where the translation ended.
    pub end: End,
    /// What the translation left out without ending, for developers: a variable the earlier application could not
    /// evaluate either, a feature that did nothing in the old part and is not translated.
    pub notes: Vec<String>,
}

/// The document a located file of the earlier application became, by the kind of the file.
pub enum Translated {
    /// The part of a part file. Boxed, so that an assembly does not take the size of a part.
    Part(Box<Translation>),
    /// The assembly of an assembly file.
    Assembly(AssemblyTranslation),
}

/// The outcome of the translation of one old feature: done, or the failure of the feature of the kernel that ends
/// the part.
type Step = Result<Result<(), FeatureFailure>, TranslationError>;

/// Translates the located file `text` of the earlier application by its kind ([`document_kind`]): a part file as
/// [`translate_part`] does, an assembly file as [`translate_assembly`] does.
///
/// # Parameters
/// - `sink`: where the parts write the reproduction files of bugs.
/// - `canonical`: the canonical bytes of a content, by which equal embedded parts of an assembly become one
///   definition.
///
/// # Preconditions
/// None.
///
/// # Errors
/// [`TranslationError::Malformed`] for text that is no JSON; those of [`document_kind`]; those of [`translate_part`]
/// or of [`translate_assembly`], by the kind.
///
/// # Cost
/// That of [`translate_part`] or of [`translate_assembly`].
pub fn translate(text: &str, sink: Arc<dyn BugSink>, canonical: Canonical<'_>) -> Result<Translated, TranslationError> {
    let document: Value =
        serde_json::from_str(text).map_err(|e| TranslationError::Malformed(format!("not JSON: {e}")))?;
    match document_kind(&document)? {
        DocumentKind::Part => translate_part_document(&document, sink).map(|part| Translated::Part(Box::new(part))),
        DocumentKind::Assembly => {
            assembly::translate_assembly_document(&document, sink, canonical).map(Translated::Assembly)
        }
    }
}

/// Translates the located part file `text` of the earlier application into a part whose bugs go to `sink`.
/// The part hides every sketch and construction plane consumed by a translated feature ([`Part::consumers`]),
/// even when translation stops early.
///
/// # Preconditions
/// None.
///
/// # Errors
/// What refuses the file as a whole, before any feature: [`TranslationError::Malformed`] for text that is no part file
/// of the earlier application (no JSON, another format, an assembly, no list of features, variables that are no
/// names and expressions); [`TranslationError::NotLocated`] for a file without the marker of a located one;
/// [`TranslationError::Unsupported`] for a marker of another version and for a variable that mixes quantities. A
/// feature that is not translated ends the translation with [`End::Stopped`], it does not refuse the file.
///
/// # Cost
/// One regeneration per feature of the kernel, of that feature only, and per reference a pass over the faces or edges
/// of the bodies, plus one call to [`Part::consumers`].
pub fn translate_part(text: &str, sink: Arc<dyn BugSink>) -> Result<Translation, TranslationError> {
    let document: Value =
        serde_json::from_str(text).map_err(|e| TranslationError::Malformed(format!("not JSON: {e}")))?;
    translate_part_document(&document, sink)
}

/// Translates the located part file `document`, as [`translate_part`] translates its text.
///
/// # Errors
/// As [`translate_part`], but for the JSON.
pub(crate) fn translate_part_document(
    document: &Value,
    sink: Arc<dyn BugSink>,
) -> Result<Translation, TranslationError> {
    match document_kind(document)? {
        DocumentKind::Part => {}
        DocumentKind::Assembly => return Err(TranslationError::Malformed("an assembly, no part".to_string())),
    }
    let features = document
        .get("features")
        .and_then(Value::as_array)
        .ok_or_else(|| TranslationError::Malformed("no list of features".to_string()))?;
    let (table, mut notes) = variable_table(document)?;
    let mut part = Part::new(sink);
    part.set_variables(table, &[])
        .expect("the rows with errors are left out, and a part without features takes every valid table");
    let mut builder = Builder {
        part,
        sketches: BTreeMap::new(),
        planes: BTreeMap::new(),
        surfaces: BTreeMap::new(),
        features: BTreeMap::new(),
        named_caps: BTreeMap::new(),
        trims: BTreeMap::new(),
    };
    // The features of the file before its rollback; all of them where it has none.
    let before_rollback = match document.get("rollback").and_then(Value::as_u64) {
        Some(rollback) => usize::try_from(rollback).map_or(features.len(), |r| r.min(features.len())),
        None => features.len(),
    };
    // The old Delete Faces that took one sheet's faces at a time, as the old regeneration marked them.
    let marked = surfaces::one_body(features);
    let features: Vec<Value> = features
        .iter()
        .enumerate()
        .map(|(i, json)| {
            let mut json = json.clone();
            if marked.contains(&i)
                && let Some(fields) = json.as_object_mut()
            {
                fields.insert("oneBody".to_string(), Value::Bool(true));
            }
            json
        })
        .collect();
    let suppressed = |json: &Value| json.get("suppressed").and_then(Value::as_bool) == Some(true);
    let mut end = End::Complete;
    // The number of features of the kernel that the old features before the rollback became.
    let mut rollback = None;
    for (position, json) in features.iter().enumerate() {
        if position == before_rollback {
            rollback = Some(builder.part.features().len());
        }
        let stood = if suppressed(json) {
            Standing::Suppressed
        } else {
            Standing::Ran {
                followed: features[position + 1..].iter().any(|later| !suppressed(later)),
            }
        };
        let outcome = OldFeature::new(json).and_then(|feature| builder.feature(&feature, stood, &mut notes));
        let cause = match outcome {
            Ok(Ok(())) => continue,
            Ok(Err(failure)) => Cause::Failed(failure),
            Err(error) => Cause::NotTranslated(error),
        };
        end = End::Stopped(Stop {
            position,
            id: json.get("id").and_then(Value::as_str).unwrap_or_default().to_string(),
            label: json.get("name").and_then(Value::as_str).map(str::to_string),
            cause,
            left: features.len() - position - 1,
        });
        break;
    }
    let mut part = builder.part;
    if let Some(rollback) = rollback {
        part.set_rollback(rollback);
    }
    for (at, consumer) in part.consumers().into_iter().enumerate() {
        if consumer.is_some() {
            part.hide(at, true);
        }
    }
    Ok(Translation { part, end, notes })
}

/// The table of variables of the old part `document`, in the order of the file, and a note per variable left out: one
/// whose name or expression has an error, or that names one left out. A variable left out is one the earlier code base
/// could not evaluate either; what remains is a valid table, since a valid row names valid rows only.
///
/// # Errors
/// [`TranslationError::Malformed`] for variables that are no list of names and expressions;
/// [`TranslationError::Unsupported`] for a variable whose expression mixes quantities, which the earlier code base
/// took.
fn variable_table(document: &Value) -> Result<(VariableTable, Vec<String>), TranslationError> {
    let mut rows = Vec::new();
    for entry in document
        .get("variables")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
    {
        let name = entry.get("name").and_then(Value::as_str);
        let expression = match entry.get("expr") {
            Some(Value::String(text)) => Some(text.clone()),
            Some(Value::Number(number)) => Some(number.to_string()),
            _ => None,
        };
        let (Some(name), Some(expression)) = (name, expression) else {
            return Err(TranslationError::Malformed(format!("the variable {entry}")));
        };
        rows.push(Variable {
            name: name.to_string(),
            expression,
        });
    }
    let all = VariableTable::new(rows);
    let mut kept = Vec::new();
    let mut notes = Vec::new();
    for (row, value) in all.rows().iter().zip(all.evaluate_rows()) {
        match value {
            Ok(_) => kept.push(row.clone()),
            Err(VariableError::Expression {
                error: ExpressionError::Quantities { .. },
                ..
            }) => {
                return Err(TranslationError::Unsupported(format!(
                    "the variable {} mixes quantities: {}",
                    row.name, row.expression
                )));
            }
            Err(error) => notes.push(format!(
                "the variable {} = {} is left out: {error:?}",
                row.name, row.expression
            )),
        }
    }
    Ok((VariableTable::new(kept), notes))
}

/// How an old feature stood in the old part.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Standing {
    /// Suppressed: it did nothing.
    Suppressed,
    /// It ran; `followed` if a feature that is not suppressed comes after it in the file.
    Ran {
        /// Whether a feature that is not suppressed follows it.
        followed: bool,
    },
}

/// The state of a translation.
///
/// Invariant: every name in `sketches`, `planes`, `surfaces` and `trims` is that of a feature or a body of `part` as
/// the old feature of the key left it; every feature of `part` is computed, but one that failed and ended the
/// translation.
/// Established by the translation of each feature.
struct Builder {
    part: Part,
    /// Per id of an old sketch the sketch of the kernel it became.
    sketches: BTreeMap<String, OldSketch>,
    /// Per id of an old plane feature the name of the plane feature of the kernel.
    planes: BTreeMap<String, Name>,
    /// Per key of an old sheet (the id of the feature that made it, `<id>.<k>` for the k-th of several) the names of
    /// the sheets of the kernel it may be: those it became, or, for a key of a feature that left several old sheets,
    /// every sheet the feature left until the features that name them tell them apart ([`Builder::tell_sheets`]).
    surfaces: BTreeMap<String, Vec<Name>>,
    /// Per id of an old feature the names of the features of the kernel it became.
    features: BTreeMap<String, Vec<Name>>,
    /// Per id of an old feature the ids of the old extrusions that ended at a curved face of it at no offset, whose
    /// caps the earlier code base named as that face (it cut the prism with a copy of the face).
    named_caps: BTreeMap<String, Vec<String>>,
    /// Per key of an old sheet made by a trim at a sheet, that trim as the kernel built it.
    trims: BTreeMap<String, surfaces::Trimmed>,
}

impl Builder {
    /// Translates one old feature that stood as `stood` in the old part, and keeps the names of the features of the
    /// kernel it became.
    ///
    /// Before it, the keys of sheets it names are told apart by the faces the block `located` gives for them
    /// ([`Builder::tell_sheets`]). A feature that did nothing in the old part (suppressed, or failed by the old
    /// regeneration and followed by a feature that is not suppressed) does nothing here: its features of the kernel are
    /// suppressed, and where it is not translated it is left out, with a note in `notes`. A feature the old
    /// regeneration failed is one the block `located` gives an error, or one with an expression without a value, which
    /// the old regeneration evaluated before it built the feature. Any other feature that is not translated leaves the
    /// part as it was before it. A translation that builds its features but leaves a field of `f` with a value unread
    /// ([`OldFeature::unread`]) does not translate `f`.
    ///
    /// # Errors
    /// Why the feature is not translated, unless it did nothing in the old part.
    fn feature(&mut self, f: &OldFeature<'_>, stood: Standing, notes: &mut Vec<String>) -> Step {
        let did_nothing = match stood {
            Standing::Suppressed => true,
            Standing::Ran { followed } => followed && self.failed_before(f),
        };
        self.tell_sheets(f);
        let first = self.part.features().len();
        let kept = (
            self.sketches.clone(),
            self.planes.clone(),
            self.surfaces.clone(),
            self.trims.clone(),
        );
        // A translation that ran to its end has read every field it judged; one with a value left unread is a field
        // it does not translate.
        let step = match self.translate(f) {
            Ok(Ok(())) => f.unread().map(Ok),
            other => other,
        };
        if let Err(error) = &step {
            (self.sketches, self.planes, self.surfaces, self.trims) = kept;
            while self.part.features().len() > first {
                self.part.remove(self.part.features().len() - 1);
            }
            if !did_nothing {
                return step;
            }
            notes.push(format!(
                "{} did nothing in the old part and is left out: {error:?}",
                f.id()
            ));
            self.features.insert(f.id().to_string(), Vec::new());
            return Ok(Ok(()));
        }
        let made: Vec<Name> = self.part.features()[first..].iter().map(|x| x.name().clone()).collect();
        self.features.insert(f.id().to_string(), made);
        if !did_nothing {
            return step;
        }
        (self.sketches, self.planes, self.surfaces, self.trims) = kept;
        for at in first..self.part.features().len() {
            self.part.suppress(at, true);
        }
        if first < self.part.features().len() {
            return Ok(self.part.regenerate(first));
        }
        Ok(Ok(()))
    }

    /// Whether the old regeneration failed the old feature `f`: the block `located` gives its error, or one of its
    /// expressions has no value under the variables of the part.
    fn failed_before(&self, f: &OldFeature<'_>) -> bool {
        let values = self.part.variable_values();
        let unevaluated = f.expressions().into_iter().any(|text| {
            pm_expression::Expression::parse(text)
                .and_then(|e| e.evaluate(values))
                .is_err()
        });
        f.old_error().is_some() || unevaluated
    }

    /// Translates one old feature by its type.
    fn translate(&mut self, f: &OldFeature<'_>) -> Step {
        match f.kind() {
            "sketch" => self.sketch(f),
            "sketch3d" => self.sketch3d(f),
            "extrude" => self.extrude(f, false),
            "surfaceExtrude" => self.extrude(f, true),
            "revolve" => self.revolve(f, false),
            "surfaceRevolve" => self.revolve(f, true),
            "fillet" => self.fillet(f),
            "chamfer" => self.chamfer(f),
            "plane" => self.plane(f),
            "shell" => self.shell(f),
            "moveFace" => self.move_face(f),
            "draft" => self.draft(f),
            "lip" => self.lip(f),
            "sweep" => self.sweep(f),
            "loft" => self.loft(f),
            "moveBody" => self.move_body(f),
            "mirror" => self.mirror(f),
            "cpattern" => self.circular_pattern(f),
            "lpattern" => self.linear_pattern(f),
            "deleteBody" => self.delete_body(f),
            "deleteFace" => self.delete_face(f),
            "fill" => self.fill(f),
            "knit" => self.knit(f),
            "trimSurface" => self.trim_surface(f),
            "cutWithSurface" => self.cut_with_surface(f),
            "thicken" => self.thicken(f),
            "surfacePlanar" => self.planar_surface(f),
            "surfaceOffset" => self.offset_surface(f),
            "extend" => self.extend(f),
            "projectCurve" => self.project_curve(f),
            "editCurve" => self.edit_curve(f),
            "helix" => self.helix(f),
            "rib" => self.rib(f),
            "freeform" => self.freeform(f),
            "hole" => self.hole(f),
            "pipeCut" => self.pipe_cut(f),
            other => Err(TranslationError::Unsupported(format!("the feature type {other}"))),
        }
    }

    /// The state before the next feature.
    fn state(&self) -> &State {
        self.part.current()
    }

    /// Inserts `feature` at the end and regenerates it.
    fn add(&mut self, feature: Feature) -> Result<(), FeatureFailure> {
        let at = self.part.insert(feature);
        self.part.regenerate(at)
    }

    /// The names of the bodies of the current state of `kind`.
    fn bodies_of(&self, kind: BodyKind) -> Vec<Name> {
        let state = self.state();
        state
            .bodies()
            .iter()
            .map(|&b| state.world().body(b))
            .filter(|b| b.kind() == kind)
            .map(|b| b.name().clone())
            .collect()
    }

    /// The references to the solids of the current state: the old solid, which every operation on the solid acts on.
    ///
    /// # Errors
    /// [`TranslationError::Unresolved`] if a solid cannot be referred to.
    fn solids(&self) -> Result<Vec<Reference>, TranslationError> {
        self.bodies_of(BodyKind::Solid)
            .into_iter()
            .map(|n| reference(self.state(), n))
            .collect()
    }

    /// The tool operation of an old `op` on the solid: added to every solid (a new body where there is none), or
    /// removed from every solid.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for another operation; those of [`Builder::solids`].
    fn operation(&self, op: &str) -> Result<ToolOperation, TranslationError> {
        let solids = self.solids()?;
        match op {
            "add" if solids.is_empty() => Ok(ToolOperation::NewBody),
            "add" => Ok(ToolOperation::Add(solids)),
            "cut" => Ok(ToolOperation::Remove(solids)),
            other => Err(TranslationError::Unsupported(format!("the operation {other}"))),
        }
    }

    /// Inserts and regenerates a tool feature of an old operation on the solid, as the old solid takes the tool
    /// ([`settle_tool`]): a tool that touches no solid stays a body of its own (the old solid holds it as a lump), and
    /// a removal that removes nothing changes nothing. `make` builds the feature from its name, the profile and the
    /// operation; `token` names a second feature.
    fn add_tool(
        &mut self,
        make: &dyn Fn(Name, Vec<Reference>, ToolOperation) -> Feature,
        token: Token,
        profile: Vec<Reference>,
        operation: ToolOperation,
    ) -> Result<(), FeatureFailure> {
        let name = self.part.new_feature_name(token);
        let at = self.part.insert(make(name, profile.clone(), operation.clone()));
        let result = self.part.regenerate(at);
        settle_tool(&mut self.part, at, result, make, token, profile, operation).0
    }

    /// The names of the bodies of the current state that are not among `before`, and those of `kept` that are still
    /// there: what a feature that made or changed the bodies `kept` left.
    fn left(&self, before: &[Name], kept: &[Name]) -> Vec<Name> {
        let state = self.state();
        state
            .bodies()
            .iter()
            .map(|&b| state.world().body(b).name())
            .filter(|n| !before.contains(n) || kept.contains(n))
            .cloned()
            .collect()
    }

    /// The names of every body of the current state.
    fn body_names(&self) -> Vec<Name> {
        let state = self.state();
        state
            .bodies()
            .iter()
            .map(|&b| state.world().body(b).name().clone())
            .collect()
    }

    /// The body of the current state named `name`.
    fn body_named(&self, name: &Name) -> Option<BodyId> {
        let state = self.state();
        state
            .bodies()
            .iter()
            .copied()
            .find(|&b| state.world().body(b).name() == name)
    }

    /// The references to the sheets of the kernel that the old sheet `key` became.
    ///
    /// # Errors
    /// [`TranslationError::Unresolved`] if no sheet of that key is there.
    fn surface(&self, key: &str) -> Result<Vec<Reference>, TranslationError> {
        let names = self
            .surfaces
            .get(key)
            .filter(|names| !names.is_empty())
            .ok_or_else(|| TranslationError::Unresolved(format!("no surface {key}")))?;
        names.iter().map(|n| reference(self.state(), n.clone())).collect()
    }

    /// Gives the sheets `sheets` that the old feature `id` left the keys the old regeneration numbered them by: `id`,
    /// then `id.2`, `id.3`, …, one per sheet it left (a Delete Face leaves one per body it deleted faces from). Which
    /// sheet here got which key the translation cannot tell, so every one of those keys gets all of them, as many keys
    /// as there are sheets; the features that name the keys tell them apart ([`Builder::tell_sheets`]). A key no later
    /// feature names stays unused.
    fn number_sheets(&mut self, id: &str, sheets: Vec<Name>) {
        for k in 1..sheets.len() {
            self.surfaces.insert(format!("{id}.{}", k + 1), sheets.clone());
        }
        self.surfaces.insert(id.to_string(), sheets);
    }

    /// Tells the sheets of the old keys `f` names apart by the faces of their old sheets, which the block `located`
    /// gives (`sheets`): each such key keeps of its sheets those that are the nearest of them to a point of those
    /// faces ([`locate::nearest_face`]), and the sheets a key keeps leave every other key, since an old sheet was one
    /// body of the old part. A key the block gives without faces (the old part had no such sheet) keeps none; a key it
    /// does not give stays as it is. A key with one sheet keeps it unless the old part had no such sheet.
    ///
    /// # Cost
    /// Per point of a key with several sheets a distance to every face of them.
    fn tell_sheets(&mut self, f: &OldFeature<'_>) {
        for (key, points) in f.located_sheets() {
            let Some(names) = self.surfaces.get(key) else {
                continue;
            };
            let bodies: Vec<BodyId> = names.iter().filter_map(|n| self.body_named(n)).collect();
            // One sheet is the nearest to every point: the distances are needed only among several.
            let near: Vec<BodyId> = match (bodies.as_slice(), points.is_empty()) {
                (_, true) => Vec::new(),
                ([one], false) => vec![*one],
                (_, false) => {
                    let state = self.state();
                    points
                        .iter()
                        .filter_map(|&at| locate::nearest_face(state, &bodies, at).ok())
                        .map(|face| state.world().face(face).body().id())
                        .collect()
                }
            };
            let kept: Vec<Name> = names
                .iter()
                .filter(|n| self.body_named(n).is_some_and(|b| near.contains(&b)))
                .cloned()
                .collect();
            for (other, names) in self.surfaces.iter_mut() {
                if other != key {
                    names.retain(|n| !kept.contains(n));
                }
            }
            self.surfaces.insert(key.to_string(), kept);
        }
    }
}

/// The reference to the object named `name` in `state`.
///
/// # Errors
/// [`TranslationError::Unresolved`] if the name does not resolve.
fn reference(state: &State, name: Name) -> Result<Reference, TranslationError> {
    Reference::new(state, name.clone()).map_err(|e| TranslationError::Unresolved(format!("{}: {e:?}", name.to_text())))
}

/// The error of an option the kernel lacks.
fn unsupported(what: impl Into<String>) -> TranslationError {
    TranslationError::Unsupported(what.into())
}

#[cfg(test)]
mod tests;
