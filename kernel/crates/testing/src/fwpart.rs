//! The translation of a part file of the earlier code base (`.fwpart`, a JSON list of features) into a part of this
//! kernel: every feature becomes the feature of the kernel that does the same, built feature by feature, so that every
//! reference of a feature is resolved in the state of the kernel before it.
//!
//! | Old feature | Feature of the kernel |
//! |---|---|
//! | `sketch` | Sketch: its points and entities at the positions the old regeneration solved them to, no constraints |
//! | `sketch3d` | 3D Sketch: likewise, its points where it has them; a reference to the model in it is unsupported |
//! | `extrude`, `revolve`, `surfaceExtrude`, `surfaceRevolve` | Extrude, Revolve: solid or surface, not of a 3D sketch; a `surfaceExtrude` of `curves`, Edges and curve features, as an Extrude of those curves, its side from the picked `direction` or `located.direction` |
//! | `sweep`, `loft` | Sweep, Loft |
//! | `fillet`, `chamfer` | Fillet, Chamfer |
//! | `plane` | Plane: offset from a plane, through three points of its edges and points, or normal to a curve feature |
//! | `surfacePlanar`, `surfaceOffset`, `extend`, `trimSurface`, `knit`, `thicken` | Planar Surface, Offset Surface, Extend Surface, Trim Surface, Knit, Thicken |
//! | `shell` | Hollow |
//! | `moveFace` | Move Face: the distance as a magnitude, `flip` where the old sign and flip point into the material |
//! | `draft` | Draft: one per group of faces drafted to one angle, the old angle relative to each face made absolute |
//! | `moveBody`, `mirror`, `cpattern`, `lpattern` | Transform, Mirror, Circular and Linear Pattern |
//! | `deleteFace` | Delete Face, with "Delete and Patch" for the mode `patch`; the mode `fill` below |
//! | `deleteBody` | Delete Body |
//! | `rib` | Rib: the curves of the open chains of its sketch, one Rib per side they grow to |
//! | `fill` | meowNURBS, with a Knit after it for `merge` |
//! | `projectCurve` | Project Curve, rebuilt per run between its corners as the old one was rebuilt as one NURBS |
//! | `editCurve` | Edit Curve: its rebuild and its entries in the world as moves |
//! | `freeform` | Freeform: its faces, net and entries, each edge held by the old default (module `freeform`) |
//!
//! A filled surface, `fill`, is a meowNURBS through its edges and the curves of sketches, each edge with its own
//! continuity or that of the feature; every fairing of the old fill is the one of meowNURBS, and its tension has no
//! counterpart. With `merge`, the old fill was joined to the sheets its edges lie on, a solid where that closed them:
//! a Knit of those sheets and the fill after it, a solid where the knit sheet is closed. A Delete Face of the mode
//! `fill` is a Delete Face, a meowNURBS per hole the deletion leaves (a closed chain of the new boundary edges; the two
//! holes of one connected region of deleted faces that border different pieces of the rest are one band, a fill of
//! both chains) with the continuity of the edge points of the feature, else of the feature, and a Knit of the rest and
//! the fills: a solid where the body was a solid, else a solid where the knit sheet is closed.
//!
//! References name objects by the names of the earlier code base (`F2.C1`, the end cap of feature F2), which another
//! kernel does not reproduce, and an edge also by a point near it (`{"faces": [...], "at": [x, y, z]}`, which the old
//! regeneration takes only to choose among the edges of the faces named). So the file is first located by the earlier
//! code base: it regenerates the part and adds what its references resolve to, in space. An edge reference gets the
//! middle of the edge it resolved to (`edge`); every feature gets the block `located` with `faces` (per face name it
//! names, the interior points of the faces of that name in the state before the feature, with their normals; no point
//! where the old part has no such face, which the name then does not name), `sheets` (the same for the faces of the
//! sheets it names by their keys), for a sketch its `frame` and its solved `points`, for a thin extrude or revolve
//! with a wall on one side its `chains` (per chain the old regeneration offset, a point `at` in the middle of its
//! first piece and the unit vector `front` towards its old front there, in space), for a rib its `ribs` (per open
//! chain a point `at` of it and a point `inside` of the piece the old rib kept, in space), and `after` (the error
//! of the feature in the old regeneration and, for a plane, its frame); for a surface extrude whose file does not
//! tell the sign of its direction (curves without a `direction`, or an Edge as the `direction`) its `direction`, the
//! unit vector the first side of the old extrusion went along. A face is then the face of this kernel at such a
//! point, an edge the edge nearest to its point within [`locate::AT_REACH`] of the size of the part with as many faces
//! as the reference names (where edges lie on each other, the rim of a sheet on the edge of a solid, the one whose
//! faces the reference names). A name the file does not locate, an object that is not there or one that is not told
//! apart from another makes the translation fail.
//!
//! The variables of the old part become the table of the part, in the order of the file, their names and expressions
//! as they are (the grammar of the earlier code base is the language of the kernel); one the earlier code base could
//! not evaluate either (a bad name, a bad expression, a cycle) is left out, with a note, and one that mixes quantities,
//! which the earlier code base took, makes the part unsupported. A number of a feature given as `=…` follows its
//! expression where the kernel's number is the old one: the depth of an extrude (Extent, or First and Second for two
//! sides), the offset of a plane (Distance, composed as `-(…)` where the kernel measures it the other way) and the
//! count of a pattern (the first Count); an expression at another number makes the part unsupported. The old
//! regeneration evaluated every expression of a feature before it built it, so a feature with an expression without a
//! value failed there, as below. The dimensions of sketches follow no expression yet: a sketch comes without its
//! constraints.
//!
//! The old part holds one solid (all its lumps) and sheets by the feature that made them: an operation on the solid
//! acts on every solid of the kernel, a reference to a sheet by its feature takes the bodies of the kernel the
//! translation of that feature left; a solid a sheet feature makes (a knit, a thickening) joins the solids it touches
//! by a Boolean, as the old solid took it. A feature the old regeneration failed did nothing there: where features
//! follow it, it is suppressed (or left out where it cannot be translated, which a feature with an expression without
//! a value cannot), so that they build on what the old part had. A feature type, an option or a sketch entity the
//! kernel lacks makes the part unsupported, not failed: among them trimming both surfaces (`mutual`), a mirror of a
//! sheet that lies on its own image (which the old mirror trims again), a plane of a curve without three points that
//! span it (a circular edge without vertices), a knit with a tolerance of its own, cut thickening and rotating moves.
//!
//! An assembly file of the earlier code base (`kind: "assembly"`, or a file of inserts) is translated by
//! [`assembly::translate_fwassembly`], each embedded part by this translation.

pub mod assembly;
mod curves;
mod document;
mod freeform;
mod locate;
mod sketch;
mod solids;
mod surfaces;

use std::collections::BTreeMap;
use std::sync::Arc;

use pm_expression::{ExpressionError, Variable, VariableError, VariableTable};
use pm_features::prelude::*;
use pm_features::{BugSink, Feature, FeatureFailure, Part, State, ToolOperation};
use pm_naming::{Name, Reference, Token};
use pm_topology::{BodyId, BodyKind};
use serde_json::Value;

use crate::translator::{Translation, TranslationError, settle_tool};
use document::OldFeature;
use sketch::OldSketch;

/// The outcome of the translation of one old feature: done, or the failure of the feature of the kernel that stopped
/// the part.
type Step = Result<Result<(), FeatureFailure>, TranslationError>;

/// Translates the part file `text` of the earlier code base into a part whose bugs go to `sink`. The features are
/// inserted and regenerated one by one, up to the rollback of the file; the translation stops at the first feature of
/// the kernel that fails, which the result carries.
///
/// # Preconditions
/// None.
///
/// # Errors
/// [`TranslationError::Syntax`] for a file that is no part of the earlier code base; [`TranslationError::Unsupported`]
/// for a feature type, an option or an entity the kernel lacks, a variable that mixes quantities, and an expression at
/// a number that follows none in the kernel or whose value the number does not take; [`TranslationError::Query`] for
/// a reference that does not resolve to one object of the kernel.
///
/// # Cost
/// One regeneration per feature of the kernel, of that feature only, and per reference a pass over the faces or edges
/// of the bodies.
pub fn translate_fwpart(text: &str, sink: Arc<dyn BugSink>) -> Result<Translation, TranslationError> {
    let document: Value = serde_json::from_str(text).map_err(|e| TranslationError::Syntax(format!("not JSON: {e}")))?;
    if document.get("format").and_then(Value::as_str) != Some(document::FORMAT) {
        return Err(TranslationError::Syntax(format!("no {} file", document::FORMAT)));
    }
    let features = document
        .get("features")
        .and_then(Value::as_array)
        .ok_or_else(|| TranslationError::Syntax("no list of features".to_string()))?;
    let count = match document.get("rollback").and_then(Value::as_u64) {
        Some(rollback) => usize::try_from(rollback).map_or(features.len(), |r| r.min(features.len())),
        None => features.len(),
    };
    let (table, notes) = variable_table(&document)?;
    let mut part = Part::new(sink);
    part.set_variables(table, &[])
        .expect("the rows with errors are left out, and a part without features takes every valid table");
    let mut builder = Builder {
        part,
        sketches: BTreeMap::new(),
        planes: BTreeMap::new(),
        surfaces: BTreeMap::new(),
        features: BTreeMap::new(),
    };
    let active: Vec<OldFeature<'_>> = features[..count]
        .iter()
        .map(OldFeature::new)
        .collect::<Result<Vec<_>, _>>()?
        .into_iter()
        .filter(|f| !f.flag("suppressed"))
        .collect();
    for (k, feature) in active.iter().enumerate() {
        let followed = k + 1 < active.len();
        if let Err(failure) = builder.feature(feature, followed)? {
            return Ok(Translation {
                part: builder.part,
                result: Err(failure),
                notes,
            });
        }
    }
    Ok(Translation {
        part: builder.part,
        result: Ok(()),
        notes,
    })
}

/// The table of variables of the old part `document`, in the order of the file, and a note per variable left out: one
/// whose name or expression has an error, or that names one left out. A variable left out is one the earlier code base
/// could not evaluate either; what remains is a valid table, since a valid row names valid rows only.
///
/// # Errors
/// [`TranslationError::Syntax`] for variables that are no list of names and expressions;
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
            return Err(TranslationError::Syntax(format!("the variable {entry}")));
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

/// The state of a translation.
///
/// Invariant: every name in `sketches`, `planes` and `surfaces` is that of a feature or a body of `part` as the old
/// feature of the key left it. Established by the translation of each feature.
struct Builder {
    part: Part,
    /// Per id of an old sketch the sketch of the kernel it became.
    sketches: BTreeMap<String, OldSketch>,
    /// Per id of an old plane feature the name of the plane feature of the kernel.
    planes: BTreeMap<String, Name>,
    /// Per key of an old sheet (the id of the feature that made it) the names of the sheets of the kernel it became.
    surfaces: BTreeMap<String, Vec<Name>>,
    /// Per id of an old feature the names of the features of the kernel it became.
    features: BTreeMap<String, Vec<Name>>,
}

impl Builder {
    /// Translates one old feature and keeps the names of the features of the kernel it became.
    ///
    /// A feature the old regeneration failed did nothing in the old part: one the block `located` gives an error, or
    /// one with an expression without a value, which the old regeneration evaluated before it built the feature.
    /// Where features follow it (`followed`), they build on the part without it: its features of the kernel are
    /// suppressed, and one that cannot be translated is left out. The last feature stays as it is, so that the part
    /// asks the kernel what the old part asked.
    fn feature(&mut self, f: &OldFeature<'_>, followed: bool) -> Step {
        let values = self.part.variable_values();
        let unevaluated = f.expressions().into_iter().any(|text| {
            pm_expression::Expression::parse(text)
                .and_then(|e| e.evaluate(values))
                .is_err()
        });
        let failed_before = followed && (f.old_error().is_some() || unevaluated);
        let first = self.part.features().len();
        let kept = (self.sketches.clone(), self.planes.clone(), self.surfaces.clone());
        let step = self.translate(f);
        if failed_before {
            (self.sketches, self.planes, self.surfaces) = kept;
            if step.is_err() {
                while self.part.features().len() > first {
                    self.part.remove(self.part.features().len() - 1);
                }
            }
            for at in first..self.part.features().len() {
                self.part.suppress(at, true);
            }
            if first < self.part.features().len()
                && let Err(failure) = self.part.regenerate(first)
            {
                return Ok(Err(failure));
            }
            let made: Vec<Name> = self.part.features()[first..].iter().map(|x| x.name().clone()).collect();
            self.features.insert(f.id().to_string(), made);
            return Ok(Ok(()));
        }
        let made: Vec<Name> = self.part.features()[first..].iter().map(|x| x.name().clone()).collect();
        self.features.insert(f.id().to_string(), made);
        step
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
            "thicken" => self.thicken(f),
            "surfacePlanar" => self.planar_surface(f),
            "surfaceOffset" => self.offset_surface(f),
            "extend" => self.extend(f),
            "projectCurve" => self.project_curve(f),
            "editCurve" => self.edit_curve(f),
            "rib" => self.rib(f),
            "freeform" => self.freeform(f),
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
    /// [`TranslationError::Query`] if a solid cannot be referred to.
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
    /// ([`settle_tool`]): a tool that touches no solid stays a body of its own (the old solid holds it as a lump), and a
    /// removal that removes nothing changes nothing. `make` builds the feature from its name, the profile and the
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
    /// [`TranslationError::Query`] if no sheet of that key is there.
    fn surface(&self, key: &str) -> Result<Vec<Reference>, TranslationError> {
        let names = self
            .surfaces
            .get(key)
            .filter(|names| !names.is_empty())
            .ok_or_else(|| TranslationError::Query(format!("no surface {key}")))?;
        names.iter().map(|n| reference(self.state(), n.clone())).collect()
    }
}

/// The reference to the object named `name` in `state`.
///
/// # Errors
/// [`TranslationError::Query`] if the name does not resolve.
fn reference(state: &State, name: Name) -> Result<Reference, TranslationError> {
    Reference::new(state, name.clone()).map_err(|e| TranslationError::Query(format!("{}: {e:?}", name.to_text())))
}

/// The error of an option the kernel lacks.
fn unsupported(what: impl Into<String>) -> TranslationError {
    TranslationError::Unsupported(what.into())
}

#[cfg(test)]
mod tests;
