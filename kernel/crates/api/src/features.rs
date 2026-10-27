//! The features on the wire: the one place where a [`FeatureSpec`] becomes a feature of the kernel and back, where a
//! [`FeatureEdit`] changes a part, and where a part becomes a [`PartView`].

use pm_features::prelude::*;
use pm_features::{
    BasePlane as KernelPlane, BooleanFeature, BooleanSpec, EndCondition as KernelEnd, ExtrudeExtent as KernelExtent,
    ExtrudeFeature, ExtrudeOperation as KernelOperation, Feature, FeatureFailure, Part, ReferenceError, SketchFeature,
    SketchPlacement as KernelPlacement, State,
};
use pm_naming::{Reference, Token};
use pm_protocol::NameId;
use pm_protocol::feature::{
    BasePlane, BooleanOperation, EndCondition, ExtrudeExtent, ExtrudeOperation, FeatureSpec, SketchPlacement,
};
use pm_protocol::part::{BasePlaneView, FeatureEdit, FeatureStatus, FeatureView, PartView};
use pm_sketch::Sketch;

use crate::errors::{Refusal, error_view};
use crate::names::NameTable;
use crate::sketch::{frame_view, known};

/// The base planes, in the order the UI lists them.
pub const BASE_PLANES: [BasePlane; 3] = [BasePlane::Top, BasePlane::Front, BasePlane::Right];

/// The kernel's base plane.
pub fn kernel_plane(plane: BasePlane) -> KernelPlane {
    match plane {
        BasePlane::Top => KernelPlane::Top,
        BasePlane::Front => KernelPlane::Front,
        BasePlane::Right => KernelPlane::Right,
    }
}

/// The wire form of a base plane.
pub fn wire_plane(plane: KernelPlane) -> BasePlane {
    match plane {
        KernelPlane::Top => BasePlane::Top,
        KernelPlane::Front => BasePlane::Front,
        KernelPlane::Right => BasePlane::Right,
    }
}

/// The base planes with their frames, for the handshake.
pub fn base_plane_views() -> Vec<BasePlaneView> {
    BASE_PLANES
        .iter()
        .map(|&plane| BasePlaneView {
            plane,
            frame: frame_view(&kernel_plane(plane).frame(false)),
        })
        .collect()
}

/// The part as the feature tree shows it: every feature with its parameters and how its last regeneration went,
/// `failure` being the failure of that regeneration.
///
/// # Cost
/// O(features), plus the numbering of new names.
pub fn part_view(
    part: &Part,
    failure: Option<&FeatureFailure>,
    can_undo: bool,
    can_redo: bool,
    names: &mut NameTable,
) -> PartView {
    let computed = part.first_uncomputed().unwrap_or(part.rollback());
    let features = part
        .features()
        .iter()
        .enumerate()
        .map(|(at, feature)| FeatureView {
            name: names.id(feature.name()),
            spec: feature_spec(feature, names),
            suppressed: feature.is_suppressed(),
            hidden: matches!(feature, Feature::Sketch(f) if f.is_hidden()),
            status: match failure {
                _ if at < computed => FeatureStatus::Ok,
                Some(f) if f.feature == at => FeatureStatus::Failed {
                    error: error_view(&f.error, names),
                },
                _ => FeatureStatus::NotComputed,
            },
        })
        .collect();
    PartView {
        features,
        rollback: index(part.rollback()),
        can_undo,
        can_redo,
    }
}

/// A position in the list of features as the wire counts it; a part has far fewer than `u32::MAX` features.
fn index(at: usize) -> u32 {
    u32::try_from(at).expect("a part has fewer than u32::MAX features")
}

/// The parameters of a feature as the UI sets them.
pub fn feature_spec(feature: &Feature, names: &mut NameTable) -> FeatureSpec {
    match feature {
        Feature::Sketch(f) => FeatureSpec::Sketch {
            placement: match f.placement() {
                KernelPlacement::Base(plane) => SketchPlacement::Base {
                    plane: wire_plane(*plane),
                },
                KernelPlacement::OnFace(face) => SketchPlacement::OnFace {
                    face: names.id(face.name()),
                },
            },
            flip: f.flip(),
        },
        Feature::Extrude(f) => FeatureSpec::Extrude {
            regions: f.regions().iter().map(|r| names.id(r.name())).collect(),
            extent: match f.extent() {
                KernelExtent::OneSide(end) => ExtrudeExtent::OneSide {
                    end: end_view(end, names),
                },
                KernelExtent::TwoSides { first, second } => ExtrudeExtent::TwoSides {
                    first: end_view(first, names),
                    second: end_view(second, names),
                },
                KernelExtent::Symmetric(length) => ExtrudeExtent::Symmetric { length: *length },
            },
            flip: f.flip(),
            operation: {
                let mut scope = |refs: &[Reference]| refs.iter().map(|r| names.id(r.name())).collect();
                match f.operation() {
                    KernelOperation::NewBody => ExtrudeOperation::NewBody,
                    KernelOperation::Add(refs) => ExtrudeOperation::Add { scope: scope(refs) },
                    KernelOperation::Remove(refs) => ExtrudeOperation::Remove { scope: scope(refs) },
                    KernelOperation::Intersect(refs) => ExtrudeOperation::Intersect { scope: scope(refs) },
                }
            },
        },
        Feature::Boolean(f) => {
            let mut ids = |refs: &[Reference]| refs.iter().map(|r| names.id(r.name())).collect();
            FeatureSpec::Boolean {
                operation: match f.spec() {
                    BooleanSpec::Unite(bodies) => BooleanOperation::Unite { bodies: ids(bodies) },
                    BooleanSpec::Subtract {
                        targets,
                        tools,
                        keep_tools,
                    } => BooleanOperation::Subtract {
                        targets: ids(targets),
                        tools: ids(tools),
                        keep_tools: *keep_tools,
                    },
                    BooleanSpec::Intersect(bodies) => BooleanOperation::Intersect { bodies: ids(bodies) },
                },
            }
        }
    }
}

/// The wire form of an end condition.
fn end_view(end: &KernelEnd, names: &mut NameTable) -> EndCondition {
    match end {
        KernelEnd::Blind(length) => EndCondition::Blind { length: *length },
        KernelEnd::UpToVertex(vertex) => EndCondition::UpToVertex {
            vertex: names.id(vertex.name()),
        },
    }
}

/// The kind of feature the parameters describe, the token of its name.
///
/// # Errors
/// [`Refusal::Unsupported`] for a kind without an implementation: fillets (`Feature.Fillet`).
fn kind_of(spec: &FeatureSpec) -> Result<Token, Refusal> {
    match spec {
        FeatureSpec::Sketch { .. } => Ok(Token::Sketch),
        FeatureSpec::Extrude { .. } => Ok(Token::Extrude),
        FeatureSpec::Boolean { .. } => Ok(Token::Boolean),
        FeatureSpec::Fillet { .. } => Err(Refusal::Unsupported("Feature.Fillet")),
    }
}

/// The feature named `name` with the parameters `spec`; its references are made in `input`, the state the feature
/// regenerates on, which is only computed if the parameters have references. A sketch keeps the content of `previous` (applying the spec to an existing sketch feature changes
/// only where it lies); a new sketch is empty.
///
/// # Errors
/// [`Refusal::Unsupported`] for fillets and for extrusions that unite, subtract or intersect
/// (`Feature.Extrude.Add`, `.Remove`, `.Intersect`), which need the boolean; [`Refusal::BadRequest`] for an
/// extrusion without regions, a name the session did not give, or one whose object is not in `input`;
/// [`Refusal::Reference`] for an object that cannot be found again reliably.
pub fn build_feature(
    spec: &FeatureSpec,
    name: pm_naming::Name,
    previous: Option<&Feature>,
    input: &mut Input<'_>,
    names: &NameTable,
) -> Result<Feature, Refusal> {
    match spec {
        FeatureSpec::Sketch { placement, flip } => {
            let placement = match placement {
                SketchPlacement::Base { plane } => KernelPlacement::Base(kernel_plane(*plane)),
                SketchPlacement::OnFace { face } => KernelPlacement::OnFace(reference(*face, input, names)?),
            };
            // The frame of the stored sketch does not matter: the feature places the sketch at every regeneration,
            // and a new sketch has no coordinates yet. The frame of Top is a right-handed one at hand.
            let sketch = match previous {
                Some(Feature::Sketch(f)) => f.sketch().clone(),
                _ => Sketch::new(name.clone(), KernelPlane::Top.frame(false)),
            };
            Ok(Feature::Sketch(SketchFeature::new(name, placement, *flip, sketch)))
        }
        FeatureSpec::Extrude {
            regions,
            extent,
            flip,
            operation,
        } => {
            if regions.is_empty() {
                return Err(Refusal::BadRequest(
                    "an extrusion extrudes at least one region".to_string(),
                ));
            }
            let regions = regions
                .iter()
                .map(|&r| reference(r, input, names))
                .collect::<Result<Vec<_>, _>>()?;
            let mut end = |end: &EndCondition| -> Result<KernelEnd, Refusal> {
                Ok(match end {
                    EndCondition::Blind { length } => KernelEnd::Blind(*length),
                    EndCondition::UpToVertex { vertex } => KernelEnd::UpToVertex(reference(*vertex, input, names)?),
                })
            };
            let extent = match extent {
                ExtrudeExtent::OneSide { end: e } => KernelExtent::OneSide(end(e)?),
                ExtrudeExtent::TwoSides { first, second } => KernelExtent::TwoSides {
                    first: end(first)?,
                    second: end(second)?,
                },
                ExtrudeExtent::Symmetric { length } => KernelExtent::Symmetric(*length),
            };
            let mut scope = |ids: &[NameId]| -> Result<Vec<Reference>, Refusal> {
                ids.iter().map(|&id| reference(id, input, names)).collect()
            };
            let operation = match operation {
                ExtrudeOperation::NewBody => KernelOperation::NewBody,
                ExtrudeOperation::Add { scope: ids } => KernelOperation::Add(scope(ids)?),
                ExtrudeOperation::Remove { scope: ids } => KernelOperation::Remove(scope(ids)?),
                ExtrudeOperation::Intersect { scope: ids } => KernelOperation::Intersect(scope(ids)?),
            };
            Ok(Feature::Extrude(ExtrudeFeature::new(
                name, regions, extent, *flip, operation,
            )))
        }
        FeatureSpec::Boolean { operation } => {
            let mut list = |ids: &[NameId]| -> Result<Vec<Reference>, Refusal> {
                ids.iter().map(|&id| reference(id, input, names)).collect()
            };
            let spec = match operation {
                BooleanOperation::Unite { bodies } => BooleanSpec::Unite(list(bodies)?),
                BooleanOperation::Subtract {
                    targets,
                    tools,
                    keep_tools,
                } => BooleanSpec::Subtract {
                    targets: list(targets)?,
                    tools: list(tools)?,
                    keep_tools: *keep_tools,
                },
                BooleanOperation::Intersect { bodies } => BooleanSpec::Intersect(list(bodies)?),
            };
            Ok(Feature::Boolean(BooleanFeature::new(name, spec)))
        }
        FeatureSpec::Fillet { .. } => Err(Refusal::Unsupported("Feature.Fillet")),
    }
}

/// The code of the refusal of a reference to an object the session knows but the input of the feature does not: one
/// the feature itself creates (e.g. a vertex of its own preview) or a later feature. A choice of the user, not an
/// error of the application, so a code of its own instead of a bad request.
pub const NOT_IN_INPUT: &str = "Reference.NotInInput";

/// The reference to the object named `id` in `input`.
///
/// # Errors
/// [`Refusal::WrongState`] with [`NOT_IN_INPUT`] if the object is not in the input of the feature;
/// [`Refusal::Reference`] if it cannot be found again reliably; [`Refusal::BadRequest`] for a number the session never
/// gave.
fn reference(id: NameId, input: &mut Input<'_>, names: &NameTable) -> Result<Reference, Refusal> {
    let name = known(id, names)?;
    Reference::new(input.state()?, name.clone()).map_err(|error| match error {
        ReferenceError::Lost => Refusal::WrongState(NOT_IN_INPUT),
        other => Refusal::Reference(other),
    })
}

/// Every name a change of the feature list refers to, in the order of its fields, each once.
pub fn names_in_edit(edit: &FeatureEdit) -> Vec<NameId> {
    let mut found = Vec::new();
    let spec = match edit {
        FeatureEdit::Insert { spec } => Some(spec),
        FeatureEdit::Replace { feature, spec } => {
            found.push(*feature);
            Some(spec)
        }
        FeatureEdit::Remove { feature }
        | FeatureEdit::Move { feature, .. }
        | FeatureEdit::Suppress { feature, .. }
        | FeatureEdit::HideSketch { feature, .. } => {
            found.push(*feature);
            None
        }
        FeatureEdit::SetRollback { .. } => None,
    };
    match spec {
        Some(FeatureSpec::Sketch {
            placement: SketchPlacement::OnFace { face },
            ..
        }) => found.push(*face),
        Some(FeatureSpec::Sketch { .. }) => {}
        Some(FeatureSpec::Extrude {
            regions,
            extent,
            operation,
            ..
        }) => {
            found.extend(regions);
            let ends = match extent {
                ExtrudeExtent::OneSide { end } => vec![end],
                ExtrudeExtent::TwoSides { first, second } => vec![first, second],
                ExtrudeExtent::Symmetric { .. } => vec![],
            };
            for end in ends {
                if let EndCondition::UpToVertex { vertex } = end {
                    found.push(*vertex);
                }
            }
            match operation {
                ExtrudeOperation::NewBody => {}
                ExtrudeOperation::Add { scope }
                | ExtrudeOperation::Remove { scope }
                | ExtrudeOperation::Intersect { scope } => found.extend(scope),
            }
        }
        Some(FeatureSpec::Boolean { operation }) => match operation {
            BooleanOperation::Unite { bodies } | BooleanOperation::Intersect { bodies } => found.extend(bodies),
            BooleanOperation::Subtract { targets, tools, .. } => found.extend(targets.iter().chain(tools)),
        },
        Some(FeatureSpec::Fillet { sets, .. }) => found.extend(sets.iter().flat_map(|s| s.targets.iter().copied())),
        None => {}
    }
    let mut seen = std::collections::BTreeSet::new();
    found.retain(|id| seen.insert(*id));
    found
}

/// The index of the feature named `id`.
///
/// # Errors
/// [`Refusal::BadRequest`] if the name is no feature of the part.
pub fn feature_at(part: &Part, id: NameId, names: &NameTable) -> Result<usize, Refusal> {
    let name = known(id, names)?;
    part.position(&name)
        .ok_or_else(|| Refusal::BadRequest(format!("{} is no feature of the part", name.to_text())))
}

/// The input of `features[at]` (the empty state for the first), the state its references are made in. Computed when
/// a reference asks for it, on a clone of the part if the part has not computed it, e.g. behind the rollback marker.
pub struct Input<'a> {
    part: &'a Part,
    at: usize,
    state: Option<State>,
}

impl<'a> Input<'a> {
    /// The input of `part.features()[at]`, or of a feature inserted at `at`.
    pub fn new(part: &'a Part, at: usize) -> Input<'a> {
        Input { part, at, state: None }
    }

    /// The state.
    ///
    /// # Errors
    /// [`Refusal::WrongState`] with `InputComputed` if a feature before fails, so that the input does not exist.
    ///
    /// # Cost
    /// The first time a clone of the state (O(bodies + sketches)) and, if it is not computed, the regeneration of the
    /// features before.
    pub fn state(&mut self) -> Result<&State, Refusal> {
        if self.state.is_none() {
            let state = match self.part.state_before(self.at) {
                Some(state) => state.clone(),
                None => {
                    let mut clone = self.part.clone();
                    clone.set_rollback(self.at);
                    if let Some(from) = clone.first_uncomputed() {
                        clone
                            .regenerate(from)
                            .map_err(|_| Refusal::WrongState("InputComputed"))?;
                    }
                    clone
                        .state_before(self.at)
                        .expect("every feature before the marker is computed after a successful regeneration")
                        .clone()
                }
            };
            self.state = Some(state);
        }
        Ok(self.state.as_ref().expect("set above"))
    }
}

/// The sketch feature at `at`.
///
/// # Preconditions
/// `at` < the number of features.
///
/// # Errors
/// [`Refusal::BadRequest`] if the feature there is no sketch feature.
pub fn sketch_feature(part: &Part, at: usize) -> Result<&SketchFeature, Refusal> {
    match &part.features()[at] {
        Feature::Sketch(f) => Ok(f),
        other => Err(Refusal::BadRequest(format!(
            "{} is no sketch feature",
            other.name().to_text()
        ))),
    }
}

/// Applies an edit to the part; the caller regenerates it.
///
/// # Errors
/// [`Refusal::BadRequest`] for a feature that does not exist, a sketch to hide that is no sketch feature or a
/// position outside the list, and those of [`build_feature`] and [`Input::state`]; [`Refusal::Reorder`] for a feature
/// that cannot move there.
///
/// # Cost
/// The input of the changed feature if its parameters have references (see [`Input::state`]) plus O(features).
pub fn apply_edit(part: &mut Part, edit: &FeatureEdit, names: &NameTable) -> Result<(), Refusal> {
    match edit {
        FeatureEdit::Insert { spec } => {
            let kind = kind_of(spec)?;
            let name = part.new_feature_name(kind);
            let feature = build_feature(spec, name, None, &mut Input::new(part, part.rollback()), names)?;
            part.insert(feature);
        }
        FeatureEdit::Replace { feature, spec } => {
            let at = feature_at(part, *feature, names)?;
            let old = &part.features()[at];
            if kind_of(spec)? != old.kind() {
                return Err(Refusal::BadRequest(format!(
                    "the parameters of {} are of another kind",
                    old.name().to_text()
                )));
            }
            let old = old.clone();
            let mut new = build_feature(spec, old.name().clone(), Some(&old), &mut Input::new(part, at), names)?;
            new.adopt_settings(&old);
            part.replace(at, new);
        }
        FeatureEdit::Remove { feature } => {
            let at = feature_at(part, *feature, names)?;
            part.remove(at);
        }
        FeatureEdit::Move { feature, to } => {
            let at = feature_at(part, *feature, names)?;
            let to = *to as usize;
            if to >= part.features().len() {
                return Err(Refusal::BadRequest(format!("position {to} lies outside the list")));
            }
            part.move_feature(at, to).map_err(Refusal::Reorder)?;
        }
        FeatureEdit::Suppress { feature, suppressed } => {
            let at = feature_at(part, *feature, names)?;
            part.suppress(at, *suppressed);
        }
        FeatureEdit::HideSketch { feature, hidden } => {
            let at = feature_at(part, *feature, names)?;
            sketch_feature(part, at)?;
            part.hide_sketch(at, *hidden);
        }
        FeatureEdit::SetRollback { position } => {
            let position = *position as usize;
            if position > part.features().len() {
                return Err(Refusal::BadRequest(format!(
                    "the marker {position} lies outside the list"
                )));
            }
            part.set_rollback(position);
        }
    }
    Ok(())
}
