//! The appearance of the part on the wire: the one place where looks of the kernel and of the protocol are converted,
//! where an edit of the looks is applied, and where the looks of the faces of a view are resolved.

use pm_features::{
    Appearance, AppearanceTarget as KernelTarget, BuildDirection as KernelDirection, FeaturesReference, Located, Look,
    LookAxis as KernelAxis, Part, State,
};
use pm_naming::{Name, Reference};
use pm_numerics::equal_exact;
use pm_protocol::NameId;
use pm_protocol::appearance::{
    AppearanceTarget, AppearanceView, BuildDirection, FaceLookView, FacesLookView, FeatureLookView, LookAxis, LookView,
};

use crate::errors::Refusal;
use crate::features::feature_at;
use crate::names::NameTable;
use crate::sketch::known;

/// The wire form of a look.
pub fn look_view(look: &Look) -> LookView {
    LookView {
        material: look.material.clone(),
        color: look.color,
        roughness: look.roughness,
        layer: look.layer,
        build_direction: look.build_direction.map(|d| match d {
            KernelDirection::PlusX => BuildDirection::PlusX,
            KernelDirection::MinusX => BuildDirection::MinusX,
            KernelDirection::PlusY => BuildDirection::PlusY,
            KernelDirection::MinusY => BuildDirection::MinusY,
            KernelDirection::PlusZ => BuildDirection::PlusZ,
            KernelDirection::MinusZ => BuildDirection::MinusZ,
        }),
        axis: look.axis.map(|a| match a {
            KernelAxis::X => LookAxis::X,
            KernelAxis::Y => LookAxis::Y,
            KernelAxis::Z => LookAxis::Z,
        }),
        tool_diameter: look.tool_diameter,
        scale: look.scale,
    }
}

/// The kernel's look of the wire, not yet checked.
pub fn kernel_look(look: &LookView) -> Look {
    Look {
        material: look.material.clone(),
        color: look.color,
        roughness: look.roughness,
        layer: look.layer,
        build_direction: look.build_direction.map(|d| match d {
            BuildDirection::PlusX => KernelDirection::PlusX,
            BuildDirection::MinusX => KernelDirection::MinusX,
            BuildDirection::PlusY => KernelDirection::PlusY,
            BuildDirection::MinusY => KernelDirection::MinusY,
            BuildDirection::PlusZ => KernelDirection::PlusZ,
            BuildDirection::MinusZ => KernelDirection::MinusZ,
        }),
        axis: look.axis.map(|a| match a {
            LookAxis::X => KernelAxis::X,
            LookAxis::Y => KernelAxis::Y,
            LookAxis::Z => KernelAxis::Z,
        }),
        tool_diameter: look.tool_diameter,
        scale: look.scale,
    }
}

/// Sets `look` for `target` of `part`, or clears the looks of `target` where `look` is none: the features by their
/// names, the faces by references made in the state the main view shows. Nothing is regenerated.
///
/// # Errors
/// [`Refusal::BadRequest`] for a number the session never gave or a name that is no feature; [`Refusal::Reference`]
/// for a face the state does not have or cannot find again ([`pm_features::ReferenceError::WrongKind`] for an object
/// that is no face); [`Refusal::Look`] for a look that is not valid.
///
/// # Cost
/// Per feature its position in the list, per face a reference ([`FeaturesReference::new`]); O(looks) to set them.
pub fn set_appearance(
    part: &mut Part,
    target: &AppearanceTarget,
    look: Option<&LookView>,
    names: &NameTable,
) -> Result<(), Refusal> {
    let target = match target {
        AppearanceTarget::Part => KernelTarget::Part,
        AppearanceTarget::Features { features } => KernelTarget::Features(
            features
                .iter()
                .map(|&id| feature_at(part, id, names).map(|at| part.features()[at].name().clone()))
                .collect::<Result<Vec<Name>, Refusal>>()?,
        ),
        AppearanceTarget::Faces { faces } => {
            let state = part.current();
            KernelTarget::Faces(
                faces
                    .iter()
                    .map(|&id| face_reference(state, id, names))
                    .collect::<Result<Vec<Reference>, Refusal>>()?,
            )
        }
    };
    let look = look.map(kernel_look);
    part.set_appearance(&target, look.as_ref()).map_err(Refusal::Look)
}

/// A reference to the face `id` of `state`.
fn face_reference(state: &State, id: NameId, names: &NameTable) -> Result<Reference, Refusal> {
    let name = known(id, names)?;
    match state.locate(&name) {
        Some(Located::Face(_)) => Reference::new(state, name).map_err(Refusal::Reference),
        Some(_) => Err(Refusal::Reference(pm_features::ReferenceError::WrongKind)),
        None => Err(Refusal::Reference(pm_features::ReferenceError::Lost)),
    }
}

/// The looks `appearance` keeps, as the Appearance page shows them: the faces of each face look in `state`.
///
/// # Cost
/// A resolution per face look ([`FeaturesReference::resolve`]), plus the numbering of new names.
pub fn appearance_view(appearance: &Appearance, state: &State, names: &mut NameTable) -> AppearanceView {
    AppearanceView {
        part: appearance.part().map(look_view),
        features: appearance
            .features()
            .iter()
            .map(|(feature, look)| FeatureLookView {
                feature: names.id(feature),
                look: look_view(look),
            })
            .collect(),
        faces: appearance
            .faces()
            .iter()
            .map(|(reference, look)| FacesLookView {
                faces: reference.resolve(state, pm_features::Need::Many).map_or_else(
                    |_| Vec::new(),
                    |resolution| {
                        state
                            .world()
                            .model_faces_of(
                                resolution
                                    .hits
                                    .iter()
                                    .filter_map(|hit| if let Located::Face(id) = hit { Some(*id) } else { None }),
                            )
                            .map(|face| names.id(&face.name()))
                            .collect()
                    },
                ),
                look: look_view(look),
            })
            .collect(),
    }
}

/// The looks the faces of `state` show by `appearance` ([`Appearance::resolve`]), each once, and per face the index of
/// its look, ascending by face as the state orders them.
///
/// # Cost
/// That of [`Appearance::resolve`], O(faces × looks) to share equal looks, plus the numbering of new names.
pub fn face_looks(appearance: &Appearance, state: &State, names: &mut NameTable) -> (Vec<LookView>, Vec<FaceLookView>) {
    let world = state.world();
    let mut looks: Vec<&Look> = Vec::new();
    let mut faces = Vec::new();
    let resolved = appearance.resolve(state);
    let mut seen = std::collections::BTreeSet::new();
    for (face, look) in resolved {
        if seen.contains(&face) {
            continue;
        }
        let region = world.face(face).model_face();
        seen.extend(region.charts().map(|chart| chart.id()));
        let index = match looks
            .iter()
            .position(|l| equal_exact(*l, look, "looks as stored, equal exactly where they were set alike"))
        {
            Some(i) => i,
            None => {
                looks.push(look);
                looks.len() - 1
            }
        };
        faces.push(FaceLookView {
            face: names.id(&region.name()),
            look: u32::try_from(index).expect("a part has fewer than u32::MAX looks"),
        });
    }
    (looks.into_iter().map(look_view).collect(), faces)
}
