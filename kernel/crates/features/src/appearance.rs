//! The appearance of a part: how an application shows its faces, a look per face, per feature (for the faces it
//! created) and for the whole part. Only optics, no physical material: the look names a material of the application's
//! library by a code, which is a key to the kernel, with the settings that material takes.
//!
//! The faces of a face look follow from a reference to the face ([`Reference`]), as a feature follows the faces it
//! refers to: the look outlives a regeneration that renames, splits or merges the face. Those of a feature look follow
//! from the names of the faces, whose roots name the feature that created them, as the faces of a cosmetic thread do
//! ([`crate::ThreadEntry::faces`]). Neither is an attribute of the topology, which every operation would have to carry.
//!
//! A face shows the look of the first source that has one: its own, the feature that created it, the part.

use std::cmp::Ordering;

use pm_naming::{EntityKind, Name, NameBody, Reference};
use pm_numerics::compare_exact;
use pm_topology::FaceId;

use crate::copies::CopyOf;
use crate::reference::{FeaturesReference, Located, Need};
use crate::state::State;

/// The longest code of a material, in bytes: far beyond the codes of a library (`stainlessBrushed`), short enough
/// that a file or a message cannot be bloated by one.
pub const MATERIAL_CODE_MAX: usize = 64;

/// A direction along an axis of the world, the direction a print was built in.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum BuildDirection {
    /// +x.
    PlusX,
    /// −x.
    MinusX,
    /// +y.
    PlusY,
    /// −y.
    MinusY,
    /// +z.
    PlusZ,
    /// −z.
    MinusZ,
}

/// An axis of the world, along which the pattern of a look runs (the brush, the turning, the grain).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum LookAxis {
    /// The x axis.
    X,
    /// The y axis.
    Y,
    /// The z axis.
    Z,
}

/// How a face looks: a material of the application's library and the settings it takes, each optional (the
/// library's default where absent).
///
/// Invariant: none beyond its fields; [`Look::check`] says whether they are valid, and the part checks every look it
/// takes ([`crate::Part::set_appearance`]).
#[derive(Clone, Debug, PartialEq)]
pub struct Look {
    /// The code of the material in the application's library, e.g. `aluBrushed`: ASCII letters and digits, at most
    /// [`MATERIAL_CODE_MAX`] of them.
    pub material: String,
    /// The tint, linear red, green and blue from 0 to 1.
    pub color: Option<[f64; 3]>,
    /// The roughness of the surface, from 0 (polished) to 1 (matte).
    pub roughness: Option<f64>,
    /// The height of the layers of a print, in mm, above 0.
    pub layer: Option<f64>,
    /// The direction a print was built in.
    pub build_direction: Option<BuildDirection>,
    /// The axis the pattern runs along.
    pub axis: Option<LookAxis>,
    /// The diameter of the milling tool whose marks the surface shows, in mm, above 0.
    pub tool_diameter: Option<f64>,
    /// The size of the texture relative to the library's, above 0.
    pub scale: Option<f64>,
}

/// Why a look is not valid.
#[derive(Clone, Debug, PartialEq)]
pub enum LookError {
    /// The code of the material is empty, too long, or has a character other than an ASCII letter or digit.
    MaterialCode(String),
    /// A component of the colour lies outside [0, 1] or is not a number.
    Color(f64),
    /// The roughness lies outside [0, 1] or is not a number.
    Roughness(f64),
    /// The height of the layers is not above 0 and finite.
    Layer(f64),
    /// The diameter of the tool is not above 0 and finite.
    ToolDiameter(f64),
    /// The scale of the texture is not above 0 and finite.
    Scale(f64),
}

/// True if `value` lies in [0, 1].
fn unit(value: f64) -> bool {
    !value.is_nan()
        && compare_exact(value, 0.0, "a setting as given, checked against its range") != Ordering::Less
        && compare_exact(value, 1.0, "a setting as given, checked against its range") != Ordering::Greater
}

/// True if `value` is above 0 and finite.
fn positive(value: f64) -> bool {
    value.is_finite() && compare_exact(value, 0.0, "a setting as given, checked against its range") == Ordering::Greater
}

impl Look {
    /// A look of `material` with every setting the library's default.
    pub fn of(material: &str) -> Look {
        Look {
            material: material.to_string(),
            color: None,
            roughness: None,
            layer: None,
            build_direction: None,
            axis: None,
            tool_diameter: None,
            scale: None,
        }
    }

    /// `Ok` if every field is valid; otherwise the first that is not, in the order of the fields.
    ///
    /// # Errors
    /// The [`LookError`] of the first invalid field.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{Look, LookError};
    ///
    /// assert_eq!(Look::of("aluBrushed").check(), Ok(()));
    /// let bad = Look { roughness: Some(1.5), ..Look::of("abs") };
    /// assert_eq!(bad.check(), Err(LookError::Roughness(1.5)));
    /// assert!(matches!(Look::of("no spaces").check(), Err(LookError::MaterialCode(_))));
    /// ```
    pub fn check(&self) -> Result<(), LookError> {
        let code = &self.material;
        if code.is_empty() || code.len() > MATERIAL_CODE_MAX || !code.bytes().all(|b| b.is_ascii_alphanumeric()) {
            return Err(LookError::MaterialCode(code.clone()));
        }
        if let Some(c) = self.color.into_iter().flatten().find(|&c| !unit(c)) {
            return Err(LookError::Color(c));
        }
        if let Some(r) = self.roughness.filter(|&r| !unit(r)) {
            return Err(LookError::Roughness(r));
        }
        if let Some(l) = self.layer.filter(|&l| !positive(l)) {
            return Err(LookError::Layer(l));
        }
        if let Some(d) = self.tool_diameter.filter(|&d| !positive(d)) {
            return Err(LookError::ToolDiameter(d));
        }
        if let Some(s) = self.scale.filter(|&s| !positive(s)) {
            return Err(LookError::Scale(s));
        }
        Ok(())
    }
}

/// What a look is set for.
#[derive(Clone, Debug, PartialEq)]
pub enum AppearanceTarget {
    /// The whole part.
    Part,
    /// The faces these features created.
    Features(Vec<Name>),
    /// These faces, by references made in the state the user picked them in.
    Faces(Vec<Reference>),
}

/// The looks of a part.
///
/// Invariant: every look is valid ([`Look::check`]); a feature appears at most once in `features`, a reference at
/// most once in `faces` (by its name), in the order they were first set. Established by [`Appearance::set`].
///
/// # Cost
/// A look is some 100 bytes; a part has a handful. Shared between the clones of a part.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Appearance {
    part: Option<Look>,
    features: Vec<(Name, Look)>,
    faces: Vec<(Reference, Look)>,
}

impl Appearance {
    /// The appearance of stored looks, e.g. read from a file.
    ///
    /// # Preconditions
    /// Every look is valid; no feature and no reference appears twice.
    pub fn restore(part: Option<Look>, features: Vec<(Name, Look)>, faces: Vec<(Reference, Look)>) -> Appearance {
        let appearance = Appearance { part, features, faces };
        for look in appearance.looks() {
            assert!(look.check().is_ok(), "a stored look is valid, got {look:?}");
        }
        for (i, (name, _)) in appearance.features.iter().enumerate() {
            assert!(
                appearance.features[..i].iter().all(|(n, _)| n != name),
                "{} has one look",
                name.to_text()
            );
        }
        appearance
    }

    /// True if no look is set.
    pub fn is_empty(&self) -> bool {
        self.part.is_none() && self.features.is_empty() && self.faces.is_empty()
    }

    /// The look of the part.
    pub fn part(&self) -> Option<&Look> {
        self.part.as_ref()
    }

    /// The looks of features, by the name of the feature, in the order they were set.
    pub fn features(&self) -> &[(Name, Look)] {
        &self.features
    }

    /// The looks of faces, by the reference to the face, in the order they were set.
    pub fn faces(&self) -> &[(Reference, Look)] {
        &self.faces
    }

    /// Every look, the part's first.
    fn looks(&self) -> impl Iterator<Item = &Look> {
        self.part
            .iter()
            .chain(self.features.iter().map(|(_, l)| l))
            .chain(self.faces.iter().map(|(_, l)| l))
    }

    /// Sets `look` for `target`, or clears the looks of `target` where `look` is none. A feature or a face that has a
    /// look gets the new one in its place.
    ///
    /// # Preconditions
    /// `look` is valid; the references of `target` are references to faces.
    pub fn set(&mut self, target: &AppearanceTarget, look: Option<&Look>) {
        if let Some(look) = look {
            assert!(look.check().is_ok(), "a look set is valid, got {look:?}");
        }
        match target {
            AppearanceTarget::Part => self.part = look.cloned(),
            AppearanceTarget::Features(names) => {
                for name in names {
                    set_keyed(&mut self.features, name, look, |a, b| a == b);
                }
            }
            AppearanceTarget::Faces(references) => {
                for reference in references {
                    assert!(
                        reference.kind() == EntityKind::Face,
                        "a look is set for faces, got a reference of kind {:?}",
                        reference.kind()
                    );
                    set_keyed(&mut self.faces, reference, look, |a, b| a.name() == b.name());
                }
            }
        }
    }

    /// Drops the look of the feature `name`, e.g. when the feature is removed.
    pub fn forget_feature(&mut self, name: &Name) {
        self.features.retain(|(n, _)| n != name);
    }

    /// The look of every face of the bodies of `state` that has one, by precedence: the look of the face itself (the
    /// last that was set where several references hit it), else the look of the feature that created it (of the first
    /// root of its name that a feature with a look created), else, for the copy of a face made by a pattern or a mirror
    /// that propagates visual properties ([`State::propagates`]), the look its original has by the same precedence
    /// (the original found by its name in `state`, or, where it is gone, by the feature that created it), else the
    /// look of the part. Ascending by ID of the face.
    ///
    /// # Cost
    /// Per face reference its resolution ([`FeaturesReference::resolve`]); per face of the state the roots of its name
    /// against the features with looks, and per copy that propagates the lookup of its original; one allocation for
    /// the result.
    pub fn resolve(&self, state: &State) -> Vec<(FaceId, &Look)> {
        let world = state.world();
        let mut own: Vec<(FaceId, &Look)> = Vec::new();
        for (reference, look) in &self.faces {
            // A face the reference no longer finds, or not clearly, shows no look of its own.
            let Ok(resolution) = reference.resolve(state, Need::Many) else {
                continue;
            };
            for hit in resolution.hits {
                if let Located::Face(face) = hit {
                    own.retain(|(f, _)| *f != face);
                    own.push((face, look));
                }
            }
        }
        let mut faces: Vec<(FaceId, &Look)> = state
            .bodies()
            .iter()
            .flat_map(|&b| world.body(b).faces())
            .filter_map(|face| {
                let id = face.id();
                own_look(&own, id)
                    .or_else(|| self.creator_look(face.name()))
                    .or_else(|| self.propagated_look(state, &own, face.name()))
                    .or(self.part.as_ref())
                    .map(|look| (id, look))
            })
            .collect();
        faces.sort_by_key(|(face, _)| *face);
        faces
    }

    /// The look the original of the face named `name` has, if `name` is the name of a copy made by a pattern or a
    /// mirror that propagates visual properties: of the face of the original in `state` itself, else of the feature
    /// that created the original, else the look its own original propagates; none otherwise.
    ///
    /// # Cost
    /// Per copy along the chain of originals its lookup in the index of `state`.
    fn propagated_look<'s>(&'s self, state: &State, own: &[(FaceId, &'s Look)], name: &Name) -> Option<&'s Look> {
        let mut name = name.clone();
        loop {
            let (copy, original) = CopyOf::of_name(&name)?;
            if !state.propagates(&copy.owner) {
                return None;
            }
            let face = match state.locate(&original) {
                Some(Located::Face(face)) => own_look(own, face),
                _ => None,
            };
            if let Some(look) = face.or_else(|| self.creator_look(&original)) {
                return Some(look);
            }
            name = original;
        }
    }

    /// The look of the feature that created the face named `name`: of the first part of its root (by name order; the
    /// root itself if it is not merged) created by a feature with a look.
    fn creator_look(&self, name: &Name) -> Option<&Look> {
        if self.features.is_empty() {
            return None;
        }
        name.root().parts().iter().find_map(|part| match part.body() {
            NameBody::Created { creator, .. } => self
                .features
                .iter()
                .find(|(feature, _)| feature == creator)
                .map(|(_, look)| look),
            _ => None,
        })
    }
}

/// The look set for the face `face` itself among `own`.
fn own_look<'s>(own: &[(FaceId, &'s Look)], face: FaceId) -> Option<&'s Look> {
    own.iter().find(|(f, _)| *f == face).map(|(_, look)| *look)
}

/// Sets or clears the look of `key` in `entries`, keyed by `same`: in its place if it has one, at the end otherwise.
fn set_keyed<K: Clone>(entries: &mut Vec<(K, Look)>, key: &K, look: Option<&Look>, same: impl Fn(&K, &K) -> bool) {
    let at = entries.iter().position(|(k, _)| same(k, key));
    match (at, look) {
        (Some(i), Some(look)) => entries[i].1 = look.clone(),
        (Some(i), None) => {
            entries.remove(i);
        }
        (None, Some(look)) => entries.push((key.clone(), look.clone())),
        (None, None) => {}
    }
}
