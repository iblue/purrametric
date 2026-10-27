//! The boolean feature: unites, subtracts or intersects bodies of the part. It creates no faces, only pieces of
//! existing ones, which keep their names.

use pm_naming::{Name, Reference};
use pm_operations::BoolOp;
use pm_topology::BodyId;

use crate::error::{FeatureError, ParameterError};
use crate::feature::FeatureHeader;
use crate::regeneration::Regeneration;

/// What a boolean feature does with which bodies. The forms follow what the user means: in a union and an
/// intersection all bodies are equal, in a subtraction not.
#[derive(Clone, Debug, PartialEq)]
pub enum BooleanSpec {
    /// All bodies united; at least two.
    Unite(Vec<Reference>),
    /// The tools subtracted from every target.
    Subtract {
        /// The bodies material is removed from.
        targets: Vec<Reference>,
        /// The bodies removed from every target.
        tools: Vec<Reference>,
        /// The tools stay as bodies: every target gets copies of them.
        keep_tools: bool,
    },
    /// What lies in all bodies; at least two.
    Intersect(Vec<Reference>),
}

/// A boolean of bodies of the part.
///
/// Invariant: none beyond its fields; the counts of the bodies are checked when it regenerates.
#[derive(Clone, Debug, PartialEq)]
pub struct BooleanFeature {
    header: FeatureHeader,
    spec: BooleanSpec,
}

impl BooleanFeature {
    /// The feature named `name` with `spec`.
    pub fn new(name: Name, spec: BooleanSpec) -> BooleanFeature {
        BooleanFeature {
            header: FeatureHeader::new(name),
            spec,
        }
    }

    /// The name and whether the feature is suppressed.
    pub fn header(&self) -> &FeatureHeader {
        &self.header
    }

    /// The writing access to the header.
    pub(crate) fn header_mut(&mut self) -> &mut FeatureHeader {
        &mut self.header
    }

    /// What it does with which bodies.
    pub fn spec(&self) -> &BooleanSpec {
        &self.spec
    }

    /// The references: the bodies, or first the targets, then the tools.
    pub fn references(&self) -> Vec<&Reference> {
        match &self.spec {
            BooleanSpec::Unite(bodies) | BooleanSpec::Intersect(bodies) => bodies.iter().collect(),
            BooleanSpec::Subtract { targets, tools, .. } => targets.iter().chain(tools).collect(),
        }
    }

    /// Replaces the reference at `index` (in the order of [`BooleanFeature::references`]).
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub(crate) fn set_reference(&mut self, index: usize, reference: Reference) {
        let slot = match &mut self.spec {
            BooleanSpec::Unite(bodies) | BooleanSpec::Intersect(bodies) => bodies.get_mut(index),
            BooleanSpec::Subtract { targets, tools, .. } => {
                let n = targets.len();
                if index < n {
                    targets.get_mut(index)
                } else {
                    tools.get_mut(index - n)
                }
            }
        };
        *slot.unwrap_or_else(|| panic!("the boolean has no reference at {index}")) = reference;
    }

    /// Regenerates the boolean:
    ///
    /// 1. **Resolving** by the common rules, each list on its own ([`Regeneration::resolve_bodies`]). A union and an
    ///    intersection need at least two bodies, a subtraction at least one target and one tool; a body that is
    ///    target and tool of a subtraction is an error.
    /// 2. **Executing:** a union of the first body with the others; the subtraction of the tools from every target,
    ///    with copies of the tools for every target but the last, for every target with `keep_tools`; the
    ///    intersection of the first body with the others (the boolean takes the tools in turn: A ∩ B ∩ C).
    /// 3. **Naming** at the end of the feature, as for every feature.
    ///
    /// A union never splits a body, so its result has at most as many bodies as its input; as many means that
    /// nothing merged. Bodies that touch no other while others merge are no error and stay as they were. An empty
    /// intersection would delete every body.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for a body; [`ParameterError::TooFewBodies`]; [`ParameterError::BodyInBothRoles`];
    /// [`ParameterError::NothingMerged`], [`ParameterError::NothingRemoved`] and [`ParameterError::NoOverlap`] for a
    /// boolean without effect; [`FeatureError::Operation`] with the error of a boolean.
    ///
    /// # Cost
    /// The resolutions, the booleans, and for a subtraction with k targets k − 1 copies of every tool (k with
    /// `keep_tools`).
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        match &self.spec {
            BooleanSpec::Unite(bodies) => {
                let bodies = ctx.resolve_bodies(0..bodies.len())?;
                let ids = at_least_two(&bodies)?;
                let result = ctx.boolean(ids[0], &ids[1..], BoolOp::Unite)?;
                if result.bodies.len() == ids.len() {
                    return Err(FeatureError::Parameter(ParameterError::NothingMerged(names(&bodies))));
                }
                Ok(())
            }
            BooleanSpec::Subtract {
                targets,
                tools,
                keep_tools,
            } => {
                let n = targets.len();
                let targets = ctx.resolve_bodies(0..n)?;
                let tools = ctx.resolve_bodies(n..n + tools.len())?;
                if targets.is_empty() || tools.is_empty() {
                    return Err(FeatureError::Parameter(ParameterError::TooFewBodies {
                        count: targets.len().min(tools.len()),
                    }));
                }
                if let Some((name, _)) = targets.iter().find(|(_, t)| tools.iter().any(|(_, w)| w == t)) {
                    return Err(FeatureError::Parameter(ParameterError::BodyInBothRoles {
                        body: name.clone(),
                    }));
                }
                let mut overlap = false;
                for (i, &(_, target)) in targets.iter().enumerate() {
                    let copy = *keep_tools || i + 1 < targets.len();
                    let ts: Vec<BodyId> = tools
                        .iter()
                        .map(|&(_, w)| {
                            if copy {
                                ctx.state_mut().world_mut().copy_body(w)
                            } else {
                                w
                            }
                        })
                        .collect();
                    overlap |= ctx.boolean(target, &ts, BoolOp::Subtract)?.overlaps.iter().any(|&o| o);
                }
                if overlap {
                    Ok(())
                } else {
                    Err(FeatureError::Parameter(ParameterError::NothingRemoved))
                }
            }
            BooleanSpec::Intersect(bodies) => {
                let bodies = ctx.resolve_bodies(0..bodies.len())?;
                let ids = at_least_two(&bodies)?;
                let result = ctx.boolean(ids[0], &ids[1..], BoolOp::Intersect)?;
                if result.bodies.is_empty() {
                    return Err(FeatureError::Parameter(ParameterError::NoOverlap(names(&bodies))));
                }
                Ok(())
            }
        }
    }
}

/// The IDs of at least two resolved bodies.
///
/// # Errors
/// [`ParameterError::TooFewBodies`] for fewer.
fn at_least_two(bodies: &[(Name, BodyId)]) -> Result<Vec<BodyId>, FeatureError> {
    if bodies.len() < 2 {
        return Err(FeatureError::Parameter(ParameterError::TooFewBodies {
            count: bodies.len(),
        }));
    }
    Ok(bodies.iter().map(|&(_, b)| b).collect())
}

/// The names of resolved bodies, in their order (by name).
fn names(bodies: &[(Name, BodyId)]) -> Vec<Name> {
    bodies.iter().map(|(n, _)| n.clone()).collect()
}
