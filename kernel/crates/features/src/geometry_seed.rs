//! Geometry pattern: the copies a pattern or a mirror makes of its seed features when it copies what they built
//! ([`crate::Seed::Geometry`]) instead of regenerating them again ([`crate::seed`]). What an instance takes from a seed
//! feature follows from the feature, by one rule for every kind ([`Role`]):
//!
//! 1. **Tools:** a feature that builds tools (an Extrude, a Revolve, a Sweep or a Loft with a solid or a thin
//!    result, a Hole, a Rib: [`Feature::tool_operation`]) is built once more in its own input, where it keeps its
//!    tools instead of applying them ([`Regeneration::of_earlier`]). Every copy copies and moves them
//!    ([`copied_tool`]), and the copies of all instances are the tools of one operation of its kind, whose scope is
//!    the union of the scopes of the copies, each resolved in the state the pattern has reached there, a body of an
//!    earlier seed feature replaced by its copy. Nothing else of the feature is solved again: its ends, its sketch and
//!    what they stand on stay as they were in the seed.
//! 2. **Nested:** a pattern or a mirror with Geometry pattern among the seed features stands for its own seeds and all
//!    their copies: what its seeds contribute, under the identity and under the copy of every instance it makes.
//! 3. **Again:** every other feature that changes bodies is regenerated in every copy, as a seed feature of a pattern
//!    of features is ([`regenerated_copy`]): a sketch it uses moves, an object of a seed feature is replaced by its
//!    copy level by level ([`Chain::mapped`]), everything else is resolved again.
//!
//! **Contributions.** Every seed feature contributes itself; a nested pattern or mirror contributes, in its place, the
//! contributions of its own seeds, each also followed by every copy it makes (a [`Chain`] one level longer). A feature
//! with the same chain twice (a seed of the pattern that is also a seed of a nested one) is one contribution. The
//! contributions are taken in the order of the part of their features, so that a feature finds what the features
//! before it made in every copy, and every instance makes every contribution again, its chain followed by the copy of
//! the instance.
//!
//! **Names.** A copy is named after what it copies by its chain: the face x of a tool copied by the instance J of Q and
//! then by the instance I of P is `P · Copy(Q · Copy(x, J), I)`, the name a feature regenerated as that copy gives the
//! same face ([`Chain::creator`]).

use std::sync::Arc;

use pm_naming::Name;
use pm_topology::BodyId;

use crate::copies::{Chain, Creator, copied_tool};
use crate::error::{FeatureError, FeatureWarning, ParameterError};
use crate::feature::Feature;
use crate::regeneration::Regeneration;
use crate::seed::{
    InstanceCopy, Seed, Seeds, moves, regenerated_copy, seed_features, sketches_in_planes, used_sketches,
};
use crate::state::State;
use crate::tool::{Tool, ToolOperation};

/// What an instance of a Geometry pattern takes from a seed feature (the rule of the module).
#[derive(Clone, Debug, PartialEq)]
enum Role {
    /// The feature builds tools, which are copied and applied with its operation; the index of the first reference of
    /// its scope among the references of the feature.
    Tools(ToolOperation, usize),
    /// A pattern or a mirror with Geometry pattern, which stands for its seeds and their copies.
    Nested,
    /// The feature is regenerated again in every copy.
    Again,
}

impl Role {
    /// What an instance takes from `feature` (the rule of the module): a feature with a tool operation builds tools; a
    /// pattern or a mirror with Geometry pattern is nested; every other one is regenerated again.
    ///
    /// # Errors
    /// [`ParameterError::NotPatternable`] for a pattern or a mirror of features without Geometry pattern, which solves
    /// its seeds again and has no geometry of its own to copy.
    fn of(feature: &Feature) -> Result<Role, FeatureError> {
        match (feature.tool_operation(), feature.seed()) {
            (Some((operation, first)), _) => Ok(Role::Tools(operation, first)),
            (None, Some(Seed::Geometry(_))) => Ok(Role::Nested),
            (None, Some(Seed::Features(_))) => Err(FeatureError::Parameter(ParameterError::NotPatternable {
                feature: feature.name().clone(),
            })),
            (None, Some(Seed::Bodies { .. } | Seed::Planes(_)) | None) => Ok(Role::Again),
        }
    }
}

/// The seed features of a pattern or a mirror with Geometry pattern, resolved in its input
/// ([`GeometrySeeds::resolve`]).
///
/// Invariant: `features` are features of the part before the pattern or the mirror, by their indices there, in the
/// order of the part, none suppressed and none a pattern or a mirror of features without Geometry pattern; `names` holds
/// their names and, for each pattern or mirror with Geometry pattern among them, the names of its seeds in turn,
/// sorted, each once. Established by [`GeometrySeeds::resolve`].
///
/// # Cost
/// An index and a pointer per seed feature, and a shared name per feature whose objects a copy replaces.
pub(crate) struct GeometrySeeds<'f> {
    features: Vec<(usize, &'f Feature)>,
    names: Arc<[Name]>,
}

/// A feature as the instances make it again: its index among the features before the pattern or the mirror, what it
/// does with its tools, and the copies it is made by in the input of the pattern.
#[derive(Clone, Debug)]
struct Contribution {
    /// The index of the feature among the features before the pattern or the mirror.
    at: usize,
    /// The operation of the tools the feature builds and the index of the first reference of its scope; none for a
    /// feature regenerated again.
    tools: Option<(ToolOperation, usize)>,
    /// The copies it is made by, innermost first; empty for a seed feature itself.
    chain: Chain,
}

impl<'f> GeometrySeeds<'f> {
    /// The seed features `names` of the feature of `ctx`, a pattern or a mirror with Geometry pattern, found among the
    /// features before it ([`seed_features`]), with the names of every feature whose objects a copy replaces by their
    /// copies: the seed features and, for a pattern or a mirror with Geometry pattern among them, its seeds in turn.
    /// Every seed feature an instance regenerates again ([`Role::Again`]) has something that moves with a copy
    /// ([`moves`]: a sketch, an object of one of those features, content in space) and uses no sketch on Faces.
    ///
    /// Needs only the features before the feature of `ctx` and its input, not their inputs: an application asks for the
    /// box of the seed (the markers of the instances) without regenerating the part.
    ///
    /// # Errors
    /// Those of [`seed_features`], also for the seeds of a nested pattern or mirror; [`ParameterError::NotPatternable`]
    /// for a pattern or a mirror of features without Geometry pattern, and for a feature regenerated again in which
    /// nothing moves, a construction feature among them; [`ParameterError::SketchOnFaces`] for the first sketch on
    /// Faces by name that a feature regenerated again uses.
    ///
    /// # Cost
    /// O(features of the part · seed features) per pattern or mirror, nested ones included, plus the references of the
    /// features regenerated again.
    pub(crate) fn resolve(ctx: &Regeneration<'f>, names: &[Name]) -> Result<GeometrySeeds<'f>, FeatureError> {
        let earlier = ctx.earlier();
        let features: Vec<(usize, &'f Feature)> = seed_features(earlier, names)?
            .into_iter()
            .map(|k| (k, &earlier[k]))
            .collect();
        let mut expanded = Vec::new();
        for &(at, feature) in &features {
            expand(earlier, at, feature, &mut expanded)?;
        }
        expanded.sort();
        expanded.dedup();
        let mut again = Vec::new();
        for &(_, feature) in &features {
            match Role::of(feature)? {
                Role::Tools(..) | Role::Nested => {}
                Role::Again if moves(ctx.input(), feature, &expanded) => again.push(feature),
                Role::Again => {
                    return Err(FeatureError::Parameter(ParameterError::NotPatternable {
                        feature: feature.name().clone(),
                    }));
                }
            }
        }
        sketches_in_planes(ctx.input(), &again)?;
        Ok(GeometrySeeds {
            features,
            names: expanded.into(),
        })
    }

    /// The features whose objects a copy replaces by their copies, sorted: the seed features, and the seeds of every
    /// pattern or mirror with Geometry pattern among them, in turn.
    pub(crate) fn names(&self) -> &[Name] {
        &self.names
    }

    /// Makes the copies `copies` of the seed features in the state of `ctx` (the rule of the module): per feature
    /// contributed, in the order of the part, the tools it built copied by every contribution and every copy and
    /// applied in one operation of its kind, or the feature regenerated again in every copy, copy by copy and in each
    /// its contributions in turn. With `propagate` a cosmetic thread of a hole is copied with every copy of its tools,
    /// and a copy of a feature regenerated again keeps the threads it makes; without, a copy has none. The warnings of
    /// the copies are kept.
    ///
    /// # Preconditions
    /// `ctx` regenerates its feature with the inputs of the features before it ([`Regeneration::of_earlier`]); the
    /// motion of every copy is a rigid motion or a reflection.
    ///
    /// # Errors
    /// [`FeatureError::Instance`] with the index of the copy and the feature for a feature that does not build its tools
    /// in its own input (at the first copy), for a body of the scope of a copy that does not resolve, and for a feature
    /// regenerated again that fails in a copy, also where it has no effect there; the errors of the operation of the
    /// copies of the tools of one feature, which acts as a whole ([`ToolOperation::apply`]:
    /// [`ParameterError::NoContact`] naming the copies that stay apart, [`ParameterError::NothingRemoved`],
    /// [`ParameterError::NoOverlap`], the errors of the booleans), and of the check of its result; those of a nested
    /// pattern or mirror placing its copies in its own input.
    ///
    /// # Cost
    /// Per feature that builds tools its regeneration in its own input without its operation, per contribution and copy
    /// a copy of every tool, O(objects of the tool) plus O(faces of the world), and a resolution of the scope, and one
    /// operation with all copies; per feature regenerated again, contribution and copy its regeneration; per nested
    /// pattern or mirror its placement in its own input; O(contributions²) to find the same contribution twice.
    pub(crate) fn copy(
        &self,
        ctx: &mut Regeneration<'_>,
        copies: &[InstanceCopy],
        propagate: bool,
    ) -> Result<(), FeatureError> {
        if copies.is_empty() {
            return Ok(());
        }
        let contributions = self.contributions(ctx)?;
        let mut state = ctx.state().clone();
        let mut warnings = Vec::new();
        for run in contributions.chunk_by(|a, b| a.at == b.at) {
            state = match &run[0].tools {
                Some(tools) => {
                    warnings.extend(state.warnings().iter().cloned());
                    self.copy_tools(ctx, &state, run, tools, copies, propagate)?
                }
                None => self.regenerate_again(ctx, state, run, copies, propagate, &mut warnings)?,
            };
        }
        state.prepend_warnings(&warnings);
        *ctx.state_mut() = state;
        Ok(())
    }

    /// What the seed features contribute (the rule of the module), in the order of the part of their features, those
    /// of one feature in the order they are found, each once.
    ///
    /// # Preconditions
    /// `ctx` regenerates its feature with the inputs of the features before it.
    ///
    /// # Errors
    /// Those of a nested pattern or mirror placing its copies in its own input ([`nested_copies`]).
    ///
    /// # Cost
    /// Per nested pattern or mirror its placement in its own input, in turn; O(contributions²) to find the same twice.
    fn contributions(&self, ctx: &Regeneration<'_>) -> Result<Vec<Contribution>, FeatureError> {
        let mut found: Vec<Contribution> = Vec::new();
        for &(at, feature) in &self.features {
            let tools = match Role::of(feature)? {
                Role::Tools(operation, first) => Some((operation, first)),
                Role::Again => None,
                Role::Nested => {
                    let mut nested = ctx.of_earlier(at, false);
                    let (seeds, copies) = nested_copies(feature, &mut nested)?;
                    for contribution in seeds.contributions(&nested)? {
                        let copied: Vec<Contribution> = copies
                            .iter()
                            .map(|instance| Contribution {
                                chain: contribution.chain.then(
                                    instance.copy.clone(),
                                    instance.motion,
                                    seeds.names.clone(),
                                ),
                                ..contribution.clone()
                            })
                            .collect();
                        found.push(contribution);
                        found.extend(copied);
                    }
                    continue;
                }
            };
            found.push(Contribution {
                at,
                tools,
                chain: Chain::default(),
            });
        }
        let mut unique: Vec<Contribution> = Vec::with_capacity(found.len());
        for contribution in found {
            if !unique
                .iter()
                .any(|u| u.at == contribution.at && u.chain.same_copies(&contribution.chain))
            {
                unique.push(contribution);
            }
        }
        unique.sort_by_key(|c| c.at);
        Ok(unique)
    }

    /// The copies of the tools of the feature of `run`, which builds tools, by every contribution of `run` and every
    /// copy of `copies`, applied in one operation on `state`, the operation and the index of the first reference of
    /// the scope `tools`. The scope is the union of the scopes of the copies, each resolved in `state` with the
    /// references mapped by its chain, the bodies ordered by their names; then the end of every feature (naming, check).
    ///
    /// # Returns
    /// The state after the operation, with only its warnings.
    ///
    /// # Errors
    /// See [`GeometrySeeds::copy`].
    fn copy_tools(
        &self,
        ctx: &Regeneration<'_>,
        state: &State,
        run: &[Contribution],
        tools: &(ToolOperation, usize),
        copies: &[InstanceCopy],
        propagate: bool,
    ) -> Result<State, FeatureError> {
        let (operation, first_scope) = (&tools.0, tools.1);
        let at = run[0].at;
        let feature = &ctx.earlier()[at];
        let name = feature.name();
        let mut built = ctx.of_earlier(at, true);
        let threads = built.input().thread_count();
        feature
            .regenerate(&mut built)
            .map_err(|error| copies[0].failed(name.clone(), error))?;
        let (source, tools) = built.into_tools();
        let mut applying = ctx.copying(feature, state, Creator::of(name.clone()));
        let mut targets: Vec<BodyId> = Vec::new();
        let mut copied: Vec<BodyId> = Vec::with_capacity(tools.len() * run.len() * copies.len());
        for instance in copies {
            for contribution in run {
                let chain = contribution
                    .chain
                    .then(instance.copy.clone(), instance.motion, self.names.clone());
                let mapped = feature.with_references_mapped(|n| chain.mapped(n));
                let mut resolving = ctx.copying(&mapped, state, chain.creator(&Creator::of(name.clone())));
                let scope = operation
                    .resolve_scope(&mut resolving, first_scope)
                    .map_err(|error| instance.failed(name.clone(), error))?;
                targets.extend(scope);
                let world = applying.state_mut().world_mut();
                copied.extend(tools.iter().map(|&tool| copied_tool(world, &source, tool, &chain)));
                if propagate {
                    let motion = chain.motion();
                    for entry in source.threads().skip(threads) {
                        let thread = entry.copied(chain.creator(&entry.creator), &motion);
                        applying.state_mut().push_thread(thread);
                    }
                }
            }
        }
        let world = applying.state().world();
        targets.sort_by(|&a, &b| world.body(a).name().cmp(world.body(b).name()));
        targets.dedup();
        let tools: Vec<Tool> = copied.iter().map(|&body| Tool::of_copy(world, body)).collect();
        operation.apply(&mut applying, &targets, &tools)?;
        applying.finish()?;
        Ok(applying.into_parts().state)
    }

    /// The feature of `run`, which builds no tools, regenerated again on `state` in every copy of `copies` and in each
    /// by every contribution of `run` in turn: its sketches moved by the motion of the chain and back afterwards, its
    /// references mapped by the chain, named as the chain names ([`regenerated_copy`]); without `propagate` the threads
    /// a copy makes dropped.
    ///
    /// # Returns
    /// The state after the last copy, with only its warnings; the warnings of every state before a copy are added to
    /// `warnings`.
    ///
    /// # Errors
    /// [`FeatureError::Instance`] with the index of the copy for the feature that fails in it.
    fn regenerate_again(
        &self,
        ctx: &Regeneration<'_>,
        mut state: State,
        run: &[Contribution],
        copies: &[InstanceCopy],
        propagate: bool,
        warnings: &mut Vec<FeatureWarning>,
    ) -> Result<State, FeatureError> {
        let feature = &ctx.earlier()[run[0].at];
        let name = feature.name();
        let sketches = used_sketches(&state, &[feature]);
        for instance in copies {
            for contribution in run {
                let chain = contribution
                    .chain
                    .then(instance.copy.clone(), instance.motion, self.names.clone());
                let motion = chain.motion();
                for sketch in &sketches {
                    state.move_sketch(sketch, &motion);
                }
                let threads = state.thread_count();
                warnings.extend(state.warnings().iter().cloned());
                let creator = chain.creator(&Creator::of(name.clone()));
                state = regenerated_copy(ctx, feature, &state, creator, |n| chain.mapped(n), &motion)
                    .map_err(|error| instance.failed(name.clone(), error))?;
                state.restore_sketches(ctx.input(), &sketches);
                if !propagate {
                    state.truncate_threads(threads);
                }
            }
        }
        Ok(state)
    }
}

/// Adds the name of `feature`, the feature at `at` among `earlier`, to `names`, and for a pattern or a mirror with
/// Geometry pattern the names of its seed features, in turn.
///
/// # Errors
/// Those of [`seed_features`] for the seeds of a nested pattern or mirror among the features before it.
fn expand(earlier: &[Feature], at: usize, feature: &Feature, names: &mut Vec<Name>) -> Result<(), FeatureError> {
    names.push(feature.name().clone());
    if let Some(Seed::Geometry(seeds)) = feature.seed() {
        for k in seed_features(&earlier[..at], seeds)? {
            expand(earlier, k, &earlier[k], names)?;
        }
    }
    Ok(())
}

/// The seed features and the copies of `feature`, a pattern or a mirror with Geometry pattern, placed in `ctx`, its own
/// input ([`crate::PatternFeature::copies`], [`crate::MirrorFeature::copies`]).
///
/// # Preconditions
/// `feature` is a pattern or a mirror with Geometry pattern ([`Role::Nested`]).
///
/// # Errors
/// Those of placing its copies.
fn nested_copies<'r>(
    feature: &Feature,
    ctx: &mut Regeneration<'r>,
) -> Result<(GeometrySeeds<'r>, Vec<InstanceCopy>), FeatureError> {
    let (seeds, copies) = match feature {
        Feature::Pattern(f) => f.copies(ctx)?,
        Feature::Mirror(f) => f.copies(ctx)?,
        other => panic!(
            "a nested pattern is a pattern or a mirror, got {}",
            other.name().to_text()
        ),
    };
    match seeds {
        Seeds::Geometry(seeds) => Ok((seeds, copies)),
        Seeds::Bodies { .. } | Seeds::Features(_) | Seeds::Planes(_) => {
            panic!(
                "a nested pattern has Geometry pattern, {} does not",
                feature.name().to_text()
            )
        }
    }
}

#[cfg(test)]
mod tests;
