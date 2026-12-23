//! What derives from the stored poses: the members of an assembly (its components, the instances of its patterns and
//! its mirrored components), the occurrences of the root with their poses, references through occurrences, and the
//! boxes of occurrences.

use std::collections::BTreeMap;
use std::collections::btree_map::Entry;

use pm_analysis::prelude::*;
use pm_features::{
    AxisChoice, ChosenAxis, CopyOf, FeatureError, FeaturesReference, Need, PatternFeature, PlaneChoice, ReferenceError,
    SEED, State, Vary,
};
use pm_naming::{Name, Reference};
use pm_numerics::{Box3, Transform, Vec3};

use crate::assembly::{Assembly, Component, ComponentMirror, ComponentPattern, MirrorPlane};
use crate::definition::{Content, DefinitionId};
use crate::document::AssemblyDocument;
use crate::error::AssemblyError;
use crate::occurrence::{Member, Occurrence, OccurrencePath, OccurrenceReference, Occurrences, Origin, Resolved};
use crate::pose::Pose;

/// The reflection of a definition into its mirror image: across its Right plane, x ↦ −x.
pub(crate) fn right_reflection() -> Transform {
    Transform::from_reflection(Vec3::ZERO, Vec3::X)
}

/// An instance of a pattern: its index and its motion.
pub(crate) type InstanceMotion = ((u32, u32), Transform);

/// How the first name of a path is looked up.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum First {
    /// Among the members: what a reference from outside the assembly may name.
    Member,
    /// Among the stored components only: the path of a pattern's direction or a mirror's plane, whose members are
    /// what it derives.
    Stored,
}

impl Member {
    /// The member of a stored component.
    fn of(component: &Component) -> Member {
        Member {
            name: component.name.clone(),
            definition: component.definition,
            pose: component.pose,
            fixed: component.fixed,
            suppressed: component.suppressed,
            hidden: component.hidden,
            appearance: component.appearance.clone(),
            origin: Origin::Component {
                instance: component.instance,
            },
        }
    }

    /// A member derived from the component `seed`: its flags, under the name `name`, placing `definition` at `pose`.
    fn derived(seed: &Component, name: Name, definition: DefinitionId, pose: Pose, origin: Origin) -> Member {
        Member {
            name,
            definition,
            pose,
            origin,
            ..Member::of(seed)
        }
    }
}

impl AssemblyDocument {
    /// The members of the definition `id` in its coordinates: for an assembly its components in their order, then
    /// per pattern its instances (by index, per index the seeds in their order; the seed index and the skipped ones
    /// left out), then per mirror its mirrored components; for the mirror image of an assembly the original's members,
    /// each of the mirror image of its definition at the mirrored pose; none for a part. Also why a pattern or a
    /// mirror places nothing.
    ///
    /// An instance (i, j) of the seed s lies at M(i, j) ∘ P(s), M the instance motion of the layout
    /// ([`pm_features::PatternLayout::instances`]) with the directions or the axis resolved at the stored poses;
    /// its name is that of the copy of s under the pattern and the instance ([`CopyOf`]). A mirrored component of s
    /// across the plane with the reflection S places the mirror image of s's definition at S ∘ P(s) ∘ S₀, S₀ the
    /// reflection of the definition into its image, a proper motion.
    ///
    /// # Preconditions
    /// `id` is a definition of the document; the document is regenerated, so that the objects of directions and
    /// planes resolve.
    ///
    /// # Cost
    /// O(members); per pattern the resolution of its directions or axis and the boxes of its seeds; per mirror the
    /// resolution of its plane.
    pub fn members(&self, id: DefinitionId) -> (Vec<Member>, Vec<AssemblyError>) {
        match &self.definition(id).content {
            Content::Part(_) => (Vec::new(), Vec::new()),
            Content::Assembly(assembly) => self.assembly_members(id, assembly),
            Content::Mirror { of } => {
                let (members, problems) = self.members(*of);
                let s0 = right_reflection();
                let mirrored = members
                    .into_iter()
                    .map(|m| Member {
                        definition: self
                            .mirror_of(m.definition)
                            .expect("the document holds every mirror image"),
                        pose: Pose::new(s0.then(m.pose.motion()).then(&s0)),
                        ..m
                    })
                    .collect();
                (mirrored, problems)
            }
        }
    }

    /// The members of the assembly `assembly`, the definition `id`.
    fn assembly_members(&self, id: DefinitionId, assembly: &Assembly) -> (Vec<Member>, Vec<AssemblyError>) {
        let mut members: Vec<Member> = assembly.components().iter().map(Member::of).collect();
        let mut problems = Vec::new();
        for pattern in assembly.patterns() {
            match self.pattern_members(id, assembly, pattern) {
                Ok(instances) => members.extend(instances),
                Err(error) => problems.push(error),
            }
        }
        for mirror in assembly.mirrors() {
            match self.mirror_members(id, assembly, mirror) {
                Ok(mirrored) => members.extend(mirrored),
                Err(error) => problems.push(error),
            }
        }
        (members, problems)
    }

    /// The instances of `pattern` of the assembly `assembly`, the definition `id`.
    fn pattern_members(
        &self,
        id: DefinitionId,
        assembly: &Assembly,
        pattern: &ComponentPattern,
    ) -> Result<Vec<Member>, AssemblyError> {
        let seeds: Vec<&Component> = pattern
            .seeds
            .iter()
            .map(|s| assembly.component(s).expect("a seed is a component"))
            .collect();
        let mut members = Vec::new();
        for (index, motion) in self.pattern_motions(id, assembly, pattern)? {
            if index == SEED || pattern.skipped.contains(&index) {
                continue;
            }
            let motion = Pose::new(motion);
            let copy = CopyOf {
                owner: pattern.name.clone(),
                instance: Some(PatternFeature::instance_name(&pattern.name, index)),
            };
            for seed in &seeds {
                let origin = Origin::PatternInstance {
                    pattern: pattern.name.clone(),
                    seed: seed.name.clone(),
                    index,
                };
                let pose = seed.pose.then(&motion);
                members.push(Member::derived(
                    seed,
                    copy.copied(&seed.name),
                    seed.definition,
                    pose,
                    origin,
                ));
            }
        }
        Ok(members)
    }

    /// Every instance of `pattern` of the assembly `assembly`, the definition `id`, with its motion in the
    /// coordinates of the assembly, the seed and the skipped ones included, in the order of their indices: the
    /// motions of the layout ([`pm_features::PatternLayout::instances`]) with the directions or the axis resolved at
    /// the stored poses.
    ///
    /// # Errors
    /// [`AssemblyError::PatternUnsupported`]; [`AssemblyError::Pattern`] with the error of the layout or of the
    /// resolution of a direction or the axis.
    ///
    /// # Cost
    /// The resolution of the directions or the axis, the boxes of the seeds, O(instances log instances).
    pub(crate) fn pattern_motions(
        &self,
        id: DefinitionId,
        assembly: &Assembly,
        pattern: &ComponentPattern,
    ) -> Result<Vec<InstanceMotion>, AssemblyError> {
        let fail = |error| AssemblyError::Pattern {
            pattern: pattern.name.clone(),
            error,
        };
        if !pattern.is_supported() {
            return Err(AssemblyError::PatternUnsupported {
                pattern: pattern.name.clone(),
            });
        }
        pattern.layout.check().map_err(|e| fail(FeatureError::Parameter(e)))?;
        let mut axes = Vec::new();
        for (k, (choice, carrier)) in pattern.directions().into_iter().zip(&pattern.carriers).enumerate() {
            let axis = match (choice, carrier) {
                (AxisChoice::Base(axis), _) => (Some(ChosenAxis::Line(axis.line())), None),
                (AxisChoice::On(_), Some(path)) => {
                    let lost = |_| fail(FeatureError::Reference(k, ReferenceError::Lost));
                    let (definition, pose) = self.walk(id, path, First::Stored).map_err(lost)?;
                    let state = self
                        .state(definition)
                        .ok_or(fail(FeatureError::Reference(k, ReferenceError::Lost)))?;
                    let resolve =
                        |r: &Reference| r.resolve(state, Need::One).map_err(|e| FeatureError::Reference(k, e));
                    let (chosen, object) = choice.chosen(state, resolve).map_err(fail)?;
                    (chosen.map(|a| a.transformed(pose.motion())), object)
                }
                (AxisChoice::On(_), None) | (AxisChoice::Dimension(_), _) => {
                    unreachable!("a supported pattern has a path for every object and no dimension")
                }
            };
            axes.push(axis);
        }
        let bounds = pattern
            .seeds
            .iter()
            .map(|s| assembly.component(s).expect("a seed is a component"))
            .fold(Box3::empty(), |b, seed| {
                b.union(&self.occurrence_box(seed.definition, seed.pose.motion()))
            });
        let (instances, _) = pattern
            .layout
            .instances(&axes, &bounds, &[], &Vary::default())
            .map_err(fail)?;
        Ok(instances)
    }

    /// The mirrored components of `mirror` of the assembly `assembly`, the definition `id`.
    fn mirror_members(
        &self,
        id: DefinitionId,
        assembly: &Assembly,
        mirror: &ComponentMirror,
    ) -> Result<Vec<Member>, AssemblyError> {
        let reflection = self.mirror_reflection(id, mirror)?;
        let s0 = right_reflection();
        let copy = CopyOf {
            owner: mirror.name.clone(),
            instance: None,
        };
        let mut members = Vec::new();
        for seed in &mirror.seeds {
            let seed = assembly.component(seed).expect("a seed is a component");
            let image = self
                .mirror_of(seed.definition)
                .expect("the document holds the mirror image of every seed's definition");
            let pose = Pose::new(s0.then(seed.pose.motion()).then(&reflection));
            let origin = Origin::Mirrored {
                mirror: mirror.name.clone(),
                seed: seed.name.clone(),
            };
            members.push(Member::derived(seed, copy.copied(&seed.name), image, pose, origin));
        }
        Ok(members)
    }

    /// The reflection across the plane of `mirror` of the assembly `id`, in its coordinates.
    pub(crate) fn mirror_reflection(
        &self,
        id: DefinitionId,
        mirror: &ComponentMirror,
    ) -> Result<Transform, AssemblyError> {
        let fail = |error| AssemblyError::MirrorPlane {
            mirror: mirror.name.clone(),
            error,
        };
        let (origin, normal) = match &mirror.plane {
            MirrorPlane::Base(plane) => {
                let chosen = plane.chosen();
                (chosen.origin, chosen.normal)
            }
            MirrorPlane::On(on) => {
                let lost = fail(FeatureError::Reference(0, ReferenceError::Lost));
                let (definition, pose) = self.walk(id, &on.path, First::Stored).map_err(|_| lost.clone())?;
                let state = self.state(definition).ok_or(lost)?;
                let reference = on.reference.clone().expect("a plane on an occurrence has a reference");
                let resolve = |r: &Reference| r.resolve(state, Need::One).map_err(|e| FeatureError::Reference(0, e));
                let chosen = PlaneChoice::On(reference).chosen(state, resolve).map_err(fail)?;
                (pose.apply_point(chosen.origin), pose.apply_direction(chosen.normal))
            }
        };
        Ok(Transform::from_reflection(origin, normal))
    }

    /// The definition at the end of `path` from the assembly `from`, and its pose there: the composition of the
    /// poses along the path, outermost last.
    ///
    /// # Errors
    /// [`AssemblyError::ComponentLost`] for a name that is no member at its level (with `First::Stored`, no stored
    /// component at the first); [`AssemblyError::Suppressed`] for a suppressed member on the way.
    pub(crate) fn walk(
        &self,
        from: DefinitionId,
        path: &OccurrencePath,
        first: First,
    ) -> Result<(DefinitionId, Pose), AssemblyError> {
        let mut at = from;
        let mut pose = Pose::IDENTITY;
        for (k, name) in path.names().iter().enumerate() {
            let member = match (k, first) {
                (0, First::Stored) => self
                    .definition(at)
                    .assembly()
                    .and_then(|a| a.component(name))
                    .map(Member::of),
                _ => self.members(at).0.into_iter().find(|m| m.name == *name),
            };
            let member = member.ok_or_else(|| AssemblyError::ComponentLost {
                path: path.prefix(k + 1),
            })?;
            if member.suppressed {
                return Err(AssemblyError::Suppressed {
                    path: path.prefix(k + 1),
                });
            }
            pose = member.pose.then(&pose);
            at = member.definition;
        }
        Ok((at, pose))
    }

    /// Resolves a reference through an occurrence of the root: walks the path, resolves the reference in the final
    /// state of the definition at its end as a part resolves its own references, and gives the pose that carries
    /// what the caller takes from it into the root. Geometry is never copied.
    ///
    /// # Errors
    /// [`AssemblyError::ComponentLost`] and [`AssemblyError::Suppressed`] from the walk; [`AssemblyError::NotAPart`]
    /// for a reference into an assembly; [`AssemblyError::Reference`] with the error of the part's resolution.
    ///
    /// # Cost
    /// The members of each assembly on the path; one resolution.
    pub fn resolve(&self, reference: &OccurrenceReference, need: Need) -> Result<Resolved<'_>, AssemblyError> {
        let (definition, pose) = self.walk(self.root(), &reference.path, First::Member)?;
        let state = self.state(definition);
        let resolution = match &reference.reference {
            None => None,
            Some(r) => {
                let state = state.ok_or_else(|| AssemblyError::NotAPart {
                    path: reference.path.clone(),
                })?;
                Some(r.resolve(state, need).map_err(|error| AssemblyError::Reference {
                    path: reference.path.clone(),
                    error,
                })?)
            }
        };
        Ok(Resolved {
            definition,
            pose,
            state,
            resolution,
        })
    }

    /// Every occurrence of the root with its pose in the root, depth first, and why patterns or mirrors place
    /// nothing (per definition once).
    ///
    /// # Preconditions
    /// The document is regenerated.
    ///
    /// # Cost
    /// The members of each definition once, then O(occurrences × depth) for the paths.
    pub fn occurrences(&self) -> Occurrences {
        let mut cache: BTreeMap<DefinitionId, Vec<Member>> = BTreeMap::new();
        let mut occurrences = Occurrences::default();
        self.visit(self.root(), None, &mut cache, &mut occurrences);
        occurrences
    }

    /// Adds the occurrences under `parent`, which places `definition`; the root for none.
    fn visit(
        &self,
        definition: DefinitionId,
        parent: Option<&Occurrence>,
        cache: &mut BTreeMap<DefinitionId, Vec<Member>>,
        occurrences: &mut Occurrences,
    ) {
        let members = match cache.entry(definition) {
            Entry::Occupied(found) => found.get().clone(),
            Entry::Vacant(slot) => {
                let (members, problems) = self.members(definition);
                occurrences.problems.extend(problems);
                slot.insert(members).clone()
            }
        };
        for member in members {
            let occurrence = match parent {
                Some(parent) => Occurrence {
                    path: parent.path.child(member.name.clone()),
                    pose: member.pose.then(&parent.pose),
                    suppressed: parent.suppressed || member.suppressed,
                    hidden: parent.hidden || member.hidden,
                    appearance: parent.appearance.clone().or_else(|| member.appearance.clone()),
                    member,
                },
                None => Occurrence {
                    path: OccurrencePath::top(member.name.clone()),
                    pose: member.pose,
                    suppressed: member.suppressed,
                    hidden: member.hidden,
                    appearance: member.appearance.clone(),
                    member,
                },
            };
            occurrences.list.push(occurrence.clone());
            self.visit(occurrence.member.definition, Some(&occurrence), cache, occurrences);
        }
    }

    /// The box of the definition `id` placed by `motion`: the union of the boxes of its bodies, of those of its
    /// members that are not suppressed for an assembly; empty for a definition without bodies.
    ///
    /// # Preconditions
    /// `id` is a definition of the document, and the document is regenerated.
    ///
    /// # Cost
    /// Per body of every part placed its box under the motion.
    pub fn occurrence_box(&self, id: DefinitionId, motion: &Transform) -> Box3 {
        match self.state(id) {
            Some(state) => bodies_box(state, motion),
            None => self
                .members(id)
                .0
                .iter()
                .filter(|m| !m.suppressed)
                .fold(Box3::empty(), |b, m| {
                    b.union(&self.occurrence_box(m.definition, &m.pose.motion().then(motion)))
                }),
        }
    }

    /// The box of the definition `id` in its own coordinates: [`AssemblyDocument::occurrence_box`] without a motion.
    ///
    /// # Preconditions
    /// As for [`AssemblyDocument::occurrence_box`].
    ///
    /// # Cost
    /// For a part that of its bodies once per build ([`crate::Built`]), then O(1); for an assembly that of
    /// [`AssemblyDocument::occurrence_box`].
    pub(crate) fn definition_box(&self, id: DefinitionId) -> Box3 {
        match self.built(id) {
            Some(built) => built.bounds(),
            None => self.occurrence_box(id, &Transform::IDENTITY),
        }
    }
}

/// The box of the bodies of `state` placed by `motion`.
pub(crate) fn bodies_box(state: &State, motion: &Transform) -> Box3 {
    state.bodies().iter().fold(Box3::empty(), |b, &body| {
        b.union(&state.world().body(body).bounding_box(motion))
    })
}
