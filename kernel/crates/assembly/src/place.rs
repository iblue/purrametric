//! The placement of components by their mates: the edits of the mates of the root assembly, the solve of the mates of
//! every assembly of the document at its regeneration, and moving or dragging a component as far as its mates allow.
//!
//! A regenerated document is placed: the mates of every assembly hold at the stored poses of its components, or the
//! solution says why not. Every edit that can break a mate (a mate added or edited, a part changed, a component
//! moved) changes the revision of a definition the assembly reaches, so the next regeneration solves the assembly
//! again from its stored poses and stores the poses the solve finds; where the mates already hold, nothing moves.

use std::sync::{Arc, OnceLock};

use pm_naming::{Name, Token};
use pm_numerics::{Box3, Transform, Vec3};

use crate::definition::{Content, DefinitionId};
use crate::derive::right_reflection;
use crate::document::AssemblyDocument;
use crate::error::{AssemblyError, MateError};
use crate::mate::{Alignment, Mate, MateCode, MateKind, MateKinds, MateReference, Side};
use crate::occurrence::Origin;
use crate::pose::Pose;
use crate::solve::{Anchor, ComponentState, MateSolution, SolveRequest};

/// The solution of the mates of an assembly with the revisions it holds for.
///
/// Invariant: `revisions` are the revisions of the assembly and of every definition it reaches, sorted by id, as they
/// were when the solve had stored its poses. Established by [`AssemblyDocument::place_by_mates`].
#[derive(Debug)]
pub(crate) struct Solved {
    revisions: Vec<(DefinitionId, u64)>,
    solution: MateSolution,
    /// The box of the assembly in its own coordinates at these revisions, once it was asked for.
    bounds: OnceLock<Box3>,
}

/// The fields of a mate that an add or an edit gives: the kind with its references and parameters, the alignment and
/// the side where the user chose them, and the limits.
#[derive(Clone, Debug, PartialEq)]
pub struct MateSettings {
    /// The kind with its references and parameters.
    pub kind: MateKind,
    /// The alignment; none to have it chosen as the elements lie ([`AssemblyDocument::add_mate`]).
    pub alignment: Option<Alignment>,
    /// The side; none to have it chosen as the elements lie.
    pub side: Option<Side>,
    /// The range of a distance or an angle instead of its value.
    pub limits: Option<(f64, f64)>,
}

impl AssemblyDocument {
    /// Adds a mate to the root assembly. A lock takes the relative pose of its occurrences as they lie. Where the
    /// alignment or the side is none and the mate's equations depend on it, it is chosen by the elements as they lie:
    /// the one under which the mate is nearer to holding; where both are as near, the default of the kind
    /// ([`MateKind::default_alignment`]) and the positive side. The mate is solved at the next regeneration.
    ///
    /// # Returns
    /// The name of the mate.
    ///
    /// # Errors
    /// [`AssemblyError::Mate`] with [`MateError::Parameter`] for a parameter out of its range, with
    /// [`MateError::Reference`] for a reference that does not resolve, with [`MateError::SameOccurrence`] or
    /// [`MateError::Unsupported`] for a pair outside the case tables. The document is unchanged then.
    ///
    /// # Preconditions
    /// The document is regenerated.
    ///
    /// # Examples
    /// ```
    /// use pm_assembly::{AssemblyDocument, BaseGeometry, MateKind, MateReference, MateSettings};
    /// use pm_features::BasePlane;
    ///
    /// let mut document = AssemblyDocument::new("A".into());
    /// document.regenerate();
    /// let top = MateReference::Assembly(BaseGeometry::Plane(BasePlane::Top));
    /// let settings = MateSettings {
    ///     kind: MateKind::Coincident { a: top.clone(), b: top },
    ///     alignment: None,
    ///     side: None,
    ///     limits: None,
    /// };
    /// // Both references lie in the assembly itself: one occurrence.
    /// assert!(document.add_mate(settings).is_err());
    /// assert!(document.root_assembly().mates().is_empty());
    /// ```
    pub fn add_mate(&mut self, settings: MateSettings) -> Result<Name, AssemblyError> {
        let mut document = self.clone();
        let name = document.root_mut().new_name(Token::Mate);
        let mate = document.completed(name.clone(), settings, false)?;
        document.change_mates(&name, |mates| mates.push(mate))?;
        *self = document;
        Ok(name)
    }

    /// The kinds a mate of the root between the references `a` and `b` can have: those whose case tables have
    /// equations for the pair of their elements (each kind completed as [`AssemblyDocument::add_mate`] completes it,
    /// so that round elements to coincide must have equal radii and a profile of a face must be planar), and the kind
    /// a new mate between them takes first. Only the kinds of two references are asked ([`MateCode::kind`]): a kind
    /// with a further role is decided once that role is filled. A lock relates any two occurrences. A reference in a
    /// suppressed occurrence has no element: every kind of two references, as [`AssemblyDocument::add_mate`] takes a
    /// mate of any kind on it and the solve decides it once the occurrence is unsuppressed.
    ///
    /// # Errors
    /// [`AssemblyError::Mate`]: a reference that does not resolve, both references in one rigid occurrence; the error
    /// names the mate the pair would be added as.
    ///
    /// # Preconditions
    /// The document is regenerated.
    ///
    /// # Cost
    /// Per kind the completion of a mate: the resolution of both references and four compilations.
    pub fn mate_kinds(&self, a: &MateReference, b: &MateReference) -> Result<MateKinds, AssemblyError> {
        let name = self.root_assembly().next_name(Token::Mate);
        let mut kinds = Vec::new();
        for code in MateCode::ALL {
            let Some(kind) = code.kind(a.clone(), b.clone()) else {
                continue;
            };
            let mut mate = Mate {
                name: name.clone(),
                kind,
                alignment: None,
                side: None,
                limits: None,
                suppressed: false,
            };
            match self.complete_mate(self.root(), &mut mate) {
                Ok(()) => kinds.push(code),
                Err(MateError::Unsupported { .. } | MateError::RadiiDiffer { .. } | MateError::NotPlanar { .. }) => {}
                Err(error) => return Err(AssemblyError::Mate(Box::new(error))),
            }
        }
        let first = MateCode::FIRST_CHOICES
            .into_iter()
            .find(|code| kinds.contains(code))
            .or_else(|| kinds.first().copied())
            .expect("a lock relates any two occurrences that resolve");
        Ok(MateKinds { kinds, first })
    }

    /// Changes the kind, references and parameters of the mate `name` of the root assembly, completed as
    /// [`AssemblyDocument::add_mate`] completes a new one; it keeps its name, its place among the mates and whether
    /// it is suppressed.
    ///
    /// # Errors
    /// [`AssemblyError::UnknownName`] if the root has no such mate; those of [`AssemblyDocument::add_mate`]. The
    /// document is unchanged then.
    ///
    /// # Preconditions
    /// The document is regenerated.
    pub fn edit_mate(&mut self, name: &Name, settings: MateSettings) -> Result<(), AssemblyError> {
        let suppressed = self.mate(name)?.suppressed;
        let mate = self.completed(name.clone(), settings, suppressed)?;
        self.change_mates(name, |mates| {
            for slot in mates.iter_mut().filter(|m| m.name == mate.name) {
                *slot = mate.clone();
            }
        })
    }

    /// Suppresses the mate `name` of the root assembly or takes its suppression back.
    ///
    /// # Errors
    /// [`AssemblyError::UnknownName`] if the root has no such mate.
    pub fn suppress_mate(&mut self, name: &Name, suppressed: bool) -> Result<(), AssemblyError> {
        self.mate(name)?;
        self.change_mates(name, |mates| {
            for mate in mates.iter_mut().filter(|m| m.name == *name) {
                mate.suppressed = suppressed;
            }
        })
    }

    /// Deletes the mates `names` of the root assembly.
    ///
    /// # Errors
    /// [`AssemblyError::UnknownName`] for a name that is no mate; nothing is deleted then.
    pub fn delete_mates(&mut self, names: &[Name]) -> Result<(), AssemblyError> {
        let Some(first) = names.first() else {
            return Ok(());
        };
        for name in names {
            self.mate(name)?;
        }
        self.change_mates(first, |mates| mates.retain(|m| !names.contains(&m.name)))
    }

    /// The mate `name` of the root assembly.
    ///
    /// # Errors
    /// [`AssemblyError::UnknownName`].
    pub fn mate(&self, name: &Name) -> Result<&Mate, AssemblyError> {
        self.root_assembly()
            .mate(name)
            .ok_or_else(|| AssemblyError::UnknownName { name: name.clone() })
    }

    /// The mates of the root assembly with a reference in one of the components `components`, or in a pattern
    /// instance or mirrored component whose seed is one of them: the mates that go when the components are deleted
    /// with their mates.
    ///
    /// # Cost
    /// The members of the root; per reference of a mate O(members) comparisons of names.
    pub fn mates_on(&self, components: &[Name]) -> Vec<Name> {
        let (members, _) = self.members(self.root());
        let on = |first: &Name| {
            components.contains(first)
                || members.iter().any(|m| {
                    m.name == *first
                        && match &m.origin {
                            Origin::Component { .. } => false,
                            Origin::PatternInstance { seed, .. } | Origin::Mirrored { seed, .. } => {
                                components.contains(seed)
                            }
                        }
                })
        };
        self.root_assembly()
            .mates()
            .iter()
            .filter(|mate| {
                mate.kind
                    .references()
                    .iter()
                    .any(|r| r.path().is_some_and(|path| on(path.first())))
            })
            .map(|mate| mate.name.clone())
            .collect()
    }

    /// Moves the component `name` of the root assembly towards `pose` as far as the mates of the root allow, the other
    /// free components moving least: its pose is anchored at `pose` with the weight of a drag. A component the solve
    /// does not move (fixed or suppressed) is put at `pose`, and the free components follow it at the next
    /// regeneration.
    ///
    /// # Errors
    /// [`AssemblyError::UnknownName`]; [`AssemblyError::PoseOutside`].
    ///
    /// # Preconditions
    /// The document is regenerated.
    ///
    /// # Cost
    /// The solve of the root.
    pub fn move_by_mates(&mut self, name: &Name, pose: Pose) -> Result<(), AssemblyError> {
        if !pose.is_within_extent() {
            return Err(AssemblyError::PoseOutside);
        }
        let component = self.component(name)?;
        if component.fixed || component.suppressed {
            return self.move_component(name, pose);
        }
        self.solve_root(Anchor::Pose { component: name, pose }, &[]);
        Ok(())
    }

    /// Drags the component `name` of the root assembly: its point `grab` (in the coordinates of its definition) is
    /// pulled towards `target` (in the coordinates of the root) as far as the mates allow, the other free components
    /// moving least. The components the last solve found without degrees of freedom are known: they cannot move
    /// without breaking a mate. A fixed or suppressed component does not move.
    ///
    /// # Errors
    /// [`AssemblyError::UnknownName`].
    ///
    /// # Preconditions
    /// The document is regenerated.
    ///
    /// # Cost
    /// The solve of the root's blocks without the known components.
    pub fn drag(&mut self, name: &Name, grab: Vec3, target: Vec3) -> Result<(), AssemblyError> {
        self.component(name)?;
        let known: Vec<Name> = self.mate_solution(self.root()).map_or_else(Vec::new, |solution| {
            solution
                .components
                .iter()
                .filter(|(n, state)| *state == ComponentState::Free(0) && n != name)
                .map(|(n, _)| n.clone())
                .collect()
        });
        let anchor = Anchor::Grab {
            component: name,
            grab,
            target,
        };
        self.solve_root(anchor, &known);
        Ok(())
    }

    /// The solution of the mates of the assembly `id` at its last solve: the states of its mates and components and
    /// why mates failed; none for a part or a mirror image and before the first regeneration.
    pub fn mate_solution(&self, id: DefinitionId) -> Option<&MateSolution> {
        self.entry(id).and_then(|e| e.solved.as_deref()).map(|s| &s.solution)
    }

    /// Solves the mates of every assembly of the document whose solution does not hold for the revisions of what it
    /// reaches, an assembly after the assemblies it places, and stores the poses the solves find and the solutions:
    /// the end of a regeneration.
    ///
    /// # Cost
    /// One solve per changed assembly; where every mate holds, one evaluation and the analysis per block.
    pub(crate) fn place_by_mates(&mut self) {
        let assemblies: Vec<DefinitionId> = self
            .children_first()
            .into_iter()
            .filter(|&id| self.definition(id).assembly().is_some())
            .collect();
        for id in assemblies {
            if self.current_solution(id).is_some() {
                continue;
            }
            let mates = self.definition(id).assembly().expect("filtered above").mates().to_vec();
            let request = SolveRequest {
                mates: &mates,
                anchor: Anchor::Stored,
                known: &[],
            };
            let solution = self.solve_mates(id, &request);
            self.store_solution(id, solution);
        }
    }

    /// Solves the mates of the root with `anchor` and `known` and stores the poses found. The solution is stored where
    /// it analyses every component (none known); else the last one stays, and the next regeneration solves again.
    fn solve_root(&mut self, anchor: Anchor<'_>, known: &[Name]) {
        let root = self.root();
        let mates = self.root_assembly().mates().to_vec();
        let solution = self.solve_mates(
            root,
            &SolveRequest {
                mates: &mates,
                anchor,
                known,
            },
        );
        if known.is_empty() {
            self.store_solution(root, solution);
        } else {
            self.set_poses(root, &solution.poses);
        }
    }

    /// Stores the poses of `solution` in the assembly `id`, then the solution with the revisions it holds for.
    fn store_solution(&mut self, id: DefinitionId, solution: MateSolution) {
        self.set_poses(id, &solution.poses);
        let solved = Solved {
            revisions: self.revisions(id),
            solution,
            bounds: OnceLock::new(),
        };
        let at = self
            .table
            .binary_search_by_key(&id, |e| e.id)
            .expect("an id of the table");
        Arc::make_mut(&mut self.table)[at].solved = Some(Arc::new(solved));
    }

    /// The last solution of the assembly `id` where it holds for the revisions of what the assembly reaches now; none
    /// where a definition changed since, before the first regeneration, and for a part or a mirror image.
    ///
    /// # Cost
    /// That of [`AssemblyDocument::reached`].
    fn current_solution(&self, id: DefinitionId) -> Option<&Solved> {
        self.entry(id)
            .and_then(|e| e.solved.as_deref())
            .filter(|s| s.revisions == self.revisions(id))
    }

    /// The box of the definition `id` in its own coordinates: [`AssemblyDocument::occurrence_box`] without a motion.
    ///
    /// # Preconditions
    /// As for [`AssemblyDocument::occurrence_box`].
    ///
    /// # Cost
    /// For a part, and for an assembly placed by its mates, that of [`AssemblyDocument::occurrence_box`] once per
    /// build or solve; after that O(1) for a part and that of [`AssemblyDocument::reached`] for an assembly. For the
    /// mirror image of an assembly that of the assembly.
    pub(crate) fn definition_box(&self, id: DefinitionId) -> Box3 {
        if let Some(built) = self.built(id) {
            return built.bounds();
        }
        // The image in the plane x = 0 of a box along the axes is the box of the images.
        if let Content::Mirror { of } = self.definition(id).content {
            return self.definition_box(of).transformed(&right_reflection());
        }
        let computed = || self.occurrence_box(id, &Transform::IDENTITY);
        match self.current_solution(id) {
            Some(solved) => *solved.bounds.get_or_init(computed),
            None => computed(),
        }
    }

    /// The revisions of `id` and of every definition it reaches, sorted by id.
    fn revisions(&self, id: DefinitionId) -> Vec<(DefinitionId, u64)> {
        self.reached(id)
            .into_iter()
            .map(|d| (d, self.definition(d).revision))
            .collect()
    }

    /// Stores `poses` of components of the assembly `id`, changing the assembly (and its revision) only where a pose
    /// differs.
    fn set_poses(&mut self, id: DefinitionId, poses: &[(Name, Pose)]) {
        let assembly = self
            .definition(id)
            .assembly()
            .expect("poses of an assembly's components");
        let changed = poses
            .iter()
            .any(|(name, pose)| assembly.component(name).is_some_and(|c| c.pose != *pose));
        if !changed {
            return;
        }
        let Content::Assembly(assembly) = &mut self.definition_mut(id).content else {
            unreachable!("an assembly, checked above")
        };
        for (name, pose) in poses {
            if let Some(component) = assembly.components_mut().iter_mut().find(|c| c.name == *name) {
                component.pose = *pose;
            }
        }
    }

    /// The mate `name` of `settings`, checked and completed in the root.
    ///
    /// # Errors
    /// [`AssemblyError::Mate`].
    fn completed(&self, name: Name, settings: MateSettings, suppressed: bool) -> Result<Mate, AssemblyError> {
        let mut mate = Mate {
            name,
            kind: settings.kind,
            alignment: settings.alignment,
            side: settings.side,
            limits: settings.limits,
            suppressed,
        };
        mate.check().map_err(|error| {
            AssemblyError::Mate(Box::new(MateError::Parameter {
                mate: mate.name.clone(),
                error,
            }))
        })?;
        self.complete_mate(self.root(), &mut mate)
            .map_err(|error| AssemblyError::Mate(Box::new(error)))?;
        Ok(mate)
    }

    /// Applies `change` to the mates of a copy of the root and keeps it if the root meets its invariant; `name` is a
    /// mate changed.
    fn change_mates(&mut self, name: &Name, change: impl FnOnce(&mut Vec<Mate>)) -> Result<(), AssemblyError> {
        self.change_root(|assembly| {
            change(assembly.mates_mut());
            Ok(((), name.clone()))
        })
    }
}
