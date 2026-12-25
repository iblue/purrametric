//! The assembly document: the table of definitions shared by every level of nesting, its root assembly, the
//! invariants between definitions and the edits of the root assembly that keep them.

use std::collections::BTreeMap;
use std::sync::Arc;

use pm_features::{Look, Part, PatternLayout, SEED};
use pm_naming::{Name, NameBody, Token};

use crate::assembly::{
    Assembly, Component, ComponentMirror, ComponentPattern, ExplodeMotion, ExplodeStep, ExplodedView, MirrorPlane,
    Moved, component_pattern_kind,
};
use crate::build::Built;
use crate::definition::{Content, Definition, DefinitionId, Source};
use crate::error::{AssemblyError, Malformed};
use crate::occurrence::OccurrencePath;
use crate::place::Solved;
use crate::pose::Pose;

/// A definition of the table with what its regeneration built.
#[derive(Clone, Debug)]
pub(crate) struct Entry {
    pub(crate) id: DefinitionId,
    pub(crate) definition: Arc<Definition>,
    /// The final state of a part or of the mirror image of a part, at the revision it was built for; none before the
    /// first regeneration and for an assembly or the mirror image of one.
    pub(crate) built: Option<Arc<Built>>,
    /// The solution of an assembly's mates at the last regeneration; none before it and for a part or a mirror image.
    pub(crate) solved: Option<Arc<Solved>>,
}

/// What an inserted component places, or what replaces a definition's content.
pub enum Incoming {
    /// A part read from bytes: a part file of a library entry or a file.
    Part {
        /// The part, boxed as in [`Content::Part`].
        part: Box<Part>,
        /// Its label.
        label: String,
        /// The library entry it came from.
        source: Option<Source>,
    },
    /// An assembly read from bytes: its root and every definition it reaches, each taken in by the same rule.
    Document(AssemblyDocument),
    /// A definition of this document.
    Existing(DefinitionId),
}

/// The flags of a component to change; none keeps a flag.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ComponentSettings {
    /// Fixed or placed.
    pub fixed: Option<bool>,
    /// Suppressed.
    pub suppressed: Option<bool>,
    /// Hidden.
    pub hidden: Option<bool>,
    /// The look that overrides the definition's; `Some(None)` removes it.
    pub appearance: Option<Option<Look>>,
}

/// An assembly document: definitions with an identity of their own, and the root assembly the document shows.
///
/// Invariant: the ids are sorted and unique, `next` lies above every id; the root is an assembly; every definition a
/// component, a mirror image or a component mirror needs exists (the mirror image of a seed's definition, of every
/// definition a mirrored assembly places); no component places a mirror image, no mirror image is of a mirror image,
/// and a definition has at most one mirror image; no assembly reaches itself; the root reaches every definition.
/// Established by [`AssemblyDocument::new`] and [`AssemblyDocument::restore`], kept by every edit, which ends by
/// adding the mirror images it needs and dropping the definitions the root no longer reaches.
///
/// # Cost
/// Cloning is O(1): the table lies behind an `Arc`, each definition and its built state behind its own. An edit
/// copies the table once (a pointer per definition) and the definition it changes.
#[derive(Clone, Debug)]
pub struct AssemblyDocument {
    pub(crate) table: Arc<Vec<Entry>>,
    next: u32,
    root: DefinitionId,
}

impl AssemblyDocument {
    /// A document whose root is an empty assembly labelled `label`.
    pub fn new(label: String) -> AssemblyDocument {
        let root = DefinitionId(0);
        AssemblyDocument {
            table: Arc::new(vec![Entry {
                id: root,
                definition: Arc::new(Definition::new(Content::Assembly(Box::default()), label)),
                built: None,
                solved: None,
            }]),
            next: 1,
            root,
        }
    }

    /// The document of these definitions, as a file stores them, checked against the invariant; nothing is built
    /// yet ([`AssemblyDocument::regenerate`]).
    ///
    /// # Errors
    /// [`AssemblyError::Malformed`] for ids out of order or not below `next`, a root that is no assembly, a mirror
    /// image of a mirror image, two mirror images of one definition or a component of a mirror image;
    /// [`AssemblyError::DefinitionMissing`], [`AssemblyError::DefinitionCycle`] and
    /// [`AssemblyError::DefinitionUnused`] for the first definition that breaks those parts of the invariant.
    ///
    /// # Cost
    /// O(definitions + components) with a binary search per edge.
    pub fn restore(
        definitions: Vec<(DefinitionId, Definition)>,
        next: DefinitionId,
        root: DefinitionId,
    ) -> Result<AssemblyDocument, AssemblyError> {
        let ordered = definitions.windows(2).all(|w| w[0].0 < w[1].0);
        let below = definitions.last().is_none_or(|(id, _)| *id < next);
        if !(ordered && below) {
            return Err(AssemblyError::Malformed(Malformed::DefinitionIds));
        }
        let document = AssemblyDocument {
            table: Arc::new(
                definitions
                    .into_iter()
                    .map(|(id, definition)| Entry {
                        id,
                        definition: Arc::new(definition),
                        built: None,
                        solved: None,
                    })
                    .collect(),
            ),
            next: next.0,
            root,
        };
        document.check()?;
        Ok(document)
    }

    /// Checks the invariant between definitions.
    fn check(&self) -> Result<(), AssemblyError> {
        let root = self
            .find(self.root)
            .ok_or(AssemblyError::DefinitionMissing { definition: self.root })?;
        if root.assembly().is_none() {
            return Err(AssemblyError::Malformed(Malformed::RootNotAssembly));
        }
        let mut mirrored = Vec::new();
        for entry in self.table.iter() {
            match &entry.definition.content {
                Content::Mirror { of } => {
                    let original = self
                        .find(*of)
                        .ok_or(AssemblyError::DefinitionMissing { definition: *of })?;
                    if original.mirror_of().is_some() {
                        return Err(AssemblyError::Malformed(Malformed::MirrorOfMirror));
                    }
                    mirrored.push(*of);
                }
                Content::Assembly(assembly) => {
                    for component in assembly.components() {
                        let placed = self
                            .find(component.definition)
                            .ok_or(AssemblyError::DefinitionMissing {
                                definition: component.definition,
                            })?;
                        if placed.mirror_of().is_some() {
                            return Err(AssemblyError::Malformed(Malformed::MirrorPlaced));
                        }
                    }
                }
                Content::Part(_) => {}
            }
        }
        mirrored.sort_unstable();
        if mirrored.windows(2).any(|w| w[0] == w[1]) {
            return Err(AssemblyError::Malformed(Malformed::TwoMirrors));
        }
        for entry in self.table.iter() {
            self.edges(entry.id)?;
        }
        self.check_acyclic()?;
        let reached = self.reached(self.root);
        if let Some(unused) = self.table.iter().find(|e| reached.binary_search(&e.id).is_err()) {
            return Err(AssemblyError::DefinitionUnused { definition: unused.id });
        }
        Ok(())
    }

    /// Checks that no definition reaches itself.
    fn check_acyclic(&self) -> Result<(), AssemblyError> {
        // Per definition: not visited, on the current path, finished.
        let mut marks: BTreeMap<DefinitionId, bool> = BTreeMap::new();
        for entry in self.table.iter() {
            let mut stack = vec![(entry.id, 0usize)];
            if marks.contains_key(&entry.id) {
                continue;
            }
            marks.insert(entry.id, false);
            while let Some(&(at, next)) = stack.last() {
                let edges = self.edges(at).expect("checked before");
                if let Some(&to) = edges.get(next) {
                    stack.last_mut().expect("not empty").1 += 1;
                    match marks.get(&to) {
                        Some(false) => return Err(AssemblyError::DefinitionCycle { definition: to }),
                        Some(true) => {}
                        None => {
                            marks.insert(to, false);
                            stack.push((to, 0));
                        }
                    }
                } else {
                    marks.insert(at, true);
                    stack.pop();
                }
            }
        }
        Ok(())
    }

    /// The root assembly's definition.
    pub fn root(&self) -> DefinitionId {
        self.root
    }

    /// The id the next new definition gets.
    pub fn next_id(&self) -> DefinitionId {
        DefinitionId(self.next)
    }

    /// The definitions, sorted by id.
    pub fn definitions(&self) -> impl Iterator<Item = (DefinitionId, &Definition)> + '_ {
        self.table.iter().map(|e| (e.id, &*e.definition))
    }

    /// The definition `id`, none if the document has none of that id.
    ///
    /// # Cost
    /// O(log definitions).
    pub fn find(&self, id: DefinitionId) -> Option<&Definition> {
        self.entry(id).map(|e| &*e.definition)
    }

    /// The entry of `id`.
    pub(crate) fn entry(&self, id: DefinitionId) -> Option<&Entry> {
        self.table
            .binary_search_by_key(&id, |e| e.id)
            .ok()
            .map(|at| &self.table[at])
    }

    /// The definition `id`.
    ///
    /// # Preconditions
    /// `id` is a definition of the document.
    pub fn definition(&self, id: DefinitionId) -> &Definition {
        self.find(id)
            .unwrap_or_else(|| panic!("{id:?} is a definition of the document"))
    }

    /// The root assembly.
    pub fn root_assembly(&self) -> &Assembly {
        self.definition(self.root)
            .assembly()
            .expect("the root of a document is an assembly")
    }

    /// The mirror image of `id`: the original of a mirror image, else the definition that is its mirror image, none
    /// if the document has none.
    ///
    /// # Cost
    /// O(definitions) for a part or an assembly.
    pub fn mirror_of(&self, id: DefinitionId) -> Option<DefinitionId> {
        if let Some(of) = self.find(id).and_then(Definition::mirror_of) {
            return Some(of);
        }
        self.table
            .iter()
            .find(|e| e.definition.mirror_of() == Some(id))
            .map(|e| e.id)
    }

    /// The definitions `id` places directly: an assembly the definitions of its components and the mirror images
    /// its mirrors place; a mirror image its original and, for an assembly, the mirror images of what the original
    /// places.
    ///
    /// # Errors
    /// [`AssemblyError::DefinitionMissing`] if a mirror image it needs does not exist (the original named).
    pub(crate) fn edges(&self, id: DefinitionId) -> Result<Vec<DefinitionId>, AssemblyError> {
        let mut edges = Vec::new();
        match &self.definition(id).content {
            Content::Part(_) => {}
            Content::Assembly(assembly) => {
                edges.extend(assembly.components().iter().map(|c| c.definition));
                for mirror in assembly.mirrors() {
                    for seed in &mirror.seeds {
                        let original = assembly.component(seed).expect("a seed is a component").definition;
                        edges.push(self.needed_mirror(original)?);
                    }
                }
            }
            Content::Mirror { of } => {
                edges.push(*of);
                if self.definition(*of).assembly().is_some() {
                    for placed in self.edges(*of)? {
                        edges.push(self.needed_mirror(placed)?);
                    }
                }
            }
        }
        edges.sort_unstable();
        edges.dedup();
        Ok(edges)
    }

    /// The mirror image of `id`, which must exist.
    fn needed_mirror(&self, id: DefinitionId) -> Result<DefinitionId, AssemblyError> {
        self.mirror_of(id)
            .ok_or(AssemblyError::DefinitionMissing { definition: id })
    }

    /// Every definition `from` reaches, itself included, sorted.
    ///
    /// # Preconditions
    /// The document holds every mirror image it needs (its invariant).
    ///
    /// # Cost
    /// O(definitions reached × their edges).
    pub fn reached(&self, from: DefinitionId) -> Vec<DefinitionId> {
        let mut reached = vec![from];
        let mut stack = vec![from];
        while let Some(at) = stack.pop() {
            for to in self.edges(at).expect("the document holds every mirror image it needs") {
                if let Err(slot) = reached.binary_search(&to) {
                    reached.insert(slot, to);
                    stack.push(to);
                }
            }
        }
        reached
    }

    /// The document whose root is the assembly `id` and whose definitions are those it reaches, with what they built:
    /// what an assembly definition is on its own, e.g. to export it.
    ///
    /// # Preconditions
    /// `id` is an assembly of the document.
    pub fn extract(&self, id: DefinitionId) -> AssemblyDocument {
        assert!(
            self.definition(id).assembly().is_some(),
            "only an assembly is the root of a document"
        );
        let reached = self.reached(id);
        AssemblyDocument {
            table: Arc::new(
                self.table
                    .iter()
                    .filter(|e| reached.binary_search(&e.id).is_ok())
                    .cloned()
                    .collect(),
            ),
            next: self.next,
            root: id,
        }
    }

    /// The definition `id`, to change: its content changes, so its revision grows.
    pub(crate) fn definition_mut(&mut self, id: DefinitionId) -> &mut Definition {
        let at = self
            .table
            .binary_search_by_key(&id, |e| e.id)
            .unwrap_or_else(|_| panic!("{id:?} is a definition of the document"));
        let definition = Arc::make_mut(&mut Arc::make_mut(&mut self.table)[at].definition);
        definition.revision += 1;
        definition
    }

    /// The root assembly, to change.
    pub(crate) fn root_mut(&mut self) -> &mut Assembly {
        match &mut self.definition_mut(self.root).content {
            Content::Assembly(assembly) => assembly,
            Content::Part(_) | Content::Mirror { .. } => unreachable!("the root of a document is an assembly"),
        }
    }

    /// Adds `definition` under a new id.
    fn add(&mut self, definition: Definition, built: Option<Arc<Built>>) -> DefinitionId {
        let id = DefinitionId(self.next);
        self.next += 1;
        Arc::make_mut(&mut self.table).push(Entry {
            id,
            definition: Arc::new(definition),
            built,
            solved: None,
        });
        id
    }

    /// Adds the mirror images the document needs and drops the definitions the root no longer reaches and the
    /// in-context links that hold nothing any more: the end of every edit.
    fn settle(&mut self) {
        loop {
            let mut wanted = Vec::new();
            for entry in self.table.iter() {
                match &entry.definition.content {
                    Content::Part(_) => {}
                    Content::Assembly(assembly) => {
                        for mirror in assembly.mirrors() {
                            for seed in &mirror.seeds {
                                wanted.push(assembly.component(seed).expect("a seed is a component").definition);
                            }
                        }
                    }
                    Content::Mirror { of } => {
                        if let Some(original) = self.definition(*of).assembly() {
                            wanted.extend(original.components().iter().map(|c| c.definition));
                            for mirror in original.mirrors() {
                                for seed in &mirror.seeds {
                                    let seeded = original.component(seed).expect("a seed is a component");
                                    wanted.push(seeded.definition);
                                }
                            }
                        }
                    }
                }
            }
            wanted.sort_unstable();
            wanted.dedup();
            let missing: Vec<DefinitionId> = wanted.into_iter().filter(|&w| self.mirror_of(w).is_none()).collect();
            if missing.is_empty() {
                break;
            }
            for original in missing {
                let label = self.definition(original).label.clone();
                self.add(Definition::new(Content::Mirror { of: original }, label), None);
            }
        }
        let reached = self.reached(self.root);
        if reached.len() != self.table.len() {
            Arc::make_mut(&mut self.table).retain(|e| reached.binary_search(&e.id).is_ok());
        }
        self.settle_links();
    }

    /// Takes `incoming` into the document and returns its definition: an existing one as it is; a part or each
    /// definition of an assembly document, children first, as the definition of the same content if the document
    /// has one (its canonical bytes, by `canonical`, equal), else as a new definition; a mirror image as the mirror
    /// image the document has of its original, else as a new one.
    ///
    /// # Errors
    /// [`AssemblyError::DefinitionMissing`] for an existing id the document lacks;
    /// [`AssemblyError::MirrorImagePlaced`] for an existing mirror image.
    fn take_in(
        &mut self,
        incoming: Incoming,
        canonical: &dyn Fn(&Content) -> Vec<u8>,
    ) -> Result<DefinitionId, AssemblyError> {
        match incoming {
            Incoming::Existing(id) => {
                let definition = self
                    .find(id)
                    .ok_or(AssemblyError::DefinitionMissing { definition: id })?;
                if definition.mirror_of().is_some() {
                    return Err(AssemblyError::MirrorImagePlaced { definition: id });
                }
                Ok(id)
            }
            Incoming::Part { part, label, source } => {
                let mut definition = Definition::new(Content::Part(part), label);
                definition.source = source;
                Ok(self.same_or_added(definition, None, canonical))
            }
            Incoming::Document(other) => {
                let mut map: BTreeMap<DefinitionId, DefinitionId> = BTreeMap::new();
                for id in other.children_first() {
                    let entry = other.entry(id).expect("a reached definition is one of the document");
                    let mut definition = (*entry.definition).clone();
                    let mapped = |d: DefinitionId| *map.get(&d).expect("children are taken in before their parents");
                    definition.content = match definition.content {
                        Content::Mirror { of } => {
                            let original = mapped(of);
                            if let Some(image) = self.mirror_of(original) {
                                map.insert(id, image);
                                continue;
                            }
                            Content::Mirror { of: original }
                        }
                        Content::Assembly(assembly) => Content::Assembly(Box::new(assembly.remapped(mapped))),
                        part @ Content::Part(_) => part,
                    };
                    let taken = self.same_or_added(definition, entry.built.clone(), canonical);
                    map.insert(id, taken);
                }
                Ok(map[&other.root])
            }
        }
    }

    /// The definition of the document with the content of `definition`, else `definition` added; a mirror image is
    /// always added (its caller looked for the existing one).
    fn same_or_added(
        &mut self,
        definition: Definition,
        built: Option<Arc<Built>>,
        canonical: &dyn Fn(&Content) -> Vec<u8>,
    ) -> DefinitionId {
        let same_kind = |a: &Content, b: &Content| {
            matches!(
                (a, b),
                (Content::Part(_), Content::Part(_)) | (Content::Assembly(_), Content::Assembly(_))
            )
        };
        if definition.mirror_of().is_none() {
            let bytes = canonical(&definition.content);
            let same = self.table.iter().find(|e| {
                same_kind(&e.definition.content, &definition.content) && canonical(&e.definition.content) == bytes
            });
            if let Some(same) = same {
                return same.id;
            }
        }
        let built = built.filter(|b| b.revision == definition.revision);
        self.add(definition, built)
    }

    /// The definitions the root reaches, each after every definition it reaches.
    pub(crate) fn children_first(&self) -> Vec<DefinitionId> {
        let mut order = Vec::new();
        let mut done: Vec<DefinitionId> = Vec::new();
        let mut stack = vec![(self.root, 0usize)];
        while let Some(&(at, next)) = stack.last() {
            let edges = self.edges(at).expect("the document holds every mirror image it needs");
            match edges.get(next) {
                Some(&to) => {
                    stack.last_mut().expect("not empty").1 += 1;
                    if done.binary_search(&to).is_err() && stack.iter().all(|(s, _)| *s != to) {
                        stack.push((to, 0));
                    }
                }
                None => {
                    stack.pop();
                    if let Err(slot) = done.binary_search(&at) {
                        done.insert(slot, at);
                        order.push(at);
                    }
                }
            }
        }
        order
    }

    /// Checks that `definition` does not reach the root, where it would be placed.
    fn check_not_reaching_root(&self, definition: DefinitionId) -> Result<(), AssemblyError> {
        if self.reached(definition).binary_search(&self.root).is_ok() {
            return Err(AssemblyError::DefinitionCycle { definition });
        }
        Ok(())
    }

    /// Adds a component of `incoming` to the root assembly at `pose`, placed (not fixed), with the next instance
    /// number of its definition. Bytes whose content a definition of the document has reuse that definition
    /// ([`Incoming`]).
    ///
    /// # Parameters
    /// - `incoming`: what it places.
    /// - `pose`: where.
    /// - `canonical`: the canonical bytes of a content, as the file writes it, by which contents compare.
    ///
    /// # Returns
    /// The name of the new component.
    ///
    /// # Errors
    /// [`AssemblyError::PoseOutside`]; [`AssemblyError::DefinitionCycle`] if the definition reaches the root; those
    /// of taking `incoming` in. The document is unchanged then.
    ///
    /// # Cost
    /// For bytes, the canonical bytes of every definition of the same kind once; the table copied once.
    pub fn insert_component(
        &mut self,
        incoming: Incoming,
        pose: Pose,
        canonical: &dyn Fn(&Content) -> Vec<u8>,
    ) -> Result<Name, AssemblyError> {
        if !pose.is_within_extent() {
            return Err(AssemblyError::PoseOutside);
        }
        let mut document = self.clone();
        let definition = document.take_in(incoming, canonical)?;
        document.check_not_reaching_root(definition)?;
        let root = document.root_mut();
        let instance = root.draw_instance(definition);
        let name = root.new_name(Token::Component);
        root.components_mut().push(Component {
            name: name.clone(),
            definition,
            instance,
            pose,
            fixed: false,
            suppressed: false,
            hidden: false,
            appearance: None,
        });
        document.settle();
        *self = document;
        Ok(name)
    }

    /// The component `name` of the root assembly.
    ///
    /// # Errors
    /// [`AssemblyError::UnknownName`].
    pub fn component(&self, name: &Name) -> Result<&Component, AssemblyError> {
        self.root_assembly()
            .component(name)
            .ok_or_else(|| AssemblyError::UnknownName { name: name.clone() })
    }

    /// The component `name` of the root assembly, to change.
    fn component_mut(&mut self, name: &Name) -> Result<&mut Component, AssemblyError> {
        self.component(name)?;
        Ok(self
            .root_mut()
            .components_mut()
            .iter_mut()
            .find(|c| c.name == *name)
            .expect("found above"))
    }

    /// Gives the component `name` a new definition with the content, label and source of its old one, which then
    /// goes its own way; the component keeps its name and instance number, so what refers to it still resolves. What
    /// the part took in context while it was edited from this component follows its sources in the new definition.
    ///
    /// # Errors
    /// [`AssemblyError::UnknownName`].
    pub fn make_independent(&mut self, name: &Name) -> Result<DefinitionId, AssemblyError> {
        let component = self.component(name)?.clone();
        let entry = self
            .entry(component.definition)
            .expect("a component's definition exists")
            .clone();
        let mut definition = (*entry.definition).clone();
        definition.revision = 0;
        let built = entry
            .built
            .filter(|b| b.revision == entry.definition.revision)
            .map(|b| {
                let mut b = (*b).clone();
                b.revision = 0;
                Arc::new(b)
            });
        let id = self.add(definition, built);
        let root = self.root_mut();
        root.raise_instance(id, component.instance + 1);
        let moved = root
            .components_mut()
            .iter_mut()
            .find(|c| c.name == *name)
            .expect("found above");
        moved.definition = id;
        let own = OccurrencePath::top(name.clone());
        for link in root.links_mut() {
            if link.definition == component.definition && link.edited_from == own {
                link.definition = id;
            }
        }
        self.settle();
        Ok(id)
    }

    /// Changes the flags of the component `name`.
    ///
    /// # Errors
    /// [`AssemblyError::UnknownName`].
    pub fn set_component(&mut self, name: &Name, settings: ComponentSettings) -> Result<(), AssemblyError> {
        let component = self.component_mut(name)?;
        if let Some(fixed) = settings.fixed {
            component.fixed = fixed;
        }
        if let Some(suppressed) = settings.suppressed {
            component.suppressed = suppressed;
        }
        if let Some(hidden) = settings.hidden {
            component.hidden = hidden;
        }
        if let Some(appearance) = settings.appearance {
            component.appearance = appearance;
        }
        Ok(())
    }

    /// Sets the stored pose of the component `name`.
    ///
    /// # Errors
    /// [`AssemblyError::UnknownName`]; [`AssemblyError::PoseOutside`].
    pub fn move_component(&mut self, name: &Name, pose: Pose) -> Result<(), AssemblyError> {
        if !pose.is_within_extent() {
            return Err(AssemblyError::PoseOutside);
        }
        self.component_mut(name)?.pose = pose;
        Ok(())
    }

    /// Deletes the components `names` of the root assembly: they leave the seeds of patterns and mirrors (a pattern
    /// or mirror without seeds goes with them), the steps of exploded views (a step that moves nothing goes), and the
    /// in-context links made in them; a definition no longer used goes with its last component. With `with_mates`
    /// the mates with a reference in them go too ([`AssemblyDocument::mates_on`]); else those mates stay, and their
    /// references no longer resolve.
    ///
    /// # Errors
    /// [`AssemblyError::UnknownName`] for a name that is no component; nothing is deleted then.
    pub fn delete_components(&mut self, names: &[Name], with_mates: bool) -> Result<(), AssemblyError> {
        for name in names {
            self.component(name)?;
        }
        let mates = if with_mates { self.mates_on(names) } else { Vec::new() };
        let gone = |path: &crate::OccurrencePath| names.contains(path.first());
        let root = self.root_mut();
        root.mates_mut().retain(|m| !mates.contains(&m.name));
        root.components_mut().retain(|c| !names.contains(&c.name));
        root.patterns_mut().retain_mut(|p| {
            p.seeds.retain(|s| !names.contains(s));
            !p.seeds.is_empty()
        });
        root.mirrors_mut().retain_mut(|m| {
            m.seeds.retain(|s| !names.contains(s));
            !m.seeds.is_empty()
        });
        for view in root.explodes_mut() {
            view.steps.retain_mut(|step| {
                step.moved.retain(|m| !gone(&m.path));
                !step.moved.is_empty()
            });
        }
        root.links_mut().retain(|l| !gone(&l.edited_from));
        self.settle();
        Ok(())
    }

    /// Puts `incoming` in place of the definition of the component `name`, which gets the next instance number of
    /// its new definition; references to the component are resolved again by name in the new definition.
    ///
    /// # Errors
    /// [`AssemblyError::UnknownName`]; [`AssemblyError::DefinitionCycle`]; those of taking `incoming` in. The
    /// document is unchanged then.
    pub fn replace_definition(
        &mut self,
        name: &Name,
        incoming: Incoming,
        canonical: &dyn Fn(&Content) -> Vec<u8>,
    ) -> Result<DefinitionId, AssemblyError> {
        self.component(name)?;
        let mut document = self.clone();
        let definition = document.take_in(incoming, canonical)?;
        document.check_not_reaching_root(definition)?;
        let root = document.root_mut();
        let instance = root.draw_instance(definition);
        let component = root
            .components_mut()
            .iter_mut()
            .find(|c| c.name == *name)
            .expect("found above");
        component.definition = definition;
        component.instance = instance;
        document.settle();
        *self = document;
        Ok(definition)
    }

    /// Replaces the content of the definition `id` by `incoming`'s, from the library entry `source`: every component
    /// of it, at every level, places the new content.
    ///
    /// # Errors
    /// [`AssemblyError::DefinitionMissing`]; [`AssemblyError::ContentKind`] for content of another kind, or a mirror
    /// image or an existing definition as `incoming`; [`AssemblyError::DefinitionCycle`] if the new content reaches
    /// `id`. The document is unchanged then.
    pub fn update_from_library(
        &mut self,
        id: DefinitionId,
        incoming: Incoming,
        source: Source,
        canonical: &dyn Fn(&Content) -> Vec<u8>,
    ) -> Result<(), AssemblyError> {
        let old = self
            .find(id)
            .ok_or(AssemblyError::DefinitionMissing { definition: id })?;
        let mut document = self.clone();
        let content = match (&old.content, incoming) {
            (Content::Part(_), Incoming::Part { part, .. }) => Content::Part(part),
            (Content::Assembly(_), incoming @ Incoming::Document(_)) => {
                // The new root taken in as a definition of its own, whose content then takes `id`'s place; the
                // definition it was taken in as is dropped by the end of the edit if nothing else places it.
                let taken = document.take_in(incoming, canonical)?;
                let assembly = document
                    .definition(taken)
                    .assembly()
                    .expect("the root of a document is an assembly")
                    .clone();
                let reaches = assembly
                    .components()
                    .iter()
                    .any(|c| document.reached(c.definition).binary_search(&id).is_ok());
                if reaches {
                    return Err(AssemblyError::DefinitionCycle { definition: id });
                }
                Content::Assembly(Box::new(assembly))
            }
            _ => return Err(AssemblyError::ContentKind { definition: id }),
        };
        let definition = document.definition_mut(id);
        definition.content = content;
        definition.source = Some(source);
        document.settle();
        *self = document;
        Ok(())
    }

    /// Puts `part` in place of the part of the definition `id`, e.g. after an edit in context; every occurrence of
    /// the definition shares it. The in-context links of what the part no longer has go.
    ///
    /// # Errors
    /// [`AssemblyError::NotAPartDefinition`] if `id` is no part of the document.
    pub fn set_part(&mut self, id: DefinitionId, part: Part) -> Result<(), AssemblyError> {
        if self.find(id).and_then(Definition::part).is_none() {
            return Err(AssemblyError::NotAPartDefinition { definition: id });
        }
        self.definition_mut(id).content = Content::Part(Box::new(part));
        self.settle_links();
        Ok(())
    }

    /// Renames the definition `id`.
    ///
    /// # Errors
    /// [`AssemblyError::DefinitionMissing`].
    pub fn set_label(&mut self, id: DefinitionId, label: String) -> Result<(), AssemblyError> {
        if self.find(id).is_none() {
            return Err(AssemblyError::DefinitionMissing { definition: id });
        }
        let at = self.table.binary_search_by_key(&id, |e| e.id).expect("found above");
        Arc::make_mut(&mut Arc::make_mut(&mut self.table)[at].definition).label = label;
        Ok(())
    }

    /// Sets where the definition `id` was taken from: an entry of the library, or none for a definition of its own.
    ///
    /// # Errors
    /// [`AssemblyError::DefinitionMissing`].
    pub fn set_source(&mut self, id: DefinitionId, source: Option<Source>) -> Result<(), AssemblyError> {
        if self.find(id).is_none() {
            return Err(AssemblyError::DefinitionMissing { definition: id });
        }
        let at = self.table.binary_search_by_key(&id, |e| e.id).expect("found above");
        Arc::make_mut(&mut Arc::make_mut(&mut self.table)[at].definition).source = source;
        Ok(())
    }

    /// Applies `change` to a copy of the root assembly and keeps it if it meets the invariant of an assembly; `change`
    /// returns its result and the name of the object it changed, which a broken seed or carrier names.
    pub(crate) fn change_root<T>(
        &mut self,
        change: impl FnOnce(&mut Assembly) -> Result<(T, Name), AssemblyError>,
    ) -> Result<T, AssemblyError> {
        let mut assembly = self.root_assembly().clone();
        let (result, owner) = change(&mut assembly)?;
        assembly.check_invariant().map_err(|malformed| match malformed {
            Malformed::Seeds | Malformed::Carriers => AssemblyError::NotASeed { owner },
            other => AssemblyError::Malformed(other),
        })?;
        *self.root_mut() = assembly;
        self.settle();
        Ok(result)
    }

    /// Adds a component pattern of the components `seeds` of the root assembly.
    ///
    /// # Parameters
    /// - `seeds`: the components it copies.
    /// - `layout`: the directions or the axis, counts and spacings.
    /// - `carriers`: per direction or axis of the layout the occurrence its object lies in; none for a base axis.
    /// - `skipped`: the instances left out.
    ///
    /// # Returns
    /// The name of the pattern.
    ///
    /// # Errors
    /// [`AssemblyError::PatternUnsupported`]; [`AssemblyError::NotASeed`] for seeds or carriers that are no
    /// components of the root, or carriers that do not fit the layout; [`AssemblyError::Pattern`] with
    /// [`pm_features::ParameterError::SkipSeed`] for the seed among the skipped.
    pub fn add_pattern(
        &mut self,
        seeds: Vec<Name>,
        layout: PatternLayout,
        carriers: Vec<Option<crate::OccurrencePath>>,
        skipped: Vec<(u32, u32)>,
    ) -> Result<Name, AssemblyError> {
        self.change_root(|assembly| {
            let pattern = ComponentPattern {
                name: assembly.new_name(component_pattern_kind(&layout)),
                seeds,
                layout,
                carriers,
                skipped,
            };
            check_pattern(&pattern)?;
            let name = pattern.name.clone();
            assembly.patterns_mut().push(pattern);
            Ok((name.clone(), name))
        })
    }

    /// Replaces the component pattern `name` by one of these parameters ([`AssemblyDocument::add_pattern`]), which
    /// keeps its name and so the names of its instances.
    ///
    /// # Errors
    /// [`AssemblyError::UnknownName`]; [`AssemblyError::Malformed`] with [`Malformed::Names`] for a layout of the
    /// other kind (linear for circular, or the reverse); those of [`AssemblyDocument::add_pattern`].
    pub fn edit_pattern(
        &mut self,
        name: &Name,
        seeds: Vec<Name>,
        layout: PatternLayout,
        carriers: Vec<Option<crate::OccurrencePath>>,
        skipped: Vec<(u32, u32)>,
    ) -> Result<(), AssemblyError> {
        if !matches!(name.body(), NameBody::Numbered { kind, .. } if *kind == component_pattern_kind(&layout)) {
            return Err(AssemblyError::Malformed(Malformed::Names));
        }
        self.change_root(|assembly| {
            let pattern = assembly
                .patterns_mut()
                .iter_mut()
                .find(|p| p.name == *name)
                .ok_or_else(|| AssemblyError::UnknownName { name: name.clone() })?;
            *pattern = ComponentPattern {
                name: name.clone(),
                seeds,
                layout,
                carriers,
                skipped,
            };
            check_pattern(pattern)?;
            Ok(((), name.clone()))
        })
    }

    /// Adds a component mirror of the components `seeds` of the root assembly across `plane`; the mirror images of
    /// their definitions are made where the document has none.
    ///
    /// # Errors
    /// [`AssemblyError::NotASeed`] for seeds, or a plane's first component, that are no components of the root.
    pub fn add_mirror(&mut self, seeds: Vec<Name>, plane: MirrorPlane) -> Result<Name, AssemblyError> {
        self.change_root(|assembly| {
            let name = assembly.new_name(Token::ComponentMirror);
            assembly.mirrors_mut().push(ComponentMirror {
                name: name.clone(),
                seeds,
                plane,
            });
            Ok((name.clone(), name))
        })
    }

    /// Replaces the seeds and the plane of the component mirror `name`.
    ///
    /// # Errors
    /// [`AssemblyError::UnknownName`]; those of [`AssemblyDocument::add_mirror`].
    pub fn edit_mirror(&mut self, name: &Name, seeds: Vec<Name>, plane: MirrorPlane) -> Result<(), AssemblyError> {
        self.change_root(|assembly| {
            let mirror = assembly
                .mirrors_mut()
                .iter_mut()
                .find(|m| m.name == *name)
                .ok_or_else(|| AssemblyError::UnknownName { name: name.clone() })?;
            mirror.seeds = seeds;
            mirror.plane = plane;
            Ok(((), name.clone()))
        })
    }

    /// Adds an exploded view without steps to the root assembly.
    pub fn add_exploded_view(&mut self) -> Name {
        let root = self.root_mut();
        let name = root.new_name(Token::ExplodedView);
        root.explodes_mut().push(ExplodedView {
            name: name.clone(),
            steps: Vec::new(),
        });
        name
    }

    /// Adds a step to the exploded view `view`, or with `step` set, replaces that step's moved objects and motion.
    ///
    /// # Returns
    /// The name of the step.
    ///
    /// # Errors
    /// [`AssemblyError::UnknownName`] for an unknown view or step; [`AssemblyError::ExplodeMotion`] for a motion
    /// whose numbers are out of range ([`ExplodeMotion::is_valid`]) or a step that moves nothing.
    pub fn set_explode_step(
        &mut self,
        view: &Name,
        step: Option<&Name>,
        moved: Vec<Moved>,
        motion: ExplodeMotion,
    ) -> Result<Name, AssemblyError> {
        if !motion.is_valid() || moved.is_empty() {
            return Err(AssemblyError::ExplodeMotion);
        }
        self.change_root(|assembly| {
            let drawn = step.is_none().then(|| assembly.new_name(Token::ExplodeStep));
            let found = assembly
                .explodes_mut()
                .iter_mut()
                .find(|v| v.name == *view)
                .ok_or_else(|| AssemblyError::UnknownName { name: view.clone() })?;
            match (step, drawn) {
                (Some(step), _) => {
                    let existing = found
                        .steps
                        .iter_mut()
                        .find(|s| s.name == *step)
                        .ok_or_else(|| AssemblyError::UnknownName { name: step.clone() })?;
                    existing.moved = moved;
                    existing.motion = motion;
                    Ok((step.clone(), view.clone()))
                }
                (None, Some(name)) => {
                    found.steps.push(ExplodeStep {
                        name: name.clone(),
                        moved,
                        motion,
                    });
                    Ok((name, view.clone()))
                }
                (None, None) => unreachable!("a name is drawn for a new step"),
            }
        })
    }

    /// Deletes the pattern, mirror, exploded view or explode step `name` of the root assembly.
    ///
    /// # Errors
    /// [`AssemblyError::UnknownName`] if the root has no such object.
    pub fn delete_object(&mut self, name: &Name) -> Result<(), AssemblyError> {
        self.change_root(|assembly| {
            let before = (
                assembly.patterns().len(),
                assembly.mirrors().len(),
                assembly.explodes().len(),
                assembly.explodes().iter().map(|v| v.steps.len()).sum::<usize>(),
            );
            assembly.patterns_mut().retain(|p| p.name != *name);
            assembly.mirrors_mut().retain(|m| m.name != *name);
            assembly.explodes_mut().retain(|v| v.name != *name);
            for view in assembly.explodes_mut() {
                view.steps.retain(|s| s.name != *name);
            }
            let after = (
                assembly.patterns().len(),
                assembly.mirrors().len(),
                assembly.explodes().len(),
                assembly.explodes().iter().map(|v| v.steps.len()).sum::<usize>(),
            );
            if before == after {
                return Err(AssemblyError::UnknownName { name: name.clone() });
            }
            Ok(((), name.clone()))
        })
    }
}

/// Checks what a pattern of components cannot do and that the seed is not skipped.
fn check_pattern(pattern: &ComponentPattern) -> Result<(), AssemblyError> {
    if !pattern.is_supported() {
        return Err(AssemblyError::PatternUnsupported {
            pattern: pattern.name.clone(),
        });
    }
    if pattern.skipped.contains(&SEED) {
        return Err(AssemblyError::Pattern {
            pattern: pattern.name.clone(),
            error: pm_features::FeatureError::Parameter(pm_features::ParameterError::SkipSeed),
        });
    }
    Ok(())
}
