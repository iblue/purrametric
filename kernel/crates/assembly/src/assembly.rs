//! An assembly: its components with their stored poses, the component patterns and mirrors that derive further
//! components from them, its exploded views and the links of the values its parts took in context.

use std::cmp::Ordering;

use pm_features::{AxisChoice, BasePlane, Look, PatternLayout};
use pm_naming::{Name, NameBody, NameCounters, Token};
use pm_numerics::{ANGULAR_RESOLUTION, Comparison, Vec3, compare_exact, compare_with_tolerance};

use crate::definition::DefinitionId;
use crate::error::Malformed;
use crate::mate::Mate;
use crate::occurrence::{OccurrencePath, OccurrenceReference};
use crate::pose::Pose;

/// One use of a definition in an assembly, placed by its stored pose.
///
/// Invariant (of its assembly and document): the name is unique in the assembly and drawn from its counters; the
/// definition is one of the document; the instance number is below the assembly's counter for the definition.
#[derive(Clone, Debug, PartialEq)]
pub struct Component {
    /// `Component n`, never given twice in the assembly.
    pub name: Name,
    /// What the component places.
    pub definition: DefinitionId,
    /// The `k` of `Label<k>`: per definition and assembly, never given twice.
    pub instance: u32,
    /// Where it lies: the start of every solve.
    pub pose: Pose,
    /// Fixed: its pose is known to a solve, not an unknown.
    pub fixed: bool,
    /// Suppressed: absent, with everything under it.
    pub suppressed: bool,
    /// Hidden: present, not shown.
    pub hidden: bool,
    /// A look that overrides the looks of its definition.
    pub appearance: Option<Look>,
}

/// A pattern of components: copies of its seeds placed by the instance motions of its layout.
///
/// Invariant (of its assembly): the seeds are components of the assembly, at least one; `carriers` has one entry
/// per direction or axis of the layout ([`ComponentPattern::directions`]), a path exactly where the direction or axis
/// is an object (its reference lies in the definition at the end of the path), whose first name is a component of the
/// assembly; the layout has no direction up to a reference, none that is a dimension and none with a varied sketch.
#[derive(Clone, Debug, PartialEq)]
pub struct ComponentPattern {
    /// `Component Linear Pattern n` or `Component Circular Pattern n`, by its layout.
    pub name: Name,
    /// The components it copies.
    pub seeds: Vec<Name>,
    /// The directions or the axis, the counts and the spacings.
    pub layout: PatternLayout,
    /// Per direction or axis, the occurrence its object lies in; none for a base axis.
    pub carriers: Vec<Option<OccurrencePath>>,
    /// The instances left out, by their indices; never the seed.
    pub skipped: Vec<(u32, u32)>,
}

impl ComponentPattern {
    /// The choices of the directions of a linear layout, or of the axis of a circular one, in their order.
    pub fn directions(&self) -> Vec<&AxisChoice> {
        match &self.layout {
            PatternLayout::Linear { first, second, .. } => std::iter::once(&first.direction)
                .chain(second.as_ref().map(|s| &s.direction))
                .collect(),
            PatternLayout::Circular { axis, .. } => vec![axis],
        }
    }

    /// True if the layout uses only what a pattern of components can do: no direction up to a reference, none that
    /// is a dimension of a sketch, none with a varied sketch.
    pub fn is_supported(&self) -> bool {
        let plain = match &self.layout {
            PatternLayout::Linear { first, second, .. } => std::iter::once(first)
                .chain(second)
                .all(|d| d.up_to.is_none() && !d.vary_sketch),
            PatternLayout::Circular { .. } => true,
        };
        plain && self.directions().iter().all(|d| d.dimension().is_none())
    }
}

/// The plane a component mirror reflects across.
#[derive(Clone, Debug, PartialEq)]
pub enum MirrorPlane {
    /// A base plane of the assembly.
    Base(BasePlane),
    /// A planar face or a construction plane of an occurrence; the reference is set.
    On(OccurrenceReference),
}

/// A mirror of components: per seed a component of the seed definition's mirror image, at the pose that reflects
/// the seed across the plane.
///
/// Invariant (of its assembly): the seeds are components of the assembly, at least one; a plane on an occurrence has
/// a reference, and its path's first name is a component of the assembly.
#[derive(Clone, Debug, PartialEq)]
pub struct ComponentMirror {
    /// `Component Mirror n`.
    pub name: Name,
    /// The components it mirrors.
    pub seeds: Vec<Name>,
    /// The plane.
    pub plane: MirrorPlane,
}

/// What an explode step moves: an occurrence with everything under it, or one body of an occurrence.
#[derive(Clone, Debug, PartialEq)]
pub struct Moved {
    /// The occurrence, from the assembly the view belongs to.
    pub path: OccurrencePath,
    /// The body of the occurrence's definition, by its name; none for the whole occurrence.
    pub body: Option<Name>,
}

/// How an explode step moves what it names.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ExplodeMotion {
    /// A translation along a unit direction, in mm; 0 moves nothing.
    Translate {
        /// The unit direction, in the coordinates of the assembly.
        direction: Vec3,
        /// The distance, in mm.
        distance: f64,
    },
    /// A turn about a line, in rad, right-handed about its direction.
    Rotate {
        /// A point of the line.
        origin: Vec3,
        /// The unit direction of the line.
        axis: Vec3,
        /// The angle.
        angle: f64,
    },
    /// Every moved occurrence away from the centre of the box of all of them by `factor` times the distance of its
    /// own box's centre from it, the boxes in the shown poses before the step.
    Spread {
        /// The factor, above 0.
        factor: f64,
    },
}

impl ExplodeMotion {
    /// True if every number is finite and in its range: a direction or an axis a unit vector within
    /// [`ANGULAR_RESOLUTION`], a factor above 0.
    pub fn is_valid(&self) -> bool {
        let unit = |v: Vec3| {
            v.is_finite() && compare_with_tolerance(v.length(), 1.0, ANGULAR_RESOLUTION) == Comparison::Within
        };
        match *self {
            ExplodeMotion::Translate { direction, distance } => unit(direction) && distance.is_finite(),
            ExplodeMotion::Rotate { origin, axis, angle } => origin.is_finite() && unit(axis) && angle.is_finite(),
            ExplodeMotion::Spread { factor } => {
                factor.is_finite()
                    && compare_exact(factor, 0.0, "a factor as the user gave it, checked against its range")
                        == Ordering::Greater
            }
        }
    }
}

/// One step of an exploded view.
#[derive(Clone, Debug, PartialEq)]
pub struct ExplodeStep {
    /// `Explode Step n`.
    pub name: Name,
    /// What it moves.
    pub moved: Vec<Moved>,
    /// How.
    pub motion: ExplodeMotion,
}

/// An exploded view: steps that change what is shown, never a pose.
#[derive(Clone, Debug, PartialEq)]
pub struct ExplodedView {
    /// `Exploded View n`.
    pub name: Name,
    /// The steps, applied in their order.
    pub steps: Vec<ExplodeStep>,
}

/// Where a value a part took in context came from: what of the part holds it, the object of another occurrence it was
/// taken from, and the occurrence of the part it was taken for. A derivation of a sketch from several objects has a
/// link per object, in their order, all taken for one occurrence.
#[derive(Clone, Debug, PartialEq)]
pub struct InContextLink {
    /// The part definition.
    pub definition: DefinitionId,
    /// What holds the value: a fixed construction plane, a feature of the part, or a held derivation of a sketch of the
    /// part, whose geometry it is.
    pub feature: Name,
    /// The object the value was taken from.
    pub source: OccurrenceReference,
    /// The occurrence of the part whose frame the value is in.
    pub edited_from: OccurrencePath,
}

/// An assembly: components, the patterns and mirrors of them, the mates between them, exploded views and in-context
/// links.
///
/// Invariant: every name is unique among the objects of its kind, of the kind its token says, without an owner, and
/// below the counter of its kind; a component's instance number is below the counter of its definition; the
/// seeds and carriers of patterns and mirrors are components of it ([`ComponentPattern`], [`ComponentMirror`]); every
/// mate meets its own invariant ([`Mate::check`]). Established by [`Assembly::new`] and [`Assembly::restore`], kept by
/// the edits of [`crate::AssemblyDocument`].
///
/// # Cost
/// About 160 bytes per component, the layout per pattern, a name per seed, two references per mate; the counters 4
/// bytes per token.
#[derive(Clone, Debug, PartialEq)]
pub struct Assembly {
    components: Vec<Component>,
    patterns: Vec<ComponentPattern>,
    mirrors: Vec<ComponentMirror>,
    mates: Vec<Mate>,
    explodes: Vec<ExplodedView>,
    links: Vec<InContextLink>,
    counters: NameCounters,
    instances: Vec<(DefinitionId, u32)>,
}

impl Default for Assembly {
    fn default() -> Assembly {
        Assembly::new()
    }
}

/// The objects of an assembly and the counters their names were drawn from, as a file stores them; unchecked until
/// [`Assembly::restore`] takes them.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct AssemblyObjects {
    /// The components in their order.
    pub components: Vec<Component>,
    /// The component patterns in their order.
    pub patterns: Vec<ComponentPattern>,
    /// The component mirrors in their order.
    pub mirrors: Vec<ComponentMirror>,
    /// The mates in their order.
    pub mates: Vec<Mate>,
    /// The exploded views in their order.
    pub explodes: Vec<ExplodedView>,
    /// The links of the values its parts took in context.
    pub links: Vec<InContextLink>,
    /// The counters the names were drawn from.
    pub counters: NameCounters,
    /// Per definition the next instance number, in any order.
    pub instances: Vec<(DefinitionId, u32)>,
}

impl Assembly {
    /// An empty assembly.
    pub fn new() -> Assembly {
        Assembly {
            components: Vec::new(),
            patterns: Vec::new(),
            mirrors: Vec::new(),
            mates: Vec::new(),
            explodes: Vec::new(),
            links: Vec::new(),
            counters: NameCounters::new(),
            instances: Vec::new(),
        }
    }

    /// The assembly of the objects a file stores, checked against the invariant.
    ///
    /// # Errors
    /// [`Malformed::Names`], [`Malformed::Counters`], [`Malformed::Seeds`], [`Malformed::Carriers`],
    /// [`Malformed::Mates`] for the part of the invariant the data break.
    ///
    /// # Cost
    /// O(n log n) in the number of objects.
    pub fn restore(objects: AssemblyObjects) -> Result<Assembly, Malformed> {
        let AssemblyObjects {
            components,
            patterns,
            mirrors,
            mates,
            explodes,
            links,
            counters,
            mut instances,
        } = objects;
        instances.sort_unstable();
        if instances.windows(2).any(|w| w[0].0 == w[1].0) {
            return Err(Malformed::Counters);
        }
        let assembly = Assembly {
            components,
            patterns,
            mirrors,
            mates,
            explodes,
            links,
            counters,
            instances,
        };
        assembly.check_invariant()?;
        Ok(assembly)
    }

    /// Checks the invariant.
    ///
    /// # Errors
    /// As [`Assembly::restore`].
    pub(crate) fn check_invariant(&self) -> Result<(), Malformed> {
        let mut names: Vec<&Name> = Vec::new();
        let name = |name: &'_ Name, kinds: &[Token]| -> Result<(), Malformed> {
            let NameBody::Numbered { owner, kind, number } = name.body() else {
                return Err(Malformed::Names);
            };
            if owner.is_some() || !kinds.contains(kind) {
                return Err(Malformed::Names);
            }
            if *number >= self.counters.peek(*kind) {
                return Err(Malformed::Counters);
            }
            Ok(())
        };
        for component in &self.components {
            name(&component.name, &[Token::Component])?;
            if component.instance >= self.next_instance(component.definition) {
                return Err(Malformed::Counters);
            }
            names.push(&component.name);
        }
        for pattern in &self.patterns {
            name(&pattern.name, &[component_pattern_kind(&pattern.layout)])?;
            names.push(&pattern.name);
            self.check_seeds(&pattern.seeds)?;
            let directions = pattern.directions();
            if directions.len() != pattern.carriers.len() {
                return Err(Malformed::Carriers);
            }
            for (choice, carrier) in directions.iter().zip(&pattern.carriers) {
                match (choice.reference().is_some(), carrier) {
                    (true, Some(path)) => self.check_seeds(std::slice::from_ref(path.first()))?,
                    (false, None) => {}
                    (true, None) | (false, Some(_)) => return Err(Malformed::Carriers),
                }
            }
        }
        for mirror in &self.mirrors {
            name(&mirror.name, &[Token::ComponentMirror])?;
            names.push(&mirror.name);
            self.check_seeds(&mirror.seeds)?;
            if let MirrorPlane::On(on) = &mirror.plane {
                if on.reference.is_none() {
                    return Err(Malformed::Carriers);
                }
                self.check_seeds(std::slice::from_ref(on.path.first()))?;
            }
        }
        for mate in &self.mates {
            name(&mate.name, &[Token::Mate])?;
            names.push(&mate.name);
            mate.check().map_err(|_| Malformed::Mates)?;
        }
        for view in &self.explodes {
            name(&view.name, &[Token::ExplodedView])?;
            names.push(&view.name);
            for step in &view.steps {
                name(&step.name, &[Token::ExplodeStep])?;
                names.push(&step.name);
            }
        }
        names.sort_unstable();
        if names.windows(2).any(|w| w[0] == w[1]) {
            return Err(Malformed::Names);
        }
        Ok(())
    }

    /// Checks that `seeds` are components of the assembly, at least one.
    fn check_seeds(&self, seeds: &[Name]) -> Result<(), Malformed> {
        if seeds.is_empty() || seeds.iter().any(|s| self.component(s).is_none()) {
            return Err(Malformed::Seeds);
        }
        Ok(())
    }

    /// The components in the order of insertion.
    pub fn components(&self) -> &[Component] {
        &self.components
    }

    /// The component named `name`.
    ///
    /// # Cost
    /// O(components).
    pub fn component(&self, name: &Name) -> Option<&Component> {
        self.components.iter().find(|c| c.name == *name)
    }

    /// The component patterns.
    pub fn patterns(&self) -> &[ComponentPattern] {
        &self.patterns
    }

    /// The component mirrors.
    pub fn mirrors(&self) -> &[ComponentMirror] {
        &self.mirrors
    }

    /// The mates, in their order.
    pub fn mates(&self) -> &[Mate] {
        &self.mates
    }

    /// The mate named `name`.
    ///
    /// # Cost
    /// O(mates).
    pub fn mate(&self, name: &Name) -> Option<&Mate> {
        self.mates.iter().find(|m| m.name == *name)
    }

    /// The exploded views.
    pub fn explodes(&self) -> &[ExplodedView] {
        &self.explodes
    }

    /// The links of in-context values whose paths start in this assembly.
    pub fn links(&self) -> &[InContextLink] {
        &self.links
    }

    /// The counters the names were drawn from.
    pub fn counters(&self) -> &NameCounters {
        &self.counters
    }

    /// Per definition the next instance number, sorted by definition.
    pub fn instances(&self) -> &[(DefinitionId, u32)] {
        &self.instances
    }

    /// The instance number the next component of `definition` gets.
    pub fn next_instance(&self, definition: DefinitionId) -> u32 {
        self.instances
            .binary_search_by_key(&definition, |(d, _)| *d)
            .map_or(pm_naming::FIRST_NUMBER, |at| self.instances[at].1)
    }

    /// Draws the instance number of a new component of `definition`.
    pub(crate) fn draw_instance(&mut self, definition: DefinitionId) -> u32 {
        let number = self.next_instance(definition);
        self.raise_instance(definition, number + 1);
        number
    }

    /// Raises the next instance number of `definition` to `next` if it is lower.
    pub(crate) fn raise_instance(&mut self, definition: DefinitionId, next: u32) {
        match self.instances.binary_search_by_key(&definition, |(d, _)| *d) {
            Ok(at) => self.instances[at].1 = self.instances[at].1.max(next),
            Err(at) => self.instances.insert(at, (definition, next)),
        }
    }

    /// Draws the name of a new object of the kind `kind`.
    pub(crate) fn new_name(&mut self, kind: Token) -> Name {
        let name = self.next_name(kind);
        self.counters.next(kind);
        name
    }

    /// The name [`Assembly::new_name`] draws next for an object of `kind`, without drawing it.
    pub(crate) fn next_name(&self, kind: Token) -> Name {
        Name::numbered(None, kind, self.counters.peek(kind))
    }

    /// This assembly with every definition `d` it names replaced by `map(d)`: what it is in another document.
    pub(crate) fn remapped(&self, map: impl Fn(DefinitionId) -> DefinitionId) -> Assembly {
        let mut assembly = self.clone();
        for component in &mut assembly.components {
            component.definition = map(component.definition);
        }
        for link in &mut assembly.links {
            link.definition = map(link.definition);
        }
        let mut instances: Vec<(DefinitionId, u32)> = assembly.instances.iter().map(|&(d, n)| (map(d), n)).collect();
        instances.sort_unstable();
        // Two definitions mapped to one keep the higher counter, so no number is given twice.
        instances.dedup_by(|later, kept| {
            let same = later.0 == kept.0;
            if same {
                kept.1 = kept.1.max(later.1);
            }
            same
        });
        assembly.instances = instances;
        assembly
    }

    /// The components, to change.
    pub(crate) fn components_mut(&mut self) -> &mut Vec<Component> {
        &mut self.components
    }

    /// The component patterns, to change.
    pub(crate) fn patterns_mut(&mut self) -> &mut Vec<ComponentPattern> {
        &mut self.patterns
    }

    /// The component mirrors, to change.
    pub(crate) fn mirrors_mut(&mut self) -> &mut Vec<ComponentMirror> {
        &mut self.mirrors
    }

    /// The mates, to change.
    pub(crate) fn mates_mut(&mut self) -> &mut Vec<Mate> {
        &mut self.mates
    }

    /// The exploded views, to change.
    pub(crate) fn explodes_mut(&mut self) -> &mut Vec<ExplodedView> {
        &mut self.explodes
    }

    /// The links, to change.
    pub(crate) fn links_mut(&mut self) -> &mut Vec<InContextLink> {
        &mut self.links
    }
}

/// The token of a component pattern of the layout `layout`.
pub(crate) fn component_pattern_kind(layout: &PatternLayout) -> Token {
    match layout {
        PatternLayout::Linear { .. } => Token::ComponentLinearPattern,
        PatternLayout::Circular { .. } => Token::ComponentCircularPattern,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn component(number: u32, instance: u32) -> Component {
        Component {
            name: Name::numbered(None, Token::Component, number),
            definition: DefinitionId(1),
            instance,
            pose: Pose::IDENTITY,
            fixed: false,
            suppressed: false,
            hidden: false,
            appearance: None,
        }
    }

    fn counters(components: u32) -> NameCounters {
        let mut counters = NameCounters::new();
        counters.raise(Token::Component, components + 1);
        counters
    }

    fn restored(components: Vec<Component>, counted: u32, instances: u32) -> Result<Assembly, Malformed> {
        Assembly::restore(AssemblyObjects {
            components,
            counters: counters(counted),
            instances: vec![(DefinitionId(1), instances)],
            ..AssemblyObjects::default()
        })
    }

    #[test]
    fn instance_numbers_count_per_definition_and_are_not_given_twice() {
        let mut assembly = Assembly::new();
        assert_eq!(assembly.draw_instance(DefinitionId(4)), 1);
        assert_eq!(assembly.draw_instance(DefinitionId(4)), 2);
        assert_eq!(assembly.draw_instance(DefinitionId(2)), 1);
        assembly.raise_instance(DefinitionId(4), 1);
        assert_eq!(assembly.next_instance(DefinitionId(4)), 3, "raising never lowers");
        assert_eq!(assembly.instances(), &[(DefinitionId(2), 2), (DefinitionId(4), 3)]);
    }

    #[test]
    fn a_restored_assembly_meets_its_invariant() {
        assert!(restored(vec![component(1, 1), component(2, 2)], 2, 3).is_ok());
        assert_eq!(
            restored(vec![component(1, 1), component(1, 2)], 2, 3),
            Err(Malformed::Names)
        );
        assert_eq!(restored(vec![component(3, 1)], 2, 3), Err(Malformed::Counters));
        assert_eq!(restored(vec![component(1, 3)], 2, 3), Err(Malformed::Counters));
        let mut owned = component(1, 1);
        owned.name = Name::numbered(Some(component(2, 1).name), Token::Component, 1);
        assert_eq!(restored(vec![owned], 2, 3), Err(Malformed::Names));
        let mirror = ComponentMirror {
            name: Name::numbered(None, Token::ComponentMirror, 1),
            seeds: vec![component(5, 1).name],
            plane: MirrorPlane::Base(BasePlane::Right),
        };
        let mut counted = counters(1);
        counted.raise(Token::ComponentMirror, 2);
        let restored = Assembly::restore(AssemblyObjects {
            components: vec![component(1, 1)],
            mirrors: vec![mirror],
            counters: counted,
            instances: vec![(DefinitionId(1), 2)],
            ..AssemblyObjects::default()
        });
        assert_eq!(restored, Err(Malformed::Seeds));
    }

    #[test]
    fn an_explode_motion_checks_its_numbers() {
        let translate = |direction, distance| ExplodeMotion::Translate { direction, distance };
        assert!(translate(Vec3::X, 0.0).is_valid());
        assert!(!translate(Vec3::X * 2.0, 1.0).is_valid());
        assert!(!translate(Vec3::X, f64::INFINITY).is_valid());
        let rotate = ExplodeMotion::Rotate {
            origin: Vec3::ZERO,
            axis: Vec3::Z,
            angle: 1.0,
        };
        assert!(rotate.is_valid());
        assert!(ExplodeMotion::Spread { factor: 0.5 }.is_valid());
        assert!(!ExplodeMotion::Spread { factor: 0.0 }.is_valid());
    }
}
