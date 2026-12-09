//! Occurrences: paths of components from an assembly down to one component, the members of one assembly (its
//! components with the derived ones), and references through occurrences.

use pm_features::{Look, Resolution, State};
use pm_naming::{Name, Reference};

use crate::definition::DefinitionId;
use crate::error::AssemblyError;
use crate::pose::Pose;

/// The names of components from an assembly down to one component, outermost first.
///
/// Invariant: at least one name. Established by [`OccurrencePath::new`].
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct OccurrencePath(Vec<Name>);

impl OccurrencePath {
    /// The path of these names, outermost first.
    ///
    /// # Preconditions
    /// `names` is not empty.
    pub fn new(names: Vec<Name>) -> OccurrencePath {
        assert!(!names.is_empty(), "an occurrence path names at least one component");
        OccurrencePath(names)
    }

    /// The path of one component of the assembly.
    pub fn top(name: Name) -> OccurrencePath {
        OccurrencePath(vec![name])
    }

    /// The names, outermost first.
    pub fn names(&self) -> &[Name] {
        &self.0
    }

    /// The outermost name: a component of the assembly the path starts in.
    pub fn first(&self) -> &Name {
        &self.0[0]
    }

    /// The innermost name: the component the path ends at.
    pub fn last(&self) -> &Name {
        self.0.last().expect("a path names at least one component")
    }

    /// The path of the component `name` of the definition this path ends at.
    pub fn child(&self, name: Name) -> OccurrencePath {
        let mut names = self.0.clone();
        names.push(name);
        OccurrencePath(names)
    }

    /// The path of the first `len` names.
    ///
    /// # Preconditions
    /// 1 ≤ `len` ≤ the number of names.
    pub fn prefix(&self, len: usize) -> OccurrencePath {
        assert!(
            (1..=self.0.len()).contains(&len),
            "a prefix of a path names 1 to {} components, not {len}",
            self.0.len()
        );
        OccurrencePath(self.0[..len].to_vec())
    }

    /// True if this path is `other` or lies under it.
    pub fn starts_with(&self, other: &OccurrencePath) -> bool {
        self.0.starts_with(&other.0)
    }
}

/// A reference to an object of an occurrence: the path, and the object in the definition at its end.
#[derive(Clone, Debug, PartialEq)]
pub struct OccurrenceReference {
    /// The occurrence, from the assembly the reference belongs to.
    pub path: OccurrencePath,
    /// The object in the final state of the definition at the end of the path; none for the occurrence as a whole.
    pub reference: Option<Reference>,
}

/// Where a member of an assembly comes from.
#[derive(Clone, Debug, PartialEq)]
pub enum Origin {
    /// A component of the assembly, placed by its stored pose.
    Component {
        /// Its instance number.
        instance: u32,
    },
    /// An instance of a component pattern.
    PatternInstance {
        /// The pattern.
        pattern: Name,
        /// The seed it copies.
        seed: Name,
        /// Its index.
        index: (u32, u32),
    },
    /// A mirrored component.
    Mirrored {
        /// The mirror.
        mirror: Name,
        /// The seed it mirrors.
        seed: Name,
    },
}

/// A component of one assembly with its pose there: stored or derived.
#[derive(Clone, Debug, PartialEq)]
pub struct Member {
    /// Its name in the assembly: a component's own, or a copy's name under its pattern or mirror.
    pub name: Name,
    /// What it places.
    pub definition: DefinitionId,
    /// Its pose in the assembly.
    pub pose: Pose,
    /// Fixed: for a component its flag; a derived member follows its seed.
    pub fixed: bool,
    /// Suppressed; a derived member follows its seed.
    pub suppressed: bool,
    /// Hidden; a derived member follows its seed.
    pub hidden: bool,
    /// The look that overrides its definition's; a derived member takes its seed's.
    pub appearance: Option<Look>,
    /// Where it comes from.
    pub origin: Origin,
}

/// An occurrence of the root assembly with its pose there.
#[derive(Clone, Debug, PartialEq)]
pub struct Occurrence {
    /// The path from the root.
    pub path: OccurrencePath,
    /// The member at the end of the path in its assembly.
    pub member: Member,
    /// The pose in the root: the composition of the poses along the path, outermost last.
    pub pose: Pose,
    /// Suppressed itself or under a suppressed component.
    pub suppressed: bool,
    /// Hidden itself or under a hidden component.
    pub hidden: bool,
    /// The outermost look on the path that overrides the looks of what lies under it.
    pub appearance: Option<Look>,
}

/// Every occurrence of the root, and why derived members are missing.
#[derive(Clone, Debug, Default)]
pub struct Occurrences {
    /// The occurrences depth first, each before those under it, in the order of the members of each assembly.
    pub list: Vec<Occurrence>,
    /// Per pattern or mirror that cannot place its members, why; per definition once, whatever its occurrences.
    pub problems: Vec<AssemblyError>,
}

/// What a reference through an occurrence resolves to.
#[derive(Clone, Debug)]
pub struct Resolved<'a> {
    /// The definition at the end of the path.
    pub definition: DefinitionId,
    /// Its pose in the assembly the path starts in.
    pub pose: Pose,
    /// Its final state, none for an assembly.
    pub state: Option<&'a State>,
    /// The resolution of the reference in the state, in the coordinates of the definition; none for the occurrence
    /// as a whole.
    pub resolution: Option<Resolution>,
}

#[cfg(test)]
mod tests {
    use pm_naming::Token;

    use super::*;

    fn name(n: u32) -> Name {
        Name::numbered(None, Token::Component, n)
    }

    #[test]
    fn a_path_runs_from_the_outermost_name_to_the_innermost() {
        let path = OccurrencePath::top(name(1)).child(name(2)).child(name(3));
        assert_eq!(path.names(), &[name(1), name(2), name(3)]);
        assert_eq!((path.first(), path.last()), (&name(1), &name(3)));
        assert_eq!(path.prefix(2), OccurrencePath::new(vec![name(1), name(2)]));
        assert!(path.starts_with(&path.prefix(1)) && path.starts_with(&path));
        assert!(!path.prefix(1).starts_with(&path));
    }

    #[test]
    #[should_panic(expected = "at least one component")]
    fn an_empty_path_names_nothing() {
        let _ = OccurrencePath::new(Vec::new());
    }

    #[test]
    #[should_panic(expected = "names 1 to 1 components")]
    fn a_prefix_is_not_longer_than_its_path() {
        let _ = OccurrencePath::top(name(1)).prefix(2);
    }
}
