//! A definition of an assembly document: what components place, a part, an assembly or the mirror image of another
//! definition, with its identity in the document, its label and where it came from.

use pm_features::Part;

use crate::assembly::Assembly;

/// The identity of a definition in its document: the same at every level of nesting. An id is never given twice in
/// one document.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct DefinitionId(pub u32);

/// Where a definition was taken from: a library entry, with the hash of the content it had when it was taken.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Source {
    /// The name of the entry in the library.
    pub library: String,
    /// The hash of the content of the entry when it was taken, as the library computed it.
    pub hash: u64,
}

/// What a definition holds.
#[derive(Clone)]
pub enum Content {
    /// A part: its features; its geometry is its final state. Boxed, so that an assembly or a mirror image does not
    /// take the size of a part.
    Part(Box<Part>),
    /// An assembly: its components and what derives further components from them. Boxed as a part is.
    Assembly(Box<Assembly>),
    /// The mirror image of the definition `of` across its Right plane (x ↦ −x): its bodies mirrored for a part, the
    /// mirror images of the definitions of its components at the mirrored poses for an assembly. `of` is never a
    /// mirror image itself: the mirror image of a mirror image is the original.
    Mirror {
        /// The original.
        of: DefinitionId,
    },
}

impl std::fmt::Debug for Content {
    /// A part by its features' names and its rollback marker, which is what tells two parts apart in a test.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Content::Part(part) => f
                .debug_struct("Part")
                .field(
                    "features",
                    &part.features().iter().map(|x| x.name().to_text()).collect::<Vec<_>>(),
                )
                .field("rollback", &part.rollback())
                .finish(),
            Content::Assembly(assembly) => f.debug_tuple("Assembly").field(assembly).finish(),
            Content::Mirror { of } => f.debug_struct("Mirror").field("of", of).finish(),
        }
    }
}

/// A definition: its content, its label, where it came from, and how often its content changed.
///
/// Invariant: none beyond those of its content; the document keeps those between definitions.
#[derive(Clone, Debug)]
pub struct Definition {
    /// The content.
    pub content: Content,
    /// The name the user gave it, shown as typed (user data, not a text of the application).
    pub label: String,
    /// The library entry it was taken from, none for one made in the document.
    pub source: Option<Source>,
    /// Counts every change of the content; a view sends the geometry of a definition again when it grows.
    pub revision: u64,
}

impl Definition {
    /// A definition of `content` labelled `label`, without a source, at revision 0.
    pub fn new(content: Content, label: String) -> Definition {
        Definition {
            content,
            label,
            source: None,
            revision: 0,
        }
    }

    /// The part, none for an assembly or a mirror image.
    pub fn part(&self) -> Option<&Part> {
        match &self.content {
            Content::Part(part) => Some(part),
            Content::Assembly(_) | Content::Mirror { .. } => None,
        }
    }

    /// The assembly, none for a part or a mirror image.
    pub fn assembly(&self) -> Option<&Assembly> {
        match &self.content {
            Content::Assembly(assembly) => Some(assembly),
            Content::Part(_) | Content::Mirror { .. } => None,
        }
    }

    /// The original of a mirror image, none for a part or an assembly.
    pub fn mirror_of(&self) -> Option<DefinitionId> {
        match self.content {
            Content::Mirror { of } => Some(of),
            Content::Part(_) | Content::Assembly(_) => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_definition_answers_for_its_kind_only() {
        let assembly = Definition::new(Content::Assembly(Box::default()), "A".into());
        assert!(assembly.assembly().is_some() && assembly.part().is_none() && assembly.mirror_of().is_none());
        let mirror = Definition::new(Content::Mirror { of: DefinitionId(3) }, "B".into());
        assert_eq!(mirror.mirror_of(), Some(DefinitionId(3)));
        assert!(mirror.assembly().is_none() && mirror.part().is_none());
        assert_eq!((mirror.revision, mirror.source), (0, None));
    }
}
