//! The name by which a part knows an object of another component of the assembly around it: the object `x` of the
//! component `c` is `c · Copy(x)`, and one deeper in the structure is named level by level, the component it lies in
//! innermost: x of c₂ of the subassembly c₁ is `c₁ · Copy(c₂ · Copy(x))`.
//!
//! The name x means something in the part of that component alone: the features in it are those of the other part,
//! which may be numbered as those of the part that knows the object. So the name of an object of a component is closed:
//! whoever asks a name for its features or for ambiguous keys ([`Name::features`], [`Name::is_ambiguous`]) or renames
//! one in it ([`Name::renamed`]) does not look into it. Two occurrences of one part have different components, so the
//! names of their objects differ.
//!
//! A name of this form cannot be mistaken for one of a part or of an assembly: what makes a copy there is a feature or
//! a pattern or mirror of components, never a component.

use crate::name::{Name, NameBody};
use crate::token::Token;

impl Name {
    /// The name by which a part knows the object this name names in the part at the end of `path`: the names of the
    /// components from the root of the assembly down.
    ///
    /// # Preconditions
    /// Every name of `path` is that of a component, of an instance of a component pattern or of a mirrored component.
    ///
    /// # Cost
    /// One node per component of the path.
    ///
    /// # Examples
    /// ```
    /// use pm_naming::{Name, Token};
    ///
    /// let face = Name::created(Name::numbered(None, Token::Extrude, 1), Token::End, vec![]);
    /// let path = [Name::numbered(None, Token::Component, 2), Name::numbered(None, Token::Component, 5)];
    /// let known = face.of_component(&path);
    /// assert_eq!(known.component_object(), Some((path.to_vec(), face.clone())));
    /// assert_eq!(face.component_object(), None);
    /// ```
    pub fn of_component(&self, path: &[Name]) -> Name {
        path.iter().rev().fold(self.clone(), |object, component| {
            assert!(
                component.is_component(),
                "{} is no component of an assembly",
                component.to_text()
            );
            Name::created(component.clone(), Token::Copy, vec![object])
        })
    }

    /// The components from the root of the assembly down and the name in the part at their end, where this is the name
    /// of an object of another component; none for every other name. The inverse of [`Name::of_component`].
    ///
    /// # Cost
    /// O(components of the path).
    pub fn component_object(&self) -> Option<(Vec<Name>, Name)> {
        let mut path = Vec::new();
        let mut object = self;
        while let Some((component, inner)) = object.in_component() {
            path.push(component.clone());
            object = inner;
        }
        (!path.is_empty()).then(|| (path, object.clone()))
    }

    /// The components from the root of the assembly down to the one of whose objects this name is made, e.g. the name
    /// of what a sketch took from an edge of another component; none for a name that is made of no such object. Of
    /// several components one of them.
    ///
    /// # Cost
    /// O(nodes of the name).
    ///
    /// # Examples
    /// ```
    /// use pm_naming::{Name, Token};
    ///
    /// let edge = Name::numbered(None, Token::Import, 4);
    /// let path = [Name::numbered(None, Token::Component, 2)];
    /// let convert = Name::numbered(Some(Name::numbered(None, Token::Sketch, 1)), Token::Convert, 1);
    /// let line = Name::created(convert.clone(), Token::Projected, vec![edge.of_component(&path)]);
    /// assert_eq!(line.component_within(), Some(path.to_vec()));
    /// assert_eq!(line.seen_from_component(&path), Name::created(convert, Token::Projected, vec![edge.clone()]));
    /// assert_eq!(edge.component_within(), None);
    /// ```
    pub fn component_within(&self) -> Option<Vec<Name>> {
        let mut found = None;
        self.walk_objects(|object| {
            if found.is_none() {
                found = object.component_object().map(|(path, _)| path);
            }
        });
        found
    }

    /// This name with every object of the component at the end of `path` in it named as the part there names it: what
    /// relates to a name of that part. Objects of other components stay as they are.
    ///
    /// # Cost
    /// O(nodes of the name), one node per rebuilt node.
    pub fn seen_from_component(&self, path: &[Name]) -> Name {
        self.substituted(&mut |name| {
            let (of, object) = name.component_object()?;
            (of == path).then_some(object)
        })
    }

    /// Whether this is the name of an object of another component ([`Name::component_object`]).
    ///
    /// # Cost
    /// O(1).
    pub fn is_component_object(&self) -> bool {
        self.in_component().is_some()
    }

    /// The outermost component of the name of an object of a component, and what the object is named in it.
    fn in_component(&self) -> Option<(&Name, &Name)> {
        match self.body() {
            NameBody::Created {
                creator,
                role: Token::Copy,
                sources,
            } if creator.is_component() => sources.first().map(|object| (creator, object)),
            _ => None,
        }
    }

    /// Whether this is the name of a component of an assembly, an instance of a component pattern or a mirrored
    /// component.
    fn is_component(&self) -> bool {
        match self.body() {
            NameBody::Numbered { kind, .. } => *kind == Token::Component,
            NameBody::Created {
                creator,
                role: Token::Copy,
                ..
            } => matches!(
                creator.body(),
                NameBody::Numbered {
                    kind: Token::ComponentLinearPattern | Token::ComponentCircularPattern | Token::ComponentMirror,
                    ..
                }
            ),
            _ => false,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::link::{Evidence, Key, Link, LinkKind};
    use crate::{FIRST_NUMBER, NO_RANK};

    fn numbered(kind: Token, number: u32) -> Name {
        Name::numbered(None, kind, number)
    }

    /// The end face of Extrude 1 on the region of Sketch 1.
    fn face() -> Name {
        let region = Name::created(numbered(Token::Sketch, 1), Token::Region, vec![]);
        Name::created(numbered(Token::Extrude, 1), Token::End, vec![region])
    }

    #[test]
    fn the_object_of_every_kind_of_component_is_found_again_by_its_path() {
        let component = numbered(Token::Component, 2);
        let pattern = numbered(Token::ComponentLinearPattern, 1);
        let instance = Name::instance_of(&pattern, (2, 1));
        let repeated = Name::created(pattern, Token::Copy, vec![component.clone(), instance]);
        let mirrored = Name::created(
            numbered(Token::ComponentMirror, 1),
            Token::Copy,
            vec![component.clone()],
        );
        for path in [
            vec![component.clone()],
            vec![repeated.clone()],
            vec![mirrored.clone(), component.clone()],
            vec![component, repeated, mirrored],
        ] {
            let known = face().of_component(&path);
            assert!(known.is_component_object());
            assert_eq!(known.component_object(), Some((path, face())));
        }
        assert_eq!(face().of_component(&[]), face());
    }

    #[test]
    fn the_name_of_a_component_and_of_a_copy_in_a_part_are_no_objects_of_a_component() {
        let component = numbered(Token::Component, 2);
        let mirrored = Name::created(
            numbered(Token::ComponentMirror, 1),
            Token::Copy,
            vec![component.clone()],
        );
        let copied = Name::created(numbered(Token::Mirror, 1), Token::Copy, vec![face()]);
        for name in [component, mirrored, copied, face()] {
            assert_eq!(name.component_object(), None, "{}", name.to_text());
            assert!(!name.is_component_object());
        }
    }

    #[test]
    #[should_panic(expected = "is no component of an assembly")]
    fn a_feature_is_no_component_of_a_path() {
        let _ = face().of_component(&[numbered(Token::Extrude, 1)]);
    }

    #[test]
    fn the_features_and_keys_of_the_other_part_are_not_those_of_the_name() {
        let key = Key {
            evidence: Evidence::Stored(vec![FIRST_NUMBER]),
            rank: NO_RANK,
            ambiguous: true,
        };
        let piece = Name::linked(
            face(),
            Link::new(LinkKind::Piece, numbered(Token::Extrude, 2), key, None),
        );
        let component = numbered(Token::Component, 2);
        let known = piece.of_component(std::slice::from_ref(&component));
        let sketch = numbered(Token::Sketch, 7);
        let convert = Name::numbered(Some(sketch.clone()), Token::Convert, 1);
        let line = Name::created(convert, Token::Projected, vec![known.clone()]);
        assert_eq!(line.features(), vec![sketch.clone()]);
        assert_eq!(line.smallest_sketch(), Some(sketch));
        assert!(piece.is_ambiguous() && !line.is_ambiguous());
        // Sketch 1 of the part that knows the object is another one than that of the other part.
        let renamed = line.renamed(&numbered(Token::Sketch, 1), &numbered(Token::Sketch, 9));
        assert!(renamed.same_node(&line));
    }
}
