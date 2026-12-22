//! The references to the model a feature holds, listed once per type.
//!
//! A feature reads its references to resolve them and replaces them one by one when they are refreshed. Both follow
//! the same fixed order, and both come from one list of the fields that hold references: [`holds_references`] for a
//! part of the parameters (an end condition, a seed), [`feature_accessors`] for a feature, which gets the access to its
//! header along with it.

use std::sync::Arc;

use pm_naming::Reference;
use pm_sketch::Sketch;

/// A value that holds references to the model in a fixed order.
///
/// Invariant: [`HoldsReferences::visit`] and [`HoldsReferences::replace`] count the same references in the same order.
/// Established by [`holds_references`], which makes both from one list, and by the implementations of this module.
pub(crate) trait HoldsReferences {
    /// Calls `visit` with every reference, in the order.
    fn visit<'a, F: FnMut(&'a Reference)>(&'a self, visit: &mut F);

    /// Replaces reference number `index` in the order of [`HoldsReferences::visit`] by `reference`.
    ///
    /// # Errors
    /// Where the value holds `index` references or fewer: `index` less their number, and `reference` back, to go on with
    /// the value that comes next.
    fn replace(&mut self, index: usize, reference: Reference) -> Result<(), (usize, Reference)>;

    /// The references, in the order.
    ///
    /// # Cost
    /// One allocation of a pointer per reference.
    fn references(&self) -> Vec<&Reference> {
        let mut found = Vec::new();
        self.visit(&mut |reference| found.push(reference));
        found
    }
}

impl HoldsReferences for Reference {
    fn visit<'a, F: FnMut(&'a Reference)>(&'a self, visit: &mut F) {
        visit(self);
    }

    fn replace(&mut self, index: usize, reference: Reference) -> Result<(), (usize, Reference)> {
        match index.checked_sub(1) {
            None => {
                *self = reference;
                Ok(())
            }
            Some(rest) => Err((rest, reference)),
        }
    }
}

impl<T: HoldsReferences> HoldsReferences for [T] {
    fn visit<'a, F: FnMut(&'a Reference)>(&'a self, visit: &mut F) {
        for held in self {
            held.visit(visit);
        }
    }

    fn replace(&mut self, index: usize, reference: Reference) -> Result<(), (usize, Reference)> {
        let mut rest = (index, reference);
        for held in self {
            rest = match held.replace(rest.0, rest.1) {
                Ok(()) => return Ok(()),
                Err(rest) => rest,
            };
        }
        Err(rest)
    }
}

impl<T: HoldsReferences, const N: usize> HoldsReferences for [T; N] {
    fn visit<'a, F: FnMut(&'a Reference)>(&'a self, visit: &mut F) {
        self.as_slice().visit(visit);
    }

    fn replace(&mut self, index: usize, reference: Reference) -> Result<(), (usize, Reference)> {
        self.as_mut_slice().replace(index, reference)
    }
}

impl<T: HoldsReferences> HoldsReferences for Vec<T> {
    fn visit<'a, F: FnMut(&'a Reference)>(&'a self, visit: &mut F) {
        self.as_slice().visit(visit);
    }

    fn replace(&mut self, index: usize, reference: Reference) -> Result<(), (usize, Reference)> {
        self.as_mut_slice().replace(index, reference)
    }
}

impl<T: HoldsReferences> HoldsReferences for Option<T> {
    fn visit<'a, F: FnMut(&'a Reference)>(&'a self, visit: &mut F) {
        self.as_slice().visit(visit);
    }

    fn replace(&mut self, index: usize, reference: Reference) -> Result<(), (usize, Reference)> {
        self.as_mut_slice().replace(index, reference)
    }
}

/// The sources of the derivations of the sketch ([`Sketch::sources`]). Replacing one copies a sketch that is shared.
impl HoldsReferences for Arc<Sketch> {
    fn visit<'a, F: FnMut(&'a Reference)>(&'a self, visit: &mut F) {
        self.sources().into_iter().for_each(visit);
    }

    fn replace(&mut self, index: usize, reference: Reference) -> Result<(), (usize, Reference)> {
        let count = self.sources().len();
        if index < count {
            Arc::make_mut(self).set_source(index, reference);
            Ok(())
        } else {
            Err((index - count, reference))
        }
    }
}

/// Implements [`HoldsReferences`] from one list, in the order of the references: for a struct the fields that hold
/// some, `holds_references!(LipFeature { rim, edges })`; for an enum per pattern what it binds,
/// `holds_references!(TrimTool: TrimTool::Bodies(bodies) => [bodies], TrimTool::Plane(plane) => [plane])`. The match is
/// exhaustive, so a variant that joins is reported by the compiler.
macro_rules! holds_references {
    ($type:ident { $($field:ident),* $(,)? }) => {
        $crate::held_references::holds_references!($type: Self { $($field,)* .. } => [$($field),*]);
    };
    ($type:ident: $($pattern:pat => [$($held:ident),* $(,)?]),+ $(,)?) => {
        impl $crate::held_references::HoldsReferences for $type {
            #[allow(unused_variables, reason = "a type may hold no reference")]
            fn visit<'a, F: FnMut(&'a pm_naming::Reference)>(&'a self, visit: &mut F) {
                match self {
                    $($pattern => { $($crate::held_references::HoldsReferences::visit($held, visit);)* })+
                }
            }

            fn replace(
                &mut self,
                index: usize,
                reference: pm_naming::Reference,
            ) -> Result<(), (usize, pm_naming::Reference)> {
                let rest = (index, reference);
                match self {
                    $($pattern => {
                        $(let rest = match $crate::held_references::HoldsReferences::replace($held, rest.0, rest.1) {
                            Ok(()) => return Ok(()),
                            Err(rest) => rest,
                        };)*
                        Err(rest)
                    })+
                }
            }
        }
    };
}

/// The access every feature gives to its header (the field `header`) and to its references. The doc comment before the
/// feature says in which order the references come; the fields that hold them follow in that order, as for
/// [`holds_references`], or none where the feature implements [`HoldsReferences`] itself.
macro_rules! feature_accessors {
    ($(#[$order:meta])* $feature:ident { $($held:ident),* $(,)? }) => {
        $crate::held_references::holds_references!($feature { $($held),* });
        $crate::held_references::feature_accessors!($(#[$order])* $feature);
    };
    ($(#[$order:meta])* $feature:ident) => {
        impl $feature {
            /// The name of the feature, whether it is suppressed or hidden, and the drivers of its numbers.
            pub fn header(&self) -> &$crate::FeatureHeader {
                &self.header
            }

            /// The writing access to the header.
            pub(crate) fn header_mut(&mut self) -> &mut $crate::FeatureHeader {
                &mut self.header
            }

            $(#[$order])*
            pub fn references(&self) -> Vec<&pm_naming::Reference> {
                $crate::held_references::HoldsReferences::references(self)
            }

            /// Replaces reference number `index` in the order of [`Self::references`], when it is refreshed.
            ///
            /// # Preconditions
            /// `index` is below the number of references.
            pub(crate) fn set_reference(&mut self, index: usize, reference: pm_naming::Reference) {
                if $crate::held_references::HoldsReferences::replace(self, index, reference).is_err() {
                    panic!("{} has no reference at {index}", self.header.name().to_text());
                }
            }
        }
    };
}

pub(crate) use {feature_accessors, holds_references};

#[cfg(test)]
mod tests {
    use pm_naming::{EntityKind, Name, Token};

    use super::*;

    /// A face named by its number.
    fn face(number: u32) -> Reference {
        Reference::restore(EntityKind::Face, Name::numbered(None, Token::Extrude, number))
    }

    /// Two lists around a part that may be missing, held out of the order of the fields.
    struct Held {
        last: Vec<Reference>,
        first: [Reference; 2],
        between: Option<Part>,
    }

    enum Part {
        One(Reference),
        Nothing,
    }

    holds_references!(Held { first, between, last });
    holds_references!(Part: Part::One(reference) => [reference], Part::Nothing => []);

    fn held(between: Option<Part>) -> Held {
        Held {
            last: vec![face(4), face(5)],
            first: [face(1), face(2)],
            between,
        }
    }

    #[test]
    fn the_references_come_in_the_order_of_the_list() {
        let all: Vec<Reference> = (1..=5).map(face).collect();
        assert_eq!(
            held(Some(Part::One(face(3)))).references(),
            all.iter().collect::<Vec<_>>()
        );
        for empty in [None, Some(Part::Nothing)] {
            assert_eq!(held(empty).references(), vec![&all[0], &all[1], &all[3], &all[4]]);
        }
    }

    #[test]
    fn a_reference_is_replaced_at_its_number_and_no_other_changes() {
        for index in 0..5 {
            let mut changed = held(Some(Part::One(face(3))));
            assert_eq!(changed.replace(index, face(9)), Ok(()));
            let mut expected: Vec<Reference> = (1..=5).map(face).collect();
            expected[index] = face(9);
            assert_eq!(changed.references(), expected.iter().collect::<Vec<_>>());
        }
    }

    #[test]
    fn a_number_beyond_the_references_comes_back_less_their_count() {
        assert_eq!(held(None).replace(4, face(9)), Err((0, face(9))));
        assert_eq!(held(None).replace(6, face(9)), Err((2, face(9))));
        assert_eq!(Vec::<Reference>::new().replace(1, face(9)), Err((1, face(9))));
    }
}
