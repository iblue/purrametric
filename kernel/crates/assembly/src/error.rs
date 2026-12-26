//! Why an edit of an assembly document is refused, or why something derived from it cannot be computed: codes with
//! data, never text.

use pm_analysis::MeasureError;
use pm_features::{FeatureError, ReferenceError};
use pm_naming::Name;
use pm_operations::Undecided;
use pm_sketch::SketchError;

use crate::definition::DefinitionId;
use crate::element::ElementKind;
use crate::mate::{MateCode, MateParameterError};
use crate::occurrence::OccurrencePath;

/// Why an edit of an assembly document is refused or a derived object fails.
#[derive(Clone, Debug)]
pub enum AssemblyError {
    /// An assembly reaches itself through its components: the definition that is part of the cycle; or a definition
    /// inserted or put in place of another reaches the assembly it would be placed in.
    DefinitionCycle {
        /// A definition of the cycle.
        definition: DefinitionId,
    },
    /// A definition is named that the document does not hold: by a component, by the root, by a mirror image as its
    /// original, or as the original of a mirrored component whose mirror image is missing.
    DefinitionMissing {
        /// The missing definition.
        definition: DefinitionId,
    },
    /// A definition of the document that the root does not reach.
    DefinitionUnused {
        /// The unused definition.
        definition: DefinitionId,
    },
    /// The data of a document or an assembly do not meet its invariants (a reader's check).
    Malformed(Malformed),
    /// A mate is refused on add or edit: its parameters, its references or its pair of elements.
    Mate(Box<MateError>),
    /// A name of an occurrence path is no component of the assembly at its level.
    ComponentLost {
        /// The path up to and including the missing name.
        path: OccurrencePath,
    },
    /// A component on an occurrence path is suppressed: what lies under it is absent, not lost.
    Suppressed {
        /// The path up to and including the suppressed component.
        path: OccurrencePath,
    },
    /// The reference at the end of an occurrence path does not resolve in the definition there.
    Reference {
        /// The occurrence.
        path: OccurrencePath,
        /// Why, as for a reference of a part.
        error: ReferenceError,
    },
    /// An occurrence that must be of a part (the part edited in context, the object of a reference) is of an
    /// assembly.
    NotAPart {
        /// The occurrence.
        path: OccurrencePath,
    },
    /// The root assembly has no component, pattern, mirror, exploded view or step of this name.
    UnknownName {
        /// The name.
        name: Name,
    },
    /// The definition is no part of the document (an edit of a part, an update in context).
    NotAPartDefinition {
        /// The definition.
        definition: DefinitionId,
    },
    /// A pose whose origin lies outside the model space.
    PoseOutside,
    /// A component pattern's numbers, direction or axis do not fit: the error of its layout, or the error of
    /// resolving its direction or axis.
    Pattern {
        /// The pattern.
        pattern: Name,
        /// Why, as for the pattern feature.
        error: FeatureError,
    },
    /// A component pattern uses what only a pattern of features has: a direction up to a reference, a direction that
    /// is a dimension of a sketch, or varied instances.
    PatternUnsupported {
        /// The pattern.
        pattern: Name,
    },
    /// The plane of a component mirror does not resolve or is no plane.
    MirrorPlane {
        /// The mirror.
        mirror: Name,
        /// Why, as for the plane of a mirror feature.
        error: FeatureError,
    },
    /// A seed of a pattern or a mirror, or the first component of the path of its direction, axis or plane, is no
    /// stored component of the root assembly, or a pattern or mirror has no seed.
    NotASeed {
        /// The pattern or mirror.
        owner: Name,
    },
    /// A source of an in-context value no longer resolves; the value stays as it was.
    InContextLost {
        /// The feature of the part that holds the value.
        feature: Name,
        /// Why the source does not resolve.
        error: Box<AssemblyError>,
    },
    /// An in-context value is to be taken from the occurrence that is edited: that is a reference of the part to
    /// itself, not a value from its context.
    InContextItself,
    /// A derivation of a sketch is to take objects of several components, or of a component and of the part itself: it
    /// follows all of its objects or none, and those of one part move together.
    InContextMixed,
    /// A sketch cannot take an object of another component: why, under the names of the part of the component.
    InContextTaken {
        /// The occurrence the object is of.
        path: OccurrencePath,
        /// Why, as for an object of the part itself.
        error: Box<FeatureError>,
    },
    /// A link of a sketch to another component was made while the part was edited from another occurrence, and only
    /// there can it be changed: its geometry lies where the component lies as seen from there.
    InContextElsewhere {
        /// The occurrence the part was edited from.
        path: OccurrencePath,
    },
    /// The sketch of a part cannot follow what its links bring: why. It stays as it was.
    Sketch(Box<SketchError>),
    /// A feature of a part was not computed, so that nothing can be brought to where it lies.
    NotComputed {
        /// The feature.
        feature: Name,
    },
    /// The motion of an explode step has a number out of its range.
    ExplodeMotion,
    /// A component is to place a mirror image directly: a mirror image is placed only by a component mirror.
    MirrorImagePlaced {
        /// The mirror image.
        definition: DefinitionId,
    },
    /// A definition's content is to be replaced by content of another kind (a part by an assembly or the reverse).
    ContentKind {
        /// The definition.
        definition: DefinitionId,
    },
    /// A body of a part definition could not be measured.
    Measure {
        /// The definition.
        definition: DefinitionId,
        /// Which integral did not converge.
        error: MeasureError,
    },
    /// Whether two solids of occurrences share volume could not be decided, for the region of their pair: why, as
    /// their pair is listed by the check of interference.
    InterferenceUndecided(Box<Undecided>),
}

/// Why a mate is not solved, or why the mates of a block of components do not hold.
#[derive(Clone, Debug)]
pub enum MateError {
    /// The pair of elements is outside the case tables of the kind.
    Unsupported {
        /// The mate.
        mate: Name,
        /// Its kind.
        kind: MateCode,
        /// The kind of the element of its first reference.
        a: ElementKind,
        /// The kind of the element of its second reference.
        b: ElementKind,
    },
    /// Both references lie in one rigid occurrence (one component, two components of one rigid sub-assembly, or
    /// both in the assembly itself): the mate relates nothing that can move.
    SameOccurrence {
        /// The mate.
        mate: Name,
    },
    /// Round elements that are to coincide have radii (or half-angles) that differ beyond the sum of their
    /// tolerances.
    RadiiDiffer {
        /// The mate.
        mate: Name,
        /// The radius of the first element.
        ra: f64,
        /// The radius of the second element.
        rb: f64,
    },
    /// The mates carry a residual no motion of their block removes; the block keeps its poses.
    Conflict {
        /// The mates in conflict, all of them.
        mates: Vec<Name>,
        /// The largest residual no motion removes, in mm.
        residual: f64,
    },
    /// The solve of a block stopped above the resolution without a proven conflict; the block keeps its poses.
    Unsolved {
        /// The mates whose residuals stay above the resolution.
        mates: Vec<Name>,
    },
    /// The active set of the limits of a block came back to a set it had, or used up its rounds; the block keeps
    /// its poses.
    LimitsUnsettled {
        /// The limited mates of the block.
        mates: Vec<Name>,
    },
    /// A reference of the mate does not resolve.
    Reference {
        /// The mate.
        mate: Name,
        /// Why, as for a reference through an occurrence.
        error: Box<AssemblyError>,
    },
    /// A parameter of the mate is out of its range.
    Parameter {
        /// The mate.
        mate: Name,
        /// Which.
        error: MateParameterError,
    },
    /// A further reference of a side (the second face of a tab or a groove, a further piece of a path) lies in
    /// another occurrence than the first reference of its side.
    SidesMixed {
        /// The mate.
        mate: Name,
    },
    /// The faces of a groove or a tab of a width mate face the same way: they bound no gap between them.
    NotAGroove {
        /// The mate.
        mate: Name,
    },
    /// A profile of a profile centre mate is a face that is not planar.
    NotPlanar {
        /// The mate.
        mate: Name,
    },
    /// The ends of a slot are not cylinders of equal radius with parallel axes apart.
    NotASlot {
        /// The mate.
        mate: Name,
    },
    /// The pieces of a path do not form one chain: a piece is closed beside others, an end meets more than one other
    /// end, or the pieces fall apart.
    NotAChain {
        /// The mate.
        mate: Name,
    },
    /// The foot of a follower was lost during the solve: its local search did not converge.
    FootLost {
        /// The mate.
        mate: Name,
    },
    /// The poses a solve starts from give a follower no foot: none is nearest in isolation (the follower at a centre
    /// of curvature of its path), or two equally near feet lead to solutions of equal motion at different poses.
    FootAmbiguous {
        /// The mate.
        mate: Name,
    },
}

impl MateError {
    /// The mates the error is about: the mate of an error of one mate, the mates of a block that did not solve.
    ///
    /// # Examples
    /// ```
    /// use pm_assembly::MateError;
    /// use pm_naming::{Name, Token};
    ///
    /// let (a, b) = (Name::numbered(None, Token::Mate, 1), Name::numbered(None, Token::Mate, 2));
    /// let conflict = MateError::Conflict { mates: vec![a.clone(), b.clone()], residual: 1.0 };
    /// assert_eq!(conflict.mates(), &[a.clone(), b]);
    /// assert_eq!(MateError::SameOccurrence { mate: a.clone() }.mates(), &[a]);
    /// ```
    pub fn mates(&self) -> &[Name] {
        match self {
            MateError::Unsupported { mate, .. }
            | MateError::SameOccurrence { mate }
            | MateError::RadiiDiffer { mate, .. }
            | MateError::Reference { mate, .. }
            | MateError::Parameter { mate, .. }
            | MateError::SidesMixed { mate }
            | MateError::NotAGroove { mate }
            | MateError::NotPlanar { mate }
            | MateError::NotAChain { mate }
            | MateError::NotASlot { mate }
            | MateError::FootLost { mate }
            | MateError::FootAmbiguous { mate } => std::slice::from_ref(mate),
            MateError::Conflict { mates, .. }
            | MateError::Unsolved { mates }
            | MateError::LimitsUnsettled { mates } => mates,
        }
    }
}

/// Which invariant of a document or an assembly the data break.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Malformed {
    /// Two definitions have the same id, or the ids are not sorted, or `next` is not above every id.
    DefinitionIds,
    /// The root is no assembly.
    RootNotAssembly,
    /// The mirror image of a definition that is itself a mirror image.
    MirrorOfMirror,
    /// Two definitions are the mirror image of the same definition.
    TwoMirrors,
    /// Two objects of an assembly have the same name, or a name is no name of its kind.
    Names,
    /// A number of a name or an instance number is not below its counter.
    Counters,
    /// A seed, or the first component of a path of a pattern or mirror, is no component of the assembly.
    Seeds,
    /// A pattern has not one path per direction or axis that refers to an object, or one where it needs none.
    Carriers,
    /// A component places a mirror image.
    MirrorPlaced,
    /// A mate breaks its own invariant: a parameter out of its range, limits where it has none, a reference to an
    /// occurrence as a whole where it relates objects.
    Mates,
}
