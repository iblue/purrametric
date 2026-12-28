//! Where the objects outside the open sketch come from: the state before it, and while the part is edited in the
//! context of an assembly the parts of the components around it ([`Surroundings`]). Whatever an operation takes, it
//! takes it here, by the name the sketch knows the object by, and the rules of taking it are the same for both; that
//! name alone says which part the object is of ([`Name::of_component`](pm_naming::Name::of_component)).

use pm_assembly::Neighbour;
use pm_features::prelude::*;
use pm_features::{FeatureError, Need, ReferenceError};
use pm_naming::{Name, Reference, Token};
use pm_sketch::{Derivation, DerivationId, DerivationKind, Derived, DerivedKey, SketchError};

use crate::errors::Refusal;
use crate::sketch::SketchScope;

/// The part objects outside the sketch are of.
enum Home<'a> {
    /// The part of the sketch: the state before the sketch has them.
    Own,
    /// The part of another component of the assembly.
    Around(Neighbour<'a>),
}

impl<'a> SketchScope<'a> {
    /// The part all objects of `sources` are of.
    ///
    /// # Errors
    /// [`Refusal::Assembly`] with [`InContextMixed`](pm_assembly::AssemblyError::InContextMixed) for objects of several
    /// parts, and with the error of the walk to the component; [`Refusal::Sketch`] with [`SketchError::NotOnFaces`] for
    /// an object of another component in a Surface Sketch, on whose Faces nothing of it lies; [`Refusal::BadRequest`]
    /// for one outside an assembly.
    fn home<'n>(self, sources: impl IntoIterator<Item = &'n Name> + Clone) -> Result<Home<'a>, Refusal> {
        let Some(foreign) = sources.clone().into_iter().find(|name| name.is_component_object()) else {
            return Ok(Home::Own);
        };
        if self.faces.is_some() {
            return Err(Refusal::Sketch(SketchError::NotOnFaces(foreign.clone())));
        }
        let around = self.around.ok_or_else(|| {
            let name = foreign.to_text();
            Refusal::BadRequest(format!(
                "{name} is of a component, and the part is edited in no assembly"
            ))
        })?;
        around
            .neighbour_of(sources)
            .map(Home::Around)
            .map_err(Refusal::Assembly)
    }

    /// Whether `name` names an object outside the sketch that there is.
    ///
    /// # Errors
    /// Those of [`SketchScope::home`].
    pub(crate) fn has_outside(self, name: &Name) -> Result<bool, Refusal> {
        Ok(match self.home([name])? {
            Home::Own => self.input.locate(name).is_some(),
            Home::Around(neighbour) => neighbour.locate(name).is_some(),
        })
    }

    /// References to the objects named `sources`, which a derivation takes them by.
    ///
    /// # Errors
    /// Those of [`SketchScope::home`]; [`Refusal::Reference`], or [`Refusal::Assembly`] with
    /// [`Reference`](pm_assembly::AssemblyError::Reference) for an object of another component, if one cannot be
    /// referred to.
    pub(crate) fn references(self, sources: &[Name]) -> Result<Vec<Reference>, Refusal> {
        let home = self.home(sources)?;
        let reference = |name: &Name| match &home {
            Home::Own => Reference::new(self.input, name.clone()).map_err(Refusal::Reference),
            Home::Around(neighbour) => neighbour.reference(name).map_err(Refusal::Assembly),
        };
        sources.iter().map(reference).collect()
    }

    /// What a derivation of `kind` from `sources` yields in the plane of the sketch now, in the flat of a Surface
    /// Sketch where the sketch has it already ([`State::derived_for`](pm_features::State::derived_for)); `derivation`
    /// is the one of the sketch it is, none for a new one.
    ///
    /// # Errors
    /// Those of [`SketchScope::home`]; [`Refusal::Reference`] if a source cannot be resolved or is of a kind the
    /// derivation does not take; [`Refusal::Parameter`] if a source cannot be projected or laid into the flat;
    /// [`Refusal::Sketch`] if the derivation degenerates (e.g. an offset too large for a curve), with
    /// [`SketchError::LeavesFaces`] for an object of a Surface Sketch whose image leaves its Faces, and in a Surface
    /// Sketch with [`SketchError::NotOnFaces`] for a source that does not lie on its Faces and
    /// [`SketchError::PlanarOnly`] for an Intersection or a Silhouette; [`Refusal::Assembly`] with either for an object
    /// of another component.
    pub(crate) fn yielded(
        self,
        kind: DerivationKind,
        sources: &[Reference],
        derivation: Option<DerivationId>,
    ) -> Result<Derived, Refusal> {
        if let Home::Around(neighbour) = self.home(sources.iter().map(Reference::name))? {
            return neighbour
                .derived(kind, sources, self.sketch, derivation)
                .map_err(Refusal::Assembly);
        }
        let mut hits = Vec::new();
        for reference in sources {
            if !kind.accepts(reference.kind()) {
                return Err(Refusal::Reference(ReferenceError::WrongKind));
            }
            let found = reference
                .resolve(self.input, Need::Many)
                .map_err(Refusal::Reference)?
                .hits;
            hits.extend(self.input.taken_of(found, self.faces));
        }
        self.input
            .derived_for(kind, &hits, self.sketch, self.sketch.frame(), self.faces, derivation)
            .map_err(|error| match error {
                FeatureError::Parameter(e) => Refusal::Parameter(e),
                FeatureError::Sketch(e) => Refusal::Sketch(e),
                other => panic!("a derivation fails only with its parameters or its sketch, got {other:?}"),
            })
    }

    /// How far the objects `sources` lie beside the plane of the sketch
    /// ([`State::beside_plane`](pm_features::State::beside_plane)).
    ///
    /// # Returns
    /// [nearest, farthest]; none where they lie in the plane, and where a source is lost, which says nothing of a place.
    pub(crate) fn beside_plane(self, sources: &[Reference]) -> Option<[f64; 2]> {
        match self.home(sources.iter().map(Reference::name)).ok()? {
            Home::Around(neighbour) => neighbour.beside_plane(sources, self.sketch).ok()?,
            Home::Own => {
                let mut hits = Vec::new();
                for reference in sources {
                    hits.extend(reference.resolve(self.input, Need::Many).ok()?.hits);
                }
                self.input.beside_plane(&hits, self.sketch.frame()).ok()?
            }
        }
    }

    /// The centre or the middle of the curve named `curve` outside the sketch among what `derived` yields from it alone
    /// ([`State::point_in_role`](pm_features::State::point_in_role)), by its position.
    ///
    /// # Errors
    /// Those of [`SketchScope::home`].
    pub(crate) fn point_in_role(self, curve: &Name, role: Token, derived: &Derived) -> Result<Option<usize>, Refusal> {
        Ok(match self.home([curve])? {
            Home::Own => self
                .input
                .locate(curve)
                .and_then(|object| self.input.point_in_role(object, role, self.faces, derived)),
            Home::Around(neighbour) => neighbour.point_in_role(curve, role, derived),
        })
    }

    /// The key of that point where it is none the curve is built on
    /// ([`State::point_key_in_role`](pm_features::State::point_key_in_role)); none for a name of no object.
    ///
    /// # Errors
    /// Those of [`SketchScope::home`].
    pub(crate) fn point_key_in_role(self, curve: &Name, role: Token) -> Result<Option<DerivedKey>, Refusal> {
        Ok(match self.home([curve])? {
            Home::Own => self
                .input
                .locate(curve)
                .map(|object| self.input.point_key_in_role(object, role, self.faces)),
            Home::Around(neighbour) => neighbour.point_key_in_role(curve, role),
        })
    }

    /// The derivations of `kind` as construction geometry that the sketch has from the object named `source` alone, as
    /// the implicit ones are. One the user made as geometry of the sketch is none of them: what a relation refers to
    /// stays when that one is removed, so the relation has a derivation of its own, which shares the image with it.
    /// Neither is one from an object of another component that lies elsewhere since, as the sketch follows it only when
    /// it is told to: an operation takes the object where the user sees it.
    pub(crate) fn reference_derivations<'s>(
        self,
        kind: DerivationKind,
        source: &'s Name,
    ) -> impl Iterator<Item = (DerivationId, &'s Derivation)> + 's
    where
        'a: 's,
    {
        let is_up_to_date = move |id: DerivationId, derivation: &Derivation| {
            !source.is_component_object()
                || self
                    .yielded(kind, &derivation.sources, Some(id))
                    .is_ok_and(|derived| self.sketch.is_in_place(id, &derived))
        };
        self.sketch.derivations().filter(move |&(id, d)| {
            d.kind == kind
                && d.construction
                && d.sources.len() == 1
                && d.sources[0].name() == source
                && is_up_to_date(id, d)
        })
    }
}
