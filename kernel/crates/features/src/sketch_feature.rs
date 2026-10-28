//! The sketch feature: places a sketch in a plane, solves it and puts it with its regions into the state. Editing the
//! sketch (entities, constraints, dragging) belongs to the sketch itself; the feature only decides where it lies and
//! solves it when it regenerates.

use std::sync::Arc;

use pm_geometry::Frame;
use pm_naming::{Name, Reference};
use pm_sketch::{Derived, Sketch};

use crate::error::FeatureError;
use crate::feature::FeatureHeader;
use crate::plane_choice::PlaneChoice;
use crate::reference::{Need, ReferenceError};
use crate::regeneration::{Regeneration, resolve_parameter};
use crate::state::{SketchEntry, State};

/// A sketch in a plane.
///
/// Invariant: the name of `sketch` is `name`. Established by [`SketchFeature::new`].
///
/// The frame of the stored sketch does not matter: the feature determines it from the plane at every regeneration,
/// and the coordinates of the sketch are its own and do not change with it. The feature never writes the solved
/// sketch back into itself, because a feature is a description and does not change when it regenerates; the
/// application keeps the start values of the next solve current when it edits.
///
/// # Cost
/// About 40 bytes: the placement, three flags and a pointer to the sketch, which is shared rather than stored inline
/// (a sketch is about 300 bytes inline), so that a list of features stays compact.
#[derive(Clone, Debug)]
pub struct SketchFeature {
    header: FeatureHeader,
    hidden: bool,
    placement: PlaneChoice,
    flip: bool,
    sketch: Arc<Sketch>,
}

impl SketchFeature {
    /// A sketch feature named `name` (e.g. Sketch 1, drawn with [`crate::Part::new_feature_name`]), not suppressed
    /// and shown. `flip` reverses the normal: the sketch looks at its plane from the other side.
    ///
    /// # Preconditions
    /// `sketch` is named `name`.
    pub fn new(name: Name, placement: PlaneChoice, flip: bool, sketch: Sketch) -> SketchFeature {
        assert!(
            *sketch.name() == name,
            "the sketch of {} carries the name of its feature",
            name.to_text()
        );
        SketchFeature {
            header: FeatureHeader::new(name),
            hidden: false,
            placement,
            flip,
            sketch: Arc::new(sketch),
        }
    }

    /// The name and whether the feature is suppressed.
    pub fn header(&self) -> &FeatureHeader {
        &self.header
    }

    /// The header, to suppress the feature or bring it back.
    pub(crate) fn header_mut(&mut self) -> &mut FeatureHeader {
        &mut self.header
    }

    /// True if the sketch is hidden: the views of the application do not show it. Fills a gap: hiding is a setting
    /// of the part the user saves with it, like suppressing, but it changes no state, so a hidden sketch regenerates
    /// and its regions can be extruded as before.
    pub fn is_hidden(&self) -> bool {
        self.hidden
    }

    /// Hides the sketch or shows it again.
    pub fn set_hidden(&mut self, hidden: bool) {
        self.hidden = hidden;
    }

    /// Where the sketch lies.
    pub fn placement(&self) -> &PlaneChoice {
        &self.placement
    }

    /// True if the normal is reversed.
    pub fn flip(&self) -> bool {
        self.flip
    }

    /// The sketch as the application edited it: points, entities and constraints in its own coordinates.
    pub fn sketch(&self) -> &Sketch {
        &self.sketch
    }

    /// The references: the face or construction plane of [`PlaneChoice::On`], then the sources of the derivations
    /// of the sketch ([`Sketch::sources`]).
    pub fn references(&self) -> Vec<&Reference> {
        self.placement
            .reference()
            .into_iter()
            .chain(self.sketch.sources())
            .collect()
    }

    /// Replaces reference number `index` in the order of [`SketchFeature::references`], when it is refreshed.
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub fn set_reference(&mut self, index: usize, reference: Reference) {
        let source = match self.placement.reference_mut() {
            Some(placement) if index == 0 => {
                *placement = reference;
                return;
            }
            Some(_) => index - 1,
            None => index,
        };
        Arc::make_mut(&mut self.sketch).set_source(source, reference);
    }

    /// Regenerates the sketch:
    ///
    /// 1. **Plane:** the placement chosen in the input ([`PlaneChoice`]): a base plane, a planar face (the reference
    ///    resolved with [`Need::One`]; a face whose surface is no plane is [`crate::ParameterError::NotPlanarFace`]) or
    ///    a construction plane.
    /// 2. **Frame** by the rule of the frame of a sketch ([`crate::ChosenPlane::frame`]), with the normal of the plane
    ///    reversed with `flip`.
    /// 3. **Derivations** (a gap the plain steps leave): every source resolved with [`Need::Many`] in the input, and
    ///    what each derivation yields from its hits in the plane of the frame ([`State::derived`]).
    /// 4. **Solve** from the stored state, in that frame, with the derivations brought up to date
    ///    ([`Sketch::with_derived`]).
    /// 5. **Regions** of the solved sketch.
    /// 6. **State:** the sketch with its regions joins the sketches of the state; the world does not change.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for the placement or a source, with [`ReferenceError::WrongKind`] for a placement
    /// that is neither a face nor a construction plane or a source a derivation does not take;
    /// [`crate::ParameterError::NotPlanarFace`]; [`crate::ParameterError::SilhouetteUnsupported`];
    /// [`FeatureError::Sketch`] with `NotOffsettable` for an offset that degenerates, with `Lost` for what the
    /// derivations no longer yield although the sketch uses it,
    /// `NotConverged` or `Overconstrained` from solving, or the error of the regions.
    ///
    /// # Cost
    /// The derivations (a resolution per source, a projection per curve), the solve, the regions, and for a face a box
    /// of it for the threshold of step 2, O(lanes of the face).
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let input = ctx.input();
        let frame = self
            .placement
            .chosen(input, |_| ctx.resolve_among(0, &PlaneChoice::KINDS, Need::One))?
            .frame(self.flip);
        let derived = self.derive(ctx, &frame)?;
        let solved = self
            .sketch
            .with_frame(frame)
            .with_derived(&derived)
            .map_err(FeatureError::Sketch)?;
        let regions = solved.regions().map_err(FeatureError::Sketch)?;
        ctx.state_mut().push_sketch(SketchEntry {
            name: self.header.name().clone(),
            sketch: solved,
            regions,
        });
        Ok(())
    }

    /// What every derivation of the sketch yields now from the input, in the plane of `frame`.
    fn derive(&self, ctx: &mut Regeneration<'_>, frame: &Frame) -> Result<Vec<Derived>, FeatureError> {
        let mut index = usize::from(self.placement.reference().is_some());
        let mut derived = Vec::new();
        for (_, derivation) in self.sketch.derivations() {
            let mut hits = Vec::new();
            for source in &derivation.sources {
                if !derivation.kind.accepts(source.kind()) {
                    return Err(FeatureError::Reference(index, ReferenceError::WrongKind));
                }
                hits.extend(ctx.resolve(index, source.kind(), Need::Many)?.hits);
                index += 1;
            }
            derived.push(ctx.input().derived(derivation.kind, &hits, frame)?);
        }
        Ok(derived)
    }

    /// The frame the sketch lies in on `input`, the state before the feature: that on the plane of its placement
    /// (steps 1 and 2 of [`SketchFeature::regenerate`]). Fills a gap: the application opens a sketch whose
    /// regeneration failed in this frame, so that the user can repair it (e.g. a derivation whose source was lost),
    /// although the failed feature placed no sketch in a state.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] with index 0 if the placement cannot be resolved with [`Need::One`] or the
    /// reference is neither a face nor a construction plane ([`ReferenceError::WrongKind`]);
    /// [`crate::ParameterError::NotPlanarFace`].
    ///
    /// # Cost
    /// For a face its resolution and a box of it, O(lanes of the face); for a construction plane its resolution; O(1)
    /// for a base plane.
    pub fn frame(&self, input: &State) -> Result<Frame, FeatureError> {
        let chosen = self.placement.chosen(input, |reference| {
            resolve_parameter(reference, 0, &PlaneChoice::KINDS, input, Need::One)
        })?;
        Ok(chosen.frame(self.flip))
    }
}
