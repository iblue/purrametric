//! The sketch feature: places a sketch in a plane or in the space of the part, solves it and puts it with its regions
//! into the state. Editing the sketch (entities, constraints, dragging) belongs to the sketch itself; the feature only
//! decides where it lies and solves it when it regenerates.

use std::sync::Arc;

use pm_geometry::Frame;
use pm_naming::{EntityKind, Name, Reference};
use pm_sketch::{DerivationKind, Derived, Sketch, SketchSpace, SurfacePlace};
use pm_topology::FaceId;

use crate::error::FeatureError;
use crate::feature::FeatureHeader;
use crate::plane_choice::PlaneChoice;
use crate::reference::{Located, Need, ReferenceError};
use crate::regeneration::{Regeneration, resolve_parameter};
use crate::state::{SketchEntry, State};
use crate::surface_placement::SurfacePlacement;
use crate::surface_regions::SurfaceRegions;

/// Where a sketch lies.
#[derive(Clone, Debug)]
pub enum SketchPlacement {
    /// In the plane the choice gives; `flip` reverses its normal: the sketch looks at its plane from the other side.
    Plane {
        /// The plane.
        choice: PlaneChoice,
        /// Whether the normal is reversed.
        flip: bool,
    },
    /// In the space of the part: the frame of the sketch is that of the world, the sketch is spatial.
    Space,
    /// On Faces (a Surface Sketch): the sketch is planar and lies on the flattening of the Faces, laid out from the
    /// origin ([`crate::SurfacePlacement`]).
    ///
    /// Invariant: at least one Face; `origin.face` indexes `faces`. Established by whoever builds the placement (the
    /// session from the Faces the user chose, the file after its check).
    Faces {
        /// The Faces, each resolved with [`Need::Many`]: a Face split upstream counts with all its pieces.
        faces: Vec<Reference>,
        /// The place on the Faces that goes to (0, 0) of the sketch.
        origin: SurfacePlace,
    },
}

impl SketchPlacement {
    /// The references of the placement: the face or construction plane of [`PlaneChoice::On`], the Faces of a Surface
    /// Sketch; none for a base plane and the space.
    pub fn references(&self) -> Vec<&Reference> {
        match self {
            SketchPlacement::Plane { choice, .. } => choice.reference().into_iter().collect(),
            SketchPlacement::Space => Vec::new(),
            SketchPlacement::Faces { faces, .. } => faces.iter().collect(),
        }
    }

    /// The references to write, when they are refreshed, in the order of [`SketchPlacement::references`].
    fn references_mut(&mut self) -> Vec<&mut Reference> {
        match self {
            SketchPlacement::Plane { choice, .. } => choice.reference_mut().into_iter().collect(),
            SketchPlacement::Space => Vec::new(),
            SketchPlacement::Faces { faces, .. } => faces.iter_mut().collect(),
        }
    }

    /// The space of the sketch it places: planar in a plane and on Faces, spatial in the space.
    pub fn space(&self) -> SketchSpace {
        match self {
            SketchPlacement::Plane { .. } | SketchPlacement::Faces { .. } => SketchSpace::Planar,
            SketchPlacement::Space => SketchSpace::Spatial,
        }
    }
}

/// A sketch in a plane or in the space of the part.
///
/// Invariant: the name of `sketch` is `name`; the sketch is planar where the placement is a plane, a Surface Sketch
/// ([`Sketch::boundary`]) where it is on Faces, and spatial where it is the space. Established by
/// [`SketchFeature::placed`].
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
    placement: SketchPlacement,
    sketch: Arc<Sketch>,
}

impl SketchFeature {
    /// A sketch feature named `name` (e.g. Sketch 1, drawn with [`crate::Part::new_feature_name`]), not suppressed
    /// and shown. `flip` reverses the normal: the sketch looks at its plane from the other side.
    ///
    /// # Preconditions
    /// `sketch` is named `name` and planar.
    pub fn new(name: Name, placement: PlaneChoice, flip: bool, sketch: Sketch) -> SketchFeature {
        SketchFeature::placed(
            name,
            SketchPlacement::Plane {
                choice: placement,
                flip,
            },
            sketch,
        )
    }

    /// A sketch feature in the space of the part named `name` (e.g. 3D Sketch 1), not suppressed and shown.
    ///
    /// # Preconditions
    /// `sketch` is named `name` and spatial.
    pub fn spatial(name: Name, sketch: Sketch) -> SketchFeature {
        SketchFeature::placed(name, SketchPlacement::Space, sketch)
    }

    /// A sketch feature named `name` with its placement, not suppressed and shown: [`SketchFeature::new`] or
    /// [`SketchFeature::spatial`] by the placement, and the only way to a Surface Sketch. Fills a gap: a feature
    /// rebuilt with an edited sketch keeps where it lies.
    ///
    /// # Preconditions
    /// `sketch` is named `name`, planar for a plane, a Surface Sketch for Faces and spatial for the space; the
    /// placement has its invariant.
    pub fn placed(name: Name, placement: SketchPlacement, sketch: Sketch) -> SketchFeature {
        assert!(
            *sketch.name() == name,
            "the sketch of {} carries the name of its feature",
            name.to_text()
        );
        assert_eq!(
            sketch.space(),
            placement.space(),
            "a sketch in a plane or on Faces is planar, one in the space of the part spatial"
        );
        assert_eq!(
            sketch.boundary().is_some(),
            matches!(placement, SketchPlacement::Faces { .. }),
            "a sketch on Faces is a Surface Sketch, and only it"
        );
        if let SketchPlacement::Faces { faces, origin } = &placement {
            assert!(
                (origin.face as usize) < faces.len(),
                "the origin of a Surface Sketch lies on one of its Faces"
            );
        }
        SketchFeature {
            header: FeatureHeader::new(name),
            hidden: false,
            placement,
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
    pub fn placement(&self) -> &SketchPlacement {
        &self.placement
    }

    /// The sketch as the application edited it: points, entities and constraints in its own coordinates.
    pub fn sketch(&self) -> &Sketch {
        &self.sketch
    }

    /// Replaces the sketch, e.g. by one with the values of its driven dimensions.
    ///
    /// # Preconditions
    /// `sketch` has the name of the feature and its space.
    pub(crate) fn set_sketch(&mut self, sketch: Arc<Sketch>) {
        assert!(
            sketch.name() == self.sketch.name() && sketch.space() == self.sketch.space(),
            "the sketch of {} keeps its name and space",
            self.header.name().to_text()
        );
        self.sketch = sketch;
    }

    /// The references: those of the placement ([`SketchPlacement::references`]), then the sources of the derivations
    /// of the sketch ([`Sketch::sources`]).
    pub fn references(&self) -> Vec<&Reference> {
        self.placement
            .references()
            .into_iter()
            .chain(self.sketch.sources())
            .collect()
    }

    /// Replaces reference number `index` in the order of [`SketchFeature::references`], when it is refreshed.
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub fn set_reference(&mut self, index: usize, reference: Reference) {
        let mut placement = self.placement.references_mut();
        let count = placement.len();
        if let Some(slot) = placement.get_mut(index) {
            **slot = reference;
            return;
        }
        Arc::make_mut(&mut self.sketch).set_source(index - count, reference);
    }

    /// Regenerates the sketch:
    ///
    /// 1. **Plane:** the placement chosen in the input ([`PlaneChoice`]): a base plane, a planar face (the reference
    ///    resolved with [`Need::One`]; a face whose surface is no plane is [`crate::ParameterError::NotPlanarFace`]) or
    ///    a construction plane. On Faces: every Face resolved with [`Need::Many`], and the Faces laid flat from the
    ///    origin ([`SurfacePlacement::new`]).
    /// 2. **Frame** by the rule of the frame of a sketch ([`crate::ChosenPlane::frame`]), with the normal of the plane
    ///    reversed with `flip`; a sketch in the space of the part takes the frame of the world instead of steps 1 and
    ///    2, a Surface Sketch the tangent plane of its Faces at the origin.
    /// 3. **Derivations** (a gap the plain steps leave): every source resolved with [`Need::Many`] in the input, and
    ///    what each derivation yields from its hits in the plane of the frame ([`State::derived`]); the boundary of a
    ///    Surface Sketch from its Faces laid flat.
    /// 4. **Solve** from the stored state, in that frame, with the derivations brought up to date
    ///    ([`Sketch::with_derived`]); a Surface Sketch from its points carried to their places on the Faces as they are
    ///    now ([`Sketch::laid_on`]).
    /// 5. **Regions** of the solved sketch; none yet for a Surface Sketch, whose regions are the pieces of its Faces.
    /// 6. **State:** the sketch with its regions (and its Faces laid flat) joins the sketches of the state; the world
    ///    does not change. The pieces of its curves are formed when something first asks for them
    ///    ([`crate::SketchEntry::pieces`]).
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for the placement or a source, with [`ReferenceError::WrongKind`] for a placement
    /// that is neither a face nor a construction plane or a source a derivation does not take;
    /// [`crate::ParameterError::NotPlanarFace`]; [`crate::ParameterError::SilhouetteUnsupported`]; the errors of
    /// [`SurfacePlacement::new`]; [`FeatureError::Sketch`] with `PlanarOnly` for an Intersection or a Silhouette in a
    /// Surface Sketch, with `NotOnFaces` for a source of a derivation in a Surface Sketch that does not lie on its
    /// Faces, with `LeavesFaces` for a source of a Surface Sketch whose image leaves its Faces, with `NotOffsettable`
    /// for an offset that degenerates, with `Lost` for what the derivations no longer
    /// yield although the sketch uses it, `NotConverged` or `Overconstrained` from solving, or the error of the
    /// regions.
    ///
    /// # Cost
    /// The derivations (a resolution per source, a projection per curve), the solve, the regions, and for a face a box
    /// of it for the threshold of step 2, O(lanes of the face); for Faces, their resolution and
    /// [`SurfacePlacement::new`].
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let (frame, faces) = match &self.placement {
            SketchPlacement::Plane { choice, flip } => {
                let input = ctx.input();
                let frame = choice
                    .chosen(input, |_| ctx.resolve_among(0, &PlaneChoice::KINDS, Need::One))?
                    .frame(*flip);
                (frame, None)
            }
            SketchPlacement::Space => (Frame::WORLD, None),
            SketchPlacement::Faces { faces, origin } => {
                let mut resolved = Vec::new();
                for index in 0..faces.len() {
                    resolved.push(face_ids(ctx.resolve(index, EntityKind::Face, Need::Many)?.hits));
                }
                let placement = SurfacePlacement::new(ctx.input(), &resolved, origin)?;
                (placement.frame(), Some(Arc::new(placement)))
            }
        };
        let first = self.placement.references().len();
        let entry = solved_entry(ctx, self.header.name(), &self.sketch, frame, faces, first)?;
        ctx.state_mut().push_sketch(entry);
        Ok(())
    }

    /// The frame the sketch lies in on `input`, the state before the feature: that on the plane of its placement
    /// (steps 1 and 2 of [`SketchFeature::regenerate`]). Fills a gap: the application opens a sketch whose
    /// regeneration failed in this frame, so that the user can repair it (e.g. a derivation whose source was lost),
    /// although the failed feature placed no sketch in a state.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] with index 0 if the placement cannot be resolved with [`Need::One`] or the
    /// reference is neither a face nor a construction plane ([`ReferenceError::WrongKind`]);
    /// [`crate::ParameterError::NotPlanarFace`]; for Faces the error of resolving one with the index of its reference,
    /// and those of [`SurfacePlacement::new`].
    ///
    /// # Cost
    /// For a face its resolution and a box of it, O(lanes of the face); for a construction plane its resolution; O(1)
    /// for a base plane; for Faces their resolution and [`SurfacePlacement::new`].
    pub fn frame(&self, input: &State) -> Result<Frame, FeatureError> {
        Ok(self.placed_on(input)?.0)
    }

    /// The stored sketch placed in the frame `frame` and on the Faces `faces` of its placement on an input
    /// ([`SketchFeature::placed_on`]): in that frame, and a Surface Sketch with its points carried to their places on
    /// the Faces ([`Sketch::laid_on`]); the start of its solve.
    ///
    /// # Preconditions
    /// `faces` is some exactly for a Surface Sketch; `frame` is right-handed.
    ///
    /// # Cost
    /// A clone of the sketch; for a Surface Sketch, per point a place on the Faces it lay on and a point on `faces`.
    pub fn sketch_placed(&self, frame: Frame, faces: Option<&Arc<SurfacePlacement>>) -> Sketch {
        placed_sketch(&self.sketch, frame, faces)
    }

    /// The frame the sketch lies in on `input`, as [`SketchFeature::frame`], and for a Surface Sketch its Faces laid
    /// flat, which place it; none for a sketch in a plane or in space.
    ///
    /// # Errors
    /// Those of [`SketchFeature::frame`].
    ///
    /// # Cost
    /// That of [`SketchFeature::frame`].
    pub fn placed_on(&self, input: &State) -> Result<(Frame, Option<Arc<SurfacePlacement>>), FeatureError> {
        match &self.placement {
            SketchPlacement::Plane { choice, flip } => {
                let chosen = choice.chosen(input, |reference| {
                    resolve_parameter(reference, 0, &PlaneChoice::KINDS, input, Need::One)
                })?;
                Ok((chosen.frame(*flip), None))
            }
            SketchPlacement::Space => Ok((Frame::WORLD, None)),
            SketchPlacement::Faces { faces, origin } => {
                let placement = SurfacePlacement::new(input, &resolve_faces(faces, input)?, origin)?;
                Ok((placement.frame(), Some(Arc::new(placement))))
            }
        }
    }
}

/// `sketch` placed in the frame `frame` and on the Faces `faces`: in that frame, and on Faces with its points carried
/// to their places on them ([`Sketch::laid_on`]); the start of its solve.
///
/// # Preconditions
/// `faces` is some exactly for a sketch with a boundary; `frame` is right-handed.
///
/// # Cost
/// A clone of the sketch; on Faces, per point a place on the Faces it lay on and a point on `faces`.
pub(crate) fn placed_sketch(sketch: &Sketch, frame: Frame, faces: Option<&Arc<SurfacePlacement>>) -> Sketch {
    match faces {
        None => sketch.with_frame(frame),
        Some(faces) => sketch.laid_on(frame, faces.clone()),
    }
}

/// The entry of the stored sketch `stored`, named `name`, as a feature that places it puts it into the state of `ctx`:
///
/// 1. **Derive:** every derivation that is not held yields what it takes from the input now, in the plane of `frame`
///    (the boundary from the Faces `faces`); its sources are the references of the feature from `first` on, in the
///    order of the derivations. A held derivation keeps what it holds.
/// 2. **Solve:** the sketch placed in `frame` and on `faces` ([`placed_sketch`]) with what the derivations yield.
/// 3. **Regions:** the regions of the solved sketch, on Faces the pieces of the Faces under them.
///
/// # Preconditions
/// `faces` is some exactly for a sketch with a boundary.
///
/// # Errors
/// [`FeatureError::Reference`] with the index of a source that does not resolve or is of a kind its derivation does
/// not take ([`ReferenceError::WrongKind`]); those of deriving from the input; [`FeatureError::Sketch`] for a solve or
/// regions that fail; those of [`SurfaceRegions::new`].
///
/// # Cost
/// The resolution and derivation of every live derivation, the solve and the regions of the sketch.
pub(crate) fn solved_entry(
    ctx: &mut Regeneration<'_>,
    name: &Name,
    stored: &Sketch,
    frame: Frame,
    faces: Option<Arc<SurfacePlacement>>,
    first: usize,
) -> Result<SketchEntry, FeatureError> {
    let derived = derive(ctx, stored, &frame, faces.as_deref(), first)?;
    let solved = placed_sketch(stored, frame, faces.as_ref())
        .with_derived(&derived)
        .map_err(FeatureError::Sketch)?;
    Ok(match faces {
        None => {
            let regions = solved.regions().map_err(FeatureError::Sketch)?;
            SketchEntry::new(name.clone(), solved, regions)
        }
        Some(faces) => {
            let regions = SurfaceRegions::new(ctx.input(), &faces, &solved)?;
            SketchEntry::new(name.clone(), solved, Vec::new()).on_faces(faces, regions)
        }
    })
}

/// What every live derivation of `sketch` yields now from the input of `ctx`, in the plane of `frame`, in the order of
/// [`Sketch::live_derivations`]; the boundary from the Faces `faces`. The sources are the references of the feature
/// from `first` on.
fn derive(
    ctx: &mut Regeneration<'_>,
    sketch: &Sketch,
    frame: &Frame,
    faces: Option<&SurfacePlacement>,
    first: usize,
) -> Result<Vec<Derived>, FeatureError> {
    let mut index = first;
    let mut derived = Vec::new();
    for (_, derivation) in sketch.live_derivations() {
        if derivation.kind == DerivationKind::Boundary {
            let faces = faces.expect("the boundary belongs to a sketch on Faces");
            derived.push(faces.boundary().clone());
            continue;
        }
        let mut hits = Vec::new();
        for source in &derivation.sources {
            if !derivation.kind.accepts(source.kind()) {
                return Err(FeatureError::Reference(index, ReferenceError::WrongKind));
            }
            hits.extend(ctx.resolve(index, source.kind(), Need::Many)?.hits);
            index += 1;
        }
        derived.push(
            ctx.input()
                .derived(derivation.kind, &hits, frame, sketch.space(), faces)?,
        );
    }
    Ok(derived)
}

/// The Faces of the Surface Sketch `entry` as they are in the input of `ctx`: the references of its Faces resolved
/// there with [`Need::Many`], so that a Face split since gives all its pieces, each Face once, at the first reference
/// that resolves to it, in the order of the references; a reference whose Face is gone since gives none. For whatever
/// takes the pieces of the Faces of a Surface Sketch as they are under its regions when it regenerates
/// ([`crate::PiecesUnderRegions`]): Split Line and the Extrude of a Surface Sketch.
///
/// # Errors
/// [`FeatureError::Reference`] with index `reference` where a Face of the sketch fails to resolve in the input other
/// than as lost, with that error.
///
/// # Preconditions
/// `entry` is a sketch of the input of `ctx` that lies on Faces: a Surface Sketch, or a copy on Faces (its own, or
/// those of its source).
///
/// # Cost
/// A resolution per reference of the Faces, and O(Faces²) to take each once.
pub(crate) fn faces_in_input(
    ctx: &Regeneration<'_>,
    entry: &SketchEntry,
    reference: usize,
) -> Result<Vec<FaceId>, FeatureError> {
    let faces = crate::transform_sketch::faces_placing(ctx.earlier(), &entry.name)
        .expect("a sketch on Faces of the input state was placed on Faces by an earlier feature");
    let mut found: Vec<FaceId> = Vec::new();
    for (index, face) in faces.iter().enumerate() {
        let hits = match resolve_parameter(face, index, &[EntityKind::Face], ctx.input(), Need::Many) {
            Ok(resolution) => face_ids(resolution.hits),
            Err(FeatureError::Reference(_, ReferenceError::Lost)) => Vec::new(),
            Err(FeatureError::Reference(_, error)) => return Err(FeatureError::Reference(reference, error)),
            Err(error) => return Err(error),
        };
        for hit in hits {
            if !found.contains(&hit) {
                found.push(hit);
            }
        }
    }
    Ok(found)
}

/// The Faces each of the references `faces` resolves to in `input` with [`Need::Many`] (all pieces of a Face split
/// upstream), in the order of the references: the Faces of a Surface Sketch as [`SurfacePlacement::new`] takes them.
///
/// # Errors
/// [`FeatureError::Reference`] with the index of a reference that does not resolve, with [`ReferenceError::WrongKind`]
/// for one that is no Face.
///
/// # Cost
/// A resolution per reference.
pub fn resolve_faces(faces: &[Reference], input: &State) -> Result<Vec<Vec<FaceId>>, FeatureError> {
    faces
        .iter()
        .enumerate()
        .map(|(index, reference)| {
            let hits = resolve_parameter(reference, index, &[EntityKind::Face], input, Need::Many)?.hits;
            Ok(face_ids(hits))
        })
        .collect()
}

/// The Faces among the hits of a reference of kind Face.
pub(crate) fn face_ids(hits: Vec<Located>) -> Vec<FaceId> {
    hits.into_iter()
        .map(|hit| match hit {
            Located::Face(face) => face,
            other => panic!("a reference of kind Face resolves to Faces, got {other:?}"),
        })
        .collect()
}
