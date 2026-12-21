//! Transform Sketch: a feature that moves a sketch, or makes a copy of it that is a sketch of its own, or a linked copy
//! that shows the geometry of its source wherever it lies, each placed by a rigid motion: a turn about one axis of a
//! motion frame through its origin, then a shift along its axes.
//!
//! A copy takes its source as the feature's input has it, solved, and keeps what belongs to the sketch
//! ([`pm_sketch::Sketch::copy_content`]): every point at its solved position, every entity, constraint and dimension,
//! named after the feature ([`pm_sketch::SketchContent::renamed`]); what the source takes from outside it holds where
//! it is, and what belongs to the Faces of a Surface Sketch it leaves. A copy keeps that content as its own sketch,
//! which the sketcher edits; a linked copy takes it again at every regeneration. Either way its geometry in its own
//! coordinates is that of the source.
//!
//! A copy with a placement of its own (in a plane, on Faces, in space) needs nothing of its source anymore and
//! regenerates without it, also where the source was removed; a copy that lies where its source lies takes that place
//! from it, and a move and a linked copy are nothing without it.

use std::borrow::Cow;
use std::cmp::Ordering;
use std::sync::Arc;

use pm_expression::NumberKind;
use pm_geometry::Frame;
use pm_naming::{EntityKind, Name, Reference};
use pm_numerics::{Transform, Vec3, compare_exact};
use pm_sketch::{CopyLoss, FacesLaidFlat, Sketch, SketchContent, SketchError, SketchSpace, SurfacePlace};

use crate::error::{FeatureError, ParameterError};
use crate::feature::{Feature, FeatureHeader};
use crate::parameter::{Coordinate, FeatureParameter, NumberSlot};
use crate::plane_choice::{PlaneChoice, PointChoice};
use crate::reference::{Located, Need};
use crate::regeneration::Regeneration;
use crate::sketch_feature::{SketchPlacement, face_ids, placed_sketch, solved_entry};
use crate::state::SketchEntry;
use crate::surface_placement::SurfacePlacement;

/// What a Transform Sketch makes of its source.
#[derive(Clone, Debug)]
pub enum SketchResult {
    /// The source itself moves: its entry in the state is replaced by its image, under its own name.
    Move,
    /// A copy, a sketch of its own named after the feature: the stored sketch, taken over from the source when the
    /// copy was made and edited in the sketcher since.
    Copy(Arc<Sketch>),
    /// A linked copy, named after the feature: the content of the source as the input has it, at every regeneration.
    Link,
}

/// Where a copy lies before the motion: the frame F₀ the motion starts from.
///
/// Invariant of [`TransformPlacement::Faces`]: at least one Face; `origin.face` indexes `faces`. Established by
/// whoever builds the placement (the session from the Faces the user chose, the file after its check).
#[derive(Clone, Debug)]
pub enum TransformPlacement {
    /// Where the source lies in the input: its frame, and on Faces its Faces as it lies on them.
    Source,
    /// In the plane the choice gives; `flip` reverses its normal.
    Plane {
        /// The plane.
        choice: PlaneChoice,
        /// Whether the normal is reversed.
        flip: bool,
    },
    /// On Faces that are not planar, laid flat from the origin: the copy is a Surface Sketch with their boundary.
    Faces {
        /// The Faces, each resolved with [`Need::Many`].
        faces: Vec<Reference>,
        /// The place on the Faces that goes to (0, 0) of the copy.
        origin: SurfacePlace,
    },
    /// In the space of the part: the frame of the world; the copy is a 3D sketch.
    Space,
}

impl TransformPlacement {
    /// The placement as a sketch feature has it, for one that is no [`TransformPlacement::Source`].
    fn as_sketch(&self) -> Option<SketchPlacement> {
        match self {
            TransformPlacement::Source => None,
            TransformPlacement::Plane { choice, flip } => Some(SketchPlacement::Plane {
                choice: choice.clone(),
                flip: *flip,
            }),
            TransformPlacement::Faces { faces, origin } => Some(SketchPlacement::Faces {
                faces: faces.clone(),
                origin: *origin,
            }),
            TransformPlacement::Space => Some(SketchPlacement::Space),
        }
    }

    /// The references: the face or construction plane of a plane, the Faces; none where the source lies and in space.
    fn references(&self) -> Vec<&Reference> {
        match self {
            TransformPlacement::Source | TransformPlacement::Space => Vec::new(),
            TransformPlacement::Plane { choice, .. } => choice.reference().into_iter().collect(),
            TransformPlacement::Faces { faces, .. } => faces.iter().collect(),
        }
    }

    /// The references to write, when they are refreshed, in the order of [`TransformPlacement::references`].
    fn references_mut(&mut self) -> Vec<&mut Reference> {
        match self {
            TransformPlacement::Source | TransformPlacement::Space => Vec::new(),
            TransformPlacement::Plane { choice, .. } => choice.reference_mut().into_iter().collect(),
            TransformPlacement::Faces { faces, .. } => faces.iter_mut().collect(),
        }
    }
}

/// The axes of the motion frame of a Transform Sketch.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MotionAxes {
    /// Those of the frame the result lies in before the motion: x and y in the plane of the sketch, z its normal.
    Sketch,
    /// Those of the world.
    World,
}

/// The rigid motion of a Transform Sketch in its motion frame M: p ↦ o + R (p − o) + t, with o the origin of M, R the
/// turn by `angle` about the axis `axis` of M, t the `shift` along the axes of M ([`Frame::pivot_motion`]).
///
/// Invariant: none beyond its fields; that the numbers are finite is checked when the feature regenerates.
///
/// # Cost
/// 40 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SketchMotion {
    /// t, in mm along the axes of M.
    pub shift: Vec3,
    /// The axis of M the turn is about.
    pub axis: Coordinate,
    /// The angle of the turn, in rad, right-handed about the axis; of any sign.
    pub angle: f64,
}

impl SketchMotion {
    /// The motion that moves nothing: what a new Transform Sketch has.
    pub const NEUTRAL: SketchMotion = SketchMotion {
        shift: Vec3::ZERO,
        axis: Coordinate::Z,
        angle: 0.0,
    };

    /// Whether the numbers move nothing: no shift and no turn, each exactly as given.
    ///
    /// # Preconditions
    /// The numbers are finite ([`SketchMotion::check`]).
    ///
    /// # Examples
    /// ```
    /// use pm_features::SketchMotion;
    /// use pm_numerics::Vec3;
    ///
    /// assert!(SketchMotion::NEUTRAL.moves_nothing());
    /// assert!(!SketchMotion { shift: Vec3::X, ..SketchMotion::NEUTRAL }.moves_nothing());
    /// assert!(!SketchMotion { angle: 0.1, ..SketchMotion::NEUTRAL }.moves_nothing());
    /// ```
    pub fn moves_nothing(&self) -> bool {
        [self.shift.x, self.shift.y, self.shift.z, self.angle]
            .into_iter()
            .all(|value| {
                compare_exact(value, 0.0, "a number as the user gave it: exactly 0 moves nothing") == Ordering::Equal
            })
    }

    /// The numbers as the rules of the motion allow them: the shift and the angle finite.
    ///
    /// # Errors
    /// [`ParameterError::MotionUndetermined`] for a component of the shift or an angle that is not finite.
    fn check(&self) -> Result<(), FeatureError> {
        match self.shift.is_finite() && self.angle.is_finite() {
            true => Ok(()),
            false => Err(FeatureError::Parameter(ParameterError::MotionUndetermined)),
        }
    }

    /// The motion in the motion frame `frame` ([`Frame::pivot_motion`] without a scaling).
    ///
    /// # Preconditions
    /// The numbers are finite ([`SketchMotion::check`]).
    fn transform(&self, frame: &Frame) -> Transform {
        frame.pivot_motion(self.axis.axis_of(frame), self.angle, 1.0, self.shift)
    }
}

/// A Transform Sketch: its source moved, copied or linked by a rigid motion (module doc).
///
/// Invariant: `source` is a reference of kind Sketch; the placement of a [`SketchResult::Move`] is
/// [`TransformPlacement::Source`]; a stored copy is named after the feature. Established by
/// [`TransformSketchFeature::new`] and [`TransformSketchFeature::with_copy`].
///
/// # Cost
/// The header, the reference of the source, the placement, the origin and the motion, about 200 bytes; a copy holds its
/// sketch behind an `Arc`, shared with the clones of the feature.
#[derive(Clone, Debug)]
pub struct TransformSketchFeature {
    header: FeatureHeader,
    hidden: bool,
    source: Reference,
    result: SketchResult,
    placement: TransformPlacement,
    origin: Option<PointChoice>,
    axes: MotionAxes,
    motion: SketchMotion,
}

impl TransformSketchFeature {
    /// The Transform Sketch named `name` (e.g. TransformSketch 1, drawn with [`crate::Part::new_feature_name`]), not
    /// suppressed and shown.
    ///
    /// # Parameters
    /// - `name`: the name of the feature, which names a copy or a linked copy.
    /// - `source`: the sketch it transforms, a reference of kind Sketch.
    /// - `result`: what it makes; a copy's sketch named `name` ([`copy_of`]).
    /// - `placement`: where a copy lies before the motion.
    /// - `origin`: the origin of the motion frame; none for the origin of the frame the result lies in.
    /// - `axes`: the axes of the motion frame.
    /// - `motion`: the motion.
    ///
    /// # Preconditions
    /// `source` has the kind Sketch; a [`SketchResult::Move`] lies where the source lies; a stored copy is named
    /// `name`.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{MotionAxes, SketchMotion, SketchResult, TransformPlacement, TransformSketchFeature};
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let source = Reference::restore(EntityKind::Sketch, Name::numbered(None, Token::Sketch, 1));
    /// let name = Name::numbered(None, Token::TransformSketch, 1);
    /// let feature = TransformSketchFeature::new(
    ///     name, source.clone(), SketchResult::Move, TransformPlacement::Source, None, MotionAxes::Sketch,
    ///     SketchMotion::NEUTRAL,
    /// );
    /// assert_eq!(feature.references(), vec![&source]);
    /// ```
    pub fn new(
        name: Name,
        source: Reference,
        result: SketchResult,
        placement: TransformPlacement,
        origin: Option<PointChoice>,
        axes: MotionAxes,
        motion: SketchMotion,
    ) -> TransformSketchFeature {
        assert_eq!(
            source.kind(),
            EntityKind::Sketch,
            "a Transform Sketch transforms a sketch"
        );
        assert!(
            !matches!(result, SketchResult::Move) || matches!(placement, TransformPlacement::Source),
            "a moved sketch lies where it lies"
        );
        if let SketchResult::Copy(sketch) = &result {
            assert_eq!(sketch.name(), &name, "a copy is named after its feature");
        }
        TransformSketchFeature {
            header: FeatureHeader::new(name),
            hidden: false,
            source,
            result,
            placement,
            origin,
            axes,
            motion,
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

    /// True if the copy is hidden: the views do not show it; it regenerates and its regions can be used as before.
    /// False for a move, which shows nothing of its own.
    pub fn is_hidden(&self) -> bool {
        self.hidden
    }

    /// Hides the copy or shows it again.
    ///
    /// # Preconditions
    /// The feature makes a copy or a linked copy ([`TransformSketchFeature::makes_sketch`]).
    pub fn set_hidden(&mut self, hidden: bool) {
        assert!(
            self.makes_sketch(),
            "a move of a sketch shows nothing of its own to hide"
        );
        self.hidden = hidden;
    }

    /// Whether the feature makes a sketch of its own, named after it: a copy or a linked copy; not a move.
    pub fn makes_sketch(&self) -> bool {
        !matches!(self.result, SketchResult::Move)
    }

    /// The sketch it transforms.
    pub fn source(&self) -> &Reference {
        &self.source
    }

    /// What it makes.
    pub fn result(&self) -> &SketchResult {
        &self.result
    }

    /// Where a copy lies before the motion.
    pub fn placement(&self) -> &TransformPlacement {
        &self.placement
    }

    /// The origin of the motion frame; none for the origin of the frame the result lies in.
    pub fn origin(&self) -> Option<&PointChoice> {
        self.origin.as_ref()
    }

    /// The axes of the motion frame.
    pub fn axes(&self) -> MotionAxes {
        self.axes
    }

    /// The motion.
    pub fn motion(&self) -> SketchMotion {
        self.motion
    }

    /// The stored sketch of a copy, which the sketcher edits; none for a move and a linked copy.
    pub fn copy(&self) -> Option<&Arc<Sketch>> {
        match &self.result {
            SketchResult::Copy(sketch) => Some(sketch),
            SketchResult::Move | SketchResult::Link => None,
        }
    }

    /// Replaces the sketch of the copy, e.g. by the one the sketcher edited or one with the values of its driven
    /// dimensions.
    ///
    /// # Preconditions
    /// The feature makes a copy; `sketch` has the name of the feature and the space of the copy.
    pub(crate) fn set_copy(&mut self, sketch: Arc<Sketch>) {
        let SketchResult::Copy(copy) = &mut self.result else {
            panic!("only a copy has a sketch of its own");
        };
        assert!(
            sketch.name() == copy.name() && sketch.space() == copy.space(),
            "the copy of {} keeps its name and space",
            self.header.name().to_text()
        );
        *copy = sketch;
    }

    /// The references: the source, those of the placement, the point of the origin, then the sources of the
    /// derivations of a copy ([`Sketch::sources`]).
    pub fn references(&self) -> Vec<&Reference> {
        std::iter::once(&self.source)
            .chain(self.placement.references())
            .chain(self.origin.as_ref().and_then(PointChoice::reference))
            .chain(self.copy().into_iter().flat_map(|sketch| sketch.sources()))
            .collect()
    }

    /// Replaces reference number `index` in the order of [`TransformSketchFeature::references`], when it is
    /// refreshed.
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub(crate) fn set_reference(&mut self, index: usize, reference: Reference) {
        let mut own: Vec<&mut Reference> = std::iter::once(&mut self.source)
            .chain(self.placement.references_mut())
            .chain(self.origin.as_mut().and_then(PointChoice::reference_mut))
            .collect();
        let count = own.len();
        if let Some(slot) = own.get_mut(index) {
            **slot = reference;
            return;
        }
        let SketchResult::Copy(sketch) = &mut self.result else {
            panic!("the Transform Sketch has no reference at {index}");
        };
        Arc::make_mut(sketch).set_source(index - count, reference);
    }

    /// The number of references before the sources of the derivations of a copy.
    fn own_references(&self) -> usize {
        1 + self.placement.references().len()
            + usize::from(self.origin.as_ref().and_then(PointChoice::reference).is_some())
    }

    /// The numbers of the motion, to read or write: the components of the shift ([`FeatureParameter::Vector`]) and
    /// the angle ([`FeatureParameter::Angle`]).
    pub(crate) fn numbers(&mut self) -> Vec<(FeatureParameter, NumberSlot<'_>)> {
        let SketchMotion { shift, angle, .. } = &mut self.motion;
        let Vec3 { x, y, z } = shift;
        vec![
            (
                FeatureParameter::Vector(Coordinate::X),
                NumberSlot::Real(NumberKind::Length, x),
            ),
            (
                FeatureParameter::Vector(Coordinate::Y),
                NumberSlot::Real(NumberKind::Length, y),
            ),
            (
                FeatureParameter::Vector(Coordinate::Z),
                NumberSlot::Real(NumberKind::Length, z),
            ),
            (FeatureParameter::Angle, NumberSlot::Real(NumberKind::Angle, angle)),
        ]
    }

    /// The construction plane a copy lies on, which the feature consumes ([`Feature::consumes`]): a construction
    /// plane is named as its feature. A face, a base plane, Faces, the space and where the source lies consume nothing.
    pub(crate) fn consumed_plane(&self) -> Vec<Name> {
        match &self.placement {
            TransformPlacement::Plane { choice, .. } => choice
                .reference()
                .filter(|r| r.kind() == EntityKind::Plane)
                .map(|r| r.name().clone())
                .into_iter()
                .collect(),
            TransformPlacement::Source | TransformPlacement::Faces { .. } | TransformPlacement::Space => Vec::new(),
        }
    }

    /// Whether the feature needs its source to regenerate: a move and a linked copy always, a copy only where it lies
    /// where its source lies. A copy with a placement of its own has its sketch and its place without it.
    pub fn needs_source(&self) -> bool {
        self.copy().is_none() || matches!(self.placement, TransformPlacement::Source)
    }

    /// The source in the input of `ctx`; none for a feature that does not need it
    /// ([`TransformSketchFeature::needs_source`]), which does not resolve it.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for a source that does not resolve to one sketch.
    fn source_in<'s>(&self, ctx: &mut Regeneration<'s>) -> Result<Option<&'s SketchEntry>, FeatureError> {
        if !self.needs_source() {
            return Ok(None);
        }
        let hits = ctx.resolve(0, EntityKind::Sketch, Need::One)?.hits;
        let [Located::Sketch(index)] = hits[..] else {
            panic!("a reference of kind Sketch resolves to one sketch, got {hits:?}");
        };
        Ok(Some(ctx.input().sketch_at(index)))
    }

    /// The source in the input of `ctx` where the feature needs it ([`TransformSketchFeature::source_in`]), and the
    /// frame F₀ the result lies in before the motion with the Faces laid flat that place it (none in a plane and in
    /// space): steps 1 and 2 of [`TransformSketchFeature::regenerate`].
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for the source and the references of the placement; [`ParameterError::CopySpace`]
    /// for a placement of the other space than the sketch it places; those of placing a sketch on its placement.
    fn placed<'s>(&self, ctx: &mut Regeneration<'s>) -> Result<Placed<'s>, FeatureError> {
        let input = ctx.input();
        let source = self.source_in(ctx)?;
        let Some(placement) = self.placement.as_sketch() else {
            let source = source.expect("a result that lies where its source lies needs it");
            return Ok(Placed {
                source: Some(source),
                frame: *source.sketch.frame(),
                faces: source.faces_shared(),
            });
        };
        let placed_space = match (self.copy(), source) {
            (Some(copy), _) => copy.space(),
            (None, Some(source)) => source.sketch.space(),
            (None, None) => unreachable!("a feature that makes no copy needs its source"),
        };
        let space = match placement {
            SketchPlacement::Space => SketchSpace::Spatial,
            SketchPlacement::Plane { .. } | SketchPlacement::Faces { .. } => SketchSpace::Planar,
        };
        if space != placed_space {
            return Err(FeatureError::Parameter(ParameterError::CopySpace {
                sketch: self.source.name().clone(),
            }));
        }
        let (frame, faces) = match &placement {
            SketchPlacement::Plane { choice, flip } => {
                let chosen = choice.chosen(input, |_| ctx.resolve_among(1, &PlaneChoice::KINDS, Need::One))?;
                (chosen.frame(*flip), None)
            }
            SketchPlacement::Space => (Frame::WORLD, None),
            SketchPlacement::Faces { faces, origin } => {
                let mut resolved = Vec::with_capacity(faces.len());
                for index in 0..faces.len() {
                    resolved.push(face_ids(ctx.resolve(1 + index, EntityKind::Face, Need::Many)?.hits));
                }
                let laid = SurfacePlacement::new(input, &resolved, origin)?;
                (laid.frame(), Some(Arc::new(laid)))
            }
        };
        Ok(Placed { source, frame, faces })
    }

    /// The motion frame M for the frame `placed` the result lies in before the motion: its origin the point of the
    /// origin resolved in the input of `ctx` (none: the origin of `placed`), its axes those of `placed` or the world's.
    ///
    /// # Errors
    /// Those of resolving the point of the origin ([`PointChoice::chosen`]).
    fn motion_frame(&self, ctx: &mut Regeneration<'_>, placed: &Frame) -> Result<Frame, FeatureError> {
        let at = 1 + self.placement.references().len();
        let origin = match &self.origin {
            None => placed.origin(),
            Some(choice) => {
                let input = ctx.input();
                choice.chosen(input, |_| ctx.resolve_among(at, &PointChoice::KINDS, Need::One))?
            }
        };
        let (x, y, z) = match self.axes {
            MotionAxes::Sketch => (placed.x(), placed.y(), placed.z()),
            MotionAxes::World => (Vec3::X, Vec3::Y, Vec3::Z),
        };
        Ok(Frame::from_axes(origin, x, y, z))
    }

    /// Regenerates the Transform Sketch:
    ///
    /// 1. **Source:** the source resolved with [`Need::One`] in the input: the sketch its feature placed there, solved;
    ///    not for a copy with a placement of its own, which does not need it ([`TransformSketchFeature::needs_source`]).
    /// 2. **Placement:** the frame F₀ the result lies in before the motion: where the source lies (on Faces its Faces
    ///    as it lies on them), or that of a plane, Faces laid flat or the world, in the space of the source or copy.
    /// 3. **Motion:** the motion frame M ([`TransformSketchFeature::motion_frame`]) and the motion T in it; none where
    ///    the numbers move nothing. On Faces the motion must move nothing: the Faces place the result.
    /// 4. **Result:** a move replaces the entry of the source by its image under T ([`crate::State::move_sketch`]); a
    ///    copy places its stored sketch in T(F₀), fitted to whether it lies on Faces ([`fitted_copy`]); a linked copy
    ///    takes the content of the source ([`linked_content`]) and places it there without analysis. A copy and a
    ///    linked copy are solved and join the state as every sketch ([`solved_entry`]).
    ///
    /// # Errors
    /// Those of steps 1 and 2; [`ParameterError::MotionUndetermined`] for numbers that are not finite;
    /// [`ParameterError::SketchOnFaces`] for a motion of a result on Faces; [`FeatureError::Sketch`] for content that
    /// does not build; those of [`solved_entry`].
    ///
    /// # Cost
    /// The resolutions and the placement; a move clones the sketch; a copy and a linked copy the cost of placing and
    /// solving a sketch, a linked copy also a clone and the renaming of the content of the source (O(objects)).
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let Laid {
            source,
            frame,
            faces,
            motion,
        } = self.laid(ctx)?;
        let name = self.header.name();
        let first = self.own_references();
        let entry = match &self.result {
            SketchResult::Move => {
                let source = source.expect("a move needs its source");
                if let Some(t) = &motion {
                    ctx.state_mut().move_sketch(&source.name, t);
                }
                return Ok(());
            }
            SketchResult::Copy(stored) => {
                let fitted = fitted_copy(stored, name, frame, faces.as_deref()).map_err(FeatureError::Sketch)?;
                solved_entry(ctx, name, &fitted, frame, faces, first)?
            }
            SketchResult::Link => {
                let source = source.expect("a linked copy needs its source");
                let content = linked_content(source, name, faces.as_deref());
                let stored =
                    Sketch::from_content_unanalysed(name.clone(), frame, content).map_err(FeatureError::Sketch)?;
                solved_entry(ctx, name, &stored, frame, faces, first)?
            }
        };
        ctx.state_mut().push_sketch(entry);
        Ok(())
    }

    /// Steps 1 to 3 of [`TransformSketchFeature::regenerate`]: the source, where the result lies after the motion and
    /// the motion.
    ///
    /// # Errors
    /// Those of [`TransformSketchFeature::regenerate`] up to step 3.
    fn laid<'s>(&self, ctx: &mut Regeneration<'s>) -> Result<Laid<'s>, FeatureError> {
        self.motion.check()?;
        let Placed {
            source,
            frame: placed,
            faces,
        } = self.placed(ctx)?;
        let motion = match self.motion.moves_nothing() {
            true => None,
            false => Some(self.motion.transform(&self.motion_frame(ctx, &placed)?)),
        };
        if faces.is_some() && motion.is_some() {
            return Err(FeatureError::Parameter(ParameterError::SketchOnFaces {
                sketch: self.source.name().clone(),
            }));
        }
        let frame = motion.as_ref().map_or(placed, |t| placed.transformed(t).right_handed());
        Ok(Laid {
            source,
            frame,
            faces,
            motion,
        })
    }

    /// The sketch of the copy placed where the regeneration in `ctx` lays it, not solved, with the Faces laid flat that
    /// place it (none in a plane and in space): what the sketcher opens when the feature was not computed.
    ///
    /// # Preconditions
    /// The feature makes a copy.
    ///
    /// # Errors
    /// Those of [`TransformSketchFeature::regenerate`] up to step 3; [`FeatureError::Sketch`] for a copy that does
    /// not build where it lies.
    ///
    /// # Cost
    /// Steps 1 to 3 and a clone of the sketch with its points carried to where it lies.
    pub(crate) fn copy_placed(
        &self,
        ctx: &mut Regeneration<'_>,
    ) -> Result<(Sketch, Option<Arc<SurfacePlacement>>), FeatureError> {
        let stored = self.copy().expect("only a copy has a sketch of its own");
        let Laid { frame, faces, .. } = self.laid(ctx)?;
        let fitted = fitted_copy(stored, self.header.name(), frame, faces.as_deref()).map_err(FeatureError::Sketch)?;
        Ok((placed_sketch(&fitted, frame, faces.as_ref()), faces))
    }

    /// Where the handles of the motion stand in `ctx`'s input ([`crate::Feature::manipulator`]): the motion frame M
    /// with its origin moved by the shift, o + t, which the turn keeps. A drag along an axis of it is a change of that
    /// component of the shift, a turn about one of its axes through its origin a change of the angle about that axis.
    /// None where the result lies on Faces, which place it: nothing there moves.
    ///
    /// # Errors
    /// Those of steps 1 and 2 of [`TransformSketchFeature::regenerate`] and of resolving the origin;
    /// [`ParameterError::MotionUndetermined`] for numbers that are not finite.
    ///
    /// # Cost
    /// The resolutions and the placement.
    pub fn manipulator(&self, ctx: &mut Regeneration<'_>) -> Result<Option<Frame>, FeatureError> {
        self.motion.check()?;
        let placed = self.placed(ctx)?;
        if placed.faces.is_some() {
            return Ok(None);
        }
        let frame = self.motion_frame(ctx, &placed.frame)?;
        Ok(Some(frame.transformed(&Transform::from_translation(
            frame.global_vector(self.motion.shift),
        ))))
    }
}

/// Where the result of a Transform Sketch lies before the motion: steps 1 and 2 of
/// [`TransformSketchFeature::regenerate`].
struct Placed<'s> {
    /// The source in the input, where the feature needs it.
    source: Option<&'s SketchEntry>,
    /// The frame F₀ of the result before the motion.
    frame: Frame,
    /// The Faces laid flat that place the result; none in a plane and in space.
    faces: Option<Arc<SurfacePlacement>>,
}

/// Where the result of a Transform Sketch lies: steps 1 to 3 of [`TransformSketchFeature::regenerate`].
struct Laid<'s> {
    /// The source in the input, where the feature needs it.
    source: Option<&'s SketchEntry>,
    /// The frame of the result after the motion, right-handed.
    frame: Frame,
    /// The Faces laid flat that place the result; none in a plane and in space.
    faces: Option<Arc<SurfacePlacement>>,
    /// The motion; none where the numbers move nothing.
    motion: Option<Transform>,
}

/// The sketch of a new copy of the sketch `source` named `name`: what the source keeps of itself
/// ([`Sketch::copy_content`]), named after the copy, built in the frame of the source with its analysis. Where it
/// lies is decided when its feature regenerates ([`fitted_copy`]).
///
/// # Errors
/// [`SketchError`] if the content does not build.
///
/// # Cost
/// That of [`Sketch::copy_content`], the renaming (O(objects)) and the build of the sketch with its analysis.
pub fn copy_of(source: &SketchEntry, name: &Name) -> Result<Sketch, SketchError> {
    let (content, _) = source.sketch.copy_content();
    Sketch::from_content(
        name.clone(),
        *source.sketch.frame(),
        content.renamed(&source.name, name),
    )
}

/// What a copy of the sketch `source` does not keep of it as it is, for the user to confirm before it is made: for
/// a copy everything [`Sketch::copy_content`] lets go of; for a linked one only what belongs to the Faces of a Surface
/// Sketch (its boundary, its relations across turns), since a linked copy takes the geometry its source's derivations
/// yield at every regeneration.
///
/// # Cost
/// That of [`Sketch::copy_content`].
pub fn copy_losses(source: &SketchEntry, link: bool) -> Vec<CopyLoss> {
    let (_, lost) = source.sketch.copy_content();
    lost.into_iter()
        .filter(|loss| !(link && matches!(loss, CopyLoss::Held { .. })))
        .collect()
}

/// The stored sketch of a copy named `name`, as it lies: with the boundary of the Faces `faces` where it lies on
/// Faces and has none yet ([`SketchContent::on_faces`]), taken off its Faces where it lies in a plane and has a
/// boundary ([`Sketch::off_faces`]: its derivations stay live), else as it is.
///
/// # Errors
/// [`SketchError`] if the content laid on the Faces does not build.
///
/// # Cost
/// O(1) where the sketch fits; otherwise the content, its fitting and the build of the sketch.
fn fitted_copy<'s>(
    stored: &'s Sketch,
    name: &Name,
    frame: Frame,
    faces: Option<&SurfacePlacement>,
) -> Result<Cow<'s, Sketch>, SketchError> {
    match (faces, stored.boundary()) {
        (None, None) | (Some(_), Some(_)) => Ok(Cow::Borrowed(stored)),
        (Some(faces), None) => {
            let content = stored.content().on_faces(name, faces.turns().motion());
            Ok(Cow::Owned(Sketch::from_content(name.clone(), frame, content)?))
        }
        (None, Some(_)) => Ok(Cow::Owned(stored.off_faces().0)),
    }
}

/// What a linked copy named `name` takes of its source `source`: what the source keeps of itself, named after `name`,
/// on the Faces `faces` with their boundary where it lies on Faces.
fn linked_content(source: &SketchEntry, name: &Name, faces: Option<&SurfacePlacement>) -> SketchContent {
    let (content, _) = source.sketch.copy_content();
    let content = content.renamed(&source.name, name);
    match faces {
        None => content,
        Some(faces) => content.on_faces(name, faces.turns().motion()),
    }
}

/// The references of the Faces the sketch named `name` lies on, as the feature among `features` that placed it has
/// them: a Surface Sketch its Faces; a copy or a linked copy on Faces its Faces, and one where its source lies those
/// of its source, followed back. None where no feature of `features` placed a sketch of that name on Faces.
///
/// # Cost
/// O(features) per copy followed back.
pub(crate) fn faces_placing<'f>(features: &'f [Feature], name: &Name) -> Option<&'f [Reference]> {
    // A feature refers only to the features before it: each step looks before the last, so the walk ends.
    let mut before = features.len();
    let mut name = name;
    loop {
        let at = features[..before].iter().position(|feature| feature.name() == name)?;
        match &features[at] {
            Feature::Sketch(f) => {
                return match f.placement() {
                    SketchPlacement::Faces { faces, .. } => Some(faces),
                    SketchPlacement::Plane { .. } | SketchPlacement::Space => None,
                };
            }
            Feature::TransformSketch(f) if f.makes_sketch() => match f.placement() {
                TransformPlacement::Faces { faces, .. } => return Some(faces),
                TransformPlacement::Source => name = f.source().name(),
                TransformPlacement::Plane { .. } | TransformPlacement::Space => return None,
            },
            _ => return None,
        }
        before = at;
    }
}
