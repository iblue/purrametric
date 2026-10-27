//! The sketch feature: places a sketch in a plane, solves it and puts it with its regions into the state. Editing the
//! sketch (entities, constraints, dragging) belongs to the sketch itself; the feature only decides where it lies and
//! solves it when it regenerates.

use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_geometry::{Frame, Surface};
use pm_naming::{EntityKind, Name, Reference};
use pm_numerics::{LINEAR_RESOLUTION, Transform, Vec2, Vec3};
use pm_oriented_geometry::prelude::*;
use pm_sketch::{Derived, Sketch};

use crate::error::{FeatureError, ParameterError};
use crate::feature::FeatureHeader;
use crate::reference::{Located, Need, ReferenceError, Resolution};
use crate::regeneration::{Regeneration, resolve_parameter};
use crate::state::{SketchEntry, State};

/// One of the three base planes through the origin of the world.
///
/// The base planes are values, not objects: they never change and need neither a reference nor a name. Their frames
/// follow from the same rule as those of a face ([`BasePlane::frame`]); the axes below are its result, not a second
/// case.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum BasePlane {
    /// Normal Z, x = X, y = Y.
    Top,
    /// Normal −Y, x = X, y = Z.
    Front,
    /// Normal X, x = Y, y = Z.
    Right,
}

impl BasePlane {
    /// The normal of the plane, seen from the side the sketch looks from.
    pub fn normal(self) -> Vec3 {
        match self {
            BasePlane::Top => Vec3::Z,
            BasePlane::Front => -Vec3::Y,
            BasePlane::Right => Vec3::X,
        }
    }

    /// The frame of a sketch on this plane, with the normal reversed if `flip`, by the rule of [`sketch_frame`].
    /// "Parallel to Z" is decided exactly here, because the normals of the base planes are exact.
    pub fn frame(self, flip: bool) -> Frame {
        let normal = if flip { -self.normal() } else { self.normal() };
        sketch_frame(normal, Vec3::ZERO, normal.cross(Vec3::Z) == Vec3::ZERO)
    }
}

/// The frame of a sketch on the plane with the unit normal `normal` through `point`:
///
/// 1. **Origin:** the projection of the origin of the world onto the plane, (q · n) · n.
/// 2. **x axis:** if `parallel_to_z`, the projection of X onto the plane; otherwise Z × n, the horizontal direction in
///    the plane.
/// 3. **Frame:** right-handed with y = n × x.
///
/// Why, as e.g. Onshape does it too: the frame depends only on the plane, not on where a face lies in it or how its
/// surface is parametrized. If a face moves within its plane because a dimension changes, the sketch stays, and a
/// hole dimensioned to the origin stays where it was. Rejected: the frame of the plane of the face, which depends on
/// how the plane arose (for a side face on the start and direction of a line in the sketch below; drawn the other
/// way round, the sketch would turn on the face).
///
/// The price: the x axis switches at the threshold between parallel and tilted; only a face whose tilt crosses the
/// threshold turns its sketch.
///
/// # Preconditions
/// `normal` has length 1.
fn sketch_frame(normal: Vec3, point: Vec3, parallel_to_z: bool) -> Frame {
    let origin = normal * point.dot(normal);
    let x = if parallel_to_z { Vec3::X } else { Vec3::Z.cross(normal) };
    Frame::new(origin, normal, x).expect("the x axis of a sketch is not parallel to its normal")
}

/// Where a sketch lies.
#[derive(Clone, Debug, PartialEq)]
pub enum SketchPlacement {
    /// One of the base planes through the origin of the world.
    Base(BasePlane),
    /// A planar face, resolved with [`Need::One`]; pieces of a split face share their plane.
    OnFace(Reference),
}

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
    placement: SketchPlacement,
    flip: bool,
    sketch: Arc<Sketch>,
}

impl SketchFeature {
    /// A sketch feature named `name` (e.g. Sketch 1, drawn with [`crate::Part::new_feature_name`]), not suppressed
    /// and shown. `flip` reverses the normal: the sketch looks at its plane from the other side.
    ///
    /// # Preconditions
    /// `sketch` is named `name`.
    pub fn new(name: Name, placement: SketchPlacement, flip: bool, sketch: Sketch) -> SketchFeature {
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
    pub fn placement(&self) -> &SketchPlacement {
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

    /// The references: the face for [`SketchPlacement::OnFace`], then the sources of the derivations of the sketch
    /// ([`Sketch::sources`]).
    pub fn references(&self) -> Vec<&Reference> {
        let placement = match &self.placement {
            SketchPlacement::Base(_) => None,
            SketchPlacement::OnFace(face) => Some(face),
        };
        placement.into_iter().chain(self.sketch.sources()).collect()
    }

    /// Replaces reference number `index` in the order of [`SketchFeature::references`], when it is refreshed.
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub fn set_reference(&mut self, index: usize, reference: Reference) {
        let source = match &mut self.placement {
            SketchPlacement::OnFace(face) if index == 0 => {
                *face = reference;
                return;
            }
            SketchPlacement::OnFace(_) => index - 1,
            SketchPlacement::Base(_) => index,
        };
        Arc::make_mut(&mut self.sketch).set_source(source, reference);
    }

    /// Regenerates the sketch:
    ///
    /// 1. **Plane:** for a face, the reference resolved with [`Need::One`]; a face whose surface is no plane is
    ///    [`ParameterError::NotPlanarFace`].
    /// 2. **Frame** by the rule of the base planes, with the normal of the face out of the material (reversed with
    ///    `flip`); parallel to Z by the rule for directions: |Z × n| times the diagonal of the box of the face at most
    ///    the linear resolution.
    /// 3. **Derivations** (a gap the plain steps leave): every source resolved with [`Need::Many`] in the input, and
    ///    what each derivation yields from its hits in the plane of the frame ([`State::derived`]).
    /// 4. **Solve** from the stored state, in that frame, with the derivations brought up to date
    ///    ([`Sketch::with_derived`]).
    /// 5. **Regions** of the solved sketch.
    /// 6. **State:** the sketch with its regions joins the sketches of the state; the world does not change.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for the face or a source, with [`crate::ReferenceError::WrongKind`] for a source a
    /// derivation does not take; [`ParameterError::NotPlanarFace`]; [`ParameterError::SilhouetteUnsupported`];
    /// [`FeatureError::Sketch`] with `NotOffsettable` for an offset that degenerates, with `Lost` for what the
    /// derivations no longer yield although the sketch uses it,
    /// `NotConverged` or `Overconstrained` from solving, or the error of the regions.
    ///
    /// # Cost
    /// The derivations (a resolution per source, a projection per curve), the solve, the regions, and a box of the
    /// face for the threshold of step 2, O(lanes of the face).
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let frame = match &self.placement {
            SketchPlacement::Base(plane) => plane.frame(self.flip),
            SketchPlacement::OnFace(_) => {
                let resolution = ctx.resolve(0, EntityKind::Face, Need::One)?;
                self.face_frame(ctx.input(), &resolution)?
            }
        };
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
        let mut index = usize::from(matches!(self.placement, SketchPlacement::OnFace(_)));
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

    /// The frame the sketch lies in on `input`, the state before the feature: that of its base plane, or that on the
    /// planar face of its placement (steps 1 and 2 of [`SketchFeature::regenerate`]). Fills a gap: the application
    /// opens a sketch whose regeneration failed in this frame, so that the user can repair it (e.g. a derivation whose
    /// source was lost), although the failed feature placed no sketch in a state.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] with index 0 if the face cannot be resolved with [`Need::One`] or the reference is
    /// of another kind ([`ReferenceError::WrongKind`]); [`ParameterError::NotPlanarFace`].
    ///
    /// # Cost
    /// For a face its resolution and a box of it, O(lanes of the face); O(1) for a base plane.
    pub fn frame(&self, input: &State) -> Result<Frame, FeatureError> {
        match &self.placement {
            SketchPlacement::Base(plane) => Ok(plane.frame(self.flip)),
            SketchPlacement::OnFace(face) => {
                let resolution = resolve_parameter(face, 0, EntityKind::Face, input, Need::One)?;
                self.face_frame(input, &resolution)
            }
        }
    }

    /// The frame on the planar face the placement resolved to in `input`.
    ///
    /// # Preconditions
    /// `resolution` is that of the face of the placement in `input`.
    fn face_frame(&self, input: &State, resolution: &Resolution) -> Result<Frame, FeatureError> {
        let Located::Face(f) = resolution.hits[0] else {
            panic!("a reference to a face resolves to faces");
        };
        let face = input.world().face(f);
        let Surface::Plane(plane) = face.surface() else {
            return Err(FeatureError::Parameter(ParameterError::NotPlanarFace {
                face: face.name().clone(),
            }));
        };
        let normal = face.normal(Vec2::ZERO);
        let normal = if self.flip { -normal } else { normal };
        let extent = face.bounding_box(&Transform::IDENTITY).diagonal();
        let parallel = normal.is_parallel_within(Vec3::Z, extent, LINEAR_RESOLUTION);
        Ok(sketch_frame(normal, plane.frame().origin(), parallel))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn axes(frame: &Frame) -> (Vec3, Vec3, Vec3) {
        (frame.x(), frame.y(), frame.z())
    }

    #[test]
    fn the_rule_gives_the_axes_of_the_base_planes() {
        assert_eq!(axes(&BasePlane::Top.frame(false)), (Vec3::X, Vec3::Y, Vec3::Z));
        assert_eq!(axes(&BasePlane::Front.frame(false)), (Vec3::X, Vec3::Z, -Vec3::Y));
        assert_eq!(axes(&BasePlane::Right.frame(false)), (Vec3::Y, Vec3::Z, Vec3::X));
        for plane in [BasePlane::Top, BasePlane::Front, BasePlane::Right] {
            assert_eq!(plane.frame(false).origin(), Vec3::ZERO);
        }
    }

    #[test]
    fn flipping_reverses_the_normal_and_keeps_the_frame_right_handed() {
        for plane in [BasePlane::Top, BasePlane::Front, BasePlane::Right] {
            let frame = plane.frame(true);
            assert_eq!(frame.z(), -plane.normal());
            assert!(!frame.is_mirrored());
        }
        assert_eq!(axes(&BasePlane::Top.frame(true)), (Vec3::X, -Vec3::Y, -Vec3::Z));
    }

    #[test]
    fn the_origin_is_the_projection_of_the_world_origin() {
        let frame = sketch_frame(Vec3::Z, Vec3::new(3.0, 4.0, 5.0), true);
        assert_eq!(frame.origin(), Vec3::new(0.0, 0.0, 5.0));
        assert_eq!(frame.x(), Vec3::X);
    }

    #[test]
    fn a_tilted_plane_takes_the_horizontal_direction() {
        let normal = Vec3::new(0.0, -1.0, 1.0).normalized().expect("not zero");
        let frame = sketch_frame(normal, Vec3::ZERO, false);
        assert_eq!(frame.x(), Vec3::X);
        assert!(frame.x().dot(Vec3::Z).abs() <= LINEAR_RESOLUTION);
    }
}
