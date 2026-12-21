//! The extrude feature: the profile of a planar sketch extruded along the normal of its plane or along a direction an
//! object gives, oblique to the plane. As a solid, the chosen regions give one tool body per profile, which becomes a
//! body of its own or is united with, subtracted from or intersected with the bodies of a scope ([`ToolOperation`]); as
//! a surface, the contours of the chosen regions and curves give sheets ([`ProfileResult`]). The extrusion starts in
//! the plane of the sketch or in a plane parallel to it ([`ExtrudeStart`]). A side ends at a length, or for a solid
//! where the profile meets an object, moved by an offset ([`EndCondition`]); a side of a solid along the normal may
//! taper ([`Draft`]).

use std::cmp::Ordering;
use std::f64::consts::{FRAC_PI_2, PI};

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{Orientation, PlanarPiece};
use pm_geometry::{
    Curve, CurveEval, CurvePart, CurvesPlane, DomainLimit, Frame, Line, PCurveEval, Plane, Sphere, Surface, SurfaceEval,
};
use pm_naming::{EntityKind, Name, NameBody, Reference, Token};
use pm_numerics::{
    Box2, Box3, Comparison, LINEAR_RESOLUTION, MAX_LOCAL_TOL, Transform, Vec2, Vec3, asin, classify, compare_exact,
    compare_parameters, compare_with_tolerance, larger_exact, larger_tolerance, smaller_exact, tan,
};
use pm_operations::prelude::*;
use pm_operations::{BoolOp, BooleanError, ThickenCell, ThickenError, enclosed_area};
use pm_oriented_geometry::prelude::*;
use pm_sketch::{SketchContour, SketchError, SketchProfile, SketchSegment, SketchSpace};
use pm_topology::{BodyId, BodyKind, FaceId, Facing, World};

use crate::axis_choice::AxisChoice;
use crate::error::{FeatureError, OperationError, OperationFailure, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::offset_surface::skin_objects;
use crate::parameter::{FeatureParameter, NumberSlot, OfTwo, ParameterGeometry, ParameterLocation};
use crate::plane_choice::{ChosenPlane, PlaneChoice, PointChoice};
use crate::reference::{Located, Need, ReferenceError};
use crate::regeneration::Regeneration;
use crate::sketch_feature::faces_in_input;
use crate::state::State;
use crate::surface_regions::PiecesUnderRegions;
use crate::tool::{
    CoursePlane, CurveSource, OnFaces, ProfileNames, ProfileResult, SideFaces, SpaceContour, SurfaceProfile,
    THROUGH_ALL_MARGIN, Tool, ToolMotion, ToolOperation, bodies_box, course_plane, marker, named_copy, outside_solids,
    prism, profile_box, profile_center, resolve_profile, resolve_surface_profile, swept_tool,
};

/// Where one side of an extrusion ends: at a length, at an object, or through every body.
#[derive(Clone, Debug, PartialEq)]
pub enum EndCondition {
    /// At this distance from the start plane along the direction of the side, in mm, above 0.
    Blind(f64),
    /// At `object`, moved by `offset` along the side towards the start (beyond the object where it is negative): the
    /// side ends at the moved object by the same rule as at the object itself, which it is for an offset of 0.
    UpTo {
        /// The object the side goes up to.
        object: EndObject,
        /// How far the end lies before the object, in mm along the direction of the side; finite.
        offset: f64,
    },
    /// Through every body the extrusion can reach: at the plane parallel to the sketch at the distance of the diagonal
    /// of the box of every body of the state before the feature and the regions of the feature, plus
    /// [`THROUGH_ALL_MARGIN`], along the direction of the side. The length is derived at every regeneration and never
    /// stored, so that it follows the part.
    ///
    /// A side that finds nothing to go through (the bodies lie behind the sketch or in its plane) has no length: alone
    /// the extrusion fails, beside another side the side ends at the sketch.
    ///
    /// Through all on both sides stands for a symmetric extrusion through all as well: the end of a side through all
    /// is no dimension of the design, so making the shorter side as long as the longer one would change no cut or
    /// intersection, and `Symmetric` stays a total length.
    ThroughAll,
}

/// The object an end of a side goes up to ([`EndCondition::UpTo`]).
#[derive(Clone, Debug, PartialEq)]
pub enum EndObject {
    /// The plane through the vertex or the point of a sketch ([`PointChoice::KINDS`], resolved with [`Need::One`])
    /// parallel to the sketch.
    Vertex(Reference),
    /// The surface of a face, a base plane or a construction plane ([`PlaneChoice`], resolved with [`Need::One`]),
    /// extended as far as the profile needs: along every line from the profile in the direction of the side, the
    /// first point beyond the sketch where it crosses the surface, entering or leaving, so that a cut from the plane
    /// through the axis of a cylinder ends where it leaves the cylinder. A plane parallel to the sketch ends the side at
    /// its distance, as a vertex does; a tilted plane or a curved surface ends it in a cap on the surface. A plane must
    /// lie ahead of the whole profile on the side. The face need not be planar here; [`PlaneChoice`] asks for a planar
    /// face only where a plane is needed ([`PlaneChoice::chosen`]).
    Face(PlaneChoice),
    /// The faces of the bodies of the part the profile meets next, solids and sheets: along each line from the
    /// profile in the direction of the side, the first face it crosses beyond the sketch. A sketch on a face of a
    /// solid starts inside the material on the side into it, and the side ends where it leaves the material; a sketch
    /// outside ends where it enters a solid or meets a sheet. Every body of the state before the feature counts,
    /// whichever the operation changes, as CADFS counts the next body of the whole part. Where part of
    /// the profile meets no face, a new body or a union has no end there and fails; a cut or an intersection goes on
    /// where the profile meets one, since beside the part there is no material to change. A sheet ends the side only
    /// where it reaches across the whole piece of the tool it meets: beside its rim the tool has no end.
    Next,
    /// The faces of one body the profile meets next, a solid or a sheet, as [`EndObject::Next`] with only this body,
    /// resolved with [`Need::Many`] (the pieces of a body split later count together).
    Body(Reference),
}

impl EndObject {
    /// The reference of the object: the vertex, the face or construction plane, the body; none for the next body
    /// and a base plane.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{BasePlane, EndObject, PlaneChoice};
    ///
    /// // Neither the next body nor a base plane is an object of the part to refer to.
    /// assert!(EndObject::Next.reference().is_none());
    /// assert!(EndObject::Face(PlaneChoice::Base(BasePlane::Top)).reference().is_none());
    /// ```
    pub fn reference(&self) -> Option<&Reference> {
        match self {
            EndObject::Vertex(reference) | EndObject::Body(reference) => Some(reference),
            EndObject::Face(choice) => choice.reference(),
            EndObject::Next => None,
        }
    }

    /// The reference of the object to write, when it is refreshed; none where [`EndObject::reference`] has none.
    fn reference_mut(&mut self) -> Option<&mut Reference> {
        match self {
            EndObject::Vertex(reference) | EndObject::Body(reference) => Some(reference),
            EndObject::Face(choice) => choice.reference_mut(),
            EndObject::Next => None,
        }
    }
}

impl EndCondition {
    /// The end at `object` itself, without an offset.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{EndCondition, EndObject};
    ///
    /// assert_eq!(EndCondition::up_to(EndObject::Next), EndCondition::UpTo { object: EndObject::Next, offset: 0.0 });
    /// ```
    pub fn up_to(object: EndObject) -> EndCondition {
        EndCondition::UpTo { object, offset: 0.0 }
    }

    /// The reference of the end: that of its object ([`EndObject::reference`]); none for a blind end and one through
    /// all.
    ///
    /// # Returns
    /// The reference the feature resolves for the end, in the order of [`ExtrudeFeature::references`].
    ///
    /// # Examples
    /// ```
    /// use pm_features::{BasePlane, EndCondition, EndObject, PlaneChoice};
    ///
    /// assert!(EndCondition::up_to(EndObject::Next).reference().is_none());
    /// assert!(EndCondition::up_to(EndObject::Face(PlaneChoice::Base(BasePlane::Top))).reference().is_none());
    /// assert!(EndCondition::ThroughAll.reference().is_none());
    /// ```
    pub fn reference(&self) -> Option<&Reference> {
        match self {
            EndCondition::UpTo { object, .. } => object.reference(),
            EndCondition::Blind(_) | EndCondition::ThroughAll => None,
        }
    }

    /// The reference of the end to write, when it is refreshed; none where [`EndCondition::reference`] has none.
    fn reference_mut(&mut self) -> Option<&mut Reference> {
        match self {
            EndCondition::UpTo { object, .. } => object.reference_mut(),
            EndCondition::Blind(_) | EndCondition::ThroughAll => None,
        }
    }

    /// True for a blind end: the only end whose length the user gives, so the only one with a location to drag it.
    fn is_blind(&self) -> bool {
        matches!(self, EndCondition::Blind(_))
    }
}

/// How far an extrusion goes.
#[derive(Clone, Debug, PartialEq)]
pub enum ExtrudeExtent {
    /// From the sketch in the direction of the normal (against it with `flip`).
    OneSide(EndCondition),
    /// `first` in the direction, `second` in the opposite direction.
    TwoSides {
        /// The end in the direction.
        first: EndCondition,
        /// The end in the opposite direction.
        second: EndCondition,
    },
    /// The total length in mm, half of it on each side of the sketch.
    Symmetric(f64),
}

/// Where an extrusion starts: the plane its profile is moved into before it is extruded. Every length, every end and
/// the cap at the start are measured from there, as if the sketch lay in that plane.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ExtrudeStart {
    /// In the plane of the sketch.
    Sketch,
    /// In the plane parallel to the sketch at this distance in mm along the direction of the extrusion (the normal of
    /// the sketch, reversed with `flip`), behind the sketch where it is negative. A reversed extrusion starts on the
    /// other side of the sketch: the whole extrusion is reversed.
    Offset(f64),
}

impl ExtrudeStart {
    /// The distance of the start plane from the plane of the sketch along the direction of the extrusion: 0 at the
    /// sketch.
    ///
    /// # Examples
    /// ```
    /// use pm_features::ExtrudeStart;
    ///
    /// assert_eq!(ExtrudeStart::Sketch.distance(), 0.0);
    /// assert_eq!(ExtrudeStart::Offset(-2.5).distance(), -2.5);
    /// ```
    pub fn distance(self) -> f64 {
        match self {
            ExtrudeStart::Sketch => 0.0,
            ExtrudeStart::Offset(distance) => distance,
        }
    }
}

/// The draft of one side of an extrusion: as the side goes away from the start plane, the boundary of the profile moves in
/// its plane, perpendicular to itself, by the distance times the tangent of `angle`, away from the regions (outward)
/// or into them (inward). A corner stays a corner and a tangential join tangential; the side face of a line is a tilted
/// plane, that of an arc or a circle a cone ([`pm_operations::OperationsWorld::extrude_drafted`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Draft {
    /// The angle between the side faces and the direction of the extrusion, in rad: in (0, π/2) for a valid draft.
    pub angle: f64,
    /// True if the profile grows with the distance, false if it shrinks.
    pub outward: bool,
}

impl Draft {
    /// How far the boundary moves outward per unit of distance from the start plane: tan(angle), negative inward.
    ///
    /// # Preconditions
    /// The angle is finite; this is checked when the feature regenerates, as the lengths are.
    ///
    /// # Errors
    /// [`ParameterError::DraftAngleOutOfRange`] for an angle outside (0, π/2), both ends excluded: at 0 there is no
    /// draft, and at a right angle the side would lie in the start plane.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{Draft, ParameterError};
    ///
    /// let inward = Draft { angle: std::f64::consts::FRAC_PI_4, outward: false };
    /// assert!((inward.taper().expect("a valid angle") + 1.0).abs() < 1e-12);
    /// let flat = Draft { angle: 0.0, outward: true };
    /// assert_eq!(flat.taper(), Err(ParameterError::DraftAngleOutOfRange { angle: 0.0 }));
    /// ```
    pub fn taper(self) -> Result<f64, ParameterError> {
        let angle = self.angle;
        assert!(
            angle.is_finite(),
            "the draft angle of an extrusion is finite, got {angle}"
        );
        ParameterError::check_draft_angle(angle)?;
        let rate = tan(angle);
        Ok(if self.outward { rate } else { -rate })
    }
}

/// How far the boundary of the profile moves outward per unit of distance on each side of the start plane, as the
/// drafts of the sides give it ([`Draft::taper`]); none on a side without a draft.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Tapers {
    /// The side along the direction n.
    along: Option<f64>,
    /// The side against it.
    against: Option<f64>,
}

impl Tapers {
    /// True if no side has a draft.
    fn straight(&self) -> bool {
        self.along.is_none() && self.against.is_none()
    }

    /// The taper of `side`.
    fn of(&self, side: Side) -> Option<f64> {
        match side {
            Side::Along => self.along,
            Side::Against => self.against,
        }
    }
}

/// The profile of a planar sketch extruded along a direction out of its plane: its normal, or the direction an object
/// gives ([`ExtrudeFeature::with_direction`]).
///
/// Lengths are finished numbers: expressions with variables of the part are evaluated by the application before it
/// regenerates the feature.
///
/// Invariant: at least one reference of the profile, established by [`ExtrudeFeature::new`]; a second draft only with
/// two sides, established by [`ExtrudeFeature::with_drafts`].
#[derive(Clone, Debug, PartialEq)]
pub struct ExtrudeFeature {
    header: FeatureHeader,
    profile: Vec<Reference>,
    extent: ExtrudeExtent,
    flip: bool,
    result: ProfileResult,
    start: ExtrudeStart,
    draft: Option<Draft>,
    second_draft: Option<Draft>,
    direction: Option<AxisChoice>,
}

impl ExtrudeFeature {
    /// An extrusion named `name` (e.g. Extrude 1, drawn with [`crate::Part::new_feature_name`]), not suppressed, from
    /// the plane of the sketch ([`ExtrudeFeature::with_start`] moves the start), without drafts
    /// ([`ExtrudeFeature::with_drafts`]), along the normal of the sketch ([`ExtrudeFeature::with_direction`] turns it).
    /// `flip` extrudes against the normal of the sketch instead of along it.
    ///
    /// `profile` holds the references to the regions and, for a surface, to the curves ([`ProfileResult`]).
    ///
    /// # Preconditions
    /// At least one reference of the profile. Every length is finite; this is checked when the feature regenerates,
    /// so that a violation is a bug caught at the boundary of the feature.
    pub fn new(
        name: Name,
        profile: Vec<Reference>,
        extent: ExtrudeExtent,
        flip: bool,
        result: ProfileResult,
    ) -> ExtrudeFeature {
        assert!(
            !profile.is_empty(),
            "an extrusion extrudes at least one region or curve"
        );
        ExtrudeFeature {
            header: FeatureHeader::new(name),
            profile,
            extent,
            flip,
            result,
            start: ExtrudeStart::Sketch,
            draft: None,
            second_draft: None,
            direction: None,
        }
    }

    /// The same extrusion starting at `start`.
    ///
    /// # Preconditions
    /// The distance of an offset is finite; this is checked when the feature regenerates, as the lengths are.
    pub fn with_start(self, start: ExtrudeStart) -> ExtrudeFeature {
        ExtrudeFeature { start, ..self }
    }

    /// The same extrusion with the drafts of its sides: `draft` for the side along the direction (the one side, the
    /// first of two, both halves of a symmetric extent), `second_draft` for the second of two sides; none for a side
    /// without a draft.
    ///
    /// # Preconditions
    /// `second_draft` only for an extent of two sides. The angles are finite; this is checked when the feature
    /// regenerates.
    pub fn with_drafts(self, draft: Option<Draft>, second_draft: Option<Draft>) -> ExtrudeFeature {
        assert!(
            second_draft.is_none() || matches!(self.extent, ExtrudeExtent::TwoSides { .. }),
            "only an extrusion of two sides has a second draft"
        );
        ExtrudeFeature {
            draft,
            second_draft,
            ..self
        }
    }

    /// The same extrusion along the direction `direction` gives (see [`ExtrudeFeature::direction`]); none for the
    /// normal of the sketch.
    pub fn with_direction(self, direction: Option<AxisChoice>) -> ExtrudeFeature {
        ExtrudeFeature { direction, ..self }
    }

    /// The name and whether the feature is suppressed.
    pub fn header(&self) -> &FeatureHeader {
        &self.header
    }

    /// The header, to suppress the feature or bring it back.
    pub(crate) fn header_mut(&mut self) -> &mut FeatureHeader {
        &mut self.header
    }

    /// The numbers the extrusion has as it is, to read or write, in this order: the length of a blind end
    /// ([`FeatureParameter::Extent`] of one side or a symmetric extent, [`FeatureParameter::First`] and
    /// [`FeatureParameter::Second`] of two sides) or the offset of an end up to an object, per side; the offset of the
    /// start; the angles of the drafts; the thicknesses of a wall ([`crate::ThinWall`]).
    pub(crate) fn numbers(&mut self) -> Vec<(FeatureParameter, NumberSlot<'_>)> {
        fn end<'f>(
            numbers: &mut Vec<(FeatureParameter, NumberSlot<'f>)>,
            end: &'f mut EndCondition,
            blind: FeatureParameter,
            which: OfTwo,
        ) {
            match end {
                EndCondition::Blind(length) => numbers.push((blind, NumberSlot::length(length))),
                EndCondition::UpTo { offset, .. } => {
                    numbers.push((FeatureParameter::EndOffset(which), NumberSlot::length(offset)));
                }
                EndCondition::ThroughAll => {}
            }
        }
        let ExtrudeFeature {
            extent,
            start,
            draft,
            second_draft,
            result,
            ..
        } = self;
        let mut numbers = Vec::new();
        match extent {
            ExtrudeExtent::OneSide(side) => end(&mut numbers, side, FeatureParameter::Extent, OfTwo::First),
            ExtrudeExtent::TwoSides { first, second } => {
                end(&mut numbers, first, FeatureParameter::First, OfTwo::First);
                end(&mut numbers, second, FeatureParameter::Second, OfTwo::Second);
            }
            ExtrudeExtent::Symmetric(length) => numbers.push((FeatureParameter::Extent, NumberSlot::length(length))),
        }
        if let ExtrudeStart::Offset(distance) = start {
            numbers.push((FeatureParameter::StartOffset, NumberSlot::length(distance)));
        }
        if let Some(Draft { angle, .. }) = draft {
            numbers.push((FeatureParameter::Draft, NumberSlot::angle(angle)));
        }
        if let Some(Draft { angle, .. }) = second_draft {
            numbers.push((FeatureParameter::SecondDraft, NumberSlot::angle(angle)));
        }
        if let ProfileResult::Thin { wall, .. } = result {
            numbers.extend(wall.numbers());
        }
        numbers
    }

    /// Takes the extrusion into a mirror image. Where its side is the normal of a sketch, which lies mirrored with the
    /// opposite normal, or the sense of the contours of curves without a plane of a sketch, which the reflection turns
    /// over, the sides are swapped to keep their place relative to the profile: `flip` is reversed. A direction chosen
    /// for curves without a plane of a sketch is an input the reflection takes along with its object: `flip` stays.
    /// Which holds is told by the first reference of the profile as it lies in `state`: an object of a planar sketch
    /// or not (an Edge, a construction curve, an object of a spatial sketch, or a name `state` does not hold, which
    /// fails the copy).
    ///
    /// # Cost
    /// A lookup of a name.
    pub(crate) fn reflect(&mut self, state: &State) {
        let of_planar_sketch = self
            .profile
            .first()
            .and_then(|reference| state.locate(reference.name()))
            .and_then(Located::sketch)
            .is_some_and(|sketch| state.sketch_at(sketch).sketch.space() == SketchSpace::Planar);
        if of_planar_sketch || self.direction.is_none() {
            self.flip = !self.flip;
        }
    }

    /// The references of the profile, each resolved with [`Need::Many`]: to regions, and for a surface also to
    /// curves, entities of the sketch.
    pub fn profile(&self) -> &[Reference] {
        &self.profile
    }

    /// How far the extrusion goes.
    pub fn extent(&self) -> &ExtrudeExtent {
        &self.extent
    }

    /// True if the extrusion goes against the normal of the sketch.
    pub fn flip(&self) -> bool {
        self.flip
    }

    /// What the extrusion builds: solids and what happens to them, or sheets.
    pub fn result(&self) -> &ProfileResult {
        &self.result
    }

    /// Where the extrusion starts.
    pub fn start(&self) -> ExtrudeStart {
        self.start
    }

    /// The draft of the side along the direction: of the one side, of the first of two, of both halves of a symmetric
    /// extent.
    pub fn draft(&self) -> Option<Draft> {
        self.draft
    }

    /// The draft of the second of two sides.
    pub fn second_draft(&self) -> Option<Draft> {
        self.second_draft
    }

    /// The object whose direction the extrusion goes along (step 4 of [`ExtrudeFeature::regenerate`]), resolved with
    /// [`Need::One`] among [`AxisChoice::KINDS`]: the direction it gives ([`AxisChoice::chosen`]) turned to the side of
    /// the normal of the sketch, reversed with `flip`. None for the normal of the sketch itself, the special case of a
    /// direction along it.
    pub fn direction(&self) -> Option<&AxisChoice> {
        self.direction.as_ref()
    }

    /// The tapers of both sides ([`Draft::taper`]): `draft` on the side along n, and against it `second_draft` of two
    /// sides or `draft` of a symmetric extent.
    ///
    /// # Errors
    /// [`ParameterError::DraftAngleOutOfRange`].
    fn tapers(&self) -> Result<Tapers, FeatureError> {
        let taper = |draft: Option<Draft>| draft.map(Draft::taper).transpose().map_err(FeatureError::Parameter);
        let against = match self.extent {
            ExtrudeExtent::OneSide(_) => None,
            ExtrudeExtent::TwoSides { .. } => self.second_draft,
            ExtrudeExtent::Symmetric(_) => self.draft,
        };
        Ok(Tapers {
            along: taper(self.draft)?,
            against: taper(against)?,
        })
    }

    /// The end conditions in the order of the references: `end` or `first`, then `second`.
    fn ends(&self) -> Vec<&EndCondition> {
        match &self.extent {
            ExtrudeExtent::OneSide(end) => vec![end],
            ExtrudeExtent::TwoSides { first, second } => vec![first, second],
            ExtrudeExtent::Symmetric(_) => Vec::new(),
        }
    }

    /// The references in this order: the profile, then the references of the end conditions (the vertex, the face
    /// or construction plane, the body; first `end` or `first`, then `second`), then the object of the direction, then
    /// the scope of a solid.
    pub fn references(&self) -> Vec<&Reference> {
        let ends = self.ends().into_iter().filter_map(EndCondition::reference);
        let direction = self.direction.as_ref().and_then(AxisChoice::reference);
        self.profile
            .iter()
            .chain(ends)
            .chain(direction)
            .chain(self.result.scope())
            .collect()
    }

    /// The index of the first reference of the scope in the order of [`ExtrudeFeature::references`].
    pub(crate) fn first_scope(&self) -> usize {
        self.references().len() - self.result.scope().len()
    }

    /// Replaces reference number `index` in the order of [`ExtrudeFeature::references`], when it is refreshed.
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub fn set_reference(&mut self, index: usize, reference: Reference) {
        *self.references_mut().swap_remove(index) = reference;
    }

    /// The references, writable; the same order as [`ExtrudeFeature::references`].
    fn references_mut(&mut self) -> Vec<&mut Reference> {
        let ends: Vec<&mut EndCondition> = match &mut self.extent {
            ExtrudeExtent::OneSide(end) => vec![end],
            ExtrudeExtent::TwoSides { first, second } => vec![first, second],
            ExtrudeExtent::Symmetric(_) => Vec::new(),
        };
        let ends = ends.into_iter().filter_map(EndCondition::reference_mut);
        let direction = self.direction.as_mut().and_then(AxisChoice::reference_mut);
        self.profile
            .iter_mut()
            .chain(ends)
            .chain(direction)
            .chain(self.result.scope_mut())
            .collect()
    }

    /// Regenerates the extrusion:
    ///
    /// 1. **Profile:** every reference resolved with [`Need::Many`] to regions or, for a surface, to regions or curves;
    ///    all hits must lie in the same sketch. A surface also takes curves of the model, Edges and construction
    ///    curves, not mixed with those of a sketch ([`ExtrudeFeature::sheet_profile`]).
    /// 2. **Scope** of a solid: for `Add`, `Remove` and `Intersect` every reference resolved with [`Need::Many`] to
    ///    bodies, double hits removed, ordered by their names (not by the order of the references: the first is the
    ///    target of a union and keeps its name, which must not depend on the order the user clicked); every body a
    ///    solid.
    /// 3. **Profiles** of a solid: neighbouring regions joined into one profile, their common boundary gone.
    ///    **Contours** of a surface ([`pm_sketch::Sketch::contours`]): the loops of those profiles, and the chosen
    ///    curves chained where they share a point; the Edges chained where they share a Vertex, every construction
    ///    curve a contour of its own. Curves without a plane of a sketch (a spatial sketch, Edges, construction
    ///    curves) give the plane that takes the place of the sketch, its normal on their side
    ///    ([`ExtrudeFeature::curves_frame`]): the plane they lie in, or for curves in no plane with a chosen direction
    ///    the plane across it through their point lowest along the extrusion, which they are read over.
    /// 4. **Direction and start** ([`ExtrudeFeature::course`]): n is the z axis of the sketch, or the direction the
    ///    object of [`ExtrudeFeature::direction`] gives turned to the side of that axis; reversed with `flip`. Every
    ///    length is measured along n, and the caps stay parallel to the sketch: a side of length L ends in the plane
    ///    L · (n · z) above the start plane, z the normal of the sketch on the side of n. The start plane is the plane
    ///    of the sketch moved by the distance of the start along n ([`ExtrudeStart::distance`]), and the profile is
    ///    moved with it: from here on "the sketch" is the profile in the start plane, its frame that of the start plane.
    /// 5. **Ends** of the sides, along n (`OneSide(end)`, the `first` of `TwoSides`) and against it (the `second`),
    ///    each at a length, a plane or bodies ([`side_end`]). The object of an end up to an object is first moved by its
    ///    offset along the side towards the start ([`EndCondition::UpTo`]), then the side ends at it as at the object:
    ///    - **Lengths:** a blind end its length; an end up to a vertex the length along the side to the plane through
    ///      the point of the vertex parallel to the sketch, whose height above the start plane is measured along the
    ///      normal on the side; an end up to a plane parallel to the sketch the length to the plane; an end through
    ///      all the diagonal of the box of every body of the state before the feature and the moved regions, plus
    ///      [`THROUGH_ALL_MARGIN`] (see [`EndCondition::ThroughAll`]).
    ///      Where the far side of the bodies it goes through (those of the scope, for a new body every body) lies
    ///      behind the start plane or in it, the side through all finds nothing to go through: alone it has no
    ///      length, beside another side its length is 0, so that two sides through all go through the part on
    ///      whichever side it lies. `Symmetric(length)` is length / 2 on each side.
    ///    - **A tilted plane** of an end up to a face: it must lie ahead of the whole profile. The tool of the side
    ///      reaches [`THROUGH_ALL_MARGIN`] beyond it where it lies farthest.
    ///    - **Bodies** of an end up to the next body (every body of the state before the feature, solid or sheet) or
    ///      up to a body: the tool of the side reaches [`THROUGH_ALL_MARGIN`] beyond the far side of their box. Without
    ///      a body ahead the side has no end.
    /// 6. **Tools, per profile.** The special case, where both sides end at lengths and neither has a draft: the loops
    ///    carried from the sketch into space and moved by a · n, a planar sheet from them on the moved plane of the
    ///    sketch, the sheet extruded by (b − a) · n ([`swept_tool`]), with a and b the distances of start and end
    ///    along n, a < b. The faces are named `Side(entity)`, `Start(regions)` and `End(regions)`. Otherwise every side
    ///    is a tool of its own from the sketch to its length or reach, along n for the first and from −reach to the
    ///    sketch for the second, so that the caps of both keep their names, and is cut where it ends
    ///    ([`bounded_tools`]): at a plane by a sheet on it, at bodies by their faces, keeping the pieces that touch the
    ///    sketch, without those that meet no face beside others in a cut or an intersection up to next; the pieces of
    ///    both sides are united. A side with a draft is the drafted extrusion of the profile from the sketch along the
    ///    side ([`Draft`], [`drafted_prism`]), its caps named as those of the straight tool. The faces where a side ends
    ///    are named as its cap, `End(regions)` along n and `Start(regions)` against it. The special case gives the same
    ///    as the general one, with one prism instead of a union of two. A draft is built only along the normal of the
    ///    sketch: n parallel to z within the linear resolution over the size of the profile.
    ///    **Sheets** of a surface: both sides must end at lengths, since an end at a plane tilted against the sketch,
    ///    at a curved face or at bodies would have to cut the sheet, and have no draft, since a contour of curves has
    ///    no outside; curves read over their plane also may not end at a Vertex or a Face, which they reach only by
    ///    parts. The contours carried from the sketch into space and moved by a · n, their curves extruded by
    ///    (b − a) · n ([`CurveSource::sheets`]): a sheet per connected piece, each a new body; where a point of a
    ///    contour comes back onto the sheet, it fails. The faces are named `Side(entity)` as those of the solid, the
    ///    edges at the start and the end `StartEdge(entity)` and `EndEdge(entity)`, the edges beside an open contour
    ///    `SideEdge(point)`; those of Edges and construction curves after the Edge and the piece of the curve.
    /// 7. **Result** of a solid by the operation:
    ///    - `NewBody`: every tool is a body of its own.
    ///    - `Add`: one union with the first body of the scope as target and the other bodies and the tools as tools.
    ///      A tool that touches no body of the scope (or only in an edge or a point) stays a body of its own named
    ///      `Body()`: the feature fails, since the user wanted to add material.
    ///    - `Remove`: per body of the scope a subtraction of all tools (copies for every body but the last, because a
    ///      boolean consumes its tools). It fails if no tool shares volume with any body.
    ///    - `Intersect`: per body t of the scope, t ∩ (the union of the tools): t is intersected with every tool on its
    ///      own (with a copy of t for every tool but the last), because one intersection with all tools in turn would
    ///      leave t ∩ T₁ ∩ T₂, nothing for two separate profiles. It fails if nothing remains of a body.
    ///
    /// Several new bodies and same-named faces (twins, e.g. two pieces of one entity, or copies of a tool in several
    /// bodies) are told apart at the end of the feature.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for a reference of the profile (a curve in the profile of a solid is of the wrong
    /// kind), a vertex, a face or plane, a body of an end or of the scope;
    /// [`ParameterError::ProfileFromDifferentSketches`]; [`ParameterError::EmptyScope`]; [`ParameterError::NotSolid`]
    /// for a sheet in the scope; [`FeatureError::Sketch`] if no profile or contour can be
    /// formed; for a surface those of [`resolve_surface_profile`] and [`ExtrudeFeature::curves_frame`]
    /// ([`ParameterError::ProfileOfSketchAndEdges`], [`ParameterError::ProfileBranches`],
    /// [`ParameterError::ProfileAlongPath`], [`ParameterError::ProfileInNoPlane`],
    /// [`ParameterError::ProfileWithoutSide`]); [`ParameterError::EndTrimsSurface`] for a surface with an end that is
    /// no length, or with an end at a Vertex or a Face of curves read over their plane;
    /// [`ParameterError::DraftOnSurface`] for a surface with a draft; [`ParameterError::DraftAngleOutOfRange`];
    /// [`FeatureError::Reference`] for the object of the direction, [`ParameterError::NoDirection`] for one that
    /// gives no direction, [`ParameterError::DirectionInSketchPlane`] for a direction in the plane of the sketch,
    /// [`ParameterError::DraftOblique`] for a draft along a direction oblique to the sketch;
    /// [`ParameterError::LengthNotPositive`] for a blind or symmetric length not above 0;
    /// [`ParameterError::EndOnWrongSide`] for a vertex behind the sketch and [`ParameterError::EndInSketchPlane`] for
    /// one in its plane; [`ParameterError::EndFaceUnsupported`] for an end up to a curved face whose region cannot be
    /// bounded, [`ParameterError::EndPlaneAlongDirection`] for a plane along the direction and
    /// [`ParameterError::EndPlaneNotAhead`] for one not ahead of the profile; [`ParameterError::EndNotReached`] for an
    /// end up to the next body or a body that the profile, or part of it, does not reach, also beside the rim of a
    /// sheet;
    /// [`ParameterError::NoBodyToGoThrough`] for an end through all of a new body in a part without bodies,
    /// [`ParameterError::BodiesBehindSketch`] for one side through all, or two, that find nothing to go through;
    /// [`FeatureError::Operation`] with [`pm_operations::SweepError::TooShort`] if the height lies below the minimum
    /// size, or where a tangent of curves read over their plane runs along the direction, with
    /// [`pm_operations::SweepError::CrossesItself`] where a contour of a surface comes back onto its sheet, with
    /// [`pm_operations::SweepError::DraftCollapses`], [`pm_operations::SweepError::DraftCrosses`] or
    /// [`pm_operations::SweepError::Unsupported`] for a draft that moves an edge to nothing, two edges onto each other,
    /// or an edge without a drafted surface (an ellipse, a spline), or with the error of a boolean; [`ParameterError::NoContact`], [`ParameterError::NothingRemoved`] and
    /// [`ParameterError::NoOverlap`] for an operation without effect. The other failures of the operations a valid
    /// feature cannot cause; they are bugs.
    ///
    /// # Cost
    /// The profiles of the sketch; per end through all a box per face of every body and per segment of the outer loops
    /// of the regions; then per profile segment a transformed curve, a vertex, an edge and a lane of the sheet, and the
    /// extrusion: O(segments) objects. A side up to a tilted plane adds a sheet of one face and a boolean per profile,
    /// a side up to bodies a copy of the tool and of every body whose box meets it and 1 + k booleans per profile for
    /// k such bodies, plus a box of every body of the end; two such sides one union per profile. Then the booleans of
    /// the operation, and for `Remove` with k bodies k − 1 copies of every tool, for `Intersect` with m tools m − 1
    /// copies of every body of the scope.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        if matches!(self.result, ProfileResult::Surface) {
            return self.regenerate_sheets(ctx);
        }
        let profile = self.resolve_profile(ctx)?;
        let targets = self.result.resolve_scope(ctx, self.first_scope())?;
        let entry = ctx.input().sketch_at(profile.sketch);
        if let (Some(_), ProfileResult::Solid(operation)) = (entry.faces(), &self.result) {
            return self.regenerate_on_faces(ctx, &profile, &targets, operation);
        }
        let sketch = *entry.sketch.frame();
        let names = profile.all();
        let course = self.course(ctx, &sketch, |state| {
            profile_box(state, &names, &Transform::IDENTITY).diagonal()
        })?;
        let shift = self.shift(course.direction);
        let frame = sketch.transformed(&shift);
        match &self.result {
            ProfileResult::Solid(operation) | ProfileResult::Thin { operation, .. } => {
                let tapers = self.tapers()?;
                if !tapers.straight() && !course.along_normal {
                    return Err(FeatureError::Parameter(ParameterError::DraftOblique));
                }
                let profiles = self.result.profiles(&entry.sketch, &profile)?;
                let names = self.result.swept_names(&profile);
                let swept = Swept {
                    outline: Outline::Areas(profile.sketch, &profiles),
                    names: &names,
                };
                let sides = self.sides(ctx, &frame, &shift, course, swept, &targets)?;
                let mut tools = Vec::with_capacity(profiles.len());
                let direction = course.direction;
                for profile in &profiles {
                    match sides.lengths() {
                        Some((a, b)) if tapers.straight() => {
                            tools.push(prism(ctx, profile, &frame, direction, (a, b), SideFaces::Merged)?);
                        }
                        _ => tools.extend(bounded_tools(ctx, profile, &frame, course, &sides, &tapers)?),
                    }
                }
                operation.apply(ctx, &targets, &tools)
            }
            ProfileResult::Surface => unreachable!("a surface regenerates its sheets before a profile of areas"),
        }
    }

    /// Regenerates the sheets of a surface (steps 1, 3 to 6 of [`ExtrudeFeature::regenerate`]): the profile with its
    /// plane ([`ExtrudeFeature::sheet_profile`]), the course from that plane, the ends of both sides, which must be
    /// lengths, and the curves moved into the start plane and by the length of the first side behind it, extruded
    /// along the direction into a sheet per contour ([`CurveSource::sheets`]), each a new body. Curves read over the
    /// plane across the direction reach a Vertex or a Face only by parts: an end there trims the sheet.
    ///
    /// # Errors
    /// Those of [`ExtrudeFeature::sheet_profile`], [`ExtrudeFeature::course`] and [`ExtrudeFeature::sides`];
    /// [`ParameterError::DraftOnSurface`]; [`ParameterError::EndTrimsSurface`] for an end that is no length, and for an
    /// end up to a Vertex or a Face of curves read over the plane; those of [`CurveSource::sheets`].
    ///
    /// # Cost
    /// The profile and its plane, the ends, and per piece a vertex and an edge of the profile and the extrusion.
    fn regenerate_sheets(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        if self.draft.is_some() || self.second_draft.is_some() {
            return Err(FeatureError::Parameter(ParameterError::DraftOnSurface));
        }
        let profile = self.sheet_profile(ctx)?;
        let course = self.course(ctx, &profile.frame, |_| profile.size)?;
        let shift = self.shift(course.direction);
        let frame = profile.frame.transformed(&shift);
        let at_object = |end: &&EndCondition| {
            matches!(
                end,
                EndCondition::UpTo {
                    object: EndObject::Vertex(_) | EndObject::Face(_),
                    ..
                }
            )
        };
        if profile.read_over && self.ends().iter().any(at_object) {
            return Err(FeatureError::Parameter(ParameterError::EndTrimsSurface));
        }
        let sides = self.sides(ctx, &frame, &shift, course, profile.swept(), &[])?;
        let (a, b) = sides
            .lengths()
            .ok_or(FeatureError::Parameter(ParameterError::EndTrimsSurface))?;
        let direction = course.direction;
        let behind = Transform::from_translation(direction * a);
        let plane = Plane::new(frame.transformed(&behind));
        let motion = ToolMotion::Extrude(direction * (b - a));
        profile
            .source
            .sheets(ctx, &shift.then(&behind), plane, profile.read_over, motion)?;
        Ok(())
    }

    /// The profile of a surface and the plane that takes the place of the sketch (steps 1 and 3 of
    /// [`ExtrudeFeature::regenerate`] for a surface): every reference resolved to regions and entities of a sketch,
    /// Edges or construction curves ([`resolve_surface_profile`] with the kinds of [`ProfileResult::section_kinds`] and
    /// construction curves); a planar sketch gives its plane and its normal, curves without a plane of a sketch (a
    /// spatial sketch, lifted Surface Sketch entities, Edges, construction curves) the plane and the side of
    /// [`ExtrudeFeature::curves_frame`]. A nonplanar Surface Sketch contour defaults to the normal at the origin.
    ///
    /// # Errors
    /// Those of [`resolve_surface_profile`] and of [`ExtrudeFeature::curves_frame`]; [`FeatureError::Sketch`] if the
    /// entities form no contour or the image of an entity leaves the Faces.
    ///
    /// # Cost
    /// The resolution and the contours; for curves without a plane of a sketch a clone of every curve and their plane.
    fn sheet_profile(&self, ctx: &mut Regeneration<'_>) -> Result<SheetProfile, FeatureError> {
        let mut kinds = self.result.section_kinds().to_vec();
        kinds.push(EntityKind::Curve);
        let (source, names) = match resolve_surface_profile(ctx, &self.profile, &kinds, OnFaces::Curves)? {
            SurfaceProfile::Sketch(profile) => {
                let input = ctx.input();
                let entry = input.sketch_at(profile.sketch);
                let contours = entry
                    .sketch
                    .contours(&profile.regions, &profile.entities)
                    .map_err(FeatureError::Sketch)?;
                let frame = *entry.sketch.frame();
                let names = profile.all();
                let source = CurveSource::of_sketch(entry, contours)?;
                if entry.plane().is_some() {
                    let size = profile_box(input, &names, &Transform::IDENTITY).diagonal();
                    let center = profile_center(input, &frame, &names);
                    return Ok(SheetProfile {
                        source,
                        frame,
                        read_over: false,
                        sketch: Some(profile.sketch),
                        space: Vec::new(),
                        names,
                        size,
                        center,
                    });
                }
                (source, names)
            }
            SurfaceProfile::Model { chains, curves } => {
                let source = CurveSource::Model { chains, curves };
                let names = source.model_names(ctx.input());
                (source, names)
            }
        };
        let space = source.space_contours(ctx.input());
        let fallback = match &source {
            CurveSource::OnFaces { normal, .. } => Some(*normal),
            CurveSource::Model { chains, curves } if chains.is_empty() && curves.len() == 1 => {
                ctx.input().curve_at(curves[0]).projection_direction
            }
            _ => None,
        };
        let (frame, read_over) = self.curves_frame(ctx, &space, fallback)?;
        let bounds = space_box(&space, &Transform::IDENTITY);
        let (middle, normal) = (bounds.center(), frame.z());
        Ok(SheetProfile {
            source,
            frame,
            read_over,
            sketch: None,
            space,
            names,
            size: bounds.diagonal(),
            center: middle - normal * (middle - frame.origin()).dot(normal),
        })
    }

    /// The plane of curves that no planar sketch holds and the side of the profile, as the frame that takes the place
    /// of the sketch, its z on that side, and whether the curves are read over it:
    ///
    /// - **A chosen direction** d, as given: the plane the curves lie in faced along d, or for curves on one line the
    ///   plane through it that d leaves most steeply ([`course_plane`]); curves in no plane are read over the plane
    ///   across d through their point lowest along the direction of the extrusion, d reversed with `flip`.
    /// - **No direction:** the plane the curves lie in ([`Plane::of_curves`]), its normal turned so that the area their
    ///   contours enclose about it, each open one closed by its chord, is positive ([`enclosed_area`]): the sense of
    ///   the contours, which goes along with the curves under every rigid motion and turns over under a reflection.
    ///   The area is decided where it exceeds what the largest tolerance of the curves sweeps along their size.
    ///   A profile in no plane with a known direction of construction uses that unit vector as its fallback,
    ///   read over the plane across it as for a chosen direction.
    ///
    /// # Errors
    /// Those of [`ExtrudeFeature::chosen_direction`] and of [`course_plane`]; [`ParameterError::ProfileInNoPlane`]
    /// for curves on one line or in no plane without a direction, or at their tolerance from their plane;
    /// [`ParameterError::ProfileWithoutSide`] for contours that enclose no area, or whose area does not converge.
    ///
    /// # Cost
    /// The samples and bounds of [`Plane::of_curves`]; without a direction an area per contour, with one for curves in
    /// no plane a box per piece.
    fn curves_frame(
        &self,
        ctx: &mut Regeneration<'_>,
        space: &[SpaceContour],
        fallback: Option<Vec3>,
    ) -> Result<(Frame, bool), FeatureError> {
        let parts: Vec<CurvePart<'_>> = space
            .iter()
            .flat_map(|c| &c.pieces)
            .map(|(p, tol)| CurvePart {
                curve: &p.curve,
                t0: p.t0,
                t1: p.t1,
                tol: *tol,
            })
            .collect();
        let tol = parts
            .iter()
            .fold(LINEAR_RESOLUTION, |tol, part| larger_tolerance(part.tol, tol));
        let size = space_box(space, &Transform::IDENTITY).diagonal();
        let across = |origin: Vec3, normal: Vec3| {
            Frame::new(origin, normal, normal.any_perpendicular()).expect("a perpendicular is not parallel")
        };
        let over = |given: Vec3| {
            let ahead = if self.flip { -given } else { given };
            let along = across(Vec3::ZERO, ahead);
            let bounds = space_box(space, &along.to_world().inverse());
            let middle = bounds.center();
            let lowest = along
                .to_world()
                .apply_point(Vec3::new(middle.x, middle.y, bounds.min.z));
            (across(lowest, given), true)
        };
        if let Some(given) = self.chosen_direction(ctx)? {
            return Ok(match course_plane(&parts, given, size, tol)? {
                CoursePlane::In(plane) => (across(plane.frame().origin(), plane.frame().z()), false),
                CoursePlane::Off(_) => over(given),
            });
        }
        let plane = match Plane::of_curves(&parts, &[]) {
            CurvesPlane::In(plane) => plane,
            CurvesPlane::Off(_) => {
                return fallback
                    .map(over)
                    .ok_or(FeatureError::Parameter(ParameterError::ProfileInNoPlane));
            }
            CurvesPlane::Straight { .. } | CurvesPlane::AtTolerance(_) => {
                return Err(FeatureError::Parameter(ParameterError::ProfileInNoPlane));
            }
            CurvesPlane::Known(_) => unreachable!("no plane is offered as known"),
        };
        let normal = plane.frame().z();
        let resolved = tol * size;
        let pieces: Vec<Vec<PlanarPiece<'_>>> = space
            .iter()
            .map(|c| {
                c.pieces
                    .iter()
                    .map(|(p, _)| PlanarPiece {
                        curve: &p.curve,
                        t0: p.t0,
                        t1: p.t1,
                        reversed: p.reversed,
                    })
                    .collect()
            })
            .collect();
        let contours: Vec<(&[PlanarPiece<'_>], bool)> =
            pieces.iter().zip(space).map(|(p, c)| (&p[..], c.closed)).collect();
        let without_side = || FeatureError::Parameter(ParameterError::ProfileWithoutSide);
        let area = enclosed_area(&contours, normal, resolved).map_err(|_| without_side())?;
        let side = match classify(area, resolved) {
            Comparison::Greater => normal,
            Comparison::Less => -normal,
            Comparison::Within => return Err(without_side()),
        };
        Ok((across(plane.frame().origin(), side), false))
    }

    /// Regenerates the Extrude of the regions `profile` of a Surface Sketch into the bodies `targets` by `operation`:
    ///
    /// 1. **The depth:** one side that ends at a length d > 0, from the sketch ([`ExtrudeFeature::depth_on_faces`]).
    /// 2. **The regions** by their names, and their pieces of the Faces as they are in the input ([`faces_in_input`],
    ///    [`PiecesUnderRegions::new`]): the images the sketch drew with its own flat, imprinted into those Faces.
    /// 3. **The tool:** the pieces of the Faces under the regions as sheets ([`PiecesUnderRegions::sheets`]), each
    ///    thickened by d the way its Faces face, or into the material with `flip` ([`OperationsWorld::thicken`]), the
    ///    construction of Thicken: `Start(region)` on the Faces, `End(region)` at d along their normals, and a side
    ///    along every Edge that bounds a piece, named after each entity lying on it as the side of a planar profile
    ///    is ([`crate::Creator::created_for_each`]): `Side(entity)`, `Merged(Side(a), Side(b))` where a and b share
    ///    it; along an Edge no entity lies on (one made since the sketch), after the name of that Edge, as a side that
    ///    no boundary Edge carries (a step, a cone) is named after the Edge Thicken gives for it.
    /// 4. **The result** as for every extrude ([`ToolOperation::apply`]): Add raises the regions, Remove sinks them.
    ///
    /// # Errors
    /// Those of [`ExtrudeFeature::depth_on_faces`] and [`faces_in_input`]; those of [`PiecesUnderRegions::new`];
    /// [`ReferenceError::Lost`] for a region without a piece on the Faces as they are in the input; the failures of
    /// Thicken ([`OperationKind::Thicken`], e.g. a depth that reaches a radius of curvature on the concave side) with
    /// the objects they name; those of [`ToolOperation::apply`].
    ///
    /// # Cost
    /// The pieces under the regions, a copy of the World and per sheet its thickening, a copy of each solid into the
    /// World of the feature, and the booleans.
    fn regenerate_on_faces(
        &self,
        ctx: &mut Regeneration<'_>,
        profile: &ProfileNames,
        targets: &[BodyId],
        operation: &ToolOperation,
    ) -> Result<(), FeatureError> {
        let input = ctx.input();
        let entry = input.sketch_at(profile.sketch);
        let depth = self.depth_on_faces(&entry.name)?;
        let faces = faces_in_input(ctx, entry, profile.first)?;
        let (placement, own) = (
            entry.faces().expect("a Surface Sketch lies on its Faces"),
            entry
                .regions_on_faces()
                .expect("a Surface Sketch that regenerated has its regions on its Faces"),
        );
        let regions = PiecesUnderRegions::new(input.world(), &faces, placement, &entry.sketch, own)?;
        let mut chosen: Vec<usize> = Vec::with_capacity(profile.regions.len());
        for (name, &reference) in profile.regions.iter().zip(&profile.region_references) {
            let r = regions
                .regions()
                .iter()
                .position(|(region, pieces)| region == name && !pieces.is_empty())
                .ok_or(FeatureError::Reference(reference, ReferenceError::Lost))?;
            if !chosen.contains(&r) {
                chosen.push(r);
            }
        }
        let creator = ctx.creator().clone();
        // The sheet stays on the Faces as the start of the tool; its skin at d, in front or behind, is the end.
        let (mut world, sheets) = regions.sheets(&chosen, |region| creator.created(Token::Start, vec![region.clone()]));
        let (front, behind) = if self.flip { (0.0, depth) } else { (depth, 0.0) };
        let end_of = |start: &Name| match start.body() {
            NameBody::Created { sources, .. } => creator.created(Token::End, sources.clone()),
            _ => panic!("a Face of the sheet is named as the start of its region"),
        };
        let name = |cell: ThickenCell<'_>| match cell {
            ThickenCell::Front(start) | ThickenCell::Behind(start) => end_of(start),
            ThickenCell::Side { edge, name } => match edge.map_or(&[][..], |edge| regions.entities_on(edge)) {
                [] => creator.created(Token::Side, name.into_iter().cloned().collect()),
                entities => creator.created_for_each(Token::Side, Name::one_of_each(&[entities])),
            },
        };
        let solids = ctx.operation(OperationKind::Thicken, |target| {
            let mut solids = Vec::with_capacity(sheets.len());
            for sheet in sheets {
                let start = world
                    .body(sheet)
                    .faces()
                    .next()
                    .expect("a sheet has a Face")
                    .name()
                    .clone();
                let thickened = world
                    .thicken(sheet, front, behind, name)
                    .map_err(|error| thicken_failure(&world, error))?;
                world.merge_faces_along(&thickened.edges);
                let body = target.copy_body_from(&world, thickened.body).body;
                solids.push((body, start));
            }
            Ok::<_, FeatureError>(solids)
        })?;
        let tools: Vec<Tool> = solids
            .into_iter()
            .map(|(body, marker)| Tool {
                body,
                marker,
                regions: profile.regions.clone(),
            })
            .collect();
        operation.apply(ctx, targets, &tools)
    }

    /// The depth of the Extrude of a Surface Sketch named `sketch`: the length of its one side, which ends at a length
    /// and starts at the sketch; the extrusion goes along the normals of the Faces, so an option that needs the plane
    /// of a sketch is refused.
    ///
    /// # Errors
    /// [`SketchError::PlanarOnly`] naming the sketch for two sides, a symmetric extent, an end at an object, a start
    /// offset from the sketch, a draft or a direction of its own; [`ParameterError::LengthNotPositive`] for a length
    /// that is not positive and finite.
    fn depth_on_faces(&self, sketch: &Name) -> Result<f64, FeatureError> {
        let planar_only = || FeatureError::Sketch(SketchError::PlanarOnly(Some(sketch.clone())));
        let plain = matches!(self.start, ExtrudeStart::Sketch)
            && self.draft.is_none()
            && self.second_draft.is_none()
            && self.direction.is_none();
        let (ExtrudeExtent::OneSide(EndCondition::Blind(depth)), true) = (&self.extent, plain) else {
            return Err(planar_only());
        };
        let positive = compare_exact(*depth, 0.0, "a length as given, checked against zero") == Ordering::Greater;
        if !positive || !depth.is_finite() {
            return Err(FeatureError::Parameter(ParameterError::LengthNotPositive {
                length: *depth,
            }));
        }
        Ok(*depth)
    }

    /// The regions and the curves of the profile, all of one sketch ([`resolve_profile`]).
    fn resolve_profile(&self, ctx: &mut Regeneration<'_>) -> Result<ProfileNames, FeatureError> {
        let on_faces = match self.result {
            ProfileResult::Solid(_) => OnFaces::Regions,
            ProfileResult::Thin { .. } | ProfileResult::Surface => OnFaces::Refused,
        };
        resolve_profile(ctx, 0..self.profile.len(), self.result.profile_kinds(), on_faces)
    }

    /// Where the lengths of the extent lie in `ctx`'s input ([`crate::Feature::parameter_locations`]): each on the line
    /// from the middle of the profile ([`profile_center`]) moved into the start plane along the direction n of step 4
    /// of [`ExtrudeFeature::regenerate`], so that the point at a length lies on the plane where that side ends:
    /// `OneSide` a blind end as [`FeatureParameter::Extent`] along n; `TwoSides` a blind first end along n and a blind
    /// second end against it; `Symmetric` the total length along n at half the rate, the end of the side along n. An
    /// end up to a Vertex, a Face or a Body, up to the next Body or through all has only a direction. The
    /// depth of the Extrude of a Surface Sketch lies along the normal of its Faces, the way the extrusion goes, at the
    /// middle of the first lane of the first Face of its first region: on the region, where the end lies above it.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for a region, a curve or the object of the direction;
    /// [`ParameterError::ProfileFromDifferentSketches`]; those of the direction ([`ExtrudeFeature::course`]).
    ///
    /// # Cost
    /// The resolution of the profile, a box per segment of the outer loops of its regions and one per curve, the
    /// resolution of the direction.
    pub fn parameter_locations(&self, ctx: &mut Regeneration<'_>) -> Result<Vec<ParameterLocation>, FeatureError> {
        if matches!(self.result, ProfileResult::Surface) {
            let profile = self.sheet_profile(ctx)?;
            let normal = self.course(ctx, &profile.frame, |_| profile.size)?.direction;
            let origin = self.shift(normal).apply_point(profile.center);
            return Ok(self.locations(origin, normal));
        }
        let profile = self.resolve_profile(ctx)?;
        if let Some(regions) = ctx.input().sketch_at(profile.sketch).regions_on_faces() {
            let blind = matches!(self.extent, ExtrudeExtent::OneSide(EndCondition::Blind(_)));
            let region = regions
                .regions()
                .iter()
                .find(|r| profile.regions.first() == Some(&r.name));
            let (Some(region), true) = (region, blind) else {
                return Ok(Vec::new());
            };
            let face = regions.world().face(region.faces[0].0);
            let lane = face.lanes().next().expect("a Face of a region has a lane");
            let (t0, t1) = lane.range();
            let uv = lane.pcurve().eval((t0 + t1) / 2.0);
            let normal = if self.flip { -face.normal(uv) } else { face.normal(uv) };
            return Ok(vec![ParameterLocation {
                parameter: FeatureParameter::Extent,
                geometry: ParameterGeometry::linear(face.point(uv), normal, 1.0),
            }]);
        }
        let frame = *ctx.input().sketch_at(profile.sketch).sketch.frame();
        let names = profile.all();
        let normal = self
            .course(ctx, &frame, |state| {
                profile_box(state, &names, &Transform::IDENTITY).diagonal()
            })?
            .direction;
        let origin = self
            .shift(normal)
            .apply_point(profile_center(ctx.input(), &frame, &names));
        Ok(self.locations(origin, normal))
    }

    /// The places of the lengths of the extent on the line from `origin` along the direction `normal` of the extrusion
    /// ([`ExtrudeFeature::parameter_locations`]).
    fn locations(&self, origin: Vec3, normal: Vec3) -> Vec<ParameterLocation> {
        let along = |parameter, direction, rate| ParameterLocation {
            parameter,
            geometry: ParameterGeometry::along(origin, direction, rate),
        };
        let rate = |end: &EndCondition| end.is_blind().then_some(1.0);
        match &self.extent {
            ExtrudeExtent::OneSide(end) => vec![along(FeatureParameter::Extent, normal, rate(end))],
            ExtrudeExtent::TwoSides { first, second } => vec![
                along(FeatureParameter::First, normal, rate(first)),
                along(FeatureParameter::Second, -normal, rate(second)),
            ],
            ExtrudeExtent::Symmetric(_) => vec![along(FeatureParameter::Extent, normal, Some(0.5))],
        }
    }

    /// The course of the extrusion (step 4 of [`ExtrudeFeature::regenerate`]) from the sketch, or the plane that takes
    /// its place, in `frame`, with `size` the diagonal of the box of the profile, asked for only with a chosen
    /// direction: the direction n and the normal z of the sketch on its side. Without an
    /// object of the direction n is the z axis of `frame`; with one, the direction the object gives
    /// ([`AxisChoice::chosen`]) turned to the side of that axis; either reversed with `flip`. n lies in the plane of
    /// the sketch where n · z, over the diagonal of the box of the profile, stays within the linear resolution: the
    /// rule for directions of the tolerance model ([`Vec3::side_within`]). By the same rule n is along the normal
    /// ([`Course::along_normal`]) where it is parallel to z. A direction in the plane of the sketch goes to no side of
    /// z: it is taken as the object gives it, where the extrusion measures along it only
    /// ([`ExtrudeFeature::measures_along_the_direction`]), and its rise is zero.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for the object; [`ParameterError::NoDirection`] for an object that gives no
    /// direction; [`ParameterError::DirectionInSketchPlane`] for a direction in the plane of the sketch where the
    /// extrusion measures heights above the start plane too.
    ///
    /// # Cost
    /// O(1) without an object; with one its resolution and `size`.
    fn course(
        &self,
        ctx: &mut Regeneration<'_>,
        frame: &Frame,
        size: impl FnOnce(&State) -> f64,
    ) -> Result<Course, FeatureError> {
        let flipped = |v: Vec3| if self.flip { -v } else { v };
        let normal = flipped(frame.z());
        let Some(given) = self.chosen_direction(ctx)? else {
            // The normal itself: a unit vector rises by 1 per unit along itself.
            return Ok(Course {
                direction: normal,
                normal,
                rise: 1.0,
                along_normal: true,
            });
        };
        let size = size(ctx.input());
        let toward = match given.side_within(frame.z(), size, LINEAR_RESOLUTION) {
            // A direction in the plane of the sketch leaves it to no side: it carries a profile of curves within its
            // plane, as far as its lengths are distances along the direction and no heights above the start plane.
            Comparison::Within if self.measures_along_the_direction() => given,
            Comparison::Within => return Err(FeatureError::Parameter(ParameterError::DirectionInSketchPlane)),
            Comparison::Greater => given,
            Comparison::Less => -given,
        };
        let direction = flipped(toward);
        Ok(Course {
            direction,
            normal,
            rise: direction.dot(normal),
            along_normal: direction.is_parallel_within(normal, size, LINEAR_RESOLUTION),
        })
    }

    /// The direction the object of [`ExtrudeFeature::direction`] gives ([`AxisChoice::chosen`]), as given; none
    /// without an object.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for the object; [`ParameterError::NoDirection`] for an object that gives none.
    ///
    /// # Cost
    /// The resolution of the object.
    fn chosen_direction(&self, ctx: &mut Regeneration<'_>) -> Result<Option<Vec3>, FeatureError> {
        let Some(choice) = &self.direction else {
            return Ok(None);
        };
        let at = self.profile.len() + self.ends().iter().filter(|end| end.reference().is_some()).count();
        let input = ctx.input();
        let (chosen, object) = choice.chosen(input, |_| ctx.resolve_among(at, &AxisChoice::KINDS, Need::One))?;
        let Some(chosen) = chosen else {
            return Err(FeatureError::Parameter(ParameterError::NoDirection {
                object: object.expect("a base axis gives a line, so an object that gives nothing has a name"),
            }));
        };
        Ok(Some(chosen.direction()))
    }

    /// True if every length of the extrusion is a distance along its direction, and nothing measures a height above
    /// the start plane: a surface (the sheets of curves, which may cross their motion within their plane) from the
    /// sketch itself (no start offset, which is a distance along the normal) to blind or symmetric lengths. An end at
    /// an object, through all, and the volume of a solid take heights over the plane, which a direction in it does not
    /// rise by.
    fn measures_along_the_direction(&self) -> bool {
        let lengths = match &self.extent {
            ExtrudeExtent::OneSide(end) => end.is_blind(),
            ExtrudeExtent::TwoSides { first, second } => first.is_blind() && second.is_blind(),
            ExtrudeExtent::Symmetric(_) => true,
        };
        matches!(self.result, ProfileResult::Surface) && matches!(self.start, ExtrudeStart::Sketch) && lengths
    }

    /// The translation that moves the profile from the sketch into the start plane: by the distance of the start along
    /// `direction`, the direction n of the extrusion.
    ///
    /// # Preconditions
    /// The distance is finite.
    fn shift(&self, direction: Vec3) -> Transform {
        let distance = self.start.distance();
        assert!(
            distance.is_finite(),
            "the start offset of an extrusion is finite, got {distance}"
        );
        Transform::from_translation(direction * distance)
    }

    /// The ends of both sides along `course` (step 5 of [`ExtrudeFeature::regenerate`]) from the start plane in
    /// `frame`, into which `shift` moves the profile. `swept` is what the feature sweeps, `targets` the bodies of the
    /// scope.
    ///
    /// # Errors
    /// Those of [`side_end`]; [`ParameterError::BodiesBehindSketch`] where the only side, or both, find nothing to go
    /// through.
    fn sides(
        &self,
        ctx: &mut Regeneration<'_>,
        frame: &Frame,
        shift: &Transform,
        course: Course,
        swept: Swept<'_>,
        targets: &[BodyId],
    ) -> Result<Sides, FeatureError> {
        let first_reference = self.profile.len();
        let through = match self.result.operation() {
            None | Some(ToolOperation::NewBody) => ctx.input().bodies(),
            Some(ToolOperation::Add(_) | ToolOperation::Remove(_) | ToolOperation::Intersect(_)) => targets,
        };
        let behind = |distance| FeatureError::Parameter(ParameterError::BodiesBehindSketch { distance });
        let ahead = Ahead {
            through,
            swept,
            frame,
            shift,
            inside: matches!(
                self.result.operation(),
                Some(ToolOperation::Remove(_) | ToolOperation::Intersect(_))
            ),
        };
        match &self.extent {
            ExtrudeExtent::OneSide(end) => match side_end(ctx, end, first_reference, &ahead, course)? {
                SideEnd::Nothing { distance } => Err(behind(distance)),
                along => Ok(Sides { along, against: None }),
            },
            ExtrudeExtent::TwoSides { first, second } => {
                let after_first = first_reference + usize::from(first.reference().is_some());
                let along = side_end(ctx, first, first_reference, &ahead, course)?;
                let against = side_end(ctx, second, after_first, &ahead, course.reversed())?;
                match (&along, &against) {
                    (SideEnd::Nothing { distance }, SideEnd::Nothing { .. }) => Err(behind(*distance)),
                    _ => Ok(Sides {
                        along,
                        against: Some(against),
                    }),
                }
            }
            ExtrudeExtent::Symmetric(length) => {
                let half = positive(*length)? / 2.0;
                Ok(Sides {
                    along: SideEnd::Length(half),
                    against: Some(SideEnd::Length(half)),
                })
            }
        }
    }
}

/// `length` if it is above 0.
///
/// # Preconditions
/// `length` is finite.
fn positive(length: f64) -> Result<f64, FeatureError> {
    assert!(
        length.is_finite(),
        "the lengths of an extrusion are finite, got {length}"
    );
    let given = compare_exact(
        length,
        0.0,
        "a length as the user gave it, checked against the rule of the parameter: a length of 0 extrudes nothing",
    );
    if given == Ordering::Greater {
        Ok(length)
    } else {
        Err(FeatureError::Parameter(ParameterError::LengthNotPositive { length }))
    }
}

/// Where one side of the extrusion ends, resolved in the state before the feature.
///
/// Invariants: every length and reach above 0, the reach beyond the plane or the bodies over the whole profile; at
/// least one body. Established by [`side_end`].
#[derive(Clone, Debug)]
enum SideEnd {
    /// At this distance from the sketch, above 0.
    Length(f64),
    /// An end through all whose bodies lie behind the plane of the sketch or in it: no tool on this side.
    Nothing {
        /// The distance of the far side of their box from the plane, with sign, in the direction of the side.
        distance: f64,
    },
    /// At a surface that the side crosses at different distances (a tilted plane, a curved surface): the tool of the
    /// side reaches `reach` and is cut by a sheet on the surface over `region` ([`side_pieces`]).
    Surface {
        /// The surface.
        surface: Surface,
        /// The region of its parameter plane the sheet covers: where the lines from the profile cross it first, with a
        /// margin, so that the rim of the sheet lies outside the tool.
        region: Box2,
        /// How far the tool of the side reaches: beyond the sheet.
        reach: f64,
    },
    /// At the faces of `bodies` the profile meets next: the tool of the side reaches `reach`, beyond all of them, and
    /// is cut by their faces.
    Bodies {
        /// The bodies, solids and sheets, at least one.
        bodies: Vec<BodyId>,
        /// How the bodies are moved before they cut the tool, by the offset of the end ([`end_motion`]); none for the
        /// bodies where they are.
        motion: Option<Transform>,
        /// How far the tool of the side reaches.
        reach: f64,
        /// What becomes of a piece of the tool where the profile meets none of their faces.
        unreached: Unreached,
    },
}

/// What becomes of a piece of the tool of a side up to bodies where the profile meets no face of them, beside pieces
/// that do (where it meets none at all, the side fails with [`ParameterError::EndNotReached`] either way).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Unreached {
    /// The side has no end there: [`ParameterError::EndNotReached`].
    Fails,
    /// The piece is left out: it meets no body of the part, and the operation changes material only inside the
    /// bodies of its scope.
    LeftOut,
}

/// The ends of both sides of an extrusion.
///
/// Invariant: not both sides find nothing to go through. Established by [`ExtrudeFeature::sides`].
#[derive(Clone, Debug)]
struct Sides {
    /// The end along the direction n: of a one-sided extent, or the first of two sides.
    along: SideEnd,
    /// The end against n, the second of two sides; none for one side.
    against: Option<SideEnd>,
}

impl Sides {
    /// The distances (a, b) of start and end along n, a < b, if both sides end at lengths (a side that finds nothing
    /// to go through, or none, at 0): the special case of one prism. None if a side ends at a surface or at bodies.
    fn lengths(&self) -> Option<(f64, f64)> {
        let length = |end: &SideEnd| match end {
            SideEnd::Length(length) => Some(*length),
            SideEnd::Nothing { .. } => Some(0.0),
            SideEnd::Surface { .. } | SideEnd::Bodies { .. } => None,
        };
        let b = length(&self.along)?;
        let a = match &self.against {
            None => 0.0,
            Some(end) => length(end)?,
        };
        Some((-a, b))
    }
}

/// What an extrusion sweeps: in the coordinates of its sketch, with the index of the sketch in the state, or in space.
#[derive(Clone, Copy)]
enum Outline<'a> {
    /// The profiles of a solid: the areas of regions, or the walls of contours.
    Areas(u32, &'a [SketchProfile]),
    /// The contours of a surface of a planar sketch.
    Contours(u32, &'a [SketchContour]),
    /// The contours of a surface of curves without a plane of a sketch, in space.
    Curves(&'a [SpaceContour]),
}

impl<'a> Outline<'a> {
    /// The segments of the outline of a sketch: of every loop of the profiles, or of every contour; none for curves in
    /// space.
    fn segments(self) -> impl Iterator<Item = &'a SketchSegment> {
        let (areas, contours) = match self {
            Outline::Areas(_, profiles) => (Some(profiles), None),
            Outline::Contours(_, contours) => (None, Some(contours)),
            Outline::Curves(_) => (None, None),
        };
        let of_areas = areas
            .into_iter()
            .flatten()
            .flat_map(|p| &p.loops)
            .flat_map(|l| &l.segments);
        of_areas.chain(contours.into_iter().flatten().flat_map(|c| &c.segments))
    }
}

/// What an extrusion sweeps, with the names its errors give.
///
/// Invariant: `names` are the regions and curves of the sketch whose areas, walls or contours `outline` holds, or the
/// Edges and construction curves of its curves in space. Established by [`ExtrudeFeature::regenerate`] and
/// [`SheetProfile::swept`].
#[derive(Clone, Copy)]
struct Swept<'a> {
    /// What is swept.
    outline: Outline<'a>,
    /// The resolved regions, and for a wall or a surface the curves, named in the sketch.
    names: &'a [Name],
}

/// What the end of a side is derived from, besides the end condition.
#[derive(Clone, Copy)]
struct Ahead<'a> {
    /// The bodies an end through all goes through: those of the scope, for a new body every body of the state before
    /// the feature.
    through: &'a [BodyId],
    /// What the feature sweeps.
    swept: Swept<'a>,
    /// The frame of the start plane: that of the sketch, moved by `shift`.
    frame: &'a Frame,
    /// The translation that moves the profile from the sketch into the start plane.
    shift: &'a Transform,
    /// True if the operation changes material only inside the bodies of its scope (`Remove`, `Intersect`), so that a
    /// piece of a tool outside every solid changes nothing.
    inside: bool,
}

impl Ahead<'_> {
    /// True if the feature builds sheets: what it sweeps are contours, and no cap lies on a face.
    fn sheet(&self) -> bool {
        matches!(self.swept.outline, Outline::Contours(..) | Outline::Curves(_))
    }

    /// The box of what the feature sweeps moved into the start plane, in the coordinates `into` (a transform from the
    /// world into them): the union of the boxes of its segments carried from the sketch into the world
    /// ([`crate::state::SketchPlace::box_of_curves`]), or of its pieces in space ([`space_box`]), so that along each
    /// axis of those coordinates it bounds the profile as closely as the boxes of the curves do (exactly for lines and
    /// arcs).
    ///
    /// # Cost
    /// A box per segment or piece of the outline.
    fn profile_box(&self, state: &State, into: &Transform) -> Box3 {
        let sketch = match self.swept.outline {
            Outline::Areas(sketch, _) | Outline::Contours(sketch, _) => sketch,
            Outline::Curves(space) => return space_box(space, &self.shift.then(into)),
        };
        let entry = state.sketch_at(sketch);
        let segments = self.swept.outline.segments();
        let curves = segments.map(|g| (&g.curve, entry.sketch.curve_on_faces(&g.entity), g.t0, g.t1));
        entry
            .place()
            .box_of_curves(curves, &self.shift.then(into))
            .expect("the outline of a profile of a planar sketch, or of contours on Faces, lies where it is drawn")
    }

    /// The least value of p · `direction` over the points p of the profile moved into the start plane: where the
    /// lines from the profile along `direction` start at the earliest.
    ///
    /// # Preconditions
    /// `direction` has length 1.
    ///
    /// # Cost
    /// As [`profile_box`].
    fn nearest_along(&self, state: &State, direction: Vec3) -> f64 {
        let origin = self.frame.origin();
        let along = Frame::new(origin, direction, direction.any_perpendicular())
            .expect("a perpendicular of a direction is no axis along it");
        self.profile_box(state, &along.to_world().inverse()).min.z + origin.dot(direction)
    }
}

/// The profile of a surface Extrude with the plane that takes the place of the sketch
/// ([`ExtrudeFeature::sheet_profile`]).
///
/// Invariant: `frame` is the frame of that plane, its z on the side of the profile; `sketch` names a planar sketch
/// whose contours `source` holds, and `space` is empty then; otherwise `space` holds the contours of `source` in space.
/// `size` is the diagonal of the box of the profile, `center` the middle of that box on the plane. Established by
/// [`ExtrudeFeature::sheet_profile`].
struct SheetProfile {
    /// What the curves are built from.
    source: CurveSource,
    /// The frame of the plane of the profile.
    frame: Frame,
    /// The curves lie in no plane and are read over the plane across the direction.
    read_over: bool,
    /// The planar sketch of the profile, if it is one.
    sketch: Option<u32>,
    /// The contours in space of curves without a plane of a sketch.
    space: Vec<SpaceContour>,
    /// The names of what the profile holds, which errors give.
    names: Vec<Name>,
    /// The diagonal of the box of the profile.
    size: f64,
    /// The middle of the box of the profile, on its plane.
    center: Vec3,
}

impl SheetProfile {
    /// What the extrusion sweeps: the contours of the planar sketch, or the curves in space.
    fn swept(&self) -> Swept<'_> {
        let outline = match (&self.source, self.sketch) {
            (CurveSource::Sketch { contours, .. }, Some(sketch)) => Outline::Contours(sketch, contours),
            _ => Outline::Curves(&self.space),
        };
        Swept {
            outline,
            names: &self.names,
        }
    }
}

/// The box of the contours `space` in the coordinates `into` (a transform from the world into them): the union of the
/// boxes of their pieces, each taken in those coordinates.
///
/// # Cost
/// A transformed clone and a box per piece.
fn space_box(space: &[SpaceContour], into: &Transform) -> Box3 {
    space.iter().flat_map(|c| &c.pieces).fold(Box3::empty(), |b, (p, _)| {
        b.union(&p.curve.transformed(into).bounding_box(p.t0, p.t1))
    })
}

/// The course of an extrusion or of one of its sides: the direction it goes to and the normal of the plane of the
/// sketch on that side. Every length of the side is measured along the direction, every height above the start plane
/// along the normal; the caps of the side lie in planes parallel to the sketch.
///
/// Invariants: `direction` and `normal` have length 1; `rise` is direction · normal, above 0 by more than the linear
/// resolution over the size of the profile, and 1 without an object of the direction, except for a direction in the
/// plane of the sketch of an extrusion that measures along it only, which has a rise within that resolution of 0;
/// `along_normal` tells whether the direction is parallel to the normal by the rule for directions over the size of
/// the profile.
/// Established by [`ExtrudeFeature::course`], kept by [`Course::reversed`].
///
/// # Cost
/// 64 bytes with padding, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Course {
    /// The direction the extrusion or the side goes to.
    direction: Vec3,
    /// The normal of the plane of the sketch on the side the direction points to.
    normal: Vec3,
    /// direction · normal: the height gained per unit of length.
    rise: f64,
    /// True if the direction is that of the normal, as a draft needs it.
    along_normal: bool,
}

impl Course {
    /// The course of the other side: against the direction, with the normal on that side.
    fn reversed(self) -> Course {
        Course {
            direction: -self.direction,
            normal: -self.normal,
            ..self
        }
    }

    /// The length along the direction that rises by `height` above the plane of the sketch: height / rise.
    fn length_for(self, height: f64) -> f64 {
        height / self.rise
    }
}

/// The end of one side of the extrusion (step 5 of [`ExtrudeFeature::regenerate`]): `end` on the side along `side`,
/// with its reference at `reference`. The object of an end up to an object is moved by its offset first
/// ([`end_motion`]), and the side ends at the moved object.
///
/// # Preconditions
/// The offset of an end up to an object is finite.
///
/// # Errors
/// [`ParameterError::LengthNotPositive`]; those of [`vertex_length`], [`face_end`], [`bodies_end`] and
/// [`through_all_length`]; [`FeatureError::Reference`] for the reference of the end.
fn side_end(
    ctx: &mut Regeneration<'_>,
    end: &EndCondition,
    reference: usize,
    ahead: &Ahead<'_>,
    side: Course,
) -> Result<SideEnd, FeatureError> {
    let (object, offset) = match end {
        EndCondition::Blind(length) => return positive(*length).map(SideEnd::Length),
        EndCondition::ThroughAll => return through_all_length(ctx, ahead, side),
        EndCondition::UpTo { object, offset } => (object, *offset),
    };
    let motion = end_motion(offset, side);
    match object {
        EndObject::Vertex(_) => vertex_length(ctx, reference, ahead.frame, side, motion.as_ref()).map(SideEnd::Length),
        EndObject::Face(choice) => face_end(ctx, choice, reference, ahead, side, motion.as_ref()),
        EndObject::Next => {
            let bodies = ctx.input().bodies().to_vec();
            // Every body ends the side, so a piece that meets none lies outside all of them.
            let unreached = if ahead.inside {
                Unreached::LeftOut
            } else {
                Unreached::Fails
            };
            bodies_end(ctx, bodies, unreached, ahead, side, motion)
        }
        EndObject::Body(_) => {
            let bodies = ctx.resolve_bodies(reference..reference + 1)?;
            // A piece that meets this body may still lie in another one, where the user did not say to stop.
            let bodies = bodies.into_iter().map(|(_, b)| b).collect();
            bodies_end(ctx, bodies, Unreached::Fails, ahead, side, motion)
        }
    }
}

/// How the object of an end up to an object with `offset` is moved on the side along `side`: by −offset along its
/// direction, towards the start for a positive offset ([`EndCondition::UpTo`]). None for an offset of 0, the object
/// itself, which is not moved.
///
/// # Preconditions
/// `offset` is finite.
fn end_motion(offset: f64, side: Course) -> Option<Transform> {
    assert!(
        offset.is_finite(),
        "the offset of an end of an extrusion is finite, got {offset}"
    );
    let at_object = compare_exact(
        offset,
        0.0,
        "an offset as the user gave it: 0 is the end at the object itself, which needs no motion",
    ) == Ordering::Equal;
    (!at_object).then(|| Transform::from_translation(side.direction * -offset))
}

/// `point` moved by `motion`, if any.
fn moved_point(point: Vec3, motion: Option<&Transform>) -> Vec3 {
    motion.map_or(point, |m| m.apply_point(point))
}

/// L of an end through all (see [`EndCondition::ThroughAll`]): the diagonal of the box of every body of the state
/// before the feature and the regions of `ahead` in the start plane, plus [`THROUGH_ALL_MARGIN`], along the direction
/// of `side`, so that every point of the profile leaves the box; [`SideEnd::Nothing`] if the far side of the box of
/// the bodies it goes through, along the normal of `side`, lies behind the start plane or within [`MAX_LOCAL_TOL`] of
/// it.
///
/// # Errors
/// [`ParameterError::NoBodyToGoThrough`] without bodies to go through.
///
/// # Cost
/// A box per face of every body, plus O(faces of the world) per body to find them, and a box per segment of the outer
/// loops of the regions.
fn through_all_length(ctx: &Regeneration<'_>, ahead: &Ahead<'_>, side: Course) -> Result<SideEnd, FeatureError> {
    if ahead.through.is_empty() {
        return Err(FeatureError::Parameter(ParameterError::NoBodyToGoThrough));
    }
    let state = ctx.input();
    let (_, far) = bodies_box(state, ahead.through, &Transform::IDENTITY).extent_along(side.normal);
    let distance = far - ahead.frame.origin().dot(side.normal);
    let whole =
        bodies_box(state, state.bodies(), &Transform::IDENTITY).union(&ahead.profile_box(state, &Transform::IDENTITY));
    // The box of a body flush with the plane of the sketch sticks out of it by at most the tolerances of its vertices
    // and edges, which `MAX_LOCAL_TOL` bounds: within it the bodies lie in the plane and leave this side nothing to go
    // through, as when they lie behind it.
    Ok(match classify(distance, MAX_LOCAL_TOL) {
        Comparison::Greater => SideEnd::Length(whole.diagonal() + THROUGH_ALL_MARGIN),
        Comparison::Within | Comparison::Less => SideEnd::Nothing { distance },
    })
}

/// L of an end up to a vertex: the length along the direction of `side` to the plane parallel to the start plane in
/// `frame` through the point of the vertex or the point of a sketch (the reference at `reference`), moved by `motion`.
/// Its height above the start plane is measured along the normal of `side`. A vertex lies on the plane within its
/// tolerance, a point of a sketch, whose position is exact, within the linear resolution.
///
/// # Errors
/// [`FeatureError::Reference`]; [`ParameterError::EndInSketchPlane`] for a point on the plane,
/// [`ParameterError::EndOnWrongSide`] for one behind it; [`FeatureError::Sketch`] with
/// [`pm_sketch::SketchError::LeavesFaces`] for a point of a Surface Sketch beyond its Faces.
fn vertex_length(
    ctx: &mut Regeneration<'_>,
    reference: usize,
    frame: &Frame,
    side: Course,
    motion: Option<&Transform>,
) -> Result<f64, FeatureError> {
    let resolution = ctx.resolve_among(reference, &PointChoice::KINDS, Need::One)?;
    let hit = resolution.hits[0];
    let input = ctx.input();
    let point = moved_point(
        input
            .point_of(hit)?
            .expect("a vertex or a point of a sketch has a point"),
        motion,
    );
    let tolerance = match hit {
        Located::Vertex(v) => input.world().vertex(v).tolerance(),
        Located::SketchPoint(..) => LINEAR_RESOLUTION,
        other => panic!("a reference of the kinds of a point resolves to them, not to {other:?}"),
    };
    let distance = (point - frame.origin()).dot(side.normal);
    let vertex_name = || input.name_of(hit);
    // A point within its tolerance of the plane of the sketch lies on neither side: no length to extrude.
    match classify(distance, tolerance) {
        Comparison::Greater => Ok(side.length_for(distance)),
        Comparison::Within => Err(FeatureError::Parameter(ParameterError::EndInSketchPlane {
            vertex: vertex_name(),
        })),
        Comparison::Less => Err(FeatureError::Parameter(ParameterError::EndOnWrongSide {
            vertex: vertex_name(),
            distance,
        })),
    }
}

/// The end of a side up to the plane `chosen` moved by `motion`, on the side along `side` of the regions of `ahead` in
/// the start plane:
///
/// - **Along the direction** (the plane contains it, by the rule for directions over the extent of the profile):
///   never reached.
/// - **Parallel to the sketch**, by the same rule: the length along the side to the plane, as for a vertex, if the
///   plane lies ahead of the start plane by more than the linear resolution. The special case of a tilted plane that
///   lies at one distance over the whole profile, and the same result.
/// - **Tilted:** along every line from a point p of the profile the plane lies at t(p) = (o − p) · m / (d · m), with m
///   its normal turned to the side, o a point of it and d the direction of the side. t falls linearly with p · m, so
///   its nearest and farthest values over the profile lie at the ends of the extent of the profile along m, the z
///   extent of its box in a frame with that z axis ([`profile_box`]). The nearest must lie ahead of the sketch by more
///   than the linear resolution; the tool of the side reaches [`THROUGH_ALL_MARGIN`] beyond the farthest, and the
///   sheet on the plane covers the box of the tool, [`THROUGH_ALL_MARGIN`] wider on every side.
///
/// The linear resolution is the tolerance, because the plane is exact: a construction plane or the surface of a face.
///
/// # Errors
/// [`ParameterError::EndPlaneAlongDirection`]; [`ParameterError::EndPlaneNotAhead`] with the nearest length.
///
/// # Cost
/// A box per segment of the outer loops of the regions, twice for a tilted plane.
fn plane_end(
    ctx: &Regeneration<'_>,
    chosen: &ChosenPlane,
    ahead: &Ahead<'_>,
    side: Course,
    motion: Option<&Transform>,
) -> Result<SideEnd, FeatureError> {
    let state = ctx.input();
    let size = ahead.profile_box(state, &Transform::IDENTITY).diagonal();
    let direction = side.direction;
    let normal = match chosen.normal.side_within(direction, size, LINEAR_RESOLUTION) {
        Comparison::Within => return Err(FeatureError::Parameter(ParameterError::EndPlaneAlongDirection)),
        Comparison::Greater => chosen.normal,
        Comparison::Less => -chosen.normal,
    };
    let origin = moved_point(chosen.origin, motion);
    let not_ahead = |distance| FeatureError::Parameter(ParameterError::EndPlaneNotAhead { distance });
    let sketch = ahead.frame.origin();
    if normal.is_parallel_within(side.normal, size, LINEAR_RESOLUTION) {
        let distance = side.length_for((origin - sketch).dot(side.normal));
        return match classify(distance, LINEAR_RESOLUTION) {
            Comparison::Greater => Ok(SideEnd::Length(distance)),
            Comparison::Within | Comparison::Less => Err(not_ahead(distance)),
        };
    }
    let across = Frame::new(sketch, normal, normal.any_perpendicular())
        .expect("a perpendicular of the normal is no axis along it");
    let extent = ahead.profile_box(state, &across.to_world().inverse());
    let slope = normal.dot(direction);
    let at = |z: f64| ((origin - sketch).dot(normal) - z) / slope;
    let (nearest, farthest) = (at(extent.max.z), at(extent.min.z));
    match classify(nearest, LINEAR_RESOLUTION) {
        Comparison::Greater => {}
        Comparison::Within | Comparison::Less => return Err(not_ahead(nearest)),
    }
    let frame = Frame::new(origin, normal, normal.any_perpendicular())
        .expect("a perpendicular of the normal is no axis along it");
    let reach = farthest + THROUGH_ALL_MARGIN;
    // The sheet covers the box of the tool: the box of the profile and the same moved to the far end. Every point of
    // the tool lies in it, so its projection onto the plane lies in the projection of the box.
    let near = ahead.profile_box(state, &Transform::IDENTITY);
    let far = near.transformed(&Transform::from_translation(direction * reach));
    let corners = near.corners().into_iter().chain(far.corners());
    let region = Box2::from_points(corners.map(|p| frame.local(p).xy())).expanded(THROUGH_ALL_MARGIN);
    Ok(SideEnd::Surface {
        surface: Surface::Plane(Plane::new(frame)),
        region,
        reach,
    })
}

/// The end of a side up to the face, base plane or construction plane `choice` moved by `motion`, its reference at
/// `reference`: up to a base plane, a construction plane or a planar face its plane ([`plane_end`]), up to a face on
/// another surface that surface ([`surface_end`]). A sheet has no end on a curved face: such an end is a cap on the
/// surface over the region its regions meet, and a sheet has neither caps nor a profile of regions alone.
///
/// # Errors
/// [`FeatureError::Reference`]; those of [`plane_end`] and [`surface_end`]; [`ParameterError::EndTrimsSurface`] for a
/// sheet up to a curved face.
fn face_end(
    ctx: &mut Regeneration<'_>,
    choice: &PlaneChoice,
    reference: usize,
    ahead: &Ahead<'_>,
    side: Course,
    motion: Option<&Transform>,
) -> Result<SideEnd, FeatureError> {
    let input = ctx.input();
    let resolution = match choice {
        PlaneChoice::Base(_) => None,
        PlaneChoice::On(_) => Some(ctx.resolve_among(reference, &PlaneChoice::KINDS, Need::One)?),
    };
    if let Some(Located::Face(f)) = resolution.as_ref().map(|r| r.hits[0])
        && !matches!(input.world().face(f).surface(), Surface::Plane(_))
    {
        if ahead.sheet() {
            return Err(FeatureError::Parameter(ParameterError::EndTrimsSurface));
        }
        return surface_end(ctx, f, ahead, side, motion);
    }
    let chosen = choice.chosen(input, |_| {
        Ok(resolution.expect("a choice with a reference is resolved before"))
    })?;
    plane_end(ctx, &chosen, ahead, side, motion)
}

/// How densely the lines from the profile sample where they cross the surface of an end up to a face: the polygons of
/// the loops of the profile within this fraction of the diagonal of the profile, a fiftieth. The lines only seed the
/// region of the sheet, which grows by [`END_REGION_MARGIN`] afterwards, far more than a chord of a fiftieth bends the
/// crossings aside; finer samples would only cost intersections. Depends on [`END_REGION_MARGIN`].
const END_SAMPLE_CHORD: f64 = 2e-2;

/// The largest turn of the polygons of [`END_SAMPLE_CHORD`], in radians: about 30°, so that a quarter of a circle has
/// three samples at least and its extreme point is not cut short by more than the margin grows.
const END_SAMPLE_ANGLE: f64 = 0.5;

/// How far the region of the sheet of an end up to a face grows beyond the crossings of the lines from the profile on
/// every side, as a fraction of the extent of the crossings in space: a quarter. The rim of the sheet must lie outside
/// the tool, but not reach round a fold of the surface into it again (the far side of a cylinder behind its
/// silhouette); a quarter clears the bulge of the crossings between the samples of [`END_SAMPLE_CHORD`] many times and
/// stays near the crossings. Depends on [`END_SAMPLE_CHORD`].
const END_REGION_MARGIN: f64 = 0.25;

/// The end of a side up to the curved surface of the face `face` moved by `motion` (a translation, which keeps the
/// parameters of the surface), on the side along `side` from the profile of `ahead` in the start plane, as a sheet on
/// the surface that the tool is cut with ([`SideEnd::Surface`]):
///
/// 1. **Lines:** from the points of the polygons of every loop of the regions moved into the start plane ([`pm_sketch::SketchLoop::polygon`],
///    within [`END_SAMPLE_CHORD`] of the diagonal of the profile and [`END_SAMPLE_ANGLE`]), the lines along the
///    direction of the side intersected with the surface ([`GeometricAlgorithmsCurve::intersect_surface`]) from the
///    nearest point of the profile along the direction up to the far side of the box of the face and the profile,
///    plus the diagonal of that box, over the parameters of the face grown
///    by that length as a step of the parameters at its middle; per line the first crossing that does
///    not lie behind the sketch by more than the linear resolution: one at the sketch, where the surface meets its
///    plane (where a cylinder touches a plane tangent to it, the rim of a cone flush with the sketch), ends the line
///    there. Where the boundary of the profile crosses first, its inside crosses in between, as long as no line
///    touches the surface.
/// 2. **Region:** the box of the parameters of the crossings, a periodic direction unrolled from one to the next
///    along the loops (a loop whose crossings wind around the surface encloses a pole or its axis, see [`winds`]), grown on every side by [`END_REGION_MARGIN`] of the diagonal of the crossings in space plus
///    [`THROUGH_ALL_MARGIN`], as a step of the parameters at its middle. It stays less than a period wide and within
///    the regular part of the surface ([`SurfaceEval::domain`]).
/// 3. **Reach:** the tool of the side reaches [`THROUGH_ALL_MARGIN`] beyond the far side of the surface over the
///    region along the direction of the side, from the nearest point of the profile along it.
///
/// On a sphere the poles turn across the side ([`without_poles_along`]). The region stays on the hemisphere
/// of the crossings. Its latitude margins extend at most halfway from the profile to the poles in axial height.
///
/// # Preconditions
/// The profile of `ahead` is regions alone: that of a solid.
///
/// # Errors
/// [`ParameterError::EndNotReached`] with the regions where a line meets the surface nowhere ahead;
/// [`ParameterError::EndFaceUnsupported`] where the crossings cannot be found, wrap around the surface, or the region
/// reaches a pole or a place where a step of a parameter does not move the surface.
///
/// # Cost
/// The polygons of the loops of the regions, an intersection of a line with the surface per point, two evaluations of
/// the surface and its box over the region.
fn surface_end(
    ctx: &Regeneration<'_>,
    face: FaceId,
    ahead: &Ahead<'_>,
    side: Course,
    motion: Option<&Transform>,
) -> Result<SideEnd, FeatureError> {
    let state = ctx.input();
    let target = state.world().face(face);
    let side = side.direction;
    let surface = match motion {
        None => without_poles_along(target.surface(), side),
        Some(motion) => without_poles_along(&target.surface().transformed(motion), side),
    };
    let unsupported = || {
        FeatureError::Parameter(ParameterError::EndFaceUnsupported {
            face: target.name().clone(),
        })
    };
    let profile = ahead.profile_box(state, &Transform::IDENTITY);
    let target_box = target.bounding_box(&Transform::IDENTITY);
    let both = profile.union(&motion.map_or(target_box, |m| target_box.transformed(m)));
    let sketch = ahead.nearest_along(state, side);
    let length = both.extent_along(side).1 - sketch + both.diagonal();
    // A step of a parameter that moves the surface by less than the linear resolution per unit marks a pole, where no
    // step of the parameter covers a length.
    let step = |uv: Vec2, length: f64| {
        let d = surface.derivatives(uv.x, uv.y, 1);
        let along = |rate: f64| match classify(rate, LINEAR_RESOLUTION) {
            Comparison::Greater => Ok(length / rate),
            Comparison::Within | Comparison::Less => Err(unsupported()),
        };
        Ok::<Vec2, FeatureError>(Vec2::new(along(d.at(1, 0).length())?, along(d.at(0, 1).length())?))
    };
    let of_face = target.uv_box();
    let far = step(of_face.center(), length)?;
    let search = surface.principal_region(Box2::new(of_face.min - far, of_face.max + far));
    let chord = END_SAMPLE_CHORD * profile.diagonal();
    let mut crossings: Vec<(Vec2, Vec3)> = Vec::new();
    let Outline::Areas(index, profiles) = ahead.swept.outline else {
        panic!("a sheet has no end on a curved face");
    };
    let place = state.sketch_at(index).sketch.frame().to_world().then(ahead.shift);
    for l in profiles.iter().flat_map(|p| &p.loops) {
        let first = crossings.len();
        for point in l.polygon(chord, END_SAMPLE_ANGLE).points {
            let start = place.apply_point(Vec3::new(point.x, point.y, 0.0));
            let line = Curve::Line(Line::new(start, side));
            let hits = line
                .intersect_surface(&surface, 0.0, length, search, LINEAR_RESOLUTION)
                .map_err(|_| unsupported())?;
            // The first crossing not behind the sketch: a line from where the surface meets the plane of the
            // sketch (where a cylinder touches a plane tangent to it, the rim of a cone flush with it) ends there.
            let first = hits.points.iter().find(|p| match classify(p.t, LINEAR_RESOLUTION) {
                Comparison::Greater | Comparison::Within => true,
                Comparison::Less => false,
            });
            let Some(first) = first else {
                return Err(FeatureError::Parameter(ParameterError::EndNotReached(
                    ahead.swept.names.to_vec(),
                )));
            };
            let uv = match crossings.last() {
                Some(&(previous, _)) => surface.unrolled(first.uv, previous),
                None => first.uv,
            };
            crossings.push((uv, first.position));
        }
        if winds(&surface, &crossings[first..]) {
            return Err(unsupported());
        }
    }
    let hit = Box2::from_points(crossings.iter().map(|&(uv, _)| uv));
    let reach_in_space = Box3::from_points(crossings.iter().map(|&(_, p)| p));
    let grow = END_REGION_MARGIN * reach_in_space.diagonal() + THROUGH_ALL_MARGIN;
    let margin = step(hit.center(), grow)?;
    let (du, dv) = (margin.x, margin.y);
    let (pu, pv) = surface.periods();
    let within_period = |width: f64, margin: f64, period: Option<f64>| match period {
        None => Ok(margin),
        Some(p) => match compare_parameters(width, p) {
            Comparison::Less => Ok(smaller_exact(
                margin,
                (p - width) / 4.0,
                "a margin and a quarter of what the crossings leave of a period, the smaller of which keeps the region \
                 less than a period wide; a tie changes nothing",
            )),
            Comparison::Within | Comparison::Greater => Err(unsupported()),
        },
    };
    let du = within_period(hit.max.x - hit.min.x, du, pu)?;
    let dv = within_period(hit.max.y - hit.min.y, dv, pv)?;
    let mut grown = Box2::new(hit.min - Vec2::new(du, dv), hit.max + Vec2::new(du, dv));
    if let Surface::Sphere(sphere) = &surface {
        // A ray has one crossing per hemisphere. Extending around the silhouette would let the
        // rim on the opposite hemisphere re-enter the tool.
        let meridian = (hit.center().x / PI).round() * PI;
        // A sheet confined to one hemisphere cannot cover crossings on both sides of the silhouette.
        for u in [hit.min.x, hit.max.x] {
            match compare_parameters((u - meridian).abs(), FRAC_PI_2) {
                Comparison::Less => {}
                Comparison::Within | Comparison::Greater => return Err(unsupported()),
            }
        }
        grown.min.x = larger_exact(
            grown.min.x,
            meridian - FRAC_PI_2,
            "intersect the requested longitude interval with the hemisphere of the crossings",
        );
        grown.max.x = smaller_exact(
            grown.max.x,
            meridian + FRAC_PI_2,
            "intersect the requested longitude interval with the hemisphere of the crossings",
        );
        // The polar axis is perpendicular to the extrusion. A ray keeps its height along that axis,
        // so the whole profile bounds the latitudes it can reach even between the sampled crossings.
        // Leave half the remaining clearance in height between each rim and its pole.
        let bounds = ahead.profile_box(state, &sphere.frame().to_world().inverse());
        let radius = sphere.radius();
        let limit = |height: f64| match compare_with_tolerance(height, radius, LINEAR_RESOLUTION) {
            Comparison::Less => Ok(asin((height + radius) / (2.0 * radius))),
            Comparison::Within | Comparison::Greater => Err(unsupported()),
        };
        grown.min.y = larger_exact(
            grown.min.y,
            -limit(-bounds.min.z)?,
            "restrict the proposed margin to the regular latitudes above the lower pole",
        );
        grown.max.y = smaller_exact(
            grown.max.y,
            limit(bounds.max.z)?,
            "restrict the proposed margin to the regular latitudes below the upper pole",
        );
    }
    let domain = surface.domain(grown);
    if domain.limits.iter().flatten().any(|&limit| limit == DomainLimit::Pole) {
        return Err(unsupported());
    }
    let region = domain.range;
    let reach = surface.extent_along(region, side).1 - sketch + THROUGH_ALL_MARGIN;
    Ok(SideEnd::Surface { surface, region, reach })
}

/// True if the crossings of the lines from one loop of a profile, unrolled from one to the next (`crossings`, in the
/// order of the loop), wind around `surface` in a periodic direction: back at the first, the last lies about a period
/// away from it. The loop then encloses a pole (the apex of a cone met along its axis) or the axis of the surface, and
/// the crossings of its inside lie beside those of its boundary, where no region of the parameters bounds them.
fn winds(surface: &Surface, crossings: &[(Vec2, Vec3)]) -> bool {
    let (Some(&(first, _)), Some(&(last, _))) = (crossings.first(), crossings.last()) else {
        return false;
    };
    let closed = surface.unrolled(first, last);
    let (pu, pv) = surface.periods();
    let apart = |a: f64, b: f64, period: Option<f64>| {
        period.is_some_and(|p| match compare_parameters((a - b).abs(), p / 2.0) {
            Comparison::Less => false,
            Comparison::Within | Comparison::Greater => true,
        })
    };
    apart(closed.x, first.x, pu) || apart(closed.y, first.y, pv)
}

/// `surface` as the sheet of an end along `side` lies on it: the same sphere with the axis of its poles across `side`
/// (and u = 0 along it), every other surface as it is. The lines along `side` cross a sphere on its near or far side,
/// around the equator of that frame, so that the region of the sheet stays away from the poles, through which no side
/// of a sheet may run, as when a dome is extruded up to from above. The end lies on the same sphere either way.
fn without_poles_along(surface: &Surface, side: Vec3) -> Surface {
    match surface {
        Surface::Sphere(sphere) => {
            let frame = Frame::new(sphere.frame().origin(), side.any_perpendicular(), side)
                .expect("a direction is no axis across itself");
            Surface::Sphere(Sphere::new(frame, sphere.radius()))
        }
        other => other.clone(),
    }
}

/// The end of a side up to the faces of `bodies` (solids and sheets) moved by `motion`, on the side along `side` from
/// the sketch of `ahead`, with `unreached` for the pieces that meet none: the tool of the side reaches so far along
/// its direction that its far cap lies [`THROUGH_ALL_MARGIN`] beyond the far side of their box along the normal, apart
/// from every face of them by more than any two tolerances.
///
/// # Errors
/// [`ParameterError::EndNotReached`] with the regions of `ahead` if there is no body, or the far side of their box
/// lies behind the plane of the sketch or within [`MAX_LOCAL_TOL`] of it (the bound of the tolerances by which the box
/// of a body flush with the plane sticks out of it).
///
/// # Cost
/// A box per face of every body, plus O(faces of the world) per body to find them.
fn bodies_end(
    ctx: &Regeneration<'_>,
    bodies: Vec<BodyId>,
    unreached: Unreached,
    ahead: &Ahead<'_>,
    side: Course,
    motion: Option<Transform>,
) -> Result<SideEnd, FeatureError> {
    let not_reached = || FeatureError::Parameter(ParameterError::EndNotReached(ahead.swept.names.to_vec()));
    if bodies.is_empty() {
        return Err(not_reached());
    }
    let reached = bodies_box(ctx.input(), &bodies, &Transform::IDENTITY);
    let (_, far) = motion
        .as_ref()
        .map_or(reached, |m| reached.transformed(m))
        .extent_along(side.normal);
    let distance = far - ahead.frame.origin().dot(side.normal);
    match classify(distance, MAX_LOCAL_TOL) {
        Comparison::Greater => Ok(SideEnd::Bodies {
            bodies,
            motion,
            reach: side.length_for(distance + THROUGH_ALL_MARGIN),
            unreached,
        }),
        Comparison::Within | Comparison::Less => Err(not_reached()),
    }
}

/// The drafted tool of `profile` of the sketch in `frame` on `side` of the extrusion along `course`: from the sketch to
/// `reach` along the side, its boundary moving outward by `taper` per unit of distance ([`ToolMotion::Drafted`]). Its
/// caps are named as those of one prism from the second side to the first: `End(regions)` at the far end along n and
/// `Start(regions)` at the sketch, the other way round against n.
///
/// # Preconditions
/// The course is along the normal of the sketch ([`Course::along_normal`]).
///
/// # Errors
/// Those of [`swept_tool`], among them the failures of the draft.
fn drafted_prism(
    ctx: &mut Regeneration<'_>,
    profile: &SketchProfile,
    frame: &Frame,
    course: Course,
    side: Side,
    reach: f64,
    taper: f64,
) -> Result<Tool, FeatureError> {
    assert!(
        course.along_normal,
        "a drafted extrusion goes along the normal of its sketch"
    );
    let motion = ToolMotion::Drafted {
        vector: side.course(course).direction * reach,
        taper,
        reversed: side == Side::Against,
    };
    swept_tool(
        ctx,
        profile,
        &frame.to_world(),
        Plane::new(*frame),
        motion,
        SideFaces::Merged,
    )
}

/// One side of an extrusion: along the direction n or against it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Side {
    /// Along n: the first side, or the only one.
    Along,
    /// Against n: the second side.
    Against,
}

impl Side {
    /// The course of the side of the extrusion along `course`: that course, or the reversed one against it.
    fn course(self, course: Course) -> Course {
        match self {
            Side::Along => course,
            Side::Against => course.reversed(),
        }
    }

    /// The distances (a, b) along n of the tool of the side reaching `length` and starting `behind` behind the sketch:
    /// from −behind along n, or from −length to `behind`, so that its cap at the far end is named as that of one prism
    /// from the second side to the first.
    fn range(self, length: f64, behind: f64) -> (f64, f64) {
        match self {
            Side::Along => (-behind, length),
            Side::Against => (-length, behind),
        }
    }

    /// The role of the faces where the side ends: those of the cap of one prism there.
    fn end_role(self) -> Token {
        match self {
            Side::Along => Token::End,
            Side::Against => Token::Start,
        }
    }
}

/// The tools of `profile` of the sketch in `frame` whose sides end as `sides` says, at least one of them at a surface
/// or at bodies, or with a draft as `tapers` says (step 6 of [`ExtrudeFeature::regenerate`]): every side a prism of its
/// own from the sketch ([`prism`] over [`Side::range`], or [`drafted_prism`]), cut where it ends ([`side_pieces`]); the
/// pieces of both sides united into one tool, or several where they lie apart. A side that finds nothing to go through
/// has no prism.
///
/// A side up to a surface beside a side at a length (or none), neither with a draft, is one prism from the far end of
/// the other side, cut by the sheet alone, which lies ahead of the sketch and so cuts only its own side. A side up to
/// bodies stays a tool of its own, since bodies may lie on both sides of the sketch, and so does a side with a draft,
/// whose neutral plane is the sketch.
///
/// # Errors
/// Those of [`side_pieces`] and of the union.
///
/// # Cost
/// Per side a prism, and for its end a sheet and a boolean or the cut of [`cut_at_bodies`]; one union for more than
/// one piece.
fn bounded_tools(
    ctx: &mut Regeneration<'_>,
    profile: &SketchProfile,
    frame: &Frame,
    course: Course,
    sides: &Sides,
    tapers: &Tapers,
) -> Result<Vec<Tool>, FeatureError> {
    let length = |end: Option<&SideEnd>| match end {
        None | Some(SideEnd::Nothing { .. }) => Some(0.0),
        Some(SideEnd::Length(length)) => Some(*length),
        Some(SideEnd::Surface { .. } | SideEnd::Bodies { .. }) => None,
    };
    let (along, against) = (Some(&sides.along), sides.against.as_ref());
    // A sheet ahead of the sketch cuts only its own side: beside a side at a length both are one prism, from the far
    // end of that side, and only the sheet cuts it.
    let mut pieces = Vec::new();
    let straight = tapers.straight();
    match (along, against) {
        (Some(end @ SideEnd::Surface { .. }), other) if straight && let Some(behind) = length(other) => {
            pieces.extend(side_pieces(
                ctx,
                profile,
                frame,
                course,
                Side::Along,
                end,
                behind,
                None,
            )?);
        }
        (other, Some(end @ SideEnd::Surface { .. })) if straight && let Some(behind) = length(other) => {
            pieces.extend(side_pieces(
                ctx,
                profile,
                frame,
                course,
                Side::Against,
                end,
                behind,
                None,
            )?);
        }
        _ => {
            for (side, end) in [(Side::Along, along), (Side::Against, against)] {
                if let Some(end) = end {
                    pieces.extend(side_pieces(
                        ctx,
                        profile,
                        frame,
                        course,
                        side,
                        end,
                        0.0,
                        tapers.of(side),
                    )?);
                }
            }
        }
    }
    let bodies = if pieces.len() > 1 {
        ctx.boolean(pieces[0], &pieces[1..], BoolOp::Unite)?.bodies
    } else {
        pieces
    };
    Ok(bodies
        .into_iter()
        .map(|body| Tool {
            body,
            marker: marker(ctx, body, &profile.sources),
            regions: profile.sources.clone(),
        })
        .collect())
}

/// The pieces of the tool of `profile` on the side `side` of the extrusion along `course` that ends as `end`, starting
/// `behind` behind the sketch (0, or the length of the other side that the tool takes along), drafted by `taper` where
/// it has one: none for a side that finds nothing to go through; the prism up to a length; the prism up to the reach of
/// a surface or of bodies, cut where the side ends by a sheet on the surface or by the bodies moved by the offset of
/// the end ([`cut_at_bodies`]), its faces there named as the cap of the side. A drafted prism is [`drafted_prism`].
///
/// # Preconditions
/// A side with a draft starts at the sketch: `behind` is 0.
///
/// # Errors
/// Those of [`prism`], [`drafted_prism`] and [`cut_at_bodies`].
#[expect(
    clippy::too_many_arguments,
    reason = "the side, its end and its draft are the parameters of one tool"
)]
fn side_pieces(
    ctx: &mut Regeneration<'_>,
    profile: &SketchProfile,
    frame: &Frame,
    course: Course,
    side: Side,
    end: &SideEnd,
    behind: f64,
    taper: Option<f64>,
) -> Result<Vec<BodyId>, FeatureError> {
    assert!(
        taper.is_none() || compare_exact(behind, 0.0, "a length taken along, 0 where none is") == Ordering::Equal,
        "a drafted side starts at the sketch, its neutral plane"
    );
    let reaching = |ctx: &mut Regeneration<'_>, reach: f64| {
        let (a, b) = side.range(reach, behind);
        let tool = match taper {
            Some(taper) => drafted_prism(ctx, profile, frame, course, side, reach, taper)?.body,
            None => prism(ctx, profile, frame, course.direction, (a, b), SideFaces::Merged)?.body,
        };
        let own = side.course(course);
        let at = Cut {
            start: frame.origin() - own.direction * behind,
            far: frame.origin() + own.direction * reach,
            normal: own.normal,
            name: ctx.created(side.end_role(), profile.sources.clone()),
            regions: &profile.sources,
        };
        Ok::<_, FeatureError>((tool, at))
    };
    match end {
        SideEnd::Nothing { .. } => Ok(Vec::new()),
        SideEnd::Length(length) => Ok(vec![reaching(ctx, *length)?.0]),
        SideEnd::Surface { surface, region, reach } => {
            let (tool, at) = reaching(ctx, *reach)?;
            let corners = vec![
                region.min,
                Vec2::new(region.max.x, region.min.y),
                region.max,
                Vec2::new(region.min.x, region.max.y),
            ];
            let (face, body) = (at.name.clone(), ctx.created(Token::Body, Vec::new()));
            let sheet = ctx
                .operation(OperationKind::SurfaceSheet, |world| {
                    world.surface_sheet(surface.clone(), &[corners], Facing::Outward, face, body)
                })
                .expect("the corners of a region grown by a margin on every side lie apart");
            let pieces = cut_at_bodies(ctx, tool, &[sheet], None, Unreached::Fails, &at);
            ctx.state_mut().world_mut().remove_body(sheet);
            pieces
        }
        SideEnd::Bodies {
            bodies,
            motion,
            reach,
            unreached,
        } => {
            let (tool, at) = reaching(ctx, *reach)?;
            cut_at_bodies(ctx, tool, bodies, motion.as_ref(), *unreached, &at)
        }
    }
}

/// Where the tool of one side is cut.
///
/// Invariants: `normal` has length 1; `start` and `far` lie in the planes of the caps of the tool of the side.
/// Established by [`side_pieces`].
struct Cut<'a> {
    /// A point of the plane where the tool of the side starts: the plane of the sketch, or the far end of the other
    /// side that the tool takes along.
    start: Vec3,
    /// A point of the plane of the far cap of the tool.
    far: Vec3,
    /// The normal of the caps on the side the side goes to, a unit vector: the caps are parallel to the sketch.
    normal: Vec3,
    /// The name of the faces where the side ends ([`Side::end_role`] with the regions).
    name: Name,
    /// The regions of the profile.
    regions: &'a [Name],
}

impl Cut<'_> {
    /// The plane where the tool starts, facing back against the side: the plane in which the cap of a piece of the
    /// tool lies that starts there.
    fn start(&self) -> Plane {
        let across = self.normal.any_perpendicular();
        Plane::new(Frame::new(self.start, -self.normal, across).expect("a perpendicular is no axis along it"))
    }

    /// The plane of the far cap of the tool facing ahead, along the side.
    fn far(&self) -> Plane {
        let across = self.normal.any_perpendicular();
        Plane::new(Frame::new(self.far, self.normal, across).expect("a perpendicular is no axis along it"))
    }
}

/// True if a face of `body` lies in `plane` with its normal along the normal of the plane
/// ([`FaceAlgorithmsFaceRef::lies_in_plane`]).
///
/// # Cost
/// Per face the extent of the face and a closed form for a planar one.
fn touches(ctx: &Regeneration<'_>, body: BodyId, plane: &Plane) -> bool {
    ctx.state()
        .world()
        .body(body)
        .faces()
        .any(|f| f.lies_in_plane(plane) == Some(Orientation::Same))
}

/// The tool `tool` of one side cut where the profile meets the faces of `bodies` next, solids and sheets (the bodies
/// of an end up to bodies, or the sheet on the surface of an end up to a face). The bodies whose box meets the box of
/// the tool cut it into pieces, and of the pieces remain those with a face in the plane where the tool starts, facing
/// back ([`Cut::start`]): along every line from the profile the piece it starts in ends at the first face of a body
/// it meets, the end of the side.
///
/// 1. **Solids** cut the tool into the pieces outside all of them (one subtraction of copies of them all) and those
///    inside each (one intersection per solid, with a copy of it).
/// 2. **Sheets** cut what remains one by one ([`cut_by_sheet`]): a sheet has no inside, so it cuts a piece into the
///    part in front of it and the part behind. A sheet whose rim lies in a piece does not divide it; it waits until
///    the other sheets have cut, since the part with its rim may lie beyond one of them. A sheet that divides nothing
///    when no other sheet cuts any more leaves the tool without an end beside its rim.
///
/// The copies of the bodies are moved by `motion` (the offset of the end), if any, and their faces are named as the
/// end of the side first, so that the pieces carry that name where they end.
/// A remaining piece with a face in the plane of the far cap ([`Cut::far`]) met no face along part of the profile: the
/// side fails, or the piece is left out as `unreached` says, if other pieces meet faces. `bodies` stay as they are.
///
/// # Errors
/// [`ParameterError::EndNotReached`] with the regions of the profile, also for a sheet that does not divide what
/// remains of the tool; the errors of the booleans.
///
/// # Cost
/// The boxes of the tool and of the bodies; for k solids whose boxes meet it k + 1 copies of the tool and 2k copies of
/// solids, k + 1 booleans; per sheet and remaining piece a copy of both and two booleans, once more for a sheet that
/// waits; and per piece a pass over its faces with the extent of every planar one.
fn cut_at_bodies(
    ctx: &mut Regeneration<'_>,
    tool: BodyId,
    bodies: &[BodyId],
    motion: Option<&Transform>,
    unreached: Unreached,
    at: &Cut<'_>,
) -> Result<Vec<BodyId>, FeatureError> {
    let reach = ctx.state().world().body(tool).bounding_box(&Transform::IDENTITY);
    let meeting: Vec<BodyId> = bodies
        .iter()
        .copied()
        .filter(|&b| {
            ctx.state()
                .world()
                .body(b)
                .bounding_box(motion.unwrap_or(&Transform::IDENTITY))
                .intersects(&reach)
        })
        .collect();
    let is_sheet = |ctx: &Regeneration<'_>, b: BodyId| ctx.state().world().body(b).kind() == BodyKind::Sheet;
    let (sheets, solids): (Vec<BodyId>, Vec<BodyId>) = meeting.into_iter().partition(|&b| is_sheet(ctx, b));
    let mut pieces = Vec::new();
    if solids.is_empty() {
        pieces.push(tool);
    } else {
        let outside = ctx.state_mut().world_mut().copy_body(tool);
        pieces.extend(outside_solids(ctx, outside, &solids, motion, Some(&at.name))?);
        for (i, &b) in solids.iter().enumerate() {
            let inside = if i + 1 == solids.len() {
                tool
            } else {
                ctx.state_mut().world_mut().copy_body(tool)
            };
            let copy = named_copy(ctx, b, motion, &at.name);
            pieces.extend(ctx.boolean(inside, &[copy], BoolOp::Intersect)?.bodies);
        }
    }
    let (start, far) = (at.start(), at.far());
    let not_reached = || FeatureError::Parameter(ParameterError::EndNotReached(at.regions.to_vec()));
    let mut kept = starting(ctx, pieces, &start);
    let mut waiting = sheets;
    while !waiting.is_empty() {
        let mut undivided = Vec::new();
        for &sheet in &waiting {
            let mut cut = Vec::new();
            let mut divided = true;
            for piece in kept {
                match cut_by_sheet(ctx, piece, sheet, motion, &at.name)? {
                    Some(parts) => cut.extend(parts),
                    None => {
                        divided = false;
                        cut.push(piece);
                    }
                }
            }
            kept = starting(ctx, cut, &start);
            if !divided {
                undivided.push(sheet);
            }
        }
        if undivided.len() == waiting.len() {
            return Err(not_reached());
        }
        waiting = undivided;
    }
    assert!(
        !kept.is_empty(),
        "every point of the cap of the tool at the sketch lies on a piece, inside a body or outside all"
    );
    let (open, ended): (Vec<BodyId>, Vec<BodyId>) = kept.into_iter().partition(|&p| touches(ctx, p, &far));
    if ended.is_empty() {
        return Err(not_reached());
    }
    if !open.is_empty() {
        match unreached {
            Unreached::Fails => return Err(not_reached()),
            Unreached::LeftOut => {
                for piece in open {
                    ctx.state_mut().world_mut().remove_body(piece);
                }
            }
        }
    }
    Ok(ended)
}

/// Of `pieces` those with a face in the plane `start` where the tool starts, facing back; the others are removed.
///
/// # Cost
/// Per piece a pass over its faces with the extent of every planar one.
fn starting(ctx: &mut Regeneration<'_>, pieces: Vec<BodyId>, start: &Plane) -> Vec<BodyId> {
    let (kept, dropped): (Vec<BodyId>, Vec<BodyId>) = pieces.into_iter().partition(|&p| touches(ctx, p, start));
    for piece in dropped {
        ctx.state_mut().world_mut().remove_body(piece);
    }
    kept
}

/// The piece `piece` of a tool cut by the sheet `sheet` into the part in front of it (a subtraction of a copy of the
/// sheet from a copy of the piece) and the part behind it (an intersection of the piece with another copy), the copies
/// moved by `motion`, if any, and their faces named `name`. A sheet that does not meet the piece leaves it whole, on
/// the side it lies on.
///
/// # Returns
/// The parts, which replace the piece; none if the rim of the sheet lies in the piece, which the sheet does not
/// divide then ([`BooleanError::NotDividing`]): the piece stays as it is.
///
/// # Errors
/// The other errors of the booleans.
///
/// # Cost
/// A copy of the piece, two of the sheet and two booleans.
fn cut_by_sheet(
    ctx: &mut Regeneration<'_>,
    piece: BodyId,
    sheet: BodyId,
    motion: Option<&Transform>,
    name: &Name,
) -> Result<Option<Vec<BodyId>>, FeatureError> {
    let in_front = ctx.state_mut().world_mut().copy_body(piece);
    let copy = named_copy(ctx, sheet, motion, name);
    let mut parts = match ctx.boolean(in_front, &[copy], BoolOp::Subtract) {
        Ok(done) => done.bodies,
        Err(FeatureError::Operation(failure)) if not_dividing(&failure.error) => {
            // The boolean checks the rim before it changes anything: both copies are whole, and of no use.
            let world = ctx.state_mut().world_mut();
            world.remove_body(in_front);
            world.remove_body(copy);
            return Ok(None);
        }
        Err(error) => return Err(error),
    };
    let copy = named_copy(ctx, sheet, motion, name);
    parts.extend(ctx.boolean(piece, &[copy], BoolOp::Intersect)?.bodies);
    Ok(Some(parts))
}

/// True if `error` is that of a boolean whose sheet tool does not divide its target ([`BooleanError::NotDividing`]).
fn not_dividing(error: &OperationError) -> bool {
    match error {
        OperationError::Boolean(boolean) => matches!(**boolean, BooleanError::NotDividing(_)),
        _ => false,
    }
}

/// The failure of Thicken `error` in `world`, with the objects it names there ([`skin_objects`]).
fn thicken_failure(world: &World, error: ThickenError) -> FeatureError {
    let objects = match error {
        ThickenError::Skin(error) => skin_objects(world, error),
        ThickenError::SideFails(edge) => world.edge_name(edge).into_iter().collect(),
        ThickenError::SidesDoNotClose(vertex) => world.vertex_name(vertex).into_iter().collect(),
    };
    FeatureError::Operation(OperationFailure {
        operation: OperationKind::Thicken,
        error: OperationError::Thicken(error),
        objects,
        position: None,
    })
}
