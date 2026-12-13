//! The revolve feature: the profile of a planar sketch turned about an axis in its plane. As a solid, the chosen
//! regions give one tool body per profile, which becomes a body of its own or is united with, subtracted from or
//! intersected with the bodies of a scope ([`crate::ToolOperation`]), a revolved cut being a revolve with `Remove`; as
//! a surface, the contours of the chosen regions and curves give sheets ([`ProfileResult`]).

use std::cmp::Ordering;
use std::f64::consts::TAU;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Curve, CurveEval, Line, Plane};
use pm_naming::Reference;
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, LINEAR_RESOLUTION, Transform, compare_exact, compare_with_tolerance,
};

use crate::axis_choice::AxisChoice;
use crate::error::{FeatureError, ParameterError};
use crate::feature::FeatureHeader;
use crate::parameter::{FeatureParameter, NumberSlot, ParameterGeometry, ParameterLocation};
use crate::reference::Need;
use crate::regeneration::Regeneration;
use crate::tool::{
    CurveSource, OnFaces, ProfileNames, ProfileResult, SideFaces, ToolMotion, profile_center, resolve_profile,
    swept_tool,
};

/// How far a revolution turns, in rad.
#[derive(Clone, Debug, PartialEq)]
pub enum RevolveExtent {
    /// From the sketch about the axis by the angle (against it with `flip`).
    OneSide(f64),
    /// `first` about the axis, `second` the other way.
    TwoSides {
        /// The angle in the direction of the turn.
        first: f64,
        /// The angle against it.
        second: f64,
    },
    /// The total angle, half of it on each side of the sketch.
    Symmetric(f64),
}

/// The profile of a planar sketch turned about an axis in its plane.
///
/// Angles are finished numbers in rad: expressions with variables of the part are evaluated by the application
/// before it regenerates the feature.
///
/// Invariant: at least one reference of the profile. Established by [`RevolveFeature::new`].
#[derive(Clone, Debug, PartialEq)]
pub struct RevolveFeature {
    header: FeatureHeader,
    profile: Vec<Reference>,
    axis: Reference,
    extent: RevolveExtent,
    flip: bool,
    result: ProfileResult,
}

impl RevolveFeature {
    /// A revolution named `name` (e.g. Revolve 1), not suppressed. `axis` is an object that gives a line, as an axis of
    /// a pattern ([`AxisChoice::chosen`]): a line of a sketch (often a construction line of the same sketch) or a
    /// straight edge, a circle, an arc or a circular edge, a face of revolution; the turn goes counterclockwise looking
    /// against the direction of the line (from the start to the end of a line, along an edge, along the normal of a
    /// circle), the other way with `flip`.
    ///
    /// `profile` holds the references to the regions and, for a surface, to the curves ([`ProfileResult`]).
    ///
    /// # Preconditions
    /// At least one reference of the profile. Every angle is finite; this is checked when the feature regenerates,
    /// so that a violation is a bug caught at the boundary of the feature.
    pub fn new(
        name: pm_naming::Name,
        profile: Vec<Reference>,
        axis: Reference,
        extent: RevolveExtent,
        flip: bool,
        result: ProfileResult,
    ) -> RevolveFeature {
        assert!(!profile.is_empty(), "a revolution turns at least one region or curve");
        RevolveFeature {
            header: FeatureHeader::new(name),
            profile,
            axis,
            extent,
            flip,
            result,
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

    /// The numbers the revolution has as it is, to read or write: its angle ([`FeatureParameter::Extent`] of one side
    /// or a symmetric extent, [`FeatureParameter::First`] and [`FeatureParameter::Second`] of two sides), and the
    /// thicknesses of a wall ([`crate::ThinWall`]).
    pub(crate) fn numbers(&mut self) -> Vec<(FeatureParameter, NumberSlot<'_>)> {
        let mut numbers = match &mut self.extent {
            RevolveExtent::OneSide(angle) | RevolveExtent::Symmetric(angle) => {
                vec![(FeatureParameter::Extent, NumberSlot::angle(angle))]
            }
            RevolveExtent::TwoSides { first, second } => vec![
                (FeatureParameter::First, NumberSlot::angle(first)),
                (FeatureParameter::Second, NumberSlot::angle(second)),
            ],
        };
        if let ProfileResult::Thin { wall, .. } = &mut self.result {
            numbers.extend(wall.numbers());
        }
        numbers
    }

    /// Takes the revolution into a mirror image: a reflection reverses the sense of a turn.
    pub(crate) fn reflect(&mut self) {
        self.flip = !self.flip;
    }

    /// The references of the profile, each resolved with [`Need::Many`]: to regions, and for a surface also to
    /// curves, entities of the sketch.
    pub fn profile(&self) -> &[Reference] {
        &self.profile
    }

    /// The reference to the axis, resolved with [`Need::One`].
    pub fn axis(&self) -> &Reference {
        &self.axis
    }

    /// How far the revolution turns.
    pub fn extent(&self) -> &RevolveExtent {
        &self.extent
    }

    /// True if the revolution turns the other way.
    pub fn flip(&self) -> bool {
        self.flip
    }

    /// What the revolution builds: solids and what happens to them, or sheets.
    pub fn result(&self) -> &ProfileResult {
        &self.result
    }

    /// The references in this order: the profile, the axis, then the scope of a solid.
    pub fn references(&self) -> Vec<&Reference> {
        self.profile
            .iter()
            .chain([&self.axis])
            .chain(self.result.scope())
            .collect()
    }

    /// Replaces reference number `index` in the order of [`RevolveFeature::references`], when it is refreshed.
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub fn set_reference(&mut self, index: usize, reference: Reference) {
        let references: Vec<&mut Reference> = self
            .profile
            .iter_mut()
            .chain([&mut self.axis])
            .chain(self.result.scope_mut())
            .collect();
        *references
            .into_iter()
            .nth(index)
            .expect("the index of a reference is below their number") = reference;
    }

    /// Regenerates the revolution:
    ///
    /// 1. **Profile:** every reference resolved with [`Need::Many`] to regions or, for a surface, to regions or curves;
    ///    all hits must lie in the same sketch.
    /// 2. **Scope** of a solid: as for the extrusion ([`crate::ToolOperation`]).
    /// 3. **Axis:** resolved with [`Need::One`] to what an axis of a pattern may be ([`AxisChoice::KINDS`]); the line
    ///    it gives ([`AxisChoice::chosen`]: a line or a straight edge along it, the axis of a circle, an arc or a
    ///    circular edge, the axis of a face of revolution), reversed with `flip`.
    /// 4. **Angles:** the start a and the total angle w from the extent: `OneSide(angle)` 0 and angle,
    ///    `TwoSides(first, second)` −second and first + second, `Symmetric(angle)` −angle / 2 and angle. Every angle
    ///    must be above 0; a total within the angular resolution of a full turn is one (exactly 2π: no caps), above it
    ///    the feature fails.
    /// 5. **Profiles** of a solid: neighbouring regions joined into one profile. **Contours** of a surface
    ///    ([`pm_sketch::Sketch::contours`]): the loops of those profiles, and the chosen curves chained where they share
    ///    a point.
    /// 6. **Tools** of a solid, per profile: the loops carried from the sketch into space and turned by a about the
    ///    axis, a planar sheet from them, the sheet revolved by w ([`swept_tool`]). The faces are named `Side(entity)`,
    ///    `Start(regions)` and `End(regions)`; an entity on the axis gives no face. **Sheets** of a surface: the
    ///    contours carried and turned the same way, their curves revolved by w ([`CurveSource::sheets`]), a sheet per
    ///    connected piece, each a new body: an entity on the axis gives nothing, and a contour falls into the pieces
    ///    beside it, e.g. a half circle closed by a line on the axis gives the sphere alone. The faces are named
    ///    `Side(entity)`, the edges at the start and the end of a turn that is not full `StartEdge(entity)` and
    ///    `EndEdge(entity)`, the edges beside an open contour `SideEdge(point)`.
    /// 7. **Result** of a solid by the operation ([`crate::ToolOperation`]).
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for a reference of the profile (a curve in the profile of a solid is of the wrong
    /// kind), the axis (also [`crate::ReferenceError::WrongKind`] for anything but an edge, an entity of a sketch, a
    /// face or a construction plane) or a body of the scope; [`ParameterError::ProfileFromDifferentSketches`];
    /// [`ParameterError::NoAxisLine`] for an axis that gives no line; [`ParameterError::AngleNotPositive`];
    /// [`ParameterError::AngleAboveFullTurn`]; [`FeatureError::Sketch`] if no profile or contour can be formed or the
    /// entity of the axis gives no curve; [`FeatureError::Operation`] with the errors of the revolution a valid
    /// feature can cause ([`pm_operations::SweepError::CrossesAxis`],
    /// [`pm_operations::SweepError::TooShort`], [`pm_operations::SweepError::Unsupported`], and for a surface
    /// [`pm_operations::SweepError::TouchesAxis`]) or of a boolean; those of the operation of a solid.
    ///
    /// # Cost
    /// The profiles of the sketch, per profile segment a transformed curve, a vertex, an edge and a lane of the sheet,
    /// and the revolution, O(segments) objects; then the booleans as for the extrusion.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let profile = self.resolve_profile(ctx)?;
        let targets = self.result.resolve_scope(ctx, self.first_scope())?;
        let axis = self.resolve_axis(ctx)?;
        let (start, angle) = self.angles()?;
        let entry = ctx.input().sketch_at(profile.sketch);
        let frame = *entry.sketch.frame();
        let turn = Transform::from_rotation_about(axis.origin(), axis.direction(), start);
        let place = frame.to_world().then(&turn);
        let plane = Plane::new(frame.transformed(&turn));
        let motion = ToolMotion::Revolve(&axis, angle);
        match &self.result {
            ProfileResult::Solid(operation) | ProfileResult::Thin { operation, .. } => {
                let profiles = self.result.profiles(&entry.sketch, &profile)?;
                let tools = profiles
                    .iter()
                    .map(|profile| swept_tool(ctx, profile, &place, plane, motion, SideFaces::Merged))
                    .collect::<Result<Vec<_>, _>>()?;
                operation.apply(ctx, &targets, &tools)
            }
            ProfileResult::Surface => {
                let contours = entry
                    .sketch
                    .contours(&profile.regions, &profile.entities)
                    .map_err(FeatureError::Sketch)?;
                let source = CurveSource::Sketch {
                    contours,
                    to_world: place,
                };
                source.sheets(ctx, &Transform::IDENTITY, plane, false, motion)?;
                Ok(())
            }
        }
    }

    /// The regions and the curves of the profile, all of one sketch ([`resolve_profile`]).
    fn resolve_profile(&self, ctx: &mut Regeneration<'_>) -> Result<ProfileNames, FeatureError> {
        resolve_profile(
            ctx,
            0..self.profile.len(),
            self.result.profile_kinds(),
            OnFaces::Refused,
        )
    }

    /// The index of the reference to the axis in the order of [`RevolveFeature::references`].
    fn axis_index(&self) -> usize {
        self.profile.len()
    }

    /// The index of the first reference of the scope in the order of [`RevolveFeature::references`].
    pub(crate) fn first_scope(&self) -> usize {
        self.axis_index() + 1
    }

    /// Where the angles of the extent lie in `ctx`'s input ([`crate::Feature::parameter_locations`]): each on the circle
    /// that the middle of the profile ([`profile_center`]) runs on about the axis of step 3 of
    /// [`RevolveFeature::regenerate`], so that the point at an angle lies on the plane where that side ends:
    /// `OneSide` the angle as [`FeatureParameter::Extent`] about the axis; `TwoSides` the first angle about the axis
    /// and the second about the reversed axis; `Symmetric` the total angle about the axis at half the rate, the end of
    /// the side in the direction of the turn. None if the middle of the profile lies on the axis (within the linear
    /// resolution): it does not move on a circle there.
    ///
    /// Each location is the circle of [`ParameterGeometry::angular`].
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for the profile or the axis; [`ParameterError::ProfileFromDifferentSketches`];
    /// [`ParameterError::NoAxisLine`]; [`FeatureError::Sketch`] if the entity of the axis gives no curve.
    ///
    /// # Cost
    /// The resolution of the profile and the axis, a box per segment of the outer loops of the regions and one per
    /// curve.
    pub fn parameter_locations(&self, ctx: &mut Regeneration<'_>) -> Result<Vec<ParameterLocation>, FeatureError> {
        let profile = self.resolve_profile(ctx)?;
        let axis = self.resolve_axis(ctx)?;
        let frame = *ctx.input().sketch_at(profile.sketch).sketch.frame();
        let middle = profile_center(ctx.input(), &frame, &profile.all());
        let (t, _) = Curve::Line(axis).project(middle, f64::NEG_INFINITY, f64::INFINITY);
        let center = axis.eval(t);
        if middle.coincides(center, LINEAR_RESOLUTION) {
            return Ok(Vec::new());
        }
        let about = |parameter, axis, rate| {
            ParameterGeometry::angular(center, axis, middle - center, rate)
                .map(|geometry| ParameterLocation { parameter, geometry })
        };
        let direction = axis.direction();
        let locations = match self.extent {
            RevolveExtent::OneSide(_) => vec![about(FeatureParameter::Extent, direction, 1.0)],
            RevolveExtent::TwoSides { .. } => vec![
                about(FeatureParameter::First, direction, 1.0),
                about(FeatureParameter::Second, -direction, 1.0),
            ],
            RevolveExtent::Symmetric(_) => vec![about(FeatureParameter::Extent, direction, 0.5)],
        };
        Ok(locations.into_iter().flatten().collect())
    }

    /// The axis in space, the line its object gives ([`AxisChoice::chosen`]), reversed with `flip`.
    fn resolve_axis(&self, ctx: &mut Regeneration<'_>) -> Result<Line, FeatureError> {
        let index = self.axis_index();
        let input = ctx.input();
        let (chosen, object) = AxisChoice::On(self.axis.clone())
            .chosen(input, |_| ctx.resolve_among(index, &AxisChoice::KINDS, Need::One))?;
        let Some(line) = chosen.and_then(|axis| axis.line()) else {
            return Err(FeatureError::Parameter(ParameterError::NoAxisLine {
                object: object.expect("an object of the model chosen as the axis has a name"),
            }));
        };
        Ok(if self.flip {
            Line::new(line.origin(), -line.direction())
        } else {
            line
        })
    }

    /// The start angle and the total angle of the turn, the total exactly 2π for a full turn.
    fn angles(&self) -> Result<(f64, f64), FeatureError> {
        let positive = |angle: f64| {
            assert!(angle.is_finite(), "the angles of a revolution are finite, got {angle}");
            let given = compare_exact(
                angle,
                0.0,
                "an angle as the user gave it, checked against the rule of the parameter: an angle of 0 turns nothing",
            );
            if given == Ordering::Greater {
                Ok(angle)
            } else {
                Err(FeatureError::Parameter(ParameterError::AngleNotPositive { angle }))
            }
        };
        let (start, total) = match self.extent {
            RevolveExtent::OneSide(angle) => (0.0, positive(angle)?),
            RevolveExtent::TwoSides { first, second } => (-positive(second)?, positive(first)? + second),
            RevolveExtent::Symmetric(angle) => (-positive(angle)? / 2.0, angle),
        };
        // A total within the angular resolution of a full turn is a full turn, exactly 2π.
        match compare_with_tolerance(total, TAU, ANGULAR_RESOLUTION) {
            Comparison::Less => Ok((start, total)),
            Comparison::Within => Ok((start, TAU)),
            Comparison::Greater => Err(FeatureError::Parameter(ParameterError::AngleAboveFullTurn {
                angle: total,
            })),
        }
    }
}
