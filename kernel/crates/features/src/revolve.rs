//! The revolve feature: chosen regions of a planar sketch turned about an axis in its plane, one tool body per
//! profile, which becomes a body of its own or is united with, subtracted from or intersected with the bodies of a
//! scope ([`ToolOperation`]); a revolved cut is a revolve with `Remove`.

use std::cmp::Ordering;
use std::f64::consts::TAU;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Curve, CurveEval, Line, Plane};
use pm_naming::{EntityKind, Reference, Token};
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, LINEAR_RESOLUTION, Transform, compare_exact, compare_with_tolerance,
};
use pm_operations::prelude::*;
use pm_sketch::SketchProfile;

use crate::error::{FeatureError, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::parameter::{FeatureParameter, ParameterGeometry, ParameterLocation};
use crate::reference::{Located, Need};
use crate::regeneration::Regeneration;
use crate::tool::{Tool, ToolOperation, cell_name, first_face, profile_center, resolve_regions, sheet, sweep_failure};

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

/// Regions of a planar sketch turned about an axis in its plane.
///
/// Angles are finished numbers in rad: expressions with variables of the part are evaluated by the application
/// before it regenerates the feature.
///
/// Invariant: at least one region reference. Established by [`RevolveFeature::new`].
#[derive(Clone, Debug, PartialEq)]
pub struct RevolveFeature {
    header: FeatureHeader,
    regions: Vec<Reference>,
    axis: Reference,
    extent: RevolveExtent,
    flip: bool,
    operation: ToolOperation,
}

impl RevolveFeature {
    /// A revolution named `name` (e.g. Revolve 1), not suppressed. `axis` is a line of a sketch (often a
    /// construction line of the same sketch) or a straight edge; the turn goes counterclockwise looking against its
    /// direction (from the start to the end of the line, along the edge), the other way with `flip`.
    ///
    /// # Preconditions
    /// At least one region. Every angle is finite; this is checked when the feature regenerates, so that a violation
    /// is a bug caught at the boundary of the feature.
    pub fn new(
        name: pm_naming::Name,
        regions: Vec<Reference>,
        axis: Reference,
        extent: RevolveExtent,
        flip: bool,
        operation: ToolOperation,
    ) -> RevolveFeature {
        assert!(!regions.is_empty(), "a revolution turns at least one region");
        RevolveFeature {
            header: FeatureHeader::new(name),
            regions,
            axis,
            extent,
            flip,
            operation,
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

    /// The references to the regions, each resolved with [`Need::Many`].
    pub fn regions(&self) -> &[Reference] {
        &self.regions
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

    /// What happens to the tool bodies.
    pub fn operation(&self) -> &ToolOperation {
        &self.operation
    }

    /// The references in this order: the regions, the axis, then the scope of the operation.
    pub fn references(&self) -> Vec<&Reference> {
        self.regions
            .iter()
            .chain([&self.axis])
            .chain(self.operation.scope())
            .collect()
    }

    /// Replaces reference number `index` in the order of [`RevolveFeature::references`], when it is refreshed.
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub fn set_reference(&mut self, index: usize, reference: Reference) {
        let references: Vec<&mut Reference> = self
            .regions
            .iter_mut()
            .chain([&mut self.axis])
            .chain(self.operation.scope_mut())
            .collect();
        *references
            .into_iter()
            .nth(index)
            .expect("the index of a reference is below their number") = reference;
    }

    /// Regenerates the revolution:
    ///
    /// 1. **Regions:** every reference resolved with [`Need::Many`]; all hits must be regions of the same sketch.
    /// 2. **Scope:** as for the extrusion ([`ToolOperation::resolve_scope`]).
    /// 3. **Axis:** resolved with [`Need::One`] to an entity of a sketch or an edge; its curve must be a line, the
    ///    axis runs along it (reversed with `flip`).
    /// 4. **Angles:** the start a and the total angle w from the extent: `OneSide(angle)` 0 and angle,
    ///    `TwoSides(first, second)` −second and first + second, `Symmetric(angle)` −angle / 2 and angle. Every angle
    ///    must be above 0; a total within the angular resolution of a full turn is one (exactly 2π: no caps), above it
    ///    the feature fails.
    /// 5. **Profiles:** neighbouring regions joined into one profile.
    /// 6. **Tools, per profile:** the loops carried from the sketch into space and turned by a about the axis, a
    ///    planar sheet from them, the sheet revolved by w into a new body named `Body()` of this feature, the sheet
    ///    removed. The faces are named `Side(entity)`, `Start(regions)` and `End(regions)`; an entity on the axis
    ///    gives no face; edges and vertices stay implicit. Sides on one surface are merged into one face with both
    ///    names ([`Regeneration::merge_swept`]).
    /// 7. **Result** by the operation ([`ToolOperation::apply`]).
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for a region, the axis (also [`crate::ReferenceError::WrongKind`] for anything but
    /// an entity or an edge) or a body of the scope; [`ParameterError::RegionsFromDifferentSketches`];
    /// [`ParameterError::AxisNotStraight`]; [`ParameterError::AngleNotPositive`];
    /// [`ParameterError::AngleAboveFullTurn`]; [`FeatureError::Sketch`] if no profile can be formed or the entity of
    /// the axis gives no curve; [`FeatureError::Operation`] with the errors of the revolution a valid feature can
    /// cause ([`pm_operations::SweepError::AxisNotInPlane`], [`pm_operations::SweepError::CrossesAxis`],
    /// [`pm_operations::SweepError::TooShort`], [`pm_operations::SweepError::Unsupported`]) or of a boolean; those of
    /// [`ToolOperation::apply`].
    ///
    /// # Cost
    /// The profiles of the sketch, per profile segment a transformed curve, a vertex, an edge and a lane of the sheet,
    /// and the revolution, O(segments) objects; then the booleans as for the extrusion.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let (sketch, regions) = resolve_regions(ctx, 0..self.regions.len())?;
        let targets = self.operation.resolve_scope(ctx, self.regions.len() + 1)?;
        let axis = self.resolve_axis(ctx)?;
        let (start, angle) = self.angles()?;
        let entry = ctx.input().sketch_at(sketch);
        let profiles = entry.sketch.profiles(&regions).map_err(FeatureError::Sketch)?;
        let frame = *entry.sketch.frame();
        let turn = Transform::from_rotation_about(axis.origin(), axis.direction(), start);
        let place = frame.to_world().then(&turn);
        let plane = Plane::new(frame.transformed(&turn));
        let mut tools = Vec::with_capacity(profiles.len());
        for profile in &profiles {
            tools.push(tool(ctx, profile, &place, plane, &axis, angle)?);
        }
        self.operation.apply(ctx, &targets, &tools)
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
    /// [`FeatureError::Reference`] for a region or the axis; [`ParameterError::RegionsFromDifferentSketches`];
    /// [`ParameterError::AxisNotStraight`]; [`FeatureError::Sketch`] if the entity of the axis gives no curve.
    ///
    /// # Cost
    /// The resolution of the regions and the axis, and a box per segment of the outer loops of the regions.
    pub fn parameter_locations(&self, ctx: &mut Regeneration<'_>) -> Result<Vec<ParameterLocation>, FeatureError> {
        let (sketch, regions) = resolve_regions(ctx, 0..self.regions.len())?;
        let axis = self.resolve_axis(ctx)?;
        let frame = *ctx.input().sketch_at(sketch).sketch.frame();
        let middle = profile_center(ctx.input(), &frame, &regions);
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

    /// The axis in space, along its line, reversed with `flip`.
    fn resolve_axis(&self, ctx: &mut Regeneration<'_>) -> Result<Line, FeatureError> {
        let index = self.regions.len();
        let kind = self.axis.kind();
        if !matches!(kind, EntityKind::SketchEntity | EntityKind::Edge) {
            return Err(FeatureError::Reference(index, crate::ReferenceError::WrongKind));
        }
        let resolution = ctx.resolve(index, kind, Need::One)?;
        let hit = resolution.hits[0];
        let curve = match hit {
            Located::SketchEntity(sketch, entity) => {
                let entry = ctx.input().sketch_at(sketch);
                let curve = entry.sketch.entity_curve(entity).map_err(FeatureError::Sketch)?;
                curve.map(|c| c.curve.transformed(&entry.sketch.frame().to_world()))
            }
            Located::Edge(edge) => Some(ctx.input().world().edge(edge).curve().clone()),
            _ => panic!("a reference to an entity or an edge resolves to one"),
        };
        let Some(Curve::Line(line)) = curve else {
            return Err(FeatureError::Parameter(ParameterError::AxisNotStraight {
                axis: ctx.input().name_of(hit),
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

/// The tool of one profile: the sheet placed by `place` on `plane`, revolved about `axis` by `angle` into a new
/// body, which is returned with the name of its first face (after the merge of the sides on one surface,
/// [`Regeneration::merge_swept`]) as its marker; the sheet is removed afterwards.
///
/// # Errors
/// [`FeatureError::Operation`] with the error of the revolution.
fn tool(
    ctx: &mut Regeneration<'_>,
    profile: &SketchProfile,
    place: &Transform,
    plane: Plane,
    axis: &Line,
    angle: f64,
) -> Result<Tool, FeatureError> {
    let sheet = sheet(ctx, profile, place, plane);
    let feature = ctx.feature().clone();
    let regions = profile.regions.clone();
    let body = ctx.created(Token::Body, Vec::new());
    let revolved = ctx.operation(OperationKind::Revolve, |world| {
        world.revolve(sheet, axis, angle, body, |world, cell| {
            cell_name(&feature, &regions, None, world, cell)
        })
    });
    let solid = revolved.map_err(|e| sweep_failure(ctx.state().world(), OperationKind::Revolve, e, None))?;
    ctx.merge_swept(solid);
    let marker = first_face(ctx.state().world(), solid);
    ctx.state_mut().world_mut().remove_body(sheet);
    Ok(Tool {
        body: solid,
        marker,
        regions: profile.regions.clone(),
    })
}
