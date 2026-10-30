//! The extrude feature: chosen regions of a planar sketch extruded perpendicular to its plane, one tool body per
//! profile, which becomes a body of its own or is united with, subtracted from or intersected with the bodies of a
//! scope ([`ToolOperation`]).

use std::cmp::Ordering;

use pm_geometry::{Frame, Plane};
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{Comparison, Transform, Vec3, classify, compare_exact};
use pm_operations::prelude::*;
use pm_sketch::SketchProfile;

use crate::error::{FeatureError, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::parameter::{FeatureParameter, ParameterGeometry, ParameterLocation};
use crate::reference::{Located, Need};
use crate::regeneration::Regeneration;
use crate::tool::{Tool, ToolOperation, cell_name, profile_center, resolve_regions, sheet, sweep_failure};

/// Where one side of an extrusion ends.
#[derive(Clone, Debug, PartialEq)]
pub enum EndCondition {
    /// At this distance from the sketch, in mm, above 0.
    Blind(f64),
    /// At the plane through the vertex parallel to the sketch, resolved with [`Need::One`].
    UpToVertex(Reference),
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

/// Regions of a planar sketch extruded perpendicular to its plane.
///
/// Lengths are finished numbers: expressions with variables of the part are evaluated by the application before it
/// regenerates the feature.
///
/// Invariant: at least one region reference. Established by [`ExtrudeFeature::new`].
#[derive(Clone, Debug, PartialEq)]
pub struct ExtrudeFeature {
    header: FeatureHeader,
    regions: Vec<Reference>,
    extent: ExtrudeExtent,
    flip: bool,
    operation: ToolOperation,
}

impl ExtrudeFeature {
    /// An extrusion named `name` (e.g. Extrude 1, drawn with [`crate::Part::new_feature_name`]), not suppressed.
    /// `flip` extrudes against the normal of the sketch instead of along it.
    ///
    /// # Preconditions
    /// At least one region. Every length is finite; this is checked when the feature regenerates, so that a violation
    /// is a bug caught at the boundary of the feature.
    pub fn new(
        name: Name,
        regions: Vec<Reference>,
        extent: ExtrudeExtent,
        flip: bool,
        operation: ToolOperation,
    ) -> ExtrudeFeature {
        assert!(!regions.is_empty(), "an extrusion extrudes at least one region");
        ExtrudeFeature {
            header: FeatureHeader::new(name),
            regions,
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

    /// How far the extrusion goes.
    pub fn extent(&self) -> &ExtrudeExtent {
        &self.extent
    }

    /// True if the extrusion goes against the normal of the sketch.
    pub fn flip(&self) -> bool {
        self.flip
    }

    /// What happens to the tool bodies.
    pub fn operation(&self) -> &ToolOperation {
        &self.operation
    }

    /// The end conditions in the order of the references: `end` or `first`, then `second`.
    fn ends(&self) -> Vec<&EndCondition> {
        match &self.extent {
            ExtrudeExtent::OneSide(end) => vec![end],
            ExtrudeExtent::TwoSides { first, second } => vec![first, second],
            ExtrudeExtent::Symmetric(_) => Vec::new(),
        }
    }

    /// The references in this order: the regions, then the vertices of the end conditions (first `end` or `first`,
    /// then `second`), then the scope of the operation.
    pub fn references(&self) -> Vec<&Reference> {
        let vertices = self.ends().into_iter().filter_map(|end| match end {
            EndCondition::UpToVertex(vertex) => Some(vertex),
            EndCondition::Blind(_) => None,
        });
        self.regions
            .iter()
            .chain(vertices)
            .chain(self.operation.scope())
            .collect()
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
        let vertices = ends.into_iter().filter_map(|end| match end {
            EndCondition::UpToVertex(vertex) => Some(vertex),
            EndCondition::Blind(_) => None,
        });
        self.regions
            .iter_mut()
            .chain(vertices)
            .chain(self.operation.scope_mut())
            .collect()
    }

    /// Regenerates the extrusion:
    ///
    /// 1. **Regions:** every reference resolved with [`Need::Many`]; all hits must be regions of the same sketch.
    /// 2. **Scope:** for `Add`, `Remove` and `Intersect` every reference resolved with [`Need::Many`] to bodies, double
    ///    hits removed, ordered by their names (not by the order of the references: the first is the target of a union
    ///    and keeps its name, which must not depend on the order the user clicked); every body a solid.
    /// 3. **Profiles:** neighbouring regions joined into one profile, their common boundary gone.
    /// 4. **Direction:** n is the z axis of the sketch, reversed with `flip`.
    /// 5. **Lengths:** the distances a < b of start and end along n from the extent: `OneSide(end)` 0 and L(end),
    ///    `TwoSides(first, second)` −L(second) and L(first), `Symmetric(length)` ∓length / 2. L of a blind end is its
    ///    length; L of an end up to a vertex is the distance of the point of the vertex from the plane of the sketch,
    ///    measured in the direction its side points to.
    /// 6. **Tools, per profile:** the loops carried from the sketch into space and moved by a · n, a planar sheet from
    ///    them on the moved plane of the sketch, the sheet extruded by (b − a) · n into a new body named `Body()` of
    ///    this feature, the sheet removed. The faces are named `Side(entity)`, `Start(regions)` and `End(regions)`,
    ///    the regions those of the profile, whatever the operation; edges and vertices stay implicit and are named
    ///    after their faces at the end of the feature. Sides on one surface (two lines in a row, two arcs of one
    ///    circle) are merged into one face with both names ([`Regeneration::merge_swept`]).
    /// 7. **Result** by the operation:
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
    /// [`FeatureError::Reference`] for a region, a vertex or a body of the scope;
    /// [`ParameterError::RegionsFromDifferentSketches`]; [`ParameterError::EmptyScope`]; [`ParameterError::NotSolid`];
    /// [`FeatureError::Sketch`] if no profile can be formed; [`ParameterError::LengthNotPositive`] for a blind or
    /// symmetric length not above 0; [`ParameterError::EndOnWrongSide`] for a vertex not on the side it ends;
    /// [`FeatureError::Operation`] with [`SweepError::TooShort`] if the height lies below the minimum size, or with
    /// the error of a boolean; [`ParameterError::NoContact`], [`ParameterError::NothingRemoved`] and
    /// [`ParameterError::NoOverlap`] for an operation without effect. The other failures of the operations a valid
    /// feature cannot cause; they are bugs.
    ///
    /// # Cost
    /// The profiles of the sketch, then per profile segment a transformed curve, a vertex, an edge and a lane of the
    /// sheet, and the extrusion: O(segments) objects. Then the booleans, and for `Remove` with k bodies k − 1 copies
    /// of every tool, for `Intersect` with m profiles m − 1 copies of every body of the scope.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let (sketch, regions) = resolve_regions(ctx, 0..self.regions.len())?;
        let targets = self
            .operation
            .resolve_scope(ctx, self.references().len() - self.operation.scope().len())?;
        let entry = ctx.input().sketch_at(sketch);
        let profiles = entry.sketch.profiles(&regions).map_err(FeatureError::Sketch)?;
        let frame = *entry.sketch.frame();
        let normal = self.direction(&frame);
        let (a, b) = self.lengths(ctx, &frame, normal)?;
        let mut tools = Vec::with_capacity(profiles.len());
        for profile in &profiles {
            tools.push(tool(ctx, &frame, profile, normal * a, normal * (b - a))?);
        }
        self.operation.apply(ctx, &targets, &tools)
    }

    /// Where the lengths of the extent lie in `ctx`'s input ([`crate::Feature::parameter_locations`]): each on the line
    /// from the middle of the profile ([`profile_center`]) along the direction n of step 4 of
    /// [`ExtrudeFeature::regenerate`], so that the point at a length lies on the plane where that side ends:
    /// `OneSide` a blind end as [`FeatureParameter::Extent`] along n; `TwoSides` a blind first end along n and a blind
    /// second end against it; `Symmetric` the total length along n at half the rate, the end of the side along n. An
    /// end up to a vertex has no length and no location.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for a region; [`ParameterError::RegionsFromDifferentSketches`].
    ///
    /// # Cost
    /// The resolution of the regions and a box per segment of their outer loops.
    pub fn parameter_locations(&self, ctx: &mut Regeneration<'_>) -> Result<Vec<ParameterLocation>, FeatureError> {
        let (sketch, regions) = resolve_regions(ctx, 0..self.regions.len())?;
        let frame = *ctx.input().sketch_at(sketch).sketch.frame();
        let origin = profile_center(ctx.input(), &frame, &regions);
        let normal = self.direction(&frame);
        let along = |parameter, direction, rate| ParameterLocation {
            parameter,
            geometry: ParameterGeometry::linear(origin, direction, rate),
        };
        let blind = |end: &EndCondition| matches!(end, EndCondition::Blind(_));
        Ok(match &self.extent {
            ExtrudeExtent::OneSide(end) => blind(end)
                .then(|| along(FeatureParameter::Extent, normal, 1.0))
                .into_iter()
                .collect(),
            ExtrudeExtent::TwoSides { first, second } => [
                blind(first).then(|| along(FeatureParameter::First, normal, 1.0)),
                blind(second).then(|| along(FeatureParameter::Second, -normal, 1.0)),
            ]
            .into_iter()
            .flatten()
            .collect(),
            ExtrudeExtent::Symmetric(_) => vec![along(FeatureParameter::Extent, normal, 0.5)],
        })
    }

    /// The direction n of the extrusion: the z axis of the sketch in `frame`, reversed with `flip`.
    fn direction(&self, frame: &Frame) -> Vec3 {
        if self.flip { -frame.z() } else { frame.z() }
    }

    /// The distances (a, b) of start and end along `normal`, a < b.
    fn lengths(&self, ctx: &mut Regeneration<'_>, frame: &Frame, normal: Vec3) -> Result<(f64, f64), FeatureError> {
        let first_vertex = self.regions.len();
        match &self.extent {
            ExtrudeExtent::OneSide(end) => Ok((0.0, side_length(ctx, end, first_vertex, frame, normal)?)),
            ExtrudeExtent::TwoSides { first, second } => {
                let after_first = first_vertex + usize::from(matches!(first, EndCondition::UpToVertex(_)));
                let b = side_length(ctx, first, first_vertex, frame, normal)?;
                let a = side_length(ctx, second, after_first, frame, -normal)?;
                Ok((-a, b))
            }
            ExtrudeExtent::Symmetric(length) => {
                positive(*length)?;
                Ok((-length / 2.0, length / 2.0))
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

/// L of one end condition: its length, or the distance of the vertex from the plane of the sketch in the direction
/// `side` of its side. `reference` is the index of the reference of the vertex.
fn side_length(
    ctx: &mut Regeneration<'_>,
    end: &EndCondition,
    reference: usize,
    frame: &Frame,
    side: Vec3,
) -> Result<f64, FeatureError> {
    match end {
        EndCondition::Blind(length) => positive(*length),
        EndCondition::UpToVertex(_) => {
            let resolution = ctx.resolve(reference, EntityKind::Vertex, Need::One)?;
            let Located::Vertex(v) = resolution.hits[0] else {
                panic!("a reference to a vertex resolves to vertices");
            };
            let vertex = ctx.input().world().vertex(v);
            let distance = (vertex.point() - frame.origin()).dot(side);
            // A vertex within its tolerance of the plane of the sketch lies on neither side: no length to extrude.
            match classify(distance, vertex.tolerance()) {
                Comparison::Greater => Ok(distance),
                Comparison::Less | Comparison::Within => Err(FeatureError::Parameter(ParameterError::EndOnWrongSide {
                    vertex: ctx.input().name_of(resolution.hits[0]),
                    distance,
                })),
            }
        }
    }
}

/// The tool of one profile: the sheet at `start` (the offset of the start from the sketch), extruded by `vector` into
/// a new body, which is returned with its cap at the start as its marker; the sheet is removed afterwards, the sides
/// on one surface are merged ([`Regeneration::merge_swept`]).
///
/// # Errors
/// [`FeatureError::Operation`] with [`pm_operations::SweepError::TooShort`].
fn tool(
    ctx: &mut Regeneration<'_>,
    frame: &Frame,
    profile: &SketchProfile,
    start: Vec3,
    vector: Vec3,
) -> Result<Tool, FeatureError> {
    let shift = Transform::from_translation(start);
    let plane = Plane::new(frame.transformed(&shift));
    let sheet = sheet(ctx, profile, &frame.to_world().then(&shift), plane);
    let feature = ctx.feature().clone();
    let regions = profile.regions.clone();
    let body = ctx.created(Token::Body, Vec::new());
    let extruded = ctx.operation(OperationKind::Extrude, |world| {
        world.extrude(sheet, vector, body, |world, cell| {
            cell_name(&feature, &regions, None, world, cell)
        })
    });
    let solid = extruded.map_err(|e| sweep_failure(ctx.state().world(), OperationKind::Extrude, e, None))?;
    ctx.merge_swept(solid);
    ctx.state_mut().world_mut().remove_body(sheet);
    Ok(Tool {
        body: solid,
        marker: ctx.created(Token::Start, profile.regions.clone()),
        regions: profile.regions.clone(),
    })
}
