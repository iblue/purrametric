//! The extrude feature: chosen regions of a planar sketch extruded perpendicular to its plane, one tool body per
//! profile, which becomes a body of its own or is united with, subtracted from or intersected with the bodies of a
//! scope ([`ToolOperation`]).

use std::cmp::Ordering;

use pm_analysis::prelude::*;
use pm_geometry::{Frame, Plane};
use pm_naming::{EntityKind, Name, Reference};
use pm_numerics::{Box3, Comparison, MAX_LOCAL_TOL, MIN_FEATURE_FACTOR, Transform, Vec3, classify, compare_exact};
use pm_topology::BodyId;

use crate::error::{FeatureError, ParameterError};
use crate::feature::FeatureHeader;
use crate::parameter::{FeatureParameter, ParameterGeometry, ParameterLocation};
use crate::reference::{Located, Need};
use crate::regeneration::Regeneration;
use crate::tool::{ToolMotion, ToolOperation, profile_center, resolve_regions, swept_tool};

/// What an end through all adds to the diagonal of the box of the part and the profiles, in mm: the minimum size of an
/// edge at the largest local tolerance ([`MIN_FEATURE_FACTOR`] · [`MAX_LOCAL_TOL`], 10⁻² mm). So the end lies apart
/// from every face of the part by more than the sum of any two tolerances, also where the diagonal is exactly the
/// distance to the far side (a part flat in the direction across the sketch), and the piece of a tool beyond the part
/// has edges no check refuses. Its value is measured too, see [`EndCondition::ThroughAll`].
pub const THROUGH_ALL_MARGIN: f64 = MIN_FEATURE_FACTOR * MAX_LOCAL_TOL;

/// Where one side of an extrusion ends.
#[derive(Clone, Debug, PartialEq)]
pub enum EndCondition {
    /// At this distance from the sketch, in mm, above 0.
    Blind(f64),
    /// At the plane through the vertex parallel to the sketch, resolved with [`Need::One`].
    UpToVertex(Reference),
    /// Through every body the extrusion can reach: at the plane parallel to the sketch at the distance of the diagonal
    /// of the box of every body of the state before the feature and the regions of the feature, plus
    /// [`THROUGH_ALL_MARGIN`]. The length is derived at every regeneration and never stored, so that it follows the
    /// part.
    ///
    /// Decision for the length: only a union or a new body keeps the piece of the tool beyond the part, and there the
    /// length is the shape, so it is the one the references of the library hold. Measured on the parts of the data set
    /// that add or create through all: of 13 that build, 11 now have the figures of their references and none had them
    /// before. The tool ends at this distance within the accuracy of the export (library part 00004241: 320.8631 mm
    /// against a diagonal of 320.8531 mm), whichever bodies the feature changes, e.g. library part 00034275, whose
    /// diagonal holds a body the feature leaves alone, and 00864427, whose profile sticks out of the part and widens
    /// the box. Rejected: the far side of the box of the scope plus a hundredth of its diagonal, which built all of
    /// them with a shorter tool. The diagonal contains the distance from the sketch to the far side
    /// of every body, since the box holds both, so the end lies beyond the part as a cut or an intersection needs.
    ///
    /// Decision for the end: a length from the box, not an extrusion to the edge of the model space trimmed at the
    /// part afterwards. The box is cheap and conservative (it encloses every body).
    ///
    /// Decision for a side that finds nothing to go through (the bodies lie behind the sketch or in its plane): alone
    /// the extrusion has no length and fails, beside another side the side ends at the sketch. So two sides through
    /// all cut through the part on whichever side of the sketch it lies, as the user means by it. Rejected: failing
    /// for that side as for a vertex on the wrong side, which would make a cut through all in both directions depend
    /// on where the sketch lies.
    ///
    /// Through all on both sides stands for a symmetric extrusion through all as well: the end of a side through all
    /// is no dimension of the design, so making the shorter side as long as the longer one would change no cut or
    /// intersection, and `Symmetric` stays a total length.
    ThroughAll,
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
            EndCondition::Blind(_) | EndCondition::ThroughAll => None,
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
            EndCondition::Blind(_) | EndCondition::ThroughAll => None,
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
    ///    measured in the direction its side points to; L of an end through all is the diagonal of the box of every
    ///    body of the state before the feature and the regions, plus [`THROUGH_ALL_MARGIN`] (see
    ///    [`EndCondition::ThroughAll`]). Where the far side of the bodies it goes through (those of the scope, for a
    ///    new body every body) lies behind the plane of the sketch or in it, the side through all finds nothing to go
    ///    through: alone it has no length, beside another side its L is 0, so that two sides through all go through
    ///    the part on whichever side it lies.
    /// 6. **Tools, per profile:** the loops carried from the sketch into space and moved by a · n, a planar sheet from
    ///    them on the moved plane of the sketch, the sheet extruded by (b − a) · n ([`swept_tool`]). The faces are
    ///    named `Side(entity)`, `Start(regions)` and `End(regions)`.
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
    /// symmetric length not above 0; [`ParameterError::EndOnWrongSide`] for a vertex behind the sketch and
    /// [`ParameterError::EndInSketchPlane`] for one in its plane; [`ParameterError::NoBodyToGoThrough`] for an end
    /// through all of a new body in a part without bodies, [`ParameterError::BodiesBehindSketch`] for one side through
    /// all, or two, that find nothing to go through;
    /// [`FeatureError::Operation`] with [`SweepError::TooShort`] if the height lies below the minimum size, or with
    /// the error of a boolean; [`ParameterError::NoContact`], [`ParameterError::NothingRemoved`] and
    /// [`ParameterError::NoOverlap`] for an operation without effect. The other failures of the operations a valid
    /// feature cannot cause; they are bugs.
    ///
    /// # Cost
    /// The profiles of the sketch; per end through all a box per face of every body and per segment of the outer loops
    /// of the regions; then per profile
    /// segment a transformed curve, a vertex, an edge and a lane of the sheet, and the extrusion: O(segments) objects.
    /// Then the booleans, and for `Remove` with k bodies k − 1 copies of every tool, for `Intersect` with m profiles
    /// m − 1 copies of every body of the scope.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let (sketch, regions) = resolve_regions(ctx, 0..self.regions.len())?;
        let targets = self
            .operation
            .resolve_scope(ctx, self.references().len() - self.operation.scope().len())?;
        let entry = ctx.input().sketch_at(sketch);
        let profiles = entry.sketch.profiles(&regions).map_err(FeatureError::Sketch)?;
        let frame = *entry.sketch.frame();
        let normal = self.direction(&frame);
        let (a, b) = self.lengths(ctx, &frame, normal, &regions, &targets)?;
        let shift = Transform::from_translation(normal * a);
        let place = frame.to_world().then(&shift);
        let plane = Plane::new(frame.transformed(&shift));
        let motion = ToolMotion::Extrude(normal * (b - a));
        let tools = profiles
            .iter()
            .map(|profile| swept_tool(ctx, profile, &place, plane, motion))
            .collect::<Result<Vec<_>, _>>()?;
        self.operation.apply(ctx, &targets, &tools)
    }

    /// Where the lengths of the extent lie in `ctx`'s input ([`crate::Feature::parameter_locations`]): each on the line
    /// from the middle of the profile ([`profile_center`]) along the direction n of step 4 of
    /// [`ExtrudeFeature::regenerate`], so that the point at a length lies on the plane where that side ends:
    /// `OneSide` a blind end as [`FeatureParameter::Extent`] along n; `TwoSides` a blind first end along n and a blind
    /// second end against it; `Symmetric` the total length along n at half the rate, the end of the side along n. An
    /// end up to a vertex or through all has no length and no location.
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

    /// The distances (a, b) of start and end along `normal`, a < b. `regions` are the resolved regions of the feature,
    /// `targets` the bodies of the scope.
    fn lengths(
        &self,
        ctx: &mut Regeneration<'_>,
        frame: &Frame,
        normal: Vec3,
        regions: &[Name],
        targets: &[BodyId],
    ) -> Result<(f64, f64), FeatureError> {
        let first_vertex = self.regions.len();
        let through = match self.operation {
            ToolOperation::NewBody => ctx.input().bodies(),
            ToolOperation::Add(_) | ToolOperation::Remove(_) | ToolOperation::Intersect(_) => targets,
        };
        let behind = |distance| FeatureError::Parameter(ParameterError::BodiesBehindSketch { distance });
        let through = Through {
            bodies: through,
            regions,
        };
        match &self.extent {
            ExtrudeExtent::OneSide(end) => match side_length(ctx, end, first_vertex, frame, normal, &through)? {
                SideLength::Length(b) => Ok((0.0, b)),
                SideLength::Nothing { distance } => Err(behind(distance)),
            },
            ExtrudeExtent::TwoSides { first, second } => {
                let after_first = first_vertex + usize::from(matches!(first, EndCondition::UpToVertex(_)));
                let b = side_length(ctx, first, first_vertex, frame, normal, &through)?;
                let a = side_length(ctx, second, after_first, frame, -normal, &through)?;
                match (a, b) {
                    (SideLength::Length(a), SideLength::Length(b)) => Ok((-a, b)),
                    (SideLength::Nothing { .. }, SideLength::Length(b)) => Ok((0.0, b)),
                    (SideLength::Length(a), SideLength::Nothing { .. }) => Ok((-a, 0.0)),
                    (SideLength::Nothing { .. }, SideLength::Nothing { distance }) => Err(behind(distance)),
                }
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

/// L of one side, or that an end through all finds nothing to go through on it.
#[derive(Clone, Copy, Debug)]
enum SideLength {
    /// The length of the side, above 0.
    Length(f64),
    /// An end through all whose bodies lie behind the plane of the sketch or in it.
    Nothing {
        /// The distance of the far side of their box from the plane, with sign, in the direction of the side.
        distance: f64,
    },
}

/// What an end through all is derived from.
#[derive(Clone, Copy)]
struct Through<'a> {
    /// The bodies it goes through: those of the scope, for a new body every body of the state before the feature.
    bodies: &'a [BodyId],
    /// The resolved regions of the feature.
    regions: &'a [Name],
}

/// L of an end through all (see [`EndCondition::ThroughAll`]): the diagonal of the box of every body of the state
/// before the feature and the regions of `through`, plus [`THROUGH_ALL_MARGIN`]; [`SideLength::Nothing`] if the far
/// side of the box of its bodies in the direction `side` lies behind the plane of the sketch in `frame` or within
/// [`MAX_LOCAL_TOL`] of it.
///
/// # Errors
/// [`ParameterError::NoBodyToGoThrough`] without bodies to go through.
///
/// # Cost
/// A box per face of every body, plus O(faces of the world) per body to find them, and a box per segment of the outer
/// loops of the regions.
fn through_all_length(
    ctx: &Regeneration<'_>,
    through: &Through<'_>,
    frame: &Frame,
    side: Vec3,
) -> Result<SideLength, FeatureError> {
    if through.bodies.is_empty() {
        return Err(FeatureError::Parameter(ParameterError::NoBodyToGoThrough));
    }
    let state = ctx.input();
    let box_of = |bodies: &[BodyId]| {
        bodies.iter().fold(Box3::empty(), |reach, &body| {
            reach.union(&state.world().body(body).bounding_box(&Transform::IDENTITY))
        })
    };
    let (_, far) = box_of(through.bodies).extent_along(side);
    let distance = far - frame.origin().dot(side);
    let whole = through.regions.iter().fold(box_of(state.bodies()), |reach, name| {
        let region = state.locate(name).expect("a resolved region is in the state");
        reach.union(&state.box_of(region, &Transform::IDENTITY).expect("a region has a box"))
    });
    // The box of a body flush with the plane of the sketch sticks out of it by at most the tolerances of its vertices
    // and edges, which `MAX_LOCAL_TOL` bounds: within it the bodies lie in the plane and leave this side nothing to go
    // through, as when they lie behind it.
    Ok(match classify(distance, MAX_LOCAL_TOL) {
        Comparison::Greater => SideLength::Length(whole.diagonal() + THROUGH_ALL_MARGIN),
        Comparison::Within | Comparison::Less => SideLength::Nothing { distance },
    })
}

/// L of one end condition: its length, the distance of the vertex from the plane of the sketch in the direction `side`
/// of its side, or for an end through all of `through` what [`through_all_length`] gives. `reference` is the index of
/// the reference of the vertex.
fn side_length(
    ctx: &mut Regeneration<'_>,
    end: &EndCondition,
    reference: usize,
    frame: &Frame,
    side: Vec3,
    through: &Through<'_>,
) -> Result<SideLength, FeatureError> {
    match end {
        EndCondition::Blind(length) => positive(*length).map(SideLength::Length),
        EndCondition::ThroughAll => through_all_length(ctx, through, frame, side),
        EndCondition::UpToVertex(_) => {
            let resolution = ctx.resolve(reference, EntityKind::Vertex, Need::One)?;
            let Located::Vertex(v) = resolution.hits[0] else {
                panic!("a reference to a vertex resolves to vertices");
            };
            let vertex = ctx.input().world().vertex(v);
            let distance = (vertex.point() - frame.origin()).dot(side);
            let vertex_name = || ctx.input().name_of(resolution.hits[0]);
            // A vertex within its tolerance of the plane of the sketch lies on neither side: no length to extrude.
            match classify(distance, vertex.tolerance()) {
                Comparison::Greater => Ok(SideLength::Length(distance)),
                Comparison::Within => Err(FeatureError::Parameter(ParameterError::EndInSketchPlane {
                    vertex: vertex_name(),
                })),
                Comparison::Less => Err(FeatureError::Parameter(ParameterError::EndOnWrongSide {
                    vertex: vertex_name(),
                    distance,
                })),
            }
        }
    }
}
