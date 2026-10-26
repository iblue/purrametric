//! The extrude feature: chosen regions of a planar sketch extruded perpendicular to its plane, one tool body per
//! profile.
//!
//! Only the result kind `NewBody` exists: uniting with, subtracting from and intersecting with the bodies of a scope
//! need the boolean, which does not exist yet. The other kinds are absent; the application reports them as
//! unsupported.
//!
//! **One feature with a result kind instead of a cut of its own.** The kind of the feature is part of the name of
//! every face it creates (`Extrude 3 · Side(…)`). Were a cut a feature of its own, every reference to its faces would
//! lose its target as soon as the user switched between a new body and removing material, because Extrude 3 would
//! become Cut 1.

use pm_geometry::{CurveEval, Frame, Plane};
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{Transform, Vec3};
use pm_operations::prelude::*;
use pm_operations::{ProfileLoop, ProfileSegment, SweepCell, SweepEnd, SweepError};
use pm_sketch::{SketchLoop, SketchProfile};
use pm_topology::{Direction, World};

use crate::error::{FeatureError, OperationError, OperationFailure, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::reference::{Located, Need};
use crate::regeneration::{Regeneration, impossible};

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

/// What happens to the tool bodies.
///
/// Only `NewBody` exists; `Add`, `Remove` and `Intersect` with their scope of bodies come with the boolean.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ExtrudeOperation {
    /// Every tool becomes a body of its own.
    NewBody,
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
    operation: ExtrudeOperation,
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
        operation: ExtrudeOperation,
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
    pub fn operation(&self) -> ExtrudeOperation {
        self.operation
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
    /// then `second`).
    pub fn references(&self) -> Vec<&Reference> {
        let vertices = self.ends().into_iter().filter_map(|end| match end {
            EndCondition::UpToVertex(vertex) => Some(vertex),
            EndCondition::Blind(_) => None,
        });
        self.regions.iter().chain(vertices).collect()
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
        self.regions.iter_mut().chain(vertices).collect()
    }

    /// Regenerates the extrusion:
    ///
    /// 1. **Regions:** every reference resolved with [`Need::Many`]; all hits must be regions of the same sketch.
    /// 2. **Profiles:** neighbouring regions joined into one profile, their common boundary gone.
    /// 3. **Direction:** n is the z axis of the sketch, reversed with `flip`.
    /// 4. **Lengths:** the distances a < b of start and end along n from the extent: `OneSide(end)` 0 and L(end),
    ///    `TwoSides(first, second)` −L(second) and L(first), `Symmetric(length)` ∓length / 2. L of a blind end is its
    ///    length; L of an end up to a vertex is the distance of the point of the vertex from the plane of the sketch,
    ///    measured in the direction its side points to.
    /// 5. **Tools, per profile:** the loops carried from the sketch into space and moved by a · n, a planar sheet from
    ///    them on the moved plane of the sketch, the sheet extruded by (b − a) · n into a new body, the sheet removed.
    ///    The faces are named `Side(entity)`, `Start(regions)` and `End(regions)`, the regions those of the profile;
    ///    edges and vertices stay implicit and are named after their faces at the end of the feature.
    /// 6. **Result:** every tool is a new body named `Body()` of this feature; several are told apart at the end of
    ///    the feature, as are same-named side faces (twins), e.g. from two pieces of the same entity.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for a region or a vertex; [`ParameterError::RegionsFromDifferentSketches`];
    /// [`FeatureError::Sketch`] if no profile can be formed; [`ParameterError::LengthNotPositive`] for a blind or
    /// symmetric length not above 0; [`ParameterError::EndOnWrongSide`] for a vertex not on the side it ends;
    /// [`FeatureError::Operation`] with [`SweepError::TooShort`] if the height lies below the minimum size. The other
    /// failures of the operations a valid feature cannot cause; they are bugs.
    ///
    /// # Cost
    /// The profiles of the sketch, then per profile segment a transformed curve, a vertex, an edge and a lane of the
    /// sheet, and the extrusion: O(segments) objects.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let (sketch, regions) = self.resolve_regions(ctx)?;
        let entry = ctx.input().sketch_at(sketch);
        let profiles = entry.sketch.profiles(&regions).map_err(FeatureError::Sketch)?;
        let frame = *entry.sketch.frame();
        let normal = if self.flip { -frame.z() } else { frame.z() };
        let (a, b) = self.lengths(ctx, &frame, normal)?;
        match self.operation {
            ExtrudeOperation::NewBody => {
                for profile in &profiles {
                    tool(ctx, &frame, profile, normal * a, normal * (b - a))?;
                }
            }
        }
        Ok(())
    }

    /// The index of the sketch of the regions and the names of the regions hit.
    fn resolve_regions(&self, ctx: &mut Regeneration<'_>) -> Result<(u32, Vec<Name>), FeatureError> {
        let mut sketches: Vec<u32> = Vec::new();
        let mut names = Vec::new();
        for index in 0..self.regions.len() {
            let resolution = ctx.resolve(index, EntityKind::Region, Need::Many)?;
            for hit in resolution.hits {
                let Located::Region(sketch, _) = hit else {
                    panic!("a reference to a region resolves to regions");
                };
                if !sketches.contains(&sketch) {
                    sketches.push(sketch);
                }
                names.push(ctx.input().name_of(hit));
            }
        }
        if let [sketch] = sketches[..] {
            return Ok((sketch, names));
        }
        let mut sketches: Vec<Name> = sketches
            .into_iter()
            .map(|s| ctx.input().sketch_at(s).name.clone())
            .collect();
        sketches.sort();
        Err(FeatureError::Parameter(ParameterError::RegionsFromDifferentSketches(
            sketches,
        )))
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
    if length > 0.0 {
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
            let distance = (ctx.input().world().vertex(v).point() - frame.origin()).dot(side);
            if distance > 0.0 {
                Ok(distance)
            } else {
                Err(FeatureError::Parameter(ParameterError::EndOnWrongSide {
                    vertex: ctx.input().name_of(resolution.hits[0]),
                    distance,
                }))
            }
        }
    }
}

/// The loops of a profile carried from the sketch into space by `place`, segment by segment with the name of the
/// entity at each.
fn profile_loops(loops: &[SketchLoop], place: &Transform) -> Vec<ProfileLoop> {
    loops
        .iter()
        .map(|l| ProfileLoop {
            segments: l
                .segments
                .iter()
                .map(|s| ProfileSegment {
                    curve: s.curve.transformed(place),
                    t0: s.t0,
                    t1: s.t1,
                    direction: if s.reversed {
                        Direction::Against
                    } else {
                        Direction::Along
                    },
                    name: s.entity.clone(),
                })
                .collect(),
            corners: l.corners.iter().map(|&c| place.apply_point(c)).collect(),
        })
        .collect()
}

/// The tool of one profile: the sheet at `start` (the offset of the start from the sketch), extruded by `vector` into
/// a new body; the sheet is removed afterwards.
fn tool(
    ctx: &mut Regeneration<'_>,
    frame: &Frame,
    profile: &SketchProfile,
    start: Vec3,
    vector: Vec3,
) -> Result<(), FeatureError> {
    let shift = Transform::from_translation(start);
    let loops = profile_loops(&profile.loops, &frame.to_world().then(&shift));
    let plane = Plane::new(frame.transformed(&shift));
    let feature = ctx.feature().clone();
    let regions = profile.regions.clone();
    let cap = ctx.created(Token::Start, regions.clone());
    let body = ctx.created(Token::Body, Vec::new());
    let sheet = ctx
        .operation(OperationKind::PlanarSheet, |world| {
            world.planar_sheet(plane, &loops, cap, body.clone())
        })
        .unwrap_or_else(|e| impossible(OperationError::Profile(e)));
    let extruded = ctx.operation(OperationKind::Extrude, |world| {
        world.extrude(sheet, vector, body, |world, cell| {
            cell_name(&feature, &regions, world, cell)
        })
    });
    match extruded {
        Ok(_) => {}
        Err(SweepError::TooShort(height)) => {
            return Err(FeatureError::Operation(OperationFailure {
                operation: OperationKind::Extrude,
                error: OperationError::Sweep(SweepError::TooShort(height)),
                objects: Vec::new(),
                position: None,
            }));
        }
        Err(other) => impossible(OperationError::Sweep(other)),
    }
    ctx.state_mut().world_mut().remove_body(sheet);
    Ok(())
}

/// The name of a cell of the extrusion of a profile with the regions `regions`: a side face after the entity of its
/// edge (the edges of the sheet carry the names of their entities), the caps after the regions; edges and vertices
/// stay implicit.
fn cell_name(feature: &Name, regions: &[Name], world: &World, cell: SweepCell) -> Option<Name> {
    let created = |role, sources| Some(Name::created(feature.clone(), role, sources));
    match cell {
        SweepCell::Side(edge) => {
            let entity = world
                .edge(edge)
                .name()
                .expect("the edges of a sheet carry the names of their entities");
            created(Token::Side, vec![entity.clone()])
        }
        SweepCell::Cap(_, SweepEnd::Start) => created(Token::Start, regions.to_vec()),
        SweepCell::Cap(_, SweepEnd::End) => created(Token::End, regions.to_vec()),
        SweepCell::Rail(_) | SweepCell::EdgeCopy(..) | SweepCell::VertexCopy(..) => None,
    }
}
