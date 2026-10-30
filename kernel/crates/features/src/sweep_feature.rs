//! The sweep feature: chosen regions of a planar sketch swept along a path of entities of another sketch, one tool
//! body per profile, which becomes a body of its own or is united with, subtracted from or intersected with the
//! bodies of a scope ([`ToolOperation`]).

use std::cmp::Ordering;

use pm_geometry::{CurveEval, Plane};
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{Comparison, LINEAR_RESOLUTION, Transform, Vec3, classify, compare_exact};
use pm_operations::prelude::*;
use pm_operations::{PathSegment, SweepPath};
use pm_sketch::{EntityId, SketchPath, SketchProfile};
use pm_topology::Direction;

use crate::error::{FeatureError, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::reference::{Located, Need};
use crate::regeneration::Regeneration;
use crate::tool::{
    Tool, ToolOperation, cell_name, first_face, resolve_in_sketches, resolve_regions, sheet, sketch_names,
    sweep_failure,
};

/// Regions of a planar sketch swept along a path of lines and arcs.
///
/// Invariant: at least one region reference and one path reference. Established by [`SweepFeature::new`].
#[derive(Clone, Debug, PartialEq)]
pub struct SweepFeature {
    header: FeatureHeader,
    regions: Vec<Reference>,
    path: Vec<Reference>,
    operation: ToolOperation,
}

impl SweepFeature {
    /// A sweep named `name` (e.g. Sweep 1), not suppressed: the regions along the entities of `path`, which form one
    /// chain in one sketch.
    ///
    /// # Preconditions
    /// At least one region and one entity of the path.
    pub fn new(name: Name, regions: Vec<Reference>, path: Vec<Reference>, operation: ToolOperation) -> SweepFeature {
        assert!(!regions.is_empty(), "a sweep sweeps at least one region");
        assert!(!path.is_empty(), "a sweep follows a path of at least one entity");
        SweepFeature {
            header: FeatureHeader::new(name),
            regions,
            path,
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

    /// The references to the entities of the path, each resolved with [`Need::Many`].
    pub fn path(&self) -> &[Reference] {
        &self.path
    }

    /// What happens to the tool bodies.
    pub fn operation(&self) -> &ToolOperation {
        &self.operation
    }

    /// The references in this order: the regions, the entities of the path, then the scope of the operation.
    pub fn references(&self) -> Vec<&Reference> {
        self.regions
            .iter()
            .chain(&self.path)
            .chain(self.operation.scope())
            .collect()
    }

    /// Replaces reference number `index` in the order of [`SweepFeature::references`], when it is refreshed.
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub fn set_reference(&mut self, index: usize, reference: Reference) {
        let references: Vec<&mut Reference> = self
            .regions
            .iter_mut()
            .chain(&mut self.path)
            .chain(self.operation.scope_mut())
            .collect();
        *references
            .into_iter()
            .nth(index)
            .expect("the index of a reference is below their number") = reference;
    }

    /// Regenerates the sweep:
    ///
    /// 1. **Regions:** every reference resolved with [`Need::Many`]; all hits must be regions of the same sketch.
    /// 2. **Scope:** as for the extrusion ([`ToolOperation::resolve_scope`]).
    /// 3. **Path:** every reference resolved with [`Need::Many`] to entities, all of one sketch; joined into one chain
    ///    ([`pm_sketch::Sketch::path`]) and carried into space.
    /// 4. **Start:** the path starts in the plane of the profile, where the profile begins its way. An open path at
    ///    the end nearer to the plane, a closed path at the point between two entities nearest to it; it must lie in
    ///    the plane within the linear resolution, the accuracy to which sketches are solved. A closed path of one
    ///    circle has no such point and starts anywhere: a full turn is the same from every point.
    /// 5. **Profiles:** neighbouring regions joined into one profile.
    /// 6. **Tools, per profile:** the loops carried from the sketch into space, a planar sheet from them, the sheet
    ///    swept along the path into a new body named `Body()` of this feature, the sheet removed. The faces are named
    ///    `Side(entity, entity of the path)`, `Start(regions)` and `End(regions)` (no caps for a closed path); edges
    ///    and vertices stay implicit. Sides on one surface are merged into one face with both names
    ///    ([`Regeneration::merge_swept`]).
    /// 7. **Result** by the operation ([`ToolOperation::apply`]).
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for a region, an entity of the path or a body of the scope;
    /// [`ParameterError::RegionsFromDifferentSketches`]; [`ParameterError::PathFromDifferentSketches`];
    /// [`FeatureError::Sketch`] if no profile can be formed or the entities form no chain;
    /// [`ParameterError::PathOffProfile`]; [`FeatureError::Operation`] with the errors of the sweep along a path a
    /// valid feature can cause (every one but a profile that is no planar sheet) or of a boolean; those of
    /// [`ToolOperation::apply`].
    ///
    /// # Cost
    /// The profiles and the path of the sketches, per profile O(segments × segments of the path) objects; then the
    /// booleans as for the extrusion.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let (sketch, regions) = resolve_regions(ctx, 0..self.regions.len())?;
        let first_scope = self.regions.len() + self.path.len();
        let targets = self.operation.resolve_scope(ctx, first_scope)?;
        let entry = ctx.input().sketch_at(sketch);
        let profiles = entry.sketch.profiles(&regions).map_err(FeatureError::Sketch)?;
        let frame = *entry.sketch.frame();
        let (path, place) = self.resolve_path(ctx, frame.origin(), frame.z())?;
        let names: Vec<Name> = path.segments.iter().map(|s| s.entity.clone()).collect();
        let sweep_path = SweepPath {
            segments: path
                .segments
                .iter()
                .map(|s| PathSegment {
                    curve: s.curve.transformed(&place),
                    t0: s.t0,
                    t1: s.t1,
                    direction: if s.reversed {
                        Direction::Against
                    } else {
                        Direction::Along
                    },
                })
                .collect(),
            closed: path.closed,
        };
        let plane = Plane::new(frame);
        let mut tools = Vec::with_capacity(profiles.len());
        for profile in &profiles {
            tools.push(tool(ctx, profile, &frame.to_world(), plane, &sweep_path, &names)?);
        }
        self.operation.apply(ctx, &targets, &tools)
    }

    /// The path in the coordinates of its sketch, begun in the plane of the profile through `origin` with the normal
    /// `normal` (see step 4 of [`SweepFeature::regenerate`]), and the transform from those coordinates into space.
    ///
    /// # Errors
    /// [`FeatureError::Reference`]; [`ParameterError::PathFromDifferentSketches`]; [`FeatureError::Sketch`] for
    /// entities that form no chain; [`ParameterError::PathOffProfile`].
    fn resolve_path(
        &self,
        ctx: &mut Regeneration<'_>,
        origin: Vec3,
        normal: Vec3,
    ) -> Result<(SketchPath, Transform), FeatureError> {
        let first = self.regions.len();
        let (sketches, _) = resolve_in_sketches(ctx, first..first + self.path.len(), EntityKind::SketchEntity)?;
        let [sketch] = sketches[..] else {
            return Err(FeatureError::Parameter(ParameterError::PathFromDifferentSketches(
                sketch_names(ctx, sketches),
            )));
        };
        let mut entities: Vec<EntityId> = Vec::new();
        for index in first..first + self.path.len() {
            for hit in ctx.resolve(index, EntityKind::SketchEntity, Need::Many)?.hits {
                let Located::SketchEntity(_, entity) = hit else {
                    panic!("a reference to an entity resolves to entities");
                };
                entities.push(entity);
            }
        }
        let entry = ctx.input().sketch_at(sketch);
        let path = entry.sketch.path(&entities).map_err(FeatureError::Sketch)?;
        let to_world = entry.sketch.frame().to_world();
        if path.corners.is_empty() {
            return Ok((path, to_world));
        }
        let distance = |corner: Vec3| (to_world.apply_point(corner) - origin).dot(normal).abs();
        let candidates: Vec<usize> = if path.closed {
            (0..path.corners.len()).collect()
        } else {
            vec![0, path.corners.len() - 1]
        };
        let nearest = candidates
            .into_iter()
            .fold(None, |best: Option<(usize, f64)>, i| {
                let d = distance(path.corners[i]);
                match best {
                    Some((_, b))
                        if compare_exact(
                            b,
                            d,
                            "the nearer of the candidate corners: a tie keeps the first, and either lies as near",
                        ) != Ordering::Greater =>
                    {
                        best
                    }
                    _ => Some((i, d)),
                }
            })
            .expect("a path with corners has a start");
        // A distance is not negative: Less does not occur, and within the linear resolution the path starts on the
        // plane of the profile.
        match classify(nearest.1, LINEAR_RESOLUTION) {
            Comparison::Less | Comparison::Within => {}
            Comparison::Greater => {
                return Err(FeatureError::Parameter(ParameterError::PathOffProfile {
                    distance: nearest.1,
                }));
            }
        }
        let path = match (path.closed, nearest.0) {
            (true, corner) => path.starting_at(corner),
            (false, 0) => path,
            (false, _) => path.reversed(),
        };
        Ok((path, to_world))
    }
}

/// The tool of one profile: the sheet placed by `place` on `plane`, swept along `path` (whose segments are the
/// entities `names`) into a new body, which is returned with the name of its first face (after the merge of the sides
/// on one surface, [`Regeneration::merge_swept`]) as its marker; the sheet is removed afterwards.
///
/// # Errors
/// [`FeatureError::Operation`] with the error of the sweep.
fn tool(
    ctx: &mut Regeneration<'_>,
    profile: &SketchProfile,
    place: &Transform,
    plane: Plane,
    path: &SweepPath,
    names: &[Name],
) -> Result<Tool, FeatureError> {
    let sheet = sheet(ctx, profile, place, plane);
    let feature = ctx.feature().clone();
    let regions = profile.regions.clone();
    let body = ctx.created(Token::Body, Vec::new());
    let swept = ctx.operation(OperationKind::Sweep, |world| {
        world.sweep(sheet, path, body, |world, cell| {
            cell_name(&feature, &regions, Some(names), world, cell)
        })
    });
    let solid = swept.map_err(|e| sweep_failure(ctx.state().world(), OperationKind::Sweep, e, Some(names)))?;
    ctx.merge_swept(solid);
    let marker = first_face(ctx.state().world(), solid);
    ctx.state_mut().world_mut().remove_body(sheet);
    Ok(Tool {
        body: solid,
        marker,
        regions: profile.regions.clone(),
    })
}
