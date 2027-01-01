//! A maximum stiffness feature, its persistent references and an incremental solve.
//! The design domain and the mask Bodies stay in the model. The output is a separate solid.

use std::cell::Cell;
use std::sync::Arc;

use pm_geometry::Curve;
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::Vec3;
use pm_topology::{BodyId, World};

use crate::held_references::{feature_accessors, holds_references};
use crate::{
    AxisChoice, ChosenAxis, Feature, FeatureError, FeatureHeader, Located, Need, OperationKind, PlaneChoice,
    Regeneration, State, SubdDefinition,
};

pub use pm_optimization as solver;
use solver::{Action, Failure, Job, Material, Progress, Region, Resolution, Shape, Study};

mod units;
use units::Dimension;
pub use units::{Maximum, Measure, Unit};

/// How material is marked within the design space. The solver checks that each set is nonempty.
#[derive(Clone, Debug)]
pub enum Selection {
    /// Union of the volumes in the source.
    Bodies(Vec<Reference>),
    /// A band of the given thickness in mm, measured from the trimmed Faces.
    Faces(Vec<Reference>, f64),
}

holds_references!(Selection:
    Self::Bodies(items) | Self::Faces(items, _) => [items],
);

/// A group of masks with the same material condition.
#[derive(Clone, Debug)]
pub struct MaterialRegion {
    /// True for retained material and false for forbidden material.
    pub keep: bool,
    /// The volume the condition applies to.
    pub selection: Selection,
}

holds_references!(MaterialRegion { selection });

/// A direction for a build or extrusion. A chosen plane gives its normal.
#[derive(Clone, Debug)]
pub enum Direction {
    /// The nonzero direction supplied in model coordinates.
    Vector(Vec3),
    /// An axis or normal, and whether to reverse it.
    Axis(AxisChoice, bool),
}

holds_references!(Direction:
    Self::Vector(_) => [],
    Self::Axis(axis, _) => [axis],
);

/// Manufacturing or symmetry conditions. Compatibility is checked after resolution.
#[derive(Clone, Debug)]
pub enum ShapeConstraint {
    /// Reflection about a base plane, datum or flat Face.
    Mirror(PlaneChoice),
    /// Identical sectors about a line and their count.
    Rotation(AxisChoice, u32),
    /// A section repeated along a direction.
    Extrude(Direction),
    /// The build direction and maximum overhang from vertical, in radians.
    Print(Direction, f64),
}

holds_references!(ShapeConstraint:
    Self::Mirror(plane) => [plane],
    Self::Rotation(axis, _) => [axis],
    Self::Extrude(direction) | Self::Print(direction, _) => [direction],
);

/// What a load applies. Explicit vectors specify direction, the measurement specifies the signed magnitude.
#[derive(Clone, Debug)]
pub enum Loading {
    /// A total force.
    Force(Vec3),
    /// A total force along the normal of one planar Face.
    Normal,
    /// Inward pressure, locally normal to every Face.
    Pressure,
    /// A pure moment about a given direction.
    Torque(Vec3),
    /// A pure moment about the axis of a circular Edge of the source.
    Circle(Option<Reference>),
}

holds_references!(Loading:
    Self::Circle(edge) => [edge],
    Self::Force(_) | Self::Normal | Self::Pressure | Self::Torque(_) => [],
);

/// One load, shared across every selected Face. All the loads of a feature act together.
#[derive(Clone, Debug)]
pub struct Load {
    /// The source Faces carrying this load.
    pub faces: Vec<Reference>,
    /// The action and its direction.
    pub loading: Loading,
    /// The signed magnitude including its displayed unit.
    pub magnitude: Measure,
}

holds_references!(Load { faces, loading });

/// The complete definition, in display order. Resolution and physical checks run on regeneration.
#[derive(Clone, Debug)]
pub struct Parameters {
    /// The feature holds only a setup, which can still lack required inputs.
    pub deferred: bool,
    /// The solid, once selected.
    pub source: Option<Reference>,
    /// Voxel sizing mode and value.
    pub resolution: Resolution,
    /// Work budget in seconds of a reference processor, or automatic sizing from the grid.
    pub time_seconds: Option<u32>,
    /// Allowed compliance increase in percent during cage reduction.
    pub stiffness_loss: f64,
    /// Filter length in mm. Absent for a length scaled to the stock and grid.
    pub minimum_feature: Option<f64>,
    /// The material throughout the solid, in its model axes.
    pub material: Material,
    /// All material conditions.
    pub regions: Vec<MaterialRegion>,
    /// All geometry conditions.
    pub shapes: Vec<ShapeConstraint>,
    /// Each set of clamped Faces.
    pub fixtures: Vec<Vec<Reference>>,
    /// All the loads of the case.
    pub loads: Vec<Load>,
    /// All upper bounds.
    pub limits: Vec<Maximum>,
}

holds_references!(Parameters {
    source,
    regions,
    shapes,
    fixtures,
    loads
});

/// The user-edited geometry. The first edit stores both cages of a variable-thickness solid,
/// so replay never combines a saved edit with a newly optimized counterpart. Each cage meets
/// the invariants of [`SubdDefinition`], established by the editor or checked by the file reader.
#[derive(Clone, Debug)]
pub struct OptimizationCages {
    /// The main envelope, or the complete shape for a single-cage result.
    pub profile: SubdDefinition,
    /// The second envelope when thickness varies across the profile.
    pub thickness: Option<SubdDefinition>,
}

holds_references!(OptimizationCages { profile, thickness });

/// Regeneration either solves the study, possibly using a saved equilibrium, or
/// analyzes explicit geometry. An edited shape never reuses a saved equilibrium.
#[derive(Clone, Debug)]
enum ResultSource {
    Optimize(Option<Arc<[u8]>>),
    Edited(OptimizationCages),
}

holds_references!(ResultSource:
    Self::Optimize(_) => [],
    Self::Edited(cages) => [cages],
);

/// A named optimization. Deferred studies have no result. After a successful solve
/// the part may attach a checkpoint until the user edits the result's SubD geometry.
#[derive(Clone, Debug)]
pub struct OptimizationFeature {
    header: FeatureHeader,
    parameters: Parameters,
    result: ResultSource,
}

feature_accessors!(
    /// The source, regions, shape references, fixed sets, then each load's Faces and optional circle.
    /// Targets of stored SubD matches follow, profile before thickness.
    OptimizationFeature {parameters, result}
);

/// A result held by the state where its Body is live. It shares the cage and fields with clones of that state.
#[derive(Debug)]
pub struct OptimizationReport {
    /// The feature that produced the solution.
    pub feature: Name,
    /// The new solid.
    pub body: BodyId,
    /// The design domain, which is not consumed.
    pub source: BodyId,
    /// The control net, mesh fields, measured mass and iteration history.
    pub solution: solver::Report,
}

/// A study resolved on one input. Only [`Feature::start_optimization`] creates it.
/// Clones share the problem data and keep their own design vector.
#[derive(Clone, Debug)]
pub struct OptimizationRun {
    world: World,
    study: Study,
    job: Job,
}

impl OptimizationRun {
    /// A preview for the last completed iteration.
    ///
    /// # Preconditions
    /// None.
    ///
    /// # Errors
    /// None before the first equilibrium or if the intermediate net cannot be drawn.
    ///
    /// # Cost
    /// One [`Job::preview_mesh`].
    pub fn preview_mesh(&self) -> Option<pm_subd::FaceMesh> {
        self.job.preview_mesh()
    }

    /// Current operation and borrowed preview net, as in [`Job::preview_stage`].
    ///
    /// # Preconditions
    /// None.
    ///
    /// # Errors
    /// None. A density field has no control net.
    pub fn preview_stage(&self) -> (solver::Stage, Option<&pm_subd::Cage>) {
        self.job.preview_stage()
    }

    /// The finite elements by size, as in [`Job::elements`].
    ///
    /// # Preconditions
    /// None.
    ///
    /// # Errors
    /// None outside of the density search.
    ///
    /// # Cost
    /// One [`Job::elements`].
    pub fn elements(&self, section: Option<solver::Section>) -> Option<Vec<solver::Elements>> {
        self.job.elements(section)
    }

    /// Computes the next equilibrium. A completed run repeats its last sample.
    ///
    /// # Errors
    /// The errors of [`Job::advance`].
    ///
    /// # Cost
    /// One iteration of the solver.
    pub fn advance(&mut self) -> Result<Progress, Failure> {
        self.job.advance()
    }
}

impl Feature {
    /// The definition resolved against its input with the same reference order as regeneration.
    fn study(&self, input: &State) -> Result<Option<Study>, FeatureError> {
        let Self::OptimizeTopology(feature) = self else {
            return Ok(None);
        };
        let operation = Cell::new(None);
        let mut ctx = Regeneration::new(self, input, &[], &[], &operation);
        feature.parameters.resolve(&mut ctx).map(|(study, _)| Some(study))
    }

    /// The manufacturing and structural markers of a study, none for another feature.
    /// The study may still lack loads or fixtures.
    ///
    /// # Errors
    /// An unresolved reference, invalid material or incompatible shape configuration.
    ///
    /// # Cost
    /// Resolution and [`Study::guides`], without solving an equilibrium.
    pub fn optimization_guides(&self, input: &State) -> Result<Option<solver::Guides>, FeatureError> {
        self.study(input)?
            .map(|s| s.guides(input.world()).map_err(FeatureError::Optimization))
            .transpose()
    }

    /// Resolves and prepares a study on the state before this feature. Returns none for another
    /// feature. A caller can discard the run or hand it to [`crate::Part::update_with_optimization`].
    ///
    /// # Errors
    /// Reference and preparation failures as in [`OptimizationFeature::regenerate`].
    ///
    /// # Cost
    /// Resolving the references and [`Study::start`].
    pub fn start_optimization(&self, input: &State) -> Result<Option<OptimizationRun>, FeatureError> {
        let Some(study) = self.study(input)? else {
            return Ok(None);
        };
        let world = input.world().clone();
        let job = study.start(&world).map_err(FeatureError::Optimization)?;
        Ok(Some(OptimizationRun { world, study, job }))
    }
}

impl OptimizationFeature {
    /// Stores the parameters under the feature name drawn by [`crate::Part::new_feature_name`].
    /// The references stay unresolved until regeneration.
    ///
    /// # Examples
    /// ```
    /// # use pm_features::optimization::{OptimizationFeature, Parameters};
    /// # use pm_naming::Name;
    /// fn define(name: Name, parameters: Parameters) -> OptimizationFeature {
    ///     OptimizationFeature::new(name, parameters)
    /// }
    /// ```
    pub fn new(name: Name, parameters: Parameters) -> Self {
        Self {
            header: FeatureHeader::new(name),
            parameters,
            result: ResultSource::Optimize(None),
        }
    }

    /// The last saved equilibrium for this definition, if available.
    ///
    /// # Preconditions
    /// None. Only [`Study::solve`] can validate it against a resolved study.
    pub fn checkpoint(&self) -> Option<&[u8]> {
        match &self.result {
            ResultSource::Optimize(bytes) => bytes.as_deref(),
            ResultSource::Edited(_) => None,
        }
    }

    /// Attaches a possible equilibrium, for example when opening a part file.
    /// Deferred studies and user-edited geometry ignore the data.
    ///
    /// # Preconditions
    /// None. Regeneration treats invalid or stale data as a cache miss.
    ///
    /// # Cost
    /// O(1). The bytes are shared with the state where the result was measured.
    pub fn set_checkpoint(&mut self, data: Arc<[u8]>) {
        if !self.parameters.deferred
            && let ResultSource::Optimize(checkpoint) = &mut self.result
        {
            *checkpoint = Some(data);
        }
    }

    /// Keep a dependent study editable without recomputing its layout.
    /// User-authored cages remain geometry definitions in their own right.
    ///
    /// # Preconditions
    /// None.
    ///
    /// # Errors
    /// None. An edited cage is kept intact.
    ///
    /// # Cost
    /// O(1). The feature releases its shared reference to the equilibrium.
    pub fn defer(&mut self) {
        if let ResultSource::Optimize(bytes) = &mut self.result {
            *bytes = None;
            self.parameters.deferred = true;
        }
    }

    /// The saved SubD definitions, including those of an edit that failed to regenerate.
    /// An untouched solve derives its cages from the result held by the state.
    ///
    /// # Preconditions
    /// None.
    pub fn edited_cages(&self) -> Option<&OptimizationCages> {
        match &self.result {
            ResultSource::Optimize(_) => None,
            ResultSource::Edited(cages) => Some(cages),
        }
    }

    /// Replaces the solved design with explicit control cages. The next regeneration
    /// measures and analyzes their shape under this study's loads and fixtures.
    ///
    /// # Preconditions
    /// The study is active and both cages meet their invariants.
    ///
    /// # Cost
    /// O(1). The old result is released when its last owner drops it.
    pub fn set_edited_cages(&mut self, cages: OptimizationCages) {
        assert!(!self.parameters.deferred, "a setup has no result to edit");
        self.result = ResultSource::Edited(cages);
    }

    /// The unresolved choices, including the original display units.
    pub fn parameters(&self) -> &Parameters {
        &self.parameters
    }

    /// Resolves the references, optimizes the source or analyzes its edited geometry, then builds a named solid.
    /// The result is available through [`State::optimization`].
    ///
    /// # Preconditions
    /// The context is for this feature.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for an unresolved selection or [`FeatureError::Optimization`]
    /// for invalid data, incompatible constraints, failed equilibrium or an infeasible result. Stored matches
    /// can fail with [`FeatureError::Subd`].
    ///
    /// # Cost
    /// Resolution, [`Study::solve`] or [`Study::evaluate_cages`], and [`solver::Solution::build`].
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        self.resume(ctx, None)
    }

    /// Regenerates, using the supplied work only if every resolved input still matches.
    pub(crate) fn resume(&self, ctx: &mut Regeneration<'_>, run: Option<OptimizationRun>) -> Result<(), FeatureError> {
        if self.parameters.deferred {
            return Ok(());
        }
        let (study, mut next) = self.parameters.resolve(ctx)?;
        let solution = match &self.result {
            ResultSource::Edited(cages) => {
                let profile = cages.profile.evaluated(ctx, &mut next)?;
                let thickness = cages
                    .thickness
                    .as_ref()
                    .map(|d| d.evaluated(ctx, &mut next))
                    .transpose()?;
                study.evaluate_cages(ctx.input().world(), profile, thickness)
            }
            ResultSource::Optimize(checkpoint) => {
                let world = ctx.input().world();
                match run {
                    Some(run) if run.world.same_version(world) && run.study == study => run.job.finish(),
                    _ => match checkpoint {
                        Some(bytes) => {
                            let Some(saved) = study.restore(world, bytes) else {
                                return Ok(());
                            };
                            Ok(saved)
                        }
                        None => study.start(world).and_then(Job::finish),
                    },
                }
            }
        }
        .map_err(FeatureError::Optimization)?;
        let creator = ctx.creator().clone();
        let feature = ctx.feature().clone();
        let body = ctx.operation(OperationKind::SubdBodies, |world| {
            solution.build(world, creator.created(Token::Body, Vec::new()), |key| {
                creator.created(Token::Patch, vec![key.clone()])
            })
        });
        ctx.state_mut().set_optimization(OptimizationReport {
            feature,
            body,
            source: study.source,
            solution: solution.report,
        });
        Ok(())
    }
}

/// The next reference held by the study. Only a choice that uses an object advances the cursor.
#[derive(Default)]
struct Cursor(usize);

impl Cursor {
    /// Takes the indices of a list in the study.
    fn list(&mut self, references: &[Reference]) -> std::ops::Range<usize> {
        let begin = self.0;
        self.0 += references.len();
        begin..self.0
    }

    /// Resolves a single reference in the study.
    fn one(&mut self, ctx: &mut Regeneration<'_>, kinds: &[EntityKind]) -> Result<crate::Resolution, FeatureError> {
        let index = self.0;
        self.0 += 1;
        ctx.resolve_among(index, kinds, Need::One)
    }

    /// Resolves the line or normal selected as a direction.
    fn axis(&mut self, ctx: &mut Regeneration<'_>, axis: &AxisChoice) -> Result<ChosenAxis, FeatureError> {
        axis.chosen(ctx.input(), |_| self.one(ctx, &AxisChoice::KINDS))?
            .0
            .ok_or(FeatureError::Optimization(Failure::Direction))
    }

    /// Resolves the build or extrusion direction, including reversal of a picked normal.
    fn direction(&mut self, ctx: &mut Regeneration<'_>, how: &Direction) -> Result<Vec3, FeatureError> {
        Ok(match how {
            Direction::Vector(v) => *v,
            Direction::Axis(axis, flip) => {
                let v = self.axis(ctx, axis)?.direction();
                if *flip { -v } else { v }
            }
        })
    }

    /// Resolves one symmetry or manufacturing condition.
    fn shape(&mut self, ctx: &mut Regeneration<'_>, how: &ShapeConstraint) -> Result<Shape, FeatureError> {
        Ok(match how {
            ShapeConstraint::Mirror(plane) => {
                let chosen = plane.chosen(ctx.input(), |_| self.one(ctx, &PlaneChoice::KINDS))?;
                Shape::Mirror(chosen.frame(false))
            }
            ShapeConstraint::Rotation(axis, count) => {
                let line = self
                    .axis(ctx, axis)?
                    .line()
                    .ok_or(FeatureError::Optimization(Failure::Direction))?;
                Shape::Rotation(line, *count)
            }
            ShapeConstraint::Extrude(direction) => Shape::Extrude(self.direction(ctx, direction)?),
            ShapeConstraint::Print(direction, angle) => Shape::Print(self.direction(ctx, direction)?, *angle),
        })
    }

    /// Resolves the load direction and magnitude after its Faces.
    fn action(&mut self, ctx: &mut Regeneration<'_>, source: BodyId, load: &Load) -> Result<Action, FeatureError> {
        let vector = |v: Vec3, dimension| -> Result<Vec3, FeatureError> {
            let unit = v
                .normalized()
                .filter(|d| d.is_unit())
                .ok_or(FeatureError::Optimization(Failure::Direction))?;
            Ok(unit * load.magnitude.read(dimension).map_err(FeatureError::Optimization)?)
        };
        let magnitude = |dimension| load.magnitude.read(dimension).map_err(FeatureError::Optimization);
        Ok(match &load.loading {
            Loading::Force(v) => Action::Force(vector(*v, Dimension::Force)?),
            Loading::Normal => Action::Normal(magnitude(Dimension::Force)?),
            Loading::Pressure => Action::Pressure(magnitude(Dimension::Pressure)?),
            Loading::Torque(v) => Action::Torque(vector(*v, Dimension::Torque)?),
            Loading::Circle(None) => return Err(FeatureError::Optimization(Failure::Circle)),
            Loading::Circle(Some(_)) => {
                let Located::Edge(id) = self.one(ctx, &[EntityKind::Edge])?.hits[0] else {
                    unreachable!("only Edges resolve as Edges")
                };
                let edge = ctx.input().world().edge(id);
                if !edge.faces().any(|face| face.body().id() == source) {
                    return Err(FeatureError::Optimization(Failure::ForeignFace));
                }
                let Curve::Circle(circle) = edge.curve() else {
                    return Err(FeatureError::Optimization(Failure::Circle));
                };
                Action::Torque(circle.frame().z() * magnitude(Dimension::Torque)?)
            }
        })
    }
}

impl Parameters {
    /// Resolves in the order of the held references, following splits of Faces and mask Bodies.
    fn resolve(&self, ctx: &mut Regeneration<'_>) -> Result<(Study, usize), FeatureError> {
        if self.source.is_none() {
            return Err(FeatureError::Optimization(Failure::Solid));
        }
        let mut cursor = Cursor::default();
        let Located::Body(source) = cursor.one(ctx, &[EntityKind::Body])?.hits[0] else {
            unreachable!("only Bodies resolve as Bodies")
        };
        let mut retain = Vec::new();
        let mut exclude = Vec::new();
        for region in &self.regions {
            let out = if region.keep { &mut retain } else { &mut exclude };
            match &region.selection {
                Selection::Bodies(bodies) => {
                    let ids = ctx.resolve_bodies(cursor.list(bodies))?;
                    if ids.is_empty() {
                        return Err(FeatureError::Optimization(Failure::Solid));
                    }
                    out.extend(ids.into_iter().map(|(_, id)| Region::Body(id)));
                }
                Selection::Faces(faces, offset) => {
                    out.push(Region::Faces(ctx.resolve_faces(cursor.list(faces))?, *offset));
                }
            }
        }
        let shapes = self
            .shapes
            .iter()
            .map(|s| cursor.shape(ctx, s))
            .collect::<Result<_, _>>()?;
        if self.fixtures.iter().any(Vec::is_empty) {
            return Err(FeatureError::Optimization(Failure::Fixture));
        }
        let first = cursor.0;
        cursor.0 += self.fixtures.iter().map(Vec::len).sum::<usize>();
        let fixed = ctx.resolve_faces(first..cursor.0)?;
        let mut loads = Vec::with_capacity(self.loads.len());
        for load in &self.loads {
            let faces = ctx.resolve_faces(cursor.list(&load.faces))?;
            loads.push((faces, cursor.action(ctx, source, load)?));
        }
        let limits = self
            .limits
            .iter()
            .map(|m| m.limit())
            .collect::<Result<_, _>>()
            .map_err(FeatureError::Optimization)?;
        Ok((
            Study {
                source,
                resolution: self.resolution,
                time_seconds: self.time_seconds,
                stiffness_loss: self.stiffness_loss,
                minimum_feature: self.minimum_feature,
                material: self.material,
                retain,
                exclude,
                shapes,
                fixed,
                loads,
                limits,
            },
            cursor.0,
        ))
    }
}

#[cfg(test)]
mod tests;
