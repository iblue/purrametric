//! Shared conversion of an optimization definition for part files and edits, and its report for the UI.

use std::borrow::Cow;

use pm_features::optimization::{
    Direction, Load, Loading, MaterialRegion, Maximum, Measure, OptimizationCages, OptimizationReport, Parameters,
    Selection, ShapeConstraint, Unit,
    solver::{Elasticity, Material, Progress, Resolution, Section, Side},
};
use pm_features::{Feature, Part, State, SubdDefinition};
use pm_naming::Reference;
use pm_protocol::NameId;
use pm_protocol::envelope::EnvelopeWriter;
use pm_protocol::optimization::*;

use crate::errors::Refusal;
use crate::form::{ReadObjects, WriteObjects, axis_view, choice_view, kernel_axis, kernel_choice};
use crate::names::NameTable;

/// Matches each unit by name in both directions. Conversion of the value is deferred to the study.
macro_rules! units {
    ($($unit:ident),* $(,)?) => {
        fn measure_view(m: Measure) -> EngineeringValue {
            let unit = match m.unit { $(Unit::$unit => EngineeringUnit::$unit,)* };
            EngineeringValue {value: m.value, unit}
        }

        fn measure(m: EngineeringValue) -> Measure {
            let unit = match m.unit { $(EngineeringUnit::$unit => Unit::$unit,)* };
            Measure {value: m.value, unit}
        }
    };
}

units!(
    Newton,
    Kilonewton,
    PoundForce,
    Pascal,
    Kilopascal,
    Megapascal,
    Bar,
    Psi,
    Ksi,
    NewtonMetre,
    NewtonMillimetre,
    PoundFoot,
    PoundInch,
    Kilogram,
    Gram,
    Pound,
    Ounce,
    Millimetre,
    Centimetre,
    Metre,
    Inch,
    Percent,
);

/// The material parameters without changing basis.
fn elasticity_view(law: Elasticity) -> ElasticitySpec {
    match law {
        Elasticity::Isotropic { young, poisson } => ElasticitySpec::Isotropic { young, poisson },
        Elasticity::Orthotropic {
            build,
            bead,
            young,
            poisson,
            shear,
        } => ElasticitySpec::Orthotropic {
            build: build.into(),
            bead: bead.into(),
            young: young.into(),
            poisson: poisson.into(),
            shear: shear.into(),
        },
    }
}

/// The parameters in solver coordinates. All moduli are in MPa.
fn elasticity(law: ElasticitySpec) -> Elasticity {
    match law {
        ElasticitySpec::Isotropic { young, poisson } => Elasticity::Isotropic { young, poisson },
        ElasticitySpec::Orthotropic {
            build,
            bead,
            young,
            poisson,
            shear,
        } => Elasticity::Orthotropic {
            build: build.into(),
            bead: bead.into(),
            young: young.into(),
            poisson: poisson.into(),
            shear: shear.into(),
        },
    }
}

/// The direction without resolving its axis.
fn direction_view<O: WriteObjects>(how: &Direction, to: &mut O) -> ManufacturingDirection<O::Reference, O::Name> {
    match how {
        Direction::Vector(v) => ManufacturingDirection::Vector { vector: (*v).into() },
        Direction::Axis(axis, flip) => ManufacturingDirection::Axis {
            axis: axis_view(axis, to),
            flip: *flip,
        },
    }
}

/// The direction with any reference held persistently.
fn direction<O: ReadObjects>(
    how: &ManufacturingDirection<O::Reference, O::Name>,
    read: &mut O,
) -> Result<Direction, Refusal> {
    Ok(match how {
        ManufacturingDirection::Vector { vector } => Direction::Vector((*vector).into()),
        ManufacturingDirection::Axis { axis, flip } => Direction::Axis(kernel_axis(axis, read)?, *flip),
    })
}

/// The definition with the names written by `to`.
pub(crate) fn spec<O: WriteObjects>(p: &Parameters, to: &mut O) -> OptimizationSpec<O::Reference, O::Name> {
    OptimizationSpec {
        deferred: p.deferred,
        source: p.source.as_ref().map(|r| to.reference(r)),
        time_seconds: p.time_seconds,
        stiffness_loss: p.stiffness_loss,
        minimum_feature: p.minimum_feature,
        legacy_load_offset: 0.0,
        resolution: match p.resolution {
            Resolution::Adaptive => VoxelResolution::Adaptive,
            Resolution::Automatic(level) => VoxelResolution::Automatic { level },
            Resolution::Volume(volume) => VoxelResolution::Manual { volume },
        },
        density: p.material.density,
        strength: p.material.strength,
        elasticity: elasticity_view(p.material.elasticity),
        regions: p
            .regions
            .iter()
            .map(|r| match &r.selection {
                Selection::Bodies(bodies) => MaterialRegionSpec::Bodies {
                    keep: r.keep,
                    bodies: bodies.iter().map(|b| to.reference(b)).collect(),
                },
                Selection::Faces(faces, offset) => MaterialRegionSpec::Faces {
                    keep: r.keep,
                    faces: faces.iter().map(|f| to.reference(f)).collect(),
                    offset: *offset,
                },
            })
            .collect(),
        shapes: p
            .shapes
            .iter()
            .map(|s| match s {
                ShapeConstraint::Mirror(plane) => ShapeConstraintSpec::Mirror {
                    plane: choice_view(plane, to),
                },
                ShapeConstraint::Rotation(axis, count) => ShapeConstraintSpec::Rotation {
                    axis: axis_view(axis, to),
                    count: *count,
                },
                ShapeConstraint::Extrude(d) => ShapeConstraintSpec::Extrude {
                    direction: direction_view(d, to),
                },
                ShapeConstraint::Print(d, angle) => ShapeConstraintSpec::Print {
                    direction: direction_view(d, to),
                    overhang: *angle,
                },
            })
            .collect(),
        fixtures: p
            .fixtures
            .iter()
            .map(|group| group.iter().map(|f| to.reference(f)).collect())
            .collect(),
        loads: p
            .loads
            .iter()
            .map(|l| LoadSpec {
                faces: l.faces.iter().map(|f| to.reference(f)).collect(),
                magnitude: measure_view(l.magnitude),
                loading: match &l.loading {
                    Loading::Force(v) => LoadingSpec::Force { vector: (*v).into() },
                    Loading::Normal => LoadingSpec::Normal,
                    Loading::Pressure => LoadingSpec::Pressure,
                    Loading::Torque(v) => LoadingSpec::Torque { vector: (*v).into() },
                    Loading::Circle(edge) => LoadingSpec::Circle {
                        edge: edge.as_ref().map(|e| to.reference(e)),
                    },
                },
            })
            .collect(),
        limits: p
            .limits
            .iter()
            .map(|&m| match m {
                Maximum::Mass(x) => OptimizationLimit::Mass {
                    maximum: measure_view(x),
                },
                Maximum::Stress(x) => OptimizationLimit::Stress {
                    maximum: measure_view(x),
                },
                Maximum::Displacement(x) => OptimizationLimit::Displacement {
                    maximum: measure_view(x),
                },
            })
            .collect(),
    }
}

/// A selection in which the feature itself checks for an empty set on regeneration.
fn selection<O: ReadObjects>(items: &[O::Reference], read: &mut O) -> Result<Vec<Reference>, Refusal> {
    items.iter().map(|r| read.reference(r)).collect()
}

/// Reads a definition, keeping the entered units and all original selection groups.
///
/// # Errors
/// Those of `read` for unknown references and names.
pub(crate) fn parameters<O: ReadObjects>(
    s: &OptimizationSpec<O::Reference, O::Name>,
    read: &mut O,
) -> Result<Parameters, Refusal> {
    let mut parameters = Parameters {
        deferred: s.deferred,
        source: s.source.as_ref().map(|r| read.reference(r)).transpose()?,
        time_seconds: s.time_seconds,
        stiffness_loss: s.stiffness_loss,
        minimum_feature: s.minimum_feature,
        resolution: match s.resolution {
            VoxelResolution::Adaptive => Resolution::Adaptive,
            VoxelResolution::Automatic { .. } | VoxelResolution::Manual { .. } if s.time_seconds.is_some() => {
                Resolution::Adaptive
            }
            VoxelResolution::Automatic { level } => Resolution::Automatic(level),
            VoxelResolution::Manual { volume } => Resolution::Volume(volume),
        },
        material: Material {
            density: s.density,
            strength: s.strength,
            elasticity: elasticity(s.elasticity),
        },
        regions: s
            .regions
            .iter()
            .map(|r| {
                let (keep, selection) = match r {
                    MaterialRegionSpec::Bodies { keep, bodies } => (*keep, Selection::Bodies(selection(bodies, read)?)),
                    MaterialRegionSpec::Faces { keep, faces, offset } => {
                        (*keep, Selection::Faces(selection(faces, read)?, *offset))
                    }
                };
                Ok(MaterialRegion { keep, selection })
            })
            .collect::<Result<_, Refusal>>()?,
        shapes: s
            .shapes
            .iter()
            .map(|shape| {
                Ok(match shape {
                    ShapeConstraintSpec::Mirror { plane } => ShapeConstraint::Mirror(kernel_choice(plane, read)?),
                    ShapeConstraintSpec::Rotation { axis, count } => {
                        ShapeConstraint::Rotation(kernel_axis(axis, read)?, *count)
                    }
                    ShapeConstraintSpec::Extrude { direction: d } => ShapeConstraint::Extrude(direction(d, read)?),
                    ShapeConstraintSpec::Print { direction: d, overhang } => {
                        ShapeConstraint::Print(direction(d, read)?, *overhang)
                    }
                })
            })
            .collect::<Result<_, Refusal>>()?,
        fixtures: s
            .fixtures
            .iter()
            .map(|g| selection(g, read))
            .collect::<Result<_, _>>()?,
        loads: s
            .loads
            .iter()
            .map(|l| {
                Ok(Load {
                    faces: selection(&l.faces, read)?,
                    magnitude: measure(l.magnitude),
                    loading: match &l.loading {
                        LoadingSpec::Force { vector } => Loading::Force((*vector).into()),
                        LoadingSpec::Normal => Loading::Normal,
                        LoadingSpec::Pressure => Loading::Pressure,
                        LoadingSpec::Torque { vector } => Loading::Torque((*vector).into()),
                        LoadingSpec::Circle { edge } => {
                            Loading::Circle(edge.as_ref().map(|e| read.reference(e)).transpose()?)
                        }
                    },
                })
            })
            .collect::<Result<_, Refusal>>()?,
        limits: s
            .limits
            .iter()
            .map(|&m| match m {
                OptimizationLimit::Mass { maximum } => Maximum::Mass(measure(maximum)),
                OptimizationLimit::Stress { maximum } => Maximum::Stress(measure(maximum)),
                OptimizationLimit::Displacement { maximum } => Maximum::Displacement(measure(maximum)),
            })
            .collect(),
    };
    if !pm_numerics::equal_exact(&s.legacy_load_offset, &0.0, "zero disables an imported offset") {
        let faces = parameters
            .loads
            .iter()
            .flat_map(|load| load.faces.iter().cloned())
            .collect();
        parameters.regions.push(MaterialRegion {
            keep: true,
            selection: Selection::Faces(faces, s.legacy_load_offset),
        });
    }
    Ok(parameters)
}

/// Records the referenced names in the order of the study, before duplicate removal.
pub(crate) fn collect(s: &OptimizationSpec, found: &mut Vec<NameId>) {
    found.extend(s.source);
    for region in &s.regions {
        match region {
            MaterialRegionSpec::Bodies { bodies, .. } => found.extend(bodies),
            MaterialRegionSpec::Faces { faces, .. } => found.extend(faces),
        }
    }
    for shape in &s.shapes {
        match shape {
            ShapeConstraintSpec::Mirror { plane } => found.extend(plane.reference()),
            ShapeConstraintSpec::Rotation { axis, .. } => found.extend(axis.name()),
            ShapeConstraintSpec::Extrude { direction } | ShapeConstraintSpec::Print { direction, .. } => {
                if let ManufacturingDirection::Axis { axis, .. } = direction {
                    found.extend(axis.name());
                }
            }
        }
    }
    found.extend(s.fixtures.iter().flatten());
    for load in &s.loads {
        found.extend(&load.faces);
        if let LoadingSpec::Circle { edge } = load.loading {
            found.extend(edge);
        }
    }
}

/// A count in a bounded grid or iteration sequence.
fn count(n: usize) -> u32 {
    u32::try_from(n).expect("the element budget and iteration bounds fit in a u32")
}

/// The displayed net and current stage belong to the same snapshot.
pub(crate) fn stage(run: &pm_features::optimization::OptimizationRun) -> (OptimizationStage, Option<OptimizationNet>) {
    use pm_features::optimization::solver::Stage;
    let (stage, net) = run.preview_stage();
    let stage = match stage {
        Stage::Layout => OptimizationStage::Layout,
        Stage::Sharpen => OptimizationStage::Sharpen,
        Stage::Fit => OptimizationStage::Fit,
        Stage::Trim => OptimizationStage::Trim,
        Stage::Size => OptimizationStage::Size,
        Stage::Verify => OptimizationStage::Verify,
        Stage::Build => OptimizationStage::Build,
    };
    (
        stage,
        net.map(|cage| {
            let topology = cage.topology();
            OptimizationNet {
                points: cage.positions().into_iter().map(Into::into).collect(),
                edges: (0..cage.edge_count())
                    .map(|i| {
                        topology
                            .edge_ends(pm_subd::EdgeIndex::from_at(i))
                            .map(|v| count(v.at()))
                    })
                    .collect(),
            }
        }),
    )
}

/// The plane of a request through the elements.
///
/// # Errors
/// `BadRequest` if its position does not lie between zero and one.
pub(crate) fn section(view: Option<ElementSection>) -> Result<Option<Section>, Refusal> {
    let Some(ElementSection { side, position }) = view else {
        return Ok(None);
    };
    let side = match side {
        ElementSide::Shortest => Side::Shortest,
        ElementSide::Middle => Side::Middle,
        ElementSide::Longest => Side::Longest,
    };
    Section::new(side, position)
        .map(Some)
        .ok_or_else(|| Refusal::BadRequest(format!("a section lies between 0 and 1, got {position}")))
}

/// The elements of a running search, with their tiles in the envelope.
pub(crate) fn elements(
    run: &pm_features::optimization::OptimizationRun,
    section: Option<Section>,
    writer: &mut EnvelopeWriter,
) -> Option<Vec<ElementSizeView>> {
    let mut tiles =
        |m: &pm_subd::FaceMesh| crate::views::region_mesh(&m.positions, &m.normals, m.triangles.as_flattened(), writer);
    let groups = run.elements(section)?;
    Some(
        groups
            .iter()
            .map(|group| ElementSizeView {
                size: group.size,
                count: count(group.count),
                solid: tiles(&group.solid),
                void: tiles(&group.void),
            })
            .collect(),
    )
}

/// The measurements of one completed step.
pub(crate) fn progress(p: Progress) -> OptimizationProgress {
    OptimizationProgress {
        iteration: count(p.iteration),
        total: count(p.total),
        rounds: count(p.rounds),
        cells: count(p.cells),
        splits: count(p.splits),
        merges: count(p.merges),
        compliance: p.compliance,
        original_mass: p.original_mass,
        mass: p.mass,
        stress: p.stress,
        displacement: p.displacement,
        done: p.done,
    }
}

/// The report of the feature that actually made this state. Suppressed features share their input state.
fn solved(part: &Part, at: usize) -> Option<(&State, &OptimizationReport)> {
    let feature = &part.features()[at];
    if feature.is_suppressed() || !matches!(feature, Feature::OptimizeTopology(_)) {
        return None;
    }
    let state = part.state_after(at)?;
    let report = state.optimization()?;
    (&report.feature == feature.name()).then_some((state, report))
}

/// Returns both control nets together. An edited definition remains available for repair after a failed
/// regeneration. A successful solve shares its cages with the editor until the user changes them.
pub(crate) fn cages(part: &Part, at: usize) -> Option<Cow<'_, OptimizationCages>> {
    let feature = &part.features()[at];
    let Feature::OptimizeTopology(study) = feature else {
        return None;
    };
    if feature.is_suppressed() || at >= part.rollback() || part.state_before(at).is_none() {
        return None;
    }
    if let Some(cages) = study.edited_cages() {
        return Some(Cow::Borrowed(cages));
    }
    let (_, report) = solved(part, at)?;
    let generated = |cage| SubdDefinition {
        cage,
        matches: Vec::new(),
    };
    Some(Cow::Owned(OptimizationCages {
        profile: generated(report.solution.cage.clone()),
        thickness: report.solution.thickness.clone().map(generated),
    }))
}

/// The tree may reopen a failed edit even when no equilibrium is available.
pub(crate) fn cages_view(part: &Part, at: usize) -> Option<OptimizationCagesView> {
    let cages = cages(part, at)?;
    Some(OptimizationCagesView {
        thickness: cages.thickness.is_some(),
        edited: matches!(cages, Cow::Borrowed(_)),
    })
}

/// The measurements of the current equilibrium.
pub(crate) fn report(part: &Part, at: usize, names: &mut NameTable) -> Option<Box<OptimizationReportView>> {
    let (state, report) = solved(part, at)?;
    let result = &report.solution;
    Some(Box::new(OptimizationReportView {
        body: names.id(state.world().body(report.body).name()),
        mass: result.mass,
        control_points: count(result.control_points),
        volume: result.volume,
        density_iteration: result.density_iteration.map(count),
        stress_999: result.stress_999,
        fixture_area: result.fixture_area,
        fixture_pull: result.fixture_pull,
        load_displacement: result.load_displacement,
        best: progress(result.best),
        history: result.history.iter().copied().map(progress).collect(),
        dimensions: result.dimensions.map(count),
    }))
}

/// The diagram on the wire, with its axes already resolved by the feature.
pub(crate) fn guides(g: pm_features::optimization::solver::Guides) -> OptimizationGuidesView {
    use pm_features::optimization::solver::Mark;
    let lines = g
        .lines
        .into_iter()
        .map(|(mark, points)| OptimizationLine {
            mark: match mark {
                Mark::Symmetry => OptimizationMark::Symmetry,
                Mark::Axis => OptimizationMark::Axis,
                Mark::Sector => OptimizationMark::Sector,
                Mark::Direction => OptimizationMark::Direction,
                Mark::Bed => OptimizationMark::Bed,
                Mark::Build => OptimizationMark::Build,
                Mark::Bead => OptimizationMark::Bead,
                Mark::Fixed => OptimizationMark::Fixed,
                Mark::Load => OptimizationMark::Load,
            },
            points: points.into_iter().map(Into::into).collect(),
        })
        .collect();
    OptimizationGuidesView {
        pitch: g.pitch,
        suggested_radius: g.suggested_radius,
        least_feature: g.least_feature,
        dimensions: g.dimensions.map(count),
        lines,
    }
}
