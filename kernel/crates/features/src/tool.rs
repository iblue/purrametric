//! What the features that sweep regions of a sketch into tool bodies share (Extrude, Revolve, Sweep, and Loft through
//! the regions of several sketches): resolving the regions and the scope, building the tool of a profile (carrying it
//! into space as a planar sheet, sweeping that, naming the cells of the sweep, translating its failures), and what
//! happens to the tools by the result kind.
//!
//! **One feature with a result kind instead of a cut of its own.** The kind of the feature is part of the name of
//! every face it creates (`Extrude 3 · Side(…)`). Were a cut a feature of its own, every reference to its faces would
//! lose its target as soon as the user switched between a new body and removing material, because Extrude 3 would
//! become Cut 1. The same holds for a revolved cut.

use pm_analysis::prelude::*;
use pm_geometry::{CurveEval, Frame, Line, Plane};
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{Box3, MAX_LOCAL_TOL, MIN_FEATURE_FACTOR, Transform, Vec3};
use pm_operations::prelude::*;
use pm_operations::{BoolOp, ProfileLoop, ProfileSegment, SweepCell, SweepEnd, SweepError, SweepPath};
use pm_sketch::{SketchLoop, SketchProfile};
use pm_topology::{BodyId, BodyKind, Direction, World};

use crate::error::{FeatureError, OperationError, OperationFailure, OperationKind, ParameterError};
use crate::reference::{Located, Need};
use crate::regeneration::{Regeneration, impossible};
use crate::state::State;

/// What happens to the tool bodies of a feature. The scope is explicit: which bodies are affected stands in it, and
/// nothing is united by itself.
///
/// Deviation: one type for the result kind of Extrude, Revolve, Sweep and Loft, named after what it applies to instead
/// of `ExtrudeOperation`, because these features share it and its meaning.
#[derive(Clone, Debug, PartialEq)]
pub enum ToolOperation {
    /// Every tool becomes a body of its own.
    NewBody,
    /// The tools are united with the bodies of the scope.
    Add(Vec<Reference>),
    /// The tools are subtracted from the bodies of the scope.
    Remove(Vec<Reference>),
    /// Of the bodies of the scope remains what lies in a tool.
    Intersect(Vec<Reference>),
}

impl ToolOperation {
    /// The references of the scope, empty for a new body.
    pub fn scope(&self) -> &[Reference] {
        match self {
            ToolOperation::NewBody => &[],
            ToolOperation::Add(scope) | ToolOperation::Remove(scope) | ToolOperation::Intersect(scope) => scope,
        }
    }

    /// The references of the scope, writable.
    pub(crate) fn scope_mut(&mut self) -> &mut [Reference] {
        match self {
            ToolOperation::NewBody => &mut [],
            ToolOperation::Add(scope) | ToolOperation::Remove(scope) | ToolOperation::Intersect(scope) => scope,
        }
    }

    /// The bodies of the scope ([`resolve_scope`] over the references of the scope, the first at `first` in the order
    /// of the references of the feature); empty for a new body.
    ///
    /// # Errors
    /// [`ParameterError::EmptyScope`] for an operation with a scope without references; those of [`resolve_scope`].
    pub(crate) fn resolve_scope(&self, ctx: &mut Regeneration<'_>, first: usize) -> Result<Vec<BodyId>, FeatureError> {
        if *self == ToolOperation::NewBody {
            return Ok(Vec::new());
        }
        resolve_scope(ctx, self.scope(), first)
    }

    /// Applies the result kind to the tools (see the variants).
    ///
    /// - `NewBody`: every tool is a body of its own.
    /// - `Add`: one union with the first body of the scope as target and the other bodies and the tools as tools. A
    ///   tool that touches no body of the scope (or only in an edge or a point) stays a body of its own named `Body()`:
    ///   the feature fails, since the user wanted to add material. Which tool stayed is told by its marker face.
    /// - `Remove`: per body of the scope a subtraction of all tools (copies for every body but the last, because a
    ///   boolean consumes its tools). It fails if no tool shares volume with any body.
    /// - `Intersect`: per body t of the scope, t ∩ (the union of the tools): t is intersected with every tool on its
    ///   own (with a copy of t for every tool but the last), because one intersection with all tools in turn would
    ///   leave t ∩ T₁ ∩ T₂, nothing for two separate profiles. It fails if nothing remains of a body.
    ///
    /// # Errors
    /// [`ParameterError::NoContact`], [`ParameterError::NothingRemoved`] and [`ParameterError::NoOverlap`] for an
    /// operation without effect; the errors of the booleans.
    ///
    /// # Cost
    /// The booleans; for `Remove` with k bodies k − 1 copies of every tool, for `Intersect` with m tools m − 1 copies
    /// of every body of the scope.
    pub(crate) fn apply(
        &self,
        ctx: &mut Regeneration<'_>,
        targets: &[BodyId],
        tools: &[Tool],
    ) -> Result<(), FeatureError> {
        let bodies: Vec<BodyId> = tools.iter().map(|t| t.body).collect();
        match self {
            ToolOperation::NewBody => Ok(()),
            ToolOperation::Add(_) => add(ctx, targets, tools),
            ToolOperation::Remove(_) => remove(ctx, targets, &bodies),
            ToolOperation::Intersect(_) => intersect(ctx, targets, &bodies),
        }
    }
}

/// The bodies of a scope by the common rules: every reference of `scope` (the first at `first` in the order of the
/// references of the feature) resolved with [`Need::Many`] to bodies, double hits removed, ordered by their names
/// (not by the order of the references: the first is the target of a union and keeps its name, which must not depend
/// on the order the user clicked), every body a solid.
///
/// # Errors
/// [`ParameterError::EmptyScope`] without references; [`FeatureError::Reference`] for a reference that does not resolve
/// or names no body; [`ParameterError::NotSolid`] for a sheet.
pub(crate) fn resolve_scope(
    ctx: &mut Regeneration<'_>,
    scope: &[Reference],
    first: usize,
) -> Result<Vec<BodyId>, FeatureError> {
    if scope.is_empty() {
        return Err(FeatureError::Parameter(ParameterError::EmptyScope));
    }
    let bodies = ctx.resolve_bodies(first..first + scope.len())?;
    for (name, body) in &bodies {
        if ctx.input().world().body(*body).kind() != BodyKind::Solid {
            return Err(FeatureError::Parameter(ParameterError::NotSolid { body: name.clone() }));
        }
    }
    Ok(bodies.into_iter().map(|(_, b)| b).collect())
}

/// What an end through all adds beyond the bodies it goes through, in mm: the minimum size of an edge at the largest
/// local tolerance ([`MIN_FEATURE_FACTOR`] · [`MAX_LOCAL_TOL`], 10⁻² mm). So the end lies apart from every face of the
/// bodies by more than the sum of any two tolerances, also where the box is exactly as far as the end (a part flat in
/// the direction of the tool), and the piece of a tool beyond the bodies has edges no check refuses. Its value is
/// measured for the extrusion, see [`crate::EndCondition::ThroughAll`]; a hole uses it at both ends of its tool.
pub const THROUGH_ALL_MARGIN: f64 = MIN_FEATURE_FACTOR * MAX_LOCAL_TOL;

/// The box of the bodies `bodies` of the state `state`: the union of their boxes in space.
///
/// # Cost
/// A box per face of every body, plus O(faces of the world) per body to find them.
pub(crate) fn bodies_box(state: &State, bodies: &[BodyId]) -> Box3 {
    bodies.iter().fold(Box3::empty(), |reach, &body| {
        reach.union(&state.world().body(body).bounding_box(&Transform::IDENTITY))
    })
}

/// A tool body of one profile, with what tells it apart after a union.
#[derive(Clone, Debug)]
pub(crate) struct Tool {
    /// The body.
    pub(crate) body: BodyId,
    /// The name of a face the tool has, by which a body that stays separate after a union is recognised as this tool:
    /// its cap at the start, or its first face. Two profiles of one sketch that share an entity share the names of its
    /// side faces; a marker that is a side face may then name the other tool too, and the error names both.
    pub(crate) marker: Name,
    /// The regions of the profile.
    pub(crate) regions: Vec<Name>,
}

/// The motion that sweeps the sheet of a profile into its tool.
///
/// Decision: an enum and not a closure around the operation, because the operations are generic over the callback
/// that names the cells, and a closure cannot be; a `&mut dyn FnMut` would be a dynamic call per cell for nothing. The
/// enum also gives the kind of the operation and the names of the path.
#[derive(Clone, Copy)]
pub(crate) enum ToolMotion<'a> {
    /// Extruded by the vector.
    Extrude(Vec3),
    /// Revolved about the axis by the angle in (0, 2π].
    Revolve(&'a Line, f64),
    /// Swept along the path, whose segments are the entities of these names.
    Path(&'a SweepPath, &'a [Name]),
}

impl<'a> ToolMotion<'a> {
    /// The operation of the motion.
    fn kind(self) -> OperationKind {
        match self {
            ToolMotion::Extrude(_) => OperationKind::Extrude,
            ToolMotion::Revolve(..) => OperationKind::Revolve,
            ToolMotion::Path(..) => OperationKind::Sweep,
        }
    }

    /// The names of the entities of the path by segment, for a motion along a path.
    fn path_names(self) -> Option<&'a [Name]> {
        match self {
            ToolMotion::Path(_, names) => Some(names),
            ToolMotion::Extrude(_) | ToolMotion::Revolve(..) => None,
        }
    }
}

/// The tool of one profile: the loops of `profile` carried from the sketch into space by `place`, swept on `plane` by
/// `motion` ([`swept_body`]), the faces named by [`cell_name`], the regions those of the profile, whatever the
/// operation of the feature; the sheet's face is named `Start(regions)`. The marker of the tool comes from [`marker`].
///
/// # Errors
/// Those of [`swept_body`].
///
/// # Cost
/// As [`swept_body`].
pub(crate) fn swept_tool(
    ctx: &mut Regeneration<'_>,
    profile: &SketchProfile,
    place: &Transform,
    plane: Plane,
    motion: ToolMotion<'_>,
) -> Result<Tool, FeatureError> {
    let loops = profile_loops(&profile.loops, place);
    let feature = ctx.feature().clone();
    let cap = ctx.created(Token::Start, profile.regions.clone());
    let names = motion.path_names();
    let name = |world: &World, cell| cell_name(&feature, &profile.regions, names, world, cell);
    let solid = swept_body(ctx, &loops, plane, motion, cap, name)?;
    let marker = marker(ctx, solid, &profile.regions);
    Ok(Tool {
        body: solid,
        marker,
        regions: profile.regions.clone(),
    })
}

/// A body swept from loops in space: the planar sheet of `loops` on `plane` (its face named `sheet_face`, the edges
/// named as the segments), swept by `motion` into a new body named `Body()` of the feature, the cells named by `name`,
/// the sides on one surface merged into one face with both names ([`Regeneration::merge_swept`]), the sheet removed.
/// Edges and vertices `name` leaves implicit are named after their faces at the end of the feature. A failed sweep
/// leaves no body behind, so that the feature can sweep otherwise.
///
/// # Preconditions
/// `loops` bound a planar region on `plane` as [`pm_operations::OperationsWorld::planar_sheet`] requires.
///
/// # Errors
/// [`FeatureError::Operation`] with the error of the sweep ([`sweep_failure`]), its objects named by the edges of the
/// sheet.
///
/// # Cost
/// Per segment of the loops a vertex, an edge and a lane of the sheet, and the sweep: O(segments × segments of the
/// path) objects.
pub(crate) fn swept_body(
    ctx: &mut Regeneration<'_>,
    loops: &[ProfileLoop],
    plane: Plane,
    motion: ToolMotion<'_>,
    sheet_face: Name,
    name: impl Fn(&World, SweepCell) -> Option<Name>,
) -> Result<BodyId, FeatureError> {
    let sheet = sheet(ctx, loops, plane, sheet_face);
    let body = ctx.created(Token::Body, Vec::new());
    let (kind, names) = (motion.kind(), motion.path_names());
    let swept = ctx.operation(kind, |world| match motion {
        ToolMotion::Extrude(vector) => world.extrude(sheet, vector, body, name),
        ToolMotion::Revolve(axis, angle) => world.revolve(sheet, axis, angle, body, name),
        ToolMotion::Path(path, _) => world.sweep(sheet, path, body, name),
    });
    let solid = match swept {
        Ok(solid) => solid,
        Err(error) => {
            let failure = sweep_failure(ctx.state().world(), kind, error, names);
            ctx.state_mut().world_mut().remove_body(sheet);
            return Err(failure);
        }
    };
    ctx.merge_swept(solid);
    ctx.state_mut().world_mut().remove_body(sheet);
    Ok(solid)
}

/// The marker of the tool `solid` of the regions `regions` (see [`Tool::marker`]): the name `Start(regions)` of its cap
/// at the start, or the name of its first face if it has no caps, as after a full turn or along a closed path.
///
/// # Cost
/// A run over the faces of the body, O(faces of the world) at worst.
pub(crate) fn marker(ctx: &Regeneration<'_>, solid: BodyId, regions: &[Name]) -> Name {
    let start = ctx.created(Token::Start, regions.to_vec());
    let body = ctx.state().world().body(solid);
    if body.faces().any(|f| *f.name() == start) {
        start
    } else {
        body.faces().next().expect("a tool has faces").name().clone()
    }
}

/// The index of the sketch of the regions referenced at `indices` and the names of the regions hit.
///
/// # Errors
/// [`FeatureError::Reference`] for a reference that does not resolve; [`ParameterError::RegionsFromDifferentSketches`]
/// if the regions lie in more than one sketch.
pub(crate) fn resolve_regions(
    ctx: &mut Regeneration<'_>,
    indices: std::ops::Range<usize>,
) -> Result<(u32, Vec<Name>), FeatureError> {
    let mut groups = resolve_in_sketches(ctx, indices, EntityKind::Region)?;
    if groups.len() == 1 {
        return Ok(groups.remove(0));
    }
    let sketches = groups.into_iter().map(|(sketch, _)| sketch).collect();
    Err(FeatureError::Parameter(ParameterError::RegionsFromDifferentSketches(
        sketch_names(ctx, sketches),
    )))
}

/// The hits of references in one sketch: the index of the sketch in the state and the names of the hits, in the order
/// of the references ([`resolve_in_sketches`]).
pub(crate) type SketchHits = (u32, Vec<Name>);

/// The objects of kind `kind` (regions or entities) the references at `indices` resolve to, each with [`Need::Many`],
/// grouped by sketch: per sketch, in the order the sketches are first hit, its index and the names of its hits in the
/// order of the references. One group for the regions of an extrusion; one group per section for a loft, whose
/// sections follow the order in which the user chose them.
///
/// # Errors
/// [`FeatureError::Reference`] for a reference that does not resolve.
///
/// # Cost
/// The resolutions, plus O(hits × sketches) to group them.
pub(crate) fn resolve_in_sketches(
    ctx: &mut Regeneration<'_>,
    indices: std::ops::Range<usize>,
    kind: EntityKind,
) -> Result<Vec<SketchHits>, FeatureError> {
    let mut groups: Vec<SketchHits> = Vec::new();
    for index in indices {
        let resolution = ctx.resolve(index, kind, Need::Many)?;
        for hit in resolution.hits {
            let sketch = match hit {
                Located::Region(sketch, _) | Located::SketchEntity(sketch, _) => sketch,
                _ => panic!("a reference to a region or an entity resolves to objects of a sketch"),
            };
            let name = ctx.input().name_of(hit);
            match groups.iter_mut().find(|(s, _)| *s == sketch) {
                Some((_, names)) => names.push(name),
                None => groups.push((sketch, vec![name])),
            }
        }
    }
    Ok(groups)
}

/// The middle of the profile of the regions `regions` (named in `state`) of the sketch in `frame`, in space: the centre
/// of the box of their outer loops in the plane of the sketch. Where the length or the angle of a feature that sweeps
/// the regions is measured from ([`crate::ParameterLocation`]). It need not lie inside a region (e.g. a ring), only
/// within the profile's extent.
///
/// # Preconditions
/// At least one region; every name is that of a region of the sketch in `frame`.
///
/// # Cost
/// A lookup per region and a box per segment of its outer loop.
pub(crate) fn profile_center(state: &State, frame: &Frame, regions: &[Name]) -> Vec3 {
    let bounds = regions_box(state, regions, &frame.to_world().inverse());
    assert!(!bounds.is_empty(), "a profile has at least one region");
    let center = bounds.center();
    frame.to_world().apply_point(Vec3::new(center.x, center.y, 0.0))
}

/// The box of the outer loops of the regions `regions` (named in `state`) in the coordinates `into` (a transform from
/// the world into them): the union of the boxes of the regions, carried from their sketch into the world first. The box
/// of every segment is taken in those coordinates, so along each of their axes it bounds the profile as closely as the
/// boxes of the curves do (exactly for lines and arcs); e.g. the extent of a profile along a direction in its plane is
/// that along the x axis of a frame with that x axis.
///
/// # Preconditions
/// Every name is that of a region in `state`.
///
/// # Cost
/// A lookup per region and a box per segment of its outer loop.
pub(crate) fn regions_box(state: &State, regions: &[Name], into: &Transform) -> Box3 {
    regions.iter().fold(Box3::empty(), |b, name| {
        let region = state.locate(name).expect("a resolved region is in the state");
        b.union(&state.box_of(region, into).expect("a region has a box"))
    })
}

/// The names of the sketches with these indices, sorted.
pub(crate) fn sketch_names(ctx: &Regeneration<'_>, sketches: Vec<u32>) -> Vec<Name> {
    let mut names: Vec<Name> = sketches
        .into_iter()
        .map(|s| ctx.input().sketch_at(s).name.clone())
        .collect();
    names.sort();
    names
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

/// The planar sheet of the loops of `profile` carried from the sketch into space by `place`, on `plane`, named
/// `Start(regions)` and `Body()` of the feature ([`sheet`]): an intermediate result the feature removes after using it,
/// e.g. a section of a loft.
pub(crate) fn profile_sheet(
    ctx: &mut Regeneration<'_>,
    profile: &SketchProfile,
    place: &Transform,
    plane: Plane,
) -> BodyId {
    let loops = profile_loops(&profile.loops, place);
    let cap = ctx.created(Token::Start, profile.regions.clone());
    sheet(ctx, &loops, plane, cap)
}

/// The planar sheet of `loops` on `plane`, its face named `face` and the body `Body()` of the feature: an intermediate
/// result the feature removes after sweeping it.
fn sheet(ctx: &mut Regeneration<'_>, loops: &[ProfileLoop], plane: Plane, face: Name) -> BodyId {
    let body = ctx.created(Token::Body, Vec::new());
    ctx.operation(OperationKind::PlanarSheet, |world| {
        world.planar_sheet(plane, loops, face, body)
    })
    .unwrap_or_else(|e| impossible(OperationError::Profile(e)))
}

/// The name of a cell of the sweep of a profile with the regions `regions`: a side face after the entity of its edge
/// (the edges of the sheet carry the names of their entities) and, along a path of entities, the entity of its
/// segment (`path`, by segment); the caps after the regions; edges and vertices stay implicit.
fn cell_name(feature: &Name, regions: &[Name], path: Option<&[Name]>, world: &World, cell: SweepCell) -> Option<Name> {
    let created = |role, sources| Some(Name::created(feature.clone(), role, sources));
    match cell {
        SweepCell::Side(edge, segment) => {
            let entity = world
                .edge(edge)
                .name()
                .expect("the edges of a sheet carry the names of their entities");
            let mut sources = vec![entity.clone()];
            if let Some(path) = path {
                sources.push(path[segment as usize].clone());
            }
            created(Token::Side, sources)
        }
        SweepCell::Cap(_, SweepEnd::Start) => created(Token::Start, regions.to_vec()),
        SweepCell::Cap(_, SweepEnd::End) => created(Token::End, regions.to_vec()),
        SweepCell::Rail(..) | SweepCell::EdgeCopy(..) | SweepCell::VertexCopy(..) => None,
    }
}

/// The failure of a feature from a failed sweep `operation` of the sheet `sheet`: the objects the error names, as
/// names (an edge of the sheet by the name of its entity, a segment of the path by `path`, the joint between two
/// segments by both).
fn sweep_failure(world: &World, operation: OperationKind, error: SweepError, path: Option<&[Name]>) -> FeatureError {
    let segment = |k: u32| path.map(|p| p[k as usize].clone());
    let objects: Vec<Name> = match error {
        SweepError::TooShort(_) | SweepError::CrossesAxis(_) | SweepError::TwistDoesNotClose => Vec::new(),
        SweepError::Unsupported(edge, _) => world.edge(edge).name().cloned().into_iter().collect(),
        SweepError::AxisNotInPlane(k)
        | SweepError::UnsupportedPath(k)
        | SweepError::Reverses(k)
        | SweepError::Folds(k)
        | SweepError::NotNormalToPath(k) => segment(k).into_iter().collect(),
        SweepError::PathCorner(joint) => match path {
            Some(p) => {
                let after = joint as usize;
                let before = (after + p.len() - 1) % p.len();
                vec![p[before].clone(), p[after].clone()]
            }
            None => Vec::new(),
        },
    };
    FeatureError::Operation(OperationFailure {
        operation,
        error: OperationError::Sweep(error),
        objects,
        position: None,
    })
}

/// `Add`: one union of the first body of the scope with the other bodies and the tools. A tool that stays a body of
/// its own carries the name `Body()` of this feature after it, and is recognised by its marker.
///
/// # Errors
/// [`ParameterError::NoContact`] with the regions of the profiles whose tools stay separate; the errors of the
/// boolean.
fn add(ctx: &mut Regeneration<'_>, targets: &[BodyId], tools: &[Tool]) -> Result<(), FeatureError> {
    let others: Vec<BodyId> = targets[1..]
        .iter()
        .copied()
        .chain(tools.iter().map(|t| t.body))
        .collect();
    let result = ctx.boolean(targets[0], &others, BoolOp::Unite)?;
    let new = ctx.created(Token::Body, Vec::new());
    let world = ctx.state().world();
    let mut regions: Vec<Name> = Vec::new();
    for &b in result.bodies.iter().filter(|&&b| *world.body(b).name() == new) {
        for tool in tools {
            if world.body(b).faces().any(|f| *f.name() == tool.marker) {
                regions.extend(tool.regions.iter().cloned());
            }
        }
    }
    if regions.is_empty() {
        Ok(())
    } else {
        regions.sort();
        regions.dedup();
        Err(FeatureError::Parameter(ParameterError::NoContact(regions)))
    }
}

/// `Remove`: per body of the scope one subtraction of all tools, with copies of the tools for every body but the
/// last.
///
/// # Errors
/// [`ParameterError::NothingRemoved`] if no tool shares volume with any body; the errors of the booleans.
pub(crate) fn remove(ctx: &mut Regeneration<'_>, targets: &[BodyId], tools: &[BodyId]) -> Result<(), FeatureError> {
    let mut overlap = false;
    for (i, &t) in targets.iter().enumerate() {
        let ts: Vec<BodyId> = if i + 1 == targets.len() {
            tools.to_vec()
        } else {
            tools
                .iter()
                .map(|&w| ctx.state_mut().world_mut().copy_body(w))
                .collect()
        };
        overlap |= ctx.boolean(t, &ts, BoolOp::Subtract)?.overlaps.iter().any(|&o| o);
    }
    if overlap {
        Ok(())
    } else {
        Err(FeatureError::Parameter(ParameterError::NothingRemoved))
    }
}

/// `Intersect`: per body t of the scope, t intersected with every tool on its own, with a copy of t for every tool
/// but the last and copies of the tools for every body but the last.
///
/// # Errors
/// [`ParameterError::NoOverlap`] with the name of the first body of which nothing remains; the errors of the
/// booleans.
fn intersect(ctx: &mut Regeneration<'_>, targets: &[BodyId], tools: &[BodyId]) -> Result<(), FeatureError> {
    for (i, &t) in targets.iter().enumerate() {
        let name = ctx.state().world().body(t).name().clone();
        let mut left = 0;
        for (j, &w) in tools.iter().enumerate() {
            let target = if j + 1 == tools.len() {
                t
            } else {
                ctx.state_mut().world_mut().copy_body(t)
            };
            let tool = if i + 1 == targets.len() {
                w
            } else {
                ctx.state_mut().world_mut().copy_body(w)
            };
            left += ctx.boolean(target, &[tool], BoolOp::Intersect)?.bodies.len();
        }
        if left == 0 {
            return Err(FeatureError::Parameter(ParameterError::NoOverlap(vec![name])));
        }
    }
    Ok(())
}
