//! The extrude feature: chosen regions of a planar sketch extruded perpendicular to its plane, one tool body per
//! profile, which becomes a body of its own or is united with, subtracted from or intersected with the bodies of a
//! scope.
//!
//! **One feature with a result kind instead of a cut of its own.** The kind of the feature is part of the name of
//! every face it creates (`Extrude 3 · Side(…)`). Were a cut a feature of its own, every reference to its faces would
//! lose its target as soon as the user switched between a new body and removing material, because Extrude 3 would
//! become Cut 1.

use pm_geometric_algorithms::IntersectionError;
use pm_geometry::{CurveEval, Frame, Plane};
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{Transform, Vec3};
use pm_operations::prelude::*;
use pm_operations::{
    BoolOp, BooleanError, BooleanResult, CandidatePair, ProfileLoop, ProfileSegment, SweepCell, SweepEnd, SweepError,
};
use pm_sketch::{SketchLoop, SketchProfile};
use pm_topology::{BodyId, BodyKind, Direction, EdgeId, FaceId, VertexId, World};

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

/// What happens to the tool bodies. The scope is explicit: which bodies are affected stands in it, and nothing is
/// united by itself.
#[derive(Clone, Debug, PartialEq)]
pub enum ExtrudeOperation {
    /// Every tool becomes a body of its own.
    NewBody,
    /// The tools are united with the bodies of the scope.
    Add(Vec<Reference>),
    /// The tools are subtracted from the bodies of the scope.
    Remove(Vec<Reference>),
    /// Of the bodies of the scope remains what lies in a tool.
    Intersect(Vec<Reference>),
}

impl ExtrudeOperation {
    /// The references of the scope, empty for a new body.
    pub fn scope(&self) -> &[Reference] {
        match self {
            ExtrudeOperation::NewBody => &[],
            ExtrudeOperation::Add(scope) | ExtrudeOperation::Remove(scope) | ExtrudeOperation::Intersect(scope) => {
                scope
            }
        }
    }

    /// The references of the scope, writable.
    fn scope_mut(&mut self) -> &mut [Reference] {
        match self {
            ExtrudeOperation::NewBody => &mut [],
            ExtrudeOperation::Add(scope) | ExtrudeOperation::Remove(scope) | ExtrudeOperation::Intersect(scope) => {
                scope
            }
        }
    }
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
    pub fn operation(&self) -> &ExtrudeOperation {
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
    ///    after their faces at the end of the feature.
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
        let (sketch, regions) = self.resolve_regions(ctx)?;
        let targets = self.resolve_scope(ctx)?;
        let entry = ctx.input().sketch_at(sketch);
        let profiles = entry.sketch.profiles(&regions).map_err(FeatureError::Sketch)?;
        let frame = *entry.sketch.frame();
        let normal = if self.flip { -frame.z() } else { frame.z() };
        let (a, b) = self.lengths(ctx, &frame, normal)?;
        let mut tools = Vec::with_capacity(profiles.len());
        for profile in &profiles {
            tools.push(tool(ctx, &frame, profile, normal * a, normal * (b - a))?);
        }
        match &self.operation {
            ExtrudeOperation::NewBody => Ok(()),
            ExtrudeOperation::Add(_) => add(ctx, &targets, &tools, &profiles),
            ExtrudeOperation::Remove(_) => remove(ctx, &targets, &tools),
            ExtrudeOperation::Intersect(_) => intersect(ctx, &targets, &tools),
        }
    }

    /// The bodies of the scope by the common rules: every reference resolved with [`Need::Many`] to bodies, double
    /// hits removed, ordered by their names; empty for a new body.
    ///
    /// # Errors
    /// [`ParameterError::EmptyScope`] for an operation with a scope without references; [`FeatureError::Reference`]
    /// for a reference that does not resolve or names no body; [`ParameterError::NotSolid`] for a sheet.
    fn resolve_scope(&self, ctx: &mut Regeneration<'_>) -> Result<Vec<BodyId>, FeatureError> {
        let scope = self.operation.scope();
        if self.operation == ExtrudeOperation::NewBody {
            return Ok(Vec::new());
        }
        if scope.is_empty() {
            return Err(FeatureError::Parameter(ParameterError::EmptyScope));
        }
        let first = self.references().len() - scope.len();
        let mut bodies: Vec<(Name, BodyId)> = Vec::new();
        for index in first..first + scope.len() {
            for hit in ctx.resolve(index, EntityKind::Body, Need::Many)?.hits {
                let Located::Body(body) = hit else {
                    panic!("a reference to a body resolves to bodies");
                };
                if !bodies.iter().any(|&(_, b)| b == body) {
                    bodies.push((ctx.input().name_of(hit), body));
                }
            }
        }
        bodies.sort();
        for (name, body) in &bodies {
            if ctx.input().world().body(*body).kind() != BodyKind::Solid {
                return Err(FeatureError::Parameter(ParameterError::NotSolid { body: name.clone() }));
            }
        }
        Ok(bodies.into_iter().map(|(_, b)| b).collect())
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
/// a new body, which is returned; the sheet is removed afterwards.
fn tool(
    ctx: &mut Regeneration<'_>,
    frame: &Frame,
    profile: &SketchProfile,
    start: Vec3,
    vector: Vec3,
) -> Result<BodyId, FeatureError> {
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
    let solid = match extruded {
        Ok(solid) => solid,
        Err(SweepError::TooShort(height)) => {
            return Err(FeatureError::Operation(OperationFailure {
                operation: OperationKind::Extrude,
                error: OperationError::Sweep(SweepError::TooShort(height)),
                objects: Vec::new(),
                position: None,
            }));
        }
        Err(other) => impossible(OperationError::Sweep(other)),
    };
    ctx.state_mut().world_mut().remove_body(sheet);
    Ok(solid)
}

/// A boolean on the world of the state, its error translated into the error of the feature: the IDs it names become
/// names where the objects have one (objects new in this feature, such as the edges of a tool, have none yet), and
/// the place it names becomes the position.
fn boolean(
    ctx: &mut Regeneration<'_>,
    target: BodyId,
    tools: &[BodyId],
    op: BoolOp,
) -> Result<BooleanResult, FeatureError> {
    let result = ctx.operation(OperationKind::Boolean, |world| world.boolean(target, tools, op));
    result.map_err(|error| {
        let world = ctx.state().world();
        let face = |f: FaceId| world.faces().try_get(f).map(|x| x.name().clone());
        let edge = |e: EdgeId| world.edges().try_get(e).and_then(|x| x.name().cloned());
        let vertex = |v: VertexId| world.vertices().try_get(v).and_then(|x| x.name().cloned());
        let body = |b: BodyId| world.bodies().try_get(b).map(|x| x.name().clone());
        let (objects, position): (Vec<Option<Name>>, Option<Vec3>) = match &error {
            BooleanError::OpenOperand(b) => (vec![body(*b)], None),
            BooleanError::ToleranceExceeded(p, _) => (Vec::new(), Some(*p)),
            BooleanError::BelowMinimumSize(a, b) => (vec![vertex(*a), vertex(*b)], None),
            BooleanError::NotManifold(edges) => (edges.iter().map(|&e| edge(e)).collect(), None),
            BooleanError::Touching(a, b) => (vec![face(*a), face(*b)], None),
            BooleanError::IntersectionFailed(pair, why) => {
                let objects = match *pair {
                    CandidatePair::VertexVertex(a, b) => vec![vertex(a), vertex(b)],
                    CandidatePair::VertexEdge(v, e) => vec![vertex(v), edge(e)],
                    CandidatePair::EdgeEdge(a, b) => vec![edge(a), edge(b)],
                    CandidatePair::VertexFace(v, f) => vec![vertex(v), face(f)],
                    CandidatePair::EdgeFace(e, f) => vec![edge(e), face(f)],
                    CandidatePair::FaceFace(a, b) => vec![face(a), face(b)],
                };
                let near = match *why {
                    IntersectionError::NotConverged(p) | IntersectionError::Unsupported(p) => p,
                };
                (objects, Some(near))
            }
        };
        FeatureError::Operation(OperationFailure {
            operation: OperationKind::Boolean,
            error: OperationError::Boolean(Box::new(error)),
            objects: objects.into_iter().flatten().collect(),
            position,
        })
    })
}

/// `Add`: one union of the first body of the scope with the other bodies and the tools. A tool that stays a body of
/// its own carries the name `Body()` of this feature after it, and the regions of its profile are named by its cap
/// `Start(regions)`: a tool is connected, so its cap lies in exactly one separate body.
///
/// # Errors
/// [`ParameterError::NoContact`] with the regions of the profiles whose tools stay separate; the errors of the
/// boolean.
fn add(
    ctx: &mut Regeneration<'_>,
    targets: &[BodyId],
    tools: &[BodyId],
    profiles: &[SketchProfile],
) -> Result<(), FeatureError> {
    let others: Vec<BodyId> = targets[1..].iter().chain(tools).copied().collect();
    let result = boolean(ctx, targets[0], &others, BoolOp::Unite)?;
    let new = ctx.created(Token::Body, Vec::new());
    let world = ctx.state().world();
    let mut regions: Vec<Name> = Vec::new();
    for &b in result.bodies.iter().filter(|&&b| *world.body(b).name() == new) {
        for profile in profiles {
            let cap = ctx.created(Token::Start, profile.regions.clone());
            if world.body(b).faces().any(|f| *f.name() == cap) {
                regions.extend(profile.regions.iter().cloned());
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
fn remove(ctx: &mut Regeneration<'_>, targets: &[BodyId], tools: &[BodyId]) -> Result<(), FeatureError> {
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
        overlap |= boolean(ctx, t, &ts, BoolOp::Subtract)?.overlaps.iter().any(|&o| o);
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
            left += boolean(ctx, target, &[tool], BoolOp::Intersect)?.bodies.len();
        }
        if left == 0 {
            return Err(FeatureError::Parameter(ParameterError::NoOverlap(vec![name])));
        }
    }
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
