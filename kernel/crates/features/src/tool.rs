//! What the features that sweep the profile of a sketch share (Extrude, Revolve, Sweep, and Loft through the profiles of
//! several sketches): what they build from it ([`ProfileResult`]), resolving the regions, the curves and the scope,
//! building the tool of a profile (carrying it into space as a planar sheet, sweeping that, naming the cells of the
//! sweep, translating its failures) or the sheets of its contours, and what happens to the tools by the result kind.
//!
//! **The dimension of the profile.** The areas of regions are swept into solids, the tools; contours, the boundaries
//! of regions and the chains of curves, into sheets. The side faces carry the same names either way
//! (`Extrude 3 · Side(…)`), so a reference to one survives switching between a solid and a surface.
//!
//! **One feature with a result kind instead of a cut of its own.** The kind of the feature is part of the name of
//! every face it creates (`Extrude 3 · Side(…)`). Were a cut a feature of its own, every reference to its faces would
//! lose its target as soon as the user switched between a new body and removing material, because Extrude 3 would
//! become Cut 1. The same holds for a revolved cut.

use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_geometry::{ChainPiece, CurveEval, CurvePart, CurvesPlane, Frame, Line, Plane};
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{
    Box3, Comparison, LINEAR_RESOLUTION, MAX_LOCAL_TOL, MIN_FEATURE_FACTOR, Transform, Vec3, larger_tolerance,
    same_parameter,
};
use pm_operations::prelude::*;
use pm_operations::{
    BoolOp, KnitError, ProfileContour, ProfileLoop, ProfileSegment, SweepCell, SweepEnd, SweepError, SweepPath,
};
use pm_operations::{CurveFit, CurveProfile};
use pm_sketch::{EntityId, Sketch, SketchContour, SketchError, SketchLoop, SketchProfile, SketchSegment, SketchSpace};
use pm_topology::{BodyId, BodyKind, Direction, EdgeChain, EdgeId, FaceId, FaceRef, World};

use crate::copies::Creator;
use crate::curves::CurveEntry;
use crate::error::{FeatureError, OperationError, OperationFailure, OperationKind, ParameterError};
use crate::held_references::holds_references;
use crate::parameter::{FeatureParameter, NumberSlot};
use crate::reference::{Located, Need, ReferenceError};
use crate::regeneration::{Regeneration, impossible};
use crate::state::{SketchEntry, State};

/// What happens to the tool bodies of a feature. The scope is explicit: which bodies are affected stands in it, and
/// nothing is united by itself.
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

holds_references!(ToolOperation:
    ToolOperation::NewBody => [],
    ToolOperation::Add(scope) | ToolOperation::Remove(scope) | ToolOperation::Intersect(scope) => [scope],
);

impl ToolOperation {
    /// The references of the scope, empty for a new body.
    pub fn scope(&self) -> &[Reference] {
        match self {
            ToolOperation::NewBody => &[],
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

    /// The bodies of the scope as [`ToolOperation::resolve_scope`] finds them, with their names, solids and sheets
    /// alike: for an operation whose tools may be sheets ([`ToolOperation::Add`] of sheets), which checks the kinds
    /// itself.
    ///
    /// # Errors
    /// [`ParameterError::EmptyScope`] for an operation with a scope without references; [`FeatureError::Reference`]
    /// for a reference that does not resolve or names no body.
    pub(crate) fn resolve_scope_bodies(
        &self,
        ctx: &mut Regeneration<'_>,
        first: usize,
    ) -> Result<Vec<(Name, BodyId)>, FeatureError> {
        if *self == ToolOperation::NewBody {
            return Ok(Vec::new());
        }
        resolve_scope_bodies(ctx, self.scope(), first)
    }

    /// Applies the result kind to the tools (see the variants). The one place where a feature hands over its tools:
    /// where its context only builds them, for the copies of a Geometry pattern, they are kept and nothing is applied
    /// ([`Regeneration::keep`]).
    ///
    /// - `NewBody`: every tool is a body of its own.
    /// - `Add`: one union with the first body of the scope as target and the other bodies and the tools as tools. A
    ///   tool that touches no body of the scope (or only in an edge or a point) stays a body of its own named `Body()`:
    ///   the feature fails, since the user wanted to add material. Which tool stayed is told by its marker face. Where
    ///   the scope and the tools are sheets, they are knit along the boundary edges they share instead
    ///   ([`OperationsWorld::knit`]), into the body of the first body of the scope; a tool that shares no boundary edge
    ///   with the others fails as one that touches no body.
    /// - `Remove`: per body of the scope a subtraction of all tools (copies for every body but the last, because a
    ///   boolean consumes its tools). It fails if no tool shares volume with any body.
    /// - `Intersect`: per body t of the scope, t ∩ (the union of the tools): t is intersected with every tool on its
    ///   own (with a copy of t for every tool but the last), because one intersection with all tools in turn would
    ///   leave t ∩ T₁ ∩ T₂, nothing for two separate profiles. It fails if nothing remains of a body.
    ///
    /// # Errors
    /// [`ParameterError::NoContact`], [`ParameterError::NothingRemoved`] and [`ParameterError::NoOverlap`] for an
    /// operation without effect; the errors of the booleans, and those of knitting for sheets.
    ///
    /// # Cost
    /// The booleans, or the knitting of the sheets; for `Remove` with k bodies k − 1 copies of every tool, for `Intersect` with m tools m − 1 copies
    /// of every body of the scope.
    pub(crate) fn apply(
        &self,
        ctx: &mut Regeneration<'_>,
        targets: &[BodyId],
        tools: &[Tool],
    ) -> Result<(), FeatureError> {
        let bodies: Vec<BodyId> = tools.iter().map(|t| t.body).collect();
        if ctx.keep(&bodies) {
            return Ok(());
        }
        match self {
            ToolOperation::NewBody => Ok(()),
            ToolOperation::Add(_) => add(ctx, targets, tools),
            ToolOperation::Remove(_) => {
                if subtract(ctx, targets, &bodies)?.contains(&true) {
                    Ok(())
                } else {
                    Err(FeatureError::Parameter(ParameterError::NothingRemoved))
                }
            }
            ToolOperation::Intersect(_) => intersect(ctx, targets, &bodies),
        }
    }
}

/// What a feature builds from its profile: the dimension of what it sweeps decides the kind of its bodies.
///
/// | Result | References of the profile | Swept | Bodies |
/// |---|---|---|---|
/// | `Solid` | regions | their areas, neighbouring ones joined | a solid per profile, the tools, and what `ToolOperation` makes of them |
/// | `Thin` | regions and curves (entities of a sketch) | the wall of their contours ([`pm_sketch::Sketch::walls`]), overlapping walls united | as for `Solid` |
/// | `Surface` | regions and curves (entities of a sketch) | the contours: the loops of the profiles of the regions, and the chains of the curves | a sheet per connected piece, each a new body |
///
/// The profile of a feature is one list of references in the order the user chose them, which a loft reads as the
/// order of its sections. A curve bounds no area: in the profile of a solid it fails as a reference of the wrong kind.
/// A wall is a profile like the area of a region: every step after the profiles is that of a solid. A surface has no
/// scope: joining sheets with other bodies or trimming them are tools of their own.
#[derive(Clone, Debug, PartialEq)]
pub enum ProfileResult {
    /// Solids from the areas of the regions, and what happens to them.
    Solid(ToolOperation),
    /// Solids from the wall of the contours of the regions and the curves, and what happens to them.
    Thin {
        /// What happens to the solids.
        operation: ToolOperation,
        /// The thickness of the wall on each side of the contours.
        wall: ThinWall,
    },
    /// Sheets from the contours of the regions and the curves.
    Surface,
}

holds_references!(ProfileResult:
    ProfileResult::Solid(operation) | ProfileResult::Thin { operation, .. } => [operation],
    ProfileResult::Surface => [],
);

impl ProfileResult {
    /// The references of the scope of a solid or a wall ([`ToolOperation::scope`]); empty for a surface.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{ProfileResult, ThinWall, ToolOperation};
    ///
    /// // The sheets of a surface are new bodies: there is no scope.
    /// assert!(ProfileResult::Surface.scope().is_empty());
    /// // A wall has the scope of its operation.
    /// let thin = ProfileResult::Thin { operation: ToolOperation::NewBody, wall: ThinWall::Front(2.0) };
    /// assert!(thin.scope().is_empty());
    /// ```
    pub fn scope(&self) -> &[Reference] {
        match self.operation() {
            Some(operation) => operation.scope(),
            None => &[],
        }
    }

    /// What happens to the solids of a solid or a wall; none for a surface, whose sheets are new bodies.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{ProfileResult, ThinWall, ToolOperation};
    ///
    /// let thin = ProfileResult::Thin { operation: ToolOperation::NewBody, wall: ThinWall::Back(1.0) };
    /// assert_eq!(thin.operation(), Some(&ToolOperation::NewBody));
    /// assert_eq!(ProfileResult::Surface.operation(), None);
    /// ```
    pub fn operation(&self) -> Option<&ToolOperation> {
        match self {
            ProfileResult::Solid(operation) | ProfileResult::Thin { operation, .. } => Some(operation),
            ProfileResult::Surface => None,
        }
    }

    /// The kinds of objects the references of the profile may name: regions for a solid, regions and entities of a
    /// sketch for a wall and a surface.
    pub(crate) fn profile_kinds(&self) -> &'static [EntityKind] {
        match self {
            ProfileResult::Solid(_) => &[EntityKind::Region],
            ProfileResult::Thin { .. } | ProfileResult::Surface => &[EntityKind::Region, EntityKind::SketchEntity],
        }
    }

    /// The kinds of objects the references of the profile of a loft or a sweep may name: as for a profile of one sketch
    /// ([`ProfileResult::profile_kinds`]), and edges of bodies for a surface, which form chains. A wall lies in the
    /// plane of a sketch: it takes no edges.
    pub(crate) fn section_kinds(&self) -> &'static [EntityKind] {
        match self {
            ProfileResult::Solid(_) => &[EntityKind::Region],
            ProfileResult::Thin { .. } => &[EntityKind::Region, EntityKind::SketchEntity],
            ProfileResult::Surface => &[EntityKind::Region, EntityKind::SketchEntity, EntityKind::Edge],
        }
    }

    /// The bodies of the scope of a solid or a wall ([`ToolOperation::resolve_scope`], the first reference of the scope
    /// at `first`); empty for a surface.
    ///
    /// # Errors
    /// Those of [`ToolOperation::resolve_scope`].
    pub(crate) fn resolve_scope(&self, ctx: &mut Regeneration<'_>, first: usize) -> Result<Vec<BodyId>, FeatureError> {
        match self.operation() {
            Some(operation) => operation.resolve_scope(ctx, first),
            None => Ok(Vec::new()),
        }
    }

    /// The profiles a solid or a wall sweeps, of the regions and curves `profile` of `sketch`: for a solid the areas
    /// of the regions, neighbouring ones joined ([`pm_sketch::Sketch::profiles`]); for a wall the wall of the contours
    /// of the regions and the curves ([`pm_sketch::Sketch::walls`]) at the distances of [`ThinWall::distances`].
    ///
    /// # Preconditions
    /// Not a surface, which sweeps contours; `profile` is of `sketch`.
    ///
    /// # Errors
    /// [`ParameterError::LengthNotPositive`] for a thickness of the wall not above 0 or not finite;
    /// [`FeatureError::Sketch`] with the errors of [`pm_sketch::Sketch::profiles`] or [`pm_sketch::Sketch::walls`].
    ///
    /// # Cost
    /// That of the profiles or the walls.
    pub(crate) fn profiles(&self, sketch: &Sketch, profile: &ProfileNames) -> Result<Vec<SketchProfile>, FeatureError> {
        match self {
            ProfileResult::Solid(_) => sketch.profiles(&profile.regions).map_err(FeatureError::Sketch),
            ProfileResult::Thin { wall, .. } => {
                wall.check().map_err(FeatureError::Parameter)?;
                let (front, back) = wall.distances();
                sketch
                    .walls(&profile.regions, &profile.entities, front, back)
                    .map_err(FeatureError::Sketch)
            }
            ProfileResult::Surface => panic!("a surface sweeps contours, not profiles"),
        }
    }

    /// The names of what a solid or a wall sweeps, for the errors that name them: the regions of a solid, the regions
    /// and the curves of a wall.
    ///
    /// # Preconditions
    /// Not a surface.
    pub(crate) fn swept_names(&self, profile: &ProfileNames) -> Vec<Name> {
        match self {
            ProfileResult::Solid(_) => profile.regions.clone(),
            ProfileResult::Thin { .. } => profile.all(),
            ProfileResult::Surface => panic!("a surface sweeps contours, not profiles"),
        }
    }
}

/// The thickness of a wall on each side of its contours ([`ProfileResult::Thin`]), lengths in mm. The front of a
/// contour lies right of it seen from the normal of its sketch, which is away from a region for the outline of a
/// region ([`pm_sketch::Sketch::walls`]).
///
/// | Variant | Front f | Back b | Range |
/// |---|---|---|---|
/// | `Front(t)` | t | 0 | t > 0 |
/// | `Back(t)` | 0 | t | t > 0 |
/// | `Symmetric(t)` | t / 2 | t / 2 | t > 0 |
/// | `TwoSides { front, back }` | front | back | both > 0 |
///
/// The variants keep what the user chose when a number changes: a symmetric wall stays symmetric.
///
/// Invariant: none; the ranges are checked when the feature regenerates ([`ThinWall::check`]), so that the parameters
/// of a page can be invalid while the user types.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ThinWall {
    /// The whole thickness in front of the contours.
    Front(f64),
    /// The whole thickness behind the contours.
    Back(f64),
    /// Half the thickness on each side.
    Symmetric(f64),
    /// A thickness of its own on each side.
    TwoSides {
        /// The thickness in front.
        front: f64,
        /// The thickness behind.
        back: f64,
    },
}

impl ThinWall {
    /// The distances (f, b) of the wall to the front and the back of its contours, as the table of [`ThinWall`] gives
    /// them: exactly 0 on the side without thickness of `Front` and `Back`, so that the wall is bounded by the contour
    /// itself there. Also for numbers out of their range, which [`ThinWall::check`] refuses.
    ///
    /// # Examples
    /// ```
    /// use pm_features::ThinWall;
    ///
    /// assert_eq!(ThinWall::Front(2.0).distances(), (2.0, 0.0));
    /// assert_eq!(ThinWall::Back(2.0).distances(), (0.0, 2.0));
    /// assert_eq!(ThinWall::Symmetric(2.0).distances(), (1.0, 1.0));
    /// assert_eq!(ThinWall::TwoSides { front: 1.0, back: 3.0 }.distances(), (1.0, 3.0));
    /// ```
    pub fn distances(&self) -> (f64, f64) {
        match *self {
            ThinWall::Front(t) => (t, 0.0),
            ThinWall::Back(t) => (0.0, t),
            ThinWall::Symmetric(t) => (t / 2.0, t / 2.0),
            ThinWall::TwoSides { front, back } => (front, back),
        }
    }

    /// Checks the numbers of the wall against their ranges: every thickness above 0 and finite.
    ///
    /// # Errors
    /// [`ParameterError::LengthNotPositive`] with the first thickness out of its range (of two sides the front first).
    ///
    /// # Examples
    /// ```
    /// use pm_features::{ParameterError, ThinWall};
    ///
    /// assert_eq!(ThinWall::Symmetric(2.0).check(), Ok(()));
    /// assert_eq!(
    ///     ThinWall::TwoSides { front: 1.0, back: 0.0 }.check(),
    ///     Err(ParameterError::LengthNotPositive { length: 0.0 })
    /// );
    /// ```
    pub fn check(&self) -> Result<(), ParameterError> {
        match *self {
            ThinWall::Front(t) | ThinWall::Back(t) | ThinWall::Symmetric(t) => ParameterError::check_length(t),
            ThinWall::TwoSides { front, back } => {
                ParameterError::check_length(front)?;
                ParameterError::check_length(back)
            }
        }
    }

    /// The thicknesses of the wall, each with the number of the feature it is: [`FeatureParameter::Thickness`], and
    /// for two sides [`FeatureParameter::SecondThickness`] for the back.
    pub(crate) fn numbers(&mut self) -> Vec<(FeatureParameter, NumberSlot<'_>)> {
        match self {
            ThinWall::Front(t) | ThinWall::Back(t) | ThinWall::Symmetric(t) => {
                vec![(FeatureParameter::Thickness, NumberSlot::length(t))]
            }
            ThinWall::TwoSides { front, back } => vec![
                (FeatureParameter::Thickness, NumberSlot::length(front)),
                (FeatureParameter::SecondThickness, NumberSlot::length(back)),
            ],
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
    let bodies = resolve_scope_bodies(ctx, scope, first)?;
    for (name, body) in &bodies {
        if ctx.input().world().body(*body).kind() != BodyKind::Solid {
            return Err(FeatureError::Parameter(ParameterError::NotSolid { body: name.clone() }));
        }
    }
    Ok(bodies.into_iter().map(|(_, b)| b).collect())
}

/// The bodies of a scope by the rules of [`resolve_scope`], with their names, of any kind.
///
/// # Errors
/// [`ParameterError::EmptyScope`] without references; [`FeatureError::Reference`] for a reference that does not resolve
/// or names no body.
fn resolve_scope_bodies(
    ctx: &mut Regeneration<'_>,
    scope: &[Reference],
    first: usize,
) -> Result<Vec<(Name, BodyId)>, FeatureError> {
    if scope.is_empty() {
        return Err(FeatureError::Parameter(ParameterError::EmptyScope));
    }
    ctx.resolve_bodies(first..first + scope.len())
}

/// What an end through all adds beyond the bodies it goes through, in mm: the minimum size of an edge at the largest
/// local tolerance ([`MIN_FEATURE_FACTOR`] · [`MAX_LOCAL_TOL`], 10⁻² mm). So the end lies apart from every face of the
/// bodies by more than the sum of any two tolerances, also where the box is exactly as far as the end (a part flat in
/// the direction of the tool), and the piece of a tool beyond the bodies has edges no check refuses. Its value is
/// measured for the extrusion, see [`crate::EndCondition::ThroughAll`]; a hole uses it at both ends of its tool.
pub const THROUGH_ALL_MARGIN: f64 = MIN_FEATURE_FACTOR * MAX_LOCAL_TOL;

/// The box of the bodies `bodies` of the state `state` in the coordinates `into` (a transform from the world into
/// them; the identity for the box in space): the union of their boxes, each taken in those coordinates, so that along
/// each of their axes it bounds the bodies as closely as the boxes of their faces do.
///
/// # Cost
/// A box per face of every body, plus O(faces of the world) per body to find them.
pub(crate) fn bodies_box(state: &State, bodies: &[BodyId], into: &Transform) -> Box3 {
    bodies.iter().fold(Box3::empty(), |reach, &body| {
        reach.union(&state.world().body(body).bounding_box(into))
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

impl Tool {
    /// The copy `body` of `world` as a tool (a copy of a body of a pattern or a mirror, or of a tool a seed feature
    /// built): told apart after a union by its first face, and named in an error by its own name, since its regions
    /// lie at the original.
    ///
    /// # Preconditions
    /// `body` is a solid of `world`, which has faces.
    pub(crate) fn of_copy(world: &World, body: BodyId) -> Tool {
        let copy = world.body(body);
        Tool {
            body,
            marker: copy.faces().next().expect("a solid has faces").name().clone(),
            regions: vec![copy.name().clone()],
        }
    }
}

/// The motion that sweeps the sheet of a profile into its tool.
#[derive(Clone, Copy)]
pub(crate) enum ToolMotion<'a> {
    /// Extruded by the vector.
    Extrude(Vec3),
    /// Extruded by `vector` along the normal of the profile with a draft: its boundary moves outward by `taper` per
    /// unit of travel, inward where it is negative ([`pm_operations::OperationsWorld::extrude_drafted`]). With
    /// `reversed` the caps are named from the far end: the tool of the second side of an extrusion runs from the start
    /// plane against the direction of the extrusion, and its caps keep the names of one prism from the second side to
    /// the first, the far cap `Start` and the cap at the start plane `End`.
    Drafted {
        /// The vector of the travel.
        vector: Vec3,
        /// How far the boundary moves outward per unit of travel.
        taper: f64,
        /// The caps are named from the far end.
        reversed: bool,
    },
    /// Revolved about the axis by the angle in (0, 2π].
    Revolve(&'a Line, f64),
    /// Swept along the path, whose segments are the entities of these names.
    Path(&'a SweepPath, &'a [Name]),
}

impl<'a> ToolMotion<'a> {
    /// The operation of the motion.
    fn kind(self) -> OperationKind {
        match self {
            ToolMotion::Extrude(_) | ToolMotion::Drafted { .. } => OperationKind::Extrude,
            ToolMotion::Revolve(..) => OperationKind::Revolve,
            ToolMotion::Path(..) => OperationKind::Sweep,
        }
    }

    /// The names of the entities of the path by segment, for a motion along a path.
    fn path_names(self) -> Option<&'a [Name]> {
        match self {
            ToolMotion::Path(_, names) => Some(names),
            ToolMotion::Extrude(_) | ToolMotion::Drafted { .. } | ToolMotion::Revolve(..) => None,
        }
    }

    /// The cell `cell` of the sweep as the feature names it: with the caps of a reversed drafted motion swapped.
    fn named_cell(self, cell: SweepCell) -> SweepCell {
        match (self, cell) {
            (ToolMotion::Drafted { reversed: true, .. }, SweepCell::Cap(face, end)) => {
                let other = match end {
                    SweepEnd::Start => SweepEnd::End,
                    SweepEnd::End => SweepEnd::Start,
                };
                SweepCell::Cap(face, other)
            }
            _ => cell,
        }
    }

    /// The last joint of the path of the motion, where it has ends: 1 for an extrusion and for a turn, each one
    /// segment (a full turn has no joints, and none of its cells is one), the number of segments for an open path;
    /// none for a closed path.
    fn last_joint(self) -> Option<u32> {
        match self {
            ToolMotion::Extrude(_) | ToolMotion::Drafted { .. } | ToolMotion::Revolve(..) => Some(1),
            ToolMotion::Path(path, _) if path.chain.is_closed() => None,
            ToolMotion::Path(path, _) => {
                Some(u32::try_from(path.chain.pieces().len()).expect("a path has fewer than 2³² segments"))
            }
        }
    }
}

/// What the names of the edges of a swept profile are, which the cells swept from them are named after and a failure
/// names them by.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum EdgeNames {
    /// The names of the pieces of entities of a sketch ([`SketchSegment::name`]): the merged name of every entity a
    /// stretch several of them share lies on, so that a cell is named after each of them.
    Entities,
    /// The names of edges, of the model or of the feature itself, each the one source of a cell as it is, also a merged
    /// one.
    Edges,
}

impl EdgeNames {
    /// The sources an edge named `name` gives a cell swept from it: its parts for the edge of a piece of entities (each
    /// entity it lies on), the name itself for an edge.
    ///
    /// # Cost
    /// O(1).
    pub(crate) fn sources(self, name: &Name) -> &[Name] {
        match self {
            EdgeNames::Entities => name.parts(),
            EdgeNames::Edges => std::slice::from_ref(name),
        }
    }
}

/// Whether the side faces of a swept body that lie side by side on one surface are merged when it is built.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum SideFaces {
    /// Merged at once into one face with both names ([`Regeneration::merge_swept`]): the tool of a profile.
    Merged,
    /// Left apart, each named after its own cell, for a caller that reads from the names which cell a piece of a face
    /// comes from before it merges the faces itself: the slab of a rib.
    Apart,
}

/// The tool of one profile: the loops of `profile` carried from the sketch into space by `place`, swept on `plane` by
/// `motion` ([`swept_body`]), the faces named by [`cell_name`], the side faces on one surface merged as `faces` says,
/// the regions those of the profile, whatever the operation of the feature; the sheet's face is named
/// `Start(regions)`. The marker of the tool comes from [`marker`].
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
    faces: SideFaces,
) -> Result<Tool, FeatureError> {
    let loops = profile_loops(&profile.loops, place);
    let creator = ctx.creator().clone();
    let cap = ctx.created(Token::Start, profile.sources.clone());
    let names = motion.path_names();
    let name = |world: &World, cell| {
        let cell = motion.named_cell(cell);
        cell_name(
            &creator,
            &profile.sources,
            names,
            None,
            EdgeNames::Entities,
            world,
            cell,
        )
    };
    let solid = swept_body(ctx, &loops, plane, motion, cap, name, faces, EdgeNames::Entities)?;
    let marker = marker(ctx, solid, &profile.sources);
    Ok(Tool {
        body: solid,
        marker,
        regions: profile.sources.clone(),
    })
}

/// A body swept from loops in space: the planar sheet of `loops` on `plane` (its face named `sheet_face`, the edges
/// named as the segments), swept by `motion` into a new body named `Body()` of the feature, the cells named by `name`,
/// the sides on one surface merged into one face with both names ([`Regeneration::merge_swept`]) or left apart as
/// `faces` says, the sheet removed. Edges and vertices `name` leaves implicit are named after their faces at the end
/// of the feature. A failed sweep leaves no body behind, so that the feature can sweep otherwise; it names the edges of
/// the sheet as `edges` says what their names are.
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
#[allow(
    clippy::too_many_arguments,
    reason = "the profile as loops on its plane, the motion, and how the sheet, the cells, the side faces and the \
              edges of a failure are named"
)]
pub(crate) fn swept_body(
    ctx: &mut Regeneration<'_>,
    loops: &[ProfileLoop],
    plane: Plane,
    motion: ToolMotion<'_>,
    sheet_face: Name,
    name: impl Fn(&World, SweepCell) -> Option<Name>,
    faces: SideFaces,
    edges: EdgeNames,
) -> Result<BodyId, FeatureError> {
    let sheet = sheet(ctx, loops, plane, sheet_face);
    let body = ctx.created(Token::Body, Vec::new());
    let (kind, names) = (motion.kind(), motion.path_names());
    let swept = ctx.operation(kind, |world| match motion {
        ToolMotion::Extrude(vector) => world.extrude(sheet, vector, body, name),
        ToolMotion::Drafted { vector, taper, .. } => world.extrude_drafted(sheet, vector, taper, body, name),
        ToolMotion::Revolve(axis, angle) => world.revolve(sheet, axis, angle, body, name),
        ToolMotion::Path(path, _) => world.sweep(sheet, path, body, name),
    });
    let solid = match swept {
        Ok(solid) => solid,
        Err(error) => {
            let failure = sweep_failure(ctx.state().world(), kind, error, names, edges);
            ctx.state_mut().world_mut().remove_body(sheet);
            return Err(failure);
        }
    };
    match faces {
        SideFaces::Merged => ctx.merge_swept(solid),
        SideFaces::Apart => {}
    }
    ctx.state_mut().world_mut().remove_body(sheet);
    Ok(solid)
}

/// The tool of `profile` of the sketch in `frame` between the distances a < b along `normal`: the loops carried into
/// space and moved by a · n, the planar sheet on the moved plane of the sketch, extruded by (b − a) · n
/// ([`swept_tool`], the side faces on one surface merged as `faces` says), its caps `Start(regions)` at a and
/// `End(regions)` at b.
///
/// # Preconditions
/// a < b; `normal` is a unit vector.
///
/// # Errors
/// Those of [`swept_tool`].
///
/// # Cost
/// As [`swept_tool`].
pub(crate) fn prism(
    ctx: &mut Regeneration<'_>,
    profile: &SketchProfile,
    frame: &Frame,
    normal: Vec3,
    (a, b): (f64, f64),
    faces: SideFaces,
) -> Result<Tool, FeatureError> {
    let (place, plane) = moved_along(frame, normal, a);
    swept_tool(
        ctx,
        profile,
        &place,
        plane,
        ToolMotion::Extrude(normal * (b - a)),
        faces,
    )
}

/// Where a profile of the sketch in `frame` lies after it is moved by `a` along `normal`: the transform that carries
/// it from the sketch into space there, and the plane of the sketch moved with it.
///
/// # Cost
/// O(1).
pub(crate) fn moved_along(frame: &Frame, normal: Vec3, a: f64) -> (Transform, Plane) {
    let shift = Transform::from_translation(normal * a);
    (frame.to_world().then(&shift), Plane::new(frame.transformed(&shift)))
}

/// The pieces of the tool `tool` outside all of `solids`: one subtraction of copies of them all, each moved by
/// `motion` if any. Where `name` is given, every face of the copies is named `name` ([`named_copy`]), so that the
/// pieces carry that name where they meet a solid; otherwise the faces of the copies keep the names of the faces of the
/// solids, and a piece carries the name of a face of a solid exactly where it touches that solid. `tool` is consumed;
/// `solids` stay as they are.
///
/// # Preconditions
/// `motion` is a rigid motion; `solids` are solids.
///
/// # Errors
/// The errors of the boolean.
///
/// # Cost
/// A copy of every solid and its image under `motion`, and one boolean.
pub(crate) fn outside_solids(
    ctx: &mut Regeneration<'_>,
    tool: BodyId,
    solids: &[BodyId],
    motion: Option<&Transform>,
    name: Option<&Name>,
) -> Result<Vec<BodyId>, FeatureError> {
    let copies: Vec<BodyId> = solids
        .iter()
        .map(|&b| match name {
            Some(name) => named_copy(ctx, b, motion, name),
            None => moved_copy(ctx, b, motion),
        })
        .collect();
    Ok(ctx.boolean(tool, &copies, BoolOp::Subtract)?.bodies)
}

/// A copy of `body` in the world of the state, moved by `motion` if any, its faces named as those of `body`.
///
/// # Preconditions
/// `motion` is a rigid motion.
///
/// # Cost
/// The copy and its image under `motion`.
fn moved_copy(ctx: &mut Regeneration<'_>, body: BodyId, motion: Option<&Transform>) -> BodyId {
    let world = ctx.state_mut().world_mut();
    let copy = world.copy_body(body);
    if let Some(motion) = motion {
        world
            .transform_body(copy, motion)
            .expect("a rigid motion has an image of every body");
    }
    copy
}

/// A copy of `body` in the world of the state, moved by `motion` if any, every face of it named `name`: a body that
/// ends a side, whose faces become the end of the side where a piece of the tool ends at them.
///
/// # Preconditions
/// `motion` is a rigid motion.
///
/// # Cost
/// The copy, its image under `motion`, and a write per face.
pub(crate) fn named_copy(ctx: &mut Regeneration<'_>, body: BodyId, motion: Option<&Transform>, name: &Name) -> BodyId {
    let copy = moved_copy(ctx, body, motion);
    let world = ctx.state_mut().world_mut();
    let faces: Vec<FaceId> = world.body(copy).faces().map(|f| f.id()).collect();
    for face in faces {
        world.face_mut(face).set_name(name.clone());
    }
    copy
}

/// The sheets of the curves `profile`, in the world, swept by `motion` into new bodies named `Body()` of the feature,
/// one per connected piece; the cells named by [`cell_name`] with the boundary of a sheet, after the edges of the
/// profile as `edges` says what their names are; the side faces on one surface merged into one face with both names
/// ([`Regeneration::merge_swept`]), the curves removed again. Edges and vertices [`cell_name`] leaves implicit are
/// named after their faces at the end of the feature, and the sheets, which all carry the same name, are told apart
/// there.
///
/// # Preconditions
/// `profile` has the plane the motion needs; `motion` has no draft, which a contour without an area does not know the
/// outside of.
///
/// # Errors
/// [`FeatureError::Operation`] with the error of the sweep ([`sweep_failure`]), its objects named by the edges of the
/// profile.
///
/// # Cost
/// The sweep, O(segments × segments of the path) objects, plus O(faces of the world) to tell the sheets apart.
pub(crate) fn swept_curve_sheets(
    ctx: &mut Regeneration<'_>,
    profile: CurveProfile,
    motion: ToolMotion<'_>,
    edges: EdgeNames,
) -> Result<Vec<BodyId>, FeatureError> {
    let creator = ctx.creator().clone();
    let body = ctx.created(Token::Body, Vec::new());
    let (kind, names, boundary) = (motion.kind(), motion.path_names(), motion.last_joint());
    let name = |world: &World, cell| cell_name(&creator, &[], names, boundary, edges, world, cell);
    let swept = ctx.operation(kind, |world| match motion {
        ToolMotion::Extrude(vector) => world.extrude_curves(&profile, vector, body, name),
        ToolMotion::Drafted { .. } => panic!("a profile of curves has no draft: a contour has no outside"),
        ToolMotion::Revolve(axis, angle) => world.revolve_curves(&profile, axis, angle, body, name),
        ToolMotion::Path(path, _) => world.sweep_curves(&profile, path, body, name),
    });
    // A failure names the edges of the profile, which live until it is translated.
    let swept = swept.map_err(|error| sweep_failure(ctx.state().world(), kind, error, names, edges));
    ctx.operation(OperationKind::CurveProfile, |world| world.remove_curve_profile(profile));
    let sheets = swept?;
    for &sheet in &sheets {
        ctx.merge_swept(sheet);
    }
    Ok(sheets)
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

/// What the profile of a feature holds of one sketch, as its references resolve: the regions and the curves; of a
/// spatial sketch the regions of one plane.
///
/// Invariant: at least one region or curve; `curves` and `entities` hold the same entities, in the order first hit, and
/// `curve_references` one index for each; a
/// profile of a solid has no curves; `first` is the index of the first reference that hits the sketch. Established by
/// [`resolve_profiles`].
#[derive(Clone, Debug)]
pub(crate) struct ProfileNames {
    /// The index of the sketch in the state.
    pub(crate) sketch: u32,
    /// The sketch the profile is formed in: that of the state, or for regions of a spatial sketch that sketch laid
    /// into their plane ([`SketchEntry::in_plane_of`]). Its frame, its regions and its entities are those of the
    /// profile, by the same names and IDs.
    pub(crate) entry: Arc<SketchEntry>,
    /// The index of the first reference that hits the sketch, among the references of the feature.
    pub(crate) first: usize,
    /// The names of the regions.
    pub(crate) regions: Vec<Name>,
    /// Per region the index of the reference that hits it, among the references of the feature.
    pub(crate) region_references: Vec<usize>,
    /// The names of the curves.
    pub(crate) curves: Vec<Name>,
    /// The curves as entities of the sketch.
    pub(crate) entities: Vec<EntityId>,
    /// Per curve the index of the first reference that hits it, among the references of the feature.
    pub(crate) curve_references: Vec<usize>,
}

impl ProfileNames {
    /// The names of the regions and the curves, e.g. for the box of the profile ([`profile_box`]).
    pub(crate) fn all(&self) -> Vec<Name> {
        self.regions.iter().chain(&self.curves).cloned().collect()
    }
}

/// The profile of a feature as its references resolve ([`resolve_profiles`]): what it holds of each sketch, and the
/// edges and the construction curves of the state it holds.
///
/// Invariant: every edge and every curve once. Established by [`resolve_profiles`].
#[derive(Clone, Debug)]
pub(crate) struct ChosenProfile {
    /// Each selected Face and the index of the reference that selected it, in selection order.
    pub(crate) faces: Vec<(FaceId, usize)>,
    /// Per sketch hit what the profile holds of it, in the order the sketches are first hit.
    pub(crate) sketches: Vec<ProfileNames>,
    /// The edges hit, in the order first hit, each with the index of the first reference that hits it.
    pub(crate) edges: Vec<(EdgeId, usize)>,
    /// The construction curves hit, by their index in the state, in the order first hit.
    pub(crate) curves: Vec<u32>,
}

/// Which objects a profile takes from a Surface Sketch, where the geometry lies on the Faces.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum OnFaces {
    /// A frame must carry the profile into space.
    Refused,
    /// Its regions are taken where they lie, on the Faces: the Extrude of a Surface Sketch as a solid.
    Regions,
    /// The whole images of entities on the Faces for a sheet Extrude.
    Curves,
}

/// The profile of a feature: the references at `indices`, each resolved with [`Need::Many`] to objects of the kinds
/// `kinds` (regions, Sketch entities, Faces, Edges, construction curves; [`ProfileResult::profile_kinds`] for a profile
/// that is swept), the objects of sketches grouped by sketch in the order the sketches are first hit, which is the
/// order of the choice, the edges and the curves apart. One group for a profile that is swept; for a loft one section per
/// group of regions, per chain of the curves of a group and per chain of edges. Regions of a spatial sketch are a group
/// per plane, the entities of that sketch in its first group. Every group of regions of a spatial sketch is given the
/// sketch in their plane ([`SketchEntry::in_plane_of`]): the one place that does so for the features that take a
/// profile.
///
/// # Preconditions
/// `kinds` holds regions, entities of a sketch, edges or construction curves only.
///
/// # Errors
/// [`FeatureError::Reference`] for a reference that does not resolve, with [`crate::ReferenceError::WrongKind`] for an
/// object of a kind not in `kinds`, e.g. a curve in the profile of a solid, and for an object of a Surface Sketch,
/// which lies on its Faces and has no frame to carry a profile into space ([`State::on_faces`]), except a region where
/// `on_faces` takes regions or a curve where it takes curves. Every other sketch has a frame. [`FeatureError::Sketch`]
/// with [`SketchError::NotInOnePlane`] for entities of a spatial sketch beside the plane of the regions with them.
///
/// # Cost
/// The resolutions, plus O(hits × (sketches + edges)) to group them.
pub(crate) fn resolve_profiles(
    ctx: &mut Regeneration<'_>,
    indices: std::ops::Range<usize>,
    kinds: &[EntityKind],
    on_faces: OnFaces,
) -> Result<ChosenProfile, FeatureError> {
    let mut groups: Vec<ProfileNames> = Vec::new();
    let mut faces = Vec::new();
    let mut edges: Vec<(EdgeId, usize)> = Vec::new();
    let mut curves: Vec<u32> = Vec::new();
    for index in indices {
        for hit in ctx.resolve_among(index, kinds, Need::Many)?.hits {
            let sketch = match hit {
                Located::Region(sketch, _) | Located::SketchEntity(sketch, _) => sketch,
                Located::Face(face) => {
                    if !faces.iter().any(|&(f, _)| f == face) {
                        faces.push((face, index));
                    }
                    continue;
                }
                Located::Edge(edge) => {
                    if !edges.iter().any(|&(e, _)| e == edge) {
                        edges.push((edge, index));
                    }
                    continue;
                }
                Located::Curve(curve) => {
                    if !curves.contains(&curve) {
                        curves.push(curve);
                    }
                    continue;
                }
                _ => panic!("a profile resolves to regions, entities of a sketch, Faces, Edges or curves"),
            };
            let taken = match on_faces {
                OnFaces::Refused => false,
                OnFaces::Regions => matches!(hit, Located::Region(..)),
                OnFaces::Curves => matches!(hit, Located::SketchEntity(..)),
            };
            if ctx.input().on_faces(hit) && !taken {
                return Err(FeatureError::Reference(index, ReferenceError::WrongKind));
            }
            let entry = ctx.input().shared_sketch(sketch);
            let name = ctx.input().name_of(hit);
            let joins = |group: &ProfileNames| {
                group.sketch == sketch
                    && match (hit, group.regions.first()) {
                        (Located::Region(_, r), Some(first)) if entry.sketch.space() == SketchSpace::Spatial => {
                            let first = entry.regions.iter().find(|region| region.name == *first);
                            first.is_some_and(|first| first.shares_plane(&entry.regions[r as usize]))
                        }
                        _ => true,
                    }
            };
            let at = match groups.iter().position(joins) {
                Some(at) => at,
                None => {
                    groups.push(ProfileNames {
                        sketch,
                        entry: Arc::clone(&entry),
                        first: index,
                        regions: Vec::new(),
                        region_references: Vec::new(),
                        curves: Vec::new(),
                        entities: Vec::new(),
                        curve_references: Vec::new(),
                    });
                    groups.len() - 1
                }
            };
            let group = &mut groups[at];
            match hit {
                Located::Region(..) => {
                    group.regions.push(name);
                    group.region_references.push(index);
                }
                Located::SketchEntity(_, entity) if !group.entities.contains(&entity) => {
                    group.entities.push(entity);
                    group.curves.push(name);
                    group.curve_references.push(index);
                }
                _ => {}
            }
        }
    }
    for group in &mut groups {
        let laid = group.entry.in_plane_of(&group.regions, &group.entities);
        if let Some(laid) = laid.map_err(FeatureError::Sketch)? {
            group.entry = Arc::new(laid);
        }
    }
    Ok(ChosenProfile {
        faces,
        sketches: groups,
        edges,
        curves,
    })
}

/// That the objects `groups` of a profile that takes one sketch, or one plane of a spatial one, are of several.
fn several_places(ctx: &Regeneration<'_>, groups: &[ProfileNames]) -> FeatureError {
    let first = groups.first().expect("a profile has at least one region or curve");
    if groups.iter().all(|group| group.sketch == first.sketch) {
        // The regions of one spatial sketch in several planes: those outside the plane of the first.
        let mut outside: Vec<Name> = groups[1..].iter().flat_map(|group| group.regions.clone()).collect();
        outside.sort();
        return FeatureError::Sketch(SketchError::NotInOnePlane(outside));
    }
    let mut sketches: Vec<u32> = Vec::new();
    for group in groups {
        if !sketches.contains(&group.sketch) {
            sketches.push(group.sketch);
        }
    }
    FeatureError::Parameter(ParameterError::ProfileFromDifferentSketches(sketch_names(
        ctx, sketches,
    )))
}

/// The profile of a surface as its references resolve ([`resolve_surface_profile`]).
#[derive(Clone, Debug)]
pub(crate) enum SurfaceProfile {
    /// Regions and curves of one sketch.
    Sketch(ProfileNames),
    /// Curves of the model, each chain a contour of its own: the chains the chosen Edges join into at their Vertices,
    /// and the construction curves.
    Model {
        /// The chains of the Edges.
        chains: Vec<EdgeChain>,
        /// The construction curves, by their index in the state.
        curves: Vec<u32>,
    },
}

/// The profile of a surface that a feature sweeps or extrudes: the references `profile`, the first of the feature,
/// resolved to objects of the kinds `kinds` ([`resolve_profiles`], no region of a Surface Sketch): regions and curves
/// of one sketch, or curves of the model, the Edges joined into chains only where they share a Vertex
/// ([`World::edge_chains`](pm_topology::World::edge_chains)) and each construction curve a chain of its own. Curves
/// of a sketch are not mixed with curves of the model. The one resolution of a surface profile for the Sweep and the
/// Extrude, each with its kinds.
///
/// # Errors
/// Those of [`resolve_profiles`]; [`ParameterError::ProfileFromDifferentSketches`] for regions and curves of more than
/// one sketch, [`SketchError::NotInOnePlane`] for those of several planes of a spatial one; [`ParameterError::ProfileOfSketchAndEdges`] for curves of a sketch with Edges or construction curves;
/// [`ParameterError::ProfileBranches`] where more than two chosen Edges meet at a Vertex, by the names of the
/// references that hit them.
///
/// # Cost
/// The resolutions and the chains of the Edges.
pub(crate) fn resolve_surface_profile(
    ctx: &mut Regeneration<'_>,
    profile: &[Reference],
    kinds: &[EntityKind],
    on_faces: OnFaces,
) -> Result<SurfaceProfile, FeatureError> {
    let mut chosen = resolve_profiles(ctx, 0..profile.len(), kinds, on_faces)?;
    if chosen.edges.is_empty() && chosen.curves.is_empty() {
        if chosen.sketches.len() == 1 {
            return Ok(SurfaceProfile::Sketch(chosen.sketches.remove(0)));
        }
        return Err(several_places(ctx, &chosen.sketches));
    }
    if !chosen.sketches.is_empty() {
        return Err(FeatureError::Parameter(ParameterError::ProfileOfSketchAndEdges));
    }
    let ids: Vec<EdgeId> = chosen.edges.iter().map(|&(e, _)| e).collect();
    let chains = if ids.is_empty() {
        Vec::new()
    } else {
        ctx.state().world().edge_chains(&ids).map_err(|branch| {
            let names = branch.items.iter().map(|&i| profile[chosen.edges[i].1].name().clone());
            FeatureError::Parameter(ParameterError::ProfileBranches(names.collect()))
        })?
    };
    Ok(SurfaceProfile::Model {
        chains,
        curves: chosen.curves,
    })
}

/// What the curves of a profile of a surface are built from.
#[derive(Clone, Debug)]
pub(crate) enum CurveSource {
    /// Contours of a sketch, in its coordinates, which `to_world` carries into space.
    Sketch {
        /// The contours.
        contours: Vec<SketchContour>,
        /// The motion from the sketch into space.
        to_world: Transform,
    },
    /// A Surface Sketch, with the normal at its origin and whole chains in space.
    OnFaces { contours: Vec<ImageContour>, normal: Vec3 },
    /// Curves of the model, in space: chains of Edges and construction curves ([`curve_contour`]).
    Model {
        /// The chains of the Edges.
        chains: Vec<EdgeChain>,
        /// The construction curves, by their index in the state.
        curves: Vec<u32>,
    },
}

/// One complete contour on the Faces. [`ImageContour::new`] gives each piece of the image the name
/// of its source entity and preserves the endpoints of the chain.
#[derive(Clone, Debug)]
pub(crate) struct ImageContour {
    pieces: Vec<ChainPiece>,
    names: Vec<Name>,
    ends: Option<[Name; 2]>,
}

impl ImageContour {
    /// Lifts a contour of entities of the Surface Sketch `entry` in traversal order.
    ///
    /// # Errors
    /// Those of [`crate::SketchPlace::whole_image`] if any segment cannot be lifted in full.
    fn new(entry: &SketchEntry, contour: SketchContour) -> Result<Self, FeatureError> {
        let mut pieces = Vec::new();
        let mut names = Vec::new();
        for s in contour.segments {
            let image = entry
                .place()
                .directed_image(&entry.sketch, &s.entity, &s.curve, s.t0, s.t1, s.reversed)?;
            for piece in image {
                pieces.push(piece);
                names.push(s.name());
            }
        }
        Ok(Self {
            pieces,
            names,
            ends: contour.ends,
        })
    }

    /// The placed profile with one segment per piece, preserving the names of the open ends.
    fn placed(&self, place: &Transform) -> ProfileContour {
        chain_contour(&self.pieces, &self.names, self.ends.clone(), place)
    }
}

/// A contour of a profile of curves in space, as its plane and its side are read from it: its pieces in the direction
/// of travel, each with its tolerance, and whether it is closed.
///
/// Invariant: at least one piece; the pieces follow each other. Established by [`CurveSource::space_contours`].
#[derive(Clone, Debug)]
pub(crate) struct SpaceContour {
    /// The pieces with their tolerances, each at least the linear resolution.
    pub(crate) pieces: Vec<(ChainPiece, f64)>,
    /// The contour returns to its start.
    pub(crate) closed: bool,
}

impl CurveSource {
    /// The contours of a sketch in their frame, or the whole images of a Surface Sketch in space.
    ///
    /// # Errors
    /// Those of [`ImageContour::new`] for a Surface Sketch.
    pub(crate) fn of_sketch(entry: &SketchEntry, contours: Vec<SketchContour>) -> Result<Self, FeatureError> {
        Ok(match entry.faces() {
            Some(faces) => Self::OnFaces {
                contours: contours
                    .into_iter()
                    .map(|c| ImageContour::new(entry, c))
                    .collect::<Result<_, _>>()?,
                normal: faces.frame().z(),
            },
            None => Self::Sketch {
                contours,
                to_world: entry.sketch.frame().to_world(),
            },
        })
    }

    /// The contours in space: a contour of a sketch carried by its motion, a piece of it with the linear resolution;
    /// a chain of Edges with the tolerance of every Edge; a construction curve with the tolerance of every piece
    /// ([`crate::CurveEntry::piece_tolerance`]); every tolerance at least the linear resolution.
    ///
    /// # Cost
    /// A clone of every curve, a transformed one for a sketch.
    pub(crate) fn space_contours(&self, state: &State) -> Vec<SpaceContour> {
        let of_segments = |contour: &ProfileContour, tol: &dyn Fn(usize) -> f64| SpaceContour {
            pieces: contour
                .segments
                .iter()
                .enumerate()
                .map(|(k, s)| {
                    let reversed = s.direction == Direction::Against;
                    (ChainPiece::new(s.curve.clone(), s.t0, s.t1, reversed), tol(k))
                })
                .collect(),
            closed: contour.ends.is_none(),
        };
        match self {
            CurveSource::Sketch { contours, to_world } => profile_contours(contours, to_world)
                .iter()
                .map(|c| of_segments(c, &|_| LINEAR_RESOLUTION))
                .collect(),
            CurveSource::OnFaces { contours, .. } => contours
                .iter()
                .map(|c| SpaceContour {
                    pieces: c.pieces.iter().map(|p| (p.clone(), LINEAR_RESOLUTION)).collect(),
                    closed: c.ends.is_none(),
                })
                .collect(),
            CurveSource::Model { chains, curves } => {
                let world = state.world();
                let of_edges = chains.iter().map(|chain| SpaceContour {
                    pieces: chain
                        .chain
                        .pieces()
                        .iter()
                        .zip(&chain.edges)
                        .map(|(piece, &e)| {
                            (
                                piece.clone(),
                                larger_tolerance(world.edge(e).tolerance(), LINEAR_RESOLUTION),
                            )
                        })
                        .collect(),
                    closed: chain.chain.is_closed(),
                });
                let of_curves = curves.iter().map(|&c| {
                    let entry = state.curve_at(c);
                    of_segments(&curve_contour(entry, &Transform::IDENTITY), &|k| {
                        larger_tolerance(entry.piece_tolerance(k), LINEAR_RESOLUTION)
                    })
                });
                of_edges.chain(of_curves).collect()
            }
        }
    }

    /// The names of what the profile holds of the model, which errors give: the names of the Edges and of the
    /// construction curves; empty for a sketch.
    ///
    /// # Cost
    /// A name per Edge and per curve.
    pub(crate) fn model_names(&self, state: &State) -> Vec<Name> {
        match self {
            CurveSource::Sketch { .. } | CurveSource::OnFaces { .. } => Vec::new(),
            CurveSource::Model { chains, curves } => {
                let world = state.world();
                let edges = chains
                    .iter()
                    .flat_map(|c| &c.edges)
                    .filter_map(|&e| world.edge(e).name().cloned());
                edges
                    .chain(curves.iter().map(|&c| state.curve_at(c).name().clone()))
                    .collect()
            }
        }
    }

    /// The sheets of the curves moved by `place`, a motion in space, after a sketch is carried into space: the curves
    /// put into the world on `plane` ([`OperationsWorld::curve_profile`], [`OperationsWorld::edge_profile`], each
    /// construction curve a contour of its own), which they lie in, or read over it with `read_over`
    /// ([`CurveProfile::read_over`]), swept by `motion` into a sheet per connected piece, each a new body
    /// ([`swept_curve_sheets`]): the cells named after the entities of a sketch, or after the Edges and the pieces of
    /// the construction curves. The one way the Extrude, the Revolve and the Sweep build the sheets of a surface.
    ///
    /// # Preconditions
    /// `plane` is the plane of the curves moved by `place`, which they lie in unless they are read over it (curves of
    /// a spatial sketch only fit it); `motion` has no draft, and is a translation along the normal of `plane` where
    /// the curves are read over it.
    ///
    /// # Errors
    /// [`FeatureError::Operation`] with [`OperationKind::CurveProfile`] and the gap of a spatial image or curve whose
    /// pieces meet farther apart than the linear resolution; those of [`swept_curve_sheets`].
    ///
    /// # Cost
    /// Per piece a vertex and an edge of the profile, and the sweep: O(pieces × segments of the path) objects, plus
    /// O(faces of the world) to tell the sheets apart.
    pub(crate) fn sheets(
        &self,
        ctx: &mut Regeneration<'_>,
        place: &Transform,
        plane: Plane,
        read_over: bool,
        motion: ToolMotion<'_>,
    ) -> Result<Vec<BodyId>, FeatureError> {
        let (contours, chains, edge_names): (Vec<ProfileContour>, &[EdgeChain], _) = match self {
            CurveSource::Sketch { contours, to_world } => (
                profile_contours(contours, &to_world.then(place)),
                &[],
                EdgeNames::Entities,
            ),
            CurveSource::OnFaces { contours, .. } => (
                contours.iter().map(|c| c.placed(place)).collect(),
                &[],
                EdgeNames::Entities,
            ),
            CurveSource::Model { chains, curves } => (
                curves
                    .iter()
                    .map(|&c| curve_contour(ctx.input().curve_at(c), place))
                    .collect(),
                chains,
                EdgeNames::Edges,
            ),
        };
        let profile = ctx
            .operation(OperationKind::CurveProfile, |world| {
                let curves = if contours.is_empty() {
                    None
                } else {
                    Some(world.curve_profile(plane, &contours)?)
                };
                let edges = (!chains.is_empty()).then(|| world.edge_profile(chains, place));
                Ok(match (edges, curves) {
                    (Some(edges), Some(curves)) => edges.joined(curves),
                    (Some(one), None) | (None, Some(one)) => one,
                    (None, None) => unreachable!("a profile of curves holds an Edge or a curve"),
                })
            })
            .map_err(|error| {
                let objects = match self {
                    CurveSource::Sketch { .. } => impossible(OperationError::Profile(error)),
                    CurveSource::OnFaces { contours, .. } => {
                        contours.iter().flat_map(|c| c.names.iter().cloned()).collect()
                    }
                    CurveSource::Model { curves, .. } => {
                        curves.iter().map(|&c| ctx.input().curve_at(c).name().clone()).collect()
                    }
                };
                FeatureError::Operation(OperationFailure {
                    operation: OperationKind::CurveProfile,
                    error: OperationError::Profile(error),
                    objects,
                    position: None,
                })
            })?;
        let placed = if read_over {
            profile.read_over(plane)
        } else {
            profile.on_plane(plane)
        };
        swept_curve_sheets(ctx, placed, motion, edge_names)
    }
}

/// The construction curve `entry` as a contour of a profile, moved by `place`: a segment per piece, named after the
/// piece, in the direction of the curve; a corner at the start of every piece, and at the end of an open curve, whose
/// ends carry the names of its first and last points (`Start(curve)` and `End(curve)`); a closed curve of one piece
/// over a whole period of its curve has no corner, as a ring edge.
///
/// # Cost
/// A transformed clone of every curve.
pub(crate) fn curve_contour(entry: &CurveEntry, place: &Transform) -> ProfileContour {
    let points = entry.point_names();
    let ends = (!entry.chain().is_closed()).then(|| [points[0].clone(), points[points.len() - 1].clone()]);
    chain_contour(entry.chain().pieces(), entry.piece_names(), ends, place)
}

/// A chain in space as a contour. Each piece has a name, and only open chains have named ends.
fn chain_contour(pieces: &[ChainPiece], names: &[Name], ends: Option<[Name; 2]>, place: &Transform) -> ProfileContour {
    let closed = ends.is_none();
    let segments = pieces
        .iter()
        .zip(names)
        .map(|(piece, name)| ProfileSegment {
            curve: piece.curve.transformed(place),
            t0: piece.t0,
            t1: piece.t1,
            direction: if piece.reversed {
                Direction::Against
            } else {
                Direction::Along
            },
            name: name.clone(),
        })
        .collect();
    let ring = match (closed, pieces) {
        (true, [piece]) => piece
            .curve
            .period()
            .is_some_and(|p| same_parameter(piece.t1 - piece.t0, p)),
        _ => false,
    };
    let mut corners: Vec<Vec3> = if ring {
        Vec::new()
    } else {
        pieces.iter().map(|p| place.apply_point(p.start())).collect()
    };
    if !closed {
        corners.push(place.apply_point(pieces[pieces.len() - 1].end()));
    }
    ProfileContour {
        segments,
        corners,
        ends,
    }
}

/// The profile of a feature that sweeps it or grows from it: the references at `indices` resolved to objects of the
/// kinds `kinds` ([`resolve_profiles`], taking the regions of a Surface Sketch as `on_faces` says;
/// [`ProfileResult::profile_kinds`] for a profile that is swept), all of one sketch.
///
/// # Preconditions
/// At least one reference at `indices`; `kinds` holds regions or entities of a sketch only.
///
/// # Errors
/// Those of [`resolve_profiles`]; [`ParameterError::ProfileFromDifferentSketches`] if the regions and curves lie in
/// more than one sketch, [`SketchError::NotInOnePlane`] if they lie in several planes of a spatial one;
/// [`ParameterError::ProfileInSpace`] if they are curves of a spatial sketch without a region: what extrudes or
/// revolves a profile takes its plane from the sketch, or from the regions of a spatial one. The sketch of the profile
/// ([`ProfileNames::entry`]) lies in a plane, or on Faces.
///
/// # Cost
/// The resolutions.
pub(crate) fn resolve_profile(
    ctx: &mut Regeneration<'_>,
    indices: std::ops::Range<usize>,
    kinds: &[EntityKind],
    on_faces: OnFaces,
) -> Result<ProfileNames, FeatureError> {
    let chosen = resolve_profiles(ctx, indices, kinds, on_faces)?;
    assert!(
        chosen.edges.is_empty(),
        "the profile of one sketch holds regions and curves of sketches only"
    );
    let mut groups = chosen.sketches;
    if groups.len() == 1 {
        return match groups[0].entry.sketch.space() {
            SketchSpace::Planar => Ok(groups.remove(0)),
            SketchSpace::Spatial => Err(FeatureError::Parameter(ParameterError::ProfileInSpace(
                groups[0].entry.name.clone(),
            ))),
        };
    }
    assert!(!groups.is_empty(), "a profile has at least one region or curve");
    Err(several_places(ctx, &groups))
}

/// The middle of the profile of the regions and curves `profile` (named in `state`) of the sketch in `frame`, in space:
/// the centre of their box in the plane of the sketch ([`profile_box`]). Where the length or the angle of a feature that
/// sweeps the profile is measured from ([`crate::ParameterLocation`]). It need not lie inside a region (e.g. a ring) or
/// on a curve, only within the profile's extent.
///
/// # Preconditions
/// At least one name; every name is that of a region or an entity of the sketch in `frame`.
///
/// # Cost
/// A lookup per name, a box per segment of the outer loop of a region and one per entity.
pub(crate) fn profile_center(state: &State, frame: &Frame, profile: &[Name]) -> Vec3 {
    let bounds = profile_box(state, profile, &frame.to_world().inverse());
    assert!(!bounds.is_empty(), "a profile has at least one region or curve");
    let center = bounds.center();
    frame.to_world().apply_point(Vec3::new(center.x, center.y, 0.0))
}

/// The box of the regions and curves `profile` (named in `state`) in the coordinates `into` (a transform from the world
/// into them): the union of the boxes of the outer loops of the regions and of the entities, carried from their sketch
/// into the world first. The box of every segment is taken in those coordinates, so along each of their axes it bounds
/// the profile as closely as the boxes of the curves do (exactly for lines and arcs); e.g. the extent of a profile
/// along a direction in its plane is that along the x axis of a frame with that x axis.
///
/// # Preconditions
/// Every name is that of a region or an entity of a sketch in `state`.
///
/// # Cost
/// A lookup per name, a box per segment of the outer loop of a region and one per entity.
pub(crate) fn profile_box(state: &State, profile: &[Name], into: &Transform) -> Box3 {
    profile.iter().fold(Box3::empty(), |b, name| {
        let object = state.locate(name).expect("a resolved region or entity is in the state");
        b.union(&state.box_of(object, into).expect("a region and an entity have a box"))
    })
}

/// Where curves without a sketch plane lie for a motion along `course`: their plane by [`Plane::of_curves`], faced
/// along the course, or none ([`course_plane`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum CoursePlane {
    /// The curves lie in this plane, its normal on the side of the course (either for a course in the plane).
    In(Plane),
    /// The curves lie in no plane: the part at this index leaves the plane through them.
    Off(usize),
}

/// The plane of the curves `parts`, which no sketch gives a plane, for a motion along `course` (the tangent of the path
/// of a sweep, the direction an extrusion goes): the plane they lie in ([`Plane::of_curves`]), its normal turned to
/// the side of `course`; for curves on one line the plane through it that `course` leaves most steeply
/// ([`CurveFit::across_line`]), for curves at one point the plane across `course`, either taken where it holds every
/// part. The side is decided by the rule for directions over `size`, the extent of the curves: within it the course
/// lies in the plane, which sweeps the curves within it, and either normal serves.
///
/// # Errors
/// [`ParameterError::ProfileAlongPath`] for curves on a line along `course`; [`ParameterError::ProfileInNoPlane`] for
/// a part at its tolerance from the plane through the curves, whose lying in it is not decided.
///
/// # Preconditions
/// At least one part; `course` is a unit vector.
///
/// # Cost
/// That of [`Plane::of_curves`], twice for curves on one line.
pub(crate) fn course_plane(
    parts: &[CurvePart<'_>],
    course: Vec3,
    size: f64,
    tol: f64,
) -> Result<CoursePlane, FeatureError> {
    let plane = match Plane::of_curves(parts, &[]) {
        CurvesPlane::Known(_) => unreachable!("no plane is known"),
        CurvesPlane::In(plane) => plane,
        CurvesPlane::Off(index) => return Ok(CoursePlane::Off(index)),
        CurvesPlane::AtTolerance(_) => return Err(FeatureError::Parameter(ParameterError::ProfileInNoPlane)),
        CurvesPlane::Straight { point, line } => {
            let normal = match line {
                Some(line) => CurveFit::across_line(line.direction(), course, size, tol)
                    .ok_or(FeatureError::Parameter(ParameterError::ProfileAlongPath))?,
                None => course,
            };
            let across = Plane::new(
                Frame::new(point, normal, normal.any_perpendicular()).expect("a perpendicular is not parallel"),
            );
            return match Plane::of_curves(parts, &[across]) {
                CurvesPlane::Known(_) => Ok(CoursePlane::In(across)),
                CurvesPlane::Off(index) => Ok(CoursePlane::Off(index)),
                CurvesPlane::In(_) | CurvesPlane::Straight { .. } | CurvesPlane::AtTolerance(_) => {
                    Err(FeatureError::Parameter(ParameterError::ProfileInNoPlane))
                }
            };
        }
    };
    let normal = plane.frame().z();
    let faced = match normal.side_within(course, size, tol) {
        Comparison::Greater => normal,
        Comparison::Less => -normal,
        // A course in the plane leaves it to no side: the curves move within it, and their sheet takes its front from
        // the motion, whichever normal the plane has.
        Comparison::Within => normal,
    };
    let frame = plane.frame();
    Ok(CoursePlane::In(Plane::new(
        Frame::new(frame.origin(), faced, frame.x()).expect("the x axis of a plane is not along its normal"),
    )))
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

/// The segment `s` of a sketch carried into space by `place`, with the name of its entity, or of every entity it lies
/// on merged ([`SketchSegment::name`]).
fn profile_segment(s: &SketchSegment, place: &Transform) -> ProfileSegment {
    ProfileSegment {
        curve: s.curve.transformed(place),
        t0: s.t0,
        t1: s.t1,
        direction: if s.reversed {
            Direction::Against
        } else {
            Direction::Along
        },
        name: s.name(),
    }
}

/// The loops of a profile carried from the sketch into space by `place`, segment by segment with the name of the
/// entities at each ([`SketchSegment::name`]).
pub(crate) fn profile_loops(loops: &[SketchLoop], place: &Transform) -> Vec<ProfileLoop> {
    loops
        .iter()
        .map(|l| ProfileLoop {
            segments: l.segments.iter().map(|s| profile_segment(s, place)).collect(),
            corners: l.corners.iter().map(|&c| place.apply_point(c)).collect(),
        })
        .collect()
}

/// The contours of a sketch carried into space by `place`, segment by segment with the name of the entities at each
/// ([`SketchSegment::name`]), an open one with the names of the points at its ends.
pub(crate) fn profile_contours(contours: &[SketchContour], place: &Transform) -> Vec<ProfileContour> {
    contours
        .iter()
        .map(|c| ProfileContour {
            segments: c.segments.iter().map(|s| profile_segment(s, place)).collect(),
            corners: c.corners.iter().map(|&p| place.apply_point(p)).collect(),
            ends: c.ends.clone(),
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
    let cap = ctx.created(Token::Start, profile.sources.clone());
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

/// The name of a cell of the sweep of a profile with the regions `regions`:
///
/// | Cell | Name |
/// |---|---|
/// | side face | `Side(entity)` after the entity of its edge (the edges of a profile carry the names of their entities) and, along a path of entities (`path`, by segment), the entity of its segment; for an edge on a stretch several entities share one such name per entity, merged ([`Creator::created_for_each`]) |
/// | cap | `Start(regions)`, `End(regions)` |
/// | copy of an edge at an end of the path of a profile of curves | `StartEdge(entity)` at the first joint, `EndEdge(entity)` at the last one (`boundary`), merged per entity as the side face: the boundary of the sheet, where a solid has its caps |
/// | side edge of a vertex that carries a name, the end of an open contour | `SideEdge(point)`, with the entity of the segment along a path: the boundary of the sheet beside the contour |
/// | every other edge and every vertex | implicit |
///
/// `boundary` is the last joint of an open path for a profile of curves ([`ToolMotion::last_joint`]), none for a
/// profile with a face, whose copies lie between a side face and a cap. `edges` says what the names of the edges of
/// the profile are.
fn cell_name(
    creator: &Creator,
    regions: &[Name],
    path: Option<&[Name]>,
    boundary: Option<u32>,
    edges: EdgeNames,
    world: &World,
    cell: SweepCell,
) -> Option<Name> {
    let created = |role, sources| Some(creator.created(role, sources));
    let entity = |edge| {
        let name = world.edge(edge).name();
        name.expect("the edges of a profile carry the names of their entities")
    };
    let of_segment = |segment: u32| path.map(|path| std::slice::from_ref(&path[segment as usize]));
    let after_edge = |role, edge, segment: Option<u32>| {
        let places: Vec<&[Name]> = std::iter::once(edges.sources(entity(edge)))
            .chain(segment.and_then(of_segment))
            .collect();
        Some(creator.created_for_each(role, Name::one_of_each(&places)))
    };
    match cell {
        SweepCell::Side(edge, segment) => after_edge(Token::Side, edge, Some(segment)),
        SweepCell::Cap(_, SweepEnd::Start) => created(Token::Start, regions.to_vec()),
        SweepCell::Cap(_, SweepEnd::End) => created(Token::End, regions.to_vec()),
        SweepCell::EdgeCopy(edge, joint) => match boundary {
            Some(_) if joint == 0 => after_edge(Token::StartEdge, edge, None),
            Some(last) if joint == last => after_edge(Token::EndEdge, edge, None),
            Some(_) | None => None,
        },
        SweepCell::Rail(vertex, segment) => {
            let point = world.vertex(vertex).name()?;
            let sources = std::iter::once(point.clone()).chain(of_segment(segment).into_iter().flatten().cloned());
            created(Token::SideEdge, sources.collect())
        }
        SweepCell::VertexCopy(..) => None,
    }
}

/// The failure of a feature from a failed sweep `operation` of a profile in `world`: the objects the error names, as
/// names (an edge of the profile by the name of its entity, every entity of a stretch several of them share, as
/// `edges` says what the names of the edges are; a segment of the path by `path`, the joint between two segments by
/// both).
pub(crate) fn sweep_failure(
    world: &World,
    operation: OperationKind,
    error: SweepError,
    path: Option<&[Name]>,
    edges: EdgeNames,
) -> FeatureError {
    let edge_objects = |of: &[EdgeId]| -> Vec<Name> {
        of.iter()
            .filter_map(|&edge| world.edge(edge).name())
            .flat_map(|name| edges.sources(name).iter().cloned())
            .collect()
    };
    let objects = match error {
        SweepError::Unsupported(edge, _) | SweepError::DraftCollapses(edge) => edge_objects(&[edge]),
        SweepError::TouchesAxis(a, b) | SweepError::DraftCrosses(a, b) | SweepError::CrossesItself(a, b) => {
            edge_objects(&[a, b])
        }
        SweepError::TooShort(_)
        | SweepError::CrossesAxis(_)
        | SweepError::TwistDoesNotClose
        | SweepError::ClosedPath
        | SweepError::UnsupportedPath(_)
        | SweepError::TangentAlongDirection(_)
        | SweepError::Reverses(_)
        | SweepError::AlongProfile(_)
        | SweepError::Folds(_)
        | SweepError::TurnsOverlap(_)
        | SweepError::MeetsItself(..)
        | SweepError::PathCorner(_) => path_objects(error, path),
    };
    FeatureError::Operation(OperationFailure {
        operation,
        error: OperationError::Sweep(error),
        objects,
        position: None,
    })
}

/// The failure of a feature from the error `error` of the path of a sweep alone, before a profile is swept along it
/// (e.g. a segment that is no motion of a profile): the objects it names by `path`, the names of the entities of the
/// path by segment.
///
/// # Preconditions
/// `error` names no edge of a profile, which a path without one has none of.
pub(crate) fn path_failure(operation: OperationKind, error: SweepError, path: &[Name]) -> FeatureError {
    FeatureError::Operation(OperationFailure {
        operation,
        error: OperationError::Sweep(error),
        objects: path_objects(error, Some(path)),
        position: None,
    })
}

/// The objects the error `error` of a sweep names on its path `path` (by segment): a segment by its name, the joint
/// between two segments by both, nothing where it names neither.
///
/// # Preconditions
/// `error` names no edge of the profile.
fn path_objects(error: SweepError, path: Option<&[Name]>) -> Vec<Name> {
    let segment = |k: u32| path.map(|p| p[k as usize].clone());
    match error {
        SweepError::TooShort(_)
        | SweepError::CrossesAxis(_)
        | SweepError::TwistDoesNotClose
        | SweepError::ClosedPath => Vec::new(),
        SweepError::UnsupportedPath(k)
        | SweepError::TangentAlongDirection(k)
        | SweepError::Reverses(k)
        | SweepError::AlongProfile(k)
        | SweepError::Folds(k)
        | SweepError::TurnsOverlap(k) => segment(k).into_iter().collect(),
        SweepError::MeetsItself(a, b) if a == b => segment(a).into_iter().collect(),
        SweepError::MeetsItself(a, b) => [a, b].into_iter().filter_map(segment).collect(),
        SweepError::PathCorner(joint) => match path {
            Some(p) => {
                let after = joint as usize;
                let before = (after + p.len() - 1) % p.len();
                vec![p[before].clone(), p[after].clone()]
            }
            None => Vec::new(),
        },
        SweepError::Unsupported(..)
        | SweepError::DraftCollapses(_)
        | SweepError::TouchesAxis(..)
        | SweepError::DraftCrosses(..)
        | SweepError::CrossesItself(..) => {
            panic!("an error that names an edge of the profile is named by its edges, not by the path: {error:?}")
        }
    }
}

/// `Add`: one union of the first body of the scope with the other bodies and the tools. A body of the result with no
/// face of a body of the scope holds only tools: they stay apart, each recognised by its marker. A face of the result
/// comes from a face of the scope if a part of its root ([`Name::root`], [`Name::parts`]) is a part of the root of the
/// name that face had before the union: a piece of a face keeps its name, and a face the union merges with a face of a
/// tool is named after both. Whichever operand's name a body of the result carries does not decide.
///
/// # Errors
/// [`ParameterError::NoContact`] with the regions of the profiles, or the names of the copies, whose tools stay
/// separate; the errors of the boolean.
///
/// # Cost
/// The boolean, the sorted parts of the roots of the names of the faces of the scope, and a binary search per part of
/// the root of a face of the bodies of the result.
fn add(ctx: &mut Regeneration<'_>, targets: &[BodyId], tools: &[Tool]) -> Result<(), FeatureError> {
    if ctx.state().world().body(targets[0]).kind() == BodyKind::Sheet {
        return add_sheets(ctx, targets, tools);
    }
    let others: Vec<BodyId> = targets[1..]
        .iter()
        .copied()
        .chain(tools.iter().map(|t| t.body))
        .collect();
    let world = ctx.state().world();
    let mut scope_faces: Vec<Name> = targets
        .iter()
        .flat_map(|&b| world.body(b).faces().flat_map(|f| f.name().root().parts().to_vec()))
        .collect();
    scope_faces.sort();
    scope_faces.dedup();
    let result = ctx.boolean(targets[0], &others, BoolOp::Unite)?;
    let world = ctx.state().world();
    let mut regions: Vec<Name> = Vec::new();
    for &b in &result.bodies {
        let body = world.body(b);
        let of_scope = |f: FaceRef<'_>| {
            f.name()
                .root()
                .parts()
                .iter()
                .any(|p| scope_faces.binary_search(p).is_ok())
        };
        if body.faces().any(of_scope) {
            continue;
        }
        for tool in tools {
            if body.faces().any(|f| *f.name() == tool.marker) {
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

/// `Add` of sheets: the sheets of the scope and the tools knit along the boundary edges they share
/// into the body of the first sheet of the scope, the faces that lie side by side on one surface across a joined edge
/// merged ([`crate::knit::knit_merged`]).
///
/// # Errors
/// [`ParameterError::NoContact`] with the regions of a tool that shares no boundary edge with the others; the other
/// errors of knitting ([`crate::knit::knit_failure`]).
fn add_sheets(ctx: &mut Regeneration<'_>, targets: &[BodyId], tools: &[Tool]) -> Result<(), FeatureError> {
    let world = ctx.state().world();
    let sheets: Vec<(Name, BodyId)> = targets
        .iter()
        .copied()
        .chain(tools.iter().map(|t| t.body))
        .map(|b| (world.body(b).name().clone(), b))
        .collect();
    let bodies: Vec<BodyId> = sheets.iter().map(|&(_, b)| b).collect();
    let knitted = ctx.operation(OperationKind::Knit, |world| {
        crate::knit::knit_merged(world, &bodies, false, None)
    });
    match knitted {
        Ok(_) => Ok(()),
        Err(KnitError::Apart(body)) if tools.iter().any(|t| t.body == body) => {
            let mut regions: Vec<Name> = tools
                .iter()
                .filter(|t| t.body == body)
                .flat_map(|t| t.regions.iter().cloned())
                .collect();
            regions.sort();
            regions.dedup();
            Err(FeatureError::Parameter(ParameterError::NoContact(regions)))
        }
        Err(error) => Err(crate::knit::knit_failure(
            OperationKind::Knit,
            ctx.state().world(),
            &sheets,
            error,
        )),
    }
}

/// `Remove`: per body of the scope one subtraction of all tools, with copies of the tools for every body but the
/// last.
///
/// # Returns
/// Per tool whether it shares volume with a body of the scope.
///
/// # Errors
/// The errors of the booleans.
///
/// # Cost
/// A boolean per body of the scope and a copy of every tool per body but the last.
pub(crate) fn subtract(
    ctx: &mut Regeneration<'_>,
    targets: &[BodyId],
    tools: &[BodyId],
) -> Result<Vec<bool>, FeatureError> {
    let mut removes = vec![false; tools.len()];
    for (i, &t) in targets.iter().enumerate() {
        let ts: Vec<BodyId> = if i + 1 == targets.len() {
            tools.to_vec()
        } else {
            tools
                .iter()
                .map(|&w| ctx.state_mut().world_mut().copy_body(w))
                .collect()
        };
        let overlaps = ctx.boolean(t, &ts, BoolOp::Subtract)?.overlaps;
        for (removes, overlaps) in removes.iter_mut().zip(overlaps) {
            *removes |= overlaps;
        }
    }
    Ok(removes)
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
