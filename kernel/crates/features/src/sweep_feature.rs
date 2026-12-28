//! The sweep feature: a profile swept along a path of sketch entities, Edges or construction Curves.
//! For a solid, the chosen regions of a planar sketch give one tool Body per profile, which becomes a Body
//! of its own or is united with, subtracted from
//! or intersected with the bodies of a scope ([`crate::ToolOperation`]); as a surface, the contours of the chosen
//! regions and curves of one sketch, planar or spatial, or the chains of chosen edges of bodies give sheets
//! ([`ProfileResult`]). A planar sketch gives the plane of its profile; curves of a spatial sketch and edges have it
//! read from them ([`course_plane`]), for the course of the path at its point nearest to the middle of their box; they
//! must lie in one plane.

use std::cmp::Ordering;

use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{ChainPiece, CurveEval, CurvePart, Frame, Plane};
use pm_naming::{EntityKind, Name, Reference};
use pm_numerics::{
    Box3, Comparison, LINEAR_RESOLUTION, Transform, Vec3, classify, compare_exact, compare_with_tolerance,
    larger_tolerance,
};
use pm_operations::{BoolOp, SweepError, SweepOrientation, SweepPath};
use pm_sketch::{EntityId, SketchContour, SketchPath, SketchProfile, SketchSpace};
use pm_topology::BodyId;

use crate::axis_choice::AxisChoice;
use crate::curves::ChainFailure;
use crate::error::{FeatureError, FeatureWarning, OperationError, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::held_references::feature_accessors;
use crate::parameter::{FeatureParameter, NumberSlot, ParameterGeometry, ParameterLocation};
use crate::reference::{Located, Need};
use crate::regeneration::{Regeneration, impossible};
use crate::tool::{
    CoursePlane, CurveSource, OnFaces, ProfileResult, SideFaces, SurfaceProfile, Tool, ToolMotion, course_plane,
    marker, path_failure, resolve_surface_profile, swept_tool,
};

/// The profile of a planar sketch swept along a chain of Curves and Edges, carried in the
/// place relative to the path in which it is drawn and twisted about it, mitred at the corners between straight pieces;
/// or moved along the path without turning it ([`SweepFeature::orientation`]).
///
/// Invariant: at least one reference of the profile and one path reference, established by [`SweepFeature::new`]; a
/// profile that keeps its direction has no twist (0) and no direction for its frames, established by
/// [`SweepFeature::with_orientation`]. The twist is finite; this is checked when the feature regenerates, as the angles
/// of a revolution are, so that a violation fails there and not where the feature is built.
#[derive(Clone, Debug, PartialEq)]
pub struct SweepFeature {
    header: FeatureHeader,
    profile: Vec<Reference>,
    path: Vec<Reference>,
    twist: f64,
    result: ProfileResult,
    direction: Option<AxisChoice>,
    orientation: SweepOrientation,
}

feature_accessors!(
    /// The references in this order: the profile, the entities of the path, the object of the direction, then the
    /// scope of a solid.
    SweepFeature { profile, path, direction, result }
);

impl SweepFeature {
    /// The kinds of objects the path takes: sketch entities, construction Curves and Edges.
    pub const PATH_KINDS: [EntityKind; 3] = [EntityKind::SketchEntity, EntityKind::Curve, EntityKind::Edge];

    /// A sweep named `name` (e.g. Sweep 1), not suppressed: the profile along the single chain of `path`,
    /// twisted by the whole angle `twist` over the path.
    ///
    /// # Parameters
    /// - `name`: the name of the feature.
    /// - `profile`: the references to the regions and, for a surface, to the curves swept ([`ProfileResult`]).
    /// - `path`: the references to the entities of the path.
    /// - `twist`: the angle in radians by which the profile turns about the path from its start to its end, of any
    ///   size; positive counterclockwise looking against the direction of travel.
    /// - `result`: what the sweep builds: solids and what happens to them, or sheets.
    ///
    /// # Returns
    /// The feature.
    ///
    /// # Preconditions
    /// At least one reference of the profile and one entity of the path.
    pub fn new(
        name: Name,
        profile: Vec<Reference>,
        path: Vec<Reference>,
        twist: f64,
        result: ProfileResult,
    ) -> SweepFeature {
        assert!(!profile.is_empty(), "a sweep sweeps at least one region or curve");
        assert!(!path.is_empty(), "a sweep follows a path of at least one entity");
        SweepFeature {
            header: FeatureHeader::new(name),
            profile,
            path,
            twist,
            result,
            direction: None,
            orientation: SweepOrientation::FollowsPath,
        }
    }

    /// The same sweep with the direction `direction` gives for the segments of the path without a direction of their
    /// own (see [`SweepFeature::direction`]); none for the frame that does not turn about the path there.
    ///
    /// # Preconditions
    /// The profile turns with the path ([`SweepFeature::orientation`]), or `direction` is none.
    pub fn with_direction(self, direction: Option<AxisChoice>) -> SweepFeature {
        assert!(
            direction.is_none() || self.orientation == SweepOrientation::FollowsPath,
            "a profile that keeps its direction has no frame to direct"
        );
        SweepFeature { direction, ..self }
    }

    /// The same sweep with the profile moved as `orientation` says. One that keeps its direction in space has neither a
    /// twist nor a direction for its frames: both are dropped.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{ProfileResult, SweepFeature, SweepOrientation};
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let named = |token| Name::numbered(None, token, 1);
    /// let reference = |kind| Reference::restore(kind, named(Token::Line));
    /// let sweep = SweepFeature::new(
    ///     named(Token::Sweep),
    ///     vec![reference(EntityKind::Region)],
    ///     vec![reference(EntityKind::SketchEntity)],
    ///     1.0,
    ///     ProfileResult::Surface,
    /// );
    /// assert_eq!(sweep.with_orientation(SweepOrientation::Kept).twist(), 0.0);
    /// ```
    pub fn with_orientation(self, orientation: SweepOrientation) -> SweepFeature {
        match orientation {
            SweepOrientation::FollowsPath => SweepFeature { orientation, ..self },
            SweepOrientation::Kept => SweepFeature {
                orientation,
                twist: 0.0,
                direction: None,
                ..self
            },
        }
    }

    /// The numbers the sweep has, to read or write: the angle of its twist where the profile turns with the path, and
    /// the thicknesses of a wall ([`crate::ThinWall`]).
    pub(crate) fn numbers(&mut self) -> Vec<(FeatureParameter, NumberSlot<'_>)> {
        let mut numbers = Vec::new();
        if self.orientation == SweepOrientation::FollowsPath {
            numbers.push((FeatureParameter::Twist, NumberSlot::angle(&mut self.twist)));
        }
        if let ProfileResult::Thin { wall, .. } = &mut self.result {
            numbers.extend(wall.numbers());
        }
        numbers
    }

    /// Takes the sweep into a mirror image: a reflection reverses the sense of the twist.
    pub(crate) fn reflect(&mut self) {
        self.twist = -self.twist;
    }

    /// The references of the profile, each resolved with [`Need::Many`]: to regions, and for a surface also to
    /// curves, entities of the sketch.
    pub fn profile(&self) -> &[Reference] {
        &self.profile
    }

    /// The references to the entities of the path, each resolved with [`Need::Many`].
    pub fn path(&self) -> &[Reference] {
        &self.path
    }

    /// Whether the profile turns with the path or keeps its direction in space, so that every point of it runs along
    /// the path moved to it.
    pub fn orientation(&self) -> SweepOrientation {
        self.orientation
    }

    /// The whole angle of the twist over the path, in radians; 0 for a profile that keeps its direction.
    pub fn twist(&self) -> f64 {
        self.twist
    }

    /// What the sweep builds: solids and what happens to them, or sheets.
    pub fn result(&self) -> &ProfileResult {
        &self.result
    }

    /// The object whose direction carries the profile along the segments of the path that have no direction of their
    /// own, curves in space that are no helix (step 3 of [`SweepFeature::regenerate`]), resolved with [`Need::One`]
    /// among [`AxisChoice::KINDS`]: the binormal of their frame is that direction made perpendicular to the tangent.
    /// None for the frame that does not turn about the path there. A segment in a plane or a helix keeps its own.
    pub fn direction(&self) -> Option<&AxisChoice> {
        self.direction.as_ref()
    }

    /// Regenerates the sweep:
    ///
    /// 1. **Profile:** every reference resolved with [`Need::Many`] to regions or, for a surface, to regions or curves;
    ///    all hits must lie in the same sketch.
    /// 2. **Scope** of a solid: as for the extrusion ([`crate::ToolOperation`]).
    /// 3. **Path:** every reference resolved with [`Need::Many`] to entities, Edges and construction Curves
    ///    ([`SweepFeature::PATH_KINDS`]); entities of one sketch alone joined into one chain
    ///    ([`pm_sketch::Sketch::path`]), a construction curve alone its chain, open or closed, a segment per piece
    ///    named after the piece ([`pm_sketch::SketchPath::of_chain`]), otherwise into chains per sketch, carried into
    ///    space. Edges form chains within their local tolerances. The resulting paths and construction Curves
    ///    join where their ends meet within the linear
    ///    resolution ([`pm_sketch::SketchPath::joined`]); each segment taken as its spine ([`SweepPath::new`]:
    ///    a curve on the Faces of a Surface Sketch without its higher derivatives by its fit in space), with the
    ///    direction its frame takes its binormal from (the normal of the plane of its curve, the axis of a helix; for a
    ///    curve in space the direction of [`SweepFeature::direction`], else none, the frame that does not turn about
    ///    the path), and the twist as a rate: the whole angle over the length of the path, the sum of the lengths of
    ///    its spines; on a closed path without corners on top of the least twist that brings the profile back unturned
    ///    by the frames, which in space turn about the path as they go round ([`SweepPath::frames_closed`]). A profile
    ///    that keeps its direction ([`SweepFeature::orientation`]) needs neither: its path is [`SweepPath::kept`].
    /// 4. **Start:** the profile begins its way where the path meets the plane of the profile nearest to the profile
    ///    (the middle of the box of its loops or contours; the plane of curves of a spatial sketch or of edges is read
    ///    from them, see the module): at an end of an open path or a point between two entities
    ///    of a closed path that lies in the plane within the linear resolution, the accuracy to which sketches are
    ///    solved, or where a segment crosses the plane. Such an end or point is the start of the path, nearest to the
    ///    profile among those in the plane; a crossing nearer to the profile than that start by more than the linear
    ///    resolution, or the nearest crossing where no end or point lies in the plane, is where the profile lies
    ///    between the ends: the path is swept whole, on both sides of the profile, which is carried back along the
    ///    path to its start ([`SweepPath::place_at`]). One sweep covers both sides, without a seam at the plane. A
    ///    closed path of one circle has no point between two entities and starts at its crossing nearest to the
    ///    profile: a full turn is the same from every point. A path that does not reach the plane starts at its end
    ///    (for a closed path its point between two entities) nearest to the profile, which keeps its distance from
    ///    the path as it is carried along.
    /// 5. **Profiles** of a solid: neighbouring regions joined into one profile. **Contours** of a surface
    ///    ([`pm_sketch::Sketch::contours`]): the loops of those profiles, and the chosen curves chained where they share
    ///    a point; or the chains of the chosen edges ([`World::edge_chains`](pm_topology::World::edge_chains)).
    /// 6. **Tools** of a solid, per profile: the loops carried from the sketch into space (and back along the path, see
    ///    step 4), a planar sheet from them, the sheet swept along the path ([`swept_tool`]). The faces are named
    ///    `Side(entity, entity of the path)`, `Start(regions)` and `End(regions)` (no caps for a closed path).
    ///    **Sheets** of a surface: the contours carried the same way, their curves swept along the path
    ///    ([`CurveSource::sheets`]), a sheet per connected piece, each a new body. The faces are named as those of the
    ///    solid, the edges at the ends of an open path `StartEdge(entity)` and `EndEdge(entity)`, the edges beside an
    ///    open contour `SideEdge(point, entity of the path)`. Steps 7 and 8 unite solids, which sheets cannot be: a
    ///    sheet of several segments that runs through itself fails, and so does a closed path whose twist does not
    ///    close.
    /// 7. **Crossing itself:** a segment that brings the profile back to itself fails ([`SweepError::MeetsItself`]). A
    ///    tool of several segments of which two that follow each other do so (the same error, with both) or whose faces
    ///    cut each other elsewhere ([`pm_face_algorithms::FaceAlgorithmsBodyRef::crosses_itself`]) is built as the
    ///    union of the pieces of the path ([`SweepPath::pieces`]), with the edges where it runs through itself, and the
    ///    feature warns ([`FeatureWarning::SweepSelfIntersecting`]).
    /// 8. **A twist that does not close:** a closed path whose twist, with the turn about the path its frames gather
    ///    around it in space, is no whole number of turns has no product with the profile
    ///    ([`SweepError::TwistDoesNotClose`]). The tool is then the union of the two halves
    ///    ([`SweepPath::halves`]) of the path cut open where the profile lies ([`SweepPath::opened`]), each built as in
    ///    steps 6 and 7: it starts in the profile as drawn and ends in the profile turned by the twist and that turn,
    ///    in one plane. The two ends share what they overlap and step by what they do not. A profile that the twist maps onto itself
    ///    around one closed segment (a rectangle by half a turn, a square by a quarter turn) closes by itself in the
    ///    sweep. Only a path of several segments gets here with one, without a step and caps. No warning is given.
    ///    Where the path runs through the tip of a notch of the profile, the tip stays there and the two ends turn
    ///    their notches against each other about it: from a twist of the angle of the notch up to a full turn less
    ///    that angle they no longer overlap, the material closes around the path in the plane of the profile, and the
    ///    empty space on both sides meets only in the tip (at those two twists along an edge). This is a wall of no
    ///    thickness, which no manifold body holds: the union fails with [`pm_operations::BooleanError::NotManifold`],
    ///    as for two cubes that touch at a corner and hang together elsewhere.
    /// 9. **Result** of a solid by the operation ([`crate::ToolOperation`]).
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for a reference of the profile (a curve in the profile of a solid is of the wrong
    /// kind), an entity of the path, the object of the direction or a body of the scope;
    /// [`ParameterError::ProfileFromDifferentSketches`], [`ParameterError::ProfileOfSketchAndEdges`],
    /// [`ParameterError::ProfileBranches`], [`ParameterError::ProfileInNoPlane`] or
    /// [`ParameterError::ProfileAlongPath`] for a profile that is none; [`ParameterError::ProfileIsPath`] for a
    /// region the path cannot carry along its own boundary; [`ParameterError::NoDirection`] for an object of
    /// the direction that gives none;
    /// [`FeatureError::Sketch`] if no profile or contour can be formed or the entities form no chain;
    /// [`FeatureError::Operation`] with the errors of the sweep along a path a
    /// valid feature can cause (every one but a profile that is no planar sheet and, for a solid, a twist that does
    /// not close, see step 8) or of a boolean; [`ParameterError::PierceFailed`] for a curve of the path whose crossings
    /// with the plane of the profile cannot be found; [`ParameterError::SurfaceCrossesItself`] for a sheet that runs
    /// through itself; those of the operation of a solid.
    ///
    /// # Cost
    /// The profiles and the path of the sketches, per profile O(segments × segments of the path) objects; then the
    /// booleans as for the extrusion.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        assert!(
            self.twist.is_finite(),
            "the twist of a sweep is finite, got {}",
            self.twist
        );
        let chosen = self.resolve_profile(ctx)?;
        let targets = self.result.resolve_scope(ctx, self.first_scope())?;
        let operation = match &self.result {
            ProfileResult::Solid(operation) | ProfileResult::Thin { operation, .. } => operation,
            ProfileResult::Surface => return self.sweep_sheets(ctx, chosen),
        };
        let SurfaceProfile::Sketch(profile) = chosen else {
            panic!("the profile of a solid or a wall holds regions and curves of a sketch only");
        };
        let entry = ctx.input().sketch_at(profile.sketch);
        let profiles = self.result.profiles(&entry.sketch, &profile)?;
        let frame = *entry.sketch.frame();
        let bounds = loops_box(&profiles);
        let PlacedPath {
            path: sweep_path,
            entities: names,
            crossing,
        } = {
            let (path, place) = self.path_chain(ctx)?;
            self.placed_path(ctx, path, place, &frame, &bounds, self.twist)?
        };
        let back =
            start_of_profile(&sweep_path, crossing).map_err(|e| path_failure(OperationKind::Sweep, e, &names))?;
        let to_world = frame.to_world().then(&back);
        let plane = Plane::new(frame.transformed(&back));
        let mut tools = Vec::with_capacity(profiles.len());
        for profile in &profiles {
            let tool = match swept_clear(ctx, profile, &to_world, plane, &sweep_path, &names) {
                Err(FeatureError::Operation(failure))
                    if matches!(failure.error, OperationError::Sweep(SweepError::CrossesAxis(_)))
                        && matches!(self.result, ProfileResult::Solid(_))
                        && sweep_path.chain.is_closed()
                        && let [region] = profile.sources.as_slice()
                        && path_bounds_profile(profile, &names) =>
                {
                    return Err(FeatureError::Parameter(ParameterError::ProfileIsPath(region.clone())));
                }
                Err(FeatureError::Operation(failure))
                    if failure.error == OperationError::Sweep(SweepError::TwistDoesNotClose) =>
                {
                    let (opened, origin) = sweep_path.opened(crossing);
                    let names: Vec<Name> = origin.iter().map(|&k| names[k].clone()).collect();
                    tools.push(united_halves(ctx, profile, &frame, &opened, &names)?);
                    continue;
                }
                tool => tool?,
            };
            tools.push(tool);
        }
        operation.apply(ctx, &targets, &tools)
    }

    /// The sheets of a surface (steps 3, 4 and 6 of [`SweepFeature::regenerate`]): the contours of `chosen` swept
    /// along the path, each sheet a new body.
    ///
    /// # Errors
    /// Those of [`SweepFeature::curves_to_sweep`] and of resolving the path; [`FeatureError::Operation`] with the error
    /// of the sweep; [`ParameterError::SurfaceCrossesItself`] for a sheet of several segments whose faces cut each
    /// other.
    ///
    /// # Cost
    /// Per contour O(segments × segments of the path) objects, and the check of the faces of every sheet along a path
    /// of several segments.
    fn sweep_sheets(&self, ctx: &mut Regeneration<'_>, chosen: SurfaceProfile) -> Result<(), FeatureError> {
        let (path, place) = self.path_chain(ctx)?;
        let curves = self.curves_to_sweep(ctx, chosen, &path, &place)?;
        let PlacedPath {
            path: sweep_path,
            entities: names,
            crossing,
        } = self.placed_path(ctx, path, place, &curves.frame, &curves.bounds, self.twist)?;
        let back =
            start_of_profile(&sweep_path, crossing).map_err(|e| path_failure(OperationKind::Sweep, e, &names))?;
        let plane = Plane::new(curves.frame.transformed(&back));
        let motion = ToolMotion::Path(&sweep_path, &names);
        let sheets = curves.source.sheets(ctx, &back, plane, false, motion)?;
        let world = ctx.state().world();
        if sweep_path.chain.pieces().len() > 1 && sheets.iter().any(|&sheet| world.body(sheet).crosses_itself()) {
            return Err(FeatureError::Parameter(ParameterError::SurfaceCrossesItself));
        }
        Ok(())
    }

    /// The curves of a surface as `chosen`, with the frame of their plane: that of a planar sketch; for a spatial
    /// sketch and for edges the plane the curves lie in ([`course_plane`]), faced along the tangent of the path `path`,
    /// moved by `place` into space, at its point nearest to the middle of their box.
    ///
    /// # Errors
    /// [`FeatureError::Sketch`] if the entities form no contour; [`ParameterError::ProfileAlongPath`] for straight
    /// curves that run along the path there; [`ParameterError::ProfileInNoPlane`] for curves that lie in no plane
    /// within their tolerance.
    ///
    /// # Cost
    /// The contours; for curves without a plane that of [`course_plane`] and a projection per segment of the path.
    fn curves_to_sweep(
        &self,
        ctx: &mut Regeneration<'_>,
        chosen: SurfaceProfile,
        path: &SketchPath,
        place: &Transform,
    ) -> Result<CurvesToSweep, FeatureError> {
        let source = match chosen {
            SurfaceProfile::Sketch(profile) => {
                let sketch = &ctx.input().sketch_at(profile.sketch).sketch;
                let contours = sketch
                    .contours(&profile.regions, &profile.entities)
                    .map_err(FeatureError::Sketch)?;
                let frame = *sketch.frame();
                let to_world = frame.to_world();
                if sketch.space() == SketchSpace::Planar {
                    let bounds = contours_box(&contours);
                    let first = &contours[0].segments[0];
                    let mark = to_world.apply_point(first.curve.eval(first.t0));
                    let source = CurveSource::Sketch { contours, to_world };
                    return Ok(CurvesToSweep {
                        source,
                        frame,
                        bounds,
                        mark,
                    });
                }
                CurveSource::Sketch { contours, to_world }
            }
            SurfaceProfile::Model { chains, curves } => CurveSource::Model { chains, curves },
        };
        // The curves in space with their tolerance.
        let contours = source.space_contours(ctx.input());
        let pieces: Vec<&(ChainPiece, f64)> = contours.iter().flat_map(|c| &c.pieces).collect();
        let tol = pieces
            .iter()
            .fold(LINEAR_RESOLUTION, |tol, &&(_, piece)| larger_tolerance(piece, tol));
        let boxed = |into: &Transform| {
            pieces.iter().fold(Box3::empty(), |bounds, (p, _)| {
                bounds.union(&p.curve.transformed(into).bounding_box(p.t0, p.t1))
            })
        };
        let space = boxed(&Transform::IDENTITY);
        let course = course_at(path, place, space.center());
        let parts: Vec<CurvePart<'_>> = pieces
            .iter()
            .map(|(p, tol)| CurvePart {
                curve: &p.curve,
                t0: p.t0,
                t1: p.t1,
                tol: *tol,
            })
            .collect();
        // The sweep decides by the motion of the points through the plane of the profile that no face degenerates,
        // which holds for curves in that plane only.
        let plane = match course_plane(&parts, course, space.diagonal(), tol)? {
            CoursePlane::In(plane) => plane,
            CoursePlane::Off(_) => return Err(FeatureError::Parameter(ParameterError::ProfileInNoPlane)),
        };
        let normal = plane.frame().z();
        let frame = Frame::new(plane.frame().origin(), normal, normal.any_perpendicular())
            .expect("a perpendicular is not parallel");
        let bounds = boxed(&frame.to_world().inverse());
        let (first, _) = pieces[0];
        let mark = first.curve.eval(first.t0);
        Ok(CurvesToSweep {
            source,
            frame,
            bounds,
            mark,
        })
    }

    /// The profile: regions and curves of one sketch, or for a surface edges of bodies joined into chains
    /// ([`resolve_surface_profile`] with the kinds of [`ProfileResult::section_kinds`]).
    ///
    /// # Errors
    /// Those of [`resolve_surface_profile`].
    ///
    /// # Cost
    /// The resolutions and the chains of the edges.
    fn resolve_profile(&self, ctx: &mut Regeneration<'_>) -> Result<SurfaceProfile, FeatureError> {
        resolve_surface_profile(ctx, &self.profile, self.result.section_kinds(), OnFaces::Refused)
    }

    /// The index of the first reference of the path in the order of [`SweepFeature::references`].
    fn first_path(&self) -> usize {
        self.profile.len()
    }

    /// The index of the reference of the object of the direction in the order of [`SweepFeature::references`], where
    /// it has one.
    fn direction_index(&self) -> usize {
        self.first_path() + self.path.len()
    }

    /// The index of the first reference of the scope in the order of [`SweepFeature::references`].
    pub(crate) fn first_scope(&self) -> usize {
        let direction = self.direction.as_ref().and_then(AxisChoice::reference);
        self.direction_index() + usize::from(direction.is_some())
    }

    /// The direction the object of [`SweepFeature::direction`] gives, in space; none without one.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for the object; [`ParameterError::NoDirection`] for an object that gives no
    /// direction.
    fn chosen_direction(&self, ctx: &mut Regeneration<'_>) -> Result<Option<Vec3>, FeatureError> {
        let Some(choice) = &self.direction else {
            return Ok(None);
        };
        let at = self.direction_index();
        let input = ctx.input();
        let (chosen, object) = choice.chosen(input, |_| ctx.resolve_among(at, &AxisChoice::KINDS, Need::One))?;
        match chosen {
            Some(chosen) => Ok(Some(chosen.direction())),
            None => Err(FeatureError::Parameter(ParameterError::NoDirection {
                object: object.expect("a base axis gives a line, so an object that gives nothing has a name"),
            })),
        }
    }

    /// Where the twist lies in `ctx`'s input ([`crate::Feature::parameter_locations`]): as
    /// [`FeatureParameter::Twist`] on the circle about the tangent of the path at its end (in the direction of travel)
    /// through the point where the start of the first contour of the profile (the outer loop of its first profile,
    /// or without regions its first chain of curves) arrives without twist (a closed path
    /// from the profile once around back to it, wherever its segments start), so that the
    /// point at an angle lies where the twist carries that point. None if that point lies on the path there (within
    /// the linear resolution): it does not move on a circle; and none for a profile that keeps its direction, which has
    /// no twist.
    ///
    /// # Errors
    /// Those of resolving the regions and the path, and of forming the profiles, as for
    /// [`SweepFeature::regenerate`].
    ///
    /// # Cost
    /// The resolution of the regions and the path and the place at the end of the path, O(segments).
    pub fn parameter_locations(&self, ctx: &mut Regeneration<'_>) -> Result<Vec<ParameterLocation>, FeatureError> {
        if self.orientation == SweepOrientation::Kept {
            return Ok(Vec::new());
        }
        let chosen = self.resolve_profile(ctx)?;
        let (path, place) = self.path_chain(ctx)?;
        // The profile of a solid is one of regions of a planar sketch, whose curves are those of its contours.
        let curves = self.curves_to_sweep(ctx, chosen, &path, &place)?;
        let PlacedPath {
            path: untwisted,
            entities: names,
            crossing,
        } = self.placed_path(ctx, path, place, &curves.frame, &curves.bounds, 0.0)?;
        let (untwisted, back) = if untwisted.chain.is_closed() {
            (untwisted.opened(crossing).0, Transform::IDENTITY)
        } else {
            let back =
                start_of_profile(&untwisted, crossing).map_err(|e| path_failure(OperationKind::Sweep, e, &names))?;
            (untwisted, back)
        };
        let last = untwisted.chain.pieces().len() - 1;
        let end = &untwisted.chain.pieces()[last];
        let t = end.end_parameter();
        let arrive = untwisted
            .place_at(last, t)
            .unwrap_or_else(|e| impossible(OperationError::Sweep(e)));
        let mark = arrive.apply_point(back.apply_point(curves.mark));
        let center = end.curve.eval(t);
        let axis = end.tangent_at(t).normalized().expect("a path has a tangent everywhere");
        let from = (mark - center).perpendicular_to(axis);
        if classify(from.length(), LINEAR_RESOLUTION) != Comparison::Greater {
            return Ok(Vec::new());
        }
        Ok(ParameterGeometry::angular(center, axis, from, 1.0)
            .map(|geometry| ParameterLocation {
                parameter: FeatureParameter::Twist,
                geometry,
            })
            .into_iter()
            .collect())
    }

    /// The path in space, twisted by the whole angle `twist`, begun where the profile in the plane `frame` with the box
    /// `bounds` (in the coordinates of the sketch of the profile) lies on it (see step 4 of
    /// [`SweepFeature::regenerate`]): at an end in the plane ([`begun_in_plane`]), at the crossing with
    /// the plane nearest to the profile, given with it ([`crossing_of_profile`]), or, if the path does not reach the
    /// plane, at its end nearest to the profile ([`nearest_end_first`]). With the names of the entities by segment.
    ///
    /// # Errors
    /// Those of [`SweepFeature::chosen_direction`]; [`FeatureError::Operation`]
    /// with the error of a segment that is no motion of the profile, on a closed path, whose frames are closed
    /// ([`swept_path`]); [`ParameterError::PierceFailed`] with the entity of a segment whose crossings with the plane
    /// of the profile cannot be found.
    fn placed_path(
        &self,
        ctx: &mut Regeneration<'_>,
        path: SketchPath,
        place: Transform,
        frame: &Frame,
        bounds: &Box3,
        twist: f64,
    ) -> Result<PlacedPath, FeatureError> {
        let path = begun_in_plane(path, &place, frame, bounds);
        let chosen = self.chosen_direction(ctx)?;
        let failure = |entities: &[Name], error: SweepError| path_failure(OperationKind::Sweep, error, entities);
        let swept = |path: &SketchPath| match self.orientation {
            SweepOrientation::FollowsPath => swept_path(path, &place, twist, chosen),
            SweepOrientation::Kept => SweepPath::kept(path.chain.transformed(&place)),
        };
        let sweep_path = swept(&path).map_err(|e| failure(&path.entities, e))?;
        let crossing =
            crossing_of_profile(&sweep_path, &path.entities, frame, bounds).map_err(FeatureError::Parameter)?;
        Ok(match crossing {
            Some(crossing) => PlacedPath {
                path: sweep_path,
                entities: path.entities,
                crossing,
            },
            None => {
                let path = nearest_end_first(path, &place, frame, bounds);
                PlacedPath {
                    path: swept(&path).map_err(|e| failure(&path.entities, e))?,
                    entities: path.entities,
                    crossing: None,
                }
            }
        })
    }

    /// The chain of the path as chosen, and the transform from its coordinates into space: those of its sketch for a
    /// path of one sketch placed by its frame; a path of a Surface Sketch is its image in space
    /// ([`crate::SketchPlace::path_in_space`]).
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for a reference that does not resolve; [`FeatureError::Sketch`] for entities that
    /// form no chain, and with [`pm_sketch::SketchError::LeavesFaces`] for an entity of a Surface Sketch whose image
    /// leaves its Faces.
    fn path_chain(&self, ctx: &mut Regeneration<'_>) -> Result<(SketchPath, Transform), FeatureError> {
        let first = self.first_path();
        let mut by_sketch: Vec<(u32, Vec<EntityId>)> = Vec::new();
        let mut curves: Vec<u32> = Vec::new();
        let mut edges = Vec::new();
        for index in first..first + self.path.len() {
            for hit in ctx.resolve_among(index, &SweepFeature::PATH_KINDS, Need::Many)?.hits {
                match hit {
                    Located::SketchEntity(sketch, entity) => match by_sketch.iter_mut().find(|(s, _)| *s == sketch) {
                        Some((_, entities)) => entities.push(entity),
                        None => by_sketch.push((sketch, vec![entity])),
                    },
                    Located::Curve(c) => curves.push(c),
                    Located::Edge(_) => edges.push(hit),
                    other => panic!("a reference of the kinds of a path resolves to them, not to {other:?}"),
                }
            }
        }
        curves.sort_unstable();
        curves.dedup();
        edges.sort_unstable();
        edges.dedup();
        let (path, to_world) = match (by_sketch.as_slice(), curves.as_slice(), edges.as_slice()) {
            ([(sketch, entities)], [], []) => {
                let entry = ctx.input().sketch_at(*sketch);
                let path = entry.sketch.path(entities).map_err(FeatureError::Sketch)?;
                match entry.place().to_world() {
                    Some(to_world) => (path, to_world),
                    None => (entry.place().path_in_space(&path, &entry.sketch)?, Transform::IDENTITY),
                }
            }
            _ => {
                let mut chains = Vec::new();
                for (sketch, entities) in &by_sketch {
                    let entry = ctx.input().sketch_at(*sketch);
                    for path in entry.sketch.paths(entities).map_err(FeatureError::Sketch)? {
                        chains.push(entry.place().path_in_space(&path, &entry.sketch)?);
                    }
                }
                for &c in &curves {
                    let entry = ctx.input().curve_at(c);
                    chains.push(SketchPath::in_space(
                        entry.chain().clone(),
                        entry.piece_names().to_vec(),
                    ));
                }
                if !edges.is_empty() {
                    let paths = ctx.input().curve_chains(&edges, |failure| {
                        let (ChainFailure::Branch(names) | ChainFailure::NotOne(names)) = failure;
                        FeatureError::Sketch(pm_sketch::SketchError::NotAChain(names))
                    })?;
                    for path in paths {
                        chains.push(SketchPath::in_space(path.chain, path.sources));
                    }
                }
                // A sole chain may already be closed. Joining requires open chains.
                let path = if chains.len() == 1 {
                    chains.remove(0)
                } else {
                    SketchPath::joined(&chains, LINEAR_RESOLUTION).map_err(FeatureError::Sketch)?
                };
                (path, Transform::IDENTITY)
            }
        };
        Ok((path, to_world))
    }
}

/// The path `path`, moved by `to_world` into space, begun at its end (for a closed path its point between two entities)
/// that lies in the plane of the profile `frame` nearest to the profile with the box `bounds` in the coordinates of
/// `frame`, if any lies there (see step 4 of [`SweepFeature::regenerate`]).
///
/// # Cost
/// O(corners of the path).
fn begun_in_plane(path: SketchPath, to_world: &Transform, frame: &Frame, bounds: &Box3) -> SketchPath {
    if path.corners.is_empty() {
        return path;
    }
    let centre = frame.to_world().apply_point(bounds.center());
    // A height is not negative: Less does not occur, and within the linear resolution the corner lies in the plane
    // of the profile.
    let in_plane = |corner: Vec3| {
        let height = (corner - frame.origin()).dot(frame.z()).abs();
        match classify(height, LINEAR_RESOLUTION) {
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        }
    };
    let candidates: Vec<usize> = if path.chain.is_closed() {
        (0..path.corners.len()).collect()
    } else {
        vec![0, path.corners.len() - 1]
    };
    let nearest = candidates
        .into_iter()
        .map(|i| (i, to_world.apply_point(path.corners[i])))
        .filter(|&(_, corner)| in_plane(corner))
        .fold(None, |best: Option<(usize, f64)>, (i, corner)| {
            let d = corner.dist(centre);
            match best {
                Some((_, b))
                    if compare_exact(
                        b,
                        d,
                        "the nearer of the corners in the plane to the profile: a tie keeps the first, and either \
                             lies as near",
                    ) != Ordering::Greater =>
                {
                    best
                }
                _ => Some((i, d)),
            }
        });
    // A path with no end in the plane stays as it is: the profile lies where it crosses the plane.
    let Some(nearest) = nearest else {
        return path;
    };
    match (path.chain.is_closed(), nearest.0) {
        (true, corner) => path.starting_at(corner),
        (false, 0) => path,
        (false, _) => path.reversed(),
    }
}

/// The unit tangent of the path `path`, moved by `place` into space, at its point nearest to `at`; of equally near
/// points that of the first segment. Its sense is that of the path as chosen.
///
/// # Cost
/// A projection per segment.
fn course_at(path: &SketchPath, place: &Transform, at: Vec3) -> Vec3 {
    let chain = path.chain.transformed(place);
    let nearest = chain
        .pieces()
        .iter()
        .map(|piece| {
            let (t, distance) = piece.curve.project(at, piece.t0, piece.t1);
            (piece, t, distance)
        })
        .min_by(|a, b| {
            compare_exact(
                a.2,
                b.2,
                "distances to the segments, the nearest of which wins; a tie keeps the first",
            )
        })
        .expect("a path has a segment");
    nearest
        .0
        .tangent_at(nearest.1)
        .normalized()
        .expect("a path has a tangent everywhere")
}

/// The curves a surface sweeps, with their plane.
///
/// Invariant: `bounds` is the box of the curves in the coordinates of `frame`, `mark` the start of the first of them.
/// Established by [`SweepFeature::curves_to_sweep`].
struct CurvesToSweep {
    source: CurveSource,
    /// The frame of the plane of the profile.
    frame: Frame,
    bounds: Box3,
    mark: Vec3,
}

/// The path of a sweep in space, where the profile lies on it ([`SweepFeature::placed_path`]).
///
/// Invariant: `entities` has the name of the entity of each segment of `path`; `crossing` is a segment and a parameter
/// of it. Established by [`SweepFeature::placed_path`].
struct PlacedPath {
    /// The path, begun where the profile lies on it or at its end nearest to the profile.
    path: SweepPath,
    /// Per segment the name of its entity.
    entities: Vec<Name>,
    /// The crossing of the path with the plane of the profile where the profile lies between its ends; none for the
    /// start of the path.
    crossing: Option<(usize, f64)>,
}

/// The tool of `profile` along the open `path` from the plane `frame` as the union of its two halves (see step 8 of
/// [`SweepFeature::regenerate`]).
///
/// # Errors
/// Those of [`swept_tool`] for a half, those of the boolean.
///
/// # Cost
/// Two sweeps and their union, a further sweep per segment where a half runs through itself.
fn united_halves(
    ctx: &mut Regeneration<'_>,
    profile: &SketchProfile,
    frame: &Frame,
    path: &SweepPath,
    names: &[Name],
) -> Result<Tool, FeatureError> {
    let halves = path.halves().unwrap_or_else(|e| impossible(OperationError::Sweep(e)));
    let mut bodies = Vec::with_capacity(halves.len());
    for half in &halves {
        let names: Vec<Name> = half.segments.iter().map(|&k| names[k].clone()).collect();
        let place = frame.to_world().then(&half.place);
        let plane = Plane::new(frame.transformed(&half.place));
        bodies.push(swept_clear(ctx, profile, &place, plane, &half.path, &names)?.body);
    }
    united(ctx, profile, &bodies)
}

/// The sweep of `profile` along `path`, or, where two of its segments run through each other, the union of the pieces
/// of the path that replaces it, with a warning (see step 7 of [`SweepFeature::regenerate`]); `place` carries the
/// profile from the sketch to the start of the path in `plane`, `names` are the names of the segments.
///
/// # Errors
/// Those of [`swept_tool`], with [`SweepError::MeetsItself`] for a single segment that meets itself; those of
/// [`united_pieces`].
///
/// # Cost
/// The sweep, the check of the faces of the tool for a path of several segments, [`united_pieces`] if it crosses
/// itself.
fn swept_clear(
    ctx: &mut Regeneration<'_>,
    profile: &SketchProfile,
    place: &Transform,
    plane: Plane,
    path: &SweepPath,
    names: &[Name],
) -> Result<Tool, FeatureError> {
    let motion = ToolMotion::Path(path, names);
    match swept_tool(ctx, profile, place, plane, motion, SideFaces::Merged) {
        Ok(tool) if path.chain.pieces().len() == 1 || !ctx.state().world().body(tool.body).crosses_itself() => {
            return Ok(tool);
        }
        Ok(tool) => ctx.state_mut().world_mut().remove_body(tool.body),
        Err(FeatureError::Operation(failure)) if is_between_segments(&failure.error) => {}
        Err(error) => return Err(error),
    }
    ctx.warn(FeatureWarning::SweepSelfIntersecting {
        regions: profile.sources.clone(),
    });
    united_pieces(ctx, profile, place, plane, path, names)
}

/// Whether a sweep failed because two different segments of its path bring the profile through itself, which its pieces
/// replace.
fn is_between_segments(error: &OperationError) -> bool {
    matches!(error, OperationError::Sweep(SweepError::MeetsItself(segment, other)) if segment != other)
}

/// The tool of `profile` along `path` as the union of the pieces of the path (see step 7 of
/// [`SweepFeature::regenerate`]); `place` and `plane` as for the whole sweep.
///
/// # Errors
/// Those of [`swept_tool`] for a piece, those of the boolean.
///
/// # Cost
/// A sweep per piece and their union.
fn united_pieces(
    ctx: &mut Regeneration<'_>,
    profile: &SketchProfile,
    place: &Transform,
    plane: Plane,
    path: &SweepPath,
    names: &[Name],
) -> Result<Tool, FeatureError> {
    let pieces = path.pieces().unwrap_or_else(|e| impossible(OperationError::Sweep(e)));
    let mut bodies = Vec::with_capacity(pieces.len());
    for piece in &pieces {
        let names: Vec<Name> = piece.segments.iter().map(|&k| names[k].clone()).collect();
        let on_piece = Plane::new(plane.frame().transformed(&piece.place));
        let motion = ToolMotion::Path(&piece.path, &names);
        let place = place.then(&piece.place);
        bodies.push(swept_tool(ctx, profile, &place, on_piece, motion, SideFaces::Merged)?.body);
    }
    united(ctx, profile, &bodies)
}

/// The tool of `profile` as the union of `bodies`, which meet in one body.
///
/// # Errors
/// Those of the boolean.
///
/// # Cost
/// The boolean of the bodies.
fn united(ctx: &mut Regeneration<'_>, profile: &SketchProfile, bodies: &[BodyId]) -> Result<Tool, FeatureError> {
    let united = ctx.boolean(bodies[0], &bodies[1..], BoolOp::Unite)?;
    let body = united.bodies[0];
    Ok(Tool {
        body,
        marker: marker(ctx, body, &profile.sources),
        regions: profile.sources.clone(),
    })
}

/// The path `path` in space, by the transform `place` from its coordinates, with the spines of its segments
/// ([`SweepPath::new`]), each segment carried by the direction of its own (the normal of its plane, the axis of a
/// helix) or, a curve in space without one, by the direction `chosen` in space or else the frame that does not turn
/// about the path, twisted by the whole angle `twist` over its length; a closed path on top of the least twist that
/// brings the profile back unturned by its frames, where it takes a twist ([`SweepPath::frames_closed`]), so that it
/// closes where `twist` makes whole turns.
///
/// # Errors
/// Those of [`SweepPath::new`] and [`SweepPath::frames_closed`]: a segment that is no motion of the profile;
/// [`SweepError::UnsupportedPath`] for a segment whose length does not converge.
fn swept_path(path: &SketchPath, place: &Transform, twist: f64, chosen: Option<Vec3>) -> Result<SweepPath, SweepError> {
    let directions = path
        .directions
        .iter()
        .map(|n| n.map(|n| place.apply_vector(n)).or(chosen))
        .collect();
    let swept = SweepPath::new(path.chain.transformed(place), directions, 0.0)?;
    let mut length = 0.0;
    for (segment, piece) in (0..).zip(swept.chain.pieces()) {
        length += piece.length().map_err(|_| SweepError::UnsupportedPath(segment))?;
    }
    SweepPath {
        twist: twist / length,
        ..swept
    }
    .frames_closed()
}

/// Whether a closed Sweep path and the outer boundary of a failed profile use exactly the same entities.
/// A split entity can supply several segments. A coincident entity counts if it is the one picked for the path.
///
/// # Cost
/// Only after a failed Sweep. For p entities and s segment sources, O((p + s) log p) time and O(p) storage.
fn path_bounds_profile(profile: &SketchProfile, names: &[Name]) -> bool {
    let mut path: Vec<_> = names.iter().map(|name| (name, false)).collect();
    path.sort_unstable_by_key(|&(name, _)| name);
    path.dedup_by_key(|(name, _)| *name);
    for segment in &profile.loops[0].segments {
        let mut on_path = false;
        for entity in segment.entities() {
            if let Ok(index) = path.binary_search_by_key(&entity, |&(name, _)| name) {
                path[index].1 = true;
                on_path = true;
            }
        }
        if !on_path {
            return false;
        }
    }
    path.into_iter().all(|(_, matched)| matched)
}

/// The box of the loops of `profiles`, in the coordinates of their sketch.
///
/// # Cost
/// A box per segment.
fn loops_box(profiles: &[SketchProfile]) -> Box3 {
    profiles
        .iter()
        .flat_map(|p| &p.loops)
        .flat_map(|l| &l.segments)
        .fold(Box3::empty(), |bounds, s| bounds.union(&s.bounding_box()))
}

/// The box of `contours`, in the coordinates of their sketch.
///
/// # Cost
/// A box per segment.
fn contours_box(contours: &[SketchContour]) -> Box3 {
    contours
        .iter()
        .fold(Box3::empty(), |bounds, c| bounds.union(&c.bounding_box()))
}

/// Where the profile in the plane `frame`, with the box `bounds` in the coordinates of its sketch, lies on `path`, whose
/// segments are the entities `names`: the segment and the parameter of the crossing of the path with the plane nearest
/// to the profile (see step 4 of [`SweepFeature::regenerate`]), or None for the start of the path if it lies in the
/// plane and no crossing is nearer to the profile by more than the linear resolution. A path that starts in the plane
/// may cross it again nearer to the profile (a circle crosses a plane through its centre twice, and its start has no
/// meaning; an open path may start in the plane away from the profile and run through it at the profile): the crossing
/// wins then, because the motion of a twist or of a curve that is no arc carries a profile only where it lies on the
/// path.
///
/// # Returns
/// None if the path does not reach the plane, otherwise where the profile lies on it.
///
/// # Errors
/// [`ParameterError::PierceFailed`] with the first segment whose crossings with the plane cannot be found, by its name
/// in `names`: one that is no line and no conic, which cross a plane in closed form.
///
/// # Cost
/// O(segments of the path) for lines and conics, an intersection of the curve with the plane per other segment.
fn crossing_of_profile(
    path: &SweepPath,
    names: &[Name],
    frame: &Frame,
    bounds: &Box3,
) -> Result<Option<Option<(usize, f64)>>, ParameterError> {
    let start = path.chain.pieces()[0].start();
    let height = (start - frame.origin()).dot(frame.z()).abs();
    // A distance is not negative: within the linear resolution the path starts on the plane of the profile.
    let in_plane = match classify(height, LINEAR_RESOLUTION) {
        Comparison::Less | Comparison::Within => true,
        Comparison::Greater => false,
    };
    let centre = frame.to_world().apply_point(bounds.center());
    let mut nearest: Option<(usize, f64, f64)> = None;
    for (k, s) in path.chain.pieces().iter().enumerate() {
        let crossings = s
            .curve
            .plane_crossings(s.t0, s.t1, frame, LINEAR_RESOLUTION)
            .map_err(|error| ParameterError::PierceFailed {
                edge: names[k].clone(),
                near: error.near(),
            })?;
        for t in crossings {
            let distance = s.curve.eval(t).dist(centre);
            let nearer = nearest.is_none_or(|(.., best)| {
                compare_exact(
                    distance,
                    best,
                    "the nearest of the crossings of the path: a tie keeps the first, and either lies as near",
                ) == Ordering::Less
            });
            if nearer {
                nearest = Some((k, t, distance));
            }
        }
    }
    if in_plane {
        let nearer = nearest.is_some_and(|(.., best)| {
            match compare_with_tolerance(best, start.dist(centre), LINEAR_RESOLUTION) {
                Comparison::Less => true,
                Comparison::Within | Comparison::Greater => false,
            }
        });
        return Ok(Some(nearest.filter(|_| nearer).map(|(segment, t, _)| (segment, t))));
    }
    Ok(nearest.map(|(segment, t, _)| Some((segment, t))))
}

/// The path `path` in the coordinates of its sketch, carried into space by `place`, begun at its end nearest to the
/// profile in the plane `frame` with the box `bounds` in the coordinates of its sketch (the middle of the box): an open
/// path reversed if its last end lies nearer by more than the linear resolution, a closed one begun at its point
/// between two entities nearest to the profile (the first of equally near ones); a closed path of one entity stays as
/// it is. For a path that does not reach the plane of the profile (see step 4 of [`SweepFeature::regenerate`]).
///
/// # Cost
/// O(segments of the path).
fn nearest_end_first(path: SketchPath, place: &Transform, frame: &Frame, bounds: &Box3) -> SketchPath {
    let centre = frame.to_world().apply_point(bounds.center());
    let distance = |i: usize| place.apply_point(path.corners[i]).dist(centre);
    if path.chain.is_closed() {
        let nearest = (1..path.corners.len()).fold(None, |best: Option<usize>, i| {
            let first = best.unwrap_or(0);
            match compare_with_tolerance(distance(i), distance(first), LINEAR_RESOLUTION) {
                Comparison::Less => Some(i),
                Comparison::Within | Comparison::Greater => Some(first),
            }
        });
        return match nearest {
            Some(corner) if corner > 0 => path.starting_at(corner),
            Some(_) | None => path,
        };
    }
    let last = path.corners.len() - 1;
    // Within the linear resolution both ends lie as near, and the path keeps its direction.
    match compare_with_tolerance(distance(last), distance(0), LINEAR_RESOLUTION) {
        Comparison::Less => path.reversed(),
        Comparison::Within | Comparison::Greater => path,
    }
}

/// The rigid motion that carries profiles at `crossing` ([`crossing_of_profile`]) to the start of `path`, so that
/// sweeping them along the path takes them through their plane: the identity if the path starts there, otherwise the
/// way back from the crossing.
///
/// # Errors
/// Those of [`SweepPath::place_at`]: a segment before the crossing that is no motion of the profile, or a joint before
/// it that cannot be mitred, which a path in space (of a 3D sketch) can hold.
///
/// # Cost
/// O(segments of the path).
fn start_of_profile(path: &SweepPath, crossing: Option<(usize, f64)>) -> Result<Transform, SweepError> {
    let Some((segment, t)) = crossing else {
        return Ok(Transform::IDENTITY);
    };
    path.place_at(segment, t).map(|place| place.inverse())
}
