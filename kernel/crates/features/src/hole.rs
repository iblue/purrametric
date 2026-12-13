//! The hole feature: holes at points of sketches, per point (an instance) a tool turned about the axis from a
//! half-section (bore, counterbore or countersink, drill point), all tools subtracted from the bodies of the scope in
//! one boolean per body.
//!
//! The half-section is no sketch: its faces get roles instead (`Bore`, `Counterbore`, `Shoulder`, `Countersink`,
//! `Entry`, `Tip`, `Start`, `End`), each with the points of its instance as sources, so that instances differ by their
//! points. The axis is the normal of the sketch of the point, which exists also where the point lies on no face.

use std::cmp::Ordering;
use std::f64::consts::{PI, TAU};

use pm_errors::{Bug, BugKind};
use pm_expression::NumberKind;
use pm_face_algorithms::prelude::*;
use pm_face_algorithms::{Containment3, FaceIndex, LineCrossing, LineCrossingError, Passage};
use pm_geometry::{Curve, Frame, Line, Plane};
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box3, Comparison, LINEAR_RESOLUTION, MAX_LOCAL_TOL, Range, Transform, Vec2, Vec3, classify,
    compare_exact, compare_with_tolerance, tan,
};
use pm_operations::{ProfileLoop, ProfileSegment, SweepCell, SweepEnd};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, Direction, FaceId, World};
use pm_trace::Module;

use crate::copies::Creator;
use crate::error::{FeatureError, HoleMeasure, OperationError, OperationFailure, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::parameter::{FeatureParameter, NumberSlot, ParameterGeometry, ParameterLocation};
use crate::reference::{Located, Need, ReferenceError};
use crate::regeneration::Regeneration;
use crate::thread::{Thread, ThreadEntry, ThreadExtent, ThreadPlacement, positive};
use crate::tool::{EdgeNames, SideFaces, THROUGH_ALL_MARGIN, Tool, ToolMotion, ToolOperation, bodies_box, swept_body};

/// The full angle of the point of the usual twist drill (DIN 1412), in rad: 118°. The default of
/// [`HoleShape::tip_angle`]; it depends on nothing in the kernel, only on the tool that drills the hole.
pub const STANDARD_DRILL_POINT_ANGLE: f64 = 118.0 * PI / 180.0;

/// The shape of a hole, the same at every instance.
#[derive(Clone, Debug, PartialEq)]
pub struct HoleShape {
    /// The diameter of the bore, in mm, above 0.
    pub diameter: f64,
    /// What widens the hole at its start.
    pub head: HoleHead,
    /// The full angle of the drill point at the bottom of a blind hole, in rad, in (0, π]; usually
    /// [`STANDARD_DRILL_POINT_ANGLE`]. The point of a bore of radius r reaches r / tan(angle / 2) beyond the depth; where
    /// that is no longer than the linear resolution, at a half turn, the bottom is flat ([`HoleFeature::regenerate`],
    /// step 6).
    pub tip_angle: f64,
}

/// What widens a hole at its start.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum HoleHead {
    /// Nothing: the bore starts at the start.
    Plain,
    /// A wider cylinder at the start, with a flat shoulder down to the bore.
    Counterbore {
        /// Its diameter, in mm, larger than the bore.
        diameter: f64,
        /// Its depth from the start to the shoulder, in mm, less than a blind hole.
        depth: f64,
    },
    /// A cone at the start, from its diameter down to the bore.
    Countersink {
        /// Its diameter at the start, in mm, larger than the bore.
        diameter: f64,
        /// Its full angle, in rad, in (0, π).
        angle: f64,
    },
}

/// Where the holes start.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum HoleStart {
    /// Where the axis, coming from behind, first enters a body of the scope.
    Part,
    /// At the point, in the plane of its sketch; what lies behind the plane stays.
    Sketch,
}

/// Where the holes end.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum HoleEnd {
    /// At this depth from the start to the shoulder, in mm, above 0; the drill point lies beyond.
    Blind(f64),
    /// Through every body of the scope the axis reaches.
    ThroughAll,
}

/// Holes at points of sketches.
///
/// Measures are finished numbers in mm and rad: expressions are evaluated by the application before it regenerates
/// the feature.
///
/// A hole always removes material: the scope stands in the feature, and its operation is the removal from it
/// ([`HoleFeature::tool_operation`]).
///
/// Invariant: at least one location. Established by [`HoleFeature::new`].
#[derive(Clone, Debug, PartialEq)]
pub struct HoleFeature {
    header: FeatureHeader,
    locations: Vec<Reference>,
    shape: HoleShape,
    start: HoleStart,
    end: HoleEnd,
    flip: bool,
    scope: Vec<Reference>,
    thread: Option<Thread>,
}

/// One hole: where its axis lies and the points it stands at.
#[derive(Clone, Debug)]
struct Instance {
    /// The names of its points, sorted; several if points of the locations coincide.
    sources: Vec<Name>,
    /// The point, in space.
    point: Vec3,
    /// The direction of the axis, a unit vector.
    direction: Vec3,
    /// A unit vector perpendicular to the axis, which spans the plane of the half-section with it: the x axis of the
    /// sketch of the first point.
    radial: Vec3,
}

/// Where along the axis of an instance its tool starts and how far the bodies of the scope reach, as parameters of
/// the line from its point along its direction.
#[derive(Clone, Copy, Debug)]
struct Reach {
    /// The start of the hole.
    start: f64,
    /// The back of its tool, at most the start: the start itself, or behind it where the tool runs on from the start
    /// to clear a slanted or curved face there.
    back: f64,
    /// The far side of the box of the scope.
    far: f64,
}

impl HoleFeature {
    /// Holes named `name` (e.g. Hole 1), not suppressed: at every point `locations` resolve to (points of sketches,
    /// each resolved with [`Need::Many`]), into the bodies `scope` resolves to. The axis of a hole runs against the
    /// normal of the sketch of its point (into the material of a part the sketch lies on), along it with `flip`.
    ///
    /// # Preconditions
    /// At least one location. Every measure is finite; this is checked when the feature regenerates, so that a
    /// violation is a bug caught at the boundary of the feature.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        name: Name,
        locations: Vec<Reference>,
        shape: HoleShape,
        start: HoleStart,
        end: HoleEnd,
        flip: bool,
        scope: Vec<Reference>,
        thread: Option<Thread>,
    ) -> HoleFeature {
        assert!(!locations.is_empty(), "a hole feature stands at at least one point");
        HoleFeature {
            header: FeatureHeader::new(name),
            locations,
            shape,
            start,
            end,
            flip,
            scope,
            thread,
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

    /// The numbers the holes have as they are, to read or write, in this order: the diameter of the bore, the depth of
    /// a blind hole, the diameter of the head with the depth of a counterbore or the angle of a countersink, the angle
    /// of the drill point; of a thread its major diameter, its pitch, its depth if it does not run the full length and
    /// the engagement its table names, a share.
    pub(crate) fn numbers(&mut self) -> Vec<(FeatureParameter, NumberSlot<'_>)> {
        let HoleFeature { shape, end, thread, .. } = self;
        let HoleShape {
            diameter,
            head,
            tip_angle,
        } = shape;
        let mut numbers = vec![(FeatureParameter::HoleDiameter, NumberSlot::length(diameter))];
        if let HoleEnd::Blind(depth) = end {
            numbers.push((FeatureParameter::HoleDepth, NumberSlot::length(depth)));
        }
        match head {
            HoleHead::Plain => {}
            HoleHead::Counterbore { diameter, depth } => {
                numbers.push((FeatureParameter::HeadDiameter, NumberSlot::length(diameter)));
                numbers.push((FeatureParameter::HeadDepth, NumberSlot::length(depth)));
            }
            HoleHead::Countersink { diameter, angle } => {
                numbers.push((FeatureParameter::HeadDiameter, NumberSlot::length(diameter)));
                numbers.push((FeatureParameter::HeadAngle, NumberSlot::angle(angle)));
            }
        }
        numbers.push((FeatureParameter::TipAngle, NumberSlot::angle(tip_angle)));
        if let Some(Thread {
            major_diameter,
            pitch,
            extent,
            designation,
        }) = thread
        {
            numbers.push((FeatureParameter::ThreadDiameter, NumberSlot::length(major_diameter)));
            numbers.push((FeatureParameter::ThreadPitch, NumberSlot::length(pitch)));
            if let ThreadExtent::Depth(depth) = extent {
                numbers.push((FeatureParameter::ThreadDepth, NumberSlot::length(depth)));
            }
            if let Some(engagement) = designation.as_mut().and_then(|d| d.engagement.as_mut()) {
                numbers.push((
                    FeatureParameter::Engagement,
                    NumberSlot::Real(NumberKind::Percent, engagement),
                ));
            }
        }
        numbers
    }

    /// Takes the holes into a mirror image: their sketches lie mirrored with the opposite normal, so the side they
    /// are drilled to is swapped to keep its place relative to the points.
    pub(crate) fn reflect(&mut self) {
        self.flip = !self.flip;
    }

    /// The references to the points, each resolved with [`Need::Many`].
    pub fn locations(&self) -> &[Reference] {
        &self.locations
    }

    /// The shape of every hole.
    pub fn shape(&self) -> &HoleShape {
        &self.shape
    }

    /// Where the holes start.
    pub fn start(&self) -> HoleStart {
        self.start
    }

    /// Where the holes end.
    pub fn end(&self) -> HoleEnd {
        self.end
    }

    /// True if the holes run along the normal of their sketches instead of against it.
    pub fn flip(&self) -> bool {
        self.flip
    }

    /// The references to the bodies the holes are cut into.
    pub fn scope(&self) -> &[Reference] {
        &self.scope
    }

    /// The thread of every hole, if the holes are tapped.
    pub fn thread(&self) -> Option<&Thread> {
        self.thread.as_ref()
    }

    /// The references in this order: the locations, then the scope.
    pub fn references(&self) -> Vec<&Reference> {
        self.locations.iter().chain(&self.scope).collect()
    }

    /// What the holes do with their tools, the removal from the bodies of the scope, and the index of the first
    /// reference of the scope among [`HoleFeature::references`].
    pub(crate) fn tool_operation(&self) -> (ToolOperation, usize) {
        (ToolOperation::Remove(self.scope.clone()), self.locations.len())
    }

    /// Replaces reference number `index` in the order of [`HoleFeature::references`], when it is refreshed.
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub fn set_reference(&mut self, index: usize, reference: Reference) {
        let slot = self
            .locations
            .iter_mut()
            .chain(&mut self.scope)
            .nth(index)
            .expect("the index of a reference is below their number");
        *slot = reference;
    }

    /// Regenerates the holes:
    ///
    /// 1. **Parameters** ([`HoleFeature::check`]).
    /// 2. **Scope:** every reference resolved with [`Need::Many`] to bodies, double hits removed, ordered by name,
    ///    every body a solid.
    /// 3. **Instances:** every location resolved with [`Need::Many`] to points of sketches, double names removed; per
    ///    point the axis from the point against the z axis of the frame of its sketch (along it with `flip`). Points
    ///    that coincide within the linear resolution with the same direction are one instance with all of them as
    ///    sources, as a cap has all the regions of its profile. The instances are ordered by their names, since the
    ///    result of the boolean depends on the order of the tools within the tolerance.
    /// 4. **Reach:** per instance the range [near, far] of the box of the scope along its axis. A hole through all
    ///    whose scope lies behind its start makes no tool.
    /// 5. **Start:** `Sketch` at the point. `Part` at the point if it lies on or in the material of the scope,
    ///    otherwise at the first entry ahead, at the point if the axis meets nothing ahead ([`part_start`]), from the
    ///    point in body and the crossings of the line over [near − m, far + m]
    ///    ([`FaceAlgorithmsBodyRef::line_crossings`], m = [`THROUGH_ALL_MARGIN`]), with an index of the faces per
    ///    body built once for all instances.
    /// 6. **Half-section** per instance, in the plane through the axis spanned with the x axis of the sketch, a
    ///    coordinates along the axis from the start and r from the axis, counterclockwise: along the axis from the
    ///    back to the bottom; the drill point (`Tip`) of a blind hole up to the bore at its depth (a flat disc across
    ///    the axis at the depth where the point is no longer than the linear resolution), or the cap behind
    ///    the scope (`End`) of a hole through all at far + m; the bore (`Bore`) back to the head; a counterbore as its
    ///    shoulder (`Shoulder`) and its cylinder (`Counterbore`), a countersink as its cone (`Countersink`) up to its
    ///    diameter at the start and, where the tool runs back behind the start, the cylinder in front of it (`Entry`); the cap at the back
    ///    (`Start`). Starting at the part, the back lies at near − m and the first face runs on from the start to it,
    ///    so that the tool clears a slanted or curved face at the start and no face of the tool lies on the face of
    ///    the body; from the sketch the back lies at the start and what lies behind the sketch stays. The extension
    ///    is one segment with the first face: two segments on one surface would be merged into one face with both
    ///    names.
    /// 7. **Tools:** each half-section turned about the axis by a full turn ([`swept_body`]), its faces named by their
    ///    roles with the points of the instance as sources; the segment on the axis gives no face.
    /// 8. **Result:** per body of the scope one subtraction of all tools.
    /// 9. **Thread:** with a thread, its entry in the state ([`ThreadEntry`]): the faces in the role `Bore`, and per
    ///    instance that makes a tool its points, its axis from the start and the x axis of its sketch.
    ///
    /// # Errors
    /// Those of [`HoleFeature::check`]; [`FeatureError::Reference`] for a location or a body of the scope;
    /// [`ParameterError::EmptyScope`]; [`ParameterError::NotSolid`]; [`ParameterError::HoleStartUndecided`]; [`ParameterError::HeadTooDeep`] for a head deeper than a hole through
    /// all is long; [`FeatureError::Operation`] with [`OperationKind::LineCrossings`] where the axis runs in a surface
    /// ahead of a point in front of the material or cannot be intersected with one, or with the error of the
    /// revolution or a boolean; [`ParameterError::NothingRemoved`] if no tool shares volume with a body of the scope,
    /// also if no instance makes a tool.
    ///
    /// # Cost
    /// Per instance a half-section of at most six segments and a tool of at most five faces; the box of the scope and,
    /// starting at the part, an index per body of the scope once, and per instance and body the crossings of a line; O(points²) to find the
    /// points that coincide; per body of the scope one boolean with all tools, which processes the tools whose boxes
    /// lie apart in one step.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        self.check().map_err(FeatureError::Parameter)?;
        let (operation, first) = self.tool_operation();
        let targets = operation.resolve_scope(ctx, first)?;
        let instances = self.instances(ctx)?;
        let indices = self.indices(ctx, &targets);
        let reach_box = bodies_box(ctx.input(), &targets, &Transform::IDENTITY);
        let mut tools = Vec::with_capacity(instances.len());
        let mut placements = Vec::new();
        for instance in &instances {
            let Some(reach) = self.reach(ctx, &targets, &reach_box, &indices, instance)? else {
                continue;
            };
            let loops = [self.half_section(ctx, instance, reach)?];
            let creator = ctx.creator().clone();
            let sources = instance.sources.clone();
            let name = move |world: &World, cell| cell_name(&creator, &sources, world, cell);
            let axis = Line::new(instance.point + instance.direction * reach.start, instance.direction);
            let plane = section_plane(instance, &axis);
            placements.push(ThreadPlacement {
                sources: instance.sources.clone(),
                axis,
                radial: instance.radial,
            });
            let start = ctx.created(Token::Start, instance.sources.clone());
            let body = swept_body(
                ctx,
                &loops,
                plane,
                ToolMotion::Revolve(&axis, TAU),
                start.clone(),
                name,
                SideFaces::Merged,
                EdgeNames::Edges,
            )?;
            tools.push(Tool {
                body,
                marker: start,
                regions: instance.sources.clone(),
            });
        }
        operation.apply(ctx, &targets, &tools)?;
        if let Some(thread) = &self.thread {
            let creator = ctx.creator().clone();
            ctx.state_mut().push_thread(ThreadEntry {
                creator,
                role: Token::Bore,
                thread: thread.clone(),
                placements,
            });
        }
        Ok(())
    }

    /// Whether the measures fit together, whatever the model: every measure above 0; the angle of a countersink below
    /// a half turn, that of the drill point at most a half turn (a flat bottom); a head wider than the bore and, in a blind hole, less deep than it
    /// (within the linear resolution, so that a shoulder and a bore remain); a thread valid for itself
    /// ([`Thread::check`]), wider than the bore and in a blind hole not deeper than it.
    ///
    /// # Errors
    /// [`ParameterError::HoleMeasureNotPositive`], [`ParameterError::HoleAngleAboveHalfTurn`],
    /// [`ParameterError::HoleAngleNotBelowHalfTurn`], [`ParameterError::HeadNotWiderThanBore`], [`ParameterError::HeadTooDeep`],
    /// [`ParameterError::ThreadNotWiderThanBore`], [`ParameterError::ThreadTooDeep`]; the first that applies.
    pub fn check(&self) -> Result<(), ParameterError> {
        let shape = &self.shape;
        positive(HoleMeasure::Diameter, shape.diameter)?;
        let depth = match self.end {
            HoleEnd::Blind(depth) => {
                positive(HoleMeasure::Depth, depth)?;
                Some(depth)
            }
            HoleEnd::ThroughAll => None,
        };
        positive(HoleMeasure::TipAngle, shape.tip_angle)?;
        not_above_half_turn(HoleMeasure::TipAngle, shape.tip_angle)?;
        match shape.head {
            HoleHead::Plain => {}
            HoleHead::Counterbore { diameter, depth: head } => {
                positive(HoleMeasure::HeadDiameter, diameter)?;
                positive(HoleMeasure::HeadDepth, head)?;
                wider_than_bore(diameter, shape.diameter)?;
                if let Some(depth) = depth {
                    shallower(head, depth)?;
                }
            }
            HoleHead::Countersink { diameter, angle } => {
                positive(HoleMeasure::HeadDiameter, diameter)?;
                positive(HoleMeasure::HeadAngle, angle)?;
                below_half_turn(HoleMeasure::HeadAngle, angle)?;
                wider_than_bore(diameter, shape.diameter)?;
                if let Some(depth) = depth {
                    shallower(countersink_depth(diameter, shape.diameter, angle), depth)?;
                }
            }
        }
        if let Some(thread) = &self.thread {
            thread.check()?;
            match compare_with_tolerance(thread.major_diameter / 2.0, shape.diameter / 2.0, LINEAR_RESOLUTION) {
                Comparison::Greater => {}
                Comparison::Within | Comparison::Less => {
                    return Err(ParameterError::ThreadNotWiderThanBore {
                        major: thread.major_diameter,
                        bore: shape.diameter,
                    });
                }
            }
            if let (ThreadExtent::Depth(thread), Some(depth)) = (thread.extent, depth) {
                let deeper = compare_exact(
                    thread,
                    depth,
                    "two depths as the user gave them, checked against the rule of the parameters: a thread as deep \
                     as the hole runs to its shoulder",
                ) == Ordering::Greater;
                if deeper {
                    return Err(ParameterError::ThreadTooDeep { thread, depth });
                }
            }
        }
        Ok(())
    }

    /// Where the measures lie in `ctx`'s input ([`crate::Feature::parameter_locations`]), at the first instance in the
    /// order of the names of its points that makes a tool (none if no instance does), from the start of step 5 of [`HoleFeature::regenerate`]: the depth of a
    /// blind hole ([`FeatureParameter::HoleDepth`]) and of a counterbore ([`FeatureParameter::HeadDepth`]) along the
    /// axis from the start; the diameters of the bore ([`FeatureParameter::HoleDiameter`]) and of a head
    /// ([`FeatureParameter::HeadDiameter`]) from the axis at the start along the x axis of the sketch, at half the
    /// rate, so that the point lies on the radius. The angles of a countersink and of the drill point have no mark:
    /// the drill point is a measure of the tool, not of the design.
    ///
    /// # Errors
    /// Those of resolving the scope and the locations; starting at the part, those of finding the start.
    ///
    /// # Cost
    /// The resolution of the references and, starting at the part, the crossings of one line per body of the scope.
    pub fn parameter_locations(&self, ctx: &mut Regeneration<'_>) -> Result<Vec<ParameterLocation>, FeatureError> {
        let (operation, first) = self.tool_operation();
        let targets = operation.resolve_scope(ctx, first)?;
        let instances = self.instances(ctx)?;
        let indices = self.indices(ctx, &targets);
        let reach_box = bodies_box(ctx.input(), &targets, &Transform::IDENTITY);
        let mut reached = None;
        for instance in &instances {
            if let Some(reach) = self.reach(ctx, &targets, &reach_box, &indices, instance)? {
                reached = Some((instance, reach));
                break;
            }
        }
        let Some((instance, reach)) = reached else {
            return Ok(Vec::new());
        };
        let start = instance.point + instance.direction * reach.start;
        let along = |parameter| ParameterLocation {
            parameter,
            geometry: ParameterGeometry::linear(start, instance.direction, 1.0),
        };
        let across = |parameter| ParameterLocation {
            parameter,
            geometry: ParameterGeometry::linear(start, instance.radial, 0.5),
        };
        let mut locations = vec![across(FeatureParameter::HoleDiameter)];
        if let HoleEnd::Blind(_) = self.end {
            locations.push(along(FeatureParameter::HoleDepth));
        }
        match self.shape.head {
            HoleHead::Plain => {}
            HoleHead::Counterbore { .. } => {
                locations.push(across(FeatureParameter::HeadDiameter));
                locations.push(along(FeatureParameter::HeadDepth));
            }
            HoleHead::Countersink { .. } => locations.push(across(FeatureParameter::HeadDiameter)),
        }
        Ok(locations)
    }

    /// The instances of step 3 of [`HoleFeature::regenerate`].
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for a location that does not resolve or names no point of a sketch, with
    /// [`ReferenceError::WrongKind`] for a point of a Surface Sketch.
    fn instances(&self, ctx: &mut Regeneration<'_>) -> Result<Vec<Instance>, FeatureError> {
        let mut points: Vec<Instance> = Vec::new();
        for index in 0..self.locations.len() {
            for hit in ctx.resolve(index, EntityKind::SketchPoint, Need::Many)?.hits {
                let Located::SketchPoint(sketch, _) = hit else {
                    panic!("a reference to a point of a sketch resolves to points of sketches");
                };
                let name = ctx.input().name_of(hit);
                if points.iter().any(|p| p.sources[0] == name) {
                    continue;
                }
                // The hole goes along the normal of the sketch: a Surface Sketch has none.
                if ctx.input().on_faces(hit) {
                    return Err(FeatureError::Reference(index, ReferenceError::WrongKind));
                }
                let frame = *ctx.input().sketch_at(sketch).sketch.frame();
                points.push(Instance {
                    sources: vec![name],
                    point: ctx
                        .input()
                        .point_of(hit)?
                        .expect("a point of a sketch has a place in space"),
                    direction: if self.flip { frame.z() } else { -frame.z() },
                    radial: frame.x(),
                });
            }
        }
        points.sort_by(|a, b| a.sources.cmp(&b.sources));
        let mut instances: Vec<Instance> = Vec::with_capacity(points.len());
        for point in points {
            // Points of sketches have no tolerance of their own: the same place within the linear resolution, and
            // unit directions within the angular resolution.
            let same = instances.iter_mut().find(|i| {
                i.point.coincides(point.point, LINEAR_RESOLUTION)
                    && i.direction
                        .is_same_direction_within(point.direction, 1.0, ANGULAR_RESOLUTION)
            });
            match same {
                Some(instance) => instance.sources.extend(point.sources),
                None => instances.push(point),
            }
        }
        Ok(instances)
    }

    /// Per body of the scope the index of its faces, built once for all instances; empty for holes that start at the
    /// sketch, which ask no crossings.
    fn indices(&self, ctx: &Regeneration<'_>, targets: &[BodyId]) -> Vec<FaceIndex> {
        match self.start {
            HoleStart::Sketch => Vec::new(),
            HoleStart::Part => targets
                .iter()
                .map(|&b| FaceIndex::new(ctx.input().world().body(b)))
                .collect(),
        }
    }

    /// Steps 4 and 5 of [`HoleFeature::regenerate`] for `instance`, `reach_box` the box of the bodies of the scope;
    /// none for a hole through all whose scope lies behind its start (within [`MAX_LOCAL_TOL`], which bounds how far
    /// the box of a body flush with the start sticks out of it), which makes no tool.
    ///
    /// # Errors
    /// Those of [`part_start`].
    fn reach(
        &self,
        ctx: &Regeneration<'_>,
        targets: &[BodyId],
        reach_box: &Box3,
        indices: &[FaceIndex],
        instance: &Instance,
    ) -> Result<Option<Reach>, FeatureError> {
        let offset = instance.point.dot(instance.direction);
        let (lo, hi) = reach_box.extent_along(instance.direction);
        let (near, far) = (lo - offset, hi - offset);
        let (start, back) = match self.start {
            HoleStart::Sketch => (0.0, 0.0),
            HoleStart::Part => {
                let line = Line::new(instance.point, instance.direction);
                let range = Range::new(near - THROUGH_ALL_MARGIN, far + THROUGH_ALL_MARGIN);
                part_start(ctx, targets, indices, &line, range, instance)?
            }
        };
        if self.end == HoleEnd::ThroughAll && classify(far - start, MAX_LOCAL_TOL) != Comparison::Greater {
            return Ok(None);
        }
        Ok(Some(Reach { start, back, far }))
    }

    /// The half-section of step 6 of [`HoleFeature::regenerate`] for `instance`, a loop of line segments in space,
    /// each named by the face it turns into.
    ///
    /// # Errors
    /// [`ParameterError::HeadTooDeep`] for a head as deep as a hole through all is long, or deeper.
    fn half_section(
        &self,
        ctx: &Regeneration<'_>,
        instance: &Instance,
        reach: Reach,
    ) -> Result<ProfileLoop, FeatureError> {
        let role = |token| ctx.created(token, instance.sources.clone());
        let r = self.shape.diameter / 2.0;
        // A tool that runs back by no more than the linear resolution runs back not at all: no segment of the
        // half-section shorter than that.
        let back = match classify(reach.back - reach.start, LINEAR_RESOLUTION) {
            Comparison::Less => Some(reach.back - reach.start),
            Comparison::Within | Comparison::Greater => None,
        };
        let runs_back = back.is_some();
        let back = back.unwrap_or(0.0);
        // The bottom of the bore: (a, r) of its end at the far side, and the corner on the axis below it.
        let (bottom, bottom_role, depth) = match self.end {
            HoleEnd::Blind(depth) => (depth + point_length(r, self.shape.tip_angle), Token::Tip, depth),
            HoleEnd::ThroughAll => {
                let end = reach.far + THROUGH_ALL_MARGIN - reach.start;
                (end, Token::End, end)
            }
        };
        // Counterclockwise in (a, r): along the axis, up the bottom, back along the bore and the head, down the back.
        let mut corners: Vec<(Vec2, Token)> = vec![
            (Vec2::new(back, 0.0), Token::Bore),
            (Vec2::new(bottom, 0.0), bottom_role),
        ];
        corners.push((Vec2::new(depth, r), Token::Bore));
        let first = match self.shape.head {
            HoleHead::Plain => r,
            HoleHead::Counterbore { diameter, depth: head } => {
                self.reaches_beyond(head, depth)?;
                corners.push((Vec2::new(head, r), Token::Shoulder));
                corners.push((Vec2::new(head, diameter / 2.0), Token::Counterbore));
                diameter / 2.0
            }
            HoleHead::Countersink { diameter, angle } => {
                let head = countersink_depth(diameter, self.shape.diameter, angle);
                self.reaches_beyond(head, depth)?;
                corners.push((Vec2::new(head, r), Token::Countersink));
                if runs_back {
                    corners.push((Vec2::new(0.0, diameter / 2.0), Token::Entry));
                }
                diameter / 2.0
            }
        };
        corners.push((Vec2::new(back, first), Token::Start));
        let origin = instance.point + instance.direction * reach.start;
        let at = |c: Vec2| origin + instance.direction * c.x + instance.radial * c.y;
        let segments = (0..corners.len())
            .map(|i| {
                let (from, to) = (at(corners[i].0), at(corners[(i + 1) % corners.len()].0));
                let length = from.dist(to);
                ProfileSegment {
                    curve: Curve::Line(Line::new(from, (to - from) * (1.0 / length))),
                    t0: 0.0,
                    t1: length,
                    direction: Direction::Along,
                    name: role(corners[i].1),
                }
            })
            .collect();
        Ok(ProfileLoop {
            segments,
            corners: corners.iter().map(|&(c, _)| at(c)).collect(),
        })
    }

    /// `Ok` if a head of depth `head` leaves a bore in a hole through all of length `length`; a blind hole was checked
    /// by [`HoleFeature::check`].
    fn reaches_beyond(&self, head: f64, length: f64) -> Result<(), FeatureError> {
        match self.end {
            HoleEnd::Blind(_) => Ok(()),
            HoleEnd::ThroughAll => shallower(head, length).map_err(FeatureError::Parameter),
        }
    }
}

/// Where a hole from the part starts and how far back its tool runs, as parameters of `line` (from the point of
/// `instance` along its axis) over `range`, which begins in front of the box of every body of the scope:
///
/// - **At the point**, if it lies in the material of a body of the scope or on its boundary where the axis enters it
///   or runs along it (the point on the face a sketch lies on, the middle of a half hole on an edge).
/// - **At the first entry ahead**, if the point lies in front of the material; an undecided crossing before it fails.
/// - **At the first entry coming from behind**, if the axis meets nothing ahead but material behind the point.
/// - **At the point**, if the axis meets nothing at all: what the hole reaches with its radius is cut all the same.
///
/// The back: where the tool runs on behind the start to clear a slanted or curved face there, up to the middle of the
/// gap to the nearest crossing behind the start, or to the start of `range` if there is none; at the start itself
/// where material lies right behind it (the point inside a body) or the axis runs in a face. Crossings within
/// [`MAX_LOCAL_TOL`] of a place count as at it, the bound of the tolerances of the faces a point lies on.
///
/// # Errors
/// [`ParameterError::HoleStartUndecided`] for an undecided crossing before the entry it starts at; [`FeatureError::Operation`]
/// with [`OperationKind::LineCrossings`] if the crossings cannot be found for a point in front of the material.
fn part_start(
    ctx: &Regeneration<'_>,
    targets: &[BodyId],
    indices: &[FaceIndex],
    line: &Line,
    range: Range,
    instance: &Instance,
) -> Result<(f64, f64), FeatureError> {
    let world = ctx.input().world();
    let in_material = targets
        .iter()
        .zip(indices)
        .any(|(&body, index)| enters_at(world, body, index, line));
    let crossings = crossings_of(world, targets, indices, line, range);
    if in_material {
        let back = match &crossings {
            Ok(crossings) => back_of(crossings, 0.0, range.lo()),
            Err(_) => 0.0,
        };
        return Ok((0.0, back));
    }
    let crossings = crossings.map_err(|error| crossing_failure(world, error))?;
    let ahead = crossings
        .iter()
        .find(|c| classify(c.t, MAX_LOCAL_TOL) == Comparison::Greater)
        .or_else(|| crossings.first());
    let start = match ahead {
        None => return Ok((0.0, 0.0)),
        Some(crossing) => match crossing.passage {
            Passage::Enter => crossing.t,
            Passage::Undecided => return Err(undecided_start(world, instance, crossing.face)),
            // The point lies outside every body of the scope, and the range begins in front of all of them: ahead of
            // the point, as from the start of the range, the line enters before it leaves.
            Passage::Leave => Bug::raise(
                BugKind::Inconsistent,
                Module::Features,
                vec![world.face(crossing.face).name().clone(), instance.sources[0].clone()],
                format!("the axis {line:?} leaves a body before it enters one, outside of the point"),
            ),
        },
    };
    Ok((start, back_of(&crossings, start, range.lo())))
}

/// True if the point of `line` lies in the material of `body`, or on its boundary where the line enters it or runs
/// along it (within the angular resolution of the plane of the face).
fn enters_at(world: &World, body: BodyId, index: &FaceIndex, line: &Line) -> bool {
    match world.body(body).classify(line.origin(), Some(index)) {
        Containment3::Inside => true,
        Containment3::Outside => false,
        Containment3::OnFace(face, uv) => {
            match line
                .direction()
                .side_within(world.face(face).normal(uv), 1.0, ANGULAR_RESOLUTION)
            {
                Comparison::Less | Comparison::Within => true,
                Comparison::Greater => false,
            }
        }
    }
}

/// The crossings of `line` over `range` with every body of the scope, sorted by their parameter.
fn crossings_of(
    world: &World,
    targets: &[BodyId],
    indices: &[FaceIndex],
    line: &Line,
    range: Range,
) -> Result<Vec<LineCrossing>, LineCrossingError> {
    let mut crossings = Vec::new();
    for (&body, index) in targets.iter().zip(indices) {
        crossings.extend(world.body(body).line_crossings(line, range, Some(index))?);
    }
    crossings.sort_by(|a, b| {
        compare_exact(
            a.t,
            b.t,
            "parameters of crossings along one line, sorted exactly as each body sorts its own",
        )
    });
    Ok(crossings)
}

/// The back of a tool that starts at `start`, see [`part_start`]: `lo` without a crossing behind the start, the start
/// itself if the nearest crossing behind it enters the material, otherwise the middle between that crossing and the
/// start.
fn back_of(crossings: &[LineCrossing], start: f64, lo: f64) -> f64 {
    let behind = crossings
        .iter()
        .rev()
        .find(|c| classify(c.t - start, MAX_LOCAL_TOL) == Comparison::Less);
    match behind {
        None => lo,
        Some(crossing) => match crossing.passage {
            Passage::Enter => start,
            Passage::Leave | Passage::Undecided => (crossing.t + start) / 2.0,
        },
    }
}

/// [`ParameterError::HoleStartUndecided`] for `instance` at `face`.
fn undecided_start(world: &World, instance: &Instance, face: FaceId) -> FeatureError {
    FeatureError::Parameter(ParameterError::HoleStartUndecided {
        point: instance.sources[0].clone(),
        face: world.face(face).name().clone(),
    })
}

/// The failure of the crossings of the axis of a hole with a body, with the face it names.
fn crossing_failure(world: &World, error: LineCrossingError) -> FeatureError {
    let face = match error {
        LineCrossingError::InSurface(f) | LineCrossingError::IntersectionFailed(f, _) => f,
    };
    FeatureError::Operation(OperationFailure {
        operation: OperationKind::LineCrossings,
        error: OperationError::LineCrossings(error),
        objects: vec![world.face(face).name().clone()],
        position: None,
    })
}

/// The plane of the half-section of `instance`: through `axis`, spanned by it and the radial direction of the
/// instance, with the axis as its x axis, so that (a, r) are its coordinates and the half-section runs
/// counterclockwise about its normal.
fn section_plane(instance: &Instance, axis: &Line) -> Plane {
    let normal = instance.direction.cross(instance.radial);
    Plane::new(
        Frame::new(axis.origin(), normal, instance.direction)
            .expect("the axis is perpendicular to the x axis of its sketch, so the normal is not parallel to it"),
    )
}

/// The name of a cell of the tool of an instance with the points `sources`: a side face the name of the segment of
/// its edge, which the half-section names by the role of its face; the caps a full turn has none of, named `Start` and
/// `End` all the same; edges and vertices stay implicit.
fn cell_name(creator: &Creator, sources: &[Name], world: &World, cell: SweepCell) -> Option<Name> {
    match cell {
        SweepCell::Side(edge, _) => Some(
            world
                .edge(edge)
                .name()
                .expect("the edges of the half-section carry the names of their faces")
                .clone(),
        ),
        SweepCell::Cap(_, SweepEnd::Start) => Some(creator.created(Token::Start, sources.to_vec())),
        SweepCell::Cap(_, SweepEnd::End) => Some(creator.created(Token::End, sources.to_vec())),
        SweepCell::Rail(..) | SweepCell::EdgeCopy(..) | SweepCell::VertexCopy(..) => None,
    }
}

/// How far the drill point of full angle `angle` reaches beyond the bore of radius `r` along the axis: r / tan(angle /
/// 2), and 0 where that is no longer than the linear resolution, at a half turn, so that the bottom is a flat disc
/// across the axis at the depth instead of a cone without height.
fn point_length(r: f64, angle: f64) -> f64 {
    let length = r / tan(angle / 2.0);
    match classify(length, LINEAR_RESOLUTION) {
        Comparison::Greater => length,
        Comparison::Within | Comparison::Less => 0.0,
    }
}

/// The depth of a countersink of diameter `head` and full angle `angle` down to a bore of diameter `bore`.
fn countersink_depth(head: f64, bore: f64, angle: f64) -> f64 {
    (head - bore) / 2.0 / tan(angle / 2.0)
}

/// `Ok` if `angle` of the measure lies at a half turn or below it.
fn not_above_half_turn(measure: HoleMeasure, angle: f64) -> Result<(), ParameterError> {
    let above = compare_exact(
        angle,
        PI,
        "an angle as the user gave it, checked against the rule of the parameter: at a half turn the cone is flat",
    ) == Ordering::Greater;
    if above {
        Err(ParameterError::HoleAngleAboveHalfTurn { measure, angle })
    } else {
        Ok(())
    }
}

/// `Ok` if `angle` of the measure lies below a half turn.
fn below_half_turn(measure: HoleMeasure, angle: f64) -> Result<(), ParameterError> {
    let below = compare_exact(
        angle,
        PI,
        "an angle as the user gave it, checked against the rule of the parameter: at a half turn the cone is flat",
    ) == Ordering::Less;
    if below {
        Ok(())
    } else {
        Err(ParameterError::HoleAngleNotBelowHalfTurn { measure, angle })
    }
}

/// `Ok` if a head of diameter `head` is wider than the bore of diameter `bore` by more than the linear resolution in
/// radius, so that its shoulder or its cone has a width.
fn wider_than_bore(head: f64, bore: f64) -> Result<(), ParameterError> {
    match compare_with_tolerance(head / 2.0, bore / 2.0, LINEAR_RESOLUTION) {
        Comparison::Greater => Ok(()),
        Comparison::Within | Comparison::Less => Err(ParameterError::HeadNotWiderThanBore { head, bore }),
    }
}

/// `Ok` if a head of depth `head` ends before `depth` by more than the linear resolution, so that a bore remains.
fn shallower(head: f64, depth: f64) -> Result<(), ParameterError> {
    match compare_with_tolerance(head, depth, LINEAR_RESOLUTION) {
        Comparison::Less => Ok(()),
        Comparison::Within | Comparison::Greater => Err(ParameterError::HeadTooDeep { head, depth }),
    }
}
