//! The sweep feature: chosen regions of a planar sketch swept along a path of entities of another sketch, one tool
//! body per profile, which becomes a body of its own or is united with, subtracted from or intersected with the
//! bodies of a scope ([`ToolOperation`]).

use std::cmp::Ordering;

use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{CurveEval, Frame, Plane};
use pm_naming::{EntityKind, Name, Reference};
use pm_numerics::{Box3, Comparison, LINEAR_RESOLUTION, Transform, Vec3, classify, compare_exact};
use pm_operations::{BoolOp, PathSegment, SweepPath};
use pm_sketch::{EntityId, SketchPath, SketchProfile};
use pm_topology::Direction;

use crate::error::{FeatureError, FeatureWarning, OperationError, ParameterError};
use crate::feature::FeatureHeader;
use crate::parameter::{FeatureParameter, ParameterGeometry, ParameterLocation};
use crate::reference::{Located, Need};
use crate::regeneration::{Regeneration, impossible};
use crate::tool::{
    Tool, ToolMotion, ToolOperation, marker, resolve_in_sketches, resolve_regions, sketch_names, swept_tool,
};

/// Regions of a planar sketch swept along a path of lines, arcs and ellipses, twisted about it.
///
/// Invariant: at least one region reference and one path reference. Established by [`SweepFeature::new`]. The twist
/// is finite; this is checked when the feature regenerates, as the angles of a revolution are, so that a violation
/// fails there and not where the feature is built.
#[derive(Clone, Debug, PartialEq)]
pub struct SweepFeature {
    header: FeatureHeader,
    regions: Vec<Reference>,
    path: Vec<Reference>,
    twist: f64,
    operation: ToolOperation,
}

impl SweepFeature {
    /// A sweep named `name` (e.g. Sweep 1), not suppressed: the regions along the entities of `path`, which form one
    /// chain in one sketch, twisted by the whole angle `twist` over the path.
    ///
    /// # Parameters
    /// - `name`: the name of the feature.
    /// - `regions`: the references to the regions swept.
    /// - `path`: the references to the entities of the path.
    /// - `twist`: the angle in radians by which the profile turns about the path from its start to its end, of any
    ///   size; positive counterclockwise looking against the direction of travel.
    /// - `operation`: what happens to the tool bodies.
    ///
    /// # Returns
    /// The feature.
    ///
    /// # Preconditions
    /// At least one region and one entity of the path.
    pub fn new(
        name: Name,
        regions: Vec<Reference>,
        path: Vec<Reference>,
        twist: f64,
        operation: ToolOperation,
    ) -> SweepFeature {
        assert!(!regions.is_empty(), "a sweep sweeps at least one region");
        assert!(!path.is_empty(), "a sweep follows a path of at least one entity");
        SweepFeature {
            header: FeatureHeader::new(name),
            regions,
            path,
            twist,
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

    /// The whole angle of the twist over the path, in radians.
    pub fn twist(&self) -> f64 {
        self.twist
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
    ///    ([`pm_sketch::Sketch::path`]) and carried into space, with the normal of its sketch and the twist as a rate:
    ///    the whole angle over the length of the path, the sum of the lengths of its entities.
    /// 4. **Start:** the path starts in the plane of the profile, where the profile begins its way. An open path at
    ///    the end nearer to the plane, a closed path at the point between two entities nearest to it; it must lie in
    ///    the plane within the linear resolution, the accuracy to which sketches are solved. A closed path of one
    ///    circle has no such point and starts anywhere: a full turn is the same from every point. A path that runs
    ///    through the plane between its ends is swept whole, on both sides of the profile: the profile is carried back
    ///    along the path to its start ([`SweepPath::place_at`]), from the crossing nearest to the profile if there
    ///    are several. Rejected: two sweeps from the plane, one per direction, united, which would give a seam and
    ///    a boolean of two bodies that share the cap for what is one product of the profile and the path.
    /// 5. **Profiles:** neighbouring regions joined into one profile.
    /// 6. **Tools, per profile:** the loops carried from the sketch into space (and back along the path, see step 4),
    ///    a planar sheet from them, the sheet swept along the path ([`swept_tool`]). The faces are named
    ///    `Side(entity, entity of the path)`,
    ///    `Start(regions)` and `End(regions)` (no caps for a closed path).
    /// 7. **Crossing itself:** a tool of several segments whose faces cut each other
    ///    ([`pm_face_algorithms::FaceAlgorithmsBodyRef::crosses_itself`]) is built again as the union of the pieces of
    ///    the path ([`SweepPath::pieces`]), with the edges where it runs through itself, and the feature warns
    ///    ([`FeatureWarning::SweepSelfIntersecting`]). Rejected: failing, because the shape exists and the user asks for
    ///    it; and keeping the crossing faces, a body that is no boundary of a solid, whose volume counts the overlap
    ///    twice.
    /// 8. **Result** by the operation ([`ToolOperation::apply`]).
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
        assert!(
            self.twist.is_finite(),
            "the twist of a sweep is finite, got {}",
            self.twist
        );
        let (sketch, regions) = resolve_regions(ctx, 0..self.regions.len())?;
        let first_scope = self.regions.len() + self.path.len();
        let targets = self.operation.resolve_scope(ctx, first_scope)?;
        let entry = ctx.input().sketch_at(sketch);
        let profiles = entry.sketch.profiles(&regions).map_err(FeatureError::Sketch)?;
        let frame = *entry.sketch.frame();
        let (path, place) = self.resolve_path(ctx, &frame)?;
        let names: Vec<Name> = path.segments.iter().map(|s| s.entity.clone()).collect();
        let sweep_path = swept_path(&path, &place, self.twist);
        let back = start_of_profile(&sweep_path, &frame, &profiles)
            .map_err(|distance| FeatureError::Parameter(ParameterError::PathOffProfile { distance }))?;
        let to_world = frame.to_world().then(&back);
        let plane = Plane::new(frame.transformed(&back));
        let motion = ToolMotion::Path(&sweep_path, &names);
        let mut tools = Vec::with_capacity(profiles.len());
        for profile in &profiles {
            let tool = swept_tool(ctx, profile, &to_world, plane, motion)?;
            let crosses = sweep_path.segments.len() > 1 && ctx.state().world().body(tool.body).crosses_itself();
            tools.push(if crosses {
                united_pieces(ctx, tool, profile, &to_world, plane, &sweep_path, &names)?
            } else {
                tool
            });
        }
        self.operation.apply(ctx, &targets, &tools)
    }

    /// Where the twist lies in `ctx`'s input ([`crate::Feature::parameter_locations`]): as
    /// [`FeatureParameter::Twist`] on the circle about the tangent of the path at its end (in the direction of travel)
    /// through the point where the start of the outer loop of the first profile arrives without twist, so that the
    /// point at an angle lies where the twist carries that point. None if that point lies on the path there (within
    /// the linear resolution): it does not move on a circle.
    ///
    /// # Errors
    /// Those of resolving the regions and the path, and of forming the profiles, as for
    /// [`SweepFeature::regenerate`]; [`ParameterError::PathOffProfile`].
    ///
    /// # Cost
    /// The resolution of the regions and the path and the place at the end of the path, O(segments).
    pub fn parameter_locations(&self, ctx: &mut Regeneration<'_>) -> Result<Vec<ParameterLocation>, FeatureError> {
        let (sketch, regions) = resolve_regions(ctx, 0..self.regions.len())?;
        let entry = ctx.input().sketch_at(sketch);
        let profiles = entry.sketch.profiles(&regions).map_err(FeatureError::Sketch)?;
        let frame = *entry.sketch.frame();
        let (path, place) = self.resolve_path(ctx, &frame)?;
        let untwisted = swept_path(&path, &place, 0.0);
        let back = start_of_profile(&untwisted, &frame, &profiles)
            .map_err(|distance| FeatureError::Parameter(ParameterError::PathOffProfile { distance }))?;
        let last = untwisted.segments.len() - 1;
        let end = &untwisted.segments[last];
        let t = match end.direction {
            Direction::Along => end.t1,
            Direction::Against => end.t0,
        };
        let arrive = untwisted
            .place_at(last, t)
            .unwrap_or_else(|e| impossible(OperationError::Sweep(e)));
        let first = &profiles[0].loops[0].segments[0];
        let mark = arrive.apply_point(back.apply_point(frame.to_world().apply_point(first.curve.eval(first.t0))));
        let center = end.curve.eval(t);
        let tangent = match end.direction {
            Direction::Along => end.curve.derivative(t),
            Direction::Against => -end.curve.derivative(t),
        };
        let axis = tangent.normalized().expect("a path has a tangent everywhere");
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

    /// The path in the coordinates of its sketch, begun in the plane of the profile `frame` if it has an end there (see
    /// step 4 of [`SweepFeature::regenerate`]), and the transform from those coordinates into space.
    ///
    /// # Errors
    /// [`FeatureError::Reference`]; [`ParameterError::PathFromDifferentSketches`]; [`FeatureError::Sketch`] for
    /// entities that form no chain.
    fn resolve_path(&self, ctx: &mut Regeneration<'_>, frame: &Frame) -> Result<(SketchPath, Transform), FeatureError> {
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
        let distance = |corner: Vec3| (to_world.apply_point(corner) - frame.origin()).dot(frame.z()).abs();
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
        // plane of the profile. A path with no end there stays as it is.
        match classify(nearest.1, LINEAR_RESOLUTION) {
            Comparison::Less | Comparison::Within => {}
            Comparison::Greater => return Ok((path, to_world)),
        }
        let path = match (path.closed, nearest.0) {
            (true, corner) => path.starting_at(corner),
            (false, 0) => path,
            (false, _) => path.reversed(),
        };
        Ok((path, to_world))
    }
}

/// The tool of `profile` along `path` that runs through itself, `crossing`, built again as the union of the pieces of
/// the path (see step 7 of [`SweepFeature::regenerate`]); `place` and `plane` as for the whole sweep.
///
/// # Errors
/// Those of [`swept_tool`] for a piece, those of the boolean.
///
/// # Cost
/// A sweep per piece and their union.
fn united_pieces(
    ctx: &mut Regeneration<'_>,
    crossing: Tool,
    profile: &SketchProfile,
    place: &Transform,
    plane: Plane,
    path: &SweepPath,
    names: &[Name],
) -> Result<Tool, FeatureError> {
    ctx.warn(FeatureWarning::SweepSelfIntersecting {
        regions: profile.regions.clone(),
    });
    ctx.state_mut().world_mut().remove_body(crossing.body);
    let pieces = path.pieces().unwrap_or_else(|e| impossible(OperationError::Sweep(e)));
    let mut bodies = Vec::with_capacity(pieces.len());
    for piece in &pieces {
        let names: Vec<Name> = piece.segments.iter().map(|&k| names[k].clone()).collect();
        let on_piece = Plane::new(plane.frame().transformed(&piece.place));
        let motion = ToolMotion::Path(&piece.path, &names);
        bodies.push(swept_tool(ctx, profile, &place.then(&piece.place), on_piece, motion)?.body);
    }
    let united = ctx.boolean(bodies[0], &bodies[1..], BoolOp::Unite)?;
    let body = united.bodies[0];
    Ok(Tool {
        body,
        marker: marker(ctx, body, &profile.regions),
        regions: profile.regions.clone(),
    })
}

/// The path `path` in space, by the transform `place` from the coordinates of its sketch, in the plane of the sketch,
/// twisted by the whole angle `twist` over its length.
fn swept_path(path: &SketchPath, place: &Transform, twist: f64) -> SweepPath {
    let length: f64 = path
        .segments
        .iter()
        .map(|s| {
            s.curve
                .length(s.t0, s.t1)
                .expect("an entity of a sketch has its length in closed form or converges")
        })
        .sum();
    SweepPath {
        normal: place.apply_vector(Vec3::Z),
        twist: twist / length,
        segments: path
            .segments
            .iter()
            .map(|s| PathSegment {
                curve: s.curve.transformed(place),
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
    }
}

/// The rigid motion that carries the profiles `profiles` in the plane `frame` to the start of `path`, so that sweeping
/// them along the path takes them through the plane: the identity if the path starts in the plane, otherwise the way
/// back from the crossing of the path with the plane nearest to the profiles (see step 4 of
/// [`SweepFeature::regenerate`]).
///
/// # Errors
/// The distance of the start of the path from the plane if the path does not reach the plane.
///
/// # Cost
/// O(segments of the path + segments of the profiles).
fn start_of_profile(path: &SweepPath, frame: &Frame, profiles: &[SketchProfile]) -> Result<Transform, f64> {
    let first = &path.segments[0];
    let start = first.curve.eval(match first.direction {
        Direction::Along => first.t0,
        Direction::Against => first.t1,
    });
    let height = (start - frame.origin()).dot(frame.z()).abs();
    // A distance is not negative: within the linear resolution the path starts on the plane of the profile.
    match classify(height, LINEAR_RESOLUTION) {
        Comparison::Less | Comparison::Within => return Ok(Transform::IDENTITY),
        Comparison::Greater => {}
    }
    let centre = profiles
        .iter()
        .flat_map(|p| &p.loops)
        .flat_map(|l| &l.segments)
        .fold(Box3::empty(), |bounds, s| {
            bounds.union(&s.curve.bounding_box(s.t0, s.t1))
        })
        .center();
    let centre = frame.to_world().apply_point(centre);
    let mut nearest: Option<(usize, f64, f64)> = None;
    for (k, s) in path.segments.iter().enumerate() {
        let crossings = s
            .curve
            .plane_crossings(s.t0, s.t1, frame, LINEAR_RESOLUTION)
            .expect("the segments of a path are lines and conics, whose crossings are closed forms");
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
    let (segment, t, _) = nearest.ok_or(height)?;
    let place = path
        .place_at(segment, t)
        .expect("the segments of a path of sketch entities lie in the plane of their sketch");
    Ok(place.inverse())
}
