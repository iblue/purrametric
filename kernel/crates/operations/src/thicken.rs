//! Thickening a sheet: the solid between two skins of it ([`crate::skin`]), the one in front of its faces by `front`
//! and the one behind them by `behind` (a skin at 0 is the sheet itself), closed by a side face per boundary edge:
//! the ruled surface between the two images of the edge, whose lines join the points of equal share of their ranges
//! ([`crate::ruled`]). Where both images are the edge moved along the normal of its face, it is the surface C(t) +
//! s · n(t) that the normal sweeps along the edge; where an image runs on beyond an end of the edge, its lines lean
//! there, and it ends with the line between the images of the vertex.
//!
//! | Of the sheet | What becomes of it |
//! |---|---|
//! | a face | two faces, one per skin; the one behind faces the other way. For a skin at 0 it is the face of the sheet itself |
//! | a boundary edge | a side face between its two images |
//! | a vertex of the boundary | an edge between its two images: the line between them, which has to lie on both side faces beside it |
//! | a vertex of the boundary that only one edge passes, which starts and ends at it and runs on across it: its curves repeat over its range ([`EdgeRef::repeats_over_range`]) | nothing of its own: it marks no place of the edge and lies inside the one side face of that edge, a band between its two images as for a ring |
//! | a vertex of the boundary that only one edge passes, which starts and ends at it and does not run on across it (a corner, or a curve in the parameter plane that jumps at a pole) | not built: the side face would be closed at both ends by the one line between the images of the vertex |
//! | a vertex of the boundary that splits in one skin | a line to each of its points, a cone per new edge of them |
//! | an edge or a vertex inside | nothing of its own: both skins have it |
//!
//! **The side face** is in general a fit of that ruled surface. Special cases, each taken only where its boundary lies
//! on it and it meets the ruled surface where that is measured:
//!
//! | Boundary edge | Side surface |
//! |---|---|
//! | its rulings lie in one plane: a line on a flat face, a circle or a ruling of a cylinder | the plane |
//! | a circle whose normal turns with it about its axis | the cylinder or the cone about that axis |
//! | the normal is the same along it: any edge of a flat face | the extrusion of the edge along the normal |
//!
//! **A vertex that splits** in one skin into points with new edges between them keeps one image in the other layer.
//! The line to a point lies on the side face of the edge whose image ends there; each new edge at the boundary is
//! closed by the face on the cone from that image over the edge, between the edge and the lines to its two points.
//!
//! Plan the skins and sides before assembly. Check the completed boundary for crossings before
//! committing it. A failure leaves the World as it was.

use std::cmp::Ordering;
use std::collections::BTreeSet;
use std::sync::Arc;

use pm_face_algorithms::FaceAlgorithmsBodyRef;
use pm_geometry::{
    Curve, CurveEval, KnotVector, Line2, NurbsCurve, NurbsSurface, PCurve, PCurveEval, Surface, SurfaceEval,
};
use pm_naming::Name;
use pm_numerics::{Vec2, Vec3, compare_exact, floored_tolerance, larger_tolerance, part_bounds};
use pm_oriented_geometry::prelude::*;
use pm_topology::{
    BodyId, BodyKind, Direction, EdgeId, EdgeRef, FaceId, Facing, LaneRef, LaneSpec, LoopSpec, ShellId, VertexId, World,
};

use crate::align::chained;
use crate::ruled::{SideClosing, SideEnd, SideImage, SideMiss, line_between, ruled_side};
use crate::skin::{self, FaceImage, Plan, Skin, SkinCell, SkinError, SkinFace};

mod centres;
mod turns;

/// Why a sheet has no solid of a thickness.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ThickenError {
    /// A skin of the sheet fails.
    Skin(SkinError),
    /// The line between the two images of the vertex does not lie on a side face beside it: the sides of the solid do
    /// not close there with a straight edge.
    SidesDoNotClose(VertexId),
    /// The side face at the boundary edge cannot be built: the ruled surface along it has no fit, an image of the edge
    /// does not lie on it, or the edge starts and ends at one vertex that marks a place of it: another edge of the
    /// boundary passes the vertex as well, or the edge does not run on across it
    /// ([`EdgeRef::repeats_over_range`]), so that the side would be closed at both ends by the one line between the
    /// images of the vertex.
    SideFails(EdgeId),
}

/// What of a thickened sheet gets a name from the caller.
#[derive(Clone, Copy, Debug)]
pub enum ThickenCell<'a> {
    /// The face in front of the face of this name.
    Front(&'a Name),
    /// The face behind the face of this name.
    Behind(&'a Name),
    /// A side face: at the boundary edge `edge` of the sheet, with its name if it has one; where no boundary edge
    /// carries it (a step in a skin, the cone at a vertex that splits), at the edge of this name if there is one.
    Side {
        /// The boundary edge of the sheet the side stands on; none for a step or a cone.
        edge: Option<EdgeId>,
        /// The name of the edge, if it has one.
        name: Option<&'a Name>,
    },
}

/// A sheet thickened by [`crate::OperationsWorld::thicken`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Thickened {
    /// The solid, under the name of the sheet.
    pub body: BodyId,
    /// The edges between the two images of the vertices of the boundary: where side faces that lie on one surface
    /// meet, for [`crate::OperationsWorld::merge_faces_along`].
    pub edges: Vec<EdgeId>,
}

/// One skin of the sheet as the sides see it: the image of every edge and vertex of the boundary.
struct Layer<'p> {
    /// The plan of the skin; none for the sheet itself, at the distance 0.
    plan: Option<&'p Plan>,
}

impl Layer<'_> {
    /// The image of the boundary edge `edge`: its curve, which keeps the parameter of the edge, and the range of the
    /// image on it.
    ///
    /// # Errors
    /// [`SkinError::Collapses`] where the skin draws the edge into a point and keeps no image of it.
    fn edge(&self, edge: EdgeRef<'_>) -> Result<(Curve, (f64, f64)), ThickenError> {
        match self.plan {
            Some(plan) => {
                let (curve, range, reversed) = plan
                    .edge(edge.id())
                    .ok_or(ThickenError::Skin(SkinError::Collapses(edge.id())))?;
                assert!(
                    !reversed,
                    "an edge with one face goes along the normals of the face, and its image keeps its parameter"
                );
                Ok((curve.clone(), range))
            }
            None => Ok((edge.curve().clone(), (edge.t0(), edge.t1()))),
        }
    }

    /// Where the image of `edge` ends at its vertex `vertex`: the index of the point among the images of the vertex
    /// and the point. The sheet itself has one image of each vertex, the vertex.
    ///
    /// # Preconditions
    /// The edge ends at the vertex, and starts and ends at different vertices.
    fn end(&self, world: &World, vertex: VertexId, edge: EdgeRef<'_>) -> (usize, Vec3) {
        let end = usize::from(edge.start().map(|v| v.id()) != Some(vertex));
        match self.plan {
            Some(plan) => plan.end_point(vertex, edge.id(), end),
            None => (0, world.vertex(vertex).point()),
        }
    }

    /// The point `point` of the images of `vertex`.
    fn point(&self, world: &World, vertex: VertexId, point: usize) -> Vec3 {
        match self.plan {
            Some(plan) => plan.point(vertex, point),
            None => world.vertex(vertex).point(),
        }
    }

    /// The new edges of the skin between two images of `vertex` at the boundary, each with its index and its two
    /// points ([`Plan::free_corners`]); none for the sheet itself.
    fn corners(&self, vertex: VertexId) -> Vec<(usize, [usize; 2])> {
        self.plan.map_or_else(Vec::new, |plan| plan.free_corners(vertex))
    }
}

/// The side face at a boundary edge.
struct SidePlan {
    edge: EdgeId,
    /// The direction of the lane of the edge in the sheet as it was given.
    direction: Direction,
    /// Whether each image runs against the original Edge.
    reversed: [bool; 2],
    surface: Surface,
    facing: Facing,
    /// The curves of the image in front and of the image behind on the surface.
    images: [PCurve; 2],
    /// The curves on the surface of the lines between the images of the vertex the lane of the edge starts at and of
    /// the one it ends at, each from behind to the front; none for a ring.
    lines: Option<[PCurve; 2]>,
    /// The lines, as the vertex and the points of its images in front and behind, in the order of `lines`.
    ends: Option<[Line; 2]>,
    /// How far the boundary of the face may lie from the surface.
    deviation: f64,
}

impl SidePlan {
    /// Close the two images with the links from back to front, in the order
    /// the original Lane meets their Vertices. The back skin is reversed.
    fn build(self, world: &mut World, shell: ShellId, name: Name, images: [EdgeId; 2], lines: &[EdgeId]) -> FaceId {
        let (direction, reversed) = (self.direction, self.reversed);
        // In its skin the image runs as the lane does, turned where its curve runs against the old one.
        let in_skin = |k: usize| if reversed[k] { opposite(direction) } else { direction };
        let [in_front, at_back] = self.images;
        let loops = match (lines, self.lines) {
            // Against the lane in front, down at the vertex the lane starts at, with the lane behind, up at the
            // vertex it ends at.
            ([from, to], Some([down, up])) => vec![LoopSpec {
                lanes: vec![
                    LaneSpec {
                        edge: images[0],
                        direction: opposite(in_skin(0)),
                        pcurve: in_front,
                    },
                    LaneSpec {
                        edge: *from,
                        direction: Direction::Against,
                        pcurve: down,
                    },
                    LaneSpec {
                        edge: images[1],
                        direction: in_skin(1),
                        pcurve: at_back,
                    },
                    LaneSpec {
                        edge: *to,
                        direction: Direction::Along,
                        pcurve: up,
                    },
                ],
            }],
            // A ring: the band between its two images, each a loop of its own.
            _ => vec![
                LoopSpec {
                    lanes: vec![LaneSpec {
                        edge: images[0],
                        direction: opposite(in_skin(0)),
                        pcurve: in_front,
                    }],
                },
                LoopSpec {
                    lanes: vec![LaneSpec {
                        edge: images[1],
                        direction: in_skin(1),
                        pcurve: at_back,
                    }],
                },
            ],
        };

        let loops = loops
            .into_iter()
            .map(|LoopSpec { lanes }| LoopSpec {
                lanes: chained(world, &self.surface, self.facing, lanes),
            })
            .collect();
        world.add_face(shell, self.surface, self.facing, name, None, loops)
    }
}

/// A line between the images of a vertex of the boundary: the vertex, and the index of the point among its images in
/// front and behind.
type Line = (VertexId, [usize; 2]);

/// The side face at the boundary edge of `lane` between the two layers ([`SidePlan`]): the ruled side ([`ruled_side`])
/// between `images` of the edge, the one in front and the one behind, closed by the lines between the images of its
/// vertices (`points`, in front and behind). Where a vertex splits in a skin, the line runs to the point at which the
/// image of this edge ends.
///
/// # Errors
/// [`ThickenError::SidesDoNotClose`] where a line between the images of a vertex lies off the side by more than the
/// tolerance; [`SkinError::SideLeans`] where the side leans out of the normals of the sheet;
/// [`ThickenError::SideFails`] where the side faces no side of the sheet, or the edge starts and ends at one
/// vertex that marks a place of it: another edge of the boundary passes it as well, or the edge does not run on across
/// it ([`EdgeRef::repeats_over_range`]).
fn side_plan(
    lane: LaneRef<'_>,
    images: [SideImage<'_>; 2],
    points: impl Fn(VertexId) -> [(usize, Vec3); 2],
) -> Result<SidePlan, ThickenError> {
    let edge = lane.edge();
    let fails = ThickenError::SideFails(edge.id());
    let ends = match (edge.start(), edge.end()) {
        // A vertex that marks no place of the edge lies inside the one side of the edge, which is a band: no other
        // edge of the boundary passes it, and the edge runs on across it as a ring does, so that the images of the edge
        // and the side between them close on themselves.
        (Some(start), Some(end)) if start.id() == end.id() => {
            let alone = start
                .edges()
                .all(|other| other.id() == edge.id() || other.lanes().count() != 1);
            if !(alone && edge.repeats_over_range()) {
                return Err(fails);
            }
            None
        }
        (Some(start), Some(end)) => Some([start.id(), end.id()]),
        _ => None,
    };
    let tol = floored_tolerance(edge.tolerance());
    // The lines between the images of the vertices, in the order the lane runs through them, each with the end of the
    // edge it closes.
    let mut lines: Vec<(Line, (Curve, f64), SideEnd)> = Vec::with_capacity(2);
    if let Some(ends) = ends {
        let ordered = match lane.direction() {
            Direction::Along => [(ends[0], SideEnd::Start), (ends[1], SideEnd::End)],
            Direction::Against => [(ends[1], SideEnd::End), (ends[0], SideEnd::Start)],
        };
        for (vertex, end) in ordered {
            let [(front, high), (back, low)] = points(vertex);
            let line = line_between(low, high).ok_or(ThickenError::SidesDoNotClose(vertex))?;
            lines.push(((vertex, [front, back]), line, end));
        }
    }
    // The range of the edge the side has to hold: that of the edge and of both images, which share its parameter
    // where they are images of it.
    let range = (edge.t0(), edge.t1());
    // From the image behind to the one in front.
    let on_images = [images[1], images[0]];
    // Each from the image behind, the first, to the one in front.
    let closing: Vec<SideClosing<'_>> = lines
        .iter()
        .map(|(_, (line, length), end)| SideClosing {
            curve: line,
            range: (0.0, *length),
            end: *end,
            from: 0,
        })
        .collect();
    // The face faces away from the sheet: against the direction into the face of the edge, at the middle of the side.
    let facing = |surface: &Surface, uv: Vec2| {
        let middle = (range.0 + range.1) / 2.0;
        let outwards = -lane.inward(middle);
        match compare_exact(
            surface.normal(uv.x, uv.y).dot(outwards),
            0.0,
            "the normal of a side surface against the direction out of the sheet, which it runs along or against",
        ) {
            Ordering::Greater => Some(Facing::Outward),
            Ordering::Less => Some(Facing::Inward),
            Ordering::Equal => None,
        }
    };
    let side = ruled_side(lane, range, &on_images, &closing, tol, facing).map_err(|miss| match miss {
        SideMiss::Leans => ThickenError::Skin(SkinError::SideLeans(edge.id())),
        SideMiss::Facing => fails,
        SideMiss::Closing(k) => ThickenError::SidesDoNotClose(lines[k].0.0),
    })?;
    let [at_back, in_front] = <[PCurve; 2]>::try_from(side.images).expect("two images");
    Ok(SidePlan {
        edge: edge.id(),
        direction: lane.direction(),
        reversed: images.map(|image| image.is_reversed()),
        surface: side.surface,
        facing: side.facing,
        images: [in_front, at_back],
        lines: <[PCurve; 2]>::try_from(side.closing).ok(),
        ends: <[Line; 2]>::try_from(lines.iter().map(|(line, _, _)| *line).collect::<Vec<_>>()).ok(),
        deviation: side.deviation,
    })
}

/// The face between a new edge of a skin at a vertex of the boundary that splits there, and the image of the vertex in
/// the other layer: the cone from that image, its apex, over the edge, bounded by the edge and the lines from the apex
/// to its two points.
struct ConePlan {
    vertex: VertexId,
    /// The layer whose skin has the edge (0 in front, 1 behind).
    layer: usize,
    /// The index of the edge among those of the vertex in the plan of that skin.
    corner: usize,
    surface: Surface,
    /// The curves of the edge and of the lines to its first and to its second point on the surface.
    pcurves: [PCurve; 3],
    /// The lines to its first and its second point.
    lines: [Line; 2],
    /// Whether the triangle of the apex, the first and the second point turns about the normal of the surface.
    turns: bool,
    deviation: f64,
}

/// The cones at the vertex `vertex` of the boundary ([`ConePlan`]), one per new edge of a skin between two of its
/// images. None where the vertex has one image in each layer.
///
/// # Errors
/// [`SkinError::VertexSplits`] where it splits in both layers, whose new edges would have to be joined by faces
/// between them; [`ThickenError::SideFails`] with an edge of the vertex where the cone has no regular surface, as where
/// the apex lies on the line of the edge.
fn cone_plans(world: &World, vertex: VertexId, layers: &[Layer<'_>; 2]) -> Result<Vec<ConePlan>, ThickenError> {
    let corners = [layers[0].corners(vertex), layers[1].corners(vertex)];
    let layer = match (corners[0].is_empty(), corners[1].is_empty()) {
        (true, true) => return Ok(Vec::new()),
        (false, true) => 0,
        (true, false) => 1,
        (false, false) => return Err(ThickenError::Skin(SkinError::VertexSplits(vertex))),
    };
    let plan = layers[layer].plan.expect("a layer with new edges is a skin");
    let apex = layers[1 - layer].point(world, vertex, 0);
    let fails = ThickenError::SideFails(world.vertex(vertex).edges().next().expect("a vertex of an edge").id());
    let mut out = Vec::with_capacity(corners[layer].len());
    for &(corner, ends) in &corners[layer] {
        let (curve, (r0, r1), tol) = plan.corner(vertex, corner);
        let (cone, deviation) = cone_over(apex, curve, (r0, r1)).ok_or(fails)?;
        // The surface is regular, so its normal stands off the plane of the triangle, on one side of it.
        let normal = cone.normal((r0 + r1) / 2.0, 1.0 / 2.0);
        let (first, second) = (plan.point(vertex, ends[0]), plan.point(vertex, ends[1]));
        let turns = compare_exact(
            (first - apex).cross(second - apex).dot(normal),
            0.0,
            "the turn of a triangle against the normal of a regular surface through it, along or against it",
        ) == Ordering::Greater;
        // On the cone (u the parameter of the curve, v the share from the apex) the edge is the line v = 1 and the
        // lines from the apex those of its ends, each run from the layer behind to the one in front.
        let along = |at: f64, to: Vec3| {
            let length = to.dist(apex);
            if layer == 0 {
                PCurve::Line2(Line2::new(Vec2::new(at, 0.0), Vec2::new(0.0, 1.0 / length)))
            } else {
                PCurve::Line2(Line2::new(Vec2::new(at, 1.0), Vec2::new(0.0, -1.0 / length)))
            }
        };
        let key = |point: usize| -> Line {
            if layer == 0 {
                (vertex, [point, 0])
            } else {
                (vertex, [0, point])
            }
        };
        out.push(ConePlan {
            vertex,
            layer,
            corner,
            surface: cone,
            pcurves: [
                PCurve::Line2(Line2::new(Vec2::new(0.0, 1.0), Vec2::new(1.0, 0.0))),
                along(r0, first),
                along(r1, second),
            ],
            lines: [key(ends[0]), key(ends[1])],
            turns,
            deviation: larger_tolerance(tol, deviation),
        });
    }
    Ok(out)
}

/// The cone from `apex` over `curve` on [r0, r1]: the NURBS surface of degree 1 from a row of control points at the
/// apex to those of the curve, its parameters (t, v) with the point apex + v · (curve(t) − apex). Exact over a NURBS
/// curve; over any other the cone over its fit, with the deviation of the fit. None where the surface is not regular.
fn cone_over(apex: Vec3, curve: &Curve, (r0, r1): (f64, f64)) -> Option<(Surface, f64)> {
    let (nurbs, deviation) = match curve {
        Curve::Nurbs(nurbs) => (nurbs.as_ref().clone(), 0.0),
        _ => NurbsCurve::fit(
            curve.spans(r0, r1),
            |t| Ok(curve.eval(t)),
            |_, a: Vec3, b: Vec3| a.dist(b),
        )
        .ok()?,
    };
    let across = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).ok()?);
    let points: Vec<Vec3> = nurbs.points().iter().flat_map(|&p| [apex, p]).collect();
    let weights: Vec<f64> = nurbs.weights().iter().flat_map(|&w| [w, w]).collect();
    let surface = NurbsSurface::new(nurbs.knots().clone(), across, points, weights).ok()?;
    Some((Surface::Nurbs(Arc::new(surface)), deviation))
}

/// The other direction.
fn opposite(direction: Direction) -> Direction {
    match direction {
        Direction::Along => Direction::Against,
        Direction::Against => Direction::Along,
    }
}

/// See [`crate::OperationsWorld::thicken`].
pub(crate) fn thicken(
    world: &mut World,
    sheet: BodyId,
    front: f64,
    behind: f64,
    name: impl Fn(ThickenCell<'_>) -> Name,
) -> Result<Thickened, ThickenError> {
    let zero = |d: f64| compare_exact(d, 0.0, "a thickness as given, checked as the precondition") == Ordering::Equal;
    let negative =
        |d: f64| compare_exact(d, 0.0, "a thickness as given, checked as the precondition") == Ordering::Less;
    assert!(
        world.body(sheet).kind() == BodyKind::Sheet,
        "a sheet is thickened, not a solid"
    );
    assert!(
        front.is_finite()
            && behind.is_finite()
            && !negative(front)
            && !negative(behind)
            && !(zero(front) && zero(behind)),
        "a sheet is thickened by finite thicknesses that are not negative and not both zero, got {front} and {behind}"
    );
    match between(world, sheet, front, behind, &name) {
        Err(error @ ThickenError::Skin(SkinError::SurfaceEnds(face))) => {
            centres::through(world, sheet, front, behind, face, &name).ok_or(error)
        }
        result => result,
    }
}

/// Number of equal parts of a line between the images of a vertex at whose bounds [`folded_faces`] compares the faces
/// beside it: two ends and the middle, where the two ruled sides at the vertex differ most and where they are regular.
const FOLD_PARTS: usize = 2;

/// The two faces beside `edge` where they lie on each other along it: at one of its places ([`FOLD_PARTS`]) their
/// normals are opposite within the tolerance of the edge over its length. Two sides of a wall do so at a vertex of the
/// boundary where the rim turns back by a right angle from one face of the sheet and forward by a right angle from the
/// next (the corner of a slot across a bend): both lie in one plane, one facing up and one down, and both cover the
/// triangle at the line between the images of the vertex. No test of pairs of faces apart finds them, since they share
/// that line. None where they open along the whole edge, and for an edge without exactly two lanes.
///
/// # Cost
/// Six normals.
fn folded_faces(edge: EdgeRef<'_>) -> Option<(FaceId, FaceId)> {
    let mut lanes = edge.lanes();
    let (Some(a), Some(b), None) = (lanes.next(), lanes.next(), lanes.next()) else {
        return None;
    };
    let tol = floored_tolerance(edge.tolerance());
    let length = edge.curve().eval(edge.t0()).dist(edge.curve().eval(edge.t1()));
    let folds = part_bounds(edge.t0(), edge.t1(), FOLD_PARTS).any(|t| {
        let [na, nb] = [a, b].map(|lane| lane.face().normal(lane.pcurve().eval(t)));
        na.is_same_direction_within(-nb, length, tol)
    });
    folds.then(|| (a.face().id(), b.face().id()))
}

/// Builds the wall where each boundary Edge has an image of positive length on both skins.
fn between(
    world: &mut World,
    sheet: BodyId,
    front: f64,
    behind: f64,
    name: &impl Fn(ThickenCell<'_>) -> Name,
) -> Result<Thickened, ThickenError> {
    let faces: Vec<FaceId> = world.body(sheet).faces().map(|f| f.id()).collect();
    assert!(!faces.is_empty(), "a sheet has a face");
    // The plans of both skins and of every side, before anything changes.
    let plan_of = |distance: f64| -> Result<Option<Plan>, ThickenError> {
        if compare_exact(distance, 0.0, "the signed thickness as given") == Ordering::Equal {
            return Ok(None);
        }
        let plan = skin::planned(world, &faces, &vec![FaceImage::offset(distance); faces.len()])
            .map_err(ThickenError::Skin)?;
        // A skin of no face thickens nothing: where every face vanishes, the first gap is the failure.
        match plan.nothing_left() {
            Some(why) => Err(ThickenError::Skin(why)),
            None => Ok(Some(plan)),
        }
    };
    let plans = [plan_of(front)?, plan_of(-behind)?];
    let layers = [
        Layer {
            plan: plans[0].as_ref(),
        },
        Layer {
            plan: plans[1].as_ref(),
        },
    ];
    let mut boundary: Vec<EdgeId> = Vec::new();
    let mut sides = Vec::new();
    let mut rim: BTreeSet<VertexId> = BTreeSet::new();
    for &face in &faces {
        for lane in world.face(face).lanes() {
            let edge = lane.edge();
            if edge.lanes().count() == 1 && !boundary.contains(&edge.id()) {
                boundary.push(edge.id());
                let images = [layers[0].edge(edge)?, layers[1].edge(edge)?];
                let images = images
                    .each_ref()
                    .map(|(curve, range)| SideImage::keeping(curve, *range));
                sides.push(side_plan(lane, images, |v| {
                    layers.each_ref().map(|l| l.end(world, v, edge))
                })?);
                rim.extend([edge.start(), edge.end()].into_iter().flatten().map(|v| v.id()));
            }
        }
    }
    let mut cones = Vec::new();
    for &vertex in &rim {
        cones.extend(cone_plans(world, vertex, &layers)?);
    }
    // Keep the sheet until the complete boundary, including the sides, passes the crossing test.
    let before = world.clone();
    let body_name = world.body(sheet).name().clone();
    let skins: Vec<Option<Skin>> = plans
        .iter()
        .enumerate()
        .map(|(k, plan)| {
            plan.as_ref().map(|plan| {
                skin::built(world, plan, BodyKind::Sheet, |cell| match cell {
                    SkinCell::Body => body_name.clone(),
                    SkinCell::Face(_, source) if k == 0 => name(ThickenCell::Front(source)),
                    SkinCell::Face(_, source) => name(ThickenCell::Behind(source)),
                    SkinCell::Step(_, source) => name(ThickenCell::Side {
                        edge: None,
                        name: source,
                    }),
                })
            })
        })
        .collect();
    skin::faces_hold(world, skins.iter().flatten()).map_err(ThickenError::Skin)?;
    let layer_body = |k: usize| skins[k].as_ref().map_or(sheet, |skin| skin.body);
    let behind_shells: Vec<_> = world.body(layer_body(1)).shells().map(|shell| shell.id()).collect();
    for shell in behind_shells {
        world.reverse_shell(shell);
    }
    let solid = world.add_body(BodyKind::Solid, body_name);
    let shell = world.add_shell(solid);
    for k in 0..2 {
        let moved: Vec<FaceId> = world.body(layer_body(k)).faces().map(|f| f.id()).collect();
        for face in moved {
            world.move_face(face, shell);
        }
    }
    let edge_in = |skins: &[Option<Skin>], k: usize, edge: EdgeId| {
        skins[k].as_ref().map_or(edge, |skin| {
            skin.edges
                .iter()
                .find(|(old, _)| *old == edge)
                .expect("every edge of the sheet has an image in a skin")
                .1
        })
    };
    let vertex_in = |skins: &[Option<Skin>], k: usize, vertex: VertexId, point: usize| {
        skins[k].as_ref().map_or(vertex, |skin| {
            skin.points
                .iter()
                .find(|(old, _)| *old == (vertex, point))
                .expect("every point of a vertex of the sheet has an image in a skin")
                .1
        })
    };
    // The edges between the images of the vertices of the boundary, each made once.
    let mut between: Vec<(Line, EdgeId)> = Vec::new();
    let mut line = |world: &mut World, key: Line, tol: f64| {
        if let Some(&(_, edge)) = between.iter().find(|(k, _)| *k == key) {
            return edge;
        }
        let (vertex, [front, back]) = key;
        let (low, high) = (vertex_in(&skins, 1, vertex, back), vertex_in(&skins, 0, vertex, front));
        let (curve, length) = line_between(world.vertex(low).point(), world.vertex(high).point())
            .expect("planned between two images apart");
        let edge = world.add_edge(curve, 0.0, length, Some(low), Some(high), Some(tol), None);
        between.push((key, edge));
        edge
    };
    let mut made = Vec::with_capacity(sides.len() + cones.len());
    for side in sides {
        let old = world.edge(side.edge);
        let side_name = name(ThickenCell::Side {
            edge: Some(side.edge),
            name: old.name(),
        });
        let tol = floored_tolerance(larger_tolerance(old.tolerance(), side.deviation));
        let images = [0, 1].map(|k| edge_in(&skins, k, side.edge));
        let lines: Vec<EdgeId> = side
            .ends
            .into_iter()
            .flatten()
            .map(|key| line(world, key, tol))
            .collect();
        let edge = side.edge;
        let face = side.build(world, shell, side_name, images, &lines);
        made.push((face, SkinFace::Step(edge)));
    }
    debug_assert_eq!(made.len(), boundary.len(), "a side face per boundary edge");
    for cone in cones {
        let corner = skins[cone.layer]
            .as_ref()
            .and_then(|skin| skin.corners.iter().find(|(key, _)| *key == (cone.vertex, cone.corner)))
            .expect("a new edge of a skin that splits")
            .1;
        let tol = floored_tolerance(cone.deviation);
        let [first, second] = cone.lines.map(|key| line(world, key, tol));
        let [on_corner, on_first, on_second] = cone.pcurves;
        // The face runs the edge against the face of the skin that has it: up the line to its first point, along it,
        // and back down the other line where the skin runs it against its curve; else the other way round. The face
        // faces the side about which that loop turns. A line runs from the layer behind to the one in front.
        let in_skin = world
            .edge(corner)
            .lanes()
            .next()
            .expect("an edge of a face of the skin")
            .direction();
        let ahead = in_skin == Direction::Against;
        let facing = if ahead == cone.turns {
            Facing::Outward
        } else {
            Facing::Inward
        };
        let up = if cone.layer == 0 {
            Direction::Along
        } else {
            Direction::Against
        };
        let lanes = if ahead {
            vec![
                LaneSpec {
                    edge: first,
                    direction: up,
                    pcurve: on_first,
                },
                LaneSpec {
                    edge: corner,
                    direction: Direction::Along,
                    pcurve: on_corner,
                },
                LaneSpec {
                    edge: second,
                    direction: opposite(up),
                    pcurve: on_second,
                },
            ]
        } else {
            vec![
                LaneSpec {
                    edge: second,
                    direction: up,
                    pcurve: on_second,
                },
                LaneSpec {
                    edge: corner,
                    direction: Direction::Against,
                    pcurve: on_corner,
                },
                LaneSpec {
                    edge: first,
                    direction: opposite(up),
                    pcurve: on_first,
                },
            ]
        };
        let adjacent = world
            .edge(corner)
            .faces()
            .next()
            .expect("a corner belongs to the split skin")
            .id();
        let source = skins[cone.layer]
            .as_ref()
            .and_then(|skin| skin.source(adjacent))
            .expect("a cone continues the Face at the split");
        let lanes = chained(world, &cone.surface, facing, lanes);
        let face = world.add_face(
            shell,
            cone.surface,
            facing,
            name(ThickenCell::Side { edge: None, name: None }),
            None,
            vec![LoopSpec { lanes }],
        );
        made.push((face, source));
    }
    let folded = || between.iter().find_map(|&(_, edge)| folded_faces(world.edge(edge)));
    let crossing = world.body(solid).crossing_faces().or_else(folded).map(|(a, b)| {
        let source = |face| {
            made.iter()
                .find(|(id, _)| *id == face)
                .map(|&(_, source)| source)
                .or_else(|| skins.iter().flatten().find_map(|skin| skin.source(face)))
                .unwrap_or(SkinFace::Image(face))
        };
        SkinError::Crosses(source(a), source(b))
    });
    // The bodies the faces came from are empty now, or, where both skins are new, hold the sheet that is used up.
    for skin in skins.iter().flatten() {
        world.remove_body(skin.body);
    }
    world.remove_body(sheet);
    world.regroup_shells(solid);
    if let Some(error) = crossing {
        if faces.len() == 1
            && let Some(body) = turns::unite(world, solid)
        {
            return Ok(Thickened {
                body,
                edges: between
                    .into_iter()
                    .map(|(_, edge)| edge)
                    .filter(|&edge| world.edges().try_get(edge).is_some())
                    .collect(),
            });
        }
        *world = before;
        return Err(ThickenError::Skin(error));
    }
    Ok(Thickened {
        body: solid,
        edges: between.into_iter().map(|(_, edge)| edge).collect(),
    })
}
