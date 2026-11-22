//! Thickening a sheet: the solid between two skins of it ([`crate::skin`]), the one in front of its faces by `front`
//! and the one behind them by `behind` (a skin at 0 is the sheet itself), closed by a side face per boundary edge:
//! the ruled surface the normal of the face sweeps along the edge, C(t) + s · n(t).
//!
//! | Of the sheet | What becomes of it |
//! |---|---|
//! | a face | two faces, one per skin; the one behind faces the other way. For a skin at 0 it is the face of the sheet itself |
//! | a boundary edge | a side face between its two images |
//! | a vertex of the boundary | an edge between its two images: the line between them, which has to lie on both side faces beside it |
//! | an edge or a vertex inside | nothing of its own: both skins have it |
//!
//! **The side face** is in general a fit of the ruled surface. Special cases, each taken only where its boundary lies
//! on it and it meets the ruled surface where that is measured:
//!
//! | Boundary edge | Side surface |
//! |---|---|
//! | its rulings lie in one plane: a line on a flat face, a circle or a ruling of a cylinder | the plane |
//! | a circle whose normal turns with it about its axis | the cylinder or the cone about that axis |
//! | the normal is the same along it: any edge of a flat face | the extrusion of the edge along the normal |
//!
//! Everything is planned before the world changes ([`thicken`]); a failure leaves it as it was.

use std::cmp::Ordering;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Curve, CurveEval, PCurve, Surface, SurfaceEval};
use pm_naming::Name;
use pm_numerics::{Box2, Vec3, compare_exact, floored_tolerance, larger_tolerance};
use pm_oriented_geometry::prelude::*;
use pm_topology::{
    BodyId, BodyKind, Direction, EdgeId, EdgeRef, FaceId, Facing, LaneRef, LaneSpec, LoopSpec, VertexId, World,
};

use crate::ruled::{SideMiss, line_between, normal_along, ruled_side};
use crate::skin::{self, Plan, Skin, SkinCell, SkinError};

/// Why a sheet has no solid of a thickness.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ThickenError {
    /// A skin of the sheet fails.
    Skin(SkinError),
    /// The line between the two images of the vertex does not lie on a side face beside it: the sides of the solid do
    /// not close there with a straight edge.
    SidesDoNotClose(VertexId),
    /// The side face at the boundary edge cannot be built: the ruled surface along it has no fit, an image of the edge
    /// does not lie on it, or the edge starts and ends at one vertex.
    SideFails(EdgeId),
}

/// What of a thickened sheet gets a name from the caller.
#[derive(Clone, Copy, Debug)]
pub enum ThickenCell<'a> {
    /// The face in front of the face of this name.
    Front(&'a Name),
    /// The face behind the face of this name.
    Behind(&'a Name),
    /// The side face at the boundary edge of this name, if it has one.
    Side(Option<&'a Name>),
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
    /// The signed distance of the skin along the normals of the faces.
    distance: f64,
}

impl Layer<'_> {
    /// The image of `edge`: its curve, the range of the image on it, and whether the curve runs against the old one.
    fn edge(&self, edge: EdgeRef<'_>) -> (Curve, (f64, f64), bool) {
        match self.plan {
            Some(plan) => {
                let (curve, range, reversed) = plan.edge(edge.id());
                (curve.clone(), range, reversed)
            }
            None => (edge.curve().clone(), (edge.t0(), edge.t1()), false),
        }
    }

    /// The image of `vertex`.
    fn vertex(&self, world: &World, vertex: VertexId) -> Vec3 {
        match self.plan {
            Some(plan) => plan.vertex(vertex),
            None => world.vertex(vertex).point(),
        }
    }
}

/// The side face at a boundary edge.
struct SidePlan {
    edge: EdgeId,
    /// The direction of the lane of the edge in the sheet as it was given.
    direction: Direction,
    surface: Surface,
    facing: Facing,
    /// The curves of the image in front and of the image behind on the surface.
    images: [PCurve; 2],
    /// The curves on the surface of the lines between the images of the vertex the lane of the edge starts at and of
    /// the one it ends at, each from behind to the front; none for a ring.
    lines: Option<[PCurve; 2]>,
    /// How far the boundary of the face may lie from the surface.
    deviation: f64,
}

/// The side face at the boundary edge of `lane` between the two layers ([`SidePlan`]): the ruled side
/// ([`ruled_side`]) on which the two images of the edge and the lines between the images of its vertices lie within
/// the tolerance.
///
/// # Errors
/// [`ThickenError::SidesDoNotClose`] where the images lie on a candidate but a line between the images of a vertex
/// does not; [`ThickenError::SideFails`] where no candidate holds the images, or the edge starts and ends at one
/// vertex.
fn side_plan(world: &World, lane: LaneRef<'_>, layers: &[Layer<'_>; 2]) -> Result<SidePlan, ThickenError> {
    let edge = lane.edge();
    let fails = ThickenError::SideFails(edge.id());
    let ends = match (edge.start(), edge.end()) {
        (Some(start), Some(end)) if start.id() == end.id() => return Err(fails),
        (Some(start), Some(end)) => Some([start.id(), end.id()]),
        _ => None,
    };
    let tol = floored_tolerance(edge.tolerance());
    let images = [layers[0].edge(edge), layers[1].edge(edge)];
    // The lines between the images of the vertices, in the order the lane runs through them.
    let mut lines: Vec<(VertexId, (Curve, f64))> = Vec::with_capacity(2);
    if let Some(ends) = ends {
        let ordered = match lane.direction() {
            Direction::Along => ends,
            Direction::Against => [ends[1], ends[0]],
        };
        for vertex in ordered {
            let line = line_between(layers[1].vertex(world, vertex), layers[0].vertex(world, vertex))
                .ok_or(ThickenError::SidesDoNotClose(vertex))?;
            lines.push((vertex, line));
        }
    }
    // The range of the edge the side has to hold: that of the edge and of both images, which share its parameter
    // where they are images of it.
    let (behind, front) = (layers[1].distance, layers[0].distance);
    let range = (edge.t0(), edge.t1());
    let on_images: Vec<(&Curve, (f64, f64))> = images.iter().map(|(curve, over, _)| (curve, *over)).collect();
    let closing: Vec<(&Curve, (f64, f64))> = lines.iter().map(|(_, (line, length))| (line, (0.0, *length))).collect();
    // The face faces away from the sheet: against the direction into the face of the edge.
    let facing = |surface: &Surface, region: Box2| {
        let middle = (range.0 + range.1) / 2.0;
        let at = edge.curve().eval(middle) + normal_along(lane, middle) * ((behind + front) / 2.0);
        let (uv, _) = surface.project(at, region);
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
    let side =
        ruled_side(lane, range, (behind, front), &on_images, &closing, tol, facing).map_err(|miss| match miss {
            SideMiss::Images => fails,
            SideMiss::Closing(k) => ThickenError::SidesDoNotClose(lines[k].0),
        })?;
    let [first, second] = <[PCurve; 2]>::try_from(side.images).expect("two images");
    Ok(SidePlan {
        edge: edge.id(),
        direction: lane.direction(),
        surface: side.surface,
        facing: side.facing,
        images: [first, second],
        lines: <[PCurve; 2]>::try_from(side.closing).ok(),
        deviation: side.deviation,
    })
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
    let faces: Vec<FaceId> = world.body(sheet).faces().map(|f| f.id()).collect();
    assert!(!faces.is_empty(), "a sheet has a face");
    // The plans of both skins and of every side, before anything changes.
    let plan_of = |distance: f64| -> Result<Option<Plan>, ThickenError> {
        if zero(distance) {
            return Ok(None);
        }
        skin::planned(world, &faces, &vec![distance; faces.len()])
            .map(Some)
            .map_err(ThickenError::Skin)
    };
    let plans = [plan_of(front)?, plan_of(-behind)?];
    let layers = [
        Layer {
            plan: plans[0].as_ref(),
            distance: front,
        },
        Layer {
            plan: plans[1].as_ref(),
            distance: -behind,
        },
    ];
    let mut boundary: Vec<EdgeId> = Vec::new();
    let mut sides = Vec::new();
    for &face in &faces {
        for lane in world.face(face).lanes() {
            let edge = lane.edge();
            if edge.lanes().count() == 1 && !boundary.contains(&edge.id()) {
                boundary.push(edge.id());
                sides.push(side_plan(world, lane, &layers)?);
            }
        }
    }
    // Everything is known: the skins are built, the layer behind turned around, and the sides added between them.
    let body_name = world.body(sheet).name().clone();
    let skins: Vec<Option<Skin>> = plans
        .iter()
        .enumerate()
        .map(|(k, plan)| {
            plan.as_ref().map(|plan| {
                skin::built(world, plan, BodyKind::Sheet, |cell| match cell {
                    SkinCell::Body => body_name.clone(),
                    SkinCell::Face(source) if k == 0 => name(ThickenCell::Front(source)),
                    SkinCell::Face(source) => name(ThickenCell::Behind(source)),
                    SkinCell::Step(source) => name(ThickenCell::Side(source)),
                })
            })
        })
        .collect();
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
    let vertex_in = |skins: &[Option<Skin>], k: usize, vertex: VertexId| {
        skins[k].as_ref().map_or(vertex, |skin| {
            skin.vertices
                .iter()
                .find(|(old, _)| *old == vertex)
                .expect("every vertex of the sheet has an image in a skin")
                .1
        })
    };
    // The edges between the images of the vertices of the boundary, each made once.
    let mut between: Vec<(VertexId, EdgeId)> = Vec::new();
    let mut made = Vec::with_capacity(sides.len());
    for side in sides {
        // The direction of the lane as planned: the layer behind is turned around by now.
        let old = world.edge(side.edge);
        let (direction, source) = (side.direction, old.name().cloned());
        let ends = match (old.start(), old.end()) {
            (Some(start), Some(end)) => Some(match direction {
                Direction::Along => [start.id(), end.id()],
                Direction::Against => [end.id(), start.id()],
            }),
            _ => None,
        };
        let tol = floored_tolerance(larger_tolerance(old.tolerance(), side.deviation));
        let reversed = [0, 1].map(|k| layers[k].edge(old).2);
        // In its skin the image runs as the lane does, turned where its curve runs against the old one.
        let in_skin = |k: usize| if reversed[k] { opposite(direction) } else { direction };
        let images = [0, 1].map(|k| edge_in(&skins, k, side.edge));
        let mut lines = Vec::with_capacity(2);
        for vertex in ends.into_iter().flatten() {
            let found = between.iter().find(|(v, _)| *v == vertex).map(|(_, edge)| *edge);
            let edge = match found {
                Some(edge) => edge,
                None => {
                    let (low, high) = (vertex_in(&skins, 1, vertex), vertex_in(&skins, 0, vertex));
                    let (curve, length) = line_between(world.vertex(low).point(), world.vertex(high).point())
                        .expect("planned between two images apart");
                    let edge = world.add_edge(curve, 0.0, length, Some(low), Some(high), Some(tol), None);
                    between.push((vertex, edge));
                    edge
                }
            };
            lines.push(edge);
        }
        let [in_front, at_back] = side.images;
        let loops = match (lines.as_slice(), side.lines) {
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
        let face = world.add_face(
            shell,
            side.surface,
            side.facing,
            name(ThickenCell::Side(source.as_ref())),
            None,
            loops,
        );
        made.push(face);
    }
    debug_assert_eq!(made.len(), boundary.len(), "a side face per boundary edge");
    // The bodies the faces came from are empty now, or, where both skins are new, hold the sheet that is used up.
    for skin in skins.iter().flatten() {
        world.remove_body(skin.body);
    }
    world.remove_body(sheet);
    world.regroup_shells(solid);
    Ok(Thickened {
        body: solid,
        edges: between.into_iter().map(|(_, edge)| edge).collect(),
    })
}
