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
use std::sync::Arc;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{
    Cone, Curve, CurveEval, Cylinder, ExtrusionSurface, Frame, Line, NurbsSurface, PCurve, PCurveEval, Plane, Surface,
    SurfaceEval,
};
use pm_naming::Name;
use pm_numerics::{
    Box2, Comparison, LINEAR_RESOLUTION, Vec3, atan2, classify, compare_exact, floored_tolerance, larger_tolerance,
    part_bound,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{
    BodyId, BodyKind, Direction, EdgeId, EdgeRef, FaceId, Facing, LaneRef, LaneSpec, LoopSpec, VertexId, World,
};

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

/// The places along a boundary edge and across the thickness at which a side surface is measured against the ruled
/// surface: four parts, the ends, the middle and the quarters.
const SIDE_PLACES: usize = 4;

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

/// The line between the two images of a vertex of the boundary, from behind to the front, over [0, its length].
fn line_between(behind: Vec3, front: Vec3) -> Option<(Curve, f64)> {
    let along = (front - behind).normalized()?;
    Some((Curve::Line(Line::new(behind, along)), front.dist(behind)))
}

/// The normal of the face of `lane` at the parameter `t` of its edge, on the side the face faces.
fn normal_along(lane: LaneRef<'_>, t: f64) -> Vec3 {
    let uv = lane.pcurve().eval(t);
    let face = lane.face();
    let sign = match face.facing() {
        Facing::Outward => 1.0,
        Facing::Inward => -1.0,
    };
    face.surface().normal(uv.x, uv.y) * sign
}

/// The kinds of side surfaces, the special cases before the general one ([`candidate`]).
#[derive(Clone, Copy, Debug)]
enum SideKind {
    /// The plane of a ruling and of the tangent of the edge there.
    Plane,
    /// The cylinder or the cone about the axis of a circle.
    AboutAxis,
    /// The extrusion of the edge along its normal.
    Extrusion,
    /// The fit of the ruled surface.
    Fit,
}

impl SideKind {
    /// All kinds, in the order they are tried: the special cases, each the ruled surface where it holds, then the
    /// fit of it, which every edge has.
    const ALL: [SideKind; 4] = [SideKind::Plane, SideKind::AboutAxis, SideKind::Extrusion, SideKind::Fit];
}

/// The side surface of the kind `kind` at the boundary edge of `lane` between the distances `behind` and `front`
/// along the normal, over the parameters [t0, t1] of the edge; none where the edge has none of that kind. A candidate
/// is only a proposal: whoever takes one measures it ([`side_plan`]).
///
/// # Cost
/// O(1) for the special cases; a fit of a surface for the general one.
fn candidate(kind: SideKind, lane: LaneRef<'_>, (t0, t1): (f64, f64), (behind, front): (f64, f64)) -> Option<Surface> {
    let edge = lane.edge();
    let curve = edge.curve();
    let middle = (t0 + t1) / 2.0;
    let (at, normal) = (curve.eval(middle), normal_along(lane, middle));
    match kind {
        SideKind::Plane => {
            let across = curve.derivatives(middle, 1).at(1).cross(normal).normalized()?;
            Some(Surface::Plane(Plane::new(Frame::new(at, across, normal)?)))
        }
        SideKind::AboutAxis => {
            let Curve::Circle(circle) = curve else {
                return None;
            };
            let frame = circle.frame();
            let outwards = (at - frame.origin()).normalized()?;
            let (lean, rise) = (normal.dot(outwards), normal.dot(frame.z()));
            let thickness = front - behind;
            match (
                classify(lean * thickness, LINEAR_RESOLUTION),
                classify(rise * thickness, LINEAR_RESOLUTION),
            ) {
                // The normal runs along the axis: the cylinder of the circle.
                (Comparison::Within, _) => Some(Surface::Cylinder(Cylinder::new(*frame, circle.radius()))),
                // The normal runs away from the axis: the plane of the circle, which is the kind before.
                (_, Comparison::Within) => None,
                // The normal leans: the cone whose rulings run along it, its axis turned so that it opens the way
                // they lean.
                _ => {
                    let opens = compare_exact(
                        lean * rise,
                        0.0,
                        "the product of the two parts of a direction: its sign tells whether they point one way",
                    ) == Ordering::Greater;
                    let axis = if opens { frame.z() } else { -frame.z() };
                    let about = Frame::new(frame.origin(), axis, frame.x())?;
                    Some(Surface::Cone(Cone::new(
                        about,
                        circle.radius(),
                        atan2(lean.abs(), rise.abs()),
                    )))
                }
            }
        }
        SideKind::Extrusion => Some(Surface::Extrusion(Arc::new(ExtrusionSurface::new(
            curve.clone(),
            normal,
        )))),
        SideKind::Fit => {
            let (us, vs) = (curve.spans(t0, t1), vec![behind, front]);
            let ruled = |t: f64, s: f64| Ok(curve.eval(t) + normal_along(lane, t) * s);
            // Along a ring edge the ruled surface closes over the period of the edge, and so does its fit.
            NurbsSurface::fit(us, vs, [edge.is_ring(), false], ruled)
                .ok()
                .map(|(fitted, _)| Surface::Nurbs(Arc::new(fitted)))
        }
    }
}

/// The curve of `curve` over [t0, t1] in the parameter plane of `surface` and how far the curve lies from it; none
/// where it has none.
fn on_side(surface: &Surface, curve: &Curve, (t0, t1): (f64, f64), closed: bool) -> Option<(PCurve, f64)> {
    let pcurve = match surface {
        // In a plane the curve has its curve in closed form, where it lies in the plane at all.
        Surface::Plane(plane) => curve.in_plane(plane, t0, t1)?.0,
        _ => curve.pcurve_on(surface, t0, t1, closed).ok()?.0,
    };
    let off = curve.deviation_on_surface(surface, &pcurve, t0, t1);
    Some((pcurve, off))
}

/// The side face at the boundary edge of `lane` between the two layers ([`SidePlan`]): the first candidate
/// ([`SideKind::ALL`], [`candidate`]) on which the two images of the edge and the lines between the images of its vertices lie within
/// the tolerance, and which meets the ruled surface at [`SIDE_PLACES`] parts along the edge and across the
/// thickness.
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
    let lines = match ends {
        None => None,
        Some(ends) => {
            let ordered = match lane.direction() {
                Direction::Along => ends,
                Direction::Against => [ends[1], ends[0]],
            };
            let mut lines = Vec::with_capacity(2);
            for vertex in ordered {
                let line = line_between(layers[1].vertex(world, vertex), layers[0].vertex(world, vertex))
                    .ok_or(ThickenError::SidesDoNotClose(vertex))?;
                lines.push((vertex, line));
            }
            Some(lines)
        }
    };
    // The range of the edge the side has to hold: that of the edge and of both images, which share its parameter
    // where they are images of it.
    let (behind, front) = (layers[1].distance, layers[0].distance);
    let range = (edge.t0(), edge.t1());
    let mut open: Option<VertexId> = None;
    for kind in SideKind::ALL {
        let Some(surface) = candidate(kind, lane, range, (behind, front)) else {
            continue;
        };
        let closed = ends.is_none();
        let mut on = Vec::with_capacity(2);
        let mut deviation = 0.0;
        for (curve, over, _) in &images {
            let Some((pcurve, off)) = on_side(&surface, curve, *over, closed) else {
                break;
            };
            deviation = larger_tolerance(deviation, off);
            on.push(pcurve);
        }
        let holds = |off: f64| classify(off, tol) != Comparison::Greater;
        if on.len() != 2 || !holds(deviation) {
            continue;
        }
        let mut between = Vec::with_capacity(2);
        let mut missed = None;
        for (vertex, (line, length)) in lines.iter().flatten() {
            match on_side(&surface, line, (0.0, *length), false) {
                Some((pcurve, off)) if holds(off) => {
                    deviation = larger_tolerance(deviation, off);
                    between.push(pcurve);
                }
                _ => {
                    missed = Some(*vertex);
                    break;
                }
            }
        }
        if let Some(vertex) = missed {
            open = open.or(Some(vertex));
            continue;
        }
        // Against the ruled surface, inside the face: where the surface holds the boundary but bulges between, it
        // is not the side.
        let region = on
            .iter()
            .zip(&images)
            .map(|(pcurve, (_, over, _))| pcurve.bounding_box(over.0, over.1))
            .fold(Box2::empty(), |all, part| all.union(&part))
            .expanded(LINEAR_RESOLUTION);
        let region = surface.domain(region).range;
        let meets = (0..=SIDE_PLACES).all(|i| {
            let t = part_bound(range.0, range.1, SIDE_PLACES, i);
            (0..=SIDE_PLACES).all(|j| {
                let s = part_bound(behind, front, SIDE_PLACES, j);
                let ruled = edge.curve().eval(t) + normal_along(lane, t) * s;
                holds(surface.project(ruled, region).1)
            })
        });
        if !meets {
            continue;
        }
        // The face faces away from the sheet: against the direction into the face of the edge.
        let middle = (range.0 + range.1) / 2.0;
        let at = edge.curve().eval(middle) + normal_along(lane, middle) * ((behind + front) / 2.0);
        let (uv, _) = surface.project(at, region);
        let outwards = -lane.inward(middle);
        let facing = match compare_exact(
            surface.normal(uv.x, uv.y).dot(outwards),
            0.0,
            "the normal of a side surface against the direction out of the sheet, which it runs along or against",
        ) {
            Ordering::Greater => Facing::Outward,
            Ordering::Less => Facing::Inward,
            Ordering::Equal => continue,
        };
        let [first, second] = <[PCurve; 2]>::try_from(on).expect("two images");
        return Ok(SidePlan {
            edge: edge.id(),
            direction: lane.direction(),
            surface,
            facing,
            images: [first, second],
            lines: <[PCurve; 2]>::try_from(between).ok(),
            deviation,
        });
    }
    Err(open.map_or(fails, ThickenError::SidesDoNotClose))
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
