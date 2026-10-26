//! The sweep of a planar profile along a vector, built as a product of the profile with the path.
//!
//! | Profile | × vertex `Start` or `End` of the path | × edge of the path |
//! |---|---|---|
//! | vertex | vertex (bottom or top) | edge (side edge, a line) |
//! | edge | edge (bottom or top) | face (side face) |
//! | face | face (cap) | the volume, no object of its own |

use std::collections::{BTreeMap, BTreeSet};

use pm_geometric_algorithms::LoopPiece;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Curve, CurveEval, Line, PCurve, Surface, SurfaceEval};
use pm_naming::Name;
use pm_numerics::{LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, Transform, Vec2, Vec3, atan2};
use pm_oriented_geometry::prelude::*;
use pm_topology::{
    BodyId, BodyKind, Direction, EdgeId, FaceId, Facing, LaneId, LaneSpec, LoopSpec, ShellId, VertexId, World,
};
use pm_trace::{Module, Span, Trace};

/// An end of the path of a sweep.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum SweepEnd {
    /// The start of the path; for an extrusion the profile in its place.
    Start,
    /// The end of the path; for an extrusion the profile moved by the vector.
    End,
}

/// What an object of the result arises from: an object of the profile times an object of the path. The IDs are those
/// of the profile, which lies in the same world as the result.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum SweepCell {
    /// Edge × edge of the path: a side face.
    Side(EdgeId),
    /// Face × vertex of the path: a cap.
    Cap(FaceId, SweepEnd),
    /// Vertex × edge of the path: a side edge.
    Rail(VertexId),
    /// Edge × vertex of the path: the copy of the edge at the bottom or the top.
    EdgeCopy(EdgeId, SweepEnd),
    /// Vertex × vertex of the path: the copy of the vertex at the bottom or the top.
    VertexCopy(VertexId, SweepEnd),
}

/// Why a sweep fails.
///
/// Only `TooShort` can arise from a valid feature; the others are violations of the contract by the caller, which a
/// feature treats as a bug.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SweepError {
    /// The profile is not a sheet of exactly one face on a plane.
    NotPlanarSheet,
    /// The height of the vector over the plane lies below the minimum size; the measured height with sign.
    TooShort(f64),
    /// The callback gave no name for a face.
    Unnamed(SweepCell),
}

/// The profile of a sweep, gathered over the loops of its face.
struct Profile {
    face: FaceId,
    facing: Facing,
    plane: Surface,
    /// The lanes, loop by loop.
    loops: Vec<Vec<LaneId>>,
    /// The edges in the order they first occur.
    edges: Vec<EdgeId>,
    /// The vertices in the order they first occur at the edges.
    vertices: Vec<VertexId>,
    /// Per vertex the lane that ends there and the lane that starts there, in the loop of their first occurrence.
    joins: BTreeMap<VertexId, (LaneId, LaneId)>,
}

/// The part of the sweep built so far, for the caps and the side faces: the translation, the vector and the maps from
/// the profile to the copies and side edges.
struct Sweep {
    shell: ShellId,
    vector: Vec3,
    up: bool,
    shift: Transform,
    bottom_edge: BTreeMap<EdgeId, EdgeId>,
    top_edge: BTreeMap<EdgeId, EdgeId>,
    rail: BTreeMap<VertexId, EdgeId>,
}

/// The profile of `body` if it is a sheet of one face on a plane.
fn profile(world: &World, body: BodyId) -> Option<Profile> {
    let b = world.body(body);
    if b.kind() != BodyKind::Sheet {
        return None;
    }
    let mut faces = b.faces();
    let face = faces.next()?;
    if faces.next().is_some() || !matches!(face.surface(), Surface::Plane(_)) {
        return None;
    }
    let mut loops = Vec::new();
    let mut edges = Vec::new();
    let mut vertices = Vec::new();
    let mut seen_edges = BTreeSet::new();
    let mut seen_vertices = BTreeSet::new();
    let mut joins = BTreeMap::new();
    for lp in face.loops() {
        let lanes: Vec<LaneId> = lp.lanes().map(|l| l.id()).collect();
        for lane in lp.lanes() {
            let e = lane.edge();
            if seen_edges.insert(e.id()) {
                edges.push(e.id());
                for v in [e.start(), e.end()].into_iter().flatten() {
                    if seen_vertices.insert(v.id()) {
                        vertices.push(v.id());
                    }
                }
            }
            if let Some(v) = lane.end_vertex() {
                joins.entry(v.id()).or_insert((lane.id(), lane.next().id()));
            }
        }
        loops.push(lanes);
    }
    Some(Profile {
        face: face.id(),
        facing: face.facing(),
        plane: face.surface().clone(),
        loops,
        edges,
        vertices,
        joins,
    })
}

/// The minimum size of the sweep: [`MIN_FEATURE_FACTOR`] times the largest tolerance of the profile, at least times
/// the linear resolution.
fn minimum_size(world: &World, p: &Profile) -> f64 {
    let edges = p.edges.iter().map(|&e| world.edge(e).tolerance());
    let vertices = p.vertices.iter().map(|&v| world.vertex(v).tolerance());
    MIN_FEATURE_FACTOR * edges.chain(vertices).fold(LINEAR_RESOLUTION, f64::max)
}

/// True if the two edges of the profile at the vertex join tangentially: the angle between the tangents of the lane
/// that ends there and the lane that starts there, times the length of the shorter edge, at most the tolerance of the
/// vertex.
fn is_smooth(world: &World, vertex: VertexId, (incoming, outgoing): (LaneId, LaneId)) -> bool {
    let (a, b) = (world.lane(incoming), world.lane(outgoing));
    let ta = a.tangent(a.range().1);
    let tb = b.tangent(b.range().0);
    let angle = atan2(ta.cross(tb).length(), ta.dot(tb));
    let length = |e: pm_topology::EdgeRef<'_>| {
        e.curve()
            .length(e.t0(), e.t1())
            .expect("the length of an analytic curve over a finite range converges")
    };
    let shorter = length(a.edge()).min(length(b.edge()));
    angle * shorter <= world.vertex(vertex).tolerance()
}

/// See [`crate::OperationsWorld::extrude`].
pub(crate) fn extrude(
    world: &mut World,
    profile_body: BodyId,
    vector: Vec3,
    body: Name,
    mut name: impl FnMut(&World, SweepCell) -> Option<Name>,
) -> Result<BodyId, SweepError> {
    Trace::span(Span::Extrude, Module::Operations, || {
        let p = profile(world, profile_body).ok_or(SweepError::NotPlanarSheet)?;
        let normal = world.face(p.face).normal(Vec2::ZERO);
        let height = vector.dot(normal);
        if height.abs() < minimum_size(world, &p) {
            return Err(SweepError::TooShort(height));
        }
        let mut face_name = |cell: SweepCell| name(world, cell).ok_or(SweepError::Unnamed(cell));
        let start_cap = face_name(SweepCell::Cap(p.face, SweepEnd::Start))?;
        let end_cap = face_name(SweepCell::Cap(p.face, SweepEnd::End))?;
        let mut sides = BTreeMap::new();
        for &e in &p.edges {
            sides.insert(e, face_name(SweepCell::Side(e))?);
        }
        let up = height > 0.0;
        let shift = Transform::from_translation(vector);
        let result = world.add_body(BodyKind::Solid, body);
        let shell = world.add_shell(result);
        let mut bottom_vertex = BTreeMap::new();
        let mut top_vertex = BTreeMap::new();
        for &v in &p.vertices {
            let (point, tol) = (world.vertex(v).point(), world.vertex(v).tol());
            let bottom = world.add_vertex(point, tol, name(world, SweepCell::VertexCopy(v, SweepEnd::Start)));
            bottom_vertex.insert(v, bottom);
            let top = world.add_vertex(
                shift.apply_point(point),
                tol,
                name(world, SweepCell::VertexCopy(v, SweepEnd::End)),
            );
            top_vertex.insert(v, top);
        }
        let mut sweep = Sweep {
            shell,
            vector,
            up,
            shift,
            bottom_edge: BTreeMap::new(),
            top_edge: BTreeMap::new(),
            rail: BTreeMap::new(),
        };
        for &e in &p.edges {
            let data = world.edge(e).data().clone();
            let at = |map: &BTreeMap<VertexId, VertexId>, v: Option<VertexId>| v.map(|v| map[&v]);
            let bottom = world.add_edge(
                data.curve().clone(),
                data.t0(),
                data.t1(),
                at(&bottom_vertex, data.start()),
                at(&bottom_vertex, data.end()),
                data.tol(),
                name(world, SweepCell::EdgeCopy(e, SweepEnd::Start)),
            );
            let top = world.add_edge(
                data.curve().transformed(&shift),
                data.t0(),
                data.t1(),
                at(&top_vertex, data.start()),
                at(&top_vertex, data.end()),
                data.tol(),
                name(world, SweepCell::EdgeCopy(e, SweepEnd::End)),
            );
            sweep.bottom_edge.insert(e, bottom);
            sweep.top_edge.insert(e, top);
        }
        let length = vector.length();
        let direction = vector * (1.0 / length);
        for &v in &p.vertices {
            let (point, tol) = (world.vertex(v).point(), world.vertex(v).tol());
            let line = Curve::Line(Line::new(point, direction));
            let rail = world.add_edge(
                line,
                0.0,
                length,
                Some(bottom_vertex[&v]),
                Some(top_vertex[&v]),
                tol,
                name(world, SweepCell::Rail(v)),
            );
            let smooth = p.joins.get(&v).is_some_and(|&join| is_smooth(world, v, join));
            if smooth {
                world.edge_mut(rail).set_smooth(true);
            }
            sweep.rail.insert(v, rail);
        }
        sweep.add_cap(world, &p, SweepEnd::Start, up, start_cap);
        sweep.add_cap(world, &p, SweepEnd::End, !up, end_cap);
        for lanes in &p.loops {
            for &lane in lanes {
                let edge = world.lane(lane).edge().id();
                sweep.add_side(world, lane, sides[&edge].clone());
            }
        }
        Ok(result)
    })
}

impl Sweep {
    /// The copy of the profile face at the bottom (`Start`) or the top (`End`), named `name`: the plane of the profile
    /// or the plane moved, loops of the copied edges with the curves of the lanes of the profile. `reversed` switches
    /// the facing, reverses every loop and switches every direction, as reversing a shell does.
    fn add_cap(&self, world: &mut World, p: &Profile, end: SweepEnd, reversed: bool, name: Name) {
        let (surface, edges) = match end {
            SweepEnd::Start => (p.plane.clone(), &self.bottom_edge),
            SweepEnd::End => (p.plane.transformed(&self.shift), &self.top_edge),
        };
        let loops = p
            .loops
            .iter()
            .map(|lanes| {
                let mut specs: Vec<LaneSpec> = lanes
                    .iter()
                    .map(|&l| {
                        let lane = world.lane(l);
                        LaneSpec {
                            edge: edges[&lane.edge().id()],
                            direction: if reversed {
                                lane.direction().reversed()
                            } else {
                                lane.direction()
                            },
                            pcurve: lane.pcurve().clone(),
                        }
                    })
                    .collect();
                if reversed {
                    specs.reverse();
                }
                LoopSpec { lanes: specs }
            })
            .collect();
        let facing = if reversed { p.facing.reversed() } else { p.facing };
        world.add_face(self.shell, surface, facing, name, None, loops);
    }

    /// The side face of the edge of `lane`, named `name`. The edge swept along the vector gives the surface and the
    /// curves of its rims in the parameter plane, exact from the construction. With `bottom` the direction of the
    /// bottom copy (the lane's direction if up, reversed otherwise) and a, b the vertices at its start and end, the
    /// loop runs: bottom copy in `bottom`, side edge at b up, top copy reversed, side edge at a down. A ring edge gives
    /// two loops, the bottom and the top copy. The curves of every loop are aligned on the swept surface (without
    /// effect on a plane; on a cylinder from an arc it normalizes the start).
    fn add_side(&self, world: &mut World, lane: LaneId, name: Name) {
        let l = world.lane(lane);
        let e = l.edge();
        let edge = e.id();
        let extruded = e.curve().extrude(self.vector, e.tolerance());
        let bottom = if self.up {
            l.direction()
        } else {
            l.direction().reversed()
        };
        let top = bottom.reversed();
        let length = self.vector.length();
        let lane_spec = |edge, direction, pcurve: PCurve| LaneSpec {
            edge,
            direction,
            pcurve,
        };
        let loops = match (e.start(), e.end()) {
            (Some(start), Some(end)) => {
                let (a, b, ta, tb) = match bottom {
                    Direction::Along => (start.id(), end.id(), e.t0(), e.t1()),
                    Direction::Against => (end.id(), start.id(), e.t1(), e.t0()),
                };
                vec![vec![
                    (
                        lane_spec(self.bottom_edge[&edge], bottom, extruded.start.clone()),
                        e.t0(),
                        e.t1(),
                    ),
                    (
                        lane_spec(self.rail[&b], Direction::Along, extruded.side(tb)),
                        0.0,
                        length,
                    ),
                    (
                        lane_spec(self.top_edge[&edge], top, extruded.end.clone()),
                        e.t0(),
                        e.t1(),
                    ),
                    (
                        lane_spec(self.rail[&a], Direction::Against, extruded.side(ta)),
                        0.0,
                        length,
                    ),
                ]]
            }
            _ => vec![
                vec![(
                    lane_spec(self.bottom_edge[&edge], bottom, extruded.start.clone()),
                    e.t0(),
                    e.t1(),
                )],
                vec![(
                    lane_spec(self.top_edge[&edge], top, extruded.end.clone()),
                    e.t0(),
                    e.t1(),
                )],
            ],
        };
        let along = l.direction() == Direction::Along;
        let facing = if along == self.up {
            Facing::Outward
        } else {
            Facing::Inward
        };
        let facing = if extruded.normal_reversed {
            facing.reversed()
        } else {
            facing
        };
        let surface = extruded.surface;
        let loops = loops.into_iter().map(|pieces| aligned(&surface, pieces)).collect();
        world.add_face(self.shell, surface, facing, name, None, loops);
    }
}

/// The loop with the curves of its lanes aligned on `surface` so that they form a chain.
fn aligned(surface: &Surface, pieces: Vec<(LaneSpec, f64, f64)>) -> LoopSpec {
    let loop_pieces: Vec<LoopPiece> = pieces
        .iter()
        .map(|(spec, t0, t1)| LoopPiece {
            pcurve: spec.pcurve.clone(),
            t0: *t0,
            t1: *t1,
            reversed: spec.direction == Direction::Against,
        })
        .collect();
    let curves = surface.align_loop(&loop_pieces);
    let lanes = pieces
        .into_iter()
        .zip(curves)
        .map(|((spec, _, _), pcurve)| LaneSpec { pcurve, ..spec })
        .collect();
    LoopSpec { lanes }
}
