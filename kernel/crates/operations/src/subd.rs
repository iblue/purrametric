//! The bodies of a subdivision surface ([`crate::OperationsWorld::subd_bodies`]): one body per component of the complex
//! a cage converts into, its faces on the NURBS surfaces of the complex, its edges on their curves, its vertices at
//! their points.
//!
//! The complex carries geometry and incidences; what the topology needs beyond them follows from three rules.
//!
//! 1. **Facing.** The normal of a surface is `S_u × S_v` and follows the orientation of the faces of the cage. A face is
//!    [`Facing::Outward`] unless the complex marks it reversed, which it does for the faces of a closed component
//!    whose cage has a negative volume: the material then lies on the other side ([`Facing::Inward`]).
//! 2. **Loops.** A loop runs so that the face lies left of it seen from the normal of the face. The sides of a face
//!    are listed counter-clockwise around its knot rectangle, so for a face that faces outward the lanes follow the
//!    listing; for a face that faces inward the lanes follow it backwards, each lane against its listed direction. The
//!    loops of a face are the closed chains of its listed sides: one loop of all sides if the surface has no period,
//!    one loop per listed side if it has a period in one direction (a tube: the ring at each end), none if it has a
//!    period in both (a torus: the face is the whole of its surface).
//! 3. **Lanes.** An edge of the complex runs along the side of the face that owns its curve with rising parameter. A
//!    lane is [`Direction::Along`] the edge where the edge runs in the direction in which the sides are listed. The
//!    curve of a lane in the parameter plane is the straight line of its side, in the direction of the edge and with
//!    the parameter of the curve of the edge: the curve of the edge and the iso-curve of the surface along the side
//!    are one curve, the point at a fraction of the range of the one at the same fraction of the range of the other,
//!    so the line has the speed of the ratio of the two ranges.
//! 4. **Smooth edges.** An edge of the complex that is not sharp (no crease, no boundary, no spoke of a corner without a
//!    cap) is marked smooth: the faces beside it join tangentially along it.

use std::sync::Arc;

use pm_geometry::{Curve, Line2, PCurve, Surface};
use pm_naming::Name;
use pm_numerics::{Vec2, Vec3};
use pm_subd::{Complex, ComplexEdge, ComplexFace, SideEdge};
use pm_topology::{BodyId, BodyKind, Direction, EdgeId, Facing, LaneSpec, LoopSpec, VertexId, World};

/// What [`crate::OperationsWorld::subd_bodies`] asks a name for.
///
/// Every cell is counted in the complex that is converted, so the feature that holds the complex finds in it what the
/// object stands for.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum SubdCell {
    /// The body of the component with this index in [`Complex::components`].
    Body(usize),
    /// The face with this index in [`Complex::faces`].
    Face(usize),
}

/// The number of sides of the knot rectangle of a surface.
const SIDES: usize = 4;

/// See [`crate::OperationsWorld::subd_bodies`].
pub(crate) fn subd_bodies(world: &mut World, complex: &Complex, mut name: impl FnMut(SubdCell) -> Name) -> Vec<BodyId> {
    let mut builder = Builder {
        complex,
        vertices: vec![None; complex.vertices().len()],
        edges: vec![None; complex.edges().len()],
    };
    complex
        .components()
        .iter()
        .enumerate()
        .map(|(index, component)| {
            let kind = if component.closed {
                BodyKind::Solid
            } else {
                BodyKind::Sheet
            };
            let body = world.add_body(kind, name(SubdCell::Body(index)));
            let shell = world.add_shell(body);
            for face in component.faces.clone() {
                let complex_face = &complex.faces()[face];
                let facing = if complex_face.reversed {
                    Facing::Inward
                } else {
                    Facing::Outward
                };
                let loops = builder.loops(world, complex_face, facing);
                world.add_face(
                    shell,
                    Surface::Nurbs(Arc::new(complex_face.surface.clone())),
                    facing,
                    name(SubdCell::Face(face)),
                    None,
                    loops,
                );
            }
            body
        })
        .collect()
}

/// The vertices and edges of the world made so far for the vertices and edges of a complex, by index.
///
/// Invariant: an entry is set exactly where the world holds the object, made when a face first uses it.
struct Builder<'a> {
    complex: &'a Complex,
    vertices: Vec<Option<VertexId>>,
    edges: Vec<Option<EdgeId>>,
}

impl Builder<'_> {
    /// The vertex of the world for vertex `index` of the complex, made at its point without a tolerance on first use.
    fn vertex(&mut self, world: &mut World, index: usize) -> VertexId {
        let point: Vec3 = self.complex.vertices()[index];
        *self.vertices[index].get_or_insert_with(|| world.add_vertex(point, None, None))
    }

    /// The edge of the world for edge `index` of the complex, made on first use: on its curve over its range between its
    /// two vertices, or without vertices for a ring.
    fn edge(&mut self, world: &mut World, index: usize) -> EdgeId {
        if let Some(edge) = self.edges[index] {
            return edge;
        }
        let edge: &ComplexEdge = &self.complex.edges()[index];
        let ends = edge
            .ends
            .map(|[start, end]| [self.vertex(world, start), self.vertex(world, end)]);
        let (t0, t1) = edge.range.ends();
        let id = world.add_edge(
            Curve::Nurbs(Arc::new(edge.curve.clone())),
            t0,
            t1,
            ends.map(|[start, _]| start),
            ends.map(|[_, end]| end),
            None,
            None,
        );
        // The faces beside an edge that is no crease, boundary or spoke of a corner frame continue each other: G1 along
        // the whole edge, C2 between rectangles.
        if !edge.sharp {
            world.edge_mut(id).set_smooth(true);
        }
        self.edges[index] = Some(id);
        id
    }

    /// The loops of `face` that bound it, facing as `facing` (rule 2 of the module).
    fn loops(&mut self, world: &mut World, face: &ComplexFace, facing: Facing) -> Vec<LoopSpec> {
        let periodic = face.surface.u_knots().is_periodic() || face.surface.v_knots().is_periodic();
        let listed: Vec<Vec<(usize, &SideEdge)>> = if periodic {
            face.sides
                .iter()
                .enumerate()
                .filter(|(_, edges)| !edges.is_empty())
                .map(|(side, edges)| edges.iter().map(|used| (side, used)).collect())
                .collect()
        } else {
            vec![
                face.sides
                    .iter()
                    .enumerate()
                    .flat_map(|(side, edges)| edges.iter().map(move |used| (side, used)))
                    .collect(),
            ]
        };
        listed
            .into_iter()
            .map(|mut chain| {
                if facing == Facing::Inward {
                    chain.reverse();
                }
                LoopSpec {
                    lanes: chain
                        .into_iter()
                        .map(|(side, used)| {
                            let edge = self.edge(world, used.edge);
                            lane(&self.complex.edges()[used.edge], face, side, used, edge, facing)
                        })
                        .collect(),
                }
            })
            .collect()
    }
}

/// The lane of `edge` as the side `side` of `face` uses it as `used`: with the direction of rule 3 of the module
/// (reversed for a face that faces inward) and the line of the side in the parameter plane.
fn lane(edge: &ComplexEdge, face: &ComplexFace, side: usize, used: &SideEdge, id: EdgeId, facing: Facing) -> LaneSpec {
    let range = face.surface.knot_range();
    // The side as the parameter plane has it: the axis it runs along and the value of the other parameter on it. The
    // sides at the least v and the greatest v run along u, the others along v; the first two are listed with their
    // parameter rising, the others falling.
    let (along_u, across, listed_rising) = match side {
        0 => (true, range.min.y, true),
        1 => (false, range.max.x, true),
        2 => (true, range.max.y, false),
        3 => (false, range.min.x, false),
        _ => panic!("a face has {SIDES} sides, got side {side}"),
    };
    // The start of the edge lies at the start of the range of the side where the curve of the edge rises with the side.
    let rises_with_side = used.forward == listed_rising;
    let (side_start, side_end) = used.range.ends();
    let (edge_start, edge_end) = edge.range.ends();
    let (from, to) = if rises_with_side {
        (side_start, side_end)
    } else {
        (side_end, side_start)
    };
    let speed = (to - from) / (edge_end - edge_start);
    let origin_along = from - speed * edge_start;
    let (origin, direction) = if along_u {
        (Vec2::new(origin_along, across), Vec2::new(speed, 0.0))
    } else {
        (Vec2::new(across, origin_along), Vec2::new(0.0, speed))
    };
    let along = if used.forward {
        Direction::Along
    } else {
        Direction::Against
    };
    LaneSpec {
        edge: id,
        direction: match facing {
            Facing::Outward => along,
            Facing::Inward => along.reversed(),
        },
        pcurve: PCurve::Line2(Line2::new(origin, direction)),
    }
}
