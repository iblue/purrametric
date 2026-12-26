//! How edges join at a vertex, and the chain of edges that continue an edge tangentially: the kernel's rule of a joint
//! ([`ChainPiece::joint_with`], angle times lever) applied to edges run in a direction, within the tolerance of the
//! vertex.
//!
//! | At an end of a tangent chain | The chain |
//! |---|---|
//! | exactly one run through an edge of the vertex continues it tangentially | goes on with it |
//! | none does (a corner, a free end) | ends there |
//! | two or more do | ends there: a branch is left to whoever asks |
//! | it arrives at its first edge again | is closed |
//! | it arrives at another of its edges (a chain that runs into itself) | ends there |

use pm_geometry::{ChainPiece, JointKind, continued_chain};
use pm_topology::{Direction, EdgeId, EdgeRef, VertexRef};

/// The edge run in `direction` as a piece of a chain over its range.
fn piece(edge: EdgeRef<'_>, direction: Direction) -> ChainPiece {
    let reversed = matches!(direction, Direction::Against);
    ChainPiece::new(edge.curve().clone(), edge.t0(), edge.t1(), reversed)
}

/// How a run through the edge `arriving` that ends at `vertex` goes on through `leaving`, which starts there
/// ([`ChainPiece::joint_with`] of the two runs within the tolerance of the vertex).
///
/// # Preconditions
/// The edge of `arriving` run in its direction ends at `vertex`, that of `leaving` starts there.
///
/// # Cost
/// Two derivatives and the lengths of both edges.
pub(crate) fn joint(
    vertex: VertexRef<'_>,
    (a, along_a): (EdgeRef<'_>, Direction),
    (b, along_b): (EdgeRef<'_>, Direction),
) -> JointKind {
    piece(a, along_a).joint_with(&piece(b, along_b), vertex.tolerance())
}

/// How far the direction of travel turns from a run through one edge to a run through the next
/// ([`ChainPiece::turn_to`]).
///
/// # Preconditions
/// The edge of `arriving` run in its direction ends where that of `leaving` starts.
///
/// # Cost
/// Two derivatives.
pub(crate) fn turn((a, along_a): (EdgeRef<'_>, Direction), (b, along_b): (EdgeRef<'_>, Direction)) -> f64 {
    piece(a, along_a).turn_to(&piece(b, along_b))
}

/// The only run that leaves `vertex` and continues the run `arriving` tangentially: among the edges of the vertex in
/// the direction that starts there (both directions of an edge whose ends both lie there), the one whose joint with
/// `arriving` is tangent. None where none is or several are. The run back along the arriving edge is a reversal, never
/// tangent.
///
/// # Preconditions
/// The edge of `arriving` run in its direction ends at `vertex`.
///
/// # Cost
/// A joint per edge of the vertex.
pub(crate) fn continuation(vertex: VertexRef<'_>, arriving: (EdgeRef<'_>, Direction)) -> Option<(EdgeId, Direction)> {
    let v = vertex.id();
    let mut found = None;
    for edge in vertex.edges() {
        let data = edge.data();
        let starts = [
            (data.start() == Some(v), Direction::Along),
            (data.end() == Some(v), Direction::Against),
        ];
        for (here, direction) in starts {
            if here && joint(vertex, arriving, (edge, direction)) == JointKind::Tangent {
                if found.is_some() {
                    return None;
                }
                found = Some((edge.id(), direction));
            }
        }
    }
    found
}

/// The tangent chain of `edge`: the edge and, from each of its ends on, the edges that continue it tangentially
/// ([`continuation`], see the module), in the order of the chain from the end it reaches against the direction of
/// `edge` to the one it reaches along it ([`continued_chain`]); for a closed chain from `edge` on. A ring edge is its
/// own chain.
///
/// # Cost
/// Per edge of the chain the joints at its vertex; O(chain²) for the check that the chain runs into itself.
pub(crate) fn tangent_chain(edge: EdgeRef<'_>) -> Vec<EdgeId> {
    let world = edge.world();
    continued_chain(edge.id(), |e, reversed| {
        let run = (
            world.edge(e),
            if reversed { Direction::Against } else { Direction::Along },
        );
        let (_, end) = run.0.data().vertices_along(run.1);
        let (next, along) = continuation(world.vertex(end?), run)?;
        Some((next, matches!(along, Direction::Against)))
    })
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_2;

    use pm_geometry::{Circle, Curve, Frame, Line};
    use pm_numerics::Vec3;
    use pm_topology::{VertexId, World};

    use super::*;

    /// A line from `a` to `b` between the vertices `va` and `vb`.
    fn line(world: &mut World, (a, va): (Vec3, VertexId), (b, vb): (Vec3, VertexId)) -> EdgeId {
        let length = (b - a).length();
        let curve = Curve::Line(Line::new(a, (b - a) * (1.0 / length)));
        world.add_edge(curve, 0.0, length, Some(va), Some(vb), None, None)
    }

    /// A quarter of the circle of radius `r` about `centre` in z = 0 from the angle `from`, between `va` and `vb`.
    fn quarter(world: &mut World, centre: Vec3, r: f64, from: f64, va: VertexId, vb: VertexId) -> EdgeId {
        let frame = Frame::new(centre, Vec3::Z, Vec3::X).expect("a frame");
        let curve = Curve::Circle(Circle::new(frame, r));
        world.add_edge(curve, from, from + FRAC_PI_2, Some(va), Some(vb), None, None)
    }

    /// The outline of a rectangle 4 × 2 with rounded corners of radius 1: lines and quarters, all tangent, in turn;
    /// with a line that leaves the end of the bottom straight down, at a right angle.
    fn rounded_rectangle(world: &mut World) -> (Vec<EdgeId>, EdgeId) {
        let p = |x: f64, y: f64| Vec3::new(x, y, 0.0);
        let points = [
            p(1.0, 0.0),
            p(3.0, 0.0),
            p(4.0, 1.0),
            p(4.0, 1.0),
            p(3.0, 2.0),
            p(1.0, 2.0),
            p(0.0, 1.0),
        ];
        let v: Vec<VertexId> = [points[0], points[1], points[2], points[4], points[5], points[6]]
            .iter()
            .map(|&q| world.add_vertex(q, None, None))
            .collect();
        let edges = vec![
            line(world, (points[0], v[0]), (points[1], v[1])),
            quarter(world, p(3.0, 1.0), 1.0, -FRAC_PI_2, v[1], v[2]),
            quarter(world, p(3.0, 1.0), 1.0, 0.0, v[2], v[3]),
            line(world, (points[4], v[3]), (points[5], v[4])),
            quarter(world, p(1.0, 1.0), 1.0, FRAC_PI_2, v[4], v[5]),
            quarter(world, p(1.0, 1.0), 1.0, 2.0 * FRAC_PI_2, v[5], v[0]),
        ];
        let below = world.add_vertex(p(3.0, -2.0), None, None);
        let down = line(world, (points[1], v[1]), (p(3.0, -2.0), below));
        (edges, down)
    }

    #[test]
    fn edges_join_tangentially_at_a_corner_or_back_by_the_rule_of_chains() {
        let mut world = World::new();
        let (edges, down) = rounded_rectangle(&mut world);
        let corner = world.edge(edges[0]).data().end().expect("a vertex");
        let at = world.vertex(corner);
        let run = |e: EdgeId, d: Direction| (world.edge(e), d);
        assert_eq!(
            joint(at, run(edges[0], Direction::Along), run(edges[1], Direction::Along)),
            JointKind::Tangent
        );
        assert_eq!(
            joint(at, run(edges[0], Direction::Along), run(down, Direction::Along)),
            JointKind::Corner
        );
        assert_eq!(
            joint(at, run(edges[0], Direction::Along), run(edges[0], Direction::Against)),
            JointKind::Reversal
        );
        // At the corner of the bottom the arc is the only run that goes on tangentially; the line down meets it.
        assert_eq!(
            continuation(at, run(edges[0], Direction::Along)),
            Some((edges[1], Direction::Along))
        );
        assert_eq!(continuation(at, run(down, Direction::Against)), None);
    }

    #[test]
    fn the_tangent_chain_of_a_closed_outline_is_the_outline_and_one_that_branches_ends() {
        let mut world = World::new();
        let (edges, down) = rounded_rectangle(&mut world);
        // Closed: from the picked edge round to it.
        assert_eq!(tangent_chain(world.edge(edges[3])), [&edges[3..], &edges[..3]].concat());
        // The line down meets the outline at a corner: it is a chain of its own.
        assert_eq!(tangent_chain(world.edge(down)), vec![down]);
        // A second arc that continues the bottom tangentially as well makes a branch: the chain from the bottom then
        // ends there, and runs on the other way round to it.
        let at = world.edge(edges[0]).data().end().expect("a vertex");
        let other = world.add_vertex(Vec3::new(4.0, -1.0, 0.0), None, None);
        let frame = Frame::new(Vec3::new(3.0, -1.0, 0.0), Vec3::Z, Vec3::X).expect("a frame");
        let branch = Curve::Circle(Circle::new(frame, 1.0));
        let mirrored = world.add_edge(branch, 0.0, FRAC_PI_2, Some(other), Some(at), None, None);
        let chain = tangent_chain(world.edge(edges[0]));
        assert_eq!(
            chain,
            [&edges[1..], &edges[..1]].concat(),
            "ends at the branch, from its other side"
        );
        assert!(!chain.contains(&mirrored));
    }
}
