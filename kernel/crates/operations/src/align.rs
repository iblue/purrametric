//! The alignment of planned lanes on a periodic surface, shared by the operations that plan loops and chains: every
//! creator of a curve in the parameter plane picks one of its representations, and a loop or a chain that joins a
//! loop must form a chain in the parameter plane.

use pm_geometric_algorithms::LoopPiece;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::Surface;
use pm_numerics::{Vec2, largest_tolerance};
use pm_topology::{Direction, Facing, LaneSpec, World};

/// The planned lanes `lanes` of a loop or a path in `world` on a face facing `facing`, each with the range [t0, t1] of
/// its edge, with their curves moved by multiples of the periods of `surface` so that they form a chain whose first
/// lane begins at `anchor` up to whole periods, or in [0, P) without an anchor, and that runs along every pole it
/// meets with the face on its side ([`GeometricAlgorithmsSurface::align_loop`]; the face lies left of its lanes in
/// the parameter plane where it faces outwards). A junction lies on a pole within the largest tolerance of the
/// vertices of the lanes.
///
/// # Preconditions
/// As for [`GeometricAlgorithmsSurface::align_loop`]; t0 ≤ t1 for every lane; the edges exist in `world`.
///
/// # Cost
/// O(lanes): two evaluations per lane, a clone of every curve and one allocation for the result.
pub(crate) fn aligned(
    world: &World,
    surface: &Surface,
    lanes: Vec<(LaneSpec, f64, f64)>,
    anchor: Option<Vec2>,
    facing: Facing,
) -> Vec<LaneSpec> {
    let pieces: Vec<LoopPiece> = lanes
        .iter()
        .map(|(spec, t0, t1)| LoopPiece {
            pcurve: spec.pcurve.clone(),
            t0: *t0,
            t1: *t1,
            reversed: spec.direction == Direction::Against,
        })
        .collect();
    let tol = largest_tolerance(
        lanes
            .iter()
            .map(|(spec, _, _)| world.edge(spec.edge).largest_vertex_tolerance()),
    );
    let curves = surface.align_loop(&pieces, anchor, facing == Facing::Outward, tol);
    lanes
        .into_iter()
        .zip(curves)
        .map(|((spec, _, _), pcurve)| LaneSpec { pcurve, ..spec })
        .collect()
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use pm_geometry::{Curve, Cylinder, Frame, Line, Line2, PCurve, PCurveEval};
    use pm_numerics::Vec3;
    use pm_topology::EdgeId;

    use super::*;

    /// An edge in `world` for the planned lanes to refer to; aligning reads their curves in the parameter plane and
    /// the tolerances of the vertices of their edges.
    fn edge(world: &mut World) -> EdgeId {
        world.add_edge(
            Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
            0.0,
            1.0,
            None,
            None,
            None,
            None,
        )
    }

    fn lane(world: &mut World, origin: Vec2, direction: Direction) -> LaneSpec {
        LaneSpec {
            edge: edge(world),
            direction,
            pcurve: PCurve::Line2(Line2::new(origin, Vec2::new(1.0, 0.0))),
        }
    }

    #[test]
    fn planned_lanes_form_a_chain_from_the_first_period_or_from_the_anchor() {
        let cylinder = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
            1.0,
        ));
        // Two lanes along u, the first from u = 1 + 2π to 2 + 2π, the second delivered a period below.
        let mut world = World::new();
        let lanes = vec![
            (lane(&mut world, Vec2::new(1.0 + TAU, 0.0), Direction::Along), 0.0, 1.0),
            (lane(&mut world, Vec2::new(2.0 - TAU, 0.0), Direction::Along), 0.0, 1.0),
        ];
        let free = aligned(&world, &cylinder, lanes.clone(), None, Facing::Outward);
        assert!((free[0].pcurve.eval(0.0) - Vec2::new(1.0, 0.0)).length() < 1e-12);
        assert!((free[1].pcurve.eval(0.0) - free[0].pcurve.eval(1.0)).length() < 1e-12);
        assert_eq!((free[0].edge, free[1].direction), (lanes[0].0.edge, Direction::Along));
        let anchor = Vec2::new(1.0 + TAU, 0.0);
        let anchored = aligned(&world, &cylinder, lanes, Some(anchor), Facing::Outward);
        assert!((anchored[0].pcurve.eval(0.0) - anchor).length() < 1e-12);
        assert!((anchored[1].pcurve.eval(0.0) - anchored[0].pcurve.eval(1.0)).length() < 1e-12);
        // Against its edge a lane begins at t1.
        let back = lane(&mut world, Vec2::new(-TAU, 0.0), Direction::Against);
        let against = aligned(&world, &cylinder, vec![(back, 0.0, 1.0)], None, Facing::Outward);
        assert!((against[0].pcurve.eval(1.0) - Vec2::new(1.0, 0.0)).length() < 1e-12);
    }
}
