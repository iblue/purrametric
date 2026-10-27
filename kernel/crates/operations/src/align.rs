//! The alignment of planned lanes on a periodic surface, shared by the operations that plan loops and chains: every
//! creator of a curve in the parameter plane picks one of its representations, and a loop or a chain that joins a
//! loop must form a chain in the parameter plane.

use pm_geometric_algorithms::LoopPiece;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::Surface;
use pm_numerics::Vec2;
use pm_topology::{Direction, LaneSpec};

/// The planned lanes `lanes` of a loop or a path, each with the range [t0, t1] of its edge, with their curves moved by
/// multiples of the periods of `surface` so that they form a chain whose first lane begins at `anchor` up to whole
/// periods, or in [0, P) without an anchor ([`GeometricAlgorithmsSurface::align_loop`]).
///
/// # Preconditions
/// As for [`GeometricAlgorithmsSurface::align_loop`]; t0 ≤ t1 for every lane.
///
/// # Cost
/// O(lanes): two evaluations per lane, a clone of every curve and one allocation for the result.
pub(crate) fn aligned(surface: &Surface, lanes: Vec<(LaneSpec, f64, f64)>, anchor: Option<Vec2>) -> Vec<LaneSpec> {
    let pieces: Vec<LoopPiece> = lanes
        .iter()
        .map(|(spec, t0, t1)| LoopPiece {
            pcurve: spec.pcurve.clone(),
            t0: *t0,
            t1: *t1,
            reversed: spec.direction == Direction::Against,
        })
        .collect();
    let curves = surface.align_loop(&pieces, anchor);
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
    use pm_topology::{EdgeId, World};

    use super::*;

    /// An edge for the planned lanes to refer to; aligning reads only their curves in the parameter plane.
    fn edge() -> EdgeId {
        World::new().add_edge(
            Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
            0.0,
            1.0,
            None,
            None,
            None,
            None,
        )
    }

    fn lane(origin: Vec2, direction: Direction) -> LaneSpec {
        LaneSpec {
            edge: edge(),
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
        let lanes = vec![
            (lane(Vec2::new(1.0 + TAU, 0.0), Direction::Along), 0.0, 1.0),
            (lane(Vec2::new(2.0 - TAU, 0.0), Direction::Along), 0.0, 1.0),
        ];
        let free = aligned(&cylinder, lanes.clone(), None);
        assert!((free[0].pcurve.eval(0.0) - Vec2::new(1.0, 0.0)).length() < 1e-12);
        assert!((free[1].pcurve.eval(0.0) - free[0].pcurve.eval(1.0)).length() < 1e-12);
        assert_eq!((free[0].edge, free[1].direction), (lanes[0].0.edge, Direction::Along));
        let anchor = Vec2::new(1.0 + TAU, 0.0);
        let anchored = aligned(&cylinder, lanes, Some(anchor));
        assert!((anchored[0].pcurve.eval(0.0) - anchor).length() < 1e-12);
        assert!((anchored[1].pcurve.eval(0.0) - anchored[0].pcurve.eval(1.0)).length() < 1e-12);
        // Against its edge a lane begins at t1.
        let against = aligned(
            &cylinder,
            vec![(lane(Vec2::new(-TAU, 0.0), Direction::Against), 0.0, 1.0)],
            None,
        );
        assert!((against[0].pcurve.eval(1.0) - Vec2::new(1.0, 0.0)).length() < 1e-12);
    }
}
