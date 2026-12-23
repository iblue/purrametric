//! The alignment of lanes on a periodic surface, shared by the operations that plan loops and chains or change loops:
//! every creator of a curve in the parameter plane picks one of its representations, and a loop or a chain that joins a
//! loop must form a chain in the parameter plane.

use std::collections::BTreeSet;

use pm_geometric_algorithms::LoopPiece;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{PCurveEval, Surface, SurfaceEval};
use pm_numerics::{Vec2, largest_tolerance};
use pm_topology::{Direction, FaceId, Facing, LaneId, LaneSpec, LoopId, LoopReroute, OccupiedLane, World};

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

/// The planned lanes `lanes` of a new loop on `surface`, of a face facing `facing`, with their curves in the parameter
/// plane moved by whole periods so that they form a chain from where the first one begins ([`aligned`]).
/// Each curve of the plan is laid near the curve of its old lane, or near the point it was found from, which keeps a
/// chain only where the loop winds around the surface as the old one did. Where a pole of the surface passes through
/// the loop (the hole of a face around a pole of a sphere that grows or shrinks past it), the winding of the loop
/// changes, and only the curves moved after each other form a chain. The first lane keeps its curve.
///
/// # Preconditions
/// The edges of the lanes exist in `world`.
///
/// # Cost
/// Nothing on a surface without periods; else two evaluations and a clone of the curve per lane.
pub(crate) fn chained(world: &World, surface: &Surface, facing: Facing, lanes: Vec<LaneSpec>) -> Vec<LaneSpec> {
    let Some(first) = lanes.first().filter(|_| surface.is_periodic()) else {
        return lanes;
    };
    let anchor = first.pcurve.eval(first.range(world).0);
    let ranged: Vec<(LaneSpec, f64, f64)> = lanes
        .into_iter()
        .map(|lane| {
            let edge = world.edge(lane.edge);
            let (t0, t1) = (edge.t0(), edge.t1());
            (lane, t0, t1)
        })
        .collect();
    aligned(world, surface, ranged, Some(anchor), facing)
}

/// Aligns every loop of `face` as a face needs it (see [`GeometricAlgorithmsSurface::align_loop`]): the curves of its
/// lanes moved by multiples of the periods so that they form a chain whose first lane begins in [0, P). After a split
/// the lanes of a loop come from the old loops and from the chains, and a chain that winds around the surface ends a
/// period away from where the old lanes continue.
pub(crate) fn align_loops(world: &mut World, face: FaceId) {
    if !world.face(face).surface().is_periodic() {
        return;
    }
    let loops: Vec<LoopId> = world.face(face).loops().map(|l| l.id()).collect();
    for l in loops {
        align_loop(world, l, false);
    }
}

/// Aligns one loop as [`align_loops`] does every loop of a face, or with `in_place` only so that its curves form a
/// chain, the first lane where it lies: between the steps of an imprint a loop stays in the copy of the
/// parameter plane its piece was tested in, and only the end puts every loop of every piece into [0, P).
///
/// # Cost
/// O(1) on a surface without periods, else O(lanes of the loop) evaluations and a clone of every curve.
pub(crate) fn align_loop(world: &mut World, l: LoopId, in_place: bool) {
    let surface = world.r#loop(l).face().surface().clone();
    if !surface.is_periodic() {
        return;
    }
    let anchor = in_place.then(|| world.r#loop(l).lanes().next().expect("a loop has a lane").start_uv());
    let lanes: Vec<(LaneId, LoopPiece)> = world
        .r#loop(l)
        .lanes()
        .map(|lane| {
            let e = lane.edge();
            let piece = LoopPiece {
                pcurve: lane.pcurve().clone(),
                t0: e.t0(),
                t1: e.t1(),
                reversed: lane.direction() == Direction::Against,
            };
            (lane.id(), piece)
        })
        .collect();
    let pieces: Vec<LoopPiece> = lanes.iter().map(|(_, p)| p.clone()).collect();
    let r#loop = world.r#loop(l);
    let left = r#loop.face().facing() == Facing::Outward;
    let tol = largest_tolerance(r#loop.lanes().map(|lane| lane.edge().largest_vertex_tolerance()));
    for ((id, piece), aligned) in lanes.into_iter().zip(surface.align_loop(&pieces, anchor, left, tol)) {
        if aligned != piece.pcurve {
            world.lane_mut(id).set_pcurve(aligned);
        }
    }
}

/// Replaces the runs `runs` of loops ([`World::try_reroute_loops`]) and moves the curves of the changed loops by whole
/// periods where they no longer form a chain ([`align_loop`]). The path of a run begins where the loop leaves off, but
/// a loop that ran beside a pole of the surface and now runs around it (the rim of a tip of a drill hole that a chamfer
/// cuts past the apex) winds as it did not before, and its path ends a period away from the lane that follows.
///
/// # Errors
/// The lane that two uses of one direction of an edge claim ([`OccupiedLane`]); the world is unchanged then.
///
/// # Preconditions
/// As for [`World::try_reroute_loops`].
///
/// # Cost
/// That of [`World::try_reroute_loops`], and for a face on a periodic surface two evaluations and a clone of a curve
/// per lane of its loops.
pub(crate) fn reroute(
    world: &mut World,
    runs: Vec<LoopReroute>,
    remove: &BTreeSet<FaceId>,
) -> Result<(), OccupiedLane> {
    let faces: BTreeSet<FaceId> = runs.iter().map(|run| run.face).collect();
    world.try_reroute_loops(runs, remove)?;
    for face in faces {
        let loops: Vec<LoopId> = world.face(face).loops().map(|l| l.id()).collect();
        for l in loops {
            align_loop(world, l, true);
        }
    }
    Ok(())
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
