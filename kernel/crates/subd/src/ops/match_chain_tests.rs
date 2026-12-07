//! Tests of the tool Match.

use std::f64::consts::FRAC_PI_2;

use pm_geometry::{ChainPiece, Circle, Curve, CurveChain};
use pm_numerics::{LINEAR_RESOLUTION, Vec3, cos, sin};

use crate::curve_test_support::{arc, circle, corner, distance_to, frame_at, limits, line, line_piece};
use crate::error::{CageError, Parameter};
use crate::ids::CageVertexId;
use crate::ops_test_support::{fails, snapshot};
use crate::sharpness::Sharpness;
use crate::test_support::{grid, grid_with};
use crate::{
    Cage, CageBuilder, CageOp, ExtrudeCurvesParameters, GeometrySource, MatchContinuity, MatchParameters, NoGeometry,
    SubdFaces, SymmetryClass,
};

/// The vertices of the first row of a grid of `nx` quads: the numbers 1 to nx + 1.
fn bottom(cage: &Cage, nx: usize) -> Vec<CageVertexId> {
    (1..=nx as u32 + 1)
        .map(|n| cage.vertex_by_number(n).expect("a vertex"))
        .collect()
}

fn matched(chain: Vec<CageVertexId>, target: CurveChain, continuity: MatchContinuity) -> CageOp {
    CageOp::Match(MatchParameters {
        chain,
        target,
        continuity,
    })
}

/// Runs the operation on the cage with the source and checks the cage it returns, its surface included.
fn run(cage: &Cage, op: CageOp, source: &dyn GeometrySource) -> crate::Applied {
    let applied = match cage.apply(&op, source) {
        Ok(applied) => applied,
        Err(error) => panic!("the operation {op:?} failed: {error:?}"),
    };
    assert_eq!(applied.cage.check(), Ok(()));
    let layout = applied.cage.layout(SubdFaces::Merged).expect("a layout");
    layout.surface(&applied.cage.positions()).expect("a surface");
    applied
}

/// The plane through the x axis tilted by an angle about it, facing the side of its normal (0, −sin, cos).
struct Tilted {
    normal: Vec3,
}

impl Tilted {
    fn new(angle: f64) -> Tilted {
        Tilted {
            normal: Vec3::new(0.0, -sin(angle), cos(angle)),
        }
    }
}

impl GeometrySource for Tilted {
    fn nearest(&self, point: Vec3) -> Option<(Vec3, Vec3)> {
        Some((point - self.normal * point.dot(self.normal), self.normal))
    }
}

#[test]
fn a_straight_target_is_followed_to_rounding_and_only_the_chain_moves() {
    let sheet = grid(4, 3, |_, _| 0.0);
    let target = line(Vec3::new(0.0, 0.0, 0.5), Vec3::new(4.0, 0.0, 0.5));
    let chain = bottom(&sheet, 4);
    let applied = run(
        &sheet,
        matched(chain.clone(), target.clone(), MatchContinuity::G0),
        &NoGeometry,
    );
    assert!(applied.deviation.expect("measured") < 1e-9);
    let limit = limits(&applied.cage);
    for (k, point) in limit.iter().take(5).enumerate() {
        assert!(point.dist(Vec3::new(k as f64, 0.0, 0.5)) < LINEAR_RESOLUTION);
    }
    let (before, after) = (snapshot(&sheet), snapshot(&applied.cage));
    for (b, a) in before.vertices.iter().zip(&after.vertices).skip(5) {
        assert_eq!(b, a, "the vertices that are not in the chain stay as they are");
    }
    assert_eq!(applied.selection.vertices.len(), 5);
}

#[test]
fn a_curved_target_is_followed_between_the_points_nearest_to_the_ends_of_the_chain() {
    // The chain runs from x = 0 to x = 8 along y = 0; the target is an arc of radius 20 in the plane y = 0 that leaves the
    // origin and curves up, run towards the origin.
    let sheet = grid(8, 2, |_, _| 0.0);
    let target = arc(Vec3::new(0.0, 0.0, 20.0), Vec3::Y, 20.0, FRAC_PI_2 - 0.5, FRAC_PI_2);
    let applied = run(
        &sheet,
        matched(bottom(&sheet, 8), target.clone(), MatchContinuity::G0),
        &NoGeometry,
    );
    let limit = limits(&applied.cage);
    for point in limit.iter().take(9) {
        assert!(distance_to(&target, *point) < LINEAR_RESOLUTION, "{point:?}");
    }
    // The surface between the limit points departs from the target by the sag of its spline, which is measured.
    let deviation = applied.deviation.expect("measured");
    assert!(deviation > 1.0e-3 && deviation < 4.0e-3, "{deviation}");
    // Twice the faces: the ends of the chain have the curvature 0 by the phantom point of the boundary, so the sag falls
    // with the square of the face size there, four times closer.
    let finer = grid_with(16, 2, |i, j| Vec3::new(i as f64 / 2.0, j as f64, 0.0));
    let again = run(
        &finer,
        matched(bottom(&finer, 16), target, MatchContinuity::G0),
        &NoGeometry,
    );
    assert!(again.deviation.expect("measured") < deviation / 3.0);
}

#[test]
fn a_target_that_runs_against_the_chain_is_followed_the_other_way() {
    let sheet = grid(4, 2, |_, _| 0.0);
    let target = line(Vec3::new(4.0, 0.0, 1.0), Vec3::new(0.0, 0.0, 1.0));
    let applied = run(
        &sheet,
        matched(bottom(&sheet, 4), target, MatchContinuity::G0),
        &NoGeometry,
    );
    let limit = limits(&applied.cage);
    for (k, point) in limit.iter().take(5).enumerate() {
        assert!(
            point.dist(Vec3::new(k as f64, 0.0, 1.0)) < LINEAR_RESOLUTION,
            "the first vertex stays at the near end"
        );
    }
}

#[test]
fn only_the_part_of_the_target_between_the_nearest_points_is_followed() {
    // The target is a long line; the chain covers the part of x from 1 to 3 of it.
    let sheet = grid(4, 2, |i, _| 1.0 * i as f64 * 0.0);
    let moved = {
        let mut builder = CageBuilder::new(&sheet);
        for n in 1..=5 {
            let v = sheet.vertex_by_number(n).expect("a vertex");
            let p = sheet.vertex(v).position();
            builder.set_position(v, Vec3::new(1.0 + p.x * 0.5, p.y, 0.0));
        }
        builder.finish().cage
    };
    let target = line(Vec3::new(-10.0, 0.0, 2.0), Vec3::new(10.0, 0.0, 2.0));
    let applied = run(
        &moved,
        matched(bottom(&moved, 4), target, MatchContinuity::G0),
        &NoGeometry,
    );
    let limit = limits(&applied.cage);
    assert!(limit[0].dist(Vec3::new(1.0, 0.0, 2.0)) < LINEAR_RESOLUTION);
    assert!(limit[4].dist(Vec3::new(3.0, 0.0, 2.0)) < LINEAR_RESOLUTION);
    assert!(limit[2].dist(Vec3::new(2.0, 0.0, 2.0)) < LINEAR_RESOLUTION);
}

#[test]
fn a_whole_boundary_loop_is_matched_to_a_closed_target_whatever_its_direction() {
    let tube = Cage::new()
        .apply(
            &CageOp::ExtrudeCurves(ExtrudeCurvesParameters {
                curves: vec![circle(Vec3::ZERO, Vec3::Z, 5.0)],
                direction: Vec3::Z,
                distance: 4.0,
                faces: [12, 2],
            }),
            &NoGeometry,
        )
        .expect("a tube")
        .cage;
    let ring: Vec<CageVertexId> = (1..=12).map(|n| tube.vertex_by_number(n).expect("a vertex")).collect();
    // A circle of radius 6, clockwise about z (the loop of the tube runs counter-clockwise).
    let clockwise = circle(Vec3::ZERO, -Vec3::Z, 6.0);
    let applied = run(
        &tube,
        matched(ring.clone(), clockwise.clone(), MatchContinuity::G0),
        &NoGeometry,
    );
    let limit = limits(&applied.cage);
    for point in limit.iter().take(12) {
        assert!(distance_to(&clockwise, *point) < LINEAR_RESOLUTION);
        assert!((point.z).abs() < LINEAR_RESOLUTION);
    }
    // Vertex 0 is the one nearest to the start of the loop: the point (6, 0, 0); vertex 1 counter-clockwise from it.
    assert!(limit[0].dist(Vec3::new(6.0, 0.0, 0.0)) < LINEAR_RESOLUTION);
    assert!(limit[1].y > 0.0);
    // The spline through 12 samples of a circle of radius 6 lies inside it by about a thousandth.
    let deviation = applied.deviation.expect("measured");
    assert!(deviation > 1.0e-4 && deviation < 2.0e-3, "{deviation}");
}

#[test]
fn a_part_of_a_loop_is_matched_to_the_shorter_way_round_a_closed_target() {
    let tube = Cage::new()
        .apply(
            &CageOp::ExtrudeCurves(ExtrudeCurvesParameters {
                curves: vec![circle(Vec3::ZERO, Vec3::Z, 5.0)],
                direction: Vec3::Z,
                distance: 4.0,
                faces: [12, 2],
            }),
            &NoGeometry,
        )
        .expect("a tube")
        .cage;
    let part: Vec<CageVertexId> = (1..=4).map(|n| tube.vertex_by_number(n).expect("a vertex")).collect();
    let target = circle(Vec3::ZERO, Vec3::Z, 7.0);
    let applied = run(&tube, matched(part, target.clone(), MatchContinuity::G0), &NoGeometry);
    let limit = limits(&applied.cage);
    // The four vertices span a quarter of the loop (3 of 12 faces): the target part from the nearest point of the first
    // to that of the last, the shorter way.
    for point in limit.iter().take(4) {
        assert!(distance_to(&target, *point) < LINEAR_RESOLUTION);
        assert!(
            point.y > -1.0e-9 && point.x > -1.0e-9,
            "the first quarter of the circle: {point:?}"
        );
    }
}

#[test]
fn g1_makes_the_surface_leave_the_chain_in_the_tangent_plane_of_the_surface_beside_the_target() {
    let sheet = grid(4, 3, |_, _| 0.0);
    let target = line(Vec3::ZERO, Vec3::new(4.0, 0.0, 0.0));
    let beside = Tilted::new(0.7);
    let chain = bottom(&sheet, 4);
    let applied = run(&sheet, matched(chain.clone(), target, MatchContinuity::G1), &beside);
    let cage = &applied.cage;
    let layout = cage.layout(SubdFaces::Merged).expect("a layout");
    let complex = layout.surface(&cage.positions()).expect("a surface");
    // At the cell corner of every chain vertex in the face beside the boundary, both derivatives of the surface lie in the
    // tangent plane: along the boundary because it is the target in the plane, across it by the G1 rule.
    let topology = cage.topology();
    for (k, &vertex) in chain.iter().enumerate() {
        let index = topology.vertex_index(vertex).expect("a vertex");
        let face = topology.vertex_faces(index)[0];
        let corner = topology.face_vertices(face).position(|v| v == index).expect("a corner");
        let at = layout.evaluate(&complex, face, corner, 0.0, 0.0);
        assert!(
            at.du.dot(beside.normal).abs() < 1e-9 && at.dv.dot(beside.normal).abs() < 1e-9,
            "vertex {k}"
        );
    }
    // The vertices of the second row moved along the normal, the others stayed.
    let (before, after) = (snapshot(&sheet), snapshot(cage));
    for n in 6..=10 {
        let (b, a) = (before.vertices[n - 1].1, after.vertices[n - 1].1);
        assert!(a.dist(b) > 1e-6, "vertex {n} of the row moved");
        assert!((a - b).cross(beside.normal).length() < 1e-9, "along the normal");
    }
    for n in 11..=20 {
        assert_eq!(before.vertices[n - 1], after.vertices[n - 1]);
    }
    assert_eq!(applied.selection.vertices.len(), 10, "the chain and its row");
}

#[test]
fn g1_with_the_surface_already_tangent_changes_nothing_across() {
    // The target is the bottom edge of the sheet itself and the surface beside it is the sheet's plane.
    let sheet = grid(3, 3, |_, _| 0.0);
    let target = line(Vec3::ZERO, Vec3::new(3.0, 0.0, 0.0));
    let applied = run(
        &sheet,
        matched(bottom(&sheet, 3), target, MatchContinuity::G1),
        &Tilted::new(0.0),
    );
    assert_eq!(snapshot(&sheet).vertices.len(), snapshot(&applied.cage).vertices.len());
    for (b, a) in snapshot(&sheet).vertices.iter().zip(&snapshot(&applied.cage).vertices) {
        assert!(b.1.dist(a.1) < 1e-9);
    }
}

#[test]
fn a_frozen_vertex_stays() {
    let sheet = grid(4, 2, |_, _| 0.0);
    let frozen = sheet.vertex_by_number(3).expect("a vertex");
    let sheet = {
        let mut builder = CageBuilder::new(&sheet);
        builder.set_frozen(frozen, true);
        builder.finish().cage
    };
    let target = line(Vec3::new(0.0, 0.0, 1.0), Vec3::new(4.0, 0.0, 1.0));
    let applied = run(
        &sheet,
        matched(bottom(&sheet, 4), target, MatchContinuity::G0),
        &NoGeometry,
    );
    assert_eq!(applied.cage.vertex(frozen).position(), sheet.vertex(frozen).position());
}

#[test]
fn it_moves_vertices_and_carries_its_target_for_a_symmetry() {
    let op = matched(vec![], line(Vec3::ZERO, Vec3::X), MatchContinuity::G0);
    assert_eq!(op.symmetry_class(), SymmetryClass::MovesOnly);
}

#[test]
fn the_operation_is_deterministic_and_leaves_its_input_alone() {
    let sheet = grid(6, 2, |_, _| 0.0);
    let before = snapshot(&sheet);
    let target = arc(Vec3::new(0.0, 0.0, 9.0), Vec3::Y, 9.0, FRAC_PI_2 - 0.6, FRAC_PI_2);
    let op = matched(bottom(&sheet, 6), target, MatchContinuity::G0);
    let (a, b) = (run(&sheet, op.clone(), &NoGeometry), run(&sheet, op, &NoGeometry));
    assert_eq!(snapshot(&a.cage), snapshot(&b.cage));
    assert_eq!(a.deviation, b.deviation);
    assert_eq!(snapshot(&sheet), before);
}

#[test]
fn what_cannot_be_matched_is_refused() {
    let sheet = grid(4, 3, |_, _| 0.0);
    let target = line(Vec3::new(0.0, 0.0, 1.0), Vec3::new(4.0, 0.0, 1.0));
    let chain = bottom(&sheet, 4);
    let g0 = |chain: Vec<CageVertexId>, target: CurveChain| matched(chain, target, MatchContinuity::G0);
    assert_eq!(
        fails(&sheet, g0(vec![chain[0]], target.clone())),
        CageError::TooFewElements { needed: 2 }
    );
    assert_eq!(
        fails(&sheet, g0(vec![chain[0], chain[1], chain[0]], target.clone())),
        CageError::RepeatedVertex(chain[0])
    );
    assert_eq!(
        fails(&sheet, g0(vec![chain[0], chain[2]], target.clone())),
        CageError::NotAChain {
            from: chain[0],
            to: chain[2]
        }
    );
    // Two vertices of the first and the second row are joined by an inner edge.
    let above = sheet.vertex_by_number(7).expect("a vertex");
    assert!(matches!(
        fails(&sheet, g0(vec![chain[1], above], target.clone())),
        CageError::NotBoundary(_)
    ));
    // A target where both nearest points coincide: a line that ends before the chain begins.
    let far = line(Vec3::new(-5.0, 0.0, 0.0), Vec3::new(-4.0, 0.0, 0.0));
    assert_eq!(fails(&sheet, g0(chain.clone(), far)), CageError::TargetEmpty);
    // More runs between kinks than faces: two faces of a chain from the origin to (2, 0, 1) over a target that has a kink
    // at both of its corners.
    let slanted = {
        let mut builder = CageBuilder::new(&sheet);
        for (n, at) in [
            (1, Vec3::ZERO),
            (2, Vec3::new(1.0, 0.0, 0.5)),
            (3, Vec3::new(2.0, 0.0, 1.0)),
        ] {
            builder.set_position(sheet.vertex_by_number(n).expect("a vertex"), at);
        }
        builder.finish().cage
    };
    let kinked = CurveChain::new(
        vec![
            line_piece(Vec3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0)),
            line_piece(Vec3::new(1.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 1.0)),
            line_piece(Vec3::new(1.0, 0.0, 1.0), Vec3::new(2.0, 0.0, 1.0)),
        ],
        false,
    );
    assert_eq!(
        fails(&slanted, g0(chain[..3].to_vec(), kinked)),
        CageError::CountOutOfRange(Parameter::Target)
    );
    // Without a surface beside the target there is no normal.
    assert_eq!(
        fails(&sheet, matched(chain.clone(), target.clone(), MatchContinuity::G1)),
        CageError::NoTarget(chain[0])
    );
    // A whole loop needs a closed target.
    let tube = Cage::new()
        .apply(
            &CageOp::ExtrudeCurves(ExtrudeCurvesParameters {
                curves: vec![circle(Vec3::ZERO, Vec3::Z, 5.0)],
                direction: Vec3::Z,
                distance: 4.0,
                faces: [8, 1],
            }),
            &NoGeometry,
        )
        .expect("a tube")
        .cage;
    let ring: Vec<CageVertexId> = (1..=8).map(|n| tube.vertex_by_number(n).expect("a vertex")).collect();
    assert_eq!(fails(&tube, g0(ring.clone(), target)), CageError::TargetMismatch);
    let _ = (
        corner(1.0),
        frame_at(Vec3::ZERO, Vec3::Z),
        Circle::new(frame_at(Vec3::ZERO, Vec3::Z), 1.0),
    );
    let _ = (
        ChainPiece::new(
            Curve::Circle(Circle::new(frame_at(Vec3::ZERO, Vec3::Z), 1.0)),
            0.0,
            1.0,
            false,
        ),
        Sharpness::Smooth,
    );
}

#[test]
fn a_row_that_is_no_row_of_quads_is_refused_for_g1() {
    // A fan of three triangles around a boundary vertex of valence 4.
    let mut builder = CageBuilder::new(&Cage::new());
    let centre = builder.add_vertex(Vec3::ZERO);
    let rim: Vec<_> = (0..4)
        .map(|k| {
            let angle = FRAC_PI_2 * k as f64 * 2.0 / 3.0;
            builder.add_vertex(Vec3::new(cos(angle), sin(angle), 0.0))
        })
        .collect();
    for k in 0..3 {
        builder.add_face(&[centre, rim[k], rim[k + 1]]);
    }
    let fan = builder.finish().cage;
    let target = line(Vec3::new(-1.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0));
    let chain = vec![rim[0], centre, rim[3]];
    assert_eq!(
        fails(&fan, matched(chain, target, MatchContinuity::G1)),
        CageError::NotARow(centre)
    );
}
