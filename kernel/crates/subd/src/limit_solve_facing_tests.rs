//! The limit solve with the faces kept.

use pm_numerics::{SplitMix64, Vec3, cos, sin};

use super::*;
use crate::cage::Cage;
use crate::complex::SubdFaces;
use crate::test_support::grid_with;

/// A planar polygon of `count` corners at the angles of a regular polygon, each moved along its direction by `bulge`
/// (`bulge[i]` of the radius): convex for small bulges, the corners in the order of a face facing +z.
fn polygon(count: usize, bulge: &[f64]) -> Vec<Vec3> {
    (0..count)
        .map(|i| {
            let angle = std::f64::consts::TAU * i as f64 / count as f64;
            Vec3::new(cos(angle), sin(angle), 0.0) * (1.0 + bulge[i])
        })
        .collect()
}

/// The constraints of a face of `count` corners that are the unknowns 0 … `count` − 1, built on the polygon `nominal`.
fn facing_of(nominal: &[Vec3]) -> Facing {
    let face = FacingFace {
        corners: (0..nominal.len()).map(VertexIndex::from_at).collect(),
        nominal: nominal.to_vec(),
    };
    let column: Vec<usize> = (0..nominal.len()).collect();
    Facing::new(&face, &column, &vec![Vec3::ZERO; nominal.len()]).expect("a convex polygon has constraints")
}

#[test]
fn a_cage_face_that_meets_the_constraints_has_an_area_along_the_side_and_one_that_turns_over_misses_one() {
    let mut random = SplitMix64::new(11);
    let (mut met, mut missed_and_turned) = (0, 0);
    for count in [3usize, 4, 5, 6, 8] {
        for _ in 0..40 {
            let bulge: Vec<f64> = (0..count).map(|_| random.between(-0.2, 0.2)).collect();
            let nominal = polygon(count, &bulge);
            let facing = facing_of(&nominal);
            let constraints = facing.inequalities(count);
            // Cage polygons around the nominal one, from slightly moved to thrown about.
            for amount in [0.05, 0.3, 1.0, 2.0] {
                for _ in 0..200 {
                    let cage: Vec<Vec3> = nominal
                        .iter()
                        .map(|&p| {
                            p + Vec3::new(
                                random.between(-amount, amount),
                                random.between(-amount, amount),
                                random.between(-amount, amount),
                            )
                        })
                        .collect();
                    let flat: Vec<f64> = (0..3)
                        .flat_map(|axis| cage.iter().map(move |p| [p.x, p.y, p.z][axis]))
                        .collect();
                    let holds = constraints.iter().all(|c| c.value(&flat) >= 0.0);
                    let area = Vec3::area_vector(cage.iter().copied()).dot(facing.normal);
                    if holds {
                        met += 1;
                        assert!(
                            area > 0.0,
                            "{count} corners: a polygon that meets the constraints has the area {area}"
                        );
                    } else if area <= 0.0 {
                        missed_and_turned += 1;
                    }
                }
            }
        }
    }
    assert!(met > 500, "{met} polygons met the constraints");
    assert!(missed_and_turned > 500, "{missed_and_turned} turned over polygons");
}

#[test]
fn a_face_whose_nominal_polygon_is_not_star_shaped_about_its_mean_or_has_no_side_has_no_constraints() {
    let face = |nominal: Vec<Vec3>| FacingFace {
        corners: (0..nominal.len()).map(VertexIndex::from_at).collect(),
        nominal,
    };
    let column = [0usize, 1, 2, 3, 4];
    let held = [Vec3::ZERO; 5];
    // An arrowhead: the reflex corner lies on the side of the mean from which the fan to it turns the wrong way.
    let arrow = vec![
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(4.0, 0.0, 0.0),
        Vec3::new(4.0, 1.0, 0.0),
        Vec3::new(3.9, 0.5, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
    ];
    assert!(Facing::new(&face(arrow), &column, &held).is_none());
    // A polygon whose corners lie on a line has no area, so no side.
    let flat = vec![Vec3::ZERO, Vec3::X, Vec3::X * 2.0];
    assert!(Facing::new(&face(flat), &column, &held).is_none());
}

/// A strip of 6 × 1 quads in the plane z = 0 whose vertices (i, j) have the x coordinate of column i, the y coordinate j.
fn strip(columns: &[f64]) -> (Cage, Vec<VertexIndex>, Vec<Vec3>) {
    let cage = grid_with(columns.len() - 1, 1, |i, j| Vec3::new(columns[i], j as f64, 0.0));
    let count = cage.vertex_count();
    let unknowns: Vec<VertexIndex> = (0..count).map(VertexIndex::from_at).collect();
    let targets: Vec<Vec3> = (0..count)
        .map(|v| {
            let (j, i) = (v / columns.len(), v % columns.len());
            Vec3::new(columns[i], j as f64, 0.0)
        })
        .collect();
    (cage, unknowns, targets)
}

fn faces_of(cage: &Cage, targets: &[Vec3]) -> Vec<FacingFace> {
    let topology = cage.topology();
    (0..cage.face_count())
        .map(|f| {
            let corners: Vec<VertexIndex> = topology.face_vertices(crate::ids::FaceIndex::from_at(f)).collect();
            let nominal = corners.iter().map(|v| targets[v.at()]).collect();
            FacingFace { corners, nominal }
        })
        .collect()
}

fn turned(faces: &[FacingFace], positions: &[Vec3]) -> usize {
    faces
        .iter()
        .filter(|face| {
            let polygon: Vec<Vec3> = face.corners.iter().map(|v| positions[v.at()]).collect();
            classify(
                Vec3::area_vector(polygon.iter().copied()).dot(Vec3::Z),
                LINEAR_RESOLUTION * Vec3::perimeter(&polygon),
            ) != Comparison::Greater
        })
        .count()
}

#[test]
fn where_the_unconstrained_solve_keeps_every_face_the_result_is_its_result_bit_for_bit() {
    let (cage, unknowns, targets) = strip(&[0.0, 1.0, 2.0, 3.5, 5.0, 7.0]);
    let layout = cage.layout(SubdFaces::Merged).expect("a strip has a layout");
    let positions = cage.positions();
    let faces = faces_of(&cage, &targets);
    let free = layout
        .solve_limit_points(&positions, &unknowns, &targets)
        .expect("reachable");
    assert_eq!(
        turned(&faces, &free.positions),
        0,
        "the spacing grows gently: no face turns over"
    );
    let facing = layout
        .solve_limit_points_facing(&positions, &unknowns, &targets, &faces)
        .expect("reachable");
    assert_eq!(facing, free);
}

#[test]
fn the_constrained_program_started_where_the_constraints_hold_returns_the_unconstrained_solution() {
    let (cage, unknowns, targets) = strip(&[0.0, 1.0, 2.0, 3.5, 5.0, 7.0]);
    let layout = cage.layout(SubdFaces::Merged).expect("a strip has a layout");
    let positions = cage.positions();
    let faces = faces_of(&cage, &targets);
    let free = layout
        .solve_limit_points(&positions, &unknowns, &targets)
        .expect("reachable");
    let column: Vec<usize> = (0..positions.len()).collect();
    let facings: Vec<Facing> = faces
        .iter()
        .map(|face| Facing::new(face, &column, &positions).expect("a rectangle has constraints"))
        .collect();
    let refs: Vec<&Facing> = facings.iter().collect();
    let solved = layout
        .solve_within_cones(&positions, &unknowns, &targets, &free.positions, &refs)
        .expect("settles");
    for (a, b) in solved.iter().zip(&free.positions) {
        assert!(a.dist(*b) < 1e-6, "{a:?} {b:?}");
    }
}

#[test]
fn where_the_spacing_of_the_targets_jumps_by_more_than_the_limit_the_unconstrained_cage_turns_over_and_the_constrained_one_does_not()
 {
    // Spacings 1, 1, 1, 25, 25: the jump is far above 3 + √3.
    let (cage, unknowns, targets) = strip(&[0.0, 1.0, 2.0, 3.0, 28.0, 53.0]);
    let layout = cage.layout(SubdFaces::Merged).expect("a strip has a layout");
    let positions = cage.positions();
    let faces = faces_of(&cage, &targets);
    let free = layout
        .solve_limit_points(&positions, &unknowns, &targets)
        .expect("reachable");
    assert!(turned(&faces, &free.positions) > 0, "the cage of the jump turns over");
    let facing = layout
        .solve_limit_points_facing(&positions, &unknowns, &targets, &faces)
        .expect("settles");
    assert_eq!(
        turned(&faces, &facing.positions),
        0,
        "no face of the constrained cage turns over"
    );
    // The limit points miss their targets, by a part of the jump, not by more than the spacing of the jump.
    let worst = unknowns
        .iter()
        .zip(&targets)
        .map(|(v, t)| layout.limit_position(*v, &facing.positions).dist(*t))
        .fold(0.0, f64::max);
    assert!(worst > 0.1 && worst < 25.0, "the largest miss is {worst}");
    // Deterministic.
    let again = layout
        .solve_limit_points_facing(&positions, &unknowns, &targets, &faces)
        .expect("settles");
    assert_eq!(again, facing);
}

#[test]
fn the_limit_point_of_every_vertex_far_from_the_jump_stays_on_its_target() {
    let (cage, unknowns, targets) = strip(&[0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0, 11.0, 12.0, 40.0]);
    let layout = cage.layout(SubdFaces::Merged).expect("a strip has a layout");
    let positions = cage.positions();
    let faces = faces_of(&cage, &targets);
    let facing = layout
        .solve_limit_points_facing(&positions, &unknowns, &targets, &faces)
        .expect("settles");
    let columns = 14;
    let far = unknowns
        .iter()
        .zip(&targets)
        .enumerate()
        .filter(|(v, _)| v % columns < 5)
        .map(|(_, (v, t))| layout.limit_position(*v, &facing.positions).dist(*t))
        .fold(0.0, f64::max);
    assert!(far < 0.05, "the limit points five columns from the jump miss by {far}");
}
