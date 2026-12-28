//! Tests of the thin plate of one chain: the dome over the walls of a tube and the height field of a cap of a sphere
//! against the plate's own polynomials, the full plate of a chain held by a wall and a slope, and which solver a chain
//! gets.

use std::f64::consts::TAU;

use pm_geometry::{Circle, Cylinder, Frame, Line2, Sphere};

use super::*;

/// The pieces of one chain over the edges in order, each along its curve, all at `continuity`.
fn chain(n: usize, continuity: Continuity) -> Vec<FillEdge> {
    (0..n)
        .map(|edge| FillEdge {
            edge,
            forward: true,
            continuity,
            joins: true,
            joint_tolerance: LINEAR_RESOLUTION,
        })
        .collect()
}

/// The rim of a tube: the circle of `radius` about z at z = 0, the cylinder below it down to z = −20 the face beside,
/// facing outward, its loop against the circle.
fn tube(radius: f64) -> MeowSource {
    let height = 20.0;
    let frame = Frame::new(Vec3::new(0.0, 0.0, -height), Vec3::Z, Vec3::X).expect("not parallel");
    let rim = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    MeowSource {
        edges: vec![MeowEdge {
            curve: Curve::Circle(Circle::new(rim, radius)),
            t0: 0.0,
            t1: TAU,
            kind: MeowEdgeKind::Chosen {
                beside: Some(MeowBeside {
                    face: 0,
                    surface: Surface::Cylinder(Cylinder::new(frame, radius)),
                    outward: true,
                    pcurve: PCurve::Line2(Line2::new(v2(0.0, height), v2(1.0, 0.0))),
                    along: false,
                    tol: LINEAR_RESOLUTION,
                }),
            },
        }],
    }
}

/// The rim of a cap of the sphere of radius `rho` about the origin: the circle at the latitude `latitude`, the rest of
/// the sphere below it the face beside, facing outward, its loop against the circle.
fn cap(rho: f64, latitude: f64) -> MeowSource {
    let (radius, height) = (rho * pm_numerics::cos(latitude), rho * pm_numerics::sin(latitude));
    let rim = Frame::new(Vec3::new(0.0, 0.0, height), Vec3::Z, Vec3::X).expect("not parallel");
    let centre = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    MeowSource {
        edges: vec![MeowEdge {
            curve: Curve::Circle(Circle::new(rim, radius)),
            t0: 0.0,
            t1: TAU,
            kind: MeowEdgeKind::Chosen {
                beside: Some(MeowBeside {
                    face: 0,
                    surface: Surface::Sphere(Sphere::new(centre, rho)),
                    outward: true,
                    pcurve: PCurve::Line2(Line2::new(v2(0.0, latitude), v2(1.0, 0.0))),
                    along: false,
                    tol: LINEAR_RESOLUTION,
                }),
            },
        }],
    }
}

/// The circle of `radius` about z at z = 0 in two halves: over [0, π] the cylinder below it the face beside (a wall), over
/// [π, 2π] the sphere through it whose latitude there is `latitude` (a slope), both facing outward, their loops against
/// the circle.
fn wall_and_slope(radius: f64, latitude: f64) -> MeowSource {
    let height = 20.0;
    let rho = radius / pm_numerics::cos(latitude);
    let rim = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let below = Frame::new(Vec3::new(0.0, 0.0, -height), Vec3::Z, Vec3::X).expect("not parallel");
    let centre =
        Frame::new(Vec3::new(0.0, 0.0, -rho * pm_numerics::sin(latitude)), Vec3::Z, Vec3::X).expect("not parallel");
    let half = |t0: f64, face: usize, surface: Surface, v: f64| MeowEdge {
        curve: Curve::Circle(Circle::new(rim, radius)),
        t0,
        t1: t0 + std::f64::consts::PI,
        kind: MeowEdgeKind::Chosen {
            beside: Some(MeowBeside {
                face,
                surface,
                outward: true,
                pcurve: PCurve::Line2(Line2::new(v2(0.0, v), v2(1.0, 0.0))),
                along: false,
                tol: LINEAR_RESOLUTION,
            }),
        },
    };
    MeowSource {
        edges: vec![
            half(0.0, 0, Surface::Cylinder(Cylinder::new(below, radius)), height),
            half(
                std::f64::consts::PI,
                1,
                Surface::Sphere(Sphere::new(centre, rho)),
                latitude,
            ),
        ],
    }
}

/// The point of the fill nearest to q.
fn over(fill: &MeowFill, q: Vec3) -> Vec3 {
    let surface = Surface::Nurbs(Arc::new(fill.surface.clone()));
    let (uv, _) = crate::surface_distance::project(&surface, q, fill.surface.knot_range());
    surface.eval(uv.x, uv.y)
}

#[test]
fn the_tangent_dome_over_a_tube_is_the_plates_polynomial() {
    // The rim of radius R leaves its wall upward at twice the speed over the plane: the plate's dome is
    // h = (R² − r²) / R over the parameters, x = u (3/2 − r² / (2R²)), its top at R above the rim.
    let radius = 10.0;
    let src = tube(radius);
    let loops = [chain(1, Continuity::G1)];
    let plate = Plate::new(&src, &loops).expect("a setup");
    assert!(plate.dome && !plate.height, "a dome");
    let fill = plate_fill(&src, &loops).expect("a dome");
    assert!(fill.deviation < 1e-3, "off its rim by {}", fill.deviation);
    let top = over(&fill, Vec3::new(0.0, 0.0, 2.0 * radius));
    assert!((top.z - radius).abs() < 1e-3 * radius, "the top at {top:?}");
    assert!(Vec2::new(top.x, top.y).length() < 1e-3 * radius, "the top at {top:?}");
}

#[test]
fn the_tangent_cap_of_a_sphere_is_the_plates_paraboloid_over_the_plane() {
    // The rim at the height z0 of a sphere of radius 20, of radius R = 10: the face beside leans on the plane, so the
    // fill is a height field, h(r) = (R² − r²) / (2 z0) above the rim's plane, h(0) = R² / (2 z0).
    let (rho, latitude) = (20.0, pm_numerics::acos(0.5));
    let src = cap(rho, latitude);
    let (radius, z0) = (rho * pm_numerics::cos(latitude), rho * pm_numerics::sin(latitude));
    let loops = [chain(1, Continuity::G1)];
    let plate = Plate::new(&src, &loops).expect("a setup");
    assert!(plate.height && !plate.dome, "a height field");
    let fill = plate_fill(&src, &loops).expect("a cap");
    assert!(fill.deviation < 1e-3, "off its rim by {}", fill.deviation);
    let top = over(&fill, Vec3::new(0.0, 0.0, z0 + radius));
    let expected = z0 + radius * radius / (2.0 * z0);
    assert!(
        (top.z - expected).abs() < 1e-3 * (expected - z0),
        "the top at {top:?}, not {expected}"
    );
}

#[test]
fn a_chain_held_by_a_wall_and_a_slope_is_filled_by_the_full_plate_through_its_edges() {
    // The wall's face stands square to the plane (no height field), the slope's leaves the rim 60° off its normal (no
    // dome): the full plate, tangent to both.
    let src = wall_and_slope(10.0, pm_numerics::acos(0.5));
    let loops = [chain(2, Continuity::G1)];
    let plate = Plate::new(&src, &loops).expect("a setup");
    assert!(!plate.height && !plate.dome, "the full plate");
    let fill = plate_fill(&src, &loops).expect("a fill");
    assert!(fill.deviation < 1e-3, "off its edges by {}", fill.deviation);
    // (the middle rises above the rim, which it leaves upward on both halves)
    let middle = over(&fill, Vec3::new(0.0, 0.0, 30.0));
    assert!(middle.z > 0.0 && middle.z < 10.0, "the middle at {middle:?}");
}

#[test]
fn a_greville_point_is_the_mean_of_the_inner_knots_and_a_net_over_the_domain_takes_them() {
    let knots = [0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 3.0, 3.0, 3.0];
    assert_eq!(greville(&knots, 3, 0), 0.0);
    assert!((greville(&knots, 3, 1) - 1.0 / 3.0).abs() < 1e-15);
    assert!((greville(&knots, 3, 3) - 2.0).abs() < 1e-15);
    assert_eq!(greville(&knots, 3, 5), 3.0);
    let grid = Grid::new(3, (0.0, 3.0), (0.0, 3.0), 3, 3);
    let poly = Loops2::new(vec![vec![v2(0.5, 0.5), v2(2.5, 0.5), v2(2.5, 2.5), v2(0.5, 2.5)]]);
    let over = over_domain_of(&grid, &poly);
    // (of the six control points each way, the Greville points 0, 1/3, 1, 2, 8/3, 3: four inside)
    assert_eq!(over.iter().filter(|&&o| o).count(), 4);
}

#[test]
fn a_flat_net_keeps_all_of_its_area_and_a_cell_the_outline_crosses_is_divided() {
    let grid = Grid::new(3, (0.0, 1.0), (0.0, 1.0), 4, 4);
    let mut x = vec![0.0; grid.unknowns()];
    for iu in 0..grid.cu {
        for iv in 0..grid.cv {
            let i = grid.idx(iu, iv, 0);
            x[i] = greville(&grid.ku, 3, iu);
            x[i + 1] = greville(&grid.kv, 3, iv);
        }
    }
    let poly = Loops2::new(vec![vec![v2(0.1, 0.1), v2(0.9, 0.1), v2(0.9, 0.9), v2(0.1, 0.9)]]);
    assert!((regularity(&grid, &x, &poly) - 1.0).abs() < 1e-9);
    assert_eq!(sub_cells(&poly, (0.0, 0.25), (0.0, 0.25)), DOME_SUB);
    assert_eq!(sub_cells(&poly, (0.25, 0.5), (0.25, 0.5)), 1);
}
