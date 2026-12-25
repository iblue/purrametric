//! Tests of Newton's equations of the least strain as the assembly forms them, element by element: Jᵀr is half the
//! difference quotient of E, H that of Jᵀr, and the gradient alone Jᵀr, for the coordinates of the control points,
//! those of a pole row, which share their unknowns, the twist of a patch that winds, mirrored or not, and the points
//! beyond a patch.

use std::f64::consts::{FRAC_PI_2, TAU};

use pm_geometry::{Circle2, Development, Frame, Frame2, GridMap, PCurve, Sphere, Surface};
use pm_numerics::{Box2, Motion2, Twist2, Vec2, Vec3, sqrt};

use super::super::FlatLane;
use super::super::FlatPatch;
use super::super::region::PatchRegion;
use super::super::strain_tests::{sphere_patch, start, torus_ring};
use super::super::tests::{around, patch};
use super::*;

/// The step of the difference quotients against the size of what an unknown moves: small against the curvature of E,
/// whose residuals are polynomials of low degree, and large against the rounding of E.
const STEP: f64 = 1e-6;

/// How far a derivative and its difference quotient may differ, against its scale: the rounding over the step and the
/// third derivatives times its square.
const AGREEMENT: f64 = 1e-6;

/// Checks the equations of `problem` at its start: per unknown (every `stride`-th coordinate of a control point, those
/// of a pole row, and every other unknown) the gradient against the difference quotient of E, at the scale of the
/// largest, and the column of H against that of the gradient, each entry at the scale √(JᵀJᵢᵢ JᵀJⱼⱼ) that bounds JᵀJ
/// there, so that the points beyond the patch, which weigh many orders less, are checked as well.
fn check(problem: &Problem<'_>, stride: usize) {
    let (state, levels) = started(problem).expect("a regular grid");
    let mut points = Vec::new();
    for (p, bent) in problem.bent.iter().enumerate() {
        samples(p, bent, &state.splines[p], &levels[p], &mut points).expect("the points of the quadrature");
    }
    let unknowns = Unknowns::of(problem, &state, matches!(problem.holonomy, Holonomy::Free(_)));
    let n = unknowns.count;
    let quadrature = Quadrature::new(problem, &state, &unknowns, points);
    let ties = tie_points(problem, &state);
    let first = vec![0; n];
    let held = |_: usize| false;
    let equations = |state: &State| assembled(problem, state, &unknowns, &quadrature, &ties, &first, &held);
    let e = |state: &State| energy(problem, state, &unknowns, &quadrature, &ties);
    let (normal, gradient, squares, _) = equations(&state);
    // The gradient alone, which a chord step takes, is the right side of the equations.
    assert_eq!(
        gradient_at(problem, &state, &unknowns, &quadrature, &ties, &held),
        gradient
    );
    let g_scale = gradient.iter().fold(0.0, |m: f64, x| m.max(x.abs()));
    assert!(g_scale > 0.0, "the start is strained");
    let control_points = unknowns.rigid;
    // Every stride-th coordinate, those that several control points share (a pole row), and the rest.
    let mut shared: Vec<usize> = Vec::new();
    for (p, spline) in state.splines.iter().enumerate() {
        let firsts: Vec<usize> = (0..spline.points().len()).map(|k| unknowns.of_point(p, k, 0)).collect();
        for (k, &x) in firsts.iter().enumerate() {
            if firsts[..k].contains(&x) && !shared.contains(&x) {
                shared.extend([x, x + 1]);
            }
        }
    }
    let mut checked: Vec<usize> = (0..control_points).step_by(stride).chain(control_points..n).collect();
    checked.extend(shared.iter().filter(|x| **x % stride != 0));
    for j in checked {
        // The angle of R is a number of radians; everything else moves points of the flat.
        let h = if unknowns.turn == Some(j) {
            STEP
        } else {
            STEP * problem.size
        };
        let moved = |by: f64| stepped(&state, &unknowns, &|i| if i == j { by } else { 0.0 });
        let (plus, minus) = (moved(h), moved(-h));
        let quotient = (e(&plus) - e(&minus)) / (2.0 * h);
        assert!(
            (2.0 * gradient[j] - quotient).abs() < AGREEMENT * 2.0 * g_scale,
            "unknown {j} of {n}: 2 Jᵀr {} against {quotient}",
            2.0 * gradient[j]
        );
        let (above, below) = (equations(&plus).1, equations(&minus).1);
        for i in 0..n {
            let column = (above[i] - below[i]) / (2.0 * h);
            let entry = normal.at(i.max(j), i.min(j));
            let scale = sqrt(squares[i] * squares[j]) + entry.abs();
            assert!(
                (entry - column).abs() <= AGREEMENT * scale,
                "H ({i}, {j}) of {n}: {entry} against {column}"
            );
        }
    }
}

/// The problem of the one bent patch `region` of `surface` from `start`, winding with the twist of the start where
/// `winds` gives it as the window, R solved, the patch mirrored where `mirrored`: the flat is then the start mirrored,
/// and its twist that of the start mirrored.
pub(super) fn problem<'a>(
    surface: &'a Surface,
    region: &'a PatchRegion,
    start: &GridMap,
    winds: Option<(f64, Motion2)>,
    mirrored: bool,
) -> Problem<'a> {
    let window = winds.map(|(period, around)| Winding {
        axis: 0,
        start: 0.0,
        period,
        twist: in_map(Twist2::of(around, start.turning(0, region.middle().y)), mirrored),
    });
    Problem {
        bent: vec![Bent {
            surface,
            region,
            mirrored,
            start: start.clone(),
            place: Motion2::IDENTITY,
            window,
        }],
        rigid: Vec::new(),
        ties: Vec::new(),
        holonomy: window.map_or(Holonomy::Identity, |w| Holonomy::Free(w.twist)),
        size: Box2::from_points(start.nodes().iter().map(|n| n.point)).diagonal(),
    }
}

#[test]
fn the_equations_of_a_disc_are_exact_on_it_where_its_boundary_cuts_the_spans_and_beyond_it() {
    // A disc in the parameters of a sphere, so that spans lie on it, are cut by its boundary, and lie beyond it.
    let (sphere, region) = sphere_patch();
    let circle = PCurve::Circle2(Circle2::new(Frame2::new(region.center(), Vec2::X, Vec2::Y), 0.2));
    let disc = PatchRegion::new(&patch(
        sphere.clone(),
        vec![FlatLane {
            pcurve: circle,
            range: (0.0, TAU),
            backwards: false,
            join: None,
            ring: true,
        }],
    ));
    let start = start(&sphere, region);
    check(&problem(&sphere, &disc, &start, None, false), 3);
}

#[test]
fn the_equations_of_a_ring_that_winds_are_exact_in_its_twist_also_mirrored() {
    // A ring of a torus winding around its axis with R solved: the twist acts on the derivative along the period, and
    // mirrored the angle and the y of the velocity change their sign.
    let (surface, region, start, around) = torus_ring();
    for mirrored in [false, true] {
        check(&problem(&surface, &region, &start, Some((TAU, around)), mirrored), 5);
    }
}

#[test]
fn the_equations_of_a_cap_over_its_pole_are_exact_in_the_one_point_of_its_pole_row() {
    // A cap of a sphere around its north pole: the control points of its last row are one unknown point.
    const CAP: f64 = 0.4;
    let sphere = Surface::Sphere(Sphere::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        10.0,
    ));
    let cap = PatchRegion::new(&FlatPatch {
        surface: sphere.clone(),
        against: false,
        loops: vec![vec![around(Vec2::new(0.0, FRAC_PI_2 - CAP), Vec2::X, false)]],
        winds: Some(0),
    });
    let integrated = Development::integrated(
        &sphere,
        Box2::new(Vec2::new(0.0, FRAC_PI_2 - CAP), Vec2::new(TAU, FRAC_PI_2)),
    )
    .expect("integrated");
    let around = integrated.period().expect("over a whole period").2;
    let start = GridMap::new(
        integrated.us().to_vec(),
        integrated.vs().to_vec(),
        integrated.nodes().to_vec(),
        None,
    );
    let problem = problem(&sphere, &cap, &start, Some((TAU, around)), false);
    let (state, _) = started(&problem).expect("a regular grid");
    let unknowns = Unknowns::of(&problem, &state, true);
    assert!(!unknowns.poles[0].is_empty(), "the cap has a pole row");
    check(&problem, 3);
}
