//! Tests of the start of the solve of the least strain: the spline through the start of a bent patch on its first
//! grid, which leaves out the lines of the start it does not need and keeps those the turn of the start needs, with
//! every pole line one point.

use std::f64::consts::{FRAC_PI_2, TAU};

use pm_geometry::{Development, Frame, GridMap, Sphere, Surface, SurfaceEval};
use pm_numerics::{Box2, Twist2, Vec2, Vec3};

use super::super::FlatPatch;
use super::super::region::PatchRegion;
use super::super::strain_tests::{region_of, sphere_patch, start, torus_ring};
use super::super::tests::{biquadratic, flight_box, lane, patch, screw_flight, segment};
use super::equations_tests::problem;
use super::*;

/// The largest distance between the points of the start of the first bent patch of `problem` and those of its map in
/// `state`, over the nodes of the grid of the start on the patch: beyond it the surface does not shape the flat.
fn miss_of(problem: &Problem<'_>, state: &State) -> f64 {
    let bent = &problem.bent[0];
    let start = &bent.start;
    start
        .us()
        .iter()
        .flat_map(|&u| start.vs().iter().map(move |&v| Vec2::new(u, v)))
        .filter(|&uv| bent.region.holds(uv))
        .map(|uv| (flat_derivatives(problem, state, 0, uv)[0] - start.point(uv)).length())
        .fold(0.0, f64::max)
}

/// The cells of a spline in u and in v.
fn cells_of(spline: &SplineMap) -> (usize, usize) {
    (spline.us().len() - 1, spline.vs().len() - 1)
}

/// The half angle of the caps of the sphere of [`cap_sphere`] around its pole.
const CAP: f64 = 0.4;

/// The sphere of radius 10 about the origin with its poles on the z axis.
fn cap_sphere() -> Surface {
    Surface::Sphere(Sphere::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        10.0,
    ))
}

#[test]
fn every_other_line_of_a_grid_is_kept_and_its_last() {
    assert_eq!(every_other(&[0.0, 1.0, 2.0, 3.0, 4.0]), vec![0.0, 2.0, 4.0]);
    // Of an odd number of cells the last stays as it is.
    assert_eq!(every_other(&[0.0, 1.0, 2.0, 3.0, 4.0, 5.0]), vec![0.0, 2.0, 4.0, 5.0]);
    assert_eq!(every_other(&[0.5, 1.5]), vec![0.5, 1.5]);
}

#[test]
fn the_first_grid_of_a_start_of_few_cells_is_its_grid_and_the_spline_takes_its_points() {
    // A patch of a sphere, whose start has no more cells than a first grid keeps anyway: nothing is left out, and the
    // spline takes the points of the start at every node.
    let (sphere, area) = sphere_patch();
    let region = region_of(&sphere, area);
    let start = start(&sphere, area);
    let problem = problem(&sphere, &region, &start, None, false);
    let (state, levels) = started(&problem).expect("a regular grid");
    assert_eq!(
        cells_of(&state.splines[0]),
        (start.us().len() - 1, start.vs().len() - 1)
    );
    assert_eq!(
        cells_of(&state.splines[0]),
        (DEVELOPMENT_START_CELLS, DEVELOPMENT_START_CELLS)
    );
    assert_eq!(
        (levels[0].columns.len(), levels[0].rows.len()),
        (DEVELOPMENT_START_CELLS, DEVELOPMENT_START_CELLS)
    );
    assert!(miss_of(&problem, &state) < 1e-12 * problem.size);
}

#[test]
fn the_first_grid_of_a_ring_leaves_out_the_lines_its_start_does_not_need() {
    // A ring of a torus, whose start has twice the cells a first grid needs in either direction: every other line is
    // left out, and the map of the spline, R^s ∘ Ψ, is still the start, also at the nodes left out and at the end of
    // the window.
    let (surface, region, start, around) = torus_ring();
    let problem = problem(&surface, &region, &start, Some((TAU, around)), false);
    let (state, _) = started(&problem).expect("a regular grid");
    let (before, after) = (
        (start.us().len() - 1, start.vs().len() - 1),
        cells_of(&state.splines[0]),
    );
    assert!(
        before.0 > DEVELOPMENT_START_CELLS && before.1 > DEVELOPMENT_START_CELLS,
        "{before:?}"
    );
    assert_eq!(after, (before.0 / 2, before.1 / 2));
    assert!(after.0 <= DEVELOPMENT_START_CELLS && after.1 <= DEVELOPMENT_START_CELLS);
    assert!(miss_of(&problem, &state) < 1e-4 * problem.size);
}

#[test]
fn the_first_grid_of_a_flight_keeps_the_lines_its_turn_needs() {
    // The flight of a screw over nearly two revolutions: its start curls around nearly twice along the flight and is
    // straight across it. The first grid leaves out lines along the flight only while the spline still holds the
    // turn; the general rule against the grid of as few cells as a first grid may have, which cuts the turn short.
    let (surface, area) = (screw_flight(), flight_box(1.8));
    let region = region_of(&surface, area);
    let start = start(&surface, area);
    let problem = problem(&surface, &region, &start, None, false);
    let (state, levels) = started(&problem).expect("a regular grid");
    let cells = cells_of(&state.splines[0]);
    assert!(cells.0 <= DEVELOPMENT_START_CELLS, "{cells:?}");
    assert!(
        cells.1 > DEVELOPMENT_START_CELLS && cells.1 < start.vs().len() - 1,
        "{cells:?}"
    );
    assert_eq!((levels[0].columns.len(), levels[0].rows.len()), cells);
    let miss = miss_of(&problem, &state) / problem.size;
    assert!(miss < 1e-3, "the first grid misses the start by {miss} of its size");

    let bent = &problem.bent[0];
    let mut lines = [start.us().to_vec(), start.vs().to_vec()];
    let whole = start_spline(bent, &[], &lines);
    let held = held_of(bent, Twist2::ZERO, &whole);
    let middles = |lines: &[f64]| -> Vec<f64> { lines.windows(2).map(|pair| (pair[0] + pair[1]) / 2.0).collect() };
    let on_patch = middles(start.us())
        .iter()
        .flat_map(|&u| middles(start.vs()).into_iter().map(move |v| Vec2::new(u, v)))
        .filter(|&uv| region.holds(uv))
        .count();
    assert_eq!(held.len(), on_patch, "a place per cell on the patch");
    assert!(holds_start(bent, Twist2::ZERO, &held, &whole), "the start holds itself");
    assert!(holds_start(bent, Twist2::ZERO, &held, &state.splines[0]));
    while lines[1].len() - 1 > DEVELOPMENT_START_CELLS {
        lines[1] = every_other(&lines[1]);
    }
    let short = start_spline(bent, &[], &lines);
    assert!(!holds_start(bent, Twist2::ZERO, &held, &short));
    // What it would cost: the spline on those few lines misses the nodes of the start it leaves out by more than a
    // tenth of the size of the flat, where the first grid misses them by less than a thousandth.
    let cut = State {
        splines: vec![short],
        places: Vec::new(),
        turn: Twist2::ZERO,
    };
    let cut_miss = miss_of(&problem, &cut) / problem.size;
    assert!(
        cut_miss > 0.1,
        "the grid of few cells misses the start by {cut_miss} of its size"
    );
}

#[test]
fn the_pole_line_of_a_cap_that_winds_is_the_centre_of_its_turn() {
    // A cap of a sphere all the way around its pole: its last line in v is the pole, which the solve takes to the
    // centre of R, and the control points of the pole row of the spline are that point.
    let sphere = cap_sphere();
    let cap = PatchRegion::new(&FlatPatch {
        surface: sphere.clone(),
        against: false,
        loops: vec![vec![lane(Vec2::new(0.0, FRAC_PI_2 - CAP), Vec2::X, TAU, false, None)]],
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
    let bent = &problem.bent[0];
    let turn = bent.window.expect("it winds").twist;
    let poles = pole_lines(bent, turn);
    assert_eq!(poles.len(), 1);
    assert_eq!(poles[0].row, PoleRow { axis: 0, last: true });
    assert_eq!(poles[0].at, FRAC_PI_2);
    assert_eq!(poles[0].point, turn.center().expect("a turn about a point"));

    let (state, _) = started(&problem).expect("a regular grid");
    let spline = &state.splines[0];
    let (nu, nv) = spline.count();
    for i in 0..nu {
        assert_eq!(
            spline.points()[spline.index(i, nv - 1)],
            poles[0].point,
            "control point {i}"
        );
    }
    // Every time of R keeps its centre: the flat takes the whole pole line there.
    for u in [0.0, 1.0, 4.5, TAU] {
        let image = flat_derivatives(&problem, &state, 0, Vec2::new(u, FRAC_PI_2))[0];
        assert!((image - poles[0].point).length() < 1e-12, "at u = {u}");
    }
}

#[test]
fn the_pole_line_of_a_patch_that_does_not_wind_is_the_mean_of_its_start_there() {
    // A quarter of the cap with a corner on the pole: its start, integrated along its meridians, spreads the pole
    // line, and the solve takes the line to the mean of its nodes.
    let sphere = cap_sphere();
    let rim = FRAC_PI_2 - CAP;
    let (top0, low0, low1, top1) = (
        Vec2::new(0.0, FRAC_PI_2),
        Vec2::new(0.0, rim),
        Vec2::new(FRAC_PI_2, rim),
        Vec2::new(FRAC_PI_2, FRAC_PI_2),
    );
    let quarter = PatchRegion::new(&patch(
        sphere.clone(),
        vec![
            segment(top0, low0, None),
            segment(low0, low1, None),
            segment(low1, top1, None),
        ],
    ));
    let start = start(&sphere, Box2::new(low0, top1));
    let problem = problem(&sphere, &quarter, &start, None, false);
    let bent = &problem.bent[0];
    let poles = pole_lines(bent, Twist2::ZERO);
    assert_eq!(poles.len(), 1);
    assert_eq!(poles[0].row, PoleRow { axis: 0, last: true });
    let on_pole: Vec<Vec2> = start
        .us()
        .iter()
        .map(|&u| start.point(Vec2::new(u, FRAC_PI_2)))
        .collect();
    let mean = on_pole.iter().fold(Vec2::ZERO, |sum, &p| sum + p) * (1.0 / on_pole.len() as f64);
    assert!((poles[0].point - mean).length() < 1e-14);
    let spread = on_pole.iter().map(|&p| (p - mean).length()).fold(0.0, f64::max);
    assert!(spread > 1e-3, "the start spreads its pole line: {spread}");

    // The start as the spline takes it: the one point on the pole line, the points of the start elsewhere.
    let (u, below) = (start.us()[3], start.vs()[start.vs().len() - 2]);
    assert_eq!(start_at(bent, &poles, Vec2::new(u, FRAC_PI_2)), poles[0].point);
    assert_eq!(
        start_at(bent, &poles, Vec2::new(u, below)),
        start.point(Vec2::new(u, below))
    );

    let (state, _) = started(&problem).expect("a regular grid");
    let spline = &state.splines[0];
    let (nu, nv) = spline.count();
    for i in 0..nu {
        assert_eq!(
            spline.points()[spline.index(i, nv - 1)],
            poles[0].point,
            "control point {i}"
        );
    }
    assert!((spline.point(Vec2::new(0.7, FRAC_PI_2)) - poles[0].point).length() < 1e-12);
    // Off the pole line the spline is the start at the nodes it keeps.
    let kept = Vec2::new(spline.us()[1], spline.vs()[1]);
    assert!((spline.point(kept) - start.point(kept)).length() < 1e-12);
}

#[test]
fn the_frame_of_a_surface_takes_its_first_fundamental_form_to_the_identity() {
    // L⁻¹ g L⁻ᵀ = I, on a sphere, whose parameter lines cross at right angles, and on a surface whose lines do not.
    let oblique = biquadratic([
        [Vec3::ZERO; 3],
        [
            Vec3::new(0.5, -0.5, 0.0),
            Vec3::new(0.5, 0.0, 0.0),
            Vec3::new(0.5, 0.5, 0.0),
        ],
        [
            Vec3::new(1.0, -1.0, 0.6),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(1.0, 1.0, 0.6),
        ],
    ]);
    for (surface, uv) in [
        (cap_sphere(), Vec2::new(0.3, 0.2)),
        (oblique.clone(), Vec2::new(0.6, 0.8)),
    ] {
        let d = surface.derivatives(uv.x, uv.y, 1);
        let (su, sv) = (d.at(1, 0), d.at(0, 1));
        let form = [su.dot(su), su.dot(sv), sv.dot(sv)];
        let (linv, det) = frame_at(&surface, uv).expect("regular there");
        let [xx, xy, yy] = metric(linv, form);
        assert!((xx - 1.0).abs() < 1e-12 && xy.abs() < 1e-12 && (yy - 1.0).abs() < 1e-12);
        assert!((det - (form[0] * form[2] - form[1] * form[1])).abs() < 1e-12 * det);
    }
    let d = oblique.derivatives(0.6, 0.8, 1);
    assert!(
        d.at(1, 0).dot(d.at(0, 1)).abs() > 0.1,
        "its parameter lines are oblique there"
    );
    // Its side u = 0 is one point: no derivative along it, and no frame.
    assert!(frame_at(&oblique, Vec2::new(0.0, 0.3)).is_none());
}
