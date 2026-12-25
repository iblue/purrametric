//! Tests of how the solve of the least strain converges: what holds the flat in the plane, that a grid refined from the
//! solution takes the same few steps however fine it is, and that a solve ends as near to the least as it promises.

use std::f64::consts::{FRAC_PI_2, TAU};

use pm_geometry::{Circle2, Frame2, PCurve};
use pm_numerics::Vec2;
use pm_trace::{TraceLevel, monotonic_clock};

use super::super::FlatLane;
use super::super::FlatPatch;
use super::super::region::PatchRegion;
use super::super::strain_tests::{sphere_patch, start, torus_ring};
use super::super::tests::segment;
use super::equations_tests::problem;
use super::*;

/// The radius in the parameters of the opening of [`square_with_an_opening`].
const OPENING: f64 = 0.12;

/// The patch of [`sphere_patch`] with a round opening of the radius [`OPENING`] in its middle.
fn square_with_an_opening() -> PatchRegion {
    let (sphere, b) = sphere_patch();
    let corners = [b.min, Vec2::new(b.max.x, b.min.y), b.max, Vec2::new(b.min.x, b.max.y)];
    let circle = Circle2::new(Frame2::new(b.center(), Vec2::X, Vec2::Y), OPENING);
    PatchRegion::new(&FlatPatch {
        surface: sphere,
        against: false,
        loops: vec![
            (0..4)
                .map(|k| segment(corners[k], corners[(k + 1) % 4], None))
                .collect(),
            vec![FlatLane {
                pcurve: PCurve::Circle2(circle),
                range: (0.0, TAU),
                backwards: true,
                join: None,
                ring: true,
            }],
        ],
        winds: None,
    })
}

/// `state` with every span of its maps halved, with the halvings left to them.
fn halved(state: &State, levels: &[Levels]) -> (State, Vec<Levels>) {
    let mut finer = state.clone();
    let mut left = Vec::new();
    for (spline, levels) in finer.splines.iter_mut().zip(levels) {
        let (columns, rows) = (vec![true; levels.columns.len()], vec![true; levels.rows.len()]);
        *spline = spline.refined_lines(&columns, &rows);
        left.push(levels.refined(&columns, &rows).expect("halvings left"));
    }
    (finer, left)
}

/// `state` solved, and the steps the solve took.
fn counted(problem: &Problem<'_>, state: State, levels: &[Levels]) -> (State, u64) {
    let (solved, record) = Trace::record(TraceLevel::Spans, "least strain".to_string(), monotonic_clock, || {
        solved(problem, state, levels).expect("solved").0
    });
    (solved, record.expect("recorded").counters.get(Counter::FlatteningSteps))
}

/// The largest distance of the maps of two states of one grid on the patch, after the motion that brings the one best
/// onto the other.
fn apart(problem: &Problem<'_>, a: &State, b: &State) -> f64 {
    let (mut from, mut onto) = (Vec::new(), Vec::new());
    for u in a.splines[0].us() {
        for v in a.splines[0].vs() {
            let uv = Vec2::new(u, v);
            if problem.bent[0].region.holds(uv) {
                from.push(flat_derivatives(problem, a, 0, uv)[0]);
                onto.push(flat_derivatives(problem, b, 0, uv)[0]);
            }
        }
    }
    let motion = Motion2::fitted(&from, &onto).expect("nodes that span the plane");
    let far = |(p, q): (&Vec2, &Vec2)| (motion.apply(*p) - *q).length();
    from.iter().zip(&onto).map(far).fold(0.0, f64::max)
}

#[test]
fn a_patch_is_held_on_itself_and_across_its_width() {
    // The middle of the grid lies in the opening, where nothing but the continuation ties a control point to the patch.
    let (sphere, b) = sphere_patch();
    let opened = square_with_an_opening();
    let start = start(&sphere, b);
    let problem = problem(&sphere, &opened, &start, None, false);
    let (mut state, mut levels) = started(&problem).expect("a regular grid");
    for _ in 0..3 {
        let mut points = Vec::new();
        samples(0, &problem.bent[0], &state.splines[0], &levels[0], &mut points).expect("the points");
        let spline = &state.splines[0];
        let unknowns = Unknowns::of(&problem, &state, false);
        let shares = shares_on_patch(0, spline, &points);
        assert!(shares.iter().all(|s| (0.0..=1.0).contains(s)));
        let [x, y, across] = gauge(&problem, &state, &unknowns, &points)[..] else {
            panic!("a point and a coordinate of another");
        };
        let of = |unknown: usize| {
            let holds = |k: &usize| (0..2).any(|c| unknowns.of_point(0, *k, c) == unknown);
            (0..spline.points().len()).find(holds).expect("a control point")
        };
        let (first, second) = (of(x), of(across));
        assert_eq!(first, of(y));
        let largest = shares.iter().fold(0.0, |m: f64, s| m.max(*s));
        assert_eq!(shares[first], largest);
        let (from, to) = (spline.points()[first], spline.points()[second]);
        assert!(shares[second] > 0.5, "{}", shares[second]);
        assert!(
            (to - from).length() > problem.size / 3.0,
            "{from:?} {to:?} of {}",
            problem.size
        );
        // The coordinate held is the one across the direction between them.
        let along = if across == unknowns.of_point(0, second, 0) {
            to.y - from.y
        } else {
            to.x - from.x
        };
        assert!(along.abs() >= (to - from).length() / sqrt(2.0) - 1e-12);
        (state, levels) = halved(&state, &levels);
    }
    // On the finest of these grids the control points about the middle of the opening lie in it with all of their
    // support, and those about a place beside it on the patch.
    let mut points = Vec::new();
    samples(0, &problem.bent[0], &state.splines[0], &levels[0], &mut points).expect("the points");
    let spline = &state.splines[0];
    let shares = shares_on_patch(0, spline, &points);
    for (place, share) in [(b.center(), 0.0), (b.center() + Vec2::Y * 1.5 * OPENING, 1.0)] {
        for (_, _, k) in acting(spline, &spline.weights(place)) {
            assert_eq!(shares[k], share, "at {place:?}");
        }
    }
}

#[test]
fn a_grid_refined_from_the_solution_takes_few_steps_however_fine_it_is() {
    // A step and the chord step that shows it was enough, also where the patch has an opening; where it winds and R is
    // solved, a few more, as the damping of the first steps lets a change of R through only in part.
    let (sphere, b) = sphere_patch();
    let (opened, square) = (square_with_an_opening(), start(&sphere, b));
    let (torus, ring, integrated, around) = torus_ring();
    let cases = [
        problem(&sphere, &opened, &square, None, false),
        problem(&torus, &ring, &integrated, Some((TAU, around)), false),
    ];
    for (problem, most) in cases.iter().zip([2, 4]) {
        let (state, mut levels) = started(problem).expect("a regular grid");
        let mut state = solved(problem, state, &levels).expect("solved").0;
        for grid in 0..3 {
            let (finer, left) = halved(&state, &levels);
            let (next, steps) = counted(problem, finer, &left);
            assert!(steps <= most, "grid {grid}: {steps} steps instead of {most}");
            (state, levels) = (next, left);
        }
    }
}

#[test]
fn a_solve_ends_as_near_to_the_least_as_it_promises() {
    // Solving on from the solution comes to the least itself: what is left after the first solve is the way there.
    let (sphere, b) = sphere_patch();
    let (opened, square) = (square_with_an_opening(), start(&sphere, b));
    let (torus, ring, integrated, around) = torus_ring();
    let cases = [
        problem(&sphere, &opened, &square, None, false),
        problem(&torus, &ring, &integrated, Some((TAU, around)), false),
    ];
    for (case, problem) in cases.iter().enumerate() {
        let (state, levels) = started(problem).expect("a regular grid");
        let first = solved(problem, state, &levels).expect("solved").0;
        let mut least = first.clone();
        for _ in 0..4 {
            least = solved(problem, least, &levels).expect("solved").0;
        }
        let left = apart(problem, &first, &least);
        assert!(left <= problem.solve_accuracy(), "case {case}: {left}");
    }
}

#[test]
fn a_chord_step_shows_the_least_is_near_only_where_nothing_else_keeps_it_short() {
    let after = |moved: f64, damping: f64| Factored {
        factor: {
            let mut one = SymmetricEnvelope::zeros(vec![0]);
            one.add(0, 0, 1.0);
            one.cholesky().expect("positive")
        },
        scale: vec![1.0],
        damping,
        moved,
    };
    let accuracy = 0.01;
    // Half as long as the step before it at most, and within the accuracy.
    assert!(after(0.02, DAMPING_START).is_near(0.01, accuracy));
    assert!(after(FRAC_PI_2, 0.0).is_near(0.01, accuracy));
    assert!(!after(0.019, DAMPING_START).is_near(0.01, accuracy));
    assert!(!after(1.0, DAMPING_START).is_near(0.011, accuracy));
    // A damping above the first one can be what keeps the steps short.
    assert!(!after(0.02, 10.0 * DAMPING_START).is_near(0.001, accuracy));
}
