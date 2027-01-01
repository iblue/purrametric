//! Tests of the course of a side and of the detail the spanned surface leaves out.

use std::f64::consts::PI;

use pm_numerics::{cos, exp, sin};

use super::super::domain::greville;
use super::super::spanned::UNTURNED;
use super::super::support::v2;
use super::*;

/// The length of the sides the tests are about.
const LONG: f64 = 40.0;

/// A grid over a rectangle `LONG` × `wide` whose two sides along u are x = u and the heights `first` and `second` over
/// it, laid through their places at the control values of 80 even spans, and its net. The inner points do not count.
fn between(wide: f64, first: impl Fn(f64) -> f64, second: impl Fn(f64) -> f64) -> (Grid, Vec<f64>) {
    let grid = Grid::new(5, (0.0, LONG), (0.0, wide), 80, 6);
    let mut net = vec![0.0; grid.unknowns()];
    for i in 0..grid.cu {
        let u = greville(&grid.ku, grid.p, i);
        for j in 0..grid.cv {
            let v = greville(&grid.kv, grid.p, j);
            let share = v / wide;
            let height = first(u) * (1.0 - share) + second(u) * share;
            let k = grid.idx(i, j, 0);
            net[k..k + 3].copy_from_slice(&[u, v, height]);
        }
    }
    (grid, net)
}

/// [`carried`] for a boundary that is the border of the net itself.
fn carried_from(grid: &Grid, net: &[f64], turns: &Turns) -> Result<Option<Vec<f64>>, SolveError> {
    let border = |axis: usize, end: usize, at: f64| {
        let other = grid.rectangle()[1 - axis];
        let fixed = if end == 0 { other.0 } else { other.1 };
        let q = if axis == 0 { v2(at, fixed) } else { v2(fixed, at) };
        grid.point(net, &grid.at(q, 0), 0, 0)
    };
    carried(grid, net, &border, turns)
}

/// The largest height the sides along u lose, the one at v = 0 and the one opposite, at 400 places.
fn lost(grid: &Grid, net: &[f64], turns: &Turns) -> [f64; 2] {
    let less = carried_from(grid, net, turns).expect("a determined course");
    let less = less.as_deref().unwrap_or(net);
    let [_, (start, end)] = grid.rectangle();
    [start, end].map(|v| {
        (0..=400)
            .map(|i| grid.at(v2(LONG * f64::from(i) / 400.0, v), 0))
            .map(|at| (grid.point(net, &at, 0, 0) - grid.point(less, &at, 0, 0)).length())
            .fold(0.0, f64::max)
    })
}

/// A line that runs into a parabola of the second derivative 1/20 at `at` and out of it 12 farther on.
fn bend(at: f64) -> impl Fn(f64) -> f64 {
    move |u| {
        let within = (u - at).clamp(0.0, 12.0);
        0.025 * within * within + 0.05 * within * (u - at - within)
    }
}

#[test]
fn a_side_keeps_a_wave_by_its_length_against_the_width() {
    // a wave of eight periods on one side of a fill half as wide as the wave is long, as wide, and four times as wide
    const WAVE: f64 = LONG / 8.0;
    let wave = |u: f64| 0.1 * cos(2.0 * PI * u / WAVE);
    for widths in [0.5, 1.0, 4.0] {
        let pass = 1.0 / (1.0 + SMOOTHED * widths * widths);
        let kept = pass * pass * pass;
        let (grid, net) = between(widths * WAVE, wave, |_| 0.0);
        let less = carried_from(&grid, &net, &UNTURNED)
            .expect("a determined course")
            .expect("a lone wave");
        // (from a crest to the trough beside it, in the middle of the side)
        let height = |net: &[f64], waves: f64| grid.point(net, &grid.at(v2(waves * WAVE, 0.0), 0), 0, 0).z;
        let share = |net: &[f64]| height(net, 4.0) - height(net, 4.5);
        let share = share(&less) / share(&net);
        assert!((share - kept).abs() < 0.01, "{widths}: {share} of the wave, not {kept}");
    }
}

#[test]
fn a_parabola_and_a_line_are_carried_as_they_are() {
    for wide in [1.0, 40.0, 4000.0] {
        let (grid, mut net) = between(wide, |_| 0.0, |u| 0.3 * u);
        // (the control values of u (40 − u) / 100 are its polar form at the knots inside the support of each function)
        for i in 0..grid.cu {
            let knots = &grid.ku[i + 1..=i + grid.p];
            let (sum, squares) = knots.iter().fold((0.0, 0.0), |(s, q), k| (s + k, q + k * k));
            let of_square = (sum * sum - squares) / (grid.p * (grid.p - 1)) as f64;
            net[grid.idx(i, 0, 2)] = 0.01 * (LONG * sum / grid.p as f64 - of_square);
        }
        assert_eq!(carried_from(&grid, &net, &UNTURNED), Ok(None), "{wide} wide");
    }
}

#[test]
fn detail_both_sides_have_is_carried_and_that_of_one_is_not() {
    let half = |u: f64| 0.5 * bend(14.0)(u);
    let away = |u: f64| -bend(14.0)(u);
    type Height<'a> = &'a dyn Fn(f64) -> f64;
    let (one, moved) = (bend(14.0), bend(16.0));
    let cases: [(&str, Height, bool); 5] = [
        ("the same", &one, true),
        ("half as high", &half, true),
        ("the other way", &away, false),
        ("elsewhere", &moved, false),
        ("none", &|_| 0.0, false),
    ];
    for (name, other, whole) in cases {
        let (grid, net) = between(LONG, &one, other);
        let lost = lost(&grid, &net, &UNTURNED);
        assert_eq!(lost[0] < LINEAR_RESOLUTION, whole, "{name}: {lost:?} lost");
    }
}

#[test]
fn detail_is_the_same_once_turned_as_the_sides_turn() {
    // the opposite side bends the other way, as after half a turn about x
    let away = |u: f64| -bend(14.0)(u);
    let (grid, net) = between(LONG, bend(14.0), away);
    let turned = |weight: f64| [(Mat3::rotation(Vec3::X * PI), weight), UNTURNED[1]];
    assert!(lost(&grid, &net, &turned(1.0))[0] < LINEAR_RESOLUTION);
    let (none, half) = (lost(&grid, &net, &turned(0.0))[0], lost(&grid, &net, &turned(0.5))[0]);
    assert!(
        (half - 0.5 * none).abs() < 1e-6 * none,
        "half of the turn shown: {half} of {none}"
    );
}

#[test]
fn a_short_part_both_sides_have_is_carried_where_one_has_another_far_from_it() {
    // on a strip 4 wide both sides bend at 6, the first one at 26, too
    let both = |u: f64| 0.3 * bend(6.0)(u);
    let (grid, net) = between(4.0, |u| both(u) + 0.3 * bend(26.0)(u), both);
    let less = carried_from(&grid, &net, &UNTURNED)
        .expect("a course")
        .expect("a lone bend");
    let moved = |u: f64| {
        let at = grid.at(v2(u, 0.0), 0);
        (grid.point(&net, &at, 0, 0) - grid.point(&less, &at, 0, 0)).length()
    };
    let largest = |from: f64| (0..=100).map(|i| moved(from + 0.08 * f64::from(i))).fold(0.0, f64::max);
    let (common, lone) = (largest(2.0), largest(22.0));
    assert!(
        common < 0.05 * lone,
        "{common} lost of what both have, {lone} of what one has"
    );
}

#[test]
fn the_corners_stay_and_the_inner_points_too() {
    let (grid, net) = between(LONG, bend(1.0), |_| 0.0);
    let less = carried_from(&grid, &net, &UNTURNED)
        .expect("a course")
        .expect("a lone bend");
    for i in 0..grid.cu {
        for j in 0..grid.cv {
            let corner = (i == 0 || i == grid.cu - 1) && (j == 0 || j == grid.cv - 1);
            let inside = i > 0 && i < grid.cu - 1 && j > 0 && j < grid.cv - 1;
            if corner || inside {
                let k = grid.idx(i, j, 0);
                assert_eq!(less[k..k + 3], net[k..k + 3], "at {i}, {j}");
            }
        }
    }
}

#[test]
fn round_a_closed_side_the_course_runs_on_across_the_seam() {
    // two rims of radius 10, 20 apart; the first one with a bump at the angle `at`
    let less = |at: f64| {
        let grid = Grid::closed_u(5, (0.0, 2.0 * PI * 10.0), (0.0, 20.0), 60, 6);
        let mut net = vec![0.0; grid.unknowns()];
        for i in 0..grid.functions_u() {
            let angle = greville(&grid.ku, grid.p, i) / 10.0;
            let near = exp(-20.0 * (1.0 - cos(angle - at)));
            for j in 0..grid.cv {
                let height = 20.0 * j as f64 / (grid.cv - 1) as f64 + if j == 0 { near } else { 0.0 };
                let k = grid.idx(i, j, 0);
                net[k..k + 3].copy_from_slice(&[10.0 * cos(angle), 10.0 * sin(angle), height]);
            }
        }
        let less = carried_from(&grid, &net, &UNTURNED)
            .expect("a course")
            .expect("a lone bump");
        let height = |angle: f64| {
            let q = v2(10.0 * angle, 0.0);
            grid.point(&less, &grid.at(q, 0), 0, 0).z
        };
        [-0.6, -0.3, 0.0, 0.3, 0.6].map(|off| height(at + off))
    };
    // (30 spans of the grid farther on, half way round)
    let (at_seam, opposite) = (less(0.0), less(PI));
    for (a, b) in at_seam.iter().zip(&opposite) {
        assert!((a - b).abs() < 1e-9, "{at_seam:?} at the seam, {opposite:?} opposite");
    }
    assert!(at_seam[2] < 0.8, "the bump is lower: {at_seam:?}");
}

#[test]
fn two_bends_near_each_other_are_one_and_farther_apart_two() {
    // (the spline of the side takes each bend up over three of its intervals, 1.5 long)
    let run_in = |at: f64| move |u: f64| 0.025 * (u - at).max(0.0) * (u - at).max(0.0);
    let lost_by = |apart: f64| {
        let (grid, net) = between(LONG, run_in(14.0), run_in(14.0 + apart * LONG));
        lost(&grid, &net, &UNTURNED)[0]
    };
    let whole = lost_by(0.05);
    assert!(lost_by(0.002) < 0.2 * whole, "{} of {whole}", lost_by(0.002));
    assert!(lost_by(0.03) > 0.95 * whole, "{} of {whole}", lost_by(0.03));
}

#[test]
fn a_detail_that_drifts_apart_from_the_other_one_is_left_out_without_a_jump() {
    // the detail opposite turns from the first one to another one, until the two have 0.8 in common
    let largest_step = |steps: usize| {
        let less = |i: usize| {
            let angle = 0.6435 * i as f64 / steps as f64;
            let height = |u: f64| 0.1 * (cos(angle) * cos(PI * u / 4.0) + sin(angle) * sin(PI * u / 4.0));
            let (grid, net) = between(LONG, |u| 0.1 * cos(PI * u / 4.0), height);
            let less = carried_from(&grid, &net, &UNTURNED).expect("a course").unwrap_or(net);
            (0..=200)
                .map(|k| {
                    grid.point(&less, &grid.at(v2(LONG * f64::from(k) / 200.0, 0.0), 0), 0, 0)
                        .z
                })
                .collect::<Vec<f64>>()
        };
        let moved = |i: usize| {
            let (from, to) = (less(i), less(i + 1));
            from.iter().zip(&to).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max)
        };
        (0..steps).map(moved).fold(0.0, f64::max)
    };
    let (five, forty) = (largest_step(5), largest_step(40));
    assert!(
        forty < five / 4.0,
        "a jump would stay as large: {five} in five steps, {forty} in forty"
    );
}

#[test]
fn a_side_follows_the_place_of_the_other_ones_bend_without_a_jump() {
    let steepest = |steps: usize| {
        let less = |i: usize| {
            let (grid, net) = between(LONG, bend(14.0), bend(13.0 + 2.0 * i as f64 / steps as f64));
            carried_from(&grid, &net, &UNTURNED).expect("a course").unwrap_or(net)
        };
        let moved = |i: usize| {
            let (from, to) = (less(i), less(i + 1));
            from.iter().zip(&to).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max)
        };
        (0..steps).map(moved).fold(0.0, f64::max) * steps as f64
    };
    let (coarse, fine) = (steepest(100), steepest(400));
    assert!(fine < 1.1 * coarse, "a jump would grow by four: {coarse}, {fine}");
}

#[test]
fn a_course_is_found_beside_narrow_intervals_and_where_the_sides_meet() {
    for wide in [10.0, 4000.0] {
        for narrow in [1e-1, 1e-3, 1e-5] {
            let grid = Grid::new(5, (0.0, LONG), (0.0, wide), 12, 6).with_knots(&[14.0, 14.0 + narrow], &[]);
            let mut net = vec![0.0; grid.unknowns()];
            for i in 0..grid.cu {
                let u = greville(&grid.ku, grid.p, i);
                for j in 0..grid.cv {
                    let k = grid.idx(i, j, 0);
                    let v = greville(&grid.kv, grid.p, j);
                    net[k..k + 3].copy_from_slice(&[u, v, if j == 0 { bend(14.0)(u) } else { 0.0 }]);
                }
            }
            assert!(
                carried_from(&grid, &net, &UNTURNED).is_ok(),
                "{narrow} between two knots, {wide} wide"
            );
        }
    }
    // both sides start in one point; and a grid whose sides along u are points
    let (grid, mut net) = between(LONG, bend(14.0), |_| 0.0);
    for j in 0..grid.cv {
        let k = grid.idx(0, j, 0);
        net[k..k + 3].copy_from_slice(&[0.0; 3]);
    }
    assert!(carried_from(&grid, &net, &UNTURNED).is_ok());
    assert_eq!(carried_from(&grid, &vec![0.0; grid.unknowns()], &UNTURNED), Ok(None));
}
