//! Tests of the boundaries of the patches and how going around each moves the flat: the rims of a band go around by R
//! and by R⁻¹, every other boundary comes back, the powers add up to 0, and more than two boundaries that go around
//! are refused.

use std::f64::consts::TAU;
use std::iter::once;

use pm_geometry::{Circle2, Frame2, PCurve};
use pm_numerics::Vec2;

use super::layout::{boundary_turns, one_band};
use super::tests::{
    band, cone_band, cylinder, cylinder_band, cylinder_halves, fourth_square, ground, origin_in_first, rectangle,
    segment, sphere_band_whole_and_halves, squares, strip,
};
use super::*;

/// The powers of R of the boundaries of `flat`, sorted, after checking that they add up to 0.
fn powers(flat: &Flattening) -> Vec<i32> {
    let windows: Vec<Option<Window>> = flat.maps.iter().map(|m| m.window).collect();
    let mut powers: Vec<i32> = boundary_turns(&flat.patches, &flat.joins, &flat.join_turns, &windows)
        .into_iter()
        .map(|(_, k)| k)
        .collect();
    assert_eq!(
        powers.iter().sum::<i32>(),
        0,
        "the boundaries together bound the patches"
    );
    powers.sort_unstable();
    powers
}

/// The window of a patch around a period of 2π along u, one period on moving the flat by Rᵏ for `turn` k.
fn around(turn: i32) -> Option<Window> {
    Some(Window {
        axis: 0,
        start: 0.0,
        period: TAU,
        turn,
    })
}

#[test]
fn the_rims_of_a_band_go_around_by_r_and_by_its_inverse() {
    // A band whose window goes around, by a translation and by a rotation, and two halves of a band whose second join
    // goes around instead of a window.
    assert_eq!(powers(&cylinder_band(0.3)), vec![-1, 1]);
    assert_eq!(powers(&cone_band(0.0)), vec![-1, 1]);
    assert_eq!(powers(&cylinder_halves()), vec![-1, 1]);
    // The same of double curvature: a band of a sphere whose R the least strain decides, in one patch that winds and
    // in two halves.
    let (one, two) = sphere_band_whole_and_halves();
    assert_eq!(powers(&one), vec![-1, 1]);
    assert_eq!(powers(&two), vec![-1, 1]);
}

#[test]
fn the_boundaries_of_patches_without_a_band_come_back() {
    // A plate with a drilled hole: its rim and the hole.
    let mut plate = rectangle(0.0, 0.0, 4.0, 2.0, [None; 4]);
    plate.loops.push(vec![FlatLane {
        pcurve: PCurve::Circle2(Circle2::new(Frame2::new(Vec2::new(2.0, 1.0), Vec2::X, Vec2::Y), 0.5)),
        range: (0.0, TAU),
        backwards: true,
        join: None,
        ring: true,
    }]);
    let origin = FlatOrigin {
        patch: 0,
        uv: Vec2::new(1.0, 0.5),
    };
    let flat = Flattening::new(vec![plate], Vec::new(), origin).expect("a flattening");
    assert_eq!(powers(&flat), vec![0, 0]);
    // A strip of three patches in a row; squares around a point with a slit between two of them, whose boundary runs
    // into the slit, and closed, whose boundary runs around the outside only.
    assert_eq!(powers(&strip()), vec![0]);
    for closed in [false, true] {
        let (patches, joins) = squares(fourth_square(closed), closed);
        let flat = Flattening::new(patches, joins, origin_in_first()).expect("a flattening");
        assert_eq!(powers(&flat), vec![0]);
    }
}

#[test]
fn a_hole_whose_lanes_lie_on_either_side_of_the_window_comes_back() {
    // A band around a cylinder with a square hole across u = 0, its left side given one period on: each step between
    // the two lifts moves the image by R or R⁻¹, and the two steps cancel.
    let mut patch = band(cylinder(2.0), 3.0);
    let corners = [
        Vec2::new(-0.2, 1.0),
        Vec2::new(0.2, 1.0),
        Vec2::new(0.2, 2.0),
        Vec2::new(-0.2, 2.0),
    ];
    let on = Vec2::new(TAU, 0.0);
    patch.loops.push(vec![
        segment(corners[0] + on, corners[3] + on, None),
        segment(corners[3], corners[2], None),
        segment(corners[2], corners[1], None),
        segment(corners[1], corners[0], None),
    ]);
    let turns: Vec<i32> = boundary_turns(&[patch], &[], &[], &[around(1)])
        .into_iter()
        .map(|(_, k)| k)
        .collect();
    assert_eq!(turns, vec![1, -1, 0]);
}

#[test]
fn three_tubes_on_a_plate_go_around_only_where_at_most_two_of_them_do() {
    // A plate with an outer rim and two holes, a tube on each of the three: the boundaries are the free rims of the
    // tubes, each going around as its tube does. Two that go around by R and by R⁻¹ and one that comes back are one
    // band with a hole; three held to R, as a solve that holds every way to R would hold them, are two independent
    // ways that go around.
    let ring = |center: Vec2, radius: f64, backwards: bool, join: usize| FlatLane {
        pcurve: PCurve::Circle2(Circle2::new(Frame2::new(center, Vec2::X, Vec2::Y), radius)),
        range: (0.0, TAU),
        backwards,
        join: Some(join),
        ring: true,
    };
    let plate = FlatPatch {
        surface: ground(),
        against: false,
        loops: vec![
            vec![ring(Vec2::ZERO, 10.0, false, 0)],
            vec![ring(Vec2::new(-4.0, 0.0), 1.0, true, 1)],
            vec![ring(Vec2::new(4.0, 0.0), 1.0, true, 2)],
        ],
        winds: None,
    };
    let tube = |j: usize| {
        let mut tube = band(cylinder(1.0), 3.0);
        tube.loops[0][0].join = Some(j);
        tube
    };
    let patches = vec![plate, tube(0), tube(1), tube(2)];
    let joins: Vec<FlatJoin> = (0..3)
        .map(|j| FlatJoin {
            sides: [(0, j, 0), (j + 1, 0, 0)],
        })
        .collect();
    let windows = |turns: [i32; 3]| -> Vec<Option<Window>> { once(None).chain(turns.map(around)).collect() };
    let band_with_hole = windows([1, -1, 0]);
    let turns: Vec<(FlatPath, i32)> = boundary_turns(&patches, &joins, &[0; 3], &band_with_hole);
    assert_eq!(turns.iter().map(|(_, k)| *k).collect::<Vec<i32>>(), vec![-1, 1, 0]);
    assert_eq!(one_band(&patches, &joins, &[0; 3], &band_with_hole), Ok(()));
    assert_eq!(
        one_band(&patches, &joins, &[0; 3], &windows([1, 1, 1])),
        Err(FlatteningError::WaysGoAround(
            (1..4)
                .map(|t| FlatPath {
                    joins: Vec::new(),
                    patches: vec![t],
                })
                .collect()
        ))
    );
}
