//! Tests of the halvings a map of least strain allows its spans: down to a share of the extent of its patch, the same
//! however the knots of its surface divide its first grid.

use super::*;

#[test]
fn equal_spans_reach_the_finest_share_exactly_and_uneven_ones_the_first_width_below_it() {
    // Eight equal spans over [0, 2]: 2/8 halved seven times is 2/1024, the finest share itself.
    let equal: Vec<f64> = (0..=8).map(|k| 0.25 * f64::from(k)).collect();
    assert_eq!(Levels::first(&equal), vec![7; 8]);
    // The same extent cut where the knots of a surface lie: each span halved until it is no wider than 2/1024, so the
    // finest spans are as wide as those of the equal grid, within a factor two, whatever the first grid.
    let uneven = [0.0, 0.003, 0.25, 2.0];
    let left = Levels::first(&uneven);
    assert_eq!(left, vec![1, 7, 10]);
    for (pair, &halvings) in uneven.windows(2).zip(&left) {
        let finest = (pair[1] - pair[0]) / f64::from(1u32 << halvings);
        assert!(finest <= 2.0 / 1024.0 && finest > 1.0 / 1024.0, "{pair:?}: {finest}");
    }
    // A span already narrower than the finest share is not halved at all.
    assert_eq!(Levels::first(&[0.0, 0.001, 2.0]), vec![0, 10]);
}

#[test]
fn a_halved_span_has_one_halving_fewer_and_one_with_none_left_is_not_halved() {
    let levels = Levels {
        columns: vec![2, 0],
        rows: vec![1],
    };
    let halved = levels.refined(&[true, false], &[true]).expect("halvings left");
    assert_eq!(halved.columns, vec![1, 1, 0]);
    assert_eq!(halved.rows, vec![0, 0]);
    // The same, not halved, stays as it is; a column without halvings left cannot be halved.
    let kept = levels.refined(&[false, false], &[false]).expect("nothing halved");
    assert_eq!((kept.columns, kept.rows), (vec![2, 0], vec![1]));
    assert!(levels.refined(&[false, true], &[false]).is_none());
    assert!(halved.refined(&[false, false, false], &[true, false]).is_none());
}

#[test]
fn the_initial_spline_keeps_the_patch_ends_and_room_for_the_first_refinement() {
    let sliver = parameter_resolution_at(0.0) / 2.0;
    let finest = Levels::finest(&[0.0, 1.0]);
    let grid = [
        0.0,
        sliver,
        finest,
        0.25,
        0.5,
        0.5 + sliver,
        0.75,
        1.0 - finest,
        1.0 - sliver,
        1.0,
    ];
    for periodic in [false, true] {
        let lines = Levels::initial_lines(&grid, periodic).expect("four distinct spans");
        assert_eq!(lines, [0.0, 0.25, 0.5, 0.75, 1.0]);
        assert!(Levels::first(&lines).iter().all(|&left| left > 0));
    }
    assert!(Levels::initial_lines(&[0.0, sliver, 0.5, 0.75, 1.0], true).is_err());
    assert!(Levels::initial_lines(&[0.0, sliver], false).is_err());
}

#[test]
fn even_the_last_halving_on_a_short_translated_axis_gives_distinct_knots() {
    let start = 1.0;
    let lines = [start, start + 32.0 * parameter_resolution_at(start)];
    let halvings = Levels::first(&lines)[0];
    assert!(halvings > 0);
    let step = (lines[1] - start) / f64::from(1u32 << halvings);
    assert!(!same_parameter(lines[1], lines[1] - step));
}
