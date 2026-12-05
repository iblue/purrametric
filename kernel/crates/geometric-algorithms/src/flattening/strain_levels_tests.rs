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
