//! Tests of meowNURBS's energy.

use super::super::domain::greville;
use super::super::v2;
use super::*;

/// How much of a row's sum of absolute values may be left of the sum itself by rounding: a few roundings per cell and
/// entry, on entries that are sums of many cells.
const ROUNDING: f64 = 1e-13;

#[test]
fn an_even_slope_has_no_energy_however_uneven_the_intervals_are() {
    // intervals of 0.05 beside others of 5
    let lines = [[20.0, 20.05, 20.1], [30.0, 30.05, 30.1]];
    let grid = Grid::new(5, (0.0, 60.0), (0.0, 50.0), 12, 10).with_lines(&lines[0], &lines[1], 1);
    let outline = Loops2::new(vec![vec![v2(2.0, 2.0), v2(58.0, 2.0), v2(58.0, 48.0), v2(2.0, 48.0)]]);
    let k = meow_energy(&grid, &outline, FairingEnergy::new(false, outline.area().abs()));
    let slopes: [fn(f64, f64) -> f64; 3] = [|_, _| 1.0, |u, _| u, |_, v| v];
    for (which, slope) in slopes.iter().enumerate() {
        let net: Vec<f64> = (0..grid.cu * grid.cv)
            .map(|i| {
                slope(
                    greville(&grid.ku, grid.p, i / grid.cv),
                    greville(&grid.kv, grid.p, i % grid.cv),
                )
            })
            .collect();
        for i in 0..k.n() {
            let (lo, hi) = (i.saturating_sub(k.band()), (i + k.band() + 1).min(k.n()));
            let parts = (lo..hi).map(|j| k.get(i.max(j), i.min(j)) * net[j]);
            let (sum, size) = parts.fold((0.0_f64, 0.0_f64), |(sum, size), v| (sum + v, size + v.abs()));
            assert!(
                sum.abs() <= ROUNDING * size,
                "slope {which}, row {i}: {sum:e} of {size:e}"
            );
        }
    }
}
