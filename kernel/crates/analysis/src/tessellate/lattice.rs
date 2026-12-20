//! The lattice of a face: rows of points on its surface, placed by the steps without measuring.
//!
//! The rows run along one parameter direction and divide the extent of the face across them into equal parts, so that
//! a rim along a parameter line is a row; every other row is shifted by half the distance of its points. These are
//! the triangles that are equilateral where both curvatures are scaled to one, the largest that meet the quality. A
//! row around a period closes on itself: its points divide the whole period into equal parts, at least four, and it
//! begins where the rim of the face does, not where the period begins.
//!
//! A lattice has at most as many rows, and a row at most as many points, as a mesh may have points
//! ([`MESH_MAX_POINTS`]): a lattice beyond that is none ([`Rows::evenly`], [`Rows::fits`]), so that the distances of
//! a lattice, which come out as small as a curvature is large, never decide how much is allocated.

use std::cmp::Ordering;
use std::collections::VecDeque;

use pm_numerics::{Box2, Vec2, compare_exact, part_bounds};

use super::{MESH_MAX_POINTS, PERIOD_PIECES};

/// The height of a triangle with sides of one length over its side, √3 / 2: the distance of the rows of a lattice over
/// the distance of the points of a row.
pub(crate) const ROW_HEIGHT: f64 = 0.866_025_403_784_438_6;

/// One row of a lattice.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Row {
    /// The coordinate across the rows at which the row lies.
    pub(crate) across: f64,
    /// The distance of its points in the coordinate along the rows; none for a row without points (a row that is one
    /// point, on a pole).
    pub(crate) between: Option<f64>,
    /// Whether the row is shifted by half that distance.
    pub(crate) shifted: bool,
}

/// The rows of a lattice (see the module).
///
/// Invariant: `along` is 0 (rows along u) or 1 (along v); the rows ascend across. Established by [`Rows::evenly`].
#[derive(Clone, Debug)]
pub(crate) struct Rows {
    pub(crate) along: usize,
    pub(crate) rows: Vec<Row>,
}

impl Rows {
    /// The rows along the direction `along` over `region` that divide its extent across them into the fewest equal
    /// parts no larger than `between_rows`, both ends rows; `between_points` gives the distance of the points of a
    /// row from its coordinate across. None where that takes more rows than a mesh may have points, or `between_rows`
    /// is no positive number.
    ///
    /// # Preconditions
    /// `along` < 2; `region` is bounded with an extent.
    ///
    /// # Cost
    /// O(rows), at most [`MESH_MAX_POINTS`].
    pub(crate) fn evenly(
        along: usize,
        region: Box2,
        between_rows: f64,
        between_points: impl Fn(f64) -> Option<f64>,
    ) -> Option<Rows> {
        let across = 1 - along;
        let (from, to) = (region.min.component(across), region.max.component(across));
        let parts = parts_of(to - from, between_rows, 1)?;
        let rows = part_bounds(from, to, parts)
            .enumerate()
            .map(|(k, at)| Row {
                across: at,
                between: between_points(at),
                shifted: k % 2 == 1,
            })
            .collect();
        Some(Rows { along, rows })
    }

    /// The rows in the order in which a triangulation takes their points: the two outermost, then the middle of every
    /// gap between two rows taken, the gaps of one length before those of half of it.
    ///
    /// A point put into a triangulation displaces the triangles whose circles hold it. A row put between two rows
    /// that are there displaces, with each of its points, the triangles between those two near the point: as many as
    /// the two lie rows apart. Over all rows that is O(log rows) triangles per point. Rows taken one after the other
    /// displace, with every point, the long triangles that reach from the last row to the far side of the face: as
    /// many as a row has points, where the rows are long and few.
    ///
    /// # Cost
    /// O(rows), one allocation each for the order and the gaps.
    pub(crate) fn order(&self) -> Vec<usize> {
        let count = self.rows.len();
        let mut order = Vec::with_capacity(count);
        let Some(last) = count.checked_sub(1) else {
            return order;
        };
        order.push(0);
        if last > 0 {
            order.push(last);
        }
        let mut gaps = VecDeque::from([(0, last)]);
        while let Some((low, high)) = gaps.pop_front() {
            if high - low < 2 {
                continue;
            }
            let middle = low + (high - low) / 2;
            order.push(middle);
            gaps.push_back((low, middle));
            gaps.push_back((middle, high));
        }
        order
    }

    /// True if the lattice has no more points than `room`, each of its rows no more than a mesh may have points: so
    /// many that its points may be made ([`Rows::points`]).
    ///
    /// # Cost
    /// O(rows), no allocation.
    pub(crate) fn fits(&self, region: Box2, closes: bool, room: usize) -> bool {
        let mut left = room;
        for &row in &self.rows {
            let Some(count) = self.count(row, region, closes) else {
                return false;
            };
            if count > left {
                return false;
            }
            left -= count;
        }
        true
    }

    /// The equal parts into which the row `row` divides the extent of `region` along the rows: the fewest no longer
    /// than the distance of its points, at least [`PERIOD_PIECES`] around a period (`closes`). 0 for a row without
    /// points; none where that takes more parts than a mesh may have points.
    fn parts(&self, row: Row, region: Box2, closes: bool) -> Option<usize> {
        let Some(between) = row.between else {
            return Some(0);
        };
        let along = self.along;
        let length = region.max.component(along) - region.min.component(along);
        parts_of(length, between, if closes { PERIOD_PIECES } else { 1 })
    }

    /// How many points [`Rows::points`] gives for the row `row`, without making them; none where they are more than
    /// a mesh may have.
    pub(crate) fn count(&self, row: Row, region: Box2, closes: bool) -> Option<usize> {
        match self.parts(row, region, closes)? {
            0 => Some(0),
            // Between its two ends a row that is neither shifted nor closed has one point more than parts.
            parts if !closes && !row.shifted => Some(parts + 1),
            parts => Some(parts),
        }
    }

    /// The points of the row `row` over `region`, in (u, v), in their order along the row. A row that closes around
    /// its period (`closes`) has its first point at the coordinate `first` along the rows and divides the period into
    /// equal parts, at least [`PERIOD_PIECES`]; any other row divides the extent of the region, a row that is not
    /// shifted with points at both ends.
    ///
    /// # Preconditions
    /// The row has no more points than a mesh may have ([`Rows::fits`]).
    ///
    /// # Cost
    /// O(points of the row), one allocation.
    pub(crate) fn points(&self, row: Row, region: Box2, closes: bool, first: f64) -> Vec<Vec2> {
        let parts = self
            .parts(row, region, closes)
            .expect("the points of a row are made where the lattice fits a mesh");
        if parts == 0 {
            return Vec::new();
        }
        let along = self.along;
        let (from, to) = (region.min.component(along), region.max.component(along));
        let length = to - from;
        let half = if row.shifted { 0.5 } else { 0.0 };
        let at = |x: f64| {
            Vec2::ZERO
                .with_component(along, x)
                .with_component(1 - along, row.across)
        };
        if closes {
            (0..parts)
                .map(|k| at(first + length * ((k as f64 + half) / parts as f64)))
                .collect()
        } else if row.shifted {
            (0..parts)
                .map(|k| at(from + length * ((k as f64 + half) / parts as f64)))
                .collect()
        } else {
            part_bounds(from, to, parts).map(at).collect()
        }
    }
}

/// The fewest equal parts no longer than `between` that divide `length`, at least `least`; none where `between` is no
/// positive number or the parts are more than a mesh may have points. A distance may come out of a curvature as
/// small as it likes; the number of parts is decided in floating point before anything is counted.
fn parts_of(length: f64, between: f64, least: usize) -> Option<usize> {
    let positive = compare_exact(
        between,
        0.0,
        "a distance as it was computed, checked for being positive before it divides",
    ) == Ordering::Greater;
    if !positive || !between.is_finite() {
        return None;
    }
    let parts = (length / between).ceil();
    let fits = compare_exact(
        parts,
        MESH_MAX_POINTS as f64,
        "a count in floating point against the most points of a mesh, which is the decision",
    ) != Ordering::Greater;
    fits.then(|| (parts as usize).max(least))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_rows_divide_the_extent_into_equal_parts_and_every_other_one_is_shifted() {
        let region = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(10.0, 3.0));
        let rows = Rows::evenly(0, region, 0.8, |_| Some(2.0)).expect("a few rows");
        // Four parts of 0.75 are the fewest no larger than 0.8.
        let across: Vec<f64> = rows.rows.iter().map(|r| r.across).collect();
        assert_eq!(across, vec![0.0, 0.75, 1.5, 2.25, 3.0]);
        let whole = rows.points(rows.rows[0], region, false, 0.0);
        assert_eq!(whole.first(), Some(&Vec2::new(0.0, 0.0)));
        assert_eq!(whole.last(), Some(&Vec2::new(10.0, 0.0)));
        assert_eq!(whole.len(), 6);
        let shifted = rows.points(rows.rows[1], region, false, 0.0);
        assert_eq!(shifted.len(), 5);
        assert_eq!(shifted[0], Vec2::new(1.0, 0.75));
        // Around a period a row begins where it is told and has no point twice; a long distance still gives four.
        let around = rows.points(rows.rows[2], region, true, 7.0);
        assert_eq!(around.len(), 5);
        assert_eq!(around[0], Vec2::new(7.0, 1.5));
        assert_eq!(around[4], Vec2::new(15.0, 1.5));
        let few = Rows::evenly(0, region, 5.0, |_| Some(100.0)).expect("a row");
        assert_eq!(few.points(few.rows[0], region, true, 0.0).len(), PERIOD_PIECES);
        // A row on a pole has no points.
        let pole = Rows::evenly(0, region, 5.0, |_| None).expect("a row");
        assert!(pole.points(pole.rows[0], region, true, 0.0).is_empty());
        // The count of a row is the number of its points, whichever kind it is.
        for (rows, closes) in [(&rows, false), (&rows, true), (&few, true), (&pole, true)] {
            for &row in &rows.rows {
                assert_eq!(
                    rows.count(row, region, closes),
                    Some(rows.points(row, region, closes, 0.3).len())
                );
            }
        }
    }

    #[test]
    fn the_rows_are_taken_from_the_outermost_to_the_middles_of_the_gaps() {
        let region = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(10.0, 4.0));
        let order = |rows: usize| {
            // `rows` rows divide the extent into one part fewer.
            let between = 4.0 / (rows as f64 - 1.0);
            Rows::evenly(0, region, between, |_| Some(1.0)).expect("rows").order()
        };
        assert_eq!(order(2), vec![0, 1]);
        assert_eq!(order(3), vec![0, 2, 1]);
        assert_eq!(order(5), vec![0, 4, 2, 1, 3]);
        assert_eq!(order(9), vec![0, 8, 4, 2, 6, 1, 3, 5, 7]);
        // Every row once, whatever their number.
        for rows in 2..40 {
            let mut all = order(rows);
            all.sort_unstable();
            assert_eq!(all, (0..rows).collect::<Vec<_>>());
        }
        // One row, where the face is no longer across than a step.
        let one = Rows {
            along: 0,
            rows: vec![Row {
                across: 0.0,
                between: Some(1.0),
                shifted: false,
            }],
        };
        assert_eq!(one.order(), vec![0]);
    }

    #[test]
    fn a_lattice_of_more_rows_or_points_than_a_mesh_may_have_is_none() {
        let region = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(10.0, 3.0));
        // Rows a billionth of the extent apart, or no distance at all: no rows, and nothing allocated for them.
        for between in [3.0e-9, 0.0, -1.0, f64::INFINITY] {
            assert!(Rows::evenly(0, region, between, |_| Some(1.0)).is_none(), "{between}");
        }
        // A few rows whose points lie a billionth apart: the rows are there, their points are not counted or made.
        let dense = Rows::evenly(0, region, 1.0, |_| Some(1.0e-9)).expect("four rows");
        assert_eq!(dense.count(dense.rows[0], region, false), None);
        assert!(!dense.fits(region, false, MESH_MAX_POINTS));
        // A lattice fits where its points are no more than the room: four rows of 11 and 10 points in turn.
        let rows = Rows::evenly(0, region, 1.0, |_| Some(1.0)).expect("four rows");
        let all: usize = rows
            .rows
            .iter()
            .map(|&row| rows.points(row, region, false, 0.0).len())
            .sum();
        assert_eq!(all, 42);
        assert!(rows.fits(region, false, all));
        assert!(!rows.fits(region, false, all - 1));
    }
}
