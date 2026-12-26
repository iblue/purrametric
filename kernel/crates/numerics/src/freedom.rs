//! The analysis of the Jacobian of a solved system of constraints (a sketch, the mates of an assembly): the
//! directions in which its unknowns can still move, how many independent motions a set of unknowns has, and the rows
//! that depend on other rows.
//!
//! The Jacobian at the solution is decomposed by QR with column pivoting: the rank gives the degrees of freedom
//! (unknowns minus rank), the null space which unknowns can still move, and the dependent rows (Householder in the
//! order of the rows) the redundant constraints. The decomposition runs block by block ([`Matrix::blocks`]): the
//! unknowns of a system couple only through shared constraints, so a system of many separate parts falls apart into
//! small blocks, and a block with a few dozen unknowns costs microseconds where the whole matrix costs seconds. Rank,
//! null space and dependent rows are those of the whole matrix: it is block diagonal after permuting rows and
//! columns.
//!
//! What counts as zero is one number for all of them, [`ANALYSIS_RATIO`]: by how much the equations change per length
//! of the way of an unknown. It has no scale taken from the matrix. So what one part of a system can still do does not
//! depend on another part, nor on how many equations the parts it is joined to have.
//!
//! An equation that changes by more than its unknowns do is divided by the length of its gradient first
//! ([`Matrix::shorten_rows`]), so that its change is a length per length as that of the others: the distance of a
//! point from the extension of a short line changes by thousands where the line turns. Neither the null space nor which
//! rows depend on others changes with the length of a row.
//!
//! Comparisons with operators: none; components of directions, the largest of which is 1, are classified against
//! [`ANALYSIS_RATIO`].

use crate::accuracy::CONSTRAINT_RESOLUTION;
use crate::compare::{Comparison, classify};
use crate::linalg::{Matrix, MatrixBlock, Vector, max_abs};
use crate::math::sqrt;

/// By how much the equations of a system of constraints change at most, per length of the way of an unknown, where they
/// do not hold it: the residuals are lengths and the unknowns are lengths (an angle times a lever where they turn), and
/// no equation changes by more than its unknowns do ([`Matrix::shorten_rows`]), so the Jacobian is a length per length.
///
/// A solved system meets its equations within the constraint resolution. Where an unknown can go by a millimetre, the
/// unit of length, and the others so that no equation leaves that resolution, nothing holds it. This is what is
/// measured everywhere:
///
/// - A pivot of the QR decomposition is by how much the equations change where its unknown goes by the length 1 and
///   those of the pivots before it follow as well as they can. The pivots are the largest there are, so where one is
///   within this ratio, every unknown that is left can go.
/// - The distance of a row from the span of others is by how much its equation can change where theirs hold and the
///   unknowns go by the length 1 together.
/// - A component of a direction whose largest is 1 is how far its unknown goes where another one goes by the length 1.
///
/// Two kinds of small numbers lie on either side of it:
///
/// - Equations that follow from each other wherever they hold differ at a solved system by its residual per length of
///   the lever, at most [`CONSTRAINT_TARGET`](crate::CONSTRAINT_TARGET) per lever where the solve reaches its target.
///   That is below this ratio for levers above a hundredth of a millimetre.
/// - Equations that meet only in a touch, e.g. a place on a line at a distance from a point that is its distance from
///   that line, are the same there, and still nothing can go. The solve comes to a touch by halves and ends between a
///   quarter of its target and the target, at a place off by t with t² / 2L for the distance L, where the rows
///   differ by t / L ≥ √(target / 2L). That is above this ratio up to L = 5 m: the touch holds, as a drag shows. Only a
///   touch met to the last digit, as one drawn with whole numbers, counts as free.
///
/// Depends on the constraint resolution.
pub const ANALYSIS_RATIO: f64 = CONSTRAINT_RESOLUTION;

/// The directions in which the unknowns of a solved system can still move: a basis of the null space of its Jacobian,
/// block by block.
///
/// Invariant: every column of the Jacobian lies in exactly one block, and `place[c]` names it and its position there;
/// each direction of a block has the largest magnitude 1 among its components, and every component within
/// [`ANALYSIS_RATIO`] of that is exactly 0. Established by [`Matrix::freedom`].
///
/// # Cost
/// Per block its columns and a matrix of its directions times its columns; two words per column.
#[derive(Clone, Debug)]
pub struct Freedom {
    blocks: Vec<FreeBlock>,
    place: Vec<(usize, usize)>,
}

/// The free directions of one block: one row per direction, one column per column of the block.
#[derive(Clone, Debug)]
struct FreeBlock {
    directions: Matrix,
}

impl Matrix {
    /// The directions in which the unknowns of a solved system can still move, from its Jacobian (this matrix, one row
    /// per equation and one column per unknown): per block ([`Matrix::blocks`]) a basis of its null space by QR with
    /// the threshold [`ANALYSIS_RATIO`], no row longer than 1. Each direction is scaled so that its largest component
    /// has the magnitude 1, and a component within [`ANALYSIS_RATIO`] counts as zero: the unknown does not move along
    /// the direction. An unknown that no equation touches is a block of its own and moves.
    ///
    /// # Cost
    /// O(m · n) for the blocks, and per block O(mᵦ · nᵦ · min(mᵦ, nᵦ)) for its QR decomposition and O(nᵦ² · rᵦ) for
    /// its null space.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Matrix;
    ///
    /// // x + y = 0 and z free: two directions, and every unknown moves.
    /// let jacobian = Matrix::from_rows(1, 3, vec![1.0, 1.0, 0.0]);
    /// let freedom = jacobian.freedom();
    /// assert_eq!(freedom.directions(), 2);
    /// assert!((0..3).all(|c| freedom.moves(c)));
    /// assert_eq!(freedom.rank_of(&[0, 1]), 1);
    /// ```
    pub fn freedom(&self) -> Freedom {
        let cut = self.shortened_blocks();
        let mut place = vec![(0, 0); self.columns()];
        let mut blocks = Vec::with_capacity(cut.len());
        for (block, rows) in cut {
            // One basis direction of the null space of the block per row.
            let mut directions = rows.qr().null_space(ANALYSIS_RATIO).transposed();
            for j in 0..directions.rows() {
                let scale = max_abs(directions.row(j));
                for k in 0..directions.columns() {
                    let component = directions[(j, k)] / scale;
                    directions[(j, k)] = match classify(component, ANALYSIS_RATIO) {
                        Comparison::Less | Comparison::Greater => component,
                        Comparison::Within => 0.0,
                    };
                }
            }
            for (k, &column) in block.columns.iter().enumerate() {
                place[column] = (blocks.len(), k);
            }
            blocks.push(FreeBlock { directions });
        }
        Freedom { blocks, place }
    }

    /// The blocks of a Jacobian ([`Matrix::blocks`]), each with its matrix, no row of it longer than 1
    /// ([`Matrix::shorten_rows`]). A block holds every entry of its rows that is not zero, so their lengths are those
    /// in the whole matrix.
    ///
    /// # Cost
    /// O(m · n) for the blocks, O(mᵦ · nᵦ) and an allocation per block.
    fn shortened_blocks(&self) -> Vec<(MatrixBlock, Matrix)> {
        self.blocks()
            .into_iter()
            .map(|block| {
                let mut rows = self.submatrix(&block.rows, &block.columns);
                rows.shorten_rows();
                (block, rows)
            })
            .collect()
    }

    /// Divides every row longer than 1 by its length: the equations that change by more than their unknowns do, scaled
    /// to change as much. A shorter row stays: at a special position it is rounding alone, and its direction means
    /// nothing.
    ///
    /// # Cost
    /// O(m · n), in place.
    fn shorten_rows(&mut self) {
        for i in 0..self.rows() {
            let row = self.row_mut(i);
            let length = sqrt(row.iter().fold(0.0, |s, x| s + x * x));
            if length > 1.0 {
                row.iter_mut().for_each(|x| *x /= length);
            }
        }
    }

    /// The rows of a Jacobian that depend on earlier rows ([`Matrix::dependent_rows`]) with the threshold
    /// [`ANALYSIS_RATIO`], no row longer than 1, block by block, ascending: the redundant equations of a system.
    ///
    /// # Cost
    /// O(m · n) for the blocks, and per block O(mᵦ · nᵦ · min(mᵦ, nᵦ)).
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Matrix;
    ///
    /// // x = 1 twice and y = 2: the second row repeats the first.
    /// let jacobian = Matrix::from_rows(3, 2, vec![1.0, 0.0, 1.0, 0.0, 0.0, 1.0]);
    /// assert_eq!(jacobian.redundant_rows(), vec![1]);
    /// ```
    pub fn redundant_rows(&self) -> Vec<usize> {
        let mut rows: Vec<usize> = self
            .shortened_blocks()
            .into_iter()
            .flat_map(|(block, matrix)| {
                let dependent = matrix.dependent_rows(ANALYSIS_RATIO);
                dependent.into_iter().map(move |row| block.rows[row])
            })
            .collect();
        rows.sort_unstable();
        rows
    }

    /// The rows of a Jacobian that `row` is a combination of: why a quantity with this gradient cannot change while the
    /// equations hold. Of rows that depend on each other the earlier ones are taken ([`Matrix::redundant_rows`]), so
    /// the combination is the only one, and a row is part of it where its share is above [`ANALYSIS_RATIO`] of the
    /// largest.
    ///
    /// # Returns
    /// The rows, ascending; none for a row of zeros. None if `row` does not depend on the rows.
    ///
    /// # Preconditions
    /// `row` has an entry per column.
    ///
    /// # Cost
    /// O(m · n) for the blocks, and O(mᵦ · nᵦ · min(mᵦ, nᵦ)) for the block of `row`.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Matrix, Vector};
    ///
    /// // x = 1, y = 2 and z = 3: x + y follows from the first two.
    /// let jacobian = Matrix::identity(3);
    /// assert_eq!(jacobian.rows_giving(&Vector::from_values(vec![1.0, 1.0, 0.0])), Some(vec![0, 1]));
    /// assert_eq!(Matrix::zeros(1, 1).rows_giving(&Vector::from_values(vec![1.0])), None);
    /// ```
    pub fn rows_giving(&self, row: &Vector) -> Option<Vec<usize>> {
        assert_eq!(row.len(), self.columns(), "a row has an entry per column");
        let given = self.rows();
        let mut values = self.values().to_vec();
        values.extend(row.values());
        let (block, rows) = Matrix::from_rows(given + 1, self.columns(), values)
            .shortened_blocks()
            .into_iter()
            .find(|(block, _)| block.rows.contains(&given))
            .expect("every row lies in a block");
        let dependent = rows.dependent_rows(ANALYSIS_RATIO);
        let last = block.rows.len() - 1;
        if !dependent.contains(&last) {
            return None;
        }
        let independent: Vec<usize> = (0..last).filter(|i| !dependent.contains(i)).collect();
        if independent.is_empty() {
            return Some(Vec::new());
        }
        let columns: Vec<usize> = (0..block.columns.len()).collect();
        let of = rows.submatrix(&independent, &columns).transposed();
        let shares = of.qr().solve(&Vector::from_values(rows.row(last).to_vec()));
        let largest = shares.max_abs();
        let taking_part = independent.iter().zip(shares.values());
        Some(
            taking_part
                .filter(|(_, share)| share.abs() > ANALYSIS_RATIO * largest)
                .map(|(&i, _)| block.rows[i])
                .collect(),
        )
    }

    /// Per group of rows of a Jacobian whether removing the group leaves the rank: the redundant constraints of a
    /// system whose constraints have several rows each, whatever their order. With L an orthonormal basis of the left
    /// null space (the dependencies among the rows, the trailing columns of Q), removing the rows S lowers the rank by
    /// |S| − rank(L_S), so a group is removable where its rows of L have full rank: each of its rows is a combination
    /// of the rows outside it. The rank of the Jacobian is decided as in [`Matrix::freedom`]; the rank of L_S, whose
    /// columns are unit vectors, with [`ANALYSIS_RATIO`].
    ///
    /// # Preconditions
    /// Every row of a group is a row of the Jacobian.
    ///
    /// # Cost
    /// O(m · n · min(m, n)) for the decomposition and O(m² · n) for the left null space; per group a decomposition
    /// of its rows of L.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Matrix;
    ///
    /// // x = 1 twice and y = 2, three constraints of one row each: either x is removable, y is not.
    /// let jacobian = Matrix::from_rows(3, 2, vec![1.0, 0.0, 1.0, 0.0, 0.0, 1.0]);
    /// assert_eq!(jacobian.removable_groups(&[vec![0], vec![1], vec![2]]), vec![true, true, false]);
    /// ```
    pub fn removable_groups(&self, groups: &[Vec<usize>]) -> Vec<bool> {
        let mut shortened = self.clone();
        shortened.shorten_rows();
        let qr = shortened.qr();
        let rank = qr.rank(ANALYSIS_RATIO);
        let dependencies: Vec<Vector> = (rank..self.rows()).map(|j| qr.q_column(j)).collect();
        groups
            .iter()
            .map(|group| {
                if group.len() > dependencies.len() {
                    return false;
                }
                let values = group
                    .iter()
                    .flat_map(|&row| dependencies.iter().map(move |d| d[row]))
                    .collect();
                let rows_of_l = Matrix::from_rows(group.len(), dependencies.len(), values);
                rows_of_l.qr().rank(ANALYSIS_RATIO) == group.len()
            })
            .collect()
    }
}

impl Freedom {
    /// The number of independent directions: the unknowns minus the rank of the Jacobian, the degrees of freedom of the
    /// whole system.
    ///
    /// # Cost
    /// O(blocks).
    pub fn directions(&self) -> usize {
        self.blocks.iter().map(|b| b.directions.rows()).sum()
    }

    /// The block of the unknown `column`: unknowns of different blocks move without each other.
    ///
    /// # Preconditions
    /// `column` is a column of the Jacobian.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Matrix;
    ///
    /// // x − y = 0 in a system of x, y and z.
    /// let freedom = Matrix::from_rows(1, 3, vec![1.0, -1.0, 0.0]).freedom();
    /// assert_eq!(freedom.block_of(0), freedom.block_of(1));
    /// assert_ne!(freedom.block_of(0), freedom.block_of(2));
    /// ```
    pub fn block_of(&self, column: usize) -> usize {
        self.place[column].0
    }

    /// True if some direction moves the unknown `column`.
    ///
    /// # Preconditions
    /// `column` is a column of the Jacobian.
    ///
    /// # Cost
    /// O(directions of its block).
    pub fn moves(&self, column: usize) -> bool {
        self.rank_of(&[column]) > 0
    }

    /// True if some direction changes the quantity whose derivatives by the unknowns are `derivatives`, each with its
    /// column: e.g. a coordinate of a point that is no unknown but follows from several. A change within
    /// [`ANALYSIS_RATIO`] of the largest one the unknowns could give together counts as none: there they move and the
    /// quantity stays.
    ///
    /// # Parameters
    /// - `derivatives`: the columns with the derivatives of the quantity by them; a column may come more than once, its
    ///   derivatives add up, and one with the derivative 0 changes nothing.
    ///
    /// # Preconditions
    /// Every column is a column of the Jacobian.
    ///
    /// # Cost
    /// O(d · Σ directions of the blocks touched) for d derivatives; one allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Matrix;
    ///
    /// // x − y = 0: both move, together; their difference stays, their sum changes.
    /// let freedom = Matrix::from_rows(1, 2, vec![1.0, -1.0]).freedom();
    /// assert!(freedom.moves(0) && freedom.moves(1));
    /// assert!(!freedom.changes(&[(0, 1.0), (1, -1.0)]));
    /// assert!(freedom.changes(&[(0, 1.0), (1, 1.0)]));
    /// ```
    pub fn changes(&self, derivatives: &[(usize, f64)]) -> bool {
        let largest: f64 = derivatives.iter().map(|&(_, d)| d.abs()).sum();
        let mut placed: Vec<((usize, usize), f64)> = derivatives.iter().map(|&(c, d)| (self.place[c], d)).collect();
        placed.sort_by_key(|&(place, _)| place);
        placed.chunk_by(|((a, _), _), ((b, _), _)| a == b).any(|terms| {
            let directions = &self.blocks[terms[0].0.0].directions;
            (0..directions.rows()).any(|j| {
                let change: f64 = terms.iter().map(|&((_, k), d)| d * directions[(j, k)]).sum();
                match classify(change, ANALYSIS_RATIO * largest) {
                    Comparison::Less | Comparison::Greater => true,
                    Comparison::Within => false,
                }
            })
        })
    }

    /// The number of independent motions of the unknowns `columns`, the others moving along as they must: the rank of
    /// the directions restricted to these columns, e.g. the degrees of freedom of a rigid body whose six unknowns they
    /// are. Directions of different blocks are independent, so the rank is the sum over the blocks; within a block a
    /// pivot within [`ANALYSIS_RATIO`] counts as zero: the unknowns stay where another one goes by the length 1.
    ///
    /// # Preconditions
    /// Every column is a column of the Jacobian, none twice.
    ///
    /// # Cost
    /// Per block touched a QR decomposition of its directions times the columns chosen in it.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Matrix;
    ///
    /// // x − y = 0 in a system of x, y and z: x and y move together, once; with z twice.
    /// let freedom = Matrix::from_rows(1, 3, vec![1.0, -1.0, 0.0]).freedom();
    /// assert_eq!(freedom.rank_of(&[0, 1]), 1);
    /// assert_eq!(freedom.rank_of(&[0, 1, 2]), 2);
    /// ```
    pub fn rank_of(&self, columns: &[usize]) -> usize {
        let mut chosen: Vec<(usize, usize)> = columns.iter().map(|&c| self.place[c]).collect();
        chosen.sort_unstable();
        assert!(
            chosen.windows(2).all(|w| w[0] != w[1]),
            "the columns of a rank are distinct"
        );
        let mut rank = 0;
        let mut at = 0;
        while at < chosen.len() {
            let block = chosen[at].0;
            let end = at + chosen[at..].partition_point(|&(b, _)| b == block);
            let directions = &self.blocks[block].directions;
            let positions: Vec<usize> = chosen[at..end].iter().map(|&(_, k)| k).collect();
            let all: Vec<usize> = (0..directions.rows()).collect();
            let restricted = directions.submatrix(&all, &positions);
            rank += restricted.qr().rank(ANALYSIS_RATIO);
            at = end;
        }
        rank
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A matrix of two blocks after permuting rows and columns: rows 0 and 2 on columns 0, 2 and 4 (one redundant
    /// row of them), row 1 on columns 1 and 3, and column 5 touched by no row.
    fn blocked() -> Matrix {
        Matrix::from_rows(
            4,
            6,
            vec![
                1.0, 0.0, 2.0, 0.0, 0.0, 0.0, //
                0.0, 1.0, 0.0, -1.0, 0.0, 0.0, //
                2.0, 0.0, 4.0, 0.0, 0.0, 0.0, //
                0.0, 0.0, 1.0, 0.0, 3.0, 0.0,
            ],
        )
    }

    /// The freedom from one dense decomposition of the whole matrix, as a basis and the unknowns it moves: the
    /// general case.
    fn dense(jacobian: &Matrix) -> (usize, Vec<bool>) {
        let directions = jacobian.qr().null_space(ANALYSIS_RATIO).transposed();
        let mut moves = vec![false; jacobian.columns()];
        for j in 0..directions.rows() {
            let direction = directions.row(j);
            let scale = max_abs(direction);
            for (m, motion) in moves.iter_mut().zip(direction) {
                *m |= motion.abs() > ANALYSIS_RATIO * scale;
            }
        }
        (directions.rows(), moves)
    }

    #[test]
    fn the_blocks_give_the_freedom_and_the_dependent_rows_of_the_whole_matrix() {
        let jacobian = blocked();
        assert!(jacobian.blocks().len() > 2, "the matrix falls apart into blocks");
        let freedom = jacobian.freedom();
        let (directions, moves) = dense(&jacobian);
        assert_eq!(freedom.directions(), directions);
        assert_eq!((0..6).map(|c| freedom.moves(c)).collect::<Vec<_>>(), moves);
        let whole = jacobian.dependent_rows(ANALYSIS_RATIO);
        assert_eq!(jacobian.redundant_rows(), whole);
        assert_eq!(whole, vec![2], "the doubled first row");
    }

    #[test]
    fn the_blocks_have_in_every_bit_the_rows_of_the_whole_matrix_shortened() {
        // Two blocks whose rows and columns lie between each other, one row of each longer than 1, and a free column.
        let jacobian = Matrix::from_rows(
            4,
            5,
            vec![
                0.6, 0.0, 0.3, 0.0, 0.0, //
                0.0, 700.0, 0.0, 0.1, 0.0, //
                -1.3, 0.0, 0.7, 0.0, 0.0, //
                0.0, 0.2, 0.0, 0.9, 0.0,
            ],
        );
        let mut whole = jacobian.clone();
        whole.shorten_rows();
        assert!((whole[(1, 1)] - 1.0).abs() < 1e-6 && whole[(0, 0)] == 0.6, "{whole:?}");
        let blocks = jacobian.shortened_blocks();
        assert_eq!(blocks.len(), 3);
        for (block, rows) in &blocks {
            assert_eq!(*rows, whole.submatrix(&block.rows, &block.columns));
        }
    }

    #[test]
    fn what_holds_an_unknown_weakly_does_not_depend_on_how_much_holds_the_others() {
        // x = 0 and x + `weak` y = 0, once alone, then beside a part with many equations of one unknown, then with
        // many unknowns that go along with x.
        const MANY: usize = 30;
        for (weak, held) in [(2.0, true), (0.5, false)] {
            let weak = weak * ANALYSIS_RATIO;
            let columns = 3 + MANY;
            let row = |entries: &[(usize, f64)]| {
                let mut row = vec![0.0; columns];
                entries.iter().for_each(|&(c, x)| row[c] = x);
                row
            };
            let alone = [row(&[(0, 1.0)]), row(&[(0, 1.0), (1, weak)])];
            let beside: Vec<Vec<f64>> = (0..MANY).map(|k| row(&[(2, 1.0), (3 + k, 0.1)])).collect();
            let along: Vec<Vec<f64>> = (0..MANY).map(|k| row(&[(0, 0.7), (3 + k, -0.7)])).collect();
            for (more, free) in [(&[][..], 1 + MANY), (&beside, 1), (&along, 1)] {
                let rows: Vec<Vec<f64>> = alone.iter().chain(more).cloned().collect();
                let jacobian = Matrix::from_rows(rows.len(), columns, rows.concat());
                let freedom = jacobian.freedom();
                let case = format!("{weak:e} beside {} equations", more.len());
                assert_eq!(freedom.moves(1), !held, "{case}");
                assert_eq!(freedom.directions(), free + usize::from(!held), "{case}");
                let redundant = if held { vec![] } else { vec![1] };
                assert_eq!(jacobian.redundant_rows(), redundant, "{case}");
                assert_eq!(jacobian.removable_groups(&[vec![0], vec![1]]), [!held, !held], "{case}");
                let all_but_one: Vec<f64> = [&rows[..1], &rows[2..]].concat().concat();
                let others = Matrix::from_rows(rows.len() - 1, columns, all_but_one);
                let given = others.rows_giving(&Vector::from_values(rows[1].clone()));
                assert_eq!(given, (!held).then(|| vec![0]), "{case}");
            }
        }
    }

    #[test]
    fn a_row_far_longer_than_the_others_hides_neither_what_they_hold_nor_that_they_are_independent() {
        // x + y = 0 and x + (1 + 1/500) y = 0 hold x and y, 2400 z − 2400 w = 0 leaves z and w one motion, and u is
        // held twice by rows as long.
        let long = 2400.0;
        let jacobian = Matrix::from_rows(
            5,
            5,
            vec![
                1.0, 1.0, 0.0, 0.0, 0.0, //
                1.0, 1.002, 0.0, 0.0, 0.0, //
                0.0, 0.0, long, -long, 0.0, //
                0.0, 0.0, 0.0, 0.0, long, //
                0.0, 0.0, 0.0, 0.0, long,
            ],
        );
        let freedom = jacobian.freedom();
        assert_eq!(freedom.directions(), 1);
        let moves: Vec<bool> = (0..5).map(|c| freedom.moves(c)).collect();
        assert_eq!(moves, [false, false, true, true, false]);
        assert_eq!(jacobian.redundant_rows(), vec![4]);
        let groups: Vec<Vec<usize>> = (0..5).map(|row| vec![row]).collect();
        assert_eq!(jacobian.removable_groups(&groups), [false, false, false, true, true]);
    }

    #[test]
    fn a_row_is_given_by_the_earliest_rows_it_is_a_combination_of() {
        // x and y, x again, z and w coupled, and a free unknown.
        let jacobian = Matrix::from_rows(
            4,
            5,
            vec![
                1.0, 0.0, 0.0, 0.0, 0.0, //
                300.0, 100.0, 0.0, 0.0, 0.0, //
                2.0, 0.0, 0.0, 0.0, 0.0, //
                0.0, 0.0, 1.0, -1.0, 0.0,
            ],
        );
        let giving = |row: [f64; 5]| jacobian.rows_giving(&Vector::from_values(row.to_vec()));
        assert_eq!(giving([5.0, 0.0, 0.0, 0.0, 0.0]), Some(vec![0]), "not the doubled row");
        assert_eq!(giving([0.0, 1.0, 0.0, 0.0, 0.0]), Some(vec![0, 1]));
        assert_eq!(giving([3.0, 1.0, 0.0, 0.0, 0.0]), Some(vec![1]), "x takes no part");
        assert_eq!(giving([1.0, 0.0, 2.0, -2.0, 0.0]), Some(vec![0, 3]), "over two blocks");
        assert_eq!(giving([0.0, 0.0, 1.0, 0.0, 0.0]), None, "only the difference is held");
        assert_eq!(giving([0.0, 0.0, 0.0, 0.0, 1.0]), None, "no row touches it");
        assert_eq!(
            giving([0.0; 5]),
            Some(vec![]),
            "what does not change at all needs no row"
        );
    }

    #[test]
    fn a_group_of_rows_is_removable_where_the_other_rows_give_each_of_its_rows() {
        // Two planes of three rows each, the same twice (both removable), and a plane across them that shares one
        // turn with them (one dependent row, but the group not removable).
        let plane = |normal: usize, turns: [usize; 2]| {
            let mut rows = vec![0.0; 18];
            rows[normal] = 1.0;
            rows[6 + 3 + turns[0]] = 1.0;
            rows[12 + 3 + turns[1]] = 1.0;
            rows
        };
        let mut values = plane(2, [0, 1]);
        values.extend(plane(2, [0, 1]));
        values.extend(plane(0, [1, 2]));
        let jacobian = Matrix::from_rows(9, 6, values);
        let groups = [vec![0, 1, 2], vec![3, 4, 5], vec![6, 7, 8]];
        assert_eq!(jacobian.removable_groups(&groups), vec![true, true, false]);
        // Against the general case: the rank without the group.
        let rank = |rows: &[usize]| {
            let all: Vec<usize> = (0..6).collect();
            6 - jacobian.submatrix(rows, &all).freedom().directions()
        };
        for (k, group) in groups.iter().enumerate() {
            let others: Vec<usize> = (0..9).filter(|r| !group.contains(r)).collect();
            assert_eq!(rank(&others) == rank(&(0..9).collect::<Vec<_>>()), k < 2);
        }
        // A group of more rows than there are dependencies is never removable; without rows always.
        assert_eq!(
            jacobian.removable_groups(&[vec![0, 1, 2, 6], vec![]]),
            vec![false, true]
        );
    }

    #[test]
    fn a_quantity_changes_where_a_direction_does_not_cancel_in_it() {
        let freedom = blocked().freedom();
        // Columns 0, 2 and 4 move along (−2, 1, −1/3) alone, 1 and 3 together, 5 freely.
        assert!(!freedom.changes(&[]));
        assert!(!freedom.changes(&[(0, 1.0), (2, 2.0)]));
        assert!(!freedom.changes(&[(2, 1.0), (4, 3.0), (1, 1.0), (3, -1.0)]));
        assert!(freedom.changes(&[(0, 1.0), (2, 1.0)]));
        assert!(freedom.changes(&[(0, 1.0), (2, 2.0), (5, 1.0)]), "in another block");
        // A derivative of 0 changes nothing, and the same column twice adds up.
        assert!(!freedom.changes(&[(5, 0.0), (1, 2.0), (3, -1.0), (3, -1.0)]));
        // One column alone is the general case.
        for column in 0..6 {
            assert_eq!(freedom.changes(&[(column, -3.0)]), freedom.moves(column));
        }
    }

    #[test]
    fn a_rank_counts_the_independent_motions_of_its_columns() {
        let freedom = blocked().freedom();
        // Columns 0, 2, 4 are bound by two independent rows: one motion. Columns 1, 3 by one: one motion. Column 5
        // is free.
        assert_eq!(freedom.directions(), 3);
        assert_eq!(freedom.rank_of(&[0, 2, 4]), 1);
        assert_eq!(freedom.rank_of(&[1, 3]), 1);
        assert_eq!(freedom.rank_of(&[5]), 1);
        assert_eq!(freedom.rank_of(&[0, 1, 2, 3, 4, 5]), 3);
        // A single column moves where its block's direction moves it: every column here.
        assert!((0..6).all(|c| freedom.moves(c)));
        assert_eq!(freedom.rank_of(&[]), 0);
    }

    #[test]
    fn a_determined_unknown_does_not_move() {
        // x = 0, y + z = 0: x is determined, y and z move together.
        let freedom = Matrix::from_rows(2, 3, vec![1.0, 0.0, 0.0, 0.0, 1.0, 1.0]).freedom();
        assert!(!freedom.moves(0));
        assert!(freedom.moves(1) && freedom.moves(2));
        assert_eq!(freedom.rank_of(&[0]), 0);
        assert_eq!(freedom.rank_of(&[0, 1, 2]), 1);
    }

    #[test]
    #[should_panic(expected = "distinct")]
    fn a_rank_takes_each_column_once() {
        let _ = blocked().freedom().rank_of(&[1, 1]);
    }
}
