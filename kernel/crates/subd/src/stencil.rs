//! The points a refinement computes with: positions, or stencils that say which cage vertices a point is a weighted sum
//! of, so that the refinement of a mesh of stencils is the refinement of every mesh with the same connectivity.

use std::cmp::Ordering;

use pm_numerics::{VectorSpace, equal_exact};

/// What the refinement of a mesh needs of its points: a zero and the addition of a weighted point.
///
/// Every [`VectorSpace`] is one (positions, scalars, tuples of them), and so is the sparse [`Stencil`], which is no
/// `VectorSpace` because it owns a list and so cannot be `Copy`. The refinement adds its terms in a fixed order, so
/// that the sum of a point is the same on every platform.
pub trait RefinePoint: Clone {
    /// The zero: the point of weight nothing.
    fn zero() -> Self;

    /// Adds `weight` times `other` to this point.
    ///
    /// # Parameters
    /// - `weight`: the weight of `other` in the sum.
    /// - `other`: the point to add.
    fn add_scaled(&mut self, weight: f64, other: &Self);

    /// The weighted sum of `terms` as repeated [`RefinePoint::add_scaled`] on the zero gives it: every term in the order
    /// given, also a term of weight zero. A point that owns a list (a [`Stencil`]) makes the sum in one pass and with one
    /// allocation; the refinement and the combinations of the layout call it.
    ///
    /// # Parameters
    /// - `terms`: the weights and the points they belong to; the iterator is walked twice by a point that sizes its list
    ///   first.
    ///
    /// # Returns
    /// Σ weight · point, bit for bit what the repeated addition gives.
    ///
    /// # Examples
    /// ```
    /// use pm_subd::RefinePoint;
    ///
    /// assert_eq!(f64::sum([(0.5, &1.0), (0.25, &3.0)].into_iter()), 1.25);
    /// ```
    fn sum<'a>(terms: impl Iterator<Item = (f64, &'a Self)> + Clone) -> Self
    where
        Self: 'a,
    {
        let mut sum = Self::zero();
        for (weight, point) in terms {
            sum.add_scaled(weight, point);
        }
        sum
    }

    /// The weighted sum of `terms`, added in the order given: the zero with every term of nonzero weight added. A
    /// weight that is exactly zero is left out, so that a stencil carries no term of a point that is not in the sum.
    ///
    /// # Parameters
    /// - `terms`: the weights and the points they belong to.
    ///
    /// # Returns
    /// Σ weight · point.
    ///
    /// # Examples
    /// ```
    /// use pm_subd::RefinePoint;
    ///
    /// // The midpoint of 1 and 3 and the point 2 · 1 − 3 beyond, as the phantom row of a crease is made.
    /// assert_eq!(f64::combination([(0.5, &1.0), (0.5, &3.0)]), 2.0);
    /// assert_eq!(f64::combination([(2.0, &1.0), (-1.0, &3.0)]), -1.0);
    /// ```
    fn combination<'a>(terms: impl IntoIterator<Item = (f64, &'a Self), IntoIter: Clone>) -> Self
    where
        Self: 'a,
    {
        Self::sum(
            terms
                .into_iter()
                .filter(|(weight, _)| !equal_exact(weight, &0.0, "a structural zero of a matrix of weights")),
        )
    }
}

impl<P: VectorSpace> RefinePoint for P {
    fn zero() -> P {
        P::ZERO
    }

    fn add_scaled(&mut self, weight: f64, other: &P) {
        *self = *self + *other * weight;
    }
}

/// A weighted sum of cage vertices: the list of the dense indices of the vertices with their weights.
///
/// Invariant: the indices are strictly ascending, so a vertex occurs once. Established by [`Stencil::zero`], kept by
/// [`Stencil::unit`] and [`RefinePoint::add_scaled`]. A weight that cancels to exactly zero stays in the list.
///
/// Refining a mesh of stencils gives the stencils of the refined points: the weights of a point of the surface in the
/// vertices of the cage, which is what makes moving a vertex cheap to follow. The weights of a point that is an affine
/// combination of the vertices sum to 1.
///
/// # Cost
/// 24 bytes inline and 16 per term; adding a weighted stencil is O(terms of both).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Stencil {
    terms: Vec<(u32, f64)>,
}

impl Stencil {
    /// The stencil of the vertex with this dense index: itself, with the weight 1.
    ///
    /// # Parameters
    /// - `vertex`: the dense index of the cage vertex, a position in [`CageTopology`](crate::CageTopology).
    ///
    /// # Preconditions
    /// `vertex` < `u32::MAX`.
    ///
    /// # Examples
    /// ```
    /// use pm_subd::Stencil;
    ///
    /// assert_eq!(Stencil::unit(3).terms(), &[(3, 1.0)]);
    /// ```
    pub fn unit(vertex: usize) -> Stencil {
        let index = u32::try_from(vertex).expect("a dense index is below u32::MAX");
        Stencil {
            terms: vec![(index, 1.0)],
        }
    }

    /// The terms: the dense index of a vertex and its weight, in ascending order of the index.
    pub fn terms(&self) -> &[(u32, f64)] {
        &self.terms
    }

    /// The sum of the weights.
    pub fn weight_sum(&self) -> f64 {
        self.terms.iter().map(|&(_, weight)| weight).sum()
    }

    /// The point this stencil stands for at the positions of the cage vertices.
    ///
    /// # Parameters
    /// - `positions`: the position of every vertex, by dense index.
    ///
    /// # Preconditions
    /// Every index of the stencil is a position in `positions`.
    ///
    /// # Cost
    /// O(terms), no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{RefinePoint, Stencil};
    ///
    /// let mut middle = Stencil::zero();
    /// middle.add_scaled(0.5, &Stencil::unit(0));
    /// middle.add_scaled(0.5, &Stencil::unit(2));
    /// let positions = [Vec3::ZERO, Vec3::Y, Vec3::new(2.0, 0.0, 0.0)];
    /// assert_eq!(middle.apply(&positions), Vec3::X);
    /// ```
    pub fn apply<P: RefinePoint>(&self, positions: &[P]) -> P {
        let mut sum = P::zero();
        for &(vertex, weight) in &self.terms {
            sum.add_scaled(weight, &positions[vertex as usize]);
        }
        sum
    }
}

impl RefinePoint for Stencil {
    fn zero() -> Stencil {
        Stencil::default()
    }

    /// Merges the terms of `other`, scaled, into this list: O(terms of both), in place, with a larger list only where
    /// `other` has vertices this one has not.
    fn add_scaled(&mut self, weight: f64, other: &Stencil) {
        let (own, added) = (self.terms.len(), other.terms.len());
        // The vertices in both lists: the merged list has that many terms fewer than both together.
        let (mut shared, mut a, mut b) = (0, 0, 0);
        while a < own && b < added {
            match self.terms[a].0.cmp(&other.terms[b].0) {
                Ordering::Less => a += 1,
                Ordering::Greater => b += 1,
                Ordering::Equal => {
                    shared += 1;
                    a += 1;
                    b += 1;
                }
            }
        }
        let merged = own + added - shared;
        self.terms.resize(merged, (0, 0.0));
        // Merge from the back, so that no term of this list is overwritten before it is read: the place to write is
        // always behind the place to read from this list.
        let (mut a, mut b, mut at) = (own, added, merged);
        while b > 0 {
            let (vertex, other_weight) = other.terms[b - 1];
            at -= 1;
            if a > 0 && self.terms[a - 1].0 > vertex {
                self.terms[at] = self.terms[a - 1];
                a -= 1;
            } else if a > 0 && self.terms[a - 1].0 == vertex {
                self.terms[at] = (vertex, self.terms[a - 1].1 + other_weight * weight);
                a -= 1;
                b -= 1;
            } else {
                self.terms[at] = (vertex, other_weight * weight);
                b -= 1;
            }
        }
    }

    /// The sum with a list sized once for all terms, so that merging a term never makes the list grow.
    fn sum<'a>(terms: impl Iterator<Item = (f64, &'a Stencil)> + Clone) -> Stencil {
        let capacity = terms.clone().map(|(_, point)| point.terms.len()).sum();
        let mut sum = Stencil {
            terms: Vec::with_capacity(capacity),
        };
        for (weight, point) in terms {
            sum.add_scaled(weight, point);
        }
        sum
    }
}

#[cfg(test)]
mod tests {
    use pm_numerics::{SplitMix64, Vec3};

    use super::*;

    #[test]
    fn a_vector_space_is_a_refine_point() {
        let mut p = Vec3::X;
        p.add_scaled(2.0, &Vec3::Y);
        assert_eq!(p, Vec3::new(1.0, 2.0, 0.0));
        assert_eq!(<Vec3 as RefinePoint>::zero(), Vec3::ZERO);
        let mut s = 1.5_f64;
        s.add_scaled(2.0, &0.25);
        assert_eq!(s, 2.0);
    }

    #[test]
    fn stencils_merge_in_ascending_order() {
        let mut s = Stencil::zero();
        s.add_scaled(0.5, &Stencil::unit(5));
        s.add_scaled(0.25, &Stencil::unit(1));
        s.add_scaled(0.25, &Stencil::unit(5));
        assert_eq!(s.terms(), &[(1, 0.25), (5, 0.75)]);
        assert_eq!(s.weight_sum(), 1.0);
        let mut t = Stencil::unit(3);
        t.add_scaled(2.0, &s);
        assert_eq!(t.terms(), &[(1, 0.5), (3, 1.0), (5, 1.5)]);
    }

    /// The merge of two lists of terms as the textbook gives it: a new list from the two sorted lists, a vertex in both
    /// getting the sum of the first weight and the scaled second one.
    fn merged(first: &[(u32, f64)], second: &[(u32, f64)], weight: f64) -> Vec<(u32, f64)> {
        let mut merged: Vec<(u32, f64)> = first.to_vec();
        for &(vertex, w) in second {
            match merged.iter_mut().find(|(v, _)| *v == vertex) {
                Some(term) => term.1 += w * weight,
                None => merged.push((vertex, w * weight)),
            }
        }
        merged.sort_by_key(|&(vertex, _)| vertex);
        merged
    }

    /// A stencil of some of the vertices below `vertices`, with weights that are no round numbers.
    fn random_stencil(random: &mut SplitMix64, vertices: u32) -> Stencil {
        let mut stencil = Stencil::zero();
        for vertex in 0..vertices {
            if random.below(3) == 0 {
                stencil.add_scaled(random.between(-2.0, 2.0), &Stencil::unit(vertex as usize));
            }
        }
        stencil
    }

    #[test]
    fn adding_a_weighted_stencil_in_place_is_the_merge_of_the_two_lists() {
        let mut random = SplitMix64::new(11);
        for _ in 0..300 {
            let (mut first, second) = (random_stencil(&mut random, 12), random_stencil(&mut random, 12));
            let weight = random.between(-3.0, 3.0);
            let expected = merged(first.terms(), second.terms(), weight);
            first.add_scaled(weight, &second);
            assert_eq!(first.terms(), expected.as_slice());
        }
    }

    #[test]
    fn a_term_that_cancels_to_zero_stays_in_the_list_and_a_zero_weight_adds_its_vertices() {
        let mut stencil = Stencil::unit(2);
        stencil.add_scaled(-1.0, &Stencil::unit(2));
        assert_eq!(stencil.terms(), &[(2, 0.0)]);
        stencil.add_scaled(0.0, &Stencil::unit(5));
        assert_eq!(stencil.terms(), &[(2, 0.0), (5, 0.0)]);
    }

    #[test]
    fn a_sum_of_stencils_is_the_repeated_addition_to_the_zero_bit_for_bit() {
        let mut random = SplitMix64::new(5);
        for _ in 0..200 {
            let count = 1 + random.below(6) as usize;
            let points: Vec<Stencil> = (0..count).map(|_| random_stencil(&mut random, 10)).collect();
            // Some weights are exactly zero: the sum keeps their vertices, as the repeated addition does.
            let weights: Vec<f64> = (0..count)
                .map(|_| {
                    if random.below(4) == 0 {
                        0.0
                    } else {
                        random.between(-2.0, 2.0)
                    }
                })
                .collect();
            let mut repeated = Stencil::zero();
            for (weight, point) in weights.iter().zip(&points) {
                repeated.add_scaled(*weight, point);
            }
            let sum = Stencil::sum(weights.iter().copied().zip(&points));
            assert_eq!(sum, repeated);
        }
    }

    #[test]
    fn a_combination_leaves_out_the_terms_of_weight_zero_that_a_sum_keeps() {
        let (a, b) = (Stencil::unit(1), Stencil::unit(4));
        let terms = [(0.0, &a), (2.0, &b)];
        assert_eq!(Stencil::sum(terms.into_iter()).terms(), &[(1, 0.0), (4, 2.0)]);
        assert_eq!(Stencil::combination(terms).terms(), &[(4, 2.0)]);
    }

    #[test]
    fn the_sum_of_positions_and_of_numbers_is_the_repeated_addition() {
        let points = [Vec3::X, Vec3::new(0.0, 2.0, 1.0), Vec3::new(-1.0, 0.5, 4.0)];
        let weights = [0.5, 0.25, -2.0];
        let mut repeated = Vec3::ZERO;
        for (weight, point) in weights.iter().zip(&points) {
            repeated.add_scaled(*weight, point);
        }
        assert_eq!(Vec3::sum(weights.iter().copied().zip(&points)), repeated);
        assert_eq!(f64::sum([(2.0, &1.5), (-1.0, &0.25)].into_iter()), 2.75);
    }

    #[test]
    fn applying_a_stencil_is_the_same_sum_as_the_refinement_of_points() {
        let positions = [
            Vec3::new(1.0, 2.0, 3.0),
            Vec3::new(-4.0, 0.5, 2.0),
            Vec3::new(0.0, 7.0, -1.0),
        ];
        let weights = [0.125, 0.5, 0.375];
        let mut stencil = Stencil::zero();
        let mut point = Vec3::ZERO;
        for (k, &w) in weights.iter().enumerate() {
            stencil.add_scaled(w, &Stencil::unit(k));
            point.add_scaled(w, &positions[k]);
        }
        assert_eq!(stencil.apply(&positions), point);
    }
}
