//! The points a refinement computes with: positions, or stencils that say which cage vertices a point is a weighted sum
//! of, so that the refinement of a mesh of stencils is the refinement of every mesh with the same connectivity.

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
    fn combination<'a>(terms: impl IntoIterator<Item = (f64, &'a Self)>) -> Self
    where
        Self: 'a,
    {
        let mut sum = Self::zero();
        for (weight, point) in terms {
            if !equal_exact(&weight, &0.0, "a structural zero of a matrix of weights") {
                sum.add_scaled(weight, point);
            }
        }
        sum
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

    /// Merges the terms of `other`, scaled, into this list: O(terms of both).
    fn add_scaled(&mut self, weight: f64, other: &Stencil) {
        let mut merged = Vec::with_capacity(self.terms.len() + other.terms.len());
        let (mut a, mut b) = (self.terms.iter().peekable(), other.terms.iter().peekable());
        loop {
            match (a.peek(), b.peek()) {
                (Some(&&(i, wi)), Some(&&(j, wj))) => match i.cmp(&j) {
                    std::cmp::Ordering::Less => {
                        merged.push((i, wi));
                        a.next();
                    }
                    std::cmp::Ordering::Greater => {
                        merged.push((j, wj * weight));
                        b.next();
                    }
                    std::cmp::Ordering::Equal => {
                        merged.push((i, wi + wj * weight));
                        a.next();
                        b.next();
                    }
                },
                (Some(&&term), None) => {
                    merged.push(term);
                    a.next();
                }
                (None, Some(&&(j, wj))) => {
                    merged.push((j, wj * weight));
                    b.next();
                }
                (None, None) => break,
            }
        }
        self.terms = merged;
    }
}

#[cfg(test)]
mod tests {
    use pm_numerics::Vec3;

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
