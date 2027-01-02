//! The arithmetic of a refinement without its structure. The refinement of a mesh finds out for every new point which
//! points it is a weighted sum of; for a cage whose vertices move and whose faces stay, these sums are the same each
//! time. A [`Recipe`] notes them once and computes the points for any positions.

use std::cell::RefCell;
use std::ops::Range;
use std::rc::Rc;

use crate::RefinePoint;

/// Weighted sums of points, each of the points given and of the sums before it.
///
/// Invariant: the terms of a sum name only points given and earlier sums; the results name points given and sums.
/// Established by [`Recipe::record`].
///
/// # Cost
/// 12 bytes per term, 4 per sum and 4 per result.
#[derive(Clone, Debug, Default)]
pub struct Recipe {
    /// The number of points given.
    inputs: usize,
    sums: Sums,
    /// The points that are the results, in their order.
    results: Vec<u32>,
}

/// The sums of a recipe: the weights and the points of their terms, in the order in which they are added.
#[derive(Clone, Debug, Default)]
struct Sums {
    weights: Vec<f64>,
    /// The point of each term: below the number of points given one of those, from there on a sum.
    points: Vec<u32>,
    /// The end of the terms of each sum.
    ends: Vec<u32>,
}

impl Sums {
    fn terms(&self, sum: usize) -> Range<usize> {
        let start = if sum == 0 { 0 } else { self.ends[sum - 1] as usize };
        start..self.ends[sum] as usize
    }
}

/// A point of a computation that [`Recipe::record`] notes: it stands for a position and knows none.
#[derive(Clone, Debug)]
pub struct Recorded {
    /// The sums noted so far and the number of points given; none for the zero.
    tape: Option<(Rc<RefCell<Sums>>, usize)>,
    /// The number of the point, as the terms of the sums name it; 0 for the zero.
    point: u32,
}

impl Recorded {
    /// Notes the sum of `terms`.
    fn noted(tape: &(Rc<RefCell<Sums>>, usize), terms: impl Iterator<Item = (f64, u32)>) -> Recorded {
        let (sums, inputs) = tape;
        let mut sums = sums.borrow_mut();
        for (weight, point) in terms {
            sums.weights.push(weight);
            sums.points.push(point);
        }
        let end = u32::try_from(sums.points.len()).expect("a recipe has fewer than u32::MAX terms");
        sums.ends.push(end);
        let point = u32::try_from(inputs + sums.ends.len() - 1).expect("a recipe has fewer than u32::MAX points");
        Recorded {
            tape: Some(tape.clone()),
            point,
        }
    }
}

impl RefinePoint for Recorded {
    fn zero() -> Recorded {
        Recorded { tape: None, point: 0 }
    }

    /// Notes a sum of its own: the terms of this point, if it is a sum, and the new one behind them.
    fn add_scaled(&mut self, weight: f64, other: &Recorded) {
        let Some(tape) = &other.tape else {
            return;
        };
        let own: Vec<(f64, u32)> = match (&self.tape, (self.point as usize).checked_sub(tape.1)) {
            (None, _) => Vec::new(),
            (Some(_), None) => vec![(1.0, self.point)],
            (Some(_), Some(sum)) => {
                let sums = tape.0.borrow();
                sums.terms(sum).map(|k| (sums.weights[k], sums.points[k])).collect()
            }
        };
        *self = Recorded::noted(tape, own.into_iter().chain([(weight, other.point)]));
    }

    fn sum<'a>(terms: impl Iterator<Item = (f64, &'a Recorded)> + Clone) -> Recorded {
        let mut given = terms.filter(|(_, point)| point.tape.is_some());
        let Some(tape) = given.clone().find_map(|(_, point)| point.tape.as_ref()) else {
            return Recorded::zero();
        };
        Recorded::noted(tape, given.by_ref().map(|(weight, point)| (weight, point.point)))
    }
}

impl Recipe {
    /// Notes what `compute` does with points, e.g. some steps of [`Mesh::refine`](crate::Mesh::refine).
    ///
    /// # Parameters
    /// - `inputs`: the number of points that are given.
    /// - `compute`: the computation. It is given a stand-in for each point and returns those of its results and
    ///   whatever else it finds out, e.g. the faces between them.
    ///
    /// # Returns
    /// The recipe and the second part of what `compute` returned.
    ///
    /// # Preconditions
    /// `compute` returns points it was given and sums of them, no zero.
    ///
    /// # Cost
    /// The computation once. The list of the terms grows with it.
    ///
    /// # Examples
    /// ```
    /// use pm_subd::{Recipe, RefinePoint};
    ///
    /// let (middle, ()) = Recipe::record(2, |p| (vec![RefinePoint::sum([(0.5, &p[0]), (0.5, &p[1])].into_iter())], ()));
    /// assert_eq!(middle.apply(&[1.0, 3.0]), [2.0]);
    /// assert_eq!(middle.apply(&[5.0, 6.0]), [5.5]);
    /// ```
    pub fn record<T>(inputs: usize, compute: impl FnOnce(&[Recorded]) -> (Vec<Recorded>, T)) -> (Recipe, T) {
        let tape = Rc::new(RefCell::new(Sums::default()));
        let given: Vec<Recorded> = (0..inputs)
            .map(|i| Recorded {
                tape: Some((tape.clone(), inputs)),
                point: u32::try_from(i).expect("a recipe has fewer than u32::MAX points"),
            })
            .collect();
        let (points, rest) = compute(&given);
        let results = points
            .iter()
            .map(|point| {
                assert!(point.tape.is_some(), "a result is a point given or a sum");
                point.point
            })
            .collect();
        let sums = tape.take();
        (Recipe { inputs, sums, results }, rest)
    }

    /// The results at the given positions, bit for bit what the recorded computation gives for them.
    ///
    /// # Parameters
    /// - `points`: the points given, in the order in which the computation was given them.
    ///
    /// # Returns
    /// The results in their order.
    ///
    /// # Preconditions
    /// As many points as were recorded.
    ///
    /// # Cost
    /// One addition of a weighted point per term, two allocations.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Recipe, RefinePoint};
    ///
    /// let (last, ()) = Recipe::record(2, |p| (vec![p[1].clone()], ()));
    /// assert_eq!(last.apply(&[Vec3::X, Vec3::Y]), [Vec3::Y]);
    /// ```
    pub fn apply<P: RefinePoint>(&self, points: &[P]) -> Vec<P> {
        assert_eq!(points.len(), self.inputs, "one position per point given");
        let mut all = Vec::with_capacity(self.inputs + self.sums.ends.len());
        all.extend_from_slice(points);
        for sum in 0..self.sums.ends.len() {
            let terms = self.sums.terms(sum);
            let weights = &self.sums.weights[terms.clone()];
            let from = &self.sums.points[terms];
            let point = P::sum(weights.iter().zip(from).map(|(&weight, &k)| (weight, &all[k as usize])));
            all.push(point);
        }
        self.results.iter().map(|&k| all[k as usize].clone()).collect()
    }
}

#[cfg(test)]
mod tests {
    use pm_numerics::Vec3;

    use super::*;
    use crate::{Cage, CageBuilder, Mesh, Sharpness};

    /// A box with a creased, a semi-sharp and many smooth edges, so that every rule of the refinement occurs.
    fn tagged_box() -> Cage {
        let mut builder = CageBuilder::new(&Cage::new());
        let corners: Vec<_> = (0..8)
            .map(|k| {
                let side = |bit: usize| f64::from(u8::from(k & bit != 0));
                builder.add_vertex(Vec3::new(side(1), 1.3 * side(2), 0.7 * side(4)))
            })
            .collect();
        for face in [
            [0, 2, 3, 1],
            [4, 5, 7, 6],
            [0, 1, 5, 4],
            [2, 6, 7, 3],
            [0, 4, 6, 2],
            [1, 3, 7, 5],
        ] {
            builder.add_face(&face.map(|k: usize| corners[k]));
        }
        for (a, b, sharpness) in [
            (0, 1, Sharpness::Crease),
            (1, 3, Sharpness::Crease),
            (4, 5, Sharpness::Semi(1.5)),
        ] {
            let edge = builder
                .edge_between(corners[a], corners[b])
                .expect("an edge of the box");
            builder.set_sharpness(edge, sharpness);
        }
        builder.finish().cage
    }

    #[test]
    fn the_recipe_of_a_refinement_has_its_bits_at_other_positions() {
        let cage = tagged_box();
        let refined = |mut mesh: Mesh<Vec3>| {
            for _ in 0..3 {
                mesh = mesh.refine().mesh;
            }
            mesh.points().to_vec()
        };
        let (recipe, faces) = Recipe::record(cage.vertex_count(), |points| {
            let mut mesh = Mesh::from_cage(&cage, |_, rank| points[rank].clone());
            for _ in 0..3 {
                mesh = mesh.refine().mesh;
            }
            (mesh.points().to_vec(), mesh.face_count())
        });
        assert_eq!(faces, 6 * 64);
        for shift in [0.0, 0.1, -7.3] {
            let moved: Vec<Vec3> = cage
                .positions()
                .iter()
                .enumerate()
                .map(|(i, &p)| p + Vec3::new(shift * i as f64, shift, -shift / (i + 1) as f64))
                .collect();
            let expected = refined(Mesh::from_cage(&cage, |_, rank| moved[rank]));
            let bits = |p: &Vec3| [p.x, p.y, p.z].map(f64::to_bits);
            let result = recipe.apply(&moved);
            assert_eq!(result.len(), expected.len());
            assert!(result.iter().zip(&expected).all(|(a, b)| bits(a) == bits(b)), "{shift}");
        }
    }

    #[test]
    fn terms_added_one_by_one_are_the_same_sum() {
        let (recipe, ()) = Recipe::record(3, |p| {
            let mut sum = Recorded::zero();
            sum.add_scaled(0.1, &p[0]);
            sum.add_scaled(0.7, &p[1]);
            sum.add_scaled(1.0, &Recorded::zero());
            let mut from_a_point = p[2].clone();
            from_a_point.add_scaled(-2.0, &sum);
            (vec![sum, from_a_point, p[0].clone()], ())
        });
        let [a, b, c] = [1.5, -0.3, 11.0];
        let sum = 0.1 * a + 0.7 * b;
        assert_eq!(recipe.apply(&[a, b, c]), [sum, c - 2.0 * sum, a]);
    }

    #[test]
    fn a_sum_without_points_is_the_zero() {
        assert!(Recorded::sum([(2.0, &Recorded::zero())].into_iter()).tape.is_none());
        let (empty, ()) = Recipe::record(0, |_| (Vec::new(), ()));
        assert!(empty.apply::<f64>(&[]).is_empty());
    }
}
