//! The pointer of a user in a sketch: a place, and in space the line of sight through it.
//!
//! On a screen a pointer is a line of sight and no place. In a planar sketch the plane makes a place of it. In a sketch
//! in space the application puts it on a plane it chooses, and that choice is all that is known of its depth. So what a
//! drag pulls goes to that place if it can, and where the constraints keep it off there it goes to where the user sees
//! the pointer: as near to the line of sight as they let it, e.g. up a vertical edge under a pointer that is placed on
//! a horizontal plane behind it.
//!
//! The solver weighs each unknown by itself ([`pm_numerics::GaussNewton::solve`]). A point that goes to a line weighs
//! much across the line and as any other point along it, so its three coordinates are replaced by those in a frame with
//! the line as an axis ([`Sights`]): the solutions stay the same, and which of them is the closest changes.

use pm_numerics::{ANGULAR_RESOLUTION, Comparison, DRAG_WEIGHT, Matrix, Vec3, Vector, compare_with_tolerance};

/// The cosine between the line of sight and the normal of a plane up to which the plane is seen edge-on: 0.12, about 7°
/// between the plane and the line of sight. A place on it then runs by more than eight millimetres where the pointer
/// moves by one.
const EDGE_ON: f64 = 0.12;

/// Weight along its line of sight of a point that is pulled to a place on it; across the line it is [`DRAG_WEIGHT`],
/// and 1 for whatever is not pulled. A thousandth of the weight across: a point that the constraints keep off the place
/// is seen beside the pointer by about that share of how far it is off in depth, a twentieth of a millimetre for fifty.
/// And ten times that of what follows, so that the depth is given up neither for that nor for the pointer.
pub(crate) const DEPTH_WEIGHT: f64 = 10.0;

/// Where a pointer is, in the coordinates of a sketch.
///
/// Invariant: the direction of the line of sight has unit length ([`Pointer::seen_along`]). In a planar sketch there is
/// none: the place is where the line of sight meets the plane.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pointer {
    at: Vec3,
    sight: Option<Vec3>,
}

impl From<Vec3> for Pointer {
    /// The pointer at a place, however it is seen.
    fn from(at: Vec3) -> Pointer {
        Pointer { at, sight: None }
    }
}

impl Pointer {
    /// The pointer in a sketch in space, at the place `at` on its line of sight, which runs along `sight`.
    ///
    /// # Returns
    /// None if `sight` has no direction ([`Vec3::normalized`]).
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_sketch::Pointer;
    ///
    /// let pointer = Pointer::seen_along(Vec3::X, Vec3::new(0.0, 0.0, -2.0)).expect("a direction");
    /// assert_eq!((pointer.at(), pointer.sight()), (Vec3::X, Some(-Vec3::Z)));
    /// assert!(Pointer::seen_along(Vec3::X, Vec3::ZERO).is_none());
    /// ```
    pub fn seen_along(at: Vec3, sight: Vec3) -> Option<Pointer> {
        let sight = Some(sight.normalized()?);
        Some(Pointer { at, sight })
    }

    /// The place the application has it at.
    pub fn at(&self) -> Vec3 {
        self.at
    }

    /// The unit direction of the line of sight, or none in a planar sketch.
    pub fn sight(&self) -> Option<Vec3> {
        self.sight
    }

    /// Where the pointer is on the plane through `origin` with the unit normal `normal`: where the line of sight meets
    /// it. Without a line of sight, and where the plane is seen edge-on ([`EDGE_ON`]), the foot of its place.
    ///
    /// # Cost
    /// O(1).
    pub(crate) fn on_plane(&self, origin: Vec3, normal: Vec3) -> Vec3 {
        let height = (self.at - origin).dot(normal);
        let along = match self.sight {
            None => normal,
            Some(sight) => match compare_with_tolerance(sight.dot(normal).abs(), EDGE_ON, ANGULAR_RESOLUTION) {
                Comparison::Greater => sight,
                Comparison::Less | Comparison::Within => normal,
            },
        };
        self.at - along * (height / along.dot(normal))
    }
}

/// The points that a solve pulls to a line, by the column of their first coordinate, each with the axes of the frame
/// its unknowns are given in: two across the line, then the line.
///
/// Invariant: the axes of a point are orthonormal, no column comes twice, and the points have three unknowns.
#[derive(Debug, Default)]
pub(crate) struct Sights {
    points: Vec<(usize, [Vec3; 3])>,
}

impl Sights {
    /// The weights of the three unknowns of a point: across the line and along it.
    pub(crate) const WEIGHTS: [f64; 3] = [DRAG_WEIGHT, DRAG_WEIGHT, DEPTH_WEIGHT];

    /// Adds the point with the first column `column`, pulled to a line along the unit direction `along`.
    ///
    /// # Preconditions
    /// The point has three unknowns and is not among them yet.
    pub(crate) fn add(&mut self, column: usize, along: Vec3) {
        assert!(
            self.points.iter().all(|&(other, _)| other != column),
            "a point is pulled to one line"
        );
        let across = along.any_perpendicular();
        self.points.push((column, [across, along.cross(across), along]));
    }

    /// The unknowns of the solve of the point with the first column `column` at the place `place`: the first two are
    /// those across its line, the third that along it.
    ///
    /// # Preconditions
    /// The point was added ([`Sights::add`]).
    pub(crate) fn of(&self, column: usize, place: Vec3) -> [f64; 3] {
        let point = self.points.iter().find(|&&(c, _)| c == column);
        let &(_, axes) = point.expect("the point is pulled to a line");
        axes.map(|axis| place.dot(axis))
    }

    /// True if no point is pulled to a line: the unknowns of the solve are those of the system.
    pub(crate) fn is_empty(&self) -> bool {
        self.points.is_empty()
    }

    /// The unknowns of the solve at the unknowns `x` of the system.
    pub(crate) fn seen(&self, x: &Vector) -> Vector {
        let mut y = x.clone();
        for &(c, axes) in &self.points {
            let place = Vec3::new(x[c], x[c + 1], x[c + 2]);
            for (k, axis) in axes.into_iter().enumerate() {
                y[c + k] = place.dot(axis);
            }
        }
        y
    }

    /// The unknowns of the system at the unknowns `y` of the solve.
    pub(crate) fn placed(&self, y: &Vector) -> Vector {
        let mut x = y.clone();
        for &(c, [u, v, along]) in &self.points {
            let place = u * y[c] + v * y[c + 1] + along * y[c + 2];
            for k in 0..3 {
                x[c + k] = place[k];
            }
        }
        x
    }

    /// Turns the first `rows` rows of a Jacobian by the unknowns of the system into those by the unknowns of the solve.
    pub(crate) fn by_seen(&self, jacobian: &mut Matrix, rows: usize) {
        for row in 0..rows {
            for &(c, axes) in &self.points {
                let gradient = Vec3::new(jacobian[(row, c)], jacobian[(row, c + 1)], jacobian[(row, c + 2)]);
                for (k, axis) in axes.into_iter().enumerate() {
                    jacobian[(row, c + k)] = gradient.dot(axis);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_pointer_is_where_its_line_of_sight_meets_a_plane_and_at_its_foot_where_the_plane_is_seen_edge_on() {
        let at = Vec3::new(1.0, 2.0, 5.0);
        let seen = |sight| Pointer::seen_along(at, sight).expect("a direction");
        // The plane z = 3 lies 2 below the place.
        let origin = Vec3::new(7.0, 7.0, 3.0);
        let on = |pointer: Pointer| pointer.on_plane(origin, Vec3::Z);
        assert!(on(at.into()).coincides(Vec3::new(1.0, 2.0, 3.0), 1e-12));
        assert!(on(seen(Vec3::new(1.0, 0.0, -1.0))).coincides(Vec3::new(3.0, 2.0, 3.0), 1e-12));
        assert!(on(seen(Vec3::new(-1.0, 0.0, 1.0))).coincides(Vec3::new(3.0, 2.0, 3.0), 1e-12));
        assert!(on(seen(Vec3::new(1.0, 0.0, -0.1))).coincides(Vec3::new(1.0, 2.0, 3.0), 1e-12));
    }

    #[test]
    fn the_unknowns_by_sight_are_the_same_places_and_their_jacobian_is_that_of_the_quotients() {
        let mut sights = Sights::default();
        assert!(sights.is_empty());
        let along = Vec3::new(1.0, 2.0, -2.0) * (1.0 / 3.0);
        sights.add(2, along);
        assert!(!sights.is_empty());
        let (_, [u, v, w]) = sights.points[0];
        assert_eq!(
            sights.of(2, u * 3.0 + v * 4.0 + along * 9.0).map(f64::round),
            [3.0, 4.0, 9.0]
        );
        for (a, b, is) in [(u, u, 1.0), (v, v, 1.0), (u, v, 0.0), (u, w, 0.0), (v, w, 0.0)] {
            assert!((a.dot(b) - is).abs() < 1e-12);
        }
        let x = Vector::from_values(vec![9.0, 8.0, 1.0, -2.0, 4.0, 7.0]);
        let y = sights.seen(&x);
        assert!((y[4] - Vec3::new(1.0, -2.0, 4.0).dot(along)).abs() < 1e-12);
        let back = sights.placed(&y);
        assert!((0..6).all(|k| (back[k] - x[k]).abs() < 1e-12));
        // The gradient of f(x) = 3 x₂ − x₃ + 2 x₄ + 5 x₅ + x₀ by the unknowns of the solve.
        let gradient = [1.0, 0.0, 3.0, -1.0, 2.0, 5.0];
        let f = |x: &Vector| (0..6).map(|k| gradient[k] * x[k]).sum::<f64>();
        let mut jacobian = Matrix::from_rows(1, 6, gradient.to_vec());
        sights.by_seen(&mut jacobian, 1);
        for k in 0..6 {
            let mut moved = y.clone();
            moved[k] += 1.0;
            let quotient = f(&sights.placed(&moved)) - f(&x);
            assert!((jacobian[(0, k)] - quotient).abs() < 1e-12, "column {k}");
        }
    }
}
