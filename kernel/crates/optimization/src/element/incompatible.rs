//! Wilson bricks for the adaptive mesh. Three quadratic displacement bubbles
//! with three components each are eliminated independently on every leaf.

use super::{Brick, CORNERS, Components, DOFS, Failure, Law, Point, Stiffness, Vec3, array};
use pm_numerics::{Comparison, SINGULAR_PIVOT, classify};

/// One displacement vector for each of the three natural coordinates.
const INTERNAL: usize = 3 * 3;
/// Displacement and internal coordinates in the same strain matrix.
const AUGMENTED: usize = DOFS + INTERNAL;

/// A complete leaf. The constructor integrates the elastic and scalar
/// operators with the same Jacobian and statically condenses the bubbles.
#[derive(Clone, Debug)]
pub(crate) struct Element {
    pub(crate) stiffness: Stiffness,
    pub(crate) volume: f64,
    pub(crate) laplace: [[f64; CORNERS]; CORNERS],
    center: Point,
}

impl Element {
    /// Integrate one positive-volume brick in the material axes.
    ///
    /// # Preconditions
    /// Corner numbering follows the three binary coordinates.
    ///
    /// # Errors
    /// A singular Jacobian or internal stiffness invalidates the element.
    ///
    /// # Cost
    /// Eight integration points and elimination of nine internal modes
    /// from a symmetric matrix of order 33.
    pub(crate) fn new(positions: [Vec3; CORNERS], law: Law) -> Result<Self, Failure> {
        let brick = Brick::new(positions, law)?;
        let derivatives = Point::derivatives(Vec3::ZERO);
        let (inverse, jacobian) = Point::jacobian(&positions, derivatives)?;
        let center = Point {
            location: Vec3::ZERO,
            gradients: derivatives.map(|g| law.axes.local_vector(inverse * g)),
            volume: jacobian,
        };
        let mut laplace = [[0.0; CORNERS]; CORNERS];
        let mut k = [[0.0; AUGMENTED]; AUGMENTED];
        for (row, base) in k.iter_mut().zip(&brick.stiffness.0) {
            row[..DOFS].copy_from_slice(base);
        }
        let directions = law.directions();
        brick.points.visit(|point| {
            let g = point.gradients;
            for (row, u) in laplace.iter_mut().zip(g) {
                for (entry, v) in row.iter_mut().zip(g) {
                    *entry += u.dot(v) * point.volume;
                }
            }
            // For a non-affine map the volume-weighted gradient uses
            // the central Jacobian so a constant stress does no bubble work.
            let bubble: [Vec3; 3] = array::from_fn(|a| {
                let gradient = -2.0 * point.location[a] * jacobian / point.volume;
                law.axes.local_vector(inverse.column(a)) * gradient
            });
            let strain: [Components; AUGMENTED] = array::from_fn(|i| {
                let grad = if i < DOFS { g[i / 3] } else { bubble[(i - DOFS) / 3] };
                Components::strain(grad, directions[i % 3])
            });
            for i in DOFS..AUGMENTED {
                let stress = strain[i].stress(law);
                for (j, other) in strain[..=i].iter().enumerate() {
                    k[i][j] += stress.dot(*other) * point.volume;
                }
            }
        });
        // Backward Schur complements on the lower triangle. Every pivot
        // belongs to a squared strain norm before the eliminations.
        let mut stiffness = brick.stiffness;
        for m in (DOFS..AUGMENTED).rev() {
            match classify(k[m][m], SINGULAR_PIVOT * k[0][0].abs()) {
                Comparison::Greater => {}
                Comparison::Less | Comparison::Within => return Err(Failure::Material),
            }
            let pivot = k[m];
            for (i, row) in k[..m].iter_mut().enumerate() {
                let factor = pivot[i] / pivot[m];
                for (entry, &v) in row[..=i].iter_mut().zip(&pivot) {
                    *entry -= factor * v;
                }
            }
        }
        for (i, row) in k.iter().take(DOFS).enumerate() {
            for (j, &entry) in row[..=i].iter().enumerate() {
                stiffness.0[i][j] = entry;
                stiffness.0[j][i] = entry;
            }
        }
        Ok(Self {
            stiffness,
            laplace,
            center,
            volume: brick.volume,
        })
    }

    /// The bubble gradients vanish at the center. The compliance
    /// derivative uses the full condensed strain energy per unit volume.
    ///
    /// # Preconditions
    /// Supply displacements in corner order and the law used for assembly.
    pub(crate) fn response(&self, u: &[f64; DOFS], law: Law) -> (f64, f64) {
        let local = array::from_fn(|i| law.axes.local_vector(Vec3::new(u[3 * i], u[3 * i + 1], u[3 * i + 2])));
        let energy: f64 = self.stiffness.product(u).iter().zip(u).map(|(f, d)| f * d).sum();
        (
            energy / self.volume,
            pm_numerics::sqrt(self.center.stress(&local, law).mises_squared()),
        )
    }
}
