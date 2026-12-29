//! Exact polynomial integration on a Cartesian cut element.
//!
//! The Jacobian of a Cartesian brick is constant. Each entry of Bᵀ C B
//! has degree at most two per coordinate, so its values on the tensor
//! grid {-1, 0, 1}³ determine it. The integral of each tensor basis
//! function is the sum of its products of three interval integrals.
//! Stress recovery still visits the eight Gauss points of every piece.

use super::{Brick, CORNERS, DOFS, Failure, Law, Point, Quadrature, Stiffness};
use pm_numerics::{Box3, Mat3, Vec3};
use std::sync::Arc;

/// Three distinct abscissae interpolate a quadratic.
const NODES: usize = 3;
/// One abscissa in each of the three coordinate directions.
const PRODUCTS: usize = NODES * NODES * NODES;

/// One constant transformation between the natural coordinates
/// and the material frame. Its determinant must be positive.
#[derive(Clone, Copy, Debug)]
pub(super) struct Map {
    gradient: Mat3,
    volume: f64,
}

impl Map {
    /// Transform the trilinear derivatives to the material axes and
    /// include the Jacobian determinant in the quadrature weight.
    pub(super) fn at(&self, location: Vec3, weight: f64) -> Point {
        Point {
            location,
            gradients: Point::derivatives(location).map(|d| self.gradient * d),
            volume: self.volume * weight,
        }
    }
}

/// The pointwise stiffnesses in x-fastest tensor order, shared during
/// integration by cuts of one translation class of Cartesian elements.
pub(crate) struct Cartesian {
    map: Map,
    values: Vec<Stiffness>,
}

impl Cartesian {
    /// Evaluate the common mapping at the center of the natural cube.
    ///
    /// # Preconditions
    /// The positions are the corners of an affine image of the cube in bit order.
    ///
    /// # Errors
    /// Returns `Failure::Resolution` for an inverted or singular element.
    ///
    /// # Cost
    /// Retains one allocation of 27 stiffness matrices per translation class.
    pub(crate) fn new(positions: [Vec3; CORNERS], law: Law) -> Result<Self, Failure> {
        let (inverse, volume) = Point::jacobian(&positions, Point::derivatives(Vec3::ZERO))?;
        let axes = law.axes;
        let map = Map {
            gradient: Mat3::from_rows(axes.x(), axes.y(), axes.z()) * inverse,
            volume,
        };
        let directions = law.directions();
        let mut values = Vec::with_capacity(PRODUCTS);
        for z in [-1.0, 0.0, 1.0] {
            for y in [-1.0, 0.0, 1.0] {
                for x in [-1.0, 0.0, 1.0] {
                    let mut k = Stiffness([[0.0; DOFS]; DOFS]);
                    k.add_point(&map.at(Vec3::new(x, y, z), 1.0), law, directions);
                    values.push(k);
                }
            }
        }
        Ok(Self { map, values })
    }

    /// The means of t and t² are c and c²+h²/3 on [c−h,c+h].
    /// Integrate (t²−t)/2, 1−t² and (t²+t)/2 on that interval.
    fn basis(lo: f64, hi: f64) -> [f64; NODES] {
        let center = (lo + hi) * 0.5;
        let half = (hi - lo) * 0.5;
        let second = center * center + half * half / 3.0;
        [
            half * (second - center),
            2.0 * half * (1.0 - second),
            half * (second + center),
        ]
    }

    /// Integrate stiffness and volume on a cut of this element.
    ///
    /// # Preconditions
    /// The boxes have disjoint interiors in the natural cube.
    ///
    /// # Errors
    /// Returns `Failure::Material` for zero volume or non-finite stiffness.
    ///
    /// # Cost
    /// One pass over the boxes and 27 stiffness sums per cut. Store one box
    /// per piece and the common map for recovery at the original Gauss points.
    pub(crate) fn integrate(&self, parts: &[Box3]) -> Result<Brick, Failure> {
        let mut factors = [0.0; PRODUCTS];
        let mut volume = 0.0;
        for part in parts {
            let size = part.max - part.min;
            volume += size.x * size.y * size.z;
            let x = Self::basis(part.min.x, part.max.x);
            let y = Self::basis(part.min.y, part.max.y);
            let z = Self::basis(part.min.z, part.max.z);
            let mut index = 0;
            for k in z {
                for j in y {
                    for i in x {
                        factors[index] += i * j * k;
                        index += 1;
                    }
                }
            }
        }
        let mut stiffness = Stiffness([[0.0; DOFS]; DOFS]);
        for (tensor, weight) in self.values.iter().zip(factors) {
            stiffness.add_scaled(tensor, weight);
        }
        let points = Quadrature::Affine {
            map: self.map,
            parts: Arc::from(parts),
        };
        Brick::from_quadrature(points, stiffness, volume * self.map.volume)
    }
}
