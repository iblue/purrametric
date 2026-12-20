//! The handler of a sphere: the step is that of its radius in every direction, and its lattice is rings of latitude.
//! A ring has as many points as its length takes, so the rings differ in their numbers of points, and a triangle
//! between two of them has its third corner anywhere over its base: its triangles range from those with sides of one
//! length to those with a right angle, and the lattice is as fine as the latter need.
//!
//! A side meets the quality if the middle of its chord lies within the chord of the sphere and the normals at its ends
//! within the angle. A triangle whose sides do meets it by the foot of the centre of its facet and, more exactly, by
//! the place where its facet lies farthest from the sphere, the centre of the circle through its corners.

use std::cmp::Ordering;

use pm_geometry::Sphere;
use pm_numerics::{ANGULAR_RESOLUTION, compare_exact, cos, largest_exact, sin, smaller_exact, sqrt};

use super::{Handler, closed_facet_meets, closed_side_error};
use crate::mesh::MeshQuality;
use crate::tessellate::lattice::{ROW_HEIGHT, Rows};
use crate::tessellate::lay::{LATTICE_MARGIN, Lay};
use crate::tessellate::{Corner, Meshed};

/// The radius of the circle through the corners of a triangle whose third corner lies over an end of its base, at the
/// height of a row of a lattice ([`ROW_HEIGHT`]) over it, in lengths of its base: half its longest side,
/// ½·√(1 + ¾). Between two rows with different numbers of points this is the largest circle of a triangle: with the
/// third corner over the middle of the base it is 1 / √3.
const UNEVEN_CIRCLE: f64 = 0.661_437_827_766_147_8;

/// The longest side of the triangle of [`UNEVEN_CIRCLE`], in lengths of its base: √(1 + ¾).
const UNEVEN_SIDE: f64 = 1.322_875_655_532_295_5;

/// The handler of a sphere.
#[derive(Clone)]
pub(crate) struct OnSphere(Sphere);

impl OnSphere {
    /// The handler of `sphere`.
    pub(crate) fn new(sphere: &Sphere) -> OnSphere {
        OnSphere(*sphere)
    }
}

impl Handler for OnSphere {
    fn side_error<M: Meshed>(&self, _on: &M, quality: MeshQuality, a: &Corner, b: &Corner) -> f64 {
        closed_side_error(&self.0, quality, a, b)
    }

    fn triangle_meets<M: Meshed>(&self, on: &M, quality: MeshQuality, corners: &[Corner; 3]) -> bool {
        closed_facet_meets(&self.0, on, quality, corners) && self.circle_meets(quality, corners)
    }

    fn rows(&self, lay: &Lay, quality: MeshQuality) -> Option<Rows> {
        self.rings(lay, quality)
    }
}

impl OnSphere {
    /// True if the facet of a triangle whose sides meet the quality lies within the chord of the sphere where it
    /// lies farthest from it: at the centre of the circle through its corners, by the radius of the sphere less the
    /// distance of that circle from its centre; where that centre lies beyond a side (an obtuse triangle) the middle
    /// of its longest side is its farthest point, which the sides cover.
    fn circle_meets(&self, quality: MeshQuality, corners: &[Corner; 3]) -> bool {
        let squares = [0, 1, 2].map(|i| {
            let side = corners[(i + 1) % 3].point - corners[(i + 2) % 3].point;
            side.dot(side)
        });
        let longest = largest_exact(
            squares.iter().copied(),
            0.0,
            "measures of the sides of one triangle, of which the largest is chosen; a tie keeps the first",
        );
        // Obtuse: the square of the longest side exceeds the sum of the others, and the centre of the circle lies
        // beyond that side. At the bound (a right angle) the centre lies on the side, its middle: either branch gives
        // the same answer.
        let obtuse = compare_exact(
            2.0 * longest,
            squares[0] + squares[1] + squares[2],
            "the square of the longest side against the sum of the others, which tells an obtuse triangle; at a right \
             angle both answers agree",
        ) == Ordering::Greater;
        if obtuse {
            return true;
        }
        let area = pm_numerics::Vec3::area_vector(corners.map(|c| c.point)).length();
        if compare_exact(
            area,
            0.0,
            "the area of a facet, exactly 0 where its points lie on a line",
        ) != Ordering::Greater
        {
            return true;
        }
        // The radius of the circle through the corners: the product of the sides over four times the area.
        let around = sqrt(squares[0] * squares[1] * squares[2]) / (4.0 * area);
        let radius = self.0.radius();
        let below = sqrt(largest_exact(
            [radius * radius - around * around],
            0.0,
            "the square of a distance, not negative but for rounding",
        ));
        !crate::tessellate::beyond_chord(radius - below, quality)
    }

    /// The rows of the lattice of a sphere ([`Handler::rows`]): rings of latitude.
    fn rings(&self, lay: &Lay, quality: MeshQuality) -> Option<Rows> {
        let radius = self.0.radius();
        // The largest circle through the corners of a triangle that lies within the chord of the sphere, and the
        // longest side whose ends' normals differ by the angle: both exact on a sphere.
        let (chord, angle) = (quality.chord(), quality.angle());
        let sunk = smaller_exact(
            chord,
            radius,
            "the chord against the radius, beyond which no triangle lies farther from the sphere; a tie changes \
             nothing",
        );
        let circle = sqrt(2.0 * radius * sunk - sunk * sunk);
        let side = 2.0
            * radius
            * sin(smaller_exact(
                angle,
                std::f64::consts::PI,
                "an angle against half a turn, the most two normals differ by",
            ) * 0.5);
        // The rings have different numbers of points, so the third corner of a triangle between two of them lies
        // anywhere over its base, at worst over an end of it.
        let between = LATTICE_MARGIN
            * smaller_exact(
                circle / UNEVEN_CIRCLE,
                side / UNEVEN_SIDE,
                "distances the quality allows, the smaller of which holds; a tie changes nothing",
            );
        // Rings of latitude, their points that distance apart along them, which is more of u the nearer the ring lies
        // to a pole. On a pole a ring is one point and has none.
        Rows::evenly(0, lay.region(), ROW_HEIGHT * between / radius, move |v| {
            let across = cos(v);
            (compare_exact(
                across,
                ANGULAR_RESOLUTION,
                "the cosine of a latitude against the angular resolution, below which the ring is the pole",
            ) == Ordering::Greater)
                .then(|| between / (radius * across))
        })
    }
}
