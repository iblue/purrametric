//! Paths across a surface: the geodesic, the straightest path from a point in a direction, and the path that turns
//! at a constant rate, the circle of a surface. A length across a surface is measured along a geodesic, e.g. the
//! distance by which the edge of a face moves when the face grows on its surface; a curve on a surface that ends is
//! continued by the path with the curvature of its end.
//!
//! In the parameter plane a path of unit speed has the rate δ with S_u δ_u + S_v δ_v its unit tangent T. The rate
//! turns so that the acceleration of the path is its geodesic curvature k times n × T (n the normal of the surface,
//! so a positive curvature turns left seen against the normal) plus a part normal to the surface: δ′ is the part of
//! −S_ij δ_i δ_j in the tangent plane plus k · n × T, mapped back into the parameter plane
//! ([`SurfaceDerivatives::parameters_of`]). On a plane and on every surface whose first fundamental form is constant
//! (a cylinder) the rate of a geodesic is constant and the path a line in the parameter plane.
//!
//! **The spread** of a path is how far beside it a neighbouring path of the same curvature runs that started beside
//! it: the distance across the path per unit of the distance at the start. It follows J″ = −(K + k²) · J along the
//! path, K the Gaussian curvature of the surface, from J = 1 and the rate its caller gives, by which the neighbours
//! start to turn apart. Where it reaches 0 the neighbours meet: the paths that leave a curve perpendicularly meet at
//! its centres of curvature, where its offset is no curve.
//!
//! **Integration.** The path is integrated by the method of Dormand and Prince: steps of the fifth order with an
//! embedded step of the fourth, whose difference estimates the error of a step. A step is taken where that estimate
//! is within its share of [`CORRECTOR_TARGET`] by its length, and the next step is sized by the estimate. The rate is
//! brought back to unit speed after every step. One step runs a path whose rate is constant.

use std::cmp::Ordering;

use pm_numerics::{Box2, CORRECTOR_TARGET, Vec2, Vec3, compare_exact, larger_exact, pow, smaller_exact};

use crate::derivatives::SurfaceDerivatives;
use crate::domain::{DomainLimit, SurfaceSide};
use crate::eval::SurfaceEval;
use crate::surface::Surface;

/// The slopes of a step of the method of Dormand and Prince.
const STAGES: usize = 7;

/// Where in the step each slope after the first is taken, as a share of its length (the nodes c of the method): the
/// sum of the weights of its row of [`STAGE_WEIGHTS`]. The last is the end of the step.
const STAGE_NODES: [f64; STAGES - 1] = [1.0 / 5.0, 3.0 / 10.0, 4.0 / 5.0, 8.0 / 9.0, 1.0, 1.0];

/// The weights of the earlier slopes for the point at which each further slope is taken, row i for slope i + 1 (the
/// matrix a of the method). The last row gives the end of the step, of the fifth order.
const STAGE_WEIGHTS: [[f64; STAGES - 1]; STAGES - 1] = [
    [1.0 / 5.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    [3.0 / 40.0, 9.0 / 40.0, 0.0, 0.0, 0.0, 0.0],
    [44.0 / 45.0, -56.0 / 15.0, 32.0 / 9.0, 0.0, 0.0, 0.0],
    [
        19372.0 / 6561.0,
        -25360.0 / 2187.0,
        64448.0 / 6561.0,
        -212.0 / 729.0,
        0.0,
        0.0,
    ],
    [
        9017.0 / 3168.0,
        -355.0 / 33.0,
        46732.0 / 5247.0,
        49.0 / 176.0,
        -5103.0 / 18656.0,
        0.0,
    ],
    [
        35.0 / 384.0,
        0.0,
        500.0 / 1113.0,
        125.0 / 192.0,
        -2187.0 / 6784.0,
        11.0 / 84.0,
    ],
];

/// The weights of the slopes for the difference between the end of the fifth order and the embedded one of the
/// fourth: the estimate of the error of a step (the difference of the two rows b of the method).
const ERROR_WEIGHTS: [f64; STAGES] = [
    71.0 / 57600.0,
    0.0,
    -71.0 / 16695.0,
    71.0 / 1920.0,
    -17253.0 / 339200.0,
    22.0 / 525.0,
    -1.0 / 40.0,
];

/// The order of the estimate of the error of a step per unit of its length: the embedded step is of the fourth
/// order, so the estimate falls with the fourth power of the length of the step.
const ERROR_ORDER: f64 = 4.0;

/// The share of the step the estimate allows that the next step takes: below one, so that a step sized by an
/// estimate is not rejected for the error of that estimate. Nine tenths, as usual for the method.
const STEP_SAFETY: f64 = 0.9;

/// The least factor by which a rejected step shrinks: a fifth, so that one bad estimate does not stall the path.
const STEP_SHRINK: f64 = 0.2;

/// The largest factor by which a step grows after one that was taken: five, so that a step after a smooth stretch
/// does not overshoot what follows.
const STEP_GROWTH: f64 = 5.0;

/// The most steps of a path, taken or rejected: 2¹⁶, at which a path that still has not arrived runs through a place
/// where the surface is not regular.
const MAX_STEPS: usize = 1 << 16;

/// Where a path across a surface ends ([`Surface::path`]).
///
/// Invariant: `direction` is a unit vector in the tangent plane at `uv`. Established by [`Surface::path`].
///
/// # Cost
/// 48 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PathEnd {
    /// The parameters of the end, unrolled from those of the start on a periodic surface.
    pub uv: Vec2,
    /// The unit tangent of the path at its end, in space.
    pub direction: Vec3,
    /// How far beside the end a neighbouring path ends, per unit of the distance it started beside this one; negative
    /// where the neighbours have crossed.
    pub spread: f64,
}

/// A point of a path in the parameter plane with its rate there and its spread.
#[derive(Clone, Copy, Debug)]
struct Station {
    uv: Vec2,
    /// The change of the parameters per unit of arc length.
    rate: Vec2,
    /// The spread and its rate along the path.
    spread: Vec2,
}

impl Station {
    /// The station moved by `h` times the sum of `slopes`, each times its weight, where the weights sum to `node`:
    /// by the first slope over that share of the step, and by what the others differ from it, each times its weight.
    /// So a path whose slope does not change is moved exactly, without the rounding of the weights.
    fn moved(self, slopes: &[Station], weights: &[f64], node: f64, h: f64) -> Station {
        let first = slopes[0];
        let mut to = Station {
            uv: self.uv + first.uv * (h * node),
            rate: self.rate + first.rate * (h * node),
            spread: self.spread + first.spread * (h * node),
        };
        for (slope, &weight) in slopes.iter().zip(weights).skip(1) {
            to.uv = to.uv + (slope.uv - first.uv) * (h * weight);
            to.rate = to.rate + (slope.rate - first.rate) * (h * weight);
            to.spread = to.spread + (slope.spread - first.spread) * (h * weight);
        }
        to
    }
}

impl Surface {
    /// The end of the geodesic that leaves the point at `from` in the direction `direction` and runs for `length`:
    /// the parameters of the point reached. On a periodic surface the parameters run on, unrolled, from those of
    /// `from`. The path of [`Surface::path`] without curvature.
    ///
    /// # Parameters
    /// - `from`: the parameters of the start.
    /// - `direction`: the unit tangent the path leaves in, in the tangent plane at `from`.
    /// - `length`: the arc length to run, in mm.
    ///
    /// # Returns
    /// The parameters of the end, a point of the surface within [`CORRECTOR_TARGET`] of the end of the exact path.
    ///
    /// # Preconditions
    /// `from` lies in the domain; `direction` is a unit vector in the tangent plane at `from`; `length` ≥ 0.
    ///
    /// # Errors
    /// As for [`Surface::path`].
    ///
    /// # Cost
    /// As for [`Surface::path`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Cylinder, Frame, Surface, SurfaceEval};
    /// use pm_numerics::Vec3;
    ///
    /// // Around a cylinder of radius 2 a length of 3 turns by 1.5 rad.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let cylinder = Surface::Cylinder(Cylinder::new(frame, 2.0));
    /// let around = cylinder.derivatives(0.0, 1.0, 1).at(1, 0).normalized().expect("regular");
    /// let end = cylinder.geodesic(pm_numerics::Vec2::new(0.0, 1.0), around, 3.0).expect("the cylinder goes on");
    /// assert!(cylinder.eval(end.x, end.y).dist(cylinder.eval(1.5, 1.0)) < 1e-8);
    /// ```
    pub fn geodesic(&self, from: Vec2, direction: Vec3, length: f64) -> Result<Vec2, DomainLimit> {
        self.path(from, direction, 0.0, length, 0.0).map(|end| end.uv)
    }

    /// The end of the path that leaves the point at `from` in the direction `direction`, turns with the constant
    /// geodesic curvature `curvature` and runs for `length`: a geodesic without curvature, otherwise the circle of the
    /// surface with that curvature. With the direction it arrives in and its spread.
    ///
    /// # Parameters
    /// - `from`: the parameters of the start.
    /// - `direction`: the unit tangent the path leaves in, in the tangent plane at `from`.
    /// - `curvature`: the geodesic curvature of the path, in 1/mm: positive turns towards n × T, left seen against the
    ///   normal of the surface.
    /// - `length`: the arc length to run, in mm.
    /// - `fan`: the rate of the spread at the start, in 1/mm: by how much per unit of length the neighbouring paths
    ///   start to turn apart (positive) or together. 0 for neighbours that start in parallel; for the paths that
    ///   leave a curve perpendicularly, towards the side its geodesic curvature turns to, minus that curvature.
    ///
    /// # Returns
    /// The end ([`PathEnd`]), a point of the surface within [`CORRECTOR_TARGET`] of the end of the exact path.
    ///
    /// # Preconditions
    /// `from` lies in the domain; `direction` is a unit vector in the tangent plane at `from`; `length` ≥ 0;
    /// `curvature` and `fan` are finite.
    ///
    /// # Errors
    /// The reason why the surface ends on the way ([`SurfaceEval::domain`]); [`DomainLimit::Pole`] where the path
    /// reaches a point without a normal; [`DomainLimit::Singular`] where a direction has no change of the parameters
    /// (S_u and S_v parallel) or the path has not arrived after [`MAX_STEPS`] steps. A step that would leave the
    /// surface is shortened first; the path ends where a step shorter than [`CORRECTOR_TARGET`] still leaves it.
    ///
    /// # Cost
    /// Seven second derivatives of the surface per step; one step where the rate is constant (a geodesic of a plane
    /// or a cylinder), otherwise as many as the turning of the rate needs, a few tens across a blend.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::FRAC_PI_2;
    ///
    /// use pm_geometry::{Frame, Plane, Surface, SurfaceEval};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// // In a plane the path of the curvature 1/5 is a circle of radius 5: a quarter of it turns left by 90°.
    /// let plane = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")));
    /// let end = plane.path(Vec2::ZERO, Vec3::X, 0.2, 5.0 * FRAC_PI_2, 0.0).expect("everywhere");
    /// assert!(plane.eval(end.uv.x, end.uv.y).dist(Vec3::new(5.0, 5.0, 0.0)) < 1e-8);
    /// assert!(end.direction.dist(Vec3::Y) < 1e-8);
    /// ```
    pub fn path(
        &self,
        from: Vec2,
        direction: Vec3,
        curvature: f64,
        length: f64,
        fan: f64,
    ) -> Result<PathEnd, DomainLimit> {
        assert!(
            compare_exact(
                length,
                0.0,
                "the length of a path as given, checked as the precondition"
            ) != Ordering::Less,
            "a path runs for a length that is not negative, got {length}"
        );
        assert!(
            curvature.is_finite() && fan.is_finite(),
            "a path has a finite curvature and fan, got {curvature} and {fan}"
        );
        self.within_domain(from)?;
        let rate = self
            .derivatives(from.x, from.y, 1)
            .parameters_of(direction)
            .ok_or(DomainLimit::Singular)?;
        let mut at = Station {
            uv: from,
            rate,
            spread: Vec2::new(1.0, fan),
        };
        let mut left = length;
        let mut h = length;
        let mut slope = self.path_slope(at, curvature)?;
        let mut steps = 0;
        // What is left is a length as computed: exactly zero once the last step took all of it.
        while compare_exact(left, 0.0, "what is left of a length, zero once a step took all of it") == Ordering::Greater
        {
            if steps == MAX_STEPS {
                return Err(DomainLimit::Singular);
            }
            steps += 1;
            let last =
                compare_exact(h, left, "a step against what is left of the length, which bounds it") != Ordering::Less;
            if last {
                h = left;
            }
            // A step that leaves the surface is too long as long as a shorter one can be tried: the path ends for the
            // reason of the surface only where a step below the accuracy of its end still leaves it.
            let (end, error) = match self.path_step(at, slope, h, curvature) {
                Ok(step) => step,
                Err(limit) => {
                    let shortest = compare_exact(
                        h,
                        CORRECTOR_TARGET,
                        "a step that left the surface against the accuracy of the end, below which none is tried",
                    ) != Ordering::Greater;
                    if shortest {
                        return Err(limit);
                    }
                    h *= STEP_SHRINK;
                    continue;
                }
            };
            // The error of the step in space: that of its point and that of its direction over the step; the error of
            // the spread counts as that of a point one unit of length beside the path, its rate over the step.
            let d = self.derivatives(at.uv.x, at.uv.y, 1);
            let miss = [
                d.image(error.uv).length(),
                d.image(error.rate).length() * h,
                error.spread.x.abs(),
                error.spread.y.abs() * h,
            ]
            .into_iter()
            .fold(0.0, |worst, one| {
                larger_exact(
                    worst,
                    one,
                    "estimates of the error of one step, the largest of which is judged",
                )
            });
            let allowed = CORRECTOR_TARGET * (h / length);
            let taken = compare_exact(
                miss,
                allowed,
                "the estimate of the error of a step against its share of the target, which is the decision",
            ) != Ordering::Greater;
            if taken {
                // Back to unit speed: the step keeps it only to its own order.
                let speed = self.derivatives(end.uv.x, end.uv.y, 1).image(end.rate).length();
                at = Station {
                    rate: end.rate * (1.0 / speed),
                    ..end
                };
                left = if last { 0.0 } else { left - h };
                slope = self.path_slope(at, curvature)?;
            }
            let exact =
                compare_exact(miss, 0.0, "an estimate of an error, zero where the step is exact") == Ordering::Equal;
            let factor = if exact {
                STEP_GROWTH
            } else {
                STEP_SAFETY * pow(allowed / miss, 1.0 / ERROR_ORDER)
            };
            h *= larger_exact(
                smaller_exact(factor, STEP_GROWTH, "a factor of a step against its upper bound"),
                STEP_SHRINK,
                "a factor of a step against its lower bound",
            );
        }
        let direction = self
            .derivatives(at.uv.x, at.uv.y, 1)
            .image(at.rate)
            .normalized()
            .ok_or(DomainLimit::Singular)?;
        Ok(PathEnd {
            uv: at.uv,
            direction,
            spread: at.spread.x,
        })
    }

    /// The end of a step of the length `h` from `at`, whose slope there is `first`, and the estimate of its error:
    /// the difference between the end and that of the embedded step, as a station.
    fn path_step(
        &self,
        at: Station,
        first: Station,
        h: f64,
        curvature: f64,
    ) -> Result<(Station, Station), DomainLimit> {
        let mut slopes = [first; STAGES];
        let mut end = at;
        for stage in 1..STAGES {
            let node = STAGE_NODES[stage - 1];
            end = at.moved(&slopes[..stage], &STAGE_WEIGHTS[stage - 1][..stage], node, h);
            slopes[stage] = self.path_slope(end, curvature)?;
        }
        // The weights of the error sum to nothing: both steps move by the whole slope.
        let nothing = Station {
            uv: Vec2::ZERO,
            rate: Vec2::ZERO,
            spread: Vec2::ZERO,
        };
        Ok((end, nothing.moved(&slopes, &ERROR_WEIGHTS, 0.0, h)))
    }

    /// The slope of a path of the geodesic curvature `curvature` at a station: the rate of its parameters, the rate of
    /// that rate, which turns the path so that its acceleration is the curvature times n × T and a part normal to the
    /// surface, and the rate of its spread.
    fn path_slope(&self, at: Station, curvature: f64) -> Result<Station, DomainLimit> {
        self.within_domain(at.uv)?;
        let d: SurfaceDerivatives = self.derivatives(at.uv.x, at.uv.y, 2);
        let normal = d.normal().ok_or(DomainLimit::Pole)?;
        let forms = d.fundamental_forms().ok_or(DomainLimit::Pole)?;
        let (du, dv) = (at.rate.x, at.rate.y);
        let bend = d.at(2, 0) * (du * du) + d.at(1, 1) * (2.0 * du * dv) + d.at(0, 2) * (dv * dv);
        let sideways = normal.cross(d.image(at.rate)) * curvature;
        let turn = d
            .parameters_of(sideways - (bend - normal * normal.dot(bend)))
            .ok_or(DomainLimit::Singular)?;
        let stiffness = forms.gaussian_curvature() + curvature * curvature;
        Ok(Station {
            uv: at.rate,
            rate: turn,
            spread: Vec2::new(at.spread.y, -stiffness * at.spread.x),
        })
    }

    /// Whether the surface is defined and regular at `uv`, else why it ends before.
    fn within_domain(&self, uv: Vec2) -> Result<(), DomainLimit> {
        let at = Box2::from_point(uv);
        let domain = self.domain(at);
        if domain.is_whole(at) {
            return Ok(());
        }
        Err(SurfaceSide::ALL
            .into_iter()
            .find_map(|side| domain.limit(side))
            .unwrap_or(DomainLimit::Singular))
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_2;

    use pm_numerics::{Vec3, cos, sin, sqrt};

    use super::*;
    use crate::{Cone, Cylinder, Frame, Plane, Sphere};

    fn frame() -> Frame {
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")
    }

    /// The unit tangent at `uv` whose change of the parameters is `rate`.
    fn tangent(surface: &Surface, uv: Vec2, rate: Vec2) -> Vec3 {
        surface
            .derivatives(uv.x, uv.y, 1)
            .image(rate)
            .normalized()
            .expect("regular")
    }

    #[test]
    fn on_a_plane_a_geodesic_is_the_line_in_its_direction() {
        let plane = Surface::Plane(Plane::new(frame()));
        let direction = Vec3::new(3.0, 4.0, 0.0) * 0.2;
        let end = plane
            .geodesic(Vec2::new(1.0, -2.0), direction, 10.0)
            .expect("everywhere");
        assert!(plane.eval(end.x, end.y).dist(Vec3::new(7.0, 6.0, 0.0)) < 1e-12);
        // No length, no step.
        let same = plane
            .geodesic(Vec2::new(1.0, -2.0), direction, 0.0)
            .expect("everywhere");
        assert_eq!(same, Vec2::new(1.0, -2.0));
    }

    #[test]
    fn on_a_cylinder_a_geodesic_is_a_helix_of_its_length() {
        // Radius 2: a path at 45° to the axis of the length l runs l/√2 around, an angle of l/(2√2), and l/√2 along.
        let cylinder = Surface::Cylinder(Cylinder::new(frame(), 2.0));
        let from = Vec2::new(0.3, 1.0);
        let d = cylinder.derivatives(from.x, from.y, 1);
        let direction = (d.at(1, 0).normalized().expect("regular") + d.at(0, 1).normalized().expect("regular"))
            .normalized()
            .expect("not opposite");
        let l = 5.0;
        let end = cylinder.geodesic(from, direction, l).expect("the cylinder goes on");
        let step = l * std::f64::consts::FRAC_1_SQRT_2;
        let expected = cylinder.eval(from.x + step / 2.0, from.y + step);
        assert!(cylinder.eval(end.x, end.y).dist(expected) < 1e-9);
    }

    #[test]
    fn on_a_sphere_a_geodesic_is_a_great_circle() {
        // From a point of the equator of the unit sphere at 45° to it: the great circle through the start s in the
        // unit direction d is s · cos l + d · sin l after the length l.
        let sphere = Surface::Sphere(Sphere::new(frame(), 1.0));
        let from = Vec2::new(0.0, 0.0);
        let start = sphere.eval(from.x, from.y);
        let east = tangent(&sphere, from, Vec2::new(1.0, 0.0));
        let north = tangent(&sphere, from, Vec2::new(0.0, 1.0));
        let direction = (east + north).normalized().expect("not opposite");
        for length in [0.4, FRAC_PI_2, 2.5] {
            let end = sphere.geodesic(from, direction, length).expect("no pole on the way");
            let expected = start * cos(length) + direction * sin(length);
            assert!(sphere.eval(end.x, end.y).dist(expected) < 1e-8, "after {length}");
        }
    }

    #[test]
    fn on_a_cone_a_geodesic_is_a_line_of_the_unrolled_cone() {
        // Unrolled, a geodesic that leaves a point of a cone across its ruling is the line perpendicular to that
        // ruling: from a point at the distance s from the apex along its ruling, it lies √(s² + l²) from the apex after
        // the length l. The distance from the apex along a ruling is the radius about the axis over the sine of the
        // half angle, which is how much the radius grows per unit along a ruling.
        let cone = Surface::Cone(Cone::new(frame(), 1.0, 0.5));
        let from = Vec2::new(0.2, 3.0);
        let around = tangent(&cone, from, Vec2::new(1.0, 0.0));
        let ruling = tangent(&cone, from, Vec2::new(0.0, 1.0));
        let radius = |x: Vec3| Vec3::new(x.x, x.y, 0.0).length();
        let p = cone.eval(from.x, from.y);
        let sine = radius(p + ruling) - radius(p);
        let s = radius(p) / sine;
        let l = 2.0;
        let end = cone.geodesic(from, around, l).expect("away from the apex");
        let reached = radius(cone.eval(end.x, end.y)) / sine;
        assert!((reached - sqrt(s * s + l * l)).abs() < 1e-8, "{reached} from {s}");
    }

    #[test]
    fn a_path_with_curvature_is_a_circle_of_its_surface() {
        // In a plane: the circle of radius 1/k, to the left for a positive curvature, to the right for a negative one.
        let plane = Surface::Plane(Plane::new(frame()));
        for (k, side) in [(0.25, 1.0), (-0.25, -1.0)] {
            let end = plane
                .path(Vec2::new(1.0, 2.0), Vec3::X, k, 4.0 * FRAC_PI_2, 0.0)
                .expect("everywhere");
            let reached = plane.eval(end.uv.x, end.uv.y);
            assert!(
                reached.dist(Vec3::new(5.0, 2.0 + side * 4.0, 0.0)) < 1e-8,
                "{reached:?}"
            );
            assert!(end.direction.dist(Vec3::Y * side) < 1e-8);
        }
        // On the unit sphere: the circle of latitude at the height sin φ has the geodesic curvature tan φ and the
        // radius cos φ; a path with that curvature along it stays on it.
        let sphere = Surface::Sphere(Sphere::new(frame(), 1.0));
        let latitude = 0.6;
        let from = Vec2::new(0.0, latitude);
        let east = tangent(&sphere, from, Vec2::new(1.0, 0.0));
        let length = 0.9;
        let end = sphere
            .path(from, east, sin(latitude) / cos(latitude), length, 0.0)
            .expect("no pole on the way");
        let expected = sphere.eval(length / cos(latitude), latitude);
        assert!(sphere.eval(end.uv.x, end.uv.y).dist(expected) < 1e-8);
    }

    #[test]
    fn the_spread_tells_how_neighbouring_paths_run() {
        // In a plane neighbours that start in parallel stay as far apart, and those that fan out by 0.1 per unit of
        // length are 1 + 0.1 l apart after l.
        let plane = Surface::Plane(Plane::new(frame()));
        let along = |fan: f64| {
            plane
                .path(Vec2::ZERO, Vec3::X, 0.0, 7.0, fan)
                .expect("everywhere")
                .spread
        };
        assert!((along(0.0) - 1.0).abs() < 1e-12);
        assert!((along(0.1) - 1.7).abs() < 1e-12);
        // Circles of one radius 1/k that start side by side: cos(k l) apart, crossed after a quarter turn.
        let turned = plane
            .path(Vec2::ZERO, Vec3::X, 0.5, 4.0, 0.0)
            .expect("everywhere")
            .spread;
        assert!((turned - cos(2.0)).abs() < 1e-8);
        // On the unit sphere great circles that start in parallel meet after a quarter turn and have crossed beyond
        // it: cos l. At 45° to the equator the path passes no pole.
        let sphere = Surface::Sphere(Sphere::new(frame(), 1.0));
        let from = Vec2::new(0.0, 0.0);
        let east = tangent(&sphere, from, Vec2::new(1.0, 0.0));
        let north = (east + tangent(&sphere, from, Vec2::new(0.0, 1.0)))
            .normalized()
            .expect("not opposite");
        for length in [0.5, 1.2, 2.0] {
            let end = sphere.path(from, north, 0.0, length, 0.0).expect("no pole on the way");
            assert!((end.spread - cos(length)).abs() < 1e-8, "after {length}");
        }
        // The paths that leave a circle of a cylinder along its rulings stay as far apart: no curvature anywhere.
        let cylinder = Surface::Cylinder(Cylinder::new(frame(), 2.0));
        let ruling = tangent(&cylinder, Vec2::new(0.3, 1.0), Vec2::new(0.0, 1.0));
        let up = cylinder
            .path(Vec2::new(0.3, 1.0), ruling, 0.0, 5.0, 0.0)
            .expect("the cylinder goes on");
        assert!((up.spread - 1.0).abs() < 1e-12);
        assert!(up.direction.dist(ruling) < 1e-12);
    }

    #[test]
    fn a_geodesic_ends_where_the_surface_does() {
        // Towards the apex of a cone, further than the apex lies.
        let cone = Surface::Cone(Cone::new(frame(), 1.0, 0.5));
        let from = Vec2::new(0.0, 1.0);
        let towards = -tangent(&cone, from, Vec2::new(0.0, 1.0));
        assert!(cone.geodesic(from, towards, 1e3).is_err());
    }
}
