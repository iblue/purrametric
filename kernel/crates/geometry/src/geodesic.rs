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
//! **On an offset O = S + d n** the tangent plane is shared with the base S. Carry the tangent in the basis
//! of S, with coordinates a, and solve O′ δ = S′ a for the rate in the parameter plane. The derivative of the
//! tangent is S′ a′ + S″(a, δ). Its tangential component determines a′ using only second derivatives of S.
//! The Gaussian curvature is that of S divided by the area factor (1 − d κ₁)(1 − d κ₂).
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
//!
//! **The end of the surface.** A step that leaves the surface does not tell that the path does: one of its inner slopes
//! may lie beyond where the path passes the end. So half the step is tried, and then the place it aimed at from there.
//! Where that leaves the surface as well, the end lies most likely before the place: each further step runs half of the
//! way to the place, which halves what lies between whether it stays on the surface (the path is there) or leaves it
//! (the place moves there), until it is below the accuracy of the end of a path. If the step over that still leaves the
//! surface, the path ends there; otherwise it has passed the place and goes on.
//!
//! **Kinks.** Across a line on which the first derivatives of the surface jump (a joint of the base of an offset surface)
//! the path is smooth in space and turns in the parameter plane. No step runs across such a line: one ends at it, all its
//! slopes taken on its side of it, and the next starts beyond it with the rate the same direction has there.

use std::cmp::Ordering;

use pm_numerics::{
    Box2, CORRECTOR_TARGET, Vec2, Vec3, clamp_exact, compare_exact, larger_exact, pow, same_parameter, smaller_exact,
};

use crate::derivatives::SurfaceDerivatives;
use crate::domain::{DomainLimit, SurfaceSide};
use crate::eval::SurfaceEval;
use crate::offset_surface::OffsetSurface;
use crate::singularity::Singularity;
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

/// The share of the way to the place at which a step left the surface that the next step takes: a half, by which both
/// outcomes of that step halve what lies between.
const STEP_TO_AN_END: f64 = 0.5;

/// The place a step aimed at that left the surface ([`Path::integrate`]).
#[derive(Clone, Copy, Debug)]
struct Missed {
    /// What is left of the length of the path there.
    left: f64,
    /// Whether a step from closer by has left the surface as well.
    again: bool,
}

/// The largest factor by which a step grows after one that was taken: five, so that a step after a smooth stretch
/// does not overshoot what follows.
const STEP_GROWTH: f64 = 5.0;

/// The most steps of a path, taken or rejected: 2¹⁶, at which a path that still has not arrived runs through a place
/// where the surface is not regular.
const MAX_STEPS: usize = 1 << 16;

/// The highest order of the derivatives that jump across a line which turns a path in the parameter plane: the first.
const KINK_ORDER: usize = 1;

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

/// The Surface of a path and the basis used to carry its tangent. On a regular offset the base supplies
/// a smooth tangent basis even at a jump of the second derivatives of the offset. Otherwise the Surface
/// supplies its own basis. Established by [`Surface::path`].
struct Path<'a> {
    surface: &'a Surface,
    basis: &'a Surface,
    offset: Option<&'a OffsetSurface>,
}

/// A point of a path with the coordinates of its tangent and its spread.
#[derive(Clone, Copy, Debug)]
struct Station {
    uv: Vec2,
    /// The tangent in the basis of the path, equal to the parameter rate on an unshifted Surface.
    rate: Vec2,
    /// The spread and its rate along the path.
    spread: Vec2,
}

/// The slope of a path at a station ([`Path::path_slope`]), with the derivatives of the surface it was taken from:
/// those up to the second order at the place of the station on the cell of its step. The derivatives serve the step
/// from there and, at the end of a step, bring the station back to unit speed and give it its next slope, without
/// evaluating the surface again at the same place.
#[derive(Clone, Copy, Debug)]
struct Slope {
    /// The rate of change of the station per unit of arc length.
    of: Station,
    /// Derivatives through second order of the Surface carrying the tangent basis.
    basis: SurfaceDerivatives,
    /// The first derivatives of the offset for measuring position errors, if different from the basis.
    shifted: Option<SurfaceDerivatives>,
}

/// A line across which the first derivatives of a surface jump, as a path crosses it.
#[derive(Clone, Copy, Debug)]
struct Kink {
    /// The line.
    line: Singularity,
    /// How far the step that crosses it runs across it, whose sign is the direction.
    ahead: f64,
}

impl Kink {
    /// The share of the way from `from` to `to` up to the line.
    fn share(self, from: Vec2, to: Vec2) -> f64 {
        let (a, b) = (from.component(self.line.across()), to.component(self.line.across()));
        (self.line.at - a) / (b - a)
    }

    /// Whether the path crosses the line towards larger parameters.
    fn runs_up(self) -> bool {
        compare_exact(
            self.ahead,
            0.0,
            "the way across a line, not zero: its sign is the direction",
        ) == Ordering::Greater
    }

    /// The values of the parameter before and behind the line at which the derivatives of either side are taken.
    fn sides(self) -> [f64; 2] {
        let [below, above] = self.line.sides();
        if self.runs_up() { [below, above] } else { [above, below] }
    }

    /// The part of `cell` before the line.
    fn side(self, cell: &Box2) -> Box2 {
        let [before, _] = self.sides();
        if self.runs_up() {
            Box2 {
                max: cell.max.with_component(self.line.across(), before),
                ..*cell
            }
        } else {
            Box2 {
                min: cell.min.with_component(self.line.across(), before),
                ..*cell
            }
        }
    }
}

impl Slope {
    /// The slope of [`Path::path_slope`] at a station from `d`, the derivatives of the surface up to the second order
    /// at its place, which lies in the domain.
    ///
    /// # Errors
    /// As for [`Path::path_step`].
    fn new(
        at: Station,
        curvature: f64,
        d: SurfaceDerivatives,
        offset: Option<&OffsetSurface>,
    ) -> Result<Slope, DomainLimit> {
        if !at.is_finite() {
            return Err(DomainLimit::Singular);
        }
        let normal = d.normal().ok_or(DomainLimit::Pole)?;
        let forms = d.fundamental_forms().ok_or(DomainLimit::Pole)?;
        let (du, dv) = (at.rate.x, at.rate.y);
        let mut gaussian = forms.gaussian_curvature();
        let (shifted, velocity) = if let Some(offset) = offset {
            let distance = offset.distance();
            let principal = forms.principal();
            if !principal.clears(distance) {
                return Err(DomainLimit::Folds);
            }
            let first = offset.first_from(&d).ok_or(DomainLimit::Pole)?;
            let velocity = first.parameters_of(d.image(at.rate)).ok_or(DomainLimit::Singular)?;
            gaussian /= (1.0 - distance * principal.k1) * (1.0 - distance * principal.k2);
            (Some(first), velocity)
        } else {
            (None, at.rate)
        };
        let (u, v) = (velocity.x, velocity.y);
        let bend = d.at(2, 0) * (du * u) + d.at(1, 1) * (du * v + dv * u) + d.at(0, 2) * (dv * v);
        let sideways = normal.cross(d.image(at.rate)) * curvature;
        let turn = d
            .parameters_of(sideways - (bend - normal * normal.dot(bend)))
            .ok_or(DomainLimit::Singular)?;
        let stiffness = gaussian + curvature * curvature;
        Ok(Slope {
            of: Station {
                uv: velocity,
                rate: turn,
                spread: Vec2::new(at.spread.y, -stiffness * at.spread.x),
            },
            basis: d,
            shifted,
        })
    }
}

impl Station {
    /// Whether every number of the station is finite.
    fn is_finite(self) -> bool {
        self.uv.is_finite() && self.rate.is_finite() && self.spread.is_finite()
    }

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
    /// reaches a point without a normal; [`DomainLimit::Folds`] where an offset reaches a centre of curvature;
    /// [`DomainLimit::Singular`] where a direction has no change of the parameters
    /// (S_u and S_v parallel), the step can no longer reduce the remaining length within one smooth cell,
    /// or the path has not arrived after [`MAX_STEPS`] steps. A step that would leave the
    /// surface, or run beyond every number, is shortened first; the path ends where a step shorter than [`CORRECTOR_TARGET`] still leaves it.
    ///
    /// # Cost
    /// Six evaluations through second order per step, on the base in the case of an offset.
    /// One more at the start and after each kink (the last slope of
    /// a step, at its end, is the first of the next); one step where the rate is constant (a geodesic of a plane or a
    /// cylinder), otherwise as many as the turning of the rate needs, a few tens across a blend.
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
        let path = match self {
            Surface::Offset(offset) => Path {
                surface: self,
                basis: offset.base(),
                offset: Some(offset),
            },
            _ => Path {
                surface: self,
                basis: self,
                offset: None,
            },
        };
        path.integrate(from, direction, curvature, length, fan)
    }
}

impl Path<'_> {
    /// Integrate the position, tangent and spread in a common parameter plane.
    fn integrate(
        &self,
        from: Vec2,
        direction: Vec3,
        curvature: f64,
        length: f64,
        fan: f64,
    ) -> Result<PathEnd, DomainLimit> {
        self.surface.within_domain(from)?;
        let (uv, mut rate) = self.surface.set_out(from, direction)?;
        if self.offset.is_some() {
            rate = self
                .basis
                .derivatives(uv.x, uv.y, 1)
                .parameters_of(direction)
                .ok_or(DomainLimit::Singular)?;
        }
        let mut at = Station {
            uv,
            rate,
            spread: Vec2::new(1.0, fan),
        };
        let mut left = length;
        let mut h = length;
        // The length of the step before it was shortened to end at a kink, zero where it was not: that of the first one
        // beyond it.
        let mut full = 0.0;
        let longer = |a: f64, b: f64| larger_exact(a, b, "lengths of a step, of which the longer is tried");
        // The side of the kinks a step knows of, on which it is integrated.
        let mut cell = Box2::unbounded();
        let mut slope = self.path_slope(at, curvature, &cell)?;
        // The place the last step that left the surface aimed at, until the path has passed it.
        let mut missed: Option<Missed> = None;
        let mut steps = 0;
        // What is left is a length as computed: exactly zero once the last step took all of it.
        while compare_exact(left, 0.0, "what is left of a length, zero once a step took all of it") == Ordering::Greater
        {
            if steps == MAX_STEPS {
                return Err(DomainLimit::Singular);
            }
            steps += 1;
            // Not beyond the place at which a step left the surface; to it at once, or by halves where two steps did.
            let mut aims_at_missed = false;
            if let Some(missed) = missed {
                let way = left - missed.left;
                let halved = missed.again
                    && compare_exact(
                        way,
                        CORRECTOR_TARGET,
                        "the way to where a step left the surface against the accuracy of the end, below which it is \
                         taken whole",
                    ) == Ordering::Greater;
                let most = if halved { STEP_TO_AN_END * way } else { way };
                if compare_exact(h, most, "a step against the way it may take, which bounds it") != Ordering::Less {
                    h = most;
                    aims_at_missed = !halved;
                }
            }
            let last =
                compare_exact(h, left, "a step against what is left of the length, which bounds it") != Ordering::Less;
            if last {
                h = left;
            }
            // A step that leaves the surface is too long as long as a shorter one can be tried: the path ends for the
            // reason of the surface only where a step below the accuracy of its end still leaves it.
            let (end, miss, last_slope) = match self.path_step(at, &slope, h, curvature, &cell) {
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
                    missed = Some(Missed {
                        left: left - h,
                        again: missed.is_some(),
                    });
                    h *= STEP_TO_AN_END;
                    continue;
                }
            };
            let allowed = CORRECTOR_TARGET * (h / length);
            let taken = compare_exact(
                miss,
                allowed,
                "the estimate of the error of a step against its share of the target, which is the decision",
            ) != Ordering::Greater;
            // On an offset the parameter velocity itself can jump. A trial crossing such a jump has an
            // error proportional to its length, so shortening it need never meet the proportional target.
            // A rejected trial can bound the cell for a new attempt. Only an accepted one can cross.
            let kink = if taken || self.offset.is_some() {
                self.surface.kink_between(at.uv, end.uv)
            } else {
                None
            };
            if let Some(kink) = kink {
                if taken && self.surface.lies_at(kink, at.uv) {
                    at = self.basis.refracted(at, kink)?;
                    cell = Box2::unbounded();
                    h = longer(full, h);
                    slope = self.path_slope(at, curvature, &cell)?;
                    continue;
                }
                // A kink the cell does not end at yet: the step is taken again on its side.
                if kink.line.is_inside(cell) {
                    cell = kink.side(&cell);
                    continue;
                }
            }
            // An accurate step that runs beyond the line is shortened to end at it.
            if taken
                && let Some(kink) = kink
                && !self.surface.lies_at(kink, end.uv)
            {
                full = longer(full, h);
                h *= kink.share(at.uv, end.uv);
                continue;
            }
            if taken {
                // Back to unit speed: the step keeps it only to its own order. Its last slope was taken at its end, on
                // the same cell.
                let speed = last_slope.basis.image(end.rate).length();
                at = Station {
                    rate: end.rate * (1.0 / speed),
                    ..end
                };
                let remaining = if last { 0.0 } else { left - h };
                // A step to a kink can still enter the next cell. Elsewhere the integrator must
                // account for a positive part of the remaining length at every accepted step.
                if kink.is_none()
                    && compare_exact(
                        remaining,
                        left,
                        "an accepted path step must reduce the stored remainder of the length",
                    ) == Ordering::Equal
                {
                    return Err(DomainLimit::Singular);
                }
                left = remaining;
                if aims_at_missed {
                    missed = None;
                }
                if let Some(kink) = kink {
                    at = self.basis.refracted(at, kink)?;
                    cell = Box2::unbounded();
                    h = longer(full, h);
                    slope = self.path_slope(at, curvature, &cell)?;
                    continue;
                }
                full = 0.0;
                slope = Slope::new(at, curvature, last_slope.basis, self.offset)?;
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
        // The slope is always that of the station reached, with the derivatives of the surface there.
        let direction = slope.basis.image(at.rate).normalized().ok_or(DomainLimit::Singular)?;
        Ok(PathEnd {
            uv: at.uv,
            direction,
            spread: at.spread.x,
        })
    }

    /// The end of a step of the length `h` from `at`, whose slope there is `first`, the estimate of its error in
    /// space, from the difference between the end and that of the embedded step: that of its point and that of its
    /// direction over the step; the error of the spread counts as that of a point one unit of length beside the path,
    /// its rate over the step. With the slope at the end, the last of the step (the method takes it there). Its slopes
    /// are those of the surface on `cell` ([`Path::path_slope`]).
    ///
    /// # Errors
    /// The reason why the surface ends on the way; [`DomainLimit::Singular`] where the step runs beyond every number: a
    /// step much longer than the surface keeps its curvature for.
    fn path_step(
        &self,
        at: Station,
        first: &Slope,
        h: f64,
        curvature: f64,
        cell: &Box2,
    ) -> Result<(Station, f64, Slope), DomainLimit> {
        let mut slopes = [first.of; STAGES];
        let mut end = at;
        let mut last = *first;
        for stage in 1..STAGES {
            let node = STAGE_NODES[stage - 1];
            end = at.moved(&slopes[..stage], &STAGE_WEIGHTS[stage - 1][..stage], node, h);
            last = self.path_slope(end, curvature, cell)?;
            slopes[stage] = last.of;
        }
        // The weights of the error sum to nothing: both steps move by the whole slope.
        let nothing = Station {
            uv: Vec2::ZERO,
            rate: Vec2::ZERO,
            spread: Vec2::ZERO,
        };
        let error = nothing.moved(&slopes, &ERROR_WEIGHTS, 0.0, h);
        let surface = first.shifted.as_ref().unwrap_or(&first.basis);
        let parts = [
            surface.image(error.uv).length(),
            first.basis.image(error.rate).length() * h,
            error.spread.x.abs(),
            error.spread.y.abs() * h,
        ];
        if !end.is_finite() || !parts.iter().all(|part| part.is_finite()) {
            return Err(DomainLimit::Singular);
        }
        let miss = parts.into_iter().fold(0.0, |worst, one| {
            larger_exact(
                worst,
                one,
                "estimates of the error of one step, the largest of which is judged",
            )
        });
        Ok((end, miss, last))
    }

    /// The slope of a path of curvature `curvature` at a station: the parameter rate, the change in the tangent
    /// coordinates that gives an acceleration of the curvature times n × T and a part normal to the
    /// surface, and the rate of its spread; with the derivatives of the surface at the place of `cell` nearest to it.
    ///
    /// # Errors
    /// As for [`Path::path_step`].
    fn path_slope(&self, at: Station, curvature: f64, cell: &Box2) -> Result<Slope, DomainLimit> {
        if !at.is_finite() {
            return Err(DomainLimit::Singular);
        }
        let place = cell.held(at.uv);
        self.surface.within_domain(place)?;
        Slope::new(at, curvature, self.basis.derivatives(place.x, place.y, 2), self.offset)
    }
}

impl Surface {
    /// Where a path from `from` along `direction` sets out, and its rate there: from a place on a kink, beside it on the
    /// side the path runs to.
    ///
    /// # Errors
    /// [`DomainLimit::Singular`] where the surface has no rate for the direction.
    fn set_out(&self, from: Vec2, direction: Vec3) -> Result<(Vec2, Vec2), DomainLimit> {
        let rate_at = |uv: Vec2| {
            self.derivatives(uv.x, uv.y, 1)
                .parameters_of(direction)
                .ok_or(DomainLimit::Singular)
        };
        let (mut uv, mut rate) = (from, rate_at(from)?);
        for line in self.joints_in(Box2::from_point(from), KINK_ORDER) {
            if !same_parameter(line.at, from.component(line.across())) {
                continue;
            }
            let kink = Kink {
                line,
                ahead: rate.component(line.across()),
            };
            if compare_exact(
                kink.ahead,
                0.0,
                "a rate across a line: none where the path runs along it",
            ) != Ordering::Equal
            {
                let [_, behind] = kink.sides();
                uv = uv.with_component(line.across(), behind);
                rate = rate_at(uv)?;
            }
        }
        Ok((uv, rate))
    }

    /// The line nearest to `from` of the kinks from `from` on and before `to`.
    ///
    /// # Cost
    /// The joints over at most one period of each direction, however far `to` lies.
    fn kink_between(&self, from: Vec2, to: Vec2) -> Option<Kink> {
        nearest_crossed(self.joints_in(self.within_a_period(from, to), KINK_ORDER), from, to)
    }

    /// The box of the way from `from` to `to`, held to one period from `from` in each periodic direction. The joints of
    /// the surface repeat with the period, so the nearest to `from` on the way lies in it. A step around a small cylinder
    /// can run over millions of periods, and a surface lists the lines of every one it is asked for.
    fn within_a_period(&self, from: Vec2, to: Vec2) -> Box2 {
        let (pu, pv) = self.periods();
        let near = |k: usize, period: Option<f64>| {
            let (a, b) = (from.component(k), to.component(k));
            period.map_or(b, |p| {
                clamp_exact(b, a - p, a + p, "the end of a step, held to a period from its start")
            })
        };
        Box2::from_point(from).union(&Box2::from_point(Vec2::new(near(0, pu), near(1, pv))))
    }

    /// Whether `uv` lies at the line `kink` within the accuracy of the end of a path.
    fn lies_at(&self, kink: Kink, uv: Vec2) -> bool {
        let across = kink.line.across();
        let speed = self.derivatives(uv.x, uv.y, 1).at(1 - across, across).length();
        compare_exact(
            (uv.component(across) - kink.line.at).abs() * speed,
            CORRECTOR_TARGET,
            "the distance from a line against the accuracy of the end of a path",
        ) != Ordering::Greater
    }

    /// The station `at` at the line `kink`, carried beyond it: with the same direction in space, whose rate of the
    /// parameters is that of the surface beyond the line.
    ///
    /// # Errors
    /// [`DomainLimit::Singular`] where the surface has no rate for the direction.
    fn refracted(&self, at: Station, kink: Kink) -> Result<Station, DomainLimit> {
        let [before, behind] = kink
            .sides()
            .map(|value| at.uv.with_component(kink.line.across(), value));
        let direction = self.derivatives(before.x, before.y, 1).image(at.rate);
        let rate = self
            .derivatives(behind.x, behind.y, 1)
            .parameters_of(direction)
            .ok_or(DomainLimit::Singular)?;
        Ok(Station { uv: behind, rate, ..at })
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

/// The line of `lines` nearest to `from` that the way from `from` to `to` crosses, from `from` on and before `to`.
fn nearest_crossed(lines: Vec<Singularity>, from: Vec2, to: Vec2) -> Option<Kink> {
    let mut nearest: Option<Kink> = None;
    for line in lines {
        let kink = Kink {
            line,
            ahead: to.component(line.across()) - from.component(line.across()),
        };
        let order = |p: Vec2| {
            compare_exact(
                (p.component(line.across()) - line.at) * kink.ahead,
                0.0,
                "a place against a line, whose sign along the way tells whether the way crosses it",
            )
        };
        let crosses = order(from) != Ordering::Greater && order(to) == Ordering::Greater;
        let nearer = nearest.is_none_or(|other| {
            compare_exact(
                kink.share(from, to),
                other.share(from, to),
                "shares of a way up to lines, the nearest of which is taken; a tie keeps the first",
            ) == Ordering::Less
        });
        if crosses && nearer {
            nearest = Some(kink);
        }
    }
    nearest
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, PI};
    use std::sync::Arc;

    use pm_numerics::{Range, Vec3, cos, sin, sqrt};

    use super::*;
    use crate::{
        Circle, Cone, Curve, Cylinder, ExtrusionSurface, Frame, KnotVector, LoftBlend, LoftSection, LoftSurface,
        NurbsCurve, OffsetSurface, Plane, SectionMap, Sphere,
    };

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

    /// The offset by 0.3 of a wall of height 1 along z over a quarter of a circle of radius 2, run on straight beyond
    /// both ends of the quarter: across the lines u = 0 and u = 1 the curvature of the wall jumps, and with it the
    /// first derivatives of the offset. A cylinder over a planar curve, which unrolls into a plane.
    fn kinked_wall() -> Surface {
        let quarter = |z: f64| {
            let frame = Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel");
            let map = SectionMap::Affine {
                t_start: 0.0,
                t_end: FRAC_PI_2,
            };
            LoftSection::new(Curve::Circle(Circle::new(frame, 2.0)), map)
        };
        let loft = LoftSurface::new(vec![quarter(0.0), quarter(1.0)], LoftBlend::new(&[0.0, 1.0]));
        let wall = Surface::Loft(Arc::new(loft.straight_beyond(Range::new(0.0, 1.0))));
        Surface::Offset(Arc::new(OffsetSurface::on(wall, 0.3).expect("an offset of a loft")))
    }

    #[test]
    fn the_nearest_joint_is_found_within_a_period_however_long_the_step() {
        // The offset of a closed cubic spline extruded along z: a joint at each of its five knots, once per period.
        const PERIOD: f64 = 5.0;
        const EVERY_ORDER: usize = usize::MAX;
        let knots = KnotVector::new(3, vec![0.0, 1.0, 2.5, 3.0, 4.0, PERIOD], true).expect("periodic knots");
        let corners = [(4.0, 0.0), (3.0, 4.0), (-3.0, 4.0), (-5.0, 0.0), (0.0, -5.0)];
        let points = corners.map(|(x, y)| Vec3::new(x, y, 0.0)).to_vec();
        let spline = NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("a closed spline");
        let base = ExtrusionSurface::new(Curve::Nurbs(Arc::new(spline)), Vec3::Z);
        let base = Surface::Extrusion(Arc::new(base));
        let ring = Surface::Offset(Arc::new(OffsetSurface::on(base, 0.1).expect("an offset")));
        let nearest = |region: Box2, from: Vec2, to: Vec2| {
            let found = nearest_crossed(ring.joints_in(region, EVERY_ORDER), from, to);
            found.map(|kink| (kink.line.at, kink.runs_up()))
        };
        let mut found = 0;
        for start in [-7.2, -5.0, 0.0, 0.4, 1.0, 2.7, 4.999, 11.0] {
            for way in [0.1, 0.7, 2.0, PERIOD, 7.3, 3.0 * PERIOD] {
                for way in [way, -way] {
                    // Against the general case, the search over the whole way.
                    let (from, to) = (Vec2::new(start, 0.2), Vec2::new(start + way, 0.9));
                    let whole = Box2::from_point(from).union(&Box2::from_point(to));
                    let near = nearest(ring.within_a_period(from, to), from, to);
                    assert_eq!(near, nearest(whole, from, to), "{from:?} to {to:?}");
                    found += usize::from(near.is_some());
                }
            }
        }
        assert!(found >= 60, "{found} ways cross a joint");
        // A way over 10¹² periods, whose lines no memory holds, on this surface and on one with seams alone.
        let (from, far) = (Vec2::new(0.4, 0.0), Vec2::new(1e12 * PERIOD, 0.0));
        assert_eq!(nearest(ring.within_a_period(from, far), from, far), Some((1.0, true)));
        let cylinder = Surface::Cylinder(Cylinder::new(frame(), 1e-3));
        assert!(cylinder.kink_between(from, far).is_none());
    }

    /// The length of the line v = const of `surface` from u0 to u1, by Gauss over many pieces on each side of the
    /// kinks at u = 0 and u = 1.
    fn length_along_u(surface: &Surface, u0: f64, u1: f64, v: f64) -> f64 {
        const PIECES: usize = 200;
        const NODES: [f64; 2] = [-0.577_350_269_189_625_8, 0.577_350_269_189_625_8];
        let (lo, hi) = (u0.min(u1), u0.max(u1));
        let mut bounds = vec![lo];
        bounds.extend([0.0, 1.0].into_iter().filter(|&k| lo < k && k < hi));
        bounds.push(hi);
        let mut length = 0.0;
        for part in bounds.windows(2) {
            for k in 0..PIECES {
                let step = (part[1] - part[0]) / PIECES as f64;
                let (a, b) = (part[0] + step * k as f64, part[0] + step * (k + 1) as f64);
                for x in NODES {
                    let u = (a + b) / 2.0 + (b - a) / 2.0 * x;
                    length += surface.derivatives(u, v, 1).at(1, 0).length() * (b - a) / 2.0;
                }
            }
        }
        length
    }

    #[test]
    fn the_offset_frame_matches_direct_derivatives_and_stops_before_a_focal_point() {
        let cylinder = Surface::Extrusion(Arc::new(crate::ExtrusionSurface::new(
            Curve::Circle(Circle::new(frame(), 2.0)),
            Vec3::Z,
        )));
        let uv = Vec2::new(0.3, 1.0);
        let d = cylinder.derivatives(uv.x, uv.y, 2);
        for distance in [-1.0, 1.0] {
            let offset = OffsetSurface::on(cylinder.clone(), distance).unwrap();
            let first = offset.first_from(&d).unwrap();
            let direct = offset.derivatives(uv.x, uv.y, 2);
            for (i, j) in [(0, 0), (0, 1), (1, 0)] {
                assert!(first.at(i, j).coincides(direct.at(i, j), CORRECTOR_TARGET));
            }
        }
        let offset = OffsetSurface::on(cylinder, -2.0).unwrap();
        let start = Station {
            uv,
            rate: Vec2::new(0.0, 1.0),
            spread: Vec2::new(1.0, 0.0),
        };
        assert!(matches!(
            Slope::new(start, 0.0, d, Some(&offset)),
            Err(DomainLimit::Folds)
        ));
    }

    #[test]
    fn transporting_the_tangent_in_the_base_agrees_with_the_full_offset_equations() {
        let axis = vec![-2., 0., 2.];
        let (fit, _) = crate::NurbsSurface::fit(axis.clone(), axis, [false; 2], |u, v| {
            Ok(Vec3::new(u, v, 0.2 * u * v + 0.1 * v * v))
        })
        .unwrap();
        let base = Surface::Nurbs(Arc::new(fit));
        let from = Vec2::new(-0.6, 0.3);
        for distance in [-0.5, 0.5] {
            let surface = Surface::Offset(Arc::new(OffsetSurface::on(base.clone(), distance).unwrap()));
            let reference = Path {
                surface: &surface,
                basis: &surface,
                offset: None,
            };
            let direction = tangent(&surface, from, Vec2::new(1., 0.4));
            for curvature in [-0.2, 0., 0.3] {
                let actual = surface.path(from, direction, curvature, 1.5, 0.1).unwrap();
                let full = reference.integrate(from, direction, curvature, 1.5, 0.1).unwrap();
                assert!(actual.uv.coincides(full.uv, CORRECTOR_TARGET));
                assert!(actual.direction.coincides(full.direction, CORRECTOR_TARGET));
                assert!((actual.spread - full.spread).abs() < CORRECTOR_TARGET);
            }
        }
    }

    #[test]
    fn across_a_kink_a_geodesic_runs_on_in_the_same_direction_in_space() {
        // The wall unrolls into a plane, on which a geodesic is a line. Leaving at 30° to the curve it rises by
        // l · sin 30° and runs l · cos 30° along the curve, on both sides of the kink at u = 1.
        let wall = kinked_wall();
        let from = Vec2::new(0.6, 0.0);
        let along = wall
            .derivatives(from.x, from.y, 1)
            .at(1, 0)
            .normalized()
            .expect("regular");
        let direction = along * cos(PI / 6.0) + Vec3::Z * sin(PI / 6.0);
        let height = |uv: Vec2| wall.eval(uv.x, uv.y).z;
        for length in [0.5, 1.5, 3.0] {
            let end = wall.geodesic(from, direction, length).expect("the wall goes on");
            let rise = height(end) - height(from);
            assert!((rise - length * sin(PI / 6.0)).abs() < 1e-9, "after {length}: {end:?}");
            let run = length_along_u(&wall, from.x, end.x, end.y);
            assert!((run - length * cos(PI / 6.0)).abs() < 1e-8, "after {length}: {run}");
        }
        // A path that ends beyond the kink ends where a path to before it and one on from there end.
        let to = wall.path(from, direction, 0.0, 0.5, 0.0).expect("the wall goes on");
        assert!(to.uv.x < 1.0, "{to:?}");
        let on = wall.path(to.uv, to.direction, 0.0, 2.5, 0.0).expect("the wall goes on");
        let whole = wall.geodesic(from, direction, 3.0).expect("the wall goes on");
        assert!(on.uv.x > 1.0, "{on:?}");
        assert!(wall.eval(on.uv.x, on.uv.y).dist(wall.eval(whole.x, whole.y)) < 1e-8);
    }

    #[test]
    fn a_path_from_a_kink_sets_out_on_the_side_it_runs_to() {
        // From a place on the line u = 1 at 45° to it, into the quarter and into the straight part: each runs the
        // length over √2 along the curve and as much up.
        let wall = kinked_wall();
        let at = Vec2::new(1.0, 0.0);
        let along = wall.derivatives(at.x, at.y, 1).at(1, 0).normalized().expect("regular");
        for (sign, side) in [(1.0, Ordering::Greater), (-1.0, Ordering::Less)] {
            let direction = (along * sign + Vec3::Z).normalized().expect("not parallel");
            let end = wall.geodesic(at, direction, 2.0).expect("the wall goes on");
            let run = length_along_u(&wall, at.x, end.x, end.y).abs();
            assert!((wall.eval(end.x, end.y).z - sqrt(2.0)).abs() < 1e-9, "{end:?}");
            assert!((run - sqrt(2.0)).abs() < 1e-8, "{run}");
            assert_eq!(compare_exact(end.x, 1.0, "the side the path ran to"), side);
        }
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
    fn a_geodesic_stops_when_a_fold_leaves_no_representable_step() {
        use pm_trace::{Counter, Trace, TraceLevel, monotonic_clock};

        // x = (u + a)² on the Loft of two parallel parabolically parametrized lines.
        // Its continuation has S_u = 0 at u = −a, a distance a² from the end u = 0.
        const A: f64 = 1.0 / 32.0;
        let section = |y: f64| {
            let positions = [A * A, A * (A + 1.0), (A + 1.0) * (A + 1.0)];
            let curve = crate::NurbsCurve::bezier(positions.map(|x| Vec3::new(x, y, 0.0)).to_vec()).unwrap();
            LoftSection::new(
                Curve::Nurbs(Arc::new(curve)),
                SectionMap::Affine {
                    t_start: 0.0,
                    t_end: 1.0,
                },
            )
        };
        let loft = LoftSurface::new(vec![section(0.0), section(1.0)], LoftBlend::new(&[0.0, 1.0]));
        let wall = Surface::Loft(Arc::new(loft));
        let path = |length| wall.geodesic(Vec2::new(0.0, 0.5), -Vec3::X, length);
        let before = path(A * A / 2.0).expect("a path stopping before the fold is regular");
        assert!((wall.eval(before.x, before.y).x - A * A / 2.0).abs() < CORRECTOR_TARGET);
        let (end, record) = Trace::record(TraceLevel::Spans, "Fold".to_string(), monotonic_clock, || {
            path(2.0 * A * A)
        });
        let evaluations = record
            .expect("a path recorded its cost")
            .counters
            .get(Counter::SurfaceEvaluations);

        assert!(matches!(end, Err(DomainLimit::Folds)), "{end:?}");
        // Each attempted step evaluates the Surface. Stopping at the numerical limit avoids
        // exhausting the step budget even when the path cannot continue.
        assert!(
            evaluations < MAX_STEPS as u64,
            "{evaluations} Surface evaluations at a fold"
        );
    }

    /// The evaluations of surfaces `work` takes, with what it gives.
    fn evaluations_of<R>(work: impl FnOnce() -> R) -> (R, u64) {
        use pm_trace::{Counter, Trace, TraceLevel, monotonic_clock};

        let (given, record) = Trace::record(TraceLevel::Spans, "Path".to_string(), monotonic_clock, work);
        let counters = record.expect("the work is recorded").counters;
        (given, counters.get(Counter::SurfaceEvaluations))
    }

    #[test]
    fn a_geodesic_ends_where_the_surface_does() {
        // Towards the apex of a cone along a generator: the apex lies r / sin α from the place.
        const HALF_ANGLE: f64 = 0.5;
        let cone = Surface::Cone(Cone::new(frame(), 1.0, HALF_ANGLE));
        let from = Vec2::new(0.0, 1.0);
        let towards = -tangent(&cone, from, Vec2::new(0.0, 1.0));
        let apex = from.y + 1.0 / sin(HALF_ANGLE);
        // Every length up to the apex arrives, also one that ends the accuracy of a path before it.
        for short in [1.0, 1e-3, 1e-6, 10.0 * CORRECTOR_TARGET] {
            let end = cone
                .geodesic(from, towards, apex - short)
                .expect("the path ends before the apex");
            assert!(
                (end.y - (from.y - (apex - short))).abs() <= CORRECTOR_TARGET,
                "{short}: {end:?}"
            );
        }
        // Every length beyond it does not, whether by a little or by far.
        for length in [apex + 1e-3, apex + 1.0, 1e3, 1e6] {
            assert_eq!(cone.geodesic(from, towards, length), Err(DomainLimit::Pole), "{length}");
        }
    }

    #[test]
    fn a_geodesic_that_leaves_the_surface_closes_in_on_the_end_by_halves() {
        // Along a generator beyond the apex of a cone. One step runs any part of the generator, so that the steps are
        // those that look for the end alone.
        let cone = Surface::Cone(Cone::new(frame(), 1.0, 0.5));
        let from = Vec2::new(0.0, 1.0);
        let towards = -tangent(&cone, from, Vec2::new(0.0, 1.0));
        for length in [10.0, 1e3, 1e6] {
            let (end, evaluations) = evaluations_of(|| cone.geodesic(from, towards, length));
            assert!(end.is_err());
            // What lies between the start and the place aimed at halves per step, each of at most a slope per stage
            // after the first; three steps more for the place aimed at again, and the start.
            let halvings = pm_numerics::ln(length / CORRECTOR_TARGET) / std::f64::consts::LN_2;
            let most = (halvings.ceil() as u64 + 3) * (STAGES as u64 - 1) + 4;
            assert!(
                evaluations <= most,
                "{length}: {evaluations} evaluations against {most}"
            );
        }
    }

    #[test]
    fn a_geodesic_that_passes_an_end_of_the_surface_closely_arrives() {
        // Past the apex of a cone: a line of the unrolled cone that misses the apex by `miss`. Its first steps aim
        // beyond the apex, as the path turns only near it.
        const HALF_ANGLE: f64 = 0.5;
        let cone = Surface::Cone(Cone::new(frame(), 1.0, HALF_ANGLE));
        // From the apex along the generators: the slant length of the place v is v + r / sin α, and the angle u unrolls
        // to u · sin α.
        let (sine, to_apex) = (sin(HALF_ANGLE), 1.0 / sin(HALF_ANGLE));
        let from = Vec2::new(0.0, 5.0);
        let start = from.y + to_apex;
        for miss in [2.0, 0.5, 0.1, 0.01] {
            let (across, back) = (miss / start, sqrt(1.0 - (miss / start) * (miss / start)));
            let around = tangent(&cone, from, Vec2::new(1.0, 0.0));
            let up = tangent(&cone, from, Vec2::new(0.0, 1.0));
            let direction = (around * across - up * back).normalized().expect("a direction");
            let length = 2.0 * start;
            let end = cone
                .geodesic(from, direction, length)
                .expect("the path passes the apex");
            let unrolled = Vec2::new(start - length * back, length * across);
            let (slant, angle) = (unrolled.length(), pm_numerics::atan2(unrolled.y, unrolled.x));
            // The error of the end in the unrolled plane, which a turn about the apex at the distance `miss` magnifies
            // by the ratio of the distances from it.
            let at = end.y + to_apex;
            let apart = Vec2::new(at - slant, (end.x * sine - angle) * slant).length();
            assert!(apart <= CORRECTOR_TARGET * (start / miss) * 10.0, "{miss}: {apart:e}");
        }
    }
}
