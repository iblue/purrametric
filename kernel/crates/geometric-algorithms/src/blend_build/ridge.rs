//! The self-intersection inside a circular rolling band. The two stations of a ridge Point
//! are simultaneous minima of its squared distance to the spine. Their divided differences
//! remain defined at the two ends of the ridge where the stations coalesce.

use std::{cmp::Ordering, f64::consts::PI, sync::Arc};

use pm_geometry::{BlendSurface, CubicEnds, Curve, CurveEval, Line2, Nurbs, PCurve, PCurveEval, SurfaceEval};
use pm_numerics::{
    ANGULAR_RESOLUTION, CORRECTOR_TARGET, Comparison, FIT_ACCURACY, GN_MAX_SHRINKS, LINEAR_RESOLUTION,
    NEWTON_MAX_STEPS, Newton, Range, Vec2, Vec3, acos, classify, compare_exact, compare_parameters,
    compare_with_tolerance, gauss_legendre, parameter_resolution_at, same_parameter, sin_cos, sqrt,
};

use super::GeometricAlgorithmsBlendSurface;
use crate::{GeometricAlgorithmsPCurve, PreparedPCurve};

/// An open ridge joining two cusps strictly inside a closed band. The first PCurve goes up the low-u
/// side of the hole, the second up the high-u side. Both trace the same Curve from 0 to π.
/// Established by the two-station solve and the checks of the fitted trim.
#[derive(Clone, Debug)]
pub struct BlendRidge {
    /// The common trace, from the lower to the higher v of the two cusps.
    pub curve: Curve,
    /// The two preimages in increasing parameter order along the Curve.
    pub sides: [PCurve; 2],
}

/// A single interval where the radius exceeds the radius of curvature of the spine.
/// The origin is a knot of greatest curvature, the scale is the parameter step by one radius there.
struct Fold<'a> {
    surface: &'a BlendSurface,
    radius: f64,
    origin: f64,
    scale: f64,
    angle: f64,
    knots: Vec<f64>,
    quadrature: (Vec<f64>, Vec<f64>),
}

/// A direction in the plane of station separation and angle around the chord of the centres.
/// The first and last rays have zero station separation.
#[derive(Clone, Copy)]
struct Ray {
    separation: f64,
    turn: f64,
}

/// Both representations of a point on the intersection and the two residuals in length units.
struct Station {
    position: Vec3,
    places: [Vec2; 2],
    residual: [f64; 2],
}

/// Three Gauss nodes integrate a quartic exactly. On a quintic spine span the highest degree
/// occurs in the velocity and the third derivative multiplied by the parabolic weight.
const DIVIDED_RULE: usize = 3;

/// The first half turn sampled at the ends, centre, and three dyadic subdivisions on either side.
const FIRST_INTERVALS: usize = 16;
/// Five more halvings reach 512 intervals. Bounds the cost of a failed fit at a poorly resolved cusp.
const REFINEMENTS: usize = 5;

impl<'a> Fold<'a> {
    /// Locate an interior maximum of curvature isolated from both ends of the guide.
    fn locate(surface: &'a BlendSurface) -> Option<Self> {
        let radius = surface.tube_radius()?;
        let (start, end) = surface.range();
        let knots = surface.knots(start, end);
        let mut peak = None;
        let mut finished = false;
        for &u in &knots {
            let [_, velocity, acceleration, _] = surface.centre_jet(u);
            let tangent = velocity.normalized()?;
            let bend = acceleration - tangent * acceleration.dot(tangent);
            let speed = velocity.length();
            let curvature = bend.length() / (speed * speed);
            match classify(radius * curvature - 1.0, ANGULAR_RESOLUTION) {
                Comparison::Less | Comparison::Within => {
                    finished |= peak.is_some();
                }
                Comparison::Greater => {
                    if finished || same_parameter(u, start) || same_parameter(u, end) {
                        return None;
                    }
                    if peak.is_none_or(|(best, _, _)| {
                        compare_exact(
                            curvature,
                            best,
                            "largest curvature used only to seed the common station solve",
                        ) == Ordering::Greater
                    }) {
                        peak = Some((curvature, u, speed));
                    }
                }
            }
        }
        let (curvature, origin, speed) = peak?;
        Some(Self {
            surface,
            radius,
            origin,
            scale: radius / speed,
            angle: acos(1.0 / (radius * curvature)),
            knots,
            quadrature: gauss_legendre(DIVIDED_RULE),
        })
    }

    /// The secant D, the second difference A of velocities and the excess J of their mean
    /// over D divided by h². Integrating derivatives avoids cancellation as h tends to zero.
    fn differences(&self, m: f64, h: f64) -> [Vec3; 3] {
        let (a, b) = (m - h, m + h);
        if same_parameter(a, b) {
            let [_, velocity, acceleration, jerk] = self.surface.centre_jet(m);
            return [velocity, acceleration, jerk * (1.0 / 3.0)];
        }
        let first = self.knots.partition_point(|&u| {
            compare_exact(u, a, "first span boundary strictly inside an integration interval") != Ordering::Greater
        });
        let mut low = a;
        let [mut d, mut accel, mut excess] = [Vec3::ZERO; 3];
        let (nodes, weights) = &self.quadrature;
        for &bound in &self.knots[first..] {
            let last = compare_exact(bound, b, "last subinterval ends at the prescribed upper limit") != Ordering::Less;
            let high = if last { b } else { bound };
            let half = (high - low) / 2.0;
            let centre = (high + low) / 2.0;
            for (&node, &weight) in nodes.iter().zip(weights) {
                let u = centre + node * half;
                let [_, v, a, j] = self.surface.centre_jet(u);
                let t = (u - m) / h;
                let w = weight * half / (2.0 * h);
                d = d + v * w;
                accel = accel + a * w;
                excess = excess + j * (w * (1.0 - t * t) / 2.0);
            }
            if last {
                break;
            }
            low = high;
        }
        [d, accel, excess]
    }

    /// At stations m ± h the common circle of the two balls is perpendicular to their chord.
    /// On that circle solve the even and odd parts of the two tangency equations.
    fn station(&self, ray: Ray, [offset, length]: [f64; 2]) -> Option<Station> {
        let m = self.origin + offset * self.scale;
        let h = length * ray.separation * self.scale;
        let (a, b) = (m - h, m + h);
        let (lo, hi) = self.surface.range();
        if compare_parameters(a, lo) != Comparison::Greater || compare_parameters(b, hi) != Comparison::Less {
            return None;
        }
        let [d, accel, excess] = self.differences(m, h);
        let tangent = d.normalized()?;
        let normal = (accel - tangent * accel.dot(tangent)).normalized()?;
        let binormal = tangent.cross(normal);
        let half = h * d.length();
        if compare_with_tolerance(half, self.radius, LINEAR_RESOLUTION) != Comparison::Less {
            return None;
        }
        let (sin, cos) = sin_cos(length * ray.turn);
        let q = (normal * cos + binormal * sin) * sqrt((self.radius - half) * (self.radius + half));
        let [ca, va, _, _] = self.surface.centre_jet(a);
        let [cb, vb, _, _] = self.surface.centre_jet(b);
        let position = (ca + cb) * 0.5 + q;
        let places = [a, b].map(|u| Vec2::new(u, self.surface.circle(u).nearest_place(position)));
        let scale = self.scale * self.scale / self.radius;
        let residual = [
            (q.dot(accel) - d.dot((va + vb) * 0.5)) * scale,
            (q.dot(excess) - d.dot(accel)) * scale * self.scale,
        ];
        Some(Station {
            position,
            places,
            residual,
        })
    }

    /// Both unknowns are dimensionless. Estimate the Jacobian over a step whose second-order
    /// displacement at the radius is the corrector target. Unheld iterates shorten the step.
    fn solve(&self, ray: Ray, start: [f64; 2]) -> Option<([f64; 2], Station)> {
        let delta = sqrt(CORRECTOR_TARGET / self.radius);
        let evaluate = |x: [f64; 2]| -> Option<_> {
            let value = self.station(ray, x)?.residual;
            let mut jacobian = [[0.; 2]; 2];
            for i in 0..2 {
                let mut low = x;
                let mut high = x;
                low[i] -= delta;
                high[i] += delta;
                let a = self.station(ray, low)?.residual;
                let b = self.station(ray, high)?.residual;
                for k in 0..2 {
                    jacobian[k][i] = (b[k] - a[k]) / (2.0 * delta);
                }
            }
            Some((value, jacobian, true))
        };
        let (lo, hi) = self.surface.range();
        let bounds = (
            [(lo - self.origin) / self.scale, 0.0],
            [(hi - self.origin) / self.scale, PI],
        );
        let x = Newton::solve_held(
            |&x| evaluate(x).unwrap_or(([0.; 2], [[0.; 2]; 2], false)),
            start,
            bounds,
            CORRECTOR_TARGET,
            (NEWTON_MAX_STEPS, GN_MAX_SHRINKS),
        )
        .ok()?;
        let station = self.station(ray, x)?;
        Some((x, station))
    }

    /// A half turn from coalescence to coalescence. The two sides of the preimage
    /// must remain apart and inside the contact curves throughout the open interval.
    fn stations(&self, n: usize) -> Option<(Vec<f64>, Vec<Station>)> {
        let mut start = [0.0, self.angle];
        let mut knots = Vec::with_capacity(n + 1);
        let mut out = Vec::with_capacity(n + 1);
        let (lo, hi) = self.surface.range();
        let range = Range::new(lo, hi);
        for i in 0..=n {
            let t = PI * (i as f64 / n as f64);
            let (mut separation, turn) = sin_cos(t);
            let cusp = i == 0 || i == n;
            if cusp {
                separation = 0.0;
            }
            let (next, point) = self.solve(Ray { separation, turn }, start)?;
            start = next;
            if !cusp && compare_parameters(point.places[0].x, point.places[1].x) != Comparison::Less {
                return None;
            }
            for place in point.places {
                let position = self.surface.eval(place.x, place.y);
                if !position.coincides(point.position, LINEAR_RESOLUTION / 2.0) {
                    return None;
                }
            }
            if classify(self.surface.tube_distance(point.position, range).0, LINEAR_RESOLUTION) != Comparison::Within {
                return None;
            }
            knots.push(t);
            out.push(point);
        }
        let first = out.first()?.places[0].y;
        let last = out.last()?.places[0].y;
        match compare_parameters(first, last) {
            Comparison::Less => {}
            Comparison::Greater => out.reverse(),
            Comparison::Within => return None,
        }
        Some((knots, out))
    }

    /// Interpolate all three curves at the same parameters. At a cusp the spatial curve
    /// is stationary in the parameter of its two preimages. Give its end tangent one
    /// fitting tolerance of travel over the first interval, along the limiting chord.
    fn interpolate(knots: &[f64], samples: &[Station]) -> Option<BlendRidge> {
        let points: Vec<_> = samples.iter().map(|p| p.position).collect();
        let n = points.len() - 1;
        let step = knots[1] - knots[0];
        let velocity = |a: Vec3, b: Vec3| (b - a).normalized().map(|d| d * (FIT_ACCURACY / step));
        let ends = CubicEnds::Open([
            Some(velocity(points[0], points[1])?),
            Some(velocity(points[n - 1], points[n])?),
        ]);
        let curve = Curve::Nurbs(Arc::new(Nurbs::interpolating(knots, &points, ends).ok()?));
        let side = |k: usize| {
            let places: Vec<_> = samples.iter().map(|p| p.places[k]).collect();
            // The derivative of the quadratic through the three end stations.
            let ends = [
                (places[1] * 4.0 - places[0] * 3.0 - places[2]) * (0.5 / step),
                (places[n] * 3.0 - places[n - 1] * 4.0 + places[n - 2]) * (0.5 / step),
            ];
            Some(PCurve::Nurbs2(Arc::new(
                Nurbs::interpolating(knots, &places, CubicEnds::Open(ends.map(Some))).ok()?,
            )))
        };
        Some(BlendRidge {
            curve,
            sides: [side(0)?, side(1)?],
        })
    }

    /// At every knot with reversal the two sides together must cut out exactly
    /// one interval, leaving both remaining arcs advancing along the spine.
    fn covers_fold(&self, ridge: &BlendRidge) -> Option<()> {
        let prepared = ridge
            .sides
            .each_ref()
            .map(|side| PreparedPCurve::new(side.clone(), 0.0, PI));
        let profile = self.surface.profile();
        let mut folded = false;
        let cusps = [0.0, PI].map(|t| ridge.sides[0].eval(t));
        for (i, &u) in self.knots.iter().enumerate() {
            let section = self.surface.section_at(u).ok()?;
            let motion = self.surface.section_motion(u, section.x, section.y)?;
            let [a, b] = section.contacts.map(|c| c.v);
            let advances =
                |l, h| classify(profile.least_motion(motion, l, h), ANGULAR_RESOLUTION) == Comparison::Greater;
            if advances(a, b) {
                continue;
            }
            folded = true;
            let line = PCurve::Line2(Line2::new(Vec2::new(u, 0.0), Vec2::Y));
            let mut cuts = [0.0; 2];
            let mut count = 0;
            // At a cusp the cut is an endpoint on both PCurves. The two representations
            // can both stop just short of this section line within the fitting error.
            let fitted = self.surface.length_in_world(FIT_ACCURACY);
            let at_cusp = |p: Vec2| self.surface.centre_jet(p.x)[0].coincides(self.surface.centre_jet(u)[0], fitted);
            let angle = LINEAR_RESOLUTION / self.radius;
            for p in cusps.into_iter().filter(|&p| at_cusp(p)) {
                cuts[count] = p.y;
                count += 1;
            }
            for side in &prepared {
                let hits = line.intersect_prepared(side, a, b, parameter_resolution_at(u)).ok()?;
                if !hits.overlaps.is_empty() {
                    return None;
                }
                for hit in hits.points {
                    if cuts[..count]
                        .iter()
                        .any(|&v| compare_with_tolerance(v, hit.t, angle) == Comparison::Within)
                    {
                        continue;
                    }
                    *cuts.get_mut(count)? = hit.t;
                    count += 1;
                }
            }
            if count != 2 {
                return None;
            }
            let hidden = Range::spanning(cuts[0], cuts[1]);
            // The forward speed vanishes at coalescence. At that endpoint compare
            // its backward travel across the adjacent spans with the linear resolution.
            let retained = |start, end, cut| {
                if advances(start, end) {
                    return true;
                }
                if i == 0
                    || i + 1 == self.knots.len()
                    || !cusps
                        .iter()
                        .any(|&p| at_cusp(p) && compare_with_tolerance(p.y, cut, angle) == Comparison::Within)
                {
                    return false;
                }
                let span = self.surface.length_in_world(self.knots[i + 1] - self.knots[i - 1]);
                classify(profile.least_motion(motion, start, end) * span, LINEAR_RESOLUTION) == Comparison::Within
            };
            if compare_parameters(a, hidden.lo()) != Comparison::Less
                || compare_parameters(b, hidden.hi()) != Comparison::Greater
                || !retained(a, hidden.lo(), hidden.lo())
                || !retained(hidden.hi(), b, hidden.hi())
            {
                return None;
            }
        }
        folded.then_some(())
    }

    /// Check the common interpolation at independent interior points. Both preimages
    /// must stay between the contact curves. The common point must stay on the tube.
    fn follows(&self, ridge: &BlendRidge, knots: &[f64]) -> bool {
        let (lo, hi) = self.surface.range();
        let range = Range::new(lo, hi);
        let check = |t: f64| {
            let x = ridge.curve.eval(t);
            let mut ok = true;
            for side in &ridge.sides {
                let p = side.eval(t);
                if compare_parameters(p.x, lo) != Comparison::Greater || compare_parameters(p.x, hi) != Comparison::Less
                {
                    return false;
                }
                let Some(section) = self.surface.section_at(p.x).ok() else {
                    return false;
                };
                let [a, b] = section.contacts.map(|c| c.v);
                let angle = LINEAR_RESOLUTION / self.radius;
                ok &= compare_with_tolerance(p.y, a, angle) == Comparison::Greater
                    && compare_with_tolerance(p.y, b, angle) == Comparison::Less
                    && self.surface.eval(p.x, p.y).coincides(x, LINEAR_RESOLUTION / 2.0);
            }
            ok && classify(self.surface.tube_distance(x, range).0, LINEAR_RESOLUTION / 2.0) == Comparison::Within
        };
        // Quarter stations and midpoint of each cubic span check its displacement
        // on either side of an inflection as well as in the middle.
        knots.windows(2).all(|w| {
            let mid = (w[0] + w[1]) / 2.0;
            check(mid) && check((w[0] + mid) / 2.0) && check((mid + w[1]) / 2.0)
        }) && check(0.0)
            && check(PI)
    }
}

impl BlendRidge {
    /// Solve a single interior fold of a constant circular rolling band.
    pub(super) fn of(surface: &BlendSurface) -> Option<Self> {
        let fold = Fold::locate(surface)?;
        for step in 0..=REFINEMENTS {
            let (knots, points) = fold.stations(FIRST_INTERVALS << step)?;
            let Some(ridge) = Fold::interpolate(&knots, &points) else {
                continue;
            };
            if fold.follows(&ridge, &knots) {
                fold.covers_fold(&ridge)?;
                return Some(ridge);
            }
        }
        None
    }
}
