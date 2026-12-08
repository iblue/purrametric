//! The intersection curve of the two cylinders of the test part, in closed form, and the surface a rigid profile sweeps
//! along it: a reference the Sweep is tested against without going through the kernel's own fit of the curve.
//!
//! The cylinders are x² + z² = 20² (about the y axis, y from 0 to 10) and y² + z² = 10² (about the x axis, x from 0 to
//! 20). The curve between the two Faces is x = √(20² − 10² sin² φ), y = 10 cos φ, z = 10 sin φ for φ from −π/2 to π/2:
//! it starts at (10 √3, 0, −10) running along +y, passes (20, 10, 0) running along +z, and ends at (10 √3, 0, 10).
//!
//! **The swept surface.** A rigid profile carried along a space curve without turning about the tangent (the rotation
//! minimizing frame, which is what the Sweep carries a profile in) keeps its offset u from the point of the path. The
//! frame turns about the binormal with the curvature κ, so the point c + u moves, per unit of arc, by (1 − κ u · N) T
//! plus the part of u along T turned toward N; N is the principal normal and T the tangent. The surface is regular at the
//! point only where 1 − κ u · N does not vanish; it vanishes where the point lies on the plane through the centre of
//! curvature across N, and the surface has a cusp edge there. A point on the far side of that plane runs backwards.

use std::f64::consts::{FRAC_PI_2, PI};

use pm_numerics::{Vec3, cos, sin, sqrt};

/// The radius of the cylinder about the y axis, in mm: the length of the rectangle of the part.
const WIDE_RADIUS: f64 = 20.0;

/// The radius of the cylinder about the x axis, in mm: the width of the rectangle of the part.
const NARROW_RADIUS: f64 = 10.0;

/// The steps the curve is divided into: 20 000 steps of about 1.6 µm, so that the trapezoid sum of the arc length and the
/// turn of the carried frame (both second order in the step) are off by about 10⁻⁷ mm, far below the linear resolution.
const STEPS: usize = 20_000;

/// How far from the start of the path along its principal normal the profile of the fixture begins, in mm: a profile
/// beside the path, not on it.
const NEAR_PROFILE_FROM: f64 = 1.0;

/// How far from the start of the path along its principal normal the profile of the fixture ends, in mm: 4 mm, which is
/// 0.46 of the smallest radius of curvature of the path (5 √3 = 8.66 mm) and so within a half of it.
const NEAR_PROFILE_TO: f64 = 4.0;

/// A place of the path with its frame.
///
/// Invariant: `tangent` and `normal` are unit vectors across each other; `curvature` is above 0 (the curve has no
/// inflection); `arc` is the length of the path before the place, set by [`Path::new`].
#[derive(Clone, Copy, Debug)]
pub(super) struct Station {
    pub(super) arc: f64,
    pub(super) point: Vec3,
    pub(super) tangent: Vec3,
    /// The principal normal: the direction of the centre of curvature.
    pub(super) normal: Vec3,
    pub(super) curvature: f64,
}

impl Station {
    /// The place of the curve at the angle `phi` (−π/2 to π/2), with arc 0.
    pub(super) fn at(phi: f64) -> Station {
        let (s, c) = (sin(phi), cos(phi));
        let (a, b) = (WIDE_RADIUS, NARROW_RADIUS);
        let x = sqrt(a * a - b * b * s * s);
        // The first and second derivative by φ, from x² = a² − b² sin² φ.
        let first = Vec3::new(-b * b * s * c / x, -b * s, b * c);
        let second = Vec3::new(
            -b * b * (c * c - s * s) / x - b * b * b * b * s * s * c * c / (x * x * x),
            -b * c,
            -b * s,
        );
        let speed = first.length();
        let across = second - first * (second.dot(first) / first.dot(first));
        Station {
            arc: 0.0,
            point: Vec3::new(x, b * c, b * s),
            tangent: first * (1.0 / speed),
            normal: across.normalized().expect("the curve is not straight"),
            curvature: first.cross(second).length() / (speed * speed * speed),
        }
    }
}

/// The two ends of the profile of the fixture, a segment along the principal normal at the start of the path in the plane
/// y = 0: the plane across the path there.
pub(super) fn near_profile() -> [Vec3; 2] {
    let start = Station::at(-FRAC_PI_2);
    [
        start.point + start.normal * NEAR_PROFILE_FROM,
        start.point + start.normal * NEAR_PROFILE_TO,
    ]
}

/// The path, in stations from its start to its end.
///
/// Invariant: `stations` has `STEPS + 1` entries with ascending arc, the first at arc 0.
pub(super) struct Path {
    stations: Vec<Station>,
}

impl Path {
    pub(super) fn new() -> Path {
        let mut stations: Vec<Station> = (0..=STEPS)
            .map(|i| Station::at(-FRAC_PI_2 + PI * i as f64 / STEPS as f64))
            .collect();
        for i in 1..stations.len() {
            let step = stations[i].point.dist(stations[i - 1].point);
            stations[i].arc = stations[i - 1].arc + step;
        }
        Path { stations }
    }

    pub(super) fn start(&self) -> Station {
        self.stations[0]
    }

    pub(super) fn length(&self) -> f64 {
        self.stations[STEPS].arc
    }

    /// The smallest radius of curvature of the path.
    pub(super) fn smallest_radius(&self) -> f64 {
        let sharpest = self.stations.iter().map(|s| s.curvature).fold(0.0, f64::max);
        1.0 / sharpest
    }

    /// The points of a profile carried along the path, at every station: the offsets from the start of the path turned by
    /// the smallest rotation that takes the tangent of one station to that of the next.
    ///
    /// The profile lies where it is given at the start. The result has an entry per station, each with an offset per
    /// point.
    pub(super) fn carry(&self, profile: &[Vec3]) -> Vec<Vec<Vec3>> {
        let mut offsets: Vec<Vec3> = profile.iter().map(|&p| p - self.stations[0].point).collect();
        let mut carried = vec![offsets.clone()];
        for pair in self.stations.windows(2) {
            // Rodrigues' formula for the rotation about T0 × T1 by the angle between them: u c + v × u + v (v · u) / (1 + c).
            let axis = pair[0].tangent.cross(pair[1].tangent);
            let cosine = pair[0].tangent.dot(pair[1].tangent);
            for u in &mut offsets {
                *u = *u * cosine + axis.cross(*u) + axis * (axis.dot(*u) / (1.0 + cosine));
            }
            carried.push(offsets.clone());
        }
        carried
    }

    /// The factor 1 − κ u · N of every carried point at every station: the speed of the point along the tangent, per unit
    /// of arc of the path. Where it is 0 the swept surface has a cusp edge; where it is negative the point runs backwards.
    pub(super) fn fold_factors(&self, carried: &[Vec<Vec3>]) -> Vec<Vec<f64>> {
        self.stations
            .iter()
            .zip(carried)
            .map(|(station, offsets)| {
                offsets
                    .iter()
                    .map(|u| 1.0 - station.curvature * u.dot(station.normal))
                    .collect()
            })
            .collect()
    }

    /// The arcs at which the factor of the point `column` changes its sign.
    pub(super) fn cusp_arcs(&self, factors: &[Vec<f64>], column: usize) -> Vec<f64> {
        self.stations
            .windows(2)
            .zip(factors.windows(2))
            .filter(|(_, pair)| (pair[0][column] > 0.0) != (pair[1][column] > 0.0))
            .map(|(stations, _)| stations[1].arc)
            .collect()
    }

    /// The profile carried to `spans + 1` places at equal arc along the path: a row of points per place.
    pub(super) fn rows(&self, profile: &[Vec3], spans: usize) -> Vec<Vec<Vec3>> {
        let carried = self.carry(profile);
        (0..=spans)
            .map(|k| {
                let arc = self.length() * k as f64 / spans as f64;
                let after = self.stations.partition_point(|s| s.arc < arc).clamp(1, STEPS);
                let (before, next) = (&self.stations[after - 1], &self.stations[after]);
                let share = (arc - before.arc) / (next.arc - before.arc);
                let centre = before.point + (next.point - before.point) * share;
                carried[after - 1]
                    .iter()
                    .zip(&carried[after])
                    .map(|(&u0, &u1)| centre + u0 + (u1 - u0) * share)
                    .collect()
            })
            .collect()
    }
}
