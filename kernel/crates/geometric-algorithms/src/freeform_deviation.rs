//! How far a net lies from the Surface it was made for ([`FreeformDeviation::of`]).
//!
//! The net is a map of the unit square, and a second map leads from the square into the parameter plane of the
//! Surface, to the point the place of the net stands for. The distance of a place is that of the point of the net from
//! the nearest point of the Surface about it, the foot sought from the parameters the place stands for: rows that slide
//! within the Surface do not count.
//!
//! The places lie evenly, [`DEVIATION_PLACES_PER_POINT`] per control point and direction, the sides of the square
//! included. From the farthest of them the largest distance is sought by steps to the four neighbours, halved where none
//! lies farther. A distance found is one the net has; a narrower peak between two places away from the farthest one can
//! be missed.

use std::cmp::Ordering;

use pm_geometry::{NurbsSurface, Surface, SurfaceEval};
use pm_numerics::{Box2, Minimum, Vec2, Vec3, clamp_exact, compare_exact, part_bound};

use crate::PROJECTION_TARGET;

/// The places per control point and direction at which the distance is measured: a piece of a net has at most as many
/// waves as control points, and two places per wave find each of them.
const DEVIATION_PLACES_PER_POINT: usize = 2;

/// How often the step of the search about the farthest place is halved: the last is 1/256 of the distance of two
/// places, over which a distance changes by the square of that, 1/65536 of its peak.
const DEVIATION_HALVINGS: usize = 8;

/// The steps the search takes at most with each width: from a place the peak lies within one width of the places, so
/// that a second step in each direction ends it.
const DEVIATION_STEPS: usize = 4;

/// The largest distance of a net from a Surface.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FreeformDeviation {
    /// The distance, in mm.
    pub distance: f64,
    /// The place of the square.
    pub place: Vec2,
    /// The point of the net there.
    pub point: Vec3,
}

impl FreeformDeviation {
    /// The largest distance found of `net` from `surface` (see the module), `on_surface` the parameters of the Surface
    /// a place (s, t) of the square stands for.
    ///
    /// # Preconditions
    /// `net` is defined over [0, 1]².
    ///
    /// # Cost
    /// A foot on the Surface per place, 4 per control point, and at most 160 more for the search.
    pub fn of(net: &NurbsSurface, surface: &Surface, on_surface: &dyn Fn(f64, f64) -> Vec2) -> FreeformDeviation {
        let counts = [net.u_knots().count(), net.v_knots().count()];
        largest_distance(counts, &|s, t| net.eval(s, t), surface, on_surface)
    }
}

/// The measure of [`FreeformDeviation::of`] for the net `net` of `counts` control points given by its points.
pub(crate) fn largest_distance(
    counts: [usize; 2],
    net: &dyn Fn(f64, f64) -> Vec3,
    surface: &Surface,
    on_surface: &dyn Fn(f64, f64) -> Vec2,
) -> FreeformDeviation {
    let domain = surface.domain(Box2::unbounded()).bounds();
    let at = |place: Vec2| {
        let point = net(place.x, place.y);
        let start = domain.held(on_surface(place.x, place.y));
        let foot = surface
            .foot_within(point, start, domain, PROJECTION_TARGET)
            .map_or(start, Minimum::point);
        FreeformDeviation {
            distance: surface.eval(foot.x, foot.y).dist(point),
            place,
            point,
        }
    };
    let farther = |a: &FreeformDeviation, b: &FreeformDeviation| {
        compare_exact(
            a.distance,
            b.distance,
            "distances of one search, the farthest place taken",
        ) == Ordering::Greater
    };
    let parts = counts.map(|count| DEVIATION_PLACES_PER_POINT * count);
    let mut largest = at(Vec2::ZERO);
    for a in 0..=parts[0] {
        for b in 0..=parts[1] {
            let found = at(Vec2::new(
                part_bound(0.0, 1.0, parts[0], a),
                part_bound(0.0, 1.0, parts[1], b),
            ));
            if farther(&found, &largest) {
                largest = found;
            }
        }
    }
    let held = |x: f64| clamp_exact(x, 0.0, 1.0, "a place kept in the unit square, whose sides are exact");
    let mut step = Vec2::new(1.0 / parts[0] as f64, 1.0 / parts[1] as f64);
    for _ in 0..DEVIATION_HALVINGS {
        step = step * 0.5;
        for _ in 0..DEVIATION_STEPS {
            let mut best = largest;
            for (x, y) in [(step.x, 0.0), (-step.x, 0.0), (0.0, step.y), (0.0, -step.y)] {
                let place = largest.place + Vec2::new(x, y);
                let found = at(Vec2::new(held(place.x), held(place.y)));
                if farther(&found, &best) {
                    best = found;
                }
            }
            if best == largest {
                break;
            }
            largest = best;
        }
    }
    largest
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use pm_geometry::{Frame, Plane};

    use super::*;
    use crate::NetSpace;

    fn bump(height: f64, slide: f64) -> NurbsSurface {
        let space = NetSpace {
            degree: [3, 3],
            spans: [1, 1],
        };
        let [u, v] = space.knots().expect("a space of the kernel");
        let points = (0..16)
            .map(|k| {
                let (i, j) = (k / 4, k % 4);
                let inner = [1, 2].contains(&i) && [1, 2].contains(&j);
                let z = if inner { height } else { 0.0 };
                Vec3::new(i as f64 + if inner { slide } else { 0.0 }, j as f64, z)
            })
            .collect();
        NurbsSurface::new(Arc::clone(&u), Arc::clone(&v), points, Vec::new()).expect("regular")
    }

    #[test]
    fn a_bump_over_a_plane_is_as_far_as_its_middle_and_sliding_does_not_count() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let plane = Surface::Plane(Plane::new(frame));
        let over = |s: f64, t: f64| Vec2::new(3.0 * s, 3.0 * t);
        // The four inner points weigh (3/4)² in the middle.
        let found = FreeformDeviation::of(&bump(1.6, 0.0), &plane, &over);
        assert!((found.distance - 0.9).abs() < 1e-6, "{found:?}");
        assert!((found.place - Vec2::new(0.5, 0.5)).length() < 1e-2, "{found:?}");
        assert!(FreeformDeviation::of(&bump(0.0, 0.2), &plane, &over).distance < 1e-12);
    }
}
