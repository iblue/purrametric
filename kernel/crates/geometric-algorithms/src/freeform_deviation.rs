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
//!
//! Beside the largest one the distances of an even grid of places are told, as needles from the Surface to the net, so
//! that a reader sees where and to which side the net left it.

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

/// The parts of the square per direction at whose ends the needles stand at most: 24 lay them about 40 pixels apart on a
/// Face that fills the view, near enough to read as a field and far enough to tell one from the next.
const NEEDLE_PARTS: usize = 24;

/// A place of a net and its distance from a Surface.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FreeformDistance {
    /// The distance, in mm.
    pub distance: f64,
    /// The place of the square.
    pub place: Vec2,
    /// The point of the net there.
    pub point: Vec3,
    /// The nearest point of the Surface.
    pub foot: Vec3,
}

/// How far a net lies from a Surface.
#[derive(Clone, Debug, PartialEq)]
pub struct FreeformDeviation {
    /// The place that lies farthest.
    pub largest: FreeformDistance,
    /// The places of an even grid over the square, row by row along the second direction.
    pub needles: Vec<FreeformDistance>,
}

impl FreeformDistance {
    /// The largest distance found of `net` from `surface` alone, as [`FreeformDeviation::of`] tells it with the needles.
    ///
    /// # Preconditions
    /// Those of [`FreeformDeviation::of`].
    ///
    /// # Cost
    /// A foot on the Surface per place, 4 per control point, and at most 160 more for the search.
    pub fn largest_of(
        net: &NurbsSurface,
        surface: &Surface,
        on_surface: &dyn Fn(f64, f64) -> Vec2,
    ) -> FreeformDistance {
        let counts = [net.u_knots().count(), net.v_knots().count()];
        largest_distance(counts, &|s, t| net.eval(s, t), surface, on_surface)
    }
}

impl FreeformDeviation {
    /// The largest distance found of `net` from `surface` (see the module) and those of a grid of places, `on_surface`
    /// the parameters of the Surface a place (s, t) of the square stands for.
    ///
    /// # Preconditions
    /// `net` is defined over [0, 1]².
    ///
    /// # Cost
    /// A foot on the Surface per place, 4 per control point, at most 160 more for the search and at most 625 for the
    /// needles.
    pub fn of(net: &NurbsSurface, surface: &Surface, on_surface: &dyn Fn(f64, f64) -> Vec2) -> FreeformDeviation {
        let counts = [net.u_knots().count(), net.v_knots().count()];
        let point = |s: f64, t: f64| net.eval(s, t);
        let parts = counts.map(|count| (DEVIATION_PLACES_PER_POINT * count).min(NEEDLE_PARTS));
        FreeformDeviation {
            largest: FreeformDistance::largest_of(net, surface, on_surface),
            needles: grid(parts)
                .map(|place| distance_at(place, &point, surface, on_surface))
                .collect(),
        }
    }
}

/// The places of the square at the ends of `parts` even parts per direction, row by row along the second.
fn grid(parts: [usize; 2]) -> impl Iterator<Item = Vec2> {
    (0..=parts[0]).flat_map(move |a| {
        (0..=parts[1]).map(move |b| Vec2::new(part_bound(0.0, 1.0, parts[0], a), part_bound(0.0, 1.0, parts[1], b)))
    })
}

/// The distance of the point of `net` at `place` from `surface`, the foot sought from the parameters `on_surface` gives.
fn distance_at(
    place: Vec2,
    net: &dyn Fn(f64, f64) -> Vec3,
    surface: &Surface,
    on_surface: &dyn Fn(f64, f64) -> Vec2,
) -> FreeformDistance {
    let domain = surface.domain(Box2::unbounded()).bounds();
    let point = net(place.x, place.y);
    let start = domain.held(on_surface(place.x, place.y));
    let at = surface
        .foot_within(point, start, domain, PROJECTION_TARGET)
        .map_or(start, Minimum::point);
    let foot = surface.eval(at.x, at.y);
    FreeformDistance {
        distance: foot.dist(point),
        place,
        point,
        foot,
    }
}

/// The farthest place of [`FreeformDeviation::of`] for the net `net` of `counts` control points given by its points.
pub(crate) fn largest_distance(
    counts: [usize; 2],
    net: &dyn Fn(f64, f64) -> Vec3,
    surface: &Surface,
    on_surface: &dyn Fn(f64, f64) -> Vec2,
) -> FreeformDistance {
    let at = |place: Vec2| distance_at(place, net, surface, on_surface);
    let farther = |a: &FreeformDistance, b: &FreeformDistance| {
        compare_exact(
            a.distance,
            b.distance,
            "distances of one search, the farthest place taken",
        ) == Ordering::Greater
    };
    let parts = counts.map(|count| DEVIATION_PLACES_PER_POINT * count);
    let mut largest = at(Vec2::ZERO);
    for place in grid(parts) {
        let found = at(place);
        if farther(&found, &largest) {
            largest = found;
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
        assert_eq!(
            FreeformDistance::largest_of(&bump(1.6, 0.0), &plane, &over),
            found.largest
        );
        let largest = found.largest;
        assert!((largest.distance - 0.9).abs() < 1e-6, "{largest:?}");
        assert!((largest.place - Vec2::new(0.5, 0.5)).length() < 1e-2, "{largest:?}");
        assert!((largest.point - largest.foot - Vec3::new(0.0, 0.0, 0.9)).length() < 1e-6);
        // Four control points per direction: 8 parts, 9 needles each way; those on the held sides have no length.
        assert_eq!(found.needles.len(), 81);
        for needle in &found.needles {
            assert!(needle.foot.z.abs() < 1e-12 && needle.distance <= largest.distance);
            let on_side = [needle.place.x, needle.place.y].iter().any(|&c| c == 0.0 || c == 1.0);
            assert_eq!(on_side, needle.distance < 1e-12, "{needle:?}");
        }
        assert!(FreeformDeviation::of(&bump(0.0, 0.2), &plane, &over).largest.distance < 1e-12);
    }
}
