//! The tests of the nearest point of the blend surfaces the build makes against the general way: on their data, beyond
//! them into the extension, around a closed edge and towards a fold.

use std::f64::consts::PI;
use std::sync::Arc;

use pm_geometry::test_support::{motion, reflection};
use pm_geometry::*;
use pm_numerics::*;

use super::tests::{closed_rim, folding, growing, rim_round};
use crate::prelude::*;

/// The target of a projection: a thousandth of the linear resolution, as the projections of the geometric
/// algorithms ask.
const ACCURACY: f64 = LINEAR_RESOLUTION / TENTH / TARGET_DIVISOR;

/// How much farther than the general way the nearest point may lie: the accuracy of the foot of either, with
/// room for the flat valley of the distance along a fold.
const MATCH: f64 = 1e-7;

fn b(u0: f64, u1: f64, v0: f64, v1: f64) -> Box2 {
    Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1))
}

/// The general way over one region: the points of the surface on a dense grid over it, without the closed form in v,
/// computed once for every point asked about, and the surface for the Newton of the feet.
struct General<'s> {
    s: &'s BlendSurface,
    surface: Surface,
    region: Box2,
    grid: Vec<(Vec2, Vec3)>,
}

impl<'s> General<'s> {
    /// The grid of 600 by 120 intervals over `region`, row by row in u.
    fn over(s: &'s BlendSurface, region: Box2) -> General<'s> {
        let (nu, nv) = (600, 120);
        let mut grid = Vec::with_capacity((nu + 1) * (nv + 1));
        for i in 0..=nu {
            for j in 0..=nv {
                let at = Vec2::new(
                    region.min.x + (region.max.x - region.min.x) * i as f64 / nu as f64,
                    region.min.y + (region.max.y - region.min.y) * j as f64 / nv as f64,
                );
                grid.push((at, s.eval(at.x, at.y)));
            }
        }
        General {
            s,
            surface: Surface::Blend(Arc::new(s.clone())),
            region,
            grid,
        }
    }

    /// The nearest point of the grid to `p`, the first of equal distance, refined by Newton in (u, v) from there.
    fn nearest(&self, p: Vec3) -> (Vec2, f64) {
        let mut best = (self.region.min, f64::INFINITY);
        for &(at, on) in &self.grid {
            let d = p.dist(on);
            if d < best.1 {
                best = (at, d);
            }
        }
        // The Newton of the feet of every surface, through the surface: a blend surface has no closed form there.
        if let Ok(uv) = self.surface.foot(p, best.0, self.region, ACCURACY) {
            let d = p.dist(self.s.eval(uv.x, uv.y));
            if d < best.1 {
                best = (uv, d);
            }
        }
        best
    }
}

/// Points about the surface at the places `us`: on it, off it along the normal to both sides, at the centre of
/// the circle (near the spine, from which the whole circle lies about equally far) and far away.
fn points_about(s: &BlendSurface, us: &[f64]) -> Vec<Vec3> {
    let mut points = vec![Vec3::new(40.0, -30.0, 25.0)];
    for &u in us {
        points.push(s.circle(u).centre);
        for v in [-2.8, -1.0, 0.0, 0.6, 2.0] {
            let on = s.eval(u, v);
            let n = s.normal(u, v);
            for offset in [0.0, 0.3, -0.4, 2.5, -6.0] {
                points.push(on + n * offset + Vec3::new(0.4, -0.2, 0.1) * offset.abs());
            }
        }
    }
    points
}

/// The nearest point against the general way: in the region, its distance that of the surface there, and never
/// farther than the general way finds.
fn check(s: &BlendSurface, regions: &[Box2], us: &[f64]) {
    for &region in regions {
        let general = General::over(s, region);
        for p in points_about(s, us) {
            let (uv, d) = s.nearest(p, region, ACCURACY);
            assert!(region.contains(uv), "{uv:?} lies outside {region:?}");
            assert_eq!(d, p.dist(s.eval(uv.x, uv.y)), "the distance at the foot");
            let (uvg, dg) = general.nearest(p);
            assert!(
                d <= dg + MATCH,
                "{p:?} over {region:?}: {d} at {uv:?} against {dg} at {uvg:?}"
            );
        }
    }
}

#[test]
fn a_point_lies_within_a_distance_of_a_blend_where_its_nearest_point_does() {
    // The special case against the general one: the decision against distances below, at and beyond that of the
    // nearest point, beyond the accuracy of the foot.
    let cases = [
        (
            growing().extended(-2.0, 12.5),
            vec![b(0.0, 10.0, -PI, PI), b(2.0, 6.0, -0.5, 0.8)],
            vec![-2.0, 3.3, 10.0, 12.5],
        ),
        (
            rim_round().extended(0.0, 2.4),
            vec![b(0.5, 2.0, -PI, PI), b(0.9, 1.4, -1.5, -0.2)],
            vec![0.2, 1.1, 2.4],
        ),
        (closed_rim(), vec![b(-1.0, 7.0, -PI, PI)], vec![0.0, 3.0]),
    ];
    let margin = 1e-6;
    for (s, regions, us) in cases {
        for region in regions {
            for p in points_about(&s, &us) {
                let (_, d) = s.nearest(p, region, ACCURACY);
                assert!(s.within(p, region, d + margin, ACCURACY), "{p:?} in {region:?} at {d}");
                assert!(!s.within(p, region, d - margin, ACCURACY), "{p:?} in {region:?} at {d}");
                assert!(s.within(p, region, d + 10.0, ACCURACY));
                if d > 1.0 {
                    assert!(!s.within(p, region, d / 2.0, ACCURACY));
                }
            }
        }
    }
}

#[test]
fn the_nearest_point_of_a_growing_blend_is_that_of_the_general_way() {
    // The band, beyond the edge into the continuation, a part of the turn (the foot often at its rim) and a
    // little patch.
    check(
        &growing().extended(-3.0, 13.0),
        &[
            b(0.0, 10.0, -PI, PI),
            b(-3.0, 13.0, -PI, PI),
            b(2.0, 6.0, -0.5, 0.8),
            b(4.0, 4.5, 0.0, 0.3),
        ],
        &[-2.0, 0.0, 3.3, 7.9, 10.0, 12.5],
    );
}

#[test]
fn the_nearest_point_of_a_curved_blend_is_that_of_the_general_way() {
    // Along a curved edge of several knots: the band, beyond the end and more than a turn in v, and a patch whose
    // foot lies on its rim.
    check(
        &rim_round().extended(0.0, 2.6),
        &[b(0.5, 2.0, -PI, PI), b(0.0, 2.6, -4.0, 4.0), b(0.9, 1.4, -1.5, -0.2)],
        &[0.2, 0.5, 1.1, 2.0, 2.4],
    );
}

#[test]
fn the_nearest_point_of_a_closed_blend_is_that_of_the_general_way() {
    // Around a closed edge: more than a period in u, across the seam, and a piece of it.
    check(
        &closed_rim(),
        &[b(-1.0, 7.0, -PI, PI), b(5.5, 7.0, -1.0, 2.0), b(1.0, 2.0, -PI, PI)],
        &[0.0, 1.5, 3.0, 6.0],
    );
}

#[test]
fn the_nearest_point_near_a_fold_is_that_of_the_general_way() {
    // The cross sections of `folding` fold at u = ±4, where the fit of a window up to 6 ends: over the edge,
    // towards the fold and up to the end of the fit.
    let s = folding().extended(0.0, 6.0);
    let end = s.data_range().1;
    check(
        &s,
        &[b(0.0, 1.0, -PI, PI), b(2.0, 3.9, -PI, PI), b(3.0, end, -PI, PI)],
        &[0.5, 2.5, 3.5, 3.9],
    );
}

#[test]
fn a_placed_blend_has_the_nearest_point_of_the_general_way() {
    for t in [motion(), reflection()] {
        let placed = growing().transformed(&t);
        let Surface::Blend(s) = &placed else {
            unreachable!("a transformed blend stays a blend")
        };
        check(s, &[b(0.0, 10.0, -PI, PI), b(2.0, 6.0, -0.5, 0.8)], &[0.0, 3.3, 10.0]);
    }
}

#[test]
fn a_range_of_u_without_width_has_the_nearest_point_of_its_arc() {
    let s = rim_round();
    for (u, v0, v1) in [(1.1, -PI, PI), (1.1, -1.5, -0.2), (0.3, 0.5, 4.0)] {
        let region = b(u, u, v0, v1);
        for p in points_about(&s, &[1.1]) {
            let (uv, d) = s.nearest(p, region, ACCURACY);
            assert_eq!(uv.x, u, "on the cross curve");
            let walk = 20000;
            let least = (0..=walk)
                .map(|k| p.dist(s.eval(u, v0 + (v1 - v0) * k as f64 / walk as f64)))
                .fold(f64::INFINITY, f64::min);
            assert!(d <= least + MATCH, "{p:?} on the arc at {u}: {d} against {least}");
        }
    }
}

#[test]
fn the_nearest_point_is_the_same_however_often_and_on_whichever_copy_it_is_sought() {
    // A blend built anew builds its fit and the bounds of its spans anew: the same nearest point as the first, and as
    // a second search on the first: its parameters the same parameters, its distance within the accuracy asked.
    let (first, second) = (rim_round().extended(0.0, 2.6), rim_round().extended(0.0, 2.6));
    let region = b(0.0, 2.6, -4.0, 4.0);
    let same = |(a, d): (Vec2, f64), (c, e): (Vec2, f64)| {
        same_parameter(a.x, c.x) && same_parameter(a.y, c.y) && (d - e).abs() <= ACCURACY
    };
    for p in points_about(&first, &[0.2, 1.1, 2.4]) {
        let once = first.nearest(p, region, ACCURACY);
        let again = first.nearest(p, region, ACCURACY);
        assert!(same(again, once), "again at {p:?}: {again:?} against {once:?}");
        let copy = second.nearest(p, region, ACCURACY);
        assert!(same(copy, once), "on a new copy at {p:?}: {copy:?} against {once:?}");
    }
}
