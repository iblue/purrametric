//! The tests of the curve of the centres of the blend surfaces the build makes, against their cross sections, and of the
//! foot on it, against fine samples.

use std::f64::consts::PI;

use pm_geometry::test_support::motion;
use pm_geometry::*;
use pm_numerics::*;

use super::tests::{box_round, closed_rim, folding, growing, rim_round};

/// The accuracy of the feet compared: the target of the tube distance, which seeks its foot to it.
const ACCURACY: f64 = pm_numerics::CORRECTOR_TARGET;

/// The distance from the centres by brute force: the least over a fine grid of u, refined by golden sections in
/// the cell of the least sample.
fn sampled(s: &BlendSurface, p: Vec3, us: Range) -> f64 {
    let steps = 4000;
    let (u0, u1) = us.ends();
    let d = |u: f64| p.dist(s.circle(u).centre);
    let mut best = (u0, d(u0));
    for i in 0..=steps {
        let u = u0 + (u1 - u0) * f64::from(i) / f64::from(steps);
        let x = d(u);
        if x < best.1 {
            best = (u, x);
        }
    }
    let h = (u1 - u0) / f64::from(steps);
    let (mut a, mut b) = ((best.0 - h).max(u0), (best.0 + h).min(u1));
    for _ in 0..100 {
        let (m1, m2) = (a + (b - a) * 0.382, a + (b - a) * 0.618);
        if d(m1) < d(m2) {
            b = m2;
        } else {
            a = m1;
        }
    }
    best.1.min(d((a + b) / 2.0))
}

/// Points about the centres of `s` over `us`: on them, off them by less and by more than the radius, and far away.
fn points_about(s: &BlendSurface, us: Range) -> Vec<Vec3> {
    let (u0, u1) = us.ends();
    let mut out = Vec::new();
    for i in 0..=6 {
        let u = u0 + (u1 - u0) * f64::from(i) / 6.0;
        let c = s.circle(u);
        out.push(c.centre);
        for (k, scale) in [0.3, 1.0, 2.5, 40.0].into_iter().enumerate() {
            let v = f64::from(i as u32 + k as u32) * 0.9;
            out.push(c.at(v) + (c.at(v) - c.centre) * (scale - 1.0) + Vec3::new(0.1, -0.2, 0.05) * scale);
        }
    }
    out
}

/// The largest distance of the curve of the centres from the centres of the cross sections over the data of `s`.
fn off_the_centres(s: &BlendSurface, spine: &Curve) -> f64 {
    let (u0, u1) = s.data_range();
    (0..=200)
        .map(|k| {
            let u = u0 + (u1 - u0) * f64::from(k) / 200.0;
            spine.eval(u).dist(s.circle(u).centre)
        })
        .fold(0.0, f64::max)
}

#[test]
fn the_curve_of_the_centres_passes_through_the_centre_of_every_cross_section() {
    for s in [growing(), rim_round(), closed_rim(), folding()] {
        let spine = s.spine().expect("the centre moves");
        assert!(matches!(spine, Curve::Nurbs(_)), "no line: {spine:?}");
        assert!(off_the_centres(&s, &spine) < 1e-12);
        // It closes where the edge does and ends with the data elsewhere.
        assert_eq!(spine.period().is_some(), s.is_closed());
        let (u0, u1) = spine.defined_range(s.data_range().0);
        assert_eq!((u0, u1), s.data_range());
        let Surface::Blend(placed) = s.transformed(&motion()) else {
            unreachable!("a transformed blend stays a blend")
        };
        assert!(off_the_centres(&placed, &placed.spine().expect("moved as a whole")) < 1e-12);
    }
}

#[test]
fn the_centres_over_a_straight_edge_between_planes_lie_on_a_line_in_its_parameter() {
    let s = box_round();
    let spine = s.spine().expect("a line");
    assert!(matches!(spine, Curve::Line(_)), "{spine:?}");
    assert!(off_the_centres(&s, &spine) < 1e-9);
    let Surface::Blend(placed) = s.transformed(&motion()) else {
        unreachable!("a transformed blend stays a blend")
    };
    assert!(off_the_centres(&placed, &placed.spine().expect("a line")) < 1e-9);
}

#[test]
fn the_foot_on_the_centres_is_the_nearest_of_fine_samples() {
    for s in [growing(), rim_round(), closed_rim(), folding()] {
        let (t0, t1) = s.range();
        for us in [
            Range::new(t0, t1),
            Range::new(t0 + 0.3 * (t1 - t0), t0 + 0.55 * (t1 - t0)),
        ] {
            for p in points_about(&s, us) {
                let (u, d) = s.spine_foot(p, us, ACCURACY);
                assert!(us.lo() <= u && u <= us.hi(), "{u} in {us:?}");
                assert!(
                    (d - p.dist(s.circle(u).centre)).abs() < 1e-12,
                    "the distance at the foot"
                );
                let general = sampled(&s, p, us);
                assert!(
                    d <= general + ACCURACY,
                    "{d} against the samples {general} at {p:?} over {us:?}"
                );
            }
        }
    }
}

#[test]
fn a_closed_blend_has_its_foot_beyond_its_first_period_and_a_range_without_width_its_place() {
    let s = closed_rim();
    let (t0, t1) = s.range();
    let period = t1 - t0;
    let us = Range::new(t0 + 0.8 * period, t0 + 1.6 * period);
    for p in points_about(&s, us) {
        let (u, d) = s.spine_foot(p, us, ACCURACY);
        assert!(us.lo() <= u && u <= us.hi(), "{u} in {us:?}");
        assert!(d <= sampled(&s, p, us) + ACCURACY);
    }
    let at = t0 + 0.25 * period;
    let p = s.circle(at).at(PI / 3.0);
    let (u, d) = s.spine_foot(p, Range::new(at, at), ACCURACY);
    assert_eq!(u, at);
    assert!((d - p.dist(s.circle(at).centre)).abs() < 1e-12);
}

#[test]
fn a_placed_blend_has_the_foot_of_the_unplaced_one_moved() {
    let s = rim_round();
    let moved = s.transformed(&motion());
    let Surface::Blend(placed) = &moved else {
        unreachable!("a transformed blend stays a blend")
    };
    let us = Range::new(s.range().0, s.range().1);
    for p in points_about(&s, us) {
        let (u, d) = s.spine_foot(p, us, ACCURACY);
        let (w, e) = placed.spine_foot(motion().apply_point(p), us, ACCURACY);
        assert!((d - e).abs() < 1e-9, "{d} against {e}");
        assert!((u - w).abs() < 1e-6 || (d - p.dist(s.circle(w).centre)).abs() < 1e-9);
    }
}
