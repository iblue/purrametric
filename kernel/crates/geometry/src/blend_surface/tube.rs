//! The tube of a blend surface of constant radius: the distance of a point from the curve M of the centres of its
//! circles less the radius ([`BlendSurface::tube_distance`]), and a cone of its gradients over a box
//! ([`BlendSurface::tube_gradient_cone`]), by which a blend surface enters a search as a signed distance of space, as a
//! torus does by the distance from the middle circle of its tube.
//!
//! For a constant radius r the balls of the cross sections have their centres on M (the offset of the circle from the
//! ball vanishes with the rate of the radius) and the radius r, and the surface is the boundary of their union over the
//! range: the distance from M less r is the signed distance from that union, 1-Lipschitz as every distance from a set
//! less a constant, zero on the surface. On the fit, whose circles lie within [`crate::FIT_ACCURACY`] of the exact
//! ones, it is zero on the surface within that accuracy.

use std::cmp::Ordering;

use pm_numerics::{Box3, Comparison, LINEAR_RESOLUTION, Range, Vec3, asin, compare_exact, compare_with_tolerance};

use super::nearest::SpanIndex;
use super::{BlendSurface, SectionFit};
use crate::blend::BlendSection;
use crate::eval::SurfaceEval;
use crate::intersection_curve::CORRECTOR_TARGET;
use crate::normal_cone::NormalCone;

/// How often the centres of a span are halved at most for the cone of the gradients of the tube distance
/// ([`BlendSurface::tube_gradient_cone`]) while the box of their Bézier points reaches the box asked: six times, down to
/// parts a 64th of a span long. The fit of a straight or gently curved edge has spans as long as several radii, whose
/// box of centres reaches every box beside the tube; at a 64th the parts are short against the radius for every span
/// of up to 64 radii, so that a box a radius off M has a statement. Depends on the length of the spans against the
/// radius.
pub const TUBE_CONE_HALVINGS: usize = 6;

/// The box a cone of gradients is asked over, in the space of the definition: its centre c, half its diagonal h, the
/// reach d + 2h about c within which every nearest centre of a point of the box lies, and σ.
struct Toward {
    c: Vec3,
    h: f64,
    reach: f64,
    sigma: f64,
}

impl BlendSurface {
    /// The radius of the balls of the cross sections where it is the same everywhere ([`crate::Law::is_constant`]):
    /// the radius of the tube about the curve of the centres of the circles ([`BlendSurface::tube_distance`]). Empty
    /// for a radius that varies, whose balls have their centres off the centres of the circles.
    pub fn tube_radius(&self) -> Option<f64> {
        let BlendSection::Circular(law) = self.section.as_ref();
        law.is_constant().then(|| law.at(0.0))
    }

    /// σ·(|p − M(u*)| − r) and its gradient σ·(p − M(u*)) / |p − M(u*)|, a unit vector: the distance of `p` from the
    /// curve M of the centres of the circles over the range `us` of u, less the radius r ([`BlendSurface::tube_radius`]),
    /// with u* the place of the nearest centre ([`BlendSurface::spine_foot`], to the target of the corrector). σ = ±1
    /// makes it positive on the side the normal of the surface points to ([`BlendSurface::tube_side`]). On M itself,
    /// where the direction is not defined, the gradient is σ times the direction of the radius vector x at u*.
    ///
    /// It is the signed distance from the union of the balls over `us` (see the module): it changes by at most as much
    /// as `p` moves, vanishes on the surface over `us` within the accuracy of the fit, and grows away from it on both
    /// sides; where the tube overlaps itself (a fold of the surface, or two parts of M nearer than 2r) it vanishes only
    /// on the boundary of the union. The foot on M is sought by the same search over the spans as the nearest point of
    /// the surface ([`BlendSurface::nearest`]): every bound of a span holds the centres as well as the circles. For a
    /// point outside the tube both feet lie at the same u, since the nearest point of the boundary of the union lies on
    /// the circle of the ball nearest to the point, in the plane through its centre across M.
    ///
    /// Decision: the foot on M, not the foot on the surface with the sign of the normal there. The distance from M less
    /// r is a function of space alone, 1-Lipschitz everywhere; the foot on the surface jumps where the nearest circle
    /// changes (on M and on the medial surfaces of the band), and the sign taken there would jump with it.
    ///
    /// # Preconditions
    /// The radius is constant ([`BlendSurface::tube_radius`] is not empty); `us` is finite.
    ///
    /// # Cost
    /// That of [`BlendSurface::spine_foot`]; an evaluation of the fit and of the normal at the middle of the range.
    pub fn tube_distance(&self, p: Vec3, us: Range) -> (f64, Vec3) {
        let r = self.tube_radius().unwrap_or_else(|| {
            panic!(
                "the tube distance needs a constant radius, the blend has {:?}",
                self.section
            )
        });
        let (u, distance) = self.spine_foot(p, us, CORRECTOR_TARGET);
        let circle = self.local_circle(u);
        let offset = self.placement.inverse().apply_point(p) - circle.centre;
        let direction = if compare_exact(
            distance,
            0.0,
            "a length as computed: only 0 has no direction, any other is the direction from the centre",
        ) == Ordering::Greater
        {
            offset * (1.0 / distance)
        } else {
            circle
                .x
                .normalized()
                .expect("a circle of a constant radius has a radius vector of that length")
        };
        let sigma = self.tube_side();
        (sigma * (distance - r), self.placement.apply_vector(direction) * sigma)
    }

    /// A cone that surely contains the gradient of [`BlendSurface::tube_distance`] over `us` at every point of
    /// `bounds`: the directions from the centres M of the spans that may hold the foot on M of a point of the box to
    /// the points of the box, times σ. With c the centre of the box (in the space of the definition), h half its
    /// diagonal and d the distance of c from M, every point p of the box lies within d + h of M (the distance is
    /// 1-Lipschitz), so its nearest centre lies within d + 2h of c: only the spans whose box of centres comes that near
    /// c may hold it. The directions from such a box of centres (half diagonal a about its centre m) to the box lie
    /// within asin((a + h) / |c − m|) of c − m; the union of these cones ([`NormalCone::merged`]), each grown by the
    /// angular resolution for its rounding. A span whose box of centres reaches the box is halved, at most
    /// [`TUBE_CONE_HALVINGS`] times, the centres of each half bounded by the Bézier points of the fit over it; no
    /// statement where a part still reaches the box: a point of the box may lie on M.
    ///
    /// # Preconditions
    /// The radius is constant ([`BlendSurface::tube_radius`] is not empty); `bounds` is finite and not empty; `us` is
    /// finite.
    ///
    /// # Cost
    /// A foot on M ([`BlendSurface::spine_foot`]), a query of the tree of the spans per chunk over `us` (an allocation
    /// each), and an arc sine and a merge of cones per span found.
    pub fn tube_gradient_cone(&self, bounds: &Box3, us: Range) -> NormalCone {
        assert!(
            bounds.is_finite() && !bounds.is_empty(),
            "a cone of gradients is asked over a finite box, got {bounds:?}"
        );
        assert!(
            self.tube_radius().is_some(),
            "the tube distance needs a constant radius"
        );
        let local = bounds.transformed(&self.placement.inverse());
        let (c, h) = (local.center(), local.diagonal() / 2.0);
        let (_, d) = self.spine_foot(self.placement.apply_point(c), us, CORRECTOR_TARGET);
        let reach = d + 2.0 * h;
        let (u0, u1) = us.ends();
        let sigma = self.tube_side();
        let mut cone: Option<NormalCone> = None;
        for (fit, shift) in self.chunks_over(u0, u1) {
            let index = fit.spans.get_or_build(|| SpanIndex::new(fit));
            for k in index.tree.query(&local.expanded(reach)) {
                let span = &index.spans[k];
                // Ranges of the same parameter: a span that only touches the range adds a place the span beside it has.
                let meets = compare_exact(
                    span.lo + shift,
                    u1,
                    "a span against the range of u, of the same parameter",
                ) == Ordering::Less
                    && compare_exact(
                        span.hi + shift,
                        u0,
                        "a span against the range of u, of the same parameter",
                    ) == Ordering::Greater;
                if !meets {
                    continue;
                }
                let toward = Toward { c, h, reach, sigma };
                match self.centres_cone(fit, (span.lo, span.hi), span.centres, &toward, TUBE_CONE_HALVINGS) {
                    Some(next) if next.is_all() => return next,
                    Some(next) => cone = Some(cone.map_or(next, |c| c.merged(&next))),
                    None => {}
                }
            }
        }
        cone.unwrap_or_else(NormalCone::all)
    }

    /// The cone of the directions from the centres M of `fit` over [lo, hi] (the parameter of the chunk), which lie in
    /// `centres`, to the box of `toward`, times σ (see [`BlendSurface::tube_gradient_cone`]): empty where the box of the
    /// centres lies beyond the reach; the cone from the box where it lies apart from the box of `toward`; otherwise the
    /// union of the cones of both halves of [lo, hi], each with the box of the Bézier points of its centres, while
    /// `halvings` remain; every direction where none remain.
    ///
    /// # Cost
    /// An arc sine per part, and per halving two cuts of a piece of the fit ([`crate::pieces::Pieces::segment_over`]).
    fn centres_cone(
        &self,
        fit: &SectionFit,
        (lo, hi): (f64, f64),
        centres: Box3,
        toward: &Toward,
        halvings: usize,
    ) -> Option<NormalCone> {
        // A bound of a distance against the reach that holds every nearest centre: only a farther box holds none.
        if compare_exact(
            centres.distance_to(toward.c),
            toward.reach,
            "a bound of a distance against the reach that holds every nearest centre",
        ) == Ordering::Greater
        {
            return None;
        }
        let axis = toward.c - centres.center();
        let (length, spread) = (axis.length(), centres.diagonal() / 2.0 + toward.h);
        // Apart by more than the linear resolution: the directions between both boxes have a cone; within it a point of
        // the box may lie on M.
        let apart = match compare_with_tolerance(length, spread, LINEAR_RESOLUTION) {
            Comparison::Greater => true,
            Comparison::Less | Comparison::Within => false,
        };
        if apart {
            let direction = self.placement.apply_vector(axis * (1.0 / length)) * toward.sigma;
            return Some(NormalCone::rounded(direction, asin(spread / length)));
        }
        let m = (lo + hi) / 2.0;
        // A part so narrow that its middle rounds to an end has no halves.
        let inside = compare_exact(lo, m, "the middle of a part against its ends, of the same parameter")
            == Ordering::Less
            && compare_exact(m, hi, "the middle of a part against its ends, of the same parameter") == Ordering::Less;
        if halvings == 0 || !inside {
            return Some(NormalCone::all());
        }
        let mut cone: Option<NormalCone> = None;
        for (a, b) in [(lo, m), (m, hi)] {
            let half = fit
                .spline
                .segment_over(a, b)
                .hull()
                .fold(Box3::empty(), |bounds, p| bounds.union(&Box3::from_point(p.centre)));
            match self.centres_cone(fit, (a, b), half, toward, halvings - 1) {
                Some(next) if next.is_all() => return Some(next),
                Some(next) => cone = Some(cone.map_or(next, |c| c.merged(&next))),
                None => {}
            }
        }
        cone
    }

    /// σ of [`BlendSurface::tube_distance`]: +1 where the normal of the surface points away from the centres of the
    /// circles, −1 where it points towards them; the same everywhere, because the surface keeps its orientation along
    /// the band. Read at the shoulder of the cross section at the middle of [t0, t1], where a cross section exists and
    /// the normal is radial (a ball touches the surface there), decided against the linear resolution over the radius.
    ///
    /// # Cost
    /// An evaluation of the fit with its first derivatives and of the normal.
    pub fn tube_side(&self) -> f64 {
        let u = (self.t0 + self.t1) / 2.0;
        let normal = self.normal(u, 0.0);
        let radial = self.circle(u).x;
        let radius = radial.length();
        let side = match normal.side_within(radial * (1.0 / radius), radius, LINEAR_RESOLUTION) {
            Comparison::Greater => Some(1.0),
            Comparison::Less => Some(-1.0),
            Comparison::Within => None,
        };
        side.expect("the normal of a blend surface is radial at the shoulder of the middle of its range")
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use pm_numerics::{Box2, Vec2};

    use super::super::tests::{box_round, closed_rim, folding, growing, rim_round};
    use super::*;
    use crate::surface::Surface;
    use crate::test_support::{motion, reflection};

    /// How close the tube distance comes to zero on the surface and to the distance from the surface near it: the
    /// accuracy of the fit, twice for the error between the places of measurement.
    const FIT_MATCH: f64 = 2.0 * crate::FIT_ACCURACY;

    /// The target of a projection, for the reference distances from the surface.
    const ACCURACY: f64 = CORRECTOR_TARGET;

    /// The blends of constant radius with the range of u their tube is asked over and places u inside it: straight,
    /// along a curved edge, around a closed edge, and towards the fold of `folding` at u = 4.
    fn tubes() -> Vec<(BlendSurface, Range, Vec<f64>)> {
        vec![
            (box_round(), Range::new(0.0, 10.0), vec![0.5, 3.3, 9.5]),
            (rim_round(), Range::new(0.0, 2.0), vec![0.3, 1.1, 1.8]),
            (closed_rim(), Range::new(-1.0, 7.0), vec![0.0, 1.5, 3.0, 6.0]),
            (folding(), Range::new(0.0, 3.5), vec![0.5, 2.5, 3.2]),
        ]
    }

    #[test]
    fn a_varying_radius_has_no_tube() {
        assert_eq!(growing().tube_radius(), None);
        assert_eq!(rim_round().tube_radius(), Some(1.0));
    }

    #[test]
    fn the_tube_distance_vanishes_on_the_surface_and_is_its_signed_distance_near_it() {
        // On the surface zero, the gradient the normal there; off it along the normal by less than the radius, the
        // distance from the surface over the whole turn with the sign of the side of the normal.
        for (s, us, places) in tubes() {
            let r = s.tube_radius().expect("a constant radius");
            for &u in &places {
                for v in [-2.8, -1.0, 0.0, 0.6, 2.0, 3.0] {
                    let on = s.eval(u, v);
                    let n = s.normal(u, v);
                    let (d, gradient) = s.tube_distance(on, us);
                    assert!(d.abs() < FIT_MATCH, "{d} at ({u}, {v})");
                    assert!(
                        gradient.dot(n) > 1.0 - 1e-6,
                        "the gradient {gradient:?} is the normal {n:?}"
                    );
                    for offset in [0.3 * r, -0.4 * r, 0.05 * r] {
                        let p = on + n * offset;
                        let (d, _) = s.tube_distance(p, us);
                        let region = Box2::new(Vec2::new(us.lo(), -PI), Vec2::new(us.hi(), PI));
                        let (_, distance) = s.nearest(p, region, ACCURACY);
                        assert!((d - offset).abs() < FIT_MATCH, "{d} at {offset} off ({u}, {v})");
                        assert!((d.abs() - distance).abs() < FIT_MATCH, "{d} against {distance}");
                    }
                }
            }
        }
    }

    #[test]
    fn the_tube_distance_is_one_lipschitz_with_a_unit_gradient_of_its_slope() {
        for (s, us, places) in tubes() {
            let mut points = Vec::new();
            for &u in &places {
                let centre = s.circle(u).centre;
                for (i, step) in [
                    Vec3::new(0.7, -0.2, 0.4),
                    Vec3::new(-0.3, 1.1, 0.5),
                    Vec3::new(2.0, 0.5, -3.0),
                ]
                .into_iter()
                .enumerate()
                {
                    points.push(centre + step * (i as f64 + 0.5));
                }
            }
            for &p in &points {
                let (d, gradient) = s.tube_distance(p, us);
                assert!((gradient.length() - 1.0).abs() < 1e-12, "a unit gradient at {p:?}");
                let h = 1e-6;
                let (ahead, _) = s.tube_distance(p + gradient * h, us);
                assert!(
                    ((ahead - d) / h - 1.0).abs() < 1e-3,
                    "the slope along the gradient at {p:?}"
                );
                for &q in &points {
                    let (e, _) = s.tube_distance(q, us);
                    assert!((d - e).abs() <= p.dist(q) + 1e-9, "Lipschitz between {p:?} and {q:?}");
                }
            }
        }
    }

    #[test]
    fn the_foot_on_the_centres_is_that_of_a_dense_walk() {
        for (s, us, places) in tubes() {
            for &u in &places {
                for p in [
                    s.eval(u, 0.4) + Vec3::new(0.5, 2.0, -1.0),
                    s.circle(u).centre,
                    Vec3::new(9.0, -4.0, 2.0),
                ] {
                    let (foot, distance) = s.spine_foot(p, us, ACCURACY);
                    assert!(us.lo() <= foot && foot <= us.hi(), "{foot} in {us:?}");
                    let walk = 20_000;
                    let least = (0..=walk)
                        .map(|k| p.dist(s.circle(us.lo() + (us.hi() - us.lo()) * k as f64 / walk as f64).centre))
                        .fold(f64::INFINITY, f64::min);
                    assert!(distance <= least + 1e-9, "{p:?}: {distance} against {least}");
                }
            }
        }
    }

    #[test]
    fn the_cone_of_gradients_holds_the_gradients_over_its_box() {
        // Boxes about points off the surface on both sides, near and far, and one about a centre, which has no
        // statement: every gradient of a grid over the box lies in the cone.
        for (s, us, places) in tubes() {
            let r = s.tube_radius().expect("a constant radius");
            for &u in &places {
                let on = s.eval(u, 0.5);
                let n = s.normal(u, 0.5);
                for (offset, size) in [(0.5 * r, 0.1 * r), (-0.5 * r, 0.2 * r), (3.0 * r, r), (0.0, 0.05 * r)] {
                    let centre = on + n * offset;
                    let bounds = Box3::new(
                        centre - Vec3::new(size, size, size),
                        centre + Vec3::new(size, size, size),
                    );
                    let cone = s.tube_gradient_cone(&bounds, us);
                    assert!(
                        offset == 0.0 || !cone.is_all(),
                        "a box off the centres has a statement at {u}, {offset}"
                    );
                    let steps = 4;
                    for i in 0..=steps {
                        for j in 0..=steps {
                            for k in 0..=steps {
                                let t = Vec3::new(i as f64, j as f64, k as f64) * (1.0 / steps as f64);
                                let span = bounds.max - bounds.min;
                                let p = bounds.min + Vec3::new(span.x * t.x, span.y * t.y, span.z * t.z);
                                let (_, gradient) = s.tube_distance(p, us);
                                assert!(cone.contains(gradient), "{gradient:?} at {p:?} in {cone:?}");
                            }
                        }
                    }
                }
                let at_centre = Box3::new(s.circle(u).centre - Vec3::X * 0.01, s.circle(u).centre + Vec3::X * 0.01);
                assert!(
                    s.tube_gradient_cone(&at_centre, us).is_all(),
                    "a box on the centres has no statement"
                );
            }
        }
    }

    #[test]
    fn a_placed_tube_is_the_tube_placed() {
        let s = rim_round();
        let us = Range::new(0.0, 2.0);
        for t in [motion(), reflection()] {
            let placed = s.transformed(&t);
            let Surface::Blend(b) = &placed else {
                unreachable!("a transformed blend stays a blend")
            };
            for p in [s.eval(1.1, 0.3) + Vec3::new(0.2, 0.1, 0.3), s.eval(0.4, -1.0) * 1.05] {
                let (d, gradient) = s.tube_distance(p, us);
                let (e, moved) = b.tube_distance(t.apply_point(p), us);
                assert!((d.abs() - e.abs()).abs() < 1e-9, "{d} against {e}");
                assert!(
                    (moved * e.signum()).dist(t.apply_vector(gradient) * d.signum()) < 1e-6,
                    "the gradient placed at {p:?}"
                );
            }
        }
    }
}
