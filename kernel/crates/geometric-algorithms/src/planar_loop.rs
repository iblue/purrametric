//! Closed loops of pieces of curves in one plane: the area a loop encloses, with its sign, and how often it winds
//! around a point. With them it is decided what bounds a face in a plane: which way a loop runs, and which loops lie
//! inside which (the regions of a sketch, the faces of a planar surface).
//!
//! A loop is given in space, not in the coordinates of its plane: the plane enters as its normal and, for the winding,
//! as the direction of the ray in it. So the curves of a sketch (in its plane z = 0) and the edges of a body (anywhere)
//! are asked alike. The area and its centroid are defined for a loop in no plane as well: they are those of its
//! projection onto the plane of the normal asked with, e.g. its best-fit plane.

use std::cmp::Ordering;

use pm_geometry::{Curve, CurveEval, Line};
use pm_numerics::{
    Box3, Comparison, LINEAR_RESOLUTION, Quadrature, SolveError, Vec3, classify, compare_exact, compare_with_tolerance,
    part_bound,
};

use crate::prelude::*;
use crate::result::Contact;

/// How deep the points of a loop are refined at which it is asked whether the loop lies inside another one
/// ([`PlanarLoop::probes`]): depth k adds the points at the odd multiples of 2⁻ᵏ of the range of every piece, depth 1
/// being its middle. Depth 6 tries 63 points per piece.
///
/// The middles alone do not suffice: a loop of one piece (a circle) has a single middle, and its ray may pass through
/// a corner of the other loop. A ray from a point decides unless it meets a corner or a turning point of the other
/// loop within the linear resolution; these are finitely many rays, and a loop that bounds an area has a piece that
/// is not parallel to the ray, whose points at distinct dyadic parameters start distinct rays. Each such ray excludes
/// at most one point per monotone piece, so the search fails only if the other loop has a corner or a turning point
/// on the ray of every one of the 63 points. The coincidences of a symmetric construction hit the middle (depth 1) or
/// the quarters (depth 2); six depths leave a wide margin, and their cost arises only in the degenerate case.
pub const CONTAINMENT_PROBE_DEPTH: u32 = 6;

/// Factor of the overshoot of the ray of a containment test beyond the loop it is cast at, in linear resolutions: twice
/// the tolerance of the intersection, so that no crossing within the tolerance lies at the end of the ray.
pub const RAY_OVERSHOOT_FACTOR: f64 = 2.0;

/// A piece of a closed loop: a range of a curve, run from its start to its end or back.
///
/// Invariant: t0 < t1, both finite. Established by the creator.
///
/// # Cost
/// 32 bytes; the curve is borrowed.
#[derive(Clone, Copy, Debug)]
pub struct PlanarPiece<'a> {
    /// The curve, in the plane of the loop.
    pub curve: &'a Curve,
    /// Start of the range of the curve.
    pub t0: f64,
    /// End of the range of the curve.
    pub t1: f64,
    /// The loop runs through the curve from t1 to t0.
    pub reversed: bool,
}

impl PlanarPiece<'_> {
    /// The point at which the loop enters the piece.
    ///
    /// # Cost
    /// One evaluation.
    pub fn start(&self) -> Vec3 {
        self.curve.eval(if self.reversed { self.t1 } else { self.t0 })
    }

    /// The point at which the loop leaves the piece.
    ///
    /// # Cost
    /// One evaluation.
    pub fn finish(&self) -> Vec3 {
        self.curve.eval(if self.reversed { self.t0 } else { self.t1 })
    }
}

/// A closed loop of pieces of curves in one plane, in the direction of travel.
///
/// Invariant: the pieces follow each other within the tolerance of whoever creates the loop, the last one returning to
/// the start of the first, and lie in one plane
/// where the winding is asked (the area and its centroid take the projection of a loop that lies in none);
/// `corners` holds the points where two pieces meet, in any order, and is empty for a loop of one piece on a closed
/// curve. Established by the creator.
#[derive(Clone, Copy, Debug)]
pub struct PlanarLoop<'a> {
    /// The pieces in the direction of travel.
    pub pieces: &'a [PlanarPiece<'a>],
    /// The points where the pieces meet.
    pub corners: &'a [Vec3],
}

impl<'a> PlanarLoop<'a> {
    /// The points of the loop at which whoever asks whether it lies inside another loop tries, in the order they are
    /// tried: depth by depth up to [`CONTAINMENT_PROBE_DEPTH`], at depth k for every piece in order the points at
    /// the parameters t0 + i/2ᵏ · (t1 − t0) for odd i. Depth 1 gives the middles of the pieces; no point repeats.
    ///
    /// # Cost
    /// One evaluation per point, lazily: a decision at the first middle evaluates one point.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::{PlanarLoop, PlanarPiece};
    /// use pm_geometry::{Curve, Line};
    /// use pm_numerics::Vec3;
    ///
    /// // One piece from the origin along x over [0, 8]: its middle first, then its quarters.
    /// let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// let pieces = [PlanarPiece { curve: &line, t0: 0.0, t1: 8.0, reversed: false }];
    /// let ring = PlanarLoop { pieces: &pieces, corners: &[] };
    /// let first: Vec<f64> = ring.probes().take(3).map(|p| p.x).collect();
    /// assert_eq!(first, vec![4.0, 2.0, 6.0]);
    /// ```
    pub fn probes(&self) -> impl Iterator<Item = Vec3> + 'a {
        let pieces = self.pieces;
        (1..=CONTAINMENT_PROBE_DEPTH).flat_map(move |depth| {
            let parts = 1_usize << depth;
            pieces.iter().flat_map(move |piece| {
                (1..parts)
                    .step_by(2)
                    .map(move |i| piece.curve.eval(part_bound(piece.t0, piece.t1, parts, i)))
            })
        })
    }

    /// How far a ray from `p` must run, in any direction, to pass everything within `bounding_box`: the way to the
    /// middle of the box and half its diagonal, and the overshoot beyond ([`RAY_OVERSHOOT_FACTOR`]). The reach of
    /// [`PlanarLoop::winding`] for a loop in that box.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::PlanarLoop;
    /// use pm_numerics::{Box3, Vec3};
    ///
    /// // From the middle of a box of 6 by 8 the ray runs half its diagonal, 5, and a little more.
    /// let bounding_box = Box3::new(Vec3::ZERO, Vec3::new(6.0, 8.0, 0.0));
    /// let reach = PlanarLoop::reach_from(Vec3::new(3.0, 4.0, 0.0), &bounding_box);
    /// assert!(reach > 5.0 && reach < 5.001);
    /// ```
    pub fn reach_from(p: Vec3, bounding_box: &Box3) -> f64 {
        (p - bounding_box.center()).length() + bounding_box.diagonal() / 2.0 + RAY_OVERSHOOT_FACTOR * LINEAR_RESOLUTION
    }

    /// The area the loop encloses, seen against `normal`: positive where the loop runs counterclockwise seen from
    /// the side `normal` points to, negative where it runs clockwise. The sum of ½ ∫ (C × C′) · n dt over the pieces
    /// in the direction of travel ([`GeometricAlgorithmsCurve::area_vector_over`]), closed by the chord from the end of
    /// each piece to the start of the next where they meet within a tolerance only; because the loop is closed, it does
    /// not depend on where the origin lies.
    ///
    /// # Parameters
    /// - `normal`: the unit normal of the plane of the loop.
    /// - `target`: the accuracy of the area in mm², shared among the pieces without a closed form.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] where the integral of a piece without a closed form does not converge.
    ///
    /// # Cost
    /// O(pieces): two evaluations, and a closed form per line, circle, ellipse and NURBS curve without weights, an
    /// adaptive quadrature per other piece.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::{PI, TAU};
    ///
    /// use pm_geometric_algorithms::{PlanarLoop, PlanarPiece};
    /// use pm_geometry::{Circle, Curve, Frame};
    /// use pm_numerics::Vec3;
    ///
    /// // A circle of radius 2 about (5, 5, 0), run against its curve: clockwise seen from +z.
    /// let frame = Frame::new(Vec3::new(5.0, 5.0, 0.0), Vec3::Z, Vec3::X).expect("not parallel");
    /// let circle = Curve::Circle(Circle::new(frame, 2.0));
    /// let pieces = [PlanarPiece { curve: &circle, t0: 0.0, t1: TAU, reversed: true }];
    /// let ring = PlanarLoop { pieces: &pieces, corners: &[] };
    /// let area = ring.signed_area(Vec3::Z, 1e-9).expect("a closed form");
    /// assert!((area + 4.0 * PI).abs() < 1e-12);
    /// ```
    pub fn signed_area(&self, normal: Vec3, target: f64) -> Result<f64, SolveError> {
        let share = target / self.pieces.len() as f64;
        let mut area = 0.0;
        for piece in self.pieces {
            let forward = piece.curve.area_vector_over(piece.t0, piece.t1, share)?.dot(normal);
            area += if piece.reversed { -forward } else { forward };
        }
        for (piece, next) in self.pieces.iter().zip(self.pieces.iter().cycle().skip(1)) {
            area += piece.finish().cross(next.start()).dot(normal) / 2.0;
        }
        Ok(area)
    }

    /// The area the loop encloses seen against `normal`, as [`PlanarLoop::signed_area`], with the centroid of that
    /// area in the plane through `origin` normal to `normal`: of the loop itself where it lies in that plane, of its
    /// projection onto it otherwise. By Green's theorem in the coordinates (u, v) of that plane along the axes `axes`,
    /// relative to `origin` and in units of `size`, so that area and moments are of one size and a loop far from the
    /// origin keeps its digits: the area ∮ u dv and the moments ∬ u dA = ∮ u²/2 dv and ∬ v dA = −∮ v²/2 du, per piece
    /// and span of its curve by quadrature.
    ///
    /// # Parameters
    /// - `origin`: a point of the plane, best near the loop (e.g. the centre of its points).
    /// - `axes`: two unit vectors perpendicular to each other and to the normal, the normal their cross product.
    /// - `size`: the size of the loop, e.g. the diagonal of its box, greater than 0.
    /// - `target`: the accuracy of the area in mm², shared among the pieces.
    ///
    /// # Returns
    /// The signed area in mm² and the centroid; empty where the area is not surely other than 0 at the accuracy
    /// reached: no centroid then.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] where the quadrature of a span does not converge.
    ///
    /// # Cost
    /// An adaptive quadrature of three integrands per span of every piece.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::{PI, TAU};
    ///
    /// use pm_geometric_algorithms::{PlanarLoop, PlanarPiece};
    /// use pm_geometry::{Circle, Curve, Frame};
    /// use pm_numerics::Vec3;
    ///
    /// // A circle of radius 2 about (5, 5, 3) in the plane z = 3, seen from +z down onto the plane z = 0.
    /// let frame = Frame::new(Vec3::new(5.0, 5.0, 3.0), Vec3::Z, Vec3::X).expect("not parallel");
    /// let circle = Curve::Circle(Circle::new(frame, 2.0));
    /// let pieces = [PlanarPiece { curve: &circle, t0: 0.0, t1: TAU, reversed: false }];
    /// let ring = PlanarLoop { pieces: &pieces, corners: &[] };
    /// let (area, centroid) = ring
    ///     .area_centroid(Vec3::ZERO, [Vec3::X, Vec3::Y], 4.0, 1e-9)
    ///     .expect("converges")
    ///     .expect("an area");
    /// assert!((area - 4.0 * PI).abs() < 1e-7);
    /// assert!(centroid.dist(Vec3::new(5.0, 5.0, 0.0)) < 1e-7);
    /// ```
    pub fn area_centroid(
        &self,
        origin: Vec3,
        axes: [Vec3; 2],
        size: f64,
        target: f64,
    ) -> Result<Option<(f64, Vec3)>, SolveError> {
        assert!(
            size.is_finite()
                && compare_exact(size, 0.0, "the size as given, a precondition checked as given") == Ordering::Greater,
            "the size of a loop whose area is asked is finite and positive, got {size}"
        );
        let scale = 1.0 / size;
        // The accuracy of the area in units of the size, per piece.
        let share = target * scale * scale / self.pieces.len() as f64;
        let mut sum = [0.0; 3];
        for piece in self.pieces {
            let curve = piece.curve;
            let local = |t: f64| {
                let q = (curve.eval(t) - origin) * scale;
                let d = curve.derivative(t) * scale;
                (q.dot(axes[0]), q.dot(axes[1]), d.dot(axes[0]), d.dot(axes[1]))
            };
            let integrand = |t: f64| {
                let (u, v, du, dv) = local(t);
                [u * dv, u * u / 2.0 * dv, -(v * v) / 2.0 * du]
            };
            let spans = curve.spans(piece.t0, piece.t1);
            let per_span = share / (spans.len().saturating_sub(1).max(1)) as f64;
            for w in spans.windows(2) {
                let part = Quadrature::integrate(integrand, w[0], w[1], per_span)?;
                for (total, value) in sum.iter_mut().zip(part) {
                    *total += if piece.reversed { -value } else { value };
                }
            }
        }
        let [area, mu, mv] = sum;
        // Within the accuracy reached the loop encloses no area to divide by.
        match classify(area, share * self.pieces.len() as f64) {
            Comparison::Within => return Ok(None),
            Comparison::Less | Comparison::Greater => {}
        }
        let centroid = origin + (axes[0] * (mu / area) + axes[1] * (mv / area)) * size;
        Ok(Some((area * size * size, centroid)))
    }

    /// Whether the loop contains the loop `inner`, which does not meet it: decided at the first of the points of
    /// `inner` ([`PlanarLoop::probes`]) whose ray decides ([`PlanarLoop::winding`]).
    ///
    /// # Parameters
    /// - `inner`: a loop in the same plane.
    /// - `bounding_box`: a box that holds every piece of this loop.
    /// - `along`: the direction of the rays, a unit vector in the plane.
    /// - `normal`: the unit normal of the plane.
    ///
    /// # Preconditions
    /// The two loops do not meet, and none crosses itself; `along` and `normal` are unit vectors perpendicular to each
    /// other.
    ///
    /// # Returns
    /// Empty where no point decides.
    ///
    /// # Cost
    /// Per tried point an intersection of a line with a curve per piece of this loop; usually the first point decides.
    /// One evaluation where that point lies outside the box.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::TAU;
    ///
    /// use pm_geometric_algorithms::{PlanarLoop, PlanarPiece};
    /// use pm_geometry::{Circle, Curve, Frame};
    /// use pm_numerics::{Box3, Vec3};
    ///
    /// // Two circles about the origin with the radii 1 and 2.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let circles = [1.0, 2.0].map(|r| Curve::Circle(Circle::new(frame, r)));
    /// let pieces = circles.each_ref().map(|curve| [PlanarPiece { curve, t0: 0.0, t1: TAU, reversed: false }]);
    /// let [small, large] = pieces.each_ref().map(|own| PlanarLoop { pieces: own, corners: &[] });
    /// let [around_small, around_large] =
    ///     [1.0, 2.0].map(|r| Box3::new(Vec3::new(-r, -r, 0.0), Vec3::new(r, r, 0.0)));
    /// assert_eq!(large.contains(&small, &around_large, Vec3::X, Vec3::Z), Some(true));
    /// assert_eq!(small.contains(&large, &around_small, Vec3::X, Vec3::Z), Some(false));
    /// ```
    pub fn contains(&self, inner: &PlanarLoop<'_>, bounding_box: &Box3, along: Vec3, normal: Vec3) -> Option<bool> {
        let bounds = bounding_box.expanded(LINEAR_RESOLUTION);
        for p in inner.probes() {
            if !bounds.contains(p) {
                // The box surely contains this loop; a point of a loop that does not meet it lies outside with it.
                return Some(false);
            }
            match self.winding(p, along, normal, Self::reach_from(p, bounding_box)) {
                Some(0) => return Some(false),
                Some(_) => return Some(true),
                None => {}
            }
        }
        None
    }

    /// How often the loop winds around the point `p` of its plane, counterclockwise seen from the side `normal`
    /// points to: counted at the crossings of the ray from `p` along `along` with the pieces, +1 where a piece
    /// crosses it to the left and −1 where it crosses to the right. Empty where the ray does not decide: it meets a
    /// corner, touches a piece or runs along one, crosses one within the linear resolution of `p`, or an intersection
    /// does not converge. Whoever asks tries another point or another ray then.
    ///
    /// # Parameters
    /// - `p`: the point, in the plane of the loop.
    /// - `along`: the direction of the ray, a unit vector in the plane.
    /// - `normal`: the unit normal of the plane.
    /// - `reach`: how far the ray runs, in mm: beyond every piece of the loop on its way, by more than the tolerance
    ///   of the intersection, so that no crossing lies at its end.
    ///
    /// # Preconditions
    /// `along` and `normal` are unit vectors perpendicular to each other; `reach` > 0.
    ///
    /// # Cost
    /// An intersection of a line with a curve per piece.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::TAU;
    ///
    /// use pm_geometric_algorithms::{PlanarLoop, PlanarPiece};
    /// use pm_geometry::{Circle, Curve, Frame};
    /// use pm_numerics::Vec3;
    ///
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let circle = Curve::Circle(Circle::new(frame, 2.0));
    /// let pieces = [PlanarPiece { curve: &circle, t0: 0.0, t1: TAU, reversed: false }];
    /// let ring = PlanarLoop { pieces: &pieces, corners: &[] };
    /// // A point inside is wound around once, a point outside not at all.
    /// let inside = Vec3::new(0.5, 0.3, 0.0);
    /// let outside = Vec3::new(-5.0, 0.3, 0.0);
    /// assert_eq!(ring.winding(inside, Vec3::X, Vec3::Z, 10.0), Some(1));
    /// assert_eq!(ring.winding(outside, Vec3::X, Vec3::Z, 10.0), Some(0));
    /// ```
    pub fn winding(&self, p: Vec3, along: Vec3, normal: Vec3, reach: f64) -> Option<i32> {
        let ray = Curve::Line(Line::new(p, along));
        let left = normal.cross(along);
        let mut sum = 0;
        for piece in self.pieces {
            let range = (piece.t0, piece.t1);
            let x = ray
                .intersect_curve_in_plane(piece.curve, (0.0, reach), range, LINEAR_RESOLUTION, normal)
                .ok()?;
            if !x.overlaps.is_empty() {
                return None;
            }
            for hit in &x.points {
                let at_corner = self
                    .corners
                    .iter()
                    .any(|c| c.coincides(hit.position, LINEAR_RESOLUTION));
                // A crossing within the linear resolution of the point (the ray starts there, so never before it).
                let at_point = match compare_with_tolerance(hit.t, 0.0, LINEAR_RESOLUTION) {
                    Comparison::Less | Comparison::Within => true,
                    Comparison::Greater => false,
                };
                if hit.contact == Contact::Tangential || at_point || at_corner {
                    return None;
                }
                // To the left or to the right: the direction of the piece against the ray, the length of the ray as
                // the lever. A piece along the ray within the resolution does not decide.
                let direction = piece.curve.derivative(hit.s).normalized()?;
                let direction = if piece.reversed { -direction } else { direction };
                match direction.side_within(left, reach, LINEAR_RESOLUTION) {
                    Comparison::Greater => sum += 1,
                    Comparison::Less => sum -= 1,
                    Comparison::Within => return None,
                }
            }
        }
        Some(sum)
    }
}

/// See [`crate::GeometricAlgorithmsCurve::area_vector_over`]: the closed form where the curve has one, otherwise
/// the integral by adaptive quadrature, each component within `target`.
pub(crate) fn area_vector_over(curve: &Curve, t0: f64, t1: f64, target: f64) -> Result<Vec3, SolveError> {
    assert!(
        compare_exact(target, 0.0, "a target as given, checked as the precondition") == Ordering::Greater,
        "the target of an area is positive, got {target}"
    );
    if let Some(closed) = curve.area_vector(t0, t1) {
        return Ok(closed);
    }
    general_area_vector(curve, t0, t1, target)
}

/// ½ ∫ C × C′ dt over [t0, t1] by adaptive quadrature, span by span of the curve, each component within `target`: the
/// general case of [`area_vector_over`], which the closed forms of a line, a circle, an ellipse and a NURBS curve
/// without weights are measured against.
pub(crate) fn general_area_vector(curve: &Curve, t0: f64, t1: f64, target: f64) -> Result<Vec3, SolveError> {
    let breaks = curve.spans(t0, t1);
    let share = target / (breaks.len().saturating_sub(1).max(1)) as f64;
    let mut sum = [0.0; 3];
    for span in breaks.windows(2) {
        let half_cross = |t: f64| {
            let d = curve.derivatives(t, 1);
            let c = d.at(0).cross(d.at(1)) * 0.5;
            [c.x, c.y, c.z]
        };
        let part = Quadrature::integrate(half_cross, span[0], span[1], share)?;
        sum = std::array::from_fn(|i| sum[i] + part[i]);
    }
    Ok(Vec3::new(sum[0], sum[1], sum[2]))
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{PI, TAU};
    use std::sync::Arc;

    use pm_geometry::{Circle, Ellipse, Frame, KnotVector, Line2, Nurbs, PCurve, Plane, Surface, SurfaceCurve};
    use pm_numerics::Vec2;

    use super::*;

    fn frame_at(origin: Vec3) -> Frame {
        Frame::new(origin, Vec3::Z, Vec3::X).expect("not parallel")
    }

    fn line(a: Vec3, b: Vec3) -> (Curve, f64) {
        let d = b - a;
        (Curve::Line(Line::new(a, d * (1.0 / d.length()))), d.length())
    }

    /// The square over [0, 4] × [0, 4] in the plane z = 1, counterclockwise seen from +z, with its corners.
    fn square() -> (Vec<(Curve, f64)>, Vec<Vec3>) {
        let corners: Vec<Vec3> = [(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0)]
            .iter()
            .map(|&(x, y)| Vec3::new(x, y, 1.0))
            .collect();
        let sides = (0..4).map(|i| line(corners[i], corners[(i + 1) % 4])).collect();
        (sides, corners)
    }

    #[test]
    fn the_area_of_a_loop_has_the_sign_of_its_direction_seen_against_the_normal() {
        let (sides, corners) = square();
        let pieces: Vec<PlanarPiece<'_>> = sides
            .iter()
            .map(|(curve, length)| PlanarPiece {
                curve,
                t0: 0.0,
                t1: *length,
                reversed: false,
            })
            .collect();
        let ring = PlanarLoop {
            pieces: &pieces,
            corners: &corners,
        };
        assert!((ring.signed_area(Vec3::Z, 1e-9).expect("closed forms") - 16.0).abs() < 1e-12);
        assert!((ring.signed_area(-Vec3::Z, 1e-9).expect("closed forms") + 16.0).abs() < 1e-12);
        // Run the other way: the pieces in reverse order, each reversed.
        let back: Vec<PlanarPiece<'_>> = pieces
            .iter()
            .rev()
            .map(|p| PlanarPiece { reversed: true, ..*p })
            .collect();
        let ring = PlanarLoop {
            pieces: &back,
            corners: &corners,
        };
        assert!((ring.signed_area(Vec3::Z, 1e-9).expect("closed forms") + 16.0).abs() < 1e-12);
    }

    #[test]
    fn the_area_of_a_loop_whose_pieces_meet_within_a_tolerance_does_not_depend_on_the_origin() {
        // A strip 10 long and 1e-5 high whose left side is missing, at the origin and far from it.
        const HEIGHT: f64 = 1e-5;
        for origin in [Vec3::ZERO, Vec3::new(300.0, -200.0, 0.0)] {
            let bottom = Curve::Line(Line::new(origin, Vec3::X));
            let right = Curve::Line(Line::new(origin + Vec3::X * 10.0, Vec3::Y));
            let top = Curve::Line(Line::new(origin + Vec3::Y * HEIGHT, Vec3::X));
            let piece = |curve, t1, reversed| PlanarPiece {
                curve,
                t0: 0.0,
                t1,
                reversed,
            };
            let pieces = [
                piece(&bottom, 10.0, false),
                piece(&right, HEIGHT, false),
                piece(&top, 10.0, true),
            ];
            assert_eq!(pieces[2].start(), origin + Vec3::new(10.0, HEIGHT, 0.0));
            assert_eq!(pieces[2].finish(), origin + Vec3::Y * HEIGHT);
            let ring = PlanarLoop {
                pieces: &pieces,
                corners: &[],
            };
            let area = ring.signed_area(Vec3::Z, 1e-9).expect("closed forms");
            assert!((area - 10.0 * HEIGHT).abs() < 1e-10, "{area}");
        }
    }

    #[test]
    fn a_ray_just_below_the_top_of_a_curve_crosses_it_twice() {
        // A skew arch closed by its chord, whose top lies between two of the values at which the curve is sampled.
        let knots = Arc::new(KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("knots of one span"));
        let points = [(0.0, 0.0), (4.0, 8.0), (10.0, 2.0)].map(|(x, y)| Vec3::new(x, y, 1.0));
        for weight in [0.4, 1.0, 2.5] {
            let arch = Nurbs::new(knots.clone(), points.to_vec(), vec![1.0, weight, 1.0]).expect("a curve");
            let arch = Curve::Nurbs(Arc::new(arch));
            let (chord, length) = line(points[0], points[2]);
            let pieces = [(&chord, length, false), (&arch, 1.0, true)].map(|(curve, t1, reversed)| PlanarPiece {
                curve,
                t0: 0.0,
                t1,
                reversed,
            });
            let ring = PlanarLoop {
                pieces: &pieces,
                corners: &[points[0], points[2]],
            };
            let places = (0..=1000).map(|i| arch.eval(f64::from(i) / 1000.0));
            let top = places.max_by(|a, b| a.y.total_cmp(&b.y)).expect("places");
            for below in [1.0, 0.1, 0.01, 1e-3] {
                let winding = |x: f64| ring.winding(Vec3::new(x, top.y - below, 1.0), Vec3::X, Vec3::Z, 30.0);
                assert_eq!(
                    (winding(-5.0), winding(top.x)),
                    (Some(0), Some(1)),
                    "{weight}, {below} below"
                );
            }
        }
    }

    #[test]
    fn a_loop_contains_what_lies_in_it_and_neither_what_lies_around_nor_beside_it() {
        let circle = |x: f64, radius: f64| Curve::Circle(Circle::new(frame_at(Vec3::new(x, 0.0, 1.0)), radius));
        let curves = [circle(0.0, 3.0), circle(0.5, 1.0), circle(0.0, 5.0), circle(20.0, 1.0)];
        let pieces = curves.each_ref().map(|curve| {
            [PlanarPiece {
                curve,
                t0: 0.0,
                t1: TAU,
                reversed: false,
            }]
        });
        let [own, within, around, beside] = pieces.each_ref().map(|own| PlanarLoop {
            pieces: own,
            corners: &[],
        });
        let bounds = curves[0].bounding_box(0.0, TAU);
        for (inner, expected) in [(within, true), (around, false), (beside, false)] {
            assert_eq!(own.contains(&inner, &bounds, Vec3::X, Vec3::Z), Some(expected));
        }
    }

    /// The pieces of a loop through `corners` by lines, each run along its curve.
    fn polygon(corners: &[Vec3]) -> Vec<(Curve, f64)> {
        (0..corners.len())
            .map(|i| line(corners[i], corners[(i + 1) % corners.len()]))
            .collect()
    }

    fn pieces_of(sides: &[(Curve, f64)]) -> Vec<PlanarPiece<'_>> {
        sides
            .iter()
            .map(|(curve, length)| PlanarPiece {
                curve,
                t0: 0.0,
                t1: *length,
                reversed: false,
            })
            .collect()
    }

    #[test]
    fn the_centroid_of_a_loop_in_its_plane_is_that_of_its_area_and_has_its_sign() {
        // An L of the squares [0, 2] × [0, 2], [2, 4] × [0, 2] and [0, 2] × [2, 4] in the plane z = 1: area 12, the
        // centroid at the mean of the three centres (1, 1), (3, 1), (1, 3).
        let corners: Vec<Vec3> = [(0.0, 0.0), (4.0, 0.0), (4.0, 2.0), (2.0, 2.0), (2.0, 4.0), (0.0, 4.0)]
            .iter()
            .map(|&(x, y)| Vec3::new(x, y, 1.0))
            .collect();
        let sides = polygon(&corners);
        let pieces = pieces_of(&sides);
        let ring = PlanarLoop {
            pieces: &pieces,
            corners: &corners,
        };
        let origin = Vec3::new(2.0, 2.0, 1.0);
        let (area, centroid) = ring
            .area_centroid(origin, [Vec3::X, Vec3::Y], 6.0, 1e-9)
            .expect("converges")
            .expect("an area");
        assert!((area - 12.0).abs() < 1e-9, "{area}");
        assert!(
            centroid.dist(Vec3::new(5.0 / 3.0, 5.0 / 3.0, 1.0)) < 1e-9,
            "{centroid:?}"
        );
        // Seen from the other side: the area changes its sign, the centroid stays.
        let (back, again) = ring
            .area_centroid(origin, [Vec3::Y, Vec3::X], 6.0, 1e-9)
            .expect("converges")
            .expect("an area");
        assert!((back + 12.0).abs() < 1e-9 && again.dist(centroid) < 1e-9);
        // The area is the one of the general way.
        assert!((ring.signed_area(Vec3::Z, 1e-9).expect("closed forms") - area).abs() < 1e-9);
    }

    #[test]
    fn a_loop_in_no_plane_has_the_area_and_centroid_of_its_projection() {
        // The square [0, 4]² with its corners up and down by 1 in turn: seen from +z, the square of area 16 about
        // (2, 2), in the plane z = 0 through the origin.
        let corners: Vec<Vec3> = [(0.0, 0.0, 1.0), (4.0, 0.0, -1.0), (4.0, 4.0, 1.0), (0.0, 4.0, -1.0)]
            .iter()
            .map(|&(x, y, z)| Vec3::new(x, y, z))
            .collect();
        let sides = polygon(&corners);
        let pieces = pieces_of(&sides);
        let ring = PlanarLoop {
            pieces: &pieces,
            corners: &corners,
        };
        let (area, centroid) = ring
            .area_centroid(Vec3::ZERO, [Vec3::X, Vec3::Y], 6.0, 1e-9)
            .expect("converges")
            .expect("an area");
        assert!((area - 16.0).abs() < 1e-9, "{area}");
        assert!(centroid.dist(Vec3::new(2.0, 2.0, 0.0)) < 1e-9, "{centroid:?}");
        assert!((ring.signed_area(Vec3::Z, 1e-9).expect("closed forms") - area).abs() < 1e-9);
    }

    #[test]
    fn a_loop_seen_edge_on_has_no_area_and_no_centroid() {
        // The square in the plane z = 1, seen from x: its projection is a segment.
        let (sides, corners) = square();
        let pieces = pieces_of(&sides);
        let ring = PlanarLoop {
            pieces: &pieces,
            corners: &corners,
        };
        let edge_on = ring
            .area_centroid(Vec3::ZERO, [Vec3::Y, Vec3::Z], 6.0, 1e-9)
            .expect("converges");
        assert_eq!(edge_on, None);
    }

    #[test]
    fn the_closed_forms_of_the_area_are_the_integral_of_the_general_way() {
        let tilted = Frame::new(Vec3::new(3.0, -2.0, 5.0), Vec3::new(0.2, -0.4, 1.0), Vec3::X).expect("not parallel");
        let curves = [
            (line(Vec3::new(1.0, 2.0, 3.0), Vec3::new(-4.0, 6.0, 2.0)).0, 0.5, 4.0),
            (Curve::Circle(Circle::new(tilted, 3.0)), 0.3, 4.1),
            (Curve::Ellipse(Ellipse::new(tilted, 5.0, 2.0)), -1.0, 2.5),
        ];
        for (curve, t0, t1) in &curves {
            let closed = area_vector_over(curve, *t0, *t1, 1e-10).expect("a closed form");
            let general = general_area_vector(curve, *t0, *t1, 1e-10).expect("a smooth integrand");
            assert!(closed.dist(general) < 1e-9, "{closed:?} against {general:?}");
        }
    }

    #[test]
    fn a_curve_without_a_closed_form_is_integrated() {
        // A line of a plane as a curve on that plane: the same points as the line in space, which has a closed form.
        let plane = Surface::Plane(Plane::new(frame_at(Vec3::new(0.0, 0.0, 2.0))));
        let on_plane = PCurve::Line2(Line2::new(Vec2::new(1.0, 1.0), Vec2::new(0.6, 0.8)));
        let lifted = Curve::Surface(Arc::new(SurfaceCurve::new(plane, on_plane)));
        assert!(lifted.area_vector(0.0, 5.0).is_none());
        let (straight, length) = line(Vec3::new(1.0, 1.0, 2.0), Vec3::new(4.0, 5.0, 2.0));
        let expected = straight.area_vector(0.0, length).expect("a closed form");
        let integrated = lifted.area_vector_over(0.0, 5.0, 1e-10).expect("a smooth integrand");
        assert!(integrated.dist(expected) < 1e-9, "{integrated:?} against {expected:?}");
    }

    #[test]
    fn a_loop_winds_once_around_what_lies_inside_it_in_its_direction() {
        let (sides, corners) = square();
        let pieces: Vec<PlanarPiece<'_>> = sides
            .iter()
            .map(|(curve, length)| PlanarPiece {
                curve,
                t0: 0.0,
                t1: *length,
                reversed: false,
            })
            .collect();
        let ring = PlanarLoop {
            pieces: &pieces,
            corners: &corners,
        };
        let inside = Vec3::new(1.0, 1.5, 1.0);
        assert_eq!(ring.winding(inside, Vec3::X, Vec3::Z, 20.0), Some(1));
        // Seen from the other side the same loop runs clockwise.
        assert_eq!(ring.winding(inside, Vec3::X, -Vec3::Z, 20.0), Some(-1));
        // Another ray in the plane decides the same.
        assert_eq!(ring.winding(inside, Vec3::Y, Vec3::Z, 20.0), Some(1));
        assert_eq!(ring.winding(Vec3::new(-3.0, 1.5, 1.0), Vec3::X, Vec3::Z, 20.0), Some(0));
        assert_eq!(ring.winding(Vec3::new(9.0, 1.5, 1.0), Vec3::X, Vec3::Z, 20.0), Some(0));
    }

    #[test]
    fn the_probes_of_a_loop_refine_its_pieces_depth_by_depth_without_repeating() {
        let (sides, corners) = square();
        let pieces: Vec<PlanarPiece<'_>> = sides
            .iter()
            .map(|(curve, length)| PlanarPiece {
                curve,
                t0: 0.0,
                t1: *length,
                reversed: false,
            })
            .collect();
        let ring = PlanarLoop {
            pieces: &pieces,
            corners: &corners,
        };
        let points: Vec<Vec3> = ring.probes().collect();
        // Per piece 2ᵏ⁻¹ points at depth k: 63 over the six depths.
        assert_eq!(points.len(), 4 * 63);
        // The middles of the four sides first.
        assert_eq!(points[0], Vec3::new(2.0, 0.0, 1.0));
        assert_eq!(points[3], Vec3::new(0.0, 2.0, 1.0));
        for (i, p) in points.iter().enumerate() {
            assert!(points[..i].iter().all(|q| !q.coincides(*p, 1e-12)), "no point twice");
        }
    }

    #[test]
    fn a_ray_through_a_corner_along_a_piece_or_touching_one_does_not_decide() {
        let (sides, corners) = square();
        let pieces: Vec<PlanarPiece<'_>> = sides
            .iter()
            .map(|(curve, length)| PlanarPiece {
                curve,
                t0: 0.0,
                t1: *length,
                reversed: false,
            })
            .collect();
        let ring = PlanarLoop {
            pieces: &pieces,
            corners: &corners,
        };
        // Through the corner (4, 4), and along the side y = 0.
        assert_eq!(ring.winding(Vec3::new(1.0, 4.0, 1.0), Vec3::X, Vec3::Z, 20.0), None);
        assert_eq!(ring.winding(Vec3::new(-2.0, 0.0, 1.0), Vec3::X, Vec3::Z, 20.0), None);
        // A circle touched by the ray at its top.
        let circle = Curve::Circle(Circle::new(frame_at(Vec3::ZERO), 2.0));
        let round = [PlanarPiece {
            curve: &circle,
            t0: 0.0,
            t1: TAU,
            reversed: false,
        }];
        let ring = PlanarLoop {
            pieces: &round,
            corners: &[],
        };
        assert_eq!(ring.winding(Vec3::new(-5.0, 2.0, 0.0), Vec3::X, Vec3::Z, 20.0), None);
        assert!((ring.signed_area(Vec3::Z, 1e-9).expect("a closed form") - 4.0 * PI).abs() < 1e-12);
    }
}
