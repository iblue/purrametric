//! The plane: S(u, v) = o + u·x + v·y, u and v arc lengths.

use std::cmp::Ordering;

use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Box3, Comparison, LINEAR_RESOLUTION, Mat3, Range, Transform, UpperBound, Vec2, Vec3,
    classify, compare_exact, compare_with_tolerance, sqrt,
};

use crate::analytic_box::{box3, plus3, segment, sweep3};
use crate::approximation::HigherDerivativeBounds;
use crate::bernstein::Patch;
use crate::curve::Curve;
use crate::derivatives::{FOURTH_DERIVATIVES, SurfaceDerivatives};
use crate::domain::{Domain, ParameterAxis};
use crate::eval::{AnalyticSurface, SurfaceEval};
use crate::frame::Frame;
use crate::line::{Line, farthest};
use crate::line2::Line2;
use crate::normal_cone::NormalCone;
use crate::pcurve::PCurve;
use crate::periodic::single_span;
use crate::singularity::Singularity;
use crate::surface::Surface;

/// The whole plane through the origin of `frame`, spanned by its x and y axes. The normal is z.
///
/// Invariant: those of [`Frame`], and the frame is right-handed: its z axis is the normal S_u × S_v = x × y.
/// Established by [`Plane::new`]. The image of a plane under a reflection keeps its parameters and turns its normal,
/// as the image of every surface does ([`SurfaceEval::transformed`]).
///
/// # Cost
/// 104 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Plane {
    frame: Frame,
}

impl Plane {
    /// The plane through the origin of `frame` spanned by its x and y axes, with them as its parameter axes. A mirrored
    /// frame is taken right-handed ([`Frame::right_handed`]): the same points at the same parameters.
    ///
    /// # Parameters
    /// - `frame`: the origin (u = v = 0) and the directions of u and v; its z axis is the normal, or the normal
    ///   turned around if the frame is mirrored.
    ///
    /// # Returns
    /// The plane, with a right-handed frame.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Plane, SurfaceEval};
    /// use pm_numerics::Vec3;
    ///
    /// let plane = Plane::new(Frame::new(Vec3::new(0.0, 0.0, 2.0), Vec3::Z, Vec3::X).expect("not parallel"));
    /// assert_eq!(plane.eval(3.0, 4.0), Vec3::new(3.0, 4.0, 2.0));
    /// assert_eq!(plane.normal(3.0, 4.0), plane.frame().z());
    /// ```
    pub fn new(frame: Frame) -> Plane {
        Plane {
            frame: frame.right_handed(),
        }
    }

    /// The frame: origin, the parameter axes x and y, the normal z = x × y.
    pub fn frame(&self) -> &Frame {
        &self.frame
    }

    /// The plane laid through `points`: its origin at the first point, its x axis towards the point farthest from it,
    /// its normal so that the point farthest from that line lies on the side of its y axis. Whether every point lies in
    /// it is the caller's to check ([`Plane::holds`]): the plane is laid through three of them.
    ///
    /// # Returns
    /// None where no point lies off the line by more than `tol` (or all lie within `tol` of the first): they span no
    /// plane, they are straight.
    ///
    /// # Preconditions
    /// `points` is not empty; `tol` is a length.
    ///
    /// # Cost
    /// Two passes over the points, no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Plane;
    /// use pm_numerics::Vec3;
    ///
    /// let points = [Vec3::ZERO, Vec3::new(4.0, 0.0, 0.0), Vec3::new(1.0, 2.0, 0.0)];
    /// let plane = Plane::through_points(&points, 1e-6).expect("three points off one line");
    /// assert_eq!(plane.frame().z(), Vec3::Z);
    /// assert!(Plane::through_points(&points[..2], 1e-6).is_none());
    /// ```
    pub fn through_points(points: &[Vec3], tol: f64) -> Option<Plane> {
        let line = Line::through_points(points, tol)?;
        let (origin, x) = (line.origin(), line.direction());
        let off = |p: Vec3| (p - origin).perpendicular_to(x).length();
        let (height, beside) = farthest(points, off);
        match compare_with_tolerance(height, 0.0, tol) {
            Comparison::Greater => Frame::new(origin, x.cross(beside - origin), x).map(Plane::new),
            Comparison::Less | Comparison::Within => None,
        }
    }

    /// The plane through `point` across the direction `along`, its x axis the part of `beside` that lies in it.
    ///
    /// # Parameters
    /// - `point`: the origin of the plane.
    /// - `along`: the direction of its normal, of any length, e.g. the tangent of a curve at the point.
    /// - `beside`: a direction that does not run along `along`, e.g. the normal of a surface the curve lies on.
    ///
    /// # Returns
    /// None where `along` is zero, or `beside` is zero or runs along it within the angular resolution
    /// ([`Frame::new`]).
    ///
    /// # Cost
    /// O(1), no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Plane;
    /// use pm_numerics::Vec3;
    ///
    /// let plane = Plane::across(Vec3::X, Vec3::Z * 3.0, Vec3::Y + Vec3::Z).expect("two directions");
    /// assert_eq!((plane.frame().origin(), plane.frame().z(), plane.frame().x()), (Vec3::X, Vec3::Z, Vec3::Y));
    /// assert!(Plane::across(Vec3::X, Vec3::ZERO, Vec3::Y).is_none());
    /// assert!(Plane::across(Vec3::X, Vec3::Z, Vec3::Z).is_none());
    /// ```
    pub fn across(point: Vec3, along: Vec3, beside: Vec3) -> Option<Plane> {
        Frame::new(point, along.normalized()?, beside).map(Plane::new)
    }

    /// The point where this plane and the planes `second` and `third` meet, with its lever: how far the point moves at
    /// most for each unit the three planes move along their normals.
    ///
    /// The point x lies on each plane, (x − oᵢ) · nᵢ = 0 with the origin oᵢ and the normal nᵢ of the plane: N · x = d
    /// with the normals as the rows of N and dᵢ = oᵢ · nᵢ, so x = N⁻¹ · d. Planes moved along their normals by the
    /// distances δ move the point by N⁻¹ · δ, by no more than |N⁻¹| · |δ| with the Frobenius norm |N⁻¹|: the lever.
    /// It is √3 for three planes at right angles and grows without bound as the three normals come to lie in one
    /// plane. Whoever compares the point takes the tolerance of the planes times the lever.
    ///
    /// # Returns
    /// The point and the lever. None where the three normals lie in one plane (two of the planes are parallel, or the
    /// three hold one direction), exactly or so nearly that the point or the lever is not finite: the planes meet in
    /// no point.
    ///
    /// # Cost
    /// O(1): the inverse of a 3 × 3 matrix.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Plane};
    /// use pm_numerics::Vec3;
    ///
    /// // The planes x = 2, y = 3 and z = 1 meet in (2, 3, 1); two planes z = const and a third meet nowhere.
    /// let plane = |origin: Vec3, normal: Vec3| {
    ///     Plane::new(Frame::new(origin, normal, normal.any_perpendicular()).expect("not parallel"))
    /// };
    /// let (wall, side, floor) = (
    ///     plane(Vec3::new(2.0, 0.0, 0.0), Vec3::X),
    ///     plane(Vec3::new(0.0, 3.0, 0.0), Vec3::Y),
    ///     plane(Vec3::new(0.0, 0.0, 1.0), Vec3::Z),
    /// );
    /// let (corner, lever) = wall.meeting_point(&side, &floor).expect("three planes across each other");
    /// assert!(corner.dist(Vec3::new(2.0, 3.0, 1.0)) < 1e-12);
    /// assert!((lever - 3.0_f64.sqrt()).abs() < 1e-12);
    /// let ceiling = plane(Vec3::new(0.0, 0.0, 5.0), Vec3::Z);
    /// assert!(wall.meeting_point(&floor, &ceiling).is_none());
    /// ```
    pub fn meeting_point(&self, second: &Plane, third: &Plane) -> Option<(Vec3, f64)> {
        let planes = [self, second, third];
        let normals = planes.map(|plane| plane.frame.z());
        let inverse = Mat3::from_rows(normals[0], normals[1], normals[2]).inverse()?;
        let at = planes.map(|plane| plane.frame.origin().dot(plane.frame.z()));
        let point = inverse * Vec3::new(at[0], at[1], at[2]);
        let lever = sqrt(inverse.values.iter().map(|entry| entry * entry).sum::<f64>());
        (point.is_finite() && lever.is_finite()).then_some((point, lever))
    }

    /// Whether `point` lies on the plane within `tol`: its distance from it is at most `tol`.
    ///
    /// # Cost
    /// O(1).
    pub fn holds(&self, point: Vec3, tol: f64) -> bool {
        match compare_with_tolerance((point - self.frame.origin()).dot(self.frame.z()).abs(), 0.0, tol) {
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        }
    }

    /// Which way the polygon `corners`, whose corners lie in the plane, runs around its normal: `Greater`
    /// counterclockwise, `Less` clockwise, and `Within` where it encloses no area that stands out of corners that may
    /// lie off by `tol`: an area of at most the tolerance along its whole length.
    ///
    /// # Cost
    /// O(corners), a square root per side.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Plane};
    /// use pm_numerics::{Comparison, Vec3};
    ///
    /// let ground = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"));
    /// let mut corners = [Vec3::ZERO, Vec3::X, Vec3::X + Vec3::Y];
    /// assert_eq!(ground.turn_of(&corners, 1e-9), Comparison::Greater);
    /// corners.reverse();
    /// assert_eq!(ground.turn_of(&corners, 1e-9), Comparison::Less);
    /// // Three corners on a line enclose nothing.
    /// assert_eq!(ground.turn_of(&[Vec3::ZERO, Vec3::X, Vec3::X * 2.0], 1e-9), Comparison::Within);
    /// ```
    pub fn turn_of(&self, corners: &[Vec3], tol: f64) -> Comparison {
        let next = corners.iter().cycle().skip(1);
        let around: f64 = corners.iter().zip(next).map(|(a, b)| a.dist(*b)).sum();
        classify(
            Vec3::area_vector(corners.iter().copied()).dot(self.frame().z()),
            tol * around,
        )
    }

    /// The signed distance s along `direction` from `point` to this plane: point + s · direction lies on it, s = (o −
    /// point) · z / (direction · z) with the origin o and the normal z.
    ///
    /// # Preconditions
    /// `direction` leaves the plane: direction · z ≠ 0.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Plane};
    /// use pm_numerics::Vec3;
    ///
    /// // The plane z = 2, reached from the origin along (0, 1, 1) after twice that vector.
    /// let plane = Plane::new(Frame::new(Vec3::new(0.0, 0.0, 2.0), Vec3::Z, Vec3::X).expect("not parallel"));
    /// assert_eq!(plane.distance_along(Vec3::ZERO, Vec3::new(0.0, 1.0, 1.0)), 2.0);
    /// ```
    pub fn distance_along(&self, point: Vec3, direction: Vec3) -> f64 {
        let across = direction.dot(self.frame.z());
        assert!(
            compare_exact(
                across,
                0.0,
                "the precondition that the direction leaves the plane, as given"
            ) != Ordering::Equal,
            "a plane is reached only along a direction that leaves it, got {direction:?} for the normal {:?}",
            self.frame.z()
        );
        (self.frame.origin() - point).dot(self.frame.z()) / across
    }

    /// See [`Surface::parameter_shift_onto`]: the offset of the origin from that of `other` along its x and y, where
    /// the axes agree ([`Frame::turn_onto`] gives no turn, within [`ANGULAR_RESOLUTION`]) and the origin lies in
    /// `other` within [`LINEAR_RESOLUTION`]. A plane turned within itself is the same point set, but its parameters
    /// turn, which no shift is.
    pub(crate) fn parameter_shift_onto(&self, other: &Plane) -> Option<Vec2> {
        let turn = self.frame.turn_onto(&other.frame)?;
        let offset = self.frame.origin() - other.frame.origin();
        let same = classify(turn, ANGULAR_RESOLUTION) == Comparison::Within
            && classify(offset.dot(other.frame.z()), LINEAR_RESOLUTION) == Comparison::Within;
        same.then_some(Vec2::new(offset.dot(other.frame.x()), offset.dot(other.frame.y())))
    }

    /// The projection of `line` onto this plane in its coordinates, with the parameter of the line: exact for a line
    /// in the plane, and for a line parallel to it within its height above the plane, because the projection is
    /// affine. A line within the tolerance of a plane but not within the linear resolution (an edge 1.07e-5 above a
    /// face, which the sum of the tolerances of an edge and a face takes as lying on it) needs its curve on the plane
    /// all the same.
    ///
    /// # Preconditions
    /// The line is not perpendicular to the plane.
    ///
    /// # Cost
    /// O(1).
    pub fn line_on_plane(&self, line: &Line) -> PCurve {
        let direction = self.frame.local_vector(line.direction()).xy();
        assert!(
            compare_exact(
                direction.length(),
                0.0,
                "the precondition that the line is not perpendicular, as given"
            ) == Ordering::Greater,
            "a line perpendicular to the plane has no curve on it: {line:?}"
        );
        PCurve::Line2(Line2::new(self.frame.local(line.origin()).xy(), direction))
    }
}

impl SurfaceEval for Plane {
    fn eval(&self, u: f64, v: f64) -> Vec3 {
        self.frame.origin() + self.frame.x() * u + self.frame.y() * v
    }

    /// S_u = x and S_v = y; every higher derivative is zero.
    fn derivatives(&self, u: f64, v: f64, order: usize) -> SurfaceDerivatives {
        let mut d = SurfaceDerivatives::new(order);
        d.set(0, 0, self.eval(u, v));
        if order >= 1 {
            d.set(1, 0, self.frame.x());
            d.set(0, 1, self.frame.y());
        }
        d
    }

    fn has_fourth_derivatives(&self) -> bool {
        true
    }

    /// Zero, as every derivative above the first.
    fn fourth_derivatives(&self, _u: f64, _v: f64) -> Option<[Vec3; FOURTH_DERIVATIVES]> {
        Some([Vec3::ZERO; FOURTH_DERIVATIVES])
    }

    fn normal(&self, _u: f64, _v: f64) -> Vec3 {
        self.frame.z()
    }

    fn periods(&self) -> (Option<f64>, Option<f64>) {
        (None, None)
    }

    /// Unbounded.
    fn domain(&self, within: Box2) -> Domain {
        Domain::unlimited(within)
    }

    /// The four corners, exact; also for an unbounded region.
    ///
    /// # Cost
    /// O(1).
    fn bounding_box(&self, region: Box2) -> Box3 {
        let along_u = segment(self.frame.origin(), self.frame.x(), region.min.x, region.max.x);
        box3(plus3(along_u, sweep3(self.frame.y(), region.min.y, region.max.y)))
    }

    /// Exact up to rounding: d · S = d · o + u (d · x) + v (d · y), also for an unbounded region.
    ///
    /// # Cost
    /// O(1).
    fn extent_along(&self, region: Box2, d: Vec3) -> (f64, f64) {
        let f = &self.frame;
        let [along_u] = segment([d.dot(f.origin())], [d.dot(f.x())], region.min.x, region.max.x);
        let [along_v] = segment([0.0], [d.dot(f.y())], region.min.y, region.max.y);
        along_u.plus(along_v).ends()
    }

    /// The normal with the opening 0, grown by the angular resolution.
    fn normal_cone(&self, _region: Box2) -> NormalCone {
        NormalCone::rounded(self.normal(0.0, 0.0), 0.0)
    }

    /// One span in each direction.
    /// None: the surface is regular everywhere by its definition.
    fn poles(&self) -> Vec<Singularity> {
        Vec::new()
    }

    /// None: a plane is regular and smooth everywhere and has no period.
    fn singularities(&self, _region: Box2) -> Vec<Singularity> {
        Vec::new()
    }

    fn spans(&self, region: Box2) -> (Vec<f64>, Vec<f64>) {
        (
            single_span(region.min.x, region.max.x),
            single_span(region.min.y, region.max.y),
        )
    }

    /// Constant: |S_u| and |S_v| are those of the frame.
    fn lengths_depend_on(&self) -> Option<ParameterAxis> {
        Some(ParameterAxis::V)
    }

    /// Every direction of a plane is one of curvature 0.
    fn has_principal_parameter_lines(&self, _region: Box2) -> bool {
        true
    }

    /// A single span in both directions.
    fn span_widths(&self, _u: f64, _v: f64) -> Vec2 {
        Vec2::new(f64::INFINITY, f64::INFINITY)
    }

    /// Lines along x and y.
    /// (|x|, |y|): S_u = x and S_v = y, unit vectors of the frame.
    fn derivative_bounds(&self, _region: Box2) -> Option<Vec2> {
        Some(Vec2::new(self.frame.x().length(), self.frame.y().length()))
    }

    /// Zero: S is linear in (u, v), every derivative of the second order and above vanishes, exactly. The searches take
    /// a plane by its exact surface, not by Taylor patches ([`Surface::has_taylor_patches`]); these bounds serve the
    /// proof of a curve on it.
    /// The bilinear patch over `region` with the points of the plane at its corners, o + x·u + y·v: the plane itself,
    /// which is affine. Each corner is computed on ranges, rounded outward, and stored as the middle of its ranges; the
    /// bound of the distance is the largest reach of those ranges from their middles.
    fn exact_piece(&self, region: Box2) -> Option<(Patch, UpperBound)> {
        let f = &self.frame;
        let mut patch = Patch::new(1, 1, region, false);
        let mut reach = UpperBound::ZERO;
        for (i, u) in [region.min.x, region.max.x].into_iter().enumerate() {
            for (j, v) in [region.min.y, region.max.y].into_iter().enumerate() {
                let along = |axis: Vec3, t: f64| Range::coordinates_of(axis).map(|c| c.times(Range::point(t)));
                let (o, du, dv) = (Range::coordinates_of(f.origin()), along(f.x(), u), along(f.y(), v));
                let corner: [Range; 3] = std::array::from_fn(|k| o[k].plus(du[k]).plus(dv[k]));
                let middle = Vec3::new(corner[0].middle(), corner[1].middle(), corner[2].middle());
                reach = reach.larger(Range::reach_of_coordinates(corner, middle));
                let at = patch.index(i, j);
                patch.points[at] = middle;
            }
        }
        Some((patch, reach))
    }

    fn higher_derivative_bounds(&self, _region: Box2) -> Option<HigherDerivativeBounds> {
        Some(HigherDerivativeBounds {
            third: [UpperBound::ZERO; 4],
            fourth: [UpperBound::ZERO; 5],
        })
    }

    fn parameter_line(&self, axis: ParameterAxis, at: f64) -> Option<Curve> {
        let f = &self.frame;
        Some(match axis {
            ParameterAxis::U => Curve::Line(Line::new(f.origin() + f.y() * at, f.x())),
            ParameterAxis::V => Curve::Line(Line::new(f.origin() + f.x() * at, f.y())),
        })
    }

    /// Both lengths in the plane.
    fn parameters_are_lengths(&self) -> [bool; 2] {
        [true, true]
    }

    /// The frame moved; both lengths grow with the factor of `t`.
    fn similar(&self, t: &Transform) -> Option<Surface> {
        Some(Surface::Plane(Plane::new(self.frame.transformed(t))))
    }
}

impl AnalyticSurface for Plane {
    const U_LINES_ARE_CIRCLES: bool = false;
    const V_LINES_ARE_CIRCLES: bool = false;

    fn is_implicit(&self) -> bool {
        true
    }

    /// The normal z, the gradient everywhere.
    fn gradient_cone(&self, _bounds: &Box3) -> NormalCone {
        NormalCone::rounded(self.normal(0.0, 0.0), 0.0)
    }

    /// h with (a, b, h) the local coordinates of `p`, gradient z. Smooth everywhere.
    fn signed_distance(&self, p: Vec3) -> (f64, Vec3) {
        (self.frame.local(p).z, self.frame.z())
    }

    /// (a, b), the local coordinates of `p`.
    fn uv_of(&self, p: Vec3, _near: Vec2) -> Vec2 {
        let l = self.frame.local(p);
        l.xy()
    }

    /// b, the local y of `p`.
    fn foot_on_u_line(&self, p: Vec3, _u: f64) -> f64 {
        self.frame.local(p).y
    }

    /// a, the local x of `p`.
    fn foot_on_v_line(&self, p: Vec3, _v: f64) -> f64 {
        self.frame.local(p).x
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The plane through `origin` with the unit normal `normal`.
    fn plane_at(origin: Vec3, normal: Vec3) -> Plane {
        Plane::new(Frame::new(origin, normal, normal.any_perpendicular()).expect("not parallel"))
    }

    #[test]
    fn a_plane_across_a_direction_holds_the_point_and_has_the_direction_as_its_normal() {
        let (point, along, beside) = (
            Vec3::new(1.0, -2.0, 3.0),
            Vec3::new(2.0, -1.0, 2.0),
            Vec3::new(0.0, 0.6, -0.8),
        );
        for length in [1.0, 1e-3, 1e3] {
            let plane = Plane::across(point, along * length, beside).expect("two directions");
            assert!(plane.holds(point, 0.0));
            let normal = along * (1.0 / 3.0);
            assert!(plane.frame().z().dist(normal) < 1e-15, "{:?}", plane.frame().z());
            // The x axis lies in the plane of both directions, on the side of `beside`.
            assert!(plane.frame().x().dot(along.cross(beside)).abs() < 1e-14 && plane.frame().x().dot(beside) > 0.0);
        }
        // Turned around, the normal is.
        let back = Plane::across(point, -along, beside).expect("two directions");
        assert!(back.frame().z().dist(along * (-1.0 / 3.0)) < 1e-15);
        // Without a direction there is none, neither for the normal nor for the x axis.
        assert!(Plane::across(point, Vec3::ZERO, beside).is_none());
        assert!(Plane::across(point, along, Vec3::ZERO).is_none());
        assert!(Plane::across(point, along, along * -2.0).is_none());
    }

    #[test]
    fn a_polygon_turns_around_the_normal_of_its_plane_or_encloses_nothing() {
        // A dart in a plane askew to the axes: its reflex corner does not change the sign of its area.
        let plane = plane_at(Vec3::new(3.0, -1.0, 2.0), Vec3::new(1.0, 2.0, -2.0) * (1.0 / 3.0));
        let at = |(u, v): (f64, f64)| plane.eval(u, v);
        let mut dart = [(0.0, 0.0), (4.0, -1.0), (1.0, 1.0), (-1.0, 4.0)].map(at);
        assert_eq!(plane.turn_of(&dart, 1e-6), Comparison::Greater);
        // Whichever corner comes first.
        dart.rotate_left(2);
        assert_eq!(plane.turn_of(&dart, 1e-6), Comparison::Greater);
        dart.reverse();
        assert_eq!(plane.turn_of(&dart, 1e-6), Comparison::Less);
        // Seen against the normal it turns the other way.
        let back = plane_at(plane.frame().origin(), -plane.frame().z());
        assert_eq!(back.turn_of(&dart, 1e-6), Comparison::Greater);
        // A strip of 10 by half the tolerance is a line, one of 10 by four times the tolerance is an area.
        let strip = |width: f64| [(0.0, 0.0), (10.0, 0.0), (10.0, width), (0.0, width)].map(at);
        assert_eq!(plane.turn_of(&strip(5e-7), 1e-6), Comparison::Within);
        assert_eq!(plane.turn_of(&strip(4e-6), 1e-6), Comparison::Greater);
        assert_eq!(plane.turn_of(&[], 1e-6), Comparison::Within);
    }

    #[test]
    fn three_planes_across_each_other_meet_in_the_point_that_lies_on_each() {
        // Three planes through (1, -2, 3) with normals that are neither at right angles nor of one hand: the point
        // lies on each, whatever the origins of the planes are, and the order of the planes does not change it.
        let through = Vec3::new(1.0, -2.0, 3.0);
        let normals = [
            Vec3::new(1.0, 2.0, 2.0) * (1.0 / 3.0),
            Vec3::new(2.0, -1.0, 2.0) * (1.0 / 3.0),
            Vec3::new(0.0, 0.6, -0.8),
        ];
        let planes = normals.map(|normal| plane_at(through + normal.any_perpendicular() * 7.0, normal));
        let (point, lever) = planes[0]
            .meeting_point(&planes[1], &planes[2])
            .expect("three planes across each other");
        assert!(point.dist(through) < 1e-12, "{point:?}");
        assert!(planes.iter().all(|plane| plane.holds(point, 1e-12)));
        let (again, same_lever) = planes[2]
            .meeting_point(&planes[0], &planes[1])
            .expect("the same planes");
        assert!(again.dist(point) < 1e-12 && (same_lever - lever).abs() < 1e-12);
        // Three planes at right angles are the special case with the lever √3.
        let square = [Vec3::X, Vec3::Y, Vec3::Z].map(|normal| plane_at(through, normal));
        let (corner, lever) = square[0].meeting_point(&square[1], &square[2]).expect("a corner");
        assert!(corner.dist(through) < 1e-12 && (lever - sqrt(3.0)).abs() < 1e-12);
    }

    #[test]
    fn the_lever_of_a_meeting_point_bounds_how_far_it_moves_with_its_planes() {
        // Two walls 10° apart and a floor: the point lies far along the wedge, and moving the planes by δ moves it by
        // up to the lever times |δ|, far more than |δ|.
        let (sin, cos) = pm_numerics::sin_cos(10.0_f64.to_radians());
        let normals = [Vec3::Y, Vec3::new(sin, -cos, 0.0), Vec3::Z];
        let planes = normals.map(|normal| plane_at(Vec3::ZERO, normal));
        let (point, lever) = planes[0].meeting_point(&planes[1], &planes[2]).expect("a point");
        assert!(point.dist(Vec3::ZERO) < 1e-12);
        assert!(lever > 5.0, "{lever}");
        let moved_by = [0.3, -0.2, 0.1];
        let moved = [0, 1, 2].map(|k| plane_at(normals[k] * moved_by[k], normals[k]));
        let (moved_point, _) = moved[0].meeting_point(&moved[1], &moved[2]).expect("a point");
        let step = sqrt(moved_by.iter().map(|d| d * d).sum::<f64>());
        let went = moved_point.dist(point);
        assert!(went > step && went <= lever * step, "{went} against {lever} · {step}");
    }

    #[test]
    fn planes_whose_normals_lie_in_one_plane_meet_in_no_point() {
        let floor = plane_at(Vec3::ZERO, Vec3::Z);
        let ceiling = plane_at(Vec3::new(0.0, 0.0, 5.0), Vec3::Z);
        let wall = plane_at(Vec3::ZERO, Vec3::X);
        assert!(floor.meeting_point(&ceiling, &wall).is_none());
        // Three walls of a shaft hold its axis.
        let third = plane_at(Vec3::new(4.0, 0.0, 0.0), Vec3::new(0.6, 0.8, 0.0));
        let back = plane_at(Vec3::new(0.0, 9.0, 0.0), Vec3::Y);
        assert!(wall.meeting_point(&back, &third).is_none());
    }

    #[test]
    fn a_plane_is_laid_through_points_that_span_one_and_holds_those_within_the_tolerance() {
        let points = [
            Vec3::new(1.0, 1.0, 5.0),
            Vec3::new(4.0, 1.0, 5.0),
            Vec3::new(2.0, 3.0, 5.0),
            Vec3::new(9.0, -2.0, 5.0),
        ];
        let plane = Plane::through_points(&points, 1e-9).expect("the points span the plane z = 5");
        assert_eq!(plane.frame().origin(), points[0]);
        assert!(plane.frame().z().dist(Vec3::Z) < 1e-12 || plane.frame().z().dist(-Vec3::Z) < 1e-12);
        assert!(points.iter().all(|&p| plane.holds(p, 1e-9)));
        assert!(plane.holds(Vec3::new(0.0, 0.0, 5.0 + 1e-10), 1e-9));
        assert!(!plane.holds(Vec3::new(0.0, 0.0, 5.0 + 1e-8), 1e-9));
        // Points on a line, or within the tolerance of one point, span no plane.
        let on_a_line = [Vec3::ZERO, Vec3::X, Vec3::new(2.0, 1e-12, 0.0)];
        assert!(Plane::through_points(&on_a_line, 1e-9).is_none());
        assert!(Plane::through_points(&[Vec3::ZERO, Vec3::new(1e-12, 0.0, 0.0)], 1e-9).is_none());
    }
    use crate::eval::{CurveEval, PCurveEval};
    use crate::test_support::*;

    fn plane() -> Plane {
        Plane::new(Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::new(0.2, -0.3, 1.0), Vec3::X).expect("not parallel"))
    }

    #[test]
    fn the_higher_derivatives_of_a_plane_vanish_and_it_takes_no_patches() {
        let p = plane();
        let r = Box2::new(Vec2::new(-3.0, 0.5), Vec2::new(4.0, 2.0));
        check_higher_derivative_bounds(&p, r);
        let b = p.higher_derivative_bounds(r).expect("bounds of a plane");
        assert!(b.third.iter().chain(&b.fourth).all(|x| *x == UpperBound::ZERO));
        // Having bounds does not make it take Taylor patches.
        assert!(Surface::Plane(p).approximate(r).is_none());
    }

    fn region() -> Box2 {
        Box2::new(Vec2::new(-2.0, 0.5), Vec2::new(1.0, 3.0))
    }

    #[test]
    fn a_line_in_the_plane_keeps_its_parameter_on_it() {
        let plane = plane();
        let f = plane.frame();
        let line = Line::new(f.origin() + f.x() * 2.0 + f.y(), (f.x() * 3.0 + f.y() * 4.0) * 0.2);
        let on_plane = plane.line_on_plane(&line);
        for t in [-1.0, 0.0, 2.5] {
            let uv = on_plane.eval(t);
            assert!(plane.eval(uv.x, uv.y).dist(line.eval(t)) <= 1e-12);
        }
    }

    #[test]
    fn a_line_above_the_plane_is_projected_with_its_parameter() {
        let plane = plane();
        let f = plane.frame();
        let height = 1.07e-5;
        let line = Line::new(f.origin() + f.y() + f.z() * height, f.x());
        let on_plane = plane.line_on_plane(&line);
        for t in [0.0, 3.0] {
            let uv = on_plane.eval(t);
            assert!(plane.eval(uv.x, uv.y).dist(line.eval(t) - f.z() * height) <= 1e-12);
        }
    }

    #[test]
    #[should_panic(expected = "has no curve on it")]
    fn a_line_perpendicular_to_the_plane_is_a_bug() {
        let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"));
        plane.line_on_plane(&Line::new(Vec3::ZERO, Vec3::Z));
    }

    #[test]
    fn derivatives_match_differences() {
        check_surface_derivatives(&plane(), 0.3, -0.7);
        check_fourth_derivatives(&plane(), 0.3, -0.7);
    }

    #[test]
    fn the_extent_along_a_direction_is_that_of_the_corners_also_where_the_region_is_unbounded() {
        let plane = plane();
        check_extent_along(&plane, Box2::new(Vec2::new(-1.0, 0.5), Vec2::new(2.5, 3.0)));
        let endless = Box2::new(Vec2::new(0.0, f64::NEG_INFINITY), Vec2::new(1.0, f64::INFINITY));
        let f = *plane.frame();
        let (lo, hi) = plane.extent_along(endless, f.x());
        let start = f.origin().dot(f.x());
        // The frame is perpendicular to rounding only, so the endless direction counts or not; along it, it does.
        assert!(lo <= start + 1e-12 && hi >= start + 1.0 - 1e-12, "{lo} {hi}");
        assert_eq!(plane.extent_along(endless, f.y()), (f64::NEG_INFINITY, f64::INFINITY));
    }

    #[test]
    fn box_and_cone_contain_the_region() {
        check_surface_bounds(&plane(), region());
        check_surface_box_is_tight(&plane(), region(), 1e-12);
    }

    #[test]
    fn an_unbounded_region_has_an_unbounded_box_without_nan() {
        let axis_aligned = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"));
        let b = axis_aligned.bounding_box(Box2::new(
            Vec2::new(f64::NEG_INFINITY, 0.0),
            Vec2::new(f64::INFINITY, 1.0),
        ));
        assert_eq!(b.min, Vec3::new(f64::NEG_INFINITY, 0.0, 0.0));
        assert_eq!(b.max, Vec3::new(f64::INFINITY, 1.0, 0.0));
    }

    #[test]
    fn transformed_keeps_the_parametrization() {
        check_surface_transform(&plane(), &motion(), 0.4, -1.2);
        check_surface_transform(&plane(), &reflection(), 0.4, -1.2);
    }

    #[test]
    fn signed_distance_and_uv_of_invert_eval() {
        check_analytic_inverse(&plane(), (0.7, -1.1, 0.25), Vec2::ZERO);
    }

    #[test]
    fn one_span_per_direction() {
        assert_eq!(plane().spans(region()), (vec![-2.0, 1.0], vec![0.5, 3.0]));
        assert_eq!(plane().periods(), (None, None));
        assert_eq!(plane().domain(region()), Domain::unlimited(region()));
    }

    #[test]
    fn the_derivative_bounds_are_those_of_the_unit_axes() {
        let b = check_surface_derivative_bounds(&plane(), region(), Vec2::new(exact_bound(), exact_bound()));
        assert!((b.x - 1.0).abs() < 1e-15 && (b.y - 1.0).abs() < 1e-15);
    }
}
