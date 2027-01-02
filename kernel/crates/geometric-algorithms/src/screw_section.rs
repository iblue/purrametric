//! Whether the turns of a surface that a screw carries meet each other: a sweep along a helix about its axis
//! ([`SweepMotion::screw`]), and an offset surface on one, e.g. the skin of a spring moved outward.
//!
//! The screw turns every point about the axis and moves it along it, by the rise c per radian. It keeps the distance r
//! of a point from the axis and g = h − c · φ, h its height along the axis and φ its angle about it. So the whole
//! surface is known by one curve, its section (r, g) as a function of u, and every place (u, v) of it lies on that
//! curve: two places are one point of space exactly where their r agree and their g differ by whole turns, 2π · |c|.
//! The surface meets itself where the section meets a copy of itself moved by whole turns, or crosses itself. Which v
//! the two places have follows from their heights, as the screw rises evenly along v.
//!
//! The distance of two points of the section is no less than that of the two places in space, as it is measured across
//! the axis and not across the turns, by at most the cosine of the lead: what meets within a tolerance in the section
//! does so in space.

use std::f64::consts::{PI, TAU};
use std::sync::Arc;

use pm_geometry::{Curve, CurveEval, Frame, NurbsCurve, Surface, SurfaceEval, SweepMotion, Winding, covers_period};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Comparison, SolveError, Transform, Vec2, Vec3, atan2, classify, compare_parameters,
    compare_with_tolerance, sin_cos,
};

use crate::curve_curve::{intersect_curve_in_plane, self_crossings};
use crate::result::{CurveIntersection, IntersectionError};

/// See [`crate::GeometricAlgorithmsSurface::screw_turns_meet`].
pub(crate) fn screw_turns_meet(surface: &Surface, region: Box2, tol: f64) -> Result<Option<bool>, IntersectionError> {
    let Some(section) = motion_of(surface)
        .and_then(SweepMotion::screw)
        .and_then(|screw| Section::of(surface, screw, region, tol))
    else {
        return Ok(None);
    };
    section.meets_itself(region.max.y - region.min.y, tol).map(Some)
}

/// The motion that carries a surface along itself: that of a sweep, and of the sweep an offset surface lies on, whose
/// normals the motion carries along.
fn motion_of(surface: &Surface) -> Option<&SweepMotion> {
    match surface {
        Surface::Sweep(sweep) => Some(sweep.motion()),
        Surface::Offset(offset) => motion_of(offset.base()),
        _ => None,
    }
}

/// The section of a surface that a screw carries, over a range of u.
///
/// Invariant: `curve` at u is (r, g, 0) of the points of the surface at u within [`pm_numerics::FIT_ACCURACY`].
/// Established by [`Section::of`].
struct Section<'s> {
    surface: &'s Surface,
    /// The parameter v of the places at which the heights are taken.
    at: f64,
    screw: Winding,
    curve: Curve,
    range: (f64, f64),
    /// Whether the range is a period of a closed section.
    closed: bool,
}

impl<'s> Section<'s> {
    /// The section of `surface` over the u of `region`. None where the surface comes within `tol` of the axis or
    /// reaches around it by half a turn from its start, where its angle has no continuous value, and where the curve is
    /// not fitted.
    ///
    /// # Cost
    /// The fit of a curve ([`NurbsCurve::fit`]), a point of the surface per place.
    fn of(surface: &'s Surface, screw: Winding, region: Box2, tol: f64) -> Option<Section<'s>> {
        let (from, to, at) = (region.min.x, region.max.x, region.min.y);
        let frame = Frame::new(screw.origin, screw.axis, screw.axis.any_perpendicular()).expect("a unit axis");
        let local = frame.to_world().inverse();
        let start = local.apply_point(surface.eval(from, at));
        let (sine, cosine) = sin_cos(atan2(start.y, start.x));
        let rise = screw.rise / screw.rate;
        let exact = |u: f64| {
            let p = local.apply_point(surface.eval(u, at));
            let (x, y) = (p.x * cosine + p.y * sine, p.y * cosine - p.x * sine);
            let (radius, angle) = (Vec2::new(x, y).length(), atan2(y, x));
            let is_off_axis = classify(radius, tol) == Comparison::Greater;
            let is_in_front = compare_with_tolerance(angle.abs(), PI, ANGULAR_RESOLUTION) == Comparison::Less;
            if is_off_axis && is_in_front {
                Ok(Vec3::new(radius, p.z - rise * angle, 0.0))
            } else {
                Err(SolveError::NotConverged)
            }
        };
        let (curve, _) = NurbsCurve::fit(surface.spans(region).0, exact, |_, fitted, exact| fitted.dist(exact)).ok()?;
        Some(Section {
            surface,
            at,
            screw,
            curve: Curve::Nurbs(Arc::new(curve)),
            range: (from, to),
            closed: surface
                .periods()
                .0
                .is_some_and(|period| covers_period(from, to, period)),
        })
    }

    /// Whether two places of the surface at most `length` apart in v are one point within `tol`.
    ///
    /// # Cost
    /// The intersection of the section with itself, and with a copy of itself per turn by which its extent along the
    /// axis exceeds the distance of the turns: none where that is less.
    fn meets_itself(&self, length: f64, tol: f64) -> Result<bool, IntersectionError> {
        let (t0, t1) = self.range;
        let crossings = self_crossings(&self.curve, self.range, self.closed, tol, Some(Vec3::Z))?;
        if self.any_within(&crossings, length) {
            return Ok(true);
        }
        let turn = (TAU * self.screw.rise / self.screw.rate).abs();
        if classify(turn, tol) != Comparison::Greater {
            // The turns lie on each other, if there is more than one.
            let parameter = (TAU / self.screw.rate).abs();
            return Ok(compare_parameters(parameter, length) != Comparison::Greater);
        }
        let extent = self.curve.bounding_box(t0, t1);
        let mut up = turn;
        while compare_with_tolerance(up, extent.max.y - extent.min.y, tol) != Comparison::Greater {
            let moved = self.curve.transformed(&Transform::from_translation(Vec3::Y * up));
            let met = intersect_curve_in_plane(&self.curve, &moved, self.range, self.range, tol, Vec3::Z)?;
            if self.any_within(&met, length) {
                return Ok(true);
            }
            up += turn;
        }
        Ok(false)
    }

    /// Whether one of the meetings is one of two places of the surface at most `length` apart in v.
    fn any_within(&self, met: &CurveIntersection, length: f64) -> bool {
        let ends = met.overlaps.iter().flat_map(|o| [(o.t0, o.s0), (o.t1, o.s1)]);
        met.points
            .iter()
            .map(|p| (p.t, p.s))
            .chain(ends)
            .any(|(t, s)| compare_parameters(self.apart(t, s), length) != Comparison::Greater)
    }

    /// How far apart in v the places at the u `t` and `s` of the section are where they meet: by what their heights
    /// differ over the rise of the screw.
    fn apart(&self, t: f64, s: f64) -> f64 {
        let height = |u: f64| self.surface.eval(u, self.at).dot(self.screw.axis);
        ((height(t) - height(s)) / self.screw.rise).abs()
    }
}

#[cfg(test)]
mod tests {
    use pm_geometry::{Circle, Line, OffsetSurface, SurfaceCurve, SweepSurface, Twist};

    use super::*;
    use crate::GeometricAlgorithmsSurface;

    const TOL: f64 = 1e-5;

    /// The pitch of the helix of [`carried`].
    const PITCH: f64 = 24.0;

    /// The sweep of `profile` by the screw along three turns of a helix of the radius 30 and [`PITCH`] about z, which
    /// starts at (30, 0, 0) at the parameter 0 and ends at 1.
    fn carried(profile: Curve) -> Surface {
        let axis = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let helix = SurfaceCurve::helix(&axis, 30.0, 3.0 * PITCH, 3.0, false, 0.0);
        let helix = Curve::Surface(Arc::new(helix));
        Surface::Sweep(Arc::new(SweepSurface::new(
            profile,
            helix,
            Vec3::Z,
            0.0,
            Twist::Rate(0.0),
        )))
    }

    /// A circle of the radius `radius` about the start of the helix, in the plane through the axis.
    fn wire(radius: f64) -> Curve {
        let frame = Frame::new(Vec3::X * 30.0, Vec3::Y, Vec3::X).expect("not parallel");
        Curve::Circle(Circle::new(frame, radius))
    }

    fn offset(base: Surface, distance: f64) -> Surface {
        Surface::Offset(Arc::new(
            OffsetSurface::on(base, distance).expect("a sweep carries an offset"),
        ))
    }

    fn region(to: f64) -> Box2 {
        Box2::new(Vec2::ZERO, Vec2::new(TAU, to))
    }

    #[test]
    fn a_wire_in_a_plane_through_the_axis_meets_the_next_turn_from_half_the_pitch_on() {
        for (radius, meets) in [(5.0, false), (11.99, false), (12.0, true), (12.01, true), (20.0, true)] {
            let found = carried(wire(radius)).screw_turns_meet(region(1.0), TOL);
            assert_eq!(found, Ok(Some(meets)), "{radius}");
        }
    }

    #[test]
    fn an_offset_of_an_oblique_wire_meets_itself_where_its_points_do() {
        // The distance of a turn from the next, sampled on both: at most a step of the samples more than it is.
        let gap = |surface: &Surface| {
            let steps = 120;
            let at = |i: usize, v: f64| surface.eval(TAU * i as f64 / steps as f64, v);
            let mut least = f64::INFINITY;
            for i in 0..steps {
                let p = at(i, 0.0);
                for j in 0..steps {
                    for k in 0..40 {
                        least = least.min(p.dist(at(j, 1.0 / 3.0 + (k as f64 - 20.0) / 1000.0)));
                    }
                }
            }
            least
        };
        for (distance, meets) in [(3.0, false), (6.0, false), (8.0, true), (9.0, true)] {
            let surface = offset(carried(wire(5.0)), distance);
            assert_eq!(
                surface.screw_turns_meet(region(1.0), TOL),
                Ok(Some(meets)),
                "{distance}"
            );
            if !meets {
                assert!(gap(&surface) > 1.0, "{distance}: {}", gap(&surface));
            }
        }
    }

    #[test]
    fn less_than_a_turn_meets_nothing() {
        let surface = offset(carried(wire(5.0)), 9.0);
        assert_eq!(surface.screw_turns_meet(region(0.3), TOL), Ok(Some(false)));
        assert_eq!(surface.screw_turns_meet(region(0.4), TOL), Ok(Some(true)));
    }

    #[test]
    fn a_strip_along_the_axis_meets_the_next_turn_where_it_is_as_long_as_the_pitch() {
        // An inclined strip passes beside its next turn; one bent outward by a tenth of a millimetre, whose ends lie at
        // one distance from the axis, crosses it.
        for (length, meets) in [(23.9, false), (30.0, true)] {
            let (sine, cosine) = sin_cos(0.3);
            let inclined = Curve::Line(Line::new(Vec3::X * 33.0, Vec3::new(sine, 0.0, cosine)));
            let strip = Box2::new(Vec2::ZERO, Vec2::new(length, 1.0));
            assert_eq!(
                carried(inclined).screw_turns_meet(strip, TOL),
                Ok(Some(false)),
                "{length}: inclined"
            );
            let along = Curve::Circle(Circle::new(
                Frame::new(Vec3::new(1030.0, 0.0, 0.0), Vec3::Y, -Vec3::X).expect("not parallel"),
                1000.0,
            ));
            let half = length / 2000.0;
            let strip = Box2::new(Vec2::new(-half, 0.0), Vec2::new(half, 1.0));
            assert_eq!(
                carried(along).screw_turns_meet(strip, TOL),
                Ok(Some(meets)),
                "{length}: bent"
            );
        }
    }

    #[test]
    fn what_no_screw_carries_and_what_reaches_the_axis_is_not_asked() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let along_a_line = Surface::Sweep(Arc::new(SweepSurface::new(
            Curve::Circle(Circle::new(frame, 2.0)),
            Curve::Line(Line::new(Vec3::ZERO, Vec3::Z)),
            Vec3::X,
            0.0,
            Twist::Rate(0.0),
        )));
        assert_eq!(along_a_line.screw_turns_meet(region(1.0), TOL), Ok(None));
        assert_eq!(carried(wire(40.0)).screw_turns_meet(region(1.0), TOL), Ok(None));
    }
}
