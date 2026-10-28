//! The intersection of a curve with a surface: points where the curve pierces or touches the surface and sections
//! where it lies on it, decided with a tolerance.
//!
//! Closed forms: a line or a conic against a plane (the height of the curve is linear or a sinusoid of its
//! parameter), a line against a cylinder (a quadratic), and a curve against a cylinder or an extrusion when it lies in
//! a plane perpendicular to their direction, or is a line along it: then the curve meets the cross section of the
//! surface in that plane, a curve × curve problem. The closed forms decide by depth as the closed forms of two curves:
//! a curve that cuts the surface less deeply than the tolerance touches it once where it comes closest, deeper it
//! pierces it. Every other pair by the general way: the signed distance of the curve from the surface at the start
//! values of the curve, made denser where the normal at the foot turns ([`FOOT_TURN`]); a sign change is a piercing point (the root refined by the safeguarded root search); an
//! extremum of the signed distance towards the surface between two start values of the same sign is a touch where it
//! lies within the tolerance and two piercings, one on each side of it, where it lies beyond the surface (so that two
//! piercings closer together than the start values are not lost); and points between which the curve stays within
//! the tolerance are joined into one touch. The closed forms are optimizations that give the same within the
//! tolerance and are tested against the general way.
//!
//! **Sections** have their curve in the parameter plane exactly where a closed form has it: a curve in a plane on the
//! plane, a line along a cylinder or an extrusion as a line of constant u, the cross section itself as a line of
//! constant v. A section the general way finds would need a curve fitted in the parameter plane, which the geometry
//! does not have yet; the intersection then fails with [`IntersectionError::Unsupported`].
//!
//! Deviation: points whose foot lies outside the parameter range `uv` are dropped, but sections are not clipped to
//! it. Their curve in the parameter plane is exact over the whole section, and every caller trims them with the loops
//! of its face anyway; clipping a circle in the parameter plane to a rectangle would be a second trimming.

use std::f64::consts::{PI, TAU};

use pm_geometry::{
    Circle, Curve, CurveEval, Cylinder, ExtrusionSurface, Frame, Line, Line2, PCurve, Plane, Surface, SurfaceEval,
    representative_from, representative_in,
};
use pm_numerics::{Box2, LINEAR_RESOLUTION, MODEL_EXTENT, Roots, Transform, Vec2, Vec3, acos, is_finite_range, sqrt};

use crate::create::in_plane;
use crate::curve_curve::PROBE_GROWTH;
use crate::curve_distance::{is_longer_than, project, samples};
use crate::plane_crossing::{Height, is_parallel};
use crate::surface_distance;
use crate::{
    CONTACT_PROBE_FACTOR, Contact, CurveSurfaceIntersection, CurveSurfacePoint, CurveSurfaceSection,
    GeometricAlgorithmsCurve, IntersectionError, PROJECTION_TARGET,
};

/// See [`crate::GeometricAlgorithmsCurve::intersect_surface`]. Every pair of types written out.
pub(crate) fn intersect_surface(
    curve: &Curve,
    surface: &Surface,
    t0: f64,
    t1: f64,
    uv: Box2,
    tol: f64,
) -> Result<CurveSurfaceIntersection, IntersectionError> {
    assert!(
        is_finite_range(t0, t1),
        "an intersection of a curve with a surface needs a finite range, got [{t0}, {t1}]"
    );
    assert!(
        !uv.is_empty(),
        "an intersection with a surface needs a parameter range, got the empty box"
    );
    assert!(tol > 0.0, "a tolerance is positive, got {tol}");
    let job = Job {
        curve,
        surface,
        t0,
        t1,
        uv,
        tol,
    };
    match (curve, surface) {
        (Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_), Surface::Plane(plane)) => job.plane(plane),
        (Curve::Line(line), Surface::Cylinder(cylinder)) => job.line_cylinder(line, cylinder),
        (Curve::Circle(_) | Curve::Ellipse(_), Surface::Cylinder(cylinder)) => job.conic_cylinder(cylinder),
        (Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_), Surface::Extrusion(extrusion)) => {
            job.extrusion(extrusion)
        }
        (
            Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_),
            Surface::Cone(_) | Surface::Sphere(_) | Surface::Torus(_) | Surface::Nurbs(_),
        )
        | (Curve::Nurbs(_) | Curve::Intersection(_) | Curve::Surface(_), _) => job.general(),
    }
}

/// The largest angle between the normals at the feet of two neighbouring start values of the general way (see
/// [`Job::start_values`]). An eighth of a turn: an extremum of the signed distance is where the normal at the foot is
/// perpendicular to the curve, and two of them between neighbours need the normal to turn across the curve and back,
/// while within an eighth of a turn the tangent of a span of the curve itself turns little ([`crate::DISTANCE_SAMPLES`] start
/// values on a quarter of a circle). Depends on nothing else.
const FOOT_TURN: f64 = PI / 4.0;

/// A curve over its range against a surface over its range, with the tolerance.
#[derive(Clone, Copy)]
struct Job<'g> {
    curve: &'g Curve,
    surface: &'g Surface,
    t0: f64,
    t1: f64,
    uv: Box2,
    tol: f64,
}

/// The signed distance of the curve at t from the surface (positive on the side of its normal) with its foot, and
/// the derivatives the root searches need.
#[derive(Clone, Copy, Debug)]
struct Probe {
    signed: f64,
    /// d(signed)/dt = n · C′: exact, because C − S is parallel to n at the foot and the change of n is perpendicular
    /// to n.
    rate: f64,
    /// d(rate)/dt without the turn of the normal, n · C″: a usable slope for the safeguarded search of an extremum of
    /// the signed distance, which needs no more.
    bend: f64,
    /// The normal of the surface at the foot.
    normal: Vec3,
}

impl Job<'_> {
    /// The signed distance at t.
    fn probe(&self, t: f64) -> Probe {
        let d = self.curve.derivatives(t, 2);
        let (uv, distance) = surface_distance::project(self.surface, d.at(0), self.uv);
        let foot = self.surface.eval(uv.x, uv.y);
        let normal = self.surface.normal(uv.x, uv.y);
        let offset = d.at(0) - foot;
        Probe {
            signed: if offset.dot(normal) < 0.0 { -distance } else { distance },
            rate: normal.dot(d.at(1)),
            bend: normal.dot(d.at(2)),
            normal,
        }
    }

    /// The start values of the general way and their probes: those of the curve ([`samples`]), with the gap between
    /// two neighbours halved while the normals at their feet differ by more than [`FOOT_TURN`] and the curve between
    /// them is longer than the tolerance.
    ///
    /// The start values of the curve know nothing of the surface: a line through a torus dips into its tube and rises
    /// to the middle of its hole between two of them, two extrema of the signed distance whose rates at the start
    /// values have the same sign, and both piercings would be lost. Between two extrema the normal at the foot turns
    /// across the curve and back; with gaps across which it turns by at most [`FOOT_TURN`] every extremum lies alone
    /// between its neighbours. Where the foot jumps (the curve crosses a point with two feet, e.g. the axis of a
    /// torus) the normal turns at once, and the halving stops at the tolerance.
    ///
    /// # Cost
    /// [`samples`] probes, and two more per halving: about log₂(gap / tolerance) where the foot jumps.
    fn start_values(&self) -> (Vec<f64>, Vec<Probe>) {
        let base = samples(self.curve, self.t0, self.t1);
        let mut ts = vec![base[0]];
        let mut probes = vec![self.probe(base[0])];
        for &b in &base[1..] {
            let mut pending = vec![(b, self.probe(b))];
            while let Some(&(t, p)) = pending.last() {
                let (s, q) = (ts[ts.len() - 1], probes[probes.len() - 1]);
                if q.normal.angle(p.normal) > FOOT_TURN && is_longer_than(self.curve, s, t, self.tol) {
                    let m = (s + t) / 2.0;
                    pending.push((m, self.probe(m)));
                } else {
                    pending.pop();
                    ts.push(t);
                    probes.push(p);
                }
            }
        }
        (ts, probes)
    }

    /// The size of the piece of the curve: the diagonal of its box.
    fn size(&self) -> f64 {
        self.curve.bounding_box(self.t0, self.t1).diagonal()
    }

    /// The point at t with `contact` if t lies in the range and the foot of the point inside `uv`, within the
    /// tolerance of the surface.
    fn located(&self, t: f64, contact: Contact) -> Option<CurveSurfacePoint> {
        let t = representative_in(t, self.t0, self.t1, self.curve.period())?;
        let position = self.curve.eval(t);
        let (uv, distance) = surface_distance::project(self.surface, position, self.uv);
        (distance <= self.tol + PROJECTION_TARGET).then_some(CurveSurfacePoint {
            t,
            uv,
            position,
            contact,
        })
    }

    /// The point at t with (u, v) given by a closed form, if t, moved by periods, lies in the range and (u, v), moved
    /// by periods, in `uv`.
    fn lifted(&self, t: f64, uv: Vec2, contact: Contact) -> Option<CurveSurfacePoint> {
        let t = representative_in(t, self.t0, self.t1, self.curve.period())?;
        let (pu, pv) = self.surface.periods();
        let u = representative_in(uv.x, self.uv.min.x, self.uv.max.x, pu)?;
        let v = representative_in(uv.y, self.uv.min.y, self.uv.max.y, pv)?;
        Some(CurveSurfacePoint {
            t,
            uv: Vec2::new(u, v),
            position: self.curve.eval(t),
            contact,
        })
    }

    /// Drops the points in a section (its ends included), sorts by t and keeps of points within the tolerance of each
    /// other the first.
    fn finish(
        &self,
        mut points: Vec<CurveSurfacePoint>,
        mut sections: Vec<CurveSurfaceSection>,
    ) -> CurveSurfaceIntersection {
        sections.sort_by(|x, y| x.t0.total_cmp(&y.t0));
        points.retain(|p| !sections.iter().any(|s| s.t0 <= p.t && p.t <= s.t1));
        points.sort_by(|x, y| x.t.total_cmp(&y.t));
        let mut kept: Vec<CurveSurfacePoint> = Vec::with_capacity(points.len());
        for p in points {
            if kept.iter().all(|k| k.position.dist(p.position) > self.tol) {
                kept.push(p);
            }
        }
        CurveSurfaceIntersection { points: kept, sections }
    }

    /// The whole range as a section with `pcurve` and the largest distance `deviation`.
    fn whole(&self, pcurve: PCurve, deviation: f64) -> CurveSurfaceSection {
        CurveSurfaceSection {
            t0: self.t0,
            t1: self.t1,
            pcurve,
            deviation: deviation.max(LINEAR_RESOLUTION),
        }
    }

    /// A line or a conic against a plane, by the height of the curve above it. Parallel by the rule for directions:
    /// the whole range a section if the height stays within the tolerance (with the curve on the plane exactly, which
    /// needs the curve in the plane within the resolutions), a touch where it comes closest if only that is within,
    /// otherwise nothing. A line otherwise pierces once. A conic h₀ + R·cos(t − φ) reaches the plane by the depth
    /// R − |h₀|: two piercing points where it is above the tolerance, a touch at the extremum nearer to the plane
    /// where its size is within it.
    fn plane(&self, plane: &Plane) -> Result<CurveSurfaceIntersection, IntersectionError> {
        let frame = plane.frame();
        let height = Height::of(self.curve, frame).expect("a line or a conic has its height in closed form");
        let mut candidates: Vec<(f64, Contact)> = Vec::new();
        if is_parallel(self.curve, frame, self.size(), self.tol) {
            let (highest, lowest) = self.extreme_heights(&height);
            if highest <= self.tol {
                let pcurve = in_plane(self.curve, plane).ok_or_else(|| self.unsupported())?;
                return Ok(self.finish(Vec::new(), vec![self.whole(pcurve, highest)]));
            }
            if lowest.1 <= self.tol {
                candidates.push((lowest.0, Contact::Tangential));
            }
        } else {
            match height {
                Height::Linear { h0, rate } => candidates.push((-h0 / rate, Contact::Transversal)),
                Height::Sinusoid { h0, amplitude, phase } => {
                    let depth = amplitude - h0.abs();
                    if depth.abs() <= self.tol {
                        let nearest = if h0 <= 0.0 { phase } else { phase + PI };
                        candidates.push((nearest, Contact::Tangential));
                    } else if depth > 0.0 {
                        let spread = acos(-h0 / amplitude);
                        candidates.push((phase - spread, Contact::Transversal));
                        candidates.push((phase + spread, Contact::Transversal));
                    }
                }
            }
        }
        let points = candidates
            .into_iter()
            .filter_map(|(t, contact)| self.located(t, contact))
            .collect();
        Ok(self.finish(points, Vec::new()))
    }

    /// The largest absolute height over the range, and where the absolute height is smallest (t, |h|): at the ends,
    /// and for a sinusoid also at its extremes and roots inside the range.
    fn extreme_heights(&self, height: &Height) -> (f64, (f64, f64)) {
        let mut candidates = vec![self.t0, self.t1];
        if let Height::Sinusoid { h0, amplitude, phase } = *height {
            candidates.push(phase);
            candidates.push(phase + PI);
            if amplitude > 0.0 && (h0 / amplitude).abs() <= 1.0 {
                let spread = acos(-h0 / amplitude);
                candidates.push(phase - spread);
                candidates.push(phase + spread);
            }
        }
        let inside: Vec<f64> = candidates
            .into_iter()
            .filter_map(|t| representative_in(t, self.t0, self.t1, self.curve.period()))
            .collect();
        let highest = inside.iter().map(|&t| height.at(t).abs()).fold(0.0, f64::max);
        let lowest = inside
            .iter()
            .map(|&t| (t, height.at(t).abs()))
            .fold((self.t0, f64::INFINITY), |a, b| if b.1 < a.1 { b } else { a });
        (highest, lowest)
    }

    /// A line against a cylinder. Along the axis by the rule for directions: a section on the line of constant u
    /// where its distance from the axis stays within the tolerance of the radius, otherwise nothing. Otherwise with
    /// ρ the smallest distance of the line from the axis, the depth r − ρ decides as for a conic and a plane; the
    /// crossings lie symmetric about the closest point.
    fn line_cylinder(&self, line: &Line, cylinder: &Cylinder) -> Result<CurveSurfaceIntersection, IntersectionError> {
        let f = cylinder.frame();
        let r = cylinder.radius();
        let o = f.local(line.origin());
        let d = f.local_vector(line.direction());
        let (o2, d2) = (o.xy(), d.xy());
        if d2.length() * self.size() <= self.tol {
            let ends = [self.t0, self.t1].map(|t| ((o2 + d2 * t).length() - r).abs());
            let deviation = ends[0].max(ends[1]);
            if deviation > self.tol {
                return Ok(CurveSurfaceIntersection::default());
            }
            let middle = o2 + d2 * ((self.t0 + self.t1) / 2.0);
            let u = self.u_in_range(middle.azimuth());
            let pcurve = PCurve::Line2(Line2::new(Vec2::new(u, o.z), Vec2::new(0.0, d.z)));
            return Ok(self.finish(Vec::new(), vec![self.whole(pcurve, deviation)]));
        }
        let a = d2.dot(d2);
        let closest = -o2.dot(d2) / a;
        let rho = (o2 + d2 * closest).length();
        let depth = r - rho;
        let candidates: Vec<(f64, Contact)> = if depth < -self.tol {
            Vec::new()
        } else if depth <= self.tol {
            vec![(closest, Contact::Tangential)]
        } else {
            let half = sqrt(r * r - rho * rho) / sqrt(a);
            vec![
                (closest - half, Contact::Transversal),
                (closest + half, Contact::Transversal),
            ]
        };
        let points = candidates
            .into_iter()
            .filter_map(|(t, contact)| {
                let l = o + d * t;
                self.lifted(t, Vec2::new(l.azimuth(), l.z), contact)
            })
            .collect();
        Ok(self.finish(points, Vec::new()))
    }

    /// A circle or an ellipse against a cylinder: in a plane perpendicular to the axis (rule for directions) against
    /// the circle the cylinder cuts out of that plane, at the height v of the plane; otherwise the general way.
    fn conic_cylinder(&self, cylinder: &Cylinder) -> Result<CurveSurfaceIntersection, IntersectionError> {
        let f = cylinder.frame();
        let Some(plane) = conic_frame(self.curve) else {
            return self.general();
        };
        if !plane.z().is_parallel_within(f.z(), self.size(), self.tol) {
            return self.general();
        }
        let v = f.local(plane.origin()).z;
        let section = Circle::new(
            Frame::from_axes(f.origin() + f.z() * v, f.x(), f.y(), f.z()),
            cylinder.radius(),
        );
        let (s0, s1) = self.u_range(Some(TAU));
        self.cross_section(&Curve::Circle(section), s0, s1, v)
    }

    /// A curve against an extrusion whose profile lies in a plane perpendicular to its direction (as every extrusion
    /// of a sketch does): a line along the direction by the foot of the line in the plane of the profile; a curve in a
    /// plane perpendicular to the direction against the profile moved into that plane. Every other position by the
    /// general way.
    fn extrusion(&self, extrusion: &ExtrusionSurface) -> Result<CurveSurfaceIntersection, IntersectionError> {
        let d = extrusion.direction();
        let profile = extrusion.profile();
        let size = self.size();
        let profile_size = profile.bounding_box(self.uv.min.x, self.uv.max.x).diagonal();
        let perpendicular = |c: &Curve, size: f64| match c {
            Curve::Line(l) => l.direction().is_perpendicular_within(d, size, self.tol),
            Curve::Circle(_) | Curve::Ellipse(_) => {
                conic_frame(c).is_some_and(|f| f.z().is_parallel_within(d, size, self.tol))
            }
            Curve::Nurbs(_) | Curve::Intersection(_) | Curve::Surface(_) => false,
        };
        if !self.uv.min.x.is_finite() || !self.uv.max.x.is_finite() || !perpendicular(profile, profile_size) {
            return self.general();
        }
        let base = profile.eval(self.uv.min.x);
        if let Curve::Line(line) = self.curve
            && line.direction().is_parallel_within(d, size, self.tol)
        {
            return Ok(self.along_extrusion(line, profile, d, base));
        }
        if !perpendicular(self.curve, size) {
            return self.general();
        }
        let v = (self.curve.eval(self.t0) - base).dot(d);
        let section = profile.transformed(&Transform::from_translation(d * v));
        self.cross_section(&section, self.uv.min.x, self.uv.max.x, v)
    }

    /// A line along the direction of an extrusion: a section on the line of constant u through the foot of the line on
    /// the profile, if both ends lie within the tolerance of it; otherwise nothing.
    fn along_extrusion(&self, line: &Line, profile: &Curve, d: Vec3, base: Vec3) -> CurveSurfaceIntersection {
        let foot = |t: f64| {
            let p = line.eval(t);
            let q = p - d * (p - base).dot(d);
            project(profile, q, self.uv.min.x, self.uv.max.x)
        };
        let (start, end) = (foot(self.t0), foot(self.t1));
        let deviation = start.1.max(end.1);
        if deviation > self.tol {
            return CurveSurfaceIntersection::default();
        }
        let u = start.0;
        let v0 = (line.origin() - profile.eval(u)).dot(d);
        let pcurve = PCurve::Line2(Line2::new(Vec2::new(u, v0), Vec2::new(0.0, line.direction().dot(d))));
        self.finish(Vec::new(), vec![self.whole(pcurve, deviation)])
    }

    /// The curve against `section`, the cross section of the surface at the height `v` over [s0, s1], whose parameter
    /// is u: every point (t, s) lies at (s, v), every overlap of curves of the same type (whose parameters then differ
    /// by s = ±t + c) is a section on the line of constant v. An overlap of curves of different types would need a
    /// fitted curve in the parameter plane: [`IntersectionError::Unsupported`].
    fn cross_section(
        &self,
        section: &Curve,
        s0: f64,
        s1: f64,
        v: f64,
    ) -> Result<CurveSurfaceIntersection, IntersectionError> {
        let x = self
            .curve
            .intersect_curve(section, self.t0, self.t1, s0, s1, self.tol)?;
        let points = x
            .points
            .iter()
            .filter_map(|p| self.lifted(p.t, Vec2::new(p.s, v), p.contact))
            .collect();
        let mut sections = Vec::with_capacity(x.overlaps.len());
        for o in &x.overlaps {
            if std::mem::discriminant(self.curve) != std::mem::discriminant(section) {
                return Err(IntersectionError::Unsupported(self.curve.eval((o.t0 + o.t1) / 2.0)));
            }
            let rate = if o.same_direction { 1.0 } else { -1.0 };
            let pcurve = PCurve::Line2(Line2::new(Vec2::new(o.s0 - rate * o.t0, v), Vec2::new(rate, 0.0)));
            sections.push(CurveSurfaceSection {
                t0: o.t0,
                t1: o.t1,
                pcurve,
                deviation: o.deviation.max(LINEAR_RESOLUTION),
            });
        }
        Ok(self.finish(points, sections))
    }

    /// The range of u to search: the range of `uv` if it is finite, otherwise one period from 0.
    fn u_range(&self, period: Option<f64>) -> (f64, f64) {
        match period {
            Some(p) if !(self.uv.min.x.is_finite() && self.uv.max.x.is_finite()) => (0.0, p),
            _ => (self.uv.min.x, self.uv.max.x),
        }
    }

    /// An angle u moved by periods into the range of `uv` if a representative lies there, otherwise unchanged.
    fn u_in_range(&self, u: f64) -> f64 {
        if self.uv.min.x.is_finite() {
            representative_in(u, self.uv.min.x, self.uv.max.x, Some(TAU))
                .unwrap_or_else(|| representative_from(u, self.uv.min.x, TAU))
        } else {
            u
        }
    }

    /// The failure of a section that needs a fitted curve in the parameter plane, at the middle of the range.
    fn unsupported(&self) -> IntersectionError {
        IntersectionError::Unsupported(self.curve.eval((self.t0 + self.t1) / 2.0))
    }

    /// The general way (see the module): the signed distance at the start values; runs within the tolerance that the
    /// denser check confirms are sections, which fail as unsupported; sign changes are piercing points, extrema
    /// towards the surface touches within the tolerance and two piercings beyond it; points between which the curve
    /// stays within the tolerance are joined.
    fn general(&self) -> Result<CurveSurfaceIntersection, IntersectionError> {
        let (ts, probes) = self.start_values();
        let n = ts.len();
        let fail = |t: f64| IntersectionError::NotConverged(self.curve.eval(t));
        self.check_runs(&ts, &probes)?;
        let mut points: Vec<CurveSurfacePoint> = Vec::new();
        let mut add = |t: f64, contact: Contact| {
            if let Some(p) = self.located(t, contact) {
                points.push(p);
            }
        };
        for i in 0..n {
            if probes[i].signed == 0.0 {
                add(ts[i], self.contact(ts[i]));
            } else if probes[i].rate == 0.0 && probes[i].signed.abs() <= self.tol {
                // An extremum on the start value itself.
                add(ts[i], Contact::Tangential);
            }
            if i + 1 == n {
                continue;
            }
            let (a, b) = (probes[i], probes[i + 1]);
            if a.signed != 0.0 && b.signed != 0.0 && (a.signed < 0.0) != (b.signed < 0.0) {
                let signed = |x: f64| {
                    let p = self.probe(x);
                    (p.signed, p.rate)
                };
                let t = Roots::find_in(signed, ts[i], ts[i + 1], PROJECTION_TARGET).map_err(|_| fail(ts[i]))?;
                add(t, Contact::Transversal);
            } else if a.signed != 0.0 && a.rate != 0.0 && b.rate != 0.0 && (a.rate < 0.0) != (b.rate < 0.0) {
                // An extremum of the signed distance between the start values: towards the surface a touch within the
                // tolerance, or, beyond it, two piercings, one on each side of the extremum.
                let rate = |x: f64| {
                    let p = self.probe(x);
                    (p.rate, p.bend)
                };
                let m = Roots::find_in(rate, ts[i], ts[i + 1], 0.0).map_err(|_| fail(ts[i]))?;
                let extremum = self.probe(m);
                // Towards the surface: a minimum of the distance, below the farther end (a maximum lies above both).
                let towards = extremum.signed.abs() < a.signed.abs().max(b.signed.abs());
                if extremum.signed != 0.0 && (extremum.signed < 0.0) != (a.signed < 0.0) {
                    for (lo, hi) in [(ts[i], m), (m, ts[i + 1])] {
                        let signed = |x: f64| {
                            let p = self.probe(x);
                            (p.signed, p.rate)
                        };
                        let t = Roots::find_in(signed, lo, hi, PROJECTION_TARGET).map_err(|_| fail(lo))?;
                        add(t, Contact::Transversal);
                    }
                } else if towards && extremum.signed.abs() <= self.tol {
                    add(m, Contact::Tangential);
                }
            }
        }
        let points = self.join_shallow(points);
        Ok(self.finish(points, Vec::new()))
    }

    /// The contact at a point t of the curve on the surface: the curve followed from it to each side until it lies
    /// [`CONTACT_PROBE_FACTOR`] tolerances from the surface, along its whole extension. Touching if it lies on the
    /// same side both times, otherwise piercing; also piercing if one side never leaves within the model space.
    fn contact(&self, t: f64) -> Contact {
        let probe = CONTACT_PROBE_FACTOR * self.tol;
        let speed = self.curve.derivative(t).length();
        if speed == 0.0 {
            return Contact::Transversal;
        }
        let mut sides = [0.0, 0.0];
        for (side, sign) in sides.iter_mut().zip([-1.0, 1.0]) {
            let mut step = self.tol / speed;
            while step * speed <= 2.0 * MODEL_EXTENT {
                let signed = self.probe(t + sign * step).signed;
                if signed.abs() >= probe {
                    *side = signed;
                    break;
                }
                step *= PROBE_GROWTH;
            }
        }
        if sides[0] * sides[1] > 0.0 {
            Contact::Tangential
        } else {
            Contact::Transversal
        }
    }

    /// Every run of at least two start values within the tolerance whose piece is longer than the tolerance and stays
    /// within it at the denser start values of the piece is a section, which the general way cannot represent.
    ///
    /// # Errors
    /// [`IntersectionError::Unsupported`] at the middle of the first such section.
    fn check_runs(&self, ts: &[f64], probes: &[Probe]) -> Result<(), IntersectionError> {
        let n = ts.len();
        let mut i = 0;
        while i < n {
            if probes[i].signed.abs() > self.tol {
                i += 1;
                continue;
            }
            let mut j = i;
            while j + 1 < n && probes[j + 1].signed.abs() <= self.tol {
                j += 1;
            }
            let (lo, hi) = (ts[i], ts[j]);
            if j > i && is_longer_than(self.curve, lo, hi, self.tol) && self.stays_within(lo, hi) {
                return Err(IntersectionError::Unsupported(self.curve.eval((lo + hi) / 2.0)));
            }
            i = j + 1;
        }
        Ok(())
    }

    /// True if the curve stays within the tolerance of the surface at the start values of [lo, hi].
    fn stays_within(&self, lo: f64, hi: f64) -> bool {
        samples(self.curve, lo, hi)
            .into_iter()
            .all(|t| self.probe(t).signed.abs() <= self.tol + PROJECTION_TARGET)
    }

    /// Joins points between which the curve stays within the tolerance into one touch in the middle of the chain: the
    /// curve cuts the surface less deeply than the tolerance there, the case the closed forms report as one touch.
    fn join_shallow(&self, mut points: Vec<CurveSurfacePoint>) -> Vec<CurveSurfacePoint> {
        points.sort_by(|x, y| x.t.total_cmp(&y.t));
        let mut joined: Vec<CurveSurfacePoint> = Vec::with_capacity(points.len());
        let mut chain_start = self.t0;
        for p in points {
            let close = joined.last().is_some_and(|last| self.stays_within(last.t, p.t));
            if !close {
                chain_start = p.t;
                joined.push(p);
                continue;
            }
            let middle = (chain_start + p.t) / 2.0;
            if let (Some(last), Some(touch)) = (joined.last_mut(), self.located(middle, Contact::Tangential)) {
                *last = touch;
            }
        }
        joined
    }
}

/// The frame of a conic, empty for every other curve.
fn conic_frame(curve: &Curve) -> Option<&Frame> {
    match curve {
        Curve::Line(_) | Curve::Nurbs(_) | Curve::Intersection(_) | Curve::Surface(_) => None,
        Curve::Circle(c) => Some(c.frame()),
        Curve::Ellipse(e) => Some(e.frame()),
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_2;
    use std::sync::Arc;

    use pm_geometry::{Ellipse, PCurveEval, Sphere, Torus};
    use pm_numerics::LINEAR_RESOLUTION;

    use super::*;

    const TOL: f64 = LINEAR_RESOLUTION;

    fn frame(origin: Vec3, z: Vec3) -> Frame {
        Frame::new(origin, z, Vec3::X)
            .or_else(|| Frame::new(origin, z, Vec3::Y))
            .expect("not parallel")
    }

    fn ground() -> Surface {
        Surface::Plane(Plane::new(frame(Vec3::ZERO, Vec3::Z)))
    }

    fn cylinder() -> Surface {
        Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), 2.0))
    }

    fn line(origin: Vec3, direction: Vec3) -> Curve {
        Curve::Line(Line::new(origin, direction.normalized().expect("not zero")))
    }

    fn circle(centre: Vec3, axis: Vec3, radius: f64) -> Curve {
        Curve::Circle(Circle::new(frame(centre, axis), radius))
    }

    fn region() -> Box2 {
        Box2::new(Vec2::new(-10.0, -10.0), Vec2::new(10.0, 10.0))
    }

    fn around() -> Box2 {
        Box2::new(Vec2::new(0.0, -10.0), Vec2::new(TAU, 10.0))
    }

    fn intersect(c: &Curve, s: &Surface, (t0, t1): (f64, f64), uv: Box2) -> CurveSurfaceIntersection {
        intersect_surface(c, s, t0, t1, uv, TOL).expect("closed form")
    }

    fn general(c: &Curve, s: &Surface, (t0, t1): (f64, f64), uv: Box2) -> CurveSurfaceIntersection {
        Job {
            curve: c,
            surface: s,
            t0,
            t1,
            uv,
            tol: TOL,
        }
        .general()
        .expect("converges")
    }

    /// How far two touches of the same place may lie apart along the curves: where a curve touches a surface whose
    /// curvature differs from its own by about 1/mm, they stay within the tolerance over about √(2 · tol) ≈ 5·10⁻³ mm
    /// to each side, and anywhere in that zone is the same touch.
    const TOUCH_ZONE: f64 = 1e-2;

    /// The closed form and the general way give the same points with the same contact (crossings within the
    /// tolerance, touches within their zone), and every point lies on both within the tolerance.
    fn agree(c: &Curve, s: &Surface, range: (f64, f64), uv: Box2) -> CurveSurfaceIntersection {
        let closed = intersect(c, s, range, uv);
        let other = general(c, s, range, uv);
        assert_eq!(closed.points.len(), other.points.len(), "{closed:?} against {other:?}");
        for (p, q) in closed.points.iter().zip(&other.points) {
            let apart = match p.contact {
                Contact::Transversal => 2.0 * TOL,
                Contact::Tangential => TOUCH_ZONE,
            };
            assert!(
                p.position.dist(q.position) <= apart && p.contact == q.contact,
                "{p:?} against {q:?}"
            );
            assert!(
                s.eval(p.uv.x, p.uv.y).dist(p.position) <= TOL,
                "{p:?} lies on the surface"
            );
            assert!(c.eval(p.t).dist(p.position) == 0.0);
        }
        closed
    }

    /// Asserts that the section lies on the curve and on the surface at the same parameter.
    fn on_both(c: &Curve, s: &Surface, section: &CurveSurfaceSection) {
        for k in 0..=4 {
            let t = section.t0 + (section.t1 - section.t0) * (k as f64 / 4.0);
            let uv = section.pcurve.eval(t);
            assert!(s.eval(uv.x, uv.y).dist(c.eval(t)) <= 1e-9, "at {t}");
        }
    }

    #[test]
    fn a_line_pierces_a_plane_once_or_lies_in_it() {
        let slanted = line(Vec3::new(1.0, 2.0, -3.0), Vec3::new(0.0, 0.6, 0.8));
        let x = agree(&slanted, &ground(), (0.0, 10.0), region());
        assert_eq!(x.points.len(), 1);
        assert!((x.points[0].t - 3.75).abs() < 1e-12);
        assert_eq!(x.points[0].contact, Contact::Transversal);
        assert!(agree(&slanted, &ground(), (0.0, 3.0), region()).points.is_empty());
        let flat = line(Vec3::new(1.0, 0.0, 0.0), Vec3::Y);
        let x = intersect(&flat, &ground(), (0.0, 5.0), region());
        assert!(x.points.is_empty());
        assert_eq!(x.sections.len(), 1);
        on_both(&flat, &ground(), &x.sections[0]);
        assert!(
            intersect(&line(Vec3::Z, Vec3::Y), &ground(), (0.0, 5.0), region())
                .sections
                .is_empty()
        );
    }

    #[test]
    fn the_foot_outside_the_range_drops_a_point() {
        let slanted = line(Vec3::new(1.0, 2.0, -3.0), Vec3::new(0.0, 0.6, 0.8));
        let small = Box2::new(Vec2::new(-1.0, -1.0), Vec2::new(0.5, 0.5));
        assert!(intersect(&slanted, &ground(), (0.0, 10.0), small).points.is_empty());
    }

    #[test]
    fn a_tilted_circle_pierces_twice_touches_or_misses_a_plane() {
        let through = circle(Vec3::new(0.0, 0.0, 1.0), Vec3::Y, 2.0);
        let x = agree(&through, &ground(), (0.0, TAU), region());
        assert_eq!(x.points.len(), 2);
        assert!(
            x.points
                .iter()
                .all(|p| p.contact == Contact::Transversal && p.position.z.abs() < 1e-12)
        );
        let touching = circle(Vec3::new(0.0, 0.0, 2.0 + 0.5 * TOL), Vec3::Y, 2.0);
        let x = agree(&touching, &ground(), (0.0, TAU), region());
        assert_eq!(x.points.len(), 1);
        assert_eq!(x.points[0].contact, Contact::Tangential);
        let above = circle(Vec3::new(0.0, 0.0, 3.0), Vec3::Y, 2.0);
        assert!(agree(&above, &ground(), (0.0, TAU), region()).points.is_empty());
        let flat = circle(Vec3::new(1.0, 1.0, 0.0), Vec3::Z, 2.0);
        let x = intersect(&flat, &ground(), (0.0, TAU), region());
        assert_eq!(x.sections.len(), 1);
        on_both(&flat, &ground(), &x.sections[0]);
    }

    #[test]
    fn a_section_of_the_general_way_is_unsupported() {
        let flat = circle(Vec3::new(1.0, 1.0, 0.0), Vec3::Z, 2.0);
        let job = Job {
            curve: &flat,
            surface: &ground(),
            t0: 0.0,
            t1: TAU,
            uv: region(),
            tol: TOL,
        };
        assert!(matches!(job.general(), Err(IntersectionError::Unsupported(_))));
        let equator = circle(Vec3::ZERO, Vec3::Z, 3.0);
        let sphere = Surface::Sphere(Sphere::new(frame(Vec3::ZERO, Vec3::Z), 3.0));
        let range = Box2::new(Vec2::new(0.0, -FRAC_PI_2), Vec2::new(TAU, FRAC_PI_2));
        assert!(matches!(
            intersect_surface(&equator, &sphere, 0.0, TAU, range, TOL),
            Err(IntersectionError::Unsupported(_))
        ));
    }

    #[test]
    fn two_piercings_between_two_start_values_are_both_found() {
        // A line along x at the height 1.9 through a sphere of radius 2: it pierces at x = ±√(4 − 1.9²) ≈ ±0.62,
        // both between the start values −9.5 and 3 of the range [−47, 53], where the line lies outside.
        let sphere = Surface::Sphere(Sphere::new(frame(Vec3::ZERO, Vec3::Z), 2.0));
        let range = Box2::new(Vec2::new(0.0, -FRAC_PI_2), Vec2::new(TAU, FRAC_PI_2));
        let chord = line(Vec3::new(0.0, 0.0, 1.9), Vec3::X);
        let x = general(&chord, &sphere, (-47.0, 53.0), range);
        assert_eq!(x.points.len(), 2, "{x:?}");
        let half = sqrt(4.0 - 1.9 * 1.9);
        for (p, expected) in x.points.iter().zip([-half, half]) {
            assert_eq!(p.contact, Contact::Transversal);
            assert!((p.t - expected).abs() < 1e-7, "{p:?}");
        }
    }

    #[test]
    fn a_line_pierces_touches_or_runs_along_a_cylinder() {
        let across = line(Vec3::new(-5.0, 1.0, 0.5), Vec3::new(1.0, 0.0, 0.2));
        let x = agree(&across, &cylinder(), (0.0, 10.0), around());
        assert_eq!(x.points.len(), 2);
        let touching = line(Vec3::new(-5.0, 2.0 - 0.5 * TOL, 0.5), Vec3::X);
        let x = agree(&touching, &cylinder(), (0.0, 10.0), around());
        assert_eq!(x.points.len(), 1);
        assert_eq!(x.points[0].contact, Contact::Tangential);
        assert!(
            agree(
                &line(Vec3::new(-5.0, 3.0, 0.5), Vec3::X),
                &cylinder(),
                (0.0, 10.0),
                around()
            )
            .points
            .is_empty()
        );
        let along = line(Vec3::new(0.0, -2.0, -1.0), Vec3::Z);
        let x = intersect(&along, &cylinder(), (0.0, 3.0), around());
        assert_eq!(x.sections.len(), 1);
        on_both(&along, &cylinder(), &x.sections[0]);
        let u = x.sections[0].pcurve.eval(0.0).x;
        assert!((0.0..=TAU).contains(&u), "the line of constant u lies in the range");
    }

    #[test]
    fn a_circle_across_a_cylinder_meets_its_cross_section() {
        let crossing = circle(Vec3::new(2.0, 0.0, 1.0), Vec3::Z, 1.0);
        let x = agree(&crossing, &cylinder(), (0.0, TAU), around());
        assert_eq!(x.points.len(), 2);
        assert!(x.points.iter().all(|p| (p.uv.y - 1.0).abs() < 1e-12));
        let rim = circle(Vec3::new(0.0, 0.0, 1.5), Vec3::Z, 2.0);
        let x = intersect(&rim, &cylinder(), (0.0, TAU), around());
        assert_eq!(x.sections.len(), 1);
        on_both(&rim, &cylinder(), &x.sections[0]);
        let backwards = circle(Vec3::new(0.0, 0.0, 1.5), -Vec3::Z, 2.0);
        let x = intersect(&backwards, &cylinder(), (0.0, TAU), around());
        assert_eq!(x.sections.len(), 1);
        on_both(&backwards, &cylinder(), &x.sections[0]);
        let tilted = circle(Vec3::new(2.0, 0.0, 1.0), Vec3::new(0.0, 1.0, 1.0), 1.0);
        assert_eq!(agree(&tilted, &cylinder(), (0.0, TAU), around()).points.len(), 2);
    }

    #[test]
    fn a_curve_against_an_extruded_ellipse() {
        let profile = Curve::Ellipse(Ellipse::new(frame(Vec3::ZERO, Vec3::Z), 3.0, 1.5));
        let surface = Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile.clone(), Vec3::Z)));
        let across = line(Vec3::new(-5.0, 0.5, 2.0), Vec3::X);
        let x = agree(&across, &surface, (0.0, 10.0), around());
        assert_eq!(x.points.len(), 2);
        assert!(x.points.iter().all(|p| (p.uv.y - 2.0).abs() < 1e-12));
        let along = line(Vec3::new(3.0, 0.0, -1.0), Vec3::Z);
        let x = intersect(&along, &surface, (0.0, 4.0), around());
        assert_eq!(x.sections.len(), 1);
        on_both(&along, &surface, &x.sections[0]);
        let copy = profile.transformed(&Transform::from_translation(Vec3::new(0.0, 0.0, 2.5)));
        let x = intersect(&copy, &surface, (0.0, TAU), around());
        assert_eq!(x.sections.len(), 1);
        on_both(&copy, &surface, &x.sections[0]);
        let round = circle(Vec3::new(0.0, 0.0, 2.5), Vec3::Z, 3.0);
        assert!(matches!(
            intersect_surface(&circle(Vec3::new(0.0, 0.0, 2.5), Vec3::Z, 1.5), &surface, 0.0, TAU, around(), TOL),
            Ok(x) if x.points.len() == 2
        ));
        assert_eq!(agree(&round, &surface, (0.0, TAU), around()).points.len(), 2);
    }

    #[test]
    fn a_long_line_across_a_torus_pierces_both_sides_of_its_tube() {
        // The torus of the report this test comes from (R = 72.906, r = 28.254) and a line 11.29 beside its axis, 999
        // long: it pierces the tube four times, at |x| = 43.20 and 100.53. Its start values lie 125 apart, and between
        // two of them the signed distance dips into the tube and rises to the middle of the hole.
        let (major, minor, beside) = (72.90564643012152, 28.253904287094297, 11.292165955379199);
        let torus = Surface::Torus(Torus::new(frame(Vec3::ZERO, Vec3::Z), major, minor));
        let across = line(Vec3::new(-499.5, beside, 0.0), Vec3::X);
        let uv = Box2::new(Vec2::ZERO, Vec2::new(TAU, TAU));
        let x = intersect(&across, &torus, (0.0, 999.0), uv);
        let xs: Vec<f64> = x.points.iter().map(|p| p.position.x).collect();
        let at = |rho: f64| sqrt(rho * rho - beside * beside);
        let (inner, outer) = (at(major - minor), at(major + minor));
        let expected = [-outer, -inner, inner, outer];
        assert_eq!(xs.len(), 4, "{xs:?}");
        for (x, e) in xs.iter().zip(expected) {
            assert!((x - e).abs() < TOL, "{xs:?} against {expected:?}");
        }
        assert!(x.points.iter().all(|p| p.contact == Contact::Transversal));
    }
}
