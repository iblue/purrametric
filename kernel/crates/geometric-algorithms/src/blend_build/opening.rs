//! The opening of a round in a plane containing an end section. Where that section
//! reverses inside its arc, the plane meets the retained band along a second path.

use std::{
    f64::consts::{FRAC_PI_2, PI, TAU},
    sync::Arc,
};

use pm_geometry::{
    BlendSurface, CubicEnds, Curve, CurveEval, Nurbs, PCurve, PCurveEval, Plane, Surface, SurfaceEval, Wave, WaveZeros,
    unroll,
};
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, FIT_ACCURACY, LINEAR_RESOLUTION, Range, Roots, Vec2, Vec3, classify,
    compare_parameters, compare_with_tolerance, part_bound, same_parameter, sin, smoothstep,
};

/// The exposed section of a constant circular band on a plane. The constructor verifies
/// the two retained arcs and the cut between them against the fitted band and its swept balls.
#[derive(Clone, Debug)]
pub struct ExposedSection {
    /// The trace from the lower to the higher angle of the input section.
    pub curve: Curve,
    /// The trace lifted from the opening plane.
    pub on_plane: PCurve,
    /// The path around the portion covered by the rolling ball.
    pub on_band: PCurve,
}

/// One interval for each arc and one for the path around the fold.
const PIECES: usize = 3;
/// As for the interior ridge, start with sixteen spans on a half turn and halve
/// at most four times. Beyond this limit a fit near a cusp can lose regularity.
const FIRST_SPANS: usize = 16;
const REFINEMENTS: usize = 4;

impl ExposedSection {
    /// Common parameter interval of the Curve and the PCurves.
    pub const RANGE: (f64, f64) = (0.0, PIECES as f64);
}

/// A planar section with two cusps within its retained angle interval. The station
/// increases by `sign` times the distance parameter into the band. The normal faces
/// into the retained half-space.
struct Opening<'a> {
    band: &'a BlendSurface,
    plane: &'a Plane,
    u: f64,
    sign: f64,
    normal: Vec3,
    arc: Range,
    span: Range,
    cusps: Range,
    peak: f64,
}

impl<'a> Opening<'a> {
    /// Negative height of the section above the plane divided by station separation.
    /// Subtract the initial section before dividing, so the fitted plane error does
    /// not grow near a cusp. At zero separation use the longitudinal derivative.
    /// The separation is a length in the space of the definition of the band, and the
    /// height is measured there as well, so that the ratio is the sine of an angle.
    fn height(&self, h: f64) -> Wave {
        let t = self.u + self.sign * h;
        let [origin, velocity, _, _] = self.band.centre_jet(self.u);
        let at_start = same_parameter(t, self.u);
        let motion = if at_start {
            velocity * self.sign
        } else {
            (self.band.centre_jet(t)[0] - origin) * (1.0 / h)
        };
        let along = |motion: Vec3| self.band.length_in_definition(motion.dot(self.normal));
        let d = along(motion);
        let at = |v| {
            let rate = if at_start {
                self.band.derivatives(self.u, v, 1).at(1, 0) * self.sign
            } else {
                (self.band.eval(t, v) - self.band.eval(self.u, v)) * (1.0 / h)
            };
            along(rate)
        };
        Wave::new(-d, d - at(0.0), d - at(FRAC_PI_2))
    }

    /// The first station after the cusps where the plane is tangent to the circular
    /// section. The two angular roots coalesce there.
    fn turn(&self) -> Option<f64> {
        let far = self.span.hi() - self.span.lo();
        let mut knots = self.band.knots(self.span.lo(), self.span.hi());
        if same_parameter(self.u, self.span.hi()) {
            knots.reverse();
        }
        let maximum = |h| {
            let w = self.height(h);
            w.center() + w.amplitude()
        };
        let mut last = 0.0;
        for knot in knots.into_iter().skip(1) {
            let h = (knot - self.u).abs();
            let peak = match classify(maximum(h), ANGULAR_RESOLUTION) {
                Comparison::Greater => {
                    last = h;
                    continue;
                }
                Comparison::Within => h,
                Comparison::Less => Roots::find_in(|s| (maximum(s), 0.0), last, h, ANGULAR_RESOLUTION).ok()?,
            };
            return (compare_parameters(peak, far) == Comparison::Less).then_some(peak);
        }
        None
    }

    /// Parameter 0 to 1 and 2 to 3 traverse the exposed parts of the original
    /// section. Between them the station advances to the tangency and returns.
    /// The cubic and quintic changes of parameter give zero first and second
    /// derivatives at both joins before interpolation.
    fn place(&self, i: usize, n: usize) -> Option<Vec2> {
        if i <= n || i >= 2 * n {
            let (index, tip, end) = if i <= n {
                (n - i, self.cusps.lo(), self.arc.lo())
            } else {
                (i - 2 * n, self.cusps.hi(), self.arc.hi())
            };
            let t = index as f64 / n as f64;
            return Some(Vec2::new(self.u, tip + (end - tip) * t * t * t));
        }
        let k = i - n;
        let x = k as f64 / n as f64;
        let h = self.peak * sin(PI * smoothstep(x));
        let wave = self.height(h);
        let v = if k == n / 2 {
            wave.phase()
        } else {
            let WaveZeros::Two(a, b) = wave.zeros(ANGULAR_RESOLUTION) else {
                return None;
            };
            if k < n / 2 { a } else { b }
        };
        Some(Vec2::new(self.u + self.sign * h, unroll(v, self.cusps.middle(), TAU)))
    }

    /// Fit both PCurves at common parameters and lift the planar one exactly.
    fn fit(&self, n: usize) -> Option<ExposedSection> {
        let count = n * PIECES;
        let mut knots = Vec::with_capacity(count + 1);
        let mut places = Vec::with_capacity(count + 1);
        let mut flat = Vec::with_capacity(count + 1);
        let frame = self.plane.frame();
        for i in 0..=count {
            let p = self.place(i, n)?;
            knots.push(i as f64 / n as f64);
            places.push(p);
            flat.push(frame.local(self.band.eval(p.x, p.y)).xy());
        }
        let rates = [
            3.0 * (self.cusps.lo() - self.arc.lo()),
            3.0 * (self.arc.hi() - self.cusps.hi()),
        ];
        let flat_rate = |v, s| {
            frame
                .local_vector(self.band.derivatives(self.u, v, 1).at(0, 1) * s)
                .xy()
        };
        let ends = [flat_rate(self.arc.lo(), rates[0]), flat_rate(self.arc.hi(), rates[1])];
        let spline = |points: &[Vec2], ends: [Vec2; 2]| {
            Nurbs::interpolating(&knots, points, CubicEnds::Open(ends.map(Some)))
                .ok()
                .map(|b| PCurve::Nurbs2(Arc::new(b)))
        };
        let on_plane = spline(&flat, ends)?;
        let on_band = spline(&places, rates.map(|r| Vec2::Y * r))?;
        let (curve, _, _) = on_plane.analytic_on(&Surface::Plane(*self.plane))?;
        Some(ExposedSection {
            curve,
            on_plane,
            on_band,
        })
    }

    /// Over the full section check the error against the wall, the visible side of
    /// the rolling balls and that the curve keeps advancing around the opening.
    fn follows(&self, cut: &ExposedSection, n: usize) -> bool {
        // Both quarter points and the midpoint catch error either side of an inflection.
        let count = 4 * n * PIECES;
        let (lo, hi) = ExposedSection::RANGE;
        (0..=count).all(|i| {
            let t = part_bound(lo, hi, count, i);
            let p = cut.on_band.eval(t);
            let x = cut.curve.eval(t);
            let d = self.band.derivatives(p.x, p.y, 1);
            let tangent = cut.curve.derivatives(t, 1).at(1);
            let Some(along) = d.at(0, 1).normalized() else {
                return false;
            };
            let Some(direction) = tangent.normalized() else {
                return false;
            };
            classify(direction.dot(along), ANGULAR_RESOLUTION) == Comparison::Greater
                && x.coincides(d.at(0, 0), LINEAR_RESOLUTION / 2.0)
                && classify(self.band.tube_distance(x, self.span).0, LINEAR_RESOLUTION / 2.0) == Comparison::Within
        })
    }
}

impl ExposedSection {
    /// A plane through an end section with both contacts still exposed.
    pub(super) fn of(band: &BlendSurface, plane: &Plane, arc: Range, u: f64, other: f64) -> Option<Self> {
        let radius = band.tube_radius()?;
        let sign = match compare_parameters(other, u) {
            Comparison::Greater => 1.0,
            Comparison::Less => -1.0,
            Comparison::Within => return None,
        };
        let span = Range::spanning(u, other);
        let (lo, hi) = band.data_range();
        if compare_parameters(span.lo(), lo) == Comparison::Less
            || compare_parameters(span.hi(), hi) == Comparison::Greater
        {
            return None;
        }
        let [origin, velocity, _, _] = band.centre_jet(u);
        let frame = plane.frame();
        let height = |p| frame.local(p).z;
        let offset = height(origin);
        let error = Wave::new(
            offset,
            height(band.eval(u, 0.0)) - offset,
            height(band.eval(u, FRAC_PI_2)) - offset,
        );
        if classify(offset.abs() + error.amplitude(), band.length_in_world(FIT_ACCURACY)) == Comparison::Greater {
            return None;
        }
        let normal = match classify(
            band.length_in_definition(velocity.dot(frame.z())) * sign,
            ANGULAR_RESOLUTION,
        ) {
            Comparison::Greater => frame.z(),
            Comparison::Less => -frame.z(),
            Comparison::Within => return None,
        };
        let mut opening = Opening {
            band,
            plane,
            u,
            sign,
            normal,
            arc,
            span,
            cusps: arc,
            peak: 0.0,
        };
        let wave = opening.height(0.0);
        let WaveZeros::Two(a, b) = wave.zeros(ANGULAR_RESOLUTION) else {
            return None;
        };
        let shift = unroll(wave.phase(), arc.middle(), TAU) - wave.phase();
        let margin = LINEAR_RESOLUTION / radius;
        if compare_with_tolerance(a + shift, arc.lo(), margin) != Comparison::Greater
            || compare_with_tolerance(b + shift, arc.hi(), margin) != Comparison::Less
        {
            return None;
        }
        opening.cusps = Range::new(a + shift, b + shift);
        opening.peak = opening.turn()?;
        for step in 0..=REFINEMENTS {
            let n = FIRST_SPANS << step;
            if let Some(cut) = opening.fit(n)
                && opening.follows(&cut, n)
            {
                return Some(cut);
            }
        }
        None
    }
}
