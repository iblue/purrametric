//! The values of trace events that are curves: a curve over a range, and a curve of the parameter plane on its surface.
//! A debugger draws them the same way, e.g. a curve held in a variable.
//!
//! Deviation: they live here, not in the geometry. Drawing a curve samples it with the one sampling algorithm of the
//! kernel, which lies in this layer; the geometry cannot reach it, and a second sampling there would be a second
//! implementation of the same algorithm.

use std::cmp::Ordering;

use pm_geometry::{Curve, PCurve, Surface, SurfaceEval};
use pm_numerics::{Box2, LINEAR_RESOLUTION, Vec2, Vec3, compare_exact, is_finite_range, larger_exact, same_parameter};
use pm_trace::{TraceCanvas, TraceValue};

use crate::{GeometricAlgorithmsCurve, GeometricAlgorithmsPCurve};

/// The samples of a [`TracedSideField`] along u: enough for the border between the sides to read as a curve in a panel
/// a few hundred pixels wide, whose scaling smooths between them.
const SIDE_FIELD_U: usize = 64;

/// The samples of a [`TracedSideField`] along v: half of [`SIDE_FIELD_U`], as a panel is about twice as wide as high.
const SIDE_FIELD_V: usize = 32;

/// The starts per direction for the foot of a sample of [`SideMeasure::Foot`]: the nearest of them starts Newton. Eight
/// lie in every span of the surfaces a general search meets, on the order of what a projection tries.
const FOOT_STARTS: usize = 8;

/// How a [`TracedSideField`] tells the side of a point.
#[derive(Clone, Debug)]
pub enum SideMeasure {
    /// By the signed distance of an implicit surface: f = d ∘ S, the function the search takes the zeros of.
    Distance(Surface),
    /// By the gap to the foot on `other` along its normal, for a search without a signed distance. Measured for the
    /// picture only: such a search has no function over the parameter plane. A sample without a foot inside `range`
    /// stays without a value, as the side of a surface that ends there means nothing.
    Foot {
        /// The other surface.
        other: Surface,
        /// Its parameter range.
        range: Box2,
    },
}

/// On which side of the other surface a surface lies, over a range of its parameter plane: the zeros a search looks for
/// are the border between the sides.
///
/// Drawn as points (i, j, f / max |f|) of the grid its description names with its range, so that neither a tiny range
/// nor a tiny distance is lost to the rounding of a drawing.
///
/// # Cost
/// Two surfaces (cheap to clone, see [`Surface`]) and a box until drawn; a drawing takes [`SIDE_FIELD_U`] ·
/// [`SIDE_FIELD_V`] evaluations, and with [`SideMeasure::Foot`] a Newton per sample.
#[derive(Clone, Debug)]
pub struct TracedSideField {
    /// The surface over whose parameter plane the field is drawn.
    pub surface: Surface,
    /// Its parameter range.
    pub range: Box2,
    /// What tells the side.
    pub against: SideMeasure,
}

impl TracedSideField {
    /// The value at (u, v), `None` where it has none.
    fn sample(&self, u: f64, v: f64, starts: &[(Vec2, Vec3)]) -> Option<f64> {
        let p = self.surface.eval(u, v);
        match &self.against {
            SideMeasure::Distance(surface) => {
                let distance = surface
                    .implicit()
                    .expect("a side by distance is measured to an implicit surface");
                Some(distance.signed_distance(p).0)
            }
            SideMeasure::Foot { other, range } => {
                let near = |x: &(Vec2, Vec3), y: &(Vec2, Vec3)| {
                    compare_exact(
                        x.1.dist(p),
                        y.1.dist(p),
                        "distances to starts of a drawing, the first of equals",
                    )
                };
                let (start, _) = starts.iter().copied().min_by(near)?;
                let q = other.foot(p, start, *range, LINEAR_RESOLUTION).ok()?;
                let on_rim = same_parameter(q.x, range.min.x)
                    || same_parameter(q.x, range.max.x)
                    || same_parameter(q.y, range.min.y)
                    || same_parameter(q.y, range.max.y);
                (!on_rim).then(|| (p - other.eval(q.x, q.y)).dot(other.normal(q.x, q.y)))
            }
        }
    }

    /// The nearest points of [`SideMeasure::Foot`] to start from, empty for a distance.
    fn starts(&self) -> Vec<(Vec2, Vec3)> {
        let SideMeasure::Foot { other, range } = &self.against else {
            return Vec::new();
        };
        let at = |lo: f64, hi: f64, i: usize| lo + (hi - lo) * (i as f64 + 0.5) / FOOT_STARTS as f64;
        (0..FOOT_STARTS * FOOT_STARTS)
            .map(|k| {
                let uv = Vec2::new(
                    at(range.min.x, range.max.x, k % FOOT_STARTS),
                    at(range.min.y, range.max.y, k / FOOT_STARTS),
                );
                (uv, other.eval(uv.x, uv.y))
            })
            .collect()
    }
}

impl TraceValue for TracedSideField {
    fn describe(&self) -> String {
        let by = match self.against {
            SideMeasure::Distance(_) => "distance",
            SideMeasure::Foot { .. } => "foot",
        };
        let (lo, hi) = (self.range.min, self.range.max);
        format!(
            "{SIDE_FIELD_U} x {SIDE_FIELD_V} by {by} over {} {} {} {}",
            lo.x, lo.y, hi.x, hi.y
        )
    }

    fn render(&self, canvas: &mut TraceCanvas) {
        let starts = self.starts();
        let (lo, hi) = (self.range.min, self.range.max);
        let mut samples = Vec::with_capacity(SIDE_FIELD_U * SIDE_FIELD_V);
        for j in 0..SIDE_FIELD_V {
            for i in 0..SIDE_FIELD_U {
                let u = lo.x + (hi.x - lo.x) * (i as f64 + 0.5) / SIDE_FIELD_U as f64;
                let v = lo.y + (hi.y - lo.y) * (j as f64 + 0.5) / SIDE_FIELD_V as f64;
                if let Some(f) = self.sample(u, v, &starts).filter(|f| f.is_finite()) {
                    samples.push([i as f64, j as f64, f]);
                }
            }
        }
        let scale = samples.iter().fold(0.0, |m: f64, s| {
            larger_exact(
                m,
                s[2].abs(),
                "sizes of samples of a drawing, of which the largest scales them",
            )
        });
        if compare_exact(scale, 0.0, "the largest size of the samples, zero only if all are") == Ordering::Equal {
            return;
        }
        let xyz: Vec<f64> = samples.iter().flat_map(|s| [s[0], s[1], s[2] / scale]).collect();
        canvas.points(&xyz);
    }
}

/// Asserts a finite range t0 ≤ t1, the precondition of drawing a curve.
fn assert_range(t0: f64, t1: f64) {
    assert!(
        is_finite_range(t0, t1),
        "a curve is drawn over a finite range t0 <= t1, got [{t0}, {t1}]"
    );
}

/// A curve over [t0, t1], drawn as a polyline through points of the curve.
///
/// Invariant: t0 ≤ t1, both finite. Established by [`TracedCurve::new`].
///
/// # Cost
/// The curve (cheap to clone, see [`Curve`]) and two numbers.
#[derive(Clone, Debug)]
pub struct TracedCurve {
    curve: Curve,
    t0: f64,
    t1: f64,
}

impl TracedCurve {
    /// The value for `curve` over [t0, t1].
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite.
    pub fn new(curve: Curve, t0: f64, t1: f64) -> TracedCurve {
        assert_range(t0, t1);
        TracedCurve { curve, t0, t1 }
    }
}

impl TraceValue for TracedCurve {
    fn describe(&self) -> String {
        format!("{} over [{}, {}]", self.curve, self.t0, self.t1)
    }

    /// The polyline of [`GeometricAlgorithmsCurve::sample`] with the chord and the angle of the canvas.
    fn render(&self, canvas: &mut TraceCanvas) {
        let xyz = Vec3::flatten(
            self.curve
                .polyline(self.t0, self.t1, canvas.chord(), Some(canvas.angle())),
        );
        canvas.polyline(&xyz);
    }
}

/// A curve of the parameter plane over [t0, t1] on its surface, e.g. the curve of a lane, drawn as a polyline through
/// points of surface(pcurve(t)).
///
/// Invariant: t0 ≤ t1, both finite. Established by [`TracedPCurve::new`].
///
/// # Cost
/// The surface and the curve (both cheap to clone) and two numbers.
#[derive(Clone, Debug)]
pub struct TracedPCurve {
    surface: Surface,
    pcurve: PCurve,
    t0: f64,
    t1: f64,
}

impl TracedPCurve {
    /// The value for `pcurve` over [t0, t1] on `surface`.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite; the curve lies in the domain of the surface over the range.
    pub fn new(surface: Surface, pcurve: PCurve, t0: f64, t1: f64) -> TracedPCurve {
        assert_range(t0, t1);
        TracedPCurve {
            surface,
            pcurve,
            t0,
            t1,
        }
    }
}

impl TraceValue for TracedPCurve {
    fn describe(&self) -> String {
        format!("{} on {} over [{}, {}]", self.pcurve, self.surface, self.t0, self.t1)
    }

    /// The polyline of [`GeometricAlgorithmsPCurve::sample_on`] with the chord and the angle of the canvas.
    fn render(&self, canvas: &mut TraceCanvas) {
        let ts = self
            .pcurve
            .sample_on(&self.surface, self.t0, self.t1, canvas.chord(), Some(canvas.angle()));
        let xyz = Vec3::flatten(ts.iter().map(|&t| self.pcurve.eval_on(&self.surface, t)));
        canvas.polyline(&xyz);
    }
}

/// Points along the side of a piece drawn on its surface.
const SIDE_POINTS: usize = 5;

/// Pieces of the parameter plane of a surface, drawn as their outlines on the surface.
pub struct TracedPieces {
    /// The surface.
    pub surface: Surface,
    /// The pieces.
    pub pieces: Vec<pm_numerics::Box2>,
}

impl TraceValue for TracedPieces {
    fn describe(&self) -> String {
        format!("{} pieces on {}", self.pieces.len(), self.surface)
    }

    fn render(&self, canvas: &mut TraceCanvas) {
        use pm_geometry::SurfaceEval;
        let mut xyz = Vec::new();
        for b in &self.pieces {
            let corners = [
                (b.min.x, b.min.y),
                (b.max.x, b.min.y),
                (b.max.x, b.max.y),
                (b.min.x, b.max.y),
                (b.min.x, b.min.y),
            ];
            for w in corners.windows(2) {
                for i in 0..SIDE_POINTS {
                    let (f, g) = (i as f64 / SIDE_POINTS as f64, (i + 1) as f64 / SIDE_POINTS as f64);
                    let at = |s: f64| {
                        self.surface
                            .eval(w[0].0 + s * (w[1].0 - w[0].0), w[0].1 + s * (w[1].1 - w[0].1))
                    };
                    xyz.extend(<[f64; 3]>::from(at(f)));
                    xyz.extend(<[f64; 3]>::from(at(g)));
                }
            }
        }
        canvas.segments(&xyz);
    }
}

/// Rectangles of a parameter plane, drawn in the plane z = 0 with u along x and v along y.
pub struct TracedUvBoxes(pub Vec<pm_numerics::Box2>);

impl TraceValue for TracedUvBoxes {
    fn describe(&self) -> String {
        format!("{} rectangles", self.0.len())
    }

    fn render(&self, canvas: &mut TraceCanvas) {
        let mut xyz = Vec::with_capacity(self.0.len() * 24);
        for b in &self.0 {
            let c = [
                [b.min.x, b.min.y],
                [b.max.x, b.min.y],
                [b.max.x, b.max.y],
                [b.min.x, b.max.y],
                [b.min.x, b.min.y],
            ];
            for w in c.windows(2) {
                xyz.extend([w[0][0], w[0][1], 0.0, w[1][0], w[1][1], 0.0]);
            }
        }
        canvas.segments(&xyz);
    }
}

/// Separate segments of a parameter plane, drawn in the plane z = 0 with u along x and v along y.
pub struct TracedUvSegments(pub Vec<[pm_numerics::Vec2; 2]>);

impl TraceValue for TracedUvSegments {
    fn describe(&self) -> String {
        format!("{} segments", self.0.len())
    }

    fn render(&self, canvas: &mut TraceCanvas) {
        let mut xyz = Vec::with_capacity(self.0.len() * 6);
        for [p, q] in &self.0 {
            xyz.extend([p.x, p.y, 0.0, q.x, q.y, 0.0]);
        }
        canvas.segments(&xyz);
    }
}

/// Points of a parameter plane, drawn in the plane z = 0 with u along x and v along y.
pub struct TracedUvPoints(pub Vec<pm_numerics::Vec2>);

impl TraceValue for TracedUvPoints {
    fn describe(&self) -> String {
        format!("{} points", self.0.len())
    }

    fn render(&self, canvas: &mut TraceCanvas) {
        let mut xyz = Vec::with_capacity(self.0.len() * 3);
        for p in &self.0 {
            xyz.extend([p.x, p.y, 0.0]);
        }
        canvas.points(&xyz);
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use pm_geometry::{Circle, CurveEval, Cylinder, Frame, Line2, Plane};
    use pm_numerics::Vec2;
    use pm_trace::{RenderedValue, TraceShape};

    use super::*;

    /// The chord and the angle the tests draw with.
    const CHORD: f64 = 1e-3;
    const ANGLE: f64 = 0.2;

    fn frame() -> Frame {
        Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Z, Vec3::X).expect("not parallel")
    }

    fn polyline(value: &dyn TraceValue) -> Vec<f64> {
        let rendered = RenderedValue::of(value, CHORD, ANGLE);
        assert_eq!(rendered.shapes.len(), 1);
        assert_eq!(rendered.shapes[0].object, None);
        match &rendered.shapes[0].shape {
            TraceShape::Polyline(xyz) => xyz.clone(),
            other => panic!("expected a polyline, got {other:?}"),
        }
    }

    #[test]
    fn a_curve_draws_the_points_of_its_sampling() {
        let circle = Curve::Circle(Circle::new(frame(), 5.0));
        let value = TracedCurve::new(circle.clone(), 0.0, TAU / 4.0);
        assert_eq!(value.describe(), format!("circle r=5 over [0, {}]", TAU / 4.0));
        let xyz = polyline(&value);
        let ts = circle.sample(0.0, TAU / 4.0, CHORD, Some(ANGLE));
        assert_eq!(xyz.len(), ts.len() * 3);
        let last = circle.eval(TAU / 4.0);
        assert_eq!(&xyz[xyz.len() - 3..], &<[f64; 3]>::from(last));
    }

    #[test]
    fn a_curve_on_a_plane_draws_like_the_same_curve_in_space() {
        // The general case (a curve on a surface) against the special one (the curve in space it describes).
        let plane = Plane::new(frame());
        let line = PCurve::Line2(Line2::new(Vec2::new(1.0, 1.0), Vec2::new(0.6, 0.8)));
        let on_plane = polyline(&TracedPCurve::new(Surface::Plane(plane), line.clone(), 0.0, 4.0));
        let in_space = polyline(&TracedCurve::new(line.on(&plane), 0.0, 4.0));
        assert_eq!(on_plane.len(), in_space.len());
        assert!(on_plane.iter().zip(&in_space).all(|(a, b)| (a - b).abs() < 1e-12));
    }

    /// The samples of a side field: (i, j, f / max |f|).
    fn side_samples(value: &TracedSideField) -> Vec<[f64; 3]> {
        let rendered = RenderedValue::of(value, CHORD, ANGLE);
        rendered
            .shapes
            .iter()
            .flat_map(|s| match &s.shape {
                TraceShape::Points(xyz) => xyz.chunks(3).map(|c| [c[0], c[1], c[2]]).collect::<Vec<_>>(),
                other => panic!("a side field draws points, got {other:?}"),
            })
            .collect()
    }

    /// A plane at the height `z`.
    fn level(z: f64) -> Surface {
        let at = Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel");
        Surface::Plane(Plane::new(at))
    }

    /// The range ±10 of a plane.
    fn range() -> Box2 {
        Box2::new(Vec2::new(-10.0, -10.0), Vec2::new(10.0, 10.0))
    }

    /// A plane tilted about the y axis, so that z = x, which crosses a level plane along the y axis.
    fn tilted() -> Surface {
        let normal = Vec3::new(-1.0, 0.0, 1.0).normalized().expect("not zero");
        let at = Frame::new(Vec3::ZERO, normal, Vec3::Y).expect("not parallel");
        Surface::Plane(Plane::new(at))
    }

    #[test]
    fn a_side_field_by_distance_changes_sign_where_the_surfaces_cross() {
        let field = TracedSideField {
            surface: tilted(),
            range: range(),
            against: SideMeasure::Distance(level(0.0)),
        };
        let samples = side_samples(&field);
        assert_eq!(samples.len(), SIDE_FIELD_U * SIDE_FIELD_V);
        assert!(samples.iter().any(|s| s[2] > 0.5) && samples.iter().any(|s| s[2] < -0.5));
        assert!(samples.iter().all(|s| s[2].abs() <= 1.0), "scaled to the largest value");
    }

    #[test]
    fn a_side_field_by_foot_gives_the_same_sides_as_by_distance() {
        let by = |against| {
            let field = TracedSideField {
                surface: tilted(),
                range: range(),
                against,
            };
            side_samples(&field)
        };
        let distance = by(SideMeasure::Distance(level(0.0)));
        let foot = by(SideMeasure::Foot {
            other: level(0.0),
            range: Box2::new(Vec2::new(-100.0, -100.0), Vec2::new(100.0, 100.0)),
        });
        assert_eq!(foot.len(), distance.len());
        for (a, b) in distance.iter().zip(&foot) {
            assert!((a[2] - b[2]).abs() < 1e-6, "{a:?} against {b:?}");
        }
    }

    #[test]
    fn a_side_field_has_no_value_where_a_point_has_no_foot() {
        let field = TracedSideField {
            surface: tilted(),
            range: range(),
            against: SideMeasure::Foot {
                other: level(0.0),
                range: Box2::new(Vec2::new(-1.0, -1.0), Vec2::new(1.0, 1.0)),
            },
        };
        assert!(side_samples(&field).len() < SIDE_FIELD_U * SIDE_FIELD_V);
    }

    #[test]
    fn a_surface_on_the_other_has_no_side() {
        let field = TracedSideField {
            surface: level(0.0),
            range: range(),
            against: SideMeasure::Distance(level(0.0)),
        };
        assert!(side_samples(&field).is_empty());
    }

    #[test]
    fn a_line_around_a_cylinder_draws_a_circle() {
        let r = 2.0;
        let cylinder = Surface::Cylinder(Cylinder::new(frame(), r));
        let around = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0)));
        let value = TracedPCurve::new(cylinder, around, 0.0, TAU);
        assert_eq!(value.describe(), format!("line2 on cylinder r=2 over [0, {TAU}]"));
        let xyz = polyline(&value);
        assert!(xyz.len() / 3 > 2);
        for p in xyz.chunks(3) {
            let d = Vec3::from(<[f64; 3]>::try_from(p).expect("chunks of three coordinates")) - frame().origin();
            assert!((d.length() - r).abs() < 1e-12);
        }
    }

    #[test]
    #[should_panic(expected = "finite range")]
    fn a_reversed_range_is_a_bug() {
        TracedCurve::new(Curve::Circle(Circle::new(frame(), 1.0)), 1.0, 0.0);
    }
}
