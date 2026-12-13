//! The matrix of the questions of a curve lying on a surface and of two curves lying on each other within the
//! tolerance, over the kinds of curves and surfaces the kernel has as edges and faces: the curve lying on the surface
//! (or on the other curve) exactly; displaced along the normal by 0, 0.3, 0.9, 1.5 and 3 tolerances; lying on it over
//! a part only, entering and leaving the band; touching it in a point; crossing it at a flat angle. Each cell states
//! the verdict the tolerance model wants and the result the intersection gives, and run with `--nocapture` it prints
//! its cost (time and counters).
//!
//! The verdicts: within the tolerance over the whole range one section (overlap) over it and no point; beyond it
//! nothing; over a part one section that ends where the distance passes the tolerance, its ends within
//! [`END_ACCURACY`] of the tolerance in distance; a touch in a point one point `Tangential`; a flat crossing one point
//! `Transversal`.
//!
//! The curves of a cell follow a straight path in the parameter plane of the surface, displaced along its normal by
//! the offset of the situation ([`Situation::offset`]): fitted as NURBS curves far more accurately than the tolerance
//! ([`FIT_ERROR`]), as curves on a ruled strip through that NURBS curve (a curve on a surface that is not the surface
//! asked), and where the kind has one, as a line, a conic or a curve of a closed form displaced exactly.

use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI, TAU};
use std::sync::Arc;

use pm_geometry::test_support::blend_fixtures::{box_parts, circular, rim_parts, seeds};
use pm_geometry::{
    BlendStart, BlendSupport, BlendSurface, ChainPiece, Circle, Cone, Curve, CurveChain, CurveEval, Cylinder, Ellipse,
    ExtrusionSurface, Frame, GuidedLoftSurface, KnotVector, Law, Line, Line2, LoftAnchor, LoftBlend, LoftGuidance,
    LoftGuide, LoftSection, LoftSurface, NormalSide, NurbsCurve, NurbsSurface, PCurve, Plane, SectionMap, Sphere,
    SupportSide, Surface, SurfaceCurve, SurfaceEval, SweepSurface, Torus, Twist,
};
use pm_numerics::{Box2, Box3, FIT_ACCURACY, LINEAR_RESOLUTION, Vec2, Vec3, same_parameter, sin, sin_cos, sqrt};
use pm_trace::{Counter, Trace, TraceLevel, monotonic_clock};

use crate::surface_test_support::{box_blend, frame, rim_blend};
use crate::{
    Contact, CurveIntersection, CurveSurfaceIntersection, GeometricAlgorithmsBlendSurface, GeometricAlgorithmsCurve,
    GeometricAlgorithmsSurface, Hints, IntersectionError, PROJECTION_TARGET, SearchRegion,
};

/// The tolerance of the questions: an edge at the linear resolution against a face, which counts with the linear
/// resolution; their sum, as the questions of low dimension pass it.
pub(crate) const TOL: f64 = 2.0 * LINEAR_RESOLUTION;

/// How far the fitted curves of the matrix may lie from the curves they stand for: the accuracy of every fit of the
/// kernel, a twentieth of the tolerance, well inside the margins of the verdicts (a tenth of the tolerance at 0.9 and
/// half of it at 1.5).
const FIT_ERROR: f64 = FIT_ACCURACY;

/// How many spans the fits start from over [0, 1]; the fit refines where it needs. As few as a curve of an edge of a
/// few millimetres has, so that the cost of a cell is that of such an edge.
const FIT_SPANS: usize = 8;

/// How accurately the end of a section over a part states where the distance passes the tolerance: the target of the
/// root search on the distance and the error of the fit, each twice.
const END_ACCURACY: f64 = 2.0 * (PROJECTION_TARGET + FIT_ERROR);

/// Where the curve over a part enters and leaves the surface: on it over [`PART_FROM`, `PART_TO`], leaving by a cubic
/// on both sides.
const PART_FROM: f64 = 0.3;

/// See [`PART_FROM`].
const PART_TO: f64 = 0.7;

/// How far beyond [`PART_FROM`] and [`PART_TO`] the curve over a part stays within the tolerance, in its parameter:
/// the cubic reaches the tolerance there.
const PART_REACH: f64 = 0.05;

/// The rate of the parabola of a touch in a point at t = ½: about a tenth of a millimetre over a path of a few
/// millimetres, a zone of √(τ / rate) ≈ 0.014 about the touch.
const TOUCH_RATE: f64 = 0.1;

/// The rate of the flat crossing at t = ½: a hundredth of a millimetre over a path of a few millimetres, an angle of a
/// few thousandths, so that the band is a few thousandths of the path wide.
const CROSS_RATE: f64 = 0.01;

/// What lies between a curve of a cell and the surface (or the other curve).
#[derive(Clone, Copy, Debug)]
enum Situation {
    /// Displaced by this many tolerances along the normal: 0 lies on it.
    Off(f64),
    /// On it over [`PART_FROM`, `PART_TO`], leaving it on both sides.
    Part,
    /// Touching it at t = ½ from one side.
    Touch,
    /// Crossing it at t = ½ at a flat angle.
    Cross,
}

/// The situations of a cell of fitted curves, in the order of the table.
const SITUATIONS: [Situation; 8] = [
    Situation::Off(0.0),
    Situation::Off(0.3),
    Situation::Off(0.9),
    Situation::Off(1.5),
    Situation::Off(3.0),
    Situation::Part,
    Situation::Touch,
    Situation::Cross,
];

/// The displacements of a curve of a closed form, in tolerances.
const DISPLACEMENTS: [f64; 5] = [0.0, 0.3, 0.9, 1.5, 3.0];

impl Situation {
    /// The offset along the normal at t in [0, 1].
    fn offset(self, t: f64) -> f64 {
        let cube = |x: f64| x * x * x;
        match self {
            Situation::Off(k) => k * TOL,
            Situation::Part => {
                let rate = TOL / cube(PART_REACH);
                rate * cube((PART_FROM - t).max(0.0)) + rate * cube((t - PART_TO).max(0.0))
            }
            Situation::Touch => TOUCH_RATE * (t - 0.5) * (t - 0.5),
            Situation::Cross => CROSS_RATE * (t - 0.5),
        }
    }

    /// The parameters where the offset is not smooth, as breaks of the fit.
    fn kinks(self) -> Vec<f64> {
        match self {
            Situation::Part => vec![PART_FROM, PART_TO],
            Situation::Off(_) | Situation::Touch | Situation::Cross => Vec::new(),
        }
    }

    /// The verdict of the tolerance model ([`verdict`]).
    fn wanted(self) -> &'static str {
        match self {
            Situation::Off(k) if k < 1.0 => "whole",
            Situation::Off(_) => "none",
            Situation::Part => "part",
            Situation::Touch => "touch",
            Situation::Cross => "cross",
        }
    }

    fn name(self) -> String {
        match self {
            Situation::Off(k) => format!("off {k}"),
            Situation::Part => "part".to_string(),
            Situation::Touch => "touch".to_string(),
            Situation::Cross => "cross".to_string(),
        }
    }
}

/// A curve of a closed form on a surface, displaced by k tolerances along its normal, over its range; empty where it
/// has no displaced form.
type Natural = Box<dyn Fn(f64) -> Option<(Curve, (f64, f64))>>;

/// A surface of the matrix over a face, with a path in its parameter plane over t in [0, 1] (from, to), and the curves
/// of closed forms that lie on it.
pub(crate) struct Fixture {
    name: &'static str,
    pub(crate) surface: Surface,
    pub(crate) face: Box2,
    path: (Vec2, Vec2),
    natural: Vec<(&'static str, Natural)>,
}

impl Fixture {
    /// The point of the path at t displaced by `offset` along the normal.
    fn at(&self, t: f64, offset: f64) -> Vec3 {
        let (a, b) = self.path;
        let uv = a + (b - a) * t;
        self.surface.eval(uv.x, uv.y) + self.surface.normal(uv.x, uv.y) * offset
    }

    /// The normal of the surface at t on the path.
    fn normal(&self, t: f64) -> Vec3 {
        let (a, b) = self.path;
        let uv = a + (b - a) * t;
        self.surface.normal(uv.x, uv.y)
    }
}

/// The path from the fractions `from` to `to` of `face`.
fn path_in(face: Box2, from: (f64, f64), to: (f64, f64)) -> (Vec2, Vec2) {
    let at = |(x, y): (f64, f64)| {
        Vec2::new(
            face.min.x + (face.max.x - face.min.x) * x,
            face.min.y + (face.max.y - face.min.y) * y,
        )
    };
    (at(from), at(to))
}

/// The NURBS curve over [0, 1] through `point`, within [`FIT_ERROR`], with breaks also at `kinks`.
fn fitted(point: impl Fn(f64) -> Vec3, kinks: &[f64]) -> NurbsCurve {
    let mut breaks: Vec<f64> = (0..=FIT_SPANS).map(|i| i as f64 / FIT_SPANS as f64).collect();
    breaks.extend_from_slice(kinks);
    breaks.sort_by(f64::total_cmp);
    breaks.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
    let (curve, error) = NurbsCurve::fit(breaks, |t| Ok(point(t)), |_, x, y| x.dist(y)).expect("fits");
    assert!(error <= FIT_ERROR, "a fit within {FIT_ERROR}, got {error}");
    curve
}

/// The curve on a ruled strip from `curve` to `curve` moved by `across`, along its first rim: the points of `curve`,
/// as a curve on a surface other than the one asked.
fn on_strip(curve: &NurbsCurve, across: Vec3) -> Curve {
    let linear = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("knots"));
    let mut points = curve.points().to_vec();
    points.extend(curve.points().iter().map(|&p| p + across));
    let weights = if curve.is_rational() {
        let mut w = curve.weights().to_vec();
        w.extend_from_slice(curve.weights());
        w
    } else {
        Vec::new()
    };
    let strip = NurbsSurface::new(linear, Arc::clone(curve.knots()), points, weights).expect("a strip");
    Curve::Surface(Arc::new(SurfaceCurve::new(
        Surface::Nurbs(Arc::new(strip)),
        PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::Y)),
    )))
}

/// The circle about the z axis through the point of `surface` at (0, v) displaced by k tolerances along the normal:
/// a curve of a surface of revolution about z whose frame has its x axis along x.
fn about_axis(surface: &Surface, v: f64, k: f64) -> (Curve, (f64, f64)) {
    let q = surface.eval(0.0, v) + surface.normal(0.0, v) * (k * TOL);
    let circle = Circle::new(frame(Vec3::new(0.0, 0.0, q.z), Vec3::Z), q.x);
    (Curve::Circle(circle), (0.5, 2.5))
}

/// The line along `direction` through the point of `surface` at (u, v) displaced by k tolerances along the normal,
/// over [−reach, reach].
fn ruling(surface: &Surface, (u, v): (f64, f64), direction: Vec3, reach: f64, k: f64) -> (Curve, (f64, f64)) {
    let q = surface.eval(u, v) + surface.normal(u, v) * (k * TOL);
    (Curve::Line(Line::new(q, direction)), (-reach, reach))
}

fn plane() -> Fixture {
    let surface = Surface::Plane(Plane::new(frame(Vec3::ZERO, Vec3::Z)));
    let face = Box2::new(Vec2::new(-10.0, -10.0), Vec2::new(10.0, 10.0));
    let natural: Vec<(&'static str, Natural)> = vec![
        (
            "line",
            Box::new(|k| {
                let (a, b) = (Vec3::new(-4.0, -2.0, k * TOL), Vec3::new(4.0, 3.0, k * TOL));
                Some((
                    Curve::Line(Line::new(a, (b - a).normalized().expect("apart"))),
                    (0.0, a.dist(b)),
                ))
            }),
        ),
        (
            "circle",
            Box::new(|k| {
                let c = Circle::new(frame(Vec3::new(1.0, 0.5, k * TOL), Vec3::Z), 3.0);
                Some((Curve::Circle(c), (0.5, 2.5)))
            }),
        ),
        (
            "ellipse",
            Box::new(|k| {
                let e = Ellipse::new(frame(Vec3::new(1.0, 0.5, k * TOL), Vec3::Z), 4.0, 2.0);
                Some((Curve::Ellipse(e), (0.5, 2.5)))
            }),
        ),
    ];
    Fixture {
        name: "plane",
        surface,
        face,
        path: (Vec2::new(-4.0, -2.0), Vec2::new(4.0, 3.0)),
        natural,
    }
}

/// The radius of the cylinder of the matrix.
const RADIUS: f64 = 5.0;

/// The tilt of the plane of the ellipse on the cylinder against its cross section.
const TILT: f64 = 0.5;

fn cylinder() -> Fixture {
    let surface = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), RADIUS));
    let face = Box2::new(Vec2::new(0.0, -10.0), Vec2::new(TAU, 10.0));
    let s = surface.clone();
    let t = surface.clone();
    let natural: Vec<(&'static str, Natural)> = vec![
        ("line", Box::new(move |k| Some(ruling(&s, (1.0, 0.0), Vec3::Z, 4.0, k)))),
        ("circle", Box::new(move |k| Some(about_axis(&t, 2.0, k)))),
        (
            "ellipse",
            Box::new(|k| {
                let (s, c) = sin_cos(TILT);
                let normal = Vec3::new(0.0, s, c);
                let major = Vec3::new(0.0, c, -s);
                let r = RADIUS + k * TOL;
                let f = Frame::new(Vec3::ZERO, normal, major).expect("not parallel");
                Some((Curve::Ellipse(Ellipse::new(f, r / c, r)), (0.5, 2.5)))
            }),
        ),
    ];
    Fixture {
        name: "cylinder",
        surface,
        face,
        path: (Vec2::new(0.3, -4.0), Vec2::new(2.0, 5.0)),
        natural,
    }
}

fn cone() -> Fixture {
    let surface = Surface::Cone(Cone::new(frame(Vec3::ZERO, Vec3::Z), 4.0, 0.4));
    let face = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(TAU, 6.0));
    let s = surface.clone();
    Fixture {
        name: "cone",
        surface,
        face,
        path: (Vec2::new(0.3, 1.0), Vec2::new(2.5, 5.0)),
        natural: vec![("circle", Box::new(move |k| Some(about_axis(&s, 3.0, k))))],
    }
}

fn sphere() -> Fixture {
    let surface = Surface::Sphere(Sphere::new(frame(Vec3::ZERO, Vec3::Z), RADIUS));
    let face = Box2::new(Vec2::new(0.0, -FRAC_PI_2), Vec2::new(TAU, FRAC_PI_2));
    let s = surface.clone();
    Fixture {
        name: "sphere",
        surface,
        face,
        path: path_in(face, (0.05, 0.3), (0.4, 0.7)),
        natural: vec![("circle", Box::new(move |k| Some(about_axis(&s, 0.4, k))))],
    }
}

/// The radii of the torus of the matrix.
const TORUS: (f64, f64) = (10.0, 3.0);

fn torus() -> Fixture {
    let surface = Surface::Torus(Torus::new(frame(Vec3::ZERO, Vec3::Z), TORUS.0, TORUS.1));
    let face = Box2::new(Vec2::new(0.0, -PI), Vec2::new(TAU, PI));
    let s = surface.clone();
    let natural: Vec<(&'static str, Natural)> = vec![
        ("circle", Box::new(move |k| Some(about_axis(&s, 0.0, k)))),
        (
            "tube circle",
            Box::new(|k| {
                let f = Frame::new(Vec3::new(TORUS.0, 0.0, 0.0), Vec3::Y, Vec3::X).expect("not parallel");
                Some((Curve::Circle(Circle::new(f, TORUS.1 + k * TOL)), (0.5, 2.5)))
            }),
        ),
    ];
    Fixture {
        name: "torus",
        surface,
        face,
        path: path_in(face, (0.05, 0.3), (0.3, 0.6)),
        natural,
    }
}

fn nurbs() -> Fixture {
    let bump = |u: f64, v: f64| Ok(Vec3::new(u, v, 0.3 * sin(0.8 * u) * pm_numerics::cos(0.6 * v)));
    let breaks = vec![-3.0, -1.5, 0.0, 1.5, 3.0];
    let (s, _) = NurbsSurface::fit(breaks.clone(), breaks, [false; 2], bump).expect("smooth");
    let face = Box2::new(Vec2::new(-3.0, -3.0), Vec2::new(3.0, 3.0));
    Fixture {
        name: "nurbs",
        surface: Surface::Nurbs(Arc::new(s)),
        face,
        path: (Vec2::new(-2.5, -2.0), Vec2::new(2.5, 1.5)),
        natural: Vec::new(),
    }
}

fn extrusion() -> Fixture {
    let profile = Curve::Ellipse(Ellipse::new(frame(Vec3::ZERO, Vec3::Z), 3.0, 1.5));
    let surface = Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile, Vec3::Z)));
    let face = Box2::new(Vec2::new(0.0, -5.0), Vec2::new(TAU, 5.0));
    let s = surface.clone();
    Fixture {
        name: "extrusion",
        surface,
        face,
        path: (Vec2::new(0.3, -4.0), Vec2::new(2.5, 4.0)),
        natural: vec![("line", Box::new(move |k| Some(ruling(&s, (1.0, 0.0), Vec3::Z, 4.0, k))))],
    }
}

fn sweep() -> Fixture {
    let profile = Curve::Line(Line::new(Vec3::new(1.0, 0.0, -1.0), Vec3::Z));
    let spine = Curve::Line(Line::new(Vec3::ZERO, Vec3::Y));
    let sweep = SweepSurface::new(profile, spine, Vec3::Z, 0.0, Twist::Rate(0.3));
    Fixture {
        name: "sweep",
        surface: Surface::Sweep(Arc::new(sweep)),
        face: Box2::new(Vec2::new(0.0, 0.0), Vec2::new(2.0, 10.0)),
        path: (Vec2::new(0.2, 1.0), Vec2::new(1.8, 9.0)),
        natural: Vec::new(),
    }
}

/// A loft through a segment along x at y = −1 in z = 0, the lower arc of a circle of radius 1.4 in z = 1 and that of
/// an ellipse in z = 2.5 under a cubic map (as in the tests of the curve against a surface), with the arc of its
/// middle section as a curve of a closed form on it.
pub(crate) fn loft() -> Fixture {
    let segment = LoftSection::new(
        Curve::Line(Line::new(Vec3::new(-1.0, -1.0, 0.0), Vec3::X)),
        SectionMap::Affine {
            t_start: 0.0,
            t_end: 2.0,
        },
    );
    let arc = Curve::Circle(Circle::new(frame(Vec3::new(0.0, 0.0, 1.0), Vec3::Z), 1.4));
    let piece = (-3.0 * FRAC_PI_4, -FRAC_PI_4);
    let middle = LoftSection::new(
        arc.clone(),
        SectionMap::Affine {
            t_start: piece.0,
            t_end: piece.1,
        },
    );
    let ellipse = Curve::Ellipse(Ellipse::new(frame(Vec3::new(0.0, 0.2, 2.5), Vec3::Z), 1.8, 1.2));
    let (t_start, t_end) = (-5.0 * PI / 6.0, -PI / 6.0);
    let top = LoftSection::new(
        ellipse,
        SectionMap::Hermite {
            t_start,
            t_end,
            slope_start: 0.8 * (t_end - t_start),
            slope_end: 1.3 * (t_end - t_start),
        },
    );
    let loft = LoftSurface::new(vec![segment, middle, top], LoftBlend::new(&[0.0, 1.1, 2.4]));
    let face = loft.defined_range();
    Fixture {
        name: "loft",
        surface: Surface::Loft(Arc::new(loft)),
        face,
        path: path_in(face, (0.1, 0.1), (0.9, 0.9)),
        natural: vec![("circle", Box::new(move |k| (k == 0.0).then(|| (arc.clone(), piece))))],
    }
}

/// The segment from (0, 0, 0) to (2, 0, 0) and one at z = 4, its start guided along a circle of radius 3 in the
/// plane y = 0 and its end kept: a guided loft whose sides bend.
pub(crate) fn guided_loft() -> Fixture {
    let segment = |z: f64, x: f64| {
        LoftSection::new(
            Curve::Line(Line::new(Vec3::new(x, 0.0, z), Vec3::X)),
            SectionMap::Affine {
                t_start: 0.0,
                t_end: 2.0 - x,
            },
        )
    };
    let circle = Circle::new(
        Frame::new(Vec3::new(-3.0, 0.0, 0.0), -Vec3::Y, Vec3::X).expect("not parallel"),
        3.0,
    );
    let turn = 0.9;
    let arc = ChainPiece::new(Curve::Circle(circle), 0.0, turn, false);
    let top = arc.end();
    let chain = CurveChain::new(vec![arc], false);
    let (start, end) = chain.range();
    let loft = LoftSurface::new(
        vec![segment(0.0, 0.0), segment(top.z, top.x)],
        LoftBlend::new(&[0.0, top.z]),
    );
    let guide = LoftGuide {
        chain,
        parameters: vec![start, end],
        alone: None,
    };
    let kept = LoftAnchor::Kept(vec![Vec3::new(2.0, 0.0, 0.0), Vec3::new(2.0, 0.0, top.z)]);
    let guided = GuidedLoftSurface::new(
        loft,
        LoftGuidance::Span {
            anchors: vec![LoftAnchor::Guide(guide), kept],
            normals: vec![Vec3::Z; 2],
            between: [0, 1],
            fractions: [0.0, 1.0],
            map: pm_geometry::StretchMap::Affine,
        },
    );
    let face = guided.defined_range();
    Fixture {
        name: "guided loft",
        surface: Surface::GuidedLoft(Arc::new(guided)),
        face,
        path: path_in(face, (0.1, 0.1), (0.9, 0.9)),
        natural: Vec::new(),
    }
}

/// The half angle of the faces of the blends of the matrix about the middle of their cross sections, v = 0: a little
/// less than the eighth of a turn at which the contacts of a round between perpendicular supports lie.
const BLEND_HALF_ANGLE: f64 = 0.7;

/// The straight round of radius 2 between the planes y = 0 and z = 10 along x in [0, 10]: its centre line runs at
/// y = 2, z = 8.
fn straight_blend() -> Fixture {
    let surface = box_blend();
    let face = Box2::new(Vec2::new(1.0, -BLEND_HALF_ANGLE), Vec2::new(9.0, BLEND_HALF_ANGLE));
    let s = surface.clone();
    let natural: Vec<(&'static str, Natural)> = vec![
        (
            "line",
            Box::new(move |k| {
                let (u, v) = (5.0, (face.min.y + face.max.y) / 2.0);
                Some(ruling(&s, (u, v), Vec3::X, 3.0, k))
            }),
        ),
        (
            "circle",
            Box::new(|k| {
                let f = Frame::new(Vec3::new(5.0, 2.0, 8.0), Vec3::X, Vec3::Y).expect("not parallel");
                Some((Curve::Circle(Circle::new(f, 2.0 + k * TOL)), (1.7, 3.0)))
            }),
        ),
    ];
    Fixture {
        name: "blend straight",
        surface,
        face,
        path: path_in(face, (0.1, 0.2), (0.9, 0.8)),
        natural,
    }
}

/// The round of radius 1 along the rim of a cylinder of radius 5 at z = 3, over [0.5, 2] of the rim: a part of the
/// torus about z with radii 4 and 1 at z = 2.
fn rim_round() -> Fixture {
    let surface = rim_blend();
    let face = Box2::new(Vec2::new(0.6, -BLEND_HALF_ANGLE), Vec2::new(1.9, BLEND_HALF_ANGLE));
    let s = surface.clone();
    let natural: Vec<(&'static str, Natural)> = vec![(
        "circle",
        Box::new(move |k| {
            let v = (face.min.y + face.max.y) / 2.0;
            let q = s.eval(1.2, v) + s.normal(1.2, v) * (k * TOL);
            let r = sqrt(q.x * q.x + q.y * q.y);
            Some((
                Curve::Circle(Circle::new(frame(Vec3::new(0.0, 0.0, q.z), Vec3::Z), r)),
                (0.7, 1.8),
            ))
        }),
    )];
    Fixture {
        name: "blend rim",
        surface,
        face,
        path: path_in(face, (0.1, 0.2), (0.9, 0.8)),
        natural,
    }
}

fn fixtures() -> Vec<Fixture> {
    vec![
        plane(),
        cylinder(),
        cone(),
        sphere(),
        torus(),
        nurbs(),
        extrusion(),
        sweep(),
        loft(),
        guided_loft(),
        straight_blend(),
        rim_round(),
    ]
}

/// The cost of a question: its time in milliseconds and the counters of the search.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Cost {
    pub(crate) ms: f64,
    pub(crate) projections: u64,
    pub(crate) band_parts: u64,
    pub(crate) isolation_parts: u64,
    pub(crate) subdivision_pairs: u64,
    pub(crate) surface_evaluations: u64,
    pub(crate) curve_evaluations: u64,
}

/// `ask` with its cost.
pub(crate) fn costed<T>(ask: impl FnOnce() -> T) -> (T, Cost) {
    let start = monotonic_clock();
    let (x, record) = Trace::record(TraceLevel::Spans, "Matrix".to_string(), monotonic_clock, ask);
    let ms = (monotonic_clock() - start) as f64 / 1e6;
    let counters = record.expect("recorded").counters;
    let cost = Cost {
        ms,
        projections: counters.get(Counter::Projections),
        band_parts: counters.get(Counter::BandParts),
        isolation_parts: counters.get(Counter::IsolationParts),
        subdivision_pairs: counters.get(Counter::SubdivisionPairs),
        surface_evaluations: counters.get(Counter::SurfaceEvaluations),
        curve_evaluations: counters.get(Counter::CurveEvaluations),
    };
    (x, cost)
}

/// The name of the kind of a failure.
pub(crate) fn failure(e: &IntersectionError) -> &'static str {
    match e {
        IntersectionError::NotConverged(_) => "fails NotConverged",
        IntersectionError::Coincident(_) => "fails Coincident",
        IntersectionError::Tangential(_) => "fails Tangential",
        IntersectionError::Unsupported(_) => "fails Unsupported",
    }
}

/// The verdict of a result of a curve over `range` in `situation` (see the module): "whole", "none", "part", "touch",
/// "cross", or a description of anything else. A section over a part is "part" where its ends lie where the offset
/// passes the tolerance, within [`END_ACCURACY`].
fn verdict(sections: &[(f64, f64)], points: &[(f64, Contact)], range: (f64, f64), situation: Situation) -> String {
    match (sections, points) {
        ([], []) => "none".to_string(),
        ([(t0, t1)], []) if same_parameter(*t0, range.0) && same_parameter(*t1, range.1) => "whole".to_string(),
        ([(t0, t1)], []) => {
            let ends = [*t0, *t1].map(|t| (situation.offset(t) - TOL).abs());
            match situation {
                Situation::Part if ends.iter().all(|&e| e <= END_ACCURACY) => "part".to_string(),
                _ => format!(
                    "section [{t0:.4}, {t1:.4}] ends off by {:.1e}, {:.1e}",
                    ends[0], ends[1]
                ),
            }
        }
        ([], [(t, Contact::Tangential)]) => match situation {
            Situation::Touch if (t - 0.5).abs() <= sqrt(TOL / TOUCH_RATE) => "touch".to_string(),
            _ => format!("touch at {t:.4}"),
        },
        ([], [(t, Contact::Transversal)]) => match situation {
            Situation::Cross if (t - 0.5).abs() <= TOL / CROSS_RATE => "cross".to_string(),
            _ => format!("cross at {t:.4}"),
        },
        _ => {
            let kinds: String = points
                .iter()
                .map(|(_, c)| match c {
                    Contact::Tangential => 'T',
                    Contact::Transversal => 'X',
                })
                .collect();
            format!("{} sections, points {kinds}", sections.len())
        }
    }
}

/// The verdict of a curve against a surface.
fn surface_verdict(
    x: &Result<CurveSurfaceIntersection, IntersectionError>,
    range: (f64, f64),
    situation: Situation,
) -> String {
    match x {
        Err(e) => failure(e).to_string(),
        Ok(x) => {
            let sections: Vec<(f64, f64)> = x.sections.iter().map(|s| (s.t0, s.t1)).collect();
            let points: Vec<(f64, Contact)> = x.points.iter().map(|p| (p.t, p.contact)).collect();
            verdict(&sections, &points, range, situation)
        }
    }
}

/// The verdict of a curve against a curve.
fn curve_verdict(x: &Result<CurveIntersection, IntersectionError>, range: (f64, f64), situation: Situation) -> String {
    match x {
        Err(e) => failure(e).to_string(),
        Ok(x) => {
            let sections: Vec<(f64, f64)> = x.overlaps.iter().map(|o| (o.t0, o.t1)).collect();
            let points: Vec<(f64, Contact)> = x.points.iter().map(|p| (p.t, p.contact)).collect();
            verdict(&sections, &points, range, situation)
        }
    }
}

/// A cell of the matrix as measured: its name, the verdict wanted and the one given, and its cost.
struct Cell {
    name: String,
    wanted: &'static str,
    got: String,
    cost: Cost,
}

/// The class of a verdict that the matrix asserts: the verdict without the place of a point or the ends of a
/// section, which the verdict itself judges.
fn class(got: &str) -> &str {
    if let Some(at) = got.find(" at ") {
        return &got[..at + 3];
    }
    if got.starts_with("section [") {
        return "section";
    }
    got
}

/// The class of the verdict a cell gives today where it differs from the tolerance model, by the name of the cell
/// (fixture / row / situation); empty where it gives what the model wants. Each is a defect of the intersection:
///
/// - **The band fails on a torus over a part.** The NURBS curve that lies on a torus over a part and leaves it fails
///   with `NotConverged`.
/// - **A flat crossing of two curves is a touch** where the curves cross in space, not in a common plane (the helix
///   on a cylinder and a curve passing through it radially).
fn today(name: &str) -> Option<&'static str> {
    let parts: Vec<&str> = name.split(" / ").collect();
    let (fixture, row, situation) = match parts.as_slice() {
        [f, r, s] => (*f, *r, *s),
        [a, b] => (*a, *b, ""),
        [a] => (*a, "", ""),
        _ => panic!("a cell is named by its parts, got {name}"),
    };
    match (fixture, row, situation) {
        ("torus", "nurbs", "part") => Some("fails NotConverged"),
        ("helix on a cylinder", "nurbs", "cross") => Some("touch at"),
        _ => None,
    }
}

/// Prints the cells and asserts that each gives its verdict of today ([`today`]).
fn check(cells: &[Cell]) {
    print(cells);
    let changed: Vec<String> = cells
        .iter()
        .filter(|c| class(&c.got) != today(&c.name).unwrap_or(c.wanted))
        .map(|c| format!("{}: {} (today {})", c.name, c.got, today(&c.name).unwrap_or(c.wanted)))
        .collect();
    assert!(changed.is_empty(), "cells that changed: {changed:#?}");
}

/// Prints the cells as a table, one line per cell.
fn print(cells: &[Cell]) {
    for c in cells {
        let mark = if c.got == c.wanted { "right" } else { "WRONG" };
        eprintln!(
            "{:<44} {:<6} {:<5} {:<40} {:>9.3} ms  proj {:>5} band {:>5} iso {:>5} pairs {:>5} seval {:>7} ceval {:>7}",
            c.name,
            c.wanted,
            mark,
            c.got,
            c.cost.ms,
            c.cost.projections,
            c.cost.band_parts,
            c.cost.isolation_parts,
            c.cost.subdivision_pairs,
            c.cost.surface_evaluations,
            c.cost.curve_evaluations
        );
    }
}

/// Every cell of the curves on the surfaces of the matrix.
fn surface_cells() -> Vec<Cell> {
    let mut cells = Vec::new();
    for f in fixtures() {
        for situation in SITUATIONS {
            let nurbs = fitted(|t| f.at(t, situation.offset(t)), &situation.kinks());
            let strip = on_strip(&nurbs, f.normal(0.5));
            for (row, curve) in [("nurbs", Curve::Nurbs(Arc::new(nurbs))), ("on surface", strip)] {
                let (x, cost) = costed(|| curve.intersect_surface(&f.surface, 0.0, 1.0, f.face, TOL));
                cells.push(Cell {
                    name: format!("{} / {row} / {}", f.name, situation.name()),
                    wanted: situation.wanted(),
                    got: surface_verdict(&x, (0.0, 1.0), situation),
                    cost,
                });
            }
        }
        for (row, natural) in &f.natural {
            for k in DISPLACEMENTS {
                let Some((curve, (t0, t1))) = natural(k) else {
                    continue;
                };
                let situation = Situation::Off(k);
                let (x, cost) = costed(|| curve.intersect_surface(&f.surface, t0, t1, f.face, TOL));
                cells.push(Cell {
                    name: format!("{} / {row} / {}", f.name, situation.name()),
                    wanted: situation.wanted(),
                    got: surface_verdict(&x, (t0, t1), situation),
                    cost,
                });
            }
        }
    }
    cells
}

#[test]
fn the_matrix_of_curves_lying_on_surfaces() {
    let cells = surface_cells();
    check(&cells);
}

/// A curve × curve fixture: a base curve over [0, 1] with a unit vector across it at each parameter, along which
/// the other curve is displaced; and the curves of other representations that are the base curve displaced exactly.
struct CurveFixture {
    name: &'static str,
    base: Curve,
    /// The range of the base curve the fitted curves follow over [0, 1].
    range: (f64, f64),
    across: Box<dyn Fn(f64) -> Vec3>,
    natural: Vec<(&'static str, Natural)>,
}

fn curve_fixtures() -> Vec<CurveFixture> {
    let (a, b) = (Vec3::new(-4.0, -2.0, 1.0), Vec3::new(4.0, 3.0, 1.0));
    let direction = (b - a).normalized().expect("apart");
    let side = Vec3::Z.cross(direction);
    let line = CurveFixture {
        name: "line",
        base: Curve::Line(Line::new(a, direction)),
        range: (0.0, a.dist(b)),
        across: Box::new(move |_| side),
        natural: vec![(
            "nurbs line",
            Box::new(move |k| {
                let knots = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("knots"));
                let shift = side * (k * TOL);
                let c = NurbsCurve::new(knots, vec![a + shift, b + shift], Vec::new()).expect("a segment");
                Some((Curve::Nurbs(Arc::new(c)), (0.0, 1.0)))
            }),
        )],
    };
    let centre = Vec3::new(1.0, 0.5, 0.0);
    let circle = Curve::Circle(Circle::new(frame(centre, Vec3::Z), 3.0));
    let c = circle.clone();
    let quarter = CurveFixture {
        name: "circle",
        base: circle,
        range: (0.0, 1.0),
        across: Box::new(move |t| (c.eval(t) - centre).normalized().expect("off the centre")),
        natural: vec![(
            "rational arc",
            Box::new(move |k| {
                // The arc of the circle over the angles [0, 1] as one rational quadratic piece: its middle control
                // point where the tangents at the ends meet, its weight the cosine of half the angle.
                let r = 3.0 + k * TOL;
                let knots = Arc::new(KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("knots"));
                let (s, c) = sin_cos(1.0);
                let (sh, ch) = sin_cos(0.5);
                let points = vec![
                    centre + Vec3::new(r, 0.0, 0.0),
                    centre + Vec3::new(ch, sh, 0.0) * (r / ch),
                    centre + Vec3::new(c, s, 0.0) * r,
                ];
                let c = NurbsCurve::new(knots, points, vec![1.0, ch, 1.0]).expect("an arc");
                Some((Curve::Nurbs(Arc::new(c)), (0.0, 1.0)))
            }),
        )],
    };
    let cylinder = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), RADIUS));
    let helix = Curve::Surface(Arc::new(SurfaceCurve::new(
        cylinder.clone(),
        PCurve::Line2(Line2::new(Vec2::new(0.3, -4.0), Vec2::new(1.7, 9.0))),
    )));
    let h = helix.clone();
    let on_cylinder = CurveFixture {
        name: "helix on a cylinder",
        base: helix,
        range: (0.0, 1.0),
        across: Box::new(move |t| {
            let p = h.eval(t);
            Vec3::new(p.x, p.y, 0.0).normalized().expect("off the axis")
        }),
        natural: Vec::new(),
    };
    vec![line, quarter, on_cylinder]
}

/// Every cell of the curves against curves of the matrix: the base curve over [0, 1] against the fitted NURBS curve
/// of each situation (the base curve displaced across it by the offset), and against the curves of other
/// representations.
fn curve_cells() -> Vec<Cell> {
    let mut cells = Vec::new();
    for f in curve_fixtures() {
        for situation in SITUATIONS {
            let (r0, r1) = f.range;
            let other = fitted(
                |t| {
                    let s = r0 + (r1 - r0) * t;
                    f.base.eval(s) + (f.across)(s) * situation.offset(t)
                },
                &situation.kinks(),
            );
            let other = Curve::Nurbs(Arc::new(other));
            let (x, cost) = costed(|| other.intersect_curve(&f.base, 0.0, 1.0, r0, r1, TOL));
            cells.push(Cell {
                name: format!("{} / nurbs / {}", f.name, situation.name()),
                wanted: situation.wanted(),
                got: curve_verdict(&x, (0.0, 1.0), situation),
                cost,
            });
        }
        for (row, natural) in &f.natural {
            for k in DISPLACEMENTS {
                let Some((curve, (s0, s1))) = natural(k) else {
                    continue;
                };
                let situation = Situation::Off(k);
                let (x, cost) = costed(|| curve.intersect_curve(&f.base, s0, s1, f.range.0, f.range.1, TOL));
                cells.push(Cell {
                    name: format!("{} / {row} / {}", f.name, situation.name()),
                    wanted: situation.wanted(),
                    got: curve_verdict(&x, (s0, s1), situation),
                    cost,
                });
            }
        }
    }
    cells
}

#[test]
fn the_matrix_of_curves_lying_on_curves() {
    let cells = curve_cells();
    check(&cells);
}

/// The blend of the radius `radius` between `left` and `right` along `edge` over [t0, t1], started at the edge with
/// the parameters `seeds` of edge(t0) on both, its centre on the first pair of sides of the normals that has a cross
/// section and its contact with `right` above the plane z = 0 (the round at the foot of a wall on that plane, not
/// below it on the continuation of the wall).
pub(crate) fn blend_between(
    (left, right): (&Surface, &Surface),
    edge: &Curve,
    (t0, t1): (f64, f64),
    seeds: [Vec2; 2],
    radius: f64,
) -> BlendSurface {
    let sides = [NormalSide::Negative, NormalSide::Positive];
    for a in sides {
        for b in sides {
            let blend = <BlendSurface as GeometricAlgorithmsBlendSurface>::new(
                BlendSupport::Surface(left.clone(), a),
                BlendSupport::Surface(right.clone(), b),
                circular(Law::Constant(radius)),
                edge.clone(),
                t0,
                t1,
                BlendStart::Edge(seeds),
            );
            let inner = (t0 + (t1 - t0) / 8.0, t1 - (t1 - t0) / 8.0);
            let Ok(blend) = blend else {
                continue;
            };
            if blend.contact_pcurves(SupportSide::Left, inner.0, inner.1).is_err() {
                continue;
            }
            if let Ok((_, on_right, _)) = blend.contact_pcurves(SupportSide::Right, inner.0, inner.1) {
                let uv = pm_geometry::PCurveEval::eval(&on_right, (t0 + t1) / 2.0);
                if right.eval(uv.x, uv.y).z > 1e-3 {
                    return blend;
                }
            }
        }
    }
    panic!("a blend between the supports along {edge}")
}

/// A blend of the matrix on its supports: the blend, the side of its support of the cells, that support over its
/// face, and the range of the edge the contact curves are asked over.
pub(crate) struct OnSupport {
    pub(crate) name: &'static str,
    pub(crate) blend: BlendSurface,
    pub(crate) side: SupportSide,
    pub(crate) support: Surface,
    pub(crate) support_face: Box2,
    pub(crate) range: (f64, f64),
}

/// The blends whose contact curves lie on their supports: a plane (the round of the edge of a box), a cylinder (the
/// round of the rim of a cylinder), a loft and a sweep (each the round at its foot on the plane z = 0).
pub(crate) fn on_supports() -> Vec<OnSupport> {
    let wide = Box2::new(Vec2::new(-20.0, -20.0), Vec2::new(20.0, 20.0));
    let (front, top, edge) = box_parts();
    let box_round = blend_between((&front, &top), &edge, (0.0, 10.0), seeds(&front, &top, &edge, 0.0), 2.0);
    let (mantle, rim_top, rim) = rim_parts();
    let rim_round = blend_between(
        (&mantle, &rim_top),
        &rim,
        (0.5, 2.0),
        seeds(&mantle, &rim_top, &rim, 0.5),
        1.0,
    );
    let ground = Surface::Plane(Plane::new(frame(Vec3::ZERO, Vec3::Z)));
    let loft = loft().surface;
    let foot = Curve::Line(Line::new(Vec3::new(-1.0, -1.0, 0.0), Vec3::X));
    let at = |s: &Surface, p: Vec3| s.uv_of(p, Vec2::ZERO).expect("an analytic support");
    let loft_round = blend_between(
        (&ground, &loft),
        &foot,
        (0.2, 1.8),
        [at(&ground, foot.eval(0.2)), Vec2::new(0.1, 0.0)],
        0.2,
    );
    let profile = Curve::Line(Line::new(Vec3::new(6.0, 0.0, -1.0), Vec3::Z));
    let spine = Curve::Circle(Circle::new(frame(Vec3::ZERO, Vec3::Z), 5.0));
    let sweep = Surface::Sweep(Arc::new(SweepSurface::new(
        profile,
        spine,
        Vec3::Z,
        0.0,
        Twist::Rate(0.0),
    )));
    let ring = Curve::Circle(Circle::new(frame(Vec3::ZERO, Vec3::Z), 6.0));
    let sweep_round = blend_between(
        (&ground, &sweep),
        &ring,
        (0.3, 1.3),
        [at(&ground, ring.eval(0.3)), Vec2::new(1.0, 0.3)],
        0.5,
    );
    vec![
        OnSupport {
            name: "plane",
            blend: box_round,
            side: SupportSide::Right,
            support: top,
            support_face: wide,
            range: (1.0, 9.0),
        },
        OnSupport {
            name: "cylinder",
            blend: rim_round,
            side: SupportSide::Left,
            support: mantle,
            support_face: Box2::new(Vec2::new(0.0, -10.0), Vec2::new(TAU, 10.0)),
            range: (0.6, 1.9),
        },
        OnSupport {
            name: "loft",
            blend: loft_round,
            side: SupportSide::Right,
            support: loft,
            support_face: Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 2.4)),
            range: (0.4, 1.6),
        },
        OnSupport {
            name: "sweep",
            blend: sweep_round,
            side: SupportSide::Right,
            support: sweep,
            support_face: Box2::new(Vec2::new(0.0, 0.0), Vec2::new(3.0, TAU)),
            range: (0.45, 1.15),
        },
    ]
}

/// The half width in v of the faces of the blends of the situations: most of the circle of the cross section about
/// its middle, so that it holds both contacts at any angle of the supports.
const BLEND_FACE_V: f64 = 2.0;

/// The cells of the situations that started the matrix: the contact curve of a blend on its support, as a curve on
/// the blend against the support and as a curve on the support against the blend; the cross curve that two consecutive
/// pieces of a blend share, as a curve on one against the other surface and against the curve on the other; and two
/// edges along one intersection curve, traced over overlapping ranges, against each other and against the surfaces.
fn situation_cells() -> Vec<Cell> {
    let mut cells = Vec::new();
    let whole = Situation::Off(0.0);
    for s in on_supports() {
        let (u0, u1) = s.range;
        let (on_blend, on_support, _) = s.blend.contact_pcurves(s.side, u0, u1).expect("contact curves");
        let blend = Surface::Blend(Arc::new(s.blend.clone()));
        let blend_face = Box2::new(Vec2::new(u0 - 0.1, -BLEND_FACE_V), Vec2::new(u1 + 0.1, BLEND_FACE_V));
        let on_blend = Curve::Surface(Arc::new(SurfaceCurve::new(blend.clone(), on_blend)));
        let on_support = Curve::Surface(Arc::new(SurfaceCurve::new(s.support.clone(), on_support)));
        let (x, cost) = costed(|| on_blend.intersect_surface(&s.support, u0, u1, s.support_face, TOL));
        cells.push(Cell {
            name: format!("contact on the blend / {} support", s.name),
            wanted: whole.wanted(),
            got: surface_verdict(&x, (u0, u1), whole),
            cost,
        });
        let (x, cost) = costed(|| on_support.intersect_surface(&blend, u0, u1, blend_face, TOL));
        cells.push(Cell {
            name: format!("contact on the {} support / blend", s.name),
            wanted: whole.wanted(),
            got: surface_verdict(&x, (u0, u1), whole),
            cost,
        });
    }
    // The cost of a curve lying on a procedural surface over 100 mm: a line along the round of the edge of a box of
    // that length, an edge of a body on the round; and a NURBS curve along an extruded ellipse and along a twisted
    // sweep, each over 100 mm.
    let (front, top, edge) = box_parts();
    let long = blend_between(
        (&front, &top),
        &edge,
        (0.0, 100.0),
        seeds(&front, &top, &edge, 0.0),
        2.0,
    );
    let long = Surface::Blend(Arc::new(long));
    let line = Curve::Line(Line::new(long.eval(0.0, 0.0), Vec3::X));
    let face = Box2::new(Vec2::new(0.0, -BLEND_FACE_V), Vec2::new(100.0, BLEND_FACE_V));
    let (x, cost) = costed(|| line.intersect_surface(&long, 0.0, 100.0, face, TOL));
    cells.push(Cell {
        name: "a line of 100 mm on a round".to_string(),
        wanted: whole.wanted(),
        got: surface_verdict(&x, (0.0, 100.0), whole),
        cost,
    });
    let profile = Curve::Ellipse(Ellipse::new(frame(Vec3::ZERO, Vec3::Z), 3.0, 1.5));
    let extruded = Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile, Vec3::Z)));
    let twisted = Surface::Sweep(Arc::new(SweepSurface::new(
        Curve::Line(Line::new(Vec3::new(1.0, 0.0, -1.0), Vec3::Z)),
        Curve::Line(Line::new(Vec3::ZERO, Vec3::Y)),
        Vec3::Z,
        0.0,
        Twist::Rate(0.03),
    )));
    for (name, surface, from, to, face) in [
        (
            "an extrusion",
            &extruded,
            Vec2::new(0.5, -50.0),
            Vec2::new(0.5, 50.0),
            Box2::new(Vec2::new(0.0, -60.0), Vec2::new(TAU, 60.0)),
        ),
        (
            "a sweep",
            &twisted,
            Vec2::new(1.0, 0.0),
            Vec2::new(1.0, 100.0),
            Box2::new(Vec2::new(0.0, -1.0), Vec2::new(2.0, 101.0)),
        ),
    ] {
        let curve = Curve::Nurbs(Arc::new(fitted(
            |t| {
                let uv = from + (to - from) * t;
                surface.eval(uv.x, uv.y)
            },
            &[],
        )));
        let (x, cost) = costed(|| curve.intersect_surface(surface, 0.0, 1.0, face, TOL));
        cells.push(Cell {
            name: format!("a curve of 100 mm on {name}"),
            wanted: whole.wanted(),
            got: surface_verdict(&x, (0.0, 1.0), whole),
            cost,
        });
    }
    // Two consecutive pieces of the round of the edge of a box, over [0, 5] and [5, 10], and their common cross
    // section at x = 5 as a curve on each, over the angles of the face of the round.
    let (front, top, edge) = box_parts();
    let piece = |t0: f64, t1: f64| {
        let b = blend_between((&front, &top), &edge, (t0, t1), seeds(&front, &top, &edge, t0), 2.0);
        Surface::Blend(Arc::new(b))
    };
    let (first, second) = (piece(0.0, 5.0), piece(5.0, 10.0));
    let across = |s: &Surface| {
        Curve::Surface(Arc::new(SurfaceCurve::new(
            s.clone(),
            PCurve::Line2(Line2::new(Vec2::new(5.0, 0.0), Vec2::Y)),
        )))
    };
    let (on_first, on_second) = (across(&first), across(&second));
    let range = (-BLEND_HALF_ANGLE, BLEND_HALF_ANGLE);
    let face_of_second = Box2::new(Vec2::new(5.0, -BLEND_FACE_V), Vec2::new(10.0, BLEND_FACE_V));
    let (x, cost) = costed(|| on_first.intersect_surface(&second, range.0, range.1, face_of_second, TOL));
    cells.push(Cell {
        name: "cross curve on one piece / the next piece".to_string(),
        wanted: whole.wanted(),
        got: surface_verdict(&x, range, whole),
        cost,
    });
    let (x, cost) = costed(|| on_first.intersect_curve(&on_second, range.0, range.1, range.0, range.1, TOL));
    cells.push(Cell {
        name: "cross curve on one piece / on the next".to_string(),
        wanted: whole.wanted(),
        got: curve_verdict(&x, range, whole),
        cost,
    });
    // The ellipse where a tilted plane cuts a cylinder, traced over the halves u in [0, π] and [π/2, 3π/2] of the
    // cylinder: two edges along one intersection curve, overlapping over a quarter of the cylinder.
    let cylinder = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), RADIUS));
    let tilted = Surface::Plane(Plane::new(frame(Vec3::ZERO, Vec3::new(-0.5, 0.0, 1.0))));
    let branch = |u0: f64, u1: f64| {
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(-20.0, -20.0), Vec2::new(20.0, 20.0)),
            uv_b: Box2::new(Vec2::new(u0, -10.0), Vec2::new(u1, 10.0)),
            space: Box3::new(Vec3::new(-10.0, -10.0, -10.0), Vec3::new(10.0, 10.0, 10.0)),
        };
        let x = tilted
            .intersect(&cylinder, &region, &Hints::default(), TOL)
            .expect("an ellipse");
        assert_eq!(x.branches.len(), 1, "one arc of the ellipse: {x:?}");
        x.branches[0].clone()
    };
    let (a, b) = (branch(0.0, PI), branch(FRAC_PI_2, 3.0 * FRAC_PI_2));
    for (name, surface, face) in [
        (
            "plane",
            &tilted,
            Box2::new(Vec2::new(-20.0, -20.0), Vec2::new(20.0, 20.0)),
        ),
        (
            "cylinder",
            &cylinder,
            Box2::new(Vec2::new(0.0, -10.0), Vec2::new(TAU, 10.0)),
        ),
    ] {
        let (x, cost) = costed(|| a.curve.intersect_surface(surface, a.t0, a.t1, face, TOL));
        cells.push(Cell {
            name: format!("intersection curve / its {name}"),
            wanted: whole.wanted(),
            got: surface_verdict(&x, (a.t0, a.t1), whole),
            cost,
        });
    }
    let (x, cost) = costed(|| a.curve.intersect_curve(&b.curve, a.t0, a.t1, b.t0, b.t1, TOL));
    // The overlap of the two arcs runs from where the second begins on the first to where the first ends, each an end
    // of a range.
    let got = match &x {
        Ok(x) if x.points.is_empty() && x.overlaps.len() == 1 => {
            let o = &x.overlaps[0];
            let ends = [
                a.curve.eval(a.t0),
                a.curve.eval(a.t1),
                b.curve.eval(b.t0),
                b.curve.eval(b.t1),
            ];
            let at_an_end = |t: f64| ends.iter().any(|e| a.curve.eval(t).dist(*e) < TOL);
            if at_an_end(o.t0) && at_an_end(o.t1) && !same_parameter(o.t0, o.t1) {
                "overlap".to_string()
            } else {
                format!("overlap [{}, {}] of [{}, {}]", o.t0, o.t1, a.t0, a.t1)
            }
        }
        _ => curve_verdict(&x, (a.t0, a.t1), whole),
    };
    cells.push(Cell {
        name: "two edges along one intersection curve".to_string(),
        wanted: "overlap",
        got,
        cost,
    });
    cells
}

#[test]
fn the_matrix_of_the_situations_of_blends_and_intersections() {
    let cells = situation_cells();
    check(&cells);
}
