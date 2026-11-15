//! The matrix of the questions between two surfaces that touch along a curve, lie on each other over a region, touch
//! in a point or cross at a flat angle, decided within the tolerance: per pair of kinds the exact position and the
//! position displaced by 0.3, 0.9, 1.5 and 3 tolerances, apart (+) and into each other (−). Each cell states the
//! verdict the tolerance model wants and the result the intersection of the two surfaces gives, and run with
//! `--nocapture` it prints its cost (time and counters).
//!
//! The verdicts, as counts of what the result holds: `nT` n tangential branches, `nX` n transversal branches, `nP` n
//! isolated points `Touching` that no hint gave, `region` a region where the surfaces lie on each other, `nU` n
//! undecided regions, `none` nothing; or the failure. The model wants, for surfaces touching along a curve, one
//! tangential branch while the displacement is within the tolerance, nothing beyond it apart, and two crossings beyond
//! it into each other (the distance across the touch then falls below −τ between two crossings of zero, the band of
//! each lying on its side); for surfaces touching in a point, one point within the tolerance, nothing apart and one
//! small closed crossing into each other; for surfaces lying on each other a region within the tolerance and nothing
//! beyond it; a flat crossing stays a crossing.
//!
//! The procedural cells are those the sewing of a round asks (13.11 of the design of the arrangement): a blend surface
//! against each kind of its support, the support as the blend knows it (the same value) and moved along its normal at
//! the middle of the contact (another value, decided by measuring); two blend surfaces of neighbouring pieces at the
//! cross circle they share at a joint of their chain; a corner sphere and the rounds beside it; a blend that runs out
//! against its supports; and the same set of points under two values of the surface.

use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::sync::Arc;

use pm_geometry::{
    BlendSection, BlendStart, BlendSupport, BlendSurface, Circle, Cone, Curve, CurveEval, Cylinder, Ellipse,
    ExtrusionSurface, Frame, Law, Line, NormalSide, NurbsSurface, PCurveEval, Plane, Sphere, SupportSide, Surface,
    SurfaceEval, SweepSurface, Torus, Twist,
};
use pm_numerics::{Box2, Box3, Transform, Vec2, Vec3, sin, sin_cos, sqrt, tan};

use crate::blend_build::tests::tubes_in_a_t;
use crate::lying_tests::{Cost, OnSupport, TOL, blend_between, costed, failure, guided_loft, on_supports};
use crate::surface_test_support::{frame, plane};
use crate::{
    Contact, GeometricAlgorithmsBlendSurface, GeometricAlgorithmsSurface, Hints, IntersectionError, PointKind,
    SearchRegion, SurfaceIntersection,
};

/// The displacements of a cell, in tolerances: positive apart, negative into each other.
const SHIFTS: [f64; 9] = [0.0, 0.3, -0.3, 0.9, -0.9, 1.5, -1.5, 3.0, -3.0];

/// The margin of the region of a blend beyond its band on each side, as a fraction of the width of the band: as the
/// sewing asks a piece (the band of a piece with half its width on each side).
const BAND_MARGIN: f64 = 0.5;

/// How the two surfaces of a cell lie, for its verdict.
#[derive(Clone, Copy, Debug)]
enum Kind {
    /// Touching along a curve at displacement 0.
    AlongCurve,
    /// Touching along a curve that lies on the rim of both regions, each surface on its side of it: beyond the
    /// tolerance there is nothing either way.
    AlongRim,
    /// Touching in a point at displacement 0.
    AtPoint,
    /// Lying on each other at displacement 0.
    Lying,
    /// Lying on each other over a part and leaving the other surface: crossing it when displaced into each other.
    LyingOverPart,
}

impl Kind {
    /// The verdict the tolerance model wants at the displacement of `k` tolerances.
    fn wanted(self, k: f64) -> &'static str {
        let within = k.abs() < 1.0;
        match self {
            Kind::AlongCurve if within => "1T",
            Kind::AlongCurve if k > 0.0 => "none",
            Kind::AlongCurve => "2X",
            Kind::AlongRim if within => "1T",
            Kind::AlongRim => "none",
            Kind::AtPoint if within => "1P",
            Kind::AtPoint if k > 0.0 => "none",
            Kind::AtPoint => "1X",
            Kind::Lying if within => "region",
            Kind::Lying => "none",
            Kind::LyingOverPart if within => "region",
            Kind::LyingOverPart if k > 0.0 => "none",
            Kind::LyingOverPart => "1X",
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

/// The verdict of a result, see the module.
fn verdict(x: &Result<SurfaceIntersection, IntersectionError>) -> String {
    let x = match x {
        Err(e) => return failure(e).to_string(),
        Ok(x) => x,
    };
    let tangential = x.branches.iter().filter(|b| b.contact == Contact::Tangential).count();
    let transversal = x.branches.len() - tangential;
    let touching = x
        .points
        .iter()
        .filter(|p| p.kind == PointKind::Touching && p.hint.is_none())
        .count();
    let mut parts = Vec::new();
    if !x.regions.is_empty() {
        parts.push("region".to_string());
    }
    for (n, mark) in [
        (tangential, "T"),
        (transversal, "X"),
        (touching, "P"),
        (x.uncertain.len(), "U"),
    ] {
        if n > 0 {
            parts.push(format!("{n}{mark}"));
        }
    }
    if parts.is_empty() {
        "none".to_string()
    } else {
        parts.join(" ")
    }
}

/// The cell of `a` against `b` over `region` without hints.
fn ask(name: String, wanted: &'static str, a: &Surface, b: &Surface, region: &SearchRegion) -> Cell {
    let (x, cost) = costed(|| a.intersect(b, region, &Hints::default(), TOL));
    Cell {
        name,
        wanted,
        got: verdict(&x),
        cost,
    }
}

/// The name of a displacement of `k` tolerances.
fn shift_name(k: f64) -> String {
    if k == 0.0 {
        "exact".to_string()
    } else {
        format!("{k:+}")
    }
}

/// The verdict a cell gives today where it differs from the tolerance model, by the name of the cell (pair /
/// displacement); empty where it gives what the model wants. Each is a defect of the intersection:
///
/// - **A blend against its procedural support** (extrusion, loft, guided loft, sweep), the support as the blend knows
///   it: undecided (`U`), the subdivision runs along the contact curve, which no construction gives the search, to its
///   limit. Displaced, the same or worse: no band on the general way.
/// - **A blend against its analytic support displaced near the tolerance**: the touch or the crossings with an
///   undecided region beside them, or only that region: the implicit way leaves the zone beside a touch undecided.
/// - **Two rounds at the joint of their chain**: undecided along the cross circle both share there, on the rim of
///   both regions.
/// - **An isolated touch displaced into the other surface within the tolerance** (−0.9): the small loop of the exact
///   crossing besides the point; at −1.5 on a torus a second point besides the loop.
/// - **A plane touching a cone along a generator, displaced within the tolerance**: nothing apart, crossings and
///   undecided regions into it; exact, the closed form through the apex decides.
/// - **NURBS without a construction** touching a plane along a line, lying on it over a part, and a NURBS against its
///   refinement: undecided, failures `Tangential` or `Coincident`, or crossings where the surfaces lie on each other.
/// - **A circle swept along its axis against its cylinder**: two tangential branches instead of a region, undecided
///   displaced; lying on a plane: undecided.
/// - **Two rounds of a corner over their bands alone**: nothing, where they touch at the corner both regions share.
fn today(name: &str) -> Option<&'static str> {
    match name {
        "blend / its cone support / -0.9" => Some("1T 1U"),
        "blend / its cone support / -1.5" => Some("2X 7U"),
        "blend / its cylinder support / -0.9" => Some("1T 1U"),
        "blend / its cylinder support / -1.5" => Some("2X 1U"),
        "blend / its extrusion support / +0.3" => Some("1U"),
        "blend / its extrusion support / +0.9" => Some("1U"),
        "blend / its extrusion support / +1.5" => Some("1U"),
        "blend / its extrusion support / +3" => Some("29U"),
        "blend / its extrusion support / -0.3" => Some("1U"),
        "blend / its extrusion support / -0.9" => Some("1U"),
        "blend / its extrusion support / -1.5" => Some("1U"),
        "blend / its extrusion support / -3" => Some("1U"),
        "blend / its extrusion support / exact" => Some("1U"),
        "blend / its guided loft support / +0.3" => Some("1U"),
        "blend / its guided loft support / +0.9" => Some("1U"),
        "blend / its guided loft support / +1.5" => Some("1U"),
        "blend / its guided loft support / -0.3" => Some("1U"),
        "blend / its guided loft support / -0.9" => Some("1U"),
        "blend / its guided loft support / -1.5" => Some("1U"),
        "blend / its guided loft support / -3" => Some("1U"),
        "blend / its guided loft support / exact" => Some("1U"),
        "blend / its loft support / +0.3" => Some("1U"),
        "blend / its loft support / +0.9" => Some("1U"),
        "blend / its loft support / -0.3" => Some("1X 1U"),
        "blend / its loft support / -0.9" => Some("1X 1U"),
        "blend / its loft support / -1.5" => Some("5X 14U"),
        "blend / its loft support / exact" => Some("1U"),
        "blend / its sweep support / +0.3" => Some("1U"),
        "blend / its sweep support / +0.9" => Some("1U"),
        "blend / its sweep support / +1.5" => Some("1U"),
        "blend / its sweep support / +3" => Some("1U"),
        "blend / its sweep support / -0.3" => Some("1U"),
        "blend / its sweep support / -0.9" => Some("1U"),
        "blend / its sweep support / -1.5" => Some("1U"),
        "blend / its sweep support / -3" => Some("1U"),
        "blend / its sweep support / exact" => Some("1U"),
        "blend / its torus support / +1.5" => Some("1U"),
        "blend / its torus support / -0.9" => Some("1T 1U"),
        "blend / its torus support / -1.5" => Some("1U"),
        "blend / its torus support / -3" => Some("1U"),
        "cylinder / sphere beside it / -0.9" => Some("1X 1P"),
        "nurbs / its refinement / +0.3" => Some("1U"),
        "nurbs / its refinement / +0.9" => Some("1U"),
        "nurbs / its refinement / +1.5" => Some("1U"),
        "nurbs / its refinement / +3" => Some("1U"),
        "nurbs / its refinement / -0.3" => Some("1U"),
        "nurbs / its refinement / -0.9" => Some("1U"),
        "nurbs / its refinement / -1.5" => Some("1U"),
        "nurbs / its refinement / -3" => Some("1U"),
        "nurbs / its refinement / exact" => Some("1U"),
        "nurbs lying on a plane over a part / plane / +0.3" => Some("fails Coincident"),
        "nurbs lying on a plane over a part / plane / +0.9" => Some("fails Coincident"),
        "nurbs lying on a plane over a part / plane / -0.3" => Some("1T 1X 2U"),
        "nurbs lying on a plane over a part / plane / -0.9" => Some("1T 1X"),
        "nurbs lying on a plane over a part / plane / exact" => Some("fails Tangential"),
        "nurbs parabolic cylinder / plane / +0.3" => Some("1U"),
        "nurbs parabolic cylinder / plane / +0.9" => Some("none"),
        "nurbs parabolic cylinder / plane / -0.3" => Some("2X 1U"),
        "nurbs parabolic cylinder / plane / -0.9" => Some("fails Tangential"),
        "nurbs parabolic cylinder / plane / exact" => Some("1U"),
        "nurbs paraboloid / plane / -0.9" => Some("1X 1P"),
        "plane / cone lying on it along a generator / +0.9" => Some("none"),
        "plane / cone lying on it along a generator / -0.9" => Some("2X 2U"),
        "round along x / round along y at the corner, margin 0" => Some("none"),
        "straight round / rim round at their joint / +0.3" => Some("1U"),
        "straight round / rim round at their joint / +0.9" => Some("1U"),
        "straight round / rim round at their joint / -0.3" => Some("1U"),
        "straight round / rim round at their joint / -0.9" => Some("1U"),
        "straight round / rim round at their joint / exact" => Some("1U"),
        "torus / plane at its outer equator / -0.9" => Some("1X 1P"),
        "torus / plane at its outer equator / -1.5" => Some("1X 2P"),
        "twisted sweep of a circle / its cylinder / +0.3" => Some("2T 1U"),
        "twisted sweep of a circle / its cylinder / +0.9" => Some("2T"),
        "twisted sweep of a circle / its cylinder / +1.5" => Some("1U"),
        "twisted sweep of a circle / its cylinder / +3" => Some("1U"),
        "twisted sweep of a circle / its cylinder / -0.3" => Some("2T 1U"),
        "twisted sweep of a circle / its cylinder / -0.9" => Some("2T"),
        "twisted sweep of a circle / its cylinder / -1.5" => Some("1U"),
        "twisted sweep of a circle / its cylinder / -3" => Some("1U"),
        "twisted sweep of a circle / its cylinder / exact" => Some("2T"),
        "twisted sweep of a circle / the plane it stands on / +0.3" => Some("2U"),
        "twisted sweep of a circle / the plane it stands on / +0.9" => Some("2U"),
        "twisted sweep of a circle / the plane it stands on / -0.3" => Some("2X 2U"),
        "twisted sweep of a circle / the plane it stands on / -0.9" => Some("3X 2U"),
        "twisted sweep of a circle / the plane it stands on / exact" => Some("2U"),
        _ => None,
    }
}

/// Prints the cells and asserts that each gives its verdict of today ([`today`]).
fn check(cells: &[Cell]) {
    print(cells);
    let changed: Vec<String> = cells
        .iter()
        .filter(|c| c.got != today(&c.name).unwrap_or(c.wanted))
        .map(|c| format!("{}: {} (today {})", c.name, c.got, today(&c.name).unwrap_or(c.wanted)))
        .collect();
    assert!(changed.is_empty(), "cells that changed: {changed:#?}");
}

/// Prints the cells as a table, one line per cell.
fn print(cells: &[Cell]) {
    for c in cells {
        let mark = if c.got == c.wanted { "right" } else { "WRONG" };
        eprintln!(
            "{:<58} {:<6} {:<5} {:<22} {:>10.3} ms  proj {:>6} band {:>5} iso {:>6} pairs {:>6} seval {:>8} ceval {:>7}",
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

/// The rectangle [u0, u1] × [v0, v1].
fn rect((u0, u1): (f64, f64), (v0, v1): (f64, f64)) -> Box2 {
    Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1))
}

/// The cube of half side `r` about the origin.
fn cube(r: f64) -> Box3 {
    Box3::new(Vec3::new(-r, -r, -r), Vec3::new(r, r, r))
}

/// The cylinder of radius `r` about the axis through `origin` along `axis`.
fn cylinder(origin: Vec3, axis: Vec3, r: f64) -> Surface {
    Surface::Cylinder(Cylinder::new(frame(origin, axis), r))
}

/// The sphere of radius `r` about `centre`.
fn sphere(centre: Vec3, r: f64) -> Surface {
    Surface::Sphere(Sphere::new(frame(centre, Vec3::Z), r))
}

/// The torus about z through `centre` with the radii of the matrix of the curves.
fn torus(centre: Vec3) -> Surface {
    Surface::Torus(Torus::new(frame(centre, Vec3::Z), 10.0, 3.0))
}

/// One period in u and v on a torus or a sphere, one period in u and `v` on a cylinder or a cone.
fn around(v: (f64, f64)) -> Box2 {
    rect((0.0, TAU), v)
}

/// The whole of a sphere.
const SPHERE_RANGE: (f64, f64) = (-FRAC_PI_2, FRAC_PI_2);

/// The radius of the cylinders of the analytic cells.
const RADIUS: f64 = 5.0;

/// A pair of analytic surfaces at a displacement d (in model units, positive apart), with its search region.
type Placed = Box<dyn Fn(f64) -> (Surface, Surface, SearchRegion)>;

/// The pairs of analytic surfaces that touch along a curve, in a point, or lie on each other, with how.
fn analytic_pairs() -> Vec<(&'static str, Kind, Placed)> {
    let half_angle: f64 = 0.5;
    let apex_z = -2.0 / tan(half_angle);
    vec![
        (
            "plane / cylinder lying on it",
            Kind::AlongCurve,
            Box::new(|d| {
                let region = SearchRegion {
                    uv_a: rect((-8.0, 8.0), (-8.0, 8.0)),
                    uv_b: around((-6.0, 6.0)),
                    space: cube(12.0),
                };
                (
                    plane(Vec3::ZERO, Vec3::Z),
                    cylinder(Vec3::new(0.0, 0.0, RADIUS + d), Vec3::X, RADIUS),
                    region,
                )
            }),
        ),
        (
            "cylinder / cylinder outside",
            Kind::AlongCurve,
            Box::new(|d| {
                let region = SearchRegion {
                    uv_a: around((-6.0, 6.0)),
                    uv_b: around((-6.0, 6.0)),
                    space: cube(15.0),
                };
                (
                    cylinder(Vec3::ZERO, Vec3::Z, RADIUS),
                    cylinder(Vec3::new(RADIUS + 3.0 + d, 0.0, 0.0), Vec3::Z, 3.0),
                    region,
                )
            }),
        ),
        (
            "cylinder / cylinder inside",
            Kind::AlongCurve,
            Box::new(|d| {
                let region = SearchRegion {
                    uv_a: around((-6.0, 6.0)),
                    uv_b: around((-6.0, 6.0)),
                    space: cube(15.0),
                };
                (
                    cylinder(Vec3::ZERO, Vec3::Z, RADIUS),
                    cylinder(Vec3::new(RADIUS - 3.0 - d, 0.0, 0.0), Vec3::Z, 3.0),
                    region,
                )
            }),
        ),
        (
            "cylinder / torus at its outer equator",
            Kind::AlongCurve,
            Box::new(|d| {
                let region = SearchRegion {
                    uv_a: around((-5.0, 5.0)),
                    uv_b: around((-PI, PI)),
                    space: cube(16.0),
                };
                (cylinder(Vec3::ZERO, Vec3::Z, 13.0 + d), torus(Vec3::ZERO), region)
            }),
        ),
        (
            "sphere / cone it lies in",
            Kind::AlongCurve,
            Box::new(move |d| {
                let cone = Cone::new(frame(Vec3::ZERO, Vec3::Z), 2.0, half_angle);
                let centre = 3.0;
                let r = (centre - apex_z) * sin(half_angle) - d;
                let region = SearchRegion {
                    uv_a: around(SPHERE_RANGE),
                    uv_b: around((cone.apex_v(), 12.0)),
                    space: cube(14.0),
                };
                (sphere(Vec3::new(0.0, 0.0, centre), r), Surface::Cone(cone), region)
            }),
        ),
        (
            "plane / cone lying on it along a generator",
            Kind::AlongCurve,
            Box::new(|d| {
                let alpha: f64 = 0.4;
                let (s, c) = sin_cos(alpha);
                let cone = Cone::new(frame(Vec3::new(0.0, 0.0, d), Vec3::new(c, 0.0, s)), 0.0, alpha);
                let region = SearchRegion {
                    uv_a: rect((-10.0, 10.0), (-10.0, 10.0)),
                    uv_b: around((1.0, 8.0)),
                    space: cube(12.0),
                };
                (plane(Vec3::ZERO, Vec3::Z), Surface::Cone(cone), region)
            }),
        ),
        (
            "plane / torus lying on it",
            Kind::AlongCurve,
            Box::new(|d| {
                let region = SearchRegion {
                    uv_a: rect((-15.0, 15.0), (-15.0, 15.0)),
                    uv_b: around((-PI, PI)),
                    space: cube(16.0),
                };
                (plane(Vec3::ZERO, Vec3::Z), torus(Vec3::new(0.0, 0.0, 3.0 + d)), region)
            }),
        ),
        (
            "sphere / cylinder of equal radius about it",
            Kind::AlongCurve,
            Box::new(|d| {
                let region = SearchRegion {
                    uv_a: around(SPHERE_RANGE),
                    uv_b: around((-6.0, 6.0)),
                    space: cube(12.0),
                };
                (
                    sphere(Vec3::ZERO, RADIUS),
                    cylinder(Vec3::ZERO, Vec3::Z, RADIUS + d),
                    region,
                )
            }),
        ),
        (
            "sphere / plane it lies on",
            Kind::AtPoint,
            Box::new(|d| {
                let region = SearchRegion {
                    uv_a: around(SPHERE_RANGE),
                    uv_b: rect((-10.0, 10.0), (-10.0, 10.0)),
                    space: cube(12.0),
                };
                (
                    sphere(Vec3::new(0.0, 0.0, RADIUS + d), RADIUS),
                    plane(Vec3::ZERO, Vec3::Z),
                    region,
                )
            }),
        ),
        (
            "sphere / sphere inside it",
            Kind::AtPoint,
            Box::new(|d| {
                let region = SearchRegion {
                    uv_a: around(SPHERE_RANGE),
                    uv_b: around(SPHERE_RANGE),
                    space: cube(8.0),
                };
                (
                    sphere(Vec3::ZERO, RADIUS),
                    sphere(Vec3::new(RADIUS - 2.0 - d, 0.0, 0.0), 2.0),
                    region,
                )
            }),
        ),
        (
            "cylinder / sphere beside it",
            Kind::AtPoint,
            Box::new(|d| {
                let region = SearchRegion {
                    uv_a: around((-6.0, 6.0)),
                    uv_b: around(SPHERE_RANGE),
                    space: cube(12.0),
                };
                (
                    cylinder(Vec3::ZERO, Vec3::Z, RADIUS),
                    sphere(Vec3::new(RADIUS + 2.0 + d, 0.0, 0.0), 2.0),
                    region,
                )
            }),
        ),
        (
            "torus / plane at its outer equator",
            Kind::AtPoint,
            Box::new(|d| {
                let region = SearchRegion {
                    uv_a: around((-PI, PI)),
                    uv_b: rect((-15.0, 15.0), (-15.0, 15.0)),
                    space: cube(16.0),
                };
                (torus(Vec3::ZERO), plane(Vec3::new(13.0 + d, 0.0, 0.0), Vec3::X), region)
            }),
        ),
        (
            "plane / plane of another frame",
            Kind::Lying,
            Box::new(|d| {
                let other = Frame::new(Vec3::new(3.0, -2.0, d), -Vec3::Z, Vec3::new(1.0, 1.0, 0.0)).expect("a frame");
                let region = SearchRegion {
                    uv_a: rect((-8.0, 8.0), (-8.0, 8.0)),
                    uv_b: rect((-6.0, 9.0), (-7.0, 5.0)),
                    space: cube(12.0),
                };
                (plane(Vec3::ZERO, Vec3::Z), Surface::Plane(Plane::new(other)), region)
            }),
        ),
        (
            "cylinder / cylinder of another frame",
            Kind::Lying,
            Box::new(|d| {
                let other = Frame::new(Vec3::new(0.0, 0.0, 4.0), -Vec3::Z, Vec3::Y).expect("a frame");
                let region = SearchRegion {
                    uv_a: around((-6.0, 6.0)),
                    uv_b: around((-3.0, 8.0)),
                    space: cube(12.0),
                };
                (
                    cylinder(Vec3::ZERO, Vec3::Z, RADIUS),
                    Surface::Cylinder(Cylinder::new(other, RADIUS + d)),
                    region,
                )
            }),
        ),
        (
            "cylinder / extrusion of its circle",
            Kind::Lying,
            Box::new(|d| {
                let circle = Curve::Circle(Circle::new(frame(Vec3::new(0.0, 0.0, -2.0), Vec3::Z), RADIUS + d));
                let region = SearchRegion {
                    uv_a: around((-6.0, 6.0)),
                    uv_b: around((-3.0, 6.0)),
                    space: cube(12.0),
                };
                (
                    cylinder(Vec3::ZERO, Vec3::Z, RADIUS),
                    Surface::Extrusion(Arc::new(ExtrusionSurface::new(circle, Vec3::Z))),
                    region,
                )
            }),
        ),
    ]
}

/// The cells of the analytic pairs at every displacement.
fn analytic_cells() -> Vec<Cell> {
    let mut cells = Vec::new();
    for (name, kind, placed) in analytic_pairs() {
        for k in SHIFTS {
            let (a, b, region) = placed(k * TOL);
            cells.push(ask(
                format!("{name} / {}", shift_name(k)),
                kind.wanted(k),
                &a,
                &b,
                &region,
            ));
        }
    }
    cells
}

#[test]
fn the_matrix_of_analytic_surfaces_touching_or_lying_on_each_other() {
    check(&analytic_cells());
}

/// The NURBS surface over [−5, 5]² of the graph z = f(x, y), fitted over a few spans; exact where f is a polynomial of
/// at most the degree of the fit.
fn graph(f: impl Fn(f64, f64) -> f64, breaks: Vec<f64>) -> Surface {
    let (s, _) =
        NurbsSurface::fit(breaks.clone(), breaks, [false; 2], |x, y| Ok(Vec3::new(x, y, f(x, y)))).expect("smooth");
    Surface::Nurbs(Arc::new(s))
}

/// The breaks of the graphs: four spans over [−5, 5].
fn graph_breaks() -> Vec<f64> {
    vec![-5.0, -2.5, 0.0, 2.5, 5.0]
}

/// The radius of curvature of the parabolic graphs at their touch.
const GRAPH_RADIUS: f64 = 25.0;

/// The rate of the cubic by which the graph that lies on a plane over x ≤ 0 leaves it.
const LIFT_RATE: f64 = 0.01;

/// The cells of the procedural surfaces without a construction: NURBS graphs touching a plane along a line and in a
/// point, a NURBS graph and its refinement, one lying on a plane over a part, and a flat crossing of a planar NURBS.
fn nurbs_cells() -> Vec<Cell> {
    let region = SearchRegion {
        uv_a: rect((-5.0, 5.0), (-5.0, 5.0)),
        uv_b: rect((-6.0, 6.0), (-6.0, 6.0)),
        space: cube(8.0),
    };
    let ground = |d: f64| plane(Vec3::new(0.0, 0.0, -d), Vec3::Z);
    let parabolic = graph(|x, _| x * x / (2.0 * GRAPH_RADIUS), graph_breaks());
    let paraboloid = graph(|x, y| (x * x + y * y) / (2.0 * GRAPH_RADIUS), graph_breaks());
    let lifting = graph(|x, _| LIFT_RATE * x.max(0.0) * x.max(0.0) * x.max(0.0), graph_breaks());
    let mut cells = Vec::new();
    for (name, kind, surface) in [
        ("nurbs parabolic cylinder / plane", Kind::AlongCurve, &parabolic),
        ("nurbs paraboloid / plane", Kind::AtPoint, &paraboloid),
        (
            "nurbs lying on a plane over a part / plane",
            Kind::LyingOverPart,
            &lifting,
        ),
    ] {
        for k in SHIFTS {
            let name = format!("{name} / {}", shift_name(k));
            cells.push(ask(name, kind.wanted(k), surface, &ground(k * TOL), &region));
        }
    }
    let cubic = |x: f64, y: f64| 0.01 * (x * x * x - 3.0 * x * y * y) + 0.02 * y * y;
    let coarse = graph(cubic, vec![-5.0, 0.0, 5.0]);
    for k in SHIFTS {
        let fine = graph(move |x, y| cubic(x, y) + k * TOL, graph_breaks());
        let name = format!("nurbs / its refinement / {}", shift_name(k));
        cells.push(ask(name, Kind::Lying.wanted(k), &coarse, &fine, &region));
    }
    let flat = graph(|x, _| 1e-3 * x, vec![-5.0, 5.0]);
    cells.push(ask(
        "planar nurbs / plane at a flat angle".to_string(),
        "1X",
        &flat,
        &ground(0.0),
        &region,
    ));
    cells
}

#[test]
fn the_matrix_of_nurbs_surfaces_touching_or_lying_on_a_plane() {
    check(&nurbs_cells());
}

/// The cells of flat crossings of analytic surfaces: two planes at a thousandth of a radian, and a plane through the
/// line along which a cylinder lies on it turned about that line by a hundredth, which cuts the cylinder there and
/// again a fiftieth of a millimetre away (far outside the band of each, τ / sin θ).
fn flat_cells() -> Vec<Cell> {
    let mut cells = Vec::new();
    let (s, c) = sin_cos(1e-3);
    let region = SearchRegion {
        uv_a: rect((-8.0, 8.0), (-8.0, 8.0)),
        uv_b: rect((-8.0, 8.0), (-8.0, 8.0)),
        space: cube(12.0),
    };
    cells.push(ask(
        "plane / plane at a flat angle".to_string(),
        "1X",
        &plane(Vec3::ZERO, Vec3::Z),
        &plane(Vec3::ZERO, Vec3::new(0.0, s, c)),
        &region,
    ));
    let (s, c) = sin_cos(1e-2);
    let region = SearchRegion {
        uv_a: rect((-8.0, 8.0), (-8.0, 8.0)),
        uv_b: around((-6.0, 6.0)),
        space: cube(12.0),
    };
    cells.push(ask(
        "plane turned about the line of a cylinder lying on it".to_string(),
        "2X",
        &plane(Vec3::ZERO, Vec3::new(0.0, s, c)),
        &cylinder(Vec3::new(0.0, 0.0, RADIUS), Vec3::X, RADIUS),
        &region,
    ));
    cells
}

#[test]
fn the_matrix_of_flat_crossings() {
    check(&flat_cells());
}

/// The range of the parameters of `blend` that holds its band between its contact curves over [u0, u1], with a margin
/// of [`BAND_MARGIN`] of its width on each side, as the sewing asks a piece.
fn band(blend: &BlendSurface, range: (f64, f64)) -> Box2 {
    band_with(blend, range, BAND_MARGIN)
}

/// The range of [`band`] with the margin `margin` of the width of the band on each side.
fn band_with(blend: &BlendSurface, (u0, u1): (f64, f64), margin: f64) -> Box2 {
    let mut v = (f64::INFINITY, f64::NEG_INFINITY);
    for side in [SupportSide::Left, SupportSide::Right] {
        let (on_blend, _, _) = blend.contact_pcurves(side, u0, u1).expect("contact curves");
        for i in 0..=8 {
            let p = on_blend.eval(u0 + (u1 - u0) * f64::from(i) / 8.0);
            v = (v.0.min(p.y), v.1.max(p.y));
        }
    }
    let margin = margin * (v.1 - v.0);
    rect((u0, u1), (v.0 - margin, v.1 + margin))
}

/// The search region of a blend over its band and another surface over `other`: the space of both over them.
fn region_with(blend: &Surface, band: Box2, other: &Surface, uv: Box2) -> SearchRegion {
    SearchRegion {
        uv_a: band,
        uv_b: uv,
        space: blend.bounding_box(band).union(&other.bounding_box(uv)).expanded(1.0),
    }
}

/// The blends on a cone, a torus, an extrusion and a guided loft, each the round at its foot on the plane z = 0, in
/// the form of the blends of the matrix of the curves ([`on_supports`]).
fn more_supports() -> Vec<OnSupport> {
    let ground = plane(Vec3::ZERO, Vec3::Z);
    let at = |s: &Surface, p: Vec3, face: Box2| s.project(p, face).0;
    let cone = Surface::Cone(Cone::new(frame(Vec3::ZERO, Vec3::Z), 4.0, 0.4));
    let cone_face = around((-1.0, 6.0));
    let foot = Curve::Circle(Circle::new(frame(Vec3::ZERO, Vec3::Z), 4.0));
    let cone_round = blend_between(
        (&ground, &cone),
        &foot,
        (0.3, 1.3),
        [
            at(&ground, foot.eval(0.3), rect((-20.0, 20.0), (-20.0, 20.0))),
            at(&cone, foot.eval(0.3), cone_face),
        ],
        0.5,
    );
    let torus = torus(Vec3::new(0.0, 0.0, 1.5));
    let torus_face = around((-PI, PI));
    let reach = 10.0 + sqrt(3.0 * 3.0 - 1.5 * 1.5);
    let ring = Curve::Circle(Circle::new(frame(Vec3::ZERO, Vec3::Z), reach));
    let torus_round = blend_between(
        (&ground, &torus),
        &ring,
        (0.3, 1.4),
        [
            at(&ground, ring.eval(0.3), rect((-20.0, 20.0), (-20.0, 20.0))),
            at(&torus, ring.eval(0.3), torus_face),
        ],
        0.5,
    );
    let ellipse = Curve::Ellipse(Ellipse::new(frame(Vec3::ZERO, Vec3::Z), 3.0, 1.5));
    let extrusion = Surface::Extrusion(Arc::new(ExtrusionSurface::new(ellipse.clone(), Vec3::Z)));
    let extrusion_face = around((-1.0, 5.0));
    let extrusion_round = blend_between(
        (&ground, &extrusion),
        &ellipse,
        (0.3, 1.5),
        [
            at(&ground, ellipse.eval(0.3), rect((-20.0, 20.0), (-20.0, 20.0))),
            at(&extrusion, ellipse.eval(0.3), extrusion_face),
        ],
        0.3,
    );
    let guided = guided_loft();
    let segment = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    let guided_round = blend_between(
        (&ground, &guided.surface),
        &segment,
        (0.3, 1.7),
        [
            at(&ground, segment.eval(0.3), rect((-20.0, 20.0), (-20.0, 20.0))),
            at(&guided.surface, segment.eval(0.3), guided.face),
        ],
        0.2,
    );
    vec![
        OnSupport {
            name: "cone",
            blend: cone_round,
            side: SupportSide::Right,
            support: cone,
            support_face: cone_face,
            range: (0.4, 1.2),
        },
        OnSupport {
            name: "torus",
            blend: torus_round,
            side: SupportSide::Right,
            support: torus,
            support_face: torus_face,
            range: (0.4, 1.2),
        },
        OnSupport {
            name: "extrusion",
            blend: extrusion_round,
            side: SupportSide::Right,
            support: extrusion,
            support_face: extrusion_face,
            range: (0.4, 1.4),
        },
        OnSupport {
            name: "guided loft",
            blend: guided_round,
            side: SupportSide::Right,
            support: guided.surface,
            support_face: guided.face,
            range: (0.4, 1.6),
        },
    ]
}

/// The cells of a blend against its support: the support as the blend knows it, and moved by each displacement along
/// its normal at the middle of the contact curve, away from the blend for a positive one. A support of another kind
/// than a plane moved so lies off its old place by the displacement times the cosine of the angle between its normal
/// there and at the middle, which over the contact curves of the matrix stays above 0.9: the verdicts at 0.9 and 1.5
/// tolerances hold.
fn support_cells() -> Vec<Cell> {
    let mut cells = Vec::new();
    for s in on_supports().into_iter().chain(more_supports()) {
        let (u0, u1) = s.range;
        let band = band(&s.blend, s.range);
        let blend = Surface::Blend(Arc::new(s.blend.clone()));
        let middle = (u0 + u1) / 2.0;
        let (on_blend, on_support, _) = s.blend.contact_pcurves(s.side, u0, u1).expect("contact curves");
        let (p, q) = (on_support.eval(middle), on_blend.eval(middle));
        let contact = s.support.eval(p.x, p.y);
        let normal = s.support.normal(p.x, p.y);
        // The blend lies on the side of the support towards the middle of its band.
        let inside = blend.eval(middle, (band.min.y + band.max.y) / 2.0) - contact;
        let away = if normal.dot(inside) > 0.0 { -normal } else { normal };
        debug_assert!(blend.eval(q.x, q.y).dist(contact) < 1e-4, "the contact curves meet");
        for k in SHIFTS {
            let moved = if k == 0.0 {
                s.support.clone()
            } else {
                s.support.transformed(&Transform::from_translation(away * (k * TOL)))
            };
            let region = region_with(&blend, band, &moved, s.support_face);
            let name = format!("blend / its {} support / {}", s.name, shift_name(k));
            cells.push(ask(name, Kind::AlongCurve.wanted(k), &blend, &moved, &region));
        }
    }
    cells
}

#[test]
fn the_matrix_of_blends_against_their_supports() {
    check(&support_cells());
}

/// The blend of the radius `r` between `left` and `right`, both with their centre on the negative side of the normal,
/// along `edge` over [t0, t1], started at the edge, its data over three lengths of the range beyond each end.
fn round(left: &Surface, right: &Surface, edge: &Curve, (t0, t1): (f64, f64), r: f64) -> Surface {
    let at = |s: &Surface| s.uv_of(edge.eval(t0), Vec2::ZERO).expect("an analytic support");
    let blend = <BlendSurface as GeometricAlgorithmsBlendSurface>::new(
        BlendSupport::Surface(left.clone(), NormalSide::Negative),
        BlendSupport::Surface(right.clone(), NormalSide::Negative),
        Arc::new(BlendSection::Circular(Law::Constant(r))),
        edge.clone(),
        t0,
        t1,
        BlendStart::Edge([at(left), at(right)]),
    )
    .expect("a cross section everywhere");
    let reach = 3.0 * (t1 - t0);
    Surface::Blend(Arc::new(blend.extended(t0 - reach, t1 + reach)))
}

/// The band of a blend surface over [u0, u1], see [`band`].
fn band_of(s: &Surface, range: (f64, f64)) -> Box2 {
    band_of_with(s, range, BAND_MARGIN)
}

/// The band of a blend surface over [u0, u1] with the margin `margin`, see [`band_with`].
fn band_of_with(s: &Surface, range: (f64, f64), margin: f64) -> Box2 {
    let Surface::Blend(b) = s else {
        panic!("a blend surface")
    };
    band_with(b, range, margin)
}

/// The cells of two blends at the cross circle they share at a joint of their chain, of a corner sphere and the
/// rounds beside it, of a blend that runs out against its supports, and of the same set of points under two values.
fn joint_cells() -> Vec<Cell> {
    let mut cells = Vec::new();
    // The round of radius 1 along the rim of a cylinder of radius 5 about z under its top z = 3, over a quarter of
    // the rim from u = 0, and the round of the edge of the plane x = 5 that continues the mantle tangentially at u = 0
    // with the top, along −y from there: both cross sections at the joint are the circle of radius 1 about (4, 0, 2)
    // in the plane y = 0, each piece on its side of it. Displaced, the straight round has the radius 1 + d about the
    // same centre line, between the planes x = 5 + d and z = 3 + d.
    let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
    let mantle = cylinder(Vec3::ZERO, Vec3::Z, RADIUS);
    let rim = Curve::Circle(Circle::new(frame(Vec3::new(0.0, 0.0, 3.0), Vec3::Z), RADIUS));
    let rim_range = (0.0, FRAC_PI_2);
    let rim_round = round(&mantle, &top, &rim, rim_range, 1.0);
    let rim_band = band_of(&rim_round, rim_range);
    for k in SHIFTS {
        let d = k * TOL;
        let wall = plane(Vec3::new(RADIUS + d, 0.0, 0.0), Vec3::X);
        let roof = plane(Vec3::new(0.0, 0.0, 3.0 + d), Vec3::Z);
        let edge = Curve::Line(Line::new(Vec3::new(RADIUS + d, 0.0, 3.0 + d), -Vec3::Y));
        let straight_range = (0.0, 5.0);
        let straight = round(&roof, &wall, &edge, straight_range, 1.0 + d);
        let region = SearchRegion {
            uv_a: band_of(&straight, straight_range),
            uv_b: rim_band,
            space: cube(10.0),
        };
        let name = format!("straight round / rim round at their joint / {}", shift_name(k));
        cells.push(ask(name, Kind::AlongRim.wanted(k), &straight, &rim_round, &region));
    }
    // The corner of the box x, y, z ≤ 0 rounded with radius 2: the rounds of its edges along x and y from x = −2 and
    // y = −2 on, and the octant of the sphere about (−2, −2, −2) between them. The sphere touches each round along its
    // cross circle there, a rim of both; the two rounds touch at (−2, −2, 0) only, a corner of both.
    let r = 2.0;
    let (fx, fy, fz) = (
        plane(Vec3::ZERO, Vec3::X),
        plane(Vec3::ZERO, Vec3::Y),
        plane(Vec3::ZERO, Vec3::Z),
    );
    let range = (r, 10.0);
    let along_x = round(&fy, &fz, &Curve::Line(Line::new(Vec3::ZERO, -Vec3::X)), range, r);
    let along_y = round(&fz, &fx, &Curve::Line(Line::new(Vec3::ZERO, -Vec3::Y)), range, r);
    let corner = sphere(Vec3::new(-r, -r, -r), r);
    let octant = rect((0.0, FRAC_PI_2), (0.0, FRAC_PI_2));
    for (name, round, wanted) in [("x", &along_x, "1T"), ("y", &along_y, "1T")] {
        let region = region_with(round, band_of(round, range), &corner, octant);
        cells.push(ask(
            format!("round along {name} / corner sphere"),
            wanted,
            round,
            &corner,
            &region,
        ));
    }
    // Over their bands alone the rounds meet at that point; with the margins of the sewing beyond their contact curves
    // also along the arc of the ellipse in the plane x = y where the cylinders of equal radius cross, which starts there.
    for (margin, wanted) in [(0.0, "1P"), (BAND_MARGIN, "1X")] {
        let region = SearchRegion {
            uv_a: band_of_with(&along_x, range, margin),
            uv_b: band_of_with(&along_y, range, margin),
            space: cube(12.0),
        };
        cells.push(ask(
            format!("round along x / round along y at the corner, margin {margin}"),
            wanted,
            &along_x,
            &along_y,
            &region,
        ));
    }
    // A ball between two tubes in a T, which runs out at both ends where the tubes touch, against each tube.
    let tubes = tubes_in_a_t(7.25, 10.0);
    let range = tubes.range();
    let blend = Surface::Blend(Arc::new(tubes.clone()));
    for side in [SupportSide::Left, SupportSide::Right] {
        let support = tubes.support(side).surface().clone();
        let v = rect((0.0, TAU), (-20.0, 20.0));
        let u = (range.0 + 1e-3, range.1 - 1e-3);
        let region = region_with(&blend, band(&tubes, u), &support, v);
        cells.push(ask(
            format!("blend running out / its {side:?} tube"),
            "1T",
            &blend,
            &support,
            &region,
        ));
    }
    // The same set of points under two values: a sweep of a line twisted about its spine, and the sweep of another
    // piece of the same line along the same motion; and a circle swept along its axis with a twist, against the
    // cylinder it sweeps.
    let spine = Curve::Line(Line::new(Vec3::ZERO, Vec3::Y));
    let twisted = |origin: Vec3| {
        Surface::Sweep(Arc::new(SweepSurface::new(
            Curve::Line(Line::new(origin, Vec3::Z)),
            spine.clone(),
            Vec3::Z,
            0.0,
            Twist::Rate(0.3),
        )))
    };
    let (first, second) = (twisted(Vec3::new(1.0, 0.0, -1.0)), twisted(Vec3::new(1.0, 0.0, 0.5)));
    for (name, uv_b) in [
        ("whole", rect((-1.5, 0.5), (1.0, 9.0))),
        ("part", rect((-0.5, 1.5), (1.0, 9.0))),
    ] {
        let uv_a = rect((0.0, 2.0), (1.0, 9.0));
        let region = region_with(&first, uv_a, &second, uv_b);
        let region = SearchRegion { uv_a, ..region };
        cells.push(ask(
            format!("twisted sweep / its twin over the {name}"),
            "region",
            &first,
            &second,
            &region,
        ));
    }
    let tube = Surface::Sweep(Arc::new(SweepSurface::new(
        Curve::Circle(Circle::new(frame(Vec3::ZERO, Vec3::Y), 3.0)),
        spine.clone(),
        Vec3::Z,
        0.0,
        Twist::Rate(0.3),
    )));
    for k in SHIFTS {
        let region = region_with(
            &tube,
            rect((0.0, TAU), (1.0, 9.0)),
            &cylinder(Vec3::ZERO, Vec3::Y, 3.0),
            around((0.0, 10.0)),
        );
        let name = format!("twisted sweep of a circle / its cylinder / {}", shift_name(k));
        cells.push(ask(
            name,
            Kind::Lying.wanted(k),
            &tube,
            &cylinder(Vec3::ZERO, Vec3::Y, 3.0 + k * TOL),
            &region,
        ));
    }
    // The tube of radius 1 along y swept with a twist, lying on the plane z = 0, against that plane.
    let lying = Surface::Sweep(Arc::new(SweepSurface::new(
        Curve::Circle(Circle::new(frame(Vec3::new(0.0, 0.0, 1.0), Vec3::Y), 1.0)),
        Curve::Line(Line::new(Vec3::new(0.0, 0.0, 1.0), Vec3::Y)),
        Vec3::Z,
        0.0,
        Twist::Rate(0.3),
    )));
    for k in SHIFTS {
        let ground = plane(Vec3::new(0.0, 0.0, -k * TOL), Vec3::Z);
        let region = region_with(
            &lying,
            rect((0.0, TAU), (1.0, 9.0)),
            &ground,
            rect((-10.0, 10.0), (-10.0, 10.0)),
        );
        let name = format!("twisted sweep of a circle / the plane it stands on / {}", shift_name(k));
        cells.push(ask(name, Kind::AlongCurve.wanted(k), &lying, &ground, &region));
    }
    cells
}

#[test]
fn the_matrix_of_blends_at_joints_corners_and_twins() {
    check(&joint_cells());
}
