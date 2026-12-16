//! A transverse fit on a single grid shared by all stations. The spring transitions continue beyond the band.

use std::time::Instant;

use pm_geometry::{
    ControlLaying, CurvatureStation, FIT_MAX_SPANS, FIT_SAMPLES_PER_SPAN, KnotVector, NurbsError, Segment, SplineData,
};
use pm_numerics::{FIT_ACCURACY, Vec3, part_bound};

use super::*;

/// A G2 Hermite piece has three constraints at each end. The knots preserve two derivatives.
const JET: usize = 3;
const DEGREE: usize = 2 * JET - 1;
const MULTIPLICITY: usize = DEGREE - (JET - 1);

/// Equal shares for the fits across and along the band.
const POSITION: f64 = FIT_ACCURACY / 2.0;

/// One interval of position and velocity at fixed normalized place, both in the same basis.
type Piece = [Segment<Vec3>; 2];

/// The common grid. First and last spans are contained in the corresponding transitions at every station.
struct Grid {
    breaks: Vec<f64>,
    reach: [f64; 2],
}

impl Grid {
    fn new(references: &[Vec<Piece>], shape: f64, reach: [f64; 2]) -> Self {
        let wedge = 2.0 * shape / (1.0 + shape);
        let mut width = wedge / 2.0;
        for pieces in references {
            let outer = (1.0 + pieces[0][0].range().1).min(1.0 - pieces.last().unwrap()[0].range().0);
            while width > outer {
                width /= 2.0;
            }
        }
        let mut breaks = vec![-1.0, -1.0 + width, -1.0 + wedge, 1.0 - wedge, 1.0 - width, 1.0];
        breaks.dedup();
        Self { breaks, reach }
    }

    fn knots(&self) -> Result<KnotVector, NurbsError> {
        let mut knots = vec![-1.0; DEGREE + 1];
        for &v in &self.breaks[1..self.breaks.len() - 1] {
            knots.extend(std::iter::repeat_n(v, MULTIPLICITY));
        }
        knots.extend([1.0; DEGREE + 1]);
        KnotVector::new(DEGREE, knots, false)
    }

    /// The blossom fixes the whole end polynomial, including the continuation. Interior samples are fixed
    /// in v, independent of the motion of the reference joints, so differentiation commutes with the fit.
    fn project(&self, basis: &KnotVector, reference: &[Piece]) -> Vec<Piece> {
        let knots = basis.knots();
        let count = knots.len() - DEGREE - 1;
        let samples = FIT_SAMPLES_PER_SPAN * (self.breaks.len() - 1);
        let mut ts = Vec::with_capacity(samples);
        let mut values = [0, 1].map(|_| Vec::with_capacity(samples));
        for span in self.breaks.windows(2) {
            for j in 0..FIT_SAMPLES_PER_SPAN {
                let t = part_bound(span[0], span[1], 2 * FIT_SAMPLES_PER_SPAN, 2 * j + 1);
                let r = reference.iter().find(|r| r[0].range().1 >= t).unwrap();
                ts.push(t);
                for k in 0..2 {
                    values[k].push(r[k].value(t));
                }
            }
        }
        let data = [0, 1].map(|k| {
            let mut layings = vec![ControlLaying::Free; count];
            for i in 0..=DEGREE {
                for (j, end) in [
                    (i, reference.first().unwrap()),
                    (count - 1 - i, reference.last().unwrap()),
                ] {
                    layings[j] = ControlLaying::Held(end[k].blossom(&knots[j + 1..=j + DEGREE]));
                }
            }
            SplineData::least_squares(DEGREE, knots.to_vec(), false, &layings, &ts, &values[k])
                .unwrap()
                .0
        });
        basis
            .intervals()
            .map(|(i, _, _)| {
                [0, 1].map(|k| Segment::extracted(basis, i, |j| data[k].points()[j as usize], |_| 1.0, false))
            })
            .collect()
    }
}

/// Supremum bounds for the position, first two transverse derivatives and the longitudinal derivative.
/// Differentiate before restricting to an overlap, so a nearly coincident knot cannot amplify roundoff.
#[derive(Debug, Default, Clone, Copy)]
struct Error {
    position: f64,
    tangent: f64,
    second: f64,
    velocity: f64,
    unresolved_orientation: bool,
}

impl Error {
    fn include(&mut self, p: &Piece, q: &Piece, a: f64, b: f64) -> f64 {
        let residual = |x: &Segment<Vec3>, y: &Segment<Vec3>| {
            x.continued_over(a, b)
                .hull()
                .zip(y.continued_over(a, b).hull())
                .map(|(s, t)| s.dist(t))
                .fold(0.0, f64::max)
        };
        let (x, y) = (p[0].hodograph(), q[0].hodograph());
        let position = residual(&p[0], &q[0]);
        self.position = self.position.max(position);
        self.tangent = self.tangent.max(residual(&x, &y));
        // Both tangents lie in the convex hulls of their respective control vectors. A positive
        // scalar product on every pair proves forward motion relative to the reference on the overlap.
        let reference = y.continued_over(a, b);
        self.unresolved_orientation |= x
            .continued_over(a, b)
            .hull()
            .any(|u| reference.hull().any(|v| u.dot(v) <= 0.0));
        self.second = self.second.max(residual(&x.hodograph(), &y.hodograph()));
        self.velocity = self.velocity.max(residual(&p[1], &q[1]));
        position
    }
}

/// A position fit and its independent measurements, including any unresolved derivative test.
struct Candidate {
    grid: Grid,
    fits: Vec<Vec<Piece>>,
    error: Error,
}

/// The fitted stations all use this same grid. Each marked span contributes its midpoint once.
fn fit(stations: &[CurvatureStation], shape: f64) -> Result<Candidate, NurbsError> {
    assert!(!stations.is_empty());
    let references: Vec<Vec<_>> = stations.iter().map(|s| s.normalized_pieces().collect()).collect();
    let mut reach = [f64::INFINITY; 2];
    for s in stations {
        let half = s.arc.contact_places().1;
        let (a, b) = s.arc.place_range();
        reach[0] = reach[0].min(-a / half - 1.0);
        reach[1] = reach[1].min(b / half - 1.0);
    }
    let mut grid = Grid::new(&references, shape, reach);
    loop {
        assert!(grid.breaks.len() <= FIT_MAX_SPANS + 1);
        let basis = grid.knots()?;
        let mut split = vec![false; grid.breaks.len() - 1];
        let mut error = Error::default();
        let mut fits = Vec::with_capacity(references.len());
        for r in &references {
            let pieces = grid.project(&basis, r);
            for (i, p) in pieces.iter().enumerate() {
                let (lo, hi) = p[0].range();
                for q in r {
                    let (l, h) = q[0].range();
                    let (a, b) = (lo.max(l), hi.min(h));
                    if a < b {
                        split[i] |= error.include(p, q, a, b) > POSITION;
                    }
                }
            }
            for (i, j, a, b) in [
                (0, 0, -1.0 - grid.reach[0], -1.0),
                (pieces.len() - 1, r.len() - 1, 1.0, 1.0 + grid.reach[1]),
            ] {
                error.include(&pieces[i], &r[j], a, b);
            }
            fits.push(pieces);
        }
        if !split.contains(&true) {
            assert!(error.position <= POSITION, "continuation {error:?}");
            return Ok(Candidate { grid, fits, error });
        }
        let mut finer = vec![-1.0];
        for (span, refine) in grid.breaks.windows(2).zip(split) {
            if refine {
                let mid = (span[0] + span[1]) / 2.0;
                finer.push(mid);
            }
            finer.push(span[1]);
        }
        grid.breaks = finer;
    }
}

/// The upper-bound test is independent of the fit. At either spring the first three Bernstein
/// coefficients of the support equation vanish to the accuracy of the ball solve. The remaining
/// coefficients determine the side of departure. Across the spring the cubic factor changes sign.
fn check_side(piece: &Segment<Vec3>, support: &Surface, spring: f64) {
    let (a, b) = piece.range();
    let mut gap: Vec<f64> = match support {
        Surface::Plane(plane) => {
            let frame = plane.frame();
            piece.hull().map(|p| (p - frame.origin()).dot(frame.z())).collect()
        }
        Surface::Cylinder(c) => {
            // (r² - R²) / (2 R) has the sign of the distance and unit gradient at the cylinder.
            let frame = c.frame();
            let mut gap = vec![-c.radius() / 2.0; 2 * DEGREE + 1];
            for axis in [frame.x(), frame.y()] {
                let x: Vec<_> = piece.hull().map(|p| (p - frame.origin()).dot(axis)).collect();
                let mut squared = [0.0; 2 * DEGREE + 1];
                pm_numerics::bernstein_product(&x, &x, &mut squared);
                for (g, x2) in gap.iter_mut().zip(squared) {
                    *g += x2 / (2.0 * c.radius());
                }
            }
            gap
        }
        _ => unreachable!("the test uses a plane and a cylinder"),
    };
    if b == spring {
        gap.reverse();
    }
    let held = if a == spring || b == spring { JET } else { 0 };
    assert!(
        gap[..held].iter().all(|v| v.abs() <= pm_numerics::CORRECTOR_TARGET),
        "at {spring}, {gap:?}"
    );
    let sign = if a >= 1.0 && spring == 1.0 || b <= -1.0 && spring == -1.0 {
        1.0
    } else {
        -1.0
    };
    assert!(
        gap[held..].iter().all(|v| sign * v > 0.0),
        "at {spring}, interval [{a}, {b}], {gap:?}"
    );
}

/// All products of the two convex hulls have positive projection on the same axis. By bilinearity,
/// this suffices for a regular tangent plane everywhere on the interval at this station.
fn check_piece([position, velocity]: &Piece, supports: [&Surface; 2]) {
    let transverse = position.hodograph();
    let (a, b) = position.range();
    let m = (a + b) / 2.0;
    let normal = velocity.value(m).cross(transverse.value(m)).normalized().unwrap();
    for u in velocity.hull() {
        for v in transverse.hull() {
            assert!(u.cross(v).dot(normal) > 0.0, "regularity over [{a},{b}]");
        }
    }
    for (side, spring) in supports.into_iter().zip([-1.0, 1.0]) {
        check_side(position, side, spring);
    }
}

fn check_station(grid: &Grid, fitted: &[Piece], exact: &CurvatureStation, supports: [&Surface; 2]) {
    let reference: Vec<_> = exact.normalized_pieces().collect();
    for p in fitted.iter().chain(&reference) {
        check_piece(p, supports);
    }
    for (side, (w, end)) in [(-1.0, -1.0 - grid.reach[0]), (1.0, 1.0 + grid.reach[1])]
        .into_iter()
        .enumerate()
    {
        let p = &fitted[side * (fitted.len() - 1)];
        let r = &reference[side * (reference.len() - 1)];
        for k in 0..2 {
            let (mut f, mut target) = (p[k], r[k]);
            for _ in 0..JET {
                assert!(f.value(w).dist(target.value(w)) < pm_numerics::CORRECTOR_TARGET);
                f = f.hodograph();
                target = target.hodograph();
            }
        }
        for outer in [p, r] {
            check_piece(&outer.map(|q| q.continued_over(w.min(end), w.max(end))), supports);
        }
    }
}

/// Check the two available entries of the second form against the support in the same tangent basis.
/// The u-u entry requires the longitudinal fit. The inverse Gram norm converts a form on unit tangents
/// into a bound in physical directions. The three contact errors share the tolerance across both fits.
fn check_contact(p: &Piece, w: f64, solution: &SectionSolution, side: usize, surface: &Surface, step: f64) {
    let target = surface.derivatives(solution.x[2 * side], solution.x[2 * side + 1], 2);
    let n = target.normal().unwrap();
    let (u, v) = (p[1].value(w), p[0].hodograph().value(w));
    let (su, sv) = (u.length(), v.length());
    let lever = (step * su).min(sv);
    let budget = pm_numerics::LINEAR_RESOLUTION / (2.0 * 3.0);
    assert!(p[0].value(w).dist(solution.contacts[side]) < budget);
    assert!(u.cross(v).normalized().unwrap().cross(n).length() * lever < budget);
    let basis = [u, v].map(|t| target.parameters_of(t.normalized().unwrap()).unwrap());
    let form = target.fundamental_forms().unwrap();
    let dvv = p[0].hodograph().hodograph().value(w).dot(n) / (sv * sv) - form.second(basis[1], basis[1]);
    let duv = p[1].hodograph().value(w).dot(n) / (su * sv) - form.second(basis[0], basis[1]);
    let least = 1.0 - u.dot(v).abs() / (su * sv);
    assert!(least > 0.0);
    let height = (dvv.abs() + duv.abs()) / least * lever * lever / 2.0;
    assert!(height < budget, "second form at {w} of {}: {height}", solution.u);
}

/// Four intervals per quadrant on a full turn, eight per quadrant on the open half-turn.
const INTERVALS: usize = 16;

fn check_rim(size: BallSize, end: f64, shapes: &[f64]) {
    let (mantle, cut, rim) = oblique_rim();
    let blend = ball_blend(&mantle, &cut, &rim, size, end);
    let build = Build::of_surface(&blend);
    let start = build.first().unwrap();
    let solutions: Vec<_> = pm_numerics::part_bounds(0.0, end, INTERVALS)
        .map(|u| build.march(&start, u).unwrap())
        .collect();
    for &shape in shapes {
        let stations: Vec<_> = solutions
            .iter()
            .map(|s| CurvatureStation::at([&mantle, &cut], s, shape).unwrap())
            .collect();
        let time = Instant::now();
        let Candidate { grid, fits, error } = fit(&stations, shape).unwrap();
        assert!(!error.unresolved_orientation);
        let elapsed = time.elapsed();
        eprintln!(
            "shape {shape} spans {} reach {:?} {error:?} {:?}",
            grid.breaks.len() - 1,
            grid.reach,
            elapsed
        );
        for ((f, r), solution) in fits.iter().zip(&stations).zip(&solutions) {
            check_station(&grid, f, r, [&mantle, &cut]);
            let step = end / INTERVALS as f64;
            check_contact(f.first().unwrap(), -1.0, solution, 0, &mantle, step);
            check_contact(f.last().unwrap(), 1.0, solution, 1, &cut, step);
        }
    }
}

#[test]
fn the_oblique_rim_keeps_both_springs_and_their_continuations() {
    check_rim(
        BallSize::Radius(Law::Constant(BALL)),
        2.0 * PI,
        &[0.1, 0.3, 0.5, 0.9, 0.99, 1.0],
    );
}

#[test]
fn a_changing_ball_uses_a_single_basis_for_positions_and_rates() {
    let varying = Law::linear(Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: BALL });
    for size in [BallSize::Radius(varying.clone()), BallSize::Width(varying)] {
        check_rim(size, PI, &[0.3, 1.0]);
    }
}

/// A unit ball between a circle of radius three and a line, translated at unit speed.
fn extrusion(shape: f64, reversed: bool) -> CurvatureStation {
    let spring = |curvature| SpringJet { curvature, rate: 0.0 };
    let mut points = [Vec3::X, Vec3::Y];
    let mut jets = [spring(1.0 / 3.0), spring(0.0)];
    if reversed {
        points.reverse();
        jets.reverse();
    }
    let arc = CurvatureArc::layout(Vec3::ZERO, points, jets, shape, false).unwrap();
    let rate = arc
        .rate(&LayoutMotion {
            centre: Vec3::Z,
            springs: [Vec3::Z; 2],
            curvatures: [0.0; 2],
        })
        .unwrap();
    CurvatureStation { arc, rate }
}

/// The asymmetric section has a second intersection on the plane if one replaces the layout
/// lengths by wedge shares. Both the translated Curve and its fit must stay on the material side.
#[test]
fn the_fitted_extrusion_has_no_second_intersection_in_either_order() {
    let cylinder = Surface::Cylinder(Cylinder::new(
        Frame::new(-Vec3::X * 2.0, Vec3::Z, Vec3::X).unwrap(),
        3.0,
    ));
    let plane = pm_geometry::test_support::plane(Vec3::Y, Vec3::Y);
    let shape = 0.3;
    for reversed in [false, true] {
        let mut supports = [&cylinder, &plane];
        if reversed {
            supports.reverse();
        }
        let station = extrusion(shape, reversed);
        let Candidate {
            grid,
            fits: fitted,
            error,
        } = fit(&[station], shape).unwrap();
        assert!(!error.unresolved_orientation);
        eprintln!(
            "extrusion {} spans, reach {:?}, {error:?}",
            grid.breaks.len() - 1,
            grid.reach
        );
        check_station(&grid, &fitted[0], &station, supports);
        assert!(error.velocity < pm_numerics::CORRECTOR_TARGET);
    }
}

/// Two decades above parameter resolution the wedge knots are distinct, but the tiny interval
/// between them is far from the moving joint of this asymmetric section. The middle of its right
/// half witnesses a reversal even though the position bound holds on the entire band.
#[test]
fn the_position_bound_alone_admits_a_reversed_tangent() {
    const RESOLVED_GAP: f64 = 100.0 * pm_numerics::PARAMETER_RESOLUTION;
    let shape = 1.0 - RESOLVED_GAP;
    let station = extrusion(shape, false);
    let Candidate { fits, error, .. } = fit(&[station], shape).unwrap();
    let v = (1.0 - shape) / (1.0 + shape) / 2.0;
    let tangent = |p: &Piece| p[0].hodograph().value(v);
    let reference = station.normalized_pieces().find(|p| p[0].range().1 >= v).unwrap();
    let candidate = fits[0].iter().find(|p| p[0].range().1 >= v).unwrap();
    assert!(error.position <= POSITION);
    assert!(tangent(&reference).dot(tangent(candidate)) < 0.0);
    assert!(error.unresolved_orientation);
}

/// The length rule can already have removed the middle from the reference when the two distinct
/// wedge knots are too close for a basis. Shape one itself has a single interior wedge knot.
#[test]
fn the_limits_of_the_layout_and_of_the_wedge_grid_differ() {
    let shape = 1.0 - pm_numerics::PARAMETER_RESOLUTION;
    let station = extrusion(shape, false);
    assert_eq!(station.normalized_pieces().count(), 2);
    assert!(matches!(fit(&[station], shape), Err(NurbsError::KnotsTooClose(_))));
    assert!(!fit(&[extrusion(1.0, false)], 1.0).unwrap().error.unresolved_orientation);
}
