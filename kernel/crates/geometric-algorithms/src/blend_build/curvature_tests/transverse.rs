//! A transverse fit on a single grid shared by all stations. The spring transitions continue beyond the band.

use std::time::Instant;

use pm_geometry::SectionResidual as Error;
use pm_numerics::{
    FIT_ACCURACY, LowerBound, Range, TRANSVERSE_FIT_ACCURACY as POSITION, UpperBound, Vec3, dot_of_ranges, part_bound,
};

use super::*;

/// A G2 Hermite piece has three constraints at each end. The knots preserve two derivatives.
const JET: usize = 3;
const DEGREE: usize = 2 * JET - 1;
const MULTIPLICITY: usize = DEGREE - (JET - 1);

/// One interval of position and velocity at fixed normalized place, both in the same basis.
type Piece = [Segment<Vec3>; 2];

/// Signed Bernstein coefficients of the difference on a common interval.
fn differences(
    x: impl ExactSizeIterator<Item = [Range; 3]>,
    y: impl ExactSizeIterator<Item = [Range; 3]>,
) -> impl Iterator<Item = [Range; 3]> {
    assert_eq!(x.len(), y.len());
    x.zip(y).map(|(a, b)| std::array::from_fn(|i| a[i].minus(b[i])))
}

/// The upper-bound test is independent of the fit. At either spring the first three Bernstein
/// coefficients of the support equation vanish to the accuracy of the ball solve. The remaining
/// coefficients determine the side of departure. Across the spring the cubic factor changes sign.
fn check_side(piece: &Segment<Vec3>, support: &Surface, spring: f64) {
    let (a, b) = piece.range();
    let surface = support.implicit().unwrap();
    let points: Vec<_> = piece.hull().collect();
    assert!(!piece.is_rational());
    let mut coefficients = [Range::point(0.0); LEVEL_POINTS];
    let mut level = |offset| {
        let n = surface
            .level_along(&points, &[1.0; DEGREE + 1], offset, &mut coefficients)
            .unwrap();
        if b == spring {
            coefficients[..n].reverse();
        }
        coefficients[..n].to_vec()
    };
    let held = if a == spring || b == spring { JET } else { 0 };
    if held > 0 {
        assert!(
            level(-pm_numerics::CORRECTOR_TARGET)[..held]
                .iter()
                .all(|v| v.lo() > 0.0)
        );
        assert!(
            level(pm_numerics::CORRECTOR_TARGET)[..held]
                .iter()
                .all(|v| v.hi() < 0.0)
        );
    }
    let gap = level(0.0);
    let sign = if a >= 1.0 && spring == 1.0 || b <= -1.0 && spring == -1.0 {
        1.0
    } else {
        -1.0
    };
    assert!(
        gap[held..].iter().all(|v| v.scaled(sign).lo() > 0.0),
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

fn check_station(grid: &KnotVector, fitted: &[Piece], exact: &CurvatureStation, supports: [&Surface; 2]) {
    let reference: Vec<_> = exact.normalized_pieces().collect();
    for p in fitted.iter().chain(&reference) {
        let (lo, hi) = p[0].range();
        let inner = p.map(|q| q.subdivided(lo.max(-1.0), hi.min(1.0)));
        check_piece(&inner, supports);
    }
    for (side, (w, end)) in [(-1.0, grid.range().0), (1.0, grid.range().1)].into_iter().enumerate() {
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
        let fit = CurvatureFit::project(&stations).unwrap();
        let error = fit.error;
        assert!(!error.unresolved_orientation);
        let elapsed = time.elapsed();
        eprintln!(
            "shape {shape} spans {} domain {:?} {error:?} {:?}",
            fit.basis.intervals().count(),
            fit.basis.range(),
            elapsed
        );
        for (i, (r, solution)) in stations.iter().zip(&solutions).enumerate() {
            let f: Vec<_> = fit.pieces(i).collect();
            check_station(&fit.basis, &f, r, [&mantle, &cut]);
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
        &[0.1, 0.3, 0.5, 0.9, 0.99, 1.0 - 1e-10, 1.0 - 2e-12, 1.0],
    );
}

#[test]
fn a_changing_ball_uses_a_single_basis_for_positions_and_rates() {
    let varying = Law::linear(Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: BALL });
    for size in [BallSize::Radius(varying.clone()), BallSize::Width(varying)] {
        check_rim(size, PI, &[0.3, 1.0 - 1e-10, 1.0]);
    }
}

/// A unit ball between a circle of radius three and a line, translated at unit speed.
fn extrusion(shape: f64, reversed: bool) -> CurvatureStation {
    translated([Vec3::X, Vec3::Y], 1.0 / 3.0, shape, reversed)
}

/// Translate the specified section along the normal of its plane at unit speed.
fn translated(mut points: [Vec3; 2], curvature: f64, shape: f64, reversed: bool) -> CurvatureStation {
    let spring = |curvature| SpringJet { curvature, rate: 0.0 };
    let mut jets = [spring(curvature), spring(0.0)];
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
        let fit = CurvatureFit::project(&[station]).unwrap();
        let error = fit.error;
        assert!(!error.unresolved_orientation);
        eprintln!(
            "extrusion {} spans, domain {:?}, {error:?}",
            fit.basis.intervals().count(),
            fit.basis.range()
        );
        check_station(&fit.basis, &fit.pieces(0).collect::<Vec<_>>(), &station, supports);
        assert!(error.velocity < pm_numerics::CORRECTOR_TARGET);
    }
}

/// A change smaller than the position budget can reverse an entire short interval.
#[test]
fn the_overlap_test_requires_motion_in_the_same_direction() {
    let width = POSITION / 2.0;
    let segment = |sign| {
        Segment::polynomial(
            0.0,
            width,
            &std::array::from_fn::<_, { DEGREE + 1 }, _>(|k| {
                Vec3::X * (sign * (k as f64 / DEGREE as f64 - 0.5) * width)
            }),
        )
    };
    let constant = Segment::polynomial(0.0, width, &[Vec3::Z; DEGREE + 1]);
    let forward = [segment(1.0), constant];
    let backward = [segment(-1.0), constant];
    let mut test = Error::default();
    assert!(test.include(&forward, &forward, (0.0, width)));
    assert!(!test.include(&forward, &backward, (0.0, width)));
    assert!(test.position < POSITION && test.unresolved_orientation);
}

/// The transition from a resolved middle to a common joint may lie far from the middle
/// of the normalized parameter range. Compare the moving reference, the fitted section
/// and the exact folded Curve through the transition and in its limit.
#[test]
fn the_fit_keeps_the_direction_of_the_folded_curve_as_the_middle_vanishes() {
    for gap in [1e-8, 1e-10, 1e-11, pm_numerics::PARAMETER_RESOLUTION, 0.0] {
        for reverse in [false, true] {
            let station = extrusion(1.0 - gap, reverse);
            check_folded(station);
        }
    }
}

/// A short asymmetric section crosses the resolution limit by a change in scale alone.
#[test]
fn the_fit_follows_both_representations_at_the_resolution_of_the_section() {
    let (sin, cos) = pm_numerics::sin_cos(0.1);
    for size in [1.0, 100.0] {
        for reverse in [false, true] {
            for gap in [1e-10, 1e-11, 0.0] {
                let arc = translated(
                    [Vec3::X * size, Vec3::new(cos, sin, 0.0) * size],
                    -0.5 / size,
                    1.0 - gap,
                    reverse,
                );
                check_folded(arc);
            }
        }
    }
}

/// Compare position and direction on every interval, including the two joint limits.
fn check_folded(station: CurvatureStation) {
    let fit = CurvatureFit::project(&[station]).unwrap();
    let error = fit.error;
    let fitted: Vec<_> = fit.pieces(0).collect();
    assert!(error.position <= POSITION && !error.unresolved_orientation);
    let arc = station.arc;
    let curve = arc.curve();
    let scale = arc.contact_places().1;
    for p in station.normalized_pieces() {
        let (a, b) = p[0].range();
        for v in [a, (a + b) / 2.0, b] {
            let candidate = &fitted.iter().find(|f| f[0].range().1 >= v).unwrap()[0];
            let t = scale * v;
            assert!(candidate.value(v).dist(curve.eval(t)) <= POSITION);
            assert!(candidate.hodograph().value(v).dot(curve.derivative(t)) > 0.0);
        }
    }
}

mod longitudinal;
