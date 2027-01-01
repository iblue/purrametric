//! A band up to the place where its two supports become tangent: the row that closes it in a point.

use pm_geometry::KnotVector;
use pm_numerics::{Box2, CORRECTOR_TARGET, LINEAR_RESOLUTION, Range, Vec2, Vec3, sqrt};

use super::*;
use crate::RowsBeyond;

/// The radius of the spring ball.
const BALL: f64 = 2.0;

/// The length of the straight edge.
const LENGTH: f64 = 10.0;

/// The slope of the raised support at the open end of the edge.
const SLOPE: f64 = 0.4;

/// [`sloped`] with the slope [`SLOPE`] at the open end.
fn supports(power: usize, sign: f64) -> [Surface; 2] {
    sloped(SLOPE, power, sign)
}

/// The surface z = m(|x|) · y, left of the x axis, and the plane z = 0, with m = `open` · (|x| / [`LENGTH`])^`power`,
/// over x from 0 to `sign` · [`LENGTH`], both with the normal upwards. They meet in the x axis and touch in the origin.
fn sloped(open: f64, power: usize, sign: f64) -> [Surface; 2] {
    let ends = if sign > 0.0 { [0.0, LENGTH] } else { [-LENGTH, 0.0] };
    let half = LENGTH;
    let slope = |i: usize| {
        // The Bézier values of x^power, all 0 but the one at the open end.
        let at_the_open_end = if sign > 0.0 { i == power } else { i == 0 };
        if at_the_open_end { open } else { 0.0 }
    };
    let along: Vec<f64> = [vec![ends[0]; power + 1], vec![ends[1]; power + 1]].concat();
    let across = vec![-half, -half, half, half];
    let points = (0..=power)
        .flat_map(|i| {
            let x = ends[0] + (ends[1] - ends[0]) * i as f64 / power as f64;
            [-half, half].map(|y| Vec3::new(x, y, slope(i) * y))
        })
        .collect();
    let knots = |degree, knots| Arc::new(KnotVector::new(degree, knots, false).unwrap());
    let raised = NurbsSurface::new(knots(power, along), knots(1, across), points, vec![]).unwrap();
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).unwrap();
    [Surface::Nurbs(Arc::new(raised)), Surface::Plane(Plane::new(frame))]
}

/// The curvature-continuous section of these tests.
const CURVATURE: BallCurve = BallCurve::Curvature { shape: 0.5, g3: false };

/// The curvature-continuous band of [`supports`] along the whole edge.
fn band(power: usize, sign: f64) -> Result<Blended, BlendSurfaceError> {
    band_between(supports(power, sign), sign, BALL, CURVATURE)
}

/// The band with the section `curve` on a ball of this radius between two supports that meet in the x axis as those of
/// [`supports`] do, along the whole edge.
fn band_between(
    [left, right]: [Surface; 2],
    sign: f64,
    ball: f64,
    curve: BallCurve,
) -> Result<Blended, BlendSurfaceError> {
    let range = if sign > 0.0 { (0.0, LENGTH) } else { (-LENGTH, 0.0) };
    let edge = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    let at = sign * LENGTH / 2.0;
    let touch = Some(RunOutEnd::Tangent([Vec2::ZERO; 2]));
    let start = BlendStart::RunOuts(BlendRunOuts {
        start: RunOutStart::Grown(at, [Vec2::new(at, 0.0); 2]),
        ends: if sign > 0.0 { [touch, None] } else { [None, touch] },
    });
    let section = Arc::new(BlendSection::Ball {
        size: BallSize::Radius(Law::Constant(ball)),
        curve,
    });
    let [left, right] = [left, right].map(|s| BlendSupport::Surface(s, NormalSide::Positive));
    Surface::blend_opening(&left, &right, &section, &edge, range, true, start, None, None)
}

/// (|x| / [`LENGTH`])^`power`, the part of [`SLOPE`] by which the supports have opened at `x`.
fn opened(x: f64, power: usize) -> f64 {
    (0..power).map(|_| x.abs() / LENGTH).product()
}

/// The heights of `p` over the raised support and over the plane.
fn heights(power: usize, p: Vec3) -> [f64; 2] {
    [p.z - SLOPE * opened(p.x, power) * p.y, p.z]
}

/// The ball touches the plane below its centre, and beside the origin the supports open by the slope m of the raised
/// one, so its two contacts are as far apart as the ball times that angle. The bounds are the ones the row is built to:
/// a third of the linear resolution for every place, and the angle that a gap of as much over the width allows.
#[test]
fn a_band_closes_in_the_point_where_its_supports_touch() {
    let allowed = LINEAR_RESOLUTION / 3.0;
    let conic = |rho| BallCurve::Conic {
        rho: Law::Constant(rho),
    };
    let curves = [CURVATURE, conic(0.2), conic(0.5), conic(0.8)];
    let walls = [(1, 1.0), (1, -1.0), (2, 1.0), (2, -1.0)];
    for ((power, sign), curve) in walls.into_iter().flat_map(|wall| curves.iter().map(move |c| (wall, c))) {
        let case = format!("{curve:?}, power {power}, sign {sign}");
        let band = band_between(supports(power, sign), sign, BALL, curve.clone())
            .unwrap_or_else(|why| panic!("{case}: {why:?}"));
        let (_, strip) = band.fitted().expect("a band on a strip");
        let end = usize::from(sign < 0.0);
        assert!(strip.closes(end) && !strip.closes(1 - end), "{case}");
        let row = strip.closing_row(end).expect("a closing row");
        assert_eq!(strip.closing_row(1 - end), None, "{case}");
        let last = [strip.prescribed().lo(), strip.prescribed().hi()][end];
        let width = |u: f64| strip.net.eval(u, -1.0).dist(strip.net.eval(u, 1.0));
        let limit = sqrt(BALL * allowed);
        assert!(
            width(last) <= limit && 2.0 * width(last) > limit,
            "{case}: the last section is {} wide",
            width(last)
        );
        for v in [-1.0, -0.3, 0.0, 1.0] {
            assert!(strip.net.eval(0.0, v).length() < CORRECTOR_TARGET, "{case} at {v}");
            let normal = strip.net.normal(0.0, v);
            assert!((normal.z.abs() - 1.0).abs() < 1e-9, "{case} at {v}: {normal:?}");
        }
        assert!(pm_numerics::equal_exact(
            &row.reach_from(0.0).value(),
            &last.abs(),
            "the row ends in the origin"
        ));
        for i in 1..=8 {
            let u = last * f64::from(i) / 8.0;
            let opening = SLOPE * opened(u, power);
            let error = (width(u) / (BALL * opening) - 1.0).abs();
            assert!(error < 0.01, "{case} at {u}: {} wide, off by {error}", width(u));
            for k in 0..=10 {
                let v = f64::from(k) / 5.0 - 1.0;
                let over = heights(power, strip.net.eval(u, v));
                assert!(over.iter().all(|h| h.abs() < allowed), "{case} at {u}, {v}: {over:?}");
            }
            // The left spring lies on the raised support, the right one on the plane, each tangent to it.
            let springs = [-1.0, 1.0].map(|v| heights(power, strip.net.eval(u, v)));
            assert!(
                springs[0][0].abs() < 1e-7 && springs[1][1].abs() < 1e-7,
                "{case} at {u}: {springs:?}"
            );
            let slope = Vec3::new(-opening * power as f64 / u * strip.net.eval(u, -1.0).y, -opening, 1.0);
            for (v, wall) in [(-1.0, slope.normalized().unwrap()), (1.0, Vec3::Z)] {
                let tilt = strip.net.normal(u, v).cross(wall).length();
                assert!(tilt * width(u) < allowed, "{case} at {u}, {v}: tilted by {tilt}");
            }
        }
    }
}

/// The proof that the row lies at its supports takes a number of cells of the same order for every ρ: the weights of a
/// conic other than the parabola of ρ = 1/2 change across the band, which its bounds follow cell by cell.
#[test]
fn the_row_of_a_conic_is_shown_to_lie_at_its_supports_in_few_cells_for_any_rho() {
    /// The most cells for one support: twice what the hardest case takes, a section of ρ = 0.9 between supports that
    /// open with the square of the way, and far below the limit of the proof ([`FIT_MAX_PATCHES`]).
    const MOST_CELLS: usize = 250;
    // Supports that open linearly and with the square of the way, a small ball on the same walls, and walls that open
    // so slowly that the row is some hundred times as long as wide.
    for (case, open, power, ball) in [
        ("linear", SLOPE, 1, BALL),
        ("square", SLOPE, 2, BALL),
        ("small ball", SLOPE, 1, 0.05),
        ("shallow", 0.01, 1, BALL),
    ] {
        for rho in [0.1, 0.2, 0.5, 0.8, 0.9] {
            let curve = BallCurve::Conic {
                rho: Law::Constant(rho),
            };
            let band = band_between(sloped(open, power, 1.0), 1.0, ball, curve)
                .unwrap_or_else(|why| panic!("{case}, rho {rho}: {why:?}"));
            let (definition, strip) = band.fitted().expect("a band on a strip");
            let row = strip.closing_row(0).expect("a closing row");
            let cells = [0, 1].map(|i| {
                let BlendSupport::Surface(wall, side) = definition.support_at(i) else {
                    panic!("two Surfaces")
                };
                super::super::closing::row_at_support(strip, (wall, *side), i, row).expect("proven when it was built")
            });
            assert!(cells.iter().all(|&n| n <= MOST_CELLS), "{case}, rho {rho}: {cells:?}");
        }
    }
}

/// The band goes on at its open end and keeps its pole and the rows between, and each of its walls is left on the side
/// of the ball.
#[test]
fn a_closed_band_goes_on_at_its_other_end_and_stays_on_its_side_of_the_supports() {
    for (power, sign) in [(1, -1.0), (2, 1.0)] {
        let case = format!("power {power}, sign {sign}");
        let core = band(power, sign).unwrap_or_else(|why| panic!("{case}: {why:?}"));
        let window = if sign > 0.0 {
            [-1.0, LENGTH + 0.5]
        } else {
            [-LENGTH - 0.5, 1.0]
        };
        let (_, before, _) = core.curvature().expect("a curvature band");
        let end = usize::from(sign < 0.0);
        let owing = core.extended(window[0], window[1], RowsBeyond::Owed);
        let (_, owes, _) = owing.curvature().expect("a curvature band");
        let (lo, hi) = owes.net.u_knots().range();
        let whole = Range::new(lo, hi);
        // Only what the band went on by owes a proof, not the row that closes it, and a Face up to the point has it.
        let beyond = if sign > 0.0 {
            Range::new(LENGTH, hi)
        } else {
            Range::new(lo, -LENGTH)
        };
        let owed = owes.unproven_rows(whole);
        assert!(
            owed.len() == 1 && owed[0][0] >= beyond.lo() && *owed[0].last().unwrap() <= beyond.hi(),
            "{case}: {owed:?} beside {beyond:?}"
        );
        let proven = owing
            .proven_over(whole, whole)
            .unwrap_or_else(|why| panic!("{case}: {why:?}"));
        let at_once = core.extended(window[0], window[1], RowsBeyond::Proven);
        for longer in [owing.clone(), proven, at_once] {
            let (definition, strip, _) = longer.curvature().expect("a curvature band");
            assert!(strip.closes(end) && !strip.closes(1 - end), "{case}");
            assert_eq!(strip.closing_row(end), before.closing_row(end), "{case}");
            let (lo, hi) = strip.net.u_knots().range();
            assert!([hi, -lo][end] > LENGTH + 0.4, "{case}: reaches from {lo} to {hi}");
            for u in [0.0, 0.01, 0.5, 5.0].map(|u| u * sign) {
                for v in [-1.0, 0.0, 1.0] {
                    let gap = strip.net.eval(u, v).dist(before.net.eval(u, v));
                    assert!(gap < pm_numerics::FIT_ACCURACY, "{case} at {u}, {v}: moved by {gap}");
                }
            }
            let search = Box2::new(Vec2::new(lo.max(-LENGTH), -2.0), Vec2::new(hi.min(LENGTH), 2.0));
            let kept = Range::new(lo.max(-LENGTH), hi.min(LENGTH));
            for side in [SupportSide::Left, SupportSide::Right] {
                let tol = pm_numerics::FIT_ACCURACY;
                let zone = strip.verified_support_side(definition, side, search, kept, tol, tol);
                assert!(zone.is_ok(), "{case}: {:?}", zone.err());
            }
        }
    }
}

/// With the third power of the way the width of the band falls so fast that its net has no tangent plane in the point.
#[test]
fn supports_that_open_with_the_third_power_of_the_way_are_refused() {
    match band(3, 1.0) {
        Err(BlendSurfaceError::NoSection(_)) => {}
        Err(why) => panic!("{why:?}"),
        Ok(_) => panic!("a band whose second derivatives vanish in its pole"),
    }
}

/// The surface z = [`SLOPE`] · x / [`LENGTH`] · y − `bend` · y² / 2 over x from 0 to [`LENGTH`].
fn bent(bend: f64) -> Surface {
    let half = LENGTH;
    let points = [0.0, LENGTH]
        .into_iter()
        .flat_map(|x| {
            let slope = SLOPE * x / LENGTH;
            // The blossom of the parabola at (−half, −half), (−half, half) and (half, half).
            [(-half, -half), (-half, half), (half, half)]
                .map(|(a, b)| Vec3::new(x, (a + b) / 2.0, slope * (a + b) / 2.0 - bend * a * b / 2.0))
        })
        .collect();
    let knots = |degree, knots| Arc::new(KnotVector::new(degree, knots, false).unwrap());
    let along = knots(1, vec![0.0, 0.0, LENGTH, LENGTH]);
    let across = knots(2, vec![-half, -half, -half, half, half, half]);
    Surface::Nurbs(Arc::new(NurbsSurface::new(along, across, points, vec![]).unwrap()))
}

/// On a wall that bends away from a ball more than twenty times as large as its radius of 2/3 mm, the sections beside
/// the point have no enclosure over a piece however short: the band is refused there, before a row of it is fitted, over
/// a piece shorter than any part of a row.
#[test]
fn supports_between_which_the_last_sections_have_no_enclosure_are_refused_at_the_closing_row() {
    let plane = || supports(1, 1.0)[1].clone();
    match band_between([bent(1.5), plane()], 1.0, 17.0, CURVATURE) {
        Err(BlendSurfaceError::NoSection(stop)) => match stop.rejection {
            Some(SectionRejection::Fit {
                interval,
                deviation: None,
                ..
            }) => {
                assert!(interval.0 < 0.1 && interval.1 - interval.0 < 1e-6, "{interval:?}");
            }
            other => panic!("{other:?}"),
        },
        Err(why) => panic!("{why:?}"),
        Ok(_) => panic!("a band whose last sections are not enclosed"),
    }
    // The same ball on a wall that bends less, and a smaller one.
    for (bend, ball) in [(0.1, 17.0), (0.2, 5.0)] {
        let built = band_between([bent(bend), plane()], 1.0, ball, CURVATURE);
        assert!(built.is_ok(), "bend {bend}, ball {ball}: {:?}", built.err());
    }
}
