//! Both contacts of a complete biquintic net, including the intervals between fitted stations.

use super::*;
use pm_geometry::KeptProjections;

mod adaptive;
mod inverse;
mod joint;
use crate::{GeometricAlgorithmsSurfaceCurve, UnverifiedContact};
use pm_numerics::{ContactBudget, LINEAR_RESOLUTION, Vec2, part_bounds};

use pm_geometry::CurvatureBoundary as Boundary;

use crate::blend_build::curvature_fit::{Ends, Net, Spring};

impl Spring {
    fn verify(&self, span: Range) -> Result<usize, UnverifiedContact> {
        self.band
            .verified_contact(&self.support, self.side, span, self.budget(span).unwrap())
    }
}

fn verify(n: usize, shape: f64, size: BallSize, closed: bool) -> Result<[usize; 2], UnverifiedContact> {
    let (mantle, cut, rim) = oblique_rim();
    let end = if closed { 2.0 * PI } else { PI };
    let blend = ball_blend(&mantle, &cut, &rim, size, end);
    let build = Build::of_surface(&blend);
    let start = build.first().unwrap();
    let ts: Vec<_> = part_bounds(0.0, end, n).collect();
    let solutions: Vec<_> = ts.iter().map(|&u| build.march(&start, u).unwrap()).collect();
    let surfaces = [&mantle, &cut];
    let stations: Vec<_> = solutions
        .iter()
        .map(|s| CurvatureStation::at(surfaces, s, shape).unwrap())
        .collect();
    let strip = CurvatureStrip::interpolate(
        &solutions,
        &stations,
        &[],
        closed,
        [None; 2],
        &KeptProjections::default(),
    )
    .unwrap()
    .pop()
    .unwrap();
    let mut spans = [0; 2];
    for (i, support) in surfaces.into_iter().enumerate() {
        let spring = Spring::new(&strip, support, i).unwrap();
        let side = [SupportSide::Left, SupportSide::Right][i];
        let delivered = strip.verified_spring(blend.definition(), side, Range::new(0.0, end));
        let result = ts.windows(2).try_fold(0, |count, pair| {
            spring.verify(Range::new(pair[0], pair[1])).map(|n| count + n)
        });
        assert_eq!(delivered.is_ok(), result.is_ok(), "{delivered:?}");
        if let Err(failure) = result {
            let pm_geometry::BlendSurfaceError::NoSection(stop) = delivered.unwrap_err() else {
                panic!("a failed spring must retain its unresolved contact");
            };
            assert_eq!(stop.rejection, Some(SectionRejection::Spring { side, failure }));
        }
        spans[i] = result?;
    }
    Ok(spans)
}

/// A free end of the longitudinal fit has zero fourth derivative. Refining
/// the proof cannot repair the wrong normal curvature of the coarse fit;
/// the fit refined once passes, each of its spans proven.
#[test]
fn the_contact_between_longitudinal_stations() {
    let ball = BallSize::Radius(Law::Constant(BALL));
    let coarse = 2 * INTERVALS;
    let result = verify(coarse, 0.5, ball.clone(), false);
    let Err(UnverifiedContact::Differential {
        range,
        bounds: Some(bounds),
        budget,
    }) = result
    else {
        panic!("position alone admits the coarse fit at the first contact")
    };
    assert_eq!(range.lo(), 0.0);
    assert!(budget.excludes(LowerBound::ZERO, bounds.least_curvature));
    let n = 2 * coarse;
    let spans = verify(n, 0.5, ball, false).unwrap();
    assert!(spans.into_iter().all(|count| count >= n));
}

#[test]
fn periodic_and_varying_springs() {
    let course = Law::linear(Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: BALL });
    // Use the step of the refined open fit over both halves of a full turn.
    let half_turn = 4 * INTERVALS;
    verify(2 * half_turn, 0.5, BallSize::Radius(Law::Constant(BALL)), true).unwrap();
    verify(half_turn, 0.3, BallSize::Width(course.clone()), false).unwrap();
    for shape in [0.3, 1.0] {
        verify(half_turn, shape, BallSize::Radius(course.clone()), false).unwrap();
    }
}
