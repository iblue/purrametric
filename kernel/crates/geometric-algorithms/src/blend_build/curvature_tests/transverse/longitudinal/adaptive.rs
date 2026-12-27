//! Adaptive rows of the common transverse basis on a connected march.
//! Check the fitted springs and, given the moving reference, each
//! whole row during refinement and every proposed coarsening.

use super::*;

mod graph;
mod loft;
use crate::blend_build::curvature::CurvatureBounds;
use crate::blend_build::curvature_fit::StationDemand;
use pm_geometry::test_support::PolynomialSections;

impl Net {
    fn boundary(&self, u: f64) -> Boundary {
        let (lo, hi) = self.spline().u_knots().range();
        assert!(u == lo || u == hi);
        self.strip.boundary(usize::from(u == hi))
    }

    fn check_motion(
        &self,
        build: &Build<'_>,
        interval: (f64, f64),
        enclose: &(impl Fn(&[Patch], [SectionSolution; 3]) -> Option<CurvatureBounds> + Sync),
    ) -> Result<(), SectionRejection> {
        self.verify_motion(build, interval, &mut Vec::new(), enclose)
            .map(|_| ())
    }

    fn verify(&self) -> Result<[usize; 2], UnverifiedContact> {
        let mut spans = [0; 2];
        for (i, spring) in self.springs.iter().enumerate() {
            for pair in self.stations.windows(2) {
                spans[i] += spring.verify(Range::new(pair[0].u, pair[1].u))?;
            }
        }
        Ok(spans)
    }
}

/// Tangency through a shared section, including the two continued ends.
/// Use the larger travel bound of the two incident spans in each direction.
/// A failed proof does not establish a crease.
pub(super) fn tangent_join(left: &Surface, right: &Surface) -> Result<usize, UnverifiedContact> {
    let (Surface::Nurbs(a), Surface::Nurbs(b)) = (left, right) else {
        unreachable!()
    };
    assert_eq!(a.v_knots(), b.v_knots());
    let (_, lo, u) = a.u_knots().intervals().next_back().unwrap();
    let (_, start, hi) = b.u_knots().intervals().next().unwrap();
    assert_eq!(u, start);
    crate::blend_build::tests::tangent_sections(
        (left, Range::new(lo, u)),
        (right, Range::new(start, hi)),
        a.v_knots().intervals().map(|(_, v, w)| Range::new(v, w)),
    )
}

/// Interpolate the guide on the given consecutive intervals. The inner
/// ends remain fixed through refinement and coarsening. Check all spans
/// after each new projection onto the common transverse basis.
pub(super) fn joined(
    build: &Build<'_>,
    supports: [&Surface; 2],
    shape: f64,
    closed: bool,
    ends: &[f64],
) -> Vec<Surface> {
    fit_with_check(build, supports, shape, Ends::initial(closed), ends, |_, _| Ok(()))
        .into_iter()
        .map(|net| Surface::Nurbs(net.strip.net))
        .collect()
}

/// Apply the same interval requirements to a new fit and to every
/// trial merge. The reference may change at each fixed inner end.
fn fit_with_check(
    build: &Build<'_>,
    supports: [&Surface; 2],
    shape: f64,
    limits: Ends<'_>,
    ends: &[f64],
    check: impl Fn(&Net, (f64, f64)) -> Result<(), SectionRejection> + Sync,
) -> Vec<Net> {
    for (i, support) in supports.into_iter().enumerate() {
        assert_eq!(support, build.definition.support_at(i).surface());
    }
    let (nets, _) = build
        .curvature_fit(
            shape,
            limits,
            ends,
            &Arc::default(),
            StationDemand::Position,
            |net, interval| {
                net.check_contacts(interval)?;
                check(net, interval)
            },
        )
        .unwrap();
    for net in &nets {
        net.verify().expect("both contacts on the final net");
    }
    let bands: Vec<_> = nets.iter().map(|net| Surface::Nurbs(net.strip.net.clone())).collect();
    inverse::check(&bands);
    nets
}

/// For each fixed u the level has Bernstein coefficients in v which are
/// convex combinations of the corresponding columns of this tensor. Read
/// from the spring outwards. A negative start and a positive end with no
/// possible return to a nonpositive coefficient give exactly one root.
fn verify_departure(patch: &Patch, spring: f64, level: impl Fn(f64, &mut [Range; LEVEL_PATCH_POINTS]) -> usize) {
    let r = patch.region();
    let (a, b) = (r.min.y, r.max.y);
    assert!(a >= spring || b <= spring);
    let at_spring = a == spring || b == spring;
    let sign = if (a >= spring) == (spring > 0.0) { 1.0 } else { -1.0 };
    let mut buffer = [Range::point(0.0); LEVEL_PATCH_POINTS];
    // The wrong side of the tolerance band is excluded on the entire patch.
    let count = level(-sign * FIT_ACCURACY, &mut buffer);
    assert!(
        buffer[..count].iter().all(|x| x.scaled(sign).lo() > 0.0),
        "material at {spring}, {r:?}"
    );
    let count = level(sign * FIT_ACCURACY, &mut buffer);
    if !at_spring {
        assert!(
            buffer[..count].iter().all(|x| x.scaled(sign).lo() > 0.0),
            "return at {spring}, {r:?}"
        );
        return;
    }
    // Both polynomial degrees are the same, including after composition
    // with an implicit level of higher degree.
    let size = count.isqrt();
    assert_eq!(size * size, count);
    let mut columns: Vec<_> = (0..size)
        .map(|j| {
            buffer[..count]
                .chunks_exact(size)
                .map(|row| row[j].scaled(sign))
                .reduce(Range::union)
                .unwrap()
        })
        .collect();
    if b == spring {
        columns.reverse();
    }
    assert!(
        columns[0].hi() < 0.0 && columns[size - 1].lo() > 0.0,
        "escape at {spring}, {r:?}: {columns:?}"
    );
    assert!(
        columns.windows(2).all(|p| p[0].hi() < 0.0 || p[1].lo() > 0.0),
        "direction at {spring}, {r:?}: {columns:?}"
    );
}

/// Cut the outer spans at the springs. On each resulting rectangle
/// check regularity and departure from both support levels.
fn verify_sides(band: &Surface, level: impl Fn(&Patch, usize, f64, &mut [Range; LEVEL_PATCH_POINTS]) -> usize) {
    let Surface::Nurbs(net) = band else { unreachable!() };
    for (_, u0, u1) in net.u_knots().intervals() {
        for (_, v0, v1) in net.v_knots().intervals() {
            let rect = |a, b| pm_numerics::Box2::new(Vec2::new(u0, a), Vec2::new(u1, b));
            let span = net.exact_patch(rect(v0, v1)).unwrap();
            assert!(
                !span.normal_coefficients([false; 4]).cone().is_all(),
                "regularity on {:?}",
                span.region()
            );
            for [lo, hi] in [[v0, -1.0], [-1.0, 1.0], [1.0, v1]] {
                let (l, h) = (v0.max(lo), v1.min(hi));
                if l < h {
                    let patch = span.subdivided(rect(l, h));
                    for (side, spring) in [-1.0, 1.0].into_iter().enumerate() {
                        verify_departure(&patch, spring, |offset, buffer| level(&patch, side, offset, buffer));
                    }
                }
            }
        }
    }
}

fn verify_rim(band: &Surface, supports: [&Surface; 2]) {
    verify_sides(band, |patch, side, offset, buffer| {
        supports[side]
            .implicit()
            .unwrap()
            .level_over(patch, offset, buffer)
            .unwrap()
    });
}

pub(super) fn fit_net(
    build: &Build<'_>,
    supports: [&Surface; 2],
    shape: f64,
    closed: bool,
    range: (f64, f64),
) -> Surface {
    let band = joined(build, supports, shape, closed, &[range.0, range.1])
        .pop()
        .unwrap();
    verify_rim(&band, supports);
    band
}

/// Fit the strip once. Check its actual knots, including both
/// continuations, against an independently enclosed moving section.
fn checked_rim(size: BallSize, shape: f64, closed: bool) -> Arc<NurbsSurface> {
    let (mantle, cut, rim) = oblique_rim();
    let end = if closed { 2.0 * PI } else { PI };
    let blend = ball_blend(&mantle, &cut, &rim, size, end);
    let build = Build::of_surface(&blend);
    let band = fit_net(&build, [&mantle, &cut], shape, closed, (0.0, end));
    let Surface::Nurbs(net) = band else { unreachable!() };
    verify_moving(patch_rows(&net), &blend, shape, |row, data| {
        pm_geometry::test_support::rim_section_error(row, &blend, shape, data)
    });
    net
}

/// Check the exact parameter line the spring would deliver as an Edge,
/// separately against each image. Keep the budget of the original
/// station span when the end cut shortens the contact.
fn check_spring(net: &Net, i: usize, ends: [f64; 2], definition: &BlendDefinition) {
    let [a, b] = ends;
    let spring = &net.springs[i];
    let side = [SupportSide::Left, SupportSide::Right][i];
    let actual = net.strip.verified_spring(definition, side, Range::new(a, b)).unwrap();
    assert_eq!(&actual.on_blend, spring.band.pcurve());
    if !definition.reframes(i) {
        assert_eq!(&actual.on_support, spring.support.pcurve());
    }
    let given = definition.given_support(i).surface();
    for u in part_bounds(a, b, INTERVALS) {
        let uv = actual.on_support.eval(u);
        let on = actual.on_blend.eval(u);
        let p = actual.curve.eval(u);
        assert!(p.dist(net.spline().eval(on.x, on.y)) <= FIT_ACCURACY);
        assert!(p.dist(given.eval(uv.x, uv.y)) <= actual.tolerance());
    }
}

#[test]
fn the_moving_section_uses_the_sphere_frame_of_the_solve() {
    let ends = [-PI / 16.0, PI / 16.0];
    let shape = 0.5;
    let [ordinary, rotated] = [false, true].map(|near| {
        let blend = crate::blend_build::frames::tests::sphere_on_plate(near, (ends[0], ends[1]));
        let definition = blend.definition();
        assert_eq!(definition.reframes(0), near);
        let supports = [definition.left().surface(), definition.right().surface()];
        let build = Build::of_surface(&blend);
        let fit = fit_with_check(&build, supports, shape, Ends::initial(false), &ends, |_, _| Ok(()))
            .pop()
            .unwrap();
        verify_moving(patch_rows(fit.spline()), &blend, shape, |row, data| {
            definition.row_proofs().section_error(row, shape, data, None, |_| true)
        });
        let initial = BlendBuild::new(definition.clone(), None).unwrap();
        let bounds = initial.verified_curvature_strip(fit.spline(), shape).unwrap();
        assert!(bounds.intervals >= fit.spline().u_knots().intervals().count());
        assert!(bounds.position.value() <= FIT_ACCURACY);
        assert!(bounds.reach.iter().all(|length| length.value() > 0.0));
        let end = fit.stations.last().unwrap();
        let places = [0, 1].map(|i| end.on_support(i)[0]);
        let reversed = definition.restarted(BlendStart::Section(ends[1], places)).unwrap();
        let from_end = BlendBuild::new(reversed, None).unwrap();
        let backwards = from_end.verified_curvature_strip(fit.spline(), shape).unwrap();
        assert!(backwards.position.value() <= FIT_ACCURACY);
        assert!(backwards.reach.iter().all(|length| length.value() > 0.0));
        let net = fit.spline();
        let shifted = NurbsSurface::new(
            net.u_knots().clone(),
            net.v_knots().clone(),
            net.points().iter().map(|&p| p + Vec3::Z).collect(),
            vec![],
        )
        .unwrap();
        assert!(matches!(
            initial.verified_curvature_strip(&shifted, shape),
            Err(SectionRejection::Fit { .. })
        ));
        for i in [0, 1] {
            check_spring(&fit, i, ends, definition);
            check_spring(&fit, i, ends.map(|u| u / 2.0), definition);
        }
        Surface::Nurbs(fit.strip.net)
    });
    for u in part_bounds(ends[0], ends[1], INTERVALS) {
        for v in part_bounds(-1.0, 1.0, INTERVALS) {
            assert!(ordinary.eval(u, v).dist(rotated.eval(u, v)) <= 2.0 * FIT_ACCURACY);
        }
    }
}

#[test]
fn the_adaptive_grid_includes_the_free_ends() {
    let net = checked_rim(BallSize::Radius(Law::Constant(BALL)), 0.5, false);
    let (mantle, cut, rim) = oblique_rim();
    let blend = ball_blend(&mantle, &cut, &rim, BallSize::Radius(Law::Constant(BALL)), PI);
    verify_moving(patch_rows(&net), &blend, 0.5, |row, data| {
        blend
            .definition()
            .row_proofs()
            .section_error(row, 0.5, data, None, |_| true)
    });
    let spans: Vec<_> = net.u_knots().intervals().map(|(_, a, b)| b - a).collect();
    let longest = spans.iter().copied().fold(0.0, f64::max);
    assert!(spans[0] < longest && spans[spans.len() - 1] < longest);
    assert!(spans.len() < 4 * INTERVALS, "fewer rows than the verified uniform fit");
}

/// The same spring verified on either side of the stored seam,
/// including a complete interval rolled past the first period.
#[test]
fn retained_contact_uses_the_unrolled_periodic_spring() {
    let (mantle, cut, rim) = oblique_rim();
    let turn = 2.0 * PI;
    let blend = ball_blend(&mantle, &cut, &rim, BallSize::Radius(Law::Constant(BALL)), turn);
    let build = Build::of_surface(&blend);
    let fit = fit_with_check(
        &build,
        [&mantle, &cut],
        0.5,
        Ends::initial(true),
        &[0.0, turn],
        |_, _| Ok(()),
    )
    .pop()
    .unwrap();
    let quarter = turn / 4.0;
    for i in [0, 1] {
        for seam in [0.0, turn] {
            let keep = Range::new(seam - quarter, seam + quarter);
            let rows: Vec<_> = fit.strip.retained_rows(keep).collect();
            assert_eq!(rows.first().unwrap().1.lo(), keep.lo());
            assert_eq!(rows.last().unwrap().1.hi(), keep.hi());
            assert!(rows.windows(2).all(|p| p[0].1.hi() == p[1].1.lo()));
            check_spring(&fit, i, [keep.lo(), keep.hi()], blend.definition());
        }
    }
}

/// An end of a retained interval comes from a measurement and can lie a rounding beside a knot. The piece between the
/// two is no row: over it every bound would be rounding over rounding, and no contact could be proven.
#[test]
fn a_retained_interval_that_ends_a_rounding_beyond_a_knot_has_the_rows_up_to_the_knot() {
    let (mantle, cut, rim) = oblique_rim();
    let turn = 2.0 * PI;
    let blend = ball_blend(&mantle, &cut, &rim, BallSize::Radius(Law::Constant(BALL)), turn);
    let build = Build::of_surface(&blend);
    let fit = fit_with_check(
        &build,
        [&mantle, &cut],
        0.5,
        Ends::initial(true),
        &[0.0, turn],
        |_, _| Ok(()),
    )
    .pop()
    .unwrap();
    let knots: Vec<f64> = fit.strip.net.u_knots().intervals().map(|(_, lo, _)| lo).collect();
    let (first, last) = (knots[1], knots[knots.len() - 1]);
    let rows = |keep: Range| fit.strip.retained_rows(keep).collect::<Vec<_>>();
    let wider = Range::new(first.next_down(), last.next_up());
    assert_eq!(rows(wider).len(), knots.len() - 2);
    assert_eq!(rows(wider), rows(Range::new(first, last)));
    for i in [0, 1] {
        check_spring(&fit, i, [wider.lo(), wider.hi()], blend.definition());
    }
    // An interval that is a sliver itself is one row.
    let sliver = Range::new(first, first.next_up());
    assert!(rows(sliver).into_iter().map(|(_, part)| part).eq([sliver]));
}

/// One span fits into the available parameter range, but neither
/// of its halves does. The rejected check locates the original span.
#[test]
fn the_last_resolved_grid_supplies_the_spring_failure() {
    use crate::blend_build::longitudinal::{Residual, Stations};
    use pm_numerics::{parameter_resolution_at, same_parameter};

    let (blend, _, _, _) = graphs(0.0, 0.0, BallSize::Radius(Law::Constant(BALL)));
    let build = Build::of_surface(&blend);
    let centre = build.march(&build.first().unwrap(), 0.0).unwrap();
    let mut stations = Stations::new(&build, &[centre]);
    let w = 0.75 * parameter_resolution_at(0.0);
    assert!(!same_parameter(-w, w) && same_parameter(0.0, w));
    let failure = SectionRejection::Spring {
        side: SupportSide::Right,
        failure: UnverifiedContact::Differential {
            range: Range::new(-w, w),
            bounds: None,
            budget: ContactBudget::over([UpperBound::new(BALL); 2], LINEAR_RESOLUTION).unwrap(),
        },
    };
    let run = |stations: &mut Stations<'_, '_>, half: f64| {
        stations.fit(
            &[-half, half],
            &[],
            |_, _| Ok(()),
            crate::blend_build::longitudinal::one_by_one(|_, _: pm_geometry::SectionSolution| {
                Ok(Residual {
                    section: 0.0,
                    contacts: [0.0; 2],
                })
            }),
            crate::blend_build::longitudinal::one_by_one(|_, _: (f64, f64)| Err::<(), _>(failure)),
        )
    };
    assert_eq!(run(&mut stations, w), Err(failure));
    assert!(matches!(
        run(&mut stations, w / 2.0),
        Err(SectionRejection::Fit { deviation: None, .. })
    ));
}

/// The stations shape the fit and the interval checks decide only a fit they accept: coarsening merges every span
/// of zero residual without a check, and the checks that reject the merged spans halve them again, at the breaks they
/// hold, until every span passes.
#[test]
fn the_checks_decide_only_a_fit_its_stations_accept() {
    use crate::blend_build::longitudinal::{Residual, Stations};

    let (blend, _, _, _) = graphs(0.0, 0.0, BallSize::Radius(Law::Constant(BALL)));
    let build = Build::of_surface(&blend);
    let first = build.first().unwrap();
    assert_eq!(first.u, -1.0);
    let mut stations = Stations::new(&build, &[first]);
    let mut checked = Vec::new();
    let (fit, _, checks) = stations
        .fit(
            &[-1.0, -0.5, 0.0, 0.5, 1.0],
            &[],
            |ts, _| Ok(ts.to_vec()),
            crate::blend_build::longitudinal::one_by_one(|_, _: pm_geometry::SectionSolution| {
                Ok(Residual {
                    section: 0.0,
                    contacts: [0.0; 2],
                })
            }),
            |ts: &Vec<f64>, intervals| {
                checked.push(ts.clone());
                intervals
                    .iter()
                    .map(|&(a, b)| {
                        if b - a > 0.5 {
                            Err(SectionRejection::Fit {
                                interval: (a, b),
                                error: pm_numerics::SolveError::NotConverged,
                                deviation: None,
                            })
                        } else {
                            Ok((a, b))
                        }
                    })
                    .collect()
            },
        )
        .unwrap();
    assert_eq!(
        checked,
        [vec![-1.0, 1.0], vec![-1.0, 0.0, 1.0], vec![-1.0, -0.5, 0.0, 0.5, 1.0]]
    );
    assert_eq!(fit, [-1.0, -0.5, 0.0, 0.5, 1.0]);
    assert_eq!(checks, [(-1.0, -0.5), (-0.5, 0.0), (0.0, 0.5), (0.5, 1.0)]);
}

/// Substituting the other spring separates the first Lane image from
/// the Curve. Both sides must report the original interval and witness.
#[test]
fn a_misplaced_spring_keeps_the_evidence_of_the_retained_curve_check() {
    use crate::GeometricAlgorithmsCurve;
    use pm_geometry::{BlendSurfaceError, SectionStop};

    let (blend, _, _, _) = graphs(0.0, 0.0, BallSize::Radius(Law::Constant(BALL)));
    let definition = blend.definition();
    let build = BlendBuild::new(definition.clone(), None).unwrap();
    let fit = build.fitted_curvature_strips(0.5, &[]).unwrap().pop().unwrap();
    let strip = fit.into_data();
    let band = Surface::Nurbs(strip.net.clone());
    let keep = Range::new(-0.5, 0.5);
    for side in [SupportSide::Left, SupportSide::Right] {
        let mut contact = strip.verified_spring(definition, side, keep).unwrap();
        // The special case against the general one: a spring proven over a range is proven over every part of it,
        // which a traced piece takes instead of proving its retained part again.
        for part in [keep, Range::new(-0.5, 0.1), Range::new(-0.2, 0.3), Range::new(0.4, 0.5)] {
            assert_eq!(strip.verify_retained_spring(definition, side, &contact, part), Ok(()));
        }
        contact.on_blend = contact
            .on_blend
            .affine_image([Vec2::X, -Vec2::Y], Vec2::ZERO)
            .unwrap()
            .0;
        let miss = contact
            .curve
            .verified_on_surface(
                &band,
                &contact.on_blend,
                keep.lo(),
                keep.hi(),
                Range::point(LINEAR_RESOLUTION),
            )
            .unwrap_err();
        assert!(miss.measured > miss.tolerance);
        let failure = UnverifiedContact::Position(miss);
        let expected = SectionStop::unresolved(miss.range.lo(), SectionRejection::Spring { side, failure });
        assert_eq!(
            strip.verify_retained_spring(definition, side, &contact, keep),
            Err(BlendSurfaceError::NoSection(expected))
        );
    }
}

#[test]
fn the_moving_section_agrees_through_the_periodic_seam() {
    checked_rim(BallSize::Radius(Law::Constant(BALL)), 0.5, true);
}

#[test]
fn the_whole_strip_agrees_after_reversal_and_a_move_of_the_cylinder_seam() {
    let (mantle, cut, rim) = oblique_rim();
    let Surface::Cylinder(wall) = &mantle else {
        unreachable!()
    };
    let frame = wall.frame();
    let shifted = Frame::new(frame.origin(), frame.z(), frame.y()).unwrap();
    let moved = Surface::Cylinder(Cylinder::new(shifted, wall.radius()));
    let course = rim.reversed();
    let size = BallSize::Radius(Law::Constant(BALL));
    let end = 2.0 * PI;
    let shape = 0.5;
    let reversed = ball_blend(&cut, &moved, &course, size.clone(), end);
    let band = fit_net(&Build::of_surface(&reversed), [&cut, &moved], shape, true, (0.0, end));
    let Surface::Nurbs(net) = band else { unreachable!() };

    // Both parameters run backwards. Negating the original limits
    // puts each patch over exactly the same physical places in the
    // reference, with neither a seam shift nor a rounded subtraction.
    let reference = ball_over(&mantle, &cut, &rim, size, (-end, 0.0));
    let rows = patch_rows(&net).rev().map(|row| {
        row.into_iter()
            .rev()
            .map(|patch| {
                let r = patch.region();
                let controls = (0..=DEGREE)
                    .rev()
                    .flat_map(|i| (0..=DEGREE).rev().map(move |j| patch.point(i, j)))
                    .collect();
                biquintic(pm_numerics::Box2::new(-r.max, -r.min), controls)
            })
            .collect()
    });
    verify_moving(rows, &reference, shape, |row, data| {
        pm_geometry::test_support::rim_section_error(row, &reference, shape, data)
    });
}

#[test]
fn the_moving_section_agrees_with_short_transitions_and_near_coincident_joints() {
    for shape in [0.1, 1.0 - 1e-10, 1.0 - 2e-12] {
        checked_rim(BallSize::Radius(Law::Constant(BALL)), shape, false);
    }
}

#[test]
fn adaptive_radius_and_width_follow_the_travel_on_the_ellipse() {
    let (a, b) = (Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: BALL });
    let course = Law::linear(a, b);
    for (size, shape) in [
        (BallSize::Width(course.clone()), 0.3),
        (BallSize::Radius(course.clone()), 0.3),
        (BallSize::Radius(course), 1.0),
        (BallSize::Width(Law::smooth(a, b)), 0.3),
    ] {
        checked_rim(size, shape, false);
    }
}

/// Measure the enclosure over the full net. Probe an accepted interval
/// against an independent section and a deliberately displaced row.
fn verify_moving(
    rows: impl Iterator<Item = Vec<Patch>>,
    blend: &BlendSurface,
    shape: f64,
    enclose: impl Fn(&[Patch], [SectionSolution; 3]) -> Option<CurvatureBounds> + Sync,
) {
    let build = Build::of_surface(blend);
    let mut probed = false;
    let time = Instant::now();

    let mut reach = [f64::INFINITY; 2];
    let mut count = 0;
    let mut worst = 0.0_f64;
    let mut start = build.first().unwrap();
    let mut row_count = 0;
    for row in rows {
        row_count += 1;
        let r = row[0].region();
        let (a, b) = (r.min.x, r.max.x);
        assert_eq!(start.u, a, "matched station between fitted rows");
        let end = build.march(&start, b).unwrap();
        build
            .verify_row(&row, [start, end], &enclose, |[l, m, h], bounds| {
                let CurvatureBounds {
                    position: error,
                    reach: lengths,
                    forward,
                    ..
                } = bounds;
                assert!(forward.value() > 0.0);
                for (total, here) in reach.iter_mut().zip(lengths) {
                    *total = total.min(here.value());
                }
                let quarter = part_bound(a, b, 4, 1);
                if !probed && l.u <= quarter && quarter <= h.u {
                    probed = true;
                    let distorted: Vec<_> = row.iter().map(perturbed).collect();
                    let error = enclose(&distorted, [l, m, h]);
                    assert!(
                        error.is_some_and(|b| b.position.value() > FIT_ACCURACY),
                        "missed a displacement between stations"
                    );
                }
                worst = worst.max(error.value());
                count += 1;
            })
            .unwrap();
        start = end;
    }
    assert!(
        reach
            .into_iter()
            .all(|length| length.is_finite() && length > pm_numerics::PARAMETER_RESOLUTION)
    );
    assert!(probed, "verified a deliberate departure between sampled stations");
    assert_eq!(start.u, blend.range().1, "verified the full extent");
    eprintln!(
        "{:?} shape {shape}, {} rows, {count} intervals, bound {worst}, reach {reach:?}, {:?}",
        blend.section().ball_size().unwrap(),
        row_count,
        time.elapsed()
    );
}

/// Extract each full polynomial row once, in knot order.
fn patch_rows(net: &NurbsSurface) -> impl DoubleEndedIterator<Item = Vec<Patch>> + '_ {
    net.u_knots()
        .intervals()
        .map(move |(_, a, _)| net.patch_row(a).collect())
}

/// A polynomial patch on the given domain in row-major order.
fn biquintic(r: pm_numerics::Box2, controls: Vec<Vec3>) -> Patch {
    let knots = |a, b| {
        let mut knots = vec![a; DEGREE + 1];
        knots.extend([b; DEGREE + 1]);
        Arc::new(KnotVector::new(DEGREE, knots, false).unwrap())
    };
    NurbsSurface::new(knots(r.min.x, r.max.x), knots(r.min.y, r.max.y), controls, vec![])
        .unwrap()
        .exact_patch(r)
        .unwrap()
}

/// Translate a full transverse section by 10 d t²(1−t)²(2t−1) in z.
/// At one quarter of the span this moves it by four fit tolerances.
/// The displacement vanishes at both ends and the middle, its rate
/// vanishes at the ends too.
fn perturbed(patch: &Patch) -> Patch {
    let r = patch.region();
    let d = 4.0 * FIT_ACCURACY / (45.0 / 256.0);
    let controls = [0.0, 0.0, -d, d, 0.0, 0.0]
        .into_iter()
        .enumerate()
        .flat_map(|(i, dz)| (0..=DEGREE).map(move |j| patch.point(i, j) + Vec3::Z * dz))
        .collect();
    let altered = biquintic(r, controls);
    let shift = |u| {
        let at = |p: &Patch| p.derivatives_at(u, r.min.y).0;
        (at(&altered) - at(patch)).length()
    };
    let mid = Range::new(r.min.x, r.max.x).middle();
    for u in [r.min.x, mid, r.max.x] {
        assert!(shift(u) < pm_numerics::CORRECTOR_TARGET);
    }
    assert!(shift(Range::new(r.min.x, mid).middle()) > 3.0 * FIT_ACCURACY);
    altered
}

/// Two quadratic graphs meet along C(u) = (u, h u², −h u²).
/// Their offsets from C are (0, k(v² + uv), v) and (0, v, k(v² + 2uv)).
/// Each contact moves in both coordinates, and both forms have
/// mixed terms. At h = k = 0 these are the two planes.
fn graphs(h: f64, k: f64, size: BallSize) -> (BlendSurface, [Surface; 2], [Patch; 2], Segment<Vec3>) {
    use pm_numerics::Box2;
    let extent = 4.0;
    let axis = [-extent, 0.0, extent];
    let squares = [extent * extent, -extent * extent, extent * extent];
    let box_uv = Box2::new(Vec2::new(-extent, -extent), Vec2::new(extent, extent));
    let knots = Arc::new(KnotVector::new(2, vec![-extent, -extent, -extent, extent, extent, extent], false).unwrap());
    let graph = |points| {
        let surface = Arc::new(NurbsSurface::new(knots.clone(), knots.clone(), points, Vec::new()).unwrap());
        let patch = surface.exact_patch(box_uv).unwrap();
        (Surface::Nurbs(surface), patch)
    };
    let (a, b) = (-1.0, 1.0);
    let base = |u, s| Vec3::new(u, h * s, -h * s);
    let path = Segment::polynomial(a, b, &[base(a, a * a), base(0.0, a * b), base(b, b * b)]);
    let edge = Curve::Nurbs(Arc::new(
        NurbsCurve::from_joined_pieces(std::slice::from_ref(&path), 1).unwrap(),
    ));
    let mut first = Vec::new();
    let mut second = Vec::new();
    for (u, s) in axis.into_iter().zip(squares) {
        for (v, t) in axis.into_iter().zip(squares) {
            first.push(base(u, s) + Vec3::new(0.0, k * (t + u * v), v));
            second.push(base(u, s) + Vec3::new(0.0, v, k * (t + 2.0 * u * v)));
        }
    }
    let (left, p) = graph(first);
    let (right, q) = graph(second);
    let blend = BlendSurface::new(
        BlendSupport::Surface(left.clone(), NormalSide::Negative),
        BlendSupport::Surface(right.clone(), NormalSide::Negative),
        Arc::new(BlendSection::Ball {
            size,
            curve: BallCurve::Arc,
        }),
        edge.clone(),
        a,
        b,
        BlendStart::Edge([Vec2::new(a, 0.0); 2]),
    )
    .unwrap();

    (blend, [left, right], [p, q], path)
}

/// A complete strip keeps its own parameters, including its springs.
#[test]
fn the_band_of_a_curvature_fit_uses_the_delivered_surface() {
    use crate::GeometricAlgorithmsBlended;
    use pm_geometry::Blended;
    let (blend, walls, _, _) = graphs(0.0, 0.0, BallSize::Radius(Law::Constant(BALL)));
    let initial = BlendBuild::new(blend.definition().clone(), None).unwrap();
    let fit = initial.fitted_curvature_strips(0.5, &[]).unwrap().pop().unwrap();
    let limits = fit.bounds.transverse_range();
    let reference = fit.reference;
    let band = Blended::with_curvature(blend.definition().clone(), fit.into_data(), reference).unwrap();
    assert!(band.symmetry.is_none() && band.procedural().is_none());
    let (definition, data, _) = band.curvature().unwrap();
    let Surface::Nurbs(net) = &band.surface else { panic!() };
    assert!(Arc::ptr_eq(net, &data.net));
    let range = Range::new(definition.t0(), definition.t1());
    assert_eq!(band.contact_places(), (-1.0, 1.0));
    assert_eq!(band.section_range(), limits.ends());
    assert!(band.band_folds(range.lo(), range.hi()).is_none());
    for u in [range.lo() - 1.0, range.hi() + 1.0] {
        assert!(band.ball_and_contacts(u).is_err());
        assert!(band.start_places(u).is_none());
    }
    assert!((band.centre_length(range).unwrap() - 2.0).abs() <= LINEAR_RESOLUTION);
    for side in [SupportSide::Left, SupportSide::Right] {
        let i = side.index();
        let contact = band.contact(side, range.lo(), range.hi()).unwrap();
        let retained = Range::new(-0.5, 0.5);
        data.verify_retained_spring(definition, side, &contact, retained)
            .unwrap();
        let mut wrong = contact.clone();
        wrong.on_blend = band.cross(0.0);
        assert!(data.verify_retained_spring(definition, side, &wrong, retained).is_err());
        for u in part_bounds(range.lo(), range.hi(), INTERVALS) {
            let at = contact.curve.eval(u);
            let (centre, pair) = band.ball_and_contacts(u).unwrap();
            let uv = band.start_places(u).unwrap()[i];
            assert!(at.dist(walls[i].eval(uv.x, uv.y)) <= LINEAR_RESOLUTION);
            assert!(at.dist(pair[i]) <= LINEAR_RESOLUTION);
            assert!(at.dist(band.contact_at(side, u).unwrap()) <= LINEAR_RESOLUTION);
            let parameter = contact.on_blend.eval(u);
            let hit = band.place_of(parameter, u);
            assert!(band.cross_curve(u).eval(hit.y).dist(at) <= LINEAR_RESOLUTION);
            assert!(band.centre_at(u).dist(centre) <= LINEAR_RESOLUTION);
            assert!((band.ball_through(centre, 0.0).unwrap() - u).abs() <= LINEAR_RESOLUTION);
            assert!((band.section_through(at, 0.0).unwrap() - u).abs() <= LINEAR_RESOLUTION);
            let facing = band.surface.normal(u, hit.y).dot(at - centre);
            assert_eq!(facing < 0.0, band.normal_reversed);
        }
    }
}

/// A band on the Edge from −1 to 1 whose radius grows from 1 to 2 mm, with its definition.
fn growing_band() -> (pm_geometry::Blended, BlendDefinition) {
    use pm_geometry::{Blended, Line};
    let radius = Law::linear(Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: 2.0 });
    let (blend, _, _, _) = graphs(0.0, 0.0, BallSize::Radius(radius));
    let d = blend.definition();
    let definition = BlendDefinition::new(
        d.left().clone(),
        d.right().clone(),
        d.section().clone(),
        Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
        blend.range(),
        *d.start(),
    )
    .unwrap();
    let initial = BlendBuild::new(definition.clone(), None).unwrap();
    let fit = initial.fitted_curvature_strips(0.5, &[]).unwrap().pop().unwrap();
    let reference = fit.reference;
    let core = Blended::with_curvature(definition.clone(), fit.into_data(), reference).unwrap();
    (core, definition)
}

/// The strip of a band and the range of its knots along the Edge.
fn strip_of(band: &pm_geometry::Blended) -> (&CurvatureStrip, Range) {
    let (_, strip, _) = band.curvature().unwrap();
    let (lo, hi) = strip.net.u_knots().range();
    (strip, Range::new(lo, hi))
}

/// Both ends follow the original radius law and the original chunk
/// grid, independently of the order in which the cap searches grow
/// and of what the rows beyond the Edge rest on.
#[test]
fn the_curvature_window_keeps_the_selected_course_and_the_end_jets() {
    use crate::{GeometricAlgorithmsBlended, RowsBeyond};
    let (core, definition) = growing_band();
    let left = definition.chunk_end(false, 1);
    let right = definition.chunk_end(true, 1);
    let forward = core.extended(left, right, RowsBeyond::Proven);
    let bands = [RowsBeyond::Proven, RowsBeyond::Owed].map(|rows| {
        let backward = core.extended(0.0, right, rows).extended(left, 0.0, rows);
        (rows, [core.extended(left, right, rows), backward])
    });
    for (rows, bands) in &bands {
        for band in bands {
            let (strip, whole) = strip_of(band);
            assert_eq!(whole, Range::new(left, right));
            let proven = strip.proven.unwrap();
            match rows {
                RowsBeyond::Proven => assert_eq!(proven.rows, whole),
                RowsBeyond::Owed => assert_eq!(proven.rows.ends(), (definition.t0(), definition.t1())),
            }
            assert!(proven.motion.position.value() <= FIT_ACCURACY);
            for u in part_bounds(left, right, INTERVALS) {
                let (centre, pair) = band.ball_and_contacts(u).unwrap();
                let radius = 1.0 + (u + 1.0) / 2.0;
                assert!((centre.dist(pair[0]) - radius).abs() <= LINEAR_RESOLUTION);
                assert!(centre.dist(forward.centre_at(u)) <= LINEAR_RESOLUTION);
                assert!((band.ball_through(centre, 0.0).unwrap() - u).abs() <= LINEAR_RESOLUTION);
                for v in [-1.0, 0.0, 1.0] {
                    let p = band.surface.eval(u, v);
                    assert!(p.dist(forward.surface.eval(u, v)) <= LINEAR_RESOLUTION);
                    assert!((band.section_through(p, 0.0).unwrap() - u).abs() <= LINEAR_RESOLUTION);
                }
            }
            let same = band.extended(left, right, *rows);
            assert!(Arc::ptr_eq(&strip.net, &same.curvature().unwrap().1.net));
        }
    }
    assert_eq!(strip_of(&core).1.ends(), (definition.t0(), definition.t1()));
}

/// What a Face keeps of a strip whose rows beyond the Edge owe their proof: the rows under it and those of its room,
/// each proven, on the polynomials as they were fitted. The Surface ends there.
#[test]
fn a_face_keeps_the_rows_of_a_strip_that_are_proven() {
    use crate::{GeometricAlgorithmsBlended, RowsBeyond};
    use pm_geometry::{DomainLimit, SurfaceSide};
    use pm_numerics::Box2;
    let (core, definition) = growing_band();
    let edge = Range::new(definition.t0(), definition.t1());
    let band = core.extended(-3.0, 3.0, RowsBeyond::Owed);
    let (strip, whole) = strip_of(&band);
    let knots: Vec<f64> = [whole.lo()]
        .into_iter()
        .chain(strip.net.u_knots().intervals().map(|(_, _, b)| b))
        .collect();
    let past = knots.iter().position(|&u| u > edge.hi()).unwrap();
    assert!(
        past + 2 < knots.len() && knots[1] < edge.lo(),
        "rows beyond both ends: {knots:?}"
    );
    let into = |i: usize| Range::new(knots[i], knots[i + 1]).middle();
    // The Face and its room, and the rows that stay: whole rows, on the Edge at least the fit itself.
    let cases = [
        (edge, edge, edge),
        (
            Range::new(0.0, into(past)),
            edge,
            Range::new(edge.lo(), knots[past + 1]),
        ),
        (
            edge,
            Range::new(0.0, into(past)),
            Range::new(edge.lo(), knots[past + 1]),
        ),
        (
            Range::new(into(0), 0.0),
            Range::new(-10.0, 0.0),
            Range::new(knots[0], edge.hi()),
        ),
        (edge, whole, whole),
    ];
    for (needed, room, kept) in cases {
        let face = band.proven_over(needed, room).unwrap();
        let (own, _) = strip_of(&face);
        let proven = own.proven.unwrap();
        assert_eq!(proven.rows, kept, "a Face over {needed:?} with the room {room:?}");
        assert!(proven.motion.position.value() <= FIT_ACCURACY);
        let domain = face.surface.domain(Box2::unbounded());
        assert_eq!((domain.range.min.x, domain.range.max.x), kept.ends());
        let ends = [SurfaceSide::UMin, SurfaceSide::UMax].map(|side| domain.limit(side));
        assert_eq!(ends, [Some(DomainLimit::EndOfData); 2]);
        assert_eq!(own.net.points(), strip.net.points());
        assert_eq!(face.contact_ref, band.contact_ref);
        // Nothing is left to prove for a Face that shrinks.
        let again = face.proven_over(edge, edge).unwrap();
        assert_eq!(strip_of(&again).0.proven, own.proven);
    }
    // A band that owes nothing stays as it is.
    let proven = core.extended(-3.0, 3.0, RowsBeyond::Proven);
    let same = proven.proven_over(edge, edge).unwrap();
    assert!(Arc::ptr_eq(&strip_of(&same).0.net, &strip_of(&proven).0.net));
}

/// A row beyond the Edge that lies off the prescribed section ends the room of a Face before it, and leaves a Face on
/// it without its band.
#[test]
fn a_face_on_a_row_without_a_proof_is_refused() {
    use crate::{GeometricAlgorithmsBlended, RowsBeyond};
    use pm_geometry::{Blended, SectionStop};
    use pm_numerics::Box2;
    let (core, definition) = growing_band();
    let edge = Range::new(definition.t0(), definition.t1());
    let band = core.extended(-1.0, 3.0, RowsBeyond::Owed);
    let arc = *band.curvature().unwrap().2;
    let (strip, whole) = strip_of(&band);
    // The outermost rows of controls move: only the last row of the strip reads them.
    let columns = strip.net.v_knots().count();
    let mut points = strip.net.points().to_vec();
    let last = points.len() - columns;
    for p in &mut points[last..] {
        *p = *p + Vec3::Z * LINEAR_RESOLUTION;
    }
    let (u, v) = (strip.net.u_knots().clone(), strip.net.v_knots().clone());
    let domain = strip.net.domain(Box2::unbounded()).range;
    let net = NurbsSurface::new(u, v, points, Vec::new())
        .unwrap()
        .limited_to_data(domain);
    let moved = CurvatureStrip {
        net: Arc::new(net),
        ..strip.clone()
    };
    let (_, before, _) = strip.net.u_knots().intervals().last().unwrap();
    let band = Blended::with_curvature(definition, moved, arc).unwrap();
    let kept = band.proven_over(edge, whole).unwrap();
    assert_eq!(strip_of(&kept).0.proven.unwrap().rows, Range::new(edge.lo(), before));
    let refused = band.proven_over(whole, whole);
    assert!(
        matches!(
            refused,
            Err(BlendSurfaceError::NoSection(SectionStop {
                rejection: Some(SectionRejection::Fit { interval, .. }),
                ..
            })) if interval.0 >= before
        ),
        "{refused:?}"
    );
}

/// Without symmetry the selected profile reaches the same verified
/// net as the explicit fit. G3 still requires higher support derivatives.
#[test]
fn the_requested_profile_reaches_the_curvature_net() {
    use crate::{GeometricAlgorithmsBlended, GeometricAlgorithmsSurface};
    let size = BallSize::Radius(Law::Constant(BALL));
    let (blend, _, _, _) = graphs(1.0 / 16.0, 1.0 / 32.0, size.clone());
    let d = blend.definition();
    let request = |g3| {
        let section = Arc::new(BlendSection::Ball {
            size: size.clone(),
            curve: BallCurve::Curvature { shape: 0.5, g3 },
        });
        Surface::blend_opening(
            d.left(),
            d.right(),
            &section,
            d.edge(),
            blend.range(),
            true,
            *d.start(),
            None,
            None,
        )
    };
    let band = request(false).unwrap();
    let (_, strip, arc) = band.curvature().unwrap();
    assert_eq!(arc.shape(), 0.5);
    let initial = BlendBuild::new(d.clone(), None).unwrap();
    let direct = initial
        .fitted_curvature_strips(0.5, &[])
        .unwrap()
        .pop()
        .unwrap()
        .into_data();
    assert_eq!(strip, &direct);
    for side in [SupportSide::Left, SupportSide::Right] {
        assert!(band.contact(side, -0.5, 0.5).is_ok());
    }
    assert!(matches!(
        request(true),
        Err(pm_geometry::BlendSurfaceError::Unsupported)
    ));
}

/// A centre error changes the sector even if the Surface and both
/// springs still agree. Compare the same row with both centre paths.
#[test]
fn the_moving_comparison_includes_the_rolling_centre() {
    let (blend, _, _, _) = graphs(0.0, 0.0, BallSize::Radius(Law::Constant(BALL)));
    let initial = BlendBuild::new(blend.definition().clone(), None).unwrap();
    let fitted = initial.fitted_curvature_strips(0.5, &[]).unwrap();
    let strip = &fitted[0].strip;
    let row = patch_rows(&strip.net).next().unwrap();
    let r = row[0].region();
    let span = Range::new(r.min.x, r.max.x);
    let at = [span.lo(), span.middle(), span.hi()];
    let stations: [SectionSolution; 3] = Build::of(&initial).curvature_stations(&at).unwrap().try_into().unwrap();
    let offset = Vec3::Z * LINEAR_RESOLUTION;
    let mut changed = strip.centres.coefficients().to_vec();
    for piece in &mut changed {
        piece[0] = piece[0] + offset;
    }
    let shifted = pm_geometry::Pieces::from_power(strip.centres.breaks().to_vec(), changed);
    let check = |path| {
        blend
            .definition()
            .row_proofs()
            .section_error(&row, 0.5, stations, Some(path), |_| true)
            .unwrap()
            .position
    };
    assert!(check(&strip.centres).value() <= FIT_ACCURACY);
    assert!(check(&shifted).value() > FIT_ACCURACY);
    let unchanged = fitted[0].bounds.on_replacement(strip, strip, span).unwrap();
    assert!(unchanged.position.value() <= FIT_ACCURACY);
    assert!(unchanged.forward.value() > 0.0);
    let moved = CurvatureStrip {
        centres: Arc::new(shifted.clone()),
        ..strip.clone()
    };
    let transfer = fitted[0].bounds.on_replacement(strip, &moved, span).unwrap();
    assert!(transfer.position.value() >= offset.length());
    let changed_net = |change: fn(Vec3) -> Vec3| {
        let net = NurbsSurface::new(
            strip.net.u_knots().clone(),
            strip.net.v_knots().clone(),
            strip.net.points().iter().copied().map(change).collect(),
            Vec::new(),
        )
        .unwrap();
        CurvatureStrip {
            net: Arc::new(net),
            ..strip.clone()
        }
    };
    let translated = changed_net(|p| p + Vec3::Z);
    let transfer = fitted[0].bounds.on_replacement(strip, &translated, span).unwrap();
    assert!(transfer.position.value() >= Vec3::Z.length());
    let reflected = changed_net(|p| -p);
    assert!(fitted[0].bounds.on_replacement(strip, &reflected, span).is_none());
    let partial = Range::new(span.lo(), span.middle());
    assert!(fitted[0].bounds.on_replacement(strip, strip, partial).is_none());
    for path in [strip.centres.as_ref(), &shifted] {
        let bounded = blend
            .definition()
            .row_proofs()
            .section_error(&row, 0.5, stations, Some(path), |error| error <= FIT_ACCURACY);
        let full = check(path);
        assert_eq!(
            bounded.map(|b| b.position),
            (full.value() <= FIT_ACCURACY).then_some(full)
        );
    }
    for s in &stations {
        assert!(strip.centres.eval(s.u).dist(s.ball) <= FIT_ACCURACY);
    }
}

/// Radial distances are measured on the fitted strip, including its
/// continuations. Reversing the centre travel on the two planes makes
/// the radial frame fold at half the radius.
#[test]
fn the_ray_meets_the_fitted_strip_in_its_own_coordinates() {
    for (h, k) in [(0.0, 0.0), (1.0 / 16.0, 1.0 / 32.0)] {
        let (blend, _, _, _) = graphs(h, k, BallSize::Radius(Law::Constant(BALL)));
        let initial = BlendBuild::new(blend.definition().clone(), None).unwrap();
        let mut fitted = initial.fitted_curvature_strips(0.5, &[]).unwrap();
        let strip = &mut fitted[0].strip;
        let region = strip.net.knot_range();
        for u in [-0.5, 0.0, 0.5] {
            let centre = strip.centre(u);
            for v in [region.min.y, -1.0, -0.5, 0.0, 0.5, 1.0, region.max.y] {
                let ray = strip.net.eval(u, v) - centre;
                for t in [0.75, 1.0, 1.25] {
                    let p = centre + ray * t;
                    let seed = Vec2::new(u / 2.0, v / 2.0);
                    let (at, beyond) = strip.radial_place(p, seed, region).unwrap();
                    assert!(strip.net.eval(at.x, at.y).dist(centre + ray) <= LINEAR_RESOLUTION);
                    assert!((beyond - ray.length() * (t - 1.0)).abs() <= LINEAR_RESOLUTION);
                }
            }
        }
        let uv = Vec2::ZERO;
        let c = strip.centre(0.0);
        let ray = strip.net.eval(0.0, 0.0) - c;
        assert!(strip.radial_place(c, uv, region).is_err());
        assert!(strip.radial_place(c - ray, uv, region).is_err());
        if h == 0.0 {
            strip.centres = Arc::new(strip.centres.mapped(|p| Vec3::new(-p.x, p.y, p.z)));
            assert!(strip.radial_place(c + ray * 0.75, uv, region).is_ok());
            assert_eq!(
                strip.radial_place(c + ray * 0.25, uv, region),
                Err(pm_numerics::SolveError::Singular)
            );
        }
    }
}

/// Splitting the prescribed interval keeps the same rolling course
/// and tests the common transverse section from both directions.
#[test]
fn the_full_curvature_fit_respects_the_prescribed_intervals() {
    let width = Law::linear(Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: BALL });
    for (h, k) in [(0.0, 0.0), (1.0 / 16.0, 1.0 / 32.0)] {
        let (blend, _, _, _) = graphs(h, k, BallSize::Width(width.clone()));
        let initial = BlendBuild::new(blend.definition().clone(), None).unwrap();
        let whole = initial.fitted_curvature_strips(0.5, &[]).unwrap();
        assert_eq!(whole.len(), 1);
        let certified = |fit: &crate::FittedCurvatureStrip| {
            let range = fit.bounds.transverse_range();
            let net = &fit.strip.net;
            let (lo, hi) = net.v_knots().range();
            assert!(lo <= range.lo() && range.lo() < -1.0);
            assert!(1.0 < range.hi() && range.hi() <= hi);
            assert!(fit.bounds.position.value() <= FIT_ACCURACY);
            assert!(fit.bounds.intervals >= net.u_knots().intervals().count());
        };
        certified(&whole[0]);
        let seeds = whole[0].strip.springs.each_ref().map(|on| on.eval(1.0));
        let reversed = blend.definition().restarted(BlendStart::Section(1.0, seeds)).unwrap();
        let other = BlendBuild::new(reversed, None).unwrap();
        let half = other.fitted_curvature_strips(0.5, &[0.0]).unwrap();
        assert_eq!(half.len(), 2);
        let shared = half[0].strip.boundary(1);
        assert_eq!(shared.rows[0], half[1].strip.boundary(0).rows[0]);
        for (i, fit) in half.iter().enumerate() {
            certified(fit);
            let part = &fit.strip;
            let start = i as f64 - 1.0;
            assert_eq!(part.net.u_knots().range(), (start, start + 1.0));
            for u in part_bounds(start, start + 1.0, INTERVALS) {
                let centre = part.centres.eval(u);
                assert!(centre.dist(whole[0].strip.centres.eval(u)) <= 2.0 * FIT_ACCURACY);
                for v in part_bounds(-1.0, 1.0, INTERVALS) {
                    assert!(part.net.eval(u, v).dist(whole[0].strip.net.eval(u, v)) <= 2.0 * FIT_ACCURACY);
                }
            }
        }
        for fit in half.into_iter().chain(whole) {
            let at = fit.bounds.transverse_range();
            let original = fit.strip.net.clone();
            let data = fit.into_data();
            assert_eq!(original.points(), data.net.points());
            let region = data.net.domain(pm_numerics::Box2::unbounded()).range;
            assert_eq!((region.min.y, region.max.y), at.ends());
        }
    }
}

#[test]
fn the_whole_strip_between_two_moving_polynomial_supports() {
    let width = Law::linear(Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: BALL });
    let shape = 0.5;
    for (h, k, size) in [
        (0.0, 0.0, BallSize::Radius(Law::Constant(BALL))),
        (0.0, 1.0 / 32.0, BallSize::Width(width.clone())),
        (1.0 / 16.0, 1.0 / 32.0, BallSize::Width(width)),
    ] {
        let (blend, [left, right], [p, q], path) = graphs(h, k, size);
        let (a, b) = blend.range();
        let build = Build::of_surface(&blend);
        let sections = PolynomialSections::new(&blend, [&p, &q], &path, shape);
        let enclose = |row: &[Patch], data| sections.error(row, data);
        let bands = fit_with_check(
            &build,
            [&left, &right],
            shape,
            Ends::initial(false),
            &[a, b],
            |net, interval| net.check_motion(&build, interval, &enclose),
        );
        let net = bands[0].spline();
        verify_moving(patch_rows(net), &blend, shape, enclose);
        verify_moving(patch_rows(net), &blend, shape, |row, data| {
            blend
                .definition()
                .row_proofs()
                .section_error(row, shape, data, None, |_| true)
        });
    }
}

/// The guided support has the same material boundary as the horizontal
/// plane. Both the Edge and the spring are carried by the original loft.
#[test]
fn the_whole_strip_follows_a_surface_curve_on_a_guided_loft() {
    use pm_geometry::test_support::{blend_fixtures::inclined_cylinder, quarter_turn};

    let (mantle, plane, _) = inclined_cylinder(2.0, 0.0, 0.0);
    let loft = Surface::GuidedLoft(Arc::new(quarter_turn()));
    let line = PCurve::Line2(Line2::new(Vec2::X * 0.5, Vec2::Y));
    let edge = Curve::Surface(Arc::new(SurfaceCurve::new(loft.clone(), line)));
    let (a, b) = (0.0, 2.0);
    let blend = BlendSurface::new(
        BlendSupport::Surface(mantle.clone(), NormalSide::Negative),
        BlendSupport::Surface(loft.clone(), NormalSide::Negative),
        Arc::new(BlendSection::Ball {
            size: BallSize::Radius(Law::Constant(0.5)),
            curve: BallCurve::Arc,
        }),
        edge,
        a,
        b,
        BlendStart::Edge([Vec2::new(PI * a / 4.0, 0.0), Vec2::new(0.5, a)]),
    )
    .unwrap();
    let build = Build::of_surface(&blend);
    let shape = 0.5;
    let nets = fit_with_check(
        &build,
        [&mantle, &loft],
        shape,
        Ends::initial(false),
        &[a, b],
        |_, _| Ok(()),
    );
    verify_rim(&Surface::Nurbs(nets[0].strip.net.clone()), [&mantle, &plane]);
    verify_moving(patch_rows(nets[0].spline()), &blend, shape, |row, data| {
        blend
            .definition()
            .row_proofs()
            .section_error(row, shape, data, None, |_| true)
    });
}

/// A single planar span passes the station checks even with the
/// displacement between stations. Reject that span on the moving
/// reference and require the fit to retain the new interior knot.
#[test]
fn an_error_between_stations_prevents_a_merge_back_to_the_original_span() {
    let (blend, supports, [p, q], path) = graphs(0.0, 0.0, BallSize::Radius(Law::Constant(BALL)));
    let (a, b) = blend.range();
    let shape = 0.5;
    let build = Build::of_surface(&blend);
    let sections = PolynomialSections::new(&blend, [&p, &q], &path, shape);
    let displaced = std::sync::atomic::AtomicBool::new(false);
    let bands = fit_with_check(
        &build,
        supports.each_ref(),
        shape,
        Ends::initial(false),
        &[a, b],
        |net, interval| {
            if interval == (a, b) {
                let surface = net.spline();
                let altered: Vec<_> = surface.patch_row(a).map(|p| perturbed(&p)).collect();
                displaced.store(true, std::sync::atomic::Ordering::Relaxed);
                net.check_motion(&build, interval, &|_, data| sections.error(&altered, data))
            } else {
                net.check_motion(&build, interval, &|row, data| sections.error(row, data))
            }
        },
    );
    assert!(displaced.load(std::sync::atomic::Ordering::Relaxed));
    let net = bands[0].spline();
    assert!(net.u_knots().intervals().count() > 1);
    verify_moving(patch_rows(net), &blend, shape, |row, data| sections.error(row, data));
}

/// Check the delivered derivatives in the old parameters, also between
/// the springs and the limits of the shorter continuation.
fn check_extension(old: &Net, new: &Net, u: f64) {
    let v = new.spline().v_knots();
    let (a, b) = v.range();
    let source = old.spline();
    let (lo, hi) = source.v_knots().range();
    assert!(lo <= a && b <= hi);
    let common = source.restricted(ParameterAxis::V, a, b).unwrap();
    assert!(v.contains_space(common.v_knots()));
    let same = common.refined(source.u_knots().clone(), v.clone()).unwrap();
    let mut both = [Surface::Nurbs(Arc::new(same)), Surface::Nurbs(new.strip.net.clone())];
    if u == source.u_knots().range().0 {
        both.reverse();
    }
    inverse::check(&both);

    let mut largest = [0.0_f64; JET];
    let previous = old.boundary(u);
    let next = new.boundary(u);
    for (span, l, h) in v.intervals() {
        let original = previous.basis.span(Range::new(l, h).middle());
        for k in 0..JET {
            let at = |b: &Boundary, i| Segment::extracted(&b.basis, i, |j| b.rows[k][j as usize], |_| 1.0, false);
            let left = at(&previous, original);
            let right = at(&next, span);
            let gaps = left.compare_polynomial_controls_over::<JET>(&right, (l, h), |_, _| {});
            for (bound, gap) in largest[k..].iter_mut().zip(gaps) {
                *bound = bound.max(gap.value());
            }
        }
    }
    for (k, worst) in largest.iter_mut().enumerate() {
        *worst = worst.max((previous.centre[k] - next.centre[k]).length());
    }
    for (p, q) in previous.images.into_iter().zip(next.images) {
        for (k, worst) in largest.iter_mut().enumerate() {
            *worst = worst.max((p[k] - q[k]).length());
        }
    }
    eprintln!(
        "join {u}, range {lo}..{hi} to {a}..{b}, columns {} to {}, errors {largest:?}",
        source.v_knots().count(),
        v.count()
    );
    assert!(largest.iter().all(|&d| d < pm_numerics::CORRECTOR_TARGET));
}

/// Extend from a fixed middle chunk in each direction without changing
/// the guide or renormalizing its size law.
fn extend(
    blend: &BlendSurface,
    supports: [&Surface; 2],
    [l, h]: [f64; 2],
    shape: f64,
    enclose: impl Fn(&[Patch], [SectionSolution; 3]) -> Option<CurvatureBounds> + Sync,
) -> [Net; 3] {
    let build = Build::of_surface(blend);
    let chunk = |span: [f64; 2], joins: [Option<&Boundary>; 2]| {
        let limits = Ends { closed: false, joins };
        let mut net = fit_with_check(&build, supports, shape, limits, &span, |net, interval| {
            net.check_motion(&build, interval, &enclose)
        })
        .pop()
        .unwrap();
        let mut row = Vec::new();
        let motion = net
            .stations
            .windows(2)
            .map(|pair| {
                net.verify_motion(&build, (pair[0].u, pair[1].u), &mut row, &enclose)
                    .unwrap()
            })
            .reduce(CurvatureBounds::combined);
        net.strip.proven = motion.map(|motion| ProvenRows {
            rows: Range::new(span[0], span[1]),
            motion,
        });
        net
    };
    let (a, b) = blend.range();
    let core = chunk([l, h], [None, None]);
    let original = core.spline().points().to_vec();
    let left = chunk([a, l], [None, Some(&core.boundary(l))]);
    let right = chunk([h, b], [Some(&core.boundary(h)), None]);
    assert_eq!(core.spline().points(), original);
    check_extension(&core, &left, l);
    check_extension(&core, &right, h);
    for (end, extension) in [&left, &right].into_iter().enumerate() {
        let combined = core.strip.continued_by(&extension.strip, end).unwrap();
        let proven = combined.proven.expect("a common refinement preserves forward motion");
        let (lo, hi) = combined.net.u_knots().range();
        assert_eq!(proven.rows, Range::new(lo, hi));
        let motion = proven.motion;
        let before = [&core.strip, &extension.strip].map(|strip| strip.proven.unwrap().motion);
        let before = before[0].combined(before[1]);
        assert_eq!(motion.intervals, before.intervals);
        assert!(motion.position.value() >= before.position.value());
        assert!(motion.position.value() <= FIT_ACCURACY);
        assert!(motion.forward.value() > 0.0 && motion.forward.value() <= before.forward.value());
        assert_eq!(motion.transverse_range(), before.transverse_range());
        let strip = &combined.net;
        for original in [&core.strip, &extension.strip] {
            for (_, lo, hi) in original.net.u_knots().intervals() {
                for u in [lo, Range::new(lo, hi).middle(), hi] {
                    assert!((original.centre(u) - combined.centre(u)).length() <= LINEAR_RESOLUTION);
                    for v in [-1.0, 0.0, 1.0] {
                        let same = strip.eval(u, v) - original.net.eval(u, v);
                        assert!(same.length() <= LINEAR_RESOLUTION);
                    }
                    for (p, q) in original.springs.iter().zip(&combined.springs) {
                        assert!((p.eval(u) - q.eval(u)).length() <= LINEAR_RESOLUTION);
                    }
                }
            }
        }
        let mut pair = [strip.as_ref(), [&right, &left][end].spline()];
        if end == 1 {
            pair.reverse();
        }
        verify_moving(pair.into_iter().flat_map(patch_rows), blend, shape, &enclose);
    }
    let rows = [&left, &core, &right]
        .into_iter()
        .flat_map(|net| patch_rows(net.spline()));
    verify_moving(rows, blend, shape, enclose);
    [left, core, right]
}

#[test]
fn extension_of_a_fitted_strip_preserves_both_end_sections_to_second_order() {
    let width = Law::linear(Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: BALL });
    let (blend, supports, [p, q], path) = graphs(1.0 / 16.0, 1.0 / 32.0, BallSize::Width(width));
    let shape = 0.5;
    let sections = PolynomialSections::new(&blend, [&p, &q], &path, shape);
    let [left, core, right] = extend(&blend, supports.each_ref(), [-0.5, 0.5], shape, |row, data| {
        sections.error(row, data)
    });
    let range = |net: &Net| net.spline().v_knots().range();
    assert!(range(&left).0 > range(&core).0);
    assert!(range(&right).1 < range(&core).1);
}

#[test]
fn extension_of_a_fitted_strip_inserts_new_transverse_knots() {
    let radius = Law::linear(Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: BALL });
    let (mantle, cut, rim) = oblique_rim();
    let blend = ball_blend(&mantle, &cut, &rim, BallSize::Radius(radius), PI);
    let shape = 0.3;
    let supports = [&mantle, &cut];
    let strips = extend(&blend, supports, [PI / 8.0, PI / 4.0], shape, |row, data| {
        pm_geometry::test_support::rim_section_error(row, &blend, shape, data)
    });
    for strip in &strips {
        verify_rim(&Surface::Nurbs(strip.strip.net.clone()), supports);
    }
    let columns = |net: &Net| net.spline().v_knots().count();
    let [left, core, right] = strips.each_ref().map(columns);
    assert!(left > core || right > core);
}
