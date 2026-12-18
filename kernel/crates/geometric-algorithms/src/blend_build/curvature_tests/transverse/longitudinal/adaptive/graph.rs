//! Departure from a support which is a graph in a given direction.
//! The chart is one-to-one on its whole rectangle. Each test cell
//! encloses its own lift into that same chart.

use super::*;
use pm_numerics::Box2;

fn check_both(definition: &BlendDefinition, strip: &CurvatureStrip, regions: [Box2; 2]) {
    for side in [SupportSide::Left, SupportSide::Right] {
        let start = Instant::now();
        let region = regions[side.index()];
        let (lo, hi) = strip.net.u_knots().range();
        let result = strip.verified_support_side(
            definition,
            side,
            region,
            Range::new(lo, hi),
            FIT_ACCURACY,
            LINEAR_RESOLUTION,
        );
        eprintln!("automatic chart {side:?} {result:?} {:?}", start.elapsed());
        assert!(result.is_ok());
    }
}

#[test]
fn the_rows_cover_the_turn_of_a_periodic_wall() {
    let (a, b, edge) = oblique_rim();
    let blend = ball_blend(&a, &b, &edge, BallSize::Radius(Law::Constant(BALL)), 2.0 * PI);
    let build = Build::of_surface(&blend);
    let fit = fit_with_check(&build, [&a, &b], 0.5, Ends::initial(true), &[0.0, 2.0 * PI], |_, _| {
        Ok(())
    })
    .pop()
    .unwrap();
    let strip = &fit.strip;
    let u = 2.0 * PI;
    let v = 0.5;
    let centre = strip.centre(u);
    assert_eq!(centre, strip.centre(0.0));
    for station in [-u, 0.0, u, 2.0 * u] {
        assert!(strip.check_station(station).is_ok());
    }
    let ray = strip.net.eval(u, v) - centre;
    let region = Box2::new(Vec2::new(u - 1.0, -1.0), Vec2::new(u + 1.0, 1.0));
    let above = Vec2::new(u + 0.25, 0.0);
    let (at, distance) = strip.radial_place(centre + ray * 1.25, above, region).unwrap();
    assert!(strip.net.eval(at.x, at.y).dist(centre + ray) <= LINEAR_RESOLUTION);
    assert!((distance - ray.length() / 4.0).abs() <= LINEAR_RESOLUTION);
    let plane = Vec2::new(8.0, 8.0);
    let rim = Vec2::new(PI, 8.0);
    check_both(
        blend.definition(),
        &fit.strip,
        [Box2::new(-rim, rim), Box2::new(-plane, plane)],
    );
}

/// The band outside a round post travels farther than a quarter
/// circumference of the post. Its projection along the spring normal
/// occupies only a short arc. A chart grown equally in every direction
/// includes the far side, where the normal has the opposite sign.
#[test]
fn travel_normal_to_a_small_post_needs_no_chart_width_around_it() {
    use pm_geometry::test_support::blend_fixtures::inclined_cylinder;
    let radius = BALL / 2.0;
    let (a, b, rim) = inclined_cylinder(radius, 0.0, 0.0);
    // The spring is outside the cylinder, reversing the turn
    // relative to a rim with both springs inside.
    let edge = rim.reversed();
    let sweep = PI / 4.0;
    let definition = BlendDefinition::new(
        BlendSupport::Surface(a.clone(), NormalSide::Positive),
        BlendSupport::Surface(b.clone(), NormalSide::Negative),
        Arc::new(BlendSection::Ball {
            size: BallSize::Radius(Law::Constant(BALL)),
            curve: BallCurve::Arc,
        }),
        edge.clone(),
        (0.0, sweep),
        BlendStart::Edge(seeds(&a, &b, &edge, 0.0)),
    )
    .unwrap();
    let initial = BlendBuild::new(definition, None).unwrap();
    let build = Build::of(&initial);
    let fit = fit_with_check(
        &build,
        [&a, &b],
        0.5,
        Ends::initial(false),
        &[0.0, sweep],
        |_, _| Ok(()),
    )
    .pop()
    .unwrap();
    let mantle = Box2::new(Vec2::new(-PI, -2.0 * BALL), Vec2::new(PI, 2.0 * BALL));
    let plane = Vec2::new(3.0 * BALL, 3.0 * BALL);
    let p = fit.strip.net.eval(0.0, -1.0);
    let q = fit.strip.net.eval(0.0, 1.0);
    assert!(p.dist(q) > radius * PI / 2.0);
    assert!(SurfaceGraph::new(&a, mantle, Vec3::X).is_none());
    check_both(initial.definition(), &fit.strip, [mantle, Box2::new(-plane, plane)]);
}

#[test]
fn row_projections_follow_the_springs_of_both_graphs() {
    for (h, k) in [(0.0, 0.0), (1.0 / 16.0, 1.0 / 32.0)] {
        let (blend, walls, _, _) = graphs(h, k, BallSize::Radius(Law::Constant(BALL)));
        let build = Build::of_surface(&blend);
        let fit = fit_with_check(
            &build,
            walls.each_ref(),
            0.5,
            Ends::initial(false),
            &[-1.0, 1.0],
            |_, _| Ok(()),
        )
        .pop()
        .unwrap();
        let size = Vec2::new(3.0, 3.0);
        check_both(blend.definition(), &fit.strip, [Box2::new(-size, size); 2]);
    }
}

/// The first part of the wall is the same plane as in the
/// perpendicular pair. The continuation turns through a half turn
/// and comes back parallel to it, crossing the fitted section.
#[test]
fn a_second_sheet_of_the_same_support_crosses_the_strip() {
    let size = BallSize::Radius(Law::Constant(BALL));
    let (planes, [_, right], _, _) = graphs(0.0, 0.0, size.clone());
    let extent = 8.0;
    let offset = 0.5;
    let end = |y, z, rate| [Vec3::new(0.0, y, z), Vec3::Z * rate, Vec3::ZERO];
    let stations = [
        (-extent, end(0.0, -extent, 1.0)),
        (extent, end(0.0, extent, 1.0)),
        (2.0 * extent, end(offset, extent, -1.0)),
        (4.0 * extent, end(offset, -extent, -1.0)),
    ];
    let pieces: Vec<_> = stations
        .windows(2)
        .map(|p| Segment::hermite(p[0].0, p[1].0, &p[0].1, &p[1].1))
        .collect();
    let turn = NurbsCurve::from_joined_pieces(&pieces, 3).unwrap();
    let knots = KnotVector::new(1, vec![-extent, -extent, extent, extent], false).unwrap();
    let controls = [-extent, extent]
        .into_iter()
        .flat_map(|u| turn.points().iter().map(move |&p| p + Vec3::X * u))
        .collect();
    let wall = Surface::Nurbs(
        NurbsSurface::new(knots.into(), turn.knots().clone(), controls, vec![])
            .unwrap()
            .into(),
    );
    let definition = BlendDefinition::new(
        BlendSupport::Surface(wall, NormalSide::Negative),
        BlendSupport::Surface(right, NormalSide::Negative),
        Arc::new(BlendSection::Ball {
            size,
            curve: BallCurve::Arc,
        }),
        planes.edge().clone(),
        (-1.0, 1.0),
        BlendStart::Edge([Vec2::new(-1.0, 0.0); 2]),
    )
    .unwrap();
    let build = BlendBuild::new(definition, None).unwrap();
    let fitted = build.fitted_curvature_strips(0.5, &[]).unwrap();
    let strip = &fitted[0].strip;
    let check = |end, retained| {
        let search = Box2::new(Vec2::new(-extent, -extent), Vec2::new(extent, end));
        strip.verified_support_side(
            build.definition(),
            SupportSide::Left,
            search,
            retained,
            FIT_ACCURACY,
            LINEAR_RESOLUTION,
        )
    };
    let ends = [-1.0, 1.0].map(|v| strip.net.eval(0.0, v).y - offset);
    assert!(ends[0] * ends[1] < 0.0);
    for retained in [Range::new(-1.0, 1.0), Range::new(-0.25, 0.125)] {
        let rows: Vec<_> = strip.retained_rows(retained).collect();
        assert_eq!(rows.first().unwrap().1.lo(), retained.lo());
        assert_eq!(rows.last().unwrap().1.hi(), retained.hi());
        assert!(check(extent, retained).is_ok());
        assert!(check(4.0 * extent, retained).is_err());
    }
    let limited = fitted.into_iter().next().unwrap().into_data();
    for (end, clear) in [(extent, true), (4.0 * extent, false)] {
        let search = Box2::new(Vec2::new(-extent, -extent), Vec2::new(extent, end));
        let result = limited.verified_support_side(
            build.definition(),
            SupportSide::Left,
            search,
            Range::new(-1.0, 1.0),
            FIT_ACCURACY,
            LINEAR_RESOLUTION,
        );
        assert_eq!(result.is_ok(), clear);
    }
}

#[test]
fn the_lifts_to_the_original_walls_agree_with_the_independent_levels() {
    let (a, b, blend) = super::loft::corner();
    let build = Build::of_surface(&blend);
    let [lo, hi] = [blend.range().0, blend.range().1];
    let fit = fit_with_check(&build, [&a, &b], 0.5, Ends::initial(false), &[lo, hi], |_, _| Ok(()))
        .pop()
        .unwrap();
    let bounds = Box2::new(
        Vec2::new(-0.5, lo - (hi - lo) / 2.0),
        Vec2::new(1.5, hi + (hi - lo) / 2.0),
    );
    check_both(blend.definition(), &fit.strip, [bounds; 2]);
    let band = Surface::Nurbs(fit.strip.net);
    verify_sides(&band, super::loft::level);
    let Surface::Nurbs(net) = &band else { unreachable!() };
    for (wall, axis, side) in [(&a, Vec3::Z, SupportSide::Left), (&b, Vec3::Y, SupportSide::Right)] {
        let graph = SurfaceGraph::new(wall, bounds, axis).unwrap();
        let start = Instant::now();
        let cells = graph.verified_departure(net, side, FIT_ACCURACY).unwrap();
        eprintln!("graph {side:?}, {cells:?} {:?}", start.elapsed());
    }
}
