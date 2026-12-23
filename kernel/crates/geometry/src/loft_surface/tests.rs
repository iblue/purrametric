use std::f64::consts::{FRAC_PI_4, PI, TAU};

use super::*;
use crate::circle::Circle;
use crate::ellipse::Ellipse;
use crate::frame::Frame;
use crate::line::Line;
use crate::test_support::*;

fn level(z: f64, x: Vec3) -> Frame {
    Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, x).expect("not parallel")
}

/// A segment along x at y = −1 in the plane z = 0, from x = −1 to 1.
fn segment() -> LoftSection {
    let line = Curve::Line(Line::new(Vec3::new(-1.0, -1.0, 0.0), Vec3::X));
    LoftSection::new(
        line,
        SectionMap::Affine {
            t_start: 0.0,
            t_end: 2.0,
        },
    )
}

/// The lower arc of a circle of radius 1.4 in z = 1, from −3π/4 to −π/4: about above the segment.
fn arc() -> LoftSection {
    let circle = Curve::Circle(Circle::new(level(1.0, Vec3::X), 1.4));
    LoftSection::new(
        circle,
        SectionMap::Affine {
            t_start: -3.0 * FRAC_PI_4,
            t_end: -FRAC_PI_4,
        },
    )
}

/// The lower arc of an ellipse in z = 2.5, under a cubic map.
fn elliptic() -> LoftSection {
    let frame = Frame::new(Vec3::new(0.0, 0.2, 2.5), Vec3::Z, Vec3::X).expect("not parallel");
    let ellipse = Curve::Ellipse(Ellipse::new(frame, 1.8, 1.2));
    let (t_start, t_end) = (-5.0 * PI / 6.0, -PI / 6.0);
    let secant = t_end - t_start;
    LoftSection::new(
        ellipse,
        SectionMap::Hermite {
            t_start,
            t_end,
            slope_start: 0.8 * secant,
            slope_end: 1.3 * secant,
        },
    )
}

/// A plane cubic in z = 4 run against its parameter under a cubic map, from x = −1.2 to 1.1.
fn spline() -> LoftSection {
    let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0], false).expect("valid knots");
    let points = [(1.1, -0.9), (0.6, -1.4), (0.0, -1.5), (-0.6, -1.3), (-1.2, -0.8)]
        .map(|(x, y)| Vec3::new(x, y, 4.0))
        .to_vec();
    let curve = Curve::Nurbs(Arc::new(
        NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular"),
    ));
    LoftSection::new(
        curve,
        SectionMap::Hermite {
            t_start: 1.0,
            t_end: 0.0,
            slope_start: -1.2,
            slope_end: -0.7,
        },
    )
}

fn two() -> LoftSurface {
    LoftSurface::new(vec![segment(), arc()], LoftBlend::new(&[0.0, 1.0]))
}

fn three() -> LoftSurface {
    LoftSurface::new(vec![segment(), arc(), elliptic()], LoftBlend::new(&[0.0, 1.1, 2.4]))
}

fn four() -> LoftSurface {
    LoftSurface::new(
        vec![segment(), arc(), elliptic(), spline()],
        LoftBlend::new(&[0.0, 1.0, 2.6, 4.1]),
    )
}

/// A circle of radius 1 in z = 0 to an ellipse in z = 3, both whole turns, seam on seam.
fn ring() -> LoftSurface {
    let circle = Curve::Circle(Circle::new(level(0.0, Vec3::X), 1.0));
    let ellipse = Curve::Ellipse(Ellipse::new(level(3.0, Vec3::new(1.0, 0.3, 0.0)), 2.0, 1.5));
    LoftSurface::new(
        vec![
            LoftSection::new(
                circle,
                SectionMap::Affine {
                    t_start: 0.0,
                    t_end: TAU,
                },
            ),
            LoftSection::new(
                ellipse,
                SectionMap::Affine {
                    t_start: 1.0,
                    t_end: 1.0 + TAU,
                },
            ),
        ],
        LoftBlend::new(&[0.0, 3.0]),
    )
}

fn lofts() -> Vec<LoftSurface> {
    vec![two(), three(), four(), ring()]
}

/// The last node.
fn top(s: &LoftSurface) -> f64 {
    *s.blend().nodes().last().expect("nodes")
}

#[test]
fn the_surface_is_each_section_at_its_node() {
    // The point and the derivatives along u, within the accuracy of a measurement.
    use crate::test_support::same_vector;
    for s in lofts() {
        for (section, &v) in s.sections().iter().zip(s.blend().nodes()) {
            for u in [0.0, 0.13, 0.5, 0.77, 1.0] {
                assert!(same_vector(s.eval(u, v), section.point(u)), "{s} at ({u}, {v})");
                let d = s.derivatives(u, v, 3);
                let p = section.derivatives(u, 3);
                for (i, &along) in p.iter().enumerate() {
                    assert!(same_vector(d.at(i, 0), along), "{s}: order {i} along u at ({u}, {v})");
                }
            }
        }
        // Between the nodes the weights blend the sections: the general sum, continuous into the node.
        let v = s.blend().nodes()[1];
        assert!(s.eval(0.4, v - 1e-9).dist(s.eval(0.4, v)) < 1e-8);
    }
}

#[test]
fn derivatives_match_differences_inside_and_on_the_extensions() {
    for s in lofts() {
        let v_end = top(&s);
        for (u, v) in [
            (0.3, 0.4),
            (0.85, 0.6 * v_end),
            (0.55, 0.93 * v_end),
            (-0.25, 0.3),
            (1.4, 0.7 * v_end),
            (0.6, -0.5),
            (0.2, v_end + 0.7),
        ] {
            check_surface_derivatives(&s, u, v);
        }
    }
}

#[test]
fn the_ruled_surface_between_two_sections_is_the_lines_between_their_points() {
    let s = two();
    let (a, b) = (segment(), arc());
    for u in [0.0, 0.3, 1.0] {
        for v in [0.25, 0.5, -0.5, 1.5] {
            let expected = a.point(u) * (1.0 - v) + b.point(u) * v;
            assert!(s.eval(u, v).dist(expected) < 1e-14);
        }
        assert!(s.derivatives(u, 0.4, 2).at(0, 2).length() < 1e-14, "straight along v");
    }
}

#[test]
fn boxes_and_cones_hold_the_samples() {
    for s in lofts() {
        let v_end = top(&s);
        for (u0, u1, v0, v1) in [
            (0.0, 1.0, 0.0, v_end),
            (0.1, 0.4, 0.2, 0.9),
            (0.6, 0.65, 0.55 * v_end, 0.6 * v_end),
            (-0.2, 1.2, -0.3, v_end + 0.2),
        ] {
            check_surface_bounds(&s, Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1)));
        }
    }
}

#[test]
fn between_the_nodes_of_two_sections_the_box_is_the_union_of_their_boxes() {
    // Two upright segments side by side: each point between them is a convex combination of their points, so the box
    // is the union of theirs, not the sum of the ranges of the weights taken apart (which reaches half their length
    // beyond each end); beyond the nodes, where a weight is negative, the union widened by how far it is.
    let up = |x: f64| {
        LoftSection::new(
            Curve::Line(Line::new(Vec3::new(x, 0.0, 0.0), Vec3::Z)),
            SectionMap::Affine {
                t_start: 0.0,
                t_end: 106.0,
            },
        )
    };
    let s = LoftSurface::new(vec![up(0.0), up(2.0)], LoftBlend::new(&[0.0, 1.0]));
    let between = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0));
    let b = s.bounding_box(between);
    assert!(
        b.min.dist(Vec3::ZERO) < 1e-12 && b.max.dist(Vec3::new(2.0, 0.0, 106.0)) < 1e-12,
        "{b:?}"
    );
    let (lo, hi) = s.extent_along(between, Vec3::Z);
    assert!(lo.abs() < 1e-12 && (hi - 106.0).abs() < 1e-12, "{lo}, {hi}");
    for region in [between, Box2::new(Vec2::new(0.2, -0.5), Vec2::new(0.7, 1.5))] {
        check_surface_bounds(&s, region);
    }
    // A region that reaches a rounding below the node, as the box of a face on it does: the union, widened by as much.
    let rounded = s.bounding_box(Box2::new(Vec2::new(0.0, -1e-10), Vec2::new(1.0, 1.0)));
    assert!(rounded.min.z > -1e-6 && rounded.max.z < 106.0 + 1e-6, "{rounded:?}");
    assert!(rounded.min.x <= -2e-10 && rounded.min.x > -1e-9, "{rounded:?}");
    let beyond = s.bounding_box(Box2::new(Vec2::new(0.0, -0.5), Vec2::new(1.0, 1.5)));
    assert!(beyond.min.x <= -1.0 && beyond.max.x >= 3.0, "{beyond:?}");
}

#[test]
fn the_bounds_shrink_with_the_region() {
    for s in lofts() {
        let region = Box2::new(Vec2::new(0.2, 0.2), Vec2::new(0.8, 0.8 * top(&s)));
        let mut b = s.bounding_box(region).diagonal();
        let mut r = region;
        for _ in 0..8 {
            r = r.quarters()[2];
            let nb = s.bounding_box(r).diagonal();
            assert!(nb < b * 0.75, "{s}: the box of a quarter, {nb}, against {b}");
            check_surface_bounds(&s, r);
            b = nb;
        }
        let cone = s.normal_cone(r).half_angle();
        assert!(cone < 0.05, "{s}: the cone of a small region is narrow, got {cone}");
        // Interval arithmetic sums the spreads of the sections without their cancellation: the box of a region a
        // hundredth of the face wide is a few times its size, not more.
        check_surface_box_is_tight(&s, r, 0.05);
    }
}

#[test]
fn a_box_far_from_the_origin_is_as_tight_as_near_it() {
    // About a reference: the box of a face far away is the box near the origin moved, not one grown by its distance.
    let s = three();
    let far = s.transformed(&Transform::from_translation(Vec3::new(1e4, -2e4, 3e4)));
    let region = Box2::new(Vec2::new(0.4, 0.8), Vec2::new(0.5, 1.0));
    let (near, away) = (s.bounding_box(region), far.bounding_box(region));
    assert!(
        (near.diagonal() - away.diagonal()).abs() < 1e-9,
        "{near:?} against {away:?}"
    );
    let (near, away) = (s.normal_cone(region), far.normal_cone(region));
    assert!(
        (near.half_angle() - away.half_angle()).abs() < 1e-9,
        "{near:?} against {away:?}"
    );
    assert!(near.half_angle() < FRAC_PI_4, "{near:?}");
}

#[test]
fn the_fourth_derivatives_match_differences_inside_and_on_the_extensions() {
    for s in lofts() {
        assert!(s.has_fourth_derivatives());
        let v1 = top(&s);
        for (u, v) in [
            (0.13, 0.3 * v1),
            (0.71, 0.83 * v1),
            (-0.1, 0.4 * v1),
            (1.07, 0.6 * v1),
            (0.4, -0.2 * v1),
            (0.6, 1.1 * v1),
        ] {
            check_fourth_derivatives(&s, u, v);
        }
    }
    // Between the nodes a weight is at most cubic: the derivative four times across the sections is 0.
    assert_eq!(
        four().fourth_derivatives(0.3, 0.7).expect("closed forms")[0],
        Vec3::ZERO
    );
}

#[test]
fn at_a_node_the_fourth_derivative_along_the_section_is_that_of_the_section() {
    use crate::derivatives::NEXT_DERIVATIVE_ORDER;
    for s in lofts() {
        for (section, &v) in s.sections().iter().zip(s.blend().nodes()) {
            let fourth = s.fourth_derivatives(0.37, v).expect("closed forms");
            assert_eq!(Some(fourth[NEXT_DERIVATIVE_ORDER]), section.fourth_derivative(0.37));
        }
    }
}

#[test]
fn a_loft_to_a_point_has_fourth_derivatives() {
    let point = LoftSection::of_point(Vec3::new(0.0, 0.0, 3.0));
    assert_eq!(point.fourth_derivative(0.5), Some(Vec3::ZERO));
    let cone = LoftSurface::new(vec![arc(), point], LoftBlend::new(&[0.0, 1.0]));
    check_fourth_derivatives(&cone, 0.4, 0.5);
}

#[test]
fn the_derivative_bounds_hold_and_tighten_with_the_region() {
    // Over a whole face the ranges of the sections add without their cancellation, the more the more sections; over
    // a small region the bounds approach the largest speeds.
    for s in lofts() {
        for (u0, u1, f0, f1, quality) in [
            (0.1, 0.9, 0.1, 0.9, 8.0),
            (0.4, 0.5, 0.3, 0.35, 1.5),
            (0.7, 0.71, 0.6, 0.61, 1.2),
        ] {
            let region = Box2::new(Vec2::new(u0, f0 * top(&s)), Vec2::new(u1, f1 * top(&s)));
            check_surface_derivative_bounds(&s, region, Vec2::new(quality, quality));
        }
    }
}

#[test]
fn transformed_keeps_the_parametrization_also_in_a_mirror() {
    for s in lofts() {
        check_surface_transform(&s, &motion(), 0.4, 0.3);
        check_surface_transform(&s, &reflection(), 0.7, 0.8);
    }
}

#[test]
fn an_affine_map_is_the_cubic_with_its_secant_as_both_slopes() {
    let affine = SectionMap::Affine {
        t_start: 0.4,
        t_end: -1.3,
    };
    let secant = -1.7;
    let cubic = SectionMap::Hermite {
        t_start: 0.4,
        t_end: -1.3,
        slope_start: secant,
        slope_end: secant,
    };
    assert!(affine.same_as(&cubic));
    for u in [-2.0, -0.4, 0.0, 0.3, 0.9, 1.0, 1.6, 5.0] {
        let (a, c) = (affine.derivatives(u), cubic.derivatives(u));
        for (k, (x, y)) in a.iter().zip(c).enumerate() {
            assert!((x - y).abs() < 1e-14, "order {k} at {u}");
        }
        assert!((affine.inverse(a[0]) - cubic.inverse(a[0])).abs() < 1e-12);
    }
    assert_eq!(affine.regular_range(), Range::ALL);
    assert_eq!(cubic.regular_range(), Range::ALL);
    // A surface with either map is the same surface.
    let section = |map: SectionMap| LoftSection::new(Curve::Circle(Circle::new(level(1.0, Vec3::X), 1.4)), map);
    let s = |map| LoftSurface::new(vec![segment(), section(map)], LoftBlend::new(&[0.0, 1.0]));
    let (a, c) = (s(affine), s(cubic));
    for (u, v) in [(0.2, 0.3), (0.9, 0.7)] {
        assert!(a.eval(u, v).dist(c.eval(u, v)) < 1e-13);
    }
}

#[test]
fn a_cubic_map_is_monotone_up_to_the_bounds_of_its_slopes() {
    for (alpha, beta) in [
        (3.0, 2.999),
        (2.999, 3.0),
        (3.0, 0.01),
        (0.01, 3.0),
        (0.01, 0.01),
        (1.0, 1.0),
    ] {
        for (t_start, t_end) in [(0.0, 2.0), (1.0, -0.5)] {
            let secant = t_end - t_start;
            let map = SectionMap::Hermite {
                t_start,
                t_end,
                slope_start: alpha * secant,
                slope_end: beta * secant,
            };
            LoftSection::new(Curve::Line(Line::new(Vec3::ZERO, Vec3::X)), map);
            for k in 0..=200 {
                let u = f64::from(k) / 200.0;
                let slope = map.derivatives(u)[1];
                assert!(slope * secant > 0.0, "{map:?} at {u}");
                assert!(
                    (map.eval(map.inverse(map.eval(u))) - map.eval(u)).abs() < 1e-11,
                    "{map:?} at {u}"
                );
            }
            assert_eq!(map.eval(0.0), t_start);
            assert_eq!(map.eval(1.0), t_end);
        }
    }
}

#[test]
#[should_panic(expected = "not both at the bound")]
fn a_cubic_map_with_both_slopes_at_the_bound_stops_in_the_middle() {
    let map = SectionMap::Hermite {
        t_start: 0.0,
        t_end: 1.0,
        slope_start: 3.0,
        slope_end: 3.0,
    };
    // The derivative 3·(1 − 2u)² vanishes at u = ½.
    assert_eq!(map.derivatives(0.5)[1], 0.0);
    LoftSection::new(Curve::Line(Line::new(Vec3::ZERO, Vec3::X)), map);
}

#[test]
#[should_panic(expected = "not both at the bound")]
fn a_cubic_map_against_its_secant_is_refused() {
    let map = SectionMap::Hermite {
        t_start: 0.0,
        t_end: 1.0,
        slope_start: -0.5,
        slope_end: 1.0,
    };
    LoftSection::new(Curve::Line(Line::new(Vec3::ZERO, Vec3::X)), map);
}

#[test]
#[should_panic(expected = "two different finite parameters")]
fn a_map_without_length_is_refused() {
    LoftSection::new(
        Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
        SectionMap::Affine {
            t_start: 1.0,
            t_end: 1.0,
        },
    );
}

#[test]
fn the_map_continues_c2_and_its_ranges_and_inverse_hold_on_the_extensions() {
    let maps = [
        *elliptic().map().expect("a piece"),
        *spline().map().expect("a piece"),
        SectionMap::Hermite {
            t_start: 0.0,
            t_end: 1.0,
            slope_start: 0.5,
            slope_end: 0.5,
        },
    ];
    for map in maps {
        for u in [0.0, 1.0] {
            let (a, b) = (map.derivatives(u - 1e-9), map.derivatives(u + 1e-9));
            for (k, (x, y)) in a.iter().zip(b).take(3).enumerate() {
                assert!((x - y).abs() < 1e-7, "{map:?}: order {k} at {u}");
            }
        }
        let regular = map.regular_range();
        let lo = (regular.lo() + 1e-6).max(-3.0);
        let hi = (regular.hi() - 1e-6).min(4.0);
        for (u0, u1) in [(lo, hi), (0.2, 0.7), (lo, 0.1), (0.9, hi)] {
            let (image, slopes) = (map.image(u0, u1), map.slope_range(u0, u1));
            for k in 0..=100 {
                let u = u0 + (u1 - u0) * f64::from(k) / 100.0;
                let d = map.derivatives(u);
                assert!(
                    image.lo() - 1e-12 <= d[0] && d[0] <= image.hi() + 1e-12,
                    "{map:?} at {u}"
                );
                assert!(
                    slopes.lo() - 1e-12 <= d[1] && d[1] <= slopes.hi() + 1e-12,
                    "{map:?} at {u}"
                );
                // Near a fold the slope vanishes and u is ill-conditioned; the parameter of the curve is not.
                assert!((map.eval(map.inverse(d[0])) - d[0]).abs() < 1e-11, "{map:?} at {u}");
            }
        }
    }
}

#[test]
fn a_cubic_map_that_bends_back_ends_the_domain_where_it_would_fold() {
    // Slopes of half the secant at both ends: the bend at the end is −3 times the secant, which turns the slope of the
    // extension to zero within its transition.
    let map = SectionMap::Hermite {
        t_start: 0.0,
        t_end: 1.0,
        slope_start: 0.5,
        slope_end: 0.5,
    };
    let regular = map.regular_range();
    assert!(regular.lo().is_finite() && regular.hi().is_finite(), "{regular:?}");
    assert!(map.derivatives(regular.hi() - 1e-9)[1] > 0.0);
    let line = Curve::Line(Line::new(Vec3::new(0.0, 0.0, 1.0), Vec3::X));
    let s = LoftSurface::new(
        vec![segment(), LoftSection::new(line, map)],
        LoftBlend::new(&[0.0, 1.0]),
    );
    let d = s.domain(Box2::new(Vec2::new(-10.0, -5.0), Vec2::new(10.0, 5.0)));
    assert_eq!((d.range.min.x, d.range.max.x), (regular.lo(), regular.hi()));
    assert_eq!(d.limit(SurfaceSide::UMin), Some(DomainLimit::Folds));
    assert_eq!(d.limit(SurfaceSide::UMax), Some(DomainLimit::Folds));
    assert_eq!((d.range.min.y, d.range.max.y), (-5.0, 5.0));
    // A request within the regular range is the request.
    let inner = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0));
    assert_eq!(s.domain(inner), Domain::unlimited(inner));
}

#[test]
fn the_domain_ends_where_the_extension_of_a_nurbs_section_folds() {
    // The general case of a section with a limit of its own: the fold of the curve mapped back to u.
    let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("valid knots");
    // The end bends back hard: its extension folds a little beyond.
    let points = [(-1.0, -1.0), (0.0, -1.5), (1.0, -1.5), (1.1, -1.5)]
        .map(|(x, y)| Vec3::new(x, y, 1.0))
        .to_vec();
    let nurbs = NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular");
    let fold = nurbs.domain(0.0, 100.0).range.expect("a range").hi();
    assert!(fold < 100.0, "the extension folds at {fold}");
    let section = LoftSection::new(
        Curve::Nurbs(Arc::new(nurbs)),
        SectionMap::Affine {
            t_start: 0.0,
            t_end: 0.5,
        },
    );
    let s = LoftSurface::new(vec![segment(), section], LoftBlend::new(&[0.0, 1.0]));
    let d = s.domain(Box2::new(Vec2::new(-1.0, 0.0), Vec2::new(1000.0, 1.0)));
    assert!((d.range.max.x - fold / 0.5).abs() < 1e-12, "{d:?}");
    assert_eq!(d.limit(SurfaceSide::UMax), Some(DomainLimit::Folds));
    assert_eq!(d.limit(SurfaceSide::UMin), None);
}

/// The ranges the straight lofts of the tests lie on the loft over.
const STRAIGHT_OVER: [(f64, f64); 3] = [(0.0, 1.0), (0.2, 0.8), (-0.1, 1.05)];

#[test]
fn a_loft_straight_beyond_a_range_is_the_loft_within_it_and_the_rays_along_its_tangents_beyond() {
    for s in [two(), three(), four()] {
        for (a, b) in STRAIGHT_OVER {
            let straight = s.straight_beyond(Range::new(a, b));
            let (lo, hi) = (a.min(0.0), b.max(1.0));
            for v in [0.0, 0.3, top(&s), top(&s) + 0.4] {
                for k in 0..=10 {
                    let u = lo + (hi - lo) * f64::from(k) / 10.0;
                    assert_eq!(straight.eval(u, v), s.eval(u, v), "{s} at ({u}, {v})");
                }
                for (end, out) in [(lo, -1.0), (hi, 1.0)] {
                    let d = s.derivatives(end, v, 1);
                    for step in [1e-9, 0.3, 2.0] {
                        let u = end + out * step;
                        let expected = d.at(0, 0) + d.at(1, 0) * (u - end);
                        assert!(straight.eval(u, v).dist(expected) < 1e-11, "{s} at ({u}, {v})");
                    }
                }
            }
            let within = Box2::new(Vec2::new(-30.0, -1.0), Vec2::new(30.0, 1.0));
            assert_eq!(straight.domain(within), Domain::unlimited(within));
            // Straight again, nothing moves.
            assert_eq!(straight.straight_beyond(Range::new(0.0, 1.0)), straight);
        }
    }
    // A surface that closes has no end.
    assert_eq!(ring().straight_beyond(Range::new(0.0, 1.0)), ring());
}

#[test]
fn a_straight_loft_has_the_derivatives_and_the_bounds_of_its_points() {
    for s in [two(), three(), four()] {
        for (a, b) in STRAIGHT_OVER {
            let straight = s.straight_beyond(Range::new(a, b));
            for (u, v) in [(0.3, 0.4), (-0.5, 0.3), (1.6, 0.7 * top(&s)), (2.5, -0.2)] {
                check_surface_derivatives(&straight, u, v);
                check_fourth_derivatives(&straight, u, v);
            }
            for (u0, u1) in [(0.0, 1.0), (-0.6, 1.4), (-0.6, -0.2), (1.1, 1.9), (0.4, 1.3)] {
                check_surface_bounds(&straight, Box2::new(Vec2::new(u0, -0.1), Vec2::new(u1, top(&s))));
            }
            check_surface_transform(&straight, &motion(), 1.4, 0.3);
            check_surface_transform(&straight, &reflection(), -0.4, 0.8);
        }
    }
}

#[test]
fn a_range_that_ends_where_a_section_runs_straight_on_has_the_bounds_of_its_side() {
    // Against the general case, a range clear of the end; also where its end rounds beyond that of the section. Only a
    // range across the end holds the jump of the second derivative.
    let straight = two().straight_beyond(Range::new(0.0, 1.0));
    let section = &straight.sections()[1];
    let bounds = |lo: f64, hi: f64| section.derivative_bounds_to_fourth(lo, hi).expect("bounds");
    for (lo, hi) in [(-0.4, 0.0), (-0.4, f64::EPSILON)] {
        assert_eq!(bounds(lo, hi), bounds(-0.4, -0.1));
    }
    for (lo, hi) in [(0.0, 0.2), (-f64::EPSILON, 0.2), (0.7, 1.0 + f64::EPSILON)] {
        assert!(bounds(lo, hi)[2].is_finite(), "[{lo}, {hi}]");
    }
    let across = bounds(-0.4, 0.2);
    assert!(across[1].is_finite() && across[2] == UpperBound::INFINITY && across[3] == UpperBound::INFINITY);
}

#[test]
fn the_spans_of_a_straight_loft_end_where_its_rays_begin() {
    let straight = three().straight_beyond(Range::new(-0.1, 1.0));
    let (us, _) = straight.spans(Box2::new(Vec2::new(-0.5, 0.0), Vec2::new(1.5, 1.0)));
    for end in [-0.1, 1.0] {
        assert!(us.iter().any(|&u| same_parameter(u, end)), "{end} in {us:?}");
    }
    for section in straight.sections() {
        for k in -20..=40 {
            let u = f64::from(k) * 0.05;
            let (lo, hi) = section.span_at(u);
            assert!(lo <= u && u < hi, "{u}: [{lo}, {hi}]");
        }
        assert_eq!(section.span_at(1.0), (1.0, f64::INFINITY));
    }
}

#[test]
fn a_loft_between_whole_turns_is_periodic_in_u() {
    let s = ring();
    assert_eq!(s.periods(), (Some(1.0), None));
    for (u, v) in [(0.1, 0.5), (0.7, 2.2), (0.95, -0.3)] {
        assert!(s.eval(u + 1.0, v).dist(s.eval(u, v)) < 1e-12);
        assert!(s.normal(u - 1.0, v).dist(s.normal(u, v)) < 1e-12);
    }
    for s in [two(), three(), four()] {
        assert_eq!(s.periods(), (None, None));
    }
}

#[test]
fn the_weights_continue_c2_beyond_the_nodes_and_the_surface_with_them() {
    for s in lofts() {
        let step = Vec2::new(1e-9, 0.0);
        let across = [
            (Vec2::new(0.0, 0.4), step),
            (Vec2::new(1.0, 0.4), step),
            (Vec2::new(0.4, 0.0), step.perpendicular()),
            (Vec2::new(0.4, top(&s)), step.perpendicular()),
        ];
        for (at, step) in across {
            let (a, b) = (at - step, at + step);
            let (a, b) = (s.derivatives(a.x, a.y, 2), s.derivatives(b.x, b.y, 2));
            for i in 0..=2 {
                for m in 0..=2 - i {
                    assert!(a.at(i, m).dist(b.at(i, m)) < 1e-6, "{s}: ({i}, {m}) at {at:?}");
                }
            }
        }
        // The natural ends: no bend in v at the first and the last node, and the surface runs on along its tangents.
        for v in [0.0, top(&s)] {
            assert!(s.derivatives(0.3, v, 2).at(0, 2).length() < 1e-12, "{s} at {v}");
        }
    }
}

#[test]
fn the_weights_are_cardinal_sum_to_one_and_are_natural_at_the_ends() {
    for nodes in [
        vec![0.0, 1.5],
        vec![0.0, 1.1, 2.4],
        vec![0.0, 1.0, 2.6, 4.1],
        vec![-1.0, 0.0, 0.5, 3.0, 3.2],
    ] {
        let blend = LoftBlend::new(&nodes);
        let weights = blend.weights();
        assert_eq!(weights.len(), nodes.len());
        for (i, &v) in nodes.iter().enumerate() {
            for (j, w) in weights.iter().enumerate() {
                let expected = if i == j { 1.0 } else { 0.0 };
                assert!((w.eval(v) - expected).abs() < 1e-13, "L{j}({v})");
            }
            assert_eq!(blend.node_at(v), Some(i));
        }
        assert_eq!(blend.node_at(nodes[0] + 0.25), None);
        for k in 0..=40 {
            let v = nodes[0] - 1.0 + (nodes[nodes.len() - 1] - nodes[0] + 2.0) * f64::from(k) / 40.0;
            let sum: [f64; 4] = weights.iter().fold([0.0; 4], |s, w| {
                let d = w.derivatives_at(v, 3);
                [s[0] + d[0], s[1] + d[1], s[2] + d[2], s[3] + d[3]]
            });
            assert!(
                (sum[0] - 1.0).abs() < 1e-13 && sum[1].abs() < 1e-12 && sum[2].abs() < 1e-11,
                "{v}: {sum:?}"
            );
        }
        for w in weights {
            for v in [nodes[0], nodes[nodes.len() - 1]] {
                assert!(w.derivatives_at(v, 2)[2].abs() < 1e-12, "a natural end at {v}");
            }
        }
    }
    // Two nodes: the lines.
    let blend = LoftBlend::new(&[0.5, 2.5]);
    for v in [-1.0, 0.5, 1.0, 2.5, 4.0] {
        assert!((blend.weights()[0].eval(v) - (2.5 - v) / 2.0).abs() < 1e-15);
        assert!((blend.weights()[1].eval(v) - (v - 0.5) / 2.0).abs() < 1e-15);
    }
}

#[test]
#[should_panic(expected = "at least two nodes")]
fn nodes_must_ascend() {
    LoftBlend::new(&[0.0, 1.0, 1.0]);
}

#[test]
fn the_v_line_is_the_exact_nurbs_curve_of_the_surface() {
    for s in lofts() {
        for u in [0.0, 0.35, 1.0, 1.2] {
            let line = s.parameter_line(ParameterAxis::V, u).expect("a line");
            assert!(matches!(line, Curve::Nurbs(_)), "{s}: {line}");
            for v in [-0.6, 0.0, 0.45, 0.8 * top(&s), top(&s), top(&s) + 0.5] {
                assert!(line.eval(v).dist(s.eval(u, v)) < 1e-12, "{s} at ({u}, {v})");
            }
        }
    }
}

#[test]
fn the_u_line_is_the_curve_of_the_section_at_its_node_or_the_line_on_the_surface() {
    // At the node of an increasing affine map on a NURBS curve, that curve with its knots mapped to u.
    let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0], false).expect("valid knots");
    let points = [(-1.2, -0.8), (-0.6, -1.3), (0.0, -1.5), (0.6, -1.4), (1.1, -0.9)]
        .map(|(x, y)| Vec3::new(x, y, 2.0))
        .to_vec();
    let nurbs = Curve::Nurbs(Arc::new(
        NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular"),
    ));
    let section = LoftSection::new(
        nurbs,
        SectionMap::Affine {
            t_start: 0.2,
            t_end: 0.9,
        },
    );
    let s = LoftSurface::new(vec![segment(), section], LoftBlend::new(&[0.0, 2.0]));
    let exact = s.parameter_line(ParameterAxis::U, 2.0).expect("a line");
    assert!(matches!(exact, Curve::Nurbs(_)), "{exact}");
    let general = s.parameter_line(ParameterAxis::U, 0.7).expect("a line");
    assert!(matches!(general, Curve::Surface(_)), "{general}");
    for u in [-0.3, 0.0, 0.4, 1.0, 1.5] {
        assert!(exact.eval(u).dist(s.eval(u, 2.0)) < 1e-12);
        assert!(general.eval(u).dist(s.eval(u, 0.7)) < 1e-12);
    }
    // A ring closes its u lines with the period 1.
    let r = ring();
    let line = r.parameter_line(ParameterAxis::U, 1.2).expect("a line");
    assert_eq!(line.period(), Some(1.0));
    assert!(line.eval(0.3).dist(r.eval(0.3, 1.2)) < 1e-12);
}

#[test]
fn the_spans_are_those_of_the_sections_mapped_to_u() {
    let s = three();
    let (us, vs) = s.spans(Box2::new(Vec2::new(-0.5, -1.0), Vec2::new(1.5, 3.0)));
    assert_eq!(vs, vec![-1.0, 0.0, 1.1, 2.4, 3.0]);
    // The arc runs over a quarter turn from −3π/4: its span boundary at −π/2 lies at u = ½; the extension of the arc
    // beyond reaches −π and 0 at u = −½ and u = 1.5 (the ends); the cubic map of the ellipse adds 0 and 1 and the ends
    // of its transitions.
    for x in [0.0, 0.5, 1.0] {
        assert!(us.iter().any(|&b| (b - x).abs() < 1e-12), "{x} in {us:?}");
    }
    assert!(us.windows(2).all(|w| w[0] < w[1]), "{us:?}");
    // The span widths are those of the spans.
    for w in us.windows(2) {
        let middle = (w[0] + w[1]) / 2.0;
        let widths = s.span_widths(middle, 0.5);
        assert!(widths.x <= w[1] - w[0] + 1e-12, "{widths:?} at {middle} in {us:?}");
        assert!((widths.y - 1.1).abs() < 1e-15);
    }
}

#[test]
fn the_description_names_the_sections() {
    assert_eq!(format!("{}", four()), "loft sections=4");
    assert_eq!(Surface::Loft(Arc::new(three())).to_string(), "loft sections=3");
    assert_eq!(three(), three());
    assert_ne!(three(), four());
}

#[test]
fn a_curve_on_a_surface_is_a_section_without_fourth_derivatives_beside_a_rational_curve_with_them() {
    // A quarter circle as a rational quadratic, and the same quarter at the height 1 as the equator, the line along u
    // at v = 0, of a sphere of radius 1 about (0, 0, 1): the ruled loft between them is the lines between their points
    // of equal share, its derivatives those of the general case. The rational curve has its fourth derivative in
    // closed form, the curve on the sphere none (a sphere has no partial derivatives of the fifth order), so neither
    // has the loft.
    let knots = KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid knots");
    let points = vec![Vec3::X, Vec3::new(1.0, 1.0, 0.0), Vec3::Y];
    let weights = vec![1.0, std::f64::consts::FRAC_1_SQRT_2, 1.0];
    let rational = Curve::Nurbs(Arc::new(
        NurbsCurve::new(Arc::new(knots), points, weights).expect("regular"),
    ));
    let sphere = Surface::Sphere(crate::Sphere::new(level(1.0, Vec3::X), 1.0));
    let on_sphere = Curve::Surface(Arc::new(SurfaceCurve::new(
        sphere,
        PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0))),
    )));
    let a = LoftSection::new(
        rational.clone(),
        SectionMap::Affine {
            t_start: 0.0,
            t_end: 1.0,
        },
    );
    let b = LoftSection::new(
        on_sphere.clone(),
        SectionMap::Affine {
            t_start: FRAC_PI_4 * 2.0,
            t_end: 0.0,
        },
    );
    assert!(a.has_fourth_derivative() && !b.has_fourth_derivative());
    assert!(a.fourth_derivative(0.5).is_some() && b.fourth_derivative(0.5).is_none());
    let s = LoftSurface::new(vec![a.clone(), b.clone()], LoftBlend::new(&[0.0, 1.0]));
    assert!(!s.has_fourth_derivatives());
    assert_eq!(s.fourth_derivatives(0.3, 0.5), None);
    for u in [0.0, 0.3, 1.0] {
        for v in [0.0, 0.4, 1.0] {
            let expected = a.point(u) * (1.0 - v) + b.point(u) * v;
            assert!(s.eval(u, v).dist(expected) < 1e-14, "{u}, {v}");
        }
    }
    // Inside: the difference quotients at an end would reach onto the extensions of the curves, which are no C2.
    for (u, v) in [(0.3, 0.4), (0.7, 0.9), (0.5, 0.0)] {
        check_surface_derivatives(&s, u, v);
    }
    assert!(s.eval(1.0, 1.0).dist(on_sphere.eval(0.0)) < 1e-14);
    assert!(s.eval(0.0, 0.0).dist(rational.eval(0.0)) < 1e-14);
    // A section that has its fourth derivative keeps it beside one that has none: a property of each section.
    assert!(segment().has_fourth_derivative());
}

#[test]
fn the_slope_in_v_along_a_direction_holds_the_samples_and_shrinks_with_the_region() {
    for s in lofts() {
        let v_end = top(&s);
        let d = Vec3::new(0.3, -0.4, 0.866).normalized().expect("not zero");
        for region in [
            Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0)),
            Box2::new(Vec2::new(0.0, v_end), Vec2::new(1.0, v_end)),
            Box2::new(Vec2::new(0.1, 0.2), Vec2::new(0.4, 0.9)),
        ] {
            let range = s.v_slope_range(region, d);
            for i in 0..=10 {
                for k in 0..=10 {
                    let u = region.min.x + (region.max.x - region.min.x) * f64::from(i) / 10.0;
                    let v = region.min.y + (region.max.y - region.min.y) * f64::from(k) / 10.0;
                    let value = s.derivatives(u, v, 1).at(0, 1).dot(d);
                    assert!(
                        range.lo() - 1e-12 <= value && value <= range.hi() + 1e-12,
                        "{s}: {value} outside {range:?} at ({u}, {v})"
                    );
                }
            }
        }
        let mut r = Box2::new(Vec2::new(0.2, 0.0), Vec2::new(0.8, 0.0));
        let mut width = s.v_slope_range(r, d).hi() - s.v_slope_range(r, d).lo();
        for _ in 0..6 {
            r = Box2::new(r.min, Vec2::new((r.min.x + r.max.x) / 2.0, r.max.y));
            let range = s.v_slope_range(r, d);
            assert!(
                range.hi() - range.lo() <= width + 1e-12,
                "{s}: the range of a half is no wider"
            );
            width = range.hi() - range.lo();
        }
    }
}

#[test]
fn the_defined_range_runs_over_the_pieces_and_from_the_first_node_to_the_last() {
    for s in lofts() {
        let range = s.defined_range();
        assert_eq!(range, Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, top(&s))));
        // The corners are the ends of the pieces of the first and the last section.
        let last = s.sections().len() - 1;
        for (u, j) in [(0.0, 0), (1.0, 0), (0.0, last), (1.0, last)] {
            let v = s.blend().nodes()[j];
            assert_eq!(s.eval(u, v), s.sections()[j].point(u));
            assert!(range.contains(Vec2::new(u, v)));
        }
    }
}

/// A tube lofted between two whole ellipses about the y axis, the first read against its parameter from 2π to 0, the
/// second with it from π to 3π: at u = 0.5 both are at a boundary of their quarters, the first at 3π, the second at 2π.
fn tube_read_both_ways() -> LoftSurface {
    let frame = |y: f64, x: Vec3, z: Vec3| Frame::from_axes(Vec3::new(0.0, y, 0.0), x, Vec3::new(0.0, 0.0, -1.0), z);
    let first = Curve::Ellipse(Ellipse::new(frame(-40.0, -Vec3::X, -Vec3::Y), 30.0, 25.0));
    let second = Curve::Ellipse(Ellipse::new(frame(50.0, Vec3::X, Vec3::Y), 26.0, 19.0));
    LoftSurface::new(
        vec![
            LoftSection::new(
                first,
                SectionMap::Affine {
                    t_start: TAU,
                    t_end: 0.0,
                },
            ),
            LoftSection::new(
                second,
                SectionMap::Affine {
                    t_start: PI,
                    t_end: 3.0 * PI,
                },
            ),
        ],
        LoftBlend::new(&[0.0, 90.0]),
    )
}

#[test]
fn on_a_boundary_the_span_is_the_one_that_begins_there_whichever_way_a_section_runs() {
    // The spans of the surface over the whole turn are the quarters, bounded at 0, 0.25, 0.5, 0.75 and 1, whichever
    // way a section runs. At a boundary and one rounding either side of it span_widths gives the quarter that holds u,
    // on the boundary the one that begins there; the section read backwards gave the quarter that ends there, and the
    // two sections met in no width.
    let s = tube_read_both_ways();
    let (us, _) = s.spans(Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 90.0)));
    assert_eq!(us.len(), 5, "{us:?}");
    for &boundary in &us[1..4] {
        for u in [boundary.next_down(), boundary, boundary.next_up()] {
            let width = s.span_widths(u, 45.0);
            assert!((width.x - 0.25).abs() < 1e-12, "at {u}: {width:?}");
            for section in s.sections() {
                let (lo, hi) = section.span_at(u);
                assert!(lo <= u && u < hi, "at {u}: [{lo}, {hi}]");
            }
        }
        let (lo, _) = s.sections()[0].span_at(boundary);
        assert!(
            (lo - boundary).abs() < 1e-15,
            "the span begins at the boundary {boundary}, not at {lo}"
        );
    }
}

#[test]
fn the_extent_along_the_normal_of_a_tilted_ruled_piece_is_that_of_the_surface_not_of_its_box() {
    // Two segments along x, the second 1 above and 1 aside: the loft is the plane strip between them with the normal
    // (0, −1, 1) / √2, along which every point lies at 0. The box of the strip reaches ±1/√2 along it.
    let map = SectionMap::Affine {
        t_start: 0.0,
        t_end: 2.0,
    };
    let piece = |origin: Vec3| LoftSection::new(Curve::Line(Line::new(origin, Vec3::X)), map);
    let s = LoftSurface::new(
        vec![piece(Vec3::ZERO), piece(Vec3::new(0.0, 1.0, 1.0))],
        LoftBlend::new(&[0.0, 1.0]),
    );
    let region = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0));
    let n = Vec3::new(0.0, -1.0, 1.0).normalized().expect("not zero");
    let (lo, hi) = s.extent_along(region, n);
    assert!(lo.abs() < 1e-15 && hi.abs() < 1e-15, "[{lo}, {hi}]");
    let (box_lo, box_hi) = s.bounding_box(region).extent_along(n);
    assert!(box_hi - box_lo > 1.4, "[{box_lo}, {box_hi}]");
    check_surface_bounds(&s, region);
}

#[test]
fn the_image_of_the_regular_range_maps_back_to_its_ends() {
    // The map of a loft between a fillet arc and a line: it folds about 0.13 beyond its end, and the image of 1 + reach
    // through the map rounds beyond the end the inverse knows.
    let folding = SectionMap::Hermite {
        t_start: 0.0,
        t_end: 26.012753600220726,
        slope_start: 26.012753600220726,
        slope_end: 15.25706760701669,
    };
    let backwards = SectionMap::Hermite {
        t_start: 1.0,
        t_end: 0.0,
        slope_start: -0.5,
        slope_end: -0.5,
    };
    for map in [folding, backwards] {
        let regular = map.regular_range();
        let image = map.regular_image();
        // Against the general image of the regular range, within the parameter resolution.
        let general = map.image(regular.lo(), regular.hi());
        for (special, general) in [(image.lo(), general.lo()), (image.hi(), general.hi())] {
            assert!(
                special == general || (special - general).abs() < 1e-12,
                "{map:?}: {special} against {general}"
            );
        }
        // A map that runs against its curve reaches the low end of the image at the high end of u.
        let (first, last) = if map.is_increasing() {
            (regular.lo(), regular.hi())
        } else {
            (regular.hi(), regular.lo())
        };
        for (t, u) in [(image.lo(), first), (image.hi(), last)] {
            if t.is_finite() {
                let back = map.inverse(t);
                assert!((back - u).abs() < 1e-9, "{map:?}: {t} maps back to {back}, not {u}");
            }
        }
    }
    let map = SectionMap::Hermite {
        t_start: 0.0,
        t_end: 1.0,
        slope_start: 1.0,
        slope_end: 1.0,
    };
    assert_eq!(map.regular_image(), Range::ALL);
}

#[test]
fn the_spans_of_a_line_under_a_map_that_folds_end_where_it_folds() {
    // A line has one span over all of its parameter: held to the image of the regular range, the span of the section
    // under the folding map beyond its end runs from the end to where it folds.
    let map = SectionMap::Hermite {
        t_start: 0.0,
        t_end: 26.012753600220726,
        slope_start: 26.012753600220726,
        slope_end: 15.25706760701669,
    };
    let line = Curve::Line(Line::new(Vec3::new(0.0, 0.0, 1.0), Vec3::X));
    let s = LoftSurface::new(
        vec![segment(), LoftSection::new(line, map)],
        LoftBlend::new(&[0.0, 1.0]),
    );
    let regular = map.regular_range();
    assert!(regular.hi().is_finite(), "{regular:?}");
    let width = s.span_widths((1.0 + regular.hi()) / 2.0, 0.5).x;
    assert!(
        (width - (regular.hi() - 1.0)).abs() < 1e-9,
        "{width} against {regular:?}"
    );
}

#[test]
fn the_derivatives_of_the_weights_at_once_are_those_of_each_weight_on_the_stack_and_beyond() {
    // Ten sections spill beyond the stack: the special case of few is tested against the general one of many.
    let nodes: Vec<f64> = (0..10).map(|j| f64::from(j) * 0.7).collect();
    for blend in [LoftBlend::new(&nodes[..3]), LoftBlend::new(&nodes)] {
        for v in [-0.5, 0.0, 0.3, 1.4, 2.0, 6.3, 7.0] {
            let all = blend.with_derivatives_at::<4, _>(v, <[[f64; 4]]>::to_vec);
            assert_eq!(all.len(), blend.weights().len());
            for (l, w) in all.iter().zip(blend.weights()) {
                assert_eq!(l[..], w.derivatives_at(v, 3)[..4], "at {v}");
            }
            let first = blend.with_derivatives_at::<2, _>(v, <[[f64; 2]]>::to_vec);
            for (l, w) in first.iter().zip(blend.weights()) {
                assert_eq!(l[..], w.derivatives_at(v, 1)[..2], "at {v}");
            }
        }
    }
}

#[test]
fn a_row_of_loft_derivatives_agrees_at_nodes_between_them_and_after_changing_rows() {
    for s in lofts() {
        let at = s.second_derivatives_by_row();
        for u in [0.0, 0.25, 0.25 + f64::EPSILON, 1.0, 0.0] {
            for v in [0.0, top(&s) / 2.0, top(&s), top(&s) / 3.0] {
                let (cached, direct) = (at(u, v), s.derivatives(u, v, 2));
                for i in 0..=2 {
                    for j in 0..=2 - i {
                        assert_eq!(cached.at(i, j), direct.at(i, j), "({i}, {j}) at ({u}, {v})");
                    }
                }
            }
        }
    }
}

#[test]
fn the_point_and_the_derivatives_from_given_weights_are_those_of_the_surface() {
    for s in lofts() {
        for (u, v) in [(0.2, 0.3), (0.7, 0.55), (0.5, top(&s) * 0.8)] {
            let point = s.blend().with_derivatives_at::<1, _>(v, |w| s.eval_weighted(u, w));
            assert_eq!(point, s.eval(u, v));
            let given = s
                .blend()
                .with_derivatives_at::<3, _>(v, |w| s.derivatives_weighted(u, v, w));
            let d = s.derivatives(u, v, 2);
            for i in 0..=2 {
                for j in 0..=2 - i {
                    assert_eq!(given.at(i, j), d.at(i, j), "({i}, {j}) at ({u}, {v})");
                }
            }
        }
    }
}

#[test]
fn the_derivative_ranges_from_the_ranges_of_the_sections_hold_the_samples() {
    for s in lofts() {
        let (u0, u1, v0, v1) = (0.2, 0.6, 0.1, top(&s) * 0.7);
        let sections = s.section_ranges(u0, u1);
        assert_eq!(sections.len(), s.sections().len());
        let weights: Vec<[Range; 2]> = s
            .blend()
            .weights()
            .iter()
            .map(|w| [w.value_range(v0, v1), w.slope_range(v0, v1)])
            .collect();
        let (su, sv) = LoftSurface::derivative_ranges_of(&sections, &weights);
        let region = Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1));
        assert_eq!((su, sv), s.derivative_ranges(region));
        for i in 0..=4 {
            for j in 0..=4 {
                let (u, v) = (u0 + (u1 - u0) * f64::from(i) / 4.0, v0 + (v1 - v0) * f64::from(j) / 4.0);
                let d = s.derivatives(u, v, 1);
                for k in 0..3 {
                    let (a, b) = (d.at(1, 0).component(k), d.at(0, 1).component(k));
                    assert!(su[k].lo() - 1e-12 <= a && a <= su[k].hi() + 1e-12, "S_u at ({u}, {v})");
                    assert!(sv[k].lo() - 1e-12 <= b && b <= sv[k].hi() + 1e-12, "S_v at ({u}, {v})");
                }
                let p = s.eval(u, v);
                for (k, section) in sections.iter().enumerate() {
                    let q = s.sections()[k].point(u);
                    for c in 0..3 {
                        let x = q.component(c);
                        let r = section.value[c];
                        assert!(
                            r.lo() - 1e-12 <= x && x <= r.hi() + 1e-12,
                            "{p:?}: {x} in {r:?} of section {k}"
                        );
                    }
                }
            }
        }
    }
}

/// How far the ranges beside a node of the weights end before it or start after it.
const BESIDE_THE_NODE: f64 = 0.01;

/// The step to either side of a node at which the third derivative of a weight is evaluated on its two pieces.
const ACROSS_THE_NODE: f64 = 1e-9;

/// The least jump of the third derivative of the first weight at an inner node of the tests: far above the rounding.
const LEAST_JUMP: f64 = 1e-3;

#[test]
fn the_weights_are_smooth_between_their_nodes_and_not_across_an_inner_one() {
    let nodes = [0.0, 1.0, 2.6, 4.1];
    let blend = LoftBlend::new(&nodes);
    for pair in nodes.windows(2) {
        assert!(
            blend.smooth_over(pair[0] + BESIDE_THE_NODE, pair[1] - BESIDE_THE_NODE),
            "{pair:?}"
        );
    }
    for &node in &nodes[1..nodes.len() - 1] {
        assert!(
            !blend.smooth_over(node - BESIDE_THE_NODE, node + BESIDE_THE_NODE),
            "{node}"
        );
        // The general fact the answer stands for: the third derivative of a weight jumps there.
        let third = |v: f64| blend.weights()[0].derivatives_at(v, 3)[3];
        let (before, after) = (third(node - ACROSS_THE_NODE), third(node + ACROSS_THE_NODE));
        assert!((before - after).abs() > LEAST_JUMP, "{node}: {before} and {after}");
    }
    assert!(!blend.smooth_over(nodes[0], nodes[3]));
    // The lines through two nodes continue unchanged on either side.
    let pair = LoftBlend::new(&[0.0, 1.0]);
    assert!(pair.smooth_over(0.1, 0.9));
    assert!(pair.smooth_over(-2.0, 3.0));
    assert!(!blend.smooth_over(-BESIDE_THE_NODE, BESIDE_THE_NODE));
}

/// The maps of the sections of two lofts between an arc and a line, over which rounds marched beyond the folds of the
/// maps: the line of the first, under a map that folds 0.85 beyond its end; the arc and the line of the second, under
/// maps that fold 0.28 and 0.26 before their start.
fn maps_that_fold() -> [SectionMap; 3] {
    [
        SectionMap::Hermite {
            t_start: 65.05575391182158,
            t_end: 0.0,
            slope_start: -48.50412218271841,
            slope_end: -48.50412218271841,
        },
        SectionMap::Hermite {
            t_start: 7.322466293268844,
            t_end: 5.050503580741316,
            slope_start: -1.414129250600992,
            slope_end: -1.0326005608379365,
        },
        SectionMap::Hermite {
            t_start: 65.05575391182158,
            t_end: 0.0,
            slope_start: -37.25406810001258,
            slope_end: -37.25406810001258,
        },
    ]
}

#[test]
fn the_span_of_a_section_holds_u_also_beyond_where_its_map_folds() {
    // Beyond a fold the map is not regular and gives the curve no parameter: the span there is the one that begins at
    // the fold (before the start the one that ends there), cut where the map changes its piece. Mapped back from the
    // curve, the span of the line at u = 9.97, 8 beyond its fold at 1.85, was [2, 1.85].
    let line = Curve::Line(Line::new(Vec3::new(0.0, 0.0, 60.0), Vec3::X));
    let circle = Curve::Circle(Circle::new(level(0.0, Vec3::X), 10.0));
    let reported = [9.969377661740651, 10.255358114183533, -0.7548384586729943];
    for map in maps_that_fold() {
        let regular = map.regular_range();
        assert!(regular.lo().is_finite() || regular.hi().is_finite(), "{map:?} folds");
        for curve in [&line, &circle] {
            let section = LoftSection::new(curve.clone(), map);
            let ends = [regular.lo(), regular.hi()].into_iter().filter(|e| e.is_finite());
            let near_ends = ends.flat_map(|e| [e.next_down(), e, e.next_up()]);
            let grid = (-48..=48).map(|k| f64::from(k) * 0.25);
            for u in near_ends.chain(reported).chain(grid) {
                let (lo, hi) = section.span_at(u);
                assert!(lo <= u && u < hi, "{map:?} at {u}: [{lo}, {hi}]");
            }
            if regular.hi().is_finite() {
                assert_eq!(section.span_at(regular.hi()).0, regular.hi(), "{map:?}");
            }
            if regular.lo().is_finite() {
                assert_eq!(section.span_at(regular.lo().next_down()).1, regular.lo(), "{map:?}");
            }
        }
    }
}

#[test]
fn beyond_the_folds_of_its_sections_a_loft_spans_their_common_span_and_a_search_takes_the_whole_domain() {
    // Both sections fold before the start, at −0.28 and −0.26: at u = −0.75 the span of each runs from where the cubic
    // hands over to the ray (u = −1) to its fold, and the common one to the outer fold. The window of a search about it
    // lies before the domain, so the search is bounded by the whole domain, which begins at the inner fold.
    let [_, arc_map, line_map] = maps_that_fold();
    let arc = Curve::Circle(Circle::new(level(0.0, Vec3::X), 10.0));
    let line = Curve::Line(Line::new(Vec3::new(0.0, 0.0, 60.0), Vec3::X));
    let s = LoftSurface::new(
        vec![LoftSection::new(arc, arc_map), LoftSection::new(line, line_map)],
        LoftBlend::new(&[0.0, 60.0]),
    );
    let (arc_fold, line_fold) = (arc_map.regular_range().lo(), line_map.regular_range().lo());
    assert!(arc_fold < line_fold, "{arc_fold} {line_fold}");
    let u = -0.7548384586729943;
    let width = s.span_widths(u, 30.0);
    assert!(
        (width.x - (arc_fold + 1.0)).abs() < 1e-12,
        "{width:?} against the fold at {arc_fold}"
    );
    let bounds = Surface::Loft(Arc::new(s)).search_bounds(Vec2::new(u, 30.0));
    let end_fold = arc_map.regular_range().hi().min(line_map.regular_range().hi());
    assert_eq!((bounds.min.x, bounds.max.x), (line_fold, end_fold));
}

/// The apex above the middle of the segment and the arc.
fn apex() -> LoftSection {
    LoftSection::of_point(Vec3::new(0.2, -0.4, 2.0))
}

/// The segment lofted to the apex: a plane triangle as a set of points.
fn to_apex() -> LoftSurface {
    LoftSurface::new(vec![segment(), apex()], LoftBlend::new(&[0.0, 2.1]))
}

/// The apex, the arc and the ellipse: a smooth tip at the first section.
fn from_apex() -> LoftSurface {
    let below = LoftSection::of_point(Vec3::new(0.1, -0.5, -1.0));
    LoftSurface::new(vec![below, arc(), elliptic()], LoftBlend::new(&[0.0, 2.0, 3.6]))
}

/// A point, the arc and a point: a spindle with two poles.
fn spindle() -> LoftSurface {
    let below = LoftSection::of_point(Vec3::new(0.0, -0.8, -0.5));
    let above = LoftSection::of_point(Vec3::new(0.0, -0.9, 2.5));
    LoftSurface::new(vec![below, arc(), above], LoftBlend::new(&[0.0, 1.6, 3.2]))
}

/// A circle of radius 1 in z = 0, a whole turn, to a point off its axis.
fn oblique_cone() -> LoftSurface {
    let circle = Curve::Circle(Circle::new(level(0.0, Vec3::X), 1.0));
    let whole = SectionMap::Affine {
        t_start: 0.0,
        t_end: TAU,
    };
    LoftSurface::new(
        vec![
            LoftSection::new(circle, whole),
            LoftSection::of_point(Vec3::new(0.4, 0.1, 2.0)),
        ],
        LoftBlend::new(&[0.0, 2.0]),
    )
}

fn pointed() -> Vec<LoftSurface> {
    vec![to_apex(), from_apex(), spindle(), oblique_cone()]
}

#[test]
fn a_loft_to_a_point_runs_the_lines_from_its_section_to_the_point() {
    // Between two sections the loft is linear in v: (1 − λ) · P(u) + λ · A with λ = v / v₁.
    let s = to_apex();
    let a = Vec3::new(0.2, -0.4, 2.0);
    for u in [0.0, 0.3, 1.0] {
        for lambda in [0.0, 0.25, 0.6, 1.0] {
            let expected = segment().point(u) * (1.0 - lambda) + a * lambda;
            assert!(s.eval(u, lambda * 2.1).dist(expected) < 1e-14, "at ({u}, {lambda})");
        }
        assert_eq!(s.eval(u, 2.1), a, "the point itself at its node");
    }
    for s in pointed() {
        for (u, f) in [(0.3, 0.2), (0.7, 0.45), (0.45, 0.85)] {
            check_surface_derivatives(&s, u, f * top(&s));
        }
    }
}

#[test]
fn a_point_is_a_pole_at_which_the_domain_ends() {
    let s = to_apex();
    assert_eq!(
        s.poles(),
        vec![Singularity::new(ParameterAxis::U, 2.1, SingularityKind::Pole)]
    );
    let d = s.domain(Box2::new(Vec2::new(0.0, -1.0), Vec2::new(1.0, 3.0)));
    assert_eq!(d.range, Box2::new(Vec2::new(0.0, -1.0), Vec2::new(1.0, 2.1)));
    assert_eq!(
        (d.limit(SurfaceSide::VMin), d.limit(SurfaceSide::VMax)),
        (None, Some(DomainLimit::Pole))
    );
    assert!(s.parameter_line(ParameterAxis::U, 2.1).is_none());
    assert!(s.parameter_line(ParameterAxis::U, 1.0).is_some());
    let both = spindle();
    assert_eq!(both.poles().len(), 2);
    let d = both.domain(Box2::new(Vec2::new(0.0, -1.0), Vec2::new(1.0, 4.0)));
    assert_eq!(d.range, Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 3.2)));
    let region = Box2::new(Vec2::new(0.0, 1.0), Vec2::new(1.0, 3.2));
    assert!(
        both.singularities(region)
            .iter()
            .any(|x| x.kind == SingularityKind::Pole && x.at == 3.2)
    );
    // A loft of curves alone has no pole.
    assert!(three().poles().is_empty());
}

#[test]
fn the_normal_at_a_pole_is_its_limit_along_v() {
    for s in pointed() {
        let nodes = s.blend().nodes().to_vec();
        for (j, &a) in nodes.iter().enumerate() {
            if s.sections()[j].as_point().is_none() {
                continue;
            }
            let inside = if j == 0 { a + 1e-6 } else { a - 1e-6 };
            for u in [0.1, 0.5, 0.9] {
                let (at, near) = (s.normal(u, a), s.normal(u, inside));
                assert!(at.dist(near) < 1e-4, "{s} at ({u}, {a}): {at:?} against {near:?}");
            }
        }
    }
}

#[test]
fn the_cone_of_the_normals_holds_up_to_a_pole() {
    for s in pointed() {
        let v_end = top(&s);
        for (u0, u1, v0, v1) in [
            (0.0, 1.0, 0.0, v_end),
            (0.1, 0.4, 0.2, 0.9),
            (0.2, 0.3, 0.9 * v_end, v_end),
            (0.6, 0.7, 0.0, 0.1 * v_end),
        ] {
            check_surface_bounds(&s, Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1)));
        }
        // A strip at a pole has a cone: the normals of a ruled cone keep their direction up to its apex.
        let tip = Box2::new(Vec2::new(0.4, 0.95 * v_end), Vec2::new(0.45, v_end));
        if s.sections().last().is_some_and(|x| x.as_point().is_some()) {
            assert!(!s.normal_cone(tip).is_all(), "{s}: the cone of a strip at the pole");
        }
    }
}

#[test]
fn a_ring_lofted_to_a_point_closes_in_u() {
    assert_eq!(oblique_cone().periods(), (Some(1.0), None));
    assert_eq!(to_apex().periods(), (None, None));
}

#[test]
fn a_loft_has_no_normal_where_its_rings_have_shrunk_to_a_point_beyond_them() {
    // The radius 2 at v = 0 and 1 at v = 1: the loft goes on straight and shrinks to the point (0, 0, 2) at v = 2.
    let ring = |z: f64, radius: f64| {
        LoftSection::new(
            Curve::Circle(Circle::new(level(z, Vec3::X), radius)),
            SectionMap::Affine {
                t_start: 0.0,
                t_end: TAU,
            },
        )
    };
    let s = LoftSurface::new(vec![ring(0.0, 2.0), ring(1.0, 1.0)], LoftBlend::new(&[0.0, 1.0]));
    for u in [0.0, 0.25, 0.7] {
        assert!(s.eval(u, 2.0).dist(Vec3::new(0.0, 0.0, 2.0)) < 1e-15);
        assert_eq!(s.normal_off_folds(u, 2.0), None, "{u}");
        // Off that point, before it and beyond, it is the normal.
        for v in [0.0, 0.5, 1.9, 2.5] {
            assert_eq!(s.normal_off_folds(u, v), Some(s.normal(u, v)), "{u} {v}");
        }
    }
    // At its own pole, the node of a point, it is the limit, the normal as well.
    let to_point = to_apex();
    let pole = to_point.pole_nodes().next().expect("a pole");
    assert_eq!(to_point.normal_off_folds(0.3, pole), Some(to_point.normal(0.3, pole)));
}

#[test]
#[should_panic(expected = "a point is the first or the last section of a loft")]
fn a_point_between_two_sections_is_refused() {
    LoftSurface::new(vec![segment(), apex(), elliptic()], LoftBlend::new(&[0.0, 1.0, 2.0]));
}

#[test]
fn a_scaled_section_map_is_the_map_times_the_factor() {
    let maps = [
        SectionMap::Affine {
            t_start: 1.0,
            t_end: 4.0,
        },
        SectionMap::Hermite {
            t_start: 0.5,
            t_end: -1.5,
            slope_start: -3.0,
            slope_end: -1.0,
        },
    ];
    for map in maps {
        let scaled = map.scaled(2.5);
        for u in [-0.5, 0.0, 0.3, 1.0, 1.4] {
            assert!((scaled.eval(u) - 2.5 * map.eval(u)).abs() < 1e-12, "{map:?} at {u}");
        }
        assert_eq!(map.scaled(1.0), map, "the factor 1 keeps the map");
    }
}

/// The arc of [`arc`] at the height `z`: the sections of a loft of translates.
fn arc_at(z: f64) -> LoftSection {
    LoftSection::new(
        Curve::Circle(Circle::new(level(z, Vec3::X), 1.4)),
        SectionMap::Affine {
            t_start: -3.0 * FRAC_PI_4,
            t_end: -FRAC_PI_4,
        },
    )
}

/// A loft of three translates of one arc, with an inner node at 1.1: ∂u∂vᵐ S = Σ Lⱼ⁽ᵐ⁾ C′ = 0 for m ≥ 1.
fn translates() -> LoftSurface {
    LoftSurface::new(
        vec![arc_at(0.0), arc_at(1.0), arc_at(2.5)],
        LoftBlend::new(&[0.0, 1.1, 2.4]),
    )
}

/// The share of the bound of ∂u∂v S of [`translates`] over a halved range of u that is left of the bound over the
/// whole: the ranges of C′ over the range of u keep only their width, which halves; a half with room for the rounding
/// and the hulls of the arcs.
const HALVED_SHARE: f64 = 0.55;

#[test]
fn what_the_sections_share_cancels_in_the_bounds_within_and_across_the_nodes() {
    // The bound by magnitudes of ∂u∂v S is Σ |Lⱼ′| · |C′|, which does not fall with the region; by ranges summed about
    // the first section only the width of the ranges of C′ is left, which falls with the range of u.
    let s = translates();
    let across = |width: f64| Box2::new(Vec2::new(0.4, 0.5), Vec2::new(0.4 + width, 1.8));
    let bound = |r: Box2, i: usize, m: usize| s.relative_derivative_bounds(r, |_| Vec3::ZERO).expect("bounds")[i][m];
    let speed = bound(across(0.04), 1, 0).value();
    for width in [0.04, 0.02] {
        for (i, m) in [(1, 1), (1, 2), (2, 1)] {
            let (whole, half) = (
                bound(across(width), i, m).value(),
                bound(across(width / 2.0), i, m).value(),
            );
            assert!(
                half < HALVED_SHARE * whole,
                "({i}, {m}) over {width}: {half} against {whole}"
            );
        }
    }
    assert!(bound(across(0.02), 1, 1).value() < speed / 10.0);
    // The fourth order across the node: ∂v⁴ has no bound, ∂v³ jumps there.
    assert!(!bound(across(0.04), 0, 4).is_finite());
    let within = Box2::new(Vec2::new(0.4, 0.2), Vec2::new(0.44, 0.9));
    assert!(bound(within, 0, 4).is_finite());
    assert!(bound(within, 1, 3).value() < bound(across(0.04), 1, 3).value());
    for s in lofts().into_iter().chain([translates()]) {
        check_higher_derivative_bounds(&s, Box2::new(Vec2::new(0.2, 0.1), Vec2::new(0.6, 0.9 * top(&s))));
    }
}

/// The half width of the range of u about the joint of the spline section of [`four`] in the tests of its ranges.
const ABOUT_THE_JOINT: f64 = 0.05;

/// How far a sampled derivative may lie outside its range in the tests of the ranges of a loft: rounding.
const RANGE_SLACK: f64 = 1e-9;

#[test]
fn across_a_joint_of_a_section_the_ranges_hold_up_to_the_third_order_and_there_are_no_enclosures() {
    // The cubic of the spline section is C2 and jumps in its third derivative at its knot 0.5: over a range of u
    // across it the fourth order is unbounded, the orders up to the third hold the derivatives, and the loft has no
    // enclosures there, which are empty where a third derivative jumps.
    let s = four();
    let joint = spline().map().expect("a curve").inverse(0.5);
    let (v0, v1) = (2.8, 3.9);
    let across = Box2::new(
        Vec2::new(joint - ABOUT_THE_JOINT, v0),
        Vec2::new(joint + ABOUT_THE_JOINT, v1),
    );
    let x = s.relative_derivative_ranges(across, |_| Vec3::ZERO).expect("ranges");
    assert_eq!(x[4][0], [Range::ALL; 3]);
    assert!(s.smooth_derivative_ranges(across, |_| Vec3::ZERO).is_none());
    assert!(s.derivative_enclosures(across).is_none());
    check_ranges_up_to_third(&s, across, &x);
    let beside = Box2::new(
        Vec2::new(joint + ABOUT_THE_JOINT, v0),
        Vec2::new(joint + 3.0 * ABOUT_THE_JOINT, v1),
    );
    assert!(s.smooth_derivative_ranges(beside, |_| Vec3::ZERO).is_some());
    check_derivative_enclosures(&s, beside, 4);
}

/// The derivatives (i, k) of the orders 0 to 3.
const DERIVATIVES_UP_TO_THIRD: [(usize, usize); 10] = [
    (0, 0),
    (1, 0),
    (0, 1),
    (2, 0),
    (1, 1),
    (0, 2),
    (3, 0),
    (2, 1),
    (1, 2),
    (0, 3),
];

/// The ranges `x` of the derivatives of `s` over `region` up to the third order ([`LoftSurface::relative_derivative_ranges`]
/// about the origin) hold the derivatives at a grid of 5 × 5 samples, its ends included.
fn check_ranges_up_to_third(s: &LoftSurface, region: Box2, x: &[[[Range; 3]; 5]; 5]) {
    for a in 0..=4 {
        for b in 0..=4 {
            let u = region.min.x + (region.max.x - region.min.x) * f64::from(a) / 4.0;
            let v = region.min.y + (region.max.y - region.min.y) * f64::from(b) / 4.0;
            let d = s.derivatives(u, v, 3);
            for (i, k) in DERIVATIVES_UP_TO_THIRD {
                for (c, r) in x[i][k].iter().enumerate() {
                    let value = d.at(i, k).component(c);
                    assert!(
                        r.distance_to(value) <= RANGE_SLACK,
                        "({i}, {k}) at ({u}, {v}): {value} in {r:?}"
                    );
                }
            }
        }
    }
}

#[test]
fn across_a_node_the_ranges_hold_up_to_the_third_order_and_the_smooth_ones_are_none() {
    let s = three();
    let across = Box2::new(Vec2::new(0.3, 0.8), Vec2::new(0.5, 1.4));
    let x = s.relative_derivative_ranges(across, |_| Vec3::ZERO).expect("ranges");
    assert!(x[0][4].iter().all(|r| !r.hi().is_finite()));
    assert!(s.smooth_derivative_ranges(across, |_| Vec3::ZERO).is_none());
    check_ranges_up_to_third(&s, across, &x);
    let within = Box2::new(Vec2::new(0.3, 0.2), Vec2::new(0.5, 0.9));
    assert!(s.smooth_derivative_ranges(within, |_| Vec3::ZERO).is_some());
    assert_eq!(s.blend().spans(0.8, 1.4), vec![0.8, 1.1, 1.4]);
}

#[test]
fn higher_rows_of_a_ruled_loft_match_the_full_calculation_on_both_continuations() {
    for s in [
        two(),
        LoftSurface::new(vec![arc(), elliptic()], LoftBlend::new(&[-0.2, 2.4])),
    ] {
        assert!(s.blend.weight_terms(0.6, 0.7).affine());
        for (u0, u1) in [(0.0, 1.0), (0.37, 0.38)] {
            for (v0, v1) in [(-0.9, -0.5), (-0.3, 2.8), (0.6, 0.7), (1.2, 1.2), (2.6, 3.0)] {
                let region = Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1));
                check_partial_bounds(&s, region);
                if v0 < v1 {
                    check_higher_derivative_bounds(&s, region);
                }
                let general = s
                    .relative_derivative_bounds(region, |_| Vec3::ZERO)
                    .expect("bounded sections");
                let fast = s.higher_derivative_bounds(region).expect("bounded sections");
                for row in [fast.third.as_slice(), fast.fourth.as_slice()] {
                    for (i, bound) in row.iter().enumerate() {
                        let j = row.len() - 1 - i;
                        assert_eq!(*bound, general[i][j], "{region:?}, ({i},{j})");
                    }
                }
            }
        }
    }
}
