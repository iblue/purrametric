//! A rolled corner of a loft between squares with circular guides.
//! Both contacts leave the interval between the sections. The two
//! support graphs have independent polynomial level functions.

use super::*;
use pm_numerics::{asin, bernstein_product_over};

/// Half side of the square and half its travel in X. The ends and
/// the centres of the guides lie on the integer lattice because
/// 40² + 75² = 85². The guides run inside the square between the ends.
const HALF_SIDE: f64 = 64.0;
const TRAVEL: f64 = 40.0;
const RADIUS: f64 = 85.0;
const CENTRE: f64 = HALF_SIDE + 75.0;

/// The two half sides meeting at positive Y and Z. The motion at
/// the corner is the mean of the moves of the two guide points.
fn walls() -> [Surface; 2] {
    let end = 2.0 * TRAVEL;
    let angle = asin(TRAVEL / RADIUS);
    let anchor = |axis| {
        let centre = Vec3::X * TRAVEL + axis * CENTRE;
        let frame = Frame::new(centre, Vec3::X.cross(axis), -axis).unwrap();
        let circle = Curve::Circle(Circle::new(frame, RADIUS));
        LoftAnchor::Guide(LoftGuide {
            chain: CurveChain::single(circle, -angle, angle),
            parameters: vec![-angle, angle],
            alone: None,
        })
    };
    let wall = |start: Vec3, along, fractions| {
        let sections = [0.0, end].map(|x| {
            let line = Curve::Line(Line::new(start * HALF_SIDE + Vec3::X * x, along));
            LoftSection::new(
                line,
                SectionMap::Affine {
                    t_start: 0.0,
                    t_end: HALF_SIDE,
                },
            )
        });
        let loft = LoftSurface::new(sections.into(), LoftBlend::new(&[0.0, end]));
        let guidance = LoftGuidance::Span {
            anchors: vec![anchor(Vec3::Y), anchor(Vec3::Z)],
            normals: vec![Vec3::X; 2],
            between: [0, 1],
            fractions,
            map: StretchMap::Identity,
        };
        Surface::GuidedLoft(Arc::new(GuidedLoftSurface::new(loft, guidance)))
    };
    [
        wall(Vec3::Y + Vec3::Z, -Vec3::Y, [0.5, 1.0]),
        wall(Vec3::Y, Vec3::Z, [0.0, 0.5]),
    ]
}

/// With Q = R² − (X − T)² and g = C − √Q, the Y wall runs from
/// (Y,Z) = (g,0) to ((H+g)/2,(H+g)/2). The sign of Y measured from
/// it is that of (Y−g)(H+g) − (H−g)Z = K√Q − P. Positive K, Q and
/// P permit squaring on the entire patch. Exchange Y and Z on the
/// Z wall. The offset is measured in the displaced coordinate.
pub(super) fn level(patch: &Patch, side: usize, offset: f64, out: &mut [Range; LEVEL_PATCH_POINTS]) -> usize {
    const WIDTH: usize = DEGREE + 1;
    const QUADRATIC: usize = 2 * DEGREE + 1;
    const COUNT: usize = QUADRATIC * QUADRATIC;
    const TOTAL: usize = (4 * DEGREE + 1) * (4 * DEGREE + 1);
    assert_eq!(patch.degrees(), (DEGREE, DEGREE));
    assert!(!patch.is_rational());
    let mut x = [Range::point(0.0); WIDTH * WIDTH];
    let mut k = x;
    let mut linear = x;
    for i in 0..x.len() {
        let [a, b, c] = Range::coordinates_of(patch.point(i / WIDTH, i % WIDTH));
        let y = [c, b][side].minus(Range::point(offset));
        let z = [b, c][side];
        x[i] = a.minus(Range::point(TRAVEL));
        k[i] = Range::point(2.0 * CENTRE + HALF_SIDE).minus(y).minus(z);
        linear[i] = k[i]
            .scaled(CENTRE)
            .minus(Range::point(CENTRE * CENTRE))
            .minus(y.minus(z).scaled(HALF_SIDE));
    }
    let mut q = [Range::point(0.0); COUNT];
    let mut k2 = q;
    let mut p = q;
    bernstein_product_over(&x, WIDTH, &x, WIDTH, &mut q);
    bernstein_product_over(&k, WIDTH, &k, WIDTH, &mut k2);
    bernstein_product_over(&linear, WIDTH, &[Range::point(1.0); WIDTH * WIDTH], WIDTH, &mut p);
    for i in 0..COUNT {
        q[i] = Range::point(RADIUS * RADIUS).minus(q[i]);
        p[i] = p[i].plus(q[i]);
    }
    assert!(k.iter().chain(&q).chain(&p).all(|r| r.lo() > 0.0));
    let mut square = [Range::point(0.0); TOTAL];
    bernstein_product_over(&k2, QUADRATIC, &q, QUADRATIC, out);
    bernstein_product_over(&p, QUADRATIC, &p, QUADRATIC, &mut square);
    for i in 0..TOTAL {
        out[i] = out[i].minus(square[i]);
    }
    TOTAL
}

pub(super) fn corner() -> (Surface, Surface, BlendSurface) {
    let [a, b] = walls();
    let line = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::Y));
    let edge = Curve::Surface(Arc::new(SurfaceCurve::new(a.clone(), line)));
    let end = 2.0 * TRAVEL;
    let blend = BlendSurface::new(
        BlendSupport::Surface(a.clone(), NormalSide::Negative),
        BlendSupport::Surface(b.clone(), NormalSide::Negative),
        Arc::new(BlendSection::Ball {
            size: BallSize::Radius(Law::Constant(7.0)),
            curve: BallCurve::Arc,
        }),
        edge,
        0.0,
        end,
        BlendStart::Edge([Vec2::ZERO, Vec2::X]),
    )
    .unwrap();
    (a, b, blend)
}

#[test]
fn the_springs_cross_the_end_sections_on_two_curved_walls() {
    let (a, b, blend) = corner();
    let end = 2.0 * TRAVEL;
    let build = Build::of_surface(&blend);
    let start = build.first().unwrap();
    let last = build.march(&start, end).unwrap();
    for index in [1, 3] {
        assert!(start.x[index] < 0.0 && last.x[index] > end);
    }
    let shape = 0.5;
    let bands = joined(&build, [&a, &b], shape, false, &[0.0, end]);
    verify_sides(&bands[0], level);
    let Surface::Nurbs(net) = &bands[0] else { unreachable!() };
    verify_moving(patch_rows(net), &blend, shape, |row, data| {
        blend
            .definition()
            .row_proofs()
            .section_error(row, shape, data, None, |_| true)
    });
}

/// Monotonicity in X and the hulls on the end sections prove exactly
/// one branch through each end plane over the complete range of v.
/// Intersect between the springs in both orders. The delivered Curve
/// must follow both PCurves over its entire parameter interval.
#[test]
fn the_end_planes_cut_the_fitted_strip_once_between_its_springs() {
    use crate::{Contact, Hints, SearchRegion};
    use pm_numerics::Box2;

    let (a, b, blend) = corner();
    let (lo, hi) = blend.range();
    let build = Build::of_surface(&blend);
    let fit = fit_with_check(&build, [&a, &b], 0.5, Ends::initial(false), &[lo, hi], |_, _| Ok(()))
        .pop()
        .unwrap();
    let band = &Surface::Nurbs(fit.strip.net.clone());
    for patch in patch_rows(fit.spline()).flatten() {
        let span = patch.region();
        let (m, n) = patch.degrees();
        assert!(patch.partial_ranges(true)[0].lo() > 0.0);
        if span.min.x == lo {
            assert!((0..=n).all(|j| patch.point(0, j).x < lo));
        }
        if span.max.x == hi {
            assert!((0..=n).all(|j| patch.point(m, j).x > hi));
        }
    }

    let strip = Box2::new(Vec2::new(lo, -1.0), Vec2::new(hi, 1.0));
    let space = band.bounding_box(strip).expanded(LINEAR_RESOLUTION);
    let yz = |p: Vec3| Vec2::new(p.y, p.z);
    let range = Box2::new(yz(space.min), yz(space.max));
    for reverse in [false, true] {
        let mut contacts = [[0.0; 2]; 2];
        for (end, x) in [lo, hi].into_iter().enumerate() {
            let frame = Frame::new(Vec3::X * x, Vec3::X, Vec3::Y).unwrap();
            let cap = Surface::Plane(Plane::new(frame));
            let (left, right, uv_a, uv_b) = if reverse {
                (&cap, band, range, strip)
            } else {
                (band, &cap, strip, range)
            };
            let region = SearchRegion { uv_a, uv_b, space };
            let cut = left
                .intersect(right, &region, &Hints::default(), LINEAR_RESOLUTION)
                .unwrap();
            let cut = if reverse { cut.swapped() } else { cut };
            assert!(cut.regions.is_empty() && cut.uncertain.is_empty());
            assert_eq!(cut.branches.len(), 1);
            let section = &cut.branches[0];
            assert_eq!(section.contact, Contact::Transversal);
            for (s, path) in [(band, &section.pcurve_a), (&cap, &section.pcurve_b)] {
                section
                    .curve
                    .verified_on_surface(s, path, section.t0, section.t1, Range::point(LINEAR_RESOLUTION))
                    .unwrap();
            }
            let mut ends = [section.t0, section.t1].map(|t| section.pcurve_a.eval(t));
            if ends[0].y > ends[1].y {
                ends.reverse();
            }
            for ((p, spring), contact_ends) in ends.into_iter().zip([-1.0, 1.0]).zip(&mut contacts) {
                contact_ends[end] = p.x;
                let contact = band.eval(p.x, spring);
                assert!(band.eval(p.x, p.y).dist(contact) <= LINEAR_RESOLUTION);
                assert!((contact.x - x).abs() <= LINEAR_RESOLUTION);
            }
        }
        for (i, ends) in contacts.into_iter().enumerate() {
            assert!(lo < ends[0] && ends[0] < ends[1] && ends[1] < hi);
            check_spring(&fit, i, ends, blend.definition());
        }
    }
}
