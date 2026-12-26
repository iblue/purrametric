//! The conic cross section that folds against the circle of the same ball: the same contact points and contact curves,
//! the arc tangent to the supports at them with its shoulder at rho, the circle itself where rho is that of the circle;
//! the procedural conic against the fold where both exist, on an edge without symmetry, and without a profile where
//! its rho varies.

use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, PI};
use std::sync::Arc;

use pm_geometry::test_support::blend_fixtures::{inclined_cylinder, oblique_rim, seeds};
use pm_geometry::test_support::{motion, plane, reflection};
use pm_geometry::*;
use pm_numerics::{Box2, Box3, LINEAR_RESOLUTION, Vec2, Vec3};

use crate::prelude::*;
use crate::surface_test_support::on_both;
use crate::{BranchEnds, Hints, SearchRegion};

/// How close two closed forms of the same point come: rounding.
const CLOSED_FORM: f64 = 1e-9;

fn conic(radius: f64, rho: f64) -> Arc<BlendSection> {
    Arc::new(BlendSection::conic(Law::Constant(radius), Law::Constant(rho)))
}

fn circle(radius: f64) -> Arc<BlendSection> {
    Arc::new(BlendSection::circular(Law::Constant(radius)))
}

/// The folded blend of `section` between `left` and `right` along `edge` over [t0, t1], both supports with the centre
/// on their negative side.
fn fold(left: &Surface, right: &Surface, section: &Arc<BlendSection>, edge: &Curve, (t0, t1): (f64, f64)) -> Blended {
    let start = BlendStart::Edge(seeds(left, right, edge, t0));
    let blended = Surface::blend(
        &BlendSupport::Surface(left.clone(), NormalSide::Negative),
        &BlendSupport::Surface(right.clone(), NormalSide::Negative),
        section,
        edge,
        t0,
        t1,
        true,
        start,
    )
    .expect("the ball fits");
    assert!(blended.symmetry.is_some(), "a conic on these supports folds");
    blended
}

/// The box edge along x at the height 10 between the front y = 0 and the top z = 10.
fn box_edge() -> (Surface, Surface, Curve) {
    (
        plane(Vec3::ZERO, -Vec3::Y),
        plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z),
        Curve::Line(Line::new(Vec3::new(0.0, 0.0, 10.0), Vec3::X)),
    )
}

/// The rim of a cylinder of radius 5 about z with its top at z = 3.
fn rim_of_a_cylinder() -> (Surface, Surface, Curve) {
    let mantle = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        5.0,
    ));
    let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
    let rim = Curve::Circle(Circle::new(
        Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("a frame"),
        5.0,
    ));
    (mantle, top, rim)
}

/// The procedural blend of `section` around the oblique rim, with the centre on the negative side of both supports.
fn around_the_oblique_rim(section: Arc<BlendSection>) -> BlendSurface {
    let (mantle, cut, rim) = oblique_rim();
    let start = BlendStart::Edge(seeds(&mantle, &cut, &rim, 0.0));
    BlendSurface::new(
        BlendSupport::Surface(mantle, NormalSide::Negative),
        BlendSupport::Surface(cut, NormalSide::Negative),
        section,
        rim,
        0.0,
        2.0 * PI,
        start,
    )
    .expect("a cross section everywhere")
}

/// The chamfer that reaches as far over both supports as `length` from the edge.
fn chord(length: f64) -> Arc<BlendSection> {
    Arc::new(BlendSection::EdgeChord(EdgeChord::Lengths([length; 2])))
}

/// The point of the blend at (u, v).
fn at(b: &Blended, u: f64, v: f64) -> Vec3 {
    let s = b.on_surface(u, v);
    b.surface.eval(s.x, s.y)
}

/// The contacts, the shoulder and the tangency of the conic against the circle of the same ball, at the parameters `us`.
fn check_against_the_ball(left: &Surface, right: &Surface, edge: &Curve, range: (f64, f64), us: &[f64]) {
    let radius = 2.0;
    let ball = fold(left, right, &circle(radius), edge, range);
    for rho in [0.15, 0.5, 0.7] {
        let arc = fold(left, right, &conic(radius, rho), edge, range);
        assert!(arc.radius().is_none());
        assert_eq!(arc.size(), radius);
        assert!(arc.contacts_tangential() && arc.edges_smooth());
        let (v_left, v_right) = arc.contact_places();
        assert!(
            (v_left + v_right).abs() < CLOSED_FORM,
            "the contact places are symmetric"
        );
        let (lo, hi) = arc.section_range();
        assert!(lo < v_left && v_right < hi);
        for &u in us {
            for side in [SupportSide::Left, SupportSide::Right] {
                let contact = arc.folded_contact_at(side, u);
                assert!(
                    contact.dist(ball.folded_contact_at(side, u)) < CLOSED_FORM,
                    "{rho} {u}: the feet of the ball"
                );
                let v = if side == SupportSide::Left { v_left } else { v_right };
                assert!(
                    at(&arc, u, v).dist(contact) < CLOSED_FORM,
                    "{rho} {u}: the arc ends at the contact"
                );
                // Tangent to the support: the normal of the blend is that of the support, towards the centre or away.
                let support = if side == SupportSide::Left { left } else { right };
                let s = arc.on_surface(u, v);
                let n = arc.surface.normal(s.x, s.y);
                let uv = support.uv_of(contact, Vec2::ZERO).expect("on the support");
                let m = support.normal(uv.x, uv.y);
                assert!(
                    n.cross(m).length() < 1e-9,
                    "{rho} {u}: tangent to the support, {n:?} {m:?}"
                );
            }
            // The shoulder at rho from the middle of the contact points towards the apex, where the tangents meet.
            let centre = arc.folded_centre_at(u);
            let (l, r) = (
                arc.folded_contact_at(SupportSide::Left, u),
                arc.folded_contact_at(SupportSide::Right, u),
            );
            let cos_two = (l - centre).dot(r - centre) / (radius * radius);
            let apex = centre + (l + r - centre * 2.0) * (1.0 / (1.0 + cos_two));
            let middle = (l + r) * 0.5;
            let shoulder = middle + (apex - middle) * rho;
            assert!(at(&arc, u, 0.0).dist(shoulder) < CLOSED_FORM, "{rho} {u}: the shoulder");
            // The place of a point of the blend is the place it came from.
            let p = at(&arc, u, 0.3 * v_right);
            let place = arc.place(p, u);
            assert!(
                (place.x - u).abs() < 1e-7 && (place.y - 0.3 * v_right).abs() < 1e-7,
                "{rho} {u}: {place:?}"
            );
            // Beyond the arc towards the edge, before it towards the centre.
            let towards_edge = (shoulder - centre).normalized().expect("apart");
            assert!(arc.beyond_section(shoulder + towards_edge * 0.1, u, centre, l) > 0.0);
            assert!(arc.beyond_section(shoulder - towards_edge * 0.1, u, centre, l) < 0.0);
        }
    }
}

#[test]
fn a_conic_along_the_edge_of_a_box_is_the_extrusion_of_its_arc() {
    let (front, top, edge) = box_edge();
    check_against_the_ball(&front, &top, &edge, (0.0, 5.0), &[0.0, 1.3, 5.0, -2.0]);
    let arc = fold(&front, &top, &conic(2.0, 0.5), &edge, (0.0, 5.0));
    assert!(matches!(arc.surface, Surface::Extrusion(_)), "{:?}", arc.surface);
}

#[test]
fn a_conic_about_the_rim_of_a_cylinder_is_the_sweep_of_its_arc() {
    let (mantle, top, rim) = rim_of_a_cylinder();
    check_against_the_ball(&mantle, &top, &rim, (0.0, 2.0 * PI), &[0.0, 1.0, 3.0, 2.0 * PI]);
    let arc = fold(&mantle, &top, &conic(2.0, 0.5), &rim, (0.0, 2.0 * PI));
    assert!(matches!(arc.surface, Surface::Sweep(_)), "{:?}", arc.surface);
}

#[test]
fn the_conic_of_the_circle_is_the_circle() {
    // At a right angle the circle of the ball is the conic of the weight cos 45°, rho = w / (1 + w).
    let rho = FRAC_1_SQRT_2 / (1.0 + FRAC_1_SQRT_2);
    let (front, top, edge) = box_edge();
    let ball = fold(&front, &top, &circle(2.0), &edge, (0.0, 5.0));
    let arc = fold(&front, &top, &conic(2.0, rho), &edge, (0.0, 5.0));
    let (v_left, v_right) = arc.contact_places();
    for u in [0.0, 2.0, 4.5] {
        let centre = ball.folded_centre_at(u);
        for k in 0..=8 {
            let v = v_left + (v_right - v_left) * f64::from(k) / 8.0;
            let p = at(&arc, u, v);
            assert!(
                (p.dist(centre) - 2.0).abs() < CLOSED_FORM,
                "{u} {v}: {p:?} off the ball"
            );
        }
    }
}

/// How close the fit comes to the closed form: its accuracy, doubled for the error between the places of measurement.
const FIT_MATCH: f64 = 2.0 * pm_numerics::FIT_ACCURACY;

/// How close an exact cross section comes to the closed form: the target of Newton.
const SECTION_MATCH: f64 = pm_numerics::LINEAR_RESOLUTION / pm_numerics::TARGET_DIVISOR;

/// The rims of the tests on the procedural surface that does not fold: the shoulders of an ellipse, the parabola and a
/// hyperbola.
const RHOS: [f64; 3] = [0.2, 0.5, 0.9];

/// The procedural conic against the folded one of the same supports, edge and range: the same ball, the same contact
/// points, and the points and normals at the same fraction of the band (the fold measures its place as a length, the
/// procedural surface from −1 to 1).
fn compare_with_the_fold(left: &Surface, right: &Surface, edge: &Curve, range: (f64, f64), us: &[f64]) {
    let start = BlendStart::Edge(seeds(left, right, edge, range.0));
    let supports = (
        BlendSupport::Surface(left.clone(), NormalSide::Negative),
        BlendSupport::Surface(right.clone(), NormalSide::Negative),
    );
    for rho in RHOS {
        let section = conic(2.0, rho);
        let general = Surface::blend(&supports.0, &supports.1, &section, edge, range.0, range.1, false, start)
            .expect("the procedural conic");
        let folded = fold(left, right, &section, edge, range);
        let Surface::Blend(procedural) = &general.surface else {
            panic!("a blend surface, got {:?}", general.surface)
        };
        assert_eq!(procedural.profile(), SectionProfile::conic(rho));
        assert_eq!(general.contact_places(), (-1.0, 1.0));
        assert_eq!((general.radius(), general.size()), (None, 2.0));
        assert!(general.contacts_tangential() && general.edges_smooth());
        let (lo, hi) = general.section_range();
        assert!(lo < -1.0 && hi > 1.0);
        let (vl, vr) = folded.contact_places();
        for &u in us {
            let c = procedural.section_at(u).expect("a cross section");
            assert!(
                c.ball.dist(folded.centre_at(u)) < SECTION_MATCH,
                "{rho}: the centre at {u}"
            );
            for (i, side) in [SupportSide::Left, SupportSide::Right].into_iter().enumerate() {
                let want = folded.contact_at(side, u).expect("folded");
                assert!(
                    c.contacts[i].position.dist(want) < SECTION_MATCH,
                    "{rho}: the contact point {i} at {u}"
                );
            }
            for k in 0..=8 {
                let fraction = k as f64 / 8.0;
                let (v_f, v_p) = (vl + (vr - vl) * fraction, -1.0 + 2.0 * fraction);
                let f = folded.on_surface(u, v_f);
                let (on_fold, on_fit) = (folded.surface.eval(f.x, f.y), procedural.eval(u, v_p));
                assert!(
                    on_fit.dist(on_fold) < FIT_MATCH,
                    "{rho}: the surface at {u}, {fraction}"
                );
                let sign = if folded.normal_reversed { -1.0 } else { 1.0 };
                let (n_f, n_p) = (folded.surface.normal(f.x, f.y) * sign, procedural.normal(u, v_p));
                assert!(
                    n_f.dist(n_p) < 1e-5,
                    "{rho}: the normal at {u}, {fraction}: {n_f:?} {n_p:?}"
                );
            }
        }
    }
}

#[test]
fn the_procedural_conic_along_the_edge_of_a_box_is_its_extrusion() {
    let (front, top, edge) = box_edge();
    compare_with_the_fold(&front, &top, &edge, (0.0, 5.0), &[0.0, 1.3, 5.0]);
}

#[test]
fn the_procedural_conic_about_the_rim_of_a_cylinder_is_its_sweep() {
    let (mantle, top, rim) = rim_of_a_cylinder();
    compare_with_the_fold(&mantle, &top, &rim, (0.0, 2.0 * PI), &[0.0, 1.0, 3.0]);
}

#[test]
fn a_conic_on_an_edge_without_symmetry_touches_its_supports_with_its_shoulder_at_rho() {
    let (mantle, cut, _) = oblique_rim();
    let supports = [mantle, cut];
    for rho in RHOS {
        let surface = around_the_oblique_rim(conic(1.5, rho));
        assert!(surface.is_closed() && !surface.is_chord());
        for k in 0..12 {
            let u = 2.0 * PI * k as f64 / 12.0;
            let c = surface.section_at(u).expect("a cross section");
            // The contact points are the feet of the ball, at its radius from it and on their supports.
            for (i, support) in supports.iter().enumerate() {
                let contact = c.contacts[i];
                assert!(
                    (contact.position.dist(c.ball) - 1.5).abs() < SECTION_MATCH,
                    "{rho} at {u}: the radius"
                );
                let uv = support.uv_of(contact.position, contact.uv).expect("on the support");
                assert!(support.eval(uv.x, uv.y).dist(contact.position) < SECTION_MATCH);
                // The surface meets the contact point at its fixed place and is tangent to the support there.
                let v = if i == 0 { -1.0 } else { 1.0 };
                assert_eq!(contact.v, v);
                assert!(
                    surface.eval(u, v).dist(contact.position) < FIT_MATCH,
                    "{rho} at {u}: the contact {i}"
                );
                let (n, m) = (surface.normal(u, v), support.normal(uv.x, uv.y));
                assert!(n.cross(m).length() < 1e-5, "{rho} at {u}: tangent to the support {i}");
            }
            // The shoulder at rho from the middle of the contact points towards the apex of the tangents.
            let (l, r) = (c.contacts[0].position, c.contacts[1].position);
            let arc = ConicArc::of_ball(c.ball, l, r, rho).expect("decided");
            let middle = (l + r) * 0.5;
            let shoulder = middle + (arc.apex - middle) * rho;
            assert!(
                surface.eval(u, 0.0).dist(shoulder) < FIT_MATCH,
                "{rho} at {u}: the shoulder"
            );
            assert!(c.centre.dist(middle) < SECTION_MATCH && (c.y - (arc.apex - middle)).length() < SECTION_MATCH);
            // The exact point at a place is the point of the arc there.
            let exact = surface.exact(u, 0.4).expect("a cross section");
            assert!(
                exact.dist(arc.point(0.7)) < SECTION_MATCH,
                "{rho} at {u}: the exact point"
            );
        }
        // The band of the rim moves forward everywhere.
        assert_eq!(surface.band_folds(0.0, 2.0 * PI), None);
        assert!(surface.area_density(1.0, 0.3) > 0.0);
    }
}

#[test]
fn boxes_cones_and_the_nearest_point_hold_for_a_conic() {
    for rho in RHOS {
        let surface = around_the_oblique_rim(conic(1.5, rho));
        let (lo, hi) = surface.profile().place_range().expect("a range");
        let region = Box2::new(Vec2::new(0.3, lo), Vec2::new(FRAC_PI_2 + 0.3, hi));
        let (bounds, cone, spans) = (
            surface.bounding_box(region),
            surface.normal_cone(region),
            surface.span_boxes(region),
        );
        let derivative = surface.derivative_bounds(region).expect("bounds");
        let higher = surface.higher_derivative_bounds(region).expect("bounds");
        for i in 0..=8 {
            for j in 0..=8 {
                let u = 0.3 + FRAC_PI_2 * i as f64 / 8.0;
                let v = lo + (hi - lo) * j as f64 / 8.0;
                let p = surface.eval(u, v);
                assert!(bounds.distance_to(p) < 1e-9, "{rho}: the box holds {p:?}");
                assert!(
                    spans.iter().any(|b| b.distance_to(p) < 1e-9),
                    "{rho}: a span box holds {p:?}"
                );
                assert!(
                    cone.contains(surface.normal(u, v)),
                    "{rho}: the cone holds the normal at {u}, {v}"
                );
                let d = surface.derivatives(u, v, 3);
                assert!(d.at(1, 0).length() <= derivative.x + 1e-9 && d.at(0, 1).length() <= derivative.y + 1e-9);
                for (k, bound) in higher.third.iter().enumerate() {
                    assert!(
                        d.at(k, 3 - k).length() <= bound.value() + 1e-9,
                        "{rho}: the third bound {k}"
                    );
                }
                // A point just off the surface has its foot there.
                let off = p + surface.normal(u, v) * 0.01;
                let (uv, distance) = surface.nearest(off, region, 1e-9);
                assert!(
                    distance <= 0.01 + 1e-7,
                    "{rho}: the nearest of {off:?}: {distance} at {uv:?}"
                );
            }
        }
        // The place of a point of the cross section is the place it came from, and the plane of the section holds it.
        for v in [-1.0, -0.4, 0.0, 0.8, 1.0] {
            let p = surface.eval(2.0, v);
            assert!(
                (surface.circle(2.0).nearest_place(p) - v).abs() < 1e-9,
                "{rho}: the place of {v}"
            );
            let u = surface
                .section_through(p, 1.9)
                .expect("a cross section through the point");
            assert!(
                (u - 2.0).abs() < 1e-7,
                "{rho}: the section through the point at {v}: {u}"
            );
        }
    }
}

#[test]
fn the_cross_section_of_a_chord_and_of_a_conic_is_a_line_of_the_surface_with_the_place_as_its_parameter() {
    for section in [chord(1.0), conic(1.5, 0.2), conic(1.5, 0.5), conic(1.5, 0.9)] {
        let blend = around_the_oblique_rim(section);
        let (lo, hi) = blend.profile().place_range().expect("a range");
        for surface in [
            Surface::Blend(Arc::new(blend.clone())),
            blend.transformed(&motion()),
            blend.transformed(&reflection()),
        ] {
            for u in [0.0, 0.7, 3.0, 5.0] {
                let line = surface.parameter_line(ParameterAxis::V, u);
                let line = line.expect("the cross section of a blend is no point");
                assert!(matches!(line, Curve::Nurbs(_)));
                for k in 0..=16 {
                    let v = lo + (hi - lo) * k as f64 / 16.0;
                    assert!(line.eval(v).dist(surface.eval(u, v)) < 1e-12, "at ({u}, {v})");
                }
                // It ends where the surface does.
                let domain = line.domain(lo - 1.0, hi + 1.0);
                assert_eq!([domain.start, domain.end], [Some(DomainLimit::NoSection); 2]);
            }
        }
    }
}

#[test]
fn a_surface_along_a_closed_band_cuts_each_of_its_cross_sections_once() {
    // Around the rod between both contact curves, half a millimetre below its top: a plane, and a surface that rises
    // by a tenth in the middle. They meet no side of the band, only its cross sections, of a circle, of a chord and of
    // a conic alike.
    let (_, _, Curve::Ellipse(rim)) = oblique_rim() else {
        panic!("the rim of a cylinder cut obliquely is an ellipse")
    };
    let top = *rim.frame();
    let below = |x: f64, depth: f64| top.origin() + top.x() * x - top.z() * depth;
    let bent = NurbsCurve::bezier(vec![below(-9.0, 0.5), below(0.0, 0.3), below(9.0, 0.5)]).expect("regular");
    let flat = plane(below(0.0, 0.5), top.z());
    let bent = Surface::Extrusion(Arc::new(ExtrusionSurface::new(Curve::Nurbs(Arc::new(bent)), top.y())));
    for section in [circle(1.0), chord(1.0), conic(1.0, 0.4)] {
        let blend = around_the_oblique_rim(section);
        let band = Surface::Blend(Arc::new(blend.clone()));
        for (cut, uv) in [
            (&flat, Box2::new(Vec2::new(-9.0, -9.0), Vec2::new(9.0, 9.0))),
            (&bent, Box2::new(Vec2::new(0.0, -9.0), Vec2::new(1.0, 9.0))),
        ] {
            let region = SearchRegion {
                uv_a: Box2::new(Vec2::new(0.0, -1.0), Vec2::new(2.0 * PI, 1.0)),
                uv_b: uv,
                space: Box3::new(Vec3::new(-9.0, -9.0, -9.0), Vec3::new(9.0, 9.0, 9.0)),
            };
            let x = band.intersect(cut, &region, &Hints::default(), LINEAR_RESOLUTION);
            let x = x.expect("they cross");
            let what = format!("{:?} against {cut}", blend.profile());
            assert!(x.points.is_empty() && x.uncertain.is_empty(), "{what}");
            let [branch] = &x.branches[..] else {
                panic!("one curve around the band, got {}: {what}", x.branches.len());
            };
            assert_eq!(branch.ends, BranchEnds::Closed, "{what}");
            on_both(&band, cut, &x);
            // It goes around once.
            let turn = branch.pcurve_a.eval(branch.t1).x - branch.pcurve_a.eval(branch.t0).x;
            assert!((turn.abs() - 2.0 * PI).abs() < 1e-6, "{what}: {turn}");
        }
    }
}

#[test]
fn the_blend_of_a_conic_without_symmetry_answers_for_its_procedural_surface() {
    let (mantle, cut, rim) = oblique_rim();
    let start = BlendStart::Edge(seeds(&mantle, &cut, &rim, 0.0));
    let section = conic(1.5, 0.7);
    let blended = Surface::blend(
        &BlendSupport::Surface(mantle, NormalSide::Negative),
        &BlendSupport::Surface(cut, NormalSide::Negative),
        &section,
        &rim,
        0.0,
        2.0 * PI,
        true,
        start,
    )
    .expect("the conic of a ball that fits");
    let Some(surface) = blended.procedural() else {
        panic!(
            "an ellipse between a cylinder and a plane does not fold, got {:?}",
            blended.surface
        )
    };
    assert_eq!(blended.contact_places(), (-1.0, 1.0));
    assert_eq!(
        blended.section_range(),
        surface.profile().place_range().expect("a range")
    );
    for u in [0.0, 1.0, 2.5, 4.0] {
        let centre = blended.centre_at(u);
        let left = blended.contact_at(SupportSide::Left, u).expect("a cross section");
        let shoulder = surface.eval(u, 0.0);
        let towards = (shoulder - centre).normalized().expect("apart");
        // Beyond the arc away from the centre, before it towards the centre.
        assert!(blended.beyond_section(shoulder + towards * 0.05, u, centre, left) > 0.0);
        assert!(blended.beyond_section(shoulder - towards * 0.05, u, centre, left) < 0.0);
        // The place of the parameters of a point of the band is where it lies.
        let place = blended.place_of(Vec2::new(u, 0.3), u);
        assert!(
            (place.x - u).abs() < 1e-12 && (place.y - 0.3).abs() < 1e-12,
            "{u}: {place:?}"
        );
    }
    // The contact curves lie on the fixed places of the band.
    for side in [SupportSide::Left, SupportSide::Right] {
        let curve = blended.contact(side, 0.0, 2.0 * PI).expect("a contact curve");
        let v = if side == SupportSide::Left { -1.0 } else { 1.0 };
        for k in 0..=8 {
            let t = 2.0 * PI * k as f64 / 8.0;
            assert!((curve.on_blend.eval(t).y - v).abs() < 1e-6, "{side:?} at {t}");
        }
    }
}

#[test]
fn a_conic_whose_rho_varies_has_no_procedural_surface() {
    let (front, top, edge) = box_edge();
    let start = BlendStart::Edge(seeds(&front, &top, &edge, 0.0));
    let rho = Law::linear(Sample { at: 0.0, value: 0.4 }, Sample { at: 1.0, value: 0.6 });
    let built = BlendSurface::new(
        BlendSupport::Surface(front, NormalSide::Negative),
        BlendSupport::Surface(top, NormalSide::Negative),
        Arc::new(BlendSection::conic(Law::Constant(2.0), rho)),
        edge,
        0.0,
        5.0,
        start,
    );
    assert!(matches!(built, Err(BlendSurfaceError::Unsupported)));
}

/// At the side of the centre ellipse the two normals are perpendicular.
/// At the cylinder spring the quadratic term in the squared radial excess
/// changes sign when 2 w² r sin² α = R.
#[test]
fn the_contact_ball_can_fit_while_the_shoulder_leaves_the_material() {
    use std::f64::consts::{FRAC_PI_3, TAU};
    const RADIUS: f64 = 20.0;
    const HEIGHT: f64 = 200.0;
    const RHO: f64 = 0.9;
    let (mantle, cut, rim) = inclined_cylinder(RADIUS, HEIGHT, FRAC_PI_3);
    let start = BlendStart::Edge(seeds(&mantle, &cut, &rim, 0.0));
    let (s, c) = pm_numerics::sin_cos(FRAC_PI_3);
    let w = RHO / (1.0 - RHO);
    let critical = RADIUS / (2.0 * w * w * s * s);
    for r in [critical / 2.0, 2.0] {
        let centre = Vec3::new(0.0, RADIUS - r, HEIGHT - r / c);
        let u = rim.foot_near(centre, 0.0, PI, FRAC_PI_2).t;
        let support = |s| BlendSupport::Surface(s, NormalSide::Negative);
        for (profile, escapes) in [(circle(r), false), (conic(r, RHO), r > critical)] {
            let surface = BlendSurface::new(
                support(mantle.clone()),
                support(cut.clone()),
                profile,
                rim.clone(),
                0.0,
                TAU,
                start,
            )
            .unwrap();
            let cross = surface.section_at(u).unwrap();
            assert!(cross.ball.dist(centre) < SECTION_MATCH, "{:?}, {centre:?}", cross.ball);
            let [a, b] = cross.contacts;
            assert!(a.position.dist(centre + Vec3::Y * r) < SECTION_MATCH);
            assert!(b.position.dist(centre + Vec3::new(s, 0.0, c) * r) < SECTION_MATCH);
            let cylinder = mantle.implicit().unwrap();
            let plane = cut.implicit().unwrap();
            for support in [cylinder, plane] {
                assert!((support.signed_distance(centre).0 + r).abs() < SECTION_MATCH);
            }
            // One per cent along the delivered profile from each contact.
            let fraction = 0.01;
            let near_wall = surface.eval(u, a.v + (b.v - a.v) * fraction);
            let near_cut = surface.eval(u, b.v + (a.v - b.v) * fraction);
            let gap = cylinder.signed_distance(near_wall).0;
            assert!(gap.abs() > FIT_MATCH);
            assert_eq!(gap > 0.0, escapes, "r {r}, distance {gap}");
            assert!(plane.signed_distance(near_cut).0 < -FIT_MATCH);
            let vspan = if surface.profile().is_circle() { PI } else { 1.0 };
            let whole = Box2::new(Vec2::new(0.0, -vspan), Vec2::new(TAU, vspan));
            assert!(
                surface
                    .clearance_spans(whole, plane, NormalSide::Negative, -FIT_MATCH)
                    .is_ok()
            );
            assert_eq!(
                surface
                    .clearance_spans(whole, cylinder, NormalSide::Negative, -FIT_MATCH)
                    .is_err(),
                escapes
            );
            let band = Surface::Blend(Arc::new(surface));
            let global = band.verified_clearance(whole, cylinder, NormalSide::Negative, -FIT_MATCH);
            if escapes {
                assert!(global.unwrap_err().bounds.unwrap().hi() < -FIT_MATCH);
            } else {
                global.unwrap();
            }
            // Prove the side over a neighbourhood of the whole transverse
            // interval at this station. For the escaping profile prove the
            // opposite side over the strip centred at the probe.
            let half_angle = 0.005;
            let region = |lo, hi| Box2::new(Vec2::new(u - half_angle, lo), Vec2::new(u + half_angle, hi));
            let full = region(a.v, b.v);
            let inside = |support| {
                use crate::surface_crest::{Gap, Other};
                let general =
                    Gap::new(&band, Other::Distance(support), -1.0).clearance_by_derivatives(full, -FIT_MATCH);
                let result = band.verified_clearance(full, support, NormalSide::Negative, -FIT_MATCH);
                assert_eq!(general.is_ok(), result.is_ok());
                result
            };
            inside(plane).unwrap();
            if escapes {
                let v = |share| a.v + (b.v - a.v) * share;
                let strip = region(v(fraction / 2.0), v(fraction * 1.5));
                band.verified_clearance(strip, cylinder, NormalSide::Positive, pm_numerics::LINEAR_RESOLUTION)
                    .unwrap();
                let evidence = inside(cylinder).unwrap_err();
                assert!(evidence.bounds.unwrap().hi() < -FIT_MATCH, "{evidence:?}");
            } else {
                inside(cylinder).unwrap();
            }
        }
    }
}

/// A ball past the turn of the Edge projection. The guide and the
/// contacts are independent of the profile in the normal plane.
#[test]
fn the_conic_and_the_circle_follow_the_same_independent_centres() {
    use std::f64::consts::{FRAC_PI_3, TAU};
    const RADIUS: f64 = 20.0;
    const HEIGHT: f64 = 200.0;
    const BALL: f64 = 3.0;
    const INTERVALS: usize = 64;
    let (mantle, cut, rim) = inclined_cylinder(RADIUS, HEIGHT, FRAC_PI_3);
    let start = BlendStart::Edge(seeds(&mantle, &cut, &rim, 0.0));
    let (s, c) = pm_numerics::sin_cos(FRAC_PI_3);
    let [arc, shoulder] = [circle(BALL), conic(BALL, 0.9)].map(|profile| {
        let band = BlendSurface::new(
            BlendSupport::Surface(mantle.clone(), NormalSide::Negative),
            BlendSupport::Surface(cut.clone(), NormalSide::Negative),
            profile,
            rim.clone(),
            0.0,
            TAU,
            start,
        )
        .unwrap();
        assert!(matches!(band.definition().guide(), BlendGuide::Spine(_)));
        band
    });
    for u in pm_numerics::part_bounds(0.0, TAU, INTERVALS) {
        let circle = arc.section_at(u).unwrap();
        let conic = shoulder.section_at(u).unwrap();
        let d = Vec3::new(circle.ball.x, circle.ball.y, 0.0).normalized().unwrap();
        let centre = d * (RADIUS - BALL) + Vec3::Z * (HEIGHT - (BALL + s * d.x * (RADIUS - BALL)) / c);
        for (band, section) in [(&arc, circle), (&shoulder, conic)] {
            assert!(section.ball.dist(centre) < SECTION_MATCH);
            for (p, n) in section.contacts.into_iter().zip([d, Vec3::new(s, 0.0, c)]) {
                let expected = centre + n * BALL;
                assert!(p.position.dist(expected) < SECTION_MATCH);
                assert!(band.eval(u, p.v).dist(expected) < FIT_MATCH);
            }
        }
    }
}
