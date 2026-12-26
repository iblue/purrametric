//! A band up to an end where one contact curve meets the edge just before the supports touch, so that its last section
//! is thinner than the tolerance sees: the curvature-continuous section and the conic beside the circle.

use pm_numerics::{Box2, CORRECTOR_TARGET, FIT_ACCURACY, LINEAR_RESOLUTION, Minimum, Vec2, Vec3, sqrt};

use super::super::tests::quarter_ellipse_with_knots;
use super::*;

/// The radius of the two tubes.
const TUBE: f64 = 24.0;

/// The radius of the ball between them.
const ROLLING: f64 = 2.0;

/// The share of the ellipse of the tubes at which the first section is found.
const FIRST: f64 = 0.4;

/// The curves of the three bands: circle, conic and curvature-continuous.
fn curves() -> [BallCurve; 3] {
    [
        BallCurve::Arc,
        BallCurve::Conic {
            rho: Law::Constant(0.5),
        },
        BallCurve::Curvature { shape: 0.5, g3: false },
    ]
}

/// The axes of the two tubes in a T, that of the left support first.
const AXES: [Vec3; 2] = [Vec3::Y, Vec3::X];

/// The band of the ball outside of the two tubes along the quarter of their ellipse, up to the share `short` before its
/// end at u = 1, where the tubes touch: an end which the definition names as one where a contact curve meets the edge.
///
/// # Errors
/// Those of the fit.
fn up_to_the_touch(curve: &BallCurve, short: f64) -> Result<Blended, BlendSurfaceError> {
    let [left, right] = AXES.map(|axis| {
        let frame = Frame::new(Vec3::ZERO, axis, axis.any_perpendicular()).expect("an axis");
        Surface::Cylinder(Cylinder::new(frame, TUBE))
    });
    let edge = quarter_ellipse_with_knots(TUBE, &[]);
    let start = BlendStart::RunOuts(BlendRunOuts {
        start: RunOutStart::Grown(FIRST, seeds(&left, &right, &edge, FIRST)),
        ends: [None, Some(RunOutEnd::Meets)],
    });
    let [left, right] = [left, right].map(|tube| BlendSupport::Surface(tube, NormalSide::Positive));
    let section = Arc::new(BlendSection::Ball {
        size: BallSize::Radius(Law::Constant(ROLLING)),
        curve: curve.clone(),
    });
    let range = (0.0, 1.0 - short);
    Surface::blend_opening(&left, &right, &section, &edge, range, true, start, None, None)
}

/// The vector from the axis `axis` through the origin to `p`.
fn from_axis(p: Vec3, axis: Vec3) -> Vec3 {
    p - axis * p.dot(axis)
}

/// The unit normal of the surface with these derivatives and its curvature across, along the partial by v, positive
/// where the surface bends towards the normal.
fn normal_and_curvature_across(d: &SurfaceDerivatives) -> (Vec3, f64) {
    let normal = d.at(1, 0).cross(d.at(0, 1)).normalized().expect("a regular place");
    (normal, d.at(0, 2).dot(normal) / d.at(0, 1).dot(d.at(0, 1)))
}

/// The centre keeps the distance of the ball from both axes, and with it the distance of the two contacts is known: with
/// the centre at a · (c, c, −s) on the circle of radius a = tube + ball in the plane x = y it is √2 · ball · c. The tube
/// has the normal away from its axis and the curvature −(1 − (d · axis)²) / tube along the unit vector d. Every band is
/// compared with these at the ends of its range and between them. A conic is solved down to a chord of
/// [`MIN_CHORD_WIDTH`], the other two further.
#[test]
fn a_band_reaches_a_section_thinner_than_the_tolerance_sees_with_its_contacts_kept() {
    for (curve, thinnest) in curves().into_iter().zip([1e-5, 3e-5, 1e-5]) {
        for short in [1e-3, thinnest] {
            let widest = 5.0 * short;
            let band = up_to_the_touch(&curve, short).unwrap_or_else(|why| panic!("{curve:?} up to {short}: {why:?}"));
            let (start, end) = (0.0, 1.0 - short);
            let (lo, hi) = band.section_range();
            let region = Box2::new(Vec2::new(start, lo), Vec2::new(end, hi));
            for u in [start, 0.3, 0.8, 1.0 - 2.0 * short, end] {
                let case = format!("{curve:?} up to {short} at {u}");
                let (centre, contacts) = band
                    .ball_and_contacts(u)
                    .unwrap_or_else(|why| panic!("{case}: {why:?}"));
                for axis in AXES {
                    let away = from_axis(centre, axis).length() - (TUBE + ROLLING);
                    assert!(away.abs() < FIT_ACCURACY, "{case}: the centre is off by {away}");
                }
                let width = contacts[0].dist(contacts[1]);
                let expected = sqrt(2.0) * ROLLING * centre.x / (TUBE + ROLLING);
                assert!(
                    (width - expected).abs() < FIT_ACCURACY,
                    "{case}: {width} wide for {expected}"
                );
                assert!(u < end || width < widest, "{case}: the last section is {width} wide");
                let places = band.contact_places();
                for ((contact, place), axis) in contacts.into_iter().zip([places.0, places.1]).zip(AXES) {
                    let foot = band
                        .surface
                        .foot_within(contact, Vec2::new(u, place), region, CORRECTOR_TARGET);
                    let at = foot.unwrap_or_else(|why| panic!("{case}: {why:?}"));
                    let at = Minimum::point(at);
                    let d = band.surface.derivatives(at.x, at.y, 2);
                    let gap = d.at(0, 0).dist(contact);
                    assert!(gap < FIT_ACCURACY, "{case}: the band passes a contact at {gap}");
                    let out = from_axis(d.at(0, 0), axis);
                    let gap = out.length() - TUBE;
                    assert!(gap.abs() < FIT_ACCURACY, "{case}: a contact {gap} off its tube");
                    let (normal, bend) = normal_and_curvature_across(&d);
                    let out = out * (1.0 / out.length());
                    let side = if normal.dot(out) < 0.0 { -1.0 } else { 1.0 };
                    // Across the whole band an error of the direction or of the curvature moves nothing by more than the
                    // tolerance.
                    let tilt = normal.dist(out * side);
                    assert!(tilt * width < LINEAR_RESOLUTION, "{case}: tilted by {tilt}");
                    if matches!(curve, BallCurve::Curvature { .. }) {
                        let across = d.at(0, 1).normalized().expect("a band has a width");
                        let wall = -(1.0 - across.dot(axis) * across.dot(axis)) / TUBE;
                        let error = (bend * side - wall).abs();
                        assert!(
                            error * width * width / 2.0 < LINEAR_RESOLUTION,
                            "{case}: bent off by {error}"
                        );
                    }
                }
            }
        }
    }
}

/// The last section of this band would have a chord of 3.8 · 10⁻⁵, below [`MIN_CHORD_WIDTH`].
#[test]
fn a_conic_reaches_no_section_narrower_than_the_shortest_chord() {
    let [_, conic, _] = curves();
    match up_to_the_touch(&conic, 1e-5) {
        Err(BlendSurfaceError::NoSection(_)) => {}
        Err(why) => panic!("{why:?}"),
        Ok(_) => panic!("a section with a chord below its shortest"),
    }
}

/// The section of a ball that keeps its radius lies in the normal plane of the path of its centre. In the plane x = y that
/// path is the ellipse of the points a · (c, c, −s): it runs along (s, s, c) or against it. A point further along the
/// edge lies ahead of the section, one before it behind. The sections of a folded blend do not come closer together along
/// the edge.
#[test]
fn a_point_further_along_the_edge_lies_ahead_of_a_section() {
    let edge = quarter_ellipse_with_knots(TUBE, &[]);
    for curve in curves() {
        let band = up_to_the_touch(&curve, 1e-3).expect("a band");
        for u in [0.0, 0.45, 0.9, 0.999] {
            let (centre, _) = band.ball_and_contacts(u).expect("a section of the band");
            let path = Vec3::new(-centre.z, -centre.z, centre.x)
                .normalized()
                .expect("a centre off the origin");
            let path = path * path.dot(edge.derivative(u)).signum();
            for (other, sign) in [(u - 0.02, -1.0), (u + 0.02, 1.0)] {
                let p = edge.eval(other);
                let expected = (p - centre).dot(path);
                let ahead = band.ahead_of_section(p, u).expect("a section with a plane");
                assert!(ahead * sign > 0.0, "{curve:?} at {u}: {other} lies at {ahead}");
                assert!(
                    (ahead - expected).abs() < LINEAR_RESOLUTION,
                    "{curve:?} at {u}: {ahead} for {expected}"
                );
            }
        }
    }
    let [floor, wall] = [Vec3::Z, Vec3::Y].map(|normal| {
        let frame = Frame::new(Vec3::ZERO, normal, Vec3::X).expect("a frame");
        BlendSupport::Surface(Surface::Plane(Plane::new(frame)), NormalSide::Positive)
    });
    let corner = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    let section = Arc::new(BlendSection::circular(Law::Constant(1.0)));
    let start = BlendStart::Edge([Vec2::ZERO; 2]);
    let folded = Surface::blend_opening(&floor, &wall, &section, &corner, (0.0, 1.0), true, start, None, None)
        .expect("a round of a corner folds");
    assert_eq!(folded.ahead_of_section(Vec3::X, 0.5), None);
}
