//! Tests of the flats of a torus in closed form: they keep the meridians, are those of least strain among the maps
//! that do, go around as their patches do, and are the same however the patches are cut.

use std::f64::consts::{FRAC_PI_2, TAU};

use pm_geometry::{Development, Frame, Line2, PCurve, Surface, SurfaceEval, Torus};
use pm_numerics::{LINEAR_RESOLUTION, Vec2, Vec3};

use super::meridian::flats;
use super::region::PatchRegion;
use super::tests::{back, lane, patch, segment};
use super::{FlatJoin, FlatOrigin, FlatPatch, Flattening, FlatteningError, Turns};

/// The tube radius of the torus of these tests.
const TUBE: f64 = 34.0;

/// The torus about z with the centre circle of radius 65 and the tube radius [`TUBE`]: the torus of a large revolved
/// circle, its inside curved far more than its outside.
fn torus() -> Surface {
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    Surface::Torus(Torus::new(frame, 65.0, TUBE))
}

/// The patch u ∈ [u0, u1], v ∈ [v0, v1] of the torus, counterclockwise from (u0, v0), with the joins of its sides
/// at v0, u1, v1 and u0.
fn square(u0: f64, u1: f64, v0: f64, v1: f64, joins: [Option<usize>; 4]) -> FlatPatch {
    let (a, b, c, d) = (
        Vec2::new(u0, v0),
        Vec2::new(u1, v0),
        Vec2::new(u1, v1),
        Vec2::new(u0, v1),
    );
    patch(
        torus(),
        vec![
            segment(a, b, joins[0]),
            segment(b, c, joins[1]),
            segment(c, d, joins[2]),
            segment(d, a, joins[3]),
        ],
    )
}

/// The patch over u ∈ [0, 2.86] and v ∈ [−2.24, 2.24] laid flat from its middle: a face of a torus as a revolve over
/// 164° of a circle cut by a chord leaves it, whose flat the least strain over all maps does not reach.
fn wide_patch() -> Flattening {
    let origin = FlatOrigin {
        patch: 0,
        uv: Vec2::new(1.43, 0.0),
    };
    Flattening::new(vec![square(0.0, 2.86, -2.24, 2.24, [None; 4])], Vec::new(), origin).expect("lies flat")
}

/// E of the map `development` over u ∈ [u0, u1], v ∈ [v0, v1] of the torus, by the midpoint rule on a fine grid:
/// tr(ε²) = ((λ² − 1) / 2)² of the stretches λ, here only along the parallels.
fn energy(development: &Development, (u0, u1): (f64, f64), (v0, v1): (f64, f64)) -> f64 {
    let surface = torus();
    let (nu, nv) = (16, 256);
    let mut total = 0.0;
    for a in 0..nu {
        for b in 0..nv {
            let uv = Vec2::new(
                u0 + (u1 - u0) * (a as f64 + 0.5) / nu as f64,
                v0 + (v1 - v0) * (b as f64 + 0.5) / nv as f64,
            );
            let d = surface.derivatives(uv.x, uv.y, 1);
            let (su, sv) = (d.at(1, 0), d.at(0, 1));
            let [ju, jv] = development.jacobian(uv);
            let strain = |x: f64, y: f64| (x / y - 1.0) / 2.0;
            let e = |x: f64, y: f64| strain(x, y) * strain(x, y);
            total += (e(ju.dot(ju), su.dot(su)) + e(jv.dot(jv), sv.dot(sv))) * su.cross(sv).length();
        }
    }
    total * (u1 - u0) * (v1 - v0) / (nu * nv) as f64
}

#[test]
fn a_patch_of_a_torus_keeps_its_meridians_and_takes_the_strip_of_least_strain() {
    let flat = wide_patch();
    // Symmetric about the outer equator: a strip, its meridians parallel straight lines.
    let &Development::Strip { radius, scale, .. } = flat.development(0) else {
        panic!("a strip: {:?}", flat.development(0));
    };
    assert_eq!(scale, TUBE);
    assert_eq!(flat.turns(), Turns::None);
    // A meridian keeps its length: its image from v = −1 to 1 is straight and 2 · TUBE long.
    for u in [0.2, 1.43, 2.7] {
        let (a, b) = (flat.point(0, Vec2::new(u, -1.0)), flat.point(0, Vec2::new(u, 1.0)));
        assert!(((b - a).length() - 2.0 * TUBE).abs() < 1e-9, "{a:?} {b:?}");
        let middle = flat.point(0, Vec2::new(u, 0.0));
        assert!(middle.coincides((a + b) * 0.5, 1e-9), "straight: {middle:?}");
    }
    // The one radius of least strain: a little more or less strains more.
    let around = |r: f64| {
        let map = Development::Strip {
            radius: r,
            scale: TUBE,
            origin: Vec2::ZERO,
            closes_v: true,
        };
        energy(&map, (0.0, 2.86), (-2.24, 2.24))
    };
    assert!(
        around(radius) < around(radius * 1.01) && around(radius) < around(radius * 0.99),
        "{radius}"
    );
    // The largest change is that of the parallels at the ends of the range of v, the inner side of the tube.
    let inner = 65.0 + TUBE * pm_numerics::sin_cos(2.24).1;
    let largest = flat.largest_change().expect("strained").length;
    assert!(
        (largest - (radius / inner - 1.0)).abs() < 1e-6,
        "{largest} {radius} {inner}"
    );
}

#[test]
fn the_images_of_parallels_and_meridians_of_a_strip_are_lines() {
    let flat = wide_patch();
    let line = |o: Vec2, d: Vec2| PCurve::Line2(Line2::new(o, d));
    for pcurve in [
        line(Vec2::new(0.3, -1.0), Vec2::new(0.0, 1.0)),
        line(Vec2::new(0.3, 0.5), Vec2::new(1.0, 0.0)),
        line(Vec2::new(0.3, -1.0), Vec2::new(1.0, 1.0)),
    ] {
        let (image, ..) = flat.development(0).image(&pcurve).expect("a strip is affine");
        assert!(matches!(image, PCurve::Line2(_)), "{image:?}");
    }
}

#[test]
fn a_patch_of_a_torus_off_its_equator_lies_flat_as_the_sector_of_least_strain() {
    // The quarter from the outer equator to the top, u over one radian: a sector, whose parallels are circles.
    let origin = FlatOrigin {
        patch: 0,
        uv: Vec2::new(0.5, 0.7),
    };
    let (u, v) = ((0.0, 1.0), (0.0, FRAC_PI_2));
    let flat = Flattening::new(vec![square(u.0, u.1, v.0, v.1, [None; 4])], Vec::new(), origin).expect("lies flat");
    let &Development::Sector {
        distance,
        rate,
        scale,
        origin: at,
    } = flat.development(0)
    else {
        panic!("a sector: {:?}", flat.development(0));
    };
    // The parallels shorten toward the top, so the sector opens that way: its rate is negative.
    assert!(scale == TUBE && rate < 0.0, "{distance} {rate}");
    // Meridians keep their lengths, and a parallel has the radius of its flat circle times the rate per unit of u.
    let (low, high) = (flat.point(0, Vec2::new(0.5, 0.2)), flat.point(0, Vec2::new(0.5, 1.4)));
    assert!(((high - low).length() - 1.2 * TUBE).abs() < 1e-9);
    // The sector of least strain: a little more or less of either number strains more.
    let sector = |d: f64, r: f64| {
        let map = Development::Sector {
            distance: d,
            rate: r,
            scale,
            origin: at,
        };
        energy(&map, u, v)
    };
    let least = sector(distance, rate);
    // ρ₀ = distance · rate: the numbers of the fit moved one at a time.
    let radius = distance * rate;
    for (radius, rate) in [
        (radius * 1.01, rate),
        (radius * 0.99, rate),
        (radius, rate * 1.01),
        (radius, rate * 0.99),
    ] {
        assert!(least < sector(radius / rate, rate), "{least} at {radius}, {rate}");
    }
}

#[test]
fn a_ring_of_a_torus_goes_around_its_axis_and_a_tube_around_its_tube() {
    // A quarter of the tube all the way around the axis: R turns about a point, the copy of a point one period on.
    let ring = FlatPatch {
        surface: torus(),
        against: false,
        loops: vec![
            vec![lane(Vec2::ZERO, Vec2::X, TAU, false, None)],
            vec![lane(Vec2::new(0.0, FRAC_PI_2), Vec2::X, TAU, true, None)],
        ],
        winds: Some(0),
    };
    let origin = FlatOrigin {
        patch: 0,
        uv: Vec2::new(1.0, 0.7),
    };
    let flat = Flattening::new(vec![ring], Vec::new(), origin).expect("a ring lies flat");
    let motion = flat.turns().motion().expect("around");
    // The point a period on is the copy under R or under its inverse, the same for every point.
    let back = motion.inverse();
    for v in [0.1, 0.8, 1.4] {
        let (p, q) = (flat.point(0, Vec2::new(0.3, v)), flat.point(0, Vec2::new(0.3 + TAU, v)));
        assert!(
            motion.apply(p).coincides(q, 1e-7) || back.apply(p).coincides(q, 1e-7),
            "at v = {v}"
        );
    }
    assert!(motion.angle().abs() > 1.0, "{motion:?}");

    // A short piece of the whole tube: it goes around the tube, a strip that repeats every 2π · TUBE.
    let tube = FlatPatch {
        surface: torus(),
        against: false,
        loops: vec![
            vec![lane(Vec2::new(1.0, 0.0), Vec2::Y, TAU, false, None)],
            vec![lane(Vec2::ZERO, Vec2::Y, TAU, true, None)],
        ],
        winds: Some(1),
    };
    let origin = FlatOrigin {
        patch: 0,
        uv: Vec2::new(0.5, 0.0),
    };
    let flat = Flattening::new(vec![tube], Vec::new(), origin).expect("a tube lies flat");
    assert!(matches!(flat.development(0), Development::Strip { .. }));
    let motion = flat.turns().motion().expect("around");
    assert!(
        (motion.shift().length() - TAU * TUBE).abs() < LINEAR_RESOLUTION && motion.angle().abs() < 1e-12,
        "{motion:?}"
    );
}

/// The distances in the flat between the images of the places of the torus at `places`, each on the patch of `flat` that
/// holds it, at its parameters there.
fn distances(flat: &Flattening, places: &[(usize, Vec2)]) -> Vec<f64> {
    let images: Vec<Vec2> = places.iter().map(|&(f, uv)| flat.point(f, uv)).collect();
    images
        .iter()
        .enumerate()
        .flat_map(|(k, a)| images[k + 1..].iter().map(move |b| (*a - *b).length()))
        .collect()
}

#[test]
fn two_halves_of_a_torus_patch_lie_flat_as_the_patch_also_across_the_seam_of_the_tube() {
    // The patch v ∈ [−0.5, 0.7] as one, and as two halves joined at v = 0.2; then the same halves where the lower one
    // is given a period of v higher, as a Face across the seam of the tube would be.
    let one = Flattening::new(
        vec![square(0.0, 1.0, -0.5, 0.7, [None; 4])],
        Vec::new(),
        FlatOrigin {
            patch: 0,
            uv: Vec2::new(0.5, 0.2),
        },
    )
    .expect("lies flat");
    let expected = distances(
        &one,
        &[
            (0, Vec2::new(0.1, -0.4)),
            (0, Vec2::new(0.9, -0.4)),
            (0, Vec2::new(0.3, 0.6)),
        ],
    );
    for shift in [0.0, TAU] {
        let lower = square(0.0, 1.0, -0.5 + shift, 0.2 + shift, [None, None, Some(0), None]);
        // The two sides of the join run along its edge at one parameter, from u = 1 to 0 on the lower half, the
        // upper one backwards.
        let mut upper = square(0.0, 1.0, 0.2, 0.7, [None; 4]);
        upper.loops[0][0] = back(Vec2::new(1.0, 0.2), Vec2::new(0.0, 0.2), Some(0));
        let two = Flattening::new(
            vec![lower, upper],
            vec![FlatJoin {
                sides: [(0, 0, 2), (1, 0, 0)],
            }],
            FlatOrigin {
                patch: 1,
                uv: Vec2::new(0.5, 0.2),
            },
        )
        .expect("lies flat");
        let found = distances(
            &two,
            &[
                (0, Vec2::new(0.1, -0.4 + shift)),
                (0, Vec2::new(0.9, -0.4 + shift)),
                (1, Vec2::new(0.3, 0.6)),
            ],
        );
        for (a, b) in expected.iter().zip(&found) {
            assert!((a - b).abs() < 1e-9, "shift {shift}: {expected:?} {found:?}");
        }
    }
}

#[test]
fn patches_of_more_than_one_surface_or_of_a_sphere_have_no_flat_of_the_meridians() {
    let patches = [square(0.0, 1.0, 0.0, 1.0, [None; 4])];
    let regions: Vec<PatchRegion> = patches.iter().map(PatchRegion::new).collect();
    assert!(matches!(flats(&patches, &[], &regions), Some(Ok(_))));
    let other = patch(
        super::tests::cylinder(2.0),
        vec![
            segment(Vec2::ZERO, Vec2::X, None),
            segment(Vec2::X, Vec2::new(1.0, 1.0), None),
            segment(Vec2::new(1.0, 1.0), Vec2::Y, None),
            segment(Vec2::Y, Vec2::ZERO, None),
        ],
    );
    let both = [patches[0].clone(), other];
    let regions: Vec<PatchRegion> = both.iter().map(PatchRegion::new).collect();
    assert_eq!(
        flats(&both, &[], &regions).map(|r| r.map_err(|e: FlatteningError| e)),
        None
    );
}

#[test]
fn a_ring_of_a_torus_takes_the_sector_of_least_strain_over_its_whole_turn() {
    // The integrals over a patch that winds close its loops: the sector of the ring strains least among those near it.
    let quarter = FlatPatch {
        surface: torus(),
        against: false,
        loops: vec![
            vec![lane(Vec2::ZERO, Vec2::X, TAU, false, None)],
            vec![lane(Vec2::new(0.0, FRAC_PI_2), Vec2::X, TAU, true, None)],
        ],
        winds: Some(0),
    };
    let regions = [PatchRegion::new(&quarter)];
    let (maps, _) = flats(std::slice::from_ref(&quarter), &[], &regions)
        .expect("one torus")
        .expect("fitted");
    let &Development::Sector {
        distance,
        rate,
        scale,
        origin,
    } = &maps[0].1
    else {
        panic!("a sector: {:?}", maps[0].1);
    };
    let sector = |radius: f64, rate: f64| {
        let map = Development::Sector {
            distance: radius / rate,
            rate,
            scale,
            origin,
        };
        energy(&map, (0.0, TAU), (0.0, FRAC_PI_2))
    };
    let radius = distance * rate;
    let least = sector(radius, rate);
    for (radius, rate) in [
        (radius * 1.01, rate),
        (radius * 0.99, rate),
        (radius, rate * 1.01),
        (radius, rate * 0.99),
    ] {
        assert!(least < sector(radius, rate), "{least} at {radius}, {rate}");
    }
}

#[test]
fn a_patch_against_its_torus_takes_the_map_of_the_patch_along_it() {
    // The same region with its loop run the other way round, the patch facing against the surface: the same integrals,
    // so the same strip, mirrored in the flat.
    let along = square(0.0, 2.86, -2.24, 2.24, [None; 4]);
    let (a, b, c, d) = (
        Vec2::new(0.0, -2.24),
        Vec2::new(0.0, 2.24),
        Vec2::new(2.86, 2.24),
        Vec2::new(2.86, -2.24),
    );
    let against = FlatPatch {
        against: true,
        ..patch(
            torus(),
            vec![
                segment(a, b, None),
                segment(b, c, None),
                segment(c, d, None),
                segment(d, a, None),
            ],
        )
    };
    let map_of = |patch: &FlatPatch| {
        let regions = [PatchRegion::new(patch)];
        flats(std::slice::from_ref(patch), &[], &regions)
            .expect("one torus")
            .expect("fitted")
            .0
            .remove(0)
            .1
    };
    let (&Development::Strip { radius: r0, .. }, &Development::Strip { radius: r1, .. }) =
        (&map_of(&along), &map_of(&against))
    else {
        panic!("strips");
    };
    assert!((r0 - r1).abs() < 1e-9, "{r0} {r1}");
}

#[test]
fn the_integral_over_a_region_of_a_function_of_v_is_that_over_its_area_also_around_a_period_and_against() {
    // Over the rectangle [0, 2] × [1, 3]: the area 4 and ∫∫ v = 8, along and against. Over the band around the period
    // of a cylinder of height 1: 2π and π.
    let f = |v: f64| [1.0, v];
    let rectangle = square(0.0, 2.0, 1.0, 3.0, [None; 4]);
    let [area, moment] = PatchRegion::new(&rectangle).integral_across(f);
    assert!(
        (area - 4.0).abs() < 1e-9 && (moment - 8.0).abs() < 1e-9,
        "{area} {moment}"
    );
    let (a, b, c, d) = (
        Vec2::new(0.0, 1.0),
        Vec2::new(0.0, 3.0),
        Vec2::new(2.0, 3.0),
        Vec2::new(2.0, 1.0),
    );
    let reversed = FlatPatch {
        against: true,
        ..patch(
            torus(),
            vec![
                segment(a, b, None),
                segment(b, c, None),
                segment(c, d, None),
                segment(d, a, None),
            ],
        )
    };
    let [area, moment] = PatchRegion::new(&reversed).integral_across(f);
    assert!(
        (area - 4.0).abs() < 1e-9 && (moment - 8.0).abs() < 1e-9,
        "{area} {moment}"
    );
    let band = super::tests::band(super::tests::cylinder(2.0), 1.0);
    let [area, moment] = PatchRegion::new(&band).integral_across(f);
    assert!(
        (area - TAU).abs() < 1e-9 && (moment - TAU / 2.0).abs() < 1e-9,
        "{area} {moment}"
    );
}
