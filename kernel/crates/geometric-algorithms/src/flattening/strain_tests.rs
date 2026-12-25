//! Tests of the map of least strain: on a developable surface it is the development, with no strain; on a patch of a
//! sphere it strains less than its start, keeps the orientation and has an inverse.

use std::f64::consts::{FRAC_PI_4, TAU};

use pm_geometry::{
    Circle2, Cylinder, Development, Frame, Frame2, GridMap, PCurve, Sphere, Surface, SurfaceEval, Torus,
};
use pm_numerics::{Box2, LINEAR_RESOLUTION, Motion2, Twist2, Vec2, Vec3};

use super::FlatLane;
use super::FlatPatch;
use super::folds::folds;
use super::region::PatchRegion;
use super::strain::{Bent, Holonomy, Problem, STRAIN_RULE_POINTS, Solution, StrainError, Winding, solve};
use super::tests::{around, patch, segment};

/// The map of least strain of `surface` over the patch `region` alone, from `start`.
fn least_strain(surface: &Surface, start: &GridMap, region: &PatchRegion) -> Result<Strained, StrainError> {
    let problem = Problem {
        bent: vec![Bent {
            surface,
            region,
            mirrored: false,
            start: start.clone(),
            place: pm_numerics::Motion2::IDENTITY,
            window: None,
        }],
        rigid: Vec::new(),
        ties: Vec::new(),
        holonomy: Holonomy::Identity,
        size: Box2::from_points(start.nodes().iter().map(|n| n.point)).diagonal(),
    };
    solve(&problem).map(|Solution { maps, largest, .. }| Strained {
        map: maps.into_iter().next().expect("one map"),
        largest: largest.length,
    })
}

/// The map of least strain of one patch and its largest strain.
struct Strained {
    map: GridMap,
    largest: f64,
}

/// The box of parameters of the patches.
fn square(lo: Vec2, hi: Vec2) -> Box2 {
    Box2::new(lo, hi)
}

/// The region of the patch of `surface` over the box `b` of its parameters, its loop counterclockwise.
pub(super) fn region_of(surface: &Surface, b: Box2) -> PatchRegion {
    let (p, q, r, t) = (b.min, Vec2::new(b.max.x, b.min.y), b.max, Vec2::new(b.min.x, b.max.y));
    let lanes = vec![
        segment(p, q, None),
        segment(q, r, None),
        segment(r, t, None),
        segment(t, p, None),
    ];
    PatchRegion::new(&patch(surface.clone(), lanes))
}

/// The integrated development of `surface` over `region`, the start of the least strain.
pub(super) fn start(surface: &Surface, region: Box2) -> GridMap {
    Development::integrated(surface, region).expect("integrated")
}

#[test]
fn on_a_developable_surface_the_least_strain_is_the_development() {
    // A quarter of a cylinder of radius 3, two high: the general solve on a surface that unrolls keeps every length.
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    let cylinder = Surface::Cylinder(Cylinder::new(frame, 3.0));
    let region = square(Vec2::ZERO, Vec2::new(FRAC_PI_4, 2.0));
    let integrated = start(&cylinder, region);
    let strained = least_strain(&cylinder, &integrated, &region_of(&cylinder, region)).expect("solved");
    assert!(strained.largest < 1e-7, "{}", strained.largest);
    // Lengths along u and v are those on the cylinder: the closed form up to a rigid motion, here none.
    for &(u, v) in &[(0.1, 0.3), (0.7, 1.9), (0.4, 1.0)] {
        let a = strained.map.point(Vec2::new(u, v));
        let b = strained.map.point(Vec2::new(0.0, 0.0));
        let closed = Development::cylinder(3.0);
        let expected = (closed.point(Vec2::new(u, v)) - closed.point(Vec2::ZERO)).length();
        assert!(
            ((a - b).length() - expected).abs() < 10.0 * LINEAR_RESOLUTION,
            "at {u}, {v}"
        );
    }
}

/// A patch of the sphere of radius 10 around the equator, a quarter radian each way.
pub(super) fn sphere_patch() -> (Surface, Box2) {
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    (
        Surface::Sphere(Sphere::new(frame, 10.0)),
        square(Vec2::new(0.0, -0.25), Vec2::new(0.5, 0.25)),
    )
}

/// The energy of the strain of `map` over `region` of `surface`, by the rule of the solve on a fine grid of points.
fn energy_of(surface: &Surface, map: &Development, region: Box2) -> f64 {
    let n = 8 * STRAIN_RULE_POINTS;
    let mut total = 0.0;
    for a in 0..n {
        for b in 0..n {
            let uv = Vec2::new(
                region.min.x + (region.max.x - region.min.x) * (a as f64 + 0.5) / n as f64,
                region.min.y + (region.max.y - region.min.y) * (b as f64 + 0.5) / n as f64,
            );
            let d = surface.derivatives(uv.x, uv.y, 1);
            let (su, sv) = (d.at(1, 0), d.at(0, 1));
            let g = [[su.dot(su), su.dot(sv)], [su.dot(sv), sv.dot(sv)]];
            let [ju, jv] = map.jacobian(uv);
            let c = [[ju.dot(ju), ju.dot(jv)], [ju.dot(jv), jv.dot(jv)]];
            // ε = (g⁻¹ C − I) / 2; tr(ε²) from the entries.
            let det = g[0][0] * g[1][1] - g[0][1] * g[1][0];
            let inv = [[g[1][1] / det, -g[0][1] / det], [-g[1][0] / det, g[0][0] / det]];
            let mut e = [[0.0; 2]; 2];
            for i in 0..2 {
                for j in 0..2 {
                    e[i][j] = (inv[i][0] * c[0][j] + inv[i][1] * c[1][j] - if i == j { 1.0 } else { 0.0 }) / 2.0;
                }
            }
            let trace = e[0][0] * e[0][0] + 2.0 * e[0][1] * e[1][0] + e[1][1] * e[1][1];
            total += trace * pm_numerics::sqrt(det);
        }
    }
    total
}

#[test]
fn on_a_patch_of_a_sphere_the_least_strain_strains_less_than_its_start_keeps_orientation_and_inverts() {
    let (sphere, region) = sphere_patch();
    let integrated = start(&sphere, region);
    let strained = least_strain(&sphere, &integrated, &region_of(&sphere, region)).expect("solved");
    let map = Development::Strained(std::sync::Arc::new(strained.map.clone()));
    let start = Development::Strained(std::sync::Arc::new(integrated));
    let (before, after) = (energy_of(&sphere, &start, region), energy_of(&sphere, &map, region));
    assert!(after < before / 2.0, "{after} against {before}");
    // A patch of 5 by 5 on a sphere of radius 10 strains by a few tenths of a percent, not nothing.
    assert!(
        strained.largest > 1e-4 && strained.largest < 2e-2,
        "{}",
        strained.largest
    );
    for &(u, v) in &[(0.1, -0.2), (0.25, 0.0), (0.45, 0.2)] {
        let uv = Vec2::new(u, v);
        let [ju, jv] = map.jacobian(uv);
        assert!(ju.cross(jv) > 0.0, "the orientation at {uv:?}");
        let back = map.parameters(map.point(uv), Vec2::new(0.25, 0.0)).expect("inverted");
        assert!((back - uv).length() < 1e-6, "{back:?} for {uv:?}");
    }
}

#[test]
fn the_boundary_of_a_region_crosses_the_boxes_it_passes_and_clips_to_their_pieces() {
    // The square [0, 1]² of the plane seen near [−1, 3]²: a box across its side is crossed, one inside or outside is
    // not.
    let plane = Surface::Plane(pm_geometry::Plane::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
    ));
    let region = region_of(&plane, square(Vec2::ZERO, Vec2::new(1.0, 1.0)));
    let near = region.near(&square(Vec2::new(-1.0, -1.0), Vec2::new(3.0, 3.0)));
    let crossed = square(Vec2::new(0.75, 0.25), Vec2::new(1.25, 0.5));
    let (inside, outside) = (
        square(Vec2::new(0.25, 0.25), Vec2::new(0.5, 0.75)),
        square(Vec2::new(2.0, 2.0), Vec2::new(3.0, 3.0)),
    );
    assert!(near.crosses(&crossed));
    assert!(!near.crosses(&inside) && !near.crosses(&outside));
    // The piece of the square in the box across its side: half the box, its centroid in the middle of that half.
    let (area, centroid) = near.clipped(&crossed);
    assert!((area - 0.0625).abs() < 1e-15, "{area}");
    assert!(centroid.coincides(Vec2::new(0.875, 0.375), 1e-15), "{centroid:?}");
    // A box wholly inside has its whole area, one outside none.
    assert!((near.clipped(&inside).0 - 0.125).abs() < 1e-15);
    assert_eq!(near.clipped(&outside).0, 0.0);
    // Narrowed to a box within it, the view tells the boxes within that one as the wider view does, and so does a view
    // near the box alone.
    for narrowed in [
        near.near(&square(Vec2::new(0.5, 0.0), Vec2::new(1.5, 1.0))),
        region.near(&crossed),
    ] {
        assert!(narrowed.crosses(&crossed));
        let (a, c) = narrowed.clipped(&crossed);
        assert!((a - area).abs() < 1e-15 && c.coincides(centroid, 1e-15), "{a} {c:?}");
    }
    // A triangle, its loop not along the lines: the box over its corner holds the triangle of the corner.
    let (a, b, c) = (Vec2::ZERO, Vec2::new(2.0, 0.0), Vec2::new(0.0, 2.0));
    let triangle = PatchRegion::new(&patch(
        plane.clone(),
        vec![segment(a, b, None), segment(b, c, None), segment(c, a, None)],
    ));
    let corner = square(Vec2::new(0.5, 0.5), Vec2::new(1.5, 1.5));
    let (area, centroid) = triangle.near(&corner).clipped(&corner);
    // Below the line x + y = 2 within [0.5, 1.5]²: all but the triangle above it, of area 1/2.
    assert!((area - 0.5).abs() < 1e-15, "{area}");
    assert!(
        centroid.coincides(Vec2::new(5.0 / 6.0, 5.0 / 6.0), 1e-12),
        "{centroid:?}"
    );
}

#[test]
fn the_view_of_a_column_tells_the_spans_on_a_ring_and_beyond_it_as_the_region_does() {
    // The ring of a torus over v ∈ [0, π/2], its loops along the knot lines of its grid, which reaches beyond it: the
    // polygons of the view touch the sides of the spans above and below it, where their clipped area is 0 but for
    // rounding. Every span the boundary does not cross is on the patch as its middle is, and then wholly.
    let (_, region, start, _) = torus_ring();
    let (us, vs) = (start.us(), start.vs());
    let mut beyond = 0;
    for i in 0..us.len() - 1 {
        let column = region.near(&square(Vec2::new(us[i], vs[0]), Vec2::new(us[i + 1], vs[vs.len() - 1])));
        for j in 0..vs.len() - 1 {
            let span = square(Vec2::new(us[i], vs[j]), Vec2::new(us[i + 1], vs[j + 1]));
            if column.crosses(&span) {
                continue;
            }
            let on = region.holds(span.center());
            assert_eq!(column.covers(&span), on, "span ({i}, {j})");
            let full = (span.max.x - span.min.x) * (span.max.y - span.min.y);
            let (area, _) = column.clipped(&span);
            assert!(
                (area - if on { full } else { 0.0 }).abs() < 1e-12 * full,
                "span ({i}, {j}): {area}"
            );
            beyond += usize::from(!on);
        }
    }
    assert!(beyond > 0, "the grid reaches beyond the ring");
}

#[test]
fn a_region_that_winds_is_seen_near_a_box_across_the_end_of_its_period_in_its_copies() {
    // The band of a cylinder over v ∈ [0, 1], winding around u. A box across u = 2π, the end of its window, half
    // above the band: the band's copies on both sides of the end cover its lower half, which is on the patch.
    let region = PatchRegion::new(&super::tests::band(super::tests::cylinder(2.0), 1.0));
    let across = square(Vec2::new(TAU - 0.5, 0.5), Vec2::new(TAU + 0.5, 1.5));
    let wide = region.near(&square(Vec2::new(TAU - 1.0, -1.0), Vec2::new(TAU + 1.0, 2.0)));
    for near in [region.near(&across), wide.near(&across), wide.clone()] {
        assert!(near.crosses(&across));
        let (area, centroid) = near.clipped(&across);
        assert!((area - 0.5).abs() < 1e-12, "{area}");
        assert!(centroid.coincides(Vec2::new(TAU, 0.75), 1e-12), "{centroid:?}");
    }
    // A box wholly within the band, across the end as well, holds all of it; one above it nothing.
    let within = square(Vec2::new(TAU - 0.5, 0.25), Vec2::new(TAU + 0.5, 0.75));
    assert!(!wide.crosses(&within) && (wide.clipped(&within).0 - 0.5).abs() < 1e-12);
    let above = square(Vec2::new(TAU - 0.5, 1.25), Vec2::new(TAU + 0.5, 1.5));
    assert!(!wide.crosses(&above) && wide.clipped(&above).0 == 0.0);
}

#[test]
fn a_patch_whose_boundary_cuts_the_spans_strains_least_over_itself() {
    // A disc of radius 0.2 in the parameters of the sphere of radius 10, about the equator: its loop is no parameter
    // line, so the quadrature clips the spans it crosses. The map keeps orientation and the strain is small.
    let (sphere, region) = sphere_patch();
    let circle = PCurve::Circle2(Circle2::new(Frame2::new(region.center(), Vec2::X, Vec2::Y), 0.2));
    let disc = PatchRegion::new(&patch(
        sphere.clone(),
        vec![FlatLane {
            pcurve: circle,
            range: (0.0, std::f64::consts::TAU),
            backwards: false,
            join: None,
            ring: true,
        }],
    ));
    let strained = least_strain(&sphere, &start(&sphere, region), &disc).expect("solved");
    assert!(
        strained.largest > 1e-5 && strained.largest < 1e-2,
        "{}",
        strained.largest
    );
    assert!(!folds(&strained.map, &disc, &[]));
    // Its strain is that of the disc, which is less than that of the square around it.
    let square = least_strain(&sphere, &start(&sphere, region), &region_of(&sphere, region)).expect("solved");
    assert!(
        strained.largest < square.largest,
        "{} against {}",
        strained.largest,
        square.largest
    );
}

#[test]
fn a_map_that_turns_over_folds_the_patch_and_one_that_keeps_orientation_does_not() {
    // On the unit square: the identity, and the map that folds it along u = 1/2, (u, v) ↦ (u (1 − u), v), whose
    // derivative by u changes sign there.
    let plane = Surface::Plane(pm_geometry::Plane::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
    ));
    let region = region_of(&plane, square(Vec2::ZERO, Vec2::new(1.0, 1.0)));
    let lines: Vec<f64> = vec![-0.25, 0.25, 0.75, 1.25];
    let identity = pm_geometry::SplineMap::through(&lines, &lines, None, |p| p).grid_map();
    assert!(!folds(&identity, &region, &[]));
    let folded =
        pm_geometry::SplineMap::through(&lines, &lines, None, |p| Vec2::new(p.x * (1.0 - p.x), p.y)).grid_map();
    assert!(folds(&folded, &region, &[]));
}

/// The quarter of the tube of a torus (R = 20, r = 2) from its outer equator up to its top, all the way around its
/// axis: a band of double curvature, its region and its start, the development integrated over its window.
pub(super) fn torus_ring() -> (Surface, PatchRegion, GridMap, Motion2) {
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    let surface = Surface::Torus(Torus::new(frame, 20.0, 2.0));
    let (tau, quarter) = (std::f64::consts::TAU, std::f64::consts::FRAC_PI_2);
    let region = PatchRegion::new(&FlatPatch {
        surface: surface.clone(),
        against: false,
        loops: vec![
            vec![around(Vec2::ZERO, Vec2::X, false)],
            vec![around(Vec2::new(0.0, quarter), Vec2::X, true)],
        ],
        winds: Some(0),
    });
    let integrated =
        Development::integrated(&surface, Box2::new(Vec2::ZERO, Vec2::new(tau, quarter))).expect("integrated");
    let around = integrated.period().expect("over a whole period").2;
    let start = GridMap::new(
        integrated.us().to_vec(),
        integrated.vs().to_vec(),
        integrated.nodes().to_vec(),
        None,
    );
    (surface, region, start, around)
}

#[test]
fn a_ring_of_a_torus_lies_flat_turning_about_a_point_c2_across_its_window() {
    let (surface, region, start, around) = torus_ring();
    let tau = std::f64::consts::TAU;
    let twist = Twist2::of(around, start.turning(0, region.middle().y));
    let problem = Problem {
        bent: vec![Bent {
            surface: &surface,
            region: &region,
            mirrored: false,
            start: start.clone(),
            place: Motion2::IDENTITY,
            window: Some(Winding {
                axis: 0,
                start: 0.0,
                period: tau,
                twist,
            }),
        }],
        rigid: Vec::new(),
        ties: Vec::new(),
        holonomy: Holonomy::Free(twist),
        size: Box2::from_points(start.nodes().iter().map(|n| n.point)).diagonal(),
    };
    let solution = solve(&problem).expect("a ring of a torus lies flat");
    let map = &solution.maps[0];
    // Once around, the map comes back moved by R, which turns about a point.
    for v in [0.0, 0.7, 1.5] {
        let (p, q) = (map.point(Vec2::new(0.3, v)), map.point(Vec2::new(0.3 + tau, v)));
        assert!(q.coincides(solution.turn.apply(p), 1e-9), "at v = {v}");
    }
    assert!(
        solution.turn.angle().abs() > 1.0,
        "a ring of double curvature turns: {:?}",
        solution.turn
    );
    // The flat keeps its orientation and is C1 across the end of the window as everywhere.
    assert!(!folds(map, &region, &[]));
    for v in [0.2, 1.0] {
        let [ju, jv] = map.jacobian(Vec2::new(tau - 1e-9, v));
        let [ku, kv] = map.jacobian(Vec2::new(tau + 1e-9, v));
        assert!(ju.coincides(ku, 1e-6) && jv.coincides(kv, 1e-6), "at v = {v}");
    }
    // A quarter of a tube of radius 2 strains by a few percent laid flat, and changes angles by a few degrees.
    let largest = solution.largest;
    assert!(
        largest.length > 1e-3 && largest.length < 0.1,
        "largest strain {largest:?}"
    );
    assert!(
        largest.angle > 0.0 && largest.angle < 0.2,
        "largest change of an angle {largest:?}"
    );
}
