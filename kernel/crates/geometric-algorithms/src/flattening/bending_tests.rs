//! Tests of the bending of the patches into the flat: every shape lies on the surfaces at the stage 0 and in the
//! tangent plane at the origin as the flat at the stage 1, keeps the lengths in between, holds the patches together
//! along their joins and carries the main turn onto the next by R_s.

use std::f64::consts::{FRAC_PI_2, PI};

use pm_geometry::{Cylinder, Frame, PCurveEval, Surface, SurfaceEval};
use pm_numerics::{Mat3, Transform, Vec2, Vec3, part_bounds};

use super::tests::{band, cone_band, cylinder, cylinder_band, extrusion_and_plane, stadium, strip};
use super::*;

/// The stages the tests look at, the ends included.
const STAGES: [f64; 6] = [0.0, 0.1, 0.35, 0.5, 0.9, 1.0];

/// How near two points of space lie that the closed forms place at one point: far below the resolution.
const SAME_POINT: f64 = 1e-9;

/// The tangent frame of the flat at the origin: the point, S_u there made unit, and the normal out of the patch.
fn origin_frame(flat: &Flattening) -> (Vec3, Vec3, Vec3) {
    let origin = flat.origin();
    let patch = &flat.patches()[origin.patch];
    let d = patch.surface.derivatives(origin.uv.x, origin.uv.y, 1);
    let normal = patch.surface.normal(origin.uv.x, origin.uv.y);
    let out = if patch.against { -normal } else { normal };
    (d.at(0, 0), d.at(1, 0).normalized().expect("regular"), out)
}

/// The point of the flat `p` laid into the tangent plane at the origin: x along S_u there, y the normal out of the
/// patch crossed with x.
fn laid_into_tangent_plane(flat: &Flattening, p: Vec2) -> Vec3 {
    let (o, x, z) = origin_frame(flat);
    o + x * p.x + z.cross(x) * p.y
}

/// Parameters spread over the box of the loops of every patch, a grid of `n` × `n` per patch.
fn samples(flat: &Flattening, n: usize) -> Vec<(usize, Vec2)> {
    (0..flat.patches().len())
        .flat_map(|f| {
            let bounds = flat.regions[f].bounds();
            part_bounds(bounds.min.x, bounds.max.x, n)
                .flat_map(move |u| part_bounds(bounds.min.y, bounds.max.y, n).map(move |v| (f, Vec2::new(u, v))))
        })
        .collect()
}

/// The length of the image of the segment from `a` to `b` of the parameters of patch `f` under `map`, in `n` parts.
fn image_length(map: impl Fn(Vec2) -> Vec3, a: Vec2, b: Vec2, n: usize) -> f64 {
    let points: Vec<Vec3> = part_bounds(0.0, 1.0, n).map(|t| map(a + (b - a) * t)).collect();
    points.windows(2).map(|w| w[0].dist(w[1])).sum()
}

/// Checks what every bending must hold (module doc) on the flattening `flat`.
fn check_bending(flat: &Flattening) {
    let bending = flat.bending().expect("the patches have developments in closed form");
    let points = samples(flat, 5);
    let start = bending.at(0.0);
    let end = bending.at(1.0);
    let (_, _, up) = origin_frame(flat);
    for &(f, uv) in &points {
        let patch = &flat.patches()[f];
        let on = patch.surface.eval(uv.x, uv.y);
        assert!(start.point(f, uv).dist(on) < SAME_POINT, "stage 0, patch {f} at {uv:?}");
        let normal = patch.surface.normal(uv.x, uv.y);
        let out = if patch.against { -normal } else { normal };
        assert!(
            start.normal(f, uv).dist(out) < SAME_POINT,
            "stage 0, normal of patch {f} at {uv:?}"
        );
        let laid = laid_into_tangent_plane(flat, flat.point(f, uv));
        assert!(end.point(f, uv).dist(laid) < 1e-7, "stage 1, patch {f} at {uv:?}");
        assert!(
            end.normal(f, uv).dist(up) < 1e-7,
            "stage 1, normal of patch {f} at {uv:?}"
        );
    }
    for &stage in &STAGES {
        let bent = bending.at(stage);
        // Lengths are kept: a segment of the parameters has as long an image bent as on its surface.
        for f in 0..flat.patches().len() {
            let bounds = flat.regions[f].bounds();
            let (a, b) = (bounds.min, bounds.max);
            let surface = &flat.patches()[f].surface;
            let on_surface = image_length(|uv| surface.eval(uv.x, uv.y), a, b, 2000);
            let on_bent = image_length(|uv| bent.point(f, uv), a, b, 2000);
            assert!(
                (on_bent - on_surface).abs() < 1e-6 * on_surface,
                "stage {stage}, patch {f}: {on_bent}"
            );
        }
        // The patches stay joined along every join inside the main turn.
        for (j, join) in flat.joins().iter().enumerate() {
            if flat.join_turns[j] != 0 {
                continue;
            }
            for t in part_bounds(0.0, 1.0, 4) {
                let [a, b] = [0, 1].map(|k| {
                    let (p, l, i) = join.sides[k];
                    let lane = &flat.patches()[p].loops[l][i];
                    bent.point(p, lane.pcurve.eval(lane.range.0 + (lane.range.1 - lane.range.0) * t))
                });
                assert!(a.dist(b) < 1e-7, "stage {stage}, join {j} at {t}: {a:?} against {b:?}");
            }
        }
    }
}

/// The 3D image of a motion R of the flat laid into the tangent plane at the origin.
fn laid_motion(flat: &Flattening, r: Motion2) -> Transform {
    let (o, x, z) = origin_frame(flat);
    let y = z.cross(x);
    let image = |p: Vec2| o + x * p.x + y * p.y;
    let (a, b) = (
        image(r.apply(Vec2::ZERO)),
        image(r.apply(Vec2::X)) - image(r.apply(Vec2::ZERO)),
    );
    let c = image(r.apply(Vec2::Y)) - image(r.apply(Vec2::ZERO));
    let laid = Transform::new(Mat3::from_columns(b, c, z), a);
    let world = Transform::new(Mat3::from_columns(x, y, z), o);
    world.inverse().then(&laid)
}

/// Checks R_s on a flattening that goes around: the identity at stage 0, R laid into the tangent plane at stage 1, and
/// in between the motion that takes the bent points of the main turn at `from` onto the bent points at `to` of the
/// same points one turn on.
fn check_turns(flat: &Flattening, from_to: &[(usize, Vec2, usize, Vec2)]) {
    let bending = flat.bending().expect("closed forms");
    let r = flat.turns().motion().expect("the flat goes around");
    let probe = [Vec3::ZERO, Vec3::X * 3.0, Vec3::new(1.0, -2.0, 5.0)];
    let start = bending.at(0.0).next_turn().expect("a next turn");
    for p in probe {
        assert!(start.apply_point(p).dist(p) < 1e-9, "R_0 moves {p:?}");
    }
    let end = bending.at(1.0).next_turn().expect("a next turn");
    let laid = laid_motion(flat, r);
    for p in probe {
        assert!(end.apply_point(p).dist(laid.apply_point(p)) < 1e-7, "R_1 at {p:?}");
    }
    for &stage in &STAGES {
        let bent = bending.at(stage);
        let next = bent.next_turn().expect("a next turn");
        for &(f, a, g, b) in from_to {
            let moved = next.apply_point(bent.point(f, a));
            assert!(
                moved.dist(bent.point(g, b)) < 1e-7,
                "stage {stage}: {a:?} on {f} to {b:?} on {g}"
            );
        }
    }
}

#[test]
fn a_plane_a_fillet_and_a_plane_bend_into_the_flat_joined_and_true() {
    let flat = strip();
    check_bending(&flat);
    assert!(flat.bending().expect("closed forms").at(0.5).next_turn().is_none());
}

#[test]
fn a_band_around_a_cylinder_opens_into_its_turns() {
    for origin_u in [0.5, 3.0, -2.0] {
        let flat = cylinder_band(origin_u);
        check_bending(&flat);
        // One period on along u is the same point one turn on.
        let pairs: Vec<_> = [0.2, 1.7, 4.0]
            .iter()
            .map(|&u| (0, Vec2::new(u, 1.5), 0, Vec2::new(u + TAU, 1.5)))
            .collect();
        check_turns(&flat, &pairs);
    }
}

#[test]
fn a_band_around_a_cone_opens_about_its_apex() {
    for seam in [0.0, 2.0] {
        let flat = cone_band(seam);
        check_bending(&flat);
        let pairs: Vec<_> = [0.3, 2.5]
            .iter()
            .map(|&u| (0, Vec2::new(u, 0.7), 0, Vec2::new(u + TAU, 0.7)))
            .collect();
        check_turns(&flat, &pairs);
    }
}

#[test]
fn a_ring_of_planes_and_half_cylinders_opens_at_the_join_where_the_main_turn_ends() {
    let flat = stadium();
    check_bending(&flat);
    let (j, _) = flat
        .joins()
        .iter()
        .enumerate()
        .find(|&(j, _)| flat.join_turns[j] != 0)
        .expect("a join where the main turn ends");
    let join = flat.joins()[j];
    let lane = |k: usize, t: f64| {
        let (p, l, i) = join.sides[k];
        let lane = &flat.patches()[p].loops[l][i];
        (p, lane.pcurve.eval(lane.range.0 + (lane.range.1 - lane.range.0) * t))
    };
    // The second side moved by R^k lies on the first.
    let k = flat.join_turns[j];
    let pairs: Vec<_> = [0.1, 0.6]
        .iter()
        .map(|&t| {
            let ((f, a), (g, b)) = (lane(1, t), lane(0, t));
            if k > 0 { (f, a, g, b) } else { (g, b, f, a) }
        })
        .collect();
    check_turns(&flat, &pairs);
}

#[test]
fn a_patch_against_its_surface_bends_with_its_normal_out_of_it() {
    // The inside of a tube: the band of a cylinder seen from its axis.
    let mut inside = band(cylinder(2.0), 3.0);
    inside.against = true;
    inside.loops = inside
        .loops
        .iter()
        .map(|lanes| {
            lanes
                .iter()
                .map(|lane| FlatLane {
                    backwards: !lane.backwards,
                    ..lane.clone()
                })
                .collect()
        })
        .collect();
    let flat = Flattening::new(
        vec![inside],
        Vec::new(),
        FlatOrigin {
            patch: 0,
            uv: Vec2::new(1.0, 1.0),
        },
    )
    .expect("a flattening");
    check_bending(&flat);
}

#[test]
fn a_half_cylinder_bends_through_cylinders_of_growing_radius_about_its_pinned_ruling() {
    // A half cylinder of radius 2 about z from the angle −π/2 to π/2, the origin on the ruling at the angle 0.
    let surface = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        2.0,
    ));
    let flat = Flattening::new(
        vec![super::tests::quad(surface, -FRAC_PI_2, FRAC_PI_2, 1.0, [None; 4])],
        Vec::new(),
        FlatOrigin {
            patch: 0,
            uv: Vec2::new(0.0, 0.5),
        },
    )
    .expect("a flattening");
    check_bending(&flat);
    // Halfway the radius is 4, about the axis x = −2: the end at the angle π/2 has turned by π/4 about it.
    let bending = flat.bending().expect("closed forms");
    let end = bending.at(0.5).point(0, Vec2::new(FRAC_PI_2, 0.0));
    let (s, c) = pm_numerics::sin_cos(PI / 4.0);
    let expected = Vec3::new(-2.0 + 4.0 * c, 4.0 * s, 0.0);
    assert!(end.dist(expected) < SAME_POINT, "{end:?} against {expected:?}");
}

#[test]
fn a_computed_development_has_no_bending() {
    assert!(extrusion_and_plane().bending().is_none());
}
