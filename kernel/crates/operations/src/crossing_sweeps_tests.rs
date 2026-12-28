//! Tests of the boolean on sweeps along a helix that cross their mirror images: a profile in a plane through the axis
//! of the helix, swept and mirrored in a plane through the axis, meets its image where the helix crosses the mirror,
//! every half turn. Mirrored in the plane of the profile, the ends of both lie on each other after whole and half
//! turns. The union loses the volume both share at every crossing; the volumes are those the earlier application
//! gives the same part.

use std::f64::consts::TAU;
use std::sync::Arc;

use pm_geometry::{ChainPiece, Circle, Curve, CurveChain, Frame, Surface, SurfaceCurve};
use pm_naming::Token;
use pm_numerics::{Transform, Vec3};
use pm_topology::{BodyId, Direction, World};

use crate::boolean_tests::run;
use crate::prelude::*;
use crate::sweep_tests::{assert_volume, by_cell, checked, polygon};
use crate::tests::{circle, name, sheet};
use crate::{BoolOp, ProfileLoop, SweepOrientation, SweepPath};

/// The radius of the helix of the tests, in mm.
const RADIUS: f64 = 10.0;

/// The rise of the helix per turn, in mm: the tangent of the helix leans by 21.7° against the plane across its axis,
/// as in the coils of the earlier application.
const PITCH: f64 = 25.0;

/// The radius of the round wire, in mm: well below half the pitch, so that the turns of one sweep stay apart.
const WIRE: f64 = 2.0;

/// The helix about the x axis from (0, [`RADIUS`], 0), right-handed, rising [`PITCH`] per turn over `turns` turns, as
/// a path of one segment about its axis.
fn helix(turns: f64) -> SweepPath {
    let frame = Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("not parallel");
    let helix = SurfaceCurve::helix(&frame, RADIUS, PITCH * turns, turns, false, 0.0);
    SweepPath {
        chain: CurveChain::new(
            vec![ChainPiece::new(Curve::Surface(Arc::new(helix)), 0.0, 1.0, false)],
            false,
        ),
        directions: vec![Some(Vec3::X)],
        twist: 0.0,
        orientation: SweepOrientation::FollowsPath,
    }
}

/// Sweeps `profile`, which lies in the ground plane through the axis of the helix, along the helix of `turns` turns
/// and copies the sweep mirrored in the plane through the axis with the normal `mirror`: the sweep and its image.
fn with_image(world: &mut World, profile: ProfileLoop, turns: f64, mirror: Vec3) -> (BodyId, BodyId) {
    let sheet = sheet(world, &[profile]);
    let solid = world
        .sweep(sheet, &helix(turns), name(Token::Body, 2), by_cell)
        .expect("a sweep whose turns stay apart");
    world.remove_body(sheet);
    let image = world.copy_body(solid);
    world
        .transform_body(image, &Transform::from_reflection(Vec3::ZERO, mirror))
        .expect("a mirror image");
    (solid, image)
}

/// The round wire about the start of the helix, starting at its point farthest from the axis: its start and its
/// middle are the places where the side of the sweep stands at a right angle on the plane of the profile, where the
/// sweep and its image touch along the ring at their ends.
fn wire() -> ProfileLoop {
    let centre = Vec3::new(0.0, RADIUS, 0.0);
    let mut ring = circle(centre, WIRE, Direction::Along);
    ring.segments[0].curve = Curve::Circle(Circle::new(
        Frame::new(centre, Vec3::Z, Vec3::Y).expect("not parallel"),
        WIRE,
    ));
    ring
}

#[test]
fn a_round_wire_united_with_its_mirror_image_loses_what_they_share_at_every_crossing() {
    // After one and after one and a half turns both ends of the wire and its image lie on each other, after 1.3 turns
    // only the starts. The crossings at every half turn share the same volume.
    for (turns, volume) in [
        (1.0, 1525.5201894725612),
        (1.5, 2261.4720269670192),
        (1.3, 1945.6446860773299),
    ] {
        let mut world = World::new();
        let (wire, image) = with_image(&mut world, wire(), turns, Vec3::Z);
        run(&mut world, wire, &[image], BoolOp::Unite, &[volume]);
    }
}

/// The rectangle 4 wide along the axis from 8 to 12 off it, about the start of the helix: its sides along the axis
/// sweep the cylinders of radius 8 and 12, the sides across it two helicoids.
fn band() -> ProfileLoop {
    polygon(&[
        Vec3::new(-2.0, 8.0, 0.0),
        Vec3::new(2.0, 8.0, 0.0),
        Vec3::new(2.0, 12.0, 0.0),
        Vec3::new(-2.0, 12.0, 0.0),
    ])
}

#[test]
fn a_band_along_a_helix_has_the_volume_of_its_screw_and_cylinders_where_it_runs_along_the_axis() {
    for turns in [1.0, 1.3, 2.0] {
        let mut world = World::new();
        let profile = sheet(&mut world, &[band()]);
        let solid = world
            .sweep(profile, &helix(turns), name(Token::Body, 2), by_cell)
            .expect("a band whose turns stay apart");
        let cylinders: Vec<f64> = world
            .body(solid)
            .faces()
            .filter_map(|f| match f.surface() {
                Surface::Cylinder(c) => Some(c.radius()),
                _ => None,
            })
            .collect();
        assert_eq!(cylinders.len(), 2, "{turns} turns: {cylinders:?}");
        let (volume, faces) = checked(&mut world, profile, solid);
        // The screw moves the rectangle of area 16 across its plane at the speed of its centroid, 10 off the axis.
        assert_volume(volume, 16.0 * RADIUS * TAU * turns);
        assert_eq!(faces, 4 + 2, "four sides and two caps");
    }
}

#[test]
fn a_band_united_with_its_mirror_image_loses_what_they_share_at_every_crossing() {
    // The band and its image lie on each other on the cylinders where they cross.
    for (turns, volume) in [(1.0, 1930.1945263654839), (1.3, 2452.955543922906)] {
        let mut world = World::new();
        let (band, image) = with_image(&mut world, band(), turns, Vec3::Z);
        let cylinders = world
            .body(band)
            .faces()
            .filter(|f| matches!(f.surface(), Surface::Cylinder(_)))
            .count();
        assert_eq!(cylinders, 2, "the sides along the axis are cylinders");
        run(&mut world, band, &[image], BoolOp::Unite, &[volume]);
    }
}

#[test]
fn sweeps_united_with_their_images_across_the_axis_lose_what_they_share_at_every_crossing() {
    // Mirrored in the plane through the axis across the profile, the images start apart from the sweeps and cross them
    // every half turn from a quarter turn on; the sides of the bands lie on each other there as above.
    let cases = [(wire(), 1.5, 2207.8555122665516), (band(), 1.0, 1849.7697544334587)];
    for (profile, turns, volume) in cases {
        let mut world = World::new();
        let (sweep, image) = with_image(&mut world, profile, turns, Vec3::Y);
        run(&mut world, sweep, &[image], BoolOp::Unite, &[volume]);
    }
}
