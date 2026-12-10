//! Tests of the feet of followers: the starts every target offers, the nearest and the places as near, the follow
//! across the joints of chains of curves and the rims of chains of faces, and the feet of lines.

use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI, TAU};

use pm_geometry::{ChainPiece, Circle, Curve, CurveChain, Cylinder, Ellipse, Frame, Sphere, Surface, SurfaceEval};
use pm_numerics::{Box2, Vec2, Vec3, cos, sin};

use crate::foot::{ChainFace, ChainFoot, FaceChain, FaceFoot, Follower, FootFailure, Place, Target, starts};
use crate::rows_tests::l_chain;

/// The lever of the tests, in mm.
const LEVER: f64 = 10.0;

/// The place on a chain of curves.
fn on_curve(piece: usize, t: f64) -> Place {
    Place::Curve { piece, t }
}

/// The places the point `p` starts from on the chain of curves `chain`; the failure instead.
fn curve_starts(chain: &CurveChain, p: Vec3) -> Result<Vec<Place>, FootFailure> {
    starts(Target::Curves(chain), Follower::Point(p), LEVER).found
}

/// The frame of the tests: the coordinates themselves.
fn frame() -> Frame {
    Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")
}

/// A chain of the faces of `surface` over each box of `regions`, facing along its normal.
fn faces(surface: Surface, regions: &[Box2]) -> FaceChain {
    FaceChain::new(
        regions
            .iter()
            .map(|&region| ChainFace {
                surface: surface.clone(),
                region,
                facing: 1.0,
            })
            .collect(),
    )
}

/// The sphere of radius 4 about the origin as one face, its poles cut off.
fn sphere() -> FaceChain {
    faces(
        Surface::Sphere(Sphere::new(frame(), 4.0)),
        &[Box2::new(Vec2::new(0.0, -1.2), Vec2::new(TAU, 1.2))],
    )
}

/// The cylinder of radius 2 about the z axis from z = −5 to 5, as two half faces: u in [0, π] and in [π, 2π].
fn split_cylinder() -> FaceChain {
    faces(
        Surface::Cylinder(Cylinder::new(frame(), 2.0)),
        &[
            Box2::new(Vec2::new(0.0, -5.0), Vec2::new(PI, 5.0)),
            Box2::new(Vec2::new(PI, -5.0), Vec2::new(TAU, 5.0)),
        ],
    )
}

/// The point of the foot at `place` on `chain`.
fn point_of(chain: &FaceChain, place: Place) -> Vec3 {
    let Place::Face { face, uv, .. } = place else {
        unreachable!("a place on faces")
    };
    chain.faces()[face].surface.eval(uv.x, uv.y)
}

/// A foot on the face `face` at (u, v) with the follower's point at `t`.
fn foot_at(face: usize, u: f64, v: f64, t: f64) -> FaceFoot {
    FaceFoot {
        face,
        uv: Vec2::new(u, v),
        t,
        lost: false,
        rim: false,
    }
}

#[test]
fn a_foot_on_a_chain_of_curves_follows_its_point_across_joints_and_stops_at_an_open_end() {
    let open = l_chain(false);
    let mut foot = ChainFoot::new(&open, (0, 2.0));
    assert_eq!((foot.total(), foot.lost), (10.0, false));
    let at = |foot: &ChainFoot, piece: usize, t: f64| foot.piece == piece && (foot.t - t).abs() < 1e-12;
    foot.follow(&open, Vec3::new(5.4, 3.0, 0.2));
    assert!(at(&foot, 1, 3.0), "across the joint onto the second side: {foot:?}");
    assert!((foot.length(&open).expect("a line has a length") - 8.0).abs() < 1e-12);
    foot.follow(&open, Vec3::new(5.0, 9.0, 0.0));
    assert!(at(&foot, 1, 5.0), "the open end holds the foot: {foot:?}");
    // The foot is followed locally: back across the joint, then to the start, which holds it too.
    foot.follow(&open, Vec3::new(3.0, -1.0, 0.0));
    assert!(at(&foot, 0, 3.0), "back across the joint: {foot:?}");
    foot.follow(&open, Vec3::new(-2.0, 0.5, 0.0));
    assert!(at(&foot, 0, 0.0), "the start holds the foot: {foot:?}");
    // A closed path continues from its last piece onto its first.
    let closed = l_chain(true);
    let mut foot = ChainFoot::new(&closed, (3, 1.0));
    foot.follow(&closed, Vec3::new(2.0, -0.5, 0.0));
    assert!(at(&foot, 0, 2.0), "from the last side onto the first: {foot:?}");
    assert!((foot.length(&closed).expect("a line has a length") - 2.0).abs() < 1e-12);
}

#[test]
fn a_foot_starts_at_each_place_nearest_its_point_and_nowhere_at_a_centre() {
    let open = l_chain(false);
    // One place nearest; the joint, the end of one piece and the start of the next, is one place.
    assert_eq!(
        curve_starts(&open, Vec3::new(2.0, -1.0, 0.0)),
        Ok(vec![on_curve(0, 2.0)])
    );
    assert_eq!(
        curve_starts(&open, Vec3::new(6.0, -1.0, 0.0)),
        Ok(vec![on_curve(0, 5.0)])
    );
    // As far from both sides of the square: two starts.
    let closed = l_chain(true);
    assert_eq!(
        curve_starts(&closed, Vec3::new(2.5, 1.0, 0.0)),
        Ok(vec![on_curve(0, 2.5)]),
        "nearer the first side"
    );
    assert_eq!(
        curve_starts(&closed, Vec3::new(1.0, 2.5, 0.0)),
        Ok(vec![on_curve(3, 2.5)]),
        "nearer the last side"
    );
    let centre = Vec3::new(2.5, 2.5, 3.0);
    assert_eq!(
        curve_starts(&closed, centre),
        Ok(vec![
            on_curve(0, 2.5),
            on_curve(1, 2.5),
            on_curve(2, 2.5),
            on_curve(3, 2.5)
        ]),
        "the centre of a square: every side"
    );
    assert_eq!(
        starts(Target::Curves(&closed), Follower::Point(centre), LEVER).nearest,
        on_curve(0, 2.5),
        "the first of equal"
    );
    // At the centre of a circle every place is as near: no start.
    let circle = CurveChain::new(
        vec![ChainPiece::new(
            Curve::Circle(Circle::new(frame(), 3.0)),
            0.0,
            TAU,
            false,
        )],
        true,
    );
    assert_eq!(
        curve_starts(&circle, Vec3::new(0.0, 0.0, 2.0)),
        Err(FootFailure::Ambiguous)
    );
    let off = curve_starts(&circle, Vec3::new(1.0, 1.0, 2.0)).expect("an isolated start off the centre");
    assert!(
        matches!(off[..], [Place::Curve { piece: 0, t }] if (t - FRAC_PI_4).abs() < 1e-9),
        "{off:?}"
    );
}

#[test]
fn a_piece_offers_every_local_minimum_so_that_both_nearest_places_of_one_piece_start() {
    // A free curve is the chain of its one piece. Seen from above its centre, an ellipse is nearest at both ends of
    // its minor axis, on the same piece: two starts, where the nearest place of each piece alone would give one.
    let ellipse = CurveChain::new(
        vec![ChainPiece::new(
            Curve::Ellipse(Ellipse::new(frame(), 3.0, 1.0)),
            0.0,
            TAU,
            false,
        )],
        true,
    );
    let found = curve_starts(&ellipse, Vec3::new(0.0, 0.0, 0.5)).expect("isolated starts");
    let mut ts: Vec<f64> = found
        .iter()
        .map(|place| match place {
            Place::Curve { t, .. } => *t,
            Place::Face { .. } => unreachable!("a place on curves"),
        })
        .collect();
    ts.sort_by(f64::total_cmp);
    assert_eq!(ts.len(), 2, "{found:?}");
    assert!(
        (ts[0] - FRAC_PI_2).abs() < 1e-9 && (ts[1] - 3.0 * FRAC_PI_2).abs() < 1e-9,
        "{ts:?}"
    );
    // A little nearer one end: that end alone.
    let one = curve_starts(&ellipse, Vec3::new(0.0, 0.01, 0.5)).expect("an isolated start");
    assert!(
        matches!(one[..], [Place::Curve { t, .. }] if (t - FRAC_PI_2).abs() < 1e-9),
        "{one:?}"
    );
}

#[test]
fn a_point_starts_at_its_nearest_place_of_the_faces_and_nowhere_at_a_centre_of_curvature() {
    // Outside the sphere: one start, the radial projection.
    let sphere = sphere();
    let p = Vec3::new(3.0, -4.0, 2.0);
    let found = starts(Target::Faces(&sphere), Follower::Point(p), LEVER)
        .found
        .expect("an isolated start");
    assert_eq!(found.len(), 1, "{found:?}");
    assert!(point_of(&sphere, found[0]).dist(p * (4.0 / p.length())) < 1e-9);
    // At the centre every place is as near, with another normal: no start.
    assert_eq!(
        starts(Target::Faces(&sphere), Follower::Point(Vec3::ZERO), LEVER).found,
        Err(FootFailure::Ambiguous)
    );
    // On the axis of a cylinder likewise; off it, one start on the half face it lies over.
    let cylinder = split_cylinder();
    assert_eq!(
        starts(
            Target::Faces(&cylinder),
            Follower::Point(Vec3::new(0.0, 0.0, 1.0)),
            LEVER
        )
        .found,
        Err(FootFailure::Ambiguous)
    );
    let found = starts(
        Target::Faces(&cylinder),
        Follower::Point(Vec3::new(0.0, -0.5, 1.0)),
        LEVER,
    )
    .found
    .expect("an isolated start");
    assert!(matches!(found[..], [Place::Face { face: 1, .. }]), "{found:?}");
    assert!(point_of(&cylinder, found[0]).dist(Vec3::new(0.0, -2.0, 1.0)) < 1e-9);
}

#[test]
fn a_point_followed_across_the_rim_of_a_face_continues_on_the_face_beyond() {
    let cylinder = split_cylinder();
    let mut foot = foot_at(0, 1.0, 0.0, 0.0);
    // A point moved around from over u = 1 on the first half to over u = 4 on the second, followed at each step.
    let over = |u: f64| Vec3::new(3.0 * cos(u), 3.0 * sin(u), 0.5);
    let mut contact = foot.follow(&cylinder, Follower::Point(over(1.0)), LEVER);
    for step in 1..=12 {
        contact = foot.follow(&cylinder, Follower::Point(over(1.0 + 0.25 * step as f64)), LEVER);
    }
    assert!(!foot.lost && foot.face == 1, "{foot:?}");
    assert!(
        (foot.uv.x - 4.0).abs() < 1e-9 && (foot.uv.y - 0.5).abs() < 1e-9,
        "{foot:?}"
    );
    assert!(contact.normal.dist(Vec3::new(cos(4.0), sin(4.0), 0.0)) < 1e-9);
    // A face that spans the period of its surface continues onto itself across its seam.
    let whole = faces(
        Surface::Cylinder(Cylinder::new(frame(), 2.0)),
        &[Box2::new(Vec2::new(0.0, -5.0), Vec2::new(TAU, 5.0))],
    );
    let mut foot = foot_at(0, 0.5, 0.0, 0.0);
    for step in 1..=8 {
        foot.follow(&whole, Follower::Point(over(0.5 - 0.25 * step as f64)), LEVER);
    }
    assert!(
        !foot.lost && !foot.rim && (foot.uv.x - (TAU - 1.5)).abs() < 1e-9,
        "{foot:?}"
    );
    // A face alone holds the foot on its rim.
    let half = faces(
        Surface::Cylinder(Cylinder::new(frame(), 2.0)),
        &[Box2::new(Vec2::new(0.0, -5.0), Vec2::new(PI, 5.0))],
    );
    let mut foot = foot_at(0, 1.0, 0.0, 0.0);
    for step in 1..=12 {
        foot.follow(&half, Follower::Point(over(1.0 + 0.25 * step as f64)), LEVER);
    }
    assert!(!foot.lost && foot.rim && (foot.uv.x - PI).abs() < 1e-9, "{foot:?}");
}

#[test]
fn a_line_touches_at_the_common_normal_and_along_a_ruling_at_once() {
    // A line past the sphere: the foot is where the common normal meets it, the point of the line nearest the centre
    // projected onto the sphere.
    let sphere = sphere();
    let line = Follower::Line {
        origin: Vec3::new(6.0, -3.0, 1.0),
        direction: Vec3::Y,
    };
    let found = starts(Target::Faces(&sphere), line, LEVER)
        .found
        .expect("an isolated start");
    assert_eq!(found.len(), 1, "{found:?}");
    let Place::Face { t, .. } = found[0] else {
        unreachable!("a place on faces")
    };
    let nearest = Vec3::new(6.0, 0.0, 1.0);
    assert!((t - 3.0).abs() < 1e-6, "the line's point nearest the centre, {t}");
    assert!(point_of(&sphere, found[0]).dist(nearest * (4.0 / nearest.length())) < 1e-6);
    // A line along the cylinder touches it along a ruling: its point stays where it starts, and the places along the
    // ruling are one contact.
    let cylinder = split_cylinder();
    let roller = Follower::Line {
        origin: Vec3::new(3.5, 0.5, -2.0),
        direction: Vec3::Z,
    };
    let found = starts(Target::Faces(&cylinder), roller, LEVER)
        .found
        .expect("an isolated start");
    assert_eq!(found.len(), 1, "{found:?}");
    let mut foot = foot_at(0, 0.3, 4.0, 6.0);
    let contact = foot.follow(&cylinder, roller, LEVER);
    assert!(!foot.lost && foot.t == 6.0, "the point stays: {foot:?}");
    let radial = Vec3::new(3.5, 0.5, 0.0);
    assert!((contact.point.dist(contact.at) - (radial.length() - 2.0)).abs() < 1e-9);
    // On the axis of the cylinder every place around is as near: no start.
    let axis = Follower::Line {
        origin: Vec3::ZERO,
        direction: Vec3::Z,
    };
    assert_eq!(
        starts(Target::Faces(&cylinder), axis, LEVER).found,
        Err(FootFailure::Ambiguous)
    );
}
