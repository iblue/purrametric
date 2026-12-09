//! Shapes the tests of this crate and of the crates above share, built by hand in a world.
//!
//! No part of the API of the kernel: the module exists in the tests of this crate and, with the feature
//! `test-support`, which only the dev-dependencies of the crates above enable, for their tests, so that a shape both
//! need is written once.

use std::sync::Arc;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{
    BlendSection, BlendStart, BlendSupport, BlendSurface, Circle, Curve, CurveEval, Cylinder, Frame, Law, Line, Line2,
    NormalSide, PCurve, PCurveEval, Plane, SupportSide, Surface, SurfaceCurve,
};
use pm_naming::{Name, Token};
use pm_numerics::{Vec2, Vec3, cos, sin};
use pm_topology::{BodyKind, Direction, EdgeId, Facing, LaneSpec, LoopSpec, World};

/// The name of the `n`-th object of a kind in a shape of the tests.
fn name(token: Token, n: u32) -> Name {
    Name::numbered(None, token, n)
}

/// The range of the edge parameter of the round of [`top_and_round`], in radians around its rim.
pub const ROUND_RANGE: (f64, f64) = (0.0, 2.0);

/// The point of the top of [`top_and_round`] at the radius `r` and the angle `u`.
pub fn on_top(r: f64, u: f64) -> Vec3 {
    Vec3::new(r * cos(u), r * sin(u), 3.0)
}

/// A sheet of two faces around the rim of radius 5 of a cylinder about z with its top at z = 3, over the first two
/// radians: the part of the top between the radii 2 and 4, and the round of radius 1 of the rim beside it, a blend
/// surface that is not folded. With the edge between them, on the contact curve of the round with the top (the circle
/// of radius 4 at the height 3, in the angle around the axis), and the rim of the round on its contact curve with the
/// mantle, an edge of one lane.
pub fn top_and_round(world: &mut World) -> (EdgeId, EdgeId) {
    let frame = |origin: Vec3| Frame::new(origin, Vec3::Z, Vec3::X).expect("a frame");
    let centre = Vec3::new(0.0, 0.0, 3.0);
    let plane = Plane::new(frame(centre));
    let top = Surface::Plane(plane);
    let mantle = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO), 5.0));
    let rim = Curve::Circle(Circle::new(frame(centre), 5.0));
    let (u0, u1) = ROUND_RANGE;
    let seeds = [&mantle, &top].map(|s| s.uv_of(rim.eval(u0), Vec2::ZERO).expect("an analytic support"));
    let blend = BlendSurface::new(
        BlendSupport::Surface(mantle, NormalSide::Negative),
        BlendSupport::Surface(top.clone(), NormalSide::Negative),
        Arc::new(BlendSection::circular(Law::Constant(1.0))),
        rim,
        u0,
        u1,
        BlendStart::Edge(seeds),
    )
    .expect("a cross section everywhere");
    let (round_at_top, top_at_round, _) = blend.contact_pcurves(SupportSide::Right, u0, u1).expect("fits");
    let (round_at_mantle, _, _) = blend.contact_pcurves(SupportSide::Left, u0, u1).expect("fits");
    let round = Surface::Blend(Arc::new(blend));
    let on_round = |pcurve: &PCurve| Curve::Surface(Arc::new(SurfaceCurve::new(round.clone(), pcurve.clone())));
    // The cross curve of the round at u from its contact with the top to that with the mantle: a line of constant u
    // in its parameter plane, in the distance along v.
    let cross = |u: f64| {
        let (from, to) = (round_at_top.eval(u), round_at_mantle.eval(u));
        let pcurve = PCurve::Line2(Line2::new(from, (to - from).normalized().expect("a band of a width")));
        (pcurve, (to - from).length())
    };
    let body = world.add_body(BodyKind::Sheet, name(Token::Body, 1));
    let shell = world.add_shell(body);
    let mut vertex = |p: Vec3| world.add_vertex(p, None, None);
    let [outer0, outer1] = [u0, u1].map(|u| vertex(on_top(4.0, u)));
    let [inner0, inner1] = [u0, u1].map(|u| vertex(on_top(2.0, u)));
    let [low0, low1] = [u0, u1].map(|u| vertex(on_round(&round_at_mantle).eval(u)));
    let inwards = |u: f64| Curve::Line(Line::new(on_top(4.0, u), -Vec3::new(cos(u), sin(u), 0.0)));
    let contact = world.add_edge(on_round(&round_at_top), u0, u1, Some(outer0), Some(outer1), None, None);
    let side1 = world.add_edge(inwards(u1), 0.0, 2.0, Some(outer1), Some(inner1), None, None);
    let inner = world.add_edge(
        Curve::Circle(Circle::new(frame(centre), 2.0)),
        u0,
        u1,
        Some(inner0),
        Some(inner1),
        None,
        None,
    );
    let side0 = world.add_edge(inwards(u0), 0.0, 2.0, Some(outer0), Some(inner0), None, None);
    let low = world.add_edge(on_round(&round_at_mantle), u0, u1, Some(low0), Some(low1), None, None);
    let (cross0, width0) = cross(u0);
    let (cross1, width1) = cross(u1);
    let end0 = world.add_edge(on_round(&cross0), 0.0, width0, Some(outer0), Some(low0), None, None);
    let end1 = world.add_edge(on_round(&cross1), 0.0, width1, Some(outer1), Some(low1), None, None);
    let flat = |world: &World, edge: EdgeId| {
        let e = world.edge(edge);
        e.curve().on_plane(&plane, e.t0(), e.t1()).0
    };
    let lane = |edge: EdgeId, direction: Direction, pcurve: PCurve| LaneSpec {
        edge,
        direction,
        pcurve,
    };
    // Around the part of the top counterclockwise seen from above: out along the contact curve, in along the side at
    // the end, back along the inner arc, out along the side at the start.
    let lanes = vec![
        lane(contact, Direction::Along, top_at_round),
        lane(side1, Direction::Along, flat(world, side1)),
        lane(inner, Direction::Against, flat(world, inner)),
        lane(side0, Direction::Against, flat(world, side0)),
    ];
    world.add_face(
        shell,
        top,
        Facing::Outward,
        name(Token::Face, 1),
        None,
        vec![LoopSpec { lanes }],
    );
    let lanes = vec![
        lane(contact, Direction::Against, round_at_top),
        lane(end0, Direction::Along, cross0),
        lane(low, Direction::Along, round_at_mantle),
        lane(end1, Direction::Against, cross1),
    ];
    world.add_face(
        shell,
        round,
        Facing::Outward,
        name(Token::Face, 2),
        None,
        vec![LoopSpec { lanes }],
    );
    (contact, low)
}
