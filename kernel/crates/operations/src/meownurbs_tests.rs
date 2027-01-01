//! Tests of the meowNURBS fill as an operation: a tangent cap on a tube that knits to it, a planar boundary that is a
//! planar face, a boundary off every plane from curves, an open chain closed by a line, a closed curve without a
//! period, the band between two circles one above the other, and the failures of the chains; by the thin plate the
//! ruled band between two circles and the dome on a tube; on a chosen net a patch that a light net holds exactly, what a
//! net misses, and the boundaries and nets that give none.

use std::f64::consts::TAU;
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_geometric_algorithms::{MeowFailure, NetSpace};
use pm_geometry::{
    Circle, Continuity, ContinuityTolerances, Curve, CurveEval, Frame, KnotVector, Line, NurbsCurve, Surface,
    SurfaceEval,
};
use pm_naming::{Name, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec3, cos, sin};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, CheckScope, EdgeId, World};

use crate::boolean_tests::{name_all, tube};
use crate::prelude::*;
use crate::{
    BesideEnd, BoundaryCurve, Faired, GapClosing, MeowCell, MeowError, MeowPiece, MeowSource, NetFailure, NetFill,
};

/// Names the cells of a fill after their kind.
pub(crate) fn named(cell: MeowCell<'_>) -> Name {
    match cell {
        MeowCell::Body => Name::numbered(None, Token::Body, 1),
        MeowCell::Face(_) => Name::numbered(None, Token::Face, 1),
        MeowCell::Edge(source) => {
            Name::created(Name::numbered(None, Token::Body, 1), Token::Copy, vec![source.clone()])
        }
    }
}

/// The edge of `body` whose middle lies nearest to `point`.
fn edge_near(world: &World, body: BodyId, point: Vec3) -> EdgeId {
    world
        .body(body)
        .edges()
        .min_by(|a, b| a.middle().dist(point).total_cmp(&b.middle().dist(point)))
        .map(|e| e.id())
        .expect("a body has edges")
}

/// An edge of a body over the range `(t0, t1)` of its curve as a piece at `continuity`.
fn piece(edge: EdgeId, (t0, t1): (f64, f64), continuity: Continuity) -> MeowPiece {
    MeowPiece {
        source: MeowSource::Edge {
            edge,
            t0,
            t1,
            source: Name::numbered(None, Token::Line, 99),
        },
        continuity,
    }
}

/// The whole edge of `world` as a piece at `continuity`.
fn whole(world: &World, edge: EdgeId, continuity: Continuity) -> MeowPiece {
    let e = world.edge(edge);
    piece(edge, (e.t0(), e.t1()), continuity)
}

/// The line from a to b as a piece of a sketch, named by n.
pub(crate) fn line(a: Vec3, b: Vec3, n: u32) -> MeowPiece {
    let d = b - a;
    let len = d.length();
    MeowPiece {
        source: MeowSource::Curve(BoundaryCurve {
            curve: Curve::Line(Line::new(a, d * (1.0 / len))),
            t0: 0.0,
            t1: len,
            tol: LINEAR_RESOLUTION,
            source: Name::numbered(None, Token::Line, n),
        }),
        continuity: Continuity::G0,
    }
}

/// The usual tolerances of the continuity: 0.01 mm, 0.1°, 5 %, 10 %.
fn tolerances() -> ContinuityTolerances {
    ContinuityTolerances {
        gap: 0.01,
        angle: 0.1_f64.to_radians(),
        curvature: 0.05,
        rate: 0.1,
    }
}

#[test]
fn the_tangent_cap_of_a_tube_knits_to_it_tangent() {
    let mut world = World::new();
    let body = tube(&mut world, 1, 10.0, -20.0, 20.0);
    let rim = edge_near(&world, body, Vec3::new(10.0, 0.0, 0.0));
    let cap = world
        .meow_fill(&[whole(&world, rim, Continuity::G1)], &[], 0.0, named)
        .expect("a cap")
        .body;
    let sheet = world.body(cap);
    assert_eq!((sheet.kind(), sheet.faces().count()), (BodyKind::Sheet, 1));
    assert!(matches!(
        sheet.faces().next().expect("a face").surface(),
        Surface::Nurbs(_)
    ));
    let top = sheet.faces().next().expect("a face").space_box().max.z;
    assert!(top > 5.0 && top < 15.0, "the cap's top at {top}");
    let knitted = world.knit(&[body, cap], false, None).expect("the cap shares the rim");
    assert_eq!(knitted.joined.len(), 1);
    let joined = knitted.joined[0];
    let measured = world.continuity(&[joined], Continuity::G1, &tolerances(), 64);
    let measured = measured[0].as_ref().expect("measured");
    let angle = measured.max[1].expect("the angle is measured");
    assert!(angle < tolerances().angle, "the cap leaves the tube at {angle} rad");
}

#[test]
fn a_piece_of_an_edge_bounds_a_fill_as_its_curve_over_the_range_does() {
    // The upper half of the rim of a tube of radius 10, closed by its diameter: the half disc. The general case is the
    // same half circle given as a curve; the piece of the edge gives the same face, its edge on the rim's circle over
    // the range of the piece, ending where the range ends and not at the vertices of the rim.
    let mut world = World::new();
    let body = tube(&mut world, 1, 10.0, -20.0, 20.0);
    let rim = edge_near(&world, body, Vec3::new(10.0, 0.0, 0.0));
    let e = world.edge(rim);
    let (t0, t1) = (e.t0() + 0.25 * TAU, e.t0() + 0.75 * TAU);
    let circle = e.curve().clone();
    let (a, b) = (circle.eval(t1), circle.eval(t0));
    let diameter = line(a, b, 1);
    let of_edge = world
        .meow_fill(
            &[piece(rim, (t0, t1), Continuity::G0), diameter.clone()],
            &[],
            0.0,
            named,
        )
        .expect("a half disc")
        .body;
    let of_curve = world
        .meow_fill(
            &[
                MeowPiece {
                    source: MeowSource::Curve(BoundaryCurve {
                        curve: circle,
                        t0,
                        t1,
                        tol: LINEAR_RESOLUTION,
                        source: Name::numbered(None, Token::Line, 98),
                    }),
                    continuity: Continuity::G0,
                },
                diameter,
            ],
            &[],
            0.0,
            named,
        )
        .expect("a half disc")
        .body;
    let area = |body: BodyId| {
        world
            .body(body)
            .faces()
            .next()
            .expect("a face")
            .area()
            .expect("an area")
    };
    let half = 0.5 * std::f64::consts::PI * 100.0;
    assert!((area(of_edge) - half).abs() < 1e-6, "{}", area(of_edge));
    assert!((area(of_edge) - area(of_curve)).abs() < 1e-9);
    let on_rim = world
        .body(of_edge)
        .edges()
        .find(|edge| edge.curve() == world.edge(rim).curve())
        .expect("the edge on the rim's circle");
    assert_eq!((on_rim.t0(), on_rim.t1()), (t0, t1));
    let rim_vertices: Vec<Vec3> = world.edge(rim).vertices().map(|v| v.point()).collect();
    assert!(
        on_rim
            .vertices()
            .all(|v| !rim_vertices.iter().any(|&p| p.coincides(v.point(), 1e-6))),
        "the piece ends inside the rim"
    );
}

/// The planar square of side ten in the first quadrant at height five, filled in position.
fn square_sheet(world: &mut World) -> BodyId {
    let p = |x: f64, y: f64| Vec3::new(x, y, 5.0);
    let corners = [p(0.0, 0.0), p(10.0, 0.0), p(10.0, 10.0), p(0.0, 10.0)];
    let pieces: Vec<MeowPiece> = (0..4)
        .map(|k| line(corners[k], corners[(k + 1) % 4], k as u32 + 1))
        .collect();
    world.meow_fill(&pieces, &[], 0.0, named).expect("a face").body
}

#[test]
fn a_planar_boundary_held_in_position_is_a_planar_face() {
    let mut world = World::new();
    let sheet = square_sheet(&mut world);
    let face = world.body(sheet).faces().next().expect("a face");
    assert!(matches!(face.surface(), Surface::Plane(_)));
    assert_eq!(world.body(sheet).edges().count(), 4);
}

#[test]
fn a_boundary_off_every_plane_is_filled_through_its_curves() {
    // A saddle: the four sides of a square in plan, two opposite corners raised.
    let mut world = World::new();
    let corners = [
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(10.0, 0.0, 3.0),
        Vec3::new(10.0, 10.0, 0.0),
        Vec3::new(0.0, 10.0, 3.0),
    ];
    let pieces: Vec<MeowPiece> = (0..4)
        .map(|k| line(corners[k], corners[(k + 1) % 4], k as u32 + 1))
        .collect();
    let sheet = world.meow_fill(&pieces, &[], 0.0, named).expect("a fill").body;
    let face = world.body(sheet).faces().next().expect("a face");
    assert!(matches!(face.surface(), Surface::Nurbs(_)));
    assert!(
        face.largest_edge_tolerance() < 1e-3,
        "off its edges by {}",
        face.largest_edge_tolerance()
    );
}

/// The fill of `pieces` by meowNURBS without guides on a net of `degree` with one span per direction.
fn on_net(world: &mut World, pieces: &[MeowPiece], degree: [usize; 2]) -> Result<NetFill, MeowError> {
    let faired = Faired::MeowNurbs {
        guides: &[],
        strength: 0.0,
    };
    world.net_fill(pieces, faired, NetSpace { degree, spans: [1, 1] }, named)
}

/// The cubic with the control points `points` as a piece of a sketch, named by n.
fn cubic(points: [Vec3; 4], n: u32) -> MeowPiece {
    MeowPiece {
        source: MeowSource::Curve(BoundaryCurve {
            curve: Curve::Nurbs(Arc::new(NurbsCurve::bezier(points.to_vec()).expect("a cubic"))),
            t0: 0.0,
            t1: 1.0,
            tol: LINEAR_RESOLUTION,
            source: Name::numbered(None, Token::Line, n),
        }),
        continuity: Continuity::G0,
    }
}

#[test]
fn a_light_net_joins_two_sheets_tangent_and_keeps_its_boundary() {
    // From the edge x = 10 of the square at height 5 to the edge x = 20 of one at height 8, along cubics that leave both
    // squares tangent: the cubic swept straight across meets every condition, and the net 3 × 1 holds it exactly.
    let mut world = World::new();
    let low = square_sheet(&mut world);
    let p = |x: f64, y: f64| Vec3::new(x, y, 8.0);
    let corners = [p(20.0, 0.0), p(30.0, 0.0), p(30.0, 10.0), p(20.0, 10.0)];
    let lines: Vec<MeowPiece> = (0..4)
        .map(|k| line(corners[k], corners[(k + 1) % 4], k as u32 + 1))
        .collect();
    let high = world.meow_fill(&lines, &[], 0.0, named).expect("a face").body;
    let side = |y: f64, n| {
        let at = |x, z| Vec3::new(x, y, z);
        cubic([at(10.0, 5.0), at(13.0, 5.0), at(17.0, 8.0), at(20.0, 8.0)], n)
    };
    let (from, to) = (
        edge_near(&world, low, Vec3::new(10.0, 5.0, 5.0)),
        edge_near(&world, high, Vec3::new(20.0, 5.0, 8.0)),
    );
    let pieces = [
        side(0.0, 5),
        whole(&world, from, Continuity::G1),
        side(10.0, 6),
        whole(&world, to, Continuity::G1),
    ];
    let NetFill { body, gaps, missed } = on_net(&mut world, &pieces, [3, 1]).expect("a patch");
    assert_eq!(gaps, []);
    assert_eq!(missed, []);
    let face = world.body(body).faces().next().expect("a face");
    let Surface::Nurbs(net) = face.surface() else {
        panic!("a net")
    };
    assert_eq!(NetSpace::of(face.surface()).expect("a net").degree, [3, 1]);
    // The middle of the cubic, at height 6.5, straight across.
    let middle = net.eval(0.5, 0.5);
    assert!(middle.dist(Vec3::new(15.0, 5.0, 6.5)) < 1e-6, "{middle:?}");
    // The finest tolerance an Edge has: the net leaves none of its sides.
    assert_eq!(face.largest_edge_tolerance(), LINEAR_RESOLUTION);
    // The Edges keep the curves they were made of.
    let kept = world
        .body(body)
        .edges()
        .filter(|e| e.curve() == world.edge(from).curve())
        .count();
    assert_eq!(kept, 1);
}

#[test]
fn a_chosen_net_wins_over_the_light_net_the_fill_takes_by_itself() {
    // Two straight sides and two that are one curve moved: a light net passes everything.
    let mut world = World::new();
    let wave = |y: f64, n| {
        let at = |x, z| Vec3::new(x, y, z);
        cubic([at(0.0, 0.0), at(10.0, 4.0), at(20.0, 4.0), at(30.0, 0.0)], n)
    };
    let pieces = [
        wave(0.0, 1),
        line(Vec3::new(30.0, 0.0, 0.0), Vec3::new(30.0, 20.0, 0.0), 2),
        wave(20.0, 3),
        line(Vec3::new(0.0, 20.0, 0.0), Vec3::ZERO, 4),
    ];
    let space = |world: &World, body| {
        let face = world.body(body).faces().next().expect("a face");
        NetSpace::of(face.surface()).expect("a net")
    };
    let faired = Faired::MeowNurbs {
        guides: &[],
        strength: 0.0,
    };
    let by_itself = world.meow_fill(&pieces, &[], 0.0, named).expect("a fill").body;
    let light = space(&world, by_itself);
    // At most 13 control points along each direction, as no light net has more.
    assert!(
        [0, 1].iter().all(|&axis| light.degree[axis] + light.spans[axis] <= 13),
        "{light:?}"
    );
    // Finer than any light net along U, and of spans none has along V.
    let chosen = NetSpace {
        degree: [5, 3],
        spans: [12, 3],
    };
    let fill = world
        .net_fill(&pieces, faired, chosen, named)
        .expect("a fill on the net");
    assert_eq!(fill.missed, []);
    assert_eq!(space(&world, fill.body), chosen);
}

#[test]
fn a_net_too_light_for_its_boundary_fails_with_the_piece_and_leaves_nothing() {
    let mut world = World::new();
    let at = |x: f64, z: f64| Vec3::new(x, 0.0, z);
    let pieces = [
        cubic([at(0.0, 0.0), at(3.0, 6.0), at(7.0, -6.0), at(10.0, 0.0)], 1),
        line(at(10.0, 0.0), Vec3::new(10.0, 10.0, 2.0), 2),
        line(Vec3::new(10.0, 10.0, 2.0), Vec3::new(0.0, 10.0, 0.0), 3),
        line(Vec3::new(0.0, 10.0, 0.0), at(0.0, 0.0), 4),
    ];
    let bodies = world.bodies().live();
    let error = on_net(&mut world, &pieces, [1, 1]).expect_err("a line is no wave");
    let MeowError::Net(NetFailure::OffPiece { source, gap }) = error else {
        panic!("{error:?}")
    };
    assert_eq!(source, Some(Name::numbered(None, Token::Line, 1)));
    // The wave rises to about 1.7 mm off its chord.
    assert!((1.0..3.0).contains(&gap), "{gap}");
    assert_eq!(world.bodies().live(), bodies);
    assert!(on_net(&mut world, &pieces, [3, 1]).is_ok());
}

#[test]
fn a_boundary_without_four_sides_has_no_net() {
    let mut world = World::new();
    let corners = [Vec3::ZERO, Vec3::new(10.0, 0.0, 0.0), Vec3::new(4.0, 8.0, 1.0)];
    let pieces: Vec<MeowPiece> = (0..3)
        .map(|k| line(corners[k], corners[(k + 1) % 3], k as u32 + 1))
        .collect();
    let bodies = world.bodies().live();
    assert_eq!(
        on_net(&mut world, &pieces, [3, 3]),
        Err(MeowError::Net(NetFailure::NoSides))
    );
    assert_eq!(world.bodies().live(), bodies);
}

/// The half disc above the x axis, closed along its diameter.
fn half_disc(world: &mut World) -> BodyId {
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let half = MeowPiece {
        source: MeowSource::Curve(BoundaryCurve {
            curve: Curve::Circle(Circle::new(frame, 5.0)),
            t0: 0.0,
            t1: TAU / 2.0,
            tol: LINEAR_RESOLUTION,
            source: Name::numbered(None, Token::Arc, 1),
        }),
        continuity: Continuity::G0,
    };
    world.meow_fill(&[half], &[], 0.0, named).expect("a half disc").body
}

#[test]
fn an_open_chain_is_closed_by_a_line_between_its_ends() {
    let mut world = World::new();
    let sheet = half_disc(&mut world);
    assert_eq!(world.body(sheet).edges().count(), 2);
}

#[test]
fn a_gap_the_fill_closes_is_reported_with_its_length_and_the_pieces_it_parts() {
    // Three sides of a square off every plane; the fourth side is left out, so a line closes the chain from the third
    // piece to the first. The fourth side given, nothing is closed.
    let corners = [
        Vec3::ZERO,
        Vec3::new(10.0, 0.0, 2.0),
        Vec3::new(10.0, 10.0, 0.0),
        Vec3::new(0.0, 10.0, 2.0),
    ];
    let side = |k: usize| line(corners[k], corners[(k + 1) % corners.len()], k as u32 + 1);
    let whole_boundary: Vec<MeowPiece> = (0..corners.len()).map(side).collect();
    let mut world = World::new();
    let closed = world.meow_fill(&whole_boundary, &[], 0.0, named).expect("a fill");
    assert_eq!(closed.gaps, Vec::new());
    for by_thin_plate in [false, true] {
        let open = &whole_boundary[..3];
        let filled = match by_thin_plate {
            false => world.meow_fill(open, &[], 0.0, named),
            true => world.thin_plate_fill(open, named),
        }
        .expect("a fill");
        assert_eq!(filled.gaps.len(), 1);
        let gap = &filled.gaps[0];
        let mut between = gap.between.clone();
        between.sort();
        assert_eq!(between, [1, 3].map(|n| Name::numbered(None, Token::Line, n)));
        assert!((gap.length - corners[3].dist(corners[0])).abs() < LINEAR_RESOLUTION);
        assert!(
            [corners[3], corners[0]]
                .iter()
                .any(|&end| end.coincides(gap.at, LINEAR_RESOLUTION))
        );
        assert_eq!(gap.closing, GapClosing::Line);
    }
}

#[test]
fn a_gap_one_vertex_can_span_is_closed_by_a_vertex_and_a_longer_one_by_a_line() {
    // Four sides off every plane, the end of the last beside the start of the first by the gap.
    for (gap, closing) in [
        (3e-5, GapClosing::Vertex),
        (5e-4, GapClosing::Vertex),
        (0.05, GapClosing::Line),
    ] {
        let corners = [
            Vec3::ZERO,
            Vec3::new(10.0, 0.0, 2.0),
            Vec3::new(10.0, 10.0, 0.0),
            Vec3::new(0.0, 10.0, 2.0),
            Vec3::new(0.0, gap, 0.0),
        ];
        let boundary: Vec<MeowPiece> = (0..4).map(|k| line(corners[k], corners[k + 1], k as u32 + 1)).collect();
        let mut world = World::new();
        let filled = world.meow_fill(&boundary, &[], 0.0, named).expect("a fill");
        let [closed] = &filled.gaps[..] else {
            panic!("one gap of {gap}: {:?}", filled.gaps);
        };
        assert_eq!(closed.closing, closing, "a gap of {gap}");
        assert!(
            (closed.length - gap).abs() < 1e-12,
            "{} instead of {gap}",
            closed.length
        );
        let body = world.body(filled.body);
        let by_vertex = closing == GapClosing::Vertex;
        assert_eq!(body.edges().count(), if by_vertex { 4 } else { 5 });
        if by_vertex {
            // The Vertex at the gap holds both ends.
            let ends = [corners[4], corners[0]];
            assert!(
                body.vertices()
                    .any(|v| ends.iter().all(|&end| end.coincides(v.point(), v.tolerance())))
            );
        }
    }
}

/// Four sides, the end of the last beside the start of the first by `gap`: along a plane, or with corners off every one.
fn four_sides_apart_by(gap: f64, planar: bool) -> Vec<MeowPiece> {
    let lift = if planar { 0.0 } else { 2.0 };
    let corners = [
        Vec3::ZERO,
        Vec3::new(10.0, 0.0, lift),
        Vec3::new(10.0, 10.0, 0.0),
        Vec3::new(0.0, 10.0, lift),
        Vec3::new(0.0, gap, 0.0),
    ];
    (0..4).map(|k| line(corners[k], corners[k + 1], k as u32 + 1)).collect()
}

#[test]
fn a_gap_only_a_line_no_longer_than_a_thousandth_of_the_boundary_could_close_stays_open() {
    // The boundary is about 40.8 mm long, so the limit lies near 0.041 mm.
    let mut world = World::new();
    for gap in [0.002, 0.02, 0.04] {
        let boundary = four_sides_apart_by(gap, false);
        for by_thin_plate in [false, true] {
            let filled = match by_thin_plate {
                false => world.meow_fill(&boundary, &[], 0.0, named),
                true => world.thin_plate_fill(&boundary, named),
            };
            let Err(MeowError::NotClosed(open)) = filled else {
                panic!("a gap of {gap}: {filled:?}");
            };
            let mut between: Vec<Name> = open.sources().into_iter().cloned().collect();
            between.sort();
            assert_eq!(between, [1, 4].map(|n| Name::numbered(None, Token::Line, n)));
            let BesideEnd::Apart { distance, .. } = open.beside else {
                panic!("{open:?}");
            };
            assert!((distance - gap).abs() < 1e-12, "{distance} instead of {gap}");
            assert!(
                [Vec3::ZERO, Vec3::Y * gap]
                    .iter()
                    .any(|&end| end.coincides(open.at, LINEAR_RESOLUTION))
            );
        }
        assert_eq!(world.bodies().live(), 0, "nothing is left behind");
    }
}

#[test]
fn a_planar_boundary_keeps_the_line_of_a_gap_a_curved_fill_refuses() {
    let mut world = World::new();
    let filled = world
        .meow_fill(&four_sides_apart_by(0.02, true), &[], 0.0, named)
        .expect("a planar face");
    assert_eq!(filled.gaps.len(), 1);
    assert_eq!(filled.gaps[0].closing, GapClosing::Line);
}

#[test]
fn a_short_piece_that_was_selected_is_a_side() {
    let gap = 0.02;
    let mut boundary = four_sides_apart_by(gap, false);
    boundary.push(line(Vec3::Y * gap, Vec3::ZERO, 5));
    let mut world = World::new();
    if let Err(MeowError::NotClosed(open)) = world.meow_fill(&boundary, &[], 0.0, named) {
        panic!("{open:?}");
    }
}

#[test]
fn a_planar_boundary_that_crosses_itself_over_a_gap_names_the_gap() {
    // A square whose last side runs across the first one and ends below it, 1 mm beside the corner: a line closes the
    // gap, and the contour crosses itself.
    let below = -5e-4;
    let corners = [
        Vec3::ZERO,
        Vec3::new(10.0, 0.0, 0.0),
        Vec3::new(10.0, 10.0, 0.0),
        Vec3::new(0.0, 10.0, 0.0),
    ];
    let boundary = [
        line(corners[0], corners[1], 1),
        line(corners[1], corners[2], 2),
        line(corners[2], corners[3], 3),
        line(corners[3], Vec3::new(1.0, below, 0.0), 4),
    ];
    let mut world = World::new();
    let error = world
        .meow_fill(&boundary, &[], 0.0, named)
        .expect_err("it crosses itself");
    let MeowError::OverGap(gap, MeowFailure::NoDomain) = error else {
        panic!("{error:?}");
    };
    assert_eq!(gap.closing, GapClosing::Line);
    let mut between = gap.between;
    between.sort();
    assert_eq!(between, [1, 4].map(|n| Name::numbered(None, Token::Line, n)));
    assert_eq!(world.bodies().live(), 0, "nothing is left behind");
}

#[test]
fn only_a_short_gap_closes_on_the_arc_past_the_end_of_the_diameter() {
    let mut world = World::new();
    let disc = half_disc(&mut world);
    let diameter = edge_near(&world, disc, Vec3::ZERO);
    let radius = 5.0;
    for sign in [-1.0, 1.0] {
        let start = Vec3::X * (-sign * radius);
        let top = Vec3::Y * radius;
        // The contour is about 24 mm long. Its short arc is 0.005 mm and the long one 0.1 mm.
        for (arc, follow) in [(0.005, true), (0.1, false)] {
            let angle = arc / radius;
            let end = Vec3::new(sign * cos(angle), sin(angle), 0.0) * radius;
            let mut pieces = [
                whole(&world, diameter, Continuity::G0),
                line(start, top, 1),
                line(top, end, 2),
            ];
            for _ in 0..pieces.len() {
                let filled = world.meow_fill(&pieces, &[], 0.0, named).expect("a closed contour");
                let expected = if follow { GapClosing::Rim } else { GapClosing::Line };
                assert_eq!(filled.gaps.len(), 1);
                assert_eq!(filled.gaps[0].closing, expected);
                assert!((filled.gaps[0].length - arc).abs() < LINEAR_RESOLUTION);
                let rim = world.body(filled.body);
                assert_eq!(rim.edges().count(), 4);
                let mut arcs = rim.edges().filter(|e| matches!(e.curve(), Curve::Circle(_)));
                if follow {
                    let edge = arcs.next().expect("the part of the arc up to the loose end");
                    let length = edge.curve().length(edge.t0(), edge.t1()).expect("an arc");
                    assert!((length - arc).abs() < LINEAR_RESOLUTION);
                }
                assert!(arcs.next().is_none());
                pieces.rotate_left(1);
            }
        }
    }
}

#[test]
fn three_lines_at_one_point_are_no_chain() {
    let mut world = World::new();
    let o = Vec3::ZERO;
    let pieces = [line(o, Vec3::X, 1), line(o, Vec3::Y, 2), line(o, Vec3::Z, 3)];
    assert!(matches!(
        world.meow_fill(&pieces, &[], 0.0, named),
        Err(MeowError::NotAChain(_))
    ));
}

#[test]
fn a_loose_end_on_an_edge_keeps_the_side_that_is_attached_in_either_direction() {
    let mut world = World::new();
    let sheet = square_sheet(&mut world);
    let at = |x, y| Vec3::new(x, y, 5.0);
    let edge = edge_near(&world, sheet, at(5.0, 0.0));
    // Two verticals and the lower Edge of the square. A line closes the gap below the square.
    for x in [0.0, 10.0] {
        let mut pieces = [
            line(at(x, 0.0), at(x, -2.0), 1),
            whole(&world, edge, Continuity::G0),
            line(at(3.0, -2.0), at(3.0, 0.0), 2),
        ];
        for _ in 0..pieces.len() {
            let fill = world.meow_fill(&pieces, &[], 0.0, named).expect("one rectangle").body;
            let body = world.body(fill);
            assert_eq!(body.edges().count(), 4);
            let area = body.faces().next().expect("a Face").area().expect("a planar area");
            assert!((area - 2.0 * (x - 3.0).abs()).abs() < 1e-9);
            pieces.rotate_left(1);
        }
    }
    assert_eq!(world.body(sheet).edges().count(), 4);
    assert!(world.edge(edge).middle().coincides(at(5.0, 0.0), LINEAR_RESOLUTION));
}

#[test]
fn a_gap_does_not_choose_between_cuts_or_extend_an_end() {
    let mut world = World::new();
    let sheet = square_sheet(&mut world);
    let at = |x, y| Vec3::new(x, y, 5.0);
    let edge = edge_near(&world, sheet, at(5.0, 0.0));
    let side = |x, y, id| line(at(x, -2.0), at(x, y), id);
    let rim = whole(&world, edge, Continuity::G0);
    for mut parts in [
        vec![rim.clone(), side(3.0, 0.0, 1)],
        vec![rim.clone(), side(0.0, 0.0, 1), side(3.0, -0.01, 2)],
        vec![rim, side(0.0, 0.0, 1), side(3.0, 0.0, 2), side(7.0, 0.0, 3)],
    ] {
        for _ in 0..parts.len() {
            assert!(matches!(
                world.meow_fill(&parts, &[], 0.0, named),
                Err(MeowError::NotClosed(_))
            ));
            parts.rotate_left(1);
        }
    }
}

#[test]
fn two_open_chains_do_not_close() {
    let mut world = World::new();
    let pieces = [
        line(Vec3::ZERO, Vec3::X, 1),
        line(Vec3::new(0.0, 5.0, 0.0), Vec3::new(1.0, 5.0, 0.0), 2),
    ];
    let filled = world.meow_fill(&pieces, &[], 0.0, named);
    let Err(MeowError::NotClosed(open)) = &filled else {
        panic!("a boundary that stays open, not {filled:?}")
    };
    // The first loose end, and how far the other line lies from it; the thin plate says the same.
    assert_eq!(open.at, Vec3::ZERO);
    assert!(
        matches!(&open.beside, BesideEnd::Apart { distance, .. } if (distance - 5.0).abs() < 1e-12),
        "{open:?}"
    );
    assert_eq!(world.thin_plate_fill(&pieces, named), filled);
}

#[test]
fn a_whole_ring_chosen_beside_a_curve_that_ends_on_it_closes_by_itself() {
    // Two circles above each other and two lines between them: the fill could run along halves of the circles, not
    // along the whole of them. The circles start away from the lines, or where one of them ends: there the line and
    // both ends of the circle meet, and yet nothing branches.
    let mut world = World::new();
    let radius = 5.0;
    let circle = |z: f64, start: Vec3, id: u32| {
        let frame = Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, start).expect("not parallel");
        MeowPiece {
            source: MeowSource::Curve(BoundaryCurve {
                curve: Curve::Circle(Circle::new(frame, radius)),
                t0: 0.0,
                t1: TAU,
                tol: LINEAR_RESOLUTION,
                source: Name::numbered(None, Token::Circle, id),
            }),
            continuity: Continuity::G0,
        }
    };
    let between = |x: f64, id: u32| line(Vec3::new(x, 0.0, 0.0), Vec3::new(x, 0.0, 8.0), id);
    for (start, first) in [(Vec3::Y, -radius), (Vec3::X, radius)] {
        let pieces = [
            circle(0.0, start, 1),
            circle(8.0, start, 2),
            between(-radius, 1),
            between(radius, 2),
        ];
        let filled = world.meow_fill(&pieces, &[], 0.0, named);
        let Err(MeowError::NotClosed(open)) = &filled else {
            panic!("a boundary that stays open, not {filled:?}")
        };
        assert!(open.at.coincides(Vec3::new(first, 0.0, 0.0), 1e-12), "{open:?}");
        assert_eq!(
            open.beside,
            BesideEnd::On {
                source: Name::numbered(None, Token::Circle, 1),
                closes: true
            }
        );
        assert_eq!(world.thin_plate_fill(&pieces, named), filled);
    }
}

/// The rim of a saddle as one closed cubic B-spline without a period: clamped at one point of the rim, which it
/// leaves and reaches again, over the parameters 0 to 6, through a circle of radius 5 in plan that rises and falls by
/// 1.5 twice around.
fn saddle_rim() -> Curve {
    let n = 8;
    let mut points: Vec<Vec3> = (0..n)
        .map(|k| {
            let a = TAU * k as f64 / n as f64;
            Vec3::new(5.0 * cos(a), 5.0 * sin(a), 1.5 * cos(2.0 * a))
        })
        .collect();
    points.push(points[0]);
    let knots = vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 6.0, 6.0, 6.0];
    let knots = Arc::new(KnotVector::new(3, knots, false).expect("clamped cubic knots"));
    Curve::Nurbs(Arc::new(
        NurbsCurve::new(knots, points, Vec::new()).expect("a cubic B-spline"),
    ))
}

/// A range of the saddle's rim as a piece of a sketch, named by n.
fn rim_piece(t0: f64, t1: f64, n: u32) -> MeowPiece {
    MeowPiece {
        source: MeowSource::Curve(BoundaryCurve {
            curve: saddle_rim(),
            t0,
            t1,
            tol: LINEAR_RESOLUTION,
            source: Name::numbered(None, Token::ControlPointSpline, n),
        }),
        continuity: Continuity::G0,
    }
}

#[test]
fn a_closed_curve_without_a_period_bounds_the_fill_its_halves_bound() {
    // The rim closes on itself, but its curve has no period: its curve on the fill is fitted over its whole range and
    // ends where it starts. The general case is the same rim as two halves, each fitted as an open piece.
    assert_eq!(saddle_rim().period(), None);
    let mut world = World::new();
    let whole = world
        .meow_fill(&[rim_piece(0.0, 6.0, 1)], &[], 0.0, named)
        .expect("a fill")
        .body;
    let halves = world
        .meow_fill(&[rim_piece(0.0, 3.0, 1), rim_piece(3.0, 6.0, 2)], &[], 0.0, named)
        .expect("a fill")
        .body;
    let area = |body: BodyId| {
        world
            .body(body)
            .faces()
            .next()
            .expect("a face")
            .area()
            .expect("an area")
    };
    assert_eq!(world.body(whole).edges().count(), 1);
    assert!(matches!(
        world.body(whole).faces().next().expect("a face").surface(),
        Surface::Nurbs(_)
    ));
    let (a, b) = (area(whole), area(halves));
    assert!((a - b).abs() < 1e-3 * b, "the whole rim bounds {a}, its halves {b}");
}

/// The circle of `radius` about z at the height `z` as a piece of a sketch, named by n.
fn circle(radius: f64, z: f64, n: u32) -> MeowPiece {
    let frame = Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel");
    MeowPiece {
        source: MeowSource::Curve(BoundaryCurve {
            curve: Curve::Circle(Circle::new(frame, radius)),
            t0: 0.0,
            t1: TAU,
            tol: LINEAR_RESOLUTION,
            source: Name::numbered(None, Token::Circle, n),
        }),
        continuity: Continuity::G0,
    }
}

#[test]
fn the_ring_between_two_circles_one_above_the_other_is_a_band() {
    // No plane holds the ring: it is the wall between the circles, one face closed round them.
    let mut world = World::new();
    let band = world
        .meow_fill(&[circle(10.0, 0.0, 1), circle(10.0, 20.0, 2)], &[], 0.0, named)
        .expect("a band")
        .body;
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    let sheet = world.body(band);
    assert_eq!((sheet.faces().count(), sheet.edges().count()), (1, 2));
    let face = sheet.faces().next().expect("a face");
    assert!(face.surface().periods().0.is_some(), "closed round the ring");
    // the wall draws in a little between the circles, it does not bulge out
    let cylinder = TAU * 10.0 * 20.0;
    let area = face.area().expect("an area");
    assert!(
        area > 0.8 * cylinder && area < 1.001 * cylinder,
        "the band's area {area}"
    );
    let middle = face.space_box();
    assert!(
        middle.max.x < 10.0 + 1e-3 && middle.min.z > -1e-3 && middle.max.z < 20.0 + 1e-3,
        "{middle:?}"
    );
}

#[test]
fn the_ring_between_two_circles_by_the_thin_plate_is_ruled() {
    // Held in position only, the profiles run straight from rim to rim: the cylinder between the circles, one face
    // closed round them.
    let mut world = World::new();
    let band = world
        .thin_plate_fill(&[circle(10.0, 0.0, 1), circle(10.0, 20.0, 2)], named)
        .expect("a band")
        .body;
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    let sheet = world.body(band);
    assert_eq!((sheet.faces().count(), sheet.edges().count()), (1, 2));
    let face = sheet.faces().next().expect("a face");
    assert!(face.surface().periods().0.is_some(), "closed round the ring");
    let cylinder = TAU * 10.0 * 20.0;
    let area = face.area().expect("an area");
    assert!((area - cylinder).abs() < 1e-5 * cylinder, "the band's area {area}");
}

#[test]
fn the_tangent_cap_of_a_tube_by_the_thin_plate_is_its_dome_and_knits_to_it_tangent() {
    // The dome of the plate over a disc of radius 10: its top 10 above the rim.
    let mut world = World::new();
    let body = tube(&mut world, 1, 10.0, -20.0, 20.0);
    let rim = edge_near(&world, body, Vec3::new(10.0, 0.0, 0.0));
    let cap = world
        .thin_plate_fill(&[whole(&world, rim, Continuity::G1)], named)
        .expect("a cap")
        .body;
    let top = world.body(cap).faces().next().expect("a face").space_box().max.z;
    assert!((top - 10.0).abs() < 1e-2, "the dome's top at {top}");
    let knitted = world.knit(&[body, cap], false, None).expect("the cap shares the rim");
    let joined = knitted.joined[0];
    let measured = world.continuity(&[joined], Continuity::G1, &tolerances(), 64);
    let measured = measured[0].as_ref().expect("measured");
    let angle = measured.max[1].expect("the angle is measured");
    assert!(angle < tolerances().angle, "the dome leaves the tube at {angle} rad");
}

#[test]
fn a_planar_boundary_whose_ends_cross_beside_their_gap_closes_in_one_vertex() {
    // The last side of the triangle runs through the first one 0.002 mm beside the corner and ends 2.6e-4 mm below it.
    let (cross, slope) = (0.002, 0.13);
    let corners = [
        Vec3::ZERO,
        Vec3::new(10.0, 0.0, 0.0),
        Vec3::new(10.0, slope * (10.0 - cross), 0.0),
    ];
    let end = Vec3::new(0.0, -slope * cross, 0.0);
    let boundary = [
        line(corners[0], corners[1], 1),
        line(corners[1], corners[2], 2),
        line(corners[2], end, 3),
    ];
    for thin_plate in [false, true] {
        let mut world = World::new();
        let sheet = if thin_plate {
            world.thin_plate_fill(&boundary, named)
        } else {
            world.meow_fill(&boundary, &[], 0.0, named)
        }
        .expect("the pieces share their end");
        let [gap] = &sheet.gaps[..] else {
            panic!("{:?}", sheet.gaps)
        };
        assert_eq!(gap.closing, GapClosing::Vertex);
        assert!((gap.length - slope * cross).abs() < LINEAR_RESOLUTION);
        let body = world.body(sheet.body);
        assert_eq!((body.edges().count(), body.vertices().count()), (3, 3));
        // Nothing is trimmed: the Edge ends where its piece does.
        assert!(
            body.edges()
                .any(|e| e.curve().eval(e.t1()).coincides(end, LINEAR_RESOLUTION))
        );
        name_all(&mut world);
        assert_eq!(world.deep_check(Some(sheet.body)), vec![]);

        // The sheet is taken on: it joins one that stands on its first side, and becomes a wall.
        let below = [
            Vec3::ZERO,
            Vec3::new(10.0, 0.0, 0.0),
            Vec3::new(10.0, 0.0, -5.0),
            Vec3::new(0.0, 0.0, -5.0),
        ];
        let around: Vec<MeowPiece> = (0..4)
            .map(|k| line(below[k], below[(k + 1) % 4], 10 + k as u32))
            .collect();
        let upright = world.meow_fill(&around, &[], 0.0, |cell| match cell {
            MeowCell::Face(_) => Name::numbered(None, Token::Face, 2),
            other => named(other),
        });
        let upright = upright.expect("a rectangle").body;
        name_all(&mut world);
        let mut knitted = world.clone();
        let joined = knitted
            .knit(&[sheet.body, upright], false, None)
            .expect("they share a side");
        assert_eq!(knitted.body(joined.body).edges().count(), 6);
        name_all(&mut knitted);
        assert_eq!(knitted.deep_check(Some(joined.body)), vec![]);
        let wall = world
            .thicken(sheet.body, 1.0, 0.0, crate::thicken_tests::cell)
            .expect("a wall");
        name_all(&mut world);
        assert_eq!(world.deep_check(Some(wall.body)), vec![]);
        let volume = world.body(wall.body).mass_properties(1e-6).expect("converges").volume;
        assert!((volume - 5.0 * slope * (10.0 - cross)).abs() < 0.01, "{volume}");
    }
}
