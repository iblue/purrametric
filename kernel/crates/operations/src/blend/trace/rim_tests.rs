//! Tests of the ends of a round at the open boundary of a sheet: two planes meet along the rounded Edge from the origin
//! to [`END`], one at z = 0 above it and one at y = 0 in front of it, and what stands beside their Vertex differs. So the
//! places at which both contacts leave, the free Edge between them and the area of the band are known by hand. A Face
//! that carries the one above on is a plane or a cylinder tangent to it, on which the ball is known as well.

use std::f64::consts::{FRAC_PI_2, PI};

use pm_analysis::prelude::*;
use pm_geometry::{CurveEval, Cylinder, Frame, Surface};
use pm_naming::{Name, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec2, Vec3, atan2, cos, part_bound, sin, sqrt};
use pm_topology::{BodyId, EdgeId, Facing, World};

use crate::BlendError;
use crate::blend_tests::{edge_between, fillet};
use crate::boolean_tests::name_all;
use crate::knit_tests::polygon;
use crate::prelude::*;

/// Where the rounded Edge ends, on the boundary of the sheet.
const END: Vec3 = Vec3::new(10.0, 0.0, 0.0);

/// The radius of the rounds: the contact above runs at y = 2, the one in front at z = −2.
const RADIUS: f64 = 2.0;

/// The size of the sheet along y and z.
const DEPTH: f64 = 10.0;

/// The accuracy to which areas are measured and compared.
const AREA_TOL: f64 = 1e-7;

/// The number of places at which a free Edge is compared with the one known by hand.
const PLACES: usize = 8;

/// The polygon with these corners (x, y) in the plane z = 0.
fn above(corners: &[(f64, f64)]) -> Vec<Vec3> {
    corners.iter().map(|&(x, y)| Vec3::new(x, y, 0.0)).collect()
}

/// The polygon with these corners (x, z) in the plane y = 0.
fn in_front(corners: &[(f64, f64)]) -> Vec<Vec3> {
    corners.iter().map(|&(x, z)| Vec3::new(x, 0.0, z)).collect()
}

/// The polygon with these corners (y, z) in the plane x = 10, across the end of the Edge.
fn across(corners: &[(f64, f64)]) -> Vec<Vec3> {
    corners.iter().map(|&(y, z)| Vec3::new(END.x, y, z)).collect()
}

/// The Face above, square at the end.
fn square_above() -> Vec<Vec3> {
    above(&[(0.0, 0.0), (END.x, 0.0), (END.x, DEPTH), (0.0, DEPTH)])
}

/// The Face in front, square at the end.
fn square_in_front() -> Vec<Vec3> {
    in_front(&[(0.0, -DEPTH), (END.x, -DEPTH), (END.x, 0.0), (0.0, 0.0)])
}

/// The polygons as one sheet, knit along their common Edges.
fn sheet(polygons: &[Vec<Vec3>]) -> (World, BodyId) {
    let mut world = World::new();
    let sheets: Vec<BodyId> = (1..)
        .zip(polygons)
        .map(|(n, corners)| polygon(&mut world, corners, n))
        .collect();
    let body = world.knit(&sheets, false, None).expect("the Edges match").body;
    name_all(&mut world);
    (world, body)
}

/// Why the Edge up to [`END`] cannot be rounded on the sheet of these polygons.
fn refusal(polygons: &[Vec<Vec3>], radius: f64) -> (World, EdgeId, BlendError) {
    let (mut world, body) = sheet(polygons);
    let edge = edge_between(&world, body, Vec3::ZERO, END);
    let refused = fillet(&mut world, body, &[(vec![edge], radius)]);
    (world, edge, refused.expect_err("no end"))
}

#[test]
fn smooth_edges_from_the_vertex_do_not_change_the_end() {
    // The boundary runs from the end of the Edge to (14, 10) above, 0.4 along the Edge per unit across it: the contact
    // leaves at 10.8. In front it is square, or slants alike.
    let slant_above = above(&[(0.0, 0.0), (10.0, 0.0), (14.0, 10.0), (0.0, 10.0)]);
    let divided_above = |x: f64| {
        [
            above(&[(0.0, 0.0), (10.0, 0.0), (x, 10.0), (0.0, 10.0)]),
            above(&[(10.0, 0.0), (14.0, 10.0), (x, 10.0)]),
        ]
    };
    let divided_in_front = |x: f64| {
        [
            in_front(&[(0.0, -10.0), (x, -10.0), (10.0, 0.0), (0.0, 0.0)]),
            in_front(&[(x, -10.0), (14.0, -10.0), (10.0, 0.0)]),
        ]
    };
    let mut cases = vec![
        ("undivided", vec![slant_above, square_in_front()], 10.0, 1),
        ("square to the Edge", vec![square_in_front()], 10.0, 2),
        ("leaning back", vec![square_in_front()], 10.0, 2),
        ("leaning along", vec![square_in_front()], 10.0, 2),
        ("on both sides, at one section", vec![], 10.8, 2),
        ("on both sides, at two sections", vec![], 10.8, 3),
    ];
    for (case, x) in [(1, 10.0), (2, 9.0), (3, 12.0), (4, 10.0), (5, 12.0)] {
        cases[case].1.extend(divided_above(x));
    }
    for (case, x) in [(4, 10.0), (5, 13.0)] {
        cases[case].1.extend(divided_in_front(x));
    }
    for (label, polygons, front, bands) in cases {
        // The Edge runs towards the Vertex, or away from it.
        for mirrored in [false, true] {
            let place = |p: Vec3| if mirrored { Vec3::new(-p.x, p.y, p.z) } else { p };
            let polygons: Vec<Vec<Vec3>> = polygons
                .iter()
                .map(|corners| {
                    let mut corners: Vec<Vec3> = corners.iter().map(|&p| place(p)).collect();
                    if mirrored {
                        corners.reverse();
                    }
                    corners
                })
                .collect();
            let (mut world, body) = sheet(&polygons);
            let edge = edge_between(&world, body, Vec3::ZERO, place(END));
            let before = world.body(body).area(AREA_TOL).expect("a finite sheet");
            let made = fillet(&mut world, body, &[(vec![edge], RADIUS)]).unwrap_or_else(|e| panic!("{label}: {e:?}"));
            assert_eq!(made.faces.len(), bands, "{label}");
            name_all(&mut world);
            assert!(world.deep_check(Some(body)).is_empty(), "{label}");
            // Each contact takes a strip as wide as the radius whose end slants, and the length of the band falls
            // evenly over its turn from the one exit to the other.
            let strips = RADIUS * ((10.0 + 10.8) + (10.0 + front)) / 2.0;
            let band = RADIUS * PI / 2.0 * (10.8 + front) / 2.0;
            let after = world.body(body).area(AREA_TOL).expect("a finite sheet");
            let off = before - after - (strips - band);
            assert!(off.abs() < 1e-6, "{label}: the area is off by {off}");
            // The free Edges of the band at the Vertex, one per band, run evenly from the one exit to the other.
            let mut free = 0;
            for &face in &made.faces {
                for lane in world.face(face).lanes() {
                    let rim = lane.edge();
                    let middle = place(rim.middle());
                    if rim.lanes().count() != 1 || middle.x < 5.0 {
                        continue;
                    }
                    free += 1;
                    for i in 0..=PLACES {
                        let p = place(rim.curve().eval(part_bound(rim.t0(), rim.t1(), PLACES, i)));
                        let turn = atan2(p.z + RADIUS, RADIUS - p.y) / FRAC_PI_2;
                        let x = front + (10.8 - front) * turn;
                        assert!(
                            (p.x - x).abs() < rim.tolerance() + 10.0 * LINEAR_RESOLUTION,
                            "{label}: {p:?}, {x}"
                        );
                    }
                }
            }
            assert!((1..=bands).contains(&free), "{label}: {free} free Edges");
        }
    }
}

/// The radius of the cylinders that carry the plane above on.
const BEND: f64 = 15.0;

/// How far the free Edge on such a cylinder turns about it per unit of length along it, from the end of the rounded
/// Edge: it leaves the line in which plane and cylinder touch at a slope of `BEND` times this.
const TWIST: f64 = 0.02;

/// The cylinder of radius [`BEND`] that touches the plane z = 0 along the line from `at` in the direction `along`, bent
/// away downwards or up, as a sheet between that line, `length` long, and the free Edge that turns by [`TWIST`] from it
/// towards `beyond`. Returns the sheet and the point of the axis below or above `at`.
fn bend(world: &mut World, (at, along, beyond): (Vec3, Vec3, Vec3), length: f64, down: bool) -> (BodyId, Vec3) {
    let up = if down { Vec3::Z } else { -Vec3::Z };
    let axis = at - up * BEND;
    let frame = Frame::new(axis, along, up).expect("the line lies in the plane");
    let turn = if frame.y().dot(beyond) > 0.0 { TWIST } else { -TWIST };
    let mut corners = vec![Vec2::ZERO, Vec2::new(turn * length, length), Vec2::new(0.0, length)];
    if turn < 0.0 {
        corners.reverse();
    }
    let facing = if down { Facing::Outward } else { Facing::Inward };
    let [face, body] = [Token::Face, Token::Body].map(|token| Name::numbered(None, token, 9));
    let sheet = world
        .surface_sheet(
            Surface::Cylinder(Cylinder::new(frame, BEND)),
            &[corners],
            facing,
            face,
            body,
        )
        .expect("three corners apart");
    (sheet, axis)
}

#[test]
fn a_bent_neighbour_carries_the_contact_to_the_boundary() {
    let r = RADIUS;
    // The line in which plane and cylinder touch leaves the end of the Edge square to it, leaning back over it and
    // leaning along: by so much along the Edge per unit across it.
    for lean in [0.0, -0.4, 0.2] {
        for down in [true, false] {
            for mirrored in [false, true] {
                let label = format!("lean {lean}, down {down}, mirrored {mirrored}");
                let forward = if mirrored { -Vec3::X } else { Vec3::X };
                let place = |x: f64, y: f64, z: f64| forward * x + Vec3::new(0.0, y, z);
                let end = place(10.0, 0.0, 0.0);
                let far = place(10.0 + lean * DEPTH, DEPTH, 0.0);
                let along = (far - end).normalized().expect("apart");
                let mut world = World::new();
                let mut above = vec![place(0.0, 0.0, 0.0), end, far, place(0.0, DEPTH, 0.0)];
                let mut front = vec![
                    place(0.0, 0.0, -DEPTH),
                    place(10.0, 0.0, -DEPTH),
                    end,
                    place(0.0, 0.0, 0.0),
                ];
                if mirrored {
                    above.reverse();
                    front.reverse();
                }
                let plane = polygon(&mut world, &above, 1);
                let front = polygon(&mut world, &front, 2);
                let (bent, axis) = bend(&mut world, (end, along, forward), end.dist(far), down);
                let body = world.knit(&[plane, front, bent], false, None).expect("they touch").body;
                name_all(&mut world);
                let edge = edge_between(&world, body, Vec3::ZERO, end);
                let before = world.body(body).area(AREA_TOL).expect("a finite sheet");
                let made = fillet(&mut world, body, &[(vec![edge], r)]).unwrap_or_else(|e| panic!("{label}: {e:?}"));
                assert_eq!(made.faces.len(), 2, "{label}");
                name_all(&mut world);
                assert!(world.deep_check(Some(body)).is_empty(), "{label}");

                // The ends of the free Edges of the band about the Vertex: one on the cylinder, one in front.
                let near = 10.0 * LINEAR_RESOLUTION;
                let rims: Vec<EdgeId> = made
                    .faces
                    .iter()
                    .flat_map(|&f| world.face(f).edges().map(|e| e.id()).collect::<Vec<_>>())
                    .filter(|&e| world.edge(e).lanes().count() == 1 && world.edge(e).middle().dot(forward) > 5.0)
                    .collect();
                let ends: Vec<Vec3> = rims
                    .iter()
                    .flat_map(|&e| world.edge(e).vertices().map(|v| v.point()).collect::<Vec<_>>())
                    .collect();
                let across = (forward - along * forward.dot(along))
                    .normalized()
                    .expect("the line crosses the Edge");
                // The normal of the plane above, carried on, where the point lies on the free Edge of the cylinder.
                let on_cylinder = |p: Vec3| {
                    let radial = (p - axis) - along * (p - axis).dot(along);
                    let on = (radial.length() - BEND).abs() < near;
                    // On the free Edge: turned about the axis in proportion to the way along it.
                    let turned = atan2(radial.dot(across), radial.z.abs());
                    (on && (turned - TWIST * (p - axis).dot(along)).abs() * BEND < near)
                        .then(|| radial * (1.0 / BEND) * if down { 1.0 } else { -1.0 })
                };
                let (exit, up) = ends
                    .iter()
                    .find_map(|&p| Some((p, on_cylinder(p)?)))
                    .unwrap_or_else(|| panic!("{label}: no exit on the cylinder among {ends:?}"));
                // The ball below that point touches the plane in front.
                let centre = exit - up * r;
                assert!((centre.y - r).abs() < near, "{label}: {centre:?}");
                // The distance of its centre from the axis.
                let reach = if down { BEND - r } else { BEND + r };
                // In front the contact leaves at the end of the Edge. The ball there touches the plane above, or the
                // cylinder where that leans back.
                let height = if lean < 0.0 {
                    let beside = r * along.x;
                    let from_axis = sqrt(reach * reach - beside * beside);
                    if down { from_axis - BEND } else { BEND - from_axis }
                } else {
                    -r
                };
                let left = place(10.0, 0.0, height);
                assert!(ends.iter().any(|p| p.dist(left) < near), "{label}: {left:?}, {ends:?}");
                if lean != 0.0 {
                    continue;
                }

                // Square to the Edge the centre goes on along an arc about the axis, and the ball touches at its own
                // angle: the free Edge at each turn lies as far along that arc as the turn has come.
                let last = TWIST * r;
                let mut compared = 0;
                for &rim in &rims {
                    let rim = world.edge(rim);
                    for i in 0..=PLACES {
                        let p = rim.curve().eval(part_bound(rim.t0(), rim.t1(), PLACES, i));
                        // The turn about the centre from the contact in front, by the distances from the plane there
                        // and from the axis.
                        let from_axis = Vec3::new(p.x - axis.x, 0.0, p.z - axis.z).length();
                        let raised = if down { from_axis - reach } else { reach - from_axis };
                        let turn = atan2(raised, r - p.y);
                        let angle = last * turn / FRAC_PI_2;
                        let outwards = forward * sin(angle) + (if down { Vec3::Z } else { -Vec3::Z }) * cos(angle);
                        let above = if down { outwards } else { -outwards };
                        let centre = axis + outwards * reach + Vec3::Y * r;
                        let q = centre + (above * sin(turn) - Vec3::Y * cos(turn)) * r;
                        assert!(p.dist(q) < rim.tolerance() + near, "{label}: {p:?}, {q:?}");
                        compared += 1;
                    }
                }
                assert!(compared > PLACES, "{label}");
                // The strips above, on the cylinder and in front; the band along the Edge and along the arc, where it
                // is a torus of which every turn reaches as far as the free Edge.
                let strips = 2.0 * r * 10.0 + BEND * TWIST * r * r / 2.0;
                let bulge = if down { r } else { -r };
                let torus = r * last / FRAC_PI_2 * (reach * PI * PI / 8.0 + bulge);
                let band = r * FRAC_PI_2 * 10.0 + torus;
                let after = world.body(body).area(AREA_TOL).expect("a finite sheet");
                let off = before - after - (strips - band);
                assert!(off.abs() < 1e-6, "{label}: the area is off by {off}");
            }
        }
    }
}

#[test]
fn a_contact_beside_the_opening_refuses_with_the_vertex_and_the_free_edge() {
    let long_above = [
        (0.0, 10.0),
        (0.0, 0.0),
        (10.0, 0.0),
        (15.0, 0.0),
        (20.0, 0.0),
        (20.0, 10.0),
    ];
    let post = in_front(&[(15.0, -10.0), (20.0, -10.0), (20.0, 0.0), (15.0, 0.0)]);
    let in_line = Vec3::new(15.0, 0.0, 0.0);
    let cases = [
        (
            "a window below the Edge",
            vec![above(&long_above), square_in_front(), post.clone()],
            vec![in_line],
        ),
        (
            "a window, the Face above divided at its corner",
            vec![
                square_above(),
                above(&[(10.0, 10.0), (10.0, 0.0), (15.0, 0.0), (20.0, 0.0), (20.0, 10.0)]),
                square_in_front(),
                post,
            ],
            vec![in_line],
        ),
        (
            "the Face above goes on in line and ends",
            vec![
                above(&[(0.0, 10.0), (0.0, 0.0), (10.0, 0.0), (15.0, 0.0), (15.0, 10.0)]),
                square_in_front(),
            ],
            vec![in_line],
        ),
        (
            "a slit in the course of the Edge",
            vec![
                above(&[
                    (0.0, 0.0),
                    (10.0, 0.0),
                    (12.5, 0.5),
                    (15.0, 0.0),
                    (20.0, 0.0),
                    (20.0, 10.0),
                    (0.0, 10.0),
                ]),
                in_front(&[
                    (0.0, -10.0),
                    (20.0, -10.0),
                    (20.0, 0.0),
                    (15.0, 0.0),
                    (12.5, -0.5),
                    (10.0, 0.0),
                    (0.0, 0.0),
                ]),
            ],
            // Neither contact leaves: either free Edge is one at which the sheet is open.
            vec![Vec3::new(12.5, 0.5, 0.0), Vec3::new(12.5, 0.0, -0.5)],
        ),
    ];
    for (label, polygons, ends) in cases {
        let (world, _, refused) = refusal(&polygons, RADIUS);
        let BlendError::SheetOpen(v, free) = refused else {
            panic!("{label}: {refused:?}");
        };
        assert_eq!(world.vertex(v).point(), END, "{label}");
        let free = world.edge(free);
        assert_eq!(free.lanes().count(), 1, "{label}");
        assert!(free.vertices().any(|x| x.id() == v), "{label}");
        assert!(free.vertices().any(|x| ends.contains(&x.point())), "{label}");
    }
}

#[test]
fn a_support_narrower_than_the_radius_is_too_narrow_and_not_open() {
    // The boundary beside the Edge at 1 lies nearer than the contact at 2: the contact has left all along the Edge.
    let narrow = above(&[(0.0, 0.0), (10.0, 0.0), (10.0, 1.0), (0.0, 1.0)]);
    let (_, edge, refused) = refusal(&[narrow, square_in_front()], RADIUS);
    let BlendError::NoSection(at, stop) = refused else {
        panic!("{refused:?}");
    };
    assert_eq!(at, edge);
    assert!(stop.rejection.is_none(), "the radius is too large there");
}

#[test]
fn walls_that_leave_a_gap_at_the_vertex_are_refused() {
    // The gap opens towards the outside, or closes before it comes to the band.
    let open = vec![
        square_above(),
        square_in_front(),
        across(&[(0.0, 0.0), (10.0, -5.0), (10.0, 0.0)]),
        across(&[(0.0, 0.0), (0.0, -10.0), (5.0, -10.0)]),
    ];
    assert!(matches!(refusal(&open, RADIUS).2, BlendError::Unclosed(..)));
    let closed = vec![
        square_above(),
        square_in_front(),
        across(&[(10.0, -10.0), (10.0, 0.0), (0.0, 0.0), (0.4, -0.2), (0.5, -0.5)]),
        across(&[(0.0, -10.0), (10.0, -10.0), (0.5, -0.5), (0.2, -0.4), (0.0, 0.0)]),
    ];
    assert!(matches!(refusal(&closed, RADIUS).2, BlendError::NotManifold(_)));
}

#[test]
fn a_wall_beside_one_support_only_leaves_no_cap() {
    let wall = across(&[(0.0, 0.0), (10.0, -5.0), (10.0, 0.0)]);
    let (world, _, refused) = refusal(&[square_above(), square_in_front(), wall], RADIUS);
    // The wall reaches down to the other contact, which has left before.
    let whole = across(&[(0.0, 0.0), (0.0, -10.0), (10.0, -10.0), (10.0, 0.0)]);
    let slant = in_front(&[(0.0, -10.0), (9.0, -10.0), (10.0, 0.0), (0.0, 0.0)]);
    let (beside, _, also) = refusal(&[square_above(), slant, whole], RADIUS);
    for (world, refused) in [(world, refused), (beside, also)] {
        let BlendError::NoCap(v) = refused else {
            panic!("{refused:?}");
        };
        assert_eq!(world.vertex(v).point(), END);
    }
}
