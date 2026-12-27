//! Tests of the base net of a Freeform on a sides map and of its edits: the fit of a plane and of a quarter cylinder,
//! the conditions of held sides order by order, the control points held sides bind against what binding means, and
//! entries expressed in the net, mirrored, bound and folding.

use std::f64::consts::{FRAC_PI_2, PI};
use std::sync::Arc;

use pm_geometry::{
    Circle, Curve, Cylinder, Frame, KnotVector, Line, Line2, NurbsSurface, PCurve, Plane, SQUARE_SIDES, SidePiece,
    SidesMap, SquareMapError, Surface, SurfaceEval, greville_abscissae,
};
use pm_numerics::{Vec2, Vec3, cos, part_bounds, sin};

use crate::SquareLattice;
use crate::freeform::{
    FreeformBase, FreeformFitError, FreeformInput, FreeformJoint, FreeformPiece, NetSpace, OtherSide, freeform_base,
    freeform_bound,
};
use crate::freeform_deviation::FreeformDeviation;
use crate::freeform_edits::{
    EditEntry, EditFrame, EditLayer, EditStroke, EditTransform, EntryReport, Evening, FoldingEdit, FreeformEditError,
    FreeformEdited, FreeformEdits, Mirror, NetMotion, freeform_edited, freeform_rows,
};

/// How far a net fitted to the points of a lattice may lie from the one fitted to the Surface, in mm: a hundred times the
/// 10⁻⁶ the lattice is read to, for what the solve of the fit makes of it.
const NEAR: f64 = 1e-4;

/// The radius and the height of the quarter cylinder of the tests.
const RADIUS: f64 = 10.0;
const HEIGHT: f64 = 20.0;

/// A Face of four sides on a Surface: the curves of its Edges in space and in the parameter plane, side by side.
struct Face {
    surface: Surface,
    edges: [Curve; SQUARE_SIDES],
    pcurves: [PCurve; SQUARE_SIDES],
    pieces: [SidePiece; SQUARE_SIDES],
}

impl Face {
    /// The quarter of the cylinder of [`RADIUS`] about z from the angle 0 to π/2 and from the height 0 to [`HEIGHT`],
    /// facing outward: its sides the arc at 0, the line at π/2, the arc at the top run back, the line at 0 run back.
    fn quarter_cylinder() -> Face {
        let frame = |z: f64| Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("a frame");
        let surface = Surface::Cylinder(Cylinder::new(frame(0.0), RADIUS));
        let edges = [
            Curve::Circle(Circle::new(frame(0.0), RADIUS)),
            Curve::Line(Line::new(Vec3::new(0.0, RADIUS, 0.0), Vec3::Z)),
            Curve::Circle(Circle::new(frame(HEIGHT), RADIUS)),
            Curve::Line(Line::new(Vec3::new(RADIUS, 0.0, 0.0), Vec3::Z)),
        ];
        let pcurves = [
            PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0))),
            PCurve::Line2(Line2::new(Vec2::new(FRAC_PI_2, 0.0), Vec2::new(0.0, 1.0))),
            PCurve::Line2(Line2::new(Vec2::new(0.0, HEIGHT), Vec2::new(1.0, 0.0))),
            PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::new(0.0, 1.0))),
        ];
        let ranges = [(FRAC_PI_2, false), (HEIGHT, false), (FRAC_PI_2, true), (HEIGHT, true)];
        let pieces = [0, 1, 2, 3].map(|k| SidePiece {
            curve: pcurves[k].clone(),
            t0: 0.0,
            t1: ranges[k].0,
            reversed: ranges[k].1,
        });
        Face {
            surface,
            edges,
            pcurves,
            pieces,
        }
    }

    /// The rectangle [0, 4] × [0, 3] of the plane z = 1, its Edges lines from corner to corner, facing up.
    fn rectangle() -> Face {
        let surface = Surface::Plane(Plane::new(Frame::new(Vec3::Z, Vec3::Z, Vec3::X).expect("a frame")));
        let corners = [
            Vec2::new(0.0, 0.0),
            Vec2::new(4.0, 0.0),
            Vec2::new(4.0, 3.0),
            Vec2::new(0.0, 3.0),
        ];
        let line = |k: usize| {
            let (a, b) = (corners[k], corners[(k + 1) % SQUARE_SIDES]);
            (a, (b - a) * (1.0 / (b - a).length()), (b - a).length())
        };
        let edges = [0, 1, 2, 3].map(|k| {
            let (a, d, _) = line(k);
            Curve::Line(Line::new(Vec3::new(a.x, a.y, 1.0), Vec3::new(d.x, d.y, 0.0)))
        });
        let pcurves = [0, 1, 2, 3].map(|k| {
            let (a, d, _) = line(k);
            PCurve::Line2(Line2::new(a, d))
        });
        let pieces = [0, 1, 2, 3].map(|k| SidePiece {
            curve: pcurves[k].clone(),
            t0: 0.0,
            t1: line(k).2,
            reversed: false,
        });
        Face {
            surface,
            edges,
            pcurves,
            pieces,
        }
    }

    /// The sides map of the Face.
    fn map(&self) -> SidesMap {
        SidesMap::new(&self.surface, self.pieces.clone().map(|piece| vec![piece])).expect("four sides")
    }

    /// The conditions of its four sides: side k held to `orders[k]` against the Face itself (open Edges), or free.
    fn pieces(&self, orders: [Option<usize>; SQUARE_SIDES]) -> [Vec<Option<FreeformPiece<'_>>>; SQUARE_SIDES] {
        [0, 1, 2, 3].map(|k| {
            let others = match orders[k] {
                Some(_) => vec![OtherSide {
                    surface: &self.surface,
                    pcurve: &self.pcurves[k],
                    facing: 1.0,
                    left: true,
                }],
                None => Vec::new(),
            };
            vec![orders[k].map(|order| FreeformPiece {
                planes: None,
                order,
                curve: &self.edges[k],
                tol: 1e-6,
                others,
                joint: FreeformJoint::NONE,
            })]
        })
    }
}

/// The places of a grid of `n` × `n` over the square.
fn grid(n: usize) -> impl Iterator<Item = (f64, f64)> {
    (0..=n).flat_map(move |i| (0..=n).map(move |j| (i as f64 / n as f64, j as f64 / n as f64)))
}

#[test]
fn a_box_fit_maps_the_unit_square_in_the_selected_frame_without_binding_its_rows() {
    use pm_geometry::Frame2;
    use pm_numerics::Box2;

    let face = Face::rectangle();
    let frame = Frame2::new(Vec2::new(-1.0, 2.0), Vec2::Y, Vec2::X);
    let bounds = Box2::new(Vec2::new(1.0, 2.0), Vec2::new(3.0, 5.0));
    let space = NetSpace {
        degree: [3, 3],
        spans: [1, 2],
    };
    let base = FreeformBase::in_box(&face.surface, frame, bounds, space, 0.0).expect("a finite rectangle");
    assert!(base.bound.iter().all(|&b| !b));
    for (s, t) in grid(8) {
        let expected = face.surface.eval(1.0 + 3.0 * t, 3.0 + 2.0 * s);
        assert!(base.surface.eval(s, t).dist(expected) < 1e-12);
    }
    let invalid = NetSpace {
        degree: [0, 3],
        ..space
    };
    assert!(matches!(
        FreeformBase::in_box(&face.surface, frame, bounds, invalid, 0.0),
        Err(FreeformFitError::Space(_))
    ));
    // The fitted plane extends regularly beyond its knot square. A sphere ends at its poles.
    let extended = Surface::Nurbs(std::sync::Arc::new(base.surface));
    assert!(FreeformBase::in_box(&extended, frame, bounds, space, 0.0).is_ok());
    let limited = Surface::Sphere(pm_geometry::Sphere::new(Frame::WORLD, 1.0));
    assert!(matches!(
        FreeformBase::in_box(&limited, frame, bounds, space, 0.0),
        Err(FreeformFitError::Map(_))
    ));
}

#[test]
fn the_deviation_is_the_largest_distance_also_between_the_places_of_the_fit() {
    let face = Face::quarter_cylinder();
    let map = face.map();
    for (degree, spans) in [([3, 1], [1, 1]), ([5, 3], [2, 1]), ([4, 4], [3, 2])] {
        let input = FreeformInput {
            surface: &face.surface,
            map: &map,
            lattice: None,
            space: NetSpace { degree, spans },
            pieces: face.pieces([None; 4]),
            lever: 30.0,
            softness: 0.0,
        };
        let base = freeform_base(&input).expect("a net");
        // The cylinder is straight along t: a dense row is a dense net.
        let dense = (0..=20_000)
            .map(|k| f64::from(k) / 20_000.0)
            .map(|s| {
                let uv = map.point(s, 0.5);
                base.surface.eval(s, 0.5).dist(face.surface.eval(uv.x, uv.y))
            })
            .fold(0.0, f64::max);
        assert!(dense > 1e-6, "{dense}");
        assert!(
            (base.deviation - dense).abs() < 1e-3 * dense,
            "{} for {dense}",
            base.deviation
        );
    }
}

#[test]
fn a_plane_is_fitted_exactly_free_or_held() {
    let face = Face::rectangle();
    let map = face.map();
    for orders in [[None; 4], [Some(1), None, Some(2), Some(0)], [Some(3); 4]] {
        let input = FreeformInput {
            surface: &face.surface,
            map: &map,
            lattice: None,
            space: NetSpace {
                degree: [3, 5],
                spans: [2, 1],
            },
            pieces: face.pieces(orders),
            lever: 5.0,
            softness: 0.0,
        };
        let base = freeform_base(&input).expect("a net");
        for (s, t) in grid(12) {
            let uv = map.point(s, t);
            let on = face.surface.eval(uv.x, uv.y);
            assert!(base.surface.eval(s, t).dist(on) < 1e-12, "{orders:?} at ({s}, {t})");
        }
    }
}

#[test]
fn a_net_fitted_to_the_points_of_a_lattice_is_the_one_fitted_to_the_surface() {
    let face = Face::quarter_cylinder();
    let map = face.map();
    let points = |ss: &[f64], ts: &[f64]| {
        let places = map.grid(&face.surface, ss, ts)?;
        Ok::<_, SquareMapError>(places.into_iter().map(|uv| face.surface.eval(uv.x, uv.y)).collect())
    };
    let lattice = SquareLattice::new(points, [&[], &[]])
        .expect("a map without folds")
        .expect("a smooth Surface");
    for orders in [[None; 4], [Some(1), Some(0), Some(2), Some(0)]] {
        for spans in [[1, 1], [3, 2]] {
            let fitted = |lattice| {
                let input = FreeformInput {
                    surface: &face.surface,
                    map: &map,
                    lattice,
                    space: NetSpace { degree: [5, 3], spans },
                    pieces: face.pieces(orders),
                    lever: 30.0,
                    softness: 0.0,
                };
                freeform_base(&input).expect("a net")
            };
            let (read, own) = (fitted(Some(&lattice)), fitted(None));
            assert_eq!(read.bound, own.bound);
            assert!((read.deviation - own.deviation).abs() < NEAR, "{orders:?} {spans:?}");
            for (a, b) in read.surface.points().iter().zip(own.surface.points()) {
                assert!(a.dist(*b) < NEAR, "{orders:?} {spans:?}: {a:?} against {b:?}");
            }
        }
    }
}

#[test]
fn a_quarter_cylinder_held_on_its_arcs_is_tangent_there_and_near_everywhere() {
    let face = Face::quarter_cylinder();
    let map = face.map();
    let input = FreeformInput {
        surface: &face.surface,
        map: &map,
        lattice: None,
        space: NetSpace {
            degree: [5, 3],
            spans: [1, 1],
        },
        pieces: face.pieces([Some(1), None, Some(2), None]),
        lever: 30.0,
        softness: 0.0,
    };
    let base = freeform_base(&input).expect("a net");
    let radial = |p: Vec3| pm_numerics::sqrt(p.x * p.x + p.y * p.y);
    for (s, t) in grid(16) {
        assert!(
            (radial(base.surface.eval(s, t)) - RADIUS).abs() < 1e-3,
            "off at ({s}, {t}): {}",
            radial(base.surface.eval(s, t)) - RADIUS
        );
    }
    for k in 0..=16 {
        let s = k as f64 / 16.0;
        for t in [0.0, 1.0] {
            let d = base.surface.derivatives(s, t, 2);
            let p = d.at(0, 0);
            let normal = Vec3::new(p.x, p.y, 0.0) * (1.0 / radial(p));
            // Position on the arc and the derivative across in the tangent plane of the cylinder, within what a quintic
            // span makes of a quarter circle (about 10⁻⁵ of its radius).
            assert!(
                (radial(p) - RADIUS).abs() < 2e-4,
                "position at ({s}, {t}): {}",
                radial(p) - RADIUS
            );
            let across = d.at(0, 1);
            assert!(
                across.dot(normal).abs() / across.length() < 1e-3,
                "tangent at ({s}, {t}): {}",
                across.dot(normal) / across.length()
            );
        }
    }
}

#[test]
fn a_held_side_binds_its_rows_up_to_the_order_over_its_pieces() {
    let face = Face::rectangle();
    let map = face.map();
    let space = NetSpace {
        degree: [3, 3],
        spans: [3, 2],
    };
    let knots = space.knots().expect("knots");
    let [nu, nv] = space.counts();
    let orders = [vec![Some(2)], vec![None], vec![Some(0)], vec![None]];
    let bound = freeform_bound(&map, &orders, &knots);
    for i in 0..nu {
        for j in 0..nv {
            let expected = match j {
                0..=2 => Some(j),
                _ if j == nv - 1 => Some(0),
                _ => None,
            };
            assert_eq!(bound[i * nv + j], expected, "control point ({i}, {j})");
        }
    }
}

#[test]
fn a_bound_control_point_is_one_whose_function_reaches_the_held_piece_up_to_its_order() {
    // The general meaning against the rule: a side of two pieces, the first held to G1 over a third of it, the second
    // free. A control point is free exactly where its basis function and its derivatives across up to the order
    // vanish at every place of the held piece.
    let face = Face::rectangle();
    let one = &face.pieces[0];
    let split = one.t1 / 3.0;
    let mut sides = face.pieces.clone().map(|piece| vec![piece]);
    sides[0] = vec![
        SidePiece {
            t1: split,
            ..one.clone()
        },
        SidePiece {
            t0: split,
            ..one.clone()
        },
    ];
    let map = SidesMap::new(&face.surface, sides).expect("four sides");
    let space = NetSpace {
        degree: [3, 3],
        spans: [4, 2],
    };
    let knots = space.knots().expect("knots");
    let [nu, nv] = space.counts();
    let order = 1;
    let orders = [vec![Some(order), None], vec![None], vec![None], vec![None]];
    let bound = freeform_bound(&map, &orders, &knots);
    let reaches = |knots: &KnotVector, i: usize, x: f64, order: usize| {
        let basis = knots.basis(x, order);
        let offset = i as isize - basis.first();
        (0..=order)
            .any(|k| offset >= 0 && offset <= knots.degree() as isize && basis.at(k, offset as usize).abs() > 1e-9)
    };
    let held = map.shares(0)[1];
    for i in 0..nu {
        for j in 0..nv {
            // Inside the piece only: at its end the supports that end there are bound by the Within of the rule.
            let along = (1..60).any(|k| reaches(&knots[0], i, held * k as f64 / 60.0, 0));
            let across = reaches(&knots[1], j, 0.0, order);
            let support = knots[0].support(i);
            let touches = (support.0 - held).abs() < 1e-12;
            if !touches {
                assert_eq!(bound[i * nv + j].is_some(), along && across, "control point ({i}, {j})");
            }
        }
    }
}

#[test]
fn an_order_above_the_degree_across_leaves_the_side_to_the_acceptance() {
    // G3 asked across a direction of degree 1: the side takes the orders it can; no failure in the fit.
    let face = Face::rectangle();
    let map = face.map();
    let input = FreeformInput {
        surface: &face.surface,
        map: &map,
        lattice: None,
        space: NetSpace {
            degree: [3, 1],
            spans: [1, 1],
        },
        pieces: face.pieces([Some(3), None, None, None]),
        lever: 5.0,
        softness: 0.0,
    };
    let base = freeform_base(&input).expect("a net");
    assert!(base.surface.eval(0.5, 0.5).dist(Vec3::new(2.0, 1.5, 1.0)) < 1e-12);
}

#[test]
fn a_space_the_kernel_refuses_is_reported() {
    let face = Face::rectangle();
    let map = face.map();
    let input = FreeformInput {
        surface: &face.surface,
        map: &map,
        lattice: None,
        space: NetSpace {
            degree: [2, 3],
            spans: [2, 1],
        },
        pieces: face.pieces([None; 4]),
        lever: 5.0,
        softness: 0.0,
    };
    assert!(matches!(freeform_base(&input), Err(FreeformFitError::Space(_))));
}

#[test]
fn two_other_sides_that_fold_back_have_no_common_tangent_plane() {
    // The plane held on its first side to itself and to the same plane facing the other way: their normals cancel.
    let face = Face::rectangle();
    let map = face.map();
    let mut pieces = face.pieces([Some(1), None, None, None]);
    pieces[0][0].as_mut().expect("held").others.push(OtherSide {
        surface: &face.surface,
        pcurve: &face.pcurves[0],
        facing: -1.0,
        left: true,
    });
    let input = FreeformInput {
        surface: &face.surface,
        map: &map,
        lattice: None,
        space: NetSpace {
            degree: [3, 3],
            spans: [1, 1],
        },
        pieces,
        lever: 5.0,
        softness: 0.0,
    };
    assert_eq!(
        freeform_base(&input).err(),
        Some(FreeformFitError::NoCommonTangentPlane { side: 0, piece: 0 })
    );
}

#[test]
fn a_corner_tells_how_far_its_held_sides_leave_the_plane_a_piece_asks_for() {
    // The rectangle in the plane z = 1, its first side held tangent to a plane through that side tilted by an angle:
    // the held side it meets in the corner stays in z = 1, so the two planes part by that angle.
    let face = Face::rectangle();
    let map = face.map();
    let tilt = 0.25_f64;
    let normal = Vec3::new(0.0, -sin(tilt), cos(tilt));
    let beside = Surface::Plane(Plane::new(Frame::new(Vec3::Z, normal, Vec3::X).expect("a frame")));
    let along = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0)));
    let mismatch = |orders: [Option<usize>; SQUARE_SIDES], is_tilted: bool| {
        let mut pieces = face.pieces(orders);
        if is_tilted {
            pieces[0][0].as_mut().expect("held").others = vec![OtherSide {
                surface: &beside,
                pcurve: &along,
                facing: 1.0,
                left: true,
            }];
        }
        let input = FreeformInput {
            surface: &face.surface,
            map: &map,
            lattice: None,
            space: NetSpace {
                degree: [3, 3],
                spans: [1, 1],
            },
            pieces,
            lever: 5.0,
            softness: 0.0,
        };
        input.corner_mismatch(0, 0)
    };
    let near = |found: Option<f64>, angle: f64| found.is_some_and(|found| (found - angle).abs() < 1e-12);
    // Either neighbour alone makes a corner, the one before it and the one after it.
    for orders in [[Some(1), Some(0), None, None], [Some(1), None, None, Some(0)]] {
        assert!(near(mismatch(orders, false), 0.0), "{orders:?}");
        assert!(
            near(mismatch(orders, true), tilt),
            "{orders:?}: {:?}",
            mismatch(orders, true)
        );
    }
    // Without a held neighbour, or held in position only, nothing contradicts the piece.
    assert_eq!(mismatch([Some(1), None, Some(0), None], true), None);
    assert_eq!(mismatch([Some(0), Some(0), None, Some(0)], true), None);
}

#[test]
fn a_piece_whose_planes_are_turned_by_its_corners_no_longer_contradicts_the_sides() {
    // The first side of the rectangle in z = 1 is held tangent to a plane tilted about it, both its neighbours in
    // position. As it is the tilted plane bends the net out of z = 1; turned by the angles of the corners it is z = 1
    // again, whichever way it is tilted.
    let face = Face::rectangle();
    let map = face.map();
    let along = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0)));
    for tilt in [0.25_f64, -0.1] {
        let normal = Vec3::new(0.0, -sin(tilt), cos(tilt));
        let beside = Surface::Plane(Plane::new(Frame::new(Vec3::Z, normal, Vec3::X).expect("a frame")));
        let mut pieces = face.pieces([Some(1), Some(0), None, Some(0)]);
        pieces[0][0].as_mut().expect("held").others = vec![OtherSide {
            surface: &beside,
            pcurve: &along,
            facing: 1.0,
            left: true,
        }];
        let mut input = FreeformInput {
            surface: &face.surface,
            map: &map,
            lattice: None,
            space: NetSpace {
                degree: [3, 3],
                spans: [1, 2],
            },
            pieces,
            lever: 5.0,
            softness: 0.0,
        };
        let [Some(start), Some(end)] = input.corner_turns(0, 0) else {
            panic!("a corner at either end");
        };
        assert_eq!((start.parameter, end.parameter), (0.0, 4.0));
        // About the direction +x from the tilted plane back to z = 1: against the tilt.
        assert!((start.angle + tilt).abs() < 1e-12 && (end.angle + tilt).abs() < 1e-12);
        let bent = freeform_base(&input).expect("a net");
        assert!(bent.deviation > 1e-3, "{}", bent.deviation);
        let planes = input.smooth_planes(0, 0, [start, end]).expect("planes along a line");
        input.pieces[0][0].as_mut().expect("held").planes = Some(Arc::new(planes));
        assert!(input.corner_mismatch(0, 0).is_some_and(|angle| angle < 1e-12));
        let flat = freeform_base(&input).expect("a net");
        assert!(flat.deviation < 1e-12, "{}", flat.deviation);
    }
}

#[test]
fn smooth_planes_leave_out_the_short_waves_of_the_surface_they_come_from() {
    // Beside the rectangle in z = 1 lies a Surface that waves across its first side: its normal swings by 0.02 rad, eight
    // times along the side. A net with spans enough to follow the waves does so; with the smooth planes, which keep to
    // the mean, the same net stays flat.
    let face = Face::rectangle();
    let map = face.map();
    let waves = 8;
    let knots = |spans: usize, end: f64| {
        let breaks = (0..=spans).map(|k| end * k as f64 / spans as f64).collect::<Vec<_>>();
        Arc::new(KnotVector::clamped(3, &breaks).expect("ascending breaks"))
    };
    let (along, across) = (knots(4 * waves, 4.0), knots(1, 1.0));
    // Two rows on the side, then rows whose height alternates: the slope across the side does.
    let places = greville_abscissae(3, along.knots(), false);
    let points: Vec<Vec3> = places
        .iter()
        .flat_map(|&x| {
            let slope = 0.02 * sin(2.0 * PI * waves as f64 * x / 4.0);
            (0..across.count()).map(move |row| {
                let y = row as f64 / 3.0;
                Vec3::new(x, y, 1.0 + slope * y)
            })
        })
        .collect();
    let weights = vec![1.0; points.len()];
    let beside = Surface::Nurbs(Arc::new(
        NurbsSurface::new(along, across, points, weights).expect("a regular net"),
    ));
    let on_side = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0)));
    let mut pieces = face.pieces([Some(1), Some(0), None, Some(0)]);
    pieces[0][0].as_mut().expect("held").others = vec![OtherSide {
        surface: &beside,
        pcurve: &on_side,
        facing: 1.0,
        left: true,
    }];
    let mut input = FreeformInput {
        surface: &face.surface,
        map: &map,
        lattice: None,
        space: NetSpace {
            degree: [5, 5],
            spans: [4 * waves, 1],
        },
        pieces,
        lever: 5.0,
        softness: 0.0,
    };
    let [Some(start), Some(end)] = input.corner_turns(0, 0) else {
        panic!("a corner at either end");
    };
    let tilt = |input: &FreeformInput<'_>| {
        let base = freeform_base(input).expect("a net");
        let tilts = part_bounds(0.0, 1.0, 16 * waves).map(|s| {
            let normal = base.surface.derivatives(s, 0.0, 1).normal().expect("regular");
            normal.cross(Vec3::Z).length()
        });
        tilts.fold(0.0, f64::max)
    };
    let waved = tilt(&input);
    let planes = input.smooth_planes(0, 0, [start, end]).expect("planes along a line");
    input.pieces[0][0].as_mut().expect("held").planes = Some(Arc::new(planes));
    let smooth = tilt(&input);
    assert!(waved > 0.01 && smooth < 0.001, "{smooth} against {waved}");
}

#[test]
fn the_places_are_four_per_control_point_of_a_span_with_the_ends_shared() {
    let places = crate::freeform::freeform_places(5, 3);
    assert_eq!(places.len(), 3 * (4 * 6 - 1) + 1);
    assert_eq!((places[0], places[places.len() - 1]), (0.0, 1.0));
    assert!(places.windows(2).all(|w| w[0] < w[1]));
    assert_eq!(places[23], 1.0 / 3.0);
}

/// The base of the rectangle in the space of degree 3 and two spans per direction (5 × 5 nodes), its sides held as
/// `orders` says.
fn rectangle_base(orders: [Option<usize>; SQUARE_SIDES]) -> (Face, FreeformBase) {
    let face = Face::rectangle();
    let map = face.map();
    let input = FreeformInput {
        surface: &face.surface,
        map: &map,
        lattice: None,
        space: NetSpace {
            degree: [3, 3],
            spans: [2, 2],
        },
        pieces: face.pieces(orders),
        lever: 5.0,
        softness: 0.0,
    };
    let base = freeform_base(&input).expect("a net");
    (Face::rectangle(), base)
}

/// An entry in the space of the rectangle's base moving `nodes` by `offset` in the world with the falloff `radius`.
fn entry(nodes: &[[usize; 2]], offset: Vec3, radius: f64) -> EditEntry {
    EditEntry {
        space: NetSpace {
            degree: [3, 3],
            spans: [2, 2],
        },
        nodes: nodes.to_vec(),
        frame: EditFrame::World,
        offset,
        radius,
        mirror: None,
    }
}

/// The base of [`rectangle_base`] edited by `entries` alone.
fn with_entries(base: &FreeformBase, entries: &[EditEntry]) -> Result<FreeformEdited, FreeformEditError> {
    let edits = FreeformEdits {
        entries,
        ..FreeformEdits::default()
    };
    freeform_edited(&base.surface, RECTANGLE_SPACE, &base.bound, &edits)
}

/// The space of [`rectangle_base`].
const RECTANGLE_SPACE: NetSpace = NetSpace {
    degree: [3, 3],
    spans: [2, 2],
};

/// The displacement of every control point from the base to the edited net.
fn moves(base: &FreeformBase, edited: &FreeformEdited) -> Vec<Vec3> {
    edited
        .surface
        .points()
        .iter()
        .zip(base.surface.points())
        .map(|(s, b)| *s - *b)
        .collect()
}

#[test]
fn an_entry_in_the_space_of_the_net_moves_its_nodes_by_the_offset_and_the_falloff() {
    let (_, base) = rectangle_base([None; 4]);
    let up = Vec3::new(0.0, 0.0, 1.0);
    let edited = with_entries(&base, &[entry(&[[2, 2]], up, 0.0)]).expect("regular");
    let moved = moves(&base, &edited);
    for (k, d) in moved.iter().enumerate() {
        let expected = if k == 2 * 5 + 2 { up } else { Vec3::ZERO };
        assert!(d.dist(expected) < 1e-15, "control point {k}");
    }
    assert_eq!(
        edited.entries[0],
        EntryReport {
            moved: vec![12],
            kept: Some(1.0),
            replaced: false
        }
    );
    // The falloff of radius 2: (1 − (d / 3)²)² at the distance d, nothing beyond 2.
    let edited = with_entries(&base, &[entry(&[[2, 2]], up, 2.0)]).expect("regular");
    let moved = moves(&base, &edited);
    let weight = |d2: f64| (1.0 - d2 / 9.0) * (1.0 - d2 / 9.0);
    for (i, j, d2) in [(3, 2, 1.0), (3, 3, 2.0), (4, 2, 4.0)] {
        assert!((moved[i * 5 + j].z - weight(d2)).abs() < 1e-15, "({i}, {j})");
    }
    assert_eq!(moved[4 * 5 + 3], Vec3::ZERO);
}

#[test]
fn an_entry_moves_along_the_normal_of_the_surface_frame() {
    let (_, base) = rectangle_base([None; 4]);
    let push = EditEntry {
        frame: EditFrame::Surface,
        ..entry(&[[1, 3]], Vec3::new(0.0, 0.0, 2.0), 0.0)
    };
    let edited = with_entries(&base, &[push]).expect("regular");
    assert!(moves(&base, &edited)[5 + 3].dist(Vec3::new(0.0, 0.0, 2.0)) < 1e-12);
}

#[test]
fn an_entry_of_a_contained_space_is_refined_exactly_and_of_another_fitted() {
    let (_, base) = rectangle_base([None; 4]);
    let up = Vec3::new(0.0, 0.0, 1.0);
    for (space, replaced) in [
        (
            NetSpace {
                degree: [3, 3],
                spans: [1, 1],
            },
            false,
        ),
        (
            NetSpace {
                degree: [4, 3],
                spans: [1, 1],
            },
            true,
        ),
    ] {
        let coarse = EditEntry {
            space,
            ..entry(&[[1, 2]], up, 0.0)
        };
        let edited = with_entries(&base, std::slice::from_ref(&coarse)).expect("regular");
        assert_eq!(edited.entries[0].replaced, replaced);
        let own = crate::freeform_edits::entry_displacements(&coarse, 0, &base.surface, base.surface.points())
            .expect("in its space");
        let knots = space.knots().expect("knots");
        let worst = (0..=10)
            .flat_map(|i| (0..=10).map(move |j| (i as f64 / 10.0, j as f64 / 10.0)))
            .map(|(s, t)| {
                let field = pm_geometry::net_value(&knots[0], &knots[1], &own, s, t);
                (edited.surface.eval(s, t) - base.surface.eval(s, t)).dist(field)
            })
            .fold(0.0, f64::max);
        // Exact where the space is contained; a fit of a quartic by cubic spans otherwise.
        assert!(worst < if replaced { 1e-2 } else { 1e-14 }, "{worst}");
    }
}

#[test]
fn the_bound_control_points_keep_their_place_and_the_share_kept_is_reported() {
    let (_, base) = rectangle_base([Some(1), None, None, None]);
    let up = Vec3::new(0.0, 0.0, 1.0);
    // On the row next to the held side: nothing moves.
    let edited = with_entries(&base, &[entry(&[[2, 1]], up, 0.0)]).expect("regular");
    assert!(moves(&base, &edited).iter().all(|d| d.length() == 0.0));
    assert_eq!(edited.entries[0].kept, Some(0.0));
    // A falloff that reaches the held rows: what lies on them is dropped, the rest kept exactly.
    let edited = with_entries(&base, &[entry(&[[2, 3]], up, 2.0)]).expect("regular");
    let moved = moves(&base, &edited);
    assert_eq!(moved[2 * 5 + 1], Vec3::ZERO);
    assert_eq!(moved[2 * 5 + 3], up);
    let kept = edited.entries[0].kept.expect("moves");
    assert!(kept > 0.0 && kept < 1.0, "{kept}");
}

#[test]
fn a_mirrored_entry_moves_the_mirror_nodes_and_the_nodes_on_the_mirror_by_their_symmetric_part() {
    let (_, base) = rectangle_base([None; 4]);
    // The rectangle [0, 4] × [0, 3] is symmetric to the plane x = 2: the flip of i.
    let mirror = Some(Mirror {
        origin: Vec3::new(2.0, 0.0, 0.0),
        normal: Vec3::X,
    });
    let side = EditEntry {
        mirror,
        ..entry(&[[0, 2]], Vec3::new(1.0, 0.0, 1.0), 0.0)
    };
    let middle = EditEntry {
        mirror,
        ..entry(&[[2, 4]], Vec3::new(1.0, 0.0, 1.0), 0.0)
    };
    let edited = with_entries(&base, &[side, middle]).expect("regular");
    let moved = moves(&base, &edited);
    assert!(moved[2].dist(Vec3::new(1.0, 0.0, 1.0)) < 1e-15);
    assert!(moved[4 * 5 + 2].dist(Vec3::new(-1.0, 0.0, 1.0)) < 1e-15);
    assert!(moved[2 * 5 + 4].dist(Vec3::new(0.0, 0.0, 1.0)) < 1e-15);
    // A plane the nodes are not symmetric to.
    let skew = Some(Mirror {
        origin: Vec3::new(1.3, 0.0, 0.0),
        normal: Vec3::X,
    });
    let off = EditEntry {
        mirror: skew,
        ..entry(&[[0, 2]], Vec3::new(1.0, 0.0, 1.0), 0.0)
    };
    assert_eq!(
        with_entries(&base, &[off]).err(),
        Some(FreeformEditError::NotSymmetric { entry: 0 })
    );
}

#[test]
fn entries_that_fold_the_net_name_the_first_whose_sum_folds() {
    let (_, base) = rectangle_base([None; 4]);
    let gentle = entry(&[[2, 2]], Vec3::new(0.0, 0.0, 0.5), 0.0);
    let across = entry(&[[1, 2]], Vec3::new(10.0, 0.0, 0.0), 0.0);
    assert_eq!(
        with_entries(&base, &[gentle, across]).err(),
        Some(FreeformEditError::Folds {
            edit: FoldingEdit::Entry(1)
        })
    );
}

#[test]
fn a_tension_and_a_fullness_move_the_held_rows_and_keep_tangent_and_curvature() {
    let face = Face::quarter_cylinder();
    let map = face.map();
    let with = |tension: f64, fullness: f64| {
        let mut pieces = face.pieces([None, Some(2), None, None]);
        pieces[1][0].as_mut().expect("held").joint = FreeformJoint {
            tension,
            fullness,
            ..FreeformJoint::NONE
        };
        let input = FreeformInput {
            surface: &face.surface,
            map: &map,
            space: NetSpace {
                degree: [7, 3],
                spans: [1, 1],
            },
            pieces,
            lever: 30.0,
            softness: 0.0,
            lattice: None,
        };
        freeform_base(&input).expect("a net").surface
    };
    let (plain, pulled) = (with(1.0, 0.0), with(1.5, 0.75));
    let row = |net: &pm_geometry::NurbsSurface, k: usize| net.points()[(7 - k) * 4 + 1];
    let arm = |net: &pm_geometry::NurbsSurface| row(net, 1) - row(net, 0);
    assert!(arm(&pulled).dist(arm(&plain) * 1.5) < 1e-9);
    assert!(row(&pulled, 3).dist(row(&plain, 3)) < 1e-12, "the rows further in stay");
    for t in [0.0, 0.3, 1.0] {
        let d = pulled.derivatives(1.0, t, 2);
        let (across, bend) = (d.at(1, 0), d.at(2, 0));
        // At the angle π/2 the cylinder's normal is +y, and it bends away from it at 1 / RADIUS around.
        assert!(across.y.abs() < 1e-9, "tangent at {t}: {across:?}");
        let curvature = bend.y / across.dot(across);
        assert!((curvature + 1.0 / RADIUS).abs() < 1e-9, "curvature at {t}: {curvature}");
    }
}

/// The cylinder of radius 5 about the line x = 4, z = −3.5 along y, whose top line x = 4, z = 1.5 lies half a
/// millimetre over the second side of the rectangle, with that line in space and in its parameter plane.
fn cylinder_beside_the_rectangle() -> (Surface, Curve, PCurve) {
    let frame = Frame::new(Vec3::new(4.0, 0.0, -3.5), Vec3::Y, Vec3::Z).expect("a frame");
    (
        Surface::Cylinder(Cylinder::new(frame, 5.0)),
        Curve::Line(Line::new(Vec3::new(4.0, 0.0, 1.5), Vec3::Y)),
        PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::Y)),
    )
}

#[test]
fn a_side_with_a_target_comes_to_lie_on_it_with_its_tangent_and_curvature() {
    let face = Face::rectangle();
    let map = face.map();
    let (surface, curve, pcurve) = cylinder_beside_the_rectangle();
    for (range, blend) in [([0.0, 3.0], 0), ([0.5, 2.0], 1), ([0.0, 3.0], 9)] {
        let mut pieces = face.pieces([None; 4]);
        pieces[1][0] = Some(FreeformPiece {
            planes: None,
            order: 2,
            curve: &curve,
            tol: 1e-6,
            others: vec![OtherSide {
                surface: &surface,
                pcurve: &pcurve,
                facing: 1.0,
                left: true,
            }],
            joint: FreeformJoint {
                target: Some(range),
                blend,
                ..FreeformJoint::NONE
            },
        });
        let input = FreeformInput {
            surface: &face.surface,
            map: &map,
            space: NetSpace {
                degree: [5, 3],
                spans: [1, 1],
            },
            pieces,
            lever: 10.0,
            softness: 0.0,
            lattice: None,
        };
        let base = freeform_base(&input).expect("a net");
        for t in [0.0, 0.25, 1.0] {
            let d = base.surface.derivatives(1.0, t, 2);
            let on = Vec3::new(4.0, range[0] + (range[1] - range[0]) * t, 1.5);
            assert!(d.at(0, 0).dist(on) < 1e-9, "position at {t}: {:?}", d.at(0, 0));
            let (across, bend) = (d.at(1, 0), d.at(2, 0));
            assert!(across.z.abs() < 1e-9 && across.x > 0.0, "tangent at {t}: {across:?}");
            let curvature = bend.z / across.dot(across);
            assert!((curvature + 0.2).abs() < 1e-9, "curvature at {t}: {curvature}");
        }
        // The fourth row from the target, the first behind the held ones, and the opposite side.
        let z = |row: usize| base.surface.points()[(5 - row) * 4 + 1].z - 1.0;
        let last = z(2);
        let behind = if blend == 0 {
            0.0
        } else {
            last * blend as f64 / (blend + 1) as f64
        };
        assert!((z(3) - behind).abs() < 1e-9, "blend {blend}: {} against {behind}", z(3));
        assert_eq!(base.bound.iter().filter(|&&b| b).count(), 3 * 4);
    }
}

#[test]
fn a_softened_net_runs_more_evenly_and_stays_within_the_softness() {
    // A net over the rectangle with its inner control points up and down by a tenth.
    let (_, base) = rectangle_base([None; 4]);
    let points = base.surface.points().iter().enumerate().map(|(k, &p)| {
        let inner = (1..4).contains(&(k / 5)) && (1..4).contains(&(k % 5));
        p + Vec3::Z * if inner { 0.1 * [1.0, -1.0][k % 2] } else { 0.0 }
    });
    let wavy = pm_geometry::NurbsSurface::new(
        std::sync::Arc::clone(base.surface.u_knots()),
        std::sync::Arc::clone(base.surface.v_knots()),
        points.collect(),
        Vec::new(),
    );
    let surface = Surface::Nurbs(std::sync::Arc::new(wavy.expect("regular")));
    let face = Face::rectangle();
    let unit = [Vec2::ZERO, Vec2::X, Vec2::new(1.0, 1.0), Vec2::Y];
    let sides = [0, 1, 2, 3].map(|k| {
        vec![SidePiece {
            curve: PCurve::Line2(Line2::new(unit[k], unit[(k + 1) % 4] - unit[k])),
            t0: 0.0,
            t1: 1.0,
            reversed: false,
        }]
    });
    let map = SidesMap::new(&surface, sides).expect("four sides");
    let heights = |softness: f64| {
        let input = FreeformInput {
            surface: &surface,
            map: &map,
            space: RECTANGLE_SPACE,
            pieces: face.pieces([None; 4]),
            lever: 5.0,
            softness,
            lattice: None,
        };
        let net = freeform_base(&input).expect("a net").surface;
        let off = FreeformDeviation::of(&net, &surface, &|s, t| map.point(s, t))
            .largest
            .distance;
        let uneven: f64 = net
            .points()
            .windows(3)
            .map(|w| (w[0] - w[1] * 2.0 + w[2]).z.abs())
            .sum();
        (off, uneven)
    };
    let (nearest, little, more) = (heights(0.0), heights(0.005), heights(0.01));
    assert!(nearest.0 < 1e-9, "the net itself: {nearest:?}");
    for (softness, found) in [(0.005, little), (0.01, more)] {
        assert!(
            found.0 <= softness + 1e-5 && found.0 > 0.7 * softness,
            "{softness}: {found:?}"
        );
    }
    assert!(
        nearest.1 > little.1 && little.1 > more.1,
        "{nearest:?}, {little:?}, {more:?}"
    );
}

#[test]
fn a_layer_moves_along_the_surface_and_takes_in_the_strokes_after_it() {
    let (_, base) = rectangle_base([Some(1), None, None, None]);
    let mut displacements = vec![Vec3::ZERO; 25];
    displacements[2 * 5 + 3] = Vec3::new(0.1, 0.2, 0.5);
    displacements[2 * 5 + 1] = Vec3::new(0.0, 0.0, 0.4);
    let layer = EditLayer {
        space: RECTANGLE_SPACE,
        displacements,
    };
    let strokes = [
        EditStroke::Move(entry(&[[2, 2], [2, 0]], Vec3::new(0.0, 0.0, 1.0), 0.0)),
        EditStroke::Even {
            space: RECTANGLE_SPACE,
            nodes: vec![[2, 3]],
            part: Evening::Height,
            share: 0.5,
        },
    ];
    let apply = |layer: &EditLayer, strokes: &[EditStroke]| {
        let edits = FreeformEdits {
            entries: &[],
            layer: Some(layer),
            strokes,
        };
        freeform_edited(&base.surface, RECTANGLE_SPACE, &base.bound, &edits).expect("regular")
    };
    let first = apply(&layer, &[]);
    let moved = moves(&base, &first);
    assert!(
        moved[2 * 5 + 3].dist(Vec3::new(0.1, 0.2, 0.5)) < 1e-12,
        "u along x, v along y, up"
    );
    assert_eq!(moved[2 * 5 + 1], Vec3::ZERO, "a bound control point stays");
    let same = first.layer.as_ref().expect("a layer");
    let nearly = |(a, b): (&Vec3, &Vec3)| a.dist(*b) < 1e-15;
    assert!(
        same.displacements.iter().zip(&layer.displacements).all(nearly),
        "a layer alone is reported as it is"
    );
    let both = apply(&layer, &strokes);
    let folded = both.layer.clone().expect("a layer");
    assert!(folded.displacements[2 * 5 + 2].dist(Vec3::Z) < 1e-12);
    assert!(
        folded.displacements[2 * 5].length() < 1e-15,
        "a stroke on a bound control point adds nothing"
    );
    assert!(
        folded.displacements[2 * 5 + 1].dist(Vec3::Z * 0.4) < 1e-12,
        "the layer keeps what an Edge binds now"
    );
    let alone = apply(&folded, &[]);
    for (a, b) in alone.surface.points().iter().zip(both.surface.points()) {
        assert!(a.dist(*b) < 1e-12);
    }
}

#[test]
fn an_evening_out_moves_the_picked_points_alone_and_only_in_the_part_asked_for() {
    let (_, base) = rectangle_base([None; 4]);
    let bump = [EditEntry {
        offset: Vec3::new(0.3, 0.0, 0.6),
        ..entry(&[[2, 2]], Vec3::ZERO, 0.0)
    }];
    let after = |part: Evening, share: f64, nodes: Vec<[usize; 2]>| {
        let strokes = [EditStroke::Even {
            space: RECTANGLE_SPACE,
            nodes,
            part,
            share,
        }];
        let edits = FreeformEdits {
            entries: &bump,
            layer: None,
            strokes: &strokes,
        };
        let edited = freeform_edited(&base.surface, RECTANGLE_SPACE, &base.bound, &edits).expect("regular");
        moves(&base, &edited)
    };
    let picked = vec![[2, 2]];
    let middle = 2 * 5 + 2;
    assert!(after(Evening::Full, 1.0, picked.clone())[middle].length() < 1e-12);
    assert!(after(Evening::Height, 1.0, picked.clone())[middle].dist(Vec3::X * 0.3) < 1e-12);
    assert!(after(Evening::Flow, 1.0, picked.clone())[middle].dist(Vec3::Z * 0.6) < 1e-12);
    assert!(after(Evening::Full, 0.5, picked)[middle].dist(Vec3::new(0.15, 0.0, 0.3)) < 1e-12);
    let beside = after(Evening::Full, 1.0, vec![[1, 2]]);
    assert!(
        beside[middle].dist(Vec3::new(0.3, 0.0, 0.6)) < 1e-12,
        "a point not picked stays"
    );
    assert!(
        beside[5 + 2].z > 0.05,
        "a picked neighbour comes along: {:?}",
        beside[5 + 2]
    );
}

#[test]
fn a_layer_of_a_coarser_space_is_refined_and_one_that_folds_is_named() {
    let (_, base) = rectangle_base([None; 4]);
    let coarse = NetSpace {
        degree: [3, 3],
        spans: [1, 1],
    };
    let layer = |height: Vec3| EditLayer {
        space: coarse,
        displacements: (0..16).map(|k| if k == 5 { height } else { Vec3::ZERO }).collect(),
    };
    let apply = |layer: &EditLayer| {
        let edits = FreeformEdits {
            entries: &[],
            layer: Some(layer),
            strokes: &[],
        };
        freeform_edited(&base.surface, RECTANGLE_SPACE, &base.bound, &edits)
    };
    let edited = apply(&layer(Vec3::Z)).expect("regular");
    // The basis function (1, 1) of one span of degree 3 is (4 / 9)² at a third.
    let at = edited.surface.eval(1.0 / 3.0, 1.0 / 3.0).z - 1.0;
    assert!((at - 16.0 / 81.0).abs() < 1e-12, "{at}");
    assert_eq!(edited.layer.expect("a layer").space, RECTANGLE_SPACE);
    assert_eq!(
        apply(&layer(Vec3::new(40.0, 0.0, 0.0))).err(),
        Some(FreeformEditError::Folds {
            edit: FoldingEdit::Layer
        })
    );
}

/// A stroke that does `motion` to `nodes` of the rectangle's base in the axes of `frame`, about their middle, without
/// falloff or mirror.
fn transform(nodes: &[[usize; 2]], frame: EditFrame, motion: NetMotion) -> EditTransform {
    EditTransform {
        space: RECTANGLE_SPACE,
        nodes: nodes.to_vec(),
        frame,
        at: nodes[0],
        centre: None,
        motion,
        radius: 0.0,
        mirror: None,
    }
}

/// The base of [`rectangle_base`] changed by `strokes` alone.
fn with_strokes(base: &FreeformBase, strokes: &[EditStroke]) -> Result<FreeformEdited, FreeformEditError> {
    let edits = FreeformEdits {
        strokes,
        ..FreeformEdits::default()
    };
    freeform_edited(&base.surface, RECTANGLE_SPACE, &base.bound, &edits)
}

/// The scaling along the axis `axis` by `factor`.
fn along(axis: usize, factor: f64) -> NetMotion {
    NetMotion::Scale {
        axis: Some(axis),
        factor,
    }
}

/// The row of control points i = 2 of the rectangle's base.
const ROW: [[usize; 2]; 5] = [[2, 0], [2, 1], [2, 2], [2, 3], [2, 4]];

/// The middle of the points of [`ROW`] in the net `points`.
fn middle_of_row(points: &[Vec3]) -> Vec3 {
    points[10..15].iter().fold(Vec3::ZERO, |sum, p| sum + *p) * 0.2
}

#[test]
fn a_turn_and_a_scaling_move_the_picked_points_by_one_map_about_their_middle() {
    let (_, base) = rectangle_base([None; 4]);
    let points = base.surface.points().to_vec();
    let centre = middle_of_row(&points);
    let angle = 0.3;
    let turn = NetMotion::Turn { axis: 2, angle };
    let both = NetMotion::Scale {
        axis: None,
        factor: 1.2,
    };
    // Against the maps written out for a net in the plane z = 0.
    type Map = Box<dyn Fn(Vec3) -> Vec3>;
    let cases: [(NetMotion, Map); 3] = [
        (
            turn,
            Box::new(move |d: Vec3| {
                Vec3::new(
                    d.x * cos(angle) - d.y * sin(angle),
                    d.x * sin(angle) + d.y * cos(angle),
                    d.z,
                )
            }),
        ),
        (along(1, 0.6), Box::new(|d: Vec3| Vec3::new(d.x, d.y * 0.6, d.z))),
        (both, Box::new(|d: Vec3| d * 1.2)),
    ];
    for (motion, map) in cases {
        let stroke = EditStroke::Transform(transform(&ROW, EditFrame::World, motion));
        let edited = with_strokes(&base, &[stroke]).expect("regular");
        for (k, (p, q)) in points.iter().zip(edited.surface.points()).enumerate() {
            let expected = match (10..15).contains(&k) {
                true => centre + map(*p - centre),
                false => *p,
            };
            assert!(q.dist(expected) < 1e-12, "{motion:?}, control point {k}");
        }
        assert_eq!(edited.stroke_kept, Some(1.0));
        // The layer it is summed into makes the same net alone.
        let layer = edited.layer.as_ref().expect("a layer");
        let alone = FreeformEdits {
            layer: Some(layer),
            ..FreeformEdits::default()
        };
        let again = freeform_edited(&base.surface, RECTANGLE_SPACE, &base.bound, &alone).expect("regular");
        for (a, b) in again.surface.points().iter().zip(edited.surface.points()) {
            assert!(a.dist(*b) < 1e-12);
        }
    }
}

#[test]
fn a_control_point_can_be_the_centre_and_the_net_before_the_stroke_counts() {
    let (_, base) = rectangle_base([None; 4]);
    // The end of the row stays, the row fans about it, on the net a move before it made.
    let lift = EditStroke::Move(entry(&[[2, 0]], Vec3::Z, 0.0));
    let fan = EditTransform {
        centre: Some([2, 0]),
        ..transform(&ROW, EditFrame::World, along(1, 0.5))
    };
    let edited = with_strokes(&base, &[lift, EditStroke::Transform(fan.clone())]).expect("regular");
    let (before, after) = (base.surface.points(), edited.surface.points());
    let centre = before[10] + Vec3::Z;
    assert!(after[10].dist(centre) < 1e-12);
    for k in 11..15 {
        let expected = Vec3::new(before[k].x, centre.y + (before[k].y - centre.y) * 0.5, before[k].z);
        assert!(after[k].dist(expected) < 1e-12, "control point {k}");
    }
    // The centre need not be picked.
    let beside = EditTransform {
        centre: Some([0, 0]),
        ..fan
    };
    let edited = with_strokes(&base, &[EditStroke::Transform(beside)]).expect("regular");
    let expected = before[0].y + (before[14].y - before[0].y) * 0.5;
    assert!((edited.surface.points()[14].y - expected).abs() < 1e-12);
}

#[test]
fn a_factor_of_zero_flattens_the_picked_points_into_a_plane() {
    let (_, base) = rectangle_base([None; 4]);
    let bump = EditStroke::Move(entry(&[[2, 2], [1, 1]], Vec3::new(0.1, 0.0, 0.8), 1.0));
    let all: Vec<[usize; 2]> = (0..25).map(|k| [k / 5, k % 5]).collect();
    // In the axes of the Surface at a control point, and in ones that lean.
    let lean = Frame::new(Vec3::ZERO, Vec3::new(0.2, 0.1, 1.0), Vec3::X).expect("a frame");
    let leaning = EditFrame::Plane {
        x: lean.x(),
        y: lean.y(),
        normal: lean.z(),
    };
    for (frame, normal) in [(EditFrame::Surface, Vec3::Z), (leaning, lean.z())] {
        let flat = EditStroke::Transform(transform(&all, frame, along(2, 0.0)));
        let edited = with_strokes(&base, &[bump.clone(), flat]).expect("a flat net is regular");
        let points = edited.surface.points();
        let height = points[0].dot(normal);
        assert!(points.iter().all(|p| (p.dot(normal) - height).abs() < 1e-12));
    }
    // One row inside brought together into one point leaves a regular net, all of it does not.
    let onto_a_point = NetMotion::Scale {
        axis: None,
        factor: 0.0,
    };
    let gathered = |nodes: &[[usize; 2]]| {
        let stroke = transform(nodes, EditFrame::World, onto_a_point);
        with_strokes(&base, &[EditStroke::Transform(stroke)])
    };
    let points = gathered(&ROW).expect("regular").surface.points().to_vec();
    assert!((10..15).all(|k| points[k].dist(points[12]) < 1e-12));
    assert_eq!(
        gathered(&all).err(),
        Some(FreeformEditError::Folds {
            edit: FoldingEdit::Layer
        })
    );
}

#[test]
fn the_points_around_follow_a_motion_by_its_weighted_share_and_one_point_alone_stays() {
    let (_, base) = rectangle_base([None; 4]);
    let points = base.surface.points().to_vec();
    let turn = NetMotion::Turn { axis: 2, angle: 0.4 };
    let stroke = |nodes: &[[usize; 2]], motion, radius| {
        let stroke = EditTransform {
            radius,
            ..transform(nodes, EditFrame::World, motion)
        };
        with_strokes(&base, &[EditStroke::Transform(stroke)]).expect("regular")
    };
    let centre = middle_of_row(&points);
    // One row beside the picked one: the weight at the distance 1 of the radius 1 is (1 − 1/4)².
    let share = 0.75 * 0.75;
    let turned = stroke(&ROW, turn, 1.0);
    let scaled = stroke(&ROW, along(1, 0.5), 1.0);
    for (k, &point) in points.iter().enumerate().skip(15).take(5) {
        let d = point - centre;
        let (c, s) = (cos(0.4 * share), sin(0.4 * share));
        let expected = centre + Vec3::new(d.x * c - d.y * s, d.x * s + d.y * c, d.z);
        assert!(turned.surface.points()[k].dist(expected) < 1e-12, "turned {k}");
        let expected = centre + Vec3::new(d.x, d.y * (1.0 - 0.5 * share), d.z);
        assert!(scaled.surface.points()[k].dist(expected) < 1e-12, "scaled {k}");
    }
    assert!(moves(&base, &turned)[20..].iter().all(|d| *d == Vec3::ZERO));
    // A single point is its own middle: it stays, and with a falloff those around it turn about it.
    let alone = stroke(&[[2, 2]], turn, 0.0);
    assert!(moves(&base, &alone).iter().all(|d| d.length() < 1e-15));
    assert_eq!(alone.layer.as_ref().expect("a layer").displacements.len(), 25);
    let around = stroke(&[[2, 2]], turn, 1.0);
    let moved = moves(&base, &around);
    assert!(moved[12].length() < 1e-15 && moved[11].length() > 0.01 && moved[7].length() > 0.01);
}

#[test]
fn the_rows_run_along_the_control_polygon_inside_at_the_ends_and_at_a_corner() {
    // A net of 3 × 3 control points in the plane, one drawn aside.
    let mut points: Vec<Vec3> = (0..9).map(|k| Vec3::new((k / 3) as f64, (k % 3) as f64, 0.0)).collect();
    points[5] = Vec3::new(1.5, 2.5, 0.0);
    let frames = [[Vec3::X, Vec3::Y, Vec3::Z]; 9];
    let rows = freeform_rows([3, 3], &points, &frames);
    let unit = |x: f64, y: f64| Vec3::new(x, y, 0.0).normalized().expect("a direction");
    // Inside from the neighbour before to the one after, whatever the control point itself does.
    assert!(rows[4][0].dist(Vec3::X) < 1e-15);
    assert!(rows[4][1].dist(unit(0.5, 2.5)) < 1e-15);
    // At the end of a row from its neighbour, along the side as inside of it.
    assert!(rows[5][1].dist(unit(0.5, 1.5)) < 1e-15);
    assert!(rows[5][0].dist(Vec3::X) < 1e-15);
    // At a corner along both sides.
    assert!(rows[8][0].dist(unit(0.5, -0.5)) < 1e-15);
    assert!(rows[8][1].dist(Vec3::Y) < 1e-15);
    assert!(rows.iter().all(|axes| axes[2] == Vec3::Z));
    // Control points at one place: the axis of the Surface.
    points[0] = points[1];
    assert_eq!(freeform_rows([3, 3], &points, &frames)[0][1], Vec3::Y);
}

#[test]
fn a_move_along_the_rows_goes_with_the_net_as_it_is_also_from_another_space() {
    let (_, base) = rectangle_base([None; 4]);
    // The neighbour of a control point is drawn aside; the point slides along the row as it runs then.
    let aside = EditStroke::Move(entry(&[[3, 2]], Vec3::new(0.0, 0.4, 0.0), 0.0));
    let slide = EditEntry {
        frame: EditFrame::Rows,
        ..entry(&[[2, 2]], Vec3::new(0.25, 0.0, 0.0), 0.0)
    };
    let edited = with_strokes(&base, &[aside, EditStroke::Move(slide.clone())]).expect("regular");
    let points = base.surface.points();
    let row = (points[17] + Vec3::Y * 0.4 - points[7]).normalized().expect("a row");
    assert!((edited.surface.points()[12] - points[12]).dist(row * 0.25) < 1e-12);
    // An entry of a coarser space: the rows of a plane net run along x and y there as well.
    let coarse = EditEntry {
        space: NetSpace {
            degree: [3, 3],
            spans: [1, 1],
        },
        nodes: vec![[1, 1]],
        ..slide
    };
    let in_the_world = EditEntry {
        frame: EditFrame::World,
        ..coarse.clone()
    };
    let [a, b] = [coarse, in_the_world].map(|entry| moves(&base, &with_entries(&base, &[entry]).expect("regular")));
    assert!(a.iter().zip(&b).all(|(a, b)| a.dist(*b) < 1e-9));
    assert!(a.iter().any(|d| d.x > 0.01));
}

#[test]
fn a_mirrored_stroke_moves_a_picked_point_as_far_whether_its_image_is_picked_or_not() {
    let (_, base) = rectangle_base([None; 4]);
    // The rectangle [0, 4] × [0, 3] is symmetric to the plane y = 1.5: the flip of j.
    let mirror = Some(Mirror {
        origin: Vec3::new(0.0, 1.5, 0.0),
        normal: Vec3::Y,
    });
    let lifted = |nodes: &[[usize; 2]]| {
        let entry = EditEntry {
            mirror,
            ..entry(nodes, Vec3::new(0.0, 0.0, 0.5), 0.0)
        };
        moves(
            &base,
            &with_strokes(&base, &[EditStroke::Move(entry)]).expect("regular"),
        )
    };
    // One side, both sides and the point on the plane go as far as the hand.
    for nodes in [&[[2, 0]][..], &[[2, 0], [2, 4]], &[[2, 0], [2, 2]]] {
        let moved = lifted(nodes);
        assert!(moved[10].dist(Vec3::Z * 0.5) < 1e-15 && moved[14].dist(Vec3::Z * 0.5) < 1e-15);
    }
    // Two points beside the plane drawn together: their images do the same mirrored.
    let half = EditTransform {
        mirror,
        ..transform(&[[2, 0], [2, 1]], EditFrame::World, along(1, 0.5))
    };
    let moved = moves(
        &base,
        &with_strokes(&base, &[EditStroke::Transform(half)]).expect("regular"),
    );
    assert!(moved[10].y > 0.01 && moved[11].y < -0.01);
    assert!((moved[14].y + moved[10].y).abs() < 1e-12 && (moved[13].y + moved[11].y).abs() < 1e-12);
    // The whole row lies evenly about the plane: drawn together it does what it does without a mirror; turned in the
    // plane of the net it cannot be symmetric but by staying.
    let row = |motion, mirror| {
        let stroke = EditTransform {
            mirror,
            ..transform(&ROW, EditFrame::World, motion)
        };
        moves(
            &base,
            &with_strokes(&base, &[EditStroke::Transform(stroke)]).expect("regular"),
        )
    };
    let [with, without] = [mirror, None].map(|mirror| row(along(1, 0.7), mirror));
    assert!(with.iter().zip(&without).all(|(a, b)| a.dist(*b) < 1e-12));
    let small = row(NetMotion::Turn { axis: 2, angle: 1e-3 }, mirror);
    assert!(small.iter().all(|d| d.x.abs() < 1e-12), "{small:?}");
}

#[test]
fn the_control_points_a_held_side_binds_stay_in_a_turn_and_the_share_kept_is_told() {
    let (_, base) = rectangle_base([Some(1), None, None, None]);
    let stroke = transform(&ROW, EditFrame::World, along(1, 0.5));
    let edited = with_strokes(&base, &[EditStroke::Transform(stroke)]).expect("regular");
    for (d, bound) in moves(&base, &edited).iter().zip(&base.bound) {
        assert!(!bound || *d == Vec3::ZERO);
    }
    let kept = edited.stroke_kept.expect("a stroke that moves");
    assert!(kept > 0.0 && kept < 1.0, "{kept}");
}
