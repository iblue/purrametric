//! The curves and Faces of other features in the cage, beyond the sketch curves of the tools' own cases: Revolve, Sweep,
//! Loft and Match from the Edges of a NURBS curve and of an intersection curve, Pull onto a torus, and From Faces on the
//! Faces of a loft and of a fillet. Every case reads the result back as the UI would: the cage as the session exports
//! it, its limit points from the layout of that cage, and the distance of those points from the geometry they follow.

use pm_numerics::{LINEAR_RESOLUTION, Vec2, Vec3};
use pm_protocol::feature::{BasePlane, GuideInfluence, PlaneChoice};
use pm_protocol::measure::{IsolineDirections, MeasureItemView};
use pm_protocol::model::{CurveKind, ViewKind};
use pm_protocol::sketch::FrameView;
use pm_protocol::subd::{
    SubdAnchor, SubdElement, SubdExport, SubdKind, SubdLine, SubdMatchContinuity, SubdOp, SubdPlacement, SubdPullMode,
};
use pm_subd::GeometrySource;

use super::subd_intersection_path::{Path, near_profile};
use super::subd_session::{Answer, Cage3, state_of, subd_error, vertex};
use super::subd_tools::{Model, Seen};
use super::subd_tools_cases::pulled;
use super::*;

/// How far a point may lie from the geometry it was put on, in mm: the limit solve ends within the linear resolution of
/// its target, and the nearest point of the target the distance is measured to is itself found to the linear resolution.
const ON_TARGET: f64 = 2.0 * LINEAR_RESOLUTION;

/// The major and the minor radius of the torus of the Pull case, in mm: the circle of radius 5 about (30, 0) turned
/// about the y axis.
const TORUS_MAJOR: f64 = 30.0;
const TORUS_MINOR: f64 = 5.0;

/// The faces per direction of the tools of the Edge cases, along the curve and across it.
const CURVE_FACES: [u32; 2] = [4, 4];

/// The positions of the vertices of the open cage, by their numbers in ascending order, as the session exports them
/// (exact, not rounded to the single precision of the views), and the limit points of those vertices.
///
/// Invariant: both have one entry per vertex of the cage, in the same order.
struct Points {
    cage: Vec<Vec3>,
    limit: Vec<Vec3>,
}

impl Points {
    /// The points of the cage the session holds: exported, read back, and its limit points taken from the layout.
    fn of(cage: &mut Cage3) -> Points {
        let ReplyBody::SubdMesh { content } = cage.ui.send(RequestBody::ExportSubdMesh { what: SubdExport::Cage })
        else {
            panic!("the cage as a mesh")
        };
        let built = pm_subd::Cage::from_obj(&content, &pm_subd::ObjOptions::default()).expect("the cage reads back");
        let layout = built.layout(pm_subd::SubdFaces::Merged).expect("the cage has a layout");
        let cage = built.positions();
        let limit = (0..cage.len())
            .map(|k| layout.limit_position(pm_subd::VertexIndex::from_at(k), &cage))
            .collect();
        Points { cage, limit }
    }
}

/// The Faces of the part as targets, as Pull measures against them.
fn targets(ui: &mut Ui, faces: &[NameId]) -> pm_features::SurfaceTargets {
    let part = state_of(ui);
    let mut table = crate::names::NameTable::new();
    let ids = table.resync(&ui.nodes, faces).expect("the names of the session");
    let names: Vec<pm_naming::Name> = ids.iter().map(|&id| table.name(id).expect("a name").clone()).collect();
    pm_features::SurfaceTargets::new(part.current(), &names).expect("Faces are targets")
}

/// The distance of `point` from the nearest point of the targets.
fn distance_from(targets: &pm_features::SurfaceTargets, point: Vec3) -> f64 {
    let (foot, _) = targets.nearest(point).expect("the targets have a nearest point");
    point.dist(foot)
}

/// The cage faces a request created.
fn created_faces(answer: &Answer) -> usize {
    answer.created.iter().filter(|e| e.kind == SubdKind::Face).count()
}

/// The vertices 1 to `count` as elements of a chain.
fn chain(count: u32) -> Vec<SubdElement> {
    (1..=count).map(vertex).collect()
}

/// An Edge of the model as the geometry a cage point can lie on: the points within [`ON_TARGET`] of every Face the Edge
/// is shared by, and, for the boundary Edge of a single Face, also of the plane z = `height` the Edge lies in.
///
/// Invariant: `supports` holds every Face of the Edge, one target each; `height` is set exactly for an Edge of one Face,
/// whose Face alone does not fix the curve.
struct Curve {
    supports: Vec<pm_features::SurfaceTargets>,
    height: Option<f64>,
}

impl Curve {
    fn holds(&self, point: Vec3) -> bool {
        self.supports.iter().all(|t| distance_from(t, point) < ON_TARGET)
            && self.height.is_none_or(|z| (point.z - z).abs() < ON_TARGET)
    }

    /// How many of `points` lie on the curve.
    fn count(&self, points: &[Vec3]) -> usize {
        points.iter().filter(|&&p| self.holds(p)).count()
    }
}

/// The Edges of the part the cases take: the two boundary Edges of the sheet of the spline, NURBS curves in the planes
/// z = 0 and z = 4, and the intersection curve of the two cylinders.
#[derive(Clone, Copy, Debug)]
enum Which {
    SheetBottom,
    SheetTop,
    Intersection,
}

const EVERY_EDGE: [Which; 3] = [Which::SheetBottom, Which::SheetTop, Which::Intersection];

/// An Edge of the part before the cage and what the cases of the tools need of it.
struct Source {
    edge: NameId,
    curve: Curve,
    /// The axis of the Revolve: it does not meet the Edge and the Edge nowhere runs along the direction of the turn about
    /// it, so the surface of revolution is regular.
    axis: SubdLine,
    /// A curve with its ends, to sweep the Edge along and to sweep along the Edge: its direction is nowhere that of the
    /// Edge, so the surface of the sweep is regular.
    partner: (NameId, Vec3, Vec3),
    /// The frame and the length of a row of faces beside the Edge, along it, for Match.
    row: (FrameView, f64),
}

impl Source {
    /// The Edge `which` of the part of `model`.
    fn of(model: &mut Model, which: Which) -> Source {
        let (edge, axis, partner, row) = match which {
            // The Edge of the crossing of the cylinders runs along z where it passes (20, 10, 0): the axis is z, the partner
            // the line of the sketch, and the row stands beside it along z.
            Which::Intersection => (
                model
                    .edges_of(CurveKind::Nurbs)
                    .into_iter()
                    .find(|e| e.1 == 2)
                    .expect("an intersection curve")
                    .0,
                SubdLine {
                    origin: [-10.0, -10.0, 0.0],
                    direction: [0.0, 0.0, 1.0],
                },
                (
                    model.edge_at([10.0, 0.0, 0.0]),
                    Vec3::new(0.0, 0.0, 0.0),
                    Vec3::new(20.0, 0.0, 0.0),
                ),
                (
                    FrameView {
                        origin: [22.0, 10.0, -8.0],
                        x: [0.0, 0.0, 1.0],
                        y: [0.0, 1.0, 0.0],
                        z: [-1.0, 0.0, 0.0],
                    },
                    16.0,
                ),
            ),
            // The Edges of the sheet lie in horizontal planes: the axis is the y axis, 10 beside them, the partner the
            // vertical Edge of the block, and the row stands 3 above the Edge along x.
            Which::SheetBottom | Which::SheetTop => {
                let height = if matches!(which, Which::SheetBottom) { 0.0 } else { 4.0 };
                let edge = model
                    .edges_of(CurveKind::Nurbs)
                    .into_iter()
                    .filter(|e| e.1 == 1)
                    .map(|e| e.0)
                    .find(|&e| (model.middle_of(e)[2] - height).abs() < ON_TARGET)
                    .expect("a boundary Edge of the sheet at the height");
                (
                    edge,
                    SubdLine {
                        origin: [-10.0, 0.0, 0.0],
                        direction: [0.0, 1.0, 0.0],
                    },
                    (
                        model.edge_at([20.0, 0.0, 5.0]),
                        Vec3::new(20.0, 0.0, 0.0),
                        Vec3::new(20.0, 0.0, 10.0),
                    ),
                    (
                        FrameView {
                            origin: [0.0, 40.0, height + 3.0],
                            x: [1.0, 0.0, 0.0],
                            y: [0.0, 1.0, 0.0],
                            z: [0.0, 0.0, 1.0],
                        },
                        30.0,
                    ),
                )
            }
        };
        let faces: Vec<NameId> = model
            .view
            .faces
            .iter()
            .filter(|f| f.edges.iter().any(|e| e.edge == edge))
            .map(|f| f.face)
            .collect();
        let supports = faces.iter().map(|&f| targets(&mut model.cage.ui, &[f])).collect();
        let height = (faces.len() == 1).then(|| model.middle_of(edge)[2]);
        Source {
            edge,
            curve: Curve { supports, height },
            axis,
            partner,
            row,
        }
    }

    /// The curvature of the sharpest point of the Edge, in 1/mm, as the comb of the session reads it.
    fn peak_curvature(&self, model: &mut Model) -> f64 {
        let ReplyBody::Comb { combs, .. } = model.cage.ui.send(RequestBody::Comb {
            view: ViewKind::Main,
            objects: vec![self.edge],
            density: COMB_TEETH,
            lines: 1,
            directions: IsolineDirections::U,
        }) else {
            panic!("a comb")
        };
        combs[0].peak.expect("the Edge is curved").curvature
    }

    /// The length of the Edge and the largest sag of a chord of it over one of `spans` equal parts of its length: the
    /// curvature of its sharpest point times the square of the length of the part over eight, which no curve of that
    /// curvature exceeds.
    fn sag(&self, model: &mut Model, spans: u32) -> f64 {
        let ReplyBody::Measure { measure } = model.cage.ui.send(RequestBody::Measure {
            view: ViewKind::Main,
            objects: vec![self.edge],
        }) else {
            panic!("a measurement")
        };
        let MeasureItemView::Edge { length, .. } = measure.items[0] else {
            panic!("an Edge")
        };
        let curvature = self.peak_curvature(model);
        let part = length / f64::from(spans);
        curvature * part * part / SAG_DIVISOR
    }
}

/// The teeth of the comb the sharpest curvature of an Edge is read from: the most the request takes, so the sharpest tooth
/// stands as near to the sharpest point as the request allows.
const COMB_TEETH: u32 = 1000;

/// The sag of the chord of a curve of curvature κ over a length s is at most κ s² / 8: the circle of that curvature
/// through the ends of the chord.
const SAG_DIVISOR: f64 = 8.0;

#[test]
fn a_revolve_of_an_edge_starts_the_surface_on_the_edge() {
    for which in EVERY_EDGE {
        let mut model = Model::build();
        let source = Source::of(&mut model, which);
        let revolved = model.cage.edit(vec![SubdOp::Revolve {
            curves: vec![source.edge],
            axis: source.axis,
            angle: std::f64::consts::PI,
            faces: CURVE_FACES,
        }]);
        assert_eq!(created_faces(&revolved), 16, "{which:?}");
        assert!(revolved.view.error.is_none(), "{which:?}: {:?}", revolved.view.error);
        let points = Points::of(&mut model.cage);
        assert_eq!(points.cage.len(), 25, "{which:?}: 5 × 5 vertices");
        // The first row of five vertices has its limit points on the curve; the rows turned away from it have none there.
        assert_eq!(source.curve.count(&points.limit), 5, "{which:?}");
    }
}

#[test]
fn a_sweep_along_an_edge_or_of_an_edge_is_regular_and_its_first_section_is_the_profile() {
    // The Edge is carried along its partner: the first section of 3 faces is the Edge.
    for which in EVERY_EDGE {
        let mut model = Model::build();
        let source = Source::of(&mut model, which);
        let swept = model.cage.edit(vec![SubdOp::Sweep {
            profiles: vec![source.edge],
            path: vec![source.partner.0],
            rail: None,
            faces: [3, 6],
        }]);
        assert_eq!(created_faces(&swept), 18, "{which:?}");
        assert!(swept.view.error.is_none(), "{which:?}: {:?}", swept.view.error);
        let points = Points::of(&mut model.cage);
        assert_eq!(
            points.cage.len(),
            4 * 7,
            "{which:?}: 4 vertices per section, 7 sections"
        );
        assert_eq!(source.curve.count(&points.limit), 4, "{which:?}: the first section");
    }
    // The partner is carried along an Edge of the sheet as a rigid profile and the Sweep is refused: the Edges of the sheet
    // are the cubic x = 10 t, y through (0, 40), (1, 50), (2, 45), (3, 55) at t = 0 … 3 (the spline of the sketch), in a
    // plane, whose frame turns with the tangent, so that the point of the profile at the offset u from the start of the
    // path moves along the path by 1 − κ a with a = u · N the same all along it. The vertical Edge of the block is 44 mm
    // from the start (0, 40): a = −32.5 mm, and the curvature runs from −0.018 to −0.137 at t = 1 and to 0.137 at t = 2,
    // so the speed is 1 + 32.5 κ: 5.4 at the most and −3.4 at the least; it changes its sign (at κ = −0.031) and the
    // surface folds.
    for which in [Which::SheetBottom, Which::SheetTop] {
        let mut model = Model::build();
        let source = Source::of(&mut model, which);
        let refused = model.cage.refused(RequestBody::EditSubd {
            ops: vec![SubdOp::Sweep {
                profiles: vec![source.partner.0],
                path: vec![source.edge],
                rail: None,
                faces: [3, 6],
            }],
            quality: None,
        });
        assert_eq!(subd_error(refused).code, SWEEP_FOLDS, "{which:?}");
    }
}

#[test]
fn a_loft_through_edges_of_a_nurbs_curve_and_an_intersection_curve_starts_and_ends_on_them() {
    for (first, last) in [
        (Which::SheetBottom, Which::SheetTop),
        (Which::Intersection, Which::SheetBottom),
    ] {
        let mut model = Model::build();
        let (first_source, last_source) = (Source::of(&mut model, first), Source::of(&mut model, last));
        let lofted = model.cage.edit(vec![SubdOp::Loft {
            sections: vec![vec![first_source.edge], vec![last_source.edge]],
            faces: [4, 3],
            closed: false,
        }]);
        assert_eq!(created_faces(&lofted), 12, "{first:?} to {last:?}");
        assert!(
            lofted.view.error.is_none(),
            "{first:?} to {last:?}: {:?}",
            lofted.view.error
        );
        let points = Points::of(&mut model.cage);
        assert_eq!(
            points.cage.len(),
            5 * 4,
            "{first:?} to {last:?}: 5 vertices per row, 4 rows"
        );
        assert_eq!(first_source.curve.count(&points.limit), 5, "{first:?}: the first row");
        assert_eq!(last_source.curve.count(&points.limit), 5, "{last:?}: the last row");
    }
}

#[test]
fn a_match_to_an_edge_puts_the_chain_on_it_within_the_sag_of_its_chords() {
    for which in EVERY_EDGE {
        let mut model = Model::build();
        let source = Source::of(&mut model, which);
        let (frame, length) = source.row;
        model.cage.edit(vec![SubdOp::Plane {
            placement: SubdPlacement {
                frame,
                anchor: SubdAnchor::Corner,
            },
            length,
            width: 4.0,
            faces: [4, 2],
        }]);
        let matched = model.cage.edit(vec![SubdOp::Match {
            chain: chain(5),
            target: vec![source.edge],
            continuity: SubdMatchContinuity::G0,
            associative: false,
        }]);
        assert!(matched.view.error.is_none(), "{which:?}: {:?}", matched.view.error);
        // The surface follows the Edge between the samples as a cubic spline does: no further from it than the chord of
        // a part of the Edge as long as one span of the chain.
        let deviation = matched.deviation.expect("a Match measures its distance");
        let bound = source.sag(&mut model, 4);
        assert!(deviation < bound, "{which:?}: {deviation} against the sag {bound}");
        // At the samples, the five limit points of the chain, the surface lies on the Edge.
        let points = Points::of(&mut model.cage);
        assert_eq!(source.curve.count(&points.limit[..5]), 5, "{which:?}");
    }
}

/// The distance of a point from the torus about the y axis through the origin.
fn torus_distance(point: Vec3) -> f64 {
    let ring = Vec2::new(point.x, point.z).length();
    (Vec2::new(ring - TORUS_MAJOR, point.y).length() - TORUS_MINOR).abs()
}

/// A part with a torus (the circle of radius 5 about (30, 0) of a sketch on Top turned about the y axis) and its cage
/// open; the Face of the torus.
fn torus_cage() -> (Cage3, NameId) {
    let mut ui = Ui::new();
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    ui.send(RequestBody::NewPart { quality: None });
    let mut seen = Seen::default();
    let (part_view, _) = seen.insert(
        &mut ui,
        FeatureSpec::Sketch {
            placement: PlaneChoice::Base { plane: BasePlane::Top },
            flip: false,
        },
    );
    ui.send(RequestBody::OpenSketch {
        feature: part_view.features[0].name,
        quality: None,
    });
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddPoint {
                position: [0.0, -50.0, 0.0],
            },
            SketchOp::AddPoint {
                position: [0.0, 50.0, 0.0],
            },
            SketchOp::AddEntity {
                geometry: EntitySpec::Line {
                    start: created(0),
                    end: created(1),
                },
                construction: false,
            },
            SketchOp::AddPoint {
                position: [TORUS_MAJOR, 0.0, 0.0],
            },
            SketchOp::AddShape {
                shape: ShapeSpec::Circle {
                    center: created(3),
                    on: [TORUS_MAJOR + TORUS_MINOR, 0.0, 0.0],
                },
                construction: false,
            },
        ],
    }));
    ui.send(RequestBody::FinishSketch { quality: None });
    let (axis, circle) = (drawn.created[2][0], drawn.regions[0].name);
    let (turned, views) = seen.insert(&mut ui, full_turn(circle, Some(axis)));
    assert_eq!(turned.features[1].status, FeatureStatus::Ok);
    let faces = &views[0].bodies[0].faces;
    assert_eq!(faces.len(), 1, "a torus is one Face");
    let face = faces[0];
    (seen.open(ui).0, face)
}

#[test]
fn pull_puts_the_vertices_or_their_limit_points_on_a_torus() {
    // A sheet of 6 × 6 above the outer top of the tube at x = 0 (z from 25 to 35, 30 + 5 above the axis).
    let sheet = || plane_above_the_torus();
    let (mut cage, face) = torus_cage();
    let on_cage = pulled(&mut cage, sheet(), vec![face], SubdPullMode::Cage, 9);
    assert_eq!(on_cage.len(), 9);
    let points = Points::of(&mut cage);
    for (k, p) in points.cage.iter().enumerate() {
        let off = torus_distance(*p);
        assert!(off < ON_TARGET, "vertex {} of the cage is {off} from the torus", k + 1);
    }
    let (mut cage, face) = torus_cage();
    pulled(&mut cage, sheet(), vec![face], SubdPullMode::Limit, 9);
    let points = Points::of(&mut cage);
    for (k, p) in points.limit.iter().enumerate() {
        let off = torus_distance(*p);
        assert!(
            off < ON_TARGET,
            "the limit point of vertex {} is {off} from the torus",
            k + 1
        );
    }
    // The surface lies inside the cage where the torus bulges, so the vertex in the middle is off the torus: it is the limit
    // point that was put on it, not the vertex.
    assert!(torus_distance(points.cage[4]) > ON_TARGET);
}

/// A plane of 2 × 2 faces, 6 × 6, 5 above the top of the torus.
fn plane_above_the_torus() -> SubdOp {
    let top = TORUS_MAJOR + TORUS_MINOR + 5.0;
    super::subd_tools::plane_at([-3.0, -3.0, top], 6.0, 6.0, [2, 2])
}

/// A part with the Faces of the 4-sided body of a loft or a fillet and its cage open: the cage, and the Faces whose text
/// contains `part` (the sides of the loft, the blends of the fillet).
fn faces_of_a_body(ui: Ui, part: &str) -> (Cage3, Vec<NameId>) {
    let (cage, opened) = Cage3::open_in(ui);
    let view = &opened.views[0];
    assert_eq!(view.bodies.len(), 1);
    assert_eq!(
        view.faces.len(),
        view.bodies[0].faces.len(),
        "the view holds every Face"
    );
    let faces: Vec<NameId> = view.bodies[0]
        .faces
        .iter()
        .copied()
        .filter(|&f| cage.ui.text(f).contains(part))
        .collect();
    assert_eq!(faces.len(), 4, "four {part}");
    assert!(
        view.faces.iter().filter(|f| faces.contains(&f.face)).all(|f| !f.planar),
        "the {part} are curved"
    );
    (cage, faces)
}

/// A loft from the 20 × 10 rectangle on Top to a quadrilateral 10 above it whose sides are none of them parallel to those
/// of the rectangle: its four sides are curved four-sided Faces.
fn loft_cage() -> (Cage3, Vec<NameId>) {
    let mut ui = Ui::new();
    let quad = [[2.0, -3.0], [18.0, 3.0], [15.0, 12.0], [-3.0, 9.0]];
    let mut ops: Vec<SketchOp> = quad
        .iter()
        .map(|p| SketchOp::AddPoint {
            position: [p[0], p[1], 0.0],
        })
        .collect();
    for i in 0..4 {
        ops.push(SketchOp::AddEntity {
            geometry: EntitySpec::Line {
                start: created(i),
                end: created((i + 1) % 4),
            },
            construction: false,
        });
    }
    let (bottom, _, above) = two_sketches(&mut ui, ops);
    let (lofted, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Loft {
                radial: true,
                profile: vec![bottom, above.regions[0].name],
                start: None,
                connections: vec![],
                guides: vec![],
                influence: GuideInfluence::ToNextSharp,
                first_point: None,
                last_point: None,
                result: ProfileResult::Solid {
                    operation: ToolOperation::NewBody,
                },
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(lofted.features[3].status, FeatureStatus::Ok);
    faces_of_a_body(ui, "Side(")
}

/// A block of 20 × 10 × 10 whose lid is rounded by a fillet of radius 2: its four blends are four-sided Faces.
fn fillet_cage() -> (Cage3, Vec<NameId>) {
    let mut ui = Ui::new();
    rounded_block(&mut ui);
    faces_of_a_body(ui, "Blend(")
}

#[test]
fn from_faces_follows_a_face_of_a_loft_and_of_a_fillet_and_the_four_of_each_together() {
    for (what, make) in [
        ("a loft", loft_cage as fn() -> (Cage3, Vec<NameId>)),
        ("a fillet", fillet_cage),
    ] {
        // One Face of 3 × 2 faces: 4 × 3 vertices, whose limit points lie on the Face.
        let (mut cage, faces) = make();
        let target = targets(&mut cage.ui, &faces[..1]);
        let made = cage.edit(vec![SubdOp::FromFaces {
            faces: faces[..1].to_vec(),
            counts: [3, 2],
        }]);
        assert_eq!(created_faces(&made), 6, "{what}");
        assert!(made.view.error.is_none(), "{what}: {:?}", made.view.error);
        let points = Points::of(&mut cage);
        assert_eq!(points.cage.len(), 12, "{what}");
        for (k, p) in points.limit.iter().enumerate() {
            let off = distance_from(&target, *p);
            assert!(
                off < ON_TARGET,
                "{what}: the limit point of vertex {} is {off} from the Face",
                k + 1
            );
        }
        // The four Faces of 3 × 3 faces: they share the vertices of the sides they agree on, so the ring is 12 × 4 vertices
        // and not four grids of 16.
        let (mut cage, faces) = make();
        let target = targets(&mut cage.ui, &faces);
        let made = cage.edit(vec![SubdOp::FromFaces {
            faces: faces.clone(),
            counts: [3, 3],
        }]);
        assert_eq!(created_faces(&made), 4 * 9, "{what}");
        assert!(made.view.error.is_none(), "{what}: {:?}", made.view.error);
        let points = Points::of(&mut cage);
        assert_eq!(points.cage.len(), 12 * 4, "{what}");
        for (k, p) in points.limit.iter().enumerate() {
            let off = distance_from(&target, *p);
            assert!(
                off < ON_TARGET,
                "{what}: the limit point of vertex {} is {off} from the Faces",
                k + 1
            );
        }
    }
}

/// The ends of the line of the sketch of curves, as `Model::build` draws it, in mm.
const SKETCH_LINE: [Vec3; 2] = [Vec3::new(30.0, 0.0, 0.0), Vec3::new(40.0, 5.0, 0.0)];

/// The share of the smallest radius of curvature of a path that the reach of a profile may take for the profile to be
/// well within it: a half, at which no point of the profile moves slower than half, or faster than one and a half times,
/// the path.
const WELL_WITHIN: f64 = 0.5;

/// What the speed factor of a carried point may fall below its bound 1 − r κ by: 10⁻⁹. The bound is attained, up to
/// rounding of the order of 10⁻¹⁵, by the end of the profile of the fixture, which lies along the principal normal at the
/// start of the path.
const FACTOR_ROUNDING: f64 = 1e-9;

/// The curvature that the comb of the session reads at the sharpest point of the intersection curve and the curvature of
/// its closed form may differ by, relative to it: a hundredth of a percent. The comb stands at the nearest of its 1000
/// teeth and the Edge is a fit of the curve.
const CURVATURE_AGREEMENT: f64 = 1e-4;

/// The profiles of the Sweeps along the intersection curve of the part.
#[derive(Clone, Copy, Debug)]
enum Profile {
    /// A short line on the plane across the path at its start, 1 to 4 mm from it along its principal normal.
    Near,
    /// The Edge of the block along x, 20 mm long, from (0, 0, 0) to (20, 0, 0).
    BlockEdge,
    /// The line of the sketch of curves, 11.2 mm long.
    SketchLine,
}

impl Profile {
    /// The ends of the profile in the model.
    fn ends(self) -> [Vec3; 2] {
        match self {
            Profile::Near => near_profile(),
            Profile::BlockEdge => [Vec3::ZERO, Vec3::new(20.0, 0.0, 0.0)],
            Profile::SketchLine => SKETCH_LINE,
        }
    }

    /// A Sweep of the profile along the intersection curve with `faces` faces along the profile and along the path, in a
    /// model of its own; the answer, or the error code the session refuses it with.
    fn swept(self, faces: [u32; 2]) -> (Model, Result<Answer, String>) {
        let mut model = Model::build();
        let source = Source::of(&mut model, Which::Intersection);
        let curve = match self {
            Profile::Near => model.near_line,
            Profile::BlockEdge => source.partner.0,
            Profile::SketchLine => model.line,
        };
        let swept = model
            .cage
            .try_answer(RequestBody::EditSubd {
                ops: vec![SubdOp::Sweep {
                    profiles: vec![curve],
                    path: vec![source.edge],
                    rail: None,
                    faces,
                }],
                quality: None,
            })
            .map_err(|error| subd_error(error).code);
        (model, swept)
    }
}

/// The code of the refusal of a Sweep whose frame carries a point of the profile backwards through its plane.
const SWEEP_FOLDS: &str = "Cage.SweepFolds";

#[test]
fn the_reference_of_the_intersection_curve_has_the_curvature_the_session_reads_from_the_edge() {
    let mut model = Model::build();
    let source = Source::of(&mut model, Which::Intersection);
    let peak = source.peak_curvature(&mut model);
    let sharpest = 1.0 / Path::new().smallest_radius();
    assert!(
        (peak - sharpest).abs() < CURVATURE_AGREEMENT * sharpest,
        "the comb reads {peak}, the closed form {sharpest}"
    );
}

#[test]
fn a_profile_within_half_the_smallest_radius_swept_along_the_intersection_curve_is_carried_rigidly_row_by_row() {
    // The reach of the profile from the start of the path, the point it is carried about, against the smallest radius of
    // curvature of the path, 5 √3 = 8.66 mm at its two ends. A point at the distance r moves, per unit of arc of the path,
    // by 1 − κ u · N along the tangent and by at most κ r across it, so by between 1 − r κ and 1 + r κ: with r at most a half
    // of the radius, between a half and one and a half of the path, and the spans of the rows of one column differ from one
    // to the next by at most 1.5 / 0.5 = 3, below the ratio 3.4 up to which no face of a created cage turns over.
    let path = Path::new();
    let profile = Profile::Near.ends();
    let reach = profile.iter().map(|p| p.dist(path.start().point)).fold(0.0, f64::max);
    let share = reach / path.smallest_radius();
    assert!(
        share <= WELL_WITHIN,
        "the reach {reach} is {share} of the smallest radius"
    );
    let factors = path.fold_factors(&path.carry(&profile));
    let slowest = factors.iter().flatten().copied().fold(f64::INFINITY, f64::min);
    assert!(
        slowest > 1.0 - share - FACTOR_ROUNDING,
        "every point keeps at least {} of the speed of the path, {slowest}",
        1.0 - share
    );
    let ratio_bound = (1.0 + share) / (1.0 - share);
    for faces in [[3, 6], [3, 3], [3, 8], [2, 12], [1, 20]] {
        let (mut model, swept) = Profile::Near.swept(faces);
        let swept = swept.unwrap_or_else(|code| panic!("{faces:?}: refused with {code}"));
        assert_eq!(created_faces(&swept), (faces[0] * faces[1]) as usize, "{faces:?}");
        assert!(swept.view.error.is_none(), "{faces:?}: {:?}", swept.view.error);
        let points = Points::of(&mut model.cage);
        let columns = faces[0] as usize + 1;
        assert_eq!(points.cage.len(), columns * (faces[1] as usize + 1), "{faces:?}");
        // The first section is the profile.
        for (column, point) in points.limit[..columns].iter().enumerate() {
            let want = profile[0] + (profile[1] - profile[0]) * (column as f64 / faces[0] as f64);
            assert!(
                point.dist(want) < ON_TARGET,
                "{faces:?}: the limit point of column {column} of the first section is {} from the profile",
                point.dist(want)
            );
        }
        // Every section is the profile carried to its place by an independent frame along the closed form of the curve:
        // no face of the cage turned over, so the limit points are the samples and not the nearest of them.
        let rows = path.rows(&profile, faces[1] as usize);
        for (row, carried) in rows.iter().enumerate() {
            for column in 0..columns {
                let want = carried[0] + (carried[1] - carried[0]) * (column as f64 / faces[0] as f64);
                let got = points.limit[row * columns + column];
                assert!(
                    got.dist(want) < ON_TARGET,
                    "{faces:?}: the limit point of row {row}, column {column} is {} from its sample",
                    got.dist(want)
                );
            }
        }
        // The rows are even enough: the spans of a column differ from one to the next by less than the bound.
        for column in 0..columns {
            let spans: Vec<f64> = (0..faces[1] as usize)
                .map(|row| points.limit[row * columns + column].dist(points.limit[(row + 1) * columns + column]))
                .collect();
            for pair in spans.windows(2) {
                let ratio = pair[0].max(pair[1]) / pair[0].min(pair[1]);
                assert!(
                    ratio < ratio_bound,
                    "{faces:?}: column {column}: spans {} and {}",
                    pair[0],
                    pair[1]
                );
            }
        }
    }
}

#[test]
fn a_profile_that_reaches_past_the_centre_of_curvature_swept_along_the_intersection_curve_folds_and_is_refused() {
    // The Edge of the block along x runs from (0, 0, 0) to (20, 0, 0). The path starts at (10 √3, 0, −10) = (17.32, 0, −10)
    // with the principal normal (1/2, 0, √3/2) and the radius 5 √3 = 8.66 mm, so the centre of curvature is at
    // (21.65, 0, −2.5). The profile lies in the plane across the path there, and the point at x has the offset
    // (x − 17.32, 0, 10), whose component along the normal is (x − 17.32) / 2 + 5 √3, from 0 at x = 0 to 10.0 at x = 20.
    // It passes the radius 8.66 at x = 17.32, straight above the start of the path. The speed of the point along the path
    // is 1 − κ u · N = 1 at x = 0 and 1 − 10 / 8.66 = −0.155 at x = 20: it changes its sign within the profile, so
    // the carried profile turns round on the plane through the centre of curvature across the normal, and the swept
    // surface has a cusp edge along the first section itself: no cage has that surface, and the limit surface of any
    // cage through rows near it folds.
    let path = Path::new();
    let profile = Profile::BlockEdge.ends();
    let first = &path.fold_factors(&path.carry(&profile))[0];
    assert!(
        first[0] > 0.9 && first[1] < -0.1,
        "the speed at the two ends of the profile: {first:?}"
    );
    for faces in [[3, 6], [3, 3], [3, 8], [2, 12]] {
        let (_, swept) = Profile::BlockEdge.swept(faces);
        assert_eq!(swept.err().as_deref(), Some(SWEEP_FOLDS), "{faces:?}");
    }
}

#[test]
fn a_profile_beyond_the_centre_of_curvature_swept_along_the_intersection_curve_folds_twice_and_is_refused_at_every_count_of_rows()
 {
    // The line of the sketch lies 15 and 20 mm from the start of the path along its principal normal at the start (the
    // components of the offsets (12.68, 0, 10) and (22.68, 5, 10) along (1/2, 0, √3/2)), beyond the radius 8.66 mm: the
    // speed of both its ends along the path is negative at the first row (−0.73 and −1.31), so the carried profile runs
    // backwards there. The principal normal turns on along the path, which takes the ends out of
    // the half space beyond the plane through the centre of curvature: the speed changes its sign once on the way
    // out, at 8.7 and 9.1 mm of the 32.0 mm of the path, and once on the way back in, at 23.3 and 22.9 mm. The
    // swept surface has two cusp edges, between the rows 1 and 2 and the rows 4 and 5 of a sweep of 6 rows. The Sweep
    // refuses it whatever the number of rows, 6 included: the rows of 6 step over the cusp edges, and the decision does
    // not depend on the rows.
    let path = Path::new();
    let profile = Profile::SketchLine.ends();
    let factors = path.fold_factors(&path.carry(&profile));
    assert!(
        factors[0].iter().all(|&f| f < 0.0),
        "backwards at the first row: {:?}",
        factors[0]
    );
    for end in 0..2 {
        let cusps = path.cusp_arcs(&factors, end);
        assert_eq!(cusps.len(), 2, "end {end}: {cusps:?}");
        assert!(
            (cusps[0] + cusps[1] - path.length()).abs() < 1.0,
            "end {end}: symmetric about the middle: {cusps:?}"
        );
    }
    for faces in [[3, 6], [3, 3], [3, 8], [2, 12], [1, 20]] {
        let (_, swept) = Profile::SketchLine.swept(faces);
        assert_eq!(swept.err().as_deref(), Some(SWEEP_FOLDS), "{faces:?}");
    }
}
