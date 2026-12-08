//! The curves and Faces of other features in the cage, beyond the sketch curves of the tools' own cases: Revolve, Sweep,
//! Loft and Match from the Edges of a NURBS curve and of an intersection curve, Pull onto a torus, and From Faces on the
//! Faces of a loft and of a fillet. Every case reads the result back as the UI would: the cage as the session exports
//! it, its limit points from the layout of that cage, and the distance of those points from the geometry they follow.

use pm_numerics::{LINEAR_RESOLUTION, Vec2, Vec3};
use pm_protocol::feature::{BasePlane, PlaneChoice};
use pm_protocol::measure::{IsolineDirections, MeasureItemView};
use pm_protocol::model::{CurveKind, ViewKind};
use pm_protocol::sketch::FrameView;
use pm_protocol::subd::{
    SubdAnchor, SubdElement, SubdExport, SubdKind, SubdLine, SubdMatchContinuity, SubdOp, SubdPlacement, SubdPullMode,
};
use pm_subd::GeometrySource;

use super::subd_session::{Answer, Cage3, state_of, vertex};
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

/// The distance of `point` from the segment `a` to `b`.
fn distance_from_segment(point: Vec3, a: Vec3, b: Vec3) -> f64 {
    let along = b - a;
    let at = (point - a).dot(along) / along.dot(along);
    let foot = a + along * at.clamp(0.0, 1.0);
    point.dist(foot)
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
        let ReplyBody::Comb { combs, .. } = model.cage.ui.send(RequestBody::Comb {
            view: ViewKind::Main,
            objects: vec![self.edge],
            density: COMB_TEETH,
            lines: 1,
            directions: IsolineDirections::U,
        }) else {
            panic!("a comb")
        };
        let curvature = combs[0].peak.expect("the Edge is curved").curvature;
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
    // The partner is carried along the Edge as a rigid profile: the first section is the partner. The Edges of the sheet are
    // the paths here, planar curves whose frames carry the vertical Edge without turning it over.
    for which in [Which::SheetBottom, Which::SheetTop] {
        let mut model = Model::build();
        let source = Source::of(&mut model, which);
        let (_, from, to) = source.partner;
        let swept = model.cage.edit(vec![SubdOp::Sweep {
            profiles: vec![source.partner.0],
            path: vec![source.edge],
            rail: None,
            faces: [3, 6],
        }]);
        assert_eq!(created_faces(&swept), 18, "{which:?}");
        assert!(swept.view.error.is_none(), "{which:?}: {:?}", swept.view.error);
        let points = Points::of(&mut model.cage);
        assert_eq!(points.cage.len(), 4 * 7, "{which:?}");
        let on_partner = points
            .limit
            .iter()
            .filter(|&&p| distance_from_segment(p, from, to) < ON_TARGET)
            .count();
        assert_eq!(on_partner, 4, "{which:?}: the first section");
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
                profile: vec![bottom, above.regions[0].name],
                start: None,
                connections: vec![],
                guides: vec![],
                first_point: None,
                last_point: None,
                result: ProfileResult::Solid {
                    operation: ToolOperation::NewBody,
                },
            },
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
