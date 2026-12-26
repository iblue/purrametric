//! The tools of the open cage that take geometry of other features, one case per tool, on the part of
//! [`super::subd_tools::Model`]: Interpolate, Thicken, Pull, the tools that take curves, Match, From Faces and the
//! refusals of the resolution of the names.

use pm_numerics::LINEAR_RESOLUTION;
use pm_protocol::error::RequestError;
use pm_protocol::model::CurveKind;
use pm_protocol::subd::{
    SubdElement, SubdKind, SubdLine, SubdMatchContinuity, SubdMotion, SubdMoved, SubdOp, SubdPipeEnd, SubdPullMode,
    SubdSpace, SubdSweepRail,
};

use super::subd_session::{Cage3, translation, vertex};
use super::subd_tools::{Model, plane_at};
use super::*;

/// The position of the vertex `number` as the UI holds it.
fn at(cage: &Cage3, number: u32) -> [f32; 3] {
    cage.held.vertices[&(number, 0)].0
}

/// The code and the objects of the refusal of a request.
fn refusal(cage: &mut Cage3, ops: Vec<SubdOp>) -> pm_protocol::ErrorView {
    match cage.refused(RequestBody::EditSubd { ops, quality: None }) {
        RequestError::Refused { error } => error,
        other => panic!("a refusal of the model, not {other:?}"),
    }
}

/// The vertices 1 to `count` as elements.
fn vertices(count: u32) -> Vec<SubdElement> {
    (1..=count).map(vertex).collect()
}

/// A plane is added, all its vertices are pulled, and the vertices are returned.
pub(super) fn pulled(
    cage: &mut Cage3,
    plane: SubdOp,
    targets: Vec<NameId>,
    mode: SubdPullMode,
    count: u32,
) -> Vec<[f32; 3]> {
    cage.edit(vec![plane]);
    cage.edit(vec![SubdOp::Pull {
        vertices: vertices(count),
        mode,
        offset: 0.0,
        targets,
    }]);
    (1..=count).map(|n| at(cage, n)).collect()
}

#[test]
fn interpolate_moves_the_cage_so_that_the_surface_passes_through_where_it_was_and_thicken_closes_a_sheet() {
    let mut model = Model::build();
    let cage = &mut model.cage;
    cage.edit(vec![plane_at([0.0, 0.0, 0.0], 8.0, 8.0, [4, 4])]);
    cage.edit(vec![SubdOp::Transform {
        elements: SubdMoved::Elements {
            elements: vec![vertex(13)],
        },
        motion: SubdMotion::Translation {
            offset: [0.0, 0.0, 3.0],
        },
        soft: None,
        space: SubdSpace::World,
    }]);
    assert!((at(cage, 13)[2] - 3.0).abs() < 1e-5);
    cage.edit(vec![SubdOp::Interpolate {
        vertices: vec![vertex(13)],
    }]);
    assert!(
        at(cage, 13)[2] > 3.0 + 0.1,
        "the cage vertex lies beyond where the surface passes"
    );
    assert!(cage.last.error.is_none());

    // A sheet of 2 × 2 faces, thickened with walls: the sheet, its copy and a quad per boundary edge.
    let mut cage = Model::build().cage;
    cage.edit(vec![plane_at([0.0, 0.0, 0.0], 4.0, 4.0, [2, 2])]);
    cage.edit(vec![SubdOp::Thicken {
        faces: vec![SubdElement {
            kind: SubdKind::Face,
            number: 1,
            image: 0,
        }],
        distance: 1.0,
        both_sides: false,
        with_sides: true,
    }]);
    assert_eq!(cage.held.numbers(SubdKind::Face).len(), 4 + 4 + 8);
    assert!(cage.last.error.is_none());
}

#[test]
fn pull_puts_the_vertices_on_a_plane_a_cylinder_and_a_nurbs_face_in_cage_and_in_limit_mode() {
    let model = Model::build();
    let (lid, mantle, spline_face) = (model.lid, model.mantle, model.spline_face);
    drop(model);
    // Onto the lid of the block, z = 10: every vertex of a plane above it lies in the plane of the lid.
    let mut cage = Model::build().cage;
    let on_lid = pulled(
        &mut cage,
        plane_at([2.0, 2.0, 15.0], 6.0, 6.0, [2, 2]),
        vec![lid],
        SubdPullMode::Cage,
        9,
    );
    assert!(on_lid.iter().all(|p| (p[2] - 10.0).abs() < 1e-4), "{on_lid:?}");
    // In limit mode the limit points lie there: a flat sheet in the plane is its own limit surface.
    let mut cage = Model::build().cage;
    let limit = pulled(
        &mut cage,
        plane_at([2.0, 2.0, 15.0], 6.0, 6.0, [2, 2]),
        vec![lid],
        SubdPullMode::Limit,
        9,
    );
    assert!(limit.iter().all(|p| (p[2] - 10.0).abs() < 1e-3), "{limit:?}");
    // Onto the mantle of the cylinder of radius 20 about the y axis.
    let mut cage = Model::build().cage;
    let on_mantle = pulled(
        &mut cage,
        plane_at([-5.0, 2.0, 30.0], 10.0, 6.0, [2, 2]),
        vec![mantle],
        SubdPullMode::Cage,
        9,
    );
    for p in &on_mantle {
        let radius = pm_numerics::Vec2::new(f64::from(p[0]), f64::from(p[2])).length();
        assert!((radius - 20.0).abs() < 1e-3, "{p:?} is {radius} from the axis");
    }
    let mut cage = Model::build().cage;
    let limit = pulled(
        &mut cage,
        plane_at([-5.0, 2.0, 30.0], 10.0, 6.0, [2, 2]),
        vec![mantle],
        SubdPullMode::Limit,
        9,
    );
    assert!(
        limit.iter().all(|p| p[2] < 25.0),
        "the cage moved toward the cylinder: {limit:?}"
    );
    // Onto the NURBS face of the spline sheet, 4 mm high: a plane above it comes down to its top edge.
    let mut cage = Model::build().cage;
    let on_sheet = pulled(
        &mut cage,
        plane_at([8.0, 42.0, 10.0], 10.0, 4.0, [2, 2]),
        vec![spline_face],
        SubdPullMode::Cage,
        9,
    );
    assert!(on_sheet.iter().all(|p| (p[2] - 4.0).abs() < 1e-3), "{on_sheet:?}");
    let mut cage = Model::build().cage;
    let limit = pulled(
        &mut cage,
        plane_at([8.0, 42.0, 10.0], 10.0, 4.0, [2, 2]),
        vec![spline_face],
        SubdPullMode::Limit,
        9,
    );
    assert!(limit.iter().all(|p| p[2] < 9.0), "{limit:?}");
}

#[test]
fn the_tools_that_take_curves_build_from_the_curves_of_a_sketch() {
    let mut model = Model::build();
    let (line, arc, ellipse, spline) = (model.line, model.arc, model.ellipse, model.spline);
    let edge_up = model.edge_at([20.0, 0.0, 5.0]);
    // Two edges of the block along x: the bottom front and the top front, one above the other.
    let (edge_front, edge_back) = (model.edge_at([10.0, 0.0, 0.0]), model.edge_at([10.0, 0.0, 10.0]));
    let cage = &mut model.cage;
    let extruded = cage.edit(vec![SubdOp::ExtrudeCurves {
        curves: vec![line],
        direction: [0.0, 0.0, 1.0],
        distance: 5.0,
        faces: [4, 2],
    }]);
    assert_eq!(Model::faces_created(&extruded), 8);
    assert!(extruded.view.error.is_none(), "{:?}", extruded.view.error);
    let closed = cage.edit(vec![SubdOp::ExtrudeCurves {
        curves: vec![ellipse],
        direction: [0.0, 0.0, 1.0],
        distance: 5.0,
        faces: [8, 2],
    }]);
    assert_eq!(Model::faces_created(&closed), 16, "the ellipse is one closed chain");
    assert!(closed.view.error.is_none(), "{:?}", closed.view.error);
    let revolved = cage.edit(vec![SubdOp::Revolve {
        curves: vec![arc],
        axis: SubdLine {
            origin: [0.0, 0.0, 0.0],
            direction: [0.0, 1.0, 0.0],
        },
        angle: std::f64::consts::PI,
        faces: [4, 4],
    }]);
    assert_eq!(Model::faces_created(&revolved), 16);
    assert!(revolved.view.error.is_none(), "{:?}", revolved.view.error);
    // The vertical edge of the block at (20, 0) swept along the straight line of the sketch: a wall.
    let upright = edge_up;
    let swept = cage.edit(vec![SubdOp::Sweep {
        profiles: vec![upright],
        path: vec![line],
        rail: None,
        faces: [3, 6],
    }]);
    assert_eq!(Model::faces_created(&swept), 18);
    assert!(swept.view.error.is_none(), "{:?}", swept.view.error);
    let lofted = cage.edit(vec![SubdOp::Loft {
        sections: vec![vec![edge_front], vec![edge_back]],
        faces: [4, 3],
        closed: false,
    }]);
    assert_eq!(Model::faces_created(&lofted), 12);
    assert!(lofted.view.error.is_none(), "{:?}", lofted.view.error);
    let piped = cage.edit(vec![SubdOp::Pipe {
        path: vec![spline],
        radius: 1.0,
        faces: [8, 6],
        ends: [SubdPipeEnd::Flat, SubdPipeEnd::Round],
        cap_rings: 1,
    }]);
    assert!(Model::faces_created(&piped) > 48, "the tube and its two caps");
    assert!(piped.view.error.is_none(), "{:?}", piped.view.error);
}

#[test]
fn a_sweep_with_a_second_rail_takes_the_rail_as_a_chain_of_curves() {
    let mut model = Model::build();
    let (line, arc, spline) = (model.line, model.arc, model.spline);
    let swept = model.cage.edit(vec![SubdOp::Sweep {
        profiles: vec![line],
        path: vec![arc],
        rail: Some(SubdSweepRail {
            curves: vec![spline],
            mark: [40.0, 5.0, 0.0],
        }),
        faces: [3, 6],
    }]);
    assert_eq!(Model::faces_created(&swept), 18);
    assert!(swept.view.error.is_none(), "{:?}", swept.view.error);
    // The marked point of the profile, its end (40, 5, 0), stays on the rail: the vertices are numbered along the profile
    // first, four to a section, so that vertex 4 is the marked point of the first section and vertex 28 that of the last;
    // they lie at the start (0, 40, 0) and at the end (30, 55, 0) of the spline. The rest of a section is the profile
    // scaled and turned about the start of the path to bring its marked point there.
    for (number, wanted) in [(4, [0.0, 40.0, 0.0]), (28, [30.0, 55.0, 0.0])] {
        let held = at(&model.cage, number).map(f64::from);
        let off = pm_numerics::Vec3::new(held[0] - wanted[0], held[1] - wanted[1], held[2] - wanted[2]).length();
        assert!(
            off < 2.0 * LINEAR_RESOLUTION,
            "vertex {number} lies {off} from the rail: {held:?}"
        );
    }
}

#[test]
fn the_tools_that_take_curves_build_from_edges_of_every_kind_of_curve() {
    let mut model = Model::build();
    let kinds = [
        CurveKind::Line,
        CurveKind::Circle,
        CurveKind::Ellipse,
        CurveKind::Nurbs,
        CurveKind::OnSurface,
    ];
    let mut tried = 0;
    for kind in kinds {
        // The direction the strip is pushed in must leave the plane of the edge: along the axis of the circle of a
        // cylinder (y), up from the flat sheets, and obliquely from the crossing of two cylinders.
        let (edges, direction) = match kind {
            CurveKind::Line => (vec![(model.edge_at([10.0, 0.0, 0.0]), 1)], [0.0, 0.0, 1.0]),
            CurveKind::Circle => (model.edges_of(kind), [0.0, 1.0, 0.0]),
            CurveKind::Ellipse => (model.edges_of(kind), [0.0, 0.0, 1.0]),
            CurveKind::Nurbs => (vec![(model.sheet_boundary(), 1)], [0.0, 0.0, 1.0]),
            CurveKind::OnSurface => (model.edges_of(kind), [0.3, 0.5, 0.8]),
        };
        let Some(&(edge, _)) = edges.first() else {
            continue;
        };
        tried += 1;
        let extruded = model.cage.edit(vec![SubdOp::ExtrudeCurves {
            curves: vec![edge],
            direction,
            distance: 5.0,
            faces: [8, 2],
        }]);
        assert!(Model::faces_created(&extruded) >= 8, "{kind:?}");
        assert!(extruded.view.error.is_none(), "{kind:?}: {:?}", extruded.view.error);
        let piped = model.cage.edit(vec![SubdOp::Pipe {
            path: vec![edge],
            radius: 0.5,
            faces: [8, 6],
            ends: [SubdPipeEnd::Open, SubdPipeEnd::Open],
            cap_rings: 1,
        }]);
        assert!(Model::faces_created(&piped) >= 8, "{kind:?}");
        assert!(piped.view.error.is_none(), "{kind:?}: {:?}", piped.view.error);
    }
    assert!(tried >= 4, "the part has edges of at least four kinds, {tried}");
    // The body the two cylinders share has Edges between two Faces that are no line, circle or ellipse.
    assert!(
        model
            .edges
            .iter()
            .any(|e| matches!(e.1, CurveKind::Nurbs | CurveKind::OnSurface) && e.2 == 2),
        "an intersection curve"
    );
}

#[test]
fn match_follows_a_curve_of_a_sketch_and_an_edge_with_g0_and_reports_the_distance() {
    let mut model = Model::build();
    // The bottom edge of the block along x, from (0, 0, 0) to (20, 0, 0).
    let (line, edge) = (model.line, model.edge_at([10.0, 0.0, 0.0]));
    for (target, corner) in [(line, [30.0, 0.0, 3.0]), (edge, [5.0, 0.0, 3.0])] {
        let mut cage = Model::build().cage;
        cage.edit(vec![plane_at(corner, 10.0, 4.0, [4, 2])]);
        let matched = cage.edit(vec![SubdOp::Match {
            chain: vertices(5),
            target: vec![target],
            continuity: SubdMatchContinuity::G0,
            associative: false,
        }]);
        let deviation = matched.deviation.expect("a Match measures its distance");
        assert!(deviation < 1.0, "{deviation}");
        assert!(matched.view.matches.is_empty(), "not associative: nothing is kept");
    }
    // The line of the sketch is straight and the chain has equal steps: the surface follows it to rounding.
    model.cage.edit(vec![plane_at([30.0, 0.0, 3.0], 10.0, 4.0, [4, 2])]);
    let exact = model.cage.edit(vec![SubdOp::Match {
        chain: vertices(5),
        target: vec![line],
        continuity: SubdMatchContinuity::G0,
        associative: false,
    }]);
    assert!(exact.deviation.expect("measured") < 1e-6);
    // A preview reports the distance as well.
    let previewed = model.cage.preview(vec![SubdOp::Match {
        chain: vertices(5),
        target: vec![line],
        continuity: SubdMatchContinuity::G0,
        associative: false,
    }]);
    assert!(previewed.deviation.is_some());
}

#[test]
fn match_with_g1_leaves_the_boundary_edge_of_a_sheet_tangent_to_its_face() {
    let mut model = Model::build();
    let boundary = model.sheet_boundary();
    // A strip of quads along the boundary edge of the sheet, 2 mm up the wall: its first row lies on the edge.
    model.cage.edit(vec![SubdOp::ExtrudeCurves {
        curves: vec![boundary],
        direction: [0.0, 0.0, 1.0],
        distance: 2.0,
        faces: [8, 2],
    }]);
    // The row of 9 vertices is moved off the edge, then matched back to it with G1.
    model.cage.edit(vec![translation(vertices(9), [0.0, 0.0, 1.0])]);
    let matched = model.cage.edit(vec![SubdOp::Match {
        chain: vertices(9),
        target: vec![boundary],
        continuity: SubdMatchContinuity::G1,
        associative: false,
    }]);
    let deviation = matched.deviation.expect("measured");
    assert!(deviation < 0.5, "{deviation}");
    assert!(matched.view.error.is_none(), "{:?}", matched.view.error);
}

#[test]
fn from_faces_follows_the_faces_of_a_cylinder_a_nurbs_sheet_and_a_planar_face() {
    let mut model = Model::build();
    let (mantle, spline_face, lid) = (model.mantle, model.spline_face, model.lid);
    for (face, counts, faces) in [(mantle, [8, 2], 16), (spline_face, [6, 2], 12), (lid, [3, 2], 6)] {
        let made = model.cage.edit(vec![SubdOp::FromFaces {
            faces: vec![face],
            counts,
        }]);
        assert_eq!(Model::faces_created(&made), faces);
    }
    assert!(model.cage.last.error.is_none());
}

#[test]
fn the_refusals_name_what_is_at_fault_with_a_code() {
    let mut model = Model::build();
    let (line, ellipse, end_cap) = (model.line, model.ellipse, model.end_cap);
    let lines: Vec<NameId> = model.edges_of(CurveKind::Line).into_iter().map(|e| e.0).collect();
    // More than two curves end at a corner of the block.
    let error = refusal(
        &mut model.cage,
        vec![SubdOp::ExtrudeCurves {
            curves: lines.clone(),
            direction: [0.0, 0.0, 1.0],
            distance: 1.0,
            faces: [4, 2],
        }],
    );
    assert_eq!(error.code, "Subd.NotAChain");
    assert!(error.objects.len() >= 3, "the curves that meet");
    // A path of two chains.
    let error = refusal(
        &mut model.cage,
        vec![SubdOp::Pipe {
            path: vec![line, ellipse],
            radius: 1.0,
            faces: [8, 4],
            ends: [SubdPipeEnd::Open, SubdPipeEnd::Open],
            cap_rings: 1,
        }],
    );
    assert_eq!(error.code, "Subd.NotOneChain");
    assert_eq!(error.objects.len(), 2, "the first curve of each chain");
    // G1 needs the Face beside the target: a curve of a sketch and an Edge between two Faces have none.
    model.cage.edit(vec![plane_at([30.0, 0.0, 3.0], 10.0, 4.0, [4, 2])]);
    let before = model.cage.held.clone();
    for target in [line, lines[0]] {
        let error = refusal(
            &mut model.cage,
            vec![SubdOp::Match {
                chain: vertices(5),
                target: vec![target],
                continuity: SubdMatchContinuity::G1,
                associative: false,
            }],
        );
        assert_eq!(error.code, "Subd.NoFaceBeside");
        assert_eq!(error.objects, vec![target]);
    }
    // An object of the wrong kind, and a number the session never gave.
    let body = model.view.bodies[0].name;
    let error = refusal(
        &mut model.cage,
        vec![SubdOp::ExtrudeCurves {
            curves: vec![body],
            direction: [0.0, 0.0, 1.0],
            distance: 1.0,
            faces: [4, 2],
        }],
    );
    assert_eq!(error.code, "Reference.WrongKind");
    let error = model.cage.refused(RequestBody::EditSubd {
        ops: vec![SubdOp::ExtrudeCurves {
            curves: vec![NameId(999_999)],
            direction: [0.0, 0.0, 1.0],
            distance: 1.0,
            faces: [4, 2],
        }],
        quality: None,
    });
    assert!(matches!(error, RequestError::BadRequest { .. }), "{error:?}");
    // The end of a cylinder has no corners: the Face is named, with their number.
    let error = refusal(
        &mut model.cage,
        vec![SubdOp::FromFaces {
            faces: vec![end_cap],
            counts: [4, 4],
        }],
    );
    assert_eq!(
        (error.code.as_str(), error.objects, error.numbers),
        ("Subd.FaceCorners", vec![end_cap], vec![0.0])
    );
    // A target of a Pull that is no Face or Body.
    let error = refusal(
        &mut model.cage,
        vec![SubdOp::Pull {
            vertices: vertices(2),
            mode: SubdPullMode::Cage,
            offset: 0.0,
            targets: vec![line],
        }],
    );
    assert_eq!(error.code, "Reference.WrongKind");
    assert_eq!(model.cage.held, before, "a refusal changes nothing");
}
