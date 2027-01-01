//! Tests of the X-Ray over the session: a face, an edge and a vertex of a block, a fillet, the control points of a fill,
//! the mesh with and without its drawing, and what it refuses.

use pm_protocol::measure::SurfaceKind;
use pm_protocol::model::{ModelView, ViewKind};
use pm_protocol::xray::{
    BandSize, EdgeJoint, PatchCoverView, SizeRange, XrayCurve, XrayDetail, XrayLoop, XrayMeshSize, XraySection,
    XraySurface, XrayView,
};

use super::*;

/// The X-Ray of `object` in the main view, with its mesh drawn if `mesh`.
fn xray(ui: &mut Ui, object: NameId, mesh: bool) -> XrayView {
    let view = ViewKind::Main;
    match ui.send(RequestBody::Xray { view, object, mesh }) {
        ReplyBody::Xray { xray } => xray,
        other => panic!("not an X-Ray: {other:?}"),
    }
}

fn loops(xray: &XrayView) -> &[XrayLoop] {
    match &xray.detail {
        XrayDetail::Face { loops, .. } => loops,
        other => panic!("not a face: {other:?}"),
    }
}

#[test]
fn a_face_of_a_block_tells_its_plane_its_body_and_its_neighbours() {
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let lid = face_named(&ui, &views[0], "· End(");
    let seen = xray(&mut ui, lid, false);
    let XrayDetail::Face {
        surface,
        cover,
        along_normal,
        body,
        solid,
        loops,
        ..
    } = &seen.detail
    else {
        panic!("a face")
    };
    let XraySurface::Plane { origin, normal } = surface else {
        panic!("a plane: {surface:?}")
    };
    assert!((origin[2] - 10.0).abs() < 1e-9);
    let outward = if *along_normal { normal[2] } else { -normal[2] };
    assert!((outward - 1.0).abs() < 1e-12, "the lid faces up");
    assert_eq!(*cover, None, "a plane is no patch");
    assert_eq!((*body, *solid), (views[0].bodies[0].name, true));
    assert_eq!(loops.len(), 1);
    assert_eq!(loops[0].edges.len(), 4);
    for edge in &loops[0].edges {
        assert_eq!(edge.joint, EdgeJoint::Sharp);
        assert!(
            edge.neighbour
                .is_some_and(|f| f != lid && views[0].bodies[0].faces.contains(&f))
        );
    }
    assert_eq!(seen.net, None, "a plane has no control points");
}

#[test]
fn an_edge_and_a_vertex_name_what_they_join() {
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let lid = face_named(&ui, &views[0], "· End(");
    let lid_view = xray(&mut ui, lid, false);
    let side = loops(&lid_view)[0].edges[0];
    let edge = xray(&mut ui, side.edge, false);
    let XrayDetail::Edge {
        curve,
        range,
        length,
        tolerance,
        joint,
        faces,
        vertices,
    } = &edge.detail
    else {
        panic!("an edge")
    };
    assert!(matches!(curve, XrayCurve::Line { .. }));
    let length = length.expect("a line has a length");
    assert!((length - (range[1] - range[0]).abs()).abs() < 1e-9);
    assert!(!tolerance.own && tolerance.value > 0.0);
    assert_eq!(*joint, EdgeJoint::Sharp);
    assert!(faces.contains(&lid) && side.neighbour.is_some_and(|f| faces.contains(&f)));
    assert_eq!((faces.len(), vertices.len()), (2, 2));

    let corner = xray(&mut ui, vertices[0], false);
    let XrayDetail::Vertex {
        point, edges, faces, ..
    } = &corner.detail
    else {
        panic!("a vertex")
    };
    assert!((point[2] - 10.0).abs() < 1e-9);
    assert_eq!((edges.len(), faces.len()), (3, 3));
    assert!(edges.contains(&side.edge));
    assert_eq!(corner.mesh, None);
}

#[test]
fn a_fillet_tells_its_radius_and_joins_smoothly() {
    let mut ui = Ui::new();
    let (_, views) = rounded_block(&mut ui);
    let faces = views[0].bodies[0].faces.clone();
    let views_of_faces: Vec<XrayView> = faces.iter().map(|&f| xray(&mut ui, f, false)).collect();
    let smooth = views_of_faces.iter().filter(|x| {
        loops(x)
            .iter()
            .any(|l| l.edges.iter().any(|e| e.joint == EdgeJoint::Smooth))
    });
    assert!(smooth.count() > 4, "the lid, the sides and the fillets between them");
    let round = views_of_faces.iter().any(|x| match &x.detail {
        XrayDetail::Face {
            surface: XraySurface::Cylinder { radius, .. },
            ..
        } => (radius - 2.0).abs() < 1e-9,
        XrayDetail::Face {
            surface:
                XraySurface::Blend {
                    section:
                        XraySection::Arc {
                            size:
                                BandSize::Radius {
                                    radius: SizeRange { min, .. },
                                },
                        },
                },
            ..
        } => (min - 2.0).abs() < 1e-9,
        _ => false,
    });
    assert!(round, "{views_of_faces:?}");
}

/// The part of a fill between four curves, with its last view.
fn fill(ui: &mut Ui) -> ModelView {
    let (_, views) = part(
        ui.send(RequestBody::OpenPart {
            content: include_str!(
                "../../../../parts/meownurbs/a-g0-fill-of-four-curves-of-sketches-meets-them.part.json"
            )
            .to_string(),
            quality: None,
        }),
    );
    views
        .into_iter()
        .find(|v| v.kind == ViewKind::Main)
        .expect("the main view")
}

#[test]
fn a_fill_is_a_whole_patch_with_its_net_as_a_buffer_of_doubles() {
    let mut ui = Ui::new();
    let view = fill(&mut ui);
    let face = view
        .bodies
        .iter()
        .flat_map(|b| b.faces.clone())
        .find(|&f| {
            let measured = ui.send(RequestBody::Measure {
                view: ViewKind::Main,
                objects: vec![f],
            });
            matches!(&measured, ReplyBody::Measure { measure } if matches!(
                &measure.items[0],
                pm_protocol::measure::MeasureItemView::Face { surface: SurfaceKind::Nurbs, .. }
            ))
        })
        .expect("a fill is a NURBS surface");
    let (reply, header, _) = ui.send_raw(RequestBody::Xray {
        view: ViewKind::Main,
        object: face,
        mesh: false,
    });
    let ReplyResult::Ok {
        body: ReplyBody::Xray { xray: seen },
        ..
    } = reply.result
    else {
        panic!("an X-Ray")
    };
    let XrayDetail::Face {
        surface: XraySurface::Nurbs { u, v, .. },
        cover,
        ..
    } = &seen.detail
    else {
        panic!("a NURBS face: {:?}", seen.detail)
    };
    assert_eq!(*cover, Some(PatchCoverView::Whole));
    let net = seen.net.as_ref().expect("control points");
    assert_eq!(net.counts, [u.count, v.count]);
    let points = &header["result"]["body"]["xray"]["net"]["points"];
    assert_eq!(points["$buffer"], "f64");
    assert_eq!(points["len"], 3 * u.count * v.count);
    // Every inner knot adds a span; the spans, the degree and the multiplicities give the number of points.
    for direction in [u, v] {
        let inner: u32 = direction.knots[1..direction.knots.len() - 1]
            .iter()
            .map(|k| k.multiplicity)
            .sum();
        assert_eq!(direction.count, direction.degree + 1 + inner);
        assert_eq!(direction.spans as usize, direction.knots.len() - 1);
    }
}

#[test]
fn the_mesh_is_drawn_only_when_asked_for_and_counted_always() {
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let lid = face_named(&ui, &views[0], "· End(");
    let without = xray(&mut ui, lid, false);
    let with = xray(&mut ui, lid, true);
    assert!(without.shapes.is_empty());
    assert!(!with.shapes.is_empty());
    assert_eq!(without.mesh, with.mesh);
    let mesh = without.mesh.expect("a face has a mesh");
    assert!(mesh.held, "the display holds the mesh of the part it shows");
    assert_eq!(
        mesh.size,
        XrayMeshSize::Face {
            points: 4,
            boundary: 4,
            triangles: 2,
            complete: true
        }
    );
    let edge = loops(&without)[0].edges[0].edge;
    let mesh = xray(&mut ui, edge, false).mesh.expect("an edge has a mesh");
    assert_eq!(mesh.size, XrayMeshSize::Edge { samples: 2 });
}

#[test]
fn an_object_that_is_no_face_edge_or_vertex_is_refused() {
    let mut ui = Ui::new();
    let (_, extrude, views) = block(&mut ui, 10.0);
    let xray_of = |view, object| RequestBody::Xray {
        view,
        object,
        mesh: false,
    };
    let refused = ui.refused(xray_of(ViewKind::Main, extrude));
    assert!(matches!(refused, RequestError::BadRequest { .. }), "{refused:?}");
    let lid = face_named(&ui, &views[0], "· End(");
    let refused = ui.refused(xray_of(ViewKind::Preview, lid));
    assert!(matches!(refused, RequestError::WrongState { .. }), "{refused:?}");
}

#[test]
fn xray_describes_the_cage_and_counts_all_domains_of_a_closed_subdivision_face() {
    use super::subd_session::{Cage3, box_op, finish};

    let mut cage = Cage3::open();
    cage.edit(vec![box_op([1; 3])]);
    let (_, views) = finish(&mut cage.ui);
    let mesh = &views[0].faces[0];
    let detail = xray(&mut cage.ui, mesh.face, false);
    assert!(matches!(
        detail.detail,
        XrayDetail::Face {
            surface: XraySurface::Subd {
                vertices: 8,
                polygons: 6,
                charts: 24
            },
            cover: None,
            ..
        }
    ));
    assert!(loops(&detail).is_empty());
    assert!(matches!(
        detail.mesh.unwrap().size,
        XrayMeshSize::Face { boundary: 0, .. }
    ));
}
