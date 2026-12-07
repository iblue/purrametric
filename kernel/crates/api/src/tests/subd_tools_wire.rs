//! Every tool of the kernel has a wire form: each wire operation is converted, and what it becomes is matched against
//! every variant of the kernel's operation, without a default arm, so that a tool added to the kernel and not to the wire
//! stops the build here.

use std::collections::BTreeSet;

use pm_features::SurfaceTargets;
use pm_naming::Name;
use pm_protocol::subd::{
    SubdAnchor, SubdBridgeSide, SubdCagePoint, SubdCaps, SubdCoordinate, SubdEdgeDirection, SubdElement,
    SubdExtrudeDirection, SubdFacePoint, SubdGrouping, SubdHoleFill, SubdInsetAmount, SubdKind, SubdLine,
    SubdLoopSpacing, SubdMatchContinuity, SubdMotion, SubdMoved, SubdOffsetSide, SubdOp, SubdPipeEnd, SubdPlacement,
    SubdPullMode, SubdSliceKeep, SubdSlideTarget, SubdSpace, SubdStitchPosition, SubdSubdivideKind, SubdWeldTarget,
};
use pm_subd::{Cage, CageOp, NoGeometry};

use super::subd_session::{WORLD, edge, state_of, vertex};
use super::subd_tools::Model;
use super::*;

/// The name of the tool a kernel operation is. Exhaustive: an operation without an arm does not compile.
fn tool(op: &CageOp) -> &'static str {
    match op {
        CageOp::Box(_) => "Box",
        CageOp::Plane(_) => "Plane",
        CageOp::Weld(_) => "Weld",
        CageOp::WeldByDistance(_) => "WeldByDistance",
        CageOp::Stitch(_) => "Stitch",
        CageOp::Unweld(_) => "Unweld",
        CageOp::Delete(_) => "Delete",
        CageOp::Dissolve(_) => "Dissolve",
        CageOp::Collapse(_) => "Collapse",
        CageOp::SpinEdge(_) => "SpinEdge",
        CageOp::Duplicate(_) => "Duplicate",
        CageOp::Detach(_) => "Detach",
        CageOp::Flip(_) => "Flip",
        CageOp::Mirror(_) => "Mirror",
        CageOp::Crease(_) => "Crease",
        CageOp::Uncrease(_) => "Uncrease",
        CageOp::Sharpness(_) => "Sharpness",
        CageOp::Freeze(_) => "Freeze",
        CageOp::Unfreeze(_) => "Unfreeze",
        CageOp::Transform(_) => "Transform",
        CageOp::Slide(_) => "Slide",
        CageOp::Smooth(_) => "Smooth",
        CageOp::Flatten(_) => "Flatten",
        CageOp::Straighten(_) => "Straighten",
        CageOp::Circularize(_) => "Circularize",
        CageOp::SetPosition(_) => "SetPosition",
        CageOp::Face(_) => "Face",
        CageOp::ExtrudeFaces(_) => "ExtrudeFaces",
        CageOp::ExtrudeEdges(_) => "ExtrudeEdges",
        CageOp::Inset(_) => "Inset",
        CageOp::InsertLoop(_) => "InsertLoop",
        CageOp::InsertPoint(_) => "InsertPoint",
        CageOp::Subdivide(_) => "Subdivide",
        CageOp::FillHole(_) => "FillHole",
        CageOp::Bridge(_) => "Bridge",
        CageOp::OffsetEdges(_) => "OffsetEdges",
        CageOp::Bevel(_) => "Bevel",
        CageOp::Interpolate(_) => "Interpolate",
        CageOp::Pull(_) => "Pull",
        CageOp::Thicken(_) => "Thicken",
        CageOp::Disc(_) => "Disc",
        CageOp::Cylinder(_) => "Cylinder",
        CageOp::Cone(_) => "Cone",
        CageOp::Sphere(_) => "Sphere",
        CageOp::Quadball(_) => "Quadball",
        CageOp::Torus(_) => "Torus",
        CageOp::Slice(_) => "Slice",
        CageOp::MirrorSymmetry(_) => "MirrorSymmetry",
        CageOp::RadialSymmetry(_) => "RadialSymmetry",
        CageOp::ClearSymmetry(_) => "ClearSymmetry",
        CageOp::ImportMesh(_) => "ImportMesh",
        CageOp::ExtrudeCurves(_) => "ExtrudeCurves",
        CageOp::Revolve(_) => "Revolve",
        CageOp::Sweep(_) => "Sweep",
        CageOp::Pipe(_) => "Pipe",
        CageOp::Loft(_) => "Loft",
        CageOp::Match(_) => "Match",
        CageOp::FromFaces(_) => "FromFaces",
    }
}

/// Every wire operation, one per variant of [`SubdOp`], naming elements of a box and the objects of a part.
///
/// `loop_a` and `loop_b` are the closed chains of the edges of two faces of the part, `face` a four-sided Face and `target`
/// a Face to pull onto.
fn every_wire_operation(loop_a: &[NameId], loop_b: &[NameId], face_name: NameId) -> Vec<SubdOp> {
    let elements = |kind: SubdKind, numbers: &[u32]| -> Vec<SubdElement> {
        numbers
            .iter()
            .map(|&number| SubdElement { kind, number, image: 0 })
            .collect()
    };
    let vertices = |numbers: &[u32]| elements(SubdKind::Vertex, numbers);
    let edges = |numbers: &[u32]| elements(SubdKind::Edge, numbers);
    let faces = |numbers: &[u32]| elements(SubdKind::Face, numbers);
    let placement = SubdPlacement {
        frame: WORLD,
        anchor: SubdAnchor::Centre,
    };
    let motion = SubdMotion::Translation {
        offset: [1.0, 0.0, 0.0],
    };
    let line = SubdLine {
        origin: [0.0; 3],
        direction: [0.0, 0.0, 1.0],
    };
    vec![
        SubdOp::Box {
            placement,
            length: 1.0,
            width: 1.0,
            height: 1.0,
            faces: [1, 1, 1],
        },
        SubdOp::Plane {
            placement,
            length: 1.0,
            width: 1.0,
            faces: [1, 1],
        },
        SubdOp::Weld {
            vertices: vertices(&[1, 2]),
            target: SubdWeldTarget::First,
        },
        SubdOp::WeldByDistance {
            vertices: vertices(&[1, 2]),
            distance: 0.1,
        },
        SubdOp::Stitch {
            first: vertices(&[1, 2]),
            second: vertices(&[3, 4]),
            position: SubdStitchPosition::Middle,
        },
        SubdOp::Unweld { edges: edges(&[1]) },
        SubdOp::Delete { elements: faces(&[1]) },
        SubdOp::Dissolve {
            edges: edges(&[1]),
            vertices: Vec::new(),
        },
        SubdOp::Collapse { edges: edges(&[1]) },
        SubdOp::SpinEdge { edge: edge(1) },
        SubdOp::Duplicate {
            faces: faces(&[1]),
            motion,
        },
        SubdOp::Detach { faces: faces(&[1]) },
        SubdOp::Flip { faces: faces(&[1]) },
        SubdOp::Mirror {
            faces: faces(&[1]),
            plane: WORLD,
        },
        SubdOp::Crease {
            edges: edges(&[1]),
            vertices: Vec::new(),
        },
        SubdOp::Uncrease {
            edges: edges(&[1]),
            vertices: Vec::new(),
        },
        SubdOp::Sharpness {
            edges: edges(&[1]),
            steps: 1.0,
        },
        SubdOp::Freeze {
            vertices: vertices(&[1]),
        },
        SubdOp::Unfreeze {
            vertices: vertices(&[1]),
        },
        SubdOp::Transform {
            elements: SubdMoved::Elements {
                elements: vertices(&[1]),
            },
            motion,
            soft: None,
            space: SubdSpace::World,
        },
        SubdOp::Slide {
            target: SubdSlideTarget::Chain {
                vertices: vertices(&[1, 2]),
            },
            ratio: 0.5,
        },
        SubdOp::Smooth {
            vertices: vertices(&[1]),
            strength: 0.5,
            steps: 1,
        },
        SubdOp::Flatten {
            vertices: vertices(&[1, 2, 3]),
            plane: None,
        },
        SubdOp::Straighten {
            vertices: vertices(&[1, 2, 3]),
            line: Some(line),
        },
        SubdOp::Circularize {
            loop_vertices: vertices(&[1, 2, 3, 4]),
            radius: None,
        },
        SubdOp::SetPosition {
            vertices: vertices(&[1]),
            coordinates: [Some(SubdCoordinate::Value { value: 1.0 }), None, None],
        },
        SubdOp::Face {
            points: vec![
                SubdFacePoint::Vertex { vertex: vertex(1) },
                SubdFacePoint::Position { position: [0.0; 3] },
            ],
        },
        SubdOp::ExtrudeFaces {
            faces: faces(&[1]),
            grouping: SubdGrouping::Region,
            direction: SubdExtrudeDirection::Normal,
            distance: 1.0,
        },
        SubdOp::ExtrudeEdges {
            edges: edges(&[1]),
            direction: SubdEdgeDirection::Outward,
            distance: 1.0,
        },
        SubdOp::Inset {
            faces: faces(&[1]),
            grouping: SubdGrouping::PerFace,
            amount: SubdInsetAmount::Ratio { value: 0.2 },
        },
        SubdOp::InsertLoop {
            edge: edge(1),
            count: 1,
            spacing: SubdLoopSpacing::Equal,
        },
        SubdOp::InsertPoint {
            points: vec![SubdCagePoint::Vertex { vertex: vertex(1) }],
        },
        SubdOp::Subdivide {
            faces: faces(&[1]),
            kind: SubdSubdivideKind::Simple,
        },
        SubdOp::FillHole {
            edge: edge(1),
            fill: SubdHoleFill::Fan,
        },
        SubdOp::Bridge {
            first: SubdBridgeSide::Faces { faces: faces(&[1]) },
            second: SubdBridgeSide::Faces { faces: faces(&[2]) },
            segments: 1,
            twist: 0,
        },
        SubdOp::OffsetEdges {
            edges: edges(&[1]),
            ratio: 0.2,
            side: SubdOffsetSide::Both,
        },
        SubdOp::Bevel {
            edges: edges(&[1]),
            width: 0.1,
            segments: 1,
        },
        SubdOp::Slice {
            plane: WORLD,
            keep: SubdSliceKeep::Both,
        },
        SubdOp::MirrorSymmetry {
            faces: faces(&[1]),
            planes: vec![WORLD],
        },
        SubdOp::RadialSymmetry {
            faces: faces(&[1]),
            axis: WORLD,
            count: 4,
        },
        SubdOp::ClearSymmetry { faces: faces(&[1]) },
        SubdOp::ImportMesh {
            text: "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n".to_string(),
            creases_at_unwelded_edges: false,
        },
        SubdOp::Disc {
            frame: WORLD,
            radius: 1.0,
            inner_radius: 0.0,
            faces_around: 8,
            rings: 1,
        },
        SubdOp::Cylinder {
            frame: WORLD,
            radius: 1.0,
            height: 1.0,
            faces: [8, 1],
            caps: SubdCaps {
                bottom: false,
                top: false,
            },
            cap_rings: 1,
        },
        SubdOp::Cone {
            frame: WORLD,
            radii: [1.0, 0.5],
            height: 1.0,
            faces: [8, 1],
            caps: SubdCaps {
                bottom: false,
                top: false,
            },
            cap_rings: 1,
        },
        SubdOp::Sphere {
            frame: WORLD,
            radius: 1.0,
            faces: [8, 4],
        },
        SubdOp::Quadball {
            frame: WORLD,
            radius: 1.0,
            faces: 1,
        },
        SubdOp::Torus {
            frame: WORLD,
            major_radius: 2.0,
            minor_radius: 0.5,
            faces: [8, 4],
        },
        SubdOp::Interpolate {
            vertices: vertices(&[1]),
        },
        SubdOp::Pull {
            vertices: vertices(&[1]),
            mode: SubdPullMode::Cage,
            offset: 0.0,
            targets: vec![face_name],
        },
        SubdOp::Thicken {
            faces: faces(&[1]),
            distance: 1.0,
            both_sides: false,
            with_sides: true,
        },
        SubdOp::ExtrudeCurves {
            curves: loop_a.to_vec(),
            direction: [0.0, 0.0, 1.0],
            distance: 1.0,
            faces: [4, 2],
        },
        SubdOp::Revolve {
            curves: loop_a.to_vec(),
            axis: line,
            angle: 1.0,
            faces: [4, 4],
        },
        SubdOp::Sweep {
            profiles: loop_a.to_vec(),
            path: loop_b.to_vec(),
            rail: None,
            faces: [4, 4],
        },
        SubdOp::Pipe {
            path: loop_a.to_vec(),
            radius: 0.1,
            faces: [8, 4],
            ends: [SubdPipeEnd::Open, SubdPipeEnd::Open],
            cap_rings: 1,
        },
        SubdOp::Loft {
            sections: vec![loop_a.to_vec(), loop_b.to_vec()],
            faces: [4, 4],
            closed: false,
        },
        SubdOp::Match {
            chain: vertices(&[1, 2]),
            target: loop_a.to_vec(),
            continuity: SubdMatchContinuity::G0,
            associative: false,
        },
        SubdOp::FromFaces {
            faces: vec![face_name],
            counts: [2, 2],
        },
    ]
}

#[test]
fn every_tool_of_the_kernel_has_a_wire_form_and_the_wire_form_maps_onto_it() {
    let mut model = Model::build();
    // The names of a part as the mapping resolves them: the closed chains of the edges of two Faces of the block, and a
    // four-sided Face.
    let part = state_of(&mut model.cage.ui);
    let state = part.current();
    let world = state.world();
    let block = world
        .bodies()
        .iter()
        .map(|(id, _)| world.body(id))
        .find(|b| b.faces().count() == 6)
        .expect("the block");
    let lid = block.faces().next().expect("a face");
    let edge_names =
        |face: pm_topology::FaceRef<'_>| -> Vec<Name> { face.edges().filter_map(|e| e.name().cloned()).collect() };
    let lid_edges = edge_names(lid);
    let opposite = block
        .faces()
        .find(|f| edge_names(*f).iter().all(|n| !lid_edges.contains(n)))
        .expect("the opposite face");
    let mut names = crate::names::NameTable::new();
    let loop_a = names.ids(&lid_edges);
    let loop_b = names.ids(&edge_names(opposite));
    let face_name = names.id(lid.name());
    assert_eq!((loop_a.len(), loop_b.len()), (4, 4));

    let cage = Cage::new()
        .apply(
            &CageOp::Box(pm_subd::BoxParameters {
                placement: pm_subd::Placement {
                    frame: pm_geometry::Frame::WORLD,
                    anchor: pm_subd::Anchor::Centre,
                },
                length: 2.0,
                width: 2.0,
                height: 2.0,
                faces: [1, 1, 1],
            }),
            &NoGeometry,
        )
        .expect("a box")
        .cage;
    let model_refs = crate::subd::ModelRefs::new(state, &names);
    let wire = every_wire_operation(&loop_a, &loop_b, face_name);
    let mut tools = BTreeSet::new();
    for op in &wire {
        let request = crate::subd::cage_operation(&cage, model_refs, op, None)
            .unwrap_or_else(|refusal| panic!("{op:?} maps onto a tool, not {refusal:?}"));
        tools.insert(tool(&request.op));
        // The geometry an operation measures to is the model's, and an operation without any has none.
        let source = crate::subd::geometry_of(model_refs, op).expect("the targets resolve");
        if matches!(op, SubdOp::Pull { .. }) {
            assert!(source.nearest(pm_numerics::Vec3::new(0.0, 0.0, 100.0)).is_some());
        }
    }
    assert_eq!(tools.len(), wire.len(), "every wire operation is another tool");
    // The tools of the kernel, as the arms of `tool` name them: no tool without a wire form.
    let kernel: BTreeSet<&str> = ALL_TOOLS.iter().copied().collect();
    assert_eq!(tools, kernel);
    let _ = SurfaceTargets::of_faces;
}

/// The names `tool` gives, one per variant of the kernel's operation.
const ALL_TOOLS: &[&str] = &[
    "Box",
    "Plane",
    "Weld",
    "WeldByDistance",
    "Stitch",
    "Unweld",
    "Delete",
    "Dissolve",
    "Collapse",
    "SpinEdge",
    "Duplicate",
    "Detach",
    "Flip",
    "Mirror",
    "Crease",
    "Uncrease",
    "Sharpness",
    "Freeze",
    "Unfreeze",
    "Transform",
    "Slide",
    "Smooth",
    "Flatten",
    "Straighten",
    "Circularize",
    "SetPosition",
    "Face",
    "ExtrudeFaces",
    "ExtrudeEdges",
    "Inset",
    "InsertLoop",
    "InsertPoint",
    "Subdivide",
    "FillHole",
    "Bridge",
    "OffsetEdges",
    "Bevel",
    "Interpolate",
    "Pull",
    "Thicken",
    "Disc",
    "Cylinder",
    "Cone",
    "Sphere",
    "Quadball",
    "Torus",
    "Slice",
    "MirrorSymmetry",
    "RadialSymmetry",
    "ClearSymmetry",
    "ImportMesh",
    "ExtrudeCurves",
    "Revolve",
    "Sweep",
    "Pipe",
    "Loft",
    "Match",
    "FromFaces",
];
