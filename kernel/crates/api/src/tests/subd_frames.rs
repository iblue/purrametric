//! The frame of the surface at a selection, the space Normal of Transform, and a Transform of the elements the previous
//! operation of its batch left selected (the Alt drag of the UI): over the session, as the UI sends them.

use pm_protocol::error::RequestError;
use pm_protocol::part::ReplyBody;
use pm_protocol::sketch::FrameView;
use pm_protocol::subd::{
    SubdElement, SubdExtrudeDirection, SubdGrouping, SubdKind, SubdMotion, SubdMoved, SubdOp, SubdSpace,
};

use super::subd_session::{Cage3, box_op, face, subd_error, translation, vertex};
use super::*;

/// The frame the kernel reports for elements of the cage as shown.
fn frame_of(cage: &mut Cage3, elements: Vec<SubdElement>) -> FrameView {
    match cage.ui.send(RequestBody::SubdFrame { elements }) {
        ReplyBody::SubdFrame { frame } => frame,
        other => panic!("a frame, not {other:?}"),
    }
}

fn near(a: [f64; 3], b: [f64; 3]) -> bool {
    a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-5)
}

fn position(cage: &Cage3, number: u32) -> [f64; 3] {
    cage.held.vertices[&(number, 0)].0.map(f64::from)
}

/// The faces of the cage whose corners all lie above `height`.
fn faces_above(cage: &Cage3, height: f32) -> Vec<u32> {
    cage.held
        .numbers(SubdKind::Face)
        .into_iter()
        .filter(|number| {
            cage.held.faces[&(*number, 0)]
                .iter()
                .all(|corner| cage.held.vertices[corner].0[2] > height)
        })
        .collect()
}

/// The refusal of the cage a batch of operations meets.
fn refusal(cage: &mut Cage3, ops: Vec<SubdOp>) -> pm_protocol::subd::SubdErrorView {
    subd_error(cage.refused(RequestBody::EditSubd { ops, quality: None }))
}

#[test]
fn the_frame_of_a_selection_is_that_of_the_surface_at_its_vertices_in_the_cage_as_shown() {
    let mut cage = Cage3::open();
    cage.edit(vec![box_op([2, 2, 2])]);
    // The four faces on top of a box of 2 × 2 × 2 faces (its size is 4, centred on the origin in x and y, from z = 0).
    let tops = faces_above(&cage, 3.9);
    assert_eq!(tops.len(), 4);
    let selection: Vec<SubdElement> = tops.iter().map(|&n| face(n)).collect();
    let frame = frame_of(&mut cage, selection.clone());
    assert!(near(frame.z, [0.0, 0.0, 1.0]), "{frame:?}");
    assert!(near(frame.x, [1.0, 0.0, 0.0]), "no edge: the x axis of the world");
    assert!(frame.origin[2] > 3.0 && frame.origin[0].abs() < 1e-5, "{frame:?}");
    // A preview is what is shown: the frame follows it.
    let numbers = cage.held.numbers(SubdKind::Vertex);
    cage.preview(vec![translation(
        numbers.iter().map(|&n| vertex(n)).collect(),
        [0.0, 0.0, 10.0],
    )]);
    let previewed = frame_of(&mut cage, selection);
    assert!(
        (previewed.origin[2] - frame.origin[2] - 10.0).abs() < 1e-4,
        "{previewed:?}"
    );
}

#[test]
fn a_frame_of_nothing_or_of_what_is_not_there_is_refused_with_its_code() {
    let mut cage = Cage3::open();
    cage.edit(vec![box_op([1, 1, 1])]);
    let mut refused = |elements| match cage.refused(RequestBody::SubdFrame { elements }) {
        RequestError::Subd { error } => error.code,
        other => panic!("a refusal of the cage, not {other:?}"),
    };
    assert_eq!(refused(Vec::new()), "Cage.EmptySelection");
    assert_eq!(refused(vec![vertex(9999)]), "Request.UnknownElement");
}

#[test]
fn in_the_space_normal_every_vertex_moves_along_its_own_normal() {
    let mut cage = Cage3::open();
    cage.edit(vec![box_op([1, 1, 1])]);
    let numbers = cage.held.numbers(SubdKind::Vertex);
    let before: Vec<[f64; 3]> = numbers.iter().map(|&n| position(&cage, n)).collect();
    cage.edit(vec![SubdOp::Transform {
        elements: SubdMoved::Elements {
            elements: numbers.iter().map(|&n| vertex(n)).collect(),
        },
        motion: SubdMotion::Translation {
            offset: [0.0, 0.0, 1.0],
        },
        soft: None,
        space: SubdSpace::Normal,
    }]);
    let diagonal = 1.0 / pm_numerics::sqrt(3.0);
    for (&number, before) in numbers.iter().zip(before) {
        let after = position(&cage, number);
        // The centre of the box is (0, 0, 2): a corner moves one away from it, along its diagonal.
        let away = [before[0].signum(), before[1].signum(), (before[2] - 2.0).signum()];
        let step = [0, 1, 2].map(|k| (after[k] - before[k]) * away[k]);
        assert!(near(step, [diagonal; 3]), "{before:?} {after:?}");
    }
}

/// The batch of an Alt drag: the face extruded by nothing, and what is left of it moved.
fn extruded_and_moved(top: u32, offset: [f64; 3]) -> Vec<SubdOp> {
    vec![
        SubdOp::ExtrudeFaces {
            faces: vec![face(top)],
            grouping: SubdGrouping::Region,
            direction: SubdExtrudeDirection::Normal,
            distance: 0.0,
        },
        SubdOp::Transform {
            elements: SubdMoved::Left,
            motion: SubdMotion::Translation { offset },
            soft: None,
            space: SubdSpace::World,
        },
    ]
}

#[test]
fn a_transform_of_what_the_previous_operation_left_moves_the_extruded_faces_in_one_step_of_the_history() {
    let mut cage = Cage3::open();
    cage.edit(vec![box_op([1, 1, 1])]);
    let before = cage.held.clone();
    let [top] = faces_above(&cage, 3.9)[..] else {
        panic!("one face on top of a box of one face per side");
    };
    let made = cage.edit(extruded_and_moved(top, [0.0, 0.0, 3.0]));
    assert_eq!(
        cage.held.numbers(SubdKind::Vertex).len(),
        before.numbers(SubdKind::Vertex).len() + 4,
        "the four vertices of the copy of the boundary"
    );
    assert!(!made.selection.is_empty(), "the moved faces stay selected");
    // The face is 3 mm above the old top (z = 4), which stays.
    let corners = &cage.held.faces[&(top, 0)];
    assert!(
        corners
            .iter()
            .all(|corner| (cage.held.vertices[corner].0[2] - 7.0).abs() < 1e-5)
    );
    // One undo takes back the extrusion and the move together.
    cage.apply(RequestBody::UndoSubd { quality: None });
    assert!(cage.held.same_as(&before));
    // A preview of the batch is the same cage without a step of the history, and its end shows the cage as it was.
    cage.preview(extruded_and_moved(top, [0.0, 0.0, 3.0]));
    assert!(cage.last.previewing);
    assert!(cage.held.vertices.len() > before.vertices.len());
    cage.apply(RequestBody::EndSubdPreview);
    assert!(cage.held.same_as(&before));
}

#[test]
fn a_transform_of_what_the_previous_operation_left_needs_a_previous_operation_that_left_something() {
    let mut cage = Cage3::open();
    cage.edit(vec![box_op([1, 1, 1])]);
    let left = SubdOp::Transform {
        elements: SubdMoved::Left,
        motion: SubdMotion::Translation {
            offset: [0.0, 0.0, 1.0],
        },
        soft: None,
        space: SubdSpace::World,
    };
    assert_eq!(refusal(&mut cage, vec![left.clone()]).code, "Request.NothingLeft");
    // After an operation that left its elements selected there is something: what a later operation of the batch fails
    // on changes nothing, also after the first ones worked.
    let held = cage.held.clone();
    let numbers = cage.held.numbers(SubdKind::Vertex);
    let moved = translation(vec![vertex(numbers[0])], [0.0, 0.0, 1.0]);
    let error = refusal(&mut cage, vec![moved, left, translation(vec![vertex(9999)], [0.0; 3])]);
    assert_eq!(error.code, "Request.UnknownElement");
    assert_eq!(cage.held, held);
}
