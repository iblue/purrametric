//! Tests of From Faces on two Faces of a part that meet along an Edge: a Loft of four Edges, and a fill whose Loop has
//! seven, since three of its sides consist of a line and an arc or a line, an arc and a line. The curves of the fill on
//! its Surface lie up to a third of a tenth of a micrometre beside each other where they meet and turn there by up to
//! 0.07 degrees, within the tolerance of the Vertices.

use pm_protocol::subd::SubdOp;

use super::subd_session::Cage3;
use super::*;

const PART: &str =
    include_str!("../../../../parts/bugs/a-loft-and-a-fill-side-by-side-with-four-clear-corners-each.part.json");

/// The corners of the Loft and of the fill; the last two of the first are the first two of the second.
const CORNERS: [[[f32; 3]; 4]; 2] = [
    [
        [136.6467, -57.5184, 20.0],
        [136.6467, -29.6125, 54.0],
        [40.6567, -29.6125, 54.0],
        [40.4118, -57.5184, 20.0],
    ],
    [
        [40.6567, -29.6125, 54.0],
        [40.4118, -57.5184, 20.0],
        [0.0, -81.5184, 20.0],
        [0.0, -81.5184, 54.0],
    ],
];

/// How far a corner of a cage may lie from the corners above, which are rounded to four digits.
const CORNER_REACH: f32 = 5e-4;

/// Opens the part with an empty cage after its features: the cage, and the Faces of the Loft and of the fill.
fn open() -> (Cage3, [NameId; 2]) {
    let mut ui = Ui::new();
    let (view, views) = part(ui.send(RequestBody::OpenPart {
        content: PART.to_string(),
        quality: None,
    }));
    let of = |before_the_end: usize| {
        let feature = view.features[view.features.len() - before_the_end].name;
        let made = views[0].faces.iter().find(|face| face.feature == Some(feature));
        made.expect("the feature made a Face").face
    };
    let faces = [of(6), of(2)];
    (Cage3::open_in(ui).0, faces)
}

fn from_faces(faces: Vec<NameId>, counts: [u32; 2]) -> Vec<SubdOp> {
    vec![SubdOp::FromFaces { faces, counts }]
}

#[test]
fn a_face_with_four_clear_corners_gives_a_cage_whatever_its_number_of_edges() {
    let (mut cage, faces) = open();
    for (face, corners) in faces.into_iter().zip(CORNERS) {
        let answer = cage.preview(from_faces(vec![face], [4, 4]));
        assert!(answer.view.error.is_none(), "{:?}", answer.view.error);
        assert_eq!((cage.held.vertices.len(), cage.held.faces.len()), (5 * 5, 4 * 4));
        for corner in corners {
            let at_it = cage
                .held
                .vertices
                .values()
                .filter(|(point, _)| point.iter().zip(corner).all(|(a, b)| (a - b).abs() < CORNER_REACH));
            assert_eq!(at_it.count(), 1, "a vertex at the corner {corner:?}");
        }
    }
}

#[test]
fn two_faces_give_one_cage_that_shares_the_vertices_on_their_common_edge() {
    let (mut cage, [loft, fill]) = open();
    for faces in [vec![loft, fill], vec![fill, loft]] {
        for counts in [[4, 4], [8, 6], [2, 6]] {
            let [a, b] = counts.map(|count| count as usize);
            let answer = cage.preview(from_faces(faces.clone(), counts));
            assert!(answer.view.error.is_none(), "{:?}", answer.view.error);
            // The common side is the third of the Loft and the fourth of the fill; the first of the list decides which
            // count it gets.
            let along = if faces[0] == loft { a } else { b };
            assert_eq!(cage.held.faces.len(), 2 * a * b);
            assert_eq!(
                cage.held.vertices.len(),
                2 * (a + 1) * (b + 1) - (along + 1),
                "{counts:?}: the vertices on the common Edge once"
            );
        }
    }
}
