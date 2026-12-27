//! A sketch in a plane on the Faces that lie in its plane: its curves split them as the curves of a Surface Sketch split
//! its Faces (Split Line).
//!
//! 1. **Pieces.** The edges of the arrangement of the sketch's curves ([`Sketch::arrangement`], no construction
//!    geometry), each as the Curve in the plane of every Face, cut by that Face as a piece of a Surface Sketch is cut by
//!    a Face as it is (`cut_by_face`): a stretch inside the Face is a piece on it that ends where it meets the
//!    boundary, a stretch along an Edge lies on that Edge.
//! 2. **Trial.** The pieces are imprinted into a copy of the World.
//! 3. **What splits.** A new Edge splits where the Faces on its two sides are two. Of the others, which have the same
//!    Face on both sides, nothing is imprinted.
//!
//! | Curve of the sketch, on a Face in its plane | Splits |
//! |---|---|
//! | from Edge to Edge, or from an Edge to another curve that splits | the Face |
//! | closed, inside the Face | the Face, into what lies inside and what lies around it |
//! | with an end inside the Face that no other curve goes on from | nothing beyond the last meeting with a curve that splits |
//! | along an Edge | nothing: the Face ends there |
//! | beyond the Face | nothing there |
//! | across two Faces with a common Edge | both, and the common Edge at the point where it crosses it |
//! | construction geometry | nothing |

use pm_geometric_algorithms::FlatPiece;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{CurveEval, Surface};
use pm_naming::Name;
use pm_sketch::Sketch;
use pm_topology::{EdgeId, FaceId, World};

use super::{AtCut, Imprint, Patches, Piece, PieceCurve, PieceOf, cut_by_face, sort_along};
use crate::error::FeatureError;

/// The curves of the solved planar sketch `sketch` that split the Faces `faces` of `input`, which lie in its plane,
/// imprinted into `world` (module doc). The place of the sketch is its frame.
///
/// # Returns
/// The new Edges of `world`, each with the entities lying on it, sorted and each once; none where no curve splits a
/// Face, and `world` as it was.
///
/// # Preconditions
/// The Faces of `faces` live in `input`, each once, and lie in the plane of the sketch
/// ([`pm_face_algorithms::FaceAlgorithmsFaceRef::lies_in_plane`]); `world` is `input`, or an unchanged copy of it.
///
/// # Errors
/// [`FeatureError::Sketch`] with the error of the arrangement ([`Sketch::arrangement`]), and with
/// [`pm_sketch::SketchError::Crowded`] naming the entities whose ends on the Faces lie so close that they are neither
/// one point nor apart; [`crate::ParameterError::FlatteningFails`] naming a Face by whose boundary a curve cannot be
/// cut.
///
/// # Cost
/// The arrangement; per edge of it and Face the crossings of the Curve with the boundary of the Face; two imprints.
pub(crate) fn split_in_plane(
    world: &mut World,
    input: &World,
    faces: &[FaceId],
    sketch: &Sketch,
) -> Result<Vec<(EdgeId, Vec<Name>)>, FeatureError> {
    let patches = Patches::as_they_are(input, faces);
    let arrangement = sketch.arrangement().map_err(FeatureError::Sketch)?;
    let place = sketch.frame().to_world();
    let mut pieces: Vec<Piece> = Vec::new();
    for (e, edge) in arrangement.edges.iter().enumerate() {
        let curve = arrangement.curves[edge.curve].curve.curve.transformed(&place);
        let closed = edge.from.is_none() && edge.to.is_none();
        let mut on_faces: Vec<FlatPiece> = Vec::new();
        for (f, &face) in faces.iter().enumerate() {
            let surface = &patches.patches[f].surface;
            let Surface::Plane(plane) = surface else {
                panic!("a Face that lies in a plane is planar")
            };
            // A curve that leaves the plane of the Face has no piece on it.
            let Some((pcurve, _)) = curve.in_plane(plane, edge.t0, edge.t1) else {
                continue;
            };
            let piece = FlatPiece {
                range: (edge.t0, edge.t1),
                patch: f,
                turn: 0,
                pcurve,
                scale: 1.0,
                shift: 0.0,
                exact: true,
                ends: [None, None],
                lies_on: None,
            };
            let image = PieceCurve::new(&piece, surface);
            on_faces.extend(cut_by_face(input.face(face), f, &piece, &image, closed)?);
        }
        sort_along(&mut on_faces);
        pieces.extend(on_faces.into_iter().map(|flat| Piece {
            of: PieceOf::Edge(e),
            flat,
            at_cut: [AtCut::Away; 2],
            at_join: [None; 2],
        }));
    }
    let mut trial = input.clone();
    let imprint = Imprint::new(&mut trial, input, &patches, &arrangement, &pieces)?;
    let splits: Vec<bool> = imprint
        .new_edges
        .iter()
        .map(|n| {
            let sides: Vec<FaceId> = trial.edge(n.edge).lanes().map(|lane| lane.face().id()).collect();
            matches!(sides[..], [a, b] if a != b)
        })
        .collect();
    imprint.repeated(world, input, &patches, &arrangement, pieces, &splits)
}
