//! The faces of a solid with what they go to ([`Moved`]), as the wall between the two and the raw offset take them.

use pm_topology::{BodyId, FaceId, World};
use std::collections::BTreeMap;

use super::FaceImage;
use super::moving::Moving;
use super::reach::Reach;
use super::rim::goes_outward;

/// The faces of a solid with what they go to.
///
/// Invariant: `moving` and `reaches` are in the order of `faces`, `index` holds the place of every face there; every
/// image goes along the normals of its face, at least one goes, and none to the other side of the solid than another.
/// Established by [`Moved::of`].
pub(super) struct Moved {
    pub(super) faces: Vec<FaceId>,
    pub(super) index: BTreeMap<FaceId, usize>,
    pub(super) moving: Vec<Moving>,
    pub(super) reaches: Vec<Reach>,
    /// Whether the images go out of the solid, else into it.
    pub(super) outward: bool,
}

impl Moved {
    /// The faces of the solid `body`, each with its image in `images`. None where the images do not all go along the
    /// normals to one side of the solid, so that they sweep no wall over it.
    ///
    /// # Preconditions
    /// `images` holds an image of every face of the body.
    ///
    /// # Cost
    /// That of [`Reach::of_solid`].
    pub(super) fn of(world: &World, body: BodyId, images: &BTreeMap<FaceId, FaceImage>) -> Option<Moved> {
        let faces: Vec<FaceId> = world.body(body).faces().map(|face| face.id()).collect();
        let moving: Vec<Moving> = faces
            .iter()
            .map(|face| Moving::of(world.face(*face), &images[face]))
            .collect();
        let goes = |side: bool| moving.iter().any(|moving| goes_outward(moving.distance) == Some(side));
        let outward = goes(true);
        if outward == goes(false) || !moving.iter().all(|moving| moving.on_own) {
            return None;
        }
        let index = faces.iter().enumerate().map(|(k, &face)| (face, k)).collect();
        let reaches = Reach::of_solid(world, &index, &moving);
        Some(Moved {
            faces,
            index,
            moving,
            reaches,
            outward,
        })
    }
}
