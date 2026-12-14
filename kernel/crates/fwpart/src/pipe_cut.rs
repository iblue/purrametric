//! The translation of an old `pipeCut` into a Pipe Cut: everything of the Faces of the Bodies within the radius of
//! the Edges removed, the rest kept as sheets.
//!
//! | Old | Pipe Cut |
//! |---|---|
//! | `radius` | the radius, 0 where missing (the feature refuses it); an expression is unsupported, as the radius has no number of the feature an expression could drive |
//! | `edges` (`{faces, at}`) | the edges, each the edge at its point ([`Builder::edge_id`]) |
//! | `faces` (names) | the faces, each name the faces at the points the block `located` gives for it; where one old face is several faces here, the edges between them were no edges of the old face, so the edges of the boundary of their union are taken instead |
//! | the old body | the bodies of the references: the old keys of their sheets are removed from the sheets of the translation, and the sheets of the result are kept under the `id` of the feature, also where the old body was a solid, as the old feature stored its result under its `id` |

use pm_features::{Feature, PipeCutFeature};
use pm_naming::{Name, Reference, Token};
use pm_topology::{BodyKind, EdgeId, FaceId, World};

use super::document::OldFeature;
use super::{Builder, Step, reference};

impl Builder {
    /// An old `pipeCut`, as a Pipe Cut (see the module).
    pub(super) fn pipe_cut(&mut self, f: &OldFeature<'_>) -> Step {
        let radius = f.number("radius", 0.0)?;
        let mut edges: Vec<EdgeId> = Vec::new();
        for old in f.edges("edges")? {
            edges.push(self.edge_id(f, &old)?);
        }
        let mut faces: Vec<FaceId> = Vec::new();
        for name in f.strings("faces") {
            match self.face_ids(f, name)?[..] {
                [face] => faces.push(face),
                ref pieces => edges.extend(boundary(self.state().world(), pieces)),
            }
        }
        edges.sort_unstable();
        edges.dedup();
        faces.sort_unstable();
        faces.dedup();
        let state = self.state();
        let world = state.world();
        let mut targets: Vec<Name> = Vec::new();
        let bodies = edges
            .iter()
            .flat_map(|&e| world.edge(e).faces().map(|face| face.body().id()).collect::<Vec<_>>())
            .chain(faces.iter().map(|&face| world.face(face).body().id()));
        for body in bodies {
            let name = world.body(body).name();
            if !targets.contains(name) {
                targets.push(name.clone());
            }
        }
        let target_refs: Vec<Reference> = targets
            .iter()
            .map(|name| reference(state, name.clone()))
            .collect::<Result<_, _>>()?;
        let keys = self.keys_of(&target_refs);
        let edge_refs: Vec<Reference> = edges
            .iter()
            .map(|&edge| self.edge_reference(edge))
            .collect::<Result<_, _>>()?;
        let face_refs: Vec<Reference> = faces
            .iter()
            .map(|&face| self.face_reference(face))
            .collect::<Result<_, _>>()?;
        let name = self.part.new_feature_name(Token::PipeCut);
        let before = self.body_names();
        let result = self.add(Feature::PipeCut(PipeCutFeature::new(
            name, edge_refs, face_refs, radius,
        )));
        for key in &keys {
            self.surfaces.remove(key);
        }
        let rest: Vec<Name> = self
            .left(&before, &targets)
            .into_iter()
            .filter(|n| {
                self.body_named(n)
                    .is_some_and(|b| self.state().world().body(b).kind() == BodyKind::Sheet)
            })
            .collect();
        if !rest.is_empty() {
            self.surfaces.insert(f.id().to_string(), rest);
        }
        Ok(result)
    }
}

/// The edges of the boundary of the union of the faces `faces` of `world`: those with a lane in one of them and none
/// in another, each once, in the order of the faces and their lanes.
fn boundary(world: &World, faces: &[FaceId]) -> Vec<EdgeId> {
    let mut edges: Vec<EdgeId> = Vec::new();
    for &face in faces {
        for lane in world.face(face).lanes() {
            let inside = lane.partner().is_some_and(|other| faces.contains(&other.face().id()));
            let edge = lane.edge().id();
            if !inside && !edges.contains(&edge) {
                edges.push(edge);
            }
        }
    }
    edges
}

#[cfg(test)]
mod tests;
