//! What the tools of a cage take from the model: curves of sketches, edges and pieces of either, joined into chains; the
//! Faces whose boundary a cage follows; the Faces beside an Edge; the Faces and Bodies a Pull measures to.
//!
//! The cage ([`pm_subd`]) knows no topology, so the feature layer, which resolves references, turns what they name into
//! the values the tools take: [`CurveChain`]s, [`FaceSource`]s and a [`GeometrySource`]. Both the open cage of the
//! session and the regeneration of a stored Match use these functions, so a tool takes the same geometry from a
//! reference in both.
//!
//! | The reference names | The tool gets |
//! |---|---|
//! | curves of sketches, edges, pieces of either ([`MeowNurbsFeature::KINDS`]) | the chains the curves join into ([`State::curve_chains`], its failures as [`SubdFailure::of_chain`]) |
//! | a Face | its Surface, its facing and its boundary chains in the parameter plane ([`State::face_sources`]) |
//! | an Edge, a piece of an Edge | the Face beside it ([`State::faces_beside`]) |
//! | Faces and Bodies | the nearest point and the normal there ([`SurfaceTargets`]) |
//!
//! [`FaceAlgorithmsFaceRef::sides`] provides the four sides of a patch or the two rims of an annulus.

use std::collections::BTreeSet;

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_naming::{EntityKind, Name};
use pm_numerics::{Vec3, largest_tolerance};
use pm_subd::{FaceSource, GeometrySource};
use pm_topology::{EdgeId, FaceId, Facing};

use crate::error::FeatureError;
use crate::meownurbs::MeowNurbsFeature;
use crate::reference::{FeaturesReference, Located, Need, ReferenceError};
use crate::regeneration::resolve_parameter;
use crate::state::State;
use crate::subd::SubdFailure;
use pm_naming::Reference;

/// The kinds a reference to the curves of a tool of the cage resolves to.
pub const SUBD_CURVE_KINDS: [EntityKind; 5] = MeowNurbsFeature::KINDS;

/// The hits of a list of references, each once, in the order they were found.
///
/// # Parameters
/// - `lists`: the hits of each reference.
fn distinct(lists: impl IntoIterator<Item = Vec<Located>>) -> Vec<Located> {
    let mut hits: Vec<Located> = Vec::new();
    for hit in lists.into_iter().flatten() {
        if !hits.contains(&hit) {
            hits.push(hit);
        }
    }
    hits
}

impl State {
    /// The objects the references name in this state, each once: for a place that takes objects of any of the kinds
    /// `kinds`, as [`crate::Regeneration::resolve_among`] does for the references of a feature, for what the session
    /// asks while a cage is open and no feature regenerates.
    ///
    /// # Parameters
    /// - `references`: the references, in the order chosen.
    /// - `kinds`: the kinds the place takes.
    /// - `need`: how many objects each reference must hit.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] with the position of the reference in `references`: [`ReferenceError::WrongKind`] for a
    /// reference of another kind, otherwise the error of resolving it; [`FeatureError::Sketch`] for a piece of a curve of
    /// a sketch that cannot be formed.
    ///
    /// # Cost
    /// One resolution per reference ([`Reference::resolve`]).
    pub fn resolve_all(
        &self,
        references: &[Reference],
        kinds: &[EntityKind],
        need: Need,
    ) -> Result<Vec<Located>, FeatureError> {
        let lists: Vec<Vec<Located>> = references
            .iter()
            .enumerate()
            .map(|(index, reference)| resolve_parameter(reference, index, kinds, self, need).map(|r| r.hits))
            .collect::<Result<_, _>>()?;
        Ok(distinct(lists))
    }

    /// The references to the objects of this state that carry the names `names`.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] with the position of the name: [`ReferenceError::Lost`] for a name no object carries,
    /// [`ReferenceError::Ambiguous`] for one that could not be found again reliably.
    pub fn references_to(&self, names: &[Name]) -> Result<Vec<Reference>, FeatureError> {
        names
            .iter()
            .enumerate()
            .map(|(index, name)| Reference::new(self, name.clone()).map_err(|e| FeatureError::Reference(index, e)))
            .collect()
    }

    /// The Faces `hits` as the sources of the tool From Faces: the Surface, the facing, the tolerance of the boundary
    /// and the four sides or two rims of each.
    ///
    /// # Parameters
    /// - `hits`: Faces of this state.
    ///
    /// # Preconditions
    /// Every hit is a Face of this state.
    ///
    /// # Returns
    /// A source per Face, in the order of `hits`. The tool checks that the boundary chains close before fitting a cage.
    ///
    /// # Errors
    /// [`SubdFailure::FaceWithoutSides`] with the first Face that has neither four sides nor two rims, and why.
    ///
    /// # Cost
    /// Two derivatives per Vertex and a clone of each PCurve in the boundary chains.
    pub fn face_sources(&self, hits: &[Located]) -> Result<Vec<FaceSource>, FeatureError> {
        hits.iter()
            .map(|&hit| {
                let Located::Face(id) = hit else {
                    panic!("a reference to a Face resolves to Faces, got {hit:?}");
                };
                let face = self.world().face(id);
                let sides = face.sides().map_err(|reason| {
                    FeatureError::Subd(SubdFailure::FaceWithoutSides {
                        face: self.name_of(hit),
                        reason,
                    })
                })?;
                let boundary = face.lanes().flat_map(|lane| {
                    let vertex = lane.end_vertex().map(|vertex| vertex.tolerance());
                    std::iter::once(lane.edge().tolerance()).chain(vertex)
                });
                Ok(FaceSource {
                    surface: face.surface().clone(),
                    sides,
                    reversed: face.facing() == Facing::Inward,
                    tolerance: largest_tolerance(boundary),
                })
            })
            .collect()
    }

    /// The Faces beside the Edges `hits`: the one Face of each, which an Edge has only on the boundary of a sheet.
    ///
    /// # Errors
    /// [`SubdFailure::NoFaceBeside`] with the first object that is no Edge or piece of an Edge with exactly one Face (a
    /// curve of a sketch, an Edge between two Faces).
    ///
    /// # Returns
    /// The Faces, each once, ascending.
    pub fn faces_beside(&self, hits: &[Located]) -> Result<Vec<FaceId>, FeatureError> {
        let mut faces = BTreeSet::new();
        for &hit in hits {
            let beside = match hit {
                Located::Edge(edge) | Located::EdgePiece(edge, _) => single_face(self, edge),
                _ => None,
            };
            let Some(face) = beside else {
                return Err(FeatureError::Subd(SubdFailure::NoFaceBeside {
                    target: self.name_of(hit),
                }));
            };
            faces.insert(face);
        }
        Ok(faces.into_iter().collect())
    }
}

/// The Face of the Edge `edge` if it has exactly one.
fn single_face(state: &State, edge: EdgeId) -> Option<FaceId> {
    let mut faces = state.world().edge(edge).faces();
    match (faces.next(), faces.next()) {
        (Some(face), None) => Some(face.id()),
        _ => None,
    }
}

/// The nearest point of Faces and Bodies of a state and the normal of the Face there, from the certified distance: what a
/// Pull measures to, and what a Match with G1 takes the surface beside its target from.
///
/// Invariant: every face of `faces` is a Face of the world of `state`. Established by [`SurfaceTargets::new`] and
/// [`SurfaceTargets::of_faces`].
///
/// # Cost
/// A clone of the state (O(1)), the Faces of the targets.
pub struct SurfaceTargets {
    state: State,
    faces: Vec<FaceId>,
}

impl SurfaceTargets {
    /// The targets named by `targets`: the Faces among them, and the Faces of the Bodies among them.
    ///
    /// # Parameters
    /// - `state`: the state the targets lie in.
    /// - `targets`: the names of Faces and Bodies.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] with the position of the name: [`ReferenceError::Lost`] for a name of no object of the
    /// state, [`ReferenceError::WrongKind`] for an object that is no Face or Body.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{State, SurfaceTargets};
    /// use pm_naming::{Name, Token};
    ///
    /// // The empty state has no Face or Body.
    /// let state = State::empty();
    /// assert!(SurfaceTargets::new(&state, &[Name::numbered(None, Token::Face, 1)]).is_err());
    /// assert!(SurfaceTargets::new(&state, &[]).is_ok());
    /// ```
    pub fn new(state: &State, targets: &[Name]) -> Result<SurfaceTargets, FeatureError> {
        let mut faces: BTreeSet<FaceId> = BTreeSet::new();
        for (index, name) in targets.iter().enumerate() {
            match state.locate(name) {
                Some(Located::Face(face)) => {
                    faces.insert(face);
                }
                Some(Located::Body(body)) => {
                    faces.extend(state.world().body(body).faces().map(|face| face.id()));
                }
                Some(_) => return Err(FeatureError::Reference(index, ReferenceError::WrongKind)),
                None => return Err(FeatureError::Reference(index, ReferenceError::Lost)),
            }
        }
        Ok(SurfaceTargets {
            state: state.clone(),
            faces: faces.into_iter().collect(),
        })
    }

    /// The targets that are the Faces `faces` of `state`.
    ///
    /// # Preconditions
    /// Every Face is a Face of the world of `state`.
    pub fn of_faces(state: &State, faces: Vec<FaceId>) -> SurfaceTargets {
        SurfaceTargets {
            state: state.clone(),
            faces,
        }
    }
}

impl GeometrySource for SurfaceTargets {
    /// The nearest point of the targets to `point` and the unit normal of the Face there, out of its material
    /// ([`AnalysisWorld::nearest_on_faces`]); nothing where the nearest point is not single.
    fn nearest(&self, point: Vec3) -> Option<(Vec3, Vec3)> {
        self.state
            .world()
            .nearest_on_faces(point, &self.faces)
            .map(|nearest| (nearest.point, nearest.normal))
    }
}
