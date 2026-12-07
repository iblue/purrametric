//! What the tools of a cage take from the model: curves of sketches, edges and pieces of either, joined into chains; the
//! Faces whose four sides a cage follows; the Faces beside an Edge; the Faces and Bodies a Pull measures to.
//!
//! The cage ([`pm_subd`]) knows no topology, so the feature layer, which resolves references, turns what they name into
//! the values the tools take: [`CurveChain`]s, [`FaceSource`]s and a [`GeometrySource`]. Both the open cage of the
//! session and the regeneration of a stored Match use these functions, so a tool takes the same geometry from a
//! reference in both.
//!
//! | The reference names | The tool gets |
//! |---|---|
//! | curves of sketches, edges, pieces of either ([`MeowNurbsFeature::KINDS`]) | the chains the curves join into ([`State::curve_chains`]) |
//! | a Face | its Surface, its facing and the chains of its four sides in the parameter plane ([`State::face_sources`]) |
//! | an Edge, a piece of an Edge | the Face beside it ([`State::faces_beside`]) |
//! | Faces and Bodies | the nearest point and the normal there ([`SurfaceTargets`]) |
//!
//! **The four sides of a Face.** The boundary of a Face in its parameter plane is a rectangle or something that closes
//! into one.
//!
//! | The Loops of the Face | Its sides |
//! |---|---|
//! | one, cut at four corners: a vertex where the Lane that arrives and the one that leaves do not join tangentially ([`FaceAlgorithmsVertexRef::joint`]) | the chains of Lanes between the corners; the first side begins at the first corner after the start of the Loop |
//! | two, each of one Lane (the rings of a tube, whose surface closes on itself in one direction) | the Lane of the first Loop, the straight segment of the parameter plane from its end to the start of the Lane of the second, that Lane, and the segment back: the Face cut open along a line between the rings |
//! | any other | none, which the tool refuses as not four-sided |

use std::collections::BTreeSet;

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometry::{JointKind, Line2, PCurve, SurfaceEval};
use pm_naming::{EntityKind, Name};
use pm_numerics::{LINEAR_RESOLUTION, Vec2, Vec3};
use pm_operations::{BoundaryChain, BoundaryCurve};
use pm_sketch::SketchError;
use pm_subd::{FROM_FACES_SIDES, FaceSource, GeometrySource, SidePiece};
use pm_topology::{Direction, EdgeId, FaceId, FaceRef, Facing, LaneRef};

use crate::error::FeatureError;
use crate::meownurbs::MeowNurbsFeature;
use crate::reference::{FeaturesReference, Located, Need, ReferenceError};
use crate::regeneration::resolve_parameter;
use crate::state::State;
use crate::subd::SubdFailure;
use pm_naming::Reference;

/// The kinds a reference to the curves of a tool of the cage resolves to.
pub const SUBD_CURVE_KINDS: [EntityKind; 4] = MeowNurbsFeature::KINDS;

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

    /// The pieces of curves the objects `hits` are: each a curve over a range, with its tolerance and the name of the
    /// object it is taken from.
    ///
    /// # Parameters
    /// - `hits`: curves of sketches, edges and pieces of either, as [`SUBD_CURVE_KINDS`] resolve to.
    ///
    /// # Errors
    /// [`FeatureError::Sketch`] with [`SketchError::WrongEntityKind`] for an object that has no curve (a point, an entity
    /// of a Surface Sketch whose image runs across Edges); the errors of the image of an entity ([`State::curve_of`]).
    ///
    /// # Cost
    /// A clone of a shared curve per hit.
    pub fn boundary_curves(&self, hits: &[Located]) -> Result<Vec<BoundaryCurve>, FeatureError> {
        hits.iter()
            .map(|&hit| {
                let source = self.name_of(hit);
                let (curve, t0, t1) = self
                    .curve_of(hit)?
                    .ok_or_else(|| FeatureError::Sketch(SketchError::WrongEntityKind(source.clone())))?;
                let tol = match hit {
                    Located::Edge(edge) | Located::EdgePiece(edge, _) => self.world().edge(edge).largest_tolerance(),
                    _ => LINEAR_RESOLUTION,
                };
                Ok(BoundaryCurve {
                    curve,
                    t0,
                    t1,
                    tol,
                    source,
                })
            })
            .collect()
    }

    /// The chains the curves of `hits` join into ([`BoundaryCurve::chains`]).
    ///
    /// # Errors
    /// [`SubdFailure::NotAChain`] with the curves at a point where more than two meet; those of
    /// [`State::boundary_curves`].
    ///
    /// # Cost
    /// O(n²) comparisons of points for n curves.
    pub fn curve_chains(&self, hits: &[Located]) -> Result<Vec<BoundaryChain>, FeatureError> {
        BoundaryCurve::chains(&self.boundary_curves(hits)?)
            .map_err(|branch| FeatureError::Subd(SubdFailure::NotAChain { curves: branch.0 }))
    }

    /// The one chain the curves of `hits` join into, for a tool that takes a path, a rail or a target.
    ///
    /// # Errors
    /// [`SubdFailure::NotOneChain`] with the first curve of each chain if the curves make none or several; those of
    /// [`State::curve_chains`].
    pub fn curve_chain(&self, hits: &[Located]) -> Result<BoundaryChain, FeatureError> {
        let mut chains = self.curve_chains(hits)?;
        if chains.len() == 1 {
            return Ok(chains.remove(0));
        }
        Err(FeatureError::Subd(SubdFailure::NotOneChain {
            chains: chains.into_iter().map(|c| c.sources[0].clone()).collect(),
        }))
    }

    /// The Faces `hits` as the sources of the tool From Faces: the Surface, the facing and the four sides of each.
    ///
    /// # Parameters
    /// - `hits`: Faces of this state.
    ///
    /// # Preconditions
    /// Every hit is a Face of this state.
    ///
    /// # Returns
    /// A source per Face, in the order of `hits`; a Face that has not four sides (see the module) has no sides, and the
    /// tool refuses it.
    ///
    /// # Cost
    /// A joint per vertex of the outer Loop, a clone of every curve in the parameter plane.
    pub fn face_sources(&self, hits: &[Located]) -> Vec<FaceSource> {
        hits.iter()
            .map(|&hit| {
                let Located::Face(id) = hit else {
                    panic!("a reference to a Face resolves to Faces, got {hit:?}");
                };
                let face = self.world().face(id);
                FaceSource {
                    surface: face.surface().clone(),
                    sides: face_sides(face),
                    reversed: face.facing() == Facing::Inward,
                }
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

/// The four sides of a Face (see the module): empty for a Face that has none.
fn face_sides(face: FaceRef<'_>) -> Vec<Vec<SidePiece>> {
    let loops: Vec<_> = face.loops().collect();
    match loops[..] {
        [outer] => corner_sides(outer.lanes().collect()),
        [first, second] => ring_sides(face, first.lanes().collect(), second.lanes().collect()),
        _ => Vec::new(),
    }
}

/// The side piece of a Lane: its curve in the parameter plane over the range of its Edge, run as the Lane runs.
fn lane_piece(lane: LaneRef<'_>) -> SidePiece {
    let edge = lane.edge();
    SidePiece {
        curve: lane.pcurve().clone(),
        t0: edge.t0(),
        t1: edge.t1(),
        reversed: lane.direction() == Direction::Against,
    }
}

/// The sides of a Loop cut at its four corners: empty for a Loop with another number of corners.
fn corner_sides(lanes: Vec<LaneRef<'_>>) -> Vec<Vec<SidePiece>> {
    let count = lanes.len();
    // The lane k ends a side where the next lane does not continue it tangentially.
    let corners: Vec<usize> = (0..count)
        .filter(|&k| {
            let (arriving, leaving) = (lanes[k], lanes[(k + 1) % count]);
            arriving.end_vertex().is_some_and(|vertex| {
                vertex.joint(
                    (arriving.edge(), arriving.direction()),
                    (leaving.edge(), leaving.direction()),
                ) != JointKind::Tangent
            })
        })
        .collect();
    if corners.len() != FROM_FACES_SIDES {
        return Vec::new();
    }
    (0..FROM_FACES_SIDES)
        .map(|side| {
            let from = corners[side] + 1;
            let length = (corners[(side + 1) % FROM_FACES_SIDES] + count - corners[side]) % count;
            (from..from + length).map(|k| lane_piece(lanes[k % count])).collect()
        })
        .collect()
}

/// The sides of a Face bounded by two rings: empty unless each Loop is one Lane and the segments between the ends of the
/// two Lanes in the parameter plane have an extent in space.
fn ring_sides(face: FaceRef<'_>, first: Vec<LaneRef<'_>>, second: Vec<LaneRef<'_>>) -> Vec<Vec<SidePiece>> {
    let (&[a], &[b]) = (&first[..], &second[..]) else {
        return Vec::new();
    };
    let surface = face.surface();
    let seam = |from: Vec2, to: Vec2| -> Option<Vec<SidePiece>> {
        let length = (to - from).length();
        if surface
            .eval(from.x, from.y)
            .coincides(surface.eval(to.x, to.y), LINEAR_RESOLUTION)
        {
            return None;
        }
        Some(vec![SidePiece {
            curve: PCurve::Line2(Line2::new(from, (to - from) * (1.0 / length))),
            t0: 0.0,
            t1: length,
            reversed: false,
        }])
    };
    match (seam(a.end_uv(), b.start_uv()), seam(b.end_uv(), a.start_uv())) {
        (Some(up), Some(down)) => vec![vec![lane_piece(a)], up, vec![lane_piece(b)], down],
        _ => Vec::new(),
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
