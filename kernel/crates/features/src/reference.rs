//! References: how a feature points at an object of the state before it, so that the pointer outlives changes of the
//! model. A reference stores the name the object had when the reference was made; resolving it compares that name
//! with the names of the objects of today that share a root with it.
//!
//! The data of a reference ([`Reference`], [`EntityKind`]) lie in the naming, so that a sketch can hold references
//! in its derivations; making, resolving and refreshing them against a state is the extension [`FeaturesReference`].

use pm_naming::{EntityKind, Name, Reference, Relation};
use pm_sketch::{EntityId, SketchPointId};
use pm_topology::{BodyId, EdgeId, FaceId, VertexId};

use crate::state::State;

/// An object of a state, by its ID. Internal to the kernel, for the index, resolving and distinguishing; to the
/// outside objects are names.
///
/// # Cost
/// 12 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Located {
    /// A body; IDs are unique in the world of the state, so bodies need no index.
    Body(BodyId),
    /// A face.
    Face(FaceId),
    /// An edge.
    Edge(EdgeId),
    /// A vertex.
    Vertex(VertexId),
    /// A sketch, by its index in the sketches of the state.
    Sketch(u32),
    /// An entity of the sketch with this index.
    SketchEntity(u32, EntityId),
    /// A point of the sketch with this index.
    SketchPoint(u32, SketchPointId),
    /// A region: the index of the sketch, the index of the region in its entry.
    Region(u32, u32),
    /// A piece of a curve of a sketch: the index of the sketch, the index of the piece in its entry.
    SketchPiece(u32, u32),
    /// A piece of an edge: the edge, the index of the piece along it ([`State::edge_pieces`]).
    EdgePiece(EdgeId, u32),
    /// A construction plane, by its index in the planes of the state.
    Plane(u32),
    /// A construction point, by its index in the points of the state.
    Point(u32),
    /// A construction curve, by its index in the curves of the state.
    Curve(u32),
    /// A point of a construction curve: the index of the curve, the index of the point along it
    /// ([`crate::CurveEntry::point_names`]).
    CurvePoint(u32, u32),
}

impl Located {
    /// The index of the sketch the object belongs to: of a sketch itself, of an entity, a point, a region or a piece
    /// of one; none for any other object.
    pub fn sketch(self) -> Option<u32> {
        match self {
            Located::Sketch(s)
            | Located::SketchEntity(s, _)
            | Located::SketchPoint(s, _)
            | Located::Region(s, _)
            | Located::SketchPiece(s, _) => Some(s),
            Located::Body(_)
            | Located::Face(_)
            | Located::Edge(_)
            | Located::Vertex(_)
            | Located::EdgePiece(..)
            | Located::Plane(_)
            | Located::Point(_)
            | Located::Curve(_)
            | Located::CurvePoint(..) => None,
        }
    }

    /// The kind of the object.
    pub fn kind(self) -> EntityKind {
        match self {
            Located::Body(_) => EntityKind::Body,
            Located::Face(_) => EntityKind::Face,
            Located::Edge(_) => EntityKind::Edge,
            Located::Vertex(_) => EntityKind::Vertex,
            Located::Sketch(_) => EntityKind::Sketch,
            Located::SketchEntity(..) => EntityKind::SketchEntity,
            Located::SketchPoint(..) => EntityKind::SketchPoint,
            Located::Region(..) => EntityKind::Region,
            Located::SketchPiece(..) => EntityKind::SketchPiece,
            Located::EdgePiece(..) => EntityKind::EdgePiece,
            Located::Plane(_) => EntityKind::Plane,
            Located::Point(_) => EntityKind::Point,
            Located::Curve(_) => EntityKind::Curve,
            Located::CurvePoint(..) => EntityKind::CurvePoint,
        }
    }
}

/// How many objects a feature needs from a reference.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Need {
    /// Exactly one object. Several hits are allowed if they have the same geometry ([`State::same_geometry`]), e.g.
    /// the pieces of a split face, which share their surface.
    One,
    /// At least one object.
    Many,
}

/// What a reference corresponds to in a state.
///
/// Invariant: `hits` and `relations` have the same length, at least 1; the hits are sorted by the order of their
/// names, and no relation is `Unclear` or `Disjoint`. Established by [`Reference::resolve`].
#[derive(Clone, Debug, PartialEq)]
pub struct Resolution {
    /// The objects hit, sorted by the order of their names (not by IDs, which change with every regeneration).
    pub hits: Vec<Located>,
    /// The relation of every hit to the referenced object.
    pub relations: Vec<Relation>,
    /// At least one link was assigned by matching, not by equal trusted keys. The application can show that.
    pub matched: bool,
}

/// Why a reference cannot be made or resolved.
#[derive(Clone, Debug, PartialEq)]
pub enum ReferenceError {
    /// Only when making a reference: the name of the object contains an ambiguous key, so it could not be found
    /// again reliably.
    Ambiguous,
    /// The reference has another kind than the feature needs at this place.
    WrongKind,
    /// No object corresponds to the reference (when making one: no object has this name).
    Lost,
    /// The reference is to a region of a spatial sketch whose bounding entities are all there, but lie in no plane any
    /// more, so that they bound no region.
    NotFlat {
        /// How far they leave the plane they come nearest to, in mm.
        deviation: f64,
    },
    /// At least one object cannot be assigned reliably. All hits and all unclear candidates, by name.
    Unclear(Vec<Name>),
    /// One object was needed, but the hits have different geometry. The hits, by name.
    NotSingle(Vec<Name>),
}

/// The extension of the features on [`Reference`]: making a reference from a state, resolving it and refreshing it.
pub trait FeaturesReference {
    /// The reference to the object that carries the name `name` in `state`, of the kind of that object. It keeps the
    /// name as the object carries it in `state`, not `name` itself: an equal name may come from another state (e.g. a
    /// view sent before a sketch gained regions), and its split groups, which do not belong to the identity of a name
    /// but are the evidence for matching, would then describe the objects of that state instead of this one.
    ///
    /// # Errors
    /// [`ReferenceError::Lost`] if no object carries the name; [`ReferenceError::Ambiguous`] if the name contains an
    /// ambiguous key somewhere, so that the object could not be found again reliably.
    ///
    /// # Cost
    /// One lookup in the index, or a pass over the bodies or the sketch named in the name.
    fn new(state: &State, name: Name) -> Result<Self, ReferenceError>
    where
        Self: Sized;

    /// The objects of `state` that correspond to the reference: every candidate that shares a root with the name is
    /// related to it. A candidate that cannot be assigned reliably fails the whole resolution, because otherwise it
    /// would stay open whether the result is complete. If the referenced object itself is among the hits (`Same`, with
    /// exactly the name), same-named newcomers (twins) are no pieces of it and are dropped, those that matching relates
    /// `Same` to it or that cannot be assigned reliably as well: the object is there as it was, so nothing else is a
    /// piece of it (e.g. a region of a sketch that gained regions after the reference was made, which the location
    /// alone cannot tell from it). Without the object itself, every `Same` hit stays. Found by one lookup and the same
    /// without matching, the object itself is the result without relating the other candidates.
    ///
    /// # Errors
    /// [`ReferenceError::Unclear`] with all hits and unclear candidates; [`ReferenceError::Lost`] without a hit,
    /// [`ReferenceError::NotFlat`] where that is because the contour of a region left its plane;
    /// [`ReferenceError::NotSingle`] for [`Need::One`] with hits of different geometry.
    ///
    /// # Cost
    /// One lookup of the name; where it does not find the object itself, one lookup per root of the name plus one
    /// relation per candidate.
    fn resolve(&self, state: &State, need: Need) -> Result<Resolution, ReferenceError>;

    /// The refreshed reference after a successful regeneration: the current name of the object, if the resolution has
    /// exactly one hit with `Same`, its name has the links of the stored one ([`Name::has_links_of`]) and is not the
    /// same node. Otherwise empty, in particular for `Inside`, `Contains` and `Overlaps`.
    ///
    /// Refreshing keeps the evidence for matching (neighbourhood and location) that the name holds close to the model
    /// over many small changes in a row. A reference to a piece that hits the whole after the split disappeared
    /// (`Contains`) stays a reference to the piece, so that it hits that piece again when the split comes back.
    ///
    /// # Preconditions
    /// `resolution` comes from resolving this reference in `state`.
    fn refreshed(&self, state: &State, resolution: &Resolution) -> Option<Reference>;
}

impl FeaturesReference for Reference {
    fn new(state: &State, name: Name) -> Result<Reference, ReferenceError> {
        let object = state.locate(&name).ok_or(ReferenceError::Lost)?;
        if name.is_ambiguous() {
            return Err(ReferenceError::Ambiguous);
        }
        let stored = if name.subd_seed().is_some() {
            name
        } else {
            state.name_of(object)
        };
        Ok(Reference::restore(object.kind(), stored))
    }

    fn resolve(&self, state: &State, need: Need) -> Result<Resolution, ReferenceError> {
        if let Some(seed) = self.name().subd_seed() {
            if self.kind() != EntityKind::Face || seed.subd_seed().is_some() {
                return Err(ReferenceError::WrongKind);
            }
            let seed = Reference::restore(EntityKind::Face, seed.clone()).resolve(state, Need::Many)?;
            let mut charts = std::collections::BTreeMap::new();
            for object in seed.hits {
                let Located::Face(id) = object else {
                    unreachable!("only Faces resolve a Face reference");
                };
                let face = state.world().face(id);
                if !matches!(face.surface(), pm_geometry::Surface::Subd(_)) {
                    return Err(ReferenceError::Lost);
                }
                if !charts.contains_key(face.name()) {
                    charts.extend(
                        face.model_face()
                            .charts()
                            .map(|chart| (chart.name(), Located::Face(chart.id()))),
                    );
                }
            }
            if need == Need::One && charts.len() > 1 {
                return Err(ReferenceError::NotSingle(charts.keys().copied().cloned().collect()));
            }
            return Ok(Resolution {
                matched: seed.matched,
                relations: vec![Relation::Inside; charts.len()],
                hits: charts.into_values().collect(),
            });
        }
        // The object that carries exactly the name and is the same without matching is the object itself; every other
        // candidate would be dropped below. Found by one lookup, it spares relating the name to all of them (the
        // regions of a sketch with thousands of holes all share one root).
        if let Some(object) = state.locate_of_kind(self.name(), self.kind()) {
            let related = self.name().relate(&state.name_of(object), state);
            if related.relation == Relation::Same && !related.matched {
                return Ok(Resolution {
                    relations: vec![Relation::Same],
                    hits: vec![object],
                    matched: false,
                });
            }
        }
        let mut hits: Vec<(Name, Located, Relation)> = Vec::new();
        let mut unclear: Vec<Name> = Vec::new();
        let mut matched = false;
        // A name says which features cut the piece it names; where others cut the curve as well by now, the pieces in
        // the range of that piece are what is left of it, whatever their names have in common with its name.
        let candidates = match state.pieces_within(self.name(), self.kind()) {
            Some(pieces) => {
                hits.extend(pieces.into_iter().map(|p| (state.name_of(p), p, Relation::Inside)));
                Vec::new()
            }
            None => state.candidates(self.name(), self.kind()),
        };
        for candidate in candidates {
            let name = state.name_of(candidate);
            let related = self.name().relate(&name, state);
            match related.relation {
                Relation::Disjoint => {}
                Relation::Unclear => unclear.push(name),
                relation => {
                    matched |= related.matched;
                    hits.push((name, candidate, relation));
                }
            }
        }
        if let Some(own) = hits
            .iter()
            .position(|(n, _, r)| *r == Relation::Same && n == self.name())
        {
            // The object itself: newcomers that matching relates to it as well are no pieces of it.
            let own = hits.swap_remove(own);
            hits = vec![own];
            unclear.clear();
        } else if hits.iter().any(|(_, _, r)| *r == Relation::Same) {
            hits.retain(|(_, _, r)| *r == Relation::Same);
            unclear.clear();
        }
        if !unclear.is_empty() {
            let mut candidates: Vec<Name> = hits.into_iter().map(|(n, _, _)| n).chain(unclear).collect();
            candidates.sort();
            return Err(ReferenceError::Unclear(candidates));
        }
        if hits.is_empty() {
            return Err(match state.off_plane(self.name()) {
                Some(deviation) => ReferenceError::NotFlat { deviation },
                None => ReferenceError::Lost,
            });
        }
        hits.sort_by(|a, b| a.0.cmp(&b.0));
        let located: Vec<Located> = hits.iter().map(|(_, l, _)| *l).collect();
        if need == Need::One && located.len() > 1 && !state.same_geometry(&located) {
            return Err(ReferenceError::NotSingle(hits.into_iter().map(|(n, _, _)| n).collect()));
        }
        Ok(Resolution {
            relations: hits.iter().map(|(_, _, r)| *r).collect(),
            hits: located,
            matched,
        })
    }

    fn refreshed(&self, state: &State, resolution: &Resolution) -> Option<Reference> {
        if resolution.hits.len() != 1 || resolution.relations[0] != Relation::Same {
            return None;
        }
        let current = state.name_of(resolution.hits[0]);
        if current.same_node(self.name()) {
            return None;
        }
        self.name()
            .has_links_of(&current)
            .then(|| Reference::restore(self.kind(), current))
    }
}
