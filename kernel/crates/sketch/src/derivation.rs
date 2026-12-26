//! Derivations: geometry a sketch takes from outside itself, from edges, vertices and faces of the model or from the
//! entities and points of other sketches.
//!
//! A derivation stores what it is (its kind, e.g. a projection) and references to its sources, and it owns the points
//! and entities it yields in the plane of the sketch. Those are objects of the sketch like any other: constraints and
//! dimensions refer to them, entities of the user share their points, and those that are not construction geometry
//! bound regions. They are fixed: the solver holds every point of a derivation where the derivation puts it, and the
//! radius of every circle, as it holds the origin. A constraint that contradicts the model is thereby the constraint
//! of the user the solver reports.
//!
//! The sketch knows neither the model nor how a source is resolved. Whoever does (the sketch feature at every
//! regeneration, the session when the user adds a derivation) computes what the derivation yields as [`Derived`] and
//! hands it to the sketch: [`SketchEdit::AddDerivation`](crate::SketchEdit::AddDerivation) for a new derivation,
//! [`Sketch::with_derived`] to bring every derivation up to date before a solve.
//!
//! **Held.** A derivation is held ([`Derivation::held`]) where a copy of the sketch could not take its sources over,
//! where the user broke its link, and where its sources lie outside the part of the sketch: it has no sources and
//! yields, at every regeneration, what it yielded when it was held, where it lay then. Its points and entities stay
//! fixed for the solver, as those of every derivation, so the constraints on them hold as before. The sketch cannot
//! bring it back to the model; who knows its sources can ([`Sketch::following`]). It can be removed as every
//! derivation.
//!
//! **Of the sketch itself.** An offset may take entities of its own sketch instead of objects outside
//! ([`Derivation::own`]). The sketch then computes what it yields on its own and holds it to its entities in every
//! solve ([`crate::own_offset`]). Such a derivation is none of the live ones, which someone else brings up to date.
//!
//! **Names.** A derivation is named after the sketch and its kind, e.g. Sketch 2 / Convert 1. What it yields is named
//! after the derivation, a role and its sources, `created(derivation, role, sources)`, e.g. the line projected from
//! an edge `Sketch 2 / Convert 1 · Projected(Edge(…))`, the end of that line after the vertex it was projected from.
//! The names depend on the sources, not on a counter, so the same source yields the same object at every
//! regeneration: an edge that is added to a face adds an entity, and the end points of two edges that meet at a
//! vertex are one point.
//!
//! **Taken over.** An entity of an offset that the user changes on its own is one of the user from then on, and the
//! derivation notes that it does not yield it any more ([`Derivation::released`], [`crate::released`]).

use std::cmp::Ordering;

use pm_geometry::CurveEval;
use pm_naming::{EntityKind, Evidence, FIRST_NUMBER, Key, Link, LinkKind, NO_RANK, Name, NameBody, Reference, Token};
use pm_numerics::{Vec3, compare_exact, same_parameter};

use crate::entity::EntityGeometry;
use crate::id::{DerivationId, EntityId, SketchPointId};
use crate::released::ReleasedEntity;
use crate::sketch::{Sketch, SketchSpace};

/// To which side an offset by a positive distance moves an open chain ([`Derived::offset`]); a negative distance moves
/// it to the other. A closed chain moves outward under both rules.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OffsetSides {
    /// Away from the first of the faces and regions the derivation takes that lies on one side of the chain; where none
    /// does, as [`OffsetSides::LeftOfOrder`]. The rule of every new offset.
    AwayFromAreas,
    /// To the left of its direction, which is that of its first entity in the order of the yield. That order follows
    /// the names of the edges, so a feature before the sketch can turn the side over. The rule of an offset in a file
    /// that does not name one.
    LeftOfOrder,
}

/// What a derivation does with its sources. Only the kinds that exist are present.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum DerivationKind {
    /// The orthogonal projection of the sources into the plane of the sketch (Convert Entities, and the reference
    /// geometry a constraint or a dimension on an object outside the sketch takes).
    Convert,
    /// The projection moved sideways by a distance (Offset Entities, see [`Derived::offset`]): positive outward of a
    /// closed chain and to the side `sides` says of an open one.
    ///
    /// Invariant: `distance` is finite and not zero. Established by whoever builds the variant; a distance from
    /// outside (a request, a file) goes through [`DerivationKind::offset`], which checks it.
    Offset {
        /// The distance with the side as its sign, finite and not zero.
        distance: f64,
        /// Where an open chain goes. A derivation keeps the rule it was made with ([`DerivationKind::in_place_of`]).
        sides: OffsetSides,
    },
    /// The points where the curves of the sources cross the plane of the sketch, e.g. where the path of a sweep
    /// pierces the plane of its profile.
    Intersection,
    /// The outline of curved faces seen along the normal of the sketch (Silhouette Entities), e.g. the sides of a
    /// shaft seen from the side, to dimension to.
    Silhouette,
    /// The planes of construction planes and planar faces as fixed planes of a spatial sketch, which points and lines
    /// are put on.
    Plane,
    /// The boundary of the Faces of a Surface Sketch, laid flat: the images of their Edges that join nothing, on the
    /// main turn, as fixed curves named after the Edges, with the points of their Vertices. It has no sources: the
    /// sketch makes it with itself ([`Sketch::new_on_faces`]) and never removes it, and the sketch feature yields it
    /// from the Faces of its placement.
    Boundary,
}

impl DerivationKind {
    /// The offset by `distance`, the side as its sign, with the rule `sides` for where an open chain goes: a new one
    /// moves it away from the areas taken ([`OffsetSides::AwayFromAreas`]).
    ///
    /// # Parameters
    /// - `distance`: how far, positive outward of a closed chain and to the side `sides` says of an open one.
    /// - `sides`: the rule for open chains.
    ///
    /// # Returns
    /// The kind; none if the distance is no distance of an offset.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_sketch::{DerivationKind, OffsetSides};
    ///
    /// let sides = OffsetSides::AwayFromAreas;
    /// assert_eq!(DerivationKind::offset(2.0, sides), Some(DerivationKind::Offset { distance: 2.0, sides }));
    /// assert_eq!(DerivationKind::offset(0.0, sides), None);
    /// ```
    ///
    /// # Errors
    /// None if `distance` is zero or not finite: an offset by zero is the projection, and an infinite distance has no
    /// curve.
    pub fn offset(distance: f64, sides: OffsetSides) -> Option<DerivationKind> {
        (distance.is_finite()
            && compare_exact(
                distance,
                0.0,
                "a distance as the user gives it, checked against the rule of the parameter: an offset by 0 is the \
                 projection",
            ) != Ordering::Equal)
            .then_some(DerivationKind::Offset { distance, sides })
    }

    /// This kind as it takes the place of `had` in a derivation: an offset with the rule for its sides `had` has, so
    /// that a new distance never turns a chain over; every other kind as it is.
    ///
    /// # Parameters
    /// - `had`: what the derivation did so far.
    ///
    /// # Returns
    /// What it does from now on.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_sketch::{DerivationKind, OffsetSides};
    ///
    /// let had = DerivationKind::Offset { distance: 2.0, sides: OffsetSides::LeftOfOrder };
    /// let wider = DerivationKind::offset(3.0, OffsetSides::AwayFromAreas).expect("a distance").in_place_of(had);
    /// assert_eq!(wider, DerivationKind::Offset { distance: 3.0, sides: OffsetSides::LeftOfOrder });
    /// assert_eq!(DerivationKind::Convert.in_place_of(DerivationKind::Convert), DerivationKind::Convert);
    /// ```
    pub fn in_place_of(self, had: DerivationKind) -> DerivationKind {
        match (self, had) {
            (DerivationKind::Offset { distance, .. }, DerivationKind::Offset { sides, .. }) => {
                DerivationKind::Offset { distance, sides }
            }
            _ => self,
        }
    }

    /// The token of the kind, which names a derivation (Sketch 2 / Convert 1).
    pub fn token(self) -> Token {
        match self {
            DerivationKind::Convert => Token::Convert,
            DerivationKind::Offset { .. } => Token::Offset,
            DerivationKind::Intersection => Token::Intersection,
            DerivationKind::Silhouette => Token::Silhouette,
            DerivationKind::Plane => Token::TakenPlane,
            DerivationKind::Boundary => Token::Boundary,
        }
    }

    /// The only kind of sketch the kind exists in, none for both: an offset, an intersection and a silhouette project
    /// into the plane of a planar sketch, and the boundary lies in the flat of a Surface Sketch, which is planar; a
    /// plane is taken into a spatial sketch (a planar one has its own); Convert takes geometry into both.
    pub fn space(self) -> Option<SketchSpace> {
        match self {
            DerivationKind::Convert => None,
            DerivationKind::Offset { .. }
            | DerivationKind::Intersection
            | DerivationKind::Silhouette
            | DerivationKind::Boundary => Some(SketchSpace::Planar),
            DerivationKind::Plane => Some(SketchSpace::Spatial),
        }
    }

    /// Whether what the kind yields is the image of its source, of which a sketch has one whichever derivation takes
    /// it: every kind but an offset, whose curves are geometry of its own.
    pub(crate) fn shares(self) -> bool {
        match self {
            DerivationKind::Convert
            | DerivationKind::Intersection
            | DerivationKind::Silhouette
            | DerivationKind::Plane
            | DerivationKind::Boundary => true,
            DerivationKind::Offset { .. } => false,
        }
    }

    /// True if the kind takes geometry from objects of this kind: a projection from faces (their edges), edges,
    /// vertices, regions of other sketches (their edges), the entities and points of other sketches, and construction
    /// curves and their points; an intersection from the curves among them (faces, edges, regions, entities,
    /// construction curves); an offset from the curves of the model and of sketches (faces, edges, regions, entities);
    /// a silhouette from faces; a plane from faces and construction planes; the boundary from nothing, as it has no
    /// sources.
    pub fn accepts(self, kind: EntityKind) -> bool {
        match self {
            DerivationKind::Convert => matches!(
                kind,
                EntityKind::Face
                    | EntityKind::Edge
                    | EntityKind::Vertex
                    | EntityKind::SketchEntity
                    | EntityKind::SketchPoint
                    | EntityKind::Region
                    | EntityKind::Curve
                    | EntityKind::CurvePoint
            ),
            DerivationKind::Intersection => matches!(
                kind,
                EntityKind::Face | EntityKind::Edge | EntityKind::SketchEntity | EntityKind::Region | EntityKind::Curve
            ),
            DerivationKind::Offset { .. } => matches!(
                kind,
                EntityKind::Face | EntityKind::Edge | EntityKind::SketchEntity | EntityKind::Region
            ),
            DerivationKind::Silhouette => kind == EntityKind::Face,
            DerivationKind::Plane => matches!(kind, EntityKind::Face | EntityKind::Plane),
            DerivationKind::Boundary => false,
        }
    }
}

/// An entity of the sketch that an offset takes, `E` how it is named.
#[derive(Clone, Debug, PartialEq)]
pub struct OffsetSource<E> {
    /// The entity.
    pub entity: E,
    /// Whether a positive distance moves it to the left of its direction, else to the right. Kept from when the offset
    /// was made, so that no change of the entities around it turns it over.
    pub is_left: bool,
}

impl<E> OffsetSource<E> {
    /// The same source with its entity named by `f`.
    ///
    /// # Examples
    /// ```
    /// use pm_sketch::OffsetSource;
    ///
    /// let source = OffsetSource { entity: 1, is_left: true };
    /// assert_eq!(source.map(|e| e + 1), OffsetSource { entity: 2, is_left: true });
    /// ```
    pub fn map<F>(&self, f: impl FnOnce(&E) -> F) -> OffsetSource<F> {
        OffsetSource {
            entity: f(&self.entity),
            is_left: self.is_left,
        }
    }
}

/// A derivation of a sketch.
///
/// Invariant: every point and entity that belongs to this derivation was yielded by it, and is named by the derivation
/// that took it first ([`Derivation::yielded_name`]), also after that one was removed; only an offset has released
/// entities; a held derivation has no sources and is no boundary, every other one has at least one source, the
/// boundary none; sources are objects outside the sketch or entities of it, never both, and entities only for an
/// offset, whose rule for the sides is [`OffsetSides::LeftOfOrder`], by which the side of each was found; an object
/// belongs to held derivations or to others, never to both. Established by the editing methods of the sketch, by
/// [`Sketch::with_derived`], [`Sketch::held_where`] and [`Sketch::following`], and by [`Sketch::from_content`], which
/// checks all but the last.
///
/// # Cost
/// About 60 bytes inline, a reference per source on the heap.
#[derive(Clone, Debug, PartialEq)]
pub struct Derivation {
    /// Sketch 2 / Convert 1, given when the derivation is added.
    pub name: Name,
    /// What the derivation does.
    pub kind: DerivationKind,
    /// The objects outside the sketch it takes geometry from: at least one, none for the boundary, for a held
    /// derivation and for one of entities of the sketch.
    pub sources: Vec<Reference>,
    /// The entities of this sketch it offsets, in the order they were taken; none where it takes objects outside.
    pub own: Vec<OffsetSource<EntityId>>,
    /// Whether its entities are construction geometry: reference geometry for constraints and dimensions, part of no
    /// region.
    pub construction: bool,
    /// Whether the derivation is held (module doc): it has no sources and keeps what it yields, fixed, as it was when
    /// it was held.
    pub held: bool,
    /// The entities of an offset that the user took over ([`crate::released`]): the derivation yields them no more.
    /// Empty for every other kind.
    pub released: Vec<ReleasedEntity>,
}

impl Derivation {
    /// The name of what the derivation yields under `key`: `created(derivation, role, sources)`, for a ranked key
    /// with a link `Twin` in the sketch whose key stores the rank, as the naming tells same-named objects apart.
    pub fn yielded_name(&self, key: &DerivedKey) -> Name {
        self.name_of(key.role, &key.sources, key.rank)
    }

    /// The names under which what the derivation yields under `key` may exist: [`Derivation::yielded_name`] first, then
    /// the name after every further source of `key` ([`DerivedKey::also`]) in its order. Whoever brings the objects of
    /// the derivation up to date finds an object under the first of them that exists, so that an object yielded from a
    /// piece several sources share keeps its name whichever of them comes first.
    ///
    /// # Cost
    /// One name per alternative, built as it is asked for.
    pub fn yielded_names<'a>(&'a self, key: &'a DerivedKey) -> impl Iterator<Item = Name> + 'a {
        std::iter::once(self.yielded_name(key)).chain(
            key.also
                .iter()
                .map(|alias| self.name_of(key.role, &alias.sources, alias.rank)),
        )
    }

    /// `created(derivation, role, sources)` with the rank ([`ranked_name`]).
    fn name_of(&self, role: Token, sources: &[Name], rank: u32) -> Name {
        let NameBody::Numbered {
            owner: Some(sketch), ..
        } = self.name.body()
        else {
            panic!("a derivation is named after its sketch, got {}", self.name.to_text());
        };
        let stem = Name::created(self.name.clone(), role, sources.to_vec());
        ranked_name(stem, sketch, rank)
    }
}

/// The name of an object of a derivation in the sketch `sketch`: `stem` for [`NO_RANK`], for every other rank with a
/// link `Twin` that stores it.
pub(crate) fn ranked_name(stem: Name, sketch: &Name, rank: u32) -> Name {
    if rank == NO_RANK {
        return stem;
    }
    let key = Key {
        evidence: Evidence::Stored(vec![rank]),
        rank,
        ambiguous: false,
    };
    Name::linked(stem, Link::new(LinkKind::Twin, sketch.clone(), key, None))
}

/// What tells an object a derivation yields from the others it yields: its role and the names of its sources, e.g.
/// `Projected` and the edge a line was projected from, `Center` and the edge of an arc; and where one source yields
/// several objects in one role (the two points where a circle crosses a plane), their rank in the order along the
/// source. Where the object comes from a piece that several sources share (a stretch two entities of a sketch share),
/// it is named after the first of them and keeps the others with their ranks in `also`.
///
/// Invariant: every rank is [`NO_RANK`] or at least [`FIRST_NUMBER`]. Established by the constructors.
///
/// # Cost
/// 56 bytes and the list of sources; no allocation for `also` where the object has one source.
#[derive(Clone, Debug, PartialEq)]
pub struct DerivedKey {
    /// The role, e.g. `Projected`, `Center` or `Mid`.
    pub role: Token,
    /// The names of the sources in the model.
    pub sources: Vec<Name>,
    /// [`NO_RANK`] for the only object of its role and sources, otherwise its rank from [`FIRST_NUMBER`] on.
    pub rank: u32,
    /// The further sources of the same object with its rank among their objects, in their order: the object may
    /// exist under the name after any of them ([`Derivation::yielded_names`]). Empty for an object of one source.
    pub also: Vec<DerivedAlias>,
}

/// Further sources of an object a derivation yields, with the rank of the object among theirs
/// ([`DerivedKey::also`]).
///
/// Invariant: `rank` is [`NO_RANK`] or at least [`FIRST_NUMBER`]. Established by whoever builds it.
#[derive(Clone, Debug, PartialEq)]
pub struct DerivedAlias {
    /// The names of the sources in the model.
    pub sources: Vec<Name>,
    /// [`NO_RANK`] for the only object of its role from these sources, otherwise its rank from [`FIRST_NUMBER`] on.
    pub rank: u32,
}

impl DerivedKey {
    /// The key of the only object in `role` from `sources`.
    pub fn new(role: Token, sources: Vec<Name>) -> DerivedKey {
        DerivedKey {
            role,
            sources,
            rank: NO_RANK,
            also: Vec::new(),
        }
    }

    /// The key of the object of rank `rank` (from [`FIRST_NUMBER`] on) among several in `role` from `sources`.
    ///
    /// # Preconditions
    /// `rank` is at least [`FIRST_NUMBER`].
    pub fn ranked(role: Token, sources: Vec<Name>, rank: u32) -> DerivedKey {
        assert!(rank >= FIRST_NUMBER, "a rank counts from the first number, got {rank}");
        DerivedKey {
            role,
            sources,
            rank,
            also: Vec::new(),
        }
    }

    /// The key of the object in `role` from `sources` with the rank `rank`: [`NO_RANK`] for the only one
    /// ([`DerivedKey::new`]), otherwise from [`FIRST_NUMBER`] on ([`DerivedKey::ranked`]).
    ///
    /// # Parameters
    /// - `role`: what the object is of its sources.
    /// - `sources`: the objects outside the sketch it is taken from.
    /// - `rank`: its rank among the objects of the same role from the same sources.
    ///
    /// # Examples
    /// ```
    /// use pm_naming::{NO_RANK, Name, Token};
    /// use pm_sketch::DerivedKey;
    ///
    /// let edge = vec![Name::numbered(None, Token::Import, 1)];
    /// let only = DerivedKey::of_rank(Token::Pierce, edge.clone(), NO_RANK);
    /// assert_eq!(only, DerivedKey::new(Token::Pierce, edge.clone()));
    /// let second = DerivedKey::of_rank(Token::Pierce, edge.clone(), 2);
    /// assert_eq!(second, DerivedKey::ranked(Token::Pierce, edge, 2));
    /// ```
    pub fn of_rank(role: Token, sources: Vec<Name>, rank: u32) -> DerivedKey {
        match rank {
            NO_RANK => DerivedKey::new(role, sources),
            rank => DerivedKey::ranked(role, sources, rank),
        }
    }

    /// This key with the further sources `also` of the same object ([`DerivedKey::also`]).
    ///
    /// # Preconditions
    /// Every rank of `also` is [`NO_RANK`] or at least [`FIRST_NUMBER`].
    pub fn with_also(self, also: Vec<DerivedAlias>) -> DerivedKey {
        assert!(
            also.iter().all(|a| a.rank == NO_RANK || a.rank >= FIRST_NUMBER),
            "a rank counts from the first number"
        );
        DerivedKey { also, ..self }
    }

    /// Whether the object may go by a name of the role `role` from `sources`, whatever its rank: after its own sources
    /// or further ones.
    pub(crate) fn is_of(&self, role: Token, sources: &[Name]) -> bool {
        self.sources_of(role, sources).is_some()
    }

    /// The sources equal to `sources` that the object may go by in the role `role` ([`DerivedKey::is_of`]), as this key
    /// has them: with the evidence of the state it was yielded from ([`Name::tells_the_same_as`]).
    pub(crate) fn sources_of(&self, role: Token, sources: &[Name]) -> Option<&[Name]> {
        let mut own = std::iter::once(&self.sources).chain(self.also.iter().map(|alias| &alias.sources));
        let equal = own.find(|own| *own == sources).map(Vec::as_slice);
        equal.filter(|_| self.role == role)
    }

    /// The key of the object in the role `role` from the same sources with the same ranks: e.g. the centre of the arc
    /// keyed by this key.
    pub fn in_role(&self, role: Token) -> DerivedKey {
        DerivedKey { role, ..self.clone() }
    }

    /// Whether the object has a rank among the objects of its role under any of its names: from its sources or from
    /// further ones.
    pub fn is_ranked(&self) -> bool {
        self.rank != NO_RANK || self.also.iter().any(|alias| alias.rank != NO_RANK)
    }

    /// Names the sources, the further ones as well, as `name` names them.
    fn name_sources(&mut self, name: &impl Fn(&Name) -> Name) {
        let further = self.also.iter_mut().map(|alias| &mut alias.sources);
        for source in std::iter::once(&mut self.sources).chain(further).flatten() {
            *source = name(source);
        }
    }

    /// The key of the part of rank `rank` in the role `role` of the object this key names, under each of its names:
    /// the same sources and further sources, each with the rank `rank` in place of its own; e.g. one of the arcs the
    /// image of a curve splits into.
    ///
    /// # Preconditions
    /// `rank` is at least [`FIRST_NUMBER`].
    pub fn part(&self, role: Token, rank: u32) -> DerivedKey {
        let also = self.also.iter().map(|alias| DerivedAlias {
            sources: alias.sources.clone(),
            rank,
        });
        DerivedKey::ranked(role, self.sources.clone(), rank).with_also(also.collect())
    }
}

/// A point a derivation yields, at its place in the coordinates of the sketch (z discarded).
#[derive(Clone, Debug, PartialEq)]
pub struct DerivedPoint {
    /// What tells it from the other points of the derivation.
    pub key: DerivedKey,
    /// Where it lies.
    pub position: Vec3,
}

/// An entity a derivation yields, on points of the same [`Derived`] by their index.
#[derive(Clone, Debug, PartialEq)]
pub struct DerivedEntity {
    /// What tells it from the other entities of the derivation.
    pub key: DerivedKey,
    /// The kind, on the indices of its points in [`Derived::points`]; the radius of a circle is its own.
    pub geometry: EntityGeometry<usize>,
}

/// Everything a derivation yields in the plane or the space of the sketch, computed by whoever resolves its sources.
///
/// Invariants (preconditions of the methods that take it): the keys of the points are unique, and those of the
/// entities, and no name of the key of a point is a name of the key of another point ([`Derivation::yielded_names`]),
/// and likewise for the entities; every index of an entity and of `double` is below the number of points; positions and
/// radii are finite; in a planar yield every point lies in z = 0 ([`Derived::point`] puts it there); the wholes are for
/// the same space.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Derived {
    /// The space of the sketch it is yielded for: planar by default.
    pub space: SketchSpace,
    /// The points, in a fixed order (that of the names of their sources), which is the order the solver sees them in.
    pub points: Vec<DerivedPoint>,
    /// The entities, in a fixed order as well.
    pub entities: Vec<DerivedEntity>,
    /// The points, by their indices, in which two of one source and role fall together: where a curve touches the plane
    /// it otherwise crosses twice. Every point the sketch has of the source lies there, not only the one that goes on
    /// in it.
    pub double: Vec<usize>,
    /// The wholes of curves that are in several pieces now; none where nothing is in pieces.
    pub wholes: Option<Box<Wholes>>,
}

/// Curves that are in several pieces now as the wholes they were, each from its first piece to its last. They are not
/// yielded but offered: the sketch takes a whole where something uses the curve it has of the source
/// ([`Sketch::sources_in_use`]), and has only the pieces otherwise.
///
/// Invariant (a precondition of the methods that take a [`Derived`]): one list of pieces per entity, each of keys of
/// entities of the yield the wholes belong to; `derived` has no wholes of its own.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Wholes {
    /// The wholes as a derivation would yield them, keyed by the source as the sketch knows it, and ranked where the
    /// pieces lie on several curves; the points at their ends keyed as those of the pieces there.
    pub derived: Derived,
    /// Per entity of `derived` the keys of its pieces.
    pub pieces: Vec<Vec<DerivedKey>>,
}

impl Derived {
    /// An empty yield for a sketch of `space`.
    pub fn in_space(space: SketchSpace) -> Derived {
        Derived {
            space,
            ..Derived::default()
        }
    }

    /// The index of the point with this key, if it is yielded.
    ///
    /// # Cost
    /// O(points) to look for the key.
    pub(crate) fn point_with(&self, key: &DerivedKey) -> Option<usize> {
        self.points.iter().position(|p| p.key == *key)
    }

    /// The index of the point with this key, added at `position` (in a planar yield z discarded) if it is new.
    /// Whoever builds what a derivation yields adds its points through here, so that every key occurs once.
    ///
    /// # Cost
    /// O(points) to look for the key.
    pub fn point(&mut self, key: DerivedKey, position: Vec3) -> usize {
        if let Some(i) = self.point_with(&key) {
            return i;
        }
        let position = match self.space {
            SketchSpace::Planar => position.xy().with_z(0.0),
            SketchSpace::Spatial => position,
        };
        self.points.push(DerivedPoint { key, position });
        self.points.len() - 1
    }

    /// Adds an entity on points of this yield, once per key: an entity with a key already present is left out.
    ///
    /// # Preconditions
    /// Every index of `geometry` is below the number of points; a fixed curve without ends repeats with its range
    /// ([`crate::FixedCurveEntity`]).
    ///
    /// # Cost
    /// O(entities) to look for the key.
    pub fn entity(&mut self, key: DerivedKey, geometry: EntityGeometry<usize>) {
        assert!(
            geometry.points().iter().all(|&i| i < self.points.len()),
            "an entity of a yield lies on its points"
        );
        if let EntityGeometry::FixedCurve(f) = &geometry
            && f.ends.is_none()
        {
            let repeats = f
                .curve
                .period()
                .is_some_and(|period| same_parameter(period, f.t1 - f.t0));
            assert!(repeats, "a closed curve of a yield repeats with its range");
        }
        if self.entities.iter().all(|e| e.key != key) {
            self.entities.push(DerivedEntity { key, geometry });
        }
    }

    /// This yield without the entities `is_out` says, and without the points only those are on. A point no entity is on
    /// stays.
    ///
    /// # Preconditions
    /// `is_out` has one entry per entity; the yield has no wholes, as that of an offset.
    ///
    /// # Cost
    /// O(points + entities), and the yield that is left.
    pub(crate) fn without_entities(&self, is_out: &[bool]) -> Derived {
        assert!(
            is_out.len() == self.entities.len() && self.wholes.is_none(),
            "every entity of a yield without wholes is in it or out of it"
        );
        let mut on = vec![[false; 2]; self.points.len()];
        for (entity, &out) in self.entities.iter().zip(is_out) {
            for p in entity.geometry.points() {
                on[p][usize::from(out)] = true;
            }
        }
        let stays: Vec<bool> = on.iter().map(|&[left, out]| left || !out).collect();
        let index: Vec<usize> = stays
            .iter()
            .scan(0, |next, &stays| {
                let at = *next;
                *next += usize::from(stays);
                Some(at)
            })
            .collect();
        let points = self.points.iter().zip(&stays).filter(|&(_, &stays)| stays);
        let entities = self.entities.iter().zip(is_out).filter(|&(_, &out)| !out);
        Derived {
            space: self.space,
            points: points.map(|(point, _)| point.clone()).collect(),
            entities: entities
                .map(|(entity, _)| DerivedEntity {
                    key: entity.key.clone(),
                    geometry: entity.geometry.map(|&p| index[p]),
                })
                .collect(),
            double: self.double.iter().filter(|&&p| stays[p]).map(|&p| index[p]).collect(),
            wholes: None,
        }
    }

    /// This yield with every source, also those of its wholes, named as `name` names it: a yield computed in one state
    /// for a sketch that knows the objects of that state by other names, e.g. those of another part of an assembly.
    ///
    /// # Preconditions
    /// `name` gives different names to different sources.
    ///
    /// # Cost
    /// One call of `name` per source of every key.
    ///
    /// # Examples
    /// ```
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_sketch::{Derived, DerivedKey, SketchSpace};
    ///
    /// let vertex = Name::numbered(None, Token::Import, 1);
    /// let known = vertex.of_component(&[Name::numbered(None, Token::Component, 2)]);
    /// let mut derived = Derived::in_space(SketchSpace::Planar);
    /// derived.point(DerivedKey::new(Token::Projected, vec![vertex]), Vec3::X);
    /// let derived = derived.with_sources_named(&|name| if *name == known { name.clone() } else { known.clone() });
    /// assert_eq!(derived.points[0].key, DerivedKey::new(Token::Projected, vec![known]));
    /// ```
    pub fn with_sources_named(mut self, name: &impl Fn(&Name) -> Name) -> Derived {
        for point in &mut self.points {
            point.key.name_sources(name);
        }
        for entity in &mut self.entities {
            entity.key.name_sources(name);
        }
        self.wholes = self.wholes.map(|wholes| {
            let Wholes { derived, mut pieces } = *wholes;
            for key in pieces.iter_mut().flatten() {
                key.name_sources(name);
            }
            Box::new(Wholes {
                derived: derived.with_sources_named(name),
                pieces,
            })
        });
        self
    }
}

impl Sketch {
    /// Every derivation, ascending by ID (the order in which they were added).
    pub fn derivations(&self) -> impl Iterator<Item = (DerivationId, &Derivation)> + '_ {
        self.derivations_arena().iter()
    }

    /// The derivation with this ID.
    ///
    /// # Preconditions
    /// The derivation exists in this sketch.
    pub fn derivation(&self, id: DerivationId) -> &Derivation {
        self.derivations_arena().get(id)
    }

    /// The references of every derivation, in the order of the derivations and of their sources: what the sketch
    /// feature resolves at every regeneration. A held derivation has none.
    pub fn sources(&self) -> Vec<&Reference> {
        self.derivations().flat_map(|(_, d)| d.sources.iter()).collect()
    }

    /// The derivations that are not held and take objects outside the sketch, in their order: those the sketch feature
    /// brings up to date at every regeneration ([`Sketch::with_derived`]).
    pub fn live_derivations(&self) -> impl Iterator<Item = (DerivationId, &Derivation)> + '_ {
        self.derivations().filter(|(_, d)| !d.held && d.own.is_empty())
    }

    /// Replaces source number `index` in the order of [`Sketch::sources`], when the sketch feature refreshes it
    /// after a regeneration. Fills a gap: the references of the derivations lie in the sketch.
    ///
    /// # Preconditions
    /// `index` is below the number of sources.
    ///
    /// # Cost
    /// O(derivations).
    pub fn set_source(&mut self, index: usize, reference: Reference) {
        let mut first = 0;
        let ids: Vec<DerivationId> = self.derivations().map(|(id, _)| id).collect();
        for id in ids {
            let count = self.derivation(id).sources.len();
            if index < first + count {
                self.derivations_arena_mut().get_mut(id).sources[index - first] = reference;
                return;
            }
            first += count;
        }
        panic!("source {index} of a sketch with {first} sources");
    }

    /// The entities of a derivation, ascending by ID.
    ///
    /// # Cost
    /// O(entities).
    pub(crate) fn derived_entities(&self, id: DerivationId) -> Vec<EntityId> {
        self.entities()
            .filter(|(_, e)| e.derivations.contains(&id))
            .map(|(e, _)| e)
            .collect()
    }

    /// The points of a derivation, ascending by ID.
    ///
    /// # Cost
    /// O(points).
    pub(crate) fn derived_points(&self, id: DerivationId) -> Vec<SketchPointId> {
        self.points()
            .filter(|(_, p)| p.derivations.contains(&id))
            .map(|(p, _)| p)
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::constraint::{Constraint, GeometricConstraint as G, ValueConstraint as V};
    use crate::content::SketchContent;
    use crate::edit::SketchEdit;
    use crate::entity::{ArcEntity, LineEntity};
    use crate::error::SketchError;
    use crate::test_support::{Nowhere, SOLVED, build, created, empty, line_edits, named, position};

    /// A name of an object of the model, e.g. a vertex or an edge, made up for the tests.
    fn model(number: u32) -> Name {
        Name::numbered(None, Token::Import, number)
    }

    /// The key of what is projected from model object `number`.
    fn projected(number: u32) -> DerivedKey {
        DerivedKey::new(Token::Projected, vec![model(number)])
    }

    /// What converting edge 3 between vertices 1 and 2 yields: a line from `a` to `b`.
    fn segment(a: Vec3, b: Vec3) -> Derived {
        Derived {
            space: SketchSpace::Planar,
            points: vec![
                DerivedPoint {
                    key: projected(1),
                    position: a,
                },
                DerivedPoint {
                    key: projected(2),
                    position: b,
                },
            ],
            entities: vec![DerivedEntity {
                key: projected(3),
                geometry: EntityGeometry::Line(LineEntity { start: 0, end: 1 }),
            }],
            ..Derived::default()
        }
    }

    /// The edit that converts edge 3 as reference geometry.
    fn convert(derived: Derived) -> SketchEdit {
        SketchEdit::AddDerivation {
            kind: DerivationKind::Convert,
            sources: vec![Reference::restore(EntityKind::Edge, model(3))],
            construction: true,
            derived,
        }
    }

    fn diagonal() -> Derived {
        segment(Vec3::new(10.0, 0.0, 0.0), Vec3::new(10.0, 8.0, 0.0))
    }

    #[test]
    fn an_offset_is_made_only_by_a_finite_distance_other_than_zero() {
        assert_eq!(
            DerivationKind::offset(-2.5, OffsetSides::AwayFromAreas),
            Some(DerivationKind::Offset {
                distance: -2.5,
                sides: OffsetSides::AwayFromAreas
            })
        );
        assert_eq!(
            DerivationKind::offset(2.5, OffsetSides::AwayFromAreas),
            Some(DerivationKind::offset(2.5, OffsetSides::AwayFromAreas).expect("a distance"))
        );
        for distance in [0.0, -0.0, f64::INFINITY, f64::NEG_INFINITY, f64::NAN] {
            assert_eq!(
                DerivationKind::offset(distance, OffsetSides::AwayFromAreas),
                None,
                "{distance}"
            );
        }
    }

    #[test]
    fn a_derivation_names_what_it_yields_after_its_sources() {
        let (s, created) = build(&[convert(diagonal())]);
        let names: Vec<String> = created[0].iter().map(|n| n.to_text()).collect();
        assert_eq!(names[0], "Sketch 1 / Convert 1");
        assert_eq!(
            names[crate::FIRST_YIELDED],
            "Sketch 1 / Convert 1 · Projected(Import 3)",
            "the first object the derivation yields"
        );
        assert_eq!(names[2], "Sketch 1 / Convert 1 · Projected(Import 1)");
        assert_eq!(names.len(), 4);
        let (id, derivation) = s.derivations().next().expect("a derivation");
        assert!(derivation.construction);
        assert_eq!(s.sources().len(), 1);
        assert!(s.entities().all(|(_, e)| e.derivations == [id] && e.construction));
        assert_eq!(s.analysis().degrees_of_freedom, 0);
    }

    #[test]
    fn the_solver_holds_what_a_derivation_yields() {
        // A free point dimensioned 4 from the converted line moves; the line stays.
        let mut edits = vec![convert(diagonal())];
        edits.push(SketchEdit::AddPoint {
            position: Vec3::new(3.0, 2.0, 0.0),
        });
        edits.push(SketchEdit::AddConstraint {
            constraint: Constraint::Value(V::PointLineDistance {
                point: created(1, 0),
                line: created(0, 1),
                value: 4.0,
            }),
        });
        let (s, c) = build(&edits);
        assert!((position(&s, &c[1][0]).x - 6.0).abs() <= SOLVED);
        // Held by an equation like the origin: within the target of the solver.
        assert!(position(&s, &c[0][2]).coincides(Vec3::new(10.0, 0.0, 0.0), SOLVED));
        let dragged = s.drag(&c[0][2], Vec3::new(20.0, 20.0, 0.0)).expect("solves");
        assert!(position(&dragged, &c[0][2]).coincides(Vec3::new(10.0, 0.0, 0.0), SOLVED));
    }

    #[test]
    fn a_constraint_against_the_model_is_the_one_in_conflict() {
        let (s, c) = build(&[convert(diagonal())]);
        let error = s
            .edit(&[SketchEdit::AddConstraint {
                constraint: Constraint::Geometric(G::HorizontalLine { line: named(&c[0][1]) }),
            }])
            .expect_err("the converted line is vertical");
        assert_eq!(error, SketchError::Overconstrained(vec![s.constraint_name_after(1)]));
    }

    /// The edit that offsets edge 3 by `distance`, yielding `derived`.
    fn offset(distance: f64, derived: Derived) -> SketchEdit {
        SketchEdit::AddDerivation {
            kind: DerivationKind::offset(distance, OffsetSides::AwayFromAreas).expect("a distance"),
            sources: vec![Reference::restore(EntityKind::Edge, model(3))],
            construction: false,
            derived,
        }
    }

    /// What offsetting the vertical edge at x = 10 by `distance` to the left yields.
    fn offset_diagonal(distance: f64) -> Derived {
        segment(
            Vec3::new(10.0 - distance, 0.0, 0.0),
            Vec3::new(10.0 - distance, 8.0, 0.0),
        )
    }

    /// An offset by 2 and a free point dimensioned 4 from its line.
    fn dimensioned_offset() -> Vec<SketchEdit> {
        vec![
            offset(2.0, offset_diagonal(2.0)),
            SketchEdit::AddPoint {
                position: Vec3::new(3.0, 2.0, 0.0),
            },
            SketchEdit::AddConstraint {
                constraint: Constraint::Value(V::PointLineDistance {
                    point: created(1, 0),
                    line: created(0, 1),
                    value: 4.0,
                }),
            },
        ]
    }

    #[test]
    fn a_new_distance_keeps_the_names_and_the_constraints_and_yields_what_a_new_offset_yields() {
        let (s, c) = build(&dimensioned_offset());
        let entities_before: Vec<(EntityId, Name)> = s.entities().map(|(id, e)| (id, e.name.clone())).collect();
        let (changed, _) = s
            .edit(&[SketchEdit::SetDerivationKind {
                derivation: named(&c[0][0]),
                kind: DerivationKind::offset(5.0, OffsetSides::AwayFromAreas).expect("a distance"),
                derived: offset_diagonal(5.0),
            }])
            .expect("solves");
        let entities_after: Vec<(EntityId, Name)> = changed.entities().map(|(id, e)| (id, e.name.clone())).collect();
        assert_eq!(entities_after, entities_before);
        assert_eq!(changed.constraints().count(), 1);
        let (_, derivation) = changed.derivations().next().expect("the offset");
        assert_eq!(derivation.name, c[0][0]);
        assert_eq!(
            derivation.kind,
            DerivationKind::offset(5.0, OffsetSides::AwayFromAreas).expect("a distance")
        );
        // The same as offsetting by 5 at once: the line at x = 5, the point 4 from it on its side.
        let mut fresh_edits = dimensioned_offset();
        fresh_edits[0] = offset(5.0, offset_diagonal(5.0));
        let (fresh, f) = build(&fresh_edits);
        for (name, fresh_name) in c[0][1..].iter().zip(&f[0][1..]) {
            assert_eq!(name, fresh_name);
        }
        for name in c[0][2..].iter().chain(&c[1]) {
            assert!(position(&changed, name).coincides(position(&fresh, name), SOLVED));
        }
    }

    #[test]
    fn a_new_distance_that_loses_what_a_constraint_uses_is_refused() {
        let (s, c) = build(&dimensioned_offset());
        let mut without_line = offset_diagonal(5.0);
        without_line.entities.clear();
        let error = s
            .edit(&[SketchEdit::SetDerivationKind {
                derivation: named(&c[0][0]),
                kind: DerivationKind::offset(5.0, OffsetSides::AwayFromAreas).expect("a distance"),
                derived: without_line,
            }])
            .expect_err("the dimension uses the line");
        assert_eq!(error, SketchError::Lost(vec![c[0][1].clone()]));
    }

    #[test]
    #[should_panic(expected = "keeps its kind")]
    fn a_derivation_does_not_change_its_kind() {
        let (s, c) = build(&[convert(diagonal())]);
        let _ = s.edit(&[SketchEdit::SetDerivationKind {
            derivation: named(&c[0][0]),
            kind: DerivationKind::offset(1.0, OffsetSides::AwayFromAreas).expect("a distance"),
            derived: diagonal(),
        }]);
    }

    #[test]
    fn a_derived_entity_goes_only_with_its_derivation() {
        let (s, c) = build(&[convert(diagonal())]);
        let line = named(&c[0][1]);
        let refused = [
            SketchEdit::RemoveEntity { entity: line.clone() },
            SketchEdit::Trim {
                entity: line.clone(),
                pick: Vec3::new(10.0, 4.0, 0.0),
            },
        ];
        for edit in refused {
            assert_eq!(s.edit(&[edit]).err(), Some(SketchError::Derived(c[0][1].clone())));
        }
        let point = SketchEdit::RemovePoint { point: named(&c[0][2]) };
        assert_eq!(s.edit(&[point]).err(), Some(SketchError::Derived(c[0][2].clone())));
        let (removed, _) = s
            .edit(&[SketchEdit::RemoveDerivation {
                derivation: named(&c[0][0]),
            }])
            .expect("solves");
        assert_eq!(removed.derivations().count(), 0);
        assert_eq!(removed.entities().count(), 0);
        assert_eq!(removed.points().count(), 1);
    }

    #[test]
    fn a_line_is_not_extended_at_a_derived_point() {
        let mut edits = vec![convert(diagonal())];
        edits.extend(line_edits(1, 0.0, 0.0, 9.0, 0.0));
        edits.extend(line_edits(4, 20.0, -1.0, 20.0, 1.0));
        let (s, c) = build(&edits);
        let (s, _) = s
            .edit(&[SketchEdit::MergePoints {
                keep: named(&c[0][2]),
                remove: named(&c[2][0]),
            }])
            .expect("solves");
        let extended = s.extend(&c[3][0], &c[0][2], &c[6][0]);
        assert_eq!(extended.err(), Some(SketchError::Derived(c[0][2].clone())));
    }

    #[test]
    fn a_point_merged_with_a_derived_point_becomes_it_and_stays_when_the_derivation_goes() {
        let mut edits = vec![convert(diagonal())];
        edits.extend(line_edits(1, 0.0, 0.0, 9.0, 1.0));
        let (s, c) = build(&edits);
        let (end, vertex) = (named(&c[2][0]), named(&c[0][2]));
        // Either order keeps the derived point.
        for (keep, remove) in [(end.clone(), vertex.clone()), (vertex.clone(), end.clone())] {
            let (merged, _) = s.edit(&[SketchEdit::MergePoints { keep, remove }]).expect("solves");
            assert!(merged.object(&c[0][2]).is_ok());
            assert!(merged.object(&c[2][0]).is_err());
            assert!(position(&merged, &c[0][2]).coincides(Vec3::new(10.0, 0.0, 0.0), SOLVED));
        }
        let held = s.edit(&[SketchEdit::MergePoints {
            keep: vertex.clone(),
            remove: named(&c[0][3]),
        }]);
        assert_eq!(held.err(), Some(SketchError::Derived(c[0][3].clone())));
        let (merged, _) = s
            .edit(&[SketchEdit::MergePoints {
                keep: vertex,
                remove: end,
            }])
            .expect("solves");
        let (freed, _) = merged
            .edit(&[SketchEdit::RemoveDerivation {
                derivation: named(&c[0][0]),
            }])
            .expect("solves");
        // The line keeps an end at the place of the vertex, now a point of the user with a name of its own.
        assert_eq!(freed.entities().count(), 1);
        let (_, line) = freed.entities().next().expect("the line");
        let end = freed.point(line.geometry.line().end);
        assert!(!end.is_taken());
        assert!(end.position.coincides(Vec3::new(10.0, 0.0, 0.0), SOLVED));
        assert_eq!(end.name.to_text(), "Sketch 1 / SketchPoint 3");
    }

    #[test]
    fn naming_an_existing_projected_point_gives_the_same_analysis_as_a_full_solve() {
        let mut derived = segment(Vec3::ZERO, Vec3::ZERO);
        derived.entities.clear();
        let (sketch, _) = build(&[convert(derived.clone())]);
        derived.entity(
            projected(3),
            EntityGeometry::Point(crate::entity::PointEntity { point: 0 }),
        );
        let updated = sketch
            .with_derived(&[derived], &Nowhere)
            .expect("the same projected points");
        let (_, point) = updated.entities().next().expect("the projected Point entity");
        assert!(updated.analysis().is_determined(&point.name));
        assert_eq!(updated.analysis(), &crate::analysis::analyze_stored(&updated));
    }

    #[test]
    fn bringing_a_derivation_up_to_date_moves_adds_and_removes() {
        let (s, c) = build(&[convert(diagonal())]);
        let line = s.entity_id(&c[0][1]).expect("the line");
        let moved = s
            .with_derived(
                &[segment(Vec3::new(12.0, 0.0, 0.0), Vec3::new(12.0, 8.0, 0.0))],
                &Nowhere,
            )
            .expect("up to date");
        assert_eq!(moved.entity_id(&c[0][1]), Ok(line));
        assert_eq!(position(&moved, &c[0][2]), Vec3::new(12.0, 0.0, 0.0));
        // The edge now runs from vertex 1 to a new vertex 4: the end at vertex 2 goes, one at vertex 4 comes.
        let mut other = segment(Vec3::new(10.0, 0.0, 0.0), Vec3::new(10.0, 5.0, 0.0));
        other.points[1].key = projected(4);
        let changed = s.with_derived(&[other], &Nowhere).expect("up to date");
        assert!(changed.object(&c[0][3]).is_err());
        assert_eq!(changed.points().count(), 3);
        assert_eq!(changed.entity_id(&c[0][1]), Ok(line));
    }

    #[test]
    fn a_key_names_its_object_after_its_first_source_and_then_after_each_further_one() {
        let (s, _) = build(&[convert(diagonal())]);
        let (_, derivation) = s.derivations().next().expect("a derivation");
        let key = DerivedKey::ranked(Token::Projected, vec![model(3)], 2).with_also(vec![
            DerivedAlias {
                sources: vec![model(4)],
                rank: NO_RANK,
            },
            DerivedAlias {
                sources: vec![model(5)],
                rank: 3,
            },
        ]);
        let names: Vec<Name> = derivation.yielded_names(&key).collect();
        let plain = |sources: Vec<Name>, rank: u32| match rank {
            NO_RANK => derivation.yielded_name(&DerivedKey::new(Token::Projected, sources)),
            _ => derivation.yielded_name(&DerivedKey::ranked(Token::Projected, sources, rank)),
        };
        assert_eq!(
            names,
            vec![
                plain(vec![model(3)], 2),
                plain(vec![model(4)], NO_RANK),
                plain(vec![model(5)], 3)
            ]
        );
        assert_eq!(
            names[0],
            derivation.yielded_name(&key),
            "the first is the name of the key"
        );
        // A key in another role keeps the sources, the rank and the further sources.
        let center = key.in_role(Token::Center);
        assert_eq!(
            (center.role, &center.sources, center.rank),
            (Token::Center, &key.sources, 2)
        );
        assert_eq!(center.also, key.also);
        assert!(DerivedKey::new(Token::Projected, vec![model(3)]).also.is_empty());
        // The bytes the cost of the key names (64-bit targets), a tripwire for that cost.
        assert_eq!(size_of::<DerivedKey>(), 56);
    }

    #[test]
    fn a_part_of_an_object_is_ranked_under_each_of_its_names() {
        let alias = |n: u32, rank: u32| DerivedAlias {
            sources: vec![model(n)],
            rank,
        };
        let plain = DerivedKey::new(Token::Projected, vec![model(3)]);
        assert!(!plain.is_ranked());
        assert!(DerivedKey::ranked(Token::Projected, vec![model(3)], 2).is_ranked());
        let also = plain.clone().with_also(vec![alias(4, NO_RANK)]);
        assert!(!also.is_ranked(), "no name of it is ranked");
        assert!(
            plain
                .clone()
                .with_also(vec![alias(4, NO_RANK), alias(5, 3)])
                .is_ranked()
        );
        // The general case: a part of a key of one source is the ranked key in the role.
        assert_eq!(
            plain.part(Token::Corner, 2),
            DerivedKey::ranked(Token::Corner, vec![model(3)], 2)
        );
        // A further source of the object names its part with the same rank.
        let part = also.part(Token::Projected, 2);
        assert_eq!(
            part,
            DerivedKey::ranked(Token::Projected, vec![model(3)], 2).with_also(vec![alias(4, 2)])
        );
    }

    #[test]
    fn an_object_yielded_under_a_further_source_keeps_its_name_and_what_uses_it() {
        // The line converted from edge 3 carries a dimension. When the same line comes as the image of edge 9, which
        // edge 3 now only shares, it is found under its old name and keeps it with the dimension; a key without the
        // further source would lose it.
        let mut edits = vec![convert(diagonal())];
        edits.push(SketchEdit::AddPoint {
            position: Vec3::new(3.0, 2.0, 0.0),
        });
        edits.push(SketchEdit::AddConstraint {
            constraint: Constraint::Value(V::PointLineDistance {
                point: created(1, 0),
                line: created(0, 1),
                value: 4.0,
            }),
        });
        let (s, c) = build(&edits);
        let line = s.entity_id(&c[0][1]).expect("the line");
        let mut shared = diagonal();
        shared.entities[0].key = projected(9).with_also(vec![DerivedAlias {
            sources: vec![model(3)],
            rank: NO_RANK,
        }]);
        let kept = s
            .with_derived(&[shared.clone()], &Nowhere)
            .expect("the line is found under edge 3");
        assert_eq!(kept.entity_id(&c[0][1]), Ok(line));
        assert_eq!(kept.entities().count(), 1);
        let mut lone = shared;
        lone.entities[0].key = projected(9);
        assert_eq!(
            s.with_derived(&[lone], &Nowhere).err(),
            Some(SketchError::Lost(vec![c[0][1].clone()]))
        );
        // A new derivation names the object after its first source.
        let mut first = diagonal();
        first.entities[0].key = projected(9).with_also(vec![DerivedAlias {
            sources: vec![model(3)],
            rank: NO_RANK,
        }]);
        let (_, created_names) = build(&[convert(first)]);
        assert_eq!(
            created_names[0][crate::FIRST_YIELDED].to_text(),
            "Sketch 1 / Convert 1 · Projected(Import 9)"
        );
    }

    #[test]
    fn a_derivation_that_jumps_past_a_point_takes_it_along_on_its_side() {
        // A point 4 to the right of the converted line at x = 10; the line jumps to x = 20, past the point at 14.
        let mut edits = vec![convert(diagonal())];
        edits.push(SketchEdit::AddPoint {
            position: Vec3::new(14.0, 2.0, 0.0),
        });
        edits.push(SketchEdit::AddConstraint {
            constraint: Constraint::Value(V::HorizontalDistance {
                a: created(0, 2),
                b: created(1, 0),
                value: 4.0,
            }),
        });
        let (s, c) = build(&edits);
        let jumped = s
            .with_derived(
                &[segment(Vec3::new(20.0, 0.0, 0.0), Vec3::new(20.0, 8.0, 0.0))],
                &Nowhere,
            )
            .expect("solves");
        assert!((position(&jumped, &c[1][0]).x - 24.0).abs() <= SOLVED);
        assert_eq!(jumped.analysis(), s.analysis(), "nothing was added or removed");
    }

    #[test]
    fn what_the_user_still_uses_cannot_get_lost() {
        let mut edits = vec![convert(diagonal())];
        edits.push(SketchEdit::AddPoint {
            position: Vec3::new(3.0, 2.0, 0.0),
        });
        edits.push(SketchEdit::AddConstraint {
            constraint: Constraint::Value(V::PointLineDistance {
                point: created(1, 0),
                line: created(0, 1),
                value: 4.0,
            }),
        });
        let (s, c) = build(&edits);
        let nothing = Derived {
            space: SketchSpace::Planar,
            points: diagonal().points,
            ..Derived::default()
        };
        assert_eq!(
            s.with_derived(&[nothing], &Nowhere).err(),
            Some(SketchError::Lost(vec![c[0][1].clone()]))
        );
        // An entity that turns into an arc no longer serves a dimension to a line.
        let mut arc = diagonal();
        arc.points.push(DerivedPoint {
            key: DerivedKey::new(Token::Center, vec![model(3)]),
            position: Vec3::new(14.0, 4.0, 0.0),
        });
        arc.points.push(DerivedPoint {
            key: DerivedKey::new(Token::Mid, vec![model(3)]),
            position: Vec3::new(9.0, 4.0, 0.0),
        });
        arc.entities[0].geometry = EntityGeometry::Arc(ArcEntity {
            center: 2,
            start: 0,
            mid: 3,
            end: 1,
        });
        assert_eq!(
            s.with_derived(&[arc], &Nowhere).err(),
            Some(SketchError::WrongEntityKind(c[0][1].clone()))
        );
    }

    #[test]
    fn a_derived_square_bounds_a_region_unless_it_is_construction() {
        let corners = [(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0)];
        let derived = Derived {
            space: SketchSpace::Planar,
            points: (0..4)
                .map(|i| DerivedPoint {
                    key: projected(i + 1),
                    position: Vec3::new(corners[i as usize].0, corners[i as usize].1, 0.0),
                })
                .collect(),
            entities: (0..4)
                .map(|i| DerivedEntity {
                    key: projected(i + 10),
                    geometry: EntityGeometry::Line(LineEntity {
                        start: i as usize,
                        end: (i as usize + 1) % 4,
                    }),
                })
                .collect(),
            ..Derived::default()
        };
        for construction in [false, true] {
            let (s, _) = build(&[SketchEdit::AddDerivation {
                kind: DerivationKind::Convert,
                sources: vec![Reference::restore(EntityKind::Face, model(20))],
                construction,
                derived: derived.clone(),
            }]);
            let regions = s.regions().expect("regions");
            assert_eq!(regions.len(), usize::from(!construction));
        }
    }

    #[test]
    fn the_content_keeps_derivations_and_their_objects() {
        let (s, c) = build(&[convert(diagonal())]);
        let content: SketchContent = s.content();
        assert_eq!(content.derivations.len(), 1);
        assert_eq!(content.points[0].derivations, [c[0][0].clone()]);
        let again = Sketch::from_content(s.name().clone(), *s.frame(), content.clone()).expect("builds");
        assert_eq!(again.content(), content);
        assert!(again.entities().all(|(_, e)| e.is_taken()));
    }

    #[test]
    fn a_source_is_replaced_in_the_order_of_all_sources() {
        let (s, _) = build(&[convert(diagonal()), convert(diagonal())]);
        let mut refreshed = s.clone();
        let edge = Reference::restore(EntityKind::Edge, model(9));
        refreshed.set_source(1, edge.clone());
        assert_eq!(refreshed.sources()[1], &edge);
        assert_eq!(refreshed.sources()[0], s.sources()[0]);
    }

    impl Sketch {
        /// The name the constraint gets that is added after `count` constraints were added before.
        fn constraint_name_after(&self, count: u32) -> Name {
            Name::numbered(Some(self.name().clone()), Token::Constraint, count)
        }
    }

    #[test]
    fn a_projection_takes_objects_with_geometry() {
        assert!(DerivationKind::Convert.accepts(EntityKind::Face));
        assert!(DerivationKind::Convert.accepts(EntityKind::SketchPoint));
        assert!(!DerivationKind::Convert.accepts(EntityKind::Body));
        assert!(!DerivationKind::Convert.accepts(EntityKind::Sketch));
        // A region stands for its edges as a face does.
        assert!(DerivationKind::Convert.accepts(EntityKind::Region));
        let offset = DerivationKind::offset(2.0, OffsetSides::AwayFromAreas).expect("a distance");
        assert!(offset.accepts(EntityKind::Edge) && !offset.accepts(EntityKind::Vertex));
        assert!(offset.accepts(EntityKind::Region));
        assert!(DerivationKind::Intersection.accepts(EntityKind::Face));
        assert!(!DerivationKind::Silhouette.accepts(EntityKind::Region));
        assert_eq!(offset.token(), Token::Offset);
    }

    #[test]
    fn an_empty_sketch_has_no_sources() {
        assert!(empty().sources().is_empty());
    }
}
