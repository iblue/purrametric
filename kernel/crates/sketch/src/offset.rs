//! The offset of what a derivation yields (Offset Entities): chains of curves moved by a distance, with its corners
//! closed again, and every circle grown or shrunk.
//!
//! **Chains.** Curves that share an end point form chains; a chain ends where its end belongs to one entity or to more
//! than two, and a chain whose last entity ends where its first starts is closed. A face converted before yields its
//! loops as closed chains. A closed curve that is no circle is a chain on its own.
//!
//! **Side.** A positive distance moves a closed chain outward, away from the area it encloses (to the right of a chain
//! that runs counterclockwise). It moves an open chain away from the first of the areas (faces and regions) the chain
//! was taken by that lies on one side of it: the outline of two faces outward, and the edge between them away from the
//! face taken first. An area lies on the side on which most of it is seen along the chain ([`Strip`]); one seen
//! edge-on, or on both sides of a seam, lies on neither. Where no area decides, an open chain moves to the left of its
//! direction (that of its first entity). A negative distance moves either the other way. A circle grows by a positive
//! distance.
//!
//! **Pieces and corners.** A chain is moved as a chain of curves in the plane of the sketch
//! ([`GeometricAlgorithmsChain::offset_in`] with round joins): a line moves along its normal, an arc keeps its centre
//! and changes its radius. The parallel of every other curve, of an ellipse, a conic, a spline or a fixed Curve, is
//! none of its kind, and becomes a fixed Curve, a fit where it has no closed form. Where two neighbours meet at an angle, their offsets part on the outside of the corner and
//! are joined by an arc around the corner with the distance as radius, named `Corner` after the two entities, as
//! offsets do in common sketchers; on its inside they are cut back to their crossing nearest the corner, which takes
//! the place of the corner. Neighbours that meet tangentially need neither. An arc whose radius would not stay above
//! the linear resolution, a curve moved to its centre of curvature or past it, a piece cut back to nothing, neighbours
//! whose offsets cross nowhere and a chain that runs back at a corner cannot be offset; nor can a text.
//!
//! **Keys.** An offset entity keeps the key of its entity; a corner point that stays one point keeps the key of the
//! corner, and so does the free end of a chain. Where one point becomes several, the ends of the pieces are keyed `End`
//! and `Start` by their entities: where an arc joins two pieces, whose centre and middle are keyed `Center` and `Mid`
//! by the corner, and where chains end because more than two entities meet, e.g. at a corner two converted faces share.
//! Where two arcs join the same two entities (the corners of a D), or several pieces of one entity end so, these keys
//! have the rank of the corner or of the piece they are taken from ([`JoinKeys`]). The centre and the middle of an arc
//! or a circle keep their keys where nothing else has the point. Else they are keyed `Center` and `Mid` by their
//! entity, as each use of the point moves another way: a line from the centre of a circle leaves it.

use std::cmp::Ordering;
use std::sync::Arc;

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{ChainOffsetError, Join, MovedFrom, MovedPiece, PlanarLoop, PlanarPiece};
use pm_geometry::{ChainPiece, Curve, CurveChain, CurveEval, Frame, Plane};
use pm_naming::{NO_RANK, Name, Token};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box3, CONSTRAINT_TARGET, Comparison, LINEAR_RESOLUTION, Vec3, classify, compare_exact,
    floored_tolerance, larger_tolerance, total_order_key,
};

use crate::area_sense;
use crate::curve::{beyond_resolution, placed_curve};
use crate::derivation::{Derived, DerivedEntity, DerivedKey};
use crate::entity::{ArcEntity, CircleEntity, EntityGeometry, FixedCurveEntity, LineEntity};
use crate::error::SketchError;

/// An area a derivation takes, a face or a region, where it lies along one of its curves in the plane of the sketch.
#[derive(Clone, Debug, PartialEq)]
pub struct AreaBeside {
    /// Which of the areas it is, by the order in which they were taken.
    pub area: usize,
    /// The key of the curve in the yield, of each of its pieces up to the rank.
    pub key: DerivedKey,
    /// A point of the curve, in the plane of the sketch.
    pub at: Vec3,
    /// The direction from there into the area, across the curve and of the length 1 in space, seen along the normal of
    /// the sketch: the more steeply the area is seen, the shorter.
    pub into: Vec3,
    /// How far the area reaches from the curve, in space, in mm: the lever over which `into` is known to the linear
    /// resolution; infinite where `into` is no measurement, as in the flat of a Surface Sketch, in which every area
    /// lies.
    pub reach: f64,
}

/// How much of an area is seen on the left of an entity: the area of the strip of the width 1 of it along the entity,
/// seen along the normal of the sketch, negative on the right of the entity.
struct Strip {
    /// The area ([`AreaBeside::area`]).
    area: usize,
    /// The entity in the yield.
    entity: usize,
    /// What is seen of the strip on the left of the entity.
    left: f64,
    /// How much of `left` cannot be told from nothing: what is seen of the strip where no more than the linear
    /// resolution is seen of all of the area across the entity, and what an entity as long as that adds to `left`.
    resolution: f64,
}

/// An entity of a chain, in the direction the chain runs.
#[derive(Clone, Copy, Debug)]
struct Piece {
    /// The entity in the yield.
    entity: usize,
    /// Whether the chain runs against the direction of the entity.
    reversed: bool,
}

/// A chain of curves.
#[derive(Clone, Debug)]
struct Chain {
    pieces: Vec<Piece>,
    closed: bool,
    /// Whether other chains end where this one starts, and where it ends; never for a closed one.
    meets_others: [bool; 2],
}

/// A chain with its Curves moved to the side the module names.
struct MovedChain {
    chain: Chain,
    /// The moved pieces and the arcs that join them, along the chain.
    moved: Vec<MovedPiece>,
    /// Per corner, by the piece it ends, whether an arc joins it.
    rounded: Vec<bool>,
}

/// The keys of what the corners at which one point becomes several bring into a yield: the ends of the pieces there,
/// and the arcs that join two of them with their points, each with the rank of what it is taken from.
///
/// Invariant: every key occurs once. Established by [`Derived::join_keys`]: the corners of a yield have different keys,
/// and so have its pieces.
struct JoinKeys(Vec<DerivedKey>);

impl JoinKeys {
    /// `key` as the yield has it: with its rank where several of these objects have its role and its sources, without
    /// one for the only object.
    ///
    /// # Preconditions
    /// `key` is one of these keys.
    ///
    /// # Cost
    /// O(keys).
    fn settled(&self, key: DerivedKey) -> DerivedKey {
        let same = |other: &&DerivedKey| other.role == key.role && other.sources == key.sources;
        match self.0.iter().filter(same).count() {
            1 => DerivedKey { rank: NO_RANK, ..key },
            _ => key,
        }
    }
}

impl Derived {
    /// The offset of this yield by `distance`, as chains of its curves moved to the side the sign chooses, their
    /// corners closed by arcs or cut back, its circles grown or shrunk. Points that no entity uses, and point entities,
    /// are left out.
    ///
    /// # Parameters
    /// - `distance`: how far, with the side as its sign (see the module).
    /// - `beside`: the areas the yield was taken by along its curves, from which open chains move away; none for an
    ///   offset by the order alone ([`crate::OffsetSides::LeftOfOrder`]).
    ///
    /// # Returns
    /// The yield of the offset, every entity and point with its key (see the module).
    ///
    /// # Preconditions
    /// `distance` is finite and not zero; the yield has the invariants of [`Derived`], its entities are not degenerate
    /// and every key of an entity names at least one source; the points and directions of `beside` lie in z = 0.
    ///
    /// # Errors
    /// [`SketchError::NotOffsettable`] with the source of an entity whose offset degenerates: an arc or a circle whose
    /// radius would not stay above the linear resolution, a line cut back to nothing, neighbours whose offsets cross
    /// nowhere, or another curve that cannot be moved regularly. A text also gives this error.
    ///
    /// # Cost
    /// O(entities · (points + `beside`)) for the chains, the keys and the areas, an intersection per inner corner, a
    /// fit per general Curve, and per area beside a curve a projection onto it and its length.
    ///
    /// # Examples
    /// ```
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_sketch::{AreaBeside, Derived, DerivedKey, EntityGeometry, LineEntity};
    ///
    /// // A line along x, an edge of a face that lies below it.
    /// let key = |n| DerivedKey::new(Token::Projected, vec![Name::numbered(None, Token::Import, n)]);
    /// let mut edge = Derived::default();
    /// let (start, end) = (edge.point(key(1), Vec3::ZERO), edge.point(key(2), Vec3::X * 4.0));
    /// edge.entity(key(3), EntityGeometry::Line(LineEntity { start, end }));
    /// let face = AreaBeside { area: 0, key: key(3), at: Vec3::X * 2.0, into: -Vec3::Y, reach: 3.0 };
    ///
    /// // Away from the face; without it to the left of the line.
    /// assert_eq!(edge.offset(1.0, &[face]).expect("offsets").points[0].position, Vec3::Y);
    /// assert_eq!(edge.offset(1.0, &[]).expect("offsets").points[0].position, Vec3::Y);
    /// let above = AreaBeside { area: 0, key: key(3), at: Vec3::X * 2.0, into: Vec3::Y, reach: 3.0 };
    /// assert_eq!(edge.offset(1.0, &[above]).expect("offsets").points[0].position, -Vec3::Y);
    /// ```
    pub fn offset(&self, distance: f64, beside: &[AreaBeside]) -> Result<Derived, SketchError> {
        assert!(
            distance.is_finite()
                && compare_exact(
                    distance,
                    0.0,
                    "a distance as the caller gives it, checked against its precondition",
                ) != Ordering::Equal,
            "an offset has a finite distance not zero"
        );
        let mut out = Derived::default();
        let is_text = |e: &&DerivedEntity| matches!(e.geometry, EntityGeometry::Text(_));
        if let Some(e) = self.entities.iter().find(is_text) {
            return Err(SketchError::NotOffsettable(source_of(&e.key)));
        }
        for (entity, e) in self.entities.iter().enumerate() {
            if let EntityGeometry::Circle(c) = &e.geometry {
                let radius = c.radius + distance;
                if !beyond_resolution(radius) {
                    return Err(SketchError::NotOffsettable(source_of(&e.key)));
                }
                let center = out.point(self.center_key(entity, c.center), self.at(c.center));
                out.entity(e.key.clone(), EntityGeometry::Circle(CircleEntity { center, radius }));
            }
        }
        let chains = self.chains();
        let strips = self.strips(beside, &chains)?;
        let chains = chains
            .into_iter()
            .map(|chain| self.moved_chain(chain, distance, &strips))
            .collect::<Result<Vec<MovedChain>, SketchError>>()?;
        let keys = self.join_keys(&chains);
        for chain in &chains {
            self.yield_chain(chain, &keys, &mut out);
        }
        Ok(out)
    }

    /// What is seen of the areas `beside` along the entities of the open chains among `chains`, sorted by the areas:
    /// each along the entity of its curve that comes nearest to its point, as a curve can be in several pieces. An area
    /// beside a curve that is no curve here (one seen end on) is left out.
    ///
    /// # Errors
    /// [`SketchError::NotOffsettable`] with the source of a curve that has no direction there or whose length cannot
    /// be found.
    fn strips(&self, beside: &[AreaBeside], chains: &[Chain]) -> Result<Vec<Strip>, SketchError> {
        let mut is_open = vec![false; self.entities.len()];
        for piece in chains.iter().filter(|c| !c.closed).flat_map(|c| &c.pieces) {
            is_open[piece.entity] = true;
        }
        let mut strips = Vec::new();
        for a in beside {
            let of_the_curve = self.entities.iter().enumerate();
            let nearest = of_the_curve
                .filter(|(_, e)| e.key.is_of(a.key.role, &a.key.sources))
                .filter_map(|(entity, e)| {
                    let curve = placed_curve(&e.geometry.map(|&k| self.at(k))).ok().flatten()?;
                    let (t, distance) = curve.curve.project(a.at, curve.t0, curve.t1);
                    Some((entity, curve, t, distance))
                })
                .min_by_key(|&(_, _, _, distance)| total_order_key(distance));
            let Some((entity, curve, t, _)) = nearest.filter(|&(entity, ..)| is_open[entity]) else {
                continue;
            };
            let refused = || SketchError::NotOffsettable(source_of(&self.entities[entity].key));
            let along = curve.curve.derivative(t).normalized().ok_or_else(refused)?;
            let length = curve.curve.length(curve.t0, curve.t1).map_err(|_| refused())?;
            // An area no wider than the linear resolution has no side, however it is seen.
            let steepness = larger_tolerance(LINEAR_RESOLUTION / floored_tolerance(a.reach), ANGULAR_RESOLUTION);
            let left = along.cross(a.into).z;
            strips.push(Strip {
                area: a.area,
                entity,
                left: left * length,
                resolution: steepness * length + left.abs() * LINEAR_RESOLUTION,
            });
        }
        strips.sort_by_key(|s| s.area);
        Ok(strips)
    }

    /// The distance by which an open chain moves to its left for a positive `distance` away from the areas (see the
    /// module): `distance` against the side of the first area that is seen on one side of the chain, and `distance`
    /// itself, to the left, where none is.
    ///
    /// An area is seen on neither side where what is seen of it on the left and what is seen on the right differ by no
    /// more than the resolution of its strips ([`Strip::resolution`]): it is seen edge-on, or lies on both sides.
    ///
    /// # Preconditions
    /// `strips` are sorted by their areas.
    fn away(&self, chain: &Chain, distance: f64, strips: &[Strip]) -> f64 {
        strips
            .chunk_by(|a, b| a.area == b.area)
            .find_map(|of_area| {
                let along = chain.pieces.iter().flat_map(|piece| {
                    let of_piece = of_area.iter().filter(|s| s.entity == piece.entity);
                    of_piece.map(|s| (if piece.reversed { -s.left } else { s.left }, s.resolution))
                });
                let (left, resolution) = along.fold((0.0, 0.0), |sum, s| (sum.0 + s.0, sum.1 + s.1));
                match classify(left, resolution) {
                    Comparison::Greater => Some(-distance),
                    Comparison::Less => Some(distance),
                    Comparison::Within => None,
                }
            })
            .unwrap_or(distance)
    }

    /// The key of the piece `i` of `chain`.
    fn key_of(&self, chain: &Chain, i: usize) -> &DerivedKey {
        &self.entities[chain.pieces[i].entity].key
    }

    /// The key of the corner at which the piece `k` of `chain` ends.
    fn corner_key(&self, chain: &Chain, k: usize) -> &DerivedKey {
        &self.points[self.travel(chain.pieces[k]).1].key
    }

    /// The key of the arc that joins the piece `k` of `chain` to the next one: `Corner` from both, or from the only
    /// piece of a chain that closes with itself, with the rank of the piece `k`, as a piece ends at one corner of its
    /// chain.
    fn arc_key(&self, chain: &Chain, k: usize) -> DerivedKey {
        let next = (k + 1) % chain.pieces.len();
        let ends = self.key_of(chain, k);
        let mut sources = ends.sources.clone();
        if next != k {
            sources.extend(self.key_of(chain, next).sources.iter().cloned());
        }
        DerivedKey::of_rank(Token::Corner, sources, ends.rank)
    }

    /// The keys of everything the corners of `chains` bring into the yield at which one point becomes several: those
    /// an arc closes, and the ends at which others meet.
    ///
    /// # Cost
    /// O(corners).
    fn join_keys(&self, chains: &[MovedChain]) -> JoinKeys {
        let mut keys = Vec::new();
        for MovedChain { chain, rounded, .. } in chains {
            for k in (0..rounded.len()).filter(|&k| rounded[k]) {
                let corner = self.corner_key(chain, k);
                keys.extend([
                    self.arc_key(chain, k),
                    corner.in_role(Token::Center),
                    corner.in_role(Token::Mid),
                    self.key_of(chain, k).in_role(Token::End),
                    self.key_of(chain, (k + 1) % rounded.len()).in_role(Token::Start),
                ]);
            }
            if chain.meets_others[0] {
                keys.push(self.key_of(chain, 0).in_role(Token::Start));
            }
            if chain.meets_others[1] {
                keys.push(self.key_of(chain, rounded.len() - 1).in_role(Token::End));
            }
        }
        JoinKeys(keys)
    }

    /// The endpoint indices of an entity that participates in a chain through shared points.
    fn ends_of(&self, entity: usize) -> Option<(usize, usize)> {
        self.entities[entity].geometry.ends()
    }

    /// Whether the entity is a closed curve that is a chain on its own: every one but a circle, which stays one.
    fn is_chain_alone(&self, entity: usize) -> bool {
        match &self.entities[entity].geometry {
            EntityGeometry::Ellipse(_)
            | EntityGeometry::InterpolatingSpline(_)
            | EntityGeometry::ControlPointSpline(_)
            | EntityGeometry::FixedCurve(_) => self.ends_of(entity).is_none(),
            EntityGeometry::Point(_)
            | EntityGeometry::Line(_)
            | EntityGeometry::Circle(_)
            | EntityGeometry::Arc(_)
            | EntityGeometry::EllipticalArc(_)
            | EntityGeometry::Conic(_)
            | EntityGeometry::Text(_)
            | EntityGeometry::FixedPlane(_) => false,
        }
    }

    /// The chains in order of their first entities, open chains from their free ends before closed ones.
    fn chains(&self) -> Vec<Chain> {
        let mut at: Vec<Vec<usize>> = vec![Vec::new(); self.points.len()];
        for e in 0..self.entities.len() {
            if let Some((start, end)) = self.ends_of(e) {
                at[start].push(e);
                at[end].push(e);
            }
        }
        let mut visited = vec![false; self.entities.len()];
        let mut chains = Vec::new();
        let walk = |first: Piece, visited: &mut Vec<bool>| {
            let mut pieces = vec![first];
            visited[first.entity] = true;
            let mut closed = false;
            loop {
                let last = *pieces.last().expect("a chain has a piece");
                let (start, end) = self
                    .ends_of(last.entity)
                    .expect("a chain walked from an end holds pieces with endpoints");
                let point = if last.reversed { start } else { end };
                let first_start = {
                    let (s, e) = self
                        .ends_of(first.entity)
                        .expect("a chain walked from an end holds pieces with endpoints");
                    if first.reversed { e } else { s }
                };
                if at[point].len() != 2 {
                    break;
                }
                let next = at[point][usize::from(at[point][0] == last.entity)];
                if next == first.entity && point == first_start {
                    closed = true;
                    break;
                }
                if visited[next] {
                    break;
                }
                visited[next] = true;
                let (next_start, _) = self
                    .ends_of(next)
                    .expect("a chain walked from an end holds pieces with endpoints");
                pieces.push(Piece {
                    entity: next,
                    reversed: next_start != point,
                });
            }
            let last = *pieces.last().expect("a chain has a piece");
            let ends = [self.travel(first).0, self.travel(last).1];
            Chain {
                meets_others: ends.map(|point| at[point].len() > 2),
                pieces,
                closed,
            }
        };
        for e in 0..self.entities.len() {
            let Some((start, end)) = self.ends_of(e) else {
                continue;
            };
            if visited[e] {
                continue;
            }
            if at[start].len() != 2 {
                chains.push(walk(
                    Piece {
                        entity: e,
                        reversed: false,
                    },
                    &mut visited,
                ));
            } else if at[end].len() != 2 {
                chains.push(walk(
                    Piece {
                        entity: e,
                        reversed: true,
                    },
                    &mut visited,
                ));
            }
        }
        for e in 0..self.entities.len() {
            if self.is_chain_alone(e) {
                chains.push(Chain {
                    pieces: vec![Piece {
                        entity: e,
                        reversed: false,
                    }],
                    closed: true,
                    meets_others: [false; 2],
                });
            } else if self.ends_of(e).is_some() && !visited[e] {
                chains.push(walk(
                    Piece {
                        entity: e,
                        reversed: false,
                    },
                    &mut visited,
                ));
            }
        }
        chains
    }

    /// The position of point `i`.
    fn at(&self, i: usize) -> Vec3 {
        self.points[i].position
    }

    /// The start and the end of a piece in the direction of its chain, by their indices.
    fn travel(&self, piece: Piece) -> (usize, usize) {
        let (start, end) = self
            .ends_of(piece.entity)
            .expect("a chain walked from an end holds pieces with endpoints");
        if piece.reversed { (end, start) } else { (start, end) }
    }

    /// `chain` with its Curves moved by `distance` with round joins ([`GeometricAlgorithmsChain::offset_in`]), to the
    /// side the module names by the areas in `strips`.
    ///
    /// # Errors
    /// [`SketchError::NotOffsettable`] as [`Derived::offset`].
    fn moved_chain(&self, chain: Chain, distance: f64, strips: &[Strip]) -> Result<MovedChain, SketchError> {
        let n = chain.pieces.len();
        let refused = |i: usize| SketchError::NotOffsettable(source_of(self.key_of(&chain, i)));
        let pieces = chain
            .pieces
            .iter()
            .enumerate()
            .map(|(i, &p)| {
                let geometry = self.entities[p.entity].geometry.map(|&k| self.at(k));
                let placed = placed_curve(&geometry).ok().flatten().ok_or_else(|| refused(i))?;
                if [placed.t0, placed.t1]
                    .into_iter()
                    .any(|t| placed.curve.derivative(t).normalized().is_none())
                {
                    return Err(refused(i));
                }
                Ok(ChainPiece::new(placed.curve, placed.t0, placed.t1, p.reversed))
            })
            .collect::<Result<Vec<ChainPiece>, SketchError>>()?;
        let side = if chain.closed {
            let size = pieces
                .iter()
                .fold(Box3::empty(), |bounds, p| {
                    bounds.union(&p.curve.bounding_box(p.t0, p.t1))
                })
                .diagonal();
            let arcs: Vec<_> = pieces
                .iter()
                .map(|p| PlanarPiece {
                    curve: &p.curve,
                    t0: p.t0,
                    t1: p.t1,
                    reversed: p.reversed,
                })
                .collect();
            let corners: Vec<_> = pieces.iter().map(ChainPiece::start).collect();
            let boundary = PlanarLoop {
                pieces: &arcs,
                corners: &corners,
            };
            let area = boundary
                .signed_area(Vec3::Z, CONSTRAINT_TARGET * size)
                .map_err(|_| refused(0))?;
            match area_sense(area, size) {
                Comparison::Greater => -distance,
                Comparison::Less => distance,
                Comparison::Within => return Err(refused(0)),
            }
        } else {
            self.away(&chain, distance, strips)
        };
        // The plane of the sketch, in whose coordinates a yield lies.
        let plane = Plane::new(Frame::WORLD);
        let moved = CurveChain::new(pieces, chain.closed)
            .offset_in(&plane, side, Join::Round)
            .map_err(|e| match e {
                ChainOffsetError::NotRegular { piece } | ChainOffsetError::Vanishes { piece } => refused(piece),
                ChainOffsetError::NoCrossing { corner } | ChainOffsetError::Reverses { corner } => {
                    refused((corner + 1) % n)
                }
            })?;
        let mut rounded = vec![false; n];
        for m in &moved {
            if let MovedFrom::Corner(k) = m.from {
                rounded[k] = true;
            }
        }
        Ok(MovedChain { chain, moved, rounded })
    }

    /// Adds a moved chain to `out`, keyed as the module describes: the pieces first, then the arcs at the corners.
    fn yield_chain(&self, moved: &MovedChain, keys: &JoinKeys, out: &mut Derived) {
        let MovedChain { chain, moved, rounded } = moved;
        let n = chain.pieces.len();
        let key_of = |i: usize| self.key_of(chain, i);
        for m in moved {
            let MovedFrom::Piece(i) = m.from else {
                continue;
            };
            // A moved Curve has its own image on the Faces. Its source's exact lift belongs only to the source.
            let fixed = |ends| {
                EntityGeometry::FixedCurve(FixedCurveEntity {
                    curve: Arc::new(m.piece.curve.clone()),
                    t0: m.piece.t0,
                    t1: m.piece.t1,
                    ends,
                    on_faces: None,
                })
            };
            if self.ends_of(chain.pieces[i].entity).is_none() {
                out.entity(key_of(i).clone(), fixed(None));
                continue;
            }
            let (start, end) = self.travel(chain.pieces[i]);
            let before = if i == 0 {
                chain.closed.then(|| n - 1)
            } else {
                Some(i - 1)
            };
            let start_key = if before.map_or(chain.meets_others[0], |k| rounded[k]) {
                keys.settled(key_of(i).in_role(Token::Start))
            } else {
                self.points[start].key.clone()
            };
            let end_key = if rounded[i] || (i == n - 1 && chain.meets_others[1]) {
                keys.settled(key_of(i).in_role(Token::End))
            } else {
                self.points[end].key.clone()
            };
            let start = out.point(start_key, m.start);
            let end = out.point(end_key, m.end);
            let source = &self.entities[chain.pieces[i].entity].geometry;
            if !matches!(source, EntityGeometry::Line(_) | EntityGeometry::Arc(_)) {
                let ends = if m.piece.reversed { [end, start] } else { [start, end] };
                out.entity(key_of(i).clone(), fixed(Some(ends)));
                continue;
            }
            let geometry = match &m.piece.curve {
                Curve::Line(_) => EntityGeometry::Line(LineEntity { start, end }),
                Curve::Circle(c) => {
                    let entity = chain.pieces[i].entity;
                    let arc = source.arc();
                    let center = out.point(self.center_key(entity, arc.center), c.frame().origin());
                    let mid = out.point(self.mid_key(entity, arc.mid), middle(&m.piece));
                    EntityGeometry::Arc(ArcEntity {
                        center,
                        start,
                        mid,
                        end,
                    })
                }
                Curve::Ellipse(_) | Curve::Nurbs(_) | Curve::Surface(_) => {
                    panic!("a line moved in its plane is a line, an arc moved there an arc about its centre")
                }
            };
            out.entity(key_of(i).clone(), geometry);
        }
        for m in moved {
            let MovedFrom::Corner(k) = m.from else {
                continue;
            };
            let Curve::Circle(c) = &m.piece.curve else {
                panic!("a round join is an arc about its corner")
            };
            let corner = self.corner_key(chain, k);
            let center = out.point(keys.settled(corner.in_role(Token::Center)), c.frame().origin());
            let mid = out.point(keys.settled(corner.in_role(Token::Mid)), middle(&m.piece));
            let start = out.point(keys.settled(key_of(k).in_role(Token::End)), m.start);
            let end = out.point(keys.settled(key_of((k + 1) % n).in_role(Token::Start)), m.end);
            out.entity(
                keys.settled(self.arc_key(chain, k)),
                EntityGeometry::Arc(ArcEntity {
                    center,
                    start,
                    mid,
                    end,
                }),
            );
        }
    }

    /// The key of the centre of the offset of `entity`, an arc or a circle about the point `center`: that of the point
    /// where only centres lie there, else `Center` by the entity. A curve that ends in the centre of another one moves
    /// away from it.
    ///
    /// # Cost
    /// O(entities).
    fn center_key(&self, entity: usize, center: usize) -> DerivedKey {
        match self.ends_at(center) || self.middles_at(center).next().is_some() {
            true => self.entities[entity].key.in_role(Token::Center),
            false => self.points[center].key.clone(),
        }
    }

    /// The key of the middle of the offset of `entity`, an arc with its middle at the point `mid`: that of the point
    /// where nothing else has it, else `Mid` by the entity.
    ///
    /// # Cost
    /// O(entities).
    fn mid_key(&self, entity: usize, mid: usize) -> DerivedKey {
        let is_center = self.entities.iter().any(|e| e.geometry.center() == Some(&mid));
        match self.ends_at(mid) || is_center || self.middles_at(mid).any(|other| other != entity) {
            true => self.entities[entity].key.in_role(Token::Mid),
            false => self.points[mid].key.clone(),
        }
    }

    /// Whether a curve ends at the point.
    fn ends_at(&self, point: usize) -> bool {
        (0..self.entities.len()).any(|e| {
            self.ends_of(e)
                .is_some_and(|(start, end)| [start, end].contains(&point))
        })
    }

    /// The arcs with their middle at the point.
    fn middles_at(&self, point: usize) -> impl Iterator<Item = usize> + '_ {
        let entities = self.entities.iter().enumerate();
        entities.filter_map(move |(e, entity)| match &entity.geometry {
            EntityGeometry::Arc(arc) if arc.mid == point => Some(e),
            _ => None,
        })
    }
}

/// The point in the middle of the range of `piece`: for an arc the point that fixes its sense.
fn middle(piece: &ChainPiece) -> Vec3 {
    piece.curve.eval((piece.t0 + piece.t1) / 2.0)
}

/// The source an entity of a yield is named after, for an error.
fn source_of(key: &DerivedKey) -> Name {
    key.sources
        .first()
        .cloned()
        .expect("every key of an entity of a yield names a source")
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_1_SQRT_2 as HALF_SQRT2;

    use pm_geometry::{CubicEnds, CurveEval};

    use super::*;
    use crate::entity::EntityGeometry as G;
    use crate::entity::{
        ConicEntity, ControlPointSplineEntity, EllipseEntity, EllipticalArcEntity, InterpolatingSplineEntity,
    };
    use crate::test_support::sample_text;
    use crate::text::TextEntity;

    /// A name of an object of the model, made up for the tests.
    fn model(number: u32) -> Name {
        Name::numbered(None, Token::Import, number)
    }

    fn key(number: u32) -> DerivedKey {
        DerivedKey::new(Token::Projected, vec![model(number)])
    }

    /// A yield of lines through `corners` (points 1, 2, …, lines 101, 102, …), closed if asked.
    fn polyline(corners: &[(f64, f64)], closed: bool) -> Derived {
        let mut d = Derived::default();
        for (i, &(x, y)) in corners.iter().enumerate() {
            d.point(key(1 + i as u32), Vec3::new(x, y, 0.0));
        }
        let n = corners.len();
        for i in 0..if closed { n } else { n - 1 } {
            d.entity(
                key(101 + i as u32),
                G::Line(LineEntity {
                    start: i,
                    end: (i + 1) % n,
                }),
            );
        }
        d
    }

    fn position(d: &Derived, key: &DerivedKey) -> Vec3 {
        d.points
            .iter()
            .find(|p| p.key == *key)
            .map(|p| p.position)
            .expect("a point with the key")
    }

    fn near(a: Vec3, b: Vec3) -> bool {
        a.coincides(b, 1e-9)
    }

    const SQUARE: [(f64, f64); 4] = [(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0)];

    /// The area `area` beside the line `line` of [`polyline`] at its middle, in the direction `into`.
    fn beside(d: &Derived, area: usize, line: usize, into: Vec3) -> AreaBeside {
        let G::Line(l) = &d.entities[line].geometry else {
            panic!("a line")
        };
        AreaBeside {
            area,
            key: d.entities[line].key.clone(),
            at: (d.at(l.start) + d.at(l.end)) * 0.5,
            into,
            reach: 3.0,
        }
    }

    /// How far to the left of the first line of [`polyline`] its offset by 1 lies: 1 or −1.
    fn to_the_left(d: &Derived, beside: &[AreaBeside]) -> f64 {
        let offset = d.offset(1.0, beside).expect("offsets");
        let line = |d: &Derived| match &d.entities[0].geometry {
            G::Line(l) => [d.at(l.start), d.at(l.end)],
            other => panic!("a line, got {other:?}"),
        };
        let ([a, b], [moved, _]) = (line(d), line(&offset));
        let along = (b - a).normalized().expect("a line has a direction");
        along.cross(moved - a).z.round()
    }

    #[test]
    fn an_open_chain_moves_away_from_the_first_area_that_lies_on_one_side_of_it() {
        // An L along x and then along y; its left is above and before it.
        let chain = polyline(&[(0.0, 0.0), (4.0, 0.0), (4.0, 3.0)], false);
        let (inside, outside) = ([Vec3::Y, -Vec3::X], [-Vec3::Y, Vec3::X]);
        let along = |area: usize, into: [Vec3; 2]| [0, 1].map(|line| beside(&chain, area, line, into[line]));
        // Without an area to the left, and away from the area otherwise.
        assert_eq!(to_the_left(&chain, &[]), 1.0);
        assert_eq!(to_the_left(&chain, &along(0, inside)), -1.0);
        assert_eq!(to_the_left(&chain, &along(0, outside)), 1.0);
        // Of an area on either side, the first taken decides, whatever the order they are given in.
        let both = [along(1, outside), along(0, inside)].concat();
        assert_eq!(to_the_left(&chain, &both), -1.0);
        let both = [along(1, inside), along(0, outside)].concat();
        assert_eq!(to_the_left(&chain, &both), 1.0);
        // An area seen edge-on lies on neither side, nor does one on both sides of a seam: the next decides.
        let edge_on = along(0, [Vec3::X, Vec3::ZERO]);
        let seam = [along(0, inside), along(0, outside)].concat();
        for first in [edge_on.to_vec(), seam] {
            assert_eq!(to_the_left(&chain, &first), 1.0);
            assert_eq!(to_the_left(&chain, &[first, along(1, inside).to_vec()].concat()), -1.0);
        }
        // An area beside one line of the chain decides for all of it.
        assert_eq!(to_the_left(&chain, &[beside(&chain, 0, 1, -Vec3::X)]), -1.0);
        // Of an area on different sides along the chain, that along the longer line decides.
        let mixed = [beside(&chain, 0, 0, -Vec3::Y), beside(&chain, 0, 1, -Vec3::X)];
        assert_eq!(to_the_left(&chain, &mixed), 1.0);
    }

    #[test]
    fn the_direction_in_which_a_chain_is_drawn_does_not_turn_its_side_over_beside_an_area() {
        for corners in [[(0.0, 0.0), (4.0, 0.0)], [(4.0, 0.0), (0.0, 0.0)]] {
            let line = polyline(&corners, false);
            let below = beside(&line, 0, 0, -Vec3::Y);
            let moved = line.offset(1.0, &[below]).expect("offsets");
            assert!(
                moved.points.iter().all(|p| (p.position.y - 1.0).abs() < 1e-9),
                "{moved:?}"
            );
        }
    }

    #[test]
    fn an_area_of_which_less_than_the_resolution_is_seen_has_no_side() {
        let line = polyline(&[(0.0, 0.0), (4.0, 0.0)], false);
        let of = |seen: f64, reach: f64, area: usize| AreaBeside {
            reach,
            ..beside(&line, area, 0, Vec3::Y * (seen / reach))
        };
        // As wide as it is, what is seen of it in all counts: less than the resolution to the left is no side, so the
        // offset stays to the left, or goes away from the next area.
        for reach in [0.01, 1.0, 40.0, 1000.0] {
            let noise = of(LINEAR_RESOLUTION / 2.0, reach, 0);
            assert_eq!(to_the_left(&line, std::slice::from_ref(&noise)), 1.0, "reach {reach}");
            let next = of(-reach, reach, 1);
            assert_eq!(to_the_left(&line, &[noise.clone(), next]), 1.0, "reach {reach}");
            let next = of(reach, reach, 1);
            assert_eq!(to_the_left(&line, &[noise, next]), -1.0, "reach {reach}");
            let seen = of(LINEAR_RESOLUTION * 4.0, reach, 0);
            assert_eq!(to_the_left(&line, &[seen]), -1.0, "reach {reach}");
        }
        // An area no wider than the resolution has no side at all.
        let sliver = of(LINEAR_RESOLUTION / 2.0, LINEAR_RESOLUTION / 2.0, 0);
        assert_eq!(to_the_left(&line, &[sliver]), 1.0);
    }

    #[test]
    fn an_area_beside_a_closed_chain_does_not_turn_it() {
        let square = polyline(&SQUARE, true);
        for into in [Vec3::Y, -Vec3::Y] {
            let offset = square.offset(1.0, &[beside(&square, 0, 0, into)]).expect("offsets");
            assert_eq!(offset, square.offset(1.0, &[]).expect("offsets"), "outward");
        }
    }

    #[test]
    fn an_area_beside_a_piece_of_a_curve_counts_at_the_piece_it_is_nearest_to() {
        // One edge in two pieces that lie apart, ranked, each a chain of its own; the area lies above the second.
        let mut d = Derived::default();
        let mut keys = Vec::new();
        for (rank, x) in [(1, 0.0), (2, 10.0)] {
            let start = d.point(key(10 * rank), Vec3::X * x);
            let end = d.point(key(10 * rank + 1), Vec3::X * (x + 4.0));
            keys.push(DerivedKey::ranked(Token::Projected, vec![model(100)], rank));
            d.entity(keys[rank as usize - 1].clone(), G::Line(LineEntity { start, end }));
        }
        let above = AreaBeside {
            area: 0,
            key: keys[0].clone(),
            at: Vec3::X * 12.0,
            into: Vec3::Y,
            reach: 3.0,
        };
        let offset = d.offset(1.0, &[above]).expect("offsets");
        assert!(
            near(position(&offset, &key(10)), Vec3::Y),
            "to the left without an area"
        );
        assert!(
            near(position(&offset, &key(20)), Vec3::new(10.0, -1.0, 0.0)),
            "away from it"
        );
    }

    #[test]
    fn pieces_of_one_entity_keep_their_own_ends_and_corners() {
        // Line 101 bounds two squares side by side with a gap between them, a piece of it each, and line 102 both on
        // top, so that the corners at the lower right are between the same two entities.
        let mut d = Derived::default();
        let piece = |number: u32, rank: u32| DerivedKey::ranked(Token::Projected, vec![model(number)], rank);
        let across = [103, 104];
        for (i, x) in [(0, 0.0), (1, 10.0)] {
            let at = [(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0)];
            let corners: Vec<usize> = (0..4)
                .map(|k| d.point(key(4 * i + k), Vec3::new(x + at[k as usize].0, at[k as usize].1, 0.0)))
                .collect();
            let sides = [
                piece(101, i + 1),
                piece(105, i + 1),
                piece(102, i + 1),
                key(across[i as usize]),
            ];
            for (k, side) in sides.into_iter().enumerate() {
                let (start, end) = (corners[k], corners[(k + 1) % 4]);
                d.entity(side, G::Line(LineEntity { start, end }));
            }
        }
        let offset = d.offset(1.0, &[]).expect("offsets");
        assert_eq!(
            offset.entities.len(),
            16,
            "a line per side and an arc per corner of both"
        );
        for (i, x) in [(0, 0.0), (1, 10.0)] {
            let side = piece(101, i + 1);
            let [start, end] = [Token::Start, Token::End].map(|role| position(&offset, &side.in_role(role)));
            assert!(
                near(start, Vec3::new(x, -1.0, 0.0)) && near(end, Vec3::new(x + 4.0, -1.0, 0.0)),
                "{i}"
            );
        }
        let corner = |a: u32, b: u32, rank: u32| DerivedKey::of_rank(Token::Corner, vec![model(a), model(b)], rank);
        let has = |key: &DerivedKey| offset.entities.iter().any(|e| e.key == *key);
        assert!(
            has(&corner(101, 105, 1)) && has(&corner(101, 105, 2)),
            "two between the same sides"
        );
        assert!(
            has(&corner(102, 103, NO_RANK)) && has(&corner(102, 104, NO_RANK)),
            "one each"
        );
    }

    #[test]
    fn a_square_moved_outward_gets_arcs_at_its_corners() {
        let offset = polyline(&SQUARE, true).offset(1.0, &[]).expect("offsets");
        let lines = offset
            .entities
            .iter()
            .filter(|e| matches!(e.geometry, G::Line(_)))
            .count();
        let arcs: Vec<_> = offset
            .entities
            .iter()
            .filter(|e| matches!(e.geometry, G::Arc(_)))
            .collect();
        assert_eq!((lines, arcs.len()), (4, 4));
        // The bottom side lies 1 below, from (0, −1) to (4, −1); the corner arc at (4, 0) is named after both sides.
        let corner = DerivedKey::new(Token::Corner, vec![model(101), model(102)]);
        let arc = arcs
            .iter()
            .find(|e| e.key == corner)
            .expect("the corner of the first two sides");
        let G::Arc(a) = &arc.geometry else { panic!("an arc") };
        assert!(near(offset.points[a.center].position, Vec3::new(4.0, 0.0, 0.0)));
        assert!(near(offset.points[a.start].position, Vec3::new(4.0, -1.0, 0.0)));
        assert!(near(offset.points[a.end].position, Vec3::new(5.0, 0.0, 0.0)));
        assert!((offset.points[a.mid].position.dist(Vec3::new(4.0, 0.0, 0.0)) - 1.0).abs() <= 1e-12);
        assert!(near(
            position(&offset, &DerivedKey::new(Token::End, vec![model(101)])),
            Vec3::new(4.0, -1.0, 0.0)
        ));
    }

    /// The arcs of `offset` that join two pieces, each with its key, where its centre lies and where its other points
    /// do.
    fn joins(offset: &Derived) -> Vec<(DerivedKey, Vec3, [Vec3; 3])> {
        offset
            .entities
            .iter()
            .filter(|e| e.key.role == Token::Corner)
            .map(|e| {
                let G::Arc(a) = &e.geometry else { panic!("an arc") };
                let others = [a.start, a.mid, a.end].map(|i| offset.at(i));
                (e.key.clone(), offset.at(a.center), others)
            })
            .collect()
    }

    #[test]
    fn the_two_corners_of_a_d_get_an_arc_each() {
        // A half disc of radius 5 above its chord: both its corners lie between the same two entities.
        let corner = |rank| DerivedKey::ranked(Token::Corner, vec![model(101), model(102)], rank);
        let mut d = Derived::default();
        let center = d.point(key(1), Vec3::ZERO);
        let right = d.point(corner(1), Vec3::new(5.0, 0.0, 0.0));
        let top = d.point(key(2), Vec3::new(0.0, 5.0, 0.0));
        let left = d.point(corner(2), Vec3::new(-5.0, 0.0, 0.0));
        d.entity(
            key(101),
            G::Arc(ArcEntity {
                center,
                start: right,
                mid: top,
                end: left,
            }),
        );
        d.entity(
            key(102),
            G::Line(LineEntity {
                start: left,
                end: right,
            }),
        );
        let offset = d.offset(0.5, &[]).expect("offsets");
        let joins = joins(&offset);
        let [left, right] = &joins[..] else {
            panic!("two arcs, got {joins:?}")
        };
        for ((_, center, others), at) in [(left, -5.0), (right, 5.0)] {
            assert!(near(*center, Vec3::new(at, 0.0, 0.0)));
            for p in others {
                assert!((p.dist(*center) - 0.5).abs() <= 1e-12 && p.y <= 1e-12, "{p:?}");
            }
        }
        // Their points are told apart by the ranks of the corners; the arcs run from one entity to the other and back.
        for (rank, at) in [(1, 5.0), (2, -5.0)] {
            assert!(near(
                position(&offset, &corner(rank).in_role(Token::Center)),
                Vec3::new(at, 0.0, 0.0)
            ));
        }
        let between = |a, b| DerivedKey::new(Token::Corner, vec![model(a), model(b)]);
        assert_eq!([&left.0, &right.0], [&between(101, 102), &between(102, 101)]);
        // Moved inward both corners stay corners.
        assert_eq!(d.offset(-0.5, &[]).expect("offsets").entities.len(), 2);
    }

    #[test]
    fn a_line_in_two_pieces_ends_at_an_arc_with_each() {
        // A box whose lower side has a notch, so that both of its pieces end at a corner on the outside.
        let corners = [
            (0.0, 0.0),
            (2.0, 0.0),
            (3.0, 1.0),
            (4.0, 0.0),
            (6.0, 0.0),
            (6.0, 4.0),
            (0.0, 4.0),
        ];
        let mut d = polyline(&corners, true);
        let piece = |rank| DerivedKey::ranked(Token::Projected, vec![model(101)], rank);
        d.entities[0].key = piece(1);
        d.entities[3].key = piece(2);
        let offset = d.offset(0.5, &[]).expect("offsets");
        for (role, rank, x) in [
            (Token::Start, 1, 0.0),
            (Token::End, 1, 2.0),
            (Token::Start, 2, 4.0),
            (Token::End, 2, 6.0),
        ] {
            assert!(near(
                position(&offset, &piece(rank).in_role(role)),
                Vec3::new(x, -0.5, 0.0)
            ));
        }
        // Six corners lie on the outside, the one in the notch is cut back; every arc stands about its own corner.
        let joins = joins(&offset);
        assert_eq!(joins.len(), 6);
        for (key, center, others) in &joins {
            assert!(corners.iter().any(|&(x, y)| near(*center, Vec3::new(x, y, 0.0))));
            assert!(others.iter().all(|p| (p.dist(*center) - 0.5).abs() <= 1e-12), "{key:?}");
        }
        // The only object of its role and sources has no rank.
        assert!(joins.iter().all(|(key, ..)| !key.is_ranked()));
    }

    #[test]
    fn a_square_moved_inward_is_cut_back_at_its_corners() {
        let offset = polyline(&SQUARE, true).offset(-1.0, &[]).expect("offsets");
        assert_eq!(offset.entities.len(), 4);
        assert_eq!(offset.points.len(), 4);
        // The corners keep the keys of the corners of the square.
        assert!(near(position(&offset, &key(1)), Vec3::new(1.0, 1.0, 0.0)));
        assert!(near(position(&offset, &key(3)), Vec3::new(3.0, 3.0, 0.0)));
    }

    #[test]
    fn the_sense_of_a_closed_chain_does_not_change_outward() {
        let mut clockwise = SQUARE;
        clockwise.reverse();
        let offset = polyline(&clockwise, true).offset(-1.0, &[]).expect("offsets");
        assert!(near(position(&offset, &key(1)), Vec3::new(1.0, 3.0, 0.0)));
    }

    #[test]
    fn chains_that_end_where_more_than_two_lines_meet_part_there() {
        // Two squares beside each other with one side in common, as two faces with a common edge are yielded.
        let mut d = Derived::default();
        let corners = [
            (0.0, 0.0),
            (10.0, 0.0),
            (10.0, 10.0),
            (0.0, 10.0),
            (-10.0, 10.0),
            (-10.0, 0.0),
        ];
        let nodes: Vec<usize> = (1..)
            .zip(corners)
            .map(|(k, (x, y))| d.point(key(k), Vec3::new(x, y, 0.0)))
            .collect();
        for (k, [a, b]) in (101..).zip([[0, 1], [1, 2], [2, 3], [3, 0], [3, 4], [4, 5], [5, 0]]) {
            let (start, end) = (nodes[a], nodes[b]);
            d.entity(key(k), EntityGeometry::Line(LineEntity { start, end }));
        }
        // Both chains around a square run counterclockwise: to the left is inside, to the right their outer corners are
        // rounded.
        for (distance, rounded) in [(1.0, 0), (-1.0, 4)] {
            let moved = d.offset(distance, &[]).expect("lines");
            assert_eq!(moved.entities.len(), 7 + rounded);
            for e in &moved.entities {
                let EntityGeometry::Line(now) = &e.geometry else {
                    continue;
                };
                let was = d.entities.iter().find(|w| w.key == e.key).expect("a line of the yield");
                let EntityGeometry::Line(was) = &was.geometry else {
                    panic!("a line");
                };
                let (a, b) = (d.points[was.start].position, d.points[was.end].position);
                let along = (b - a).normalized().expect("a side");
                for end in [now.start, now.end] {
                    let off = along.cross(moved.points[end].position - a).z;
                    assert!((off - distance).abs() < 1e-9, "{:?} runs at {off} from its side", e.key);
                }
            }
        }
    }

    #[test]
    fn a_line_in_two_pieces_ends_with_each_where_more_than_two_lines_meet() {
        // Each piece has two more lines at both of its ends, so that each is a chain of its own.
        let mut d = Derived::default();
        let piece = |rank| DerivedKey::ranked(Token::Projected, vec![model(101)], rank);
        let mut numbers = 1..;
        let mut next = || key(numbers.next().expect("a number"));
        for (rank, [from, to]) in [(1, [0.0, 4.0]), (2, [6.0, 10.0])] {
            let [start, end] = [from, to].map(|x| d.point(next(), Vec3::new(x, 0.0, 0.0)));
            d.entity(piece(rank), G::Line(LineEntity { start, end }));
            for (at, x) in [(start, from), (end, to)] {
                for y in [-3.0, 3.0] {
                    let end = d.point(next(), Vec3::new(x, y, 0.0));
                    d.entity(next(), G::Line(LineEntity { start: at, end }));
                }
            }
        }
        let offset = d.offset(0.5, &[]).expect("offsets");
        for (role, rank, x) in [
            (Token::Start, 1, 0.0),
            (Token::End, 1, 4.0),
            (Token::Start, 2, 6.0),
            (Token::End, 2, 10.0),
        ] {
            assert!(near(
                position(&offset, &piece(rank).in_role(role)),
                Vec3::new(x, 0.5, 0.0)
            ));
        }
    }

    #[test]
    fn an_open_chain_moves_to_the_left_of_its_direction() {
        let chain = polyline(&[(0.0, 0.0), (4.0, 0.0), (4.0, 4.0)], false);
        let left = chain.offset(1.0, &[]).expect("offsets");
        // To the left of the first side is up; the corner turns left, so the inside of it is cut back.
        assert!(near(position(&left, &key(1)), Vec3::new(0.0, 1.0, 0.0)));
        assert!(near(position(&left, &key(2)), Vec3::new(3.0, 1.0, 0.0)));
        assert!(near(position(&left, &key(3)), Vec3::new(3.0, 4.0, 0.0)));
        let right = chain.offset(-1.0, &[]).expect("offsets");
        assert_eq!(right.entities.len(), 3, "two sides and the arc around the corner");
    }

    #[test]
    fn a_circle_grows_and_shrinks_and_cannot_vanish() {
        let mut d = Derived::default();
        let c = d.point(key(1), Vec3::new(2.0, 3.0, 0.0));
        d.entity(key(10), G::Circle(CircleEntity { center: c, radius: 2.0 }));
        let grown = d.offset(0.5, &[]).expect("offsets");
        assert!(matches!(grown.entities[0].geometry, G::Circle(CircleEntity { radius, .. }) if radius == 2.5));
        assert_eq!(d.offset(-2.0, &[]), Err(SketchError::NotOffsettable(model(10))));
    }

    #[test]
    fn an_arc_keeps_its_centre_and_a_tangent_neighbour_meets_it_without_a_corner() {
        // A line from (0, 0) to (4, 0), then a quarter circle around (4, 2) up to (6, 2), counterclockwise.
        let mut d = polyline(&[(0.0, 0.0), (4.0, 0.0)], false);
        let center = d.point(key(10), Vec3::new(4.0, 2.0, 0.0));
        let mid = d.point(key(11), Vec3::new(4.0 + 2.0 * HALF_SQRT2, 2.0 - 2.0 * HALF_SQRT2, 0.0));
        let end = d.point(key(12), Vec3::new(6.0, 2.0, 0.0));
        d.entity(
            key(110),
            G::Arc(ArcEntity {
                center,
                start: 1,
                mid,
                end,
            }),
        );
        let offset = d.offset(0.5, &[]).expect("offsets");
        assert_eq!(offset.entities.len(), 2);
        let arc = offset.entities.iter().find(|e| e.key == key(110)).expect("the arc");
        let G::Arc(a) = &arc.geometry else { panic!("an arc") };
        assert!(near(offset.points[a.center].position, Vec3::new(4.0, 2.0, 0.0)));
        assert!(near(offset.points[a.start].position, Vec3::new(4.0, 0.5, 0.0)));
        assert!(near(offset.points[a.end].position, Vec3::new(5.5, 2.0, 0.0)));
        let curve = placed_curve(&arc.geometry.map(|&i| offset.points[i].position))
            .expect("valid")
            .expect("a curve");
        assert!(
            (curve
                .curve
                .eval((curve.t0 + curve.t1) / 2.0)
                .dist(Vec3::new(4.0, 2.0, 0.0))
                - 1.5)
                .abs()
                <= 1e-12
        );
    }

    #[test]
    fn a_point_that_several_curves_use_in_other_ways_becomes_a_point_of_each() {
        // A circle about (0, 0), a line from its centre, an arc about (10, 0) from (15, 0) up to (10, 5), and a line
        // that ends in the middle of that arc.
        let mut d = Derived::default();
        let places = [
            (0.0, 0.0),
            (0.0, 9.0),
            (10.0, 0.0),
            (15.0, 0.0),
            (10.0, 5.0),
            (20.0, 10.0),
        ];
        let points: Vec<usize> = (0..)
            .zip(places)
            .map(|(n, (x, y))| d.point(key(n), Vec3::new(x, y, 0.0)))
            .collect();
        let mid = d.point(key(9), Vec3::new(10.0 + 5.0 * HALF_SQRT2, 5.0 * HALF_SQRT2, 0.0));
        d.entity(
            key(10),
            G::Circle(CircleEntity {
                center: points[0],
                radius: 3.0,
            }),
        );
        let line = |start, end| G::Line(LineEntity { start, end });
        d.entity(key(11), line(points[0], points[1]));
        let (center, start, end) = (points[2], points[3], points[4]);
        d.entity(
            key(12),
            G::Arc(ArcEntity {
                center,
                start,
                mid,
                end,
            }),
        );
        d.entity(key(13), line(mid, points[5]));
        let offset = d.offset(1.0, &[]).expect("offsets");
        let place = |i: usize| offset.points[i].position;
        let of = |n: u32| {
            let entity = offset.entities.iter().find(|e| e.key == key(n)).expect("its offset");
            entity.geometry.map(|&i| place(i))
        };
        let (G::Circle(circle), G::Line(from_center)) = (of(10), of(11)) else {
            panic!("a circle and a line");
        };
        assert!(near(circle.center, Vec3::ZERO));
        assert!(near(from_center.start, Vec3::new(-1.0, 0.0, 0.0)));
        // Counterclockwise, the arc shrinks to its left, about its centre.
        let (G::Arc(arc), G::Line(to_mid)) = (of(12), of(13)) else {
            panic!("an arc and a line");
        };
        assert!(near(arc.center, places_at(places[2])));
        for on in [arc.start, arc.mid, arc.end] {
            assert!((on.dist(arc.center) - 4.0).abs() < 1e-12, "{on:?}");
        }
        assert!((to_mid.start.dist(d.points[mid].position) - 1.0).abs() < 1e-12);
    }

    /// The place at these coordinates.
    fn places_at((x, y): (f64, f64)) -> Vec3 {
        Vec3::new(x, y, 0.0)
    }

    #[test]
    fn an_arc_moved_past_its_centre_cannot_be_offset() {
        let mut d = Derived::default();
        let center = d.point(key(10), Vec3::ZERO);
        let start = d.point(key(1), Vec3::new(1.0, 0.0, 0.0));
        let mid = d.point(key(2), Vec3::new(0.0, 1.0, 0.0));
        let end = d.point(key(3), Vec3::new(-1.0, 0.0, 0.0));
        d.entity(
            key(110),
            G::Arc(ArcEntity {
                center,
                start,
                mid,
                end,
            }),
        );
        // Counterclockwise, the centre lies to the left: moving it 2 to the left passes the centre.
        assert_eq!(d.offset(2.0, &[]), Err(SketchError::NotOffsettable(model(110))));
        assert!(d.offset(-2.0, &[]).is_ok());
    }

    #[test]
    fn a_reversed_fixed_arc_keeps_its_joint_with_the_line_before_it() {
        use pm_geometry::Circle;
        use std::f64::consts::FRAC_PI_2;

        let mut d = polyline(&[(0.0, 0.0), (4.0, 0.0)], false);
        let end = d.point(key(3), Vec3::new(6.0, 2.0, 0.0));
        let frame = Frame::new(Vec3::new(4.0, 2.0, 0.0), -Vec3::Z, Vec3::X).expect("a clockwise arc");
        d.entity(
            key(110),
            G::FixedCurve(FixedCurveEntity {
                curve: Arc::new(Curve::Circle(Circle::new(frame, 2.0))),
                t0: 0.0,
                t1: FRAC_PI_2,
                ends: Some([end, 1]),
                on_faces: None,
            }),
        );
        let offset = d.offset(0.5, &[]).expect("the arc and the line stay tangent");
        let [first, second] = &offset.entities[..] else {
            panic!("no corner arc")
        };
        let (G::Line(line), G::FixedCurve(arc)) = (&first.geometry, &second.geometry) else {
            panic!("line and fixed arc")
        };
        let [a, b] = arc.ends.expect("an open arc");
        assert_eq!(b, line.end);
        assert!(near(offset.at(a), Vec3::new(5.5, 2.0, 0.0)));
        assert!(near(offset.at(b), Vec3::new(4.0, 0.5, 0.0)));
        assert!(near(arc.curve.eval(arc.t0), offset.at(a)));
        assert!(near(arc.curve.eval(arc.t1), offset.at(b)));
        assert!(arc.on_faces.is_none());
        assert_eq!(d.offset(2.0, &[]), Err(SketchError::NotOffsettable(model(110))));
    }

    #[test]
    fn a_closed_fixed_curve_offsets_outward_in_either_direction_without_a_seam_point() {
        use pm_geometry::Ellipse;
        use std::f64::consts::{FRAC_PI_2, TAU};
        let ellipse = Curve::Ellipse(Ellipse::new(Frame::WORLD, 4.0, 2.0));
        for curve in [ellipse.clone(), ellipse.reversed()] {
            let mut d = Derived::default();
            d.entity(
                key(110),
                G::FixedCurve(FixedCurveEntity {
                    curve: Arc::new(curve),
                    t0: 0.0,
                    t1: TAU,
                    ends: None,
                    on_faces: None,
                }),
            );
            for distance in [0.5, -0.5] {
                let offset = d
                    .offset(distance, &[])
                    .expect("inside the smallest radius of curvature");
                assert!(offset.points.is_empty());
                let G::FixedCurve(f) = &offset.entities[0].geometry else {
                    panic!("a closed parallel")
                };
                assert!(f.ends.is_none());
                assert!(
                    f.curve
                        .eval(f.t0)
                        .coincides(f.curve.eval(f.t1), pm_numerics::LINEAR_RESOLUTION)
                );
                assert!((f.curve.eval(0.0).length() - 4.0 - distance).abs() < pm_numerics::LINEAR_RESOLUTION);
                assert!((f.curve.eval(FRAC_PI_2).length() - 2.0 - distance).abs() < pm_numerics::LINEAR_RESOLUTION);
            }
            assert_eq!(d.offset(-1.5, &[]), Err(SketchError::NotOffsettable(model(110))));
        }
    }

    #[test]
    fn a_fixed_curve_that_ends_where_it_starts_is_offset_around_its_corner() {
        use pm_geometry::NurbsCurve;
        // A drop with its corner at the origin, opening to the right, given in either direction.
        let points = [(0.0, 0.0), (6.0, -4.0), (6.0, 4.0), (0.0, 0.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
        let drop = Curve::Nurbs(Arc::new(NurbsCurve::bezier(points.to_vec()).expect("a cubic")));
        for (curve, t0, t1) in [(drop.clone(), 0.0, 1.0), (drop.reversed(), -1.0, 0.0)] {
            let mut d = Derived::default();
            let corner = d.point(key(1), Vec3::ZERO);
            d.entity(
                key(110),
                G::FixedCurve(FixedCurveEntity {
                    curve: Arc::new(curve),
                    t0,
                    t1,
                    ends: Some([corner, corner]),
                    on_faces: None,
                }),
            );
            // Outward an arc about the corner closes it.
            let offset = d.offset(0.5, &[]).expect("a closed chain");
            let [moved, arc] = &offset.entities[..] else {
                panic!("the curve and an arc: {}", offset.entities.len())
            };
            let (G::FixedCurve(f), G::Arc(arc)) = (&moved.geometry, &arc.geometry) else {
                panic!("a fixed curve and an arc")
            };
            let ends = f.ends.expect("it is open");
            assert!(ends[0] != ends[1]);
            let mut meets = [arc.start, arc.end];
            meets.sort();
            let mut ends = ends;
            ends.sort();
            assert_eq!(meets, ends, "the arc runs from one end of the curve to the other");
            assert!(near(offset.at(arc.center), Vec3::ZERO));
            assert!(near(offset.at(arc.mid), Vec3::new(-0.5, 0.0, 0.0)));
            // Inward the curve is cut where it crosses itself: it ends where it starts again.
            let offset = d.offset(-0.5, &[]).expect("a closed chain");
            let [moved] = &offset.entities[..] else {
                panic!("one curve: {}", offset.entities.len())
            };
            let G::FixedCurve(f) = &moved.geometry else {
                panic!("a fixed curve")
            };
            let [a, b] = f.ends.expect("it is open");
            assert_eq!(a, b);
            assert!(
                offset.at(a).x > 0.5 && offset.at(a).y.abs() < 1e-6,
                "{:?}",
                offset.at(a)
            );
            assert_eq!(offset.points.len(), 1);
        }
    }

    /// How far a parallel may lie from its distance: no farther than two places that count as one.
    const FITTED: f64 = LINEAR_RESOLUTION;

    /// Places along the curve of an entity of a yield, its ends among them.
    fn along(d: &Derived, entity: usize) -> Vec<Vec3> {
        const PARTS: usize = 40;
        let placed = placed_curve(&d.entities[entity].geometry.map(|&k| d.at(k)));
        let placed = placed.ok().flatten().expect("a curve");
        let places = pm_numerics::part_bounds(placed.t0, placed.t1, PARTS);
        places.map(|t| placed.curve.eval(t)).collect()
    }

    /// Asserts that the entity of the offset lies at the distance `by` from the curve of the entity of `source`.
    fn assert_parallel(source: &Derived, of: usize, offset: &Derived, entity: usize, by: f64) {
        let placed = placed_curve(&source.entities[of].geometry.map(|&k| source.at(k)));
        let placed = placed.ok().flatten().expect("a curve");
        for place in along(offset, entity) {
            let (_, distance) = placed.curve.project(place, placed.t0, placed.t1);
            assert!(
                (distance - by.abs()).abs() < FITTED,
                "{distance} at {place:?}, not {by}"
            );
        }
    }

    /// One entity of every kind that has a parallel of no kind of its own, on points of its own.
    fn curves() -> Vec<(&'static str, Derived)> {
        type Build = fn(&mut dyn FnMut(f64, f64) -> usize) -> G<usize>;
        let builds: [(&str, Build); 7] = [
            ("ellipse", |at| {
                let (center, major, minor) = (at(0.0, 0.0), at(8.0, 0.0), at(0.0, 5.0));
                G::Ellipse(EllipseEntity { center, major, minor })
            }),
            ("elliptical arc", |at| {
                let (center, major, minor) = (at(0.0, 0.0), at(8.0, 0.0), at(0.0, 5.0));
                let mid = at(8.0 * HALF_SQRT2, 5.0 * HALF_SQRT2);
                G::EllipticalArc(EllipticalArcEntity {
                    center,
                    major,
                    minor,
                    start: major,
                    mid,
                    end: minor,
                })
            }),
            ("conic", |at| {
                let (start, end, apex) = (at(0.0, 0.0), at(20.0, 0.0), at(10.0, 10.0));
                let shoulder = at(10.0, 4.0);
                G::Conic(ConicEntity {
                    start,
                    end,
                    apex,
                    shoulder,
                })
            }),
            ("spline", |at| {
                G::InterpolatingSpline(InterpolatingSplineEntity {
                    points: vec![at(0.0, 0.0), at(10.0, 6.0), at(22.0, 3.0), at(35.0, 12.0)],
                    ends: CubicEnds::Open([None, None]),
                    nodes: None,
                })
            }),
            ("closed spline", |at| {
                G::InterpolatingSpline(InterpolatingSplineEntity {
                    points: vec![at(20.0, 0.0), at(0.0, 15.0), at(-20.0, 0.0), at(0.0, -15.0)],
                    ends: CubicEnds::Closed,
                    nodes: None,
                })
            }),
            ("control points", |at| {
                G::ControlPointSpline(ControlPointSplineEntity {
                    points: vec![at(0.0, 0.0), at(10.0, 12.0), at(20.0, 12.0), at(30.0, 0.0)],
                    degree: 3,
                    closed: false,
                    knots: None,
                })
            }),
            ("closed control points", |at| {
                G::ControlPointSpline(ControlPointSplineEntity {
                    points: vec![at(20.0, 0.0), at(0.0, 20.0), at(-20.0, 0.0), at(0.0, -20.0)],
                    degree: 3,
                    closed: true,
                    knots: None,
                })
            }),
        ];
        let built = builds.into_iter().map(|(name, build)| {
            let (mut d, mut number) = (Derived::default(), 0);
            let geometry = build(&mut |x, y| {
                number += 1;
                d.point(key(number), Vec3::new(x, y, 0.0))
            });
            d.entity(key(100), geometry);
            (name, d)
        });
        built.collect()
    }

    #[test]
    fn a_curve_of_every_kind_has_a_parallel_on_both_sides() {
        for (name, source) in curves() {
            for by in [1.0, -1.0] {
                let offset = source
                    .offset(by, &[])
                    .unwrap_or_else(|e| panic!("{name} by {by}: {e:?}"));
                let [entity] = &offset.entities[..] else {
                    panic!("{name}: one curve gives one parallel")
                };
                assert_eq!(entity.key, key(100), "{name}");
                let G::FixedCurve(parallel) = &entity.geometry else {
                    panic!("{name}: the parallel is a fixed curve")
                };
                assert_parallel(&source, 0, &offset, 0, by);
                // Its ends are those of the source, moved, under their keys; a closed curve has none.
                let ends = source.ends_of(0);
                assert_eq!(parallel.ends.is_some(), ends.is_some(), "{name}");
                assert_eq!(offset.points.len(), if ends.is_some() { 2 } else { 0 }, "{name}");
                for end in ends.into_iter().flat_map(|(a, b)| [a, b]) {
                    let moved = position(&offset, &source.points[end].key);
                    assert!((moved.dist(source.at(end)) - 1.0).abs() < FITTED, "{name}: an end");
                }
            }
        }
    }

    #[test]
    fn a_closed_curve_of_every_kind_grows_by_a_positive_distance() {
        for (name, source) in curves().into_iter().filter(|(_, d)| d.ends_of(0).is_none()) {
            let reach = |d: &Derived| along(d, 0).into_iter().map(Vec3::length).fold(0.0, f64::max);
            let grown = |by: f64| reach(&source.offset(by, &[]).expect("offsets")) - reach(&source);
            assert!((grown(1.0) - 1.0).abs() < 1e-3, "{name}: {}", grown(1.0));
            assert!((grown(-1.0) + 1.0).abs() < 1e-3, "{name}: {}", grown(-1.0));
        }
    }

    #[test]
    fn a_curve_moved_past_its_centre_of_curvature_cannot_be_offset() {
        // The ellipse of the semi-axes 8 and 5 turns with the radius 25/8 at the ends of the longer one.
        let (_, ellipse) = curves().swap_remove(0);
        assert!(ellipse.offset(-3.0, &[]).is_ok());
        assert_eq!(ellipse.offset(-3.2, &[]), Err(SketchError::NotOffsettable(model(100))));
        assert!(ellipse.offset(3.2, &[]).is_ok());
    }

    #[test]
    fn a_chain_of_curves_of_several_kinds_stays_a_chain() {
        // A line, a spline that goes on from it at a corner, and a conic that goes on from that.
        let mut d = Derived::default();
        let mut at = |n, x: f64, y: f64| d.point(key(n), Vec3::new(x, y, 0.0));
        let (a, b, c) = (at(1, -20.0, 0.0), at(2, 0.0, 0.0), at(3, 10.0, 8.0));
        let (e, apex, shoulder) = (at(4, 14.0, 26.0), at(5, 16.0, 16.0), at(6, 14.0, 16.5));
        d.entity(key(11), G::Line(LineEntity { start: a, end: b }));
        d.entity(
            key(12),
            G::InterpolatingSpline(InterpolatingSplineEntity {
                points: vec![b, c],
                ends: CubicEnds::Open([None, None]),
                nodes: None,
            }),
        );
        d.entity(
            key(13),
            G::Conic(ConicEntity {
                start: c,
                end: e,
                apex,
                shoulder,
            }),
        );
        // To the left, the inner side of both corners: cut back at them, each at one point.
        let inner = d.offset(1.0, &[]).expect("offsets");
        assert_eq!((inner.entities.len(), inner.points.len()), (3, 4));
        // To the right each corner gets an arc.
        let outer = d.offset(-1.0, &[]).expect("offsets");
        let is_arc = |e: &&DerivedEntity| matches!(e.geometry, G::Arc(_));
        assert_eq!(
            (outer.entities.len(), outer.entities.iter().filter(is_arc).count()),
            (5, 2)
        );
        for (offset, by) in [(&inner, 1.0), (&outer, -1.0)] {
            for (entity, _) in offset.entities.iter().enumerate().filter(|(_, e)| !is_arc(e)) {
                let of = d.entities.iter().position(|s| s.key == offset.entities[entity].key);
                assert_parallel(&d, of.expect("the source"), offset, entity, by);
            }
        }
    }

    #[test]
    fn a_text_cannot_be_offset() {
        let mut d = Derived::default();
        let (origin, top) = (d.point(key(1), Vec3::ZERO), d.point(key(2), Vec3::Y * 5.0));
        let content = sample_text("A");
        d.entity(key(10), G::Text(TextEntity { origin, top, content }));
        assert_eq!(d.offset(1.0, &[]), Err(SketchError::NotOffsettable(model(10))));
    }
}
