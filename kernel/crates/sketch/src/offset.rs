//! The offset of what a derivation yields (Offset Entities): chains of lines, arcs and fixed Curves moved by a
//! distance, with its corners closed again, and every circle grown or shrunk.
//!
//! **Chains.** Lines, arcs and fixed Curves that share an end point form chains; a chain ends where its end belongs to
//! one entity or to more than two, and a chain whose last entity ends where its first starts is closed. A face converted
//! before yields its loops as closed chains. A closed fixed Curve is a chain on its own.
//!
//! **Side.** A positive distance moves a closed chain outward, away from the area it encloses (to the right of a chain
//! that runs counterclockwise), and an open chain to the left of its direction (that of its first entity); a negative
//! distance the other way. A circle grows by a positive distance.
//!
//! **Pieces and corners.** A chain is moved as a chain of curves in the plane of the sketch
//! ([`GeometricAlgorithmsChain::offset_in`] with round joins): a line moves along its normal, an arc keeps its centre
//! and changes its radius. A fixed Curve stays fixed, with a fit of its parallel where necessary.
//! Where two neighbours meet at an angle, their offsets part on the outside of the corner and
//! are joined by an arc around the corner with the distance as radius, named `Corner` after the two entities, as
//! offsets do in common sketchers; on its inside they are cut back to their crossing nearest the corner, which takes
//! the place of the corner. Neighbours that meet tangentially need neither. An arc whose radius would not stay above
//! the linear resolution, a piece cut back to nothing, neighbours whose offsets cross nowhere and a chain that runs
//! back at a corner cannot be offset; nor can an ellipse or a spline, whose offsets are neither ellipses nor splines
//! through points.
//!
//! **Keys.** An offset entity keeps the key of its entity; a corner point that stays one point keeps the key of the
//! corner, and so does the free end of a chain. Where one point becomes several, the ends of the pieces are keyed `End`
//! and `Start` by their entities: where an arc joins two pieces, whose centre and middle are keyed `Center` and `Mid`
//! by the corner, and where chains end because more than two entities meet, e.g. at a corner two converted faces share.
//! Where two arcs join the same two entities (the corners of a D), or several pieces of one entity end so, these keys
//! have the rank of the corner or of the piece they are taken from ([`JoinKeys`]).

use std::cmp::Ordering;
use std::sync::Arc;

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{ChainOffsetError, Join, MovedFrom, MovedPiece, PlanarLoop, PlanarPiece};
use pm_geometry::{ChainPiece, Curve, CurveChain, CurveEval, Frame, Plane};
use pm_naming::{NO_RANK, Name, Token};
use pm_numerics::{Box3, CONSTRAINT_TARGET, Comparison, Vec3, compare_exact};

use crate::area_sense;
use crate::curve::{beyond_resolution, placed_curve};
use crate::derivation::{Derived, DerivedKey};
use crate::entity::{ArcEntity, CircleEntity, EntityGeometry, FixedCurveEntity, LineEntity};
use crate::error::SketchError;

/// An entity of a chain, in the direction the chain runs.
#[derive(Clone, Copy, Debug)]
struct Piece {
    /// The entity in the yield.
    entity: usize,
    /// Whether the chain runs against the direction of the entity.
    reversed: bool,
}

/// A chain of lines and arcs.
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
    /// The offset of this yield by `distance`, as chains of lines, arcs and fixed Curves moved to the
    /// side the sign chooses, their corners closed by arcs or cut back, its circles grown or shrunk. Points that no
    /// entity uses, and point entities, are left out.
    ///
    /// # Preconditions
    /// `distance` is finite and not zero; the yield has the invariants of [`Derived`], its entities are not degenerate
    /// and every key of an entity names at least one source.
    ///
    /// # Errors
    /// [`SketchError::NotOffsettable`] with the source of an entity whose offset degenerates: an arc or a circle whose
    /// radius would not stay above the linear resolution, a line cut back to nothing, or neighbours whose offsets
    /// cross nowhere, or a fixed Curve that cannot be moved regularly. An ellipse entity, a spline entity or
    /// text also gives this error.
    ///
    /// # Cost
    /// O(entities · points) for the chains and the keys, an intersection per inner corner, a fit per general Curve.
    pub fn offset(&self, distance: f64) -> Result<Derived, SketchError> {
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
        if let Some(e) = self.entities.iter().find(|e| {
            matches!(
                e.geometry,
                EntityGeometry::Ellipse(_)
                    | EntityGeometry::EllipticalArc(_)
                    | EntityGeometry::Conic(_)
                    | EntityGeometry::InterpolatingSpline(_)
                    | EntityGeometry::ControlPointSpline(_)
                    | EntityGeometry::Text(_)
            )
        }) {
            return Err(SketchError::NotOffsettable(source_of(&e.key)));
        }
        for e in &self.entities {
            if let EntityGeometry::Circle(c) = &e.geometry {
                let radius = c.radius + distance;
                if !beyond_resolution(radius) {
                    return Err(SketchError::NotOffsettable(source_of(&e.key)));
                }
                let center = self.points[c.center].clone();
                let center = out.point(center.key, center.position);
                out.entity(e.key.clone(), EntityGeometry::Circle(CircleEntity { center, radius }));
            }
        }
        let chains = self
            .chains()
            .into_iter()
            .map(|chain| self.moved_chain(chain, distance))
            .collect::<Result<Vec<MovedChain>, SketchError>>()?;
        let keys = self.join_keys(&chains);
        for chain in &chains {
            self.yield_chain(chain, &keys, &mut out);
        }
        Ok(out)
    }

    /// The key of the piece `i` of `chain`.
    fn key_of(&self, chain: &Chain, i: usize) -> &DerivedKey {
        &self.entities[chain.pieces[i].entity].key
    }

    /// The key of the corner at which the piece `k` of `chain` ends.
    fn corner_key(&self, chain: &Chain, k: usize) -> &DerivedKey {
        &self.points[self.travel(chain.pieces[k]).1].key
    }

    /// The key of the arc that joins the piece `k` of `chain` to the next one: `Corner` from both, with the rank of the
    /// piece `k`, as a piece ends at one corner of its chain.
    fn arc_key(&self, chain: &Chain, k: usize) -> DerivedKey {
        let (ends, starts) = (self.key_of(chain, k), self.key_of(chain, (k + 1) % chain.pieces.len()));
        let sources = ends.sources.iter().chain(&starts.sources).cloned().collect();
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
        match &self.entities[entity].geometry {
            EntityGeometry::Line(l) => Some((l.start, l.end)),
            EntityGeometry::Arc(a) => Some((a.start, a.end)),
            EntityGeometry::FixedCurve(f) => f.ends.map(|[a, b]| (a, b)),
            EntityGeometry::Point(_)
            | EntityGeometry::Circle(_)
            | EntityGeometry::Ellipse(_)
            | EntityGeometry::EllipticalArc(_)
            | EntityGeometry::Conic(_)
            | EntityGeometry::InterpolatingSpline(_)
            | EntityGeometry::ControlPointSpline(_)
            | EntityGeometry::Text(_)
            | EntityGeometry::FixedPlane(_) => None,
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
            if let EntityGeometry::FixedCurve(f) = &self.entities[e].geometry
                && f.ends.is_none()
            {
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
    /// side the module names.
    ///
    /// # Errors
    /// [`SketchError::NotOffsettable`] as [`Derived::offset`].
    fn moved_chain(&self, chain: Chain, distance: f64) -> Result<MovedChain, SketchError> {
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
            distance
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
            if matches!(
                self.entities[chain.pieces[i].entity].geometry,
                EntityGeometry::FixedCurve(_)
            ) {
                let ends = if m.piece.reversed { [end, start] } else { [start, end] };
                out.entity(key_of(i).clone(), fixed(Some(ends)));
                continue;
            }
            let geometry = match &m.piece.curve {
                Curve::Line(_) => EntityGeometry::Line(LineEntity { start, end }),
                Curve::Circle(c) => {
                    let (center_key, mid_key) = self.arc_points(chain.pieces[i].entity);
                    let center = out.point(center_key, c.frame().origin());
                    let mid = out.point(mid_key, middle(&m.piece));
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

    /// The keys of the centre and the middle of an arc of this yield.
    fn arc_points(&self, entity: usize) -> (DerivedKey, DerivedKey) {
        match &self.entities[entity].geometry {
            EntityGeometry::Arc(a) => (self.points[a.center].key.clone(), self.points[a.mid].key.clone()),
            EntityGeometry::Point(_)
            | EntityGeometry::Line(_)
            | EntityGeometry::Circle(_)
            | EntityGeometry::Ellipse(_)
            | EntityGeometry::EllipticalArc(_)
            | EntityGeometry::Conic(_)
            | EntityGeometry::InterpolatingSpline(_)
            | EntityGeometry::ControlPointSpline(_)
            | EntityGeometry::Text(_)
            | EntityGeometry::FixedCurve(_)
            | EntityGeometry::FixedPlane(_) => {
                panic!("an arc of the chain is an arc of the yield")
            }
        }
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

    use pm_geometry::CurveEval;

    use super::*;
    use crate::entity::EntityGeometry as G;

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

    #[test]
    fn a_square_moved_outward_gets_arcs_at_its_corners() {
        let offset = polyline(&SQUARE, true).offset(1.0).expect("offsets");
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
        let offset = d.offset(0.5).expect("offsets");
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
        assert_eq!(d.offset(-0.5).expect("offsets").entities.len(), 2);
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
        let offset = d.offset(0.5).expect("offsets");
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
        let offset = polyline(&SQUARE, true).offset(-1.0).expect("offsets");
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
        let offset = polyline(&clockwise, true).offset(-1.0).expect("offsets");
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
            let moved = d.offset(distance).expect("lines");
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
        let offset = d.offset(0.5).expect("offsets");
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
        let left = chain.offset(1.0).expect("offsets");
        // To the left of the first side is up; the corner turns left, so the inside of it is cut back.
        assert!(near(position(&left, &key(1)), Vec3::new(0.0, 1.0, 0.0)));
        assert!(near(position(&left, &key(2)), Vec3::new(3.0, 1.0, 0.0)));
        assert!(near(position(&left, &key(3)), Vec3::new(3.0, 4.0, 0.0)));
        let right = chain.offset(-1.0).expect("offsets");
        assert_eq!(right.entities.len(), 3, "two sides and the arc around the corner");
    }

    #[test]
    fn a_circle_grows_and_shrinks_and_cannot_vanish() {
        let mut d = Derived::default();
        let c = d.point(key(1), Vec3::new(2.0, 3.0, 0.0));
        d.entity(key(10), G::Circle(CircleEntity { center: c, radius: 2.0 }));
        let grown = d.offset(0.5).expect("offsets");
        assert!(matches!(grown.entities[0].geometry, G::Circle(CircleEntity { radius, .. }) if radius == 2.5));
        assert_eq!(d.offset(-2.0), Err(SketchError::NotOffsettable(model(10))));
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
        let offset = d.offset(0.5).expect("offsets");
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
        assert_eq!(d.offset(2.0), Err(SketchError::NotOffsettable(model(110))));
        assert!(d.offset(-2.0).is_ok());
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
        let offset = d.offset(0.5).expect("the arc and the line stay tangent");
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
        assert_eq!(d.offset(2.0), Err(SketchError::NotOffsettable(model(110))));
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
                let offset = d.offset(distance).expect("inside the smallest radius of curvature");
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
            assert_eq!(d.offset(-1.5), Err(SketchError::NotOffsettable(model(110))));
        }
    }

    #[test]
    fn an_ellipse_cannot_be_offset() {
        let mut d = Derived::default();
        let center = d.point(key(1), Vec3::ZERO);
        let major = d.point(key(2), Vec3::new(4.0, 0.0, 0.0));
        let minor = d.point(key(3), Vec3::new(0.0, 2.0, 0.0));
        d.entity(
            key(10),
            G::Ellipse(crate::entity::EllipseEntity { center, major, minor }),
        );
        assert_eq!(d.offset(1.0), Err(SketchError::NotOffsettable(model(10))));
    }
}
