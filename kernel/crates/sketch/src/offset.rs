//! The offset of what a derivation yields (Offset Entities): every chain of lines and arcs moved sideways by a
//! distance, with its corners closed again, and every circle grown or shrunk.
//!
//! **Chains.** Lines and arcs that share an end point form chains; a chain ends where its end point belongs to one
//! entity or to more than two, and a chain whose last entity ends where its first starts is closed. A face converted
//! before yields its loops as closed chains.
//!
//! **Side.** A positive distance moves a closed chain outward, away from the area it encloses (to the right of a chain
//! that runs counterclockwise), and an open chain to the left of its direction (that of its first entity); a negative
//! distance the other way. A circle grows by a positive distance.
//!
//! **Pieces.** A line moves along its normal; an arc keeps its centre and changes its radius. An arc whose radius would
//! not stay above the linear resolution cannot be offset, nor can an ellipse or a spline: their offsets are neither
//! ellipses nor splines through points.
//!
//! **Corners.** Where two neighbours of a chain meet at an angle, their offsets part (on the outside of the corner) or
//! cross (on its inside). Parted pieces are joined by an arc around the corner with the distance as radius, named
//! `Corner` after the two entities, as offsets do in common sketchers; crossing pieces are cut back to their
//! intersection nearest the corner, which takes the place of the corner. Neighbours that meet tangentially need
//! neither.
//!
//! **Keys.** An offset entity keeps the key of its entity; a corner point that stays one point keeps the key of the
//! corner; where an arc joins two pieces, the ends of the pieces are keyed `End` and `Start` by their entities, the
//! centre and the middle of the arc `Center` and `Mid` by the corner.

use std::cmp::Ordering;
use std::f64::consts::TAU;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Frame, representative_up_to};
use pm_naming::{Name, Token};
use pm_numerics::{Box2, Comparison, LINEAR_RESOLUTION, Vec2, Vec3, compare_exact};

use crate::area_sense;
use crate::curve::{arc_sense, beyond_resolution, placed_curve};
use crate::derivation::{Derived, DerivedKey};
use crate::entity::{ArcEntity, CircleEntity, EntityGeometry, LineEntity};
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
}

/// A line or an arc moved sideways, in the direction of its chain.
#[derive(Clone, Copy, Debug)]
enum Moved {
    Line {
        start: Vec3,
        end: Vec3,
    },
    Arc {
        center: Vec3,
        start: Vec3,
        end: Vec3,
        counterclockwise: bool,
    },
}

impl Moved {
    fn start(&self) -> Vec3 {
        match *self {
            Moved::Line { start, .. } | Moved::Arc { start, .. } => start,
        }
    }

    fn end(&self) -> Vec3 {
        match *self {
            Moved::Line { end, .. } | Moved::Arc { end, .. } => end,
        }
    }

    fn set_start(&mut self, at: Vec3) {
        match self {
            Moved::Line { start, .. } | Moved::Arc { start, .. } => *start = at,
        }
    }

    fn set_end(&mut self, at: Vec3) {
        match self {
            Moved::Line { end, .. } | Moved::Arc { end, .. } => *end = at,
        }
    }

    /// The unit tangent in the direction of travel at `at`, a point of the piece.
    fn tangent(&self, at: Vec3) -> Vec2 {
        match *self {
            Moved::Line { start, end } => unit(end.xy() - start.xy()),
            Moved::Arc {
                center,
                counterclockwise,
                ..
            } => {
                let radial = unit(at.xy() - center.xy()).perpendicular();
                if counterclockwise { radial } else { radial * -1.0 }
            }
        }
    }

    /// The geometry of the piece at its positions, for finding where it crosses its neighbour.
    fn geometry(&self) -> EntityGeometry<Vec3> {
        match *self {
            Moved::Line { start, end } => EntityGeometry::Line(LineEntity { start, end }),
            Moved::Arc {
                center,
                start,
                end,
                counterclockwise,
            } => EntityGeometry::Arc(ArcEntity {
                center,
                start,
                mid: arc_middle(center, start, end, counterclockwise),
                end,
            }),
        }
    }
}

/// The unit vector of `v`.
///
/// # Preconditions
/// `v` is not zero: the pieces of a yield are not degenerate.
fn unit(v: Vec2) -> Vec2 {
    v.normalized().expect("the pieces of a yield are not degenerate")
}

/// The point in the middle of the arc around `center` from `start` to `end` in the given sense.
fn arc_middle(center: Vec3, start: Vec3, end: Vec3, counterclockwise: bool) -> Vec3 {
    let z = if counterclockwise { Vec3::Z } else { -Vec3::Z };
    let frame = Frame::new(center, z, start - center).expect("the start of an arc lies off its centre");
    let opening = representative_up_to(frame.local(end).azimuth(), TAU, TAU);
    center + frame.radial(opening / 2.0) * start.dist(center)
}

impl Derived {
    /// The offset of this yield by `distance`, as the module describes: the chains of its lines and arcs moved to the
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
    /// cross nowhere; and with the source of an ellipse, a spline, a text or a fixed curve, which have no offset.
    ///
    /// # Cost
    /// O(entities · points) for the chains and the keys, an intersection of two curves per inner corner.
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
                    | EntityGeometry::InterpolatingSpline(_)
                    | EntityGeometry::ControlPointSpline(_)
                    | EntityGeometry::Text(_)
                    | EntityGeometry::FixedCurve(_)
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
        for chain in self.chains() {
            self.offset_chain(&chain, distance, &mut out)?;
        }
        Ok(out)
    }

    /// The start and end point of a line or an arc, by their indices; empty for other entities (ellipses and splines,
    /// which an offset refuses before it builds chains, among them).
    fn ends_of(&self, entity: usize) -> Option<(usize, usize)> {
        match &self.entities[entity].geometry {
            EntityGeometry::Line(l) => Some((l.start, l.end)),
            EntityGeometry::Arc(a) => Some((a.start, a.end)),
            EntityGeometry::Point(_)
            | EntityGeometry::Circle(_)
            | EntityGeometry::Ellipse(_)
            | EntityGeometry::EllipticalArc(_)
            | EntityGeometry::InterpolatingSpline(_)
            | EntityGeometry::ControlPointSpline(_)
            | EntityGeometry::Text(_)
            | EntityGeometry::FixedCurve(_)
            | EntityGeometry::FixedPlane(_) => None,
        }
    }

    /// The chains of the lines and arcs, in the order of their first entities: open chains from their free ends first,
    /// then the closed ones.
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
                let (start, end) = self.ends_of(last.entity).expect("a chain holds lines and arcs");
                let point = if last.reversed { start } else { end };
                let first_start = {
                    let (s, e) = self.ends_of(first.entity).expect("a chain holds lines and arcs");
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
                let (next_start, _) = self.ends_of(next).expect("a chain holds lines and arcs");
                pieces.push(Piece {
                    entity: next,
                    reversed: next_start != point,
                });
            }
            Chain { pieces, closed }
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
            if self.ends_of(e).is_some() && !visited[e] {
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
        let (start, end) = self.ends_of(piece.entity).expect("a chain holds lines and arcs");
        if piece.reversed { (end, start) } else { (start, end) }
    }

    /// The sense of the signed area a closed chain encloses through the starts and middles of its pieces, by the rule
    /// for areas in the plane of the sketch over the diagonal of their box ([`area_sense`]): `Greater` if it runs
    /// counterclockwise, `Within` if it encloses no area that tells. The polygon has the sense of the chain, which is
    /// all that is asked of it.
    fn orientation(&self, chain: &Chain) -> Comparison {
        let mut corners = Vec::new();
        for &piece in &chain.pieces {
            let (start, _) = self.travel(piece);
            corners.push(self.at(start).xy());
            if let EntityGeometry::Arc(a) = &self.entities[piece.entity].geometry {
                corners.push(self.at(a.mid).xy());
            }
        }
        let size = Box2::from_points(corners.iter().copied()).diagonal();
        area_sense(Vec2::signed_area(corners), size)
    }

    /// A piece moved by `side` times the distance along its left normal (`side` positive: to the left).
    fn moved(&self, piece: Piece, side: f64) -> Result<Moved, SketchError> {
        let (start, end) = self.travel(piece);
        let (a, b) = (self.at(start), self.at(end));
        let entity = &self.entities[piece.entity];
        match &entity.geometry {
            EntityGeometry::Line(_) => {
                let normal = unit(b.xy() - a.xy()).perpendicular().with_z(0.0);
                Ok(Moved::Line {
                    start: a + normal * side,
                    end: b + normal * side,
                })
            }
            EntityGeometry::Arc(arc) => {
                let center = self.at(arc.center);
                let counterclockwise = match arc_sense(a.xy(), self.at(arc.mid).xy(), b.xy()) {
                    Comparison::Greater => true,
                    Comparison::Less => false,
                    Comparison::Within => return Err(SketchError::NotOffsettable(source_of(&entity.key))),
                };
                let radius = a.dist(center);
                // Travelling counterclockwise, the centre lies to the left.
                let moved = if counterclockwise { radius - side } else { radius + side };
                if !beyond_resolution(moved) {
                    return Err(SketchError::NotOffsettable(source_of(&entity.key)));
                }
                let scale = |p: Vec3| center + (p - center) * (moved / radius);
                Ok(Moved::Arc {
                    center,
                    start: scale(a),
                    end: scale(b),
                    counterclockwise,
                })
            }
            EntityGeometry::Point(_)
            | EntityGeometry::Circle(_)
            | EntityGeometry::Ellipse(_)
            | EntityGeometry::EllipticalArc(_)
            | EntityGeometry::InterpolatingSpline(_)
            | EntityGeometry::ControlPointSpline(_)
            | EntityGeometry::Text(_)
            | EntityGeometry::FixedCurve(_)
            | EntityGeometry::FixedPlane(_) => {
                panic!("a chain holds lines and arcs")
            }
        }
    }

    /// Offsets one chain into `out`.
    fn offset_chain(&self, chain: &Chain, distance: f64, out: &mut Derived) -> Result<(), SketchError> {
        let outward = if chain.closed {
            match self.orientation(chain) {
                Comparison::Greater => -1.0,
                Comparison::Less => 1.0,
                Comparison::Within => {
                    let first = &self.entities[chain.pieces[0].entity].key;
                    return Err(SketchError::NotOffsettable(source_of(first)));
                }
            }
        } else {
            1.0
        };
        let side = distance * if chain.closed { outward } else { 1.0 };
        let mut moved = chain
            .pieces
            .iter()
            .map(|&p| self.moved(p, side))
            .collect::<Result<Vec<_>, _>>()?;
        let n = chain.pieces.len();
        let corners = if chain.closed { n } else { n - 1 };
        // Per piece the keys of its start and end in the offset, and the corner arcs to add.
        let mut start_keys: Vec<DerivedKey> = chain
            .pieces
            .iter()
            .map(|&p| self.points[self.travel(p).0].key.clone())
            .collect();
        let mut end_keys: Vec<DerivedKey> = chain
            .pieces
            .iter()
            .map(|&p| self.points[self.travel(p).1].key.clone())
            .collect();
        let mut arcs: Vec<(DerivedKey, Vec3, usize, bool)> = Vec::new();
        // The side the pieces move to, not 0 by the precondition on the distance.
        let left =
            compare_exact(side, 0.0, "the side of an offset as given, not 0 by its precondition") == Ordering::Greater;
        for i in 0..corners {
            let j = (i + 1) % n;
            let corner = self.travel(chain.pieces[i]).1;
            let (end, start) = (moved[i].end(), moved[j].start());
            if end.coincides(start, LINEAR_RESOLUTION) {
                moved[j].set_start(end);
                continue;
            }
            let (key_i, key_j) = (
                &self.entities[chain.pieces[i].entity].key,
                &self.entities[chain.pieces[j].entity].key,
            );
            // The turn of the chain at the corner, the sign of the cross product of the tangents, with the distance
            // as the lever. Within it the tangents are parallel although the ends part: the chain reverses at the
            // corner, and neither an arc nor a cut joins its offsets.
            let turns_left = match moved[j].tangent(start).side_within(
                moved[i].tangent(end).perpendicular(),
                side.abs(),
                LINEAR_RESOLUTION,
            ) {
                Comparison::Greater => true,
                Comparison::Less => false,
                Comparison::Within => return Err(SketchError::NotOffsettable(source_of(key_j))),
            };
            if turns_left == left {
                let at = self
                    .crossing(&moved[i], &moved[j], self.at(corner))
                    .ok_or_else(|| SketchError::NotOffsettable(source_of(key_j)))?;
                moved[i].set_end(at);
                moved[j].set_start(at);
            } else {
                end_keys[i] = role(Token::End, key_i);
                start_keys[j] = role(Token::Start, key_j);
                let mut sources = key_i.sources.clone();
                sources.extend(key_j.sources.iter().cloned());
                arcs.push((DerivedKey::new(Token::Corner, sources), self.at(corner), i, turns_left));
            }
        }
        for (i, piece) in moved.iter().enumerate() {
            let key = self.entities[chain.pieces[i].entity].key.clone();
            let start = out.point(start_keys[i].clone(), piece.start());
            let end = out.point(end_keys[i].clone(), piece.end());
            if piece.start().coincides(piece.end(), LINEAR_RESOLUTION) {
                return Err(SketchError::NotOffsettable(source_of(&key)));
            }
            let geometry = match *piece {
                Moved::Line { .. } => EntityGeometry::Line(LineEntity { start, end }),
                Moved::Arc {
                    center: at,
                    start: a,
                    end: b,
                    counterclockwise,
                } => {
                    let (center_key, mid_key) = self.arc_points(chain.pieces[i].entity);
                    let center = out.point(center_key, at);
                    let mid = out.point(mid_key, arc_middle(at, a, b, counterclockwise));
                    EntityGeometry::Arc(ArcEntity {
                        center,
                        start,
                        mid,
                        end,
                    })
                }
            };
            out.entity(key, geometry);
        }
        // The arc around a corner turns as the chain does there.
        for (key, corner, i, counterclockwise) in arcs {
            let j = (i + 1) % n;
            let (from, to) = (moved[i].end(), moved[j].start());
            let corner_key = &self.points[self.travel(chain.pieces[i]).1].key;
            let center = out.point(role(Token::Center, corner_key), corner);
            let mid = out.point(
                role(Token::Mid, corner_key),
                arc_middle(corner, from, to, counterclockwise),
            );
            let start = out.point(end_keys[i].clone(), from);
            let end = out.point(start_keys[j].clone(), to);
            out.entity(
                key,
                EntityGeometry::Arc(ArcEntity {
                    center,
                    start,
                    mid,
                    end,
                }),
            );
        }
        Ok(())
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
            | EntityGeometry::InterpolatingSpline(_)
            | EntityGeometry::ControlPointSpline(_)
            | EntityGeometry::Text(_)
            | EntityGeometry::FixedCurve(_)
            | EntityGeometry::FixedPlane(_) => {
                panic!("an arc of the chain is an arc of the yield")
            }
        }
    }

    /// The point where two moved neighbours cross nearest to the corner they offset, if they cross.
    fn crossing(&self, a: &Moved, b: &Moved, corner: Vec3) -> Option<Vec3> {
        let (ca, cb) = (placed_curve(&a.geometry()).ok()??, placed_curve(&b.geometry()).ok()??);
        let crossing = ca
            .curve
            .intersect_curve_in_plane(&cb.curve, (ca.t0, ca.t1), (cb.t0, cb.t1), LINEAR_RESOLUTION, Vec3::Z)
            .ok()?;
        crossing.points.iter().map(|p| p.position).min_by(|p, q| {
            compare_exact(
                p.dist(corner),
                q.dist(corner),
                "the nearest of the crossings to the corner: crossings lie apart, a tie keeps the first",
            )
        })
    }
}

/// The key of a point in role `role` taken from the sources of `key`.
fn role(role: Token, key: &DerivedKey) -> DerivedKey {
    DerivedKey::new(role, key.sources.clone())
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
