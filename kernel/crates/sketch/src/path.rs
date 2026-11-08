//! Paths for features: chosen entities joined into chains at the points they share, so that a sweep can follow one
//! and a loft can be guided along several.
//!
//! Entities that meet share an end, so the chains follow the ends ([`link_chains`]): two entities are neighbours where
//! their ends lie within the linear resolution, the same point or two that the regions of the sketch join into one
//! node as well ([`joined_points`]), e.g. the ends of lines and arcs a file draws apart by its rounding. Every end may
//! join at most two of the chosen entities; the entities reached from one another form one chain, open (two ends join
//! one entity only) or closed. A closed entity (a circle or an ellipse) is a path only on its own.
//!
//! **Direction:** an open chain starts at the end of its entity with the smallest name (the start of that entity if
//! both of its ends are ends of the chain), a closed chain at the start of its entity with the smallest name and runs
//! along it, so that the same entities give the same path however they were chosen. Whoever needs another start turns
//! it ([`SketchPath::reversed`], [`SketchPath::starting_at`]). Several chains follow each other by the smallest names
//! of their entities.
//!
//! **Cost:** O(e log e) for e entities, one curve per entity.

use pm_geometry::{ChainPiece, CurveChain, link_chains};
use pm_naming::Name;
use pm_numerics::Vec3;

use crate::error::SketchError;
use crate::graph::joined_points;
use crate::id::EntityId;
use crate::sketch::Sketch;

/// Chosen entities as a chain.
///
/// Invariant: every piece of `chain` is a whole entity, in the coordinates of the sketch (z = 0); `entities` has the
/// name of the entity of each piece; `corners[i]` is the point at the start of piece i in the direction of travel (the
/// solved point of the sketch, bit for bit); an open path has one corner more than pieces, the last its end; a closed
/// path of several pieces has as many corners as pieces; a closed path of one closed entity has none. Established by
/// [`Sketch::paths`].
#[derive(Clone, Debug, PartialEq)]
pub struct SketchPath {
    /// The pieces in the direction of travel.
    pub chain: CurveChain,
    /// Per piece the name of its entity, e.g. for the name of what the piece sweeps.
    pub entities: Vec<Name>,
    /// The points between the pieces, see the invariant.
    pub corners: Vec<Vec3>,
}

impl SketchPath {
    /// The same path run the other way.
    ///
    /// # Cost
    /// O(pieces), a clone of every curve.
    pub fn reversed(&self) -> SketchPath {
        let mut corners: Vec<Vec3> = self.corners.iter().rev().copied().collect();
        if self.chain.is_closed() {
            // corners[i] begins piece i: the reversed piece i ends where the original began.
            corners.rotate_right(1);
        }
        SketchPath {
            chain: self.chain.reversed(),
            entities: self.entities.iter().rev().cloned().collect(),
            corners,
        }
    }

    /// The closed path begun at its corner `corner`: the pieces and corners turned round so that it is the first.
    ///
    /// # Preconditions
    /// The path is closed, and `corner` is below the number of its corners.
    ///
    /// # Cost
    /// O(pieces), a clone of every curve.
    pub fn starting_at(&self, corner: usize) -> SketchPath {
        assert!(
            self.chain.is_closed() && corner < self.corners.len(),
            "a closed path of {} corners starts at one of them, got {corner}",
            self.corners.len()
        );
        let mut entities = self.entities.clone();
        let mut corners = self.corners.clone();
        entities.rotate_left(corner);
        corners.rotate_left(corner);
        SketchPath {
            chain: self.chain.starting_at(corner),
            entities,
            corners,
        }
    }
}

impl Sketch {
    /// The chosen entities joined into one chain at the points they share (see the module).
    ///
    /// # Preconditions
    /// Every entity exists in this sketch.
    ///
    /// # Errors
    /// Those of [`Sketch::paths`]; [`SketchError::NotAChain`] with the chosen entities, sorted, if they branch at a
    /// point, fall apart into several chains, or are a closed entity together with others.
    ///
    /// # Cost
    /// See the module.
    pub fn path(&self, entities: &[EntityId]) -> Result<SketchPath, SketchError> {
        let not_a_chain = || {
            let mut names: Vec<Name> = entities.iter().map(|&e| self.entity(e).name.clone()).collect();
            names.sort();
            names.dedup();
            SketchError::NotAChain(names)
        };
        let mut paths = match self.paths(entities) {
            Err(SketchError::NotAChain(_)) => return Err(not_a_chain()),
            found => found?,
        };
        match paths.len() {
            1 => Ok(paths.pop().expect("one path")),
            _ => Err(not_a_chain()),
        }
    }

    /// The chosen entities joined into chains at the points they share, each set of entities reached from one another
    /// one chain (see the module).
    ///
    /// # Preconditions
    /// At least one entity; every entity exists in this sketch.
    ///
    /// # Errors
    /// [`SketchError::WrongEntityKind`] for a point entity; [`SketchError::Degenerate`] for an entity without a valid
    /// curve; [`SketchError::Crowded`] with the entities at ends that lie in a chain of close points, as for the
    /// regions; [`SketchError::NotAChain`] with the entities at an end that joins more than two of them, sorted.
    ///
    /// # Cost
    /// See the module.
    pub fn paths(&self, entities: &[EntityId]) -> Result<Vec<SketchPath>, SketchError> {
        let mut chosen = entities.to_vec();
        chosen.sort_by(|&a, &b| self.entity(a).name.cmp(&self.entity(b).name));
        chosen.dedup();
        assert!(!chosen.is_empty(), "a path consists of at least one entity");
        let mut curves = Vec::with_capacity(chosen.len());
        for &e in &chosen {
            let Some(curve) = self.entity_curve(e)? else {
                return Err(SketchError::WrongEntityKind(self.entity(e).name.clone()));
            };
            curves.push(curve);
        }
        let points: Vec<_> = curves.iter().map(|c| c.start.zip(c.end)).collect();
        let mut ids: Vec<_> = points.iter().flatten().flat_map(|&(s, e)| [s, e]).collect();
        ids.sort();
        ids.dedup();
        let positions: Vec<Vec3> = ids.iter().map(|&p| self.point(p).position).collect();
        let joined = joined_points(&positions);
        let node = |p| joined.node_of[ids.binary_search(&p).expect("an end of a chosen entity")];
        let crowded: Vec<Name> = points
            .iter()
            .enumerate()
            .filter(|(_, p)| {
                p.is_some_and(|(s, e)| {
                    [s, e]
                        .iter()
                        .any(|&q| joined.crowded[ids.binary_search(&q).expect("an end of a chosen entity")])
                })
            })
            .map(|(i, _)| self.entity(chosen[i]).name.clone())
            .collect();
        if !crowded.is_empty() {
            let mut names = crowded;
            names.sort();
            return Err(SketchError::Crowded(names));
        }
        let ends: Vec<_> = points.iter().map(|p| p.map(|(s, e)| (node(s), node(e)))).collect();
        let links = link_chains(&ends).map_err(|branch| {
            let names = branch
                .items
                .iter()
                .map(|&i| self.entity(chosen[i]).name.clone())
                .collect();
            SketchError::NotAChain(names)
        })?;
        Ok(links
            .into_iter()
            .map(|link| {
                let pieces = link
                    .items
                    .iter()
                    .map(|&(i, reversed)| {
                        let c = &curves[i];
                        ChainPiece::new(c.curve.clone(), c.t0, c.t1, reversed)
                    })
                    .collect();
                let point = |i: usize, at_end: bool| {
                    let (start, end) = points[i].expect("an entity of a chain of several has ends");
                    self.point(if at_end { end } else { start }).position
                };
                let mut corners: Vec<Vec3> = Vec::with_capacity(link.items.len() + 1);
                if points[link.items[0].0].is_some() {
                    corners.extend(link.items.iter().map(|&(i, reversed)| point(i, reversed)));
                    if !link.closed {
                        let (last, reversed) = link.items[link.items.len() - 1];
                        corners.push(point(last, !reversed));
                    }
                }
                SketchPath {
                    chain: CurveChain::new(pieces, link.closed),
                    entities: link
                        .items
                        .iter()
                        .map(|&(i, _)| self.entity(chosen[i]).name.clone())
                        .collect(),
                    corners,
                }
            })
            .collect())
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use pm_geometry::ChainPiece;
    use pm_numerics::sqrt;

    use super::*;
    use crate::test_support::{arc, circle, empty, line, point};

    /// Checks the invariant: the corners begin the pieces, and consecutive pieces meet.
    fn check(p: &SketchPath) {
        let pieces = p.chain.pieces();
        let n = pieces.len();
        assert_eq!(p.entities.len(), n);
        for (i, s) in pieces.iter().enumerate() {
            assert!(s.start().dist(p.corners[i]) < 1e-12, "corner {i} begins its piece");
            let next = if p.chain.is_closed() {
                p.corners[(i + 1) % n]
            } else {
                p.corners[i + 1]
            };
            assert!(s.end().dist(next) < 1e-12, "piece {i} ends at the next corner");
        }
        assert_eq!(p.corners.len(), if p.chain.is_closed() { n } else { n + 1 });
    }

    /// Whether each piece runs against its curve.
    fn reversals(p: &SketchPath) -> Vec<bool> {
        p.chain.pieces().iter().map(|s: &ChainPiece| s.reversed).collect()
    }

    #[test]
    fn lines_and_an_arc_drawn_in_any_direction_form_one_open_chain() {
        let mut s = empty();
        let a = point(&mut s, 0.0, 0.0);
        let b = point(&mut s, 0.0, 2.0);
        let c = point(&mut s, 1.0, 3.0);
        let m = point(&mut s, 1.0, 2.0);
        let mid = point(&mut s, 1.0 - sqrt(0.5), 2.0 + sqrt(0.5));
        let d = point(&mut s, 3.0, 3.0);
        let first = line(&mut s, b, a);
        let bend = arc(&mut s, m, c, mid, b);
        let last = line(&mut s, c, d);
        let path = s.path(&[last, bend, first]).expect("a chain");
        check(&path);
        assert!(!path.chain.is_closed());
        assert_eq!(path.chain.pieces().len(), 3);
        assert_eq!(
            path.corners[0],
            Vec3::ZERO,
            "from the open end of the entity with the smallest name"
        );
        assert_eq!(reversals(&path), vec![true, true, false]);
        assert_eq!(path.entities, [first, bend, last].map(|e| s.entity(e).name.clone()));
        assert_eq!(path.chain.corner(1e-9), None, "tangent at both joints");
        let back = path.reversed();
        check(&back);
        assert_eq!(back.corners[0], Vec3::new(3.0, 3.0, 0.0));
        assert_eq!(s.path(&[first, last, bend]), Ok(path), "the same however chosen");
    }

    #[test]
    fn a_closed_chain_starts_at_its_smallest_entity_and_turns_round() {
        let mut s = empty();
        let p = [(0.0, 0.0), (2.0, 0.0), (2.0, 1.0), (0.0, 1.0)].map(|(x, y)| point(&mut s, x, y));
        let lines: Vec<EntityId> = (0..4).map(|i| line(&mut s, p[i], p[(i + 1) % 4])).collect();
        let path = s
            .path(&[lines[2], lines[0], lines[3], lines[1]])
            .expect("a closed chain");
        check(&path);
        assert!(path.chain.is_closed());
        assert_eq!(path.corners[0], Vec3::ZERO);
        let turned = path.starting_at(2);
        check(&turned);
        assert_eq!(turned.corners[0], Vec3::new(2.0, 1.0, 0.0));
        assert_eq!(turned.entities[0], s.entity(lines[2]).name);
        check(&path.reversed());
    }

    #[test]
    fn a_circle_is_a_closed_path_on_its_own() {
        let mut s = empty();
        let m = point(&mut s, 0.0, 0.0);
        let k = circle(&mut s, m, 1.0);
        let path = s.path(&[k]).expect("a ring");
        assert!(path.chain.is_closed() && path.corners.is_empty());
        let piece = &path.chain.pieces()[0];
        assert_eq!(piece.t1 - piece.t0, 2.0 * PI);
        let a = point(&mut s, 1.0, 0.0);
        let b = point(&mut s, 3.0, 0.0);
        let l = line(&mut s, a, b);
        assert!(matches!(s.path(&[k, l]), Err(SketchError::NotAChain(_))));
        let both = s.paths(&[k, l]).expect("two paths");
        assert_eq!(both.len(), 2, "each its own chain");
    }

    #[test]
    fn a_branch_or_a_gap_is_no_chain() {
        let mut s = empty();
        let p = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (1.0, 1.0), (5.0, 5.0)].map(|(x, y)| point(&mut s, x, y));
        let a = line(&mut s, p[0], p[1]);
        let b = line(&mut s, p[1], p[2]);
        let c = line(&mut s, p[1], p[3]);
        let far = line(&mut s, p[3], p[4]);
        assert!(matches!(s.path(&[a, b, c]), Err(SketchError::NotAChain(_))), "a branch");
        assert!(matches!(s.path(&[a, far]), Err(SketchError::NotAChain(_))), "a gap");
        assert!(s.path(&[a, c, far]).is_ok());
    }

    #[test]
    fn ends_within_the_linear_resolution_join_as_in_the_regions() {
        // Two lines whose ends a file wrote 10⁻⁹ apart, two points of the sketch: one chain, as the regions join them.
        let mut s = empty();
        let p = [(0.0, 0.0), (1.0, 0.0), (1.0 + 1e-9, 1e-9), (1.0, 1.0)].map(|(x, y)| point(&mut s, x, y));
        let a = line(&mut s, p[0], p[1]);
        let b = line(&mut s, p[2], p[3]);
        let path = s.path(&[a, b]).expect("one chain");
        assert_eq!(path.chain.pieces().len(), 2);
        assert_eq!(
            path.corners[1],
            Vec3::new(1.0 + 1e-9, 1e-9, 0.0),
            "the start of the second line, as solved"
        );
        // Apart by more than the resolution they are two.
        let q = point(&mut s, 1.0, 1e-3);
        let c = line(&mut s, q, p[3]);
        assert!(matches!(s.path(&[a, c]), Err(SketchError::NotAChain(_))));
    }

    #[test]
    fn entities_that_fall_apart_form_several_paths_but_a_branch_none() {
        let mut s = empty();
        let p =
            [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (1.0, 1.0), (5.0, 5.0), (6.0, 5.0)].map(|(x, y)| point(&mut s, x, y));
        let a = line(&mut s, p[0], p[1]);
        let b = line(&mut s, p[1], p[2]);
        let c = line(&mut s, p[1], p[3]);
        let far = line(&mut s, p[4], p[5]);
        let paths = s.paths(&[far, b, a]).expect("two chains");
        assert_eq!(paths.len(), 2);
        assert_eq!(
            paths[0].entities,
            [a, b].map(|e| s.entity(e).name.clone()),
            "by the smallest names"
        );
        assert_eq!(paths[1].entities, vec![s.entity(far).name.clone()]);
        let mut at_branch = [a, b, c].map(|e| s.entity(e).name.clone()).to_vec();
        at_branch.sort();
        assert_eq!(
            s.paths(&[a, b, c, far]),
            Err(SketchError::NotAChain(at_branch)),
            "the entities at the point"
        );
    }
}
