//! Paths for features: chosen entities joined into one chain, so that a sweep can follow them.
//!
//! Entities that meet share a point, so the chain follows the points: two entities are neighbours where they share an
//! end, exactly, without a tolerance. Every point may join at most two of the chosen entities, and all of them must be
//! reached from one: then they form one open chain (two points join one entity only, its ends) or one closed chain.
//! A closed entity (a circle or an ellipse) is a path only on its own.
//!
//! **Direction:** an open chain starts at the end of the entity with the smallest name, a closed chain at the start of
//! the entity with the smallest name and runs along it, so that the same entities give the same path however they
//! were chosen. Whoever needs another start turns it ([`SketchPath::reversed`], [`SketchPath::starting_at`]).
//!
//! **Cost:** O(e log e) for e entities, one curve per entity.

use std::collections::BTreeMap;

use pm_numerics::Vec3;

use crate::error::SketchError;
use crate::id::{EntityId, SketchPointId};
use crate::loops::SketchSegment;
use crate::sketch::Sketch;

/// Chosen entities as a chain.
///
/// Invariant: at least one segment; `corners[i]` is the point at the start of `segments[i]` in the direction of travel
/// (the solved point of the sketch, bit for bit); an open path has one corner more than segments, the last its end; a
/// closed path of several segments has as many corners as segments; a closed path of one closed entity has none.
/// Established by [`Sketch::path`].
#[derive(Clone, Debug, PartialEq)]
pub struct SketchPath {
    /// The segments in the direction of travel, each a whole entity.
    pub segments: Vec<SketchSegment>,
    /// The points between the segments, see the invariant.
    pub corners: Vec<Vec3>,
    /// The path returns to its start.
    pub closed: bool,
}

impl SketchPath {
    /// The same path run the other way.
    ///
    /// # Cost
    /// O(segments), a clone of every curve.
    pub fn reversed(&self) -> SketchPath {
        let segments = self
            .segments
            .iter()
            .rev()
            .map(|s| SketchSegment {
                reversed: !s.reversed,
                ..s.clone()
            })
            .collect();
        let mut corners: Vec<Vec3> = self.corners.iter().rev().copied().collect();
        if self.closed {
            // corners[i] begins segments[i]: the reversed segment i ends where the original began.
            corners.rotate_right(1);
        }
        SketchPath {
            segments,
            corners,
            closed: self.closed,
        }
    }

    /// The closed path begun at its corner `corner`: the segments and corners turned round so that it is the first.
    ///
    /// # Preconditions
    /// The path is closed, and `corner` is below the number of its corners.
    ///
    /// # Cost
    /// O(segments), a clone of every curve.
    pub fn starting_at(&self, corner: usize) -> SketchPath {
        assert!(
            self.closed && corner < self.corners.len(),
            "a closed path of {} corners starts at one of them, got {corner}",
            self.corners.len()
        );
        let mut segments = self.segments.clone();
        let mut corners = self.corners.clone();
        segments.rotate_left(corner);
        corners.rotate_left(corner);
        SketchPath {
            segments,
            corners,
            closed: true,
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
    /// [`SketchError::WrongEntityKind`] for a point entity; [`SketchError::Degenerate`] for an entity without a valid
    /// curve; [`SketchError::NotAChain`] with the chosen entities, sorted, if they branch at a point, fall apart into
    /// several chains, or are a closed entity together with others.
    ///
    /// # Cost
    /// See the module.
    pub fn path(&self, entities: &[EntityId]) -> Result<SketchPath, SketchError> {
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
        let not_a_chain = || {
            let mut names: Vec<_> = chosen.iter().map(|&e| self.entity(e).name.clone()).collect();
            names.sort();
            SketchError::NotAChain(names)
        };
        if curves.iter().any(|c| c.closed) {
            if curves.len() > 1 {
                return Err(not_a_chain());
            }
            let c = &curves[0];
            return Ok(SketchPath {
                segments: vec![SketchSegment {
                    curve: c.curve.clone(),
                    t0: c.t0,
                    t1: c.t1,
                    reversed: false,
                    entity: self.entity(chosen[0]).name.clone(),
                }],
                corners: Vec::new(),
                closed: true,
            });
        }
        let ends = |i: usize| {
            let c = &curves[i];
            (
                c.start.expect("an open entity has a start"),
                c.end.expect("an open entity has an end"),
            )
        };
        let mut at: BTreeMap<SketchPointId, Vec<usize>> = BTreeMap::new();
        for i in 0..curves.len() {
            let (s, e) = ends(i);
            at.entry(s).or_default().push(i);
            at.entry(e).or_default().push(i);
        }
        if at.values().any(|list| list.len() > 2) {
            return Err(not_a_chain());
        }
        // The start: the end of a chain that belongs to the entity with the smallest name (the start point of that
        // entity if both of its ends are ends of the chain), or the start of the smallest entity if the chain closes.
        let open_end = |i: usize| {
            let (s, e) = ends(i);
            [s, e].into_iter().find(|p| at[p].len() == 1)
        };
        let first_open = (0..curves.len()).find_map(|i| open_end(i).map(|p| (i, p)));
        let closed = first_open.is_none();
        let (mut current, mut point) = first_open.unwrap_or((0, ends(0).0));
        let mut visited = vec![false; curves.len()];
        let mut segments = Vec::with_capacity(curves.len());
        let mut corners = Vec::with_capacity(curves.len() + 1);
        loop {
            visited[current] = true;
            let (s, e) = ends(current);
            let reversed = point == e;
            let c = &curves[current];
            corners.push(self.point(point).position);
            segments.push(SketchSegment {
                curve: c.curve.clone(),
                t0: c.t0,
                t1: c.t1,
                reversed,
                entity: self.entity(chosen[current]).name.clone(),
            });
            point = if reversed { s } else { e };
            match at[&point].iter().find(|&&j| !visited[j]) {
                Some(&next) => current = next,
                None => break,
            }
        }
        if visited.iter().any(|&v| !v) {
            return Err(not_a_chain());
        }
        if !closed {
            corners.push(self.point(point).position);
        }
        Ok(SketchPath {
            segments,
            corners,
            closed,
        })
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use pm_geometry::CurveEval;
    use pm_numerics::sqrt;

    use super::*;
    use crate::test_support::{arc, circle, empty, line, point};

    /// The point at the start or end of a segment in its direction of travel.
    fn start(s: &SketchSegment) -> Vec3 {
        s.curve.eval(if s.reversed { s.t1 } else { s.t0 })
    }

    fn end(s: &SketchSegment) -> Vec3 {
        s.curve.eval(if s.reversed { s.t0 } else { s.t1 })
    }

    /// Checks the invariant: the corners begin the segments, and consecutive segments meet.
    fn check(p: &SketchPath) {
        let n = p.segments.len();
        for (i, s) in p.segments.iter().enumerate() {
            assert!(start(s).dist(p.corners[i]) < 1e-12, "corner {i} begins its segment");
            let next = if p.closed {
                p.corners[(i + 1) % n]
            } else {
                p.corners[i + 1]
            };
            assert!(end(s).dist(next) < 1e-12, "segment {i} ends at the next corner");
        }
        assert_eq!(p.corners.len(), if p.closed { n } else { n + 1 });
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
        assert!(!path.closed);
        assert_eq!(path.segments.len(), 3);
        assert_eq!(
            path.corners[0],
            Vec3::ZERO,
            "from the open end of the entity with the smallest name"
        );
        assert!(path.segments[0].reversed && path.segments[1].reversed && !path.segments[2].reversed);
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
        assert!(path.closed);
        assert_eq!(path.corners[0], Vec3::ZERO);
        let turned = path.starting_at(2);
        check(&turned);
        assert_eq!(turned.corners[0], Vec3::new(2.0, 1.0, 0.0));
        check(&path.reversed());
    }

    #[test]
    fn a_circle_is_a_closed_path_on_its_own() {
        let mut s = empty();
        let m = point(&mut s, 0.0, 0.0);
        let k = circle(&mut s, m, 1.0);
        let path = s.path(&[k]).expect("a ring");
        assert!(path.closed && path.corners.is_empty());
        assert_eq!(path.segments[0].t1 - path.segments[0].t0, 2.0 * PI);
        let a = point(&mut s, 1.0, 0.0);
        let b = point(&mut s, 3.0, 0.0);
        let l = line(&mut s, a, b);
        assert!(matches!(s.path(&[k, l]), Err(SketchError::NotAChain(_))));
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
}
