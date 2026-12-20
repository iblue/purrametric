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

use pm_geometry::{ChainPiece, Curve, CurveChain, JointKind, continued_chain, link_chains};
use pm_naming::Name;
use pm_numerics::{LINEAR_RESOLUTION, Transform, Vec3};

use crate::curve::EntityCurve;
use crate::error::SketchError;
use crate::graph::joined_points;
use crate::id::{EntityId, SketchPointId};
use crate::sketch::{Sketch, SketchSpace};

/// Chosen entities as a chain.
///
/// Invariant: every piece of `chain` is a whole entity, in the coordinates of the sketch (z = 0), or moved from them
/// by a rigid motion ([`SketchPath::transformed`]), or an Edge or a construction Curve piece in space
/// ([`SketchPath::of_chain`]), the pieces of a path joined from several paths each by its own motion
/// ([`SketchPath::joined`]); `entities` has the name of the entity or the piece of a curve of each piece; `directions`
/// the unit direction the frame of a sweep along each piece takes its binormal from, none for a piece without one (see
/// [`Sketch::paths`], [`SketchPath::of_chain`]); `corners[i]` is the point at the start of piece i in the direction of
/// travel (the solved point of the sketch); an open path has one corner more than pieces, the last its end; a closed
/// path of several pieces has as many corners as pieces; a closed path of one piece has none. Established by
/// [`Sketch::paths`] and [`SketchPath::of_chain`].
#[derive(Clone, Debug, PartialEq)]
pub struct SketchPath {
    /// The pieces in the direction of travel.
    pub chain: CurveChain,
    /// Per piece the name of its entity or curve, e.g. for the name of what the piece sweeps.
    pub entities: Vec<Name>,
    /// Per piece the unit direction the frame of a sweep along it takes its binormal from: the normal of a plane it
    /// lies in, the axis of a helix; none for a piece with neither (a spline in space).
    pub directions: Vec<Option<Vec3>>,
    /// The points between the pieces, see the invariant.
    pub corners: Vec<Vec3>,
}

impl SketchPath {
    /// Builds a path in space with the turning axis of each piece as its frame direction.
    ///
    /// # Parameters
    /// - `chain`: a chain in space, open or closed.
    /// - `names`: the sources in chain order.
    ///
    /// # Returns
    /// The named path with the normal of each planar Curve, a perpendicular for each line, the axis of each helix
    /// and no direction for a Curve without an axis at linear resolution.
    ///
    /// # Preconditions
    /// One name per piece.
    ///
    /// # Cost
    /// One axis computation per piece and the construction of [`SketchPath::of_chain`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, CurveChain, Line};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_sketch::SketchPath;
    ///
    /// let chain = CurveChain::single(Curve::Line(Line::new(Vec3::ZERO, Vec3::X)), 0.0, 1.0);
    /// let path = SketchPath::in_space(chain, vec![Name::numbered(None, Token::Line, 1)]);
    /// assert_eq!(path.directions, [Some(Vec3::X.any_perpendicular())]);
    /// ```
    pub fn in_space(chain: CurveChain, names: Vec<Name>) -> SketchPath {
        let directions = chain
            .pieces()
            .iter()
            .map(|p| p.curve.turning_axis(p.t0, p.t1, LINEAR_RESOLUTION))
            .collect();
        Self::of_chain(chain, names, directions)
    }

    /// The path of a chain from outside a sketch, already in space (a construction curve, the images of the entities
    /// of a Surface Sketch), whose pieces are named `names` and whose frames take their binormals from `directions`
    /// (the normal of the plane of a piece, the axis of a helix; none for a piece without one), one each per piece. Its
    /// corners are the starts of its pieces, and of an open chain also the end of its last piece; a closed chain of one
    /// piece has none.
    ///
    /// # Preconditions
    /// One name and one direction per piece; every direction is a unit vector.
    ///
    /// # Cost
    /// Two evaluations of a curve per piece.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{ChainPiece, Curve, CurveChain, Line};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_sketch::SketchPath;
    ///
    /// // Two lines with a corner at (1, 0, 0): two pieces, three corners.
    /// let piece = |from: Vec3, to: Vec3| {
    ///     ChainPiece::new(Curve::Line(Line::new(from, (to - from).normalized().expect("apart"))), 0.0, 1.0, false)
    /// };
    /// let chain = CurveChain::new(vec![piece(Vec3::ZERO, Vec3::X), piece(Vec3::X, Vec3::new(1.0, 1.0, 0.0))], false);
    /// let names = vec![Name::numbered(None, Token::Line, 1), Name::numbered(None, Token::Line, 2)];
    /// let path = SketchPath::of_chain(chain, names, vec![Some(Vec3::Z); 2]);
    /// assert_eq!(path.corners, vec![Vec3::ZERO, Vec3::X, Vec3::new(1.0, 1.0, 0.0)]);
    /// ```
    pub fn of_chain(chain: CurveChain, names: Vec<Name>, directions: Vec<Option<Vec3>>) -> SketchPath {
        let pieces = chain.pieces();
        assert!(
            names.len() == pieces.len() && directions.len() == pieces.len(),
            "a path has a name and a direction per piece"
        );
        let closed = chain.is_closed();
        let mut corners: Vec<Vec3> = match (closed, pieces) {
            (true, [_]) => Vec::new(),
            _ => pieces.iter().map(ChainPiece::start).collect(),
        };
        if !closed {
            corners.push(pieces[pieces.len() - 1].end());
        }
        SketchPath {
            chain,
            entities: names,
            directions,
            corners,
        }
    }

    /// The path of one curve from outside a sketch, already in space, from `t0` to `t1`, named `name`, whose frame
    /// takes its binormal from `direction`: the path of the chain of that one piece ([`SketchPath::of_chain`]).
    ///
    /// # Preconditions
    /// t0 < t1, both finite and in the domain of the curve, which is open over the range; `direction` is a unit vector.
    ///
    /// # Cost
    /// Two evaluations of the curve.
    pub fn of_curve(name: Name, curve: Curve, t0: f64, t1: f64, direction: Option<Vec3>) -> SketchPath {
        SketchPath::of_chain(CurveChain::single(curve, t0, t1), vec![name], vec![direction])
    }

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
            directions: self.directions.iter().rev().copied().collect(),
            corners,
        }
    }

    /// The same path moved by the rigid motion `t`, e.g. from the coordinates of its sketch into space.
    ///
    /// # Preconditions
    /// `t` is a rigid motion.
    ///
    /// # Cost
    /// O(pieces), a clone of every curve.
    pub fn transformed(&self, t: &Transform) -> SketchPath {
        SketchPath {
            chain: self
                .chain
                .similar(t)
                .expect("the curves of a sketch (lines, arcs, ellipses, splines) have images under every motion"),
            entities: self.entities.clone(),
            directions: self.directions.iter().map(|n| n.map(|n| t.apply_vector(n))).collect(),
            corners: self.corners.iter().map(|&c| t.apply_point(c)).collect(),
        }
    }

    /// The open paths `paths`, in common coordinates (e.g. in space, of several sketches), joined into one chain where
    /// their ends lie within `tol` of each other: each end joins at most one end of another path, and every path is
    /// reached from the first. The chain runs as [`link_chains`] links the paths in their order, from the free end of
    /// the first (from its start if both of its ends are free), each path run backwards where it is joined at its end;
    /// it is closed where the last path ends at the start of the first. At a joint the corner of the path before stays.
    ///
    /// # Parameters
    /// - `paths`: the paths, each with at least one piece.
    /// - `tol`: the distance within which two ends are one point, e.g. the linear resolution.
    ///
    /// # Errors
    /// [`SketchError::NotAChain`] with the entities of the paths, sorted, if a path is closed, an end lies within `tol`
    /// of more than one other, or the paths fall apart into several chains.
    ///
    /// # Cost
    /// O(p²) comparisons of the ends of p paths, and a clone of every curve.
    pub fn joined(paths: &[SketchPath], tol: f64) -> Result<SketchPath, SketchError> {
        let not_a_chain = || {
            let mut names: Vec<Name> = paths.iter().flat_map(|p| p.entities.iter().cloned()).collect();
            names.sort();
            names.dedup();
            SketchError::NotAChain(names)
        };
        if paths.iter().any(|p| p.chain.is_closed()) {
            return Err(not_a_chain());
        }
        // The ends as points, each a node of the first end within the tolerance of it.
        let mut nodes: Vec<Vec3> = Vec::new();
        let mut node = |q: Vec3| match nodes.iter().position(|&n| n.coincides(q, tol)) {
            Some(i) => i,
            None => {
                nodes.push(q);
                nodes.len() - 1
            }
        };
        let ends: Vec<Option<(usize, usize)>> = paths
            .iter()
            .map(|p| Some((node(p.corners[0]), node(p.corners[p.corners.len() - 1]))))
            .collect();
        let links = link_chains(&ends).map_err(|_| not_a_chain())?;
        let [link] = links.as_slice() else {
            return Err(not_a_chain());
        };
        let mut pieces = Vec::new();
        let (mut entities, mut directions, mut corners) = (Vec::new(), Vec::new(), Vec::new());
        for &(i, backwards) in &link.items {
            let path = if backwards {
                paths[i].reversed()
            } else {
                paths[i].clone()
            };
            let from = usize::from(!corners.is_empty());
            pieces.extend(path.chain.pieces().iter().cloned());
            entities.extend(path.entities);
            directions.extend(path.directions);
            corners.extend(path.corners.into_iter().skip(from));
        }
        if link.closed {
            corners.pop();
        }
        Ok(SketchPath {
            chain: CurveChain::new(pieces, link.closed),
            entities,
            directions,
            corners,
        })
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
        let mut directions = self.directions.clone();
        let mut corners = self.corners.clone();
        entities.rotate_left(corner);
        directions.rotate_left(corner);
        corners.rotate_left(corner);
        SketchPath {
            chain: self.chain.starting_at(corner),
            entities,
            directions,
            corners,
        }
    }
}

impl Sketch {
    /// The direction of the frame of a sweep along the curve of an entity: in a planar sketch the normal of its plane,
    /// z; in a spatial sketch the axis its curve turns about ([`pm_geometry::Curve::turning_axis`] within the linear
    /// resolution): the normal of the plane of its curve, any one along a straight curve, which carries a profile the
    /// same way in each, the axis of a helix; none for a curve in space without one (also a fixed curve whose range
    /// lies in a plane its whole curve leaves, which is not examined).
    ///
    /// # Cost
    /// O(1), for a spline O(control points).
    fn piece_direction(&self, curve: &EntityCurve) -> Option<Vec3> {
        match self.space() {
            SketchSpace::Planar => Some(Vec3::Z),
            SketchSpace::Spatial => curve.curve.turning_axis(curve.t0, curve.t1, LINEAR_RESOLUTION),
        }
    }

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
    /// one chain (see the module). Each piece carries the normal of a plane it lies in: z in a planar sketch, in a
    /// spatial one that of the plane of its curve (any one along a straight curve), none for a curve in no plane.
    ///
    /// # Preconditions
    /// At least one entity; every entity exists in this sketch.
    ///
    /// # Errors
    /// [`SketchError::WrongEntityKind`] for a point entity or a text; [`SketchError::Degenerate`] for an entity without a valid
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
                    directions: link
                        .items
                        .iter()
                        .map(|&(i, _)| self.piece_direction(&curves[i]))
                        .collect(),
                    corners,
                }
            })
            .collect())
    }

    /// The tangent chain of the curve `entity`: the entity and, from each of its ends on, the curves of the sketch
    /// that continue it tangentially where exactly one does, until the chain ends at a corner, a free end or a branch,
    /// runs into itself or closes ([`continued_chain`]). Curves join at their ends as for the paths (see the module);
    /// tangency is the rule of joints within the linear resolution ([`ChainPiece::joint_with`]). Only curves of the
    /// kind of `entity` take part: construction geometry with construction geometry.
    ///
    /// # Returns
    /// The entities in the order of the chain, from the end reached running `entity` backwards to the one reached
    /// running it forwards; a closed curve (a circle) is its own chain.
    ///
    /// # Preconditions
    /// `entity` exists in this sketch.
    ///
    /// # Errors
    /// [`SketchError::WrongEntityKind`] for a point entity, a text or a plane; [`SketchError::Degenerate`] where
    /// `entity` has no valid curve. Another entity without a valid curve is no part of any chain.
    ///
    /// # Cost
    /// A curve per entity of the sketch, the joining of their ends, O(e log e); per entity of the chain the joints at
    /// its ends.
    pub fn tangent_chain(&self, entity: EntityId) -> Result<Vec<EntityId>, SketchError> {
        if self.entity_curve(entity)?.is_none() {
            return Err(SketchError::WrongEntityKind(self.entity(entity).name.clone()));
        }
        let construction = self.entity(entity).construction;
        let mut runs: Vec<(EntityId, EntityCurve, (SketchPointId, SketchPointId))> = Vec::new();
        for (e, entry) in self.own_entities() {
            if entry.construction != construction {
                continue;
            }
            // An entity without a valid curve continues nothing: it is no part of a chain.
            if let Ok(Some(curve)) = self.entity_curve(e)
                && let Some(ends) = curve.start.zip(curve.end)
            {
                runs.push((e, curve, ends));
            }
        }
        let Some(first) = runs.iter().position(|(e, _, _)| *e == entity) else {
            // A closed curve has no ends to go on from.
            return Ok(vec![entity]);
        };
        let mut ids: Vec<SketchPointId> = runs.iter().flat_map(|(_, _, (s, e))| [*s, *e]).collect();
        ids.sort();
        ids.dedup();
        let positions: Vec<Vec3> = ids.iter().map(|&p| self.point(p).position).collect();
        let joined = joined_points(&positions);
        let node = |p: SketchPointId| joined.node_of[ids.binary_search(&p).expect("an end of a curve of the sketch")];
        let piece = |i: usize, reversed: bool| {
            let c = &runs[i].1;
            ChainPiece::new(c.curve.clone(), c.t0, c.t1, reversed)
        };
        let chain = continued_chain(first, |i, reversed| {
            let (start, end) = runs[i].2;
            let at = node(if reversed { start } else { end });
            let arriving = piece(i, reversed);
            let mut found = None;
            for (j, (_, _, (s, e))) in runs.iter().enumerate() {
                for (here, along) in [(node(*s) == at, false), (node(*e) == at, true)] {
                    if here && arriving.joint_with(&piece(j, along), LINEAR_RESOLUTION) == JointKind::Tangent {
                        if found.is_some() {
                            return None;
                        }
                        found = Some((j, along));
                    }
                }
            }
            found
        });
        Ok(chain.into_iter().map(|i| runs[i].0).collect())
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
    fn paths_of_several_sketches_join_in_space_where_their_ends_meet() {
        // An L in one sketch, and a line in another sketch turned up about the x axis from the end of the L.
        let mut s = empty();
        let (a, b, c) = (
            point(&mut s, 0.0, 0.0),
            point(&mut s, 2.0, 0.0),
            point(&mut s, 2.0, 1.0),
        );
        let (first, second) = (line(&mut s, a, b), line(&mut s, b, c));
        let flat = s.path(&[first, second]).expect("a chain");
        assert_eq!(flat.directions, vec![Some(Vec3::Z); 2], "in the plane of its sketch");
        let mut t = empty();
        let (d, e) = (point(&mut t, 0.0, 0.0), point(&mut t, 0.0, 3.0));
        let rising = line(&mut t, e, d);
        let up = t.path(&[rising]).expect("a line");
        let raised = up.transformed(&Transform::from_translation(Vec3::new(2.0, 1.0, 0.0)).then(
            &Transform::from_rotation_about(Vec3::new(2.0, 1.0, 0.0), Vec3::X, std::f64::consts::FRAC_PI_2),
        ));
        check(&raised);
        assert!(
            raised.directions[0].expect("in a plane").dist(-Vec3::Y) < 1e-12,
            "the normal turned with the sketch"
        );
        // The line of the second sketch ends at the end of the L, so it runs backwards after it.
        let joined = SketchPath::joined(&[flat.clone(), raised.clone()], 1e-9).expect("one chain");
        check(&joined);
        assert!(!joined.chain.is_closed());
        assert_eq!(joined.chain.pieces().len(), 3);
        assert_eq!(joined.entities[2], raised.entities[0]);
        assert!(joined.directions[2].expect("in a plane").dist(-Vec3::Y) < 1e-12);
        assert!(
            joined.corners[3].dist(Vec3::new(2.0, 1.0, 3.0)) < 1e-12,
            "the far end of the raised line"
        );
        // Apart, or closed, they form no chain.
        let away = raised.transformed(&Transform::from_translation(Vec3::new(0.0, 0.0, 1.0)));
        assert!(matches!(
            SketchPath::joined(&[flat.clone(), away], 1e-9),
            Err(SketchError::NotAChain(_))
        ));
        let p = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)].map(|(x, y)| point(&mut s, x, y));
        let sides: Vec<EntityId> = (0..3).map(|i| line(&mut s, p[i], p[(i + 1) % 3])).collect();
        let ring = s.path(&sides).expect("a triangle");
        assert!(matches!(
            SketchPath::joined(&[flat, ring], 1e-9),
            Err(SketchError::NotAChain(_))
        ));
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
    fn a_path_in_space_recovers_the_axis_of_a_ring_and_a_perpendicular_to_a_line() {
        let mut s = empty();
        let m = point(&mut s, 0.0, 0.0);
        let b = point(&mut s, 1.0, 0.0);
        let ring = circle(&mut s, m, 1.0);
        let straight = line(&mut s, m, b);
        for (entity, direction) in [(ring, Some(Vec3::Z)), (straight, Some(Vec3::X.any_perpendicular()))] {
            let path = s.path(&[entity]).expect("one piece");
            let spatial = SketchPath::in_space(path.chain, path.entities);
            assert_eq!(spatial.directions, [direction]);
            assert_eq!(spatial.corners, path.corners);
        }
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

    #[test]
    fn the_tangent_chain_runs_on_where_one_curve_continues_and_stops_at_a_corner_or_a_branch() {
        // A line along x into a quarter arc up into a line along y, all tangent; a line down from the first joint.
        let mut s = empty();
        let (p0, p1, p2, p3) = (
            point(&mut s, 0.0, 0.0),
            point(&mut s, 2.0, 0.0),
            point(&mut s, 3.0, 1.0),
            point(&mut s, 3.0, 3.0),
        );
        let (centre, mid) = (point(&mut s, 2.0, 1.0), point(&mut s, 2.0 + sqrt(0.5), 1.0 - sqrt(0.5)));
        let first = line(&mut s, p0, p1);
        let bend = arc(&mut s, centre, p1, mid, p2);
        let last = line(&mut s, p2, p3);
        let below = point(&mut s, 2.0, -2.0);
        let down = line(&mut s, p1, below);
        assert_eq!(s.tangent_chain(bend), Ok(vec![first, bend, last]));
        assert_eq!(s.tangent_chain(last), Ok(vec![first, bend, last]));
        assert_eq!(s.tangent_chain(down), Ok(vec![down]), "it meets the chain at a corner");
        // A circle has no ends: it is its own chain.
        let ring = circle(&mut s, centre, 5.0);
        assert_eq!(s.tangent_chain(ring), Ok(vec![ring]));
        // A line that goes on straight from the first joint continues the first line as well: from it the chain ends
        // at the branch, from the other end it still runs back through the arc to the first line. Back from the
        // straight line only the first line goes on (the arc leaves the joint the other way).
        let ahead = point(&mut s, 4.0, 0.0);
        let straight = line(&mut s, p1, ahead);
        assert_eq!(s.tangent_chain(first), Ok(vec![first]));
        assert_eq!(s.tangent_chain(last), Ok(vec![first, bend, last]));
        assert_eq!(s.tangent_chain(straight), Ok(vec![first, straight]));
        // A line whose ends are one point has no valid curve: it continues nothing, and the chain runs past it.
        let collapsed = line(&mut s, p3, p3);
        assert_eq!(s.tangent_chain(last), Ok(vec![first, bend, last]));
        assert!(matches!(s.tangent_chain(collapsed), Err(SketchError::Degenerate(_))));
        // A point entity has no curve.
        let dot = crate::test_support::entity(
            &mut s,
            crate::entity::EntityGeometry::Point(crate::entity::PointEntity { point: p0 }),
        );
        assert!(matches!(s.tangent_chain(dot), Err(SketchError::WrongEntityKind(_))));
    }
}
