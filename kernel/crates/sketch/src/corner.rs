//! The corner of two segments of a sketch, which a fillet rounds and a chamfer cuts: what one is, and how its segments
//! are cut back from it. Where they are cut back to, and what joins and holds them there, is the tool's.
//!
//! **What a corner is.** Two editable segments, Lines, Arcs or conics, end at one point and nothing else is built on
//! it, in a planar or a spatial sketch. Two separate ends that lie on each other form one as well, if each ends one
//! such segment and nothing else ([`Sketch::corner_partners`]): they become one point first. A derived segment, a
//! branch, a tangent or reversing join and two segments that lie in no common plane form none. Construction geometry on
//! the point is no branch where two other entities are there: the diagonals of a rectangle about its centre end at its
//! corners and stay at the sharp ones. A curve of the model is one there as well, e.g. the boundary of the Faces of a
//! Surface Sketch at its corners, and is what the refusal names. The step of a pattern that starts there is no segment,
//! nor is the leg of a conic, the construction line from its end to its apex; a segment of an instance becomes one of
//! the user first ([`Sketch::own_entity`]).
//!
//! Ellipses and splines form none: the solver has no tangency of an ellipse, and a spline does not go on beyond its
//! end, so nothing would hold the sharp corner.
//!
//! **Cutting back.** Each segment ends at its new place, which lies strictly inside it. The sharp corner stays as a
//! point on both supporting curves, with everything the user hung on it. A shortened Arc keeps its centre. Its middle
//! moves to the new halfway angle if nothing else uses it; otherwise it stays on the supporting circle with its
//! constraints, and the Arc gets a new one. A shortened conic is the part of the same curve, with the apex and the
//! shoulder of that part; what becomes of the old ones is what a cut leaves of them ([`crate::cut_off`]). Its legs go
//! along with their ends, the one at the cut without what held its direction, as the conic runs in another one there.
//!
//! **What was said of a whole segment** stays true of the sharp one, from its far end to the sharp corner, on every
//! turn of a Surface Sketch and in every instance of a pattern: otherwise the relation would hold the shortened segment
//! and move the drawing. An opening angle, which only an Arc of the sketch has, goes, as it does when an Arc is cut,
//! and so does the fullness of a conic, as its part has another one.
//!
//! | Relation on the segment | After the cut |
//! |---|---|
//! | `EqualLength` | `EqualDistance` of the ends both Lines had, under the name of the relation |
//! | `Midpoint` | the point as far from the one end as from the other (`EqualDistance`, its name), and on the curve |
//! | `ArcAngle`, `Rho` | goes |

use std::cmp::Ordering;
use std::collections::BTreeMap;

use pm_geometric_algorithms::GeometricAlgorithmsCurve;
use pm_geometry::{ChainPiece, CurveChain, CurveEval, Frame, JointKind, Plane};
use pm_naming::Name;
use pm_numerics::{LINEAR_RESOLUTION, Vec3, compare_exact};

use crate::constraint::{Constraint, GeometricConstraint, ValueConstraint};
use crate::entity::EntityGeometry;
use crate::error::SketchError;
use crate::id::{EntityId, SketchPointId};
use crate::sketch::Sketch;

/// A corner of two segments, as [`Sketch::corner_at`] finds it.
///
/// Invariant: the chain is open and has two pieces, the segments of `curves` in that order over their whole ranges, the
/// first towards the corner and the second away from it, which meet in a corner ([`JointKind::Corner`]) and lie in
/// `plane`; the frame of `plane` has the corner as its origin and the direction the first arrives in as x.
pub(crate) struct Corner {
    /// The sharp corner, the only point both segments end at.
    pub point: SketchPointId,
    /// The two segments, ascending by ID.
    pub curves: [EntityId; 2],
    /// What each of them was before the corner made it one of the user, e.g. an entity of an instance; itself where it
    /// was one already.
    pub were: [EntityId; 2],
    pub chain: CurveChain,
    pub plane: Plane,
}

impl Corner {
    /// The parameter of the end of piece `side` that is not the corner.
    fn far_parameter(&self, side: usize) -> f64 {
        let piece = &self.chain.pieces()[side];
        if side == 0 {
            piece.start_parameter()
        } else {
            piece.end_parameter()
        }
    }

    /// The constraints that keep the sharp corner on both supporting curves, in the order of the segments.
    pub fn on_supports(&self) -> [Constraint<SketchPointId, EntityId>; 2] {
        self.curves.map(|curve| {
            Constraint::Geometric(GeometricConstraint::PointOnCurve {
                point: self.point,
                curve,
            })
        })
    }
}

impl Sketch {
    /// Pairs of distinct editable end points that lie on each other and form a corner of two segments, each mapped to
    /// its partner. A point two segments share already needs no partner. The positions are grouped by the same rule as
    /// the nodes of the arrangement of the sketch.
    ///
    /// # Cost
    /// O(n log n) time and O(n) space for n point references in the sketch.
    pub fn corner_partners(&self) -> BTreeMap<SketchPointId, SketchPointId> {
        let mut uses: BTreeMap<SketchPointId, Vec<EntityId>> = BTreeMap::new();
        for (id, entity) in self.entities().filter(|&(id, _)| !self.is_step(id)) {
            for point in entity.geometry.points() {
                uses.entry(point).or_default().push(id);
            }
        }
        let points: Vec<_> = uses.keys().copied().collect();
        let positions: Vec<_> = points.iter().map(|&id| self.point(id).position).collect();
        let joined = crate::graph::joined_points(&positions);
        let mut groups = vec![Vec::new(); joined.nodes.len()];
        for (id, k) in points.into_iter().zip(joined.node_of) {
            groups[k].push(id);
        }
        let ends = |entity: EntityId, point: SketchPointId| {
            let e = self.entity(entity);
            !e.is_derived() && e.copy.is_none() && ends_a_segment(&e.geometry, point) && !self.is_held(point)
        };
        let mut pairs = BTreeMap::new();
        for group in groups {
            let [a, b] = group[..] else {
                continue;
            };
            let there = uses[&a].iter().chain(&uses[&b]).copied().collect();
            if let [first, second] = self.segments_among(there)[..]
                && first != second
                && ((ends(first, a) && ends(second, b)) || (ends(first, b) && ends(second, a)))
            {
                pairs.insert(a, b);
                pairs.insert(b, a);
            }
        }
        pairs
    }

    /// The corner at `point` in this working copy (see the module). A separate end that lies on it is merged into it.
    ///
    /// # Errors
    /// [`SketchError::WrongEntityKind`] with an entity that keeps the point from being a corner: one that is no Line,
    /// Arc or conic or does not end there, or a third; with the point if fewer than two segments end there.
    /// [`SketchError::Derived`] before that with an entity on the point that is of a derivation, but an offset, or on
    /// another turn: it follows the model, and no tool cuts it. [`SketchError::Degenerate`] with the point if the
    /// segments go straight on or reverse there or lie in no common plane, and with a segment that has no curve.
    ///
    /// # Cost
    /// O(n log n) in the point references, to find the partner of a separate end.
    pub(crate) fn corner_at(&mut self, point: SketchPointId) -> Result<Corner, SketchError> {
        if let Some(&other) = self.corner_partners().get(&point) {
            self.merge(point, other)?;
        }
        let [a, b] = self.corner_curves(point)?;
        self.refuse_seam(a, b)?;
        let mut owned = [(self.own_entity(a)?, a), (self.own_entity(b)?, b)];
        owned.sort_unstable();
        let (curves, were) = (owned.map(|(curve, _)| curve), owned.map(|(_, was)| was));
        let segment = |side: usize| {
            let path = self
                .entity_curve(curves[side])?
                .expect("a Line, an Arc and a conic have a curve");
            let reversed = (path.start == Some(point)) == (side == 0);
            Ok::<_, SketchError>(ChainPiece::new(path.curve, path.t0, path.t1, reversed))
        };
        let (first, second) = (segment(0)?, segment(1)?);
        let none = || SketchError::Degenerate(self.point(point).name.clone());
        if first.joint_with(&second, LINEAR_RESOLUTION) != JointKind::Corner {
            return Err(none());
        }
        let arriving = first.tangent_at(first.end_parameter());
        let leaving = second.tangent_at(second.start_parameter());
        let frame = Frame::new(self.point(point).position, arriving.cross(leaving), arriving).ok_or_else(none)?;
        let plane = Plane::new(frame);
        let chain = CurveChain::new(vec![first, second], false);
        if chain
            .pieces()
            .iter()
            .any(|p| p.curve.in_plane(&plane, p.t0, p.t1).is_none())
        {
            return Err(none());
        }
        Ok(Corner {
            point,
            curves,
            were,
            chain,
            plane,
        })
    }

    /// The place on segment `side` of the corner at the parameter `at`, which a tool cuts it back to.
    ///
    /// # Preconditions
    /// `at` lies in the range of the segment.
    ///
    /// # Errors
    /// [`SketchError::Degenerate`] with the segment if the place lies on one of its ends within the linear resolution:
    /// nothing would be cut off, or nothing left.
    pub(crate) fn place_inside(&self, corner: &Corner, side: usize, at: f64) -> Result<Vec3, SketchError> {
        let piece = &corner.chain.pieces()[side];
        let place = piece.curve.eval(at);
        if place.coincides(piece.start(), LINEAR_RESOLUTION) || place.coincides(piece.end(), LINEAR_RESOLUTION) {
            return Err(SketchError::Degenerate(self.entity(corner.curves[side]).name.clone()));
        }
        Ok(place)
    }

    /// Cuts both segments of the corner back to the points `ends`, which lie on them at the parameters `at`, in the
    /// order of the segments (see the module). Returns the names of what it creates: the constraints that keep the
    /// middles of the segments on their curves, in the order of the relations; then what a shortened Arc or conic needs
    /// beyond its new end, in the order of the segments: of an Arc its new middle and the constraint of the old one on
    /// its circle, of a conic its new apex, its new shoulder, the legs to the apex and what holds the old points.
    ///
    /// The sharp corner then lies on no segment; [`Corner::on_supports`] keeps it on their curves.
    ///
    /// # Preconditions
    /// The places are those of [`Sketch::place_inside`]; the points are new, used by nothing else.
    ///
    /// # Errors
    /// Those of [`Sketch::check_constraint`] and [`Sketch::settle_cut_off`]; [`SketchError::Degenerate`] with a conic
    /// of which too little is left to tell where the sharp corner lies on its curve.
    ///
    /// # Cost
    /// O(entities + constraints) per turn and instance of a segment, to find what is said of it.
    pub(crate) fn cut_back(
        &mut self,
        corner: &Corner,
        ends: [SketchPointId; 2],
        at: [f64; 2],
    ) -> Result<Vec<Name>, SketchError> {
        let mut created = Vec::new();
        for curve in corner.curves {
            self.hold_sharp(curve, &mut created)?;
        }
        for (curve, end) in corner.curves.into_iter().zip(ends) {
            if let EntityGeometry::Conic(conic) = &self.entity(curve).geometry
                && let Some(leg) = self.leg([corner.point, conic.apex])
            {
                for relation in self.constraints_on_entity(leg) {
                    self.delete_constraint(relation);
                }
                self.replace_in(leg, corner.point, end);
            }
            self.replace_in(curve, corner.point, end);
        }
        // The Arcs first: a point a conic no longer has goes at once, while its instances name it until the patterns
        // are settled, and whether a middle is alone is asked of those of all points.
        let mut needed = [Vec::new(), Vec::new()];
        for (side, curve) in corner.curves.into_iter().enumerate() {
            if matches!(self.entity(curve).geometry, EntityGeometry::Arc(_)) {
                let halfway = (corner.far_parameter(side) + at[side]) / 2.0;
                needed[side] = self.move_middle(curve, corner.chain.pieces()[side].curve.eval(halfway))?;
            }
        }
        for (side, curve) in corner.curves.into_iter().enumerate() {
            if matches!(self.entity(curve).geometry, EntityGeometry::Conic(_)) {
                needed[side] = self.shorten_conic(corner, side, at[side])?;
            }
        }
        created.extend(needed.into_iter().flatten());
        Ok(created)
    }

    /// Gives the conic on side `side` of the corner, whose end there is at the parameter `at` already, the apex and the
    /// shoulder of the part of its curve that is left (see the module). Returns the names of its new points, of the
    /// legs it lacked and of the constraints that hold an old point on it.
    ///
    /// # Errors
    /// As [`Sketch::cut_back`] for a conic.
    fn shorten_conic(&mut self, corner: &Corner, side: usize, at: f64) -> Result<Vec<Name>, SketchError> {
        let (curve, piece) = (corner.curves[side], &corner.chain.pieces()[side]);
        let whole = self.entity(curve).geometry.clone();
        let conic = whole.conic();
        let short = |s: &Sketch| SketchError::Degenerate(s.entity(curve).name.clone());
        // Along the curve, whichever way the chain runs through it: its far end is the end of the range that is left.
        let far = corner.far_parameter(side);
        let ends = match compare_exact(
            at,
            far,
            "the parameters of two places of one segment apart from each other",
        ) {
            Ordering::Less | Ordering::Equal => [(at, conic.start), (far, conic.end)],
            Ordering::Greater => [(far, conic.start), (at, conic.end)],
        };
        let part = self.conic_piece(conic, &piece.curve, ends);
        let (part, mut names) = part.map_err(|_| short(self))?;
        names.extend(self.reshape(curve, &whole, EntityGeometry::Conic(part))?);
        if !self.tells_carrier_at(curve, corner.point) {
            return Err(short(self));
        }
        Ok(names)
    }

    /// Lets what is said of the whole of `segment`, on every turn and in every instance, hold between the ends it has
    /// now, before it is cut back (see the module). Appends the names of the constraints it creates to `created`.
    ///
    /// # Errors
    /// Those of [`Sketch::check_constraint`].
    ///
    /// # Cost
    /// O(entities + constraints) per turn and instance.
    fn hold_sharp(&mut self, segment: EntityId, created: &mut Vec<Name>) -> Result<(), SketchError> {
        let mut shown = vec![segment];
        let mut next = 0;
        while let Some(&entity) = shown.get(next) {
            next += 1;
            shown.extend(self.copies_of_entity(entity));
            shown.extend(
                self.instances_of_entity(entity)
                    .into_iter()
                    .map(|(instance, _)| instance),
            );
        }
        for entity in shown {
            for c in self.constraints_on_entity(entity) {
                let ends = |e: EntityId| self.entity(e).geometry.ends().expect("a segment has two ends");
                let between = |(a, b): (SketchPointId, SketchPointId), (c, d): (SketchPointId, SketchPointId)| {
                    Constraint::Geometric(GeometricConstraint::EqualDistance { a, b, c, d })
                };
                let (held, on_curve) = match self.constraint(c).constraint {
                    Constraint::Geometric(GeometricConstraint::EqualLength { line_a, line_b }) => {
                        (between(ends(line_a), ends(line_b)), None)
                    }
                    Constraint::Geometric(GeometricConstraint::Midpoint { point, curve }) => {
                        let (start, end) = ends(curve);
                        let on_curve = Constraint::Geometric(GeometricConstraint::PointOnCurve { point, curve });
                        (between((point, start), (point, end)), Some(on_curve))
                    }
                    Constraint::Value(ValueConstraint::ArcAngle { .. } | ValueConstraint::Rho { .. }) => {
                        self.delete_constraint(c);
                        continue;
                    }
                    _ => continue,
                };
                self.check_constraint(&held)?;
                self.set_constraint(c, held);
                if let Some(on_curve) = on_curve {
                    self.check_constraint(&on_curve)?;
                    created.push(self.insert_constraint(on_curve).1);
                }
            }
        }
        Ok(())
    }

    /// Puts the point `new` in the place of `old` in the geometry of one entity.
    pub(crate) fn replace_in(&mut self, entity: EntityId, old: SketchPointId, new: SketchPointId) {
        let geometry = self.entity(entity).geometry.map(|&p| if p == old { new } else { p });
        self.set_geometry(entity, geometry);
    }

    /// Those of the entities on a point that can be segments of a corner there, in their order: the two that are no
    /// construction geometry where there are just two of them, else all. The steps of patterns are none: they start at
    /// a corner of their seeds and shape nothing; nor are the legs of a conic among the entities, which show its
    /// tangent.
    ///
    /// # Cost
    /// O(entities · steps).
    fn segments_among(&self, mut entities: Vec<EntityId>) -> Vec<EntityId> {
        let legs: Vec<EntityId> = entities
            .iter()
            .filter(|&&e| matches!(self.entity(e).geometry, EntityGeometry::Conic(_)))
            .flat_map(|&conic| self.legs_of(conic))
            .collect();
        entities.retain(|e| !self.is_step(*e) && !legs.contains(e));
        let drawn: Vec<EntityId> = entities
            .iter()
            .copied()
            .filter(|&e| !self.entity(e).construction)
            .collect();
        if drawn.len() == 2 { drawn } else { entities }
    }

    /// Refuses a corner where a seed of a pattern runs on into its own next instance.
    ///
    /// # Errors
    /// [`SketchError::FollowsSeed`] with the entity of the instance: cutting the seed back there would cut every
    /// instance back, and only this corner would be rounded.
    fn refuse_seam(&self, a: EntityId, b: EntityId) -> Result<(), SketchError> {
        for (seed, other) in [(a, b), (b, a)] {
            if let Some(instance) = self.entity(other).instance
                && self.pattern(instance.pattern).seeds.contains(&seed)
            {
                return self.refuse_instance(other);
            }
        }
        Ok(())
    }

    /// The two segments that end at the point, ascending by ID, none of a derivation but an offset or on another turn.
    /// Any further use but that of construction geometry ([`Sketch::segments_among`]) excludes a corner.
    ///
    /// # Errors
    /// Those of [`Sketch::corner_at`] for what is on the point.
    fn corner_curves(&self, point: SketchPointId) -> Result<[EntityId; 2], SketchError> {
        let entities = self.segments_among(self.entities_on_point(point));
        for &e in &entities {
            let entity = self.entity(e);
            if (entity.is_taken() && self.offset_of(e).is_none()) || entity.copy.is_some() {
                self.refuse_derived(e)?;
            }
        }
        let ends_there = |id| ends_a_segment(&self.entity(id).geometry, point);
        if let Some(&other) = entities.iter().find(|&&e| !ends_there(e)) {
            return Err(SketchError::WrongEntityKind(self.entity(other).name.clone()));
        }
        match entities[..] {
            [a, b] => Ok([a, b]),
            [_, _, third, ..] => Err(SketchError::WrongEntityKind(self.entity(third).name.clone())),
            _ => Err(SketchError::WrongEntityKind(self.point(point).name.clone())),
        }
    }
}

/// True if the point is an end of a Line, an Arc or a conic. The other points of these form no corner.
fn ends_a_segment(geometry: &EntityGeometry<SketchPointId>, point: SketchPointId) -> bool {
    let is_segment = matches!(
        geometry,
        EntityGeometry::Line(_) | EntityGeometry::Arc(_) | EntityGeometry::Conic(_)
    );
    is_segment && geometry.ends_at(&point)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::derivation::{DerivationKind, Derived, DerivedKey};
    use crate::edit::SketchEdit;
    use crate::entity::LineEntity;
    use crate::test_support::{arc, empty, entities, line, model, point};
    use pm_naming::{EntityKind, Reference, Token};
    use pm_numerics::sqrt;

    /// Two lines from (−6, 0) to the origin of the corner at (1, 1) and on up to (1, 9), the second from a point of its
    /// own at `gap` beside the first one's end: the ends there and the lines.
    fn apart(gap: f64) -> (Sketch, [SketchPointId; 2], [EntityId; 2]) {
        let mut s = empty();
        let [from, end, start, to] =
            [(-6.0, 1.0), (1.0, 1.0), (1.0 + gap, 1.0), (1.0, 9.0)].map(|(x, y)| point(&mut s, x, y));
        let lines = [line(&mut s, from, end), line(&mut s, start, to)];
        (s, [end, start], lines)
    }

    #[test]
    fn separate_ends_are_partners_only_on_each_other_and_without_a_branch() {
        let (s, [a, b], _) = apart(0.5 * LINEAR_RESOLUTION);
        assert_eq!(s.corner_partners(), BTreeMap::from([(a, b), (b, a)]));
        let (gap, ..) = apart(2.0 * LINEAR_RESOLUTION);
        assert!(gap.corner_partners().is_empty());
        // A third line at one of the ends, or a third end on them; construction geometry at one of the ends is none.
        let (branch, [end, _], _) = apart(0.0);
        for shared in [true, false] {
            let mut branch = branch.clone();
            let from = if shared { end } else { point(&mut branch, 1.0, 1.0) };
            let to = point(&mut branch, 7.0, -3.0);
            let third = line(&mut branch, from, to);
            assert!(branch.corner_partners().is_empty());
            branch.set_construction(third, true);
            let pairs = if shared { 2 } else { 0 };
            assert_eq!(branch.corner_partners().len(), pairs, "shared: {shared}");
        }
    }

    #[test]
    fn a_corner_merges_its_partner_and_runs_through_the_point_it_was_asked_at() {
        for k in [0, 1] {
            let (mut s, ends, lines) = apart(0.0);
            let corner = s.corner_at(ends[k]).expect("a corner");
            assert_eq!((corner.point, corner.curves), (ends[k], lines));
            assert!(!s.has_point(ends[1 - k]));
            let [first, second] = corner.chain.pieces() else {
                panic!("two pieces");
            };
            let at = s.point(corner.point).position;
            assert!(first.end().coincides(at, LINEAR_RESOLUTION) && second.start().coincides(at, LINEAR_RESOLUTION));
            // A segment is cut back strictly inside it.
            let short = |side: usize, t: f64| s.place_inside(&corner, side, t).map(|_| ());
            for (side, piece) in [first, second].into_iter().enumerate() {
                let name = s.entity(lines[side]).name.clone();
                assert_eq!(short(side, (piece.t0 + piece.t1) / 2.0), Ok(()));
                for t in [piece.t0, piece.t1] {
                    assert_eq!(short(side, t), Err(SketchError::Degenerate(name.clone())));
                }
            }
        }
    }

    #[test]
    fn what_is_built_on_the_point_otherwise_or_goes_straight_on_makes_no_corner() {
        // The centre of an arc on the end of a line, and an end that ends nothing else.
        let mut s = empty();
        let half = 5.0 * sqrt(0.5);
        let [center, start, mid, end, far] =
            [(0.0, 3.0), (5.0, 3.0), (half, 3.0 + half), (0.0, 8.0), (-7.0, 1.0)].map(|(x, y)| point(&mut s, x, y));
        let bow = arc(&mut s, center, start, mid, end);
        let side = line(&mut s, center, far);
        let wrong = |s: &mut Sketch, p| s.corner_at(p).map(|_| ()).err();
        let name = s.entity(bow).name.clone();
        assert_eq!(wrong(&mut s, center), Some(SketchError::WrongEntityKind(name)));
        let alone = s.point(far).name.clone();
        assert_eq!(wrong(&mut s, far), Some(SketchError::WrongEntityKind(alone)));
        // A line that goes on in the direction of the other, and one that runs back over it.
        for x in [-14.0, 0.0] {
            let mut s = s.clone();
            s.delete_entity(bow);
            let to = point(&mut s, x, if x < -7.0 { -1.0 } else { 3.0 });
            let name = s.new_entity_name(Token::Line);
            s.insert_entity(name, EntityGeometry::Line(LineEntity { start: far, end: to }), false);
            let corner = s.point(far).name.clone();
            assert_eq!(wrong(&mut s, far), Some(SketchError::Degenerate(corner)), "{x}");
        }
        assert!(!s.entity(side).is_taken());
    }

    /// A sketch with two edges of the model that meet in a vertex at (0, 0), taken in as geometry of the drawing or as
    /// construction geometry: the point of the vertex and their lines.
    fn at_a_vertex(construction: bool) -> (Sketch, SketchPointId, Vec<EntityId>) {
        let mut derived = Derived::default();
        let of = |number| DerivedKey::new(Token::Projected, vec![model(number)]);
        let [vertex, right, up] =
            [(1, Vec3::ZERO), (2, Vec3::X * 10.0), (3, Vec3::Y * 10.0)].map(|(n, at)| derived.point(of(n), at));
        for (number, end) in [(4, right), (5, up)] {
            derived.entity(of(number), EntityGeometry::Line(LineEntity { start: vertex, end }));
        }
        let (s, names) = empty()
            .edit(&[SketchEdit::AddDerivation {
                kind: DerivationKind::Convert,
                sources: [4, 5].map(|n| Reference::restore(EntityKind::Edge, model(n))).to_vec(),
                construction,
                derived,
            }])
            .expect("the edges are taken in");
        let lines = entities(&s, &names[0]);
        let [vertex, _] = s.entity(lines[0]).geometry.points()[..] else {
            panic!("a line has two ends");
        };
        (s, vertex, lines)
    }

    #[test]
    fn a_corner_that_is_one_of_the_model_as_well_is_refused_with_what_is_taken_from_it() {
        for construction in [false, true] {
            let (mut s, vertex, taken) = at_a_vertex(construction);
            let refused = |s: &Sketch| s.clone().corner_at(vertex).map(|_| ()).err();
            let theirs = Some(SketchError::Derived(s.entity(taken[0]).name.clone()));
            assert_eq!(refused(&s), theirs, "the edges alone, construction: {construction}");
            let ends = [(8.0, 3.0), (3.0, 8.0)].map(|(x, y)| point(&mut s, x, y));
            let own = ends.map(|end| line(&mut s, vertex, end));
            if construction {
                assert_eq!(s.corner_at(vertex).expect("the corner of the user").curves, own);
            } else {
                assert_eq!(refused(&s), theirs, "two lines of the user beside the edges");
            }
        }
    }
}
