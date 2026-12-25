//! The shoulder of a conic in a solve: it goes with the triangle of the ends and the apex.
//!
//! A solve moves every unknown as little as the equations allow. The equation of a conic keeps its shoulder on the way
//! from the middle M of the chord to the apex A, not at a fraction of it. So where the apex moves and nothing else
//! holds the shoulder, the closest solution leaves the shoulder where it is as far as it can: the fullness changes with
//! every move, and an apex that comes near the chord passes the shoulder, after which the four points give no conic.
//!
//! What a solve moves least is therefore, for a shoulder, its way from its place in the triangle. The place of a point
//! at the fraction ρ₀ of the way from M to A is M + ρ₀ (A − M) = (1 − ρ₀) (S + E) / 2 + ρ₀ A, so where the corners move
//! by d_S, d_E and d_A from where they were before the change being solved and ρ₀ is the fullness there, the shoulder
//! of the unknown y_P lies at
//!
//! x_P = y_P + (1 − ρ₀) / 2 · (d_S + d_E) + ρ₀ · d_A.
//!
//! Every other unknown is its own. This is a change of variables x = x₀ + T (y − x₀) with a constant, invertible matrix
//! T ([`Shoulders`]): the solutions stay the same, and which of them is the closest changes. A triangle that moves
//! while nothing holds the shoulder keeps its fullness, exactly, also where the model moved a corner before the solve
//! starts or a corner became another point.
//!
//! **Where something asks for another fullness, the shoulder gives way and not the triangle:** a move of a shoulder in
//! its triangle weighs little against one of a corner ([`SHOULDER_WEIGHT`]). So a dimension of the fullness that is
//! changed, or a point that the curve has to pass, changes how full the conic is and leaves its triangle, as far as the
//! equations allow. A residual within the resolution asks for nothing ([`Shoulders::weigh`]). What little the triangle
//! gives way it gets back: the shoulder is let go where it has come to lie, and the solve goes on from there
//! ([`Shoulders::let_go`]).
//!
//! A shoulder may be a corner of another conic. Each goes with its corners as these come to lie, so a conic is carried
//! after those whose shoulders are its corners; around a ring of such conics the first takes the last as it was.
//!
//! In a drag, a shoulder that is pulled alone moves along the way from M to A ([`Sketch::shoulder_pull`]): the
//! triangle stays and the fullness follows the pointer.

use std::collections::{BTreeMap, BTreeSet};

use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, Matrix, Vec3, Vector, clamp_exact, compare_with_tolerance, larger_exact,
    smaller_exact,
};

use crate::constraint::{Constraint, ValueConstraint};
use crate::entity::{ConicEntity, EntityGeometry};
use crate::id::{EntityId, SketchPointId};
use crate::sketch::Sketch;
use crate::system::System;

/// The least fullness to which a drag of the shoulder takes a conic, and 1 less this the greatest: a hundredth of the
/// way from the middle of the chord to the apex, on either side. A choice: nearer to the chord the conic looks like the
/// chord, nearer to the apex like its two legs, and at 0 and at 1 there is none. A dimension takes it further, and a
/// drag that starts further out does not leave there by itself.
const DRAGGED_FULLNESS: f64 = 0.01;

/// The weight of moving a shoulder in its triangle, against 1 of moving a corner by as much. What the triangle gives
/// way for another fullness is about this share of what the shoulder does, and this share of that again once the
/// shoulder is let go ([`Shoulders::let_go`]): 10⁻¹⁰, less than the linear resolution up to a move of 100 m, so that an
/// end which lay on something else still does.
///
/// Downwards it is bounded by the damping of a solve ([`pm_numerics::GN_DAMPING`]). Two equations that both act on a
/// shoulder, e.g. a dimension of the fullness and a point on the curve, are nearly the same for a light one: what tells
/// them apart is what they ask of the triangle, whose share is about this weight. A step then leaves the damping over
/// this weight of a residual: 10⁻⁵ here, but a hundredth where the weight is 10⁻⁸, and such a solve ends too early.
/// Where the two are nearly the same for the corners too, it does so here as well, and the last steps are taken with
/// heavy shoulders ([`Shoulders::as_heavy_as_corners`]).
const SHOULDER_WEIGHT: f64 = 1e-5;

/// A shoulder that goes with its triangle, by the columns of the first coordinates of its points.
#[derive(Clone, Copy, Debug)]
struct Shoulder {
    points: ConicEntity<usize>,
    /// Where the start, the end and the apex were when the shoulder lay in their triangle.
    corners: [Vec3; 3],
    /// The fullness there.
    rho: f64,
}

impl Shoulder {
    /// The shoulder at the columns `points` of the conic that was at `was`.
    fn new(points: ConicEntity<usize>, was: &ConicEntity<Vec3>) -> Shoulder {
        Shoulder {
            points,
            corners: [was.start, was.end, was.apex],
            rho: was.fullness(),
        }
    }

    /// The columns the shoulder goes with, the share of their moves it takes, and where their points were.
    fn moved_by(&self) -> [(usize, f64, Vec3); 3] {
        let half = 0.5 * (1.0 - self.rho);
        let [start, end, apex] = self.corners;
        [
            (self.points.start, half, start),
            (self.points.end, half, end),
            (self.points.apex, self.rho, apex),
        ]
    }
}

/// The unknowns of a solve in which the shoulders of the conics go with their triangles (see the module): the change
/// of variables between them and those of the system. Without a conic it is the identity and costs nothing.
///
/// Every column of a shoulder occurs once, and a shoulder comes after those that are corners of its triangle, but for a
/// ring of such; [`Shoulders::new`] establishes both.
#[derive(Debug)]
pub(crate) struct Shoulders {
    /// The coordinates per point.
    dimension: usize,
    shoulders: Vec<Shoulder>,
}

impl Shoulders {
    /// The shoulders of `sketch` in a solve of `system` that go with their triangles: those of all conics whose points
    /// have unknowns, images as well, but the points `pulled`, which a drag puts at a target. A point that is the
    /// shoulder of two conics goes with the first. An image held at its original by an equation would else hold the
    /// shoulder of that one back, as heavy as a corner. `was` is the sketch in which the shoulders of `sketch` lay in
    /// their triangles: the one before the change being solved if this moved corners alone, `sketch` itself if they
    /// went along already. A conic it does not have, or has with another shoulder, goes along from where its points are
    /// now.
    ///
    /// # Cost
    /// O(entities + n log n) for n conics.
    pub(crate) fn new(sketch: &Sketch, was: &Sketch, system: &System, pulled: &[SketchPointId]) -> Shoulders {
        let mut shoulders: Vec<Shoulder> = Vec::new();
        let mut listed = BTreeSet::new();
        for (id, entity) in sketch.entities() {
            let EntityGeometry::Conic(conic) = &entity.geometry else {
                continue;
            };
            if !conic.to_array().into_iter().all(|p| system.has_unknowns(p)) {
                continue;
            }
            let points = conic.map(|&p| system.point_column(p));
            if pulled.contains(&conic.shoulder) || !listed.insert(points.shoulder) {
                continue;
            }
            let was = was
                .conic_with_shoulder(id, conic.shoulder)
                .unwrap_or_else(|| conic.map(|&p| sketch.point(p).position));
            shoulders.push(Shoulder::new(points, &was));
        }
        let points: Vec<ConicEntity<usize>> = shoulders.iter().map(|shoulder| shoulder.points).collect();
        Shoulders {
            dimension: system.dimension(),
            shoulders: after_their_corners(&points).into_iter().map(|k| shoulders[k]).collect(),
        }
    }

    /// Gives the shoulders in `weights`, those of the unknowns of the solve, their weight ([`SHOULDER_WEIGHT`]) where
    /// the equations of `system` ask for something: where one is off by more than the linear resolution with everything
    /// at its place `anchor` and the shoulders in their triangles. A residual within it asks for no other fullness.
    /// Where the fullness hardly changes it, as beside the end of a conic that a point on its leg is held on, a light
    /// shoulder would go far for it. The shoulders then weigh what the corners do.
    ///
    /// # Cost
    /// One evaluation of the system; none without a shoulder.
    pub(crate) fn weigh(&self, system: &System, anchor: &Vector, weights: &mut Vector) {
        if self.is_empty() {
            return;
        }
        let (residuals, _) = system.evaluate(&self.carried(anchor));
        match compare_with_tolerance(residuals.max_abs(), 0.0, LINEAR_RESOLUTION) {
            Comparison::Greater => {}
            Comparison::Less | Comparison::Within => return,
        }
        for shoulder in &self.shoulders {
            for k in 0..self.dimension {
                weights[shoulder.points.shoulder + k] = SHOULDER_WEIGHT;
            }
        }
    }

    /// `weights`, those of the unknowns of the solve, with every shoulder as heavy as a corner. Near a solution the way
    /// of a shoulder is short, and these weights leave less of the residuals to the damping than light ones.
    ///
    /// # Returns
    /// None without a shoulder.
    pub(crate) fn as_heavy_as_corners(&self, weights: &Vector) -> Option<Vector> {
        if self.is_empty() {
            return None;
        }
        let mut even = weights.clone();
        for shoulder in &self.shoulders {
            for k in 0..self.dimension {
                even[shoulder.points.shoulder + k] = 1.0;
            }
        }
        Some(even)
    }

    /// Lets the shoulders go that gave way in their triangles in a solution `y` of the solve towards `anchor`: a solve
    /// from there towards what this returns gives the triangles back what the way of the shoulders took from them.
    ///
    /// # Returns
    /// `anchor` with every shoulder where `y` has it; none if none lies further from its place than the linear
    /// resolution.
    pub(crate) fn let_go(&self, anchor: &Vector, y: &Vector) -> Option<Vector> {
        let columns = |shoulder: &Shoulder| {
            let first = shoulder.points.shoulder;
            first..first + self.dimension
        };
        let gave_way = |c: usize| match compare_with_tolerance(y[c], anchor[c], LINEAR_RESOLUTION) {
            Comparison::Less | Comparison::Greater => true,
            Comparison::Within => false,
        };
        if !self.shoulders.iter().flat_map(columns).any(gave_way) {
            return None;
        }
        let mut there = anchor.clone();
        for c in self.shoulders.iter().flat_map(columns) {
            there[c] = y[c];
        }
        Some(there)
    }

    /// True if no shoulder goes with a triangle: the unknowns are those of the system.
    pub(crate) fn is_empty(&self) -> bool {
        self.shoulders.is_empty()
    }

    /// The shoulders that go with their triangles, in the order in which they are carried.
    ///
    /// # Returns
    /// Per shoulder the columns of the points of its conic, and how far it lies at `x`, unknowns of the system, off its
    /// place in the triangle there.
    pub(crate) fn off_their_places(&self, x: &Vector) -> impl Iterator<Item = (ConicEntity<usize>, Vec3)> + '_ {
        let at: Vec<Vec3> = self
            .shoulders
            .iter()
            .map(|shoulder| {
                let place = |column: usize| {
                    let z = if self.dimension == 3 { x[column + 2] } else { 0.0 };
                    Vec3::new(x[column], x[column + 1], z)
                };
                let corners = shoulder.moved_by().into_iter();
                corners.fold(place(shoulder.points.shoulder), |off, (column, share, _)| {
                    off - place(column) * share
                })
            })
            .collect();
        self.shoulders.iter().map(|shoulder| shoulder.points).zip(at)
    }

    /// Puts every shoulder in `y`, unknowns of the solve in which the points were moved from `start` each by itself,
    /// back where it is in its triangle at `start`: it goes with the corners alone.
    ///
    /// # Cost
    /// O(1) per shoulder.
    pub(crate) fn stay(&self, y: &mut Vector, start: &Vector) {
        for shoulder in &self.shoulders {
            for k in 0..self.dimension {
                let column = shoulder.points.shoulder + k;
                y[column] = start[column];
            }
        }
    }

    /// The unknowns of the system at the unknowns `y` of the solve.
    pub(crate) fn carried(&self, y: &Vector) -> Vector {
        let mut x = y.values().to_vec();
        self.carry(&mut x);
        Vector::from_values(x)
    }

    /// Moves the shoulders in `y`, whose first entries are the unknowns of the solve, with their triangles: afterwards
    /// these are the unknowns of the system.
    pub(crate) fn carry(&self, y: &mut [f64]) {
        for shoulder in &self.shoulders {
            for k in 0..self.dimension {
                let way = shoulder
                    .moved_by()
                    .into_iter()
                    .fold(0.0, |way, (column, share, was)| way + share * (y[column + k] - was[k]));
                y[shoulder.points.shoulder + k] += way;
            }
        }
    }

    /// Turns the first `rows` rows of a Jacobian by the unknowns of the system into those by the unknowns of the solve,
    /// J · T.
    pub(crate) fn by_own(&self, jacobian: &mut Matrix, rows: usize) {
        for row in 0..rows {
            // Against the order in which they are carried: what moves a corner that is a shoulder moves its corners.
            for shoulder in self.shoulders.iter().rev() {
                for k in 0..self.dimension {
                    let by_shoulder = jacobian[(row, shoulder.points.shoulder + k)];
                    for (column, share, _) in shoulder.moved_by() {
                        jacobian[(row, column + k)] += share * by_shoulder;
                    }
                }
            }
        }
    }
}

/// The places of `conics` in an order in which each comes after those whose shoulders are its corners, but for a ring
/// of such. No two have the same shoulder.
///
/// # Cost
/// O(n log n) for n conics.
fn after_their_corners<P: Copy + Ord>(conics: &[ConicEntity<P>]) -> Vec<usize> {
    let of_shoulder: BTreeMap<P, usize> = conics.iter().enumerate().map(|(k, c)| (c.shoulder, k)).collect();
    let mut ordered = Vec::with_capacity(conics.len());
    let mut entered = vec![false; conics.len()];
    for first in 0..conics.len() {
        // A conic waits on the stack until its corners are placed; one entered already is placed or waits.
        let mut waiting = vec![(first, false)];
        while let Some((k, has_corners)) = waiting.pop() {
            if has_corners {
                ordered.push(k);
            } else if !entered[k] {
                entered[k] = true;
                waiting.push((k, true));
                let corners = [conics[k].start, conics[k].end, conics[k].apex];
                let carriers = corners.iter().filter_map(|corner| of_shoulder.get(corner));
                waiting.extend(carriers.map(|&carrier| (carrier, false)));
            }
        }
    }
    ordered
}

impl Sketch {
    /// The conic of the ID `id` as it is in this state of the sketch, by the places of its points.
    ///
    /// # Returns
    /// None if this state does not have the conic, or its shoulder does not lie between the chord and the apex.
    pub(crate) fn conic_as_it_was(&self, id: EntityId) -> Option<ConicEntity<Vec3>> {
        match self.try_entity(id).map(|e| &e.geometry) {
            Some(EntityGeometry::Conic(was)) => {
                Some(was.map(|&p| self.point(p).position)).filter(ConicEntity::has_shoulder_between)
            }
            _ => None,
        }
    }

    /// [`Sketch::conic_as_it_was`] of a conic that has the point `shoulder` as its shoulder here as well.
    fn conic_with_shoulder(&self, id: EntityId, shoulder: SketchPointId) -> Option<ConicEntity<Vec3>> {
        match self.try_entity(id).map(|e| &e.geometry) {
            Some(EntityGeometry::Conic(was)) if was.shoulder == shoulder => self.conic_as_it_was(id),
            _ => None,
        }
    }

    /// Puts the shoulder of every conic where it lies in the triangle as it is now with the fullness the conic had in
    /// `before`: what carries some of the corners alone ([`Sketch::turned`]), or every point by itself
    /// ([`Sketch::laid_on`]), leaves the shoulder beside it. One that nothing moves ([`Sketch::is_held`]) or a
    /// constraint fixes stays, and so does that of a conic that is where it was, or that `before` does not have; that
    /// of an image goes where its original has it, with the sense of a step from `signs`
    /// ([`Sketch::signs_since`]).
    ///
    /// # Cost
    /// O(entities + constraints + n log n) for n conics.
    pub(crate) fn put_shoulders_in_their_triangles(&mut self, before: &Sketch, signs: &Sketch) {
        let mut placed = BTreeSet::new();
        let (mut conics, mut was) = (Vec::new(), Vec::new());
        for (id, entity) in self.own_entities() {
            if let EntityGeometry::Conic(conic) = &entity.geometry
                && let Some(as_it_was) = before.conic_with_shoulder(id, conic.shoulder)
                && !self.is_held(conic.shoulder)
                && placed.insert(conic.shoulder)
            {
                conics.push(*conic);
                was.push((id, as_it_was.fullness()));
            }
        }
        if conics.is_empty() {
            return;
        }
        for point in self.points_fixed_by_constraints() {
            placed.remove(&point);
        }
        for k in after_their_corners(&conics) {
            let (shoulder, (id, fullness)) = (conics[k].shoulder, was[k]);
            // Asked here, as a corner may be the shoulder of another conic that was just moved.
            if placed.contains(&shoulder) && !self.is_where_it_was(id, before) {
                let triangle = conics[k].map(|&p| self.point(p).position);
                self.set_position(shoulder, triangle.at_fullness(fullness));
            }
        }
        let conics = self.entities().filter_map(|(_, entity)| match &entity.geometry {
            EntityGeometry::Conic(conic) => Some(conic.shoulder),
            _ => None,
        });
        let shoulders: Vec<SketchPointId> = conics.collect();
        self.place_images(shoulders, signs);
    }

    /// The conics that turned over against `before`: the apex lies on the other side of the chord or on it, or the
    /// shoulder not between the two.
    ///
    /// # Cost
    /// O(entities).
    pub(crate) fn overturned_conics(&self, before: &Sketch) -> Vec<EntityId> {
        let conics = self.conics_since(before);
        let overturned = conics.filter(|(_, was, is)| !is.is_on_the_side_of(was) || !is.has_shoulder_between());
        overturned.map(|(id, ..)| id).collect()
    }

    /// The first conic whose points give no curve ([`ConicEntity::has_curve`]), e.g. as its shoulder does not lie
    /// between the chord and the apex, though they did in `before` or it is new since. Without images and without those
    /// the model holds.
    ///
    /// # Cost
    /// O(entities), and the curve of every conic.
    pub(crate) fn lost_conic(&self, before: &Sketch) -> Option<EntityId> {
        let was_none = |id: EntityId| match before.try_entity(id).map(|e| &e.geometry) {
            Some(EntityGeometry::Conic(was)) => !was.map(|&p| before.point(p).position).has_curve(),
            _ => false,
        };
        let lost = self
            .own_conics()
            .find(|(id, conic)| !conic.has_curve() && !was_none(*id));
        lost.map(|(id, _)| id)
    }

    /// The conics of the sketch by the places of their points, without images, which are as their originals, and
    /// without those the model holds.
    fn own_conics(&self) -> impl Iterator<Item = (EntityId, ConicEntity<Vec3>)> + '_ {
        let own = self
            .own_entities()
            .filter(|(_, entity)| entity.instance.is_none() && !entity.is_taken());
        own.filter_map(|(id, entity)| match &entity.geometry {
            EntityGeometry::Conic(conic) => Some((id, conic.map(|&p| self.point(p).position))),
            _ => None,
        })
    }

    /// The conics of the sketch that `before` has as well, by the places of their points there and here, which may be
    /// other points, e.g. where two were merged ([`Sketch::own_conics`]).
    pub(crate) fn conics_since<'a>(
        &'a self,
        before: &'a Sketch,
    ) -> impl Iterator<Item = (EntityId, ConicEntity<Vec3>, ConicEntity<Vec3>)> + 'a {
        self.own_conics()
            .filter_map(|(id, conic)| Some((id, before.conic_as_it_was(id)?, conic)))
    }

    /// Where a drag of `point` alone to `target` pulls it if it is the shoulder of a conic of the sketch: to the foot
    /// of the target on the way from the middle of the chord to the apex as they are, no nearer to either than
    /// [`DRAGGED_FULLNESS`] of it or than it lies already. The target itself for any other point, and for a shoulder
    /// whose fullness a dimension holds: there it takes the triangle along.
    ///
    /// # Cost
    /// O(entities + constraints).
    pub(crate) fn shoulder_pull(&self, point: SketchPointId, target: Vec3) -> Vec3 {
        let conic = self
            .own_entities()
            .find_map(|(id, e)| match &e.geometry {
                EntityGeometry::Conic(conic) if conic.shoulder == point => Some((id, conic)),
                _ => None,
            })
            .filter(|&(id, _)| !self.is_fullness_held(id));
        let Some((_, conic)) = conic else {
            return target;
        };
        let placed = conic.map(|&p| self.point(p).position);
        let was = placed.fullness();
        let aimed = ConicEntity {
            shoulder: target,
            ..placed
        };
        let least = smaller_exact(DRAGGED_FULLNESS, was, "a bound of the drag: at a tie either");
        let greatest = larger_exact(1.0 - DRAGGED_FULLNESS, was, "a bound of the drag: at a tie either");
        let rho = clamp_exact(
            aimed.fullness(),
            least,
            greatest,
            "a fraction the pointer chooses, kept off the ends of its way: at a bound the bound",
        );
        placed.at_fullness(rho)
    }

    /// Whether a dimension of the sketch holds the fullness of the conic: one on it, or on another instance of what it
    /// repeats, which is as full.
    fn is_fullness_held(&self, conic: EntityId) -> bool {
        let first = |mut entity: EntityId| {
            while let Some(instance) = self.entity(entity).instance {
                entity = instance.of;
            }
            entity
        };
        self.constraints().any(|(_, c)| match c.constraint {
            Constraint::Value(ValueConstraint::Rho { conic: held, .. }) => first(held) == first(conic),
            _ => false,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_support::{constrain, empty, entity, point};

    /// A conic on the points given by their places in `s`: start, end, apex, and a new shoulder at the fullness `rho`.
    fn conic(s: &mut Sketch, [start, end, apex]: [SketchPointId; 3], rho: f64) -> ConicEntity<SketchPointId> {
        let placed = ConicEntity {
            start,
            end,
            apex,
            shoulder: start,
        }
        .map(|&p| s.point(p).position);
        let at = placed.at_fullness(rho);
        let shoulder = point(s, at.x, at.y);
        let conic = ConicEntity {
            start,
            end,
            apex,
            shoulder,
        };
        entity(s, EntityGeometry::Conic(conic));
        conic
    }

    /// Two conics, the second with the shoulder of the first as its apex, given in the order `first` and then the
    /// other.
    fn chain(first_is_carrier: bool) -> (Sketch, [ConicEntity<SketchPointId>; 2]) {
        let mut s = empty();
        let [a, b, c, d, e] =
            [(0.0, 0.0), (10.0, 0.0), (4.0, 8.0), (-3.0, 6.0), (12.0, 7.0)].map(|(x, y)| point(&mut s, x, y));
        let first = conic(&mut s, [a, b, c], 0.4);
        let second = conic(&mut s, [d, e, first.shoulder], 0.7);
        if first_is_carrier {
            return (s, [first, second]);
        }
        // The same with the conic that depends on the other inserted before it.
        let mut turned = empty();
        let ids = [a, b, c, d, e, first.shoulder, second.shoulder].map(|p| {
            let at = s.point(p).position;
            (p, point(&mut turned, at.x, at.y))
        });
        let of = |p: &SketchPointId| ids.iter().find(|(old, _)| old == p).expect("a point of the chain").1;
        let conics = [first.map(of), second.map(of)];
        for conic in [conics[1], conics[0]] {
            entity(&mut turned, EntityGeometry::Conic(conic));
        }
        (turned, conics)
    }

    #[test]
    fn the_shoulders_of_a_chain_go_with_their_triangles_in_either_order() {
        for first_is_carrier in [true, false] {
            let (s, conics) = chain(first_is_carrier);
            let system = System::new(&s);
            let start = system.start();
            let shoulders = Shoulders::new(&s, &s, &system, &[]);
            assert!(!shoulders.is_empty());
            assert_eq!(shoulders.carried(&start).values(), start.values(), "nothing moved");
            // Every corner that is its own point somewhere else.
            let mut y = start.values().to_vec();
            let own = [
                conics[0].start,
                conics[0].end,
                conics[0].apex,
                conics[1].start,
                conics[1].end,
            ];
            for (k, p) in own.into_iter().enumerate() {
                let column = system.point_column(p);
                y[column] += [3.0, -1.0, 2.5, 0.4, -6.0][k];
                y[column + 1] += [1.0, 2.0, 9.0, -0.3, 2.0][k];
            }
            let x = shoulders.carried(&Vector::from_values(y));
            for (conic, rho) in conics.iter().zip([0.4, 0.7]) {
                let placed = conic.map(|&p| {
                    let column = system.point_column(p);
                    Vec3::new(x[column], x[column + 1], 0.0)
                });
                assert!(
                    placed.shoulder.dist(placed.at_fullness(rho)) < 1e-10,
                    "{first_is_carrier}: {placed:?}"
                );
            }
        }
    }

    #[test]
    fn a_conic_moved_by_the_shoulder_of_another_alone_gets_its_own_back_in_place() {
        for first_is_carrier in [true, false] {
            let (s, conics) = chain(first_is_carrier);
            let mut moved = s.clone();
            moved.set_position(conics[0].start, Vec3::new(-7.0, 2.0, 0.0));
            moved.put_shoulders_in_their_triangles(&s, &s);
            for (conic, rho) in conics.iter().zip([0.4, 0.7]) {
                let placed = conic.map(|&p| moved.point(p).position);
                let off = placed.shoulder.dist(placed.at_fullness(rho));
                assert!(off < 1e-10, "{first_is_carrier}: {placed:?} is not {rho} full");
            }
        }
    }

    #[test]
    fn the_jacobian_by_the_own_unknowns_matches_difference_quotients() {
        for first_is_carrier in [true, false] {
            let (s, _) = chain(first_is_carrier);
            let system = System::new(&s);
            let start = system.start();
            let shoulders = Shoulders::new(&s, &s, &system, &[]);
            let y = Vector::from_values(
                (0..system.unknowns())
                    .map(|k| start[k] + 0.3 * ((k * 7 % 5) as f64 - 2.0))
                    .collect(),
            );
            let (residuals, mut jacobian) = system.evaluate(&shoulders.carried(&y));
            shoulders.by_own(&mut jacobian, residuals.len());
            for column in 0..system.unknowns() {
                let at = |by: f64| {
                    let mut y = y.values().to_vec();
                    y[column] += by;
                    system.evaluate(&shoulders.carried(&Vector::from_values(y))).0
                };
                let (plus, minus) = (at(1e-5), at(-1e-5));
                for row in 0..residuals.len() {
                    let quotient = (plus[row] - minus[row]) / 2e-5;
                    assert!(
                        (jacobian[(row, column)] - quotient).abs() < 1e-7 * (1.0 + quotient.abs()),
                        "{first_is_carrier}, ({row}, {column}): {} against {quotient}",
                        jacobian[(row, column)]
                    );
                }
            }
        }
    }

    #[test]
    fn a_ring_of_shoulders_and_corners_ends_and_a_pulled_shoulder_is_left_out() {
        // Each of two conics has the shoulder of the other as its apex: both are listed, once.
        let mut s = empty();
        let at = [(0.0, 0.0), (10.0, 0.0), (0.0, 9.0), (10.0, 9.0), (5.0, 4.0), (5.0, 5.0)];
        let [a, b, c, d, p, q] = at.map(|(x, y)| point(&mut s, x, y));
        for (start, end, apex, shoulder) in [(a, b, q, p), (c, d, p, q)] {
            let conic = ConicEntity {
                start,
                end,
                apex,
                shoulder,
            };
            entity(&mut s, EntityGeometry::Conic(conic));
        }
        let system = System::new(&s);
        let listed = |pulled: &[SketchPointId]| Shoulders::new(&s, &s, &system, pulled).shoulders.len();
        assert_eq!((listed(&[]), listed(&[p]), listed(&[p, q])), (2, 1, 0));
        // Light where an equation is off by more than the resolution: here that of the conic whose shoulder is pulled.
        for (aside, light) in [(0.0, 1.0), (0.5 * LINEAR_RESOLUTION, 1.0), (1.0, SHOULDER_WEIGHT)] {
            let mut anchor = system.start();
            anchor[system.point_column(p)] += aside;
            let mut weights = Vector::from_values(vec![1.0; system.unknowns()]);
            Shoulders::new(&s, &s, &system, &[p]).weigh(&system, &anchor, &mut weights);
            let weight = |p| weights[system.point_column(p)];
            assert_eq!((weight(q), weight(p), weight(a)), (light, 1.0, 1.0), "{aside} aside");
        }
    }

    #[test]
    fn a_shoulder_is_pulled_along_its_median_and_not_to_its_ends() {
        let mut s = empty();
        let [a, b, c] = [(0.0, 0.0), (10.0, 0.0), (5.0, 8.0)].map(|(x, y)| point(&mut s, x, y));
        let drawn = conic(&mut s, [a, b, c], 0.5);
        let pulled = |s: &Sketch, x: f64, y: f64| s.shoulder_pull(drawn.shoulder, Vec3::new(x, y, 0.0));
        let foot = pulled(&s, 9.0, 6.0);
        assert!(foot.dist(Vec3::new(5.0, 6.0, 0.0)) < 1e-10, "the foot on the median");
        for (y, fullness) in [(-3.0, DRAGGED_FULLNESS), (30.0, 1.0 - DRAGGED_FULLNESS)] {
            assert!(pulled(&s, 5.0, y).dist(Vec3::new(5.0, 8.0 * fullness, 0.0)) < 1e-10);
        }
        let aside = Vec3::new(1.0, 2.0, 0.0);
        assert_eq!(
            s.shoulder_pull(a, aside),
            aside,
            "any other point goes where the pointer is"
        );
        // A conic already beyond the bounds stays there.
        let mut slight = empty();
        let [a, b, c] = [(0.0, 0.0), (10.0, 0.0), (5.0, 8.0)].map(|(x, y)| point(&mut slight, x, y));
        let slender = conic(&mut slight, [a, b, c], 0.004);
        let to = slight.shoulder_pull(slender.shoulder, Vec3::new(5.0, -1.0, 0.0));
        assert!(to.dist(Vec3::new(5.0, 8.0 * 0.004, 0.0)) < 1e-10);
        // Held by a dimension the shoulder takes the triangle along.
        let id = s.own_entities().next().expect("the conic").0;
        constrain(
            &mut s,
            Constraint::Value(ValueConstraint::Rho { conic: id, value: 0.5 }),
        );
        assert_eq!(pulled(&s, 9.0, 6.0), Vec3::new(9.0, 6.0, 0.0));
    }
}
