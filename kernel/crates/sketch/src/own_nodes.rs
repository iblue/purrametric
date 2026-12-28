//! The nodes of the splines through points that have nodes of their own, while a solve moves their points.
//!
//! A spline has its own nodes where the centripetal ones would give another curve: with a fit point more on its curve,
//! as a piece of another spline, converted from control points. They are those of one curve, through its points where
//! they are. A solve that moves the points asks for another curve, and with the nodes as they are that one would run
//! over a span that got long as fast as over the short one it was, far past the points beside it. So the nodes go
//! along: over each span the spline stays as fast as it was ([`pm_geometry::moved_nodes`]). A spline whose points stay
//! keeps its nodes to the last digit, and so its curve.

use std::sync::Arc;

use pm_geometry::moved_nodes;
use pm_numerics::{Vec3, equal_exact};

use crate::entity::{EntityGeometry, InterpolatingSplineEntity};
use crate::id::{EntityId, SketchPointId};
use crate::moving_curve::MovingCurve;
use crate::sketch::Sketch;

/// The curve of `geometry` with its points where they lie `at`, the nodes of its own gone along with them.
///
/// # Parameters
/// - `laid`: the places of the fit points, of a closed spline with the first repeated, that these nodes belong to
///   ([`Sketch::path_with_nodes`]); none for a curve without any.
///
/// # Cost
/// O(points), and two square roots per span of a spline with nodes of its own.
pub(crate) fn lying_with_nodes<K: Clone>(
    geometry: &EntityGeometry<K>,
    laid: Option<&[Vec3]>,
    at: impl Fn(&K) -> Vec3,
) -> EntityGeometry<Vec3> {
    let mut lying = geometry.map(at);
    if let (EntityGeometry::InterpolatingSpline(spline), Some(laid)) = (&mut lying, laid) {
        let there: Vec<Vec3> = spline.chain().copied().collect();
        let stays = equal_exact(
            there.as_slice(),
            laid,
            "places against those the nodes belong to: where none moved, the nodes stay to the last digit",
        );
        if let (false, Some(nodes)) = (stays, &spline.nodes) {
            spline.nodes = Some(moved_nodes(nodes, laid, &there));
        }
    }
    lying
}

impl Sketch {
    /// Lets the own nodes of the splines follow their points, which a solve moved to where this sketch has them. A
    /// spline that is a copy on another turn or an instance has those of its original.
    ///
    /// # Parameters
    /// - `solved`: the sketch before the change, in which the nodes a spline had there belong to the places of its
    ///   points there.
    /// - `edited`: the sketch the solve started from: the nodes that an edit gave a spline belong to the places there.
    ///
    /// # Preconditions
    /// This sketch has the entities of `edited`, with the nodes they have there.
    ///
    /// # Cost
    /// O(entities), and two square roots per span of a spline with nodes of its own.
    pub(crate) fn carry_own_nodes(&mut self, solved: &Sketch, edited: &Sketch) {
        let with_own: Vec<(EntityId, Option<EntityId>)> = self
            .entities()
            .filter(|(_, e)| own_nodes(&e.geometry).is_some())
            .map(|(id, e)| (id, e.copy.map(|c| c.of).or(e.instance.map(|i| i.of))))
            .collect();
        for &(id, _) in with_own.iter().filter(|(_, original)| original.is_none()) {
            self.carry_nodes_of(id, solved, edited);
        }
        for &(id, original) in &with_own {
            let Some(original) = original else { continue };
            let own = |id: EntityId| own_nodes(&self.entity(id).geometry)?.nodes.as_ref();
            let has_them = equal_exact(
                &own(id),
                &own(original),
                "nodes against those they were copied from: only other ones are written",
            );
            if !has_them && let Some(nodes) = own(original).cloned() {
                self.set_nodes(id, nodes);
            }
        }
    }

    /// Lets the own nodes of the entity `id` follow its points to where this sketch has them; nothing for an entity
    /// without any.
    ///
    /// # Preconditions
    /// As [`Sketch::carry_own_nodes`].
    pub(crate) fn carry_nodes_of(&mut self, id: EntityId, solved: &Sketch, edited: &Sketch) {
        if let Some(nodes) = self.carried_nodes(id, solved, edited) {
            self.set_nodes(id, nodes);
        }
    }

    /// The curve of the entity `id` by its points, with the own nodes it has in `laid` ([`Sketch::path_with_nodes`]).
    ///
    /// # Preconditions
    /// As [`Sketch::path_with_nodes`].
    pub(crate) fn moving_curve(&self, id: EntityId, laid: &Sketch) -> MovingCurve<SketchPointId> {
        let (geometry, laid) = self.path_with_nodes(id, laid);
        MovingCurve {
            geometry,
            laid: laid.map(Arc::new),
        }
    }

    /// The geometry of the entity `id` with the own nodes it has in `laid`, and the places of its points there that
    /// these belong to; none for one without nodes of its own.
    ///
    /// # Preconditions
    /// `laid` has the entity as it is here but for its nodes, and the points of it.
    pub(crate) fn path_with_nodes(
        &self,
        id: EntityId,
        laid: &Sketch,
    ) -> (EntityGeometry<SketchPointId>, Option<Vec<Vec3>>) {
        let geometry = &self.entity(id).geometry;
        let there = laid.try_entity(id).and_then(|e| own_nodes(&e.geometry));
        match (geometry, there) {
            (EntityGeometry::InterpolatingSpline(_), Some(spline)) => (
                EntityGeometry::InterpolatingSpline(spline.clone()),
                Some(laid.chain_of(spline)),
            ),
            _ => (geometry.clone(), None),
        }
    }

    /// The own nodes of the spline `id` for where its points are in this sketch; none where they stay as they are,
    /// because no point of it moved.
    ///
    /// # Preconditions
    /// As [`Sketch::carry_own_nodes`]; the spline has nodes of its own.
    fn carried_nodes(&self, id: EntityId, solved: &Sketch, edited: &Sketch) -> Option<Vec<f64>> {
        let spline = own_nodes(&self.entity(id).geometry)?;
        let nodes = spline.nodes.as_ref()?;
        // The spline as it was before the change, if the edit left its nodes as they were.
        let before = solved.try_entity(id).and_then(|e| own_nodes(&e.geometry));
        let has_its_nodes = |before: &InterpolatingSplineEntity<SketchPointId>| {
            before.is_closed() == spline.is_closed()
                && equal_exact(
                    &before.nodes,
                    &spline.nodes,
                    "stored nodes, copied where the edit left them alone and new numbers where it did not",
                )
        };
        let (was, there) = match before.filter(|before| has_its_nodes(before)) {
            Some(before) => (before, solved),
            None => (
                own_nodes(&edited.entity(id).geometry).expect("a solve changes no entity but its places"),
                edited,
            ),
        };
        let (was, is) = (there.chain_of(was), self.chain_of(spline));
        let has_stayed = equal_exact(
            &was,
            &is,
            "places the solve left alone are the same numbers; one moved by its noise moves the nodes by as little",
        );
        (!has_stayed).then(|| moved_nodes(nodes, &was, &is))
    }

    /// The places of the fit points of `spline` in this sketch, one per node ([`InterpolatingSplineEntity::chain`]).
    fn chain_of(&self, spline: &InterpolatingSplineEntity<SketchPointId>) -> Vec<Vec3> {
        spline.chain().map(|&point| self.point(point).position).collect()
    }

    /// Replaces the own nodes of the spline `id`.
    ///
    /// # Preconditions
    /// `id` is a spline through points, and `nodes` are nodes for its points.
    fn set_nodes(&mut self, id: EntityId, nodes: Vec<f64>) {
        let mut geometry = self.entity(id).geometry.clone();
        let EntityGeometry::InterpolatingSpline(spline) = &mut geometry else {
            panic!("only a spline through points has nodes");
        };
        spline.nodes = Some(nodes);
        self.set_geometry(id, geometry);
    }
}

/// The spline through points of a geometry, if it is one with nodes of its own.
fn own_nodes<P>(geometry: &EntityGeometry<P>) -> Option<&InterpolatingSplineEntity<P>> {
    match geometry {
        EntityGeometry::InterpolatingSpline(spline) if spline.nodes.is_some() => Some(spline),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use pm_geometry::{CubicEnds, CurveEval};
    use pm_naming::Name;
    use pm_numerics::LINEAR_RESOLUTION;

    use super::*;
    use crate::constraint::GeometricConstraint;
    use crate::edit::{SketchEdit, SketchRef, SplitPlace};
    use crate::pattern::{LinearStep, PatternDirection, PatternSpec, Spacing, StepSpec};
    use crate::test_support::{build, condition, created, entity_id, line_edits, named, position, spline_edits};

    const NATURAL: CubicEnds<SketchRef> = CubicEnds::Open([None, None]);

    /// A wave with a crest at its second point and one point more beside that, 4 mm before it: the spline and the
    /// point.
    fn wave_with_a_point_more(ends: CubicEnds<SketchRef>) -> (Sketch, Name, Name) {
        let (s, c) = build(&spline_edits(
            0,
            &[(-40.0, 0.0), (-15.0, 25.0), (10.0, -10.0), (40.0, 15.0)],
            ends,
        ));
        let spline = c[4][0].clone();
        let (s, made) = s
            .edit(&[SketchEdit::InsertSplinePoint {
                entity: named(&spline),
                near: Vec3::new(-19.0, 25.4, 0.0),
            }])
            .expect("a point on the curve");
        (s, spline, made[0][0].clone())
    }

    /// The point pulled to `target` in so many steps and let go.
    fn dragged(s: &Sketch, point: &Name, target: Vec3, steps: u32) -> Sketch {
        let from = position(s, point);
        let way = (1..=steps).map(|k| from + (target - from) * (f64::from(k) / f64::from(steps)));
        let pulled = way.fold(s.clone(), |now, to| now.drag(point, to).expect("a free point"));
        pulled.edit(&[]).expect("let go").0
    }

    /// The largest distance of two splines at the same parameters.
    fn apart(a: &Sketch, b: &Sketch, spline: &Name) -> f64 {
        let [a, b] = [a, b].map(|s| s.entity_curve(entity_id(s, spline)).expect("valid").expect("a curve"));
        let at = (0..=200).map(|k| f64::from(k) / 200.0);
        at.map(|t| a.curve.eval(t).dist(b.curve.eval(t))).fold(0.0, f64::max)
    }

    /// The longest way from a place of the spline to the polygon of its fit points.
    fn beside_its_points(s: &Sketch, spline: &Name) -> f64 {
        let id = entity_id(s, spline);
        let curve = s.entity_curve(id).expect("valid").expect("a curve").curve;
        let EntityGeometry::InterpolatingSpline(through) = &s.entity(id).geometry else {
            panic!("a spline through points");
        };
        let chain = s.chain_of(through);
        let from_chord = |p: Vec3, a: Vec3, b: Vec3| {
            let share = ((p - a).dot(b - a) / (b - a).dot(b - a)).clamp(0.0, 1.0);
            p.dist(a + (b - a) * share)
        };
        let nearest = |p: Vec3| {
            let chords = chain.windows(2).map(|pair| from_chord(p, pair[0], pair[1]));
            chords.fold(f64::INFINITY, f64::min)
        };
        let places = (0..=400).map(|k| curve.eval(f64::from(k) / 400.0));
        places.map(nearest).fold(0.0, f64::max)
    }

    #[test]
    fn a_point_inserted_beside_another_and_dragged_away_draws_no_loop() {
        for ends in [NATURAL, CubicEnds::Closed] {
            let (s, spline, point) = wave_with_a_point_more(ends.clone());
            for target in [(-40.0, 45.0), (0.0, 40.0), (-60.0, -20.0), (20.0, 20.0)] {
                let after = dragged(&s, &point, Vec3::new(target.0, target.1, 0.0), 5);
                // With the nodes as they were it was 24 to 97 mm.
                let beside = beside_its_points(&after, &spline);
                assert!(beside < 17.0, "{ends:?} to {target:?}: {beside} mm beside its points");
            }
        }
    }

    #[test]
    fn a_dragged_point_brings_the_spline_back_and_comes_out_alike_in_small_steps_and_in_one() {
        for ends in [NATURAL, CubicEnds::Closed] {
            let (s, spline, point) = wave_with_a_point_more(ends);
            let (start, target) = (position(&s, &point), Vec3::new(5.0, 60.0, 0.0));
            let (slowly, at_once) = (dragged(&s, &point, target, 40), dragged(&s, &point, target, 1));
            assert!(apart(&slowly, &at_once, &spline) < 1e-9);
            assert!(apart(&slowly, &s, &spline) > 10.0);
            assert!(apart(&dragged(&slowly, &point, start, 7), &s, &spline) < 1e-9);
        }
    }

    #[test]
    fn a_spline_whose_points_stay_keeps_its_nodes_to_the_last_digit() {
        let (s, spline, _) = wave_with_a_point_more(NATURAL);
        let (more, c) = s
            .edit(&line_edits(0, 50.0, 50.0, 70.0, 60.0))
            .expect("a line beside it");
        let away = dragged(&more, &c[0][0], Vec3::new(80.0, 10.0, 0.0), 3);
        assert_eq!(away.entity(entity_id(&away, &spline)), s.entity(entity_id(&s, &spline)));
    }

    #[test]
    fn a_point_dragged_onto_its_neighbour_stops_beside_it_and_goes_on_past_it() {
        let (s, spline, point) = wave_with_a_point_more(NATURAL);
        let neighbour = Vec3::new(-15.0, 25.0, 0.0);
        let way = position(&s, &point).dist(neighbour);
        let on_it = s.drag(&point, neighbour).expect("the pointer may go there");
        // With both at one place it would be no curve.
        let beside = position(&on_it, &point).dist(neighbour);
        assert!(beside > LINEAR_RESOLUTION && beside < way / 32.0, "{beside} of {way}");
        assert!(on_it.entity_curve(entity_id(&on_it, &spline)).is_ok());
        let EntityGeometry::InterpolatingSpline(through) = &on_it.entity(entity_id(&on_it, &spline)).geometry else {
            panic!("a spline through points");
        };
        assert!(through.has_valid_nodes());
        let beyond = dragged(&on_it, &point, Vec3::new(-19.0, 40.0, 0.0), 1);
        let straight = dragged(&s, &point, Vec3::new(-19.0, 40.0, 0.0), 1);
        assert!(apart(&beyond, &straight, &spline) < 1e-6);
    }

    #[test]
    fn a_piece_of_a_spline_is_the_old_curve_until_its_points_move_and_then_follows_them() {
        let (s, c) = build(&spline_edits(
            0,
            &[(-40.0, 0.0), (-15.0, 25.0), (10.0, -10.0), (40.0, 15.0)],
            NATURAL,
        ));
        // A piece from just before a fit point on: its first span is short.
        let at = SplitPlace::Nearest(Vec3::new(-16.0, 25.3, 0.0));
        let entity = named(&c[4][0]);
        let (s, made) = s.edit(&[SketchEdit::Split { entity, at }]).expect("it splits");
        let piece = made[0]
            .iter()
            .rfind(|name| {
                s.object(name).is_ok_and(|_| {
                    s.entity_id(name)
                        .is_ok_and(|e| own_nodes(&s.entity(e).geometry).is_some())
                })
            })
            .expect("the second piece");
        let after = dragged(&s, &c[1][0], Vec3::new(20.0, 45.0, 0.0), 5);
        let beside = beside_its_points(&after, piece);
        assert!(beside < 25.0, "{beside} mm beside its points");
    }

    #[test]
    fn an_end_merged_into_a_point_far_away_takes_the_nodes_along() {
        let (s, spline, _) = wave_with_a_point_more(NATURAL);
        let (s, c) = s
            .edit(&line_edits(0, 150.0, 60.0, 170.0, 60.0))
            .expect("a line far away");
        let end = s.entity(entity_id(&s, &spline)).geometry.ends().expect("open").1;
        let end = s.point(end).name.clone();
        let merged = s.merge_points(&c[0][0], &end).expect("one point");
        let pulled = dragged(&s, &end, position(&merged, &c[0][0]), 3);
        assert!(apart(&merged, &pulled, &spline) < 1e-6);
    }

    #[test]
    fn an_instance_has_the_nodes_of_its_original() {
        let (s, spline, point) = wave_with_a_point_more(NATURAL);
        let step = LinearStep {
            along: None,
            reverse: false,
            distance: 120.0,
        };
        let layout = PatternSpec::Linear {
            first: PatternDirection {
                step: StepSpec::New(step),
                spacing: Spacing::Step,
                count: 3,
            },
            second: None,
        };
        let edits = [SketchEdit::AddPattern {
            seeds: vec![named(&spline)],
            layout,
            expressions: Default::default(),
            skipped: Vec::new(),
        }];
        let (s, _) = s.edit(&edits).expect("a row");
        let after = dragged(&s, &point, Vec3::new(-30.0, 60.0, 0.0), 4);
        let id = entity_id(&after, &spline);
        let nodes = |s: &Sketch, id: EntityId| own_nodes(&s.entity(id).geometry).and_then(|own| own.nodes.clone());
        assert_ne!(nodes(&after, id), nodes(&s, entity_id(&s, &spline)));
        let instances: Vec<EntityId> = after
            .entities()
            .filter(|(_, e)| e.instance.is_some_and(|instance| instance.of == id))
            .map(|(id, _)| id)
            .collect();
        assert_eq!(instances.len(), 2);
        for instance in instances {
            assert_eq!(nodes(&after, instance), nodes(&after, id));
        }
    }

    #[test]
    fn a_dimension_that_moves_a_point_moves_the_nodes_as_a_drag_does() {
        let (s, spline, point) = wave_with_a_point_more(NATURAL);
        let fixed = s.entity(entity_id(&s, &spline)).geometry.points();
        let fix = fixed.into_iter().filter(|&p| s.point(p).name != point).map(|p| {
            condition(GeometricConstraint::Fix {
                point: named(&s.point(p).name),
            })
        });
        let mut edits: Vec<SketchEdit> = fix.collect();
        edits.push(SketchEdit::AddPoint {
            position: Vec3::new(-10.0, 70.0, 0.0),
        });
        edits.push(condition(GeometricConstraint::Fix {
            point: created(edits.len() - 1, 0),
        }));
        let held = s.edit(&edits).expect("the others are held");
        let target = &held.1[edits.len() - 2][0];
        let merged = held.0.merge_points(target, &point).expect("the point goes there");
        let pulled = dragged(&s, &point, Vec3::new(-10.0, 70.0, 0.0), 1);
        assert!(apart(&merged, &pulled, &spline) < 1e-6);
    }
}
