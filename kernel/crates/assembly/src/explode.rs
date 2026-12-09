//! The shown poses of an exploded view: the solved poses followed by the motions of the view's steps, in step order.

use pm_analysis::prelude::*;
use pm_features::{Located, State};
use pm_naming::Name;
use pm_numerics::{Box3, Transform};

use crate::assembly::{ExplodeMotion, Moved};
use crate::derive::bodies_box;
use crate::document::AssemblyDocument;
use crate::error::AssemblyError;
use crate::occurrence::{Occurrence, OccurrencePath};
use crate::pose::Pose;

/// The shown pose of an occurrence in an exploded view.
#[derive(Clone, Debug, PartialEq)]
pub struct Shown {
    /// The occurrence.
    pub path: OccurrencePath,
    /// Its shown pose in the root.
    pub pose: Pose,
    /// The bodies of its definition a step moved on their own, by name, with their shown poses; the other bodies
    /// lie at `pose`.
    pub bodies: Vec<(Name, Pose)>,
}

/// The shown poses of an exploded view, and what its steps name that is not there.
#[derive(Clone, Debug, PartialEq)]
pub struct Exploded {
    /// The shown poses in the order of [`AssemblyDocument::occurrences`], the suppressed occurrences left out.
    pub shown: Vec<Shown>,
    /// Per step the objects it names that are not there: an occurrence that is gone or suppressed, a body its
    /// definition does not have.
    pub missing: Vec<(Name, Moved)>,
}

/// An occurrence while the steps are applied: the motion after its solved pose, and those of single bodies.
struct Moving<'a> {
    occurrence: &'a Occurrence,
    extra: Transform,
    bodies: Vec<(Name, Transform)>,
}

impl Moving<'_> {
    /// The motion of the body `body`: its own, or the occurrence's.
    fn body_motion(&self, body: &Name) -> Transform {
        self.bodies
            .iter()
            .find(|(b, _)| b == body)
            .map_or(self.extra, |(_, m)| *m)
    }

    /// The pose of the occurrence then `extra`.
    fn placed(&self, extra: &Transform) -> Transform {
        self.occurrence.pose.motion().then(extra)
    }
}

impl AssemblyDocument {
    /// The shown poses of every occurrence of the root that is not suppressed, in the exploded view `view`: its solved
    /// pose followed by the motions of the steps that move it or an occurrence above it on its path, in step order. A
    /// step that names a body moves only that body. A spread moves each named object by the factor times the offset
    /// of the centre of its box from the centre of the box of all named objects, the boxes in the shown poses before
    /// the step; an object without a box does not move.
    ///
    /// # Errors
    /// [`AssemblyError::UnknownName`] if the root has no exploded view `view`.
    ///
    /// # Preconditions
    /// The document is regenerated.
    ///
    /// # Cost
    /// The occurrences once; per step O(occurrences) to find what it moves, and for a spread the boxes of the bodies
    /// it moves.
    pub fn shown(&self, view: &Name) -> Result<Exploded, AssemblyError> {
        let view = self
            .root_assembly()
            .explodes()
            .iter()
            .find(|v| v.name == *view)
            .ok_or_else(|| AssemblyError::UnknownName { name: view.clone() })?;
        let occurrences = self.occurrences();
        let mut moving: Vec<Moving<'_>> = occurrences
            .list
            .iter()
            .filter(|o| !o.suppressed)
            .map(|occurrence| Moving {
                occurrence,
                extra: Transform::IDENTITY,
                bodies: Vec::new(),
            })
            .collect();
        let mut missing = Vec::new();
        for step in &view.steps {
            let mut targets: Vec<(&Moved, Vec<usize>)> = Vec::new();
            for moved in &step.moved {
                let under: Vec<usize> = (0..moving.len())
                    .filter(|&k| match &moved.body {
                        None => moving[k].occurrence.path.starts_with(&moved.path),
                        Some(body) => {
                            moving[k].occurrence.path == moved.path && self.body_of(&moving[k], body).is_some()
                        }
                    })
                    .collect();
                if under.is_empty() {
                    missing.push((step.name.clone(), moved.clone()));
                } else {
                    targets.push((moved, under));
                }
            }
            let motions: Vec<Transform> = match step.motion {
                ExplodeMotion::Translate { direction, distance } => {
                    vec![Transform::from_translation(direction * distance); targets.len()]
                }
                ExplodeMotion::Rotate { origin, axis, angle } => {
                    vec![Transform::from_rotation_about(origin, axis, angle); targets.len()]
                }
                ExplodeMotion::Spread { factor } => {
                    let boxes: Vec<Box3> = targets
                        .iter()
                        .map(|(moved, under)| self.moved_box(&moving, moved, under))
                        .collect();
                    let all = boxes.iter().fold(Box3::empty(), |a, b| a.union(b));
                    boxes
                        .iter()
                        .map(|b| match b.is_empty() {
                            true => Transform::IDENTITY,
                            false => Transform::from_translation((b.center() - all.center()) * factor),
                        })
                        .collect()
                }
            };
            for ((moved, under), motion) in targets.iter().zip(motions) {
                for &k in under {
                    let target = &mut moving[k];
                    match &moved.body {
                        None => {
                            target.extra = target.extra.then(&motion);
                            for (_, own) in &mut target.bodies {
                                *own = own.then(&motion);
                            }
                        }
                        Some(body) => {
                            let moved_body = target.body_motion(body).then(&motion);
                            match target.bodies.iter_mut().find(|(b, _)| b == body) {
                                Some((_, own)) => *own = moved_body,
                                None => target.bodies.push((body.clone(), moved_body)),
                            }
                        }
                    }
                }
            }
        }
        let shown = moving
            .iter()
            .map(|m| Shown {
                path: m.occurrence.path.clone(),
                pose: Pose::new(m.placed(&m.extra)),
                bodies: m
                    .bodies
                    .iter()
                    .map(|(b, own)| (b.clone(), Pose::new(m.placed(own))))
                    .collect(),
            })
            .collect();
        Ok(Exploded { shown, missing })
    }

    /// The state of the occurrence of `moving` and its body named `body`, if it has one.
    fn body_of<'s>(&'s self, moving: &Moving<'_>, body: &Name) -> Option<(&'s State, pm_topology::BodyId)> {
        let state = self.state(moving.occurrence.member.definition)?;
        match state.locate(body)? {
            Located::Body(id) => Some((state, id)),
            _ => None,
        }
    }

    /// The box of what `moved` names, the occurrences `under` it in their current shown poses.
    fn moved_box(&self, moving: &[Moving<'_>], moved: &Moved, under: &[usize]) -> Box3 {
        let mut bounds = Box3::empty();
        for &k in under {
            let m = &moving[k];
            let Some(state) = self.state(m.occurrence.member.definition) else {
                continue;
            };
            match &moved.body {
                Some(body) => {
                    if let Some((state, id)) = self.body_of(m, body) {
                        let motion = m.placed(&m.body_motion(body));
                        bounds = bounds.union(&state.world().body(id).bounding_box(&motion));
                    }
                }
                None if m.bodies.is_empty() => bounds = bounds.union(&bodies_box(state, &m.placed(&m.extra))),
                None => {
                    for &id in state.bodies() {
                        let name = state.world().body(id).name();
                        let motion = m.placed(&m.body_motion(name));
                        bounds = bounds.union(&state.world().body(id).bounding_box(&motion));
                    }
                }
            }
        }
        bounds
    }
}
