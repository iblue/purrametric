//! What a user deletes in a sketch that is linked to the block: every relation, every entity, every point and every
//! derivation. What goes with it depends on it, all else stays where it was, and the sketch goes on with the model.

use std::collections::{BTreeMap, BTreeSet};

use pm_api::errors::Refusal;
use pm_naming::Name;
use pm_protocol::sketch::{SketchOp, SketchRef as R};
use pm_sketch::{Constraint, EntityGeometry, GeometricConstraint, PatternLayout, SketchContent, SketchError};

use crate::bench::said;
use crate::scene::{Scene, block};
use crate::{Linked, is_played, is_same, linked, links, report, row};

/// A kind of object of a sketch, with the operation that deletes one.
struct Kind {
    name: &'static str,
    names: fn(&SketchContent) -> Vec<Name>,
    remove: fn(R) -> SketchOp,
}

const KINDS: [Kind; 5] = [
    Kind {
        name: "relation",
        names: |c| c.constraints.iter().map(|c| c.name.clone()).collect(),
        remove: |constraint| SketchOp::RemoveConstraint { constraint },
    },
    Kind {
        name: "entity",
        names: |c| c.entities.iter().map(|e| e.name.clone()).collect(),
        remove: |entity| SketchOp::RemoveEntity { entity },
    },
    Kind {
        name: "point",
        names: |c| c.points.iter().map(|p| p.name.clone()).collect(),
        remove: |point| SketchOp::RemovePoint { point },
    },
    Kind {
        name: "derivation",
        names: |c| c.derivations.iter().map(|d| d.name.clone()).collect(),
        remove: |derivation| SketchOp::RemoveDerivation { derivation },
    },
    Kind {
        name: "pattern",
        names: |c| c.patterns.iter().map(|p| p.name.clone()).collect(),
        remove: |pattern| SketchOp::RemovePattern { pattern },
    },
];

/// The names of everything in a sketch.
fn names(content: &SketchContent) -> BTreeSet<Name> {
    KINDS.iter().flat_map(|kind| (kind.names)(content)).collect()
}

/// What each object of a sketch stands on: with one of these gone it may go.
fn stands_on(content: &SketchContent) -> BTreeMap<Name, Vec<Name>> {
    let points = content.points.iter().map(|p| {
        let instance = p.instance.iter().flat_map(|i| [i.pattern.clone(), i.of.clone()]);
        (p.name.clone(), p.derivations.iter().cloned().chain(instance).collect())
    });
    let entities = content.entities.iter().map(|e| {
        let instance = e.instance.iter().flat_map(|i| [i.pattern.clone(), i.of.clone()]);
        let on = e.geometry.points().into_iter().chain(e.derivations.iter().cloned());
        (e.name.clone(), on.chain(instance).collect())
    });
    let constraints = content.constraints.iter().map(|c| {
        let on = c.constraint.points().into_iter().chain(c.constraint.entities());
        (c.name.clone(), on.chain(contact_of(content, &c.constraint)).collect())
    });
    let patterns = content.patterns.iter().map(|p| {
        let center = match &p.layout {
            PatternLayout::Circular { center, .. } => Some(center),
            PatternLayout::Linear { .. } => None,
        };
        let layout = p.layout.steps().chain(center).cloned();
        (p.name.clone(), p.seeds.iter().cloned().chain(layout).collect())
    });
    points.chain(entities).chain(constraints).chain(patterns).collect()
}

/// The relations that hold a point of the one curve on the other for a tangency of a conic, which is one at that point
/// only. That of lines and arcs needs none.
fn contact_of(content: &SketchContent, constraint: &Constraint<Name, Name>) -> Vec<Name> {
    let Constraint::Geometric(GeometricConstraint::Tangent { curve_a, curve_b }) = constraint else {
        return Vec::new();
    };
    let geometry = |name: &Name| content.entities.iter().find(|e| e.name == *name).map(|e| &e.geometry);
    let curves = [curve_a, curve_b];
    if !curves
        .iter()
        .any(|curve| matches!(geometry(curve), Some(EntityGeometry::Conic(_))))
    {
        return Vec::new();
    }
    let is_contact = |constraint: &Constraint<Name, Name>| match constraint {
        Constraint::Geometric(GeometricConstraint::PointOnCurve { curve, .. }) => curves.contains(&curve),
        _ => false,
    };
    let holding = content.constraints.iter().filter(|c| is_contact(&c.constraint));
    holding.map(|c| c.name.clone()).collect()
}

/// What went although nothing it stood on did, and no entity that went stood on it: a point goes with the last entity
/// on it, a derivation with the last thing that used it.
fn gone_for_nothing(before: &SketchContent, after: &SketchContent, deleted: &Name) -> Vec<Name> {
    let (was, is) = (names(before), names(after));
    let gone: BTreeSet<&Name> = was.difference(&is).collect();
    let on = stands_on(before);
    let is_hit = |name: &Name| {
        let falls = on.get(name).is_some_and(|on| on.iter().any(|n| gone.contains(n)));
        let bore = gone.iter().any(|g| on.get(*g).is_some_and(|on| on.contains(name)));
        name == deleted || falls || bore
    };
    gone.iter().copied().filter(|name| !is_hit(name)).cloned().collect()
}

/// Whether an object may not be deleted by itself, as something else made it.
fn is_a_part(refusal: &Refusal) -> bool {
    matches!(refusal, Refusal::Sketch(SketchError::Derived(_) | SketchError::Held(_)))
}

/// Deletes an object of a linked sketch and takes the part through the first steps of its scene; what goes wrong.
fn goes(scene: &Scene, linked: &mut Linked, kind: &Kind, object: &Name) -> Result<(), String> {
    let sketch = linked.sketch.clone();
    let before = linked.model.bench.solved(&sketch).content();
    let named = linked.model.bench.n(object);
    match linked.model.bench.edit(&sketch, &[(kind.remove)(named)]) {
        Ok(_) => {}
        Err(refusal) if is_a_part(&refusal) => return Ok(()),
        Err(refusal) => return Err(format!("refused: {refusal:?}")),
    }
    let regenerated = linked.model.bench.update();
    regenerated.map_err(|e| format!("does not regenerate: {}", said(&e.error)))?;
    let after = linked.model.bench.solved(&sketch).content();
    if names(&after).contains(object) {
        return Err("is still there".to_string());
    }
    let gone = gone_for_nothing(&before, &after, object);
    if !gone.is_empty() {
        let gone: Vec<String> = gone.iter().map(Name::to_text).collect();
        return Err(format!("took {} along", gone.join(", ")));
    }
    let place =
        |content: &SketchContent, name: &Name| content.points.iter().find(|p| p.name == *name).map(|p| p.position);
    // A spline that lost one of its points runs elsewhere, and a relation on it moves the others.
    let bent: BTreeSet<Name> = before
        .entities
        .iter()
        .filter(|e| e.geometry.points().contains(object) && names(&after).contains(&e.name))
        .flat_map(|e| e.geometry.points())
        .collect();
    for point in after.points.iter().filter(|p| !bent.contains(&p.name)) {
        if let Some(was) = place(&before, &point.name)
            && was.dist(point.position) > crate::CAME_BACK
        {
            return Err(format!("moved {}", point.name.to_text()));
        }
    }
    for step in &scene.steps[..STEPS] {
        let set = linked.model.set(step);
        set.map_err(|e| format!("at {step:?}: {}", said(&e.error)))?;
    }
    let set = linked.model.set(scene.start);
    set.map_err(|e| format!("does not come back: {}", said(&e.error)))?;
    let mut again = linked.model.bench.reopened();
    again.update().map_err(|e| format!("reopened: {}", said(&e.error)))?;
    match is_same(
        &again.solved(&sketch).content(),
        &linked.model.bench.solved(&sketch).content(),
    ) {
        true => Ok(()),
        false => Err("reopened, it lies elsewhere".to_string()),
    }
}

/// Of how many deletions one is tried every time.
const SHARE: usize = 11;

/// How many steps of the scene follow a deletion: those in which the block keeps its planes.
const STEPS: usize = 3;

#[test]
fn what_is_deleted_in_a_linked_sketch_takes_only_what_stands_on_it() {
    let scene = block();
    let (mut count, mut wrong) = (0, BTreeMap::<String, Vec<String>>::new());
    for place in &scene.places {
        for source in &scene.sources {
            for link in links(place) {
                let Some(Ok(linked)) = linked(&scene, place, source, link) else {
                    continue;
                };
                let content = linked.model.bench.solved(&linked.sketch).content();
                for kind in &KINDS {
                    for object in (kind.names)(&content) {
                        count += 1;
                        if !is_played(count, SHARE) {
                            continue;
                        }
                        if let Err(found) = goes(&scene, &mut linked.clone(), kind, &object) {
                            let of = wrong.entry(row(&scene, place, source, link)).or_default();
                            of.push(format!("{} {}: {found}", kind.name, object.to_text()));
                        }
                    }
                }
            }
        }
    }
    report(count, &wrong);
}
