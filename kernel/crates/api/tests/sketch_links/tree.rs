//! What a user does in the tree of the part around a sketch that is linked to the block: features before the sketch are
//! suppressed and brought back, deleted and moved behind it, the marker goes back over the sketch, the sketch the block
//! is made from is drawn as it was, and the sketch is copied, moved and linked by a feature of its own.
//!
//! What was taken back leaves the sketch as it was before, point for point; what was brought back leaves it as it was
//! after.

use pm_features::FeatureFailure;
use pm_sketch::SketchContent;
use std::collections::BTreeMap;

use crate::bench::said;
use crate::event::{BLOCK, EVENTS, Event};
use crate::scene::block;
use crate::{Linked, is_played, is_same, linked, links, report};

/// What the sketch of a link is after a change of the tree: solved, or the error it fails with.
type After = Result<SketchContent, String>;

/// What becomes of the linked sketch when the part regenerates.
fn after(linked: &mut Linked) -> After {
    let regenerated = linked.model.bench.update();
    outcome(regenerated, linked)
}

/// The sketch of a link after a regeneration of its part.
fn outcome(regenerated: Result<(), FeatureFailure>, linked: &Linked) -> After {
    regenerated
        .map(|()| linked.model.bench.solved(&linked.sketch).content())
        .map_err(|e| format!("{} fails: {}", e.feature_name.to_text(), said(&e.error)))
}

/// Compares what a sketch is with what it was; what is off.
fn is_as_it_was(what: &str, is: &After, was: &After) -> Result<(), String> {
    match (is, was) {
        (Ok(is), Ok(was)) if is_same(is, was) => Ok(()),
        (Ok(_), Ok(_)) => Err(format!("{what}: it lies elsewhere")),
        (Err(is), Err(was)) if is == was => Ok(()),
        (is, was) => {
            let said = |a: &After| a.as_ref().err().cloned().unwrap_or("it solves".to_string());
            Err(format!("{what}: {}, and before: {}", said(is), said(was)))
        }
    }
}

/// Runs an event of the block on a part with a link, and takes it back and brings it again in every way the tree has;
/// what goes wrong.
fn comes_and_goes(event: &Event, linked: &mut Linked) -> Vec<String> {
    let before = after(linked);
    let count = linked.model.bench.part.features().len();
    let drawn = linked.model.bench.part.features()[0].clone();
    let happened = (event.run)(&mut linked.model);
    let then = outcome(happened, linked);
    let inserted = BLOCK..BLOCK + linked.model.bench.part.features().len() - count;
    let mut found = Vec::new();
    let mut compare = |what: &str, linked: &mut Linked, was: &After| {
        let is = after(linked);
        found.extend(is_as_it_was(what, &is, was).err());
    };
    if inserted.is_empty() {
        // The sketch of the block is drawn as it was, then as the event left it.
        let changed = linked.model.bench.part.features()[0].clone();
        linked.model.bench.part.replace(0, drawn);
        compare("drawn as it was", linked, &before);
        linked.model.bench.part.replace(0, changed);
        compare("drawn otherwise again", linked, &then);
        return found;
    }
    let suppress = |linked: &mut Linked, suppressed: bool| {
        for at in inserted.clone() {
            linked.model.bench.part.suppress(at, suppressed);
        }
    };
    suppress(linked, true);
    compare("suppressed", linked, &before);
    suppress(linked, false);
    compare("brought back", linked, &then);
    linked.model.bench.part.set_rollback(BLOCK);
    linked.model.bench.update().expect("the block regenerates");
    linked.model.bench.part.set_rollback(count + inserted.len());
    compare("rolled back over it", linked, &then);
    // What the sketch holds on now may be made by the features it would stand before.
    let at = linked.model.bench.at(&linked.sketch);
    if linked.model.bench.part.move_feature(at, BLOCK).is_ok() {
        compare("moved before it", linked, &before);
        let moved = linked.model.bench.part.move_feature(BLOCK, at);
        moved.expect("the sketch goes back behind it");
        compare("moved behind it again", linked, &then);
    }
    for at in inserted.clone().rev() {
        linked.model.bench.part.remove(at);
    }
    compare("deleted", linked, &before);
    found
}

/// Of how many changes of a part with a link one is tried every time.
const SHARE: usize = 41;

#[test]
fn every_link_to_a_block_is_as_it_was_when_what_happened_to_the_block_is_taken_back() {
    let scene = block();
    let (mut count, mut wrong) = (0, BTreeMap::<String, Vec<String>>::new());
    for place in &scene.places {
        for source in &scene.sources {
            for link in links(place) {
                let Some(Ok(linked)) = linked(&scene, place, source, link) else {
                    continue;
                };
                for event in EVENTS {
                    count += 1;
                    if !is_played(count, SHARE) {
                        continue;
                    }
                    let mut linked = linked.clone();
                    for found in comes_and_goes(event, &mut linked) {
                        let key = format!("{} | {}", event.name, source.name);
                        let of = wrong.entry(key).or_default();
                        of.push(format!("{} | {}: {found}", place.name, link.name));
                    }
                }
            }
        }
    }
    report(count, &wrong);
}
