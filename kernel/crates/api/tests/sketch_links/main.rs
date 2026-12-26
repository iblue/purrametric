//! Links of a sketch to the geometry outside it, tested as a user meets them: a sketch is linked to an object of the
//! model or of an earlier sketch by every relation, dimension and way to draw, the model changes, and the solved sketch
//! is measured in space against the object as it is then. The checks compute what is right on their own
//! ([`shape`], [`link`]), without the derivations and the residuals of the solver.
//!
//! - `every_link_…_holds_while_…`: the numbers of a part change, by a little, by a lot and
//!   across the change of a circle to an ellipse, and come back; the part is saved and opened again.
//! - `every_link_…_holds_when_the_block_is_cut_joined_or_drawn_otherwise`: features before the sketch split,
//!   shorten, join or remove the object ([`event`]). The link holds on what is left of it, as the model shows it, and
//!   fails only where nothing it holds on is left.
//! - [`every_point_and_dimension_that_is_offered_is_accepted`]: what the kernel offers a pointer and a selection in the
//!   planes of every scene, and in space, is placed as the app places it ([`offered`]).
//! - `what_hangs_on_…_follows_…`: what the user hangs on the offset of a face, on a silhouette and on the boundary of a
//!   Surface Sketch goes with the model ([`derived`]).
//! - `what_hangs_on_…_stays_where_…`: what hangs on the outline, the offset, the cut and the silhouette of a face stays
//!   on what the events leave of each edge, corner and side ([`whole`]).
//! - [`two_faces`]: two faces taken together, which share an edge.
//! - [`released`]: what the user takes over from the offset of a face.
//! - [`tree`], [`copied`], [`deleted`]: what the user does in the tree of the part to the features before the sketch
//!   and takes back, copies of the sketch, and what is deleted in it.
//! - [`random`]: sequences of edits of the sketch and changes of the model as they come.
//!
//! Where there are many cases of one kind, one of several runs every time; with the environment variable `SKETCH_ALL`
//! all of them run.

mod bench;
mod conic;
mod copied;
mod deleted;
mod derived;
mod event;
mod later;
mod link;
mod offered;
mod on_faces;
mod random;
mod relations;
mod released;
mod scene;
mod shape;
mod smooth;
mod space;
mod strained;
mod tool;
mod tree;
mod turns;
mod two_faces;
mod two_points;
mod whole;

use std::collections::BTreeMap;
use std::rc::Rc;
use std::sync::Arc;

use pm_features::{FeatureError, SurfacePlacement};
use pm_geometry::Frame;
use pm_naming::Name;
use pm_numerics::{Vec2, Vec3};
use pm_sketch::{ContentPoint, Sketch, SketchContent};

use bench::{Bench, FOUND, has_face_in, pt, said};
use derived::DERIVED_LINKS;
use event::{EVENTS, Event};
use link::{Check, LINKS, Link, Target, View};
use on_faces::{cone, slotted_column, three_walls, wall};
use scene::{Model, Place, SPACE, Scene, Source, block, curved_block, cut_column, cylinder, round_corner};
use shape::{Image, Shape};
use space::SPACE_LINKS;
use tool::TOOLS;

/// How far a point may lie from where it was when the model is again as it was, in mm.
const CAME_BACK: f64 = 1e-6;

/// A part with a sketch that is linked to an object, and the check of the link.
#[derive(Clone)]
struct Linked {
    model: Model,
    sketch: Name,
    check: Rc<Check>,
}

impl Linked {
    /// The frame the plane of the sketch gives it now, also where the sketch fails.
    fn frame(&self) -> Frame {
        *self.placed().expect("the plane is there").0.frame()
    }

    /// The names of the Faces the sketch lies on now, also where it fails; none for one in a plane.
    fn faces(&self) -> Vec<Name> {
        let faces = self.placed().ok().and_then(|(_, faces)| faces);
        faces.map_or(Vec::new(), |on| on.faces().iter().map(|f| f.name.clone()).collect())
    }

    /// The sketch where its feature puts it now.
    fn placed(&self) -> Result<(Sketch, Option<Arc<SurfacePlacement>>), FeatureError> {
        let bench = &self.model.bench;
        let feature = &bench.part.features()[bench.at(&self.sketch)];
        feature.edited_sketch_placed(bench.input(&self.sketch))
    }
}

/// Whether the case with the number `count` is played: one of `share`, or every one where the environment variable
/// `SKETCH_ALL` is set, as after a change of what the links stand on.
fn is_played(count: usize, share: usize) -> bool {
    count.is_multiple_of(share) || std::env::var_os("SKETCH_ALL").is_some()
}

/// What a row of the tests is called in a report.
fn row(scene: &Scene, place: &Place, source: &Source, link: &Link) -> String {
    format!("{} | {} | {} | {}", scene.name, place.name, source.name, link.name)
}

/// The links a sketch at a place knows.
fn links(place: &Place) -> impl Iterator<Item = &'static Link> {
    let lists: &[&[Link]] = match place.name == SPACE.name {
        true => &[SPACE_LINKS],
        false => &[LINKS, DERIVED_LINKS, TOOLS],
    };
    lists.iter().copied().flatten()
}

/// The part of a scene with a sketch in one of its planes linked to one of its objects; none where the object takes no
/// such link.
fn linked(scene: &Scene, place: &Place, source: &Source, link: &Link) -> Option<Result<Linked, String>> {
    let mut model = (scene.build)(scene.start);
    let ground = (place.lay)(&mut model, scene.start);
    let sketch = model.bench.sketch_at(ground);
    let input = model.bench.input(&sketch).clone();
    let (object, end) = (source.find)(&input, scene.start);
    let image = Image {
        shape: (source.shape)(&input, scene.start),
        frame: *model.bench.solved(&sketch).frame(),
    };
    if !(link.fits)(&image) {
        return None;
    }
    // On Faces a vertex can lie at a place of its own on every turn its curves are laid on: the user picks the end of
    // the image.
    let end = end.map(|vertex| {
        let start = image.at(image.range().0);
        let drawn = model.bench.solved(&sketch);
        let there = drawn
            .points()
            .find(|(_, p)| p.is_taken() && (p.position.xy() - start).length() < FOUND);
        there.map_or(vertex, |(_, p)| p.name.clone())
    });
    let mut target = Target {
        bench: &mut model.bench,
        sketch: sketch.clone(),
        source: object,
        end,
        image,
    };
    let check = match (link.make)(&mut target)? {
        Ok(check) => check,
        Err(refusal) => return Some(Err(format!("refused: {refusal:?}"))),
    };
    let linked = match model.bench.update() {
        Ok(()) => Ok(Linked {
            model,
            sketch,
            check: Rc::new(check),
        }),
        Err(e) => Err(format!("does not regenerate: {}", said(&e.error))),
    };
    Some(linked)
}

/// Measures the link of a sketch against what its object is in space now.
fn measure(bench: &Bench, linked: &Linked, shape: Shape) -> Result<(), String> {
    let sketch = bench.solved(&linked.sketch);
    let image = Image {
        shape,
        frame: *sketch.frame(),
    };
    (linked.check)(&View { sketch, image: &image })
}

/// Whether two states of a sketch have the same points at the same places, in whichever order they have them.
fn is_same(a: &SketchContent, b: &SketchContent) -> bool {
    is_same_within(a, b, CAME_BACK)
}

/// Whether two states of a sketch have the same points at the same places within `tol`, in whichever order they have
/// them.
fn is_same_within(a: &SketchContent, b: &SketchContent, tol: f64) -> bool {
    let places: BTreeMap<&Name, Vec3> = b.points.iter().map(|p| (&p.name, p.position)).collect();
    let is_there = |p: &ContentPoint| places.get(&p.name).is_some_and(|q| p.position.dist(*q) < tol);
    a.points.len() == b.points.len() && a.points.iter().all(is_there)
}

/// Takes the part of a link through the steps of its scene and back; what goes wrong, with the step.
fn walk(scene: &Scene, source: &Source, link: &Link, linked: &mut Linked) -> Vec<String> {
    let shape = |bench: &Bench, linked: &Linked, n: &[f64]| (source.shape)(bench.input(&linked.sketch), n);
    let started = Image {
        shape: shape(&linked.model.bench, linked, scene.start),
        frame: linked.frame(),
    };
    if let Err(e) = measure(&linked.model.bench, linked, started.shape.clone()) {
        return vec![format!("at first: {e}")];
    }
    let first = linked.model.bench.solved(&linked.sketch).content();
    let freedom = |bench: &Bench, linked: &Linked| bench.solved(&linked.sketch).analysis().degrees_of_freedom;
    let free = freedom(&linked.model.bench, linked);
    let mut wrong = Vec::new();
    for step in scene.steps {
        let regenerated = linked.model.set(step);
        let bench = &linked.model.bench;
        let input = bench.input(&linked.sketch);
        let image = Image {
            shape: (source.shape)(input, step),
            frame: linked.frame(),
        };
        let found = match (regenerated, (link.fits)(&image)) {
            (Ok(()), true) => {
                // As long as the image is of one kind the same relations leave the same to move.
                let now = freedom(bench, linked);
                match image.kind() == started.kind() && now != free {
                    true => Err(format!("{now} degrees of freedom, not {free}")),
                    false => measure(bench, linked, image.shape),
                }
            }
            (Ok(()), false) => Err(format!("holds on an image of the kind {:?}", image.kind())),
            (Err(e), true) => Err(said(&e.error)),
            // The error names the image of the object, which is what the relation no longer holds on, or what is drawn
            // on it and came to nothing with it.
            (Err(e), false) => {
                let object = (source.find)(input, step).0.to_text();
                // What a sketch has of an entity of another one is named after the points of that one as well.
                let named = match source.drawn {
                    true => object.split(" / ").next().expect("the name of a sketch"),
                    false => &object,
                };
                let error = format!("{:?}", e.error);
                match error.contains(named) || error.contains("Degenerate(") {
                    true => Ok(()),
                    false => Err(format!("names another object: {:?}", e.error)),
                }
            }
        };
        wrong.extend(found.err().map(|e| format!("at {step:?}: {e}")));
    }
    if let Err(e) = linked.model.set(scene.start) {
        wrong.push(format!("does not come back: {}", said(&e.error)));
        return wrong;
    }
    let last = linked.model.bench.solved(&linked.sketch).content();
    if wrong.is_empty() && !is_same(&first, &last) {
        wrong.push("came back elsewhere".to_string());
    }
    let mut again = linked.model.bench.reopened();
    let reopened = match again.update() {
        Ok(()) => measure(&again, linked, shape(&again, linked, scene.start)),
        Err(e) => Err(said(&e.error)),
    };
    wrong.extend(reopened.err().map(|e| format!("reopened: {e}")));
    wrong
}

/// Fails with every row that went wrong, those of one cause together.
fn report(count: usize, wrong: &BTreeMap<String, Vec<String>>) {
    for (row, found) in wrong {
        eprintln!("{row}\n    {}", found.join("\n    "));
    }
    assert!(wrong.is_empty(), "{} of {count} links do not hold", wrong.len());
}

/// Links a sketch in every plane of a scene to every object by every link, and changes the numbers of the part.
fn holds_through_the_steps(scene: &Scene) {
    holds_by_the_links(scene, |_| true);
}

/// Links a sketch in every plane of a scene to every object by the links `is_asked` takes, and changes the numbers of
/// the part.
fn holds_by_the_links(scene: &Scene, is_asked: impl Fn(&Link) -> bool) {
    let (mut count, mut wrong) = (0, BTreeMap::new());
    for place in &scene.places {
        for source in &scene.sources {
            for link in links(place).filter(|link| is_asked(link)) {
                let found = match linked(scene, place, source, link) {
                    None => continue,
                    Some(Ok(mut linked)) => walk(scene, source, link, &mut linked),
                    Some(Err(e)) => vec![e],
                };
                count += 1;
                if !found.is_empty() {
                    wrong.insert(row(scene, place, source, link), found);
                }
            }
        }
    }
    report(count, &wrong);
}

#[test]
fn every_link_to_a_block_holds_while_it_changes_its_sizes() {
    holds_through_the_steps(&block());
}

#[test]
fn every_link_to_a_cylinder_holds_while_it_changes_its_sizes() {
    holds_through_the_steps(&cylinder());
}

#[test]
fn every_link_to_a_round_corner_holds_while_it_changes_its_sizes() {
    holds_through_the_steps(&round_corner());
}

#[test]
fn every_link_to_a_slanted_rim_holds_while_it_changes_its_sizes() {
    holds_through_the_steps(&cut_column());
}

#[test]
fn every_link_to_edges_without_a_closed_form_holds_while_they_change() {
    holds_through_the_steps(&curved_block());
}

/// A link of the events: where it was made, on what, and how.
#[derive(Clone, Copy)]
struct Made<'a> {
    scene: &'a Scene,
    place: &'a Place,
    source: &'a Source,
    link: &'a Link,
}

/// What a link holds on in the model as it is now: the object, or what is left of it, on the Faces of a sketch on
/// Faces. None where nothing it holds on is left: the object, the plane of the sketch, the vertex it was drawn onto (on
/// Faces the end of the curve, which goes on with the curve), or an image it fits.
fn left(made: Made<'_>, bench: &Bench, linked: &Linked, frame: &Frame) -> Option<Shape> {
    let input = bench.part.state_before(bench.at(&linked.sketch))?;
    let faces = linked.faces();
    let now = |shape: Shape| match made.source.drawn {
        true => shape.drawn_in(input),
        false => shape.in_model(input, &faces),
    };
    let was = (made.source.shape)(input, made.scene.start);
    let is_end_gone = made.link.on_end && faces.is_empty() && now(was.start()).is_none();
    if (made.place.on_face && !has_face_in(input, frame)) || is_end_gone {
        return None;
    }
    let shape = now(was)?;
    let image = Image {
        shape: shape.clone(),
        frame: *frame,
    };
    (made.link.fits)(&image).then_some(shape)
}

/// Where a user who goes on with a sketch puts a point, beside everything in it, in mm.
const BESIDE: Vec2 = Vec2::new(-70.0, -90.0);

/// Of how many events on a link one is played every time. It has no factor in common with the number of the events, so
/// that every event meets every place, every object and every link in turn.
const SHARE: usize = 7;

/// Of how many of the events that are played one is followed by an edit of the sketch: no factor in common with
/// [`SHARE`] or with the number of the events either.
const EDITED: usize = 3;

/// Runs an event on a part with a link, after which the user goes on with the sketch if `is_edited`; what goes wrong.
fn happens(event: &Event, made: Made<'_>, linked: &mut Linked, is_edited: bool) -> Option<String> {
    let frame = linked.frame();
    let regenerated = (event.run)(&mut linked.model);
    let left = left(made, &linked.model.bench, linked, &frame);
    let found = match (regenerated, left) {
        (Ok(()), Some(shape)) => measure(&linked.model.bench, linked, shape.clone()).and_then(|()| {
            if !is_edited {
                return Ok(());
            }
            let bench = &mut linked.model.bench;
            let edited = bench.edit(&linked.sketch, &[pt(BESIDE)]);
            edited.map_err(|e| format!("not edited afterwards: {e:?}"))?;
            let regenerated = bench.update();
            regenerated.map_err(|e| format!("edited afterwards: {}", said(&e.error)))?;
            measure(&linked.model.bench, linked, shape).map_err(|e| format!("edited afterwards: {e}"))
        }),
        (Ok(()), None) => Err("holds on what is gone".to_string()),
        (Err(e), Some(_)) => Err(said(&e.error)),
        (Err(_), None) => Ok(()),
    };
    found.err()
}

/// Links a sketch in the places of the block `scene` that `of` takes to every object by every link, and runs every
/// event.
fn holds_through_the_events(scene: &Scene, of: impl Fn(&Place) -> bool) {
    let (mut count, mut wrong) = (0, BTreeMap::<String, Vec<String>>::new());
    for place in scene.places.iter().filter(|place| of(place)) {
        for source in &scene.sources {
            for link in links(place) {
                let Some(Ok(linked)) = linked(scene, place, source, link) else {
                    continue;
                };
                let made = Made {
                    scene,
                    place,
                    source,
                    link,
                };
                for event in EVENTS {
                    count += 1;
                    if !is_played(count, SHARE) {
                        continue;
                    }
                    let mut linked = linked.clone();
                    if let Some(found) = happens(event, made, &mut linked, is_played(count, EDITED)) {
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

/// Whether the plane is a base plane, which nothing before the sketch moves.
fn is_base(place: &Place) -> bool {
    ["Top", "Front", "Right"].contains(&place.name)
}

#[test]
fn every_link_to_a_block_holds_when_the_block_is_cut_joined_or_drawn_otherwise() {
    holds_through_the_events(&block(), is_base);
}

#[test]
fn every_link_from_a_plane_at_the_block_holds_when_the_block_is_cut_joined_or_drawn_otherwise() {
    holds_through_the_events(&block(), |place| !is_base(place));
}

#[test]
fn every_link_on_a_wall_of_the_block_holds_when_the_block_is_cut_joined_or_drawn_otherwise() {
    holds_through_the_events(&wall(), |_| true);
}

#[test]
fn every_point_and_dimension_that_is_offered_is_accepted() {
    let scenes = [block(), cylinder(), round_corner(), cut_column(), curved_block()];
    what_is_offered_is_accepted(&scenes, 1000);
}

#[test]
fn every_point_and_dimension_that_is_offered_on_faces_is_accepted() {
    let scenes = [slotted_column::<0>(), slotted_column::<1>(), cone(), three_walls()];
    what_is_offered_is_accepted(&scenes, 200);
}

/// Places what the kernel offers in every sketch of the scenes, on every object of them: more than `least` offers.
fn what_is_offered_is_accepted(scenes: &[Scene], least: usize) {
    let (mut count, mut wrong) = (0, BTreeMap::<String, Vec<String>>::new());
    for scene in scenes {
        for place in &scene.places {
            let mut model = (scene.build)(scene.start);
            let ground = (place.lay)(&mut model, scene.start);
            let sketch = model.bench.sketch_at(ground);
            let drawn = offered::drawn(&mut model.bench, &sketch);
            let mut add = |(found, failed): (usize, Vec<String>)| {
                count += found;
                if !failed.is_empty() {
                    let place = place.name;
                    wrong
                        .entry(format!("{} | {place}", scene.name))
                        .or_default()
                        .extend(failed);
                }
            };
            // A pointer in space snaps to nothing the kernel offers.
            if place.name != SPACE.name {
                add(offered::snaps(&mut model.bench, &sketch, &drawn));
            }
            let input = model.bench.input(&sketch).clone();
            let objects: Vec<Name> = scene.sources.iter().map(|s| (s.find)(&input, scene.start).0).collect();
            for (i, object) in objects.iter().enumerate() {
                add(offered::dimensions(
                    &mut model.bench,
                    &sketch,
                    &drawn,
                    object,
                    &objects[i + 1..],
                ));
            }
        }
    }
    assert!(count > least, "{count} offers are too few to tell");
    report(count, &wrong);
}
