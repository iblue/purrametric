//! What the other derivations yield, as a user hangs geometry on it: offsets and crossings as links of every object
//! ([`DERIVED_LINKS`]), the offset of a whole face, the silhouette of a column and the boundary of the Faces of a
//! Surface Sketch in tests of their own.

use std::f64::consts::PI;

use pm_features::prelude::*;
use pm_features::{Feature, SketchFeature, SketchPlacement, SurfacePlacement, resolve_faces};
use pm_geometry::CurveEval;
use pm_naming::{Name, Reference, Token};
use pm_numerics::{Vec2, Vec3};
use pm_protocol::sketch::{ConstraintSpec as C, DerivationKindSpec, SketchOp, SketchRef as R};
use pm_sketch::{EntityGeometry, Sketch, SketchObject, SurfacePlace};

use crate::bench::{Bench, circle, con, created, derive, face, geometry, line, position, pt};
use crate::link::{Link, Target, View, by, is_near, near};
use crate::scene::{Model, Scene, block, cylinder};
use crate::shape::{Image, Kind};

/// The distance of the offsets, in mm: below every radius of the scenes, so that no arc offset inwards vanishes.
const OFFSET: f64 = 1.5;

/// How far a point on the offset of a curve without a closed form may be from the distance, in mm: what the fit of the
/// offset leaves.
const FITTED: f64 = 1e-5;

/// Where a link puts its own points beside the object, in mm: off every symmetry of the scenes.
const BESIDE: Vec2 = Vec2 { x: 3.0, y: 2.0 };

/// The place of a point of the sketch.
fn at(view: &View<'_>, point: &Name) -> Vec2 {
    position(view.sketch, point).xy()
}

/// The start of a line of the sketch.
fn start(view: &View<'_>, line: &Name) -> Vec2 {
    at(view, &geometry(view.sketch, line).line().start)
}

/// Derives by `kind` from the object of the link; the points and the entities it yields.
fn yielded(t: &mut Target<'_>, kind: DerivationKindSpec) -> Result<[Vec<Name>; 2], crate::bench::Refused> {
    let (id, sketch) = (t.bench.id(&t.source.clone()), t.sketch.clone());
    let made = t.edit(&[derive(kind, &[id], false)])?;
    t.bench.update().expect("derives");
    Ok(objects(t.bench.solved(&sketch), &made[0]))
}

/// The points and the entities among `names`.
pub fn objects(sketch: &Sketch, names: &[Name]) -> [Vec<Name>; 2] {
    let is_point = |n: &&Name| matches!(sketch.object(n), Ok(SketchObject::Point(_)));
    let is_entity = |n: &&Name| matches!(sketch.object(n), Ok(SketchObject::Entity(_)));
    [
        names.iter().filter(is_point).cloned().collect(),
        names.iter().filter(is_entity).cloned().collect(),
    ]
}

/// Where the image of the curve starts, moved to the left of it by `by`.
fn beside_start(image: &Image, by: f64) -> Vec2 {
    let (from, _) = image.range();
    image.at(from) + image.tangent(from).perpendicular() * by
}

/// The links that hang on what a derivation other than the projection yields from the object.
pub const DERIVED_LINKS: &[Link] = &[
    Link {
        name: "offset of a curve with ends",
        fits: |i| matches!(i.kind(), Kind::Line | Kind::Arc | Kind::Free) && !i.is_closed(),
        on_end: false,
        make: |t| {
            let [points, entities] = match yielded(t, DerivationKindSpec::Offset { distance: OFFSET }) {
                Ok(objects) => objects,
                Err(e) => return Some(Err(e)),
            };
            // The side it lies on, seen along the curve.
            let sketch = t.bench.solved(&t.sketch);
            let nearest = |p: &Name| {
                let place = position(sketch, p).xy();
                let apart = |by: f64| (place - beside_start(&t.image, by)).length();
                [(apart(OFFSET), 1.0), (apart(-OFFSET), -1.0)]
                    .into_iter()
                    .min_by(|a, b| a.0.total_cmp(&b.0))
                    .expect("two sides")
            };
            let found = points.iter().map(|p| (nearest(p), p));
            let ((_, side), first) = found.min_by(|a, b| a.0.0.total_cmp(&b.0.0)).expect("a point");
            let from = position(sketch, first).xy();
            // A line of the user from its end, and a point of theirs on it.
            let (first, curve) = (t.bench.n(&first.clone()), t.bench.n(&entities[0]));
            let ops = [
                pt(from + BESIDE),
                line(first, created(0)),
                pt(t.image.halfway() + BESIDE),
                con(C::PointOnCurve {
                    point: created(2),
                    curve,
                }),
            ];
            by(t, &ops, move |v, n| {
                let away = start(v, &n[1]) - beside_start(v.image, side * OFFSET);
                is_near("the start from the end of the offset", away.length(), 0.0, FITTED)?;
                let on = at(v, &n[2]);
                match v.image.kind() == Kind::Free && v.image.is_beyond(on) {
                    true => Ok(()),
                    false => is_near("the distance of the point on it", v.image.nearest(on).1, OFFSET, FITTED),
                }
            })
        },
    },
    Link {
        name: "offset of a circle",
        fits: |i| i.kind() == Kind::Circle,
        on_end: false,
        make: |t| {
            let [points, entities] = match yielded(t, DerivationKindSpec::Offset { distance: OFFSET }) {
                Ok(objects) => objects,
                Err(e) => return Some(Err(e)),
            };
            let (center, curve) = (t.bench.n(&points[0]), t.bench.n(&entities[0]));
            let q = t.image.center()?;
            // A line of the user from its centre, a circle of theirs around it, and one that touches it.
            let ops = [
                pt(q + BESIDE),
                line(center, created(0)),
                pt(q + BESIDE * 9.0),
                circle(created(2), q + BESIDE * 8.0),
                con(C::Tangent {
                    curve_a: created(3),
                    curve_b: curve,
                }),
            ];
            by(t, &ops, |v, n| {
                let center = v.image.center().expect("a centre");
                near("the start from the centre", (start(v, &n[1]) - center).length(), 0.0)?;
                let EntityGeometry::Circle(touching) = geometry(v.sketch, &n[3]) else {
                    return Err("no circle".to_string());
                };
                let apart = (at(v, &touching.center) - center).length();
                let radius = v.image.radius() + OFFSET;
                near("the distance of the centres", apart, radius + touching.radius)
            })
        },
    },
    Link {
        name: "intersection",
        fits: |i| !matches!(i.kind(), Kind::Point | Kind::Plane) && !i.pierces().is_empty(),
        on_end: false,
        make: |t| {
            let [points, _] = match yielded(t, DerivationKindSpec::Intersection) {
                Ok(objects) => objects,
                Err(e) => return Some(Err(e)),
            };
            let from = position(t.bench.solved(&t.sketch), &points[0]).xy();
            let pierces = t.image.pierces();
            let (_, up) = *pierces.iter().find(|(p, _)| (*p - from).length() < FITTED)?;
            let first = t.bench.n(&points[0]);
            by(t, &[pt(from + BESIDE), line(first, created(0))], move |v, n| {
                let places = v.image.pierces();
                let same = places.iter().find(|(_, u)| *u == up).or(places.first());
                let (place, _) = same.ok_or("the curve pierces the plane nowhere")?;
                near("the start from the crossing", (start(v, &n[1]) - *place).length(), 0.0)
            })
        },
    },
];

/// Takes the part of a scene to each of its steps and back, and checks what the sketch has at each.
fn through_the_steps(scene: &Scene, model: &mut Model, check: impl Fn(&Bench, &[f64]) -> Vec<String>) {
    let mut wrong = Vec::new();
    for step in std::iter::once(&scene.start).chain(scene.steps).chain([&scene.start]) {
        match model.set(step) {
            Ok(()) => wrong.extend(
                check(&model.bench, step)
                    .into_iter()
                    .map(|e| format!("at {step:?}: {e}")),
            ),
            Err(e) => wrong.push(format!("at {step:?}: {:?}", e.error)),
        }
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

/// The distance of `p` from the rectangle [0, `size`], 0 within it.
fn off_rectangle(p: Vec2, size: Vec2) -> f64 {
    let outside = |x: f64, size: f64| (-x).max(x - size).max(0.0);
    Vec2::new(outside(p.x, size.x), outside(p.y, size.y)).length()
}

#[test]
fn what_hangs_on_the_offset_of_a_face_follows_its_every_side_and_corner() {
    // Outwards the corners are rounded, inwards they stay corners.
    for distance in [OFFSET, -OFFSET] {
        let scene = block();
        let mut model = (scene.build)(scene.start);
        let place = model.bench.face_plane(Token::End, 0);
        let sketch = model.bench.sketch_on(place);
        let end = face(model.bench.input(&sketch), Token::End, 0);
        let id = model.bench.id(&end);
        let made = model.bench.edited(
            &sketch,
            &[derive(DerivationKindSpec::Offset { distance }, &[id], false)],
        );
        let [_, entities] = objects(model.bench.solved(&sketch), &made[0]);
        assert_eq!(entities.len(), if distance > 0.0 { 8 } else { 4 });
        // A point of the user in the middle of every side and every corner arc, and a line from every end.
        let solved = model.bench.solved(&sketch).clone();
        let mut ops = Vec::new();
        for entity in &entities {
            let Ok(SketchObject::Entity(id)) = solved.object(entity) else {
                panic!("an entity")
            };
            let drawn = solved.entity_curve(id).expect("valid").expect("a curve");
            let middle = drawn.curve.eval((drawn.t0 + drawn.t1) / 2.0).xy();
            let (first, _) = geometry(&solved, entity).ends().expect("ends");
            let from = position(&solved, &first).xy();
            let (first, curve, n) = (model.bench.n(&first), model.bench.n(entity), ops.len() as u32);
            ops.extend([
                pt(middle + BESIDE * 0.1),
                con(C::Midpoint {
                    point: created(n),
                    curve,
                }),
                pt(from + BESIDE),
                line(first, created(n + 2)),
            ]);
        }
        let made = model.bench.edited(&sketch, &ops);
        through_the_steps(&scene, &mut model, |bench, n| {
            let solved = bench.solved(&sketch);
            let size = Vec2::new(n[0], n[1]);
            let world = |p: &Name| solved.frame().global(position(solved, p)).xy();
            let mut wrong = Vec::new();
            for names in made.chunks(4) {
                let (on, from) = (world(&names[0][0]), world(&geometry(solved, &names[3][0]).line().start));
                for (what, p) in [("the middle of it", on), ("an end of it", from)] {
                    // Inwards the offset is the edge of a smaller rectangle, at the distance from the nearest side.
                    let inner = Vec2::new(size.x - 2.0 * OFFSET, size.y - 2.0 * OFFSET);
                    let within = p - Vec2::new(OFFSET, OFFSET);
                    let depth = |x: f64, size: f64| x.min(size - x);
                    let off = match distance > 0.0 {
                        true => off_rectangle(p, size) - OFFSET,
                        false => {
                            off_rectangle(within, inner) + depth(within.x, inner.x).min(depth(within.y, inner.y)).abs()
                        }
                    };
                    wrong.extend(near(what, off, 0.0).err());
                }
            }
            wrong
        });
    }
}

#[test]
fn what_hangs_on_the_silhouette_of_a_column_follows_both_its_sides() {
    let scene = cylinder();
    let mut model = (scene.build)(scene.start);
    // Seen from the front: from above the outline is a circle.
    let side = face(model.bench.part.current(), Token::Side, 0);
    let sketch = model
        .bench
        .sketch_on(pm_features::PlaneChoice::Base(pm_features::BasePlane::Front));
    let id = model.bench.id(&side);
    let made = model
        .bench
        .edited(&sketch, &[derive(DerivationKindSpec::Silhouette, &[id], false)]);
    let [_, lines] = objects(model.bench.solved(&sketch), &made[0]);
    assert_eq!(lines.len(), 2, "both sides of the column");
    // A line of the user beside each, held at a distance and parallel, and one from its end.
    let solved = model.bench.solved(&sketch).clone();
    let mut ops = Vec::new();
    let mut sides = Vec::new();
    for outline in &lines {
        let ends = geometry(&solved, outline).line().clone();
        let from = position(&solved, &ends.start).xy();
        let x = solved.frame().global(position(&solved, &ends.start)).x;
        let out = if x > scene.start[0] { 1.0 } else { -1.0 };
        sides.push(out);
        // The x axis of the sketch may run against that of the world.
        let along = solved.frame().local_vector(Vec3::X * out).xy();
        let (n, first) = (ops.len() as u32, model.bench.n(&ends.start));
        let outline = model.bench.n(outline);
        ops.extend([
            pt(from + along * 4.0),
            pt(from + along * 5.0 + BESIDE),
            line(created(n), created(n + 1)),
            con(C::Parallel {
                line_a: created(n + 2),
                line_b: outline,
            }),
            con(C::PointLineDistance {
                point: created(n),
                line: outline,
                value: 7.0,
            }),
            line(first, created(n)),
        ]);
    }
    let made = model.bench.edited(&sketch, &ops);
    through_the_steps(&scene, &mut model, |bench, n| {
        let solved = bench.solved(&sketch);
        let world = |p: &Name| solved.frame().global(position(solved, p));
        let mut wrong = Vec::new();
        for (names, out) in made.chunks(6).zip(&sides) {
            let beside = geometry(solved, &names[2][0]).line().clone();
            for end in [&beside.start, &beside.end] {
                wrong.extend(near("the line beside the column", world(end).x, n[0] + out * (n[2] + 7.0)).err());
            }
            let from = world(&geometry(solved, &names[5][0]).line().start);
            wrong.extend(near("the line from its end", from.x, n[0] + out * n[2]).err());
            let apart = from.z.abs().min((from.z - n[3]).abs());
            wrong.extend(near("the end of the outline", apart, 0.0).err());
        }
        wrong
    });
}

/// A Surface Sketch on the mantle of the column of `model`, its origin on the side away from the seam.
fn sketch_on_the_mantle(model: &mut Model) -> Name {
    let state = model.bench.part.current().clone();
    let mantle = Reference::new(&state, face(&state, Token::Side, 0)).expect("a face");
    let faces = vec![mantle];
    let found = resolve_faces(&faces, &state).expect("there")[0][0];
    let surface = state.world().face(found).surface().clone();
    let origin = SurfacePlace {
        face: 0,
        parameters: surface.carried(Vec2::new(PI, 0.0)),
    };
    let placement = std::sync::Arc::new(
        SurfacePlacement::new(&state, &resolve_faces(&faces, &state).expect("there"), &origin).expect("lies flat"),
    );
    let name = model.bench.part.new_feature_name(Token::Sketch);
    let sketch = Sketch::new_on_faces(name.clone(), placement.frame(), placement.clone(), placement.boundary())
        .expect("the boundary");
    let feature = SketchFeature::placed(name.clone(), SketchPlacement::Faces { faces, origin }, sketch);
    model.bench.insert(Feature::Sketch(feature));
    model.bench.update().expect("a Surface Sketch");
    name
}

#[test]
fn what_hangs_on_the_boundary_of_a_surface_sketch_follows_the_rims_of_its_mantle() {
    let scene = cylinder();
    let mut model = (scene.build)(scene.start);
    let sketch = sketch_on_the_mantle(&mut model);
    let solved = model.bench.solved(&sketch).clone();
    // The rims, laid flat as lines around the mantle, by their height.
    let mut rims: Vec<(f64, Name)> = Vec::new();
    for (id, entity) in solved.entities() {
        let drawn = solved.entity_curve(id).expect("valid").expect("a curve");
        let along = drawn.curve.derivative(drawn.t0).normalized().expect("a direction");
        if along.y.abs() < 1e-6 {
            rims.push((drawn.curve.eval(drawn.t0).y, entity.name.clone()));
        }
    }
    rims.sort_by(|a, b| a.0.total_cmp(&b.0));
    assert_eq!(rims.len(), 2, "two rims: {rims:?}");
    // Points of the user at a distance from each rim, into the mantle, and one on the upper rim.
    let (below, above) = (model.bench.n(&rims[0].1), model.bench.n(&rims[1].1));
    let from = |line: R, point: u32, value: f64| {
        con(C::PointLineDistance {
            point: created(point),
            line,
            value,
        })
    };
    let ops: Vec<SketchOp> = vec![
        pt(Vec2::new(4.0, rims[0].0 + 1.0)),
        from(below, 0, 1.5),
        pt(Vec2::new(-6.0, rims[1].0 - 1.0)),
        from(above, 2, 1.25),
        pt(Vec2::new(2.0, rims[1].0 - 2.0)),
        con(C::PointOnCurve {
            point: created(4),
            curve: above,
        }),
        line(created(0), created(2)),
    ];
    let made = model.bench.edited(&sketch, &ops);
    through_the_steps(&scene, &mut model, |bench, n| {
        let state = bench.part.state_after(bench.at(&sketch)).expect("computed");
        let entry = state.sketch(&sketch).expect("the sketch");
        let solved = &entry.sketch;
        let mut wrong = Vec::new();
        for (point, height) in [(&made[0][0], 1.5), (&made[2][0], n[3] - 1.25), (&made[4][0], n[3])] {
            let Some(p) = entry.place().point_in_space(position(solved, point)) else {
                wrong.push(format!("{} lies off the mantle", point.to_text()));
                continue;
            };
            wrong.extend(is_near("the height", p.z, height, FITTED).err());
            let round = (p.xy() - Vec2::new(n[0], n[1])).length();
            wrong.extend(is_near("the distance from the axis", round, n[2], FITTED).err());
        }
        wrong
    });
}
