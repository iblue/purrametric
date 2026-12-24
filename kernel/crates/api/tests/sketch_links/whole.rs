//! What a user hangs on what a whole face yields: its outline, the offset of it, its cut with the plane of the sketch
//! and the silhouette of a column. When features before the sketch cut, join or round the face, each thing they hung
//! stays on what became of the edge, the corner or the side of the column it was hung on, and fails only where nothing
//! is left of that.

use std::collections::BTreeMap;

use pm_features::{BasePlane, ExtrudeExtent, FeatureFailure, PlaneChoice, State, ToolOperation};
use pm_geometry::CurveEval;
use pm_naming::{Name, Token};
use pm_numerics::{Vec2, Vec3};
use pm_protocol::sketch::{ConstraintSpec as C, DerivationKindSpec, SketchOp};
use pm_sketch::SketchObject;

use crate::bench::{Bench, FOUND, TOP, con, created, derive, face, geometry, line, position, rectangle, said};
use crate::derived::objects;
use crate::event::EVENTS;
use crate::link::near;
use crate::scene::{Model, block, cylinder};
use crate::shape::{Shape, segment};

/// The distance of the offsets, in mm: less than half of what the events leave of an edge.
const OFFSET: f64 = 1.5;

/// Where a line that hangs on a point ends beside it, in mm.
const BESIDE: Vec3 = Vec3 { x: 3.0, y: 2.0, z: 0.0 };

/// Adds a point.
fn pt(at: Vec3) -> SketchOp {
    SketchOp::AddPoint { position: at.into() }
}

/// Something a user hung on an object a derivation yields.
struct Hung {
    model: Model,
    sketch: Name,
    /// What the user added: a point that shows where it is, or a line that starts there. The derived point the line
    /// starts at may be called something else after an event.
    added: Name,
    /// Where it was hung, in space.
    at: Vec3,
}

/// Derives from a face by `kind`, and hangs on every object that yields, in a part of its own, a point in the middle of
/// a curve and a line on a point.
fn hung(model: &Model, sketch: &Name, face: &Name, kind: &DerivationKindSpec) -> Vec<Hung> {
    let mut model = model.clone();
    let id = model.bench.id(face);
    let made = model.bench.edited(sketch, &[derive(*kind, &[id], false)]);
    let solved = model.bench.solved(sketch).clone();
    let [points, entities] = objects(&solved, &made[0]);
    assert!(!entities.is_empty(), "{kind:?} yields something");
    let mut hung = Vec::new();
    for object in points.iter().chain(&entities) {
        let mut model = model.clone();
        let r = model.bench.n(object);
        let (at, ops) = match solved.object(object).expect("there") {
            SketchObject::Point(_) => {
                let at = position(&solved, object);
                (at, vec![pt(at + BESIDE), line(r, created(0))])
            }
            SketchObject::Entity(entity) => {
                let drawn = solved.entity_curve(entity).expect("valid").expect("a curve");
                // Off the middle, which a slot in the middle takes away.
                let at = drawn.curve.eval(drawn.t0 + (drawn.t1 - drawn.t0) * 0.1);
                let on = con(C::PointOnCurve {
                    point: created(0),
                    curve: r,
                });
                (at, vec![pt(at), on])
            }
            other => panic!("a derivation yields points and entities, not {other:?}"),
        };
        let names = model.bench.edited(sketch, &ops);
        // The line comes after its end, the relation after its point.
        let is_line = matches!(ops[1], SketchOp::AddEntity { .. });
        let added = names[usize::from(is_line)][0].clone();
        hung.push(Hung {
            model,
            sketch: sketch.clone(),
            added,
            at: solved.frame().global(at),
        });
    }
    hung
}

impl Hung {
    /// Where the point is after an event, in space, or what the features say.
    fn after(&self, run: fn(&mut Model) -> Result<(), FeatureFailure>) -> (State, Result<Vec3, String>) {
        let mut model = self.model.clone();
        let result = run(&mut model);
        let place = match result {
            Err(e) => Err(said(&e.error)),
            Ok(()) => {
                let solved = model.bench.solved(&self.sketch);
                let place = match solved.object(&self.added) {
                    Ok(SketchObject::Entity(_)) => position(solved, &geometry(solved, &self.added).line().start),
                    _ => position(solved, &self.added),
                };
                Ok(solved.frame().global(place))
            }
        };
        (model.bench.input(&self.sketch).clone(), place)
    }
}

/// How far `p` is from the line or the point of a shape, the line running on beyond its ends.
fn off(shape: &Shape, p: Vec3) -> f64 {
    match shape {
        Shape::Point(q) => q.dist(p),
        Shape::Curve(curve, from, _) => {
            let along = curve.derivative(*from).normalized().expect("a direction");
            (p - curve.eval(*from)).cross(along).length()
        }
        Shape::Plane(_) => panic!("a plane is no part of an outline"),
    }
}

/// The edges and the corners of the top of the block of the scene.
fn outline_of_the_top() -> Vec<Shape> {
    let corners = [(0.0, 0.0), (40.0, 0.0), (40.0, 20.0), (0.0, 20.0)].map(|(x, y)| Vec3::new(x, y, 10.0));
    let edges = (0..4).map(|k| segment(corners[k], corners[(k + 1) % 4]));
    edges.chain(corners.map(Shape::Point)).collect()
}

/// Fails with everything that went wrong.
fn assert_none(count: usize, wrong: &BTreeMap<String, Vec<String>>) {
    for (what, found) in wrong {
        eprintln!("{what}\n    {}", found.join("\n    "));
    }
    assert!(count > 0 && wrong.is_empty(), "{} of {count} do not hold", wrong.len());
}

#[test]
fn what_hangs_on_the_outline_and_on_the_offset_of_a_face_stays_where_the_face_is_cut_and_joined() {
    let scene = block();
    let mut model = (scene.build)(scene.start);
    let flat = model.bench.sketch_on(TOP);
    let spatial = model.bench.sketch_in_space();
    let top = face(model.bench.input(&flat), Token::End, 0);
    let pieces = outline_of_the_top();
    let (mut count, mut wrong) = (0, BTreeMap::<String, Vec<String>>::new());
    let outwards = DerivationKindSpec::Offset { distance: OFFSET };
    let inwards = DerivationKindSpec::Offset { distance: -OFFSET };
    for (sketch, kind, distance) in [
        (&flat, DerivationKindSpec::Convert, 0.0),
        (&flat, outwards, OFFSET),
        (&flat, inwards, OFFSET),
        (&spatial, DerivationKindSpec::Convert, 0.0),
    ] {
        for hung in hung(&model, sketch, &top, &kind) {
            // Seen from above; the sketch in a plane lies under the face.
            let up = |p: Vec3| Vec3::new(p.x, p.y, 10.0);
            // What of the outline it was hung on: an edge it lies beside, a corner, or, on the centre of a corner of
            // the offset, the corner itself.
            let is_beside = |shape: &Shape, distance: f64| match shape {
                Shape::Curve(curve, from, to) => {
                    let along = curve.derivative(*from).dot(up(hung.at) - curve.eval(*from));
                    (off(shape, up(hung.at)) - distance).abs() < FOUND && along > -FOUND && along < to - from + FOUND
                }
                _ => (off(shape, up(hung.at)) - distance).abs() < FOUND,
            };
            let is_center = pieces.iter().any(|shape| is_beside(shape, 0.0));
            let distance = if is_center { 0.0 } else { distance };
            let on: Vec<&Shape> = pieces.iter().filter(|shape| is_beside(shape, distance)).collect();
            assert!(!on.is_empty(), "{:?} is hung on no part of the outline", hung.at);
            for event in EVENTS {
                count += 1;
                let (input, place) = hung.after(event.run);
                let left: Vec<Shape> = on.iter().filter_map(|shape| shape.in_model(&input, &[])).collect();
                // What is hung on a corner goes with the corner, whatever becomes of the edges there.
                let corners = |shapes: &mut dyn Iterator<Item = &Shape>| {
                    shapes.filter(|shape| matches!(shape, Shape::Point(_))).count()
                };
                let is_there = !left.is_empty() && corners(&mut left.iter()) == corners(&mut on.iter().copied());
                let stays = |p: Vec3| left.iter().any(|shape| (off(shape, up(p)) - distance).abs() < FOUND);
                let found = match place {
                    Ok(p) if stays(p) => Ok(()),
                    Ok(p) if is_there => Err(format!("went to {p:?}")),
                    Ok(p) => Err(format!("holds at {p:?} on what is gone")),
                    Err(e) if is_there => Err(e),
                    Err(_) => Ok(()),
                };
                if let Err(e) = found {
                    let of = wrong
                        .entry(format!("{} | {} | {kind:?}", event.name, sketch.to_text()))
                        .or_default();
                    of.push(format!("hung at {:?}: {e}", hung.at));
                }
            }
        }
    }
    assert_none(count, &wrong);
}

/// The column of the scene at its start: the axis at (30, 12), the radius 8, the height 10. Its outline from the front
/// are the lines at x = 22 and x = 38.
const SIDES: [f64; 2] = [22.0, 38.0];

/// A change of the column, and the ranges of z over which it still has its outline on the left and on the right.
struct Change {
    name: &'static str,
    run: fn(&mut Model) -> Result<(), FeatureFailure>,
    left: [&'static [(f64, f64)]; 2],
}

/// The features of the column: its sketch and its extrusion.
const COLUMN: usize = 2;

/// The length of a cut that goes through everything on both sides of its sketch, in mm.
const THROUGH: f64 = 100.0;

/// The outline of a side no change touches.
const WHOLE: &[(f64, f64)] = &[(0.0, 10.0)];

/// Extrudes a rectangle of a base plane from corner to corner in space, to both sides of the plane.
fn block_through(bench: &mut Bench, plane: BasePlane, corners: [Vec3; 2], length: f64, adds: bool) {
    let sketch = bench.sketch_on(PlaneChoice::Base(plane));
    let [a, b] = corners.map(|p| bench.solved(&sketch).frame().local(p).xy());
    let corner = Vec2::new(a.x.min(b.x), a.y.min(b.y));
    let size = Vec2::new((a.x - b.x).abs(), (a.y - b.y).abs());
    bench.edited(&sketch, &rectangle(corner, size));
    let body = vec![bench.body()];
    let operation = match adds {
        true => ToolOperation::Add(body),
        false => ToolOperation::Remove(body),
    };
    bench.extrude_some(&sketch, |_| true, ExtrudeExtent::Symmetric(length), operation);
    bench.update().expect("changes the column");
}

const fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3 { x, y, z }
}

const CHANGES: &[Change] = &[
    Change {
        name: "the rim on top is rounded",
        run: |m| m.bench.upstream(COLUMN, |b| b.fillet(v(30.0, 20.0, 10.0), 2.0)),
        left: [&[(0.0, 8.0)], &[(0.0, 8.0)]],
    },
    Change {
        name: "the right is cut off",
        run: |m| {
            let corners = [v(36.0, 0.0, 0.0), v(50.0, 30.0, 0.0)];
            m.bench
                .upstream(COLUMN, |b| block_through(b, BasePlane::Top, corners, THROUGH, false))
        },
        left: [WHOLE, &[]],
    },
    Change {
        name: "the left is cut off",
        run: |m| {
            let corners = [v(10.0, 0.0, 0.0), v(24.0, 30.0, 0.0)];
            m.bench
                .upstream(COLUMN, |b| block_through(b, BasePlane::Top, corners, THROUGH, false))
        },
        left: [&[], WHOLE],
    },
    Change {
        name: "a slot cuts the column in two",
        run: |m| {
            let corners = [v(28.0, 0.0, 0.0), v(32.0, 30.0, 0.0)];
            m.bench
                .upstream(COLUMN, |b| block_through(b, BasePlane::Top, corners, THROUGH, false))
        },
        left: [WHOLE, WHOLE],
    },
    Change {
        name: "a slot splits the mantle in front",
        run: |m| {
            let corners = [v(28.0, 0.0, 0.0), v(32.0, 8.0, 0.0)];
            m.bench
                .upstream(COLUMN, |b| block_through(b, BasePlane::Top, corners, THROUGH, false))
        },
        left: [WHOLE, WHOLE],
    },
    Change {
        name: "a notch splits the outline on the right",
        run: |m| {
            let corners = [v(34.0, 0.0, 4.0), v(50.0, 0.0, 6.0)];
            m.bench
                .upstream(COLUMN, |b| block_through(b, BasePlane::Front, corners, THROUGH, false))
        },
        left: [WHOLE, &[(0.0, 4.0), (6.0, 10.0)]],
    },
    Change {
        name: "a step shortens the outline on the left",
        run: |m| {
            let corners = [v(10.0, 0.0, 7.0), v(26.0, 0.0, 20.0)];
            m.bench
                .upstream(COLUMN, |b| block_through(b, BasePlane::Front, corners, THROUGH, false))
        },
        left: [&[(0.0, 7.0)], WHOLE],
    },
    Change {
        name: "a plate covers the lower half",
        run: |m| {
            let corners = [v(10.0, 0.0, 0.0), v(50.0, 30.0, 0.0)];
            m.bench
                .upstream(COLUMN, |b| block_through(b, BasePlane::Top, corners, 10.0, true))
        },
        left: [&[(5.0, 10.0)], &[(5.0, 10.0)]],
    },
];

#[test]
fn what_hangs_on_the_silhouette_of_a_column_stays_where_the_column_is_cut() {
    let scene = cylinder();
    let mut model = (scene.build)(scene.start);
    let sketch = model.bench.sketch_on(PlaneChoice::Base(BasePlane::Front));
    let mantle = face(model.bench.input(&sketch), Token::Side, 0);
    let hung = hung(&model, &sketch, &mantle, &DerivationKindSpec::Silhouette);
    assert_eq!(hung.len(), 6, "two lines and their ends");
    let (mut count, mut wrong) = (0, BTreeMap::<String, Vec<String>>::new());
    for hung in &hung {
        let side = SIDES
            .iter()
            .position(|x| (x - hung.at.x).abs() < FOUND)
            .expect("a side");
        for change in CHANGES {
            count += 1;
            let left = change.left[side];
            let (from, to) = (left.first().map(|r| r.0), left.last().map(|r| r.1));
            let found = match (hung.after(change.run).1, from.zip(to)) {
                (Ok(p), Some((from, to))) => near("the side", p.x, SIDES[side]).and_then(|()| match hung.at.z {
                    z if z.abs() < FOUND => near("the lower end", p.z, from),
                    z if (z - 10.0).abs() < FOUND => near("the upper end", p.z, to),
                    _ => Ok(()),
                }),
                (Err(e), Some(_)) => Err(e),
                (Ok(p), None) => Err(format!("holds at {p:?} on what is gone")),
                (Err(_), None) => Ok(()),
            };
            if let Err(e) = found {
                let of = wrong.entry(change.name.to_string()).or_default();
                of.push(format!("hung at {:?}: {e}", hung.at));
            }
        }
    }
    assert_none(count, &wrong);
}
