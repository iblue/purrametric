//! Links in a sketch on Faces that are not planar ([`every_link`](crate::holds_through_the_steps)): the sketch lies in
//! the flat of the Faces, so an object on them has its image there, which this module computes by rolling the object
//! off onto the tangent plane at the origin of the sketch: a cylinder and the walls of a prism by their lengths along
//! the outline, a cone about its tip.

use std::collections::BTreeMap;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

use pm_features::prelude::*;
use pm_features::{Draft, EndCondition, Feature, State, ToolOperation};
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Circle, Curve, Frame};
use pm_naming::{Name, Reference, Token};
use pm_numerics::{Box2, Vec2, Vec3, asin, cos, sin, tan};
use pm_protocol::sketch::{ConstraintSpec as C, ShapeSpec, SketchOp};
use pm_sketch::{SketchObject, SketchPoint};

use crate::bench::{Bench, FOUND, Ground, con, created, edge, geometry, line, position, pt, rectangle, said, vertex};
use crate::scene::{Model, Place, Scene, Source, block, round_corner, round_sketch};
use crate::shape::{Shape, segment};
use crate::{holds_by_the_links, holds_through_the_steps, is_played, linked, links, measure, report};

/// The height of the origin of the sketches above the Top plane, in mm.
pub const LEVEL: f64 = 4.0;

/// The heights a slot through the column lies between: its bottom, and above every column.
const SLOT: [f64; 2] = [7.0, 60.0];

/// The slot runs through the column along the x axis between these places on the y axis.
const SLOT_SIDES: [f64; 2] = [9.0, 15.0];

/// The numbers of the column at first: the two coordinates of its axis, its radius and its height.
pub const COLUMN: [f64; 4] = [30.0, 12.0, 8.0, 10.0];

/// The angles about the axis of the column at which the sketches have their origin, counted from its seam: so that the
/// middle of the edge of the slot at the seam lies just within an end of the main turn at first and passes it in the
/// steps, so that this edge lies across the end, and so that its middle lies on the end as exactly as it can, as near
/// to the origin one way round as the other.
const ORIGINS: [f64; 3] = [PI - 0.02, PI - 0.5, PI];

/// How far the origin of the sketch on three walls lies from where the first of them begins, in mm: beyond that wall in
/// the last step of its scene.
const ALONG: f64 = 7.0;

/// The angle between the axis and the side of the cone, in rad.
const DRAFT: f64 = 0.3;

/// The draft of the cone, which has its tip above.
const NARROWING: Draft = Draft {
    angle: DRAFT,
    outward: false,
};

/// The Face a point lies on.
pub fn face_at(state: &State, p: Vec3) -> Reference {
    let world = state.world();
    let is_on = |id| {
        let lanes = world.face(id).loops().flat_map(|l| l.lanes());
        let range = lanes.fold(Box2::empty(), |range, lane| range.union(&lane.uv_box()));
        world.face(id).surface().project(p, range).1 < FOUND
    };
    let on = world.faces().iter().find(|(id, _)| is_on(*id));
    let (_, face) = on.unwrap_or_else(|| panic!("no face at {p:?}"));
    Reference::new(state, face.name().clone()).expect("a face")
}

/// The place on a column of the numbers `n` at an angle about its axis and a height.
pub fn on_column(n: &[f64], angle: f64, height: f64) -> Vec3 {
    Vec3::new(n[0] + n[2] * cos(angle), n[1] + n[2] * sin(angle), height)
}

/// The angles at which the plane across the y axis at `y` cuts the column: the one at the seam, and the one away from
/// it.
fn across(n: &[f64], y: f64) -> [f64; 2] {
    let angle = asin((y - n[1]) / n[2]);
    [angle, PI - angle]
}

/// The segment of a column between the two places `ends` gives, each an angle and a height, rolled off onto the tangent
/// plane at the origin `ORIGINS[K]`: at first on the turn on which its middle lies, and then where it was.
fn rolled<const K: usize>(n: &[f64], ends: impl Fn(&[f64]) -> [(f64, f64); 2]) -> Shape {
    let origin = ORIGINS[K];
    let middle = |n: &[f64]| {
        let [a, b] = ends(n);
        (a.0 + b.0) / 2.0 - origin
    };
    let first = middle(&COLUMN) - (middle(&COLUMN) / TAU).round() * TAU;
    let turn = ((middle(n) - first) / TAU).round() * TAU;
    let around = Vec3::new(-sin(origin), cos(origin), 0.0);
    let from = on_column(n, origin, LEVEL);
    let [a, b] =
        ends(n).map(|(angle, height)| from + around * (n[2] * (angle - origin - turn)) + Vec3::Z * (height - LEVEL));
    segment(a, b)
}

/// A column with a slot across its top, which leaves an edge at the seam of its mantle and one opposite; its numbers
/// are the two coordinates of its axis, its radius and its height.
pub fn slotted_column<const K: usize>() -> Scene {
    Scene {
        name: [
            "slotted column",
            "slotted column, its slot across the end of the turn",
            "slotted column, the middle of its slot on the end of the turn",
        ][K],
        start: &COLUMN,
        steps: &[
            &[31.0, 12.5, 8.2, 10.0],
            &[33.0, 13.0, 7.0, 11.0],
            &[30.0, 12.0, 14.0, 10.0],
            &[30.0, 10.0, 8.0, 8.0],
        ],
        build: |n| {
            let (bench, sketch, dimensions) = round_sketch(n);
            let mut model = Model {
                bench,
                sketch,
                dimensions,
                extrude: None,
                turning: None,
                last: None,
            };
            let length = EndCondition::Blind(n[3]);
            model.extrude = Some(model.bench.extrude(&model.sketch, length, ToolOperation::NewBody));
            model.bench.update().expect("a column");
            let across = model.bench.plane(Vec3::ZERO, Vec3::X).1;
            let slot = model.bench.sketch_on(across);
            let frame = *model.bench.solved(&slot).frame();
            let corner = |y: f64, z: f64| frame.local(Vec3::new(0.0, y, z)).xy();
            let (a, b) = (corner(SLOT_SIDES[0], SLOT[0]), corner(SLOT_SIDES[1], SLOT[1]));
            let low = Vec2::new(a.x.min(b.x), a.y.min(b.y));
            let size = Vec2::new((b.x - a.x).abs(), (b.y - a.y).abs());
            model.bench.edited(&slot, &rectangle(low, size));
            let body = model.bench.body();
            model
                .bench
                .extrude(&slot, EndCondition::ThroughAll, ToolOperation::Remove(vec![body]));
            model.bench.update().expect("a slot");
            model
        },
        sources: vec![
            Source {
                name: "rim below",
                find: |s, n| (edge(s, on_column(n, 1.0, 0.0)), None),
                shape: |_, n| rolled::<K>(n, |_| [(0.0, 0.0), (TAU, 0.0)]),
                drawn: false,
            },
            Source {
                name: "rim beside the slot",
                find: |s, n| {
                    let [near, far] = across(n, SLOT_SIDES[1]);
                    let start = vertex(s, on_column(n, near, n[3]));
                    (edge(s, on_column(n, (near + far) / 2.0, n[3])), Some(start))
                },
                shape: |_, n| rolled::<K>(n, |n| across(n, SLOT_SIDES[1]).map(|angle| (angle, n[3]))),
                drawn: false,
            },
            Source {
                name: "bottom of the slot",
                find: |s, n| {
                    let [from, to] = [SLOT_SIDES[1], SLOT_SIDES[0]].map(|y| across(n, y)[1]);
                    let start = vertex(s, on_column(n, from, SLOT[0]));
                    (edge(s, on_column(n, (from + to) / 2.0, SLOT[0])), Some(start))
                },
                shape: |_, n| {
                    rolled::<K>(n, |n| {
                        [SLOT_SIDES[1], SLOT_SIDES[0]].map(|y| (across(n, y)[1], SLOT[0]))
                    })
                },
                drawn: false,
            },
            Source {
                name: "bottom of the slot at the seam",
                find: |s, n| {
                    let [from, to] = SLOT_SIDES.map(|y| across(n, y)[0]);
                    let start = vertex(s, on_column(n, from, SLOT[0]));
                    (edge(s, on_column(n, (from + to) / 2.0, SLOT[0])), Some(start))
                },
                shape: |_, n| rolled::<K>(n, |n| SLOT_SIDES.map(|y| (across(n, y)[0], SLOT[0]))),
                drawn: false,
            },
            Source {
                name: "side of the slot",
                find: |s, n| {
                    let angle = across(n, SLOT_SIDES[1])[1];
                    let start = vertex(s, on_column(n, angle, SLOT[0]));
                    (edge(s, on_column(n, angle, (SLOT[0] + n[3]) / 2.0)), Some(start))
                },
                shape: |_, n| {
                    rolled::<K>(n, |n| {
                        [SLOT[0], n[3]].map(|height| (across(n, SLOT_SIDES[1])[1], height))
                    })
                },
                drawn: false,
            },
        ],
        places: vec![Place {
            name: "its mantle",
            on_face: true,
            lay: |m, n| {
                let mantle = face_at(m.bench.part.current(), on_column(n, ORIGINS[K], LEVEL));
                Ground::Faces(vec![mantle], on_column(n, ORIGINS[K], LEVEL))
            },
        }],
    }
}

/// A cone upright on the Top plane, narrower on top; its numbers are the two coordinates of its axis, its radius below
/// and its height.
pub fn cone() -> Scene {
    /// The radius at a height.
    fn radius(n: &[f64], height: f64) -> f64 {
        n[2] - height * tan(DRAFT)
    }
    /// The place at an angle about the axis and a height.
    fn on_cone(n: &[f64], angle: f64, height: f64) -> Vec3 {
        on_column(&[n[0], n[1], radius(n, height)], angle, height)
    }
    /// The rim at a height, rolled off about the tip.
    fn rim(n: &[f64], height: f64) -> Shape {
        let (s, c) = (sin(DRAFT), cos(DRAFT));
        // Away from the axis at the origin, which lies opposite the seam.
        let out = -Vec3::X;
        let up = Vec3::Z * c - out * s;
        let tip = on_cone(n, PI, LEVEL) + up * (radius(n, LEVEL) / s);
        let frame = Frame::new(tip, out * c + Vec3::Z * s, -up).expect("a frame");
        let circle = Circle::new(frame, radius(n, height) / s);
        Shape::Curve(Curve::Circle(circle), -PI * s, PI * s)
    }
    Scene {
        name: "cone",
        start: &[30.0, 12.0, 8.0, 10.0],
        steps: &[
            &[31.0, 12.5, 8.2, 10.0],
            &[50.0, 14.0, 14.0, 25.0],
            &[30.0, 12.0, 25.0, 10.0],
            &[30.0, 12.0, 8.0, 5.0],
        ],
        build: |n| {
            let (bench, sketch, dimensions) = round_sketch(n);
            let mut model = Model {
                bench,
                sketch,
                dimensions,
                extrude: None,
                turning: None,
                last: None,
            };
            let length = EndCondition::Blind(n[3]);
            let extrude = model.bench.extrude(&model.sketch, length, ToolOperation::NewBody);
            drafted(&mut model.bench, &extrude, Some(NARROWING));
            model.extrude = Some(extrude);
            model.bench.update().expect("a cone");
            model
        },
        sources: vec![
            Source {
                name: "rim below",
                find: |s, n| (edge(s, on_cone(n, 1.0, 0.0)), None),
                shape: |_, n| rim(n, 0.0),
                drawn: false,
            },
            Source {
                name: "rim on top",
                find: |s, n| (edge(s, on_cone(n, 1.0, n[3])), None),
                shape: |_, n| rim(n, n[3]),
                drawn: false,
            },
        ],
        places: vec![Place {
            name: "its mantle",
            on_face: true,
            lay: |m, n| {
                let mantle = face_at(m.bench.part.current(), on_cone(n, PI, LEVEL));
                Ground::Faces(vec![mantle], on_cone(n, PI, LEVEL))
            },
        }],
    }
}

/// Gives an extrusion a draft, or none.
pub fn drafted(bench: &mut Bench, extrude: &Name, draft: Option<Draft>) {
    let at = bench.at(extrude);
    let Feature::Extrude(feature) = bench.part.features()[at].clone() else {
        panic!("an extrusion")
    };
    bench
        .part
        .replace(at, Feature::Extrude(feature.with_drafts(draft, None)));
}

/// The block with a sketch on its wall on the right as a Face, whose flat is its plane, and what lies on that wall. The
/// origin lies where the slot that splits the edges on the right leaves nothing of the wall.
pub fn wall() -> Scene {
    let block = block();
    let of_the_wall = ["vertex on top", "vertex below", "edge along y below", "upright edge"];
    Scene {
        name: "wall of the block",
        places: vec![Place {
            name: "the wall",
            on_face: true,
            lay: |m, n| {
                let origin = Vec3::new(n[0], ALONG, LEVEL);
                Ground::Faces(vec![face_at(m.bench.part.current(), origin)], origin)
            },
        }],
        sources: (block.sources.into_iter())
            .filter(|source| of_the_wall.contains(&source.name))
            .collect(),
        ..block
    }
}

/// The three walls at the round corner of the block, joined smoothly: the sketch has its origin on the first, the one
/// on the right.
pub fn three_walls() -> Scene {
    /// Where the walls begin and end along the outline, from the origin.
    fn joints(n: &[f64]) -> [f64; 4] {
        let first = n[1] - n[3] - ALONG;
        let round = first + n[3] * FRAC_PI_2;
        [-ALONG, first, round, round + n[0] - n[3]]
    }
    /// The place on the first wall at which the origin is.
    fn origin(n: &[f64]) -> Vec3 {
        Vec3::new(n[0], ALONG, LEVEL)
    }
    /// The segment between two places, each a length along the outline and a height, rolled off.
    fn flat(n: &[f64], a: (f64, f64), b: (f64, f64)) -> Shape {
        let [a, b] = [a, b].map(|(along, height)| origin(n) + Vec3::Y * along + Vec3::Z * (height - LEVEL));
        segment(a, b)
    }
    /// The place on the round halfway around, at a height.
    fn halfway(n: &[f64], height: f64) -> Vec3 {
        on_column(&[n[0] - n[3], n[1] - n[3], n[3]], FRAC_PI_2 / 2.0, height)
    }
    let corner = round_corner();
    Scene {
        name: "walls at a round corner",
        places: vec![Place {
            name: "the three walls",
            on_face: true,
            lay: |m, n| {
                let state = m.bench.part.current();
                let behind = Vec3::new((n[0] - n[3]) / 2.0, n[1], LEVEL);
                let walls = [origin(n), halfway(n, LEVEL), behind].map(|p| face_at(state, p));
                Ground::Faces(walls.to_vec(), origin(n))
            },
        }],
        sources: vec![
            Source {
                name: "edge of the round on top",
                find: |s, n| {
                    let start = vertex(s, Vec3::new(n[0], n[1] - n[3], n[2]));
                    (edge(s, halfway(n, n[2])), Some(start))
                },
                shape: |_, n| flat(n, (joints(n)[1], n[2]), (joints(n)[2], n[2])),
                drawn: false,
            },
            Source {
                name: "edge of the wall behind on top",
                find: |s, n| {
                    let start = vertex(s, Vec3::new(n[0] - n[3], n[1], n[2]));
                    let middle = Vec3::new((n[0] - n[3]) / 2.0, n[1], n[2]);
                    (edge(s, middle), Some(start))
                },
                shape: |_, n| flat(n, (joints(n)[2], n[2]), (joints(n)[3], n[2])),
                drawn: false,
            },
            Source {
                name: "edge of the first wall below",
                find: |s, n| {
                    let middle = Vec3::new(n[0], (n[1] - n[3]) / 2.0, 0.0);
                    (edge(s, middle), Some(vertex(s, Vec3::X * n[0])))
                },
                shape: |_, n| flat(n, (joints(n)[0], 0.0), (joints(n)[1], 0.0)),
                drawn: false,
            },
            Source {
                name: "upright edge at the end",
                find: |s, n| {
                    let start = Vec3::Y * n[1];
                    (edge(s, start + Vec3::Z * (n[2] / 2.0)), Some(vertex(s, start)))
                },
                shape: |_, n| flat(n, (joints(n)[3], 0.0), (joints(n)[3], n[2])),
                drawn: false,
            },
            Source {
                name: "upright edge between two walls",
                find: |s, n| {
                    let start = Vec3::new(n[0], n[1] - n[3], 0.0);
                    (edge(s, start + Vec3::Z * (n[2] / 2.0)), Some(vertex(s, start)))
                },
                shape: |_, n| flat(n, (joints(n)[1], 0.0), (joints(n)[1], n[2])),
                drawn: false,
            },
        ],
        ..corner
    }
}

#[test]
fn every_link_on_the_mantle_of_a_column_holds_while_it_changes_its_sizes() {
    holds_through_the_steps(&slotted_column::<0>());
}

#[test]
fn every_link_across_the_end_of_the_turn_of_a_column_holds_while_it_changes_its_sizes() {
    holds_through_the_steps(&slotted_column::<1>());
}

/// The link that needs a circle about the centre of a rim. On a cone that is its tip, about which the flat goes around
/// in less than a revolution, so that a whole circle overlaps itself.
const ABOUT_THE_TIP: &str = "concentric";

#[test]
fn every_link_on_a_cone_holds_while_it_changes_its_sizes() {
    holds_by_the_links(&cone(), |link| link.name != ABOUT_THE_TIP);
}

#[test]
fn a_circle_about_the_tip_of_a_cone_overlaps_itself_and_is_refused() {
    let scene = cone();
    let link = links(&scene.places[0]).find(|link| link.name == ABOUT_THE_TIP);
    for source in &scene.sources {
        let made = linked(&scene, &scene.places[0], source, link.expect("the link")).expect("it fits a rim");
        let error = made.err().expect("no such circle");
        assert!(error.contains("refused") && error.contains("OverlapsItself"), "{error}");
    }
}

#[test]
fn a_conic_as_narrow_as_a_needle_parts_the_faces_at_whose_corner_it_ends() {
    /// The corner of the first wall at the round, in the flat.
    const CORNER: Vec2 = Vec2 { x: ALONG, y: -LEVEL };
    /// The conic begins beside the corner outside of the walls and comes back to it from within, its two sides a
    /// fraction of a millimetre apart.
    const START: Vec2 = Vec2 {
        x: 7.038362,
        y: -4.038362,
    };
    const APEX: Vec2 = Vec2 {
        x: 1.259612,
        y: 0.812644,
    };
    const RHO: f64 = 0.7428;
    /// How many shapes it has, and by how much the apex moves along the wall from one to the next, in mm.
    const SHAPES: u32 = 40;
    const STEP: f64 = 0.01;
    let scene = three_walls();
    let mut model = (scene.build)(scene.start);
    let ground = (scene.places[0].lay)(&mut model, scene.start);
    let sketch = model.bench.sketch_at(ground);
    let is_corner = |p: &&SketchPoint| p.is_taken() && p.position.dist(CORNER.with_z(0.0)) < FOUND;
    let mut points = model.bench.solved(&sketch).points().map(|(_, p)| p);
    let corner = points.find(is_corner).expect("a corner of the first wall").name.clone();
    let mut wrong = Vec::new();
    for shape in 0..SHAPES {
        let apex = APEX + Vec2::X * (STEP * f64::from(shape));
        let middle = (START + CORNER) * 0.5;
        let shoulder = middle + (apex - middle) * RHO;
        let mut bench = model.bench.reopened();
        bench.update().expect("the walls");
        let conic = SketchOp::AddShape {
            shape: ShapeSpec::Conic {
                start: created(0),
                end: bench.n(&corner),
                apex: created(1),
                shoulder: [shoulder.x, shoulder.y, 0.0],
            },
            construction: false,
        };
        bench
            .edit(&sketch, &[pt(START), pt(apex), conic])
            .unwrap_or_else(|e| panic!("refused: {e:?}"));
        if let Err(failure) = bench.update() {
            wrong.push((shape, said(&failure.error)));
        }
    }
    assert!(wrong.is_empty(), "{} of {SHAPES}: {:?}", wrong.len(), wrong[0]);
}

/// The link that chamfers two lines at a vertex.
const AT_A_CORNER: &str = "chamfered at";

#[test]
fn every_link_on_a_wall_of_a_block_holds_while_it_changes_its_sizes() {
    holds_by_the_links(&wall(), |link| link.name != AT_A_CORNER);
}

#[test]
fn a_chamfer_at_a_corner_of_the_faces_is_refused_with_their_boundary() {
    // Two sides of the boundary end there besides the two lines, and they follow the model.
    let scene = wall();
    let link = links(&scene.places[0]).find(|link| link.name == AT_A_CORNER);
    let mut refused = 0;
    for source in &scene.sources {
        if let Some(made) = linked(&scene, &scene.places[0], source, link.expect("the link")) {
            let error = made.err().expect("no such corner");
            assert!(error.contains("Derived") && error.contains("Boundary"), "{error}");
            refused += 1;
        }
    }
    assert!(refused > 0, "a corner of the wall is among the sources");
}

#[test]
fn every_link_on_three_walls_holds_while_they_change_their_sizes() {
    holds_through_the_steps(&three_walls());
}

/// The slot of a column leaves an edge of one name on either side of it. What the user hangs on the boundary at the one
/// of the seam, by its corners and by the edge between them, stays on it through the steps of the scene, also in the
/// part opened from its file. At last the column moves at once so far that the slot, which begins at the plane x = 0,
/// cuts it on the side of the seam alone: in space what is left lies far from both, on the mantle it lies where it lay.
fn holds_where_the_slot_leaves_the_other_side<const K: usize>() {
    /// The corners of the slot on the side of the seam, the two at its bottom first.
    fn corners(n: &[f64]) -> [Vec3; 4] {
        let [a, b] = SLOT_SIDES.map(|y| across(n, y)[0]);
        [(a, SLOT[0]), (b, SLOT[0]), (a, n[3]), (b, n[3])].map(|(angle, height)| on_column(n, angle, height))
    }
    let scene = slotted_column::<K>();
    let mut model = (scene.build)(scene.start);
    let ground = (scene.places[0].lay)(&mut model, scene.start);
    let sketch = model.bench.sketch_at(ground);
    let entry = |bench: &Bench| bench.part.current().sketch(&sketch).expect("solved").clone();
    let on_the_mantle = |bench: &Bench, p: Vec3| entry(bench).place().point_in_space(p).expect("on the mantle");
    let solved = entry(&model.bench).sketch;
    let taken = |corner: Vec3| {
        let is_it = |p: &&SketchPoint| p.is_taken() && on_the_mantle(&model.bench, p.position).dist(corner) < FOUND;
        solved.points().map(|(_, p)| p).find(is_it).expect("a corner").clone()
    };
    let hung = corners(scene.start).map(taken);
    let [a, b] = SLOT_SIDES.map(|y| across(scene.start, y)[0]);
    let bottom = edge(
        model.bench.input(&sketch),
        on_column(scene.start, (a + b) / 2.0, SLOT[0]),
    );
    let boundary = solved.boundary().expect("the edges of the mantle");
    let Some(SketchObject::Entity(bottom)) = solved.image_of(boundary, Token::Projected, &bottom) else {
        panic!("the bottom of the slot on the mantle")
    };
    // A line from every corner, and a point on the edge at the bottom.
    let mut ops = Vec::new();
    for corner in &hung {
        let n = ops.len() as u32;
        ops.push(pt(corner.position.xy() - Vec2::new(1.0, 3.0)));
        ops.push(line(model.bench.n(&corner.name), created(n)));
    }
    let n = ops.len() as u32;
    ops.push(pt((hung[0].position.xy() + hung[1].position.xy()) * 0.5 + Vec2::Y));
    ops.push(con(C::PointOnCurve {
        point: created(n),
        curve: model.bench.n(&solved.entity(bottom).name),
    }));
    let made = model.bench.edited(&sketch, &ops);
    let holds = |bench: &Bench, now: &[f64]| {
        let solved = bench.solved(&sketch);
        for (corner, names) in corners(now).into_iter().zip(made.chunks(2)) {
            let start = position(solved, &geometry(solved, &names[1][0]).line().start);
            let there = on_the_mantle(bench, start);
            assert!(there.dist(corner) < FOUND, "at {now:?}: {there:?}, not {corner:?}");
        }
        let on_the_edge = on_the_mantle(bench, position(solved, &made[n as usize][0]));
        assert!((on_the_edge.z - SLOT[0]).abs() < FOUND, "at {now:?}: {on_the_edge:?}");
    };
    let moved: &[f64] = &[6.0, 12.0, 8.0, 10.0];
    for step in scene.steps.iter().copied().chain([scene.start, moved]) {
        let regenerated = model.set(step);
        regenerated.unwrap_or_else(|e| panic!("at {step:?} it goes on: {}", said(&e.error)));
        holds(&model.bench, step);
        let mut again = model.bench.reopened();
        again
            .update()
            .expect("the opened part regenerates as the one that was saved");
        holds(&again, step);
        // On the same turn as well, which the places in space do not tell.
        let places = |bench: &Bench| -> Vec<Vec2> {
            let sketch = bench.solved(&sketch);
            sketch.points().map(|(_, p)| p.position.xy()).collect()
        };
        let (was, is) = (places(&model.bench), places(&again));
        assert_eq!(was.len(), is.len(), "at {step:?}");
        assert!(
            was.iter().zip(&is).all(|(p, q)| (*p - *q).length() < FOUND),
            "at {step:?}: {was:?} and {is:?}"
        );
    }
}

#[test]
fn what_hangs_on_one_side_of_a_slot_stays_there_where_the_column_leaves_the_other_at_once() {
    holds_where_the_slot_leaves_the_other_side::<0>();
}

#[test]
fn what_hangs_on_a_slot_across_the_end_of_the_turn_stays_there_where_the_column_leaves_the_other_side_at_once() {
    holds_where_the_slot_leaves_the_other_side::<1>();
}

#[test]
fn what_hangs_on_a_slot_as_far_from_the_origin_either_way_round_stays_there() {
    holds_where_the_slot_leaves_the_other_side::<2>();
}

/// Half the side of a notch, in mm.
const NOTCH: f64 = 1.0;

/// Cuts a notch into a round body at each of the places, from a height up to another one, before the features from the
/// one at `before` on.
fn notched(model: &mut Model, before: usize, places: &[Vec3], [from, to]: [f64; 2]) -> Result<(), String> {
    let cut = |bench: &mut Bench| {
        for place in places {
            let level = bench.plane(Vec3::Z * from, Vec3::Z).1;
            let sketch = bench.sketch_on(level);
            let middle = bench.solved(&sketch).frame().local(*place).xy();
            let half = Vec2::new(NOTCH, NOTCH);
            bench.edited(&sketch, &rectangle(middle - half, half * 2.0));
            let body = bench.body();
            let up = EndCondition::Blind(to - from);
            bench.extrude(&sketch, up, ToolOperation::Remove(vec![body]));
            bench.update().expect("a notch");
        }
    };
    let regenerated = model.bench.upstream(before, cut);
    regenerated.map_err(|e| said(&e.error))
}

/// The number of features of the slotted column before those of its slot: a sketch and its Extrude.
const BEFORE_THE_SLOT: usize = 2;

/// Of how many links to an arc that is notched one is tried every time. It has no factor in common with the number of
/// the links, so that every link meets notches cut before the slot and after it.
const SHARE: usize = 3;

/// A link to an arc of the rim on top of the slotted column beside its slot holds on the whole arc where a notch is cut
/// into it, also into the arc that lies across the end of the turn, and on the arc again when the notches are taken
/// back. Notches cut after the slot make pieces of a piece. With those cut before it the slot makes more pieces than
/// before, and only their neighbours tell of which one these are.
fn holds_on_a_notched_arc<const K: usize>() {
    /// The angles of the arc on the side of the slot away from the start of the seam: it runs across the seam where the
    /// plane at the slot does, and across the end of the turn of the second origin.
    fn arc(n: &[f64]) -> [f64; 2] {
        let [near, far] = across(n, SLOT_SIDES[0]);
        [far, near + TAU]
    }
    let mut scene = slotted_column::<K>();
    scene.sources.retain(|source| source.name == "rim beside the slot");
    scene.sources.push(Source {
        name: "rim on the other side of the slot",
        find: |s, n| {
            let [from, to] = arc(n);
            let start = vertex(s, on_column(n, from, n[3]));
            (edge(s, on_column(n, (from + to) / 2.0, n[3])), Some(start))
        },
        shape: |_, n| rolled::<K>(n, |n| arc(n).map(|angle| (angle, n[3]))),
        drawn: false,
    });
    let (mut tried, mut count, mut wrong) = (0, 0, BTreeMap::new());
    let place = &scene.places[0];
    // Where the notches are, as shares of the arc, and whether they are cut before the slot.
    let notches = [
        (&[0.5][..], false),
        (&[0.3], false),
        (&[0.8], false),
        (&[0.25, 0.7], false),
        (&[0.3], true),
        (&[0.25, 0.7], true),
    ];
    for (shares, is_before_slot) in notches {
        for source in &scene.sources {
            let ends = match source.name {
                "rim beside the slot" => across(&COLUMN, SLOT_SIDES[1]),
                _ => arc(&COLUMN),
            };
            let places: Vec<Vec3> = (shares.iter())
                .map(|share| on_column(&COLUMN, ends[0] + (ends[1] - ends[0]) * share, 0.0))
                .collect();
            for link in links(place) {
                tried += 1;
                if !is_played(tried, SHARE) {
                    continue;
                }
                let Some(Ok(mut linked)) = linked(&scene, place, source, link) else {
                    continue;
                };
                count += 1;
                let shape = (source.shape)(linked.model.bench.input(&linked.sketch), &COLUMN);
                let before = match is_before_slot {
                    true => BEFORE_THE_SLOT,
                    false => linked.model.bench.at(&linked.sketch),
                };
                let features = linked.model.bench.part.features().len();
                let mut found = notched(&mut linked.model, before, &places, [LEVEL + 2.0, SLOT[1]])
                    .and_then(|()| measure(&linked.model.bench, &linked, shape.clone()));
                if found.is_ok() {
                    let bench = &mut linked.model.bench;
                    (features..bench.part.features().len()).for_each(|_| bench.part.remove(before));
                    found = (bench.update().map_err(|e| said(&e.error)))
                        .and_then(|()| measure(&linked.model.bench, &linked, shape))
                        .map_err(|e| format!("taken back: {e}"));
                }
                if let Err(e) = found {
                    let when = if is_before_slot { "before the slot" } else { "after it" };
                    let what = format!("{shares:?} {when} | {} | {}", source.name, link.name);
                    wrong.insert(what, vec![e]);
                }
            }
        }
    }
    report(count, &wrong);
}

#[test]
fn every_link_to_an_arc_of_a_mantle_holds_on_the_whole_of_it_where_it_is_notched() {
    holds_on_a_notched_arc::<0>();
}

#[test]
fn every_link_to_an_arc_across_the_end_of_the_turn_holds_on_the_whole_of_it_where_it_is_notched() {
    holds_on_a_notched_arc::<1>();
}

#[test]
fn the_rim_of_a_cone_in_two_pieces_is_whole_from_one_notch_around_to_it() {
    // The rim has no ends before; afterwards it runs from one of the notches around to it, and its middle lies
    // opposite that notch. The gap at the tip of the flat is wider than the notches and no part of the rim.
    let scene = cone();
    let link = links(&scene.places[0])
        .find(|link| link.name == "midpoint")
        .expect("the link");
    let source = &scene.sources[0];
    for angles in [[1.0, 3.5], [2.0, 4.0], [0.5, 5.5], [2.8, 5.0]] {
        let mut linked = linked(&scene, &scene.places[0], source, link)
            .expect("it fits")
            .expect("it holds");
        let places = angles.map(|angle| on_column(scene.start, angle, 0.0));
        let before = linked.model.bench.at(&linked.sketch);
        let cut = notched(&mut linked.model, before, &places, [0.0, 2.0]);
        cut.unwrap_or_else(|e| panic!("notches at {angles:?}: {e}"));
        let entry = linked
            .model
            .bench
            .part
            .current()
            .sketch(&linked.sketch)
            .expect("solved");
        let is_free = |p: &&SketchPoint| !p.is_taken() && p.name.to_text().contains("Point");
        let middle = (entry.sketch.points().map(|(_, p)| p))
            .find(is_free)
            .expect("the point of the user");
        let there = entry
            .place()
            .point_in_space(middle.position)
            .expect("it lies on the mantle");
        let out = (there - Vec3::new(scene.start[0], scene.start[1], there.z))
            .normalized()
            .expect("off the axis");
        // A notch along the axes reaches from its angle farther to the one side than to the other, by less than its
        // half.
        let near = NOTCH / scene.start[2];
        let is_opposite = |angle: &f64| out.dist(Vec3::new(-cos(*angle), -sin(*angle), 0.0)) < near;
        assert!(
            angles.iter().any(is_opposite),
            "notches at {angles:?}: the middle lies at {there:?}"
        );
    }
}
