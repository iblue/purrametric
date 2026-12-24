//! Links in a sketch on Faces that are not planar ([`every_link`](crate::holds_through_the_steps)): the sketch lies in
//! the flat of the Faces, so an object on them has its image there, which this module computes by rolling the object
//! off onto the tangent plane at the origin of the sketch: a cylinder and the walls of a prism by their lengths along
//! the outline, a cone about its tip.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use pm_features::prelude::*;
use pm_features::{Draft, EndCondition, Feature, State, ToolOperation};
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Circle, Curve, Frame};
use pm_naming::{Name, Reference};
use pm_numerics::{Box2, Vec2, Vec3, asin, cos, sin, tan};

use crate::bench::{Bench, FOUND, Ground, edge, rectangle, vertex};
use crate::holds_through_the_steps;
use crate::scene::{Model, Place, Scene, Source, round_corner, round_sketch};
use crate::shape::{Shape, segment};

/// The height of the origin of the sketches above the Top plane, in mm.
pub const LEVEL: f64 = 4.0;

/// The heights a slot through the column lies between: its bottom, and above every column.
const SLOT: [f64; 2] = [7.0, 60.0];

/// The slot runs through the column along the x axis between these places on the y axis.
const SLOT_SIDES: [f64; 2] = [9.0, 15.0];

/// The angles about the axis of the column at which the sketches have their origin, counted from its seam: opposite the
/// seam, and so that the edge of the slot at the seam lies across an end of the main turn.
const ORIGINS: [f64; 2] = [PI, PI - 0.5];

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

/// The angles at which the plane across the y axis at `y` cuts the column: the one at the seam, and the one away from it.
fn across(n: &[f64], y: f64) -> [f64; 2] {
    let angle = asin((y - n[1]) / n[2]);
    [angle, PI - angle]
}

/// The segment of a column between two places, each an angle and a height, rolled off onto the tangent plane at the
/// origin `ORIGINS[K]`, on the turn on which its middle lies.
fn rolled<const K: usize>(n: &[f64], a: (f64, f64), b: (f64, f64)) -> Shape {
    let origin = ORIGINS[K];
    let middle = (a.0 + b.0) / 2.0 - origin;
    let turn = (middle / TAU).round() * TAU;
    let around = Vec3::new(-sin(origin), cos(origin), 0.0);
    let from = on_column(n, origin, LEVEL);
    let [a, b] =
        [a, b].map(|(angle, height)| from + around * (n[2] * (angle - origin - turn)) + Vec3::Z * (height - LEVEL));
    segment(a, b)
}

/// A column with a slot across its top, which leaves an edge at the seam of its mantle and one opposite; its numbers are
/// the two coordinates of its axis, its radius and its height.
fn slotted_column<const K: usize>() -> Scene {
    Scene {
        name: ["slotted column", "slotted column, its slot across the end of the turn"][K],
        start: &[30.0, 12.0, 8.0, 10.0],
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
                shape: |_, n| rolled::<K>(n, (0.0, 0.0), (TAU, 0.0)),
                drawn: false,
            },
            Source {
                name: "rim beside the slot",
                find: |s, n| {
                    let [near, far] = across(n, SLOT_SIDES[1]);
                    let start = vertex(s, on_column(n, near, n[3]));
                    (edge(s, on_column(n, (near + far) / 2.0, n[3])), Some(start))
                },
                shape: |_, n| {
                    let [near, far] = across(n, SLOT_SIDES[1]);
                    rolled::<K>(n, (near, n[3]), (far, n[3]))
                },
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
                    let [from, to] = [SLOT_SIDES[1], SLOT_SIDES[0]].map(|y| across(n, y)[1]);
                    rolled::<K>(n, (from, SLOT[0]), (to, SLOT[0]))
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
                shape: |_, n| {
                    let [from, to] = SLOT_SIDES.map(|y| across(n, y)[0]);
                    rolled::<K>(n, (from, SLOT[0]), (to, SLOT[0]))
                },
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
                    let angle = across(n, SLOT_SIDES[1])[1];
                    rolled::<K>(n, (angle, SLOT[0]), (angle, n[3]))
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

/// The three walls at the round corner of the block, joined smoothly: the sketch has its origin on the first, the one on
/// the right.
fn three_walls() -> Scene {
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

#[test]
fn every_link_on_a_cone_holds_while_it_changes_its_sizes() {
    holds_through_the_steps(&cone());
}

#[test]
fn every_link_on_three_walls_holds_while_they_change_their_sizes() {
    holds_through_the_steps(&three_walls());
}

#[test]
fn zz_debug() {
    let var = |name: &str| std::env::var(name).unwrap_or_default();
    let scene = match var("SCENE").as_str() {
        "0" => slotted_column::<0>(),
        "1" => slotted_column::<1>(),
        "c" => cone(),
        _ => three_walls(),
    };
    let place = &scene.places[0];
    let source = scene
        .sources
        .iter()
        .find(|s| s.name == var("SOURCE"))
        .expect("a source");
    let link = crate::links(place).find(|l| l.name == var("LINK")).expect("a link");
    let show = |linked: &crate::Linked, n: &[f64]| {
        let sketch = linked.model.bench.solved(&linked.sketch);
        let input = linked.model.bench.input(&linked.sketch);
        let frame = linked.frame();
        let image = crate::shape::Image {
            shape: (source.shape)(input, n),
            frame,
        };
        println!(
            "--- {n:?}: image {:?} .. {:?}",
            image.at(image.range().0),
            image.at(image.range().1)
        );
        for (id, entity) in sketch.entities() {
            let at: Vec<String> = entity
                .geometry
                .points()
                .iter()
                .map(|&p| {
                    let q = sketch.point(p).position;
                    format!("({:.3} {:.3})", q.x, q.y)
                })
                .collect();
            println!(
                "  {id:?} {} {} {}",
                if entity.construction { "c" } else { " " },
                entity.name.to_text().chars().take(90).collect::<String>(),
                at.join(" ")
            );
        }
        for (_, c) in sketch.constraints() {
            println!("  {:?}", c.constraint);
        }
    };
    let mut linked = crate::linked(&scene, place, source, link)
        .expect("it fits")
        .expect("it is made");
    show(&linked, scene.start);
    for step in scene.steps {
        println!("{:?}", linked.model.set(step).map_err(|e| crate::said(&e.error)));
        show(&linked, step);
    }
}
