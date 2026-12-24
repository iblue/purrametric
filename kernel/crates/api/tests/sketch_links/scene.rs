//! The parts the links are tested on: a model that some numbers define, the objects in it a sketch is linked to, and
//! the planes the sketch lies in. What an object is in space is written down from the numbers where a formula gives it,
//! else taken from the edge of the model itself.

use std::f64::consts::{FRAC_PI_2, FRAC_PI_4};

use pm_features::{BasePlane, EndCondition, EndObject, FeatureFailure, PlaneChoice, State, ToolOperation};
use pm_geometry::{Circle, Curve, CurveEval, Ellipse, Frame};
use pm_naming::{Name, Token};
use pm_numerics::{Vec2, Vec3, cos, sin};
use pm_protocol::sketch::{ConstraintSpec as C, EntitySpec, SketchOp, SplineEndsSpec};
use pm_sketch::{Constraint, SketchObject, ValueConstraint};
use pm_topology::Edge;

use crate::bench::{
    Bench, FOUND, Ground, TOP, circle, con, created, edge, face, line, plane_at, pt, rectangle, vertex,
};
use crate::shape::{Shape, plane, ring, segment};

/// An object outside a sketch that links are made to.
pub struct Source {
    pub name: &'static str,
    /// The object in the state before the sketch at the numbers of the scene, and the vertex or the point where its
    /// curve starts.
    pub find: fn(&State, &[f64]) -> (Name, Option<Name>),
    /// What it is in space at the numbers of the scene.
    pub shape: fn(&State, &[f64]) -> Shape,
    /// Whether it belongs to a sketch: what cuts the solid leaves it as it is.
    pub drawn: bool,
}

/// Where a sketch lies: in a plane, in space or on Faces.
pub struct Place {
    pub name: &'static str,
    /// Whether it is the plane of a face of the model, which can go.
    pub on_face: bool,
    /// Finds or inserts what the sketch lies in.
    pub lay: fn(&mut Model, &[f64]) -> Ground,
}

/// A part some numbers define.
pub struct Scene {
    pub name: &'static str,
    /// The numbers the links are made at.
    pub start: &'static [f64],
    /// The numbers the part then takes on, one after the other.
    pub steps: &'static [&'static [f64]],
    pub build: fn(&[f64]) -> Model,
    pub sources: Vec<Source>,
    pub places: Vec<Place>,
}

/// The part of a scene. Its numbers are, in this order, the dimensions of its first sketch, the length of its extrusion
/// if that has one, the last dimension of the sketch, if there is one after the length, and the angle of the plane that
/// turns, which a part without such a plane ignores.
#[derive(Clone)]
pub struct Model {
    pub bench: Bench,
    pub sketch: Name,
    pub dimensions: Vec<Name>,
    /// The extrusion of the first sketch, unless it runs up to an object.
    pub extrude: Option<Name>,
    /// A dimension of the sketch whose number comes after the length.
    pub last: Option<Name>,
    /// The plane that turns about the x axis with the last number, if a sketch or the extrusion has one.
    pub turning: Option<Name>,
}

impl Model {
    /// Gives the part other numbers and regenerates it.
    pub fn set(&mut self, numbers: &[f64]) -> Result<(), FeatureFailure> {
        let (sizes, rest) = numbers.split_at(self.dimensions.len());
        let dimensions: Vec<(&Name, f64)> = self.dimensions.iter().zip(sizes.iter().copied()).collect();
        self.bench.set_dimensions(&self.sketch, &dimensions);
        let mut rest = rest.iter().copied();
        if let Some(extrude) = &self.extrude {
            self.bench
                .set_length(extrude, rest.next().expect("the length of the extrusion"));
        }
        if let Some(last) = &self.last {
            let value = rest.next().expect("the last dimension");
            self.bench.set_dimensions(&self.sketch, &[(last, value)]);
        }
        if let Some(plane) = &self.turning {
            let at = self.bench.at(plane);
            let angle = rest.next().expect("the angle of the plane");
            self.bench.part.replace(at, turned_plane(plane.clone(), angle));
        }
        self.bench.update()
    }

    /// The plane that turns with the last number of the scene, inserted at `angle`.
    fn turning_plane(&mut self, angle: f64) -> PlaneChoice {
        let name = self.bench.part.new_feature_name(Token::Plane);
        self.bench.insert(turned_plane(name.clone(), angle));
        self.bench.update().expect("a plane");
        self.turning = Some(name.clone());
        self.bench.on(name)
    }
}

/// The plane through the x axis at `angle` to the Top plane.
fn turned_plane(name: Name, angle: f64) -> pm_features::Feature {
    plane_at(name, Vec3::ZERO, Vec3::new(0.0, -sin(angle), cos(angle)))
}

/// The first sketch of a part.
fn first_sketch(state: &State) -> &pm_sketch::Sketch {
    &state.sketches().next().expect("a sketch").sketch
}

/// The point of the first sketch at a place of its plane.
fn drawn_point(state: &State, at: Vec2) -> Name {
    let sketch = first_sketch(state);
    let mut points = sketch.points().filter(|(id, _)| *id != sketch.origin());
    let found = points.find(|(_, p)| (p.position.xy() - at).length() < FOUND);
    found.expect("a point").1.name.clone()
}

/// The `k`-th entity of the first sketch, and the point where it starts.
fn drawn_entity(state: &State, k: usize) -> (Name, Option<Name>) {
    let sketch = first_sketch(state);
    let (id, entity) = sketch.entities().nth(k).expect("an entity");
    (entity.name.clone(), sketch.named_geometry(id).ends().map(|(a, _)| a))
}

/// The edge of the model that is no line and no conic, closed or not, whose middle lies highest: its name, the vertex
/// where it starts and its curve as the model has it.
fn free_edge(state: &State, closed: bool) -> (Name, Option<Name>, Shape) {
    let world = state.world();
    let edges = world.edges();
    let is_free = |e: &Edge| !matches!(e.curve(), Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_));
    let height = |e: &Edge| e.curve().eval((e.t0() + e.t1()) / 2.0).z;
    let found = edges.iter().map(|(_, e)| e);
    let found = found.filter(|e| is_free(e) && (e.start() == e.end()) == closed);
    let edge = found.max_by(|a, b| height(a).total_cmp(&height(b)));
    let edge = edge.expect("an edge without a closed form");
    let start = edge.start().map(|v| world.vertex(v).name().expect("named").clone());
    let shape = Shape::Curve(edge.curve().clone(), edge.t0(), edge.t1());
    (edge.name().expect("named").clone(), start, shape)
}

const FRONT: Place = Place {
    name: "Front",
    on_face: false,
    lay: |_, _| Ground::Plane(PlaneChoice::Base(BasePlane::Front)),
};

const ON_TOP: Place = Place {
    name: "Top",
    on_face: false,
    lay: |_, _| Ground::Plane(TOP),
};

/// A plane at an angle to every edge and every face of the scenes.
const TILTED: Place = Place {
    name: "tilted",
    on_face: false,
    lay: |m, _| Ground::Plane(m.bench.plane(Vec3::new(3.0, 2.0, 1.0), Vec3::new(0.3, 0.5, 0.8)).1),
};

/// Space: a 3D sketch.
pub const SPACE: Place = Place {
    name: "space",
    on_face: false,
    lay: |_, _| Ground::Space,
};

/// The end face of the extrusion.
const END_FACE: Place = Place {
    name: "the end face",
    on_face: true,
    lay: |m, _| Ground::Plane(m.bench.face_plane(Token::End, 0)),
};

/// A block with a corner in the origin; its numbers are its width along x, its depth along y, its height and the angle
/// of the plane that turns.
pub fn block() -> Scene {
    /// The corner of the block at the shares `x`, `y`, `z` of its sizes.
    fn corner(n: &[f64], x: f64, y: f64, z: f64) -> Vec3 {
        Vec3::new(n[0] * x, n[1] * y, n[2] * z)
    }
    Scene {
        name: "block",
        start: &[40.0, 20.0, 10.0, 0.0],
        steps: &[
            &[41.0, 20.0, 10.0, 0.0],
            &[40.0, 21.5, 12.0, 0.0],
            &[90.0, 60.0, 30.0, 0.0],
            &[12.0, 9.0, 3.0, 0.0],
            &[40.0, 20.0, 80.0, 0.0],
            // Seen at an angle, then the edges along y end on.
            &[40.0, 20.0, 10.0, 0.7],
            &[40.0, 20.0, 10.0, FRAC_PI_2],
        ],
        build: |n| {
            let mut bench = Bench::new();
            let sketch = bench.sketch_on(TOP);
            let made = bench.edited(&sketch, &rectangle(Vec2::ZERO, Vec2::new(n[0], n[1])));
            let extrude = bench.extrude(&sketch, EndCondition::Blind(n[2]), ToolOperation::NewBody);
            bench.update().expect("a block");
            let dimensions = made[made.len() - 2..].iter().map(|names| names[0].clone()).collect();
            Model {
                bench,
                sketch,
                dimensions,
                extrude: Some(extrude),
                turning: None,
                last: None,
            }
        },
        sources: vec![
            Source {
                name: "vertex on top",
                find: |s, n| (vertex(s, corner(n, 1.0, 1.0, 1.0)), None),
                shape: |_, n| Shape::Point(corner(n, 1.0, 1.0, 1.0)),
                drawn: false,
            },
            Source {
                name: "vertex below",
                find: |s, n| (vertex(s, corner(n, 1.0, 0.0, 0.0)), None),
                shape: |_, n| Shape::Point(corner(n, 1.0, 0.0, 0.0)),
                drawn: false,
            },
            Source {
                name: "edge along x on top",
                find: |s, n| {
                    let start = vertex(s, corner(n, 0.0, 1.0, 1.0));
                    (edge(s, corner(n, 0.5, 1.0, 1.0)), Some(start))
                },
                shape: |_, n| segment(corner(n, 0.0, 1.0, 1.0), corner(n, 1.0, 1.0, 1.0)),
                drawn: false,
            },
            Source {
                name: "edge along y below",
                find: |s, n| {
                    let start = vertex(s, corner(n, 1.0, 0.0, 0.0));
                    (edge(s, corner(n, 1.0, 0.5, 0.0)), Some(start))
                },
                shape: |_, n| segment(corner(n, 1.0, 0.0, 0.0), corner(n, 1.0, 1.0, 0.0)),
                drawn: false,
            },
            Source {
                name: "upright edge",
                find: |s, n| {
                    let start = vertex(s, corner(n, 1.0, 1.0, 0.0));
                    (edge(s, corner(n, 1.0, 1.0, 0.5)), Some(start))
                },
                shape: |_, n| segment(corner(n, 1.0, 1.0, 0.0), corner(n, 1.0, 1.0, 1.0)),
                drawn: false,
            },
            Source {
                name: "end face",
                find: |s, _| (face(s, Token::End, 0), None),
                shape: |_, n| plane(corner(n, 0.5, 0.5, 1.0), Vec3::Z),
                drawn: false,
            },
            Source {
                name: "side face",
                find: |s, _| (face(s, Token::Side, 1), None),
                shape: |_, n| plane(corner(n, 1.0, 0.5, 0.5), Vec3::X),
                drawn: false,
            },
            Source {
                name: "point of a sketch",
                find: |s, n| (drawn_point(s, Vec2::new(n[0], n[1])), None),
                shape: |_, n| Shape::Point(corner(n, 1.0, 1.0, 0.0)),
                drawn: true,
            },
            Source {
                name: "line of a sketch",
                find: |s, _| drawn_entity(s, 1),
                shape: |_, n| segment(corner(n, 1.0, 0.0, 0.0), corner(n, 1.0, 1.0, 0.0)),
                drawn: true,
            },
        ],
        places: vec![
            ON_TOP,
            FRONT,
            Place {
                name: "Right",
                on_face: false,
                lay: |_, _| Ground::Plane(PlaneChoice::Base(BasePlane::Right)),
            },
            Place {
                name: "across the block",
                on_face: false,
                lay: |m, _| Ground::Plane(m.bench.plane(Vec3::Y * 5.0, -Vec3::Y).1),
            },
            TILTED,
            END_FACE,
            Place {
                name: "turning",
                on_face: false,
                lay: |m, n| Ground::Plane(m.turning_plane(n[3])),
            },
            Place {
                name: "a side face",
                on_face: true,
                lay: |m, _| Ground::Plane(m.bench.face_plane(Token::Side, 1)),
            },
            SPACE,
        ],
    }
}

/// A cylinder upright on the Top plane; its numbers are the two coordinates of its axis, its radius, its height and the
/// angle of the plane that turns.
pub fn cylinder() -> Scene {
    fn center(n: &[f64], height: f64) -> Vec3 {
        Vec3::new(n[0], n[1], height)
    }
    Scene {
        name: "cylinder",
        start: &[30.0, 12.0, 8.0, 10.0, 0.0],
        steps: &[
            &[31.0, 12.5, 8.2, 10.0, 0.0],
            // Small and far away; then the plane across it only touches it, passes it, and is far inside it.
            &[50.0, 14.0, 3.0, 25.0, 0.0],
            &[30.0, 5.0, 8.0, 10.0, 0.0],
            &[30.0, 2.0, 8.0, 10.0, 0.0],
            &[30.0, 12.0, 25.0, 10.0, 0.0],
            // Seen at an angle, edge on, and nearly from above.
            &[30.0, 12.0, 8.0, 10.0, 0.6],
            &[30.0, 12.0, 8.0, 10.0, FRAC_PI_2],
            &[30.0, 12.0, 8.0, 10.0, 0.01],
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
            model
        },
        sources: vec![
            Source {
                name: "rim on top",
                find: |s, n| (edge(s, center(n, n[3]) + Vec3::Y * n[2]), None),
                shape: |_, n| ring(center(n, n[3]), Vec3::Z, n[2]),
                drawn: false,
            },
            Source {
                name: "rim below",
                find: |s, n| (edge(s, center(n, 0.0) + Vec3::Y * n[2]), None),
                shape: |_, n| ring(center(n, 0.0), Vec3::Z, n[2]),
                drawn: false,
            },
            Source {
                name: "circle of a sketch",
                find: |s, _| drawn_entity(s, 0),
                shape: |_, n| ring(center(n, 0.0), Vec3::Z, n[2]),
                drawn: true,
            },
            Source {
                name: "centre in a sketch",
                find: |s, n| (drawn_point(s, center(n, 0.0).xy()), None),
                shape: |_, n| Shape::Point(center(n, 0.0)),
                drawn: true,
            },
        ],
        places: vec![
            ON_TOP,
            FRONT,
            Place {
                name: "across it",
                on_face: false,
                lay: |m, _| Ground::Plane(m.bench.plane(Vec3::Y * 13.0, -Vec3::Y).1),
            },
            TILTED,
            Place {
                name: "turning",
                on_face: false,
                lay: |m, n| Ground::Plane(m.turning_plane(n[4])),
            },
            END_FACE,
            SPACE,
        ],
    }
}

/// A column up to a plane that turns: its rim there is an ellipse, which seen from above is a circle. Its numbers are
/// the two coordinates of its axis, its radius and the angle of the plane.
pub fn cut_column() -> Scene {
    /// The ellipse in which the plane that turns cuts the column.
    fn rim(n: &[f64]) -> Shape {
        let (r, angle) = (n[2], n[3]);
        let (s, c) = (sin(angle), cos(angle));
        let center = Vec3::new(n[0], n[1], n[1] * s / c);
        let normal = Vec3::new(0.0, -s, c);
        // The long axis runs up the plane.
        let frame = Frame::new(center, normal, Vec3::new(0.0, c, s)).expect("a frame");
        Shape::Curve(
            Curve::Ellipse(Ellipse::new(frame, r / c, r)),
            0.0,
            std::f64::consts::TAU,
        )
    }
    Scene {
        name: "cut column",
        start: &[30.0, 22.0, 8.0, 0.5],
        steps: &[
            &[31.0, 23.0, 8.2, 0.5],
            &[30.0, 22.0, 8.0, 1.1],
            &[45.0, 30.0, 3.0, 0.3],
            &[30.0, 22.0, 8.0, FRAC_PI_4],
        ],
        build: |n| {
            let (mut bench, sketch, dimensions) = round_sketch(n);
            let name = bench.part.new_feature_name(Token::Plane);
            bench.insert(turned_plane(name.clone(), n[3]));
            bench.update().expect("a plane");
            let end = EndCondition::UpTo {
                object: EndObject::Face(bench.on(name.clone())),
                offset: 0.0,
            };
            bench.extrude(&sketch, end, ToolOperation::NewBody);
            bench.update().expect("a column");
            Model {
                bench,
                sketch,
                dimensions,
                extrude: None,
                turning: Some(name),
                last: None,
            }
        },
        sources: vec![Source {
            name: "slanted rim",
            find: |s, n| {
                let Shape::Curve(curve, a, _) = rim(n) else {
                    panic!("a curve")
                };
                (edge(s, curve.eval(a)), None)
            },
            shape: |_, n| rim(n),
            drawn: false,
        }],
        places: vec![ON_TOP, FRONT, TILTED, SPACE],
    }
}

/// The circle of the round scenes on the Top plane with its centre and its radius dimensioned, and these dimensions.
pub fn round_sketch(n: &[f64]) -> (Bench, Name, Vec<Name>) {
    let mut bench = Bench::new();
    let sketch = bench.sketch_on(TOP);
    let solved = bench.solved(&sketch);
    let origin = solved.point(solved.origin()).name.clone();
    let (o, center) = (bench.n(&origin), Vec2::new(n[0], n[1]));
    let ops = [
        pt(center),
        circle(created(0), center + Vec2::X * n[2]),
        con(C::HorizontalDistance {
            a: o,
            b: created(0),
            value: n[0],
        }),
        con(C::VerticalDistance {
            a: o,
            b: created(0),
            value: n[1],
        }),
        con(C::Radius {
            circle: created(1),
            value: n[2],
        }),
    ];
    let made = bench.edited(&sketch, &ops);
    let dimensions = made[2..].iter().map(|names| names[0].clone()).collect();
    (bench, sketch, dimensions)
}

/// A block with a round upright corner, on a sketch with an arc there; its numbers are its width, its depth, its height
/// and the radius.
pub fn round_corner() -> Scene {
    /// The quarter of a circle at the corner, at a height.
    fn corner(n: &[f64], height: f64) -> Shape {
        let frame = Frame::new(Vec3::new(n[0] - n[3], n[1] - n[3], height), Vec3::Z, Vec3::X).expect("a frame");
        Shape::Curve(Curve::Circle(Circle::new(frame, n[3])), 0.0, FRAC_PI_2)
    }
    /// The middle of the quarter and the place where it starts.
    fn middle_and_start(n: &[f64], height: f64) -> [Vec3; 2] {
        let Shape::Curve(curve, a, b) = corner(n, height) else {
            panic!("a curve")
        };
        [curve.eval((a + b) / 2.0), curve.eval(a)]
    }
    Scene {
        name: "round corner",
        start: &[40.0, 20.0, 10.0, 6.0],
        steps: &[
            &[41.0, 20.0, 10.0, 6.5],
            &[40.0, 21.0, 12.0, 2.0],
            &[90.0, 60.0, 30.0, 25.0],
            &[20.0, 12.0, 40.0, 6.0],
        ],
        build: |n| {
            let mut bench = Bench::new();
            let sketch = bench.sketch_on(TOP);
            let mut ops = rectangle(Vec2::ZERO, Vec2::new(n[0], n[1]));
            ops.push(SketchOp::Fillet {
                corner: created(2),
                radius: n[3],
            });
            let made = bench.edited(&sketch, &ops);
            let solved = bench.solved(&sketch);
            let is_radius = |name: &&Name| match solved.object(name) {
                Ok(SketchObject::Constraint(c)) => {
                    matches!(
                        solved.constraint(c).constraint,
                        Constraint::Value(ValueConstraint::Radius { .. })
                    )
                }
                _ => false,
            };
            let radius = made[made.len() - 1].iter().find(is_radius).expect("a radius").clone();
            let sizes = made[made.len() - 3..made.len() - 1]
                .iter()
                .map(|names| names[0].clone());
            let dimensions: Vec<Name> = sizes.collect();
            let extrude = bench.extrude(&sketch, EndCondition::Blind(n[2]), ToolOperation::NewBody);
            bench.update().expect("a block");
            Model {
                bench,
                sketch,
                dimensions,
                extrude: Some(extrude),
                turning: None,
                last: Some(radius),
            }
        },
        sources: vec![
            Source {
                name: "arc edge on top",
                find: |s, n| {
                    let [middle, start] = middle_and_start(n, n[2]);
                    (edge(s, middle), Some(vertex(s, start)))
                },
                shape: |_, n| corner(n, n[2]),
                drawn: false,
            },
            Source {
                name: "arc of a sketch",
                find: |s, n| {
                    let sketch = first_sketch(s);
                    let is_arc = |e: &pm_sketch::Entity| e.geometry.token() == Token::Arc;
                    let (_, arc) = sketch.entities().find(|(_, e)| is_arc(e)).expect("an arc");
                    let [_, start] = middle_and_start(n, 0.0);
                    (arc.name.clone(), Some(drawn_point(s, start.xy())))
                },
                shape: |_, n| corner(n, 0.0),
                drawn: true,
            },
        ],
        places: vec![ON_TOP, FRONT, TILTED, END_FACE, SPACE],
    }
}

/// Where the middle point of the spline of the curved block lies along x.
pub const MIDDLE: f64 = 17.0;

/// The axis of the hole of the curved block meets its front here.
const HOLE: Vec3 = Vec3 {
    x: 13.0,
    y: 0.0,
    z: 14.0,
};

/// The radius of the hole of the curved block.
const HOLE_RADIUS: f64 = 5.0;

/// A block whose back is a spline, with a round hole from the front through it: an edge that is a B-spline, and one
/// with no closed form where the hole leaves the back. Its numbers are its width, the depth at its sides, the depth at
/// the middle point of the spline and its height.
pub fn curved_block() -> Scene {
    Scene {
        name: "curved block",
        start: &[40.0, 20.0, 27.0, 30.0],
        steps: &[
            &[41.0, 20.0, 27.5, 30.0],
            &[40.0, 20.0, 12.0, 30.0],
            &[70.0, 35.0, 50.0, 45.0],
            &[40.0, 20.0, 21.0, 26.0],
        ],
        build: |n| {
            let mut bench = Bench::new();
            let sketch = bench.sketch_on(TOP);
            let solved = bench.solved(&sketch);
            let origin = solved.point(solved.origin()).name.clone();
            let o = bench.n(&origin);
            let spline = EntitySpec::InterpolatingSpline {
                points: vec![created(1), created(2), created(3)],
                ends: SplineEndsSpec::Open { start: None, end: None },
                nodes: None,
            };
            let across = |b, value| con(C::HorizontalDistance { a: o, b, value });
            let deep = |b, value| con(C::VerticalDistance { a: o, b, value });
            let ops = [
                pt(Vec2::new(n[0], 0.0)),
                pt(Vec2::new(n[0], n[1])),
                pt(Vec2::new(MIDDLE, n[2])),
                pt(Vec2::new(0.0, n[1])),
                line(o, created(0)),
                line(created(0), created(1)),
                SketchOp::AddEntity {
                    geometry: spline,
                    construction: false,
                },
                line(created(3), o),
                con(C::HorizontalLine { line: created(4) }),
                con(C::VerticalLine { line: created(5) }),
                con(C::VerticalLine { line: created(7) }),
                con(C::HorizontalPoints {
                    a: created(1),
                    b: created(3),
                }),
                across(created(2), MIDDLE),
                across(created(0), n[0]),
                deep(created(1), n[1]),
                deep(created(2), n[2]),
            ];
            let made = bench.edited(&sketch, &ops);
            let dimensions = made[made.len() - 3..].iter().map(|names| names[0].clone()).collect();
            let extrude = bench.extrude(&sketch, EndCondition::Blind(n[3]), ToolOperation::NewBody);
            bench.update().expect("a block");
            let front = bench.plane(Vec3::ZERO, Vec3::Y).1;
            let hole = bench.sketch_on(front);
            let axis = bench.solved(&hole).frame().local(HOLE).xy();
            bench.edited(&hole, &[pt(axis), circle(created(0), axis + Vec2::X * HOLE_RADIUS)]);
            let body = bench.body();
            bench.extrude(&hole, EndCondition::ThroughAll, ToolOperation::Remove(vec![body]));
            bench.update().expect("a hole");
            Model {
                bench,
                sketch,
                dimensions,
                extrude: Some(extrude),
                turning: None,
                last: None,
            }
        },
        sources: vec![
            Source {
                name: "spline edge on top",
                find: |s, _| {
                    let (name, start, _) = free_edge(s, false);
                    (name, start)
                },
                shape: |s, _| free_edge(s, false).2,
                drawn: false,
            },
            Source {
                name: "edge of the hole in the curved back",
                find: |s, _| {
                    let (name, start, _) = free_edge(s, true);
                    (name, start)
                },
                shape: |s, _| free_edge(s, true).2,
                drawn: false,
            },
            Source {
                name: "upright edge at the spline",
                find: |s, n| {
                    let start = vertex(s, Vec3::new(n[0], n[1], 0.0));
                    (edge(s, Vec3::new(n[0], n[1], n[3] / 2.0)), Some(start))
                },
                shape: |_, n| segment(Vec3::new(n[0], n[1], 0.0), Vec3::new(n[0], n[1], n[3])),
                drawn: false,
            },
        ],
        places: vec![ON_TOP, FRONT, TILTED, SPACE],
    }
}
