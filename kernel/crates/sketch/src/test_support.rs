//! Helpers for the tests: sketches built directly (without solving) and through batches of edits.

use std::sync::Arc;

use pm_font::test_support::SampleFonts;
use pm_geometric_algorithms::Turns;
use pm_geometry::{CarriedParameters, CubicEnds, Frame, PlaneMetric};
use pm_naming::{EntityKind, Locator, Name, Reference, Token};
use pm_numerics::{Box3, Motion2, Vec2, Vec3, Vector, sqrt};

use crate::id::SketchObject;

use crate::constraint::{Constraint, GeometricConstraint, ValueConstraint};
use crate::derivation::{DerivationKind, Derived, DerivedKey};
use crate::edit::{SketchEdit, SketchRef};
use crate::entity::{
    ArcEntity, CircleEntity, ConicEntity, ControlPointSplineEntity, EllipseEntity, EllipticalArcEntity, EntityGeometry,
    InterpolatingSplineEntity, LineEntity, PointEntity,
};
use crate::id::{ConstraintId, EntityId, SketchPointId};
use crate::place::{FacesLaidFlat, PointPlace, SurfacePlace};
use crate::sketch::Sketch;
use crate::system::System;
use crate::text::{TextContent, TextEntity};

/// A state without objects: names relate by their structure and the keys of their links alone.
pub(crate) struct Nowhere;

impl Locator for Nowhere {
    fn bounding_box(&self, _: &Name, _: &Name) -> Option<Box3> {
        None
    }
}

/// The ground plane z = 0 of the world.
pub(crate) fn ground() -> Frame {
    Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")
}

/// Sketch 1.
pub(crate) fn sketch_name() -> Name {
    Name::numbered(None, Token::Sketch, 1)
}

/// An empty Sketch 1 on the ground plane.
pub(crate) fn empty() -> Sketch {
    Sketch::new(sketch_name(), ground())
}

/// A point at (x, y), without solving.
pub(crate) fn point(s: &mut Sketch, x: f64, y: f64) -> SketchPointId {
    s.insert_point(Vec3::new(x, y, 0.0)).0
}

/// An entity, without solving.
pub(crate) fn entity(s: &mut Sketch, geometry: EntityGeometry<SketchPointId>) -> EntityId {
    let name = s.new_entity_name(geometry.token());
    s.insert_entity(name, geometry, false)
}

/// A line, without solving.
pub(crate) fn line(s: &mut Sketch, start: SketchPointId, end: SketchPointId) -> EntityId {
    entity(s, EntityGeometry::Line(LineEntity { start, end }))
}

/// A circle, without solving.
pub(crate) fn circle(s: &mut Sketch, center: SketchPointId, radius: f64) -> EntityId {
    entity(s, EntityGeometry::Circle(CircleEntity { center, radius }))
}

/// An arc, without solving.
pub(crate) fn arc(
    s: &mut Sketch,
    center: SketchPointId,
    start: SketchPointId,
    mid: SketchPointId,
    end: SketchPointId,
) -> EntityId {
    entity(
        s,
        EntityGeometry::Arc(ArcEntity {
            center,
            start,
            mid,
            end,
        }),
    )
}

/// A constraint, without checking or solving.
pub(crate) fn constrain(s: &mut Sketch, c: Constraint<SketchPointId, EntityId>) -> ConstraintId {
    s.insert_constraint(c).0
}

/// Holds the point where it is.
pub(crate) fn fix(s: &mut Sketch, p: SketchPointId) {
    constrain(s, Constraint::Geometric(GeometricConstraint::Fix { point: p }));
}

/// The entities among `names`.
pub(crate) fn entities(s: &Sketch, names: &[Name]) -> Vec<EntityId> {
    names.iter().filter_map(|n| s.entity_id(n).ok()).collect()
}

/// Every kind of entity its points define, right of the line x = 0 and nowhere near it.
pub(crate) fn of_every_kind(s: &mut Sketch) -> Vec<(&'static str, EntityId)> {
    let mut made = Vec::new();
    let p = point(s, 30.0, -30.0);
    made.push(("point", entity(s, EntityGeometry::Point(PointEntity { point: p }))));
    let (a, b) = (point(s, 5.0, 1.0), point(s, 25.0, 8.0));
    made.push(("line", line(s, a, b)));
    let c = point(s, 20.0, 30.0);
    made.push(("circle", circle(s, c, 6.0)));
    let half = 5.0 * sqrt(0.5);
    let on_arc = [(40.0, 0.0), (45.0, 0.0), (40.0 + half, half), (40.0, 5.0)];
    let [c, s0, m, e] = on_arc.map(|(x, y)| point(s, x, y));
    made.push(("arc", arc(s, c, s0, m, e)));
    let [center, major, minor] = [(50.0, 30.0), (58.0, 36.0), (47.0, 34.0)].map(|(x, y)| point(s, x, y));
    let ellipse = EllipseEntity { center, major, minor };
    made.push(("ellipse", entity(s, EntityGeometry::Ellipse(ellipse))));
    let on_ellipse = [
        (30.0, -10.0),
        (40.0, -10.0),
        (30.0, -5.0),
        (40.0, -10.0),
        (37.0, -6.429),
        (30.0, -5.0),
    ];
    let [center, major, minor, start, mid, end] = on_ellipse.map(|(x, y)| point(s, x, y));
    let elliptical = EllipticalArcEntity {
        center,
        major,
        minor,
        start,
        mid,
        end,
    };
    made.push((
        "arc of an ellipse",
        entity(s, EntityGeometry::EllipticalArc(elliptical)),
    ));
    // The middle of its chord at (60, -15), 0.4 of the way from there to the apex.
    let [start, end, apex, shoulder] =
        [(50.0, -20.0), (70.0, -10.0), (55.0, 5.0), (58.0, -7.0)].map(|(x, y)| point(s, x, y));
    let conic = ConicEntity {
        start,
        end,
        apex,
        shoulder,
    };
    let conic = entity(s, EntityGeometry::Conic(conic));
    s.add_legs(conic);
    made.push(("conic", conic));
    let points = [(5.0, 40.0), (12.0, 48.0), (20.0, 41.0), (26.0, 47.0)].map(|(x, y)| point(s, x, y));
    let handle = point(s, 7.0, 45.0);
    let through = InterpolatingSplineEntity {
        points: points.to_vec(),
        ends: CubicEnds::Open([Some(handle), None]),
        nodes: Some(vec![0.0, 0.3, 0.8, 1.0]),
    };
    let through = entity(s, EntityGeometry::InterpolatingSpline(through));
    s.add_legs(through);
    made.push(("spline through points", through));
    let control = [(5.0, -40.0), (10.0, -52.0), (22.0, -50.0), (30.0, -38.0), (15.0, -35.0)];
    let control = ControlPointSplineEntity {
        points: control.map(|(x, y)| point(s, x, y)).to_vec(),
        degree: 3,
        closed: true,
        knots: Some(vec![0.0, 0.15, 0.4, 0.6, 0.85, 1.0]),
    };
    let control = entity(s, EntityGeometry::ControlPointSpline(control));
    s.add_legs(control);
    made.push(("spline by control points", control));
    made
}

/// The name of an object of the model.
pub(crate) fn model(number: u32) -> Name {
    Name::numbered(Some(Name::numbered(None, Token::Sketch, 9)), Token::Line, number)
}

/// What the projection of straight edges of the model from and to these places yields: a line each, on its two ends.
pub(crate) fn projected(lines: &[(u32, Vec3, Vec3)]) -> Derived {
    let mut derived = Derived::default();
    for &(number, from, to) in lines {
        let ends = [(Token::Start, from), (Token::End, to)]
            .map(|(role, at)| derived.point(DerivedKey::new(role, vec![model(number)]), at));
        let [start, end] = ends;
        derived.entity(
            DerivedKey::new(Token::Projected, vec![model(number)]),
            EntityGeometry::Line(LineEntity { start, end }),
        );
    }
    derived
}

/// A sketch with the straight edges of the model taken in by one derivation; the lines by their numbers from 1 on.
pub(crate) fn with_model(lines: &[(u32, Vec3, Vec3)]) -> (Sketch, Vec<EntityId>) {
    let (s, names) = empty()
        .edit(&[SketchEdit::AddDerivation {
            kind: DerivationKind::Convert,
            sources: lines
                .iter()
                .map(|&(n, ..)| Reference::restore(EntityKind::Edge, model(n)))
                .collect(),
            construction: false,
            derived: projected(lines),
        }])
        .expect("the edges are taken in");
    let taken = entities(&s, &names[0]);
    (s, taken)
}

/// A reference to the `index`-th object edit `edit` of the batch creates.
pub(crate) fn created(edit: usize, index: usize) -> SketchRef {
    SketchRef::Created { edit, index }
}

/// A reference by name.
pub(crate) fn named(name: &Name) -> SketchRef {
    SketchRef::Name(name.clone())
}

/// The edits of an axis-parallel rectangle from (x0, y0) to (x1, y1) as the rectangle tool makes it: four points
/// (edits 0–3, counterclockwise from the lower left), four lines (edits 4–7: bottom, right, top, left), two
/// horizontal and two vertical constraints (edits 8–11).
pub(crate) fn rectangle(x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<SketchEdit> {
    let corners = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)];
    let mut edits: Vec<SketchEdit> = corners
        .iter()
        .map(|&(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        })
        .collect();
    for i in 0..4 {
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(i, 0),
                end: created((i + 1) % 4, 0),
            }),
            construction: false,
        });
    }
    for (line, horizontal) in [(4, true), (5, false), (6, true), (7, false)] {
        let line = created(line, 0);
        let constraint = if horizontal {
            GeometricConstraint::HorizontalLine { line }
        } else {
            GeometricConstraint::VerticalLine { line }
        };
        edits.push(SketchEdit::AddConstraint {
            constraint: Constraint::Geometric(constraint),
        });
    }
    edits
}

/// A sketch with a rectangle ([`rectangle`]) from the first to the second corner of each of `corners`, (x0, y0, x1, y1),
/// which nothing relates to another.
pub(crate) fn rectangles(corners: &[(f64, f64, f64, f64)]) -> Sketch {
    let drawn = |s: Sketch, &(x0, y0, x1, y1): &(f64, f64, f64, f64)| {
        s.edit(&rectangle(x0, y0, x1, y1)).expect("a rectangle").0
    };
    corners.iter().fold(empty(), drawn)
}

/// The edits of a circle around (x, y): its centre (edit 0) and the circle (edit 1), offset by `first`, the index of
/// the first of these edits in the batch.
pub(crate) fn circle_edits(first: usize, x: f64, y: f64, radius: f64) -> Vec<SketchEdit> {
    vec![
        SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Circle(CircleEntity {
                center: created(first, 0),
                radius,
            }),
            construction: false,
        },
    ]
}

/// The edits of a line from (x0, y0) to (x1, y1): two points and the line, offset by `first`.
pub(crate) fn line_edits(first: usize, x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<SketchEdit> {
    vec![
        SketchEdit::AddPoint {
            position: Vec3::new(x0, y0, 0.0),
        },
        SketchEdit::AddPoint {
            position: Vec3::new(x1, y1, 0.0),
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(first, 0),
                end: created(first + 1, 0),
            }),
            construction: false,
        },
    ]
}

/// The edits of a spline through `points` with the ends `ends` (handles the caller made): a point per fit point, then
/// the spline, offset by `first`.
pub(crate) fn spline_edits(first: usize, points: &[(f64, f64)], ends: CubicEnds<SketchRef>) -> Vec<SketchEdit> {
    let mut edits: Vec<SketchEdit> = points
        .iter()
        .map(|&(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        })
        .collect();
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
            points: (0..points.len()).map(|i| created(first + i, 0)).collect(),
            ends,
            nodes: None,
        }),
        construction: false,
    });
    edits
}

/// The content of `text` in the sample font of the font crate: `A` a square of 500 × 700 units (of 1000 per em), `O` a
/// round outline of quadratic pieces, `Ä` the square and a small square above it, a space.
pub(crate) fn sample_text(text: &str) -> Arc<TextContent> {
    Arc::new(TextContent::set(text, "Sample.ttf", &SampleFonts).expect("the sample font sets the text"))
}

/// The edits of a text `text` in the sample font from `origin` with the height `height` upright: its two points, then
/// the text, offset by `first`. A height of 7.2 gives an em of 10.
pub(crate) fn text_edits(first: usize, origin: (f64, f64), height: f64, text: &str) -> Vec<SketchEdit> {
    vec![
        SketchEdit::AddPoint {
            position: Vec3::new(origin.0, origin.1, 0.0),
        },
        SketchEdit::AddPoint {
            position: Vec3::new(origin.0, origin.1 + height, 0.0),
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Text(TextEntity {
                origin: created(first, 0),
                top: created(first + 1, 0),
                content: sample_text(text),
            }),
            construction: false,
        },
    ]
}

/// A dimension edit.
pub(crate) fn dimension(constraint: ValueConstraint<SketchRef, SketchRef>) -> SketchEdit {
    SketchEdit::AddConstraint {
        constraint: Constraint::Value(constraint),
    }
}

/// A geometric constraint edit.
pub(crate) fn condition(constraint: GeometricConstraint<SketchRef, SketchRef>) -> SketchEdit {
    SketchEdit::AddConstraint {
        constraint: Constraint::Geometric(constraint),
    }
}

/// How exactly a solved sketch meets its dimensions in these tests: the solver stops below the constraint target in
/// every residual, which leaves the positions a few times that apart from the exact solution.
pub(crate) const SOLVED: f64 = 1e-7;

/// Applies a batch to an empty sketch.
pub(crate) fn build(edits: &[SketchEdit]) -> (Sketch, Vec<Vec<Name>>) {
    empty().edit(edits).expect("the batch applies and solves")
}

pub(crate) fn position(s: &Sketch, name: &Name) -> Vec3 {
    let Ok(SketchObject::Point(p)) = s.object(name) else {
        panic!("{} is a point", name.to_text());
    };
    s.point(p).position
}

pub(crate) fn entity_id(s: &Sketch, name: &Name) -> EntityId {
    let Ok(SketchObject::Entity(e)) = s.object(name) else {
        panic!("{} is an entity", name.to_text());
    };
    e
}

/// A rectangle from (0, 0) to (10, 5) with its lower left corner fixed and width 20, height 8.
pub(crate) fn dimensioned_rectangle() -> Vec<SketchEdit> {
    let mut edits = rectangle(0.0, 0.0, 10.0, 5.0);
    edits.push(condition(GeometricConstraint::Fix { point: created(0, 0) }));
    edits.push(dimension(ValueConstraint::HorizontalDistance {
        a: created(0, 0),
        b: created(1, 0),
        value: 20.0,
    }));
    edits.push(dimension(ValueConstraint::VerticalDistance {
        a: created(0, 0),
        b: created(3, 0),
        value: 8.0,
    }));
    edits
}

/// A rectangle with a dimensioned width and a vertical line across it.
pub(crate) fn halved_rectangle() -> (Sketch, Vec<Vec<Name>>) {
    let mut edits = rectangle(0.0, 0.0, 10.0, 6.0);
    edits.extend(line_edits(12, 5.0, -1.0, 5.0, 7.0));
    edits.push(dimension(ValueConstraint::HorizontalDistance {
        a: created(0, 0),
        b: created(1, 0),
        value: 10.0,
    }));
    build(&edits)
}

/// The step of the central difference quotients and how closely they match the rows: the error of the quotient is
/// of the order of the step squared times the third derivative, far below the bound for curves of radii near 1.
const STEP: f64 = 1e-6;

/// How closely a row of the Jacobian matches its difference quotient, relative to 1 plus the quotient.
const QUOTIENT_ERROR: f64 = 1e-6;

/// Checks every row of the system of `s` against central difference quotients at its start.
pub(crate) fn assert_rows_match_quotients(s: &Sketch) {
    let system = System::new(s);
    let x = system.start();
    let (_, j) = system.evaluate(&x);
    for k in 0..system.unknowns() {
        let shifted = |d: f64| {
            let mut y = x.clone();
            y[k] += d;
            system.evaluate(&y).0
        };
        let (plus, minus): (Vector, Vector) = (shifted(STEP), shifted(-STEP));
        for row in 0..system.rows() {
            let numeric = (plus[row] - minus[row]) / (2.0 * STEP);
            assert!(
                (j[(row, k)] - numeric).abs() <= QUOTIENT_ERROR * (1.0 + numeric.abs()),
                "row {row}, unknown {k}: {} against {numeric}",
                j[(row, k)]
            );
        }
    }
}

/// The mantle of a cylinder of radius `radius` as a Surface Sketch sees it, unrolled: (u, v) the angle and the height,
/// the main turn the angles in (−π, π], laid out as (radius · u, v), the turns side by side (R the translation by
/// 2π · radius along x). With `moved`, every carried place comes out `moved` turns on, as where the seam of the new
/// Faces lies elsewhere.
#[derive(Debug)]
pub(crate) struct Mantle {
    pub(crate) radius: f64,
    pub(crate) moved: i32,
}

impl Mantle {
    /// The mantle of radius `radius`.
    pub(crate) fn of(radius: f64) -> Arc<Mantle> {
        Arc::new(Mantle { radius, moved: 0 })
    }

    /// The width of a turn.
    pub(crate) fn width(&self) -> f64 {
        std::f64::consts::TAU * self.radius
    }
}

impl FacesLaidFlat for Mantle {
    fn turns(&self) -> Turns {
        Turns::Beside(Motion2::translation(Vec2::new(self.width(), 0.0)))
    }

    fn place_of(&self, p: Vec2) -> Option<PointPlace> {
        let turn = (p.x / self.width()).round();
        let u = (p.x - turn * self.width()) / self.radius;
        Some(PointPlace {
            place: SurfacePlace {
                face: 0,
                parameters: CarriedParameters::values(Vec2::new(u, p.y)),
            },
            turn: turn as i32,
        })
    }

    fn point_at(&self, place: &SurfacePlace) -> Option<Vec2> {
        let uv = place.parameters.uv;
        let main = Vec2::new(self.radius * uv.x, uv.y);
        Some(self.turns().power(self.moved).apply(main))
    }

    /// None: a mantle unrolls without strain.
    fn metric(&self) -> Option<Arc<dyn PlaneMetric>> {
        None
    }
}
