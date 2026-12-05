//! Tests of the lengths a sketch holds in its metric: the equations and the measured dimensions of a Surface Sketch on
//! Faces with a metric of their own, against the planar formulas in the flat's own metric, against difference
//! quotients, and solved.

use std::sync::Arc;

use pm_geometric_algorithms::Turns;
use pm_geometry::{CarriedParameters, FlatMetric, Frame, MetricForm, PlaneMetric, SymmetricForm2};
use pm_naming::Name;
use pm_numerics::{Vec2, Vec3};

use crate::constraint::{Constraint, GeometricConstraint as G, ValueConstraint as V};
use crate::derivation::Derived;
use crate::edit::{SketchEdit, SketchRef};
use crate::entity::{ArcEntity, EntityGeometry};
use crate::id::{EntityId, SketchPointId};
use crate::place::{FacesLaidFlat, PointPlace, SurfacePlace};
use crate::sketch::{Sketch, SketchSpace};
use crate::system::System;
use crate::test_support::{
    arc, assert_rows_match_quotients, circle, circle_edits, condition, constrain, created, dimension, entity_id, line,
    line_edits, point, position, sketch_name,
};

/// How closely a solve in a metric meets its dimensions here: the integration of a length leaves a tenth of the sketch
/// resolution, and the solver its own residual on top.
const MET: f64 = 1e-6;

/// How closely the integrals in the flat's own metric give the planar formulas here: those divide by a length plus the
/// guard of the solver (10⁻¹² mm), the integrals by the length itself, so they differ by about the guard over a length
/// (the lengths here are about 1) and by rounding; a hundred times that.
const AS_PLANAR: f64 = 1e-10;

/// Faces laid flat on the plane itself, none going around, with the metric `metric` (none: the flat's own): a place
/// is the point of the flat as the parameters on Face 0.
#[derive(Debug)]
struct Strained {
    metric: Option<Arc<dyn PlaneMetric>>,
}

impl FacesLaidFlat for Strained {
    fn turns(&self) -> Turns {
        Turns::None
    }

    fn place_of(&self, p: Vec2) -> Option<PointPlace> {
        Some(PointPlace {
            place: SurfacePlace {
                face: 0,
                parameters: CarriedParameters::values(p),
            },
            turn: 0,
        })
    }

    fn point_at(&self, place: &SurfacePlace) -> Option<Vec2> {
        Some(place.parameters.uv)
    }

    fn metric(&self) -> Option<Arc<dyn PlaneMetric>> {
        self.metric.clone()
    }
}

/// A metric that is the same form everywhere.
#[derive(Debug)]
struct Constant(SymmetricForm2);

impl Constant {
    /// diag(xx, yy) everywhere.
    fn diagonal(xx: f64, yy: f64) -> Arc<dyn PlaneMetric> {
        Arc::new(Constant(SymmetricForm2 { xx, xy: 0.0, yy }))
    }
}

impl PlaneMetric for Constant {
    fn form(&self, _: Vec2) -> MetricForm {
        MetricForm {
            value: self.0,
            by_x: SymmetricForm2::ZERO,
            by_y: SymmetricForm2::ZERO,
        }
    }
}

/// g = [[1 + 0.3·x², 0.1·x·y], [0.1·x·y, 1 + 0.2·y²]]: positive definite everywhere (its determinant exceeds 1 +
/// 0.05·x²·y²), changing over the plane, and with a term across, so that every derivative of a length matters.
#[derive(Debug)]
struct Varying;

impl PlaneMetric for Varying {
    fn form(&self, p: Vec2) -> MetricForm {
        MetricForm {
            value: SymmetricForm2 {
                xx: 1.0 + 0.3 * p.x * p.x,
                xy: 0.1 * p.x * p.y,
                yy: 1.0 + 0.2 * p.y * p.y,
            },
            by_x: SymmetricForm2 {
                xx: 0.6 * p.x,
                xy: 0.1 * p.y,
                yy: 0.0,
            },
            by_y: SymmetricForm2 {
                xx: 0.0,
                xy: 0.1 * p.x,
                yy: 0.4 * p.y,
            },
        }
    }
}

/// An empty Surface Sketch on Faces with the metric `metric`, without a boundary to derive.
fn on(metric: Option<Arc<dyn PlaneMetric>>) -> Sketch {
    Sketch::new_on_faces(
        sketch_name(),
        Frame::WORLD,
        Arc::new(Strained { metric }),
        &Derived::in_space(SketchSpace::Planar),
    )
    .expect("no boundary to solve")
}

/// A Surface Sketch on Faces with the metric `metric`, not solved, with every relation that holds a length, at a
/// state where none holds: a distance, a ratio of distances, equal lengths, the distance of a point from a line and of
/// two lines, distances in x and in y, the radius of a circle, of one that a solve took below 0 and of an arc running
/// counterclockwise, the diameter of one running clockwise, and equal radii of a circle and an arc and of two arcs.
fn every_length(metric: Option<Arc<dyn PlaneMetric>>) -> Sketch {
    let mut s = on(metric);
    let p: Vec<SketchPointId> = [
        (0.2, 0.1),
        (1.7, 0.6),
        (0.4, 1.9),
        (2.1, 1.4),
        (-0.8, 0.9),
        (1.1, -0.7),
        (-1.2, -0.4),
        (0.3, -1.5),
    ]
    .iter()
    .map(|&(x, y)| point(&mut s, x, y))
    .collect();
    let (l1, l2, l3) = (
        line(&mut s, p[0], p[1]),
        line(&mut s, p[2], p[3]),
        line(&mut s, p[4], p[5]),
    );
    let center = point(&mut s, 1.4, -1.1);
    let k1 = circle(&mut s, center, 0.9);
    let k2 = circle(&mut s, p[3], -0.6);
    // An arc about c through the angles a, b, c at the radii ra, rb, rc, not quite on one circle.
    let mut round = |c: (f64, f64), [(a, ra), (b, rb), (e, re)]: [(f64, f64); 3]| {
        let at = |angle: f64, r: f64| (c.0 + r * pm_numerics::cos(angle), c.1 + r * pm_numerics::sin(angle));
        let [m, st, mi, en] = [c, at(a, ra), at(b, rb), at(e, re)].map(|(x, y)| point(&mut s, x, y));
        arc(&mut s, m, st, mi, en)
    };
    let a1 = round((-0.5, 1.5), [(0.3, 1.1), (1.2, 1.0), (2.1, 1.05)]);
    let a2 = round((1.8, 2.6), [(2.5, 0.8), (1.6, 0.85), (0.4, 0.75)]);
    let constraints: Vec<Constraint<SketchPointId, EntityId>> = vec![
        Constraint::Value(V::PointPointDistance {
            a: p[6],
            b: p[7],
            value: 1.3,
        }),
        Constraint::Value(V::DistanceRatio {
            a: p[0],
            b: p[6],
            c: p[1],
            d: p[7],
            parts: 2,
            value: 3.0,
        }),
        Constraint::Geometric(G::EqualLength { line_a: l1, line_b: l2 }),
        Constraint::Value(V::PointLineDistance {
            point: p[6],
            line: l1,
            value: 0.7,
        }),
        Constraint::Value(V::LineLineDistance {
            line_a: l2,
            line_b: l3,
            value: 1.5,
        }),
        Constraint::Value(V::HorizontalDistance {
            a: p[0],
            b: p[7],
            value: 0.4,
        }),
        Constraint::Value(V::VerticalDistance {
            a: p[1],
            b: p[6],
            value: 0.8,
        }),
        Constraint::Value(V::Radius { circle: k1, value: 1.0 }),
        Constraint::Value(V::Radius { circle: k2, value: 0.5 }),
        Constraint::Value(V::Radius { circle: a1, value: 1.2 }),
        Constraint::Value(V::Diameter { circle: a2, value: 1.4 }),
        Constraint::Geometric(G::EqualRadius { a: k1, b: a1 }),
        Constraint::Geometric(G::EqualRadius { a: a1, b: a2 }),
    ];
    for c in constraints {
        constrain(&mut s, c);
    }
    s
}

#[test]
fn in_the_flats_own_metric_every_length_is_the_planar_one() {
    let planar = System::new(&every_length(None), &every_length(None));
    let flat = || every_length(Some(Arc::new(FlatMetric)));
    let integrated = System::new(&flat(), &flat());
    let x = planar.start();
    let ((r0, j0), (r1, j1)) = (planar.evaluate(&x), integrated.evaluate(&x));
    assert_eq!(
        (planar.rows(), planar.unknowns()),
        (integrated.rows(), integrated.unknowns())
    );
    for row in 0..planar.rows() {
        assert!(
            (r0[row] - r1[row]).abs() < AS_PLANAR,
            "row {row} ({:?}): {} against {}",
            planar.owner(row),
            r0[row],
            r1[row]
        );
        for k in 0..planar.unknowns() {
            assert!(
                (j0[(row, k)] - j1[(row, k)]).abs() < AS_PLANAR,
                "row {row} ({:?}), unknown {k}: {} against {}",
                planar.owner(row),
                j0[(row, k)],
                j1[(row, k)]
            );
        }
    }
}

#[test]
fn in_a_metric_that_changes_every_row_matches_its_difference_quotients() {
    assert_rows_match_quotients(&every_length(Some(Arc::new(Varying))));
}

/// The sketch of `edits` on Faces with `metric`, solved: the sketch and the names of the edits.
fn solved(metric: Arc<dyn PlaneMetric>, edits: &[SketchEdit]) -> (Sketch, Vec<Vec<Name>>) {
    on(Some(metric)).edit(edits).expect("the batch applies and solves")
}

/// The value the last constraint of `s`, a dimension, shows.
fn shown(s: &Sketch) -> f64 {
    let (id, _) = s.constraints().last().expect("a dimension");
    s.measure(id).expect("a dimension").value
}

/// The radius of the circle or the arc `name` in the flat.
fn flat_radius(s: &Sketch, name: &Name) -> f64 {
    match &s.entity(entity_id(s, name)).geometry {
        EntityGeometry::Circle(c) => c.radius,
        EntityGeometry::Arc(a) => (s.point(a.start).position - s.point(a.center).position).length(),
        other => panic!("a circle or an arc, not {other:?}"),
    }
}

#[test]
fn a_segment_holds_its_length_in_the_metric() {
    // g = diag(4, 1): along x a step is twice as long as in the flat.
    let mut edits = line_edits(0, 0.0, 0.0, 3.0, 0.0);
    edits.push(condition(G::Fix { point: created(0, 0) }));
    edits.push(condition(G::HorizontalLine { line: created(2, 0) }));
    edits.push(dimension(V::PointPointDistance {
        a: created(0, 0),
        b: created(1, 0),
        value: 10.0,
    }));
    let (s, c) = solved(Constant::diagonal(4.0, 1.0), &edits);
    let d = position(&s, &c[1][0]) - position(&s, &c[0][0]);
    assert!(d.coincides(Vec3::new(5.0, 0.0, 0.0), MET), "{d:?}");
    assert!((shown(&s) - 10.0).abs() < MET);
}

#[test]
fn a_circle_and_an_arc_hold_their_radius_in_the_metric() {
    // g = 4·I: every length twice as long as in the flat.
    let metric = Constant::diagonal(4.0, 4.0);
    let mut edits = circle_edits(0, 1.0, 1.0, 2.0);
    edits.push(condition(G::Fix { point: created(0, 0) }));
    edits.push(dimension(V::Radius {
        circle: created(1, 0),
        value: 6.0,
    }));
    let (s, c) = solved(metric.clone(), &edits);
    assert!((flat_radius(&s, &c[1][0]) - 3.0).abs() < MET);
    assert!((shown(&s) - 6.0).abs() < MET);
    // A quarter arc about (1, 1) of radius 2, counterclockwise, and one clockwise.
    let quarter = |clockwise: bool, held: V<SketchRef, SketchRef>| {
        let (start, end) = if clockwise {
            ((1.0, 3.0), (3.0, 1.0))
        } else {
            ((3.0, 1.0), (1.0, 3.0))
        };
        let half = std::f64::consts::FRAC_1_SQRT_2 * 2.0;
        let mut edits: Vec<SketchEdit> = [(1.0, 1.0), start, (1.0 + half, 1.0 + half), end]
            .iter()
            .map(|&(x, y)| SketchEdit::AddPoint {
                position: Vec3::new(x, y, 0.0),
            })
            .collect();
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Arc(ArcEntity {
                center: created(0, 0),
                start: created(1, 0),
                mid: created(2, 0),
                end: created(3, 0),
            }),
            construction: false,
        });
        edits.push(condition(G::Fix { point: created(0, 0) }));
        edits.push(dimension(held));
        solved(metric.clone(), &edits)
    };
    let radius = V::Radius {
        circle: created(4, 0),
        value: 6.0,
    };
    let diameter = V::Diameter {
        circle: created(4, 0),
        value: 12.0,
    };
    for (clockwise, held, value) in [
        (false, radius.clone(), 6.0),
        (true, diameter, 12.0),
        (true, radius, 6.0),
    ] {
        let (s, c) = quarter(clockwise, held);
        assert!((flat_radius(&s, &c[4][0]) - 3.0).abs() < MET, "{clockwise}");
        assert!((shown(&s) - value).abs() < MET, "{clockwise}");
    }
}

#[test]
fn distances_in_x_and_y_hold_the_segments_along_the_axes_in_the_metric() {
    // g = diag(4, 9): along x a step is twice, along y three times as long as in the flat.
    let edits = vec![
        SketchEdit::AddPoint {
            position: Vec3::new(1.0, 1.0, 0.0),
        },
        SketchEdit::AddPoint {
            position: Vec3::new(4.0, 2.5, 0.0),
        },
        condition(G::Fix { point: created(0, 0) }),
        dimension(V::HorizontalDistance {
            a: created(0, 0),
            b: created(1, 0),
            value: 10.0,
        }),
        dimension(V::VerticalDistance {
            a: created(0, 0),
            b: created(1, 0),
            value: 9.0,
        }),
    ];
    let (s, c) = solved(Constant::diagonal(4.0, 9.0), &edits);
    let d = position(&s, &c[1][0]) - position(&s, &c[0][0]);
    assert!(d.coincides(Vec3::new(5.0, 3.0, 0.0), MET), "{d:?}");
    let values: Vec<f64> = s
        .constraints()
        .filter_map(|(id, _)| s.measure(id))
        .map(|m| m.value)
        .collect();
    assert!(
        (values[0] - 10.0).abs() < MET && (values[1] - 9.0).abs() < MET,
        "{values:?}"
    );
}

#[test]
fn a_distance_in_x_of_no_extent_takes_a_value_in_the_metric() {
    // The two points share their x exactly: the signed length passes through 0 with a derivative, so that the solve
    // moves them apart in the metric when the dimension asks for it.
    let edits = vec![
        SketchEdit::AddPoint {
            position: Vec3::new(1.0, 1.0, 0.0),
        },
        SketchEdit::AddPoint {
            position: Vec3::new(1.0, 3.0, 0.0),
        },
        condition(G::Fix { point: created(0, 0) }),
        dimension(V::HorizontalDistance {
            a: created(0, 0),
            b: created(1, 0),
            value: 0.0,
        }),
    ];
    let (s, c) = solved(Constant::diagonal(4.0, 1.0), &edits);
    let (changed, _) = s
        .edit(&[SketchEdit::SetValue {
            constraint: SketchRef::Name(c[3][0].clone()),
            value: 10.0,
        }])
        .expect("solves");
    let d = position(&changed, &c[1][0]) - position(&changed, &c[0][0]);
    assert!(d.coincides(Vec3::new(5.0, 2.0, 0.0), MET), "{d:?}");
}

#[test]
fn a_point_keeps_its_distance_from_a_line_in_the_metric_on_its_side() {
    // g = diag(4, 9): across the line along x a step is three times as long as in the flat.
    let mut edits = line_edits(0, 0.0, 0.0, 4.0, 0.0);
    edits.push(SketchEdit::AddPoint {
        position: Vec3::new(2.0, -2.0, 0.0),
    });
    edits.push(condition(G::Fix { point: created(0, 0) }));
    edits.push(condition(G::Fix { point: created(1, 0) }));
    edits.push(dimension(V::PointLineDistance {
        point: created(3, 0),
        line: created(2, 0),
        value: 9.0,
    }));
    let (s, c) = solved(Constant::diagonal(4.0, 9.0), &edits);
    let p = position(&s, &c[3][0]);
    assert!(p.coincides(Vec3::new(2.0, -3.0, 0.0), MET), "{p:?}");
    assert!((shown(&s) - 9.0).abs() < MET);
}

#[test]
fn two_lines_of_equal_length_in_the_metric_differ_in_the_flat() {
    // g = diag(4, 1): a line along x of flat length 3 is as long as one along y of flat length 6.
    let mut edits = line_edits(0, 0.0, 0.0, 3.0, 0.0);
    edits.extend(line_edits(3, 5.0, 0.0, 5.0, 4.0));
    for p in [0, 1, 3] {
        edits.push(condition(G::Fix { point: created(p, 0) }));
    }
    edits.push(condition(G::VerticalLine { line: created(5, 0) }));
    edits.push(condition(G::EqualLength {
        line_a: created(2, 0),
        line_b: created(5, 0),
    }));
    let (s, c) = solved(Constant::diagonal(4.0, 1.0), &edits);
    let p = position(&s, &c[4][0]);
    assert!(p.coincides(Vec3::new(5.0, 6.0, 0.0), MET), "{p:?}");
}
