//! Tests of the chamfer of a corner of two lines: where its ends lie in each way of measuring it, what holds them, that
//! the sharp corner and its dimensions stay, and what is no corner for it.

use std::f64::consts::{FRAC_PI_2, PI};

use pm_naming::Name;
use pm_numerics::{CONSTRAINT_RESOLUTION, LINEAR_RESOLUTION, Vec3, atan2, sin_cos, sqrt};

use crate::chamfer::{CHAMFER_CREATES, ChamferSize};
use crate::constraint::{Constraint, GeometricConstraint as G, ValueConstraint as V, ValueRange};
use crate::edit::SketchEdit;
use crate::entity::{EntityGeometry, LineEntity};
use crate::error::SketchError;
use crate::id::{EntityId, SketchPointId};
use crate::shape::Shape;
use crate::sketch::Sketch;
use crate::test_support::{
    arc, assert_rows_match_quotients, build, condition, constrain, created, dimensioned_rectangle, empty, entity_id,
    ground, line, named, point, position, rectangle, sketch_name,
};

/// A corner at (0, 0) of a line of the length 10 along x and one of the length 12 at the angle `opening` from it.
struct Drawn {
    sketch: Sketch,
    corner: SketchPointId,
    first: EntityId,
    second: EntityId,
}

/// The corner, each line running towards it (`true`) or away from it.
fn corner(opening: f64, towards: [bool; 2]) -> Drawn {
    let mut s = empty();
    let (sin, cos) = sin_cos(opening);
    // Beside the origin, which is held.
    let corner = point(&mut s, 3.0, -2.0);
    let far = [
        point(&mut s, 13.0, -2.0),
        point(&mut s, 3.0 + 12.0 * cos, -2.0 + 12.0 * sin),
    ];
    let mut side = |k: usize| {
        if towards[k] {
            line(&mut s, far[k], corner)
        } else {
            line(&mut s, corner, far[k])
        }
    };
    let (first, second) = (side(0), side(1));
    Drawn {
        sketch: s,
        corner,
        first,
        second,
    }
}

/// The edit that chamfers the corner, `first` being the line of the first distance.
fn chamfer(s: &Sketch, corner: SketchPointId, first: EntityId, size: ChamferSize) -> SketchEdit {
    SketchEdit::Chamfer {
        corner: named(&s.point(corner).name),
        first: named(&s.entity(first).name),
        size,
    }
}

/// The sketch chamfered: the ends of the chamfer on the first and the second line.
fn chamfered(s: &Sketch, corner: SketchPointId, first: EntityId, size: ChamferSize) -> (Sketch, [SketchPointId; 2]) {
    let (after, names) = s
        .edit(&[chamfer(s, corner, first, size)])
        .expect("the corner is chamfered");
    assert_eq!(names[0].len(), CHAMFER_CREATES);
    let [start, end] = [1, 2].map(|k| after.point_id(&names[0][k]).expect("an end"));
    let made = after.entity_id(&names[0][0]).expect("the chamfer");
    assert_eq!(
        after.entity(made).geometry,
        EntityGeometry::Line(LineEntity { start, end })
    );
    (after, [start, end])
}

/// The distance of two points.
fn between(s: &Sketch, a: SketchPointId, b: SketchPointId) -> f64 {
    s.point(a).position.dist(s.point(b).position)
}

/// The angle at `at` between the ways to `a` and to `b`.
fn angle_at(s: &Sketch, at: SketchPointId, a: SketchPointId, b: SketchPointId) -> f64 {
    let way = |p: SketchPointId| s.point(p).position - s.point(at).position;
    atan2(way(a).cross(way(b)).length(), way(a).dot(way(b)))
}

/// Whether two lengths or angles agree as solved.
fn near(a: f64, b: f64) -> bool {
    (a - b).abs() < CONSTRAINT_RESOLUTION
}

#[test]
fn each_way_puts_the_ends_where_it_says_whichever_way_the_lines_run() {
    let equal = ChamferSize::Equal { distance: 2.5 };
    let two = ChamferSize::Distances {
        first: 2.0,
        second: 5.0,
    };
    for opening in [0.4, FRAC_PI_2, 2.2] {
        for towards in [[false, false], [true, false], [false, true], [true, true]] {
            for swapped in [false, true] {
                let drawn = corner(opening, towards);
                let (from, other) = if swapped {
                    (drawn.second, drawn.first)
                } else {
                    (drawn.first, drawn.second)
                };
                let (before, _) = drawn.sketch.edit(&[]).expect("solves");
                let freedom = before.analysis().degrees_of_freedom;
                for (size, second) in [(equal, 2.5), (two, 5.0)] {
                    let (after, [a, b]) = chamfered(&drawn.sketch, drawn.corner, from, size);
                    let first = if matches!(size, ChamferSize::Equal { .. }) {
                        2.5
                    } else {
                        2.0
                    };
                    assert!(near(between(&after, drawn.corner, a), first));
                    assert!(near(between(&after, drawn.corner, b), second));
                    assert!(
                        after.is_on_curve(a, from) && after.is_on_curve(b, other),
                        "each line ends there"
                    );
                    assert_eq!(after.analysis().degrees_of_freedom, freedom);
                }
                // The triangle cut off has the angles `opening`, 0.5 and the rest.
                let size = ChamferSize::DistanceAngle {
                    distance: 2.0,
                    angle: 0.5,
                };
                let (after, [a, b]) = chamfered(&drawn.sketch, drawn.corner, from, size);
                let expected = 2.0 * sin_cos(0.5).0 / sin_cos(PI - opening - 0.5).0;
                assert!(
                    near(between(&after, drawn.corner, b), expected),
                    "{opening} {towards:?} {swapped}"
                );
                assert!(near(angle_at(&after, a, drawn.corner, b), 0.5));
                assert_eq!(after.analysis().degrees_of_freedom, freedom);
                // Its angle is a dimension of that triangle, whichever way the lines run: it holds when edited.
                let angle = after
                    .constraints()
                    .find(|(_, c)| matches!(c.constraint, Constraint::Value(V::Angle { .. })))
                    .map(|(_, c)| c.name.clone())
                    .expect("the angle");
                let wider = after.set_value(&angle, 0.7).expect("solves");
                assert!(near(angle_at(&wider, a, drawn.corner, b), 0.7));
            }
        }
    }
}

#[test]
fn the_sharp_corner_stays_with_its_dimensions_and_the_distances_are_edited() {
    // The rectangle of 20 × 8 fixed at its lower left corner, chamfered at the upper right one, which is point 2.
    let (s, names) = build(&dimensioned_rectangle());
    let corner = s.point_id(&names[2][0]).expect("the corner");
    let first = s.entities_on_point(corner)[0];
    let (after, [a, b]) = chamfered(&s, corner, first, ChamferSize::Equal { distance: 3.0 });
    let sharp = Vec3::new(20.0, 8.0, 0.0);
    assert!(after.point(corner).position.dist(sharp) < CONSTRAINT_RESOLUTION);
    let area = |s: &Sketch| {
        let regions = s.regions().expect("regions");
        assert_eq!(regions.len(), 1);
        regions[0].loops[0].signed_area().expect("closed form")
    };
    assert!((area(&after) - (160.0 - 4.5)).abs() < 1e-6);
    // One dimension drives both ends.
    let distance = after
        .constraints()
        .find(|(_, c)| matches!(c.constraint, Constraint::Value(V::PointPointDistance { value, .. }) if value == 3.0))
        .map(|(_, c)| c.name.clone())
        .expect("the distance");
    let larger = after.set_value(&distance, 5.0).expect("solves");
    assert!(near(between(&larger, corner, a), 5.0) && near(between(&larger, corner, b), 5.0));
    assert!((area(&larger) - (160.0 - 12.5)).abs() < 1e-6);
    // The equality taken off, the second end is free along its line.
    let equal = after
        .constraints()
        .find(|(_, c)| matches!(c.constraint, Constraint::Geometric(G::EqualDistance { .. })))
        .map(|(_, c)| c.name.clone())
        .expect("the equality");
    let free = after.remove_constraint(&equal).expect("solves");
    assert_eq!(
        free.analysis().degrees_of_freedom,
        after.analysis().degrees_of_freedom + 1
    );
}

#[test]
fn a_chamfer_that_leaves_next_to_nothing_of_a_side_keeps_the_freedom_of_the_sketch() {
    // A corner of a horizontal line of 20 and a vertical one of 30 that ends on the origin, chamfered so that less and
    // less is left of the vertical one: the sharp corner lies on its extension with a lever of up to 30,000.
    let mut s = empty();
    let (end, corner) = (point(&mut s, 20.0, 30.0), point(&mut s, 0.0, 30.0));
    let origin = s.origin();
    let (level, upright) = (line(&mut s, end, corner), line(&mut s, corner, origin));
    constrain(&mut s, Constraint::Geometric(G::HorizontalLine { line: level }));
    constrain(&mut s, Constraint::Geometric(G::VerticalLine { line: upright }));
    let (s, _) = s.edit(&[]).expect("the sketch solves as it is drawn");
    let freedom = s.analysis().degrees_of_freedom;
    assert_eq!(freedom, 2, "the length of each line");
    for left in [3.0, 0.3, 0.06, 0.01, 0.001] {
        let size = ChamferSize::Distances {
            first: 6.0,
            second: 30.0 - left,
        };
        let (after, _) = chamfered(&s, corner, level, size);
        assert_eq!(after.analysis().degrees_of_freedom, freedom, "{left} mm are left");
    }
}

#[test]
fn two_ends_on_each_other_are_one_corner_and_construction_lines_make_a_construction_chamfer() {
    let mut s = empty();
    let ends = [
        point(&mut s, 0.0, 5.0),
        point(&mut s, 9.0, 5.0),
        point(&mut s, 9.0, 5.0),
        point(&mut s, 9.0, 15.0),
    ];
    let names = [(ends[0], ends[1]), (ends[2], ends[3])].map(|(start, end)| {
        let name = s.new_entity_name(pm_naming::Token::Line);
        s.insert_entity(name, EntityGeometry::Line(LineEntity { start, end }), true)
    });
    for (corner, merged) in [(ends[1], ends[2]), (ends[2], ends[1])] {
        let (after, [a, b]) = chamfered(
            &s,
            corner,
            names[1],
            ChamferSize::Distances {
                first: 1.0,
                second: 2.0,
            },
        );
        assert!(after.has_point(corner) && !after.has_point(merged));
        assert!(after.point(a).position.dist(Vec3::new(9.0, 6.0, 0.0)) < CONSTRAINT_RESOLUTION);
        assert!(after.point(b).position.dist(Vec3::new(7.0, 5.0, 0.0)) < CONSTRAINT_RESOLUTION);
        assert!(after.entities().all(|(_, e)| e.construction));
    }
}

#[test]
fn a_corner_in_space_is_chamfered_in_the_plane_of_its_lines() {
    let mut s = Sketch::new_spatial(sketch_name(), ground());
    let places = [
        Vec3::new(8.0, 0.0, 6.0),
        Vec3::new(2.0, 1.0, 3.0),
        Vec3::new(2.0, 9.0, 3.0),
    ];
    let [far, corner, other] = places.map(|p| s.insert_point(p).0);
    let (first, second) = (line(&mut s, far, corner), line(&mut s, corner, other));
    let (after, [a, b]) = chamfered(&s, corner, first, ChamferSize::Equal { distance: 2.0 });
    let toward = |p: Vec3| (p - places[1]) * (2.0 / p.dist(places[1]));
    assert!(after.point(a).position.dist(places[1] + toward(places[0])) < CONSTRAINT_RESOLUTION);
    assert!(after.point(b).position.dist(places[1] + toward(places[2])) < CONSTRAINT_RESOLUTION);
    assert!(after.is_on_curve(b, second));
}

#[test]
fn what_is_no_corner_of_two_lines_or_too_large_is_refused_by_name() {
    let equal = |distance: f64| ChamferSize::Equal { distance };
    let drawn = corner(FRAC_PI_2, [false, false]);
    let s = &drawn.sketch;
    let refused = |s: &Sketch, corner, first, size| s.edit(&[chamfer(s, corner, first, size)]).err();
    let name = |s: &Sketch, e: EntityId| s.entity(e).name.clone();
    let degenerate = |e: EntityId| Some(SketchError::Degenerate(name(s, e)));
    // The first line has the length 10, the second 12.
    assert_eq!(
        refused(s, drawn.corner, drawn.first, equal(10.0)),
        degenerate(drawn.first)
    );
    assert_eq!(
        refused(s, drawn.corner, drawn.first, equal(11.0)),
        degenerate(drawn.first)
    );
    let long = ChamferSize::Distances {
        first: 4.0,
        second: 12.0,
    };
    assert_eq!(refused(s, drawn.corner, drawn.first, long), degenerate(drawn.second));
    assert_eq!(
        refused(s, drawn.corner, drawn.first, equal(0.5 * LINEAR_RESOLUTION)),
        Some(SketchError::Degenerate(s.point(drawn.corner).name.clone()))
    );
    // From (10 − 2) mm on, the angle at the right-angled corner reaches past the second line, and from 90° on nowhere.
    for angle in [1.5, FRAC_PI_2, 2.0] {
        let size = ChamferSize::DistanceAngle { distance: 2.0, angle };
        assert_eq!(
            refused(s, drawn.corner, drawn.first, size),
            degenerate(drawn.second),
            "{angle}"
        );
    }
    for (size, range) in [
        (equal(0.0), ValueRange::Positive),
        (equal(-1.0), ValueRange::Positive),
        (equal(f64::NAN), ValueRange::Positive),
        (
            ChamferSize::Distances {
                first: 1.0,
                second: 0.0,
            },
            ValueRange::Positive,
        ),
        (
            ChamferSize::DistanceAngle {
                distance: 1.0,
                angle: 0.0,
            },
            ValueRange::HalfTurn,
        ),
        (
            ChamferSize::DistanceAngle {
                distance: 1.0,
                angle: 3.5,
            },
            ValueRange::HalfTurn,
        ),
    ] {
        assert_eq!(
            refused(s, drawn.corner, drawn.first, size),
            Some(SketchError::OutOfRange(range)),
            "{size:?}"
        );
    }
    // An end alone, a third line, a line elsewhere, a line straight on, and an arc.
    let alone = s.entity(drawn.first).geometry.points()[1];
    let point_name = s.point(alone).name.clone();
    assert_eq!(
        refused(s, alone, drawn.first, equal(1.0)),
        Some(SketchError::WrongEntityKind(point_name))
    );
    let mut branched = s.clone();
    let far = point(&mut branched, -9.0, -9.0);
    let third = line(&mut branched, drawn.corner, far);
    assert_eq!(
        refused(&branched, drawn.corner, drawn.first, equal(1.0)),
        Some(SketchError::WrongEntityKind(name(&branched, third)))
    );
    let mut beside = s.clone();
    let ends = [point(&mut beside, 30.0, 0.0), point(&mut beside, 30.0, 9.0)];
    let elsewhere = line(&mut beside, ends[0], ends[1]);
    assert_eq!(
        refused(&beside, drawn.corner, elsewhere, equal(1.0)),
        Some(SketchError::WrongEntityKind(name(&beside, elsewhere)))
    );
    let straight = corner(PI, [false, false]);
    let corner_name = straight.sketch.point(straight.corner).name.clone();
    assert_eq!(
        refused(&straight.sketch, straight.corner, straight.first, equal(1.0)),
        Some(SketchError::Degenerate(corner_name))
    );
    let mut round = empty();
    let half = 5.0 * sqrt(0.5);
    let on_arc = [(20.0, 5.0), (20.0, 0.0), (20.0 + half, 5.0 - half), (25.0, 5.0)];
    let [center, start, mid, end] = on_arc.map(|(x, y)| point(&mut round, x, y));
    let bow = arc(&mut round, center, start, mid, end);
    let far = point(&mut round, 20.0, -9.0);
    let side = line(&mut round, far, start);
    assert_eq!(
        refused(&round, start, side, equal(1.0)),
        Some(SketchError::WrongEntityKind(name(&round, bow)))
    );
}

#[test]
fn equal_distances_hold_between_any_points_and_their_rows_match_difference_quotients() {
    // Two pairs apart, and a pair with a shared point, in the plane and in space.
    let edits = |spatial: bool| {
        let z = |k: f64| if spatial { k } else { 0.0 };
        let places = [
            Vec3::new(0.5, 1.0, z(1.0)),
            Vec3::new(3.0, 2.0, z(-1.0)),
            Vec3::new(-1.0, 4.0, z(2.0)),
            Vec3::new(1.0, 7.0, z(0.5)),
        ];
        let mut edits: Vec<SketchEdit> = places
            .iter()
            .map(|&position| SketchEdit::AddPoint { position })
            .collect();
        for [a, b, c, d] in [[0, 1, 2, 3], [1, 2, 1, 3]] {
            edits.push(condition(G::EqualDistance {
                a: created(a, 0),
                b: created(b, 0),
                c: created(c, 0),
                d: created(d, 0),
            }));
        }
        edits
    };
    for start in [empty(), Sketch::new_spatial(sketch_name(), ground())] {
        let spatial = start.space() == crate::sketch::SketchSpace::Spatial;
        let (s, names) = start.edit(&edits(spatial)).expect("solves");
        let p: Vec<SketchPointId> = names[..4].iter().map(|n| s.point_id(&n[0]).expect("a point")).collect();
        assert!(near(between(&s, p[0], p[1]), between(&s, p[2], p[3])));
        assert!(near(between(&s, p[1], p[2]), between(&s, p[1], p[3])));
        assert_rows_match_quotients(&s);
        let dragged = s.drag(&names[3][0], Vec3::new(4.0, 9.0, 0.0)).expect("drags");
        assert!(near(between(&dragged, p[1], p[2]), between(&dragged, p[1], p[3])));
    }
}

/// Every point of `before` with its name and place, which `after` must still have there.
fn assert_unmoved(before: &Sketch, after: &Sketch) {
    for (_, p) in before.points() {
        let now = position(after, &p.name);
        assert!(
            now.coincides(p.position, CONSTRAINT_RESOLUTION),
            "{:?}: {now:?}",
            p.name
        );
    }
}

/// The two ways to cut a corner.
fn cuts(corner: &Name, first: &Name) -> [SketchEdit; 2] {
    let corner = named(corner);
    [
        SketchEdit::Fillet {
            corner: corner.clone(),
            radius: 1.0,
        },
        SketchEdit::Chamfer {
            corner,
            first: named(first),
            size: ChamferSize::Equal { distance: 1.0 },
        },
    ]
}

/// The sketch after each of the two cuts of the corner, with nothing that was there moved.
fn cut_unmoved(s: &Sketch, corner: &Name, first: &Name) -> [Sketch; 2] {
    cuts(corner, first).map(|cut| {
        let (after, _) = s.edit(&[cut]).expect("the corner is cut");
        assert_unmoved(s, &after);
        after
    })
}

#[test]
fn the_corners_of_a_polygon_are_cut_one_after_the_other_and_it_stays_as_it_is() {
    let (s, created) = build(&[
        SketchEdit::AddPoint {
            position: Vec3::new(1.0, 2.0, 0.0),
        },
        SketchEdit::AddPoint {
            position: Vec3::new(4.0, 6.0, 0.0),
        },
        SketchEdit::AddShape {
            shape: Shape::Polygon {
                center: created(0, 0),
                corner: created(1, 0),
                sides: 6,
            },
            construction: false,
        },
    ]);
    // The sides share their ends in turn; the corner a side starts at is the first one's end after another turn.
    let sides: Vec<Name> = created[2]
        .iter()
        .filter(|name| {
            s.entity_id(name)
                .is_ok_and(|e| matches!(s.entity(e).geometry, EntityGeometry::Line(_)))
        })
        .cloned()
        .collect();
    assert_eq!(sides.len(), 6);
    let corner_of = |side: &Name| {
        s.point(s.entity(entity_id(&s, side)).geometry.line().start)
            .name
            .clone()
    };
    for way in 0..2 {
        let mut now = s.clone();
        for side in &sides {
            let [round, straight] = cut_unmoved(&now, &corner_of(side), side);
            now = if way == 0 { round } else { straight };
        }
        assert_eq!(now.analysis().degrees_of_freedom, s.analysis().degrees_of_freedom);
        assert_eq!(now.regions().expect("regions").len(), 1);
    }
}

#[test]
fn an_equal_length_and_a_middle_stay_those_of_the_sharp_segment() {
    // A square by an equal length, with a point in the middle of its lower side, and an arc at its upper right corner
    // with a point in its middle and an opening angle.
    let mut edits = rectangle(1.0, 2.0, 11.0, 12.0);
    let (bottom, right) = (created(4, 0), created(5, 0));
    let first = edits.len();
    edits.extend([
        condition(G::EqualLength {
            line_a: bottom.clone(),
            line_b: right,
        }),
        SketchEdit::AddPoint {
            position: Vec3::new(6.0, 2.0, 0.0),
        },
        condition(G::Midpoint {
            point: created(first + 1, 0),
            curve: bottom,
        }),
    ]);
    let (s, names) = build(&edits);
    let (equal, middle) = (&names[first][0], &names[first + 2][0]);
    let free = s.analysis().degrees_of_freedom;
    for corner in [0, 1] {
        for after in cut_unmoved(&s, &names[corner][0], &names[4][0]) {
            assert_eq!(after.analysis().degrees_of_freedom, free);
            // The relations are there under their names and still hold: the square stays one when a corner is dragged.
            for name in [equal, middle] {
                let c = after.constraint_id(name).expect("the relation");
                assert!(matches!(
                    after.constraint(c).constraint,
                    Constraint::Geometric(G::EqualDistance { .. })
                ));
            }
            let dragged = after
                .drag(&names[2][0], Vec3::new(15.0, 13.0, 0.0))
                .expect("the corner follows");
            let [a, b, c] = [0, 1, 2].map(|k: usize| position(&dragged, &names[k][0]));
            assert!(near(a.dist(b), b.dist(c)), "{} and {}", a.dist(b), b.dist(c));
            assert!(near(a.dist(b), 2.0 * a.dist(position(&dragged, &names[first + 1][0]))));
        }
    }
}

#[test]
fn a_point_in_the_middle_of_an_arc_stays_when_its_end_is_rounded_and_its_opening_angle_goes() {
    let mut s = empty();
    let half = 5.0 * sqrt(0.5);
    let [far, center, start, mid, end, held] = [
        (1.0, -9.0),
        (1.0, 1.0),
        (6.0, 1.0),
        (1.0 + half, 1.0 + half),
        (1.0, 6.0),
        (1.0 + half, 1.0 + half),
    ]
    .map(|(x, y)| point(&mut s, x, y));
    let bow = arc(&mut s, center, start, mid, end);
    let side = line(&mut s, end, far);
    let middle = constrain(
        &mut s,
        Constraint::Geometric(G::Midpoint {
            point: held,
            curve: bow,
        }),
    );
    let angle = constrain(
        &mut s,
        Constraint::Value(V::ArcAngle {
            arc: bow,
            value: FRAC_PI_2,
        }),
    );
    let names = [middle, angle].map(|c| s.constraint(c).name.clone());
    let (s, _) = s.edit(&[]).expect("solves");
    let [round, _] = cuts(&s.point(end).name, &s.entity(side).name);
    let (after, _) = s.edit(&[round]).expect("the corner is rounded");
    // The middle of the arc itself is its own and moves with it.
    for p in [far, center, start, end, held] {
        let (before, now) = (s.point(p).position, after.point(p).position);
        assert!(now.coincides(before, CONSTRAINT_RESOLUTION), "{before:?} and {now:?}");
    }
    assert!(after.constraint_id(&names[0]).is_ok());
    assert!(after.constraint_id(&names[1]).is_err());
}

#[test]
fn the_diagonals_of_a_rectangle_about_its_centre_stay_at_its_sharp_corners() {
    let (s, names) = build(&[
        SketchEdit::AddPoint {
            position: Vec3::new(4.0, 3.0, 0.0),
        },
        SketchEdit::AddPoint {
            position: Vec3::new(14.0, 9.0, 0.0),
        },
        SketchEdit::AddShape {
            shape: Shape::CenterRectangle {
                center: created(0, 0),
                corner: created(1, 0),
            },
            construction: false,
        },
    ]);
    let sides: Vec<Name> = names[2]
        .iter()
        .filter(|name| s.entity_id(name).is_ok_and(|e| !s.entity(e).construction))
        .cloned()
        .collect();
    assert_eq!(sides.len(), 4);
    for way in 0..2 {
        let mut now = s.clone();
        for side in &sides {
            let start = s.entity(entity_id(&s, side)).geometry.line().start;
            let [round, straight] = cut_unmoved(&now, &s.point(start).name, side);
            now = if way == 0 { round } else { straight };
        }
        assert_eq!(now.analysis().degrees_of_freedom, s.analysis().degrees_of_freedom);
        assert_eq!(now.regions().expect("regions").len(), 1);
        // The rectangle still lies about its centre.
        let dragged = now
            .drag(&names[1][0], Vec3::new(17.0, 11.0, 0.0))
            .expect("the corner follows");
        let ends = |side: &Name| {
            let l = s.entity(entity_id(&s, side)).geometry.line();
            [l.start, l.end].map(|p| position(&dragged, &s.point(p).name))
        };
        let middle = (ends(&sides[0])[0] + ends(&sides[2])[0]) * 0.5;
        assert!(middle.coincides(position(&dragged, &names[0][0]), CONSTRAINT_RESOLUTION));
    }
}
