//! An edit that can only take an entity to nothing is refused; what the pointer or the model does goes on.

use pm_naming::Name;
use pm_numerics::{Vec3, sqrt};

use crate::chamfer::ChamferSize;
use crate::constraint::{GeometricConstraint as Relation, ValueConstraint as Value};
use crate::edit::{SketchEdit, SplitPlace};
use crate::entity::{ArcEntity, EntityGeometry};
use crate::error::SketchError;
use crate::id::SketchObject;
use crate::sketch::Sketch;
use crate::test_support::{
    build, circle_edits, condition, created, dimension, dimensioned_rectangle, line_edits, named, position, rectangle,
};

/// A line from (0, 0) to (10, 4) with one edit more, and the names of all: the line is made by edit 2.
fn line_with(edit: SketchEdit) -> (Sketch, Vec<Vec<Name>>) {
    let mut edits = line_edits(0, 0.0, 0.0, 10.0, 4.0);
    edits.push(edit);
    build(&edits)
}

#[test]
fn a_line_made_horizontal_and_then_vertical_is_refused_with_both_relations() {
    let (s, c) = line_with(condition(Relation::HorizontalLine { line: created(2, 0) }));
    let line = named(&c[2][0]);
    let refused = s.edit(&[condition(Relation::VerticalLine { line })]);
    let Err(SketchError::Overconstrained(names)) = refused else {
        panic!("{refused:?}");
    };
    assert_eq!(names.len(), 2, "{names:?}");
    assert!(names.contains(&c[3][0]), "the relation that is there: {names:?}");
}

#[test]
fn a_length_of_nothing_is_refused_with_the_line() {
    let length = |value| Value::PointPointDistance {
        a: created(0, 0),
        b: created(1, 0),
        value,
    };
    let (s, c) = line_with(dimension(length(10.0)));
    let set = |value| SketchEdit::SetValue {
        constraint: named(&c[3][0]),
        value,
    };
    assert_eq!(
        s.edit(&[set(0.0)]).err(),
        Some(SketchError::Degenerate(c[2][0].clone()))
    );
    assert!(s.edit(&[set(0.01)]).is_ok(), "a short line is one");
}

/// A line whose two points lie at one place and a line beside it; the lines are made by the edits 2 and 5.
fn line_without_length() -> (Sketch, Vec<Vec<Name>>) {
    let mut edits = line_edits(0, 3.0, 2.0, 3.0, 2.0);
    edits.extend(line_edits(3, 10.0, 0.0, 14.0, 6.0));
    build(&edits)
}

#[test]
fn nothing_is_measured_from_a_line_without_a_length() {
    let (s, c) = line_without_length();
    let (flat, other, point) = (named(&c[2][0]), named(&c[5][0]), named(&c[3][0]));
    let refused = [
        dimension(Value::PointLineDistance {
            point: point.clone(),
            line: flat.clone(),
            value: 5.0,
        }),
        dimension(Value::Angle {
            line_a: other.clone(),
            line_b: flat.clone(),
            value: 0.5,
            supplementary: false,
        }),
        condition(Relation::Parallel {
            line_a: other,
            line_b: flat.clone(),
        }),
        condition(Relation::PointOnCurve {
            point: point.clone(),
            curve: flat.clone(),
        }),
    ];
    for edit in refused {
        let refusal = s.edit(std::slice::from_ref(&edit)).err();
        assert_eq!(refusal, Some(SketchError::NoDirection(c[2][0].clone())), "{edit:?}");
    }
    let middle = condition(Relation::Midpoint { point, curve: flat });
    assert!(s.edit(&[middle]).is_ok(), "its middle lies where its ends do");
}

#[test]
fn a_line_that_gets_a_length_with_the_edits_is_measured_from() {
    let (s, c) = line_without_length();
    let away = dimension(Value::PointLineDistance {
        point: named(&c[3][0]),
        line: named(&c[2][0]),
        value: 5.0,
    });
    let longer = SketchEdit::MergePoints {
        keep: named(&c[4][0]),
        remove: named(&c[1][0]),
    };
    assert!(s.edit(&[longer, away]).is_ok());
}

#[test]
fn a_merge_that_leaves_nothing_of_a_rectangle_is_refused_with_what_holds_it() {
    let (s, c) = build(&rectangle(0.0, 0.0, 10.0, 5.0));
    // The corners across from each other: no entity uses both, so only the relations of the sides tell.
    let merge = SketchEdit::MergePoints {
        keep: named(&c[0][0]),
        remove: named(&c[2][0]),
    };
    let refused = s.edit(&[merge]);
    let Err(SketchError::Overconstrained(names)) = refused else {
        panic!("{refused:?}");
    };
    assert!(
        names.len() > 1 && names.iter().all(|name| s.object(name).is_ok()),
        "{names:?}"
    );
}

#[test]
fn an_end_merged_into_a_point_that_lies_on_the_other_end_is_refused_with_the_line() {
    // The line has no length as soon as its start is the other point, before anything is solved.
    let mut edits = line_edits(0, 0.0, 0.0, 10.0, 4.0);
    edits.push(SketchEdit::AddPoint {
        position: Vec3::new(10.0, 4.0, 0.0),
    });
    let (s, c) = build(&edits);
    let merge = |remove: usize| SketchEdit::MergePoints {
        keep: named(&c[3][0]),
        remove: named(&c[remove][0]),
    };
    assert_eq!(
        s.edit(&[merge(0)]).err(),
        Some(SketchError::Degenerate(c[2][0].clone()))
    );
    assert!(s.edit(&[merge(1)]).is_ok(), "the point is the end then");
}

#[test]
fn an_edit_that_only_a_height_of_nothing_meets_as_a_double_root_is_refused() {
    // A rectangle with an arc from corner to corner of its right side, far around a centre beyond that, whose middle is
    // put on the middle of the lower side. By the rectangle the middle of the arc lies half the height below its chord,
    // by the arc not at all: an equation of the square of the height, whose solution the solver comes to only by its
    // root. The center lies at (91, 5).
    let mut edits = rectangle(-50.0, 0.0, 20.0, 10.0);
    let center = edits.len();
    for x in [91.0, 91.0 + sqrt(71.0 * 71.0 + 5.0 * 5.0)] {
        edits.push(SketchEdit::AddPoint {
            position: Vec3::new(x, 5.0, 0.0),
        });
    }
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Arc(ArcEntity {
            center: created(center, 0),
            start: created(1, 0),
            mid: created(center + 1, 0),
            end: created(2, 0),
        }),
        construction: false,
    });
    let (s, c) = build(&edits);
    let refused = s.edit(&[condition(Relation::Midpoint {
        point: named(&c[center + 1][0]),
        curve: named(&c[4][0]),
    })]);
    assert!(
        matches!(
            refused,
            Err(SketchError::Overconstrained(_) | SketchError::Degenerate(_))
        ),
        "{:?}",
        refused.map(|(s, _)| [1, 2].map(|corner: usize| position(&s, &c[corner][0])))
    );
    // A height as small is taken where the constraints ask for it.
    let small = dimension(Value::PointPointDistance {
        a: named(&c[1][0]),
        b: named(&c[2][0]),
        value: 0.001,
    });
    let (s, _) = s.edit(&[small]).expect("a flat rectangle");
    let height = position(&s, &c[2][0]).dist(position(&s, &c[1][0]));
    assert!((height - 0.001).abs() < 1e-5, "{height}");
}

#[test]
fn a_circle_that_touches_a_line_through_its_centre_is_refused_with_both_relations() {
    let mut edits = line_edits(0, 0.0, 0.0, 20.0, 0.0);
    edits.extend(circle_edits(3, 8.0, 5.0, 3.0));
    edits.push(condition(Relation::PointOnCurve {
        point: created(3, 0),
        curve: created(2, 0),
    }));
    let (s, c) = build(&edits);
    let refused = s.edit(&[condition(Relation::Tangent {
        curve_a: named(&c[2][0]),
        curve_b: named(&c[4][0]),
    })]);
    let Err(SketchError::Overconstrained(names)) = refused else {
        panic!("{refused:?}");
    };
    assert!(names.len() == 2 && names.contains(&c[5][0]), "{names:?}");
}

#[test]
fn a_chamfer_set_as_long_as_its_side_is_refused_with_what_holds_the_side() {
    let (s, c) = build(&dimensioned_rectangle());
    // The sides at the corner are 20 and 8 long.
    let cut = SketchEdit::Chamfer {
        corner: named(&c[0][0]),
        first: named(&c[4][0]),
        size: ChamferSize::Equal { distance: 3.0 },
    };
    let (s, made) = s.edit(&[cut]).expect("the chamfer fits");
    let is_dimension = |name: &&Name| match s.object(name) {
        Ok(SketchObject::Constraint(id)) => s.constraint(id).constraint.value().is_some(),
        _ => false,
    };
    let distance = made[0].iter().find(is_dimension).expect("the distance of the chamfer");
    let set = |value| SketchEdit::SetValue {
        constraint: named(distance),
        value,
    };
    assert!(s.edit(&[set(7.5)]).is_ok(), "half a millimetre of the side is left");
    let refused = s.edit(&[set(8.0)]);
    let Err(SketchError::Overconstrained(names)) = refused else {
        panic!("{refused:?}");
    };
    assert!(
        names.contains(distance) && names.contains(&c[14][0]),
        "the height as well: {names:?}"
    );
}

#[test]
fn what_has_no_size_already_stays_editable_and_gets_one_again() {
    let (s, c) = line_with(condition(Relation::HorizontalLine { line: created(2, 0) }));
    // The pointer takes the end onto the start; the edit that ends the drag takes nothing from it.
    let dragged = s.drag(&c[1][0], Vec3::ZERO).expect("the end is free");
    let (s, _) = dragged.edit(&[]).expect("the drag ends");
    assert!(position(&s, &c[0][0]).dist(position(&s, &c[1][0])) < 1e-3);
    let (s, _) = s.add_point(Vec3::new(50.0, 50.0, 0.0)).expect("an edit elsewhere");
    let longer = dimension(Value::PointPointDistance {
        a: named(&c[0][0]),
        b: named(&c[1][0]),
        value: 7.0,
    });
    let (s, _) = s.edit(&[longer]).expect("it gets a length");
    assert!((position(&s, &c[0][0]).dist(position(&s, &c[1][0])) - 7.0).abs() < 1e-3);
}

#[test]
fn a_regeneration_and_the_opening_of_a_sketch_go_on_without_a_size() {
    let (s, c) = line_with(dimension(Value::PointPointDistance {
        a: created(0, 0),
        b: created(1, 0),
        value: 10.0,
    }));
    let length = |s: &Sketch| position(s, &c[0][0]).dist(position(s, &c[1][0]));
    let varied = s.solved_with_values(&[(c[3][0].clone(), 0.0)]).expect("it goes on");
    assert!(length(&varied) < 1e-3);
    let opened = varied.solve().expect("it opens");
    assert!(length(&opened) < 1e-3);
    let as_edited = s.edit(&[SketchEdit::SetValue {
        constraint: named(&c[3][0]),
        value: 25.0,
    }]);
    let varied = s.solved_with_values(&[(c[3][0].clone(), 25.0)]).expect("it goes on");
    let places = |s: &Sketch| s.points().map(|(_, p)| p.position).collect::<Vec<_>>();
    let as_edited = as_edited.expect("a line").0;
    assert_eq!(
        places(&varied),
        places(&as_edited),
        "the same solution where every entity keeps a size"
    );
    assert!(matches!(
        s.solved_with_values(&[(c[2][0].clone(), 1.0)]),
        Err(SketchError::WrongEntityKind(_))
    ));
}

/// A horizontal line of the length 10 from a fixed start at (0, 0), a line across at x = 20 with fixed ends, and the
/// names of what the edits made: the lines are of the edits 2 and 5, the length of edit 8.
fn line_short_of_another() -> (Sketch, Vec<Vec<Name>>) {
    let mut edits = line_edits(0, 0.0, 0.0, 10.0, 0.0);
    edits.extend(line_edits(3, 20.0, -5.0, 20.0, 5.0));
    edits.push(condition(Relation::Fix { point: created(0, 0) }));
    edits.push(condition(Relation::HorizontalLine { line: created(2, 0) }));
    edits.push(dimension(Value::PointPointDistance {
        a: created(0, 0),
        b: created(1, 0),
        value: 10.0,
    }));
    edits.push(condition(Relation::Fix { point: created(3, 0) }));
    edits.push(condition(Relation::Fix { point: created(4, 0) }));
    build(&edits)
}

#[test]
fn a_refused_extension_names_the_length_it_contradicts() {
    let (s, c) = line_short_of_another();
    let extend = SketchEdit::Extend {
        entity: named(&c[2][0]),
        end: named(&c[1][0]),
        target: named(&c[5][0]),
    };
    let refused = s.edit(&[extend]);
    let Err(SketchError::Against(names)) = refused else {
        panic!("{refused:?}");
    };
    assert!(names.contains(&c[8][0]), "the length: {names:?}");
    assert!(names.iter().all(|name| s.object(name).is_ok()), "{names:?}");
}

#[test]
fn a_refused_relation_is_named_with_what_is_in_its_way() {
    let (s, c) = line_short_of_another();
    // The end of the line put on the other one, as the extension does, but asked for as such.
    let on = condition(Relation::PointOnCurve {
        point: named(&c[1][0]),
        curve: named(&c[5][0]),
    });
    let refused = s.edit(&[on]);
    let Err(SketchError::Overconstrained(names)) = refused else {
        panic!("{refused:?}");
    };
    let (held, new): (Vec<Name>, Vec<Name>) = names.into_iter().partition(|name| s.object(name).is_ok());
    assert_eq!(new.len(), 1, "the relation of the edit: {new:?}");
    // The start, the direction and the length of the line, and both ends of the other one.
    assert_eq!(held, [6, 7, 8, 9, 10].map(|edit| c[edit][0].clone()));
}

#[test]
fn a_relation_that_is_free_of_the_rest_is_not_named_with_what_is_in_the_way() {
    let mut edits = dimensioned_rectangle();
    edits.extend(line_edits(edits.len(), 40.0, 0.0, 50.0, 3.0));
    let line = created(edits.len() - 1, 0);
    edits.push(condition(Relation::HorizontalLine { line }));
    let (s, c) = build(&edits);
    let beside = c.last().expect("the relation of the line beside")[0].clone();
    let height = dimension(Value::VerticalDistance {
        a: named(&c[1][0]),
        b: named(&c[2][0]),
        value: 9.0,
    });
    let refused = s.edit(&[height]);
    let Err(SketchError::Overconstrained(names)) = refused else {
        panic!("{refused:?}");
    };
    assert!(!names.contains(&beside), "{names:?}");
    // The height of the other side, which both horizontal sides carry over.
    for edit in [8, 10, 14] {
        assert!(names.contains(&c[edit][0]), "edit {edit}: {names:?}");
    }
}

#[test]
fn a_refusal_names_no_constraint_that_a_tool_made_in_the_refused_edit() {
    let (s, c) = build(&line_edits(0, 0.0, 0.0, 40.0, 9.0));
    let split = [SketchEdit::Split {
        entity: named(&c[2][0]),
        at: SplitPlace::Nearest(Vec3::new(20.0, 4.5, 0.0)),
    }];
    // The cut makes the constraint that holds its pieces on one line, which the user sees only once it is made.
    let (work, created) = s.edit(&split).expect("a line is cut");
    let (_, on_one_line) = work.constraints().next().expect("the pieces stay on one line");
    let own = on_one_line.name.clone();
    for refusal in [
        SketchError::Overconstrained(vec![own.clone()]),
        SketchError::NotConverged(Some(own.clone())),
    ] {
        assert_eq!(
            s.told(refusal, &work, &split, &created),
            SketchError::NotConverged(None)
        );
    }
    // One the sketch had before is named.
    let was = SketchError::NotConverged(Some(own));
    assert_eq!(work.told(was.clone(), &work, &[], &[]), was);
}
