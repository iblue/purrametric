//! Tests of the numbers of instances that follow expressions: that other numbers change nothing but themselves until
//! the sketch is solved next, that the instances are then those of the numbers, whatever the numbers were in between,
//! and what is refused.

use pm_expression::Expression;
use pm_naming::{Name, Token};
use pm_numerics::Vec3;

use crate::constraint::{Constraint, ValueConstraint as V};
use crate::content::SketchContent;
use crate::edit::{SketchEdit, SketchRef};
use crate::entity::{EntityGeometry, LineEntity};
use crate::error::SketchError;
use crate::id::{EntityId, PatternId, SketchObject};
use crate::pattern::{
    LinearStep, MAX_PATTERN_INSTANCES, PatternDirection, PatternExpressions, PatternNumbers, PatternSpec, Spacing,
    StepSpec,
};
use crate::pattern_tests::{about, add, change, edited, instance, instances, kept_row, repeated, row};
use crate::sketch::Sketch;
use crate::test_support::{Nowhere, SOLVED, circle, created, empty, line, named, point};

/// The expression of a text.
fn expression(text: &str) -> Expression {
    Expression::parse(text).expect("an expression")
}

/// What the numbers of a pattern follow, by the texts.
fn follows(first: Option<&str>, second: Option<&str>) -> PatternExpressions {
    PatternExpressions {
        first: first.map(expression),
        second: second.map(expression),
        distance: None,
    }
}

/// The sketch with the pattern following these expressions.
fn following(s: &Sketch, id: PatternId, expressions: PatternExpressions) -> Sketch {
    s.with_pattern_expressions(&[(s.pattern(id).name.clone(), expressions)])
        .expect("numbers the pattern has")
}

/// The sketch with other numbers of the pattern, as the variables of the part give them.
fn counted(s: &Sketch, id: PatternId, counts: (u32, u32)) -> Sketch {
    with_counts(s, &s.pattern(id).name, counts).expect("numbers of instances")
}

/// The sketch with other numbers of instances of the pattern of this name, which keeps its distance if it has one.
fn with_counts(s: &Sketch, pattern: &Name, counts: (u32, u32)) -> Result<Sketch, SketchError> {
    let id = s.pattern_id(pattern)?;
    let numbers = PatternNumbers {
        counts,
        ..s.pattern(id).layout.numbers()
    };
    s.with_pattern_numbers(&[(pattern.clone(), numbers)])
}

/// The sketch as its feature regenerates it.
fn regenerated(s: &Sketch) -> Sketch {
    s.with_derived(&[], &Nowhere).expect("the sketch solves")
}

/// The sketch after other values of the variables gave the pattern named `pattern` other numbers, solved, checked: the
/// numbers alone change until then, so that with those it had it is the sketch it was, and it is read as it is stored.
///
/// # Errors
/// Those of [`Sketch::with_pattern_numbers`] and of the solve.
pub(crate) fn recounted(s: &Sketch, pattern: &Name, counts: (u32, u32)) -> Result<Sketch, SketchError> {
    let id = s.pattern_id(pattern).expect("a pattern of the sketch");
    let fresh = with_counts(s, pattern, counts)?;
    assert_eq!(fresh.pattern(id).layout.counts(), counts);
    let back = counted(&fresh, id, s.pattern(id).layout.counts());
    assert_eq!(back.content(), s.content());
    let stored = following(&fresh, id, follows(Some("=n"), None));
    let read = Sketch::from_content(s.name().clone(), *s.frame(), stored.content());
    assert_eq!(read.map(|read| read.content()), Ok(stored.content()));
    fresh.edit(&[]).map(|(after, _)| after)
}

/// Other numbers for a pattern with one direction or two, few enough for a random sequence.
pub(crate) fn other_counts(s: &Sketch, pattern: &Name, [first, second]: [u32; 2]) -> (u32, u32) {
    let id = s.pattern_id(pattern).expect("a pattern of the sketch");
    let has_second = s.pattern(id).layout.steps().count() > 1;
    (1 + first, if has_second { 1 + second } else { 1 })
}

/// Everything of the sketch by name, in the order of the names.
fn by_name(s: &Sketch) -> SketchContent {
    let mut content = s.content();
    content.points.sort_by(|a, b| a.name.cmp(&b.name));
    content.entities.sort_by(|a, b| a.name.cmp(&b.name));
    content.constraints.sort_by(|a, b| a.name.cmp(&b.name));
    content
}

/// Checks that the two sketches have the same objects under the same names, their points at the same places.
fn assert_same(a: &Sketch, b: &Sketch, case: &str) {
    let (mut a, b) = (by_name(a), by_name(b));
    assert_eq!(a.points.len(), b.points.len(), "{case}");
    for (p, q) in a.points.iter_mut().zip(&b.points) {
        assert_eq!(p.name, q.name, "{case}");
        assert!(p.position.dist(q.position) <= SOLVED, "{case}: {:?}", p.name);
        p.position = q.position;
    }
    assert_eq!(a, b, "{case}");
}

/// A slanted line and a circle beside it.
fn seeds(s: &mut Sketch) -> [EntityId; 2] {
    let ends = [point(s, 1.0, 1.0), point(s, 6.0, 3.0)];
    let center = point(s, 3.0, 8.0);
    [line(s, ends[0], ends[1]), circle(s, center, 1.5)]
}

/// The distance from the origin to the centre of the instance `index` of `circle`, as an edit.
fn distance_to(s: &Sketch, circle: EntityId, index: (u32, u32)) -> SketchEdit {
    let copy = instance(s, circle, index).expect("the instance");
    let center = *s.entity(copy).geometry.center().expect("a circle has a centre");
    let (a, b) = (s.origin(), center);
    SketchEdit::AddConstraint {
        constraint: Constraint::Value(V::PointPointDistance {
            a: named(&s.point(a).name),
            b: named(&s.point(b).name),
            value: s.point(a).position.dist(s.point(b).position),
        }),
    }
}

#[test]
fn another_number_changes_nothing_else_until_the_sketch_is_solved_again() {
    let mut s = empty();
    let seeds = seeds(&mut s);
    let (s, id) = repeated(&s, &seeds, row(20.0, 5));
    let s = following(&s, id, follows(Some("=n"), None));
    for count in [1, 3, 5, 8] {
        let set = counted(&s, id, (count, 1));
        assert_eq!(set.pattern(id).layout.counts(), (count, 1));
        assert_eq!(set.pattern(id).expressions, follows(Some("=n"), None));
        let (mut had, has) = (s.content(), set.content());
        had.patterns[0].layout = has.patterns[0].layout.clone();
        assert_eq!(had, has, "{count}");
        assert_eq!(instances(&regenerated(&set)).len(), 2 * (count as usize - 1));
    }
}

#[test]
fn the_instances_are_those_an_edit_of_the_number_makes() {
    let mut s = empty();
    let seeds = seeds(&mut s);
    let center = point(&mut s, -20.0, -10.0);
    let whole = |count| PatternSpec::Linear {
        first: PatternDirection {
            step: StepSpec::New(LinearStep {
                along: None,
                reverse: false,
                distance: 60.0,
            }),
            spacing: Spacing::Whole,
            count,
        },
        second: None,
    };
    type Layout = Box<dyn Fn(u32) -> PatternSpec<SketchRef, SketchRef>>;
    let layouts: [(&str, Layout); 4] = [
        ("one after the other", Box::new(|count| row(20.0, count))),
        ("over the whole row", Box::new(whole)),
        ("by an angle", {
            let s = s.clone();
            Box::new(move |count| about(&s, center, count, Some(0.4)))
        }),
        ("over the full turn", {
            let s = s.clone();
            Box::new(move |count| about(&s, center, count, None))
        }),
    ];
    for (case, layout) in layouts {
        let (made, id) = repeated(&s, &seeds, layout(4));
        let made = following(&made, id, follows(Some("=n"), None));
        for count in [1, 2, 3, 6, 9] {
            let case = format!("{case}, {count}");
            let regenerated = regenerated(&counted(&made, id, (count, 1)));
            let (fresh, fresh_id) = repeated(&s, &seeds, layout(count));
            assert_same(
                &regenerated,
                &following(&fresh, fresh_id, follows(Some("=n"), None)),
                &case,
            );
        }
    }
}

#[test]
fn a_grid_takes_both_numbers_at_once() {
    let mut s = empty();
    let seeds = seeds(&mut s);
    let direction = |distance: f64, count: u32| PatternDirection {
        step: StepSpec::New(LinearStep {
            along: None,
            reverse: false,
            distance,
        }),
        spacing: Spacing::Step,
        count,
    };
    let grid = PatternSpec::Linear {
        first: direction(20.0, 100),
        second: Some(direction(30.0, 2)),
    };
    let (s, id) = repeated(&s, &seeds[..1], grid);
    let s = following(&s, id, follows(Some("=n"), Some("=rows")));
    // Each number alone would make too many with the other one as it was.
    let after = regenerated(&counted(&s, id, (3, 300)));
    assert_eq!(instances(&after).len(), 3 * 300 - 1);
    assert!(instance(&after, seeds[0], (3, 300)).is_some());
    assert!(instance(&after, seeds[0], (4, 1)).is_none());
}

#[test]
fn what_stands_on_an_instance_is_there_again_when_the_number_grows_back() {
    let mut s = empty();
    let seeds = seeds(&mut s);
    let (s, id) = repeated(&s, &seeds, row(20.0, 5));
    let s = following(&s, id, follows(Some("=n"), None));
    let s = edited(&s, distance_to(&s, seeds[1], (5, 1)));
    // A line of the user ends on the last instance.
    let end = {
        let copy = instance(&s, seeds[0], (5, 1)).expect("the last line");
        s.entity(copy).geometry.line().end
    };
    let (s, _) = s
        .edit(&[
            SketchEdit::AddPoint {
                position: s.point(end).position + Vec3::new(0.0, 9.0, 0.0),
            },
            SketchEdit::AddEntity {
                geometry: EntityGeometry::Line(LineEntity {
                    start: named(&s.point(end).name),
                    end: created(0, 0),
                }),
                construction: false,
            },
        ])
        .expect("the line is drawn");
    let fewer = counted(&s, id, (3, 1));
    let shown = regenerated(&fewer);
    assert_eq!(
        shown.constraints().count() + 1,
        s.constraints().count(),
        "the dimension went"
    );
    assert_eq!(
        shown.entities().filter(|(_, e)| e.instance.is_none()).count(),
        s.entities().filter(|(_, e)| e.instance.is_none()).count(),
        "the line of the user stays"
    );
    // The number went down and up again, or it never changed: the same sketch.
    let back = counted(&counted(&fewer, id, (9, 1)), id, (5, 1));
    assert_eq!(back.content(), s.content());
    assert_same(&regenerated(&back), &regenerated(&s), "back at 5");
}

#[test]
fn a_sketch_whose_number_changed_is_stored_as_it_is_and_regenerates_the_same() {
    let mut s = empty();
    let seeds = seeds(&mut s);
    let (s, id) = repeated(&s, &seeds, row(20.0, 5));
    let s = following(&s, id, follows(Some("=n"), None));
    let s = edited(&s, distance_to(&s, seeds[1], (5, 1)));
    let read = |s: &Sketch| Sketch::from_content(s.name().clone(), *s.frame(), s.content());
    for count in [2, 5, 7] {
        let set = counted(&s, id, (count, 1));
        let opened = read(&set).expect("a content the sketch gave");
        assert_eq!(opened.content(), set.content(), "{count}");
        assert_same(&regenerated(&opened), &regenerated(&set), &format!("{count}, opened"));
    }
    // Without an expression no number changes but by an edit, and what is stored is brought up to date at once.
    let plain = counted(&following(&s, id, PatternExpressions::default()), id, (2, 1));
    let opened = read(&plain).expect("a content the sketch gave");
    assert_eq!(instances(&opened).len(), 2);
}

#[test]
fn an_edit_gives_the_numbers_their_expressions_and_takes_them() {
    let mut s = empty();
    let seeds = seeds(&mut s);
    let (s, _) = s.edit(&[]).expect("the sketch solves");
    let SketchEdit::AddPattern {
        seeds, layout, skipped, ..
    } = add(&s, &seeds, row(20.0, 4))
    else {
        unreachable!("the edit makes a pattern");
    };
    let s = edited(
        &s,
        SketchEdit::AddPattern {
            seeds,
            layout,
            expressions: follows(Some("=n+1"), None),
            skipped,
        },
    );
    let (id, pattern) = s.patterns().next().expect("the pattern");
    assert_eq!(pattern.expressions, follows(Some("=n+1"), None));
    // An edit of something else leaves it.
    let named_after = edited(&s, distance_to(&s, pattern.seeds[1], (2, 1)));
    assert_eq!(named_after.pattern(id).expressions, follows(Some("=n+1"), None));
    // A number that is given without one stops following it.
    let typed = edited(&s, change(&s, kept_row(6), &[]));
    assert_eq!(typed.pattern(id).expressions, PatternExpressions::default());
    assert_eq!(typed.pattern(id).layout.counts(), (6, 1));
}

#[test]
fn numbers_and_expressions_a_pattern_cannot_have_are_refused() {
    let mut s = empty();
    let seeds = seeds(&mut s);
    let (s, id) = repeated(&s, &seeds, row(20.0, 5));
    let own = s.pattern(id).name.clone();
    let line = s.entity(seeds[0]).name.clone();
    let unknown = Name::numbered(None, Token::LinearPattern, 99);
    let count = |count| {
        Some(SketchError::InstanceCount {
            count,
            limit: MAX_PATTERN_INSTANCES,
        })
    };
    let set = |name: &Name, counts| with_counts(&s, name, counts).err();
    assert_eq!(set(&own, (0, 1)), count(0));
    assert_eq!(
        set(&own, (MAX_PATTERN_INSTANCES + 1, 1)),
        count(u64::from(MAX_PATTERN_INSTANCES) + 1)
    );
    assert_eq!(set(&own, (MAX_PATTERN_INSTANCES, 1)), None);
    assert_eq!(set(&line, (2, 1)), Some(SketchError::WrongEntityKind(line.clone())));
    assert_eq!(set(&unknown, (2, 1)), Some(SketchError::Unknown(unknown.clone())));
    let follow = |name: &Name, expressions| s.with_pattern_expressions(&[(name.clone(), expressions)]).err();
    let both = follows(Some("=n"), Some("=rows"));
    assert_eq!(
        follow(&own, both.clone()),
        Some(SketchError::WrongEntityKind(own.clone()))
    );
    assert_eq!(
        follow(&line, follows(Some("=n"), None)),
        Some(SketchError::WrongEntityKind(line.clone()))
    );
    assert_eq!(
        follow(&unknown, PatternExpressions::default()),
        Some(SketchError::Unknown(unknown))
    );
    // The same in a content.
    let mut content = s.content();
    content.patterns[0].expressions = both;
    assert_eq!(
        Sketch::from_content(s.name().clone(), *s.frame(), content).err(),
        Some(SketchError::WrongEntityKind(own))
    );
}

#[test]
fn a_sketch_that_opens_for_repair_has_the_instances_of_its_numbers() {
    let mut s = empty();
    let seeds = seeds(&mut s);
    let (s, id) = repeated(&s, &seeds, row(20.0, 5));
    let s = following(&s, id, follows(Some("=n"), None));
    let s = edited(&s, distance_to(&s, seeds[1], (5, 1)));
    for (count, constraints) in [(3, 1), (7, 0)] {
        let shown = counted(&s, id, (count, 1)).with_instances_up_to_date();
        assert_eq!(instances(&shown).len(), 2 * (count as usize - 1));
        assert_eq!(shown.constraints().count() + constraints, s.constraints().count());
        // The seed is where it was: nothing is solved.
        for &seed in &seeds {
            for p in s.entity(seed).geometry.points() {
                assert_eq!(shown.point(p).position, s.point(p).position);
            }
        }
    }
    // Up to date already, and without a pattern, it is the same sketch.
    assert_eq!(s.with_instances_up_to_date().content(), s.content());
    assert_eq!(empty().with_instances_up_to_date().content(), empty().content());
    let object = s.object(&s.pattern(id).name);
    assert_eq!(object, Ok(SketchObject::Pattern(id)));
}
