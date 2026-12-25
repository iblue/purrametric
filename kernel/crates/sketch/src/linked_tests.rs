//! Tests of derivations held for good and for a time, and brought up to date a few at a time.

use pm_naming::{EntityKind, Name, Reference, Relation, Token};
use pm_numerics::Vec3;

use crate::constraint::ValueConstraint as V;
use crate::derivation::{DerivationKind, Derived, DerivedKey};
use crate::edit::{FIRST_YIELDED, SketchEdit, SketchRef};
use crate::entity::{EntityGeometry, LineEntity};
use crate::error::SketchError;
use crate::id::{DerivationId, SketchObject};
use crate::linked::Followed;
use crate::sketch::Sketch;
use crate::test_support::{SOLVED, build, created, dimension, model, named, position};

/// The key of the image of object `number` of the model.
fn key(number: u32) -> DerivedKey {
    DerivedKey::new(Token::Projected, vec![model(number)])
}

/// What converting edge `edge` between the vertices `from` and `to` yields, each with its place.
fn segment(edge: u32, from: (u32, Vec3), to: (u32, Vec3)) -> Derived {
    let mut derived = Derived::default();
    let start = derived.point(key(from.0), from.1);
    let end = derived.point(key(to.0), to.1);
    derived.entity(key(edge), EntityGeometry::Line(LineEntity { start, end }));
    derived
}

/// Edge 11 from vertex 1 to vertex 2 and edge 12 from vertex 2 to vertex 3, moved by `shift`: a corner at vertex 2.
fn corner(shift: Vec3) -> [Derived; 2] {
    let at = |x: f64, y: f64| Vec3::new(x, y, 0.0) + shift;
    [
        segment(11, (1, at(0.0, 0.0)), (2, at(40.0, 0.0))),
        segment(12, (2, at(40.0, 0.0)), (3, at(40.0, 30.0))),
    ]
}

/// The sources of the derivation of edge `number`.
fn source(number: u32) -> Vec<Reference> {
    vec![Reference::restore(EntityKind::Edge, model(number))]
}

/// Both edges converted, and a line of the user from the corner, 10 long.
fn on_the_corner() -> (Sketch, Vec<Vec<Name>>) {
    let [first, second] = corner(Vec3::ZERO);
    let convert = |number: u32, derived: Derived| SketchEdit::AddDerivation {
        kind: DerivationKind::Convert,
        sources: source(number),
        construction: true,
        derived,
    };
    let mut edits = vec![convert(11, first), convert(12, second)];
    edits.push(SketchEdit::AddPoint {
        position: Vec3::new(40.0, -10.0, 0.0),
    });
    let corner = created(0, FIRST_YIELDED + 2);
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: corner.clone(),
            end: created(2, 0),
        }),
        construction: false,
    });
    edits.push(dimension(V::PointPointDistance {
        a: corner,
        b: created(2, 0),
        value: 10.0,
    }));
    build(&edits)
}

/// The names as they are: what the model has is called as the sketch knows it.
fn same(had: &Name, now: &Name) -> Relation {
    match had == now {
        true => Relation::Same,
        false => Relation::Disjoint,
    }
}

fn ids(s: &Sketch) -> Vec<DerivationId> {
    s.derivations().map(|(id, _)| id).collect()
}

/// The ends of the line the derivation `of` yields from edge `number`, by the names of its points and their places.
fn ends(s: &Sketch, of: DerivationId, number: u32) -> [(Name, Vec3); 2] {
    let Some(SketchObject::Entity(line)) = s.image_of(of, Token::Projected, &model(number)) else {
        panic!("a line of edge {number}")
    };
    let EntityGeometry::Line(line) = &s.entity(line).geometry else {
        panic!("a line")
    };
    [line.start, line.end].map(|p| (s.point(p).name.clone(), s.point(p).position))
}

#[test]
fn held_and_followed_again_a_sketch_is_as_it_was() {
    let (sketch, names) = on_the_corner();
    let (held, followed) = sketch.held_where(|_| true);
    let expected = [(0, 11), (1, 12)].map(|(at, edge)| Followed {
        derivation: names[at][0].clone(),
        sources: source(edge),
    });
    assert_eq!(followed, expected);
    assert_eq!((held.sources().len(), held.live_derivations().count()), (0, 0));
    assert_eq!(
        held.points().count(),
        sketch.points().count(),
        "the corner stays one point"
    );
    assert_eq!(held.following(&followed).content(), sketch.content());
    // One that is gone or live is nobody's.
    let other = Followed {
        derivation: names[3][0].clone(),
        sources: source(11),
    };
    assert_eq!(sketch.following(&[other]).content(), sketch.content());
    let (untouched, none) = sketch.held_where(|_| false);
    assert_eq!((untouched.content(), none.len()), (sketch.content(), 0));
}

#[test]
fn a_derivation_held_alone_keeps_its_place_while_the_corner_goes_on_with_the_other() {
    let (sketch, names) = on_the_corner();
    let derivation = named(&names[0][0]);
    let hold = SketchEdit::HoldDerivation {
        derivation: derivation.clone(),
    };
    let (broken, created) = sketch.edit(std::slice::from_ref(&hold)).expect("solves");
    assert!(created[0].is_empty());
    let [first, second] = ids(&broken)[..] else {
        panic!("two derivations")
    };
    assert!(broken.derivation(first).held && !broken.derivation(second).held);
    assert_eq!(broken.points().count(), sketch.points().count() + 1, "two corners now");
    let (of_held, of_live) = (ends(&broken, first, 11), ends(&broken, second, 12));
    assert_ne!(of_held[1].0, of_live[0].0);
    assert_eq!(of_held[1].1, of_live[0].1);

    let shift = Vec3::new(5.0, 2.0, 0.0);
    let [_, moved] = corner(shift);
    let updated = broken.with_yields(&[(second, moved)], &same).expect("solves");
    assert_eq!(ends(&updated, first, 11), of_held, "what is held stays");
    let now = ends(&updated, second, 12);
    for (now, was) in now.iter().zip(&of_live) {
        assert!(now.1.dist(was.1 + shift) < SOLVED, "{now:?}, not {was:?} moved");
    }
    // The line of the user hangs on the corner that goes on.
    let hanging = position(&updated, &names[2][0]);
    assert!((hanging.dist(now[0].1) - 10.0).abs() < SOLVED, "{hanging:?}");
    // Broken is broken: it changes no longer.
    assert_eq!(
        updated.edit(&[hold]).err(),
        Some(SketchError::Held(names[0][0].clone()))
    );
    assert_eq!(
        updated
            .edit(&[SketchEdit::SetDerivationKind {
                derivation,
                kind: DerivationKind::Convert,
                derived: Derived::default()
            }])
            .err(),
        Some(SketchError::Held(names[0][0].clone()))
    );
}

#[test]
fn an_entity_two_derivations_share_is_one_of_each_when_one_is_held() {
    let [first, _] = corner(Vec3::ZERO);
    let convert = |construction: bool| SketchEdit::AddDerivation {
        kind: DerivationKind::Convert,
        sources: source(11),
        construction,
        derived: first.clone(),
    };
    let (sketch, names) = build(&[convert(true), convert(false)]);
    assert_eq!(sketch.entities().count(), 1);
    let hold = |at: usize| {
        let derivation = SketchRef::Name(names[at][0].clone());
        sketch
            .edit(&[SketchEdit::HoldDerivation { derivation }])
            .expect("solves")
            .0
    };
    for (at, own, others) in [(0, true, false), (1, false, true)] {
        let broken = hold(at);
        assert_eq!(
            (broken.entities().count(), broken.points().count()),
            (2, 5),
            "with the origin"
        );
        let of = ids(&broken);
        let construction = |id: DerivationId| {
            let [(_, e)] = broken
                .entities()
                .filter(|(_, e)| e.derivations == [id])
                .collect::<Vec<_>>()[..]
            else {
                panic!("an entity of its own")
            };
            e.construction
        };
        assert_eq!((construction(of[at]), construction(of[1 - at])), (own, others));
    }
}

#[test]
fn some_derivations_followed_again_leave_what_they_shared_with_those_that_stay_held() {
    let (sketch, names) = on_the_corner();
    let (held, followed) = sketch.held_where(|_| true);
    let one = held.following(&followed[1..]);
    let [first, second] = ids(&one)[..] else {
        panic!("two derivations")
    };
    assert!(one.derivation(first).held && !one.derivation(second).held);
    let [_, moved] = corner(Vec3::Y);
    let updated = one.with_yields(&[(second, moved)], &same).expect("solves");
    assert_eq!(ends(&updated, first, 11)[1].1, Vec3::new(40.0, 0.0, 0.0));
    assert!(ends(&updated, second, 12)[0].1.dist(Vec3::new(40.0, 1.0, 0.0)) < SOLVED);
    // What a derivation no longer yields although the user hangs on it is lost, and says so.
    let lost = one.with_yields(&[(second, Derived::default())], &same);
    assert_eq!(
        lost.err(),
        Some(SketchError::Lost(vec![names[0][FIRST_YIELDED + 2].clone()]))
    );
}

#[test]
fn a_derivation_is_in_place_while_what_it_yields_lies_where_the_sketch_has_it() {
    let (sketch, _) = on_the_corner();
    let [first, second] = ids(&sketch)[..] else {
        panic!("two derivations")
    };
    let [one, other] = corner(Vec3::ZERO);
    assert!(sketch.is_in_place(first, &one) && sketch.is_in_place(second, &other));
    assert!(!sketch.is_in_place(first, &other), "other objects");
    assert!(!sketch.is_in_place(first, &corner(Vec3::Y)[0]), "elsewhere");
    let mut more = one.clone();
    more.point(key(3), Vec3::ZERO);
    assert!(!sketch.is_in_place(first, &more) && !sketch.is_in_place(first, &Derived::default()));
}
