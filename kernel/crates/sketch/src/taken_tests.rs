//! Tests of what a sketch takes from outside: an object of the model is taken once, and what the sketch has of it goes
//! on however it is called and whatever becomes of it.

use std::f64::consts::TAU;
use std::sync::Arc;

use pm_geometry::{Circle, Curve, CurveEval, Frame, Line};
use pm_naming::{
    EntityKind, Evidence, FIRST_NUMBER, Key, Link, LinkKind, NO_RANK, Name, NameBody, Reference, SplitGroup, Token,
};
use pm_numerics::{Box3, LINEAR_RESOLUTION, Vec3};

use crate::constraint::{GeometricConstraint as G, ValueConstraint as V};
use crate::derivation::{DerivationKind, Derived, DerivedKey, OffsetSides, Wholes};
use crate::edit::{FIRST_YIELDED, SketchEdit, SketchRef};
use crate::entity::{
    ArcEntity, CircleEntity, EllipseEntity, EntityGeometry, FixedCurveEntity, LineEntity, PointEntity,
};
use crate::error::SketchError;
use crate::id::{EntityId, SketchObject};
use crate::pattern::{LinearStep, PatternDirection, PatternSpec, Spacing, StepSpec};
use crate::sketch::Sketch;
use crate::taken::SourceInUse;
use crate::test_support::{
    Mantle, Nowhere, SOLVED, build, condition, created, dimension, line_edits, named, position, sketch_name,
};

/// Face `number` of the model.
fn face(number: u32) -> Name {
    let creator = Name::numbered(None, Token::Extrude, 1);
    Name::created(creator, Token::Side, vec![Name::numbered(None, Token::Import, number)])
}

/// Piece `number` of face `of` after Extrude 2 cut it.
fn piece(of: u32, number: u32) -> Name {
    let key = Key {
        evidence: Evidence::Stored(vec![number]),
        rank: NO_RANK,
        ambiguous: false,
    };
    let cut = Name::numbered(None, Token::Extrude, 2);
    Name::linked(face(of), Link::new(LinkKind::Piece, cut, key, None))
}

fn edge(a: Name, b: Name) -> Name {
    Name::edge(vec![a, b])
}

/// Face 1 as the first of two of its name, told from the other by where they lay: `at` along x and 5 beside that.
fn first_of_two(at: f64) -> Name {
    let member = |x: f64| Box3::new(Vec3::new(at + x, 0.0, 0.0), Vec3::new(at + x + 1.0, 1.0, 1.0));
    let alike = vec![Evidence::Around(Vec::new()); 2];
    let group = Arc::new(SplitGroup::ranked(alike, vec![member(0.0), member(5.0)]));
    let cut = Name::numbered(None, Token::Extrude, 2);
    Name::linked(
        face(1),
        Link::new(LinkKind::Twin, cut, group.keys()[0].clone(), Some(group)),
    )
}

/// Vertex `number` of the model.
fn corner(number: u32) -> Name {
    Name::numbered(None, Token::Import, number)
}

fn projected(source: Name) -> DerivedKey {
    DerivedKey::new(Token::Projected, vec![source])
}

/// The projection of an edge named `name` as the line from vertex `a` to vertex `b`, each with its place.
fn projected_line(name: &Name, a: (&Name, Vec3), b: (&Name, Vec3)) -> Derived {
    let mut derived = Derived::default();
    let start = derived.point(projected(a.0.clone()), a.1);
    let end = derived.point(projected(b.0.clone()), b.1);
    derived.entity(projected(name.clone()), EntityGeometry::Line(LineEntity { start, end }));
    derived
}

/// The projection of a vertex named `name` at `at`.
fn projected_point(name: &Name, at: Vec3) -> Derived {
    let mut derived = Derived::default();
    derived.point(projected(name.clone()), at);
    derived
}

/// The edit that converts `source`, which yields `derived`.
fn convert(kind: EntityKind, source: &Name, construction: bool, derived: Derived) -> SketchEdit {
    SketchEdit::AddDerivation {
        kind: DerivationKind::Convert,
        sources: vec![Reference::restore(kind, source.clone())],
        construction,
        derived,
    }
}

fn x(x: f64) -> Vec3 {
    Vec3::new(x, 0.0, 0.0)
}

/// The edge between faces 1 and 2 from vertex 1 at the origin to vertex 2 at (40, 0), and both vertices.
fn front() -> (Name, Name, Name, Derived) {
    let (name, a, b) = (edge(face(1), face(2)), corner(1), corner(2));
    let derived = projected_line(&name, (&a, x(0.0)), (&b, x(40.0)));
    (name, a, b, derived)
}

/// The number of points of the sketch besides its origin.
fn points(s: &Sketch) -> usize {
    s.points().count() - 1
}

#[test]
fn a_vertex_and_an_edge_that_ends_at_it_share_the_point_in_either_order() {
    let (name, _, b, derived) = front();
    let edges = convert(EntityKind::Edge, &name, true, derived);
    let vertices = convert(EntityKind::Vertex, &b, true, projected_point(&b, x(40.0)));
    for (edits, line, point) in [([edges.clone(), vertices.clone()], 0, 1), ([vertices, edges], 1, 0)] {
        let (s, c) = build(&edits);
        assert_eq!((points(&s), s.entities().count()), (2, 1), "one point per vertex");
        // The name of the vertex's point is reported for both, the one it got first.
        let vertex = &c[point][FIRST_YIELDED];
        assert!(c[line][FIRST_YIELDED + 1..].contains(vertex), "{c:?}");
        let id = s.point_id(vertex).expect("a point");
        assert_eq!(s.point(id).derivations.len(), 2);
        let ends = s.named_geometry(s.entity_id(&c[line][FIRST_YIELDED]).expect("a line"));
        assert_eq!(ends.line().end, *vertex, "the edge ends at the point of the vertex");
        // It goes with the last of the two, and keeps its name until then.
        for first in [point, line] {
            let remove = |s: &Sketch, which: usize| {
                let derivation = named(&c[which][0]);
                s.edit(&[SketchEdit::RemoveDerivation { derivation }])
                    .expect("solves")
                    .0
            };
            let one_left = remove(&s, first);
            assert_eq!(one_left.point_id(vertex), Ok(id));
            assert_eq!(points(&one_left), if first == point { 2 } else { 1 });
            assert_eq!(points(&remove(&one_left, point + line - first)), 0);
        }
    }
}

#[test]
fn an_edge_taken_alone_and_with_its_face_is_one_line_which_bounds_regions_as_long_as_one_takes_it_so() {
    let (name, _, _, derived) = front();
    let mut edits = vec![
        convert(EntityKind::Edge, &name, true, derived.clone()),
        convert(EntityKind::Face, &face(1), false, derived),
    ];
    // A line of the user relates to it.
    edits.extend(line_edits(2, 5.0, 3.0, 9.0, 4.0));
    edits.push(condition(G::Parallel {
        line_a: created(4, 0),
        line_b: created(0, FIRST_YIELDED),
    }));
    let (s, c) = build(&edits);
    assert_eq!(c[0][1..], c[1][1..], "the same objects");
    let line = s.entity_id(&c[0][FIRST_YIELDED]).expect("a line");
    assert!(!s.entity(line).construction);
    let removed = |which: usize| {
        let derivation = named(&c[which][0]);
        s.edit(&[SketchEdit::RemoveDerivation { derivation }])
            .expect("solves")
            .0
    };
    for (left, construction) in [(removed(1), true), (removed(0), false)] {
        assert_eq!(left.entity(line).construction, construction);
        assert_eq!(left.constraints().count(), 1, "what relates to it stays");
    }
    // Deleting the line means the derivation that takes just it, not the face with all its edges.
    let of = s.derivation_of(SketchObject::Entity(line)).expect("two derivations");
    assert_eq!(s.derivation(of).name, c[0][0]);
    let (user, _) = s.points().find(|(_, p)| !p.is_taken()).expect("a point of the user");
    assert_eq!(s.derivation_of(SketchObject::Point(user)), None);
}

#[test]
fn an_offset_and_what_lies_elsewhere_are_objects_of_their_own() {
    let (name, _, b, derived) = front();
    let offset = SketchEdit::AddDerivation {
        kind: DerivationKind::offset(1.0, OffsetSides::AwayFromAreas).expect("a distance"),
        sources: vec![Reference::restore(EntityKind::Edge, name.clone())],
        construction: true,
        derived: derived.clone(),
    };
    let (s, _) = build(&[convert(EntityKind::Edge, &name, true, derived.clone()), offset]);
    assert_eq!((points(&s), s.entities().count()), (4, 2), "an offset shares nothing");
    let apart = projected_point(&b, x(40.0) + Vec3::Y * (2.0 * LINEAR_RESOLUTION));
    let (s, _) = build(&[
        convert(EntityKind::Edge, &name, true, derived),
        convert(EntityKind::Vertex, &b, true, apart),
    ]);
    assert_eq!(
        points(&s),
        3,
        "the vertex at another place, as on another turn of a flat"
    );
}

#[test]
fn what_two_derivations_put_at_different_places_parts() {
    let (name, a, b, derived) = front();
    let (s, c) = build(&[
        convert(EntityKind::Edge, &name, true, derived),
        convert(EntityKind::Vertex, &b, true, projected_point(&b, x(40.0))),
    ]);
    let moved = projected_line(&name, (&a, x(0.0)), (&b, x(50.0)));
    let now = s
        .with_derived(&[moved, projected_point(&b, x(45.0))], &Nowhere)
        .expect("solves");
    assert_eq!(points(&now), 3);
    let line = now.named_geometry(now.entity_id(&c[0][FIRST_YIELDED]).expect("the line"));
    assert!(position(&now, &line.line().end).coincides(x(50.0), SOLVED));
    // And comes together again where it lies at one place.
    let again = projected_line(&name, (&a, x(0.0)), (&b, x(50.0)));
    let now = s
        .with_derived(&[again, projected_point(&b, x(50.0))], &Nowhere)
        .expect("solves");
    assert_eq!(points(&now), 2);
}

#[test]
fn what_a_copy_holds_is_not_shared_with_what_follows_the_model() {
    let (_, _, b, _) = front();
    let vertex = convert(EntityKind::Vertex, &b, true, projected_point(&b, x(40.0)));
    let (s, _) = build(std::slice::from_ref(&vertex));
    let (content, _) = s.copy_content();
    let copy = Sketch::from_content(s.name().clone(), *s.frame(), content).expect("builds");
    let (both, _) = copy.edit(&[vertex]).expect("solves");
    assert_eq!(points(&both), 2, "one that stays and one that moves");
}

/// The line of [`front`], a free point dimensioned 5 from it and a line of the user from its end; the names of the
/// line, of its end, of the free point and of the dimension.
fn related() -> (Sketch, [Name; 4]) {
    let (name, _, _, derived) = front();
    let mut edits = vec![convert(EntityKind::Edge, &name, true, derived)];
    edits.push(SketchEdit::AddPoint {
        position: Vec3::new(10.0, 4.0, 0.0),
    });
    edits.push(dimension(V::PointLineDistance {
        point: created(1, 0),
        line: created(0, FIRST_YIELDED),
        value: 5.0,
    }));
    edits.push(SketchEdit::AddPoint {
        position: Vec3::new(44.0, 9.0, 0.0),
    });
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(0, FIRST_YIELDED + 2),
            end: created(3, 0),
        }),
        construction: false,
    });
    let (s, c) = build(&edits);
    let names = [&c[0][1], &c[0][3], &c[1][0], &c[2][0]].map(Name::clone);
    (s, names)
}

#[test]
fn an_object_goes_on_under_the_names_its_source_has_now() {
    let (s, [line, end, point, _]) = related();
    let (line_id, end_id) = (s.entity_id(&line).expect("a line"), s.point_id(&end).expect("a point"));
    // Face 1 is cut elsewhere: the edge is one of its first piece now, and lies 2 higher.
    let (name, a, b, _) = front();
    let now_name = edge(piece(1, 1), face(2));
    let up = |p: Vec3| p + Vec3::Y * 2.0;
    let moved = projected_line(&now_name, (&a, up(x(0.0))), (&b, up(x(40.0))));
    let now = s.with_derived(&[moved], &Nowhere).expect("the edge is still there");
    assert_eq!(now.object(&line), Err(SketchError::Unknown(line.clone())));
    let entity = now.entity(line_id);
    let text = entity.name.to_text();
    assert_eq!(
        text,
        format!("Sketch 1 / Convert 1 · Projected({})", now_name.to_text())
    );
    assert_eq!(now.entity_id(&entity.name), Ok(line_id));
    assert_eq!(now.point_id(&end), Ok(end_id), "the vertex kept its name");
    assert!(
        (position(&now, &point).y - 7.0).abs() < SOLVED,
        "the dimension goes along"
    );
    assert_eq!(
        now.analysis(),
        &crate::analysis::analyze_stored(&now),
        "known by the new name"
    );
    // The sketch takes the new name over only where the caller says that it means the same edge.
    assert!(s.refreshed(&now, |_, _| false).is_none());
    let refreshed = s.refreshed(&now, |had, now| *had == line && *now == entity.name);
    let refreshed = refreshed.expect("another name");
    assert_eq!(refreshed.entity_id(&entity.name), Ok(line_id));
    assert_eq!(refreshed.point_id(&end), Ok(end_id));
    assert_eq!(
        position(&refreshed, &point),
        position(&s, &point),
        "nothing but the name changes"
    );
    // An edge of other faces is another edge.
    let other = projected_line(&edge(face(1), face(3)), (&a, x(0.0)), (&b, x(40.0)));
    assert_eq!(
        s.with_derived(&[other], &Nowhere).err(),
        Some(SketchError::Lost(vec![line]))
    );
    let _ = name;
}

#[test]
fn an_object_keeps_its_name_with_the_evidence_its_source_has_now() {
    let (a, b) = (corner(1), corner(2));
    let of = |at: f64| edge(first_of_two(at), face(2));
    let yielded = |at: f64| projected_line(&of(at), (&a, x(at)), (&b, x(at + 1.0)));
    let edges = convert(EntityKind::Edge, &of(0.0), false, yielded(0.0));
    let (s, made) = build(&[edges]);
    let line = &made[0][1];
    let evidence = |s: &Sketch| {
        let name = &s.entity(s.entity_id(line).expect("the same name")).name;
        [0.0, 3.0].map(|at| match name.body() {
            NameBody::Created { sources, .. } => sources[0].tells_the_same_as(&of(at)),
            _ => panic!("the name of a line taken from an edge"),
        })
    };
    assert_eq!(evidence(&s), [true, false]);
    let now = s
        .with_derived(&[yielded(3.0)], &Nowhere)
        .expect("the edge is still there");
    assert_eq!(evidence(&now), [false, true]);
    // The stored sketch takes the evidence over where the caller says so, once.
    assert!(s.refreshed(&now, |_, _| false).is_none());
    let refreshed = s.refreshed(&now, |_, _| true).expect("other evidence");
    assert_eq!(evidence(&refreshed), [false, true]);
    assert_eq!(position(&refreshed, &made[0][2]), position(&s, &made[0][2]));
    assert!(refreshed.refreshed(&now, |_, _| true).is_none());
}

#[test]
fn the_end_of_a_converted_edge_goes_on_with_the_edge() {
    let (name, a, b, derived) = front();
    let edges = convert(EntityKind::Edge, &name, false, derived.clone());
    let from_the_end = |from: SketchRef| {
        let end = Vec3::new(44.0, 9.0, 0.0);
        let geometry = |start| {
            EntityGeometry::Line(LineEntity {
                start,
                end: created(1, 0),
            })
        };
        [
            SketchEdit::AddPoint { position: end },
            SketchEdit::AddEntity {
                geometry: geometry(from),
                construction: false,
            },
        ]
    };
    let mut edits = vec![edges.clone()];
    edits.extend(from_the_end(created(0, FIRST_YIELDED + 2)));
    let (s, c) = build(&edits);
    let start_of = |s: &Sketch, line: &Name| {
        let line = s.named_geometry(s.entity_id(line).expect("the line"));
        (position(s, &line.line().start), line.line().start.clone())
    };
    // The corner at the end is cut off: the edge ends at vertex 5 now, and then at both ends elsewhere.
    let (c5, c6) = (corner(5), corner(6));
    let cut = projected_line(&name, (&a, x(0.0)), (&c5, x(38.0)));
    let both = projected_line(&name, (&c6, x(3.0)), (&c5, x(38.0)));
    for now in [&cut, &both] {
        let now = s
            .with_derived(std::slice::from_ref(now), &Nowhere)
            .expect("the edge ends there");
        let (at, end) = start_of(&now, &c[2][0]);
        assert!(at.coincides(x(38.0), SOLVED));
        assert_eq!(
            end.to_text(),
            format!("Sketch 1 / Convert 1 · Projected({})", c5.to_text())
        );
        assert_eq!(points(&now), 3, "two ends and the point of the user");
        // The corner comes back, also after an edit in between.
        for stored in [&s, &now.edit(&[]).expect("solves").0] {
            let back = stored
                .with_derived(std::slice::from_ref(&derived), &Nowhere)
                .expect("solves");
            assert!(start_of(&back, &c[2][0]).0.coincides(x(40.0), SOLVED));
        }
    }
    // The same edge named the other way around keeps its ends apart.
    let turned = projected_line(&name, (&c5, x(38.0)), (&a, x(0.0)));
    let now = s.with_derived(&[turned], &Nowhere).expect("the edge ends there");
    assert!(start_of(&now, &c[2][0]).0.coincides(x(38.0), SOLVED));
    // Seen end on, the edge is one point, which stays whichever of its vertices is left.
    let seen_end_on = |vertex: &Name| {
        let mut derived = projected_point(vertex, x(7.0));
        derived.entity(projected(name.clone()), EntityGeometry::Point(PointEntity { point: 0 }));
        derived
    };
    let mut edits = vec![convert(EntityKind::Edge, &name, false, seen_end_on(&b))];
    edits.extend(from_the_end(created(0, FIRST_YIELDED + 1)));
    let (end_on, c_end_on) = build(&edits);
    let now = end_on
        .with_derived(&[seen_end_on(&c5)], &Nowhere)
        .expect("the image is there");
    assert!(start_of(&now, &c_end_on[2][0]).0.coincides(x(7.0), SOLVED));
    // Where the vertex was taken for itself, the point stays with it, and goes with it.
    let vertices = convert(EntityKind::Vertex, &b, true, projected_point(&b, x(40.0)));
    let mut edits = vec![vertices];
    edits.extend(from_the_end(created(0, FIRST_YIELDED)));
    edits.push(edges);
    let (s, c) = build(&edits);
    let kept = s.with_derived(&[projected_point(&b, x(40.0)), cut.clone()], &Nowhere);
    let kept = kept.expect("the vertex is there");
    assert!(start_of(&kept, &c[2][0]).0.coincides(x(40.0), SOLVED));
    assert_eq!(points(&kept), 4, "the vertex, two ends and the point of the user");
}

/// The pierce points of an edge at `places` along x, counted in this order.
fn pierced(name: &Name, places: &[f64]) -> Derived {
    let mut derived = Derived::default();
    for (rank, &at) in (FIRST_NUMBER..).zip(places) {
        let rank = if places.len() > 1 { rank } else { NO_RANK };
        derived.point(DerivedKey::of_rank(Token::Pierce, vec![name.clone()], rank), x(at));
    }
    derived
}

#[test]
fn a_pierce_point_is_found_again_when_others_come_and_go() {
    let name = edge(face(1), face(2));
    let intersect = |places: &[f64]| SketchEdit::AddDerivation {
        kind: DerivationKind::Intersection,
        sources: vec![Reference::restore(EntityKind::Edge, name.clone())],
        construction: true,
        derived: pierced(&name, places),
    };
    // A line of the user from the point at `used` of those at `places`.
    let used = |places: &[f64], used: usize| {
        let (s, c) = build(&[
            intersect(places),
            SketchEdit::AddPoint {
                position: Vec3::new(5.0, 20.0, 0.0),
            },
            SketchEdit::AddEntity {
                geometry: EntityGeometry::Line(LineEntity {
                    start: created(0, FIRST_YIELDED + used),
                    end: created(1, 0),
                }),
                construction: false,
            },
        ]);
        (s, c[0][FIRST_YIELDED + used].clone())
    };
    let moves: [(&[f64], usize, &[f64], f64); 7] = [
        // One more crossing after it, before it, and around it.
        (&[10.0], 0, &[10.5, 30.0], 10.5),
        (&[10.0], 0, &[-20.0, 10.5], 10.5),
        (&[10.0], 0, &[2.0, 10.5, 19.0], 10.5),
        // Counted the other way around, as where the plane passes the centre of a circle.
        (&[0.0, 16.0], 1, &[15.0, 1.0], 15.0),
        // One of two, and of three, goes.
        (&[0.0, 16.0], 1, &[15.0], 15.0),
        (&[0.0, 16.0, 30.0], 2, &[1.0, 31.0], 31.0),
        // All move farther than they lie apart.
        (&[0.0, 16.0], 0, &[100.0, 116.0], 100.0),
    ];
    for (places, which, now, expected) in moves {
        let (s, name_then) = used(places, which);
        let after = s.with_derived(&[pierced(&name, now)], &Nowhere).expect("still there");
        assert!(
            position(&after, &name_then).coincides(x(expected), SOLVED),
            "{places:?} to {now:?}: {:?}",
            position(&after, &name_then)
        );
        assert_eq!(points(&after), now.len() + 1, "the others come and go");
        // Every point has a name of its own, and a second regeneration changes none.
        let again = after.with_derived(&[pierced(&name, now)], &Nowhere).expect("the same");
        assert_eq!(again.content(), after.content());
    }
    // The one that is used is gone.
    let (s, name_then) = used(&[0.0, 16.0], 1);
    let error = s.with_derived(&[pierced(&name, &[1.0])], &Nowhere).err();
    assert_eq!(error, Some(SketchError::Lost(vec![name_then.clone()])));
    // Unless both fall together where the curve touches the plane.
    let touch = Derived {
        double: vec![0],
        ..pierced(&name, &[8.0])
    };
    let touching = s.with_derived(&[touch], &Nowhere).expect("the point is there");
    assert!(position(&touching, &name_then).coincides(x(8.0), SOLVED));
}

/// The front edge with a slot from 15 to 25: its two pieces with the vertices at the slot, and the edge as the whole it
/// was if `offered`.
fn slotted(offered: bool) -> Derived {
    let (name, a, b, _) = front();
    let (left, right) = (corner(3), corner(4));
    let first = edge(piece(1, 1), face(2));
    let second = edge(piece(1, 2), face(2));
    let mut derived = projected_line(&first, (&a, x(0.0)), (&left, x(15.0)));
    let start = derived.point(projected(right), x(25.0));
    let end = derived.point(projected(b.clone()), x(40.0));
    derived.entity(
        projected(second.clone()),
        EntityGeometry::Line(LineEntity { start, end }),
    );
    derived.wholes = offered.then(|| {
        Box::new(Wholes {
            derived: projected_line(&name, (&a, x(0.0)), (&b, x(40.0))),
            pieces: vec![vec![projected(first), projected(second)]],
        })
    });
    derived
}

#[test]
fn a_curve_in_pieces_goes_on_as_the_whole_for_what_uses_it() {
    let (name, _, _, derived) = front();
    let point = SketchEdit::AddPoint {
        position: Vec3::new(18.0, 3.0, 0.0),
    };
    let middle = condition(G::Midpoint {
        point: created(1, 0),
        curve: created(0, FIRST_YIELDED),
    });
    for construction in [true, false] {
        let (s, c) = build(&[
            convert(EntityKind::Edge, &name, construction, derived.clone()),
            point.clone(),
            middle.clone(),
        ]);
        let source = SourceInUse {
            name: name.clone(),
            ranked: false,
        };
        let (derivation, _) = s.derivations().next().expect("a derivation");
        assert_eq!(s.sources_in_use(derivation), [source]);
        let now = s
            .with_derived(&[slotted(true)], &Nowhere)
            .expect("the pieces are there");
        let line = now.entity_id(&c[0][FIRST_YIELDED]).expect("under its name");
        assert!(now.entity(line).construction, "it runs across the slot");
        assert!(position(&now, &c[1][0]).coincides(x(20.0), SOLVED), "the middle stays");
        let pieces = now.entities().filter(|&(id, _)| id != line);
        assert_eq!(pieces.filter(|(_, e)| e.construction == construction).count(), 2);
        assert_eq!(points(&now), 5, "four vertices and the point of the user");
        let again = now
            .with_derived(&[slotted(true)], &Nowhere)
            .expect("the whole goes on next to its pieces");
        assert_eq!(again.content(), now.content(), "nothing has changed");
        // The slot goes again: the edge is what it was, also after an edit in between.
        let edited = now.edit(&[]).expect("solves").0;
        for stored in [&s, &now, &edited] {
            let back = stored
                .with_derived(std::slice::from_ref(&derived), &Nowhere)
                .expect("solves");
            assert_eq!(back.content().entities, s.content().entities);
            assert_eq!(points(&back), 3);
        }
        // Without a whole a constraint that needs it says so instead of moving to a piece.
        let lost = s.with_derived(&[slotted(false)], &Nowhere).err();
        assert_eq!(lost, Some(SketchError::Lost(vec![c[0][FIRST_YIELDED].clone()])));
    }
}

#[test]
fn a_curve_goes_on_as_the_whole_where_a_face_at_it_that_was_taken_as_well_has_only_a_piece_of_it() {
    let (name, _, _, derived) = front();
    let of_edge = convert(EntityKind::Edge, &name, false, derived.clone());
    let of_face = convert(EntityKind::Face, &face(2), false, derived.clone());
    // The slot parts the face, and the sketch follows the piece of it at the first piece of the edge.
    let mut half = Derived::default();
    let [start, end] = [(corner(1), 0.0), (corner(3), 15.0)].map(|(v, at)| half.point(projected(v), x(at)));
    let piece_of_edge = projected(edge(piece(1, 1), face(2)));
    half.entity(piece_of_edge, EntityGeometry::Line(LineEntity { start, end }));
    let whole = [derived.clone(), derived];
    for edge_first in [true, false] {
        let (takes, slot) = match edge_first {
            true => ([of_edge.clone(), of_face.clone()], [slotted(true), half.clone()]),
            false => ([of_face.clone(), of_edge.clone()], [half.clone(), slotted(true)]),
        };
        let [first, second] = takes;
        let (s, c) = build(&[
            first,
            second,
            SketchEdit::AddPoint {
                position: Vec3::new(18.0, 3.0, 0.0),
            },
            condition(G::Midpoint {
                point: created(2, 0),
                curve: created(0, FIRST_YIELDED),
            }),
        ]);
        assert_eq!(s.entities().count(), 1, "the edge is taken once");
        let now = s.with_derived(&slot, &Nowhere).expect("the pieces are there");
        assert!(position(&now, &c[2][0]).coincides(x(20.0), SOLVED), "the middle stays");
        now.entity_id(&c[0][FIRST_YIELDED]).expect("under its name");
        assert_eq!(now.entities().count(), 3, "the edge and its two pieces");
        let again = now.with_derived(&slot, &Nowhere).expect("nothing is lost");
        assert_eq!(again.content(), now.content(), "nothing has changed");
        let back = now.with_derived(&whole, &Nowhere).expect("solves");
        assert_eq!(back.content().entities, s.content().entities);
        // Without the edge there is no whole: the line goes with it, and the piece of the face stays.
        let taken_by = c[usize::from(!edge_first)][0].clone();
        let (without, _) = now
            .edit(&[SketchEdit::RemoveDerivation {
                derivation: named(&taken_by),
            }])
            .expect("the edge is let go");
        let without = without
            .with_derived(std::slice::from_ref(&half), &Nowhere)
            .expect("nothing is lost");
        assert_eq!((without.entities().count(), without.constraints().count()), (1, 0));
    }
}

#[test]
fn an_edge_that_is_whole_again_is_one_line_whichever_pieces_of_it_were_taken() {
    let (name, _, _, derived) = front();
    let mut both = slotted(false);
    both.wholes = None;
    // The slot parts the face, and the sketch follows either half of it.
    let half = |number: u32, a: (u32, f64), b: (u32, f64)| {
        let ends = [a, b].map(|(vertex, at)| (corner(vertex), x(at)));
        let of = edge(piece(1, number), face(2));
        projected_line(&of, (&ends[0].0, ends[0].1), (&ends[1].0, ends[1].1))
    };
    let halves = [half(1, (1, 0.0), (3, 15.0)), half(2, (4, 25.0), (2, 40.0))];
    let takes = [(EntityKind::Edge, &name), (EntityKind::Face, &face(2))];
    // The edge comes back where it was, and wider and elsewhere.
    let moved = projected_line(
        &name,
        (&corner(1), Vec3::new(-5.0, 7.0, 0.0)),
        (&corner(2), Vec3::new(60.0, 7.0, 0.0)),
    );
    for half in &halves {
        for order in [[0, 1], [1, 0]] {
            let (s, _) = build(&order.map(|k| convert(takes[k].0, takes[k].1, false, derived.clone())));
            let slot = order.map(|k| [&both, half][k].clone());
            let parted = s.with_derived(&slot, &Nowhere).expect("the pieces are there");
            assert_eq!((parted.entities().count(), points(&parted)), (2, 4));
            for back in [&derived, &moved] {
                let whole = parted
                    .with_derived(&[back.clone(), back.clone()], &Nowhere)
                    .expect("solves");
                assert_eq!((whole.entities().count(), points(&whole)), (1, 2));
                let (_, line) = whole.entities().next().expect("the edge");
                assert_eq!((line.derivations.len(), line.construction), (2, false));
            }
        }
    }
}

/// The part of the unit circle from the angle `from` to `to`, the projection of an edge named `name` between the
/// vertices with these numbers, with a centre and a middle of its own.
fn projected_arc(derived: &mut Derived, name: &Name, vertices: [u32; 2], [from, to]: [f64; 2]) {
    let circle = Circle::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"), 1.0);
    let key = projected(name.clone());
    let [start, end] = [(vertices[0], from), (vertices[1], to)].map(|(v, t)| {
        let key = projected(corner(v));
        derived
            .point_with(&key)
            .unwrap_or_else(|| derived.point(key, circle.eval(t)))
    });
    let center = derived.point(key.in_role(Token::Center), Vec3::ZERO);
    let mid = derived.point(key.in_role(Token::Mid), circle.eval((from + to) / 2.0));
    derived.entity(
        key,
        EntityGeometry::Arc(ArcEntity {
            center,
            start,
            mid,
            end,
        }),
    );
}

#[test]
fn the_middle_of_a_whole_arc_stays_where_a_face_at_it_that_was_taken_as_well_has_only_a_piece_of_it() {
    let name = edge(face(1), face(2));
    let pieces = [1, 2].map(|number| edge(piece(1, number), face(2)));
    let arc = |of: &[(&Name, [u32; 2], [f64; 2])]| {
        let mut derived = Derived::default();
        for &(name, vertices, angles) in of {
            projected_arc(&mut derived, name, vertices, angles);
        }
        derived
    };
    let whole = arc(&[(&name, [1, 2], [0.0, 2.0])]);
    let half = arc(&[(&pieces[0], [1, 3], [0.0, 0.5])]);
    let mut slotted = arc(&[(&pieces[0], [1, 3], [0.0, 0.5]), (&pieces[1], [4, 2], [1.0, 2.0])]);
    slotted.wholes = Some(Box::new(Wholes {
        derived: whole.clone(),
        pieces: vec![pieces.map(projected).to_vec()],
    }));
    let takes = [(EntityKind::Edge, &name), (EntityKind::Face, &face(2))];
    for order in [[0, 1], [1, 0]] {
        let (s, _) = build(&order.map(|k| convert(takes[k].0, takes[k].1, false, whole.clone())));
        let arcs = |s: &Sketch| {
            s.entities()
                .filter(|(_, e)| matches!(e.geometry, EntityGeometry::Arc(_)))
                .count()
        };
        assert_eq!(arcs(&s), 1, "the edge is taken once");
        let (_, taken) = s.entities().next().expect("the arc");
        let EntityGeometry::Arc(taken) = &taken.geometry else {
            panic!("an arc")
        };
        let middle = s.point(taken.mid).name.clone();
        // A line of the user from the middle of the arc.
        let from_middle = [
            SketchEdit::AddPoint {
                position: Vec3::new(3.0, 3.0, 0.0),
            },
            SketchEdit::AddEntity {
                geometry: EntityGeometry::Line(LineEntity {
                    start: named(&middle),
                    end: created(0, 0),
                }),
                construction: false,
            },
        ];
        let (s, _) = s.edit(&from_middle).expect("a line from the middle");
        let slot = order.map(|k| [&slotted, &half][k].clone());
        let now = s.with_derived(&slot, &Nowhere).expect("the pieces are there");
        assert!(
            position(&now, &middle).coincides(position(&s, &middle), SOLVED),
            "it stays"
        );
        let again = now.with_derived(&slot, &Nowhere).expect("nothing is lost");
        assert_eq!(again.content(), now.content(), "nothing has changed");
        let back = now
            .with_derived(&[whole.clone(), whole.clone()], &Nowhere)
            .expect("solves");
        assert_eq!(back.content().entities, s.content().entities);
        assert_eq!(points(&back), points(&s));
    }
}

#[test]
fn an_unused_curve_in_pieces_is_its_pieces_and_a_dimension_to_its_line_holds_on_either() {
    let (name, _, _, derived) = front();
    let (s, _) = build(&[convert(EntityKind::Edge, &name, false, derived)]);
    let now = s.with_derived(&[slotted(true)], &Nowhere).expect("solves");
    assert_eq!((points(&now), now.entities().count()), (4, 2));
    assert!(now.entities().all(|(_, e)| !e.construction));
    // The distance from the line holds on the line a piece lies on, where no whole is offered.
    let (s, [_, _, point, _]) = related();
    let now = s.with_derived(&[slotted(false)], &Nowhere).expect("solves");
    assert!((position(&now, &point).y - 5.0).abs() < SOLVED);
    assert_eq!(now.entities().count(), 3);
}

#[test]
fn two_curves_that_became_one_both_go_on() {
    // The pieces of the edge are taken, each with a dimension; then the slot between them goes.
    let mut pieces = slotted(false);
    pieces.wholes = None;
    let mut edits = vec![convert(EntityKind::Face, &face(2), false, pieces.clone())];
    for (k, at) in [(0, 5.0), (1, 30.0)] {
        edits.push(SketchEdit::AddPoint {
            position: Vec3::new(at, 4.0, 0.0),
        });
        edits.push(dimension(V::PointLineDistance {
            point: created(1 + 2 * k, 0),
            line: created(0, FIRST_YIELDED + k),
            value: 4.0,
        }));
    }
    let (s, c) = build(&edits);
    let (name, a, b, _) = front();
    let up = Vec3::Y * 3.0;
    let one = projected_line(&name, (&a, up), (&b, x(40.0) + up));
    let now = s.with_derived(&[one], &Nowhere).expect("both are parts of the edge");
    for point in [&c[1][0], &c[3][0]] {
        assert!((position(&now, point).y - 7.0).abs() < SOLVED);
    }
    assert_eq!(points(&now), 4, "the vertices at the slot are gone");
    let bounding = now.entities().filter(|(_, e)| !e.construction).count();
    assert_eq!(
        (now.entities().count(), bounding),
        (2, 1),
        "one of the two bounds regions"
    );
    // And back.
    let back = now.with_derived(&[pieces], &Nowhere).expect("both pieces");
    assert_eq!(back.entities().filter(|(_, e)| !e.construction).count(), 2);
}

#[test]
fn the_ends_that_copies_of_two_curves_stood_on_go_where_these_became_one() {
    // The pieces of the edge on a mantle, a point dimensioned to the copy of each one turn on; then the slot goes.
    const RADIUS: f64 = 20.0;
    let mantle = Mantle::of(RADIUS);
    let mut pieces = slotted(false);
    pieces.wholes = None;
    let empty = Sketch::new_on_faces(sketch_name(), Frame::WORLD, mantle, &Derived::default()).expect("empty");
    let mut edits = vec![convert(EntityKind::Face, &face(2), false, pieces)];
    for (k, at) in [(0, 5.0), (1, 30.0)] {
        edits.push(SketchEdit::AddPoint {
            position: Vec3::new(TAU * RADIUS + at, 4.0, 0.0),
        });
        edits.push(dimension(V::PointLineDistance {
            point: created(1 + 2 * k, 0),
            line: SketchRef::OnTurn {
                of: Box::new(created(0, FIRST_YIELDED + k)),
                turn: 1,
            },
            value: 4.0,
        }));
    }
    let (s, _) = empty.edit(&edits).expect("solves");
    let (_, _, _, one) = front();
    // The boundary of the sketch, which is empty, comes first.
    let yields = [Derived::default(), one];
    let now = s.with_derived(&yields, &Nowhere).expect("both are parts of the edge");
    let counted = |s: &Sketch| {
        let taken = s.points().filter(|(_, p)| p.is_taken()).count();
        let copied = s.points().filter(|(_, p)| p.copy.is_some()).count();
        (taken, copied)
    };
    assert_eq!(counted(&now), (2, 2), "the ends of the edge and their copies");
    let (edited, _) = now.edit(&[]).expect("solves");
    assert_eq!(counted(&edited), (2, 2), "an edit clears nothing away");
}

/// A line of the user's from the vertex of the front edge at the slot, which goes: the vertex is the end of a piece,
/// and goes on in the end of the whole edge, where the sketch has a vertex already. That is so at every regeneration.
#[test]
fn an_end_goes_on_in_one_point_for_everything_that_yields_the_edge() {
    // The edge taken alone and with a face, and a line of the user from its end.
    let (name, a, b, derived) = front();
    let (s, c) = build(&[
        convert(EntityKind::Face, &face(2), false, derived.clone()),
        convert(EntityKind::Edge, &name, true, derived.clone()),
        SketchEdit::AddPoint {
            position: Vec3::new(44.0, 9.0, 0.0),
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(0, FIRST_YIELDED + 2),
                end: created(2, 0),
            }),
            construction: false,
        },
    ]);
    assert_eq!(points(&s), 3, "two ends and the point of the user");
    let ends = |s: &Sketch, of: &Name| {
        let line = s.named_geometry(s.entity_id(of).expect("the line"));
        (line.line().start.clone(), line.line().end.clone())
    };
    // The corner at the end is cut off, and comes back.
    let cut = projected_line(&name, (&a, x(0.0)), (&corner(5), x(38.0)));
    let mut now = s;
    for (yielded, vertex, at) in [(&cut, corner(5), 38.0), (&cut, corner(5), 38.0), (&derived, b, 40.0)] {
        now = now
            .with_derived(&[yielded.clone(), yielded.clone()], &Nowhere)
            .expect("solves");
        assert_eq!(points(&now), 3, "one point of the end");
        let (start, _) = ends(&now, &c[3][0]);
        assert_eq!(start, ends(&now, &c[0][FIRST_YIELDED]).1, "the end of the edge");
        assert!(position(&now, &start).coincides(x(at), SOLVED));
        assert!(
            start.to_text().ends_with(&format!("Projected({})", vertex.to_text())),
            "{}",
            start.to_text()
        );
    }
}

#[test]
fn an_end_that_goes_on_in_another_vertex_does_so_at_every_regeneration() {
    let mut pieces = slotted(false);
    pieces.wholes = None;
    let (entities, left) = (pieces.entities.len(), 1);
    let (s, c) = build(&[
        convert(EntityKind::Face, &face(2), false, pieces),
        SketchEdit::AddPoint {
            position: Vec3::new(15.0, 9.0, 0.0),
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(0, FIRST_YIELDED + entities + left),
                end: created(1, 0),
            }),
            construction: false,
        },
    ]);
    let (name, a, b, _) = front();
    let one = projected_line(&name, (&a, x(0.0)), (&b, x(40.0)));
    let start = |s: &Sketch| match s.named_geometry(s.entity_id(&c[2][0]).expect("the line")) {
        EntityGeometry::Line(line) => position(s, &line.start),
        _ => unreachable!("a line stays one"),
    };
    assert!(start(&s).coincides(x(15.0), SOLVED));
    let mut now = s.with_derived(std::slice::from_ref(&one), &Nowhere).expect("solves");
    let first = now.content();
    for _ in 0..2 {
        assert!(start(&now).coincides(x(40.0), SOLVED), "{:?}", start(&now));
        let edited = now.edit(&[]).expect("solves").0;
        now = edited
            .with_derived(std::slice::from_ref(&one), &Nowhere)
            .expect("as before");
        assert_eq!(now.content(), first, "nothing has changed");
    }
}

#[test]
fn an_end_that_falls_together_with_another_one_of_its_new_vertex_is_the_one_the_curves_run_to() {
    // Two edges, one from vertex 3 to vertex 2 and one from vertex 2 to vertex 4, the vertex 2 lying at two places of
    // the flat. Then the first edge starts at vertex 2 as well, which lies at one place: the end the user's line starts
    // at goes on there, and so does the one the second edge had.
    let (first, second) = (edge(face(1), face(2)), edge(face(1), face(3)));
    let [two, three, four, five] = [2, 3, 4, 5].map(corner);
    let ranked = |rank| DerivedKey::of_rank(Token::Projected, vec![two.clone()], rank);
    let edges = |ends: [(DerivedKey, Vec3); 4]| {
        let mut derived = Derived::default();
        let [a, b, c, d] = ends.map(|(key, at)| derived.point(key, at));
        for (name, start, end) in [(&first, a, b), (&second, c, d)] {
            derived.entity(projected(name.clone()), EntityGeometry::Line(LineEntity { start, end }));
        }
        derived
    };
    let apart = edges([
        (projected(three.clone()), x(10.0)),
        (ranked(FIRST_NUMBER + 1), x(30.0)),
        (ranked(FIRST_NUMBER), x(0.0)),
        (projected(four.clone()), Vec3::new(0.0, 9.0, 0.0)),
    ]);
    let together = edges([
        (projected(two.clone()), x(2.0)),
        (projected(five.clone()), x(35.0)),
        (projected(two.clone()), x(2.0)),
        (projected(four.clone()), Vec3::new(0.0, 9.0, 0.0)),
    ]);
    let (s, c) = build(&[
        convert(EntityKind::Face, &face(1), false, apart),
        SketchEdit::AddPoint {
            position: Vec3::new(9.0, -9.0, 0.0),
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(0, FIRST_YIELDED + 2),
                end: created(1, 0),
            }),
            construction: false,
        },
    ]);
    let start = |s: &Sketch, line: &Name| {
        s.named_geometry(s.entity_id(line).expect("the line"))
            .line()
            .start
            .clone()
    };
    let of_user = |s: &Sketch| start(s, &c[2][0]);
    let of_edges = |s: &Sketch| [&c[0][1], &c[0][2]].map(|edge| start(s, edge));
    assert_eq!(of_user(&s), of_edges(&s)[0]);
    let mut now = s
        .with_derived(std::slice::from_ref(&together), &Nowhere)
        .expect("solves");
    assert!(position(&now, &of_user(&now)).coincides(x(2.0), SOLVED));
    assert_eq!(of_edges(&now), [of_user(&now), of_user(&now)]);
    assert_eq!(points(&now), 4, "the vertices 2, 4 and 5 and the point of the user");
    let first = now.content();
    let edited = now.edit(&[]).expect("solves").0;
    now = edited
        .with_derived(std::slice::from_ref(&together), &Nowhere)
        .expect("solves");
    assert_eq!(now.content(), first, "nothing has changed");
}

/// A half circle of radius 5 about the origin as a fixed curve from (5, 0) to (-5, 0), named `name`.
fn half_circle(name: &Name) -> Derived {
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    let curve = Curve::Circle(Circle::new(frame, 5.0));
    let mut derived = Derived::default();
    let t1 = std::f64::consts::PI;
    let ends = [(1, 0.0), (2, t1)].map(|(n, t)| derived.point(projected(corner(n)), curve.eval(t)));
    derived.entity(
        projected(name.clone()),
        EntityGeometry::FixedCurve(FixedCurveEntity {
            curve: Arc::new(curve),
            t0: 0.0,
            t1,
            ends: Some(ends),
            on_faces: None,
        }),
    );
    derived
}

#[test]
fn a_point_held_on_a_curve_that_ends_is_not_moved_to_another_piece() {
    let whole = edge(face(1), face(2));
    let (s, c) = build(&[
        convert(EntityKind::Edge, &whole, true, half_circle(&whole)),
        SketchEdit::AddPoint {
            position: Vec3::new(3.0, 4.1, 0.0),
        },
        condition(G::PointOnCurve {
            point: created(1, 0),
            curve: created(0, FIRST_YIELDED),
        }),
    ]);
    // Two pieces that lie on no common curve, so that nobody offers the whole.
    let mut now = half_circle(&edge(piece(1, 1), face(2)));
    let far = Curve::Line(Line::new(Vec3::new(0.0, 9.0, 0.0), Vec3::X));
    let ends = [(7, 0.0), (8, 1.0)].map(|(vertex, t)| now.point(projected(face(vertex)), far.eval(t)));
    now.entity(
        projected(edge(piece(1, 2), face(2))),
        EntityGeometry::FixedCurve(FixedCurveEntity {
            curve: Arc::new(far),
            t0: 0.0,
            t1: 1.0,
            ends: Some(ends),
            on_faces: None,
        }),
    );
    let lost = s.with_derived(&[now], &Nowhere).err();
    assert_eq!(lost, Some(SketchError::Lost(vec![c[0][FIRST_YIELDED].clone()])));
}

#[test]
fn the_images_of_a_source_are_found_whoever_took_them_first() {
    let (name, _, b, derived) = front();
    let (s, c) = build(&[
        convert(EntityKind::Vertex, &b, true, projected_point(&b, x(40.0))),
        convert(EntityKind::Edge, &name, true, derived),
    ]);
    let ids: Vec<_> = s.derivations().map(|(id, _)| id).collect();
    let line = s.object(&c[1][FIRST_YIELDED]).ok();
    let point = s.object(&c[0][FIRST_YIELDED]).ok();
    assert_eq!(s.image_of(ids[1], Token::Projected, &name), line);
    assert_eq!(s.image_of(ids[1], Token::Projected, &b), point);
    assert_eq!(s.image_of(ids[0], Token::Projected, &b), point);
    assert_eq!(s.image_of(ids[0], Token::Projected, &name), None);
    assert_eq!(s.image_of(ids[1], Token::Center, &name), None);
    assert_eq!(s.images_of(ids[1], Token::Projected, &b).count(), 1);
}

/// A circle of radius 3 about (20, 5) that touches the line `line`, in edits after the first one.
fn touching(line: SketchRef) -> Vec<SketchEdit> {
    vec![
        SketchEdit::AddPoint {
            position: Vec3::new(20.0, 5.0, 0.0),
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Circle(CircleEntity {
                center: created(1, 0),
                radius: 3.0,
            }),
            construction: false,
        },
        condition(G::Tangent {
            curve_a: created(2, 0),
            curve_b: line,
        }),
    ]
}

#[test]
fn a_free_circle_goes_along_with_a_line_that_moves_past_its_centre() {
    let (name, a, b, derived) = front();
    let mut edits = vec![convert(EntityKind::Edge, &name, true, derived)];
    edits.extend(touching(created(0, FIRST_YIELDED)));
    let (s, c) = build(&edits);
    let circle = |s: &Sketch| {
        let geometry = s.named_geometry(s.entity_id(&c[2][0]).expect("the circle"));
        let EntityGeometry::Circle(circle) = geometry else {
            panic!("a circle")
        };
        (position(s, &circle.center).y, circle.radius)
    };
    let (center, radius) = circle(&s);
    assert!((center - radius).abs() < SOLVED, "it touches the line from above");
    for up in [2.0, 30.0, 500.0, -400.0] {
        let moved = projected_line(&name, (&a, Vec3::Y * up), (&b, x(40.0) + Vec3::Y * up));
        let now = s.with_derived(&[moved], &Nowhere).expect("the circle fits");
        let (center, radius_now) = circle(&now);
        assert!((center - up - radius_now).abs() < SOLVED, "still from above at {up}");
        assert!(
            radius_now > radius / 10.0,
            "it does not shrink to nothing at {up}: {radius_now}"
        );
        assert!(now.regions().is_ok());
    }
}

#[test]
fn a_circle_seen_at_an_angle_keeps_its_centre_for_what_is_concentric_with_it() {
    let rim = edge(face(1), face(2));
    let at = |y: f64| Vec3::new(20.0, y, 0.0);
    let key = |role: Token| DerivedKey::new(role, vec![rim.clone()]);
    let mut round = Derived::default();
    let center = round.point(key(Token::Center), at(5.0));
    let circle = CircleEntity { center, radius: 4.0 };
    round.entity(projected(rim.clone()), EntityGeometry::Circle(circle));
    let mut tilted = Derived::default();
    let center = tilted.point(key(Token::Center), at(4.0));
    let major = tilted.point(key(Token::Major), at(4.0) + Vec3::X * 4.0);
    let minor = tilted.point(key(Token::Minor), at(4.0) + Vec3::Y * 3.0);
    let ellipse = EllipseEntity { center, major, minor };
    tilted.entity(projected(rim.clone()), EntityGeometry::Ellipse(ellipse));
    let related = |relation: G<SketchRef, SketchRef>| {
        build(&[
            convert(EntityKind::Edge, &rim, true, round.clone()),
            SketchEdit::AddPoint { position: at(6.0) },
            SketchEdit::AddEntity {
                geometry: EntityGeometry::Circle(CircleEntity {
                    center: created(1, 0),
                    radius: 2.0,
                }),
                construction: false,
            },
            condition(relation),
        ])
    };
    let (a, b) = (created(2, 0), created(0, FIRST_YIELDED));
    let (s, c) = related(G::Concentric {
        a: a.clone(),
        b: b.clone(),
    });
    assert!(position(&s, &c[1][0]).coincides(at(5.0), SOLVED));
    let now = s
        .with_derived(&[tilted.clone()], &Nowhere)
        .expect("an ellipse has a centre");
    assert!(position(&now, &c[1][0]).coincides(at(4.0), SOLVED));
    // What an ellipse has not got is refused with the name of what became one.
    let (s, c) = related(G::EqualRadius { a, b });
    let refused = s.with_derived(&[tilted], &Nowhere).err();
    assert_eq!(refused, Some(SketchError::WrongEntityKind(c[0][FIRST_YIELDED].clone())));
}

/// The distance between two instances of the front edge.
const APART: f64 = 100.0;

/// A row of three instances to the right, with a new step or the one it has.
fn row_of_three(step: StepSpec<LinearStep<SketchRef>>) -> PatternSpec<SketchRef, SketchRef> {
    PatternSpec::Linear {
        first: PatternDirection {
            step,
            spacing: Spacing::Step,
            count: 3,
        },
        second: None,
    }
}

/// The edit that repeats `seeds` in a row of three.
fn repeat(seeds: Vec<SketchRef>) -> SketchEdit {
    SketchEdit::AddPattern {
        seeds,
        layout: row_of_three(StepSpec::New(LinearStep {
            along: None,
            reverse: false,
            distance: APART,
        })),
        expressions: Default::default(),
        skipped: Vec::new(),
    }
}

/// The front edge, repeated in a row of three; the names of the edge, of its line and of the pattern.
fn repeated_edge() -> (Sketch, [Name; 3]) {
    let (name, _, _, derived) = front();
    let (s, c) = build(&[
        convert(EntityKind::Edge, &name, false, derived),
        repeat(vec![created(0, FIRST_YIELDED)]),
    ]);
    let names = [&name, &c[0][FIRST_YIELDED], &c[1][0]].map(Name::clone);
    (s, names)
}

/// What repeats the entity `seed` in the third instance of the pattern `pattern`, found by its name.
fn third(s: &Sketch, pattern: &Name, seed: EntityId) -> EntityId {
    let name = Sketch::instance_name(pattern, &s.entity(seed).name, (3, 1));
    s.entity_id(&name).expect("the third instance")
}

/// Where the line starts and ends along x.
fn span(s: &Sketch, line: EntityId) -> [f64; 2] {
    let line = s.named_geometry(line);
    [&line.line().start, &line.line().end].map(|end| position(s, end).x)
}

#[test]
fn an_instance_is_named_after_its_seed_as_that_is_called_now() {
    let (s, [name, line, pattern]) = repeated_edge();
    let (seed, (_, a, b, derived)) = (s.entity_id(&line).expect("a line"), front());
    let copy = third(&s, &pattern, seed);
    let renamed = projected_line(&edge(piece(1, 1), face(2)), (&a, x(0.0)), (&b, x(40.0)));
    let now = s.with_derived(&[renamed], &Nowhere).expect("the edge is there");
    assert_ne!(now.entity(seed).name, line);
    assert_eq!(
        third(&now, &pattern, seed),
        copy,
        "the same instance under the new name"
    );
    let ends = now.entity(copy).geometry.points();
    let start = now.entity(seed).geometry.points()[0];
    assert_eq!(
        now.point(ends[0]).name,
        Sketch::instance_name(&pattern, &now.point(start).name, (3, 1))
    );
    assert_eq!(now.analysis(), &crate::analysis::analyze_stored(&now));
    // A sketch that takes the new names over takes those of the instances over.
    let refreshed = s.refreshed(&now, |_, _| true).expect("another name");
    assert_eq!(third(&refreshed, &pattern, seed), copy);
    // One that is skipped and comes back is the same one.
    let with_skipped = |s: &Sketch, skipped: Vec<(u32, u32)>| {
        let change = SketchEdit::SetPattern {
            pattern: named(&pattern),
            seeds: vec![named(&s.entity(seed).name)],
            layout: row_of_three(StepSpec::Kept),
            expressions: Default::default(),
            skipped,
        };
        s.edit(&[change]).expect("solves").0
    };
    let back = with_skipped(&with_skipped(&now, vec![(3, 1)]), Vec::new());
    assert_eq!(back.entity(third(&back, &pattern, seed)).name, now.entity(copy).name);
    // Another edge that gets the old name of the first one is repeated next to it.
    let (both, c) = now
        .edit(&[convert(EntityKind::Edge, &name, false, derived)])
        .expect("solves");
    let second = c[0][FIRST_YIELDED].clone();
    let change = SketchEdit::SetPattern {
        pattern: named(&pattern),
        seeds: vec![named(&both.entity(seed).name), named(&second)],
        layout: row_of_three(StepSpec::Kept),
        expressions: Default::default(),
        skipped: Vec::new(),
    };
    let both = both.edit(&[change]).expect("solves").0;
    let second = both.entity_id(&second).expect("the second edge");
    assert_ne!(third(&both, &pattern, seed), third(&both, &pattern, second));
}

#[test]
fn an_instance_of_an_instance_is_named_after_both_of_its_seeds() {
    let (s, [_, line, pattern]) = repeated_edge();
    let seed = s.entity_id(&line).expect("a line");
    let first = s.entity(third(&s, &pattern, seed)).name.clone();
    let (s, c) = s.edit(&[repeat(vec![named(&first)])]).expect("solves");
    let outer = c[0][0].clone();
    let copy = third(&s, &outer, third(&s, &pattern, seed));
    let (_, a, b, _) = front();
    let renamed = projected_line(&edge(piece(1, 1), face(2)), (&a, x(0.0)), (&b, x(40.0)));
    let now = s.with_derived(&[renamed], &Nowhere).expect("the edge is there");
    assert_eq!(third(&now, &outer, third(&now, &pattern, seed)), copy);
    assert_ne!(now.entity(copy).name, s.entity(copy).name);
}

#[test]
fn the_instances_of_an_edge_in_pieces_have_the_whole_and_the_pieces() {
    let (s, [_, line, pattern]) = repeated_edge();
    let seed = s.entity_id(&line).expect("a line");
    let now = s.with_derived(&[slotted(true)], &Nowhere).expect("solves");
    let of_third = |s: &Sketch| {
        let steps = s.entity(third(s, &pattern, seed)).instance.expect("an instance").steps;
        let in_third = |e: &crate::entity::Entity| e.instance.is_some_and(|i| i.steps == steps);
        let ids: Vec<EntityId> = s.entities().filter(|(_, e)| in_third(e)).map(|(id, _)| id).collect();
        ids.into_iter()
            .map(|id| {
                (
                    span(s, id).map(|x| (x - 2.0 * APART).round()),
                    s.entity(id).construction,
                )
            })
            .collect::<Vec<_>>()
    };
    assert_eq!(
        of_third(&now),
        [([0.0, 40.0], true), ([0.0, 15.0], false), ([25.0, 40.0], false)]
    );
    // The slot goes again: the instance is what it was.
    let (_, _, _, derived) = front();
    let back = now
        .with_derived(std::slice::from_ref(&derived), &Nowhere)
        .expect("solves");
    let whole: Vec<_> = of_third(&back)
        .into_iter()
        .filter(|(_, construction)| !construction)
        .collect();
    assert_eq!(whole, [([0.0, 40.0], false)]);
    let stored = s.with_derived(&[derived], &Nowhere).expect("solves");
    assert_eq!(stored.content().entities, s.content().entities);
}

#[test]
fn a_seed_that_is_gone_or_has_no_points_that_define_it_is_reported() {
    let (s, [name, line, _]) = repeated_edge();
    let gone = Derived::default();
    let lost = match s.with_derived(&[gone], &Nowhere) {
        Err(SketchError::Lost(lost)) => lost,
        other => panic!("nothing is left to repeat: {other:?}"),
    };
    assert!(lost.contains(&line), "{lost:?}");
    let curved = s.with_derived(&[half_circle(&name)], &Nowhere).err();
    assert_eq!(curved, Some(SketchError::NotRepeatable(line)));
}
