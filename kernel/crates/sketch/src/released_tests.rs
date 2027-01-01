//! Tests of what the user takes over from an offset: an edit makes an entity of it one of the user, which follows no
//! more, and the rest of the offset goes on following without it.

use std::sync::Arc;

use pm_geometric_algorithms::GeometricAlgorithmsCurve;
use pm_geometry::{CubicEnds, Curve, CurveEval, Frame, NurbsCurve, centripetal_nodes};
use pm_naming::{EntityKind, Evidence, Key, Link, LinkKind, NO_RANK, Name, Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec3};

use crate::constraint::GeometricConstraint as G;
use crate::derivation::{DerivationKind, Derived, DerivedKey, OffsetSides};
use crate::edit::{FIRST_YIELDED, SketchEdit, SplitPlace};
use crate::entity::{CircleEntity, EntityGeometry, FixedCurveEntity, LineEntity};
use crate::error::SketchError;
use crate::id::EntityId;
use crate::pattern::{LinearStep, PatternDirection, PatternSpec, Spacing, StepSpec};
use crate::sketch::Sketch;
use crate::test_support::{
    Nowhere, SOLVED, build, condition, entity_id, line_edits, model, named, position, projected, sketch_name,
};

fn at(x: f64, y: f64) -> Vec3 {
    Vec3::new(x, y, 0.0)
}

/// An offset by `distance` to the left of the order of what it takes.
fn offset(distance: f64) -> DerivationKind {
    DerivationKind::offset(distance, OffsetSides::LeftOfOrder).expect("a distance")
}

/// The edit that offsets the objects `sources` of the model, which `taken` is the projection of, by `distance`.
fn offset_edit(sources: &[u32], taken: &Derived, distance: f64) -> SketchEdit {
    SketchEdit::AddDerivation {
        kind: offset(distance),
        sources: sources
            .iter()
            .map(|&n| Reference::restore(EntityKind::Edge, model(n)))
            .collect(),
        construction: false,
        derived: taken.offset(distance, &[]).expect("offsets"),
    }
}

/// The outline of a face of 40 by 20 whose lower left corner lies at `(x, 0)`, edges 1 to 4 counterclockwise from the
/// bottom, each corner one point.
fn outline(x: f64) -> Derived {
    let corners = [at(x, 0.0), at(x + 40.0, 0.0), at(x + 40.0, 20.0), at(x, 20.0)];
    let mut derived = Derived::default();
    let points =
        [0, 1, 2, 3].map(|k| derived.point(DerivedKey::new(Token::Start, vec![model(k + 1)]), corners[k as usize]));
    for k in 0..4 {
        let line = LineEntity {
            start: points[k],
            end: points[(k + 1) % 4],
        };
        derived.entity(
            DerivedKey::new(Token::Projected, vec![model(k as u32 + 1)]),
            EntityGeometry::Line(line),
        );
    }
    derived
}

/// The projection of edge 1 of the model on the natural spline through `points`.
fn freeform(points: &[Vec3]) -> Derived {
    let curve = NurbsCurve::interpolating(&centripetal_nodes(points), points, CubicEnds::Open([None, None]));
    let mut derived = Derived::default();
    let ends = [(Token::Start, points[0]), (Token::End, points[points.len() - 1])]
        .map(|(role, at)| derived.point(DerivedKey::new(role, vec![model(1)]), at));
    derived.entity(
        DerivedKey::new(Token::Projected, vec![model(1)]),
        EntityGeometry::FixedCurve(FixedCurveEntity {
            curve: Arc::new(Curve::Nurbs(Arc::new(curve.expect("a spline")))),
            t0: 0.0,
            t1: 1.0,
            ends: Some(ends),
            on_faces: None,
        }),
    );
    derived
}

/// A wave of 35 by 12.
const WAVE: [(f64, f64); 4] = [(0.0, 0.0), (10.0, 6.0), (22.0, 3.0), (35.0, 12.0)];

fn wave() -> Derived {
    freeform(&WAVE.map(|(x, y)| at(x, y)))
}

/// The entity the offset has of edge `number` now.
fn of_edge(s: &Sketch, number: u32) -> Option<EntityId> {
    let key = DerivedKey::new(Token::Projected, vec![model(number)]);
    let (_, derivation) = s.derivations().next()?;
    s.entity_id(&derivation.yielded_name(&key)).ok()
}

/// The ends of an entity.
fn ends(s: &Sketch, id: EntityId) -> [Vec3; 2] {
    let (start, end) = s.entity(id).geometry.ends().expect("two ends");
    [start, end].map(|p| s.point(p).position)
}

/// The largest distance of a hundred places of the curve of `id` from `from`.
fn apart(s: &Sketch, id: EntityId, from: &FixedCurveEntity<usize>) -> f64 {
    let curve = s.entity_curve(id).expect("solved").expect("a curve");
    (0..=100)
        .map(|k| {
            curve
                .curve
                .eval(curve.t0 + (curve.t1 - curve.t0) * f64::from(k) / 100.0)
        })
        .map(|p| from.curve.project(p, from.t0, from.t1).1)
        .fold(0.0, f64::max)
}

/// The parallel in the yield of an offset.
fn parallel(derived: &Derived) -> FixedCurveEntity<usize> {
    let EntityGeometry::FixedCurve(fixed) = &derived.entities[0].geometry else {
        panic!("the parallel of a freeform curve is fixed");
    };
    fixed.clone()
}

fn edited(s: &Sketch, edits: &[SketchEdit]) -> (Sketch, Vec<Vec<Name>>) {
    s.edit(edits).expect("the edits apply and solve")
}

#[test]
fn a_piece_of_a_chain_that_is_trimmed_is_the_users_and_the_rest_follows() {
    let mut edits = vec![offset_edit(&[1, 2, 3, 4], &outline(0.0), -2.0)];
    edits.extend(line_edits(1, 20.0, 10.0, 20.0, 30.0));
    let (s, c) = build(&edits);
    let top = of_edge(&s, 3).expect("the top");
    assert_eq!(ends(&s, top), [at(38.0, 18.0), at(2.0, 18.0)]);
    let (trimmed, _) = edited(
        &s,
        &[SketchEdit::Trim {
            entity: named(&s.entity(top).name),
            pick: at(30.0, 18.0),
        }],
    );
    let (_, derivation) = trimmed.derivations().next().expect("the offset stays");
    assert_eq!(derivation.released.len(), 1);
    assert_eq!(derivation.released[0].name, s.entity(top).name);
    assert_eq!(
        derivation.released[0].place,
        [at(38.0, 18.0), at(20.0, 18.0), at(2.0, 18.0)]
    );
    assert_eq!(of_edge(&trimmed, 3), None, "its name is that of a piece");
    let own = trimmed
        .entities()
        .find(|(id, e)| !e.is_taken() && *id != entity_id(&s, &c[3][0]))
        .expect("the piece that is left")
        .0;
    // Its end at the corner stays on the offset, the one at the cut is its own.
    let line = trimmed.entity(own).geometry.line();
    assert!(trimmed.point(line.end).is_taken() && !trimmed.point(line.start).is_taken());

    // The face goes 5 to the right: the other three follow, and nothing new comes for the top.
    let moved = outline(5.0).offset(-2.0, &[]).expect("offsets");
    let after = trimmed.with_derived(&[moved], &Nowhere).expect("solves");
    assert_eq!(after.entities().count(), trimmed.entities().count());
    assert_eq!(
        ends(&after, of_edge(&after, 1).expect("the bottom")),
        [at(7.0, 2.0), at(43.0, 2.0)]
    );
    let [cut, corner] = ends(&after, own);
    assert!(
        corner.dist(at(7.0, 18.0)) < SOLVED && cut.dist(at(20.0, 18.0)) < SOLVED,
        "{cut:?} {corner:?}"
    );

    // Another distance: the same.
    let derivation = named(&derivation.name);
    let (wider, _) = edited(
        &trimmed,
        &[SketchEdit::SetDerivationKind {
            derivation,
            kind: offset(-4.0),
            derived: outline(0.0).offset(-4.0, &[]).expect("offsets"),
        }],
    );
    assert_eq!(wider.entities().count(), trimmed.entities().count());
    assert_eq!(
        ends(&wider, of_edge(&wider, 1).expect("the bottom")),
        [at(4.0, 4.0), at(36.0, 4.0)]
    );
}

#[test]
fn every_edit_of_the_shape_of_a_parallel_makes_it_a_spline_of_the_user() {
    let yielded = wave().offset(1.0, &[]).expect("offsets");
    let fixed = parallel(&yielded);
    let length = fixed.curve.length(fixed.t0, fixed.t1).expect("a length");
    let mut edits = vec![offset_edit(&[1], &wave(), 1.0)];
    edits.extend(line_edits(1, 45.0, -20.0, 45.0, 40.0));
    edits.extend(line_edits(4, 16.0, -20.0, 16.0, 40.0));
    let (s, c) = build(&edits);
    let curve = of_edge(&s, 1).expect("the parallel");
    let entity = named(&s.entity(curve).name);
    let end = s.entity(curve).geometry.ends().expect("two ends").1;
    let inside = fixed.curve.eval(0.4 * (fixed.t0 + fixed.t1));
    let cases = [
        (
            "extend",
            1,
            SketchEdit::Extend {
                entity: entity.clone(),
                end: named(&s.point(end).name),
                target: named(&c[3][0]),
            },
        ),
        (
            "trim",
            1,
            SketchEdit::Trim {
                entity: entity.clone(),
                pick: fixed.curve.eval(fixed.t1),
            },
        ),
        (
            "split",
            2,
            SketchEdit::Split {
                entity: entity.clone(),
                at: SplitPlace::Nearest(inside),
            },
        ),
        (
            "insert",
            1,
            SketchEdit::InsertSplinePoint {
                entity: entity.clone(),
                near: inside,
            },
        ),
        ("raise", 1, SketchEdit::RaiseSplineDegree { entity: entity.clone() }),
        ("convert", 1, SketchEdit::ConvertSpline { entity }),
    ];
    for (what, pieces, edit) in cases {
        let (after, _) = s.edit(&[edit]).unwrap_or_else(|e| panic!("{what}: {e:?}"));
        assert_eq!(after.derivations().count(), 0, "{what}: nothing of the offset is left");
        let splines: Vec<EntityId> = after
            .entities()
            .filter(|(_, e)| matches!(e.geometry, EntityGeometry::ControlPointSpline(_)))
            .map(|(id, _)| id)
            .collect();
        assert_eq!(splines.len(), pieces, "{what}");
        for &spline in &splines {
            let points = after.entity(spline).geometry.points();
            // A higher degree takes one more per span.
            let most = if what == "raise" { 48 } else { 24 };
            assert!(points.len() <= most, "{what}: {} control points", points.len());
            assert!(
                points.iter().all(|&p| !after.is_held(p)),
                "{what}: every point can be moved"
            );
            if what != "extend" {
                let apart = apart(&after, spline, &fixed);
                assert!(apart < 1.1e-4 * length, "{what}: {apart} beside the parallel");
            }
        }
        // It starts where the parallel does.
        let start = ends(&after, splines[0])[0];
        assert!(
            start.dist(fixed.curve.eval(fixed.t0)) < LINEAR_RESOLUTION,
            "{what}: {start:?}"
        );
    }
}

#[test]
fn a_parallel_that_is_converted_can_be_shaped_and_converted_again() {
    let (s, _) = build(&[offset_edit(&[1], &wave(), 1.0)]);
    let entity = |s: &Sketch| {
        let is_curve =
            |e: &crate::Entity| e.geometry.is_spline() || matches!(e.geometry, EntityGeometry::FixedCurve(_));
        s.entities()
            .find(|(_, e)| is_curve(e))
            .expect("the curve")
            .1
            .name
            .clone()
    };
    let convert = |s: &Sketch| {
        edited(
            s,
            &[SketchEdit::ConvertSpline {
                entity: named(&entity(s)),
            }],
        )
    };
    let (own, created) = convert(&s);
    let EntityGeometry::ControlPointSpline(spline) = &own.entity(entity_id(&own, &entity(&own))).geometry else {
        panic!("a spline by control points");
    };
    // Its new points, then its legs.
    let n = spline.points.len();
    assert_eq!(created[0].len(), (n - 2) + (n - 1));
    assert!(created[0][..n - 2].iter().all(|name| own.point_id(name).is_ok()));
    assert!(
        own.analysis().degrees_of_freedom == 2 * n,
        "every control point can be moved"
    );
    let (through, _) = convert(&own);
    assert!(matches!(
        through.entity(entity_id(&through, &entity(&through))).geometry,
        EntityGeometry::InterpolatingSpline(_)
    ));
}

#[test]
fn a_closed_parallel_becomes_a_closed_spline() {
    let places: Vec<Vec3> = [(20.0, 0.0), (0.0, 12.0), (-20.0, 0.0), (0.0, -12.0)]
        .map(|(x, y)| at(x, y))
        .to_vec();
    let closed: Vec<Vec3> = places.iter().copied().chain([places[0]]).collect();
    let curve = NurbsCurve::interpolating(&centripetal_nodes(&closed), &places, CubicEnds::Closed).expect("a spline");
    let mut taken = Derived::default();
    taken.entity(
        DerivedKey::new(Token::Projected, vec![model(1)]),
        EntityGeometry::FixedCurve(FixedCurveEntity {
            curve: Arc::new(Curve::Nurbs(Arc::new(curve))),
            t0: 0.0,
            t1: 1.0,
            ends: None,
            on_faces: None,
        }),
    );
    let fixed = parallel(&taken.offset(1.5, &[]).expect("offsets"));
    let (s, _) = build(&[offset_edit(&[1], &taken, 1.5)]);
    let entity = named(&s.entity(of_edge(&s, 1).expect("the parallel")).name);
    let (own, _) = edited(&s, &[SketchEdit::ConvertSpline { entity }]);
    let (id, e) = own
        .entities()
        .find(|(_, e)| e.geometry.is_spline())
        .expect("the spline");
    let EntityGeometry::ControlPointSpline(spline) = &e.geometry else {
        panic!("a spline by control points");
    };
    assert!(
        spline.closed && spline.points.len() <= 32,
        "{} points",
        spline.points.len()
    );
    assert!(apart(&own, id, &fixed) < 1.2e-2);
    assert_eq!(own.regions().expect("regions").len(), 1);
}

#[test]
fn a_corner_of_an_offset_is_rounded_between_two_lines_of_the_user() {
    let (s, _) = build(&[offset_edit(&[1, 2, 3, 4], &outline(0.0), -2.0)]);
    let corner = s
        .entity(of_edge(&s, 1).expect("the bottom"))
        .geometry
        .ends()
        .expect("ends")
        .1;
    let (round, _) = edited(
        &s,
        &[SketchEdit::Fillet {
            corner: named(&s.point(corner).name),
            radius: 3.0,
        }],
    );
    assert!(
        round.has_point(corner) && !round.point(corner).is_taken(),
        "the sharp corner is the user's"
    );
    let (_, derivation) = round.derivations().next().expect("the offset stays");
    assert_eq!(derivation.released.len(), 2);
    assert!(of_edge(&round, 3).is_some() && of_edge(&round, 4).is_some());
    let moved = outline(5.0).offset(-2.0, &[]).expect("offsets");
    let after = round.with_derived(&[moved], &Nowhere).expect("solves");
    assert_eq!(after.entities().count(), round.entities().count());
    assert_eq!(
        after.regions().expect("regions").len(),
        1,
        "the outline is closed still"
    );
}

#[test]
fn an_end_of_an_offset_is_extended_alone_and_a_circle_of_one_is_trimmed() {
    // Two edges in an L: the offset ends free at both ends and meets at the corner.
    let taken = |x: f64| {
        let mut derived = Derived::default();
        let points = [at(x, 0.0), at(x + 30.0, 0.0), at(x + 30.0, 20.0)]
            .into_iter()
            .enumerate()
            .map(|(k, p)| derived.point(DerivedKey::new(Token::Start, vec![model(k as u32 + 1)]), p))
            .collect::<Vec<_>>();
        for (n, start, end) in [(1, points[0], points[1]), (2, points[1], points[2])] {
            derived.entity(
                DerivedKey::new(Token::Projected, vec![model(n)]),
                EntityGeometry::Line(LineEntity { start, end }),
            );
        }
        derived
    };
    let mut edits = vec![offset_edit(&[1, 2], &taken(0.0), 2.0)];
    edits.extend(line_edits(1, 50.0, -10.0, 50.0, 40.0));
    let (s, c) = build(&edits);
    let first = of_edge(&s, 1).expect("the first");
    let corner = s.entity(first).geometry.line().end;
    // Extended over the corner, which the second still ends at.
    let extend = SketchEdit::Extend {
        entity: named(&s.entity(first).name),
        end: named(&s.point(corner).name),
        target: named(&c[3][0]),
    };
    let (longer, _) = edited(&s, &[extend]);
    assert_eq!(ends(&longer, first), [at(0.0, 2.0), at(50.0, 2.0)]);
    let second = of_edge(&longer, 2).expect("the second follows");
    assert_eq!(longer.entity(second).geometry.line().start, corner);
    assert_ne!(longer.entity(first).geometry.line().end, corner);

    let circle = |radius: f64| {
        let mut derived = Derived::default();
        let center = derived.point(DerivedKey::new(Token::Center, vec![model(1)]), at(0.0, 0.0));
        derived.entity(
            DerivedKey::new(Token::Projected, vec![model(1)]),
            EntityGeometry::Circle(CircleEntity { center, radius }),
        );
        derived
    };
    let mut edits = vec![offset_edit(&[1], &circle(10.0), 2.0)];
    edits.extend(line_edits(1, -20.0, 5.0, 20.0, 5.0));
    let (s, _) = build(&edits);
    let entity = named(&s.entity(of_edge(&s, 1).expect("the circle")).name);
    let (cut, _) = edited(
        &s,
        &[SketchEdit::Trim {
            entity,
            pick: at(0.0, 12.0),
        }],
    );
    assert_eq!(cut.derivations().count(), 0);
    let arcs = cut
        .entities()
        .filter(|(_, e)| matches!(e.geometry, EntityGeometry::Arc(_)));
    assert_eq!(arcs.count(), 1);
}

/// Piece `number` of `of` after a later feature cut it.
fn piece(of: &Name, number: u32) -> Name {
    let key = Key {
        evidence: Evidence::Stored(vec![number]),
        rank: NO_RANK,
        ambiguous: false,
    };
    let cut = Name::numbered(None, Token::Extrude, 2);
    Name::linked(of.clone(), Link::new(LinkKind::Piece, cut, key, None))
}

#[test]
fn what_was_taken_over_stays_out_in_every_piece_its_source_comes_into() {
    let edge = |name: Name, from: Vec3, to: Vec3, derived: &mut Derived| {
        let ends = [(Token::Start, from), (Token::End, to)];
        let [start, end] = ends.map(|(role, at)| derived.point(DerivedKey::new(role, vec![name.clone()]), at));
        derived.entity(
            DerivedKey::new(Token::Projected, vec![name]),
            EntityGeometry::Line(LineEntity { start, end }),
        );
    };
    let whole = projected(&[(1, at(0.0, 0.0), at(40.0, 0.0)), (2, at(0.0, 10.0), at(40.0, 10.0))]);
    let mut edits = vec![offset_edit(&[1, 2], &whole, 1.0)];
    edits.extend(line_edits(1, 20.0, -5.0, 20.0, 5.0));
    let (s, _) = build(&edits);
    let entity = named(&s.entity(of_edge(&s, 1).expect("the first")).name);
    let (own, _) = edited(
        &s,
        &[SketchEdit::Trim {
            entity,
            pick: at(30.0, 1.0),
        }],
    );
    let count = own.entities().count();

    // A slot cuts edge 1 in two; edge 2 stays.
    let (left, right) = (piece(&model(1), 1), piece(&model(1), 2));
    let mut cut = Derived::default();
    edge(left.clone(), at(0.0, 0.0), at(15.0, 0.0), &mut cut);
    edge(right.clone(), at(25.0, 0.0), at(40.0, 0.0), &mut cut);
    edge(model(2), at(0.0, 10.0), at(40.0, 10.0), &mut cut);
    let cut = cut.offset(1.0, &[]).expect("offsets");
    let after = own.with_derived(std::slice::from_ref(&cut), &Nowhere).expect("solves");
    assert_eq!(after.entities().count(), count, "no piece of it comes back");
    let released = |s: &Sketch| s.derivations().next().expect("the offset").1.released.clone();
    assert_eq!(released(&after).len(), 2);

    // The names go on with the model, and the next state finds both pieces by them.
    let refreshed = own.refreshed(&after, |_, _| true).expect("other names");
    assert_eq!(released(&refreshed), released(&after));
    assert_eq!(own.refreshed(&after, |_, _| false).map(|s| released(&s)), None);
    let again = refreshed.with_derived(&[cut], &Nowhere).expect("solves");
    assert_eq!(again.entities().count(), count);

    // Its source is gone and comes back.
    let without = projected(&[(2, at(0.0, 10.0), at(40.0, 10.0))])
        .offset(1.0, &[])
        .expect("offsets");
    let gone = own.with_derived(&[without], &Nowhere).expect("solves");
    assert_eq!(gone.entities().count(), count);
    let back = gone
        .with_derived(&[whole.offset(1.0, &[]).expect("offsets")], &Nowhere)
        .expect("solves");
    assert_eq!(back.entities().count(), count);
}

#[test]
fn what_was_taken_over_is_kept_in_the_content_and_in_a_copy() {
    let mut edits = vec![offset_edit(&[1, 2, 3, 4], &outline(0.0), -2.0)];
    edits.extend(line_edits(1, 20.0, 10.0, 20.0, 30.0));
    let (s, _) = build(&edits);
    let entity = named(&s.entity(of_edge(&s, 3).expect("the top")).name);
    let (own, _) = edited(
        &s,
        &[SketchEdit::Trim {
            entity,
            pick: at(30.0, 18.0),
        }],
    );
    let read = Sketch::from_content(sketch_name(), Frame::WORLD, own.content()).expect("reads");
    assert_eq!(read.content(), own.content());
    assert_eq!(read.derivations().next().expect("the offset").1.released.len(), 1);

    // Held, as in a copy, the rest of the offset stays where it is, and an entity of it can be taken over as well.
    let other = Name::numbered(None, Token::Sketch, 7);
    let (content, lost) = own.copy_content();
    assert_eq!(lost.len(), 1);
    let copy = content.renamed(&sketch_name(), &other);
    let (_, derivation) = own.derivations().next().expect("the offset");
    assert_eq!(
        copy.derivations[0].released[0].name,
        derivation.released[0].name.renamed(&sketch_name(), &other)
    );
    let copy = Sketch::from_content(other, Frame::WORLD, copy).expect("reads");
    let bottom = of_edge(&copy, 1).expect("the bottom");
    let split = SketchEdit::Split {
        entity: named(&copy.entity(bottom).name),
        at: SplitPlace::Nearest(at(20.0, 2.0)),
    };
    let (split, _) = edited(&copy, &[split]);
    assert_eq!(split.derivations().next().expect("held still").1.released.len(), 2);
}

#[test]
fn an_offset_knows_whether_it_is_in_place_without_what_was_taken_over() {
    let taken = outline(0.0);
    let (s, _) = build(&[offset_edit(&[1, 2, 3, 4], &taken, -2.0)]);
    let entity = named(&s.entity(of_edge(&s, 3).expect("the top")).name);
    let split = SketchEdit::Split {
        entity,
        at: SplitPlace::Nearest(at(20.0, 18.0)),
    };
    let (own, _) = edited(&s, &[split]);
    let (id, _) = own.derivations().next().expect("the offset");
    let yielded = |x: f64| outline(x).offset(-2.0, &[]).expect("offsets");
    assert!(own.is_in_place(id, &yielded(0.0)));
    assert!(!own.is_in_place(id, &yielded(1.0)));
}

#[test]
fn the_relations_on_a_parallel_stay_on_the_spline_it_becomes() {
    let fixed = parallel(&wave().offset(1.0, &[]).expect("offsets"));
    let end = fixed.curve.eval(fixed.t1);
    let on = fixed.curve.eval(0.4);
    let mut edits = vec![offset_edit(&[1], &wave(), 1.0)];
    edits.extend(line_edits(1, end.x, end.y, end.x + 10.0, end.y + 8.0));
    edits.extend(line_edits(4, on.x, on.y, on.x, on.y + 15.0));
    let (s, c) = build(&edits);
    let curve = s.entity(of_edge(&s, 1).expect("the parallel")).name.clone();
    let last = s
        .point(s.entity(entity_id(&s, &curve)).geometry.ends().expect("ends").1)
        .name
        .clone();
    let (related, _) = edited(
        &s,
        &[
            SketchEdit::MergePoints {
                keep: named(&last),
                remove: named(&c[1][0]),
            },
            condition(G::Tangent {
                curve_a: named(&c[3][0]),
                curve_b: named(&curve),
            }),
            condition(G::PointOnCurve {
                point: named(&c[4][0]),
                curve: named(&curve),
            }),
        ],
    );
    assert_eq!(related.constraints().count(), 2);
    let (own, _) = edited(&related, &[SketchEdit::ConvertSpline { entity: named(&curve) }]);
    assert_eq!(own.constraints().count(), 2, "the tangency and the point on it stay");
    let [from, to] = ends(&own, entity_id(&own, &c[3][0]));
    let spline = own
        .entities()
        .find(|(_, e)| e.geometry.is_spline())
        .expect("the spline")
        .0;
    let placed = own.entity_curve(spline).expect("solved").expect("a curve");
    let along = placed.curve.derivative(placed.t1).normalized().expect("a tangent");
    let of_line = (to - from).normalized().expect("a line");
    assert!(along.cross(of_line).length() < 1e-6);
    let held = position(&own, &c[4][0]);
    assert!(placed.curve.project(held, placed.t0, placed.t1).1 < SOLVED);
}

#[test]
fn a_repeated_line_of_an_offset_that_is_trimmed_is_trimmed_in_every_instance() {
    let mut edits = vec![offset_edit(&[1, 2, 3, 4], &outline(0.0), -2.0)];
    edits.extend(line_edits(1, 20.0, 10.0, 20.0, 30.0));
    let (s, _) = build(&edits);
    let top = of_edge(&s, 3).expect("the top");
    let (row, c) = edited(
        &s,
        &[SketchEdit::AddPattern {
            seeds: vec![named(&s.entity(top).name)],
            layout: PatternSpec::Linear {
                first: PatternDirection {
                    step: StepSpec::New(LinearStep {
                        along: None,
                        reverse: false,
                        distance: 100.0,
                    }),
                    spacing: Spacing::Step,
                    count: 3,
                },
                second: None,
            },
            expressions: Default::default(),
            skipped: Vec::new(),
        }],
    );
    let entity = named(&row.entity(top).name);
    let (cut, _) = edited(
        &row,
        &[SketchEdit::Trim {
            entity,
            pick: at(30.0, 18.0),
        }],
    );
    let pattern = cut.pattern(cut.pattern_id(&c[0][0]).expect("the pattern"));
    let [seed] = pattern.seeds[..] else {
        panic!("one seed");
    };
    assert!(!cut.entity(seed).is_taken());
    let third = Sketch::instance_name(&c[0][0], &cut.entity(seed).name, (3, 1));
    let [start, end] = ends(&cut, entity_id(&cut, &third));
    assert!(
        start.dist(at(220.0, 18.0)) < SOLVED && end.dist(at(202.0, 18.0)) < SOLVED,
        "{start:?} {end:?}"
    );
}

#[test]
fn an_entity_converted_from_the_model_stays_its_image() {
    let fixed = wave();
    let convert = SketchEdit::AddDerivation {
        kind: DerivationKind::Convert,
        sources: vec![Reference::restore(EntityKind::Edge, model(1))],
        construction: false,
        derived: fixed,
    };
    let (s, c) = build(&[convert]);
    let curve = &c[0][FIRST_YIELDED];
    let refused = Some(SketchError::Derived(curve.clone()));
    for edit in [
        SketchEdit::ConvertSpline { entity: named(curve) },
        SketchEdit::RaiseSplineDegree { entity: named(curve) },
        SketchEdit::InsertSplinePoint {
            entity: named(curve),
            near: at(10.0, 6.0),
        },
        SketchEdit::Split {
            entity: named(curve),
            at: SplitPlace::Nearest(at(10.0, 6.0)),
        },
    ] {
        assert_eq!(s.edit(&[edit]).err(), refused);
    }
}

#[test]
fn the_spline_passes_through_what_lies_on_the_parallel() {
    let fixed = parallel(&wave().offset(1.0, &[]).expect("offsets"));
    let on = |share: f64| fixed.curve.eval(fixed.t0 + share * (fixed.t1 - fixed.t0));
    let mut edits = vec![offset_edit(&[1], &wave(), 1.0)];
    // Three lines up from the parallel, each held on it.
    for (k, share) in [0.3, 0.5, 0.75].into_iter().enumerate() {
        let from = on(share);
        edits.extend(line_edits(1 + 3 * k, from.x, from.y, from.x, from.y + 15.0));
    }
    let (s, c) = build(&edits);
    let entity = named(&s.entity(of_edge(&s, 1).expect("the parallel")).name);
    let hold = [1, 4, 7].map(|k| {
        condition(G::PointOnCurve {
            point: named(&c[k][0]),
            curve: entity.clone(),
        })
    });
    let (s, _) = edited(&s, &hold);
    let place = |s: &Sketch, k: usize| s.point(s.point_id(&c[k][0]).expect("a point")).position;

    let trim = SketchEdit::Trim {
        entity: entity.clone(),
        pick: on(0.4),
    };
    let (trimmed, _) = edited(&s, &[trim]);
    let pieces = trimmed.entities().filter(|(_, e)| e.geometry.is_spline());
    let pieces: Vec<[Vec3; 2]> = pieces.map(|(id, _)| ends(&trimmed, id)).collect();
    assert_eq!(pieces.len(), 2, "cut at the lines on both sides");
    let cuts = [1, 4].map(|k| place(&trimmed, k));
    assert!(pieces[0][1].dist(cuts[0]) < LINEAR_RESOLUTION, "{pieces:?} at {cuts:?}");
    assert!(pieces[1][0].dist(cuts[1]) < LINEAR_RESOLUTION, "{pieces:?} at {cuts:?}");

    let split = SketchEdit::Split {
        entity: entity.clone(),
        at: SplitPlace::At(named(&c[7][0])),
    };
    let (split, _) = edited(&s, &[split]);
    assert_eq!(split.entities().filter(|(_, e)| e.geometry.is_spline()).count(), 2);
    assert!(place(&split, 7).dist(place(&s, 7)) < LINEAR_RESOLUTION);

    let (own, _) = edited(&s, &[SketchEdit::ConvertSpline { entity }]);
    let (id, _) = own
        .entities()
        .find(|(_, e)| e.geometry.is_spline())
        .expect("the spline");
    let curve = own.entity_curve(id).expect("solved").expect("a curve");
    for k in [1, 4, 7] {
        let (_, distance) = curve.curve.project(place(&own, k), curve.t0, curve.t1);
        assert!(distance < 1e-3 * LINEAR_RESOLUTION, "{distance}");
    }
    let length = fixed.curve.length(fixed.t0, fixed.t1).expect("a length");
    assert!(apart(&own, id, &fixed) < 1e-4 * length);
}

#[test]
fn many_points_on_a_parallel_take_more_control_points() {
    let fixed = parallel(&wave().offset(1.0, &[]).expect("offsets"));
    let count = 30;
    let mut edits = vec![offset_edit(&[1], &wave(), 1.0)];
    edits.extend((1..count).map(|k| {
        SketchEdit::AddPoint {
            position: fixed
                .curve
                .eval(fixed.t0 + f64::from(k) / f64::from(count) * (fixed.t1 - fixed.t0)),
        }
    }));
    let (s, c) = build(&edits);
    let entity = named(&s.entity(of_edge(&s, 1).expect("the parallel")).name);
    let (own, _) = edited(&s, &[SketchEdit::ConvertSpline { entity }]);
    let (id, _) = own
        .entities()
        .find(|(_, e)| e.geometry.is_spline())
        .expect("the spline");
    let curve = own.entity_curve(id).expect("solved").expect("a curve");
    for name in c[1..].iter().map(|names| &names[0]) {
        let point = own.point(own.point_id(name).expect("a point")).position;
        assert!(curve.curve.project(point, curve.t0, curve.t1).1 < LINEAR_RESOLUTION);
    }
    assert!(own.entity(id).geometry.points().len() > count as usize);
}
