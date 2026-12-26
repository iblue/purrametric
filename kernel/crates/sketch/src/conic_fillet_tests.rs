//! Tests of the fillet at a corner with a conic: that the conic stays the same curve up to where the round touches it,
//! that the sharp corner stays on it, what becomes of its points, its legs and its relations, and which corners none
//! gets.

use std::f64::consts::FRAC_PI_2;

use pm_geometric_algorithms::GeometricAlgorithmsCurve;
use pm_geometry::CurveEval;
use pm_naming::Name;
use pm_numerics::{Vec2, Vec3, sin_cos};

use crate::chamfer::ChamferSize;
use crate::conic_operations_tests::{assert_each_has_its_legs, instance, with_row};
use crate::conic_tests::{Implicit, OFF, again, by_name, conic, curve_of, fullness, points, solved};
use crate::constraint::{Constraint, GeometricConstraint as G, ValueConstraint as V};
use crate::edit::SketchEdit;
use crate::error::SketchError;
use crate::fillet::FILLET_CREATES;
use crate::id::{EntityId, SketchPointId};
use crate::sketch::Sketch;
use crate::test_support::{arc, empty, line, named, point};

/// What a conic meets at its corner.
const PARTNERS: [&str; 3] = ["line", "arc", "conic"];

/// The fillet of the corner at a point.
fn fillet(s: &Sketch, corner: SketchPointId, radius: f64) -> SketchEdit {
    SketchEdit::Fillet {
        corner: named(&s.point(corner).name),
        radius,
    }
}

/// A conic and another curve that meet in the origin at an angle of 100° at the start: the conic with an end there, its
/// start where `starts`, and the other one on a point of its own there where `apart`. The corner, the conic and the
/// other curve.
fn corner(partner: &str, starts: bool, apart: bool) -> (Sketch, SketchPointId, EntityId, EntityId) {
    let mut s = empty();
    let (far, apex) = (Vec2::new(34.0, 18.0), Vec2::new(22.0, 0.0));
    let (start, end) = if starts { (Vec2::ZERO, far) } else { (far, Vec2::ZERO) };
    let id = conic(&mut s, start, end, apex, 0.7);
    let c = points(&s, id);
    let at = if starts { c.start } else { c.end };
    let there = if apart { point(&mut s, 0.0, 0.0) } else { at };
    let (sin, cos) = sin_cos(100.0_f64.to_radians());
    let along = Vec2::new(cos, sin);
    let other = match partner {
        "line" | "short line" => {
            let to = along * if partner == "line" { 30.0 } else { 4.0 };
            let to = point(&mut s, to.x, to.y);
            line(&mut s, there, to)
        }
        "arc" => {
            // About a centre to the left, a quarter of a circle of the radius 25.
            let center = Vec2::new(-along.y, along.x) * 25.0;
            let on = |angle: f64| {
                let (sin, cos) = sin_cos(angle);
                center + along * (25.0 * sin) - (center * cos)
            };
            let [center, mid, end] = [center, on(FRAC_PI_2 / 2.0), on(FRAC_PI_2)].map(|p| point(&mut s, p.x, p.y));
            arc(&mut s, center, there, mid, end)
        }
        _ => {
            let far = along * 20.0 + Vec2::new(-8.0, 14.0);
            let other = conic(&mut s, Vec2::ZERO, far, along * 20.0, 0.4);
            let own = points(&s, other).start;
            if !apart {
                s.merge(there, own).expect("they lie on each other");
            }
            other
        }
    };
    (solved(&s), at, id, other)
}

/// How far the places of the curve of `now` lie at most from the curve of `was`, over the whole of `now`.
fn beside([before, was]: [&Sketch; 2], id: EntityId, now: EntityId) -> f64 {
    let (whole, part) = (
        curve_of(before, id),
        was.entity_curve(now).expect("valid").expect("a curve"),
    );
    let truth = before.entity_curve(id).expect("valid").expect("a curve");
    let places = (0..=20).map(|k| part.t0 + (part.t1 - part.t0) * f64::from(k) / 20.0);
    places
        .map(|t| whole.project(part.curve.eval(t), truth.t0, truth.t1).1)
        .fold(0.0, f64::max)
}

/// The object with this name.
fn arc_named(s: &Sketch, name: &Name) -> EntityId {
    s.entity_id(name).expect("the round")
}

/// The angle between two curves of the sketch at the point where one ends and the other starts, as the sine.
pub(crate) fn kink(s: &Sketch, a: EntityId, b: EntityId) -> f64 {
    let at = s.common_point(a, b).expect("they meet");
    let along = |e: EntityId| {
        let curve = s.entity_curve(e).expect("valid").expect("a curve");
        let t = if curve.start == Some(at) { curve.t0 } else { curve.t1 };
        curve.curve.derivative(t).normalized().expect("regular")
    };
    along(a).cross(along(b)).length()
}

#[test]
fn a_corner_of_a_conic_is_rounded_and_every_curve_stays_where_it_was() {
    for partner in PARTNERS {
        for (starts, apart) in [(true, false), (false, false), (true, true), (false, true)] {
            let case = format!("{partner}, {starts}, {apart}");
            let (before, at, id, other) = corner(partner, starts, apart);
            assert_eq!(before.corner_partners().len(), if apart { 2 } else { 0 }, "{case}");
            let (after, created) = before
                .edit(&[fillet(&before, at, 5.0)])
                .unwrap_or_else(|e| panic!("{case}: {e:?}"));
            assert!(created[0].len() >= FILLET_CREATES, "{case}");
            let round = arc_named(&after, &created[0][0]);
            let radius = {
                let r = after.entity(round).geometry.arc();
                after.point(r.center).position.dist(after.point(r.start).position)
            };
            assert!((radius - 5.0).abs() < OFF, "{case}: {radius}");
            for (was, now) in [(id, again(&before, id, &after)), (other, again(&before, other, &after))] {
                let off = beside([&before, &after], was, now);
                assert!(off < OFF, "{case}: {off} beside the curve it was");
                assert!(kink(&after, now, round) < 1e-6, "{case}: {}", kink(&after, now, round));
            }
            // The sharp corner is where it was, on both, and the sketch as free as before.
            assert!(after.point(at).position.length() < OFF, "{case}");
            // An own point there was merged first, which takes its two degrees.
            let free = before.analysis().degrees_of_freedom - if apart { 2 } else { 0 };
            assert_eq!(after.analysis().degrees_of_freedom, free, "{case}");
            assert_each_has_its_legs(&after, if partner == "conic" { 2 } else { 1 });
        }
    }
}

#[test]
fn the_radius_of_a_round_at_a_conic_can_be_changed() {
    for partner in PARTNERS {
        let (before, at, id, other) = corner(partner, true, false);
        let (rounded, created) = before.edit(&[fillet(&before, at, 5.0)]).expect("a round");
        let radius = created[0][FILLET_CREATES - 1].clone();
        for value in [2.0, 9.0] {
            let edit = SketchEdit::SetValue {
                constraint: named(&radius),
                value,
            };
            let (after, _) = rounded
                .edit(&[edit])
                .unwrap_or_else(|e| panic!("{partner}, {value}: {e:?}"));
            let round = arc_named(&after, &created[0][0]);
            let r = after.entity(round).geometry.arc();
            let is = after.point(r.center).position.dist(after.point(r.start).position);
            assert!((is - value).abs() < OFF, "{partner}: {is} instead of {value}");
            for e in [id, other] {
                assert!(
                    kink(&after, again(&before, e, &after), round) < 1e-6,
                    "{partner}, {value}"
                );
            }
        }
    }
}

#[test]
fn what_holds_the_sharp_corner_and_the_other_end_of_the_conic_stays_and_its_fullness_goes() {
    let (mut s, at, id, other) = corner("line", true, false);
    let c = points(&s, id);
    let far = s.point(c.end).position;
    let [aside, below] = [(-10.0, 0.0), (far.x + 20.0, far.y + 60.0)].map(|(x, y)| point(&mut s, x, y));
    let tangent = line(&mut s, c.end, below);
    let held = [
        Constraint::Geometric(G::Tangent {
            curve_a: id,
            curve_b: tangent,
        }),
        Constraint::Value(V::Rho { conic: id, value: 0.7 }),
        Constraint::Value(V::PointPointDistance {
            a: at,
            b: aside,
            value: 10.0,
        }),
    ];
    let edits: Vec<SketchEdit> = held.into_iter().map(|c| by_name(&s, c)).collect();
    let (before, names) = s.edit(&edits).expect("they are met about where it is");
    let (after, _) = before.edit(&[fillet(&before, at, 5.0)]).expect("a round");
    let there = |name: &Name| after.constraints().any(|(_, c)| c.name == *name);
    assert!(there(&names[0][0]), "the tangency at the other end");
    assert!(!there(&names[1][0]), "the fullness was that of the whole conic");
    assert!(there(&names[2][0]), "the dimension to the sharp corner");
    let now = again(&before, id, &after);
    assert!(kink(&after, now, again(&before, tangent, &after)) < 1e-6);
    assert!((after.point(at).position.dist(after.point(aside).position) - 10.0).abs() < OFF);
    assert!((fullness(&after, now) - 0.7).abs() > 0.01, "a part of it is less full");
    assert!(
        beside([&before, &after], id, now) < OFF
            && beside([&before, &after], other, again(&before, other, &after)) < OFF
    );
}

#[test]
fn a_point_the_conic_passes_through_by_its_shoulder_holds_it_after_the_round_too() {
    let (mut s, at, id, _) = corner("line", true, false);
    let shoulder = points(&s, id).shoulder;
    // A line of the user from the shoulder.
    let to = point(&mut s, 60.0, -20.0);
    let hanging = line(&mut s, shoulder, to);
    let before = solved(&s);
    let (after, _) = before.edit(&[fillet(&before, at, 5.0)]).expect("a round");
    let hangs = after.entity(again(&before, hanging, &after)).geometry.points()[0];
    assert_eq!(hangs, shoulder, "the line stays on its point");
    assert!(after.point(shoulder).position.dist(before.point(shoulder).position) < OFF);
    assert_ne!(points(&after, again(&before, id, &after)).shoulder, shoulder);
}

#[test]
fn the_part_of_a_conic_beside_a_round_is_the_conic_of_its_own_triangle() {
    let (before, at, id, _) = corner("line", true, false);
    let (after, _) = before.edit(&[fillet(&before, at, 5.0)]).expect("a round");
    let now = again(&before, id, &after);
    let whole = Implicit::of(&before, id);
    let part = Implicit::of(&after, now);
    // `Implicit::of` checks that the shoulder lies on the median; every place of the part is one of the whole.
    for k in 0..=10 {
        let q = curve_of(&after, now).eval(f64::from(k) / 10.0).xy();
        assert!(whole.distance(q).abs() < OFF && part.distance(q).abs() < OFF, "{k}");
    }
}

#[test]
fn a_corner_that_takes_no_round_or_no_chamfer_is_refused_with_the_conic() {
    let (s, at, id, other) = corner("line", true, false);
    let name = |e: EntityId| s.entity(e).name.clone();
    let refused = |edit: SketchEdit| s.edit(&[edit]).map(drop).expect_err("refused");
    assert_eq!(
        refused(SketchEdit::Chamfer {
            corner: named(&s.point(at).name),
            first: named(&name(other)),
            size: ChamferSize::Equal { distance: 2.0 },
        }),
        SketchError::WrongEntityKind(name(id)),
        "a chamfer is measured along lines"
    );
    // The conic bends into the corner; the line is too short beside it.
    assert_eq!(refused(fillet(&s, at, 20.0)), SketchError::Degenerate(name(id)));
    let (beside, at_line, _, short) = corner("short line", true, false);
    let out = beside.edit(&[fillet(&beside, at_line, 6.0)]).map(drop);
    assert_eq!(out, Err(SketchError::Degenerate(beside.entity(short).name.clone())));
    // The apex and the shoulder are no corners, nor is an end alone.
    let c = points(&s, id);
    for p in [c.apex, c.shoulder, c.end] {
        assert!(
            matches!(refused(fillet(&s, p, 1.0)), SketchError::WrongEntityKind(_)),
            "{p:?}"
        );
    }
    // A line that runs along the leg of the conic goes straight on.
    let mut straight = empty();
    let id = conic(
        &mut straight,
        Vec2::ZERO,
        Vec2::new(34.0, 18.0),
        Vec2::new(22.0, 0.0),
        0.7,
    );
    let start = points(&straight, id).start;
    let back = point(&mut straight, -20.0, 0.0);
    line(&mut straight, start, back);
    let straight = solved(&straight);
    let corner = straight.point(start).name.clone();
    let out = straight.edit(&[fillet(&straight, start, 1.0)]).map(drop);
    assert_eq!(out, Err(SketchError::Degenerate(corner)));
}

#[test]
fn a_conic_that_little_is_left_of_stays_where_it_is() {
    // The line leaves the corner nearly along the conic, and the round between the two lies beyond the bend: the leg
    // there is left with a hundredth of its length, which is what the round asks for and takes nothing along.
    let mut s = empty();
    let (start, end, apex) = (Vec2::new(20.0, -50.0), Vec2::new(0.0, -31.0), Vec2::new(-41.5, 24.2));
    let id = conic(&mut s, start, end, apex, 0.62);
    let corner = points(&s, id).start;
    let far = point(&mut s, -29.8, 13.7);
    let other = line(&mut s, corner, far);
    let before = solved(&s);
    let (after, created) = before.edit(&[fillet(&before, corner, 1.75)]).expect("a round fits");
    let leg = |s: &Sketch, id| {
        let c = points(s, id);
        s.point(c.start).position.dist(s.point(c.apex).position)
    };
    let left = leg(&after, again(&before, id, &after)) / leg(&before, id);
    assert!(left < 0.01, "a hundredth is left of the leg: {left}");
    let round = arc_named(&after, &created[0][0]);
    for (was, now) in [(id, again(&before, id, &after)), (other, again(&before, other, &after))] {
        let off = beside([&before, &after], was, now);
        assert!(off < OFF, "{off} beside the curve it was");
        assert!(kink(&after, now, round) < 1e-6);
    }
    for p in [points(&before, id).end, far, corner] {
        let moved = after.point(p).position.dist(before.point(p).position);
        assert!(moved < OFF, "moved by {moved}");
    }
}

#[test]
fn a_round_at_the_corner_of_a_seed_is_in_every_instance_and_one_in_an_instance_is_there_alone() {
    for (partner, starts) in PARTNERS
        .into_iter()
        .flat_map(|partner| [(partner, true), (partner, false)])
    {
        let case = format!("{partner}, {starts}");
        let (s, at, id, other) = corner(partner, starts, false);
        let s = with_row(&s, &[id, other], 90.0, 3);
        let curves = |s: &Sketch| s.entities().filter(|(_, e)| !e.construction).count();
        assert_eq!(curves(&s), 6, "{case}");
        let (after, created) = s
            .edit(&[fillet(&s, at, 5.0)])
            .unwrap_or_else(|e| panic!("{case}: {e:?}"));
        assert_eq!(curves(&after), 9, "{case}");
        for e in [
            again(&s, id, &after),
            again(&s, other, &after),
            arc_named(&after, &created[0][0]),
        ] {
            // The seed is the first instance.
            for k in 2..=3 {
                let copy = instance(&after, e, k).expect("an instance of the seed");
                let points = [e, copy].map(|e| after.entity(e).geometry.points());
                for (&p, &q) in points[0].iter().zip(&points[1]) {
                    let moved = after.point(q).position - after.point(p).position;
                    assert!(
                        moved.dist(Vec3::X * (90.0 * f64::from(k - 1))) < OFF,
                        "{case}, {k}: {moved:?}"
                    );
                }
            }
        }
        let c = points(&s, instance(&s, id, 2).expect("the conic in the second instance"));
        let there = if starts { c.start } else { c.end };
        let (after, _) = s
            .edit(&[fillet(&s, there, 5.0)])
            .unwrap_or_else(|e| panic!("{case}: {e:?}"));
        assert_eq!(curves(&after), 7, "{case}");
        assert!(
            points(&after, again(&s, id, &after)).start == points(&s, id).start,
            "{case}: the seed keeps its corner"
        );
    }
}

#[test]
fn a_round_at_a_mirrored_corner_leaves_the_image_as_it_was() {
    let (mut s, at, id, other) = corner("line", true, false);
    let [below, above] = [(-60.0, -50.0), (-60.0, 50.0)].map(|(x, y)| point(&mut s, x, y));
    let axis = line(&mut s, below, above);
    let s = solved(&s);
    let mirrored = SketchEdit::Mirror {
        entities: [id, other].map(|e| named(&s.entity(e).name)).to_vec(),
        line: named(&s.entity(axis).name),
    };
    let (s, names) = s.edit(&[mirrored]).expect("mirrored");
    let (after, _) = s.edit(&[fillet(&s, at, 5.0)]).expect("a round");
    for name in &names[0] {
        if let (Ok(was), Ok(is)) = (s.entity_id(name), after.entity_id(name)) {
            for (p, q) in s
                .entity(was)
                .geometry
                .points()
                .into_iter()
                .zip(after.entity(is).geometry.points())
            {
                assert!(
                    s.point(p).position.dist(after.point(q).position) < OFF,
                    "{}",
                    name.to_text()
                );
            }
        }
    }
    assert!(after.point(at).position.length() < OFF);
}
