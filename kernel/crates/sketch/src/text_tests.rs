//! Tests of texts: their strokes, the regions they bound, their points in the solver, and the edits they refuse.

use pm_geometry::{Curve, CurveEval};
use pm_naming::RegionSide;
use pm_numerics::Vec3;

use crate::constraint::ValueConstraint;
use crate::edit::{SketchEdit, SplitPlace};
use crate::entity::EntityGeometry;
use crate::error::SketchError;
use crate::test_support::{build, created, dimension, empty, entity_id, line_edits, position, sample_text, text_edits};
use crate::text::{TEXT_HEIGHT_EM, TextEntity, stroke_name};

#[test]
fn a_text_has_its_strokes_as_curves_and_no_single_curve() {
    let (s, c) = build(&text_edits(0, (1.0, 2.0), 7.2, "AO"));
    let text = entity_id(&s, &c[2][0]);
    assert_eq!(s.entity(text).name.to_text(), "Sketch 1 / Text 1");
    assert_eq!(s.entity_curve(text), Ok(None));
    let curves = s.entity_curves(text).expect("valid");
    // The square of A, four lines; the round O, four quadratic pieces.
    assert_eq!(curves.len(), 8);
    assert!(curves[..4].iter().all(|n| matches!(n.curve.curve, Curve::Line(_))));
    assert!(curves[4..].iter().all(|n| matches!(n.curve.curve, Curve::Nurbs(_))));
    for (i, n) in curves.iter().enumerate() {
        assert_eq!(n.name, stroke_name(&c[2][0], i));
        assert_eq!((n.curve.start, n.curve.end, n.curve.closed), (None, None, false));
        assert_eq!(s.named_curve(&n.name).expect("valid").as_ref(), Some(&n.curve));
    }
    // Stroke 2 runs along the top of the square, 7 above the baseline, from x = 1 to x = 6 at an em of 10.
    let top = &curves[1].curve;
    assert!(top.curve.eval(top.t0).dist(Vec3::new(1.0, 9.0, 0.0)) < 1e-12);
    assert!(top.curve.eval(top.t1).dist(Vec3::new(6.0, 9.0, 0.0)) < 1e-12);
    assert_eq!(s.named_curve(&stroke_name(&c[2][0], 8)), Ok(None), "beyond the strokes");
}

#[test]
fn every_closed_contour_of_a_text_bounds_a_region_named_by_its_strokes() {
    let (s, c) = build(&text_edits(0, (0.0, 0.0), 7.2, "AÄ"));
    let regions = s.regions().expect("regions");
    // The square of A, and the two squares of Ä.
    assert_eq!(regions.len(), 3);
    let first = regions
        .iter()
        .find(|r| r.bounds.iter().any(|b| b.entity == stroke_name(&c[2][0], 0)))
        .expect("the region of A");
    assert_eq!(first.bounds.len(), 4);
    // A TrueType contour runs clockwise around its area: the region lies to the right of its strokes.
    assert!(first.bounds.iter().all(|b| b.side == RegionSide::Right));
    assert!((first.loops[0].signed_area().expect("converges") - 35.0).abs() < 1e-9);
}

#[test]
fn a_line_through_a_text_cuts_its_strokes() {
    let mut edits = text_edits(0, (0.0, 0.0), 7.2, "A");
    edits.extend(line_edits(3, -2.0, 3.0, 7.0, 3.0));
    let (s, _) = build(&edits);
    let regions = s.regions().expect("regions");
    assert_eq!(regions.len(), 2, "the line halves the square");
    let mut areas: Vec<f64> = regions
        .iter()
        .map(|r| r.loops[0].signed_area().expect("converges"))
        .collect();
    areas.sort_by(f64::total_cmp);
    assert!(
        (areas[0] - 15.0).abs() < 1e-9 && (areas[1] - 20.0).abs() < 1e-9,
        "{areas:?}"
    );
}

#[test]
fn the_strokes_follow_the_points_of_the_text() {
    let mut edits = text_edits(0, (0.0, 0.0), 7.2, "A");
    // A height of 14.4: an em of 20, a square of 10 × 14.
    edits.push(dimension(ValueConstraint::PointPointDistance {
        a: created(0, 0),
        b: created(1, 0),
        value: 2.0 * 7.2,
    }));
    let (s, c) = build(&edits);
    let height = position(&s, &c[0][0]).dist(position(&s, &c[1][0]));
    assert!((height - 14.4).abs() < 1e-7);
    let regions = s.regions().expect("regions");
    let em = height / TEXT_HEIGHT_EM;
    assert!((regions[0].loops[0].signed_area().expect("converges") - 0.5 * 0.7 * em * em).abs() < 1e-6);
}

#[test]
fn a_changed_text_keeps_its_name_and_points() {
    let (s, c) = build(&text_edits(0, (0.0, 0.0), 7.2, "A"));
    let changed = s.set_text(&c[2][0], sample_text("AA")).expect("changed");
    let id = entity_id(&changed, &c[2][0]);
    let EntityGeometry::Text(t) = &changed.entity(id).geometry else {
        panic!("a text");
    };
    assert_eq!(t.content.text(), "AA");
    assert_eq!(changed.entity_curves(id).expect("valid").len(), 8);
    assert_eq!(changed.regions().expect("regions").len(), 2);
    assert!(position(&changed, &c[1][0]).dist(Vec3::new(0.0, 7.2, 0.0)) < 1e-12);
    let line = build(&line_edits(0, 0.0, 0.0, 1.0, 0.0));
    assert_eq!(
        line.0.set_text(&line.1[2][0], sample_text("A")).err(),
        Some(SketchError::WrongEntityKind(line.1[2][0].clone()))
    );
}

#[test]
fn a_text_without_an_outline_has_no_curve_and_bounds_nothing() {
    let (s, c) = build(&text_edits(0, (0.0, 0.0), 7.2, " \n "));
    assert!(s.entity_curves(entity_id(&s, &c[2][0])).expect("valid").is_empty());
    assert!(s.regions().expect("regions").is_empty());
}

#[test]
fn a_text_on_one_point_is_degenerate() {
    let edits = vec![
        SketchEdit::AddPoint { position: Vec3::ZERO },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Text(TextEntity {
                origin: created(0, 0),
                top: created(0, 0),
                content: sample_text("A"),
            }),
            construction: false,
        },
    ];
    assert!(matches!(empty().edit(&edits), Err(SketchError::Degenerate(_))));
}

#[test]
fn a_text_is_neither_split_trimmed_nor_extended_to() {
    let mut edits = text_edits(0, (0.0, 0.0), 7.2, "A");
    edits.extend(line_edits(3, -2.0, 3.0, -1.0, 3.0));
    let (s, c) = build(&edits);
    assert_eq!(
        s.split(&c[2][0], SplitPlace::At(c[0][0].clone())).err(),
        Some(SketchError::WrongEntityKind(c[2][0].clone()))
    );
    assert_eq!(
        s.trim(&c[2][0], Vec3::new(0.0, 1.0, 0.0)).err(),
        Some(SketchError::WrongEntityKind(c[2][0].clone()))
    );
    assert_eq!(
        s.extend(&c[5][0], &c[4][0], &c[2][0]).err(),
        Some(SketchError::WrongEntityKind(c[2][0].clone()))
    );
}

#[test]
fn a_line_through_a_text_is_trimmed_at_its_strokes() {
    let mut edits = text_edits(0, (0.0, 0.0), 7.2, "A");
    edits.extend(line_edits(3, -2.0, 3.0, 7.0, 3.0));
    let (s, c) = build(&edits);
    // Picked inside the square: the piece between the two sides of the square goes.
    let trimmed = s.trim(&c[5][0], Vec3::new(2.5, 3.0, 0.0)).expect("trimmed");
    let lines: Vec<_> = trimmed
        .entities()
        .filter(|(_, e)| matches!(e.geometry, EntityGeometry::Line(_)))
        .map(|(id, _)| trimmed.entity_curve(id).expect("valid").expect("a curve"))
        .collect();
    assert_eq!(lines.len(), 2);
    let mut lengths: Vec<f64> = lines.iter().map(|l| l.t1 - l.t0).collect();
    lengths.sort_by(f64::total_cmp);
    assert!(
        (lengths[0] - 2.0).abs() < 1e-9 && (lengths[1] - 2.0).abs() < 1e-9,
        "{lengths:?}"
    );
}
