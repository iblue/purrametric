//! Tests of the helix: where it starts and how it rises and turns by its size, hand, start angle, direction and taper,
//! the circles it takes, its failures, and how it is found, hidden and refreshed.

use std::f64::consts::{FRAC_PI_2, TAU};
use std::sync::Arc;

use pm_geometry::{Curve, CurveEval};
use pm_naming::{EntityKind, Reference, Token};
use pm_numerics::{Vec3, sin_cos};
use pm_sketch::{ArcEntity, EntityGeometry, SketchEdit};

use crate::plane_tests::sketch_of_objects;
use crate::prelude::*;
use crate::tests::{circle, created, extrude_with, sketch_on};
use crate::{
    BasePlane, EndCondition, ExtrudeExtent, Feature, FeatureError, HelixFeature, HelixSize, Located, ParameterError,
    Part, PlaneChoice, ReferenceError,
};

/// The settings of a helix beyond its circle and size, as the user sets them.
#[derive(Clone, Copy)]
struct Turning {
    taper: f64,
    left_handed: bool,
    start_angle: f64,
    reverse: bool,
}

/// A right-handed helix along the normal of its circle from its x axis, without a taper.
const PLAIN: Turning = Turning {
    taper: 0.0,
    left_handed: false,
    start_angle: 0.0,
    reverse: false,
};

/// The helix about `circle` of `size` turning as `turning` in `part`: its curve over [0, 1], or the failure of its
/// feature.
fn made(part: &mut Part, circle: &Reference, size: HelixSize, turning: Turning) -> Result<Curve, FeatureError> {
    let name = part.new_feature_name(Token::Helix);
    let feature = HelixFeature::new(
        name.clone(),
        circle.clone(),
        size,
        turning.taper,
        turning.left_handed,
        turning.start_angle,
        turning.reverse,
    );
    let at = part.insert(Feature::Helix(feature));
    if let Err(failure) = part.regenerate(at) {
        part.remove(at);
        return Err(failure.error);
    }
    let state = part.state_after(at).expect("computed");
    let Some(Located::Curve(c)) = state.locate(&name) else {
        panic!("the curve is in the state");
    };
    let [piece] = state.curve_at(c).chain().pieces() else {
        panic!("a helix is one piece");
    };
    assert_eq!((piece.t0, piece.t1, piece.reversed), (0.0, 1.0, false));
    Ok(piece.curve.clone())
}

/// Asserts that the helix runs at the radius `radius(h)` about the vertical axis through `centre`, rising by `rise`
/// over [0, 1] (negative: falling), turned at t by `angle(t)` from the x axis about +z.
fn assert_winds(curve: &Curve, centre: Vec3, rise: f64, radius: impl Fn(f64) -> f64, angle: impl Fn(f64) -> f64) {
    for k in 0..=24 {
        let t = k as f64 / 24.0;
        let (s, c) = sin_cos(angle(t));
        let height = rise * t;
        let expected = centre + Vec3::new(c, s, 0.0) * radius(height.abs()) + Vec3::Z * height;
        assert!(
            curve.eval(t).dist(expected) < 1e-9,
            "at {t}: {:?} instead of {expected:?}",
            curve.eval(t)
        );
    }
}

/// The circle of radius 2 about (20, 0) on Top of [`sketch_of_objects`], with the part.
fn circle_on_top() -> (Part, Reference) {
    let (part, _, [_, _, circle]) = sketch_of_objects();
    (part, circle)
}

#[test]
fn a_helix_starts_on_its_circle_at_the_start_angle_and_rises_along_its_normal() {
    let (mut part, circle) = circle_on_top();
    let size = HelixSize::PitchRevolutions {
        pitch: 1.5,
        revolutions: 2.25,
    };
    let curve = made(&mut part, &circle, size, PLAIN).expect("a helix");
    let centre = Vec3::new(20.0, 0.0, 0.0);
    assert_winds(&curve, centre, 1.5 * 2.25, |_| 2.0, |t| TAU * 2.25 * t);
    let turned = Turning {
        start_angle: FRAC_PI_2,
        ..PLAIN
    };
    let curve = made(&mut part, &circle, size, turned).expect("a helix");
    assert_winds(&curve, centre, 1.5 * 2.25, |_| 2.0, |t| FRAC_PI_2 + TAU * 2.25 * t);
}

#[test]
fn the_three_ways_to_size_a_helix_give_the_same_curve() {
    let (mut part, circle) = circle_on_top();
    let sizes = [
        HelixSize::PitchRevolutions {
            pitch: 2.0,
            revolutions: 3.5,
        },
        HelixSize::HeightRevolutions {
            height: 7.0,
            revolutions: 3.5,
        },
        HelixSize::HeightPitch {
            height: 7.0,
            pitch: 2.0,
        },
    ];
    for size in sizes {
        assert_eq!(size.resolved(), Ok((2.0, 7.0, 3.5)));
        let curve = made(&mut part, &circle, size, PLAIN).expect("a helix");
        assert_winds(&curve, Vec3::new(20.0, 0.0, 0.0), 7.0, |_| 2.0, |t| TAU * 3.5 * t);
    }
}

#[test]
fn a_left_handed_helix_turns_clockwise_and_a_reversed_one_runs_against_the_normal() {
    let (mut part, circle) = circle_on_top();
    let size = HelixSize::HeightRevolutions {
        height: 5.0,
        revolutions: 1.25,
    };
    let centre = Vec3::new(20.0, 0.0, 0.0);
    let left = Turning {
        left_handed: true,
        ..PLAIN
    };
    let curve = made(&mut part, &circle, size, left).expect("a helix");
    assert_winds(&curve, centre, 5.0, |_| 2.0, |t| -TAU * 1.25 * t);
    // Reversed, the axis is −z: a right-handed helix about it turns clockwise seen from above as it falls.
    let reversed = Turning { reverse: true, ..PLAIN };
    let curve = made(&mut part, &circle, size, reversed).expect("a helix");
    assert_winds(&curve, centre, -5.0, |_| 2.0, |t| -TAU * 1.25 * t);
}

#[test]
fn a_tapered_helix_widens_or_narrows_by_its_half_angle() {
    let (mut part, circle) = circle_on_top();
    let size = HelixSize::HeightPitch {
        height: 6.0,
        pitch: 1.0,
    };
    let centre = Vec3::new(20.0, 0.0, 0.0);
    for taper in [0.2, -0.15] {
        let (s, c) = sin_cos(taper);
        let curve = made(&mut part, &circle, size, Turning { taper, ..PLAIN }).expect("a helix");
        assert_winds(&curve, centre, 6.0, |h| 2.0 + h * s / c, |t| TAU * 6.0 * t);
    }
}

#[test]
fn a_helix_takes_an_arc_of_a_sketch_and_an_edge_on_a_circle() {
    let mut part = Part::new(Arc::new(crate::tests::Collect::default()));
    // An arc about (3, 4) of radius 5 on Top, from (8, 4) over (3, 9) to (−2, 4).
    let edits: Vec<SketchEdit> = [(3.0, 4.0), (8.0, 4.0), (3.0, 9.0), (-2.0, 4.0)]
        .into_iter()
        .map(|(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        })
        .chain([SketchEdit::AddEntity {
            geometry: EntityGeometry::Arc(ArcEntity {
                center: created(0),
                start: created(1),
                mid: created(2),
                end: created(3),
            }),
            construction: false,
        }])
        .collect();
    let at = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &edits);
    let state = part.state_after(at).expect("computed");
    let arc = state
        .sketches()
        .last()
        .expect("the sketch")
        .sketch
        .entities()
        .last()
        .expect("the arc")
        .1;
    let arc = Reference::new(state, arc.name.clone()).expect("the arc exists");
    let size = HelixSize::PitchRevolutions {
        pitch: 1.0,
        revolutions: 0.5,
    };
    let curve = made(&mut part, &arc, size, PLAIN).expect("a helix about the circle of the arc");
    assert_winds(&curve, Vec3::new(3.0, 4.0, 0.0), 0.5, |_| 5.0, |t| TAU * 0.5 * t);
    // The circle of radius 3 about the origin extruded by 4: the helix about an edge on a circle starts on its x axis.
    let mut part = Part::new(Arc::new(crate::tests::Collect::default()));
    let sketch = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 0.0, 3.0));
    let extruded = extrude_with(
        &mut part,
        sketch,
        ExtrudeExtent::OneSide(EndCondition::Blind(4.0)),
        false,
    )
    .expect("a cylinder");
    let state = part.state_after(extruded).expect("computed");
    let (rim, frame) = state
        .world()
        .edges()
        .iter()
        .find_map(|(_, e)| match e.curve() {
            Curve::Circle(c) => Some((e.name().expect("a named edge").clone(), *c.frame())),
            _ => None,
        })
        .expect("a circular edge");
    let rim = Reference::new(state, rim).expect("the edge exists");
    let curve = made(&mut part, &rim, size, PLAIN).expect("a helix about the edge");
    assert!(curve.eval(0.0).dist(frame.origin() + frame.x() * 3.0) < 1e-9);
    assert!(((curve.eval(1.0) - curve.eval(0.0)).dot(frame.z()) - 0.5).abs() < 1e-9);
}

#[test]
fn a_helix_fails_on_a_size_a_taper_or_an_end_radius_out_of_range() {
    let (mut part, circle) = circle_on_top();
    for size in [
        HelixSize::PitchRevolutions {
            pitch: 0.0,
            revolutions: 3.0,
        },
        HelixSize::PitchRevolutions {
            pitch: 1.0,
            revolutions: -1.0,
        },
        HelixSize::HeightRevolutions {
            height: f64::NAN,
            revolutions: 2.0,
        },
        HelixSize::HeightPitch {
            height: 5.0,
            pitch: 1e-9,
        },
        HelixSize::HeightRevolutions {
            height: 5.0,
            revolutions: f64::INFINITY,
        },
        HelixSize::PitchRevolutions {
            pitch: 1e200,
            revolutions: 1e200,
        },
    ] {
        let failed = made(&mut part, &circle, size, PLAIN);
        assert!(
            matches!(failed, Err(FeatureError::Parameter(ParameterError::HelixSize { .. }))),
            "{size:?}: {failed:?}"
        );
    }
    let size = HelixSize::HeightPitch {
        height: 10.0,
        pitch: 1.0,
    };
    for taper in [FRAC_PI_2, -2.0, f64::NAN] {
        let failed = made(&mut part, &circle, size, Turning { taper, ..PLAIN });
        assert!(
            matches!(failed, Err(FeatureError::Parameter(ParameterError::HelixTaper { .. }))),
            "{taper}: {failed:?}"
        );
    }
    // The radius 2 narrows by 10 · tan 0.2 ≈ 2.03 over the height 10: to nothing before the end.
    let failed = made(&mut part, &circle, size, Turning { taper: -0.2, ..PLAIN });
    assert!(
        matches!(failed, Err(FeatureError::Parameter(ParameterError::HelixRadius { radius })) if radius < 0.0),
        "{failed:?}"
    );
}

#[test]
fn a_helix_takes_no_line_and_no_straight_edge() {
    let (mut part, _, [line, ..]) = sketch_of_objects();
    let size = HelixSize::PitchRevolutions {
        pitch: 1.0,
        revolutions: 1.0,
    };
    let failed = made(&mut part, &line, size, PLAIN);
    assert!(
        matches!(failed, Err(FeatureError::Reference(0, ReferenceError::WrongKind))),
        "{failed:?}"
    );
    let mut part = crate::tests::block().part;
    let state = part.current();
    let (_, edge) = state.world().edges().iter().next().expect("the block has edges");
    let straight = Reference::new(state, edge.name().expect("a named edge").clone()).expect("the edge exists");
    let failed = made(&mut part, &straight, size, PLAIN);
    assert!(
        matches!(failed, Err(FeatureError::Reference(0, ReferenceError::WrongKind))),
        "{failed:?}"
    );
}

#[test]
fn a_helix_is_found_by_its_name_hidden_and_refreshed() {
    let (mut part, circle) = circle_on_top();
    let name = part.new_feature_name(Token::Helix);
    let size = HelixSize::PitchRevolutions {
        pitch: 1.0,
        revolutions: 2.0,
    };
    let mut feature = HelixFeature::new(name.clone(), circle.clone(), size, 0.1, true, 0.5, true);
    assert_eq!(
        (
            feature.size(),
            feature.taper(),
            feature.is_left_handed(),
            feature.start_angle(),
            feature.is_reversed()
        ),
        (size, 0.1, true, 0.5, true)
    );
    assert_eq!(feature.references(), vec![&circle]);
    feature.set_reference(0, circle.clone());
    feature.set_hidden(true);
    let at = part.insert(Feature::Helix(feature));
    part.regenerate(at).expect("a hidden helix regenerates");
    let state = part.state_after(at).expect("computed");
    let Some(found @ Located::Curve(c)) = state.locate(&name) else {
        panic!("the curve is in the state");
    };
    assert_eq!(state.curve_at(c).name(), &name);
    assert_eq!(state.candidates(&name, EntityKind::Curve), vec![found]);
    assert_eq!(state.curves().count(), 1);
    let Feature::Helix(feature) = &part.features()[at] else {
        panic!("a helix feature");
    };
    assert!(feature.is_hidden() && Feature::Helix(feature.clone()).is_hideable());
    assert_eq!(Feature::Helix(feature.clone()).kind(), Token::Helix);
    let reference = Reference::new(state, name).expect("the curve can be referred to");
    assert_eq!(reference.kind(), EntityKind::Curve);
}
