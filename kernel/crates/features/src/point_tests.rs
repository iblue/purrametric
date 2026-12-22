//! Tests of the construction point: its place on a line, a circle and an edge by the share of their length, its
//! failures, how it is found, hidden and refreshed, and a plane through three of them.

use pm_geometry::CurveEval;
use pm_naming::{EntityKind, Reference, Token};
use pm_numerics::Vec3;

use crate::plane_tests::sketch_of_objects;
use crate::prelude::*;
use crate::tests::block;
use crate::{
    Feature, FeatureError, Located, ParameterError, Part, PlaneDefinition, PlaneFeature, PointChoice, PointDefinition,
    PointFeature, ReferenceError,
};

/// The point on `curve` at `share` of its length in `part`: its place, or the failure of its feature.
fn made(part: &mut Part, curve: &Reference, share: f64) -> Result<Vec3, FeatureError> {
    let name = part.new_feature_name(Token::ConstructionPoint);
    let definition = PointDefinition::OnCurve {
        curve: curve.clone(),
        share,
    };
    let at = part.insert(Feature::Point(PointFeature::new(name.clone(), definition)));
    if let Err(failure) = part.regenerate(at) {
        part.remove(at);
        return Err(failure.error);
    }
    let state = part.state_after(at).expect("computed");
    let Some(Located::Point(p)) = state.locate(&name) else {
        panic!("the point is in the state");
    };
    Ok(state.point_at(p).position)
}

/// Asserts that `a` and `b` are the same point up to the rounding of the search for a share.
fn assert_near(a: Vec3, b: Vec3) {
    assert!(a.dist(b) < 1e-9, "{a:?} is not {b:?}");
}

#[test]
fn a_point_on_a_line_lies_at_the_share_of_its_length_from_its_start() {
    let (mut part, _, [line, ..]) = sketch_of_objects();
    assert_near(made(&mut part, &line, 0.5).expect("a point"), Vec3::new(5.0, 0.0, 0.0));
    assert_near(made(&mut part, &line, 0.0).expect("a point"), Vec3::ZERO);
    assert_near(made(&mut part, &line, 1.0).expect("a point"), Vec3::new(10.0, 0.0, 0.0));
    assert_near(made(&mut part, &line, 0.3).expect("a point"), Vec3::new(3.0, 0.0, 0.0));
}

#[test]
fn a_point_on_a_circle_divides_its_length() {
    let (mut part, _, [_, _, circle]) = sketch_of_objects();
    let centre = Vec3::new(20.0, 0.0, 0.0);
    let start = made(&mut part, &circle, 0.0).expect("a point");
    let half = made(&mut part, &circle, 0.5).expect("a point");
    let quarter = made(&mut part, &circle, 0.25).expect("a point");
    for point in [start, half, quarter] {
        assert!((point.dist(centre) - 2.0).abs() < 1e-9, "{point:?} lies on the circle");
    }
    assert_near(half - centre, centre - start);
    assert!(
        (quarter - centre).dot(start - centre).abs() < 1e-9,
        "a quarter of the length is a right angle"
    );
}

#[test]
fn a_point_on_an_edge_lies_in_the_middle_of_its_range() {
    let mut part = block().part;
    let state = part.current();
    let (id, edge) = state.world().edges().iter().next().expect("the block has edges");
    let name = edge.name().expect("a named edge").clone();
    let expected = edge
        .curve()
        .eval(edge.curve().at_length_share(edge.t0(), edge.t1(), 0.5).expect("a line"));
    let middle = (state.world().edge(id).curve().eval(edge.t0()) + edge.curve().eval(edge.t1())) * 0.5;
    assert_near(expected, middle);
    let reference = Reference::new(state, name).expect("the edge exists");
    assert_near(made(&mut part, &reference, 0.5).expect("a point"), middle);
}

#[test]
fn a_share_outside_the_curve_fails_and_so_does_an_object_without_a_curve() {
    let (mut part, points, [line, ..]) = sketch_of_objects();
    for share in [-0.1, 1.5, f64::NAN] {
        let error = made(&mut part, &line, share).expect_err("outside the curve");
        assert!(
            matches!(error, FeatureError::Parameter(ParameterError::ShareOutOfRange { .. })),
            "{error:?}"
        );
    }
    let error = made(&mut part, &points[0], 0.5).expect_err("a point of a sketch is no curve");
    assert!(
        matches!(error, FeatureError::Reference(0, ReferenceError::WrongKind)),
        "{error:?}"
    );
}

#[test]
fn a_point_is_found_by_its_name_hidden_and_refreshed() {
    let (mut part, _, [line, other, _]) = sketch_of_objects();
    made(&mut part, &line, 0.5).expect("a point");
    let at = part.features().len() - 1;
    let name = part.features()[at].name().clone();
    let state = part.state_after(at).expect("computed");
    assert_eq!(state.candidates(&name, EntityKind::Point), vec![Located::Point(0)]);
    assert_eq!(state.name_of(Located::Point(0)), name);
    let reference = Reference::new(state, name.clone()).expect("the point exists");
    assert_eq!(reference.kind(), EntityKind::Point);
    let Feature::Point(feature) = &part.features()[at] else {
        panic!("a point feature");
    };
    let mut feature = feature.clone();
    let mut hidden = Feature::Point(feature.clone());
    assert!(hidden.is_hideable() && !hidden.is_hidden());
    hidden.set_hidden(true);
    assert!(hidden.is_hidden());
    assert_eq!(feature.references(), vec![&line]);
    feature.set_reference(0, other.clone());
    assert_eq!(feature.references(), vec![&other]);
}

#[test]
fn a_plane_passes_through_three_construction_points() {
    let (mut part, _, [low, high, _]) = sketch_of_objects();
    let mut point = |curve: &Reference, share: f64| {
        made(&mut part, curve, share).expect("a point");
        let at = part.features().len() - 1;
        let state = part.state_after(at).expect("computed");
        PointChoice::On(Reference::new(state, part.features()[at].name().clone()).expect("the point exists"))
    };
    let points = [point(&low, 0.0), point(&low, 1.0), point(&high, 0.5)];
    let name = part.new_feature_name(Token::Plane);
    let definition = PlaneDefinition::ThreePoints { points };
    let at = part.insert(Feature::Plane(PlaneFeature::new(name.clone(), definition, false)));
    part.regenerate(at).expect("the plane regenerates");
    let frame = part
        .state_after(at)
        .expect("computed")
        .plane(&name)
        .expect("the plane")
        .frame;
    assert!(
        frame.z().dist(-Vec3::Z) < 1e-12,
        "the normal of (0, 0), (10, 0), (5, 5): {frame:?}"
    );
}
