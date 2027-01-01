//! Tests of the sweep feature whose profile keeps its direction in space: solids, walls and sheets along a path with a
//! corner and a bend, what the feature drops for it, and the path that no solid follows.

use std::f64::consts::FRAC_PI_2;
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_naming::{Reference, Token};
use pm_numerics::{Vec3, sqrt};
use pm_operations::SweepError;
use pm_sketch::SketchEdit;
use pm_topology::BodyKind;

use crate::surface_tests::{area, polyline, sheets};
use crate::tests::{Collect, circle, locations_at, rectangle};
use crate::tool_tests::{path, reference, region, sketch_on};
use crate::{
    AxisChoice, BaseAxis, BasePlane, Feature, FeatureError, FeatureParameter, OperationError, Part, ProfileResult,
    State, SweepFeature, SweepOrientation, ThinWall, ToolOperation,
};

/// The absolute difference up to which two measures are the same.
const SAME: f64 = 1e-6;

/// How a sweep of the tests moves its profile and what it builds.
type Swept = Result<(Part, usize), FeatureError>;

/// The curves or the region (`whole`) of `profile` on Front, swept along the lines and arcs `along` of `path_edits` on
/// Top into `result`, moved as `orientation` says.
fn swept(
    (profile, whole): (&[SketchEdit], bool),
    (path_edits, along): (&[SketchEdit], &[usize]),
    result: ProfileResult,
    orientation: SweepOrientation,
) -> Swept {
    let mut part = Part::new(Arc::new(Collect::default()));
    let drawn = sketch_on(&mut part, BasePlane::Front, profile);
    let profile: Vec<Reference> = match whole {
        true => vec![region(&part, 0)],
        // The points of a polyline come first, one more than its lines.
        false => (profile.len() / 2 + 1..profile.len())
            .map(|i| reference(&part, &drawn[i][0]))
            .collect(),
    };
    let names = sketch_on(&mut part, BasePlane::Top, path_edits);
    let path = along.iter().map(|&i| reference(&part, &names[i][0])).collect();
    let name = part.new_feature_name(Token::Sweep);
    let feature = SweepFeature::new(name, profile, path, 0.0, result).with_orientation(orientation);
    let at = part.insert(Feature::Sweep(feature));
    part.regenerate(at).map(|()| (part, at)).map_err(|f| f.error)
}

/// The square [−1, 1]² as edits.
fn square() -> Vec<SketchEdit> {
    rectangle(-1.0, -1.0, 2.0, 2.0)
}

/// A path along y by 10 and from there aside by 6 and on by 4, with a corner; its lines are the edits 3 and 4.
fn bent_path() -> Vec<SketchEdit> {
    polyline(&[(0.0, 0.0), (0.0, 10.0), (6.0, 14.0)])
}

/// The volume of the one solid of `state`.
fn volume(state: &State) -> f64 {
    let solids: Vec<_> = state.bodies_of(BodyKind::Solid).collect();
    assert_eq!(solids.len(), 1);
    let mass = state.world().body(solids[0]).mass_properties(1e-9);
    mass.expect("converges").volume
}

#[test]
fn a_solid_and_a_wall_that_keep_their_direction_have_the_area_of_the_profile_times_the_way_across_its_plane() {
    let solid = || ProfileResult::Solid(ToolOperation::NewBody);
    let kept = SweepOrientation::Kept;
    let (part, at) = swept((&square(), true), (&bent_path(), &[3, 4]), solid(), kept).expect("a solid");
    let state = part.state_after(at).expect("computed");
    assert!((volume(state) - 4.0 * 14.0).abs() < SAME, "{}", volume(state));
    // The square turned with the path sweeps its area times the length of the path.
    let turning = SweepOrientation::FollowsPath;
    let (part, at) = swept((&square(), true), (&bent_path(), &[3, 4]), solid(), turning).expect("a solid");
    let length = 10.0 + sqrt(52.0);
    let turned = volume(part.state_after(at).expect("computed"));
    assert!((turned - 4.0 * length).abs() < SAME, "{turned}");

    let wall = ProfileResult::Thin {
        wall: ThinWall::Front(0.5),
        operation: ToolOperation::NewBody,
    };
    let line = polyline(&[(-1.0, 0.0), (1.0, 0.0)]);
    let (part, at) = swept((&line, false), (&bent_path(), &[3, 4]), wall, kept).expect("a wall");
    let wall = volume(part.state_after(at).expect("computed"));
    assert!((wall - 2.0 * 0.5 * 14.0).abs() < SAME, "{wall}");
}

#[test]
fn a_path_that_ends_along_the_plane_of_the_profile_takes_a_line_across_it_and_no_solid() {
    let bend = path(Vec3::ZERO, true);
    let kept = SweepOrientation::Kept;
    // A line of height 3, across the plane of the path.
    let line = polyline(&[(0.0, 0.0), (0.0, 3.0)]);
    let (part, at) = swept((&line, false), (&bend, &[5, 6]), ProfileResult::Surface, kept).expect("a sheet");
    let state = part.state_after(at).expect("computed");
    let [sheet] = sheets(state)[..] else {
        panic!("one sheet")
    };
    let expected = 3.0 * (10.0 + 5.0 * FRAC_PI_2);
    assert!((area(state, sheet) - expected).abs() < SAME);

    let solid = ProfileResult::Solid(ToolOperation::NewBody);
    let Err(FeatureError::Operation(failure)) = swept((&square(), true), (&bend, &[5, 6]), solid, kept) else {
        panic!("the end of the arc runs along the plane of the square")
    };
    // Named by the arc, the segment of the path at fault.
    assert!(
        matches!(failure.error, OperationError::Sweep(SweepError::AlongProfile(1))),
        "{failure:?}"
    );
    assert_eq!(failure.objects.len(), 1);
}

#[test]
fn a_solid_and_a_wall_that_keep_their_direction_follow_no_closed_path() {
    let round = circle(5.0, 0.0, 5.0);
    let line = polyline(&[(-1.0, 0.0), (1.0, 0.0)]);
    let wall = ProfileResult::Thin {
        wall: ThinWall::Front(0.5),
        operation: ToolOperation::NewBody,
    };
    let solid = ProfileResult::Solid(ToolOperation::NewBody);
    for (profile, whole, result) in [(square(), true, solid), (line, false, wall)] {
        let built = swept((&profile, whole), (&round, &[1]), result, SweepOrientation::Kept);
        let Err(FeatureError::Operation(failure)) = built else {
            panic!("a closed path comes back through the plane of the profile")
        };
        let closed = matches!(failure.error, OperationError::Sweep(SweepError::ClosedPath));
        assert!(closed && failure.objects.is_empty(), "{failure:?}");
    }
}

#[test]
fn a_profile_that_keeps_its_direction_has_no_twist_and_no_direction() {
    let solid = ProfileResult::Solid(ToolOperation::NewBody);
    let turning = SweepOrientation::FollowsPath;
    let (mut part, at) = swept((&square(), true), (&bent_path(), &[3]), solid, turning).expect("a solid");
    let Feature::Sweep(sweep) = &part.features()[at] else {
        panic!("a sweep")
    };
    assert_eq!(sweep.orientation(), SweepOrientation::FollowsPath);
    let twisted = SweepFeature::new(
        part.features()[at].name().clone(),
        sweep.profile().to_vec(),
        sweep.path().to_vec(),
        0.5,
        sweep.result().clone(),
    )
    .with_direction(Some(AxisChoice::Base(BaseAxis::Z)));
    let mut kept = twisted.clone().with_orientation(SweepOrientation::Kept);
    assert_eq!((kept.twist(), kept.direction()), (0.0, None));
    assert!(kept.numbers().is_empty());
    let mut same = twisted.clone().with_orientation(SweepOrientation::FollowsPath);
    assert_eq!(same, twisted);
    assert!(matches!(same.numbers()[..], [(FeatureParameter::Twist, _)]));

    part.replace(at, Feature::Sweep(twisted));
    part.regenerate(at).expect("a twisted bar");
    assert_eq!(locations_at(&part, at).len(), 1);
    part.replace(at, Feature::Sweep(kept));
    part.regenerate(at).expect("a straight bar");
    assert!(locations_at(&part, at).is_empty(), "no mark to turn the end by");
    assert!((volume(part.state_after(at).expect("computed")) - 40.0).abs() < SAME);
}
