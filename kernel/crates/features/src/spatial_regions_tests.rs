//! Tests of the features on the regions of a spatial sketch: each builds what it builds of the same regions of a planar
//! sketch, keeps its reference while the contour turns, and says why once the contour is flat no longer.

use std::f64::consts::PI;
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_geometry::Frame;
use pm_naming::{Name, Reference, Token};
use pm_numerics::{Transform, Vec3};
use pm_operations::PlanarError;
use pm_sketch::{DerivationKind, EntityGeometry, LineEntity, Sketch, SketchEdit, SketchError, SketchSpace};
use pm_topology::BodyKind;

use crate::loft_tests::loft_as;
use crate::planar_tests::planar;
use crate::tests::{Collect, created, locations_at};
use crate::tool_tests::reference;
use crate::{
    BasePlane, EndCondition, ExtrudeExtent, ExtrudeFeature, Feature, FeatureError, OperationError, ParameterGeometry,
    Part, ProfileResult, ReferenceError, RevolveExtent, RevolveFeature, SketchFeature, State, SweepFeature,
    ToolOperation,
};

fn new_part() -> Part {
    Part::new(Arc::new(Collect::default()))
}

/// The feature named `name` of a spatial sketch of the closed polygons through `polygons` and the open chains
/// through `paths`; with the names of the lines, polygon by polygon, then path by path.
fn drawn(name: &Name, polygons: &[&[Vec3]], paths: &[&[Vec3]]) -> (Feature, Vec<Name>) {
    let mut edits: Vec<SketchEdit> = polygons
        .iter()
        .chain(paths)
        .flat_map(|corners| corners.iter())
        .map(|&position| SketchEdit::AddPoint { position })
        .collect();
    let points = edits.len();
    let mut line = |start: usize, end: usize| {
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(start),
                end: created(end),
            }),
            construction: false,
        });
    };
    let mut first = 0;
    for polygon in polygons {
        for i in 0..polygon.len() {
            line(first + i, first + (i + 1) % polygon.len());
        }
        first += polygon.len();
    }
    for path in paths {
        for i in 1..path.len() {
            line(first + i - 1, first + i);
        }
        first += path.len();
    }
    let (sketch, names) = Sketch::new_spatial(name.clone(), Frame::WORLD)
        .edit(&edits)
        .expect("the sketch solves");
    let lines = names[points..].iter().map(|n| n[0].clone()).collect();
    (Feature::Sketch(SketchFeature::spatial(name.clone(), sketch)), lines)
}

/// Inserts the sketch of [`drawn`].
fn sketch(part: &mut Part, polygons: &[&[Vec3]], paths: &[&[Vec3]]) -> (usize, Vec<Name>) {
    let name = part.new_feature_name(Token::SpatialSketch);
    let (feature, lines) = drawn(&name, polygons, paths);
    let at = part.insert(feature);
    part.regenerate(at).expect("the sketch regenerates");
    (at, lines)
}

fn state(part: &Part) -> &State {
    part.state_after(part.features().len() - 1).expect("computed")
}

/// References to the regions of the last sketch.
fn regions(part: &Part) -> Vec<Reference> {
    let entry = state(part).sketches().last().expect("a sketch");
    entry.regions.iter().map(|r| reference(part, &r.name)).collect()
}

fn insert(part: &mut Part, feature: Feature) -> Result<usize, FeatureError> {
    let at = part.insert(feature);
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

fn extrude(part: &mut Part, profile: Vec<Reference>, flip: bool, result: ProfileResult) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(Token::Extrude);
    let extent = ExtrudeExtent::OneSide(EndCondition::Blind(5.0));
    insert(
        part,
        Feature::Extrude(ExtrudeFeature::new(name, profile, extent, flip, result)),
    )
}

fn new_body() -> ProfileResult {
    ProfileResult::Solid(ToolOperation::NewBody)
}

/// The volume and the centroid of the last body.
fn measured(part: &Part) -> (f64, Vec3) {
    let state = state(part);
    let body = *state.bodies().last().expect("a body");
    let properties = state.world().body(body).mass_properties(1e-9).expect("converges");
    (properties.volume, properties.centroid)
}

/// A rectangle 4 by 3 about (6, 2, 0), counterclockwise seen from above, moved by `motion`.
fn rectangle(motion: &Transform) -> [Vec3; 4] {
    [(4.0, 0.5), (8.0, 0.5), (8.0, 3.5), (4.0, 3.5)].map(|(x, y)| motion.apply_point(Vec3::new(x, y, 0.0)))
}

fn turned(degrees: f64) -> Transform {
    Transform::from_rotation(Vec3::X, degrees * PI / 180.0)
}

#[test]
fn an_extrusion_goes_along_the_normal_of_the_contour_wherever_it_lies() {
    for degrees in [0.0, 30.0, 90.0, 135.0, 180.0] {
        let motion = turned(degrees);
        let mut part = new_part();
        sketch(&mut part, &[&rectangle(&motion)], &[]);
        let chosen = regions(&part);
        for flip in [false, true] {
            let mut part = part.clone();
            let at = extrude(&mut part, chosen.clone(), flip, new_body()).expect("a prism");
            let (volume, centroid) = measured(&part);
            assert!((volume - 60.0).abs() < 1e-7);
            let side = if flip { -2.5 } else { 2.5 };
            assert!(centroid.dist(motion.apply_point(Vec3::new(6.0, 2.0, side))) < 1e-7);
            // The arrow of the length starts in the middle of the region and goes the same way.
            let [location] = &locations_at(&part, at)[..] else {
                panic!("one length");
            };
            let ParameterGeometry::Linear { frame, .. } = location.geometry else {
                panic!("a length lies on a line");
            };
            assert!(frame.origin().dist(motion.apply_point(Vec3::new(6.0, 2.0, 0.0))) < 1e-9);
            assert!(frame.x().dot(motion.apply_direction(Vec3::Z * side)) > 0.0);
        }
    }
}

#[test]
fn a_new_feature_starts_upward_and_an_upright_one_to_the_side_of_its_base_plane() {
    let starts = |corners: &[Vec3]| {
        let mut part = new_part();
        sketch(&mut part, &[corners], &[]);
        let entry = state(&part).sketches().last().expect("a sketch");
        let region = &entry.regions[0];
        let normal = entry.region_to_world(region).apply_direction(Vec3::Z);
        let reversed = entry.starts_reversed(region);
        (if reversed { -normal } else { normal }, reversed)
    };
    for degrees in [0.0, 60.0, 120.0, 180.0, 240.0, 300.0] {
        let (direction, reversed) = starts(&rectangle(&turned(degrees)));
        assert!(direction.z > 0.0, "{degrees} degrees");
        assert_eq!(reversed, (100.0..260.0).contains(&degrees));
    }
    for degrees in [90.0, 270.0] {
        let (direction, _) = starts(&rectangle(&turned(degrees)));
        assert!(direction.dist(BasePlane::Front.normal()) < 1e-9, "{degrees} degrees");
    }
    for side in [1.0, -1.0] {
        let turn = Transform::from_rotation(Vec3::Y, side * PI / 2.0);
        let (direction, _) = starts(&rectangle(&turn));
        assert!(direction.dist(BasePlane::Right.normal()) < 1e-9);
    }
    // A planar sketch faces the side its plane was chosen with.
    let mut part = new_part();
    let below = crate::tests::sketch_on(
        &mut part,
        crate::PlaneChoice::Base(BasePlane::Top),
        &crate::tests::rectangle(0.0, 0.0, 2.0, 1.0),
    );
    let entry = part
        .state_after(below)
        .expect("computed")
        .sketches()
        .last()
        .expect("a sketch");
    assert!(!entry.starts_reversed(&entry.regions[0]));
}

#[test]
fn a_contour_turned_through_the_vertical_keeps_the_extrusion_and_its_side() {
    let mut part = new_part();
    let (at, _) = sketch(&mut part, &[&rectangle(&turned(80.0))], &[]);
    let name = part.features()[at].name().clone();
    let chosen = regions(&part);
    extrude(&mut part, chosen, false, new_body()).expect("a prism");
    for degrees in [86.0, 90.0, 94.0, 100.0] {
        let motion = turned(degrees);
        part.replace(at, drawn(&name, &[&rectangle(&motion)], &[]).0);
        part.regenerate(at).expect("the region is found again");
        let (volume, centroid) = measured(&part);
        assert!((volume - 60.0).abs() < 1e-7);
        assert!(centroid.dist(motion.apply_point(Vec3::new(6.0, 2.0, 2.5))) < 1e-7);
    }
}

#[test]
fn a_contour_that_leaves_its_plane_fails_the_feature_with_the_distance() {
    let mut part = new_part();
    let flat = rectangle(&Transform::IDENTITY);
    let (at, _) = sketch(&mut part, &[&flat], &[]);
    let name = part.features()[at].name().clone();
    let chosen = regions(&part);
    extrude(&mut part, chosen, false, new_body()).expect("a prism");
    let mut bent = flat;
    bent[2].z = 0.4;
    part.replace(at, drawn(&name, &[&bent], &[]).0);
    let failure = part.regenerate(at).expect_err("no region");
    let FeatureError::Reference(0, ReferenceError::NotFlat { deviation }) = failure.error else {
        panic!("not flat, got {:?}", failure.error);
    };
    assert!((deviation - 0.1).abs() < 0.01, "{deviation}");
    // Opened, the contour is lost as in a planar sketch; flat again, the feature is back.
    part.replace(at, drawn(&name, &[], &[&flat]).0);
    let failure = part.regenerate(at).expect_err("an open chain");
    assert!(matches!(
        failure.error,
        FeatureError::Reference(0, ReferenceError::Lost)
    ));
    part.replace(at, drawn(&name, &[&flat], &[]).0);
    part.regenerate(at).expect("flat again");
}

#[test]
fn every_feature_that_takes_regions_takes_those_of_a_spatial_sketch() {
    let motion = turned(40.0);
    let normal = motion.apply_direction(Vec3::Z);
    let corners = rectangle(&motion);
    // Out of the middle of the rectangle, across it.
    let middle = motion.apply_point(Vec3::new(6.0, 2.0, 0.0));
    let path = [middle, middle + normal * 7.0];
    let mut part = new_part();
    let (_, lines) = sketch(&mut part, &[&corners], &[&path]);
    let chosen = regions(&part);
    assert_eq!(chosen.len(), 1, "the path takes none and adds none");

    let mut swept = part.clone();
    let name = swept.new_feature_name(Token::Sweep);
    let along = vec![reference(&part, &lines[4])];
    let sweep = SweepFeature::new(name, chosen.clone(), along, 0.0, new_body());
    insert(&mut swept, Feature::Sweep(sweep)).expect("a sweep");
    let (volume, centroid) = measured(&swept);
    assert!((volume - 84.0).abs() < 1e-6 && centroid.dist(middle + normal * 3.5) < 1e-6);

    let mut turned = part.clone();
    let name = turned.new_feature_name(Token::Revolve);
    // About its lower side: a cylinder of radius 3.
    let axis = reference(&part, &lines[0]);
    let extent = RevolveExtent::OneSide(2.0 * PI);
    let revolve = RevolveFeature::new(name, chosen.clone(), axis, extent, false, new_body());
    let at = insert(&mut turned, Feature::Revolve(revolve)).expect("a revolution");
    assert!((measured(&turned).0 - 36.0 * PI).abs() < 1e-5);
    assert_eq!(locations_at(&turned, at).len(), 1);

    let mut flat = part.clone();
    let at = planar(&mut flat, chosen.clone()).expect("a planar surface");
    let state = flat.state_after(at).expect("computed");
    let sheet = state.world().body(state.bodies()[0]);
    assert_eq!(sheet.kind(), BodyKind::Sheet);
    assert!((sheet.area(1e-9).expect("converges") - 12.0).abs() < 1e-8);

    let mut walls = part.clone();
    extrude(&mut walls, chosen.clone(), false, ProfileResult::Surface).expect("a surface");
    let thin = ProfileResult::Thin {
        operation: ToolOperation::NewBody,
        wall: crate::ThinWall::Back(0.5),
    };
    let mut wall = part.clone();
    extrude(&mut wall, chosen.clone(), false, thin).expect("a wall");
    assert!((measured(&wall).0 - 5.0 * (12.0 - 3.0 * 2.0)).abs() < 1e-6);

    // Cut: a prism of the region out of the same prism, both ways, leaves nothing of one side.
    let mut cut = part.clone();
    let name = cut.new_feature_name(Token::Extrude);
    let both = ExtrudeExtent::Symmetric(10.0);
    let block = ExtrudeFeature::new(name, chosen.clone(), both, false, new_body());
    insert(&mut cut, Feature::Extrude(block)).expect("a block");
    let state = cut.state_after(cut.features().len() - 1).expect("computed");
    let block = state.world().body(state.bodies()[0]).name().clone();
    let remove = ProfileResult::Solid(ToolOperation::Remove(vec![reference(&cut, &block)]));
    extrude(&mut cut, chosen, false, remove).expect("a cut");
    let (volume, centroid) = measured(&cut);
    assert!((volume - 60.0).abs() < 1e-6 && centroid.dist(middle - normal * 2.5) < 1e-6);
}

#[test]
fn regions_of_two_planes_are_two_sections_of_a_loft_and_no_profile_of_an_extrusion() {
    let below = rectangle(&Transform::IDENTITY);
    let above = below.map(|p| p + Vec3::Z * 6.0);
    let mut part = new_part();
    sketch(&mut part, &[&below, &above], &[]);
    let chosen = regions(&part);
    assert_eq!(chosen.len(), 2);
    let refused = extrude(&mut part.clone(), chosen.clone(), false, new_body()).expect_err("two planes");
    let outside = vec![chosen[1].name().clone()];
    assert!(
        matches!(&refused, FeatureError::Sketch(SketchError::NotInOnePlane(names)) if *names == outside),
        "{refused:?}"
    );
    let surface = extrude(&mut part.clone(), chosen.clone(), false, ProfileResult::Surface).expect_err("two planes");
    assert!(matches!(surface, FeatureError::Sketch(SketchError::NotInOnePlane(_))));
    loft_as(&mut part, chosen.clone(), None, new_body()).expect("a loft");
    assert!((measured(&part).0 - 72.0).abs() < 1e-6);
    // The boundary of a planar surface lies in one plane.
    let mut part = new_part();
    sketch(&mut part, &[&below, &above], &[]);
    let refused = planar(&mut part, chosen).expect_err("two planes");
    let FeatureError::Operation(failure) = refused else {
        panic!("the operation refuses, got {refused:?}");
    };
    assert!(matches!(
        failure.error,
        OperationError::Planar(PlanarError::NotPlanar(Some(_)))
    ));
}

/// A spatial sketch that converts every region of the spatial sketch of `polygons` and the
/// chains `paths`: how many regions it converts, and the lines and the regions it has then.
fn converted(polygons: &[&[Vec3]], paths: &[&[Vec3]]) -> (usize, usize, usize) {
    let mut part = new_part();
    let (at, _) = sketch(&mut part, polygons, paths);
    let chosen = regions(&part);
    let count = chosen.len();
    let name = part.new_feature_name(Token::SpatialSketch);
    let state = part.state_after(at).expect("computed");
    let hits: Vec<_> = chosen
        .iter()
        .map(|r| state.locate(r.name()).expect("a region"))
        .collect();
    let yielded = state
        .derived(
            DerivationKind::Convert,
            &hits,
            &Frame::WORLD,
            SketchSpace::Spatial,
            None,
        )
        .expect("the regions have curves");
    let edit = SketchEdit::AddDerivation {
        kind: DerivationKind::Convert,
        sources: chosen,
        construction: false,
        derived: yielded,
    };
    let (converted, _) = Sketch::new_spatial(name.clone(), Frame::WORLD)
        .edit(&[edit])
        .expect("converts");
    let at = part.insert(Feature::Sketch(SketchFeature::spatial(name, converted)));
    part.regenerate(at).expect("the sketch regenerates");
    let entry = part
        .state_after(at)
        .expect("computed")
        .sketches()
        .last()
        .expect("a sketch");
    let lines = entry
        .sketch
        .entities()
        .filter(|(_, e)| matches!(e.geometry, EntityGeometry::Line(_) | EntityGeometry::FixedCurve(_)));
    (count, lines.count(), entry.regions.len())
}

#[test]
fn converting_regions_of_two_planes_takes_a_shared_edge_once() {
    let p = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
    // Two sides of a box with a common edge: seven lines, not eight.
    let side = [p(0.0, 0.0, 0.0), p(4.0, 0.0, 0.0), p(4.0, 3.0, 0.0), p(0.0, 3.0, 0.0)];
    let up = [p(0.0, 0.0, 0.0), p(0.0, 0.0, 2.0), p(4.0, 0.0, 2.0), p(4.0, 0.0, 0.0)];
    assert_eq!(converted(&[&side], &[&up]), (2, 7, 2));
    // In the second plane a line divides the area, and with it the common edge there, not in the first: there the
    // edge is taken whole, here in its two parts.
    let across = [p(2.0, 0.0, 0.0), p(2.0, 0.0, 2.0)];
    assert_eq!(converted(&[&side], &[&up, &across]), (3, 11, 3));
}
