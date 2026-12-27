//! Tests of the loft feature over the part: sections on offset planes lofted with every result kind, the order of
//! the sections, the start of the matching, the names of the faces, and the failures a user can cause.

use std::f64::consts::PI;
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_geometry::CurveEval;
use pm_naming::{Name, NameBody, Reference, Token};
use pm_numerics::{Vec3, cos, sin, sqrt};
use pm_operations::{GuideInfluence, LoftError, SweepEnd};
use pm_sketch::{ArcEntity, EntityGeometry, LineEntity, PointEntity, Sketch, SketchEdit, SketchRef, SplitPlace};
use pm_topology::{BodyKind, Closedness};

use crate::prelude::*;
use crate::surface_tests::polyline;
use crate::tests::{Collect, circle, created, extrude, rectangle, region_reference, solved_sketch};
use crate::{
    BasePlane, Feature, FeatureError, FeatureWarning, FilletFeature, FilletSet, LoftConnection, LoftConnector,
    LoftConnectors, LoftFeature, LoftPoints, OperationError, OperationKind, ParameterError, Part, PlaneChoice,
    PlaneDefinition, PlaneFeature, PointChoice, ProfilePoint, ProfileResult, ReferenceError, SketchFeature,
    ToolOperation,
};

/// Inserts a sketch on `placement` from `edits` and regenerates it; its index and the names each edit created.
pub(crate) fn sketch_on(part: &mut Part, placement: PlaneChoice, edits: &[SketchEdit]) -> (usize, Vec<Vec<Name>>) {
    sketch_of_batches(part, placement, &[edits.to_vec()])
}

/// Inserts a sketch on `placement` from the batches of edits `batches`, one after the other, and regenerates it; its
/// index and the names each edit created, through the batches.
fn sketch_of_batches(part: &mut Part, placement: PlaneChoice, batches: &[Vec<SketchEdit>]) -> (usize, Vec<Vec<Name>>) {
    let name = part.new_feature_name(Token::Sketch);
    let mut sketch = Sketch::new(name.clone(), BasePlane::Top.frame(false));
    let mut names = Vec::new();
    for batch in batches {
        let (edited, created) = sketch.edit(batch).expect("the sketch solves");
        sketch = edited;
        names.extend(created);
    }
    let at = part.insert(Feature::Sketch(SketchFeature::new(name, placement, false, sketch)));
    part.regenerate(at).expect("the sketch regenerates");
    (at, names)
}

/// Inserts a construction plane `distance` above Top and regenerates it; the choice of it for a sketch.
pub(crate) fn above_top(part: &mut Part, distance: f64) -> PlaneChoice {
    parallel_to(part, BasePlane::Top, distance)
}

/// A plane `distance` along the normal of `base`, against it for a negative one.
pub(crate) fn parallel_to(part: &mut Part, base: BasePlane, distance: f64) -> PlaneChoice {
    let name = part.new_feature_name(Token::Plane);
    let definition = PlaneDefinition::Offset {
        base: PlaneChoice::Base(base),
        distance: distance.abs(),
        reverse: distance < 0.0,
    };
    let at = part.insert(Feature::Plane(PlaneFeature::new(name.clone(), definition, false)));
    part.regenerate(at).expect("the plane regenerates");
    let state = part.state_after(at).expect("computed");
    PlaneChoice::On(Reference::new(state, name).expect("the plane exists"))
}

/// A sketch of the square [x, x + side]² `height` above Top (on Top itself for 0); its index and names.
fn square_at(part: &mut Part, x: f64, side: f64, height: f64) -> (usize, Vec<Vec<Name>>) {
    let placement = if height == 0.0 {
        PlaneChoice::Base(BasePlane::Top)
    } else {
        above_top(part, height)
    };
    sketch_on(part, placement, &rectangle(x, x, side, side))
}

/// Inserts the loft of `regions` from `start` with `operation` and regenerates from it; its index or the failure.
fn loft(
    part: &mut Part,
    regions: Vec<Reference>,
    start: Option<Reference>,
    operation: ToolOperation,
) -> Result<usize, FeatureError> {
    loft_as(part, regions, start, ProfileResult::Solid(operation))
}

/// Inserts the loft of `profile` from `start` that builds `result` and regenerates from it; its index or the failure.
pub(crate) fn loft_as(
    part: &mut Part,
    profile: Vec<Reference>,
    start: Option<Reference>,
    result: ProfileResult,
) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(Token::Loft);
    let at = part.insert(Feature::Loft(LoftFeature::new(
        name,
        profile,
        start,
        Vec::new(),
        Vec::new(),
        LoftPoints::NONE,
        result,
    )));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// A reference to the object named `name` in the state after the feature at `at`.
pub(crate) fn reference(part: &Part, at: usize, name: &Name) -> Reference {
    let state = part.state_after(at).expect("computed");
    Reference::new(state, name.clone()).expect("the object exists")
}

/// The volumes of the bodies after the feature at `at`, in the order of the state.
fn volumes(part: &Part, at: usize) -> Vec<f64> {
    let state = part.state_after(at).expect("computed");
    state
        .bodies()
        .iter()
        .map(|&b| state.world().body(b).mass_properties(1e-10).expect("converges").volume)
        .collect()
}

/// The names of the faces after the feature at `at` that it created in the role `role`, sorted.
pub(crate) fn faces_with_role(part: &Part, at: usize, role: Token) -> Vec<Name> {
    let state = part.state_after(at).expect("computed");
    let feature = part.features()[at].name();
    let mut names: Vec<Name> = state
        .world()
        .faces()
        .iter()
        .map(|(_, f)| f.name().clone())
        .filter(|n| matches!(n.body(), NameBody::Created { creator, role: r, .. } if creator == feature && *r == role))
        .collect();
    names.sort();
    names
}

/// The volume of the frustum of a pyramid of height `h` between the areas `a` and `b`.
fn frustum(h: f64, a: f64, b: f64) -> f64 {
    h / 3.0 * (a + b + sqrt(a * b))
}

pub(crate) fn assert_close(value: f64, exact: f64) {
    assert!((value - exact).abs() <= 1e-8 * exact, "{value} against {exact}");
}

/// A part with the square [0, 4]² on Top and [1, 3]² 10 above it; the indices of the two sketches.
fn two_squares() -> (Part, usize, usize) {
    let mut part = Part::new(Arc::new(Collect::default()));
    let (bottom, _) = square_at(&mut part, 0.0, 4.0, 0.0);
    let (top, _) = square_at(&mut part, 1.0, 2.0, 10.0);
    (part, bottom, top)
}

/// A solid cylinder on Top with ring Edges. Returns the Part, profile and extrusion indices.
fn cylinder_for_sections() -> (Part, usize, usize) {
    let mut part = Part::new(Arc::new(Collect::default()));
    let (base, _) = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 0.0, 5.0));
    let name = part.new_feature_name(Token::Extrude);
    let solid = part.insert(extrude(name, vec![region_reference(&part, base, 0)], 5.0));
    part.regenerate(solid).expect("the cylinder regenerates");
    (part, base, solid)
}

#[test]
fn a_loft_can_split_a_planar_face_for_its_cap_without_splitting_the_original_body() {
    let (mut part, _, solid) = cylinder_for_sections();
    let end = faces_with_role(&part, solid, Token::End).remove(0);
    let (top, _) = square_at(&mut part, -2.0, 4.0, 10.0);
    let sections = vec![reference(&part, top, &end), region_reference(&part, top, 0)];
    let at = loft(&mut part, sections, None, ToolOperation::NewBody).expect("the circular cap meets a square");
    let state = part.state_after(at).unwrap();
    assert_eq!(state.bodies().len(), 2);
    let original = state.world().body(state.bodies()[0]);
    assert_eq!(original.edges().count(), 2);
    assert!(original.edges().all(|e| e.is_ring()));
    assert_eq!(
        faces_with_role(&part, at, Token::Start),
        vec![Name::created(
            part.features()[at].name().clone(),
            Token::Start,
            vec![end]
        )]
    );
    assert_close(volumes(&part, at)[0], PI * 5.0 * 5.0 * 5.0);
}

#[test]
fn a_curved_face_cannot_be_a_loft_section() {
    let (mut part, base, solid) = cylinder_for_sections();
    let side = faces_with_role(&part, solid, Token::Side).remove(0);
    let sections = vec![reference(&part, solid, &side), region_reference(&part, base, 0)];
    let result = loft(&mut part, sections, None, ToolOperation::NewBody);
    assert!(matches!(
        result, Err(FeatureError::Parameter(ParameterError::NotPlanarFace { face })) if face == side
    ));
}

#[test]
fn two_squares_loft_into_a_frustum_named_after_the_sections() {
    let (mut part, bottom, top) = two_squares();
    let regions = vec![region_reference(&part, bottom, 0), region_reference(&part, top, 0)];
    let at = loft(&mut part, regions, None, ToolOperation::NewBody).expect("the loft regenerates");
    assert_eq!(volumes(&part, at).len(), 1);
    assert_close(volumes(&part, at)[0], frustum(10.0, 16.0, 4.0));
    let state = part.state_after(at).expect("computed");
    let feature = part.features()[at].name().clone();
    let region = |s: usize| state.sketch_at(s as u32).regions[0].name.clone();
    let (first, last) = (region(0), region(1));
    assert_eq!(
        faces_with_role(&part, at, Token::Start),
        vec![Name::created(feature.clone(), Token::Start, vec![first])]
    );
    assert_eq!(
        faces_with_role(&part, at, Token::End),
        vec![Name::created(feature.clone(), Token::End, vec![last])]
    );
    let sides = faces_with_role(&part, at, Token::Side);
    assert_eq!(sides.len(), 4, "a planar side face per line");
    for side in &sides {
        let NameBody::Created { sources, .. } = side.body() else {
            panic!("a side face is created");
        };
        assert_eq!(
            sources.len(),
            2,
            "a side face is named after a line of each square: {}",
            side.to_text()
        );
    }
}

/// The names of the edges of the bodies after the feature at `at` created in the role `role`, sorted.
fn edges_with_role(part: &Part, at: usize, role: Token) -> Vec<Name> {
    let state = part.state_after(at).expect("computed");
    let world = state.world();
    let mut names: Vec<Name> = state
        .bodies()
        .iter()
        .flat_map(|&b| world.body(b).edges())
        .map(|e| e.name().expect("named at the end of the feature").clone())
        .filter(|n| matches!(n.body(), NameBody::Created { role: r, .. } if *r == role))
        .collect();
    names.sort();
    names
}

/// The names `feature` creates in the role `role` from each of the lines of a rectangle with the names `names` (edits
/// 4 to 7) alone, sorted.
fn from_lines(feature: &Name, role: Token, names: &[Vec<Name>]) -> Vec<Name> {
    let mut created: Vec<Name> = names[4..8]
        .iter()
        .map(|line| Name::created(feature.clone(), role, vec![line[0].clone()]))
        .collect();
    created.sort();
    created
}

/// The areas of the sheets after the feature at `at`, in the order of the bodies; asserts that every body is an open
/// sheet.
pub(crate) fn sheet_areas(part: &Part, at: usize) -> Vec<f64> {
    let state = part.state_after(at).expect("computed");
    let world = state.world();
    state
        .bodies()
        .iter()
        .map(|&b| {
            let body = world.body(b);
            assert_eq!(body.kind(), BodyKind::Sheet);
            assert_eq!(body.outer_shell().expect("a shell").closedness(), Closedness::Open);
            body.area(1e-9).expect("converges")
        })
        .collect()
}

/// The area of the four trapezia between the squares of [`two_squares`]: the sides 4 and 2, 10 apart and 1 inward,
/// so of the slant height √(10² + 1²).
fn walls_area() -> f64 {
    4.0 * (4.0 + 2.0) / 2.0 * sqrt(101.0)
}

#[test]
fn a_loft_as_a_surface_is_the_side_faces_of_its_solid_with_a_named_boundary() {
    let (mut solid, bottom, top) = two_squares();
    let regions = vec![region_reference(&solid, bottom, 0), region_reference(&solid, top, 0)];
    let lofted = loft(&mut solid, regions, None, ToolOperation::NewBody).expect("the solid regenerates");
    let sides = faces_with_role(&solid, lofted, Token::Side);
    assert_eq!(sides.len(), 4);

    let mut part = Part::new(Arc::new(Collect::default()));
    let (bottom, below) = square_at(&mut part, 0.0, 4.0, 0.0);
    let (top, above) = square_at(&mut part, 1.0, 2.0, 10.0);
    let regions = vec![region_reference(&part, bottom, 0), region_reference(&part, top, 0)];
    let at = loft_as(&mut part, regions, None, ProfileResult::Surface).expect("the surface regenerates");
    let areas = sheet_areas(&part, at);
    assert_eq!(areas.len(), 1, "one sheet of the four walls");
    assert_close(areas[0], walls_area());
    // The same feature, so the same names: the faces of the sheet are the side faces of the solid.
    assert_eq!(faces_with_role(&part, at, Token::Side), sides);
    assert!(faces_with_role(&part, at, Token::Start).is_empty() && faces_with_role(&part, at, Token::End).is_empty());
    let feature = part.features()[at].name().clone();
    assert_eq!(
        edges_with_role(&part, at, Token::StartEdge),
        from_lines(&feature, Token::StartEdge, &below)
    );
    assert_eq!(
        edges_with_role(&part, at, Token::EndEdge),
        from_lines(&feature, Token::EndEdge, &above)
    );
}

/// The references of a section of the square sketched at `at` with the names `names`: its four lines, a closed chain
/// (`curves`), or its region.
fn square_section(part: &Part, at: usize, names: &[Vec<Name>], curves: bool) -> Vec<Reference> {
    if curves {
        // Not in the order of the chain: the chain orders them.
        [6, 4, 7, 5]
            .iter()
            .map(|&line| reference(part, at, &names[line][0]))
            .collect()
    } else {
        vec![region_reference(part, at, 0)]
    }
}

#[test]
fn a_section_of_a_closed_chain_of_curves_lofts_as_the_region_it_bounds() {
    let lofted = |curves_below: bool, curves_above: bool| {
        let mut part = Part::new(Arc::new(Collect::default()));
        let (bottom, below) = square_at(&mut part, 0.0, 4.0, 0.0);
        let (top, above) = square_at(&mut part, 1.0, 2.0, 10.0);
        let mut profile = square_section(&part, bottom, &below, curves_below);
        profile.extend(square_section(&part, top, &above, curves_above));
        let at = loft_as(&mut part, profile, None, ProfileResult::Surface).expect("the surface regenerates");
        (
            faces_with_role(&part, at, Token::Side),
            edges_with_role(&part, at, Token::StartEdge),
            edges_with_role(&part, at, Token::EndEdge),
            sheet_areas(&part, at),
        )
    };
    let (sides, start, end, areas) = lofted(false, false);
    assert_eq!((sides.len(), start.len(), end.len(), areas.len()), (4, 4, 4, 1));
    for (below, above) in [(true, true), (true, false), (false, true)] {
        let (chain_sides, chain_start, chain_end, chain_areas) = lofted(below, above);
        assert_eq!((&chain_sides, &chain_start, &chain_end), (&sides, &start, &end));
        assert_close(chain_areas[0], areas[0]);
    }
}

/// A sketch on `placement` of the square [x, x + side]² with a circle of radius `r` about its centre; its index and
/// the reference to its region between the two, the one with a hole.
fn square_with_hole(part: &mut Part, placement: PlaneChoice, x: f64, side: f64, r: f64) -> (usize, Reference) {
    let centre = x + side / 2.0;
    let (at, _) = sketch_of_batches(
        part,
        placement,
        &[rectangle(x, x, side, side), circle(centre, centre, r)],
    );
    let state = part.state_after(at).expect("computed");
    let regions = &state.sketches().last().expect("the sketch").regions;
    let ring = regions
        .iter()
        .find(|r| r.loops.len() == 2)
        .expect("the region with the hole");
    (at, reference(part, at, &ring.name))
}

#[test]
fn the_holes_of_the_sections_loft_into_a_sheet_of_their_own() {
    let mut part = Part::new(Arc::new(Collect::default()));
    let (_, below) = square_with_hole(&mut part, PlaneChoice::Base(BasePlane::Top), 0.0, 4.0, 1.0);
    let plane = above_top(&mut part, 10.0);
    let (_, above) = square_with_hole(&mut part, plane, 1.0, 2.0, 0.5);
    let at = loft_as(&mut part, vec![below, above], None, ProfileResult::Surface).expect("the surface regenerates");
    let areas = sheet_areas(&part, at);
    assert_eq!(areas.len(), 2, "the walls and the wall of the hole share no edge");
    assert_close(areas[0], walls_area());
    // The frustum of a cone between the radii 1 and 0.5, 10 apart: π · (r₀ + r₁) · √(h² + (r₀ − r₁)²).
    assert_close(areas[1], PI * 1.5 * sqrt(100.25));
    let state = part.state_after(at).expect("computed");
    let names: Vec<&Name> = state.bodies().iter().map(|&b| state.world().body(b).name()).collect();
    assert_ne!(names[0], names[1], "the sheets are told apart");
}

#[test]
fn a_curve_is_no_profile_of_a_solid_and_the_sections_of_a_surface_are_all_open_or_all_closed() {
    let mut part = Part::new(Arc::new(Collect::default()));
    let (bottom, _) = square_at(&mut part, 0.0, 4.0, 0.0);
    let (top, above) = square_at(&mut part, 1.0, 2.0, 10.0);
    let sketch = part.features()[top].name().clone();
    let region = region_reference(&part, bottom, 0);
    let lines = |lines: &[usize]| -> Vec<Reference> {
        lines
            .iter()
            .map(|&line| reference(&part, top, &above[line][0]))
            .collect()
    };
    let profile =
        |section: Vec<Reference>| -> Vec<Reference> { std::iter::once(region.clone()).chain(section).collect() };
    let (closed, open) = (profile(lines(&[4, 5, 6, 7])), profile(lines(&[4, 5, 6])));
    let mut mixed = profile(lines(&[4, 5, 6, 7]));
    mixed.push(region_reference(&part, top, 0));

    let error = loft(&mut part, closed, None, ToolOperation::NewBody).expect_err("a curve in the profile of a solid");
    assert!(
        matches!(&error, FeatureError::Reference(1, ReferenceError::WrongKind)),
        "{error:?}"
    );
    let at = part.features().len() - 1;
    part.remove(at);
    let error = loft_as(&mut part, open, None, ProfileResult::Surface).expect_err("an open chain to a region");
    assert!(
        matches!(&error, FeatureError::Parameter(ParameterError::SectionsOpenAndClosed)),
        "{error:?}"
    );
    let at = part.features().len() - 1;
    part.remove(at);
    let error = loft_as(&mut part, mixed, None, ProfileResult::Surface).expect_err("a region and curves");
    assert!(
        matches!(&error, FeatureError::Parameter(ParameterError::SectionNotConnected { sketch: s }) if *s == sketch),
        "{error:?}"
    );
}

/// A part with an open chain on Top and one 10 above it, through `below` and `above`; the indices of the two sketches
/// and the names their edits created (the points, then the lines, see [`polyline`]).
fn two_chains(below: &[(f64, f64)], above: &[(f64, f64)]) -> (Part, [usize; 2], [Vec<Vec<Name>>; 2]) {
    let mut part = Part::new(Arc::new(Collect::default()));
    let (bottom, first) = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &polyline(below));
    let plane = above_top(&mut part, 10.0);
    let (top, second) = sketch_on(&mut part, plane, &polyline(above));
    (part, [bottom, top], [first, second])
}

/// The references to the lines of the chain of `corners` corners sketched at `at` with the names `names`.
fn chain_references(part: &Part, at: usize, names: &[Vec<Name>], corners: usize) -> Vec<Reference> {
    (corners..2 * corners - 1)
        .map(|line| reference(part, at, &names[line][0]))
        .collect()
}

/// An L of two lines of length 4 from the origin, and one of two lines of length 2 from (1, 1): three sides of the
/// squares of [`two_squares`] without their left and top sides.
const BELOW: [(f64, f64); 3] = [(0.0, 0.0), (4.0, 0.0), (4.0, 4.0)];
const ABOVE: [(f64, f64); 3] = [(1.0, 1.0), (3.0, 1.0), (3.0, 3.0)];

#[test]
fn open_chains_loft_into_a_sheet_whose_boundary_is_named_after_their_lines_and_the_points_at_their_ends() {
    let (mut part, [bottom, top], [first, second]) = two_chains(&BELOW, &ABOVE);
    let mut profile = chain_references(&part, bottom, &first, 3);
    profile.extend(chain_references(&part, top, &second, 3));
    let at = loft_as(&mut part, profile, None, ProfileResult::Surface).expect("the surface regenerates");
    let areas = sheet_areas(&part, at);
    assert_eq!(areas.len(), 1);
    assert_close(areas[0], walls_area() / 2.0);
    let feature = part.features()[at].name().clone();
    let created = |role: Token, sources: &[&Name]| {
        Name::created(feature.clone(), role, sources.iter().map(|&n| n.clone()).collect())
    };
    let sorted = |mut names: Vec<Name>| {
        names.sort();
        names
    };
    // The points are edits 0 to 2, the lines edits 3 and 4.
    let (p, q) = (|i: usize| &first[i][0], |i: usize| &second[i][0]);
    assert_eq!(
        faces_with_role(&part, at, Token::Side),
        sorted(vec![
            created(Token::Side, &[p(3), q(3)]),
            created(Token::Side, &[p(4), q(4)])
        ])
    );
    assert_eq!(
        edges_with_role(&part, at, Token::StartEdge),
        sorted(vec![
            created(Token::StartEdge, &[p(3)]),
            created(Token::StartEdge, &[p(4)])
        ])
    );
    assert_eq!(
        edges_with_role(&part, at, Token::EndEdge),
        sorted(vec![created(Token::EndEdge, &[q(3)]), created(Token::EndEdge, &[q(4)])])
    );
    assert_eq!(
        edges_with_role(&part, at, Token::SideEdge),
        sorted(vec![
            created(Token::SideEdge, &[p(0), q(0)]),
            created(Token::SideEdge, &[p(2), q(2)])
        ]),
        "the side edges through the ends of the chains, after the points there"
    );
}

#[test]
fn an_open_section_runs_the_way_of_the_first_however_it_is_drawn_and_chosen() {
    let reversed: Vec<(f64, f64)> = ABOVE.iter().rev().copied().collect();
    let (mut part, [bottom, top], [first, second]) = two_chains(&BELOW, &reversed);
    let mut profile = chain_references(&part, bottom, &first, 3);
    let mut above = chain_references(&part, top, &second, 3);
    above.reverse();
    profile.extend(above);
    let at = loft_as(&mut part, profile, None, ProfileResult::Surface).expect("the surface regenerates");
    let areas = sheet_areas(&part, at);
    assert_eq!(areas.len(), 1);
    assert_close(areas[0], walls_area() / 2.0);
    // The side edges join the ends that lie over each other: the first point below to the last one drawn above.
    let feature = part.features()[at].name().clone();
    let ends = Name::created(
        feature,
        Token::SideEdge,
        vec![first[0][0].clone(), second[2][0].clone()],
    );
    assert!(edges_with_role(&part, at, Token::SideEdge).contains(&ends));
}

#[test]
fn the_side_edges_at_the_ends_of_open_sections_are_fixed_connectors_on_open_outlines() {
    let (mut part, [bottom, top], [first, second]) = two_chains(&BELOW, &ABOVE);
    let mut profile = chain_references(&part, bottom, &first, 3);
    profile.extend(chain_references(&part, top, &second, 3));
    let at = loft_as(&mut part, profile, None, ProfileResult::Surface).expect("the surface regenerates");
    let connectors = connectors_of(&part, at);
    let fixed: Vec<bool> = connectors.connectors.iter().map(|c| c.fixed).collect();
    assert_eq!(fixed, vec![true, false, true], "the ends, and the corner between them");
    assert!(!connectors.closed);
    let lower: Vec<Vec3> = connectors.connectors.iter().map(|c| c.points[0].position).collect();
    let corners = BELOW.map(|(x, y)| Vec3::new(x, y, 0.0));
    for (point, corner) in lower.iter().zip(corners) {
        assert!(point.dist(corner) < 1e-12, "{point:?} at {corner:?}");
    }
    for (outline, chain) in connectors.outlines.iter().zip([BELOW, ABOVE]) {
        let (start, end) = (outline[0].position, outline[outline.len() - 1].position);
        let at = |(x, y): (f64, f64)| Vec3::new(x, y, start.z);
        assert!(start.dist(at(chain[0])) < 1e-12 && end.dist(at(chain[2])) < 1e-12);
    }
}

#[test]
fn a_guide_of_two_curves_through_the_ends_names_the_parts_of_the_boundary_after_its_curves() {
    // A line along x on Top and one 2 above it; on Front, where sketch x is world x and sketch y is world z, the guide
    // through their starts: a line up from the origin to the height 1 and an arc of radius 2 about (−2, 1) that bends
    // to −x, to (√3 − 2, 2).
    let reach = sqrt(3.0) - 2.0;
    let mut part = Part::new(Arc::new(Collect::default()));
    let (bottom, first) = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &polyline(&[(0.0, 0.0), (2.0, 0.0)]),
    );
    let plane = above_top(&mut part, 2.0);
    let (top, second) = sketch_on(&mut part, plane, &polyline(&[(reach, 0.0), (2.0, 0.0)]));
    let turn = PI / 12.0;
    let corners = [
        (0.0, 0.0),
        (0.0, 1.0),
        (-2.0, 1.0),
        (2.0 * cos(turn) - 2.0, 1.0 + 2.0 * sin(turn)),
        (reach, 2.0),
    ];
    let mut edits: Vec<SketchEdit> = corners
        .map(|(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        })
        .to_vec();
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(0),
            end: created(1),
        }),
        construction: false,
    });
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Arc(ArcEntity {
            center: created(2),
            start: created(1),
            mid: created(3),
            end: created(4),
        }),
        construction: false,
    });
    let (guide, drawn) = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Front), &edits);
    let (up, bend) = (&drawn[5][0], &drawn[6][0]);
    let profile = vec![
        reference(&part, bottom, &first[2][0]),
        reference(&part, top, &second[2][0]),
    ];
    let guides = vec![reference(&part, guide, up), reference(&part, guide, bend)];
    let name = part.new_feature_name(Token::Loft);
    let feature = LoftFeature::new(
        name,
        profile,
        None,
        Vec::new(),
        guides,
        LoftPoints::NONE,
        ProfileResult::Surface,
    );
    let at = part.insert(Feature::Loft(feature));
    part.regenerate(at).expect("the guided surface regenerates");
    // On y = 0 between the guide and x = 2: the rectangle of 2 by 1 beside the line, and beside the arc
    // ∫ (4 − √(4 − s²)) ds over [0, 1] = 4 − √3/2 − 2 asin(1/2).
    let areas = sheet_areas(&part, at);
    assert_eq!(areas.len(), 1);
    let exact = 6.0 - sqrt(3.0) / 2.0 - PI / 3.0;
    assert!((areas[0] - exact).abs() < 1e-6, "{} against {exact}", areas[0]);
    let feature = part.features()[at].name().clone();
    let created = |role: Token, sources: &[&Name]| {
        Name::created(feature.clone(), role, sources.iter().map(|&n| n.clone()).collect())
    };
    let sorted = |mut names: Vec<Name>| {
        names.sort();
        names
    };
    // The points are edits 0 and 1, the line is edit 2.
    let (p, q) = (|i: usize| &first[i][0], |i: usize| &second[i][0]);
    assert_eq!(
        faces_with_role(&part, at, Token::Side),
        sorted(vec![
            created(Token::Side, &[p(2), q(2), up]),
            created(Token::Side, &[p(2), q(2), bend])
        ])
    );
    assert_eq!(
        edges_with_role(&part, at, Token::SideEdge),
        sorted(vec![
            created(Token::SideEdge, &[p(0), q(0), up]),
            created(Token::SideEdge, &[p(0), q(0), bend]),
            created(Token::SideEdge, &[p(1), q(1), up]),
            created(Token::SideEdge, &[p(1), q(1), bend]),
        ]),
        "each boundary edge beside the lines in two parts, told apart by the curve of the guide beside it"
    );
}

#[test]
fn open_sections_whose_ends_match_either_way_name_the_sketch_of_the_section() {
    // A line along x below and one along y above, both about the z axis.
    let (mut part, [bottom, top], [first, second]) = two_chains(&[(-1.0, 0.0), (1.0, 0.0)], &[(0.0, -1.0), (0.0, 1.0)]);
    let sketch = part.features()[top].name().clone();
    let mut profile = chain_references(&part, bottom, &first, 2);
    profile.extend(chain_references(&part, top, &second, 2));
    let error = loft_as(&mut part, profile, None, ProfileResult::Surface).expect_err("either way");
    let FeatureError::Operation(failure) = &error else {
        panic!("{error:?}");
    };
    assert_eq!(
        failure.error,
        OperationError::Loft(Box::new(LoftError::EndsAmbiguous(1)))
    );
    assert_eq!(failure.objects, vec![sketch]);
}

#[test]
fn the_sections_follow_the_order_of_the_choice() {
    let (mut part, bottom, top) = two_squares();
    let regions = vec![region_reference(&part, top, 0), region_reference(&part, bottom, 0)];
    let at = loft(&mut part, regions, None, ToolOperation::NewBody).expect("the loft regenerates");
    assert_close(volumes(&part, at)[0], frustum(10.0, 16.0, 4.0));
    let state = part.state_after(at).expect("computed");
    let feature = part.features()[at].name().clone();
    let small = state.sketch_at(1).regions[0].name.clone();
    assert_eq!(
        faces_with_role(&part, at, Token::Start),
        vec![Name::created(feature, Token::Start, vec![small])],
        "the section chosen first is the start"
    );
}

/// A part with a block [0, 10]² × [0, 5] and a loft from the square [3, 7]² 2 above Top to the square [4, 6]² 12
/// above Top with the operation `operation` makes of the scope of the block; the part and the index of the loft or its
/// failure.
fn through_block(operation: impl Fn(Vec<Reference>) -> ToolOperation) -> (Part, Result<usize, FeatureError>) {
    let mut part = Part::new(Arc::new(Collect::default()));
    let (block_sketch, _) = square_at(&mut part, 0.0, 10.0, 0.0);
    let name = part.new_feature_name(Token::Extrude);
    let block = crate::tests::extrude(name, vec![region_reference(&part, block_sketch, 0)], 5.0);
    let at_block = part.insert(block);
    part.regenerate(at_block).expect("the block regenerates");
    let state = part.state_after(at_block).expect("computed");
    let body = state.world().body(state.bodies()[0]).name().clone();
    let scope = vec![reference(&part, at_block, &body)];
    let (bottom, _) = square_at(&mut part, 3.0, 4.0, 2.0);
    let (top, _) = square_at(&mut part, 4.0, 2.0, 12.0);
    let regions = vec![region_reference(&part, bottom, 0), region_reference(&part, top, 0)];
    let result = loft(&mut part, regions, None, operation(scope));
    (part, result)
}

/// The volume of the loft of [`through_block`] and of its part inside the block: the side shrinks linearly from 4 at
/// z = 2 to 2 at z = 12, so 3.4 at z = 5.
fn loft_and_inside() -> (f64, f64) {
    let whole = frustum(10.0, 16.0, 4.0);
    let inside = frustum(3.0, 16.0, 3.4 * 3.4);
    (whole, inside)
}

#[test]
fn every_result_kind_applies_to_the_loft() {
    let (whole, inside) = loft_and_inside();
    let block = 500.0;
    let (part, at) = through_block(ToolOperation::Add);
    let at = at.expect("the union regenerates");
    assert_eq!(volumes(&part, at).len(), 1);
    assert_close(volumes(&part, at)[0], block + whole - inside);
    let (part, at) = through_block(ToolOperation::Remove);
    let at = at.expect("the subtraction regenerates");
    assert_close(volumes(&part, at)[0], block - inside);
    let (part, at) = through_block(ToolOperation::Intersect);
    let at = at.expect("the intersection regenerates");
    assert_close(volumes(&part, at)[0], inside);
    let (part, at) = through_block(|_| ToolOperation::NewBody);
    let at = at.expect("the new body regenerates");
    let mut found = volumes(&part, at);
    found.sort_by(f64::total_cmp);
    assert_close(found[0], whole);
    assert_close(found[1], block);
}

#[test]
fn a_reference_to_a_cap_survives_switching_the_result_kind() {
    let (mut part, at) = through_block(|_| ToolOperation::NewBody);
    let at = at.expect("the new body regenerates");
    let end = faces_with_role(&part, at, Token::End);
    assert_eq!(end.len(), 1);
    let Feature::Loft(new_body) = part.features()[at].clone() else {
        panic!("the loft");
    };
    let state = part.state_after(at - 1).expect("computed");
    let body = state.world().body(state.bodies()[0]).name().clone();
    let scope = vec![Reference::new(state, body).expect("the block exists")];
    let added = LoftFeature::new(
        new_body.header().name().clone(),
        new_body.profile().to_vec(),
        None,
        Vec::new(),
        Vec::new(),
        LoftPoints::NONE,
        ProfileResult::Solid(ToolOperation::Add(scope)),
    );
    part.replace(at, Feature::Loft(added));
    part.regenerate(at).expect("the union regenerates");
    assert_eq!(
        faces_with_role(&part, at, Token::End),
        end,
        "the top cap keeps its name"
    );
}

/// A part with the circle of radius 5 about the origin on Top and the rectangle [−4, 4] × [−2, 2] 10 above it, the
/// loft from the circle to the rectangle begun at corner `corner` of the rectangle (in the order of [`rectangle`]: lower
/// left, lower right, upper right, upper left), or at the default without one; the points on the circle where the
/// solid has a vertex.
fn circle_to_rectangle(corner: Option<usize>) -> Vec<Vec3> {
    let mut part = Part::new(Arc::new(Collect::default()));
    let (bottom, _) = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 0.0, 5.0));
    let above = above_top(&mut part, 10.0);
    let (top, names) = sketch_on(&mut part, above, &rectangle(-4.0, -2.0, 8.0, 4.0));
    let start = corner.map(|c| reference(&part, top, &names[c][0]));
    let regions = vec![region_reference(&part, bottom, 0), region_reference(&part, top, 0)];
    let at = loft(&mut part, regions, start, ToolOperation::NewBody).expect("the loft regenerates");
    let state = part.state_after(at).expect("computed");
    let world = state.world();
    let solid = world.body(*state.bodies().last().expect("the loft"));
    assert_eq!(solid.faces().filter(|f| f.name().to_text().contains("Side")).count(), 4);
    solid
        .vertices()
        .map(|v| v.point())
        .filter(|p| p.z.abs() < 1e-9)
        .collect()
}

/// True if one of `points` lies on the circle of radius 5 in the direction of (x, y).
fn split_toward(points: &[Vec3], x: f64, y: f64) -> bool {
    let toward = Vec3::new(x, y, 0.0) * (5.0 / sqrt(x * x + y * y));
    points.iter().any(|p| p.dist(toward) < 1e-9)
}

#[test]
fn the_start_chooses_where_a_circle_is_split_against_a_rectangle() {
    let default = circle_to_rectangle(None);
    assert_eq!(default.len(), 4, "four arcs");
    for (x, y) in [(-4.0, -2.0), (4.0, -2.0), (4.0, 2.0), (-4.0, 2.0)] {
        assert!(
            split_toward(&default, x, y),
            "without a start every corner: {default:?}"
        );
    }
    let lower_left = circle_to_rectangle(Some(0));
    assert!(split_toward(&lower_left, -4.0, -2.0));
    assert!(!split_toward(&lower_left, 4.0, -2.0));
    let lower_right = circle_to_rectangle(Some(1));
    assert!(
        split_toward(&lower_right, 4.0, -2.0),
        "the circle is split toward the start: {lower_right:?}"
    );
    assert!(!split_toward(&lower_right, -4.0, -2.0));
}

#[test]
fn regions_of_one_sketch_are_too_few_sections() {
    let (mut part, bottom, _) = two_squares();
    let regions = vec![region_reference(&part, bottom, 0)];
    let error = loft(&mut part, regions, None, ToolOperation::NewBody).expect_err("one section");
    assert!(
        matches!(error, FeatureError::Parameter(ParameterError::TooFewSections)),
        "{error:?}"
    );
}

#[test]
fn a_section_of_two_profiles_is_not_connected() {
    let (mut part, bottom, _) = two_squares();
    let above = above_top(&mut part, 10.0);
    let squares = [rectangle(0.0, 0.0, 1.0, 1.0), rectangle(3.0, 3.0, 1.0, 1.0)];
    let (top, _) = sketch_of_batches(&mut part, above, &squares);
    let sketch = part.features()[top].name().clone();
    let regions = vec![
        region_reference(&part, bottom, 0),
        region_reference(&part, top, 0),
        region_reference(&part, top, 1),
    ];
    let error = loft(&mut part, regions, None, ToolOperation::NewBody).expect_err("two profiles in one section");
    assert!(
        matches!(&error, FeatureError::Parameter(ParameterError::SectionNotConnected { sketch: s }) if *s == sketch),
        "{error:?}"
    );
}

#[test]
fn a_start_off_the_corners_of_a_section_fails() {
    let mut part = Part::new(Arc::new(Collect::default()));
    let (bottom, centre) = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 0.0, 5.0));
    let above = above_top(&mut part, 10.0);
    let (top, _) = sketch_on(&mut part, above, &rectangle(-4.0, -2.0, 8.0, 4.0));
    let start = Some(reference(&part, top, &centre[0][0]));
    let regions = vec![region_reference(&part, bottom, 0), region_reference(&part, top, 0)];
    let error = loft(&mut part, regions, start, ToolOperation::NewBody).expect_err("the centre is no corner");
    assert!(
        matches!(error, FeatureError::Parameter(ParameterError::StartNotOnSection)),
        "{error:?}"
    );
}

#[test]
fn a_failed_loft_names_the_sketch_of_its_section() {
    let mut part = Part::new(Arc::new(Collect::default()));
    let (bottom, _) = square_at(&mut part, 0.0, 10.0, 0.0);
    let above = above_top(&mut part, 10.0);
    let square_with_hole = [rectangle(0.0, 0.0, 10.0, 10.0), circle(5.0, 5.0, 2.0)];
    let (top, _) = sketch_of_batches(&mut part, above, &square_with_hole);
    let sketch = part.features()[top].name().clone();
    let state = part.state_after(top).expect("computed");
    let ring = state
        .sketches()
        .last()
        .expect("the sketch")
        .regions
        .iter()
        .position(|r| r.loops.len() == 2);
    let ring = ring.expect("the square with the hole is a region of two loops");
    let regions = vec![region_reference(&part, bottom, 0), region_reference(&part, top, ring)];
    let error = loft(&mut part, regions, None, ToolOperation::NewBody).expect_err("one loop against two");
    let FeatureError::Operation(failure) = error else {
        panic!("the loft fails: {error:?}");
    };
    assert_eq!(failure.operation, OperationKind::Loft);
    assert_eq!(
        failure.error,
        OperationError::Loft(Box::new(LoftError::LoopCountMismatch(1)))
    );
    assert_eq!(failure.objects, vec![sketch]);
}

/// The point of the entity named `entity` of the sketch at `sketch` at the fraction `at` of its range.
pub(crate) fn profile_point(part: &Part, sketch: usize, entity: &Name, at: f64) -> ProfilePoint {
    ProfilePoint {
        entity: reference(part, sketch, entity),
        at,
    }
}

/// A part with the square [0, 4]² on Top and the same 10 above it; the indices of the two sketches and the names of
/// the lines of each, from the lower one counterclockwise.
fn two_equal_squares() -> (Part, usize, usize, Vec<Name>, Vec<Name>) {
    let mut part = Part::new(Arc::new(Collect::default()));
    let (bottom, below) = square_at(&mut part, 0.0, 4.0, 0.0);
    let (top, above) = square_at(&mut part, 0.0, 4.0, 10.0);
    let lines = |names: &[Vec<Name>]| names[4..8].iter().map(|n| n[0].clone()).collect();
    (part, bottom, top, lines(&below), lines(&above))
}

#[test]
fn a_connection_a_corner_on_twists_two_squares() {
    let (mut part, bottom, top, below, above) = two_equal_squares();
    let regions = vec![region_reference(&part, bottom, 0), region_reference(&part, top, 0)];
    // The lower left corner below, the start of the lower line, to the lower right one above, the start of the right
    // line: every corner runs to the next one counterclockwise.
    let twist = LoftConnection {
        points: vec![
            profile_point(&part, bottom, &below[0], 0.0),
            profile_point(&part, top, &above[1], 0.0),
        ],
    };
    let name = part.new_feature_name(Token::Loft);
    let feature = LoftFeature::new(
        name,
        regions,
        None,
        vec![twist],
        Vec::new(),
        LoftPoints::NONE,
        ProfileResult::Solid(ToolOperation::NewBody),
    );
    let at = part.insert(Feature::Loft(feature));
    part.regenerate(at).expect("the loft regenerates");
    // The rulings from each corner to the next one above: their midpoints make a square of half the area, so
    // h/6 · (16 + 4 · 8 + 16) against 160 untwisted.
    assert_close(volumes(&part, at)[0], 10.0 / 6.0 * (16.0 + 4.0 * 8.0 + 16.0));
}

#[test]
fn a_connection_inside_the_lines_where_the_rules_match_keeps_the_shape() {
    let (mut part, bottom, top, below, above) = two_equal_squares();
    let regions = vec![region_reference(&part, bottom, 0), region_reference(&part, top, 0)];
    let middle = LoftConnection {
        points: vec![
            profile_point(&part, bottom, &below[0], 0.5),
            profile_point(&part, top, &above[0], 0.5),
        ],
    };
    let name = part.new_feature_name(Token::Loft);
    let at = part.insert(Feature::Loft(LoftFeature::new(
        name,
        regions,
        None,
        vec![middle],
        Vec::new(),
        LoftPoints::NONE,
        ProfileResult::Solid(ToolOperation::NewBody),
    )));
    part.regenerate(at).expect("the loft regenerates");
    assert_close(volumes(&part, at)[0], 160.0);
}

#[test]
fn a_connection_on_a_piece_a_line_of_an_earlier_name_is_drawn_onto_stays_where_it_was() {
    // The squares of `two_equal_squares`, the lower line below split at x = 2: the names of its pieces sort after
    // those of new lines. A connection at the middle of the right piece, x = 3, to x = 3 above keeps the shape.
    let mut part = Part::new(Arc::new(Collect::default()));
    let mut edits = rectangle(0.0, 0.0, 4.0, 4.0);
    let split = edits.len();
    edits.push(SketchEdit::Split {
        entity: created(4),
        at: SplitPlace::Nearest(Vec3::new(2.0, 0.0, 0.0)),
    });
    let (bottom, below) = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &edits);
    let (top, above) = square_at(&mut part, 0.0, 4.0, 10.0);
    let [left, right] = [0, 1].map(|k| below[split][k].clone());
    let sketch = solved_sketch(&part, bottom);
    let starts_at = |piece: &Name, x: f64| {
        let curve = sketch.named_curve(piece).expect("an entity").expect("a curve");
        curve.curve.eval(curve.t0).dist(Vec3::new(x, 0.0, 0.0)) < 1e-9
    };
    assert!(
        starts_at(&left, 0.0) && starts_at(&right, 2.0),
        "the pieces from left to right"
    );
    let connection = LoftConnection {
        points: vec![
            profile_point(&part, bottom, &right, 0.5),
            profile_point(&part, top, &above[4][0], 0.75),
        ],
    };
    let name = part.new_feature_name(Token::Loft);
    let at = part.insert(Feature::Loft(LoftFeature::new(
        name,
        vec![region_reference(&part, bottom, 0), region_reference(&part, top, 0)],
        None,
        vec![connection],
        Vec::new(),
        LoftPoints::NONE,
        ProfileResult::Solid(ToolOperation::NewBody),
    )));
    part.regenerate(at).expect("the loft regenerates");
    assert_close(volumes(&part, at)[0], 160.0);
    // A line drawn onto the right piece, from the point of the split to the corner: its name sorts first, so the
    // stretch is a piece of the line before it is one of the right piece, and the connection is found on it all the
    // same, at the same place.
    let line = SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: SketchRef::Name(below[split][2].clone()),
            end: SketchRef::Name(below[1][0].clone()),
        }),
        construction: false,
    };
    let (drawn, created) = sketch.edit(&[line]).expect("the sketch solves");
    assert!(created[0][0] < right, "the line drawn sorts before the piece");
    let sketch_name = part.features()[bottom].name().clone();
    let feature = SketchFeature::new(sketch_name, PlaneChoice::Base(BasePlane::Top), false, drawn);
    part.replace(bottom, Feature::Sketch(feature));
    part.regenerate(bottom).expect("every feature regenerates");
    assert_close(volumes(&part, at)[0], 160.0);
}

#[test]
fn a_connection_off_the_outer_loop_of_its_section_fails() {
    let (mut part, bottom, top, below, above) = two_equal_squares();
    let regions = vec![region_reference(&part, bottom, 0), region_reference(&part, top, 0)];
    let not_on_section = |error: &FeatureError| {
        matches!(
            error,
            FeatureError::Parameter(ParameterError::ConnectionNotOnSection { connection: 1 })
        )
    };
    let fine = LoftConnection {
        points: vec![
            profile_point(&part, bottom, &below[0], 0.0),
            profile_point(&part, top, &above[0], 0.0),
        ],
    };
    let cases = [
        // The point of the first section on an entity of the second sketch.
        vec![
            profile_point(&part, top, &above[2], 0.0),
            profile_point(&part, top, &above[2], 0.0),
        ],
        // Beyond the end of a line.
        vec![
            profile_point(&part, bottom, &below[2], 1.5),
            profile_point(&part, top, &above[2], 0.0),
        ],
        // One point for two sections.
        vec![profile_point(&part, bottom, &below[2], 0.0)],
    ];
    for points in cases {
        let name = part.new_feature_name(Token::Loft);
        let connections = vec![fine.clone(), LoftConnection { points }];
        let feature = LoftFeature::new(
            name,
            regions.clone(),
            None,
            connections,
            Vec::new(),
            LoftPoints::NONE,
            ProfileResult::Solid(ToolOperation::NewBody),
        );
        let at = part.insert(Feature::Loft(feature));
        let error = part.regenerate(at).map_err(|f| f.error).expect_err("off its section");
        assert!(not_on_section(&error), "{error:?}");
        part.remove(at);
    }
}

#[test]
fn connections_that_cross_name_the_sketch_of_the_section() {
    let (mut part, bottom, top, below, above) = two_equal_squares();
    let sketch = part.features()[top].name().clone();
    let regions = vec![region_reference(&part, bottom, 0), region_reference(&part, top, 0)];
    let connect = |i: usize, j: usize| LoftConnection {
        points: vec![
            profile_point(&part, bottom, &below[i], 0.0),
            profile_point(&part, top, &above[j], 0.0),
        ],
    };
    let connections = vec![connect(0, 0), connect(1, 3), connect(2, 1)];
    let name = part.new_feature_name(Token::Loft);
    let feature = LoftFeature::new(
        name,
        regions,
        None,
        connections,
        Vec::new(),
        LoftPoints::NONE,
        ProfileResult::Solid(ToolOperation::NewBody),
    );
    let at = part.insert(Feature::Loft(feature));
    let error = part.regenerate(at).map_err(|f| f.error).expect_err("crossing");
    let FeatureError::Operation(failure) = error else {
        panic!("the loft fails: {error:?}");
    };
    let OperationError::Loft(error) = &failure.error else {
        panic!("a failure of the loft, got {:?}", failure.error);
    };
    let LoftError::ConnectionsCross { section: 1, at } = **error else {
        panic!("connections that cross at the second section: {:?}", failure.error);
    };
    assert_eq!(failure.position, Some(at), "the place of the failure marks where");
    assert_eq!(failure.objects, vec![sketch]);
}

/// The chord at which the tests sample the outlines of the sections, in mm.
const OUTLINE_CHORD: f64 = 0.01;
/// The angle at which the tests sample the outlines of the sections, in rad.
const OUTLINE_ANGLE: f64 = 0.2;

/// The connectors of the loft at `at` of `part`.
pub(crate) fn connectors_of(part: &Part, at: usize) -> LoftConnectors {
    let input = part.state_before(at).expect("computed");
    part.features()[at]
        .loft_connectors(input, OUTLINE_CHORD, OUTLINE_ANGLE)
        .expect("the connectors")
        .expect("a loft has connectors")
}

/// The point of the entity named `entity` at the fraction `at` of its range, in space, in the state before the
/// feature at `before`.
fn point_of(part: &Part, before: usize, entity: &Name, at: f64) -> Vec3 {
    let state = part.state_before(before).expect("computed");
    let (curve, place) = state
        .sketches()
        .find_map(|entry| {
            let Ok(pm_sketch::SketchObject::Entity(e)) = entry.sketch.object(entity) else {
                return None;
            };
            let curve = entry.sketch.entity_curve(e).expect("valid").expect("a curve");
            Some((curve, entry.sketch.frame().to_world()))
        })
        .expect("the entity lies in a sketch");
    place.apply_point(pm_geometry::CurveEval::eval(&curve.curve, curve.parameter_at(at)))
}

#[test]
fn the_connectors_run_where_the_loft_puts_its_side_edges_and_name_their_connections() {
    let (mut part, bottom, top, below, above) = two_equal_squares();
    let regions = vec![region_reference(&part, bottom, 0), region_reference(&part, top, 0)];
    let at = loft(&mut part, regions.clone(), None, ToolOperation::NewBody).expect("the loft regenerates");
    let connectors = connectors_of(&part, at);
    assert_eq!(connectors.connectors.len(), 4, "one per corner");
    for connector in &connectors.connectors {
        assert_eq!(connector.connection, None);
        let [lower, upper] = &connector.points[..] else {
            panic!("a point per section");
        };
        assert!(
            (upper.position - lower.position).dist(Vec3::new(0.0, 0.0, 10.0)) < 1e-9,
            "every corner up"
        );
        for p in [lower, upper] {
            assert!(point_of(&part, at, &p.entity, p.at).dist(p.position) < 1e-9);
        }
    }
    // Per section four lines from end to end: two points each, the fractions along the loop.
    assert!(connectors.closed && connectors.connectors.iter().all(|c| !c.fixed));
    assert_eq!(connectors.outlines.len(), 2);
    for (outline, lines) in connectors.outlines.iter().zip([&below, &above]) {
        assert_eq!(outline.len(), 8);
        for (i, p) in outline.iter().enumerate() {
            assert_eq!(p.entity, lines[i / 2]);
            assert_eq!(p.at, if i % 2 == 0 { 0.0 } else { 1.0 });
            assert!(point_of(&part, at, &p.entity, p.at).dist(p.position) < 1e-9);
        }
    }

    // A connection a corner on: its connector names it, the others follow it.
    let twist = LoftConnection {
        points: vec![
            profile_point(&part, bottom, &below[0], 0.0),
            profile_point(&part, top, &above[1], 0.0),
        ],
    };
    let name = part.features()[at].name().clone();
    let feature = LoftFeature::new(
        name,
        regions,
        None,
        vec![twist],
        Vec::new(),
        LoftPoints::NONE,
        ProfileResult::Solid(ToolOperation::NewBody),
    );
    part.replace(at, Feature::Loft(feature));
    part.regenerate(at).expect("the loft regenerates");
    let connectors = connectors_of(&part, at);
    let connected: Vec<&LoftConnector> = connectors
        .connectors
        .iter()
        .filter(|c| c.connection == Some(0))
        .collect();
    assert_eq!(connected.len(), 1);
    assert!(connected[0].points[0].position.dist(Vec3::ZERO) < 1e-9);
    assert!(connected[0].points[1].position.dist(Vec3::new(4.0, 0.0, 10.0)) < 1e-9);
}

#[test]
fn a_connector_taken_as_a_connection_keeps_the_loft() {
    // A circle against a rectangle: the connectors of the default matching, one of them set as a connection, give
    // the same solid.
    let mut part = Part::new(Arc::new(Collect::default()));
    let (bottom, _) = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 0.0, 5.0));
    let above = above_top(&mut part, 10.0);
    let (top, _) = sketch_on(&mut part, above, &rectangle(-4.0, -2.0, 8.0, 4.0));
    let regions = vec![region_reference(&part, bottom, 0), region_reference(&part, top, 0)];
    let at = loft(&mut part, regions.clone(), None, ToolOperation::NewBody).expect("the loft regenerates");
    let volume = volumes(&part, at)[0];
    let connectors = connectors_of(&part, at);
    assert_eq!(connectors.connectors.len(), 4, "the circle in four arcs");
    let sketches = [bottom, top];
    for connector in &connectors.connectors {
        let points = connector
            .points
            .iter()
            .zip(sketches)
            .map(|(p, s)| profile_point(&part, s, &p.entity, p.at))
            .collect();
        let name = part.features()[at].name().clone();
        let connection = LoftConnection { points };
        let feature = LoftFeature::new(
            name,
            regions.clone(),
            None,
            vec![connection],
            Vec::new(),
            LoftPoints::NONE,
            ProfileResult::Solid(ToolOperation::NewBody),
        );
        part.replace(at, Feature::Loft(feature));
        part.regenerate(at).expect("the loft regenerates");
        assert_close(volumes(&part, at)[0], volume);
    }
}

/// Inserts the loft of `regions` along the guides `guides` as a new body and regenerates from it; its index or the
/// failure.
fn guided_loft(part: &mut Part, regions: Vec<Reference>, guides: Vec<Reference>) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(Token::Loft);
    let feature = LoftFeature::new(
        name,
        regions,
        None,
        Vec::new(),
        guides,
        LoftPoints::NONE,
        ProfileResult::Solid(ToolOperation::NewBody),
    );
    let at = part.insert(Feature::Loft(feature));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// A part with circles of radius 3 about the z axis on Top and 2 above it and, on Front, the arc of a meridian of the
/// torus about the z axis with the radii 3 − √3 and 2 about the height 1, from (3, 0, 0) through (5 − √3, 0, 1) to
/// (3, 0, 2), with a point entity at its centre; the references to the regions of the circles, the index of the sketch
/// of the arc, and the names of the arc and of the point entity.
fn circles_and_a_meridian() -> (Part, Vec<Reference>, usize, Name, Name) {
    let mut part = Part::new(Arc::new(Collect::default()));
    let (bottom, _) = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 0.0, 3.0));
    let above = above_top(&mut part, 2.0);
    let (top, _) = sketch_on(&mut part, above, &circle(0.0, 0.0, 3.0));
    // On Front sketch x is world x and sketch y is world z.
    let r = 3.0 - sqrt(3.0);
    let mut edits: Vec<SketchEdit> = [(r, 1.0), (3.0, 0.0), (r + 2.0, 1.0), (3.0, 2.0)]
        .map(|(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        })
        .to_vec();
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Arc(ArcEntity {
            center: created(0),
            start: created(1),
            mid: created(2),
            end: created(3),
        }),
        construction: false,
    });
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Point(PointEntity { point: created(0) }),
        construction: false,
    });
    let (guide, names) = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Front), &edits);
    let regions = vec![region_reference(&part, bottom, 0), region_reference(&part, top, 0)];
    (part, regions, guide, names[4][0].clone(), names[5][0].clone())
}

/// The volume inside the torus of [`circles_and_a_meridian`] between z = 0 and 2: π (2 R² + 2 R (√3 + 2π/3) + 22/3)
/// with R = 3 − √3.
fn belt_volume() -> f64 {
    let r = 3.0 - sqrt(3.0);
    PI * (2.0 * r * r + 2.0 * r * (sqrt(3.0) + 2.0 * PI / 3.0) + 22.0 / 3.0)
}

#[test]
fn an_arc_of_a_sketch_guides_two_circles_into_the_belt_of_a_torus() {
    // As CADFS: one guide scales the ring about its centre, the solid of revolution of the guide.
    let (mut part, regions, guide, arc, _) = circles_and_a_meridian();
    let guides = vec![reference(&part, guide, &arc)];
    let at = guided_loft(&mut part, regions, guides).expect("the loft regenerates");
    assert_close(volumes(&part, at)[0], belt_volume());
    // The guide holds its side edge: no connector to drag there.
    assert!(connectors_of(&part, at).connectors.is_empty());
}

#[test]
fn to_the_next_guide_an_arc_of_a_sketch_moves_two_circles_along_unscaled() {
    // The influence of the guides reaches round the ring to the guide itself: every point moves by its move, so every
    // horizontal section is the circle of radius 3 moved along x, π · 9 · 2 in all, where the default scales the ring
    // into the belt of the torus.
    let (mut part, regions, guide, arc, _) = circles_and_a_meridian();
    let guides = vec![reference(&part, guide, &arc)];
    let name = part.new_feature_name(Token::Loft);
    let feature = LoftFeature::new(
        name,
        regions,
        None,
        Vec::new(),
        guides,
        LoftPoints::NONE,
        ProfileResult::Solid(ToolOperation::NewBody),
    );
    assert_eq!(feature.influence(), GuideInfluence::ToNextSharp, "the default");
    let feature = feature.with_influence(GuideInfluence::ToNextGuide);
    assert_eq!(feature.influence(), GuideInfluence::ToNextGuide);
    let at = part.insert(Feature::Loft(feature));
    part.regenerate(at).map_err(|f| f.error).expect("the loft regenerates");
    assert_close(volumes(&part, at)[0], 18.0 * PI);
}

#[test]
fn an_arc_of_a_3d_sketch_guides_as_the_same_arc_of_a_planar_one() {
    // The meridian of the belt drawn in a 3D sketch, in the coordinates of the world: the same solid.
    let (mut part, regions, _, _, _) = circles_and_a_meridian();
    let r = 3.0 - sqrt(3.0);
    let mut edits: Vec<SketchEdit> = [(r, 1.0), (3.0, 0.0), (r + 2.0, 1.0), (3.0, 2.0)]
        .map(|(x, z)| SketchEdit::AddPoint {
            position: Vec3::new(x, 0.0, z),
        })
        .to_vec();
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Arc(ArcEntity {
            center: created(0),
            start: created(1),
            mid: created(2),
            end: created(3),
        }),
        construction: false,
    });
    let name = part.new_feature_name(Token::SpatialSketch);
    let world = pm_geometry::Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("the axes of the world");
    let (sketch, names) = Sketch::new_spatial(name.clone(), world)
        .edit(&edits)
        .expect("the sketch solves");
    let guide = part.insert(Feature::Sketch(SketchFeature::spatial(name, sketch)));
    part.regenerate(guide).expect("the 3D sketch regenerates");
    let guides = vec![reference(&part, guide, &names[4][0])];
    let at = guided_loft(&mut part, regions, guides).expect("the loft regenerates");
    assert_close(volumes(&part, at)[0], belt_volume());
}

#[test]
fn a_straight_edge_of_a_body_guides_a_loft_as_its_side_edge() {
    // A block on the square [0, 4]² from Top up to 10, and the loft of the same square on Top and 10 above it along
    // the edge of the block at the corner (0, 0): the straight guide is the side edge the loft draws there anyway.
    let (mut part, bottom, top, _, _) = two_equal_squares();
    let name = part.new_feature_name(Token::Extrude);
    let block = part.insert(extrude(name, vec![region_reference(&part, bottom, 0)], 10.0));
    part.regenerate(block).expect("the block regenerates");
    let state = part.state_after(block).expect("computed");
    let edge = state
        .world()
        .edges()
        .iter()
        .find(|&(id, _)| {
            let e = state.world().edge(id);
            let (a, b) = (e.curve().eval(e.t0()), e.curve().eval(e.t1()));
            a.dist(Vec3::ZERO) < 1e-9 && b.dist(Vec3::new(0.0, 0.0, 10.0)) < 1e-9
                || b.dist(Vec3::ZERO) < 1e-9 && a.dist(Vec3::new(0.0, 0.0, 10.0)) < 1e-9
        })
        .map(|(_, e)| e.name().expect("named").clone())
        .expect("the edge at the corner");
    let regions = vec![region_reference(&part, bottom, 0), region_reference(&part, top, 0)];
    let guides = vec![reference(&part, block, &edge)];
    let at = guided_loft(&mut part, regions, guides).expect("the loft regenerates");
    assert_close(volumes(&part, at)[1], 160.0);
}

#[test]
fn an_edge_of_a_guide_that_a_blend_takes_whole_is_left_out_beside_the_edge_of_the_blend() {
    // The block on the square [0, 4]² with a round of radius 1 along its edge at the corner (0, 0): the round takes the
    // edge whole, and its contact on the wall y = 0 runs from (1, 0, 0) to (1, 0, 10), on the sides of both squares, so
    // that the loft along it is the block without the round.
    let (mut part, bottom, top, _, _) = two_equal_squares();
    let name = part.new_feature_name(Token::Extrude);
    let block = part.insert(extrude(name, vec![region_reference(&part, bottom, 0)], 10.0));
    part.regenerate(block).expect("the block regenerates");
    let upright = |part: &Part, at: usize, (x, y): (f64, f64)| -> Reference {
        let world = part.state_after(at).expect("computed").world();
        let [foot, head] = [0.0, 10.0].map(|z| Vec3::new(x, y, z));
        let (_, edge) = world
            .edges()
            .iter()
            .find(|&(id, _)| {
                let e = world.edge(id);
                let (a, b) = (e.curve().eval(e.t0()), e.curve().eval(e.t1()));
                (a.dist(foot) < 1e-9 && b.dist(head) < 1e-9) || (a.dist(head) < 1e-9 && b.dist(foot) < 1e-9)
            })
            .expect("an upright edge there");
        reference(part, at, &edge.name().expect("named").clone())
    };
    let (taken, opposite) = (upright(&part, block, (0.0, 0.0)), upright(&part, block, (4.0, 4.0)));
    let name = part.new_feature_name(Token::Fillet);
    let set = FilletSet {
        targets: vec![taken.clone()],
        size: 1.0,
        controls: Vec::new(),
    };
    let round = part.insert(Feature::Fillet(FilletFeature::new(name, vec![set], false)));
    part.regenerate(round).expect("the round regenerates");
    let contact = upright(&part, round, (1.0, 0.0));
    let regions = || vec![region_reference(&part, bottom, 0), region_reference(&part, top, 0)];
    let (first, second, third) = (regions(), regions(), regions());

    let at = guided_loft(&mut part, first, vec![contact.clone(), taken.clone()]).expect("the loft regenerates");
    assert_close(volumes(&part, at)[1], 160.0);
    let [FeatureWarning::GuideEdgeTaken { edge }] = part.warnings(at) else {
        panic!("{:?}", part.warnings(at));
    };
    assert_eq!(edge, taken.name());
    part.remove(at);

    // Alone, or beside an edge that is none of the round, nothing runs where the edge was.
    for (regions, guides, lost) in [
        (second, vec![taken.clone()], 0),
        (third, vec![opposite, taken.clone()], 1),
    ] {
        let first_guide = regions.len();
        let error = guided_loft(&mut part, regions, guides).expect_err("the edge is lost");
        let FeatureError::Reference(at, ReferenceError::Lost) = error else {
            panic!("{error:?}");
        };
        assert_eq!(at, first_guide + lost);
        part.remove(part.features().len() - 1);
    }
}

#[test]
fn a_point_of_a_sketch_is_no_guide() {
    let (mut part, regions, guide, _, point) = circles_and_a_meridian();
    let guides = vec![reference(&part, guide, &point)];
    let error = guided_loft(&mut part, regions, guides).expect_err("a point");
    assert!(
        matches!(&error, FeatureError::Parameter(ParameterError::GuideNotCurve { guide }) if *guide == point),
        "{error:?}"
    );
}

#[test]
fn a_guide_off_the_sections_names_the_sketch_of_the_section() {
    let (mut part, mut regions, guide, arc, _) = circles_and_a_meridian();
    // A smaller circle above, which the meridian misses.
    let above = above_top(&mut part, 2.0);
    let (smaller, _) = sketch_on(&mut part, above, &circle(0.0, 0.0, 2.5));
    regions[1] = region_reference(&part, smaller, 0);
    let guides = vec![reference(&part, guide, &arc)];
    let error = guided_loft(&mut part, regions, guides).expect_err("off the circle");
    let FeatureError::Operation(failure) = error else {
        panic!("the loft fails: {error:?}");
    };
    assert_eq!(
        failure.error,
        OperationError::Loft(Box::new(LoftError::GuideMissesSection { guide: 0, section: 1 }))
    );
    assert_eq!(failure.objects, vec![part.features()[smaller].name().clone(), arc]);
}

/// The radius of the upper circle of [`circle_and_chain`]: where the line along the end of the arc reaches z = 4.
fn upper_radius() -> f64 {
    2.0 * sqrt(2.0) - 2.0
}

/// The edits of a chain of a sketch on Front, its first edit at `first` in the list of the sketch, on the side `side`
/// of the z axis (1 or −1): up from (3, 0) to (3, 1), on along the circle of radius 2 about (1, 1) by 45° to (1 + √2,
/// 1 + √2), and along its tangent there to ([`upper_radius`], 4); tangent at both joints. Edits 6, 7 and 8 from
/// `first` are the line, the arc and the line.
fn chain_edits(first: usize, side: f64) -> Vec<SketchEdit> {
    let half = PI / 8.0;
    let corners = [
        (3.0, 0.0),
        (3.0, 1.0),
        (1.0, 1.0),
        (1.0 + 2.0 * cos(half), 1.0 + 2.0 * sin(half)),
        (1.0 + sqrt(2.0), 1.0 + sqrt(2.0)),
        (upper_radius(), 4.0),
    ];
    let mut edits: Vec<SketchEdit> = corners
        .map(|(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(side * x, y, 0.0),
        })
        .to_vec();
    let at = |k: usize| created(first + k);
    let line = |a: usize, b: usize| SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: at(a),
            end: at(b),
        }),
        construction: false,
    };
    edits.push(line(0, 1));
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Arc(ArcEntity {
            center: at(2),
            start: at(1),
            mid: at(3),
            end: at(4),
        }),
        construction: false,
    });
    edits.push(line(4, 5));
    edits
}

/// A part with circles about the z axis of radius 3 on Top and of [`upper_radius`] 4 above it, and a sketch on Front of
/// the edits `edits`; the references to the regions of the circles, the index of the sketch on Front and the names its
/// edits created.
fn circle_and_chain(edits: &[SketchEdit]) -> (Part, Vec<Reference>, usize, Vec<Vec<Name>>) {
    let mut part = Part::new(Arc::new(Collect::default()));
    let (bottom, _) = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 0.0, 3.0));
    let above = above_top(&mut part, 4.0);
    let (top, _) = sketch_on(&mut part, above, &circle(0.0, 0.0, upper_radius()));
    let (guide, names) = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Front), edits);
    let regions = vec![region_reference(&part, bottom, 0), region_reference(&part, top, 0)];
    (part, regions, guide, names)
}

/// The volume ∫ area(x, ρ) dz of the solid along the chain of [`chain_edits`] whose horizontal section at the point
/// (x, z) of the chain has the area `area` of x and of ρ, the radius of the loft without guides there: the guide and
/// the loft both run in proportion to the arc length s of the chain, so ρ = 3 + (b − 3) s / S over its length S, and
/// dz / ds is 1 on the line up, cos φ on the arc (x = 1 + 2 cos φ, z = 1 + 2 sin φ, s = 1 + 2 φ) and 1 / √2 on the last
/// line. By Simpson's rule per piece.
fn along_chain(area: impl Fn(f64, f64) -> f64) -> f64 {
    let (a, b) = (1.0 + sqrt(2.0), upper_radius());
    let (s1, s2) = (1.0, 1.0 + PI / 2.0);
    let total = s2 + (4.0 - a) * sqrt(2.0);
    let rho = |s: f64| 3.0 + (b - 3.0) * s / total;
    let piece = |from: f64, to: f64, integrand: &dyn Fn(f64) -> f64| {
        let n = 2000;
        let h = (to - from) / n as f64;
        (0..=n)
            .map(|k| {
                let weight = if k == 0 || k == n {
                    1.0
                } else if k % 2 == 1 {
                    4.0
                } else {
                    2.0
                };
                weight * integrand(from + h * k as f64)
            })
            .sum::<f64>()
            * h
            / 3.0
    };
    piece(0.0, s1, &|s| area(3.0, rho(s)))
        + piece(s1, s2, &|s| {
            let phi = (s - s1) / 2.0;
            area(1.0 + 2.0 * cos(phi), rho(s)) * cos(phi)
        })
        + piece(s2, total, &|s| area(a - (s - s2) / sqrt(2.0), rho(s)) / sqrt(2.0))
}

/// The volume of the solid of revolution of the chain of [`chain_edits`] about the z axis: π ∫ x² dz over its line up,
/// 9; over its arc, x = 1 + 2 cos θ and z = 1 + 2 sin θ for θ in [0, π/4], π + 2 + 13√2/3; over its last line, where
/// x falls by as much as z rises, (a³ − b³)/3 from a = 1 + √2 down to b = [`upper_radius`].
fn chain_volume() -> f64 {
    let (a, b) = (1.0 + sqrt(2.0), upper_radius());
    PI * (9.0 + PI + 2.0 + 13.0 * sqrt(2.0) / 3.0 + (a * a * a - b * b * b) / 3.0)
}

/// The volume of the loft along the chain of [`chain_edits`] and its mirror image: the circle stretched along the chord
/// between them, an ellipse with the half axes x and ρ at every height.
fn two_chains_volume() -> f64 {
    along_chain(|x, rho| PI * x * rho)
}

#[test]
fn lines_and_an_arc_tangent_to_each_other_are_one_guide() {
    // The chain is a meridian: as in CADFS, the loft of the two circles along it is the solid of its
    // revolution.
    let (mut part, regions, guide, names) = circle_and_chain(&chain_edits(0, 1.0));
    let guides = [8, 6, 7].map(|k| reference(&part, guide, &names[k][0])).to_vec();
    let at = guided_loft(&mut part, regions, guides).expect("the loft regenerates");
    assert_close(volumes(&part, at)[0], chain_volume());
}

#[test]
fn two_chains_of_one_sketch_are_two_guides() {
    // The chain and its mirror image across the z axis, chosen in any order, as a user picks the curves of two guides
    // drawn in one sketch: two guides opposite each other, which stretch the circles between them, as in CADFS
    // .
    let mut edits = chain_edits(0, 1.0);
    edits.extend(chain_edits(9, -1.0));
    let (mut part, regions, guide, names) = circle_and_chain(&edits);
    let guides = [16, 7, 15, 6, 17, 8]
        .map(|k| reference(&part, guide, &names[k][0]))
        .to_vec();
    let at = guided_loft(&mut part, regions, guides).expect("the loft regenerates");
    assert_close(volumes(&part, at)[0], two_chains_volume());
    assert!(
        connectors_of(&part, at).connectors.is_empty(),
        "the guides hold the side edges"
    );
}

#[test]
fn edges_of_a_body_that_meet_at_vertices_are_one_guide() {
    // The region between the z axis and the chain, extruded from Front: the edges of its start cap along the chain,
    // joined at their vertices, guide the loft as the entities of the sketch do.
    let mut edits = chain_edits(0, 1.0);
    for (x, y) in [(0.0, 0.0), (0.0, 4.0)] {
        edits.push(SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        });
    }
    for (a, b) in [(9, 0), (5, 10), (10, 9)] {
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(a),
                end: created(b),
            }),
            construction: false,
        });
    }
    let (mut part, regions, profile, _) = circle_and_chain(&edits);
    let name = part.new_feature_name(Token::Extrude);
    let block = part.insert(extrude(name, vec![region_reference(&part, profile, 0)], 2.0));
    part.regenerate(block).expect("the block regenerates");
    let state = part.state_after(block).expect("computed");
    let world = state.world();
    let on_chain = |p: Vec3| p.y.abs() < 1e-9 && p.x > 0.5;
    let edges: Vec<Name> = world
        .edges()
        .iter()
        .filter(|&(id, _)| {
            let e = world.edge(id);
            on_chain(e.curve().eval(e.t0())) && on_chain(e.curve().eval(e.t1())) && on_chain(e.middle())
        })
        .map(|(_, e)| e.name().expect("named").clone())
        .collect();
    assert_eq!(edges.len(), 3, "the line, the arc and the line");
    let guides = edges.iter().map(|e| reference(&part, block, e)).collect();
    let at = guided_loft(&mut part, regions, guides).expect("the loft regenerates");
    let volumes = volumes(&part, at);
    assert!(
        volumes
            .iter()
            .any(|&v| (v - chain_volume()).abs() <= 1e-8 * chain_volume()),
        "the loft among {volumes:?}"
    );
}

#[test]
fn a_guide_with_a_corner_names_the_two_curves_that_meet_there() {
    // Up from (3, 0) to (3, 2), then straight to the upper circle: a corner at (3, 2), joint 1 of the chain.
    let edits = vec![
        SketchEdit::AddPoint {
            position: Vec3::new(3.0, 0.0, 0.0),
        },
        SketchEdit::AddPoint {
            position: Vec3::new(3.0, 2.0, 0.0),
        },
        SketchEdit::AddPoint {
            position: Vec3::new(upper_radius(), 4.0, 0.0),
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(0),
                end: created(1),
            }),
            construction: false,
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(1),
                end: created(2),
            }),
            construction: false,
        },
    ];
    let (mut part, regions, guide, names) = circle_and_chain(&edits);
    let (low, high) = (names[3][0].clone(), names[4][0].clone());
    let guides = vec![reference(&part, guide, &high), reference(&part, guide, &low)];
    let error = guided_loft(&mut part, regions, guides).expect_err("a corner");
    let FeatureError::Operation(failure) = error else {
        panic!("the loft fails: {error:?}");
    };
    assert_eq!(
        failure.error,
        OperationError::Loft(Box::new(LoftError::GuideCorner { guide: 0, joint: 1 }))
    );
    assert_eq!(failure.objects, vec![low, high]);
    let at = failure.position.expect("a corner has its place");
    assert!(
        at.dist(Vec3::new(3.0, 0.0, 2.0)) < 1e-9,
        "at the corner (3, 2) of Front: {at:?}"
    );
}

#[test]
fn three_curves_of_guides_at_one_point_form_no_chain() {
    let mut edits = chain_edits(0, 1.0);
    edits.push(SketchEdit::AddPoint {
        position: Vec3::new(5.0, 2.0, 0.0),
    });
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(1),
            end: created(9),
        }),
        construction: false,
    });
    let (mut part, regions, guide, names) = circle_and_chain(&edits);
    let branch = [6, 7, 10].map(|k| names[k][0].clone());
    let guides = [6, 7, 8, 10].map(|k| reference(&part, guide, &names[k][0])).to_vec();
    let error = guided_loft(&mut part, regions, guides).expect_err("a branch");
    let FeatureError::Parameter(ParameterError::GuidesBranch(mut at)) = error else {
        panic!("the guides branch: {error:?}");
    };
    at.sort();
    let mut expected = branch.to_vec();
    expected.sort();
    assert_eq!(at, expected);
}

/// Inserts the loft of `regions` beginning or ending in `points` as a new body and regenerates from it; its index or
/// the failure.
fn loft_to(
    part: &mut Part,
    regions: Vec<Reference>,
    guides: Vec<Reference>,
    points: LoftPoints,
) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(Token::Loft);
    let result = ProfileResult::Solid(ToolOperation::NewBody);
    let at = part.insert(Feature::Loft(LoftFeature::new(
        name,
        regions,
        None,
        Vec::new(),
        guides,
        points,
        result,
    )));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// A part with the square [0, 4]² on Top and a sketch 10 above it with one point at (2, 2); the index of the square,
/// and a reference to the point.
fn square_below_a_point() -> (Part, usize, Reference) {
    let mut part = Part::new(Arc::new(Collect::default()));
    let (bottom, _) = square_at(&mut part, 0.0, 4.0, 0.0);
    let above = above_top(&mut part, 10.0);
    let (top, names) = sketch_on(
        &mut part,
        above,
        &[SketchEdit::AddPoint {
            position: Vec3::new(2.0, 2.0, 0.0),
        }],
    );
    let point = reference(&part, top, &names[0][0]);
    (part, bottom, point)
}

#[test]
fn a_square_lofted_to_a_point_of_a_sketch_is_a_pyramid_with_one_cap() {
    let (mut part, bottom, point) = square_below_a_point();
    let points = LoftPoints {
        first: None,
        last: Some(PointChoice::On(point)),
    };
    let regions = vec![region_reference(&part, bottom, 0)];
    let at = loft_to(&mut part, regions, Vec::new(), points).expect("the loft regenerates");
    assert_close(volumes(&part, at)[0], 16.0 * 10.0 / 3.0);
    assert_eq!(
        faces_with_role(&part, at, Token::Start).len(),
        1,
        "the cap of the square"
    );
    assert!(faces_with_role(&part, at, Token::End).is_empty(), "no cap at the point");
    assert_eq!(faces_with_role(&part, at, Token::Side).len(), 4, "a triangle per line");
    let feature = &part.features()[at];
    let Feature::Loft(loft) = feature else {
        panic!("a loft");
    };
    assert_eq!(loft.references().len(), 2, "the region and the point");
}

#[test]
fn a_loft_begins_in_the_origin_below_a_square() {
    let mut part = Part::new(Arc::new(Collect::default()));
    let (top, _) = square_at(&mut part, -2.0, 4.0, 6.0);
    let points = LoftPoints {
        first: Some(PointChoice::Origin),
        last: None,
    };
    let regions = vec![region_reference(&part, top, 0)];
    let at = loft_to(&mut part, regions, Vec::new(), points).expect("the loft regenerates");
    assert_close(volumes(&part, at)[0], 16.0 * 6.0 / 3.0);
    assert!(
        faces_with_role(&part, at, Token::Start).is_empty(),
        "no cap at the origin"
    );
    assert_eq!(faces_with_role(&part, at, Token::End).len(), 1, "the cap of the square");
}

/// The failure of the loft of the square of [`square_below_a_point`] beginning or ending in `points` (`None` there
/// for the point of the sketch above it), along its first line where `guided`.
fn failure_beside(points: impl Fn(Reference) -> LoftPoints, guided: bool) -> FeatureError {
    let (mut part, bottom, point) = square_below_a_point();
    let regions = vec![region_reference(&part, bottom, 0)];
    let guides = if guided {
        let state = part.state_after(bottom).expect("computed");
        let line = state
            .sketch_at(0)
            .sketch
            .entities()
            .next()
            .map(|(_, e)| e.name.clone())
            .expect("a line");
        vec![reference(&part, bottom, &line)]
    } else {
        Vec::new()
    };
    loft_to(&mut part, regions, guides, points(point)).expect_err("the loft fails")
}

#[test]
fn a_point_counts_as_a_section_but_follows_no_guide_and_lies_off_the_plane_beside_it() {
    let alone = failure_beside(|_| LoftPoints::NONE, false);
    assert!(
        matches!(alone, FeatureError::Parameter(ParameterError::TooFewSections)),
        "{alone:?}"
    );
    let above = |point| LoftPoints {
        first: None,
        last: Some(PointChoice::On(point)),
    };
    let guided = failure_beside(above, true);
    assert!(
        matches!(guided, FeatureError::Parameter(ParameterError::PointWithGuides)),
        "{guided:?}"
    );
    // The origin lies in the plane of the square.
    let flat = failure_beside(
        |_| LoftPoints {
            first: None,
            last: Some(PointChoice::Origin),
        },
        false,
    );
    assert!(
        matches!(
            &flat,
            FeatureError::Operation(failure)
                if failure.error == OperationError::Loft(Box::new(LoftError::PointTooNear(SweepEnd::End)))
        ),
        "{flat:?}"
    );
}

#[test]
fn open_chains_of_spatial_sketches_loft_over_the_planes_read_from_them() {
    // Two parallel lines of length 4 at heights 0 and 10 above the frame of their 3D sketches, 3 apart along x: the
    // loft is the parallelogram between them.
    let mut part = Part::new(Arc::new(Collect::default()));
    let mut lines = Vec::new();
    for (x, z) in [(0.0, 0.0), (3.0, 10.0)] {
        let mut edits: Vec<pm_sketch::SketchEdit> = [0.0, 4.0]
            .map(|y| pm_sketch::SketchEdit::AddPoint {
                position: Vec3::new(x, y, z),
            })
            .to_vec();
        edits.push(pm_sketch::SketchEdit::AddEntity {
            geometry: pm_sketch::EntityGeometry::Line(pm_sketch::LineEntity {
                start: crate::tests::created(0),
                end: crate::tests::created(1),
            }),
            construction: false,
        });
        let name = part.new_feature_name(Token::SpatialSketch);
        let world = pm_geometry::Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("the axes of the world");
        let (sketch, names) = pm_sketch::Sketch::new_spatial(name.clone(), world)
            .edit(&edits)
            .expect("the sketch solves");
        let at = part.insert(Feature::Sketch(SketchFeature::spatial(name, sketch)));
        part.regenerate(at).expect("the 3D sketch regenerates");
        lines.push((at, names[2][0].clone()));
    }
    let profile = lines.iter().map(|(at, line)| reference(&part, *at, line)).collect();
    let at = loft_as(&mut part, profile, None, ProfileResult::Surface).expect("the loft regenerates");
    let state = part.state_after(at).expect("computed");
    let area = state.world().body(state.bodies()[0]).area(1e-9).expect("converges");
    assert_close(area, 4.0 * pm_numerics::sqrt(3.0 * 3.0 + 10.0 * 10.0));
}
