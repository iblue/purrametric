//! Tests of regions, their names and profiles.

use std::f64::consts::PI;
use std::sync::Arc;

use pm_geometry::{CubicEnds, Curve, CurveEval, KnotVector, Line, NurbsCurve};
use pm_naming::{Bound, Name, RegionSide, Token};
use pm_numerics::{LINEAR_RESOLUTION, SplitMix64, Vec2, Vec3, asin, cos, sin};

use crate::conic_tests::{conic, points};
use crate::curve::{EntityCurve, NamedCurve};
use crate::edit::SketchEdit;
use crate::entity::{ControlPointSplineEntity, EntityGeometry, InterpolatingSplineEntity};
use crate::error::SketchError;
use crate::graph::{Arrangement, ArrangementEdge, OtherCurve};
use crate::id::SketchObject;
use crate::loops::{EntityPiece, SketchSegment};
use crate::regions::{Region, areas};
use crate::sketch::Sketch;
use crate::test_support::{
    SOLVED, arc, build, circle, circle_edits, created, empty, entity, halved_rectangle, line, line_edits, point,
    position, rectangle,
};

/// The bounds of a region as (entity text, side).
fn bounds(r: &Region) -> Vec<(String, RegionSide)> {
    r.bounds.iter().map(|b| (b.entity.to_text(), b.side)).collect()
}

#[test]
fn a_rectangle_bounds_one_region() {
    let (s, c) = build(&rectangle(0.0, 0.0, 10.0, 5.0));
    let regions = s.regions().expect("regions");
    assert_eq!(regions.len(), 1);
    let r = &regions[0];
    let left: Vec<(String, RegionSide)> = (4..8).map(|e| (c[e][0].to_text(), RegionSide::Left)).collect();
    assert_eq!(bounds(r), left);
    assert_eq!(r.loops.len(), 1);
    assert_eq!(r.loops[0].segments.len(), 4);
    assert_eq!(r.loops[0].corners.len(), 4);
    assert!((r.loops[0].signed_area().expect("converges") - 50.0).abs() < 1e-9);
    assert_eq!(
        r.name.to_text(),
        "Sketch 1 · Region() ‹Sketch 1: Twin, Bounded(Sketch 1 / Line 1 Left, Sketch 1 / Line 2 Left, Sketch 1 / \
         Line 3 Left, Sketch 1 / Line 4 Left)›"
    );
}

#[test]
fn a_point_inside_a_region_is_inside_and_one_in_its_hole_or_on_its_loop_not() {
    // The rectangle 10 × 6 with the hole of radius 2 around (5, 3): the ring and the disc.
    let mut edits = rectangle(0.0, 0.0, 10.0, 6.0);
    edits.extend(circle_edits(12, 5.0, 3.0, 2.0));
    let (s, _) = build(&edits);
    let regions = s.regions().expect("regions");
    let ring = regions.iter().find(|r| r.loops.len() == 2).expect("a ring");
    let disc = regions.iter().find(|r| r.loops.len() == 1).expect("a disc");
    assert_eq!(ring.contains_point(Vec3::new(1.0, 0.5, 0.0)), Some(true));
    assert_eq!(ring.contains_point(Vec3::new(5.0, 3.0, 0.0)), Some(false));
    assert_eq!(ring.contains_point(Vec3::new(20.0, 0.5, 0.0)), Some(false));
    assert_eq!(disc.contains_point(Vec3::new(5.0, 3.0, 0.0)), Some(true));
    // On a loop no ray decides.
    assert_eq!(ring.contains_point(Vec3::new(0.0, 1.0, 0.0)), None);
    // The points inside each region lie inside it; the first one the rays of all regions decide lies in no other.
    for r in &regions {
        assert!(r.interior_points().all(|p| r.contains_point(p) == Some(true)));
        let decided = r
            .interior_points()
            .find_map(|p| {
                regions
                    .iter()
                    .map(|o| o.contains_point(p))
                    .collect::<Option<Vec<bool>>>()
            })
            .expect("a point all rays decide");
        let expected: Vec<bool> = regions.iter().map(|o| o.name == r.name).collect();
        assert_eq!(decided, expected);
    }
}

#[test]
fn a_circle_bounds_a_disc_without_corners() {
    let (s, _) = build(&circle_edits(0, 1.0, 2.0, 3.0));
    let regions = s.regions().expect("regions");
    assert_eq!(regions.len(), 1);
    assert_eq!(
        bounds(&regions[0]),
        vec![("Sketch 1 / Circle 1".to_string(), RegionSide::Left)]
    );
    let lane = &regions[0].loops[0];
    assert_eq!(lane.segments.len(), 1);
    assert!(lane.corners.is_empty());
    assert!((lane.signed_area().expect("converges") - 9.0 * PI).abs() < 1e-9);
}

#[test]
fn a_circle_in_a_rectangle_is_a_hole() {
    let mut edits = rectangle(0.0, 0.0, 10.0, 6.0);
    edits.extend(circle_edits(12, 5.0, 3.0, 2.0));
    let (s, _) = build(&edits);
    let regions = s.regions().expect("regions");
    assert_eq!(regions.len(), 2);
    let ring = regions.iter().find(|r| r.loops.len() == 2).expect("a ring");
    assert!(bounds(ring).contains(&("Sketch 1 / Circle 1".to_string(), RegionSide::Right)));
    assert_eq!(bounds(ring).len(), 5);
    assert!(ring.loops[1].signed_area().expect("converges") < 0.0);
    let disc = regions.iter().find(|r| r.loops.len() == 1).expect("a disc");
    assert_eq!(
        bounds(disc),
        vec![("Sketch 1 / Circle 1".to_string(), RegionSide::Left)]
    );
    let total: f64 = ring.loops.iter().map(|l| l.signed_area().expect("converges")).sum();
    assert!((total - (60.0 - 4.0 * PI)).abs() < 1e-9);
}

#[test]
fn a_line_through_a_circle_gives_two_halves() {
    let mut edits = circle_edits(0, 0.0, 0.0, 2.0);
    edits.extend(line_edits(2, -3.0, 0.5, 3.0, 0.5));
    let (s, _) = build(&edits);
    let regions = s.regions().expect("regions");
    assert_eq!(regions.len(), 2);
    let sides: Vec<Vec<(String, RegionSide)>> = regions.iter().map(bounds).collect();
    let circle = ("Sketch 1 / Circle 1".to_string(), RegionSide::Left);
    // Bounds are sorted by name, and lines come before circles.
    assert!(sides.contains(&vec![
        ("Sketch 1 / Line 1".to_string(), RegionSide::Left),
        circle.clone()
    ]));
    assert!(sides.contains(&vec![("Sketch 1 / Line 1".to_string(), RegionSide::Right), circle]));
    let total: f64 = regions
        .iter()
        .map(|r| r.loops[0].signed_area().expect("converges"))
        .sum();
    assert!((total - 4.0 * PI).abs() < 1e-9);
    assert!(regions.iter().all(|r| r.loops[0].segments.len() == 2));
}

#[test]
fn touching_circles_give_two_discs() {
    let mut edits = circle_edits(0, -1.0, 0.0, 1.0);
    edits.extend(circle_edits(2, 1.0, 0.0, 1.0));
    let (s, _) = build(&edits);
    let regions = s.regions().expect("regions");
    assert_eq!(regions.len(), 2);
    for r in &regions {
        assert_eq!(r.loops.len(), 1);
        assert_eq!(r.bounds.len(), 1);
        assert!((r.loops[0].signed_area().expect("converges") - PI).abs() < 1e-9);
    }
    // A circle inside another touching it: the inner disc and the crescent.
    let mut edits = circle_edits(0, 0.0, 0.0, 2.0);
    edits.extend(circle_edits(2, 1.0, 0.0, 1.0));
    let (s, _) = build(&edits);
    let regions = s.regions().expect("regions");
    assert_eq!(regions.len(), 2);
    let crescent = regions.iter().find(|r| r.bounds.len() == 2).expect("a crescent");
    assert!((crescent.loops[0].signed_area().expect("converges") - 3.0 * PI).abs() < 1e-9);
}

/// The regions of the pentagon (0, 0), (8, 0), (10, 3), (8, 6), (0, 6) with a circle of radius 2 around `center`
/// inside, built without solving: (holed pentagon area, disc area) of the region with two loops and the one with one.
fn pentagon_with_circle(center: (f64, f64)) -> (f64, f64) {
    let mut s = empty();
    let corners = [(0.0, 0.0), (8.0, 0.0), (10.0, 3.0), (8.0, 6.0), (0.0, 6.0)].map(|(x, y)| point(&mut s, x, y));
    for i in 0..corners.len() {
        line(&mut s, corners[i], corners[(i + 1) % corners.len()]);
    }
    let c = point(&mut s, center.0, center.1);
    circle(&mut s, c, 2.0);
    let regions = s.regions().expect("regions");
    assert_eq!(regions.len(), 2, "the holed pentagon and the disc");
    let ring = regions
        .iter()
        .find(|r| r.loops.len() == 2)
        .expect("the pentagon with a hole");
    let disc = regions.iter().find(|r| r.loops.len() == 1).expect("the disc");
    (
        ring.loops.iter().map(|l| l.signed_area().expect("converges")).sum(),
        disc.loops[0].signed_area().expect("converges"),
    )
}

#[test]
fn a_circle_whose_middle_lies_at_the_height_of_a_node_is_a_hole() {
    // The middle of the circle around (5, 3) is (3, 3); the ray from it towards +x meets the corner (10, 3), and the
    // circle has no second edge, so the containment is decided at a further point of the circle. Against a circle
    // whose middle the ray decides at once.
    let (ring, disc) = pentagon_with_circle((5.0, 3.0));
    let (general_ring, general_disc) = pentagon_with_circle((5.0, 2.5));
    assert!((ring - (54.0 - 4.0 * PI)).abs() < 1e-9, "{ring}");
    assert!((ring - general_ring).abs() < 1e-9);
    assert!((disc - general_disc).abs() < 1e-9);
}

#[test]
fn a_line_sticking_out_of_a_rectangle_is_a_bridge() {
    let mut edits = rectangle(0.0, 0.0, 10.0, 5.0);
    edits.extend(line_edits(12, 10.0, 5.0, 14.0, 9.0));
    edits.push(SketchEdit::MergePoints {
        keep: created(2, 0),
        remove: created(12, 0),
    });
    let (s, _) = build(&edits);
    let regions = s.regions().expect("regions");
    assert_eq!(regions.len(), 1);
    assert_eq!(regions[0].bounds.len(), 4);
    // The arrangement keeps the line, an edge from a corner to a node of its own; without the bridges it goes.
    let arrangement = s.arrangement().expect("an arrangement");
    assert_eq!(
        (
            arrangement.curves.len(),
            arrangement.nodes.len(),
            arrangement.edges.len()
        ),
        (5, 5, 5)
    );
    let line = arrangement
        .edges
        .iter()
        .find(|e| arrangement.curves[e.curve].name.to_text().ends_with("Line 5"));
    let line = line.expect("the line is an edge");
    assert!(line.from.is_some() && line.to.is_some() && line.others.is_empty());
    let without = arrangement.without_bridges();
    assert_eq!(without.edges.len(), 4);
    assert!(
        without
            .edges
            .iter()
            .all(|e| !without.curves[e.curve].name.to_text().ends_with("Line 5"))
    );
}

#[test]
fn regions_are_named_by_their_bounds_and_those_with_equal_bounds_ranked_by_their_boxes() {
    use pm_numerics::Box3;
    let (s, c) = build(&rectangle(0.0, 0.0, 10.0, 5.0));
    let bound = |e: usize, side| Bound {
        entity: c[e][0].clone(),
        side,
    };
    let unit = |x: f64| Box3::from_points([Vec3::new(x, 0.0, 0.0), Vec3::new(x + 1.0, 1.0, 0.0)]);
    let names = s.region_names(vec![
        (vec![bound(4, RegionSide::Left)], unit(5.0)),
        (vec![bound(5, RegionSide::Right)], unit(0.0)),
        (vec![bound(4, RegionSide::Left)], unit(0.0)),
    ]);
    // The names of the regions of the plane: the same as the regions themselves get.
    let regions = s.regions().expect("regions");
    let bounds = regions[0].bounds.clone();
    assert_eq!(
        s.region_names(vec![(bounds, regions[0].bounding_box)]),
        vec![regions[0].name.clone()]
    );
    // Equal bounds are twins, told apart by their boxes; other bounds a name of their own.
    assert_eq!(names.len(), 3);
    assert_ne!(names[0], names[2]);
    assert!(names[0].to_text().contains("Line 1 Left") && names[1].to_text().contains("Line 2 Right"));
    let again = s.region_names(vec![
        (vec![bound(4, RegionSide::Left)], unit(0.0)),
        (vec![bound(4, RegionSide::Left)], unit(5.0)),
    ]);
    assert_eq!(
        (&again[0], &again[1]),
        (&names[2], &names[0]),
        "the rank follows the box, not the order"
    );
}

#[test]
fn region_names_survive_a_change_of_dimensions() {
    let (s, c) = halved_rectangle();
    let before: Vec<Name> = s.regions().expect("regions").into_iter().map(|r| r.name).collect();
    assert_eq!(before.len(), 2);
    let wider = s.set_value(&c[15][0], 16.0).expect("solves");
    assert!((position(&wider, &c[1][0]).x - position(&wider, &c[0][0]).x - 16.0).abs() < SOLVED);
    let after: Vec<Name> = wider.regions().expect("regions").into_iter().map(|r| r.name).collect();
    assert_eq!(before, after);
    assert!(matches!(wider.object(&c[15][0]), Ok(SketchObject::Constraint(_))));
}

#[test]
fn neighbouring_regions_merge_into_one_profile() {
    let mut edits = circle_edits(0, 0.0, 0.0, 2.0);
    edits.extend(line_edits(2, -3.0, 0.5, 3.0, 0.5));
    let (s, _) = build(&edits);
    let names: Vec<Name> = s.regions().expect("regions").into_iter().map(|r| r.name).collect();
    let profiles = s.profiles(&names).expect("profiles");
    assert_eq!(profiles.len(), 1);
    assert_eq!(profiles[0].sources, names);
    assert_eq!(profiles[0].loops.len(), 1);
    let lane = &profiles[0].loops[0];
    assert_eq!(lane.segments.len(), 1);
    assert!(lane.corners.is_empty());
    assert!((lane.signed_area().expect("converges") - 4.0 * PI).abs() < 1e-9);
    let one = s.profiles(&names[..1]).expect("profiles");
    assert_eq!(one[0].loops[0].segments.len(), 2);
    let other = Name::numbered(None, pm_naming::Token::Extrude, 1);
    assert_eq!(
        s.profiles(std::slice::from_ref(&other)).err(),
        Some(SketchError::Unknown(other))
    );
}

#[test]
fn a_halved_rectangle_is_one_profile_with_four_corners() {
    let (s, _) = halved_rectangle();
    let names: Vec<Name> = s.regions().expect("regions").into_iter().map(|r| r.name).collect();
    let profiles = s.profiles(&names).expect("profiles");
    assert_eq!(profiles.len(), 1);
    let lane = &profiles[0].loops[0];
    assert_eq!(lane.segments.len(), 4);
    assert_eq!(lane.corners[0], Vec3::ZERO);
    assert!((lane.signed_area().expect("converges") - 60.0).abs() < 1e-9);
}

#[test]
fn a_ring_with_its_disc_is_one_profile_without_a_hole() {
    let mut edits = rectangle(0.0, 0.0, 10.0, 6.0);
    edits.extend(circle_edits(12, 5.0, 3.0, 2.0));
    let (s, _) = build(&edits);
    let regions = s.regions().expect("regions");
    let names: Vec<Name> = regions.iter().map(|r| r.name.clone()).collect();
    let both = s.profiles(&names).expect("profiles");
    assert_eq!(both.len(), 1);
    assert_eq!(both[0].loops.len(), 1);
    let ring = regions.iter().find(|r| r.loops.len() == 2).expect("a ring");
    let alone = s.profiles(std::slice::from_ref(&ring.name)).expect("profiles");
    assert_eq!(alone[0].loops.len(), 2);
}

#[test]
fn trimming_the_overhangs_of_a_line_keeps_the_halves() {
    let mut edits = rectangle(0.0, 0.0, 10.0, 5.0);
    edits.extend(line_edits(12, 5.0, -2.0, 5.0, 7.0));
    let (s, c) = build(&edits);
    // The overhanging ends are bridges: the line halves the rectangle before and after trimming them.
    assert_eq!(s.regions().expect("regions").len(), 2);
    let trimmed = s.trim(&c[14][0], Vec3::new(5.0, -1.5, 0.0)).expect("trims");
    let trimmed = trimmed.trim(
        &trimmed.entities().last().expect("the piece").1.name.clone(),
        Vec3::new(5.0, 6.5, 0.0),
    );
    let regions = trimmed.expect("trims").regions().expect("regions");
    assert_eq!(regions.len(), 2);
    assert!(
        regions
            .iter()
            .all(|r| (r.loops[0].signed_area().expect("converges") - 25.0).abs() < 1e-6)
    );
}

/// The chord of the sampling for the meshes of the tests, in mm: coarse enough for few points.
const MESH_CHORD: f64 = 0.01;

/// The angle of the sampling for the meshes of the tests, in rad: coarse enough for few points.
const MESH_ANGLE: f64 = 0.2;

#[test]
fn the_polygon_of_a_rectangle_is_its_corners() {
    let (s, _) = build(&rectangle(0.0, 0.0, 10.0, 5.0));
    let regions = s.regions().expect("regions");
    let lp = &regions[0].loops[0];
    let polygon = lp.polygon(MESH_CHORD, MESH_ANGLE);
    let corners: Vec<Vec2> = lp.corners.iter().map(|c| Vec2::new(c.x, c.y)).collect();
    assert_eq!(polygon.points, corners);
    assert!(polygon.splittable.iter().all(|&s| !s));
}

/// The area of a mesh of a region: the sum of its triangles, counterclockwise.
fn mesh_area(points: &[Vec3], triangles: &[u32]) -> f64 {
    triangles
        .chunks(3)
        .map(|t| {
            let (a, b, c) = (points[t[0] as usize], points[t[1] as usize], points[t[2] as usize]);
            (b - a).cross(c - a).z / 2.0
        })
        .sum()
}

#[test]
fn a_square_region_is_two_triangles_on_its_corners() {
    let (s, _) = build(&rectangle(0.0, 0.0, 10.0, 10.0));
    let regions = s.regions().expect("regions");
    let (points, triangles) = regions[0].mesh(MESH_CHORD, MESH_ANGLE);
    assert_eq!(points.len(), 4);
    assert_eq!(triangles.len(), 6);
    let area = mesh_area(&points, &triangles);
    assert!((area - 100.0).abs() < 1e-9, "area {area}");
}

#[test]
fn a_circle_touching_two_sides_meshes_every_region_although_it_crosses_them_within_the_solve() {
    // The sketch of a bug report after a drag: a circle tangent to a vertical side and a slanted one, across both by
    // the target of the solver, the vertical one touched a hair from its quadrant point. Its regions have cusps
    // there that the sampling must not cut across.
    let mut s = empty();
    let p = [
        (-33.097812198936474, 65.17931582769492),
        (-1.17966095345694e-9, 54.442266691655185),
        (-21.65443978252016, 81.67890807884073),
        (-2.9999999926710608, 89.10852400876159),
        (-2.999999994136397, 3.0),
        (-53.26900556880784, 3.000000000485541),
        (-20.05194536987984, 50.133576093592964),
    ]
    .map(|(x, y)| point(&mut s, x, y));
    arc(&mut s, p[1], p[0], p[2], p[3]);
    line(&mut s, p[3], p[4]);
    line(&mut s, p[4], p[5]);
    line(&mut s, p[5], p[0]);
    circle(&mut s, p[6], 17.05194538654531);
    let regions = s.regions().expect("regions");
    // Above and below the circle, and the disc.
    assert_eq!(regions.len(), 3);
    for region in &regions {
        let (points, triangles) = region.mesh(MESH_CHORD, MESH_ANGLE);
        let area: f64 = region.loops.iter().map(|l| l.signed_area().expect("converges")).sum();
        // The chords cut off at most the chord along the boundary, here shorter than 300.
        let sampled = mesh_area(&points, &triangles);
        assert!((sampled - area).abs() <= MESH_CHORD * 300.0, "{sampled} {area}");
    }
}

#[test]
fn a_circle_region_is_sampled_within_the_chord() {
    let (s, _) = build(&circle_edits(0, 0.0, 0.0, 5.0));
    let regions = s.regions().expect("regions");
    let (points, triangles) = regions[0].mesh(MESH_CHORD, MESH_ANGLE);
    assert!(points.len() > 8);
    assert_eq!(triangles.len(), (points.len() - 2) * 3);
    for p in &points {
        let r = p.length();
        assert!((5.0 - MESH_CHORD..=5.0 + 1e-12).contains(&r), "r {r}");
    }
}

#[test]
fn a_region_lies_in_a_hole_of_the_region_around_it_and_not_beside_it() {
    // A rectangle with a circular hole halved by a line, and a neighbour on the right sharing an edge of it.
    let mut edits = rectangle(0.0, 0.0, 10.0, 6.0);
    edits.extend(circle_edits(12, 5.0, 3.0, 2.0));
    edits.extend(line_edits(14, 2.5, 3.0, 7.5, 3.0));
    edits.extend(line_edits(17, 10.0, 0.0, 14.0, 0.0));
    edits.extend(line_edits(20, 14.0, 0.0, 14.0, 6.0));
    edits.extend(line_edits(23, 14.0, 6.0, 10.0, 6.0));
    let (s, _) = build(&edits);
    let regions = s.regions().expect("regions");
    assert_eq!(regions.len(), 4, "the ring, two halves of the disc, the neighbour");
    let ring = regions.iter().find(|r| r.loops.len() == 2).expect("the ring");
    let (halves, neighbour): (Vec<&Region>, Vec<&Region>) = regions
        .iter()
        .filter(|r| r.loops.len() == 1)
        .partition(|r| r.bounding_box.max.x < 10.0);
    assert_eq!((halves.len(), neighbour.len()), (2, 1));
    assert!(halves.iter().all(|h| h.lies_in_hole_of(ring)));
    assert!(
        !neighbour[0].lies_in_hole_of(ring),
        "beside the ring, sharing an edge of its outer contour"
    );
    for r in &regions {
        assert!(!r.lies_in_hole_of(r), "no region lies in its own hole");
        assert!(!ring.lies_in_hole_of(r), "the ring lies in no hole");
    }
    assert_nesting_counts_holes(&regions);
}

/// Checks that the nesting of every region counts the regions it lies in a hole of, and that it belongs to the profile
/// of the sketch as a whole exactly when that count is even.
fn assert_nesting_counts_holes(regions: &[Region]) {
    for r in regions {
        let around = regions.iter().filter(|o| r.lies_in_hole_of(o)).count();
        assert_eq!(r.nesting, around, "{:?}", r.bounding_box);
        assert_eq!(r.in_sketch_profile(), around % 2 == 0, "{:?}", r.bounding_box);
    }
}

#[test]
fn contours_nested_three_deep_alternate_between_solid_and_hole() {
    // A rectangle around a circle around a smaller circle: the ring of the rectangle is solid, the ring between the
    // circles is its hole, the small disc is solid again.
    let mut edits = rectangle(-20.0, -20.0, 20.0, 20.0);
    edits.extend(circle_edits(12, 0.0, 0.0, 10.0));
    edits.extend(circle_edits(14, 0.0, 0.0, 4.0));
    let (s, _) = build(&edits);
    let regions = s.regions().expect("regions");
    assert_eq!(regions.len(), 3, "the outer ring, the inner ring, the disc");
    let mut by_size: Vec<&Region> = regions.iter().collect();
    by_size.sort_by(|a, b| b.bounding_box.max.x.total_cmp(&a.bounding_box.max.x));
    assert_eq!(by_size.iter().map(|r| r.nesting).collect::<Vec<_>>(), [0, 1, 2]);
    assert_eq!(
        by_size.iter().map(|r| r.in_sketch_profile()).collect::<Vec<_>>(),
        [true, false, true]
    );
    assert_nesting_counts_holes(&regions);
}

#[test]
fn the_regions_of_a_divided_contour_share_its_nesting() {
    // A rectangle halved by a line, beside a circle: two halves and a disc, none inside another.
    let mut edits = rectangle(0.0, 0.0, 10.0, 6.0);
    edits.extend(line_edits(12, 5.0, 0.0, 5.0, 6.0));
    edits.extend(circle_edits(15, 20.0, 3.0, 2.0));
    let (s, _) = build(&edits);
    let regions = s.regions().expect("regions");
    assert_eq!(regions.len(), 3, "two halves, a disc");
    assert!(regions.iter().all(|r| r.nesting == 0 && r.in_sketch_profile()));
    assert_nesting_counts_holes(&regions);
}

#[test]
fn a_half_disc_on_the_outer_contour_lies_in_no_hole_although_no_ray_decides() {
    // A circle about the middle of the top of a rectangle with a hole: the lower half disc lies in the rectangle, its
    // arc on the outer contour of the holed region and its diameter along the top, where every ray towards +x runs
    // along the top. The upper half disc lies outside, the small disc in the hole.
    let mut edits = rectangle(-30.0, 0.0, 30.0, 20.0);
    edits.extend(circle_edits(12, 0.0, 20.0, 5.0));
    edits.extend(circle_edits(14, 0.0, 8.0, 2.0));
    let (s, _) = build(&edits);
    let regions = s.regions().expect("regions");
    assert_eq!(regions.len(), 4, "the holed region, two half discs, the small disc");
    let holed = regions.iter().find(|r| r.loops.len() == 2).expect("the holed region");
    for r in regions.iter().filter(|r| r.loops.len() == 1) {
        let small = r.bounding_box.max.y < 20.0 - 5.0;
        assert_eq!(r.lies_in_hole_of(holed), small, "{:?}", r.bounding_box);
    }
    assert_nesting_counts_holes(&regions);
}

#[test]
fn a_crescent_tapering_to_a_tip_lies_in_the_hole_of_a_large_region() {
    // A circle touching the circle of the hole from inside leaves a crescent whose tip is thinner than any chord
    // relative to the size of the sketch: decided by rays, without sampling.
    let mut edits = rectangle(-1000.0, -1000.0, 1000.0, 1000.0);
    edits.extend(circle_edits(12, 0.0, 0.0, 20.0));
    edits.extend(circle_edits(14, 1.0, 0.0, 19.0));
    let (s, _) = build(&edits);
    let regions = s.regions().expect("regions");
    assert_eq!(regions.len(), 3, "the ring, the crescent, the disc");
    let ring = regions.iter().find(|r| r.loops.len() == 2).expect("the ring");
    let inside: Vec<&Region> = regions.iter().filter(|r| r.loops.len() == 1).collect();
    assert!(inside.iter().all(|r| r.lies_in_hole_of(ring)));
    assert!(inside.iter().all(|r| inside.iter().all(|o| !r.lies_in_hole_of(o))));
    assert_nesting_counts_holes(&regions);
}

#[test]
fn an_arc_on_a_circle_across_its_start_is_one_edge_with_it() {
    // The arc from −90° to 90° on the circle of radius 2 about the origin, drawn first, then the circle, whose range
    // starts at 0°: the overlap of the arc with the circle runs across the end of the range of the circle, so that
    // its parameter on the circle falls from the end of the range back to its start. Both pieces of the circle under
    // the arc, before and after 0°, are one edge with the arc, and the disc is one region bounded by both. The same
    // with the arc 1.5·10⁻⁷ off the circle, as two arcs of a library part drawn on one circle were.
    for offset in [0.0, 1.5e-7] {
        let mut s = empty();
        let centre = point(&mut s, offset, 0.0);
        let start = point(&mut s, offset, -2.0);
        let mid = point(&mut s, 2.0 + offset, 0.0);
        let end = point(&mut s, offset, 2.0);
        arc(&mut s, centre, start, mid, end);
        let origin = point(&mut s, 0.0, 0.0);
        circle(&mut s, origin, 2.0);
        let regions = s.regions().expect("regions");
        assert_eq!(regions.len(), 1, "offset {offset}");
        assert_eq!(
            bounds(&regions[0]),
            vec![
                ("Sketch 1 / Circle 1".to_string(), RegionSide::Left),
                ("Sketch 1 / Arc 1".to_string(), RegionSide::Left)
            ],
            "offset {offset}"
        );
        assert!(
            (regions[0].loops[0].signed_area().expect("converges") - 4.0 * PI).abs() < 1e-5,
            "offset {offset}"
        );
    }
}

#[test]
fn the_intersections_of_two_entities_come_along_the_first() {
    // A circle of radius 2 about the origin, a line across it at y = 1 along +x, a line from the circle outwards, a
    // line apart.
    let mut s = empty();
    let m = point(&mut s, 0.0, 0.0);
    let k = circle(&mut s, m, 2.0);
    let (a, b) = (point(&mut s, -5.0, 1.0), point(&mut s, 5.0, 1.0));
    let across = line(&mut s, a, b);
    let (c, d) = (point(&mut s, 0.0, -2.0), point(&mut s, 0.0, -5.0));
    let ending = line(&mut s, c, d);
    let (e, f) = (point(&mut s, 3.0, 3.0), point(&mut s, 4.0, 4.0));
    let apart = line(&mut s, e, f);
    let root3 = pm_numerics::sqrt(3.0);
    let (west, east) = (Vec3::new(-root3, 1.0, 0.0), Vec3::new(root3, 1.0, 0.0));
    let along_line = s
        .curve_intersections(&s.entity(across).name, &s.entity(k).name)
        .expect("intersects");
    assert_eq!(along_line.len(), 2);
    assert!(along_line[0].position.dist(west) < 1e-9 && along_line[1].position.dist(east) < 1e-9);
    assert!(along_line[0].t < along_line[1].t);
    // Along the circle, counterclockwise from +x: the other order, and the parameters swapped.
    let along_circle = s
        .curve_intersections(&s.entity(k).name, &s.entity(across).name)
        .expect("intersects");
    assert!(along_circle[0].position.dist(east) < 1e-9 && along_circle[1].position.dist(west) < 1e-9);
    assert_eq!(
        (along_circle[0].t, along_circle[0].s),
        (along_line[1].s, along_line[1].t)
    );
    // An end on the other entity is an intersection; entities apart have none.
    let at_end = s
        .curve_intersections(&s.entity(ending).name, &s.entity(k).name)
        .expect("intersects");
    assert_eq!(at_end.len(), 1);
    assert!(at_end[0].position.dist(Vec3::new(0.0, -2.0, 0.0)) < 1e-9);
    assert!(
        s.curve_intersections(&s.entity(apart).name, &s.entity(k).name)
            .expect("intersects")
            .is_empty()
    );
}

#[test]
fn a_short_line_tangent_to_two_touching_arcs_lies_on_both() {
    // From a library part: a concave fillet and a convex one meet where their circles touch (4.8·10⁻⁶ apart), joined
    // by a line of 0.003 tangent to both at its ends. The line bends away from each arc by less than the linear
    // resolution, so it lies on both and passes the node where the arcs touch. Closed by two lines, the S of the arcs
    // bounds one region of area 0.5 with the square; no cycle runs along both sides of the line.
    let mut s = empty();
    let line_start = point(&mut s, 5.592485011152226, -1.0015481268733701);
    let line_end = point(&mut s, 5.592494597985443, -0.9984518731266296);
    line(&mut s, line_start, line_end);
    let top = point(&mut s, 5.092487407854785, -0.5);
    let centre = point(&mut s, 5.092487407854787, -1.0);
    let mid = point(&mut s, 5.44658772092771, -0.6469943792491999);
    arc(&mut s, centre, line_start, mid, top);
    let second_start = point(&mut s, 5.592494597985443, -0.9984518731266299);
    let bottom = point(&mut s, 6.092492201282883, -1.5);
    let centre = point(&mut s, 6.092492201282883, -1.0);
    let mid = point(&mut s, 5.738391888209959, -1.3530056207507999);
    arc(&mut s, centre, second_start, mid, bottom);
    let corner = point(&mut s, 6.092492201282883, -0.5);
    line(&mut s, bottom, corner);
    line(&mut s, corner, top);
    let regions = s.regions().expect("regions");
    assert_eq!(regions.len(), 1);
    let area: f64 = regions[0]
        .loops
        .iter()
        .map(|l| l.signed_area().expect("converges"))
        .sum();
    assert!((area - 0.5).abs() < 1e-4, "area {area}");
    let profiles = s.profiles(&[regions[0].name.clone()]).expect("profiles");
    assert_eq!(profiles.len(), 1);
    assert_eq!(profiles[0].loops.len(), 1);
    assert!((profiles[0].loops[0].signed_area().expect("converges") - 0.5).abs() < 1e-4);
}

/// Two times `count` circles of radius 21.25, the second half `beside` further on, each off by at most `noise`
/// in its place and its radius.
fn nearly_equal_circles(count: usize, beside: f64, noise: f64, seed: u64) -> Sketch {
    let mut random = SplitMix64::new(seed);
    let mut s = empty();
    for x in [0.0, beside] {
        for _ in 0..count {
            let [dx, dy, dr] = [(); 3].map(|()| noise * random.between(-1.0, 1.0));
            let center = point(&mut s, 18.75 + x + dx, dy);
            circle(&mut s, center, 21.25 + dr);
        }
    }
    s
}

#[test]
fn circles_that_meet_at_a_flat_angle_bound_the_same_regions_wherever_they_leave_each_other() {
    // Three circles that are one but for the noise of a solve, and three beside them: each pair leaves each other at a
    // place that is only as sure as the noise over the angle, 1e-4, which comes to the linear resolution and more.
    for noise in [0.0, 1e-10, 1e-9, 1e-8, 1e-7, 1e-6] {
        for seed in 0..100 {
            let case = format!("noise {noise}, seed {seed}");
            let regions = nearly_equal_circles(3, 0.002, noise, seed).regions();
            // What both discs have in common, and a crescent on either side.
            assert_eq!(regions.unwrap_or_else(|e| panic!("{case}: {e:?}")).len(), 3, "{case}");
        }
    }
}

#[test]
fn arcs_that_touch_near_one_point_bound_the_same_regions_whatever_the_noise() {
    // An arc of radius 52.38 that ends at the origin, its mirror image, and the images of both beyond the origin: each
    // pair leaves the other within 1e-4, the last arc touches the ones above it and crosses the one below.
    let (radius, beside) = (52.380518932583, 0.0016147675);
    let arcs = [
        (Vec2::new(beside, radius), 205.1, 57.5),
        (Vec2::new(-beside, radius), -25.1, 122.5),
        (Vec2::new(beside, -radius), 154.9, -57.5),
        (Vec2::new(-beside, -radius), -90.0, 0.0),
    ];
    for noise in [0.0, 1e-10, 1e-9, 1e-8, 1e-7, 1e-6] {
        for seed in 0..100 {
            let mut random = SplitMix64::new(seed);
            let mut s = empty();
            for (center, start, mid) in arcs {
                let on =
                    |degrees: f64| center + Vec2::new(cos(degrees.to_radians()), sin(degrees.to_radians())) * radius;
                let [c, a, m, b] = [center, on(start), on(mid), Vec2::ZERO].map(|p| {
                    let [dx, dy] = [(); 2].map(|()| noise * random.between(-1.0, 1.0));
                    point(&mut s, p.x + dx, p.y + dy)
                });
                arc(&mut s, c, a, m, b);
            }
            let regions = s.regions().map(|r| r.len());
            // A crescent above the origin and one below.
            assert_eq!(regions, Ok(2), "noise {noise}, seed {seed}");
        }
    }
}

#[test]
fn circles_as_far_apart_as_the_resolution_bound_regions_or_fail_with_their_names() {
    // They lie on each other in places and beside each other in others, and a node of two may lie as far off a third
    // as the resolution. What they bound is a matter of the noise; it is told, and nothing aborts.
    for (count, beside) in [(2, 0.0), (3, 0.0), (3, 0.0002)] {
        for seed in 0..200 {
            match nearly_equal_circles(count, beside, 1e-5, seed).regions() {
                Ok(regions) => assert!(!regions.is_empty(), "seed {seed}"),
                Err(SketchError::Crowded(names)) => assert!(!names.is_empty(), "seed {seed}"),
                Err(SketchError::IntersectionFailed { .. }) => {}
                Err(e) => panic!("seed {seed}: {e:?}"),
            }
        }
    }
}

#[test]
fn an_arc_and_its_chord_are_one_edge_below_the_resolution_apart() {
    // An arc of radius 0.5 and the line between its ends bend apart by the sagitta c²/8r for a chord c. At c = 0.005
    // (6.25·10⁻⁶) they lie on each other: one edge, which as a bridge goes, and no region. At c = 0.01 (2.5·10⁻⁵)
    // they bound a lens.
    for (chord, lens) in [(0.005, false), (0.01, true)] {
        let mut s = empty();
        let half = asin(chord / 2.0 / 0.5);
        let start = point(&mut s, 0.5 * cos(-half), 0.5 * sin(-half));
        let end = point(&mut s, 0.5 * cos(half), 0.5 * sin(half));
        let centre = point(&mut s, 0.0, 0.0);
        let mid = point(&mut s, 0.5, 0.0);
        arc(&mut s, centre, start, mid, end);
        line(&mut s, end, start);
        let regions = s.regions().expect("regions");
        assert_eq!(regions.len(), usize::from(lens), "chord {chord}");
    }
}

#[test]
fn a_line_drawn_on_a_side_lies_on_the_edge_it_shares_with_the_side() {
    // The rectangle 10 × 5 and the line from (2, 0) to (5, 0) on its bottom side, which names the edges.
    let mut edits = rectangle(0.0, 0.0, 10.0, 5.0);
    edits.extend(line_edits(12, 2.0, 0.0, 5.0, 0.0));
    let (s, c) = build(&edits);
    let (bottom, on) = (&c[4][0], &c[14][0]);
    let regions = s.regions().expect("regions");
    assert_eq!(regions.len(), 1);
    let region = &regions[0];
    let along: Vec<&SketchSegment> = region.loops[0]
        .segments
        .iter()
        .filter(|seg| seg.entity == *bottom)
        .collect();
    assert_eq!(along.len(), 3, "the bottom side in three pieces");
    for seg in along {
        let entities: Vec<Name> = seg.entities().cloned().collect();
        if (seg.t1 - seg.t0 - 3.0).abs() < 1e-9 {
            assert_eq!(entities, vec![bottom.clone(), on.clone()]);
            // The line's own piece: all of it, from 0 to 3 along it, in the direction of the loop.
            let piece = &seg.others[0];
            assert!(piece.t0.abs() < 1e-9 && (piece.t1 - 3.0).abs() < 1e-9 && !piece.reversed);
            assert_eq!(seg.name(), Name::merged(vec![bottom.clone(), on.clone()]));
        } else {
            assert_eq!(entities, vec![bottom.clone()]);
            assert_eq!(seg.name(), *bottom);
        }
    }
    // The other sides carry no other entity.
    for seg in region.loops[0].segments.iter().filter(|seg| seg.entity != *bottom) {
        assert_eq!(seg.entities().cloned().collect::<Vec<_>>(), vec![seg.entity.clone()]);
    }
}

#[test]
fn two_named_curves_that_coincide_over_a_stretch_bound_it_with_both_names() {
    // The square 10 × 10 of four named lines, counterclockwise, and a named line back along its bottom side from
    // (7, 0) to (2, 0), as two offsets that run along each other over a stretch. The stretch is one edge that records
    // both curves, the line running against the edge; the square is one area with both names among its bounds, each
    // with the side the area lies on: left of the side, right of the line that runs back. Either name may be the
    // smaller one: the curve of the edge is the one with the smaller name, the bounds are the same.
    let s = empty();
    let sketch = s.name().clone();
    let name = |role: Token, k: u32| {
        Name::created(
            sketch.clone(),
            role,
            vec![Name::numbered(Some(sketch.clone()), Token::Line, k)],
        )
    };
    let segment = |name: Name, from: (f64, f64), to: (f64, f64)| {
        let (a, b) = (Vec3::new(from.0, from.1, 0.0), Vec3::new(to.0, to.1, 0.0));
        NamedCurve {
            name,
            curve: EntityCurve {
                curve: Curve::Line(Line::new(a, (b - a).normalized().expect("apart"))),
                t0: 0.0,
                t1: a.dist(b),
                closed: false,
                start: None,
                end: None,
            },
        }
    };
    for (square, back) in [(Token::Front, Token::Back), (Token::Back, Token::Front)] {
        let corners = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)];
        let sides: Vec<Name> = (1..=4).map(|k| name(square, k)).collect();
        let mut curves: Vec<NamedCurve> = (0..4)
            .map(|k| segment(sides[k].clone(), corners[k], corners[(k + 1) % 4]))
            .collect();
        let line = name(back, 9);
        curves.push(segment(line.clone(), (7.0, 0.0), (2.0, 0.0)));
        let arrangement = s.arranged(curves).expect("arranged").without_bridges();
        let shared: Vec<&ArrangementEdge> = arrangement.edges.iter().filter(|e| !e.others.is_empty()).collect();
        assert_eq!(shared.len(), 1, "one edge on both curves");
        let edge = shared[0];
        assert!(
            (edge.t1 - edge.t0 - 5.0).abs() < 1e-9,
            "the stretch from x = 2 to x = 7"
        );
        let (first, other) = if sides[0] < line {
            (&sides[0], &line)
        } else {
            (&line, &sides[0])
        };
        assert_eq!(
            &arrangement.curves[edge.curve].name, first,
            "the curve of the smaller name"
        );
        assert_eq!(edge.others.len(), 1);
        let on_other = edge.others[0];
        assert_eq!(&arrangement.curves[on_other.curve].name, other);
        assert!(!on_other.same, "the line runs against the side");
        // Each curve with the range of the stretch along itself: the side from 2 to 7, the line from 0 to 5.
        let range_of = |name: &Name| if *name == line { (0.0, 5.0) } else { (2.0, 7.0) };
        let near = |(a, b): (f64, f64), (c, d): (f64, f64)| (a - c).abs() < 1e-9 && (b - d).abs() < 1e-9;
        assert!(near((edge.t0, edge.t1), range_of(first)));
        assert!(near((on_other.t0, on_other.t1), range_of(other)));
        let areas = areas(&arrangement).expect("areas");
        assert_eq!(areas.len(), 1, "the square");
        // The segment of the stretch in the loop of the square is a piece of both, whichever is its first: the side
        // run along it, the line against it.
        let stretch = areas[0].loops[0]
            .segments
            .iter()
            .find(|seg| !seg.others.is_empty())
            .expect("the segment of the stretch");
        let mut pieces: Vec<EntityPiece> = stretch.pieces().collect();
        pieces.sort_by(|a, b| a.entity.cmp(&b.entity));
        let mut wanted = vec![
            EntityPiece {
                entity: sides[0].clone(),
                t0: 2.0,
                t1: 7.0,
                reversed: false,
            },
            EntityPiece {
                entity: line.clone(),
                t0: 0.0,
                t1: 5.0,
                reversed: true,
            },
        ];
        wanted.sort_by(|a, b| a.entity.cmp(&b.entity));
        for (got, want) in pieces.iter().zip(&wanted) {
            assert_eq!((&got.entity, got.reversed), (&want.entity, want.reversed));
            assert!(near((got.t0, got.t1), (want.t0, want.t1)), "{got:?}");
        }
        assert_eq!(pieces.len(), 2);
        let mut expected: Vec<Bound> = sides
            .iter()
            .map(|n| Bound {
                entity: n.clone(),
                side: RegionSide::Left,
            })
            .collect();
        expected.push(Bound {
            entity: line.clone(),
            side: RegionSide::Right,
        });
        assert_eq!(areas[0].bounds.len(), expected.len());
        assert!(
            expected.iter().all(|b| areas[0].bounds.contains(b)),
            "{:?}",
            areas[0].bounds
        );
    }
}

#[test]
fn a_segment_lies_on_the_curve_of_a_line_that_covers_it_also_of_construction() {
    // The rectangle 10 × 5 with construction lines under its bottom side, beyond both of its ends, and under a part of
    // it.
    let mut edits = rectangle(0.0, 0.0, 10.0, 5.0);
    for (k, (x0, y0, x1, y1)) in [(-1.0, 0.0, 11.0, 0.0), (2.0, 0.0, 5.0, 0.0), (-1.0, 1.0, 11.0, 1.0)]
        .iter()
        .enumerate()
    {
        let mut more = line_edits(12 + 3 * k, *x0, *y0, *x1, *y1);
        if let Some(SketchEdit::AddEntity { construction, .. }) = more.last_mut() {
            *construction = true;
        }
        edits.extend(more);
    }
    let (s, c) = build(&edits);
    let regions = s.regions().expect("regions");
    let curve = |name: &Name| {
        let Ok(SketchObject::Entity(id)) = s.object(name) else {
            panic!("an entity");
        };
        s.entity_curve(id).expect("a curve").expect("a line has a curve")
    };
    let (bottom, right) = (&c[4][0], &c[5][0]);
    let (over, part, beside) = (&c[14][0], &c[17][0], &c[20][0]);
    let segment_of = |entity: &Name| {
        regions[0].loops[0]
            .segments
            .iter()
            .find(|segment| segment.entity == *entity)
            .expect("a side bounds the region")
    };
    assert!(segment_of(bottom).lies_on(&curve(over)));
    assert!(
        !segment_of(bottom).lies_on(&curve(part)),
        "the line covers only a part of it"
    );
    assert!(!segment_of(bottom).lies_on(&curve(beside)));
    assert!(!segment_of(right).lies_on(&curve(over)));
}

#[test]
fn a_closed_spline_and_its_image_bound_regions_where_both_turn_sharply_on_the_axis() {
    // The spline makes a narrow turn at its last point, over whose height it is mirrored: both cross there and once
    // more beside it. A crossing lost leaves a piece that ends nowhere, and no regions.
    let points = [
        (2957.7689, -1959.0183),
        (3030.2325, -1972.3355),
        (0.0, 0.0),
        (2999.068, -2026.0827),
    ];
    let mut s = empty();
    let mut draw = |image: &dyn Fn(f64) -> f64| {
        let points = points.iter().map(|&(x, y)| point(&mut s, x, image(y))).collect();
        entity(
            &mut s,
            EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
                points,
                ends: CubicEnds::Closed,
                nodes: None,
            }),
        )
    };
    draw(&|y| y);
    draw(&|y| 2.0 * points[3].1 - y);
    let regions = s.regions().expect("every crossing is found");
    // Every meeting is a crossing, where four edges end, so by Euler's formula the connected curves bound one region
    // more than they have crossings.
    let crossings = s.arrangement().expect("arranged").nodes.len();
    let areas: Vec<f64> = regions
        .iter()
        .map(|r| r.loops.iter().map(|l| l.signed_area().expect("converges")).sum())
        .collect();
    assert!(areas.iter().all(|&area| area > 0.0), "{areas:?}");
    assert_eq!((regions.len(), crossings), (3, 2), "{areas:?}");
}

/// The polygon through `corners`, closed, of lines between shared points.
fn polygon(s: &mut Sketch, corners: &[(f64, f64)]) {
    let points: Vec<_> = corners.iter().map(|&(x, y)| point(s, x, y)).collect();
    for (k, &corner) in points.iter().enumerate() {
        line(s, corner, points[(k + 1) % points.len()]);
    }
}

/// A spline of degree 2 from (0, 2) down and back up to (0, 71) whose apex lies `aside` of the line between them, which
/// turns at the height −78/7: its name.
fn fold(s: &mut Sketch, aside: f64) -> Name {
    let points = [(0.0, 2.0), (aside, -44.0), (0.0, 71.0)]
        .map(|(x, y)| point(s, x, y))
        .to_vec();
    let spline = entity(
        s,
        EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
            points,
            degree: 2,
            closed: false,
            knots: None,
        }),
    );
    s.entity(spline).name.clone()
}

#[test]
fn a_spline_that_runs_back_along_itself_within_the_resolution_is_refused_by_its_name() {
    // It lies in a rectangle whose top it ends on, with a line across it or to its start, or across its bottom. Within
    // the resolution of the constraints it has no curve at all.
    let no_curve: fn(Name) -> SketchError = SketchError::Degenerate;
    for (aside, refusal) in [(4e-11, no_curve), (1e-6, no_curve), (2e-5, SketchError::OverlapsItself)] {
        for (bottom, side) in [(-30.0, Some(-10.0)), (-30.0, Some(2.0)), (-10.0, None)] {
            let mut s = empty();
            let name = fold(&mut s, aside);
            polygon(&mut s, &[(-20.0, bottom), (20.0, bottom), (20.0, 71.0), (-20.0, 71.0)]);
            if let Some(height) = side {
                let [from, to] = [-20.0, 20.0].map(|x| point(&mut s, x, height));
                line(&mut s, from, to);
            }
            let regions = s.regions().map(|r| r.len());
            assert_eq!(regions, Err(refusal(name)), "{aside} {bottom} {side:?}");
        }
    }
}

#[test]
fn the_sides_of_a_sharp_turn_bound_the_regions_beside_them_however_close_they_lie() {
    // The sides of the turn lie 1.7 · aside · |t − 2/7| apart, for the smaller one within the linear resolution of each
    // other up to 0.4 mm from it. A point lies in one region at most, and in none beside the sketch.
    let mut random = SplitMix64::new(1);
    for aside in [1e-4, 1e-3] {
        let mut s = empty();
        fold(&mut s, aside);
        polygon(&mut s, &[(-20.0, -30.0), (20.0, -30.0), (20.0, 71.0), (-20.0, 71.0)]);
        let [from, to] = [-20.0, 20.0].map(|x| point(&mut s, x, -10.0));
        line(&mut s, from, to);
        let regions = s.regions().expect("regions");
        let mut sizes: Vec<f64> = regions
            .iter()
            .map(|r| r.loops[0].signed_area().expect("in closed form"))
            .collect();
        sizes.sort_by(f64::total_cmp);
        let expected = [0.0, 800.0, 1620.0, 1620.0];
        assert_eq!(sizes.len(), expected.len(), "{aside}: {sizes:?}");
        assert!(
            sizes
                .iter()
                .zip(expected)
                .all(|(a, b)| (a - b).abs() < 40.0 * aside && *a > 0.0),
            "{sizes:?}"
        );
        for _ in 0..2000 {
            let p = Vec3::new(random.between(-1.0, 1.0) * 1e-4, random.between(-11.5, 3.0), 0.0);
            let holding = regions.iter().filter(|r| r.contains_point(p) == Some(true)).count();
            assert!(holding <= 1, "{aside}: {p:?}");
        }
        for region in &regions {
            for p in region.interior_points().take(20) {
                let holding = regions.iter().filter(|r| r.contains_point(p) == Some(true)).count();
                assert_eq!(holding, 1, "{aside}: {p:?}");
            }
        }
        assert!(
            regions
                .iter()
                .all(|r| r.contains_point(Vec3::new(-0.6, -200.0, 0.0)) == Some(false))
        );
    }
}

#[test]
fn a_spline_a_little_beside_a_line_bounds_every_strip_between_them_or_is_refused_with_both_names() {
    // The rectangle 40 × 20 and a spline between the corners of its top side, 1e-5 to 1e-3 mm off it at each of its
    // points, to either side: they cross at flat angles and touch, and lie on each other in places.
    let deviations = [1e-5, 3e-5, 1e-4, 3e-4, 1e-3];
    let seeds = 0..20;
    for (deviation, seed) in deviations
        .into_iter()
        .flat_map(|d| seeds.clone().map(move |seed| (d, seed)))
    {
        let case = format!("{deviation}, seed {seed}");
        let mut random = SplitMix64::new(seed);
        let mut s = empty();
        let [a, b, c, d] = [(0.0, 0.0), (40.0, 0.0), (40.0, 20.0), (0.0, 20.0)].map(|(x, y)| point(&mut s, x, y));
        let sides = [(a, b), (b, c), (c, d), (d, a)].map(|(from, to)| line(&mut s, from, to));
        let mut points = vec![d];
        points.extend((1..9).map(|k| {
            point(
                &mut s,
                40.0 * f64::from(k) / 9.0,
                20.0 + deviation * random.between(-1.0, 1.0),
            )
        }));
        points.push(c);
        let spline = entity(
            &mut s,
            EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
                points,
                ends: CubicEnds::Open([None, None]),
                nodes: None,
            }),
        );
        match s.regions() {
            Ok(regions) => {
                let areas: Vec<f64> = regions
                    .iter()
                    .map(|r| r.loops.iter().map(|l| l.signed_area().expect("in closed form")).sum())
                    .collect();
                assert!(areas.iter().all(|&area| area > 0.0), "{case}: {areas:?}");
                let whole: f64 = areas.iter().sum();
                assert!((whole - 800.0).abs() < 60.0 * deviation, "{case}: {whole}");
            }
            Err(SketchError::IntersectionFailed { a, b }) => {
                let mut names = [sides[2], spline].map(|e| s.entity_curves(e).expect("a curve")[0].name.clone());
                names.sort();
                let mut found = [a, b];
                found.sort();
                assert_eq!(found, names, "{case}");
                // Over a whole piece within twice the resolution of each other, with as much area on one side as on the
                // other.
                assert!(deviation < 4.0 * LINEAR_RESOLUTION, "{case}");
            }
            Err(e) => panic!("{case}: {e:?}"),
        }
    }
}

#[test]
fn two_conics_that_meet_at_an_end_or_nearly_everywhere_divide_the_plane_as_their_contours_do() {
    // Pairs of conics, each closed by its chord: they touch at a common end, cross 11.5 mm behind it, having parted by
    // 6·10⁻⁴ mm, and once more; one ends on the other at its sharp shoulder, beside a crossing; two that are nearly
    // equal cross in the middle.
    type Place = (f64, f64);
    let full = |start: Place, end: Place, apex: Place, shoulder: Place| {
        let [start, end, apex, shoulder] = [start, end, apex, shoulder].map(|(x, y)| Vec2::new(x, y));
        let middle = (start + end) * 0.5;
        (
            [start, end, apex],
            (shoulder - middle).length() / (apex - middle).length(),
        )
    };
    let by =
        |[start, end, apex]: [Place; 3], fullness: f64| ([start, end, apex].map(|(x, y)| Vec2::new(x, y)), fullness);
    let common = (-1.6431142875408815, -24.670750190360117);
    let pairs = [
        [
            full(
                common,
                (-0.9818675873450361, -11.669618452406812),
                (-31.531246102175242, 48.576346261460436),
                (-19.09627690616679, 21.110256172257625),
            ),
            full(
                (-7.944724676814985, 11.858992543001715),
                common,
                (-14.883914894919094, 7.7785914146082105),
                (-12.998553573811579, 5.1281589363240085),
            ),
        ],
        [
            by(
                [
                    (0.0, 0.0),
                    (0.748131115018844, 45.14747443774559),
                    (-24.16570850894495, 8.588584396401767),
                ],
                0.9909091012809169,
            ),
            full(
                (-16.11929354077403, 11.712773348372002),
                (-23.942619908319514, 8.715722004280774),
                (-24.428562629594403, -38.73647559843131),
                (-20.865613731436948, 0.9234960578904507),
            ),
        ],
        [
            by(
                [
                    (47.76232660690412, 45.347221744802525),
                    (-28.864144071683384, -34.18104870138171),
                    (-24.44932982876703, 22.223092548242384),
                ],
                0.707097162907558,
            ),
            by(
                [
                    (45.94678053043346, 46.690277771617964),
                    (-27.830115796979545, -35.4883774687302),
                    (-25.40531550445986, 21.03629040688319),
                ],
                0.707097162907558,
            ),
        ],
    ];
    let mut random = SplitMix64::new(1);
    for (k, pair) in pairs.iter().enumerate() {
        let mut s = empty();
        // The contours as polygons, to tell on their own whether a place lies inside.
        let contours = pair.map(|([start, end, apex], fullness)| {
            let id = conic(&mut s, start, end, apex, fullness);
            let of_curve = s.entity_curves(id).expect("a curve")[0].curve.clone();
            let ends = points(&s, id);
            line(&mut s, ends.start, ends.end);
            (0..=4000)
                .map(|i| of_curve.curve.eval(f64::from(i) / 4000.0).xy())
                .collect::<Vec<Vec2>>()
        });
        let holds = |contour: &[Vec2], p: Vec2| {
            let crossed = |a: Vec2, b: Vec2| (a.y > p.y) != (b.y > p.y) && (b - a).cross(p - a) * (b.y - a.y) > 0.0;
            let around = contour.iter().zip(contour.iter().cycle().skip(1));
            around.filter(|&(&a, &b)| crossed(a, b)).count() % 2 == 1
        };
        let regions = s.regions().unwrap_or_else(|e| panic!("pair {k}: {e:?}"));
        // Per region in which of the two contours its places lie, the same for all of them.
        let mut lies_in: Vec<Option<[bool; 2]>> = vec![None; regions.len()];
        for _ in 0..3000 {
            let p = Vec2::new(random.between(-30.0, 50.0), random.between(-36.0, 48.0));
            let inside: [bool; 2] = [holds(&contours[0], p), holds(&contours[1], p)];
            let told: Vec<Option<bool>> = regions.iter().map(|r| r.contains_point(p.with_z(0.0))).collect();
            if told.contains(&None) {
                continue;
            }
            let holding: Vec<usize> = (0..regions.len()).filter(|&r| told[r] == Some(true)).collect();
            assert_eq!(
                holding.len(),
                usize::from(inside[0] || inside[1]),
                "pair {k}: {p:?} {holding:?}"
            );
            for r in holding {
                assert_eq!(
                    *lies_in[r].get_or_insert(inside),
                    inside,
                    "pair {k}: region {r} at {p:?}"
                );
            }
        }
        assert!(lies_in.iter().flatten().count() >= 3, "pair {k}: {lies_in:?}");
    }
}

#[test]
fn a_graph_that_is_not_one_drawn_in_the_plane_is_refused_with_the_curves_that_run_along_each_other() {
    // The square 10 × 10 with a diagonal and a curve that leaves the same corner along it, on its upper side, and ends
    // in the corner below it: they cross, but the graph has no node there.
    let s = empty();
    let sketch = s.name().clone();
    let corners = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
    let bezier = |points: &[Vec3]| {
        let degree = points.len() - 1;
        let knots = [vec![0.0; points.len()], vec![1.0; points.len()]].concat();
        let knots = Arc::new(KnotVector::new(degree, knots, false).expect("one span"));
        Curve::Nurbs(Arc::new(
            NurbsCurve::new(knots, points.to_vec(), Vec::new()).expect("regular"),
        ))
    };
    let ends = [(0, 1), (1, 2), (2, 3), (3, 0), (0, 2), (0, 1)];
    let curves: Vec<NamedCurve> = ends
        .iter()
        .enumerate()
        .map(|(k, &(from, to))| {
            let points = match k {
                5 => vec![
                    corners[from],
                    Vec3::new(3.0, 3.0, 0.0),
                    Vec3::new(4.0, 12.0, 0.0),
                    corners[to],
                ],
                _ => vec![corners[from], corners[to]],
            };
            NamedCurve {
                name: Name::numbered(Some(sketch.clone()), Token::Line, k as u32 + 1),
                curve: EntityCurve {
                    curve: bezier(&points),
                    t0: 0.0,
                    t1: 1.0,
                    closed: false,
                    start: None,
                    end: None,
                },
            }
        })
        .collect();
    let graph = |count: usize| Arrangement {
        curves: curves[..count].to_vec(),
        nodes: corners.to_vec(),
        edges: ends[..count]
            .iter()
            .enumerate()
            .map(|(curve, &(from, to))| ArrangementEdge {
                curve,
                t0: 0.0,
                t1: 1.0,
                from: Some(from),
                to: Some(to),
                others: Vec::new(),
            })
            .collect(),
    };
    assert_eq!(
        areas(&graph(5)).map(|areas| areas.len()).ok(),
        Some(2),
        "the halves of the square"
    );
    let refused = areas(&graph(6)).err();
    let (a, b) = (curves[4].name.clone(), curves[5].name.clone());
    assert_eq!(refused, Some(SketchError::IntersectionFailed { a, b }));
}

#[test]
fn the_sizes_of_an_edge_and_a_segment_without_and_with_an_overlap() {
    // The bytes the costs of the types name (64-bit targets). A tripwire for the costs in the doc comments: the layout
    // of a Rust type depends on the toolchain, and a change here asks for those costs to be read again. Without an
    // overlap the lists of other curves and pieces are empty and allocate nothing; with one they hold one entry each.
    assert_eq!(
        (
            size_of::<ArrangementEdge>(),
            size_of::<OtherCurve>(),
            size_of::<SketchSegment>() - size_of::<Curve>(),
            size_of::<EntityPiece>()
        ),
        (80, 32, 56, 32)
    );
}
