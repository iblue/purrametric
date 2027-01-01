//! Tests of the regions of a spatial sketch: which curves bound them, their side, their names and what bounds none.

use std::f64::consts::PI;
use std::time::Instant;

use pm_geometry::Frame;
use pm_naming::{Bound, Name, RegionSide};
use pm_numerics::{LINEAR_RESOLUTION, Transform, Vec3, cos, sin};

use crate::entity::{ArcEntity, EntityGeometry, LineEntity};
use crate::error::SketchError;
use crate::flat::{RegionGap, SketchRegions};
use crate::id::{EntityId, SketchPointId};
use crate::regions::Region;
use crate::sketch::{Sketch, SketchSpace};
use crate::test_support::{arc, empty, entity, ground, line, sketch_name};

fn spatial() -> Sketch {
    Sketch::new_spatial(sketch_name(), ground())
}

fn at(s: &mut Sketch, p: Vec3) -> SketchPointId {
    let id = crate::test_support::point(s, 0.0, 0.0);
    s.set_position(id, p);
    id
}

/// A closed chain of lines through `corners`, each from its corner to the next.
fn polygon(s: &mut Sketch, corners: &[Vec3]) -> Vec<EntityId> {
    let points: Vec<SketchPointId> = corners.iter().map(|&p| at(s, p)).collect();
    (0..points.len())
        .map(|i| line(s, points[i], points[(i + 1) % points.len()]))
        .collect()
}

/// The corners of a square of the half side `h` about `c` in a plane across z, counterclockwise.
fn square(c: Vec3, h: f64) -> [Vec3; 4] {
    [(-h, -h), (h, -h), (h, h), (-h, h)].map(|(x, y)| c + Vec3::new(x, y, 0.0))
}

fn found(s: &Sketch) -> SketchRegions {
    s.regions_with_gaps()
        .expect("a spatial sketch tells its failures as gaps")
}

fn only(s: &Sketch) -> Region {
    let SketchRegions { regions, gaps } = found(s);
    assert_eq!(gaps, []);
    let [region] = regions.as_slice() else {
        panic!("one region, got {regions:#?}");
    };
    region.clone()
}

fn name(s: &Sketch, e: EntityId) -> Name {
    s.entity(e).name.clone()
}

/// The area of the region by its triangles.
fn area(r: &Region) -> f64 {
    let (points, triangles) = r.mesh(1e-3, 0.05);
    triangles
        .chunks(3)
        .map(|t| {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| points[i as usize]);
            (b - a).cross(c - a).z / 2.0
        })
        .sum()
}

#[test]
fn a_flat_contour_in_any_plane_bounds_the_region_of_the_planar_sketch() {
    let corners = square(Vec3::new(3.0, 1.0, 0.0), 2.0);
    let mut planar = empty();
    let points = corners.map(|p| crate::test_support::point(&mut planar, p.x, p.y));
    let of_plane = [0, 1, 2].map(|i| line(&mut planar, points[i], points[i + 1]));
    let last = line(&mut planar, points[3], points[0]);
    assert_eq!(of_plane.len(), 3);
    let general = planar.regions().expect("regions").remove(0);
    assert_eq!(planar.entity(last).name, general.bounds[3].entity);
    for motion in [
        Transform::IDENTITY,
        Transform::from_translation(Vec3::new(1.0, -2.0, 7.0)),
        Transform::from_rotation_about(Vec3::X, Vec3::new(0.6, 0.8, 0.0), 1.1),
        Transform::from_rotation_about(Vec3::Y, Vec3::X, PI / 2.0),
        Transform::from_rotation_about(Vec3::Z, Vec3::Y, PI),
    ] {
        let mut s = spatial();
        polygon(&mut s, &corners.map(|p| motion.apply_point(p)));
        let region = only(&s);
        assert_eq!(region.name, general.name, "the names are those of the planar sketch");
        assert_eq!(region.bounds, general.bounds);
        assert!((area(&region) - 16.0).abs() < 1e-9);
        let normal = motion.apply_direction(Vec3::Z);
        assert!(
            region.plane.z().dist(normal) < 1e-9,
            "the side goes along with the contour"
        );
    }
}

#[test]
fn in_the_ground_plane_the_coordinates_are_those_of_the_sketch() {
    let mut s = spatial();
    polygon(&mut s, &square(Vec3::new(5.0, 6.0, 0.0), 1.0));
    let region = only(&s);
    assert_eq!(region.plane, Frame::WORLD);
    assert_eq!(region.bounding_box.min, Vec3::new(4.0, 5.0, 0.0));
}

#[test]
fn a_region_lies_left_of_its_smallest_entity_whatever_way_the_others_run() {
    let [a, b, c, d] = square(Vec3::ZERO, 1.0);
    for (reversed, up) in [
        ([false; 4], 1.0),
        ([true, false, false, false], -1.0),
        ([false, true, true, true], 1.0),
    ] {
        let mut s = spatial();
        let p = [a, b, c, d].map(|p| at(&mut s, p));
        for i in 0..4 {
            let (from, to) = (p[i], p[(i + 1) % 4]);
            if reversed[i] {
                line(&mut s, to, from)
            } else {
                line(&mut s, from, to)
            };
        }
        let region = only(&s);
        assert_eq!(region.plane.z(), Vec3::Z * up);
        assert_eq!(region.bounds[0].side, RegionSide::Left);
        assert!((area(&region) - 4.0).abs() < 1e-12, "counterclockwise from its side");
    }
}

#[test]
fn a_circle_of_arcs_in_a_square_is_its_hole() {
    let mut s = spatial();
    let z = 4.0;
    polygon(&mut s, &square(Vec3::Z * z, 3.0));
    let center = at(&mut s, Vec3::Z * z);
    let [right, top, left, bottom] =
        [0.0, 0.5, 1.0, 1.5].map(|t: f64| at(&mut s, Vec3::new(cos(t * PI), sin(t * PI), z)));
    // Clockwise, so that the disc is seen from below and the ring from above.
    arc(&mut s, center, left, top, right);
    arc(&mut s, center, right, bottom, left);
    let SketchRegions { regions, gaps } = found(&s);
    assert_eq!((regions.len(), gaps.len()), (2, 0));
    let ring = regions
        .iter()
        .find(|r| r.loops.len() == 2)
        .expect("the square with the hole");
    let disc = regions.iter().find(|r| r.loops.len() == 1).expect("the disc");
    assert!((area(ring) - (36.0 - PI)).abs() < 1e-2 && (area(disc) - PI).abs() < 1e-2);
    assert_eq!((ring.nesting, disc.nesting), (0, 1));
    assert_eq!((ring.plane.z(), disc.plane.z()), (Vec3::Z, -Vec3::Z));
    // Both chosen are one profile, seen from the side of the first.
    for (chosen, side) in [([ring, disc], 1.0), ([disc, ring], -1.0)] {
        let chosen = chosen.map(|r| r.name.clone());
        let flat = s.in_plane_of(&regions, &chosen, &[]).expect("one plane");
        assert_eq!((flat.space(), flat.frame().z()), (SketchSpace::Planar, Vec3::Z * side));
        assert_eq!(flat.frame().origin(), Vec3::Z * z);
        let profiles = flat.profiles(&chosen).expect("a profile");
        assert_eq!((profiles.len(), profiles[0].loops.len()), (1, 1), "the hole is filled");
        assert_eq!(profiles[0].loops[0].segments.len(), 4);
    }
}

/// The twelve edges of a box of the sides 2, 3 and 4.
fn wireframe(s: &mut Sketch) -> Vec<EntityId> {
    let corner = |i: usize| Vec3::new(2.0 * (i & 1) as f64, 3.0 * (i >> 1 & 1) as f64, 4.0 * (i >> 2) as f64);
    let points: Vec<SketchPointId> = (0..8).map(|i| at(s, corner(i))).collect();
    let mut lines = Vec::new();
    for i in 0..8 {
        for bit in [1, 2, 4] {
            if i & bit == 0 {
                lines.push(line(s, points[i], points[i | bit]));
            }
        }
    }
    lines
}

#[test]
fn the_wireframe_of_a_box_has_a_region_per_side() {
    let mut s = spatial();
    let lines = wireframe(&mut s);
    let SketchRegions { regions, gaps } = found(&s);
    assert_eq!((regions.len(), gaps.len()), (6, 0));
    let mut areas: Vec<f64> = regions.iter().map(area).collect();
    areas.sort_by(f64::total_cmp);
    for (found, expected) in areas.iter().zip([6.0, 6.0, 8.0, 8.0, 12.0, 12.0]) {
        assert!((found - expected).abs() < 1e-9);
    }
    // Every line bounds the two sides beside it.
    for &l in &lines {
        let name = name(&s, l);
        let beside = regions.iter().filter(|r| r.bounds.iter().any(|b| b.entity == name));
        assert_eq!(beside.count(), 2);
    }
    // Regions of two planes are no profile.
    let chosen = [
        regions[0].name.clone(),
        regions[5].name.clone(),
        regions[1].name.clone(),
    ];
    let refused = s.in_plane_of(&regions, &chosen, &[]);
    assert!(matches!(refused, Err(SketchError::NotInOnePlane(names)) if !names.is_empty()));
}

#[test]
fn curves_that_bound_nothing_take_no_region() {
    let mut s = spatial();
    let sides = polygon(&mut s, &square(Vec3::ZERO, 2.0));
    let alone = only(&s);
    // One that stands on a corner, one that pierces the area, one beside it in its plane.
    let corner = s.entity(sides[0]).geometry.points()[0];
    let up = at(&mut s, Vec3::new(0.0, 0.0, 5.0));
    line(&mut s, corner, up);
    let below = at(&mut s, Vec3::new(0.5, 0.5, -5.0));
    line(&mut s, up, below);
    let (p, q) = (
        at(&mut s, Vec3::new(5.0, 0.0, 0.0)),
        at(&mut s, Vec3::new(6.0, 0.0, 0.0)),
    );
    line(&mut s, p, q);
    let with = only(&s);
    assert_eq!((with.name, with.plane), (alone.name, alone.plane));
}

#[test]
fn a_line_across_a_contour_in_its_plane_divides_it() {
    let mut s = spatial();
    polygon(&mut s, &square(Vec3::Z, 2.0));
    let (p, q) = (
        at(&mut s, Vec3::new(-3.0, 0.5, 1.0)),
        at(&mut s, Vec3::new(3.0, 0.5, 1.0)),
    );
    line(&mut s, p, q);
    let mut areas: Vec<f64> = found(&s).regions.iter().map(area).collect();
    areas.sort_by(f64::total_cmp);
    assert_eq!(areas.len(), 2);
    assert!((areas[0] - 6.0).abs() < 1e-9 && (areas[1] - 10.0).abs() < 1e-9);
}

#[test]
fn an_open_chain_is_not_closed_and_a_bent_quadrilateral_not_flat() {
    let mut s = spatial();
    assert!(found(&s).gaps.is_empty(), "an empty sketch has nothing to tell");
    let [a, b, c, d] = square(Vec3::ZERO, 2.0);
    let p = [a, b, c, d].map(|p| at(&mut s, p));
    let mut lines = vec![
        line(&mut s, p[0], p[1]),
        line(&mut s, p[1], p[2]),
        line(&mut s, p[2], p[3]),
    ];
    assert_eq!(found(&s).gaps, [RegionGap::NotClosed]);
    lines.push(line(&mut s, p[3], p[0]));
    assert!(found(&s).gaps.is_empty());
    // One corner raised by 0.04: 0.01 off the plane halfway.
    s.set_position(p[2], c + Vec3::Z * 0.04);
    let SketchRegions { regions, gaps } = found(&s);
    assert!(regions.is_empty());
    let [RegionGap::NotFlat { entities, deviation }] = gaps.as_slice() else {
        panic!("not flat, got {gaps:?}");
    };
    let names: Vec<Name> = lines.iter().map(|&l| name(&s, l)).collect();
    assert_eq!(entities, &names);
    assert!((deviation - 0.01).abs() < 1e-4, "{deviation}");
    assert_eq!(s.deviation_from_plane(&names), Some(*deviation));
    assert_eq!(s.deviation_from_plane(&names[..2]), None, "two lines lie in a plane");
}

#[test]
fn a_contour_that_is_not_flat_takes_no_region_from_another() {
    let mut s = spatial();
    polygon(&mut s, &square(Vec3::ZERO, 2.0));
    let [a, b, c, d] = square(Vec3::X * 9.0, 2.0);
    polygon(&mut s, &[a, b, c + Vec3::Z, d]);
    let SketchRegions { regions, gaps } = found(&s);
    assert_eq!(regions.len(), 1);
    assert!(matches!(gaps.as_slice(), [RegionGap::NotFlat { .. }]), "{gaps:?}");
}

#[test]
fn the_order_of_the_curves_decides_nothing_at_the_tolerance() {
    // Three squares in one another, each in one plane with the next, the first and the last too far apart.
    let orders = [[0, 1, 2], [0, 2, 1], [1, 0, 2], [1, 2, 0], [2, 0, 1], [2, 1, 0]];
    let heights = |step: f64| [0.0, step, 2.0 * step];
    let regions_of = |step: f64, order: [usize; 3]| {
        let mut s = spatial();
        for k in order {
            polygon(&mut s, &square(Vec3::Z * heights(step)[k], 3.0 - k as f64));
        }
        found(&s)
    };
    let mut seen = [false; 3];
    for tenths in 1..60 {
        let step = f64::from(tenths) * LINEAR_RESOLUTION / 10.0;
        let first = regions_of(step, orders[0]);
        for order in orders {
            let other = regions_of(step, order);
            assert_eq!(other.regions.len(), first.regions.len(), "step {step}, order {order:?}");
            assert_eq!(other.gaps.len(), first.gaps.len(), "step {step}, order {order:?}");
            let holes = |r: &SketchRegions| r.regions.iter().filter(|r| r.loops.len() > 1).count();
            assert_eq!(holes(&other), holes(&first), "step {step}, order {order:?}");
        }
        let holes = first.regions.iter().filter(|r| r.loops.len() > 1).count();
        match (first.regions.len(), holes, first.gaps.as_slice()) {
            // All in one plane: two rings and the innermost square.
            (3, 2, []) => seen[0] = true,
            // Related, but in no plane together: none has a region, with the distance.
            (0, 0, [RegionGap::NotFlat { entities, deviation }]) => {
                assert_eq!(entities.len(), 12);
                assert!(*deviation > 0.0 && *deviation < 10.0 * LINEAR_RESOLUTION);
                seen[1] = true;
            }
            // Two of them neither surely in one plane nor surely apart: these two have none, the third keeps its own.
            (1, 0, [RegionGap::NotFlat { entities, .. }]) => assert_eq!(entities.len(), 8),
            // Three planes: every square a region of its own.
            (3, 0, []) => seen[2] = true,
            other => panic!("step {step}: {other:?}"),
        }
    }
    assert_eq!(seen, [true; 3], "the steps pass all three cases");
}

#[test]
fn turning_a_contour_through_the_vertical_keeps_its_name_and_its_side() {
    let mut before: Option<Region> = None;
    for degrees in (60..=120).step_by(3) {
        let turn = Transform::from_rotation(Vec3::X, f64::from(degrees) * PI / 180.0);
        let mut s = spatial();
        polygon(
            &mut s,
            &square(Vec3::new(4.0, 5.0, 0.0), 2.0).map(|p| turn.apply_point(p)),
        );
        let region = only(&s);
        if let Some(before) = before {
            assert_eq!(region.name, before.name);
            assert!(region.plane.z().dot(before.plane.z()) > 0.99, "at {degrees} degrees");
        }
        before = Some(region);
    }
}

#[test]
fn an_entity_with_the_region_on_both_sides_does_not_decide() {
    // A line across an hourglass: both triangles beside it, one on each side; seen from above each lies left of
    // another entity.
    let mut s = spatial();
    let p = [(-2.0, 0.0), (2.0, 0.0), (1.0, 2.0), (-1.0, -2.0)].map(|(x, y)| at(&mut s, Vec3::new(x, y, 0.0)));
    let middle = line(&mut s, p[0], p[1]);
    line(&mut s, p[1], p[2]);
    line(&mut s, p[2], p[0]);
    line(&mut s, p[1], p[3]);
    line(&mut s, p[3], p[0]);
    let regions = found(&s).regions;
    assert_eq!(regions.len(), 2);
    // The middle line bounds each on one side only, so that each lies left of it, seen from its own side.
    for r in &regions {
        let left = Bound {
            entity: name(&s, middle),
            side: RegionSide::Left,
        };
        assert!(r.bounds.contains(&left));
    }
    assert_eq!(regions[0].plane.z(), -regions[1].plane.z());
    // The two as one profile: neighbours along the line, which goes.
    let chosen = [regions[0].name.clone(), regions[1].name.clone()];
    let flat = s.in_plane_of(&regions, &chosen, &[]).expect("one plane");
    let profiles = flat.profiles(&chosen).expect("a profile");
    assert_eq!((profiles.len(), profiles[0].loops[0].segments.len()), (1, 4));
}

#[test]
fn a_profile_takes_the_entities_of_the_plane_of_its_regions() {
    let mut s = spatial();
    let sides = polygon(&mut s, &square(Vec3::Z, 2.0));
    let (p, q) = (
        at(&mut s, Vec3::new(5.0, 0.0, 1.0)),
        at(&mut s, Vec3::new(7.0, 0.0, 1.0)),
    );
    let beside = line(&mut s, p, q);
    let r = at(&mut s, Vec3::new(5.0, 0.0, 3.0));
    let off = line(&mut s, p, r);
    let region = only(&s);
    let chosen = [region.name.clone()];
    let regions = [region];
    let flat = s.in_plane_of(&regions, &chosen, &[beside]).expect("in the plane");
    let contours = flat.contours(&chosen, &[beside]).expect("contours");
    assert_eq!(contours.len(), 2);
    let refused = s.in_plane_of(&regions, &chosen, &[beside, off]);
    assert_eq!(refused.err(), Some(SketchError::NotInOnePlane(vec![name(&s, off)])));
    let gone = s.in_plane_of(&regions, &[name(&s, sides[0])], &[]);
    assert_eq!(gone.err(), Some(SketchError::Unknown(name(&s, sides[0]))));
}

#[test]
fn a_degenerate_entity_is_told_and_takes_no_region() {
    let mut s = spatial();
    polygon(&mut s, &square(Vec3::ZERO, 2.0));
    let p = at(&mut s, Vec3::Z * 9.0);
    let q = at(&mut s, Vec3::Z * 9.0);
    let bad = entity(&mut s, EntityGeometry::Line(LineEntity { start: p, end: q }));
    let mid = at(&mut s, Vec3::Z * 9.0);
    let round = entity(
        &mut s,
        EntityGeometry::Arc(ArcEntity {
            center: p,
            start: q,
            mid,
            end: q,
        }),
    );
    let SketchRegions { regions, gaps } = found(&s);
    assert_eq!(regions.len(), 1);
    for (gap, e) in gaps.iter().zip([bad, round]) {
        let expected = RegionGap::Failed {
            entities: vec![name(&s, e)],
            error: SketchError::Degenerate(name(&s, e)),
        };
        assert_eq!(gap, &expected);
    }
    assert_eq!(gaps.len(), 2);
}

/// The time of a large lattice, by hand: `cargo test --release -p pm-sketch lattice -- --ignored --nocapture`.
#[test]
#[ignore = "a measurement"]
fn the_time_of_a_lattice_of_lines() {
    for n in [3, 6, 9] {
        let mut s = spatial();
        let p = |i: usize, j: usize, k: usize| Vec3::new(i as f64, j as f64, k as f64) * 10.0;
        let points: Vec<SketchPointId> = (0..n * n * n)
            .map(|c| at(&mut s, p(c / (n * n), c / n % n, c % n)))
            .collect();
        let mut count = 0;
        for c in 0..n * n * n {
            for (step, along) in [(n * n, c / (n * n)), (n, c / n % n), (1, c % n)] {
                if along + 1 < n {
                    line(&mut s, points[c], points[c + step]);
                    count += 1;
                }
            }
        }
        let start = Instant::now();
        let arranged = s.arrangement().expect("an arrangement").edges.len();
        let arrangement = start.elapsed();
        let start = Instant::now();
        let regions = found(&s).regions.len();
        println!(
            "{count} lines, {arranged} edges, {regions} regions: {arrangement:?} arranged, {:?} in all",
            start.elapsed()
        );
    }
}
