//! Tests of the regions of a Surface Sketch: the pieces into which the images of its curves cut its Faces.

use std::collections::BTreeMap;
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_geometric_algorithms::Turns;
use pm_geometry::CurveEval;
use pm_naming::{Name, Reference, RegionSide, Token};
use pm_numerics::{Box2, Transform, Vec2};
use pm_sketch::{ArcEntity, EntityGeometry, LineEntity, SketchEdit, SketchError, SurfacePlace};
use pm_topology::FaceId;

use crate::surface_sketch_tests::{
    CARRIED, HEIGHT, RADIUS, cylinder, line_edits, line_edits_after, middle_of, slot, surface_sketch, teardrop,
};
use crate::tests::{Collect, body_reference, convert, created, extrude_into, face_reference, near, sketch_on};
use crate::tool::ToolOperation;
use crate::{
    BasePlane, EndCondition, ExtrudeExtent, Feature, FeatureError, FeaturesReference, Located, Part, PlaneChoice,
    ProfileResult, RevolveExtent, RevolveFeature, SketchFeature, SurfacePlacement, SurfaceRegion, SurfaceRegions,
    resolve_faces,
};

/// The Faces `faces` of the state after `at` laid flat from `origin`, as a Surface Sketch on them will have them.
fn placement(part: &Part, at: usize, faces: &[Reference], origin: &SurfacePlace) -> SurfacePlacement {
    let input = part.state_after(at).expect("computed").clone();
    SurfacePlacement::new(&input, &resolve_faces(faces, &input).expect("resolved"), origin).expect("lies flat")
}

/// The regions on the Faces of the Surface Sketch at `at`.
fn regions(part: &Part, at: usize) -> SurfaceRegions {
    let state = part.state_after(at).expect("computed");
    let entry = state.sketch(part.features()[at].name()).expect("the sketch");
    assert!(entry.regions.is_empty(), "a Surface Sketch has no regions in a plane");
    entry.regions_on_faces().expect("a Surface Sketch").clone()
}

/// The names of the entities of the boundary of the Surface Sketch at `at`.
fn boundary_names(part: &Part, at: usize) -> Vec<Name> {
    let sketch = crate::tests::solved_sketch(part, at);
    let boundary = sketch.boundary().expect("a Surface Sketch");
    sketch
        .entities()
        .filter(|(_, e)| e.derivation == Some(boundary))
        .map(|(_, e)| e.name.clone())
        .collect()
}

/// The sides on which `entity` bounds `region`.
fn sides_of(region: &SurfaceRegion, entity: &Name) -> Vec<RegionSide> {
    region
        .bounds
        .iter()
        .filter(|b| b.entity == *entity)
        .map(|b| b.side)
        .collect()
}

/// The number of bounds of `region` that are entities of the boundary `boundary`.
fn boundary_bounds(region: &SurfaceRegion, boundary: &[Name]) -> usize {
    region.bounds.iter().filter(|b| boundary.contains(&b.entity)).count()
}

/// The lowest and the highest point of `region` along the axis of the cylinder of [`cylinder`].
fn heights(regions: &SurfaceRegions, region: &SurfaceRegion) -> (f64, f64) {
    let axis = BasePlane::Top.frame(false).z();
    let mut along = region.faces.iter().flat_map(|&(face, _)| {
        let b = regions.world().face(face).bounding_box(&Transform::IDENTITY);
        [b.min.dot(axis), b.max.dot(axis)]
    });
    let first = along.next().expect("a Face");
    along.fold((first, first), |(lo, hi), h| (lo.min(h), hi.max(h)))
}

/// The edits of the closed polygon through `corners` after `first` edits of the same batch: its points (edits `first`
/// to `first` + n − 1) and the lines between them in their order.
fn polygon(first: usize, corners: &[Vec2]) -> Vec<SketchEdit> {
    let n = corners.len();
    let mut edits: Vec<SketchEdit> = corners
        .iter()
        .map(|c| SketchEdit::AddPoint {
            position: c.with_z(0.0),
        })
        .collect();
    edits.extend((0..n).map(|i| SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(first + i),
            end: created(first + (i + 1) % n),
        }),
        construction: false,
    }));
    edits
}

/// The height of the ring of [`a_ring_around_a_band_cuts_it_into_the_bands_on_either_side`] above the middle of the
/// mantle in the flat.
const RING: f64 = 0.5;

#[test]
fn a_ring_around_a_band_cuts_it_into_the_bands_on_either_side() {
    // A line from p to its copy one turn on is a bridge in the flat, and a ring around the mantle.
    let (mut part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let origin = middle_of(&part, at, &mantle, 0);
    let Turns::Beside(r) = placement(&part, at, std::slice::from_ref(&mantle), &origin)
        .flattening()
        .turns()
    else {
        panic!("a cylinder turns by a translation")
    };
    let p = Vec2::new(-1.0, RING);
    let (sketch, names) = surface_sketch(&mut part, vec![mantle], origin, &line_edits(p, r.apply(p))).expect("flat");
    let regions = regions(&part, sketch);
    let boundary = boundary_names(&part, sketch);
    let [a, b] = regions.regions() else {
        panic!("two regions: {:#?}", regions.regions())
    };
    let line = &names[2][0];
    let mut sides = [sides_of(a, line), sides_of(b, line)];
    sides.sort();
    assert_eq!(sides, [vec![RegionSide::Left], vec![RegionSide::Right]]);
    for region in [a, b] {
        assert_eq!(region.faces.len(), 1, "{region:#?}");
        assert_eq!(region.bounds.len(), 2, "the line and one rim: {region:#?}");
        assert_eq!(boundary_bounds(region, &boundary), 1);
    }
    // The ring cuts the mantle at its height: one band below it, one above.
    let mut spans = [heights(&regions, a), heights(&regions, b)];
    spans.sort_by(|x, y| x.0.total_cmp(&y.0));
    let [(low, cut), (split, high)] = spans;
    assert!(near(low, 0.0) && near(high, HEIGHT), "{spans:?}");
    assert!(
        (cut - split).abs() < CARRIED && near((cut - HEIGHT / 2.0).abs(), RING),
        "{spans:?}"
    );
}

#[test]
fn a_circle_in_a_face_is_a_region_and_the_rest_of_the_faces_another() {
    let (part, sketch, names) = crate::surface_sketch_tests::sketch_on_cylinder();
    let regions = regions(&part, sketch);
    let boundary = boundary_names(&part, sketch);
    let circle = &names[1][0];
    let disc = regions
        .regions()
        .iter()
        .find(|r| r.bounds.len() == 1)
        .expect("the disc");
    let rest = regions.regions().iter().find(|r| r.bounds.len() > 1).expect("the rest");
    assert_eq!(regions.regions().len(), 2);
    assert_eq!(sides_of(disc, circle), vec![RegionSide::Left], "inside the circle");
    assert_eq!(sides_of(rest, circle), vec![RegionSide::Right]);
    assert_eq!(boundary_bounds(rest, &boundary), 2, "both rims");
    assert_eq!((disc.faces.len(), rest.faces.len()), (1, 1));
    // Named as in the plane: Region(sketch), told apart by their bounds.
    for region in regions.regions() {
        assert!(
            region.name.to_text().starts_with("Sketch 2 · Region()"),
            "{}",
            region.name.to_text()
        );
    }
    assert_ne!(disc.name, rest.name);
}

#[test]
fn a_curve_with_an_end_inside_the_faces_bounds_nothing() {
    // A cross of two lines inside the mantle, one of them from the lower rim, and a line apart: slits, which leave the
    // mantle one region bounded by its rims.
    let (mut part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let origin = middle_of(&part, at, &mantle, 0);
    let laid = placement(&part, at, std::slice::from_ref(&mantle), &origin);
    let rim = laid
        .boundary()
        .points
        .iter()
        .map(|p| p.position.y)
        .fold(f64::INFINITY, f64::min);
    let mut edits = line_edits(Vec2::new(-1.0, 0.0), Vec2::new(1.0, 0.0));
    edits.extend(line_edits_after(3, Vec2::new(0.0, rim), Vec2::new(0.0, 1.0)));
    edits.extend(line_edits_after(6, Vec2::new(2.0, 1.0), Vec2::new(3.0, 1.5)));
    let (sketch, _) = surface_sketch(&mut part, vec![mantle], origin, &edits).expect("flat");
    let regions = regions(&part, sketch);
    let boundary = boundary_names(&part, sketch);
    let [region] = regions.regions() else {
        panic!("one region: {:#?}", regions.regions())
    };
    assert_eq!(region.bounds.len(), 2, "{region:#?}");
    assert_eq!(boundary_bounds(region, &boundary), 2, "the rims alone");
    assert_eq!(region.faces.len(), 1, "a slit splits no Face");
    // The slits are in the imprint all the same: Edges with the mantle on both sides.
    let face = regions.world().face(region.faces[0].0);
    let slits = face
        .lanes()
        .filter(|lane| lane.partner().is_some_and(|p| p.face().id() == face.id()))
        .count();
    assert_eq!(slits % 2, 0);
    assert!(
        slits >= 2 * 5,
        "five pieces of slits, each with two lanes in the mantle: {slits}"
    );
}

#[test]
fn curves_across_a_join_bound_one_region_on_both_faces() {
    // A rectangle across an Edge of the wall of a slot: inside it a region on two Faces, outside the rest of the wall.
    let (mut part, at, wall) = slot();
    let origin = middle_of(&part, at, &wall[0], 0);
    let corners = [
        Vec2::new(-1.0, -1.0),
        Vec2::new(5.0, -1.0),
        Vec2::new(5.0, 1.0),
        Vec2::new(-1.0, 1.0),
    ];
    let (sketch, names) = surface_sketch(&mut part, wall, origin, &polygon(0, &corners)).expect("flat");
    let regions = regions(&part, sketch);
    let boundary = boundary_names(&part, sketch);
    let lines: Vec<&Name> = names[4..8].iter().map(|n| &n[0]).collect();
    let inside = regions
        .regions()
        .iter()
        .find(|r| r.bounds.len() == 4)
        .expect("inside the rectangle");
    let outside = regions.regions().iter().find(|r| r.bounds.len() != 4).expect("outside");
    assert_eq!(regions.regions().len(), 2);
    for line in &lines {
        assert_eq!(
            sides_of(inside, line),
            vec![RegionSide::Left],
            "counterclockwise around it"
        );
        assert_eq!(sides_of(outside, line), vec![RegionSide::Right]);
    }
    assert_eq!(inside.faces.len(), 2, "on both sides of the join: {inside:#?}");
    let patches: Vec<usize> = inside.faces.iter().map(|&(_, p)| p).collect();
    assert_ne!(patches[0], patches[1]);
    assert_eq!(boundary_bounds(outside, &boundary), 8, "two rims per Face");
    assert_eq!(outside.faces.len(), 4, "the rest of the two Faces and the two others");
}

/// The Edges between two Faces of `wall` in the state after `at`: the joins of the wall.
fn joins(part: &Part, at: usize, wall: &[Reference]) -> Vec<(Reference, [FaceId; 2])> {
    let state = part.state_after(at).expect("computed");
    let faces: Vec<FaceId> = wall
        .iter()
        .map(|w| match state.locate(w.name()) {
            Some(Located::Face(face)) => face,
            found => panic!("a Face of the wall, found {found:?}"),
        })
        .collect();
    state
        .world()
        .edges()
        .iter()
        .filter_map(|(id, _)| {
            let edge = state.world().edge(id);
            let sides: Vec<FaceId> = edge.faces().map(|f| f.id()).collect();
            let [a, b] = sides[..] else { return None };
            (faces.contains(&a) && faces.contains(&b)).then(|| {
                let name = edge.name().expect("named").clone();
                (Reference::new(state, name).expect("the Edge exists"), [a, b])
            })
        })
        .collect()
}

#[test]
fn curves_lying_on_two_joins_cut_the_band_between_them() {
    // The two Edges of the first Face of the wall of a slot, converted: they lie on joins, which they cut. The band
    // falls into that Face and the three others.
    let (mut part, at, wall) = slot();
    let joins = joins(&part, at, &wall);
    assert_eq!(joins.len(), 4, "a band of four Faces");
    let first = {
        let state = part.state_after(at).expect("computed");
        match state.locate(wall[0].name()) {
            Some(Located::Face(face)) => face,
            found => panic!("a Face, found {found:?}"),
        }
    };
    let sources: Vec<Reference> = joins
        .iter()
        .filter(|(_, faces)| faces.contains(&first))
        .map(|(edge, _)| edge.clone())
        .collect();
    assert_eq!(sources.len(), 2);
    let origin = middle_of(&part, at, &wall[0], 0);
    let (sketch, _) = surface_sketch(&mut part, wall, origin, &[convert(sources, false)]).expect("flat");
    let regions = regions(&part, sketch);
    let boundary = boundary_names(&part, sketch);
    let mut sizes: Vec<(usize, usize)> = regions
        .regions()
        .iter()
        .map(|r| (r.faces.len(), boundary_bounds(r, &boundary)))
        .collect();
    sizes.sort();
    assert_eq!(
        sizes,
        [(1, 2), (3, 6)],
        "the Face with its two rims, the others with theirs"
    );
    // The two converted curves bound both, on opposite sides.
    let converted: Vec<&Name> = regions.regions()[0]
        .bounds
        .iter()
        .filter(|b| !boundary.contains(&b.entity))
        .map(|b| &b.entity)
        .collect();
    assert_eq!(converted.len(), 2);
    for curve in converted {
        let mut sides: Vec<RegionSide> = regions.regions().iter().flat_map(|r| sides_of(r, curve)).collect();
        sides.sort();
        assert_eq!(sides, [RegionSide::Left, RegionSide::Right]);
    }
}

#[test]
fn a_curve_and_the_copy_of_another_lie_on_one_edge_of_the_faces() {
    // Two rings around the mantle at the same height, the second drawn one turn on: their images lie on each other,
    // one Edge that both bound.
    let (mut part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let origin = middle_of(&part, at, &mantle, 0);
    let Turns::Beside(r) = placement(&part, at, std::slice::from_ref(&mantle), &origin)
        .flattening()
        .turns()
    else {
        panic!("a cylinder turns by a translation")
    };
    let p = Vec2::new(-1.0, RING);
    let mut edits = line_edits(p, r.apply(p));
    edits.extend(line_edits_after(3, r.apply(p), r.power(2).apply(p)));
    let (sketch, names) = surface_sketch(&mut part, vec![mantle], origin, &edits).expect("flat");
    let regions = regions(&part, sketch);
    let [a, b] = regions.regions() else {
        panic!("two regions: {:#?}", regions.regions())
    };
    let (first, second) = (&names[2][0], &names[5][0]);
    for region in [a, b] {
        assert_eq!(region.bounds.len(), 3, "both rings and a rim: {region:#?}");
        assert_eq!(sides_of(region, first), sides_of(region, second), "they run alike");
    }
    assert_ne!(sides_of(a, first), sides_of(b, first));
}

/// A frustum of a cone: the trapezoid (0, 0), (10, 0), (5, 8), (0, 8) on Top turned about its side on the y axis. The
/// part, the index of the revolution and its mantle.
fn frustum() -> (Part, usize, Reference) {
    frustum_to(5.0)
}

/// A frustum of radius 10 at its base and `top` at the height 8, revolved once about the axis of the Top plane: the
/// part, the index of the revolve and the reference of its mantle.
fn frustum_to(top: f64) -> (Part, usize, Reference) {
    let mut part = Part::new(Arc::new(Collect::default()));
    let corners = [
        Vec2::ZERO,
        Vec2::new(10.0, 0.0),
        Vec2::new(top, 8.0),
        Vec2::new(0.0, 8.0),
    ];
    let profile = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &polygon(0, &corners));
    let axis = Name::numbered(Some(part.features()[profile].name().clone()), Token::Line, 4);
    let state = part.state_after(profile).expect("computed");
    let axis = Reference::new(state, axis).expect("the side on the axis exists");
    let name = part.new_feature_name(Token::Revolve);
    let at = part.insert(Feature::Revolve(RevolveFeature::new(
        name,
        vec![crate::tests::region_reference(&part, profile, 0)],
        axis,
        RevolveExtent::OneSide(std::f64::consts::TAU),
        false,
        ProfileResult::Solid(crate::tool::ToolOperation::NewBody),
    )));
    part.regenerate(at).expect("the frustum regenerates");
    let state = part.state_after(at).expect("computed");
    let mantle = state
        .world()
        .faces()
        .iter()
        .find(|(_, f)| matches!(f.surface(), pm_geometry::Surface::Cone(_)))
        .map(|(_, f)| f.name().clone())
        .expect("a Face on a cone");
    let mantle = Reference::new(state, mantle).expect("the mantle exists");
    (part, at, mantle)
}

#[test]
fn a_ring_around_a_frustum_turns_about_the_apex_and_cuts_it_in_two() {
    // An arc about the centre of the turns through the origin, from half a turn back to half a turn on: its ends are
    // one point of the mantle, and it goes once around it.
    let (mut part, at, mantle) = frustum();
    let origin = middle_of(&part, at, &mantle, 0);
    let Turns::About { center, angle, .. } = placement(&part, at, std::slice::from_ref(&mantle), &origin)
        .flattening()
        .turns()
    else {
        panic!("a cone turns about its apex")
    };
    let about = |a: f64| pm_numerics::Motion2::rotation_about(center, a).apply(Vec2::ZERO);
    let points = [center, about(-angle / 2.0), Vec2::ZERO, about(angle / 2.0)];
    let mut edits: Vec<SketchEdit> = points
        .iter()
        .map(|p| SketchEdit::AddPoint {
            position: p.with_z(0.0),
        })
        .collect();
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Arc(ArcEntity {
            center: created(0),
            start: created(1),
            mid: created(2),
            end: created(3),
        }),
        construction: false,
    });
    let (sketch, names) = surface_sketch(&mut part, vec![mantle], origin, &edits).expect("flat");
    let regions = regions(&part, sketch);
    let boundary = boundary_names(&part, sketch);
    let [a, b] = regions.regions() else {
        panic!("two regions: {:#?}", regions.regions())
    };
    let arc = &names[4][0];
    let mut sides = [sides_of(a, arc), sides_of(b, arc)];
    sides.sort();
    assert_eq!(sides, [vec![RegionSide::Left], vec![RegionSide::Right]]);
    for region in [a, b] {
        assert_eq!(boundary_bounds(region, &boundary), 1, "one rim each: {region:#?}");
        assert_eq!(region.faces.len(), 1);
    }
}

#[test]
fn on_a_frustum_wider_than_half_a_turn_the_boundary_lies_within_the_reach_from_every_origin() {
    // A frustum of half angle 45°, as the chamfer of a round edge, whose turn is 2π · sin 45° ≈ 1.41π: laid at their
    // middles, its rims would run on beyond the cut for most origins. From origins all around the mantle, the
    // boundary lies within the reach, the mantle is one region, and a ring around it cuts it in two.
    let (mut part, at, mantle) = frustum_to(2.0);
    let middle = middle_of(&part, at, &mantle, 0);
    for i in 0..8 {
        let mut origin = middle;
        origin.parameters.uv.x += std::f64::consts::TAU * f64::from(i) / 8.0;
        let Turns::About {
            center,
            angle,
            middle: reach,
            ..
        } = placement(&part, at, std::slice::from_ref(&mantle), &origin)
            .flattening()
            .turns()
        else {
            panic!("a cone turns about its apex")
        };
        let (sketch, _) = surface_sketch(&mut part, vec![mantle.clone()], origin, &[]).expect("lies flat");
        let solved = crate::tests::solved_sketch(&part, sketch);
        for (e, _) in solved.entities() {
            let curve = solved.entity_curve(e).expect("a curve").expect("not degenerate");
            for k in 1..8 {
                let p = curve
                    .curve
                    .eval(curve.t0 + (curve.t1 - curve.t0) * f64::from(k) / 8.0)
                    .xy()
                    - center;
                let off = pm_geometry::unroll(pm_numerics::atan2(p.y, p.x), reach, std::f64::consts::TAU) - reach;
                assert!(off.abs() < std::f64::consts::PI, "origin {i}: {off}");
            }
        }
        let found = regions(&part, sketch);
        let [region] = found.regions() else {
            panic!("origin {i}: one region")
        };
        assert_eq!(region.faces.len(), 1);
        // A ring through the origin, from half a turn back to half a turn on.
        let about = |a: f64| pm_numerics::Motion2::rotation_about(center, a).apply(Vec2::ZERO);
        let points = [center, about(-angle / 2.0), Vec2::ZERO, about(angle / 2.0)];
        let mut edits: Vec<SketchEdit> = points
            .iter()
            .map(|p| SketchEdit::AddPoint {
                position: p.with_z(0.0),
            })
            .collect();
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Arc(ArcEntity {
                center: created(0),
                start: created(1),
                mid: created(2),
                end: created(3),
            }),
            construction: false,
        });
        let (sketch, _) = surface_sketch(&mut part, vec![mantle.clone()], origin, &edits).expect("lies flat");
        assert_eq!(regions(&part, sketch).regions().len(), 2, "origin {i}");
        // The rims converted come in as the boundary does, within the reach, lying on it: still one region.
        let rims: Vec<Reference> = {
            let state = part.state_after(at).expect("computed");
            let Some(Located::Face(face)) = state.locate(mantle.name()) else {
                panic!("the mantle")
            };
            let world = state.world();
            let edges: Vec<Name> = world
                .face(face)
                .lanes()
                .map(|lane| lane.edge().name().expect("a named rim").clone())
                .collect();
            edges
                .into_iter()
                .map(|e| Reference::new(state, e).expect("a rim"))
                .collect()
        };
        assert_eq!(rims.len(), 2);
        let (sketch, _) =
            surface_sketch(&mut part, vec![mantle.clone()], origin, &[convert(rims, false)]).expect("lies flat");
        assert_eq!(regions(&part, sketch).regions().len(), 1, "origin {i}");
    }
}

#[test]
fn a_band_torn_at_a_sharp_edge_is_one_region_bounded_on_both_sides_of_it() {
    let (mut part, at, wall) = teardrop();
    let origin = middle_of(&part, at, &wall[0], 0);
    let (sketch, _) = surface_sketch(&mut part, wall, origin, &[]).expect("flat");
    let regions = regions(&part, sketch);
    let boundary = boundary_names(&part, sketch);
    let [region] = regions.regions() else {
        panic!("one region: {:#?}", regions.regions())
    };
    assert_eq!(region.faces.len(), 3);
    assert_eq!(
        region.bounds.len(),
        8,
        "two rims per Face and the corner on both sides: {region:#?}"
    );
    assert_eq!(boundary_bounds(region, &boundary), 8);
}

#[test]
fn where_the_flat_goes_nowhere_around_the_regions_on_the_faces_are_those_of_the_flat() {
    // On a block with a rounded Edge, the lid, the round and a side lie flat as one piece of the plane: the regions
    // of the flat as a plane sketch has them (its bridges left out) are those on the Faces, named alike.
    let (mut part, at, faces) = crate::surface_sketch_tests::rounded_block(1.0);
    let origin = middle_of(&part, at, &faces[0], 0);
    let laid = placement(&part, at, &faces, &origin);
    let side = middle_of(&part, at, &faces[2], 2);
    let target = laid.flattening().point(2, side.parameters.uv);
    let across = target.normalized().expect("a direction");
    let normal = Vec2::new(-across.y, across.x);
    let corners = [-normal, target - normal, target + normal, normal];
    let mut edits = polygon(0, &corners);
    // A circle on the lid inside the band, and a slit from the band's side into the lid.
    edits.extend(circle_edits_after(edits.len(), &[(-across * 3.0, 1.0)]));
    edits.extend(line_edits_after(edits.len(), -normal * 3.0, -normal));
    let (sketch, _) = surface_sketch(&mut part, faces.to_vec(), origin, &edits).expect("flat");
    let regions = regions(&part, sketch);
    let flat = crate::tests::solved_sketch(&part, sketch)
        .regions()
        .expect("the regions of the flat");
    let on_faces: Vec<(&Name, &Vec<pm_naming::Bound>)> =
        regions.regions().iter().map(|r| (&r.name, &r.bounds)).collect();
    let in_flat: Vec<(&Name, &Vec<pm_naming::Bound>)> = flat.iter().map(|r| (&r.name, &r.bounds)).collect();
    assert_eq!(on_faces, in_flat);
    assert_eq!(regions.regions().len(), 3, "the band, the disc and the rest");
}

#[test]
fn a_region_on_the_faces_is_found_by_its_name_and_has_the_box_of_its_faces() {
    let (part, sketch, _) = crate::surface_sketch_tests::sketch_on_cylinder();
    let state = part.state_after(sketch).expect("computed");
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    let regions = entry.regions_on_faces().expect("a Surface Sketch");
    assert_eq!(entry.region_count(), 2);
    for (r, region) in regions.regions().iter().enumerate() {
        assert_eq!(entry.region_name(r), &region.name);
        let found = state.locate(&region.name).expect("found");
        assert!(matches!(found, Located::Region(_, i) if i as usize == r), "{found:?}");
        assert_eq!(state.name_of(found), region.name);
        let base = part.features()[sketch].name();
        let b = state.bounding_box(&region.name, base).expect("a box");
        let faces = region.faces.iter().map(|&(face, _)| regions.world().face(face));
        let expected = pm_oriented_geometry::faces_space_box(faces);
        assert!(
            b.diagonal() > 0.0 && b.diagonal() <= expected.diagonal() + CARRIED,
            "{b:?} {expected:?}"
        );
    }
    // A planar sketch has its regions in its plane, none on Faces.
    let planar = &state.sketches().next().expect("the profile of the cylinder");
    assert!(planar.regions_on_faces().is_none());
    assert_eq!(planar.region_count(), planar.regions.len());
}

#[test]
fn a_region_of_a_surface_sketch_is_no_source_of_a_curve_in_another_sketch() {
    let (mut part, sketch, _) = crate::surface_sketch_tests::sketch_on_cylinder();
    let state = part.state_after(sketch).expect("computed");
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    let region = entry.region_name(0).clone();
    let reference = Reference::new(state, region.clone()).expect("the region");
    let name = part.new_feature_name(Token::Sketch);
    let (planar, _) = pm_sketch::Sketch::new(name.clone(), BasePlane::Front.frame(false))
        .edit(&[convert(vec![reference], false)])
        .expect("the edit applies");
    let at = part.insert(Feature::Sketch(SketchFeature::new(
        name,
        PlaneChoice::Base(BasePlane::Front),
        false,
        planar,
    )));
    let error = part
        .regenerate(at)
        .expect_err("a region on Faces has no loops in a plane")
        .error;
    assert!(
        matches!(&error, FeatureError::Sketch(SketchError::WrongEntityKind(n)) if *n == region),
        "{error:?}"
    );
}

/// The quality the tests lay Faces and regions at.
fn laid_quality() -> pm_analysis::MeshQuality {
    let (chord, angle) = crate::surface_sketch_tests::LAID_QUALITY;
    pm_analysis::MeshQuality::new(chord, angle)
}

/// The signed area of the triangles `triangles` over `points` in the flat.
fn flat_area(points: &[Vec2], triangles: &[u32]) -> f64 {
    triangles
        .chunks(3)
        .map(|t| {
            let [a, b, c] = [0, 1, 2].map(|k| points[t[k] as usize]);
            (b - a).cross(c - a) / 2.0
        })
        .sum()
}

/// The edits of circles about the centres `circles` with their radii, after `first` edits of the same batch: each
/// centre a point of its own, made just before its circle.
fn circle_edits_after(first: usize, circles: &[(Vec2, f64)]) -> Vec<SketchEdit> {
    circles
        .iter()
        .enumerate()
        .flat_map(|(k, &(center, radius))| {
            [
                SketchEdit::AddPoint {
                    position: center.with_z(0.0),
                },
                SketchEdit::AddEntity {
                    geometry: EntityGeometry::Circle(pm_sketch::CircleEntity {
                        center: created(first + 2 * k),
                        radius,
                    }),
                    construction: false,
                },
            ]
        })
        .collect()
}

/// Per triangle of every laid Face the area the regions `laid_regions` cover of it in the flat, and the length of its
/// sides on the boundary of its laid Face (sides of no other triangle).
fn covered(laid: &crate::LaidFaces, laid_regions: &[crate::LaidRegion]) -> Vec<Vec<(f64, f64)>> {
    let mut covered: Vec<Vec<(f64, f64)>> = laid
        .faces
        .iter()
        .map(|face| {
            let mut uses: BTreeMap<(u32, u32), usize> = BTreeMap::new();
            for t in face.triangles.chunks(3) {
                for k in 0..3 {
                    let (a, b) = (t[k], t[(k + 1) % 3]);
                    *uses.entry((a.min(b), a.max(b))).or_default() += 1;
                }
            }
            face.triangles
                .chunks(3)
                .map(|t| {
                    let rim: f64 = (0..3)
                        .map(|k| (t[k], t[(k + 1) % 3]))
                        .filter(|&(a, b)| uses[&(a.min(b), a.max(b))] == 1)
                        .map(|(a, b)| (face.flat[b as usize] - face.flat[a as usize]).length())
                        .sum();
                    (0.0, rim)
                })
                .collect()
        })
        .collect();
    for region in laid_regions {
        let flat = region.flat(laid);
        for t in region.triangles.chunks(3) {
            let (face, corner) = region.corners[t[0] as usize];
            let [a, b, c] = [0, 1, 2].map(|i| flat[t[i] as usize]);
            covered[face][corner.triangle as usize].0 += (b - a).cross(c - a) / 2.0;
        }
    }
    covered
}

#[test]
fn regions_at_the_end_of_the_turn_of_a_frustum_cover_its_laid_mantle_once_at_every_quality() {
    // A circle about the origin and one a little short of the end of the main turn: the flat of the frustum turns
    // about the apex, so that the sides of the laid mantle along the end and the sides of the regions near it lie on
    // one ray up to the rounding of their corners, and sides of the regions lie within rounding of sides of the laid
    // triangles. At every quality the regions are laid, each with an area, and they cover every laid triangle once:
    // fully, but along the boundary of the laid mantle, where the boundaries of the regions sample the Edges of the
    // imprint and the laid mantle those of the Face, so that two samples of a rim may differ and leave a gap within the
    // chord along the side there. Within the rounding of the corners of the pieces, which a part in 10^12 of the laid
    // mantle bounds also for its slivers.
    for short in [0.02, 0.05, 0.11] {
        let (mut part, at, mantle) = frustum();
        let origin = middle_of(&part, at, &mantle, 0);
        let Turns::About { center, angle, .. } = placement(&part, at, std::slice::from_ref(&mantle), &origin)
            .flattening()
            .turns()
        else {
            panic!("a cone turns about its apex")
        };
        let near_the_end = pm_numerics::Motion2::rotation_about(center, angle / 2.0 - short).apply(Vec2::ZERO);
        let edits = circle_edits_after(0, &[(Vec2::ZERO, 1.5), (near_the_end, 1.2)]);
        let (sketch, _) = surface_sketch(&mut part, vec![mantle], origin, &edits).expect("flat");
        let state = part.state_after(sketch).expect("computed");
        let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
        let (placement, regions) = (
            entry.faces().expect("on Faces"),
            entry.regions_on_faces().expect("on Faces"),
        );
        for (chord, angle) in [(0.0625, 0.2), (0.03, 0.1), (0.01, 0.05)] {
            let quality = pm_analysis::MeshQuality::new(chord, angle);
            let laid = regions.laid_faces(placement, quality);
            let laid_regions = regions.laid(placement, &laid, quality);
            assert_eq!(laid_regions.len(), 3);
            for region in &laid_regions {
                let area = flat_area(&region.flat(&laid), &region.triangles);
                assert!(area > 0.0, "{short} at {chord}: {area}");
            }
            let whole: f64 = laid.faces.iter().map(|f| flat_area(&f.flat, &f.triangles)).sum();
            let rounding = 1e-12 * whole;
            for (face, per_triangle) in laid.faces.iter().zip(covered(&laid, &laid_regions)) {
                for (t, (corners, (found, rim))) in face.triangles.chunks(3).zip(per_triangle).enumerate() {
                    let [a, b, c] = [0, 1, 2].map(|k| face.flat[corners[k] as usize]);
                    let area = (b - a).cross(c - a) / 2.0;
                    assert!(
                        found < area + rounding && found > area - chord * rim - rounding,
                        "{short} at {chord}: triangle {t} of {area} covered by {found}, {rim} of it on the rim"
                    );
                }
            }
        }
    }
}

#[test]
fn the_regions_laid_on_the_laid_faces_tile_them_and_lie_on_their_triangles() {
    // The two bands on either side of a ring around the mantle.
    let (mut part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let origin = middle_of(&part, at, &mantle, 0);
    let placed = placement(&part, at, std::slice::from_ref(&mantle), &origin);
    let Turns::Beside(r) = placed.flattening().turns() else {
        panic!("a cylinder turns by a translation")
    };
    let p = Vec2::new(-1.0, RING);
    let (sketch, _) = surface_sketch(&mut part, vec![mantle], origin, &line_edits(p, r.apply(p))).expect("flat");
    let state = part.state_after(sketch).expect("computed");
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    let (placement, regions) = (
        entry.faces().expect("on Faces"),
        entry.regions_on_faces().expect("on Faces"),
    );
    // The Faces the regions lie on are those of the input, as the placement lays them there.
    let laid = regions.laid_faces(placement, laid_quality());
    let input = part.state_after(at).expect("computed");
    assert_eq!(laid, placement.laid_faces(input, laid_quality()));
    let laid_regions = regions.laid(placement, &laid, laid_quality());
    assert_eq!(laid_regions.len(), 2);
    // Together the regions cover the laid mantle in the flat once, and each lies on one side of the ring.
    let whole: f64 = laid.faces.iter().map(|f| flat_area(&f.flat, &f.triangles)).sum();
    let areas: Vec<f64> = laid_regions
        .iter()
        .map(|r| flat_area(&r.flat(&laid), &r.triangles))
        .collect();
    assert!(areas.iter().all(|&a| a > 0.0), "{areas:?}");
    assert!(
        (areas[0] + areas[1] - whole).abs() < 1e-9 * whole,
        "{areas:?} of {whole}"
    );
    let middle = HEIGHT / 2.0;
    let mut sides: Vec<(f64, f64)> = laid_regions
        .iter()
        .map(|region| {
            let ys: Vec<f64> = region.flat(&laid).iter().map(|q| q.y).collect();
            (
                ys.iter().copied().fold(f64::INFINITY, f64::min),
                ys.iter().copied().fold(f64::NEG_INFINITY, f64::max),
            )
        })
        .collect();
    sides.sort_by(|a, b| a.0.total_cmp(&b.0));
    assert!(
        near(sides[0].0, -middle) && (sides[0].1 - RING).abs() < CARRIED,
        "{sides:?}"
    );
    assert!(
        (sides[1].0 - RING).abs() < CARRIED && near(sides[1].1, middle),
        "{sides:?}"
    );
    // Every corner lies on a triangle of the mesh of the mantle: on the cylinder within the chord of the mesh, at the
    // point of the laid triangle its weights give.
    for region in &laid_regions {
        let points = region.points(&laid);
        for (k, &(face, corner)) in region.corners.iter().enumerate() {
            let t = 3 * corner.triangle as usize;
            let mesh = &laid.faces[face];
            let triangle = [0, 1, 2].map(|i| mesh.points[mesh.triangles[t + i] as usize]);
            let at =
                triangle[0] * corner.weights[0] + triangle[1] * corner.weights[1] + triangle[2] * corner.weights[2];
            assert!(at.coincides(points[k], 1e-12));
            let from_axis = pm_numerics::Vec2::new(at.x, at.y).length();
            assert!(
                from_axis < RADIUS + 1e-9 && from_axis > RADIUS - laid_quality().chord(),
                "{at:?}"
            );
        }
    }
}

#[test]
fn regions_on_both_sides_of_the_parameter_seam_tile_one_cylindrical_face() {
    // Cut a rectangular Face from the mantle across u = 0. Its angular coordinates continue through the seam.
    let (mut part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let mut origin = middle_of(&part, at, &mantle, 0);
    origin.parameters.uv.x = 0.0;
    let rectangle = |x: f64, w: f64, h: f64| {
        [
            Vec2::new(x - w, -h),
            Vec2::new(x + w, -h),
            Vec2::new(x + w, h),
            Vec2::new(x - w, h),
        ]
    };
    let half_height = HEIGHT / 4.0;
    let outer = rectangle(0.0, RADIUS, half_height);
    let (sketch, _) = surface_sketch(&mut part, vec![mantle], origin, &polygon(0, &outer)).expect("on the mantle");
    let split = crate::split_line_tests::split_line(&mut part, sketch).expect("splits");
    let state = part.state_after(split).expect("computed");
    let world = state.world();
    let patch = world
        .faces()
        .iter()
        .map(|(id, _)| world.face(id))
        .find(|f| f.lanes().count() == outer.len())
        .expect("the rectangle alone has four sides");
    let face = Reference::new(state, patch.name().clone()).expect("the rectangle");
    let origin = middle_of(&part, split, &face, 0);

    // Two equal rectangles inside, one on each side of the seam. The imprint aligns their Loops independently.
    let half_width = RADIUS / 4.0;
    let inner = |sign: f64| rectangle(sign * RADIUS / 2.0, half_width, half_height / 2.0);
    let mut edits = polygon(0, &inner(-1.0));
    edits.extend(polygon(edits.len(), &inner(1.0)));
    let (sketch, _) = surface_sketch(&mut part, vec![face], origin, &edits).expect("on the rectangle");
    let state = part.state_after(sketch).expect("computed");
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    let placement = entry.faces().expect("on Faces");
    let regions = entry.regions_on_faces().expect("on Faces");
    let laid = regions.laid_faces(placement, laid_quality());
    let pieces = regions.laid(placement, &laid, laid_quality());
    assert_eq!(pieces.len(), 3);
    let mut areas = Vec::new();
    for piece in pieces {
        let points = piece.flat(&laid);
        assert!(!points.is_empty(), "every region has a mesh");
        let bounds = Box2::from_points(points.iter().copied());
        areas.push((bounds.center().x, flat_area(&points, &piece.triangles)));
    }
    areas.sort_by(|a, b| a.0.total_cmp(&b.0));
    for (i, sign) in [(0, -1.0), (2, 1.0)] {
        let expected = Box2::from_points(inner(sign));
        assert!(
            near(areas[i].0, expected.center().x) && near(areas[i].1, expected.area()),
            "{areas:?}"
        );
    }
    let whole = Box2::from_points(outer).area();
    assert!(
        near(areas.iter().map(|(_, area)| area).sum(), whole),
        "{areas:?} of {whole}"
    );
}

#[test]
fn a_region_of_a_face_no_curve_cuts_is_the_laid_face_triangle_by_triangle_as_the_overlay_finds_it() {
    // The mantle without a curve: one region, the whole Face, whose pieces are the triangles of the laid Face. The
    // general way, the overlay of the laid Face with the mesh of the region's Face laid alike, covers the same area on
    // the same triangles.
    let (mut part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let origin = middle_of(&part, at, &mantle, 0);
    let (sketch, _) = surface_sketch(&mut part, vec![mantle], origin, &[]).expect("flat");
    let state = part.state_after(sketch).expect("computed");
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    let (placement, regions) = (
        entry.faces().expect("on Faces"),
        entry.regions_on_faces().expect("on Faces"),
    );
    let laid = regions.laid_faces(placement, laid_quality());
    let [region] = &regions.laid(placement, &laid, laid_quality())[..] else {
        panic!("one region")
    };
    let [face] = &laid.faces[..] else { panic!("one Face") };
    assert_eq!(region.triangles.len(), face.triangles.len());
    for (k, &(place, corner)) in region.corners.iter().enumerate() {
        assert_eq!(place, 0);
        let [a, b, c] = corner.weights;
        let at = corner.triangle as usize * 3;
        let vertex = face.triangles[at + k % 3] as usize;
        assert_eq!(k / 3, corner.triangle as usize);
        let interpolated = face.flat[face.triangles[at] as usize] * a
            + face.flat[face.triangles[at + 1] as usize] * b
            + face.flat[face.triangles[at + 2] as usize] * c;
        assert_eq!(interpolated, face.flat[vertex]);
    }
    let [(of_region, patch)] = regions.regions()[0].faces[..] else {
        panic!("one Face of the region")
    };
    let mesh = pm_analysis::AnalysisFaceRef::mesh(regions.world().face(of_region), laid_quality());
    let cover = placement.flattening().laid_mesh(patch, &mesh.uvs, &mesh.triangles);
    let general =
        pm_geometric_algorithms::OverlayBase::new(&face.flat, &face.triangles).overlay(&cover.flat, &cover.triangles);
    let general_area = flat_area(&general.interpolated(&face.flat, &face.triangles), &general.triangles);
    let area = flat_area(&region.flat(&laid), &region.triangles);
    assert!(
        (area - general_area).abs() < 1e-9 * area,
        "{area} against {general_area}"
    );
}

#[test]
fn a_circle_touching_a_ring_bounds_regions_that_meet_at_the_point_of_touch_and_tile_the_laid_mantle() {
    // The ring around the mantle and a circle below it that touches it: two curves leave the point of touch in the
    // same direction, so that the sides of the boundaries of the regions there lie closer than any chord. The three
    // regions are laid and cover the laid mantle once; the circle covers its area within the chord of its polygon.
    let (mut part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let origin = middle_of(&part, at, &mantle, 0);
    let placed = placement(&part, at, std::slice::from_ref(&mantle), &origin);
    let Turns::Beside(r) = placed.flattening().turns() else {
        panic!("a cylinder turns by a translation")
    };
    let p = Vec2::new(-1.0, RING);
    let radius = 0.6;
    let mut edits = line_edits(p, r.apply(p));
    edits.extend(circle_edits_after(
        edits.len(),
        &[(Vec2::new(0.5, RING - radius), radius)],
    ));
    let (sketch, _) = surface_sketch(&mut part, vec![mantle], origin, &edits).expect("flat");
    let state = part.state_after(sketch).expect("computed");
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    let (placement, regions) = (
        entry.faces().expect("on Faces"),
        entry.regions_on_faces().expect("on Faces"),
    );
    let laid = regions.laid_faces(placement, laid_quality());
    let laid_regions = regions.laid(placement, &laid, laid_quality());
    assert_eq!(laid_regions.len(), 3);
    let whole: f64 = laid.faces.iter().map(|f| flat_area(&f.flat, &f.triangles)).sum();
    let mut areas: Vec<f64> = laid_regions
        .iter()
        .map(|r| flat_area(&r.flat(&laid), &r.triangles))
        .collect();
    assert!(areas.iter().all(|&a| a > 0.0), "{areas:?}");
    assert!(
        (areas.iter().sum::<f64>() - whole).abs() < 1e-9 * whole,
        "{areas:?} of {whole}"
    );
    areas.sort_by(f64::total_cmp);
    let circle = std::f64::consts::PI * radius * radius;
    // A polygon within the chord of its circle lacks at most the chord times the perimeter.
    let missing = laid_quality().chord() * std::f64::consts::TAU * radius;
    assert!(
        areas[0] < circle + 1e-9 && areas[0] > circle - missing,
        "{} against {circle}",
        areas[0]
    );
}

#[test]
fn the_regions_a_curve_cuts_have_on_every_laid_triangle_the_area_the_overlay_with_their_meshes_has() {
    // Three circles on the mantle, one across the end of the main turn, where the mesh of the mantle closes. The
    // general way, the overlay of the laid Face with the mesh of each region laid alike, has the same area on every
    // triangle.
    let (mut part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let origin = middle_of(&part, at, &mantle, 0);
    let seam = std::f64::consts::PI * RADIUS;
    let edits = circle_edits_after(
        0,
        &[
            (Vec2::new(-1.5, 0.3), 0.8),
            (Vec2::new(1.5, -0.4), 1.1),
            (Vec2::new(seam - 0.2, 0.1), 0.7),
        ],
    );
    let (sketch, _) = surface_sketch(&mut part, vec![mantle], origin, &edits).expect("flat");
    let state = part.state_after(sketch).expect("computed");
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    let (placement, regions) = (
        entry.faces().expect("on Faces"),
        entry.regions_on_faces().expect("on Faces"),
    );
    let laid = regions.laid_faces(placement, laid_quality());
    let [face] = &laid.faces[..] else { panic!("one Face") };
    let per_triangle = |corner_triangle: &dyn Fn(u32) -> u32, points: &[Vec2], triangles: &[u32]| {
        let mut areas = vec![0.0; face.triangles.len() / 3];
        for t in triangles.chunks(3) {
            areas[corner_triangle(t[0]) as usize] += flat_area(points, t);
        }
        areas
    };
    let laid_regions = regions.laid(placement, &laid, laid_quality());
    assert_eq!(laid_regions.len(), 4);
    for (region, on) in regions.regions().iter().zip(&laid_regions) {
        let [(of_region, patch)] = region.faces[..] else {
            panic!("one Face of the region")
        };
        let mut mesh = pm_analysis::AnalysisFaceRef::mesh(regions.world().face(of_region), laid_quality());
        if let Some(shift) = regions.mesh_shift(of_region) {
            mesh.uvs.iter_mut().for_each(|uv| *uv = *uv + shift);
        }
        let cover = placement.flattening().laid_mesh(patch, &mesh.uvs, &mesh.triangles);
        let general = pm_geometric_algorithms::OverlayBase::new(&face.flat, &face.triangles)
            .overlay(&cover.flat, &cover.triangles);
        let expected = per_triangle(
            &|c| general.corners[c as usize].triangle,
            &general.interpolated(&face.flat, &face.triangles),
            &general.triangles,
        );
        let found = per_triangle(&|c| on.corners[c as usize].1.triangle, &on.flat(&laid), &on.triangles);
        for (t, (a, b)) in found.iter().zip(&expected).enumerate() {
            assert!((a - b).abs() < 1e-9, "triangle {t}: {a} against {b}");
        }
    }
}

#[test]
fn laying_the_regions_costs_the_same_however_many_faces_the_body_has_besides_theirs() {
    // Three circles on the mantle of the cylinder, once alone and once with nine bosses added under its bottom, which
    // give the Body 18 more Faces: the regions are laid from their own boundaries on the laid mantle, which is the
    // same in both, so they cost the same evaluations of Surfaces and Curves.
    let laid_with = |bosses: bool| {
        let (mut part, cylinder_at) = cylinder();
        let mantle = face_reference(&part, cylinder_at, Token::Side);
        let mut at = cylinder_at;
        if bosses {
            let bosses: Vec<(Vec2, f64)> = (0..9)
                .map(|k| (Vec2::new(f64::from(k % 3) - 1.0, f64::from(k / 3) - 1.0) * 1.2, 0.3))
                .collect();
            let edits = circle_edits_after(0, &bosses);
            let sketch = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &edits);
            let scope = vec![body_reference(&part, cylinder_at)];
            let regions: Vec<usize> = (0..9).collect();
            let extent = ExtrudeExtent::OneSide(EndCondition::Blind(1.0));
            at = extrude_into(&mut part, sketch, &regions, extent, true, ToolOperation::Add(scope)).expect("added");
        }
        let origin = middle_of(&part, at, &mantle, 0);
        let edits = circle_edits_after(
            0,
            &[
                (Vec2::new(-1.5, 0.3), 0.8),
                (Vec2::new(1.5, -0.4), 1.1),
                (Vec2::new(4.0, 0.0), 0.6),
            ],
        );
        let (sketch, _) = surface_sketch(&mut part, vec![mantle], origin, &edits).expect("flat");
        let state = part.state_after(sketch).expect("computed");
        let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
        let (placement, regions) = (
            entry.faces().expect("on Faces"),
            entry.regions_on_faces().expect("on Faces"),
        );
        let laid = regions.laid_faces(placement, laid_quality());
        let (laid_regions, record) = pm_trace::Trace::record(
            pm_trace::TraceLevel::Spans,
            "Test".to_string(),
            pm_trace::monotonic_clock,
            || regions.laid(placement, &laid, laid_quality()),
        );
        let counters = record.expect("recorded").counters;
        let body = state.world().body(state.bodies()[0]);
        (
            body.faces().count(),
            laid,
            laid_regions,
            [
                counters.get(pm_trace::Counter::SurfaceEvaluations),
                counters.get(pm_trace::Counter::CurveEvaluations),
            ],
        )
    };
    let (alone, laid_alone, regions_alone, work_alone) = laid_with(false);
    let (with_bosses, laid_with_bosses, regions_with_bosses, work_with_bosses) = laid_with(true);
    assert_eq!((alone, with_bosses), (3, 21));
    assert_eq!(laid_alone, laid_with_bosses);
    assert_eq!(regions_alone, regions_with_bosses);
    assert!(work_alone.iter().all(|&count| count > 0), "{work_alone:?}");
    assert_eq!(work_alone, work_with_bosses);
}

#[test]
fn a_face_the_laid_faces_leave_out_is_left_out_of_the_regions_on_it() {
    // A rectangle across the join of two Faces of the wall of a slot, laid on the Faces without the first.
    let (mut part, at, wall) = slot();
    let origin = middle_of(&part, at, &wall[0], 0);
    let corners = [
        Vec2::new(-1.0, -1.0),
        Vec2::new(5.0, -1.0),
        Vec2::new(5.0, 1.0),
        Vec2::new(-1.0, 1.0),
    ];
    let (sketch, _) = surface_sketch(&mut part, wall, origin, &polygon(0, &corners)).expect("flat");
    let state = part.state_after(sketch).expect("computed");
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    let (placement, regions) = (
        entry.faces().expect("on Faces"),
        entry.regions_on_faces().expect("on Faces"),
    );
    let inside = regions
        .regions()
        .iter()
        .position(|r| r.bounds.len() == 4)
        .expect("inside the rectangle");
    let mut laid = regions.laid_faces(placement, laid_quality());
    let all = regions.laid(placement, &laid, laid_quality());
    let left_out = regions.regions()[inside].faces[0].1;
    laid.faces.retain(|f| f.face != left_out);
    let some = regions.laid(placement, &laid, laid_quality());
    // The region inside keeps its piece on the other Face, at the same points, now naming that Face by its new place.
    let kept = |region: &crate::LaidRegion, laid: &crate::LaidFaces| {
        region
            .corners
            .iter()
            .zip(region.points(laid))
            .filter(|((face, _), _)| laid.faces[*face].face != left_out)
            .map(|(_, p)| p)
            .collect::<Vec<_>>()
    };
    let full = regions.laid_faces(placement, laid_quality());
    assert!(
        all[inside]
            .corners
            .iter()
            .any(|(face, _)| full.faces[*face].face == left_out)
    );
    assert_eq!(kept(&some[inside], &laid), kept(&all[inside], &full));
    assert!(!some[inside].corners.is_empty() && some[inside].corners.len() < all[inside].corners.len());
}

#[test]
fn a_line_longer_than_a_turn_is_a_slit_wider_than_the_mantle_and_its_region_is_laid() {
    use pm_geometry::PCurveEval;
    // A line on the mantle from p to a little beyond its copy one turn on: a helix of more than one turn, its image a
    // slit wider than a period of the cylinder, which every seam crosses. The mantle stays one region, and it is laid
    // on the laid mantle, its whole area.
    let (mut part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let origin = middle_of(&part, at, &mantle, 0);
    let placed = placement(&part, at, std::slice::from_ref(&mantle), &origin);
    let Turns::Beside(r) = placed.flattening().turns() else {
        panic!("a cylinder turns by a translation")
    };
    let p = Vec2::new(-1.0, -RING);
    let q = r.apply(p) + Vec2::new(2.0, 2.0 * RING);
    let (sketch, _) = surface_sketch(&mut part, vec![mantle], origin, &line_edits(p, q)).expect("flat");
    let state = part.state_after(sketch).expect("computed");
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    let (placement, regions) = (
        entry.faces().expect("on Faces"),
        entry.regions_on_faces().expect("on Faces"),
    );
    let [region] = regions.regions() else {
        panic!("one region: {:#?}", regions.regions())
    };
    assert_eq!(region.faces.len(), 1);
    let world = regions.world();
    let wide = world.edges().iter().any(|(id, _)| {
        let edge = world.edge(id);
        edge.lanes().any(|lane| {
            let (a, b) = (lane.pcurve().eval(edge.t0()), lane.pcurve().eval(edge.t1()));
            (a.x - b.x).abs() > std::f64::consts::TAU
        })
    });
    assert!(wide, "the slit spans more than a period");
    let laid = regions.laid_faces(placement, laid_quality());
    let laid_regions = regions.laid(placement, &laid, laid_quality());
    let whole: f64 = laid.faces.iter().map(|f| flat_area(&f.flat, &f.triangles)).sum();
    let [laid_region] = &laid_regions[..] else {
        panic!("one region laid")
    };
    let area = flat_area(&laid_region.flat(&laid), &laid_region.triangles);
    assert!((area - whole).abs() < 1e-9 * whole, "{area} of {whole}");
}
