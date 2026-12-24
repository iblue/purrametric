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
    BasePlane, EndCondition, ExtrudeExtent, Feature, FeatureError, FeaturesReference, Located, Part,
    PiecesUnderRegions, PlaneChoice, ProfileResult, RevolveExtent, RevolveFeature, SketchFeature, SketchPlacement,
    SurfacePlacement, SurfaceRegion, SurfaceRegions, resolve_faces,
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
        .filter(|(_, e)| e.derivations.contains(&boundary))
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
pub(crate) fn polygon(first: usize, corners: &[Vec2]) -> Vec<SketchEdit> {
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
fn an_arc_from_a_corner_of_the_faces_tangent_to_their_boundary_lies_on_it_there() {
    // A flat wall and half a cylinder, each with an arc from a corner that runs out of the edge below within the
    // resolution at first, and ends on the upright edge above the corner.
    const ARC: f64 = 1.0;
    let (mut part, at, faces) = slot();
    for face in &faces[..2] {
        let origin = middle_of(&part, at, face, 0);
        let laid = placement(&part, at, std::slice::from_ref(face), &origin);
        let corners = laid.boundary().points.iter().map(|p| p.position.xy());
        let nearest = |a: Vec2, b: Vec2| if a.x + a.y < b.x + b.y { a } else { b };
        let corner = corners.reduce(nearest).expect("a wall has corners");
        // From an arc that leaves the edge at once to one that lies on it for 0.01 mm and dips below it by 5e-5 mm.
        for off in [0.0, 1e-7, 1.3e-4, 1e-3, 2e-3] {
            let center = corner + Vec2::new(pm_numerics::sin(off), pm_numerics::cos(off)) * ARC;
            let end = Vec2::new(corner.x, 2.0 * center.y - corner.y);
            let places = [center, corner, center + Vec2::X * ARC, end];
            let mut edits: Vec<SketchEdit> = (places.iter())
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
            let sketch = surface_sketch(&mut part, vec![face.clone()], origin.clone(), &edits);
            let (sketch, _) = sketch.unwrap_or_else(|e| panic!("{off} off the corner: {e:?}"));
            let found = regions(&part, sketch);
            assert_eq!(
                found.regions().len(),
                2,
                "{off} off the corner: the segment and the rest"
            );
            part.remove(sketch);
        }
    }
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
fn a_node_on_the_cut_is_a_point_of_the_faces_on_either_side_of_it() {
    // Three lines from a point on the cut, two to its left that bound a triangle with a third, one to its right: one
    // node of the flat, where the lines end at two places of the mantle, as the turn goes no whole number of times into
    // a revolution.
    let (mut part, at, mantle) = frustum();
    let origin = middle_of(&part, at, &mantle, 0);
    let laid = placement(&part, at, std::slice::from_ref(&mantle), &origin);
    let (center, out) = laid.flattening().turns().cut().expect("a cone turns about its apex");
    // As far from the centre as the origin lies: in the middle of the mantle, wherever around it.
    let node = center + out * center.length();
    let left = out.perpendicular();
    let (first, second, right) = (node + left, node + left + out, node - left);
    let point = |p: Vec2| SketchEdit::AddPoint {
        position: p.with_z(0.0),
    };
    let line = |start: usize, end: usize| SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(start),
            end: created(end),
        }),
        construction: false,
    };
    let edits = [
        point(node),
        point(first),
        point(second),
        point(right),
        line(0, 1),
        line(1, 2),
        line(2, 0),
        line(0, 3),
    ];
    let (sketch, _) = surface_sketch(&mut part, vec![mantle], origin, &edits).expect("the lines lie on the mantle");
    assert_eq!(
        regions(&part, sketch).regions().len(),
        2,
        "the triangle and the rest: the line to the right bounds nothing"
    );
    // The images of the node from either side lie apart.
    let [a, b] = [first, right].map(|p| laid.point(node + (p - node) * 1e-6).expect("on the mantle").0);
    assert!(a.dist(b) > 1.0, "{a:?} and {b:?}");
}

#[test]
fn a_closed_curve_across_the_cut_ends_at_two_places_of_the_faces() {
    // A circle about a point on the cut and one that touches the cut: the halves of the first lie at two places of the
    // mantle and bound nothing, the second bounds its disc.
    let (part, at, mantle) = frustum();
    let origin = middle_of(&part, at, &mantle, 0);
    let laid = placement(&part, at, std::slice::from_ref(&mantle), &origin);
    let (center, out) = laid.flattening().turns().cut().expect("a cone turns about its apex");
    let (node, left) = (center + out * center.length(), out.perpendicular());
    for (middle, expected) in [(node, 1), (node + left, 2)] {
        let mut part = part.clone();
        let edits = circle_edits_after(0, &[(middle, 1.0)]);
        let (sketch, _) = surface_sketch(&mut part, vec![mantle.clone()], origin, &edits)
            .unwrap_or_else(|error| panic!("the circle about {middle:?}: {error:?}"));
        assert_eq!(
            regions(&part, sketch).regions().len(),
            expected,
            "the circle about {middle:?}"
        );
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

/// The Faces the references of the Surface Sketch at `sketch` resolve to in the state after `at`, each once; none for
/// a reference to a Face gone.
fn sketch_faces_in(part: &Part, sketch: usize, at: usize) -> Vec<FaceId> {
    let Feature::Sketch(feature) = &part.features()[sketch] else {
        panic!("a sketch feature")
    };
    let SketchPlacement::Faces { faces, .. } = feature.placement() else {
        panic!("a Surface Sketch")
    };
    let input = part.state_after(at).expect("computed");
    let mut found: Vec<FaceId> = Vec::new();
    for face in faces {
        let hits = match resolve_faces(std::slice::from_ref(face), input) {
            Ok(hits) => hits,
            Err(FeatureError::Reference(_, crate::ReferenceError::Lost)) => continue,
            Err(error) => panic!("{error:?}"),
        };
        for hit in hits.into_iter().flatten() {
            if !found.contains(&hit) {
                found.push(hit);
            }
        }
    }
    assert!(!found.is_empty(), "the Faces of the sketch are there");
    found
}

/// The pieces of the Faces of the Surface Sketch at `sketch` as they are in the state after `at` under its regions:
/// the Faces its references resolve to there ([`sketch_faces_in`]); in `general`, with every Face cut by the Faces as
/// they are, also one unchanged since the sketch ([`PiecesUnderRegions::found`]).
fn pieces_after_with(part: &Part, sketch: usize, at: usize, general: bool) -> PiecesUnderRegions {
    let state = part.state_after(sketch).expect("computed");
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    let input = part.state_after(at).expect("computed");
    let found = sketch_faces_in(part, sketch, at);
    let (placement, own) = (
        entry.faces().expect("on Faces"),
        entry.regions_on_faces().expect("on Faces"),
    );
    let world = input.world();
    let pieces = match general {
        true => {
            let none = vec![None; own.faces().len()];
            PiecesUnderRegions::found(world, &found, placement, &entry.sketch, own, &none)
        }
        false => PiecesUnderRegions::new(world, &found, placement, &entry.sketch, own),
    };
    pieces.expect("the pieces")
}

/// [`pieces_after_with`], with the Faces unchanged since the sketch taken as the sketch cut them.
pub(crate) fn pieces_after(part: &Part, sketch: usize, at: usize) -> PiecesUnderRegions {
    pieces_after_with(part, sketch, at, false)
}

/// The number of Vertices of `world`.
fn vertices(world: &pm_topology::World) -> usize {
    world.vertices().iter().count()
}

/// The number of Edges of `world`.
fn edges(world: &pm_topology::World) -> usize {
    world.edges().iter().count()
}

/// The area of the Faces `faces` of `world`.
pub(crate) fn area_of(world: &pm_topology::World, faces: impl Iterator<Item = FaceId>) -> f64 {
    faces.map(|face| world.face(face).area().expect("converges")).sum()
}

/// How far the area of a piece of the Faces may lie from that of the same piece found otherwise, relative to it: each
/// is measured to nine digits of the box of its Face ([`pm_numerics::MEASURE_ACCURACY`]), a box at most a few times
/// the size of the piece, and the ends of the images, found in space instead of in the flat, agree far within that.
const AREA_AGREEMENT: f64 = 1e-7;

#[test]
fn where_nothing_changed_the_faces_the_pieces_under_each_region_are_the_region() {
    use crate::split_line_tests::ring_edits;
    // The regions found again on the Faces of their sketch by the images cut by those Faces: a disc on the mantle, the
    // bands on either side of a ring around it, a rectangle across a join of the wall of a slot, and a circle on the
    // dome, which lies flat strained. Each region has as many pieces as Faces, with their areas.
    let mut cases: Vec<(Part, usize)> = Vec::new();
    let (part, sketch, _) = crate::surface_sketch_tests::sketch_on_cylinder();
    cases.push((part, sketch));
    let (mut part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let origin = middle_of(&part, at, &mantle, 0);
    let edits = ring_edits(&part, at, &mantle, &origin);
    let (sketch, _) = surface_sketch(&mut part, vec![mantle], origin, &edits).expect("lies flat");
    cases.push((part, sketch));
    let (mut part, at, wall) = slot();
    let origin = middle_of(&part, at, &wall[0], 0);
    let corners = [(-1.0, -1.0), (5.0, -1.0), (5.0, 1.0), (-1.0, 1.0)].map(|(x, y)| Vec2::new(x, y));
    let (sketch, _) = surface_sketch(&mut part, wall, origin, &polygon(0, &corners)).expect("lies flat");
    cases.push((part, sketch));
    let (mut part, at, dome) = crate::surface_sketch_tests::dome();
    let origin = middle_of(&part, at, &dome, 0);
    let (sketch, _) =
        surface_sketch(&mut part, vec![dome], origin, &crate::tests::circle(0.0, 0.0, 3.0)).expect("flat");
    cases.push((part, sketch));
    for (part, sketch) in &cases {
        let own = regions(part, *sketch);
        // The special case, the pieces on the Faces unchanged since the sketch taken as it cut them, against the
        // general case, every piece cut by the Faces as they are: both are the regions.
        for general in [true, false] {
            let pieces = pieces_after_with(part, *sketch, *sketch, general);
            assert_eq!(pieces.regions().len(), own.regions().len());
            assert_eq!(vertices(pieces.world()), vertices(own.world()), "in general: {general}");
            assert_eq!(edges(pieces.world()), edges(own.world()), "in general: {general}");
            for (region, (name, faces)) in own.regions().iter().zip(pieces.regions()) {
                assert_eq!(*name, region.name);
                assert_eq!(
                    faces.len(),
                    region.faces.len(),
                    "{} in general: {general}",
                    name.to_text()
                );
                let found = area_of(pieces.world(), faces.iter().copied());
                let expected = area_of(own.world(), region.faces.iter().map(|&(face, _)| face));
                assert!(
                    (found - expected).abs() <= AREA_AGREEMENT * expected,
                    "{} in general: {general}: {found} against {expected}",
                    name.to_text()
                );
            }
        }
    }
}

#[test]
fn the_windows_of_a_hole_cut_since_the_sketch_bound_the_rest_and_no_entity_lies_on_them() {
    use crate::surface_sketch_tests::{HOLE, hole_beside, origin_of, sketch_on_cylinder};
    // A hole through the cylinder a quarter turn from the disc: the disc is its one Face again, bounded by the circle;
    // the rest is one Face around the disc and the two windows, which no entity lies on, and it has the area of the
    // rest of the mantle less the windows.
    let (mut part, sketch, names) = sketch_on_cylinder();
    let toward = origin_of(&part, sketch);
    let hole = hole_beside(&mut part, toward);
    let pieces = pieces_after(&part, sketch, hole);
    let own = regions(&part, sketch);
    let disc = own
        .regions()
        .iter()
        .position(|r| r.bounds.len() == 1)
        .expect("the disc");
    let (disc, rest) = (&pieces.regions()[disc].1, &pieces.regions()[1 - disc].1);
    let ([disc], [rest]) = (&disc[..], &rest[..]) else {
        panic!("a Face each: {disc:?}, {rest:?}")
    };
    let on = |face: FaceId| -> Vec<Vec<Name>> {
        let mut found: Vec<Vec<Name>> = pieces
            .world()
            .face(face)
            .lanes()
            .map(|lane| pieces.entities_on(lane.edge().id()).to_vec())
            .collect();
        found.sort();
        found
    };
    let circle = vec![names[1][0].clone()];
    assert_eq!(on(*disc), vec![circle.clone()]);
    let around = on(*rest);
    assert!(around.contains(&circle), "{around:?}");
    let windows = pieces
        .world()
        .face(*rest)
        .loops()
        .filter(|lp| lp.lanes().all(|lane| pieces.entities_on(lane.edge().id()).is_empty()));
    assert_eq!(windows.count(), 2, "the two windows, no entity on them");
    // The imprint adds the Vertices the sketch's own imprint adds: the circle crosses no Edge, and the image of each
    // rim, a line in the flat, ends on it where it starts.
    let input = part.state_after(hole).expect("computed").world();
    let before = part.state_after(sketch).expect("computed").world();
    assert_eq!(
        vertices(pieces.world()) - vertices(input),
        vertices(own.world()) - vertices(before)
    );
    // The disc of radius 1 on the developable mantle has the area π; each window takes more of the mantle than the
    // disc of the hole, at most by the slope of the mantle at its sides, where the area of the mantle over that of the
    // disc is R / √(R² − r²).
    let (pi, mantle) = (std::f64::consts::PI, 2.0 * std::f64::consts::PI * RADIUS * HEIGHT);
    let window = pi * HOLE * HOLE;
    let slope = RADIUS / pm_numerics::sqrt(RADIUS * RADIUS - HOLE * HOLE);
    let disc_area = area_of(pieces.world(), std::iter::once(*disc));
    assert!((disc_area - pi).abs() <= AREA_AGREEMENT * pi, "{disc_area}");
    let rest_area = area_of(pieces.world(), std::iter::once(*rest));
    let without_windows = mantle - pi;
    assert!(rest_area < without_windows - 2.0 * window, "{rest_area}");
    assert!(rest_area > without_windows - 2.0 * window * slope, "{rest_area}");
}

#[test]
fn a_face_rebuilt_since_the_sketch_lies_under_no_region() {
    // The top keeps its name and its shape but lies on another Surface: the images of the sketch lie on the plane, and
    // no piece of the top lies under a region.
    let (part, sketch, at) = crate::surface_sketch_tests::sketch_on_a_rebuilt_top();
    let pieces = pieces_after(&part, sketch, at);
    assert_eq!(pieces.regions().len(), 2);
    assert!(
        pieces.regions().iter().all(|(_, faces)| faces.is_empty()),
        "{:?}",
        pieces.regions()
    );
}

#[test]
fn a_hole_cut_since_the_sketch_across_a_circle_leaves_each_region_its_piece_wherever_it_crosses() {
    use crate::surface_sketch_tests::circles_on_faces;
    // A hole across the circle at every eighth of its range, on a plane, a cylinder and a sphere: the start of the
    // range of the circle lies inside the Face, on the window and beyond it. Each region keeps its piece, and the
    // pieces tile the Face with the hole. The plane and the cylinder lie flat in closed form, so that a hole cut
    // before the sketch leaves the flat as it is: the piece under each region has the area of the region on the same
    // side of the circle of the same sketch made after the hole. The sphere lies flat strained, and a hole changes its
    // flat.
    for case in circles_on_faces() {
        let mut part = case.part.clone();
        let (sketch, names) = case.sketch(&mut part);
        let own = regions(&part, sketch);
        for (k, through) in case.around(&part, sketch).into_iter().enumerate() {
            let mut after = part.clone();
            let hole = case.hole(&mut after, through);
            let pieces = pieces_after(&after, sketch, hole);
            let input = after.state_after(hole).expect("computed").world();
            let whole = area_of(input, sketch_faces_in(&after, sketch, hole).into_iter());
            let areas: Vec<f64> = pieces
                .regions()
                .iter()
                .map(|(_, faces)| area_of(pieces.world(), faces.iter().copied()))
                .collect();
            let at = (case.surface, k);
            assert!(areas.iter().all(|&a| a > 0.0), "{at:?}: {areas:?}");
            let sum: f64 = areas.iter().sum();
            assert!(
                (sum - whole).abs() <= AREA_AGREEMENT * whole,
                "{at:?}: {areas:?} of {whole}"
            );
            if !case.exact {
                continue;
            }
            let mut before = case.part.clone();
            case.hole(&mut before, through);
            let (made_after, names_after) = case.sketch(&mut before);
            let regions_after = regions(&before, made_after);
            for (region, area) in own.regions().iter().zip(&areas) {
                let side = sides_of(region, &names[1][0]);
                let same = regions_after
                    .regions()
                    .iter()
                    .find(|r| sides_of(r, &names_after[1][0]) == side)
                    .expect("the region on that side");
                let expected = area_of(regions_after.world(), same.faces.iter().map(|&(face, _)| face));
                assert!(
                    (area - expected).abs() <= AREA_AGREEMENT * expected,
                    "{at:?} {side:?}: {area} against {expected}"
                );
            }
        }
    }
}

/// Per region of the Surface Sketch at `sketch`, the area of its own Faces on the Surfaces that Faces of the sketch
/// still lie on in the state after `at`: those of its Faces that kept their Surface.
pub(crate) fn areas_kept(part: &Part, sketch: usize, at: usize) -> Vec<f64> {
    let input = part.state_after(at).expect("computed").world();
    let kept: Vec<&pm_geometry::Surface> = sketch_faces_in(part, sketch, at)
        .into_iter()
        .map(|face| input.face(face).surface())
        .collect();
    let state = part.state_after(sketch).expect("computed");
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    let patches = entry.faces().expect("on Faces").flattening().patches();
    let own = entry.regions_on_faces().expect("on Faces");
    own.regions()
        .iter()
        .map(|region| {
            let on_kept = region
                .faces
                .iter()
                .filter(|&&(_, patch)| kept.contains(&&patches[patch].surface))
                .map(|&(face, _)| face);
            area_of(own.world(), on_kept)
        })
        .collect()
}

#[test]
fn a_face_grown_beyond_the_faces_of_the_sketch_leaves_the_part_beyond_under_no_region() {
    use crate::surface_sketch_tests::{TOP_HOLE, beyond_the_sketch};
    // Lid and side grown across the round deleted between them, the planes of the wall of a slot grown across the
    // round end buried, the top grown across the window closed, a sphere grown across the torus deleted beside it and
    // a cylinder grown across the plane deleted beside it: the boundary of the Faces of the sketch on their Surface
    // bounds the part beyond, which lies under no region. Each region keeps its pieces on the Faces that kept their
    // Surface, with the areas of its own Faces there; the window closed is the part beyond.
    for case in beyond_the_sketch() {
        let pieces = pieces_after(&case.part, case.sketch, case.at);
        let expected = areas_kept(&case.part, case.sketch, case.at);
        let mut under = 0.0;
        for ((name, faces), expected) in pieces.regions().iter().zip(expected) {
            let found = area_of(pieces.world(), faces.iter().copied());
            assert!(
                (found - expected).abs() <= AREA_AGREEMENT * expected,
                "{}, {}: {found} against {expected}",
                case.change,
                name.to_text()
            );
            under += found;
        }
        let input = case.part.state_after(case.at).expect("computed").world();
        let whole = area_of(input, sketch_faces_in(&case.part, case.sketch, case.at).into_iter());
        let beyond = whole - under;
        assert!(beyond > AREA_AGREEMENT * whole, "{}: {beyond} of {whole}", case.change);
        if case.change == "the window closed" {
            let window = std::f64::consts::PI * TOP_HOLE * TOP_HOLE;
            assert!(
                (beyond - window).abs() <= AREA_AGREEMENT * whole,
                "{beyond} against {window}"
            );
        }
    }
}

#[test]
fn a_hole_through_the_node_of_a_closed_curve_cut_since_the_sketch_leaves_each_region_its_piece() {
    use crate::surface_sketch_tests::{AROUND, TOP_HOLE, node_of, sketch_with_a_node, top_hole};
    // A circle with a line ending on it, one edge of the arrangement from that node around to it, and a hole whose rim
    // runs through the node across the circle, on either side of the node along the circle, the line running into the
    // hole or beside it, at every eighth turn: each region keeps its piece, with the area of the region on the same
    // side of the circle of the same sketch made after the hole, as the top lies flat in closed form.
    let block = crate::tests::block().part;
    for k in 0..AROUND {
        let angle = std::f64::consts::TAU * k as f64 / AROUND as f64;
        for side in [1.0, -1.0] {
            let mut part = block.clone();
            let (sketch, names) = sketch_with_a_node(&mut part, angle, side);
            let (node, runs) = node_of(&part, sketch, angle);
            let own = regions(&part, sketch);
            for hole_side in [1.0, -1.0] {
                let through = node + runs * (TOP_HOLE * hole_side);
                let mut after = part.clone();
                let hole = top_hole(&mut after, through);
                let pieces = pieces_after(&after, sketch, hole);
                let mut before = block.clone();
                top_hole(&mut before, through);
                let (made_after, names_after) = sketch_with_a_node(&mut before, angle, side);
                let regions_after = regions(&before, made_after);
                let at = (k, side, hole_side);
                for (region, (_, faces)) in own.regions().iter().zip(pieces.regions()) {
                    let area = area_of(pieces.world(), faces.iter().copied());
                    let side = sides_of(region, &names[1][0]);
                    let same = regions_after
                        .regions()
                        .iter()
                        .find(|r| sides_of(r, &names_after[1][0]) == side)
                        .expect("the region on that side");
                    let expected = area_of(regions_after.world(), same.faces.iter().map(|&(face, _)| face));
                    assert!(
                        (area - expected).abs() <= AREA_AGREEMENT * expected,
                        "{at:?} {side:?}: {area} against {expected}"
                    );
                }
            }
        }
    }
}

#[test]
fn a_region_across_a_join_of_two_faces_on_one_surface_keeps_its_piece_where_one_grew_across_it() {
    use crate::surface_sketch_tests::circle_on_an_old_split;
    // A circle centred on the old split between two bands of one mantle, one band deleted and patched since, so that
    // the other grows across their join: the inner points of the disc lie on the join, between the two Faces of the
    // disc, and decide it. Each region has the area of its own Faces, as the grown band lies on their one Surface.
    let (part, sketch, at) = circle_on_an_old_split();
    let own = regions(&part, sketch);
    let pieces = pieces_after(&part, sketch, at);
    for (region, (name, faces)) in own.regions().iter().zip(pieces.regions()) {
        let found = area_of(pieces.world(), faces.iter().copied());
        let expected = area_of(own.world(), region.faces.iter().map(|&(face, _)| face));
        assert!(
            (found - expected).abs() <= AREA_AGREEMENT * expected,
            "{}: {found} against {expected}",
            name.to_text()
        );
    }
}

#[test]
fn curves_across_a_curved_join_keep_their_pieces_where_the_face_beyond_is_gone() {
    use crate::split_line_tests::{faces_of_solid, split_line};
    use crate::surface_sketch_tests::{delete_patched, middle_of_the_join, sphere_and_torus};
    // A zone of a sphere joined smoothly to a zone of a torus, laid flat by a fit, with a circle about the middle of
    // the join, a line across it and two lines across it, and then the torus deleted and patched, so that the sphere
    // grows across the join: the pieces on either side cross the join at parameters that agree only within the fits.
    // Each region keeps its pieces on the sphere with the areas of its own Faces there, the part beyond lies under no
    // region, and Split Line splits the sphere into a Face under each region and the part beyond.
    let (block, at, faces) = sphere_and_torus();
    let origin = middle_of(&block, at, &faces[0], 0);
    let join = middle_of_the_join(&block, at, &faces, &origin);
    let along = join.normalized().expect("the join lies away from the origin") * ACROSS_THE_JOIN;
    let beside = Vec2::new(-along.y, along.x);
    let mut two = line_edits(join - along + beside, join + along + beside);
    two.extend(line_edits_after(
        two.len(),
        join - along - beside,
        join + along - beside,
    ));
    let sketches = [
        ("a circle", crate::tests::circle(join.x, join.y, ACROSS_THE_JOIN), 2),
        ("a line", line_edits(join - along, join + along), 1),
        ("two lines", two, 1),
    ];
    for (what, edits, adds) in sketches {
        let mut part = block.clone();
        let (sketch, _) = surface_sketch(&mut part, faces.to_vec(), origin, &edits).expect("flat");
        let at = delete_patched(&mut part, vec![faces[1].clone()]);
        let pieces = pieces_after(&part, sketch, at);
        let own = regions(&part, sketch);
        let state = part.state_after(sketch).expect("computed");
        let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
        let patches = entry.faces().expect("on Faces").flattening().patches();
        let mut under = 0.0;
        for (region, (name, found)) in own.regions().iter().zip(pieces.regions()) {
            let on_sphere = region
                .faces
                .iter()
                .filter(|&&(_, patch)| matches!(patches[patch].surface, pm_geometry::Surface::Sphere(_)))
                .map(|&(face, _)| face);
            let expected = area_of(own.world(), on_sphere);
            let area = area_of(pieces.world(), found.iter().copied());
            assert!(
                (area - expected).abs() <= AREA_AGREEMENT * expected,
                "{what}, {}: {area} against {expected}",
                name.to_text()
            );
            under += area;
        }
        let input = part.state_after(at).expect("computed").world();
        let sphere = area_of(input, sketch_faces_in(&part, sketch, at).into_iter());
        assert!(sphere - under > AREA_AGREEMENT * sphere, "{what}: {under} of {sphere}");
        let before = faces_of_solid(&part, at);
        let split = split_line(&mut part, sketch).unwrap_or_else(|e| panic!("{what}: {e:?}"));
        assert_eq!(faces_of_solid(&part, split), before + adds, "{what}");
    }
}

/// How far the curves of [`curves_across_a_curved_join_keep_their_pieces_where_the_face_beyond_is_gone`] reach on
/// either side of the join.
const ACROSS_THE_JOIN: f64 = 1.5;

#[test]
fn a_closed_curve_across_a_join_keeps_its_pieces_whichever_side_of_it_the_curve_starts_on() {
    use crate::split_line_tests::{faces_of_solid, split_line};
    use crate::surface_sketch_tests::{ROUND, delete_patched, middle_of_the_join, rounded_block, sphere_and_torus};
    use crate::tests::{circle, ellipse_about};
    // Closed curves without nodes across a join of two Faces of a sketch, the second of which is deleted since and its
    // hole patched, so that the first grows across the join: the lid of a block across its plane join with a round, and
    // a zone of a sphere across its curved join with a zone of a torus. A circle starts on the Face that grows or on
    // the Face deleted; an ellipse across the join is taken from either end of its major axis. A closed curve is taken
    // from where it is first cut, and the two pieces that meet there end on the join, each on its side. Each region
    // keeps the area of its own Faces on the Surfaces still there, the part beyond lies under no region, the ellipse
    // gives the same pieces from either end, and Split Line adds the Faces under the regions and the parts beyond.
    //
    // Per sketch of edits on `faces` of `part` from `origin`, with the number of Faces Split Line adds: the areas of
    // the pieces under its regions after the second Face is deleted and patched, each checked as above.
    let check = |part: &Part, faces: &[Reference], origin: SurfacePlace, cases: Vec<(&str, Vec<SketchEdit>, usize)>| {
        let mut found = Vec::new();
        for (what, edits, adds) in cases {
            let mut part = part.clone();
            let (sketch, _) = surface_sketch(&mut part, faces.to_vec(), origin, &edits).expect("flat");
            let deleted = delete_patched(&mut part, vec![faces[1].clone()]);
            let pieces = pieces_after(&part, sketch, deleted);
            let expected = areas_kept(&part, sketch, deleted);
            let areas: Vec<f64> = pieces
                .regions()
                .iter()
                .map(|(_, faces)| area_of(pieces.world(), faces.iter().copied()))
                .collect();
            for ((area, expected), (name, _)) in areas.iter().zip(&expected).zip(pieces.regions()) {
                assert!(
                    (area - expected).abs() <= AREA_AGREEMENT * expected,
                    "{what}, {}: {area} against {expected}",
                    name.to_text()
                );
            }
            let input = part.state_after(deleted).expect("computed").world();
            let whole = area_of(input, sketch_faces_in(&part, sketch, deleted).into_iter());
            let beyond = whole - areas.iter().sum::<f64>();
            assert!(beyond > AREA_AGREEMENT * whole, "{what}: {beyond} of {whole}");
            let before = faces_of_solid(&part, deleted);
            let split = split_line(&mut part, sketch).unwrap_or_else(|e| panic!("{what}: {e:?}"));
            assert_eq!(faces_of_solid(&part, split), before + adds, "{what}");
            found.push(areas);
        }
        found
    };
    let same = |what: &str, a: &[f64], b: &[f64]| {
        for (x, y) in a.iter().zip(b) {
            assert!((x - y).abs() <= AREA_AGREEMENT * x, "{what}: {x} against {y}");
        }
    };
    // From the middle of the round the lid lies toward +x in the flat, beyond its join a quarter of the round away; a
    // circle starts at its point toward +x. Lid and side each split into the part under the curve, the part beside it
    // and the part beyond.
    let (block, at, faces) = rounded_block(ROUND);
    let origin = middle_of(&block, at, &faces[1], 1);
    let r = ON_THE_ROUND;
    let join = Vec2::new(std::f64::consts::FRAC_PI_4 * ROUND, 0.0);
    let (across, along) = (
        Vec2::new(ELLIPSE_ON_THE_BLOCK.0, 0.0),
        Vec2::new(0.0, ELLIPSE_ON_THE_BLOCK.1),
    );
    let cases = vec![
        ("the circle about the round", circle(0.0, 0.0, r), 4),
        ("the circle from the lid", circle(r, 0.0, r), 3),
        ("the circle from the round", circle(-r, 0.0, r), 3),
        ("the ellipse from the lid", ellipse_about(join, across, along), 3),
        ("the ellipse from the round", ellipse_about(join, -across, along), 3),
    ];
    let found = check(&block, &faces, origin, cases);
    same("the ellipse across the join of the lid", &found[3], &found[4]);
    // The sphere splits into the part under the curve, the part beside it and the part beyond.
    let (zones, at, faces) = sphere_and_torus();
    let origin = middle_of(&zones, at, &faces[0], 0);
    let join = middle_of_the_join(&zones, at, &faces, &origin);
    let toward = join.normalized().expect("the join lies away from the origin");
    let (across, along) = (
        toward * ELLIPSE_ON_THE_ZONES.0,
        Vec2::new(-toward.y, toward.x) * ELLIPSE_ON_THE_ZONES.1,
    );
    let circle_from = |offset: f64, radius: f64| {
        let center = join + toward * offset;
        circle(center.x, center.y, radius)
    };
    let [(sphere_offset, sphere_radius), (torus_offset, torus_radius)] = CIRCLES_ON_THE_ZONES;
    let cases = vec![
        (
            "the circle from the sphere",
            circle_from(sphere_offset, sphere_radius),
            2,
        ),
        ("the circle from the torus", circle_from(torus_offset, torus_radius), 2),
        ("the ellipse from the sphere", ellipse_about(join, -across, along), 2),
        ("the ellipse from the torus", ellipse_about(join, across, along), 2),
    ];
    let found = check(&zones, &faces, origin, cases);
    same("the ellipse across the curved join", &found[2], &found[3]);
}

/// The radius of the circles on the block of
/// [`a_closed_curve_across_a_join_keeps_its_pieces_whichever_side_of_it_the_curve_starts_on`]: more than half the
/// width of the round, so that the circle about its middle crosses both its joins, and one about the point as far
/// toward the lid or the side crosses one of them.
const ON_THE_ROUND: f64 = 2.0;

/// The semi-axes of the ellipse about the middle of the join of the lid and the round of
/// [`a_closed_curve_across_a_join_keeps_its_pieces_whichever_side_of_it_the_curve_starts_on`]: across the join, less
/// than the width of the round, and along it.
const ELLIPSE_ON_THE_BLOCK: (f64, f64) = (1.2, 1.0);

/// The circles across the join of the sphere and the torus of
/// [`a_closed_curve_across_a_join_keeps_its_pieces_whichever_side_of_it_the_curve_starts_on`], one starting on the
/// sphere and one on the torus: the offset of the centre from the middle of the join toward the torus, and the radius.
/// Each crosses the join and nothing else: the torus reaches a sixth of the circumference of its tube beyond the join,
/// about 1.05, and the join bends toward the sphere on either side of its middle, so that the start of a circle, beside
/// its centre along the join, lies toward the torus from the join where the centre lies on it.
const CIRCLES_ON_THE_ZONES: [(f64, f64); 2] = [(-0.5, 1.0), (0.35, 0.55)];

/// The semi-axes of the ellipse about the middle of the join of the sphere and the torus of
/// [`a_closed_curve_across_a_join_keeps_its_pieces_whichever_side_of_it_the_curve_starts_on`]: across the join, short
/// of the end of the torus, and along it.
const ELLIPSE_ON_THE_ZONES: (f64, f64) = (0.45, 0.3);
