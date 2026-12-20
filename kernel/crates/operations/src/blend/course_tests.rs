//! Tests of the courses of a cross section along a run: places on the run, the section of an edge, the controls that
//! coincide or lie off the run, and the band of a course around a closed run.

use std::collections::BTreeSet;
use std::f64::consts::{PI, TAU};
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{BlendSection, CurveEval, Frame, Law, PCurveEval, Surface, SurfaceEval};
use pm_naming::{Name, Token};
use pm_numerics::{Box2, LINEAR_RESOLUTION, MAX_LOCAL_TOL, Vec2, Vec3, atan2, cos, sin, sqrt};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BlendKind, BodyId, EdgeId, FaceId, VertexId, World};

use super::*;
use crate::blend_tests::{block_with_two_top_edges, controls, creased_bands};
use crate::boolean_tests::{column_on, name_all};
use crate::local::tests::blended_with;
use crate::prelude::*;
use crate::{CONVEXITY_SAMPLES, SkinCell};

/// The run of the two top edges of [`block_with_two_top_edges`], from x = 0 over the corner to (20, 10, 5).
fn run_of_two_edges(world: &World, [a, b]: [EdgeId; 2], [p0, corner, _]: [VertexId; 3]) -> Run {
    let along = |e: EdgeId, from: VertexId| world.edge(e).start().is_some_and(|v| v.id() == from);
    Run::new(world, vec![(a, along(a, p0)), (b, along(b, corner))], false).expect("lines have a length")
}

/// The controls of `controls` placed on `run`, with the vertices of the run as anchors.
fn placed(world: &World, run: &Run, controls: &[Control]) -> Result<(Vec<Placed>, BTreeSet<usize>), BlendError> {
    let refs = |index| ControlRef {
        spec: 0,
        course: CourseKind::Size,
        index,
    };
    let mut found = BTreeSet::new();
    let anchors = run.vertices(world);
    let places = places_on(world, run, controls, (refs, &anchors), &mut found)?;
    Ok((places, found))
}

#[test]
fn places_lie_on_the_run_at_their_arc_length() {
    let (world, edges, vertices) = block_with_two_top_edges();
    let run = run_of_two_edges(&world, edges, vertices);
    assert!((run.length() - 30.0).abs() < 1e-9);
    // The vertices at 0, at the corner after the first edge, and at the end.
    let at = |place: ControlPlace| run.place_of(&world, &place).expect("lines have a length").map(|p| p.s);
    for (v, s) in vertices.iter().zip([0.0, 20.0, 30.0]) {
        let found = at(ControlPlace::Vertex(*v)).expect("a vertex of the run");
        assert!((found - s).abs() < 1e-9, "{found} for {s}");
    }
    // A place inside the second edge, a quarter of its length from the corner.
    let inside = ControlPlace::Along {
        path: vec![edges[1]],
        from: Some(vertices[1]),
        fraction: 0.25,
    };
    let s = at(inside.clone()).expect("on the run");
    assert!((s - 22.5).abs() < 1e-9, "{s}");
    let place = run.place_of(&world, &inside).expect("a length").expect("on the run");
    assert_eq!(place.edge, edges[1]);
    let (edge, t) = inside.inside_edge(&world).expect("a length").expect("inside an edge");
    assert_eq!(Some(t), place.inside);
    assert!(world.edge(edge).curve().eval(t).dist(Vec3::new(20.0, 2.5, 5.0)) < 1e-9);
    // Measured from the other end of the edge, the same fraction lies elsewhere.
    let from_far = ControlPlace::Along {
        path: vec![edges[1]],
        from: Some(vertices[2]),
        fraction: 0.25,
    };
    assert!((at(from_far).expect("on the run") - 27.5).abs() < 1e-9);
}

#[test]
fn a_place_on_a_referenced_edge_split_in_two_is_measured_along_both_pieces() {
    // The run of both edges stands for the pieces of one edge: a place at 0.8 of the path of 30 from x = 0 lies 4
    // into the second piece.
    let (world, edges, vertices) = block_with_two_top_edges();
    let run = run_of_two_edges(&world, edges, vertices);
    let place = ControlPlace::Along {
        path: edges.to_vec(),
        from: Some(vertices[0]),
        fraction: 0.8,
    };
    let found = run.place_of(&world, &place).expect("a length").expect("on the run");
    assert_eq!(found.edge, edges[1]);
    assert!((found.s - 24.0).abs() < 1e-9, "{}", found.s);
}

#[test]
fn a_place_off_the_run_has_no_place_on_it() {
    let (world, edges, vertices) = block_with_two_top_edges();
    let run = Run::new(&world, vec![(edges[0], true)], false).expect("a length");
    assert!(
        run.place_of(&world, &ControlPlace::Vertex(vertices[2]))
            .expect("a length")
            .is_none()
    );
    let beyond = ControlPlace::Along {
        path: vec![edges[1]],
        from: Some(vertices[1]),
        fraction: 0.5,
    };
    assert!(run.place_of(&world, &beyond).expect("a length").is_none());
    // Placing such controls finds none of them: the blend reports the control as off its run.
    let (places, found) = placed(&world, &run, &controls(&[ControlPlace::Vertex(vertices[2])], &[1.0]))
        .expect("nothing to measure fails");
    assert!(places.is_empty() && found.is_empty());
}

#[test]
fn the_course_is_held_beyond_the_outermost_places_and_varies_between_them() {
    let (world, edges, vertices) = block_with_two_top_edges();
    let run = run_of_two_edges(&world, edges, vertices);
    // 1 at the corner, 3 at the far end; the first edge lies before the first place.
    let course = controls(
        &[ControlPlace::Vertex(vertices[1]), ControlPlace::Vertex(vertices[2])],
        &[1.0, 3.0],
    );
    let (places, _) = placed(&world, &run, &course).expect("placed");
    let values: Vec<(f64, f64)> = places.iter().map(|p| (p.place.s, p.value)).collect();
    let section = Arc::new(BlendSection::circular(Law::Constant(2.0)));
    let straight = run.course(&values, Transition::Straight).expect("controls");
    let first = run.section_of(&section, (Some(&straight), None), (0.0, 20.0), true);
    assert_eq!(first.constant_size(), Some(1.0));
    let second = run.section_of(&section, (Some(&straight), None), (20.0, 30.0), true);
    assert_eq!(second.min_size(), 1.0);
    assert_eq!(second.max_size(), 3.0);
    assert!((second.at(0.5).max_size() - 2.0).abs() < 1e-12);
    // Smooth: the same ends, the cubic between them.
    let smooth = run.course(&values, Transition::Smooth).expect("controls");
    let smooth = run.section_of(&section, (Some(&smooth), None), (20.0, 30.0), true);
    assert!((smooth.at(0.25).max_size() - (1.0 + 2.0 * (3.0 * 0.0625 - 2.0 * 0.015625))).abs() < 1e-12);
}

#[test]
fn every_edge_records_the_course_of_its_run_and_its_part_and_builds_with_its_polynomial() {
    let (world, edges, vertices) = block_with_two_top_edges();
    let run = run_of_two_edges(&world, edges, vertices);
    // 1 at the corner, 3 at the far end, the run 30 long: the corner at the share 2/3.
    let course = controls(
        &[ControlPlace::Vertex(vertices[1]), ControlPlace::Vertex(vertices[2])],
        &[1.0, 3.0],
    );
    let (places, _) = placed(&world, &run, &course).expect("placed");
    let values: Vec<(f64, f64)> = places.iter().map(|p| (p.place.s, p.value)).collect();
    let straight = run.course(&values, Transition::Straight).expect("controls");
    let shares: Vec<(f64, f64)> = straight.samples().iter().map(|s| (s.at, s.value)).collect();
    assert_eq!(shares, vec![(20.0 / 30.0, 1.0), (1.0, 3.0)]);
    assert!(!straight.is_closed());
    let section = Arc::new(BlendSection::circular(Law::Constant(2.0)));
    // Both edges record the one course and the shares at their ends, also the first, where the course is held.
    for (ends, shares) in [((0.0, 20.0), (0.0, 20.0 / 30.0)), ((20.0, 30.0), (20.0 / 30.0, 1.0))] {
        let recorded = run.section_of(&section, (Some(&straight), None), ends, true);
        let [Some(size), None] = recorded.laws() else {
            panic!("a circle records its size alone");
        };
        let (of, f0, f1) = size.of_run().expect("the part of the course of the run");
        assert!(Arc::ptr_eq(of, &straight));
        assert_eq!((f0, f1), shares);
        let built = BlendSection::polynomial(&recorded);
        assert!(!built.records_a_run());
        for fraction in [0.0, 0.3, 1.0] {
            assert_eq!(built.at(fraction), recorded.at(fraction));
        }
    }
    // Without a course the section of the spec holds.
    assert!(Arc::ptr_eq(
        &run.section_of(&section, (None, None), (0.0, 20.0), true),
        &section
    ));
    assert!(run.course(&[], Transition::Straight).is_none());
}

#[test]
fn two_edges_give_the_same_value_at_their_common_vertex_exactly() {
    let (world, edges, vertices) = block_with_two_top_edges();
    let run = run_of_two_edges(&world, edges, vertices);
    // From 1 at x = 0 to 4 at the far end: the corner lies inside the stretch.
    let course = controls(
        &[ControlPlace::Vertex(vertices[0]), ControlPlace::Vertex(vertices[2])],
        &[1.0, 4.0],
    );
    let (places, _) = placed(&world, &run, &course).expect("placed");
    let values: Vec<(f64, f64)> = places.iter().map(|p| (p.place.s, p.value)).collect();
    let section = Arc::new(BlendSection::circular(Law::Constant(1.0)));
    let corner = run.arc_length_at(edges[0], 1.0);
    assert_eq!(corner, run.arc_length_at(edges[1], 0.0));
    let straight = run.course(&values, Transition::Straight).expect("controls");
    let first = run.section_of(&section, (Some(&straight), None), (0.0, corner), true);
    let second = run.section_of(&section, (Some(&straight), None), (corner, 30.0), true);
    assert_eq!(first.at(1.0).max_size(), second.at(0.0).max_size());
    assert!((first.at(1.0).max_size() - 3.0).abs() < 1e-12);
}

#[test]
fn places_within_the_minimum_size_are_one_and_coincide_with_different_values() {
    let (world, edges, vertices) = block_with_two_top_edges();
    let run = run_of_two_edges(&world, edges, vertices);
    let near = ControlPlace::Along {
        path: vec![edges[0]],
        from: Some(vertices[0]),
        fraction: 1e-12,
    };
    // The same value: one control, at the vertex.
    let same = controls(&[ControlPlace::Vertex(vertices[0]), near.clone()], &[2.0, 2.0]);
    let (places, found) = placed(&world, &run, &same).expect("one place");
    assert_eq!(places.len(), 1);
    assert_eq!(places[0].place.vertex, Some(vertices[0]));
    assert_eq!(found, BTreeSet::from([0, 1]));
    // Different values there: they coincide.
    let different = controls(&[ControlPlace::Vertex(vertices[0]), near], &[2.0, 3.0]);
    assert!(matches!(
        placed(&world, &run, &different),
        Err(BlendError::ControlsCoincide(a, b)) if a.index == 0 && b.index == 1
    ));
}

#[test]
fn a_value_of_zero_is_not_supported_in_stage_one() {
    let (world, edges, vertices) = block_with_two_top_edges();
    let run = run_of_two_edges(&world, edges, vertices);
    let course = controls(
        &[ControlPlace::Vertex(vertices[0]), ControlPlace::Vertex(vertices[2])],
        &[0.0, 1.0],
    );
    assert!(matches!(
        placed(&world, &run, &course),
        Err(BlendError::Unsupported(BlendUnsupported::RunOut(_)))
    ));
}

#[test]
fn the_edge_of_a_cross_section_is_smooth_only_where_its_two_bands_are_tangent() {
    // One edge of the block, 20 long, with a course through a place in its middle. Between two perpendicular planes the
    // section at x lies in the plane across the edge, and where the radius grows by r′ per length the band leans in its
    // middle by atan(r′ · (√2 − 1)) against the edge. Straight from 1 to 2 and back the rate turns over at the place
    // (±0.1): the two bands open by twice that angle there and agree at both contact points. A course of one rate
    // through the place, or one that is stationary there, has no crease. A course of one value through the place has
    // the arc of one ball on both sides, whose flag is set without a measurement; their joint is exact, the quarter
    // cylinder about the edge on both sides, so the measurement gives the same. The flag agrees with the measurement
    // on every course.
    let opening = |values: [f64; 3], how: Transition| {
        let (mut world, [edge, _], [first, corner, _]) = block_with_two_top_edges();
        let body = world.edge(edge).faces().next().expect("a face").body().id();
        let places = [
            ControlPlace::Vertex(first),
            ControlPlace::Along {
                path: vec![edge],
                from: Some(first),
                fraction: 0.5,
            },
            ControlPlace::Vertex(corner),
        ];
        let courses = SectionCourses {
            size: controls(&places, &values),
            rho: Vec::new(),
            transition: how,
        };
        blended_with(
            &mut world,
            body,
            &[edge],
            BlendSection::circular(Law::Constant(1.0)),
            &courses,
        );
        let between = world
            .body(body)
            .edges()
            .find(|e| e.lanes().count() == 2 && e.faces().all(|f| f.blend().is_some()))
            .expect("the edge of the cross section at the place");
        let lanes: Vec<_> = between.lanes().collect();
        let angle = |t: f64| {
            let [a, b] = [0, 1].map(|k| lanes[k].face().normal(lanes[k].pcurve().eval(t)));
            a.angle(b)
        };
        let (t0, t1) = (between.t0(), between.t1());
        let measured = between.joins_smoothly_along(CONVEXITY_SAMPLES);
        let angles = [angle(t0), angle((t0 + t1) / 2.0), angle(t1)];
        assert_eq!(between.is_smooth(), measured, "{values:?} {how:?}: {angles:?}");
        let one_ball = between.faces().all(
            |face| matches!(face.blend(), Some(BlendKind::Section(section, _)) if section.constant_size().is_some()),
        );
        (between.is_smooth(), one_ball, angles)
    };
    let (smooth, one_ball, [start, middle, end]) = opening([1.0, 2.0, 1.0], Transition::Straight);
    assert!(!one_ball);
    let expected = 2.0 * atan2(0.1 * (sqrt(2.0) - 1.0), 1.0);
    assert!(!smooth, "the bands open by {middle} in the middle");
    assert!((middle - expected).abs() < 1e-6, "{middle} against {expected}");
    assert!(
        start < 1e-6 && end < 1e-6,
        "tangent at both contact points: {start} and {end}"
    );
    for (values, how, by_construction) in [
        ([1.0, 1.5, 2.0], Transition::Straight, false),
        ([1.0, 2.0, 1.0], Transition::Smooth, false),
        ([1.0, 1.0, 1.0], Transition::Straight, true),
    ] {
        let (smooth, one_ball, angles) = opening(values, how);
        assert_eq!(one_ball, by_construction, "{values:?} {how:?}");
        assert!(smooth, "{values:?} {how:?}: {angles:?}");
    }
}

/// The creased bands of [`creased_bands`] offset outwards by `distance`. With the world, the new edge of the crease, its
/// parameter in the middle, the images of the middle of the old edge under the two bands, and the surfaces of the
/// bands with the places of the middle on them.
fn creased_bands_offset(distance: f64) -> (World, EdgeId, f64, Vec<Vec3>, Vec<(Surface, Vec2)>) {
    let (mut world, body, between) = creased_bands();
    let between = world.edge(between);
    let middle = 0.5 * (between.t0() + between.t1());
    let (images, bands) = between
        .lanes()
        .map(|lane| {
            let uv = lane.pcurve().eval(middle);
            let surface = lane.face().surface().clone();
            (
                surface.eval(uv.x, uv.y) + lane.face().normal(uv) * distance,
                (surface, uv),
            )
        })
        .unzip();
    let between = between.id();
    name_all(&mut world);
    let faces: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
    let feature = Name::numbered(None, Token::Extrude, 9);
    let skins = world
        .offset_faces(&faces, distance, |cell| match cell {
            SkinCell::Body => Name::numbered(None, Token::Body, 9),
            SkinCell::Face(_, source) => Name::created(feature.clone(), Token::Face, vec![source.clone()]),
            SkinCell::Step(_, source) => {
                Name::created(feature.clone(), Token::Side, source.into_iter().cloned().collect())
            }
        })
        .expect("the faces have a skin");
    let [skin] = skins.as_slice() else {
        panic!("the faces of one shell have one skin, not {}", skins.len());
    };
    let (body, new) = (
        skin.body,
        skin.edges
            .iter()
            .find(|&&(old, _)| old == between)
            .map(|&(_, new)| new)
            .expect("the image of the edge"),
    );
    name_all(&mut world);
    assert_eq!(world.deep_check(Some(body)), vec![], "the full check");
    (world, new, middle, images, bands)
}

#[test]
fn the_skin_of_two_creased_bands_keeps_the_edge_between_them_as_its_image() {
    // Offset by 0.1, the image of the edge under either band lies off the offset of the other by about
    // 0.1 · (1 − cos 0.083) = 3.4·10⁻⁴ in its middle, within what an edge holds (MAX_LOCAL_TOL, 10⁻³), and the images of
    // its ends agree: the new edge is the image under one band, through the image of the middle of the old edge within
    // the linear resolution, while the offsets cross 0.1 · tan(0.083 / 2) = 0.0041 from it.
    let (world, new, middle, images, _) = creased_bands_offset(0.1);
    let new = world.edge(new);
    let at = new.curve().eval(middle);
    assert!(
        images.iter().any(|image| image.dist(at) < LINEAR_RESOLUTION),
        "{at:?} against the images {images:?}"
    );
    assert!(new.tolerance() <= MAX_LOCAL_TOL, "{}", new.tolerance());
}

#[test]
fn the_skin_of_two_creased_bands_cuts_the_edge_between_them_where_the_image_lies_off_by_more_than_an_edge_holds() {
    // Offset by 0.5, the image lies off the other offset by about 0.5 · (1 − cos 0.083) = 1.7·10⁻³ in the middle,
    // beyond what an edge holds, though the crease closes at its ends: the plan does not hold the image, and the new
    // edge is where the offsets cross, 0.5 · tan(0.083 / 2) = 0.021 from either image, at the distance from both bands.
    let distance = 0.5;
    let (world, new, middle, images, bands) = creased_bands_offset(distance);
    let new = world.edge(new);
    let at = new.curve().eval(middle);
    let off = 0.5 * distance * 0.083;
    for image in &images {
        assert!(
            (image.dist(at) - off).abs() < 0.1 * off,
            "{at:?} against the image {image:?}"
        );
    }
    for (surface, uv) in &bands {
        let domain = surface.domain(Box2::unbounded()).range;
        let foot = surface
            .foot(at, *uv, domain, LINEAR_RESOLUTION)
            .expect("a foot on the band");
        let from = surface.eval(foot.x, foot.y).dist(at);
        assert!(
            (from - distance).abs() <= new.tolerance(),
            "{from} from a band, the tolerance {}",
            new.tolerance()
        );
    }
    assert!(new.tolerance() <= MAX_LOCAL_TOL, "{}", new.tolerance());
}

#[test]
fn a_course_without_controls_is_constant_and_its_largest_size_is_the_largest_value() {
    let section = BlendSection::circular(Law::Constant(2.0));
    assert!(SectionCourses::default().is_constant());
    assert_eq!(SectionCourses::default().largest_size(&section), 2.0);
    let (_, _, vertices) = block_with_two_top_edges();
    let courses = SectionCourses {
        size: controls(
            &[ControlPlace::Vertex(vertices[0]), ControlPlace::Vertex(vertices[2])],
            &[1.0, 5.0],
        ),
        ..SectionCourses::default()
    };
    assert!(!courses.is_constant());
    assert_eq!(courses.largest_size(&section), 5.0);
}

#[test]
fn an_edge_over_the_place_where_a_closed_run_closes_ends_a_run_further() {
    let (world, edges, _) = block_with_two_top_edges();
    // The first top edge, 20 long, as a closed run of its own: only its shares matter here.
    let closed = Run::new(&world, vec![(edges[0], true)], true).expect("a length");
    // Along the run from 15 over the place where it closes to 5: the end a run further, at the share of the place 5
    // plus one run, to the last bit; against the run from 5 back to 15 a run before.
    assert_eq!(closed.part_shares((15.0, 5.0), true), (0.75, 5.0 / 20.0 + 1.0));
    assert_eq!(closed.part_shares((5.0, 15.0), false), (0.25, 15.0 / 20.0 - 1.0));
    // Inside the run, and at its end, the shares as they are.
    assert_eq!(closed.part_shares((5.0, 15.0), true), (0.25, 0.75));
    assert_eq!(closed.part_shares((15.0, 20.0), true), (0.75, 1.0));
    assert_eq!(closed.part_shares((20.0, 15.0), false), (1.0, 0.75));
    // From the one control place around back to it: the whole run.
    assert_eq!(closed.part_shares((8.0, 8.0), true), (0.4, 1.4));
    // An open run takes the shares as they are, against it too.
    let open = Run::new(&world, vec![(edges[0], true)], false).expect("a length");
    assert_eq!(open.part_shares((15.0, 5.0), false), (0.75, 0.25));
}

/// The radius of the column whose top rim the tests of a closed run round.
const COLUMN_RADIUS: f64 = 10.0;

/// The height of that column.
const COLUMN_HEIGHT: f64 = 20.0;

/// The smallest radius of the controls of the tests.
const SMALLEST_CONTROL: f64 = 1.0;

/// The largest radius of the controls of the tests.
const LARGEST_CONTROL: f64 = 3.0;

/// A bound on the area of a band of the tests: 2π·R around by a quarter circle of the largest radius across.
const BAND_AREA: f64 = TAU * COLUMN_RADIUS * PI / 2.0 * LARGEST_CONTROL;

/// How far the volume of a band may lie from that of the same band built otherwise, or from its volume by hand: the
/// surface of a varying band is fitted within the linear resolution over its area.
const BAND_VOLUME: f64 = BAND_AREA * LINEAR_RESOLUTION;

/// The column of [`COLUMN_RADIUS`] about the z axis from z = 0 up [`COLUMN_HEIGHT`], whose circle starts at the angle
/// `start` about the z axis, and its top rim, a ring edge.
fn column_from(world: &mut World, start: f64) -> (BodyId, EdgeId) {
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::new(cos(start), sin(start), 0.0)).expect("not parallel");
    let body = column_on(world, 1, frame, COLUMN_RADIUS, COLUMN_HEIGHT);
    name_all(world);
    let rim = world
        .body(body)
        .edges()
        .find(|e| e.is_ring() && e.curve().eval(e.t0()).z > COLUMN_HEIGHT / 2.0)
        .map(|e| e.id())
        .expect("the top rim");
    (body, rim)
}

/// The point of the top rim at the angle `angle` about the z axis.
fn on_rim(angle: f64) -> Vec3 {
    Vec3::new(COLUMN_RADIUS * cos(angle), COLUMN_RADIUS * sin(angle), COLUMN_HEIGHT)
}

/// The top rim of [`column_from`] made a closed edge with one vertex at the angle `angle`: the same curve, the run
/// closed at that vertex.
fn with_vertex(world: &mut World, rim: EdgeId, angle: f64) -> VertexId {
    let edge = world.edge(rim);
    let (t, _) = edge.curve().project(on_rim(angle), edge.t0(), edge.t1());
    let vertex = world.add_vertex(on_rim(angle), None, None);
    world.split_edge(rim, t, vertex);
    vertex
}

/// The fraction of the arc length of `edge` from the start of its range to its point at the angle `angle`.
fn fraction_at(world: &World, edge: EdgeId, angle: f64) -> f64 {
    let e = world.edge(edge);
    let (t, _) = e.curve().project(on_rim(angle), e.t0(), e.t1());
    e.curve()
        .length_share(e.t0(), e.t1(), t)
        .expect("a circle has a length")
}

/// The courses of the radii `controls` (an angle about the z axis with a radius each) on the rim `edge` by `how`,
/// measured from the start of its range on a ring, from `from` on a closed edge with a vertex: a control at `from` is
/// that vertex.
fn around(
    world: &World,
    edge: EdgeId,
    from: Option<VertexId>,
    controls: &[(f64, f64)],
    how: Transition,
) -> SectionCourses {
    let size = controls
        .iter()
        .map(|&(angle, value)| {
            let at_vertex = from.filter(|&v| world.vertex(v).point().coincides(on_rim(angle), 1e-9));
            let place = match at_vertex {
                Some(v) => ControlPlace::Vertex(v),
                None => ControlPlace::Along {
                    path: vec![edge],
                    from,
                    fraction: fraction_at(world, edge, angle),
                },
            };
            Control { place, value }
        })
        .collect();
    SectionCourses {
        size,
        rho: Vec::new(),
        transition: how,
    }
}

/// What a band is measured by: the volume, the area and the centroid of its body, its number of blend faces, and the
/// numbers of edges and vertices of its body.
#[derive(Debug)]
struct Measured {
    volume: f64,
    area: f64,
    centroid: Vec3,
    faces: usize,
    edges: usize,
    vertices: usize,
}

impl Measured {
    /// The measures of `body`.
    fn of(world: &World, body: BodyId) -> Measured {
        let b = world.body(body);
        let mass = b.mass_properties(1e-9).expect("converges");
        Measured {
            volume: mass.volume,
            area: b.faces().map(|f| f.area().expect("converges")).sum(),
            centroid: mass.centroid,
            faces: b.faces().filter(|f| f.blend().is_some()).count(),
            edges: b.edges().count(),
            vertices: b.vertices().count(),
        }
    }

    /// Whether `self` and `other` are the same body up to the fit of the band, the faces aside: the volumes within
    /// [`BAND_VOLUME`]; the areas within the area of the band times its largest curvature times the linear
    /// resolution, by which a surface that far off changes its area; the first moments within the volume bound times
    /// the largest lever in the column.
    fn same(&self, other: &Measured) -> bool {
        (self.volume - other.volume).abs() < BAND_VOLUME
            && (self.area - other.area).abs() < BAND_AREA / SMALLEST_CONTROL * LINEAR_RESOLUTION
            && self.centroid.dist(other.centroid) * self.volume < BAND_VOLUME * (COLUMN_RADIUS + COLUMN_HEIGHT)
    }
}

/// The column started at `start`, its top rim with a vertex at the angle `vertex` where given, rounded by the course
/// `controls` (angles with radii) by `how`, measured; it passes the full check.
fn rounded(start: f64, vertex: Option<f64>, controls: &[(f64, f64)], how: Transition) -> Measured {
    let mut world = World::new();
    let (body, rim) = column_from(&mut world, start);
    let from = vertex.map(|angle| with_vertex(&mut world, rim, angle));
    let courses = around(&world, rim, from, controls, how);
    blended_with(
        &mut world,
        body,
        &[rim],
        BlendSection::circular(Law::Constant(1.0)),
        &courses,
    );
    name_all(&mut world);
    assert_eq!(world.deep_check(Some(body)), vec![], "the full check");
    Measured::of(&world, body)
}

/// The volume of the column with its top rim rounded by the straight course of `controls` (angles ascending in
/// [0, 2π) with radii) around it, by hand. Every cross section lies in the plane through the axis at its angle; the
/// spandrel of radius r there has the area k·r², k = 1 − π/4, and its centroid at R − r + r / (6k) from the axis, so it
/// removes k·R·r² + (1/6 − k)·r³ per radian (Pappus). Over a stretch on which r runs from a to b over the angle Δ,
/// ∫r² = Δ·(a² + ab + b²)/3 and ∫r³ = Δ·(a + b)·(a² + b²)/4; the last stretch runs on to the first control a turn
/// further, the whole turn for one control.
fn by_hand(controls: &[(f64, f64)]) -> f64 {
    let k = 1.0 - PI / 4.0;
    let n = controls.len();
    let removed: f64 = (0..n)
        .map(|i| {
            let ((from, a), (to, b)) = (controls[i], controls[(i + 1) % n]);
            let delta = if i + 1 == n { to + TAU - from } else { to - from };
            let squares = delta * (a * a + a * b + b * b) / 3.0;
            let cubes = delta * (a + b) * (a * a + b * b) / 4.0;
            k * COLUMN_RADIUS * squares + (1.0 / 6.0 - k) * cubes
        })
        .sum();
    PI * COLUMN_RADIUS * COLUMN_RADIUS * COLUMN_HEIGHT - removed
}

/// The sets of control places around the rim the tests take, angles ascending with radii: one, two symmetric, three
/// and five asymmetric.
fn sets() -> [Vec<(f64, f64)>; 4] {
    [
        vec![(1.0, 2.0)],
        vec![(PI / 2.0, 1.0), (3.0 * PI / 2.0, 3.0)],
        vec![(0.7, 1.0), (2.2, 2.5), (4.4, 1.5)],
        vec![(0.3, 1.0), (1.9, 2.5), (2.8, 1.5), (4.4, 3.0), (5.3, 2.0)],
    ]
}

#[test]
fn a_ring_with_one_control_place_is_the_constant_round_of_its_value() {
    // The ring split at its one place into a closed edge, one face around: the round of the radius 2 all around.
    let varying = rounded(0.0, None, &sets()[0], Transition::Straight);
    let mut world = World::new();
    let (body, rim) = column_from(&mut world, 0.0);
    blended_with(
        &mut world,
        body,
        &[rim],
        BlendSection::circular(Law::Constant(2.0)),
        &SectionCourses::default(),
    );
    let constant = Measured::of(&world, body);
    assert!(varying.same(&constant), "{varying:?} against {constant:?}");
    assert_eq!((varying.faces, constant.faces), (1, 1));
    // The cross section at the place joins the face to itself and separates nothing: three ring edges, no vertex.
    assert_eq!((varying.edges, varying.vertices), (constant.edges, constant.vertices));
    assert_eq!((constant.edges, constant.vertices), (3, 0));
    let expected = by_hand(&sets()[0]);
    assert!(
        (varying.volume - expected).abs() < BAND_VOLUME,
        "{varying:?} against {expected}"
    );
}

#[test]
fn control_places_around_a_ring_remove_what_their_course_removes_by_hand() {
    // Each band split at its control places, one face between two of them; with the two symmetric places the radius
    // runs from 1 to 3 and back, over half a turn each.
    for set in sets() {
        let band = rounded(0.0, None, &set, Transition::Straight);
        let expected = by_hand(&set);
        assert!(
            (band.volume - expected).abs() < BAND_VOLUME,
            "{set:?}: {band:?} against {expected}"
        );
        assert_eq!(band.faces, set.len(), "{set:?}");
    }
}

#[test]
fn a_ring_gives_the_same_body_whatever_place_it_starts_at_and_whatever_order_its_controls_come_in() {
    for how in [Transition::Straight, Transition::Smooth] {
        for set in &sets()[2..] {
            let first = rounded(0.0, None, set, how);
            for start in [2.0, 4.5] {
                let turned = rounded(start, None, set, how);
                assert!(
                    turned.same(&first),
                    "{set:?} from {start}: {turned:?} against {first:?}"
                );
                assert_eq!(turned.faces, first.faces);
            }
            let reversed: Vec<(f64, f64)> = set.iter().rev().copied().collect();
            let given = rounded(0.0, None, &reversed, how);
            assert!(given.same(&first), "{set:?} reversed: {given:?} against {first:?}");
        }
    }
}

#[test]
fn a_closed_edge_with_a_vertex_gives_the_band_of_the_ring_on_its_curve() {
    // The rim with a vertex where no control lies: the edge goes on into itself there, the chain and the run are
    // closed, and the band is that of the ring, split at the vertex once more. Without controls the constant round,
    // one face around. With a control at the vertex, the place is the vertex.
    let ring = rounded(0.0, None, &[], Transition::Straight);
    let closed = rounded(0.0, Some(3.5), &[], Transition::Straight);
    assert!(closed.same(&ring), "constant: {closed:?} against {ring:?}");
    assert_eq!((ring.faces, closed.faces), (1, 1));
    assert_eq!((closed.edges, closed.vertices), (ring.edges, ring.vertices));
    for set in sets() {
        let ring = rounded(0.0, None, &set, Transition::Smooth);
        let closed = rounded(0.0, Some(3.5), &set, Transition::Smooth);
        assert!(closed.same(&ring), "{set:?}: {closed:?} against {ring:?}");
        assert_eq!(closed.faces, set.len() + 1, "{set:?}");
        let at_control = rounded(0.0, Some(set[0].0), &set, Transition::Smooth);
        assert!(
            at_control.same(&ring),
            "{set:?} at a control: {at_control:?} against {ring:?}"
        );
        assert_eq!(at_control.faces, set.len(), "{set:?}");
    }
}

#[test]
fn a_closed_edge_whose_vertex_a_rod_comes_out_at_gives_the_band_of_the_same_rim_in_two_edges() {
    // A disc of radius 45 and thickness 5 with a rod of diameter 5 along a radius, out beyond the rim, touching both
    // faces of the disc along a line: the top rim is one closed edge from the vertex where the rod comes out round to
    // it again. Its end goes on into its start there as the ends of two edges of the same rim do, split once more on
    // the far side: the same round of radius 2, with the face the split adds to its band.
    let rounded = |split: bool| {
        let mut world = World::new();
        let disc = crate::boolean_tests::column(&mut world, 1, 0.0, 0.0, DISC_RADIUS, 0.0, DISC_THICKNESS);
        let axis = Frame::new(
            Vec3::new(DISC_RADIUS - ROD_INSIDE, 0.0, DISC_THICKNESS / 2.0),
            Vec3::X,
            Vec3::Y,
        )
        .expect("not parallel");
        let rod = column_on(&mut world, 2, axis, DISC_THICKNESS / 2.0, ROD_INSIDE + ROD_OUTSIDE);
        let body = world
            .boolean(disc, &[rod], crate::BoolOp::Unite)
            .expect("united")
            .bodies[0];
        name_all(&mut world);
        let on_rim =
            |p: Vec3| (p.z - DISC_THICKNESS).abs() < 1e-9 && (Vec2::new(p.x, p.y).length() - DISC_RADIUS).abs() < 1e-9;
        let rim = world
            .body(body)
            .edges()
            .find(|e| on_rim(e.middle()))
            .map(|e| e.id())
            .expect("the top rim");
        let mut edges = vec![rim];
        if split {
            let far = Vec3::new(-DISC_RADIUS, 0.0, DISC_THICKNESS);
            let e = world.edge(rim);
            let (t, _) = e.curve().project(far, e.t0(), e.t1());
            let vertex = world.add_vertex(far, None, None);
            edges.push(world.split_edge(rim, t, vertex).expect("two pieces"));
        } else {
            assert!(world.edge(rim).is_closed());
        }
        let section = BlendSection::circular(Law::Constant(2.0));
        blended_with(&mut world, body, &edges, section, &SectionCourses::default());
        name_all(&mut world);
        assert_eq!(world.deep_check(Some(body)), vec![], "the full check");
        let b = world.body(body);
        let blends = b.faces().filter(|f| f.blend().is_some()).count();
        (b.mass_properties(1e-9).expect("converges").volume, blends)
    };
    let ((closed, closed_faces), (split, split_faces)) = (rounded(false), rounded(true));
    // The surface of the band is fitted near the rod within the linear resolution over the area of the band, 2π·45
    // around by a quarter circle of 2 across.
    let band = TAU * DISC_RADIUS * PI / 2.0 * 2.0;
    assert!(
        (closed - split).abs() < band * LINEAR_RESOLUTION,
        "{closed} against {split}"
    );
    assert_eq!(closed_faces + 1, split_faces);
}

/// The radius of the disc of the rod test.
const DISC_RADIUS: f64 = 45.0;

/// The thickness of that disc, the diameter of its rod.
const DISC_THICKNESS: f64 = 5.0;

/// How far the rod reaches into the disc from its rim.
const ROD_INSIDE: f64 = 15.0;

/// How far the rod reaches out beyond the rim.
const ROD_OUTSIDE: f64 = 20.0;

#[test]
fn a_control_place_at_the_start_of_a_ring_is_the_place_where_its_run_closes() {
    // The ring started at the first control place: its place there is the fraction 0. The same as the ring started
    // elsewhere and as the closed edge with its vertex there.
    let set = &sets()[2];
    let mut world = World::new();
    let (_, rim) = column_from(&mut world, set[0].0);
    assert_eq!(
        fraction_at(&world, rim, set[0].0),
        0.0,
        "the place at the start of the range"
    );
    let at_start = rounded(set[0].0, None, set, Transition::Straight);
    let elsewhere = rounded(0.0, None, set, Transition::Straight);
    let at_vertex = rounded(0.0, Some(set[0].0), set, Transition::Straight);
    assert!(at_start.same(&elsewhere), "{at_start:?} against {elsewhere:?}");
    assert!(at_start.same(&at_vertex), "{at_start:?} against {at_vertex:?}");
    assert_eq!((at_start.faces, at_vertex.faces), (set.len(), set.len()));
}
