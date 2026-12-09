//! Tests of the courses of a cross section along a run: places on the run, the section of an edge, and the controls
//! that coincide or lie off the run.

use std::collections::BTreeSet;
use std::sync::Arc;

use pm_geometry::{BlendSection, Law};
use pm_numerics::Vec3;
use pm_topology::{EdgeId, VertexId, World};

use super::*;
use crate::blend_tests::edge_between;
use crate::boolean_tests::block;

/// A block of 20 × 10 × 5 with its top edges along x at y = 0 (`a`) and along y at x = 20 (`b`), which meet at the
/// vertex (20, 0, 5); with the vertices at x = 0, at the corner and at (20, 10, 5).
fn block_with_two_top_edges() -> (World, [EdgeId; 2], [VertexId; 3]) {
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 10.0, 5.0));
    let (p0, corner, p2) = (
        Vec3::new(0.0, 0.0, 5.0),
        Vec3::new(20.0, 0.0, 5.0),
        Vec3::new(20.0, 10.0, 5.0),
    );
    let a = edge_between(&world, body, p0, corner);
    let b = edge_between(&world, body, corner, p2);
    let vertex = |p: Vec3| {
        world
            .vertices()
            .iter()
            .find(|(_, v)| v.point().dist(p) < 1e-9)
            .map(|(id, _)| id)
            .expect("a vertex there")
    };
    let vertices = [vertex(p0), vertex(corner), vertex(p2)];
    (world, [a, b], vertices)
}

/// The run of the two top edges of [`block_with_two_top_edges`], from x = 0 over the corner to (20, 10, 5).
fn run_of_two_edges(world: &World, [a, b]: [EdgeId; 2], [p0, corner, _]: [VertexId; 3]) -> Run {
    let along = |e: EdgeId, from: VertexId| world.edge(e).start().is_some_and(|v| v.id() == from);
    Run::new(world, vec![(a, along(a, p0)), (b, along(b, corner))], false).expect("lines have a length")
}

/// The controls of a course at the places `places` with the values `values`.
fn controls(places: &[ControlPlace], values: &[f64]) -> Vec<Control> {
    places
        .iter()
        .zip(values)
        .map(|(place, &value)| Control {
            place: place.clone(),
            value,
        })
        .collect()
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
    let first = run.section_of(&section, (Some(&straight), None), (0.0, 20.0));
    assert_eq!(first.constant_size(), Some(1.0));
    let second = run.section_of(&section, (Some(&straight), None), (20.0, 30.0));
    assert_eq!(second.min_size(), 1.0);
    assert_eq!(second.max_size(), 3.0);
    assert!((second.at(0.5).max_size() - 2.0).abs() < 1e-12);
    // Smooth: the same ends, the cubic between them.
    let smooth = run.course(&values, Transition::Smooth).expect("controls");
    let smooth = run.section_of(&section, (Some(&smooth), None), (20.0, 30.0));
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
        let recorded = run.section_of(&section, (Some(&straight), None), ends);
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
        &run.section_of(&section, (None, None), (0.0, 20.0)),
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
    let first = run.section_of(&section, (Some(&straight), None), (0.0, corner));
    let second = run.section_of(&section, (Some(&straight), None), (corner, 30.0));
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
