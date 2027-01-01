//! Planar cap triangulation, local strip insertion and continuous collars.

use pm_analysis::prelude::*;

use super::*;

/// A profile in the transverse square of the bar. Axis-aligned walls
/// are fixed and have a sharp corner where a different wall starts.
fn wall(x: f64, y: f64, patch: Patch) -> Control {
    Control {
        point: Vec2::new(x, y),
        fixed: patch != Patch::Free,
        patch,
        source: None,
    }
}

/// A direct extrusion and the same profile used as a cutting tool. Both
/// span twelve units along X and have the same normalized local axes.
fn check(profile: impl Fn() -> Profile, controls: usize, faces: usize, edges: usize) {
    let count = profile().loops.iter().map(Vec::len).sum::<usize>();
    let volumes = [true, false].map(|extruded| {
        let (mut world, mut study) = crate::tests::bar();
        if extruded {
            study.shapes.push(crate::Shape::Extrude(Vec3::X));
        }
        let domain = Domain::new(&world, &study).unwrap();
        let projection = Projection::new(&domain.grid, if extruded { 2 } else { 0 });
        let mut cap = profile().build(&domain, projection).unwrap();
        assert_eq!(cap.cage.vertex_count(), if extruded { controls } else { count * 4 });
        assert!((0..cap.cage.vertex_count()).all(|i|
            cap.cage.vertex_kind(pm_subd::VertexIndex::from_at(i)) != pm_subd::VertexKind::AutomaticCorner
        ));
        let limit = cap.limit().unwrap();
        let body = cap.build(&mut world, domain.source, &limit, None).unwrap();
        let b = world.body(body);
        assert_eq!(b.shells().count(), 1);
        assert_eq!(b.faces().count(), faces);
        assert_eq!(b.edges().count(), edges);
        let volume = b.measure().unwrap().mass.unwrap().volume;
        let mut scratch = world.clone();
        let rebuilt = domain.edited(&mut scratch, &cap.cage, None).unwrap();
        let edited = scratch.body(rebuilt);
        assert_eq!(edited.faces().count(), faces);
        assert_eq!(edited.edges().count(), edges);
        assert!((edited.measure().unwrap().mass.unwrap().volume - volume).abs() < 1e-8);
        volume
    });
    assert!((volumes[0] - volumes[1]).abs() < 1e-8);
}

#[test]
fn a_regular_cap_with_a_hole_has_only_the_two_rims() {
    check(
        || Profile {
            loops: vec![
                vec![
                    wall(-2., -2., Patch::Wall(2)),
                    wall(2., -2., Patch::Wall(1)),
                    wall(2., 2., Patch::Wall(3)),
                    wall(-2., 2., Patch::Wall(0)),
                ],
                vec![
                    wall(-1., -1., Patch::Free),
                    wall(-1., 1., Patch::Free),
                    wall(1., 1., Patch::Free),
                    wall(1., -1., Patch::Free),
                ],
            ],
        },
        16,
        7,
        14,
    );
}

/// The short first chord after the bottom corner creates an acute fan.
fn taper(start: f64) -> Profile {
    Profile {
        loops: vec![vec![
            wall(-2., -2., Patch::Wall(2)),
            wall(start, -2., Patch::Free),
            wall(start + 0.3, -1.7, Patch::Free),
            wall(1.5, 0., Patch::Free),
            wall(2., 1.9, Patch::Wall(1)),
            wall(2., 2., Patch::Wall(3)),
            wall(-2., 2., Patch::Wall(0)),
        ]],
    }
}

#[test]
fn a_fold_reinforces_only_the_three_affected_vertices_on_each_end() {
    check(|| taper(0.5), 2 * (7 + 3), 7, 15);
}

#[test]
fn a_single_triangle_between_rim_edges_does_not_make_an_automatic_corner() {
    check(|| taper(1.0), 2 * (7 + 3), 7, 15);
}
