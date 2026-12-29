//! Tests of the values over the triangles of a mesh: what a display shows between the nodes against the surface at the
//! foot of the drawn point, on faces with a closed form and on bent splines, and the levels the triangles get.

use std::sync::Arc;

use pm_geometry::{KnotVector, NurbsSurface, Surface, SurfaceEval, Torus};
use pm_numerics::{Box2, LINEAR_RESOLUTION, SplitMix64, Vec2, Vec3, sin};
use pm_oriented_geometry::OrientedFaceRef;
use pm_topology::{FaceId, FaceRef, World};

use super::*;
use crate::distance_tests::{mantle, sphere, square};
use crate::prelude::*;
use crate::tests::rectangle_on;
use crate::{CurvatureMap, CurvatureQuantity, CurvatureScale, MeshQuality, NormalMap, Tessellation};

/// The places per triangle at which a test compares what is shown with the surface.
const PLACES: usize = 20;

/// The quality of a display at 0.2 mm per pixel.
fn quality() -> MeshQuality {
    MeshQuality::new(0.1, 0.2)
}

/// A sheet over 60 × 60 mm of degree `degree` with `spans` spans of length 1 in both directions, its control points on a
/// wave of about 6 mm: a curvature that changes its sign and its size, C^(degree − 3) at the knots.
fn wavy(degree: usize, spans: usize) -> Surface {
    let inner = (1..spans).map(|k| k as f64);
    let knots: Vec<f64> = std::iter::repeat_n(0.0, degree + 1)
        .chain(inner)
        .chain(std::iter::repeat_n(spans as f64, degree + 1))
        .collect();
    let count = knots.len() - degree - 1;
    let knots = Arc::new(KnotVector::new(degree, knots, false).expect("clamped knots"));
    let side = 60.0;
    let at = |i: usize| i as f64 / (count - 1) as f64;
    let mut points = Vec::new();
    for i in 0..count {
        for j in 0..count {
            let height = 6.0 * sin(5.0 * at(i) + 1.0) * sin(4.0 * at(j) + 2.0 * at(i));
            points.push(Vec3::new(side * at(i), side * at(j), height));
        }
    }
    Surface::Nurbs(Arc::new(
        NurbsSurface::new(knots.clone(), knots, points, Vec::new()).expect("a sheet"),
    ))
}

/// The sheet of [`wavy`] as a face over all of its knots.
fn wavy_face(degree: usize, spans: usize) -> (World, FaceId) {
    let end = spans as f64;
    rectangle_on(wavy(degree, spans), (0.0, end), (0.0, end))
}

/// A random place in a triangle: the weights of its corners 1 and 2.
fn place(random: &mut SplitMix64) -> [f64; 2] {
    let (x, y) = (random.unit(), random.unit());
    if x + y > 1.0 { [1.0 - x, 1.0 - y] } else { [x, y] }
}

/// For [`PLACES`] random places of every triangle of `mesh`: the triangle, the place, and the (u, v) of the foot of the
/// drawn point, found by the projection of the geometry to its accuracy.
fn drawn_places(face: FaceRef<'_>, mesh: &FaceMesh) -> Vec<(usize, [f64; 2], Vec2)> {
    let mut random = SplitMix64::new(11);
    let mut places = Vec::new();
    for (t, corners) in mesh.triangles.as_chunks::<3>().0.iter().enumerate() {
        let [a, b, c] = corners.map(|i| i as usize);
        for _ in 0..PLACES {
            let [x, y] = place(&mut random);
            let p = mesh.points[a] * (1.0 - x - y) + mesh.points[b] * x + mesh.points[c] * y;
            let uv = mesh.uvs[a] * (1.0 - x - y) + mesh.uvs[b] * x + mesh.uvs[c] * y;
            let foot = face
                .surface()
                .foot(p, uv, Box2::unbounded(), LINEAR_RESOLUTION)
                .expect("a point of the mesh lies beside its surface");
            places.push((t, [x, y], foot));
        }
    }
    places
}

/// The misses of the curvature map and of the normal map of a face at random places, each in its tolerance, worst
/// first, with the maps.
fn misses_of(world: &World, face: FaceId) -> (Vec<f64>, Vec<f64>, CurvatureMap, NormalMap) {
    let tessellation = Tessellation::new(world, quality());
    let mesh = tessellation.face(face).expect("a mesh");
    let face = world.face(face);
    let curvature = CurvatureMap::of(&[(face, mesh)], None);
    let normal = NormalMap::of(&[(face, mesh)]);
    let scales = CurvatureQuantity::ALL.map(|q| (q, curvature.ranges.of_quantity(q)));
    let (mut bent, mut turned) = (Vec::new(), Vec::new());
    for (t, at, foot) in drawn_places(face, mesh) {
        let exact = face.curvature_at(foot).expect("a regular surface");
        let drawn = curvature.faces[0].at(t, at);
        bent.push(scales.iter().fold(0.0_f64, |worst, &(q, [lo, hi])| {
            let shown = |k: [f64; 2]| q.of(k).clamp(lo, hi);
            worst.max((shown(drawn) - shown([exact.k1, exact.k2])).abs() / (hi - lo))
        }));
        let drawn = Vec3::from(normal.faces[0].at(t, at)).normalized().expect("a direction");
        turned.push(drawn.angle(face.normal(foot)));
    }
    let in_tolerances = |mut misses: Vec<f64>, tolerance: f64| {
        misses.sort_by(|a, b| b.total_cmp(a));
        misses.iter().map(|m| m / tolerance).collect::<Vec<f64>>()
    };
    (
        in_tolerances(bent, crate::CURVATURE_MAP_TOLERANCE),
        in_tolerances(turned, crate::NORMAL_MAP_TOLERANCE),
        curvature,
        normal,
    )
}

#[test]
fn the_nodes_of_a_lattice_stand_row_by_row() {
    for level in LATTICE_LEVELS {
        let parts = 2 * usize::from(level);
        let all: Vec<[usize; 2]> = nodes(parts).collect();
        assert_eq!(all.len(), lattice_nodes(level));
        for (k, &node) in all.iter().enumerate() {
            assert_eq!(node_index(parts, node), k, "{node:?} of {parts} parts");
        }
    }
}

#[test]
fn between_the_nodes_every_quadratic_comes_back() {
    let quadratic = |[x, y]: [f64; 2]| 0.3 - x + 2.0 * y + 1.5 * x * x - 0.7 * x * y + 0.4 * y * y;
    let mut random = SplitMix64::new(5);
    for level in &LATTICE_LEVELS[1..] {
        let parts = 2 * usize::from(*level);
        let values = nodes(parts)
            .map(|node| [quadratic(node.map(|n| n as f64 / parts as f64))])
            .collect();
        let lattice = ValueLattice {
            levels: vec![*level],
            values,
        };
        // The corners and the sides belong to the triangle.
        let rim = [[0.0, 0.0], [1.0, 0.0], [0.0, 1.0], [0.5, 0.5], [0.25, 0.75], [0.3, 0.0]];
        for at in rim.into_iter().chain((0..200).map(|_| place(&mut random))) {
            assert!(
                (lattice.at(0, at)[0] - quadratic(at)).abs() < 1e-13,
                "level {level} at {at:?}"
            );
        }
    }
}

#[test]
fn a_triangle_of_level_0_has_its_one_value_everywhere() {
    // Behind a triangle of level 1, whose six nodes are passed over.
    let lattice = ValueLattice {
        levels: vec![1, 0],
        values: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 7.0].map(|v| [v]).to_vec(),
    };
    for at in [[0.0, 0.0], [1.0, 0.0], [0.2, 0.5]] {
        assert_eq!(lattice.at(1, at), [7.0]);
    }
}

#[test]
fn faces_of_one_curvature_have_one_value_per_triangle() {
    let mut world = World::new();
    let faces = [
        (square(&mut world, 0.0, 0.0, 0.0, 10.0, 7), [0.0, 0.0]),
        (mantle(&mut world, 4.0, 9.0), [0.25, 0.0]),
        (sphere(&mut world, Vec3::ZERO, 5.0), [0.2, 0.2]),
    ];
    let tessellation = Tessellation::new(&world, quality());
    let meshed: Vec<Meshed<'_>> = faces
        .iter()
        .map(|&(f, _)| (world.face(f), &**tessellation.face(f).expect("a mesh")))
        .collect();
    let map = CurvatureMap::of(&meshed, None);
    for ((lattice, (_, mesh)), (_, [k1, k2])) in map.faces.iter().zip(&meshed).zip(faces) {
        assert_eq!(lattice.levels, vec![0; mesh.triangles.len() / 3]);
        assert_eq!(lattice.values.len(), lattice.levels.len());
        assert!(
            lattice
                .values
                .iter()
                .all(|k| (k[0] - k1).abs() < 1e-12 && (k[1] - k2).abs() < 1e-12)
        );
    }
    // A plane has one normal as well; the round faces have more, and as many as they need at level 1.
    let normals = NormalMap::of(&meshed);
    assert!(normals.faces[0].values.iter().all(|n| *n == [0.0, 0.0, 1.0]));
    assert_eq!(normals.faces[0].values.len(), normals.faces[0].levels.len());
    assert!(normals.faces[1].levels.iter().all(|&level| level == 1));
}

#[test]
fn a_bent_spline_is_shown_within_the_tolerance() {
    // Of degree 5 with simple knots: the curvature is C² at the knots, so nothing in it is a kink.
    let (world, face) = wavy_face(5, 4);
    let (bent, turned, curvature, normal) = misses_of(&world, face);
    assert!(bent[0] <= 1.0, "the curvature misses by {} tolerances", bent[0]);
    assert!(turned[0] <= 1.0, "the normal misses by {} tolerances", turned[0]);
    // It needs more than the corners of the triangles, and the largest level only about the points where both principal
    // curvatures are the same, at which each has a kink.
    let levels = &curvature.faces[0].levels;
    let largest = levels.iter().filter(|&&level| level == LARGEST_LEVEL).count();
    assert!(levels.iter().any(|&level| level >= 2) && largest * 10 < levels.len());
    assert!(normal.faces[0].levels.iter().all(|&level| level < LARGEST_LEVEL));
    assert!(normal.faces[0].levels.iter().all(|&level| level < LARGEST_LEVEL));
}

/// 1 beyond u = [`Jump::AT`] and 0 before it, with a tolerance of a tenth.
struct Jump;

impl Jump {
    const AT: f64 = 1.3;
}

impl Quantity<1> for Jump {
    const ORDER: usize = 1;

    fn constant(&self, _face: FaceRef<'_>) -> Option<[f64; 1]> {
        None
    }

    fn value(&self, _face: FaceRef<'_>, uv: Vec2, _at: &SurfaceDerivatives) -> [f64; 1] {
        [f64::from(uv.x > Jump::AT)]
    }

    fn miss(&self, drawn: [f64; 1], exact: [f64; 1]) -> f64 {
        (drawn[0] - exact[0]).abs() / 0.1
    }
}

#[test]
fn a_jump_takes_the_largest_level_only_where_it_lies() {
    let (world, face) = wavy_face(3, 4);
    let tessellation = Tessellation::new(&world, quality());
    let mesh = &**tessellation.face(face).expect("a mesh");
    let lattice = &lattices_of(&[(world.face(face), mesh)], &Jump, LATTICE_MAX_VALUES)[0];
    let mut largest = 0;
    for (corners, &level) in mesh.triangles.as_chunks::<3>().0.iter().zip(&lattice.levels) {
        let u = corners.map(|i| mesh.uvs[i as usize].x);
        // The feet of the points of a triangle lie a little beside it.
        let near = u.iter().any(|&u| u < Jump::AT + 0.1) && u.iter().any(|&u| u > Jump::AT - 0.1);
        assert!(
            level == 0 || (near && level == LARGEST_LEVEL),
            "level {level} at u = {u:?}"
        );
        largest += usize::from(level == LARGEST_LEVEL);
    }
    assert!(largest > 0);
}

#[test]
fn a_cubic_spline_is_shown_within_the_tolerance_but_for_the_kinks_at_its_knots() {
    let (world, face) = wavy_face(3, 4);
    let (bent, turned, _, _) = misses_of(&world, face);
    let missing = bent.iter().filter(|&&miss| miss > 1.0).count();
    assert!(
        missing * 500 < bent.len() && bent[0] < 5.0,
        "{missing} of {} places miss, the worst by {}",
        bent.len(),
        bent[0]
    );
    assert!(turned[0] <= 1.0, "the normal misses by {} tolerances", turned[0]);
}

#[test]
fn both_triangles_at_a_side_take_the_same_values() {
    let (world, face) = wavy_face(3, 4);
    let tessellation = Tessellation::new(&world, quality());
    let mesh = &**tessellation.face(face).expect("a mesh");
    let quantity = crate::face_maps::curvatures_over(&[]);
    let sampled = Sampled::new((world.face(face), mesh), &quantity);
    let parts = 2 * usize::from(LARGEST_LEVEL);
    // Per side, by its two points, the values along it from the one with the smaller number.
    let mut sides: std::collections::BTreeMap<(u32, u32), Vec<[u64; 2]>> = std::collections::BTreeMap::new();
    let mut common = 0;
    for (t, corners) in mesh.triangles.as_chunks::<3>().0.iter().enumerate() {
        // The node k parts along each side, by its number of parts towards corners 1 and 2.
        let along: [fn(usize, usize) -> [usize; 2]; 3] = [|k, _| [k, 0], |k, n| [n - k, k], |k, n| [0, n - k]];
        for (side, node) in along.iter().enumerate() {
            let (from, to) = (corners[side], corners[(side + 1) % 3]);
            let mut values: Vec<[u64; 2]> = (0..=parts)
                .map(|k| sampled.value(t, node(k, parts), parts).map(f64::to_bits))
                .collect();
            if from > to {
                values.reverse();
            }
            if let Some(other) = sides.insert((from.min(to), from.max(to)), values.clone()) {
                assert_eq!(other, values, "the side from {from} to {to}");
                common += 1;
            }
        }
    }
    assert!(common > mesh.triangles.len() / 6, "{common} common sides");
}

#[test]
fn a_node_shows_the_surface_at_its_foot() {
    let (world, face) = wavy_face(3, 4);
    let tessellation = Tessellation::new(&world, quality());
    let mesh = tessellation.face(face).expect("a mesh");
    let face = world.face(face);
    let region = Box2::from_points(mesh.uvs.iter().copied());
    // How far the place a drawn point stands for lies from its foot along the surface, before and after the step.
    let (mut before, mut after) = (0.0_f64, 0.0_f64);
    for corners in mesh.triangles.as_chunks::<3>().0 {
        let [a, b, c] = corners.map(|i| i as usize);
        let p = (mesh.points[a] + mesh.points[b] + mesh.points[c]) * (1.0 / 3.0);
        let uv = (mesh.uvs[a] + mesh.uvs[b] + mesh.uvs[c]) * (1.0 / 3.0);
        let along = |d: &SurfaceDerivatives| (p - d.at(0, 0)).perpendicular_to(d.normal().expect("regular")).length();
        before = before.max(along(&face.surface().derivatives(uv.x, uv.y, 1)));
        after = after.max(along(&foot_shown(face, region, (p, uv), 0.0, 1).1));
    }
    assert!(before > quality().chord(), "{before}");
    assert!(after < quality().chord() / 100.0, "{after}");
}

#[test]
fn a_foot_beyond_the_end_of_the_surface_is_held_on_it() {
    let (world, face) = wavy_face(3, 4);
    let face = world.face(face);
    let region = Box2::new(Vec2::ZERO, Vec2::new(4.0, 4.0));
    let rim = face.surface().derivatives(0.0, 2.0, 1);
    let outside = rim.at(0, 0) - rim.at(1, 0) * 0.01;
    let (uv, at) = foot_shown(face, region, (outside, Vec2::new(0.1, 2.0)), 0.0, 1);
    assert_eq!(uv.x, 0.0);
    assert!(at.at(0, 0).dist(rim.at(0, 0)) < 0.01, "{uv:?}");
}

#[test]
fn a_seam_and_a_pole_show_the_normals_of_the_surface() {
    // Faces that close around a period, with triangles across the line where it ends, and a sphere with its poles.
    let mut world = World::new();
    let round = mantle(&mut world, 4.0, 9.0);
    let ball = sphere(&mut world, Vec3::ZERO, 5.0);
    for face in [round, ball] {
        let (_, turned, _, _) = misses_of(&world, face);
        assert!(turned[0] <= 1.0, "{} tolerances", turned[0]);
    }
}

#[test]
fn a_torus_is_shown_within_the_tolerance() {
    let frame = pm_geometry::Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let (world, face) = rectangle_on(Surface::Torus(Torus::new(frame, 20.0, 6.0)), (0.2, 3.0), (-2.0, 2.0));
    let (bent, turned, _, _) = misses_of(&world, face);
    assert!(bent[0] <= 1.0 && turned[0] <= 1.0, "{} and {}", bent[0], turned[0]);
}

#[test]
fn a_narrower_scale_makes_the_values_finer() {
    let (world, face) = wavy_face(5, 4);
    let tessellation = Tessellation::new(&world, quality());
    let meshed: [Meshed<'_>; 1] = [(world.face(face), tessellation.face(face).expect("a mesh"))];
    let automatic = CurvatureMap::of(&meshed, None);
    let [lo, hi] = automatic.ranges.mean;
    let narrow = CurvatureScale::new(CurvatureQuantity::Mean, [lo / 20.0, hi / 20.0]).expect("a range");
    let finer = CurvatureMap::of(&meshed, Some(narrow));
    assert_eq!(finer.ranges, automatic.ranges);
    assert!(finer.faces[0].values.len() > automatic.faces[0].values.len());
    // A scale wider than the automatic one asks for nothing more.
    let wide = CurvatureScale::new(CurvatureQuantity::Mean, [lo * 20.0, hi * 20.0]).expect("a range");
    assert_eq!(CurvatureMap::of(&meshed, Some(wide)), automatic);
}

#[test]
fn the_triangles_where_a_value_takes_away_most_rise_first() {
    // Pairs of a triangle and its error per value; each takes `more` values.
    let missing = |more: usize, of: &[(usize, f64)]| -> Vec<Missing> {
        let of = of.iter();
        of.map(|&(triangle, per_value)| Missing {
            triangle,
            error: per_value * more as f64,
            more,
        })
        .collect()
    };
    let some = missing(8, &[(4, 3.0), (7, 9.0), (8, 5.0), (9, 5.0), (2, 2.0)]);
    // What gains less than a quarter of the largest waits for a later round, whatever room there is.
    assert_eq!(rising(&some, 1000), [4, 7, 8, 9]);
    assert_eq!(rising(&some, 32), [4, 7, 8, 9]);
    assert_eq!(rising(&some, 31), [7, 8, 9]);
    // There is room for one of the two that gain the same: neither rises, nor does a smaller one in their place.
    assert_eq!(rising(&some, 23), [7]);
    assert_eq!(rising(&some, 7), Vec::<usize>::new());
    assert_eq!(rising(&[], 1000), Vec::<usize>::new());
    // The order does not decide.
    let turned: Vec<Missing> = some.iter().rev().copied().collect();
    assert_eq!(rising(&turned, 31), [7, 8, 9]);
    // The larger error at a level that takes many values comes after the smaller one that is cheap to clear.
    let mut both = missing(64, &[(1, 1.0)]);
    both.extend(missing(8, &[(2, 2.0)]));
    assert_eq!(rising(&both, 64), [2]);
}

/// Waves along u in tolerances: before u = [`Waves::AT`] so high that even the smallest triangle comes first at the
/// largest level, which takes the most values, and beyond low ones, which still miss the tolerance.
struct Waves;

impl Waves {
    const AT: f64 = 1.3;
    const HIGH: f64 = 1e12;
    const LOW: f64 = 30.0;
}

impl Quantity<1> for Waves {
    const ORDER: usize = 1;

    fn constant(&self, _face: FaceRef<'_>) -> Option<[f64; 1]> {
        None
    }

    fn value(&self, _face: FaceRef<'_>, uv: Vec2, _at: &SurfaceDerivatives) -> [f64; 1] {
        let height = if uv.x < Waves::AT { Waves::HIGH } else { Waves::LOW };
        [height * sin(8.0 * uv.x)]
    }

    fn miss(&self, drawn: [f64; 1], exact: [f64; 1]) -> f64 {
        (drawn[0] - exact[0]).abs()
    }
}

#[test]
fn small_errors_take_no_room_from_large_ones_at_a_higher_level() {
    let (world, face) = wavy_face(3, 4);
    let tessellation = Tessellation::new(&world, quality());
    let mesh = &**tessellation.face(face).expect("a mesh");
    let meshed = [(world.face(face), mesh)];
    let whole = &lattices_of(&meshed, &Waves, LATTICE_MAX_VALUES)[0];
    // The least u of each triangle. The feet of the points of a triangle lie a little beside it.
    let from: Vec<f64> = (mesh.triangles.as_chunks::<3>().0.iter())
        .map(|corners| {
            corners
                .map(|i| mesh.uvs[i as usize].x)
                .into_iter()
                .fold(f64::MAX, f64::min)
        })
        .collect();
    // Room for the high waves and the jump at their border; the low ones have level 1 without asking.
    let most = (from.iter().zip(&whole.levels))
        .map(|(&u, &level)| lattice_nodes(if u < Waves::AT + 0.1 { level } else { level.min(1) }))
        .sum();
    let few = &lattices_of(&meshed, &Waves, most)[0];
    assert!(few.values.len() <= most);
    let (mut high, mut left) = (0, 0);
    for ((&u, &few), &whole) in from.iter().zip(&few.levels).zip(&whole.levels) {
        if u < Waves::AT {
            assert_eq!((few, whole), (LARGEST_LEVEL, LARGEST_LEVEL), "at u = {u}");
            high += 1;
        } else {
            left += usize::from(few < whole);
        }
    }
    assert!(high > 0 && left > 0, "{high}, {left}");
}

#[test]
fn the_lattices_keep_to_the_most_values() {
    let (world, face) = wavy_face(3, 4);
    let tessellation = Tessellation::new(&world, quality());
    let meshed: [Meshed<'_>; 1] = [(world.face(face), tessellation.face(face).expect("a mesh"))];
    let quantity = crate::face_maps::curvatures_over(&[
        CurvatureScale::new(CurvatureQuantity::Mean, [-0.05, 0.05]).expect("a range")
    ]);
    let whole = lattices_of(&meshed, &quantity, LATTICE_MAX_VALUES);
    let most = whole[0].values.len() / 2;
    let half = lattices_of(&meshed, &quantity, most);
    assert!(
        half[0].values.len() <= most && half[0].values.len() > most / 2,
        "{}",
        half[0].values.len()
    );
    assert!(half[0].levels.iter().zip(&whole[0].levels).all(|(few, all)| few <= all));
    // Without room every triangle that needs more than one value has those of level 1.
    let none = lattices_of(&meshed, &quantity, 0);
    assert!(
        none[0]
            .levels
            .iter()
            .zip(&whole[0].levels)
            .all(|(few, all)| *few == (*all).min(1))
    );
}

#[test]
fn spatial_fields_reproduce_quadratics_at_all_sample_spacings() {
    let mut world = World::new();
    let f = square(&mut world, 0.0, 0.0, 0.0, 10.0, 7);
    let tessellation = Tessellation::new(&world, quality());
    let faces: [Meshed<'_>; 1] = [(world.face(f), tessellation.face(f).unwrap())];
    let field = |p: Vec3| [p.x * p.y, p.x + p.y];
    for (spacing, level) in [(0.01, LARGEST_LEVEL), (1.0, 8), (100.0, 1)] {
        let map = ValueLattice::of_field(&faces, spacing, field);
        assert!(map[0].levels.iter().all(|&l| l == level));
        for (t, corners) in faces[0].1.triangles.as_chunks::<3>().0.iter().enumerate() {
            let point = |i: usize| faces[0].1.points[corners[i] as usize];
            let expected = field(point(0) * 0.25 + point(1) * 0.25 + point(2) * 0.5);
            let actual = map[0].at(t, [0.25, 0.5]);
            assert_eq!(actual, expected);
        }
    }
    assert!(ValueLattice::of_field(&[], 1.0, field).is_empty());
}
