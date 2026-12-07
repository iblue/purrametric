//! What the tests of the surface share: cages of every kind of situation of the table of the cases (a tube, a torus, a
//! sphere with poles, a prism, two components, creased loops, a dart, semi-sharp edges), a whole refinement of a cage to
//! its limit points, and the checks of a complex: its edges against the sides of its faces, its vertices, its smooth
//! edges, its characteristic.

use pm_geometry::SurfaceEval;
use pm_numerics::{LINEAR_RESOLUTION, SplitMix64, Vec3, atan2, cos, sin};
use std::f64::consts::TAU;

use crate::builder::CageBuilder;
use crate::cage::Cage;
use crate::complex::{Complex, FaceKind};
use crate::fan::FanShape;
use crate::ids::CageVertexId;
use crate::joints::LISTING_REVERSED;
use crate::limit::generic_fan;
use crate::refine::Mesh;
use crate::sharpness::Sharpness;

/// A tube of `around` quads around and `along` along, of the given radius and height, open at both ends, its faces
/// outward.
pub(crate) fn tube(around: usize, along: usize, radius: f64, height: f64) -> Cage {
    let mut builder = CageBuilder::new(&Cage::new());
    let mut ids = Vec::new();
    for j in 0..=along {
        for i in 0..around {
            let angle = TAU * i as f64 / around as f64;
            ids.push(builder.add_vertex(Vec3::new(
                radius * cos(angle),
                radius * sin(angle),
                height * j as f64 / along as f64,
            )));
        }
    }
    let at = |j: usize, i: usize| ids[j * around + i % around];
    for j in 0..along {
        for i in 0..around {
            builder.add_face(&[at(j, i), at(j, i + 1), at(j + 1, i + 1), at(j + 1, i)]);
        }
    }
    builder.finish().cage
}

/// A torus of `around` quads around its axis and `tube` quads around its tube, of the radii `big` and `small`, its faces
/// outward.
pub(crate) fn torus(around: usize, tube: usize, big: f64, small: f64) -> Cage {
    let mut builder = CageBuilder::new(&Cage::new());
    let mut ids = Vec::new();
    for i in 0..around {
        let theta = TAU * i as f64 / around as f64;
        for j in 0..tube {
            let phi = TAU * j as f64 / tube as f64;
            let radius = big + small * cos(phi);
            ids.push(builder.add_vertex(Vec3::new(radius * cos(theta), radius * sin(theta), small * sin(phi))));
        }
    }
    let at = |i: usize, j: usize| ids[(i % around) * tube + j % tube];
    for i in 0..around {
        for j in 0..tube {
            builder.add_face(&[at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)]);
        }
    }
    builder.finish().cage
}

/// A torus of quads whose vertices are the whole-number places (i, j) of the plane divided by the lattice of the two
/// closing loops `first` and `second`: walking `first` or `second` cells along the grid comes back to the same vertex.
/// Where one of the closing loops has both components, the rings of the grid run as helices and the grid closes with a
/// shift. The vertex (i, j) lies at the angles 2π (i d − j c) / n about the axis and 2π (j a − i b) / n about the tube,
/// for `first` = (a, b), `second` = (c, d) and n = a d − b c, the radii `big` and `small`. Its faces face outward, and
/// list their corners from the corner `corner` of the quad on, which sets the numbers the vertices get along each face.
///
/// # Preconditions
/// n = a d − b c is positive, `corner` is below 4, and the lattice has no vector that makes a face of the grid meet itself
/// (the cage is valid).
pub(crate) fn lattice_torus(first: (i64, i64), second: (i64, i64), corner: usize, big: f64, small: f64) -> Cage {
    let ((a, b), (c, d)) = (first, second);
    let n = a * d - b * c;
    assert!(n > 0, "the closing loops turn from the first to the second");
    let places = |i: i64, j: i64| ((i * d - j * c).rem_euclid(n), (j * a - i * b).rem_euclid(n));
    let mut builder = CageBuilder::new(&Cage::new());
    let mut vertices = std::collections::BTreeMap::new();
    let mut at = |i: i64, j: i64| {
        let key = places(i, j);
        *vertices.entry(key).or_insert_with(|| {
            let (theta, phi) = (TAU * key.0 as f64 / n as f64, TAU * key.1 as f64 / n as f64);
            let radius = big + small * cos(phi);
            builder.add_vertex(Vec3::new(radius * cos(theta), radius * sin(theta), small * sin(phi)))
        })
    };
    let mut seen = std::collections::BTreeSet::new();
    let mut faces = Vec::new();
    'cells: for i in 0..n {
        for j in 0..n {
            if seen.insert(places(i, j)) {
                let mut places = [(i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1)];
                places.rotate_left(corner);
                faces.push(places.map(|(a, b)| at(a, b)));
            }
            if seen.len() == n as usize {
                break 'cells;
            }
        }
    }
    for face in faces {
        builder.add_face(&face);
    }
    builder.finish().cage
}

/// The radius of the cylinder a helical ribbon winds around, and the height of one row of its quads.
const HELIX_RADIUS: f64 = 3.0;
const HELIX_PITCH: f64 = 0.6;

/// A helical ribbon: a grid of `around` × `rows` quads about the z axis whose seam joins the vertex (around, j) to the
/// vertex (0, j + `shift`), so that the rings of the grid run as a helix and the cage has a boundary that steps up around
/// it. Its faces face outward.
pub(crate) fn helix(around: usize, rows: usize, shift: usize) -> Cage {
    let (radius, pitch) = (HELIX_RADIUS, HELIX_PITCH);
    let mut builder = CageBuilder::new(&Cage::new());
    let mut made = std::collections::BTreeMap::new();
    let mut at = |i: usize, j: usize| {
        let (i, j) = if i == around { (0, j + shift) } else { (i, j) };
        *made.entry((i, j)).or_insert_with(|| {
            let turn = i as f64 / around as f64;
            builder.add_vertex(Vec3::new(
                radius * cos(TAU * turn),
                radius * sin(TAU * turn),
                pitch * (j as f64 - turn * shift as f64),
            ))
        })
    };
    let mut faces = Vec::new();
    for j in 0..rows {
        for i in 0..around {
            faces.push([at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)]);
        }
    }
    for face in faces {
        builder.add_face(&face);
    }
    builder.finish().cage
}

/// A sphere of the radius `radius` with a pole at each end: `around` triangles around each pole, between them `rings` − 1
/// rings of `around` vertices joined by quads; its faces outward.
pub(crate) fn sphere(around: usize, rings: usize, radius: f64) -> Cage {
    let mut builder = CageBuilder::new(&Cage::new());
    let north = builder.add_vertex(Vec3::new(0.0, 0.0, radius));
    let mut ring = Vec::new();
    for k in 1..rings {
        let polar = std::f64::consts::PI * k as f64 / rings as f64;
        for i in 0..around {
            let angle = TAU * i as f64 / around as f64;
            ring.push(builder.add_vertex(Vec3::new(
                radius * sin(polar) * cos(angle),
                radius * sin(polar) * sin(angle),
                radius * cos(polar),
            )));
        }
    }
    let south = builder.add_vertex(Vec3::new(0.0, 0.0, -radius));
    let at = |k: usize, i: usize| ring[(k - 1) * around + i % around];
    for i in 0..around {
        builder.add_face(&[north, at(1, i), at(1, i + 1)]);
    }
    for k in 1..rings - 1 {
        for i in 0..around {
            builder.add_face(&[at(k, i), at(k + 1, i), at(k + 1, i + 1), at(k, i + 1)]);
        }
    }
    for i in 0..around {
        builder.add_face(&[south, at(rings - 1, i + 1), at(rings - 1, i)]);
    }
    builder.finish().cage
}

/// A prism over a regular polygon of `sides` sides: two faces with `sides` sides and `sides` quads between them, its
/// faces outward. Every vertex has valence 3.
pub(crate) fn prism(sides: usize, radius: f64, height: f64) -> Cage {
    let mut builder = CageBuilder::new(&Cage::new());
    let mut bottom = Vec::new();
    let mut top = Vec::new();
    for i in 0..sides {
        let angle = TAU * i as f64 / sides as f64;
        bottom.push(builder.add_vertex(Vec3::new(radius * cos(angle), radius * sin(angle), 0.0)));
        top.push(builder.add_vertex(Vec3::new(radius * cos(angle), radius * sin(angle), height)));
    }
    builder.add_face(&top);
    let reversed: Vec<CageVertexId> = bottom.iter().rev().copied().collect();
    builder.add_face(&reversed);
    for i in 0..sides {
        let j = (i + 1) % sides;
        builder.add_face(&[bottom[i], bottom[j], top[j], top[i]]);
    }
    builder.finish().cage
}

/// Two cubes of side 1, one at the origin and one `gap` away along x, as two components of one cage.
pub(crate) fn two_cubes(gap: f64) -> Cage {
    let mut builder = CageBuilder::new(&Cage::new());
    for offset in [0.0, gap] {
        let corners: Vec<CageVertexId> = (0..8)
            .map(|k| {
                builder.add_vertex(Vec3::new(
                    offset + f64::from(k & 1),
                    f64::from((k >> 1) & 1),
                    f64::from((k >> 2) & 1),
                ))
            })
            .collect();
        for quad in [
            [0, 2, 3, 1],
            [4, 5, 7, 6],
            [0, 1, 5, 4],
            [2, 6, 7, 3],
            [0, 4, 6, 2],
            [1, 3, 7, 5],
        ] {
            builder.add_face(&quad.map(|k| corners[k]));
        }
    }
    builder.finish().cage
}

/// The cage with every vertex moved by a random offset of at most `amount`, from the seed.
pub(crate) fn jittered(cage: &Cage, amount: f64, seed: u64) -> Cage {
    let mut random = SplitMix64::new(seed);
    let mut builder = CageBuilder::new(cage);
    let ids: Vec<CageVertexId> = cage.vertices().map(|(id, _)| id).collect();
    for id in ids {
        let offset = Vec3::new(
            random.between(-amount, amount),
            random.between(-amount, amount),
            random.between(-amount, amount),
        );
        builder.set_position(id, cage.vertex(id).position() + offset);
    }
    builder.finish().cage
}

/// The cage of a refined mesh: its points as vertices and its faces, with the sharpness of its edges.
pub(crate) fn cage_of(mesh: &Mesh<Vec3>) -> Cage {
    let mut builder = CageBuilder::new(&Cage::new());
    let ids: Vec<CageVertexId> = mesh.points().iter().map(|&p| builder.add_vertex(p)).collect();
    for f in 0..mesh.face_count() {
        let corners: Vec<CageVertexId> = mesh.face_vertices(f).iter().map(|&v| ids[v as usize]).collect();
        builder.add_face(&corners);
    }
    for e in 0..mesh.edge_count() {
        if let Sharpness::Crease = mesh.edge_sharpness(e) {
            let [a, b] = mesh.edge_ends(e);
            if let Some(edge) = builder.edge_between(ids[a], ids[b]) {
                builder.set_sharpness(edge, Sharpness::Crease);
            }
        }
    }
    builder.finish().cage
}

/// The limit points of the vertices of a mesh that are regular (smooth of valence 4, crease with two faces, corner
/// with one face), from the closed forms (16 V + 4 Σ a + Σ d) / 36, (a + 4 V + b) / 6 and V. Irregular vertices have
/// none. The mesh has no finite sharpness left.
pub(crate) fn regular_limit_points_by_vertex(mesh: &Mesh<Vec3>) -> Vec<Option<Vec3>> {
    let points = mesh.points();
    let mut faces_at = vec![Vec::new(); points.len()];
    for f in 0..mesh.face_count() {
        for &v in mesh.face_vertices(f) {
            faces_at[v as usize].push(f);
        }
    }
    let mut edges_at = vec![Vec::new(); points.len()];
    for e in 0..mesh.edge_count() {
        for v in mesh.edge_ends(e) {
            edges_at[v].push(e);
        }
    }
    let other = |e: usize, v: usize| {
        let [a, b] = mesh.edge_ends(e);
        if a == v { b } else { a }
    };
    let mut limits: Vec<Option<Vec3>> = vec![None; points.len()];
    for v in 0..points.len() {
        let sharp: Vec<usize> = edges_at[v]
            .iter()
            .copied()
            .filter(|&e| {
                assert!(
                    !matches!(mesh.edge_sharpness(e), Sharpness::Semi(_)),
                    "a mesh deep enough has no finite sharpness"
                );
                matches!(mesh.edge_sharpness(e), Sharpness::Crease)
            })
            .collect();
        let faces = faces_at[v].len();
        if mesh.is_corner(v) || sharp.len() >= 3 {
            limits[v] = Some(points[v]);
        } else if sharp.len() == 2 {
            // A crease through the vertex with two faces on each side (valence 4, the sharp edges opposite) or one face
            // pair at the boundary (valence 3).
            let adjacent = faces_at[v].iter().any(|&f| {
                mesh.face_edges(f).contains(&(sharp[0] as u32)) && mesh.face_edges(f).contains(&(sharp[1] as u32))
            });
            let regular = (edges_at[v].len() == 4 && faces == 4 && !adjacent) || (edges_at[v].len() == 3 && faces == 2);
            if regular {
                limits[v] =
                    Some((points[other(sharp[0], v)] + points[v] * 4.0 + points[other(sharp[1], v)]) * (1.0 / 6.0));
            }
        } else if sharp.is_empty() && faces == 4 && edges_at[v].len() == 4 {
            let mut sum = points[v] * 16.0;
            for &e in &edges_at[v] {
                sum = sum + points[other(e, v)] * 4.0;
            }
            for &f in &faces_at[v] {
                let corners = mesh.face_vertices(f);
                let at = corners.iter().position(|&c| c as usize == v).expect("a corner");
                sum = sum + points[corners[(at + 2) % 4] as usize];
            }
            limits[v] = Some(sum * (1.0 / 36.0));
        }
    }
    limits
}

/// The limit points of the vertices of a mesh that are regular, without the vertices that are not.
pub(crate) fn regular_limit_points(mesh: &Mesh<Vec3>) -> Vec<Vec3> {
    regular_limit_points_by_vertex(mesh).into_iter().flatten().collect()
}

/// The limit points of the regular vertices of the cage refined `steps` times, sorted by x for a search.
pub(crate) fn deep_limit_points(cage: &Cage, steps: usize) -> Vec<Vec3> {
    let mut mesh = Mesh::from_cage(cage, |id, _| cage.vertex(id).position());
    for _ in 0..steps {
        mesh = mesh.refine().mesh;
    }
    let mut limits = regular_limit_points(&mesh);
    limits.sort_by(|a, b| a.x.total_cmp(&b.x));
    limits
}

/// The distance from `p` to the nearest of the points sorted by x, searched in the window of x within `reach`.
pub(crate) fn nearest_within(sorted: &[Vec3], p: Vec3, reach: f64) -> f64 {
    let from = sorted.partition_point(|q| q.x < p.x - reach);
    let mut best = f64::INFINITY;
    for q in &sorted[from..] {
        if q.x > p.x + reach {
            break;
        }
        best = best.min(q.dist(p));
    }
    best
}

/// The iso-curve points of a side piece of a face against the points of its edge, at `samples` places: the largest
/// distance, over every side of every face.
pub(crate) fn worst_edge_gap(complex: &Complex, samples: usize) -> f64 {
    let mut worst: f64 = 0.0;
    for face in complex.faces() {
        let range = face.surface.knot_range();
        for (side, list) in face.sides.iter().enumerate() {
            for use_of in list {
                let edge = &complex.edges()[use_of.edge];
                let same_direction = use_of.forward != LISTING_REVERSED[side];
                let (lo, hi) = (use_of.range.lo(), use_of.range.hi());
                let (e_lo, e_hi) = (edge.range.lo(), edge.range.hi());
                for k in 0..samples {
                    let f = k as f64 / (samples - 1) as f64;
                    let t = lo + f * (hi - lo);
                    let (u, v) = match side {
                        0 => (t, range.min.y),
                        1 => (range.max.x, t),
                        2 => (t, range.max.y),
                        _ => (range.min.x, t),
                    };
                    let on_face = face.surface.eval(u, v);
                    let g = if same_direction { f } else { 1.0 - f };
                    let on_edge = edge.curve.eval(e_lo + g * (e_hi - e_lo));
                    worst = worst.max(on_face.dist(on_edge));
                }
            }
        }
    }
    worst
}

/// The vertices of the complex against the corners of the surfaces of the faces: the largest distance.
pub(crate) fn worst_vertex_gap(complex: &Complex) -> f64 {
    let mut worst: f64 = 0.0;
    for face in complex.faces() {
        let range = face.surface.knot_range();
        let corners = [
            (range.min.x, range.min.y),
            (range.max.x, range.min.y),
            (range.max.x, range.max.y),
            (range.min.x, range.max.y),
        ];
        let periodic = [
            face.surface.u_knots().is_periodic(),
            face.surface.v_knots().is_periodic(),
        ];
        if periodic[0] || periodic[1] {
            continue;
        }
        for ((u, v), side) in corners.iter().zip([0usize, 1, 2, 3]) {
            let p = face.surface.eval(*u, *v);
            let nearest = complex
                .vertices()
                .iter()
                .map(|q| q.dist(p))
                .fold(f64::INFINITY, f64::min);
            let _ = side;
            worst = worst.max(nearest);
        }
    }
    worst
}

/// The largest angle, in rad, between the normals of the two faces beside every smooth edge, at `samples` places.
pub(crate) fn worst_smooth_edge_turn(complex: &Complex, samples: usize) -> f64 {
    let mut worst: f64 = 0.0;
    for (e, uses) in edge_users(complex).iter().enumerate() {
        if complex.edges()[e].sharp || uses.len() != 2 {
            continue;
        }
        for s in 0..samples {
            let fraction = s as f64 / (samples - 1) as f64;
            let normals: Vec<Vec3> = uses
                .iter()
                .map(|&(f, side, k)| {
                    let (u, v) = place_on_side(complex, f, side, k, fraction);
                    complex.faces()[f].surface.normal(u, v)
                })
                .collect();
            let turn = atan2(normals[0].cross(normals[1]).length(), normals[0].dot(normals[1]));
            worst = worst.max(turn);
        }
    }
    worst
}

/// The characteristic of the cage: vertices minus edges plus faces.
pub(crate) fn cage_characteristic(cage: &Cage) -> i64 {
    cage.vertex_count() as i64 - cage.edge_count() as i64 + cage.face_count() as i64
}

/// The number of faces of each kind in a complex: rectangles, caps, corner frames.
pub(crate) fn kinds(complex: &Complex) -> (usize, usize, usize) {
    let mut counts = (0, 0, 0);
    for face in complex.faces() {
        match face.kind {
            FaceKind::Rectangle => counts.0 += 1,
            FaceKind::Cap { .. } => counts.1 += 1,
            FaceKind::CornerFrame { .. } => counts.2 += 1,
        }
    }
    counts
}

/// A hundredth of the linear resolution: how far an edge and the sides of its faces may be apart.
pub(crate) const EDGE_TOLERANCE: f64 = LINEAR_RESOLUTION / 100.0;

/// The cage of the fan of a shape laid flat in the plane z = 0: V at the origin, the ends of the spokes on the unit circle
/// at equal angles over the whole turn of a closed fan, over a half turn of a crease or corner sector (a quarter turn
/// for one cell), and the points of the cells beyond them.
pub(crate) fn planar_fan(fan: FanShape) -> Cage {
    let (cage, ids) = generic_fan(fan);
    let cells = fan.cells();
    let spokes = fan.spokes();
    let total = if fan.is_closed() {
        TAU
    } else if cells == 1 {
        std::f64::consts::FRAC_PI_2
    } else {
        std::f64::consts::PI
    };
    let angle = |k: usize| total * k as f64 / cells as f64;
    let mut builder = CageBuilder::new(&cage);
    builder.set_position(ids[0], Vec3::ZERO);
    for k in 0..spokes {
        builder.set_position(ids[1 + k], Vec3::new(cos(angle(k)), sin(angle(k)), 0.0));
    }
    for k in 0..cells {
        let middle = (angle(k) + angle(k + 1)) / 2.0;
        builder.set_position(
            ids[1 + spokes + k],
            Vec3::new(1.5 * cos(middle), 1.5 * sin(middle), 0.0),
        );
    }
    builder.finish().cage
}

/// The cage of a single polygon with `sides` sides, laid flat on the unit circle.
pub(crate) fn polygon(sides: usize) -> Cage {
    let mut builder = CageBuilder::new(&Cage::new());
    let corners: Vec<CageVertexId> = (0..sides)
        .map(|k| {
            let angle = TAU * k as f64 / sides as f64;
            builder.add_vertex(Vec3::new(cos(angle), sin(angle), 0.0))
        })
        .collect();
    builder.add_face(&corners);
    builder.finish().cage
}

/// For every edge of the complex the uses by the sides of faces: the face, the side and the place in the list of the side.
pub(crate) fn edge_users(complex: &Complex) -> Vec<Vec<(usize, usize, usize)>> {
    let mut users: Vec<Vec<(usize, usize, usize)>> = vec![Vec::new(); complex.edges().len()];
    for (f, face) in complex.faces().iter().enumerate() {
        for (side, list) in face.sides.iter().enumerate() {
            for (k, use_of) in list.iter().enumerate() {
                users[use_of.edge].push((f, side, k));
            }
        }
    }
    users
}

/// The place (u, v) on the surface of a face at the fraction `fraction` along the piece of a side an edge covers, counted
/// in the direction of the edge.
pub(crate) fn place_on_side(complex: &Complex, f: usize, side: usize, k: usize, fraction: f64) -> (f64, f64) {
    let face = &complex.faces()[f];
    let use_of = face.sides[side][k];
    let range = face.surface.knot_range();
    let same = use_of.forward != LISTING_REVERSED[side];
    let g = if same { fraction } else { 1.0 - fraction };
    let t = use_of.range.lo() + g * (use_of.range.hi() - use_of.range.lo());
    match side {
        0 => (t, range.min.y),
        1 => (range.max.x, t),
        2 => (t, range.max.y),
        _ => (range.min.x, t),
    }
}

/// The largest relative difference of the normal curvature in the two directions along and across a smooth edge between
/// the two rectangles beside it, over `samples` places of every edge between two faces: C2 means no difference.
pub(crate) fn worst_curvature_jump(complex: &Complex, samples: usize) -> f64 {
    let mut worst: f64 = 0.0;
    for (e, uses) in edge_users(complex).iter().enumerate() {
        let rectangles = uses
            .iter()
            .all(|&(f, _, _)| matches!(complex.faces()[f].kind, FaceKind::Rectangle));
        if complex.edges()[e].sharp || uses.len() != 2 || !rectangles {
            continue;
        }
        for s in 0..samples {
            let fraction = s as f64 / (samples - 1) as f64;
            let forms: Vec<(pm_geometry::FundamentalForms, usize)> = uses
                .iter()
                .map(|&(f, side, k)| {
                    let (u, v) = place_on_side(complex, f, side, k, fraction);
                    let derivatives = complex.faces()[f].surface.derivatives(u, v, 2);
                    (derivatives.fundamental_forms().expect("a regular surface"), side)
                })
                .collect();
            let directions = |side: usize| -> (pm_numerics::Vec2, pm_numerics::Vec2) {
                if side.is_multiple_of(2) {
                    (pm_numerics::Vec2::new(1.0, 0.0), pm_numerics::Vec2::new(0.0, 1.0))
                } else {
                    (pm_numerics::Vec2::new(0.0, 1.0), pm_numerics::Vec2::new(1.0, 0.0))
                }
            };
            let curvature = |k: usize, across: bool| {
                let (along_direction, across_direction) = directions(forms[k].1);
                forms[k]
                    .0
                    .normal_curvature(if across { across_direction } else { along_direction })
            };
            for across in [false, true] {
                let (a, b) = (curvature(0, across), curvature(1, across));
                worst = worst.max((a - b).abs() / (1.0 + a.abs().max(b.abs())));
            }
        }
    }
    worst
}

/// The surface the refinement of a cage converges to, as the mesh of the limit points of the vertices that are regular, to
/// measure the distance of a point from it.
pub(crate) struct LimitMesh {
    /// The limit point of every vertex, empty where the vertex is not regular.
    points: Vec<Option<Vec3>>,
    /// The faces around every vertex.
    faces_at: Vec<Vec<usize>>,
    /// The vertices of every face.
    faces: Vec<Vec<u32>>,
    /// The vertices with a limit point, ascending by x.
    sorted: Vec<usize>,
}

impl LimitMesh {
    /// The limit mesh of the cage refined `steps` times.
    pub(crate) fn of(cage: &Cage, steps: usize) -> LimitMesh {
        let mut mesh = Mesh::from_cage(cage, |id, _| cage.vertex(id).position());
        for _ in 0..steps {
            mesh = mesh.refine().mesh;
        }
        let limits = regular_limit_points_by_vertex(&mesh);
        let mut faces_at = vec![Vec::new(); mesh.point_count()];
        for f in 0..mesh.face_count() {
            for &v in mesh.face_vertices(f) {
                faces_at[v as usize].push(f);
            }
        }
        let faces = (0..mesh.face_count()).map(|f| mesh.face_vertices(f).to_vec()).collect();
        let mut sorted: Vec<usize> = (0..limits.len()).filter(|&v| limits[v].is_some()).collect();
        sorted.sort_by(|&a, &b| {
            limits[a]
                .expect("a limit point")
                .x
                .total_cmp(&limits[b].expect("a limit point").x)
        });
        LimitMesh {
            points: limits,
            faces_at,
            faces,
            sorted,
        }
    }

    /// The distance of `p` from the mesh of the limit points, over the faces around the vertices within `reach` of it in x.
    pub(crate) fn distance(&self, p: Vec3, reach: f64) -> f64 {
        let at = |v: usize| self.points[v].expect("a limit point");
        let from = self.sorted.partition_point(|&v| at(v).x < p.x - reach);
        let mut best = f64::INFINITY;
        for &v in &self.sorted[from..] {
            if at(v).x > p.x + reach {
                break;
            }
            if at(v).dist(p) > 4.0 * best.min(reach) {
                continue;
            }
            for &f in &self.faces_at[v] {
                let corners: Vec<Option<Vec3>> = self.faces[f].iter().map(|&c| self.points[c as usize]).collect();
                if corners.iter().any(Option::is_none) {
                    continue;
                }
                let c: Vec<Vec3> = corners.into_iter().flatten().collect();
                best = best
                    .min(triangle_distance(p, c[0], c[1], c[2]))
                    .min(triangle_distance(p, c[0], c[2], c[3]));
            }
        }
        best
    }
}

/// The distance from `p` to the triangle `a b c`.
pub(crate) fn triangle_distance(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> f64 {
    // The closest point of the triangle by the regions of its plane (Ericson, Real-Time Collision Detection).
    let (ab, ac, ap) = (b - a, c - a, p - a);
    let (d1, d2) = (ab.dot(ap), ac.dot(ap));
    if d1 <= 0.0 && d2 <= 0.0 {
        return p.dist(a);
    }
    let bp = p - b;
    let (d3, d4) = (ab.dot(bp), ac.dot(bp));
    if d3 >= 0.0 && d4 <= d3 {
        return p.dist(b);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        return p.dist(a + ab * (d1 / (d1 - d3)));
    }
    let cp = p - c;
    let (d5, d6) = (ab.dot(cp), ac.dot(cp));
    if d6 >= 0.0 && d5 <= d6 {
        return p.dist(c);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        return p.dist(a + ac * (d2 / (d2 - d6)));
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        return p.dist(b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6))));
    }
    let denominator = 1.0 / (va + vb + vc);
    p.dist(a + ab * (vb * denominator) + ac * (vc * denominator))
}
