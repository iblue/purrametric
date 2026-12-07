//! What the tests of the surface share: cages of every kind of situation of the table of the cases (a tube, a torus, a
//! sphere with poles, a prism, two components, creased loops, a dart, semi-sharp edges), a whole refinement of a cage to
//! its limit points, and the checks of a complex: its edges against the sides of its faces, its vertices, its smooth
//! edges, its characteristic.

use pm_geometry::SurfaceEval;
use pm_numerics::{LINEAR_RESOLUTION, SplitMix64, Vec3, cos, sin};
use std::f64::consts::TAU;

use crate::builder::CageBuilder;
use crate::cage::Cage;
use crate::complex::{Complex, FaceKind};
use crate::fan::FanShape;
use crate::ids::{CageEdgeId, CageVertexId};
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

/// The cage with the edges of `edges` (pairs of vertex numbers) tagged.
pub(crate) fn tagged_between(cage: &Cage, edges: &[(u32, u32)], sharpness: Sharpness) -> Cage {
    let mut builder = CageBuilder::new(cage);
    for &(a, b) in edges {
        let (a, b) = (
            cage.vertex_by_number(a).expect("a vertex"),
            cage.vertex_by_number(b).expect("a vertex"),
        );
        let edge: CageEdgeId = builder.edge_between(a, b).expect("an edge between the vertices");
        builder.set_sharpness(edge, sharpness);
    }
    builder.finish().cage
}

/// The cage with the vertex of this number tagged as a corner.
pub(crate) fn with_corner(cage: &Cage, vertex: u32) -> Cage {
    let mut builder = CageBuilder::new(cage);
    builder.set_corner(cage.vertex_by_number(vertex).expect("a vertex"), true);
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
pub(crate) fn regular_limit_points(mesh: &Mesh<Vec3>) -> Vec<Vec3> {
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
    let mut limits = Vec::new();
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
            limits.push(points[v]);
        } else if sharp.len() == 2 {
            // A crease through the vertex with two faces on each side (valence 4, the sharp edges opposite) or one face
            // pair at the boundary (valence 3).
            let adjacent = faces_at[v].iter().any(|&f| {
                mesh.face_edges(f).contains(&(sharp[0] as u32)) && mesh.face_edges(f).contains(&(sharp[1] as u32))
            });
            let regular = (edges_at[v].len() == 4 && faces == 4 && !adjacent) || (edges_at[v].len() == 3 && faces == 2);
            if regular {
                limits.push((points[other(sharp[0], v)] + points[v] * 4.0 + points[other(sharp[1], v)]) * (1.0 / 6.0));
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
            limits.push(sum * (1.0 / 36.0));
        }
    }
    limits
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
    let mut users: Vec<Vec<(usize, usize, usize)>> = vec![Vec::new(); complex.edges().len()];
    for (f, face) in complex.faces().iter().enumerate() {
        for (side, list) in face.sides.iter().enumerate() {
            for (k, use_of) in list.iter().enumerate() {
                users[use_of.edge].push((f, side, k));
            }
        }
    }
    let mut worst: f64 = 0.0;
    for (e, uses) in users.iter().enumerate() {
        let edge = &complex.edges()[e];
        if edge.sharp || uses.len() != 2 {
            continue;
        }
        let normals: Vec<Vec<Vec3>> = uses
            .iter()
            .map(|&(f, side, k)| {
                let face = &complex.faces()[f];
                let use_of = face.sides[side][k];
                let range = face.surface.knot_range();
                let same = use_of.forward != LISTING_REVERSED[side];
                (0..samples)
                    .map(|s| {
                        let fraction = s as f64 / (samples - 1) as f64;
                        let g = if same { fraction } else { 1.0 - fraction };
                        let t = use_of.range.lo() + g * (use_of.range.hi() - use_of.range.lo());
                        let (u, v) = match side {
                            0 => (t, range.min.y),
                            1 => (range.max.x, t),
                            2 => (t, range.max.y),
                            _ => (range.min.x, t),
                        };
                        face.surface.normal(u, v)
                    })
                    .collect()
            })
            .collect();
        for s in 0..samples {
            // The two faces run along the edge in the same direction or in opposite ones; compare place for place by
            // the fraction along the edge, which the first face's samples follow.
            let (a, b) = (normals[0][s], normals[1][s]);
            let _ = a.dot(b);
            let turn = a.cross(b).length().atan2(a.dot(b));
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
