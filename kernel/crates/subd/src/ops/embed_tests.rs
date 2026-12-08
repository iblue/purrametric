//! The barycentric embedding: the places it gives, and that they make no fold on the nets of discs.

use std::f64::consts::TAU;

use pm_numerics::{Comparison, LINEAR_RESOLUTION, Vec2, classify, cos, sin};

use super::{Adjacency, barycentric};
use crate::ops::centre::Centre;
use crate::ops::disc_net::DiscNet;
use crate::ops::round::{FACES_AROUND_MIN, ring_cage_radius};

/// The quads of a grid of `m` × `m` vertices, numbered row by row, counter-clockwise.
fn square_net(m: usize) -> Vec<Vec<usize>> {
    let mut faces = Vec::new();
    for i in 0..m - 1 {
        for j in 0..m - 1 {
            let at = |a: usize, b: usize| a * m + b;
            faces.push(vec![at(i, j), at(i, j + 1), at(i + 1, j + 1), at(i + 1, j)]);
        }
    }
    faces
}

/// The vertices of the border of a grid of `m` × `m` vertices with their places on the border of the square
/// [0, m − 1]², on the lattice.
fn border(m: usize) -> Vec<(usize, Vec2)> {
    (0..m * m)
        .filter(|&v| {
            let (i, j) = (v / m, v % m);
            i == 0 || j == 0 || i == m - 1 || j == m - 1
        })
        .map(|v| (v, Vec2::new((v / m) as f64, (v % m) as f64)))
        .collect()
}

#[test]
fn the_adjacency_lists_every_neighbour_once_in_ascending_order_and_is_symmetric() {
    // Two quads sharing the side 1–2: the vertices 0 … 5.
    let faces = vec![vec![0, 1, 2, 3], vec![1, 4, 5, 2]];
    let adjacency = Adjacency::of(6, &faces);
    assert_eq!(adjacency.of_vertex(0), &[1, 3]);
    assert_eq!(adjacency.of_vertex(1), &[0, 2, 4]);
    assert_eq!(adjacency.of_vertex(2), &[1, 3, 5]);
    for vertex in 0..6 {
        for &other in adjacency.of_vertex(vertex) {
            assert!(adjacency.of_vertex(other).contains(&vertex), "{vertex} and {other}");
        }
    }
}

#[test]
fn a_square_grid_with_its_border_on_the_lattice_is_embedded_on_the_lattice() {
    // Linear functions are harmonic on a regular lattice: the inner vertices stay where the lattice puts them.
    for m in [3, 5, 9] {
        let places = barycentric(m * m, &square_net(m), &border(m));
        for (v, place) in places.iter().enumerate() {
            let (i, j) = ((v / m) as f64, (v % m) as f64);
            assert!(
                place.x.is_finite()
                    && (place.x - i).abs() < LINEAR_RESOLUTION
                    && (place.y - j).abs() < LINEAR_RESOLUTION,
                "{m} × {m}: vertex {v} at {place:?}, the lattice has ({i}, {j})"
            );
        }
    }
}

#[test]
fn a_given_vertex_keeps_its_place_and_a_free_vertex_is_the_mean_of_its_neighbours() {
    // The border is moved off the lattice: a circle's worth of places, scaled differently in x and y.
    let m = 6;
    let faces = square_net(m);
    let fixed: Vec<(usize, Vec2)> = border(m)
        .into_iter()
        .map(|(v, place)| {
            (
                v,
                Vec2::new(
                    place.x * 2.0 + 0.1 * place.y,
                    place.y * 0.5 - 0.2 * place.x * place.x / 5.0,
                ),
            )
        })
        .collect();
    let places = barycentric(m * m, &faces, &fixed);
    for &(v, place) in &fixed {
        assert_eq!(places[v], place, "the given vertex {v}");
    }
    let adjacency = Adjacency::of(m * m, &faces);
    let given: Vec<usize> = fixed.iter().map(|&(v, _)| v).collect();
    for v in (0..m * m).filter(|v| !given.contains(v)) {
        let neighbours = adjacency.of_vertex(v);
        let count = neighbours.len() as f64;
        let mean = Vec2::new(
            neighbours.iter().map(|&w| places[w].x).sum::<f64>() / count,
            neighbours.iter().map(|&w| places[w].y).sum::<f64>() / count,
        );
        assert!(
            (places[v].x - mean.x).abs() < LINEAR_RESOLUTION && (places[v].y - mean.y).abs() < LINEAR_RESOLUTION,
            "vertex {v} at {:?}, the mean of its neighbours {mean:?}",
            places[v]
        );
    }
}

#[test]
#[should_panic(expected = "no given vertex")]
fn a_net_with_no_given_vertex_has_no_embedding() {
    let _ = barycentric(4, &[vec![0, 1, 2, 3]], &[]);
}

#[test]
#[should_panic(expected = "given once")]
fn a_vertex_given_twice_is_refused() {
    let place = Vec2::new(0.0, 0.0);
    let _ = barycentric(4, &[vec![0, 1, 2, 3]], &[(0, place), (0, place)]);
}

/// The sign of the turn from the side `a → b` to the side `b → c`, against the size of the two sides.
fn turn(a: Vec2, b: Vec2, c: Vec2) -> Comparison {
    let (u, v) = (Vec2::new(b.x - a.x, b.y - a.y), Vec2::new(c.x - b.x, c.y - b.y));
    classify(u.cross(v), LINEAR_RESOLUTION * (u.length() + v.length()))
}

#[test]
fn the_embedding_of_a_disc_makes_every_face_strictly_convex_and_counter_clockwise() {
    // Tutte: the net of a disc is planar and 3-connected, its outer ring lies on a circle.
    for around in (FACES_AROUND_MIN as usize..=40).chain([63, 64, 100]) {
        for rings in [1, 2, 5] {
            let net = DiscNet::new(around, rings, Some(Centre::of(around)));
            let radius = ring_cage_radius(1.0, around);
            let fixed: Vec<(usize, Vec2)> = net
                .outer()
                .iter()
                .enumerate()
                .map(|(k, &v)| {
                    let angle = TAU * k as f64 / around as f64;
                    (v, Vec2::new(radius * cos(angle), radius * sin(angle)))
                })
                .collect();
            let places = barycentric(net.vertices, &net.faces, &fixed);
            for face in &net.faces {
                for k in 0..face.len() {
                    let (a, b, c) = (
                        places[face[k]],
                        places[face[(k + 1) % face.len()]],
                        places[face[(k + 2) % face.len()]],
                    );
                    assert_eq!(
                        turn(a, b, c),
                        Comparison::Greater,
                        "{around} faces around, {rings} rings: the face {face:?} at its corner {}",
                        (k + 1) % face.len()
                    );
                }
            }
        }
    }
}
