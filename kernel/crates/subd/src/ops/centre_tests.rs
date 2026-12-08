//! The middle of a disc without a hole: which grid a count of faces around gets, how the circle is paired with the
//! outline, and the phase of the ring.

use pm_numerics::{Vec3, cos, sin};

use super::{Centre, TRIANGLE_AROUND};
use crate::ops::FACES_PER_DIRECTION_MAX;
use crate::ops::round::ring_point;

/// The counts of faces around the tests run: every one of the smallest, and the rest up to the largest the tools accept.
fn counts() -> Vec<usize> {
    (TRIANGLE_AROUND..=40)
        .chain([
            63,
            64,
            127,
            128,
            FACES_PER_DIRECTION_MAX as usize - 1,
            FACES_PER_DIRECTION_MAX as usize,
        ])
        .collect()
}

/// The sides and the apex of a grid; fails for a triangle.
fn grid(around: usize) -> ([usize; 2], Option<usize>) {
    match Centre::of(around) {
        Centre::Grid { sides, apex } => (sides, apex),
        Centre::Triangle => panic!("{around} faces around have a triangle for their middle"),
    }
}

#[test]
fn the_smallest_ring_has_a_triangle_and_every_larger_one_a_grid_whose_sides_sum_to_half_the_faces_around() {
    assert_eq!(Centre::of(3), Centre::Triangle);
    assert_eq!(Centre::of(3).outline_len(), 3);
    for around in counts().into_iter().filter(|&n| n >= 4) {
        let ([p, q], _) = grid(around);
        assert!(p >= 1 && q >= 1, "{around}: a grid of {p} × {q}");
        assert_eq!(p + q, around / 2, "{around}: the sides sum to half the faces around");
        assert_eq!(
            Centre::of(around).outline_len(),
            2 * (around / 2),
            "{around}: the outline"
        );
    }
}

#[test]
fn an_even_count_has_the_grid_of_a_quarter_of_the_faces_around_and_no_apex() {
    for around in counts().into_iter().filter(|n| n.is_multiple_of(2)) {
        let (sides, apex) = grid(around);
        assert_eq!(sides, [around / 4, around / 2 - around / 4], "{around}");
        assert_eq!(apex, None, "{around}");
        assert!(
            (0..around).all(|k| Centre::of(around).partner(k) == k),
            "{around}: every vertex pairs its own place"
        );
    }
}

#[test]
fn an_odd_count_has_the_grid_of_the_even_count_below_it_and_its_apex_on_a_line_of_symmetry_of_the_grid() {
    for around in counts().into_iter().filter(|&n| n % 2 == 1 && n >= 5) {
        let (sides, apex) = grid(around);
        let below = grid(around - 1).0;
        let mut sorted = sides;
        sorted.sort_unstable();
        let mut sorted_below = below;
        sorted_below.sort_unstable();
        assert_eq!(
            sorted,
            sorted_below,
            "{around}: the same sides as {} faces around",
            around - 1
        );
        let apex = apex.expect("an odd count has an apex");
        if sides[0] == sides[1] {
            assert_eq!(
                apex, 0,
                "{around}: a square grid has the apex at its lower right corner"
            );
        } else {
            assert!(
                sides[1].is_multiple_of(2),
                "{around}: the right side has an even number of edges"
            );
            assert_eq!(apex, sides[1] / 2, "{around}: the apex is the middle of the right side");
        }
        assert_eq!(Centre::of(around).outline_len(), around - 1, "{around}");
    }
}

#[test]
fn the_pairing_of_the_circle_with_the_outline_visits_every_outline_vertex_in_order_and_the_apex_twice() {
    for around in counts() {
        let centre = Centre::of(around);
        let partners: Vec<usize> = (0..around).map(|k| centre.partner(k)).collect();
        assert_eq!(partners[0], 0, "{around}");
        assert_eq!(
            partners[around - 1],
            centre.outline_len() - 1,
            "{around}: the last vertex of the circle"
        );
        let repeats: Vec<usize> = (1..around).filter(|&k| partners[k] == partners[k - 1]).collect();
        let steps_by_one = (1..around).all(|k| partners[k] - partners[k - 1] <= 1);
        assert!(steps_by_one, "{around}: {partners:?}");
        match centre {
            Centre::Grid { apex: Some(apex), .. } => {
                assert_eq!(repeats, vec![apex + 1], "{around}: the apex is paired twice");
            }
            _ => assert!(repeats.is_empty(), "{around}: no vertex is paired twice"),
        }
    }
}

/// The reflection of a point about the line through the origin at the angle `axis` from the x axis, in the plane.
fn reflected(p: Vec3, axis: f64) -> Vec3 {
    let (c, s) = (cos(2.0 * axis), sin(2.0 * axis));
    Vec3::new(c * p.x + s * p.y, s * p.x - c * p.y, p.z)
}

#[test]
fn the_ring_at_the_phase_of_the_centre_is_mirror_symmetric_about_the_x_axis() {
    // The axis is the x axis for every count.
    let axis = 0.0;
    for around in counts() {
        let centre = Centre::of(around);
        let phase = centre.phase();
        let ring: Vec<Vec3> = (0..around).map(|k| ring_point(1.0, 0.0, k, around, phase)).collect();
        for p in &ring {
            let mirror = reflected(*p, axis);
            assert!(
                ring.iter().any(|q| (*q - mirror).length() < 1e-12),
                "{around}: the vertex {p:?} has no mirror image on the ring"
            );
        }
        // The axis passes through no vertex of an even ring whose right side has an odd number of edges, through two where
        // it is even (the middle of the right and of the left side), and through exactly one of an odd ring, opposite
        // the middle of the base of the triangle.
        let on_the_axis = ring
            .iter()
            .filter(|q| (**q - reflected(**q, axis)).length() < 1e-12)
            .count();
        let expected = match centre {
            Centre::Triangle | Centre::Grid { apex: Some(_), .. } => 1,
            Centre::Grid { sides, apex: None } if sides[1].is_multiple_of(2) => 2,
            Centre::Grid { apex: None, .. } => 0,
        };
        assert_eq!(on_the_axis, expected, "{around}");
    }
}

#[test]
fn the_net_of_the_middle_numbers_the_outline_first_and_has_a_face_per_cell() {
    let triangle = Centre::of(3).net();
    assert_eq!(triangle.vertices, 3);
    assert_eq!(triangle.outline, vec![0, 1, 2]);
    assert_eq!(triangle.faces, vec![vec![0, 1, 2]]);
    for around in counts().into_iter().filter(|&n| n >= 4) {
        let ([p, q], _) = grid(around);
        let net = Centre::of(around).net();
        assert_eq!(net.vertices, (p + 1) * (q + 1), "{around}");
        assert_eq!(
            net.outline,
            (0..Centre::of(around).outline_len()).collect::<Vec<_>>(),
            "{around}"
        );
        assert_eq!(net.faces.len(), p * q, "{around}");
        let mut cells = vec![0; net.vertices];
        for face in &net.faces {
            assert_eq!(face.len(), 4, "{around}");
            for &v in face {
                cells[v] += 1;
            }
        }
        // A vertex of the grid is in as many cells as its place has: 1 at a corner, 2 on a side, 4 inside; the outline is
        // the border, so it comes first.
        assert_eq!(cells.iter().filter(|&&c| c == 1).count(), 4, "{around}: the corners");
        assert!(
            (0..net.outline.len()).all(|v| cells[v] <= 2) && (net.outline.len()..net.vertices).all(|v| cells[v] == 4),
            "{around}: the outline is the border of the grid"
        );
    }
}
