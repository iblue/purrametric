//! A mesh of triangles in space with its points shared by index: the form the boundary of a solid takes once the
//! meshes of its faces are joined at their edges, and the form a file of triangles takes once its points are joined
//! by their numbers. Whether it is closed and consistently oriented, what it encloses, and its connected pieces.

use pm_numerics::{Box3, Vec3};
use std::collections::BTreeMap;

/// Points in space and triangles as three indices into them, counterclockwise seen from the side their normal points
/// to (for the boundary of a solid: from outside the material).
///
/// Invariant: every index of a triangle is below the number of points, and the three corners of a triangle differ.
/// Established by [`TriangleMesh::new`] and kept by every method that makes a mesh.
///
/// # Cost
/// 24 bytes per point and 12 per triangle.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TriangleMesh {
    points: Vec<Vec3>,
    triangles: Vec<[u32; 3]>,
}

impl TriangleMesh {
    /// The mesh of `points` and `triangles`.
    ///
    /// # Preconditions
    /// The number of points fits into `u32`; every index of a triangle is below it; the three corners of every
    /// triangle differ.
    ///
    /// # Cost
    /// O(triangles) for the check of the preconditions.
    pub fn new(points: Vec<Vec3>, triangles: Vec<[u32; 3]>) -> TriangleMesh {
        assert!(
            u32::try_from(points.len()).is_ok(),
            "the points of a mesh are numbered by u32, got {}",
            points.len()
        );
        for (i, &[a, b, c]) in triangles.iter().enumerate() {
            let n = points.len();
            assert!(
                [a, b, c].iter().all(|&k| (k as usize) < n),
                "triangle {i} of a mesh of {n} points has the corners {a}, {b}, {c}"
            );
            assert!(
                a != b && b != c && c != a,
                "triangle {i} of a mesh has three different corners, got {a}, {b}, {c}"
            );
        }
        TriangleMesh { points, triangles }
    }

    /// The points.
    pub fn points(&self) -> &[Vec3] {
        &self.points
    }

    /// The triangles, each as its corners in order.
    pub fn triangles(&self) -> &[[u32; 3]] {
        &self.triangles
    }

    /// The corners of triangle `t` in space.
    ///
    /// # Preconditions
    /// `t` is below the number of triangles.
    pub fn corners(&self, t: usize) -> [Vec3; 3] {
        self.triangles[t].map(|k| self.points[k as usize])
    }

    /// The mesh with the points of the same `key` joined into one point: at the position of the first of them in the
    /// order of the points, numbered in the order in which the kept triangles first use them; the triangles that no
    /// longer have three different corners left out, and the points no kept triangle uses. Returns the joined mesh
    /// and, per triangle kept, its index in this mesh. A key that tells every point apart gives this mesh itself
    /// where its points are numbered in the order its triangles first use them (as in every mesh this method
    /// returns), and else this mesh renumbered so. E.g. the points of a file of triangles joined by their numbers, as
    /// a reader of the file joins them.
    ///
    /// # Cost
    /// O(points · log points) for the keys, one key per point, and O(triangles); a key and an index per point while
    /// it runs.
    pub fn joined<K: Ord>(&self, key: impl Fn(Vec3) -> K) -> (TriangleMesh, Vec<u32>) {
        let mut first: BTreeMap<K, u32> = BTreeMap::new();
        let class: Vec<u32> = self
            .points
            .iter()
            .enumerate()
            .map(|(i, &p)| *first.entry(key(p)).or_insert(i as u32))
            .collect();
        drop(first);
        let mut index: Vec<Option<u32>> = vec![None; self.points.len()];
        let mut points = Vec::new();
        let mut triangles = Vec::with_capacity(self.triangles.len());
        let mut kept = Vec::with_capacity(self.triangles.len());
        for (t, corners) in self.triangles.iter().enumerate() {
            let [a, b, c] = corners.map(|k| class[k as usize]);
            if a == b || b == c || c == a {
                continue;
            }
            let corner = |k: u32, points: &mut Vec<Vec3>, index: &mut Vec<Option<u32>>| {
                *index[k as usize].get_or_insert_with(|| {
                    points.push(self.points[k as usize]);
                    (points.len() - 1) as u32
                })
            };
            triangles.push([
                corner(a, &mut points, &mut index),
                corner(b, &mut points, &mut index),
                corner(c, &mut points, &mut index),
            ]);
            kept.push(t as u32);
        }
        (TriangleMesh { points, triangles }, kept)
    }

    /// The sides (from, to) of the triangles, along their corners, for which the mesh does not hold exactly one side
    /// (to, from), or which it holds more than once: each such side once, in ascending order. Empty for a mesh that is
    /// closed and consistently oriented, in which every side of a triangle meets exactly one other triangle running the
    /// other way: no hole, no side shared by three triangles, no triangle turned against its neighbours.
    ///
    /// # Cost
    /// O(triangles · log triangles): the three sides of every triangle sorted, 12 bytes per side while it runs.
    pub fn unpaired_sides(&self) -> Vec<(u32, u32)> {
        let mut sides = self.directed_sides();
        sides.sort_unstable();
        let mut unpaired = Vec::new();
        let mut i = 0;
        while i < sides.len() {
            let (low, high) = (sides[i].0, sides[i].1);
            let end = i + sides[i..].iter().take_while(|s| (s.0, s.1) == (low, high)).count();
            // Within one undirected side, those running from the lower index come first.
            let forward = sides[i..end].iter().filter(|s| !s.2).count();
            if forward != 1 || end - i - forward != 1 {
                let mut each: Vec<(u32, u32)> = sides[i..end]
                    .iter()
                    .map(|&(a, b, reversed)| if reversed { (b, a) } else { (a, b) })
                    .collect();
                each.dedup();
                unpaired.extend(each);
            }
            i = end;
        }
        unpaired.sort_unstable();
        unpaired
    }

    /// The volume a closed mesh encloses: Σ (a − o) · ((b − o) × (c − o)) / 6 over the triangles (a, b, c), o the
    /// centre of the box of the points, which does not change the sum of a closed mesh and keeps its terms small far
    /// from the origin. Positive where the mesh is oriented outward, negative where it faces into what it encloses
    /// (the boundary of a cavity). Of a mesh with unpaired sides ([`TriangleMesh::unpaired_sides`]) the sum depends on
    /// o and encloses nothing; an empty mesh encloses 0.
    ///
    /// # Cost
    /// O(points + triangles), no allocation.
    pub fn volume(&self) -> f64 {
        if self.triangles.is_empty() {
            return 0.0;
        }
        let o = Box3::from_points(self.points.iter().copied()).center();
        self.triangles
            .iter()
            .map(|t| {
                let [a, b, c] = t.map(|k| self.points[k as usize] - o);
                a.dot(b.cross(c))
            })
            .sum::<f64>()
            / 6.0
    }

    /// The pieces of the mesh: the sets of triangles connected through shared sides (two triangles that only share a
    /// corner are in different pieces), each as a mesh of its own with its triangles in their order here and its
    /// points in the order of their first use; the pieces in the order of their first triangles.
    ///
    /// # Cost
    /// O(triangles · log triangles) for the sides, and a copy of the mesh.
    pub fn pieces(&self) -> Vec<TriangleMesh> {
        // Union of the triangles at every side, by the smallest triangle of each set.
        let mut parent: Vec<u32> = (0..self.triangles.len() as u32).collect();
        fn root(parent: &mut [u32], mut t: u32) -> u32 {
            while parent[t as usize] != t {
                let up = parent[parent[t as usize] as usize];
                parent[t as usize] = up;
                t = up;
            }
            t
        }
        let mut sides: Vec<(u32, u32, u32)> = Vec::with_capacity(3 * self.triangles.len());
        for (t, corners) in self.triangles.iter().enumerate() {
            for i in 0..3 {
                let (a, b) = (corners[i], corners[(i + 1) % 3]);
                sides.push((a.min(b), a.max(b), t as u32));
            }
        }
        sides.sort_unstable();
        for pair in sides.windows(2) {
            if (pair[0].0, pair[0].1) == (pair[1].0, pair[1].1) {
                let (x, y) = (root(&mut parent, pair[0].2), root(&mut parent, pair[1].2));
                let (low, high) = (x.min(y), x.max(y));
                parent[high as usize] = low;
            }
        }
        /// A piece while its triangles are collected: its mesh so far, and the index in it of every point of the
        /// whole mesh it uses.
        struct Piece {
            mesh: TriangleMesh,
            index: BTreeMap<u32, u32>,
        }
        let mut piece_of: BTreeMap<u32, usize> = BTreeMap::new();
        let mut pieces: Vec<Piece> = Vec::new();
        for (t, corners) in self.triangles.iter().enumerate() {
            let r = root(&mut parent, t as u32);
            let k = *piece_of.entry(r).or_insert_with(|| {
                pieces.push(Piece {
                    mesh: TriangleMesh {
                        points: Vec::new(),
                        triangles: Vec::new(),
                    },
                    index: BTreeMap::new(),
                });
                pieces.len() - 1
            });
            let Piece { mesh, index } = &mut pieces[k];
            let triangle = corners.map(|c| {
                *index.entry(c).or_insert_with(|| {
                    mesh.points.push(self.points[c as usize]);
                    (mesh.points.len() - 1) as u32
                })
            });
            mesh.triangles.push(triangle);
        }
        pieces.into_iter().map(|piece| piece.mesh).collect()
    }

    /// The Euler characteristic V − E + F of the mesh: the points its triangles use, its sides (each pair of
    /// corners once, whichever way its triangles run along it) and its triangles. 2 − 2G for a closed piece of genus G.
    ///
    /// # Cost
    /// O(triangles · log triangles) for the sides.
    pub fn euler_characteristic(&self) -> i64 {
        let mut sides: Vec<(u32, u32, bool)> = self.directed_sides();
        sides.sort_unstable();
        sides.dedup_by_key(|s| (s.0, s.1));
        let mut used = vec![false; self.points.len()];
        for &k in self.triangles.iter().flatten() {
            used[k as usize] = true;
        }
        let points = used.iter().filter(|&&u| u).count();
        points as i64 - sides.len() as i64 + self.triangles.len() as i64
    }

    /// The three sides of every triangle as (lower corner, higher corner, whether the triangle runs from the higher to
    /// the lower).
    fn directed_sides(&self) -> Vec<(u32, u32, bool)> {
        let mut sides = Vec::with_capacity(3 * self.triangles.len());
        for corners in &self.triangles {
            for i in 0..3 {
                let (a, b) = (corners[i], corners[(i + 1) % 3]);
                sides.push((a.min(b), a.max(b), a > b));
            }
        }
        sides
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The corners of the tetrahedron with the corner at the origin and the three unit points, of volume 1/6.
    fn corners() -> Vec<Vec3> {
        vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z]
    }

    /// Its four triangles, oriented outward.
    fn tetrahedron() -> TriangleMesh {
        TriangleMesh::new(corners(), vec![[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]])
    }

    /// The octahedron with the corners ±X, ±Y, ±Z, oriented outward, of volume 4/3, its points numbered in the order
    /// its triangles first use them.
    fn octahedron() -> TriangleMesh {
        let points = vec![Vec3::X, Vec3::Y, Vec3::Z, -Vec3::X, -Vec3::Y, -Vec3::Z];
        let (x, y, z, nx, ny, nz) = (0, 1, 2, 3, 4, 5);
        let triangles = vec![
            [x, y, z],
            [y, nx, z],
            [nx, ny, z],
            [ny, x, z],
            [y, x, nz],
            [nx, y, nz],
            [ny, nx, nz],
            [x, ny, nz],
        ];
        TriangleMesh::new(points, triangles)
    }

    #[test]
    fn a_tetrahedron_is_closed_and_encloses_its_volume() {
        let mesh = tetrahedron();
        assert!(mesh.unpaired_sides().is_empty());
        assert!((mesh.volume() - 1.0 / 6.0).abs() < 1e-15);
        assert_eq!(mesh.euler_characteristic(), 2);
        // One piece, its points numbered in the order its triangles first use them.
        let pieces = mesh.pieces();
        assert_eq!(pieces.len(), 1);
        assert_eq!(pieces[0].points(), &[Vec3::ZERO, Vec3::Y, Vec3::X, Vec3::Z]);
        assert_eq!(pieces[0].triangles(), &[[0, 1, 2], [0, 2, 3], [0, 3, 1], [2, 1, 3]]);
    }

    #[test]
    fn a_tetrahedron_without_a_triangle_has_the_three_sides_of_its_hole_unpaired() {
        let mut triangles = tetrahedron().triangles().to_vec();
        triangles.remove(3);
        let open = TriangleMesh::new(corners(), triangles);
        assert_eq!(open.unpaired_sides(), vec![(1, 3), (2, 1), (3, 2)]);
        assert_eq!(open.euler_characteristic(), 1);
    }

    #[test]
    fn two_tetrahedra_on_one_triangle_report_the_sides_three_triangles_use() {
        // The second tetrahedron stands on the triangle (1, 2, 3) of the first, its apex at (1, 1, 1), the triangle
        // they share held once.
        let mut points = corners();
        points.push(Vec3::new(1.0, 1.0, 1.0));
        let triangles = vec![
            [0, 2, 1],
            [0, 1, 3],
            [0, 3, 2],
            [1, 2, 3],
            [1, 2, 4],
            [2, 3, 4],
            [3, 1, 4],
        ];
        let mesh = TriangleMesh::new(points, triangles);
        assert_eq!(
            mesh.unpaired_sides(),
            vec![(1, 2), (1, 3), (2, 1), (2, 3), (3, 1), (3, 2)]
        );
    }

    #[test]
    fn a_turned_triangle_reports_its_sides_and_a_turned_mesh_the_opposite_volume() {
        let mut triangles = tetrahedron().triangles().to_vec();
        triangles[3] = [1, 3, 2];
        let turned_one = TriangleMesh::new(corners(), triangles);
        // Each side of the turned triangle runs as the side of its neighbour does.
        assert_eq!(turned_one.unpaired_sides(), vec![(1, 3), (2, 1), (3, 2)]);
        let all_turned: Vec<[u32; 3]> = tetrahedron().triangles().iter().map(|&[a, b, c]| [a, c, b]).collect();
        let inward = TriangleMesh::new(corners(), all_turned);
        assert!(inward.unpaired_sides().is_empty());
        assert!((inward.volume() + 1.0 / 6.0).abs() < 1e-15);
    }

    #[test]
    fn joining_by_a_key_that_tells_every_point_apart_gives_the_mesh_itself() {
        let mesh = octahedron();
        let (joined, kept) = mesh.joined(|p| [p.x, p.y, p.z].map(f64::to_bits));
        assert_eq!(joined, mesh);
        assert_eq!(kept, (0..8).collect::<Vec<u32>>());
    }

    #[test]
    fn an_octahedron_with_every_point_doubled_is_closed_once_joined_by_position() {
        // Every triangle has corners of its own: 24 points, no side shared.
        let octahedron = octahedron();
        let mut points = Vec::new();
        let mut triangles = Vec::new();
        for t in 0..8 {
            let [a, b, c] = octahedron.corners(t);
            let first = points.len() as u32;
            points.extend([a, b, c]);
            triangles.push([first, first + 1, first + 2]);
        }
        let apart = TriangleMesh::new(points, triangles);
        assert_eq!(apart.unpaired_sides().len(), 24);
        assert_eq!(apart.pieces().len(), 8);
        let (joined, kept) = apart.joined(|p| [p.x, p.y, p.z].map(f64::to_bits));
        assert!(joined.unpaired_sides().is_empty());
        assert_eq!((joined.points().len(), kept.len()), (6, 8));
        assert!((joined.volume() - 4.0 / 3.0).abs() < 1e-15);
        assert_eq!(joined.euler_characteristic(), 2);
    }

    #[test]
    fn a_triangle_whose_corners_join_drops_out_with_the_point_only_it_used() {
        // A sliver on the side (1, 2) of the tetrahedron whose third corner lies on the corner 1: joined by position
        // it has two corners at one point.
        let mut points = corners();
        points.push(Vec3::X);
        points.push(Vec3::new(5.0, 5.0, 5.0));
        let mut triangles = tetrahedron().triangles().to_vec();
        triangles.insert(1, [1, 2, 4]);
        triangles.push([4, 5, 2]);
        let mesh = TriangleMesh::new(points, triangles);
        let (joined, kept) = mesh.joined(|p| [p.x, p.y, p.z].map(f64::to_bits));
        assert_eq!(kept, vec![0, 2, 3, 4, 5]);
        assert_eq!(joined.points().len(), 5);
        assert_eq!(joined.triangles()[4], [2, 4, 1]);
    }

    #[test]
    fn two_tetrahedra_apart_are_two_pieces_and_a_corner_shared_does_not_join_them() {
        let mut points = corners();
        points.extend([
            Vec3::new(-1.0, 0.0, 0.0),
            Vec3::new(0.0, -1.0, 0.0),
            Vec3::new(0.0, 0.0, -1.0),
        ]);
        let mut triangles = tetrahedron().triangles().to_vec();
        // The second shares the corner 0 with the first, mirrored through the origin.
        triangles.extend([[0, 4, 5], [0, 6, 4], [0, 5, 6], [4, 6, 5]]);
        let mesh = TriangleMesh::new(points, triangles);
        assert!(mesh.unpaired_sides().is_empty());
        let pieces = mesh.pieces();
        assert_eq!(pieces.len(), 2);
        assert!(
            pieces
                .iter()
                .all(|p| p.euler_characteristic() == 2 && p.points().len() == 4)
        );
        assert!(pieces.iter().all(|p| (p.volume() - 1.0 / 6.0).abs() < 1e-15));
        assert_eq!(mesh.euler_characteristic(), 3);
    }

    #[test]
    #[should_panic(expected = "three different corners")]
    fn a_triangle_with_a_corner_twice_is_a_bug() {
        TriangleMesh::new(corners(), vec![[0, 1, 1]]);
    }
}
