//! The mesh of the display: per face of the complex a grid of triangles, with the density chosen from a chord tolerance.
//!
//! Every face is a rectangle of cells (or one cell of a cap), so its mesh is a grid: each side of a cell of level ℓ has
//! max(D / 2^(ℓ−1), 1) segments, D the density of the view, a power of two. A side of a cell of level 1 has D segments, a
//! side of a cell of level 2 half as many, so that a side of a face has D segments per side of a cell of level 1 it runs
//! along whatever the level, and neighbouring faces sample their common side at the same places. The points on the sides
//! of a face are the points of the edges of the complex, evaluated at the same parameters whichever face asks, so the
//! faces beside an edge have bitwise equal points along it.

use std::sync::Arc;

use pm_numerics::{Vec3, larger_exact, sqrt};

use crate::complex::{Complex, ComplexFace, SideEdge};
use crate::frame::{CAP_DEGREE, FRAME_DEGREE};
use crate::joints::LISTING_REVERSED;
use crate::layout::{Geometry, Layout};

/// The greatest density of the view: a side of a cell of level 1 has at most this many segments.
pub const SUBD_DENSITY_MAX: u32 = 16;

/// The most triangles a mesh of the view has: what the viewer draws at full frame rate on integrated graphics, the same
/// order as a large part.
pub const SUBD_TRIANGLES_MAX: usize = 2_000_000;

/// How far the chord of a segment lies from a curve whose second derivative is bounded by M and whose segment has the
/// parameter length h: M h² / 8. The divisor 8 belongs to the formula.
const CHORD_DIVISOR: f64 = 8.0;

/// The mesh of one face: a grid of triangles with a point, a normal, and the face of the cage of every triangle.
///
/// Invariant: `normals` and `positions` have the same length; every triangle indexes them; `cage_faces` has an entry per
/// triangle, the number of the face of the cage the triangle lies in. The triangles run counter-clockwise seen from the
/// side the normals point to, which is the side of the faces of the cage.
#[derive(Clone, Debug, PartialEq)]
pub struct FaceMesh {
    /// The points of the grid, row by row along u.
    pub positions: Vec<Vec3>,
    /// The unit normal at every point.
    pub normals: Vec<Vec3>,
    /// The triangles, as three indices of the points.
    pub triangles: Vec<[u32; 3]>,
    /// For every triangle the number of the face of the cage it lies in.
    pub cage_faces: Vec<u32>,
}

/// The meshes of all faces of a complex at one density.
///
/// Invariant: `faces` has an entry per face of the complex, in its order. Established by [`Layout::mesh`].
#[derive(Clone, Debug)]
pub struct SurfaceMesh {
    /// The density the meshes were made at.
    pub density: u32,
    /// The mesh of every face.
    pub faces: Vec<Arc<FaceMesh>>,
}

impl SurfaceMesh {
    /// The number of triangles of all faces.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::{Anchor, BoxParameters, Cage, CageOp, NoGeometry, Placement, SubdFaces};
    ///
    /// let op = CageOp::Box(BoxParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 1.0,
    ///     width: 1.0,
    ///     height: 1.0,
    ///     faces: [1, 1, 1],
    /// });
    /// let cage = Cage::new().apply(&op, &NoGeometry).expect("a box").cage;
    /// let layout = cage.layout(SubdFaces::Merged).expect("a box has a layout");
    /// let complex = layout.surface(&cage.positions()).expect("a box has a surface");
    /// // 24 caps, each a grid of 2 × 2 quads of two triangles.
    /// assert_eq!(layout.mesh(&complex, 2).triangle_count(), 24 * 8);
    /// ```
    pub fn triangle_count(&self) -> usize {
        self.faces.iter().map(|face| face.triangles.len()).sum()
    }
}

impl Layout {
    /// The segments along a side of a cell of level `level` at the density `density`.
    fn segments(level: u8, density: u32) -> usize {
        (density >> (level - 1)).max(1) as usize
    }

    /// The density at which no face of the complex has a chord longer than `chord` from its curve, within the bounds of
    /// the view.
    ///
    /// The chord error of a segment is M h² / 8 for a second derivative of at most M along it and h its length in the
    /// parameter. M is bounded by the second differences of the control net (for a cap of degree n by n (n − 1) times
    /// them), h is 1 / q for q segments per cell. D is the smallest power of two for which every face has
    /// the error within `chord`, at least 2^(top level − 1) (so that every cell side has a segment and neighbours meet),
    /// at most [`SUBD_DENSITY_MAX`], and at most what keeps the triangles below [`SUBD_TRIANGLES_MAX`].
    ///
    /// # Parameters
    /// - `complex`: the complex of this layout.
    /// - `chord`: the largest distance of a chord from the surface that the view accepts, in model units.
    ///
    /// # Preconditions
    /// `chord` > 0.
    ///
    /// # Cost
    /// O(control points), no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::{Anchor, BoxParameters, Cage, CageOp, NoGeometry, Placement, SubdFaces};
    ///
    /// let op = CageOp::Box(BoxParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 10.0,
    ///     width: 10.0,
    ///     height: 10.0,
    ///     faces: [2, 2, 2],
    /// });
    /// let cage = Cage::new().apply(&op, &NoGeometry).expect("a box").cage;
    /// let layout = cage.layout(SubdFaces::Merged).expect("a box has a layout");
    /// let complex = layout.surface(&cage.positions()).expect("a box has a surface");
    /// // A finer chord tolerance needs a density at least as high.
    /// assert!(layout.mesh_density(&complex, 0.001) >= layout.mesh_density(&complex, 1.0));
    /// ```
    pub fn mesh_density(&self, complex: &Complex, chord: f64) -> u32 {
        assert!(
            chord.is_finite()
                && pm_numerics::compare_exact(chord, 0.0, "a tolerance given by the caller")
                    == std::cmp::Ordering::Greater,
            "a positive chord tolerance"
        );
        let least = self.least_density();
        let mut needed = least;
        for (patch, face) in self.patches.iter().zip(complex.faces()) {
            let bound = second_derivative_bound(face);
            // q segments per cell: M / (8 q²) ≤ chord, so q ≥ √(M / (8 chord)); D = q · 2^(level − 1).
            let segments = (sqrt(bound / (CHORD_DIVISOR * chord)).ceil() as u32).max(1);
            let density = segments.next_power_of_two() << (patch.level - 1);
            needed = needed.max(density);
        }
        let mut density = needed.min(SUBD_DENSITY_MAX).max(least);
        while density > least && self.triangle_count(density) > SUBD_TRIANGLES_MAX {
            density /= 2;
        }
        density
    }

    /// The lowest density a mesh of this layout can have: 2^(top level − 1), so that a side of a cell of the highest
    /// level has a segment.
    ///
    /// # Cost
    /// O(cells).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::{Anchor, BoxParameters, Cage, CageOp, NoGeometry, Placement, SubdFaces};
    ///
    /// let op = CageOp::Box(BoxParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 1.0,
    ///     width: 1.0,
    ///     height: 1.0,
    ///     faces: [1, 1, 1],
    /// });
    /// let cage = Cage::new().apply(&op, &NoGeometry).expect("a box").cage;
    /// let layout = cage.layout(SubdFaces::Merged).expect("a box has a layout");
    /// // The caps of a cube are cells of level 1: every side has a segment at density 1.
    /// assert_eq!(layout.least_density(), 1);
    /// ```
    pub fn least_density(&self) -> u32 {
        let top = self.levels.iter().copied().max().unwrap_or(1);
        1u32 << (top - 1)
    }

    /// The number of triangles of the mesh at a density.
    fn triangle_count(&self, density: u32) -> usize {
        self.patches
            .iter()
            .map(|patch| {
                let q = Layout::segments(patch.level, density);
                let (m, n) = match &patch.geometry {
                    Geometry::Rectangle { size, .. } => (size[0], size[1]),
                    Geometry::Cell { .. } => (1, 1),
                };
                2 * m * n * q * q
            })
            .sum()
    }

    /// The meshes of all faces of the complex at a density.
    ///
    /// # Parameters
    /// - `complex`: the complex of this layout.
    /// - `density`: a power of two from 2^(top level − 1) to [`SUBD_DENSITY_MAX`], as [`Layout::mesh_density`] gives.
    ///
    /// # Returns
    /// One mesh per face. Faces beside an edge have bitwise equal points along it.
    ///
    /// # Preconditions
    /// `density` is a power of two and at least 2^(top level − 1), so that every side of a cell has a segment.
    ///
    /// # Cost
    /// Per face the basis of the surface once per parameter of the grid in each direction ([`NurbsSurface::grid`]), and
    /// per point the sum over the (p + 1)(q + 1) control points of its piece with the rows it shares with the points
    /// beside it weighed once; allocation of the meshes and of the bases of a face only.
    ///
    /// [`NurbsSurface::grid`]: pm_geometry::NurbsSurface::grid
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::{Anchor, BoxParameters, Cage, CageOp, NoGeometry, Placement, SubdFaces};
    ///
    /// let op = CageOp::Box(BoxParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 1.0,
    ///     width: 1.0,
    ///     height: 1.0,
    ///     faces: [1, 1, 1],
    /// });
    /// let cage = Cage::new().apply(&op, &NoGeometry).expect("a box").cage;
    /// let layout = cage.layout(SubdFaces::Merged).expect("a box has a layout");
    /// let complex = layout.surface(&cage.positions()).expect("a box has a surface");
    /// let mesh = layout.mesh(&complex, 2);
    /// // 24 caps, each a grid of 2 × 2 quads: 8 triangles.
    /// assert_eq!(mesh.triangle_count(), 24 * 8);
    /// ```
    pub fn mesh(&self, complex: &Complex, density: u32) -> SurfaceMesh {
        self.check_density(density);
        let faces = (0..self.patches.len())
            .map(|patch| Arc::new(self.face_mesh(patch, complex, density)))
            .collect();
        SurfaceMesh { density, faces }
    }

    /// The meshes of the complex `after` from those of the complex `before` at the same density: the mesh of a face that
    /// the two share is the one before, the others are made again.
    ///
    /// # Parameters
    /// - `before`: the meshes of `complex_before`.
    /// - `complex_before`: the complex the meshes were made for.
    /// - `after`: the complex after an update of this layout from `complex_before`.
    ///
    /// # Preconditions
    /// Both complexes were made by this layout; `after` by [`Layout::update`] from `complex_before` (so its shared faces
    /// are unchanged and so are their edges).
    ///
    /// # Cost
    /// The meshes of the faces that changed, and the list of the meshes of the faces, O(faces) shared references.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    /// use pm_geometry::Frame;
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Anchor, BoxParameters, Cage, CageOp, NoGeometry, Placement, SubdFaces};
    ///
    /// let op = CageOp::Box(BoxParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 1.0,
    ///     width: 1.0,
    ///     height: 1.0,
    ///     faces: [3, 3, 3],
    /// });
    /// let cage = Cage::new().apply(&op, &NoGeometry).expect("a box").cage;
    /// let layout = cage.layout(SubdFaces::Merged).expect("a box has a layout");
    /// let mut positions = cage.positions();
    /// let before = layout.surface(&positions).expect("a box");
    /// let meshes = layout.mesh(&before, 2);
    /// positions[0] = positions[0] + Vec3::new(-0.05, -0.05, -0.05);
    /// let after = layout.update(&before, &positions, &[0]).expect("a box with a corner moved");
    /// let updated = layout.update_mesh(&meshes, &before, &after);
    /// assert!(updated.faces.iter().zip(&meshes.faces).any(|(a, b)| Arc::ptr_eq(a, b)));
    /// ```
    pub fn update_mesh(&self, before: &SurfaceMesh, complex_before: &Complex, after: &Complex) -> SurfaceMesh {
        let faces = (0..self.patches.len())
            .map(|patch| {
                if Arc::ptr_eq(&complex_before.faces()[patch], &after.faces()[patch]) {
                    Arc::clone(&before.faces[patch])
                } else {
                    Arc::new(self.face_mesh(patch, after, before.density))
                }
            })
            .collect();
        SurfaceMesh {
            density: before.density,
            faces,
        }
    }

    fn check_density(&self, density: u32) {
        assert!(
            density.is_power_of_two() && density >= self.least_density(),
            "a density is a power of two of at least 2^(top level − 1), got {density}"
        );
    }

    /// The mesh of the face of patch `patch`.
    fn face_mesh(&self, patch: usize, complex: &Complex, density: u32) -> FaceMesh {
        let data = &self.patches[patch];
        let face: &ComplexFace = &complex.faces()[patch];
        let q = Layout::segments(data.level, density);
        let (m, n, faces): (usize, usize, &[u32]) = match &data.geometry {
            Geometry::Rectangle { size, faces, .. } => (size[0], size[1], faces),
            Geometry::Cell { .. } => (1, 1, &data.cage_faces[..1]),
        };
        let range = face.surface.knot_range();
        let (u0, v0) = (range.min.x, range.min.y);
        let (nu, nv) = (m * q + 1, n * q + 1);
        let sign = if face.reversed { -1.0 } else { 1.0 };
        let us: Vec<f64> = (0..nu).map(|i| u0 + i as f64 / q as f64).collect();
        let vs: Vec<f64> = (0..nv).map(|j| v0 + j as f64 / q as f64).collect();
        let mut positions = vec![Vec3::ZERO; nu * nv];
        let mut normals = vec![Vec3::ZERO; nu * nv];
        face.surface.grid(&us, &vs, 1).for_each(|i, j, at| {
            positions[i * nv + j] = at.at(0, 0);
            let normal = at.at(1, 0).cross(at.at(0, 1)).normalized().unwrap_or(Vec3::ZERO);
            normals[i * nv + j] = normal * sign;
        });
        // The points along the sides are those of the edges, so that the faces beside an edge agree to the bit.
        for (side, list) in face.sides.iter().enumerate() {
            for use_of in list {
                place_on_edge(complex, face, side, use_of, Grid { q, nu, nv }, &mut positions);
            }
        }
        // The two triangles of every quad, row by row along u, the cells of the rectangle in the order of its net.
        let mut triangles = Vec::with_capacity(2 * m * n * q * q);
        let mut cage_faces = Vec::with_capacity(2 * m * n * q * q);
        let index = |i: usize, j: usize| (i * nv + j) as u32;
        for cell_i in 0..m {
            for step_i in 0..q {
                let i = cell_i * q + step_i;
                for cell_j in 0..n {
                    let cage_face = self.cage.control.face_numbers[faces[cell_i * n + cell_j] as usize];
                    for step_j in 0..q {
                        let j = cell_j * q + step_j;
                        let (a, b, c, d) = (index(i, j), index(i + 1, j), index(i + 1, j + 1), index(i, j + 1));
                        if face.reversed {
                            triangles.extend([[a, c, b], [a, d, c]]);
                        } else {
                            triangles.extend([[a, b, c], [a, c, d]]);
                        }
                        cage_faces.extend([cage_face, cage_face]);
                    }
                }
            }
        }
        FaceMesh {
            positions,
            normals,
            triangles,
            cage_faces,
        }
    }
}

/// The grid of the points of a face: q segments per cell, nu × nv points, row by row along u.
#[derive(Clone, Copy)]
pub(crate) struct Grid {
    pub(crate) q: usize,
    pub(crate) nu: usize,
    pub(crate) nv: usize,
}

/// The places in the grid of the points along the piece of a side that an edge covers, in the order of the edge: the
/// point k of the piece, k from 0 to the number of segments, at the place [`PieceSlots::slot`] of k.
///
/// Invariant: the places are those of a piece of the side of a grid of `nu` × `nv` points that holds `segments`
/// segments and starts at the point `from` of the side; established by [`piece_slots`].
///
/// # Cost
/// 64 bytes, `Copy`.
#[derive(Clone, Copy)]
pub(crate) struct PieceSlots {
    side: usize,
    segments: usize,
    from: usize,
    /// The points of a side that closes on itself, a ring, before its last point is its first; none for a side that
    /// does not close.
    ring: Option<usize>,
    /// Whether the places run in the direction of the edge along the side.
    same_direction: bool,
    nu: usize,
    nv: usize,
}

impl PieceSlots {
    /// The number of segments of the piece: one less than its points.
    pub(crate) fn segments(&self) -> usize {
        self.segments
    }

    /// The place in the grid of the point `k` of the piece, k from 0 to the number of segments, in the order of the edge.
    ///
    /// # Preconditions
    /// k ≤ the number of segments.
    pub(crate) fn slot(&self, k: usize) -> usize {
        let j = if self.same_direction { k } else { self.segments - k };
        // A side that closes is a ring of grid points; a piece of it may run on past its end.
        let along = match self.ring {
            Some(ring) => (self.from + j) % ring,
            None => self.from + j,
        };
        match self.side {
            0 => along * self.nv,
            1 => (self.nu - 1) * self.nv + along,
            2 => along * self.nv + (self.nv - 1),
            _ => along,
        }
    }

    /// The places of all the points of the piece, in the order of the edge.
    pub(crate) fn iter(&self) -> impl Iterator<Item = usize> + '_ {
        (0..=self.segments).map(|k| self.slot(k))
    }
}

/// The places in the grid of the points along the piece of a side that an edge covers.
///
/// # Parameters
/// - `face`: the face the grid belongs to.
/// - `side`: the side of the face.
/// - `use_of`: the use of the edge by the side.
/// - `grid`: the grid.
pub(crate) fn piece_slots(face: &ComplexFace, side: usize, use_of: &SideEdge, grid: Grid) -> PieceSlots {
    let Grid { q, nu, nv } = grid;
    let (lo, hi) = (use_of.range.lo(), use_of.range.hi());
    let along_u = side.is_multiple_of(2);
    let periodic = if along_u {
        face.surface.u_knots().is_periodic()
    } else {
        face.surface.v_knots().is_periodic()
    };
    PieceSlots {
        side,
        segments: ((hi - lo) * q as f64).round() as usize,
        from: (lo * q as f64).round() as usize,
        ring: periodic.then(|| if along_u { nu - 1 } else { nv - 1 }),
        same_direction: use_of.forward != LISTING_REVERSED[side],
        nu,
        nv,
    }
}

/// Sets the points of the grid along the piece of a side to the points of its edge: the vertices at its ends and the
/// curve between them, so that the faces beside an edge, and the edges at a vertex, agree to the bit.
fn place_on_edge(
    complex: &Complex,
    face: &ComplexFace,
    side: usize,
    use_of: &SideEdge,
    grid: Grid,
    positions: &mut [Vec3],
) {
    let edge = &complex.edges[use_of.edge];
    let slots = piece_slots(face, side, use_of, grid);
    let segments = slots.segments();
    for (j, slot) in slots.iter().enumerate() {
        positions[slot] = match edge.ends {
            Some([start, _]) if j == 0 => complex.vertices[start],
            Some([_, end]) if j == segments => complex.vertices[end],
            _ => {
                let tau = edge.range.lo() + (edge.range.hi() - edge.range.lo()) * (j as f64 / segments as f64);
                edge.curve.eval(tau)
            }
        };
    }
    // A ring closes on itself: its last point is its first.
    if edge.ends.is_none() && segments > 0 {
        positions[slots.slot(segments)] = positions[slots.slot(0)];
    }
}

/// A bound of the second derivative of the surface of a face in its own parameter: for the uniform cubic B-spline of
/// knot spacing 1 the greatest second difference of the control net, for a Bézier patch of degree n n (n − 1) times it.
fn second_derivative_bound(face: &ComplexFace) -> f64 {
    let surface = &face.surface;
    let (nu, nv) = (surface.u_knots().count(), surface.v_knots().count());
    let points = surface.points();
    let degree = surface.u_knots().degree();
    let factor = if degree == CAP_DEGREE {
        (CAP_DEGREE * (CAP_DEGREE - 1)) as f64
    } else if degree == FRAME_DEGREE && nu == FRAME_DEGREE + 1 && nv == FRAME_DEGREE + 1 {
        (FRAME_DEGREE * (FRAME_DEGREE - 1)) as f64
    } else {
        1.0
    };
    let mut bound = 0.0;
    for i in 0..nu {
        for j in 0..nv {
            let at = |a: usize, b: usize| points[a * nv + b];
            if i + 2 < nu {
                bound = larger_exact(
                    bound,
                    (at(i, j) - at(i + 1, j) * 2.0 + at(i + 2, j)).length(),
                    "a bound over a net is the largest of its second differences; a tie changes nothing",
                );
            }
            if j + 2 < nv {
                bound = larger_exact(
                    bound,
                    (at(i, j) - at(i, j + 1) * 2.0 + at(i, j + 2)).length(),
                    "a bound over a net is the largest of its second differences; a tie changes nothing",
                );
            }
        }
    }
    bound * factor
}

impl crate::Cage {
    /// Makes a lightweight preview of the entire cage after one subdivision.
    /// Corners share an area-weighted normal across smooth edges and split along creases.
    /// The two triangles of each refined quad carry its parent face number.
    ///
    /// # Preconditions
    /// The cage has valid topology.
    ///
    /// # Errors
    /// Returns none if the preview exceeds [`SUBD_TRIANGLES_MAX`] or if a normal has no direction.
    /// An empty cage has an empty preview.
    ///
    /// # Cost
    /// Eight triangles per original quad. Time O(n α(n)) and O(n) storage for n face corners.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage,CageBuilder};
    /// let mut builder=CageBuilder::new(&Cage::new());
    /// let vertices=[Vec3::ZERO,Vec3::X,Vec3::Y].map(|p|builder.add_vertex(p));
    /// builder.add_face(&vertices);
    /// let cage=builder.finish().cage;
    /// assert_eq!(cage.preview_mesh().expect("nondegenerate triangle").triangles.len(),6);
    /// ```
    pub fn preview_mesh(&self) -> Option<FaceMesh> {
        use crate::Mesh;
        use pm_numerics::DisjointSets;

        // A refined face always has four corners. Each coarse corner gives one refined face.
        const SIDES: usize = 4;
        let topology = self.topology();
        if topology.half_edge_count() > SUBD_TRIANGLES_MAX / 2 {
            return None;
        }
        let refined = Mesh::from_cage(self, |id, _| self.vertex(id).position()).refine();
        let mesh = &refined.mesh;
        let mut sets = DisjointSets::new(SIDES * mesh.face_count());
        for edge in 0..mesh.edge_count() {
            if mesh.edge_sharpness(edge).is_sharp() {
                continue;
            }
            if let (first, Some(second)) = mesh.edge_faces(edge) {
                for vertex in mesh.edge_ends(edge) {
                    let corner = |face| {
                        let slot = mesh
                            .face_vertices(face)
                            .iter()
                            .position(|&n| n as usize == vertex)
                            .expect("an incident face contains both ends");
                        face * SIDES + slot
                    };
                    sets.union(corner(first), corner(second));
                }
            }
        }
        let labels = sets.labels();
        let count = labels.iter().max().map_or(0, |&i| i + 1);
        let mut positions = vec![Vec3::ZERO; count];
        let mut normals = vec![Vec3::ZERO; count];
        let mut triangles = Vec::with_capacity(mesh.face_count() * 2);
        let mut cage_faces = Vec::with_capacity(mesh.face_count() * 2);
        for (f, indices) in labels.as_chunks::<SIDES>().0.iter().enumerate() {
            let vertices = mesh.face_vertices(f);
            let area = Vec3::area_vector(vertices.iter().map(|&v| mesh.points()[v as usize]));
            for (&n, &v) in indices.iter().zip(vertices) {
                positions[n] = mesh.points()[v as usize];
                normals[n] = normals[n] + area;
            }
            let [a, b, c, d] = indices.map(|i| i as u32);
            triangles.extend([[a, b, c], [a, c, d]]);
            let parent = topology.face_ids()[refined.parents[f].face];
            cage_faces.extend([self.face(parent).number(); 2]);
        }
        for normal in &mut normals {
            *normal = normal.normalized()?;
        }
        Some(FaceMesh {
            positions,
            normals,
            triangles,
            cage_faces,
        })
    }
}
