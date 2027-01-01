//! Display of the finite elements of a running search: how many there are of each size,
//! and a section through the mesh that shows them as separate tiles.

use std::array;

use pm_numerics::{Vec3, compare_exact, larger_exact};
use pm_subd::FaceMesh;

use crate::design::solid;
use crate::grid::Grid;
use crate::structure::Fem;

/// Border left free around every tile, as a share of its side, so that neighbours of the
/// same size stay distinguishable.
const JOINT: f64 = 0.06;

/// Sides of the design space ordered by length, as the normal of a section.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Side {
    /// Gives the section with the largest area.
    Shortest,
    /// The side between the other two.
    Middle,
    /// Gives the section with the smallest area.
    Longest,
}

/// A plane through the design space, normal to one of its sides.
///
/// Invariant: the position lies between zero and one, established by [`Section::new`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Section {
    side: Side,
    position: f64,
}

impl Section {
    /// A section at a share of the side it is normal to.
    ///
    /// # Errors
    /// None if the position is not a number between zero and one.
    pub fn new(side: Side, position: f64) -> Option<Self> {
        let inside = position.is_finite()
            && compare_exact(position, 0.0, "a share chosen by the user").is_ge()
            && compare_exact(position, 1.0, "a share chosen by the user").is_le();
        inside.then_some(Self { side, position })
    }

    /// The grid axis of the normal and the layer of lattice cells that holds the plane.
    fn layer(self, grid: &Grid) -> (usize, usize) {
        let mut axes: [(f64, usize); 3] = array::from_fn(|a| (grid.at(a, grid.n[a]) - grid.at(a, 0), a));
        axes.sort_by(|a, b| compare_exact(a.0, b.0, "sides of one box in a fixed order"));
        let (_, axis) = axes[self.side as usize];
        let last = grid.n[axis] - 1;
        (axis, ((grid.n[axis] as f64 * self.position) as usize).min(last))
    }
}

/// The elements of one size in the mesh of a search.
#[derive(Clone, Debug)]
pub struct Elements {
    /// Longest side of an undivided element of this size in mm.
    pub size: f64,
    /// Elements of this size in the whole mesh.
    pub count: usize,
    /// Those the section meets that are at least half full.
    pub solid: FaceMesh,
    /// Those the section meets that are less than half full.
    pub void: FaceMesh,
}

impl Elements {
    /// The elements of a mesh from the largest size to the smallest, without absent sizes.
    /// `density` gives the material of a lattice cell. Both tile sets are empty without a
    /// section. None on a polar grid, whose elements have no common size.
    ///
    /// # Cost
    /// One pass over the elements, one over the lattice cells of those in the section.
    pub(crate) fn of(
        fem: &Fem,
        grid: &Grid,
        section: Option<Section>,
        density: impl Fn(usize) -> f64,
    ) -> Option<Vec<Self>> {
        if grid.polar() {
            return None;
        }
        let empty = || FaceMesh {
            positions: Vec::new(),
            normals: Vec::new(),
            triangles: Vec::new(),
            cage_faces: Vec::new(),
        };
        let edge = (0..3)
            .map(|a| (grid.at(a, grid.n[a]) - grid.at(a, 0)) / grid.n[a] as f64)
            .fold(0.0, |a, b| larger_exact(a, b, "sides of one lattice cell"));
        let layer = section.map(|s| s.layer(grid));
        let mut groups: Vec<Option<Self>> = Vec::new();
        for leaf in 0..fem.count() {
            let (low, high) = fem.span(grid, leaf);
            let level = fem.level(leaf);
            if groups.len() <= level {
                groups.resize_with(level + 1, || None);
            }
            let group = groups[level].get_or_insert_with(|| Self {
                size: fem.width(leaf) as f64 * edge,
                count: 0,
                solid: empty(),
                void: empty(),
            });
            group.count += 1;
            let Some((axis, at)) = layer.filter(|&(axis, at)| (low[axis]..high[axis]).contains(&at)) else {
                continue;
            };
            let (sum, cells) = fem
                .cells(grid, leaf)
                .fold((0.0, 0), |(sum, n), i| (sum + density(i), n + 1));
            let mesh = if solid(sum / f64::from(cells)) {
                &mut group.solid
            } else {
                &mut group.void
            };
            Self::tile(mesh, grid, (axis, at), (low, high));
        }
        Some(groups.into_iter().flatten().collect())
    }

    /// Adds the rectangle in which the middle of a lattice layer cuts an element.
    fn tile(mesh: &mut FaceMesh, grid: &Grid, (axis, at): (usize, usize), (low, high): ([usize; 3], [usize; 3])) {
        let [u, v] = [(axis + 1) % 3, (axis + 2) % 3];
        let level = (grid.at(axis, at) + grid.at(axis, at + 1)) * 0.5;
        let along = |a: usize, end: bool| {
            let (from, to) = (grid.at(a, low[a]), grid.at(a, high[a]));
            from + (to - from) * if end { 1.0 - JOINT } else { JOINT }
        };
        let first = mesh.positions.len() as u32;
        let mut normal = [0.0; 3];
        normal[axis] = 1.0;
        let normal = grid.frame.global_vector(normal.into());
        for (right, up) in [(false, false), (true, false), (true, true), (false, true)] {
            let mut p = [0.0; 3];
            p[axis] = level;
            p[u] = along(u, right);
            p[v] = along(v, up);
            mesh.positions.push(grid.frame.global(Vec3::from(p)));
            mesh.normals.push(normal);
        }
        mesh.triangles
            .extend([[first, first + 1, first + 2], [first, first + 2, first + 3]]);
        mesh.cage_faces.extend([first / 4; 2]);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::domain::Domain;
    use crate::structure::Structure;
    use crate::{Resolution, tests::bar};

    #[test]
    fn a_section_has_a_position_between_the_two_ends() {
        assert!(Section::new(Side::Middle, 0.0).is_some());
        assert!(Section::new(Side::Middle, 1.0).is_some());
        assert!(Section::new(Side::Middle, -0.1).is_none());
        assert!(Section::new(Side::Middle, 1.1).is_none());
        assert!(Section::new(Side::Middle, f64::NAN).is_none());
    }

    #[test]
    fn the_tiles_cover_the_section_and_the_counts_the_whole_mesh() {
        let (world, mut study) = bar();
        study.resolution = Resolution::Volume(0.125);
        let domain = Domain::new(&world, &study).unwrap();
        let system = Structure::new(&domain, study.material.law().unwrap()).unwrap();
        let grid = &domain.grid;
        let fem = Fem::new(&system, &vec![true; grid.count()], 1.0).unwrap();
        // One split leaves elements of two sizes.
        let mut want = vec![1; fem.count()];
        want[0] = 2;
        let fem = fem.adapt(&system, &want, 2).unwrap();
        let sides: [f64; 3] = array::from_fn(|a| grid.at(a, grid.n[a]) - grid.at(a, 0));
        for side in [Side::Shortest, Side::Middle, Side::Longest] {
            for position in [0.0, 0.5, 1.0] {
                let section = Section::new(side, position).unwrap();
                let (axis, _) = section.layer(grid);
                let half = |i: usize| f64::from(grid.coordinates(i)[(axis + 1) % 3] < grid.n[(axis + 1) % 3] / 2);
                let sizes = Elements::of(&fem, grid, Some(section), half).unwrap();
                assert!(sizes.len() == 2 && sizes[0].size > sizes[1].size);
                assert_eq!(sizes.iter().map(|e| e.count).sum::<usize>(), fem.count());
                let area = |mesh: &FaceMesh| {
                    let corner = |i: u32| mesh.positions[i as usize];
                    mesh.triangles
                        .iter()
                        .map(|&[a, b, c]| (corner(b) - corner(a)).cross(corner(c) - corner(a)).length() * 0.5)
                        .sum::<f64>()
                };
                let tile = (1.0 - 2.0 * JOINT) * (1.0 - 2.0 * JOINT);
                let whole = sides[(axis + 1) % 3] * sides[(axis + 2) % 3];
                let covered =
                    |mesh: fn(&Elements) -> &FaceMesh| sizes.iter().map(|e| area(mesh(e))).sum::<f64>() / tile;
                assert!((covered(|e| &e.solid) + covered(|e| &e.void) - whole).abs() < 1.0e-9 * whole);
                assert!(covered(|e| &e.solid) > 0.0 && covered(|e| &e.void) > 0.0);
            }
        }
    }

    #[test]
    fn without_a_section_only_the_numbers_are_reported() {
        let (world, study) = bar();
        let domain = Domain::new(&world, &study).unwrap();
        let system = Structure::new(&domain, study.material.law().unwrap()).unwrap();
        let fem = Fem::new(&system, &vec![true; domain.grid.count()], 1.0).unwrap();
        let sizes = Elements::of(&fem, &domain.grid, None, |_| 1.0).unwrap();
        assert!(
            sizes
                .iter()
                .all(|e| e.count > 0 && e.solid.positions.is_empty() && e.void.positions.is_empty())
        );
    }
}
