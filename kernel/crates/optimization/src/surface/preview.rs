//! Indexed surface nets of the current Cartesian density field. Each cube of eight
//! sample centres contributes one vertex per contour. The four cubes around a
//! crossing share a single quad with a consistent outward winding.

use std::array;

use pm_geometry::Frame;
use pm_numerics::{Comparison, MEASURE_ACCURACY, Vec3, classify};
use pm_subd::{FaceMesh, SUBD_TRIANGLES_MAX};

use super::{Design, Domain, SIDES};
use crate::element::CORNERS;

use crate::design::INTERFACE as LEVEL;
/// One quad for each of the three coordinate directions per sample.
const AXES: usize = 3;

/// Most samples of a preview along the longest side. Blocks of a finer lattice are averaged,
/// so that every step of a search sends at most a few hundred thousand triangles.
const PREVIEW_SAMPLES: usize = 256;

/// Four parallel sample segments along each coordinate axis.
const PARALLEL: usize = SIDES[0].len();
const PORTS: usize = PARALLEL * AXES;

/// Number the segments of a cube by axis, then cyclically around the
/// negative side of that axis. Both incident faces use the same number.
fn port(a: usize, b: usize) -> usize {
    let axis = (a ^ b).trailing_zeros() as usize;
    let low = a.min(b);
    axis * PARALLEL
        + SIDES[2 * axis]
            .iter()
            .position(|&i| i == low)
            .expect("a negative endpoint on the corresponding side")
}

/// Link the crossings in the oriented boundary of each cube face. Each
/// crossed segment is outgoing on one face and incoming on the other.
/// Following the links therefore traces disjoint closed contours. At an
/// alternating face the two triangles of material connect only when the
/// bilinear saddle lies strictly inside. This test is invariant under a
/// reversal of the face order in the neighbouring cube.
fn contours(cube: &[Sample; CORNERS]) -> [usize; PORTS] {
    let mut next = [PORTS; PORTS];
    for side in SIDES {
        let mut outgoing = None;
        let mut incoming = None;
        let mut alternating = true;
        for i in 0..PARALLEL {
            let a = side[i];
            let b = side[(i + 1) % PARALLEL];
            if cube[a].inside == cube[b].inside {
                alternating = false;
            } else if cube[a].inside {
                outgoing = Some(port(a, b));
            } else {
                incoming = Some(port(a, b));
            }
        }
        if alternating {
            for i in 0..PARALLEL {
                if !cube[side[i]].inside {
                    continue;
                }
                let [a, b, c, d] = array::from_fn(|j| side[(i + j) % PARALLEL]);
                let determinant = cube[a].weight * cube[c].weight - cube[b].weight * cube[d].weight;
                next[port(a, b)] = match classify(determinant, MEASURE_ACCURACY) {
                    Comparison::Greater => port(b, c),
                    Comparison::Within | Comparison::Less => port(d, a),
                };
            }
        } else if let (Some(a), Some(b)) = (outgoing, incoming) {
            next[a] = b;
        }
    }
    next
}

/// A closed superlevel set includes a centre on its interface. Give an
/// unresolved tie the smallest resolved positive weight so an isolated
/// level sample still has distinct crossings on its incident segments.
#[derive(Clone, Copy)]
struct Sample {
    weight: f64,
    inside: bool,
}

impl Sample {
    const VOID: Self = Self {
        weight: -LEVEL,
        inside: false,
    };

    fn at(value: f64) -> Self {
        let weight = value - LEVEL;
        match classify(weight, MEASURE_ACCURACY) {
            Comparison::Less => Self { weight, inside: false },
            Comparison::Greater => Self { weight, inside: true },
            Comparison::Within => Self {
                weight: MEASURE_ACCURACY,
                inside: true,
            },
        }
    }
}

/// Span of two neighbouring centres along one grid axis. Exterior centres
/// close the field against the two stock planes, each with a zero span.
#[derive(Clone, Copy)]
struct Span {
    start: f64,
    length: f64,
}

impl Span {
    fn axis(n: usize, at: impl Fn(usize) -> f64) -> Vec<Self> {
        (0..=n)
            .map(|i| {
                let node = at(i);
                if i == 0 || i == n {
                    Self {
                        start: node,
                        length: 0.0,
                    }
                } else {
                    let start = (at(i - 1) + node) * 0.5;
                    Self {
                        start,
                        length: (at(i + 1) - at(i - 1)) * 0.5,
                    }
                }
            })
            .collect()
    }
}

/// Dual grid of a sampled field. Each dimension has one more entry than
/// there are samples along that axis. The first index runs fastest.
struct Field<'a> {
    axes: [Vec<Span>; AXES],
    frame: Frame,
    values: &'a [f64],
    material: &'a [bool],
}

impl Field<'_> {
    /// Write one slice with a void border. Only the moving interior changes.
    fn slice(&self, z: usize, plane: &mut [Sample]) {
        let [nx, ny, nz] = self.axes.each_ref().map(|a| a.len() - 1);
        if z == nz {
            plane.fill(Sample::VOID);
            return;
        }
        let pitch = nx + 2;
        for y in 0..ny {
            let start = (y + 1) * pitch + 1;
            for (x, slot) in plane[start..start + nx].iter_mut().enumerate() {
                let i = (z * ny + y) * nx + x;
                *slot = if self.material[i] {
                    Sample::at(if self.values.is_empty() { 1.0 } else { self.values[i] })
                } else {
                    Sample::VOID
                };
            }
        }
    }

    /// One vertex per closed contour keeps disjoint sheets separate even
    /// inside one cube. Interpolate in unit coordinates, then map the
    /// crossing centroid back to physical space on the graded grid.
    fn vertices(&self, cube: &[Sample; CORNERS], node: [usize; AXES], mesh: &mut FaceMesh) -> [u32; PORTS] {
        let mut ids = [u32::MAX; PORTS];
        let mut next = contours(cube);
        for start in 0..PORTS {
            if next[start] == PORTS {
                continue;
            }
            let mut sum = [0.0; AXES];
            let mut count = 0;
            let mut k = start;
            loop {
                ids[k] = mesh.positions.len() as u32;
                let axis = k / PARALLEL;
                // A stock plane fixes one coordinate. Its ghost crossings
                // carry no information about the two tangential coordinates.
                // Keep the through-section crossing identical up to the cap.
                if node[axis] != 0 && node[axis] + 1 < self.axes[axis].len() {
                    let i = SIDES[2 * axis][k % PARALLEL];
                    let a = cube[i];
                    let b = cube[i + (1 << axis)];
                    count += 1;
                    for (d, s) in sum.iter_mut().enumerate() {
                        *s += ((i >> d) & 1) as f64;
                    }
                    sum[axis] += a.weight / (a.weight - b.weight);
                }
                k = std::mem::replace(&mut next[k], PORTS);
                if k == start {
                    break;
                }
            }
            let point: [f64; AXES] = array::from_fn(|a| {
                let span = self.axes[a][node[a]];
                let fraction = if count == 0 { 0.5 } else { sum[a] / count as f64 };
                span.start + span.length * fraction
            });
            mesh.positions.push(self.frame.global(point.into()));
            mesh.normals.push(Vec3::ZERO);
        }
        ids
    }

    fn mesh(&self) -> Option<FaceMesh> {
        let [width, height, depth] = self.axes.each_ref().map(|a| a.len());
        let pitch = width + 1;
        let mut lower = vec![Sample::VOID; pitch * (height + 1)];
        let mut upper = lower.clone();
        let mut previous = vec![[0; PORTS]; width * height];
        let mut current = previous.clone();
        let mut mesh = FaceMesh {
            positions: Vec::new(),
            normals: Vec::new(),
            triangles: Vec::new(),
            cage_faces: Vec::new(),
        };
        for z in 0..depth {
            self.slice(z, &mut upper);
            for y in 0..height {
                for x in 0..width {
                    let k = y * pitch + x;
                    let cube = [
                        lower[k],
                        lower[k + 1],
                        lower[k + pitch],
                        lower[k + pitch + 1],
                        upper[k],
                        upper[k + 1],
                        upper[k + pitch],
                        upper[k + pitch + 1],
                    ];
                    let solid = cube[0].inside;
                    if cube[1..].iter().all(|v| v.inside == solid) {
                        continue;
                    }
                    let i = y * width + x;
                    current[i] = self.vertices(&cube, [x, y, z], &mut mesh);
                    // At each crossed segment starting at the low corner this
                    // is the last incident cube in scan order. All four IDs
                    // exist, even on a boundary, because the border is void.
                    let mut quad = |axis: usize, cubes: [&[u32; PORTS]; PARALLEL]| {
                        let mut ids: [u32; PARALLEL] =
                            array::from_fn(|j| cubes[j][axis * PARALLEL + (PARALLEL - j) % PARALLEL]);
                        if !solid {
                            ids.swap(1, 3);
                        }
                        let [a, b, c, d] = ids;
                        let p = mesh.positions[a as usize];
                        let area = Vec3::area_vector(ids.map(|i| mesh.positions[i as usize] - p));
                        for j in ids {
                            let n = &mut mesh.normals[j as usize];
                            *n = *n + area;
                        }
                        mesh.triangles.extend([[a, b, c], [a, c, d]]);
                        // The preview has no cage. Each crossed segment gives
                        // its two triangles the same local face identifier.
                        let face = AXES * (z * width * height + i) + axis + 1;
                        mesh.cage_faces.extend([face as u32; 2]);
                    };
                    if cube[1].inside != solid {
                        quad(
                            0,
                            [&current[i], &current[i - width], &previous[i - width], &previous[i]],
                        );
                    }
                    if cube[2].inside != solid {
                        quad(1, [&current[i], &previous[i], &previous[i - 1], &current[i - 1]]);
                    }
                    if cube[4].inside != solid {
                        quad(
                            2,
                            [
                                &current[i],
                                &current[i - 1],
                                &current[i - 1 - width],
                                &current[i - width],
                            ],
                        );
                    }
                    if mesh.triangles.len() > SUBD_TRIANGLES_MAX {
                        return None;
                    }
                }
            }
            std::mem::swap(&mut previous, &mut current);
            std::mem::swap(&mut lower, &mut upper);
        }
        for n in &mut mesh.normals {
            *n = n.normalized()?;
        }
        Some(mesh)
    }
}

impl Domain {
    /// Tessellates the current scalar field, confined to the initial material.
    /// An empty field draws the supplied binary design.
    ///
    /// # Preconditions
    /// The design belongs to this domain. Nonempty samples give a finite
    /// density in the unit interval per grid cell.
    ///
    /// # Errors
    /// Returns None for a polar grid, inconsistent dimensions, a singular
    /// normal or an excessive number of display triangles.
    ///
    /// # Cost
    /// Linear time in the number of cells. Storage for the indexed mesh, two adjacent
    /// slices each of samples and vertex indices, and the averages of a fine lattice.
    pub(crate) fn preview(&self, samples: &[f64], initial: &Design) -> Option<FaceMesh> {
        let grid = &self.grid;
        if grid.polar() || (!samples.is_empty() && samples.len() != grid.count()) {
            return None;
        }
        let longest = grid.n.into_iter().max().expect("three axes");
        let block = longest.div_ceil(PREVIEW_SAMPLES);
        let n = grid.n.map(|n| n.div_ceil(block));
        let averaged = (block > 1).then(|| self.averaged(samples, initial, block, n));
        let (values, material) = averaged
            .as_ref()
            .map_or((samples, &initial.material[..]), |(v, m)| (&v[..], &m[..]));
        Field {
            axes: array::from_fn(|a| Span::axis(n[a], |i| grid.at(a, (i * block).min(grid.n[a])))),
            frame: grid.frame,
            values,
            material,
        }
        .mesh()
    }

    /// Mean density of each block of cells and whether it holds any material.
    fn averaged(&self, samples: &[f64], initial: &Design, block: usize, n: [usize; 3]) -> (Vec<f64>, Vec<bool>) {
        let count = n.iter().product();
        let mut values = vec![0.0; count];
        let mut material = vec![false; count];
        let mut cells = vec![0_u32; count];
        for (i, &on) in initial.material.iter().enumerate() {
            let p = self.grid.coordinates(i).map(|x| x / block);
            let j = (p[2] * n[1] + p[1]) * n[0] + p[0];
            cells[j] += 1;
            if on {
                material[j] = true;
                values[j] += samples.get(i).copied().unwrap_or(1.0);
            }
        }
        for (value, cells) in values.iter_mut().zip(cells) {
            *value /= f64::from(cells);
        }
        (values, material)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeMap;

    fn field<'a>(n: [usize; 3], values: &'a [f64], material: &'a [bool]) -> Field<'a> {
        Field {
            axes: n.map(|m| Span::axis(m, |i| i as f64)),
            frame: Frame::WORLD,
            values,
            material,
        }
    }

    #[test]
    fn one_cell_has_six_outward_faces_closed_on_the_stock() {
        let mesh = field([1, 1, 1], &[], &[true]).mesh().unwrap();
        assert_eq!(mesh.positions.len(), 8);
        assert_eq!(mesh.triangles.len(), 12);
        assert_eq!(mesh.cage_faces.len(), mesh.triangles.len());
        let mut edges = BTreeMap::new();
        for t in mesh.triangles {
            let [a, b, c] = t.map(|i| mesh.positions[i as usize]);
            let normal = (b - a).cross(c - a);
            for (j, i) in t.into_iter().enumerate() {
                assert!(mesh.normals[i as usize].is_unit());
                assert!(normal.dot(mesh.normals[i as usize]) > 0.0);
                assert!(edges.insert((i, t[(j + 1) % 3]), ()).is_none());
            }
        }
        assert!(edges.keys().all(|&(i, j)| edges.contains_key(&(j, i))));
    }

    #[test]
    fn density_moves_the_interface_between_graded_centres_without_changing_occupancy() {
        let mut samples = [0.0; 18];
        for pair in samples.chunks_mut(2) {
            pair[0] = 0.75;
        }
        let mut f = field([2, 3, 3], &samples, &[true; 18]);
        f.axes[0] = Span::axis(2, |i| [0.0, 2.0, 6.0][i]);
        let mesh = f.mesh().unwrap();
        // One third of the way from x=1 to x=4.
        for y in 0..=3 {
            for z in 0..=3 {
                assert!(mesh.positions.contains(&Vec3::new(2.0, y as f64, z as f64)));
            }
        }
        assert!(field([1, 1, 1], &[1.0], &[false]).mesh().unwrap().positions.is_empty());
        assert!(field([1, 1, 1], &[0.0], &[true]).mesh().unwrap().positions.is_empty());
        assert_eq!(field([1, 1, 1], &[LEVEL], &[true]).mesh().unwrap().triangles.len(), 12);
    }

    #[test]
    fn all_corner_patterns_have_unit_normals_including_saddles() {
        for mask in 0..=u8::MAX {
            let material: [bool; CORNERS] = array::from_fn(|i| mask & (1 << i) != 0);
            let mesh = field([2, 2, 2], &[], &material)
                .mesh()
                .unwrap_or_else(|| panic!("mask {mask:08b}"));
            assert!(mesh.normals.iter().all(|n| n.is_unit()));
            assert_eq!(mesh.positions.len(), mesh.normals.len());
        }
    }

    #[test]
    fn a_bilinear_saddle_joins_the_stronger_diagonal() {
        let n = [2, 2, 1];
        let separate = field(n, &[0.75, 0.0, 0.0, 0.75], &[true; 4]).mesh().unwrap();
        let joined = field(n, &[1.0, 0.25, 0.25, 1.0], &[true; 4]).mesh().unwrap();
        // Two separate cells each have eight vertices. A material bridge
        // joins the two coincident pairs on the front and back faces.
        assert_eq!(separate.positions.len(), 16);
        assert_eq!(joined.positions.len(), 14);
    }

    #[test]
    fn a_fine_lattice_is_averaged_in_blocks_without_changing_the_bounds() {
        let (world, mut study) = crate::tests::bar();
        study.resolution = crate::Resolution::Volume(0.125);
        let mut domain = Domain::new(&world, &study).unwrap();
        let system = crate::structure::Structure::new(&domain, study.material.law().unwrap()).unwrap();
        let (_, initial) = crate::design::Rules::new(&mut domain, &system).unwrap();
        let grid = &domain.grid;
        let n = grid.n.map(|n| n.div_ceil(3));
        let samples: Vec<_> = (0..grid.count())
            .map(|i| grid.coordinates(i)[0] as f64 / grid.n[0] as f64)
            .collect();
        let (values, material) = domain.averaged(&samples, &initial, 3, n);
        assert_eq!(values.len(), n.iter().product::<usize>());
        assert!(material.iter().all(|&on| on));
        // The mean of three neighbouring values is the middle one.
        assert!((values[0] - 1.0 / grid.n[0] as f64).abs() < 1.0e-12);
        let (whole, _) = domain.averaged(&[], &initial, 3, n);
        assert!(whole.iter().all(|&v| (v - 1.0).abs() < 1.0e-12));
    }
}
