//! Embedded integration of the finished solid. Rays in the third grid
//! direction meet the watertight tessellation. Opposite intersections
//! bound material, including along a stepped bore or across a cavity.
//! Only the integration domain changes. Forces, fixtures and nodal
//! displacements retain their common basis on the analysis grid.

use std::{array, collections::BTreeMap, f64::consts::TAU};

use pm_analysis::{BodyMesh, MeshQuality};
use pm_face_algorithms::{Containment3, FaceAlgorithmsBodyRef, FaceIndex};
use pm_geometric_algorithms::TriangleMesh;
use pm_numerics::{
    Box3, BoxTree, Comparison, LINEAR_RESOLUTION, Vec2, Vec3, compare_with_tolerance, equal_exact, smaller_exact,
    total_order_key,
};
use pm_topology::BodyRef;

use super::{Brick, Domain, Failure, Grid, Structure};
use crate::domain::Contact;
use crate::element::Cartesian;
use crate::grid::{SAMPLES, SIDES};

/// Keep the chord error below one quarter of a sample spacing. On
/// curved tools also sample a full circle with at least 64 chords.
const CHORD_DIVISOR: usize = 4 * SAMPLES;
const CIRCLE_SAMPLES: usize = 64;

/// The joined Body mesh stores the first triangle of each Face as a
/// 32-bit index. The analysis can address that entire range.
const TRIANGLE_LIMIT: usize = u32::MAX as usize;
/// A batch contains 8192 transverse rays, enough spatial searches for
/// a worker to amortize startup on a small Cartesian section.
const COLUMN_GRAIN: usize = 8192 / (SAMPLES * SAMPLES);

/// One word for every transverse slice. The low bit is the low x, low y
/// corner. The same pattern on a congruent brick has the same quadrature.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
struct Fill([u64; SAMPLES]);

impl Fill {
    const SOLID: Self = Self([u64::MAX; SAMPLES]);

    /// Whether a material sample reaches the layer facing this cell side.
    /// The low and high columns contain one bit from each transverse row.
    fn touches(&self, side: usize) -> bool {
        const ROW: u64 = (1 << SAMPLES) - 1;
        const COLUMN: u64 = u64::MAX / ROW;
        let layer = (side % 2) * (SAMPLES - 1);
        let mask = match side / 2 {
            0 => COLUMN << layer,
            1 => ROW << (SAMPLES * layer),
            _ => return self.0[layer] != 0,
        };
        self.0.iter().any(|slice| slice & mask != 0)
    }

    /// Compress adjacent samples to disjoint axis-aligned subdomains.
    /// Each box receives a complete positive Gauss rule. No partial
    /// element, even a single corner, has a reduced integration mode.
    fn boxes(mut self, result: &mut Vec<Box3>) {
        result.clear();
        let local = |i: usize| 2.0 * i as f64 / SAMPLES as f64 - 1.0;
        for z in 0..SAMPLES {
            while self.0[z] != 0 {
                let first = self.0[z].trailing_zeros() as usize;
                let x = first % SAMPLES;
                let y = first / SAMPLES;
                let width = ((self.0[z] >> first).trailing_ones() as usize).min(SAMPLES - x);
                let mut strip = ((1u64 << width) - 1) << first;
                let mut area = strip;
                let mut end_y = y + 1;
                while end_y < SAMPLES {
                    strip <<= SAMPLES;
                    if self.0[z] & strip != strip {
                        break;
                    }
                    area |= strip;
                    end_y += 1;
                }
                let mut end_z = z;
                while end_z < SAMPLES && self.0[end_z] & area == area {
                    self.0[end_z] &= !area;
                    end_z += 1;
                }
                result.push(Box3::new(
                    Vec3::new(local(x), local(y), local(z)),
                    Vec3::new(local(x + width), local(end_y), local(end_z)),
                ));
            }
        }
    }
}

/// A spatial index over the projections of oriented triangles. A ray
/// on a shared edge or vertex is owned by one half-open triangle per
/// sheet. Projected triangles of zero area do not participate.
struct Scan {
    points: Vec<Vec3>,
    triangles: Vec<[u32; 3]>,
    tree: BoxTree,
    heights: Vec<f64>,
}

/// Each batch reuses its own buffers over consecutive columns.
#[derive(Default)]
struct Ray {
    candidates: Vec<usize>,
    crossings: Vec<f64>,
}

impl Scan {
    /// Sorted subcell centers on one fitted axis, including its nonuniform intervals.
    fn centers(grid: &Grid, axis: usize) -> Vec<f64> {
        let mut centers = Vec::with_capacity(SAMPLES * grid.n[axis]);
        for k in 0..grid.n[axis] {
            let lo = grid.at(axis, k);
            let hi = grid.at(axis, k + 1);
            centers.extend((0..SAMPLES).map(|i| lo + (hi - lo) * Self::fraction(i)));
        }
        centers
    }

    /// The first sample on or above a surface. A contact owns the lower
    /// end of an interval and is excluded at its upper end.
    fn index(centers: &[f64], value: f64) -> usize {
        centers.partition_point(|&z| match compare_with_tolerance(z, value, LINEAR_RESOLUTION) {
            Comparison::Less => true,
            Comparison::Within | Comparison::Greater => false,
        })
    }

    /// A projected triangle can only affect the Cartesian quadrature if
    /// its bounding interval contains a sample on both transverse axes.
    /// Retain tolerance contacts for the half-open triangle test.
    fn covers(centers: &[f64], lo: f64, hi: f64) -> bool {
        let first = Self::index(centers, lo);
        centers
            .get(first)
            .is_some_and(|&p| match compare_with_tolerance(p, hi, LINEAR_RESOLUTION) {
                Comparison::Less | Comparison::Within => true,
                Comparison::Greater => false,
            })
    }

    /// Store one local point per shared mesh point and only the three
    /// indices per candidate triangle. The polar grid samples chords
    /// instead of independent x and y centers, so it uses every projection.
    fn new(grid: &Grid, mesh: &TriangleMesh) -> Self {
        let points: Vec<_> = mesh.points().iter().map(|&p| grid.frame.local(p)).collect();
        let centers = (!grid.polar()).then(|| [Self::centers(grid, 0), Self::centers(grid, 1)]);
        let mut triangles = Vec::new();
        let mut boxes = Vec::new();
        for &t in mesh.triangles() {
            let bounds = Box3::from_points(t.map(|i| points[i as usize].xy().with_z(0.0)));
            if let Some([x, y]) = &centers
                && !(Self::covers(x, bounds.min.x, bounds.max.x) && Self::covers(y, bounds.min.y, bounds.max.y))
            {
                continue;
            }
            triangles.push(t);
            boxes.push(bounds);
        }
        Self {
            points,
            triangles,
            tree: BoxTree::new(boxes),
            heights: Self::centers(grid, 2),
        }
    }

    fn fraction(i: usize) -> f64 {
        (i as f64 + 0.5) / SAMPLES as f64
    }

    /// Intersect a column with the closed material. The half-open
    /// convention is shared by the low and high end of each interval.
    fn column(&self, scratch: &mut Ray, p: Vec2, mut interval: impl FnMut(usize, usize)) -> Result<(), Failure> {
        scratch.crossings.clear();
        let ray = p.with_z(0.0);
        self.tree.query_into(&Box3::new(ray, ray), &mut scratch.candidates);
        for &t in &scratch.candidates {
            let v = self.triangles[t].map(|i| self.points[i as usize]);
            if let Some([a, b, c]) = p.half_open_barycentric(v.map(Vec3::xy)) {
                scratch.crossings.push(a * v[0].z + b * v[1].z + c * v[2].z);
            }
        }
        if !scratch.crossings.len().is_multiple_of(2) {
            return Err(Failure::Surface);
        }
        scratch.crossings.sort_unstable_by_key(|&z| total_order_key(z));
        for &[low, high] in scratch.crossings.as_chunks::<2>().0 {
            let a = Self::index(&self.heights, low);
            let b = Self::index(&self.heights, high);
            if a < b {
                interval(a, b);
            }
        }
        Ok(())
    }

    /// One disjoint transverse range per worker. The slices of a range
    /// cover the same columns in all layers and retain grid index order.
    fn sample(&self, grid: &Grid) -> Result<Vec<Fill>, Failure> {
        let [nx, ny, nz] = grid.n;
        let stride = nx * ny;
        let mut filled = vec![Fill::default(); grid.count()];
        let mut ranges: Vec<_> = (0..stride.div_ceil(COLUMN_GRAIN))
            .map(|_| (Vec::with_capacity(nz), Ok(())))
            .collect();
        for layer in filled.chunks_exact_mut(stride) {
            for ((slices, _), part) in ranges.iter_mut().zip(layer.chunks_mut(COLUMN_GRAIN)) {
                slices.push(part);
            }
        }
        super::batches(ranges.iter_mut(), |i, (slices, status)| {
            *status = self.columns(grid, i * COLUMN_GRAIN, slices);
        });
        for (_, status) in ranges {
            status?;
        }
        Ok(filled)
    }

    /// A polar wedge has the same two straight chords at every height.
    /// Bilinear interpolation covers its cross-section, including the
    /// collapsed inner chord at the pole.
    fn columns(&self, grid: &Grid, start: usize, layers: &mut [&mut [Fill]]) -> Result<(), Failure> {
        let mut scratch = Ray::default();
        for offset in 0..layers[0].len() {
            let base = start + offset;
            let corners = grid.nodes(base);
            let [a, b, c, d] = array::from_fn(|i| grid.local_position(corners[i]).xy());
            for y in 0..SAMPLES {
                let v = Self::fraction(y);
                let low = a + (c - a) * v;
                let high = b + (d - b) * v;
                for x in 0..SAMPLES {
                    let p = low + (high - low) * Self::fraction(x);
                    let bit = 1u64 << (x + y * SAMPLES);
                    self.column(&mut scratch, p, |start, end| {
                        let first = start / SAMPLES;
                        for (i, layer) in layers[first..end.div_ceil(SAMPLES)].iter_mut().enumerate() {
                            let z = first + i;
                            let lo = start.saturating_sub(z * SAMPLES);
                            let hi = (end - z * SAMPLES).min(SAMPLES);
                            for row in &mut layer[offset].0[lo..hi] {
                                *row |= bit;
                            }
                        }
                    })?;
                }
            }
        }
        Ok(())
    }
}

impl Structure {
    /// Every nonzero load row needs material in the support of its basis
    /// function. Every transferred load and fixture also needs its source
    /// contact, of the optional ones at least one. Where a cut misses the
    /// sampled side, the projected contact may survive across a cell
    /// boundary on the exact trimmed Body.
    fn check_contacts(&self, domain: &Domain, body: BodyRef<'_>, filled: &[Fill]) -> Result<(), Failure> {
        let mut supported = vec![false; self.load.len() / 3];
        for (cell, fill) in self.cells.iter().zip(filled) {
            if *fill != Fill::default() {
                for &node in &cell.nodes {
                    supported[node] = true;
                }
            }
        }
        let loads = self.load.as_chunks::<3>().0;
        if supported.iter().zip(loads).any(|(&present, load)| {
            !present
                && !equal_exact(
                    load,
                    &[0.0; 3],
                    "a missing stiffness row requires an exactly zero assembled load",
                )
        }) {
            return Err(Failure::Disconnected);
        }
        let mut index = None;
        let mut attached = |contact: &Contact| {
            if filled[contact.cell].touches(contact.side) {
                return true;
            }
            let corners = self.cells[contact.cell].nodes;
            if !SIDES[contact.side].iter().any(|&corner| supported[corners[corner]]) {
                return false;
            }
            let index = index.get_or_insert_with(|| FaceIndex::new(body));
            !matches!(body.classify(contact.point, Some(index)), Containment3::Outside)
        };
        let (optional, prescribed): (Vec<_>, Vec<_>) = domain.contacts.iter().partition(|c| c.optional);
        let supports = optional.is_empty() || optional.into_iter().any(&mut attached);
        if !supports || !prescribed.into_iter().all(attached) {
            return Err(Failure::Disconnected);
        }
        Ok(())
    }

    /// Integrate the material inside the actual trimmed Body. Reuse
    /// congruent cut-element matrices, leaving full bricks unchanged.
    ///
    /// # Preconditions
    /// The domain supplied the original grid and force vector.
    ///
    /// # Errors
    /// Returns `Failure::Disconnected` for a lost attachment or a loaded node
    /// without material, or the tessellation or integration error if the
    /// trimmed Body cannot be sampled.
    pub(crate) fn clipped(&self, domain: &Domain, body: BodyRef<'_>) -> Result<(Self, Vec<bool>), Failure> {
        let grid = &domain.grid;
        let mut pitch = grid.pitch;
        for a in 0..3 {
            if grid.polar() && a == 1 {
                continue;
            }
            let step = (grid.at(a, grid.n[a]) - grid.at(a, 0)) / grid.n[a] as f64;
            pitch = smaller_exact(pitch, step, "nominal analysis spacing");
        }
        let quality = MeshQuality::new(pitch / CHORD_DIVISOR as f64, TAU / CIRCLE_SAMPLES as f64);
        let scan = {
            let mesh = BodyMesh::new(body, quality, TRIANGLE_LIMIT).map_err(|_| Failure::Resolution)?;
            Scan::new(grid, mesh.mesh())
        };
        let filled = scan.sample(grid)?;
        drop(scan);
        self.check_contacts(domain, body, &filled)?;
        let mut system = self.clone();
        let mut templates = BTreeMap::new();
        let mut boxes = Vec::new();
        let mut classes: Vec<Option<Cartesian>> = (0..self.bricks.len()).map(|_| None).collect();
        let mut material = vec![false; grid.count()];
        for (c, fill) in system.cells.iter_mut().zip(filled) {
            if fill == Fill::default() {
                continue;
            }
            material[c.index] = true;
            if fill == Fill::SOLID {
                continue;
            }
            let next = system.bricks.len();
            let class = c.template;
            c.template = *templates.entry((class, fill)).or_insert(next);
            if c.template == next {
                fill.boxes(&mut boxes);
                let positions = || c.nodes.map(|i| domain.nodes[i]);
                let brick = if grid.polar() {
                    Brick::integrated(positions(), self.law, &boxes)?
                } else {
                    let reference = match &mut classes[class] {
                        Some(reference) => reference,
                        slot @ None => slot.insert(Cartesian::new(positions(), self.law)?),
                    };
                    reference.integrate(&boxes)?
                };
                system.bricks.push(brick);
            }
        }
        Ok((system, material))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Resolution, grid::BOUNDARY_BUDGET};
    use pm_numerics::part_bound;

    #[test]
    fn every_subcell_touches_only_its_incident_sides() {
        for z in 0..SAMPLES {
            for y in 0..SAMPLES {
                for x in 0..SAMPLES {
                    let mut fill = Fill::default();
                    fill.0[z] = 1u64 << (x + y * SAMPLES);
                    for (axis, coordinate) in [x, y, z].into_iter().enumerate() {
                        assert_eq!(fill.touches(2 * axis), coordinate == 0);
                        assert_eq!(fill.touches(2 * axis + 1), coordinate == SAMPLES - 1);
                    }
                }
            }
        }
    }

    #[test]
    fn a_gap_at_either_end_loses_contact_even_when_every_brick_has_material() {
        for end in [-1., 1.] {
            let (mut world, study) = crate::tests::bar();
            let domain = Domain::new(&world, &study).unwrap();
            let system = Structure::new(&domain, study.material.law().unwrap()).unwrap();
            let step = domain.grid.at(0, 1) - domain.grid.at(0, 0);
            let half = pm_numerics::Transform::from_translation(Vec3::X * (end * 0.5 * step));
            world.transform_body(study.source, &half).unwrap();
            assert!(matches!(
                system.clipped(&domain, world.body(study.source)),
                Err(Failure::Disconnected)
            ));
        }
    }

    #[test]
    fn clipped_material_must_still_support_every_loaded_node() {
        let (mut world, study) = crate::tests::bar();
        let domain = Domain::new(&world, &study).unwrap();
        let system = Structure::new(&domain, study.material.law().unwrap()).unwrap();
        // Move the material sideways across the loaded end. Half a
        // brick still supports the rows at the edge, a full gap does not.
        let step = domain.grid.at(1, 1) - domain.grid.at(1, 0);
        let half = pm_numerics::Transform::from_translation(Vec3::Y * (0.5 * step));
        world.transform_body(study.source, &half).unwrap();
        assert!(system.clipped(&domain, world.body(study.source)).is_ok());
        world.transform_body(study.source, &half).unwrap();
        assert!(matches!(
            system.clipped(&domain, world.body(study.source)),
            Err(Failure::Disconnected)
        ));
    }

    /// A box whose two caps have a regular triangulation. Both caps
    /// share their edge points with the sides of the box.
    fn closed_box(grid: &Grid, subdivisions: usize) -> TriangleMesh {
        let side = subdivisions + 1;
        let cap = (side * side) as u32;
        let mut points = Vec::with_capacity(2 * side * side);
        let mut triangles = Vec::with_capacity(4 * subdivisions * subdivisions + 8 * subdivisions);
        for layer in [1, 3] {
            let z = grid.at(2, layer);
            for j in 0..side {
                let y = part_bound(grid.at(1, 1), grid.at(1, 12), subdivisions, j);
                for i in 0..side {
                    let x = part_bound(grid.at(0, 2), grid.at(0, 16), subdivisions, i);
                    points.push(grid.frame.global(Vec3::new(x, y, z)));
                }
            }
        }
        let id = |i: usize, j: usize| (j * side + i) as u32;
        let mut quad = |a, b, c, d| triangles.extend([[a, b, c], [a, c, d]]);
        for j in 0..subdivisions {
            for i in 0..subdivisions {
                let (a, b, c, d) = (id(i, j), id(i + 1, j), id(i + 1, j + 1), id(i, j + 1));
                quad(a, d, c, b);
                quad(a + cap, b + cap, c + cap, d + cap);
            }
            for (a, b) in [
                (id(j, 0), id(j + 1, 0)),
                (id(subdivisions, j), id(subdivisions, j + 1)),
                (id(j + 1, subdivisions), id(j, subdivisions)),
                (id(0, j + 1), id(0, j)),
            ] {
                quad(a, b, b + cap, a + cap);
            }
        }
        TriangleMesh::new(points, triangles)
    }

    #[test]
    fn a_dense_boundary_and_a_coarse_box_fill_the_same_columns_and_layers() {
        let (world, study) = crate::tests::bar();
        let mut grid = Grid::new(world.body(study.source), Resolution::Automatic(0), &[]).unwrap();
        grid.n = [19, 13, 4];
        let reference = Scan::new(&grid, &closed_box(&grid, 1)).sample(&grid).unwrap();
        for (i, &fill) in reference.iter().enumerate() {
            let [x, y, z] = grid.coordinates(i);
            let inside = (2..16).contains(&x) && (1..12).contains(&y) && (1..3).contains(&z);
            assert_eq!(fill, if inside { Fill::SOLID } else { Fill::default() });
        }
        // Both caps together have more triangles than the source grid's
        // radial-extent budget. Only cells touched by a ray need indexing.
        let mesh = closed_box(&grid, 820);
        assert!(mesh.triangles().len() > BOUNDARY_BUDGET);
        assert!(mesh.triangles().len() <= TRIANGLE_LIMIT);
        let scan = Scan::new(&grid, &mesh);
        assert!(scan.triangles.len() < mesh.triangles().len() / 10);
        assert_eq!(scan.sample(&grid).unwrap(), reference);
    }
}
