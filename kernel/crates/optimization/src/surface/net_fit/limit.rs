//! Limit-surface operators shared by the fit, ray sampling and volume correction.
//! Refinement acts on positions for queries and on sparse rows for the normal equations.

use super::{Boundary, Cage, Vec3};
use pm_subd::{FanShape, LimitWeights, Mesh, RefinePoint, Sharpness, VertexKind};

/// Each refinement quarter has four sides.
pub(super) const SIDES: usize = 4;
/// Stop before the face tables of a single query exceed the grid budget.
const MAX_FACES: usize = crate::grid::MAX_CELLS;
/// Refining twice resolves each initial quad into sixteen samples.
pub(super) const LEVEL: usize = 2;

/// A closed net of limit points at one refinement depth. Built only for
/// quadrilateral cages with a smooth interior or hard creases.
pub(super) struct Limit<P> {
    pub(super) points: Vec<P>,
    pub(super) faces: Vec<[usize; SIDES]>,
}

impl<P: RefinePoint + Clone> Limit<P> {
    pub(super) fn new(cage: &Cage, level: usize, value: impl Fn(usize) -> P) -> Option<Self> {
        let multiple = 1usize.checked_shl(u32::try_from(level.checked_mul(2)?).ok()?)?;
        let refined = cage.face_count().checked_mul(multiple)?;
        if refined > MAX_FACES
            || cage.face_count() == 0
            || cage.faces().any(|(_, f)| f.corners().len() != SIDES)
            || cage.try_topology().ok()?.half_edge_count() != 2 * cage.edge_count()
        {
            return None;
        }
        let mut mesh = Mesh::from_tagged_cage(cage, |_, i| value(i));
        for _ in 0..level {
            mesh = mesh.refine().mesh;
        }
        let faces: Vec<[usize; SIDES]> = (0..mesh.face_count())
            .map(|f| {
                let ids = mesh.face_vertices(f);
                std::array::from_fn(|i| ids[i] as usize)
            })
            .collect();

        // Each oriented incident quad contributes the next spoke and its diagonal.
        // Store the incident corners in one array in vertex order.
        let mut offsets = vec![0; mesh.point_count() + 1];
        for &v in faces.iter().flatten() {
            offsets[v] += 1;
        }
        let mut total = 0;
        for end in &mut offsets {
            total += *end;
            *end = total;
        }
        let mut ring = vec![[0; 2]; total];
        let mut crease = vec![[None; 2]; mesh.point_count()];
        for q in &faces {
            for (i, &v) in q.iter().enumerate() {
                offsets[v] -= 1;
                ring[offsets[v]] = [q[(i + 1) % SIDES], q[(i + 2) % SIDES]];
            }
        }
        for e in 0..mesh.edge_count() {
            match mesh.edge_sharpness(e) {
                Sharpness::Smooth => continue,
                Sharpness::Crease => {}
                _ => return None,
            }
            let [a, b] = mesh.edge_ends(e);
            for (v, w) in [(a, b), (b, a)] {
                if !mesh.is_corner(v) {
                    let row = &mut crease[v];
                    let index = usize::from(row[0].is_some());
                    if row[index].replace(w).is_some() {
                        return None;
                    }
                }
            }
        }
        let mut smooth = vec![None; pm_subd::VALENCE_MAX + 1];
        let sharp = LimitWeights::of(FanShape::new(VertexKind::Crease, 2));
        let p = mesh.points();
        let mut points = Vec::with_capacity(p.len());
        for (v, end) in offsets.windows(2).enumerate() {
            let row = &ring[end[0]..end[1]];
            let point = if mesh.is_corner(v) {
                p[v].clone()
            } else if let [Some(a), Some(b)] = crease[v] {
                P::combination([
                    (sharp.vertex(), &p[v]),
                    (sharp.spokes()[0], &p[a]),
                    (sharp.spokes()[2], &p[b]),
                ])
            } else if crease[v][0].is_some() {
                // A dart has a direction-dependent mask outside this quad model.
                return None;
            } else {
                let fan = FanShape::try_new(VertexKind::Smooth, row.len())?;
                let weights = smooth.get_mut(row.len())?.get_or_insert_with(|| LimitWeights::of(fan));
                weights.combine(&p[v], row.iter().map(|&[a, _]| &p[a]), row.iter().map(|&[_, b]| &p[b]))
            };
            points.push(point);
        }
        Some(Self { points, faces })
    }
}

impl Limit<Vec3> {
    fn volume(&self) -> f64 {
        // Translating the common origin close to the net limits cancellation.
        let origin = self.points[0];
        let six: f64 = self
            .faces
            .iter()
            .map(|q| {
                let [a, b, c, d] = q.map(|i| self.points[i] - origin);
                a.dot(b.cross(c) + c.cross(d))
            })
            .sum();
        six / 6.0
    }
}

impl Boundary {
    /// Samples all oriented quads of a closed cage on its limit Surface.
    /// Returns none for unsupported topology or excessive refinement.
    pub(crate) fn quads(&self, level: usize) -> Option<Vec<[Vec3; SIDES]>> {
        let p = self.cage.positions();
        let m = Limit::new(&self.cage, level, |i| p[i])?;
        Some(m.faces.iter().map(|q| q.map(|i| m.points[i])).collect())
    }

    /// Enclosed volume in mm³, cancelling the second-order triangulation
    /// error with a second sample at half spacing.
    pub(crate) fn volume(&self) -> Option<f64> {
        let p = self.cage.positions();
        let at = |level| Limit::new(&self.cage, level, |i| p[i]).map(|m| m.volume());
        let coarse = at(LEVEL)?;
        let fine = at(LEVEL + 1)?;
        Some((4.0 * fine - coarse) / 3.0)
    }
}
