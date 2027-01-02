//! Limit-surface operators shared by the fit, ray sampling and volume correction.
//! Refinement acts on positions for queries and on sparse rows for the normal equations.

use super::{Boundary, Cage, Vec3};
use pm_subd::{FanShape, LimitWeights, Mesh, Recipe, RefinePoint, Sharpness, Stencil, VertexKind};
use std::sync::Arc;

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
        Self::nested(cage, [level], value).map(|[net]| net)
    }

    /// The nets at ascending depths. Each one refines the one before it further.
    fn nested<const N: usize>(cage: &Cage, levels: [usize; N], value: impl Fn(usize) -> P) -> Option<[Self; N]> {
        let level = levels[N - 1];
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
        let mut depth = 0;
        let mut nets = Vec::with_capacity(N);
        for level in levels {
            for _ in depth..level {
                mesh = mesh.refine().mesh;
            }
            depth = level;
            nets.push(Self::of(&mesh)?);
        }
        nets.try_into().ok()
    }

    /// The limit points and the quads of a refined mesh.
    fn of(mesh: &Mesh<P>) -> Option<Self> {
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

/// The volume enclosed by quads between limit points.
fn enclosed(points: &[Vec3], faces: &[[usize; SIDES]]) -> f64 {
    // Translating the common origin close to the net limits cancellation.
    let origin = points[0];
    let six: f64 = faces
        .iter()
        .map(|q| {
            let [a, b, c, d] = q.map(|i| points[i] - origin);
            a.dot(b.cross(c) + c.cross(d))
        })
        .sum();
    six / 6.0
}

/// The samples of a cage as weighted sums of its controls, by sample and by control.
pub(super) struct Rows {
    pub(super) limit: Limit<Stencil>,
    /// The samples that depend on each control and the weights of the control in them, in
    /// ascending order of the samples.
    terms: Vec<(u32, f64)>,
    /// The end of the terms of each control.
    ends: Vec<usize>,
}

impl Rows {
    /// None for a cage without limit samples ([`Limit::new`]).
    pub(super) fn new(cage: &Cage, level: usize) -> Option<Self> {
        let limit = Limit::new(cage, level, Stencil::unit)?;
        let mut ends = vec![0; cage.vertex_count()];
        for &(control, _) in limit.points.iter().flat_map(Stencil::terms) {
            ends[control as usize] += 1;
        }
        let mut total = 0;
        for end in &mut ends {
            let count = *end;
            *end = total;
            total += count;
        }
        let mut terms = vec![(0, 0.0); total];
        for (sample, row) in limit.points.iter().enumerate() {
            let sample = u32::try_from(sample).expect("the faces of a net fit the grid budget");
            for &(control, weight) in row.terms() {
                let next = &mut ends[control as usize];
                terms[*next] = (sample, weight);
                *next += 1;
            }
        }
        Some(Self { limit, terms, ends })
    }

    /// The samples that depend on a control and its weight in each of them.
    pub(super) fn of(&self, control: usize) -> &[(u32, f64)] {
        let start = if control == 0 { 0 } else { self.ends[control - 1] };
        &self.terms[start..self.ends[control]]
    }
}

/// What the samples and the volume of a closed cage need besides the positions of its controls.
/// It serves every cage that differs from the original in these positions alone.
pub(crate) struct Quadrature {
    pub(super) rows: Arc<Rows>,
    /// The limit points at [`LEVEL`], then those at twice the density.
    points: Recipe,
    /// The number of limit points at [`LEVEL`].
    coarse: usize,
    /// The quads of both densities.
    faces: [Vec<[usize; SIDES]>; 2],
}

impl Quadrature {
    /// None for unsupported topology or excessive refinement.
    ///
    /// # Cost
    /// The refinement of the cage for the positions and for the weights of the controls.
    pub(crate) fn new(cage: &Cage) -> Option<Self> {
        let rows = Arc::new(Rows::new(cage, LEVEL)?);
        let (points, nets) = Recipe::record(cage.vertex_count(), |controls| {
            let Some([coarse, fine]) = Limit::nested(cage, [LEVEL, LEVEL + 1], |i| controls[i].clone()) else {
                return (Vec::new(), None);
            };
            let count = coarse.points.len();
            let mut points = coarse.points;
            points.extend(fine.points);
            (points, Some((count, [coarse.faces, fine.faces])))
        });
        let (coarse, faces) = nets?;
        Some(Self {
            rows,
            points,
            coarse,
            faces,
        })
    }

    /// Enclosed volume in mm³ at the positions of a cage, cancelling the second-order
    /// triangulation error with a second sample at half spacing.
    ///
    /// # Preconditions
    /// The cage has the vertices, edges, faces and tags of the original.
    ///
    /// # Cost
    /// One weighted sum per limit point of both densities.
    pub(crate) fn volume(&self, cage: &Cage) -> f64 {
        let points = self.points.apply(&cage.positions());
        let (coarse, fine) = points.split_at(self.coarse);
        (4.0 * enclosed(fine, &self.faces[1]) - enclosed(coarse, &self.faces[0])) / 3.0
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
}
