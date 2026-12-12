//! Limit points: where the surface passes through a vertex, as a fixed combination of the points of the fan of the
//! vertex.
//!
//! The refinement of a fan maps the points around V (V itself, the end aᵢ of every spoke, the point dᵢ diagonally across
//! every cell) to the same points one level finer: V′, a′ᵢ, d′ᵢ. This is a square matrix M, and the limit point of V is
//! the point the levels converge to, λ · (V, a, d) for the left eigenvector λ of M for the eigenvalue 1, normalized to
//! sum 1: refining multiplies the points by M, so λ · M = λ keeps the value λ · (points) through every level, and it is
//! the value the vertex point of V converges to. The matrix is not written down here: it is read from one step of
//! [`Mesh::refine`] on the generic fan of the shape, on unit stencils, so the limit point follows the rules of the
//! refinement for every kind of vertex by the same code.

use std::sync::Arc;

use pm_cache::KeyedCache;
use pm_numerics::{Matrix, SINGULAR_PIVOT, Vec3, Vector, max_abs};
use pm_trace::Trace;

use crate::builder::CageBuilder;
use crate::cage::Cage;
use crate::fan::FanShape;
use crate::ids::{CageVertexId, VertexIndex};
use crate::kinds::VertexKind;
use crate::refine::Mesh;
use crate::sharpness::Sharpness;
use crate::stencil::{RefinePoint, Stencil};

/// A process-wide cache of the limit weights, one per fan shape. The weights depend only on the shape. Built unrecorded
/// ([`Trace::unrecorded`]): the build is work of the process, not of the feature that happens to ask first.
static WEIGHTS: KeyedCache<FanShape, Arc<LimitWeights>> = KeyedCache::new();

/// The distance in the layout of the generic fan between the points of consecutive rings: the positions of the generic
/// fan are never read (only its stencils are), but a cage needs positions inside the model space.
const GENERIC_FAN_SPACING: f64 = 1.0;

/// The weights of the limit point of a vertex in the points of its fan.
///
/// The limit point is `vertex` · V + Σ `spokes`ᵢ · aᵢ + Σ `cells`ᵢ · dᵢ, with aᵢ the end of spoke i (one step from V
/// along it) and dᵢ the point at (1, 1) of cell i, as [`FanPoints`](crate::FanPoints) names them. For a smooth vertex of
/// valence n these are n² / (n (n + 5)), 4 / (n (n + 5)) and 1 / (n (n + 5)); on a crease the weights of V and of the
/// ends of its two sharp spokes are 4/6, 1/6 and 1/6; at a corner the weight of V is 1; a dart has weights of its own.
///
/// Invariants: `spokes` has [`FanShape::spokes`] entries, `cells` has [`FanShape::cells`] entries, and the weights sum
/// to 1 (the limit point is affine in the points). Established by [`LimitWeights::of`], the only way to build them.
///
/// # Cost
/// 8 bytes per weight: 2 k + 2 for a fan of k cells.
#[derive(Clone, Debug, PartialEq)]
pub struct LimitWeights {
    fan: FanShape,
    vertex: f64,
    spokes: Vec<f64>,
    cells: Vec<f64>,
}

impl LimitWeights {
    /// The limit weights of `fan`, built on first use and kept for the process.
    ///
    /// # Parameters
    /// - `fan`: the shape of the fan: its kind and its number of cells.
    ///
    /// # Returns
    /// The shared weights. Two calls with the same fan return the same weights.
    ///
    /// # Cost
    /// A lookup when the weights exist; otherwise one step of the refinement of the generic fan and one least-squares
    /// solve of (2 k + 1) unknowns, O(k³).
    ///
    /// # Examples
    /// ```
    /// use pm_subd::{FanShape, LimitWeights, VertexKind};
    ///
    /// // A smooth vertex of valence 4 is a vertex of a regular grid: (16 V + 4 Σ a + Σ d) / 36.
    /// let weights = LimitWeights::of(FanShape::new(VertexKind::Smooth, 4));
    /// assert!((weights.vertex() - 16.0 / 36.0).abs() < 1e-12);
    /// assert!(weights.spokes().iter().all(|w| (w - 4.0 / 36.0).abs() < 1e-12));
    /// assert!(weights.cells().iter().all(|w| (w - 1.0 / 36.0).abs() < 1e-12));
    /// ```
    pub fn of(fan: FanShape) -> Arc<LimitWeights> {
        WEIGHTS.get_or_build(fan, || Trace::unrecorded(|| Arc::new(LimitWeights::build(fan))))
    }

    /// The weights of `fan`: the left eigenvector of the refinement matrix of the generic fan for the eigenvalue 1.
    fn build(fan: FanShape) -> LimitWeights {
        let rows = refinement_rows(fan);
        let size = rows.len();
        let spokes = fan.spokes();

        // λ M = λ and Σ λ = 1, as the least-squares solution of ((Mᵀ − I); 1ᵀ) λ = (0; 1). The system is consistent, so
        // the solution is exact up to rounding, and the eigenvalue 1 is simple, so the solution is unique.
        let mut system = Matrix::zeros(size + 1, size);
        for (row, stencil) in rows.iter().enumerate() {
            for &(column, weight) in stencil.terms() {
                system[(column as usize, row)] += weight;
            }
        }
        for k in 0..size {
            system[(k, k)] -= 1.0;
            system[(size, k)] = 1.0;
        }
        let mut right = vec![0.0; size + 1];
        right[size] = 1.0;
        let right = Vector::from_values(right);
        let lambda = system.qr().solve(&right);
        let residual = {
            let product = system.mul_vector(&lambda);
            let differences: Vec<f64> = product
                .values()
                .iter()
                .zip(right.values())
                .map(|(a, b)| a - b)
                .collect();
            max_abs(&differences)
        };
        assert!(
            pm_numerics::classify(residual, SINGULAR_PIVOT * max_abs(system.values()))
                == pm_numerics::Comparison::Within,
            "the refinement matrix of {fan:?} has no left eigenvector for the eigenvalue 1 (residual {residual:e})"
        );
        let values = lambda.values();
        LimitWeights {
            fan,
            vertex: values[0],
            spokes: values[1..1 + spokes].to_vec(),
            cells: values[1 + spokes..].to_vec(),
        }
    }

    /// The fan the weights belong to.
    ///
    /// # Examples
    /// ```
    /// use pm_subd::{FanShape, LimitWeights, VertexKind};
    ///
    /// let fan = FanShape::new(VertexKind::Smooth, 5);
    /// assert_eq!(LimitWeights::of(fan).fan(), fan);
    /// ```
    pub fn fan(&self) -> FanShape {
        self.fan
    }

    /// The weight of V.
    ///
    /// # Examples
    /// ```
    /// use pm_subd::{FanShape, LimitWeights, VertexKind};
    ///
    /// // n² / (n (n + 5)) for a smooth vertex of valence n = 3.
    /// let weights = LimitWeights::of(FanShape::new(VertexKind::Smooth, 3));
    /// assert!((weights.vertex() - 9.0 / 24.0).abs() < 1e-12);
    /// ```
    pub fn vertex(&self) -> f64 {
        self.vertex
    }

    /// The weight of the end aᵢ of every spoke, spoke 0 first.
    ///
    /// # Examples
    /// ```
    /// use pm_subd::{FanShape, LimitWeights, VertexKind};
    ///
    /// // 4 / (n (n + 5)) for each of the n = 3 spokes of a smooth vertex.
    /// let weights = LimitWeights::of(FanShape::new(VertexKind::Smooth, 3));
    /// assert_eq!(weights.spokes().len(), 3);
    /// assert!(weights.spokes().iter().all(|w| (w - 4.0 / 24.0).abs() < 1e-12));
    /// ```
    pub fn spokes(&self) -> &[f64] {
        &self.spokes
    }

    /// The weight of the point dᵢ of every cell, cell 0 first.
    ///
    /// # Examples
    /// ```
    /// use pm_subd::{FanShape, LimitWeights, VertexKind};
    ///
    /// // 1 / (n (n + 5)) for each of the n = 3 cells of a smooth vertex.
    /// let weights = LimitWeights::of(FanShape::new(VertexKind::Smooth, 3));
    /// assert_eq!(weights.cells().len(), 3);
    /// assert!(weights.cells().iter().all(|w| (w - 1.0 / 24.0).abs() < 1e-12));
    /// ```
    pub fn cells(&self) -> &[f64] {
        &self.cells
    }

    /// The limit point of the points of a fan.
    ///
    /// # Parameters
    /// - `vertex`: V.
    /// - `spokes`: the end of every spoke, one step from V along it, in the order of the spokes.
    /// - `cells`: the point at (1, 1) of every cell, in the order of the cells.
    ///
    /// # Returns
    /// The weighted sum of the points, in the order V, the spokes, the cells; any [`RefinePoint`], e.g. positions or
    /// stencils.
    ///
    /// # Preconditions
    /// `spokes` has [`FanShape::spokes`] entries and `cells` has [`FanShape::cells`] entries.
    ///
    /// # Cost
    /// 2 k + 2 weighted additions; a point that owns a list ([`Stencil`](crate::Stencil)) makes one allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{FanShape, LimitWeights, VertexKind};
    ///
    /// // On the plane z = 1 the limit point of every fan lies in the plane too: the weights sum to 1.
    /// let fan = FanShape::new(VertexKind::Smooth, 5);
    /// let at = |x: f64| Vec3::new(x, -x, 1.0);
    /// let limit = LimitWeights::of(fan).combine(&at(0.0), [at(1.0); 5].iter(), [at(2.0); 5].iter());
    /// assert!((limit.z - 1.0).abs() < 1e-12);
    /// ```
    pub fn combine<'a, P: RefinePoint + 'a>(
        &self,
        vertex: &'a P,
        spokes: impl Iterator<Item = &'a P> + Clone,
        cells: impl Iterator<Item = &'a P> + Clone,
    ) -> P {
        assert_eq!(spokes.clone().count(), self.spokes.len(), "one point per spoke");
        assert_eq!(cells.clone().count(), self.cells.len(), "one point per cell");
        let terms = std::iter::once((self.vertex, vertex))
            .chain(self.spokes.iter().copied().zip(spokes))
            .chain(self.cells.iter().copied().zip(cells));
        P::combination(terms)
    }
}

/// The rows of the refinement matrix of a fan: the stencils of V′, of the edge point of every spoke and of the face point
/// of every cell, over the vertices V, the ends of the spokes and the points of the cells of the generic fan, in this
/// order.
///
/// # Cost
/// One step of the refinement of the generic fan on unit stencils.
pub(crate) fn refinement_rows(fan: FanShape) -> Vec<Stencil> {
    let (cage, vertex_ids) = generic_fan(fan);
    let mesh = Mesh::from_cage(&cage, |_, rank| Stencil::unit(rank));
    let vertices = mesh.point_count();
    let edges = mesh.edge_count();
    let (spokes, cells) = (fan.spokes(), fan.cells());
    assert_eq!(
        vertices,
        1 + spokes + cells,
        "the generic fan has V, the end of every spoke and a point per cell"
    );
    debug_assert_eq!(vertex_ids.len(), vertices);
    let refined = mesh.refine();
    let points = refined.mesh.points();
    let spoke_edge = |spoke: usize| {
        (0..edges)
            .find(|&e| {
                let ends = mesh.edge_ends(e);
                ends.contains(&0) && ends.contains(&(1 + spoke))
            })
            .expect("a spoke of the generic fan is an edge")
    };
    let mut rows = vec![points[0].clone()];
    rows.extend((0..spokes).map(|spoke| points[vertices + spoke_edge(spoke)].clone()));
    rows.extend((0..cells).map(|cell| points[vertices + edges + cell].clone()));
    rows
}

/// The cage of the generic fan of a shape and its vertices in the order V, the ends of the spokes, the points of the
/// cells: k quads (V, aᵢ, dᵢ, aᵢ₊₁), the last one closing the cycle for a closed fan. A dart has its first spoke tagged
/// as a crease, a corner has the corner tag; the sharp spokes of an open fan are its boundary edges.
///
/// The positions are placeholders: only the stencils of the refinement of this cage are read.
pub(crate) fn generic_fan(fan: FanShape) -> (Cage, Vec<CageVertexId>) {
    let mut builder = CageBuilder::new(&Cage::new());
    let spokes = fan.spokes();
    let cells = fan.cells();
    let at = |index: usize| Vec3::new(GENERIC_FAN_SPACING * index as f64, 0.0, 0.0);
    let centre = builder.add_vertex(at(0));
    let ends: Vec<CageVertexId> = (0..spokes).map(|k| builder.add_vertex(at(1 + k))).collect();
    let diagonals: Vec<CageVertexId> = (0..cells).map(|k| builder.add_vertex(at(1 + spokes + k))).collect();
    for cell in 0..cells {
        builder.add_face(&[
            centre,
            ends[fan.u_spoke(cell)],
            diagonals[cell],
            ends[fan.v_spoke(cell)],
        ]);
    }
    match fan.kind() {
        VertexKind::Dart => {
            let spoke = builder.edge_between(centre, ends[0]).expect("a spoke is an edge");
            builder.set_sharpness(spoke, Sharpness::Crease);
        }
        VertexKind::Corner | VertexKind::AutomaticCorner => builder.set_corner(centre, true),
        VertexKind::Smooth | VertexKind::Crease => {}
    }
    let cage = builder.finish().cage;
    let mut vertices = vec![centre];
    vertices.extend(ends);
    vertices.extend(diagonals);
    debug_assert_eq!(cage.vertex_count(), vertices.len());
    debug_assert!(
        (0..vertices.len()).all(|k| cage.topology().vertex_id(VertexIndex::from_at(k)) == vertices[k]),
        "the dense index of a vertex of the generic fan is its place in the order of its creation"
    );
    (cage, vertices)
}
