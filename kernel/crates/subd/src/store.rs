//! The stencils of the points a layout needs, in flat arrays.
//!
//! Every control point of every face is a fixed weighted sum of the positions of the vertices of the cage. The store
//! keeps those sums: one array of the dense indices of the vertices, one of the weights, and per point the offset of its
//! terms. Applying it to positions gives the points; the inverse index says which points a vertex enters.

use pm_numerics::Vec3;

use crate::stencil::Stencil;

/// The stencils of a layout's points.
///
/// Invariant: `offsets` has one entry more than there are points and rises; the terms of point p are
/// `indices[offsets[p]..offsets[p + 1]]` with the weights at the same places, ascending by vertex index. Established by
/// [`PointStore::push`].
///
/// # Cost
/// 12 bytes per term (a 4-byte index and an 8-byte weight) and 4 per point; no allocation per point.
#[derive(Clone, Debug)]
pub(crate) struct PointStore {
    offsets: Vec<u32>,
    indices: Vec<u32>,
    weights: Vec<f64>,
}

impl PointStore {
    /// A store without points.
    pub(crate) fn new() -> PointStore {
        PointStore {
            offsets: vec![0],
            indices: Vec::new(),
            weights: Vec::new(),
        }
    }

    /// The number of points.
    pub(crate) fn len(&self) -> usize {
        self.offsets.len() - 1
    }

    /// The number of terms of all points together.
    pub(crate) fn term_count(&self) -> usize {
        self.indices.len()
    }

    /// Adds the point of a stencil and returns its index.
    pub(crate) fn push(&mut self, stencil: &Stencil) -> u32 {
        let index = u32::try_from(self.len()).expect("a layout has fewer than u32::MAX points");
        for &(vertex, weight) in stencil.terms() {
            self.indices.push(vertex);
            self.weights.push(weight);
        }
        self.offsets
            .push(u32::try_from(self.indices.len()).expect("a layout has fewer than u32::MAX terms"));
        index
    }

    /// Adds a copy of point `point` of another store and returns its index.
    ///
    /// # Preconditions
    /// `point` is a point of `other`.
    pub(crate) fn push_copy(&mut self, other: &PointStore, point: usize) -> u32 {
        let index = u32::try_from(self.len()).expect("a layout has fewer than u32::MAX points");
        let (vertices, weights) = other.terms(point);
        self.indices.extend_from_slice(vertices);
        self.weights.extend_from_slice(weights);
        self.offsets
            .push(u32::try_from(self.indices.len()).expect("a layout has fewer than u32::MAX terms"));
        index
    }

    /// The vertices and the weights of point `point`.
    pub(crate) fn terms(&self, point: usize) -> (&[u32], &[f64]) {
        let (from, to) = (self.offsets[point] as usize, self.offsets[point + 1] as usize);
        (&self.indices[from..to], &self.weights[from..to])
    }

    /// The position of point `point` for the positions of the vertices of the cage.
    ///
    /// # Preconditions
    /// `positions` has an entry for every vertex the point reads.
    ///
    /// # Cost
    /// O(terms of the point), no allocation.
    pub(crate) fn position(&self, point: usize, positions: &[Vec3]) -> Vec3 {
        let (vertices, weights) = self.terms(point);
        let mut sum = Vec3::ZERO;
        for (&vertex, &weight) in vertices.iter().zip(weights) {
            sum = sum + positions[vertex as usize] * weight;
        }
        sum
    }

    /// The positions of all points.
    pub(crate) fn positions(&self, positions: &[Vec3]) -> Vec<Vec3> {
        (0..self.len()).map(|point| self.position(point, positions)).collect()
    }
}
