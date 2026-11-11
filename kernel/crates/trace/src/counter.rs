//! Counters of work in inner loops and the set of all counters.
//!
//! Because the kernel computes deterministically, counters are the same on every machine, and tests compare them with
//! a snapshot. Counting costs one addition into the buffer of the thread at [`crate::TraceLevel::Spans`] and above, no
//! atomic operation, and nothing but a comparison at [`crate::TraceLevel::Off`].

use std::ops::{Add, AddAssign};

/// A counter of work, top to bottom by the layer that counts it.
///
/// A new variant is appended to its layer's group; the order is the index into [`CounterSet`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Counter {
    /// Operations: candidate pairs after presorting (boolean: vertices, edges and faces; blend: sheet pieces against
    /// vertices, edges, faces and each other).
    CandidatePairs,
    /// Face algorithms: intersections of two faces.
    FaceIntersections,
    /// Face algorithms: classifications of a point with respect to a face or a body (a solid, a sheet or a shell).
    Classifications,
    /// Face algorithms: moves of the point in a classification because the ray could not be decided.
    ClassifyRetries,
    /// Geometric algorithms: intersections of two surfaces.
    SurfaceIntersections,
    /// Geometric algorithms: intersections of a curve and a surface.
    CurveSurfaceIntersections,
    /// Geometric algorithms: projections of a point onto a curve or a surface.
    Projections,
    /// Geometric algorithms: steps while tracing an intersection curve.
    MarchingSteps,
    /// Geometric algorithms: pairs of pieces of two surfaces the search for start points of an intersection takes up,
    /// each tested by its boxes and normal cones and then dropped, kept as a start or halved.
    SubdivisionPairs,
    /// Geometric algorithms: regions an intersection of two surfaces left undecided, after merging, whether the
    /// caller drops them beside its faces or fails at them.
    UncertainRegions,
    /// Geometry: evaluations of a surface (point or derivatives).
    SurfaceEvaluations,
    /// Geometry: evaluations of a curve.
    CurveEvaluations,
    /// Geometry: fits of a spline to procedural geometry, e.g. a chunk of a blend surface or a contact curve of a blend.
    Fits,
    /// Geometry: exact cross sections of a blend surface, each a solution of its system: where the surface is built
    /// and extended, and where an exact contact point is asked for; none while it is evaluated or cut, whose answers
    /// come from its fit.
    BlendSections,
    /// Numerics: calls of Newton.
    NewtonSolves,
    /// Numerics: steps of Newton, over all calls.
    NewtonSteps,
    /// Numerics: solvers that ended without convergence.
    NotConverged,
    /// Numerics: steps of Gauss-Newton.
    GaussNewtonSteps,
    /// Numerics: steps of the root search of a function.
    RootSteps,
    /// Numerics: parts of the range of a function that the search of its band decides by an enclosure, e.g. the pieces
    /// of a curve against a surface.
    BandParts,
    /// Numerics: parts of a range that the isolation of the zeros of a function by a Lipschitz constant visits.
    IsolationParts,
    /// Numerics: subintervals, cells or triangles of the adaptive quadrature.
    QuadratureIntervals,
    /// Arena: leaves copied while writing (path copying), a measure of the memory a feature newly occupies.
    LeafCopies,
}

impl Counter {
    /// All counters in the order of their index.
    pub const ALL: [Counter; COUNTER_COUNT] = [
        Counter::CandidatePairs,
        Counter::FaceIntersections,
        Counter::Classifications,
        Counter::ClassifyRetries,
        Counter::SurfaceIntersections,
        Counter::CurveSurfaceIntersections,
        Counter::Projections,
        Counter::MarchingSteps,
        Counter::SubdivisionPairs,
        Counter::UncertainRegions,
        Counter::SurfaceEvaluations,
        Counter::CurveEvaluations,
        Counter::Fits,
        Counter::BlendSections,
        Counter::NewtonSolves,
        Counter::NewtonSteps,
        Counter::NotConverged,
        Counter::GaussNewtonSteps,
        Counter::RootSteps,
        Counter::BandParts,
        Counter::IsolationParts,
        Counter::QuadratureIntervals,
        Counter::LeafCopies,
    ];

    /// The index of the counter in a [`CounterSet`].
    ///
    /// # Cost
    /// O(1).
    pub fn index(self) -> usize {
        self as usize
    }

    /// The identifier of the counter, as in the source, for logs (e.g. `"NewtonSteps"`).
    ///
    /// # Cost
    /// O(1), no allocation.
    pub fn name(self) -> &'static str {
        match self {
            Counter::CandidatePairs => "CandidatePairs",
            Counter::FaceIntersections => "FaceIntersections",
            Counter::Classifications => "Classifications",
            Counter::ClassifyRetries => "ClassifyRetries",
            Counter::SurfaceIntersections => "SurfaceIntersections",
            Counter::CurveSurfaceIntersections => "CurveSurfaceIntersections",
            Counter::Projections => "Projections",
            Counter::MarchingSteps => "MarchingSteps",
            Counter::SubdivisionPairs => "SubdivisionPairs",
            Counter::UncertainRegions => "UncertainRegions",
            Counter::SurfaceEvaluations => "SurfaceEvaluations",
            Counter::CurveEvaluations => "CurveEvaluations",
            Counter::Fits => "Fits",
            Counter::BlendSections => "BlendSections",
            Counter::NewtonSolves => "NewtonSolves",
            Counter::NewtonSteps => "NewtonSteps",
            Counter::NotConverged => "NotConverged",
            Counter::GaussNewtonSteps => "GaussNewtonSteps",
            Counter::RootSteps => "RootSteps",
            Counter::BandParts => "BandParts",
            Counter::IsolationParts => "IsolationParts",
            Counter::QuadratureIntervals => "QuadratureIntervals",
            Counter::LeafCopies => "LeafCopies",
        }
    }
}

/// The number of variants of [`Counter`], the length of a [`CounterSet`]. Follows from the enum.
pub const COUNTER_COUNT: usize = Counter::LeafCopies as usize + 1;

/// One value per counter.
///
/// Invariant: `values[c.index()]` is the value of counter `c`; the array has exactly one slot per variant, guaranteed
/// by its length [`COUNTER_COUNT`].
///
/// # Cost
/// `COUNTER_COUNT` × 8 bytes inline, no heap.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct CounterSet {
    values: [u64; COUNTER_COUNT],
}

impl CounterSet {
    /// The value of a counter.
    ///
    /// # Cost
    /// O(1).
    pub fn get(&self, counter: Counter) -> u64 {
        self.values[counter.index()]
    }

    /// Adds `n` to a counter. Wraps on overflow, which a count of work never reaches.
    ///
    /// # Cost
    /// O(1).
    pub fn count(&mut self, counter: Counter, n: u64) {
        let slot = &mut self.values[counter.index()];
        *slot = slot.wrapping_add(n);
    }

    /// True if every counter is zero.
    ///
    /// # Cost
    /// O(`COUNTER_COUNT`).
    pub fn is_zero(&self) -> bool {
        self.values.iter().all(|&v| v == 0)
    }

    /// The counters that are not zero, in the order of their index.
    ///
    /// # Cost
    /// O(`COUNTER_COUNT`), no allocation.
    pub fn nonzero(&self) -> impl Iterator<Item = (Counter, u64)> + '_ {
        Counter::ALL
            .into_iter()
            .map(|c| (c, self.get(c)))
            .filter(|&(_, v)| v != 0)
    }
}

impl AddAssign for CounterSet {
    fn add_assign(&mut self, other: CounterSet) {
        for (a, b) in self.values.iter_mut().zip(other.values) {
            *a = a.wrapping_add(b);
        }
    }
}

impl Add for CounterSet {
    type Output = CounterSet;

    /// The sum per counter. Integer addition does not depend on the order, so sums over threads are deterministic.
    fn add(mut self, other: CounterSet) -> CounterSet {
        self += other;
        self
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn all_lists_every_counter_at_its_index() {
        for (i, c) in Counter::ALL.iter().enumerate() {
            assert_eq!(c.index(), i);
            assert_eq!(format!("{c:?}"), c.name());
        }
    }

    #[test]
    fn add_and_get() {
        let mut a = CounterSet::default();
        assert!(a.is_zero());
        a.count(Counter::NewtonSteps, 3);
        a.count(Counter::NewtonSteps, 4);
        assert_eq!(a.get(Counter::NewtonSteps), 7);
        assert_eq!(a.get(Counter::RootSteps), 0);
        assert!(!a.is_zero());
    }

    #[test]
    fn sum_is_per_counter() {
        let mut a = CounterSet::default();
        a.count(Counter::Fits, 2);
        let mut b = CounterSet::default();
        b.count(Counter::Fits, 5);
        b.count(Counter::LeafCopies, 1);
        let c = a + b;
        assert_eq!(c.get(Counter::Fits), 7);
        assert_eq!(c.get(Counter::LeafCopies), 1);
        assert_eq!(
            c.nonzero().collect::<Vec<_>>(),
            vec![(Counter::Fits, 7), (Counter::LeafCopies, 1)]
        );
    }
}
