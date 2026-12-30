//! Measurements over the trimmed domains of a single model Face.

use pm_face_algorithms::{FaceIndex, FacePlace};
use pm_geometry::PCurveEval;
use pm_numerics::{SolveError, Vec3};
use pm_oriented_geometry::prelude::*;
use pm_topology::ModelFace;

use crate::{AnalysisFaceRef, PointCurvature};

/// Measurements of the whole Face in model space.
pub trait AnalysisModelFace {
    /// The sum of the areas of all trimmed domains.
    ///
    /// # Errors
    /// The quadrature error of the first chart for which the integral fails.
    ///
    /// # Cost
    /// One area integral per chart.
    fn area(&self) -> Result<f64, SolveError>;

    /// Curvature at the nearest point of the trimmed Face, or none at a singularity.
    ///
    /// # Preconditions
    /// The point is finite.
    ///
    /// # Cost
    /// A spatial index over the charts, projection on the candidates, then one curvature evaluation.
    fn curvature_near(&self, point: Vec3) -> Option<(Vec3, PointCurvature)>;
}

impl AnalysisModelFace for ModelFace<'_> {
    fn area(&self) -> Result<f64, SolveError> {
        self.charts().map(AnalysisFaceRef::area).sum()
    }

    fn curvature_near(&self, point: Vec3) -> Option<(Vec3, PointCurvature)> {
        let first = self.charts().next().expect("a model Face has at least one chart");
        let world = first.world();
        let index = FaceIndex::of_faces(world, self.charts().map(|chart| chart.id()).collect());
        let (place, id) = index.nearest(world, point, 0.0);
        let face = world.face(id);
        let uv = match place.at {
            FacePlace::Inside(uv) => uv,
            FacePlace::Boundary(pos, t) => face.lane_at(pos).pcurve().eval(t),
        };
        Some((face.point(uv), face.curvature_at(uv)?))
    }
}
