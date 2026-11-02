//! The area sensitivity of a body: a bound of how fast its area can change when its boundary moves.
//!
//! If every point of the boundary moves along the normal by h, with |h| ≤ d, the area changes to first order by
//! −∫ 2·H·h dA over the faces (H the mean curvature) and by ∫ θ·h ds along the edges (θ the angle between the normals
//! of the two faces of an edge, 0 where they meet tangentially). Since |2·H| = |κ₁ + κ₂| ≤ √(2·(κ₁² + κ₂²)), both
//! are bounded by d · S with
//!
//! S = ∫ √(2·(κ₁² + κ₂²)) dA over the faces + ∫ θ ds along the edges.
//!
//! Whoever compares the areas of two shapes that lie within d of each other, e.g. a body and its export with
//! approximated surfaces, needs that bound: the area has no bound by the distance alone.
//!
//! The faces are integrated as their area is ([`crate::mass`]: triangles of the region in the parameter plane on the
//! exact surface, corrected at the sides on lanes), with the density √(2·(κ₁² + κ₂²))·|S_u × S_v| from the second
//! derivatives, κ₁² + κ₂² = (2·H)² − 2·K; the edges along their curves, the angle from the normals of the faces of
//! their lanes at each parameter.
//!
//! Decision (the total absolute mean curvature ∫ |2·H| dA, the exact first-order bound): |2·H| has a kink along
//! every line where H changes its sign (on the inside of a torus whose tube is at least half its major radius, on a
//! spindle torus), across which the adaptive quadrature cannot meet a target spread by area and does not converge.
//! The density of the bound is smooth wherever the surface is not flat in both directions at once (isolated points of
//! a free-form surface). It is the exact value for a sphere and √2 times it for a cylinder; a tolerance it scales
//! needs no more. Rejected: |κ₁| + |κ₂|, which has a kink along every line where one principal curvature vanishes,
//! e.g. the top and the bottom circle of every torus.
//!
//! **Cost:** as the area, with second derivatives instead of first, plus per edge with two lanes an adaptive
//! quadrature of 15 evaluations of the curve and of both surfaces per subinterval.

use pm_geometry::{CurveEval, SurfaceEval};
use pm_numerics::{Quadrature, SolveError, Transform, Vec2, larger_exact, sqrt};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyRef, EdgeRef, LaneRef};
use pm_trace::{Module, Span, Trace};

use crate::AnalysisBodyRef;
use crate::mass::{face_density_integral, faces_of, is_positive_target, per_face};

/// See [`AnalysisBodyRef::area_sensitivity`].
pub(crate) fn area_sensitivity(body: BodyRef<'_>, target: f64) -> Result<f64, SolveError> {
    assert!(
        is_positive_target(target),
        "the target of the area sensitivity is positive, got {target}"
    );
    Trace::span(Span::MassProperties, Module::Analysis, || {
        let size = body.bounding_box(&Transform::IDENTITY).diagonal();
        let faces = faces_of(body);
        let edges: Vec<EdgeRef<'_>> = body.edges().collect();
        let share = target / (faces.len() + edges.len()) as f64;
        let parts = per_face(body, &faces, size, |face, region| {
            let surface = face.surface();
            face_density_integral(face, region, share, &|uv: Vec2| {
                let d = surface.derivatives(uv.x, uv.y, 2);
                match d.fundamental_forms() {
                    Some(forms) => {
                        let mean = 2.0 * forms.mean_curvature();
                        let squares = larger_exact(
                            mean * mean - 2.0 * forms.gaussian_curvature(),
                            0.0,
                            "κ₁² + κ₂², a sum of squares as computed: below 0 only by rounding",
                        );
                        // The bound per area of the surface times the area per area of the parameter plane.
                        sqrt(2.0 * squares) * d.at(1, 0).cross(d.at(0, 1)).length()
                    }
                    // A pole: the area of the surface vanishes there, and with it the density.
                    None => 0.0,
                }
            })
        });
        let mut sum = 0.0;
        for part in parts {
            sum += part?;
        }
        for edge in edges {
            sum += edge_angle_integral(edge, share)?;
        }
        Ok(sum)
    })
}

/// ∫ θ ds along `edge`: θ the angle between the normals of its two faces (out of the material) at each point; 0 for
/// an edge that does not lie between two lanes (the boundary of a sheet), and for a seam, whose two lanes have the same
/// normal.
fn edge_angle_integral(edge: EdgeRef<'_>, target: f64) -> Result<f64, SolveError> {
    let lanes: Vec<LaneRef<'_>> = edge.lanes().collect();
    let [a, b] = lanes[..] else {
        return Ok(0.0);
    };
    let curve = edge.curve();
    // The curve is smooth between its spans, the normals of the faces between theirs; the rule converges on each
    // piece between the stops of the curve.
    let stops = curve.spans(edge.t0(), edge.t1());
    let pieces = (stops.len() - 1).max(1);
    let mut sum = 0.0;
    for w in stops.windows(2) {
        sum += Quadrature::integrate(
            |t| a.normal(t).angle(b.normal(t)) * curve.derivatives(t, 1).at(1).length(),
            w[0],
            w[1],
            target / pieces as f64,
        )?;
    }
    Ok(sum)
}
