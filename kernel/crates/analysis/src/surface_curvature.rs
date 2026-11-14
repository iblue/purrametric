//! The curvature of faces for their inspection: the principal curvatures at a point and at every point of a mesh,
//! signed so that a face that bulges out of its material has positive curvature, the ranges of the quantities an
//! application colours a face by, and the curvature combs of the parameter lines of a face.
//!
//! The sign: the fundamental forms give the curvature positive where the surface bends towards its normal
//! ([`pm_geometry::FundamentalForms::principal`]); a face that bulges out bends away from its outward normal, so the
//! curvature of a face is the negated one for its outward normal. A sphere seen from outside has +1/r, a hole −1/r.

use std::cmp::Ordering;
use std::sync::Arc;

use pm_face_algorithms::Containment;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::IntersectionError;
use pm_geometry::{CombTooth, Curve, Line2, PCurve, ParameterAxis, Principal, SurfaceCurve, SurfaceEval};
use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, Vec2, Vec3, compare_exact, compare_with_tolerance, largest_exact, same_parameter,
    total_order_key,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{FaceRef, Facing};

use crate::mesh::FaceMesh;

/// How far a point where the surface has no curvature (a pole, where its derivatives degenerate) is moved towards the
/// middle of the range of its face before its curvature is taken, as a share of the way there: a millionth, so that
/// the curvature is that of the surface beside the pole to the accuracy anyone reads it, and the derivatives are
/// regular. Each further attempt moves ten times as far.
pub const CURVATURE_POLE_STEP: f64 = 1e-6;

/// How many times the step off a pole grows tenfold before a point counts as having no curvature: from a millionth
/// of the way to a tenth, beyond which the point would no longer stand for the pole.
pub const CURVATURE_POLE_ATTEMPTS: usize = 6;

/// The curvature below which a point counts as flat, in 1/mm: a radius of a kilometre, beyond every part; the radius
/// of a flat point is infinite and has no colour on a scale of radii.
pub const CURVATURE_FLAT: f64 = 1e-6;

/// The shares of the area below the lower and the upper end of an automatic range: the 5th and the 95th percentile,
/// so that the few points of extreme curvature (a tight corner of a blend, the neighbourhood of a pole) do not
/// squeeze the colours of the rest of the faces into one end of the scale.
pub const CURVATURE_PERCENTILES: [f64; 2] = [0.05, 0.95];

/// The automatic range of the radius where no point of the faces is curved, in mm: three decades about the size of a
/// common part, so that a scale exists and no point takes a colour from it.
pub const RADIUS_RANGE_WITHOUT_CURVATURE: [f64; 2] = [1.0, 1000.0];

/// The factors of the one radius of faces of constant radius (a cylinder, a sphere) that make their automatic range:
/// half and one and a half times it, so that the radius lies in the middle of the scale.
pub const RADIUS_RANGE_OF_ONE_RADIUS: [f64; 2] = [0.5, 1.5];

/// The principal curvatures of a face at a point, signed for the face ([`crate::surface_curvature`]): positive where
/// the face bulges out of its material.
///
/// Invariant: `k1` ≥ `k2`; `d1` and `d2` are perpendicular unit vectors in the tangent plane, the directions of `k1`
/// and `k2` (on an umbilic any two such). Established by [`crate::AnalysisFaceRef::curvature_at`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PointCurvature {
    /// The larger principal curvature, in 1/mm.
    pub k1: f64,
    /// The smaller principal curvature, in 1/mm.
    pub k2: f64,
    /// The direction of `k1`.
    pub d1: Vec3,
    /// The direction of `k2`.
    pub d2: Vec3,
}

impl PointCurvature {
    /// The Gaussian curvature k1 · k2, in 1/mm².
    pub fn gaussian(&self) -> f64 {
        self.k1 * self.k2
    }

    /// The mean curvature (k1 + k2) / 2, in 1/mm.
    pub fn mean(&self) -> f64 {
        (self.k1 + self.k2) / 2.0
    }
}

/// The automatic ranges of the quantities of a curvature map: each [lo, hi] for a scale of colours.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurvatureRanges {
    /// The Gaussian curvature, in 1/mm², symmetric about 0.
    pub gaussian: [f64; 2],
    /// The mean curvature, in 1/mm, symmetric about 0.
    pub mean: [f64; 2],
    /// The larger principal curvature, in 1/mm, symmetric about 0.
    pub max: [f64; 2],
    /// The smaller principal curvature, in 1/mm, symmetric about 0.
    pub min: [f64; 2],
    /// The radius 1 / max(|k1|, |k2|) of the points that are not flat, in mm.
    pub radius: [f64; 2],
}

/// The curvature of `face` at (u, v): see [`crate::AnalysisFaceRef::curvature_at`].
pub(crate) fn curvature_at(face: FaceRef<'_>, uv: Vec2) -> Option<PointCurvature> {
    let surface = face.surface();
    let middle = face.uv_box().center();
    let mut share = CURVATURE_POLE_STEP;
    let mut at = uv;
    for _ in 0..=CURVATURE_POLE_ATTEMPTS {
        let d = surface.derivatives(at.x, at.y, 2);
        if let Some(forms) = d.fundamental_forms() {
            let principal = forms.principal();
            // The forms bend positive towards S_u × S_v; the face bulges out where it bends away from its outward
            // normal, which is S_u × S_v on an outward face.
            let principal: Principal = match face.facing() {
                Facing::Outward => principal.negated(),
                Facing::Inward => principal,
            };
            let direction = |p: Vec2| d.image(p).normalized().unwrap_or(Vec3::ZERO);
            return Some(PointCurvature {
                k1: principal.k1,
                k2: principal.k2,
                d1: direction(principal.d1),
                d2: direction(principal.d2),
            });
        }
        at = uv + (middle - uv) * share;
        share *= 10.0;
    }
    None
}

/// The curvatures of `face` at every point of its mesh: see [`crate::AnalysisFaceRef::mesh_curvatures`].
pub(crate) fn mesh_curvatures(face: FaceRef<'_>, mesh: &FaceMesh) -> Vec<[f64; 2]> {
    mesh.uvs
        .iter()
        .map(|&uv| curvature_at(face, uv).map_or([0.0; 2], |c| [c.k1, c.k2]))
        .collect()
}

/// The value at the share `share` of the total weight of `values`, each with its weight, sorted by value; none for no
/// weight.
fn percentile(values: &mut [(f64, f64)], share: f64) -> Option<f64> {
    values.sort_by_key(|(v, _)| total_order_key(*v));
    let total: f64 = values.iter().map(|(_, w)| w).sum();
    let goal = total * share;
    let mut sum = 0.0;
    for &(value, weight) in values.iter() {
        sum += weight;
        if compare_exact(
            sum,
            goal,
            "sums of weights of the same values, in the same order; a tie reaches the share",
        ) != Ordering::Less
        {
            return Some(value);
        }
    }
    values.last().map(|(v, _)| *v)
}

impl CurvatureRanges {
    /// The automatic ranges over meshes with the curvatures of their points ([`crate::AnalysisFaceRef::mesh_curvatures`]):
    /// per quantity the [`CURVATURE_PERCENTILES`] of its values weighted by the area of the mesh around each point (a
    /// third of each triangle at it). A signed quantity gets the range symmetric about 0 out to the larger end, at
    /// least [`CURVATURE_FLAT`] (its square for the Gaussian curvature); the radius its percentiles over the points
    /// that are not flat, [`RADIUS_RANGE_OF_ONE_RADIUS`] of a radius where both ends agree within the linear
    /// resolution, and [`RADIUS_RANGE_WITHOUT_CURVATURE`] where no point is curved.
    ///
    /// # Parameters
    /// - `meshes`: each mesh with the curvatures (k1, k2) of its points, in the order of its points.
    ///
    /// # Returns
    /// The ranges.
    ///
    /// # Preconditions
    /// Each list of curvatures has one entry per point of its mesh.
    ///
    /// # Cost
    /// O(p log p) for p points in all, one allocation per quantity.
    ///
    /// # Examples
    /// ```
    /// use pm_analysis::CurvatureRanges;
    ///
    /// // No mesh: no curvature, the default scale of radii.
    /// let ranges = CurvatureRanges::of(&[]);
    /// assert_eq!(ranges.radius, pm_analysis::RADIUS_RANGE_WITHOUT_CURVATURE);
    /// assert_eq!(ranges.mean, [-pm_analysis::CURVATURE_FLAT, pm_analysis::CURVATURE_FLAT]);
    /// ```
    pub fn of(meshes: &[(&FaceMesh, &[[f64; 2]])]) -> CurvatureRanges {
        let mut quantities: [Vec<(f64, f64)>; 5] = Default::default();
        for (mesh, curvatures) in meshes {
            assert_eq!(mesh.points.len(), curvatures.len(), "one curvature per point of a mesh");
            let mut weights = vec![0.0; mesh.points.len()];
            for t in mesh.triangles.as_chunks::<3>().0 {
                let [a, b, c] = t.map(|i| i as usize);
                let area = (mesh.points[b] - mesh.points[a])
                    .cross(mesh.points[c] - mesh.points[a])
                    .length()
                    / 2.0;
                for i in [a, b, c] {
                    weights[i] += area / 3.0;
                }
            }
            for (&[k1, k2], &w) in curvatures.iter().zip(&weights) {
                quantities[0].push((k1 * k2, w));
                quantities[1].push(((k1 + k2) / 2.0, w));
                quantities[2].push((k1, w));
                quantities[3].push((k2, w));
                let largest = largest_exact(
                    [k1.abs(), k2.abs()],
                    0.0,
                    "magnitudes of curvatures, the larger of which gives the radius; a tie changes nothing",
                );
                if compare_exact(
                    largest,
                    CURVATURE_FLAT,
                    "a curvature against the flat one, a tie is flat",
                ) == Ordering::Greater
                {
                    quantities[4].push((1.0 / largest, w));
                }
            }
        }
        let [gaussian, mean, max, min, radius] = quantities;
        let symmetric = |mut values: Vec<(f64, f64)>, floor: f64| {
            let lo = percentile(&mut values, CURVATURE_PERCENTILES[0]).unwrap_or(0.0);
            let hi = percentile(&mut values, CURVATURE_PERCENTILES[1]).unwrap_or(0.0);
            let reach = largest_exact(
                [lo.abs(), hi.abs()],
                floor,
                "the magnitudes of the ends and the floor, the largest of which bounds the range; a tie changes nothing",
            );
            [-reach, reach]
        };
        let radius = {
            let mut values = radius;
            match (
                percentile(&mut values, CURVATURE_PERCENTILES[0]),
                percentile(&mut values, CURVATURE_PERCENTILES[1]),
            ) {
                (Some(lo), Some(hi)) => match compare_with_tolerance(lo, hi, LINEAR_RESOLUTION) {
                    Comparison::Within => RADIUS_RANGE_OF_ONE_RADIUS.map(|f| f * lo),
                    Comparison::Less | Comparison::Greater => [lo, hi],
                },
                _ => RADIUS_RANGE_WITHOUT_CURVATURE,
            }
        };
        CurvatureRanges {
            gaussian: symmetric(gaussian, CURVATURE_FLAT * CURVATURE_FLAT),
            mean: symmetric(mean, CURVATURE_FLAT),
            max: symmetric(max, CURVATURE_FLAT),
            min: symmetric(min, CURVATURE_FLAT),
            radius,
        }
    }
}

/// The curvature combs of the parameter lines of `face`: see [`crate::AnalysisFaceRef::isoline_combs`].
pub(crate) fn isoline_combs(
    face: FaceRef<'_>,
    axes: &[ParameterAxis],
    lines: usize,
    density: usize,
) -> Result<Vec<Vec<CombTooth>>, IntersectionError> {
    assert!(lines >= 1 && density >= 1, "at least one line and one tooth");
    let range = face.uv_box();
    let surface = face.surface();
    let mut runs = Vec::new();
    for &axis in axes {
        // A u line runs along u at a fixed v, and the lines are spread over the range of v.
        let ((t0, t1), (c0, c1)) = match axis {
            ParameterAxis::U => ((range.min.x, range.max.x), (range.min.y, range.max.y)),
            ParameterAxis::V => ((range.min.y, range.max.y), (range.min.x, range.max.x)),
        };
        for j in 0..lines {
            let c = c0 + (c1 - c0) * (j as f64 + 0.5) / lines as f64;
            let line = match axis {
                ParameterAxis::U => Line2::new(Vec2::new(0.0, c), Vec2::new(1.0, 0.0)),
                ParameterAxis::V => Line2::new(Vec2::new(c, 0.0), Vec2::new(0.0, 1.0)),
            };
            let pcurve = PCurve::Line2(line);
            let curve = Curve::Surface(Arc::new(SurfaceCurve::new(surface.clone(), pcurve.clone())));
            // The pieces between the places where the line meets the boundary, inside the face.
            let mut places = vec![t0];
            for crossing in face.crossings(&curve, &pcurve, t0, t1, LINEAR_RESOLUTION)? {
                places.push(crossing.t0);
                places.push(crossing.t1);
            }
            places.push(t1);
            let pieces: Vec<(f64, f64)> = places
                .as_chunks::<2>()
                .0
                .iter()
                .map(|&[a, b]| (a, b))
                .filter(|&(a, b)| {
                    !same_parameter(a, b)
                        && compare_exact(a, b, "places of crossings, ascending along the line") == Ordering::Less
                        && matches!(
                            face.try_classify(pcurve_point(&line, (a + b) / 2.0)),
                            Some(Containment::Inside)
                        )
                })
                .collect();
            let inside: f64 = pieces.iter().map(|(a, b)| b - a).sum();
            for (a, b) in pieces {
                let share = ((density as f64) * (b - a) / inside).round() as usize;
                runs.extend(curve.comb(a, b, share.max(1)));
            }
        }
    }
    Ok(runs)
}

/// The point of the line in the parameter plane at t.
fn pcurve_point(line: &Line2, t: f64) -> Vec2 {
    line.origin() + line.direction() * t
}
