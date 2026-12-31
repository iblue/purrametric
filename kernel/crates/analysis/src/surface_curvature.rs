//! The curvature of faces for their inspection: the principal curvatures at a point and at every point of a mesh,
//! signed so that a face that bulges out of its material has positive curvature, the ranges of the quantities an
//! application colours a face by, and the curvature combs of the parameter lines of a face.
//!
//! The sign: the fundamental forms give the curvature positive where the surface bends towards its normal
//! ([`pm_geometry::FundamentalForms::principal`]); a face that bulges out bends away from its outward normal, so the
//! curvature of a face is the negated one for its outward normal. A sphere seen from outside has +1/r, a hole −1/r.

use std::cmp::Ordering;
use std::sync::Arc;

use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::IntersectionError;
use pm_geometry::{
    CombTooth, Curve, Line2, PCurve, ParameterAxis, Principal, SurfaceCurve, SurfaceDerivatives, SurfaceEval,
};
use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, Vec2, Vec3, compare_exact, compare_with_tolerance, larger_exact, smaller_exact,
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

/// The shares of the area below the lower and the upper end of an automatic range: the 5th and the 95th percentile of
/// the area that is not flat, so that the few points of extreme curvature (a tight corner of a blend, the
/// neighbourhood of a pole) do not squeeze the colours of the rest of the faces into one end of the scale.
pub const CURVATURE_PERCENTILES: [f64; 2] = [0.05, 0.95];

/// The end of the automatic range of a curvature where no point of the faces has any, in 1/mm: that of a radius of a
/// metre, the largest of [`RADIUS_RANGE_WITHOUT_CURVATURE`], a thousand times [`CURVATURE_FLAT`], so that a flat face
/// has the one colour of 0 and the rounding of its curvature none. The Gaussian curvature, a product of two, has its
/// square.
pub const CURVATURE_RANGE_WITHOUT_CURVATURE: f64 = 1e-3;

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

/// A quantity a curvature map colours the points of a face by.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CurvatureQuantity {
    /// The Gaussian curvature k1 · k2, in 1/mm².
    Gaussian,
    /// The mean curvature (k1 + k2) / 2, in 1/mm.
    Mean,
    /// The larger principal curvature k1, in 1/mm.
    Max,
    /// The smaller principal curvature k2, in 1/mm.
    Min,
    /// The smallest radius 1 / max(|k1|, |k2|), in mm.
    Radius,
}

impl CurvatureQuantity {
    /// Every quantity, each once.
    pub const ALL: [CurvatureQuantity; 5] = [
        CurvatureQuantity::Gaussian,
        CurvatureQuantity::Mean,
        CurvatureQuantity::Max,
        CurvatureQuantity::Min,
        CurvatureQuantity::Radius,
    ];

    /// The value of the quantity at a point.
    ///
    /// # Parameters
    /// - `curvatures`: the principal curvatures k1 ≥ k2 of the point, in 1/mm.
    ///
    /// # Returns
    /// The value in the unit of the quantity; the radius is infinite where both curvatures are 0.
    ///
    /// # Examples
    /// ```
    /// use pm_analysis::CurvatureQuantity;
    ///
    /// // A saddle that bulges with the radius 2 one way and sinks with the radius 4 the other way.
    /// assert_eq!(CurvatureQuantity::Mean.of([0.5, -0.25]), 0.125);
    /// assert_eq!(CurvatureQuantity::Gaussian.of([0.5, -0.25]), -0.125);
    /// assert_eq!(CurvatureQuantity::Radius.of([0.5, -0.25]), 2.0);
    /// ```
    pub fn of(self, curvatures: [f64; 2]) -> f64 {
        let [k1, k2] = curvatures;
        match self {
            CurvatureQuantity::Gaussian => k1 * k2,
            CurvatureQuantity::Mean => (k1 + k2) / 2.0,
            CurvatureQuantity::Max => k1,
            CurvatureQuantity::Min => k2,
            CurvatureQuantity::Radius => 1.0 / larger_magnitude(k1, k2),
        }
    }

    /// Whether the quantity is flat where the principal curvatures are `k1` ≥ `k2`: the curvature it is made of is at
    /// most [`CURVATURE_FLAT`]. The Gaussian curvature is flat where one of the two is, as on a cylinder, whatever the
    /// other one: its value there is the rounding of 0. The radius is flat where both are.
    fn is_flat(self, [k1, k2]: [f64; 2]) -> bool {
        let decisive = match self {
            CurvatureQuantity::Gaussian => smaller_exact(
                k1.abs(),
                k2.abs(),
                "magnitudes of curvatures, the smaller of which makes their product flat; a tie changes nothing",
            ),
            CurvatureQuantity::Mean | CurvatureQuantity::Max | CurvatureQuantity::Min => self.of([k1, k2]).abs(),
            CurvatureQuantity::Radius => larger_magnitude(k1, k2),
        };
        compare_exact(
            decisive,
            CURVATURE_FLAT,
            "a curvature against the flat one, a tie is flat",
        ) != Ordering::Greater
    }
}

/// The larger of |k1| and |k2|, the curvature whose radius is the smallest at a point.
fn larger_magnitude(k1: f64, k2: f64) -> f64 {
    larger_exact(
        k1.abs(),
        k2.abs(),
        "magnitudes of curvatures, the larger of which gives the radius; a tie changes nothing",
    )
}

/// The automatic ranges of the quantities of a curvature map: each [lo, hi] for a scale of colours.
///
/// Invariant: lo < hi, both finite. Established by [`CurvatureRanges::of`].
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

/// The curvature of `face` where its surface has the derivatives `d`; none where they are degenerate (a pole).
///
/// # Preconditions
/// The order of `d` is at least 2.
pub(crate) fn curvature_from(face: FaceRef<'_>, d: &SurfaceDerivatives) -> Option<PointCurvature> {
    let principal = d.fundamental_forms()?.principal();
    // The forms bend positive towards S_u × S_v; the face bulges out where it bends away from its outward
    // normal, which is S_u × S_v on an outward face.
    let principal: Principal = match face.facing() {
        Facing::Outward => principal.negated(),
        Facing::Inward => principal,
    };
    let direction = |p: Vec2| d.image(p).normalized().unwrap_or(Vec3::ZERO);
    Some(PointCurvature {
        k1: principal.k1,
        k2: principal.k2,
        d1: direction(principal.d1),
        d2: direction(principal.d2),
    })
}

/// The curvature of `face` at (u, v): see [`crate::AnalysisFaceRef::curvature_at`].
pub(crate) fn curvature_at(face: FaceRef<'_>, uv: Vec2) -> Option<PointCurvature> {
    let surface = face.surface();
    let at = |uv: Vec2| curvature_from(face, &surface.derivatives(uv.x, uv.y, 2));
    at(uv).or_else(|| {
        // Off a pole. The range of the face is asked for only here: its box costs as much as many evaluations.
        let middle = face.uv_box().center();
        let mut share = CURVATURE_POLE_STEP;
        (0..CURVATURE_POLE_ATTEMPTS).find_map(|_| {
            let beside = uv + (middle - uv) * share;
            share *= 10.0;
            at(beside)
        })
    })
}

/// The curvatures of `face` at every point of its mesh: see [`crate::AnalysisFaceRef::mesh_curvatures`].
pub(crate) fn mesh_curvatures(face: FaceRef<'_>, mesh: &FaceMesh) -> Vec<[f64; 2]> {
    mesh.uvs
        .iter()
        .map(|&uv| curvature_at(face, uv).map_or([0.0; 2], |c| [c.k1, c.k2]))
        .collect()
}

/// Sorts samples by value and returns the first value reaching a fraction of the total weight.
///
/// # Preconditions
/// Each entry is a finite value with a positive finite weight. The share is in the closed unit interval.
///
/// # Errors
/// Returns none for an empty sample.
///
/// # Cost
/// O(n log n) time and O(n) auxiliary space for the stable sort.
///
/// # Examples
/// ```
/// assert_eq!(pm_analysis::weighted_percentile(&mut [(5.0, 3.0), (1.0, 1.0)], 0.5), Some(5.0));
/// ```
pub fn weighted_percentile(values: &mut [(f64, f64)], share: f64) -> Option<f64> {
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
    /// The range of one quantity.
    ///
    /// # Parameters
    /// - `quantity`: the quantity.
    ///
    /// # Returns
    /// Its range [lo, hi], in its unit.
    ///
    /// # Examples
    /// ```
    /// use pm_analysis::{CurvatureQuantity, CurvatureRanges};
    ///
    /// let ranges = CurvatureRanges::of(&[]);
    /// assert_eq!(ranges.of_quantity(CurvatureQuantity::Mean), ranges.mean);
    /// ```
    pub fn of_quantity(&self, quantity: CurvatureQuantity) -> [f64; 2] {
        match quantity {
            CurvatureQuantity::Gaussian => self.gaussian,
            CurvatureQuantity::Mean => self.mean,
            CurvatureQuantity::Max => self.max,
            CurvatureQuantity::Min => self.min,
            CurvatureQuantity::Radius => self.radius,
        }
    }

    /// The automatic ranges over meshes with the curvatures of their points ([`crate::AnalysisFaceRef::mesh_curvatures`]):
    /// per quantity the [`CURVATURE_PERCENTILES`] of its values over the points where it is not flat (its curvature
    /// is above [`CURVATURE_FLAT`]; the Gaussian curvature is flat where one principal curvature is), weighted by the
    /// area of the mesh around each point (a third of each triangle at it). Flat points have the colour of 0 on every
    /// range, so however much of a part is flat, its curved faces keep the whole scale.
    ///
    /// A curvature gets the range symmetric about 0 out to the larger of the two ends, or
    /// [`CURVATURE_RANGE_WITHOUT_CURVATURE`] (its square for the Gaussian curvature) where every point is flat. The
    /// radius gets the range between the ends, [`RADIUS_RANGE_OF_ONE_RADIUS`] of a radius where both agree within the
    /// linear resolution, and [`RADIUS_RANGE_WITHOUT_CURVATURE`] where every point is flat.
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
    /// use pm_analysis::{CURVATURE_RANGE_WITHOUT_CURVATURE, CurvatureRanges, RADIUS_RANGE_WITHOUT_CURVATURE};
    ///
    /// // No mesh: no curvature, the scales of flat faces.
    /// let ranges = CurvatureRanges::of(&[]);
    /// assert_eq!(ranges.radius, RADIUS_RANGE_WITHOUT_CURVATURE);
    /// assert_eq!(ranges.mean, [-CURVATURE_RANGE_WITHOUT_CURVATURE, CURVATURE_RANGE_WITHOUT_CURVATURE]);
    /// ```
    pub fn of(meshes: &[(&FaceMesh, &[[f64; 2]])]) -> CurvatureRanges {
        let mut curved: [Vec<(f64, f64)>; CurvatureQuantity::ALL.len()] = Default::default();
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
            for (&at, &w) in curvatures.iter().zip(&weights) {
                for (values, quantity) in curved.iter_mut().zip(CurvatureQuantity::ALL) {
                    if !quantity.is_flat(at) {
                        values.push((quantity.of(at), w));
                    }
                }
            }
        }
        let [low, high] = CURVATURE_PERCENTILES;
        let [gaussian, mean, max, min, radius] = curved.map(|mut values| {
            Some([
                weighted_percentile(&mut values, low)?,
                weighted_percentile(&mut values, high)?,
            ])
        });
        let symmetric = |ends: Option<[f64; 2]>, without: f64| {
            let reach = ends.map_or(without, |[lo, hi]| {
                larger_exact(
                    lo.abs(),
                    hi.abs(),
                    "the magnitudes of the ends, the larger of which bounds the range; a tie changes nothing",
                )
            });
            [-reach, reach]
        };
        CurvatureRanges {
            gaussian: symmetric(
                gaussian,
                CURVATURE_RANGE_WITHOUT_CURVATURE * CURVATURE_RANGE_WITHOUT_CURVATURE,
            ),
            mean: symmetric(mean, CURVATURE_RANGE_WITHOUT_CURVATURE),
            max: symmetric(max, CURVATURE_RANGE_WITHOUT_CURVATURE),
            min: symmetric(min, CURVATURE_RANGE_WITHOUT_CURVATURE),
            radius: match radius {
                Some([lo, hi]) => match compare_with_tolerance(lo, hi, LINEAR_RESOLUTION) {
                    Comparison::Within => RADIUS_RANGE_OF_ONE_RADIUS.map(|f| f * lo),
                    Comparison::Less | Comparison::Greater => [lo, hi],
                },
                None => RADIUS_RANGE_WITHOUT_CURVATURE,
            },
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
            let pieces: Vec<(f64, f64)> = face
                .stretches(&curve, &pcurve, t0, t1, LINEAR_RESOLUTION)?
                .into_iter()
                .filter(|stretch| !stretch.is_along_boundary)
                .map(|stretch| (stretch.t0, stretch.t1))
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
