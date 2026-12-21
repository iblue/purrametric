//! The metric of a sketch on the patches of a flattening, in the coordinates of the flat: what measures a length on
//! the Faces of a Surface Sketch measures it in this metric, so that a length on a patch is the length of its image
//! on the Face, however the flat strains it.
//!
//! **On a patch** the metric of its surface pulled back into the flat: with J = (Φ_u, Φ_v) the derivatives of the map
//! of the patch at the parameters uv = Ψ(p) and G the first fundamental form of the surface there, g = Kᵀ·G·K with
//! K = J⁻¹. Its derivatives by x and y are those by u and v carried by K, ∂g/∂u from ∂K/∂u = −K·(∂J/∂u)·K (the second
//! derivatives of Φ) and ∂G/∂u (the second derivatives of S), likewise by v.
//!
//! **Beyond the patches** the metric of the patch the flat places the point on ([`Flattening::place_of`]: the nearest
//! one), continued through its map beyond its region, and faded into the flat's own over a band of width
//! [`METRIC_FADE_SHARE`] of the smaller side of the patch's box in the flat: g = w·g_f + (1 − w)·I, w falling from 1 at
//! the boundary of the patch to 0 across the band as 1 − (3t² − 2t³), t the distance from the boundary over the width.
//! So the metric is continuous across the boundary of the Faces, and a length measured across it is differentiable in
//! the ends of what it measures; beyond the band, and where the flat has no place, it is the flat's own. Where the
//! patch the flat places a point on changes beyond the Faces (between two patches, where their bands meet), the metric
//! jumps by the difference of their continuations, which vanishes where the patches join smoothly.
//!
//! **On a turn** k of a flat that goes around, the metric of the patch as it is laid out turned by Rᵏ, k the turn of
//! the layout the point lies on, so that lengths repeat with the turns.

use std::sync::Arc;

use pm_geometry::{DEVELOPMENT_MARGIN, MetricForm, PlaneMetric, SurfaceEval, SymmetricForm2};
use pm_numerics::{Box3, BoxTree, Vec2, clamp_exact, compare_exact, smaller_exact};

use super::Flattening;

/// The width of the band beyond a patch over which its metric fades into the flat's own, as a share of the smaller side
/// of the box of the patch in the flat: half the share by which the grid of a map reaches beyond its region
/// ([`DEVELOPMENT_MARGIN`]), so that the band ends where the map is still defined. Depends on that share.
pub const METRIC_FADE_SHARE: f64 = DEVELOPMENT_MARGIN / 2.0;

/// The metric of the sketch on the patches of a flattening (module doc).
///
/// Invariant: `boundaries` holds per patch the images of the polylines of its region as it is laid out, and `fades`
/// per patch the width of its band. Established by [`FacesMetric::new`].
///
/// # Cost
/// The flattening shared. Per boundary segment and turn, 32 bytes
/// for the endpoints and one box in a [`BoxTree`].
#[derive(Debug)]
pub struct FacesMetric {
    flattening: Arc<Flattening>,
    boundaries: Vec<Boundary>,
    fades: Vec<f64>,
}

/// Segments of one laid out boundary with the adjacent turns that can
/// contribute to its metric. The tree and the segments have identical
/// indices in turn, loop and segment order, established by `Boundary::new`.
#[derive(Debug)]
struct Boundary {
    segments: Vec<[Vec2; 2]>,
    tree: BoxTree,
}

impl Boundary {
    fn new(flat: &Flattening, f: usize) -> Self {
        let mut segments = Vec::new();
        let copies: &[i32] = match flat.turns.motion() {
            Some(_) => &[-1, 0, 1],
            None => &[0],
        };
        for &k in copies {
            let motion = flat.turns.power(k);
            for polyline in flat.regions[f].loops() {
                let mut points = polyline.iter().map(|&uv| motion.apply(flat.laid_out_point(f, uv)));
                let Some(mut a) = points.next() else { continue };
                for b in points {
                    segments.push([a, b]);
                    a = b;
                }
            }
        }
        Self::from_segments(segments)
    }

    fn from_segments(segments: Vec<[Vec2; 2]>) -> Self {
        let boxes = segments
            .iter()
            .map(|pair| Box3::from_points(pair.map(|p| p.with_z(0.0))))
            .collect();
        Self {
            segments,
            tree: BoxTree::new(boxes),
        }
    }

    /// The nearest point in the segment order of the boundary. The first
    /// segment gives the initial bound, which shrinks after each improvement.
    fn foot(&self, q: Vec2) -> Vec2 {
        let [a, b] = *self
            .segments
            .first()
            .expect("a patch has a boundary with at least one segment");
        let first = segment_foot(q, a, b);
        let mut best = ((q - first).length(), 0, first);
        self.tree.visit_near(q.with_z(0.0), best.0, |i| {
            let [a, b] = self.segments[i];
            let foot = segment_foot(q, a, b);
            let d = (q - foot).length();
            if compare_exact(d, best.0, "nearest boundary segment, ties in polyline order").then(i.cmp(&best.1))
                == std::cmp::Ordering::Less
            {
                best = (d, i, foot);
            }
            best.0
        });
        best.2
    }
}

impl FacesMetric {
    /// The metric of the sketch on the patches of `flattening`.
    ///
    /// # Cost
    /// One evaluation per polyline point on each turn and O(n log n)
    /// to index n segments per patch. A winding patch includes adjacent turns.
    pub fn new(flattening: Arc<Flattening>) -> FacesMetric {
        let boundaries = (0..flattening.patches.len())
            .map(|f| Boundary::new(&flattening, f))
            .collect();
        let fades = flattening
            .boxes
            .iter()
            .map(|b| {
                let size = b.max - b.min;
                METRIC_FADE_SHARE
                    * smaller_exact(
                        size.x,
                        size.y,
                        "the sides of a box, the smaller of which bounds the band",
                    )
            })
            .collect();
        FacesMetric {
            flattening,
            boundaries,
            fades,
        }
    }

    /// The metric of patch `f` pulled back into the flat at the parameters `uv`, on the main turn (module doc). Where
    /// `uv` lies on a pole, where J is singular, the limit: the derivatives along the contracting direction replaced by
    /// those across it, which scale both the surface's and the map's alike near the pole, so that g does not change;
    /// its derivatives there are not given (zero).
    fn pulled_back(&self, f: usize, uv: Vec2) -> MetricForm {
        let flat = &self.flattening;
        let map = &flat.maps[f];
        let s = flat.patches[f].surface.derivatives(uv.x, uv.y, 2);
        let (su, sv, suu, suv, svv) = (s.at(1, 0), s.at(0, 1), s.at(2, 0), s.at(1, 1), s.at(0, 2));
        let [a, b] = map.jacobian(uv);
        let [auu, auv, avv] = map.second_derivatives(uv);
        // K = J⁻¹ by its columns, from the adjugate of J = (a, b); none where J is singular, which a map that keeps
        // its orientation is only on a pole line, where a column vanishes exactly as the surface's does.
        let inverse = |a: Vec2, b: Vec2| -> Option<[Vec2; 2]> {
            let det = a.cross(b);
            let columns = [Vec2::new(b.y, -a.y), Vec2::new(-b.x, a.x)];
            (!compare_exact(
                det,
                0.0,
                "a determinant, zero exactly where a column of the map vanishes",
            )
            .is_eq())
            .then(|| columns.map(|c| c * (1.0 / det)))
        };
        let Some(k) = inverse(a, b) else {
            let (su, a, sv, b) = match (a.normalized(), b.normalized()) {
                (None, _) => (suv, auv, sv, b),
                (_, None) => (su, a, suv, auv),
                (Some(_), Some(_)) => (su, a, sv, b),
            };
            let value = inverse(a, b).map_or(SymmetricForm2::IDENTITY, |k| SymmetricForm2::gram(su, sv).pulled(k));
            return MetricForm {
                value,
                by_x: SymmetricForm2::ZERO,
                by_y: SymmetricForm2::ZERO,
            };
        };
        let g = SymmetricForm2::gram(su, sv);
        // M·v for M by its columns, and M·N by the columns of N.
        let apply = |m: [Vec2; 2], v: Vec2| m[0] * v.x + m[1] * v.y;
        let product = |m: [Vec2; 2], n: [Vec2; 2]| [apply(m, n[0]), apply(m, n[1])];
        // ∂K = −K·∂J·K by u and by v.
        let dk = |dj: [Vec2; 2]| product(k, product(dj, k)).map(|c| -c);
        let (dk_u, dk_v) = (dk([auu, auv]), dk([auv, avv]));
        let dg_u = SymmetricForm2 {
            xx: 2.0 * suu.dot(su),
            xy: suu.dot(sv) + su.dot(suv),
            yy: 2.0 * suv.dot(sv),
        };
        let dg_v = SymmetricForm2 {
            xx: 2.0 * suv.dot(su),
            xy: suv.dot(sv) + su.dot(svv),
            yy: 2.0 * svv.dot(sv),
        };
        // ∂(Kᵀ G K) = ∂Kᵀ G K + Kᵀ G ∂K + Kᵀ ∂G K, entry by entry.
        let changed = |dk: [Vec2; 2], dg: &SymmetricForm2| {
            let entry = |i: usize, j: usize| g.between(dk[i], k[j]) + g.between(k[i], dk[j]) + dg.between(k[i], k[j]);
            SymmetricForm2 {
                xx: entry(0, 0),
                xy: entry(0, 1),
                yy: entry(1, 1),
            }
        };
        let (by_u, by_v) = (changed(dk_u, &dg_u), changed(dk_v, &dg_v));
        // ∂uv/∂x and ∂uv/∂y are the columns of K.
        let by = |column: Vec2| by_u.scaled(column.x).plus(&by_v.scaled(column.y));
        MetricForm {
            value: g.pulled(k),
            by_x: by(k[0]),
            by_y: by(k[1]),
        }
    }

    /// The distance of `q`, a point of the main turn, from the boundary of patch `f` in the flat (the images of the
    /// polylines of its region on the main turn and, where the flat goes around, on the turns before and after), with
    /// its derivative by `q`: the unit vector from the nearest point of the boundary, zero on it.
    ///
    /// # Cost
    /// One tree traversal, linear in the number of segments in the
    /// worst case. No allocation.
    fn beyond(&self, f: usize, q: Vec2) -> (f64, Vec2) {
        let foot = self.boundaries[f].foot(q);
        let away = q - foot;
        (away.length(), away.normalized().unwrap_or(Vec2::ZERO))
    }
}

/// The nearest point to `q` of the segment from `a` to `b`; `a` where the segment is one point.
fn segment_foot(q: Vec2, a: Vec2, b: Vec2) -> Vec2 {
    let d = b - a;
    let squared = d.dot(d);
    match compare_exact(squared, 0.0, "a squared length, zero exactly for one point") {
        std::cmp::Ordering::Equal => a,
        std::cmp::Ordering::Less | std::cmp::Ordering::Greater => {
            a + d * clamp_exact(
                (q - a).dot(d) / squared,
                0.0,
                1.0,
                "a fraction of a segment, clamped to it",
            )
        }
    }
}

impl PlaneMetric for FacesMetric {
    /// On the patch the flat places `p` on, its metric pulled back; beyond it, faded into the flat's own; on a turn,
    /// that of the main turn turned (module doc).
    fn form(&self, p: Vec2) -> MetricForm {
        let flat = &self.flattening;
        let Some(place) = flat.place_of(p, None) else {
            return MetricForm::FLAT;
        };
        let f = place.patch;
        let pulled = self.pulled_back(f, place.uv);
        let on_main = if place.on_patch {
            pulled
        } else {
            let q = flat.laid_out_point(f, place.uv);
            let (d, away) = self.beyond(f, q);
            let t = clamp_exact(d / self.fades[f], 0.0, 1.0, "a share of the band, at most all of it");
            // w = 1 − (3t² − 2t³) and its derivative by q.
            let w = 1.0 - t * t * (3.0 - 2.0 * t);
            let dw = away * (-6.0 * t * (1.0 - t) / self.fades[f]);
            let off = pulled.value.plus(&SymmetricForm2::IDENTITY.scaled(-1.0));
            MetricForm {
                value: pulled.value.scaled(w).plus(&SymmetricForm2::IDENTITY.scaled(1.0 - w)),
                by_x: pulled.by_x.scaled(w).plus(&off.scaled(dw.x)),
                by_y: pulled.by_y.scaled(w).plus(&off.scaled(dw.y)),
            }
        };
        // On turn k of the layout: g at p is g at q = R⁻ᵏ(p) turned, its columns the inverse turn of the axes, and so
        // its derivatives, taken along the inverse turns of x and y.
        let back = flat.turns.power(flat.turn_at(f, place.uv) - place.turn);
        let columns = [back.apply_vector(Vec2::X), back.apply_vector(Vec2::Y)];
        MetricForm {
            value: on_main.value.pulled(columns),
            by_x: on_main.along(columns[0]).pulled(columns),
            by_y: on_main.along(columns[1]).pulled(columns),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use pm_numerics::BOX_TREE_LEAF;

    #[test]
    fn nearest_boundary_feet_match_a_scan_including_ties_across_tree_leaves() {
        let x = Vec2::X;
        let y = Vec2::Y;
        let mut segments = vec![[x - y, x + y], [-x - y, -x + y]];
        for k in 1..=BOX_TREE_LEAF {
            let far = x * (1.0 + k as f64);
            segments.extend([[far - y, far + y], [-far - y, -far + y]]);
        }
        let boundary = Boundary::from_segments(segments);
        for q in [Vec2::ZERO, x, -x, y, x + y, -x - y, x * 1.5, y * 2.0] {
            let foot = boundary
                .segments
                .iter()
                .map(|&[a, b]| segment_foot(q, a, b))
                .min_by(|a, b| (q - *a).length().total_cmp(&(q - *b).length()))
                .expect("a nonempty boundary");
            assert_eq!(boundary.foot(q), foot);
        }
    }
}
