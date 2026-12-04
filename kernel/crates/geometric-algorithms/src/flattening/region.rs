//! The region of a patch in the parameter plane of its surface: its loops as polylines, and the test whether a point
//! lies on the patch. The test counts, with sign, the crossings of the loops with a ray from the point that runs across
//! the period the loops wind around: towards +v, unless they wind around v, then towards −u. Towards +v, a lane that
//! runs towards −u above the point has the patch on its left below it and counts +1, one towards +u counts −1; towards
//! −u the same holds in the plane turned by a quarter, (u, v) ↦ (v, −u), which takes −u to +v and keeps the sides. A
//! point of the patch sees one more lane of the first kind than of the second, whether the loops close in the
//! parameter plane (an outer loop counterclockwise, the holes clockwise) or wind around a period of the surface (the
//! loop on one side of the point runs one way along the period, the loop on the other side the other way). A patch
//! against its surface has its loops the other way around in the parameter plane, so its points count −1.

use std::cmp::Ordering;

use pm_geometry::{PCurveEval, SurfaceEval};
use pm_numerics::{Box2, Vec2, compare_exact};

use super::FlatPatch;
use crate::GeometricAlgorithmsPCurve;

/// The chord of the polylines of the loops in the parameter plane, as a share of the diagonal of their box: a point
/// nearer the boundary than that may be counted on the wrong side. 1/4096 keeps the polylines of a typical Face below
/// a few hundred points per lane, and the band of doubt below a thousandth of a millimetre on a Face of a few
/// millimetres. Depends on nothing else.
pub const REGION_CHORD_SHARE: f64 = 1.0 / 4096.0;

/// The region of a patch in its parameter plane.
///
/// Invariant: one closed polyline per loop, in the direction of travel; for a patch that winds, each polyline runs
/// once around the period, its last point the first moved by the period. Established by [`PatchRegion::new`].
///
/// # Cost
/// 16 bytes per point of the polylines.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct PatchRegion {
    loops: Vec<Vec<Vec2>>,
    /// The period of the surface in u and in v that the loops wind around, none in the other direction: the region
    /// repeats only along the period it winds around; elsewhere a point a period away is another point of the flat.
    periods: (Option<f64>, Option<f64>),
    /// +1 if the patch lies along its surface, −1 against it: the count of the crossings at a point of the patch.
    inside: i32,
    bounds: Box2,
}

impl PatchRegion {
    /// The region of `patch`.
    pub(super) fn new(patch: &FlatPatch) -> PatchRegion {
        let rough = patch
            .loops
            .iter()
            .flatten()
            .map(|lane| lane.pcurve.bounding_box(lane.range.0, lane.range.1))
            .reduce(|a, b| a.union(&b))
            .expect("a patch has a lane");
        let chord = rough.diagonal() * REGION_CHORD_SHARE;
        let loops: Vec<Vec<Vec2>> = patch
            .loops
            .iter()
            .map(|lanes| {
                let mut points: Vec<Vec2> = Vec::new();
                for lane in lanes {
                    let (t0, t1) = lane.range;
                    let mut ts = lane.pcurve.sample(t0, t1, chord, None);
                    if lane.backwards {
                        ts.reverse();
                    }
                    let start = usize::from(!points.is_empty());
                    points.extend(ts[start..].iter().map(|&t| lane.pcurve.eval(t)));
                }
                points
            })
            .collect();
        let bounds = Box2::from_points(loops.iter().flatten().copied());
        PatchRegion {
            loops,
            periods: match patch.winds {
                Some(0) => (patch.surface.periods().0, None),
                Some(_) => (None, patch.surface.periods().1),
                None => (None, None),
            },
            inside: if patch.against { -1 } else { 1 },
            bounds,
        }
    }

    /// The box of the loops in the parameter plane.
    pub(super) fn bounds(&self) -> Box2 {
        self.bounds
    }

    /// The middle of the box of the loops: a start for Newton on the patch.
    pub(super) fn middle(&self) -> Vec2 {
        self.bounds.center()
    }

    /// The points of the polylines of the loops.
    pub(super) fn points(&self) -> impl Iterator<Item = Vec2> + '_ {
        self.loops.iter().flatten().copied()
    }

    /// True if `uv` lies on the patch, for a patch that winds in any period copy of it: the signed count of the
    /// crossings of the loops, moved by −1, 0 and +1 periods along the period they wind around, with the ray from `uv`
    /// towards +v.
    ///
    /// # Cost
    /// O(points of the polylines), times three for a patch that winds.
    pub(super) fn holds(&self, uv: Vec2) -> bool {
        let shifts = |period: Option<f64>| -> Vec<f64> {
            match period {
                Some(p) => vec![-p, 0.0, p],
                None => vec![0.0],
            }
        };
        // The point is brought next to the box of the loops in every periodic direction first, so that the three
        // copies about it cover the loops.
        let near = |t: f64, lo: f64, hi: f64, period: Option<f64>| match period {
            Some(p) => t + p * (((lo + hi) / 2.0 - t) / p).round(),
            None => t,
        };
        let q = Vec2::new(
            near(uv.x, self.bounds.min.x, self.bounds.max.x, self.periods.0),
            near(uv.y, self.bounds.min.y, self.bounds.max.y, self.periods.1),
        );
        // Loops that wind around v run along the ray towards +v: they are crossed by the ray towards −u instead.
        let turned = matches!(self.periods, (None, Some(_)));
        let mut count = 0;
        for du in shifts(self.periods.0) {
            for dv in shifts(self.periods.1) {
                let shift = Vec2::new(du, dv);
                for polyline in &self.loops {
                    count += crossings(polyline, q - shift, turned);
                }
            }
        }
        count == self.inside
    }
}

/// The signed count of the crossings of `polyline` with the ray from `q` towards +v (module doc), or towards −u where
/// `turned`, each segment taken half open at its end so that a vertex on the ray counts once.
fn crossings(polyline: &[Vec2], q: Vec2, turned: bool) -> i32 {
    // The plane turned by a quarter, (u, v) ↦ (v, −u): the ray towards −u becomes the ray towards +v.
    let turn = |p: Vec2| if turned { Vec2::new(p.y, -p.x) } else { p };
    let q = turn(q);
    let mut count = 0;
    for pair in polyline.windows(2) {
        let (a, b) = (turn(pair[0]), turn(pair[1]));
        let a_before = compare_exact(
            a.x,
            q.x,
            "parameters of a polyline against the parameter of the point, decided half open at the vertices",
        ) != Ordering::Greater;
        let b_before = compare_exact(
            b.x,
            q.x,
            "parameters of a polyline against the parameter of the point, decided half open at the vertices",
        ) != Ordering::Greater;
        if a_before == b_before {
            continue;
        }
        // The height of the segment over u = q.u, by the side of q of the segment: above q if the turn from the
        // segment to q has the sign that puts q below it.
        let side = (b - a).cross(q - a);
        let above = if b_before {
            compare_exact(
                side,
                0.0,
                "parameters of a polyline against the parameter of the point, decided half open at the vertices",
            ) == Ordering::Greater
        } else {
            compare_exact(
                side,
                0.0,
                "parameters of a polyline against the parameter of the point, decided half open at the vertices",
            ) == Ordering::Less
        };
        if above {
            count += if b_before { 1 } else { -1 };
        }
    }
    count
}
