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
use pm_numerics::{Box2, LINEAR_RESOLUTION, Vec2, compare_exact, smaller_exact};

use super::FlatPatch;
use crate::GeometricAlgorithmsPCurve;

/// The region of a patch in its parameter plane.
///
/// Invariant: one closed polyline per loop, in the direction of travel, within [`LINEAR_RESOLUTION`] of the loop on the
/// surface ([`crate::GeometricAlgorithmsPCurve::sample_measured_on`]): the region is the Face within the resolution, a
/// point nearer its boundary than that may be counted on either side; for a patch that winds, each polyline runs once
/// around the period, its last point the first moved by the period. Established by [`PatchRegion::new`].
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
        let mut loops: Vec<Vec<Vec2>> = patch
            .loops
            .iter()
            .map(|lanes| {
                // Each lane starts where the one before ends, the first where the last ends. At a pole, where the line
                // of the pole is one point of the surface, the parameter along it jumps there, and the loop runs along
                // the line the way that keeps the patch on its side ([`pm_geometry::Surface::pole_move`]): the lane
                // goes on from the end of that move. Elsewhere, and at a pole along a coordinate without a period,
                // the loop runs straight from the end to the start, which coincide off a pole.
                let moved = |end: Vec2, start: Vec2, inside: Vec2| {
                    patch
                        .surface
                        .pole_move(end, start, inside, LINEAR_RESOLUTION, !patch.against)
                        .map(|(axis, step)| end.with_component(axis, end.component(axis) + step))
                };
                let mut points: Vec<Vec2> = Vec::new();
                let mut inside = Vec2::ZERO;
                for lane in lanes {
                    let (t0, t1) = lane.range;
                    let mut ts = lane
                        .pcurve
                        .sample_measured_on(&patch.surface, t0, t1, LINEAR_RESOLUTION, None);
                    if lane.backwards {
                        ts.reverse();
                    }
                    let start = lane.pcurve.eval(ts[0]);
                    let shift = points
                        .last()
                        .and_then(|&end| moved(end, start, inside))
                        .map_or(Vec2::ZERO, |at| at - start);
                    points.extend(ts.iter().map(|&t| lane.pcurve.eval(t) + shift));
                    inside = lane.pcurve.eval((t0 + t1) / 2.0) + shift;
                }
                if let (Some(&end), Some(&start)) = (points.last(), points.first())
                    && let Some(at) = moved(end, start, inside)
                {
                    points.push(at);
                }
                points
            })
            .collect();
        // A loop that winds alone has the patch on its left up to a pole of the surface, a line of parameters that is
        // one point of it: the loop is closed by that line, run the other way around the period.
        if let Some(axis) = patch.winds
            && let [single] = loops.as_slice()
        {
            let (first, last) = (single[0], single[single.len() - 1]);
            let forward = compare_exact(
                last.component(axis),
                first.component(axis),
                "the ends of a loop once around a period, a period apart",
            ) == Ordering::Greater;
            // Left of travel along +u lies +v; along +v lies −u.
            let above = forward == (axis == 0);
            let across = first.component(1 - axis);
            let pole = patch
                .surface
                .poles()
                .into_iter()
                .filter(|pole| pole.axis.index() == axis)
                .map(|pole| pole.at)
                .filter(|&at| {
                    let side = compare_exact(at, across, "a pole against the loop across the period");
                    if above {
                        side == Ordering::Greater
                    } else {
                        side == Ordering::Less
                    }
                })
                .reduce(|a, b| {
                    let nearer = compare_exact(
                        (a - across).abs(),
                        (b - across).abs(),
                        "distances of poles, the nearer of which closes",
                    );
                    if nearer == Ordering::Greater { b } else { a }
                });
            if let Some(at) = pole {
                let line = [last, first].map(|p| p.with_component(1 - axis, at));
                loops.push(line.to_vec());
            }
        }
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

    /// The polylines of the loops, in the parameters of the patch.
    pub(super) fn loops(&self) -> &[Vec<Vec2>] {
        &self.loops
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

impl PatchRegion {
    /// True if the boundary of the region passes through the inside of the box `part` of the parameter plane: a segment
    /// of a polyline of a loop, in any period copy along the period the loops wind around, does
    /// ([`Box2::intersects_segment_inside`]). A box the boundary does not pass through, also one it runs along a side of,
    /// lies wholly on the patch or wholly beyond it, as its middle does ([`PatchRegion::holds`]).
    ///
    /// # Cost
    /// O(points of the polylines), times three for a patch that winds.
    pub(super) fn crosses(&self, part: &Box2) -> bool {
        let shifts = |period: Option<f64>| -> Vec<f64> {
            match period {
                Some(p) => vec![-p, 0.0, p],
                None => vec![0.0],
            }
        };
        // The box is brought next to the box of the loops in every periodic direction first, as the point of `holds`.
        let near = |t: f64, lo: f64, hi: f64, period: Option<f64>| match period {
            Some(p) => p * (((lo + hi) / 2.0 - t) / p).round(),
            None => 0.0,
        };
        let middle = part.center();
        let moved = part.translated(Vec2::new(
            near(middle.x, self.bounds.min.x, self.bounds.max.x, self.periods.0),
            near(middle.y, self.bounds.min.y, self.bounds.max.y, self.periods.1),
        ));
        shifts(self.periods.0).into_iter().any(|du| {
            shifts(self.periods.1).into_iter().any(|dv| {
                let copy = moved.translated(-Vec2::new(du, dv));
                self.loops.iter().any(|polyline| {
                    polyline
                        .windows(2)
                        .any(|pair| copy.intersects_segment_inside(pair[0], pair[1]))
                })
            })
        })
    }
}

impl PatchRegion {
    /// The area of the patch within the box `part` of the parameter plane and the centroid of that piece; the area 0
    /// and the middle of the box where none of the patch lies in it. Each loop is clipped to the box (Sutherland and
    /// Hodgman: a polygon clipped by a convex window; the edges along the window that it adds where the loop leaves and
    /// enters again cancel in the sums), and its signed area and first moments added, the holes counting negatively,
    /// as they run the other way. A loop that winds around a period is closed into a polygon by sides from its ends
    /// out to a line beyond the box, across the period, and taken in its copies one period back and on: the sides of
    /// neighbouring copies run opposite ways and cancel, and so do the lines beyond, between the two loops of a band.
    ///
    /// # Cost
    /// O(points of the polylines) and a few small allocations per loop, three times for a patch that winds.
    pub(super) fn clipped(&self, part: &Box2) -> (f64, Vec2) {
        // The closed polygons: each loop as it is, or each copy of a winding loop closed out beyond the box.
        let mut polygons: Vec<Vec<Vec2>> = Vec::new();
        let winding = match self.periods {
            (Some(p), _) => Some((0, p)),
            (None, Some(p)) => Some((1, p)),
            (None, None) => None,
        };
        match winding {
            None => polygons.extend(self.loops.iter().cloned()),
            Some((axis, period)) => {
                let across = 1 - axis;
                // A line beyond the box and the loops across the period.
                let beyond = smaller_exact(
                    part.min.component(across),
                    self.bounds.min.component(across),
                    "the lower ends of two boxes, below both of which the polygons close",
                ) - (self.bounds.max.component(across) - self.bounds.min.component(across))
                    - (part.max.component(across) - part.min.component(across));
                // The copies whose span along the period meets the box: brought next to it first.
                let middle = part.center().component(axis);
                let shift = period * ((middle - self.bounds.center().component(axis)) / period).round();
                for polyline in &self.loops {
                    for k in [-1.0, 0.0, 1.0] {
                        let moved = Vec2::ZERO.with_component(axis, shift + k * period);
                        let mut polygon: Vec<Vec2> = polyline.iter().map(|&p| p + moved).collect();
                        let (first, last) = (polygon[0], polygon[polygon.len() - 1]);
                        polygon.push(last.with_component(across, beyond));
                        polygon.push(first.with_component(across, beyond));
                        polygons.push(polygon);
                    }
                }
            }
        }
        let (mut area, mut moment) = (0.0, Vec2::ZERO);
        for mut polygon in polygons {
            // Each side of the box in turn: the axis, its value, and whether the inside lies above it.
            for (side, at, above) in [
                (0, part.min.x, true),
                (0, part.max.x, false),
                (1, part.min.y, true),
                (1, part.max.y, false),
            ] {
                let inside = |p: Vec2| match compare_exact(
                    p.component(side),
                    at,
                    "points of the polylines against a side of the box, decided as built",
                ) {
                    Ordering::Greater => above,
                    Ordering::Less => !above,
                    Ordering::Equal => true,
                };
                let mut clipped = Vec::with_capacity(polygon.len() + 4);
                for k in 0..polygon.len() {
                    let (a, b) = (polygon[k], polygon[(k + 1) % polygon.len()]);
                    let (in_a, in_b) = (inside(a), inside(b));
                    if in_a {
                        clipped.push(a);
                    }
                    if in_a != in_b {
                        // Where the segment crosses the line of the side; the two ends lie on either side of it.
                        let t = (at - a.component(side)) / (b.component(side) - a.component(side));
                        clipped.push((a + (b - a) * t).with_component(side, at));
                    }
                }
                polygon = clipped;
                if polygon.is_empty() {
                    break;
                }
            }
            for k in 0..polygon.len() {
                let (a, b) = (polygon[k], polygon[(k + 1) % polygon.len()]);
                let cross = a.cross(b);
                area += cross / 2.0;
                moment = moment + (a + b) * (cross / 6.0);
            }
        }
        let area = area * f64::from(self.inside);
        let moment = moment * f64::from(self.inside);
        match compare_exact(
            area,
            0.0,
            "a sum of signed areas, zero exactly where nothing of the patch is inside",
        ) {
            Ordering::Greater => (area, moment * (1.0 / area)),
            Ordering::Less | Ordering::Equal => (0.0, part.center()),
        }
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
