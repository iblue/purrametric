//! The region of a patch in the parameter plane of its surface: its loops as polylines, and the test whether a point
//! lies on the patch. The test counts, with sign, the crossings of the loops with a ray from the point that runs across
//! the period the loops wind around: towards +v, unless they wind around v, then towards −u. Towards +v, a lane that
//! runs towards −u above the point has the patch on its left below it and counts +1, one towards +u counts −1; towards
//! −u the same holds in the plane turned by a quarter, (u, v) ↦ (v, −u), which takes −u to +v and keeps the sides. A
//! point of the patch sees one more lane of the first kind than of the second, whether the loops close in the
//! parameter plane (an outer loop counterclockwise, the holes clockwise) or wind around a period of the surface (the
//! loop on one side of the point runs one way along the period, the loop on the other side the other way). A patch
//! against its surface has its loops the other way around in the parameter plane, so its points count −1.
//!
//! The crossings are decided exactly, half open at the vertices, which counts each loop once where it is closed exactly.
//! The last lane of a loop ends where the first starts only up to rounding, one that winds a period away: the way from
//! the one to the other belongs to the loop, and is counted like a segment of it.
//!
//! Boxes are told by the region near a box that holds them ([`RegionNear`]): the segments of the loops that meet it,
//! for whether the boundary passes through a box, and the closed polygons of the region clipped to it, whose winding
//! number is the sign of the patch on it, for the area of the patch in a box. A view narrows to a box within it, so
//! that many small boxes, as the quadrature of a map cuts them, each look only at the boundary near them.

use std::cmp::Ordering;

use pm_geometry::{PCurveEval, SurfaceEval, periods_between};
use pm_numerics::{Box2, LINEAR_RESOLUTION, Vec2, compare_exact, gauss_legendre, smaller_exact};

use super::FlatPatch;
use crate::GeometricAlgorithmsPCurve;

/// The longest part in v of a segment of a region's polyline, and of a side that closes a winding loop, that
/// [`PatchRegion::integral_across`] integrates by one rule: a sixteenth of a half turn, small against the angles over
/// which the functions integrated over a surface of revolution change. Depends on nothing else.
const INTEGRAL_STEP: f64 = std::f64::consts::PI / 16.0;

/// The Gauss points per part of [`PatchRegion::integral_across`]: a rule exact for polynomials of degree 7, so that a
/// part of the width of [`INTEGRAL_STEP`] is integrated within the rounding. Depends on nothing else.
const INTEGRAL_POINTS: usize = 4;

/// A maximal run of successive segments monotone across the ray of the
/// winding test. The first and last vertex are inclusive. Adjacent runs
/// share a vertex and partition the segments. Established by `RayRun::of`.
#[derive(Clone, Debug, PartialEq)]
struct RayRun {
    polyline: usize,
    first: usize,
    last: usize,
    rising: bool,
}

/// The half open crossing rule includes a vertex exactly on the ray
/// on the same side as the lesser coordinates.
fn before_ray(vertex: f64, ray: f64) -> bool {
    compare_exact(
        vertex,
        ray,
        "stored polyline and query coordinates in the half open crossing rule",
    ) != Ordering::Greater
}

impl RayRun {
    /// Split each polyline where its direction across the ray changes.
    /// A constant coordinate extends the current run.
    fn of(loops: &[Vec<Vec2>], axis: usize) -> Vec<Self> {
        let mut runs = Vec::new();
        for (polyline, points) in loops.iter().enumerate() {
            let mut first = 0;
            let mut direction = Ordering::Equal;
            for (i, pair) in points.windows(2).enumerate() {
                let step = compare_exact(
                    pair[1].component(axis),
                    pair[0].component(axis),
                    "order of stored polyline coordinates for a monotone search",
                );
                if step == Ordering::Equal {
                    continue;
                }
                if direction != Ordering::Equal && step != direction {
                    runs.push(Self {
                        polyline,
                        first,
                        last: i,
                        rising: direction == Ordering::Greater,
                    });
                    first = i;
                }
                direction = step;
            }
            if points.len() > 1 {
                runs.push(Self {
                    polyline,
                    first,
                    last: points.len() - 1,
                    rising: direction != Ordering::Less,
                });
            }
        }
        runs
    }

    /// The one segment that can cross the ray, counted with the same half
    /// open convention as the crossing itself. A plateau counts at its exit
    /// on a rising run and at its entrance on a falling one.
    fn crossing(&self, loops: &[Vec<Vec2>], q: Vec2, turned: bool) -> i32 {
        let points = &loops[self.polyline][self.first..=self.last];
        let axis = usize::from(turned);
        let before = |p: &Vec2| before_ray(p.component(axis), q.component(axis)) == self.rising;
        if !before(&points[0]) || before(&points[points.len() - 1]) {
            return 0;
        }
        let i = points.partition_point(before);
        crossings(&points[i - 1..=i], q, turned)
    }
}

/// The region of a patch in its parameter plane.
///
/// Invariant: one polyline per loop, in the direction of travel, within [`LINEAR_RESOLUTION`] of the loop on the
/// surface ([`crate::GeometricAlgorithmsPCurve::sample_measured_on`]): the region is the Face within the resolution, a
/// point nearer its boundary than that may be counted on either side. A polyline ends at the very point it starts at;
/// one that winds around the period of the patch at that point moved by the period, up to rounding. Established by
/// [`PatchRegion::new`].
///
/// # Cost
/// 16 bytes per vertex and 32 per run monotone across the winding ray.
/// One vector of runs per patch, constructed in linear time.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct PatchRegion {
    loops: Vec<Vec<Vec2>>,
    runs: Vec<RayRun>,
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
        let periods = match patch.winds {
            Some(0) => (patch.surface.periods().0, None),
            Some(_) => (None, patch.surface.periods().1),
            None => (None, None),
        };
        for points in &mut loops {
            if turns_of(points, periods) == 0 {
                points.extend(points.first().copied());
            }
        }
        let bounds = Box2::from_points(loops.iter().flatten().copied());
        PatchRegion {
            runs: RayRun::of(&loops, usize::from(periods.1.is_some())),
            loops,
            periods,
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

    /// ∫∫ f(v) du dv over the region, for N functions `f` of v alone at once, by Green's theorem: the line integral
    /// ∮ (u − u_c) f(v) dv over the loops, u_c any constant, each segment of their polylines split into parts no longer
    /// in v than [`INTEGRAL_STEP`] with [`INTEGRAL_POINTS`] Gauss points. A loop that winds along u does not close: it
    /// is closed through a line of constant v, over which dv = 0, by two sides at its ends, which together add (u_end −
    /// u_start) ∫ f dv from its end to that line. Loops that wind along v need no such sides where f repeats with the
    /// period, as the sides of two loops cancel.
    ///
    /// # Preconditions
    /// For a region whose loops wind along v, f has the period of the surface in v.
    ///
    /// # Cost
    /// O(points of the polylines) evaluations of `f`.
    pub(super) fn integral_across<const N: usize>(&self, f: impl Fn(f64) -> [f64; N]) -> [f64; N] {
        let (nodes, weights) = gauss_legendre(INTEGRAL_POINTS);
        let center = self.bounds.center();
        let mut total = [0.0; N];
        // The parts of the straight line from `a` to `b`, with du the factor of f there.
        let mut line = |a: f64, b: f64, du: &dyn Fn(f64) -> f64| {
            let parts = ((b - a).abs() / INTEGRAL_STEP).ceil();
            let step = (b - a) / parts;
            for part in 0..parts as usize {
                let from = a + step * part as f64;
                for (x, w) in nodes.iter().zip(&weights) {
                    let v = from + step * (x + 1.0) / 2.0;
                    let factor = du(v) * w * step / 2.0;
                    for (sum, value) in total.iter_mut().zip(f(v)) {
                        *sum += factor * value;
                    }
                }
            }
        };
        let along_u = matches!(self.periods, (Some(_), _));
        for polyline in &self.loops {
            for pair in polyline.windows(2) {
                let (a, b) = (pair[0], pair[1]);
                // u along the segment as a function of v; a segment at one v adds nothing.
                let rate = (b.x - a.x) / (b.y - a.y);
                if rate.is_finite() {
                    line(a.y, b.y, &|v| a.x + rate * (v - a.y) - center.x);
                }
            }
            if along_u {
                let (first, last) = (polyline[0], polyline[polyline.len() - 1]);
                line(last.y, center.y, &|_| last.x - first.x);
            }
        }
        total.map(|sum| sum * f64::from(self.inside))
    }

    /// True if `uv` lies on the patch, for a patch that winds in any period copy of it: the signed count of the
    /// crossings of the loops, moved by −1, 0 and +1 periods along the period they wind around, with the ray from `uv`
    /// towards +v, and of the ways from the end of each copy of a loop that winds to the start of the next.
    ///
    /// # Cost
    /// One interval check per monotone run and a binary search per run
    /// meeting the ray coordinate. Linear in the worst case, with no allocation.
    /// A patch that winds checks three copies.
    pub(super) fn holds(&self, uv: Vec2) -> bool {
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
        let turned = self.periods.1.is_some();
        let count_at = |point| {
            self.runs
                .iter()
                .map(|run| run.crossing(&self.loops, point, turned))
                .sum::<i32>()
        };
        let Some((axis, period)) = self.winding() else {
            return count_at(q) == self.inside;
        };
        // The point seen from the copies of the loops one period on, as they are, and one period back.
        let shift = Vec2::ZERO.with_component(axis, period);
        let seen = [q - shift, q, q + shift];
        let along: i32 = seen.iter().map(|&point| count_at(point)).sum();
        // The end of a copy is the start of the next one the way the loop winds. Both are taken relative to the point as
        // their own copy sees it, a difference whose sign is that of the comparison the segments are counted by.
        let between = |polyline: &Vec<Vec2>| -> i32 {
            let (first, last) = (polyline[0], polyline[polyline.len() - 1]);
            let pairs: &[(usize, usize)] = match turns_of(polyline, self.periods).cmp(&0) {
                Ordering::Greater => &[(1, 0), (2, 1)],
                Ordering::Less => &[(0, 1), (1, 2)],
                Ordering::Equal => &[],
            };
            pairs
                .iter()
                .map(|&(ends, starts)| crossings(&[last - seen[ends], first - seen[starts]], Vec2::ZERO, turned))
                .sum()
        };
        along + self.loops.iter().map(between).sum::<i32>() == self.inside
    }
}

impl PatchRegion {
    /// The region near the box `area`: the segments of its loops whose boxes meet it and its polygons clipped to it
    /// ([`RegionNear`]), from which boxes within `area` are told without the rest of the loops.
    ///
    /// # Cost
    /// O(points of the polylines), three times for a patch that winds.
    pub(super) fn near(&self, area: &Box2) -> RegionNear {
        RegionNear {
            area: *area,
            segments: self.segments_near(area).collect(),
            polygons: self
                .polygons(area)
                .into_iter()
                .map(|polygon| clipped_to(polygon, area))
                .filter(|polygon| !polygon.is_empty())
                .collect(),
            inside: self.inside,
        }
    }

    /// The axis and period the loops wind around, none where they close in the parameter plane.
    fn winding(&self) -> Option<(usize, f64)> {
        match self.periods {
            (Some(p), _) => Some((0, p)),
            (None, Some(p)) => Some((1, p)),
            (None, None) => None,
        }
    }

    /// The shifts of the copies of the loops about the box `area`: none where they close; along the period they wind
    /// around, the copy nearest the box and one period back and on.
    fn copies(&self, area: &Box2) -> Vec<Vec2> {
        match self.winding() {
            None => vec![Vec2::ZERO],
            Some((axis, period)) => {
                let middle = area.center().component(axis);
                let shift = period * ((middle - self.bounds.center().component(axis)) / period).round();
                [-1.0, 0.0, 1.0]
                    .into_iter()
                    .map(|k| Vec2::ZERO.with_component(axis, shift + k * period))
                    .collect()
            }
        }
    }

    /// The segments of the polylines of the loops, in their copies about `area`, whose boxes meet it.
    fn segments_near<'a>(&'a self, area: &'a Box2) -> impl Iterator<Item = (Vec2, Vec2)> + 'a {
        self.copies(area).into_iter().flat_map(move |shift| {
            self.loops
                .iter()
                .flat_map(|polyline| polyline.windows(2))
                .map(move |pair| (pair[0] + shift, pair[1] + shift))
                .filter(|&(a, b)| area.intersects(&Box2::from_points([a, b])))
        })
    }

    /// The closed polygons of the region about `area`, whose winding number is `inside` on the patch and 0 beyond it:
    /// each loop as it is, or each copy of a winding loop about the box ([`PatchRegion::copies`]) closed by sides
    /// from its ends out to a line beyond the box and the loops, across the period. The sides of neighbouring copies
    /// run opposite ways and cancel, and so do the lines beyond, between the two loops of a band.
    fn polygons(&self, area: &Box2) -> Vec<Vec<Vec2>> {
        let Some((axis, _)) = self.winding() else {
            return self.loops.clone();
        };
        let across = 1 - axis;
        // A line beyond the box and the loops across the period.
        let beyond = smaller_exact(
            area.min.component(across),
            self.bounds.min.component(across),
            "the lower ends of two boxes, below both of which the polygons close",
        ) - (self.bounds.max.component(across) - self.bounds.min.component(across))
            - (area.max.component(across) - area.min.component(across));
        let mut polygons = Vec::new();
        for shift in self.copies(area) {
            for polyline in &self.loops {
                let mut polygon: Vec<Vec2> = polyline.iter().map(|&p| p + shift).collect();
                let (first, last) = (polygon[0], polygon[polygon.len() - 1]);
                polygon.push(last.with_component(across, beyond));
                polygon.push(first.with_component(across, beyond));
                polygons.push(polygon);
            }
        }
        polygons
    }
}

/// The region of a patch near a box of its parameter plane ([`PatchRegion::near`]): what of it a box within that one
/// sees. A box the boundary does not pass through ([`RegionNear::crosses`]) lies wholly on the patch or wholly beyond
/// it, as the area of the patch in it ([`RegionNear::clipped`]) tells.
///
/// Invariant: `segments` holds every segment of the polylines of the loops, in their copies about `area`, whose box
/// meets `area`; `polygons` the closed polygons of the region about `area` clipped to it, whose winding number is
/// `inside` on the patch and 0 beyond it within `area`. Established by [`PatchRegion::near`] and kept by
/// [`RegionNear::near`].
///
/// # Cost
/// 32 bytes per segment near the box and 16 bytes per point of the clipped polygons.
#[derive(Clone, Debug)]
pub(super) struct RegionNear {
    area: Box2,
    segments: Vec<(Vec2, Vec2)>,
    polygons: Vec<Vec<Vec2>>,
    inside: i32,
}

impl RegionNear {
    /// The region near the box `area` within the box of this view: its segments that meet `area`, its polygons
    /// clipped to it.
    ///
    /// # Preconditions
    /// `area` lies within the box of this view.
    ///
    /// # Cost
    /// O(segments and points of this view).
    pub(super) fn near(&self, area: &Box2) -> RegionNear {
        self.assert_within(area);
        RegionNear {
            area: *area,
            segments: self
                .segments
                .iter()
                .copied()
                .filter(|&(a, b)| area.intersects(&Box2::from_points([a, b])))
                .collect(),
            polygons: self
                .polygons
                .iter()
                .map(|polygon| clipped_to(polygon.clone(), area))
                .filter(|polygon| !polygon.is_empty())
                .collect(),
            inside: self.inside,
        }
    }

    /// True if the boundary of the region passes through the inside of the box `part`: a segment of a polyline of a
    /// loop, in its copies, does ([`Box2::intersects_segment_inside`]). A box the boundary does not pass through, also
    /// one it runs along a side of, lies wholly on the patch or wholly beyond it ([`RegionNear::covers`]).
    ///
    /// # Preconditions
    /// `part` lies within the box of this view.
    ///
    /// # Cost
    /// O(segments of this view).
    pub(super) fn crosses(&self, part: &Box2) -> bool {
        self.assert_within(part);
        self.segments.iter().any(|&(a, b)| part.intersects_segment_inside(a, b))
    }

    /// True if the box `part`, which the boundary does not pass through ([`RegionNear::crosses`]), lies on the patch:
    /// the patch covers all of it or none, so its area there ([`RegionNear::clipped`]) is the area of the box or 0 up to
    /// the rounding of the polygons that touch its sides, and the larger half of the box decides.
    ///
    /// # Preconditions
    /// `part` lies within the box of this view.
    ///
    /// # Cost
    /// That of [`RegionNear::clipped`].
    pub(super) fn covers(&self, part: &Box2) -> bool {
        let size = part.max - part.min;
        compare_exact(
            2.0 * self.clipped(part).0,
            size.x * size.y,
            "the area of the patch in a box against half the box, which is all of it or none but for rounding",
        ) == Ordering::Greater
    }

    /// The area of the patch within the box `part` and the centroid of that piece; the area 0 and the middle of the
    /// box where none of the patch lies in it. Each polygon is clipped to the box (Sutherland and Hodgman: a polygon
    /// clipped by a convex window; the edges along the window that it adds where the polygon leaves and enters again
    /// cancel in the sums), and its signed area and first moments added, the holes counting negatively, as they run
    /// the other way.
    ///
    /// # Preconditions
    /// `part` lies within the box of this view.
    ///
    /// # Cost
    /// O(points of the polygons of this view), a small allocation per polygon.
    pub(super) fn clipped(&self, part: &Box2) -> (f64, Vec2) {
        self.assert_within(part);
        let (mut area, mut moment) = (0.0, Vec2::ZERO);
        for polygon in &self.polygons {
            let polygon = clipped_to(polygon.clone(), part);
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

impl RegionNear {
    /// Aborts unless the box `part` lies within the box of this view, which sees nothing of the region beyond it.
    fn assert_within(&self, part: &Box2) {
        assert!(
            self.area.contains(part.min) && self.area.contains(part.max),
            "a view of a region tells boxes within its own, {part:?} against {:?}",
            self.area
        );
    }
}

/// The closed polygon `polygon` clipped to the box `window` by its four sides in turn (Sutherland and Hodgman), a point
/// on a side counting inside it; empty where nothing of it lies in the box.
fn clipped_to(mut polygon: Vec<Vec2>, window: &Box2) -> Vec<Vec2> {
    // Each side of the box in turn: the axis, its value, and whether the inside lies above it.
    for (side, at, above) in [
        (0, window.min.x, true),
        (0, window.max.x, false),
        (1, window.min.y, true),
        (1, window.max.y, false),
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
    polygon
}

/// How often `polyline` winds around the one of `periods` its patch winds around, and which way: the whole periods
/// from its first point to its last. 0 without a period and without points.
fn turns_of(polyline: &[Vec2], periods: (Option<f64>, Option<f64>)) -> i32 {
    let (Some(first), Some(last)) = (polyline.first(), polyline.last()) else {
        return 0;
    };
    match periods {
        (Some(period), _) => periods_between(first.x, last.x, period) as i32,
        (None, Some(period)) => periods_between(first.y, last.y, period) as i32,
        (None, None) => 0,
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
        let a_before = before_ray(a.x, q.x);
        let b_before = before_ray(b.x, q.x);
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

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use super::super::tests::{cylinder, ground, lane, patch, segment, torus_band};
    use super::*;

    /// The lanes from each of `points` to the next.
    fn chain(points: &[Vec2]) -> Vec<crate::FlatLane> {
        points.windows(2).map(|pair| segment(pair[0], pair[1], None)).collect()
    }

    #[test]
    fn a_loop_that_closes_up_to_rounding_is_crossed_once_beside_its_start() {
        // A rectangle whose loop starts inside its lower side, and a band whose upper loop has a notch and starts beside
        // it: the end of the loop misses its start by some rounding either way. Straight below and above the start, and a
        // period from it, what lies on the patch and what lies beyond it is told as everywhere else.
        let steps = [-3.0, -2.0, -1.0, 0.0, 1.0, 2.0, 3.0].map(|ulps| ulps * f64::EPSILON);
        for gap in steps {
            let start = Vec2::new(0.3, 0.0);
            let end = start + Vec2::X * gap;
            let (right, left) = (Vec2::X, Vec2::ZERO);
            let rectangle = patch(
                ground(),
                chain(&[start, right, right + Vec2::Y, left + Vec2::Y, left, end]),
            );
            let region = PatchRegion::new(&rectangle);
            for step in steps {
                for (v, on) in [(-1.0, false), (0.5, true), (2.0, false)] {
                    let at = Vec2::new(start.x + step, v);
                    assert_eq!(region.holds(at), on, "gap {gap:e}, {step:e} beside the start, v = {v}");
                }
            }
            let up = |u: f64, v: f64| Vec2::new(u, v);
            for along_v in [false, true] {
                // Along v the band of the plane turned by a quarter, on a torus, which has a period in v.
                let turned = |p: Vec2| if along_v { Vec2::new(-p.y, p.x) } else { p };
                let notched = [
                    up(5.0, 10.0),
                    up(3.0, 10.0),
                    up(3.0, 7.0),
                    up(2.0, 7.0),
                    up(2.0, 10.0),
                    up(5.0 - TAU + gap, 10.0),
                ];
                let band = FlatPatch {
                    surface: if along_v {
                        torus_band(1.0).surface
                    } else {
                        cylinder(1.0)
                    },
                    against: false,
                    loops: vec![
                        vec![lane(Vec2::ZERO, turned(Vec2::X), TAU, false, None)],
                        chain(&notched.map(turned)),
                    ],
                    winds: Some(usize::from(along_v)),
                };
                let region = PatchRegion::new(&band);
                for start in [0.0, TAU, 5.0, 5.0 - TAU, 5.0 + TAU] {
                    for step in steps {
                        for (v, on) in [(-4.0, false), (5.0, true), (14.0, false)] {
                            let at = turned(up(start + step, v));
                            assert_eq!(
                                region.holds(at),
                                on,
                                "along v: {along_v}, gap {gap:e}, {step:e} beside {start}, v = {v}"
                            );
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn monotone_runs_count_the_same_crossings_at_vertices_and_along_plateaus() {
        let o = Vec2::ZERO;
        let x = Vec2::X;
        let y = Vec2::Y;
        let loops = vec![
            vec![o, x, x + y, y, -x + y, -x, o],
            vec![y, y, o, -y, x - y, x, y],
            vec![-y, o, y],
        ];
        for turned in [false, true] {
            let runs = RayRun::of(&loops, usize::from(turned));
            for &p in loops.iter().flatten() {
                for q in [p, p * 0.5, p + x, p - y] {
                    let direct: i32 = loops.iter().map(|line| crossings(line, q, turned)).sum();
                    let indexed: i32 = runs.iter().map(|run| run.crossing(&loops, q, turned)).sum();
                    assert_eq!(indexed, direct, "ray at {q:?}, turned {turned}");
                }
            }
        }
    }
}
